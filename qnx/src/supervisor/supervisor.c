/*
 * supervisor: starts, watches and restarts the PRUDENCE processes (trusted,
 * highest priority).
 *
 *   - Spawns every process with posix_spawn(); stdout/stderr go to
 *     /tmp/<name>.log.
 *   - Death: a waiter thread turns waitpid() results into pulses, so a crash
 *     is seen at once and the process is restarted (at most 5 times a
 *     minute, then it stays down and the e-stop stays latched).
 *   - Hangs: every process sends heartbeat pulses. A process that misses its
 *     deadline is killed, which then counts as a death.
 *   - Sensor freeze (Z6): if the sim link is up but state or scans are older
 *     than STALE_MS, latch an e-stop in motor_rm with devctl(); release it
 *     after everything has been healthy for a second.
 *
 * Usage: supervisor [-d bin_dir] [-- ai_planner args...]
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "prudence_ipc.h"

#define TICK_NS        10000000L  /* 10 ms */
#define STALE_MS       300
#define HEALTHY_MS     1000
#define GRACE_MS       3000       /* after a start, before heartbeats are due */
#define RESTART_DELAY_MS 100
#define MAX_RESTARTS   5          /* per RESTART_WINDOW */
#define RESTART_WINDOW_MS 60000

extern char **environ;

typedef struct {
    const char *name;
    int         hb_ms;      /* heartbeat deadline */
    int         critical;   /* failure latches the e-stop */
    pid_t       pid;
    uint64_t    started, last_hb, restart_at;
    int         restarts, window_restarts, gave_up;
    uint64_t    window_start;
} proc_t;

/* Index = enum proc_id. Start order is array order. */
static proc_t P[PROC_COUNT] = {
    [PROC_ROVER_IO]   = { "rover_io",   500,  1 },
    [PROC_PERCEPTION] = { "perception", 1000, 1 },
    [PROC_MOTOR_RM]   = { "motor_rm",   300,  1 },
    [PROC_VERIFIER]   = { "verifier",   300,  1 },
    [PROC_AI]         = { "ai_planner", 1500, 0 },
};

static const char *g_bin = "/data/home/root/bin";
static char **g_ai_args;
static int g_demo;          /* -D: rover_io accepts demo controls from the sim */
static int g_ai_argc;
static const sensor_shm_t *g_sens;
static int g_motor_fd = -1, g_rio_coid = -1;
static int g_latched;
static uint64_t g_healthy_since;
static uint32_t g_estops;
static char g_estop_reason[96] = "-";
static uint64_t g_recover_until;     /* hold the e-stop while a process restarts */
static char g_recover_why[48];

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void to_sim(uint16_t type, const void *payload, uint32_t len)
{
    if (g_rio_coid < 0)
        g_rio_coid = name_open(ROVER_IO_NAME, 0);
    if (g_rio_coid < 0)
        return;
    rio_to_sim_t h = { RIO_MSG_TO_SIM, type, len };
    iov_t iov[2];
    SETIOV(&iov[0], &h, sizeof h);
    SETIOV(&iov[1], (void *)payload, len);
    if (MsgSendv(g_rio_coid, iov, 2, NULL, 0) == -1 && errno != ENOTCONN) {
        name_close(g_rio_coid);
        g_rio_coid = -1;
    }
}

static void event(int level, const char *fmt, ...)
{
    uint8_t buf[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf((char *)buf + 1, sizeof buf - 1, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof buf - 2) n = (int)sizeof buf - 2;
    buf[0] = (uint8_t)level;
    to_sim(SIM_EVENT, buf, (uint32_t)n + 1);
    printf("supervisor: %s\n", (char *)buf + 1);
}

static int start_proc(int id)
{
    proc_t *p = &P[id];
    char path[256], log[128];
    snprintf(path, sizeof path, "%s/%s", g_bin, p->name);
    snprintf(log, sizeof log, "/tmp/%s.log", p->name);

    char *argv[32];
    int argc = 0;
    argv[argc++] = path;
    if (id == PROC_ROVER_IO && g_demo)
        argv[argc++] = "-D";
    if (id == PROC_AI)
        for (int i = 0; i < g_ai_argc && argc < 31; i++)
            argv[argc++] = g_ai_args[i];
    argv[argc] = NULL;

    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_addopen(&fa, 1, log, O_WRONLY | O_CREAT | O_APPEND, 0644);
    posix_spawn_file_actions_adddup2(&fa, 1, 2);
    pid_t pid;
    int rc = posix_spawn(&pid, path, &fa, NULL, argv, environ);
    posix_spawn_file_actions_destroy(&fa);
    if (rc != 0) {
        event(SIM_EVENT_ALARM, "cannot start %s: %s", p->name, strerror(rc));
        return -1;
    }
    p->pid = pid;
    p->started = now_ns();
    p->last_hb = 0;
    p->restart_at = 0;
    printf("supervisor: started %s pid %d\n", p->name, pid);
    return 0;
}

static void *waiter_thread(void *arg)
{
    int self = *(int *)arg;
    for (;;) {
        int st;
        pid_t pid = waitpid(-1, &st, 0);
        if (pid > 0) {
            int code = WIFSIGNALED(st) ? -WTERMSIG(st) : WEXITSTATUS(st);
            /* value carries pid; the exit code goes in a second pulse code-free way: log it here */
            printf("supervisor: pid %d ended (%s %d)\n", pid, code < 0 ? "signal" : "exit", code < 0 ? -code : code);
            MsgSendPulse(self, PRIO_SUPERVISOR, PULSE_CHILD, pid);
        } else if (errno == ECHILD) {
            sleep(1);
        }
    }
    return NULL;
}

static void on_child(pid_t pid)
{
    for (int id = 0; id < PROC_COUNT; id++) {
        proc_t *p = &P[id];
        if (p->pid != pid)
            continue;
        p->pid = 0;
        if (id == PROC_MOTOR_RM) {
            /* The latch died with it: open the new one and latch again if needed. */
            if (g_motor_fd >= 0) close(g_motor_fd);
            g_motor_fd = -1;
            g_latched = 0;
        }
        uint64_t t = now_ns();
        if (t - p->window_start > RESTART_WINDOW_MS * 1000000ull) {
            p->window_start = t;
            p->window_restarts = 0;
        }
        if (++p->window_restarts > MAX_RESTARTS) {
            p->gave_up = 1;
            event(SIM_EVENT_ALARM, "%s keeps dying: not restarting", p->name);
            return;
        }
        p->restarts++;
        p->restart_at = t + RESTART_DELAY_MS * 1000000ull;
        if (p->critical) {
            /* Stop until the new copy is up and healthy, even if it comes back
             * faster than the other safety nets would notice. */
            g_recover_until = p->restart_at + 500000000ull;
            snprintf(g_recover_why, sizeof g_recover_why, "%s RESTARTING", p->name);
        }
        event(SIM_EVENT_ALARM, "%s died -> restarting (#%d)", p->name, p->restarts);
        return;
    }
}

static int motor_estop(uint32_t on)
{
    if (g_motor_fd < 0)
        g_motor_fd = open(MOTOR_DEV, O_RDONLY);
    if (g_motor_fd < 0)
        return -1;
    int rc = devctl(g_motor_fd, DCMD_MOTOR_ESTOP, &on, sizeof on, NULL);
    if (rc != EOK) {
        close(g_motor_fd);
        g_motor_fd = -1;
        return -1;
    }
    return 0;
}

static void check(uint64_t t, uint32_t tick)
{
    /* Restarts that are due. */
    for (int id = 0; id < PROC_COUNT; id++)
        if (!P[id].pid && !P[id].gave_up && P[id].restart_at && t >= P[id].restart_at)
            start_proc(id);

    /* Hung processes. */
    int all_up = 1;
    for (int id = 0; id < PROC_COUNT; id++) {
        proc_t *p = &P[id];
        if (!p->pid) {
            if (p->critical) all_up = 0;
            continue;
        }
        uint64_t ref = p->last_hb ? p->last_hb : p->started + GRACE_MS * 1000000ull;
        if (t > ref && (t - ref) / 1000000u > (uint64_t)p->hb_ms) {
            event(SIM_EVENT_ALARM, "%s hung (no heartbeat for %llu ms) -> kill",
                  p->name, (unsigned long long)((t - ref) / 1000000u));
            kill(p->pid, SIGKILL);
            p->last_hb = t; /* do not re-kill before the death pulse */
        }
        if (p->critical && !p->last_hb) all_up = 0;
    }

    /* Sensor freshness. */
    const char *why = NULL;
    uint64_t scan_age = 0;
    if (g_sens && g_sens->link_up && g_sens->state_rx_ns) {
        uint64_t sa = (t - g_sens->state_rx_ns) / 1000000u;
        scan_age = g_sens->scan_rx_ns ? (t - g_sens->scan_rx_ns) / 1000000u : 0;
        if (sa > STALE_MS) why = "STATE STALE";
        else if (scan_age > STALE_MS) why = "SENSOR FROZEN";
    }
    if (!why && P[PROC_VERIFIER].pid == 0) why = "VERIFIER DOWN";
    if (!why && P[PROC_PERCEPTION].pid == 0) why = "PERCEPTION DOWN";
    if (!why && t < g_recover_until) why = g_recover_why;

    if (why) {
        g_healthy_since = 0;
        if (!g_latched && motor_estop(1) == 0) {
            g_latched = 1;
            g_estops++;
            snprintf(g_estop_reason, sizeof g_estop_reason, "%s", why);
            if (strcmp(why, "SENSOR FROZEN") == 0)
                event(SIM_EVENT_ALARM, "E-STOP: %s (last scan %llu ms ago)", why, (unsigned long long)scan_age);
            else
                event(SIM_EVENT_ALARM, "E-STOP: %s", why);
        }
    } else if (g_latched && all_up) {
        if (!g_healthy_since)
            g_healthy_since = t;
        else if ((t - g_healthy_since) / 1000000u > HEALTHY_MS && motor_estop(0) == 0) {
            g_latched = 0;
            event(SIM_EVENT_INFO, "healthy for %d ms: e-stop released", HEALTHY_MS);
        }
    }

    if (tick % 25 == 0) {
        char st[300];
        int k = snprintf(st, sizeof st, "supervisor=%s;estops=%u (last: %s);restarts=",
                         g_latched ? "E-STOP" : "OK", g_estops, g_estop_reason);
        for (int id = 0; id < PROC_COUNT && k < (int)sizeof st - 32; id++)
            k += snprintf(st + k, sizeof st - (size_t)k, "%s%s %d%s", id ? ", " : "", P[id].name,
                          P[id].restarts, P[id].pid ? "" : (P[id].gave_up ? " DOWN" : " (starting)"));
        to_sim(SIM_STATUS, st, (uint32_t)k);
    }
}

int main(int argc, char **argv)
{
    int opt;
    while ((opt = getopt(argc, argv, "d:D")) != -1) {
        if (opt == 'd') g_bin = optarg;
        else if (opt == 'D') g_demo = 1;
        else { fprintf(stderr, "usage: supervisor [-d bin_dir] [-D] [-- ai_planner args]\n"); return 2; }
    }
    g_ai_args = argv + optind;
    g_ai_argc = argc - optind;
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGPIPE, SIG_IGN);

    struct sched_param sp = { .sched_priority = PRIO_SUPERVISOR };
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0)
        fprintf(stderr, "supervisor: priority: %s\n", strerror(rc));

    name_attach_t *att = name_attach(NULL, SUPERVISOR_NAME, 0);
    if (!att) {
        perror("supervisor: name_attach");
        return 1;
    }
    static int self;
    self = ConnectAttach(0, 0, att->chid, _NTO_SIDE_CHANNEL, 0);
    pthread_t wtid;
    pthread_create(&wtid, NULL, waiter_thread, &self);

    /* Start in order; each waits for the shared memory of the one before. */
    for (int id = 0; id < PROC_COUNT; id++) {
        start_proc(id);
        usleep(300000);
        if (id == PROC_ROVER_IO) {
            int fd = shm_open(SENSOR_SHM_NAME, O_RDONLY, 0);
            if (fd >= 0) {
                void *m = mmap(NULL, sizeof(sensor_shm_t), PROT_READ, MAP_SHARED, fd, 0);
                if (m != MAP_FAILED) g_sens = m;
                close(fd);
            }
        }
    }

    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, self, PRIO_SUPERVISOR, PULSE_TIMER, 0);
    timer_t tid;
    struct itimerspec its = { { 0, TICK_NS }, { 0, TICK_NS } };
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 || timer_settime(tid, 0, &its, NULL) == -1) {
        perror("supervisor: timer");
        return 1;
    }
    printf("supervisor: watching %d processes\n", PROC_COUNT);

    union {
        uint16_t type;
        struct _pulse pulse;
        uint8_t raw[256];
    } msg;
    uint32_t tick = 0;
    for (;;) {
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(att->chid, &msg, sizeof msg, &info);
        if (rcvid == -1)
            continue;
        if (rcvid == 0) {
            switch (msg.pulse.code) {
            case PULSE_TIMER:
                check(now_ns(), ++tick);
                break;
            case PULSE_HEARTBEAT:
                if (msg.pulse.value.sival_int >= 0 && msg.pulse.value.sival_int < PROC_COUNT)
                    P[msg.pulse.value.sival_int].last_hb = now_ns();
                break;
            case PULSE_CHILD:
                on_child((pid_t)msg.pulse.value.sival_int);
                break;
            case _PULSE_CODE_DISCONNECT:
                ConnectDetach(msg.pulse.scoid);
                break;
            }
            continue;
        }
        if (msg.type == _IO_CONNECT)
            MsgReply(rcvid, EOK, NULL, 0);
        else if (msg.type == SUP_MSG_KILL_AI) {
            /* Demo control relayed by rover_io: same effect as `slay ai_planner`. */
            struct _client_info ci;
            if (ConnectClientInfo(info.scoid, &ci, 0) == -1 || ci.cred.euid != 0) {
                MsgError(rcvid, EPERM);
            } else {
                if (P[PROC_AI].pid > 0) {
                    event(SIM_EVENT_ALARM, "demo: killing ai_planner (pid %d)", P[PROC_AI].pid);
                    kill(P[PROC_AI].pid, SIGKILL);
                }
                MsgReply(rcvid, EOK, NULL, 0);
            }
        } else if (msg.type == SUP_MSG_HEARTBEAT && info.msglen == sizeof(sup_heartbeat_t)) {
            sup_heartbeat_t hb;
            memcpy(&hb, &msg, sizeof hb);
            /* Only the process we started for that slot may refresh it. */
            if (hb.id < PROC_COUNT && P[hb.id].pid == info.pid) {
                P[hb.id].last_hb = now_ns();
                MsgReply(rcvid, EOK, NULL, 0);
            } else {
                MsgError(rcvid, EPERM);
            }
        } else
            MsgError(rcvid, ENOSYS);
    }
}

/*
 * verifier: trusted navigation core (MVP: verifier + controller in one process).
 *
 * D2 scope:
 *   - Planner thread (low priority): every PLAN_PERIOD_MS, snapshot the map
 *     and pose, run the trusted A* with obstacle inflation, publish the path.
 *   - Control loop (high priority, 100 Hz timer pulse): pure pursuit on the
 *     newest path, written to /dev/rover/motor. Before every command it
 *     checks the gates below; any failure means a controlled stop (v = 0),
 *     which still feeds motor_rm's dead-man. If this process dies, the
 *     dead-man trips instead.
 *       link down, state older than 200 ms, scan older than 500 ms (Z6),
 *       rover collided, no goal, no safe path.
 *   - Measures the control period: max and p99 jitter go to the HUD.
 *
 * D3 adds trajectory verification of AI proposals (Z4) on the channel
 * "prudence/verifier".
 *
 * Usage: verifier [-P control_priority]
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#include "prudence_ipc.h"
#include "astar.h"
#include "pursuit.h"

#define CTL_PERIOD_NS    10000000L  /* 100 Hz */
#define PLAN_PERIOD_MS   500
#define STATE_STALE_MS   200
#define SCAN_STALE_MS    500
#define MAX_PATH         512
#define HIST_BUCKET_US   10
#define HIST_BUCKETS     1000       /* 0 .. 10 ms of jitter */

typedef enum {
    NAV_WAIT_LINK, NAV_STATE_STALE, NAV_SENSOR_STALE, NAV_COLLIDED, NAV_NO_GOAL,
    NAV_PLANNING, NAV_NO_PATH, NAV_DRIVING, NAV_GOAL_REACHED
} nav_state_t;

static const char *NAV_NAMES[] = {
    "WAIT LINK", "STATE STALE", "SENSOR STALE", "COLLIDED", "NO GOAL",
    "PLANNING", "NO SAFE PATH", "DRIVING", "GOAL REACHED"
};

static const sensor_shm_t *g_sens;
static const map_shm_t *g_map;
static int g_motor_fd = -1;
static int g_rio_coid = -1;

/* Published by the planner thread. */
static pthread_mutex_t g_plan_lock = PTHREAD_MUTEX_INITIALIZER;
static as_pt_t g_plan[MAX_PATH];
static int g_plan_n;
static int g_plan_result = AS_NO_PATH;
static uint32_t g_plan_version;
static uint32_t g_plan_goal_count;
static float g_plan_ms, g_plan_len;
static int g_plan_expanded;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void set_prio(int prio)
{
    struct sched_param sp = { .sched_priority = prio };
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0)
        fprintf(stderr, "verifier: priority %d: %s\n", prio, strerror(rc));
}

static const void *map_ro(const char *name, size_t size)
{
    int fd = shm_open(name, O_RDONLY, 0);
    if (fd < 0)
        return NULL;
    void *p = mmap(NULL, size, PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    return p == MAP_FAILED ? NULL : p;
}

static void to_sim(uint16_t type, const void *payload, uint32_t len)
{
    if (g_rio_coid < 0) {
        g_rio_coid = name_open(ROVER_IO_NAME, 0);
        if (g_rio_coid < 0)
            return;
    }
    rio_to_sim_t h = { RIO_MSG_TO_SIM, type, len };
    iov_t iov[2];
    SETIOV(&iov[0], &h, sizeof h);
    SETIOV(&iov[1], (void *)payload, len);
    if (MsgSendv(g_rio_coid, iov, 2, NULL, 0) == -1 && errno != ENOTCONN) {
        name_close(g_rio_coid);
        g_rio_coid = -1;
    }
}

static void event(int level, const char *text)
{
    uint8_t buf[200];
    size_t n = strlen(text);
    if (n > sizeof buf - 1)
        n = sizeof buf - 1;
    buf[0] = (uint8_t)level;
    memcpy(buf + 1, text, n);
    to_sim(SIM_EVENT, buf, (uint32_t)n + 1);
    printf("verifier: %s\n", text);
}

/* Everything the control loop needs from the sensors, read consistently. */
typedef struct {
    int link_up;
    sim_state_t st;
    uint64_t state_rx_ns, scan_rx_ns;
    sim_goal_t goal;
    uint32_t goal_count;
} snap_t;

static void read_sensors(snap_t *s)
{
    for (;;) {
        uint32_t v = seq_read_begin(&g_sens->seq);
        s->link_up = (int)g_sens->link_up;
        s->st = g_sens->state;
        s->state_rx_ns = g_sens->state_rx_ns;
        s->scan_rx_ns = g_sens->scan_rx_ns;
        s->goal = g_sens->goal;
        s->goal_count = g_sens->goal_count;
        if (!seq_read_retry(&g_sens->seq, v))
            return;
    }
}

/* ---- planner thread ----------------------------------------------------- */

static void *planner_thread(void *arg)
{
    (void)arg;
    set_prio(PRIO_PLANNER);
    static uint8_t cls[EM_N * EM_N];
    static as_pt_t path[MAX_PATH];

    for (;;) {
        snap_t s;
        read_sensors(&s);
        float x0, y0, cell;
        for (;;) {
            uint32_t v = seq_read_begin(&g_map->seq);
            memcpy(cls, g_map->map.cls, sizeof cls);
            x0 = g_map->map.x0;
            y0 = g_map->map.y0;
            cell = g_map->map.cell_m;
            if (!seq_read_retry(&g_map->seq, v))
                break;
        }

        if (s.goal_count > 0 && cell > 0.0f) {
            as_params_t p = { cls, x0, y0, cell, 0.75f, 1.1f, 4.0f, 1.3f, 4 };
            uint64_t t0 = now_ns();
            as_report_t r = as_plan(&p, s.st.x, s.st.y, s.goal.x, s.goal.y, path, MAX_PATH);
            float ms = (float)(now_ns() - t0) / 1e6f;

            pthread_mutex_lock(&g_plan_lock);
            g_plan_result = r.result;
            g_plan_n = r.result == AS_OK ? r.n : 0;
            memcpy(g_plan, path, sizeof(as_pt_t) * (size_t)g_plan_n);
            g_plan_goal_count = s.goal_count;
            g_plan_ms = ms;
            g_plan_len = r.length_m;
            g_plan_expanded = r.expanded;
            g_plan_version++;
            pthread_mutex_unlock(&g_plan_lock);
        }

        struct timespec ts = { 0, PLAN_PERIOD_MS * 1000000L };
        nanosleep(&ts, NULL);
    }
    return NULL;
}

/* ---- control loop ------------------------------------------------------- */

static nav_state_t g_nav = NAV_WAIT_LINK;
static as_pt_t g_path[MAX_PATH];
static int g_path_n, g_progress;
static uint32_t g_path_version, g_done_goal_count;
static uint32_t g_motor_seq;

static uint64_t g_last_tick_ns;
static uint32_t g_hist[HIST_BUCKETS + 1];
static uint32_t g_hist_n;
static uint32_t g_jitter_max_us;

static void record_period(uint64_t t)
{
    if (g_last_tick_ns) {
        int64_t period = (int64_t)(t - g_last_tick_ns);
        uint32_t jit = (uint32_t)(llabs(period - CTL_PERIOD_NS) / 1000);
        if (jit > g_jitter_max_us)
            g_jitter_max_us = jit;
        uint32_t b = jit / HIST_BUCKET_US;
        g_hist[b > HIST_BUCKETS ? HIST_BUCKETS : b]++;
        g_hist_n++;
    }
    g_last_tick_ns = t;
}

static uint32_t jitter_p99_us(void)
{
    uint32_t target = g_hist_n - g_hist_n / 100, acc = 0;
    for (int b = 0; b <= HIST_BUCKETS; b++) {
        acc += g_hist[b];
        if (acc >= target)
            return (uint32_t)b * HIST_BUCKET_US;
    }
    return HIST_BUCKETS * HIST_BUCKET_US;
}

static void motor_write(float v, float w)
{
    if (g_motor_fd < 0) {
        g_motor_fd = open(MOTOR_DEV, O_WRONLY);
        if (g_motor_fd < 0)
            return;
        event(SIM_EVENT_INFO, "opened " MOTOR_DEV);
    }
    motor_cmd_t c = { MOTOR_MAGIC, ++g_motor_seq, v, w };
    if (write(g_motor_fd, &c, sizeof c) != (ssize_t)sizeof c) {
        char m[96];
        snprintf(m, sizeof m, "motor write failed: %s", strerror(errno));
        event(SIM_EVENT_WARN, m);
        close(g_motor_fd);
        g_motor_fd = -1;
    }
}

static void set_nav(nav_state_t n)
{
    if (n == g_nav)
        return;
    int level = (n == NAV_DRIVING || n == NAV_GOAL_REACHED || n == NAV_PLANNING) ? SIM_EVENT_INFO
              : (n == NAV_NO_GOAL || n == NAV_WAIT_LINK) ? SIM_EVENT_INFO : SIM_EVENT_WARN;
    char m[80];
    snprintf(m, sizeof m, "nav: %s -> %s", NAV_NAMES[g_nav], NAV_NAMES[n]);
    g_nav = n;
    event(level, m);
}

static void control_tick(void)
{
    uint64_t t = now_ns();
    record_period(t);

    snap_t s;
    read_sensors(&s);
    float v = 0.0f, w = 0.0f;
    nav_state_t n;

    pthread_mutex_lock(&g_plan_lock);
    if (g_plan_version != g_path_version && g_plan_goal_count == s.goal_count) {
        g_path_version = g_plan_version;
        g_path_n = g_plan_n;
        memcpy(g_path, g_plan, sizeof(as_pt_t) * (size_t)g_path_n);
        g_progress = 0;
    }
    int plan_result = g_plan_result;
    uint32_t plan_goal = g_plan_goal_count;
    pthread_mutex_unlock(&g_plan_lock);

    if (!s.link_up)
        n = NAV_WAIT_LINK;
    else if ((t - s.state_rx_ns) / 1000000u > STATE_STALE_MS)
        n = NAV_STATE_STALE;
    else if ((t - s.scan_rx_ns) / 1000000u > SCAN_STALE_MS)
        n = NAV_SENSOR_STALE;
    else if (s.st.flags & SIM_STATE_COLLIDED)
        n = NAV_COLLIDED;
    else if (s.goal_count == 0)
        n = NAV_NO_GOAL;
    else if (g_done_goal_count == s.goal_count)
        n = NAV_GOAL_REACHED;
    else if (plan_goal != s.goal_count)
        n = NAV_PLANNING;
    else if (plan_result != AS_OK || g_path_n < 2)
        n = NAV_NO_PATH;
    else {
        pp_params_t pp = { 1.0f, 0.6f, 1.0f, 0.5f, 1.0f };
        pp_out_t o = pp_step(&pp, g_path, g_path_n, &g_progress, s.st.x, s.st.y, s.st.yaw);
        if (o.done) {
            g_done_goal_count = s.goal_count;
            n = NAV_GOAL_REACHED;
        } else {
            v = o.v;
            w = o.omega;
            n = NAV_DRIVING;
        }
    }
    set_nav(n);
    motor_write(v, w);
}

static void send_overlay(void)
{
    if (g_path_n >= 2 && g_nav == NAV_DRIVING) {
        static uint8_t buf[sizeof(sim_path_hdr_t) + MAX_PATH * 8];
        sim_path_hdr_t *h = (sim_path_hdr_t *)buf;
        h->kind = SIM_PATH_FALLBACK;
        h->verdict = SIM_VERDICT_ACCEPTED;
        h->n = (uint16_t)g_path_n;
        memcpy(buf + sizeof *h, g_path, 8u * (unsigned)g_path_n);
        to_sim(SIM_PATH, buf, (uint32_t)(sizeof *h + 8u * (unsigned)g_path_n));
    }
    float plan_ms, plan_len;
    int expanded;
    pthread_mutex_lock(&g_plan_lock);
    plan_ms = g_plan_ms;
    plan_len = g_plan_len;
    expanded = g_plan_expanded;
    pthread_mutex_unlock(&g_plan_lock);

    char st[256];
    int k = snprintf(st, sizeof st,
        "nav=%s;astar_ms=%.1f (%d nodes);path_m=%.1f;ctl_jitter_us=p99 %u / max %u",
        NAV_NAMES[g_nav], plan_ms, expanded, plan_len, jitter_p99_us(), g_jitter_max_us);
    to_sim(SIM_STATUS, st, (uint32_t)k);
}

int main(int argc, char **argv)
{
    int prio = PRIO_CONTROL, opt;
    while ((opt = getopt(argc, argv, "P:")) != -1) {
        if (opt == 'P') prio = atoi(optarg);
        else { fprintf(stderr, "usage: verifier [-P priority]\n"); return 2; }
    }
    setvbuf(stdout, NULL, _IOLBF, 0);

    while (!(g_sens = map_ro(SENSOR_SHM_NAME, sizeof(sensor_shm_t))) ||
           !(g_map = map_ro(MAP_SHM_NAME, sizeof(map_shm_t)))) {
        printf("verifier: waiting for rover_io and perception\n");
        sleep(1);
    }

    pthread_t ptid;
    if (pthread_create(&ptid, NULL, planner_thread, NULL) != 0) {
        perror("verifier: planner thread");
        return 1;
    }
    set_prio(prio);

    name_attach_t *att = name_attach(NULL, VERIFIER_NAME, 0);
    if (!att) {
        perror("verifier: name_attach");
        return 1;
    }
    int self = ConnectAttach(0, 0, att->chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, self, prio, PULSE_TIMER, 0);
    timer_t tid;
    struct itimerspec its = { { 0, CTL_PERIOD_NS }, { 0, CTL_PERIOD_NS } };
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 || timer_settime(tid, 0, &its, NULL) == -1) {
        perror("verifier: timer");
        return 1;
    }
    printf("verifier: control loop at %ld Hz, priority %d\n", 1000000000L / CTL_PERIOD_NS, prio);

    union {
        uint16_t type;
        struct _pulse pulse;
        uint8_t raw[1024];
    } msg;
    uint32_t ticks = 0;

    for (;;) {
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(att->chid, &msg, sizeof msg, &info);
        if (rcvid == -1) {
            if (errno != EINTR)
                perror("verifier: MsgReceive");
            continue;
        }
        if (rcvid == 0) {
            if (msg.pulse.code == PULSE_TIMER) {
                control_tick();
                if (++ticks % 50 == 0)
                    send_overlay();
            } else if (msg.pulse.code == _PULSE_CODE_DISCONNECT) {
                ConnectDetach(msg.pulse.scoid);
            }
            continue;
        }
        if (msg.type == _IO_CONNECT)
            MsgReply(rcvid, EOK, NULL, 0);
        else
            MsgError(rcvid, ENOSYS);
    }
}

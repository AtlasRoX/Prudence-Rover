/*
 * motor_rm: resource manager for /dev/rover/motor (trusted).
 *
 * The only path to the wheels. Zero-trust rules enforced here:
 *   Z2  open() is refused with EPERM unless the client runs as root, and only
 *       one client may hold it open for writing (EBUSY for the rest).
 *       Every refusal is logged with the client's pid and uid.
 *   Z3  write() must be exactly one motor_cmd_t with the right magic, a new
 *       sequence number and finite values within limits; else EINVAL.
 *   Z6  dead-man: if no valid command arrives for MOTOR_DEADMAN_MS, the
 *       wheels get an e-stop until commands resume. Closing the device (or
 *       the client dying, which closes it) has the same effect at once.
 *       The supervisor can also latch an e-stop with devctl(DCMD_MOTOR_ESTOP);
 *       while latched, valid writes are accepted but the wheels stay stopped.
 *
 * Commands go to the sim as SIM_CMD through rover_io.
 *
 * Usage: motor_rm [-P priority]
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "plog.h"
#include "prudence_ipc.h"

#define TICK_NS        10000000L   /* 10 ms watchdog tick */
#define ESTOP_EVERY    2           /* while stopped, resend e-stop every 2 ticks */
#define STATUS_EVERY   25          /* status line every 250 ms */

static resmgr_connect_funcs_t s_cfuncs;
static resmgr_io_funcs_t s_iofuncs;
static iofunc_attr_t s_attr;

static int s_open_count;
static uint32_t s_last_seq;
static uint64_t s_last_cmd_ns;
static float s_v, s_w;
static int s_deadman = 1;          /* stopped until the first valid command */
static uint32_t s_cmds, s_rejected, s_denied, s_deadman_trips;
static uint64_t s_tick;
static int s_rio_coid = -1;
static int s_sup_coid = -1;
static int s_latched;
static uint32_t s_latches;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void to_sim(uint16_t type, const void *payload, uint32_t len)
{
    if (s_rio_coid < 0) {
        s_rio_coid = name_open(ROVER_IO_NAME, 0);
        if (s_rio_coid < 0)
            return;
    }
    rio_to_sim_t h = { RIO_MSG_TO_SIM, type, len };
    iov_t iov[2];
    SETIOV(&iov[0], &h, sizeof h);
    SETIOV(&iov[1], (void *)payload, len);
    if (MsgSendv(s_rio_coid, iov, 2, NULL, 0) == -1 && errno != ENOTCONN) {
        name_close(s_rio_coid);
        s_rio_coid = -1;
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
    printf("motor_rm: %s\n", text);
    plog(level == SIM_EVENT_ALARM ? SLOG2_ERROR : level == SIM_EVENT_WARN ? SLOG2_WARNING : SLOG2_INFO, text);
}

static void send_cmd(float v, float w, int estop)
{
    sim_cmd_t c = { now_ns() / 1000u, v, w, estop ? SIM_CMD_ESTOP : 0u };
    to_sim(SIM_CMD, &c, sizeof c);
}

static void trip_deadman(const char *why)
{
    if (!s_deadman) {
        s_deadman = 1;
        s_deadman_trips++;
        char msg[120];
        snprintf(msg, sizeof msg, "DEAD-MAN: %s -> e-stop", why);
        event(SIM_EVENT_ALARM, msg);
    }
    s_v = s_w = 0.0f;
    send_cmd(0.0f, 0.0f, 1);
}

/* ---- resource manager handlers ---------------------------------------- */

static int motor_open(resmgr_context_t *ctp, io_open_t *msg, RESMGR_HANDLE_T *handle, void *extra)
{
    struct _client_info info;
    if (ConnectClientInfo(ctp->info.scoid, &info, 0) == -1)
        return EPERM;
    if (info.cred.euid != 0) {
        char m[120];
        s_denied++;
        snprintf(m, sizeof m, "DENIED open of %s by pid %d uid %d (EPERM)",
                 MOTOR_DEV, ctp->info.pid, (int)info.cred.euid);
        event(SIM_EVENT_ALARM, m);
        return EPERM;
    }
    int writing = (msg->connect.ioflag & _IO_FLAG_WR) != 0;
    if (writing && s_open_count > 0) {
        char m[120];
        s_denied++;
        snprintf(m, sizeof m, "DENIED second open of %s by pid %d (EBUSY)", MOTOR_DEV, ctp->info.pid);
        event(SIM_EVENT_WARN, m);
        return EBUSY;
    }
    int rc = iofunc_open_default(ctp, msg, handle, extra);
    if (rc == EOK && writing) {
        s_open_count++;
        s_last_seq = 0;
        printf("motor_rm: opened by pid %d\n", ctp->info.pid);
    }
    return rc;
}

static int motor_close(resmgr_context_t *ctp, void *reserved, RESMGR_OCB_T *ocb)
{
    if (((iofunc_ocb_t *)ocb)->ioflag & _IO_FLAG_WR) {
        if (s_open_count > 0)
            s_open_count--;
        trip_deadman("controller closed the motor device");
    }
    return iofunc_close_ocb_default(ctp, reserved, ocb);
}

static int motor_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK)
        return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;

    size_t nbytes = _IO_WRITE_GET_NBYTES(msg);
    motor_cmd_t c;
    if (nbytes != sizeof c) {
        s_rejected++;
        return EINVAL;
    }
    if (resmgr_msgget(ctp, &c, sizeof c, sizeof msg->i) != (ssize_t)sizeof c) {
        s_rejected++;
        return EIO;
    }
    if (c.magic != MOTOR_MAGIC || c.seq <= s_last_seq || !isfinite(c.v) || !isfinite(c.omega) ||
        fabsf(c.v) > MOTOR_V_MAX || fabsf(c.omega) > MOTOR_W_MAX) {
        s_rejected++;
        return EINVAL;
    }

    s_last_seq = c.seq;
    s_last_cmd_ns = now_ns();
    s_v = c.v;
    s_w = c.omega;
    s_cmds++;
    tev(TEV_MOTOR_CMD, (int)c.seq, s_latched);
    if (s_deadman) {
        s_deadman = 0;
        event(SIM_EVENT_INFO, "motor commands flowing, dead-man armed");
    }
    if (s_latched)
        send_cmd(0.0f, 0.0f, 1);
    else
        send_cmd(c.v, c.omega, 0);

    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    return EOK;
}

static int motor_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != _RESMGR_DEFAULT)
        return status;
    if (msg->i.dcmd != DCMD_MOTOR_ESTOP)
        return ENOSYS;
    if (msg->i.nbytes < sizeof(uint32_t))
        return EINVAL;
    struct _client_info info;
    if (ConnectClientInfo(ctp->info.scoid, &info, 0) == -1 || info.cred.euid != 0)
        return EPERM;

    uint32_t on = *(uint32_t *)_DEVCTL_DATA(msg->i);
    if (on && !s_latched) {
        s_latched = 1;
        s_latches++;
        event(SIM_EVENT_ALARM, "E-STOP latched by supervisor");
        send_cmd(0.0f, 0.0f, 1);
    } else if (!on && s_latched) {
        s_latched = 0;
        event(SIM_EVENT_INFO, "e-stop released by supervisor");
    }
    memset(&msg->o, 0, sizeof msg->o);
    return _RESMGR_PTR(ctp, &msg->o, sizeof msg->o);
}

/* 10 ms tick: the dead-man check, and a status line now and then. */
static int tick(message_context_t *ctp, int code, unsigned flags, void *handle)
{
    (void)ctp; (void)code; (void)flags; (void)handle;
    s_tick++;
    uint64_t age_ms = (now_ns() - s_last_cmd_ns) / 1000000u;
    if (!s_deadman && age_ms > MOTOR_DEADMAN_MS) {
        char why[64];
        snprintf(why, sizeof why, "no command for %llu ms", (unsigned long long)age_ms);
        trip_deadman(why);
    } else if ((s_deadman || s_latched) && s_tick % ESTOP_EVERY == 0) {
        send_cmd(0.0f, 0.0f, 1);
    }
    if (s_tick % 10 == 0)
        heartbeat(&s_sup_coid, PROC_MOTOR_RM);
    if (s_tick % STATUS_EVERY == 0) {
        char st[200];
        int n = snprintf(st, sizeof st,
            "motor=%s;motor_cmds=%u;motor_rejected=%u;motor_denied=%u;deadman_trips=%u;estop_latches=%u",
            s_latched ? "E-STOP (latched)" : s_deadman ? "E-STOP (dead-man)" : "OK",
            s_cmds, s_rejected, s_denied, s_deadman_trips, s_latches);
        to_sim(SIM_STATUS, st, (uint32_t)n);
    }
    return 0;
}

int main(int argc, char **argv)
{
    int prio = PRIO_MOTOR_RM, opt;
    while ((opt = getopt(argc, argv, "P:")) != -1) {
        if (opt == 'P') prio = atoi(optarg);
        else { fprintf(stderr, "usage: motor_rm [-P priority]\n"); return 2; }
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    plog_init("motor_rm");
    struct sched_param sp = { .sched_priority = prio };
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0)
        fprintf(stderr, "motor_rm: priority %d: %s\n", prio, strerror(rc));

    dispatch_t *dpp = dispatch_create();
    if (!dpp) {
        perror("motor_rm: dispatch_create");
        return 1;
    }
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &s_cfuncs, _RESMGR_IO_NFUNCS, &s_iofuncs);
    s_cfuncs.open = motor_open;
    s_iofuncs.write = motor_write;
    s_iofuncs.close_ocb = motor_close;
    s_iofuncs.devctl = motor_devctl;
    /* Owner root, write-only for root: the file mode agrees with the uid check. */
    iofunc_attr_init(&s_attr, S_IFCHR | 0200, NULL, NULL);

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;
    if (resmgr_attach(dpp, &rattr, MOTOR_DEV, _FTYPE_ANY, 0, &s_cfuncs, &s_iofuncs, &s_attr) == -1) {
        perror("motor_rm: resmgr_attach");
        return 1;
    }

    int code = pulse_attach(dpp, MSG_FLAG_ALLOC_PULSE, 0, tick, NULL);
    int coid = message_connect(dpp, MSG_FLAG_SIDE_CHANNEL);
    if (code == -1 || coid == -1) {
        perror("motor_rm: pulse_attach");
        return 1;
    }
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, prio, code, 0);
    timer_t tid;
    struct itimerspec its = { { 0, TICK_NS }, { 0, TICK_NS } };
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 || timer_settime(tid, 0, &its, NULL) == -1) {
        perror("motor_rm: timer");
        return 1;
    }

    printf("motor_rm: %s ready, dead-man %d ms\n", MOTOR_DEV, MOTOR_DEADMAN_MS);
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            perror("motor_rm: dispatch_block");
            return 1;
        }
        dispatch_handler(ctp);
    }
}

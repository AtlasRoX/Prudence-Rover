/*
 * motor_gate_one_writer: the codelab's motor_gate with the solution to
 * "Try next" exercise 1: only one process may hold the motor open for
 * writing. Changes from src/motor_gate.c are marked "Solution".
 *
 * motor_gate: a QNX resource manager that is the only way to the "motor".
 *
 * Codelab step 2 and 4. It shows:
 *   - resmgr_attach(): a path in the namespace (/dev/codelab/motor) served
 *     by this process;
 *   - ConnectClientInfo(): who is calling, from the kernel, not from the
 *     message, so a client cannot lie about it;
 *   - checked writes: exactly one command struct with a new sequence number
 *     and values in range, or EINVAL;
 *   - a dead-man timer: a timer pulse every 10 ms; no valid command for
 *     50 ms means e-stop.
 *
 * Build:  qcc -Vgcc_ntox86_64 -o motor_gate motor_gate.c
 * Run:    ./motor_gate &        (as root)
 */
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <sys/stat.h>
#include <time.h>

#include "../src/codelab.h"

#define TICK_NS     10000000L   /* 10 ms */
#define DEADMAN_MS  50

static resmgr_connect_funcs_t s_cfuncs;
static resmgr_io_funcs_t s_iofuncs;
static iofunc_attr_t s_attr;
static uint32_t s_last_seq;
static uint64_t s_last_ns;
static int s_stopped = 1;
static int s_writers;      /* solution: opens for writing */

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

/* open(): only root may open the motor. The kernel tells us who the client
 * is; the client cannot fake it. */
static int gate_open(resmgr_context_t *ctp, io_open_t *msg, RESMGR_HANDLE_T *handle, void *extra)
{
    struct _client_info info;
    if (ConnectClientInfo(ctp->info.scoid, &info, 0) == -1)
        return EPERM;
    if (info.cred.euid != 0) {
        printf("motor_gate: DENIED open by pid %d uid %d\n", ctp->info.pid, (int)info.cred.euid);
        return EPERM;
    }
    /* Solution: one writer at a time. Opens without write access (ls, stat)
     * are still allowed; a second open for writing is refused. */
    int writing = (msg->connect.ioflag & _IO_FLAG_WR) != 0;
    if (writing && s_writers > 0) {
        printf("motor_gate: DENIED second writer, pid %d (EBUSY)\n", ctp->info.pid);
        return EBUSY;
    }
    int rc = iofunc_open_default(ctp, msg, handle, extra);
    if (rc == EOK && writing) {
        s_writers++;
        s_last_seq = 0;   /* a new writer starts its own sequence */
    }
    printf("motor_gate: open by pid %d (root%s)\n", ctp->info.pid, writing ? ", writer" : "");
    return rc;
}

/* Solution: when the writer closes (or dies), free the slot and stop. */
static int gate_close(resmgr_context_t *ctp, void *reserved, RESMGR_OCB_T *ocb)
{
    if (((iofunc_ocb_t *)ocb)->ioflag & _IO_FLAG_WR) {
        if (s_writers > 0)
            s_writers--;
        if (!s_stopped) {
            s_stopped = 1;
            printf("motor_gate: E-STOP, the writer closed the device\n");
        }
    }
    return iofunc_close_ocb_default(ctp, reserved, ocb);
}

/* write(): one motor_cmd_t, checked field by field. */
static int gate_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK)
        return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;

    size_t nbytes = _IO_WRITE_GET_NBYTES(msg);
    motor_cmd_t c;
    if (nbytes != sizeof c || resmgr_msgget(ctp, &c, sizeof c, sizeof msg->i) != (ssize_t)sizeof c)
        return EINVAL;
    if (c.magic != MOTOR_MAGIC || c.seq <= s_last_seq || !isfinite(c.v) || fabsf(c.v) > V_MAX)
        return EINVAL;

    s_last_seq = c.seq;
    s_last_ns = now_ns();
    if (s_stopped) {
        s_stopped = 0;
        printf("motor_gate: commands flowing, v = %.2f m/s\n", c.v);
    }
    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    return EOK;
}

/* Every 10 ms: no valid command for DEADMAN_MS means stop the wheels. */
static int tick(message_context_t *ctp, int code, unsigned flags, void *handle)
{
    (void)ctp; (void)code; (void)flags; (void)handle;
    if (!s_stopped && now_ns() - s_last_ns > DEADMAN_MS * 1000000ull) {
        s_stopped = 1;
        printf("motor_gate: E-STOP, no command for %d ms\n", DEADMAN_MS);
    }
    return 0;
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    dispatch_t *dpp = dispatch_create();
    if (!dpp) {
        perror("dispatch_create");
        return 1;
    }
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &s_cfuncs, _RESMGR_IO_NFUNCS, &s_iofuncs);
    s_cfuncs.open = gate_open;
    s_iofuncs.write = gate_write;
    s_iofuncs.close_ocb = gate_close;   /* solution */
    iofunc_attr_init(&s_attr, S_IFCHR | 0222, NULL, NULL);

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;
    if (resmgr_attach(dpp, &rattr, MOTOR_PATH, _FTYPE_ANY, 0, &s_cfuncs, &s_iofuncs, &s_attr) == -1) {
        perror("resmgr_attach");
        return 1;
    }

    /* The dead-man tick: a timer that sends a pulse to our own channel. */
    int code = pulse_attach(dpp, MSG_FLAG_ALLOC_PULSE, 0, tick, NULL);
    int coid = message_connect(dpp, MSG_FLAG_SIDE_CHANNEL);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, SIGEV_PULSE_PRIO_INHERIT, code, 0);
    timer_t tid;
    struct itimerspec its = { { 0, TICK_NS }, { 0, TICK_NS } };
    if (code == -1 || coid == -1 || timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 ||
        timer_settime(tid, 0, &its, NULL) == -1) {
        perror("timer");
        return 1;
    }

    printf("motor_gate: %s ready, dead-man %d ms\n", MOTOR_PATH, DEADMAN_MS);
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            perror("dispatch_block");
            return 1;
        }
        dispatch_handler(ctp);
    }
}

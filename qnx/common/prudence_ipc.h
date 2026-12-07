/*
 * Names, shared-memory layouts and message formats shared by the PRUDENCE
 * processes on QNX.
 *
 * Data flow (D1):
 *   sim --TCP--> rover_io --shm "/prudence_sensors" + pulse--> perception
 *   perception --shm "/prudence_map"--> verifier, ai_planner (read-only)
 *   perception --MsgSend RIO_MSG_TO_SIM--> rover_io --TCP--> sim overlay
 *
 * Shared memory uses a seqlock: one writer, any number of readers, readers
 * never block the writer. Readers copy, then retry if the sequence moved.
 */
#ifndef PRUDENCE_IPC_H
#define PRUDENCE_IPC_H

#include <sched.h>
#include <stdint.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "sim_protocol.h"
#include "elevmap.h"

/* name_attach() names, under /dev/name/local/ */
#define ROVER_IO_NAME   "prudence/rover_io"
#define PERCEPTION_NAME "prudence/perception"

#define VERIFIER_NAME   "prudence/verifier"

/* Scheduling priorities (SCHED_FIFO). Higher runs first. */
#define PRIO_MOTOR_RM    55
#define PRIO_CONTROL     50   /* verifier control loop, 100 Hz           */
#define PRIO_ROVER_IO    45
#define PRIO_PERCEPTION  30
#define PRIO_PLANNER     20   /* verifier A* thread                      */

/* ---- /dev/rover/motor (motor_rm) -------------------------------------- */

#define MOTOR_DEV        "/dev/rover/motor"
#define MOTOR_MAGIC      0x52544F4Du  /* bytes "MOTR" */
#define MOTOR_DEADMAN_MS 50           /* no write for this long: e-stop (Z6) */
#define MOTOR_V_MAX      1.0f
#define MOTOR_W_MAX      1.2f

/* The only thing a client may write(): exactly one of these per call. */
typedef struct {
    uint32_t magic;   /* MOTOR_MAGIC                      */
    uint32_t seq;     /* increasing; repeats are rejected */
    float    v;       /* m/s, |v| <= MOTOR_V_MAX          */
    float    omega;   /* rad/s, |omega| <= MOTOR_W_MAX    */
} motor_cmd_t;

/* Pulse codes */
#define PULSE_SCAN   (_PULSE_CODE_MINAVAIL + 1) /* value = scan_count */
#define PULSE_TIMER  (_PULSE_CODE_MINAVAIL + 2)

/* ---- seqlock ---------------------------------------------------------- */

static inline void seq_write_begin(volatile uint32_t *s)
{
    __atomic_add_fetch(s, 1, __ATOMIC_SEQ_CST); /* odd: write in progress */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
}

static inline void seq_write_end(volatile uint32_t *s)
{
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    __atomic_add_fetch(s, 1, __ATOMIC_SEQ_CST); /* even: stable */
}

/* Readers never spin: a high-priority reader spinning on an odd sequence
 * would starve a lower-priority writer on a single CPU (sched_yield() only
 * yields to equal priority). Read, then check; on failure retry a bounded
 * number of times or keep the previous snapshot. */
static inline uint32_t seq_read_begin(const volatile uint32_t *s)
{
    return __atomic_load_n(s, __ATOMIC_SEQ_CST);
}

/* Non-zero if the data read since seq_read_begin() may be torn. */
static inline int seq_read_retry(const volatile uint32_t *s, uint32_t v)
{
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    return (v & 1u) || __atomic_load_n(s, __ATOMIC_SEQ_CST) != v;
}

/* ---- /prudence_sensors, written by rover_io ---------------------------- */

#define SENSOR_SHM_NAME   "/prudence_sensors"
#define SENSOR_MAX_POINTS 4096

typedef struct {
    volatile uint32_t seq;
    uint32_t link_up;          /* sim connected                              */
    uint32_t world_seed;
    float    world_size_m;
    uint32_t reset_count;      /* bumps on HELLO/RESET: consumers drop state */

    sim_state_t state;
    uint64_t    state_rx_ns;   /* CLOCK_MONOTONIC on QNX when received       */
    uint32_t    state_count;

    sim_goal_t  goal;
    uint32_t    goal_count;

    sim_scan_hdr_t scan;
    uint64_t       scan_rx_ns;
    uint32_t       scan_count;
    sim_point_t    pts[SENSOR_MAX_POINTS]; /* with terrain label and confidence */

    uint32_t bad_frames;       /* rejected by validation (Z3)                */

    sim_power_t power;         /* battery and solar telemetry                */
    uint64_t    power_rx_ns;   /* 0 = no power telemetry yet                 */

    /* Orbital map of the area (planning prior only, never verified against) */
    uint32_t           orbital_count; /* bumps on every new orbital map; 0 = none */
    sim_map_hdr_t      orbital;
    sim_orbital_cell_t orb[SIM_ORBITAL_MAX_N * SIM_ORBITAL_MAX_N];
} sensor_shm_t;

/* ---- /prudence_map, written by perception ------------------------------ */

#define MAP_SHM_NAME "/prudence_map"

typedef struct {
    volatile uint32_t seq;
    uint32_t  reset_count;     /* copy of sensor_shm_t.reset_count           */
    uint32_t  scans;           /* scans integrated since the last reset      */
    uint64_t  update_ns;       /* when the last scan was integrated          */
    uint64_t  scan_rx_ns;      /* when rover_io received that scan           */
    float     rover_x, rover_y;
    elevmap_t map;
} map_shm_t;

/* ---- messages to rover_io ---------------------------------------------- */

/* Above _IO_MAX so it can never be confused with a resource-manager message. */
#define RIO_MSG_TO_SIM 0x2001

/* Ask rover_io to forward one frame to the simulator. Only SIM_PATH,
 * SIM_STATUS, SIM_EVENT and SIM_MAP are accepted, and only from root. */
typedef struct {
    uint16_t type;      /* RIO_MSG_TO_SIM */
    uint16_t sim_type;
    uint32_t len;       /* payload bytes that follow */
} rio_to_sim_t;

/* ---- supervisor and heartbeats ------------------------------------------ */

#define SUPERVISOR_NAME "prudence/supervisor"
#define PRIO_SUPERVISOR 63
#define PRIO_AI         10    /* untrusted: lowest real-time priority (Z1) */
#define AI_UID          1000
#define AI_GID          1000

#define PULSE_HEARTBEAT (_PULSE_CODE_MINAVAIL + 3) /* value = enum proc_id */
#define PULSE_CHILD     (_PULSE_CODE_MINAVAIL + 4) /* value = pid that exited */

enum proc_id { PROC_ROVER_IO, PROC_PERCEPTION, PROC_MOTOR_RM, PROC_VERIFIER, PROC_AI, PROC_COUNT };

/* Send a heartbeat pulse; cheap, never blocks. Keep *coid at -1 initially. */
static inline void heartbeat(int *coid, int id)
{
    if (*coid < 0)
        *coid = name_open(SUPERVISOR_NAME, 0);
    if (*coid >= 0 && MsgSendPulse(*coid, -1, PULSE_HEARTBEAT, id) == -1) {
        name_close(*coid);
        *coid = -1;
    }
}

/* Heartbeat as a message, for the unprivileged AI: QNX refuses pulses from
 * uid 1000 to a root process (EPERM, the same rule as kill()). The
 * supervisor accepts it only if the sender's pid is the one it started for
 * that id, so no process can keep another one "alive". */
#define SUP_MSG_HEARTBEAT 0x2201
typedef struct {
    uint16_t type;  /* SUP_MSG_HEARTBEAT */
    uint16_t id;    /* enum proc_id      */
} sup_heartbeat_t;

/* Demo control (rover_io -> supervisor, root only): kill the AI planner,
 * as `slay ai_planner` would. */
#define SUP_MSG_KILL_AI 0x2202

static inline void heartbeat_msg(int *coid, int id)
{
    if (*coid < 0)
        *coid = name_open(SUPERVISOR_NAME, 0);
    sup_heartbeat_t m = { SUP_MSG_HEARTBEAT, (uint16_t)id };
    if (*coid >= 0 && MsgSend(*coid, &m, sizeof m, NULL, 0) == -1) {
        name_close(*coid);
        *coid = -1;
    }
}

/* ---- e-stop latch on /dev/rover/motor (supervisor -> motor_rm) ---------- */

#include <devctl.h>
/* data: uint32_t, 1 = latch e-stop, 0 = release. Root only. */
#define DCMD_MOTOR_ESTOP __DIOT(_DCMD_MISC, 0x50, uint32_t)

/* ---- AI proposals (ai_planner -> verifier, channel VERIFIER_NAME) ------- */

#define VER_MSG_PROPOSAL 0x2101
#define AI_MAX_PTS       64

typedef struct {
    float x, y, v;   /* world frame, m and m/s */
} traj_pt_t;

typedef struct {
    uint16_t  type;  /* VER_MSG_PROPOSAL                         */
    uint16_t  n;     /* points that follow, 2..AI_MAX_PTS        */
    uint32_t  seq;   /* must increase                            */
    uint64_t  t_ns;  /* CLOCK_MONOTONIC when made; must be fresh */
    traj_pt_t pts[AI_MAX_PTS];
} ai_proposal_t;

#define AI_PROPOSAL_HDR ((size_t)&((ai_proposal_t *)0)->pts)

/* Verdict codes beyond the trajectory checks (enum vf_reason). */
enum ai_verdict_code {
    AI_V_RATE_LIMITED = 100,
    AI_V_REPLAY       = 101,
    AI_V_STALE        = 102,
    AI_V_BAD_SIZE     = 103,
    AI_V_NO_STATE     = 104
};

typedef struct {
    int32_t accepted;  /* 1 if the trajectory will be executed       */
    int32_t reason;    /* enum vf_reason or enum ai_verdict_code     */
    float   value, limit;
} ai_verdict_t;

#endif

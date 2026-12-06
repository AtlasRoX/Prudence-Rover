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

static inline uint32_t seq_read_begin(const volatile uint32_t *s)
{
    uint32_t v;
    while ((v = __atomic_load_n(s, __ATOMIC_SEQ_CST)) & 1u)
        sched_yield();
    return v;
}

/* Non-zero if the data read since seq_read_begin() may be torn. */
static inline int seq_read_retry(const volatile uint32_t *s, uint32_t v)
{
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    return __atomic_load_n(s, __ATOMIC_SEQ_CST) != v;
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
    float          pts[SENSOR_MAX_POINTS][3];

    uint32_t bad_frames;       /* rejected by validation (Z3)                */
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

#endif

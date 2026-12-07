/*
 * Formats shared by the PRUDENCE processes on QNX and by the host tools
 * (bbdump, mkmodel): plain C, no QNX headers.
 */
#ifndef PRUDENCE_FMT_H
#define PRUDENCE_FMT_H

#include <stdint.h>

/* ---- navigation states (verifier), also in the black box ----------------- */

typedef enum {
    NAV_WAIT_LINK, NAV_STATE_STALE, NAV_SENSOR_STALE, NAV_MAP_STALE, NAV_COLLIDED, NAV_NO_GOAL,
    NAV_PLANNING, NAV_LOOKING, NAV_NO_PATH, NAV_TTC_STOP, NAV_DRIVING, NAV_GOAL_REACHED,
    NAV_SLIP_STOP, NAV_TILT_STOP, NAV_RECOVERING, NAV_STUCK, NAV_DIG_IN, NAV_LOW_POWER,
    NAV_COUNT
} nav_state_t;
static const char *const NAV_NAMES[NAV_COUNT] __attribute__((unused)) = {
    "WAIT LINK", "STATE STALE", "SENSOR STALE", "MAP STALE", "COLLIDED", "NO GOAL",
    "PLANNING", "LOOKING", "NO SAFE PATH", "TTC STOP", "DRIVING", "GOAL REACHED",
    "SLIP STOP", "TILT STOP", "RECOVERING", "STUCK", "DIG-IN STOP", "LOW POWER"
};

/* ---- black box: /prudence_blackbox ----------------------------------------
 * A flight recorder. The verifier writes one record per control cycle
 * (100 Hz) into a ring of the last BB_N cycles. The supervisor creates the
 * shared memory and keeps it mapped, so the ring outlives a verifier crash;
 * on every e-stop, crash or kill it saves the ring to
 * BB_DIR/bb_<n>_<reason>.pbb for post-mortem analysis (bbdump turns a file
 * into CSV). Root only (mode 0600). */

#define BB_SHM_NAME "/prudence_blackbox"
#define BB_DIR      "/data/prudence/blackbox"
#define BB_N        1024         /* 10.24 s at 100 Hz */
#define BB_MAGIC    0x31424250u  /* "PBB1" */
#define BB_KEEP     20           /* files kept; the oldest is removed */

enum { BB_F_LINK = 1, BB_F_COLLIDED = 2, BB_F_GUARD = 4, BB_F_RECOVER = 8, BB_F_AI_REJECT = 16 };

typedef struct {
    uint64_t t_ns;               /* CLOCK_MONOTONIC                        */
    float    x, y, yaw, pitch, roll;
    float    v_meas, v_cmd, w_cmd; /* measured speed, commanded v and omega */
    float    slip, soc;          /* soc < 0: no power telemetry            */
    uint32_t ai_ok, ai_rej;      /* AI verdicts so far                     */
    uint16_t nav, src;           /* nav_state_t, 0 none / 1 AI / 2 A*      */
    uint16_t jit_us, flags;      /* control period error, BB_F_*           */
} bb_rec_t;

typedef struct {
    uint32_t magic;              /* BB_MAGIC                               */
    uint32_t rec_size;           /* sizeof(bb_rec_t)                       */
    volatile uint32_t head;      /* records written so far; newest = head-1 */
    uint32_t pad;
    bb_rec_t rec[BB_N];
} bb_shm_t;

/* Saved file: this header, then count records, oldest first. */
typedef struct {
    uint32_t magic;              /* BB_MAGIC                               */
    uint32_t rec_size;
    uint32_t count;
    uint32_t seq;                /* dump number since boot                 */
    uint64_t t_ns;               /* when saved                             */
    char     reason[96];
} bb_file_hdr_t;

/* ---- AI model hot-swap: /prudence_model ------------------------------------
 * A model is a .pmdl file (model_hdr_t, then the float weights W1 B1 W2 B2
 * W3 B3, row-major) and a detached signature, <file>.sig: ECDSA P-256 over
 * SHA-256 of the whole file. Only the supervisor (trusted) loads models: it
 * checks the signature with qcrypto against the public key compiled into
 * it, checks the header and every weight, then publishes the weights in
 * the shared memory below, which the AI can only read. A new model is on
 * probation: if the verifier rejects too many of its paths, the supervisor
 * rolls back to the previous model on its own. */

#define MODEL_SHM_NAME "/prudence_model"
#define MODEL_MAGIC    0x4C444D50u   /* "PMDL" */
#define MODEL_VERSION  1
#define MODEL_DIR      "/data/prudence/models"

typedef struct {
    uint32_t magic;              /* MODEL_MAGIC                            */
    uint32_t version;            /* MODEL_VERSION                          */
    uint32_t nin, h1, h2, nout;  /* must match the built-in network        */
    uint32_t model_id;           /* > 0                                    */
    uint32_t nfloats;            /* weights that follow                    */
    char     info[96];           /* NUL-terminated description             */
} model_hdr_t;

#endif

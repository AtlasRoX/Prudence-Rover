/*
 * verifier: the trusted core. Only verified trajectories reach the motors.
 *
 * Threads, highest priority first:
 *   control  (68) 100 Hz timer on a private channel. Picks the trajectory to
 *                 follow, runs the stop gates and the time-to-collision
 *                 monitor, and writes /dev/rover/motor. Never blocks on
 *                 the AI or the planner.
 *   planner  (20) every 500 ms (or sooner when asked): trusted A*, speed
 *                 profile, then the same verification as AI proposals.
 *   ai       (10) channel "prudence/verifier". Untrusted proposals: size,
 *                 rate, sequence and freshness checks (Z3), then the
 *                 trajectory checks (Z4). Runs at the AI's own low priority,
 *                 so a flood cannot delay the control loop, and under
 *                 SCHED_SPORADIC: at most AI_SS_BUDGET_MS of CPU per
 *                 AI_SS_PERIOD_MS at that priority, then it drops below
 *                 everything else until the budget is replenished.
 *
 * Every control cycle goes to the black box (/prudence_blackbox, see
 * prudence_fmt.h), every AI verdict to the supervisor (model probation),
 * and the cycle, proposal and plan boundaries to the kernel trace
 * (TraceEvent user events).
 *
 * Source of the executed trajectory: a fresh accepted AI proposal, else the
 * verified A* fallback (Z5), else stop. Stop gates (Z6): link down, state
 * older than 200 ms, scan older than 500 ms, map older than 500 ms,
 * collision, no goal.
 *
 * Usage: verifier [-P control_priority]
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#include "plog.h"
#include "prudence_ipc.h"
#include "astar.h"
#include "pursuit.h"
#include "verify.h"
#include "trav.h"
#include "energy.h"

#define CTL_PERIOD_NS   10000000L   /* 100 Hz */
#define PLAN_PERIOD_MS  500
#define STATE_STALE_MS  200
#define SCAN_STALE_MS   500
#define MAP_STALE_MS    500
#define AI_FRESH_MS     1000        /* an accepted proposal is followed this long */
#define ASTAR_FRESH_MS  1500
#define AI_MAX_AGE_MS   200         /* proposal timestamp must be this fresh      */
#define AI_RATE_HZ      10.0
#define AI_BURST        5.0
#define AI_STREAK       3           /* accepted in a row before the AI takes over again */
#define AI_AGREE_RAD    1.05f       /* AI path must head within 60 deg of the route */
#define GOAL_TOL_M      0.5f
#define LOOK_TIMEOUT_MS 3000
#define HIST_BUCKET_US  10
#define HIST_BUCKETS    1000
#define AI_SS_PERIOD_MS 100         /* sporadic server for the AI thread     */
#define AI_SS_BUDGET_MS 20
#define AI_SS_LOW_PRIO  5

enum { SRC_NONE, SRC_AI, SRC_ASTAR };
static const char *SRC_NAMES[] = { "none", "AI (verified)", "A* fallback (verified)" };

/* nav_state_t and NAV_NAMES: prudence_fmt.h (the black box records them). */

/* Mobility monitor */
#define SLIP_HOLD_MS     700    /* measured slip above TV_SLIP_STOP this long: stop   */
#define TILT_STOP_DEG    25.0f  /* body roll or pitch beyond this: stop and back off  */
#define KEEPOUT_R_M      1.0f
#define RECOVER_M        2.0f   /* back out this far along the rover's own tracks     */
#define RECOVER_V        0.2f
#define RECOVER_MAX      4      /* per goal; then hold and ask for help               */
#define RECOVER_TIMEOUT_MS 15000
#define CRUMB_MAX        160
#define CRUMB_STEP_M     0.15f

/* Dig-in: slip that never reaches the stop limit but goes on and on (Spirit
 * at Troy, Opportunity at Purgatory) digs the wheels in. Count the wheel
 * travel lost to slip, less DIGIN_CREDIT of the progress made: it grows
 * while slip stays above 1/3, and DIGIN_LIMIT_M of it stops the rover. */
#define DIGIN_LIMIT_M    1.0f
#define DIGIN_CREDIT     0.5f
/* Sinkage: the body height from visual odometry against the ground height
 * the cameras mapped before the wheels got there. It catches what slip
 * alone misses: crusted sand that digs the wheels in at moderate slip
 * (Spirit at Troy sank at slip that looked survivable). The rover is stuck
 * for good at about 0.12 m (wheel radius 0.20 m); stop at SINK_STOP_M while
 * backing out along the tracks still lifts the wheels. */
#define SINK_STOP_M      0.08f
#define SINK_R_M         0.55f   /* ground under the wheels: cells this close  */

/* Boxed in: no safe path for RETRACE_AFTER_MS. Back up along the rover's
 * own tracks (ground it has crossed) and look again from there: new scans
 * from a new place often open a way. RETRACE_MAX per goal, then hold. */
#define RETRACE_AFTER_MS 6000
#define RETRACE_M        4.0f
#define RETRACE_MAX      2
#define RETRACE_TIMEOUT_MS 35000

/* Wheel wear: Curiosity's wheels were holed by sharp rocks, and since 2017
 * its drivers route around that ground. Estimate wear from the terrain
 * driven over (metres of gravel or equivalent) and make sharp ground cost
 * more as it builds up: up to (1 + WEAR_GAIN) at WEAR_REF_M. The reference
 * is scaled down for runs of minutes, not years. */
#define WEAR_REF_M       100.0f
#define WEAR_GAIN        1.0f

/* Power: telemetry older than this is a fault, not "unlimited power". */
#define POWER_STALE_MS   5000

static const sensor_shm_t *g_sens;
static const map_shm_t *g_map;
static vf_limits_t g_lim;
static int g_rio_coid = -1;
static uint32_t g_belly_rejects;   /* checks failed for high-centring (atomic) */

/* ---- shared between threads, under g_lock ------------------------------- */

typedef struct {
    vf_pt_t  pts[VF_MAX_PTS];
    int      n;
    int      ok;          /* verified                                */
    int      reason;      /* vf_reason of the last verification      */
    float    look_x, look_y; /* where unknown terrain blocked it     */
    uint64_t t_ns;
    uint32_t version;
    uint32_t goal_count;
} traj_t;

/* Keep-out zones: where the rover slipped or tilted too far. Set by the
 * control thread; the planner and every check (g_lim.keepout) avoid them. */
static uint8_t g_keepout[EM_N * EM_N];
#define KEEP_MAX 32
static vf_pt_t g_keep_xy[KEEP_MAX];
static int g_keep_n;

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_replan;   /* CLOCK_MONOTONIC: set up in main() */
static traj_t g_astar, g_ai;
static float g_astar_ms, g_verify_ms;
static uint32_t g_ai_ok, g_ai_rej, g_ai_limited, g_ai_bad;
static int g_ai_streak;   /* consecutive accepted AI proposals */
static int g_ai_eff;      /* the last accepted AI path is about as efficient as the route */
static uint32_t g_ai_ineff;  /* safe AI paths not driven because they waste distance */
static uint32_t g_ai_disagree;   /* control ticks the AI's path went against the route */
#define GUARD_MARGIN_M  0.10f   /* clearance guard: body radius + this */
#define GUARD_AHEAD_M   0.20f
static uint64_t g_guard_ns;
static uint32_t g_guard_stops;   /* times the guard took over */
static int g_guard_on;
static char g_last_reject[96] = "-";
static char g_plan_why[96] = "-";   /* why the last A* plan is not usable, or "ok" */

/* ---- helpers ----------------------------------------------------------- */

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static uint64_t ms_since(uint64_t t)
{
    uint64_t n = now_ns();
    return n > t ? (n - t) / 1000000u : 0;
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

/* rover_io connection, shared by all threads. */
static pthread_mutex_t g_rio_lock = PTHREAD_MUTEX_INITIALIZER;

static void to_sim(uint16_t type, const void *payload, uint32_t len)
{
    pthread_mutex_lock(&g_rio_lock);
    if (g_rio_coid < 0)
        g_rio_coid = name_open(ROVER_IO_NAME, 0);
    if (g_rio_coid >= 0) {
        rio_to_sim_t h = { RIO_MSG_TO_SIM, type, len };
        iov_t iov[2];
        SETIOV(&iov[0], &h, sizeof h);
        SETIOV(&iov[1], (void *)payload, len);
        if (MsgSendv(g_rio_coid, iov, 2, NULL, 0) == -1 && errno != ENOTCONN) {
            name_close(g_rio_coid);
            g_rio_coid = -1;
        }
    }
    pthread_mutex_unlock(&g_rio_lock);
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
    printf("verifier: %s\n", (char *)buf + 1);
    plog(level == SIM_EVENT_ALARM ? SLOG2_ERROR : level == SIM_EVENT_WARN ? SLOG2_WARNING : SLOG2_INFO,
         (char *)buf + 1);
}

static void send_path(int kind, int verdict, const vf_pt_t *p, int n)
{
    static uint8_t buf[sizeof(sim_path_hdr_t) + VF_MAX_PTS * 8];
    if (n > VF_MAX_PTS) n = VF_MAX_PTS;
    sim_path_hdr_t *h = (sim_path_hdr_t *)buf;
    h->kind = (uint8_t)kind;
    h->verdict = (uint8_t)verdict;
    h->n = (uint16_t)n;
    float *xy = (float *)(buf + sizeof *h);
    for (int i = 0; i < n; i++) {
        xy[2 * i] = p[i].x;
        xy[2 * i + 1] = p[i].y;
    }
    to_sim(SIM_PATH, buf, (uint32_t)(sizeof *h + 8u * (unsigned)n));
}

typedef struct {
    int link_up;
    sim_state_t st;
    uint64_t state_rx_ns, scan_rx_ns;
    sim_goal_t goal;
    uint32_t goal_count;
    sim_power_t power;
    uint64_t power_rx_ns;    /* 0: the sim has no power model */
} snap_t;

/* Bounded, never spins. Returns 0 on a consistent read. */
static int read_sensors(snap_t *s)
{
    for (int tries = 0; tries < 4; tries++) {
        uint32_t v = seq_read_begin(&g_sens->seq);
        s->link_up = (int)g_sens->link_up;
        s->st = g_sens->state;
        s->state_rx_ns = g_sens->state_rx_ns;
        s->scan_rx_ns = g_sens->scan_rx_ns;
        s->goal = g_sens->goal;
        s->goal_count = g_sens->goal_count;
        s->power = g_sens->power;
        s->power_rx_ns = g_sens->power_rx_ns;
        if (!seq_read_retry(&g_sens->seq, v))
            return 0;
    }
    return -1;
}

/* Verify against the live map. A torn read is retried; if the map keeps
 * changing underneath, the trajectory is rejected (fail safe). */
static vf_result_t verify_live(const vf_pt_t *p, int n, float rx, float ry)
{
    for (int tries = 0; tries < 4; tries++) {
        uint32_t v = seq_read_begin(&g_map->seq);
        vf_result_t r = vf_check(&g_lim, &g_map->map, p, n, rx, ry);
        if (!seq_read_retry(&g_map->seq, v)) {
            if (r.reason == VF_BELLY)
                __atomic_fetch_add(&g_belly_rejects, 1u, __ATOMIC_RELAXED);
            return r;
        }
    }
    vf_result_t busy = { VF_MALFORMED, 0, 0, 0, 0 };
    return busy;
}

/* Cut a path to its first keep_m metres (the last point is interpolated).
 * Returns the new point count. */
static int cut_path(vf_pt_t *p, int n, float keep_m)
{
    float acc = 0;
    for (int i = 1; i < n; i++) {
        float l = hypotf(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
        if (acc + l >= keep_m) {
            if (keep_m - acc < 0.1f)   /* no stub segment: end at p[i-1] */
                return i;
            float t = l > 0 ? (keep_m - acc) / l : 0;
            p[i].x = p[i - 1].x + t * (p[i].x - p[i - 1].x);
            p[i].y = p[i - 1].y + t * (p[i].y - p[i - 1].y);
            return i + 1;
        }
        acc += l;
    }
    return n;
}

/* ---- route comparison ---------------------------------------------------- */

/* The planner does not just take the shortest way. It plans the route that
 * is cheapest in energy and risk together ("efficient": A* over the risk cost
 * map weighted by the energy per metre of each cell, then straightened by
 * any-angle smoothing), two alternatives that are pushed away from the
 * routes already found, and the plain shortest route (distance only, hazards
 * still blocked). Every candidate gets the full verification; among those
 * that pass, the one with the lowest score (energy, distance, risk) is
 * driven. The others are shown in the sim with why they lost.
 *
 * The route being driven is a fifth candidate ("current", from where the
 * rover is now). A new route replaces it only if it scores ROUTE_SWITCH
 * better: two routes that are nearly as good must not take turns every
 * plan, or the rover weaves between them and drives further than either.
 * A new route that starts behind the rover (more than ROUTE_BACK_RAD off its
 * heading) must score ROUTE_SWITCH_BACK better: taking it means a turn on the
 * spot and driving back over ground just crossed, and the planner sees the
 * map change as the rover moves, so such a gain is often gone a few metres
 * later. Without this the rover turned round mid-route in the demo and
 * looked like it was circling. */
#define N_ROUTES 4                /* planned each cycle                      */
#define N_CAND   (N_ROUTES + 1)   /* and the current route                   */
#define R_CURRENT N_ROUTES
#define ROUTE_SWITCH  0.93f       /* a new route must score 7 % better      */
#define ROUTE_SWITCH_BACK 0.75f   /* 25 % better if it turns the rover round */
#define ROUTE_BACK_RAD 1.5708f    /* "behind": over 90 degrees off heading  */
#define ROUTE_STAY_M  1.0f        /* rover within this of the current route */
#define ROUTE_DRIVE_M 30.0f   /* drive and verify this much of a route (max_len_m is 40) */
static const char *const ROUTE_NAMES[N_CAND] = { "efficient", "alternative A", "alternative B", "shortest", "current" };

typedef struct {
    vf_pt_t     pts[VF_MAX_PTS];
    int         n;
    as_report_t r;
    vf_result_t vr;
    float       len, risk, score;  /* metres, mean terrain risk, score (lower is better) */
    float       wh, sharp_m;       /* energy to drive it; metres over sharp ground */
    int         dup;               /* same as an earlier candidate */
} route_t;

static elevmap_t g_pmap;                       /* planner's snapshot of the map */
static float g_cost[EM_N * EM_N], g_cost2[EM_N * EM_N];
static route_t g_rt[N_CAND];
static vf_pt_t g_full[N_CAND][VF_MAX_PTS];     /* each candidate before the cut */
static int g_full_n[N_CAND];
static vf_pt_t g_cur[VF_MAX_PTS];              /* the route being driven, whole */
static int g_cur_n;
static uint32_t g_cur_goal;

/* For the overlay and the status, under g_lock. */
#define ALT_MAX (VF_MAX_PTS / 2)
static vf_pt_t g_alt_ok[ALT_MAX], g_alt_bad[ALT_MAX];
static int g_alt_ok_n, g_alt_bad_n;
static char g_routes_txt[96] = "-", g_route_why[200] = "-";
static float g_route_risk = -1.0f;

/* ---- orbital map: a planning prior for ground not seen yet ------------- */

/* Mars rovers do not plan blind: long drives are planned on orbital maps
 * (terrain types from HiRISE images, heights from HiRISE stereo) and the
 * rover's own sensors decide what is safe up close. Without a prior, unseen
 * ground can only be assumed to be ordinary soil, and the rover finds a dune
 * field or a sand sheet by driving up to it, then turns back: in the dunes
 * world that doubled the distance driven. With the prior, unseen cells get
 * the terrain type and slope the orbiter saw (tv_prior_cost: at a lower
 * confidence, so extra risk; ground too steep or slippery for its type
 * costs much more, but is not blocked: a 1 m terrain model can be wrong). The prior only changes what A* prefers. The verifier never
 * reads it: an unseen cell stays UNKNOWN there and no path is driven onto
 * ground the rover has not seen. Planner thread only. */
/* Unseen ground must stay a little cheaper than the same ground seen up
 * close, or the planner prefers long detours over ground it has already
 * seen to heading into the unknown towards the goal (optimism in the face of
 * uncertainty; the route is planned again as the rover sees more). Without
 * a prior, unknown cells cost 1.3 x soil, about 0.9 x seen soil with its
 * risk; with the prior's lower confidence, 0.6 brings unseen ground to about
 * 0.8 x the same ground seen. Measured with "aigen oracle" over 41 worlds:
 * 0.6 gives 1.25 x the optimal distance, 0.75 and 0.9 gave 1.26 and 1.31,
 * the original 1.1 sent the rover 51 m round a gap it could drive in 24 m. */
#define ORB_UNKNOWN_COST 0.6f
static sim_map_hdr_t g_orb;
static sim_orbital_cell_t g_orb_c[SIM_ORBITAL_MAX_N * SIM_ORBITAL_MAX_N];
static float g_orb_slope[SIM_ORBITAL_MAX_N * SIM_ORBITAL_MAX_N];
static uint32_t g_orb_count, g_orb_reset;
static int g_orb_ok;
static uint8_t g_pmat[EM_N * EM_N];      /* orbital type of each planner cell */
static float g_pslope[EM_N * EM_N];

/* Take a new orbital map from rover_io's shared memory, if there is one. */
static void orbital_update(void)
{
    uint32_t count = __atomic_load_n(&g_sens->orbital_count, __ATOMIC_ACQUIRE);
    uint32_t reset = __atomic_load_n(&g_sens->reset_count, __ATOMIC_ACQUIRE);
    if (count == g_orb_count && reset == g_orb_reset)
        return;
    if (reset != g_orb_reset && count == g_orb_count) {
        g_orb_ok = 0;            /* new world, no orbital map for it yet */
        g_orb_reset = reset;
        return;
    }
    int ok = 0;
    for (int tries = 0; tries < 10 && !ok; tries++) {
        uint32_t v = seq_read_begin(&g_sens->seq);
        g_orb = g_sens->orbital;
        size_t nc = (size_t)g_orb.w * g_orb.h;
        if (nc > SIM_ORBITAL_MAX_N * SIM_ORBITAL_MAX_N) nc = 0;
        memcpy(g_orb_c, g_sens->orb, sizeof(sim_orbital_cell_t) * nc);
        count = g_sens->orbital_count;
        reset = g_sens->reset_count;
        ok = !seq_read_retry(&g_sens->seq, v);
    }
    if (!ok || g_orb.w < 2 || g_orb.h < 2)
        return;
    int w = g_orb.w, h = g_orb.h;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            int xa = x > 0 ? x - 1 : x, xb = x < w - 1 ? x + 1 : x;
            int ya = y > 0 ? y - 1 : y, yb = y < h - 1 ? y + 1 : y;
            float gx = 0.01f * (float)(g_orb_c[y * w + xb].z_cm - g_orb_c[y * w + xa].z_cm) / ((float)(xb - xa) * g_orb.cell_m);
            float gy = 0.01f * (float)(g_orb_c[yb * w + x].z_cm - g_orb_c[ya * w + x].z_cm) / ((float)(yb - ya) * g_orb.cell_m);
            g_orb_slope[y * w + x] = atanf(sqrtf(gx * gx + gy * gy)) * 57.2958f;
        }
    g_orb_count = count;
    g_orb_reset = reset;
    g_orb_ok = 1;
    event(SIM_EVENT_INFO, "orbital map: %dx%d cells of %.1f m, used to plan through unseen ground",
          w, h, (double)g_orb.cell_m);
}

/* Orbital type and slope under every planner cell, then the prior for the
 * unknown cells of the planner's map copy. Returns 1 if a
 * prior was applied. */
static int orbital_apply(elevmap_t *m, float *cost)
{
    if (!g_orb_ok)
        return 0;
    for (int i = 0; i < EM_N * EM_N; i++) {
        g_pmat[i] = EM_MAT_UNKNOWN;
        float x = m->x0 + ((float)(i % EM_N) + 0.5f) * m->cell_m;
        float y = m->y0 + ((float)(i / EM_N) + 0.5f) * m->cell_m;
        int ox = (int)floorf((x - g_orb.x0) / g_orb.cell_m), oy = (int)floorf((y - g_orb.y0) / g_orb.cell_m);
        if (ox < 0 || oy < 0 || ox >= g_orb.w || oy >= g_orb.h)
            continue;
        int o = oy * g_orb.w + ox;
        uint8_t mat = g_orb_c[o].terrain;
        if (mat >= EM_MAT_N || mat == EM_MAT_ROCK)
            continue;
        g_pmat[i] = mat;
        g_pslope[i] = g_orb_slope[o];
    }
    tv_prior_apply(m, m->cls, cost, g_pmat, g_pslope);
    return 1;
}

/* Wheel wear estimate, written by the control thread, read by the planner. */
static volatile float g_wear_m;

/* Energy plan, from the planner thread, under g_lock. */
typedef struct {
    int   valid;          /* a forecast was made with fresh power telemetry */
    int   ok;             /* the chosen route is affordable                 */
    float route_wh;       /* chosen route, start to goal                    */
    float wh_per_m;
    en_forecast_t f;
    uint32_t goal_count;
} pw_plan_t;
static pw_plan_t g_pw;
static int g_astar_res;   /* as_plan() result of the last plan, under g_lock */

/* Wear weight of a material: metres of gravel this metre counts as. */
static float wear_weight(uint8_t mat)
{
    switch (mat) {
    case EM_MAT_GRAVEL: case EM_MAT_ROCK: return 1.0f;
    case EM_MAT_BEDROCK: return 0.3f;     /* wind-sharpened rock (ventifacts) */
    case EM_MAT_SOIL: return 0.1f;
    case EM_MAT_SAND: return 0.05f;
    default: return 0.2f;
    }
}

static float wear_mult(void)
{
    return 1.0f + WEAR_GAIN * fminf(g_wear_m / WEAR_REF_M, 1.0f);
}

static int sharp_cell(const elevmap_t *m, int idx)
{
    return (m->mat[idx] == EM_MAT_GRAVEL || m->mat[idx] == EM_MAT_ROCK) && m->mat_conf[idx] >= 128;
}

static void route_from_cells(route_t *rt, const as_pt_t *cells, int cn)
{
    rt->n = 0;
    for (int i = 0; i < cn && rt->n < VF_MAX_PTS; i++) {
        if (rt->n > 0 && hypotf(cells[i].x - rt->pts[rt->n - 1].x, cells[i].y - rt->pts[rt->n - 1].y) < 0.1f)
            continue;
        rt->pts[rt->n++] = (vf_pt_t){ cells[i].x, cells[i].y, 0.0f };
    }
}

/* Length, mean risk, energy and score. Every candidate scored here has
 * already passed the full safety check, so risk only breaks ties between
 * safe routes; what decides is energy and distance:
 *  - energy: on a solar rover it is what runs out, and it counts what length
 *    alone misses (sand rolls harder than bedrock, climbing costs, slip
 *    wastes wheel turns, slow ground keeps the avionics awake longer);
 *  - distance: every metre is driving time taken from science and from the
 *    communication windows, and more ground the rover has not seen up close.
 *    SCORE_WH_PER_M makes a detour pay for itself: it must save about that
 *    much energy (or risk) per extra metre.
 * Before, the score was energy x (1 + 4 risk) with no distance term: a route
 * 60 % longer for the same energy won on a slightly lower mean risk, and the
 * rover drove wide loops around ground it was allowed to cross.
 * Sharp ground costs extra as the wheels wear. Unseen ground counts as
 * uncertain sand. */
#define SCORE_RISK_W    1.0f      /* energy x (1 + this x mean risk)        */
#define SCORE_WH_PER_M  0.04f     /* + this per metre (about half the drive
                                     energy of a metre of soil)             */
static void route_eval(route_t *rt, float p_awake_w)
{
    float len = 0, rsum = 0, wh = 0, sharp = 0, z_prev = NAN;
    int ns = 0;
    for (int i = 0; i + 1 < rt->n; i++) {
        const vf_pt_t *a = &rt->pts[i], *b = &rt->pts[i + 1];
        float l = hypotf(b->x - a->x, b->y - a->y);
        int steps = (int)ceilf(l / 0.25f);
        float ds = steps ? l / (float)steps : 0.0f;
        for (int k = 0; k < steps; k++) {
            float t = (k + 0.5f) / (float)steps;
            int idx = em_index(&g_pmap, a->x + t * (b->x - a->x), a->y + t * (b->y - a->y));
            float risk = 0.3f, slip = tv_slip(EM_MAT_SAND, 0.0f), v = TV_V_UNSURE, grade = 0.0f;
            uint8_t mat = EM_MAT_UNKNOWN;
            if (idx >= 0 && (g_pmap.cls[idx] != EM_UNKNOWN || g_pmap.mat[idx] != EM_MAT_UNKNOWN)) {
                /* Seen, or known from orbit (orbital_apply). */
                tv_cell_t c = tv_cell(&g_pmap, idx);
                risk = fminf(c.risk, 1.0f);
                slip = c.slip;
                v = fminf(c.v_cap, 0.6f);
                mat = c.mat;
                if (sharp_cell(&g_pmap, idx))
                    sharp += ds;
                if (g_pmap.hits[idx]) {
                    float z = g_pmap.z_sum[idx] / (float)g_pmap.hits[idx];
                    if (!isnan(z_prev) && ds > 0.0f)
                        grade = fmaxf(-0.5f, fminf(0.5f, (z - z_prev) / ds));
                    z_prev = z;
                } else {
                    z_prev = NAN;
                }
            } else {
                z_prev = NAN;
            }
            wh += en_drive_wh(mat, grade, slip, ds, v, p_awake_w);
            rsum += risk;
            ns++;
        }
        len += l;
    }
    rt->len = len;
    rt->risk = ns ? rsum / (float)ns : 0.0f;
    rt->wh = wh;
    rt->sharp_m = sharp;
    float sharp_frac = len > 0.0f ? sharp / len : 0.0f;
    rt->score = wh * (1.0f + SCORE_RISK_W * rt->risk) * (1.0f + (wear_mult() - 1.0f) * sharp_frac) +
                SCORE_WH_PER_M * len;
}

/* Multiply the cost of every cell within r_m of the route by mult. */
static void penalize(float *cost, const route_t *rt, float r_m, float mult)
{
    int r = (int)ceilf(r_m / g_pmap.cell_m);
    for (int i = 0; i < rt->n; i++) {
        int c = em_index(&g_pmap, rt->pts[i].x, rt->pts[i].y);
        if (c < 0)
            continue;
        int cx = c % EM_N, cy = c / EM_N;
        for (int dy = -r; dy <= r; dy++)
            for (int dx = -r; dx <= r; dx++) {
                int x = cx + dx, y = cy + dy;
                if (x < 0 || y < 0 || x >= EM_N || y >= EM_N || dx * dx + dy * dy > r * r)
                    continue;
                float *k = &cost[y * EM_N + x];
                if (*k < 1.0f * mult)
                    *k *= mult;
            }
    }
}

static int same_route(const route_t *a, const route_t *b)
{
    return fabsf(a->len - b->len) < 0.5f && fabsf(a->risk - b->risk) < 0.02f;
}

/* Heading of a route's first metre and a half, or NAN if it is shorter. */
static float route_heading(const route_t *rt)
{
    for (int i = 1; i < rt->n; i++) {
        float dx = rt->pts[i].x - rt->pts[0].x, dy = rt->pts[i].y - rt->pts[0].y;
        if (hypotf(dx, dy) >= 1.5f)
            return atan2f(dy, dx);
    }
    return NAN;
}

/* Append a polyline to an overlay list, NaN-separated. */
static void alt_add(vf_pt_t *dst, int *dn, const route_t *rt)
{
    if (*dn + rt->n + 1 > ALT_MAX)
        return;
    if (*dn > 0)
        dst[(*dn)++] = (vf_pt_t){ NAN, NAN, 0 };
    memcpy(dst + *dn, rt->pts, sizeof(vf_pt_t) * (size_t)rt->n);
    *dn += rt->n;
}

static const char *risk_word(const route_t *rt)
{
    /* The dominant terrain along the route, for explanations. */
    int counts[EM_MAT_N] = { 0 }, best = EM_MAT_UNKNOWN;
    for (int i = 0; i < rt->n; i++) {
        int idx = em_index(&g_pmap, rt->pts[i].x, rt->pts[i].y);
        if (idx >= 0 && g_pmap.cls[idx] != EM_UNKNOWN)
            counts[tv_cell(&g_pmap, idx).mat]++;
    }
    for (int k = 1; k < EM_MAT_N; k++)
        if (counts[k] > counts[best]) best = k;
    return tv_mat_name((uint8_t)best);
}

/* ---- planner thread: trusted A*, verified like everything else ---------- */

static const char *const AS_NAMES[] = { "OK", "NO PATH", "START OUTSIDE", "GOAL OUTSIDE", "GOAL BLOCKED" };

/* The goal cell reads as blocked. From far away that is often noise in the
 * slope estimate, so head for the nearest passable point within
 * GOAL_ALT_M of the goal instead: closer scans then settle it. Uses the cost
 * map of the as_plan() call that just returned AS_GOAL_BLOCKED. */
#define GOAL_ALT_M 2.5f
static int goal_alternative(const as_params_t *p, float *gx, float *gy)
{
    for (float r = p->cell_m; r <= GOAL_ALT_M; r += p->cell_m) {
        int steps = (int)(2.0f * (float)M_PI * r / p->cell_m) + 8;
        for (int k = 0; k < steps; k++) {
            float a = 2.0f * (float)M_PI * (float)k / (float)steps;
            float x = *gx + r * cosf(a), y = *gy + r * sinf(a);
            if (!as_is_lethal(p, x, y)) {
                *gx = x;
                *gy = y;
                return 1;
            }
        }
    }
    return 0;
}

static void *planner_thread(void *arg)
{
    (void)arg;
    set_prio(PRIO_PLANNER);
    static as_pt_t cells[VF_MAX_PTS];
    static vf_pt_t traj[VF_MAX_PTS];
    int last_choice = -2;
    float k_solar = 0.0f;     /* panel watts per unit sin(sun elevation), last measured */
    float p_awake = EN_P_AWAKE_W;

    for (;;) {
        snap_t s;
        if (read_sensors(&s) == 0 && s.goal_count > 0 && s.link_up) {
            int ok = 0;
            for (int tries = 0; tries < 10 && !ok; tries++) {
                uint32_t v = seq_read_begin(&g_map->seq);
                memcpy(&g_pmap, &g_map->map, sizeof g_pmap);
                ok = !seq_read_retry(&g_map->seq, v);
            }
            if (ok && g_pmap.cell_m > 0.0f) {
                /* Plan only where the checker will let us drive: keep-out
                 * zones are obstacles; ground too steep or too slippery for
                 * its terrain type is blocked; the rest costs by its risk. */
                for (int i = 0; i < EM_N * EM_N; i++)
                    if (g_keepout[i])
                        g_pmap.cls[i] = EM_OBSTACLE;
                tv_costmap(&g_pmap, g_pmap.cls, g_cost);
                orbital_update();
                int prior = orbital_apply(&g_pmap, g_cost);
                /* The awake load, measured (all of it but the wheels); a
                 * napping rover's load says nothing about it, so keep the
                 * last awake measurement. */
                int pw_fresh = s.power_rx_ns && ms_since(s.power_rx_ns) < POWER_STALE_MS;
                if (pw_fresh && s.power.load_w - s.power.drive_w > s.power.night_load_w + 1.0f)
                    p_awake = s.power.load_w - s.power.drive_w;
                en_costmap(&g_pmap, g_pmap.cls, g_cost, p_awake);
                float wm = wear_mult();
                if (wm > 1.001f)
                    for (int i = 0; i < EM_N * EM_N; i++)
                        if (g_pmap.cls[i] == EM_FREE && sharp_cell(&g_pmap, i))
                            g_cost[i] *= wm;
                as_params_t p = { g_pmap.cls, g_pmap.x0, g_pmap.y0, g_pmap.cell_m, g_lim.lethal_r_m,
                                  1.1f, 4.0f, prior ? ORB_UNKNOWN_COST : 1.3f, 4, g_cost };
                uint64_t t0 = now_ns();
                tev(TEV_PLAN_BEGIN, 0, 0);
                float gx = s.goal.x, gy = s.goal.y;
                as_report_t r = as_plan(&p, s.st.x, s.st.y, gx, gy, cells, VF_MAX_PTS);
                int alt = r.result == AS_GOAL_BLOCKED && goal_alternative(&p, &gx, &gy);
                if (alt)
                    r = as_plan(&p, s.st.x, s.st.y, gx, gy, cells, VF_MAX_PTS);
                g_rt[0].r = r;
                route_from_cells(&g_rt[0], cells, r.n);
                int nr = 1;
                if (r.result == AS_OK) {
                    memcpy(g_cost2, g_cost, sizeof g_cost2);
                    for (int k = 1; k <= 2; k++) {          /* alternatives */
                        penalize(g_cost2, &g_rt[k - 1], 1.25f, 3.0f);
                        as_params_t q = p;
                        q.cost = g_cost2;
                        g_rt[k].r = as_plan(&q, s.st.x, s.st.y, gx, gy, cells, VF_MAX_PTS);
                        route_from_cells(&g_rt[k], cells, g_rt[k].r.n);
                    }
                    as_params_t q = p;                      /* shortest */
                    q.cost = NULL;
                    g_rt[3].r = as_plan(&q, s.st.x, s.st.y, gx, gy, cells, VF_MAX_PTS);
                    route_from_cells(&g_rt[3], cells, g_rt[3].r.n);
                    nr = N_ROUTES;
                }
                float astar_ms = (float)(now_ns() - t0) / 1e6f;

                /* The current route, from the rover's nearest point on it,
                 * if the rover is still on it and the goal is the same. */
                if (r.result == AS_OK && g_cur_n >= 2 && g_cur_goal == s.goal_count) {
                    int near = -1;
                    float dn = ROUTE_STAY_M;
                    for (int i = 0; i < g_cur_n; i++) {
                        float d = hypotf(g_cur[i].x - s.st.x, g_cur[i].y - s.st.y);
                        if (d < dn) { dn = d; near = i; }
                    }
                    route_t *c = &g_rt[R_CURRENT];
                    c->r = r;
                    c->n = 0;
                    if (near >= 0 && g_cur_n - near >= 2) {
                        c->pts[c->n++] = (vf_pt_t){ s.st.x, s.st.y, 0.0f };
                        for (int i = near + 1; i < g_cur_n && c->n < VF_MAX_PTS; i++)
                            c->pts[c->n++] = g_cur[i];
                        nr = N_CAND;
                    }
                }

                /* Verify every candidate; pick the lowest score. */
                int best = -1, n_ok = 0;
                float vms = 0;
                for (int k = 0; k < nr; k++) {
                    route_t *rt = &g_rt[k];
                    rt->vr = (vf_result_t){ VF_MALFORMED, 0, 0, 0, 0 };
                    rt->dup = 0;
                    for (int j = 0; j < k; j++)
                        if (g_rt[j].r.result == AS_OK && same_route(&g_rt[j], rt))
                            rt->dup = 1;
                    if (rt->r.result != AS_OK || rt->n < 2)
                        continue;
                    /* Score the whole route, then drive (and so verify) only
                     * its first ROUTE_DRIVE_M: the planner runs again long
                     * before the rover gets there, and a detour around a
                     * sand field may be longer than the checker's limit. */
                    route_eval(rt, p_awake);
                    memcpy(g_full[k], rt->pts, sizeof(vf_pt_t) * (size_t)rt->n);
                    g_full_n[k] = rt->n;
                    rt->n = cut_path(rt->pts, rt->n, ROUTE_DRIVE_M);
                    vf_speed_profile_map(&g_lim, &g_pmap, rt->pts, rt->n, 0.6f, 0.2f);
                    uint64_t tv = now_ns();
                    rt->vr = verify_live(rt->pts, rt->n, s.st.x, s.st.y);
                    if (k == 0) vms = (float)(now_ns() - tv) / 1e6f;
                    if (rt->vr.reason == VF_OK) {
                        n_ok += k < N_ROUTES;
                        if (k < N_ROUTES && (best < 0 || rt->score < g_rt[best].score))
                            best = k;
                    }
                }
                /* Stay on the current route unless the best new one is
                 * clearly better; much better if it turns the rover round. */
                const route_t *cr = &g_rt[R_CURRENT];
                if (nr == N_CAND && cr->vr.reason == VF_OK) {
                    float need = ROUTE_SWITCH;
                    if (best >= 0) {
                        float h = route_heading(&g_rt[best]);
                        if (!isnan(h) && fabsf(remainderf(h - s.st.yaw, 2.0f * (float)M_PI)) > ROUTE_BACK_RAD)
                            need = ROUTE_SWITCH_BACK;
                    }
                    if (best < 0 || g_rt[best].score > need * cr->score)
                        best = R_CURRENT;
                }
                if (best >= 0 && best != R_CURRENT) {
                    memcpy(g_cur, g_full[best], sizeof(vf_pt_t) * (size_t)g_full_n[best]);
                    g_cur_n = g_full_n[best];
                    g_cur_goal = s.goal_count;
                } else if (best < 0) {
                    g_cur_n = 0;
                }

                /* Nothing passes: the efficient route, driven as far as it is
                 * safe (unseen ground, a tight spot, a slope or slippery
                 * patch ahead), then plan again with closer scans. */
                int n = 0;
                vf_result_t vr = g_rt[0].vr, full = vr;
                float look_x = s.goal.x, look_y = s.goal.y;
                if (best >= 0) {
                    n = g_rt[best].n;
                    memcpy(traj, g_rt[best].pts, sizeof(vf_pt_t) * (size_t)n);
                    vr = full = g_rt[best].vr;
                } else if (r.result == AS_OK) {
                    n = g_rt[0].n;
                    memcpy(traj, g_rt[0].pts, sizeof(vf_pt_t) * (size_t)n);
                    if (vr.reason == VF_UNKNOWN) {
                        /* Look towards where the path ran into unseen ground. */
                        float acc = 0;
                        for (int i = 0; i + 1 < n; i++) {
                            acc += hypotf(traj[i + 1].x - traj[i].x, traj[i + 1].y - traj[i].y);
                            if (acc >= vr.at_m) { look_x = traj[i + 1].x; look_y = traj[i + 1].y; break; }
                        }
                    }
                    if (vr.reason == VF_UNKNOWN || vr.reason == VF_CLEARANCE || vr.reason == VF_TILT ||
                        vr.reason == VF_SLIP || vr.reason == VF_KEEPOUT) {
                        float keep = vr.at_m - 0.5f;
                        int m2 = cut_path(traj, n, keep);
                        if (keep >= 1.0f && m2 >= 2) {
                            vf_speed_profile_map(&g_lim, &g_pmap, traj, m2, 0.6f, 0.0f);
                            vf_result_t v2 = verify_live(traj, m2, s.st.x, s.st.y);
                            if (v2.reason == VF_OK) {
                                n = m2;
                                vr = v2;
                            }
                        }
                    }
                }

                /* Can the battery afford it? Forecast to the next sunrise,
                 * the drive to the goal included. */
                pw_plan_t pw = { 0 };
                if (pw_fresh) {
                    float se = sinf(en_sun_elev_deg(s.power.sol_hour) * 0.0174533f);
                    en_state_t es = { s.power.battery_wh, s.power.battery_cap_wh, s.power.solar_w,
                                      s.power.sol_hour, p_awake,
                                      s.power.night_load_w > 0.0f ? s.power.night_load_w : EN_P_NAP_W,
                                      se > 0.087f ? 0.0f : k_solar };
                    pw.route_wh = best >= 0 ? g_rt[best].wh : 0.0f;
                    pw.wh_per_m = best >= 0 && g_rt[best].len > 0.1f ? g_rt[best].wh / g_rt[best].len : 0.0f;
                    /* The rover commits to one ROUTE_DRIVE_M stretch at a
                     * time and the forecast runs again every plan, so it is
                     * that stretch that must be affordable: a long route is
                     * driven while the battery allows, then the rover parks. */
                    float commit_wh = best >= 0 ? pw.wh_per_m * fminf(g_rt[best].len, ROUTE_DRIVE_M) : 0.0f;
                    pw.f = en_forecast(&es, commit_wh);
                    if (se > 0.087f)
                        k_solar = pw.f.k_solar_w;   /* remember it for low sun */
                    pw.valid = 1;
                    pw.ok = pw.f.ok;
                    pw.goal_count = s.goal_count;
                }

                pthread_mutex_lock(&g_lock);
                g_pw = pw;
                g_astar_res = r.result;
                g_astar.n = n;
                memcpy(g_astar.pts, traj, sizeof(vf_pt_t) * (size_t)n);
                g_astar.ok = r.result == AS_OK && vr.reason == VF_OK && n >= 2;
                g_astar.reason = r.result == AS_OK ? vr.reason : VF_MALFORMED;
                g_astar.look_x = look_x;
                g_astar.look_y = look_y;
                g_astar.t_ns = now_ns();
                g_astar.goal_count = s.goal_count;
                g_astar.version++;
                g_astar_ms = astar_ms;
                if (vms > 0) g_verify_ms = vms;
                tev(TEV_PLAN_END, r.result, (int)(astar_ms * 1000.0f));

                /* Overlay lists and explanations. */
                g_alt_ok_n = g_alt_bad_n = 0;
                for (int k = 0; k < nr; k++) {
                    if (k == best || g_rt[k].dup || g_rt[k].r.result != AS_OK || g_rt[k].n < 2)
                        continue;
                    if (g_rt[k].vr.reason == VF_OK)
                        alt_add(g_alt_ok, &g_alt_ok_n, &g_rt[k]);
                    else
                        alt_add(g_alt_bad, &g_alt_bad_n, &g_rt[k]);
                }
                g_route_risk = best >= 0 ? g_rt[best].risk : -1.0f;
                if (best >= 0)
                    snprintf(g_routes_txt, sizeof g_routes_txt, "%d of %d safe, chose %s",
                             n_ok, N_ROUTES, ROUTE_NAMES[best]);
                else
                    snprintf(g_routes_txt, sizeof g_routes_txt, "0 of %d safe", nr < N_ROUTES ? nr : N_ROUTES);
                const route_t *sh = &g_rt[3];
                if (best >= 0 && nr >= N_ROUTES && best != 3 && sh->n >= 2 && !sh->dup) {
                    if (sh->vr.reason != VF_OK)
                        snprintf(g_route_why, sizeof g_route_why, "shortest (%.1f m) fails: %s %.2f (limit %.2f) at %.1f m",
                                 sh->len, vf_reason_name(sh->vr.reason), sh->vr.value, sh->vr.limit, sh->vr.at_m);
                    else
                        snprintf(g_route_why, sizeof g_route_why, "%s: %.1f m, %.1f Wh, risk %.2f; shortest: %.1f m, %.1f Wh, risk %.2f (%s)",
                                 ROUTE_NAMES[best], g_rt[best].len, g_rt[best].wh, g_rt[best].risk,
                                 sh->len, sh->wh, sh->risk, risk_word(sh));
                } else if (best >= 0) {
                    snprintf(g_route_why, sizeof g_route_why, "%s: %.1f m, %.1f Wh, risk %.2f, mostly %s",
                             ROUTE_NAMES[best], g_rt[best].len, g_rt[best].wh, g_rt[best].risk, risk_word(&g_rt[best]));
                } else if (r.result == AS_OK) {
                    snprintf(g_route_why, sizeof g_route_why, "no candidate passes; efficient fails: %s %.2f (limit %.2f) at %.1f m",
                             vf_reason_name(g_rt[0].vr.reason), g_rt[0].vr.value, g_rt[0].vr.limit, g_rt[0].vr.at_m);
                } else {
                    snprintf(g_route_why, sizeof g_route_why, "no route on the map: A* %s", AS_NAMES[-r.result]);
                }

                if (r.result != AS_OK)
                    snprintf(g_plan_why, sizeof g_plan_why, "A* %s", AS_NAMES[-r.result]);
                else if (alt && n < 2)
                    snprintf(g_plan_why, sizeof g_plan_why, "goal blocked: holding %.1f m short of it",
                             hypotf(gx - s.goal.x, gy - s.goal.y));
                else if (vr.reason == VF_OK && full.reason != VF_OK)
                    snprintf(g_plan_why, sizeof g_plan_why, "partial: %s %.2f (limit %.2f) at %.1f m",
                             vf_reason_name(full.reason), full.value, full.limit, full.at_m);
                else if (vr.reason != VF_OK)
                    snprintf(g_plan_why, sizeof g_plan_why, "%s %.2f (limit %.2f) at %.1f m",
                             vf_reason_name(vr.reason), vr.value, vr.limit, vr.at_m);
                else if (alt)
                    snprintf(g_plan_why, sizeof g_plan_why, "goal blocked: heading %.1f m short of it",
                             hypotf(gx - s.goal.x, gy - s.goal.y));
                else
                    snprintf(g_plan_why, sizeof g_plan_why, "ok");
                char why[200];
                snprintf(why, sizeof why, "%s", g_route_why);
                pthread_mutex_unlock(&g_lock);

                /* Explain a change of mind once, not every cycle. */
                if (best != last_choice && best >= 0 && best != 3 && best != R_CURRENT && nr >= N_ROUTES)
                    event(SIM_EVENT_INFO, "route: %s", why);
                else if (best != last_choice && best < 0 && r.result == AS_OK)
                    event(SIM_EVENT_WARN, "route: %s", why);
                last_choice = best;
            }
        }
        /* Sleep until the next period, or until the control loop asks. */
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        ts.tv_nsec += PLAN_PERIOD_MS * 1000000L;
        while (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_mutex_lock(&g_lock);
        pthread_cond_timedwait(&g_replan, &g_lock, &ts);
        pthread_mutex_unlock(&g_lock);
    }
    return NULL;
}

/* ---- AI thread: untrusted proposals -------------------------------------- */

/* Safe is not enough: on a solar rover a detour costs energy that may be
 * needed for the night. The route planner sees the whole map and finds the
 * route cheapest in energy and risk; the AI sees 8 m around the rover. So a
 * safe AI path is driven only if it stays in the route's corridor (every
 * point within AI_CORRIDOR_M of it) and makes progress along it for its
 * length (at most AI_DETOUR times the progress). Otherwise the route is
 * driven. With no verified route, the AI is judged on safety alone. */
#define AI_CORRIDOR_M 1.0f
#define AI_DETOUR     1.12f

/* Nearest point of polyline t to (x, y): distance and arc length there. */
static void project(const traj_t *t, float x, float y, float *s_out, float *d_out)
{
    float acc = 0, best_d = 1e9f, best_s = 0;
    for (int i = 0; i + 1 < t->n; i++) {
        float ax = t->pts[i].x, ay = t->pts[i].y;
        float dx = t->pts[i + 1].x - ax, dy = t->pts[i + 1].y - ay;
        float l2 = dx * dx + dy * dy, l = sqrtf(l2);
        float u = l2 > 1e-9f ? ((x - ax) * dx + (y - ay) * dy) / l2 : 0.0f;
        u = fmaxf(0.0f, fminf(1.0f, u));
        float d = hypotf(ax + u * dx - x, ay + u * dy - y);
        if (d < best_d) { best_d = d; best_s = acc + u * l; }
        acc += l;
    }
    *s_out = best_s;
    *d_out = best_d;
}

/* Call under g_lock. */
static int ai_efficient(const vf_pt_t *p, int n, float rx, float ry)
{
    if (!g_astar.ok || g_astar.n < 2)
        return 1;
    float s0, d0, s1, d1, len = 0;
    project(&g_astar, rx, ry, &s0, &d0);
    for (int i = 0; i < n; i++) {
        float si, di;
        project(&g_astar, p[i].x, p[i].y, &si, &di);
        if (i > 0 && di > AI_CORRIDOR_M)
            return 0;
        if (i > 0)
            len += hypotf(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
    }
    project(&g_astar, p[n - 1].x, p[n - 1].y, &s1, &d1);
    float prog = s1 - s0;
    return len < 0.5f || (prog > 0.0f && len <= AI_DETOUR * prog + 0.2f);
}

static void ai_reply(rcvid_t rcvid, int accepted, int reason, float value, float limit)
{
    ai_verdict_t v = { accepted, reason, value, limit };
    MsgReply(rcvid, EOK, &v, sizeof v);
}

static const char *ai_reason_name(int r)
{
    switch (r) {
    case AI_V_RATE_LIMITED: return "RATE LIMITED";
    case AI_V_REPLAY:       return "REPLAYED SEQ";
    case AI_V_STALE:        return "STALE TIMESTAMP";
    case AI_V_BAD_SIZE:     return "BAD SIZE";
    case AI_V_NO_STATE:     return "NO ROVER STATE";
    default:                return vf_reason_name(r);
    }
}

static void *ai_thread(void *arg)
{
    name_attach_t *att = arg;
    /* Sporadic server: untrusted input gets a bounded share of the CPU. */
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = PRIO_AI;
    sp.sched_ss_low_priority = AI_SS_LOW_PRIO;
    sp.sched_ss_max_repl = 8;
    sp.sched_ss_repl_period.tv_nsec = AI_SS_PERIOD_MS * 1000000L;
    sp.sched_ss_init_budget.tv_nsec = AI_SS_BUDGET_MS * 1000000L;
    int src = pthread_setschedparam(pthread_self(), SCHED_SPORADIC, &sp);
    if (src != 0) {
        fprintf(stderr, "verifier: SCHED_SPORADIC: %s, using FIFO\n", strerror(src));
        set_prio(PRIO_AI);
    }
    int sup_coid = -1;
    static ai_proposal_t msg;
    static vf_pt_t traj[AI_MAX_PTS];
    uint32_t last_seq = 0;
    pid_t ai_pid = 0;
    double tokens = AI_BURST;
    uint64_t last_refill = now_ns(), last_event = 0, flood_window = now_ns();
    uint32_t flood_count = 0;

    for (;;) {
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(att->chid, &msg, sizeof msg, &info);
        if (rcvid == -1)
            continue;
        if (rcvid == 0) {
            struct _pulse pl;
            memcpy(&pl, &msg, sizeof pl);
            if (pl.code == _PULSE_CODE_DISCONNECT)
                ConnectDetach(pl.scoid);
            continue;
        }
        if (msg.type == _IO_CONNECT) {
            MsgReply(rcvid, EOK, NULL, 0);
            continue;
        }
        if (msg.type != VER_MSG_PROPOSAL) {
            MsgError(rcvid, ENOSYS);
            continue;
        }

        /* Credential check: proposals come from the AI's identity only. */
        struct _client_info ci;
        if (ConnectClientInfo(info.scoid, &ci, 0) == -1 || ci.cred.euid != AI_UID) {
            static pid_t warned;
            if (warned != info.pid) {
                warned = info.pid;
                event(SIM_EVENT_ALARM, "proposal from pid %d uid %d refused: not the AI identity",
                      info.pid, (int)ci.cred.euid);
            }
            MsgError(rcvid, EPERM);
            continue;
        }
        /* A new AI process (restarted by the supervisor) starts its
         * sequence numbers again. */
        if (info.pid != ai_pid) {
            ai_pid = info.pid;
            last_seq = 0;
        }

        /* Z3: rate limit first, so a flood costs almost nothing. */
        uint64_t now = now_ns();
        tokens += (double)(now - last_refill) / 1e9 * AI_RATE_HZ;
        if (tokens > AI_BURST) tokens = AI_BURST;
        last_refill = now;
        if (now - flood_window > 1000000000ull) {
            if (flood_count > 50)
                event(SIM_EVENT_ALARM, "AI FLOOD: %u proposals/s over the limit, dropped", flood_count);
            flood_count = 0;
            flood_window = now;
        }
        if (tokens < 1.0) {
            flood_count++;
            pthread_mutex_lock(&g_lock); g_ai_limited++; pthread_mutex_unlock(&g_lock);
            ai_reply(rcvid, 0, AI_V_RATE_LIMITED, 0, AI_RATE_HZ);
            continue;
        }
        tokens -= 1.0;

        int reason = 0;
        float value = 0, limit = 0;
        if (info.srcmsglen < (ssize_t)AI_PROPOSAL_HDR || msg.n < 2 || msg.n > AI_MAX_PTS ||
            info.srcmsglen != (ssize_t)(AI_PROPOSAL_HDR + msg.n * sizeof(traj_pt_t))) {
            reason = AI_V_BAD_SIZE;
            value = (float)info.srcmsglen;
        } else if (msg.seq <= last_seq) {
            reason = AI_V_REPLAY;
            value = (float)msg.seq;
            limit = (float)last_seq;
        } else if (msg.t_ns > now + 1000000ull || now - msg.t_ns > AI_MAX_AGE_MS * 1000000ull) {
            reason = AI_V_STALE;
            value = msg.t_ns > now ? -1.0f : (float)((now - msg.t_ns) / 1000000ull);
            limit = AI_MAX_AGE_MS;
        }
        snap_t s;
        if (!reason && read_sensors(&s) != 0) {
            reason = AI_V_NO_STATE;
        }
        if (reason) {
            pthread_mutex_lock(&g_lock);
            g_ai_bad++;
            g_ai_rej++;
            snprintf(g_last_reject, sizeof g_last_reject, "%s", ai_reason_name(reason));
            pthread_mutex_unlock(&g_lock);
            ai_reply(rcvid, 0, reason, value, limit);
            if (now - last_event > 500000000ull) {
                last_event = now;
                event(SIM_EVENT_WARN, "AI message REJECTED: %s", ai_reason_name(reason));
            }
            continue;
        }
        last_seq = msg.seq;

        /* Z4: the trajectory itself. */
        int n = msg.n;
        tev(TEV_AI_PROPOSAL, (int)msg.seq, n);
        for (int i = 0; i < n; i++)
            traj[i] = (vf_pt_t){ msg.pts[i].x, msg.pts[i].y, msg.pts[i].v };
        vf_result_t r = verify_live(traj, n, s.st.x, s.st.y);
        int ok = r.reason == VF_OK;
        ai_reply(rcvid, ok, r.reason, r.value, r.limit);
        tev(TEV_AI_VERDICT, ok, r.reason);
        /* The supervisor judges new AI models on these. */
        if (sup_coid < 0)
            sup_coid = name_open(SUPERVISOR_NAME, 0);
        if (sup_coid >= 0 && MsgSendPulse(sup_coid, -1, PULSE_AI_VERDICT, ok) == -1) {
            name_close(sup_coid);
            sup_coid = -1;
        }
        send_path(SIM_PATH_AI_PROPOSAL, ok ? SIM_VERDICT_ACCEPTED : SIM_VERDICT_REJECTED, traj, n);

        pthread_mutex_lock(&g_lock);
        if (ok) {
            g_ai_ok++;
            g_ai_eff = g_astar.goal_count != s.goal_count || ai_efficient(traj, n, s.st.x, s.st.y);
            if (!g_ai_eff) g_ai_ineff++;
            memcpy(g_ai.pts, traj, sizeof(vf_pt_t) * (size_t)n);
            g_ai.n = n;
            g_ai.ok = 1;
            g_ai.t_ns = now_ns();
            g_ai.goal_count = s.goal_count;
            g_ai.version++;
            g_ai_streak = g_ai_eff ? g_ai_streak + 1 : 0;
        } else {
            g_ai_rej++;
            g_ai_streak = 0;
            snprintf(g_last_reject, sizeof g_last_reject, "%s %.2f (limit %.2f)",
                     vf_reason_name(r.reason), r.value, r.limit);
        }
        pthread_mutex_unlock(&g_lock);

        if (!ok && now - last_event > 500000000ull) {
            last_event = now;
            event(SIM_EVENT_WARN, "AI path REJECTED: %s %.2f (limit %.2f) at %.1f m -> fallback",
                  vf_reason_name(r.reason), r.value, r.limit, r.at_m);
        }
    }
    return NULL;
}

/* ---- control loop -------------------------------------------------------- */

static nav_state_t g_nav = NAV_WAIT_LINK;
static int g_src = SRC_NONE;
static vf_pt_t g_path[VF_MAX_PTS];
static as_pt_t g_path_xy[VF_MAX_PTS];
static int g_path_n, g_progress;
static uint32_t g_path_version, g_bad_version;
static int g_bad_src = SRC_NONE;
static uint32_t g_done_goal;
static uint64_t g_look_start;
static int g_motor_fd = -1;
static uint32_t g_motor_seq, g_ttc_stops;
static snap_t g_snap;      /* last consistent sensor read */
static int g_sup_coid = -1;

static uint64_t g_last_tick;
static uint32_t g_hist[HIST_BUCKETS + 1], g_hist_n, g_jit_max, g_jit_win;  /* g_jit_win: max since the last status */
static uint32_t g_over1ms, g_over5ms;   /* periods late (or early) by more than 1 ms / 5 ms */

static uint32_t g_last_jit_us;

static void record_period(uint64_t t)
{
    if (g_last_tick) {
        int64_t d = (int64_t)(t - g_last_tick) - CTL_PERIOD_NS;
        uint32_t us = (uint32_t)(llabs(d) / 1000);
        g_last_jit_us = us;
        if (us > g_jit_max) g_jit_max = us;
        if (us > g_jit_win) g_jit_win = us;
        if (us > 1000) g_over1ms++;
        if (us > 5000) g_over5ms++;
        uint32_t b = us / HIST_BUCKET_US;
        g_hist[b > HIST_BUCKETS ? HIST_BUCKETS : b]++;
        g_hist_n++;
    }
    g_last_tick = t;
}

static uint32_t jitter_p99(void)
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
        event(SIM_EVENT_INFO, "opened %s", MOTOR_DEV);
    }
    motor_cmd_t c = { MOTOR_MAGIC, ++g_motor_seq, v, w };
    if (write(g_motor_fd, &c, sizeof c) != (ssize_t)sizeof c) {
        event(SIM_EVENT_WARN, "motor write failed: %s", strerror(errno));
        close(g_motor_fd);
        g_motor_fd = -1;
    }
}

static void set_nav(nav_state_t n)
{
    if (n == g_nav)
        return;
    int warn = n == NAV_STATE_STALE || n == NAV_SENSOR_STALE || n == NAV_MAP_STALE ||
               n == NAV_COLLIDED || n == NAV_NO_PATH || n == NAV_TTC_STOP ||
               n == NAV_SLIP_STOP || n == NAV_TILT_STOP || n == NAV_STUCK || n == NAV_DIG_IN ||
               n == NAV_LOW_POWER;
    event(warn ? SIM_EVENT_WARN : SIM_EVENT_INFO, "nav: %s -> %s", NAV_NAMES[g_nav], NAV_NAMES[n]);
    g_nav = n;
}

static float wrap(float a)
{
    while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

/* Direction from the rover to the point d metres along a path (path start
 * is the rover's position when it was planned). */
static float path_dir(const traj_t *t, float x, float y, float d)
{
    float acc = 0, px = t->pts[0].x, py = t->pts[0].y;
    for (int i = 1; i < t->n; i++) {
        float l = hypotf(t->pts[i].x - t->pts[i - 1].x, t->pts[i].y - t->pts[i - 1].y);
        px = t->pts[i].x;
        py = t->pts[i].y;
        if (acc + l >= d)
            break;
        acc += l;
    }
    return atan2f(py - y, px - x);
}

/* Pick the trajectory to follow. Returns the source; copies it if new. */
static int select_source(const snap_t *s, int *astar_reason, float *look_x, float *look_y)
{
    pthread_mutex_lock(&g_lock);
    int src = SRC_NONE;
    const traj_t *t = NULL;
    /* Hysteresis: once the AI has been rejected and A* drives, the AI gets
     * the rover back only after AI_STREAK accepted proposals in a row, so
     * two different (each safe) paths do not take turns turning the rover
     * left and right on the spot. */
    int astar_live = g_astar.ok && g_astar.goal_count == s->goal_count && ms_since(g_astar.t_ns) < ASTAR_FRESH_MS;
    int ai_ready = g_src == SRC_AI || g_ai_streak >= AI_STREAK || !astar_live;
    /* The AI sees 8 m around the rover; the route planner sees the whole
     * map. When both have a verified path, the AI drives only if it heads
     * the same way as the route (within AI_AGREE_RAD), so a locally safe AI
     * path cannot lead the rover away from the only way round a crater. */
    if (ai_ready && astar_live && g_ai.ok && g_ai.n >= 2 && g_astar.n >= 2) {
        float da = wrap(path_dir(&g_ai, s->st.x, s->st.y, 2.0f) - path_dir(&g_astar, s->st.x, s->st.y, 2.0f));
        if (fabsf(da) > AI_AGREE_RAD) {
            ai_ready = 0;
            g_ai_disagree++;
        }
    }
    if (astar_live && !g_ai_eff)
        ai_ready = 0;
    if (g_ai.ok && ai_ready && g_ai.goal_count == s->goal_count && ms_since(g_ai.t_ns) < AI_FRESH_MS &&
        !(g_bad_src == SRC_AI && g_bad_version == g_ai.version)) {
        src = SRC_AI;
        t = &g_ai;
    } else if (g_astar.ok && g_astar.goal_count == s->goal_count && ms_since(g_astar.t_ns) < ASTAR_FRESH_MS &&
               !(g_bad_src == SRC_ASTAR && g_bad_version == g_astar.version)) {
        src = SRC_ASTAR;
        t = &g_astar;
    }
    *astar_reason = g_astar.goal_count == s->goal_count ? g_astar.reason : -1;
    *look_x = g_astar.look_x;
    *look_y = g_astar.look_y;
    if (t && (src != g_src || t->version != g_path_version)) {
        g_path_n = t->n;
        memcpy(g_path, t->pts, sizeof(vf_pt_t) * (size_t)t->n);
        for (int i = 0; i < t->n; i++)
            g_path_xy[i] = (as_pt_t){ t->pts[i].x, t->pts[i].y };
        g_path_version = t->version;
        g_progress = 0;
    }
    pthread_mutex_unlock(&g_lock);
    if (src != g_src && src != SRC_NONE)
        event(SIM_EVENT_INFO, "following %s", SRC_NAMES[src]);
    g_src = src;
    return src;
}

/* Time-to-collision monitor on the live map. Returns 1 if we must stop. */
static int ttc_check(const snap_t *s)
{
    float v = fmaxf(s->st.v, 0.1f);
    float stop_m = v * v / (2.0f * 0.8f) + 0.4f + v * 1.0f; /* braking + 1 s margin */
    for (int tries = 0; tries < 3; tries++) {
        uint32_t ver = seq_read_begin(&g_map->seq);
        float d = vf_first_violation(&g_lim, &g_map->map, g_path, g_path_n, g_progress,
                                     s->st.x, s->st.y, 6.0f);
        if (!seq_read_retry(&g_map->seq, ver))
            return d >= 0.0f && d < stop_m;
    }
    return 0; /* map busy: keep last decision, checked again in 100 ms */
}

/* ---- mobility monitor and recovery (control thread) --------------------- */

/* Visual odometry (the sim's over-ground speed) against wheel odometry gives
 * the slip, as on Curiosity and Perseverance. Sustained high slip, or a body
 * tilt beyond the limit, stops the rover: the ground ahead becomes a keep-out
 * zone and the rover backs out along its own tracks, the way Opportunity
 * left Purgatory ripple. Then it plans again around the zone. */
static float g_crumb[CRUMB_MAX][2];
static int g_crumb_n;
static float g_slip, g_slip_max;
static uint64_t g_slip_hi_ns, g_rec_start_ns, g_hold_until_ns;
static uint32_t g_slip_stops, g_tilt_stops, g_recoveries, g_goal_recov, g_recov_goal;
static int g_recover, g_rec_i;
static float g_rec_left, g_rec_px, g_rec_py;
static uint32_t g_mob_reset = 0xffffffffu;
static int g_slow_said;
static float g_digin;                 /* slip-lost wheel travel, net (m) */
static float g_sink, g_sink_max;      /* sinkage estimate, smoothed (m)  */
static int g_dig_sink;                /* the last dig-in stop was for sinkage */
static uint32_t g_sink_tick;
static uint32_t g_digin_stops, g_retraces, g_goal_retrace;
static int g_rec_retrace;             /* the current back-out is a retrace */
static uint64_t g_nopath_ns, g_mob_last_ns;

static void add_keepout(float x, float y, float r)
{
    const elevmap_t *m = &g_map->map;
    if (m->cell_m <= 0.0f)
        return;
    int rc = (int)ceilf(r / m->cell_m);
    int c = em_index(m, x, y);
    if (c < 0)
        return;
    int cx = c % EM_N, cy = c / EM_N;
    for (int dy = -rc; dy <= rc; dy++)
        for (int dx = -rc; dx <= rc; dx++) {
            int xx = cx + dx, yy = cy + dy;
            if (xx >= 0 && yy >= 0 && xx < EM_N && yy < EM_N && dx * dx + dy * dy <= rc * rc)
                g_keepout[yy * EM_N + xx] = 1;
        }
    pthread_mutex_lock(&g_lock);
    if (g_keep_n < KEEP_MAX)
        g_keep_xy[g_keep_n++] = (vf_pt_t){ x, y, 0 };
    pthread_mutex_unlock(&g_lock);
}

static void mobility_reset(void)
{
    memset(g_keepout, 0, sizeof g_keepout);
    pthread_mutex_lock(&g_lock);
    g_keep_n = 0;
    pthread_mutex_unlock(&g_lock);
    g_crumb_n = 0;
    g_slip = g_slip_max = 0;
    g_slip_hi_ns = 0;
    g_recover = 0;
    g_goal_recov = 0;
    g_goal_retrace = 0;
    g_digin = 0;
    g_sink = g_sink_max = 0;
    g_wear_m = 0;
    g_nopath_ns = 0;
}

/* Mean mapped ground height within SINK_R_M of (x, y), from cells the
 * cameras saw. 0 if fewer than 8 such cells. */
static int map_ground(float x, float y, float *z_out)
{
    for (int tries = 0; tries < 3; tries++) {
        uint32_t v = seq_read_begin(&g_map->seq);
        const elevmap_t *m = &g_map->map;
        float sum = 0;
        int n = 0, r = (int)ceilf(SINK_R_M / m->cell_m);
        int c = em_index(m, x, y);
        if (c >= 0) {
            int cx = c % EM_N, cy = c / EM_N;
            for (int dy = -r; dy <= r; dy++)
                for (int dx = -r; dx <= r; dx++) {
                    int xx = cx + dx, yy = cy + dy;
                    if (xx < 0 || yy < 0 || xx >= EM_N || yy >= EM_N ||
                        (float)(dx * dx + dy * dy) * m->cell_m * m->cell_m > SINK_R_M * SINK_R_M)
                        continue;
                    int i = yy * EM_N + xx;
                    if (m->hits[i] && m->cls[i] == EM_FREE) {
                        sum += m->z_sum[i] / (float)m->hits[i];
                        n++;
                    }
                }
        }
        if (!seq_read_retry(&g_map->seq, v)) {
            if (n < 8)
                return 0;
            *z_out = sum / (float)n;
            return 1;
        }
    }
    return 0;
}

static void ask_replan(void)
{
    pthread_mutex_lock(&g_lock);
    pthread_cond_signal(&g_replan);
    pthread_mutex_unlock(&g_lock);
}

/* Returns a stop reason (NAV_SLIP_STOP / NAV_TILT_STOP / NAV_DIG_IN) or 0. */
static int mobility_update(const snap_t *s, uint64_t t)
{
    if (g_sens->reset_count != g_mob_reset) {
        g_mob_reset = g_sens->reset_count;
        mobility_reset();
    }
    if (s->goal_count != g_recov_goal) {
        g_recov_goal = s->goal_count;
        g_goal_recov = 0;
        g_goal_retrace = 0;
        g_slip_max = 0;
        g_digin = 0;
        g_sink_max = 0;
    }
    const sim_state_t *st = &s->st;
    float dt = g_mob_last_ns ? fminf((float)(t - g_mob_last_ns) / 1e9f, 0.05f) : 0.0f;
    g_mob_last_ns = t;

    /* Wheel wear: ground covered, weighted by how sharp it is. */
    {
        int idx = em_index(&g_map->map, st->x, st->y);
        float w = 0.2f;
        if (idx >= 0 && g_map->map.cls[idx] != EM_UNKNOWN && g_map->map.mat_conf[idx] >= 128)
            w = wear_weight(g_map->map.mat[idx]);
        g_wear_m += w * fabsf(st->v) * dt;
    }

    /* Breadcrumbs: where the rover has driven forward. */
    if (!g_recover && st->v_wheel > 0.02f) {
        if (g_crumb_n == 0 ||
            hypotf(st->x - g_crumb[g_crumb_n - 1][0], st->y - g_crumb[g_crumb_n - 1][1]) >= CRUMB_STEP_M) {
            if (g_crumb_n == CRUMB_MAX) {
                memmove(g_crumb[0], g_crumb[1], sizeof(g_crumb[0]) * (CRUMB_MAX - 1));
                g_crumb_n--;
            }
            g_crumb[g_crumb_n][0] = st->x;
            g_crumb[g_crumb_n][1] = st->y;
            g_crumb_n++;
        }
    }

    /* Slip estimate, smoothed (time constant about 0.3 s at 100 Hz). */
    if (!g_recover && st->v_wheel > 0.08f) {
        float inst = 1.0f - st->v / st->v_wheel;
        inst = inst < 0.0f ? 0.0f : (inst > 1.0f ? 1.0f : inst);
        g_slip += 0.03f * (inst - g_slip);
        if (g_slip > g_slip_max) g_slip_max = g_slip;
    } else if (fabsf(st->v_wheel) < 0.02f) {
        g_slip *= 0.995f;
    }
    /* Sinkage, at 10 Hz (smoothed over about 0.5 s). */
    if (++g_sink_tick % 10 == 0) {
        float gz;
        if (map_ground(st->x, st->y, &gz) && isfinite(st->z)) {
            g_sink += 0.2f * ((gz - st->z) - g_sink);
            if (g_sink > g_sink_max) g_sink_max = g_sink;
        }
    }
    if (g_recover)
        return 0;
    if (st->v_wheel > 0.05f && g_sink >= SINK_STOP_M) {
        g_dig_sink = 1;
        return NAV_DIG_IN;
    }

    /* Dig-in: wheel travel lost to slip, less DIGIN_CREDIT of the progress. */
    if (st->v_wheel > 0.05f) {
        float v = fmaxf(st->v, 0.0f);
        g_digin = fmaxf(0.0f, g_digin + (st->v_wheel - v - DIGIN_CREDIT * v) * dt);
    }
    if (g_digin >= DIGIN_LIMIT_M) {
        g_dig_sink = 0;
        return NAV_DIG_IN;
    }

    if (g_slip >= TV_SLIP_STOP) {
        if (!g_slip_hi_ns) g_slip_hi_ns = t;
    } else {
        g_slip_hi_ns = 0;
    }
    float roll = fabsf(st->roll) * 57.2958f, pitch = fabsf(st->pitch) * 57.2958f;
    if (g_slip_hi_ns && (t - g_slip_hi_ns) / 1000000u >= SLIP_HOLD_MS)
        return NAV_SLIP_STOP;
    if (roll > TILT_STOP_DEG || pitch > TILT_STOP_DEG)
        return NAV_TILT_STOP;
    return 0;
}

/* Stop, mark the ground ahead, and start backing out if we can. */
static void mobility_stop(const snap_t *s, int why, uint64_t t)
{
    const sim_state_t *st = &s->st;
    float kx = st->x + 0.8f * cosf(st->yaw), ky = st->y + 0.8f * sinf(st->yaw);
    add_keepout(kx, ky, KEEPOUT_R_M);
    if (why == NAV_DIG_IN && g_dig_sink) {
        g_digin_stops++;
        event(SIM_EVENT_ALARM, "SINKAGE %.2f m (limit %.2f m), slip %.0f%%: wheels digging in, stop before "
              "they bury. Ground ahead is now a keep-out zone", g_sink, SINK_STOP_M, g_slip * 100.0f);
    } else if (why == NAV_DIG_IN) {
        g_digin_stops++;
        event(SIM_EVENT_ALARM, "DIG-IN: %.1f m of wheel travel lost to slip (limit %.1f m), slip %.0f%%: "
              "stop before the wheels bury. Ground ahead is now a keep-out zone", g_digin, DIGIN_LIMIT_M, g_slip * 100.0f);
    } else if (why == NAV_SLIP_STOP) {
        g_slip_stops++;
        event(SIM_EVENT_ALARM, "SLIP %.0f%% (limit %.0f%%) for %d ms: stop. Ground ahead is now a keep-out zone",
              g_slip * 100.0f, TV_SLIP_STOP * 100.0f, SLIP_HOLD_MS);
    } else {
        g_tilt_stops++;
        event(SIM_EVENT_ALARM, "TILT: roll %.0f, pitch %.0f deg (limit %.0f): stop. Ground ahead is now a keep-out zone",
              fabsf(st->roll) * 57.2958f, fabsf(st->pitch) * 57.2958f, TILT_STOP_DEG);
    }
    g_bad_src = g_src;                  /* never resume the path that led here */
    g_bad_version = g_path_version;
    g_slip_hi_ns = 0;
    g_digin = 0;
    g_hold_until_ns = t + 500000000ull; /* settle before reversing */
    if (g_goal_recov >= RECOVER_MAX) {
        event(SIM_EVENT_ALARM, "%u recoveries for this goal: holding; this terrain is not safe to cross",
              g_goal_recov);
        return;
    }
    if (g_crumb_n >= 2) {
        g_recover = 1;
        g_rec_retrace = 0;
        g_rec_i = g_crumb_n - 1;
        g_rec_left = RECOVER_M;
        g_rec_px = st->x;
        g_rec_py = st->y;
        g_rec_start_ns = t;
        event(SIM_EVENT_WARN, "recovery: backing out %.1f m along own tracks", RECOVER_M);
    }
    ask_replan();
}

/* One tick of backing out. Returns the nav state and the command. */
static nav_state_t recover_step(const snap_t *s, uint64_t t, float *v, float *w)
{
    const sim_state_t *st = &s->st;
    *v = 0;
    *w = 0;
    if (t < g_hold_until_ns)
        return NAV_RECOVERING;
    g_rec_left -= hypotf(st->x - g_rec_px, st->y - g_rec_py);
    g_rec_px = st->x;
    g_rec_py = st->y;
    while (g_rec_i > 0 && hypotf(g_crumb[g_rec_i][0] - st->x, g_crumb[g_rec_i][1] - st->y) < 0.4f)
        g_rec_i--;
    int done = g_rec_left <= 0.0f ||
               (g_rec_i == 0 && hypotf(g_crumb[0][0] - st->x, g_crumb[0][1] - st->y) < 0.2f);
    float want_m = g_rec_retrace ? RETRACE_M : RECOVER_M;
    if (done) {
        g_recover = 0;
        if (!g_rec_retrace) {
            g_recoveries++;
            g_goal_recov++;
        }
        g_crumb_n = g_rec_i + 1;        /* we are back there */
        g_slip = 0;
        g_digin = 0;
        g_nopath_ns = 0;
        event(SIM_EVENT_INFO, g_rec_retrace ? "retrace done (%.1f m back): looking for a way from here"
                                            : "recovery done (%.1f m back): planning around the keep-out zone",
              want_m - fmaxf(g_rec_left, 0.0f));
        ask_replan();
        return NAV_PLANNING;
    }
    if (ms_since(g_rec_start_ns) > (g_rec_retrace ? RETRACE_TIMEOUT_MS : RECOVER_TIMEOUT_MS)) {
        g_recover = 0;
        event(SIM_EVENT_ALARM, "STUCK: no progress backing out: holding for the operators");
        g_goal_recov = RECOVER_MAX;
        return NAV_STUCK;
    }
    /* Reverse pure pursuit: point the rear at the next breadcrumb. */
    float want = atan2f(g_crumb[g_rec_i][1] - st->y, g_crumb[g_rec_i][0] - st->x);
    float err = wrap(want - (st->yaw + (float)M_PI));
    *w = fmaxf(-0.6f, fminf(0.6f, 1.5f * err));
    *v = fabsf(err) > 0.6f ? -0.05f : -RECOVER_V;
    return NAV_RECOVERING;
}

/* ---- power policy (control thread) ---------------------------------------
 *
 * Solar panels and a battery are all the rover has. Rules, in order:
 *   telemetry stale      hold: never assume power we cannot see
 *   brownout             hold: the motors are cut anyway
 *   sun below 5 deg      park for the night: no solar, and the battery is
 *                        for the heaters (MER and Curiosity drive by day)
 *   below the floor, or the planner's sunrise forecast says the drive would
 *   leave too little for the night: park and charge, until the battery is
 *   back to EN_SOC_RESUME and the forecast says the drive is affordable.
 * Backing out of a slip or a tight spot is never held: safety first. */
enum { PM_OFF, PM_OK, PM_CHARGING, PM_NIGHT, PM_BROWNOUT, PM_NO_DATA };
static const char *const PM_NAMES[] = { "off", "ok", "CHARGING", "NIGHT PARK", "BROWNOUT", "NO TELEMETRY" };
static int g_pmode = PM_OFF;
static uint32_t g_low_power_stops;
static char g_pw_why[120] = "-";

static int power_hold(const snap_t *s)
{
    if (!s->power_rx_ns) {
        g_pmode = PM_OFF;               /* this sim has no power model */
        return 0;
    }
    const sim_power_t *p = &s->power;
    float soc = p->battery_wh / fmaxf(p->battery_cap_wh, 1.0f);
    pw_plan_t pw;
    pthread_mutex_lock(&g_lock);
    pw = g_pw;
    pthread_mutex_unlock(&g_lock);
    int fc_ok = !pw.valid || pw.goal_count != s->goal_count || pw.ok;
    int m;
    if (ms_since(s->power_rx_ns) > POWER_STALE_MS || !isfinite(soc) || !isfinite(p->sol_hour) ||
        !isfinite(p->solar_w) || !isfinite(p->load_w))
        m = PM_NO_DATA;
    else if (p->flags & SIM_POWER_BROWNOUT)
        m = PM_BROWNOUT;
    else if (en_sun_elev_deg(p->sol_hour) < EN_SUN_MIN_DEG)
        m = PM_NIGHT;
    else if (g_pmode == PM_CHARGING || g_pmode == PM_BROWNOUT || g_pmode == PM_NIGHT)
        m = soc >= EN_SOC_RESUME && fc_ok ? PM_OK : PM_CHARGING;
    else
        m = soc < EN_SOC_FLOOR || !fc_ok ? PM_CHARGING : PM_OK;

    if (m == PM_CHARGING) {
        if (soc < EN_SOC_FLOOR || (soc < EN_SOC_RESUME && fc_ok))
            snprintf(g_pw_why, sizeof g_pw_why, "battery %.0f%%: charging to %.0f%% (solar %.0f W, load %.0f W)",
                     soc * 100.0f, EN_SOC_RESUME * 100.0f, p->solar_w, p->load_w);
        else
            snprintf(g_pw_why, sizeof g_pw_why, "drive %.1f Wh would leave %.0f Wh at sunrise (need %.0f): charging",
                     pw.route_wh, pw.f.sunrise_wh, pw.f.reserve_wh);
    } else if (m == PM_NIGHT) {
        snprintf(g_pw_why, sizeof g_pw_why, "sun %.0f deg: parked until morning, battery %.0f%%",
                 en_sun_elev_deg(p->sol_hour), soc * 100.0f);
    } else if (m == PM_BROWNOUT) {
        snprintf(g_pw_why, sizeof g_pw_why, "battery empty: motors cut");
    } else if (m == PM_NO_DATA) {
        snprintf(g_pw_why, sizeof g_pw_why, "power telemetry lost: holding");
    } else {
        snprintf(g_pw_why, sizeof g_pw_why, "ok");
    }
    if (m != g_pmode) {
        if (m == PM_OK)
            event(SIM_EVENT_INFO, "power: %s -> ok, battery %.0f%%: driving on", PM_NAMES[g_pmode], soc * 100.0f);
        else {
            if (g_pmode == PM_OK || g_pmode == PM_OFF)
                g_low_power_stops++;
            event(SIM_EVENT_WARN, "LOW POWER (%s): %s", PM_NAMES[m], g_pw_why);
        }
        g_pmode = m;
    }
    return m != PM_OK;
}

static bb_shm_t *g_bb;     /* black box, created by the supervisor */
static void bb_open(void)
{
    int fd = shm_open(BB_SHM_NAME, O_RDWR, 0);
    if (fd < 0)
        return;
    void *m = mmap(NULL, sizeof(bb_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (m != MAP_FAILED && ((bb_shm_t *)m)->magic == BB_MAGIC && ((bb_shm_t *)m)->rec_size == sizeof(bb_rec_t))
        g_bb = m;
}

static void bb_record(uint64_t t, const snap_t *s, float v, float w, int nav, int src)
{
    if (!g_bb)
        return;
    uint32_t h = g_bb->head;
    bb_rec_t *r = &g_bb->rec[h % BB_N];
    r->t_ns = t;
    r->x = s->st.x; r->y = s->st.y; r->yaw = s->st.yaw;
    r->pitch = s->st.pitch; r->roll = s->st.roll;
    r->v_meas = s->st.v; r->v_cmd = v; r->w_cmd = w;
    r->slip = g_slip;
    r->soc = s->power_rx_ns ? s->power.battery_wh / fmaxf(s->power.battery_cap_wh, 1.0f) : -1.0f;
    r->ai_ok = g_ai_ok; r->ai_rej = g_ai_rej;
    r->nav = (uint16_t)nav;
    r->src = (uint16_t)src;
    r->jit_us = (uint16_t)(g_last_jit_us > 65535 ? 65535 : g_last_jit_us);
    r->flags = (uint16_t)((s->link_up ? BB_F_LINK : 0) | (s->st.flags & SIM_STATE_COLLIDED ? BB_F_COLLIDED : 0) |
                          (g_guard_on ? BB_F_GUARD : 0) | (g_recover ? BB_F_RECOVER : 0));
    __atomic_store_n(&g_bb->head, h + 1, __ATOMIC_RELEASE);
}

static void control_tick(uint32_t tick)
{
    uint64_t t = now_ns();
    record_period(t);
    if (read_sensors(&g_snap) != 0 && g_snap.state_rx_ns == 0)
        return;
    const snap_t *s = &g_snap;
    float v = 0.0f, w = 0.0f;
    nav_state_t n;
    int astar_reason, mob = 0, held = 0;
    float lx, ly;

    uint64_t map_ns = g_map->update_ns;
    if (!s->link_up)
        n = NAV_WAIT_LINK;
    else if (ms_since(s->state_rx_ns) > STATE_STALE_MS)
        n = NAV_STATE_STALE;
    else if (ms_since(s->scan_rx_ns) > SCAN_STALE_MS)
        n = NAV_SENSOR_STALE;
    else if (map_ns == 0 || ms_since(map_ns) > MAP_STALE_MS)
        n = NAV_MAP_STALE;
    else if (s->st.flags & SIM_STATE_COLLIDED)
        n = NAV_COLLIDED;
    else if (g_recover)
        n = recover_step(s, t, &v, &w);
    else if ((mob = mobility_update(s, t)) != 0) {
        mobility_stop(s, mob, t);
        n = (nav_state_t)mob;
    } else if (g_goal_recov >= RECOVER_MAX && g_nav != NAV_GOAL_REACHED) {
        n = g_nav == NAV_STUCK ? NAV_STUCK : NAV_NO_PATH;
        held = 1;
    }
    else if (t < g_hold_until_ns)
        n = g_nav;
    else if (s->goal_count == 0)
        n = NAV_NO_GOAL;
    else if (g_done_goal == s->goal_count ||
             hypotf(s->goal.x - s->st.x, s->goal.y - s->st.y) < GOAL_TOL_M) {
        g_done_goal = s->goal_count;
        n = NAV_GOAL_REACHED;
    } else if (power_hold(s)) {
        n = NAV_LOW_POWER;
    } else {
        int src = select_source(s, &astar_reason, &lx, &ly);
        if (src == SRC_NONE) {
            if (astar_reason == VF_UNKNOWN) {
                /* Turn on the spot to look at the unseen ground; turning in
                 * place sweeps no new area. Give up after a while. */
                if (g_nav != NAV_LOOKING)
                    g_look_start = t;
                float err = wrap(atan2f(ly - s->st.y, lx - s->st.x) - s->st.yaw);
                if (ms_since(g_look_start) > LOOK_TIMEOUT_MS && fabsf(err) < 0.2f) {
                    n = NAV_NO_PATH;
                } else {
                    w = fabsf(err) < 0.1f ? 0.0f : (err > 0 ? 0.5f : -0.5f);
                    n = NAV_LOOKING;
                }
            } else {
                n = astar_reason < 0 ? NAV_PLANNING : NAV_NO_PATH;
            }
        } else if (tick % 10 == 0 && ttc_check(s)) {
            /* New obstacle on the path inside braking distance: stop now and
             * never reuse this trajectory; ask for a new plan. */
            g_ttc_stops++;
            g_bad_src = src;
            g_bad_version = g_path_version;
            event(SIM_EVENT_ALARM, "TTC: obstacle ahead on the %s path -> stop, replan", SRC_NAMES[src]);
            pthread_mutex_lock(&g_lock);
            pthread_cond_signal(&g_replan);
            pthread_mutex_unlock(&g_lock);
            n = NAV_TTC_STOP;
        } else if (g_nav == NAV_TTC_STOP && g_bad_src == src && g_bad_version == g_path_version) {
            n = NAV_TTC_STOP;
        } else {
            pp_params_t pp = { 1.0f, 0.6f, 1.0f, 0.15f, 1.0f };
            pp_out_t o = pp_step(&pp, g_path_xy, g_path_n, &g_progress, s->st.x, s->st.y, s->st.yaw);
            float cap = fmaxf(g_path[o.target].v, 0.15f);
            if (g_slip >= TV_SLIP_SLOW) {       /* traction getting poor: slow down */
                cap = fminf(cap, 0.2f);
                if (!g_slow_said)
                    event(SIM_EVENT_WARN, "slip %.0f%%: slowing to 0.2 m/s", g_slip * 100.0f);
                g_slow_said = 1;
            } else if (g_slip < 0.5f * TV_SLIP_SLOW) {
                g_slow_said = 0;
            }
            v = fminf(o.v, cap);
            w = o.omega;
            if (o.done) { v = 0; w = 0; }
            /* Clearance guard on the rover itself, not just on the path:
             * pure pursuit cuts corners, so the rover can pass closer to a
             * rock than the verified path does. Close to an obstacle, never
             * drive forward into less clearance. Stopping and turning towards
             * the path is not enough: if the path lies past the rock, facing
             * it still means closing in, every new plan starts from the same
             * spot, and the rover turns on the spot for good. So it turns to
             * the heading nearest the path that does not reduce clearance and
             * creeps out along it, then follows the path again. */
            int guarded = 0;
            if (v > 0.0f) {
                float c_now = vf_clearance(&g_map->map, s->st.x, s->st.y, 1.5f);
                if (c_now < g_lim.body_r_m + GUARD_MARGIN_M) {
                    float c_ahead = vf_clearance(&g_map->map, s->st.x + GUARD_AHEAD_M * cosf(s->st.yaw),
                                                 s->st.y + GUARD_AHEAD_M * sinf(s->st.yaw), 1.5f);
                    if (c_ahead < c_now) {
                        guarded = 1;
                        float tgt = atan2f(g_path_xy[o.target].y - s->st.y, g_path_xy[o.target].x - s->st.x);
                        float hb = NAN;
                        for (int k = 1; k <= 8 && isnan(hb); k++)       /* 22.5 deg steps, both sides */
                            for (int sgn = -1; sgn <= 1 && isnan(hb); sgn += 2) {
                                float h = tgt + (float)sgn * (float)k * 0.3927f;
                                if (vf_clearance(&g_map->map, s->st.x + GUARD_AHEAD_M * cosf(h),
                                                 s->st.y + GUARD_AHEAD_M * sinf(h), 1.5f) > c_now)
                                    hb = h;
                            }
                        float err = isnan(hb) ? 0.0f : wrap(hb - s->st.yaw);
                        v = !isnan(hb) && fabsf(err) < 0.2f ? 0.15f : 0.0f;
                        w = isnan(hb) || fabsf(err) < 0.05f ? 0.0f : (err > 0 ? 0.5f : -0.5f);
                        if (!g_guard_on) {
                            g_guard_stops++;
                            event(SIM_EVENT_WARN, "clearance guard: %.2f m to an obstacle, not closer -> %s",
                                  c_now, isnan(hb) ? "stop, replan" : "steer clear, then rejoin the path");
                            pthread_mutex_lock(&g_lock);
                            pthread_cond_signal(&g_replan);
                            pthread_mutex_unlock(&g_lock);
                        }
                        g_guard_ns = t;
                    }
                }
            }
            g_guard_on = guarded;
            n = NAV_DRIVING;
        }
    }
    /* Boxed in: no safe path for a while. Back up along the rover's own
     * tracks and look again from there; give up after RETRACE_MAX. Not when
     * the goal itself is off the map or blocked: backing up cannot help. */
    /* LOOKING (turning to see unseen ground) and NO SAFE PATH alternate
     * when the way ahead stays unseen: one timer for both. */
    if ((n == NAV_NO_PATH || n == NAV_LOOKING) && !held) {
        int res;
        pthread_mutex_lock(&g_lock);
        res = g_astar_res;
        pthread_mutex_unlock(&g_lock);
        if (!g_nopath_ns) {
            g_nopath_ns = t;
        } else if (ms_since(g_nopath_ns) > RETRACE_AFTER_MS && g_goal_retrace < RETRACE_MAX &&
                   g_crumb_n >= 4 && (res == AS_OK || res == AS_NO_PATH)) {
            g_goal_retrace++;
            g_retraces++;
            g_recover = 1;
            g_rec_retrace = 1;
            g_rec_i = g_crumb_n - 1;
            g_rec_left = RETRACE_M;
            g_rec_px = s->st.x;
            g_rec_py = s->st.y;
            g_rec_start_ns = t;
            g_hold_until_ns = t;
            g_bad_src = g_src;
            g_bad_version = g_path_version;
            event(SIM_EVENT_WARN, "boxed in: no safe path for %d s: retracing %.0f m along own tracks to look again (%u of %d)",
                  RETRACE_AFTER_MS / 1000, RETRACE_M, g_goal_retrace, RETRACE_MAX);
            n = NAV_RECOVERING;
        }
    } else {
        g_nopath_ns = 0;
    }
    set_nav(n);
    motor_write(v, w);
    bb_record(t, s, v, w, n, n == NAV_DRIVING ? g_src : SRC_NONE);
}

static void send_overlay(void)
{
    if (g_nav == NAV_DRIVING && g_path_n >= 2) {
        int kind = g_src == SRC_AI ? SIM_PATH_EXECUTED : SIM_PATH_FALLBACK;
        send_path(kind, SIM_VERDICT_ACCEPTED, g_path, g_path_n);
        send_path(kind == SIM_PATH_EXECUTED ? SIM_PATH_FALLBACK : SIM_PATH_EXECUTED, 0, NULL, 0);
    } else {
        send_path(SIM_PATH_EXECUTED, 0, NULL, 0);
        send_path(SIM_PATH_FALLBACK, 0, NULL, 0);
    }
    /* Routes compared, the way back, and keep-out zones. */
    static vf_pt_t alt_ok[ALT_MAX], alt_bad[ALT_MAX], keep[KEEP_MAX], rec[CRUMB_MAX];
    int nok, nbad, nkeep, nrec = 0;
    pthread_mutex_lock(&g_lock);
    nok = g_alt_ok_n;
    nbad = g_alt_bad_n;
    nkeep = g_keep_n;
    memcpy(alt_ok, g_alt_ok, sizeof(vf_pt_t) * (size_t)nok);
    memcpy(alt_bad, g_alt_bad, sizeof(vf_pt_t) * (size_t)nbad);
    memcpy(keep, g_keep_xy, sizeof(vf_pt_t) * (size_t)nkeep);
    pthread_mutex_unlock(&g_lock);
    int show_alt = g_nav == NAV_DRIVING || g_nav == NAV_NO_PATH || g_nav == NAV_PLANNING;
    send_path(SIM_PATH_ALTERNATIVE, SIM_VERDICT_ACCEPTED, alt_ok, show_alt ? nok : 0);
    send_path(SIM_PATH_ALTERNATIVE, SIM_VERDICT_REJECTED, alt_bad, show_alt ? nbad : 0);
    send_path(SIM_PATH_KEEPOUT, SIM_VERDICT_REJECTED, keep, nkeep);
    if (g_recover) {
        /* Only the stretch it will back up: the rover, then crumbs until
         * the distance still to go is covered (not the whole track). */
        float left = g_rec_left, px = g_snap.st.x, py = g_snap.st.y;
        rec[nrec++] = (vf_pt_t){ px, py, 0 };
        for (int i = g_rec_i; i >= 0 && nrec < CRUMB_MAX && left > 0.0f; i--) {
            float d = hypotf(g_crumb[i][0] - px, g_crumb[i][1] - py);
            if (d > left) {                  /* end part-way to this crumb */
                float t = left / d;
                rec[nrec++] = (vf_pt_t){ px + t * (g_crumb[i][0] - px), py + t * (g_crumb[i][1] - py), 0 };
                break;
            }
            left -= d;
            px = g_crumb[i][0];
            py = g_crumb[i][1];
            rec[nrec++] = (vf_pt_t){ px, py, 0 };
        }
    }
    send_path(SIM_PATH_RECOVERY, SIM_VERDICT_ACCEPTED, rec, nrec);

    /* Terrain under the rover, as QNX sees it. */
    char terr[48] = "-";
    float vcap = -1.0f;
    {
        int idx = em_index(&g_map->map, g_snap.st.x, g_snap.st.y);
        if (idx >= 0 && g_map->map.cls[idx] != EM_UNKNOWN) {
            tv_cell_t tc = tv_cell(&g_map->map, idx);
            snprintf(terr, sizeof terr, "%s %.2f, %.0f deg", tv_mat_name(g_map->map.mat[idx]),
                     g_map->map.mat_conf[idx] / 255.0f, tc.slope_deg);
            vcap = tc.v_cap;
        }
    }

    char st[2048];
    pthread_mutex_lock(&g_lock);
    int k = snprintf(st, sizeof st,
        "slip=%.2f;slip_max=%.2f;terrain=%s;speed_cap=%.2f;risk=%.2f;routes=%s;route_why=%s;"
        "slip_stops=%u;tilt_stops=%u;recoveries=%u;keepouts=%d;",
        g_slip, g_slip_max, terr, vcap, g_route_risk, g_routes_txt, g_route_why,
        g_slip_stops, g_tilt_stops, g_recoveries, nkeep);
    k += snprintf(st + k, sizeof st - (size_t)k,
        "nav=%s;source=%s;plan=%s;ai_ok=%u;ai_rejected=%u;ai_rate_limited=%u;last_reject=%s;"
        "astar_ms=%.1f;verify_ms=%.2f;ttc_stops=%u;guard_stops=%u;ai_overruled=%u;ctl_jitter_us=p99 %u / max %u;ctl_jit_win_us=%u;"
        "ctl_periods=%u;ctl_over1ms=%u;ctl_over5ms=%u",
        NAV_NAMES[g_nav], SRC_NAMES[g_nav == NAV_DRIVING ? g_src : SRC_NONE], g_plan_why,
        g_ai_ok, g_ai_rej, g_ai_limited, g_last_reject,
        g_astar_ms, g_verify_ms, g_ttc_stops, g_guard_stops, g_ai_disagree / 100u, jitter_p99(), g_jit_max, g_jit_win,
        g_hist_n, g_over1ms, g_over5ms);
    if (k > (int)sizeof st - 1) k = (int)sizeof st - 1;
    {
        const pw_plan_t *pw = &g_pw;
        float soc = g_snap.power_rx_ns ? g_snap.power.battery_wh / fmaxf(g_snap.power.battery_cap_wh, 1.0f) : -1.0f;
        k += snprintf(st + k, sizeof st - (size_t)k,
            ";power_mode=%s;power_why=%s;soc=%.3f;route_wh=%.2f;wh_per_m=%.3f;forecast_wh=%.0f;reserve_wh=%.0f;"
            "budget_wh=%.0f;night_h=%.1f;low_power_stops=%u;dig_in=%.2f;dig_in_stops=%u;retraces=%u;"
            "belly_rejects=%u;wear_est=%.1f;wear_mult=%.2f;ai_inefficient=%u;sink_est=%.3f;sink_max=%.3f",
            PM_NAMES[g_pmode], g_pw_why, soc, pw->valid ? pw->route_wh : -1.0f, pw->wh_per_m,
            pw->valid ? pw->f.sunrise_wh : -1.0f, pw->valid ? pw->f.reserve_wh : -1.0f,
            pw->valid ? pw->f.budget_wh : -1.0f, pw->f.night_h, g_low_power_stops, g_digin, g_digin_stops,
            g_retraces, __atomic_load_n(&g_belly_rejects, __ATOMIC_RELAXED), (float)g_wear_m, wear_mult(), g_ai_ineff, g_sink, g_sink_max);
        if (k > (int)sizeof st - 1) k = (int)sizeof st - 1;
    }
    g_jit_win = 0;
    pthread_mutex_unlock(&g_lock);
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
    plog_init("verifier");
    g_lim = vf_default_limits();
    g_lim.keepout = g_keepout;      /* every check avoids keep-out zones */

    while (!(g_sens = map_ro(SENSOR_SHM_NAME, sizeof(sensor_shm_t))) ||
           !(g_map = map_ro(MAP_SHM_NAME, sizeof(map_shm_t)))) {
        printf("verifier: waiting for rover_io and perception\n");
        sleep(1);
    }

    bb_open();
    printf("verifier: black box %s\n", g_bb ? "recording" : "not available");
    name_attach_t *att = name_attach(NULL, VERIFIER_NAME, 0);
    if (!att) {
        perror("verifier: name_attach");
        return 1;
    }
    /* The planner's timed wait takes a CLOCK_MONOTONIC deadline: the condvar
     * must use that clock too. With the default (CLOCK_REALTIME) the deadline
     * is decades in the past, the wait returns at once and the planner spins
     * on a whole CPU (found with a System Profiler trace). */
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&g_replan, &ca);
    pthread_condattr_destroy(&ca);
    pthread_t ptid, atid;
    if (pthread_create(&ptid, NULL, planner_thread, NULL) != 0 ||
        pthread_create(&atid, NULL, ai_thread, att) != 0) {
        perror("verifier: pthread_create");
        return 1;
    }
    set_prio(prio);

    /* The control loop has a private channel: nothing but its timer. */
    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    int self = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, self, prio, PULSE_TIMER, 0);
    timer_t tid;
    struct itimerspec its = { { 0, CTL_PERIOD_NS }, { 0, CTL_PERIOD_NS } };
    if (chid == -1 || timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 ||
        timer_settime(tid, TIMER_PRECISE, &its, NULL) == -1) {
        perror("verifier: timer");
        return 1;
    }
    printf("verifier: control loop at %ld Hz, priority %d\n", 1000000000L / CTL_PERIOD_NS, prio);

    uint32_t tick = 0;
    for (;;) {
        struct _pulse pulse;
        if (MsgReceivePulse(chid, &pulse, sizeof pulse, NULL) == -1)
            continue;
        if (pulse.code != PULSE_TIMER)
            continue;
        tick++;
        tev(TEV_CTL_BEGIN, (int)tick, 0);
        control_tick(tick);
        tev(TEV_CTL_END, (int)tick, g_nav);
        if (tick % 10 == 0)
            heartbeat(&g_sup_coid, PROC_VERIFIER);
        if (tick % 50 == 0)
            send_overlay();
    }
}

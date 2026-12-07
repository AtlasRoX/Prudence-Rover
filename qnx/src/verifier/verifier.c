/*
 * verifier: the trusted core. Only verified trajectories reach the motors.
 *
 * Threads, highest priority first:
 *   control  (50) 100 Hz timer on a private channel. Picks the trajectory to
 *                 follow, runs the stop gates and the time-to-collision
 *                 monitor, and writes /dev/rover/motor. Never blocks on
 *                 the AI or the planner.
 *   planner  (20) every 500 ms (or sooner when asked): trusted A*, speed
 *                 profile, then the same verification as AI proposals.
 *   ai       (10) channel "prudence/verifier". Untrusted proposals: size,
 *                 rate, sequence and freshness checks (Z3), then the
 *                 trajectory checks (Z4). Runs at the AI's own low priority,
 *                 so a flood cannot delay the control loop.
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

#include "prudence_ipc.h"
#include "astar.h"
#include "pursuit.h"
#include "verify.h"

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
#define GOAL_TOL_M      0.5f
#define LOOK_TIMEOUT_MS 3000
#define HIST_BUCKET_US  10
#define HIST_BUCKETS    1000

enum { SRC_NONE, SRC_AI, SRC_ASTAR };
static const char *SRC_NAMES[] = { "none", "AI (verified)", "A* fallback (verified)" };

typedef enum {
    NAV_WAIT_LINK, NAV_STATE_STALE, NAV_SENSOR_STALE, NAV_MAP_STALE, NAV_COLLIDED, NAV_NO_GOAL,
    NAV_PLANNING, NAV_LOOKING, NAV_NO_PATH, NAV_TTC_STOP, NAV_DRIVING, NAV_GOAL_REACHED
} nav_state_t;
static const char *NAV_NAMES[] = {
    "WAIT LINK", "STATE STALE", "SENSOR STALE", "MAP STALE", "COLLIDED", "NO GOAL",
    "PLANNING", "LOOKING", "NO SAFE PATH", "TTC STOP", "DRIVING", "GOAL REACHED"
};

static const sensor_shm_t *g_sens;
static const map_shm_t *g_map;
static vf_limits_t g_lim;
static int g_rio_coid = -1;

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

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_replan = PTHREAD_COND_INITIALIZER;
static traj_t g_astar, g_ai;
static float g_astar_ms, g_verify_ms;
static uint32_t g_ai_ok, g_ai_rej, g_ai_limited, g_ai_bad;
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
        if (!seq_read_retry(&g_map->seq, v))
            return r;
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
    static uint8_t cls[EM_N * EM_N];
    static float slope[EM_N * EM_N];
    static as_pt_t cells[VF_MAX_PTS];
    static vf_pt_t traj[VF_MAX_PTS];

    for (;;) {
        snap_t s;
        if (read_sensors(&s) == 0 && s.goal_count > 0 && s.link_up) {
            float x0 = 0, y0 = 0, cell = 0;
            int ok = 0;
            for (int tries = 0; tries < 10 && !ok; tries++) {
                uint32_t v = seq_read_begin(&g_map->seq);
                memcpy(cls, g_map->map.cls, sizeof cls);
                memcpy(slope, g_map->map.slope_deg, sizeof slope);
                x0 = g_map->map.x0;
                y0 = g_map->map.y0;
                cell = g_map->map.cell_m;
                ok = !seq_read_retry(&g_map->seq, v);
            }
            if (ok && cell > 0.0f) {
                /* Plan only where the checker will let us drive: ground
                 * steeper than its tilt limit is blocked for A* too. */
                for (int i = 0; i < EM_N * EM_N; i++)
                    if (cls[i] == EM_FREE && slope[i] > g_lim.max_tilt_deg)
                        cls[i] = EM_STEEP;
                as_params_t p = { cls, x0, y0, cell, g_lim.lethal_r_m, 1.1f, 4.0f, 1.3f, 4 };
                uint64_t t0 = now_ns();
                as_report_t r = as_plan(&p, s.st.x, s.st.y, s.goal.x, s.goal.y, cells, VF_MAX_PTS);
                float alt_x = s.goal.x, alt_y = s.goal.y;
                int alt = r.result == AS_GOAL_BLOCKED && goal_alternative(&p, &alt_x, &alt_y);
                if (alt)
                    r = as_plan(&p, s.st.x, s.st.y, alt_x, alt_y, cells, VF_MAX_PTS);
                float astar_ms = (float)(now_ns() - t0) / 1e6f;

                /* Drop points that are too close together, then add speeds. */
                int n = 0;
                for (int i = 0; i < r.n; i++) {
                    if (n > 0 && hypotf(cells[i].x - traj[n - 1].x, cells[i].y - traj[n - 1].y) < 0.1f)
                        continue;
                    traj[n++] = (vf_pt_t){ cells[i].x, cells[i].y, 0.0f };
                }
                vf_result_t vr = { VF_MALFORMED, 0, 0, 0, 0 };
                float vms = 0;
                if (r.result == AS_OK && n >= 2) {
                    vf_speed_profile(&g_lim, traj, n, 0.6f, 0.2f);
                    t0 = now_ns();
                    vr = verify_live(traj, n, s.st.x, s.st.y);
                    vms = (float)(now_ns() - t0) / 1e6f;
                }

                float look_x = s.goal.x, look_y = s.goal.y;
                vf_result_t full = vr;   /* the check of the whole path */
                if (vr.reason == VF_UNKNOWN) {
                    /* Look towards where the path ran into unseen ground. */
                    float acc = 0;
                    for (int i = 0; i + 1 < n; i++) {
                        acc += hypotf(traj[i + 1].x - traj[i].x, traj[i + 1].y - traj[i].y);
                        if (acc >= vr.at_m) { look_x = traj[i + 1].x; look_y = traj[i + 1].y; break; }
                    }
                }
                if (vr.reason == VF_UNKNOWN || vr.reason == VF_CLEARANCE || vr.reason == VF_TILT) {
                    /* The path fails somewhere ahead: unseen ground, or a
                     * tight spot (A* keeps lethal_r_m from obstacles, the
                     * check wants more), or a slope. Drive the part that
                     * passes, stop 0.5 m short and plan again from there with
                     * closer scans. The shortened path must pass the full
                     * check on its own. */
                    float keep = vr.at_m - 0.5f;
                    int m2 = cut_path(traj, n, keep);
                    if (keep >= 1.0f && m2 >= 2) {
                        vf_speed_profile(&g_lim, traj, m2, 0.6f, 0.0f);
                        vf_result_t v2 = verify_live(traj, m2, s.st.x, s.st.y);
                        if (v2.reason == VF_OK) {
                            n = m2;
                            vr = v2;
                        }
                    }
                }

                pthread_mutex_lock(&g_lock);
                g_astar.n = n;
                memcpy(g_astar.pts, traj, sizeof(vf_pt_t) * (size_t)n);
                g_astar.ok = r.result == AS_OK && vr.reason == VF_OK;
                g_astar.reason = r.result == AS_OK ? vr.reason : VF_MALFORMED;
                g_astar.look_x = look_x;
                g_astar.look_y = look_y;
                g_astar.t_ns = now_ns();
                g_astar.goal_count = s.goal_count;
                g_astar.version++;
                g_astar_ms = astar_ms;
                if (vms > 0) g_verify_ms = vms;
                if (r.result != AS_OK)
                    snprintf(g_plan_why, sizeof g_plan_why, "A* %s", AS_NAMES[-r.result]);
                else if (alt && n < 2)
                    snprintf(g_plan_why, sizeof g_plan_why, "goal blocked: holding %.1f m short of it",
                             hypotf(alt_x - s.goal.x, alt_y - s.goal.y));
                else if (vr.reason == VF_OK && full.reason != VF_OK)
                    snprintf(g_plan_why, sizeof g_plan_why, "partial: %s %.2f (limit %.2f) at %.1f m",
                             vf_reason_name(full.reason), full.value, full.limit, full.at_m);
                else if (vr.reason != VF_OK)
                    snprintf(g_plan_why, sizeof g_plan_why, "%s %.2f (limit %.2f) at %.1f m",
                             vf_reason_name(vr.reason), vr.value, vr.limit, vr.at_m);
                else if (alt)
                    snprintf(g_plan_why, sizeof g_plan_why, "goal blocked: heading %.1f m short of it",
                             hypotf(alt_x - s.goal.x, alt_y - s.goal.y));
                else
                    snprintf(g_plan_why, sizeof g_plan_why, "ok");
                pthread_mutex_unlock(&g_lock);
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
    set_prio(PRIO_AI);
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
        for (int i = 0; i < n; i++)
            traj[i] = (vf_pt_t){ msg.pts[i].x, msg.pts[i].y, msg.pts[i].v };
        vf_result_t r = verify_live(traj, n, s.st.x, s.st.y);
        int ok = r.reason == VF_OK;
        ai_reply(rcvid, ok, r.reason, r.value, r.limit);
        send_path(SIM_PATH_AI_PROPOSAL, ok ? SIM_VERDICT_ACCEPTED : SIM_VERDICT_REJECTED, traj, n);

        pthread_mutex_lock(&g_lock);
        if (ok) {
            g_ai_ok++;
            memcpy(g_ai.pts, traj, sizeof(vf_pt_t) * (size_t)n);
            g_ai.n = n;
            g_ai.ok = 1;
            g_ai.t_ns = now_ns();
            g_ai.goal_count = s.goal_count;
            g_ai.version++;
        } else {
            g_ai_rej++;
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

static void record_period(uint64_t t)
{
    if (g_last_tick) {
        int64_t d = (int64_t)(t - g_last_tick) - CTL_PERIOD_NS;
        uint32_t us = (uint32_t)(llabs(d) / 1000);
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
               n == NAV_COLLIDED || n == NAV_NO_PATH || n == NAV_TTC_STOP;
    event(warn ? SIM_EVENT_WARN : SIM_EVENT_INFO, "nav: %s -> %s", NAV_NAMES[g_nav], NAV_NAMES[n]);
    g_nav = n;
}

static float wrap(float a)
{
    while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

/* Pick the trajectory to follow. Returns the source; copies it if new. */
static int select_source(const snap_t *s, int *astar_reason, float *look_x, float *look_y)
{
    pthread_mutex_lock(&g_lock);
    int src = SRC_NONE;
    const traj_t *t = NULL;
    if (g_ai.ok && g_ai.goal_count == s->goal_count && ms_since(g_ai.t_ns) < AI_FRESH_MS &&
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

static void control_tick(uint32_t tick)
{
    uint64_t t = now_ns();
    record_period(t);
    if (read_sensors(&g_snap) != 0 && g_snap.state_rx_ns == 0)
        return;
    const snap_t *s = &g_snap;
    float v = 0.0f, w = 0.0f;
    nav_state_t n;
    int astar_reason;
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
    else if (s->goal_count == 0)
        n = NAV_NO_GOAL;
    else if (g_done_goal == s->goal_count ||
             hypotf(s->goal.x - s->st.x, s->goal.y - s->st.y) < GOAL_TOL_M) {
        g_done_goal = s->goal_count;
        n = NAV_GOAL_REACHED;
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
            v = fminf(o.v, cap);
            w = o.omega;
            if (o.done) { v = 0; w = 0; }
            n = NAV_DRIVING;
        }
    }
    set_nav(n);
    motor_write(v, w);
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
    char st[512];
    pthread_mutex_lock(&g_lock);
    int k = snprintf(st, sizeof st,
        "nav=%s;source=%s;plan=%s;ai_ok=%u;ai_rejected=%u;ai_rate_limited=%u;last_reject=%s;"
        "astar_ms=%.1f;verify_ms=%.2f;ttc_stops=%u;ctl_jitter_us=p99 %u / max %u;ctl_jit_win_us=%u;"
        "ctl_periods=%u;ctl_over1ms=%u;ctl_over5ms=%u",
        NAV_NAMES[g_nav], SRC_NAMES[g_nav == NAV_DRIVING ? g_src : SRC_NONE], g_plan_why,
        g_ai_ok, g_ai_rej, g_ai_limited, g_last_reject,
        g_astar_ms, g_verify_ms, g_ttc_stops, jitter_p99(), g_jit_max, g_jit_win,
        g_hist_n, g_over1ms, g_over5ms);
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
    g_lim = vf_default_limits();

    while (!(g_sens = map_ro(SENSOR_SHM_NAME, sizeof(sensor_shm_t))) ||
           !(g_map = map_ro(MAP_SHM_NAME, sizeof(map_shm_t)))) {
        printf("verifier: waiting for rover_io and perception\n");
        sleep(1);
    }

    name_attach_t *att = name_attach(NULL, VERIFIER_NAME, 0);
    if (!att) {
        perror("verifier: name_attach");
        return 1;
    }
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
        control_tick(tick);
        if (tick % 10 == 0)
            heartbeat(&g_sup_coid, PROC_VERIFIER);
        if (tick % 50 == 0)
            send_overlay();
    }
}

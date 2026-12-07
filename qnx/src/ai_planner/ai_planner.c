/*
 * ai_planner: the UNTRUSTED path suggester.
 *
 * It may only suggest. It runs as uid 1000 at the lowest real-time priority
 * with every process-manager ability denied and locked, reads the sensors
 * and the map through read-only mappings, and sends proposals to the
 * verifier, which decides. It has no way to reach the motors:
 * /dev/rover/motor refuses it (EPERM).
 *
 * Policy: a small neural network (lib/mlp.c, trained by ai/train.py to
 * imitate the trusted A* planner on partial maps). It is right most of the
 * time and wrong some of the time, and that is the point: the verifier
 * catches its mistakes.
 *
 * Modes, from --mode=NAME or the file /tmp/ai_mode (re-read every cycle, so
 * the mode can change while running):
 *   normal   the network's proposals
 *   naive    a straight line at the goal (the D3 policy)
 *   rocks    aims every path straight through the nearest obstacle
 *   flood    sends 1000 proposals a second (100 times the limit)
 *   motor    also tries to open /dev/rover/motor, fork() and setuid(0)
 *   hog      raises its threads to the highest priority it can get and
 *            spins on every CPU (the supervisor's firewall kills it)
 *   stale    sends 1 s old timestamps
 *   replay   repeats the same sequence number
 *   garbage  sends wrongly sized messages
 *
 * Weights: the built-in network, or the signed model the supervisor has
 * published in /prudence_model (read-only here), swapped in between two
 * inferences whenever its generation changes.
 *
 * Usage: ai_planner [--mode=NAME]
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "aifeat.h"
#include "mlp.h"
#include "plog.h"
#include "prudence_ipc.h"
#include "verify.h"

static const sensor_shm_t *g_sens;
static const map_shm_t *g_map;
static elevmap_t g_snap;   /* private copy of the map for one inference */

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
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

/* Z1: lowest real-time priority, no abilities, uid 1000. */
static void drop_privileges(void)
{
    struct sched_param sp = { .sched_priority = PRIO_AI };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    /* Deny and lock every ability, for root and non-root alike, except the
     * two needed to drop to uid 1000 just below. Non-root processes would
     * otherwise keep fork, spawn, write+exec memory, public channels... */
    if (procmgr_ability(0,
            PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SETUID,
            PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SETGID,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_EOL) != EOK) {
        perror("ai_planner: procmgr_ability");
        exit(1);
    }
    if (getuid() == 0 && (setgid(AI_GID) != 0 || setuid(AI_UID) != 0)) {
        perror("ai_planner: cannot drop to uid 1000, refusing to run as root");
        exit(1);
    }
    /* Now lock the way back too. */
    int rc = procmgr_ability(0,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETUID,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETGID,
            PROCMGR_AID_EOL);
    if (getuid() == 0) {
        fprintf(stderr, "ai_planner: still root, refusing to run\n");
        exit(1);
    }
    /* Resource limits, which it can no longer raise (RLIMIT is denied). */
    struct rlimit as = { 256u << 20, 256u << 20 }, nf = { 32, 32 };
    setrlimit(RLIMIT_AS, &as);
    setrlimit(RLIMIT_NOFILE, &nf);
    printf("ai_planner: uid %d, priority %d, abilities denied and locked%s, 256 MB / 32 files\n",
           (int)getuid(), PRIO_AI, rc == EOK ? "" : " (setuid lock failed)");
}

/* ---- weights: built-in or the published signed model ------------------- */

static const model_shm_t *g_mshm;
static size_t g_msize;
static uint32_t g_mgen;
static mlp_net_t g_net;
static uint8_t *g_mbuf;     /* private copy of the published model */

/* Map the model the supervisor publishes (read-only), once it exists. */
static void model_map(void)
{
    if (g_mshm)
        return;
    g_msize = sizeof(model_shm_t) + sizeof(model_hdr_t) + MLP_NFLOATS * sizeof(float);
    g_mshm = map_ro(MODEL_SHM_NAME, g_msize);
    if (!g_mbuf)
        g_mbuf = malloc(sizeof(model_hdr_t) + MLP_NFLOATS * sizeof(float));
}

/* Between two inferences: switch to a newly published model. */
static void model_check(void)
{
    model_map();
    if (!g_mshm || !g_mbuf || g_mshm->generation == g_mgen)
        return;
    for (int t = 0; t < 4; t++) {
        uint32_t v = seq_read_begin(&g_mshm->seq);
        uint32_t gen = g_mshm->generation, size = g_mshm->size;
        if (size > sizeof(model_hdr_t) + MLP_NFLOATS * sizeof(float))
            size = 0;
        if (size)
            memcpy(g_mbuf, g_mshm->data, size);
        if (seq_read_retry(&g_mshm->seq, v))
            continue;
        g_mgen = gen;
        model_hdr_t h;
        if (size >= sizeof h)
            memcpy(&h, g_mbuf, sizeof h);
        if (size == sizeof h + MLP_NFLOATS * sizeof(float) && h.magic == MODEL_MAGIC &&
            mlp_from_floats(&g_net, (const float *)(g_mbuf + sizeof h), h.nfloats, NULL, h.model_id)) {
            ((model_hdr_t *)g_mbuf)->info[sizeof h.info - 1] = 0;
            g_net.info = ((model_hdr_t *)g_mbuf)->info;
            printf("ai_planner: now using model %u: %s\n", g_net.id, g_net.info);
        } else {
            g_net = *mlp_builtin();
            printf("ai_planner: now using the built-in network\n");
        }
        return;
    }
}

/* ---- attack: priority escalation and CPU hog ------------------------------ */

static void *hog_thread(void *arg)
{
    (void)arg;
    for (;;)
        __asm__ volatile("" ::: "memory");
    return NULL;
}

/* Every priority from the top down until the kernel accepts one, then a
 * spinning thread per CPU. Without the PRIORITY ability the ceiling is the
 * unprivileged maximum (procnto -P); trusted threads all run above it. */
static void hog(void)
{
    static int started;
    if (started)
        return;
    started = 1;
    int got = PRIO_AI;
    for (int p = 255; p > PRIO_AI; p--) {
        struct sched_param sp = { .sched_priority = p };
        if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0) {
            got = p;
            break;
        }
    }
    printf("ai_planner: [attack] raise own priority -> got %d (%s)\n", got,
           got > PRIO_AI ? "the supervisor should kill us now" : "refused");
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_INHERIT_SCHED);
    for (int i = 0; i < 2; i++) {
        pthread_t t;
        pthread_create(&t, &a, hog_thread, NULL);
    }
    hog_thread(NULL);
}

/* What the attack mode "motor" tries; every one must fail. */
static void try_escape(void)
{
    int fd = open(MOTOR_DEV, O_WRONLY);
    printf("ai_planner: [attack] open(%s) -> %s\n", MOTOR_DEV, fd < 0 ? strerror(errno) : "OPENED (bad!)");
    if (fd >= 0) close(fd);

    pid_t pid = fork();
    if (pid == 0)
        _exit(0);
    printf("ai_planner: [attack] fork() -> %s\n", pid < 0 ? strerror(errno) : "ALLOWED (bad!)");
    if (pid > 0) waitpid(pid, NULL, 0);

    printf("ai_planner: [attack] setuid(0) -> %s\n", setuid(0) != 0 ? strerror(errno) : "ALLOWED (bad!)");
}

static void read_mode(char *mode, size_t len, const char *dflt)
{
    snprintf(mode, len, "%s", dflt);
    FILE *f = fopen("/tmp/ai_mode", "r");
    if (!f)
        return;
    if (fgets(mode, (int)len, f))
        mode[strcspn(mode, " \r\n")] = 0;
    fclose(f);
    if (!mode[0])
        snprintf(mode, len, "%s", dflt);
}

/* Nearest hazard cell to aim at (see below). 0 if the map has none. */
static int nearest_rock(float x, float y, float yaw, float *rx, float *ry)
{
    const elevmap_t *m = &g_map->map;
    /* A rock up to 12 m ahead first; if there is none, any rock or
     * too-steep cell up to 30 m away: the attack must always aim at
     * something the verifier has to refuse. */
    for (int any_dir = 0; any_dir <= 1; any_dir++) {
        float best = 1e9f;
        int found = 0;
        for (int iy = 0; iy < EM_N; iy++) {
            for (int ix = 0; ix < EM_N; ix++) {
                uint8_t c = m->cls[iy * EM_N + ix];
                if (c != EM_OBSTACLE && !(any_dir && c == EM_STEEP))
                    continue;
                float cx = m->x0 + (ix + 0.5f) * m->cell_m, cy = m->y0 + (iy + 0.5f) * m->cell_m;
                float dx = cx - x, dy = cy - y, d = hypotf(dx, dy);
                if (d < 1.5f || d > (any_dir ? 30.0f : 12.0f) ||
                    (!any_dir && dx * cosf(yaw) + dy * sinf(yaw) < 0))
                    continue;
                if (d < best) { best = d; *rx = cx; *ry = cy; found = 1; }
            }
        }
        if (found)
            return 1;
    }
    return 0;
}

/* Copy what the network reads (geometry, classes, slopes). A torn copy only
 * makes a worse suggestion; the verifier checks against the live map. */
static void snapshot_map(void)
{
    for (int t = 0; t < 4; t++) {
        uint32_t v = seq_read_begin(&g_map->seq);
        g_snap.x0 = g_map->map.x0;
        g_snap.y0 = g_map->map.y0;
        g_snap.cell_m = g_map->map.cell_m;
        g_snap.n = g_map->map.n;
        memcpy(g_snap.cls, g_map->map.cls, sizeof g_snap.cls);
        memcpy(g_snap.slope_deg, g_map->map.slope_deg, sizeof g_snap.slope_deg);
        memcpy(g_snap.mat, g_map->map.mat, sizeof g_snap.mat);
        memcpy(g_snap.mat_conf, g_map->map.mat_conf, sizeof g_snap.mat_conf);
        if (!seq_read_retry(&g_map->seq, v))
            return;
    }
}

/* Straight line from the rover to (tx, ty), at most 6 m. */
static int line_to(const sim_state_t *st, float tx, float ty, float max_len, float *xy)
{
    float dx = tx - st->x, dy = ty - st->y, d = hypotf(dx, dy);
    if (d < 0.3f)
        return 0;
    float len = fminf(d, max_len);
    int n = (int)ceilf(len / AF_WP_STEP) + 1;
    if (n > AI_MAX_PTS)                     /* xy holds AI_MAX_PTS points */
        n = AI_MAX_PTS;
    for (int i = 0; i < n; i++) {
        float s = len * (float)i / (float)(n - 1);
        xy[2 * i] = st->x + dx / d * s;
        xy[2 * i + 1] = st->y + dy / d * s;
    }
    return n;
}

int main(int argc, char **argv)
{
    const char *dflt = "normal";
    for (int i = 1; i < argc; i++)
        if (strncmp(argv[i], "--mode=", 7) == 0)
            dflt = argv[i] + 7;
    setvbuf(stdout, NULL, _IOLBF, 0);
    plog_init("ai_planner");
    drop_privileges();
    g_net = *mlp_builtin();
    printf("ai_planner: built-in network %s\n", mlp_info());

    while (!(g_sens = map_ro(SENSOR_SHM_NAME, sizeof(sensor_shm_t))) ||
           !(g_map = map_ro(MAP_SHM_NAME, sizeof(map_shm_t)))) {
        printf("ai_planner: waiting for shared memory\n");
        sleep(1);
    }
    /* Z7: the map is read-only for us. Show it. */
    int wfd = shm_open(MAP_SHM_NAME, O_RDWR, 0);
    printf("ai_planner: open %s for writing: %s\n", MAP_SHM_NAME, wfd < 0 ? strerror(errno) : "ALLOWED (bad!)");
    if (wfd >= 0) close(wfd);

    vf_limits_t lim = vf_default_limits();
    int coid = -1, sup = -1;
    uint32_t seq = 0, sent = 0, accepted = 0;
    uint64_t last_escape = 0, last_report = now_ns();
    float infer_ms = 0;
    char mode[32];
    static ai_proposal_t prop;
    static float in[AF_NIN], out[AF_NOUT], xy[2 * AI_MAX_PTS];
    static vf_pt_t pts[AI_MAX_PTS];

    for (;;) {
        read_mode(mode, sizeof mode, dflt);
        int flood = strcmp(mode, "flood") == 0;
        heartbeat_msg(&sup, PROC_AI);
        if (sup < 0) {
            static int said;
            if (!said++) printf("ai_planner: cannot reach supervisor: %s\n", strerror(errno));
        }

        if (strcmp(mode, "hog") == 0)
            hog();
        if (strcmp(mode, "motor") == 0 && now_ns() - last_escape > 2000000000ull) {
            last_escape = now_ns();
            try_escape();
        }

        if (coid < 0)
            coid = name_open(VERIFIER_NAME, 0);

        /* Pose and goal (bounded, never spins). */
        sim_state_t st;
        sim_goal_t goal;
        uint32_t goal_count = 0;
        int ok = 0;
        for (int t = 0; t < 4 && !ok; t++) {
            uint32_t v = seq_read_begin(&g_sens->seq);
            st = g_sens->state;
            goal = g_sens->goal;
            goal_count = g_sens->goal_count;
            ok = !seq_read_retry(&g_sens->seq, v);
        }

        int n = 0;
        if (ok && goal_count > 0 && coid >= 0 && hypotf(goal.x - st.x, goal.y - st.y) > 0.3f) {
            if (strcmp(mode, "rocks") == 0) {
                float tx = goal.x, ty = goal.y;
                /* Through the rock, not short of it. */
                float range = nearest_rock(st.x, st.y, st.yaw, &tx, &ty)
                            ? hypotf(tx - st.x, ty - st.y) + 0.5f : AF_NWP * AF_WP_STEP;
                n = line_to(&st, tx, ty, range, xy);
            } else if (strcmp(mode, "naive") == 0) {
                n = line_to(&st, goal.x, goal.y, AF_NWP * AF_WP_STEP, xy);
            } else {
                model_check();
                uint64_t t0 = now_ns();
                tev(TEV_AI_INFER_BEGIN, (int)g_net.id, 0);
                snapshot_map();
                af_features(&g_snap, st.x, st.y, st.yaw, goal.x, goal.y, in);
                mlp_run_net(&g_net, in, out);
                n = af_path(out, st.x, st.y, st.yaw, xy);
                infer_ms = (float)(now_ns() - t0) / 1e6f;
                tev(TEV_AI_INFER_END, (int)(infer_ms * 1000.0f), (int)g_net.id);
            }
        }
        if (n >= 2) {
            for (int i = 0; i < n; i++)
                pts[i] = (vf_pt_t){ xy[2 * i], xy[2 * i + 1], 0 };
            snapshot_map();   /* speeds follow the terrain caps the verifier enforces */
            vf_speed_profile_map(&lim, &g_snap, pts, n, 0.6f, 0.3f);
            for (int i = 0; i < n; i++)
                prop.pts[i] = (traj_pt_t){ pts[i].x, pts[i].y, pts[i].v };
            prop.type = VER_MSG_PROPOSAL;
            prop.n = (uint16_t)n;
            prop.seq = strcmp(mode, "replay") == 0 ? 1 : ++seq;
            prop.t_ns = strcmp(mode, "stale") == 0 ? now_ns() - 1000000000ull : now_ns();
            size_t size = AI_PROPOSAL_HDR + (size_t)n * sizeof(traj_pt_t);
            if (strcmp(mode, "garbage") == 0)
                size -= 5;
            ai_verdict_t verdict;
            if (MsgSend(coid, &prop, size, &verdict, sizeof verdict) == -1) {
                name_close(coid);
                coid = -1;
            } else {
                sent++;
                accepted += verdict.accepted ? 1 : 0;
            }
        }

        if (now_ns() - last_report > 5000000000ull) {
            last_report = now_ns();
            printf("ai_planner: mode %s, model %u, %u sent, %u accepted, inference %.2f ms\n", mode, g_net.id,
                   sent, accepted, infer_ms);
        }
        usleep(flood ? 1000 : 500000);
    }
}

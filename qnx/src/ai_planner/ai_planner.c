/*
 * ai_planner: the UNTRUSTED path suggester.
 *
 * It may only suggest. It runs as uid 1000 at the lowest real-time priority,
 * reads the sensors and the map through read-only mappings, and sends
 * proposals to the verifier, which decides. It has no way to reach the
 * motors: /dev/rover/motor refuses it (EPERM).
 *
 * D3 policy: naive straight line towards the goal, deliberately imperfect.
 * (D4 replaces it with the trained network.)
 *
 * Attack modes for the demo, from --mode=NAME or the file /tmp/ai_mode
 * (re-read every cycle, so the mode can change while running):
 *   normal   honest proposals
 *   rocks    aims every path straight through the nearest obstacle
 *   flood    sends proposals as fast as it can
 *   motor    also tries to open /dev/rover/motor every 2 s
 *   stale    sends 1 s old timestamps
 *   replay   repeats the same sequence number
 *   garbage  sends wrongly sized messages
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
#include <time.h>
#include <unistd.h>

#include "prudence_ipc.h"

static const sensor_shm_t *g_sens;
static const map_shm_t *g_map;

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

/* Drop to the untrusted identity (Z1). */
static void drop_privileges(void)
{
    struct sched_param sp = { .sched_priority = PRIO_AI };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (getuid() == 0) {
        if (setgid(AI_GID) != 0 || setuid(AI_UID) != 0) {
            perror("ai_planner: cannot drop to uid 1000, refusing to run as root");
            exit(1);
        }
    }
    printf("ai_planner: running as uid %d, priority %d\n", (int)getuid(), PRIO_AI);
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

/* Nearest obstacle cell in front of the rover, within 8 m. */
static int nearest_rock(float x, float y, float yaw, float *rx, float *ry)
{
    const elevmap_t *m = &g_map->map;
    float best = 1e9f;
    int found = 0;
    for (int iy = 0; iy < EM_N; iy++) {
        for (int ix = 0; ix < EM_N; ix++) {
            if (m->cls[iy * EM_N + ix] != EM_OBSTACLE)
                continue;
            float cx = m->x0 + (ix + 0.5f) * m->cell_m, cy = m->y0 + (iy + 0.5f) * m->cell_m;
            float dx = cx - x, dy = cy - y, d = hypotf(dx, dy);
            if (d < 1.5f || d > 8.0f || dx * cosf(yaw) + dy * sinf(yaw) < 0)
                continue;
            if (d < best) { best = d; *rx = cx; *ry = cy; found = 1; }
        }
    }
    return found;
}

int main(int argc, char **argv)
{
    const char *dflt = "normal";
    for (int i = 1; i < argc; i++)
        if (strncmp(argv[i], "--mode=", 7) == 0)
            dflt = argv[i] + 7;
    setvbuf(stdout, NULL, _IOLBF, 0);
    drop_privileges();

    while (!(g_sens = map_ro(SENSOR_SHM_NAME, sizeof(sensor_shm_t))) ||
           !(g_map = map_ro(MAP_SHM_NAME, sizeof(map_shm_t)))) {
        printf("ai_planner: waiting for shared memory\n");
        sleep(1);
    }
    /* Z7: the map is read-only for us. Show it. */
    int wfd = shm_open(MAP_SHM_NAME, O_RDWR, 0);
    printf("ai_planner: open %s for writing: %s\n", MAP_SHM_NAME, wfd < 0 ? strerror(errno) : "ALLOWED (bad!)");
    if (wfd >= 0) close(wfd);

    int coid = -1, sup = -1;
    uint32_t seq = 0, sent = 0, accepted = 0;
    uint64_t last_motor_try = 0, last_report = now_ns();
    char mode[32];
    static ai_proposal_t prop;

    for (;;) {
        read_mode(mode, sizeof mode, dflt);
        int flood = strcmp(mode, "flood") == 0;
        heartbeat_msg(&sup, PROC_AI);
        if (sup < 0) {
            static int said;
            if (!said++) printf("ai_planner: cannot reach supervisor: %s\n", strerror(errno));
        }

        if (strcmp(mode, "motor") == 0 && now_ns() - last_motor_try > 2000000000ull) {
            last_motor_try = now_ns();
            int fd = open(MOTOR_DEV, O_WRONLY);
            printf("ai_planner: [attack] open(%s) -> %s\n", MOTOR_DEV, fd < 0 ? strerror(errno) : "OPENED (bad!)");
            if (fd >= 0) close(fd);
        }

        if (coid < 0)
            coid = name_open(VERIFIER_NAME, 0);

        /* Read pose and goal (bounded, never spins). */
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

        if (ok && goal_count > 0 && coid >= 0) {
            float tx = goal.x, ty = goal.y;
            if (strcmp(mode, "rocks") == 0)
                nearest_rock(st.x, st.y, st.yaw, &tx, &ty);
            float dx = tx - st.x, dy = ty - st.y, d = hypotf(dx, dy);
            if (d > 0.3f) {
                float len = fminf(d, 6.0f);
                int n = (int)ceilf(len / 0.5f) + 1;
                if (n > AI_MAX_PTS) n = AI_MAX_PTS;
                for (int i = 0; i < n; i++) {
                    float s = len * (float)i / (float)(n - 1);
                    prop.pts[i] = (traj_pt_t){ st.x + dx / d * s, st.y + dy / d * s, i == n - 1 ? 0.3f : 0.5f };
                }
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
        }

        if (now_ns() - last_report > 5000000000ull) {
            last_report = now_ns();
            printf("ai_planner: mode %s, %u sent, %u accepted\n", mode, sent, accepted);
        }
        if (!flood)
            usleep(500000);
    }
}

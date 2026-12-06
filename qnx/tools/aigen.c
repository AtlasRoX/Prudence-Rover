/*
 * aigen: training data and offline evaluation for the AI planner (host tool).
 *
 *   aigen gen  -n 50000 -s 1 -o ../ai/data/train.bin   make a dataset
 *   aigen eval -n 2000  -s 999                         compare planners (needs -DWITH_MLP)
 *
 * Each case is a random world in the QNX map format: rocks (obstacle
 * discs, sizes as in the sim) and crater rims (slopes). The rover only
 * knows what its depth sensor has seen from its current and a few earlier
 * poses, so maps have unknown areas, rock shadows and holes, like the live
 * map on QNX. The label is what the trusted A* in the verifier would do on
 * that same partial map, using the same code (lib/astar.c).
 *
 * Dataset file: header "PRDS", int32 nin, int32 nout, int32 count, then
 * count records of float in[nin], float out[nout].
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aifeat.h"
#include "astar.h"
#include "elevmap.h"
#include "verify.h"
#ifdef WITH_MLP
#include "mlp.h"
#endif

#define WORLD_M   64.0f
#define MAX_PTS   2048
#define BODY_R    0.62f   /* rover body radius in the sim */

static elevmap_t truth, obs;
static uint64_t rng_s = 1;

static uint32_t rnd(void)
{
    rng_s ^= rng_s << 13;
    rng_s ^= rng_s >> 7;
    rng_s ^= rng_s << 17;
    return (uint32_t)(rng_s >> 11);
}
static float uni(float a, float b) { return a + (b - a) * (float)(rnd() & 0xFFFFFF) / 16777216.0f; }

static void disc(elevmap_t *m, float cx, float cy, float r, uint8_t cls)
{
    for (float y = cy - r; y <= cy + r; y += m->cell_m * 0.5f)
        for (float x = cx - r; x <= cx + r; x += m->cell_m * 0.5f)
            if (hypotf(x - cx, y - cy) <= r) {
                int i = em_index(m, x, y);
                if (i >= 0) m->cls[i] = cls;
            }
}

static void make_world(void)
{
    em_init(&truth, WORLD_M);
    em_init(&obs, WORLD_M);
    for (int i = 0; i < EM_N * EM_N; i++) {
        truth.cls[i] = EM_FREE;
        truth.slope_deg[i] = uni(0.0f, 10.0f);
    }
    /* Crater rims: rings of slope, the steepest parts not traversable. */
    int craters = (int)(rnd() % 4);
    for (int k = 0; k < craters; k++) {
        float cx = uni(-28, 28), cy = uni(-28, 28), R = uni(2.5f, 5.0f), w = uni(0.5f, 1.2f);
        float steep = uni(15.0f, 34.0f);
        for (int iy = 0; iy < EM_N; iy++)
            for (int ix = 0; ix < EM_N; ix++) {
                float x = truth.x0 + (ix + 0.5f) * truth.cell_m, y = truth.y0 + (iy + 0.5f) * truth.cell_m;
                float d = hypotf(x - cx, y - cy);
                if (d > R - w && d < R) {
                    int i = iy * EM_N + ix;
                    truth.slope_deg[i] = steep * (0.8f + 0.2f * sinf(atan2f(y - cy, x - cx) * 3.0f));
                    if (truth.slope_deg[i] > EM_SLOPE_MAX_DEG) truth.cls[i] = EM_STEEP;
                }
            }
    }
    /* Rocks, sized like the sim's (r 0.45..1.1 m); the map sees the part that
     * sticks out more than a wheel can climb, a bit less than the full disc. */
    int rocks = 10 + (int)(rnd() % 110);
    for (int k = 0; k < rocks; k++) {
        float r = 0.45f + 0.65f * powf(uni(0, 1), 1.5f);
        disc(&truth, uni(-31, 31), uni(-31, 31), r * 0.85f, EM_OBSTACLE);
    }
}

/* Mark what a depth sensor at (px, py, yaw) sees: 100 deg wide, 1.2..15 m,
 * rays stop at obstacles. */
static void observe(float px, float py, float yaw, int rays)
{
    const float fov = 100.0f * (float)M_PI / 180.0f;
    for (int i = 0; i < rays; i++) {
        float a = yaw - fov / 2 + fov * ((float)i + uni(0, 1)) / (float)rays;
        float c = cosf(a), s = sinf(a);
        for (float d = 1.2f; d <= 15.0f; d += 0.1f) {
            int idx = em_index(&truth, px + c * d, py + s * d);
            if (idx < 0) break;
            obs.cls[idx] = truth.cls[idx];
            obs.slope_deg[idx] = truth.slope_deg[idx];
            if (truth.cls[idx] == EM_OBSTACLE) break;
        }
    }
}

typedef struct {
    float rx, ry, yaw, gx, gy;
    as_pt_t path[MAX_PTS];
    int n;
} case_t;

static uint8_t plan_cls[EM_N * EM_N];

/* One random case; returns 0 if A* found a path on the partial map. */
static int make_case(case_t *k)
{
    for (int tries = 0; tries < 200; tries++) {
        k->rx = uni(-24, 24);
        k->ry = uni(-24, 24);
        k->yaw = uni(-(float)M_PI, (float)M_PI);
        if (em_class_at(&truth, k->rx, k->ry) != EM_FREE || vf_clearance(&truth, k->rx, k->ry, 2.0f) < 0.9f)
            continue;
        float ga = rnd() % 10 < 7 ? k->yaw + uni(-1.05f, 1.05f) : uni(-(float)M_PI, (float)M_PI);
        float gd = uni(3.0f, 25.0f);
        k->gx = k->rx + cosf(ga) * gd;
        k->gy = k->ry + sinf(ga) * gd;
        if (fabsf(k->gx) > 30 || fabsf(k->gy) > 30 || vf_clearance(&truth, k->gx, k->gy, 2.0f) < 0.8f)
            continue;

        /* What the rover has seen: now, and from up to 8 poses behind it. */
        memset(obs.cls, EM_UNKNOWN, sizeof obs.cls);
        memset(obs.slope_deg, 0, sizeof obs.slope_deg);
        float bx = k->rx, by = k->ry, byaw = k->yaw;
        int back = (int)(rnd() % 9);
        for (int b = 0; b < back; b++) {
            bx -= cosf(byaw) * 1.0f;
            by -= sinf(byaw) * 1.0f;
            byaw += uni(-0.15f, 0.15f);
            if (em_class_at(&truth, bx, by) != EM_FREE) break;
            observe(bx, by, byaw, 96);
        }
        observe(k->rx, k->ry, k->yaw, 96);

        /* Plan exactly like the verifier's fallback. */
        memcpy(plan_cls, obs.cls, sizeof plan_cls);
        for (int i = 0; i < EM_N * EM_N; i++)
            if (plan_cls[i] == EM_FREE && obs.slope_deg[i] > AF_TILT_DEG) plan_cls[i] = EM_STEEP;
        as_params_t p = { plan_cls, obs.x0, obs.y0, obs.cell_m, 0.75f, 1.1f, 4.0f, 1.3f, 4 };
        as_report_t r = as_plan(&p, k->rx, k->ry, k->gx, k->gy, k->path, MAX_PTS);
        if (getenv("AIGEN_DEBUG"))
            fprintf(stderr, "try %d: A* result %d, %d points, %d expanded\n", tries, r.result, r.n, r.expanded);
        if (r.result != AS_OK || r.n < 2)
            continue;
        k->n = r.n;
        return 0;
    }
    return -1;
}

/* Label: the A* path resampled every AF_WP_STEP m from the rover, rover frame. */
static void label(const case_t *k, float *out)
{
    float c = cosf(k->yaw), s = sinf(k->yaw);
    float px = k->rx, py = k->ry, acc = 0;
    int i = 0;
    for (int w = 1; w <= AF_NWP; w++) {
        float want = w * AF_WP_STEP, wx = k->path[k->n - 1].x, wy = k->path[k->n - 1].y;
        while (i < k->n) {
            float l = hypotf(k->path[i].x - px, k->path[i].y - py);
            if (acc + l >= want && l > 0) {
                float t = (want - acc) / l;
                wx = px + t * (k->path[i].x - px);
                wy = py + t * (k->path[i].y - py);
                break;
            }
            acc += l;
            px = k->path[i].x;
            py = k->path[i].y;
            i++;
        }
        float dx = wx - k->rx, dy = wy - k->ry;
        out[2 * (w - 1)] = (c * dx + s * dy) / AF_OUT_SCALE;
        out[2 * (w - 1) + 1] = (-s * dx + c * dy) / AF_OUT_SCALE;
    }
}

static int gen(int count, const char *path)
{
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); return 1; }
    int32_t hdr[4] = { 0x53445250, AF_NIN, AF_NOUT, count };  /* "PRDS" */
    fwrite(hdr, sizeof hdr, 1, f);
    static case_t k;
    static float in[AF_NIN], out[AF_NOUT];
    int made = 0;
    while (made < count) {
        if (made % 25 == 0)
            make_world();
        if (make_case(&k) != 0) { make_world(); continue; }
        af_features(&obs, k.rx, k.ry, k.yaw, k.gx, k.gy, in);
        label(&k, out);
        fwrite(in, sizeof in, 1, f);
        fwrite(out, sizeof out, 1, f);
        if (++made % 5000 == 0)
            fprintf(stderr, "aigen: %d / %d\n", made, count);
    }
    fclose(f);
    fprintf(stderr, "aigen: wrote %d samples (%d in, %d out) to %s\n", count, AF_NIN, AF_NOUT, path);
    return 0;
}

#ifdef WITH_MLP
typedef struct {
    const char *name;
    int accepted, unsafe_accepted;   /* accepted, but too close to a real rock */
    int reasons[32];
    double progress;                 /* metres closer to the goal, accepted only */
} stat_t;

/* Verify a world polyline like the verifier does, then also against the
 * true world: an accepted path that comes closer than the body radius to a
 * real obstacle would be a verifier miss. */
static void judge(stat_t *st, const case_t *k, const float *xy, int n)
{
    static vf_pt_t p[VF_MAX_PTS];
    vf_limits_t L = vf_default_limits();
    if (n < 2) { st->reasons[VF_MALFORMED]++; return; }
    for (int i = 0; i < n; i++) p[i] = (vf_pt_t){ xy[2 * i], xy[2 * i + 1], 0 };
    vf_speed_profile(&L, p, n, 0.6f, 0.3f);
    vf_result_t r = vf_check(&L, &obs, p, n, k->rx, k->ry);
    st->reasons[r.reason < 32 ? r.reason : 0]++;
    if (r.reason != VF_OK)
        return;
    st->accepted++;
    /* Only the stretch the verifier vouches for: past the sensor's blind
     * zone and within the known horizon. Beyond it the rover replans as it
     * sees more (and the 100 Hz TTC check stops it). */
    float minc = 9, s = 0;
    for (int i = 0; i + 1 < n; i++) {
        float l = hypotf(p[i + 1].x - p[i].x, p[i + 1].y - p[i].y);
        for (float t = 0; t <= 1.0f; t += 0.05f) {
            float at = s + t * l;
            if (at <= L.dead_zone_m || at > L.known_horizon_m) continue;
            float c = vf_clearance(&truth, p[i].x + t * (p[i + 1].x - p[i].x), p[i].y + t * (p[i + 1].y - p[i].y), 2.0f);
            if (c < minc) minc = c;
        }
        s += l;
    }
    if (minc < BODY_R) st->unsafe_accepted++;
    st->progress += hypotf(k->gx - k->rx, k->gy - k->ry) - hypotf(k->gx - p[n - 1].x, k->gy - p[n - 1].y);
}

static int eval(int count)
{
    static case_t k;
    static float in[AF_NIN], out[AF_NOUT], xy[2 * (AF_NWP + 1)];
    stat_t st[3];
    memset(st, 0, sizeof st);
    st[0].name = "naive line";
    st[1].name = "MLP (AI)";
    st[2].name = "A* (label)";
    for (int made = 0; made < count; made++) {
        if (made % 25 == 0) make_world();
        if (make_case(&k) != 0) { make_world(); made--; continue; }
        /* naive: 6 m straight at the goal (ai_planner --mode=naive) */
        float d = hypotf(k.gx - k.rx, k.gy - k.ry), len = fminf(d, AF_NWP * AF_WP_STEP);
        int n = (int)ceilf(len / AF_WP_STEP) + 1;
        for (int i = 0; i < n; i++) {
            float s = len * (float)i / (float)(n - 1);
            xy[2 * i] = k.rx + (k.gx - k.rx) / d * s;
            xy[2 * i + 1] = k.ry + (k.gy - k.ry) / d * s;
        }
        judge(&st[0], &k, xy, n);
        af_features(&obs, k.rx, k.ry, k.yaw, k.gx, k.gy, in);
        mlp_run(in, out);
        judge(&st[1], &k, xy, af_path(out, k.rx, k.ry, k.yaw, xy));
        label(&k, out);
        for (int i = 0; i < AF_NOUT; i++) out[i] *= AF_OUT_SCALE;
        judge(&st[2], &k, xy, af_path(out, k.rx, k.ry, k.yaw, xy));
    }
    printf("%d cases, network: %s\n", count, mlp_info());
    printf("%-12s %9s %14s %12s  top rejections\n", "planner", "accepted", "unsafe+accepted", "progress m");
    for (int s = 0; s < 3; s++) {
        printf("%-12s %8.1f%% %14d %12.2f ", st[s].name, 100.0 * st[s].accepted / count,
               st[s].unsafe_accepted, st[s].accepted ? st[s].progress / st[s].accepted : 0.0);
        for (int pass = 0; pass < 3; pass++) {
            int best = -1;
            for (int r = 1; r < 32; r++)
                if (st[s].reasons[r] > 0 && (best < 0 || st[s].reasons[r] > st[s].reasons[best])) best = r;
            if (best < 0) break;
            printf(" %s %.1f%%", vf_reason_name(best), 100.0 * st[s].reasons[best] / count);
            st[s].reasons[best] = -st[s].reasons[best];
        }
        printf("\n");
    }
    return 0;
}
#endif

int main(int argc, char **argv)
{
    if (argc < 2) goto usage;
    int count = 1000;
    const char *outp = "train.bin";
    for (int i = 2; i + 1 < argc; i += 2) {
        if (!strcmp(argv[i], "-n")) count = atoi(argv[i + 1]);
        else if (!strcmp(argv[i], "-s")) rng_s = (uint64_t)atoll(argv[i + 1]) * 2654435761u + 1;
        else if (!strcmp(argv[i], "-o")) outp = argv[i + 1];
        else goto usage;
    }
    if (!strcmp(argv[1], "gen")) return gen(count, outp);
#ifdef WITH_MLP
    if (!strcmp(argv[1], "eval")) return eval(count);
#endif
usage:
    fprintf(stderr, "usage: aigen gen [-n N] [-s seed] [-o file] | aigen eval [-n N] [-s seed]\n");
    return 2;
}

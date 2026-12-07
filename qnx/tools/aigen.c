/*
 * aigen: training data and offline evaluation for the AI planner (host tool).
 *
 *   aigen gen    -n 60000 -s 1 -o ../ai/data/train.bin   make a dataset
 *   aigen dagger -n 30000 -s 3 -o ../ai/data/dagger.bin  on-policy states (needs -DWITH_MLP)
 *   aigen eval   -n 3000  -s 999                         compare planners (needs -DWITH_MLP)
 *
 * Options: -w DIR    also use worlds exported by the simulator (the world_*.bin or .prwd files in DIR)
 *          -m 0|1|2  world mix: 0 sim worlds only, 1 synthetic only, 2 both
 *
 * Worlds. Each case is a Mars-like world in the QNX map format, built from a
 * height field and a terrain-type layer, the way the rover sees Jezero:
 *   - rolling soil plains, bedrock plates, gravel with sharp embedded rocks;
 *   - sand sheets, ripple and dune fields (Opportunity's "Purgatory" ripple
 *     was 0.3 m tall and 2.5 m wide), sand hills and stone hills;
 *   - impact craters with raised rims and steep walls;
 *   - rocks drawn from the Golombek size-frequency model used for Mars
 *     landing-site safety, F(D) = k exp(-q D), rock cover k from 2 to 20 %;
 *   - crusted sand that the camera classifies as firm soil (Spirit at
 *     "Troy"): a hidden hazard the map cannot show, only the slip monitor.
 * The simulator's own worlds can be mixed in with -w (export them with
 * "godot --headless -- --export-worlds DIR").
 *
 * The rover only knows what its sensors have seen from its current and a few
 * earlier poses (mast camera to 15 m, front and rear Hazcams near the
 * wheels): rays stop at rocks, hills and dunes hide what is behind
 * them, and the terrain classifier gets less sure with distance and is
 * sometimes wrong. So maps have unknown areas, shadows and uncertain terrain,
 * like the live map on QNX.
 *
 * Labels. The expert is the verifier's own planner (lib/trav.c risk and
 * lib/energy.c energy per metre, lib/astar.c any-angle A*) on that same
 * partial map, run with extra margins (wider
 * obstacle clearance, a lower tilt and slip limit), and a label is kept only
 * if the trusted verifier accepts it. The network so learns paths that pass
 * the checks with room to spare, not ones on the edge.
 *
 * DAgger. "dagger" rolls the current network out in the worlds: at each
 * step the rover drives 1.5 m along the network's path when the verifier
 * accepts it (the expert's otherwise), sees more, and the expert labels the
 * state it actually reached. These are the states the network gets itself
 * into, which plain behaviour cloning never shows it.
 *
 * Dataset file: header "PRDS", int32 nin, int32 nout, int32 count, then
 * count records of float in[nin], float out[nout].
 */
#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aifeat.h"
#include "astar.h"
#include "elevmap.h"
#include "energy.h"
#include "trav.h"
#include "verify.h"
#ifdef WITH_MLP
#include "mlp.h"
#endif

#define WORLD_M     64.0f
#define MAX_PTS     2048
#define BODY_R      0.62f   /* rover body radius in the sim */
#define CAM_H       1.5f    /* mast camera height above the ground */
#define MAT_CRUST   6       /* sim only: crusted sand, looks like soil */
#define N_SCEN      17      /* scenario ids from the sim; SCEN_SYNTH for ours */
#define SCEN_SYNTH  16
#define MAX_WORLDS  512

/* Margins of the expert over the verifier's limits. */
#define EXP_LETHAL_M   0.90f   /* verifier 0.75 */
#define EXP_MARGIN_M   1.25f
#define EXP_TILT_DEG   3.0f
#define EXP_SLIP       0.35f   /* plan limit 0.40 */

static const char *const SCEN_NAMES[N_SCEN] = {
    "flat", "rocky", "sand", "dunes", "narrow", "boulders", "crater", "mixed",
    "hidden", "lowconf", "slip", "percept", "multi", "impossible", "demo", "lowpower", "synthetic"
};

static elevmap_t truth, obs;
static float hgt[EM_N * EM_N];         /* true ground height              */
static uint8_t true_mat[EM_N * EM_N];  /* what the wheels feel (crust = sand) */
static int scen = SCEN_SYNTH;
static uint64_t rng_s = 1;

static char *worlds[MAX_WORLDS];
static int n_worlds, world_mix = -1;

static uint32_t rnd(void)
{
    rng_s ^= rng_s << 13;
    rng_s ^= rng_s >> 7;
    rng_s ^= rng_s << 17;
    return (uint32_t)(rng_s >> 11);
}
static float uni(float a, float b) { return a + (b - a) * (float)(rnd() & 0xFFFFFF) / 16777216.0f; }
static float gauss(void)
{
    float u = uni(1e-6f, 1.0f), v = uni(0.0f, 1.0f);
    return sqrtf(-2.0f * logf(u)) * cosf(6.2831853f * v);
}

static float cx_of(int ix) { return truth.x0 + (ix + 0.5f) * truth.cell_m; }
static float cy_of(int iy) { return truth.y0 + (iy + 0.5f) * truth.cell_m; }

static void disc_cls(float cx, float cy, float r, uint8_t cls, uint8_t mat)
{
    for (float y = cy - r; y <= cy + r; y += truth.cell_m * 0.5f)
        for (float x = cx - r; x <= cx + r; x += truth.cell_m * 0.5f)
            if (hypotf(x - cx, y - cy) <= r) {
                int i = em_index(&truth, x, y);
                if (i < 0) continue;
                truth.cls[i] = cls;
                truth.mat[i] = mat;
                true_mat[i] = mat;
            }
}

/* Slope from the height field (central differences over 0.5 m), then the
 * classes: steeper than the map's limit is EM_STEEP. Rocks keep EM_OBSTACLE. */
static void finish_world(void)
{
    const float c = truth.cell_m;
    for (int iy = 0; iy < EM_N; iy++)
        for (int ix = 0; ix < EM_N; ix++) {
            int i = iy * EM_N + ix;
            int xa = ix > 0 ? ix - 1 : ix, xb = ix < EM_N - 1 ? ix + 1 : ix;
            int ya = iy > 0 ? iy - 1 : iy, yb = iy < EM_N - 1 ? iy + 1 : iy;
            float gx = (hgt[iy * EM_N + xb] - hgt[iy * EM_N + xa]) / ((xb - xa) * c);
            float gy = (hgt[yb * EM_N + ix] - hgt[ya * EM_N + ix]) / ((yb - ya) * c);
            truth.slope_deg[i] = atanf(hypotf(gx, gy)) * 57.29578f;
            truth.mat_conf[i] = 255;
            if (truth.cls[i] == EM_FREE && truth.slope_deg[i] > EM_SLOPE_MAX_DEG)
                truth.cls[i] = EM_STEEP;
        }
}

static void reset_truth(void)
{
    em_init(&truth, WORLD_M);
    em_init(&obs, WORLD_M);
    for (int i = 0; i < EM_N * EM_N; i++) {
        truth.cls[i] = EM_FREE;
        truth.mat[i] = EM_MAT_SOIL;
        true_mat[i] = EM_MAT_SOIL;
        hgt[i] = 0.0f;
    }
}

/* Paint a material in a soft-edged blob; truth is what the camera would call
 * it, phys what the wheels feel. */
static void blob_mat(float cx, float cy, float r, uint8_t look, uint8_t phys)
{
    for (int iy = 0; iy < EM_N; iy++)
        for (int ix = 0; ix < EM_N; ix++) {
            float x = cx_of(ix), y = cy_of(iy);
            float a = atan2f(y - cy, x - cx);
            float rr = r * (1.0f + 0.25f * sinf(3.0f * a + cx) + 0.12f * sinf(7.0f * a + cy));
            if (hypotf(x - cx, y - cy) < rr) {
                truth.mat[iy * EM_N + ix] = look;
                true_mat[iy * EM_N + ix] = phys;
            }
        }
}

/* Golombek rock model: cumulative fractional area covered by rocks of
 * diameter >= D is k exp(-q D), q = 1.79 + 0.152 / k. Each rock sticks out
 * 0.25..0.55 of its diameter (as in the sim); only rocks that stick out more
 * than the map's step limit are obstacles: the rocker-bogie climbs the rest. */
static void golombek_rocks(float k, float area_m2)
{
    enum { NB = 200 };
    static float cdf[NB + 1];
    const float d0 = 0.35f, d1 = 2.5f, dd = (d1 - d0) / NB, q = 1.79f + 0.152f / k;
    cdf[0] = 0;
    for (int b = 0; b < NB; b++) {
        float D = d0 + (b + 0.5f) * dd;
        float n = k * q * expf(-q * D) / (0.7853982f * D * D);  /* rocks per m2 per m of D */
        cdf[b + 1] = cdf[b] + n * dd;
    }
    int count = (int)(cdf[NB] * area_m2 + 0.5f);
    if (count > 1500) count = 1500;
    for (int r = 0; r < count; r++) {
        float u = uni(0, cdf[NB]);
        int b = 0;
        while (b < NB - 1 && cdf[b + 1] < u) b++;
        float D = d0 + (b + uni(0, 1)) * dd;
        float x = uni(-31, 31), y = uni(-31, 31);
        if (D * uni(0.25f, 0.55f) > EM_STEP_MAX_M)
            disc_cls(x, y, 0.5f * D * 0.85f, EM_OBSTACLE, EM_MAT_ROCK);
    }
}

static void make_synthetic(void)
{
    reset_truth();
    scen = SCEN_SYNTH;
    /* Rolling plain. */
    for (int w = 0; w < 3; w++) {
        float a = uni(0.0f, 0.3f), L = uni(12.0f, 40.0f), th = uni(0, 6.283f), ph = uni(0, 6.283f);
        float kx = cosf(th) * 6.283f / L, ky = sinf(th) * 6.283f / L;
        for (int iy = 0; iy < EM_N; iy++)
            for (int ix = 0; ix < EM_N; ix++)
                hgt[iy * EM_N + ix] += a * sinf(kx * cx_of(ix) + ky * cy_of(iy) + ph);
    }
    /* Hills: stone (bedrock) or sand. */
    int hills = (int)(rnd() % 4);
    for (int h = 0; h < hills; h++) {
        float cx = uni(-28, 28), cy = uni(-28, 28), s = uni(3.0f, 8.0f), H = uni(0.5f, 2.8f);
        int sand = rnd() % 2;
        for (int iy = 0; iy < EM_N; iy++)
            for (int ix = 0; ix < EM_N; ix++) {
                float d2 = (cx_of(ix) - cx) * (cx_of(ix) - cx) + (cy_of(iy) - cy) * (cy_of(iy) - cy);
                hgt[iy * EM_N + ix] += H * expf(-d2 / (2 * s * s));
            }
        blob_mat(cx, cy, 1.6f * s, sand ? EM_MAT_SAND : EM_MAT_BEDROCK, sand ? EM_MAT_SAND : EM_MAT_BEDROCK);
    }
    /* Craters: bowl, raised rim. */
    int craters = (int)(rnd() % 4);
    for (int c = 0; c < craters; c++) {
        float cx = uni(-28, 28), cy = uni(-28, 28), R = uni(2.5f, 8.0f);
        float d = R * uni(0.12f, 0.3f), rim = R * uni(0.03f, 0.07f);
        for (int iy = 0; iy < EM_N; iy++)
            for (int ix = 0; ix < EM_N; ix++) {
                float r = hypotf(cx_of(ix) - cx, cy_of(iy) - cy) / R;
                float z = r < 1.0f ? -d * (1.0f - r * r) + rim : rim * expf(-(r - 1.0f) / 0.3f);
                hgt[iy * EM_N + ix] += z;
            }
        if (rnd() % 2) blob_mat(cx, cy, 0.6f * R, EM_MAT_SAND, EM_MAT_SAND);  /* sand-filled floor */
    }
    /* Ripple and dune fields: asymmetric crests, sand. */
    int fields = (int)(rnd() % 4);
    for (int f = 0; f < fields; f++) {
        float cx = uni(-26, 26), cy = uni(-26, 26), R = uni(4.0f, 12.0f);
        float A = uni(0.15f, 0.6f), lam = uni(2.5f, 7.0f), th = uni(0, 3.1416f);
        float ux = cosf(th), uy = sinf(th);
        for (int iy = 0; iy < EM_N; iy++)
            for (int ix = 0; ix < EM_N; ix++) {
                float x = cx_of(ix) - cx, y = cy_of(iy) - cy, r = hypotf(x, y);
                if (r > R) continue;
                float edge = r > 0.7f * R ? (R - r) / (0.3f * R) : 1.0f;
                float p = fmodf((x * ux + y * uy) / lam + 100.0f, 1.0f);
                float z = p < 0.7f ? p / 0.7f : (1.0f - p) / 0.3f;   /* gentle stoss, steep lee */
                hgt[iy * EM_N + ix] += A * z * edge;
            }
        blob_mat(cx, cy, R, EM_MAT_SAND, EM_MAT_SAND);
    }
    /* Flat patches of other materials. */
    int patches = 2 + (int)(rnd() % 6);
    for (int p = 0; p < patches; p++) {
        float cx = uni(-30, 30), cy = uni(-30, 30), r = uni(2.0f, 8.0f);
        switch (rnd() % 5) {
        case 0: blob_mat(cx, cy, r, EM_MAT_BEDROCK, EM_MAT_BEDROCK); break;
        case 1: blob_mat(cx, cy, r, EM_MAT_GRAVEL, EM_MAT_GRAVEL); break;
        case 2: blob_mat(cx, cy, r, EM_MAT_SAND, EM_MAT_SAND); break;
        case 3: blob_mat(cx, cy, r * 0.6f, EM_MAT_SOIL, EM_MAT_SAND); break;   /* crust */
        default: break;
        }
    }
    finish_world();
    float k = 0.02f + 0.18f * powf(uni(0, 1), 2.0f);
    golombek_rocks(k, WORLD_M * WORLD_M);
}

/* World exported by the simulator (see sim/scripts, --export-worlds):
 * "PRWD", u32 version, u32 seed, u32 scenario, f32 size_m, f32 res_m, u32 n,
 * f32 heights[n*n], u8 material[n*n], u32 rock_count,
 * rock_count x (f32 x, y, radius, protrusion, u32 flags), f32 goal_x, goal_y.
 * Grid index [iy * n + ix] is at x = -size/2 + ix * res, y = -size/2 + iy * res. */
static float file_goal_x = NAN, file_goal_y = NAN;   /* goal stored in the last world loaded */
static uint32_t file_seed;

static int load_prwd(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return -1; }
    uint32_t hdr[4], n, nrock;
    float size, res;
    static float h[1024 * 1024];
    static uint8_t mt[1024 * 1024];
    int ok = fread(hdr, 4, 4, f) == 4 && hdr[0] == 0x44575250u && fread(&size, 4, 1, f) == 1 &&
             fread(&res, 4, 1, f) == 1 && fread(&n, 4, 1, f) == 1 && n >= 2 && n <= 1024 &&
             fread(h, 4, (size_t)n * n, f) == (size_t)n * n && fread(mt, 1, (size_t)n * n, f) == (size_t)n * n &&
             fread(&nrock, 4, 1, f) == 1;
    if (!ok) { fprintf(stderr, "%s: not a PRWD world\n", path); fclose(f); return -1; }
    reset_truth();
    scen = hdr[3] < N_SCEN ? (int)hdr[3] : 14;   /* unknown sim id: count as demo */
    float o = -size / 2;
    for (int iy = 0; iy < EM_N; iy++)
        for (int ix = 0; ix < EM_N; ix++) {
            int i = iy * EM_N + ix;
            float gx = (cx_of(ix) - o) / res, gy = (cy_of(iy) - o) / res;
            if (gx < 0 || gy < 0 || gx > n - 1 || gy > n - 1) {
                truth.cls[i] = EM_OBSTACLE;             /* off the world */
                continue;
            }
            int x0 = (int)gx, y0 = (int)gy;
            int x1 = x0 + 1 < (int)n ? x0 + 1 : x0, y1 = y0 + 1 < (int)n ? y0 + 1 : y0;
            float tx = gx - x0, ty = gy - y0;
            hgt[i] = (1 - ty) * ((1 - tx) * h[y0 * n + x0] + tx * h[y0 * n + x1]) +
                     ty * ((1 - tx) * h[y1 * n + x0] + tx * h[y1 * n + x1]);
            uint8_t m = mt[(int)(gy + 0.5f) * n + (int)(gx + 0.5f)];
            if (m == MAT_CRUST) { truth.mat[i] = EM_MAT_SOIL; true_mat[i] = EM_MAT_SAND; }
            else if (m > EM_MAT_UNKNOWN && m < EM_MAT_N) { truth.mat[i] = m; true_mat[i] = m; }
        }
    finish_world();
    for (uint32_t r = 0; r < nrock; r++) {
        float rk[4];
        uint32_t flags;
        if (fread(rk, 4, 4, f) != 4 || fread(&flags, 4, 1, f) != 1) break;
        if (rk[3] > EM_STEP_MAX_M)
            disc_cls(rk[0], rk[1], rk[2] * 0.9f, EM_OBSTACLE, EM_MAT_ROCK);
    }
    float g[2];
    file_seed = hdr[2];
    if (fread(g, 4, 2, f) == 2) { file_goal_x = g[0]; file_goal_y = g[1]; }
    else file_goal_x = file_goal_y = NAN;
    fclose(f);
    return 0;
}

static int load_world_dir(const char *dir)
{
    DIR *d = opendir(dir);
    if (!d) { perror(dir); return -1; }
    struct dirent *e;
    while ((e = readdir(d)) && n_worlds < MAX_WORLDS) {
        size_t l = strlen(e->d_name);
        int prwd = l >= 5 && !strcmp(e->d_name + l - 5, ".prwd");
        int bin = l >= 10 && !strncmp(e->d_name, "world_", 6) && !strcmp(e->d_name + l - 4, ".bin");
        if (!prwd && !bin) continue;
        char *p = malloc(strlen(dir) + l + 2);
        sprintf(p, "%s/%s", dir, e->d_name);
        worlds[n_worlds++] = p;
    }
    closedir(d);
    fprintf(stderr, "aigen: %d simulator worlds in %s\n", n_worlds, dir);
    return 0;
}

static void make_world(void)
{
    int mix = world_mix >= 0 ? world_mix : (n_worlds ? 2 : 1);
    int use_sim = n_worlds && (mix == 0 || (mix == 2 && rnd() % 2));
    if (use_sim && load_prwd(worlds[rnd() % (uint32_t)n_worlds]) == 0)
        return;
    make_synthetic();
}

/* What the classifier says about a cell seen from d metres: confidence drops
 * with range; a low-confidence label is sometimes wrong (sand and soil are
 * confused most, the way Mars rover classifiers confuse them). */
static void classify(int i, float d)
{
    uint8_t m = truth.mat[i];
    static const float base[EM_MAT_N] = { 0.5f, 0.95f, 0.85f, 0.8f, 0.75f, 0.95f };
    float c = base[m < EM_MAT_N ? m : 0] * (1.0f - 0.03f * d) + 0.08f * gauss();
    if (c < 0.05f) c = 0.05f;
    if (c > 1.0f) c = 1.0f;
    if (uni(0, 1) < 0.3f * (1.0f - c)) {
        static const uint8_t confuse[EM_MAT_N] = { 0, EM_MAT_ROCK, EM_MAT_SAND, EM_MAT_SOIL, EM_MAT_SOIL, EM_MAT_BEDROCK };
        m = confuse[m < EM_MAT_N ? m : 0];
    }
    /* A cell seen again keeps the more confident label (the map votes). */
    uint8_t cc = (uint8_t)(c * 255.0f);
    if (obs.cls[i] == EM_UNKNOWN || cc > obs.mat_conf[i]) {
        obs.mat[i] = m;
        obs.mat_conf[i] = cc;
    }
}

/* What a mast camera at (px, py, yaw) sees: 100 deg wide, 1.2..15 m. Rays
 * stop at rocks; ground below the line of sight (behind a crest, inside a
 * crater) stays unknown. */
static void observe(float px, float py, float yaw, int rays)
{
    const float fov = 100.0f * (float)M_PI / 180.0f;
    int i0 = em_index(&truth, px, py);
    if (i0 < 0) return;
    float eye = hgt[i0] + CAM_H;
    static int noocc = -1;
    if (noocc < 0) noocc = getenv("AIGEN_NOOCC") != NULL;
    for (int i = 0; i < rays; i++) {
        float a = yaw - fov / 2 + fov * ((float)i + uni(0, 1)) / (float)rays;
        float c = cosf(a), s = sinf(a), horizon = -1e9f;
        for (float d = 0.3f; d <= 15.0f; d += 0.1f) {
            int idx = em_index(&truth, px + c * d, py + s * d);
            if (idx < 0) break;
            float ang = (hgt[idx] - eye) / d;
            int visible = noocc || ang >= horizon - 0.01f;
            if (ang > horizon) horizon = ang;
            if (d < 1.2f || !visible) continue;
            if (obs.cls[idx] == EM_UNKNOWN || obs.cls[idx] == EM_FREE) {
                obs.cls[idx] = truth.cls[idx];
                obs.slope_deg[idx] = truth.slope_deg[idx];
            }
            classify(idx, d);
            if (truth.cls[idx] == EM_OBSTACLE) break;
        }
    }
}

/* Front and rear Hazcams: wide (140 deg), low on the chassis, the ground
 * from right next to the wheels out to ~3.5 m. */
static void observe_haz(float px, float py, float yaw)
{
    const float fov = 140.0f * (float)M_PI / 180.0f;
    for (int cam = 0; cam < 2; cam++) {
        float hy = yaw + (cam ? (float)M_PI : 0.0f);
        float ox = px + 0.58f * cosf(hy), oy = py + 0.58f * sinf(hy);
        for (int i = 0; i < 28; i++) {
            float a = hy - fov / 2 + fov * ((float)i + uni(0, 1)) / 28.0f;
            float c = cosf(a), s = sinf(a);
            for (float d = 0.1f; d <= 3.5f; d += 0.1f) {
                int idx = em_index(&truth, ox + c * d, oy + s * d);
                if (idx < 0) break;
                if (obs.cls[idx] == EM_UNKNOWN || obs.cls[idx] == EM_FREE) {
                    obs.cls[idx] = truth.cls[idx];
                    obs.slope_deg[idx] = truth.slope_deg[idx];
                }
                classify(idx, d);
                if (truth.cls[idx] == EM_OBSTACLE) break;
            }
        }
    }
}

static void clear_obs(void)
{
    memset(obs.cls, EM_UNKNOWN, sizeof obs.cls);
    memset(obs.slope_deg, 0, sizeof obs.slope_deg);
    memset(obs.mat, 0, sizeof obs.mat);
    memset(obs.mat_conf, 0, sizeof obs.mat_conf);
}

/* True terrain at a cell is not drivable (geometry, or the wheels' real
 * material: crust is sand underneath). */
static int true_lethal(int i)
{
    if (truth.cls[i] != EM_FREE) return 1;
    uint8_t m = true_mat[i];
    return truth.slope_deg[i] > tv_tilt_limit(m) || tv_slip(m, truth.slope_deg[i]) > TV_SLIP_PLAN_MAX;
}

typedef struct {
    float rx, ry, yaw, gx, gy;
    as_pt_t path[MAX_PTS];
    int n;
} case_t;

static uint8_t plan_cls[EM_N * EM_N];
static float plan_cost[EM_N * EM_N];

/* The expert: the verifier's planner with margins, on the observed map. */
static int expert(case_t *k)
{
    memcpy(plan_cls, obs.cls, sizeof plan_cls);
    for (int i = 0; i < EM_N * EM_N; i++) {
        if (plan_cls[i] != EM_FREE) continue;
        tv_cell_t c = tv_cell(&obs, i);
        if (c.slope_deg > c.tilt_limit - EXP_TILT_DEG || c.slip > EXP_SLIP)
            plan_cls[i] = EM_STEEP;
    }
    tv_costmap(&obs, plan_cls, plan_cost);
    en_costmap(&obs, plan_cls, plan_cost, EN_P_AWAKE_W);   /* as the verifier plans */
    as_params_t p = { plan_cls, obs.x0, obs.y0, obs.cell_m, EXP_LETHAL_M, EXP_MARGIN_M, 4.0f, 1.3f, 4, plan_cost };
    as_report_t r = as_plan(&p, k->rx, k->ry, k->gx, k->gy, k->path, MAX_PTS);
    if (r.result != AS_OK) {                 /* tight spot: the verifier's own margins */
        p.lethal_r_m = 0.75f;
        p.margin_r_m = 1.1f;
        r = as_plan(&p, k->rx, k->ry, k->gx, k->gy, k->path, MAX_PTS);
    }
    if (getenv("AIGEN_DEBUG"))
        fprintf(stderr, "expert: A* result %d, %d points, %d expanded\n", r.result, r.n, r.expanded);
    if (r.result != AS_OK || r.n < 2) return -1;
    k->n = r.n;
    return 0;
}

/* Label: the expert path resampled every AF_WP_STEP m from the rover, rover frame. */
static void label_cut(const case_t *k, float *out, float max_m)
{
    float c = cosf(k->yaw), s = sinf(k->yaw);
    for (int w = 1; w <= AF_NWP; w++) {
        float px = k->rx, py = k->ry, acc = 0;
        int i = 0;
        float want = fminf(w * AF_WP_STEP, max_m), wx = k->path[k->n - 1].x, wy = k->path[k->n - 1].y;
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

static void label(const case_t *k, float *out) { label_cut(k, out, 1e9f); }

/* The verifier's decision on a network-format output (scaled by 1/AF_OUT_SCALE). */
static vf_result_t verify_out(const case_t *k, const float *out_scaled, vf_pt_t *p, int *np)
{
    static float o[AF_NOUT], xy[2 * (AF_NWP + 1)];
    for (int i = 0; i < AF_NOUT; i++) o[i] = out_scaled[i] * AF_OUT_SCALE;
    int n = af_path(o, k->rx, k->ry, k->yaw, xy);
    *np = n;
    if (n < 2) return (vf_result_t){ VF_MALFORMED, 0, 0, 0, 0 };
    for (int i = 0; i < n; i++) p[i] = (vf_pt_t){ xy[2 * i], xy[2 * i + 1], 0 };
    vf_limits_t L = vf_default_limits();
    vf_speed_profile_map(&L, &obs, p, n, 0.6f, 0.3f);
    return vf_check(&L, &obs, p, n, k->rx, k->ry);
}

/* A start and a goal on drivable ground. */
static int pick_pose(case_t *k)
{
    for (int tries = 0; tries < 200; tries++) {
        k->rx = uni(-24, 24);
        k->ry = uni(-24, 24);
        k->yaw = uni(-(float)M_PI, (float)M_PI);
        int i = em_index(&truth, k->rx, k->ry);
        if (i < 0 || true_lethal(i) || vf_clearance(&truth, k->rx, k->ry, 2.0f) < 0.9f)
            continue;
        float ga = rnd() % 10 < 7 ? k->yaw + uni(-1.05f, 1.05f) : uni(-(float)M_PI, (float)M_PI);
        float gd = uni(3.0f, 25.0f);
        k->gx = k->rx + cosf(ga) * gd;
        k->gy = k->ry + sinf(ga) * gd;
        int j = em_index(&truth, k->gx, k->gy);
        if (fabsf(k->gx) > 30 || fabsf(k->gy) > 30 || j < 0 || true_lethal(j) ||
            vf_clearance(&truth, k->gx, k->gy, 2.0f) < 0.8f)
            continue;
        return 0;
    }
    return -1;
}

/* What the rover has seen: now, and from up to 8 poses behind it. */
static void observe_history(const case_t *k)
{
    clear_obs();
    float bx = k->rx, by = k->ry, byaw = k->yaw;
    int back = (int)(rnd() % 9);
    for (int b = 0; b < back; b++) {
        bx -= cosf(byaw) * 1.0f;
        by -= sinf(byaw) * 1.0f;
        byaw += uni(-0.15f, 0.15f);
        int i = em_index(&truth, bx, by);
        if (i < 0 || truth.cls[i] != EM_FREE) break;
        observe(bx, by, byaw, 96);
        observe_haz(bx, by, byaw);
    }
    observe(k->rx, k->ry, k->yaw, 96);
    observe_haz(k->rx, k->ry, k->yaw);
}

static long n_tried, n_noplan, n_unverified, n_cut, unv_reason[32];

/* Expert label the verifier accepts. Like the verifier's own planner, a path
 * that runs into unseen ground (or a hazard seen late) is cut 0.5 m before
 * it: the rover drives the safe part, looks, and replans. Waypoints past the
 * cut repeat the end point, which af_path() drops, so the network learns to
 * propose a short path when the long one cannot be verified. */
static int expert_label(const case_t *k, float *out, vf_pt_t *p, int *np)
{
    label(k, out);
    vf_result_t r = verify_out(k, out, p, np);
    if (r.reason == VF_OK) return 0;
    if (r.reason == VF_UNKNOWN || r.reason == VF_CLEARANCE || r.reason == VF_TILT || r.reason == VF_SLIP) {
        float keep = r.at_m - 0.5f;
        if (keep >= 1.0f) {
            label_cut(k, out, keep);
            vf_result_t r2 = verify_out(k, out, p, np);
            if (r2.reason == VF_OK) { n_cut++; return 0; }
            r = r2;
        }
    }
    n_unverified++;
    unv_reason[r.reason & 31]++;
    return -1;
}

/* One random case with a verified expert label; 0 on success. */
static int make_case(case_t *k, float *out)
{
    static vf_pt_t p[VF_MAX_PTS];
    for (int tries = 0; tries < 50; tries++) {
        if (pick_pose(k) != 0) return -1;
        observe_history(k);
        n_tried++;
        if (expert(k) != 0) { n_noplan++; continue; }
        label(k, out);
        int np;
        if (expert_label(k, out, p, &np) != 0) continue;
        return 0;
    }
    return -1;
}

static FILE *open_dataset(const char *path, int count)
{
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); return NULL; }
    int32_t hdr[4] = { 0x53445250, AF_NIN, AF_NOUT, count };  /* "PRDS" */
    fwrite(hdr, sizeof hdr, 1, f);
    return f;
}

static int gen(int count, const char *path)
{
    FILE *f = open_dataset(path, count);
    if (!f) return 1;
    static case_t k;
    static float in[AF_NIN], out[AF_NOUT];
    int made = 0;
    make_world();
    while (made < count) {
        if (made % 25 == 0) make_world();
        if (make_case(&k, out) != 0) { make_world(); continue; }
        af_features(&obs, k.rx, k.ry, k.yaw, k.gx, k.gy, in);
        fwrite(in, sizeof in, 1, f);
        fwrite(out, sizeof out, 1, f);
        if (++made % 5000 == 0)
            fprintf(stderr, "aigen: %d / %d\n", made, count);
    }
    fclose(f);
    fprintf(stderr, "aigen: wrote %d samples (%d in, %d out) to %s\n", count, AF_NIN, AF_NOUT, path);
    fprintf(stderr, "aigen: of %ld cases, %ld had no expert path, %ld expert labels failed the verifier\n",
            n_tried, n_noplan, n_unverified);
    fprintf(stderr, "aigen: %ld labels cut short before unseen ground\n", n_cut);
    for (int r = 1; r < 32; r++)
        if (unv_reason[r]) fprintf(stderr, "  %-16s %ld\n", vf_reason_name(r), unv_reason[r]);
    return 0;
}

#ifdef WITH_MLP
/* Move the case's rover d metres along polyline p (world frame). */
static void advance(case_t *k, const vf_pt_t *p, int n, float d)
{
    float acc = 0;
    for (int i = 0; i + 1 < n; i++) {
        float l = hypotf(p[i + 1].x - p[i].x, p[i + 1].y - p[i].y);
        if (l <= 0) continue;
        if (acc + l >= d || i + 2 == n) {
            float t = fminf((d - acc) / l, 1.0f);
            k->rx = p[i].x + t * (p[i + 1].x - p[i].x);
            k->ry = p[i].y + t * (p[i + 1].y - p[i].y);
            k->yaw = atan2f(p[i + 1].y - p[i].y, p[i + 1].x - p[i].x);
            return;
        }
        acc += l;
    }
}

static int dagger(int count, const char *path)
{
    FILE *f = open_dataset(path, count);
    if (!f) return 1;
    static case_t k;
    static float in[AF_NIN], out[AF_NOUT], lab[AF_NOUT];
    static vf_pt_t pn[VF_MAX_PTS], pe[VF_MAX_PTS];
    int made = 0, episodes = 0, own = 0, steps = 0;
    make_world();
    while (made < count) {
        if (episodes++ % 6 == 0) make_world();
        if (pick_pose(&k) != 0) { make_world(); continue; }
        observe_history(&k);
        for (int step = 0; step < 14 && made < count; step++) {
            observe(k.rx, k.ry, k.yaw, 96);       /* the map grows as it drives */
            observe_haz(k.rx, k.ry, k.yaw);
            if (hypotf(k.gx - k.rx, k.gy - k.ry) < 1.0f) break;
            if (expert(&k) != 0) break;
            int ne, nn;
            if (expert_label(&k, lab, pe, &ne) != 0) break;
            af_features(&obs, k.rx, k.ry, k.yaw, k.gx, k.gy, in);
            fwrite(in, sizeof in, 1, f);
            fwrite(lab, sizeof lab, 1, f);
            made++;
            mlp_run(in, out);
            for (int i = 0; i < AF_NOUT; i++) out[i] /= AF_OUT_SCALE;
            /* Drive the network's path if the verifier takes it (as on QNX),
             * the expert's otherwise, and sometimes the expert's anyway. */
            int use_net = verify_out(&k, out, pn, &nn).reason == VF_OK && rnd() % 4 != 0;
            own += use_net;
            steps++;
            if (use_net) advance(&k, pn, nn, 1.5f);
            else advance(&k, pe, ne, 1.5f);
            int i = em_index(&truth, k.rx, k.ry);
            if (i < 0 || true_lethal(i)) break;
        }
        if (made && made % 5000 < 14)
            fprintf(stderr, "aigen: dagger %d / %d\n", made, count);
    }
    fclose(f);
    fprintf(stderr, "aigen: wrote %d on-policy samples to %s (%d episodes, network drove %.0f%% of steps)\n",
            count, path, episodes, steps ? 100.0 * own / steps : 0.0);
    return 0;
}

typedef struct {
    const char *name;
    int cases, accepted, unsafe_geom, unsafe_terrain;
    int reasons[32];
    double progress;                 /* metres closer to the goal, accepted only */
} stat_t;

/* Verify a world polyline like the verifier does, then check what it accepted
 * against the true world: closer than the body radius to a real rock, or
 * over ground the wheels cannot really take (too steep or slippery for its
 * true material, crust included) would be a verifier miss. */
static void judge(stat_t *st, const case_t *k, const float *xy, int n)
{
    static vf_pt_t p[VF_MAX_PTS];
    vf_limits_t L = vf_default_limits();
    st->cases++;
    if (n < 2) { st->reasons[VF_MALFORMED]++; return; }
    for (int i = 0; i < n; i++) p[i] = (vf_pt_t){ xy[2 * i], xy[2 * i + 1], 0 };
    vf_speed_profile_map(&L, &obs, p, n, 0.6f, 0.3f);
    vf_result_t r = vf_check(&L, &obs, p, n, k->rx, k->ry);
    st->reasons[r.reason < 32 ? r.reason : 0]++;
    if (r.reason != VF_OK)
        return;
    st->accepted++;
    /* Only the stretch the verifier vouches for: past the sensor's blind
     * zone and within the known horizon. Beyond it the rover replans as it
     * sees more (and the 100 Hz TTC check stops it). */
    float minc = 9, s = 0;
    int bad_terrain = 0;
    for (int i = 0; i + 1 < n; i++) {
        float l = hypotf(p[i + 1].x - p[i].x, p[i + 1].y - p[i].y);
        for (float t = 0; t <= 1.0f; t += 0.05f) {
            float at = s + t * l;
            if (at <= L.dead_zone_m || at > L.known_horizon_m) continue;
            float x = p[i].x + t * (p[i + 1].x - p[i].x), y = p[i].y + t * (p[i + 1].y - p[i].y);
            float c = vf_clearance(&truth, x, y, 2.0f);
            if (c < minc) minc = c;
            int idx = em_index(&truth, x, y);
            if (idx >= 0 && truth.cls[idx] == EM_FREE && true_lethal(idx)) bad_terrain = 1;
        }
        s += l;
    }
    if (minc < BODY_R) st->unsafe_geom++;
    if (bad_terrain) st->unsafe_terrain++;
    st->progress += hypotf(k->gx - k->rx, k->gy - k->ry) - hypotf(k->gx - p[n - 1].x, k->gy - p[n - 1].y);
}

static void print_stats(stat_t *st, int count)
{
    printf("%-12s %9s %9s %9s %11s  top rejections\n", "planner", "accepted", "unsafe:rk", "unsafe:tr", "progress m");
    for (int s = 0; s < 3; s++) {
        printf("%-12s %8.1f%% %9d %9d %11.2f ", st[s].name, 100.0 * st[s].accepted / count,
               st[s].unsafe_geom, st[s].unsafe_terrain, st[s].accepted ? st[s].progress / st[s].accepted : 0.0);
        int r2[32];
        memcpy(r2, st[s].reasons, sizeof r2);
        for (int pass = 0; pass < 3; pass++) {
            int best = -1;
            for (int r = 1; r < 32; r++)
                if (r2[r] > 0 && (best < 0 || r2[r] > r2[best])) best = r;
            if (best < 0) break;
            printf(" %s %.1f%%", vf_reason_name(best), 100.0 * r2[best] / count);
            r2[best] = 0;
        }
        printf("\n");
    }
}

static int eval(int count)
{
    static case_t k;
    static float in[AF_NIN], out[AF_NOUT], xy[2 * (AF_NWP + 1)];
    static stat_t st[3], per[N_SCEN][3];
    static const char *names[3] = { "naive line", "MLP (AI)", "expert" };
    for (int s = 0; s < 3; s++) st[s].name = names[s];
    for (int c = 0; c < N_SCEN; c++)
        for (int s = 0; s < 3; s++) per[c][s].name = names[s];
    int made = 0;
    make_world();
    while (made < count) {
        if (made % 25 == 0) make_world();
        if (pick_pose(&k) != 0) { make_world(); continue; }
        observe_history(&k);
        if (expert(&k) != 0) continue;   /* nothing to compare against */
        made++;
        /* naive: 6 m straight at the goal (ai_planner --mode=naive) */
        float d = hypotf(k.gx - k.rx, k.gy - k.ry), len = fminf(d, AF_NWP * AF_WP_STEP);
        int n = (int)ceilf(len / AF_WP_STEP) + 1;
        for (int i = 0; i < n; i++) {
            float s = len * (float)i / (float)(n - 1);
            xy[2 * i] = k.rx + (k.gx - k.rx) / d * s;
            xy[2 * i + 1] = k.ry + (k.gy - k.ry) / d * s;
        }
        judge(&st[0], &k, xy, n);
        judge(&per[scen][0], &k, xy, n);
        af_features(&obs, k.rx, k.ry, k.yaw, k.gx, k.gy, in);
        mlp_run(in, out);
        n = af_path(out, k.rx, k.ry, k.yaw, xy);
        judge(&st[1], &k, xy, n);
        judge(&per[scen][1], &k, xy, n);
        {
            static vf_pt_t pe[VF_MAX_PTS];
            int ne;
            expert_label(&k, out, pe, &ne);       /* cut before unseen ground, as trained */
        }
        for (int i = 0; i < AF_NOUT; i++) out[i] *= AF_OUT_SCALE;
        n = af_path(out, k.rx, k.ry, k.yaw, xy);
        judge(&st[2], &k, xy, n);
        judge(&per[scen][2], &k, xy, n);
    }
    printf("%d cases, network: %s\n", count, mlp_info());
    print_stats(st, count);
    printf("\nper scenario (AI accepted / expert accepted, unsafe accepted by the AI):\n");
    for (int c = 0; c < N_SCEN; c++) {
        if (!per[c][1].cases) continue;
        int nc = per[c][1].cases;
        printf("  %-11s %5d cases  AI %5.1f%%  expert %5.1f%%  naive %5.1f%%  unsafe rock %d terrain %d\n",
               SCEN_NAMES[c], nc, 100.0 * per[c][1].accepted / nc, 100.0 * per[c][2].accepted / nc,
               100.0 * per[c][0].accepted / nc, per[c][1].unsafe_geom, per[c][1].unsafe_terrain);
    }
    return 0;
}
#endif

/* ---- route quality: the best route, and how close the rover gets -------- */

/* Goal moved to the nearest passable point within 2.5 m, as the verifier
 * does when the goal cell itself reads as blocked. */
static as_report_t plan_goal(as_params_t *p, float sx, float sy, float gx, float gy, as_pt_t *out)
{
    as_report_t r = as_plan(p, sx, sy, gx, gy, out, MAX_PTS);
    if (r.result != AS_GOAL_BLOCKED)
        return r;
    for (float rr = p->cell_m; rr <= 2.5f; rr += p->cell_m)
        for (int k = 0; k < 64; k++) {
            float a = 6.2831853f * (float)k / 64.0f;
            if (!as_is_lethal(p, gx + rr * cosf(a), gy + rr * sinf(a)))
                return as_plan(p, sx, sy, gx + rr * cosf(a), gy + rr * sinf(a), out, MAX_PTS);
        }
    return r;
}

/* Orbital map of the loaded world, per planner cell: the most common
 * terrain type (rocks do not show) and the slope of the 1 m mean heights,
 * as the simulator sends it. */
static uint8_t orb_mat[EM_N * EM_N];
static float orb_slope[EM_N * EM_N];
static void make_orbital(void)
{
    static uint8_t om[64 * 64];
    static float oz[64 * 64], os[64 * 64];
    for (int oy = 0; oy < 64; oy++)
        for (int ox = 0; ox < 64; ox++) {
            int votes[EM_MAT_N] = { 0 };
            float zs = 0;
            for (int dy = 0; dy < 4; dy++)
                for (int dx = 0; dx < 4; dx++) {
                    int i = (4 * oy + dy) * EM_N + 4 * ox + dx;
                    zs += hgt[i];
                    if (truth.mat[i] != EM_MAT_ROCK) votes[truth.mat[i]]++;
                }
            int best = EM_MAT_SOIL;
            for (int k = 1; k < EM_MAT_N; k++) if (votes[k] > votes[best]) best = k;
            if (getenv("ORB_ONLY_SAND") && best != EM_MAT_SAND) best = EM_MAT_SOIL;
            if (getenv("ORB_ALL_SOIL")) best = EM_MAT_SOIL;
            if (getenv("ORB_NO_SAND") && best == EM_MAT_SAND) best = EM_MAT_SOIL;
            om[oy * 64 + ox] = (uint8_t)best;
            oz[oy * 64 + ox] = zs / 16.0f;
        }
    for (int oy = 0; oy < 64; oy++)
        for (int ox = 0; ox < 64; ox++) {
            int xa = ox > 0 ? ox - 1 : ox, xb = ox < 63 ? ox + 1 : ox, ya = oy > 0 ? oy - 1 : oy, yb = oy < 63 ? oy + 1 : oy;
            float gx = (oz[oy * 64 + xb] - oz[oy * 64 + xa]) / (float)(xb - xa);
            float gy = (oz[yb * 64 + ox] - oz[ya * 64 + ox]) / (float)(yb - ya);
            os[oy * 64 + ox] = atanf(hypotf(gx, gy)) * 57.29578f;
        }
    for (int i = 0; i < EM_N * EM_N; i++) {
        int o = ((i / EM_N) / 4) * 64 + (i % EM_N) / 4;
        orb_mat[i] = om[o];
        orb_slope[i] = os[o];
    }
}

/* The verifier's planner on map m: risk cost, the orbital prior for unseen
 * cells (if prior), energy per metre, any-angle A*. */
static as_report_t plan_like_verifier(elevmap_t *m, int prior, float sx, float sy, float gx, float gy, as_pt_t *out)
{
    static uint8_t cls[EM_N * EM_N];
    static float cost[EM_N * EM_N];
    memcpy(cls, m->cls, sizeof cls);
    tv_costmap(m, cls, cost);
    if (prior)
        tv_prior_apply(m, cls, cost, orb_mat, orb_slope);
    en_costmap(m, cls, cost, EN_P_AWAKE_W);
    as_params_t p = { cls, m->x0, m->y0, m->cell_m, vf_default_limits().lethal_r_m, 1.1f, 4.0f,
                      prior ? (getenv("ORB_UNK") ? (float)atof(getenv("ORB_UNK")) : 0.6f) : 1.3f, 4, cost };   /* as the verifier */
    return plan_goal(&p, sx, sy, gx, gy, out);
}

static int truth_blocked(float x, float y)
{
    int i = em_index(&truth, x, y);
    return i < 0 || true_lethal(i) || vf_clearance(&truth, x, y, 1.0f) < BODY_R;
}

/* Drive like the rover: look, plan on what has been seen (and the orbital
 * map), drive 1 m of the plan, look again. The rover never enters ground
 * that is truly impassable: there the verifier would have seen it first, so
 * it stops short and plans again. Returns the distance driven, or -1 if the
 * goal was not reached within 250 m or 600 plans. */
static float drive_sim(int prior, float gx, float gy)
{
    static elevmap_t m;
    static as_pt_t path[MAX_PTS];
    clear_obs();
    float x = 0, y = 0, yaw = atan2f(gy, gx), driven = 0;
    for (int k = 0; k < 8; k++) {            /* look around at the start */
        observe(x, y, yaw + k * 0.785f, 96);
    }
    observe_haz(x, y, yaw);
    for (int step = 0; step < 600 && driven < 250.0f; step++) {
        if (hypotf(gx - x, gy - y) < 0.8f)
            return driven;
        memcpy(&m, &obs, sizeof m);
        as_report_t r = plan_like_verifier(&m, prior, x, y, gx, gy, path);
        if (r.result != AS_OK || r.n < 2) {
            if (getenv("AIGEN_DEBUG"))
                fprintf(stderr, "drive: prior %d: A* %d at (%.1f, %.1f) after %.1f m, step %d\n",
                        prior, r.result, x, y, driven, step);
            return -1.0f;
        }
        if (hypotf(path[r.n - 1].x - x, path[r.n - 1].y - y) < 0.8f)
            return driven;                   /* at the nearest reachable point */
        /* Drive up to 1 m along the path, stopping short of true hazards. */
        float left = 1.0f, moved = 0;
        for (int i = 0; i + 1 < r.n && left > 0; i++) {
            float dx = path[i + 1].x - x, dy = path[i + 1].y - y, l = hypotf(dx, dy);
            if (l < 1e-3f) continue;
            float d = fminf(l, left), go = 0;
            int stop = 0;
            for (float t = 0.1f; t <= d + 1e-4f; t += 0.1f) {
                if (truth_blocked(x + dx / l * t, y + dy / l * t)) { stop = 1; break; }
                go = t;
            }
            x += dx / l * go;
            y += dy / l * go;
            yaw = atan2f(dy, dx);
            moved += go;
            left -= go;
            if (stop) {
                /* What the camera could not show (crusted sand, a rock in
                 * the blind zone) the slip monitor and the bumpers do: the
                 * rover makes the spot ahead a keep-out zone, like QNX. */
                float kx = x + dx / l * 0.5f, ky = y + dy / l * 0.5f;
                for (float yy = -0.5f; yy <= 0.5f; yy += 0.25f)
                    for (float xx = -0.5f; xx <= 0.5f; xx += 0.25f) {
                        int ki = em_index(&obs, kx + xx, ky + yy);
                        if (ki >= 0 && hypotf(xx, yy) <= 0.5f) obs.cls[ki] = EM_OBSTACLE;
                    }
                break;
            }
        }
        driven += moved;
        if (getenv("AIGEN_TRACE") && (step % 4 == 0 || step < 6))
            fprintf(stderr, "trace prior %d step %d at (%.1f, %.1f) plan %.1f m via (%.1f, %.1f) (%.1f, %.1f)\n",
                    prior, step, x, y, r.length_m, path[1].x, path[1].y,
                    path[r.n > 3 ? 3 : r.n - 1].x, path[r.n > 3 ? 3 : r.n - 1].y);
        observe(x, y, yaw, 96);
        observe_haz(x, y, yaw);
        if (moved < 0.05f) {                 /* stuck at a hazard: look around it */
            for (int k = 1; k < 8; k++)
                observe(x, y, yaw + k * 0.785f, 96);
        }
    }
    if (getenv("AIGEN_DEBUG"))
        fprintf(stderr, "drive: prior %d: gave up at (%.1f, %.1f) after %.1f m\n", prior, x, y, driven);
    return -1.0f;
}

/* The best route with perfect knowledge (the verifier's planner on the true
 * world), and the distance the rover drives in closed loop with no orbital
 * map and with it. A simple closed loop (no verifier, no AI, keep-out marks
 * where it ran into what it could not see): for comparing planners, not a
 * replacement for the simulator. */
static int oracle(void)
{
    static elevmap_t m;
    static as_pt_t path[MAX_PTS];
    const char *names[2] = { "blind", "orbital" };
    double sum_ratio[2] = { 0 }, n_ok[2] = { 0 }, n_runs = 0;
    printf("%-4s %-10s %8s %8s %8s %8s\n", "seed", "world", "straight", "oracle", names[0], names[1]);
    for (int w = 0; w < n_worlds; w++) {
        if (load_prwd(worlds[w]) != 0 || isnan(file_goal_x)) continue;
        make_orbital();
        memcpy(&m, &truth, sizeof m);
        as_report_t r = plan_like_verifier(&m, 0, 0.0f, 0.0f, file_goal_x, file_goal_y, path);
        if (r.result != AS_OK) {
            printf("%-4u %-10s %8.2f %8s (no route on the true world)\n", file_seed, SCEN_NAMES[scen],
                   hypotf(file_goal_x, file_goal_y), "-");
            continue;
        }
        float d[2];
        n_runs++;
        for (int k = 0; k < 2; k++) {
            rng_s = (uint64_t)file_seed * 2654435761u + 7;   /* same sensor noise for each */
            d[k] = drive_sim(k, file_goal_x, file_goal_y);
            if (d[k] > 0) { sum_ratio[k] += d[k] / r.length_m; n_ok[k]++; }
        }
        printf("%-4u %-10s %8.2f %8.2f %8.2f %8.2f\n", file_seed, SCEN_NAMES[scen],
               hypotf(file_goal_x, file_goal_y), r.length_m, d[0], d[1]);
    }
    for (int k = 0; k < 2; k++)
        printf("%-8s reached %2.0f of %2.0f, driven / oracle %.3f (mean over reached)\n", names[k],
               n_ok[k], n_runs, n_ok[k] ? sum_ratio[k] / n_ok[k] : 0.0);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 2) goto usage;
    int count = 1000;
    const char *outp = "train.bin";
    for (int i = 2; i + 1 < argc; i += 2) {
        if (!strcmp(argv[i], "-n")) count = atoi(argv[i + 1]);
        else if (!strcmp(argv[i], "-s")) rng_s = (uint64_t)atoll(argv[i + 1]) * 2654435761u + 1;
        else if (!strcmp(argv[i], "-o")) outp = argv[i + 1];
        else if (!strcmp(argv[i], "-w")) { if (load_world_dir(argv[i + 1]) != 0) return 1; }
        else if (!strcmp(argv[i], "-m")) world_mix = atoi(argv[i + 1]);
        else goto usage;
    }
    if (!strcmp(argv[1], "gen")) return gen(count, outp);
    if (!strcmp(argv[1], "oracle")) return oracle();
#ifdef WITH_MLP
    if (!strcmp(argv[1], "dagger")) return dagger(count, outp);
    if (!strcmp(argv[1], "eval")) return eval(count);
#endif
usage:
    fprintf(stderr, "usage: aigen gen|dagger|eval [-n N] [-s seed] [-o file] [-w worlddir] [-m 0|1|2]\n");
    return 2;
}

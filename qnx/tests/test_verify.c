/* Host unit tests for trajectory verification. Build and run: make -C qnx test */
#include "verify.h"
#include "trav.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures;

#define CHECK(cond, ...) do { \
    if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

static elevmap_t map;
static vf_pt_t p[VF_MAX_PTS];

/* A map of one class, all confidently classified as cohesive soil. */
static void world(uint8_t cls)
{
    em_init(&map, 64.0f);
    memset(map.cls, cls, sizeof map.cls);
    memset(map.mat, EM_MAT_SOIL, sizeof map.mat);
    memset(map.mat_conf, 255, sizeof map.mat_conf);
}

static void set_mat(float x0, float y0, float x1, float y1, uint8_t mat, uint8_t conf, float slope)
{
    for (float y = y0; y <= y1; y += 0.25f)
        for (float x = x0; x <= x1; x += 0.25f) {
            int i = em_index(&map, x, y);
            if (i >= 0) {
                map.mat[i] = mat;
                map.mat_conf[i] = conf;
                map.slope_deg[i] = slope;
            }
        }
}

static void set_box(float x0, float y0, float x1, float y1, uint8_t c, float slope)
{
    for (float y = y0; y <= y1; y += 0.25f)
        for (float x = x0; x <= x1; x += 0.25f) {
            int i = em_index(&map, x, y);
            if (i >= 0) {
                map.cls[i] = c;
                map.slope_deg[i] = slope;
            }
        }
}

/* Straight line from (0,0) to (len,0), points every step metres, speed v. */
static int line(float len, float step, float v)
{
    int n = 0;
    for (float x = 0.0f; x < len - 1e-3f; x += step)
        p[n++] = (vf_pt_t){ x, 0.0f, v };
    p[n++] = (vf_pt_t){ len, 0.0f, v };
    return n;
}

static void expect(int n, int reason, const char *what)
{
    vf_limits_t L = vf_default_limits();
    vf_result_t r = vf_check(&L, &map, p, n, 0.0f, 0.0f);
    CHECK(r.reason == reason, "%s: got %s (value %.2f limit %.2f at %.1f m), want %s",
          what, vf_reason_name(r.reason), r.value, r.limit, r.at_m, vf_reason_name(reason));
}

static void test_clean_and_clearance(void)
{
    world(EM_FREE);
    expect(line(10, 0.5f, 0.5f), VF_OK, "clean straight path");

    set_box(5.0f, 0.5f, 5.5f, 1.0f, EM_OBSTACLE, 0); /* 0.5 m beside the path */
    expect(line(10, 0.5f, 0.5f), VF_CLEARANCE, "rock 0.5 m from the path");

    world(EM_FREE);
    set_box(5.0f, 1.0f, 5.5f, 1.5f, EM_OBSTACLE, 0); /* 1.0 m away: fine */
    expect(line(10, 0.5f, 0.5f), VF_OK, "rock 1.0 m from the path");
}

/* Straight path from (x0, y0) along (dx, dy), 10 m, points every 0.5 m. */
static vf_result_t ray(float x0, float y0, float dx, float dy)
{
    int n = 0;
    for (float s = 0.0f; s <= 10.0f + 1e-3f; s += 0.5f)
        p[n++] = (vf_pt_t){ x0 + s * dx, y0 + s * dy, 0.5f };
    vf_limits_t L = vf_default_limits();
    return vf_check(&L, &map, p, n, x0, y0);
}

/* The rover already sits inside the lethal ring of a rock. It may drive out,
 * but no path may keep it there: replanning every cycle from a slightly
 * closer pose would let it creep onto the rock (soak seed 15). */
static void test_near_start_floor(void)
{
    world(EM_FREE);
    set_box(-1.0f, 0.75f, 0.5f, 1.0f, EM_OBSTACLE, 0);  /* edge at y = 0.75, x <= 0.75 */

    vf_result_t r = ray(0.0f, 0.10f, 1.0f, 0.0f);       /* 0.65 m, alongside */
    CHECK(r.reason == VF_CLEARANCE, "below the floor, alongside: got %s", vf_reason_name(r.reason));
    r = ray(0.0f, 0.10f, 0.0f, -1.0f);                   /* 0.65 m, straight away */
    CHECK(r.reason == VF_OK, "below the floor, away: got %s (%.2f at %.1f m)",
          vf_reason_name(r.reason), r.value, r.at_m);
    r = ray(0.0f, 0.03f, 1.0f, 0.0f);                    /* 0.72 m, alongside */
    CHECK(r.reason == VF_OK, "above the floor, alongside: got %s (%.2f at %.1f m)",
          vf_reason_name(r.reason), r.value, r.at_m);
    r = ray(0.0f, 0.03f, 0.6f, 0.8f);                    /* 0.72 m, towards it */
    CHECK(r.reason == VF_CLEARANCE, "above the floor, towards it: got %s", vf_reason_name(r.reason));
}

static void test_unknown(void)
{
    world(EM_FREE);
    set_box(3.0f, -0.5f, 3.5f, 0.5f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_UNKNOWN, "unknown 3 m ahead");

    /* Right under the rover nothing is seen; the Hazcams cover the ground
     * from ~0.6 m, so only the 0.9 m around the rover may be unknown. */
    world(EM_FREE);
    set_box(-0.25f, -0.25f, 0.25f, 0.25f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_OK, "unknown under the rover");
    world(EM_FREE);
    set_box(1.0f, -0.5f, 1.5f, 0.5f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_UNKNOWN, "unknown 1 m ahead (Hazcams should see it)");

    world(EM_FREE);
    set_box(8.0f, -0.5f, 9.0f, 0.5f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_OK, "unknown beyond the 5 m horizon");

    world(EM_FREE);
    set_box(3.0f, 0.0f, 3.0f, 0.0f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_OK, "one-cell hole between scan rays");

    world(EM_FREE);
    set_box(3.0f, -0.25f, 3.25f, 0.0f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_OK, "0.5 m hole: smaller than any rock");

    world(EM_FREE);
    set_box(3.0f, -0.5f, 3.5f, 0.0f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_UNKNOWN, "0.75 m unseen patch");

    world(EM_FREE);
    set_box(3.0f, 0.25f, 3.5f, 0.75f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_UNKNOWN, "unseen patch beside the path, under the body");

    world(EM_FREE);
    set_box(3.0f, 1.0f, 3.5f, 1.5f, EM_UNKNOWN, 0);
    expect(line(10, 0.5f, 0.5f), VF_OK, "unseen patch clear of the body");
}

static void test_tilt(void)
{
    world(EM_FREE);
    set_box(4.0f, -0.5f, 4.5f, 0.5f, EM_FREE, 22.0f);
    expect(line(10, 0.5f, 0.5f), VF_TILT, "22 deg slope on the path");
}

/* Terrain type matters: the same slope is fine on bedrock and too slippery
 * on sand; an unsure classification raises the expected slip and lowers the
 * speed, and ground with no terrain type at all counts as sand;
 * keep-out zones are never entered. */
static void test_terrain(void)
{
    world(EM_FREE);
    set_mat(4.0f, -0.5f, 4.5f, 0.5f, EM_MAT_SAND, 255, 10.0f);
    expect(line(10, 0.5f, 0.3f), VF_SLIP, "10 deg of loose sand");

    world(EM_FREE);
    set_mat(4.0f, -0.5f, 4.5f, 0.5f, EM_MAT_SOIL, 255, 10.0f);
    expect(line(10, 0.5f, 0.3f), VF_OK, "10 deg of cohesive soil");

    world(EM_FREE);
    set_mat(4.0f, -0.5f, 4.5f, 0.5f, EM_MAT_BEDROCK, 255, 22.0f);
    expect(line(10, 0.5f, 0.35f), VF_OK, "22 deg of bedrock, slowly");
    expect(line(10, 0.5f, 0.5f), VF_TERRAIN_SPEED, "22 deg of bedrock, too fast");

    world(EM_FREE);
    set_mat(4.0f, -0.5f, 4.5f, 0.5f, EM_MAT_UNKNOWN, 0, 10.0f);  /* no label: treated as sand */
    expect(line(10, 0.5f, 0.25f), VF_SLIP, "10 deg, terrain type unknown");
    /* Unsure soil: expected slip with a sand risk, so a gentle slope is fine
     * (slowly), a steeper one is not. */
    set_mat(4.0f, -0.5f, 4.5f, 0.5f, EM_MAT_SOIL, 80, 10.0f);
    expect(line(10, 0.5f, 0.25f), VF_OK, "10 deg, probably soil (unsure)");
    set_mat(4.0f, -0.5f, 4.5f, 0.5f, EM_MAT_SOIL, 80, 16.0f);
    expect(line(10, 0.5f, 0.25f), VF_SLIP, "16 deg, probably soil (unsure)");
    set_mat(4.0f, -0.5f, 4.5f, 0.5f, EM_MAT_SOIL, 80, 0.0f);
    expect(line(10, 0.5f, 0.5f), VF_TERRAIN_SPEED, "flat, terrain type unsure, full speed");
    expect(line(10, 0.5f, 0.25f), VF_OK, "flat, terrain type unsure, slow");

    /* The map-aware speed profile keeps to the caps on its own. */
    world(EM_FREE);
    set_mat(3.0f, -0.5f, 6.0f, 0.5f, EM_MAT_GRAVEL, 255, 0.0f);
    int n = line(10, 0.5f, 0.0f);
    vf_limits_t L = vf_default_limits();
    vf_speed_profile_map(&L, &map, p, n, 0.6f, 0.0f);
    vf_result_t r = vf_check(&L, &map, p, n, 0.0f, 0.0f);
    CHECK(r.reason == VF_OK, "profiled across gravel: %s (%.2f > %.2f)", vf_reason_name(r.reason), r.value, r.limit);

    static uint8_t keep[EM_N * EM_N];
    keep[em_index(&map, 6.0f, 0.0f)] = 1;
    L.keepout = keep;
    r = vf_check(&L, &map, p, n, 0.0f, 0.0f);
    CHECK(r.reason == VF_KEEPOUT && fabsf(r.at_m - 6.0f) < 0.3f, "keep-out cell at 6 m: %s at %.1f",
          vf_reason_name(r.reason), r.at_m);
}

static void test_shape_and_dynamics(void)
{
    world(EM_FREE);
    int n = line(10, 0.5f, 0.5f);
    p[3].x = NAN;
    expect(n, VF_MALFORMED, "NaN point");

    n = line(10, 0.5f, 0.5f);
    for (int i = 0; i < n; i++) p[i].x += 2.0f;
    expect(n, VF_START_FAR, "path starts 2 m away");

    n = line(10, 3.0f, 0.5f);
    expect(n, VF_SEGMENT_LONG, "3 m segments");

    n = line(10, 0.5f, 1.5f);
    expect(n, VF_SPEED, "1.5 m/s");

    n = line(10, 0.5f, 0.0f);
    p[1].v = 0.8f; /* 0 -> 0.8 m/s in 0.5 m = 0.64 m/s^2: fine */
    p[2].v = 0.8f;
    expect(n, VF_OK, "gentle acceleration");
    n = line(10, 0.2f, 0.0f); /* 0 -> 0.8 -> 0 m/s every 0.2 m = 1.6 m/s^2 */
    for (int i = 0; i < n; i++) p[i].v = (i % 2) ? 0.8f : 0.0f;
    expect(n, VF_ACCEL, "bang-bang speed");

    /* Zig-zag: 0.5 m sideways every 0.25 m forward, about 4 /m. */
    n = 0;
    for (int i = 0; i < 20; i++)
        p[n++] = (vf_pt_t){ 0.25f * i, (i % 2) ? 0.5f : 0.0f, 0.3f };
    expect(n, VF_CURVATURE, "zig-zag");

    n = line(10, 0.5f, 0.5f);
    p[4] = p[5];
    expect(n, VF_MALFORMED, "duplicate point");
}

static void test_speed_profile(void)
{
    world(EM_FREE);
    /* An L-shaped path: the profile must slow for the corner and pass. */
    int n = 0;
    for (int i = 0; i <= 10; i++) p[n++] = (vf_pt_t){ 0.5f * i, 0, 0 };
    for (int i = 1; i <= 10; i++) p[n++] = (vf_pt_t){ 5.0f, 0.5f * i, 0 };
    vf_limits_t L = vf_default_limits();
    vf_speed_profile(&L, p, n, 0.8f, 0.2f);
    vf_result_t r = vf_check(&L, &map, p, n, 0, 0);
    CHECK(r.reason == VF_OK, "profiled L path: %s (%.2f > %.2f)", vf_reason_name(r.reason), r.value, r.limit);
    CHECK(p[10].v < 0.6f, "corner speed %.2f", p[10].v);
    CHECK(p[n - 1].v <= 0.2f + 1e-6f, "end speed %.2f", p[n - 1].v);
}

static void test_ttc(void)
{
    world(EM_FREE);
    int n = line(10, 0.5f, 0.5f);
    vf_limits_t L = vf_default_limits();
    float d = vf_first_violation(&L, &map, p, n, 0, 0, 0, 6.0f);
    CHECK(d < 0, "clear path reports %.2f", d);

    set_box(4.0f, -0.25f, 4.25f, 0.25f, EM_OBSTACLE, 0); /* rock appears on the path */
    d = vf_first_violation(&L, &map, p, n, 0, 0, 0, 6.0f);
    CHECK(d > 3.2f && d < 3.5f, "violation at %.2f m, want about 3.4", d);

    d = vf_first_violation(&L, &map, p, n, 0, 0, 0, 2.0f);
    CHECK(d < 0, "beyond the horizon must not count (%.2f)", d);
}

/* Ground heights: z = gx * x everywhere (seen once), then a ridge of height
 * h across the path at x = 5 under the middle of the body only. */
static void heights(float gx, float h)
{
    for (int i = 0; i < EM_N * EM_N; i++) {
        float x = map.x0 + (i % EM_N + 0.5f) * map.cell_m;
        map.hits[i] = 1;
        map.z_sum[i] = map.z_max[i] = map.z_min[i] = gx * x;
    }
    for (float y = -0.2f; y <= 0.21f; y += 0.2f)
        for (float x = 4.9f; x <= 5.1f; x += 0.1f) {
            int i = em_index(&map, x, y);
            map.z_max[i] = map.z_sum[i] = map.z_min[i] + h;
        }
}

static void test_belly(void)
{
    world(EM_FREE);
    heights(0.0f, 0.0f);
    expect(line(10, 0.5f, 0.5f), VF_OK, "flat, heights known");
    heights(0.1f, 0.0f);
    expect(line(10, 0.5f, 0.5f), VF_OK, "even 6 deg ramp: no belly strike");
    heights(0.0f, 0.30f);
    expect(line(10, 0.5f, 0.5f), VF_OK, "0.30 m ridge between the wheels: clears the belly");
    heights(0.0f, 0.45f);
    expect(line(10, 0.5f, 0.5f), VF_BELLY, "0.45 m ridge between the wheels: belly");
    heights(0.1f, 0.45f);
    expect(line(10, 0.5f, 0.5f), VF_BELLY, "0.45 m ridge on a ramp: belly");
    world(EM_FREE);                       /* heights unknown: no check */
    expect(line(10, 0.5f, 0.5f), VF_OK, "no height data");
}

/* Sand ripples and range noise (+-4 cm per 0.25 m cell) on a 5 deg ramp:
 * the cell's own slope reads steep enough to forbid sand, the body's does
 * not; a real 15 deg slope stays 15 deg. */
static void test_body_slope(void)
{
    world(EM_FREE);
    uint32_t seed = 12345;
    for (int i = 0; i < EM_N * EM_N; i++) {
        float x = map.x0 + (i % EM_N + 0.5f) * map.cell_m;
        seed = seed * 1103515245u + 12345u;
        float noise = 0.04f * ((float)((seed >> 16) & 0x7fff) / 16383.5f - 1.0f);
        map.hits[i] = 1;
        map.z_sum[i] = map.z_min[i] = map.z_max[i] = tanf(5.0f * 0.0174533f) * x + noise;
        map.slope_deg[i] = 12.0f;
        map.mat[i] = EM_MAT_SAND;
        map.mat_conf[i] = 255;
    }
    int i = em_index(&map, 5.0f, 0.0f);
    float b = tv_body_slope(&map, i);
    CHECK(fabsf(b - 5.0f) < 2.0f, "noisy 5 deg ramp: body slope %.1f, want ~5", b);
    CHECK(!tv_cell(&map, i).lethal, "noisy 5 deg sand ramp is drivable");
    for (int k = 0; k < EM_N * EM_N; k++) {
        float x = map.x0 + (k % EM_N + 0.5f) * map.cell_m;
        map.z_sum[k] = map.z_min[k] = map.z_max[k] = tanf(15.0f * 0.0174533f) * x;
        map.slope_deg[k] = 15.0f;
    }
    b = tv_body_slope(&map, i);
    CHECK(fabsf(b - 15.0f) < 0.5f, "15 deg slope: body slope %.1f, want 15", b);
    CHECK(tv_cell(&map, i).lethal, "15 deg sand slope stays lethal");
    world(EM_FREE);
}

int main(void)
{
    test_body_slope();
    test_belly();
    test_clean_and_clearance();
    test_near_start_floor();
    test_terrain();
    test_unknown();
    test_tilt();
    test_shape_and_dynamics();
    test_speed_profile();
    test_ttc();
    if (failures) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("verify: all tests passed\n");
    return 0;
}

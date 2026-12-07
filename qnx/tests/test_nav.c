/* Host unit tests for A* and pure pursuit. Build and run: make -C qnx test */
#include "astar.h"
#include "pursuit.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures;

#define CHECK(cond, ...) do { \
    if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

static uint8_t cls[EM_N * EM_N];
static as_pt_t path[512];

static as_params_t params(void)
{
    as_params_t p = { cls, -32.0f, -32.0f, 0.25f, 0.6f, 0.9f, 4.0f, 1.3f, 4 };
    return p;
}

static void fill(uint8_t c) { memset(cls, c, sizeof cls); }

static void set_box(float x0, float y0, float x1, float y1, uint8_t c)
{
    for (float y = y0; y <= y1; y += 0.25f)
        for (float x = x0; x <= x1; x += 0.25f) {
            int ix = (int)((x + 32.0f) / 0.25f), iy = (int)((y + 32.0f) / 0.25f);
            if (ix >= 0 && iy >= 0 && ix < EM_N && iy < EM_N)
                cls[iy * EM_N + ix] = c;
        }
}

/* Smallest distance from any path point to the box (axis aligned). */
static float min_clearance(int n, float x0, float y0, float x1, float y1)
{
    float best = 1e9f;
    for (int i = 0; i < n; i++) {
        float dx = fmaxf(fmaxf(x0 - path[i].x, 0.0f), path[i].x - x1);
        float dy = fmaxf(fmaxf(y0 - path[i].y, 0.0f), path[i].y - y1);
        best = fminf(best, hypotf(dx, dy));
    }
    return best;
}

static void test_straight(void)
{
    fill(EM_FREE);
    as_params_t p = params();
    as_report_t r = as_plan(&p, 0, 0, 10, 0, path, 512);
    CHECK(r.result == AS_OK, "result %d", r.result);
    CHECK(fabsf(r.length_m - 10.0f) < 0.3f, "length %.2f", r.length_m);
    CHECK(path[0].x == 0 && path[r.n - 1].x == 10, "endpoints");
}

static void test_around_wall(void)
{
    fill(EM_FREE);
    set_box(5.0f, -3.0f, 5.25f, 3.0f, EM_OBSTACLE);
    as_params_t p = params();
    as_report_t r = as_plan(&p, 0, 0, 10, 0, path, 512);
    CHECK(r.result == AS_OK, "result %d", r.result);
    CHECK(r.length_m > 11.0f, "should detour, length %.2f", r.length_m);
    float c = min_clearance(r.n, 5.0f, -3.0f, 5.5f, 3.25f);
    CHECK(c >= 0.55f, "waypoint clearance %.2f m", c);
}

static void test_blocked(void)
{
    fill(EM_FREE);
    set_box(5.0f, -32.0f, 5.25f, 31.9f, EM_OBSTACLE);
    as_params_t p = params();
    as_report_t r = as_plan(&p, 0, 0, 10, 0, path, 512);
    CHECK(r.result == AS_NO_PATH, "full wall must block, result %d", r.result);

    fill(EM_FREE);
    set_box(9.5f, -0.5f, 10.5f, 0.5f, EM_STEEP);
    r = as_plan(&p, 0, 0, 10, 0, path, 512);
    CHECK(r.result == AS_GOAL_BLOCKED, "goal on steep ground, result %d", r.result);

    r = as_plan(&p, 0, 0, 40, 0, path, 512);
    CHECK(r.result == AS_GOAL_OUTSIDE, "goal outside, result %d", r.result);
}

/* The map changed under the rover: steep strips 0.5 m either side put every
 * cell around it inside the lethal ring. It must still be able to drive out,
 * but never across a steep cell, and never out of a closed ring. */
static void test_escape(void)
{
    fill(EM_FREE);
    set_box(-1.0f, 0.5f, 0.5f, 0.5f, EM_STEEP);
    set_box(-1.0f, -0.5f, 0.5f, -0.5f, EM_STEEP);
    set_box(-1.0f, -0.5f, -1.0f, 0.5f, EM_STEEP);
    as_params_t p = params();
    as_report_t r = as_plan(&p, 0, 0, 10, 0, path, 512);
    CHECK(r.result == AS_OK, "boxed-in rover must drive out, result %d", r.result);
    for (int i = 0; i < r.n; i++) {
        int ix = (int)((path[i].x + 32.0f) / 0.25f), iy = (int)((path[i].y + 32.0f) / 0.25f);
        CHECK(cls[iy * EM_N + ix] != EM_STEEP, "path point %d on steep ground", i);
    }

    set_box(0.5f, -0.5f, 0.5f, 0.5f, EM_STEEP);   /* close the ring */
    r = as_plan(&p, 0, 0, 10, 0, path, 512);
    CHECK(r.result == AS_NO_PATH, "closed steep ring must block, result %d", r.result);
}

static void test_unknown_is_costlier(void)
{
    /* Unknown strip on the direct line; free detour is shorter in cost. */
    fill(EM_FREE);
    set_box(-1.0f, -0.5f, 11.0f, 0.5f, EM_UNKNOWN);
    as_params_t p = params();
    p.unknown_cost = 3.0f;
    as_report_t r = as_plan(&p, 0, -1, 10, -1, path, 512);
    CHECK(r.result == AS_OK && fabsf(r.length_m - 10.0f) < 0.3f, "free row path, length %.2f", r.length_m);
}

/* Drive a unicycle along a plan with pure pursuit. */
static int drive(int n, float x, float y, float yaw, int max_steps, float *final_dist)
{
    pp_params_t pp = { 1.0f, 0.8f, 1.2f, 0.4f, 1.0f };
    int prog = 0;
    const float dt = 0.01f;
    for (int s = 0; s < max_steps; s++) {
        pp_out_t o = pp_step(&pp, path, n, &prog, x, y, yaw);
        *final_dist = o.goal_dist;
        if (o.done)
            return s;
        yaw += o.omega * dt;
        x += o.v * cosf(yaw) * dt;
        y += o.v * sinf(yaw) * dt;
    }
    return -1;
}

static void test_pursuit(void)
{
    fill(EM_FREE);
    set_box(5.0f, -3.0f, 5.25f, 3.0f, EM_OBSTACLE);
    as_params_t p = params();
    as_report_t r = as_plan(&p, 0, 0, 10, 0, path, 512);
    float d = 0;
    int steps = drive(r.n, 0, 0, (float)M_PI / 2, 6000, &d); /* starts facing the wrong way */
    CHECK(steps > 0, "pursuit did not reach the goal, %.2f m left", d);
    CHECK(steps < 4000, "too slow: %d steps", steps);

    pp_params_t pp = { 1.0f, 0.8f, 1.2f, 0.4f, 1.0f };
    int prog = 0;
    pp_out_t o = pp_step(&pp, path, 0, &prog, 0, 0, 0);
    CHECK(o.done && o.v == 0 && o.omega == 0, "empty path must stop");
}

int main(void)
{
    test_straight();
    test_around_wall();
    test_blocked();
    test_escape();
    test_unknown_is_costlier();
    test_pursuit();
    if (failures) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("nav: all tests passed\n");
    return 0;
}

/* Host unit tests for the elevation map. Build and run: make -C qnx test */
#include "elevmap.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int failures;

#define CHECK(cond, ...) do { \
    if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

static elevmap_t map; /* ~1.3 MB: keep it off the stack */
static float pts[400000 * 3];

/* Dense samples of z = f(x, y) over a square, with a little noise. */
static uint32_t sample(float x0, float y0, float x1, float y1, float step,
                       float (*f)(float, float), uint32_t n)
{
    srand(7);
    for (float y = y0; y <= y1; y += step) {
        for (float x = x0; x <= x1; x += step) {
            float noise = ((float)rand() / RAND_MAX - 0.5f) * 0.02f;
            pts[3 * n] = x;
            pts[3 * n + 1] = y;
            pts[3 * n + 2] = f(x, y) + noise;
            n++;
        }
    }
    return n;
}

static float flat_with_rock(float x, float y)
{
    /* 0.4 m high box rock, 0.6 m square, centred at (3, 3) */
    return (fabsf(x - 3.0f) < 0.3f && fabsf(y - 3.0f) < 0.3f) ? 0.4f : 0.0f;
}
static float slope_11deg(float x, float y) { (void)y; return 0.2f * x; }
static float slope_31deg(float x, float y) { (void)y; return 0.6f * x; }

static void insert_all(uint32_t n)
{
    em_box_t b;
    uint32_t used = em_insert(&map, pts, n, &b);
    CHECK(used == n, "used %u of %u points", used, n);
    em_classify(&map, b);
}

static void test_rock_on_flat(void)
{
    em_init(&map, 64.0f);
    CHECK(fabsf(map.cell_m - 0.25f) < 1e-6f, "cell size %f", map.cell_m);
    insert_all(sample(-5, -5, 8, 8, 0.05f, flat_with_rock, 0));

    CHECK(em_class_at(&map, 3.0f, 3.0f) == EM_OBSTACLE, "rock centre is %d", em_class_at(&map, 3.0f, 3.0f));
    CHECK(em_class_at(&map, 3.3f, 3.0f) == EM_OBSTACLE, "rock edge is %d", em_class_at(&map, 3.3f, 3.0f));
    CHECK(em_class_at(&map, 0.0f, 0.0f) == EM_FREE, "flat ground is %d", em_class_at(&map, 0.0f, 0.0f));
    CHECK(em_class_at(&map, 4.5f, 3.0f) == EM_FREE, "ground 1.5 m from rock is %d", em_class_at(&map, 4.5f, 3.0f));
    CHECK(em_class_at(&map, 20.0f, 20.0f) == EM_UNKNOWN, "unseen cell is %d", em_class_at(&map, 20.0f, 20.0f));
    CHECK(em_class_at(&map, 40.0f, 0.0f) == EM_OBSTACLE, "outside the map must be an obstacle");
}

static void test_slopes(void)
{
    em_init(&map, 64.0f);
    insert_all(sample(-4, -4, 4, 4, 0.05f, slope_11deg, 0));
    CHECK(em_class_at(&map, 0.0f, 0.0f) == EM_FREE, "11 deg slope is %d", em_class_at(&map, 0.0f, 0.0f));
    int i = em_index(&map, 0.0f, 0.0f);
    CHECK(fabsf(map.slope_deg[i] - 11.3f) < 1.5f, "11 deg slope measured %.1f", map.slope_deg[i]);

    em_init(&map, 64.0f);
    insert_all(sample(-4, -4, 4, 4, 0.05f, slope_31deg, 0));
    CHECK(em_class_at(&map, 0.0f, 0.0f) == EM_STEEP, "31 deg slope is %d", em_class_at(&map, 0.0f, 0.0f));
}

static void test_bad_input(void)
{
    em_init(&map, 64.0f);
    float bad[] = { NAN, 0, 0,   0, INFINITY, 0,   0, 0, 1e9f,   100, 100, 0,   1, 1, 0 };
    em_box_t b;
    uint32_t used = em_insert(&map, bad, 5, &b);
    CHECK(used == 1, "only the last point is valid, used %u", used);
}

static void test_tile(void)
{
    em_init(&map, 64.0f);
    insert_all(sample(-5, -5, 8, 8, 0.05f, flat_with_rock, 0));
    static uint8_t tile[80 * 80];
    float ox, oy;
    em_tile(&map, 3.0f, 3.0f, 80, 80, tile, &ox, &oy);
    /* The tile centre is the rock cell. */
    CHECK(tile[40 * 80 + 40] == EM_OBSTACLE, "tile centre is %d", tile[40 * 80 + 40]);
    CHECK(fabsf(ox - (3.0f - 10.0f)) < 0.26f, "tile origin x %.2f", ox);
    uint32_t known, obst, steep;
    em_stats(&map, &known, &obst, &steep);
    CHECK(known > 2500 && obst > 4 && obst < 40, "stats known %u obstacle %u", known, obst);
}

int main(void)
{
    test_rock_on_flat();
    test_slopes();
    test_bad_input();
    test_tile();
    if (failures) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("elevmap: all tests passed\n");
    return 0;
}

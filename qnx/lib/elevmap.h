/*
 * 2.5D elevation map built from 3D points. Pure C, no OS calls, so it is
 * unit-tested on the host and runs unchanged on QNX.
 *
 * Fixed square grid in the world frame (x east, y north). Each cell keeps
 * the min, max and mean height of the points that fell into it, and a class:
 * unknown, free, obstacle (a step or rough spot) or steep (slope too high).
 */
#ifndef PRUDENCE_ELEVMAP_H
#define PRUDENCE_ELEVMAP_H

#include <stdint.h>

#define EM_N              256     /* cells per side                        */
#define EM_STEP_MAX_M     0.12f   /* height jump that counts as an obstacle;
                                     the sim lets wheels climb 0.20 m */
#define EM_SLOPE_MAX_DEG  25.0f   /* steeper than this is not traversable   */

enum em_class { EM_UNKNOWN = 0, EM_FREE = 1, EM_OBSTACLE = 2, EM_STEEP = 3 };

typedef struct {
    float    x0, y0;   /* world position of the min corner of cell (0, 0) */
    float    cell_m;
    int32_t  n;        /* always EM_N; kept for readers                   */
    float    z_min[EM_N * EM_N];
    float    z_max[EM_N * EM_N];
    float    z_sum[EM_N * EM_N];
    uint16_t hits[EM_N * EM_N];
    uint8_t  cls[EM_N * EM_N];
    float    slope_deg[EM_N * EM_N];
} elevmap_t;

/* Inclusive cell box. Empty when x1 < x0. */
typedef struct {
    int x0, y0, x1, y1;
} em_box_t;

/* Clear the map. The world is a square of world_size_m centred on the origin. */
void em_init(elevmap_t *m, float world_size_m);

/* Cell index of a world position, or -1 if it is outside the map. */
int em_index(const elevmap_t *m, float x, float y);

/* Class at a world position. Outside the map counts as an obstacle. */
uint8_t em_class_at(const elevmap_t *m, float x, float y);

/*
 * Add n points (x, y, z triples, world frame). Non-finite points and points
 * outside the map are skipped. *touched receives the cells that changed.
 * Returns the number of points used.
 */
uint32_t em_insert(elevmap_t *m, const float *xyz, uint32_t n, em_box_t *touched);

/* Recompute classes for the box, grown by one cell (neighbours depend on it). */
void em_classify(elevmap_t *m, em_box_t box);

/*
 * Copy a w*h window of classes centred on (cx, cy) into out, row 0 = min y.
 * Cells outside the map are written as EM_UNKNOWN. Returns the world
 * position of the window's min corner in *ox, *oy.
 */
void em_tile(const elevmap_t *m, float cx, float cy, int w, int h,
             uint8_t *out, float *ox, float *oy);

/* Counts over the whole map. */
void em_stats(const elevmap_t *m, uint32_t *known, uint32_t *obstacle, uint32_t *steep);

#endif

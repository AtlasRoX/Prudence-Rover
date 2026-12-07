/*
 * Grid A* over the elevation-map classes. Pure C, host-testable.
 *
 * Cells near obstacles are inflated in two rings:
 *   lethal  (within lethal_r_m of an obstacle or steep cell): never entered
 *   margin  (within margin_r_m): allowed at margin_cost times the distance
 * Unknown cells are allowed at unknown_cost times the distance, so the rover
 * can plan into unseen terrain; the plan is redone as the map fills in.
 *
 * Not thread-safe: uses static work arrays. Call from one thread only.
 */
#ifndef PRUDENCE_ASTAR_H
#define PRUDENCE_ASTAR_H

#include <stdint.h>

#include "elevmap.h"

typedef struct {
    float x, y;
} as_pt_t;

typedef struct {
    const uint8_t *cls;   /* EM_N * EM_N cell classes (enum em_class) */
    float x0, y0, cell_m; /* map geometry, as in elevmap_t            */
    float lethal_r_m;
    float margin_r_m;
    float margin_cost;
    float unknown_cost;
    int   stride;         /* keep every stride-th cell of the path    */
    const float *cost;    /* optional per-cell cost multiplier (>= 1), e.g.
                             terrain risk from tv_costmap(); NULL = none */
} as_params_t;

enum as_result {
    AS_OK = 0,
    AS_NO_PATH = -1,
    AS_START_OUTSIDE = -2,
    AS_GOAL_OUTSIDE = -3,
    AS_GOAL_BLOCKED = -4
};

typedef struct {
    int   result;     /* enum as_result                          */
    int   n;          /* points written to out                   */
    float length_m;   /* length of the full cell path            */
    int   expanded;   /* nodes expanded, for the stats           */
} as_report_t;

/* Plan from (sx, sy) to (gx, gy), world frame. Writes at most max_out
 * waypoints to out: the start, every stride-th cell, and the goal. */
as_report_t as_plan(const as_params_t *p, float sx, float sy, float gx, float gy,
                    as_pt_t *out, int max_out);

/* 1 if the cell under (x, y) is lethal in the last plan's cost map. */
int as_is_lethal(const as_params_t *p, float x, float y);

#endif

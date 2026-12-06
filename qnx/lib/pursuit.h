/*
 * Pure-pursuit path follower for a unicycle rover. Pure C, host-testable.
 */
#ifndef PRUDENCE_PURSUIT_H
#define PRUDENCE_PURSUIT_H

#include "astar.h"

typedef struct {
    float lookahead_m;      /* distance to the carrot point             */
    float v_max;            /* m/s                                      */
    float w_max;            /* rad/s                                    */
    float goal_tol_m;       /* done when this close to the last point   */
    float turn_in_place;    /* rad: turn on the spot above this heading error */
} pp_params_t;

typedef struct {
    float v, omega;
    int   done;        /* reached the last point                    */
    int   target;      /* index of the carrot point                 */
    float goal_dist;   /* distance to the last point                */
} pp_out_t;

/* One control step. *progress is the index of the last waypoint passed;
 * start it at 0 for a new path. */
pp_out_t pp_step(const pp_params_t *p, const as_pt_t *path, int n, int *progress,
                 float x, float y, float yaw);

#endif

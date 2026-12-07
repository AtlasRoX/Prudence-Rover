/*
 * Terrain traversability: what each map cell means for this rover.
 * Pure C, host-testable; used by the verifier (hard limits), the A* planner
 * (risk cost) and the untrusted AI (to build its inputs).
 *
 * Slip is predicted from the terrain type and slope with empirical
 * slip-versus-slope curves, the way Mars rover drivers plan with curves
 * measured on bedrock, cohesive soil and loose sand in Mars-analog tests.
 * The curves here are deliberately a little more pessimistic than the
 * simulator's ground truth.
 *
 * Uncertainty is treated as risk: a cell with no terrain type is assumed to
 * be loose sand (the worst soil the rover may still drive on); a cell whose
 * type is not confidently classified gets the expected slip given a chance
 * that it is sand, a higher risk, and a speed cap.
 */
#ifndef PRUDENCE_TRAV_H
#define PRUDENCE_TRAV_H

#include "elevmap.h"

#define TV_SLIP_PLAN_MAX  0.40f  /* never plan onto ground predicted to slip more */
#define TV_SLIP_STOP      0.60f  /* measured slip that stops the rover (Curiosity's limit) */
#define TV_SLIP_SLOW      0.30f  /* measured slip that slows it down            */
#define TV_CONF_MIN       0.50f  /* below this the terrain type is not trusted  */
#define TV_V_UNSURE       0.30f  /* m/s on ground whose type is not known (lowest cap) */

typedef struct {
    uint8_t mat;          /* material used for the limits (after uncertainty) */
    float   conf;         /* 0..1                                             */
    float   slope_deg;
    float   tilt_limit;   /* deg, for this material                           */
    float   slip;         /* predicted slip driving straight up this slope    */
    float   v_cap;        /* m/s                                              */
    float   risk;         /* 0 = benign; >= 1 means lethal                    */
    int     lethal;       /* too steep or too slippery: never plan here       */
} tv_cell_t;

/* Predicted slip (0..1) climbing a slope of slope_deg on this material. */
float tv_slip(uint8_t mat, float slope_deg);

/* Static tilt limit of a material, degrees. */
float tv_tilt_limit(uint8_t mat);

/* Everything about cell i of the map. Unknown geometry is not lethal here
 * (unknown space is handled by the planner and the verifier).
 * Slope for tilt and slip is the rover's, not the ground's: a plane fitted
 * to the mapped heights in a square of half-width TV_BODY_R_M (5 x 5 cells,
 * about the wheelbase, so
 * ripples and range noise in a 0.25 m cell do not tilt the body). Steps and
 * short steep faces are still obstacles or steep cells in the map itself. */
#ifndef TV_BODY_R_M
#define TV_BODY_R_M       0.50f
#endif
tv_cell_t tv_cell(const elevmap_t *m, int i);

/* The body-scale slope at cell i, degrees: never more than the map's own
 * slope, which is used as is if too few cells around it are mapped. */
float tv_body_slope(const elevmap_t *m, int i);

/*
 * Orbital prior: ground the rover has not seen, known only from an orbital
 * map (terrain type and slope from the orbiter's terrain model).
 *
 * tv_prior_cost: planning risk cost (>= 1) of such a cell: 1 + 4 risk at
 * TV_PRIOR_CONF, or TV_PRIOR_BLOCK if the orbital slope is too steep or
 * slippery for the type. Soft, not lethal: a coarse terrain model can be
 * wrong either way, and the rover's own sensors decide in the end.
 *
 * tv_prior_apply: for every unknown cell of cls with an orbital type in
 * pmat (per map cell, EM_MAT_UNKNOWN = none) and slope in pslope, writes the
 * type, TV_PRIOR_CONF and the slope into m (the class stays unknown) and
 * its cost into cost[]. Call after tv_costmap().
 *
 * (Scaling each orbital type by what it turned out to be where the rover
 * has looked was tried and measured with "aigen oracle": no gain in distance
 * driven over 41 worlds, so it is not done.)
 */
#ifndef TV_PRIOR_CONF                /* (-D overrides, for tuning with aigen)  */
#define TV_PRIOR_CONF     140      /* of 255: less than a close camera look */
#endif
#ifndef TV_PRIOR_BLOCK
#define TV_PRIOR_BLOCK    8.0f
#endif
float tv_prior_cost(uint8_t mat, float slope_deg);
void tv_prior_apply(elevmap_t *m, const uint8_t *cls, float *cost,
                    const uint8_t *pmat, const float *pslope);

/* Short name of a material, for status text. */
const char *tv_mat_name(uint8_t mat);

/* Per-cell A* cost multiplier (>= 1) from the risk, written to cost[]. Cells
 * that are lethal by terrain type are also marked EM_STEEP in cls[] so A*
 * inflates them like any other hazard. */
void tv_costmap(const elevmap_t *m, uint8_t *cls, float *cost);

#endif

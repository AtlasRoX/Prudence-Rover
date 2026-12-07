/*
 * Trajectory verification (Z4). Pure C, host-testable.
 *
 * A trajectory is a polyline of (x, y, v) points in the world frame. It is
 * executed only if every check passes. The same checks apply to the
 * untrusted AI's proposals and to the trusted A* paths.
 */
#ifndef PRUDENCE_VERIFY_H
#define PRUDENCE_VERIFY_H

#include "elevmap.h"

#define VF_MAX_PTS 512

typedef struct {
    float x, y, v;
} vf_pt_t;

typedef struct {
    float lethal_r_m;       /* min distance from the path to any obstacle/steep cell */
    float body_r_m;         /* hard limit used by the time-to-collision monitor      */
    float dead_zone_m;      /* unknown cells allowed this close (sensor blind spot)   */
    float known_horizon_m;  /* ... and must be known from there out to this distance  */
    float max_tilt_deg;     /* terrain slope under the path                           */
    float max_curv;         /* 1/m                                                    */
    float v_max;            /* m/s                                                    */
    float a_max;            /* m/s^2, along the path                                  */
    float a_lat_max;        /* m/s^2, v^2 * curvature                                 */
    float max_len_m;
    float max_start_off_m;  /* first point must be this close to the rover            */
    float max_seg_m;
    float min_seg_m;
    float belly_h_m;        /* chassis height above the wheel contact plane (0 = no check) */
    float belly_margin_m;   /* ground may come no closer to the belly than this  */
    const uint8_t *keepout; /* optional, EM_N*EM_N: nonzero = keep-out cell     */
} vf_limits_t;

enum vf_reason {
    VF_OK = 0,
    VF_MALFORMED,     /* wrong count, NaN/inf, negative speed, tiny segment */
    VF_START_FAR,
    VF_SEGMENT_LONG,
    VF_TOO_LONG,
    VF_OUTSIDE,
    VF_CLEARANCE,
    VF_UNKNOWN,
    VF_TILT,
    VF_CURVATURE,
    VF_SPEED,
    VF_ACCEL,
    VF_LAT_ACCEL,
    VF_SLIP,          /* terrain type and slope predict too much wheel slip   */
    VF_KEEPOUT,       /* crosses a keep-out zone (e.g. where the rover slipped) */
    VF_TERRAIN_SPEED, /* faster than this terrain allows                      */
    VF_BELLY,         /* ground under the chassis would hit the belly (high-centring) */
    VF_REASON_COUNT
};

typedef struct {
    int   reason;          /* enum vf_reason                         */
    float value, limit;    /* the measured value and the limit it broke */
    float at_m;            /* distance along the path                */
    float min_clearance_m; /* over the part that was checked         */
} vf_result_t;

/* Default limits for the PRUDENCE rover. */
vf_limits_t vf_default_limits(void);

/* Check a trajectory against the map. (rx, ry) is the rover position. */
vf_result_t vf_check(const vf_limits_t *L, const elevmap_t *m, const vf_pt_t *p, int n,
                     float rx, float ry);

/*
 * Time-to-collision monitor: walk the path from the rover position through
 * points from..n-1 for up to horizon_m. Returns the distance to the first
 * place closer than body_r_m to an obstacle, or a negative value if none.
 */
float vf_first_violation(const vf_limits_t *L, const elevmap_t *m, const vf_pt_t *p, int n,
                         int from, float rx, float ry, float horizon_m);

/* Fill p[i].v: cruise speed, slowed for curvature, ends at v_end, and
 * respects a_max both ways. */
void vf_speed_profile(const vf_limits_t *L, vf_pt_t *p, int n, float v_cruise, float v_end);

/* Same, also slowed to each terrain cell's speed cap (trav.h) along the way. */
void vf_speed_profile_map(const vf_limits_t *L, const elevmap_t *m, vf_pt_t *p, int n,
                          float v_cruise, float v_end);

/* Distance from (x, y) to the nearest obstacle/steep cell, capped at cap. */
float vf_clearance(const elevmap_t *m, float x, float y, float cap);

const char *vf_reason_name(int reason);

#endif

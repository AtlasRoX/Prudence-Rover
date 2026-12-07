/*
 * Input features and output format of the AI planner's network.
 *
 * One function builds the features for training (host, tools/aigen.c) and
 * for inference (QNX, ai_planner), so both see exactly the same numbers.
 *
 * Input: an egocentric grid in front of the rover, rotated to its heading,
 * AF_ROWS x AF_COLS cells of AF_RES metres, three channels (blocked
 * fraction, unknown fraction, terrain risk), then the goal direction and
 * distance. Blocked includes ground that is too steep or too slippery for its
 * terrain type (lib/trav.c); risk is the mean traversability risk (0..1) of
 * the known, drivable part of the cell, so the network can learn to prefer
 * bedrock over sand and confident over uncertain terrain.
 * Output: AF_NWP waypoints in the rover frame, every AF_WP_STEP metres
 * along the path, divided by AF_OUT_SCALE.
 */
#ifndef PRUDENCE_AIFEAT_H
#define PRUDENCE_AIFEAT_H

#include <stdint.h>

#include "elevmap.h"

#define AF_ROWS      20      /* forward: -2 m .. +8 m      */
#define AF_COLS      16      /* lateral: -4 m .. +4 m      */
#define AF_RES       0.5f
#define AF_BACK_M    2.0f
#define AF_NGOAL     4
#define AF_NCH       3       /* blocked, unknown, risk     */
#define AF_NIN       (AF_NCH * AF_ROWS * AF_COLS + AF_NGOAL)
#define AF_NWP       8
#define AF_WP_STEP   0.75f   /* 8 x 0.75 = 6 m of path     */
#define AF_NOUT      (2 * AF_NWP)
#define AF_OUT_SCALE 6.0f

/* Fill out[AF_NIN] from the map, the rover pose and the goal (world frame). */
void af_features(const elevmap_t *m, float rx, float ry, float yaw, float gx, float gy, float *out);

/* Rover frame (x forward, y left) to world frame. */
void af_to_world(float rx, float ry, float yaw, float lx, float ly, float *wx, float *wy);

/* Network output (rover frame, metres) to a world-frame polyline that starts
 * at the rover; points closer than 0.2 m to the previous one are dropped.
 * xy holds 2 * (AF_NWP + 1) floats. Returns the point count. */
int af_path(const float *nn_out, float rx, float ry, float yaw, float *xy);

#endif

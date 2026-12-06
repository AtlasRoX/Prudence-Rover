/*
 * The AI planner's network: a small multilayer perceptron, plain C, no
 * runtime, no allocation. Weights come from ai/train.py as mlp_weights.h.
 */
#ifndef PRUDENCE_MLP_H
#define PRUDENCE_MLP_H

#include "aifeat.h"

/* in[AF_NIN] -> out[AF_NOUT] (waypoints in the rover frame, metres). */
void mlp_run(const float *in, float *out);

/* Identifies the trained weights (training run and validation loss). */
const char *mlp_info(void);

#endif

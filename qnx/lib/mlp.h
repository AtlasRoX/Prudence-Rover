/*
 * The AI planner's network: a small multilayer perceptron, plain C, no
 * runtime, no allocation. Built-in weights come from ai/train.py as
 * mlp_weights.h; a signed model file can replace them at run time (the
 * supervisor checks it, see prudence_fmt.h).
 */
#ifndef PRUDENCE_MLP_H
#define PRUDENCE_MLP_H

#include <stddef.h>
#include <stdint.h>

#include "aifeat.h"

/* Network shape of the built-in weights; a loaded model must match it. */
#define MLP_NET_NIN   AF_NIN
#define MLP_NET_H1    256
#define MLP_NET_H2    128
#define MLP_NET_NOUT  AF_NOUT
#define MLP_NFLOATS   ((size_t)MLP_NET_H1 * MLP_NET_NIN + MLP_NET_H1 + \
                       (size_t)MLP_NET_H2 * MLP_NET_H1 + MLP_NET_H2 + \
                       (size_t)MLP_NET_NOUT * MLP_NET_H2 + MLP_NET_NOUT)

typedef struct {
    const float *w1, *b1, *w2, *b2, *w3, *b3;   /* row-major [out][in] */
    const char *info;
    uint32_t id;                                 /* 0 = built-in        */
} mlp_net_t;

/* The weights compiled in. */
const mlp_net_t *mlp_builtin(void);

/* Point net at nfloats weights laid out W1 B1 W2 B2 W3 B3. 0 if the count
 * does not match the network shape. */
int mlp_from_floats(mlp_net_t *net, const float *w, size_t nfloats, const char *info, uint32_t id);

/* in[AF_NIN] -> out[AF_NOUT] (waypoints in the rover frame, metres). */
void mlp_run_net(const mlp_net_t *net, const float *in, float *out);

/* The built-in network. */
void mlp_run(const float *in, float *out);

/* Identifies the built-in weights (training run and validation loss). */
const char *mlp_info(void);

#endif

#include "mlp.h"

#include "mlp_weights.h"   /* MLP_H1, MLP_H2, W1, B1, W2, B2, W3, B3, MLP_INFO */

#if MLP_NIN != AF_NIN || MLP_NOUT != AF_NOUT
#error "mlp_weights.h does not match aifeat.h: retrain (ai/train.py)"
#endif

static void dense(const float *w, const float *b, const float *x, float *y, int nin, int nout, int relu)
{
    for (int o = 0; o < nout; o++) {
        const float *row = w + (long)o * nin;
        float acc = b[o];
        for (int i = 0; i < nin; i++)
            acc += row[i] * x[i];
        y[o] = relu && acc < 0.0f ? 0.0f : acc;
    }
}

void mlp_run(const float *in, float *out)
{
    float h1[MLP_H1], h2[MLP_H2];
    dense(&W1[0][0], B1, in, h1, MLP_NIN, MLP_H1, 1);
    dense(&W2[0][0], B2, h1, h2, MLP_H1, MLP_H2, 1);
    dense(&W3[0][0], B3, h2, out, MLP_H2, MLP_NOUT, 0);
    for (int i = 0; i < MLP_NOUT; i++)
        out[i] *= AF_OUT_SCALE;
}

const char *mlp_info(void)
{
    return MLP_INFO;
}

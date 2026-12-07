#include "mlp.h"

#include "mlp_weights.h"   /* MLP_H1, MLP_H2, W1, B1, W2, B2, W3, B3, MLP_INFO */

#if MLP_NIN != AF_NIN || MLP_NOUT != AF_NOUT
#error "mlp_weights.h does not match aifeat.h: retrain (ai/train.py)"
#endif
#if MLP_H1 != MLP_NET_H1 || MLP_H2 != MLP_NET_H2
#error "mlp_weights.h hidden sizes differ from mlp.h (MLP_NET_H1, MLP_NET_H2)"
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

static const mlp_net_t s_builtin = { &W1[0][0], B1, &W2[0][0], B2, &W3[0][0], B3, MLP_INFO, 0 };

const mlp_net_t *mlp_builtin(void)
{
    return &s_builtin;
}

int mlp_from_floats(mlp_net_t *net, const float *w, size_t nfloats, const char *info, uint32_t id)
{
    if (nfloats != MLP_NFLOATS)
        return 0;
    net->w1 = w;  w += (size_t)MLP_NET_H1 * MLP_NET_NIN;
    net->b1 = w;  w += MLP_NET_H1;
    net->w2 = w;  w += (size_t)MLP_NET_H2 * MLP_NET_H1;
    net->b2 = w;  w += MLP_NET_H2;
    net->w3 = w;  w += (size_t)MLP_NET_NOUT * MLP_NET_H2;
    net->b3 = w;
    net->info = info;
    net->id = id;
    return 1;
}

void mlp_run_net(const mlp_net_t *net, const float *in, float *out)
{
    float h1[MLP_NET_H1], h2[MLP_NET_H2];
    dense(net->w1, net->b1, in, h1, MLP_NET_NIN, MLP_NET_H1, 1);
    dense(net->w2, net->b2, h1, h2, MLP_NET_H1, MLP_NET_H2, 1);
    dense(net->w3, net->b3, h2, out, MLP_NET_H2, MLP_NET_NOUT, 0);
    for (int i = 0; i < MLP_NET_NOUT; i++)
        out[i] *= AF_OUT_SCALE;
}

void mlp_run(const float *in, float *out)
{
    mlp_run_net(&s_builtin, in, out);
}

const char *mlp_info(void)
{
    return MLP_INFO;
}

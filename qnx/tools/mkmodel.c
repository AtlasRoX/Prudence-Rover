/*
 * mkmodel (host): write the AI's network as a model file (.pmdl) that the
 * supervisor can hot-swap in at run time. Sign it afterwards with
 * scripts/model_sign.sh; the supervisor refuses unsigned or altered files.
 *
 *   mkmodel -o FILE -i ID [-n TEXT] [-z]
 *     -o FILE  output .pmdl
 *     -i ID    model id (> 0), shown in the logs and /dev/rover/status
 *     -n TEXT  description
 *     -z       faulty model for the probation demo: the paths it proposes
 *              zigzag, so the verifier rejects nearly all of them and the
 *              supervisor rolls the model back on its own
 *
 * The weights are the ones built in (lib/mlp_weights.h), so a file made
 * without -z drives exactly like the built-in network.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "mlp.h"
#include "prudence_fmt.h"

int main(int argc, char **argv)
{
    const char *out = NULL, *info = NULL;
    long id = 0;
    int zigzag = 0, opt;
    while ((opt = getopt(argc, argv, "o:i:n:z")) != -1) {
        if (opt == 'o') out = optarg;
        else if (opt == 'i') id = strtol(optarg, NULL, 10);
        else if (opt == 'n') info = optarg;
        else if (opt == 'z') zigzag = 1;
        else { fprintf(stderr, "usage: mkmodel -o FILE -i ID [-n TEXT] [-z]\n"); return 2; }
    }
    if (!out || id <= 0) {
        fprintf(stderr, "usage: mkmodel -o FILE -i ID [-n TEXT] [-z]\n");
        return 2;
    }

    const mlp_net_t *b = mlp_builtin();
    float *w = malloc(MLP_NFLOATS * sizeof(float)), *p = w;
    if (!w) return 1;
#define PUT(src, count) do { memcpy(p, (src), (size_t)(count) * sizeof(float)); p += (count); } while (0)
    PUT(b->w1, (size_t)MLP_NET_H1 * MLP_NET_NIN);
    PUT(b->b1, MLP_NET_H1);
    PUT(b->w2, (size_t)MLP_NET_H2 * MLP_NET_H1);
    PUT(b->b2, MLP_NET_H2);
    PUT(b->w3, (size_t)MLP_NET_NOUT * MLP_NET_H2);
    float *b3 = p;
    PUT(b->b3, MLP_NET_NOUT);
    if (zigzag)   /* lateral offset of each waypoint: +-1.5 m, alternating */
        for (int k = 0; k < AF_NWP; k++)
            b3[2 * k + 1] += (k % 2 ? 1.5f : -1.5f) / AF_OUT_SCALE;

    model_hdr_t h;
    memset(&h, 0, sizeof h);
    h.magic = MODEL_MAGIC;
    h.version = MODEL_VERSION;
    h.nin = MLP_NET_NIN;
    h.h1 = MLP_NET_H1;
    h.h2 = MLP_NET_H2;
    h.nout = MLP_NET_NOUT;
    h.model_id = (uint32_t)id;
    h.nfloats = (uint32_t)MLP_NFLOATS;
    snprintf(h.info, sizeof h.info, "%s", info ? info : zigzag ? "faulty retrain (zigzag paths)" : b->info);

    FILE *f = fopen(out, "wb");
    if (!f || fwrite(&h, sizeof h, 1, f) != 1 || fwrite(w, sizeof(float), MLP_NFLOATS, f) != MLP_NFLOATS ||
        fclose(f) != 0) {
        perror(out);
        return 1;
    }
    printf("%s: model %ld, %zu weights, %zu bytes%s\n", out, id, (size_t)MLP_NFLOATS,
           sizeof h + MLP_NFLOATS * sizeof(float), zigzag ? ", FAULTY (zigzag)" : "");
    free(w);
    return 0;
}

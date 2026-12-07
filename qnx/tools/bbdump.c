/*
 * bbdump: print a black-box file (BB_DIR/bb_NNNN.pbb) as CSV, or a summary.
 * Builds for QNX and for the host, so a file copied off the rover reads the
 * same anywhere.
 *
 *   bbdump FILE          CSV, one row per control cycle (100 Hz)
 *   bbdump -s FILE       summary: why it was saved, what the rover did
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "prudence_fmt.h"

static const char *const SRC[] = { "-", "AI", "A*" };

int main(int argc, char **argv)
{
    int summary = 0, opt;
    while ((opt = getopt(argc, argv, "s")) != -1) {
        if (opt == 's') summary = 1;
        else { fprintf(stderr, "usage: bbdump [-s] FILE.pbb\n"); return 2; }
    }
    if (optind != argc - 1) {
        fprintf(stderr, "usage: bbdump [-s] FILE.pbb\n");
        return 2;
    }
    FILE *f = fopen(argv[optind], "rb");
    if (!f) { perror(argv[optind]); return 1; }
    bb_file_hdr_t h;
    if (fread(&h, sizeof h, 1, f) != 1 || h.magic != BB_MAGIC || h.rec_size != sizeof(bb_rec_t) ||
        h.count > BB_N) {
        fprintf(stderr, "%s: not a PRUDENCE black-box file\n", argv[optind]);
        return 1;
    }
    h.reason[sizeof h.reason - 1] = 0;
    bb_rec_t *r = calloc(h.count ? h.count : 1, sizeof *r);
    if (!r || fread(r, sizeof *r, h.count, f) != h.count) {
        fprintf(stderr, "%s: truncated\n", argv[optind]);
        return 1;
    }
    fclose(f);
    uint64_t t0 = h.count ? r[0].t_ns : 0;

    if (summary) {
        printf("black box #%u: \"%s\"\n", h.seq, h.reason);
        if (!h.count) return 0;
        double span = (double)(r[h.count - 1].t_ns - t0) / 1e9, dist = 0;
        float vmax = 0, tilt = 0, slip = 0;
        uint32_t jmax = 0, ai_rej = r[h.count - 1].ai_rej - r[0].ai_rej, ai_ok = r[h.count - 1].ai_ok - r[0].ai_ok;
        for (uint32_t i = 0; i < h.count; i++) {
            if (i) dist += hypot(r[i].x - r[i - 1].x, r[i].y - r[i - 1].y);
            vmax = fmaxf(vmax, fabsf(r[i].v_meas));
            tilt = fmaxf(tilt, fmaxf(fabsf(r[i].pitch), fabsf(r[i].roll)));
            slip = fmaxf(slip, r[i].slip);
            if (r[i].jit_us > jmax) jmax = r[i].jit_us;
        }
        printf("  %u control cycles over %.2f s, saved %.2f s after the last one\n", h.count, span,
               (double)(h.t_ns - r[h.count - 1].t_ns) / 1e9);
        printf("  drove %.2f m, top speed %.2f m/s, max tilt %.1f deg, max slip %.0f%%\n", dist, vmax,
               tilt * 57.2958f, slip * 100.0f);
        printf("  AI paths: %u accepted, %u rejected; worst control period error %u us\n", ai_ok, ai_rej, jmax);
        printf("  state changes:\n");
        for (uint32_t i = 0; i < h.count; i++)
            if (i == 0 || r[i].nav != r[i - 1].nav || r[i].src != r[i - 1].src)
                printf("    %+8.2f s  %-14s %s\n", (double)(r[i].t_ns - t0) / 1e9,
                       r[i].nav < NAV_COUNT ? NAV_NAMES[r[i].nav] : "?", SRC[r[i].src < 3 ? r[i].src : 0]);
        return 0;
    }

    printf("t_s,x,y,yaw_deg,pitch_deg,roll_deg,v_meas,v_cmd,w_cmd,slip,soc,nav,source,ai_ok,ai_rej,jitter_us,"
           "link,collided,guard,recovering\n");
    for (uint32_t i = 0; i < h.count; i++) {
        const bb_rec_t *e = &r[i];
        printf("%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%s,%u,%u,%u,%d,%d,%d,%d\n",
               (double)(e->t_ns - t0) / 1e9, e->x, e->y, e->yaw * 57.2958f, e->pitch * 57.2958f,
               e->roll * 57.2958f, e->v_meas, e->v_cmd, e->w_cmd, e->slip, e->soc,
               e->nav < NAV_COUNT ? NAV_NAMES[e->nav] : "?", SRC[e->src < 3 ? e->src : 0], e->ai_ok, e->ai_rej,
               e->jit_us, !!(e->flags & BB_F_LINK), !!(e->flags & BB_F_COLLIDED), !!(e->flags & BB_F_GUARD),
               !!(e->flags & BB_F_RECOVER));
    }
    free(r);
    return 0;
}

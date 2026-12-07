#include "aifeat.h"
#include "trav.h"

#include <math.h>

void af_to_world(float rx, float ry, float yaw, float lx, float ly, float *wx, float *wy)
{
    float c = cosf(yaw), s = sinf(yaw);
    *wx = rx + c * lx - s * ly;
    *wy = ry + s * lx + c * ly;
}

int af_path(const float *nn_out, float rx, float ry, float yaw, float *xy)
{
    int n = 0;
    xy[n * 2] = rx;
    xy[n * 2 + 1] = ry;
    n++;
    for (int k = 0; k < AF_NWP; k++) {
        float wx, wy;
        af_to_world(rx, ry, yaw, nn_out[2 * k], nn_out[2 * k + 1], &wx, &wy);
        if (!isfinite(wx) || !isfinite(wy))
            break;
        if (hypotf(wx - xy[(n - 1) * 2], wy - xy[(n - 1) * 2 + 1]) < 0.2f)
            continue;
        xy[n * 2] = wx;
        xy[n * 2 + 1] = wy;
        n++;
    }
    return n;
}

void af_features(const elevmap_t *m, float rx, float ry, float yaw, float gx, float gy, float *out)
{
    const int plane = AF_ROWS * AF_COLS;
    /* 2 x 2 samples per feature cell: one per map cell at 0.25 m. */
    static const float sub[2] = { -0.125f, 0.125f };
    for (int r = 0; r < AF_ROWS; r++) {
        for (int c = 0; c < AF_COLS; c++) {
            float lx = -AF_BACK_M + (r + 0.5f) * AF_RES;
            float ly = (AF_COLS / 2 - c - 0.5f) * AF_RES;   /* column 0 is the left edge */
            int blocked = 0, unknown = 0, known = 0;
            float risk = 0.0f;
            for (int a = 0; a < 2; a++)
                for (int b = 0; b < 2; b++) {
                    float wx, wy;
                    af_to_world(rx, ry, yaw, lx + sub[a], ly + sub[b], &wx, &wy);
                    int i = em_index(m, wx, wy);
                    if (i < 0) { blocked++; continue; }
                    uint8_t k = m->cls[i];
                    if (k == EM_UNKNOWN) { unknown++; continue; }
                    if (k == EM_OBSTACLE || k == EM_STEEP) { blocked++; continue; }
                    tv_cell_t t = tv_cell(m, i);
                    if (t.lethal) { blocked++; continue; }
                    risk += fminf(t.risk, 1.0f);
                    known++;
                }
            out[r * AF_COLS + c] = blocked * 0.25f;
            out[plane + r * AF_COLS + c] = unknown * 0.25f;
            out[2 * plane + r * AF_COLS + c] = known ? risk / (float)known : 0.0f;
        }
    }
    float dx = gx - rx, dy = gy - ry, c = cosf(yaw), s = sinf(yaw);
    float lx = c * dx + s * dy, ly = -s * dx + c * dy, d = hypotf(lx, ly);
    float *g = out + AF_NCH * plane;
    g[0] = d > 1e-3f ? lx / d : 1.0f;
    g[1] = d > 1e-3f ? ly / d : 0.0f;
    g[2] = fminf(d, 20.0f) / 20.0f;
    g[3] = d < AF_NWP * AF_WP_STEP ? 1.0f : 0.0f;
}

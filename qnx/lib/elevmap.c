#include "elevmap.h"

#include <math.h>
#include <string.h>

#define RAD2DEG 57.29577951308232f

void em_init(elevmap_t *m, float world_size_m)
{
    memset(m, 0, sizeof *m);
    m->n = EM_N;
    m->cell_m = world_size_m / (float)EM_N;
    m->x0 = -0.5f * world_size_m;
    m->y0 = -0.5f * world_size_m;
}

int em_index(const elevmap_t *m, float x, float y)
{
    float fx = (x - m->x0) / m->cell_m;
    float fy = (y - m->y0) / m->cell_m;
    if (!(fx >= 0.0f && fy >= 0.0f && fx < (float)EM_N && fy < (float)EM_N))
        return -1; /* also rejects NaN */
    return (int)fy * EM_N + (int)fx;
}

uint8_t em_class_at(const elevmap_t *m, float x, float y)
{
    int i = em_index(m, x, y);
    return i < 0 ? EM_OBSTACLE : m->cls[i];
}

uint32_t em_insert(elevmap_t *m, const float *xyz, uint32_t n, em_box_t *touched)
{
    return em_insert_labelled(m, xyz, NULL, NULL, n, touched);
}

static void vote(elevmap_t *m, int i, uint8_t t, uint8_t c)
{
    if (t == EM_MAT_UNKNOWN || t >= EM_MAT_N)
        return;
    uint16_t *w = m->mat_w[i];
    unsigned add = 1u + c / 32u;                 /* 1..8: confident labels count more */
    if (w[t] + add > 60000u)
        for (int k = 0; k < EM_MAT_N; k++)       /* keep proportions, free headroom */
            w[k] /= 2;
    w[t] = (uint16_t)(w[t] + add);
    if (m->mat_n[i] < 60000u) {
        m->mat_n[i]++;
        m->mat_csum[i] += c;
    }
}

uint32_t em_insert_labelled(elevmap_t *m, const float *xyz, const uint8_t *mat,
                            const uint8_t *conf, uint32_t n, em_box_t *touched)
{
    em_box_t b = { EM_N, EM_N, -1, -1 };
    uint32_t used = 0;
    for (uint32_t k = 0; k < n; k++) {
        float x = xyz[3 * k], y = xyz[3 * k + 1], z = xyz[3 * k + 2];
        if (!isfinite(x) || !isfinite(y) || !isfinite(z) || fabsf(z) > 100.0f)
            continue;
        int i = em_index(m, x, y);
        if (i < 0)
            continue;
        if (m->hits[i] == 0) {
            m->z_min[i] = z;
            m->z_max[i] = z;
        } else {
            if (z < m->z_min[i]) m->z_min[i] = z;
            if (z > m->z_max[i]) m->z_max[i] = z;
        }
        if (m->hits[i] < UINT16_MAX) {
            m->hits[i]++;
            m->z_sum[i] += z;
        }
        if (mat)
            vote(m, i, mat[k], conf ? conf[k] : 128);
        int ix = i % EM_N, iy = i / EM_N;
        if (ix < b.x0) b.x0 = ix;
        if (iy < b.y0) b.y0 = iy;
        if (ix > b.x1) b.x1 = ix;
        if (iy > b.y1) b.y1 = iy;
        used++;
    }
    if (touched)
        *touched = b;
    return used;
}

static float mean_at(const elevmap_t *m, int i)
{
    return m->z_sum[i] / (float)m->hits[i];
}

/* Majority material and how sure we are: share of the winning votes times
 * the classifier's mean confidence. */
static void classify_material(elevmap_t *m, int i)
{
    const uint16_t *w = m->mat_w[i];
    uint32_t total = 0, best = 0;
    int bk = EM_MAT_UNKNOWN;
    for (int k = 1; k < EM_MAT_N; k++) {
        total += w[k];
        if (w[k] > best) { best = w[k]; bk = k; }
    }
    if (total == 0 || m->mat_n[i] == 0) {
        m->mat[i] = EM_MAT_UNKNOWN;
        m->mat_conf[i] = 0;
        return;
    }
    float share = (float)best / (float)total;
    float mean = (float)m->mat_csum[i] / (float)m->mat_n[i] / 255.0f;
    m->mat[i] = (uint8_t)bk;
    m->mat_conf[i] = (uint8_t)(255.0f * share * mean + 0.5f);
}

static uint8_t classify_cell(elevmap_t *m, int ix, int iy)
{
    int i = iy * EM_N + ix;
    classify_material(m, i);
    if (m->hits[i] == 0) {
        m->slope_deg[i] = 0.0f;
        return EM_UNKNOWN;
    }

    /* Fit a plane through this cell's mean height using its known neighbours. */
    float zi = mean_at(m, i);
    float sxx = 0, syy = 0, sxz = 0, syz = 0;
    float dxs[8], dys[8], dzs[8];
    int nn = 0;
    for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
            if (dx == 0 && dy == 0)
                continue;
            int jx = ix + dx, jy = iy + dy;
            if (jx < 0 || jy < 0 || jx >= EM_N || jy >= EM_N)
                continue;
            int j = jy * EM_N + jx;
            if (m->hits[j] == 0)
                continue;
            float ddx = dx * m->cell_m, ddy = dy * m->cell_m;
            float ddz = mean_at(m, j) - zi;
            sxx += ddx * ddx;
            syy += ddy * ddy;
            sxz += ddx * ddz;
            syz += ddy * ddz;
            dxs[nn] = ddx;
            dys[nn] = ddy;
            dzs[nn] = ddz;
            nn++;
        }
    }
    float gx = sxx > 0 ? sxz / sxx : 0.0f;
    float gy = syy > 0 ? syz / syy : 0.0f;
    float grad = sqrtf(gx * gx + gy * gy);
    float slope = atanf(grad) * RAD2DEG;
    m->slope_deg[i] = slope;

    /* Height spread inside the cell, minus what the slope alone explains. */
    float spread = (m->z_max[i] - m->z_min[i]) - grad * m->cell_m * 1.4142f;
    if (spread > EM_STEP_MAX_M)
        return EM_OBSTACLE;

    if (nn < 2)
        return EM_FREE; /* too few neighbours to judge slope or steps */

    /* A neighbour far off the plane means a step (rock edge, ledge). */
    for (int k = 0; k < nn; k++) {
        float resid = fabsf(dzs[k] - (gx * dxs[k] + gy * dys[k]));
        if (resid > EM_STEP_MAX_M)
            return EM_OBSTACLE;
    }
    if (slope > EM_SLOPE_MAX_DEG)
        return EM_STEEP;
    return EM_FREE;
}

void em_classify(elevmap_t *m, em_box_t b)
{
    if (b.x1 < b.x0 || b.y1 < b.y0)
        return;
    int x0 = b.x0 > 0 ? b.x0 - 1 : 0;
    int y0 = b.y0 > 0 ? b.y0 - 1 : 0;
    int x1 = b.x1 < EM_N - 1 ? b.x1 + 1 : EM_N - 1;
    int y1 = b.y1 < EM_N - 1 ? b.y1 + 1 : EM_N - 1;
    for (int iy = y0; iy <= y1; iy++)
        for (int ix = x0; ix <= x1; ix++)
            m->cls[iy * EM_N + ix] = classify_cell(m, ix, iy);
}

void em_tile(const elevmap_t *m, float cx, float cy, int w, int h,
             uint8_t *out, float *ox, float *oy)
{
    int cix = (int)floorf((cx - m->x0) / m->cell_m);
    int ciy = (int)floorf((cy - m->y0) / m->cell_m);
    int sx = cix - w / 2, sy = ciy - h / 2;
    for (int r = 0; r < h; r++) {
        for (int c = 0; c < w; c++) {
            int ix = sx + c, iy = sy + r;
            out[r * w + c] = (ix < 0 || iy < 0 || ix >= EM_N || iy >= EM_N)
                ? EM_UNKNOWN : m->cls[iy * EM_N + ix];
        }
    }
    *ox = m->x0 + sx * m->cell_m;
    *oy = m->y0 + sy * m->cell_m;
}

void em_stats(const elevmap_t *m, uint32_t *known, uint32_t *obstacle, uint32_t *steep)
{
    uint32_t k = 0, o = 0, s = 0;
    for (int i = 0; i < EM_N * EM_N; i++) {
        k += m->cls[i] != EM_UNKNOWN;
        o += m->cls[i] == EM_OBSTACLE;
        s += m->cls[i] == EM_STEEP;
    }
    *known = k;
    *obstacle = o;
    *steep = s;
}

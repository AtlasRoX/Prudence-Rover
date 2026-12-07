#include "trav.h"

#include <math.h>

static const char *MAT_NAMES[EM_MAT_N] = { "UNKNOWN", "BEDROCK", "SOIL", "SAND", "GRAVEL", "ROCK" };

const char *tv_mat_name(uint8_t mat)
{
    return mat < EM_MAT_N ? MAT_NAMES[mat] : "?";
}

float tv_slip(uint8_t mat, float slope_deg)
{
    float s = slope_deg > 0.0f ? slope_deg : 0.0f, slip;
    switch (mat) {
    case EM_MAT_BEDROCK:
    case EM_MAT_ROCK:
        slip = 0.03f + 0.006f * s;
        break;
    case EM_MAT_SOIL:
        slip = 0.06f + 0.02f * fmaxf(s - 5.0f, 0.0f);
        break;
    case EM_MAT_GRAVEL:
        slip = 0.11f + 0.02f * fmaxf(s - 5.0f, 0.0f);
        break;
    default: /* sand, and anything we are not sure of */
        slip = 0.12f + 0.004f * s * s;
        break;
    }
    return slip > 1.0f ? 1.0f : slip;
}

float tv_tilt_limit(uint8_t mat)
{
    switch (mat) {
    case EM_MAT_BEDROCK:
    case EM_MAT_ROCK:   return 25.0f;
    case EM_MAT_SOIL:   return 20.0f;
    case EM_MAT_GRAVEL: return 20.0f;
    default:            return 15.0f; /* sand; slip limits it well before this */
    }
}

static tv_cell_t cell_of(uint8_t mat, uint8_t conf, float slope_deg, int known)
{
    tv_cell_t c;
    c.conf = conf / 255.0f;
    c.mat = mat;
    c.slope_deg = slope_deg;
    if (c.mat == EM_MAT_UNKNOWN) {
        c.mat = EM_MAT_SAND;                  /* no idea what it is: assume the worst soil */
        c.conf = 0.0f;
    }
    c.tilt_limit = tv_tilt_limit(c.mat);
    c.slip = tv_slip(c.mat, c.slope_deg);
    if (c.conf < TV_CONF_MIN && c.mat != EM_MAT_SAND) {
        /* Unsure label: the classifier's mistakes are mostly sand taken for
         * something firmer, so plan with the expected slip given a chance
         * p = (1 - conf) / 2 that it is sand, and the stricter tilt limit
         * of the two. Treating every unsure cell as sand would forbid most
         * of what the cameras see beyond ~9 m; the slip monitor is the
         * backstop for sand the classifier missed altogether. */
        float p = 0.5f * (1.0f - c.conf);
        c.slip += p * (tv_slip(EM_MAT_SAND, c.slope_deg) - c.slip);
        float lim_sand = tv_tilt_limit(EM_MAT_SAND);
        c.tilt_limit += p * (lim_sand - c.tilt_limit);
    }
    c.lethal = known && (c.slope_deg > c.tilt_limit || c.slip > TV_SLIP_PLAN_MAX);

    c.v_cap = 0.8f;                                  /* firm, known ground: rover limit */
    if (c.mat == EM_MAT_SAND) c.v_cap = 0.35f;
    if (c.mat == EM_MAT_GRAVEL) c.v_cap = 0.30f;      /* sharp rocks: drive gently */
    if (c.conf < TV_CONF_MIN) c.v_cap = fminf(c.v_cap, TV_V_UNSURE);
    if (c.slope_deg > 0.6f * c.tilt_limit) c.v_cap = fminf(c.v_cap, 0.40f);

    c.risk = 0.5f * c.slip / TV_SLIP_PLAN_MAX
           + 0.3f * (1.0f - c.conf)
           + 0.3f * c.slope_deg / c.tilt_limit
           + (c.mat == EM_MAT_GRAVEL ? 0.3f : 0.0f);
    if (c.lethal && c.risk < 1.0f)
        c.risk = 1.0f;
    return c;
}

float tv_body_slope(const elevmap_t *m, int i)
{
    if (m->hits[i] == 0 || m->cell_m <= 0.0f)
        return m->slope_deg[i];
    int ix = i % EM_N, iy = i / EM_N;
    int r = (int)(TV_BODY_R_M / m->cell_m + 0.5f);
    float zi = m->z_sum[i] / (float)m->hits[i];
    float n = 0, sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0;
    for (int dy = -r; dy <= r; dy++) {
        int jy = iy + dy;
        if (jy < 0 || jy >= EM_N)
            continue;
        for (int dx = -r; dx <= r; dx++) {
            int jx = ix + dx;
            if (jx < 0 || jx >= EM_N)
                continue;
            int j = jy * EM_N + jx;
            if (m->hits[j] == 0 || m->cls[j] == EM_OBSTACLE)
                continue;
            float x = (float)dx * m->cell_m, y = (float)dy * m->cell_m;
            float z = m->z_sum[j] / (float)m->hits[j] - zi;
            n += 1; sx += x; sy += y; sz += z;
            sxx += x * x; syy += y * y; sxy += x * y;
            sxz += x * z; syz += y * z;
        }
    }
    if (n < 9)
        return m->slope_deg[i];
    /* Least-squares plane z = a + gx x + gy y over the mapped cells. */
    float cxx = sxx - sx * sx / n, cyy = syy - sy * sy / n, cxy = sxy - sx * sy / n;
    float cxz = sxz - sx * sz / n, cyz = syz - sy * sz / n;
    float det = cxx * cyy - cxy * cxy;
    if (det <= 1e-9f)
        return m->slope_deg[i];
    float gx = (cxz * cyy - cyz * cxy) / det;
    float gy = (cyz * cxx - cxz * cxy) / det;
    float body = atanf(sqrtf(gx * gx + gy * gy)) * 57.29578f;
    /* Never steeper than the cell's own slope: a ridge or a rock edge under
     * the body is the map's and the belly check's business, not a tilt. */
    return body < m->slope_deg[i] ? body : m->slope_deg[i];
}

tv_cell_t tv_cell(const elevmap_t *m, int i)
{
    float slope = m->cls[i] != EM_UNKNOWN ? tv_body_slope(m, i) : m->slope_deg[i];
    return cell_of(m->mat[i], m->mat_conf[i], slope, m->cls[i] != EM_UNKNOWN);
}

float tv_prior_cost(uint8_t mat, float slope_deg)
{
#ifdef TV_PRIOR_SLOPE_SCALE
    slope_deg *= TV_PRIOR_SLOPE_SCALE;
#endif
    tv_cell_t c = cell_of(mat, TV_PRIOR_CONF, slope_deg, 0);
    if (c.slope_deg > c.tilt_limit || c.slip > TV_SLIP_PLAN_MAX)
        return TV_PRIOR_BLOCK;
    return 1.0f + 4.0f * fminf(c.risk, 1.0f);
}

void tv_prior_apply(elevmap_t *m, const uint8_t *cls, float *cost,
                    const uint8_t *pmat, const float *pslope)
{
    for (int i = 0; i < EM_N * EM_N; i++) {
        uint8_t o = pmat[i];
        if (cls[i] != EM_UNKNOWN || o == EM_MAT_UNKNOWN || o >= EM_MAT_N)
            continue;
        m->mat[i] = o;
        m->mat_conf[i] = TV_PRIOR_CONF;
        m->slope_deg[i] = pslope[i];
        cost[i] = tv_prior_cost(o, pslope[i]);
    }
}

void tv_costmap(const elevmap_t *m, uint8_t *cls, float *cost)
{
    for (int i = 0; i < EM_N * EM_N; i++) {
        cost[i] = 1.0f;
        if (cls[i] != EM_FREE)
            continue;
        tv_cell_t c = tv_cell(m, i);
        if (c.lethal) {
            cls[i] = EM_STEEP;
            continue;
        }
        cost[i] = 1.0f + 4.0f * c.risk;
    }
}

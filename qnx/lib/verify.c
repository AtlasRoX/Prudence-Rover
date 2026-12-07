#include "verify.h"

#include <math.h>
#include <stddef.h>

#include "trav.h"

#define SAMPLE_M 0.1f
#define RAD2DEG  57.29577951308232f
#define NEAR_FLOOR_MARGIN_M 0.08f /* hard floor: body_r_m + this, even near the start */
#define NEAR_ESCAPE_M       0.5f  /* from below the floor, get back to it within this */
#define TERRAIN_FREE_M      0.6f  /* tilt/slip checks start this far along the path */

static const char *NAMES[VF_REASON_COUNT] = {
    "OK", "MALFORMED", "START FAR", "SEGMENT LONG", "TOO LONG", "OUTSIDE MAP",
    "CLEARANCE", "UNKNOWN TERRAIN", "TILT", "CURVATURE", "SPEED", "ACCEL", "LATERAL ACCEL",
    "SLIP", "KEEP-OUT ZONE", "TERRAIN SPEED", "BELLY"
};

const char *vf_reason_name(int r)
{
    return (r >= 0 && r < VF_REASON_COUNT) ? NAMES[r] : "?";
}

vf_limits_t vf_default_limits(void)
{
    vf_limits_t L = {
        .lethal_r_m = 0.75f, .body_r_m = 0.62f,
        .dead_zone_m = 0.9f, .known_horizon_m = 5.0f,  /* Hazcams see from ~0.6 m */
        .max_tilt_deg = 25.0f, .max_curv = 3.5f,
        .v_max = 0.8f, .a_max = 0.8f, .a_lat_max = 0.6f,
        .max_len_m = 40.0f, .max_start_off_m = 1.0f,
        .max_seg_m = 2.0f, .min_seg_m = 0.05f,
        .belly_h_m = 0.48f, .belly_margin_m = 0.10f,   /* rocker-bogie: 0.48 m under the body */
    };
    return L;
}

static int is_blocking(uint8_t c)
{
    return c == EM_OBSTACLE || c == EM_STEEP;
}

/* An unknown cell is part of an unseen area unless at least 5 of its 8
 * neighbours were seen. A lone hole between scan rays (0.25 m) cannot hide
 * a rock: rocks are wider than a cell and would show in the neighbours;
 * anything smaller is a pebble the wheels climb. */
static int unseen_area(const elevmap_t *m, int idx)
{
    int ix = idx % EM_N, iy = idx / EM_N, seen = 0;
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
            int x = ix + dx, y = iy + dy;
            if ((dx || dy) && x >= 0 && y >= 0 && x < EM_N && y < EM_N &&
                m->cls[y * EM_N + x] != EM_UNKNOWN)
                seen++;
        }
    return seen < 5;
}

/* Unseen area anywhere under the rover's body centred at (x, y)? Clearance
 * only counts cells known to be blocked, so an unseen rock beside the path
 * would otherwise go unnoticed. Cells in the blind zone around the rover
 * (rx, ry) are skipped, as on the path itself. */
static int footprint_unseen(const elevmap_t *m, float x, float y, float r, float rx, float ry, float blind)
{
    float fx = (x - m->x0) / m->cell_m, fy = (y - m->y0) / m->cell_m;
    int cx = (int)floorf(fx), cy = (int)floorf(fy), k = (int)ceilf(r / m->cell_m);
    for (int jy = cy - k; jy <= cy + k; jy++)
        for (int jx = cx - k; jx <= cx + k; jx++) {
            if (jx < 0 || jy < 0 || jx >= EM_N || jy >= EM_N)
                return 1;
            float dx = (jx + 0.5f) * m->cell_m + m->x0 - x, dy = (jy + 0.5f) * m->cell_m + m->y0 - y;
            if (dx * dx + dy * dy > r * r)
                continue;
            float bx = dx + x - rx, by = dy + y - ry;   /* cell centre from the rover */
            if (bx * bx + by * by <= blind * blind)
                continue;
            int idx = jy * EM_N + jx;
            if (m->cls[idx] == EM_UNKNOWN && unseen_area(m, idx))
                return 1;
        }
    return 0;
}

float vf_clearance(const elevmap_t *m, float x, float y, float cap)
{
    float fx = (x - m->x0) / m->cell_m, fy = (y - m->y0) / m->cell_m;
    if (!(fx >= 0 && fy >= 0 && fx < EM_N && fy < EM_N))
        return 0.0f;
    int cx = (int)fx, cy = (int)fy;
    int r = (int)ceilf(cap / m->cell_m) + 1;
    float best = cap;
    for (int jy = cy - r; jy <= cy + r; jy++) {
        if (jy < 0 || jy >= EM_N)
            continue;
        for (int jx = cx - r; jx <= cx + r; jx++) {
            if (jx < 0 || jx >= EM_N || !is_blocking(m->cls[jy * EM_N + jx]))
                continue;
            /* Distance to the nearest point of the cell square. */
            float x0 = m->x0 + jx * m->cell_m, y0 = m->y0 + jy * m->cell_m;
            float dx = fmaxf(fmaxf(x0 - x, 0.0f), x - (x0 + m->cell_m));
            float dy = fmaxf(fmaxf(y0 - y, 0.0f), y - (y0 + m->cell_m));
            float d = sqrtf(dx * dx + dy * dy);
            if (d < best)
                best = d;
        }
    }
    return best;
}

/* High-centring: a rocker-bogie keeps its body BELLY_H above the plane its
 * wheels stand on. Every rock in the obstacle layer is already one the
 * wheels cannot climb; what that layer misses is ground that is fine for
 * each wheel but too high between them: a ridge or a mound the rover
 * straddles, a climbable rock in a dip. Fit the wheel plane to the mean
 * heights under the six wheels, then compare the highest point under the
 * chassis with it. Returns the ground's rise into the margin above the
 * plane (m), or a negative value; unknown cells are skipped, and fewer than
 * four known wheel cells means no check (nothing to fit). */
#define BELLY_WHEEL_X 0.45f   /* front/rear wheels from the centre */
#define BELLY_WHEEL_Y 0.48f
#define BELLY_BODY_X  0.55f   /* chassis footprint, half sizes */
#define BELLY_BODY_Y  0.36f
static float belly_rise(const elevmap_t *m, float x, float y, float hdg, float belly_h, float *ground)
{
    float c = cosf(hdg), s = sinf(hdg);
    /* Least squares z = a + b u + d v over the wheels (u forward, v left). */
    double S = 0, Su = 0, Sv = 0, Suu = 0, Svv = 0, Suv = 0, Sz = 0, Suz = 0, Svz = 0;
    int nw = 0;
    for (int i = -1; i <= 1; i++)
        for (int j = -1; j <= 1; j += 2) {
            float u = i * BELLY_WHEEL_X, v = j * BELLY_WHEEL_Y;
            int idx = em_index(m, x + u * c - v * s, y + u * s + v * c);
            if (idx < 0 || m->cls[idx] == EM_UNKNOWN || m->hits[idx] == 0)
                continue;
            double z = m->z_sum[idx] / (double)m->hits[idx];
            S += 1; Su += u; Sv += v; Suu += u * u; Svv += v * v; Suv += u * v;
            Sz += z; Suz += u * z; Svz += v * z;
            nw++;
        }
    if (nw < 4)
        return -1.0f;
    /* Solve the 3x3 normal equations (Cramer). */
    double A[3][3] = { { S, Su, Sv }, { Su, Suu, Suv }, { Sv, Suv, Svv } }, B[3] = { Sz, Suz, Svz };
    double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
                 A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
                 A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    if (fabs(det) < 1e-9)
        return -1.0f;
    double sol[3];
    for (int k = 0; k < 3; k++) {
        double M[3][3];
        for (int r = 0; r < 3; r++)
            for (int q = 0; q < 3; q++)
                M[r][q] = q == k ? B[r] : A[r][q];
        sol[k] = (M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) -
                  M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
                  M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0])) / det;
    }
    float worst = -1e9f;
    for (int i = -1; i <= 1; i++)
        for (int j = -1; j <= 1; j++) {
            float u = i * BELLY_BODY_X, v = j * BELLY_BODY_Y;
            int idx = em_index(m, x + u * c - v * s, y + u * s + v * c);
            if (idx < 0 || m->cls[idx] == EM_UNKNOWN || m->hits[idx] == 0)
                continue;
            float plane = (float)(sol[0] + sol[1] * u + sol[2] * v);
            float rise = m->z_max[idx] - (plane + belly_h);
            if (rise > worst) {
                worst = rise;
                if (ground) *ground = m->z_max[idx] - plane;
            }
        }
    return worst;
}

static float seg_len(const vf_pt_t *a, const vf_pt_t *b)
{
    return hypotf(b->x - a->x, b->y - a->y);
}

static float wrapf(float a)
{
    while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

/* Curvature at interior point i: heading change over the mean segment length. */
static float curvature_at(const vf_pt_t *p, int i)
{
    float h0 = atan2f(p[i].y - p[i - 1].y, p[i].x - p[i - 1].x);
    float h1 = atan2f(p[i + 1].y - p[i].y, p[i + 1].x - p[i].x);
    float l = 0.5f * (seg_len(&p[i - 1], &p[i]) + seg_len(&p[i], &p[i + 1]));
    return fabsf(wrapf(h1 - h0)) / l;
}

static vf_result_t fail(int reason, float value, float limit, float at, float minc)
{
    vf_result_t r = { reason, value, limit, at, minc };
    return r;
}

vf_result_t vf_check(const vf_limits_t *L, const elevmap_t *m, const vf_pt_t *p, int n,
                     float rx, float ry)
{
    float cap = L->lethal_r_m + 0.5f;

    /* Shape (Z3 at the trajectory level). */
    if (n < 2 || n > VF_MAX_PTS)
        return fail(VF_MALFORMED, (float)n, VF_MAX_PTS, 0, 0);
    for (int i = 0; i < n; i++)
        if (!isfinite(p[i].x) || !isfinite(p[i].y) || !isfinite(p[i].v) || p[i].v < 0.0f)
            return fail(VF_MALFORMED, (float)i, 0, 0, 0);
    float off = hypotf(p[0].x - rx, p[0].y - ry);
    if (off > L->max_start_off_m)
        return fail(VF_START_FAR, off, L->max_start_off_m, 0, 0);
    float total = 0.0f;
    for (int i = 0; i + 1 < n; i++) {
        float l = seg_len(&p[i], &p[i + 1]);
        if (l < L->min_seg_m)
            return fail(VF_MALFORMED, l, L->min_seg_m, total, 0);
        if (l > L->max_seg_m)
            return fail(VF_SEGMENT_LONG, l, L->max_seg_m, total, 0);
        total += l;
    }
    if (total > L->max_len_m)
        return fail(VF_TOO_LONG, total, L->max_len_m, 0, 0);

    /* Dynamics. */
    for (int i = 0; i < n; i++)
        if (p[i].v > L->v_max)
            return fail(VF_SPEED, p[i].v, L->v_max, 0, 0);
    for (int i = 0; i + 1 < n; i++) {
        float a = fabsf(p[i + 1].v * p[i + 1].v - p[i].v * p[i].v) / (2.0f * seg_len(&p[i], &p[i + 1]));
        if (a > L->a_max + 1e-4f)
            return fail(VF_ACCEL, a, L->a_max, 0, 0);
    }
    for (int i = 1; i + 1 < n; i++) {
        float k = curvature_at(p, i);
        if (k > L->max_curv)
            return fail(VF_CURVATURE, k, L->max_curv, 0, 0);
        if (p[i].v * p[i].v * k > L->a_lat_max + 1e-4f)
            return fail(VF_LAT_ACCEL, p[i].v * p[i].v * k, L->a_lat_max, 0, 0);
    }

    /* Terrain, sampled along the whole path. Unknown cells count only as part
     * of an unseen area (see unseen_area()). Near the start the path may not
     * be required to get clearer than the rover already is. */
    float c_start = vf_clearance(m, rx, ry, cap);
    float minc = cap, s = 0.0f, last_fp = -1.0f, last_belly = -1.0f;
    for (int i = 0; i + 1 < n; i++) {
        float l = seg_len(&p[i], &p[i + 1]);
        int steps = (int)ceilf(l / SAMPLE_M);
        for (int k = (i == 0 ? 0 : 1); k <= steps; k++) {
            float t = (float)k / (float)steps;
            float x = p[i].x + t * (p[i + 1].x - p[i].x);
            float y = p[i].y + t * (p[i + 1].y - p[i].y);
            float at = s + t * l;
            int idx = em_index(m, x, y);
            if (idx < 0)
                return fail(VF_OUTSIDE, at, 0, at, minc);
            float c = vf_clearance(m, x, y, cap);
            if (c < minc)
                minc = c;
            float need = L->lethal_r_m;
            if (at <= 1.5f && c_start - 0.02f < need) {
                /* The rover is already inside the lethal ring (tracking
                 * error, or the map moved the obstacle closer). The path may
                 * start that close, but must not let the rover creep closer
                 * replan after replan: never below a hard floor, and from
                 * below the floor it must get back to the floor within
                 * NEAR_ESCAPE_M. */
                float floor_m = L->body_r_m + NEAR_FLOOR_MARGIN_M;
                if (c_start - 0.02f >= floor_m)
                    need = c_start - 0.02f;
                else if (at <= NEAR_ESCAPE_M)
                    need = fminf(c_start, floor_m) - 0.01f;
                else
                    need = floor_m;
            }
            if (c < need)
                return fail(VF_CLEARANCE, c, need, at, minc);
            uint8_t cls = m->cls[idx];
            if (L->keepout && L->keepout[idx])
                return fail(VF_KEEPOUT, at, 0, at, minc);
            int in_window = at > L->dead_zone_m && at <= L->known_horizon_m;
            if (in_window && at - last_fp >= 0.25f) {
                last_fp = at;
                if (footprint_unseen(m, x, y, L->body_r_m, rx, ry, L->dead_zone_m))
                    return fail(VF_UNKNOWN, at, L->known_horizon_m, at, minc);
            }
            /* Belly: wherever heights are known beyond the blind zone. */
            if (L->belly_h_m > 0.0f && at > L->dead_zone_m && at - last_belly >= 0.25f) {
                last_belly = at;
                float lim = L->belly_h_m - L->belly_margin_m, ground = 0.0f;
                float hdg = atan2f(p[i + 1].y - p[i].y, p[i + 1].x - p[i].x);
                if (belly_rise(m, x, y, hdg, lim, &ground) > 0.0f)
                    return fail(VF_BELLY, ground, lim, at, minc);
            }
            if (cls == EM_UNKNOWN) {
                if (in_window && unseen_area(m, idx))
                    return fail(VF_UNKNOWN, at, L->known_horizon_m, at, minc);
            } else {
                /* Terrain: tilt and slip limits of this material (unknown or
                 * unsure type counts as sand), and its speed cap. Within the
                 * first TERRAIN_FREE_M the rover is already standing there. */
                tv_cell_t tc = tv_cell(m, idx);
                float lim = fminf(tc.tilt_limit, L->max_tilt_deg);
                if (at > TERRAIN_FREE_M && tc.slope_deg > lim)
                    return fail(VF_TILT, tc.slope_deg, lim, at, minc);
                if (at > TERRAIN_FREE_M && tc.slip > TV_SLIP_PLAN_MAX)
                    return fail(VF_SLIP, tc.slip, TV_SLIP_PLAN_MAX, at, minc);
                float v = p[i].v + t * (p[i + 1].v - p[i].v);
                if (v > tc.v_cap + 0.02f)
                    return fail(VF_TERRAIN_SPEED, v, tc.v_cap, at, minc);
            }
        }
        s += l;
    }
    return fail(VF_OK, 0, 0, s, minc);
}

float vf_first_violation(const vf_limits_t *L, const elevmap_t *m, const vf_pt_t *p, int n,
                         int from, float rx, float ry, float horizon_m)
{
    if (n < 1)
        return -1.0f;
    if (from < 0) from = 0;
    if (from > n - 1) from = n - 1;
    float s = 0.0f, px = rx, py = ry;
    for (int i = from + 1; i <= n; i++) {
        /* First leg: rover to p[from+1]; the last leg ends at p[n-1]. */
        float qx = i < n ? p[i].x : p[n - 1].x, qy = i < n ? p[i].y : p[n - 1].y;
        float l = hypotf(qx - px, qy - py);
        int steps = (int)ceilf(l / SAMPLE_M);
        for (int k = 1; k <= steps; k++) {
            float t = (float)k / (float)steps;
            float x = px + t * (qx - px), y = py + t * (qy - py);
            float at = s + t * l;
            if (at > horizon_m)
                return -1.0f;
            if (vf_clearance(m, x, y, L->body_r_m + 0.1f) < L->body_r_m)
                return at;
        }
        s += l;
        px = qx;
        py = qy;
        if (i == n)
            break;
    }
    return -1.0f;
}

void vf_speed_profile(const vf_limits_t *L, vf_pt_t *p, int n, float v_cruise, float v_end)
{
    vf_speed_profile_map(L, NULL, p, n, v_cruise, v_end);
}

/* Lowest terrain speed cap along segment a-b (sampled like vf_check). */
static float seg_cap(const elevmap_t *m, const vf_pt_t *a, const vf_pt_t *b)
{
    float cap = 1e9f, l = seg_len(a, b);
    int steps = (int)ceilf(l / SAMPLE_M);
    for (int k = 0; k <= steps; k++) {
        float t = steps ? (float)k / (float)steps : 0.0f;
        int idx = em_index(m, a->x + t * (b->x - a->x), a->y + t * (b->y - a->y));
        if (idx >= 0 && m->cls[idx] != EM_UNKNOWN)
            cap = fminf(cap, tv_cell(m, idx).v_cap);
        else
            cap = fminf(cap, TV_V_UNSURE); /* not seen yet: by the time the rover
                                              gets there it may be sand */
    }
    return cap;
}

void vf_speed_profile_map(const vf_limits_t *L, const elevmap_t *m, vf_pt_t *p, int n,
                          float v_cruise, float v_end)
{
    if (n <= 0)
        return;
    for (int i = 0; i < n; i++) {
        float v = fminf(v_cruise, L->v_max);
        if (i > 0 && i + 1 < n) {
            float k = curvature_at(p, i);
            if (k > 1e-3f)
                v = fminf(v, sqrtf(L->a_lat_max / k));
        }
        if (m) {
            /* Both neighbouring segments: speed is interpolated between points. */
            if (i > 0) v = fminf(v, seg_cap(m, &p[i - 1], &p[i]));
            if (i + 1 < n) v = fminf(v, seg_cap(m, &p[i], &p[i + 1]));
        }
        p[i].v = v;
    }
    p[n - 1].v = fminf(p[n - 1].v, v_end);
    /* Backward pass (can brake in time), then forward pass (can speed up in time).
     * The 0.98 factor keeps clear of the checker's limit after float rounding. */
    float a = 0.98f * L->a_max;
    for (int i = n - 2; i >= 0; i--) {
        float vmax = sqrtf(p[i + 1].v * p[i + 1].v + 2.0f * a * seg_len(&p[i], &p[i + 1]));
        if (p[i].v > vmax) p[i].v = vmax;
    }
    for (int i = 1; i < n; i++) {
        float vmax = sqrtf(p[i - 1].v * p[i - 1].v + 2.0f * a * seg_len(&p[i - 1], &p[i]));
        if (p[i].v > vmax) p[i].v = vmax;
    }
}

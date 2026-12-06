#include "pursuit.h"

#include <math.h>

static float dist(float ax, float ay, float bx, float by)
{
    return hypotf(bx - ax, by - ay);
}

static float wrap(float a)
{
    while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

pp_out_t pp_step(const pp_params_t *p, const as_pt_t *path, int n, int *progress,
                 float x, float y, float yaw)
{
    pp_out_t o = { 0.0f, 0.0f, 1, 0, 0.0f };
    if (n <= 0)
        return o;

    o.goal_dist = dist(x, y, path[n - 1].x, path[n - 1].y);
    if (o.goal_dist < p->goal_tol_m) {
        o.target = n - 1;
        return o;
    }
    o.done = 0;

    /* Advance past waypoints we are already closer to the next of. */
    int i = *progress < 0 ? 0 : *progress;
    while (i < n - 1 && dist(x, y, path[i + 1].x, path[i + 1].y) <= dist(x, y, path[i].x, path[i].y))
        i++;
    *progress = i;

    /* Carrot: first waypoint at least one lookahead away. */
    int t = i;
    while (t < n - 1 && dist(x, y, path[t].x, path[t].y) < p->lookahead_m)
        t++;
    o.target = t;

    float tx = path[t].x, ty = path[t].y;
    float d = dist(x, y, tx, ty);
    float alpha = wrap(atan2f(ty - y, tx - x) - yaw);

    if (fabsf(alpha) > p->turn_in_place) {
        o.v = 0.0f;
        o.omega = (alpha > 0 ? 1.0f : -1.0f) * 0.6f * p->w_max;
        return o;
    }

    float v = p->v_max * (1.0f - fminf(0.7f, fabsf(alpha) / 1.2f));
    v = fminf(v, 0.15f + 0.5f * o.goal_dist); /* slow down near the goal */
    float k = 2.0f * sinf(alpha) / fmaxf(d, 0.3f);
    o.v = v;
    o.omega = clampf(v * k, -p->w_max, p->w_max);
    return o;
}

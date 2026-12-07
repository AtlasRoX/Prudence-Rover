#include "energy.h"

#include <math.h>

#include "elevmap.h"
#include "trav.h"

#define DEG2RAD 0.017453292519943295f
#define STEP_H  0.1f     /* forecast step: 6 minutes */

float en_crr(uint8_t mat)
{
    switch (mat) {
    case EM_MAT_BEDROCK: return 0.04f;
    case EM_MAT_SOIL:    return 0.08f;
    case EM_MAT_GRAVEL:  return 0.10f;
    case EM_MAT_ROCK:    return 0.10f;
    case EM_MAT_SAND:    return 0.15f;
    default:             return 0.15f;   /* unknown: assume the worst (sand) */
    }
}

float en_drive_wh(uint8_t mat, float grade, float slip, float ds, float v, float p_awake_w)
{
    if (!(ds > 0.0f))
        return 0.0f;
    if (!(slip >= 0.0f)) slip = 0.0f;
    if (slip > 0.95f) slip = 0.95f;
    if (!(v > 0.02f)) v = 0.02f;
    float g = grade > 0.0f ? grade : 0.0f;
    float j = EN_MASS_KG * EN_G_MARS * (en_crr(mat) + g) * ds / EN_MOTOR_EFF / (1.0f - slip);
    j += p_awake_w * ds / v;
    return j / 3600.0f;
}

void en_costmap(const elevmap_t *m, const uint8_t *cls, float *cost, float p_awake_w)
{
    float ref = en_drive_wh(EM_MAT_BEDROCK, 0.0f, tv_slip(EM_MAT_BEDROCK, 0.0f), 1.0f, 0.6f, p_awake_w);
    float soil = en_drive_wh(EM_MAT_SOIL, 0.0f, tv_slip(EM_MAT_SOIL, 0.0f), 1.0f, 0.6f, p_awake_w) / ref;
    for (int i = 0; i < EM_N * EM_N; i++) {
        float e;
        if (cls[i] == EM_UNKNOWN && m->mat[i] == EM_MAT_UNKNOWN) {
            e = soil;
        } else if (cls[i] == EM_FREE || cls[i] == EM_UNKNOWN) {   /* unknown: type from orbit */
            tv_cell_t c = tv_cell(m, i);
            e = en_drive_wh(c.mat, 0.0f, c.slip, 1.0f, fminf(c.v_cap, 0.6f), p_awake_w) / ref;
        } else {
            continue;
        }
        cost[i] *= e > 1.0f ? e : 1.0f;
    }
}

float en_sun_elev_deg(float sol_hour)
{
    float h = (sol_hour - 12.0f) * 15.0f * DEG2RAD;
    float s = cosf(EN_LAT_DEG * DEG2RAD) * cosf(h);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    return asinf(s) / DEG2RAD;
}

static float sin_elev(float sol_hour)
{
    return sinf(en_sun_elev_deg(sol_hour) * DEG2RAD);
}

en_forecast_t en_forecast(const en_state_t *s, float drive_wh)
{
    en_forecast_t f = { 0 };
    float cap = s->cap_wh > 1.0f ? s->cap_wh : 1.0f;
    float floor_wh = EN_SOC_FLOOR * cap;
    f.reserve_wh = EN_RESERVE_FRAC * cap;

    /* Panel output per unit sin(elevation): measured, so it includes dust on
     * the panels and in the air. With the sun too low to measure it, use the
     * caller's last estimate, or assume no sun at all. */
    f.k_solar_w = s->k_solar_w;
    float se = sin_elev(s->sol_hour);
    if (f.k_solar_w <= 0.0f && se > sinf(EN_SUN_MIN_DEG * DEG2RAD) && s->solar_w > 0.0f)
        f.k_solar_w = s->solar_w / se;

    float h = s->sol_hour, wh = s->battery_wh - (drive_wh > 0.0f ? drive_wh : 0.0f);
    if (wh > cap) wh = cap;
    float margin0 = wh - floor_wh;        /* the drive itself must not cross the floor */
    f.min_wh = wh;
    f.sunset_wh = wh;
    int dark = en_sun_elev_deg(h) < 0.0f, seen_dark = dark;
    for (float t = 0.0f; t < 30.0f; t += STEP_H) {
        float sun = sin_elev(h);
        float solar = sun > 0.0f ? f.k_solar_w * sun : 0.0f;
        wh += (solar - s->p_nap_w) * STEP_H;
        if (wh > cap) wh = cap;
        if (wh < 0.0f) wh = 0.0f;
        if (wh < f.min_wh) f.min_wh = wh;
        float m = wh - floor_wh;
        if (m < margin0) margin0 = m;
        h += STEP_H;
        if (h >= 24.0f) h -= 24.0f;
        int now_dark = en_sun_elev_deg(h) < 0.0f;
        if (now_dark && !dark)
            f.sunset_wh = wh;
        if (now_dark)
            f.night_h += STEP_H;
        if (now_dark) seen_dark = 1;
        dark = now_dark;
        if (seen_dark && !now_dark)
            break;                         /* sunrise */
    }
    f.sunrise_wh = wh;
    f.ok = f.min_wh >= floor_wh && f.sunrise_wh >= f.reserve_wh;
    /* What could still be spent today: the smaller of the two margins (exact
     * while the battery never fills up; less than that otherwise). */
    float b = f.sunrise_wh - f.reserve_wh;
    if (margin0 < b) b = margin0;
    f.budget_wh = b + (drive_wh > 0.0f ? drive_wh : 0.0f);
    if (f.budget_wh < 0.0f) f.budget_wh = 0.0f;
    return f;
}

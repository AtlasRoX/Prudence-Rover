/*
 * Energy model for a solar-powered rover. Pure C, host-testable.
 *
 * The rover has solar panels and a battery and nothing else: no RTG, no
 * fuel, no way to get energy from Earth. So every watt-hour spent driving is
 * one the rover may need to survive the night, when it runs its heaters from
 * the battery. Two questions follow, and this module answers them:
 *
 *   1. How much does a route cost?  Rolling resistance of the terrain, the
 *      climbing, energy lost to wheel slip, and the avionics kept awake while
 *      driving.
 *   2. Can the rover afford it?  Forecast the battery to the next sunrise
 *      (the low point of every sol), drive included, from the solar power
 *      measured now and the sun's path. Spirit and Opportunity were run the
 *      same way, and Opportunity was lost when a dust storm cut its solar
 *      power below what its heaters needed.
 */
#ifndef PRUDENCE_ENERGY_H
#define PRUDENCE_ENERGY_H

#include <stdint.h>

#include "elevmap.h"

#define EN_MASS_KG     185.0f   /* MER-class rover                              */
#define EN_G_MARS      3.71f
#define EN_MOTOR_EFF   0.55f    /* motor and gearbox                            */
#define EN_LAT_DEG     18.4f    /* Jezero crater                                */
#define EN_SOC_FLOOR   0.10f    /* never plan to go below this state of charge  */
#define EN_SOC_RESUME  0.20f    /* after a low-power stop, charge to this first */
#define EN_RESERVE_FRAC 0.10f   /* battery left at sunrise, after the night     */
#define EN_SUN_MIN_DEG 5.0f     /* no driving with the sun lower than this      */
#define EN_P_AWAKE_W   43.0f    /* default awake load (avionics + cameras)      */
#define EN_P_NAP_W     21.0f    /* default asleep load, heaters included        */

/* Rolling resistance coefficient of a material (enum em_material). */
float en_crr(uint8_t mat);

/*
 * Energy (Wh) to drive ds metres over one stretch of ground:
 *   traction  m g (Crr + grade) ds / eta / (1 - slip)   (slip wastes wheel turns;
 *             downhill gives nothing back: no regeneration)
 *   awake     p_awake_w * ds / v                       (avionics while driving)
 * grade is rise over run (> 0 uphill), slip 0..0.95, v > 0 in m/s.
 */
float en_drive_wh(uint8_t mat, float grade, float slip, float ds, float v, float p_awake_w);

/*
 * Energy-weighted planning cost. Multiplies cost[] (a risk cost map from
 * tv_costmap(), >= 1) by the energy per metre of each cell relative to the
 * cheapest ground there is (flat bedrock at full speed), so that A* finds the
 * route that is cheapest in energy and risk together, the same quantity the
 * route comparison ranks by. Free cells use their terrain type, slip and
 * speed cap; unknown cells with a terrain type (from an orbital map) use
 * it, other unknown cells are planned as ordinary soil (optimistic: unseen
 * ground is usually what the rover has been driving on, and it is seen before
 * it is driven). Other cells are left alone. Every result stays >= 1, so the
 * A* distance heuristic stays admissible.
 */
void en_costmap(const elevmap_t *m, const uint8_t *cls, float *cost, float p_awake_w);

/* Sun elevation (deg) at a local solar hour, equinox, at EN_LAT_DEG. */
float en_sun_elev_deg(float sol_hour);

typedef struct {
    float battery_wh, cap_wh;
    float solar_w;       /* measured now                                   */
    float sol_hour;      /* local solar time, 0..24                        */
    float p_awake_w;     /* load awake, not driving (measured)             */
    float p_nap_w;       /* load asleep, heaters on at night               */
    float k_solar_w;     /* panel output per unit sin(sun elevation); 0 = estimate it from solar_w */
} en_state_t;

typedef struct {
    float k_solar_w;       /* panel output per unit sin(elevation) used      */
    float sunset_wh;       /* battery at sunset, after the drive             */
    float sunrise_wh;      /* battery at the next sunrise                    */
    float min_wh;          /* lowest point from now to sunrise               */
    float reserve_wh;      /* what must be left                              */
    float night_h;         /* hours of darkness ahead                        */
    float budget_wh;       /* energy that could still be spent driving today */
    int   ok;              /* the drive is affordable                        */
} en_forecast_t;

/*
 * Forecast the battery from now to the next sunrise, if the rover drives now
 * using drive_wh and then rests (asleep, p_nap_w) for the rest of the sol.
 * The battery is clamped to [0, cap] on the way. ok when the lowest point
 * stays above EN_SOC_FLOOR of capacity and the sunrise battery above
 * EN_RESERVE_FRAC of capacity.
 */
en_forecast_t en_forecast(const en_state_t *s, float drive_wh);

#endif

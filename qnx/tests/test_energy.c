/* Host unit tests for the energy model. Build and run: make -C qnx test */
#include "energy.h"
#include "elevmap.h"

#include <math.h>
#include <stdio.h>

static int failures;

#define CHECK(cond, ...) do { \
    if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

static en_state_t day(float hour, float wh, float k)
{
    en_state_t s = { wh, 500.0f, 0.0f, hour, EN_P_AWAKE_W, EN_P_NAP_W, k };
    return s;
}

int main(void)
{
    /* Sun: noon at 18.4 N is 71.6 deg up; 06:00 and 18:00 on the horizon. */
    CHECK(fabsf(en_sun_elev_deg(12.0f) - 71.6f) < 0.2f, "noon elevation %.1f", en_sun_elev_deg(12.0f));
    CHECK(fabsf(en_sun_elev_deg(6.0f)) < 0.2f && fabsf(en_sun_elev_deg(18.0f)) < 0.2f, "horizon at 6 and 18");
    CHECK(en_sun_elev_deg(0.0f) < -60.0f, "midnight");

    /* Drive energy: 10 m of flat soil at 0.5 m/s, no slip. */
    float e = en_drive_wh(EM_MAT_SOIL, 0.0f, 0.0f, 10.0f, 0.5f, 0.0f);
    float want = 185.0f * 3.71f * 0.08f * 10.0f / 0.55f / 3600.0f;
    CHECK(fabsf(e - want) < 1e-4f, "soil 10 m: %.4f Wh, want %.4f", e, want);
    CHECK(en_drive_wh(EM_MAT_SAND, 0, 0, 10, 0.5f, 0) > 1.8f * e, "sand costs more than soil");
    CHECK(en_drive_wh(EM_MAT_SOIL, 0, 0.5f, 10, 0.5f, 0) > 1.99f * e, "50%% slip doubles it");
    CHECK(en_drive_wh(EM_MAT_SOIL, 0.1f, 0, 10, 0.5f, 0) > 2.2f * e, "10%% grade");
    CHECK(fabsf(en_drive_wh(EM_MAT_SOIL, -0.2f, 0, 10, 0.5f, 0) - e) < 1e-5f, "no regeneration downhill");
    CHECK(fabsf(en_drive_wh(EM_MAT_SOIL, 0, 0, 10, 0.5f, 36.0f) - e - 0.2f) < 1e-4f, "awake load for 20 s");

    /* Full battery, clean panels, morning: the night is safe. */
    en_forecast_t f = en_forecast(&(en_state_t){ 400, 500, 120, 10.0f, 43, 21, 0 }, 5.0f);
    CHECK(f.ok && f.night_h > 11.5f && f.night_h < 12.5f, "good sol: ok %d night %.1f h", f.ok, f.night_h);
    CHECK(f.k_solar_w > 130.0f && f.k_solar_w < 160.0f, "k from the measurement: %.0f", f.k_solar_w);
    CHECK(f.sunrise_wh > f.reserve_wh && f.budget_wh > 100.0f, "sunrise %.0f budget %.0f", f.sunrise_wh, f.budget_wh);

    /* Dust storm at half past noon, 65 Wh: the night cannot be survived even
     * without driving. */
    f = en_forecast(&(en_state_t){ 65, 500, 50, 12.5f, 43, 21, 0 }, 0.0f);
    CHECK(!f.ok && f.budget_wh == 0.0f, "dust storm: ok %d sunrise %.0f", f.ok, f.sunrise_wh);

    /* Low battery in the morning, fair sun: below the floor now, fine after charging. */
    f = en_forecast(&(en_state_t){ 45, 500, 65, 9.0f, 43, 21, 0 }, 1.0f);
    CHECK(!f.ok, "45 Wh is below the 50 Wh floor");
    f = en_forecast(&(en_state_t){ 100, 500, 79, 10.0f, 43, 21, 0 }, 1.0f);
    CHECK(f.ok, "after charging to 20%%: ok (sunrise %.0f)", f.sunrise_wh);

    /* A drive bigger than the budget is refused; within it, accepted. */
    f = en_forecast(&(en_state_t){ 300, 500, 100, 15.0f, 43, 21, 0 }, 0.0f);
    float b = f.budget_wh;
    CHECK(b > 0.0f, "afternoon budget %.0f", b);
    CHECK(en_forecast(&(en_state_t){ 300, 500, 100, 15.0f, 43, 21, 0 }, 0.9f * b).ok, "90%% of budget ok");
    CHECK(!en_forecast(&(en_state_t){ 300, 500, 100, 15.0f, 43, 21, 0 }, 1.1f * b).ok, "110%% of budget refused");

    /* At night there is no measurement: k from the caller, or no sun at all. */
    f = en_forecast(&(en_state_t){ 300, 500, 0, 22.0f, 43, 21, 0 }, 0.0f);
    CHECK(f.k_solar_w == 0.0f && f.ok, "night, 300 Wh, 8 h to go: ok %d sunrise %.0f", f.ok, f.sunrise_wh);
    f = en_forecast(&(en_state_t){ 100, 500, 0, 20.0f, 43, 21, 0 }, 0.0f);
    CHECK(!f.ok, "night, 100 Wh, 10 h at 21 W: not ok (sunrise %.0f)", f.sunrise_wh);
    (void)day;

    /* Energy cost map: bedrock < soil < sand, all >= 1; unknown is planned
     * as soil; obstacles are not touched. */
    {
        static elevmap_t m;
        static uint8_t cls[EM_N * EM_N];
        static float cost[EM_N * EM_N];
        const uint8_t mats[4] = { EM_MAT_BEDROCK, EM_MAT_SOIL, EM_MAT_SAND, EM_MAT_GRAVEL };
        for (int i = 0; i < 4; i++) {
            cls[i] = EM_FREE;
            m.mat[i] = mats[i];
            m.mat_conf[i] = 255;
        }
        cls[4] = EM_UNKNOWN;
        cls[5] = EM_OBSTACLE;
        for (int i = 0; i < 6; i++) cost[i] = 1.0f;
        en_costmap(&m, cls, cost, EN_P_AWAKE_W);
        CHECK(cost[0] >= 1.0f && cost[0] < 1.05f, "bedrock %.2f", cost[0]);
        CHECK(cost[1] > cost[0] && cost[2] > 1.5f * cost[1], "soil %.2f, sand %.2f", cost[1], cost[2]);
        CHECK(cost[3] > cost[1], "gravel (slow) %.2f above soil", cost[3]);
        CHECK(fabsf(cost[4] - cost[1]) < 0.05f, "unknown %.2f planned as soil %.2f", cost[4], cost[1]);
        CHECK(cost[5] == 1.0f, "obstacle untouched");
    }

    if (failures) { printf("test_energy: %d FAILED\n", failures); return 1; }
    printf("test_energy: all passed\n");
    return 0;
}

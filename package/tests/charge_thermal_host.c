/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan/UBSan test suite for:
 *   - ShengAdc5Gen3.h (SPMI Arbiter v7 mock, EE ownership, PERPH_TYPE, immediate conversion, fault
 *     recovery, EOC clear, SCALE_HW_CALIB_THERM_100K_PU_PM7 adcmap7_100k resistance->temp LUT).
 *   - ShengChargeThermal.h (official Xiaomi sheng VIRTUAL-SENSOR, glitch filter, fallback,
 *     [MONITOR-BAT] 12-step hysteresis, [SIC-BAT] incremental PID across NORMAL / CHG-ONLY / TGAME,
 *     JEITA pack safety backstop, USB-C NTC safety backstop, disconnect reset).
 *   - ShengBattmgr.c OP_BATTERY_SET (0x31) prop 10 (BATT_CHG_CTRL_LIM) & prop 12 (BATT_CONSTANT_CURRENT)
 *     framing, retries, timeouts, max clamping, and coexistence with XM_PROP_SMART_CHG (0x70).
 *   - ThermalPolicy.h sheng_battery_thermal_bypass_step_v2 (virtual skin >= 44 C / batt >= 45 C). */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../ShengAdc5Gen3.h"
#include "../ShengBattmgr.h"
#include "../ShengChargeThermal.h"
#include "../ShengBatterySleep.h"
#include "../ShengAdspQueue.h"
#include "../QcomFastrpcProto.h"
#include "../ThermalPolicy.h"

#ifndef HOST_HOOKS
static unsigned g_checks = 0;
#endif
#define CHECK(expr) do { \
    ++g_checks; \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        exit(1); \
    } \
} while (0)

#if defined(HOST_HOOKS)
#include <stdbool.h>
#include "../ThermalProbe.h"
volatile uint32_t sheng_charge_limit_pct, native_legacy_panel_off, sheng_system_sleeping;
bool sheng_thermal_boost_snapshot(ShengThermalBoostSnapshot *s) { (void)s; return false; }
bool sheng_dp_altmode_is_acked(void) { return false; }
bool sheng_dp_is_active(void) { return false; }
void sheng_dp_altmode_reset_link(void) {}
uint32_t sheng_dp_altmode_start(uint8_t *p) { (void)p; return 0; }
uint32_t sheng_dp_altmode_receive(const uint8_t *p, uint32_t n, uint8_t *out) {
    (void)p; (void)n; (void)out; return 0;
}
int qcom_ucsi_data_host(void) { return -1; }
uint32_t qcom_ucsi_start(uint8_t *p) { (void)p; return 0; }
uint32_t qcom_ucsi_request_data_host(uint8_t *p) { (void)p; return 0; }
uint32_t cable_gen, cable_status;
bool qcom_ucsi_connection(uint32_t *gen, uint32_t *status) {
    *gen = cable_gen;
    *status = cable_status;
    return *gen != 0;
}
uint32_t qcom_ucsi_receive(const uint8_t *p, uint32_t n, uint8_t *out) {
    (void)out;
    if (n == 12) {
        memcpy(&cable_gen, p + 4, 4);
        memcpy(&cable_status, p + 8, 4);
    }
    return 0;
}
#elif !defined(__cplusplus)
/* ---- Mock SPMI Arbiter v7 + PMK8550 ADC5_GEN3 SDAM 0x9000 ---- */
typedef struct {
    uint32_t core[0x3000 / 4];
    uint32_t cnfg[0x4000 / 4];
    uint32_t obs_ch[0x20 / 4];
    uint32_t wr_ch[0x1000 / 4];
    uint8_t sdam[256];
    uint16_t chan_code[8][256]; /* [sid][chan] -> raw 14-bit code */
    int inject_fault;
    int inject_hs_timeout;
    int inject_eoc_timeout;
    uint32_t conv_count;
    uint32_t clear_count;
    uint32_t err_clear_count;
} MockAdc5;

static MockAdc5 g_mock;

static uint16_t temp_r_to_adc7(int64_t r_ohm) {
    /* Inverse of resistance = code * 100000 / (16384 - code) => code = r * 16384 / (r + 100000). */
    return (uint16_t)((r_ohm * (int64_t)SHENG_ADC5_RATIO_MAX_ADC7 + (r_ohm + SHENG_ADC5_R_PU_100K) / 2) /
                      (r_ohm + SHENG_ADC5_R_PU_100K));
}

static void mock_reset(uint32_t apid, uint8_t owner) {
    memset(&g_mock, 0, sizeof g_mock);
    g_mock.core[0] = 0x70010000u; /* v7 */
    g_mock.core[BR_FEATURES / 4] = 512u;
    g_mock.core[(BR_APID_MAP + 4u * apid) / 4u] = ((uint32_t)SHENG_ADC5_PPID << 8) | 1u;
    g_mock.cnfg[(BR_CNFG_OWNER + 4u * apid) / 4u] = owner;
    g_mock.sdam[SHENG_ADC5_REG_PERPH_TYPE] = SHENG_ADC5_PERPH_TYPE_SDAM;
    g_mock.sdam[SHENG_ADC5_REG_HS] = SHENG_ADC5_HS_READY;
    g_mock.sdam[SHENG_ADC5_REG_CONV_REQ] = 0u;
    g_mock.obs_ch[BR_STATUS / 4] = BR_STATUS_DONE;
    g_mock.wr_ch[BR_STATUS / 4] = BR_STATUS_DONE;
}

/* Drive mock SDAM state machine in-band via a thin register-access shim that mirrors hardware. */
static void mock_step_write(uint8_t reg, uint8_t val) {
    g_mock.sdam[reg] = val;
    if (reg == SHENG_ADC5_REG_CONV_REQ && (val & SHENG_ADC5_CONV_REQ_REQ)) {
        const uint8_t pch = g_mock.sdam[SHENG_ADC5_REG_PERPH_CH];
        if (pch & SHENG_ADC5_CHAN_CONV_REQ) {
            /* Conversion requested */
            g_mock.conv_count++;
            if (g_mock.inject_fault) {
                g_mock.sdam[SHENG_ADC5_REG_STATUS1] = SHENG_ADC5_STATUS1_CONV_FAULT;
                g_mock.sdam[SHENG_ADC5_REG_EOC_STS] = 0u;
            } else if (!g_mock.inject_eoc_timeout) {
                const uint8_t sid = g_mock.sdam[SHENG_ADC5_REG_SID] & 7u;
                const uint8_t ch = g_mock.sdam[SHENG_ADC5_REG_CH_SEL_CTL];
                const uint16_t code = g_mock.chan_code[sid][ch];
                g_mock.sdam[SHENG_ADC5_REG_CH0_DATA0] = (uint8_t)(code & 0xffu);
                g_mock.sdam[SHENG_ADC5_REG_CH0_DATA1] = (uint8_t)(code >> 8);
                g_mock.sdam[SHENG_ADC5_REG_EOC_STS] = SHENG_ADC5_EOC_CHAN_0;
                g_mock.sdam[SHENG_ADC5_REG_STATUS1] = SHENG_ADC5_STATUS1_EOC;
            }
            g_mock.sdam[SHENG_ADC5_REG_CONV_REQ] = 0u;
        } else {
            /* Status clear doorbell */
            if (g_mock.sdam[SHENG_ADC5_REG_EOC_CLR] & SHENG_ADC5_EOC_CHAN_0) {
                g_mock.sdam[SHENG_ADC5_REG_EOC_STS] &= (uint8_t)~SHENG_ADC5_EOC_CHAN_0;
                g_mock.sdam[SHENG_ADC5_REG_EOC_CLR] = 0u;
                g_mock.clear_count++;
            }
            if (g_mock.sdam[SHENG_ADC5_REG_CONV_ERR_CLR] & SHENG_ADC5_CONV_ERR_CLR_REQ) {
                g_mock.sdam[SHENG_ADC5_REG_STATUS1] &= (uint8_t)~SHENG_ADC5_STATUS1_CONV_FAULT;
                g_mock.sdam[SHENG_ADC5_REG_CONV_ERR_CLR] = 0u;
                g_mock.err_clear_count++;
            }
            g_mock.sdam[SHENG_ADC5_REG_CONV_REQ] = 0u;
        }
    }
}

/* Helper that exercises the exact protocol sequence using mock SDAM while verifying sheng_adc5_find
 * and sheng_adc5_code_to_temp_mc directly against the real register helpers. */
static void test_adc5_find_and_scale(void) {
    struct br_arbiter arb = { g_mock.core, g_mock.cnfg, 0u };
    struct sheng_adc5_found f = {};

    /* Unsupported version rejected */
    mock_reset(42u, 0u);
    g_mock.core[0] = 0x50000000u;
    CHECK(sheng_adc5_find(&arb, &f) == 1);

    /* Wrong EE owner (e.g. EE 2 = ADSP) fails closed */
    mock_reset(42u, 2u);
    CHECK(sheng_adc5_find(&arb, &f) == 4 && f.apid == 42 && f.owner == 2);

    /* Unmapped PPID rejected */
    mock_reset(42u, 0u);
    g_mock.core[(BR_APID_MAP + 4u * 42u) / 4u] = 0u;
    CHECK(sheng_adc5_find(&arb, &f) == 3);

    /* Valid EE 0 ownership accepted */
    mock_reset(73u, 0u);
    CHECK(sheng_adc5_find(&arb, &f) == 0 && f.apid == 73 && f.owner == 0);

    /* Invalid ADC codes rejected */
    int32_t mc = 0;
    CHECK(sheng_adc5_code_to_temp_mc(SHENG_ADC5_USR_DATA_CHECK, &mc) != 0);
    CHECK(sheng_adc5_code_to_temp_mc(SHENG_ADC5_RATIO_MAX_ADC7, &mc) != 0);
    CHECK(sheng_adc5_code_to_temp_mc(0xffffu, &mc) != 0);

    /* Exact LUT points: 0 C (R=355598 -> 0), 25 C (R=100000 -> code=8192 -> 25600),
     * 40 C (R=50681 -> 40960), 45 C (R=40897 -> 46080), 100 C (R=5412 -> 102400). */
    CHECK(sheng_adc5_code_to_temp_mc(8192u, &mc) == 0 && mc == 25600);
    CHECK(sheng_adc5_code_to_temp_mc(temp_r_to_adc7(355598), &mc) == 0 && mc >= -100 && mc <= 100);
    CHECK(sheng_adc5_code_to_temp_mc(temp_r_to_adc7(50681), &mc) == 0 && mc >= 40850 && mc <= 41070);
    CHECK(sheng_adc5_code_to_temp_mc(temp_r_to_adc7(40897), &mc) == 0 && mc >= 45950 && mc <= 46200);
    CHECK(sheng_adc5_code_to_temp_mc(temp_r_to_adc7(5412), &mc) == 0 && mc >= 102000 && mc <= 102800);

    /* Monotonicity across full valid thermistor range (code 500..15500: higher code -> higher R -> lower temp). */
    int32_t prev = 200000;
    for (uint16_t code = 500u; code <= 15500u; code = (uint16_t)(code + 250u)) {
        CHECK(sheng_adc5_code_to_temp_mc(code, &mc) == 0);
        CHECK(mc <= prev);
        prev = mc;
    }

    /* Probe checks PERPH_TYPE == 0x2e (fail-closed on wrong type). */
    mock_reset(73u, 0u);
    struct sheng_adc5_dev dev = { g_mock.obs_ch, g_mock.wr_ch, 73, 0, 0u, 0u };
    g_mock.obs_ch[BR_RDATA0 / 4] = 0x11u; /* wrong PERPH_TYPE */
    CHECK(sheng_adc5_probe(&dev) == -19 && dev.ready == 0u && dev.perph_type == 0x11u);
    g_mock.obs_ch[BR_RDATA0 / 4] = SHENG_ADC5_PERPH_TYPE_SDAM;
    CHECK(sheng_adc5_probe(&dev) == 0 && dev.ready == 1u && dev.perph_type == SHENG_ADC5_PERPH_TYPE_SDAM);

    /* Verify register helper writes & mock state machine round-trip. */
    mock_step_write(SHENG_ADC5_REG_SID, SHENG_ADC5_QUIET_SID);
    mock_step_write(SHENG_ADC5_REG_PERPH_CH, SHENG_ADC5_CHAN_CONV_REQ);
    mock_step_write(SHENG_ADC5_REG_CH_SEL_CTL, SHENG_ADC5_QUIET_CH);
    g_mock.chan_code[SHENG_ADC5_QUIET_SID][SHENG_ADC5_QUIET_CH] = 8192u;
    mock_step_write(SHENG_ADC5_REG_CONV_REQ, SHENG_ADC5_CONV_REQ_REQ);
    CHECK(g_mock.conv_count == 1u && (g_mock.sdam[SHENG_ADC5_REG_EOC_STS] & SHENG_ADC5_EOC_CHAN_0));
    const uint16_t rd = (uint16_t)((uint16_t)g_mock.sdam[SHENG_ADC5_REG_CH0_DATA1] << 8 |
                                   g_mock.sdam[SHENG_ADC5_REG_CH0_DATA0]);
    CHECK(rd == 8192u);
    mock_step_write(SHENG_ADC5_REG_EOC_CLR, SHENG_ADC5_EOC_CHAN_0);
    mock_step_write(SHENG_ADC5_REG_PERPH_CH, 0u);
    mock_step_write(SHENG_ADC5_REG_CONV_REQ, SHENG_ADC5_CONV_REQ_REQ);
    CHECK(g_mock.clear_count == 1u && g_mock.sdam[SHENG_ADC5_REG_EOC_STS] == 0u);
}

static void test_virtual_sensor_and_glitch_filter(void) {
    /* Verify official sheng VIRTUAL-SENSOR formula:
     * (373*batt + 1000*quiet + 66*chg0 - 716*wifi + 248*cpu) / 1000 + 865. */
    ShengCtInput in = {};
    in.battery_mc = 40000;
    in.quiet_mc = 38000;
    in.charger0_mc = 44000;
    in.wifi_mc = 36000;
    in.cpu_mc = 42000;
    in.board_valid = 1u;
    in.external = 1u;
    in.dt_ms = 2000u;
    in.max_level = 15u;

    uint8_t fb = 99u;
    const int32_t expected = (int32_t)((373ll * 40000 + 1000ll * 38000 + 66ll * 44000 - 716ll * 36000 + 248ll * 42000) / 1000ll + 865ll);
    CHECK(expected == 41329);
    CHECK(sheng_ct_virtual_raw_mc(&in, &fb) == expected && fb == 0u);

    /* Fallback to battery_mc when board thermistors are unavailable. */
    in.board_valid = 0u;
    CHECK(sheng_ct_virtual_raw_mc(&in, &fb) == 40000 && fb == 1u);

    /* 10 C glitch filter: rejects 1st & 2nd >= 10001 mC jump, accepts 3rd consecutive sample. */
    ShengChargeThermal st;
    ShengCtOutput out;
    sheng_ct_init(&st);
    in.battery_mc = 35000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.virtual_mc == 35000 && st.glitch_streak == 0u);

    in.battery_mc = 46000; /* +11 C spike -> skipped (1) */
    sheng_ct_step(&st, &in, &out);
    CHECK(out.virtual_mc == 35000 && st.glitch_streak == 1u);

    in.battery_mc = 46000; /* +11 C spike -> skipped (2) */
    sheng_ct_step(&st, &in, &out);
    CHECK(out.virtual_mc == 35000 && st.glitch_streak == 2u);

    in.battery_mc = 46000; /* 3rd consecutive reading accepted */
    sheng_ct_step(&st, &in, &out);
    CHECK(out.virtual_mc == 46000 && st.glitch_streak == 0u);
}

static void test_scheme_b_screen_on(void) {
    ShengChargeThermal st;
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&st);
    in.external = in.board_valid = 1u;
    in.panel_off = 0u;
    in.max_level = 15u;
    in.dt_ms = SHENG_CT_POLL_MS;
    /* Keep the pack below JEITA. With these inputs the virtual sensor reads quiet - 150 mC. */
    in.battery_mc = in.cpu_mc = in.wifi_mc = in.charger0_mc = 35000;
    const int32_t v[] = {34000, 37999, 38000, 39499, 39500, 45000};
    const uint8_t lvl[] = {0, 0, 3, 3, 7, 15};
    for (unsigned i = 0; i < sizeof(v) / sizeof(v[0]); ++i) {
        in.quiet_mc = v[i] + 150;
        sheng_ct_step(&st, &in, &out);
        CHECK(out.profile == SHENG_CT_PROFILE_NORMAL && !out.sensor_fallback && !out.jeita_tier);
        CHECK(out.virtual_mc == v[i] && out.thermal_level == lvl[i]);
    }
}

static void test_monitor_bat_all_12_steps(void) {
    /* Walk through all 12 Scheme B [MONITOR-BAT] steps in NORMAL profile (screen ON),
     * then verify hysteresis on cooldown and 0 in CHG-ONLY & TGAME profiles. */
    const int32_t expected_lvl[12] = { 3, 7, 7, 8, 9, 10, 10, 11, 13, 14, 14, 15 };
    ShengChargeThermal st;
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&st);
    in.external = 1u;
    in.dt_ms = 2000u;
    in.max_level = 15u;

    /* Just below 38 C the screen-on level is still zero. */
    in.battery_mc = 37999;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.thermal_level == 0u);

    /* Ramp up through every exact trigger threshold (steps < 10 C so glitch filter never fires). */
    for (unsigned i = 0; i < SHENG_CT_MONITOR_LEVELS; ++i) {
        const ShengCtMonitorStep *step = &kShengCtMonitorBat[i];
        CHECK(step->clr_mc < step->trig_mc);
        CHECK(!i || step->trig_mc > kShengCtMonitorBat[i - 1].trig_mc);
        CHECK(!i || step->clr_mc >= kShengCtMonitorBat[i - 1].clr_mc);
        uint16_t flags = 0;
        CHECK(sheng_ct_hyst_monitor(&flags, step->trig_mc - 1) < (int)i);
        CHECK(sheng_ct_hyst_monitor(&flags, step->trig_mc) == (int)i);
        CHECK(sheng_ct_hyst_monitor(&flags, step->clr_mc + 1) == (int)i);
        CHECK(sheng_ct_hyst_monitor(&flags, step->clr_mc) < (int)i);
        in.battery_mc = step->trig_mc;
        sheng_ct_step(&st, &in, &out);
        CHECK((int32_t)out.thermal_level == expected_lvl[i]);
    }

    /* Hysteresis check: 44.8 C stays at level 15 (clr is 44.5 C), 44.5 C drops to level 14. */
    in.battery_mc = 44800;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.thermal_level == 15u);
    in.battery_mc = 44500;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.thermal_level == 14u);

    /* The first step stays active down to its 36 C clear threshold. */
    const int32_t cool_steps[] = { 41000, 38000, 36001, 36000 };
    for (unsigned i = 0; i < 4u; ++i) {
        in.battery_mc = cool_steps[i];
        sheng_ct_step(&st, &in, &out);
        if (i == 2u) CHECK(out.thermal_level == 3u);
    }
    CHECK(out.thermal_level == 0u);

    /* CHG-ONLY (screen OFF) yields level = 0 even at 44 C (target % 100 == 0). */
    in.panel_off = 1u;
    in.battery_mc = 38000;
    sheng_ct_step(&st, &in, &out);
    in.battery_mc = 44000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.profile == SHENG_CT_PROFILE_CHG_ONLY && out.thermal_level == 0u);
}

static void test_sic_bat_pid_all_profiles_and_jeita(void) {
    /* 1. NORMAL profile: verify exact incremental PID math and high-temp caps (44/45/45.5 C -> 1000/500/300 mA). */
    ShengChargeThermal st;
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&st);
    in.external = 1u;
    in.dt_ms = 2000u;
    in.max_level = 15u;

    /* At 34 C (tier 1): ks=0, ki=0 -> 22000 mA. */
    in.battery_mc = 34000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.fcc_ua == 22000000u);

    /* Step to 37 C (tier 2, target=36000, ks=10650000, ki=670000, [7300..22000] mA):
     * hist = [37000, 34000, 34000] => Ek = -1000, Ek_1 = +2000 => Ek - Ek_1 = -3000
     * delta = (-3000 * 10650000 + -1000 * 670000) / 1000 = -32,620,000 uA -> clamps to 7300 mA! */
    in.battery_mc = 37000;
    sheng_ct_step(&st, &in, &out);
    CHECK(st.sic_fcc_ua == 7300000u && out.fcc_ua == 7300000u && out.write_due == 1u);

    /* Cool gently to 35.5 C (still in tier 2 since clr=34500, target=36000):
     * hist = [35500, 37000, 34000] => Ek = +500, Ek_1 = -1000 => Ek - Ek_1 = +1500
     * delta = (1500 * 10650000 + 500 * 670000) / 1000 = +16,310,000 uA -> 7300 + 16310 = 23610 -> clamps to 22000 mA! */
    in.battery_mc = 35500;
    sheng_ct_step(&st, &in, &out);
    CHECK(st.sic_fcc_ua == 22000000u && out.fcc_ua == 22000000u);

    /* Hot ramp: 44 C -> 1000 mA, 45 C -> 500 mA, 45.5 C -> 300 mA. */
    in.battery_mc = 40500; sheng_ct_step(&st, &in, &out);
    CHECK(out.fcc_ua <= 10000000u && out.fcc_ua >= 4000000u);
    in.battery_mc = 44000; sheng_ct_step(&st, &in, &out);
    CHECK(out.fcc_ua == 1000000u);
    in.battery_mc = 45000; sheng_ct_step(&st, &in, &out);
    CHECK(out.fcc_ua == 500000u);
    in.battery_mc = 45500; sheng_ct_step(&st, &in, &out);
    CHECK(out.fcc_ua == 300000u);

    /* Disconnect resets to level = 0 and FCC = 22 A with write_due = 1, second disconnect is no-op. */
    in.external = 0u;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.write_due == 1u && out.thermal_level == 0u && out.fcc_ua == SHENG_CT_FCC_DEFAULT_UA);
    sheng_ct_step(&st, &in, &out);
    CHECK(out.write_due == 0u);

    /* 2. CHG-ONLY profile (screen OFF): 33.5 C -> 18000 mA, 40.5 C -> 3600 mA. */
    in.external = 1u;
    in.panel_off = 1u;
    in.battery_mc = 33500;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.profile == SHENG_CT_PROFILE_CHG_ONLY && out.fcc_ua == 18000000u && out.thermal_level == 0u);
    in.battery_mc = 40500;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.fcc_ua == 3600000u && out.thermal_level == 0u);

    /* 3. TGAME profile: requires 30 s sustained gpu_busy_pm >= 450 with screen ON. */
    sheng_ct_init(&st);
    in.panel_off = 0u;
    in.battery_mc = 41500;
    in.gpu_busy_pm = 700u;
    for (unsigned t = 0; t < 14u; ++t) {
        sheng_ct_step(&st, &in, &out);
        CHECK(out.profile == SHENG_CT_PROFILE_NORMAL);
    }
    sheng_ct_step(&st, &in, &out); /* 15 * 2000 ms = 30000 ms -> enters TGAME */
    CHECK(out.profile == SHENG_CT_PROFILE_TGAME && out.thermal_level == 0u);
    CHECK(out.fcc_ua <= 4000000u && out.fcc_ua >= 2500000u); /* TGAME tier 6 [2500..4000] mA */

    /* 4. Pack JEITA backstop overrides cool virtual skin if raw battery >= 45 / 46 / 47 C. */
    sheng_ct_init(&st);
    in.gpu_busy_pm = 0u;
    in.board_valid = 1u;
    in.battery_mc = 45000;
    in.quiet_mc = 30000; in.cpu_mc = 30000; in.wifi_mc = 40000; in.charger0_mc = 30000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.virtual_mc < 35000); /* virtual skin is cool */
    CHECK(out.jeita_tier == 1u && out.fcc_ua <= 1000000u && out.thermal_level >= 14u);

    in.battery_mc = 46000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.jeita_tier == 2u && out.fcc_ua <= 500000u && out.thermal_level == 15u);

    in.battery_mc = 47000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.jeita_tier == 3u && out.fcc_ua == 300000u && out.thermal_level == 15u);

    /* Hysteresis: 44.0 C holds tier 1 (clr=43.5 C), 43.4 C clears JEITA backstop. */
    in.battery_mc = 44000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.jeita_tier == 1u && out.fcc_ua <= 1000000u);
    in.battery_mc = 43400;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.jeita_tier == 0u);

    /* 5. USB connector NTC >= 60 C caps FCC <= 1000 mA until <= 55 C. */
    in.battery_mc = 30000;
    in.usb_valid = 1u;
    in.usb_mc = 60500;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.usb_hot == 1u && out.fcc_ua <= 1000000u);
    in.usb_mc = 56000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.usb_hot == 1u && out.fcc_ua <= 1000000u);
    in.usb_mc = 55000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.usb_hot == 0u && out.fcc_ua == 22000000u);
}

static uint32_t le32_u(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put32_u(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static void make_bat_get_resp(uint8_t resp[24], uint32_t prop, uint32_t val, int32_t result);

static void test_battmgr_op_battery_set(void) {
    ShengBattmgr b;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    sheng_battmgr_init(&b);

    /* Default thermal_level_max is 15; if ADSP reports 12, clamps to 12. */
    CHECK(sheng_battmgr_thermal_level_max(&b) == 15u);
    b.valid |= UINT64_C(1) << BmThermalLevelMax;
    b.value[BmThermalLevelMax] = 12;
    CHECK(sheng_battmgr_thermal_level_max(&b) == 12u);

    /* Queue thermal level 15 -> clamped to 12, and FCC 100000 uA -> clamped to 300000 uA. */
    sheng_battmgr_set_thermal_level(&b, 15);
    sheng_battmgr_set_fcc_ua(&b, 100000u);
    CHECK(b.thermal_wanted == 12 && b.fcc_wanted == SHENG_BATTMGR_FCC_MIN_UA);

    /* First next() emits OP_BATTERY_SET (0x31) prop 10 = 12. */
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    CHECK(le32_u(req) == SHENG_BATTMGR_OWNER && le32_u(req + 4) == SHENG_BATTMGR_TYPE_REQUEST &&
          le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_SET && le32_u(req + 12) == 0u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 12u);
    CHECK(sheng_battmgr_busy(&b) != 0 && sheng_battmgr_next(&b, req) == 0u);

    /* ACK prop 10. */
    put32_u(resp, SHENG_BATTMGR_OWNER);
    put32_u(resp + 4, SHENG_BATTMGR_TYPE_REQUEST);
    put32_u(resp + 8, SHENG_BATTMGR_OP_BATTERY_SET);
    put32_u(resp + 12, SHENG_BATTMGR_PROP_THERMAL_LEVEL);
    put32_u(resp + 16, 12u);
    put32_u(resp + 20, 0u);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == 12 && b.thermal_sets == 1u && b.thermal_in_flight == -1);

    /* Next emits OP_BATTERY_SET (0x31) prop 12 = 300000 uA. */
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    CHECK(le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_SET &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT &&
          le32_u(req + 20) == SHENG_BATTMGR_FCC_MIN_UA);

    /* Timeout retries up to 3 times, then stops until new value or refresh. */
    sheng_battmgr_timeout(&b);
    CHECK(b.fcc_in_flight == 0u && b.fcc_result == -60 && b.timeouts == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 24u); sheng_battmgr_timeout(&b);
    CHECK(sheng_battmgr_next(&b, req) == 24u); sheng_battmgr_timeout(&b);
    CHECK(b.fcc_tries == 3u && sheng_battmgr_next(&b, req) == 0u);

    /* New FCC value resets tries; because prior SETs timed out (fcc_set_ambiguous == 1),
     * R3 B2 requires OP_BATTERY_GET readback verification even when the SET reply echoes 5000000u. */
    sheng_battmgr_set_fcc_ua(&b, 5000000u);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 20) == 5000000u);
    put32_u(resp + 12, SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    put32_u(resp + 16, 5000000u);
    put32_u(resp + 20, 0u);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.fcc_acked == 0u && b.fcc_verify_queued == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_GET);
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 5000000u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.fcc_acked == 5000000u && b.fcc_sets == 1u && sheng_battmgr_next(&b, req) == 0u);
}

static void test_thermal_bypass_v2(void) {
    ShengBatteryThermalBypass st = {};
    /* Below 60% SoC: never engages XM_PROP_SMART_CHG (firmware bounds are 60..95%). */
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 55, 65000, 46000, 45000, 1000u) == 0u);
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 55, 65000, 46000, 45000, 40000u) == 0u);

    /* At 70% SoC, cool SoC (60 C), hot virtual skin (44.2 C) for 30 s -> engages 60% bypass. */
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 70, 60000, 42000, 44200, 10000u) == 0u);
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 70, 60000, 42000, 44200, 39999u) == 0u);
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 70, 60000, 42000, 44200, 40000u) == 60u);

    /* Hysteresis: 41.5 C skin stays bypassed; 39.5 C skin + 40.5 C batt exits cleanly. */
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 70, 60000, 40500, 41500, 50000u) == 60u);
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 70, 60000, 40500, 39500, 55000u) == 0u);

    /* Raw battery >= 45 C (even when virtual skin is THERMAL_NONE) engages after 30 s. */
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 80, 55000, 45200, THERMAL_NONE, 100000u) == 0u);
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 0u, 1, 80, 55000, 45200, THERMAL_NONE, 130000u) == 60u);
    /* Manual user limit always takes precedence and clears automatic bypass state. */
    CHECK(sheng_battery_thermal_bypass_step_v2(&st, 1, 80u, 1, 80, 55000, 45200, THERMAL_NONE, 135000u) == 80u);
    CHECK(st.active == 0u && st.hot_pending == 0u);
}

static void test_sleep_release_and_quiesce_pending(void) {
    ShengBattmgr b;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    sheng_battmgr_init(&b);

    /* Freshly initialized: no thermal/FCC writes pending. */
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 0);

    /* Simulate active throttling before sleep: level 10, FCC 1000 mA. */
    sheng_battmgr_set_thermal_level(&b, 10);
    sheng_battmgr_set_fcc_ua(&b, 1000000u);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);

    /* Drain and ACK both throttled writes. */
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 10u);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);
    put32_u(resp, SHENG_BATTMGR_OWNER);
    put32_u(resp + 4, SHENG_BATTMGR_TYPE_REQUEST);
    put32_u(resp + 8, SHENG_BATTMGR_OP_BATTERY_SET);
    put32_u(resp + 12, SHENG_BATTMGR_PROP_THERMAL_LEVEL);
    put32_u(resp + 16, 10u);
    put32_u(resp + 20, 0u);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1); /* FCC still queued */

    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT && le32_u(req + 20) == 1000000u);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);
    put32_u(resp + 12, SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    put32_u(resp + 16, 1000000u);
    put32_u(resp + 20, 0u);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 0);

    /* Entering sleep: release throttling to level=0, FCC=22 A and verify quiesce stays pending until both ACK. */
    sheng_battmgr_set_thermal_level(&b, 0);
    sheng_battmgr_set_fcc_ua(&b, SHENG_CT_FCC_DEFAULT_UA);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);

    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 0u);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);
    put32_u(resp + 12, SHENG_BATTMGR_PROP_THERMAL_LEVEL);
    put32_u(resp + 16, 0u);
    put32_u(resp + 20, 0u);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);

    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT && le32_u(req + 20) == SHENG_CT_FCC_DEFAULT_UA);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);
    put32_u(resp + 12, SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    put32_u(resp + 16, SHENG_CT_FCC_DEFAULT_UA);
    put32_u(resp + 20, 0u);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 0);

    /* Already at (0, 22 A) and ACKed: re-issuing sleep release is a no-op and does not stall quiesce. */
    sheng_battmgr_set_thermal_level(&b, 0);
    sheng_battmgr_set_fcc_ua(&b, SHENG_CT_FCC_DEFAULT_UA);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 0);
    CHECK(sheng_battmgr_next(&b, req) == 0u);

    /* Timeout exhaustion stops quiesce from stalling indefinitely. */
    sheng_battmgr_set_thermal_level(&b, 5);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);
    for (int i = 0; i < 3; ++i) {
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);
        sheng_battmgr_timeout(&b);
    }
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 0);

    /* Resetting ShengChargeThermal on sleep ensures waking while still hot re-emits write_due. */
    ShengChargeThermal ct;
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&ct);
    in.external = 1u;
    in.panel_off = 0u;
    in.dt_ms = SHENG_CT_POLL_MS;
    in.max_level = 15u;
    in.battery_mc = 43000;
    in.usb_mc = SHENG_CT_TEMP_NONE;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.write_due == 1u && out.thermal_level > 0u);
    sheng_ct_init(&ct);
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.write_due == 1u && out.thermal_level > 0u);
}


static void make_bat_set_resp(uint8_t resp[24], uint32_t prop, uint32_t echoed, int32_t result) {
    put32_u(resp, SHENG_BATTMGR_OWNER);
    put32_u(resp + 4, SHENG_BATTMGR_TYPE_REQUEST);
    put32_u(resp + 8, SHENG_BATTMGR_OP_BATTERY_SET);
    put32_u(resp + 12, prop);
    put32_u(resp + 16, echoed);
    put32_u(resp + 20, (uint32_t)result);
}

static void make_bat_get_resp(uint8_t resp[24], uint32_t prop, uint32_t val, int32_t result) {
    put32_u(resp, SHENG_BATTMGR_OWNER);
    put32_u(resp + 4, SHENG_BATTMGR_TYPE_REQUEST);
    put32_u(resp + 8, SHENG_BATTMGR_OP_BATTERY_GET);
    put32_u(resp + 12, prop);
    put32_u(resp + 16, val);
    put32_u(resp + 20, (uint32_t)result);
}

static void smart_reply(ShengBattmgr *b, uint32_t op, uint32_t val, int error)
{
    uint8_t resp[24];
    make_bat_get_resp(resp, SHENG_BATTMGR_SMART_CHG, val, error);
    put32_u(resp + 8, op);
    CHECK(sheng_battmgr_receive(b, resp, sizeof resp) == BmAnswer);
}

static void verify_sleep_clear(ShengBattmgr *b)
{
    uint8_t req[24];
    CHECK(sheng_battmgr_next(b, req) && le32_u(req + 8) == SHENG_BATTMGR_OP_BOARD_SET);
    smart_reply(b, SHENG_BATTMGR_OP_BOARD_SET, 0, 0);
    CHECK(sheng_battmgr_next(b, req) && le32_u(req + 8) == SHENG_BATTMGR_OP_BOARD_GET);
    smart_reply(b, SHENG_BATTMGR_OP_BOARD_GET, 0, 0);
    CHECK(sheng_battmgr_clear_verified(b));
}

static void test_sleep_state_machine_and_publish_guard(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    uint64_t cancelled = 0;

    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);

    /* Active throttling before sleep: level 10, FCC 3600 mA. */
    sheng_battmgr_set_thermal_level(&b, 10);
    sheng_battmgr_set_fcc_ua(&b, 3600000u);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 10u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 3600000u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);

    /* PM posts WillSleep: idempotent across sleepWake + quiesce regardless of order! */
    const uint64_t gen = sheng_bat_sleep_request_sleep(&ss, 1000u);
    CHECK(gen == 1u);
    CHECK(sheng_bat_sleep_request_sleep(&ss, 1005u) == gen); /* idempotent: no duplicate gen */
    CHECK(sheng_bat_sleep_deadline_ms(&ss) == 1000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_allows_normal_thermal(&ss) == 0);

    /* Workloop consumes WillSleep at t=1120 -> uses shared deadline (NOT 1120 + QUIESCE_DEADLINE!). */
    const uint32_t act = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1120u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK((act & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
    CHECK(ss.release_deadline_ms == 1000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS);
    CHECK(sheng_bat_sleep_request_timeout_ms(&ss, 1120u, 2000u) == SHENG_BAT_SLEEP_REQ_TIMEOUT_MS);
    CHECK(sheng_bat_sleep_request_timeout_ms(&ss, 1000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS - 40u, 2000u) == 40u); /* clamped to remaining budget */
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_allows_normal_thermal(&ss) == 0);
    CHECK(b.thermal_wanted == 0 && b.fcc_wanted == SHENG_CT_FCC_DEFAULT_UA);

    /* Send and ACK thermal=0, then FCC=22 A. */
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 0u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1130u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_PENDING);

    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT &&
          le32_u(req + 20) == SHENG_CT_FCC_DEFAULT_UA);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1140u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_ACKED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen) == SHENG_BAT_SLEEP_ACKED);
    CHECK(ss.release_acks == 1u && sheng_bat_sleep_allows_normal_thermal(&ss) == 0);

    /* Blocker #2: symmetric wake hook recovers even if sleepWake registration failed,
     * and wake is idempotent across ShengSleep + ShengBattery hooks. */
    const uint64_t w1 = sheng_bat_sleep_request_wake(&ss);
    CHECK(sheng_bat_sleep_request_wake(&ss) == w1); /* idempotent */
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(ss.sleeping == 0u && ss.wake_fresh_temp_needed == 1u && sheng_bat_sleep_allows_normal_thermal(&ss) == 1);
}

static void test_sleep_coalescing_inbox_and_tx_rx_isolation(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    uint64_t cancelled = 0;

    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);

    /* Important #5: Coalesced HasPoweredOn + GLINK reconnect in same inboxAction().
     * Because sync_pm runs BEFORE on_channel_up, NO stale release packet is emitted! */
    const uint64_t sgen = sheng_bat_sleep_request_sleep(&ss, 1000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    /* Channel drops mid-release -> release_needed preserved. */
    sheng_battmgr_init(&b);
    sheng_bat_sleep_on_channel_down(&ss, &b);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, sgen) == SHENG_BAT_SLEEP_CHANNEL_DOWN);
    /* Wake posted concurrently with GLINK reconnect: */
    sheng_bat_sleep_request_wake(&ss);
    /* Production inboxAction order: sync_pm FIRST, then on_channel_up. */
    const uint32_t wact = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1050u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK((wact & SHENG_BAT_SLEEP_ACT_WOKE) != 0u && cancelled == sgen);
    CHECK(sheng_bat_sleep_on_channel_up(&ss, &b, 1050u) == 0);
    CHECK(sheng_battmgr_next(&b, req) == 0u); /* ZERO stale release sent! */

    /* Important #6: Simulated ADSP tagged TX queue cancels unsent release on WillNotSleep. */
    const uint64_t sgen2 = sheng_bat_sleep_request_sleep(&ss, 2000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    uint64_t tx_tag = ss.applied_gen;
    uint32_t tx_len = 24u;
    /* WillNotSleep arrives before GLINK transmits queued message: */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2010u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(cancelled == sgen2);
    if (tx_tag == cancelled && tx_len != 0u) {
        tx_len = 0u; /* sheng_adsp_cancel_tag() > 0 */
        sheng_battmgr_send_failed(&b);
    }
    CHECK(tx_len == 0u && sheng_battmgr_busy(&b) == 0);

    /* Important #9: 20 ms backoff blocks immediate same-turn pump() and normal GET 3x fail advances cursor. */
    sheng_bat_sleep_request_sleep(&ss, 3000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    sheng_battmgr_send_failed(&b);
    const uint32_t bo = sheng_bat_sleep_arm_backoff(&ss, 3000u, 2000u);
    CHECK(bo == SHENG_BAT_SLEEP_SEND_BACKOFF_MS);
    /* Same-turn second pump() at t=3000 and early pump() at t=3019 MUST be blocked! */
    CHECK(sheng_bat_sleep_backoff_active(&ss, 3000u) == 1);
    CHECK(sheng_bat_sleep_backoff_active(&ss, 3019u) == 1);
    /* At t=3020 backoff expires and retry succeeds. */
    CHECK(sheng_bat_sleep_backoff_active(&ss, 3020u) == 0);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 3040u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_ACKED);

    /* Normal GET 3x sync send failure skips the field and advances cursor (no infinite loop!). */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 4000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_battmgr_refresh(&b, 0);
    const uint8_t start_cursor = b.cursor;
    for (int i = 0; i < 3; ++i) {
        CHECK(sheng_battmgr_next(&b, req) == 24u && b.in_flight == 1u);
        sheng_battmgr_send_failed(&b);
    }
    CHECK(b.cursor > start_cursor && b.in_flight == 0u);
}

static void test_sleep_failures_bypass_and_deadline_expiry(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    uint64_t cancelled = 0;

    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);

    /* Important #8: 3 NACKs -> FAILED cancels remaining FCC write AND refresh does NOT reset sleep tries! */
    const uint64_t g1 = sheng_bat_sleep_request_sleep(&ss, 1000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    for (int i = 0; i < 2; ++i) {
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, -22);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        /* Periodic refresh during active sleep release MUST NOT reset thermal_tries! */
        sheng_battmgr_refresh(&b, 0);
        CHECK(b.thermal_tries == (uint8_t)(i + 1));
    }
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, -22);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1050u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_FAILED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g1) == SHENG_BAT_SLEEP_FAILED);
    /* Remaining FCC release was cancelled so no OP_BATTERY_SET is emitted after FAILED! */
    CHECK(b.thermal_wanted == -1 && b.fcc_wanted == 0u);

    /* Important #7: PM marks generation expired at 350 ms -> workloop refuses to start or restart on reconnect. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    const uint64_t g2 = sheng_bat_sleep_request_sleep(&ss, 2000u);
    sheng_bat_sleep_mark_expired(&ss, g2);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2360u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g2) == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(ss.release_needed == 0u && b.thermal_wanted == -1 && b.fcc_wanted == 0u);

    /* Important #10: All 3 bypass-clear failure branches:
     *   A) 3 sync send failures on suspend_in_flight=0 triggers smart_chg_give_up_clear (charge_limit_faulted=1).
     *   B) SHENG_BAT_BYPASS_FAILED publishes SHENG_BAT_SLEEP_FAILED (never ACKED!).
     *   C) GLINK drop when only bypass_needed remains publishes CHANNEL_DOWN and preserves bypass_needed! */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_battmgr_init(&b);
    b.cycles_done = 1;
    b.charge_suspended_by_us = 1;
    b.smart_chg_mode = 1;
    b.smart_chg_applied_pct = 60;
    b.charge_limit_pct = 60;
    sheng_battmgr_set_charge_limit(&b, 0u);
    for (int i = 0; i < 3; ++i) {
        CHECK(sheng_battmgr_next(&b, req) == 24u && b.suspend_in_flight == 0);
        sheng_battmgr_send_failed(&b);
    }
    CHECK(b.charge_limit_faulted == 1u && b.suspend_wanted == -1);

    const uint64_t g3 = sheng_bat_sleep_request_sleep(&ss, 3100u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3100u, SHENG_BAT_BYPASS_FAILED, &cancelled);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g3) == SHENG_BAT_SLEEP_FAILED);

    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_bat_sleep_on_channel_up(&ss, &b, 4000u);
    const uint64_t g4 = sheng_bat_sleep_request_sleep(&ss, 4000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 4000u, SHENG_BAT_BYPASS_PENDING, &cancelled);
    /* Complete both thermal & FCC ACKs while bypass is still pending. */
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 4020u, SHENG_BAT_BYPASS_PENDING) == SHENG_BAT_SLEEP_PENDING);
    CHECK(ss.release_needed == 0u && ss.bypass_needed == 1u);
    /* Now GLINK drops with only bypass remaining -> MUST publish CHANNEL_DOWN and keep bypass_needed! */
    sheng_bat_sleep_on_channel_down(&ss, &b);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g4) == SHENG_BAT_SLEEP_CHANNEL_DOWN);
    CHECK(ss.bypass_needed == 1u);
}

static void test_sleep_late_ack_get_hysteresis_and_gen_wrap(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    uint64_t cancelled = 0;

    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);

    /* Important #3: Old SET level=10 is in-flight BEFORE WillSleep, and times out AFTER force_thermal_release()! */
    sheng_battmgr_set_thermal_level(&b, 10);
    CHECK(sheng_battmgr_next(&b, req) == 24u && b.thermal_in_flight == 10);
    const uint64_t g1 = sheng_bat_sleep_request_sleep(&ss, 1000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    /* Now the old SET level=10 times out on the shortened 100 ms timer! */
    sheng_battmgr_timeout(&b);
    CHECK(b.thermal_set_ambiguous == 1u && b.thermal_late_pending == 1u);
    /* Sleep release SET 0 goes out; non-echoing late ACK (echoed=0) MUST NOT mark acked=0! */
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 0u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1 && b.thermal_verify_queued == 1u);
    /* Read-back GET returns 10 -> mismatch keeps thermal_set_ambiguous=1 and retries SET 0! */
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_GET);
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 10u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1 && b.thermal_set_ambiguous == 1u);

    /* R3 I1: If a normal BmThermalLevel GET previously timed out (thermal_get_late > 0),
     * verify GET STILL queues and drains the late GET first without falsely publishing ACKED,
     * then verifies cleanly on the next fresh GET reply (no permanent deadlock!). */
    b.thermal_get_late = 1u;
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_SET);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1 && b.thermal_verify_queued == 1u);
    /* First verify GET drains the 1 late reply WITHOUT retiring verify_in_flight (I4-1/B5-2: returns BmIgnored). */
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_GET);
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
    CHECK(b.thermal_acked == -1 && b.thermal_get_late == 0u && b.thermal_verify_in_flight == 1u);
    /* Same in-flight verify then receives the real reply and ACKs. */
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == 0 && b.thermal_set_ambiguous == 0u && b.thermal_verify_in_flight == 0u);
    (void)g1;

    /* Important #3 (wake compensation): force ambiguous again, verify cancel_thermal_writes keeps
     * thermal_set_ambiguous=1 so a late echoed=0 reply during level=14 cannot falsely ACK level=14! */
    b.thermal_set_ambiguous = 1u;
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(b.thermal_set_ambiguous == 1u);
    sheng_battmgr_set_thermal_level(&b, 14);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 20) == 14u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0); /* late 0-reply */
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1 && b.thermal_verify_queued == 1u && b.thermal_verify_target == 14u);

    /* Important #12: Bad USB ADC read (usb_valid=0) & unavailable battery_mc (TEMP_NONE)
     * MUST preserve active usb_hot and jeita_tier and still emit safety throttling! */
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&ct);
    in.external = 1u;
    in.panel_off = 0u;
    in.dt_ms = SHENG_CT_POLL_MS;
    in.max_level = 15u;
    in.battery_mc = 45200;
    in.board_valid = 1u;
    in.quiet_mc = 28000;
    in.cpu_mc = 28000;
    in.wifi_mc = 28000;
    in.charger0_mc = 28000;
    in.usb_valid = 1u;
    in.usb_mc = 60500;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 1u && out.jeita_tier == 1u && out.fcc_ua == 1000000u);

    sheng_ct_prepare_sleep(&ct);
    CHECK(ct.usb_hot == 1u && ct.jeita_tier == 1u);
    /* Wake with BOTH battery_mc unavailable (stale pre-sleep suppressed) AND USB ADC read failed! */
    in.battery_mc = SHENG_CT_TEMP_NONE;
    in.board_valid = 0u;
    in.usb_valid = 0u;
    in.usb_mc = SHENG_CT_TEMP_NONE;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 1u && out.jeita_tier == 1u && out.fcc_ua == 1000000u &&
          out.thermal_level >= 14u && out.write_due == 1u);
    /* Next sample has valid USB=56 C (still in hysteresis band) -> STILL 1 A! */
    in.battery_mc = 44000;
    in.board_valid = 1u;
    in.usb_valid = 1u;
    in.usb_mc = 56000;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 1u && out.jeita_tier == 1u && out.fcc_ua == 1000000u);

    /* Minor #13: 56-bit generation wraparound skips 0 and preserves modular ordering. */
    sheng_bat_sleep_init(&ss, 1u);
    ss.pm_desired = (SHENG_BAT_SLEEP_GEN_MASK << 1); /* awake at max 56-bit gen */
    ss.pm_status = (SHENG_BAT_SLEEP_GEN_MASK << 8) | SHENG_BAT_SLEEP_IDLE;
    ss.applied_gen = SHENG_BAT_SLEEP_GEN_MASK;
    const uint64_t wrapped = sheng_bat_sleep_request_sleep(&ss, 5000u);
    CHECK(wrapped == 1u); /* skipped 0! */
    CHECK(sheng_bat_sleep_gen_lt(SHENG_BAT_SLEEP_GEN_MASK, wrapped) == 1);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, wrapped) == SHENG_BAT_SLEEP_PENDING);
}

static void test_r3_restored_sleep_regressions(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    uint64_t cancelled = 0;

    /* 1. Bypass-clear coordination: thermal+FCC ACKed stays PENDING until bypass clears -> ACKED. */
    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);

    const uint64_t g1 = sheng_bat_sleep_request_sleep(&ss, 1000u);
    CHECK(sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1005u, SHENG_BAT_BYPASS_PENDING, &cancelled) &
          SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1020u, SHENG_BAT_BYPASS_PENDING) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g1) == SHENG_BAT_SLEEP_PENDING);
    sheng_battmgr_force_clear_smart_chg(&b, 1);
    verify_sleep_clear(&b);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1030u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_ACKED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g1) == SHENG_BAT_SLEEP_ACKED);
    CHECK(ss.release_acks == 1u);

    /* 2. Coalesced WillNotSleep -> WillSleep before workloop runs: latest (WillSleep) wins. */
    sheng_bat_sleep_request_wake(&ss);
    const uint64_t g2 = sheng_bat_sleep_request_sleep(&ss, 2000u);
    CHECK(g2 > g1);
    cancelled = 0u;
    const uint32_t act2 = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK((act2 & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
    CHECK(cancelled == g1); /* R3 I3-A: prior sleep gen1 cancelled even across coalesced wake+sleep! */
    CHECK(ss.sleeping == 1u && ss.release_needed == 1u);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g2) == SHENG_BAT_SLEEP_PENDING);

    /* 3. Unsent release cancelled by WillNotSleep -> NO release packet emitted, release_cancels++. */
    const uint64_t w2 = sheng_bat_sleep_request_wake(&ss);
    CHECK(w2 > g2);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g2) == SHENG_BAT_SLEEP_CANCELLED);
    const uint32_t wact2 = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2010u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK((wact2 & SHENG_BAT_SLEEP_ACT_WOKE) != 0u);
    CHECK(ss.sleeping == 0u && ss.wake_reapply_needed == 1u && ss.release_cancels == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 0u);

    /* 4. In-flight release cancelled by HasPoweredOn -> compensating throttle write emitted on wake. */
    const uint64_t g3 = sheng_bat_sleep_request_sleep(&ss, 3000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL);
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3015u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(ss.sleeping == 0u && ss.wake_reapply_needed == 1u);
    /* Complete the cancelled in-flight SET 0, then apply wake throttle level 12 + FCC 2000 mA. */
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    sheng_battmgr_set_thermal_level(&b, 12);
    sheng_battmgr_set_fcc_ua(&b, 2000000u);
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 12u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 12u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT && le32_u(req + 20) == 2000000u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 2000000u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == 12 && b.fcc_acked == 2000000u);
    (void)g3;

    /* 5. GLINK channel-down while sleeping publishes CHANNEL_DOWN, and reconnect re-arms release;
     *    GLINK reconnect while awake does NOT emit sleep release. */
    const uint64_t g4 = sheng_bat_sleep_request_sleep(&ss, 4000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 4005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_bat_sleep_on_channel_down(&ss, &b);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g4) == SHENG_BAT_SLEEP_CHANNEL_DOWN);
    CHECK(ss.channel_up == 0u && ss.release_needed == 1u);
    sheng_battmgr_init(&b);
    CHECK(sheng_bat_sleep_on_channel_up(&ss, &b, 4050u) == 1);
    CHECK(b.thermal_wanted == 0 && b.fcc_wanted == SHENG_CT_FCC_DEFAULT_UA);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g4) == SHENG_BAT_SLEEP_PENDING);

    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 4500u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_bat_sleep_on_channel_down(&ss, &b);
    sheng_battmgr_init(&b);
    CHECK(sheng_bat_sleep_on_channel_up(&ss, &b, 4550u) == 0);
    CHECK(b.thermal_wanted == -1 && b.fcc_wanted == 0u);

    /* 6. Wall-clock deadline expiry publishes TIMED_OUT and increments release_timeouts,
     *    and captures pre-cancel last_term_diag (R3 M3). */
    const uint64_t g5 = sheng_bat_sleep_request_sleep(&ss, 5000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 5005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    b.thermal_result = -60;
    b.thermal_set_ambiguous = 1u;
    b.value[BmThermalLevel] = 8;
    b.valid |= UINT64_C(1) << BmThermalLevel;
    b.fcc_result = -5;
    b.fcc_set_ambiguous = 1u;
    b.value[BmChargeCurrent] = 7100000;
    b.valid |= UINT64_C(1) << BmChargeCurrent;
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 5000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS + 1u,
                                   SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g5) == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(ss.release_timeouts == 1u && ss.release_needed == 0u);
    CHECK(b.thermal_wanted == -1 && b.fcc_wanted == 0u);
    CHECK(ss.last_term_diag.valid == 1u && ss.last_term_diag.outcome == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(ss.last_term_diag.thermal_wanted == 0 && ss.last_term_diag.fcc_wanted == SHENG_CT_FCC_DEFAULT_UA);
    CHECK(ss.last_term_diag.thermal_result == -60 && ss.last_term_diag.thermal_ambig == 1u &&
          ss.last_term_diag.thermal_rb == 8);
    CHECK(ss.last_term_diag.fcc_result == -5 && ss.last_term_diag.fcc_ambig == 1u &&
          ss.last_term_diag.fcc_rb == 7100000);

    /* Explicit 700/150 ms deadline and diagnostic boundary checks. */
    CHECK(SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS == 700u);
    CHECK(SHENG_BAT_SLEEP_REQ_TIMEOUT_MS == 150u);
    {
        ShengBatterySleepState bs;
        ShengBattmgr bb;
        ShengChargeThermal bct;
        uint64_t bc = 0u;
        sheng_bat_sleep_init(&bs, 1u);
        sheng_battmgr_init(&bb);
        sheng_ct_init(&bct);
        sheng_bat_sleep_on_channel_up(&bs, &bb, 1000u);
        (void)sheng_bat_sleep_request_sleep(&bs, 1000u);
        sheng_bat_sleep_sync_pm(&bs, &bb, &bct, 1000u, SHENG_BAT_BYPASS_NONE, &bc);
        CHECK(sheng_bat_sleep_request_timeout_ms(&bs, 1549u, 2000u) == 150u); /* 151 ms left */
        CHECK(sheng_bat_sleep_request_timeout_ms(&bs, 1550u, 2000u) == 150u); /* 150 ms left */
        CHECK(sheng_bat_sleep_request_timeout_ms(&bs, 1551u, 2000u) == 149u); /* 149 ms left */
        CHECK(sheng_bat_sleep_shorten_timeout_ms(&bs, 1550u, 1600u, 2000u) == 50u); /* preserves shorter timeout */
        CHECK(sheng_bat_sleep_request_timeout_ms(&bs, 1700u, 2000u) == 1u);   /* expired clamps to minimum 1 ms */
        CHECK(sheng_bat_sleep_evaluate(&bs, &bb, 1699u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_PENDING);
        CHECK(sheng_bat_sleep_evaluate(&bs, &bb, 1700u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_TIMED_OUT);
        /* Independent thermal vs FCC ambiguity + NULL snapshot + invalid readback bits. */
        sheng_bat_sleep_init(&bs, 1u);
        sheng_battmgr_init(&bb);
        sheng_bat_sleep_on_channel_up(&bs, &bb, 2000u);
        (void)sheng_bat_sleep_request_sleep(&bs, 2000u);
        sheng_bat_sleep_sync_pm(&bs, &bb, &bct, 2000u, SHENG_BAT_BYPASS_NONE, &bc);
        bb.thermal_set_ambiguous = 1u;
        bb.fcc_set_ambiguous = 0u;
        bb.valid = 0u;
        bb.thermal_result = -60;
        bb.fcc_result = 0;
        sheng_bat_sleep_capture_diag(&bs, &bb, 1u, SHENG_BAT_SLEEP_FAILED);
        CHECK(bs.last_term_diag.thermal_ambig == 1u && bs.last_term_diag.fcc_ambig == 0u);
        CHECK(bs.last_term_diag.thermal_rb == -1 && bs.last_term_diag.fcc_rb == -1);
        sheng_bat_sleep_capture_diag(&bs, NULL, 1u, SHENG_BAT_SLEEP_CHANNEL_DOWN);
        CHECK(bs.last_term_diag.thermal_ambig == 0u && bs.last_term_diag.fcc_ambig == 0u);
        CHECK(bs.last_term_diag.thermal_result == 0 && bs.last_term_diag.fcc_result == 0);
        CHECK(bs.last_term_diag.thermal_rb == -1 && bs.last_term_diag.fcc_rb == -1);
    }
}

static void test_r3_audit_fixes(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    uint64_t cancelled = 0;

    /* R3 B2 (Scene A & B): Non-zero echo under *_set_ambiguous MUST NOT clear ambiguity or ACK,
     * whether echoed value differs (mismatched) OR matches current in_flight (late retry echo)! */
    sheng_battmgr_init(&b);
    b.thermal_set_ambiguous = 1u;
    sheng_battmgr_set_thermal_level(&b, 14);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 20) == 14u);
    /* Mismatched non-zero echo (10 != 14): unconditionally ignored, in_flight kept intact! */
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 10u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
    CHECK(b.thermal_in_flight == 14 && b.thermal_acked == -1 && b.thermal_set_ambiguous == 1u);
    /* Same-value non-zero echo (14 == 14) while ambiguous: MUST NOT fast-path ACK, queues verify GET! */
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 14u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1 && b.thermal_set_ambiguous == 1u && b.thermal_verify_queued == 1u);
    /* Verify GET returns 10 != 14 -> keeps ambiguity and retries SET 14. */
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_GET);
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 10u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1 && b.thermal_set_ambiguous == 1u);
    /* Retry SET 14 + verify GET returning 14 finally clears ambiguity and ACKs 14. */
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_SET);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 14u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1 && b.thermal_verify_queued == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_GET);
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 14u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == 14 && b.thermal_set_ambiguous == 0u);

    /* Same B2 protection for FCC (wake 1 A protection). */
    b.fcc_set_ambiguous = 1u;
    sheng_battmgr_set_fcc_ua(&b, 1000000u);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 20) == 1000000u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 1000000u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.fcc_acked == 0u && b.fcc_set_ambiguous == 1u && b.fcc_verify_queued == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_GET);
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 1000000u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.fcc_acked == 1000000u && b.fcc_set_ambiguous == 0u);

    /* R3 I1: Unsolicited OP_BATTERY_GET reply also drains fcc_get_late. */
    b.fcc_get_late = 1u;
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 1000000u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
    CHECK(b.fcc_get_late == 0u);

    /* R3 I5 + I6: channel_up=0 synced before sync_pm publishes CHANNEL_DOWN without emitting writes,
     * and sheng_bat_sleep_can_pump() stays 0 when timed out or bypass failed. */
    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_set_channel_up(&ss, 0u);
    const uint64_t gd = sheng_bat_sleep_request_sleep(&ss, 1000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gd) == SHENG_BAT_SLEEP_CHANNEL_DOWN);
    CHECK(b.thermal_wanted == -1 && b.fcc_wanted == 0u);

    /* R3 I6-C: evaluate() checks deadline expiry BEFORE clearing bypass_needed! */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_bat_sleep_on_channel_up(&ss, &b, 2000u);
    const uint64_t gb = sheng_bat_sleep_request_sleep(&ss, 2000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2005u, SHENG_BAT_BYPASS_PENDING, &cancelled);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 2000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS + 50u,
                                   SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gb) == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(sheng_bat_sleep_can_pump(&ss, 2000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS + 50u) == 0);

    /* R3 I7: GLINK reconnect within same sleep gen preserves prior retry budget across reset! */
    /* Fresh sleep state: gb above timed out with unverified bypass which I7-3A now preserves across wake. */
    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_bat_sleep_on_channel_up(&ss, &b, 3000u);
    const uint64_t gr = sheng_bat_sleep_request_sleep(&ss, 3000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    for (int i = 0; i < 2; ++i) {
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        sheng_battmgr_send_failed(&b);
    }
    CHECK(b.thermal_tries == 2u);
    sheng_bat_sleep_on_channel_down(&ss, &b);
    CHECK(ss.sleep_thermal_tries == 2u);
    sheng_battmgr_init(&b);
    CHECK(sheng_bat_sleep_on_channel_up(&ss, &b, 3050u) == 1);
    CHECK(b.thermal_tries == 2u); /* budget preserved, only 1 try left! */
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    sheng_battmgr_send_failed(&b);
    CHECK(sheng_battmgr_thermal_release_failed(&b) == 1);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 3060u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_FAILED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gr) == SHENG_BAT_SLEEP_FAILED);

    /* R3 I8-B: sheng_battmgr_clear_charge_limit_fault clears historical fault for fresh sleep gen. */
    b.charge_limit_faulted = 1u;
    sheng_battmgr_clear_charge_limit_fault(&b);
    CHECK(b.charge_limit_faulted == 0u);

    /* R3 I9: wake_temp_req_gen increments on each wake so stale pre-sleep BmTemperature cannot clear wake_fresh_temp_needed. */
    const uint64_t prev_wake_temp_gen = ss.wake_temp_req_gen;
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 4000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK(ss.wake_fresh_temp_needed == 1u);
    CHECK(ss.wake_temp_req_gen == prev_wake_temp_gen + 1u);

    /* R3 I10: invalid battery temp (SHENG_CT_TEMP_NONE) preserves stricter active throttling (level 15 / 300 mA). */
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&ct);
    in.external = 1u;
    in.panel_off = 0u;
    in.dt_ms = SHENG_CT_POLL_MS;
    in.max_level = 15u;
    in.battery_mc = 45200;
    in.board_valid = 1u;
    in.quiet_mc = 28000;
    in.cpu_mc = 28000;
    in.wifi_mc = 28000;
    in.charger0_mc = 28000;
    in.usb_valid = 1u;
    in.usb_mc = 60500;
    sheng_ct_step(&ct, &in, &out);
    ct.applied_level = 15;
    ct.applied_fcc_ua = 300000u;
    in.battery_mc = SHENG_CT_TEMP_NONE;
    in.board_valid = 0u;
    in.usb_valid = 0u;
    in.usb_mc = SHENG_CT_TEMP_NONE;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.thermal_level == 15u && out.fcc_ua == 300000u);

    /* R3 M1: shorten_timeout_ms works for bypass-only sleep and never extends original deadline. */
    sheng_bat_sleep_init(&ss, 0u); /* chargeThermalEnabled = 0 (bypass-only!) */
    sheng_battmgr_init(&b);
    sheng_bat_sleep_on_channel_up(&ss, &b, 5000u);
    sheng_bat_sleep_request_sleep(&ss, 5000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 5005u, SHENG_BAT_BYPASS_PENDING, &cancelled);
    CHECK(sheng_bat_sleep_shorten_timeout_ms(&ss, 5010u, 7010u, 2000u) == SHENG_BAT_SLEEP_REQ_TIMEOUT_MS);
    CHECK(sheng_bat_sleep_shorten_timeout_ms(&ss, 5000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS - 20u,
                                             7000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS - 20u, 2000u) == 20u); /* clamped to remaining deadline */
    CHECK(sheng_bat_sleep_shorten_timeout_ms(&ss, 5010u, 5060u, 2000u) == 50u); /* never extends 50 ms to req timeout */

    /* R3 M2: sheng_battmgr_send_failed() returns BmCycleDone on 3rd failure of last normal GET prop. */
    sheng_battmgr_init(&b);
    b.cursor = BmFields - 1;
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    CHECK(sheng_battmgr_send_failed(&b) == BmIgnored);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    CHECK(sheng_battmgr_send_failed(&b) == BmIgnored);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    CHECK(sheng_battmgr_send_failed(&b) == BmCycleDone);
}

static void test_r4_adsp_cancel_again_and_terminal_sticky(void) {
    /* B4-1: MsgSending + cancel + Again must DROP, never re-queue. */
    ShengAdspMsgMeta m = {0};
    m.length = 24u;
    m.state = SHENG_ADSP_MSG_SENDING;
    m.epoch = 3u;
    m.tag = 7u;
    m.req_id = 11u;
    m.deadline_ms = 2000u;
    int cur = 0;
    CHECK(sheng_adsp_msg_request_cancel(&m, 7u, 0u, 0, 11u, &cur) == 1);
    CHECK(m.cancel_pending == 1u && cur == SHENG_ADSP_CANCEL_IN_FLIGHT);
    CHECK(sheng_adsp_msg_after_send(&m, SHENG_ADSP_SEND_AGAIN, 1, 3u, 1500u) == SHENG_ADSP_AFTER_DROP);
    CHECK(m.state == SHENG_ADSP_MSG_CANCELLED && m.length == 0u);

    /* I4-7: deadline expiry at submit drops even without cancel. */
    ShengAdspMsgMeta d = {0};
    d.length = 16u;
    d.state = SHENG_ADSP_MSG_SENDING;
    d.epoch = 2u;
    d.tag = 5u;
    d.deadline_ms = 1000u;
    CHECK(sheng_adsp_msg_after_send(&d, SHENG_ADSP_SEND_AGAIN, 1, 2u, 1000u) == SHENG_ADSP_AFTER_DROP);

    /* B4-2: FAILED sticky — evaluate must not re-arm bypass or ACK after reconnect. */
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    uint64_t cancelled = 0;
    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);
    const uint64_t g = sheng_bat_sleep_request_sleep(&ss, 1000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1005u, SHENG_BAT_BYPASS_PENDING, &cancelled);
    /* Exhaust thermal retries with sync failures. */
    for (int i = 0; i < 3; ++i) {
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        sheng_battmgr_send_failed(&b);
    }
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1100u, SHENG_BAT_BYPASS_PENDING) == SHENG_BAT_SLEEP_FAILED);
    CHECK(sheng_bat_sleep_gen_is_terminal(&ss, g) == 1);
    /* Evaluate again with bypass still pending must NOT revive bypass_needed. */
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1110u, SHENG_BAT_BYPASS_PENDING) == SHENG_BAT_SLEEP_FAILED);
    CHECK(ss.bypass_needed == 0u);
    /* Reconnect must not republish PENDING/ACKED. */
    sheng_bat_sleep_on_channel_down(&ss, &b);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g) == SHENG_BAT_SLEEP_FAILED);
    sheng_battmgr_init(&b);
    CHECK(sheng_bat_sleep_on_channel_up(&ss, &b, 1200u) == 0);
    b.valid |= (UINT64_C(1) << BmSmartChg);
    b.value[BmSmartChg] = 0;
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1210u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_FAILED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g) == SHENG_BAT_SLEEP_FAILED);

    /* I4-6: sync_pm defers when deadline gen not published yet. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_bat_sleep_on_channel_up(&ss, &b, 2000u);
    /* Manually publish desired sleep gen without deadline fields. */
    const uint64_t next = sheng_bat_sleep_request_sleep(&ss, 2000u);
    __atomic_store_n(&ss.pm_deadline_gen, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&ss.pm_deadline_ms, 0u, __ATOMIC_RELEASE);
    const uint32_t defer = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK((defer & SHENG_BAT_SLEEP_ACT_DEFER) != 0u);
    CHECK(ss.applied_gen != next);
    CHECK((defer & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) == 0u);
    __atomic_store_n(&ss.pm_deadline_ms, 2350u, __ATOMIC_RELEASE);
    __atomic_store_n(&ss.pm_deadline_gen, next, __ATOMIC_RELEASE);
    const uint32_t applied = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    CHECK((applied & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
    CHECK(ss.applied_gen == next && ss.release_deadline_ms == 2350u);
    (void)resp;
}

static void test_r4_restored_r2_boundaries(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];
    uint64_t cancelled = 0;

    /* R2 gap: third try still in-flight keeps PENDING before reply. */
    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);
    const uint64_t g1 = sheng_bat_sleep_request_sleep(&ss, 1000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    for (int i = 0; i < 2; ++i) {
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        sheng_battmgr_send_failed(&b);
    }
    CHECK(sheng_battmgr_next(&b, req) == 24u); /* 3rd try in flight */
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1010u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g1) == SHENG_BAT_SLEEP_PENDING);

    /* R2 gap: deadline-1 stays PENDING, deadline publishes TIMED_OUT. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_battmgr_init(&b);
    const uint64_t g2 = sheng_bat_sleep_request_sleep(&ss, 2000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    const uint64_t dl = ss.release_deadline_ms;
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, dl - 1u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, dl, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g2) == SHENG_BAT_SLEEP_TIMED_OUT);

    /* R2 gap: sleep disconnect, reconnect, replay, ACK. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3000u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_battmgr_init(&b);
    const uint64_t g3 = sheng_bat_sleep_request_sleep(&ss, 3000u);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3005u, SHENG_BAT_BYPASS_NONE, &cancelled);
    sheng_bat_sleep_on_channel_down(&ss, &b);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g3) == SHENG_BAT_SLEEP_CHANNEL_DOWN);
    sheng_battmgr_init(&b);
    CHECK(sheng_bat_sleep_on_channel_up(&ss, &b, 3050u) == 1);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 3060u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_ACKED);

    /* R2 gap: USB-only protection across sleep, clear at 55C. */
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&ct);
    in.external = 1u; in.panel_off = 0u; in.dt_ms = SHENG_CT_POLL_MS; in.max_level = 15u;
    in.battery_mc = 35000; in.board_valid = 1u;
    in.quiet_mc = 28000; in.cpu_mc = 28000; in.wifi_mc = 28000; in.charger0_mc = 28000;
    in.usb_valid = 1u; in.usb_mc = 60500;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 1u && out.fcc_ua == 1000000u);
    sheng_ct_prepare_sleep(&ct);
    CHECK(ct.usb_hot == 1u);
    in.usb_mc = 56000; /* still in hysteresis */
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 1u && out.fcc_ua == 1000000u);
    in.usb_mc = 55000; /* clear threshold */
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 0u);

    /* I4-2: ambiguous stale SET must not queue verify for a superseded wanted value. */
    sheng_battmgr_init(&b);
    b.fcc_set_ambiguous = 1u;
    b.fcc_req_gen = 1u;
    sheng_battmgr_set_fcc_ua(&b, 22000000u);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    /* Wake changes target before reply. */
    b.fcc_req_gen = 2u;
    sheng_battmgr_set_fcc_ua(&b, 1000000u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 22000000u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.fcc_verify_queued == 0u); /* stale send-gen must not preempt */
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 20) == 1000000u);
}


static void test_r5_audit_fixes(void) {
    /* B5-1: FastRPC wire ctx = ((seq << 16) | pd) — verify wire ctx matching rejects raw stage & wrong pd. */
    {
        const uint64_t ctx1 = ((uint64_t)1u << 16) | 0u; /* attach_pd(1): 0x00010000 */
        const uint64_t ctx4 = ((uint64_t)4u << 16) | 2u; /* attach_sns(4): 0x00040002 */
        CHECK(ctx1 == 0x00010000u && ctx1 != 1u);
        CHECK(ctx4 == 0x00040002u && ctx4 != 4u);
        uint32_t txInFlight = 1u;
        uint64_t txCtx = ctx1;
        CHECK(!(txInFlight && 1u == txCtx));          /* raw stage 1 rejected */
        CHECK(!(txInFlight && 0x00010002u == txCtx)); /* wrong pd rejected */
        CHECK(txInFlight && ctx1 == txCtx);           /* exact wire ctx accepted */
        txInFlight = 0u; txCtx = 0u;
        CHECK(!(txInFlight && ctx1 == txCtx));        /* duplicate reply rejected */
    }

    /* B5-2: late GET drain MUST return BmIgnored while keeping current GET in flight. */
    {
        ShengBattmgr b;
        uint8_t req[64], resp[24];
        sheng_battmgr_init(&b);
        sheng_battmgr_set_thermal_level(&b, 0);
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        /* Timeout -> ambiguous -> retry SET reply queues verify GET */
        sheng_battmgr_timeout(&b);
        CHECK(b.thermal_set_ambiguous == 1u);
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        CHECK(b.thermal_verify_queued == 1u);
        /* Simulate a stale late thermal GET arriving while verify GET is in flight */
        b.thermal_get_late = 1u;
        CHECK(sheng_battmgr_next(&b, req) == 24u); /* verify GET now in flight */
        CHECK(b.thermal_verify_in_flight == 1u);
        make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 12u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        /* Current verify GET MUST STILL be in flight! */
        CHECK(b.thermal_verify_in_flight == 1u);
        CHECK(b.thermal_get_late == 0u);
        /* Now real verify reply arrives -> BmAnswer */
        make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        CHECK(b.thermal_verify_in_flight == 0u);
        CHECK(b.thermal_acked == 0);

        /* Also test late BmTemperature GET drain returns BmIgnored and preserves in_flight. */
        sheng_battmgr_init(&b);
        sheng_battmgr_refresh(&b, 1);
        uint32_t tempProp = 0u;
        for (int i = 0; i < 64; i++) {
            uint32_t n = sheng_battmgr_next(&b, req);
            CHECK(n > 0u);
            if (b.cursor == BmTemperature) {
                tempProp = le32_u(req + 16);
                break;
            }
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        CHECK(b.cursor == BmTemperature && b.in_flight == 1u && tempProp != 0u);
        b.temp_get_late = 1u;
        make_bat_get_resp(resp, tempProp, 3000u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        CHECK(b.in_flight == 1u && b.temp_get_late == 0u);
    }

    /* B5-3: MsgSending cancel returns CANCEL_IN_FLIGHT + mark_in_flight_ambiguous prevents false wake ACK. */
    {
        ShengAdspMsgMeta m = {};
        m.length = 24u;
        m.state = SHENG_ADSP_MSG_SENDING;
        m.tag = 5u;
        m.req_id = 99u;
        int cur = 0;
        CHECK(sheng_adsp_msg_request_cancel(&m, 5u, 0u, 0, 99u, &cur) == 1);
        CHECK(cur == SHENG_ADSP_CANCEL_IN_FLIGHT);
        CHECK(m.cancel_pending == 1u);

        ShengBattmgr b;
        uint8_t req[64], resp[24];
        sheng_battmgr_init(&b);
        sheng_battmgr_set_thermal_level(&b, 0);
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        /* Mark ambiguous instead of send_failed because packet was already MsgSending */
        sheng_battmgr_mark_in_flight_ambiguous(&b);
        /* Wake now wants level 14 */
        sheng_battmgr_set_thermal_level(&b, 14);
        /* Late echo of level 0 arrives: echoed (0) != thermal_wanted (14) -> MUST NOT ACK 14! */
        make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        CHECK(b.thermal_acked != 14);
        CHECK(b.thermal_wanted == 14);
    }

    /* I5-1: verify mismatch followed by target change must NOT leak drained count into thermal_get_late. */
    {
        ShengBattmgr b;
        uint8_t req[64], resp[24];
        sheng_battmgr_init(&b);
        sheng_battmgr_set_thermal_level(&b, 0);
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        sheng_battmgr_timeout(&b);
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        CHECK(b.thermal_verify_queued == 1u);
        b.thermal_get_late = 1u;
        CHECK(sheng_battmgr_next(&b, req) == 24u); /* verify GET */
        /* Drain the 1 late GET */
        make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 9u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        CHECK(b.thermal_get_late == 0u);
        /* Real verify returns mismatch (still 9 != 0) */
        make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 9u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        CHECK(b.thermal_get_late == 0u);
        /* Target changes to 14 -> must NOT resurrect phantom thermal_get_late! */
        sheng_battmgr_set_thermal_level(&b, 14);
        CHECK(b.thermal_get_late == 0u);
    }

    /* I5-4 & I5-10: fresh deadline stale check + SHENG_ADSP_SEND_FAIL always drops. */
    {
        ShengAdspMsgMeta m = {};
        m.length = 24u;
        m.state = SHENG_ADSP_MSG_SENDING;
        m.epoch = 1u;
        m.deadline_ms = 5000u;
        CHECK(sheng_adsp_msg_is_stale(&m, 1, 1u, 5000u) == 1);
        CHECK(sheng_adsp_msg_is_stale(&m, 1, 1u, 4999u) == 0);
        CHECK(sheng_adsp_msg_after_send(&m, SHENG_ADSP_SEND_FAIL, 1, 1u, 4000u) == SHENG_ADSP_AFTER_DROP);
        ShengAdspMsgMeta m2 = {};
        m2.length = 24u;
        m2.state = SHENG_ADSP_MSG_SENDING;
        m2.epoch = 1u;
        m2.deadline_ms = 5000u;
        CHECK(sheng_adsp_msg_after_send(&m2, SHENG_ADSP_SEND_AGAIN, 1, 1u, 4000u) == SHENG_ADSP_AFTER_KEEP);
    }

    /* I5-5: atomic CAS arbitration between PM TIMED_OUT and workloop ACKED. */
    {
        ShengBatterySleepState ss;
        sheng_bat_sleep_init(&ss, 1u);
        uint64_t gen = sheng_bat_sleep_request_sleep(&ss, 1000u);
        /* Case A: PM wins TIMED_OUT first -> workloop publish(ACKED) MUST NOT overwrite! */
        CHECK(sheng_bat_sleep_mark_expired(&ss, gen) == SHENG_BAT_SLEEP_TIMED_OUT);
        sheng_bat_sleep_publish(&ss, gen, SHENG_BAT_SLEEP_ACKED);
        CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen) == SHENG_BAT_SLEEP_TIMED_OUT);
        CHECK(ss.last_outcome == SHENG_BAT_SLEEP_TIMED_OUT);

        /* Case B: workloop wins ACKED first -> PM mark_expired() sees ACKED! */
        sheng_bat_sleep_request_wake(&ss);
        uint64_t gen2 = sheng_bat_sleep_request_sleep(&ss, 2000u);
        sheng_bat_sleep_publish(&ss, gen2, SHENG_BAT_SLEEP_ACKED);
        CHECK(sheng_bat_sleep_mark_expired(&ss, gen2) == SHENG_BAT_SLEEP_ACKED);
        CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen2) == SHENG_BAT_SLEEP_ACKED);
    }

    /* I5-6 & I5-8: combined thermal+bypass reconnect, saved GLOBAL mode=2, manual limit guard, coalesced save. */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 1u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.charge_thermal_enabled = 1u;
        ss.channel_up = 1u;
        /* Simulate active GLOBAL (mode=2) auto bypass */
        bm.smart_chg_last_mode = bm.smart_chg_mode = 2u;
        bm.charge_suspended_by_us = 1u;
        /* Coalesced down+up BEFORE WillSleep: save_on_reconnect preserves mode=2 & bypass_reconnected, NO CHANNEL_DOWN */
        sheng_bat_sleep_save_on_reconnect(&ss, &bm);
        CHECK(ss.bypass_saved_mode == 2u);
        CHECK(ss.bypass_reconnected == 1u);
        CHECK(ss.release_channel_downs == 0u);
        /* Enter sleep while both thermal & bypass need release */
        uint64_t gen = sheng_bat_sleep_request_sleep(&ss, 3000u);
        (void)gen;
        uint64_t cgen = 0u;
        uint32_t act = sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 3000u, SHENG_BAT_BYPASS_PENDING, &cgen);
        CHECK((act & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
        CHECK(ss.bypass_reconnected == 1u); /* I5-6B: NOT wiped on enter! */
        CHECK(ss.release_needed == 1u && ss.bypass_needed == 1u);
        /* Re-init bm as if GLINK reconnected during sleep, then call on_channel_up() */
        sheng_bat_sleep_save_on_reconnect(&ss, &bm);
        sheng_battmgr_init(&bm);
        CHECK(sheng_bat_sleep_on_channel_up(&ss, &bm, 3000u) == 1);
        /* BOTH thermal release AND bypass clear (with saved GLOBAL mode=2!) must be queued! */
        CHECK(bm.thermal_wanted == 0);
        CHECK(bm.suspend_wanted == 0);
        CHECK(bm.smart_chg_mode == 2u);

        /* Manual charge limit (is_manual=1) must NOT be overwritten by force_clear_smart_chg! */
        sheng_battmgr_init(&bm);
        sheng_battmgr_set_charge_limit(&bm, 80u);
        sheng_battmgr_force_clear_smart_chg(&bm, 2u);
        CHECK(bm.suspend_wanted == -1);
    }

    /* I5-11: ACT_DEFER must not consume generation or emit ENTERED_SLEEP until deadline is published. */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 1u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        ss.charge_thermal_enabled = 1u;
        /* Simulate PM having bumped pm_desired without yet storing pm_deadline_ms */
        const uint64_t g = 1u;
        __atomic_store_n(&ss.pm_desired, (g << 1) | 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&ss.pm_deadline_ms, 0u, __ATOMIC_RELEASE);
        uint64_t cgen = 0u;
        uint32_t defer = sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 5000u, SHENG_BAT_BYPASS_NONE, &cgen);
        CHECK((defer & SHENG_BAT_SLEEP_ACT_DEFER) != 0u);
        CHECK((defer & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) == 0u);
        CHECK(ss.applied_gen != g);
        /* Once deadline + deadline_gen are published, next sync_pm consumes it cleanly */
        __atomic_store_n(&ss.pm_deadline_ms, 6500u, __ATOMIC_RELEASE);
        __atomic_store_n(&ss.pm_deadline_gen, g, __ATOMIC_RELEASE);
        uint32_t ok = sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 5000u, SHENG_BAT_BYPASS_NONE, &cgen);
        CHECK((ok & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
        CHECK(ss.applied_gen == g);
    }
}

static void test_r6_audit_fixes(void) {
    /* B6-1: wake MUST clear release_deadline_ms; normal thermal/FCC/smart_chg writes MUST carry deadline=0
     * and remain non-stale even long after prior sleep deadline passed! */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 1u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        uint64_t cgen = 0u;
        (void)sheng_bat_sleep_request_sleep(&ss, 1000u);
        CHECK((sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 1000u, SHENG_BAT_BYPASS_NONE, &cgen) &
               SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
        CHECK(ss.release_deadline_ms == 1000u + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS);
        /* Wake at 2000ms (past prior deadline) */
        sheng_bat_sleep_request_wake(&ss);
        CHECK((sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cgen) &
               SHENG_BAT_SLEEP_ACT_WOKE) != 0u);
        CHECK(ss.release_deadline_ms == 0u);
        /* All 3 normal policy writes (thermal 14, FCC 1A, smart_chg enable) with kNormalWriteTag & deadline=0 */
        const uint64_t normalTag = UINT64_C(1) << 62;
        const uint64_t desired = __atomic_load_n(&ss.pm_desired, __ATOMIC_ACQUIRE);
        for (int kind = 0; kind < 3; ++kind) {
            ShengAdspMsgMeta m = {};
            m.length = 24u;
            m.state = SHENG_ADSP_MSG_QUEUED;
            m.epoch = 1u;
            m.tag = normalTag; /* T8-3/I8-4: bare gen-0 pre-sleep tag MUST be rejected after wake! */
            m.req_id = (uint64_t)(10 + kind);
            m.deadline_ms = 0u; /* isSleepTagged == false -> deadline 0 */
            CHECK(sheng_adsp_msg_is_stale(&m, 1, 1u, 2000u) == 0);
            CHECK(sheng_adsp_msg_tag_valid(&m, desired, normalTag) == 0);
            m.tag = normalTag | (ss.applied_gen & SHENG_BAT_SLEEP_GEN_MASK);
            CHECK(sheng_adsp_msg_tag_valid(&m, desired, normalTag) == 1);
        }
    }

    /* B6-2 & I6-9C: truly lost GET reply drains at most once and NEVER enters an infinite drop loop;
     * also verify unsolicited late BmTemperature arriving while waiting for another property is drained! */
    {
        ShengBattmgr b;
        uint8_t req[64], resp[24];
        sheng_battmgr_init(&b);
        sheng_battmgr_refresh(&b, 1);
        uint32_t tempProp = 0u;
        for (int i = 0; i < 64; ++i) {
            uint32_t n = sheng_battmgr_next(&b, req);
            CHECK(n > 0u);
            if (b.cursor == BmTemperature) { tempProp = le32_u(req + 16); break; }
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4); /* echo exact GET opcode (BAT/USB/WLS) */
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        CHECK(b.cursor == BmTemperature && tempProp != 0u);
        /* GET A times out (reply truly lost on wire!) */
        sheng_battmgr_timeout(&b);
        CHECK(b.temp_get_late == 1u);
        /* Unsolicited late temperature reply while cursor is on another property drains cleanly */
        CHECK(b.cursor != BmTemperature);
        make_bat_get_resp(resp, tempProp, 2900u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        CHECK(b.temp_get_late == 0u);

        /* Now test truly lost GET A -> GET B's normal reply drained -> GET B times out -> GET C SUCCEEDS! */
        sheng_battmgr_init(&b);
        sheng_battmgr_refresh(&b, 1);
        for (int i = 0; i < 64; ++i) {
            CHECK(sheng_battmgr_next(&b, req) > 0u);
            if (b.cursor == BmTemperature) break;
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4); /* echo exact GET opcode (BAT/USB/WLS) */
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        sheng_battmgr_timeout(&b); /* GET A lost -> temp_get_late=1 */
        CHECK(b.temp_get_late == 1u);
        /* Finish cycle 1 and start cycle 2 up to BmTemperature (GET B) */
        for (int i = 0; i < 64; ++i) {
            uint32_t n = sheng_battmgr_next(&b, req);
            if (!n) { sheng_battmgr_refresh(&b, 1); n = sheng_battmgr_next(&b, req); }
            CHECK(n > 0u);
            if (b.cursor == BmTemperature) break;
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4); /* echo exact GET opcode (BAT/USB/WLS) */
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        CHECK(b.cursor == BmTemperature && b.in_flight == 1u && b.temp_get_late == 1u);
        /* B8-2 / T8-1: Strict FIFO A->B->C->D proof — timeout NEVER clears late debt!
         * A times out (late=1) -> B drains A & times out (late=1, strike 1) ->
         * C drains B & times out (late=1, strike 2, get_resync_needed=1!) ->
         * D arrives: C's late reply (3150) is STILL drained as BmIgnored (NEVER accepted as D!),
         * and D's real reply (3250) is accepted cleanly! */
        make_bat_get_resp(resp, tempProp, 3100u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        CHECK(b.in_flight == 1u && b.temp_get_late == 0u && b.temp_get_drain_hit == 1u);
        sheng_battmgr_timeout(&b);
        CHECK(b.temp_get_late == 1u && b.temp_get_drain_hit == 0u && b.temp_get_lost_strikes == 1u);
        for (int i = 0; i < 64; ++i) {
            uint32_t n = sheng_battmgr_next(&b, req);
            if (!n) { sheng_battmgr_refresh(&b, 1); n = sheng_battmgr_next(&b, req); }
            CHECK(n > 0u);
            if (b.cursor == BmTemperature) break;
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        CHECK(b.cursor == BmTemperature && b.in_flight == 1u && b.temp_get_late == 1u);
        make_bat_get_resp(resp, tempProp, 3120u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        sheng_battmgr_timeout(&b);
        /* B8-2: even after 2 consecutive drain-hit timeouts, temp_get_late MUST stay 1 and get_resync_needed==1! */
        CHECK(b.temp_get_late == 1u && b.temp_get_lost_strikes == 2u && sheng_battmgr_needs_resync(&b) == 1);
        for (int i = 0; i < 64; ++i) {
            uint32_t n = sheng_battmgr_next(&b, req);
            if (!n) { sheng_battmgr_refresh(&b, 1); n = sheng_battmgr_next(&b, req); }
            CHECK(n > 0u);
            if (b.cursor == BmTemperature) break;
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        /* C's late reply (3150) arrives during D -> MUST BE DRAINED as BmIgnored! */
        make_bat_get_resp(resp, tempProp, 3150u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        CHECK(b.in_flight == 1u && b.value[BmTemperature] != 3150);
        /* D's real reply (3250) arrives -> ACCEPTED! */
        make_bat_get_resp(resp, tempProp, 3250u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        CHECK(b.value[BmTemperature] == 3250);
    }

    /* I6-9A (B5-1): real QcomFastrpcProto.h builders & qcom_fastrpc_parse_rsp() wire ctx verification! */
    {
        uint8_t page[QCOM_FASTRPC_PAGE_SIZE] = {};
        QcomFastrpcMsg m1 = {}, m4 = {};
        CHECK(qcom_fastrpc_build_attach_pd(page, 0x80000000ULL, 1u, 0u, 0u, &m1) == 0);
        CHECK(qcom_fastrpc_build_attach_sns(page, 0x80000000ULL, 4u, 0u, &m4) == 0);
        CHECK(m1.ctx == 0x00010000ULL && m4.ctx == 0x00040002ULL);
        /* Build real wire response packets and parse with qcom_fastrpc_parse_rsp() */
        uint8_t rsp[16] = {};
        uint64_t rctx = 0u;
        int32_t rv = -1;
        /* Wire response with raw stage 1 (wrong!) */
        rsp[0] = 1u;
        CHECK(qcom_fastrpc_parse_rsp(rsp, sizeof rsp, &rctx, &rv) == 0);
        CHECK(rctx == 1ULL && rctx != m1.ctx);
        /* Wire response with exact m1.ctx = 0x00010000 and rv = 0 */
        memset(rsp, 0, sizeof rsp);
        rsp[2] = 1u; /* little-endian 0x00010000 */
        CHECK(qcom_fastrpc_parse_rsp(rsp, sizeof rsp, &rctx, &rv) == 0);
        CHECK(rctx == m1.ctx && rv == 0);
        /* Wire response with exact m4.ctx = 0x00040002 */
        memset(rsp, 0, sizeof rsp);
        rsp[0] = 2u; rsp[2] = 4u; /* little-endian 0x00040002 */
        CHECK(qcom_fastrpc_parse_rsp(rsp, sizeof rsp, &rctx, &rv) == 0);
        CHECK(rctx == m4.ctx && rv == 0);
    }

    /* I6-9B (B5-3) + M6-2: full MsgSending + cancel (IN_FLIGHT) + after_send(OK) + wake level 14 cannot be
     * falsely ACKed by echoed=0, AND mark_ambiguous + timeout does NOT double-count thermal_late_pending! */
    {
        ShengAdspMsgMeta m = {};
        m.length = 24u;
        m.state = SHENG_ADSP_MSG_SENDING;
        m.epoch = 1u;
        m.tag = 5u;
        m.req_id = 77u;
        int cur = 0;
        CHECK(sheng_adsp_msg_request_cancel(&m, 5u, 0u, 0, 77u, &cur) == 1);
        CHECK(cur == SHENG_ADSP_CANCEL_IN_FLIGHT && m.cancel_pending == 1u);
        /* Wire send actually succeeded (QcomGlinkOk) -> DEQUEUE */
        CHECK(sheng_adsp_msg_after_send(&m, SHENG_ADSP_SEND_OK, 1, 1u, 1000u) == SHENG_ADSP_AFTER_DEQUEUE);

        ShengBattmgr b;
        uint8_t req[64], resp[24];
        sheng_battmgr_init(&b);
        sheng_battmgr_set_thermal_level(&b, 0);
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        sheng_battmgr_mark_in_flight_ambiguous(&b);
        CHECK(b.thermal_late_pending == 1u && b.thermal_in_flight_ambig == 1u);
        /* M6-2: if that same request then times out, thermal_late_pending MUST stay 1 (no double-count!) */
        sheng_battmgr_timeout(&b);
        CHECK(b.thermal_late_pending == 1u);
        /* Wake now sends level 14 */
        sheng_battmgr_set_thermal_level(&b, 14);
        CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 20) == 14u);
        /* Late echo of level 0 arrives -> MUST NOT ACK 14 and MUST queue verify for 14! */
        make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        CHECK(b.thermal_acked == -1 && b.thermal_verify_queued == 1u && b.thermal_verify_target == 14u);
    }

    /* I6-1: stale cached BmSmartChg==0 is invalidated on enable/disable/clear_fault! */
    {
        ShengBattmgr b;
        sheng_battmgr_init(&b);
        b.value[BmSmartChg] = 0;
        b.valid |= UINT64_C(1) << BmSmartChg;
        b.charge_limit_faulted = 1u;
        sheng_battmgr_clear_charge_limit_fault(&b);
        CHECK(b.charge_limit_faulted == 0u);
        CHECK(((b.valid >> BmSmartChg) & 1u) == 0u); /* old cached 0 invalidated! */
    }

    /* I6-2: awake-reconnect then later-sleep queues force_clear_smart_chg on sleep entry;
     * manual charge_limit_pct==80 does NOT set bypass_reconnected or block sleep! */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 0u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        bm.smart_chg_last_mode = bm.smart_chg_mode = 2u;
        bm.charge_suspended_by_us = 1u;
        /* Disconnect while awake */
        sheng_bat_sleep_save_on_reconnect(&ss, &bm);
        CHECK(ss.bypass_reconnected == 1u && ss.bypass_saved_mode == 2u);
        sheng_battmgr_init(&bm);
        /* Reconnect while still awake (on_channel_up returns 0 because !sleeping) */
        CHECK(sheng_bat_sleep_on_channel_up(&ss, &bm, 1000u) == 0);
        /* Later WillSleep arrives with channel already up -> sync_pm MUST queue force_clear_smart_chg NOW! */
        uint64_t cgen = 0u;
        (void)sheng_bat_sleep_request_sleep(&ss, 2000u);
        CHECK((sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 2000u, SHENG_BAT_BYPASS_PENDING, &cgen) &
               SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
        CHECK(bm.suspend_wanted == 0 && bm.smart_chg_mode == 2u);

        /* Preserve the hardware obligation while manual policy still allows sleep. */
        sheng_bat_sleep_init(&ss, 0u);
        sheng_battmgr_init(&bm);
        ss.channel_up = 1u;
        sheng_battmgr_set_charge_limit_source(&bm, 80u, 1u);
        bm.charge_suspended_by_us = 1u;
        sheng_bat_sleep_save_on_reconnect(&ss, &bm);
        CHECK(ss.bypass_reconnected == 1u);
        (void)sheng_bat_sleep_request_sleep(&ss, 3000u);
        CHECK((sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 3000u, SHENG_BAT_BYPASS_NONE, &cgen) &
               SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
        CHECK(ss.bypass_needed == 0u);
    }

    /* I6-3 & I6-4: tag_valid drops kNormalWriteTag on WillSleep + cancel_req_id distinguishes REMOVED vs IN_FLIGHT */
    {
        const uint64_t normalTag = UINT64_C(1) << 62;
        ShengAdspMsgMeta m = {};
        m.length = 24u;
        m.state = SHENG_ADSP_MSG_QUEUED;
        m.tag = normalTag | 2ULL; /* pre-sleep awake gen 2 */
        m.req_id = 42u;
        const uint64_t pmSleepGen3 = (3ULL << 1) | 1ULL;
        const uint64_t pmWakeGen4 = (4ULL << 1) | 0ULL;
        CHECK(sheng_adsp_msg_tag_valid(&m, pmSleepGen3, normalTag) == 0); /* normal write blocked by WillSleep */
        CHECK(sheng_adsp_msg_tag_valid(&m, pmWakeGen4, normalTag) == 0);  /* I7-5: stale pre-sleep gen 2 STILL blocked after coalesced wake! */
        m.tag = normalTag | 4ULL; /* fresh awake gen 4 */
        CHECK(sheng_adsp_msg_tag_valid(&m, pmWakeGen4, normalTag) == 1);  /* current awake gen 4 allowed */
        m.tag = 3u; /* sleep gen 3 packet */
        CHECK(sheng_adsp_msg_tag_valid(&m, pmSleepGen3, normalTag) == 1);
        CHECK(sheng_adsp_msg_tag_valid(&m, pmWakeGen4, normalTag) == 0);  /* stale sleep packet blocked by wake */

        CHECK(sheng_adsp_msg_request_cancel_req_id(&m, 42u) == SHENG_ADSP_CANCEL_REMOVED);
        CHECK(m.state == SHENG_ADSP_MSG_CANCELLED && m.length == 0u);
        m.length = 24u; m.state = SHENG_ADSP_MSG_SENDING; m.req_id = 43u;
        CHECK(sheng_adsp_msg_request_cancel_req_id(&m, 43u) == SHENG_ADSP_CANCEL_IN_FLIGHT);
        CHECK(m.cancel_pending == 1u);
    }

    /* I6-5: publish rejects older-gen rollback, mark_expired does NOT set pm_expired_gen on ACKED loss,
     * and evaluate() drives full timeout side effects when PM wins TIMED_OUT! */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 1u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        uint64_t g1 = sheng_bat_sleep_request_sleep(&ss, 1000u);
        sheng_bat_sleep_request_wake(&ss);
        uint64_t g3 = sheng_bat_sleep_request_sleep(&ss, 2000u);
        CHECK(sheng_bat_sleep_mark_expired(&ss, g3) == SHENG_BAT_SLEEP_TIMED_OUT);
        /* Older gen g1 publish MUST NOT roll back pm_status from (g3, TIMED_OUT)! */
        CHECK(sheng_bat_sleep_publish(&ss, g1, SHENG_BAT_SLEEP_IDLE) == SHENG_BAT_SLEEP_TIMED_OUT);
        CHECK(sheng_bat_sleep_quiesce_poll(&ss, g3) == SHENG_BAT_SLEEP_TIMED_OUT);

        /* Workloop wins ACKED -> PM mark_expired MUST NOT set pm_expired_gen to g5! */
        sheng_bat_sleep_request_wake(&ss);
        uint64_t g5 = sheng_bat_sleep_request_sleep(&ss, 3000u);
        CHECK(sheng_bat_sleep_publish(&ss, g5, SHENG_BAT_SLEEP_ACKED) == SHENG_BAT_SLEEP_ACKED);
        CHECK(sheng_bat_sleep_mark_expired(&ss, g5) == SHENG_BAT_SLEEP_ACKED);
        CHECK(__atomic_load_n(&ss.pm_expired_gen, __ATOMIC_ACQUIRE) != g5);

        /* PM wins TIMED_OUT right before evaluate() publishes ACKED -> evaluate() runs timeout side effects! */
        sheng_bat_sleep_init(&ss, 1u);
        sheng_battmgr_init(&bm);
        ss.channel_up = 1u;
        uint64_t cgen = 0u;
        uint64_t g = sheng_bat_sleep_request_sleep(&ss, 4000u);
        CHECK((sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 4000u, SHENG_BAT_BYPASS_NONE, &cgen) &
               SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
        /* Simulate PM winning TIMED_OUT before evaluate() */
        CHECK(sheng_bat_sleep_mark_expired(&ss, g) == SHENG_BAT_SLEEP_TIMED_OUT);
        /* Force thermal_acked = 0 and fcc_acked = 22A so evaluate() tries to publish ACKED */
        bm.thermal_acked = 0;
        bm.fcc_acked = SHENG_CT_FCC_DEFAULT_UA;
        CHECK(sheng_bat_sleep_evaluate(&ss, &bm, 4100u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_TIMED_OUT);
        CHECK(ss.release_timeouts == 1u && ss.release_acks == 0u);
    }

    /* B7-1: auto thermal bypass (limit=60, is_manual=0) MUST NOT be mistaken for a manual user limit!
     * Disconnect/reconnect preserves bypass_reconnected=1, force_clear_smart_chg queues suspend_wanted=0,
     * and bypass-only (charge_thermal_enabled=0) sleep does NOT falsely ACK! */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 0u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        /* Production path: syncChargeLimit calls set_charge_limit_source(60, 0) for auto thermal bypass */
        sheng_battmgr_set_charge_limit_source(&bm, 60u, 0u);
        bm.charge_suspended_by_us = 1u;
        bm.smart_chg_last_mode = bm.smart_chg_mode = 1u;
        CHECK(bm.charge_limit_pct == 60u && bm.charge_limit_is_manual == 0u);
        /* Disconnect while auto-bypass is active -> MUST save bypass_reconnected=1! */
        sheng_bat_sleep_save_on_reconnect(&ss, &bm);
        CHECK(ss.bypass_reconnected == 1u && ss.bypass_saved_mode == 1u);
        /* Reconnect + sleep entry with charge_thermal_enabled=0 */
        sheng_battmgr_init(&bm);
        sheng_battmgr_set_charge_limit_source(&bm, 60u, 0u);
        uint64_t cgen = 0u;
        uint64_t g = sheng_bat_sleep_request_sleep(&ss, 1000u);
        CHECK((sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 1000u, SHENG_BAT_BYPASS_NONE, &cgen) &
               SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
        CHECK(ss.bypass_needed == 1u && ss.bypass_init_done == 1u);
        CHECK(bm.suspend_wanted == 0);
        /* Evaluate MUST remain PENDING (NEVER falsely ACK!) while bypass is uncleared */
        CHECK(sheng_bat_sleep_evaluate(&ss, &bm, 1100u, SHENG_BAT_BYPASS_PENDING) == SHENG_BAT_SLEEP_PENDING);
        CHECK(sheng_bat_sleep_quiesce_poll(&ss, g) == SHENG_BAT_SLEEP_PENDING);
        /* M7-2: coalesced on_channel_up() in same sleep gen MUST NOT reset suspend_tries! */
        bm.suspend_tries = 2u;
        CHECK(sheng_bat_sleep_on_channel_up(&ss, &bm, 1150u) == 1);
        CHECK(bm.suspend_tries == 2u);
        /* Without fresh BmSmartChg==0 readback after reconnect, MUST remain PENDING! */
        CHECK(sheng_bat_sleep_evaluate(&ss, &bm, 1180u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_PENDING);
        /* Once hardware readback confirms BmSmartChg==0 and disable completes -> ACKED! */
        verify_sleep_clear(&bm);
        CHECK(sheng_bat_sleep_evaluate(&ss, &bm, 1200u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_ACKED);
        CHECK(ss.bypass_reconnected == 0u && ss.release_acks == 1u);
    }

    /* B7-2: exact A -> B -> C consecutive timeout scenario:
     * A times out (late=1) -> B in-flight drains A (late=0, drain_hit=1) -> B times out (strike 1, late=1!) ->
     * C is sent -> B's late reply arrives and MUST be drained as BmIgnored (NEVER accepted as C!) ->
     * C's real reply is accepted cleanly! */
    {
        ShengBattmgr b;
        uint8_t req[64], resp[24];
        sheng_battmgr_init(&b);
        sheng_battmgr_refresh(&b, 1);
        uint32_t tempProp = 0u;
        for (int i = 0; i < 64; ++i) {
            CHECK(sheng_battmgr_next(&b, req) > 0u);
            if (b.cursor == BmTemperature) { tempProp = le32_u(req + 16); break; }
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        /* A times out */
        sheng_battmgr_timeout(&b);
        CHECK(b.temp_get_late == 1u);
        /* Advance to B */
        for (int i = 0; i < 64; ++i) {
            uint32_t n = sheng_battmgr_next(&b, req);
            if (!n) { sheng_battmgr_refresh(&b, 1); n = sheng_battmgr_next(&b, req); }
            CHECK(n > 0u);
            if (b.cursor == BmTemperature) break;
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        /* A's late reply arrives while B is in flight -> drained */
        make_bat_get_resp(resp, tempProp, 2900u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        /* B times out before B's reply arrives -> strike 1 preserves temp_get_late == 1! */
        sheng_battmgr_timeout(&b);
        CHECK(b.temp_get_late == 1u && b.temp_get_lost_strikes == 1u);
        /* Advance to C */
        for (int i = 0; i < 64; ++i) {
            uint32_t n = sheng_battmgr_next(&b, req);
            if (!n) { sheng_battmgr_refresh(&b, 1); n = sheng_battmgr_next(&b, req); }
            CHECK(n > 0u);
            if (b.cursor == BmTemperature) break;
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        /* B's late reply (3050) arrives during C -> MUST be drained as BmIgnored! */
        make_bat_get_resp(resp, tempProp, 3050u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        CHECK(b.in_flight == 1u && b.value[BmTemperature] != 3050);
        /* C's real reply (3330) arrives -> ACCEPTED and strikes reset to 0! */
        make_bat_get_resp(resp, tempProp, 3330u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
        CHECK(b.value[BmTemperature] == 3330 && b.temp_get_lost_strikes == 0u);
    }

    /* I7-1: sleep_freeze_enable prevents manual suspend_wanted=1 from dispatching during sleep */
    {
        ShengBattmgr b;
        uint8_t req[64];
        sheng_battmgr_init(&b);
        sheng_battmgr_refresh(&b, 1);
        sheng_battmgr_set_charge_limit_source(&b, 80u, 1u);
        b.suspend_wanted = 1; b.suspend_tries = 0u;
        b.sleep_freeze_enable = 1u;
        CHECK(sheng_battmgr_next(&b, req) > 0u);
        CHECK(b.suspend_in_flight < 0 && b.suspend_tries == 0u);
    }

    /* I7-2: BmSmartChg GET late reply drained after timeout so stale 0 cannot falsely clear bypass */
    {
        ShengBattmgr b;
        uint8_t req[64], resp[24];
        sheng_battmgr_init(&b);
        sheng_battmgr_refresh(&b, 1);
        uint32_t scProp = 0u;
        uint8_t scHdr[12] = {};
        for (int i = 0; i < 64; ++i) {
            CHECK(sheng_battmgr_next(&b, req) > 0u);
            if (b.cursor == BmSmartChg) { scProp = le32_u(req + 16); memcpy(scHdr, req, 12); break; }
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp, req, 4); memcpy(resp + 8, req + 8, 4);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        CHECK(b.cursor == BmSmartChg && b.in_flight == 1u);
        /* SmartChg GET A times out -> smart_chg_get_late=1 */
        sheng_battmgr_timeout(&b);
        CHECK(b.smart_chg_get_late == 1u);
        /* Advance to SmartChg GET B */
        for (int i = 0; i < 64; ++i) {
            uint32_t n = sheng_battmgr_next(&b, req);
            if (!n) { sheng_battmgr_refresh(&b, 1); n = sheng_battmgr_next(&b, req); }
            CHECK(n > 0u);
            if (b.cursor == BmSmartChg) break;
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp, req, 4); memcpy(resp + 8, req + 8, 4);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        CHECK(b.cursor == BmSmartChg && b.in_flight == 1u);
        (void)scProp;
        /* Stale reply 0 from GET A arrives -> MUST be drained as BmIgnored! */
        make_bat_get_resp(resp, SHENG_BATTMGR_SMART_CHG, 0u, 0);
        memcpy(resp, scHdr, 4); memcpy(resp + 8, scHdr + 8, 4);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        CHECK(b.in_flight == 1u && ((b.valid >> BmSmartChg) & 1u) == 0u);
        /* Fresh reply 1 from GET B arrives -> ACCEPTED! (BmSmartChg may end the cycle -> BmAnswer or BmCycleDone) */
        make_bat_get_resp(resp, SHENG_BATTMGR_SMART_CHG, 1u, 0);
        memcpy(resp, scHdr, 4); memcpy(resp + 8, scHdr + 8, 4);
        const int sc_rc = sheng_battmgr_receive(&b, resp, sizeof resp);
        CHECK(sc_rc == BmAnswer || sc_rc == BmCycleDone);
        CHECK(b.value[BmSmartChg] == 1);
    }

    /* I7-3: NEED_CLEAR preserved across wake + smart_chg_last_mode preserved across give_up_clear */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 0u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        bm.smart_chg_mode = 2u;
        bm.smart_chg_last_mode = 2u;
        bm.charge_suspended_by_us = 1u;
        uint64_t cgen = 0u;
        (void)sheng_bat_sleep_request_sleep(&ss, 1000u);
        (void)sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 1000u, SHENG_BAT_BYPASS_PENDING, &cgen);
        CHECK(ss.bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR);
        /* Wake before bypass clears -> MUST preserve bypass_reconnected=1 & bypass_saved_mode=2! */
        sheng_bat_sleep_request_wake(&ss);
        (void)sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 1100u, SHENG_BAT_BYPASS_PENDING, &cgen);
        CHECK(ss.bypass_reconnected == 1u && ss.bypass_saved_mode == 2u);
    }

    /* I7-4: send_failed() clears *_get_drain_hit so next GET timeout cleanly increments late debt */
    {
        ShengBattmgr b;
        uint8_t req[64], resp[24];
        sheng_battmgr_init(&b);
        sheng_battmgr_refresh(&b, 1);
        uint32_t tempProp = 0u;
        for (int i = 0; i < 64; ++i) {
            CHECK(sheng_battmgr_next(&b, req) > 0u);
            if (b.cursor == BmTemperature) { tempProp = le32_u(req + 16); break; }
            make_bat_get_resp(resp, le32_u(req + 16), 1u, 0);
            memcpy(resp + 8, req + 8, 4);
            sheng_battmgr_receive(&b, resp, sizeof resp);
        }
        b.temp_get_late = 1u;
        make_bat_get_resp(resp, tempProp, 3000u, 0);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
        CHECK(b.temp_get_drain_hit == 1u);
        sheng_battmgr_send_failed(&b);
        CHECK(b.temp_get_drain_hit == 0u);
    }

    /* I7-7: bypass-last ACK & FAILED both use unified commit_terminal and run timeout diagnostics
     * when PM wins TIMED_OUT CAS; stale-gen publish_ex never mutates newer gen! */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 0u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        bm.charge_suspended_by_us = 1u;
        uint64_t cgen = 0u;
        uint64_t g = sheng_bat_sleep_request_sleep(&ss, 1000u);
        (void)sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 1000u, SHENG_BAT_BYPASS_PENDING, &cgen);
        /* PM wins TIMED_OUT right before evaluate() sees SHENG_BAT_BYPASS_NONE */
        CHECK(sheng_bat_sleep_mark_expired(&ss, g) == SHENG_BAT_SLEEP_TIMED_OUT);
        CHECK(sheng_bat_sleep_evaluate(&ss, &bm, 1100u, SHENG_BAT_BYPASS_NONE) == SHENG_BAT_SLEEP_TIMED_OUT);
        CHECK(ss.release_timeouts == 1u && ss.release_acks == 0u);
    }

    /* R8 I8-2A/B: on_channel_up restores sleep_freeze_enable AND policy_cancel does NOT burn suspend_tries! */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        uint8_t req[64];
        sheng_bat_sleep_init(&ss, 0u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        uint64_t cgen = 0u;
        (void)sheng_bat_sleep_request_sleep(&ss, 1000u);
        (void)sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 1000u, SHENG_BAT_BYPASS_NONE, &cgen);
        /* Reconnect inside same sleep gen */
        sheng_battmgr_init(&bm);
        CHECK(bm.sleep_freeze_enable == 0u);
        (void)sheng_bat_sleep_on_channel_up(&ss, &bm, 1050u);
        CHECK(bm.sleep_freeze_enable == 1u);
        /* I8-2B: policy cancel of 3rd enable does NOT trigger smart_chg_fallback_clear()! */
        sheng_battmgr_init(&bm);
        sheng_battmgr_set_charge_limit_source(&bm, 80u, 1u);
        bm.suspend_wanted = 1; bm.suspend_tries = 2u;
        CHECK(sheng_battmgr_next(&bm, req) == 24u && bm.suspend_tries == 3u && bm.suspend_in_flight == 1);
        sheng_battmgr_policy_cancel_in_flight(&bm);
        CHECK(bm.suspend_in_flight == -1 && bm.suspend_tries == 2u && bm.charge_limit_faulted == 0u && bm.suspend_wanted == 1);
    }

    /* R8 I8-3A/B: manual-limit ACK does NOT falsely mark NEED_CLEAR as VERIFIED; local last_mode beats stale saved_mode! */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 0u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        ss.bypass_ctx = SHENG_BAT_BYPASS_CTX_NEED_CLEAR;
        ss.bypass_reconnected = 1u;
        /* User sets manual limit 80% -> sleep skips bypass clear and ACKs without fresh BmSmartChg==0 */
        sheng_battmgr_set_charge_limit_source(&bm, 80u, 1u);
        uint64_t cgen = 0u;
        (void)sheng_bat_sleep_request_sleep(&ss, 2000u);
        (void)sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 2000u, SHENG_BAT_BYPASS_NONE, &cgen);
        /* I8-3A: NEED_CLEAR MUST NOT be promoted to VERIFIED without fresh BmSmartChg==0! */
        CHECK(ss.bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR);
        /* I8-3B: local smart_chg_last_mode=2 (GLOBAL) beats stale saved_mode=1 (NAV)! */
        sheng_battmgr_init(&bm);
        bm.smart_chg_last_mode = 2u;
        sheng_battmgr_force_clear_smart_chg(&bm, 1u);
        CHECK(bm.smart_chg_mode == 2u);
    }

    /* R8 I8-4 / T8-3: gen-0 normal write tag is strictly rejected after coalesced sleep(1)->wake(2)! */
    {
        const uint64_t normalTag = UINT64_C(1) << 62;
        ShengAdspMsgMeta m = {};
        m.length = 24u; m.state = SHENG_ADSP_MSG_QUEUED; m.tag = normalTag | 0ULL;
        CHECK(sheng_adsp_msg_tag_valid(&m, (0ULL << 1) | 0ULL, normalTag) == 1); /* initial gen 0 ok while gen==0 */
        CHECK(sheng_adsp_msg_tag_valid(&m, (1ULL << 1) | 1ULL, normalTag) == 0); /* sleep 1 rejected */
        CHECK(sheng_adsp_msg_tag_valid(&m, (2ULL << 1) | 0ULL, normalTag) == 0); /* coalesced wake 2 STILL rejected! */
    }

    /* R8 I8-7A/C + M8-1: bypass FAILED respects PM-won TIMED_OUT; partial thermal does NOT increment release_acks;
     * real reconnect preserves sleep_bypass_tries across bm re-init! */
    {
        ShengBatterySleepState ss;
        ShengBattmgr bm;
        ShengChargeThermal ct;
        sheng_bat_sleep_init(&ss, 1u);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&ct);
        ss.channel_up = 1u;
        uint64_t cgen = 0u;
        uint64_t g = sheng_bat_sleep_request_sleep(&ss, 1000u);
        (void)sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 1000u, SHENG_BAT_BYPASS_PENDING, &cgen);
        bm.thermal_acked = 0; bm.fcc_acked = SHENG_CT_FCC_DEFAULT_UA;
        /* Thermal finishes while bypass still pending -> release_acks MUST stay 0 (I8-7C)! */
        CHECK(sheng_bat_sleep_evaluate(&ss, &bm, 1050u, SHENG_BAT_BYPASS_PENDING) == SHENG_BAT_SLEEP_PENDING);
        CHECK(ss.thermal_done == 1u && ss.release_acks == 0u);
        /* PM wins TIMED_OUT right before evaluate() sees SHENG_BAT_BYPASS_FAILED -> TIMED_OUT wins cleanly (I8-7A)! */
        CHECK(sheng_bat_sleep_mark_expired(&ss, g) == SHENG_BAT_SLEEP_TIMED_OUT);
        CHECK(sheng_bat_sleep_evaluate(&ss, &bm, 1060u, SHENG_BAT_BYPASS_FAILED) == SHENG_BAT_SLEEP_TIMED_OUT);
        CHECK(ss.release_timeouts == 1u && ss.release_failures == 0u && ss.release_acks == 0u);
        /* M8-1: real reconnect preserves sleep_bypass_tries! */
        sheng_bat_sleep_init(&ss, 0u);
        sheng_battmgr_init(&bm);
        ss.channel_up = 1u;
        bm.charge_suspended_by_us = 1u; bm.suspend_wanted = 0; bm.suspend_tries = 2u; bm.smart_chg_clear_stage = 2u;
        (void)sheng_bat_sleep_request_sleep(&ss, 2000u);
        (void)sheng_bat_sleep_sync_pm(&ss, &bm, &ct, 2000u, SHENG_BAT_BYPASS_PENDING, &cgen);
        sheng_bat_sleep_save_on_reconnect(&ss, &bm);
        CHECK(ss.sleep_bypass_tries == 2u && ss.sleep_bypass_clear_stage == 2u);
        sheng_battmgr_init(&bm);
        CHECK(sheng_bat_sleep_on_channel_up(&ss, &bm, 2050u) == 1);
        CHECK(bm.suspend_tries == 2u && bm.smart_chg_clear_stage == 2u);
    }

    /* M6-3: extreme INT32_MAX capacity and INT32_MIN current must not cause signed overflow! */
    {
        ShengBattmgr b;
        ShengBatterySnapshot snap = {};
        sheng_battmgr_init(&b);
        b.valid = (UINT64_C(1) << BmCapacity) | (UINT64_C(1) << BmCurrent);
        b.value[BmCapacity] = INT32_MAX;
        b.value[BmCurrent] = INT32_MIN;
        sheng_battmgr_snapshot(&b, &snap);
        CHECK(snap.percent == 100);
        CHECK(snap.current_ma > 0);
    }
}

int main(void) {
    test_adc5_find_and_scale();
    test_virtual_sensor_and_glitch_filter();
    test_scheme_b_screen_on();
    test_monitor_bat_all_12_steps();
    test_sic_bat_pid_all_profiles_and_jeita();
    test_battmgr_op_battery_set();
    test_thermal_bypass_v2();
    test_sleep_release_and_quiesce_pending();
    test_sleep_state_machine_and_publish_guard();
    test_sleep_coalescing_inbox_and_tx_rx_isolation();
    test_sleep_failures_bypass_and_deadline_expiry();
    test_sleep_late_ack_get_hysteresis_and_gen_wrap();
    test_r3_restored_sleep_regressions();
    test_r3_audit_fixes();
    test_r4_adsp_cancel_again_and_terminal_sticky();
    test_r4_restored_r2_boundaries();
    test_r5_audit_fixes();
    test_r6_audit_fixes();
    printf("PASS %u charge-thermal checks\n", g_checks);
    return 0;
}
#else
#include "../ShengAdsp.h"
#include "../QcomGlink.h"
#include "../ThermalProbe.h"
#include "../ShengPowerPolicy.h"
extern "C" {
#include "../ShengChargeAuth.h"
extern uint32_t cable_gen, cable_status;
}

static uint64_t nowMs;
static uint64_t chargeNowMs() { return nowMs; }
static int clientLock;
static unsigned expireOnSample;
static uint64_t adspNowMs() {
    if (expireOnSample && !--expireOnSample) {
        CHECK(clientLock == 1);
        nowMs += SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS;
    }
    return nowMs;
}
using IOSimpleLock = int;
using OSObject = void;
using IOMemoryMap = int;
using event_t = void *;
static IOSimpleLock *gClientLock = &clientLock;
static void IOSimpleLockLock(int *p) { CHECK(!*p); *p = 1; }
static void IOSimpleLockUnlock(int *p) { CHECK(*p); *p = 0; }
static void thread_wakeup(event_t) {}
static void wake(unsigned) {}
static unsigned gClientCount = 1;
static constexpr unsigned kQueue = 32, kEvSend = 16;
static QcomGlink gGlink;
template<class... Args> void noteChannel(const Args &...) {}
template<class... Args> void IOLog(const Args &...) {}
#include "adsp-production.inc"

struct IOTimerEventSource {
    uint64_t due = 0;
    void setTimeoutMS(uint32_t ms) { due = nowMs + ms; }
    void cancelTimeout() { due = 0; }
};
struct IOInterruptEventSource {
    void interruptOccurred(void *, void *, int) {}
};
#define OSDynamicCast(t, p) static_cast<t *>(p)
#define SHENG_BAT_DC
static volatile int32_t native_battery_stats[16];
static const ShengChargeCrypto kChargeCrypto = {
    [](void *, uint32_t) { abort(); },
    [](const uint8_t *, uint32_t, const uint8_t *, uint32_t, uint8_t *) { abort(); }
};
#include "battery-hooks.inc"
struct ShengBattery {
#include "battery-production.inc"
    void ucsiSend(uint32_t n) { CHECK(!n); }
    void counters() {}
    void publish() { syncChargeLimit(); }
    void updateChargeThermalTimer(bool) {}
    void stepChargeThermal(bool) {}
    void recordChargeThermalStats() {}
    uint32_t refreshIntervalMs() { return kRefreshMs; }
};

// Two GLINK endpoints, real queue and callbacks. Only advance timers explicitly.
struct Workloop {
    ShengBattery b{};
    ShengBattmgr &bm = b.bm;
    ShengBatterySleepState &pm = b.sleepState;
    ShengAdspChannel &c = gClients[0];
    Message msgs[kQueue]{};
    IOTimerEventSource request, refresh, authTimer, ucsi;
    IOInterruptEventSource event;
    IOSimpleLock ringLock = 0;
    uint32_t head[2]{}, tail[2]{};
    uint8_t fifo[2][8192]{}, storage[2][8 * 64]{};
    QcomGlink peer{};
    QcomGlinkChannel *remote;
    uint32_t sent[13]{}, sentBytes = 0;
    static void capture(void *ctx, QcomGlinkChannel *, const uint8_t *p, uint32_t n) {
        Workloop &w = *static_cast<Workloop *>(ctx);
        CHECK(n >= 12 && n <= sizeof w.sent);
        if (p[8] == SHENG_BATTMGR_OP_REQUEST_NOTIFICATION) return;
        CHECK(!w.sentBytes);
        w.sentBytes = n;
        memcpy(w.sent, p, n);
    }
    void poll() {
        for (int i = 0; i < 6; ++i) {
            serviceFifo();
            CHECK(qcom_glink_poll(&peer) >= 0 && !gGlink.broken);
        }
    }
    void inbox() { ShengBattery::inboxAction(&b, &event, 1); }
    Workloop(bool thermal = false) {
        nowMs = 1000;
        gLimitVersion = cable_gen = cable_status = sheng_charge_limit_pct = 0;
        c = {};
        c.queue = msgs;
        c.context = &b;
        c.client = {ShengBattery::dspState, ShengBattery::dspReceive};
        b.channel = &c;
        b.ringLock = &ringLock;
        b.request = &request;
        b.refresh = &refresh;
        b.authTimer = &authTimer;
        b.ucsiTimer = &ucsi;
        b.inbox = gKeyboardInbox = &event;
        b.chargeThermalEnabled = thermal;
        sheng_charge_auth_init(&b.auth, &kChargeCrypto);
        sheng_battmgr_init(&bm);
        sheng_ct_init(&b.chargeThermal);
        sheng_bat_sleep_init(&pm, thermal);
        pm.policy_lock = sheng_adsp_policy_lock;
        pm.policy_unlock = sheng_adsp_policy_unlock;
        pm.limit_version = &gLimitVersion;
        sheng_adsp_set_tag_guard(&c, &pm.pm_desired, b.kNormalWriteTag);
        QcomGlinkFifo tx{head, tail, fifo[0], sizeof fifo[0]};
        QcomGlinkFifo rx{head + 1, tail + 1, fifo[1], sizeof fifo[1]};
        qcom_glink_init(&gGlink, tx, rx, nullptr, nullptr);
        qcom_glink_init(&peer, rx, tx, nullptr, nullptr);
        const QcomGlinkClient local = {clientState, clientReceive}, sink = {nullptr, capture};
        const char *name = "PMIC_RTR_ADSP_APPS";
        c.glink = qcom_glink_channel(&gGlink, name, 64, 8, storage[0], &local, &c, 0);
        remote = qcom_glink_channel(&peer, name, 64, 8, storage[1], &sink, this, 1);
        poll();
        inbox();
        CHECK(b.wasUp && b.activeChannelEpoch == 1 && remote->up);
    }
    void submit() {
        CHECK(b.inFlightReqId && request.due);
        poll();
        CHECK(sentBytes && sheng_adsp_result(&b.tx) == SHENG_TX_SUBMITTED);
        CHECK(b.tx.submitted_id == b.inFlightReqId);
    }
    void inject(const void *p, uint32_t n) {
        CHECK(!qcom_glink_send(&peer, remote, p, n));
        CHECK(qcom_glink_poll(&gGlink) >= 0);
        CHECK(b.ringCount);
    }
    void answer(uint32_t val = 0, uint32_t result = 0) {
        submit();
        const uint32_t rx[] = {sent[0], sent[1], sent[2], sent[4], val, result};
        sentBytes = 0;
        inject(rx, sizeof rx);
        inbox();
    }
    void expire() {
        CHECK(request.due);
        nowMs = request.due;
        sentBytes = 0;
        ShengBattery::requestAction(&b, &request);
    }
    void drain() {
        for (unsigned i = 0; i < 150 && b.inFlightReqId; ++i) answer();
        CHECK(!b.inFlightReqId);
    }
    void seek(unsigned field) {
        for (unsigned i = 0; i < 120; ++i) {
            if (!b.inFlightReqId) { sheng_battmgr_refresh(&bm, 1); b.pump(); }
            if (bm.in_flight && bm.cursor == field) return;
            answer();
        }
        CHECK(false);
    }
    void reopen() {
        const auto epoch = b.activeChannelEpoch;
        const auto lcid = c.glink->lcid;
        if (!c.reopen_epoch) sheng_adsp_request_reopen(&c, epoch);
        sentBytes = 0;
        poll();
        CHECK(!c.reopen_epoch && c.link_up && c.link_epoch != epoch && c.glink->lcid != lcid);
        inbox();
        CHECK(b.activeChannelEpoch == c.link_epoch && !sheng_battmgr_needs_resync(&bm));
    }
    void limit(uint32_t pct) {
        sheng_battery_write_charge_limit(pct);
        inbox();
    }
    void enable() {
        drain();
        limit(80);
        CHECK(bm.suspend_in_flight == 1);
        answer();
        seek(BmSmartChg);
        answer(3);
        drain();
        CHECK(bm.smart_chg_applied_pct == 80 && bm.smart_chg_confirmed_mode == 1);
    }
    uint32_t outcome() const { return pm.pm_status & 255u; }
};

static void lostGet(unsigned field) {
    Workloop w;
    const uint64_t valid = UINT64_C(1) << field;
    w.seek(field);
    w.submit();
    w.expire(); // A never arrives.
    if (field == BmTemperature) {
        sheng_bat_sleep_request_sleep(&w.pm, nowMs);
        w.inbox();
        sheng_bat_sleep_request_wake(&w.pm);
        w.inbox();
        CHECK(w.pm.wake_fresh_temp_needed);
    }
    for (unsigned i = 0; i < 2; ++i) {
        w.seek(field);
        const uint64_t id = w.b.inFlightReqId;
        w.answer(2700 + i); // Exactly one prompt reply each for B and C.
        CHECK(w.b.inFlightReqId == id && !(w.bm.valid & valid));
        w.expire();
        CHECK(!!w.c.reopen_epoch == (i == 1));
    }
    CHECK(!w.b.inFlightReqId && sheng_battmgr_needs_resync(&w.bm));
    w.reopen();
    w.seek(field);
    w.answer(2800);
    CHECK((w.bm.valid & valid) && w.bm.value[field] == 2800);
    CHECK(!w.pm.wake_fresh_temp_needed);
}

static void testRecovery() {
    lostGet(BmTemperature);
    lostGet(BmThermalLevel);
    lostGet(BmChargeCurrent);
    lostGet(BmSmartChg);
    Workloop w(true);
    for (unsigned i = 0; i < 254; ++i) {
        w.seek(BmTemperature);
        w.submit();
        w.expire();
    }
    CHECK(w.bm.temp_get_late == 254 && w.c.reopen_epoch);
    sheng_bat_sleep_request_sleep(&w.pm, nowMs);
    w.inbox();
    serviceFifo(); // Silent peer. No CLOSE_ACK, no local debt reset and retry.
    CHECK(!w.c.link_up && !w.b.inFlightReqId && w.c.glink->closing);
    w.inbox();
    CHECK(w.outcome() == SHENG_BAT_SLEEP_CHANNEL_DOWN && !w.pm.release_acks);
    CHECK(!(w.bm.valid & (UINT64_C(1) << BmTemperature)));
}

static void testVerifyBudget() {
    Workloop w;
    w.drain();
    w.limit(80);
    for (int i = 0; i < 3; ++i) {
        CHECK(w.bm.suspend_in_flight == 1);
        w.answer();
        w.seek(BmSmartChg);
        w.answer(0); // NAV fallback, then two trusted GLOBAL mismatches.
    }
    CHECK(w.bm.suspend_tries == 3 && w.bm.smart_chg_mode == 2);
    sheng_battmgr_refresh(&w.bm, 1);
    w.answer();
    w.seek(BmSmartChg);
    w.submit();
    uint32_t late[] = {w.sent[0], w.sent[1], w.sent[2], w.sent[4], 0, 0};
    w.expire();
    CHECK(w.bm.smart_chg_get_late == 1 && w.bm.cursor == BmHealth);
    w.submit();
    w.inject(late, sizeof late);
    w.inbox();
    CHECK(!w.bm.smart_chg_get_late && !(w.bm.valid & (UINT64_C(1) << BmSmartChg)));
    while (w.bm.in_flight) w.answer();
    for (int i = 0; i < 2; ++i) {
        CHECK(w.bm.smart_verify_in_flight && w.bm.suspend_verify_pending);
        w.answer(0, 1);
        CHECK(w.bm.suspend_tries == 3 && w.bm.suspend_sets == 4 && !w.bm.charge_limit_faulted);
    }
    CHECK(w.c.reopen_epoch);
    w.reopen();
    w.seek(BmSmartChg);
    w.answer(0x11);
    w.drain();
    CHECK(w.bm.smart_chg_applied_pct == 80 && !w.bm.suspend_sets);
    CHECK(!w.bm.charge_limit_faulted && w.bm.smart_chg_confirmed_mode == 2);
}

static void testThermalVerify(bool fcc) {
    Workloop w;
    w.drain();
    if (fcc) sheng_battmgr_set_fcc_ua(&w.bm, 1500000);
    else sheng_battmgr_set_thermal_level(&w.bm, 3);
    w.b.pump();
    w.submit();
    w.expire(); // Submitted SET was lost. Next reply requires verification.
    w.answer();
    CHECK(fcc ? w.bm.fcc_verify_in_flight : w.bm.thermal_verify_in_flight);
    w.answer(0, 1);
    w.submit();
    w.expire();
    CHECK(fcc ? w.bm.fcc_verify_in_flight : w.bm.thermal_verify_in_flight);
    w.answer();
    w.expire();
    CHECK(w.c.reopen_epoch && (fcc ? w.bm.fcc_tries : w.bm.thermal_tries) == 2);
    w.reopen();
    CHECK(fcc ? w.bm.fcc_verify_in_flight : w.bm.thermal_verify_in_flight);
    CHECK((fcc ? w.bm.fcc_tries : w.bm.thermal_tries) == 2);
    w.answer(fcc ? 1500000 : 3);
    CHECK(fcc ? w.bm.fcc_acked == 1500000 : w.bm.thermal_acked == 3);
}

// Schedule a sysctl write or PM expiration after the workloop's initial checks
// and immediately before the real status publication takes the policy lock.
static Workloop *racing;
static void revokeAtCommit() {
    racing->pm.policy_lock = sheng_adsp_policy_lock;
    sheng_battery_write_charge_limit(0);
    sheng_adsp_policy_lock();
}
static void expireAtCommit() {
    auto &pm = racing->pm;
    pm.policy_lock = sheng_adsp_policy_lock;
    nowMs = pm.release_deadline_ms;
    CHECK(sheng_bat_sleep_mark_expired(&pm, pm.applied_gen) == SHENG_BAT_SLEEP_TIMED_OUT);
    sheng_adsp_policy_lock();
}
static void verifyClear(Workloop &w) {
    CHECK(w.bm.suspend_in_flight == 0 && !w.pm.release_acks);
    w.answer();
    CHECK(w.bm.smart_verify_in_flight && !w.pm.release_acks);
    CHECK(w.pm.bypass_ctx != SHENG_BAT_BYPASS_CTX_VERIFIED);
    w.answer();
    CHECK(sheng_battmgr_clear_verified(&w.bm));
    CHECK(w.pm.bypass_ctx == SHENG_BAT_BYPASS_CTX_VERIFIED);
    CHECK(w.outcome() == SHENG_BAT_SLEEP_ACKED && w.pm.release_acks == 1);
    CHECK(!w.b.inFlightReqId && !w.request.due);
}
static void testManualSleep() {
    {
        Workloop w;
        w.enable();
        sheng_bat_sleep_request_sleep(&w.pm, nowMs);
        racing = &w;
        w.pm.policy_lock = revokeAtCommit;
        w.inbox();
        CHECK(w.outcome() == SHENG_BAT_SLEEP_PENDING && !w.pm.release_acks);
        CHECK(w.b.userLimit == 80 && sheng_power_read_charge_limit() == 0);
        w.inbox();
        verifyClear(w);
        w.limit(75);
        CHECK(w.outcome() == SHENG_BAT_SLEEP_ACKED && !w.b.inFlightReqId);
        CHECK(sheng_bat_sleep_commit_terminal(&w.pm, &w.bm, w.pm.applied_gen,
              SHENG_BAT_SLEEP_FAILED) == SHENG_BAT_SLEEP_ACKED);
        CHECK(!w.pm.release_failures && w.pm.release_acks == 1);
    }
    {
        Workloop w;
        w.enable();
        sheng_adsp_request_reopen(&w.c, w.b.activeChannelEpoch);
        serviceFifo();
        w.inbox();
        CHECK(!w.b.wasUp && w.pm.bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR);
        w.limit(0);
        w.poll();
        sheng_bat_sleep_request_sleep(&w.pm, nowMs);
        w.inbox();
        CHECK(w.b.wasUp && w.b.activeChannelEpoch == 2);
        verifyClear(w);
    }
    {
        Workloop w;
        w.enable();
        w.limit(0);
        CHECK(w.c.queue[w.c.head].tag == w.b.kNormalWriteTag);
        sheng_battery_write_charge_limit(75);
        w.poll(); // Version guard at the FIFO boundary, before inbox cancellation.
        CHECK(!w.sentBytes && sheng_adsp_result(&w.b.tx) == SHENG_TX_DROPPED);
        w.inbox();
        w.submit();
        CHECK(w.sent[5] >> 16 == 75);
    }
    {
        Workloop w;
        w.drain();
        w.limit(80);
        w.answer(0, 1);
        w.answer(0, 1);
        CHECK(w.bm.suspend_tries == 3 && w.c.count == 1);
        sheng_bat_sleep_request_sleep(&w.pm, nowMs);
        w.poll(); // DSP discarded a normal SET before the workloop could cancel it.
        CHECK(!w.c.count && !w.sentBytes && sheng_adsp_result(&w.b.tx) == SHENG_TX_DROPPED);
        w.inbox();
        CHECK(w.bm.suspend_tries == 2 && !w.b.inFlightReqId && !w.request.due);
        CHECK(w.bm.suspend_wanted == 1 && !w.bm.charge_limit_faulted);
        sheng_bat_sleep_request_wake(&w.pm);
        w.inbox();
        w.submit();
        CHECK(w.bm.suspend_tries == 3 && w.sent[5] >> 16 == 80);
    }
}

static void testOldReply() {
    for (unsigned timeout = 0; timeout <= 1; ++timeout) {
        Workloop w;
        w.drain();
        w.limit(80);
        w.submit();
        uint32_t old[] = {w.sent[0], w.sent[1], w.sent[2], w.sent[4], 0, 0};
        w.limit(70);
        if (timeout) {
            w.expire();
            CHECK(!w.b.inFlightReqId && w.c.reopen_epoch);
            w.inject(old, sizeof old);
            w.inbox();
            CHECK(!w.bm.suspend_sets);
            w.reopen();
        } else w.answer();
        const auto id = w.b.inFlightReqId;
        CHECK(id && w.c.queue[w.c.head].state == MsgQueued && w.bm.suspend_in_flight == 1);
        w.inject(old, sizeof old);
        if (timeout) w.submit(); // Deliver queued RX only after the new TX commits.
        w.inbox();
        CHECK(id == w.b.inFlightReqId && w.request.due && w.bm.suspend_acked < 0);
        w.submit();
        CHECK(w.sent[5] >> 16 == 70);
        w.answer();
        w.seek(BmSmartChg);
        w.answer(3);
        w.drain();
        CHECK(w.bm.smart_chg_applied_pct == 70);
    }
}

static void testCableCancel() {
    Workloop w;
    w.drain();
    const uint32_t attach[] = {32779, 1, (1u << 19) | (3u << 16)};
    const uint32_t detach[] = {32779, 2, 0};
    w.inject(attach, sizeof attach);
    w.inbox();
    while (w.bm.in_flight) w.answer(w.bm.cursor == BmUsbOnline);
    CHECK(w.b.auth.pending && w.c.count == 1);
    const uint64_t authId = w.b.inFlightReqId;
    w.inject(detach, sizeof detach);
    w.inbox();
    CHECK(!w.b.auth.pending && !w.b.auth.cancelled && w.b.inFlightReqId != authId);
    w.submit();
    CHECK(w.bm.in_flight && w.sent[2] == SHENG_BATTMGR_OP_BATTERY_GET);
}

static void testTerminalRace() {
    for (unsigned down = 0; down <= 1; ++down) {
        Workloop w(true);
        w.drain();
        sheng_bat_sleep_request_sleep(&w.pm, nowMs);
        if (down) {
            w.inbox();
            CHECK(w.outcome() == SHENG_BAT_SLEEP_PENDING);
            sheng_adsp_request_reopen(&w.c, w.b.activeChannelEpoch);
            serviceFifo();
        }
        racing = &w;
        w.pm.policy_lock = expireAtCommit;
        w.inbox();
        w.inbox();
        CHECK(w.outcome() == SHENG_BAT_SLEEP_TIMED_OUT && w.pm.release_timeouts == 1);
        CHECK(!w.pm.release_channel_downs && !w.pm.release_needed && !w.pm.release_submitted);
        CHECK(w.pm.last_term_diag.outcome == SHENG_BAT_SLEEP_TIMED_OUT && !w.b.inFlightReqId);
        CHECK(w.pm.finalized_gen == w.pm.applied_gen && w.bm.thermal_wanted < 0);
    }
}

static void testHardwareMode() {
    Workloop w;
    w.drain();
    w.limit(80);
    w.answer();
    w.seek(BmSmartChg);
    w.answer(0);
    w.answer();
    w.seek(BmSmartChg);
    w.answer(0x11);
    w.drain();
    CHECK(w.bm.smart_chg_confirmed_mode == 2);
    w.limit(0);
    for (unsigned i = 0; i < 3; ++i) w.answer(0, 1);
    CHECK(w.bm.charge_limit_faulted && w.bm.smart_chg_last_mode == 2);
    w.limit(75);
    CHECK(w.bm.smart_chg_mode == 1 && w.bm.suspend_in_flight == 1);
    w.limit(0); // Queued NAV enable never reached the remote.
    w.submit();
    CHECK(w.sent[5] == SHENG_SMART_CHG_GLOBAL_DISABLE);
}

static void testExpiredPublication() {
    Workloop w(true);
    w.drain();
    const uint64_t gen = sheng_bat_sleep_request_sleep(&w.pm, nowMs);
    w.inbox();
    CHECK(w.c.count == 1 && w.outcome() == SHENG_BAT_SLEEP_PENDING);
    const uint32_t head = *gGlink.tx.head;
    expireOnSample = 3; // pre-check, send check, then TX_DATA head publication.
    w.poll();
    CHECK(!expireOnSample && *gGlink.tx.head == head && !w.sentBytes);
    CHECK(sheng_adsp_result(&w.b.tx) == SHENG_TX_DROPPED);
    CHECK(sheng_bat_sleep_mark_expired(&w.pm, gen) == SHENG_BAT_SLEEP_TIMED_OUT);
    sheng_bat_sleep_request_wake(&w.pm);
    w.inbox();
    CHECK(!w.pm.sleeping && w.pm.release_timeouts == 1 && !w.pm.release_acks);
    CHECK(w.pm.last_term_diag.gen == gen && w.pm.last_term_diag.outcome == SHENG_BAT_SLEEP_TIMED_OUT);
}

static void testPhaseBudget() {
    Workloop w;
    w.enable();
    sheng_bat_sleep_request_sleep(&w.pm, nowMs);
    w.limit(0);
    w.answer(0, 1);
    w.submit();
    CHECK(w.bm.suspend_tries == 2 && w.sent[5] == SHENG_SMART_CHG_NAV_DISABLE);
    w.reopen();
    CHECK(w.pm.sleep_bypass_tries == 2 && w.bm.suspend_tries == 3);
    w.answer();
    CHECK(w.bm.smart_verify_in_flight && !w.pm.release_acks);
    w.reopen();
    CHECK(w.bm.smart_verify_in_flight && w.bm.suspend_tries == 3);
    w.answer(3);
    w.submit();
    CHECK(w.bm.smart_chg_clear_stage == 2 && w.bm.suspend_tries == 1 && !w.sent[5]);
    w.reopen();
    CHECK(w.pm.sleep_bypass_clear_stage == 2 && w.pm.sleep_bypass_tries == 1);
    CHECK(w.bm.suspend_tries == 2);
    verifyClear(w);
}

static void testRouterDispatch() {
    RouterInbox queue{};
    ShengAdspChannel channel{};
    struct Calls { unsigned up, down, received; } calls{};
    gRouter = &queue;
    gRouterChannel = &channel;
    channel.context = &calls;
    channel.client.state = [](void *p, int up) {
        CHECK(!clientLock);
        auto &s = *static_cast<Calls *>(p);
        if (up) ++s.up;
        else ++s.down;
    };
    channel.client.receive = [](void *p, const uint8_t *data, uint32_t n) {
        CHECK(!clientLock && n == 1 && *data == 2);
        ++static_cast<Calls *>(p)->received;
    };
    uint64_t active = 0;
    uint8_t byte = 1;
    clientState(&channel, nullptr, 1);
    CHECK(!calls.up && dispatchRouter(active) && calls.up == 1);
    CHECK(sheng_adsp_channel_epoch(&channel) == 1);
    clientReceive(&channel, nullptr, &byte, 1);
    clientState(&channel, nullptr, 0);
    clientState(&channel, nullptr, 1);
    CHECK(!sheng_adsp_channel_epoch(&channel));
    byte = 2;
    clientReceive(&channel, nullptr, &byte, 1);
    CHECK(!calls.received && !calls.down);
    CHECK(dispatchRouter(active) && calls.down == 1 && calls.up == 2);
    CHECK(sheng_adsp_channel_epoch(&channel) == 2);
    CHECK(dispatchRouter(active) && calls.received == 1 && !dispatchRouter(active));
    gRouterChannel = nullptr;
    gRouter = nullptr;
}

int main() {
    testRouterDispatch();
    testManualSleep();
    testOldReply();
    testCableCancel();
    testTerminalRace();
    testPhaseBudget();
    testExpiredPublication();
    testHardwareMode();
    testRecovery();
    testVerifyBudget();
    testThermalVerify(false);
    testThermalVerify(true);
    printf("PASS battery workloop: %u checks\n", g_checks);
}
#endif

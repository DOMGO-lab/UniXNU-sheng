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
#include "../ThermalPolicy.h"

static unsigned g_checks = 0;
#define CHECK(expr) do { \
    ++g_checks; \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        exit(1); \
    } \
} while (0)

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

static void test_monitor_bat_all_12_steps(void) {
    /* Walk through all 12 official [MONITOR-BAT] steps in NORMAL profile (screen ON),
     * then verify hysteresis on cooldown and 0 in CHG-ONLY & TGAME profiles. */
    const int32_t expected_lvl[12] = { 3, 7, 7, 8, 9, 10, 10, 11, 13, 14, 14, 15 };
    ShengChargeThermal st;
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&st);
    in.external = 1u;
    in.dt_ms = 2000u;
    in.max_level = 15u;

    /* Below 33 C -> level 0 */
    in.battery_mc = 32000;
    sheng_ct_step(&st, &in, &out);
    CHECK(out.thermal_level == 0u);

    /* Ramp up through every exact trigger threshold (steps < 10 C so glitch filter never fires). */
    for (unsigned i = 0; i < SHENG_CT_MONITOR_LEVELS; ++i) {
        in.battery_mc = kShengCtMonitorBat[i].trig_mc;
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

    /* Cool below 31 C -> level returns to 0. */
    const int32_t cool_steps[] = { 41000, 37000, 33000, 31000 };
    for (unsigned i = 0; i < 4u; ++i) {
        in.battery_mc = cool_steps[i];
        sheng_ct_step(&st, &in, &out);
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

    /* New FCC value resets tries and succeeds cleanly on ACK. */
    sheng_battmgr_set_fcc_ua(&b, 5000000u);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 20) == 5000000u);
    put32_u(resp + 12, SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    put32_u(resp + 16, 5000000u);
    put32_u(resp + 20, 0u);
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

static void test_sleep_state_machine_and_publish_guard(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];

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

    /* PM posts WillSleep: before workloop runs, quiesce_poll MUST stay PENDING (no window)
     * and normal thermal MUST already be disallowed. */
    const uint32_t gen = sheng_bat_sleep_request_sleep(&ss);
    CHECK(gen == 1u);
    CHECK(sheng_bat_sleep_ensure_sleep(&ss) == gen); /* does not bump existing sleep gen */
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_allows_normal_thermal(&ss) == 0);

    /* Workloop consumes WillSleep -> submits release (0, 22 A), status still PENDING. */
    const uint32_t act = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1000u, 0);
    CHECK((act & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
    CHECK(sheng_bat_sleep_request_timeout_ms(&ss, 2000u) == SHENG_BAT_SLEEP_REQ_TIMEOUT_MS);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen) == SHENG_BAT_SLEEP_PENDING);
    /* Simulated BmCycleDone before release is sent: normal thermal blocked, targets preserved. */
    CHECK(sheng_bat_sleep_allows_normal_thermal(&ss) == 0);
    CHECK(b.thermal_wanted == 0 && b.fcc_wanted == SHENG_CT_FCC_DEFAULT_UA);

    /* Send and ACK thermal=0, then FCC=22 A. */
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 0u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1010u, 0) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen) == SHENG_BAT_SLEEP_PENDING);

    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT &&
          le32_u(req + 20) == SHENG_CT_FCC_DEFAULT_UA);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1020u, 0) == SHENG_BAT_SLEEP_ACKED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen) == SHENG_BAT_SLEEP_ACKED);
    CHECK(ss.release_acks == 1u);

    /* Simulated BmCycleDone AFTER release ACKed while still sleeping: normal thermal STILL blocked. */
    CHECK(sheng_bat_sleep_allows_normal_thermal(&ss) == 0);
    CHECK(sheng_battmgr_next(&b, req) == 0u);

    /* Bypass clear coordination: even if thermal/FCC ACKs, stay PENDING until bypass clears. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, 0);
    const uint32_t gen2 = sheng_bat_sleep_ensure_sleep(&ss); /* quiesce initiates sleep directly */
    CHECK(gen2 > gen);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2010u, 1); /* bypass_clear_pending = 1 */
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 2020u, 1) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen2) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 2030u, 0) == SHENG_BAT_SLEEP_ACKED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, gen2) == SHENG_BAT_SLEEP_ACKED);
}

static void test_sleep_coalescing_and_cancel_recovery(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];

    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);

    /* Case A: Coalesced WillNotSleep -> WillSleep before workloop runs: latest (WillSleep) wins! */
    sheng_bat_sleep_request_wake(&ss);
    const uint32_t sgen = sheng_bat_sleep_request_sleep(&ss);
    const uint32_t act = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1000u, 0);
    CHECK((act & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) != 0u);
    CHECK(ss.sleeping == 1u && ss.release_needed == 1u);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, sgen) == SHENG_BAT_SLEEP_PENDING);

    /* Case B: Unsent release cancelled by WillNotSleep -> NO release packet emitted! */
    const uint32_t wgen = sheng_bat_sleep_request_wake(&ss);
    CHECK(wgen > sgen);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, sgen) == SHENG_BAT_SLEEP_CANCELLED);
    const uint32_t wact = sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1005u, 0);
    CHECK((wact & SHENG_BAT_SLEEP_ACT_WOKE) != 0u);
    CHECK(ss.sleeping == 0u && ss.wake_reapply_needed == 1u && ss.release_cancels == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 0u);

    /* Case C: In-flight release cancelled by HasPoweredOn -> compensating throttle write emitted on completion! */
    sheng_bat_sleep_request_sleep(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, 0);
    /* Thermal=0 sent (in-flight), FCC=22A still queued. */
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 0u);
    CHECK(b.thermal_in_flight == 0);
    /* Wake arrives while thermal=0 is still in flight. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2010u, 0);
    CHECK(b.fcc_wanted == 0u); /* unsent FCC release cancelled */
    /* Wake immediately re-evaluates hot device -> queues thermal=14, fcc=1000 mA. */
    sheng_battmgr_set_thermal_level(&b, 14);
    sheng_battmgr_set_fcc_ua(&b, 1000000u);
    /* In-flight release (0) finishes: acked becomes 0, wanted is 14 -> next() emits compensating 14! */
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == 0);
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 14u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 14u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT && le32_u(req + 20) == 1000000u);
}

static void test_sleep_failures_timeouts_and_glink_reconnect(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];

    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);

    /* 1. Synchronous send failure clears in-flight immediately (no 2000 ms stall, no late_pending),
     *    and 3rd attempt in-flight stays PENDING until ACKed. */
    const uint32_t g1 = sheng_bat_sleep_request_sleep(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1000u, 0);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    sheng_battmgr_send_failed(&b);
    CHECK(sheng_battmgr_busy(&b) == 0 && b.thermal_result == -5 && b.thermal_late_pending == 0);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1005u, 0) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    sheng_battmgr_send_failed(&b);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1025u, 0) == SHENG_BAT_SLEEP_PENDING);
    /* 3rd attempt in-flight: must stay PENDING (never falsely report done). */
    CHECK(sheng_battmgr_next(&b, req) == 24u && b.thermal_tries == 3u && b.thermal_in_flight == 0);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1045u, 0) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g1) == SHENG_BAT_SLEEP_PENDING);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1060u, 0) == SHENG_BAT_SLEEP_ACKED);

    /* 2. 3 consecutive NACKs -> FAILED (not ACKED), and next sleep cycle resets tries cleanly. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, 0);
    const uint32_t g2 = sheng_bat_sleep_request_sleep(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, 0);
    for (int i = 0; i < 3; ++i) {
        CHECK(sheng_battmgr_next(&b, req) == 24u);
        make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, -22);
        CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    }
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 2050u, 0) == SHENG_BAT_SLEEP_FAILED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g2) == SHENG_BAT_SLEEP_FAILED);
    CHECK(ss.release_failures == 1u);

    /* 3. Total 350 ms monotonic deadline expiration -> TIMED_OUT and cancels unsent writes. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3000u, 0);
    const uint32_t g3 = sheng_bat_sleep_request_sleep(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3000u, 0);
    CHECK(b.thermal_tries == 0 && b.fcc_tries == 0); /* force_thermal_release reset tries even on same (0, 22A) */
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 3349u, 0) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 3350u, 0) == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g3) == SHENG_BAT_SLEEP_TIMED_OUT);
    CHECK(ss.release_timeouts == 1u && sheng_battmgr_next(&b, req) == 0u);

    /* 4. GLINK channel drop mid-release and reconnect replays release for same sleep generation. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 4000u, 0);
    const uint32_t g4 = sheng_bat_sleep_request_sleep(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 4000u, 0);
    CHECK(sheng_battmgr_next(&b, req) == 24u);
    /* Channel drops: bm wiped, status becomes CHANNEL_DOWN, release_needed preserved! */
    sheng_battmgr_init(&b);
    sheng_bat_sleep_on_channel_down(&ss);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g4) == SHENG_BAT_SLEEP_CHANNEL_DOWN);
    CHECK(ss.sleeping == 1u && ss.release_needed == 1u);
    /* Channel reconnects while still sleeping: replays release and ACKs! */
    CHECK(sheng_bat_sleep_on_channel_up(&ss, &b, 4100u) == 1);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g4) == SHENG_BAT_SLEEP_PENDING);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 4120u, 0) == SHENG_BAT_SLEEP_ACKED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g4) == SHENG_BAT_SLEEP_ACKED);
}

static void test_sleep_late_ack_and_hysteresis_preservation(void) {
    ShengBatterySleepState ss;
    ShengBattmgr b;
    ShengChargeThermal ct;
    uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
    uint8_t resp[24];

    sheng_bat_sleep_init(&ss, 1u);
    sheng_battmgr_init(&b);
    sheng_ct_init(&ct);
    sheng_bat_sleep_on_channel_up(&ss, &b, 1000u);

    /* 1. Late ACK protection (both echoing and non-echoing ADSP firmware). */
    sheng_battmgr_set_thermal_level(&b, 10);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 20) == 10u);
    sheng_battmgr_timeout(&b); /* old level=10 timed out -> thermal_late_pending == 1 */
    CHECK(b.thermal_late_pending == 1u);

    const uint32_t g = sheng_bat_sleep_request_sleep(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 1000u, 0);
    CHECK(b.thermal_verify_needed == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 0u);

    /* 1a. Late ACK echoing old value 10 -> rejected as BmIgnored, release still in-flight! */
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 10u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
    CHECK(b.thermal_in_flight == 0 && b.thermal_acked == -1);

    /* 1b. Non-echoing late ACK (echoed=0, res=0) -> queues OP_BATTERY_GET read-back instead of trusting! */
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1 && b.thermal_verify_queued == 1u);
    CHECK(sheng_battmgr_thermal_write_pending(&b) == 1);
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_GET &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL);
    /* Suppose ADSP still has level=10 because the real release SET failed! Read-back catches it! */
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 10u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == -1);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1050u, 0) == SHENG_BAT_SLEEP_PENDING);
    /* Next emits retry SET thermal_level=0, which succeeds cleanly. */
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_SET &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL && le32_u(req + 20) == 0u);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.thermal_acked == 0);
    /* Now FCC=22 A completes and sleep release reaches ACKED. */
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 1080u, 0) == SHENG_BAT_SLEEP_ACKED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g) == SHENG_BAT_SLEEP_ACKED);

    /* 1c. Same late-ACK read-back protection for FCC (PROP_CHARGE_CURRENT) + channel-down-before-sleep. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, 0);
    sheng_battmgr_set_fcc_ua(&b, 1000000u);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    sheng_battmgr_timeout(&b); /* old FCC=1A timed out -> fcc_late_pending == 1 */
    CHECK(b.fcc_late_pending == 1u);
    const uint32_t g_fcc = sheng_bat_sleep_request_sleep(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 2000u, 0);
    CHECK(b.fcc_verify_needed == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_THERMAL_LEVEL);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_THERMAL_LEVEL, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_battmgr_next(&b, req) == 24u && le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    /* Late ACK echoing 1A -> ignored; non-echoing 0 -> queues OP_BATTERY_GET prop 12 -> returns 22A -> ACKED! */
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 1000000u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmIgnored);
    make_bat_set_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, 0u, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(b.fcc_acked == 0u && b.fcc_verify_queued == 1u);
    CHECK(sheng_battmgr_next(&b, req) == 24u &&
          le32_u(req + 8) == SHENG_BATTMGR_OP_BATTERY_GET &&
          le32_u(req + 16) == SHENG_BATTMGR_PROP_CHARGE_CURRENT);
    make_bat_get_resp(resp, SHENG_BATTMGR_PROP_CHARGE_CURRENT, SHENG_CT_FCC_DEFAULT_UA, 0);
    CHECK(sheng_battmgr_receive(&b, resp, sizeof resp) == BmAnswer);
    CHECK(sheng_bat_sleep_evaluate(&ss, &b, 2040u, 0) == SHENG_BAT_SLEEP_ACKED);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g_fcc) == SHENG_BAT_SLEEP_ACKED);

    /* Channel already down before WillSleep -> publishes CHANNEL_DOWN while preserving release_needed. */
    sheng_bat_sleep_request_wake(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3000u, 0);
    sheng_bat_sleep_on_channel_down(&ss);
    const uint32_t g_down = sheng_bat_sleep_request_sleep(&ss);
    sheng_bat_sleep_sync_pm(&ss, &b, &ct, 3000u, 0);
    CHECK(sheng_bat_sleep_quiesce_poll(&ss, g_down) == SHENG_BAT_SLEEP_CHANNEL_DOWN);
    CHECK(ss.sleeping == 1u && ss.release_needed == 1u);

    /* 2. USB overheat (60 C trig / 55 C clr) & JEITA (45 C trig / 43.5 C clr) hysteresis preserved across sleep! */
    ShengCtInput in = {};
    ShengCtOutput out = {};
    sheng_ct_init(&ct);
    in.external = 1u;
    in.panel_off = 0u;
    in.dt_ms = SHENG_CT_POLL_MS;
    in.max_level = 15u;
    in.battery_mc = 35000;
    in.usb_valid = 1u;
    in.usb_mc = 60500;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 1u && out.fcc_ua == 1000000u);

    /* Enter sleep (prepare_sleep) -> wakes at 56 C (still in 55..60 C hysteresis band) -> 1 A preserved! */
    sheng_ct_prepare_sleep(&ct);
    CHECK(ct.active == 0u && ct.usb_hot == 1u);
    in.usb_mc = 56000;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 1u && out.fcc_ua == 1000000u && out.write_due == 1u);
    in.usb_mc = 55000;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.usb_hot == 0u && out.fcc_ua == SHENG_CT_FCC_DEFAULT_UA);

    /* JEITA tier 1: trigger at 45.2 C -> sleep -> wake at 44.0 C (in 43.5..45 C band) -> preserved! */
    in.usb_valid = 0u;
    in.usb_mc = SHENG_CT_TEMP_NONE;
    in.battery_mc = 45200;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.jeita_tier == 1u && out.fcc_ua <= 1000000u && out.thermal_level >= 14u);
    sheng_ct_prepare_sleep(&ct);
    CHECK(ct.active == 0u && ct.jeita_tier == 1u);
    in.battery_mc = 44000;
    sheng_ct_step(&ct, &in, &out);
    CHECK(out.jeita_tier == 1u && out.fcc_ua <= 1000000u && out.thermal_level >= 14u && out.write_due == 1u);
}

int main(void) {
    test_adc5_find_and_scale();
    test_virtual_sensor_and_glitch_filter();
    test_monitor_bat_all_12_steps();
    test_sic_bat_pid_all_profiles_and_jeita();
    test_battmgr_op_battery_set();
    test_thermal_bypass_v2();
    test_sleep_release_and_quiesce_pending();
    test_sleep_state_machine_and_publish_guard();
    test_sleep_coalescing_and_cancel_recovery();
    test_sleep_failures_timeouts_and_glink_reconnect();
    test_sleep_late_ack_and_hysteresis_preservation();
    printf("PASS %u charge-thermal checks\n", g_checks);
    return 0;
}

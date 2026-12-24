/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "ShengBattmgr.h"

/* Battery properties as this board's firmware numbers them (one more after charge control limit max than the common list): status 0,
 * health 1, present 2, charge type 3, capacity 4 (hundredths of a percent), SOH 5, OCV 6, voltage now 7 (uV), voltage max 8, current
 * now 9 (uA), thermal level 10, its max 11, charge current 12 (uA), temperature 13 (hundredths of a degree), technology 14, charge
 * counter 15 (uAh), cycle count 16, full design 17 (uAh), full 18 (uAh), model 19 (a string), time to full 20 (s), time to empty 21 (s).
 * USB: online 0, voltage now 1 (uV), voltage max 2, current now 3 (uA), current max 4, input current limit 5, type 6, adapter type 7.
 * Board: battery authenticated 3, adapter type 7, PD adapter authenticated 0x18, input suspended 0x2a, adapter watts 0x33, smart_chg
 * 0x70, the fuel gauges 0x8a/0x8b and 0xa6/0xa7, second cell authenticated 0xa5. */
static const struct {uint8_t opcode, property, slow;} kFields[BmFields] = {
    [BmStatus] = {SHENG_BATTMGR_OP_BATTERY_GET, 0, 0},
    [BmPresent] = {SHENG_BATTMGR_OP_BATTERY_GET, 2, 0},
    [BmCapacity] = {SHENG_BATTMGR_OP_BATTERY_GET, 4, 0},
    [BmVoltage] = {SHENG_BATTMGR_OP_BATTERY_GET, 7, 0},
    [BmCurrent] = {SHENG_BATTMGR_OP_BATTERY_GET, 9, 0},
    [BmTemperature] = {SHENG_BATTMGR_OP_BATTERY_GET, 13, 0},
    [BmCharge] = {SHENG_BATTMGR_OP_BATTERY_GET, 15, 0},
    [BmUsbOnline] = {SHENG_BATTMGR_OP_USB_GET, 0, 0},
    [BmUsbType] = {SHENG_BATTMGR_OP_USB_GET, 6, 0},
    [BmUsbVoltage] = {SHENG_BATTMGR_OP_USB_GET, 1, 0},
    [BmUsbCurrent] = {SHENG_BATTMGR_OP_USB_GET, 3, 0},
    [BmTimeToEmpty] = {SHENG_BATTMGR_OP_BATTERY_GET, 21, 0},
    [BmTimeToFull] = {SHENG_BATTMGR_OP_BATTERY_GET, 20, 0},
    /* the fuel gauges: remaining and full charge of each (mAh) */
    [BmGauge1Remaining] = {SHENG_BATTMGR_OP_BOARD_GET, 0x8a, 0},
    [BmGauge1Full] = {SHENG_BATTMGR_OP_BOARD_GET, 0x8b, 0},
    [BmGauge2Remaining] = {SHENG_BATTMGR_OP_BOARD_GET, 0xa6, 0},
    [BmGauge2Full] = {SHENG_BATTMGR_OP_BOARD_GET, 0xa7, 0},
    [BmFull] = {SHENG_BATTMGR_OP_BATTERY_GET, 18, 1},
    [BmDesign] = {SHENG_BATTMGR_OP_BATTERY_GET, 17, 1},
    [BmCycles] = {SHENG_BATTMGR_OP_BATTERY_GET, 16, 1},
    [BmUsbAdapter] = {SHENG_BATTMGR_OP_USB_GET, 7, 0},
    [BmUsbLimit] = {SHENG_BATTMGR_OP_USB_GET, 5, 0},
    [BmUsbMax] = {SHENG_BATTMGR_OP_USB_GET, 4, 0},
    [BmChargeType] = {SHENG_BATTMGR_OP_BATTERY_GET, 3, 0},
    [BmThermalLevel] = {SHENG_BATTMGR_OP_BATTERY_GET, 10, 0},
    [BmChargeCurrent] = {SHENG_BATTMGR_OP_BATTERY_GET, 12, 0},
    [BmRealType] = {SHENG_BATTMGR_OP_BOARD_GET, 0x07, 0},
    [BmPowerMax] = {SHENG_BATTMGR_OP_BOARD_GET, 0x33, 0},
    [BmPdVerified] = {SHENG_BATTMGR_OP_BOARD_GET, 0x18, 0},
    [BmAuthentic] = {SHENG_BATTMGR_OP_BOARD_GET, 0x03, 1},
    [BmSlaveAuthentic] = {SHENG_BATTMGR_OP_BOARD_GET, 0xa5, 1},
    [BmInputSuspend] = {SHENG_BATTMGR_OP_BOARD_GET, SHENG_BATTMGR_INPUT_SUSPEND, 0},
    [BmSmartChg] = {SHENG_BATTMGR_OP_BOARD_GET, SHENG_BATTMGR_SMART_CHG, 0},
    [BmHealth] = {SHENG_BATTMGR_OP_BATTERY_GET, 1, 1},
    [BmSoh] = {SHENG_BATTMGR_OP_BATTERY_GET, 5, 1},
    [BmThermalLevelMax] = {SHENG_BATTMGR_OP_BATTERY_GET, SHENG_BATTMGR_PROP_THERMAL_LEVEL_MAX, 1},
};
#define NO_CYCLE 0xff

static void put32(uint8_t *p, uint32_t v) {p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);}
static uint32_t le32(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
static void header(uint8_t *out, uint32_t opcode)
{
    put32(out, SHENG_BATTMGR_OWNER);
    put32(out + 4, SHENG_BATTMGR_TYPE_REQUEST);
    put32(out + 8, opcode);
}

static uint32_t smart_chg_payload(const ShengBattmgr *b, int8_t action)
{
    if (action == 1) {
        const uint32_t flag = b->smart_chg_mode == 2 ? SHENG_SMART_CHG_GLOBAL_ENABLE : SHENG_SMART_CHG_NAV_ENABLE;
        return ((uint32_t)b->charge_limit_pct << 16) | flag;
    }
    if (b->smart_chg_clear_stage >= 2) return 0u;
    const uint8_t mode = b->smart_chg_last_mode ? b->smart_chg_last_mode : b->smart_chg_mode;
    return mode == 2 ? SHENG_SMART_CHG_GLOBAL_DISABLE : SHENG_SMART_CHG_NAV_DISABLE;
}

static void check_charge_limit(ShengBattmgr *b);
static void smart_chg_fallback_clear(ShengBattmgr *b);
static void smart_chg_give_up_clear(ShengBattmgr *b);
static void advance(ShengBattmgr *b);
static int finish(ShengBattmgr *b);

void sheng_battmgr_init(ShengBattmgr *b)
{
    for (unsigned i = 0; i < sizeof *b; ++i) ((uint8_t *)b)[i] = 0;
    b->cursor = NO_CYCLE;
    b->last_timeout = -1;
    b->sdp_limit_ua = 900000;  /* a configured USB 3 port's 900 mA; the firmware's current limiting backs off if the port sags */
    b->limit_port = -1;
    b->keyboard_wanted = b->keyboard_acked = b->keyboard_in_flight = -1;
    b->suspend_wanted = b->suspend_acked = b->suspend_in_flight = -1;
    b->thermal_wanted = b->thermal_acked = b->thermal_in_flight = -1;
}

void sheng_battmgr_submitted(ShengBattmgr *b)
{
    if (b->suspend_in_flight < 0) return;
    const uint32_t flag = b->suspend_in_flight_val & 0xffffu;
    if (flag) b->smart_chg_last_mode = (flag & 0x10u) ? 2u : 1u;
    b->smart_chg_unknown = 1;
    b->smart_chg_clear_verified = 0;
}

int sheng_battmgr_clear_verified(const ShengBattmgr *b)
{
    return b && b->smart_chg_clear_verified && b->smart_chg_get_ver == b->smart_chg_ver &&
           !b->smart_chg_unknown && !b->smart_chg_get_late && !b->suspend_verify_pending &&
           ((b->valid >> BmSmartChg) & 1u) && b->value[BmSmartChg] == 0;
}

/* Only a new GLINK endpoint retires unresolved reply debt. Preserve hardware
 * responsibility and successful SETs that still need a trustworthy read. */
void sheng_battmgr_reconnect(ShengBattmgr *b)
{
    const ShengBattmgr prev = *b;
    sheng_battmgr_init(b);
    b->smart_chg_last_mode = prev.smart_chg_last_mode;
    b->smart_chg_confirmed_mode = prev.smart_chg_confirmed_mode;
    b->smart_chg_unknown = prev.smart_chg_unknown || prev.charge_suspended_by_us ||
                           prev.smart_chg_applied_pct || prev.charge_limit_faulted;
    b->smart_chg_ver = prev.smart_chg_ver + 1u;
    b->sleep_freeze_enable = prev.sleep_freeze_enable;
    if (prev.suspend_verify_pending || prev.suspend_wanted >= 0) {
        b->charge_limit_pct = prev.charge_limit_pct;
        b->charge_limit_is_manual = prev.charge_limit_is_manual;
        b->smart_chg_mode = prev.smart_chg_mode;
        b->smart_chg_clear_stage = prev.smart_chg_clear_stage;
        b->suspend_wanted = prev.suspend_wanted;
        b->suspend_tries = prev.suspend_tries;
        b->suspend_acked = prev.suspend_acked;
        b->suspend_verify_pending = prev.suspend_verify_pending ? 1u : 0u;
    }
    if (prev.thermal_verify_queued || prev.thermal_verify_in_flight) {
        b->thermal_wanted = prev.thermal_wanted;
        b->thermal_verify_target = prev.thermal_verify_target;
        b->thermal_verify_queued = prev.thermal_req_gen == prev.thermal_verify_gen;
        b->thermal_tries = prev.thermal_tries;
    }
    if (prev.fcc_verify_queued || prev.fcc_verify_in_flight) {
        b->fcc_wanted = prev.fcc_wanted;
        b->fcc_verify_target = prev.fcc_verify_target;
        b->fcc_verify_queued = prev.fcc_req_gen == prev.fcc_verify_gen;
        b->fcc_tries = prev.fcc_tries;
    }
}

void sheng_battmgr_keyboard(ShengBattmgr *b, int attached)
{
    attached = attached != 0;
    if (b->keyboard_wanted == attached) return;
    b->keyboard_wanted = (int8_t)attached;
    b->keyboard_tries = 0;
    sheng_battmgr_refresh(b, 0);
}

void sheng_battmgr_set_charge_limit_source(ShengBattmgr *b, uint32_t limit_pct, uint8_t is_manual)
{
    if (limit_pct != 0u && (limit_pct < SHENG_BATTMGR_CHARGE_LIMIT_MIN || limit_pct > SHENG_BATTMGR_CHARGE_LIMIT_MAX))
        return;
    const uint8_t manual = (limit_pct != 0u && is_manual != 0u) ? 1u : 0u;
    if (b->charge_limit_pct == (uint8_t)limit_pct && b->charge_limit_is_manual == manual) return;
    ++b->smart_chg_ver;
    b->smart_chg_clear_verified = b->smart_verify_retries = 0;
    b->valid &= ~(UINT64_C(1) << BmSmartChg);
    b->charge_limit_is_manual = manual;
    const uint8_t was_faulted = b->charge_limit_faulted;
    b->charge_limit_pct = (uint8_t)limit_pct;
    b->charge_limit_faulted = 0;
    if (limit_pct == 0u) {
        if (b->suspend_wanted == 0) {
            if (b->smart_chg_clear_stage == 0) b->smart_chg_clear_stage = 1;
        } else if (b->smart_chg_unknown || b->charge_suspended_by_us || b->smart_chg_applied_pct ||
                   b->suspend_wanted == 1 || b->suspend_in_flight >= 0 || b->suspend_acked == 1) {
            b->suspend_wanted = 0;
            b->suspend_acked = -1;
            b->suspend_tries = 0;
            b->suspend_verify_pending = 0;
            b->smart_chg_clear_stage = 1;
        } else {
            b->suspend_wanted = -1;
            b->suspend_acked = -1;
            b->suspend_tries = 0;
            b->suspend_verify_pending = 0;
            b->smart_chg_clear_stage = 0;
            b->smart_chg_mode = 0;
        }
    } else {
        if (was_faulted || b->smart_chg_mode == 0) b->smart_chg_mode = 1;
        b->smart_chg_clear_stage = 0;
        if (b->cycles_done > 0 || b->suspend_wanted >= 0) {
            b->suspend_wanted = 1;
            b->suspend_acked = -1;
            b->suspend_tries = 0;
            b->suspend_verify_pending = 0;
        }
    }
}

void sheng_battmgr_set_charge_limit(ShengBattmgr *b, uint32_t limit_pct)
{
    sheng_battmgr_set_charge_limit_source(b, limit_pct, limit_pct != 0u ? 1u : 0u);
}

uint32_t sheng_battmgr_thermal_level_max(const ShengBattmgr *b)
{
    if (!b) return SHENG_BATTMGR_THERMAL_MAX_DEFAULT;
    if (((b->valid >> BmThermalLevelMax) & 1u) != 0 &&
        b->value[BmThermalLevelMax] >= 1 && b->value[BmThermalLevelMax] <= 31) {
        const uint32_t reported = (uint32_t)b->value[BmThermalLevelMax];
        return reported < SHENG_BATTMGR_THERMAL_MAX_DEFAULT ? reported : SHENG_BATTMGR_THERMAL_MAX_DEFAULT;
    }
    return SHENG_BATTMGR_THERMAL_MAX_DEFAULT;
}

static void fold_thermal_drained(ShengBattmgr *b)
{
    /* I5-1: late replies drained without retiring verify_in_flight are already consumed from the wire. */
    b->thermal_verify_drained = 0u;
}

static void fold_fcc_drained(ShengBattmgr *b)
{
    /* I5-1: late replies drained without retiring verify_in_flight are already consumed from the wire. */
    b->fcc_verify_drained = 0u;
}

void sheng_battmgr_set_thermal_level(ShengBattmgr *b, int level)
{
    if (!b) return;
    if (level < 0) {
        b->thermal_wanted = -1;
        b->thermal_tries = 0;
        b->thermal_verify_queued = 0;
        b->thermal_release_active = 0;
        fold_thermal_drained(b);
        b->thermal_req_gen++;
        return;
    }
    const uint32_t max_lvl = sheng_battmgr_thermal_level_max(b);
    if ((uint32_t)level > max_lvl) level = (int)max_lvl;
    if (b->thermal_wanted == (int8_t)level) return;
    b->thermal_wanted = (int8_t)level;
    b->thermal_tries = 0;
    b->thermal_verify_queued = 0;
    b->thermal_release_active = 0;
    fold_thermal_drained(b);
    b->thermal_req_gen++;
}

void sheng_battmgr_set_fcc_ua(ShengBattmgr *b, uint32_t fcc_ua)
{
    if (!b) return;
    if (fcc_ua == 0u) {
        b->fcc_wanted = 0u;
        b->fcc_tries = 0;
        b->fcc_verify_queued = 0;
        b->thermal_release_active = 0;
        fold_fcc_drained(b);
        b->fcc_req_gen++;
        return;
    }
    if (fcc_ua < SHENG_BATTMGR_FCC_MIN_UA) fcc_ua = SHENG_BATTMGR_FCC_MIN_UA;
    if (fcc_ua > SHENG_BATTMGR_FCC_DEFAULT_UA) fcc_ua = SHENG_BATTMGR_FCC_DEFAULT_UA;
    if (b->fcc_wanted == fcc_ua) return;
    b->fcc_wanted = fcc_ua;
    b->fcc_tries = 0;
    b->fcc_verify_queued = 0;
    b->thermal_release_active = 0;
    fold_fcc_drained(b);
    b->fcc_req_gen++;
}

void sheng_battmgr_force_thermal_release_budget(ShengBattmgr *b, uint8_t prior_thermal_tries, uint8_t prior_fcc_tries)
{
    if (!b) return;
    fold_thermal_drained(b);
    fold_fcc_drained(b);
    b->thermal_req_gen++;
    b->fcc_req_gen++;
    b->thermal_release_active = 1u;
    b->thermal_wanted = 0;
    b->thermal_acked = -1;
    b->thermal_tries = prior_thermal_tries > SHENG_BATTMGR_THERMAL_MAX_TRIES
                       ? SHENG_BATTMGR_THERMAL_MAX_TRIES : prior_thermal_tries;
    b->thermal_verify_queued = 0;
    if (b->thermal_in_flight >= 0 || b->thermal_late_pending > 0)
        b->thermal_set_ambiguous = 1u;
    b->fcc_wanted = SHENG_BATTMGR_FCC_DEFAULT_UA;
    b->fcc_acked = 0u;
    b->fcc_tries = prior_fcc_tries > SHENG_BATTMGR_THERMAL_MAX_TRIES
                   ? SHENG_BATTMGR_THERMAL_MAX_TRIES : prior_fcc_tries;
    b->fcc_verify_queued = 0;
    if (b->fcc_in_flight != 0u || b->fcc_late_pending > 0)
        b->fcc_set_ambiguous = 1u;
}

void sheng_battmgr_force_thermal_release(ShengBattmgr *b)
{
    sheng_battmgr_force_thermal_release_budget(b, 0u, 0u);
}

void sheng_battmgr_clear_charge_limit_fault(ShengBattmgr *b)
{
    if (!b) return;
    b->charge_limit_faulted = 0;
    /* I6-1: stale cached BmSmartChg==0 must never satisfy verification after a clear fault. */
    b->smart_chg_ver++;
    b->valid &= ~(UINT64_C(1) << BmSmartChg);
}

void sheng_battmgr_force_clear_smart_chg_budget(ShengBattmgr *b, uint8_t saved_mode,
                                                uint8_t tries_used, uint8_t clear_stage)
{
    if (!b) return;
    /* B7-1: never overwrite a true MANUAL user limit, but ALWAYS clear auto 60% thermal bypass! */
    if (b->charge_limit_is_manual != 0u) return;
    const uint8_t mode = b->smart_chg_last_mode ? b->smart_chg_last_mode :
                         b->smart_chg_confirmed_mode ? b->smart_chg_confirmed_mode :
                         saved_mode ? saved_mode : 1u;
    b->smart_chg_mode = mode;
    b->smart_chg_unknown = 1;
    b->smart_chg_clear_verified = b->smart_verify_retries = 0;
    b->charge_limit_pct = 0u;
    b->smart_chg_clear_stage = (clear_stage >= 2u) ? 2u : 1u;
    b->smart_chg_applied_pct = 0u;
    b->charge_suspended_by_us = 1u;
    b->suspend_wanted = 0;
    b->suspend_acked = -1;
    b->suspend_tries = tries_used;
    b->suspend_verify_pending = 0;
    /* I6-1: force fresh BmSmartChg readback after reconnect/recovery clear. */
    b->smart_chg_ver++;
    b->valid &= ~(UINT64_C(1) << BmSmartChg);
}

void sheng_battmgr_force_clear_smart_chg(ShengBattmgr *b, uint8_t saved_mode)
{
    sheng_battmgr_force_clear_smart_chg_budget(b, saved_mode, 0u, 1u);
}

int sheng_battmgr_policy_cancel_in_flight(ShengBattmgr *b)
{
    if (!b) return BmIgnored;
    /* I8-2B: confirmed unsubmitted policy cancel (SHENG_ADSP_CANCEL_REMOVED) must NOT burn SET tries
     * or trigger smart_chg_fallback_clear() / smart_chg_give_up_clear()! */
    if (b->suspend_in_flight >= 0) {
        b->suspend_in_flight = -1;
        b->suspend_in_flight_val = 0;
        b->suspend_acked = -1;
        if (b->suspend_in_flight_ver == b->smart_chg_ver && b->suspend_tries) b->suspend_tries--;
        return BmIgnored;
    }
    if (b->thermal_in_flight >= 0 && b->thermal_in_flight_gen == b->thermal_req_gen && b->thermal_tries)
        --b->thermal_tries;
    if (b->fcc_in_flight && b->fcc_in_flight_gen == b->fcc_req_gen && b->fcc_tries) --b->fcc_tries;
    return sheng_battmgr_send_failed(b);
}

int sheng_battmgr_needs_resync(const ShengBattmgr *b)
{
    return (b && b->get_resync_needed != 0u) ? 1 : 0;
}

void sheng_battmgr_mark_in_flight_ambiguous(ShengBattmgr *b)
{
    if (!b) return;
    if (b->thermal_in_flight >= 0) {
        if (!b->thermal_in_flight_ambig && b->thermal_late_pending < 255u) b->thermal_late_pending++;
        b->thermal_in_flight_ambig = 1u;
        b->thermal_set_ambiguous = 1u;
    }
    if (b->fcc_in_flight != 0u) {
        if (!b->fcc_in_flight_ambig && b->fcc_late_pending < 255u) b->fcc_late_pending++;
        b->fcc_in_flight_ambig = 1u;
        b->fcc_set_ambiguous = 1u;
    }
}

void sheng_battmgr_cancel_thermal_writes(ShengBattmgr *b)
{
    if (!b) return;
    b->thermal_req_gen++;
    b->fcc_req_gen++;
    b->thermal_release_active = 0u;
    b->thermal_wanted = -1;
    b->thermal_tries = 0;
    b->thermal_verify_queued = 0;
    b->fcc_wanted = 0u;
    b->fcc_tries = 0;
    b->fcc_verify_queued = 0;
}

static void retry_verify(ShengBattmgr *b, unsigned field)
{
    uint8_t *retries;
    if (field == BmThermalLevel) {
        b->thermal_verify_in_flight = 0;
        if (b->thermal_verify_gen != b->thermal_req_gen) return;
        b->thermal_verify_queued = 1;
        retries = &b->thermal_verify_retries;
    } else if (field == BmChargeCurrent) {
        b->fcc_verify_in_flight = 0;
        if (b->fcc_verify_gen != b->fcc_req_gen) return;
        b->fcc_verify_queued = 1;
        retries = &b->fcc_verify_retries;
    } else {
        b->smart_verify_in_flight = 0;
        if (!b->suspend_verify_pending) return;
        retries = &b->smart_verify_retries;
    }
    b->valid &= ~(UINT64_C(1) << field);
    if (*retries < 3u) ++*retries;
    if (*retries >= 3u) b->get_resync_needed = 1;
}

int sheng_battmgr_send_failed(ShengBattmgr *b)
{
    if (!b) return BmIgnored;
    if (b->keyboard_in_flight >= 0) {b->keyboard_in_flight = -1; b->keyboard_result = -5; return BmIgnored;}
    if (b->suspend_in_flight >= 0) {
        const int8_t sent = b->suspend_in_flight;
        const uint32_t sent_val = b->suspend_in_flight_val;
        b->suspend_in_flight = -1;
        b->suspend_in_flight_val = 0;
        b->suspend_acked = -1;
        b->suspend_result = -5;
        if (b->suspend_in_flight_ver == b->smart_chg_ver && b->suspend_wanted == sent && sent_val == smart_chg_payload(b, sent) &&
            b->suspend_tries >= SHENG_BATTMGR_SUSPEND_MAX_TRIES) {
            if (sent == 1) smart_chg_fallback_clear(b);
            else smart_chg_give_up_clear(b);
        }
        return BmIgnored;
    }
    if (b->smart_verify_in_flight) {retry_verify(b, BmSmartChg); return BmIgnored;}
    if (b->thermal_verify_in_flight) {retry_verify(b, BmThermalLevel); b->thermal_get_drain_hit = 0u; b->thermal_result = -5; return BmIgnored;}
    if (b->fcc_verify_in_flight) {retry_verify(b, BmChargeCurrent); b->fcc_get_drain_hit = 0u; b->fcc_result = -5; return BmIgnored;}
    if (b->thermal_in_flight >= 0) {b->thermal_in_flight = -1; b->thermal_result = -5; return BmIgnored;}
    if (b->fcc_in_flight != 0u) {b->fcc_in_flight = 0u; b->fcc_result = -5; return BmIgnored;}
    if (b->limit_in_flight) {b->limit_in_flight = 0; b->limit_result = -5; return BmIgnored;}
    if (b->in_flight) {
        b->in_flight = 0;
        if (b->cursor == BmThermalLevel) b->thermal_get_drain_hit = 0u;
        if (b->cursor == BmChargeCurrent) b->fcc_get_drain_hit = 0u;
        if (b->cursor == BmTemperature) b->temp_get_drain_hit = 0u;
        if (b->cursor == BmSmartChg) b->smart_chg_get_drain_hit = 0u;
        if (++b->get_send_fails >= 3u) {
            b->errors++;
            b->valid &= ~(UINT64_C(1) << b->cursor);
            b->get_send_fails = 0;
            advance(b);
            return finish(b) ? BmCycleDone : BmIgnored;
        }
        return BmIgnored;
    }
    return BmIgnored;
}

int sheng_battmgr_busy(const ShengBattmgr *b)
{
    if (!b) return 0;
    return b->smart_verify_in_flight || b->in_flight || b->limit_in_flight || b->keyboard_in_flight >= 0 ||
           b->suspend_in_flight >= 0 || b->thermal_in_flight >= 0 || b->fcc_in_flight != 0u ||
           b->thermal_verify_in_flight || b->fcc_verify_in_flight;
}

int sheng_battmgr_thermal_write_pending(const ShengBattmgr *b)
{
    if (!b) return 0;
    if (b->thermal_in_flight >= 0 || b->thermal_verify_in_flight || b->thermal_verify_queued ||
        (b->thermal_wanted >= 0 && b->thermal_wanted != b->thermal_acked && b->thermal_tries < 3u))
        return 1;
    if (b->fcc_in_flight != 0u || b->fcc_verify_in_flight || b->fcc_verify_queued ||
        (b->fcc_wanted != 0u && b->fcc_wanted != b->fcc_acked && b->fcc_tries < 3u))
        return 1;
    return 0;
}

int sheng_battmgr_thermal_release_acked(const ShengBattmgr *b)
{
    if (!b) return 0;
    return b->thermal_wanted == 0 && b->thermal_acked == 0 &&
           b->thermal_in_flight < 0 && !b->thermal_verify_queued && !b->thermal_verify_in_flight &&
           b->fcc_wanted == SHENG_BATTMGR_FCC_DEFAULT_UA && b->fcc_acked == SHENG_BATTMGR_FCC_DEFAULT_UA &&
           b->fcc_in_flight == 0u && !b->fcc_verify_queued && !b->fcc_verify_in_flight;
}

int sheng_battmgr_thermal_release_failed(const ShengBattmgr *b)
{
    if (!b || sheng_battmgr_thermal_release_acked(b)) return 0;
    const int therm_dead = b->thermal_wanted == 0 && b->thermal_acked != 0 &&
                           b->thermal_in_flight < 0 && !b->thermal_verify_queued && !b->thermal_verify_in_flight &&
                           b->thermal_tries >= 3u;
    const int fcc_dead = b->fcc_wanted == SHENG_BATTMGR_FCC_DEFAULT_UA && b->fcc_acked != SHENG_BATTMGR_FCC_DEFAULT_UA &&
                         b->fcc_in_flight == 0u && !b->fcc_verify_queued && !b->fcc_verify_in_flight &&
                         b->fcc_tries >= 3u;
    return therm_dead || fcc_dead;
}

uint32_t sheng_battmgr_enable_request(uint8_t out[SHENG_BATTMGR_ENABLE_BYTES])
{
    header(out, SHENG_BATTMGR_OP_REQUEST_NOTIFICATION);
    put32(out + 12, 0);    /* battery 0 */
    put32(out + 16, 0);    /* power state */
    put32(out + 20, 1);    /* low capacity notification threshold, percent */
    put32(out + 24, 100);  /* high */
    return SHENG_BATTMGR_ENABLE_BYTES;
}

static void skip_to_wanted(ShengBattmgr *b)
{
    while (b->cursor < BmFields && kFields[b->cursor].slow && !b->slow_due) b->cursor++;
}

static void advance(ShengBattmgr *b)
{
    b->in_flight = 0;
    b->get_send_fails = 0;
    b->cursor++;
    skip_to_wanted(b);
}

void sheng_battmgr_refresh(ShengBattmgr *b, int slow)
{
    if (b->cursor != NO_CYCLE) {b->refresh_wanted = 1 + (slow != 0); return;}
    b->keyboard_tries = 0;  /* periodic cycles retry an unacknowledged state, at most three sends per cycle */
    if (!b->thermal_release_active) {
        if (!b->thermal_verify_queued && !b->thermal_verify_in_flight) b->thermal_tries = 0;
        if (!b->fcc_verify_queued && !b->fcc_verify_in_flight) b->fcc_tries = 0;
    }
    b->get_send_fails = 0;
    b->slow_due = slow || !(b->valid & (UINT64_C(1) << BmFull));
    b->cursor = 0;
    b->in_flight = 0;
    skip_to_wanted(b);
}

uint32_t sheng_battmgr_next(ShengBattmgr *b, uint8_t out[SHENG_BATTMGR_REQUEST_BYTES])
{
    if (sheng_battmgr_busy(b)) return 0;
    if (b->suspend_verify_pending && (b->sleep_freeze_enable || b->smart_verify_retries)) {
        header(out, SHENG_BATTMGR_OP_BOARD_GET);
        put32(out + 12, 0);
        put32(out + 16, SHENG_BATTMGR_SMART_CHG);
        put32(out + 20, 0);
        b->smart_chg_get_ver = b->smart_chg_ver;
        b->smart_chg_get_drain_hit = 0;
        b->smart_verify_in_flight = 1;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->keyboard_wanted >= 0 && b->keyboard_wanted != b->keyboard_acked && b->keyboard_tries < 3) {
        header(out, SHENG_BATTMGR_OP_BOARD_SET);
        put32(out + 12, 0);
        put32(out + 16, SHENG_BATTMGR_KEYBOARD_PLUGIN);
        put32(out + 20, (uint32_t)b->keyboard_wanted);
        b->keyboard_in_flight = b->keyboard_wanted;
        b->keyboard_acked = -1;  /* after a timeout the firmware may still have applied this write */
        b->keyboard_tries++;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->suspend_wanted >= 0 && b->suspend_wanted != b->suspend_acked && b->suspend_tries < SHENG_BATTMGR_SUSPEND_MAX_TRIES &&
        !(b->suspend_wanted == 1 && b->sleep_freeze_enable)) {
        b->smart_verify_retries = 0;
        if (b->suspend_wanted == 1 && b->smart_chg_mode == 0) b->smart_chg_mode = 1;
        if (b->suspend_wanted == 0 && b->smart_chg_clear_stage == 0) b->smart_chg_clear_stage = 1;
        const uint32_t val = smart_chg_payload(b, b->suspend_wanted);
        header(out, SHENG_BATTMGR_OP_BOARD_SET);
        put32(out + 12, 0);
        put32(out + 16, SHENG_BATTMGR_SMART_CHG);
        put32(out + 20, val);
        b->smart_chg_ver++;
        b->valid &= ~(UINT64_C(1) << BmSmartChg);
        b->suspend_in_flight_ver = b->smart_chg_ver;
        b->suspend_in_flight = b->suspend_wanted;
        b->suspend_in_flight_val = val;
        b->suspend_acked = -1;  /* after a timeout the firmware may still have applied this write */
        b->suspend_tries++;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->thermal_verify_queued && b->thermal_wanted >= 0) {
        header(out, SHENG_BATTMGR_OP_BATTERY_GET);
        put32(out + 12, 0);
        put32(out + 16, SHENG_BATTMGR_PROP_THERMAL_LEVEL);
        put32(out + 20, 0);
        b->thermal_verify_queued = 0;
        b->thermal_verify_in_flight = 1;
        b->thermal_get_drain_hit = 0u;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->fcc_verify_queued && b->fcc_wanted != 0u) {
        header(out, SHENG_BATTMGR_OP_BATTERY_GET);
        put32(out + 12, 0);
        put32(out + 16, SHENG_BATTMGR_PROP_CHARGE_CURRENT);
        put32(out + 20, 0);
        b->fcc_verify_queued = 0;
        b->fcc_verify_in_flight = 1;
        b->fcc_get_drain_hit = 0u;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->thermal_wanted >= 0 && b->thermal_wanted != b->thermal_acked && b->thermal_tries < 3) {
        header(out, SHENG_BATTMGR_OP_BATTERY_SET);
        put32(out + 12, 0);
        put32(out + 16, SHENG_BATTMGR_PROP_THERMAL_LEVEL);
        put32(out + 20, (uint32_t)b->thermal_wanted);
        b->thermal_verify_retries = 0;
        b->thermal_in_flight = b->thermal_wanted;
        b->thermal_in_flight_ambig = 0u;
        b->thermal_in_flight_gen = b->thermal_req_gen;
        b->thermal_acked = -1;
        b->thermal_tries++;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->fcc_wanted != 0u && b->fcc_wanted != b->fcc_acked && b->fcc_tries < 3) {
        header(out, SHENG_BATTMGR_OP_BATTERY_SET);
        put32(out + 12, 0);
        put32(out + 16, SHENG_BATTMGR_PROP_CHARGE_CURRENT);
        put32(out + 20, b->fcc_wanted);
        b->fcc_verify_retries = 0;
        b->fcc_in_flight = b->fcc_wanted;
        b->fcc_in_flight_ambig = 0u;
        b->fcc_in_flight_gen = b->fcc_req_gen;
        b->fcc_acked = 0u;
        b->fcc_tries++;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->limit_due) {
        header(out, SHENG_BATTMGR_OP_USB_SET);
        put32(out + 12, 0);
        put32(out + 16, 5);  /* input current limit */
        put32(out + 20, b->limit_due);
        b->limit_in_flight = b->limit_due;
        b->limit_due = 0;
        b->limit_tries++;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->cursor == NO_CYCLE || b->cursor >= BmFields) return 0;
    header(out, kFields[b->cursor].opcode);
    put32(out + 12, 0);
    put32(out + 16, kFields[b->cursor].property);
    put32(out + 20, 0);
    if (b->cursor == BmSmartChg) { b->smart_chg_get_ver = b->smart_chg_ver; b->smart_chg_get_drain_hit = 0u; }
    if (b->cursor == BmThermalLevel) b->thermal_get_drain_hit = 0u;
    if (b->cursor == BmChargeCurrent) b->fcc_get_drain_hit = 0u;
    if (b->cursor == BmTemperature) b->temp_get_drain_hit = 0u;
    b->in_flight = 1;
    return SHENG_BATTMGR_REQUEST_BYTES;
}

/* The input current limit a port type gets from the host side: a standard port (SDP 1) the configured value, a charging downstream port
 * (CDP 3) its 1.5 A; others (dedicated chargers, Type-C current, PD contracts) are the firmware's own. */
static uint32_t wanted_limit(const ShengBattmgr *b, int port)
{
    return port == 1 ? b->sdp_limit_ua : port == 3 ? 1500000u : 0u;
}

/* After a cycle: match SharkyWoA bm_evaluate_sdp_cdp_icl(): never touch ICL on PD/PD_DRP/PD_PPS
 * (6..8) ports; otherwise prefer RealType over UsbAdapter/UsbType for SDP/CDP limits, up to 3 tries. */
static void check_limit(ShengBattmgr *b)
{
    const int adap = (b->valid >> BmUsbAdapter) & 1u ? b->value[BmUsbAdapter] : 0;
    if (adap == 6 || adap == 7 || adap == 8) return;
    const int real_type = (b->valid >> BmRealType) & 1u ? b->value[BmRealType] : 0;
    const int port = real_type > 0 ? real_type : (adap > 0 ? adap : ((b->valid >> BmUsbType) & 1u ? b->value[BmUsbType] : 0));
    if (port != b->limit_port) {b->limit_port = port; b->limit_tries = 0;}
    const uint32_t want = wanted_limit(b, port);
    if (!want || b->limit_tries >= 3) return;
    if ((b->valid >> BmUsbLimit) & 1u && b->value[BmUsbLimit] >= (int32_t)want - 100000) return;  /* 100 mA under it: input limiting */
    b->limit_due = want;
}

/* Fails safe to firmware default (XM_PROP_SMART_CHG disabled via two-stage clear) so charging cannot remain wedged. */
static void smart_chg_fallback_clear(ShengBattmgr *b)
{
    b->charge_limit_faulted = 1;
    b->suspend_verify_pending = 0;
    b->suspend_wanted = 0;
    b->suspend_acked = -1;
    b->suspend_tries = 0;
    b->smart_chg_clear_stage = 1;
}

static void smart_chg_give_up_clear(ShengBattmgr *b)
{
    b->smart_chg_unknown = 1;
    b->smart_chg_ver++;
    b->valid &= ~(UINT64_C(1) << BmSmartChg);
    b->charge_limit_faulted = 1;
    b->suspend_verify_pending = 0;
    b->suspend_wanted = -1;
    b->suspend_acked = -1;
    b->suspend_tries = 0;
    b->charge_suspended_by_us = 0;
    b->smart_chg_applied_pct = 0;
    b->smart_chg_clear_stage = 0;
    b->smart_chg_mode = 0;
}

/* After a cycle: verify any pending XM_PROP_SMART_CHG (0x70) read-back, then maintain hardware-bypass limit policy. */
static void check_charge_limit(ShengBattmgr *b)
{
    if (b->suspend_verify_pending > 1) {
        b->suspend_verify_pending = 1;
        return;
    }
    if (b->suspend_verify_pending == 1) {
        b->suspend_verify_pending = 0;
        const int read_ok = ((b->valid >> BmSmartChg) & 1u) && !b->smart_chg_get_late &&
                            b->smart_chg_get_ver == b->smart_chg_ver;
        if (!read_ok) {
            b->suspend_verify_pending = 1;
            retry_verify(b, BmSmartChg);
            return;
        }
        b->smart_verify_retries = 0;
        const uint32_t rb = read_ok ? (uint32_t)b->value[BmSmartChg] : 0u;
        if (b->suspend_acked == 1) {
            if (read_ok && rb != 0u) {
                b->charge_suspended_by_us = 1;
                b->smart_chg_applied_pct = b->charge_limit_pct;
                b->smart_chg_confirmed_mode = b->smart_chg_last_mode;
                b->smart_chg_unknown = 0;
                b->smart_chg_clear_stage = 0;
                b->suspend_tries = 0;
                if (b->suspend_wanted == 1) b->suspend_wanted = -1;
            } else if (read_ok && rb == 0u && b->smart_chg_mode == 1) {
                /* ADSP ignored nav mode (0x03): automatically fall back once to global mode (0x11). */
                b->smart_chg_mode = 2;
                b->charge_suspended_by_us = 0;
                b->smart_chg_applied_pct = 0;
                b->suspend_acked = -1;
                b->suspend_tries = 0;
                b->suspend_wanted = 1;
                return;
            } else {
                b->suspend_result = -5;
                b->errors++;
                b->suspend_acked = -1;
                if (b->suspend_tries >= SHENG_BATTMGR_SUSPEND_MAX_TRIES) {
                    smart_chg_fallback_clear(b);
                    return;
                }
                b->suspend_wanted = 1;
                return;
            }
        } else if (b->suspend_acked == 0) {
            if (read_ok && rb == 0u) {
                b->charge_suspended_by_us = 0;
                b->smart_chg_applied_pct = 0;
                b->smart_chg_confirmed_mode = b->smart_chg_unknown = 0;
                b->smart_chg_clear_verified = 1;
                b->smart_chg_mode = 0;
                b->smart_chg_clear_stage = 0;
                b->suspend_tries = 0;
                if (b->suspend_wanted == 0) b->suspend_wanted = -1;
            } else if (read_ok && rb != 0u && b->smart_chg_clear_stage < 2) {
                /* Two-step clean disable: mode-disable (0x02/0x10) left read-back non-zero -> follow up with 0x00. */
                b->smart_chg_clear_stage = 2;
                b->suspend_acked = -1;
                b->suspend_tries = 0;
                b->suspend_wanted = 0;
                return;
            } else {
                b->suspend_result = -5;
                b->errors++;
                b->suspend_acked = -1;
                if (b->suspend_tries >= SHENG_BATTMGR_SUSPEND_MAX_TRIES) {
                    smart_chg_give_up_clear(b);
                    return;
                }
                b->suspend_wanted = 0;
                return;
            }
        }
    }

    if (b->charge_limit_pct == 0 || b->charge_limit_faulted) {
        if (b->charge_suspended_by_us || b->smart_chg_applied_pct || b->suspend_wanted == 1) {
            if (b->suspend_wanted != 0) {
                b->suspend_wanted = 0;
                b->suspend_acked = -1;
                b->suspend_tries = 0;
                b->suspend_verify_pending = 0;
                if (b->smart_chg_clear_stage == 0) b->smart_chg_clear_stage = 1;
            }
        }
        return;
    }

    if (b->suspend_in_flight >= 0 || b->suspend_wanted >= 0 || b->suspend_verify_pending > 0) return;

    if (b->smart_chg_applied_pct != b->charge_limit_pct) {
        if (b->smart_chg_mode == 0) b->smart_chg_mode = 1;
        b->smart_chg_clear_stage = 0;
        b->suspend_wanted = 1;
        b->suspend_acked = -1;
        b->suspend_tries = 0;
        return;
    }

    /* Do NOT clear smart_chg when unplugged. If ADSP later resets BmSmartChg to 0 while externally powered
     * (e.g. across replug), re-apply bounded by suspend_tries so it can never oscillate. */
    ShengBatterySnapshot s;
    sheng_battmgr_snapshot(b, &s);
    if (s.external && b->charge_suspended_by_us && ((b->valid >> BmSmartChg) & 1u) != 0 && b->value[BmSmartChg] == 0) {
        if (b->smart_chg_mode == 0) b->smart_chg_mode = 1;
        b->charge_suspended_by_us = 0;
        b->smart_chg_clear_stage = 0;
        b->suspend_wanted = 1;
        b->suspend_acked = -1;
        b->suspend_tries = 0;
    }
}

/* Ends the cycle when the cursor ran past the last field; starts the remembered one. Returns 1 when a cycle ended. */
static int finish(ShengBattmgr *b)
{
    if (b->cursor == NO_CYCLE || b->cursor < BmFields) return 0;
    b->cursor = NO_CYCLE;
    b->cycles_done++;
    check_limit(b);
    check_charge_limit(b);
    if (b->refresh_wanted) {
        const int slow = b->refresh_wanted == 2;
        b->refresh_wanted = 0;
        sheng_battmgr_refresh(b, slow);
    }
    return 1;
}

/* An untagged reply can consume an older GET without satisfying the current
 * one. Reopen the endpoint on repeated drain timeouts or before saturation. */
static void get_late_on_timeout(ShengBattmgr *b, uint8_t *late, uint8_t *drain_hit, uint8_t *strikes)
{
    if (*drain_hit) {
        *drain_hit = 0u;
        if (*strikes < 255u) (*strikes)++;
        if (*strikes >= 2u && b) b->get_resync_needed = 1u;
    } else {
        *strikes = 0u;
    }
    if (*late < 255u) (*late)++;
    if (*late >= 254u) b->get_resync_needed = 1;
}

void sheng_battmgr_timeout(ShengBattmgr *b)
{
    if (b->keyboard_in_flight >= 0) {b->keyboard_in_flight = -1; b->keyboard_result = -60; b->timeouts++; return;}
    if (b->suspend_in_flight >= 0) {
        const int8_t sent = b->suspend_in_flight;
        const uint32_t sent_val = b->suspend_in_flight_val;
        b->suspend_in_flight = -1;
        b->suspend_in_flight_val = 0;
        b->suspend_acked = -1;
        b->suspend_result = -60;
        b->timeouts++;
        if (b->suspend_in_flight_ver == b->smart_chg_ver && b->suspend_wanted == sent && sent_val == smart_chg_payload(b, sent) &&
            b->suspend_tries >= SHENG_BATTMGR_SUSPEND_MAX_TRIES) {
            if (sent == 1) {
                smart_chg_fallback_clear(b);
            } else {
                smart_chg_give_up_clear(b);
            }
        }
        return;
    }
    if (b->smart_verify_in_flight) {
        b->timeouts++;
        get_late_on_timeout(b, &b->smart_chg_get_late, &b->smart_chg_get_drain_hit, &b->smart_chg_get_lost_strikes);
        retry_verify(b, BmSmartChg);
        return;
    }
    if (b->thermal_verify_in_flight) {
        retry_verify(b, BmThermalLevel);
        b->thermal_result = -60;
        b->timeouts++;
        get_late_on_timeout(b, &b->thermal_get_late, &b->thermal_get_drain_hit, &b->thermal_get_lost_strikes);
        return;
    }
    if (b->fcc_verify_in_flight) {
        retry_verify(b, BmChargeCurrent);
        b->fcc_result = -60;
        b->timeouts++;
        get_late_on_timeout(b, &b->fcc_get_late, &b->fcc_get_drain_hit, &b->fcc_get_lost_strikes);
        return;
    }
    if (b->thermal_in_flight >= 0) {
        b->thermal_in_flight = -1;
        b->thermal_result = -60;
        b->timeouts++;
        /* M6-2: do not double-count if mark_in_flight_ambiguous already accounted for this request. */
        if (!b->thermal_in_flight_ambig && b->thermal_late_pending < 255u) b->thermal_late_pending++;
        b->thermal_in_flight_ambig = 0u;
        b->thermal_set_ambiguous = 1u;
        return;
    }
    if (b->fcc_in_flight != 0u) {
        b->fcc_in_flight = 0u;
        b->fcc_result = -60;
        b->timeouts++;
        if (!b->fcc_in_flight_ambig && b->fcc_late_pending < 255u) b->fcc_late_pending++;
        b->fcc_in_flight_ambig = 0u;
        b->fcc_set_ambiguous = 1u;
        return;
    }
    if (b->limit_in_flight) {b->limit_in_flight = 0; b->limit_result = -60; b->timeouts++; return;}
    if (b->cursor == NO_CYCLE || !b->in_flight) return;
    if (b->cursor == BmThermalLevel)
        get_late_on_timeout(b, &b->thermal_get_late, &b->thermal_get_drain_hit, &b->thermal_get_lost_strikes);
    if (b->cursor == BmChargeCurrent)
        get_late_on_timeout(b, &b->fcc_get_late, &b->fcc_get_drain_hit, &b->fcc_get_lost_strikes);
    if (b->cursor == BmTemperature)
        get_late_on_timeout(b, &b->temp_get_late, &b->temp_get_drain_hit, &b->temp_get_lost_strikes);
    if (b->cursor == BmSmartChg)
        get_late_on_timeout(b, &b->smart_chg_get_late, &b->smart_chg_get_drain_hit, &b->smart_chg_get_lost_strikes);
    b->timeouts++;
    b->last_timeout = b->cursor;
    b->valid &= ~(UINT64_C(1) << b->cursor);
    advance(b);
    finish(b);
}

int sheng_battmgr_receive(ShengBattmgr *b, const uint8_t *data, uint32_t length)
{
    if (length < 12 || le32(data) != SHENG_BATTMGR_OWNER) {b->ignored++; return BmIgnored;}
    const uint32_t type = le32(data + 4), opcode = le32(data + 8);
    if (opcode == SHENG_BATTMGR_OP_NOTIFICATION) {
        b->notifications++;
        sheng_battmgr_refresh(b, 0);
        return BmNotified;
    }
    if (type != SHENG_BATTMGR_TYPE_REQUEST) {b->ignored++; return BmIgnored;}
    if (opcode == SHENG_BATTMGR_OP_REQUEST_NOTIFICATION) {b->enabled = 1; return BmEnabled;}
    if (opcode == SHENG_BATTMGR_OP_BOARD_SET) {
        if (length < 24) {b->ignored++; return BmIgnored;}
        const uint32_t prop = le32(data + 12);
        if (prop == SHENG_BATTMGR_KEYBOARD_PLUGIN) {
            if (b->keyboard_in_flight < 0) {b->ignored++; return BmIgnored;}
            b->keyboard_result = (int32_t)le32(data + 20);
            if (!b->keyboard_result) {
                b->keyboard_acked = b->keyboard_in_flight;
                b->keyboard_sets++;
                sheng_battmgr_refresh(b, 0);
            } else b->errors++;
            b->keyboard_in_flight = -1;
            return BmAnswer;
        }
        if (prop == SHENG_BATTMGR_SMART_CHG) {
            if (b->suspend_in_flight < 0) {b->ignored++; return BmIgnored;}
            sheng_battmgr_submitted(b);
            const int8_t sent = b->suspend_in_flight;
            const uint32_t sent_val = b->suspend_in_flight_val;
            b->suspend_in_flight = -1;
            b->suspend_in_flight_val = 0;
            b->suspend_result = (int32_t)le32(data + 20);
            const int matches_current = b->suspend_in_flight_ver == b->smart_chg_ver && b->suspend_wanted == sent && sent_val == smart_chg_payload(b, sent);
            if (!b->suspend_result) {
                b->suspend_sets++;
                if (matches_current) {
                    b->suspend_acked = sent;
                    const int passed_field = b->cursor != NO_CYCLE && b->cursor > BmSmartChg;
                    b->suspend_verify_pending = passed_field ? 2 : 1;
                    if (!b->sleep_freeze_enable && (b->cursor == NO_CYCLE || passed_field))
                        sheng_battmgr_refresh(b, 0);  /* read BmSmartChg back after this write */
                } else {
                    b->suspend_acked = -1;
                    if (sent == 1) b->smart_chg_applied_pct = (uint8_t)(sent_val >> 16);
                }
            } else {
                b->errors++;
                b->suspend_acked = -1;
                if (matches_current && b->suspend_tries >= SHENG_BATTMGR_SUSPEND_MAX_TRIES) {
                    if (sent == 1) {
                        if (b->charge_suspended_by_us || b->smart_chg_applied_pct) {
                            smart_chg_fallback_clear(b);
                        } else {
                            b->charge_limit_faulted = 1;
                            b->suspend_wanted = -1;
                            b->suspend_verify_pending = 0;
                            b->smart_chg_mode = 0;
                            b->smart_chg_clear_stage = 0;
                        }
                    } else {
                        smart_chg_give_up_clear(b);
                    }
                }
            }
            return BmAnswer;
        }
        b->ignored++;
        return BmIgnored;
    }
    if (opcode == SHENG_BATTMGR_OP_BATTERY_SET) {
        if (length < 24) {b->ignored++; return BmIgnored;}
        const uint32_t prop = le32(data + 12);
        const uint32_t echoed = le32(data + 16);
        const int32_t res = (int32_t)le32(data + 20);
        if (prop == SHENG_BATTMGR_PROP_THERMAL_LEVEL) {
            if (b->thermal_in_flight < 0) {
                if (b->thermal_late_pending > 0) b->thermal_late_pending--;
                b->ignored++;
                return BmIgnored;
            }
            /* B2: unconditionally reject a non-zero echo that contradicts the in-flight request. */
            if (echoed != 0u && echoed != (uint32_t)b->thermal_in_flight) {
                if (b->thermal_late_pending > 0) b->thermal_late_pending--;
                b->ignored++;
                return BmIgnored;
            }
            const int8_t sent = b->thermal_in_flight;
            const uint32_t sent_gen = b->thermal_in_flight_gen;
            b->thermal_in_flight = -1;
            b->thermal_result = res;
            if (!res) {
                if (b->thermal_set_ambiguous) {
                    if (b->thermal_late_pending > 0) b->thermal_late_pending--;
                    /* I4-2: only verify when send-time gen/target still match current demand. */
                    b->thermal_acked = -1;
                    if (b->thermal_wanted == sent && b->thermal_req_gen == sent_gen) {
                        b->thermal_verify_queued = 1u;
                        b->thermal_verify_target = (uint8_t)sent;
                        b->thermal_verify_gen = sent_gen;
                    }
                } else {
                    b->thermal_acked = sent;
                    b->thermal_sets++;
                }
            } else {
                b->errors++;
                if (b->thermal_late_pending > 0) b->thermal_late_pending--;
            }
            return BmAnswer;
        }
        if (prop == SHENG_BATTMGR_PROP_CHARGE_CURRENT) {
            if (b->fcc_in_flight == 0u) {
                if (b->fcc_late_pending > 0) b->fcc_late_pending--;
                b->ignored++;
                return BmIgnored;
            }
            /* B2: unconditionally reject a non-zero echo that contradicts the in-flight request. */
            if (echoed != 0u && echoed != b->fcc_in_flight) {
                if (b->fcc_late_pending > 0) b->fcc_late_pending--;
                b->ignored++;
                return BmIgnored;
            }
            const uint32_t sent = b->fcc_in_flight;
            const uint32_t sent_gen = b->fcc_in_flight_gen;
            b->fcc_in_flight = 0u;
            b->fcc_result = res;
            if (!res) {
                if (b->fcc_set_ambiguous) {
                    if (b->fcc_late_pending > 0) b->fcc_late_pending--;
                    /* I4-2: only verify when send-time gen/target still match current demand. */
                    b->fcc_acked = 0u;
                    if (b->fcc_wanted == sent && b->fcc_req_gen == sent_gen) {
                        b->fcc_verify_queued = 1u;
                        b->fcc_verify_target = sent;
                        b->fcc_verify_gen = sent_gen;
                    }
                } else {
                    b->fcc_acked = sent;
                    b->fcc_sets++;
                }
            } else {
                b->errors++;
                if (b->fcc_late_pending > 0) b->fcc_late_pending--;
            }
            return BmAnswer;
        }
        b->ignored++;
        return BmIgnored;
    }
    if (opcode == SHENG_BATTMGR_OP_BATTERY_GET && length >= 24) {
        const uint32_t prop = le32(data + 12);
        const uint32_t val = le32(data + 16);
        const uint32_t res = le32(data + 20);
        if (b->thermal_verify_in_flight && prop == SHENG_BATTMGR_PROP_THERMAL_LEVEL) {
            b->responses++;
            if (b->thermal_get_late > 0) {
                /* B5-2/B6-2: drain late reply WITHOUT retiring verify_in_flight; arm lost-reply guard. */
                b->thermal_get_late--;
                b->thermal_get_drain_hit = 1u;
                b->thermal_acked = -1;
                b->ignored++;
                return BmIgnored;
            }
            b->thermal_get_drain_hit = 0u; b->thermal_get_lost_strikes = 0u;
            b->thermal_verify_in_flight = 0;
            if (!res) {
                b->value[BmThermalLevel] = (int32_t)val;
                b->valid |= UINT64_C(1) << BmThermalLevel;
                if ((int32_t)val == (int32_t)b->thermal_verify_target &&
                    b->thermal_wanted == (int8_t)b->thermal_verify_target &&
                    b->thermal_verify_gen == b->thermal_req_gen) {
                    b->thermal_acked = b->thermal_wanted;
                    b->thermal_sets++;
                    b->thermal_set_ambiguous = 0u;
                    b->thermal_late_pending = 0u;
                    b->thermal_verify_drained = 0u;
                } else {
                    b->thermal_acked = -1;
                }
            } else {
                b->errors++;
                retry_verify(b, BmThermalLevel);
                b->thermal_acked = -1;
            }
            return BmAnswer;
        }
        if (b->fcc_verify_in_flight && prop == SHENG_BATTMGR_PROP_CHARGE_CURRENT) {
            b->responses++;
            if (b->fcc_get_late > 0) {
                /* B5-2/B6-2: drain late reply WITHOUT retiring verify_in_flight; arm lost-reply guard. */
                b->fcc_get_late--;
                b->fcc_get_drain_hit = 1u;
                b->fcc_acked = 0u;
                b->ignored++;
                return BmIgnored;
            }
            b->fcc_get_drain_hit = 0u; b->fcc_get_lost_strikes = 0u;
            b->fcc_verify_in_flight = 0;
            if (!res) {
                b->value[BmChargeCurrent] = (int32_t)val;
                b->valid |= UINT64_C(1) << BmChargeCurrent;
                if (val == b->fcc_verify_target &&
                    b->fcc_wanted == b->fcc_verify_target &&
                    b->fcc_verify_gen == b->fcc_req_gen) {
                    b->fcc_acked = b->fcc_wanted;
                    b->fcc_sets++;
                    b->fcc_set_ambiguous = 0u;
                    b->fcc_late_pending = 0u;
                    b->fcc_verify_drained = 0u;
                } else {
                    b->fcc_acked = 0u;
                }
            } else {
                b->errors++;
                retry_verify(b, BmChargeCurrent);
                b->fcc_acked = 0u;
            }
            return BmAnswer;
        }
        /* I1: drain unsolicited late OP_BATTERY_GET replies when no matching GET is in flight. */
        const int normal_therm = (b->cursor == BmThermalLevel && b->in_flight);
        const int normal_fcc = (b->cursor == BmChargeCurrent && b->in_flight);
        if (prop == SHENG_BATTMGR_PROP_THERMAL_LEVEL && !normal_therm) {
            if (b->thermal_get_late > 0) {b->thermal_get_late--; b->ignored++; return BmIgnored;}
            if (b->thermal_verify_drained > 0) {b->thermal_verify_drained--; b->ignored++; return BmIgnored;}
        }
        if (prop == SHENG_BATTMGR_PROP_CHARGE_CURRENT && !normal_fcc) {
            if (b->fcc_get_late > 0) {b->fcc_get_late--; b->ignored++; return BmIgnored;}
        }
        if (prop == kFields[BmTemperature].property && !(b->cursor == BmTemperature && b->in_flight)) {
            if (b->temp_get_late > 0) {b->temp_get_late--; b->ignored++; return BmIgnored;}
        }
    }
    if (opcode == SHENG_BATTMGR_OP_BOARD_GET && length >= 24) {
        const uint32_t prop = le32(data + 12);
        if (prop == SHENG_BATTMGR_SMART_CHG && b->smart_verify_in_flight) {
            if (b->smart_chg_get_late) {
                --b->smart_chg_get_late;
                b->smart_chg_get_drain_hit = 1;
                return BmIgnored;
            }
            b->smart_verify_in_flight = 0;
            b->smart_chg_get_lost_strikes = 0;
            if (b->smart_chg_get_ver != b->smart_chg_ver) return BmAnswer;
            if (le32(data + 20)) retry_verify(b, BmSmartChg);
            else {
                b->value[BmSmartChg] = (int32_t)le32(data + 16);
                b->valid |= UINT64_C(1) << BmSmartChg;
                b->suspend_verify_pending = 1;
                check_charge_limit(b);
            }
            return BmAnswer;
        }
        if (prop == kFields[BmSmartChg].property && !(b->cursor == BmSmartChg && b->in_flight)) {
            if (b->smart_chg_get_late > 0u) {b->smart_chg_get_late--; b->ignored++; return BmIgnored;}
        }
    }
    if (opcode == SHENG_BATTMGR_OP_USB_SET) {
        if (!b->limit_in_flight || length < 24 || le32(data + 12) != 5) {b->ignored++; return BmIgnored;}
        b->limit_result = (int32_t)le32(data + 20);
        if (!b->limit_result) b->limit_sets++;
        b->limit_in_flight = 0;
        sheng_battmgr_refresh(b, 0);  /* read the limit back */
        return BmAnswer;
    }
    if (b->cursor == NO_CYCLE || b->cursor >= BmFields || !b->in_flight || length < 24) {b->ignored++; return BmIgnored;}
    const uint32_t property = le32(data + 12), value = le32(data + 16), result = le32(data + 20);
    if (opcode != kFields[b->cursor].opcode || property != kFields[b->cursor].property) {b->ignored++; return BmIgnored;}
    b->responses++;
    /* B5-2/B6-2: late GET drain keeps in-flight GET active and arms lost-reply guard against infinite drop loops. */
    if (b->cursor == BmThermalLevel && b->thermal_get_late > 0u) {
        b->thermal_get_late--;
        b->thermal_get_drain_hit = 1u;
        b->valid &= ~(UINT64_C(1) << b->cursor);
        b->ignored++;
        return BmIgnored;
    }
    if (b->cursor == BmChargeCurrent && b->fcc_get_late > 0u) {
        b->fcc_get_late--;
        b->fcc_get_drain_hit = 1u;
        b->valid &= ~(UINT64_C(1) << b->cursor);
        b->ignored++;
        return BmIgnored;
    }
    if (b->cursor == BmTemperature && b->temp_get_late > 0u) {
        b->temp_get_late--;
        b->temp_get_drain_hit = 1u;
        b->valid &= ~(UINT64_C(1) << b->cursor);
        b->ignored++;
        return BmIgnored;
    }
    if (b->cursor == BmSmartChg && b->smart_chg_get_late > 0u) {
        b->smart_chg_get_late--;
        b->smart_chg_get_drain_hit = 1u;
        b->valid &= ~(UINT64_C(1) << b->cursor);
        b->ignored++;
        return BmIgnored;
    }
    if (b->cursor == BmThermalLevel) { b->thermal_get_drain_hit = 0u; b->thermal_get_lost_strikes = 0u; }
    if (b->cursor == BmChargeCurrent) { b->fcc_get_drain_hit = 0u; b->fcc_get_lost_strikes = 0u; }
    if (b->cursor == BmTemperature) { b->temp_get_drain_hit = 0u; b->temp_get_lost_strikes = 0u; }
    if (b->cursor == BmSmartChg) { b->smart_chg_get_drain_hit = 0u; b->smart_chg_get_lost_strikes = 0u; }
    if (result) {
        b->errors++;
        b->valid &= ~(UINT64_C(1) << b->cursor);
    } else if (b->cursor == BmSmartChg && b->smart_chg_get_ver != b->smart_chg_ver) {
        /* I6-1: discard BmSmartChg readback issued before a subsequent enable/disable/fault mutation. */
        b->valid &= ~(UINT64_C(1) << BmSmartChg);
    } else {
        b->value[b->cursor] = (int32_t)value;
        b->valid |= UINT64_C(1) << b->cursor;
        b->charge_known |= (UINT64_C(1) << b->cursor) & ((UINT64_C(1) << BmStatus) | (UINT64_C(1) << BmUsbOnline));
    }
    advance(b);
    return finish(b) ? BmCycleDone : BmAnswer;
}

/* POWER_SUPPLY_USB_TYPE (unknown 0, SDP 1, DCP 2, CDP 3, ACA 4, C 5, PD 6, PD_DRP 7, PD_PPS 8) to the kIOPSFamilyCode values (the
 * USB family's error space, 0xe0004000 + n: host 0, dedicated charging port 4, downstream charging port 5, unknown 7, Type-C 9, PD 10). */
static uint32_t family(int type)
{
    switch (type) {
    case 1: return 0xe0004000u;
    case 2: return 0xe0004004u;
    case 3: return 0xe0004005u;
    case 5: return 0xe0004009u;
    case 6: case 7: case 8: return 0xe000400au;
    default: return 0xe0004007u;
    }
}

void sheng_battmgr_snapshot(const ShengBattmgr *b, ShengBatterySnapshot *s)
{
#define HAS(f) ((int)(((b->valid | b->charge_known) >> (f)) & 1u))
#define V(f) (b->value[(f)])
    const int status = HAS(BmStatus) ? V(BmStatus) : 0;  /* POWER_SUPPLY_STATUS: 1 charging, 2 discharging, 3 not charging, 4 full */
    s->present = HAS(BmPresent) ? V(BmPresent) != 0 : HAS(BmCapacity);
    s->external_known = HAS(BmUsbOnline);
    s->status_known = HAS(BmStatus);
    s->external = HAS(BmUsbOnline) && V(BmUsbOnline) != 0;
    const int gauges = HAS(BmGauge1Remaining) && HAS(BmGauge1Full) && HAS(BmGauge2Remaining) && HAS(BmGauge2Full);
    const int64_t remaining = gauges ? (int64_t)(uint32_t)V(BmGauge1Remaining) + (uint32_t)V(BmGauge2Remaining) : 0;
    const int64_t full = gauges ? (int64_t)(uint32_t)V(BmGauge1Full) + (uint32_t)V(BmGauge2Full) : 0;
    const int64_t pct64 = full > 0
        ? ((remaining * 100 + full / 2) / full)
        : HAS(BmCapacity) ? (((int64_t)V(BmCapacity) + 50) / 100) : 0;
    s->percent = pct64 < 0 ? 0 : pct64 > 100 ? 100 : (int)pct64;
    s->charge_known = full > 0 || HAS(BmCapacity);
    s->voltage_mv = HAS(BmVoltage) ? (int)((int64_t)V(BmVoltage) / 1000) : 0;
    s->current_ma = HAS(BmCurrent) ? (int)(-(int64_t)V(BmCurrent) / 1000) : 0;
    int adapter = 0;
    if (s->external) {
        adapter = HAS(BmUsbAdapter) && V(BmUsbAdapter) > 0 ? V(BmUsbAdapter) : HAS(BmUsbType) ? V(BmUsbType) : 0;
        if (adapter < 6 && HAS(BmRealType) && V(BmRealType) >= 6 && V(BmRealType) <= 8) adapter = V(BmRealType);
    }
    /* A weak 500 mA SDP computer port with net battery drain is connected externally, not actively charging. */
    const int sdp_net_discharge = s->external && adapter == 1 && HAS(BmCurrent) && s->current_ma < -50;
    const int bypass_holding = s->external && b->charge_suspended_by_us && b->charge_limit_pct > 0 &&
                               s->percent >= (int)b->charge_limit_pct && (!HAS(BmCurrent) || s->current_ma <= 150);
    s->charge_inhibited = bypass_holding;
    s->charging = s->external && status == 1 && !sdp_net_discharge && !bypass_holding;
    s->fully_charged = s->external && (status == 4 || s->percent == 100);
    s->warn = s->present && s->external_known && !s->external && s->charge_known && s->percent <= 10;
    s->critical = s->present && s->external_known && !s->external && s->percent <= 2;
    /* -40 to 90 C; the firmware answers a fixed out-of-range value when it has no reading */
    s->temperature_valid = HAS(BmTemperature) && V(BmTemperature) >= -4000 && V(BmTemperature) <= 9000;
    s->temperature = s->temperature_valid ? V(BmTemperature) : 0;
    s->raw_mah = gauges && remaining > 0 ? (int)(remaining > 100000 ? remaining / 1000 : remaining)
                                         : HAS(BmCharge) ? V(BmCharge) / 1000 : 0;
    s->full_mah = HAS(BmFull) ? V(BmFull) / 1000 : 0;
    s->design_mah = HAS(BmDesign) ? V(BmDesign) / 1000 : 0;
    s->cycles = HAS(BmCycles) ? V(BmCycles) : 0;
    /* The gauge reports times in seconds, and a negative or huge value when it has none. */
    s->time_to_empty_min = HAS(BmTimeToEmpty) && V(BmTimeToEmpty) > 0 && V(BmTimeToEmpty) < 100 * 3600 ? V(BmTimeToEmpty) / 60 : -1;
    s->time_to_full_min = HAS(BmTimeToFull) && V(BmTimeToFull) > 0 && V(BmTimeToFull) < 100 * 3600 ? V(BmTimeToFull) / 60 : -1;
    if (s->external) {
        s->adapter_family = family(adapter);
        s->adapter_mv = HAS(BmUsbVoltage) ? V(BmUsbVoltage) / 1000 : 0;
        s->adapter_ma = HAS(BmUsbMax) && V(BmUsbMax) > 0 ? V(BmUsbMax) / 1000 : HAS(BmUsbCurrent) ? V(BmUsbCurrent) / 1000 : 0;
        if (s->adapter_mv < 0) s->adapter_mv = 0;
        if (s->adapter_ma < 0) s->adapter_ma = -s->adapter_ma;
        const int measured_watts = (int)(((int64_t)s->adapter_mv * s->adapter_ma + 500000) / 1000000);
        const int verified_pd = adapter >= 6 && adapter <= 8 && HAS(BmPdVerified) && V(BmPdVerified) != 0;
        s->adapter_watts = HAS(BmPowerMax) && V(BmPowerMax) > 0 && (verified_pd || measured_watts <= 0)
            ? V(BmPowerMax) : measured_watts;
    } else {
        s->adapter_family = 0;
        s->adapter_mv = s->adapter_ma = s->adapter_watts = 0;
    }
    s->health_valid = HAS(BmHealth);
    s->health = s->health_valid ? V(BmHealth) : 0;
    if (HAS(BmSoh) && V(BmSoh) >= 1 && V(BmSoh) <= 120) {
        s->soh = V(BmSoh) > 100 ? 100 : V(BmSoh);
    } else {
        s->soh = 0;
    }
    if (s->soh > 0) {
        s->max_capacity_percent = s->soh;
    } else if (s->full_mah > 0 && s->design_mah > 0) {
        int mcp = (int)(((int64_t)s->full_mah * 100 + s->design_mah / 2) / s->design_mah);
        s->max_capacity_percent = mcp < 1 ? 1 : mcp > 100 ? 100 : mcp;
    } else {
        s->max_capacity_percent = 0;
    }
    /* POWER_SUPPLY_HEALTH: 0 UNKNOWN, 1 GOOD, 11 WARM, 12 COOL are normal; other codes or <80% capacity indicate Check Battery. */
    const int bad_hw_health = s->health_valid &&
        s->health != 0 && s->health != 1 && s->health != 11 && s->health != 12;
    const int degraded_soh = s->max_capacity_percent > 0 && s->max_capacity_percent < 80;
    s->health_good = !(bad_hw_health || degraded_soh);
#undef HAS
#undef V
}

void sheng_battmgr_ac_debounce_init(ShengAcDebounce *d)
{
    d->effective = -1;
    d->confirms = 0;
    d->drop_pending = 0;
    d->drop_start_ms = 0;
    d->last_confirm_ms = 0;
}

int sheng_battmgr_ac_debounce(ShengAcDebounce *d, int external_known, int raw_external,
                              int ucsi_disconnected, uint64_t now_ms, int *effective_out)
{
    if (!external_known) {
        if (effective_out) *effective_out = d->effective > 0 ? 1 : 0;
        return d->drop_pending ? BmAcDebouncePending : BmAcDebounceStable;
    }
    const int raw = raw_external != 0;
    if (d->effective < 0 || raw) {
        d->effective = (int8_t)raw;
        d->confirms = 0;
        d->drop_pending = 0;
        d->drop_start_ms = 0;
        d->last_confirm_ms = 0;
        if (effective_out) *effective_out = raw;
        return BmAcDebounceStable;
    }
    if (d->effective == 0 || ucsi_disconnected) {
        d->effective = 0;
        d->confirms = 0;
        d->drop_pending = 0;
        d->drop_start_ms = 0;
        d->last_confirm_ms = 0;
        if (effective_out) *effective_out = 0;
        return BmAcDebounceStable;
    }
    /* 1 -> 0 without explicit UCSI disconnect: hold AC true until SHENG_AC_DEBOUNCE_CONFIRMS spaced confirmations. */
    if (!d->drop_pending) {
        d->drop_pending = 1;
        d->confirms = 0;
        d->drop_start_ms = now_ms;
        d->last_confirm_ms = now_ms;
        if (effective_out) *effective_out = 1;
        return BmAcDebouncePending;
    }
    if (now_ms >= d->last_confirm_ms && now_ms - d->last_confirm_ms >= SHENG_AC_DEBOUNCE_MIN_STEP_MS) {
        d->confirms++;
        d->last_confirm_ms = now_ms;
    }
    if (d->confirms >= SHENG_AC_DEBOUNCE_CONFIRMS) {
        d->effective = 0;
        d->confirms = 0;
        d->drop_pending = 0;
        d->drop_start_ms = 0;
        d->last_confirm_ms = 0;
        if (effective_out) *effective_out = 0;
        return BmAcDebounceStable;
    }
    if (effective_out) *effective_out = 1;
    return BmAcDebouncePending;
}

int sheng_battmgr_power_change(int *last_external, int external_known, int external)
{
    if (!external_known) return BmPowerSame;
    const int now = external != 0, before = *last_external;
    *last_external = now;
    if (before < 0 || before == now) return BmPowerSame;
    return now ? BmPowerConnected : BmPowerDisconnected;
}

int sheng_battmgr_root_ac_sync(int *root_ac_sent, int external_known, int external, int has_root)
{
    if (!external_known || !has_root) return 0;
    const int now = external != 0;
    if (*root_ac_sent == now) return 0;
    *root_ac_sent = now;
    return 1;
}

int sheng_battmgr_should_request_user_active(int power_change, int wake_on_ac, int panel_off)
{
    if (power_change == BmPowerSame) return 0;
    if (!wake_on_ac && panel_off) return 0;
    return 1;
}

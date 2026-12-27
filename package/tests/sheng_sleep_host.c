// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of sheng's platform sleep wake sources (package/ShengSleep.h): the TLMM interrupt enables kept while asleep, the lid's
// detection, the power key's check and the wake press the buttons thread does not report.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../ShengSleep.h"

static unsigned checks;
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);} ++checks;} while (0)

// The lid pin as KeyboardProbe sets it: target AP (3 << 5), raw status (bit 4), both edges (3 << 2), polarity (bit 1), enabled.
#define LID_CFG 0x7fu

static void fill(uint32_t cfg[SHENG_SLEEP_GPIO_COUNT])
{
    for (uint32_t i = 0; i < SHENG_SLEEP_GPIO_COUNT; ++i) cfg[i] = 0x60u | ((i % 4u) << 2) | ((i & 1u) << 1) | 1u;
    cfg[SHENG_SLEEP_LID_GPIO] = LID_CFG;
}

static void tlmm_keep_only_lid(void)
{
    uint32_t cfg[SHENG_SLEEP_GPIO_COUNT], out[SHENG_SLEEP_GPIO_COUNT];
    fill(cfg);
    sheng_sleep_tlmm_keep(cfg, out);
    for (uint32_t i = 0; i < SHENG_SLEEP_GPIO_COUNT; ++i) {
        if (i == SHENG_SLEEP_LID_GPIO) {
            CHECK(out[i] == cfg[i]);
        } else {
            CHECK((out[i] & SHENG_SLEEP_INTR_ENABLE) == 0);
            CHECK((out[i] | SHENG_SLEEP_INTR_ENABLE) == cfg[i]);   // polarity, detection, target unchanged
        }
    }
}

// A pin routed to another processor (INTR_CFG target bits 7:5 not 3, the application processor) is that processor's: left as it is.
static void tlmm_keep_leaves_other_targets(void)
{
    uint32_t cfg[SHENG_SLEEP_GPIO_COUNT], out[SHENG_SLEEP_GPIO_COUNT];
    fill(cfg);
    cfg[10] = (0u << 5) | (1u << 2) | 1u;               // target 0
    cfg[11] = (4u << 5) | (3u << 2) | 1u;               // target 4
    sheng_sleep_tlmm_keep(cfg, out);
    CHECK(out[10] == cfg[10] && out[11] == cfg[11]);
    CHECK((out[12] & SHENG_SLEEP_INTR_ENABLE) == 0);    // an application processor pin next to them is still turned off
}

static void tlmm_two_rounds(void)
{
    uint32_t cfg[SHENG_SLEEP_GPIO_COUNT], copy[SHENG_SLEEP_GPIO_COUNT], a[SHENG_SLEEP_GPIO_COUNT], b[SHENG_SLEEP_GPIO_COUNT];
    fill(cfg);
    memcpy(copy, cfg, sizeof cfg);
    sheng_sleep_tlmm_keep(cfg, a);
    sheng_sleep_tlmm_keep(cfg, b);
    CHECK(memcmp(a, b, sizeof a) == 0);
    CHECK(memcmp(cfg, copy, sizeof cfg) == 0);
}

static void reserved_pins_not_usable(void)
{
    CHECK(sheng_sleep_pin_usable(35));
    for (uint32_t i = 36; i < 40; ++i) CHECK(!sheng_sleep_pin_usable(i));
    CHECK(sheng_sleep_pin_usable(40));
    CHECK(sheng_sleep_pin_usable(SHENG_SLEEP_LID_GPIO));
    CHECK(sheng_sleep_pin_usable(SHENG_SLEEP_GPIO_COUNT - 1));
    CHECK(!sheng_sleep_pin_usable(SHENG_SLEEP_GPIO_COUNT));
}

static void lid_open_wakes(void) {CHECK(sheng_sleep_lid_wakes(1u) == 1); CHECK(sheng_sleep_lid_wakes(3u) == 1);}
static void lid_closed_sleeps(void) {CHECK(sheng_sleep_lid_wakes(0u) == 0); CHECK(sheng_sleep_lid_wakes(2u) == 0);}

// Closed when the sleep began: level high while asleep, so a lid already open when the wait starts holds the interrupt pending.
static void lid_level_high_when_closed_at_sleep(void)
{
    CHECK(sheng_sleep_lid_cfg(LID_CFG, 1) == 0x73u);   // detection 0 (level), polarity high, enabled; target and raw status kept
    CHECK(sheng_sleep_lid_cfg(0x6du, 1) == 0x63u);
    CHECK(sheng_sleep_lid_cfg(0x6cu, 1) == 0x63u);     // enabled even if it was not
}

// Open when the sleep began (the menu's Sleep): the lid keeps its edges; closing it does not wake, opening it again does.
static void lid_unchanged_when_open_at_sleep(void)
{
    CHECK(sheng_sleep_lid_cfg(LID_CFG, 0) == LID_CFG);
}

static void lid_open_before_wait_wakes_at_once(void)
{
    const uint32_t cfg = sheng_sleep_lid_cfg(LID_CFG, 1);
    CHECK((cfg & (3u << 2)) == 0 && (cfg & (1u << 1)) && (cfg & SHENG_SLEEP_INTR_ENABLE));   // pending while the line is high
    CHECK(sheng_sleep_lid_wakes(1u) == 1);
}

static void power_pressed_wakes(void) {CHECK(sheng_sleep_power_wakes(0x80u, 0) == 1); CHECK(sheng_sleep_power_wakes(0xc0u, 0x40u) == 1);}
static void power_latched_counts_as_pressed(void) {CHECK(sheng_sleep_power_wakes(0, 0x80u) == 1);}
static void power_idle_sleeps(void)
{
    CHECK(sheng_sleep_power_wakes(0, 0) == 0);
    CHECK(sheng_sleep_power_wakes(0x40u, 0x40u) == 0);   // volume down (RESIN) only
    CHECK(sheng_sleep_power_wakes(0x01u, 0x01u) == 0);
}

static void wake_press_and_release_swallowed(void)
{
    int pending = 1;
    CHECK(sheng_sleep_swallow(&pending, 1) == 0);
    CHECK(pending == 1);
    CHECK(sheng_sleep_swallow(&pending, 1) == 0);   // still held
    CHECK(sheng_sleep_swallow(&pending, 0) == 0);   // its release
    CHECK(pending == 0);
}

static void next_press_reported(void)
{
    int pending = 1;
    (void)sheng_sleep_swallow(&pending, 1);
    (void)sheng_sleep_swallow(&pending, 0);
    CHECK(sheng_sleep_swallow(&pending, 1) == 1);
    CHECK(sheng_sleep_swallow(&pending, 0) == 0);
    CHECK(pending == 0);
}

// The press and release were both over before the thread looked: the first look ends the swallowing.
static void released_before_first_look(void)
{
    int pending = 1;
    CHECK(sheng_sleep_swallow(&pending, 0) == 0);
    CHECK(pending == 0);
    CHECK(sheng_sleep_swallow(&pending, 1) == 1);
}

static void woke_by_names(void)
{
    CHECK(strcmp(sheng_sleep_woke_by(SHENG_SLEEP_ARMCPU_TIMER, ShengWakeNone), "timer") == 0);
    CHECK(strcmp(sheng_sleep_woke_by(SHENG_SLEEP_ARMCPU_SOURCE, ShengWakeLid), "lid") == 0);
    CHECK(strcmp(sheng_sleep_woke_by(SHENG_SLEEP_ARMCPU_SOURCE, ShengWakePower), "power") == 0);
    CHECK(strcmp(sheng_sleep_woke_by(SHENG_SLEEP_ARMCPU_TIMER, ShengWakePower), "power") == 0);   // a source the board accepted wins
    CHECK(strcmp(sheng_sleep_woke_by(0, ShengWakeNone), "nothing") == 0);
    CHECK(strcmp(sheng_sleep_woke_by(3u, ShengWakeNone), "storm") == 0);   // ArmcpuWakeStorm: a line kept firing
}

// The lid pin's status is cleared before every wait, the lid open too: an edge latched while the system was awake (the lid opened or
// closed some time before; KeyboardProbe polls the pin and leaves the status) raised the summary the moment the wait began, and with
// the lid open that is a wake: the system woke 3 ms after it slept (seen on the tablet: sleeps 1, woke by lid).
static void lid_status_cleared_open_or_closed(void)
{
    CHECK(sheng_sleep_clear_lid_status(1));
    CHECK(sheng_sleep_clear_lid_status(0));
}

static void sleep_gen_and_lid_intent(void)
{
    CHECK(sheng_sleep_gen_next(0u) == 1u);
    CHECK(sheng_sleep_gen_next(1u) == 2u);
    CHECK(sheng_sleep_gen_next(0xffffffffu) == 1u);

    // Lid-open during WillSleep records pending wake intent for the active generation when WakeOnClamshell is enabled.
    CHECK(sheng_sleep_lid_intent_next(7u, 0u, 0, 1) == 7u);
    // WakeOnClamshell disabled ignores lid-open.
    CHECK(sheng_sleep_lid_intent_next(7u, 0u, 0, 0) == 0u);
    // Awake (active_sleep_gen == 0) ignores lid-open.
    CHECK(sheng_sleep_lid_intent_next(0u, 0u, 0, 1) == 0u);
    // Lid re-close clears pending intent immediately.
    CHECK(sheng_sleep_lid_intent_next(7u, 7u, 1, 1) == 0u);

    // Reconciliation matches only live generation with lid open; stale generations and closed lid are discarded.
    CHECK(sheng_sleep_reconcile_wake_intent(7u, 7u, 0) == 1);
    CHECK(sheng_sleep_reconcile_wake_intent(8u, 7u, 0) == 0);
    CHECK(sheng_sleep_reconcile_wake_intent(7u, 7u, 1) == 0);
    CHECK(sheng_sleep_reconcile_wake_intent(0u, 7u, 0) == 0);

    // M4: pending open wake bridges into prepare() when lid opened during WillSleep/quiesce.
    CHECK(sheng_sleep_pending_open_wake(7u, 7u, 0, 1) == 1);
    CHECK(sheng_sleep_pending_open_wake(7u, 7u, 1, 1) == 0);
    CHECK(sheng_sleep_pending_open_wake(7u, 7u, 0, 0) == 0);
    CHECK(sheng_sleep_pending_open_wake(8u, 7u, 0, 1) == 0);

    // M4: requestUserActive revalidates live lid state + WakeOnClamshell (lid re-close suppresses ShengWakeLid/intent).
    CHECK(sheng_sleep_should_request_user_active(ShengWakePower, 0, 1, 0) == 1);
    CHECK(sheng_sleep_should_request_user_active(ShengWakeLid, 0, 0, 1) == 1);
    CHECK(sheng_sleep_should_request_user_active(ShengWakeLid, 0, 1, 1) == 0);
    CHECK(sheng_sleep_should_request_user_active(ShengWakeLid, 0, 0, 0) == 0);
    CHECK(sheng_sleep_should_request_user_active(ShengWakeNone, 1, 0, 1) == 1);
    CHECK(sheng_sleep_should_request_user_active(ShengWakeNone, 1, 1, 1) == 0);
    CHECK(sheng_sleep_should_request_user_active(ShengWakeNone, 1, 0, 0) == 0);
    CHECK(sheng_sleep_should_request_user_active(ShengWakeNone, 0, 0, 1) == 0);

    // B1-A / B1-B / m1: lowered standby mode (disp_standby_on=0) MUST NOT mask hw_busy, mode-independent
    // disp_unsafe, active external DP DPU scanout, or generation-scoped sticky quiesce_unsafe.
    CHECK(sheng_sleep_mm_allowed(0, 1, 1, 0, 0, 0) == 0); // hw_busy vetoes
    CHECK(sheng_sleep_mm_allowed(0, 0, 0, 1, 0, 0) == 0); // disp_unsafe (e.g. clocksGatePartial, hwOpActive=0) vetoes
    CHECK(sheng_sleep_mm_allowed(0, 1, 0, 0, 1, 0) == 0); // active external DP DPU vetoes even if panel ASLEEP
    CHECK(sheng_sleep_mm_allowed(0, 1, 0, 0, 0, 1) == 0); // sticky unsafe for current sleep gen vetoes
    CHECK(sheng_sleep_mm_allowed(1, 0, 0, 0, 0, 0) == 0); // active standby !quiesced vetoes
    CHECK(sheng_sleep_mm_allowed(1, 1, 0, 0, 0, 0) == 1); // clean quiesced active standby allows drop
    CHECK(sheng_sleep_mm_allowed(0, 1, 0, 0, 0, 0) == 1); // genuinely idle AUDIT/OFF allows drop
    // R7-B1: direct prepare() before WillSleep or after runtime AUDIT -> mode 2/3 upgrade combines live
    // active_requires_quiesce with gDispStandbyActive so unquiesced mode 2/3 vetoes while idle AUDIT stays exempt.
    {
        const int gDispStandbyActive = 0; // no WillSleep snapshot or prior AUDIT snapshot
        const int liveActiveRequiresQuiesce = 1; // live runtime mode 2/3
        const int combined = gDispStandbyActive || liveActiveRequiresQuiesce;
        CHECK(sheng_sleep_mm_allowed(combined, 0, 0, 0, 0, 0) == 0);
        CHECK(sheng_sleep_mm_allowed(gDispStandbyActive || 0, 0, 0, 0, 0, 0) == 1);
    }
    // B1-B (worker teardown / WillSleep + prepare): unified lock-free DP veto including sheng_dp_hw_owned()==1
    // vetoes both WillSleep generation sticky unsafe and direct prepare() even if dpu_active==0 and sleep_quiesce_failed==0.
    {
        const int dpVeto = 0 || 0 || 1;
        const int willSleepSticky = dpVeto;
        CHECK(sheng_sleep_mm_allowed(0, 1, 0, 0, dpVeto, 0) == 0);
        CHECK(sheng_sleep_mm_allowed(1, 1, 0, 0, dpVeto, 0) == 0);
        CHECK(sheng_sleep_mm_allowed(0, 1, 0, 0, 0, willSleepSticky) == 0);
        CHECK(sheng_sleep_mm_allowed(1, 1, 0, 0, 0, willSleepSticky) == 0);
    }
    // m1: next clean sleep generation refreshes unsafe state back to 0 -> allows drop.
    {
        uint32_t unsafeGen = 7u;
        uint32_t nextGen = sheng_sleep_gen_next(unsafeGen);
        const int prevGenSticky = (nextGen != 0u && unsafeGen == nextGen) ? 1 : 0;
        CHECK(prevGenSticky == 0 && sheng_sleep_mm_allowed(1, 1, 0, 0, 0, prevGenSticky) == 1);
    }
}

int main(void)
{
    tlmm_keep_only_lid();
    tlmm_two_rounds();
    tlmm_keep_leaves_other_targets();
    reserved_pins_not_usable();
    lid_open_wakes();
    lid_closed_sleeps();
    lid_level_high_when_closed_at_sleep();
    lid_unchanged_when_open_at_sleep();
    lid_open_before_wait_wakes_at_once();
    power_pressed_wakes();
    power_latched_counts_as_pressed();
    power_idle_sleeps();
    wake_press_and_release_swallowed();
    next_press_reported();
    released_before_first_look();
    woke_by_names();
    lid_status_cleared_open_or_closed();
    sleep_gen_and_lid_intent();
    printf("%u checks\n", checks);
    return 0;
}

/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C sleep/DarkWake recovery policy for BluetoothProbe.cpp (host-tested by
 * package/tests/bluetooth_sleep_policy_host.c). Prevents bluetoothd from exiting
 * code 1 and wedging in Unknown/v0 c0 when macOS enters DarkWake without sending
 * kIOMessageSystemHasPoweredOn, and gives bluetoothd respawn a clean grace window. */
#ifndef BLUETOOTH_SLEEP_POLICY_H
#define BLUETOOTH_SLEEP_POLICY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BT_SLEEP_CLOSE_GRACE_NORMAL_MS 500u
#define BT_SLEEP_CLOSE_GRACE_WAKE_MS   2000u
#define BT_SLEEP_WAKE_GRACE_NS         UINT64_C(5000000000)
#define BT_SLEEP_QUIESCE_RETRIES       3u

enum BtSleepPmEvent {
    BtSleepPmOther = 0,
    BtSleepPmWillSleep = 1,
    BtSleepPmWillNotSleep = 2,
    BtSleepPmWillPowerOn = 3,
    BtSleepPmHasPoweredOn = 4,
};

enum BtSleepState {
    BtSleepAwake = 0,
    BtSleepQuiesced = 1,
    BtSleepDarkWakeResumed = 2,
};

static inline int sheng_bt_should_clear_sleep_on_pm(int pm_event)
{
    return pm_event == BtSleepPmWillNotSleep ||
           pm_event == BtSleepPmWillPowerOn ||
           pm_event == BtSleepPmHasPoweredOn;
}

/* Resume the worker during sleep_requested==1 when initial quiesce has completed
 * (acked_matches!=0), the SoC is NOT inside ArmCpu's pre-halt window (hw_sleeping==0),
 * and userspace actively issued a power request or queued HCI TX (DarkWake / early wake). */
static inline int sheng_bt_should_resume_for_work(
    uint32_t sleep_requested,
    int acked_matches,
    int hw_sleeping,
    uint32_t power_request,
    uint32_t tx_pending)
{
    if (!sleep_requested || !acked_matches || hw_sleeping) return 0;
    return (power_request != 0u || tx_pending != 0u) ? 1 : 0;
}

static inline uint32_t sheng_bt_close_grace_ms(int recently_woke)
{
    return recently_woke ? BT_SLEEP_CLOSE_GRACE_WAKE_MS : BT_SLEEP_CLOSE_GRACE_NORMAL_MS;
}

static inline int sheng_bt_should_cancel_close(int active, uint32_t power_request)
{
    return (active || power_request == 1u) ? 1 : 0;
}

/* Only auto-recover a failed core/GENI session when a live client or power-on request wants it,
 * and cap consecutive recoveries per failure episode so broken hardware never spin-loops. */
static inline int sheng_bt_should_recover_core(
    int core_failed,
    int geni_failed,
    int active,
    uint32_t power_request,
    uint32_t recovery_attempts)
{
    if (!core_failed && !geni_failed) return 0;
    if (!active && power_request != 1u) return 0;
    return recovery_attempts < 1u ? 1 : 0;
}

static inline int sheng_bt_sleep_quiesce_seq_reached(uint32_t acked, uint32_t seq)
{
    return (int32_t)(acked - seq) >= 0 ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif

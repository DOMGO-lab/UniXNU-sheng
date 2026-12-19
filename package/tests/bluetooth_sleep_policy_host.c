/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <stdio.h>
#include <stdlib.h>
#include "../BluetoothSleepPolicy.h"

static unsigned checks;
#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        exit(1); \
    } \
    checks++; \
} while (0)

int main(void)
{
    /* PM wake messages that must clear sleep_requested. */
    CHECK(!sheng_bt_should_clear_sleep_on_pm(BtSleepPmOther));
    CHECK(!sheng_bt_should_clear_sleep_on_pm(BtSleepPmWillSleep));
    CHECK(sheng_bt_should_clear_sleep_on_pm(BtSleepPmWillNotSleep));
    CHECK(sheng_bt_should_clear_sleep_on_pm(BtSleepPmWillPowerOn));
    CHECK(sheng_bt_should_clear_sleep_on_pm(BtSleepPmHasPoweredOn));

    /* DarkWake work-triggered resume policy. */
    CHECK(!sheng_bt_should_resume_for_work(0u, 1, 0, 1u, 10u));
    CHECK(!sheng_bt_should_resume_for_work(1u, 0, 0, 1u, 10u));
    CHECK(!sheng_bt_should_resume_for_work(1u, 1, 1, 1u, 10u));
    CHECK(!sheng_bt_should_resume_for_work(1u, 1, 0, 0u, 0u));
    CHECK(sheng_bt_should_resume_for_work(1u, 1, 0, 1u, 0u));
    CHECK(sheng_bt_should_resume_for_work(1u, 1, 0, 2u, 0u));
    CHECK(sheng_bt_should_resume_for_work(1u, 1, 0, 0u, 4u));

    /* Respawn closeAt grace window and cancellation. */
    CHECK(sheng_bt_close_grace_ms(0) == 500u);
    CHECK(sheng_bt_close_grace_ms(1) == 2000u);
    CHECK(!sheng_bt_should_cancel_close(0, 0u));
    CHECK(!sheng_bt_should_cancel_close(0, 2u));
    CHECK(sheng_bt_should_cancel_close(1, 0u));
    CHECK(sheng_bt_should_cancel_close(0, 1u));

    /* Bounded core/GENI recovery on active client or power-on. */
    CHECK(!sheng_bt_should_recover_core(0, 0, 1, 1u, 0u));
    CHECK(!sheng_bt_should_recover_core(1, 0, 0, 0u, 0u));
    CHECK(!sheng_bt_should_recover_core(0, 1, 0, 2u, 0u));
    CHECK(sheng_bt_should_recover_core(1, 0, 1, 0u, 0u));
    CHECK(sheng_bt_should_recover_core(0, 1, 0, 1u, 0u));
    CHECK(!sheng_bt_should_recover_core(1, 1, 1, 1u, 1u));

    /* Wrap-safe sequence comparison for idempotent double quiesce. */
    CHECK(sheng_bt_sleep_quiesce_seq_reached(5u, 5u));
    CHECK(sheng_bt_sleep_quiesce_seq_reached(6u, 5u));
    CHECK(!sheng_bt_sleep_quiesce_seq_reached(4u, 5u));
    CHECK(sheng_bt_sleep_quiesce_seq_reached(0u, 0xffffffffu));
    CHECK(!sheng_bt_sleep_quiesce_seq_reached(0xfffffffeu, 0u));

    printf("bluetooth sleep policy host: %u checks PASS\n", checks);
    return 0;
}

/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Sleep/wake charge-thermal release state machine for ShengBattery.
 *
 * Cross-thread contract:
 *   - PM thread (sleepWake() and sheng_battery_sleep_quiesce()) touches ONLY pm_desired
 *     (atomic CAS/load) and pm_status (atomic load).
 *   - Battery workloop owns all other fields in ShengBatterySleepState, ShengBattmgr,
 *     ShengChargeThermal, and channel state. After updating workloop-exclusive state,
 *     the workloop publishes a single atomic pm_status word (generation + outcome code).
 *
 * Pure freestanding C11/C++17 header: zero heap allocations, host-testable under ASan/UBSan. */
#ifndef SHENG_BATTERY_SLEEP_H
#define SHENG_BATTERY_SLEEP_H

#include <stdint.h>
#include "ShengBattmgr.h"
#include "ShengChargeThermal.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    SHENG_BAT_SLEEP_IDLE         = 0u,
    SHENG_BAT_SLEEP_PENDING      = 1u,
    SHENG_BAT_SLEEP_ACKED        = 2u,
    SHENG_BAT_SLEEP_FAILED       = 3u,
    SHENG_BAT_SLEEP_TIMED_OUT    = 4u,
    SHENG_BAT_SLEEP_CHANNEL_DOWN = 5u,
    SHENG_BAT_SLEEP_CANCELLED    = 6u
};

enum {
    SHENG_BAT_SLEEP_ACT_NONE          = 0u,
    SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP = 1u << 0,
    SHENG_BAT_SLEEP_ACT_WOKE          = 1u << 1,
    SHENG_BAT_SLEEP_ACT_PUMP          = 1u << 2
};

enum {
    SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS = 350u,
    SHENG_BAT_SLEEP_REQ_TIMEOUT_MS      = 100u,
    SHENG_BAT_SLEEP_SEND_BACKOFF_MS     = 20u
};

typedef struct {
    /* Cross-thread atomic handoff words:
     *   pm_desired: ((uint64_t)gen << 1) | (want_sleep ? 1u : 0u)
     *   pm_status:  ((uint64_t)gen << 8) | (uint64_t)(status & 0xffu) */
    uint64_t pm_desired;
    uint64_t pm_status;

    /* Workloop-exclusive state (never accessed from PM thread). */
    uint32_t applied_gen;
    uint8_t  sleeping;
    uint8_t  release_needed;
    uint8_t  release_submitted;
    uint8_t  wake_reapply_needed;
    uint8_t  channel_up;
    uint8_t  charge_thermal_enabled;
    uint8_t  last_outcome;
    uint64_t release_deadline_ms;

    /* Diagnostics counters (workloop-exclusive). */
    uint32_t release_acks;
    uint32_t release_failures;
    uint32_t release_timeouts;
    uint32_t release_channel_downs;
    uint32_t release_cancels;
} ShengBatterySleepState;

static inline void sheng_bat_sleep_init(ShengBatterySleepState *s, uint8_t charge_thermal_enabled)
{
    if (!s) return;
    for (unsigned i = 0; i < sizeof *s; ++i) ((uint8_t *)s)[i] = 0;
    s->charge_thermal_enabled = charge_thermal_enabled ? 1u : 0u;
}

static inline const char *sheng_bat_sleep_status_name(uint32_t status)
{
    switch (status) {
    case SHENG_BAT_SLEEP_IDLE:         return "idle";
    case SHENG_BAT_SLEEP_PENDING:      return "pending";
    case SHENG_BAT_SLEEP_ACKED:        return "acked";
    case SHENG_BAT_SLEEP_FAILED:       return "failed";
    case SHENG_BAT_SLEEP_TIMED_OUT:    return "timed-out";
    case SHENG_BAT_SLEEP_CHANNEL_DOWN: return "channel-down";
    case SHENG_BAT_SLEEP_CANCELLED:    return "cancelled";
    default:                           return "unknown";
    }
}

static inline int sheng_bat_sleep_is_terminal(uint32_t status)
{
    return status != SHENG_BAT_SLEEP_PENDING;
}

/* PM-thread: unconditionally advance generation and request sleep (WillSleep). */
static inline uint32_t sheng_bat_sleep_request_sleep(ShengBatterySleepState *s)
{
    if (!s) return 0u;
    uint64_t cur = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint32_t next_gen = (uint32_t)(cur >> 1) + 1u;
        const uint64_t next = ((uint64_t)next_gen << 1) | 1u;
        if (__atomic_compare_exchange_n(&s->pm_desired, &cur, next, 1,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return next_gen;
    }
}

/* PM-thread (quiesce): if sleep is already requested, return its generation without
 * restarting an in-progress/completed release; otherwise establish a new sleep generation. */
static inline uint32_t sheng_bat_sleep_ensure_sleep(ShengBatterySleepState *s)
{
    if (!s) return 0u;
    uint64_t cur = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    for (;;) {
        if ((cur & 1u) != 0u) return (uint32_t)(cur >> 1);
        const uint32_t next_gen = (uint32_t)(cur >> 1) + 1u;
        const uint64_t next = ((uint64_t)next_gen << 1) | 1u;
        if (__atomic_compare_exchange_n(&s->pm_desired, &cur, next, 1,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return next_gen;
    }
}

/* PM-thread: unconditionally advance generation and request wake/cancel (WillNotSleep / HasPoweredOn). */
static inline uint32_t sheng_bat_sleep_request_wake(ShengBatterySleepState *s)
{
    if (!s) return 0u;
    uint64_t cur = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint32_t next_gen = (uint32_t)(cur >> 1) + 1u;
        const uint64_t next = ((uint64_t)next_gen << 1);
        if (__atomic_compare_exchange_n(&s->pm_desired, &cur, next, 1,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return next_gen;
    }
}

/* PM-thread: poll quiesce status for a specific sleep generation using only atomic words. */
static inline uint32_t sheng_bat_sleep_quiesce_poll(const ShengBatterySleepState *s, uint32_t sleep_gen)
{
    if (!s || sleep_gen == 0u) return SHENG_BAT_SLEEP_IDLE;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    const uint32_t desired_gen = (uint32_t)(desired >> 1);
    const uint32_t desired_sleep = (uint32_t)(desired & 1u);
    if (desired_gen > sleep_gen && !desired_sleep) return SHENG_BAT_SLEEP_CANCELLED;

    const uint64_t st = __atomic_load_n(&s->pm_status, __ATOMIC_ACQUIRE);
    const uint32_t st_gen = (uint32_t)(st >> 8);
    const uint32_t st_code = (uint32_t)(st & 0xffu);
    if (st_gen < sleep_gen) return SHENG_BAT_SLEEP_PENDING;
    return st_code;
}

/* Workloop-only helper: publish generation + status atomically to PM thread. */
static inline void sheng_bat_sleep_publish(ShengBatterySleepState *s, uint32_t gen, uint32_t code)
{
    s->last_outcome = (uint8_t)code;
    __atomic_store_n(&s->pm_status, ((uint64_t)gen << 8) | (uint64_t)(code & 0xffu), __ATOMIC_RELEASE);
}

/* Workloop-only: returns 1 only when neither currently sleeping nor facing a newly posted WillSleep. */
static inline int sheng_bat_sleep_allows_normal_thermal(const ShengBatterySleepState *s)
{
    if (!s) return 1;
    if (s->sleeping) return 0;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    return (desired & 1u) == 0u;
}

/* Workloop-only: request timeout to arm on the request timer (shorter during active sleep release). */
static inline uint32_t sheng_bat_sleep_request_timeout_ms(const ShengBatterySleepState *s, uint32_t normal_ms)
{
    if (s && s->sleeping && s->release_needed && s->release_submitted)
        return SHENG_BAT_SLEEP_REQ_TIMEOUT_MS;
    return normal_ms;
}

/* Workloop-only: consume latest PM target state and transition sleep/wake atomically by generation. */
static inline uint32_t sheng_bat_sleep_sync_pm(ShengBatterySleepState *s,
                                               ShengBattmgr *bm,
                                               ShengChargeThermal *ct,
                                               uint64_t now_ms,
                                               int bypass_clear_pending)
{
    if (!s || !bm || !ct) return SHENG_BAT_SLEEP_ACT_NONE;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    const uint32_t gen = (uint32_t)(desired >> 1);
    const uint32_t want_sleep = (uint32_t)(desired & 1u);
    if (gen == s->applied_gen) return SHENG_BAT_SLEEP_ACT_NONE;

    s->applied_gen = gen;
    if (want_sleep) {
        s->sleeping = 1u;
        s->wake_reapply_needed = 0u;
        sheng_ct_prepare_sleep(ct);
        if (!s->charge_thermal_enabled) {
            s->release_needed = 0u;
            s->release_submitted = 0u;
            sheng_bat_sleep_publish(s, gen,
                                    bypass_clear_pending ? SHENG_BAT_SLEEP_PENDING : SHENG_BAT_SLEEP_ACKED);
        } else if (!s->channel_up) {
            s->release_needed = 1u;
            s->release_submitted = 0u;
            s->release_channel_downs++;
            sheng_bat_sleep_publish(s, gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
        } else {
            s->release_needed = 1u;
            s->release_submitted = 1u;
            s->release_deadline_ms = now_ms + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS;
            sheng_battmgr_force_thermal_release(bm);
            sheng_bat_sleep_publish(s, gen, SHENG_BAT_SLEEP_PENDING);
        }
        return SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP | SHENG_BAT_SLEEP_ACT_PUMP;
    }

    const int was_pending = (s->sleeping && s->release_needed);
    s->sleeping = 0u;
    s->release_needed = 0u;
    s->release_submitted = 0u;
    s->wake_reapply_needed = 1u;
    sheng_battmgr_cancel_thermal_writes(bm);
    if (was_pending) s->release_cancels++;
    sheng_bat_sleep_publish(s, gen, was_pending ? SHENG_BAT_SLEEP_CANCELLED : SHENG_BAT_SLEEP_IDLE);
    return SHENG_BAT_SLEEP_ACT_WOKE | SHENG_BAT_SLEEP_ACT_PUMP;
}

/* Workloop-only: GLINK channel dropped. Keep sleep release intent for reconnect if sleeping. */
static inline void sheng_bat_sleep_on_channel_down(ShengBatterySleepState *s)
{
    if (!s) return;
    s->channel_up = 0u;
    s->release_submitted = 0u;
    if (s->sleeping && s->release_needed) {
        s->release_channel_downs++;
        sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
    }
}

/* Workloop-only: GLINK channel came up. Replay sleep release immediately if still in same sleep cycle. */
static inline int sheng_bat_sleep_on_channel_up(ShengBatterySleepState *s,
                                                ShengBattmgr *bm,
                                                uint64_t now_ms)
{
    if (!s || !bm) return 0;
    s->channel_up = 1u;
    if (s->sleeping && s->release_needed && s->charge_thermal_enabled) {
        s->release_submitted = 1u;
        s->release_deadline_ms = now_ms + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS;
        sheng_battmgr_force_thermal_release(bm);
        sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_PENDING);
        return 1;
    }
    return 0;
}

/* Workloop-only: evaluate completion/failure/timeout of active sleep release and publish outcome. */
static inline uint32_t sheng_bat_sleep_evaluate(ShengBatterySleepState *s,
                                                ShengBattmgr *bm,
                                                uint64_t now_ms,
                                                int bypass_clear_pending)
{
    if (!s || !bm) return SHENG_BAT_SLEEP_IDLE;
    if (!s->sleeping) return s->last_outcome;

    if (!s->charge_thermal_enabled) {
        if (!bypass_clear_pending && s->last_outcome == SHENG_BAT_SLEEP_PENDING)
            sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_ACKED);
        return s->last_outcome;
    }

    if (!s->channel_up) {
        if (s->release_needed && s->last_outcome != SHENG_BAT_SLEEP_CHANNEL_DOWN) {
            s->release_channel_downs++;
            sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
        }
        return s->last_outcome;
    }

    if (s->release_needed && s->release_submitted) {
        if (sheng_battmgr_thermal_release_acked(bm)) {
            s->release_needed = 0u;
            s->release_acks++;
            if (!bypass_clear_pending)
                sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_ACKED);
            return s->last_outcome;
        }
        if (sheng_battmgr_thermal_release_failed(bm)) {
            s->release_needed = 0u;
            s->release_failures++;
            sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_FAILED);
            return s->last_outcome;
        }
        if (now_ms >= s->release_deadline_ms) {
            s->release_needed = 0u;
            sheng_battmgr_cancel_thermal_writes(bm);
            s->release_timeouts++;
            sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_TIMED_OUT);
            return s->last_outcome;
        }
        return s->last_outcome;
    }

    if (!s->release_needed && s->last_outcome == SHENG_BAT_SLEEP_PENDING && !bypass_clear_pending)
        sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_ACKED);
    return s->last_outcome;
}

#ifdef __cplusplus
}
#endif
#endif

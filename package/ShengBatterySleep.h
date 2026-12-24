/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Sleep/wake charge-thermal release state machine for ShengBattery.
 *
 * Cross-thread contract:
 *   - PM thread (sleepWake(), sheng_battery_sleep_quiesce(), sheng_battery_sleep_wake())
 *     touches ONLY pm_desired, pm_deadline_ms, pm_expired_gen, and pm_status via atomics.
 *   - Battery workloop owns all other fields in ShengBatterySleepState, ShengBattmgr,
 *     ShengChargeThermal, and channel state. After updating workloop-exclusive state,
 *     the workloop publishes a single atomic pm_status word (56-bit generation + outcome).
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

#define SHENG_BAT_SLEEP_GEN_MASK ((UINT64_C(1) << 56) - 1u)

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
    SHENG_BAT_BYPASS_NONE    = 0u,
    SHENG_BAT_BYPASS_PENDING = 1u,
    SHENG_BAT_BYPASS_FAILED  = 2u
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
     *   pm_desired:     ((gen & GEN_MASK) << 1) | (want_sleep ? 1u : 0u)
     *   pm_status:      ((gen & GEN_MASK) << 8) | (status & 0xffu)
     *   pm_deadline_ms: shared monotonic deadline (ms) for active sleep generation
     *   pm_expired_gen: set by PM quiesce when shared deadline expires for a generation */
    uint64_t pm_desired;
    uint64_t pm_status;
    uint64_t pm_deadline_ms;
    uint64_t pm_expired_gen;

    /* Workloop-exclusive state (never accessed from PM thread). */
    uint64_t applied_gen;
    uint64_t release_deadline_ms;
    uint64_t retry_not_before_ms;
    uint8_t  sleeping;
    uint8_t  release_needed;
    uint8_t  release_submitted;
    uint8_t  bypass_needed;
    uint8_t  wake_reapply_needed;
    uint8_t  wake_fresh_temp_needed;
    uint8_t  channel_up;
    uint8_t  charge_thermal_enabled;
    uint8_t  last_outcome;

    /* Diagnostics counters (workloop-exclusive). */
    uint32_t release_acks;
    uint32_t release_failures;
    uint32_t release_timeouts;
    uint32_t release_channel_downs;
    uint32_t release_cancels;
} ShengBatterySleepState;

static inline uint64_t sheng_bat_sleep_next_gen(uint64_t cur_gen)
{
    uint64_t next = (cur_gen + 1u) & SHENG_BAT_SLEEP_GEN_MASK;
    return next == 0u ? 1u : next;
}

/* Modular 56-bit wrap-safe strict ordering: returns 1 if a precedes b. */
static inline int sheng_bat_sleep_gen_lt(uint64_t a, uint64_t b)
{
    if (a == b) return 0;
    if (a == 0u) return 1;
    if (b == 0u) return 0;
    const uint64_t diff = (b - a) & SHENG_BAT_SLEEP_GEN_MASK;
    return diff != 0u && diff < (UINT64_C(1) << 55);
}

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

/* PM-thread: idempotently ensure sleep is requested and establish the single shared 350 ms deadline.
 * Both sleepWake(WillSleep) and sheng_battery_sleep_quiesce() call this so notification order
 * never creates duplicate sleep generations. */
static inline uint64_t sheng_bat_sleep_request_sleep(ShengBatterySleepState *s, uint64_t now_ms)
{
    if (!s) return 0u;
    uint64_t cur = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    for (;;) {
        if ((cur & 1u) != 0u) return (cur >> 1) & SHENG_BAT_SLEEP_GEN_MASK;
        const uint64_t next_gen = sheng_bat_sleep_next_gen((cur >> 1) & SHENG_BAT_SLEEP_GEN_MASK);
        const uint64_t next = (next_gen << 1) | 1u;
        __atomic_store_n(&s->pm_deadline_ms, now_ms + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS, __ATOMIC_RELEASE);
        if (__atomic_compare_exchange_n(&s->pm_desired, &cur, next, 1,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return next_gen;
    }
}

/* PM-thread: idempotently request wake/cancel (WillNotSleep / HasPoweredOn / sheng_battery_sleep_wake). */
static inline uint64_t sheng_bat_sleep_request_wake(ShengBatterySleepState *s)
{
    if (!s) return 0u;
    uint64_t cur = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    for (;;) {
        if ((cur & 1u) == 0u) return (cur >> 1) & SHENG_BAT_SLEEP_GEN_MASK;
        const uint64_t next_gen = sheng_bat_sleep_next_gen((cur >> 1) & SHENG_BAT_SLEEP_GEN_MASK);
        const uint64_t next = (next_gen << 1);
        if (__atomic_compare_exchange_n(&s->pm_desired, &cur, next, 1,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return next_gen;
    }
}

/* PM-thread: read the shared monotonic deadline for the active sleep generation. */
static inline uint64_t sheng_bat_sleep_deadline_ms(const ShengBatterySleepState *s)
{
    if (!s) return 0u;
    return __atomic_load_n(&s->pm_deadline_ms, __ATOMIC_ACQUIRE);
}

/* PM-thread: mark a sleep generation expired when quiesce hits the shared deadline. */
static inline void sheng_bat_sleep_mark_expired(ShengBatterySleepState *s, uint64_t sleep_gen)
{
    if (!s || sleep_gen == 0u) return;
    __atomic_store_n(&s->pm_expired_gen, sleep_gen & SHENG_BAT_SLEEP_GEN_MASK, __ATOMIC_RELEASE);
}

/* PM-thread: poll quiesce status for a specific sleep generation using only atomic words. */
static inline uint32_t sheng_bat_sleep_quiesce_poll(const ShengBatterySleepState *s, uint64_t sleep_gen)
{
    if (!s || sleep_gen == 0u) return SHENG_BAT_SLEEP_IDLE;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    const uint64_t desired_gen = (desired >> 1) & SHENG_BAT_SLEEP_GEN_MASK;
    const uint32_t desired_sleep = (uint32_t)(desired & 1u);
    if (sheng_bat_sleep_gen_lt(sleep_gen, desired_gen) && !desired_sleep)
        return SHENG_BAT_SLEEP_CANCELLED;

    const uint64_t st = __atomic_load_n(&s->pm_status, __ATOMIC_ACQUIRE);
    const uint64_t st_gen = (st >> 8) & SHENG_BAT_SLEEP_GEN_MASK;
    const uint32_t st_code = (uint32_t)(st & 0xffu);
    if (sheng_bat_sleep_gen_lt(st_gen, sleep_gen)) return SHENG_BAT_SLEEP_PENDING;
    return st_code;
}

/* Workloop-only helper: publish generation + status atomically to PM thread. */
static inline void sheng_bat_sleep_publish(ShengBatterySleepState *s, uint64_t gen, uint32_t code)
{
    s->last_outcome = (uint8_t)code;
    __atomic_store_n(&s->pm_status,
                     ((gen & SHENG_BAT_SLEEP_GEN_MASK) << 8) | (uint64_t)(code & 0xffu),
                     __ATOMIC_RELEASE);
}

/* Workloop-only: returns 1 only when neither currently sleeping nor facing a newly posted WillSleep. */
static inline int sheng_bat_sleep_allows_normal_thermal(const ShengBatterySleepState *s)
{
    if (!s) return 1;
    if (s->sleeping) return 0;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    return (desired & 1u) == 0u;
}

/* Workloop-only: returns 1 while send backoff gate blocks pumping a new request. */
static inline int sheng_bat_sleep_backoff_active(ShengBatterySleepState *s, uint64_t now_ms)
{
    if (!s || s->retry_not_before_ms == 0u) return 0;
    if (now_ms < s->retry_not_before_ms) return 1;
    s->retry_not_before_ms = 0u;
    return 0;
}

/* Workloop-only: arm send backoff gate after synchronous transport send failure. */
static inline uint32_t sheng_bat_sleep_arm_backoff(ShengBatterySleepState *s, uint64_t now_ms,
                                                   uint32_t normal_backoff_ms)
{
    if (!s) return normal_backoff_ms;
    const int urgent = s->sleeping && (s->release_needed || s->bypass_needed);
    uint32_t delay = urgent ? SHENG_BAT_SLEEP_SEND_BACKOFF_MS : normal_backoff_ms;
    if (urgent && s->release_deadline_ms > now_ms) {
        const uint64_t rem = s->release_deadline_ms - now_ms;
        if (rem < delay) delay = (uint32_t)rem;
    }
    if (delay == 0u) delay = 1u;
    s->retry_not_before_ms = now_ms + delay;
    return delay;
}

/* Workloop-only: request timeout clamped to shared sleep deadline whenever release or bypass clear is active. */
static inline uint32_t sheng_bat_sleep_request_timeout_ms(const ShengBatterySleepState *s,
                                                          uint64_t now_ms,
                                                          uint32_t normal_ms)
{
    if (!s || !s->sleeping || (!s->release_needed && !s->bypass_needed)) return normal_ms;
    uint32_t limit = SHENG_BAT_SLEEP_REQ_TIMEOUT_MS;
    if (s->release_deadline_ms > now_ms) {
        const uint64_t rem = s->release_deadline_ms - now_ms;
        if (rem < limit) limit = (uint32_t)rem;
    } else {
        limit = 1u;
    }
    return limit == 0u ? 1u : limit;
}

/* Workloop-only: consume latest PM target state and transition sleep/wake atomically by generation. */
static inline uint32_t sheng_bat_sleep_sync_pm(ShengBatterySleepState *s,
                                               ShengBattmgr *bm,
                                               ShengChargeThermal *ct,
                                               uint64_t now_ms,
                                               uint32_t bypass_state,
                                               uint64_t *cancelled_gen_out)
{
    if (cancelled_gen_out) *cancelled_gen_out = 0u;
    if (!s || !bm || !ct) return SHENG_BAT_SLEEP_ACT_NONE;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    const uint64_t gen = (desired >> 1) & SHENG_BAT_SLEEP_GEN_MASK;
    const uint32_t want_sleep = (uint32_t)(desired & 1u);
    if (gen == s->applied_gen) return SHENG_BAT_SLEEP_ACT_NONE;

    const uint64_t prev_gen = s->applied_gen;
    s->applied_gen = gen;
    s->retry_not_before_ms = 0u;

    if (want_sleep) {
        s->sleeping = 1u;
        s->wake_reapply_needed = 0u;
        s->wake_fresh_temp_needed = 0u;
        s->bypass_needed = (bypass_state == SHENG_BAT_BYPASS_PENDING) ? 1u : 0u;
        s->release_deadline_ms = __atomic_load_n(&s->pm_deadline_ms, __ATOMIC_ACQUIRE);
        if (s->release_deadline_ms == 0u)
            s->release_deadline_ms = now_ms + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS;
        sheng_ct_prepare_sleep(ct);

        const uint64_t expired = __atomic_load_n(&s->pm_expired_gen, __ATOMIC_ACQUIRE);
        if (expired == gen || now_ms >= s->release_deadline_ms) {
            s->release_needed = 0u;
            s->release_submitted = 0u;
            s->bypass_needed = 0u;
            s->release_timeouts++;
            sheng_bat_sleep_publish(s, gen, SHENG_BAT_SLEEP_TIMED_OUT);
            return SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP;
        }
        if (bypass_state == SHENG_BAT_BYPASS_FAILED) {
            s->release_needed = 0u;
            s->release_submitted = 0u;
            s->bypass_needed = 0u;
            s->release_failures++;
            sheng_bat_sleep_publish(s, gen, SHENG_BAT_SLEEP_FAILED);
            return SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP;
        }
        if (!s->charge_thermal_enabled) {
            s->release_needed = 0u;
            s->release_submitted = 0u;
            if (s->bypass_needed && !s->channel_up) {
                s->release_channel_downs++;
                sheng_bat_sleep_publish(s, gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
            } else {
                sheng_bat_sleep_publish(s, gen,
                                        s->bypass_needed ? SHENG_BAT_SLEEP_PENDING : SHENG_BAT_SLEEP_ACKED);
            }
        } else if (!s->channel_up) {
            s->release_needed = 1u;
            s->release_submitted = 0u;
            s->release_channel_downs++;
            sheng_bat_sleep_publish(s, gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
        } else {
            s->release_needed = 1u;
            s->release_submitted = 1u;
            sheng_battmgr_force_thermal_release(bm);
            sheng_bat_sleep_publish(s, gen, SHENG_BAT_SLEEP_PENDING);
        }
        return SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP | SHENG_BAT_SLEEP_ACT_PUMP;
    }

    const int was_pending = (s->sleeping && (s->release_needed || s->bypass_needed));
    if (cancelled_gen_out && s->sleeping) *cancelled_gen_out = prev_gen;
    s->sleeping = 0u;
    s->release_needed = 0u;
    s->release_submitted = 0u;
    s->bypass_needed = 0u;
    s->wake_reapply_needed = 1u;
    s->wake_fresh_temp_needed = 1u;
    sheng_battmgr_cancel_thermal_writes(bm);
    if (was_pending) s->release_cancels++;
    sheng_bat_sleep_publish(s, gen, was_pending ? SHENG_BAT_SLEEP_CANCELLED : SHENG_BAT_SLEEP_IDLE);
    return SHENG_BAT_SLEEP_ACT_WOKE | SHENG_BAT_SLEEP_ACT_PUMP;
}

/* Workloop-only: GLINK channel dropped. Preserve sleep release and bypass intent for reconnect. */
static inline void sheng_bat_sleep_on_channel_down(ShengBatterySleepState *s)
{
    if (!s) return;
    s->channel_up = 0u;
    s->release_submitted = 0u;
    s->retry_not_before_ms = 0u;
    if (s->sleeping && (s->release_needed || s->bypass_needed)) {
        s->release_channel_downs++;
        sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
    }
}

/* Workloop-only: GLINK channel came up. Must be called AFTER sheng_bat_sleep_sync_pm()!
 * Replays sleep release ONLY if still sleeping on an unexpired generation without extending deadline. */
static inline int sheng_bat_sleep_on_channel_up(ShengBatterySleepState *s,
                                                ShengBattmgr *bm,
                                                uint64_t now_ms)
{
    if (!s || !bm) return 0;
    s->channel_up = 1u;
    if (!s->sleeping) return 0;

    /* Guard against a concurrently posted wake/cancel not yet synced. */
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    if ((desired & 1u) == 0u) return 0;

    const uint64_t expired = __atomic_load_n(&s->pm_expired_gen, __ATOMIC_ACQUIRE);
    if ((s->release_needed || s->bypass_needed) &&
        (expired == s->applied_gen || now_ms >= s->release_deadline_ms)) {
        s->release_needed = 0u;
        s->release_submitted = 0u;
        s->bypass_needed = 0u;
        s->release_timeouts++;
        sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_TIMED_OUT);
        return 0;
    }

    if (s->release_needed && s->charge_thermal_enabled) {
        s->release_submitted = 1u;
        sheng_battmgr_force_thermal_release(bm);
        sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_PENDING);
        return 1;
    }
    if (s->bypass_needed) {
        sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_PENDING);
        return 1;
    }
    return 0;
}

/* Workloop-only: evaluate completion/failure/timeout of active sleep release & bypass clear. */
static inline uint32_t sheng_bat_sleep_evaluate(ShengBatterySleepState *s,
                                                ShengBattmgr *bm,
                                                uint64_t now_ms,
                                                uint32_t bypass_state)
{
    if (!s || !bm) return SHENG_BAT_SLEEP_IDLE;
    if (!s->sleeping) return s->last_outcome;

    if (bypass_state == SHENG_BAT_BYPASS_FAILED) {
        s->release_needed = 0u;
        s->release_submitted = 0u;
        s->bypass_needed = 0u;
        sheng_battmgr_cancel_thermal_writes(bm);
        if (s->last_outcome != SHENG_BAT_SLEEP_FAILED) {
            s->release_failures++;
            sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_FAILED);
        }
        return s->last_outcome;
    }

    if (bypass_state == SHENG_BAT_BYPASS_PENDING) {
        s->bypass_needed = 1u;
    } else if (s->channel_up) {
        s->bypass_needed = 0u;
    }

    const uint64_t expired = __atomic_load_n(&s->pm_expired_gen, __ATOMIC_ACQUIRE);
    if ((s->release_needed || s->bypass_needed) &&
        (expired == s->applied_gen || now_ms >= s->release_deadline_ms)) {
        s->release_needed = 0u;
        s->release_submitted = 0u;
        s->bypass_needed = 0u;
        sheng_battmgr_cancel_thermal_writes(bm);
        if (s->last_outcome != SHENG_BAT_SLEEP_TIMED_OUT) {
            s->release_timeouts++;
            sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_TIMED_OUT);
        }
        return s->last_outcome;
    }

    if (!s->channel_up) {
        if ((s->release_needed || s->bypass_needed) && s->last_outcome != SHENG_BAT_SLEEP_CHANNEL_DOWN) {
            s->release_channel_downs++;
            sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
        }
        return s->last_outcome;
    }

    if (s->charge_thermal_enabled && s->release_needed && s->release_submitted) {
        if (sheng_battmgr_thermal_release_acked(bm)) {
            s->release_needed = 0u;
            s->release_submitted = 0u;
            bm->thermal_release_active = 0u;
            s->release_acks++;
            if (!s->bypass_needed)
                sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_ACKED);
            return s->last_outcome;
        }
        if (sheng_battmgr_thermal_release_failed(bm)) {
            s->release_needed = 0u;
            s->release_submitted = 0u;
            s->bypass_needed = 0u;
            sheng_battmgr_cancel_thermal_writes(bm);
            s->release_failures++;
            sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_FAILED);
            return s->last_outcome;
        }
        return s->last_outcome;
    }

    if (!s->release_needed && !s->bypass_needed && s->last_outcome == SHENG_BAT_SLEEP_PENDING)
        sheng_bat_sleep_publish(s, s->applied_gen, SHENG_BAT_SLEEP_ACKED);
    return s->last_outcome;
}

#ifdef __cplusplus
}
#endif
#endif

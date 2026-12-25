/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Sleep/wake charge-thermal release state machine for ShengBattery.
 *
 * Cross-thread contract:
 *   - PM thread (sleepWake(), sheng_battery_sleep_quiesce(), sheng_battery_sleep_wake())
 *     touches ONLY pm_desired, pm_deadline_ms, pm_deadline_gen, pm_expired_gen, and pm_status via atomics.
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
    SHENG_BAT_BYPASS_CTX_NEVER       = 0u,
    SHENG_BAT_BYPASS_CTX_NEED_CLEAR  = 1u,
    SHENG_BAT_BYPASS_CTX_VERIFIED    = 2u,
    SHENG_BAT_BYPASS_CTX_FAILED      = 3u
};

enum {
    SHENG_BAT_SLEEP_ACT_NONE          = 0u,
    SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP = 1u << 0,
    SHENG_BAT_SLEEP_ACT_WOKE          = 1u << 1,
    SHENG_BAT_SLEEP_ACT_PUMP          = 1u << 2,
    SHENG_BAT_SLEEP_ACT_DEFER         = 1u << 3
};

enum {
    SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS = 700u,
    SHENG_BAT_SLEEP_REQ_TIMEOUT_MS      = 150u,
    SHENG_BAT_SLEEP_SEND_BACKOFF_MS     = 20u
};

/* M3: diagnostic snapshot captured BEFORE cancel_thermal_writes() zeroes wanted/tries. */
typedef struct {
    uint64_t gen;
    uint32_t outcome;
    int8_t   thermal_wanted;
    int8_t   thermal_acked;
    uint8_t  thermal_tries;
    uint8_t  fcc_tries;
    uint8_t  thermal_ambig;
    uint8_t  fcc_ambig;
    uint32_t fcc_wanted;
    uint32_t fcc_acked;
    int32_t  thermal_result;
    int32_t  fcc_result;
    int32_t  thermal_rb;
    int32_t  fcc_rb;
    uint8_t  valid;
} ShengBatSleepDiag;

typedef struct {
    /* Cross-thread atomic handoff words:
     *   pm_desired:      ((gen & GEN_MASK) << 1) | (want_sleep ? 1u : 0u)
     *   pm_status:       ((gen & GEN_MASK) << 8) | (status & 0xffu)
     *   pm_deadline_ms:  shared monotonic deadline (ms) for active sleep generation
     *   pm_deadline_gen: generation matching pm_deadline_ms
     *   pm_expired_gen:  set by PM quiesce when shared deadline expires for a generation */
    void (*policy_lock)(void);
    void (*policy_unlock)(void);
    const volatile uint64_t *limit_version;
    uint64_t sampled_version;
    uint64_t pm_desired;
    uint64_t pm_status;
    uint64_t pm_deadline_ms;
    uint64_t pm_deadline_gen;
    uint64_t pm_expired_gen;

    /* Workloop-exclusive state (never accessed from PM thread). */
    uint64_t applied_gen;
    uint64_t release_deadline_ms;
    uint64_t retry_not_before_ms;
    uint64_t wake_temp_req_gen;       /* I9: bumped on wake; only post-wake BmTemperature GET clears wake_fresh_temp_needed */
    uint8_t  sleeping;
    uint8_t  release_needed;
    uint8_t  release_submitted;
    uint8_t  bypass_needed;
    uint8_t  bypass_reconnected;      /* I8-A: set when GLINK drops with bypass_needed; requires BmSmartChg==0 readback */
    uint8_t  sleep_thermal_tries;     /* I7: cross-reconnect retry budget for current sleep generation */
    uint8_t  sleep_bypass_tries;      /* M8-1: cross-reconnect bypass retry budget for current sleep gen */
    uint8_t  sleep_bypass_clear_stage;/* M8-1: cross-reconnect bypass clear stage */
    uint8_t  saved_verify, saved_thermal_verify, saved_fcc_verify;
    uint64_t finalized_gen;
    uint8_t  ack_counted;             /* I8-7C: counts whole-gen ACK strictly once */
    uint8_t  sleep_fcc_tries;         /* I7: cross-reconnect retry budget for current sleep generation */
    uint8_t  wake_reapply_needed;
    uint8_t  wake_fresh_temp_needed;
    uint8_t  channel_up;
    uint8_t  charge_thermal_enabled;
    uint8_t  last_outcome;
    ShengBatSleepDiag last_term_diag; /* M3: pre-cancel snapshot of last terminal sleep outcome */
    uint64_t terminal_gen;            /* B4-2: gen that reached FAILED/TIMED_OUT (sticky) */
    uint8_t  terminal_outcome;        /* B4-2: FAILED or TIMED_OUT for terminal_gen */
    uint8_t  thermal_done;            /* B4-2: thermal/FCC release succeeded this gen */
    uint8_t  bypass_ctx;              /* I4-8/I5-6: never / need clear / verified / failed */
    uint8_t  bypass_saved_mode;       /* I5-6D/I7-3: preserved smart_chg_mode (1=NAV, 2=GLOBAL) across reconnect/fault */
    uint8_t  release_init_done;       /* I4-11: force_thermal_release already done for applied_gen */
    uint8_t  bypass_init_done;        /* M7-2: force_clear_smart_chg already done for applied_gen */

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
    s->wake_temp_req_gen = 1u;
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

/* PM-thread: idempotently ensure sleep is requested and establish the single shared quiesce deadline. */
static inline uint64_t sheng_bat_sleep_request_sleep(ShengBatterySleepState *s, uint64_t now_ms)
{
    if (!s) return 0u;
    if (s->policy_lock) s->policy_lock();
    const uint64_t cur = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    uint64_t gen = cur >> 1;
    if (!(cur & 1u)) {
        gen = sheng_bat_sleep_next_gen(gen);
        __atomic_store_n(&s->pm_deadline_ms, now_ms + SHENG_BAT_SLEEP_QUIESCE_DEADLINE_MS, __ATOMIC_RELEASE);
        __atomic_store_n(&s->pm_deadline_gen, gen, __ATOMIC_RELEASE);
        __atomic_store_n(&s->pm_desired, (gen << 1) | 1u, __ATOMIC_RELEASE);
    }
    if (s->policy_unlock) s->policy_unlock();
    return gen;
}

static inline uint64_t sheng_bat_sleep_request_wake(ShengBatterySleepState *s)
{
    if (!s) return 0u;
    if (s->policy_lock) s->policy_lock();
    const uint64_t cur = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    uint64_t gen = cur >> 1;
    if (cur & 1u) {
        gen = sheng_bat_sleep_next_gen(gen);
        __atomic_store_n(&s->pm_desired, gen << 1, __ATOMIC_RELEASE);
    }
    if (s->policy_unlock) s->policy_unlock();
    return gen;
}

static inline uint64_t sheng_bat_sleep_deadline_ms(const ShengBatterySleepState *s)
{
    if (!s) return 0u;
    return __atomic_load_n(&s->pm_deadline_ms, __ATOMIC_ACQUIRE);
}

/* I5-5: PM-thread atomically arbitrates TIMED_OUT vs workloop ACKED/FAILED on pm_status.
 * Returns the winning status for sleep_gen (TIMED_OUT if PM won, or already-committed ACKED/FAILED). */
static inline uint32_t sheng_bat_sleep_expire_locked(ShengBatterySleepState *s, uint64_t sleep_gen)
{
    if (!s || sleep_gen == 0u) return SHENG_BAT_SLEEP_TIMED_OUT;
    const uint64_t g = sleep_gen & SHENG_BAT_SLEEP_GEN_MASK;
    const uint64_t desired_word = (g << 8) | (uint64_t)SHENG_BAT_SLEEP_TIMED_OUT;
    uint64_t cur = __atomic_load_n(&s->pm_status, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint64_t cur_gen = (cur >> 8) & SHENG_BAT_SLEEP_GEN_MASK;
        const uint32_t cur_code = (uint32_t)(cur & 0xffu);
        if (cur_gen == g && (cur_code == SHENG_BAT_SLEEP_ACKED ||
                             cur_code == SHENG_BAT_SLEEP_FAILED ||
                             cur_code == SHENG_BAT_SLEEP_TIMED_OUT ||
                             cur_code == SHENG_BAT_SLEEP_CANCELLED)) {
            return cur_code;
        }
        if (sheng_bat_sleep_gen_lt(g, cur_gen)) {
            return SHENG_BAT_SLEEP_CANCELLED;
        }
        if (__atomic_compare_exchange_n(&s->pm_status, &cur, desired_word, 1,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            /* I6-5B: set pm_expired_gen ONLY after winning TIMED_OUT CAS so ACKED never stays gated! */
            __atomic_store_n(&s->pm_expired_gen, g, __ATOMIC_RELEASE);
            return SHENG_BAT_SLEEP_TIMED_OUT;
        }
    }
}

/* PM-thread: poll quiesce status for a specific sleep generation using only atomic words. */
static inline uint32_t sheng_bat_sleep_mark_expired(ShengBatterySleepState *s, uint64_t gen)
{
    if (!s) return SHENG_BAT_SLEEP_CANCELLED;
    if (s->policy_lock) s->policy_lock();
    const uint32_t result = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE) == ((gen << 1) | 1u)
                          ? sheng_bat_sleep_expire_locked(s, gen) : (uint32_t)SHENG_BAT_SLEEP_CANCELLED;
    if (s->policy_unlock) s->policy_unlock();
    return result;
}

static inline uint32_t sheng_bat_sleep_quiesce_poll(const ShengBatterySleepState *s, uint64_t sleep_gen)
{
    if (!s || sleep_gen == 0u) return SHENG_BAT_SLEEP_IDLE;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    const uint64_t desired_gen = (desired >> 1) & SHENG_BAT_SLEEP_GEN_MASK;
    const uint32_t desired_sleep = (uint32_t)(desired & 1u);
    if (desired_gen != sleep_gen || !desired_sleep)
        return SHENG_BAT_SLEEP_CANCELLED;

    const uint64_t st = __atomic_load_n(&s->pm_status, __ATOMIC_ACQUIRE);
    const uint64_t st_gen = (st >> 8) & SHENG_BAT_SLEEP_GEN_MASK;
    const uint32_t st_code = (uint32_t)(st & 0xffu);
    if (sheng_bat_sleep_gen_lt(st_gen, sleep_gen)) return SHENG_BAT_SLEEP_PENDING;
    if (st_gen != sleep_gen || __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE) != desired)
        return SHENG_BAT_SLEEP_CANCELLED;
    return st_code;
}

/* Workloop-only helper: capture M3 pre-cancel diagnostics snapshot. */
static inline void sheng_bat_sleep_capture_diag(ShengBatterySleepState *s, const ShengBattmgr *bm,
                                                uint64_t gen, uint32_t code)
{
    if (!s) return;
    s->last_term_diag.gen = gen;
    s->last_term_diag.outcome = code;
    if (bm) {
        s->last_term_diag.thermal_wanted = bm->thermal_wanted;
        s->last_term_diag.thermal_acked = bm->thermal_acked;
        s->last_term_diag.thermal_tries = bm->thermal_tries > s->sleep_thermal_tries
                                          ? bm->thermal_tries : s->sleep_thermal_tries;
        s->last_term_diag.thermal_ambig = bm->thermal_set_ambiguous;
        s->last_term_diag.thermal_result = bm->thermal_result;
        s->last_term_diag.thermal_rb = ((bm->valid >> BmThermalLevel) & 1u) ? bm->value[BmThermalLevel] : -1;
        s->last_term_diag.fcc_wanted = bm->fcc_wanted;
        s->last_term_diag.fcc_acked = bm->fcc_acked;
        s->last_term_diag.fcc_tries = bm->fcc_tries > s->sleep_fcc_tries
                                      ? bm->fcc_tries : s->sleep_fcc_tries;
        s->last_term_diag.fcc_ambig = bm->fcc_set_ambiguous;
        s->last_term_diag.fcc_result = bm->fcc_result;
        s->last_term_diag.fcc_rb = ((bm->valid >> BmChargeCurrent) & 1u) ? bm->value[BmChargeCurrent] : -1;
    } else {
        s->last_term_diag.thermal_wanted = -1;
        s->last_term_diag.thermal_acked = -1;
        s->last_term_diag.thermal_tries = s->sleep_thermal_tries;
        s->last_term_diag.thermal_ambig = 0u;
        s->last_term_diag.thermal_result = 0;
        s->last_term_diag.thermal_rb = -1;
        s->last_term_diag.fcc_wanted = 0u;
        s->last_term_diag.fcc_acked = 0u;
        s->last_term_diag.fcc_tries = s->sleep_fcc_tries;
        s->last_term_diag.fcc_ambig = 0u;
        s->last_term_diag.fcc_result = 0;
        s->last_term_diag.fcc_rb = -1;
    }
    s->last_term_diag.valid = 1u;
}

/* ACK, failure and timeout are irreversible within one sleep generation. */
static inline void sheng_bat_sleep_latch_terminal(ShengBatterySleepState *s, uint64_t gen, uint32_t code)
{
    if (!s) return;
    if (code != SHENG_BAT_SLEEP_ACKED && code != SHENG_BAT_SLEEP_FAILED && code != SHENG_BAT_SLEEP_TIMED_OUT) return;
    s->terminal_gen = gen & SHENG_BAT_SLEEP_GEN_MASK;
    s->terminal_outcome = (uint8_t)code;
}

static inline int sheng_bat_sleep_gen_is_terminal(const ShengBatterySleepState *s, uint64_t gen)
{
    if (!s || gen == 0u) return 0;
    return s->terminal_gen == (gen & SHENG_BAT_SLEEP_GEN_MASK) &&
           (s->terminal_outcome == SHENG_BAT_SLEEP_ACKED || s->terminal_outcome == SHENG_BAT_SLEEP_FAILED ||
            s->terminal_outcome == SHENG_BAT_SLEEP_TIMED_OUT);
}

/* Workloop-only helper: I7-7 atomic CAS publish returning both winning code and winning generation. */
static inline uint32_t sheng_bat_sleep_publish_ex(ShengBatterySleepState *s, uint64_t gen, uint32_t code,
                                                  uint64_t *won_gen_out)
{
    const uint64_t g = gen & SHENG_BAT_SLEEP_GEN_MASK;
    const uint64_t next_word = (g << 8) | (uint64_t)(code & 0xffu);
    uint64_t cur = __atomic_load_n(&s->pm_status, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint64_t cur_gen = (cur >> 8) & SHENG_BAT_SLEEP_GEN_MASK;
        const uint32_t cur_code = (uint32_t)(cur & 0xffu);
        /* I6-5A / I7-7C: reject older-gen rollback AND report newer cur_gen so caller skips stale side effects! */
        if (cur_gen != 0u && sheng_bat_sleep_gen_lt(g, cur_gen)) {
            if (won_gen_out) *won_gen_out = cur_gen;
            return cur_code;
        }
        if (cur_gen == g && (cur_code == SHENG_BAT_SLEEP_ACKED || cur_code == SHENG_BAT_SLEEP_TIMED_OUT || cur_code == SHENG_BAT_SLEEP_FAILED)) {
            s->last_outcome = (uint8_t)cur_code;
            sheng_bat_sleep_latch_terminal(s, g, cur_code);
            if (won_gen_out) *won_gen_out = g;
            return cur_code;
        }
        if (__atomic_compare_exchange_n(&s->pm_status, &cur, next_word, 1,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            s->last_outcome = (uint8_t)code;
            sheng_bat_sleep_latch_terminal(s, g, code);
            if (won_gen_out) *won_gen_out = g;
            return code;
        }
    }
}

static inline uint32_t sheng_bat_sleep_publish(ShengBatterySleepState *s, uint64_t gen, uint32_t code)
{
#ifdef __cplusplus
    return sheng_bat_sleep_publish_ex(s, gen, code, nullptr);
#else
    return sheng_bat_sleep_publish_ex(s, gen, code, (uint64_t *)0);
#endif
}

static inline int sheng_bat_sleep_ack_blocked(const ShengBatterySleepState *s, const ShengBattmgr *bm)
{
    if (s->limit_version && __atomic_load_n(s->limit_version, __ATOMIC_ACQUIRE) != s->sampled_version)
        return 1;
    if (!bm) return 0;
    if (sheng_battmgr_needs_resync(bm)) return 1;
    if (bm->charge_limit_is_manual) return 0;
    if (bm->smart_chg_unknown || bm->charge_suspended_by_us || bm->suspend_in_flight >= 0 ||
        bm->suspend_wanted == 0 || bm->suspend_verify_pending) return 1;
    return (s->bypass_reconnected || s->bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR ||
            s->bypass_ctx == SHENG_BAT_BYPASS_CTX_FAILED) && !sheng_battmgr_clear_verified(bm);
}

/* I7-7: unified terminal commit — publishes proposed_code FIRST, checks won_gen == gen, and executes
 * exact diagnostics/counters/cleanup strictly for the winning same-gen status (ACKED / FAILED / TIMED_OUT). */
static inline uint32_t sheng_bat_sleep_commit_terminal(ShengBatterySleepState *s, ShengBattmgr *bm,
                                                       uint64_t gen, uint32_t proposed_code)
{
    uint64_t won_gen = 0u;
    const uint32_t previous = s->last_outcome;
    if (s->policy_lock) s->policy_lock();
    const uint64_t status = __atomic_load_n(&s->pm_status, __ATOMIC_ACQUIRE);
    const int expired = status == ((gen << 8) | SHENG_BAT_SLEEP_TIMED_OUT);
    if (!expired && __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE) != ((gen << 1) | 1u)) {
        if (s->policy_unlock) s->policy_unlock();
        return SHENG_BAT_SLEEP_CANCELLED;
    }
    if (proposed_code == SHENG_BAT_SLEEP_ACKED && sheng_bat_sleep_ack_blocked(s, bm))
        proposed_code = SHENG_BAT_SLEEP_PENDING;
    const uint32_t won = sheng_bat_sleep_publish_ex(s, gen, proposed_code, &won_gen);
    if (s->policy_unlock) s->policy_unlock();
    if (won_gen != (gen & SHENG_BAT_SLEEP_GEN_MASK)) {
        return SHENG_BAT_SLEEP_CANCELLED;
    }
    if (won == SHENG_BAT_SLEEP_CHANNEL_DOWN && previous != won) {
        sheng_bat_sleep_capture_diag(s, bm, gen, won);
        ++s->release_channel_downs;
    }
    if (!sheng_bat_sleep_gen_is_terminal(s, gen) || s->finalized_gen == gen) return won;
    s->finalized_gen = gen;
    if (won == SHENG_BAT_SLEEP_TIMED_OUT || won == SHENG_BAT_SLEEP_FAILED) {
        sheng_bat_sleep_capture_diag(s, bm, gen, won);
        s->release_needed = 0u;
        s->release_submitted = 0u;
        s->bypass_needed = 0u;
        /* I7-3A: preserve bypass_reconnected when hardware bypass was never verified clear! */
        if (s->bypass_ctx != SHENG_BAT_BYPASS_CTX_NEED_CLEAR && s->bypass_ctx != SHENG_BAT_BYPASS_CTX_FAILED)
            s->bypass_reconnected = 0u;
        if (bm) sheng_battmgr_cancel_thermal_writes(bm);
        if (won == SHENG_BAT_SLEEP_TIMED_OUT) s->release_timeouts++;
        else s->release_failures++;
        return won;
    }
    if (won == SHENG_BAT_SLEEP_ACKED) {
        s->release_needed = 0u;
        s->release_submitted = 0u;
        s->bypass_needed = 0u;
        /* I8-3A: ONLY promote NEED_CLEAR/FAILED -> VERIFIED on fresh BmSmartChg==0 readback!
         * Skipping bypass clear because of a manual limit does NOT prove hardware bypass cleared! */
        const int fresh_zero = sheng_battmgr_clear_verified(bm);
        if (fresh_zero) {
            s->bypass_reconnected = 0u;
            if (s->bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR ||
                s->bypass_ctx == SHENG_BAT_BYPASS_CTX_FAILED) {
                s->bypass_ctx = SHENG_BAT_BYPASS_CTX_VERIFIED;
            }
            /* I8-3B: retire historical saved mode once hardware clear is verified. */
            s->bypass_saved_mode = 0u;
        } else if (s->bypass_ctx != SHENG_BAT_BYPASS_CTX_NEED_CLEAR &&
                   s->bypass_ctx != SHENG_BAT_BYPASS_CTX_FAILED) {
            s->bypass_reconnected = 0u;
        }
        if (bm) bm->thermal_release_active = 0u;
        if (!s->ack_counted) {
            s->ack_counted = 1u;
            s->thermal_done = 1u;
            s->release_acks++;
        }
        return SHENG_BAT_SLEEP_ACKED;
    }
    return won;
}

/* Workloop-only: I5 helper to update physical channel_up BEFORE sync_pm() so coalesced up+WillSleep
 * never publishes a spurious transient CHANNEL_DOWN terminal status. */
static inline void sheng_bat_sleep_set_channel_up(ShengBatterySleepState *s, uint8_t up)
{
    if (!s) return;
    s->channel_up = up ? 1u : 0u;
}

/* Workloop-only: returns 1 only when neither currently sleeping nor facing a newly posted WillSleep. */
static inline int sheng_bat_sleep_allows_normal_thermal(const ShengBatterySleepState *s)
{
    if (!s) return 1;
    if (s->sleeping) return 0;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    return (desired & 1u) == 0u;
}

/* Workloop-only: I6 gate checked in pump() before picking/sending any request while sleeping.
 * Returns 0 if a wake/cancel was posted or the active sleep generation has already expired/terminated. */
static inline int sheng_bat_sleep_can_pump(const ShengBatterySleepState *s, uint64_t now_ms)
{
    if (!s) return 1;
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    const uint64_t desired_gen = (desired >> 1) & SHENG_BAT_SLEEP_GEN_MASK;
    const uint32_t want_sleep = (uint32_t)(desired & 1u);
    /* I4-7: block normal thermal TX when WillSleep is posted but not yet consumed. */
    if (!s->sleeping) {
        if (want_sleep && desired_gen != s->applied_gen) return 0;
        return 1;
    }
    if (!want_sleep || desired_gen != s->applied_gen) return 0;
    if (sheng_bat_sleep_gen_is_terminal(s, s->applied_gen)) return 0;
    const uint64_t expired = __atomic_load_n(&s->pm_expired_gen, __ATOMIC_ACQUIRE);
    if (expired == s->applied_gen) return 0;
    if ((s->release_needed || s->bypass_needed) && now_ms >= s->release_deadline_ms) return 0;
    if (s->last_outcome == SHENG_BAT_SLEEP_FAILED || s->last_outcome == SHENG_BAT_SLEEP_TIMED_OUT) return 0;
    return 1;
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

/* Workloop-only: M1 helper to shorten an already in-flight request without ever extending its original deadline. */
static inline uint32_t sheng_bat_sleep_shorten_timeout_ms(const ShengBatterySleepState *s,
                                                          uint64_t now_ms,
                                                          uint64_t orig_deadline_ms,
                                                          uint32_t normal_ms)
{
    uint32_t limit = sheng_bat_sleep_request_timeout_ms(s, now_ms, normal_ms);
    if (orig_deadline_ms != 0u) {
        if (orig_deadline_ms <= now_ms) return 1u;
        const uint64_t orig_rem = orig_deadline_ms - now_ms;
        if (orig_rem < limit) limit = (uint32_t)orig_rem;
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

    /* I4-6 / 6.1: sample & validate deadline once so sync_pm never mixes two generations. */
    uint64_t validated_dl_ms = 0u;
    if (want_sleep) {
        const uint64_t dl_gen = __atomic_load_n(&s->pm_deadline_gen, __ATOMIC_ACQUIRE);
        const uint64_t dl_ms = __atomic_load_n(&s->pm_deadline_ms, __ATOMIC_ACQUIRE);
        /* 5.1: re-validate pm_desired after sampling deadline so a superseded gen defers cleanly. */
        if (dl_gen != gen || dl_ms == 0u ||
            __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE) != desired)
            return SHENG_BAT_SLEEP_ACT_DEFER;
        validated_dl_ms = dl_ms;
    }

    const uint64_t prev_gen = s->applied_gen;
    const uint8_t was_sleeping = s->sleeping;
    // The PM timeout and wake interrupts may coalesce into a single turn.
    if (was_sleeping && s->finalized_gen != prev_gen &&
        __atomic_load_n(&s->pm_status, __ATOMIC_ACQUIRE) == ((prev_gen << 8) | SHENG_BAT_SLEEP_TIMED_OUT))
        (void)sheng_bat_sleep_commit_terminal(s, bm, prev_gen, SHENG_BAT_SLEEP_TIMED_OUT);
    s->applied_gen = gen;
    s->retry_not_before_ms = 0u;
    /* I3-A: ANY transition away from a prior sleep generation retires its queued ADSP packets,
     * including coalesced sleep(1) -> wake(2) -> sleep(3). */
    if (cancelled_gen_out && was_sleeping && prev_gen != 0u) *cancelled_gen_out = prev_gen;

    if (want_sleep) {
        s->sleeping = 1u;
        s->wake_reapply_needed = 0u;
        s->wake_fresh_temp_needed = 0u;
        s->sleep_thermal_tries = 0u;
        s->sleep_fcc_tries = 0u;
        s->sleep_bypass_tries = 0u;
        s->sleep_bypass_clear_stage = 0u;
        s->ack_counted = 0u;
        s->saved_verify = s->saved_thermal_verify = s->saved_fcc_verify = 0;
        s->finalized_gen = 0;
        /* I7-1: freeze manual smart_chg enable during sleep so ADSP tag guard never causes fallback_clear. */
        bm->sleep_freeze_enable = 1u;
        /* I7-3A: preserve BOTH NEED_CLEAR and FAILED unverified bypass context across sleep/wake! */
        const uint8_t need_reverify = (s->bypass_reconnected ||
                                       s->bypass_ctx == SHENG_BAT_BYPASS_CTX_FAILED ||
                                       s->bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR) ? 1u : 0u;
        s->bypass_reconnected = need_reverify;
        s->thermal_done = 0u;
        s->release_init_done = 0u;
        s->bypass_init_done = 0u;
        /* New PM gen clears prior sticky terminal (B4-2). */
        if (s->terminal_gen != gen) {
            s->terminal_gen = 0u;
            s->terminal_outcome = 0u;
        }
        /* B7-1: check charge_limit_is_manual (NOT charge_limit_pct != 0, which is 60% for auto bypass!). */
        const uint8_t manual_limit = bm->charge_limit_is_manual ? 1u : 0u;
        if (!manual_limit && (bypass_state == SHENG_BAT_BYPASS_PENDING || need_reverify)) {
            s->bypass_needed = 1u;
            if (s->bypass_ctx != SHENG_BAT_BYPASS_CTX_FAILED)
                s->bypass_ctx = SHENG_BAT_BYPASS_CTX_NEED_CLEAR;
            /* I6-2A + M7-2: queue recovery clear ONCE per applied_gen if channel is already up! */
            if (s->channel_up && !s->bypass_init_done &&
                (need_reverify || s->bypass_ctx == SHENG_BAT_BYPASS_CTX_FAILED)) {
                if (bm->suspend_wanted != 0 || !bm->suspend_verify_pending)
                    sheng_battmgr_force_clear_smart_chg(bm, s->bypass_saved_mode);
                s->bypass_init_done = 1u;
            }
        } else {
            s->bypass_needed = 0u;
            /* Manual policy defers any hardware clear until the user removes it. */
        }
        /* 6.1: reuse the validated generation-matched deadline sampled above. */
        s->release_deadline_ms = validated_dl_ms;
        sheng_ct_prepare_sleep(ct);

        const uint64_t expired = __atomic_load_n(&s->pm_expired_gen, __ATOMIC_ACQUIRE);
        if (expired == gen || now_ms >= s->release_deadline_ms) {
            (void)sheng_bat_sleep_commit_terminal(s, bm, gen, SHENG_BAT_SLEEP_TIMED_OUT);
            return SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP;
        }
        if (bypass_state == SHENG_BAT_BYPASS_FAILED) {
            s->bypass_ctx = SHENG_BAT_BYPASS_CTX_FAILED;
            s->bypass_reconnected = 1u;
            (void)sheng_bat_sleep_commit_terminal(s, bm, gen, SHENG_BAT_SLEEP_FAILED);
            return SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP;
        }
        if (!s->charge_thermal_enabled) {
            s->release_needed = 0u;
            s->release_submitted = 0u;
            if (s->bypass_needed && !s->channel_up) {
                (void)sheng_bat_sleep_commit_terminal(s, bm, gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
            } else {
                if (s->bypass_needed) {
                    (void)sheng_bat_sleep_commit_terminal(s, bm, gen, SHENG_BAT_SLEEP_PENDING);
                } else {
                    (void)sheng_bat_sleep_commit_terminal(s, bm, gen, SHENG_BAT_SLEEP_ACKED);
                }
            }
        } else if (!s->channel_up) {
            s->release_needed = 1u;
            s->release_submitted = 0u;
            (void)sheng_bat_sleep_commit_terminal(s, bm, gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
        } else {
            s->release_needed = 1u;
            s->release_submitted = 1u;
            if (!s->release_init_done) {
                sheng_battmgr_force_thermal_release_budget(bm, 0u, 0u);
                s->release_init_done = 1u;
            }
            (void)sheng_bat_sleep_commit_terminal(s, bm, gen, SHENG_BAT_SLEEP_PENDING);
        }
        return SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP | SHENG_BAT_SLEEP_ACT_PUMP;
    }

    const int was_pending = (was_sleeping && (s->release_needed || s->bypass_needed));
    s->sleeping = 0u;
    s->release_needed = 0u;
    s->release_submitted = 0u;
    bm->sleep_freeze_enable = 0u; /* I7-1: unfreeze manual smart_chg enable on wake */
    s->release_deadline_ms = 0u;  /* B6-1: never let stale sleep deadline outlive sleep! */
    s->bypass_needed = 0u;
    s->bypass_init_done = 0u;
    /* I7-3A: preserve BOTH NEED_CLEAR and FAILED unverified hardware bypass across wake until verified! */
    if (s->bypass_ctx != SHENG_BAT_BYPASS_CTX_FAILED &&
        s->bypass_ctx != SHENG_BAT_BYPASS_CTX_NEED_CLEAR) {
        s->bypass_reconnected = 0u;
        s->bypass_ctx = SHENG_BAT_BYPASS_CTX_NEVER;
        s->bypass_saved_mode = 0u;
    } else if (s->bypass_ctx == SHENG_BAT_BYPASS_CTX_FAILED || s->bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR) {
        s->bypass_reconnected = 1u;
        const uint8_t m = bm->smart_chg_last_mode;
        if (m == 1u || m == 2u) s->bypass_saved_mode = m;
    }
    s->sleep_thermal_tries = 0u;
    s->sleep_fcc_tries = 0u;
    s->thermal_done = 0u;
    s->release_init_done = 0u;
    s->wake_reapply_needed = 1u;
    s->wake_fresh_temp_needed = 1u;
    s->wake_temp_req_gen++;
    if (s->wake_temp_req_gen == 0u) s->wake_temp_req_gen = 1u;
    sheng_battmgr_cancel_thermal_writes(bm);
    if (was_pending) s->release_cancels++;
    sheng_bat_sleep_publish(s, gen, was_pending ? SHENG_BAT_SLEEP_CANCELLED : SHENG_BAT_SLEEP_IDLE);
    return SHENG_BAT_SLEEP_ACT_WOKE | SHENG_BAT_SLEEP_ACT_PUMP;
}

/* Workloop-only: I5-6 + I5-8 helper to preserve retry budget and hardware bypass context before bm re-init
 * without publishing a transient CHANNEL_DOWN (used on coalesced down+up turns). */
static inline void sheng_bat_sleep_save_on_reconnect(ShengBatterySleepState *s, const ShengBattmgr *bm)
{
    if (!s) return;
    if (bm && s->sleeping && (s->release_needed || s->bypass_needed)) {
        if (bm->thermal_tries > s->sleep_thermal_tries) s->sleep_thermal_tries = bm->thermal_tries;
        if (bm->fcc_tries > s->sleep_fcc_tries) s->sleep_fcc_tries = bm->fcc_tries;
        s->saved_thermal_verify = bm->thermal_verify_queued || bm->thermal_verify_in_flight || bm->thermal_acked == 0;
        s->saved_fcc_verify = bm->fcc_verify_queued || bm->fcc_verify_in_flight || bm->fcc_acked == SHENG_BATTMGR_FCC_DEFAULT_UA;
        if (bm->suspend_wanted == 0 && bm->smart_chg_clear_stage >= s->sleep_bypass_clear_stage) {
            if (bm->smart_chg_clear_stage > s->sleep_bypass_clear_stage || bm->suspend_tries > s->sleep_bypass_tries)
                s->sleep_bypass_tries = bm->suspend_tries;
            s->sleep_bypass_clear_stage = bm->smart_chg_clear_stage;
            s->saved_verify = bm->suspend_acked == 0 && bm->suspend_verify_pending;
        }
    }
    if (bm && bm->smart_chg_last_mode) s->bypass_saved_mode = bm->smart_chg_last_mode;
    const int hardware_active = bm && (bm->smart_chg_unknown || bm->charge_suspended_by_us ||
        bm->smart_chg_applied_pct || bm->suspend_in_flight >= 0 || bm->charge_limit_faulted ||
        (!bm->charge_limit_is_manual && (bm->suspend_wanted >= 0 || bm->charge_limit_pct)));
    if ((s->sleeping && s->bypass_needed) || hardware_active) {
        s->bypass_reconnected = 1u;
        if (bm && bm->charge_limit_faulted) s->bypass_ctx = SHENG_BAT_BYPASS_CTX_FAILED;
        else if (s->bypass_ctx != SHENG_BAT_BYPASS_CTX_FAILED) s->bypass_ctx = SHENG_BAT_BYPASS_CTX_NEED_CLEAR;
    }
    s->release_submitted = 0u;
    s->release_init_done = 0u;
    s->bypass_init_done = 0u;
    s->retry_not_before_ms = 0u;
}

/* Workloop-only: GLINK channel dropped. Preserve sleep release, retry budget (I7), and bypass intent (I8-A/I5-6). */
static inline void sheng_bat_sleep_on_channel_down(ShengBatterySleepState *s, ShengBattmgr *bm)
{
    if (!s) return;
    sheng_bat_sleep_save_on_reconnect(s, bm);
    s->channel_up = 0u;
    /* B4-2: never replace a sticky FAILED/TIMED_OUT with CHANNEL_DOWN. */
    if (sheng_bat_sleep_gen_is_terminal(s, s->applied_gen)) return;
    if (s->sleeping && (s->release_needed || s->bypass_needed)) {
        (void)sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
    }
}

/* Workloop-only: GLINK channel came up. Must be called AFTER sheng_bat_sleep_sync_pm()!
 * Replays sleep release ONLY if still sleeping on an unexpired generation without resetting retry budget (I7). */
static inline int sheng_bat_sleep_on_channel_up(ShengBatterySleepState *s,
                                                ShengBattmgr *bm,
                                                uint64_t now_ms)
{
    if (!s || !bm) return 0;
    s->channel_up = 1u;
    /* I8-2A: restore sleep_freeze_enable after bm re-init on reconnect within same sleep gen! */
    bm->sleep_freeze_enable = s->sleeping ? 1u : 0u;
    if (!s->sleeping) return 0;

    /* B4-2: sticky FAILED/TIMED_OUT must never be revived to PENDING/ACKED. */
    if (sheng_bat_sleep_gen_is_terminal(s, s->applied_gen)) {
        (void)sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, s->terminal_outcome);
        return 0;
    }

    /* Guard against a concurrently posted wake/cancel not yet synced. */
    const uint64_t desired = __atomic_load_n(&s->pm_desired, __ATOMIC_ACQUIRE);
    const uint64_t desired_gen = (desired >> 1) & SHENG_BAT_SLEEP_GEN_MASK;
    if ((desired & 1u) == 0u || desired_gen != s->applied_gen) return 0;

    const uint64_t expired = __atomic_load_n(&s->pm_expired_gen, __ATOMIC_ACQUIRE);
    if ((s->release_needed || s->bypass_needed) &&
        (expired == s->applied_gen || now_ms >= s->release_deadline_ms)) {
        (void)sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_TIMED_OUT);
        return 0;
    }

    int replayed = 0;
    if (s->release_needed && s->charge_thermal_enabled) {
        /* I7: if retry budget was already exhausted before disconnect, fail immediately without extra SET! */
        if ((!s->saved_thermal_verify && s->sleep_thermal_tries >= SHENG_BATTMGR_THERMAL_MAX_TRIES) ||
            (!s->saved_fcc_verify && s->sleep_fcc_tries >= SHENG_BATTMGR_THERMAL_MAX_TRIES)) {
            (void)sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_FAILED);
            return 0;
        }
        s->release_submitted = 1u;
        /* I4-11: only initialize release once per applied_gen. */
        if (!s->release_init_done) {
            sheng_battmgr_force_thermal_release_budget(bm, s->sleep_thermal_tries, s->sleep_fcc_tries);
            if (s->saved_thermal_verify) {
                bm->thermal_verify_queued = 1;
                bm->thermal_verify_gen = bm->thermal_req_gen;
                bm->thermal_verify_target = 0;
            }
            if (s->saved_fcc_verify) {
                bm->fcc_verify_queued = 1;
                bm->fcc_verify_gen = bm->fcc_req_gen;
                bm->fcc_verify_target = SHENG_BATTMGR_FCC_DEFAULT_UA;
            }
            s->release_init_done = 1u;
        }
        replayed = 1;
    }
    /* I5-6A/D + M7-2: recover bypass independently, AT MOST ONCE per applied_gen so retry budget is preserved! */
    if (s->bypass_needed) {
        if (!s->saved_verify && s->sleep_bypass_tries >= SHENG_BATTMGR_SUSPEND_MAX_TRIES) {
            s->bypass_ctx = SHENG_BAT_BYPASS_CTX_FAILED;
            s->bypass_reconnected = 1u;
            (void)sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_FAILED);
            return 0;
        }
        if (!s->bypass_init_done &&
            (s->bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR ||
             s->bypass_ctx == SHENG_BAT_BYPASS_CTX_FAILED ||
             s->bypass_reconnected)) {
            /* M8-1: restore remaining bypass retry budget & clear stage across reconnect! */
            sheng_battmgr_force_clear_smart_chg_budget(bm, s->bypass_saved_mode,
                                                       s->sleep_bypass_tries, s->sleep_bypass_clear_stage);
            if (s->saved_verify && !bm->charge_limit_is_manual) {
                bm->suspend_acked = 0;
                bm->suspend_verify_pending = 1;
            }
            s->bypass_init_done = 1u;
        }
        replayed = 1;
    }
    if (replayed) {
        (void)sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_PENDING);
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

    /* B4-2: sticky terminal for this applied_gen — never revive bypass_needed or publish ACKED. */
    if (sheng_bat_sleep_gen_is_terminal(s, s->applied_gen)) {
        if (s->finalized_gen != s->applied_gen)
            return sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, s->terminal_outcome);
        return s->terminal_outcome;
    }

    if (s->release_needed && s->release_submitted) {
        if (bm->thermal_tries > s->sleep_thermal_tries) s->sleep_thermal_tries = bm->thermal_tries;
        if (bm->fcc_tries > s->sleep_fcc_tries) s->sleep_fcc_tries = bm->fcc_tries;
    }

    if (bypass_state == SHENG_BAT_BYPASS_FAILED) {
        s->bypass_ctx = SHENG_BAT_BYPASS_CTX_FAILED;
        s->bypass_reconnected = 1u; /* I5-6C: preserve unverified hardware bypass across next sleep/wake! */
        /* I8-7A: arbitrate CAS BEFORE capturing diagnostics or incrementing counters! */
        return sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_FAILED);
    }

    /* I6-C: check deadline expiry BEFORE clearing bypass_needed so a concurrent bypass completion
     * cannot override an already-expired generation with ACKED! */
    const uint64_t expired = __atomic_load_n(&s->pm_expired_gen, __ATOMIC_ACQUIRE);
    if ((s->release_needed || s->bypass_needed) &&
        (expired == s->applied_gen || now_ms >= s->release_deadline_ms)) {
        return sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_TIMED_OUT);
    }

    if (bypass_state == SHENG_BAT_BYPASS_PENDING) {
        /* B4-2: only arm bypass_needed while release is still active (not after FAILED cleared it). */
        if (s->release_needed || s->last_outcome == SHENG_BAT_SLEEP_PENDING ||
            s->last_outcome == SHENG_BAT_SLEEP_CHANNEL_DOWN) {
            s->bypass_needed = 1u;
            if (s->bypass_ctx != SHENG_BAT_BYPASS_CTX_FAILED)
                s->bypass_ctx = SHENG_BAT_BYPASS_CTX_NEED_CLEAR;
        }
    } else if (s->channel_up) {
        /* I8-A: after reconnect, require verified BmSmartChg==0; I4-8-C: faulted != verified clear. */
        const int smart_clear = sheng_battmgr_clear_verified(bm);
        if (smart_clear) {
            s->bypass_ctx = SHENG_BAT_BYPASS_CTX_VERIFIED;
            s->bypass_needed = 0u;
            s->bypass_reconnected = 0u;
        } else if (bm->charge_limit_is_manual) {
            s->bypass_needed = 0u;
        }
    }

    if (!s->channel_up) {
        if ((s->release_needed || s->bypass_needed) && s->last_outcome != SHENG_BAT_SLEEP_CHANNEL_DOWN) {
            (void)sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_CHANNEL_DOWN);
        }
        return s->last_outcome;
    }

    if (s->charge_thermal_enabled && s->release_needed && s->release_submitted) {
        if (sheng_battmgr_thermal_release_acked(bm)) {
            if (!s->bypass_needed) {
                return sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_ACKED);
            }
            /* I8-7C: thermal substep complete, but wait for bypass clear before counting whole-gen release_acks! */
            s->release_needed = 0u;
            s->release_submitted = 0u;
            bm->thermal_release_active = 0u;
            s->thermal_done = 1u;
            return sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_PENDING);
        }
        if (sheng_battmgr_thermal_release_failed(bm)) {
            /* I7-7B: commit terminal CAS FIRST so FAILED side effects never clash with PM-won TIMED_OUT! */
            return sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_FAILED);
        }
        return s->last_outcome;
    }

    if (!s->release_needed && !s->bypass_needed && s->last_outcome == SHENG_BAT_SLEEP_PENDING) {
        /* B4-2 + I7-7A: bypass-last ACK also commits through unified terminal helper! */
        if (!s->charge_thermal_enabled || s->thermal_done)
            return sheng_bat_sleep_commit_terminal(s, bm, s->applied_gen, SHENG_BAT_SLEEP_ACKED);
    }
    return s->last_outcome;
}

#ifdef __cplusplus
}
#endif
#endif

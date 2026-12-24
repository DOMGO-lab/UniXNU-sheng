// SPDX-License-Identifier: BSD-2-Clause-Patent
// Wi-Fi platform sleep/wake serialization (WifiNet.cpp sheng_wifi_sleep_radio), host-tested by tests/wifi_sleep_gate_host.c.
//
// The will-sleep and has-powered-on notifications can overlap: will-sleep waits (IOSleep) for the disconnect teardown and for MHI M3,
// and a quick lid open delivers has-powered-on meanwhile. Each call records the latest request (1 asleep, 0 awake); one owner at a
// time applies requests until the radio matches the latest one, so a request made while a transition runs is never lost.
// Only atomics: no lock is held across the waits, and a caller that finds an owner returns at once.
#ifndef SHENG_WIFI_SLEEP_GATE_H
#define SHENG_WIFI_SLEEP_GATE_H
#include <stdint.h>

struct sheng_wifi_sleep_gate {
    volatile uint32_t desired;   // the latest platform request: 1 asleep, 0 awake
    volatile uint32_t owner;     // 1 while a caller applies requests
    volatile uint32_t seq;       // monotonic platform request sequence (detects rapid 0->1->0 reversals)
};

// Records a platform sleep/wake request. Returns 1 when the caller became the owner and must run sheng_wifi_sleep_gate_next()
// until it returns 0; 0 when another owner runs and will apply this request before it leaves.
static inline int sheng_wifi_sleep_gate_request(struct sheng_wifi_sleep_gate *g, int sleeping)
{
    __atomic_store_n(&g->desired, sleeping ? 1u : 0u, __ATOMIC_SEQ_CST);
    __atomic_fetch_add(&g->seq, 1u, __ATOMIC_SEQ_CST);
    uint32_t expected = 0;
    return __atomic_compare_exchange_n(&g->owner, &expected, 1u, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
}

static inline uint32_t sheng_wifi_sleep_gate_seq(const struct sheng_wifi_sleep_gate *g)
{
    return __atomic_load_n(&g->seq, __ATOMIC_SEQ_CST);
}

// Attempts to become owner for an ioctl-driven recovery when the platform is already awake (desired == 0).
// Never overwrites a platform sleep request (desired == 1). Returns 1 if this caller became the owner and must drain the gate.
static inline int sheng_wifi_sleep_gate_try_recover(struct sheng_wifi_sleep_gate *g)
{
    if (__atomic_load_n(&g->desired, __ATOMIC_SEQ_CST) != 0u) return 0;
    uint32_t expected = 0;
    return __atomic_compare_exchange_n(&g->owner, &expected, 1u, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
}

// The request the owner applies next.
static inline uint32_t sheng_wifi_sleep_gate_target(const struct sheng_wifi_sleep_gate *g)
{
    return __atomic_load_n(&g->desired, __ATOMIC_SEQ_CST);
}

// Called after the owner applied 'applied'. Returns 1 when a newer request arrived and the owner must apply again; 0 when the owner
// is released. A request stored between the check and the release is either seen by the re-check (the owner takes it back) or its
// caller finds the owner released and becomes the owner itself.
static inline int sheng_wifi_sleep_gate_next(struct sheng_wifi_sleep_gate *g, uint32_t applied)
{
    if (__atomic_load_n(&g->desired, __ATOMIC_SEQ_CST) != applied) return 1;
    __atomic_store_n(&g->owner, 0u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&g->desired, __ATOMIC_SEQ_CST) == applied) return 0;
    uint32_t expected = 0;
    return __atomic_compare_exchange_n(&g->owner, &expected, 1u, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
}

// Sequence-aware version of sheng_wifi_sleep_gate_next(): stays owner if either desired != applied
// OR a newer platform request arrived (seq != observed_seq, e.g. rapid 0->1->0 reversal during wake).
static inline int sheng_wifi_sleep_gate_next_seq(struct sheng_wifi_sleep_gate *g, uint32_t applied, uint32_t observed_seq)
{
    if (__atomic_load_n(&g->desired, __ATOMIC_SEQ_CST) != applied ||
        __atomic_load_n(&g->seq, __ATOMIC_SEQ_CST) != observed_seq) return 1;
    __atomic_store_n(&g->owner, 0u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&g->desired, __ATOMIC_SEQ_CST) == applied &&
        __atomic_load_n(&g->seq, __ATOMIC_SEQ_CST) == observed_seq) return 0;
    uint32_t expected = 0;
    return __atomic_compare_exchange_n(&g->owner, &expected, 1u, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
}

#endif

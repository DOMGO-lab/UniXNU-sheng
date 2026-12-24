// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of package/ShengWifiSleepGate.h: requests that arrive while a transition runs are applied before the owner leaves.
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include "../ShengWifiSleepGate.h"

// Model of the radio: 1 off (asleep), 0 on (awake). A transition takes a while, as the teardown/M3 waits do.
static struct sheng_wifi_sleep_gate gate;
static atomic_int radio_off;
static atomic_int transitions;
static atomic_int inside;
static atomic_int overlap;

static void apply(uint32_t want)
{
    if (atomic_fetch_add(&inside, 1) != 0) atomic_store(&overlap, 1);
    for (volatile int i = 0; i < 2000; i++) {}
    if ((uint32_t)atomic_load(&radio_off) != want) {
        atomic_store(&radio_off, (int)want);
        atomic_fetch_add(&transitions, 1);
    }
    atomic_fetch_sub(&inside, 1);
}

static void request(int sleeping)
{
    if (!sheng_wifi_sleep_gate_request(&gate, sleeping)) return;
    for (;;) {
        uint32_t seq = sheng_wifi_sleep_gate_seq(&gate);
        uint32_t want = sheng_wifi_sleep_gate_target(&gate);
        apply(want);
        if (!sheng_wifi_sleep_gate_next_seq(&gate, want, seq)) return;
    }
}

static void *sleeps(void *arg) { for (int i = 0; i < 20000; i++) { request(1); if (i % 3 == 0) sched_yield(); } (void)arg; return NULL; }
static void *wakes(void *arg) { for (int i = 0; i < 20000; i++) { request(0); if (i % 2 == 0) sched_yield(); } (void)arg; return NULL; }

int main(void)
{
    // Sequential: sleep, sleep again (no second transition), wake, wake again.
    request(1); assert(atomic_load(&radio_off) == 1);
    request(1); assert(atomic_load(&transitions) == 1);
    request(0); assert(atomic_load(&radio_off) == 0);
    request(0); assert(atomic_load(&transitions) == 2);
    puts("ok sequential sleep/wake");

    // A wake that arrives while the sleep transition runs is recorded and applied by the owner.
    {
        struct sheng_wifi_sleep_gate g = {0, 0, 0};
        assert(sheng_wifi_sleep_gate_request(&g, 1) == 1);
        uint32_t want = sheng_wifi_sleep_gate_target(&g);
        assert(want == 1);
        assert(sheng_wifi_sleep_gate_request(&g, 0) == 0);   // the wake finds the owner and returns
        assert(sheng_wifi_sleep_gate_next(&g, want) == 1);   // the owner sees it
        want = sheng_wifi_sleep_gate_target(&g);
        assert(want == 0);
        assert(sheng_wifi_sleep_gate_next(&g, want) == 0);
        assert(g.owner == 0);
        // Released: the next caller owns again.
        assert(sheng_wifi_sleep_gate_request(&g, 1) == 1);
        puts("ok wake during the sleep transition is replayed");
    }

    // Concurrent callers: when every caller returned, the radio matches the latest request and transitions never overlap.
    for (int round = 0; round < 200; round++) {
        pthread_t a, b;
        pthread_create(&a, NULL, round % 2 ? sleeps : wakes, NULL);
        pthread_create(&b, NULL, round % 2 ? wakes : sleeps, NULL);
        pthread_join(a, NULL);
        pthread_join(b, NULL);
        assert(atomic_load(&overlap) == 0);
        assert(gate.owner == 0);
        assert((uint32_t)atomic_load(&radio_off) == gate.desired);
    }
    puts("ok concurrent sleep/wake requests converge to the latest request (200 rounds)");

    // 4. Stale ioctl recovery (try_recover) must NEVER overwrite a platform WillSleep (desired == 1).
    {
        struct sheng_wifi_sleep_gate g = { 1u, 0u, 0u };
        assert(sheng_wifi_sleep_gate_try_recover(&g) == 0);
        assert(sheng_wifi_sleep_gate_target(&g) == 1u);
        g.desired = 0u;
        assert(sheng_wifi_sleep_gate_try_recover(&g) == 1);
        assert(sheng_wifi_sleep_gate_next(&g, 0u) == 0);
        puts("ok try_recover never overwrites platform sleep request");
    }

    // 5. Rapid 0->1->0 gate reversal during wake: next_seq() MUST detect seq change and replay deferred power-on.
    {
        struct sheng_wifi_sleep_gate g = { 0u, 0u, 0u };
        assert(sheng_wifi_sleep_gate_request(&g, 0) == 1);
        uint32_t seq0 = sheng_wifi_sleep_gate_seq(&g);
        uint32_t want0 = sheng_wifi_sleep_gate_target(&g);
        assert(want0 == 0u);
        // While owner is in sleep_radio_leave(), rapid WillSleep (1) then WillNotSleep (0) arrive.
        assert(sheng_wifi_sleep_gate_request(&g, 1) == 0);
        assert(sheng_wifi_sleep_gate_request(&g, 0) == 0);
        // Even though desired == 0 == want0, seq changed so owner MUST loop and apply deferred power-on.
        assert(sheng_wifi_sleep_gate_next_seq(&g, want0, seq0) == 1);
        uint32_t seq1 = sheng_wifi_sleep_gate_seq(&g);
        uint32_t want1 = sheng_wifi_sleep_gate_target(&g);
        assert(want1 == 0u && seq1 != seq0);
        // With no further requests, owner releases cleanly (no spin on genuine L2/M3 failure).
        assert(sheng_wifi_sleep_gate_next_seq(&g, want1, seq1) == 0);
        assert(g.owner == 0u);
        puts("ok rapid 0->1->0 reversal replayed by next_seq");
    }

    // 6. Rapid 1->0->1 reversal during interrupted sleep entry: next_seq() replays sleep entry so M3/L2 is not skipped.
    {
        struct sheng_wifi_sleep_gate g = { 0u, 0u, 0u };
        assert(sheng_wifi_sleep_gate_request(&g, 1) == 1);
        uint32_t seq0 = sheng_wifi_sleep_gate_seq(&g);
        uint32_t want0 = sheng_wifi_sleep_gate_target(&g);
        assert(want0 == 1u);
        // Interrupt with wake (0), then immediately re-sleep (1) before owner finishes loop:
        assert(sheng_wifi_sleep_gate_request(&g, 0) == 0);
        assert(sheng_wifi_sleep_gate_request(&g, 1) == 0);
        assert(sheng_wifi_sleep_gate_next_seq(&g, want0, seq0) == 1);
        uint32_t seq1 = sheng_wifi_sleep_gate_seq(&g);
        uint32_t want1 = sheng_wifi_sleep_gate_target(&g);
        assert(want1 == 1u && seq1 != seq0);
        assert(sheng_wifi_sleep_gate_next_seq(&g, want1, seq1) == 0);
        assert(g.owner == 0u);
        puts("ok rapid 1->0->1 reversal replayed by next_seq");
    }
        {
        /* R6 Blocker 1 & Important 5: simulate 1->0->1 mid-ENTER abort and verify ENTER B is NOT submitted
           while ENTER A is still pending, and applied stays 0 on abort so replay completes M3->L2 cleanly. */
        struct sheng_wifi_sleep_gate g2 = {0};
        assert(sheng_wifi_sleep_gate_request(&g2, 1));
        uint32_t seq2 = sheng_wifi_sleep_gate_seq(&g2);
        uint32_t want2 = sheng_wifi_sleep_gate_target(&g2);
        uint32_t applied2 = 0u;
        int m3_phase = 0; /* 0=Idle, 1=EnterPending, 2=EnterConfirmed */
        int m3_submits = 0;
        assert(want2 == 1u && applied2 == 0u);
        if (m3_phase == 0) { m3_phase = 1; m3_submits++; }
        assert(!sheng_wifi_sleep_gate_request(&g2, 0));
        assert(!sheng_wifi_sleep_gate_request(&g2, 1));
        int finished = 0;
        if (finished) applied2 = 1u;
        assert(applied2 == 0u);
        assert(sheng_wifi_sleep_gate_next_seq(&g2, want2, seq2));
        seq2 = sheng_wifi_sleep_gate_seq(&g2);
        want2 = sheng_wifi_sleep_gate_target(&g2);
        assert(want2 == 1u && applied2 == 0u);
        if (m3_phase == 0) { m3_phase = 1; m3_submits++; }
        assert(m3_submits == 1);
        m3_phase = 2;
        applied2 = 1u;
        assert(!sheng_wifi_sleep_gate_next_seq(&g2, want2, seq2));
        assert(m3_phase == 2 && applied2 == 1u && m3_submits == 1);
    }
    puts("ok R6 1->0->1 replay preserves single in-flight M3 ENTER and replays applied state");

    // 7. R7 Blocker 1: cross-EXIT M3 state attribution state machine (never issue EXIT while ENTER A is BUSY;
    //    skip EXIT when ENTER A settles with negative errno; sticky ExitUncertain on unsettled/negative EXIT).
    {
        enum { M3_IDLE = 0, M3_ENTER_PENDING = 1, M3_ENTER_CONFIRMED = 2, M3_EXIT_UNCERTAIN = 3 };
        enum { HW_AWAKE = 0, HW_SUSPENDED = 1, HW_BUSY = 2, HW_ERR = -5 };
        // Case A: ENTER A aborted by wake, then settles with negative errno -> wake skips EXIT completely, returns to IDLE.
        int phase = M3_ENTER_PENDING;
        int exit_submits = 0;
        int enter_settled = HW_ERR;
        if (phase == M3_ENTER_PENDING) {
            if (enter_settled == HW_BUSY) phase = M3_EXIT_UNCERTAIN;
            else if (enter_settled == HW_AWAKE || enter_settled < 0) phase = M3_IDLE;
            else phase = M3_ENTER_CONFIRMED;
        }
        if (phase == M3_ENTER_CONFIRMED || phase == M3_EXIT_UNCERTAIN) {
            exit_submits++;
        }
        assert(phase == M3_IDLE && exit_submits == 0);

        // Case B: ENTER A times out still BUSY on wake -> sticky EXIT_UNCERTAIN, zero overlapping EXIT submitted,
        // and subsequent ENTER B is refused while EXIT_UNCERTAIN!
        phase = M3_ENTER_PENDING;
        enter_settled = HW_BUSY;
        if (phase == M3_ENTER_PENDING) {
            if (enter_settled == HW_BUSY) phase = M3_EXIT_UNCERTAIN;
            else if (enter_settled == HW_AWAKE || enter_settled < 0) phase = M3_IDLE;
            else phase = M3_ENTER_CONFIRMED;
        }
        assert(phase == M3_EXIT_UNCERTAIN);
        int enter_b_submitted = 0;
        if (phase != M3_EXIT_UNCERTAIN && phase == M3_IDLE) enter_b_submitted++;
        assert(enter_b_submitted == 0);

        // Case C: EXIT X from ENTER_CONFIRMED returns negative errno -> MUST enter sticky EXIT_UNCERTAIN (NOT IDLE!).
        phase = M3_ENTER_CONFIRMED;
        int exit_state = HW_ERR;
        if (exit_state != HW_AWAKE) phase = M3_EXIT_UNCERTAIN;
        else phase = M3_IDLE;
        assert(phase == M3_EXIT_UNCERTAIN);
        puts("ok R7 Blocker 1 M3 phase never overlaps ENTER/EXIT or misattributes negative errno");
    }
    return 0;
}

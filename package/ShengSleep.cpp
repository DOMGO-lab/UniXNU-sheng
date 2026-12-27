// SPDX-License-Identifier: BSD-2-Clause-Patent
// sheng's wake sources for macOS platform sleep (boot-arg platform-sleep=1), given to ArmCpu (drivers/ArmCpu, armcpu_sleep_register),
// which calls them on the boot core with interrupts masked while the other cores are off: the lid (TLMM GPIO 171 on the TLMM summary
// interrupt) and the power key (ButtonProbe.cpp, sheng_buttons_sleep_check). The logic is ShengSleep.h's.
// - prepare: saves the 210 pins' INTR_CFG, turns every enable off but the lid's (level high when the lid was closed as the sleep began).
// - should_wake: the lid's level, or the power key's check; a lid read closed has its status cleared, so the summary drops.
// - restore: writes the saved INTR_CFG back. Statuses latched while asleep stay, for their drivers once interrupts are on again.
// A system sleep/wake interest reads the lid as the sleep begins and, after a wake by the lid or the power key, claims the wake and asks
// the power manager for user activity, so that the system wakes fully (display on) rather than dark; it logs the wake and ArmCpu's
// counters ("sheng sleep:").
// With kern.unixnu_sleep_system (ShengSleepSystem.cpp), prepare also writes the RSC sleep/wake sets and arms the lid's PDC pin (its
// line, INTID SHENG_PDC_LID_INTID, is the third wake source: the lid as the always-on PDC sees it), and restore takes them back.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMessage.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include <IOKit/pwr_mgt/RootDomain.h>
#endif
extern "C" {
#include "ShengSleep.h"
#include "ShengSleepSystem.h"
#include "TouchBoard.h"
}
#include "ShengPowerPolicy.h"

// ArmCpuSleep.h's layout, declared here: the board does not build against the driver's headers.
struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
// ArmCpuSleep.h's ARMCPU_SLEEP_BOARD_SIZE and ARMCPU_SLEEP_STATS_SIZE, which its host test checks on the driver's side.
static_assert(sizeof(armcpu_sleep_board) == 56, "armcpu_sleep_board differs from ArmCpuSleep.h");
static_assert(sizeof(armcpu_sleep_stats) == 48, "armcpu_sleep_stats differs from ArmCpuSleep.h");
extern "C" int armcpu_sleep_register(const struct armcpu_sleep_board *) __attribute__((weak_import));
extern "C" volatile struct armcpu_sleep_stats armcpu_sleep_stats __attribute__((weak_import));
extern "C" int sheng_buttons_sleep_check(void) __attribute__((weak_import));   // ButtonProbe.cpp
extern "C" void sheng_keyboard_sleep_quiesce(void) __attribute__((weak_import)); // KeyboardProbe.cpp
extern "C" void sheng_wifi_awdl_sleep_quiesce(void) __attribute__((weak_import));   // WifiAwdl.cpp
extern "C" void sheng_wifi_sleep_radio(int sleeping) __attribute__((weak_import));          // WifiNet.cpp
extern "C" void sheng_display_standby_sleep_quiesce(void) __attribute__((weak_import));   // ShengDisplayStandby.cpp
extern "C" void sheng_display_standby_sleep_quiesce_gen(uint32_t sleep_gen) __attribute__((weak_import)); // ShengDisplayStandby.cpp
extern "C" bool sheng_display_standby_is_quiesced(void) __attribute__((weak_import));      // ShengDisplayStandby.cpp
extern "C" bool sheng_display_standby_hw_busy(void) __attribute__((weak_import));          // ShengDisplayStandby.cpp
extern "C" bool sheng_display_standby_unsafe(void) __attribute__((weak_import));           // ShengDisplayStandby.cpp
extern "C" bool sheng_display_standby_active_requires_quiesce(void) __attribute__((weak_import)); // ShengDisplayStandby.cpp
extern "C" bool sheng_dp_dpu_is_active(void) __attribute__((weak_import));                 // ShengDp.cpp
extern "C" bool sheng_dp_sleep_quiesce_failed(void) __attribute__((weak_import));          // ShengDp.cpp
extern "C" bool sheng_dp_hw_owned(void) __attribute__((weak_import));                      // ShengDp.cpp
extern "C" int sheng_display_standby_control(int set, int value) __attribute__((weak_import)); // ShengDisplayStandby.cpp
extern "C" uint32_t sheng_display_standby_wake_gen(void) __attribute__((weak_import));    // ShengDisplayStandby.cpp
extern "C" void sheng_display_standby_wake_async(void) __attribute__((weak_import));      // ShengDisplayStandby.cpp
extern "C" void sheng_backlight_reconcile_wake(uint32_t wake_gen) __attribute__((weak_import)); // AppleARMBacklight.cpp
extern "C" void sheng_battery_sleep_quiesce(void) __attribute__((weak_import));             // ShengBattery.cpp
extern "C" void sheng_battery_sleep_wake(void) __attribute__((weak_import));                // ShengBattery.cpp
extern "C" void sheng_dp_sleep_quiesce(void) __attribute__((weak_import));                // ShengDp.cpp
extern "C" void sheng_dp_sleep_wake(void) __attribute__((weak_import));                   // ShengDp.cpp
extern "C" void boot_reset_watchdog_ping(void) __attribute__((weak_import));   // BootReset.c
extern "C" int boot_reset_watchdog_sleep_suspend(void) __attribute__((weak_import));   // BootReset.c
extern "C" void boot_reset_watchdog_sleep_resume(void) __attribute__((weak_import));   // BootReset.c
extern "C" int armcpu_sleep_register_deep(int (*)(void), void (*)(void)) __attribute__((weak_import));   // ArmCpu
extern "C" int armcpu_sleep_psci_control(int set, uint32_t value) __attribute__((weak_import));          // ArmCpu
extern "C" int sheng_panel_power_control(int set, int value);      // ShengPanelPower.cpp (same archive)
extern "C" volatile uint32_t sheng_wifi_sleep_off_enabled;         // WifiNet.cpp (same archive)
extern "C" void sheng_sleep_system_prepare(int lid_closed);      // ShengSleepSystem.cpp (same board archive)
extern "C" void sheng_sleep_system_set_mm_allowed(int allowed);    // ShengSleepSystem.cpp
extern "C" void sheng_sleep_system_restore(void);                // ShengSleepSystem.cpp
extern "C" void sheng_sleep_system_note_pdc_wake(void);          // ShengSleepSystem.cpp
extern "C" uint32_t sheng_sleep_system_wake_spi(void);           // ShengSleepSystem.cpp
extern "C" void sheng_sleep_system_will_sleep(void);             // ShengSleepSystem.cpp
extern "C" void sheng_sleep_system_did_wake(void);               // ShengSleepSystem.cpp
extern "C" {extern volatile int32_t native_buttons_stats[10] __attribute__((weak_import));}
extern "C" {extern volatile int32_t native_keyboard_stats[17] __attribute__((weak_import));}
// [0] stage (1 probing, 2 registered, negatives: the step that failed), [1] sleeps, [2] lid wakes, [3] power wakes, [4] lid reads closed
// while asleep, [5] last registration answer, [6] will-sleep notifications, [7] has-powered-on notifications
extern "C" {
volatile int32_t sheng_sleep_stats[8];
// 1 between kIOMessageSystemWillSleep and kIOMessageSystemHasPoweredOn/WillNotSleep so board governor threads quiesce MMIO/RPMh/HFI.
volatile uint32_t sheng_system_sleeping;
// 0 = awake, 1 = WillSleep preparing (userspace/touchpad can still abort), 2 = inside ArmCpu prepare()/restore() pre-halt.
volatile uint32_t sheng_sleep_phase;
}

namespace {
// Strictly PM-owned sleep generation counter (monotonic non-zero), active cycle gen (0 while awake),
// and generation-scoped pending lid-open wake intent (reconciled on WillNotSleep / HasPoweredOn).
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
volatile uint32_t gSleepGenSeq;
#endif
volatile uint32_t gActiveSleepGen;
volatile uint32_t gPendingWakeIntentGen;
volatile uint32_t gLidLatestClosed;
volatile uint32_t gDispStandbyActive;
volatile uint32_t gDisplayQuiesceUnsafeGen;

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
uint32_t nextSleepGen() {
    uint32_t prev = __atomic_load_n(&gSleepGenSeq, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint32_t next = sheng_sleep_gen_next(prev);
        if (__atomic_compare_exchange_n(&gSleepGenSeq, &prev, next, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return next;
        }
    }
}
#endif
}  // namespace

extern "C" void sheng_sleep_note_lid_state(bool closed) {
    // Record generation-scoped wake intent WITHOUT mutating sheng_system_sleeping or sheng_sleep_phase:
    // phase == 1 is not a synchronization barrier against ArmCpu prepare()/restore().
    __atomic_store_n(&gLidLatestClosed, closed ? 1u : 0u, __ATOMIC_RELEASE);
    if (closed) {
        __atomic_store_n(&gPendingWakeIntentGen, 0u, __ATOMIC_RELEASE);
        return;
    }
    const uint32_t active = __atomic_load_n(&gActiveSleepGen, __ATOMIC_ACQUIRE);
    const uint32_t cur = __atomic_load_n(&gPendingWakeIntentGen, __ATOMIC_ACQUIRE);
    const uint32_t next = sheng_sleep_lid_intent_next(
        active, cur, 0, sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_CLAMSHELL) ? 1 : 0);
    if (next == active && active != 0u) {
        __atomic_store_n(&gPendingWakeIntentGen, active, __ATOMIC_RELEASE);
        // Re-check for a racing lid re-close or WillNotSleep/HasPoweredOn so stale intent is never kept.
        if (__atomic_load_n(&gLidLatestClosed, __ATOMIC_ACQUIRE) != 0u ||
            __atomic_load_n(&gActiveSleepGen, __ATOMIC_ACQUIRE) != active) {
            uint32_t expected = active;
            (void)__atomic_compare_exchange_n(&gPendingWakeIntentGen, &expected, 0u, false,
                                              __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
        }
    }
}

namespace {
constexpr uint32_t kIo = 0x4, kIntrCfg = 0x8, kIntrStatus = 0xc;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
constexpr IOOptionBits kWakeEventSource = 0x1;   // kIOPMWakeEventSource (IOPMPrivate.h)
#endif

IOMemoryMap *gTlmmMap;
uintptr_t gTlmm;
uint32_t gSaved[SHENG_SLEEP_GPIO_COUNT], gAsleep[SHENG_SLEEP_GPIO_COUNT];
volatile int gLidClosedAtSleep;
volatile int gSource;   // sheng_wake_source of the last wake
// The lid's PDC line only counts once ShengSleepSystem.cpp attached it: ArmCpu keeps a wake source only when it is enabled awake.
const uint32_t kWakeSpis[] = {SHENG_SLEEP_LID_INTID, SHENG_SLEEP_POWER_INTID, SHENG_PDC_LID_INTID};

volatile uint32_t *reg(uint32_t gpio, uint32_t offset) {
    return reinterpret_cast<volatile uint32_t *>(gTlmm + static_cast<uintptr_t>(gpio) * TB_GPIO_STRIDE + offset);
}
void barrier() {__asm__ volatile("dsb sy" ::: "memory");}
int lidClosed() {return !sheng_sleep_lid_wakes(*reg(SHENG_SLEEP_LID_GPIO, kIo));}

bool dpVetoActive() {
    return (sheng_dp_dpu_is_active && sheng_dp_dpu_is_active()) ||
           (sheng_dp_sleep_quiesce_failed && sheng_dp_sleep_quiesce_failed()) ||
           (sheng_dp_hw_owned && sheng_dp_hw_owned());
}

void prepare() {
    gSource = ShengWakeNone;
    for (uint32_t i = 0; i < SHENG_SLEEP_GPIO_COUNT; ++i) gSaved[i] = sheng_sleep_pin_usable(i) ? *reg(i, kIntrCfg) : 0;
    sheng_sleep_tlmm_keep(gSaved, gAsleep);
    // Closed as the sleep began, or now: a sleep again from a dark wake gets no will-sleep notification.
    // Honor IOPMrootDomain WakeOnClamshell setting: when disabled, mask the lid pin interrupt while asleep.
    const uint32_t activeGen = __atomic_load_n(&gActiveSleepGen, __ATOMIC_ACQUIRE);
    const uint32_t intentGen = __atomic_load_n(&gPendingWakeIntentGen, __ATOMIC_ACQUIRE);
    const bool wakeOnLid = sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_CLAMSHELL);
    const int curLidClosed = lidClosed();
    const bool pendingOpenWake = sheng_sleep_pending_open_wake(
        activeGen, intentGen, curLidClosed, wakeOnLid ? 1 : 0) != 0;
    const int closedAtSleep = gLidClosedAtSleep || curLidClosed || pendingOpenWake;
    const uint32_t lidArmedCfg = sheng_sleep_lid_cfg(gSaved[SHENG_SLEEP_LID_GPIO], closedAtSleep);
    gAsleep[SHENG_SLEEP_LID_GPIO] = sheng_power_lid_sleep_cfg(gSaved[SHENG_SLEEP_LID_GPIO], lidArmedCfg,
                                                              SHENG_SLEEP_INTR_ENABLE, sheng_power_read_settings());
    // The lid's PDC pin as the TLMM pin: level high (open) when the lid was closed and the user lets it wake the system.
    const bool lidPdc = closedAtSleep && wakeOnLid;
    for (uint32_t i = 0; i < SHENG_SLEEP_GPIO_COUNT; ++i) {
        if (sheng_sleep_pin_usable(i) && gAsleep[i] != gSaved[i]) *reg(i, kIntrCfg) = gAsleep[i];
    }
    // Preserve pending lid-open status when a generation-bound wake intent arrived during WillSleep;
    // otherwise clear latched edge status so only motion while asleep raises the summary.
    if (!pendingOpenWake && sheng_sleep_clear_lid_status(curLidClosed)) *reg(SHENG_SLEEP_LID_GPIO, kIntrStatus) = 0;
    barrier();
    // Skip MMCX/MM1 sleep-set drops whenever display hardware is busy/unsafe, external DP DPU is active,
    // this sleep generation recorded an unsafe quiesce, or active display standby did not confirm quiesce
    // (zero waits in prepare). Combine generation snapshot with live lock-free active standby mode so a
    // direct prepare() before WillSleep or after AUDIT -> mode 2/3 upgrade never drops rails unquiesced.
    const bool dispStandbyOn = __atomic_load_n(&gDispStandbyActive, __ATOMIC_ACQUIRE) != 0u ||
                               (sheng_display_standby_active_requires_quiesce &&
                                sheng_display_standby_active_requires_quiesce());
    const bool dispQuiesced = !sheng_display_standby_is_quiesced || sheng_display_standby_is_quiesced();
    const bool dispBusy = sheng_display_standby_hw_busy && sheng_display_standby_hw_busy();
    const bool dispUnsafeNow = sheng_display_standby_unsafe && sheng_display_standby_unsafe();
    const bool dpActiveNow = dpVetoActive();
    const uint32_t unsafeGen = __atomic_load_n(&gDisplayQuiesceUnsafeGen, __ATOMIC_ACQUIRE);
    const bool dispUnsafeSticky = (activeGen != 0u && unsafeGen == activeGen);
    const int mmAllowed = sheng_sleep_mm_allowed(
        dispStandbyOn ? 1 : 0, dispQuiesced ? 1 : 0, dispBusy ? 1 : 0,
        dispUnsafeNow ? 1 : 0, dpActiveNow ? 1 : 0, dispUnsafeSticky ? 1 : 0);
    sheng_sleep_system_set_mm_allowed(mmAllowed);
    sheng_sleep_system_prepare(lidPdc ? 1 : 0);
    __atomic_store_n(&sheng_sleep_phase, 2u, __ATOMIC_RELEASE);
    sheng_sleep_stats[1] = sheng_sleep_stats[1] + 1;
}

int shouldWake(uint32_t intid) {
    if (intid == SHENG_SLEEP_LID_INTID) {
        if (sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_CLAMSHELL) && !lidClosed()) {gSource = ShengWakeLid; return 1;}
        *reg(SHENG_SLEEP_LID_GPIO, kIntrStatus) = 0;
        barrier();
        sheng_sleep_stats[4] = sheng_sleep_stats[4] + 1;
        return 0;
    }
    if (intid == SHENG_SLEEP_POWER_INTID && sheng_buttons_sleep_check && sheng_buttons_sleep_check()) {gSource = ShengWakePower; return 1;}
    // The lid through the PDC (level high = open): nothing latched to clear; a closed lid here is a glitch the wait rides out.
    if (intid == SHENG_PDC_LID_INTID && sheng_sleep_system_wake_spi() == intid) {
        if (sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_CLAMSHELL) && !lidClosed()) {
            sheng_sleep_system_note_pdc_wake();
            gSource = ShengWakeLid;
            return 1;
        }
        sheng_sleep_stats[4] = sheng_sleep_stats[4] + 1;
    }
    return 0;
}

void restore() {
    __atomic_store_n(&sheng_sleep_phase, 1u, __ATOMIC_RELEASE);
    sheng_sleep_system_restore();
    for (uint32_t i = 0; i < SHENG_SLEEP_GPIO_COUNT; ++i) {
        if (sheng_sleep_pin_usable(i) && gAsleep[i] != gSaved[i]) *reg(i, kIntrCfg) = gSaved[i];
    }
    barrier();
    if (gSource == ShengWakeLid) sheng_sleep_stats[2] = sheng_sleep_stats[2] + 1;
    if (gSource == ShengWakePower) sheng_sleep_stats[3] = sheng_sleep_stats[3] + 1;
}

// Every 10 s while asleep, as BootReset.c's watchdog thread does while awake: an armed hypervisor watchdog (30 s) would reset the
// sleeping system. Nothing when the kernel does not ping it.
void tick() {
    if (boot_reset_watchdog_ping) boot_reset_watchdog_ping();
}

const armcpu_sleep_board gBoard = {prepare, shouldWake, restore, kWakeSpis, sizeof kWakeSpis / sizeof kWakeSpis[0], tick, 10};

// ArmCpu's deep wait (platform-sleep-psci): the tick above is the watchdog ping, so the watchdog goes off for the sleep instead.
int tickSuspend() {return boot_reset_watchdog_sleep_suspend ? boot_reset_watchdog_sleep_suspend() : -1;}
void tickResume() {if (boot_reset_watchdog_sleep_resume) boot_reset_watchdog_sleep_resume();}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// The wake sources a sleep can count on: the keyboard probe past its interrupt step (stage 5 and on) holds the TLMM summary, the
// buttons armed (stage 3) hold the SPMI line.
bool lidArmed() {return &native_keyboard_stats && native_keyboard_stats[0] >= 5;}
bool powerArmed() {return &native_buttons_stats && native_buttons_stats[0] == 3 && sheng_buttons_sleep_check;}
uint64_t counterMs(uint64_t ticks) {
    uint64_t hz;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    return hz ? ticks / (hz / 1000) : 0;
}

uint64_t nowMsAbs(uint64_t startAbs) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - startAbs, &ns);
    return ns / 1000000ull;
}

IOReturn sleepWake(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageSystemWillSleep: {
        const uint64_t t0 = mach_absolute_time();
        const uint32_t sleepGen = nextSleepGen();
        gLidClosedAtSleep = lidClosed();
        __atomic_store_n(&sheng_system_sleeping, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&sheng_sleep_phase, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gPendingWakeIntentGen, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gActiveSleepGen, sleepGen, __ATOMIC_RELEASE);
        const bool dispStandbyOn = (sheng_display_standby_control && sheng_display_standby_control(0, 0) >= 2) ||
                                   (sheng_display_standby_active_requires_quiesce &&
                                    sheng_display_standby_active_requires_quiesce());
        __atomic_store_n(&gDispStandbyActive, dispStandbyOn ? 1u : 0u, __ATOMIC_RELEASE);
        if (sheng_keyboard_sleep_quiesce) sheng_keyboard_sleep_quiesce();
        const uint64_t tKb = nowMsAbs(t0);
        uint64_t tMark = mach_absolute_time();
        if (sheng_audio_sleep_quiesce) sheng_audio_sleep_quiesce();
        const uint64_t tAud = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_bt_sleep_quiesce) sheng_bt_sleep_quiesce();
        const uint64_t tBt = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_gpu_sleep_quiesce) sheng_gpu_sleep_quiesce();
        const uint64_t tGpu = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_cpufreq_sleep_quiesce) sheng_cpufreq_sleep_quiesce();
        const uint64_t tCpu = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_wifi_awdl_sleep_quiesce) sheng_wifi_awdl_sleep_quiesce();
        const uint64_t tAwdl = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(1);
        const uint64_t tWifi = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_dp_sleep_quiesce) sheng_dp_sleep_quiesce();
        const uint64_t tDp = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_display_standby_sleep_quiesce_gen) sheng_display_standby_sleep_quiesce_gen(sleepGen);
        else if (sheng_display_standby_sleep_quiesce) sheng_display_standby_sleep_quiesce();
        const uint64_t tDisp = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_battery_sleep_quiesce) sheng_battery_sleep_quiesce();
        const uint64_t tBat = nowMsAbs(tMark); tMark = mach_absolute_time();
        sheng_sleep_system_will_sleep();
        const uint64_t tSys = nowMsAbs(tMark);
        const bool dispStandbyOnAfter = (sheng_display_standby_control && sheng_display_standby_control(0, 0) >= 2) ||
                                        (sheng_display_standby_active_requires_quiesce &&
                                         sheng_display_standby_active_requires_quiesce());
        if (dispStandbyOnAfter) __atomic_store_n(&gDispStandbyActive, 1u, __ATOMIC_RELEASE);
        const bool dispQuiesced = !sheng_display_standby_is_quiesced || sheng_display_standby_is_quiesced();
        const bool dispBusy = sheng_display_standby_hw_busy && sheng_display_standby_hw_busy();
        const bool dispUnsafeNow = sheng_display_standby_unsafe && sheng_display_standby_unsafe();
        const bool dpActiveNow = dpVetoActive();
        const bool dispUnsafe = dispBusy || dispUnsafeNow || dpActiveNow ||
                                ((dispStandbyOn || dispStandbyOnAfter) && !dispQuiesced);
        // Scope sticky unsafe result strictly to this sleep generation (refreshed on each new WillSleep).
        __atomic_store_n(&gDisplayQuiesceUnsafeGen, dispUnsafe ? sleepGen : 0u, __ATOMIC_RELEASE);
        const bool wakeOnLid = sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_CLAMSHELL);
        sheng_sleep_stats[6] = sheng_sleep_stats[6] + 1;
        IOLog("sheng sleep: sleeping, lid %s; wakes by lid %s, power key %s, disp_q %s, disp_busy %s, disp_unsafe %s, dp_act %s (ms total=%llu kb=%llu aud=%llu bt=%llu gpu=%llu cpu=%llu awdl=%llu wifi=%llu dp=%llu disp=%llu bat=%llu sys=%llu)\n",
              gLidClosedAtSleep ? "closed" : "open",
              (lidArmed() && wakeOnLid) ? "yes" : "NO", powerArmed() ? "yes" : "NO",
              dispQuiesced ? "yes" : "NO", dispBusy ? "YES" : "no", dispUnsafe ? "YES" : "no",
              dpActiveNow ? "YES" : "no",
              nowMsAbs(t0), tKb, tAud, tBt, tGpu, tCpu, tAwdl, tWifi, tDp, tDisp, tBat, tSys);
        break;
    }
    case kIOMessageSystemWillNotSleep: {
        const uint64_t t0 = mach_absolute_time();
        const uint32_t active = __atomic_exchange_n(&gActiveSleepGen, 0u, __ATOMIC_ACQ_REL);
        const uint32_t intent = __atomic_exchange_n(&gPendingWakeIntentGen, 0u, __ATOMIC_ACQ_REL);
        __atomic_store_n(&sheng_system_sleeping, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&sheng_sleep_phase, 0u, __ATOMIC_RELEASE);
        sheng_sleep_system_did_wake();
        if (sheng_display_standby_wake_async) sheng_display_standby_wake_async();
        __atomic_store_n(&gDisplayQuiesceUnsafeGen, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDispStandbyActive, 0u, __ATOMIC_RELEASE);
        const uint32_t wakeGen = sheng_display_standby_wake_gen ? sheng_display_standby_wake_gen() : 0u;
        if (sheng_backlight_reconcile_wake) sheng_backlight_reconcile_wake(wakeGen);
        if (sheng_dp_sleep_wake) sheng_dp_sleep_wake();
        if (sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(0);
        if (sheng_battery_sleep_wake) sheng_battery_sleep_wake();
        // Resample live lid and WakeOnClamshell policy immediately before requesting user activity.
        const bool lidNowClosed = gTlmm ? (lidClosed() != 0) : (__atomic_load_n(&gLidLatestClosed, __ATOMIC_ACQUIRE) != 0u);
        const bool wakeOnLid = sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_CLAMSHELL);
        const int matchedIntent = sheng_sleep_reconcile_wake_intent(active, intent, lidNowClosed ? 1 : 0);
        if (root && sheng_sleep_should_request_user_active(ShengWakeNone, matchedIntent, lidNowClosed ? 1 : 0, wakeOnLid ? 1 : 0)) {
            root->requestUserActive(root, "sheng lid");
        }
        IOLog("sheng sleep: will-not-sleep (%llu ms, gen=%u intent=%d lid=%s)\n",
              nowMsAbs(t0), wakeGen, matchedIntent, lidNowClosed ? "closed" : "open");
        break;
    }
    case kIOMessageSystemWillPowerOn:
        IOLog("sheng sleep: will-power-on src=%d\n", gSource);
        if (root && gSource != ShengWakeNone) root->claimSystemWakeEvent(root, kWakeEventSource, gSource == ShengWakeLid ? "sheng lid" : "sheng power");
        break;
    case kIOMessageSystemHasPoweredOn: {
        const uint64_t t0 = mach_absolute_time();
        const uint32_t active = __atomic_exchange_n(&gActiveSleepGen, 0u, __ATOMIC_ACQ_REL);
        const uint32_t intent = __atomic_exchange_n(&gPendingWakeIntentGen, 0u, __ATOMIC_ACQ_REL);
        __atomic_store_n(&sheng_system_sleeping, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&sheng_sleep_phase, 0u, __ATOMIC_RELEASE);
        sheng_sleep_system_did_wake();
        uint64_t tMark = mach_absolute_time();
        if (sheng_display_standby_wake_async) sheng_display_standby_wake_async();
        __atomic_store_n(&gDisplayQuiesceUnsafeGen, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDispStandbyActive, 0u, __ATOMIC_RELEASE);
        const uint32_t wakeGen = sheng_display_standby_wake_gen ? sheng_display_standby_wake_gen() : 0u;
        if (sheng_backlight_reconcile_wake) sheng_backlight_reconcile_wake(wakeGen);
        const uint64_t tDisp = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_dp_sleep_wake) sheng_dp_sleep_wake();
        const uint64_t tDp = nowMsAbs(tMark); tMark = mach_absolute_time();
        if (sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(0);
        if (sheng_battery_sleep_wake) sheng_battery_sleep_wake();
        const uint64_t tWifi = nowMsAbs(tMark);
        // Resample live lid and WakeOnClamshell policy immediately before requesting user activity (zero logging between).
        const bool lidNowClosed = gTlmm ? (lidClosed() != 0) : (__atomic_load_n(&gLidLatestClosed, __ATOMIC_ACQUIRE) != 0u);
        const bool wakeOnLid = sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_CLAMSHELL);
        const int matchedIntent = sheng_sleep_reconcile_wake_intent(active, intent, lidNowClosed ? 1 : 0);
        if (root && sheng_sleep_should_request_user_active(gSource, matchedIntent, lidNowClosed ? 1 : 0, wakeOnLid ? 1 : 0)) {
            root->requestUserActive(root, gSource == ShengWakePower ? "sheng power" : "sheng lid");
        }
        const volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
        sheng_sleep_stats[7] = sheng_sleep_stats[7] + 1;
        // asleep_ticks are counter ticks (CNTFRQ), not the Mach timebase.
        IOLog("sheng sleep: woke by %s (intid %u) after %llu ms; sleeps %u, spurious %u, masked %u, ticks %u, unarmed %u, cpu_off failures "
              "%u, phase %u (wake_ms total=%llu disp=%llu dp=%llu wifi=%llu gen=%u intent=%d)\n",
              sheng_sleep_woke_by(st.last_reason, gSource), st.last_intid, counterMs(st.asleep_ticks), st.entries,
              st.spurious, st.masked, st.ticks, st.unarmed, st.cpu_off_failures, st.phase,
              nowMsAbs(t0), tDisp, tDp, tWifi, wakeGen, matchedIntent);
        break;
    }
    default:
        break;
    }
    // IOPMrootDomain calls registerSleepWakeInterest() handlers on a threaded PM context and reads
    // IOPowerStateChangeNotification::returnValue (0 = immediate ack; nonzero = microsecond deferral
    // capped at 30 s, non-vetoable on kIOMessageSystemWillSleep). sheng_display_standby_sleep_quiesce_gen()
    // runs synchronously above with worst-case bound 1,250 ms (500 ms replace + 500 ms quiesce + 250 ms drain);
    // if a wedged worker still reports !is_quiesced(), prepare() keeps MMCX/MM1 sleep-set rails up without blocking.
    return kIOReturnSuccess;
}
#endif

// The probes run before ArmCpu has started (its boot core turns platform sleep on), so registration waits for it, up to a minute.
void sleepThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "sheng sleep");
    int rc = -1;
    for (unsigned tries = 0; tries <= 240; ++tries) {
        rc = armcpu_sleep_register(&gBoard);
        if (rc == 0) break;
        IOSleep(250);
    }
    sheng_sleep_stats[5] = rc;
    if (rc) {sheng_sleep_stats[0] = -3; IOLog("sheng sleep: ArmCpu refused the wake sources (%d)\n", rc); return;}
    if (armcpu_sleep_register_deep) (void)armcpu_sleep_register_deep(tickSuspend, tickResume);
    // Apply hardware-verified sheng sleep defaults (each independently overridable via boot-arg or runtime sysctl).
    // Default to core-level PSCI power-down 0x40000004 (cluster collapse 0x41000044 resets to fastboot on lid wake).
    uint32_t psciArg = 0;
    if (!PE_parse_boot_argn("platform-sleep-psci", &psciArg, sizeof psciArg) && armcpu_sleep_psci_control)
        (void)armcpu_sleep_psci_control(1, 0x40000004u);
    uint32_t wifiSleep = 2u;
    if (!PE_parse_boot_argn("wifi-sleep-off", &wifiSleep, sizeof wifiSleep)) wifiSleep = 2u;
    if (wifiSleep <= 3u) __atomic_store_n(&sheng_wifi_sleep_off_enabled, wifiSleep, __ATOMIC_RELEASE);
    uint32_t biasSleep = 1u;
    if (!PE_parse_boot_argn("panel-bias-sleep", &biasSleep, sizeof biasSleep)) biasSleep = 1u;
    if (biasSleep <= 2u) (void)sheng_panel_power_control(1, static_cast<int>(biasSleep));
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    IONotifier *notifier = nullptr;
    for (unsigned tries = 0; tries <= 240 && !notifier; ++tries) {
        if (IOService::getPMRootDomain()) notifier = registerSleepWakeInterest(sleepWake, nullptr, nullptr);
        if (!notifier) IOSleep(250);
    }
    if (!notifier) {sheng_sleep_stats[0] = -4; IOLog("sheng sleep: no sleep/wake interest\n"); return;}
#endif
    sheng_sleep_stats[0] = 2;
    IOLog("sheng sleep: wake sources lid (intid %u) and power (intid %u)%s\n", SHENG_SLEEP_LID_INTID, SHENG_SLEEP_POWER_INTID,
          sheng_buttons_sleep_check ? "" : ", power key check missing");
}
}  // namespace

extern "C" void sheng_sleep_probe(void) {
    if (sheng_power_policy_probe) sheng_power_policy_probe();
    if (sheng_led_probe) sheng_led_probe();
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("platform-sleep", &enabled, sizeof enabled) || enabled != 1 || sheng_sleep_stats[0]) return;
    sheng_sleep_stats[0] = 1;
    if (!armcpu_sleep_register) {sheng_sleep_stats[0] = -1; return;}
    IODeviceMemory *memory = IODeviceMemory::withRange(TB_TLMM_BASE, static_cast<IOByteCount>(SHENG_SLEEP_GPIO_COUNT) * TB_GPIO_STRIDE);
    gTlmmMap = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    gTlmm = gTlmmMap ? static_cast<uintptr_t>(gTlmmMap->getVirtualAddress()) : 0;
    if (!gTlmm) {sheng_sleep_stats[0] = -2; return;}
    thread_t thread = nullptr;
    if (kernel_thread_start(sleepThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else sheng_sleep_stats[0] = -5;
}

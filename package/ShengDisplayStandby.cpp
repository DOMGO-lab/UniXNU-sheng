// SPDX-License-Identifier: BSD-2-Clause-Patent
// Track 1 Stage 1B/1C/1D display pipeline standby for Xiaomi Pad 6S Pro (SM8550, NT36532E Dual-DSI):
//   disp-standby=0 (default): off (zero mappings, zero DMA allocation, zero worker thread)
//   disp-standby=1 (Stage 1B): read-only register audit of DISP_CC / MDP / DSI0+1 (zero writes)
//   disp-standby=2 (Stage 1C): Dual-DSI LP DCS 0x28 -> 50 ms -> 0x10 -> 120 ms + DPU INTF_1/2
//                              & DSI0/1 pause + soft reset; wake via 0x11 -> 120 ms -> 0x29 -> video
//   disp-standby=3 (Stage 1D): Stage 1C + DISP_CC active branch CBCR gating (never AHB / MDSS_GDSC)
// Never touches reset-gpio (TLMM GPIO 133), vddio (vreg_s3g), or KTZ8866 AVDD/AVEE (+/-5.8 V) so
// NT36532E TDDI SRAM and panel registers survive SLEEP_IN/SLEEP_OUT intact.
// All runtime state is heap-allocated only when disp-standby >= 1 to keep kernel __DATA.__bss compact.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "ShengDisplayStandby.h"
extern "C" {
int armcpu_spi_attach(uint32_t intid, bool edge, void (*fn)(void *), void *ctx, uint32_t *outCpu, uint64_t *outAffinity) __attribute__((weak_import));
bool sheng_dp_dpu_is_active(void) __attribute__((weak_import));
// ShengPanelPower.cpp (kern.unixnu_panel_bias_sleep): panel rails and reset across standby;
// same board archive, so direct calls avoid adding GOT entries to kernel __DATA.
int sheng_panel_power_wanted(int system_sleep);
int sheng_panel_power_is_off(void);
int sheng_panel_power_needs_init(void);
int sheng_panel_power_off(void);
int sheng_panel_power_off_abortable(int (*aborted)(void *ctx), void *ctx);
int sheng_panel_power_on(int (*send)(void *ctx, const uint8_t *packet, uint32_t bytes), void *ctx);
int sheng_panel_power_on_abortable(int (*send)(void *ctx, const uint8_t *packet, uint32_t bytes),
                                   int (*aborted)(void *ctx), void *ctx);
extern volatile uint32_t sheng_system_sleeping;                    // ShengSleep.cpp (same board archive)
bool native_legacy_display_prepare_sleep_replace(uint32_t sleep_gen) __attribute__((weak_import));
void native_legacy_display_note_system_wake_recovery(uint32_t wake_gen, bool pre_sleep_replaced) __attribute__((weak_import));
bool native_legacy_display_has_confirmed_wake_frame(uint32_t wake_gen) __attribute__((weak_import));
void sheng_dpu9_invalidate_layout(void) __attribute__((weak_import));
void sheng_dpu9_kick_deferred_stop(void) __attribute__((weak_import));
// External DP display active flag consumed by ArmCpu, CpuFreqProbe, ThermalProbe, and GpuPowerProbe
// for clamshell guards; updated by ShengExternalDisplay on plug/unplug (linked on both macOS and iPadOS).
volatile uint32_t native_external_display_active = 0u;
}

static inline void cleanDmaLine(const void *va) {
    __asm__ volatile("dc civac, %0\n\tdsb sy" :: "r"(va) : "memory");
}

namespace {
struct Region {
    IOMemoryMap *map;
    uintptr_t va;
};

struct StandbyState {
    Region dispCc;
    Region mdss;
    Region mdp;
    Region dsi[2];
    Region dmaRegion;
    IOBufferMemoryDescriptor *dmaDesc;
    uint32_t *dmaBuf;
    uint64_t dmaPa;
    IOLock *lock;

    // Saved live bootloader baseline registers (captured once before first sleep entry).
    bool baselineSaved;
    uint32_t savedDsiCtrl[2];
    uint32_t savedDsiClkCtrl[2];
    uint32_t savedDsiCmdDmaCtrl[2];
    uint32_t savedDsiLaneCtrl[2];
    uint32_t savedCbcrMask;

    // Worker coordination (protected by lock; thread_wakeup on &workEvent / &awakeEvent).
    uint32_t mode;          // runtime active mode (0..3)
    uint32_t state;         // sheng_disp_standby_state
    bool wantOff;
    bool inSystemSleep;
    bool sleepReplaceInFlight;
    bool preSleepReplaced;
    bool quiesceTimedOut;
    bool hwOpActive;
    bool hwOpCancelled;
    bool extClockWanted;
    bool extClockRegateWanted;
    bool unrecoveredFault;
    uint64_t extClockGen;
    uint32_t sleepEpoch;
    uint32_t quiesceTimeoutEpoch;
    uint32_t sleepReplaceOwnerEpoch;
    uint32_t hwOpEpoch;
    uint32_t hwOpDoneEvent;
    uint32_t sleepReplaceDoneEvent;
    uint32_t authorizedWakeGen;
    uint32_t wakeLayoutInvalidateOwnerGen;
    bool wakeLayoutInvalidatePending;
    uint32_t clocksGated;       // 1 ONLY when every selected DISP_CC branch is confirmed CLK_OFF
    uint32_t clocksGatePartial; // 1 while gating/ungating is in progress, cancelled, or unverified
    uint32_t dmaInFlight;
    uint32_t dmaCancelledPending;
    uint32_t dmaPendingMask;      // bit 0 = DSI0, bit 1 = DSI1
    uint32_t dmaPendingSettleMs;  // settling interval of in-flight/cancelled DCS command
    uint32_t dsiResetPendingMask; // bit 0 = DSI0, bit 1 = DSI1 held in SW reset after mid-pulse cancel
    uint64_t nextCmdEarliestAbs;  // monotonic earliest time for next DCS command after a settling interval
    uint32_t scanoutActive;
    uint32_t panelQuiesced;
    uint64_t offRequestedAt;
    uint32_t workEvent;
    uint32_t awakeEvent;
    bool active;
    bool workerStarted;
    bool restoreFailed; // a timing enable request alone does not prove a successful wake

    // Hardware DPU VBlank IRQ (GIC_SPI 83 -> MDSS -> MDP INTF_1 VSYNC bit 27)
    IOSimpleLock *vblankLock;
    bool irqRegsAccessible; // vblankLock protects the shared bank independently of panel readiness.
    bool vblankEnabled;
    bool irqRequested;
    bool extIrqReady;
    bool extClockReserved; // serialized with the gate decision by vblankLock
    volatile uint32_t vblankWanted;
    volatile uint32_t vblankSuspended;
    volatile uint32_t vblankFaulted;
    volatile uint32_t vblankSpurious;
    volatile uint64_t vblankIrqs;
    volatile uint64_t lastVblankAbs;
    void (*volatile vblankCb)(void *);
    void *volatile vblankCtx;

    // External DP INTF_0 VSync (bit 25) & Underrun (bit 24) on the shared MDSS GIC SPI 83
    volatile uint32_t extVblankWanted;
    volatile uint32_t extVblankCount;
    volatile uint32_t extUnderrunCount;
    volatile uint32_t intUnderruns[2];
    volatile uint64_t lastExtVblankAbs;
    void (*volatile extVblankCb)(uint64_t, uint64_t, void *);
    void *volatile extVblankCtx;
    uint32_t extVblankInFlight;
    sheng_disp_standby_audit audit;
    sheng_disp_standby_audit cachedRow;
};

StandbyState *volatile gState;
volatile uint32_t gStandbyWaitNeeded;
volatile uint32_t gInitState = kDispInitNotRequested;
// Lock-free published DPU MMIO readiness for non-blocking callers (e.g. GopFramebuffer flip()):
// cleared to 0 BEFORE entering standby / gating DISP_CC clocks / sleep_quiesce, and stays 0
// across the entire async wake window until clocks are ungated and hardware audit confirms
// MDSS_GDSC PWR_ON && AHB !CLK_OFF && MDP ENABLE && !CLK_OFF (distinguished from raw audit.mmio_ready).
volatile uint32_t gMmioReady = 1u;
// Physical DISP_CC clock-gating barrier and active external MMIO user count (lock-free, IRQ-safe).
// Distinct from logical gMmioReady: gClocksGating stays 0 during sleepReplaceActive (gSleepReplaceGen != 0)
// so pre-sleep black/splash replacement is never blocked, and transitions to 1 BEFORE gateDispCcClocks()
// drains gMmioUsers == 0 and clears any DISP_CC CBCR. Cleared back to 0 only when gating aborts/rolls back
// cleanly before any clock remains off or ungateDispCcClocks() verifies all selected branches running.
volatile uint32_t gClocksGating = 0u;
volatile uint32_t gMmioUsers = 0u;
// Coherent lock-free display-wake snapshot consumed by Adreno740 dispatchWithScanoutWait().
// Single writer: publishWakeSnapshotLocked() (serialized by st->vblankLock when present).
// Values match NativeAdrenoScanoutSync.h NATIVE_ADRENO_DISP_WAKE_* ABI.
volatile uint32_t gWakeSeq = 0u;
uint32_t gWakeGen = 1u;
uint32_t gWakeState = SHENG_DISP_WAKE_NONE;
uint64_t gWakeDoneAbs = 0u;
volatile uint32_t gSleepReplaceGen = 0u;
volatile uint32_t gAuthorizedWakeGen = 0u;
volatile uint32_t gDisplayQuiesced = 0u;
volatile uint32_t gDisplayHwBusy = 0u;
volatile uint32_t gDisplayUnsafe = 0u;
volatile uint32_t gActiveStandbyRequiresQuiesce = 0u;
volatile uint32_t gExtClockReady = 0u;
volatile uint32_t gLocalSleepGen = 0u;
volatile uint32_t gWakeAuthGenSeq = 0u;
volatile uint32_t gNullStateSleeping = 0u;
volatile uint32_t gNullStateWakeInvalidating = 0u;
volatile uint32_t gNullWakeEpoch = 0u;
volatile uint32_t gNullStateLock = 0u;

inline void nullStatePause() {
#if defined(__aarch64__) || defined(__arm64__)
    __asm__ volatile("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
    __asm__ volatile("pause" ::: "memory");
#endif
}

inline void nullStateLock() {
    while (__atomic_exchange_n(&gNullStateLock, 1u, __ATOMIC_ACQUIRE) != 0u) {
        nullStatePause();
    }
}

inline void nullStateUnlock() {
    __atomic_store_n(&gNullStateLock, 0u, __ATOMIC_RELEASE);
}

inline uint32_t nextNonZeroGen(volatile uint32_t *seq) {
    uint32_t v = __atomic_add_fetch(seq, 1u, __ATOMIC_ACQ_REL);
    if (v == 0u) v = __atomic_add_fetch(seq, 1u, __ATOMIC_ACQ_REL);
    return v;
}

inline uint32_t nextWakeGen(uint32_t cur) {
    const uint32_t next = cur + 1u;
    return next == 0u ? 1u : next;
}

inline uint32_t ensureNonZeroEpochLocked(StandbyState *st) {
    uint32_t ep = __atomic_load_n(&st->sleepEpoch, __ATOMIC_RELAXED);
    if (ep == 0u) {
        ep = 1u;
        __atomic_store_n(&st->sleepEpoch, ep, __ATOMIC_RELEASE);
    }
    return ep;
}

inline uint32_t bumpSleepEpochLocked(StandbyState *st) {
    const uint32_t ep = nextWakeGen(__atomic_load_n(&st->sleepEpoch, __ATOMIC_RELAXED));
    __atomic_store_n(&st->sleepEpoch, ep, __ATOMIC_RELEASE);
    return ep;
}

inline bool isInSystemSleep(const StandbyState *st) {
    return st && __atomic_load_n(&st->inSystemSleep, __ATOMIC_ACQUIRE);
}
inline void setInSystemSleep(StandbyState *st, bool sleeping) {
    __atomic_store_n(&st->inSystemSleep, sleeping, __ATOMIC_RELEASE);
}
inline bool isHwOpActive(const StandbyState *st) {
    return st && __atomic_load_n(&st->hwOpActive, __ATOMIC_ACQUIRE);
}
inline void setHwOpActive(StandbyState *st, bool active) {
    __atomic_store_n(&st->hwOpActive, active, __ATOMIC_RELEASE);
}
inline bool isAuditMmioReady(const StandbyState *st) {
    return st && __atomic_load_n(&st->audit.mmio_ready, __ATOMIC_ACQUIRE) != 0u;
}
inline void setAuditMmioReady(StandbyState *st, bool ready) {
    __atomic_store_n(&st->audit.mmio_ready, ready ? 1u : 0u, __ATOMIC_RELEASE);
}

inline void publishDisplayQuiescedLocked(const StandbyState *st) {
    const bool dmaPending = st && __atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE) != 0u;
    const bool dsiResetPending = st && __atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) != 0u;
    const bool busy = st && (isHwOpActive(st) || st->sleepReplaceInFlight || dmaPending || dsiResetPending);
    __atomic_store_n(&gDisplayHwBusy, busy ? 1u : 0u, __ATOMIC_RELEASE);
    const bool reqQuiesce = st && st->active && st->mode >= SHENG_DISP_MODE_SOFT;
    __atomic_store_n(&gActiveStandbyRequiresQuiesce, reqQuiesce ? 1u : 0u, __ATOMIC_RELEASE);
    const bool partial = st && __atomic_load_n(&st->clocksGatePartial, __ATOMIC_ACQUIRE) != 0u;
    // Mode-independent unsafe state: catches partial gating, pending recovery, faulted/unrecovered
    // recovery, timeout, or incomplete HW ops even if runtime control lowered mode to AUDIT/OFF.
    const bool unsafe = st && (!st->active || busy || partial ||
                               st->quiesceTimedOut ||
                               st->state == SHENG_DISP_STATE_RECOVERY_PENDING ||
                               st->state == SHENG_DISP_STATE_SLEEPING ||
                               st->state == SHENG_DISP_STATE_WAKING ||
                               st->state == SHENG_DISP_STATE_FAULTED ||
                               st->restoreFailed ||
                               st->unrecoveredFault);
    __atomic_store_n(&gDisplayUnsafe, unsafe ? 1u : 0u, __ATOMIC_RELEASE);
    const bool q = st && st->active && !busy && !partial &&
                   !st->quiesceTimedOut &&
                   st->state == SHENG_DISP_STATE_ASLEEP &&
                   !__atomic_load_n(&st->scanoutActive, __ATOMIC_ACQUIRE) &&
                   __atomic_load_n(&st->panelQuiesced, __ATOMIC_ACQUIRE) &&
                   (st->mode < SHENG_DISP_MODE_CLKGATE || __atomic_load_n(&st->clocksGated, __ATOMIC_ACQUIRE));
    __atomic_store_n(&gDisplayQuiesced, q ? 1u : 0u, __ATOMIC_RELEASE);
}

inline void publishExtClockReady(const StandbyState *st) {
    bool ok = false;
    if (st && st->active) {
        // R8-M1: preserve shared-clock readiness for an already-reserved healthy external DP stream
        // during ordinary internal panel transitions (!inSystemSleep); gateDispCcClocks() refuses
        // gating while extClockReserved is held, and audit/acquisition still exclude hwOpActive.
        auto compute = [&]() -> bool {
            return !isInSystemSleep(st) &&
                   (!isHwOpActive(st) || st->extClockReserved) &&
                   !__atomic_load_n(&st->clocksGated, __ATOMIC_ACQUIRE) &&
                   !__atomic_load_n(&st->clocksGatePartial, __ATOMIC_ACQUIRE) &&
                   st->irqRegsAccessible &&
                   isAuditMmioReady(st);
        };
        if (st->vblankLock) {
            const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
            ok = compute();
            IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
        } else {
            ok = compute();
        }
    }
    __atomic_store_n(&gExtClockReady, ok ? 1u : 0u, __ATOMIC_RELEASE);
}

inline void publishWakeSnapshotLocked(uint32_t newState) {
    const uint32_t prevState = __atomic_load_n(&gWakeState, __ATOMIC_RELAXED);
    if (prevState == newState) return;
    uint32_t gen = __atomic_load_n(&gWakeGen, __ATOMIC_RELAXED);
    if (gen == 0u) gen = 1u;
    uint64_t doneAbs = __atomic_load_n(&gWakeDoneAbs, __ATOMIC_RELAXED);
    if (newState == SHENG_DISP_WAKE_ACTIVE) {
        gen = nextWakeGen(gen);
        doneAbs = 0u;
    } else if (newState == SHENG_DISP_WAKE_READY) {
        if (prevState != SHENG_DISP_WAKE_ACTIVE) gen = nextWakeGen(gen);
        doneAbs = mach_absolute_time();
    } else {
        doneAbs = 0u;
    }
    const uint32_t seq = __atomic_load_n(&gWakeSeq, __ATOMIC_RELAXED);
    __atomic_store_n(&gWakeSeq, seq + 1u, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&gWakeState, newState, __ATOMIC_RELAXED);
    __atomic_store_n(&gWakeGen, gen, __ATOMIC_RELAXED);
    __atomic_store_n(&gWakeDoneAbs, doneAbs, __ATOMIC_RELAXED);
    __atomic_store_n(&gWakeSeq, seq + 2u, __ATOMIC_RELEASE);
}

inline void publishWakeSnapshot(const StandbyState *st, uint32_t newState) {
    if (st && st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        publishWakeSnapshotLocked(newState);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    } else {
        publishWakeSnapshotLocked(newState);
    }
}

inline bool isClocksGated(const StandbyState *st) {
    return __atomic_load_n(&st->clocksGated, __ATOMIC_ACQUIRE) != 0u;
}
inline void setClocksGated(StandbyState *st, bool gated) {
    __atomic_store_n(&st->clocksGated, gated ? 1u : 0u, __ATOMIC_RELEASE);
}
inline bool isClocksGatePartial(const StandbyState *st) {
    return __atomic_load_n(&st->clocksGatePartial, __ATOMIC_ACQUIRE) != 0u;
}
inline void setClocksGatePartial(StandbyState *st, bool partial) {
    __atomic_store_n(&st->clocksGatePartial, partial ? 1u : 0u, __ATOMIC_RELEASE);
}
inline bool isClocksOffOrPartial(const StandbyState *st) {
    return isClocksGated(st) || isClocksGatePartial(st);
}
inline void setClockGateState(StandbyState *st, bool gated, bool partial) {
    const bool offOrPartial = gated || partial;
    if (offOrPartial) {
        // Arm physical MMIO barrier FIRST (SEQ_CST) so concurrent mmioEnter() observes gating
        // before gateDispCcClocks() drains gMmioUsers == 0.
        __atomic_store_n(&gClocksGating, 1u, __ATOMIC_SEQ_CST);
    }
    if (gated) {
        setClocksGated(st, true);
        setClocksGatePartial(st, partial);
    } else {
        setClocksGatePartial(st, partial);
        setClocksGated(st, false);
    }
    if (!offOrPartial) {
        // Disarm physical MMIO barrier LAST (SEQ_CST) once both clock flags are clear.
        __atomic_store_n(&gClocksGating, 0u, __ATOMIC_SEQ_CST);
    }
}
inline void decMmioUsers() {
    uint32_t cur = __atomic_load_n(&gMmioUsers, __ATOMIC_RELAXED);
    while (cur > 0u && !__atomic_compare_exchange_n(
                           &gMmioUsers, &cur, cur - 1u, true,
                           __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
    }
}
inline bool mmioEnter() {
    if (__builtin_expect(__atomic_load_n(&gClocksGating, __ATOMIC_ACQUIRE) != 0u, 0)) {
        return false;
    }
    __atomic_fetch_add(&gMmioUsers, 1u, __ATOMIC_SEQ_CST);
    if (__builtin_expect(__atomic_load_n(&gClocksGating, __ATOMIC_SEQ_CST) != 0u, 0)) {
        decMmioUsers();
        return false;
    }
    return true;
}
inline void mmioExit() {
#if defined(KERNEL) && (defined(__aarch64__) || defined(__arm64__))
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    decMmioUsers();
}
inline bool isScanoutActive(const StandbyState *st) {
    return __atomic_load_n(&st->scanoutActive, __ATOMIC_ACQUIRE) != 0u;
}
inline void setScanoutActive(StandbyState *st, bool active) {
    __atomic_store_n(&st->scanoutActive, active ? 1u : 0u, __ATOMIC_RELEASE);
}
inline bool isPanelQuiesced(const StandbyState *st) {
    return __atomic_load_n(&st->panelQuiesced, __ATOMIC_ACQUIRE) != 0u;
}
inline void setPanelQuiesced(StandbyState *st, bool quiesced) {
    __atomic_store_n(&st->panelQuiesced, quiesced ? 1u : 0u, __ATOMIC_RELEASE);
}

inline bool syncMmioReadyLocked(const StandbyState *st, bool auditOk) {
    const bool sleeping = isInSystemSleep(st) || __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u;
    // R7-M4: keep readiness withdrawn while wake DPU layout invalidation is still pending.
    const bool effectiveAuditOk = auditOk && !st->wakeLayoutInvalidatePending;
    const struct sheng_disp_readiness_sync rs = sheng_disp_sync_readiness(
        st->state, sleeping ? 1 : 0, isClocksOffOrPartial(st) ? 1 : 0,
        effectiveAuditOk ? 1u : 0u, st->wantOff ? 1 : 0);
    __atomic_store_n(&gMmioReady, rs.mmio_ready, __ATOMIC_RELEASE);
    __atomic_store_n(&gStandbyWaitNeeded, rs.wait_needed, __ATOMIC_RELEASE);
    const uint32_t wakeState = sheng_disp_wake_state(
        st->state, sleeping ? 1 : 0, st->wantOff ? 1 : 0, rs.mmio_ready, st->workerStarted ? 1 : 0);
    publishWakeSnapshot(st, wakeState);
    publishDisplayQuiescedLocked(st);
    publishExtClockReady(st);
    return rs.mmio_ready != 0u;
}

bool mapRegion(Region &r, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    r.map = mem ? mem->map(kIOMapAnywhere | cache) : nullptr;
    if (mem) mem->release();
    r.va = r.map ? static_cast<uintptr_t>(r.map->getVirtualAddress()) : 0;
    return r.va != 0;
}

uint32_t rd32(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + off);
}

void wr32(uintptr_t base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint64_t elapsedUs(uint64_t startAbs) {
    uint64_t ns = 0;
    const uint64_t now = mach_absolute_time();
    if (now > startAbs) absolutetime_to_nanoseconds(now - startAbs, &ns);
    return ns / 1000ull;
}

// Dedicated 4 KiB low-DRAM page inside the UEFI conventional gap 0xCCF80000..0xD8000000 right above
// AudioProbe's 64 KiB kLowBuffer (0xd0000000..0xd000ffff), reserved in board.toml owned_memory_outside_reserved
// and 1:1 identity-mapped in the MDSS SMMU (dpuEnable l1[3] = 0xc0000000) as well as SMMU bypass.
constexpr uint64_t kLowCmdDmaPa = 0xd0010000ULL;

bool allocateDmaBuffer(StandbyState *st) {
    uint64_t lowPa = kLowCmdDmaPa;
    PE_parse_boot_argn("disp-standby-pa", &lowPa, sizeof lowPa);
    if (lowPa != 0 && sheng_disp_dma_pa_valid(lowPa, 4096u) &&
        mapRegion(st->dmaRegion, lowPa, 4096u, kIOMapWriteCombineCache)) {
        void *va = reinterpret_cast<void *>(st->dmaRegion.va);
        bzero(va, 64u);
        cleanDmaLine(va);
        st->dmaBuf = static_cast<uint32_t *>(va);
        st->dmaPa = lowPa;
        st->audit.dma_pa = static_cast<uint32_t>(lowPa);
        return true;
    }
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        4096u,
        0xffffffffULL & ~UINT64_C(4095));
    if (!desc) return false;
    if (desc->prepare(kIODirectionOut) != kIOReturnSuccess) {
        desc->release();
        return false;
    }
    IOByteCount segLen = 0;
    const addr64_t pa = desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    void *va = desc->getBytesNoCopy();
    if (!va || segLen < 4096u || !sheng_disp_dma_pa_valid(pa, 4096u)) {
        desc->complete(kIODirectionOut);
        desc->release();
        return false;
    }
    bzero(va, 4096u);
    cleanDmaLine(va);
    st->dmaDesc = desc;
    st->dmaBuf = static_cast<uint32_t *>(va);
    st->dmaPa = pa;
    st->audit.dma_pa = static_cast<uint32_t>(pa);
    return true;
}

constexpr uint32_t kExtIrqBits = SHENG_DISP_MDP_IRQ_INTF0_VSYNC | SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN;
constexpr uint32_t kDisplayIrqBits = SHENG_DISP_MDP_IRQ_INTF1_VSYNC | kExtIrqBits;

// The caller holds vblankLock. Drain the shared level interrupt before
// relinquishing the bank. Preserve both clients' requested enable states.
void quiesceIrqsLocked(StandbyState *st) {
    if (st->irqRegsAccessible && !isClocksOffOrPartial(st) && st->extIrqReady) {
        const uintptr_t m = st->mdp.va;
        wr32(m, SHENG_DISP_MDP_INTR_EN, rd32(m, SHENG_DISP_MDP_INTR_EN) & ~kDisplayIrqBits);
        wr32(m, SHENG_DISP_MDP_INTR_CLEAR, kDisplayIrqBits);
    }
    st->irqRegsAccessible = false;
}

void mdssVblankIrq(void *ctx);

// Audits are serialized by st->lock. Do not hold the interrupt lock across SPI attachment.
void auditIrqAccess(StandbyState *st, bool clocked) {
    IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
    const bool accessible = clocked && !isClocksOffOrPartial(st) && !isInSystemSleep(st);
    if (!accessible) {
        // N-M1: drain/mask level IRQ while clocks are still running before withdrawing accessibility.
        if (clocked && st->irqRegsAccessible && !isClocksOffOrPartial(st)) {
            quiesceIrqsLocked(st);
        } else {
            st->irqRegsAccessible = false;
        }
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
        return;
    }
    bool restore = !st->irqRegsAccessible;
    st->irqRegsAccessible = true;
    if (accessible && st->irqRequested && !st->extIrqReady && &armcpu_spi_attach) {
        const uintptr_t m = st->mdp.va;
        wr32(m, SHENG_DISP_MDP_INTR_EN, rd32(m, SHENG_DISP_MDP_INTR_EN) & ~kDisplayIrqBits);
        wr32(m, SHENG_DISP_MDP_INTR_CLEAR, kDisplayIrqBits);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
        const int rc = armcpu_spi_attach(SHENG_DISP_MDSS_GIC_INTID, false, mdssVblankIrq, st, nullptr, nullptr);
        is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        st->extIrqReady = rc == 0;
        restore = st->irqRegsAccessible && !isClocksOffOrPartial(st);
    }
    if (restore && st->extIrqReady && !st->vblankFaulted) {
        uint32_t bits = st->extVblankWanted ? kExtIrqBits : 0u;
        if (st->vblankWanted && !st->vblankSuspended) bits |= SHENG_DISP_MDP_IRQ_INTF1_VSYNC;
        const uintptr_t m = st->mdp.va;
        wr32(m, SHENG_DISP_MDP_INTR_CLEAR, kDisplayIrqBits);
        wr32(m, SHENG_DISP_MDP_INTR_EN, (rd32(m, SHENG_DISP_MDP_INTR_EN) & ~kDisplayIrqBits) | bits);
    }
    IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
}

void sampleAuditLocked(StandbyState *st) {
    if (!st || !st->dispCc.va) return;
    const uint32_t curEpoch = __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE);
    // R7-M2: never read live DISP_CC/MDP/DSI MMIO while an unlocked worker HW op (e.g. re-gating) is active.
    if (isHwOpActive(st) ||
        __atomic_load_n(&st->hwOpCancelled, __ATOMIC_ACQUIRE) ||
        (isInSystemSleep(st) && st->quiesceTimedOut && st->quiesceTimeoutEpoch == curEpoch)) {
        return;
    }
    sheng_disp_standby_audit &a = st->audit;
    const uintptr_t cc = st->dispCc.va;
    a.active_mode = st->mode;
    a.fsm_state = st->state;
    a.clocks_gated = isClocksGated(st) ? 1u : 0u;
    a.clocks_gate_partial = isClocksGatePartial(st) ? 1u : 0u;
    a.mdss_gdsc = rd32(cc, SHENG_DISP_CC_MDSS_GDSC);
    a.ahb = rd32(cc, SHENG_DISP_CC_AHB_CBCR);
    a.non_gdsc_ahb = rd32(cc, SHENG_DISP_CC_NON_GDSC_AHB_CBCR);
    a.rscc_ahb = rd32(cc, SHENG_DISP_CC_RSCC_AHB_CBCR);
    a.mdp = rd32(cc, SHENG_DISP_CC_MDP_CBCR);
    a.mdp_lut = rd32(cc, SHENG_DISP_CC_MDP_LUT_CBCR);
    a.vsync = rd32(cc, SHENG_DISP_CC_VSYNC_CBCR);
    a.pclk[0] = rd32(cc, SHENG_DISP_CC_PCLK0_CBCR);
    a.pclk[1] = rd32(cc, SHENG_DISP_CC_PCLK1_CBCR);
    a.byte_clk[0] = rd32(cc, SHENG_DISP_CC_BYTE0_CBCR);
    a.byte_clk[1] = rd32(cc, SHENG_DISP_CC_BYTE1_CBCR);
    a.byte_intf[0] = rd32(cc, SHENG_DISP_CC_BYTE0_INTF_CBCR);
    a.byte_intf[1] = rd32(cc, SHENG_DISP_CC_BYTE1_INTF_CBCR);
    a.esc[0] = rd32(cc, SHENG_DISP_CC_ESC0_CBCR);
    a.esc[1] = rd32(cc, SHENG_DISP_CC_ESC1_CBCR);
    const bool mmioOk = sheng_disp_mmio_clocks_ready(a.mdss_gdsc, a.ahb) != 0;
    const bool dpuMmioOk = sheng_disp_dpu_mmio_hw_ready(a.mdss_gdsc, a.ahb, a.mdp) != 0;
    // An external-clock audit can run without a subsequent readiness sync.
    // Withdraw stale admission immediately. Only a full sync may reopen it.
    if (!dpuMmioOk) {
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
    }
    setAuditMmioReady(st, dpuMmioOk);
    auditIrqAccess(st, dpuMmioOk);
    // Never touch MDP or DSI registers while Stage 1D has gated branch clocks or during active transitions.
    const bool blocksClocked = mmioOk && !isClocksOffOrPartial(st) &&
                               st->state != SHENG_DISP_STATE_SLEEPING &&
                               st->state != SHENG_DISP_STATE_WAKING &&
                               st->state != SHENG_DISP_STATE_RECOVERY_PENDING &&
                               sheng_disp_cbcr_is_running(a.mdp);
    if (blocksClocked && mmioEnter()) {
        if (st->mdp.va) {
            const uintptr_t mdp = st->mdp.va;
            a.mdp_version = rd32(mdp, 0u);
            const uint32_t intfOff[2] = {SHENG_DISP_INTF1_OFF, SHENG_DISP_INTF2_OFF};
            for (unsigned i = 0; i < 2; ++i) {
                const uint32_t b = intfOff[i];
                a.intf_timing_en[i] = rd32(mdp, b + SHENG_DISP_INTF_TIMING_EN);
                a.intf_status[i] = rd32(mdp, b + SHENG_DISP_INTF_STATUS);
                a.intf_frame_count[i] = rd32(mdp, b + SHENG_DISP_INTF_FRAME_COUNT);
                a.intf_line_count[i] = rd32(mdp, b + SHENG_DISP_INTF_LINE_COUNT);
                a.intf_hsync[i] = rd32(mdp, b + SHENG_DISP_INTF_HSYNC_CTL);
                a.intf_vsync_period[i] = rd32(mdp, b + SHENG_DISP_INTF_VSYNC_PERIOD_F0);
            }
        }
        for (unsigned i = 0; i < 2; ++i) {
            if (!st->dsi[i].va) continue;
            sheng_disp_dsi_audit &d = a.dsi[i];
            const uintptr_t va = st->dsi[i].va;
            d.hw_version = rd32(va, SHENG_DSI_RAW_HW_VERSION);
            d.ctrl = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL));
            d.status0 = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_STATUS0));
            d.vid_cfg0 = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_VID_CFG0));
            d.cmd_dma_ctrl = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CMD_DMA_CTRL));
            d.lane_status = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_LANE_STATUS));
            d.lane_ctrl = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_LANE_CTRL));
            d.clk_ctrl = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CLK_CTRL));
            d.clk_status = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CLK_STATUS));
            d.intr_ctrl = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL));
        }
        mmioExit();
    }
    a.vblank_enabled = st->vblankEnabled && st->extIrqReady ? 1u : 0u;
    a.vblank_armed = __atomic_load_n(&st->vblankWanted, __ATOMIC_RELAXED) ? 1u : 0u;
    a.vblank_suspended = __atomic_load_n(&st->vblankSuspended, __ATOMIC_RELAXED) ? 1u : 0u;
    a.vblank_faulted = __atomic_load_n(&st->vblankFaulted, __ATOMIC_RELAXED) ? 1u : 0u;
    a.vblank_spurious = __atomic_load_n(&st->vblankSpurious, __ATOMIC_RELAXED);
    a.int_underruns[0] = __atomic_load_n(&st->intUnderruns[0], __ATOMIC_RELAXED);
    a.int_underruns[1] = __atomic_load_n(&st->intUnderruns[1], __ATOMIC_RELAXED);
    a.mdp_rcg_cfg = rd32(cc, SHENG_DISP_CC_MDP_RCG_CFG);
    a.pll0_l = rd32(cc, SHENG_DISP_CC_PLL0_L);
    a.pll0_alpha = rd32(cc, SHENG_DISP_CC_PLL0_ALPHA);
    a.vblank_irqs = __atomic_load_n(&st->vblankIrqs, __ATOMIC_RELAXED);
    ++a.samples;
    if (a.stage == 1) a.stage = 2;
}

// Lock-free cancellation check safe with or without st->lock held.
bool hwOpAborted(const StandbyState *st, uint32_t opEpoch) {
    if (!st) return true;
    if (opEpoch == 0u) return true;
    return __atomic_load_n(&st->hwOpCancelled, __ATOMIC_ACQUIRE) ||
           __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE) != opEpoch;
}

bool captureBaselineIfNeeded(StandbyState *st, uint32_t opEpoch) {
    if (hwOpAborted(st, opEpoch)) return false;
    if (st->baselineSaved) return true;
    const uint32_t gdsc = rd32(st->dispCc.va, SHENG_DISP_CC_MDSS_GDSC);
    if (hwOpAborted(st, opEpoch)) return false;
    const uint32_t ahb = rd32(st->dispCc.va, SHENG_DISP_CC_AHB_CBCR);
    if (!sheng_disp_mmio_clocks_ready(gdsc, ahb)) return false;
    uint32_t cbcrMask = 0u;
    for (unsigned idx = 0; idx < SHENG_DISP_CC_GATE_COUNT; ++idx) {
        if (hwOpAborted(st, opEpoch)) return false;
        const uint32_t reg = sheng_disp_cc_gate_reg(idx);
        if (sheng_disp_cbcr_is_running(rd32(st->dispCc.va, reg))) {
            cbcrMask |= (1u << idx);
        }
    }
    if ((cbcrMask & (1u << (SHENG_DISP_CC_GATE_COUNT - 1u))) == 0u) return false; // mdp must be running
    for (unsigned i = 0; i < 2; ++i) {
        if (hwOpAborted(st, opEpoch)) return false;
        const uintptr_t va = st->dsi[i].va;
        const uint32_t ctrl = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL));
        if ((ctrl & (SHENG_DSI_CTRL_ENABLE | SHENG_DSI_CTRL_VID_MODE_EN)) !=
            (SHENG_DSI_CTRL_ENABLE | SHENG_DSI_CTRL_VID_MODE_EN)) {
            return false;
        }
        st->savedDsiCtrl[i] = ctrl;
        if (hwOpAborted(st, opEpoch)) return false;
        st->savedDsiClkCtrl[i] = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CLK_CTRL));
        if (hwOpAborted(st, opEpoch)) return false;
        st->savedDsiCmdDmaCtrl[i] = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CMD_DMA_CTRL));
        if (hwOpAborted(st, opEpoch)) return false;
        st->savedDsiLaneCtrl[i] = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_LANE_CTRL));
    }
    if (hwOpAborted(st, opEpoch)) return false;
    st->savedCbcrMask = cbcrMask;
    st->audit.saved_cbcr_mask = cbcrMask;
    st->baselineSaved = true;
    return true;
}

bool sleepInterruptibleMs(StandbyState *st, uint32_t opEpoch, unsigned totalMs) {
    for (unsigned elapsed = 0; elapsed < totalMs; elapsed += 10u) {
        if (hwOpAborted(st, opEpoch)) return false;
        const unsigned chunk = (totalMs - elapsed) < 10u ? (totalMs - elapsed) : 10u;
        IOSleep(chunk);
    }
    return !hwOpAborted(st, opEpoch);
}

// Record monotonic settling deadline for DCS commands whose panel timing must survive cancellation.
uint32_t dcsSettleMsForTag(uint8_t tag) {
    switch (tag) {
    case SHENG_MIPI_DCS_EXIT_SLEEP_MODE:  return 120u;
    case SHENG_MIPI_DCS_ENTER_SLEEP_MODE: return 120u;
    case SHENG_MIPI_DCS_SET_DISPLAY_OFF:  return 50u;
    case SHENG_MIPI_DCS_SET_DISPLAY_ON:   return 20u;
    default: return 0u;
    }
}

void noteCmdSettleMs(StandbyState *st, uint32_t settleMs) {
    if (!st || settleMs == 0u) return;
    uint64_t deltaAbs = 0;
    nanoseconds_to_absolutetime((uint64_t)settleMs * NSEC_PER_MSEC, &deltaAbs);
    const uint64_t target = mach_absolute_time() + deltaAbs;
    uint64_t cur = __atomic_load_n(&st->nextCmdEarliestAbs, __ATOMIC_ACQUIRE);
    while (target > cur &&
           !__atomic_compare_exchange_n(&st->nextCmdEarliestAbs, &cur, target, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
    }
}

void applyPendingDmaSettle(StandbyState *st) {
    if (!st) return;
    const uint32_t settleMs = __atomic_exchange_n(&st->dmaPendingSettleMs, 0u, __ATOMIC_ACQ_REL);
    if (settleMs != 0u) noteCmdSettleMs(st, settleMs);
}

// Never reuse st->dmaBuf while a previously triggered/cancelled DMA transaction has not retired.
bool reconcileCancelledDma(StandbyState *st, uint32_t opEpoch) {
    if (!__atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&st->dmaInFlight, __ATOMIC_ACQUIRE)) {
        return true;
    }
    uint32_t pending = __atomic_load_n(&st->dmaPendingMask, __ATOMIC_ACQUIRE);
    for (unsigned poll = 0; poll < 200 && pending != 0u; ++poll) {
        if (hwOpAborted(st, opEpoch)) return false;
        for (unsigned i = 0; i < 2; ++i) {
            if ((pending & (1u << i)) == 0u) continue;
            const uint32_t intr = rd32(st->dsi[i].va, sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL));
            if (intr & SHENG_DSI_IRQ_CMD_DMA_DONE) {
                wr32(st->dsi[i].va, sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL),
                     sheng_dsi_intr_clear_word(intr, SHENG_DSI_IRQ_CMD_DMA_DONE));
                pending &= ~(1u << i);
            }
        }
        __atomic_store_n(&st->dmaPendingMask, pending, __ATOMIC_RELEASE);
        if (pending == 0u) break;
        if (poll < 40) IODelay(50);
        else IOSleep(1);
    }
    if (pending != 0u) return false;
    __atomic_store_n(&st->dmaInFlight, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&st->dmaCancelledPending, 0u, __ATOMIC_RELEASE);
    // M3: apply the saved settling deadline of the just-retired cancelled command.
    applyPendingDmaSettle(st);
    return true;
}

bool waitCmdSettle(StandbyState *st, uint32_t opEpoch) {
    const uint64_t earliest = __atomic_load_n(&st->nextCmdEarliestAbs, __ATOMIC_ACQUIRE);
    for (;;) {
        if (hwOpAborted(st, opEpoch)) return false;
        const uint64_t now = mach_absolute_time();
        if (now >= earliest) return true;
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(earliest - now, &ns);
        const uint64_t remMs = (ns + NSEC_PER_MSEC - 1ull) / NSEC_PER_MSEC;
        const unsigned chunk = remMs > 10ull ? 10u : (remMs == 0ull ? 1u : static_cast<unsigned>(remMs));
        IOSleep(chunk);
    }
}

// Sends one packet already in the MSM command DMA format (dsi_cmd_dma_add: a 4-byte header, a long packet's payload padded to a
// multiple of 4) in LP mode to both DSI1 (slave) and DSI0 (master), matching msm_dsi_manager_cmd_xfer_trigger() on SM8550 DSI 6G
// v2.7. tag names the packet in the audit (the DCS code of a short write).
bool sendDualDsiPacket(StandbyState *st, const uint8_t *packet, uint32_t bytes, bool inVideoMode, uint8_t tag, uint32_t opEpoch) {
    if (hwOpAborted(st, opEpoch)) return false;
    if (!st->dmaBuf || !st->dmaPa || !bytes || (bytes & 3u) || bytes > 1024u) return false;
    if (__atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) != 0u) return false;
    if (!reconcileCancelledDma(st, opEpoch)) return false;
    if (!waitCmdSettle(st, opEpoch)) return false;
    const uint64_t t0 = mach_absolute_time();
    const uint8_t dcsCmd = tag;

    // 1. Copy the packet into the DMA page and clean it to PoC DRAM, one 64-byte line at a time.
    memcpy(st->dmaBuf, packet, bytes);
    for (uint32_t line = 0; line < bytes; line += 64u) cleanDmaLine(reinterpret_cast<const uint8_t *>(st->dmaBuf) + line);

    // 2. Ensure LP + FROM_FRAME_BUFFER + CMD_MODE_EN + ENABLE on both links; clear stale CMD_DMA_DONE.
    for (unsigned i = 0; i < 2; ++i) {
        if (hwOpAborted(st, opEpoch)) return false;
        const uintptr_t va = st->dsi[i].va;
        const uint32_t dmaCtl = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CMD_DMA_CTRL));
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CMD_DMA_CTRL),
             (dmaCtl & ~SHENG_DSI_CMD_DMA_BROADCAST_EN) |
             SHENG_DSI_CMD_DMA_FROM_FB | SHENG_DSI_CMD_DMA_LOW_POWER);
        const uint32_t ctrl = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL));
        const uint32_t wantCtrl = inVideoMode
            ? (ctrl | SHENG_DSI_CTRL_ENABLE | SHENG_DSI_CTRL_CMD_MODE_EN)
            : sheng_dsi_ctrl_for_lp_cmd(st->savedDsiCtrl[i]);
        if (ctrl != wantCtrl) {
            wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL), wantCtrl);
        }
        const uint32_t intr = rd32(va, sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL));
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL),
             sheng_dsi_intr_clear_word(intr, SHENG_DSI_IRQ_CMD_DMA_DONE | SHENG_DSI_IRQ_VIDEO_DONE));
    }

    // 3. In video mode, sync to EOF (VIDEO_DONE) so the LP packet launches cleanly inside BLLP.
    if (inVideoMode && (rd32(st->dsi[0].va, sheng_dsi_reg_off(SHENG_DSI_XML_STATUS0)) & SHENG_DSI_STATUS0_VID_BUSY)) {
        for (unsigned wait = 0; wait < 200; ++wait) {
            if (hwOpAborted(st, opEpoch)) return false;
            if (rd32(st->dsi[0].va, sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL)) & SHENG_DSI_IRQ_VIDEO_DONE) {
                break;
            }
            IODelay(100);
        }
    }
    if (hwOpAborted(st, opEpoch)) return false;

    // 4. Commit slave (DSI1) first, then master (DSI0), matching msm_dsi_manager_cmd_xfer_trigger().
    const uint32_t pa32 = static_cast<uint32_t>(st->dmaPa);
    __atomic_store_n(&st->dmaPendingSettleMs, dcsSettleMsForTag(dcsCmd), __ATOMIC_RELEASE);
    __atomic_store_n(&st->dmaPendingMask, 0x3u, __ATOMIC_RELEASE);
    __atomic_store_n(&st->dmaInFlight, 1u, __ATOMIC_RELEASE);
    for (int i = 1; i >= 0; --i) {
        const uintptr_t va = st->dsi[i].va;
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_DMA_BASE), pa32);
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_DMA_LEN), bytes);
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_TRIG_DMA), 1u);
    }

    // 5. Poll CMD_DMA_DONE on both links (up to 100 ms; typical < 10 ms in BLLP or < 1 ms in CMD mode).
    bool done[2] = {false, false};
    uint32_t pending = 0x3u;
    for (unsigned poll = 0; poll < 2000 && !(done[0] && done[1]); ++poll) {
        if (hwOpAborted(st, opEpoch)) {
            __atomic_store_n(&st->dmaPendingMask, pending, __ATOMIC_RELEASE);
            __atomic_store_n(&st->dmaCancelledPending, 1u, __ATOMIC_RELEASE);
            return false;
        }
        for (unsigned i = 0; i < 2; ++i) {
            if (done[i]) continue;
            const uint32_t intr = rd32(st->dsi[i].va, sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL));
            if (intr & SHENG_DSI_IRQ_CMD_DMA_DONE) {
                wr32(st->dsi[i].va, sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL),
                     sheng_dsi_intr_clear_word(intr, SHENG_DSI_IRQ_CMD_DMA_DONE));
                done[i] = true;
                pending &= ~(1u << i);
                __atomic_store_n(&st->dmaPendingMask, pending, __ATOMIC_RELEASE);
            }
        }
        if (done[0] && done[1]) break;
        if (poll < 40) IODelay(50);
        else IOSleep(1);
    }

    const uint64_t us = elapsedUs(t0);
    st->audit.last_dcs_us = us > 0xffffffffu ? 0xffffffffu : static_cast<uint32_t>(us);
    if (done[0] && done[1]) {
        __atomic_store_n(&st->dmaPendingMask, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&st->dmaInFlight, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&st->dmaCancelledPending, 0u, __ATOMIC_RELEASE);
        applyPendingDmaSettle(st);
        ++st->audit.dcs_tx_ok;
        return true;
    }
    __atomic_store_n(&st->dmaPendingMask, pending, __ATOMIC_RELEASE);
    __atomic_store_n(&st->dmaCancelledPending, 1u, __ATOMIC_RELEASE);
    ++st->audit.dcs_tx_fail;
    st->audit.last_err = -(int32_t)(0x100 + dcsCmd + (done[0] ? 0 : 0x1000) + (done[1] ? 0 : 0x2000));
    IOLog("sheng disp standby: DCS 0x%02x timeout (vid=%u dsi0=%u dsi1=%u %llu us)\n",
          dcsCmd, inVideoMode ? 1u : 0u, done[0] ? 1u : 0u, done[1] ? 1u : 0u, us);
    return false;
}

// One 4-byte MIPI DCS short write (0 params).
bool sendDualDsiDcsShort(StandbyState *st, uint8_t dcsCmd, bool inVideoMode, uint32_t opEpoch) {
    const uint32_t word = sheng_dsi_pack_dcs_short_u32(0u, dcsCmd, 0, 0u, 1);
    uint8_t packet[4];
    memcpy(packet, &word, sizeof packet);
    return sendDualDsiPacket(st, packet, sizeof packet, inVideoMode, dcsCmd, opEpoch);
}

// ShengPanelPower.cpp's sender and abort hook for cold power-up / bias-off:
// abort immediately when hwOpAborted() trips so GPIO delays and packet loops halt promptly.
int panelAborted(void *ctx) {
    const StandbyState *st = static_cast<const StandbyState *>(ctx);
    const uint32_t opEpoch = st ? __atomic_load_n(&st->hwOpEpoch, __ATOMIC_ACQUIRE) : 0u;
    return hwOpAborted(st, opEpoch) ? 1 : 0;
}

int panelSend(void *ctx, const uint8_t *packet, uint32_t bytes) {
    StandbyState *st = static_cast<StandbyState *>(ctx);
    const uint32_t opEpoch = st ? __atomic_load_n(&st->hwOpEpoch, __ATOMIC_ACQUIRE) : 0u;
    if (hwOpAborted(st, opEpoch)) return -1;
    return sendDualDsiPacket(st, packet, bytes, false, packet[2] & 0x3fu, opEpoch) ? 0 : -1;
}

void dsiSwReset(StandbyState *st, unsigned i, uint32_t opEpoch) {
    if (hwOpAborted(st, opEpoch)) return;
    const uintptr_t va = st->dsi[i].va;
    const uint32_t clkCtl = st->savedDsiClkCtrl[i] ? st->savedDsiClkCtrl[i] : SHENG_DSI_CLK_CTRL_ENABLE_CLKS;
    wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CLK_CTRL), clkCtl);
    __atomic_or_fetch(&st->dsiResetPendingMask, 1u << i, __ATOMIC_ACQ_REL);
    wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_RESET), 1u);
    if (!sleepInterruptibleMs(st, opEpoch, 5u)) return;
    wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_RESET), 0u);
    __atomic_and_fetch(&st->dsiResetPendingMask, ~(1u << i), __ATOMIC_ACQ_REL);
    const uint32_t rem = __atomic_and_fetch(&st->dmaPendingMask, ~(1u << i), __ATOMIC_ACQ_REL);
    if (rem == 0u) {
        __atomic_store_n(&st->dmaInFlight, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&st->dmaCancelledPending, 0u, __ATOMIC_RELEASE);
        // M3: conservatively honor settling window if an in-flight DCS command was retired by reset.
        applyPendingDmaSettle(st);
    }
}

bool completePendingDsiResets(StandbyState *st, uint32_t opEpoch) {
    const uint32_t pending = __atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE);
    if (pending == 0u) return true;
    for (unsigned i = 0; i < 2; ++i) {
        if ((pending & (1u << i)) == 0u) continue;
        dsiSwReset(st, i, opEpoch);
        if (hwOpAborted(st, opEpoch)) return false;
    }
    return __atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) == 0u;
}

bool gateDispCcClocks(StandbyState *st, uint32_t opEpoch) {
    if (hwOpAborted(st, opEpoch)) return false;
    if (!st->baselineSaved || st->savedCbcrMask == 0u) return false;
    if (__atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) != 0u) return false;
    if (isScanoutActive(st) || !isPanelQuiesced(st) || !st->vblankLock) return false;
    // Drain any IRQ register accesses before disabling the first branch clock.
    // Publish clocksGatePartial=true and gClocksGating=1 (NOT clocksGated=true!) until every
    // active MMIO reader drains and every selected branch confirms CLK_OFF.
    {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        if (st->extClockReserved || hwOpAborted(st, opEpoch)) {
            IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
            return false;
        }
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gExtClockReady, 0u, __ATOMIC_RELEASE);
        publishWakeSnapshotLocked(SHENG_DISP_WAKE_CANCEL);
        quiesceIrqsLocked(st);
        setClockGateState(st, false, true);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    }
    // Unlocked 50 ms drain (5000 x 10 us) for in-flight external MMIO readers (GopFramebuffer,
    // ShengDpu9Backend) to retire before clearing any DISP_CC CBCR. Never hold vblankLock here.
    bool drained = false;
    bool drainAborted = false;
    for (unsigned wait = 0; wait < 5000u; ++wait) {
        if (hwOpAborted(st, opEpoch)) {
            drainAborted = true;
            break;
        }
        if (__atomic_load_n(&gMmioUsers, __ATOMIC_SEQ_CST) == 0u) {
            drained = true;
            break;
        }
        IODelay(10);
    }
    if (!drained && !drainAborted && !hwOpAborted(st, opEpoch) &&
        __atomic_load_n(&gMmioUsers, __ATOMIC_SEQ_CST) == 0u) {
        drained = true;
    }
    if (!drained) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        setClockGateState(st, false, false);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
        if (!drainAborted && !hwOpAborted(st, opEpoch)) {
            ++st->audit.clk_fail;
            st->audit.last_err = -0x3ff;
            IOLog("sheng disp standby: DISP_CC gate aborted, mmioUsers=%u still active\n",
                  __atomic_load_n(&gMmioUsers, __ATOMIC_ACQUIRE));
        }
        return false;
    }
    const uintptr_t cc = st->dispCc.va;
    unsigned gatedCount = 0;
    for (unsigned idx = 0; idx < SHENG_DISP_CC_GATE_COUNT; ++idx) {
        if (hwOpAborted(st, opEpoch)) {
            if (gatedCount == 0u) {
                const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
                setClockGateState(st, false, false);
                IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
            }
            return false;
        }
        if ((st->savedCbcrMask & (1u << idx)) == 0u) continue;
        const uint32_t reg = sheng_disp_cc_gate_reg(idx);
        wr32(cc, reg, rd32(cc, reg) & ~SHENG_DISP_CC_CBCR_ENABLE);
        bool off = false;
        uint32_t curVal = 0u;
        for (unsigned poll = 0; poll < 500; ++poll) {
            if (hwOpAborted(st, opEpoch)) return false;
            curVal = rd32(cc, reg);
            if (curVal & SHENG_DISP_CC_CBCR_CLK_OFF) { off = true; break; }
            IODelay(10);
        }
        if (!off && hwOpAborted(st, opEpoch)) return false;
        if (!off) {
            ++st->audit.clk_fail;
            st->audit.last_err = -(int32_t)(0x300 + idx);
            IOLog("sheng disp standby: DISP_CC CBCR gate failed idx=%u reg=0x%x val=0x%x\n", idx, reg, curVal);
            // Roll back already-gated branches immediately in reverse order and verify each branch resumed.
            bool rollbackOk = true;
            for (int r = (int)idx; r >= 0; --r) {
                if (hwOpAborted(st, opEpoch)) { rollbackOk = false; break; }
                if ((st->savedCbcrMask & (1u << (unsigned)r)) == 0u) continue;
                const uint32_t rreg = sheng_disp_cc_gate_reg((unsigned)r);
                wr32(cc, rreg, rd32(cc, rreg) | SHENG_DISP_CC_CBCR_ENABLE);
                bool branchAborted = false;
                bool branchRunning = false;
                for (unsigned p = 0; p < 500; ++p) {
                    if (hwOpAborted(st, opEpoch)) { branchAborted = true; rollbackOk = false; break; }
                    if (sheng_disp_cbcr_is_running(rd32(cc, rreg))) { branchRunning = true; break; }
                    IODelay(20);
                }
                if (branchAborted) break;
                if (!branchRunning) rollbackOk = false;
            }
            if (rollbackOk) {
                IODelay(100);
                // A revoked restore leaves the physical barrier closed until
                // the next authorized operation verifies all branches again.
                if (hwOpAborted(st, opEpoch)) rollbackOk = false;
            }
            if (st->vblankLock) {
                const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
                setClockGateState(st, false, !rollbackOk);
                IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
            } else {
                setClockGateState(st, false, !rollbackOk);
            }
            return false;
        }
        ++gatedCount;
    }
    if (gatedCount == 0u) {
        if (st->vblankLock) {
            const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
            setClockGateState(st, false, false);
            IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
        } else {
            setClockGateState(st, false, false);
        }
        return false;
    }
    if (st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        setClockGateState(st, true, false);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    } else {
        setClockGateState(st, true, false);
    }
    st->audit.clk_gates += gatedCount;
    return true;
}

bool ungateDispCcClocks(StandbyState *st, uint32_t opEpoch) {
    if (!isClocksGated(st) && !isClocksGatePartial(st) &&
        __atomic_load_n(&gClocksGating, __ATOMIC_ACQUIRE) == 0u) return true;
    if (hwOpAborted(st, opEpoch)) return false;
    const uintptr_t cc = st->dispCc.va;
    const uint32_t gdsc = rd32(cc, SHENG_DISP_CC_MDSS_GDSC);
    if (hwOpAborted(st, opEpoch)) return false;
    const uint32_t ahb = rd32(cc, SHENG_DISP_CC_AHB_CBCR);
    if (hwOpAborted(st, opEpoch)) return false;
    if (!sheng_disp_mmio_clocks_ready(gdsc, ahb)) {
        ++st->audit.clk_fail;
        st->audit.last_err = -0x4ff;
        IOLog("sheng disp standby: DISP_CC MMIO clocks not ready on wake gdsc=0x%x ahb=0x%x\n", gdsc, ahb);
        return false;
    }
    bool allOk = true;
    unsigned ungatedCount = 0;
    for (unsigned step = 0; step < SHENG_DISP_CC_GATE_COUNT; ++step) {
        if (hwOpAborted(st, opEpoch)) {
            allOk = false;
            break;
        }
        const unsigned origIdx = (SHENG_DISP_CC_GATE_COUNT - 1u) - step;
        if ((st->savedCbcrMask & (1u << origIdx)) == 0u) continue;
        const uint32_t reg = sheng_disp_cc_ungate_reg(step);
        wr32(cc, reg, rd32(cc, reg) | SHENG_DISP_CC_CBCR_ENABLE);
        bool on = false;
        bool aborted = false;
        uint32_t curVal = 0u;
        for (unsigned poll = 0; poll < 1000; ++poll) {
            if (hwOpAborted(st, opEpoch)) { aborted = true; allOk = false; break; }
            curVal = rd32(cc, reg);
            if (sheng_disp_cbcr_is_running(curVal)) { on = true; break; }
            IODelay(20);
        }
        if (!aborted && hwOpAborted(st, opEpoch)) {
            aborted = true;
            allOk = false;
        }
        if (aborted) break;
        if (!on) {
            allOk = false;
            ++st->audit.clk_fail;
            st->audit.last_err = -(int32_t)(0x400 + origIdx);
            IOLog("sheng disp standby: DISP_CC CBCR ungate failed idx=%u reg=0x%x val=0x%x\n", origIdx, reg, curVal);
        } else {
            ++ungatedCount;
        }
    }
    if (allOk) {
        IODelay(100);
        if (hwOpAborted(st, opEpoch)) allOk = false;
    }
    if (st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        setClockGateState(st, false, !allOk);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    } else {
        setClockGateState(st, false, !allOk);
    }
    if (allOk) st->audit.clk_ungates += ungatedCount;
    return allOk;
}

void mdpIntrMaskClearLocked(StandbyState *st, uint32_t maskBits) {
    if (!st || !st->mdp.va || isClocksOffOrPartial(st)) return;
    wr32(st->mdp.va, SHENG_DISP_MDP_INTR_EN, rd32(st->mdp.va, SHENG_DISP_MDP_INTR_EN) & ~maskBits);
}

// The status bits latch without the interrupt being enabled, so the panel's vblank reads them: at most one count for each frame,
// and nothing to storm when every frame runs dry.
void countIntUnderruns(StandbyState *st, uint32_t mdpSt) {
    const uint32_t which = sheng_disp_int_underruns(mdpSt);
    if (which == 0u) return;
    wr32(st->mdp.va, SHENG_DISP_MDP_INTR_CLEAR,
         mdpSt & (SHENG_DISP_MDP_IRQ_INTF1_UNDERRUN | SHENG_DISP_MDP_IRQ_INTF2_UNDERRUN));
    if (which & 1u) __atomic_fetch_add(&st->intUnderruns[0], 1u, __ATOMIC_RELAXED);
    if (which & 2u) __atomic_fetch_add(&st->intUnderruns[1], 1u, __ATOMIC_RELAXED);
}

struct VblankDelivery {
    void (*panel)(void *);
    void *panelCtx;
    void (*external)(uint64_t, uint64_t, void *);
    void *externalCtx;
    uint64_t absolute;
    uint64_t continuous;
};

void captureVblankLocked(StandbyState *st, VblankDelivery &delivery) {
    if (!st->extIrqReady || !st->mdss.va || !st->mdp.va || isClocksOffOrPartial(st) || !st->irqRegsAccessible ||
        __atomic_load_n(&st->vblankFaulted, __ATOMIC_ACQUIRE) != 0u) return;
    const bool intSusp = __atomic_load_n(&st->vblankSuspended, __ATOMIC_ACQUIRE) != 0u;
    const bool extOn = __atomic_load_n(&st->extVblankWanted, __ATOMIC_ACQUIRE) != 0u;
    if (intSusp && !extOn) return;

    const uint32_t mdssSt = rd32(st->mdss.va, SHENG_DISP_MDSS_HW_INTR_STATUS);
    const uint32_t mdpSt = (mdssSt & SHENG_DISP_MDSS_INTR_MDP) ? rd32(st->mdp.va, SHENG_DISP_MDP_INTR_STATUS) : 0u;
    bool handled = false;
    if (!intSusp && (mdpSt & SHENG_DISP_MDP_IRQ_INTF1_VSYNC) != 0u) {
        wr32(st->mdp.va, SHENG_DISP_MDP_INTR_CLEAR, SHENG_DISP_MDP_IRQ_INTF1_VSYNC);
        countIntUnderruns(st, mdpSt);
        if (sheng_display_standby_mmio_ready()) {
            __atomic_store_n(&st->lastVblankAbs, mach_absolute_time(), __ATOMIC_RELEASE);
            __atomic_fetch_add(&st->vblankIrqs, 1ull, __ATOMIC_RELAXED);
            delivery.panel = st->vblankCb;
            delivery.panelCtx = st->vblankCtx;
        }
        handled = true;
    }
    if (extOn && (mdpSt & SHENG_DISP_MDP_IRQ_INTF0_VSYNC) != 0u) {
        wr32(st->mdp.va, SHENG_DISP_MDP_INTR_CLEAR, SHENG_DISP_MDP_IRQ_INTF0_VSYNC);
        delivery.absolute = mach_absolute_time();
        delivery.continuous = mach_continuous_time();
        __atomic_store_n(&st->lastExtVblankAbs, delivery.absolute, __ATOMIC_RELEASE);
        __atomic_fetch_add(&st->extVblankCount, 1u, __ATOMIC_RELAXED);
        delivery.external = st->extVblankCb;
        delivery.externalCtx = st->extVblankCtx;
        if (delivery.external) __atomic_fetch_add(&st->extVblankInFlight, 1u, __ATOMIC_RELAXED);
        handled = true;
    }
    if (extOn && (mdpSt & SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN) != 0u) {
        wr32(st->mdp.va, SHENG_DISP_MDP_INTR_CLEAR, SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN);
        if (__atomic_fetch_add(&st->extUnderrunCount, 1u, __ATOMIC_RELAXED) >= 64u) {
            mdpIntrMaskClearLocked(st, SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN);
        }
        handled = true;
    }
    if (!handled && __atomic_fetch_add(&st->vblankSpurious, 1u, __ATOMIC_RELAXED) > 50000u) {
        __atomic_store_n(&st->vblankFaulted, 1u, __ATOMIC_RELEASE);
        mdpIntrMaskClearLocked(st, kDisplayIrqBits);
    }
}

void mdssVblankIrq(void *ctx) {
    auto *st = static_cast<StandbyState *>(ctx);
    if (!st || !st->vblankLock) return;
    VblankDelivery delivery{};
    const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
    captureVblankLocked(st, delivery);
    IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);

    // Either callback may rearm interrupts or trigger clock gating.
    if (delivery.panel) delivery.panel(delivery.panelCtx);
    if (delivery.external) {
        delivery.external(delivery.absolute, delivery.continuous, delivery.externalCtx);
        __atomic_fetch_sub(&st->extVblankInFlight, 1u, __ATOMIC_RELEASE);
    }
}

void vblankApplyHwLocked(StandbyState *st, bool enable) {
    if (!st || !st->extIrqReady || !st->vblankEnabled || !st->mdp.va || !st->irqRegsAccessible || isClocksOffOrPartial(st)) return;
    if (__atomic_load_n(&st->vblankFaulted, __ATOMIC_ACQUIRE) != 0u) return;
    const uint32_t cur = rd32(st->mdp.va, SHENG_DISP_MDP_INTR_EN);
    if (enable) {
        wr32(st->mdp.va, SHENG_DISP_MDP_INTR_CLEAR, SHENG_DISP_MDP_IRQ_INTF1_VSYNC);
        wr32(st->mdp.va, SHENG_DISP_MDP_INTR_EN, cur | SHENG_DISP_MDP_IRQ_INTF1_VSYNC);
    } else {
        wr32(st->mdp.va, SHENG_DISP_MDP_INTR_EN, cur & ~SHENG_DISP_MDP_IRQ_INTF1_VSYNC);
        wr32(st->mdp.va, SHENG_DISP_MDP_INTR_CLEAR, SHENG_DISP_MDP_IRQ_INTF1_VSYNC);
    }
}

void vblankSuspend(StandbyState *st) {
    if (!st || !st->vblankEnabled) return;
    if (st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        __atomic_store_n(&st->vblankSuspended, 1u, __ATOMIC_RELEASE);
        if (!isClocksOffOrPartial(st) && st->mdp.va) vblankApplyHwLocked(st, false);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    } else {
        __atomic_store_n(&st->vblankSuspended, 1u, __ATOMIC_RELEASE);
        if (!isClocksOffOrPartial(st) && st->mdp.va) vblankApplyHwLocked(st, false);
    }
}

void vblankResume(StandbyState *st) {
    if (!st || !st->vblankEnabled) return;
    if (st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        __atomic_store_n(&st->vblankSuspended, 0u, __ATOMIC_RELEASE);
        if (!isClocksOffOrPartial(st) && st->mdp.va && __atomic_load_n(&st->vblankWanted, __ATOMIC_ACQUIRE) != 0u) {
            vblankApplyHwLocked(st, true);
        }
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    } else {
        __atomic_store_n(&st->vblankSuspended, 0u, __ATOMIC_RELEASE);
        if (!isClocksOffOrPartial(st) && st->mdp.va && __atomic_load_n(&st->vblankWanted, __ATOMIC_ACQUIRE) != 0u) {
            vblankApplyHwLocked(st, true);
        }
    }
}

void restoreDsiVideoRegs(StandbyState *st, uint32_t opEpoch) {
    if (!st || !st->baselineSaved || hwOpAborted(st, opEpoch)) return;
    for (unsigned i = 0; i < 2; ++i) {
        if (hwOpAborted(st, opEpoch)) return;
        if (!st->dsi[i].va) continue;
        wr32(st->dsi[i].va, sheng_dsi_reg_off(SHENG_DSI_XML_CMD_DMA_CTRL), st->savedDsiCmdDmaCtrl[i]);
        wr32(st->dsi[i].va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL), st->savedDsiCtrl[i]);
    }
}

void setupDsiLpCmd(StandbyState *st, uint32_t opEpoch) {
    if (!st || hwOpAborted(st, opEpoch)) return;
    if (__atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) != 0u) return;
    for (unsigned i = 0; i < 2; ++i) {
        if (hwOpAborted(st, opEpoch)) return;
        const uintptr_t va = st->dsi[i].va;
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CLK_CTRL),
             st->savedDsiClkCtrl[i] ? st->savedDsiClkCtrl[i] : SHENG_DSI_CLK_CTRL_ENABLE_CLKS);
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_LANE_CTRL), st->savedDsiLaneCtrl[i]);
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CMD_DMA_CTRL),
             (st->savedDsiCmdDmaCtrl[i] & ~SHENG_DSI_CMD_DMA_BROADCAST_EN) |
             SHENG_DSI_CMD_DMA_FROM_FB | SHENG_DSI_CMD_DMA_LOW_POWER);
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL),
             sheng_dsi_ctrl_for_lp_cmd(st->savedDsiCtrl[i]));
    }
    IODelay(200);
}
// Only a successful poll of both timing engines can publish a stopped pipeline.
bool stopScanout(StandbyState *st, unsigned timeoutMs, int32_t error, uint32_t opEpoch) {
    if (hwOpAborted(st, opEpoch)) return false;
    wr32(st->mdp.va, SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_TIMING_EN, 0u);
    wr32(st->mdp.va, SHENG_DISP_INTF2_OFF + SHENG_DISP_INTF_TIMING_EN, 0u);
    for (unsigned ms = 0; ms < timeoutMs; ++ms) {
        if (hwOpAborted(st, opEpoch)) return false;
        const uint32_t s1 = rd32(st->mdp.va, SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_STATUS);
        const uint32_t s2 = rd32(st->mdp.va, SHENG_DISP_INTF2_OFF + SHENG_DISP_INTF_STATUS);
        if (((s1 | s2) & SHENG_DISP_INTF_STATUS_ACTIVE) == 0u) {
            setScanoutActive(st, false);
            return true;
        }
        IOSleep(1);
    }
    ++st->audit.intf_stop_fail;
    st->audit.last_err = error;
    return false;
}

bool recoveryClocksReady(StandbyState *st, uint32_t opEpoch) {
    if (hwOpAborted(st, opEpoch)) return false;
    const uint32_t gdsc = rd32(st->dispCc.va, SHENG_DISP_CC_MDSS_GDSC);
    if (hwOpAborted(st, opEpoch)) return false;
    const uint32_t ahb = rd32(st->dispCc.va, SHENG_DISP_CC_AHB_CBCR);
    if (hwOpAborted(st, opEpoch)) return false;
    const uint32_t mdp = rd32(st->dispCc.va, SHENG_DISP_CC_MDP_CBCR);
    return !hwOpAborted(st, opEpoch) && sheng_disp_dpu_mmio_hw_ready(gdsc, ahb, mdp);
}

bool prepareRecovery(StandbyState *st, uint32_t opEpoch) {
    if (hwOpAborted(st, opEpoch)) return false;
    // 1. Stage 1D wake: ungate DISP_CC branch clocks in reverse order if gated.
    //    If ungating fails, stop immediately before touching DSI or MDP INTF registers.
    if (!ungateDispCcClocks(st, opEpoch)) {
        return false;
    }
    // 1b. Re-verify DISP_CC hardware readiness (GDSC + AHB + MDP CBCR) before touching DSI/MDP,
    //     even when software clocksGated==false (e.g. retry after a prior failed hardware audit).
    if (!recoveryClocksReady(st, opEpoch)) {
        if (hwOpAborted(st, opEpoch)) return false;
        ++st->audit.clk_fail;
        st->audit.last_err = -24;
        return false;
    }

    // M2: complete any DSI SW reset interrupted mid-pulse under the previous epoch
    // once DISP_CC clocks are verified ready, before stopping scanout or issuing LP/DMA commands.
    if (!completePendingDsiResets(st, opEpoch)) return false;

    // A fault reset or failed INTF rollback can leave video running.
    if (isScanoutActive(st)) {
        vblankSuspend(st);
        if (!stopScanout(st, 40u, -25, opEpoch)) return false;
    }
    return true;
}

// Both early DCS failures and failed video restarts use this same rollback.
// An earlier stop remains valid until the worker requests timing enable again.
bool rollbackExit(StandbyState *st, uint32_t opEpoch) {
    if (hwOpAborted(st, opEpoch)) return false;
    const bool intfStopped = !isScanoutActive(st) || stopScanout(st, 40u, -25, opEpoch);
    if (hwOpAborted(st, opEpoch)) return false;
    if (!intfStopped) {
        setPanelQuiesced(st, false);
        return false;
    }
    setupDsiLpCmd(st, opEpoch);
    if (hwOpAborted(st, opEpoch)) return false;
    const bool offOk = sendDualDsiDcsShort(st, SHENG_MIPI_DCS_SET_DISPLAY_OFF, false, opEpoch);
    if (!sleepInterruptibleMs(st, opEpoch, 50u)) return false;
    const bool slpOk = sendDualDsiDcsShort(st, SHENG_MIPI_DCS_ENTER_SLEEP_MODE, false, opEpoch);
    if (!sleepInterruptibleMs(st, opEpoch, 120u)) return false;
    const bool panelQuiescedOk = offOk && slpOk;
    if (hwOpAborted(st, opEpoch)) return false;
    for (unsigned i = 0; i < 2; ++i) {
        wr32(st->dsi[i].va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL),
             sheng_dsi_ctrl_paused(st->savedDsiCtrl[i]));
    }
    dsiSwReset(st, 0u, opEpoch);
    dsiSwReset(st, 1u, opEpoch);
    if (hwOpAborted(st, opEpoch)) return false;
    setPanelQuiesced(st, panelQuiescedOk);
    return sheng_disp_exit_rollback_confirmed(intfStopped, panelQuiescedOk) != 0;
}

// Only the two short bias-off delays run under st->lock. A partial wake
// can leave DSI paused, so recovery uses LP commands after a verified stop.
bool executeEnterStandby(StandbyState *st, bool recovering, bool gateClocks, bool forSystemSleep,
                         uint32_t opEpoch = 0u, bool *abortedOut = nullptr, bool *needsRecoveryOut = nullptr) {
    if (abortedOut) *abortedOut = false;
    if (needsRecoveryOut) *needsRecoveryOut = false;
    auto checkAbort = [&]() -> bool {
        if (!hwOpAborted(st, opEpoch)) return false;
        if (abortedOut) *abortedOut = true;
        return true;
    };
    if (checkAbort()) return false;
    bool aborted = false;
    if (recovering) {
        if (!st->baselineSaved || st->savedCbcrMask == 0u) {
            st->audit.last_err = -26;
            return false;
        }
        if (!prepareRecovery(st, opEpoch) || checkAbort() || !rollbackExit(st, opEpoch)) {
            if (checkAbort()) return false;
            return false;
        }
    } else {
        if (!captureBaselineIfNeeded(st, opEpoch)) {
            if (checkAbort()) return false;
            st->audit.last_err = -20;
            return false;
        }
        if (checkAbort()) return false;
        vblankSuspend(st);

        // 1. Send Dual-DSI LP DCS 0x28 (DISPLAY_OFF) in BLLP -> 50 ms (interruptible chunks).
        if (!sendDualDsiDcsShort(st, SHENG_MIPI_DCS_SET_DISPLAY_OFF, true, opEpoch)) {
            if (checkAbort()) return false;
            if (__atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE) != 0u && needsRecoveryOut) {
                *needsRecoveryOut = true;
            }
            restoreDsiVideoRegs(st, opEpoch);
            vblankResume(st);
            return false;
        }
        if (!sleepInterruptibleMs(st, opEpoch, 50u)) {
            aborted = true;
            if (abortedOut) *abortedOut = true;
        }

        if (!aborted && checkAbort()) {
            aborted = true;
        }
        if (!aborted) {
            // 2. Send Dual-DSI LP DCS 0x10 (SLEEP_IN) in BLLP -> 120 ms (interruptible chunks).
            if (!sendDualDsiDcsShort(st, SHENG_MIPI_DCS_ENTER_SLEEP_MODE, true, opEpoch)) {
                if (checkAbort()) return false;
                // R7-M3: DISPLAY_OFF already landed and SLEEP_IN DMA may still complete on hardware.
                // Never publish AWAKE without a verified full wake (SLEEP_OUT + DISPLAY_ON).
                if (needsRecoveryOut) *needsRecoveryOut = true;
                if (__atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE) == 0u) {
                    (void)sendDualDsiDcsShort(st, SHENG_MIPI_DCS_SET_DISPLAY_ON, true, opEpoch);
                    if (checkAbort()) return false;
                }
                restoreDsiVideoRegs(st, opEpoch);
                vblankResume(st);
                return false;
            }
            if (!sleepInterruptibleMs(st, opEpoch, 120u)) {
                aborted = true;
                if (abortedOut) *abortedOut = true;
            }
        }

        if (!aborted && checkAbort()) {
            aborted = true;
        }
        if (!aborted) {
            // 3. Stop DPU INTF_1 & INTF_2 timing engines and wait for frame end (INTF_STATUS bit 0 == 0).
            if (!stopScanout(st, 35u, -21, opEpoch)) {
                if (checkAbort()) {
                    aborted = true;
                } else {
                    // Restore INTF & wake panel cleanly.
                    wr32(st->mdp.va, SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_TIMING_EN, 1u);
                    wr32(st->mdp.va, SHENG_DISP_INTF2_OFF + SHENG_DISP_INTF_TIMING_EN, 1u);
                    const bool wakeOk = sendDualDsiDcsShort(st, SHENG_MIPI_DCS_EXIT_SLEEP_MODE, true, opEpoch) &&
                                        sleepInterruptibleMs(st, opEpoch, 120u) &&
                                        !checkAbort() &&
                                        sendDualDsiDcsShort(st, SHENG_MIPI_DCS_SET_DISPLAY_ON, true, opEpoch);
                    if (!wakeOk && !checkAbort() && needsRecoveryOut) {
                        *needsRecoveryOut = true;
                    }
                    if (!checkAbort()) {
                        restoreDsiVideoRegs(st, opEpoch);
                        vblankResume(st);
                    }
                    return false;
                }
            }
        }

        if (!aborted && checkAbort()) {
            aborted = true;
        }
        if (!aborted) {
            // 4. Pause Dual-DSI video/cmd engines and soft-reset FSMs so CMD engine is unblocked on wake.
            for (unsigned i = 0; i < 2; ++i) {
                wr32(st->dsi[i].va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL),
                     sheng_dsi_ctrl_paused(st->savedDsiCtrl[i]));
            }
            dsiSwReset(st, 0u, opEpoch);
            dsiSwReset(st, 1u, opEpoch);
            if (checkAbort()) return false;
            setPanelQuiesced(st, true);
        }
    }

    if (aborted || checkAbort()) return false;

    // Both paths have verified INTF stop and panel sleep. The worker captures
    // forSystemSleep under st->lock before starting the transition.
    if (checkAbort()) return false;
    IOLockLock(st->lock);
    if (!checkAbort() && sheng_panel_power_wanted(forSystemSleep ? 1 : 0)) {
        (void)sheng_panel_power_off_abortable(panelAborted, st);
    }
    IOLockUnlock(st->lock);

    if (checkAbort()) return false;

    // 5. Stage 1D (disp-standby=3): gate active DISP_CC branch clocks (never AHB / MDSS_GDSC).
    //    Keep shared MDP clocks running if external DP scanout (CTL_1 / INTF_0) is currently active.
    if (gateClocks && !(&sheng_dp_dpu_is_active && sheng_dp_dpu_is_active())) {
        if (!gateDispCcClocks(st, opEpoch)) {
            if (checkAbort()) return false;
            // Stay in Stage 1C soft standby rather than failing the display dark.
            IOLog("sheng disp standby: DISP_CC CBCR gate failed (%d), keeping Stage 1C soft standby\n",
                  st->audit.last_err);
        }
    }

    ++st->audit.sleeps;
    return true;
}

// Restores clocks, panel cold init (if rails were cut or previous init failed), SLEEP_OUT/DISPLAY_ON, and video timing.
// If panel cold init fails even after one in-place DSI reset retry, skips SLEEP_OUT/DISPLAY_ON so an uninitialized DSC
// panel is never driven with garbled pixels; unless finalRestore is set, leaves DSI paused for bounded worker retry.
bool executeExitStandby(StandbyState *st, bool finalRestore, bool *rollbackConfirmedOut,
                        uint32_t opEpoch = 0u, bool *abortedOut = nullptr) {
    if (abortedOut) *abortedOut = false;
    auto checkAbort = [&]() -> bool {
        if (!hwOpAborted(st, opEpoch)) return false;
        if (abortedOut) *abortedOut = true;
        return true;
    };
    const uint64_t t0 = mach_absolute_time();
    bool ok = true;
    // A preflight failure can inherit standby only if both confirmations still hold.
    *rollbackConfirmedOut = sheng_disp_exit_rollback_confirmed(!isScanoutActive(st), isPanelQuiesced(st)) != 0;

    if (checkAbort()) return false;
    // R7-M1: validate baseline BEFORE prepareRecovery() can suspend vblank or stop live INTF scanout.
    // For a proven untouched pipeline (e.g. after 3 initial baseline-capture failures), allow fresh capture
    // after hardware readiness check; otherwise fail with -26 without stopping an un-restorable live pipeline.
    if (!st->baselineSaved || st->savedCbcrMask == 0u) {
        const bool untouched = !isClocksOffOrPartial(st) && isScanoutActive(st) &&
                               !isPanelQuiesced(st) && !sheng_panel_power_needs_init() &&
                               __atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE) == 0u &&
                               __atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) == 0u;
        if (untouched && st->dispCc.va && recoveryClocksReady(st, opEpoch) &&
            captureBaselineIfNeeded(st, opEpoch)) {
            return true;
        }
        if (checkAbort()) return false;
        st->audit.last_err = -26;
        return false;
    }
    if (!prepareRecovery(st, opEpoch)) {
        if (checkAbort()) return false;
        return false;
    }
    if (checkAbort()) return false;

    // 2. Restore DSI clock/DMA/lane config and enable LP command mode (VID_MODE_EN=0).
    setupDsiLpCmd(st, opEpoch);
    if (checkAbort()) return false;
    *rollbackConfirmedOut = false;
    setPanelQuiesced(st, false);

    // 2b. A panel whose bias went off (or whose prior cold init failed) comes up from cold first: rails, reset pulses,
    //     init sequence with the DSC picture parameter set (ShengPanelPower.cpp, as Linux's nt36532e_prepare).
    bool panelInitFailed = false;
    if (sheng_panel_power_needs_init()) {
        if (checkAbort()) return false;
        int initRc = sheng_panel_power_on_abortable(panelSend, panelAborted, st);
        if (checkAbort()) return false;
        if (initRc != 0) {
            IOLog("sheng disp standby: panel cold init failed (%d), resetting DSI and retrying once\n", initRc);
            dsiSwReset(st, 0u, opEpoch);
            dsiSwReset(st, 1u, opEpoch);
            if (checkAbort()) return false;
            setupDsiLpCmd(st, opEpoch);
            if (checkAbort()) return false;
            initRc = sheng_panel_power_on_abortable(panelSend, panelAborted, st);
            if (checkAbort()) return false;
        }
        if (initRc != 0) {
            ok = false;
            panelInitFailed = true;
            st->audit.last_err = -23;
            IOLog("sheng disp standby: panel cold init retry failed (%d), skipping SLEEP_OUT/DISPLAY_ON\n", initRc);
        }
    }

    if (checkAbort()) return false;

    // 3. Send Dual-DSI LP DCS 0x11 (SLEEP_OUT) -> 120 ms -> 0x29 (DISPLAY_ON) -> 20 ms only when panel is initialized.
    if (!panelInitFailed) {
        if (!sendDualDsiDcsShort(st, SHENG_MIPI_DCS_EXIT_SLEEP_MODE, false, opEpoch)) {
            if (checkAbort()) return false;
            ok = false;
        }
        if (!sleepInterruptibleMs(st, opEpoch, 120u)) {
            if (abortedOut) *abortedOut = true;
            return false;
        }
        if (ok && !sendDualDsiDcsShort(st, SHENG_MIPI_DCS_SET_DISPLAY_ON, false, opEpoch)) {
            if (checkAbort()) return false;
            ok = false;
        }
        if (ok && !sleepInterruptibleMs(st, opEpoch, 20u)) {
            if (abortedOut) *abortedOut = true;
            return false;
        }
    }
    if (checkAbort()) return false;
    if ((panelInitFailed || !ok) && !finalRestore) {
        *rollbackConfirmedOut = rollbackExit(st, opEpoch);
        if (checkAbort()) return false;
        return false;
    }

    if (checkAbort()) return false;

    // 4. Switch Dual-DSI back to exact bootloader video+cmd mode (0x1f7).
    for (unsigned i = 0; i < 2; ++i) {
        const uintptr_t va = st->dsi[i].va;
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL), sheng_dsi_ctrl_paused(st->savedDsiCtrl[i]));
    }
    IODelay(50);
    if (checkAbort()) return false;
    for (unsigned i = 0; i < 2; ++i) {
        const uintptr_t va = st->dsi[i].va;
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CMD_DMA_CTRL), st->savedDsiCmdDmaCtrl[i]);
        wr32(va, sheng_dsi_reg_off(SHENG_DSI_XML_CTRL), st->savedDsiCtrl[i]);
    }

    // 5. Re-enable DPU INTF_1 & INTF_2 timing engines and confirm active + frame counter advancing.
    const uint32_t fcBefore = rd32(st->mdp.va, SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_FRAME_COUNT);
    setScanoutActive(st, true);
    wr32(st->mdp.va, SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_TIMING_EN, 1u);
    wr32(st->mdp.va, SHENG_DISP_INTF2_OFF + SHENG_DISP_INTF_TIMING_EN, 1u);
    bool intfStarted = false;
    for (unsigned ms = 0; ms < 40; ++ms) {
        if (checkAbort()) return false;
        const uint32_t s1 = rd32(st->mdp.va, SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_STATUS);
        const uint32_t s2 = rd32(st->mdp.va, SHENG_DISP_INTF2_OFF + SHENG_DISP_INTF_STATUS);
        const uint32_t fc = rd32(st->mdp.va, SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_FRAME_COUNT);
        if ((s1 & SHENG_DISP_INTF_STATUS_ACTIVE) && (s2 & SHENG_DISP_INTF_STATUS_ACTIVE) && fc != fcBefore) {
            intfStarted = true;
            break;
        }
        IOSleep(1);
    }
    if (!intfStarted) {
        ++st->audit.intf_start_fail;
        st->audit.last_err = -22;
        ok = false;
        IOLog("sheng disp standby: INTF restart frame count stalled (fc=%u)\n", fcBefore);
        if (!finalRestore && !checkAbort()) {
            *rollbackConfirmedOut = rollbackExit(st, opEpoch);
            if (checkAbort()) return false;
            return false;
        }
        if (checkAbort()) return false;
    }

    if (checkAbort()) return false;
    vblankResume(st);
    // 6. Notify TouchProbe TDDI guard to confirm THP scanning is live.
    if (!panelInitFailed && !checkAbort() && &sheng_touch_post_display_wake) {
        sheng_touch_post_display_wake();
    }

    const uint64_t ms = elapsedUs(t0) / 1000ull;
    st->audit.last_wake_ms = ms > 0xffffffffu ? 0xffffffffu : static_cast<uint32_t>(ms);
    if (!panelInitFailed) {
        ++st->audit.wakes;
    }
    return ok;
}

void standbyWorkerThread(void *arg, wait_result_t) {
    StandbyState *st = static_cast<StandbyState *>(arg);
    thread_set_thread_name(current_thread(), "sheng disp standby");
    uint64_t debounceAbs = 0;
    nanoseconds_to_absolutetime((uint64_t)SHENG_DISP_STANDBY_DEBOUNCE_MS * NSEC_PER_MSEC, &debounceAbs);

    for (;;) {
        IOLockLock(st->lock);
        uint32_t action = SHENG_DISP_ACTION_NONE;
        bool actionForSystemSleep = false;
        bool recovering = false;
        bool actionFinalRestore = false;
        uint32_t opEpoch = 0u;
        bool ungateExtClockOnly = false;
        bool regateExtClockOnly = false;
        uint64_t sleepDeadline = 0;

        for (;;) {
            if (st->sleepReplaceInFlight || st->wakeLayoutInvalidatePending || isHwOpActive(st) ||
                (isInSystemSleep(st) && st->quiesceTimedOut && st->quiesceTimeoutEpoch == st->sleepEpoch)) {
                assert_wait(reinterpret_cast<event_t>(&st->workEvent), THREAD_UNINT);
                IOLockUnlock(st->lock);
                thread_block(THREAD_CONTINUE_NULL);
                IOLockLock(st->lock);
                continue;
            }
            const bool sysSleeping = isInSystemSleep(st) ||
                __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u;
            if (st->extClockWanted && !sysSleeping) {
                st->extClockWanted = false;
                if (isClocksOffOrPartial(st)) {
                    opEpoch = ensureNonZeroEpochLocked(st);
                    setHwOpActive(st, true);
                    __atomic_store_n(&st->hwOpEpoch, opEpoch, __ATOMIC_RELEASE);
                    __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
                    publishDisplayQuiescedLocked(st);
                    publishExtClockReady(st);
                    ungateExtClockOnly = true;
                    break;
                }
            }
            if (st->extClockRegateWanted && !sysSleeping) {
                st->extClockRegateWanted = false;
                if (!st->extClockWanted && st->mode >= SHENG_DISP_MODE_CLKGATE &&
                    st->state == SHENG_DISP_STATE_ASLEEP && st->wantOff &&
                    !isClocksGated(st) && !isClocksGatePartial(st) &&
                    !isScanoutActive(st) && isPanelQuiesced(st) &&
                    st->baselineSaved && st->savedCbcrMask != 0u &&
                    !(&sheng_dp_dpu_is_active && sheng_dp_dpu_is_active())) {
                    opEpoch = ensureNonZeroEpochLocked(st);
                    setHwOpActive(st, true);
                    __atomic_store_n(&st->hwOpEpoch, opEpoch, __ATOMIC_RELEASE);
                    __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
                    publishDisplayQuiescedLocked(st);
                    publishExtClockReady(st);
                    regateExtClockOnly = true;
                    break;
                }
            }
            const bool targetSleep = st->wantOff || isInSystemSleep(st);
            const struct sheng_disp_standby_decision d = sheng_disp_standby_plan(
                st->mode, st->state, st->wantOff ? 1 : 0, sysSleeping ? 1 : 0, st->audit.consec_timeouts);

            if (d.action == SHENG_DISP_ACTION_ENTER_SOFT || d.action == SHENG_DISP_ACTION_ENTER_CLKGATE) {
                recovering = st->state == SHENG_DISP_STATE_RECOVERY_PENDING;
                // Honor 500 ms debounce on screen-off (skip debounce on urgent system WillSleep).
                const uint64_t now = mach_absolute_time();
                if (!recovering && !sysSleeping && targetSleep && st->offRequestedAt != 0 &&
                    now < st->offRequestedAt + debounceAbs) {
                    sleepDeadline = st->offRequestedAt + debounceAbs;
                    assert_wait_deadline(reinterpret_cast<event_t>(&st->workEvent), THREAD_UNINT, sleepDeadline);
                    IOLockUnlock(st->lock);
                    thread_block(THREAD_CONTINUE_NULL);
                    IOLockLock(st->lock);
                    continue;
                }
                if (isClocksGated(st) && !isClocksGatePartial(st) &&
                    !isScanoutActive(st) && isPanelQuiesced(st) &&
                    !__atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE)) {
                    st->state = SHENG_DISP_STATE_ASLEEP;
                    __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
                    __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
                    publishWakeSnapshot(st, sheng_disp_wake_state(
                        st->state, sysSleeping ? 1 : 0, st->wantOff ? 1 : 0, 0u, st->workerStarted ? 1 : 0));
                    publishDisplayQuiescedLocked(st);
                    continue;
                }
                st->state = d.next_state;
                opEpoch = ensureNonZeroEpochLocked(st);
                setHwOpActive(st, true);
                __atomic_store_n(&st->hwOpEpoch, opEpoch, __ATOMIC_RELEASE);
                __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
                __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
                publishWakeSnapshot(st, sheng_disp_wake_state(
                    st->state, sysSleeping ? 1 : 0, st->wantOff ? 1 : 0, 0u, st->workerStarted ? 1 : 0));
                publishDisplayQuiescedLocked(st);
                publishExtClockReady(st);
                actionForSystemSleep = sysSleeping;
                action = d.action;
                break;
            }
            if (d.action == SHENG_DISP_ACTION_EXIT_SOFT || d.action == SHENG_DISP_ACTION_EXIT_CLKGATE ||
                d.action == SHENG_DISP_ACTION_ABORT_TO_AWAKE) {
                st->state = SHENG_DISP_STATE_WAKING;
                opEpoch = ensureNonZeroEpochLocked(st);
                setHwOpActive(st, true);
                __atomic_store_n(&st->hwOpEpoch, opEpoch, __ATOMIC_RELEASE);
                __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
                syncMmioReadyLocked(st, false);
                actionFinalRestore = (d.action == SHENG_DISP_ACTION_ABORT_TO_AWAKE) ||
                    (st->audit.consec_timeouts + 1u >= SHENG_DISP_STANDBY_MAX_TIMEOUTS);
                action = d.action;
                break;
            }
            if (d.next_state == SHENG_DISP_STATE_FAULTED && st->state != SHENG_DISP_STATE_FAULTED) {
                st->state = SHENG_DISP_STATE_FAULTED;
                st->unrecoveredFault = true;
                sampleAuditLocked(st);
                syncMmioReadyLocked(st, isAuditMmioReady(st));
                thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            }
            assert_wait(reinterpret_cast<event_t>(&st->workEvent), THREAD_UNINT);
            IOLockUnlock(st->lock);
            thread_block(THREAD_CONTINUE_NULL);
            IOLockLock(st->lock);
        }
        IOLockUnlock(st->lock);

        if (ungateExtClockOnly) {
            if (!hwOpAborted(st, opEpoch)) {
                (void)ungateDispCcClocks(st, opEpoch);
            }
            IOLockLock(st->lock);
            setHwOpActive(st, false);
            const uint32_t curEpoch = __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE);
            const bool cancelled = __atomic_load_n(&st->hwOpCancelled, __ATOMIC_ACQUIRE) || curEpoch != opEpoch;
            __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
            const bool skipAudit = cancelled ||
                (isInSystemSleep(st) && st->quiesceTimedOut && st->quiesceTimeoutEpoch == curEpoch);
            if (skipAudit) setAuditMmioReady(st, false);
            else sampleAuditLocked(st);
            syncMmioReadyLocked(st, skipAudit ? false : isAuditMmioReady(st));
            st->cachedRow = st->audit;
            thread_wakeup(reinterpret_cast<event_t>(&st->hwOpDoneEvent));
            thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            IOLockUnlock(st->lock);
        } else if (regateExtClockOnly) {
            if (!hwOpAborted(st, opEpoch) && !(&sheng_dp_dpu_is_active && sheng_dp_dpu_is_active())) {
                (void)gateDispCcClocks(st, opEpoch);
            }
            IOLockLock(st->lock);
            setHwOpActive(st, false);
            const uint32_t curEpoch = __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE);
            const bool cancelled = __atomic_load_n(&st->hwOpCancelled, __ATOMIC_ACQUIRE) || curEpoch != opEpoch;
            __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
            const bool skipAudit = cancelled ||
                (isInSystemSleep(st) && st->quiesceTimedOut && st->quiesceTimeoutEpoch == curEpoch);
            if (skipAudit) setAuditMmioReady(st, false);
            else sampleAuditLocked(st);
            syncMmioReadyLocked(st, skipAudit ? false : isAuditMmioReady(st));
            st->cachedRow = st->audit;
            thread_wakeup(reinterpret_cast<event_t>(&st->hwOpDoneEvent));
            thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            IOLockUnlock(st->lock);
        } else if (action == SHENG_DISP_ACTION_ENTER_SOFT || action == SHENG_DISP_ACTION_ENTER_CLKGATE) {
            bool aborted = false;
            bool needsRecovery = false;
            const bool ok = executeEnterStandby(st, recovering, action == SHENG_DISP_ACTION_ENTER_CLKGATE,
                                                actionForSystemSleep, opEpoch, &aborted, &needsRecovery);
            IOLockLock(st->lock);
            setHwOpActive(st, false);
            const uint32_t curEpoch = __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE);
            const bool cancelled = aborted || __atomic_load_n(&st->hwOpCancelled, __ATOMIC_ACQUIRE) || curEpoch != opEpoch;
            __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
            if (cancelled) {
                if (!recovering && !st->baselineSaved) {
                    // M1: cancelled before capturing baseline or mutating hardware -> return cleanly to AWAKE.
                    st->state = SHENG_DISP_STATE_AWAKE;
                } else {
                    const bool fullyQuiesced = st->baselineSaved && st->savedCbcrMask != 0u &&
                        !isScanoutActive(st) && isPanelQuiesced(st) &&
                        !isClocksGatePartial(st) &&
                        !__atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE) &&
                        !__atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) &&
                        (action != SHENG_DISP_ACTION_ENTER_CLKGATE || isClocksGated(st));
                    st->state = fullyQuiesced ? SHENG_DISP_STATE_ASLEEP : SHENG_DISP_STATE_RECOVERY_PENDING;
                }
            } else if (ok) {
                st->state = SHENG_DISP_STATE_ASLEEP;
                st->audit.consec_timeouts = 0u;
                if (!isClocksGatePartial(st) && !isScanoutActive(st) && isPanelQuiesced(st)) {
                    st->unrecoveredFault = false;
                }
            } else {
                ++st->audit.consec_timeouts;
                if (recovering || needsRecovery || st->audit.consec_timeouts >= SHENG_DISP_STANDBY_MAX_TIMEOUTS) {
                    st->unrecoveredFault = true;
                }
                st->state = st->audit.consec_timeouts >= SHENG_DISP_STANDBY_MAX_TIMEOUTS
                    ? SHENG_DISP_STATE_FAULTED
                    : ((recovering || needsRecovery) ? SHENG_DISP_STATE_RECOVERY_PENDING : SHENG_DISP_STATE_AWAKE);
            }
            const bool skipAudit = cancelled ||
                (isInSystemSleep(st) && st->quiesceTimedOut && st->quiesceTimeoutEpoch == curEpoch);
            if (skipAudit) setAuditMmioReady(st, false);
            else sampleAuditLocked(st);
            syncMmioReadyLocked(st, skipAudit ? false : isAuditMmioReady(st));
            st->cachedRow = st->audit;
            thread_wakeup(reinterpret_cast<event_t>(&st->hwOpDoneEvent));
            thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            IOLockUnlock(st->lock);
        } else if (action == SHENG_DISP_ACTION_EXIT_SOFT || action == SHENG_DISP_ACTION_EXIT_CLKGATE ||
                   action == SHENG_DISP_ACTION_ABORT_TO_AWAKE) {
            bool rollbackConfirmed = false;
            bool aborted = false;
            const bool ok = executeExitStandby(st, actionFinalRestore, &rollbackConfirmed, opEpoch, &aborted);
            // R7-M4: invalidate DPU layout strictly BEFORE acquiring lock and publishing AWAKE + gMmioReady=1.
            if (ok && !aborted && &sheng_dpu9_invalidate_layout) {
                sheng_dpu9_invalidate_layout();
            }
            bool needRetry = false;
            IOLockLock(st->lock);
            setHwOpActive(st, false);
            const uint32_t curEpoch = __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE);
            const bool cancelled = aborted || __atomic_load_n(&st->hwOpCancelled, __ATOMIC_ACQUIRE) || curEpoch != opEpoch;
            __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
            if (cancelled) {
                const bool fullyQuiesced = st->baselineSaved && st->savedCbcrMask != 0u &&
                    !isScanoutActive(st) && isPanelQuiesced(st) &&
                    !isClocksGatePartial(st) &&
                    !__atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE) &&
                    !__atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) &&
                    (action != SHENG_DISP_ACTION_EXIT_CLKGATE || isClocksGated(st));
                st->state = fullyQuiesced ? SHENG_DISP_STATE_ASLEEP : SHENG_DISP_STATE_RECOVERY_PENDING;
            } else {
                const struct sheng_disp_exit_result er = sheng_disp_standby_after_exit_r9(
                    action, ok ? 1 : 0, sheng_panel_power_needs_init(), isClocksOffOrPartial(st) ? 1 : 0,
                    rollbackConfirmed ? 1 : 0, st->audit.consec_timeouts);
                st->audit.consec_timeouts = er.next_consec_timeouts;
                st->state = er.next_state;
                needRetry = er.need_retry != 0;
                st->restoreFailed = !ok;
                if (ok && er.next_state == SHENG_DISP_STATE_AWAKE && !sheng_panel_power_needs_init()) {
                    st->unrecoveredFault = false;
                    // R7-M4: never clear wakeLayoutInvalidatePending/OwnerGen when a wake_async()
                    // owns an active layout invalidation; only the owning wake clears its own token
                    // so it still delivers native_legacy_display_note_system_wake_recovery().
                    if (st->wakeLayoutInvalidateOwnerGen == 0u) {
                        st->wakeLayoutInvalidatePending = false;
                    }
                } else if (er.next_state == SHENG_DISP_STATE_FAULTED || !ok) {
                    st->unrecoveredFault = true;
                }
            }
            const bool skipAudit = cancelled ||
                (isInSystemSleep(st) && st->quiesceTimedOut && st->quiesceTimeoutEpoch == curEpoch);
            if (skipAudit) setAuditMmioReady(st, false);
            else sampleAuditLocked(st);
            const bool ready = syncMmioReadyLocked(st, skipAudit ? false : isAuditMmioReady(st));
            st->cachedRow = st->audit;
            thread_wakeup(reinterpret_cast<event_t>(&st->hwOpDoneEvent));
            if (!needRetry) {
                thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            }
            IOLockUnlock(st->lock);
            // Branch restore alone is insufficient. Wait for the post-exit
            // GDSC/AHB/MDP audit and release the standby lock before kicking.
            if (ok && ready && &sheng_dpu9_kick_deferred_stop) sheng_dpu9_kick_deferred_stop();
            if (needRetry) {
                IOSleep(50);
            }
        }
    }
}

bool standbyWaitAwakeSlow() {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st) {
        if (sheng_disp_allow_null_state(__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE)) == 0) {
            return false;
        }
        if (__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u ||
            __atomic_load_n(&gNullStateSleeping, __ATOMIC_ACQUIRE) != 0u ||
            __atomic_load_n(&gNullStateWakeInvalidating, __ATOMIC_ACQUIRE) != 0u) {
            return false;
        }
        return __atomic_load_n(&gMmioReady, __ATOMIC_ACQUIRE) != 0u;
    }
    if (!st->lock || !st->active) {
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
        return false;
    }
    if (!st->workerStarted) {
        IOLockLock(st->lock);
        if (isInSystemSleep(st)) {
            syncMmioReadyLocked(st, false);
            IOLockUnlock(st->lock);
            return false;
        }
        if (st->wakeLayoutInvalidatePending) {
            syncMmioReadyLocked(st, false);
            IOLockUnlock(st->lock);
            return false;
        }
        sampleAuditLocked(st);
        const bool ok = syncMmioReadyLocked(st, isAuditMmioReady(st));
        IOLockUnlock(st->lock);
        return ok;
    }
    uint64_t timeoutAbs = 0;
    nanoseconds_to_absolutetime(1500ull * NSEC_PER_MSEC, &timeoutAbs);
    const uint64_t deadline = mach_absolute_time() + timeoutAbs;

    IOLockLock(st->lock);
    const uint32_t plan = sheng_disp_wait_awake_plan(st->mode, st->state, isInSystemSleep(st) ? 1 : 0);
    if (plan == SHENG_DISP_WAIT_SKIP_FLIP) {
        // Platform sleep holds the display down until explicit wake_async(); never cancel inSystemSleep
        // or wake the panel for a late lockscreen frame. Caller skips gated DPU MMIO and retires cleanly.
        IOLockUnlock(st->lock);
        return false;
    }
    st->wantOff = false;
    st->offRequestedAt = 0;
    if (plan == SHENG_DISP_WAIT_PROCEED && !st->wakeLayoutInvalidatePending) {
        if (!isHwOpActive(st) && !isClocksOffOrPartial(st) && !isAuditMmioReady(st)) sampleAuditLocked(st);
        const bool ready = syncMmioReadyLocked(st, isAuditMmioReady(st));
        IOLockUnlock(st->lock);
        return ready;
    }
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    while ((st->wakeLayoutInvalidatePending ||
            (st->state != SHENG_DISP_STATE_AWAKE && st->state != SHENG_DISP_STATE_FAULTED)) &&
           !isInSystemSleep(st)) {
        if (mach_absolute_time() >= deadline) {
            IOLog("sheng disp standby: wait_awake timed out in state %u\n", st->state);
            break;
        }
        assert_wait_deadline(reinterpret_cast<event_t>(&st->awakeEvent), THREAD_UNINT, deadline);
        IOLockUnlock(st->lock);
        thread_block(THREAD_CONTINUE_NULL);
        IOLockLock(st->lock);
    }
    const bool canFlip = syncMmioReadyLocked(st, isAuditMmioReady(st));
    IOLockUnlock(st->lock);
    return canFlip;
}
} // namespace

extern "C" void sheng_display_standby_probe(void) {
    if (__atomic_load_n(&gState, __ATOMIC_ACQUIRE) != nullptr) return;
    unsigned mode = 0, vblankEn = 0, dpLevel = 0;
    (void)PE_parse_boot_argn("disp-standby", &mode, sizeof mode);
    (void)PE_parse_boot_argn("dpu-vblank", &vblankEn, sizeof vblankEn);
    (void)PE_parse_boot_argn("dp", &dpLevel, sizeof dpLevel);
    if (mode == 0u && vblankEn == 0u && dpLevel < 3u) return;
    // Claim the probe before changing either guard. A delayed second caller
    // must not overwrite the readiness published by a completed audit.
    static bool claimed;
    if (__atomic_exchange_n(&claimed, true, __ATOMIC_ACQ_REL)) return;
    __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gActiveStandbyRequiresQuiesce, mode >= SHENG_DISP_MODE_SOFT ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gInitState, kDispInitInitializing, __ATOMIC_RELEASE);
    if (mode > SHENG_DISP_MODE_MAX) mode = SHENG_DISP_MODE_MAX;

    StandbyState *st = static_cast<StandbyState *>(IOMallocData(sizeof(StandbyState)));
    if (!st) {
        __atomic_store_n(&gInitState, kDispInitFailed, __ATOMIC_RELEASE);
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayUnsafe, 1u, __ATOMIC_RELEASE);
        return;
    }
    bzero(st, sizeof(StandbyState));
    st->sleepEpoch = 1u;
    st->audit.requested_mode = mode;
    st->mode = mode;
    st->state = SHENG_DISP_STATE_AWAKE;
    setScanoutActive(st, true);
    setPanelQuiesced(st, false);
    st->lock = IOLockAlloc();
    st->vblankLock = IOSimpleLockAlloc();
    if (!st->lock || !st->vblankLock) {
        if (st->vblankLock) { IOSimpleLockFree(st->vblankLock); st->vblankLock = nullptr; }
        if (st->lock) { IOLockFree(st->lock); st->lock = nullptr; }
        st->audit.stage = -1;
        __atomic_store_n(&gInitState, kDispInitFailed, __ATOMIC_RELEASE);
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayUnsafe, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gState, st, __ATOMIC_RELEASE);
        return;
    }
    if (!mapRegion(st->dispCc, SHENG_DISP_CC_BASE, SHENG_DISP_CC_SIZE) ||
        !mapRegion(st->mdss, SHENG_DISP_MDSS_BASE, SHENG_DISP_MDSS_SIZE)) {
        st->audit.stage = -2;
        __atomic_store_n(&gInitState, kDispInitFailed, __ATOMIC_RELEASE);
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayUnsafe, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gState, st, __ATOMIC_RELEASE);
        return;
    }
    if (!mapRegion(st->mdp, SHENG_DISP_MDP_BASE, SHENG_DISP_MDP_SIZE)) {
        st->audit.stage = -3;
        __atomic_store_n(&gInitState, kDispInitFailed, __ATOMIC_RELEASE);
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayUnsafe, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gState, st, __ATOMIC_RELEASE);
        return;
    }
    if (!mapRegion(st->dsi[0], SHENG_DISP_DSI0_BASE, SHENG_DISP_DSI_SIZE) ||
        !mapRegion(st->dsi[1], SHENG_DISP_DSI1_BASE, SHENG_DISP_DSI_SIZE)) {
        st->audit.stage = -4;
        __atomic_store_n(&gInitState, kDispInitFailed, __ATOMIC_RELEASE);
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayUnsafe, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gState, st, __ATOMIC_RELEASE);
        return;
    }
    st->audit.stage = 1;
    st->vblankEnabled = vblankEn != 0u;
    st->irqRequested = st->vblankEnabled || dpLevel >= 3u;
    IOLockLock(st->lock);
    sampleAuditLocked(st);
    st->cachedRow = st->audit;
    st->active = true;
    IOLockUnlock(st->lock);

    // Allocate 32-bit identity-mapped CMD DMA buffer and worker thread whenever disp-standby >= 1
    // so runtime sysctl kern.unixnu_disp_standby can switch 1 <-> 2 <-> 3 cleanly if DMA succeeded.
    if (allocateDmaBuffer(st)) {
        thread_t thread = nullptr;
        if (kernel_thread_start(standbyWorkerThread, st, &thread) == KERN_SUCCESS) {
            thread_deallocate(thread);
            st->workerStarted = true;
            st->audit.stage = 3;
        } else {
            st->mode = SHENG_DISP_MODE_AUDIT;
            st->audit.last_err = -6;
        }
    } else if (mode >= SHENG_DISP_MODE_SOFT) {
        // Safe fallback: stay read-only audit if no 32-bit low-bank DMA page is available.
        st->mode = SHENG_DISP_MODE_AUDIT;
        st->audit.last_err = -5;
        IOLog("sheng disp standby: 32-bit MDSS DMA buffer unavailable, falling back to audit mode=1\n");
    }

    IOLockLock(st->lock);
    __atomic_store_n(&gState, st, __ATOMIC_RELEASE);
    __atomic_store_n(&gInitState, kDispInitReady, __ATOMIC_RELEASE);
    syncMmioReadyLocked(st, isAuditMmioReady(st));
    IOLockUnlock(st->lock);
}

extern "C" int sheng_display_standby_control(int set, int value) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->active) return -1;
    if (!set) {
        IOLockLock(st->lock);
        const int cur = static_cast<int>(st->mode);
        IOLockUnlock(st->lock);
        return cur;
    }
    if (value < 0 || value > static_cast<int>(SHENG_DISP_MODE_MAX)) return -2;
    if (value >= static_cast<int>(SHENG_DISP_MODE_SOFT) && !st->workerStarted) return -3;
    IOLockLock(st->lock);
    st->mode = static_cast<uint32_t>(value);
    if (value < static_cast<int>(SHENG_DISP_MODE_SOFT)) {
        st->wantOff = false;
        st->offRequestedAt = 0;
    }
    if (st->state == SHENG_DISP_STATE_FAULTED) {
        const struct sheng_disp_fault_reset_decision fr = sheng_disp_fault_reset_plan(
            isClocksOffOrPartial(st), isScanoutActive(st),
            st->restoreFailed || st->unrecoveredFault || sheng_panel_power_needs_init());
        st->audit.consec_timeouts = 0u;
        st->state = fr.next_state;
        if (fr.clear_want_off) {
            st->wantOff = false;
            st->offRequestedAt = 0;
        }
        if (st->state == SHENG_DISP_STATE_ASLEEP && !isPanelQuiesced(st)) {
            st->state = SHENG_DISP_STATE_RECOVERY_PENDING;
        }
    }
    if (st->state == SHENG_DISP_STATE_AWAKE && !isHwOpActive(st)) sampleAuditLocked(st);
    syncMmioReadyLocked(st, isAuditMmioReady(st));
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    IOLockUnlock(st->lock);
    return 0;
}

extern "C" void sheng_display_standby_notify(bool off) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->workerStarted) return;
    IOLockLock(st->lock);
    if (off) {
        if (!st->wantOff) {
            st->wantOff = true;
            st->offRequestedAt = mach_absolute_time();
            publishWakeSnapshot(st, SHENG_DISP_WAKE_CANCEL);
            if (st->mode >= SHENG_DISP_MODE_SOFT && st->state != SHENG_DISP_STATE_FAULTED) {
                __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
            }
            thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
        }
    } else {
        st->wantOff = false;
        st->offRequestedAt = 0;
        if (!syncMmioReadyLocked(st, isAuditMmioReady(st))) {
            thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
        }
    }
    IOLockUnlock(st->lock);
}

extern "C" bool sheng_display_standby_acquire_ext_clock(void) {
    if (__builtin_expect(__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u, 0)) return false;
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->vblankLock) return false;
    const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
    // Shared-clock reservation must NOT depend on internal-panel wantOff or AWAKE state.
    const bool ok = !isInSystemSleep(st) && !isHwOpActive(st) && !st->extClockReserved &&
                    st->irqRegsAccessible && !isClocksOffOrPartial(st) && isAuditMmioReady(st);
    if (ok) st->extClockReserved = true;
    IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    return ok;
}

extern "C" void sheng_display_standby_release_ext_clock(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->vblankLock) return;
    const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
    st->extClockReserved = false;
    IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
}

extern "C" bool sheng_display_standby_ext_clock_ready(void) {
    if (__builtin_expect(__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u, 0)) return false;
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st) {
        if (sheng_disp_allow_null_state(__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE)) == 0) return false;
        return __atomic_load_n(&gNullStateSleeping, __ATOMIC_ACQUIRE) == 0u &&
               __atomic_load_n(&gNullStateWakeInvalidating, __ATOMIC_ACQUIRE) == 0u &&
               __atomic_load_n(&gMmioReady, __ATOMIC_ACQUIRE) != 0u;
    }
    if (!st->active) return false;
    return __atomic_load_n(&gExtClockReady, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool sheng_display_standby_request_ext_clock_gen(uint64_t attach_gen) {
    if (__builtin_expect(__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u, 0)) return false;
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st) {
        if (sheng_disp_allow_null_state(__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE)) == 0) return false;
        return __atomic_load_n(&gNullStateSleeping, __ATOMIC_ACQUIRE) == 0u &&
               __atomic_load_n(&gNullStateWakeInvalidating, __ATOMIC_ACQUIRE) == 0u &&
               __atomic_load_n(&gMmioReady, __ATOMIC_ACQUIRE) != 0u;
    }
    if (!st->lock || !st->active) return false;
    IOLockLock(st->lock);
    if (isInSystemSleep(st)) {
        IOLockUnlock(st->lock);
        return false;
    }
    if (attach_gen != 0u) {
        if (attach_gen < st->extClockGen) {
            IOLockUnlock(st->lock);
            return false;
        }
        st->extClockGen = attach_gen;
    }
    if (!isHwOpActive(st) && !isClocksOffOrPartial(st)) {
        st->extClockRegateWanted = false;
        sampleAuditLocked(st);
        publishExtClockReady(st);
        const bool ok = __atomic_load_n(&gExtClockReady, __ATOMIC_ACQUIRE) != 0u;
        IOLockUnlock(st->lock);
        return ok;
    }
    // R8-M1: if clocks are already reserved and healthy during an internal panel op, preserve readiness
    // without touching MMIO (no live audit while hwOpActive).
    if (isHwOpActive(st) && !isClocksOffOrPartial(st)) {
        st->extClockRegateWanted = false;
        publishExtClockReady(st);
        if (__atomic_load_n(&gExtClockReady, __ATOMIC_ACQUIRE) != 0u) {
            IOLockUnlock(st->lock);
            return true;
        }
    }
    if (st->workerStarted) {
        st->extClockRegateWanted = false;
        st->extClockWanted = true;
        thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    }
    IOLockUnlock(st->lock);
    return false;
}

extern "C" bool sheng_display_standby_request_ext_clock(void) {
    return sheng_display_standby_request_ext_clock_gen(0u);
}

extern "C" void sheng_display_standby_cancel_ext_clock_gen(uint64_t attach_gen) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->active) return;
    IOLockLock(st->lock);
    if (attach_gen != 0u) {
        if (attach_gen < st->extClockGen) {
            IOLockUnlock(st->lock);
            return;
        }
        st->extClockGen = attach_gen;
    }
    st->extClockWanted = false;
    // m3: latch re-gating intent in SLEEPING as well as ASLEEP so a DP disconnect finishing
    // after ENTER skipped clock gating still re-gates once ENTER commits ASLEEP.
    if (st->workerStarted && !isInSystemSleep(st) &&
        st->mode >= SHENG_DISP_MODE_CLKGATE &&
        (st->state == SHENG_DISP_STATE_ASLEEP || st->state == SHENG_DISP_STATE_SLEEPING) &&
        st->wantOff) {
        st->extClockRegateWanted = true;
        thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    }
    IOLockUnlock(st->lock);
}

extern "C" void sheng_display_standby_cancel_ext_clock(void) {
    sheng_display_standby_cancel_ext_clock_gen(0u);
}

extern "C" bool sheng_display_standby_wait_awake(void) {
    if (__builtin_expect(
            __atomic_load_n(&gInitState, __ATOMIC_ACQUIRE) == kDispInitReady &&
            __atomic_load_n(&gStandbyWaitNeeded, __ATOMIC_ACQUIRE) == 0u &&
            __atomic_load_n(&gMmioReady, __ATOMIC_ACQUIRE) != 0u &&
            __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) == 0u, 1)) {
        return true;
    }
    return standbyWaitAwakeSlow();
}

// Non-blocking, side-effect-free hardware MMIO readiness check for GopFramebuffer flip()/MMIO paths.
// Never takes a lock, never sleeps, and never clears wantOff. Returns false during system sleep AND
// across the async wake window after sheng_system_sleeping clears until DISP_CC clocks/MMIO are restored.
extern "C" bool sheng_display_standby_mmio_ready(void) {
    if (__builtin_expect(__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u, 0)) return false;
    return __atomic_load_n(&gMmioReady, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" void sheng_display_standby_sleep_quiesce(void) {
    sheng_display_standby_sleep_quiesce_gen(nextNonZeroGen(&gLocalSleepGen));
}

static bool drainHwOpLocked(StandbyState *st, uint32_t entryEpoch, bool matchEntryEpochOnly, uint32_t drainMs) {
    if (!isHwOpActive(st)) return true;
    if (matchEntryEpochOnly && __atomic_load_n(&st->hwOpEpoch, __ATOMIC_ACQUIRE) != entryEpoch) return true;
    __atomic_store_n(&st->hwOpCancelled, true, __ATOMIC_RELEASE);
    uint64_t drainAbs = 0;
    nanoseconds_to_absolutetime((uint64_t)drainMs * NSEC_PER_MSEC, &drainAbs);
    const uint64_t drainDeadline = mach_absolute_time() + drainAbs;
    while (isHwOpActive(st) &&
           (!matchEntryEpochOnly || __atomic_load_n(&st->hwOpEpoch, __ATOMIC_ACQUIRE) == entryEpoch) &&
           mach_absolute_time() < drainDeadline) {
        assert_wait_deadline(reinterpret_cast<event_t>(&st->hwOpDoneEvent), THREAD_UNINT, drainDeadline);
        IOLockUnlock(st->lock);
        thread_block(THREAD_CONTINUE_NULL);
        IOLockLock(st->lock);
    }
    return !isHwOpActive(st) ||
           (matchEntryEpochOnly && __atomic_load_n(&st->hwOpEpoch, __ATOMIC_ACQUIRE) != entryEpoch);
}

// Worst-case synchronous bound: 500 ms replace wait + 500 ms quiesce wait + 250 ms cancel-drain = 1,250 ms.
extern "C" void sheng_display_standby_sleep_quiesce_gen(uint32_t sleep_gen) {
    if (sleep_gen == 0u) return;
    __atomic_store_n(&gAuthorizedWakeGen, 0u, __ATOMIC_RELEASE);
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st) {
        if (__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE) == kDispInitFailed) {
            __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&gDisplayQuiesced, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gDisplayHwBusy, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gDisplayUnsafe, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&gExtClockReady, 0u, __ATOMIC_RELEASE);
        } else {
            // R7-M4: withdraw MMIO readiness during system sleep even in null-state OFF (disp-standby=0 dpu-vblank=0 dp<3)
            // serialized with wake_async() completion under gNullStateLock so a completing wake can never
            // reopen gMmioReady across a newer sleep_quiesce_gen() (keeping idle OFF unsafe=0 exemption).
            nullStateLock();
            (void)__atomic_add_fetch(&gNullWakeEpoch, 1u, __ATOMIC_ACQ_REL);
            __atomic_store_n(&gNullStateWakeInvalidating, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gNullStateSleeping, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&gExtClockReady, 0u, __ATOMIC_RELEASE);
            publishWakeSnapshotLocked(SHENG_DISP_WAKE_CANCEL);
            nullStateUnlock();
        }
        return;
    }
    if (!st->lock || !st->active) {
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayQuiesced, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayHwBusy, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayUnsafe, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gExtClockReady, 0u, __ATOMIC_RELEASE);
        return;
    }

    IOLockLock(st->lock);
    const uint32_t entryEpoch = bumpSleepEpochLocked(st);
    setInSystemSleep(st, true);
    st->quiesceTimedOut = false;
    st->quiesceTimeoutEpoch = 0u;
    st->preSleepReplaced = false;
    st->authorizedWakeGen = 0u;
    st->wakeLayoutInvalidatePending = false;
    st->wakeLayoutInvalidateOwnerGen = 0u;
    st->extClockWanted = false;
    st->extClockRegateWanted = false;
    if (isHwOpActive(st)) __atomic_store_n(&st->hwOpCancelled, true, __ATOMIC_RELEASE);
    // N-M1: mask and drain level display IRQs under vblankLock BEFORE the first st->lock release
    // after inSystemSleep=true so a concurrent sampleAuditLocked() cannot hide an armed IRQ.
    if (st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        quiesceIrqsLocked(st);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    }
    __atomic_store_n(&gSleepReplaceGen, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gExtClockReady, 0u, __ATOMIC_RELEASE);
    publishWakeSnapshot(st, SHENG_DISP_WAKE_CANCEL);
    publishDisplayQuiescedLocked(st);

    uint64_t timeoutAbs = 0;
    nanoseconds_to_absolutetime(500ull * NSEC_PER_MSEC, &timeoutAbs);
    const uint64_t replaceDeadline = mach_absolute_time() + timeoutAbs;
    while (st->sleepReplaceInFlight && isInSystemSleep(st) &&
           __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE) == entryEpoch) {
        if (mach_absolute_time() >= replaceDeadline) {
            // Revoke the older in-flight authorization cookie synchronously before giving up,
            // and boundedly cancel-drain any active worker so we do not return with an uncancelled MMIO writer.
            __atomic_store_n(&gSleepReplaceGen, 0u, __ATOMIC_RELEASE);
            st->quiesceTimedOut = true;
            st->quiesceTimeoutEpoch = entryEpoch;
            if (!drainHwOpLocked(st, entryEpoch, false, 250u)) {
                IOLog("sheng disp standby: replace-timeout cancel-drain timed out (epoch=%u state=%u)\n",
                      entryEpoch, st->state);
            }
            publishDisplayQuiescedLocked(st);
            IOLockUnlock(st->lock);
            return;
        }
        assert_wait_deadline(reinterpret_cast<event_t>(&st->sleepReplaceDoneEvent), THREAD_UNINT, replaceDeadline);
        IOLockUnlock(st->lock);
        thread_block(THREAD_CONTINUE_NULL);
        IOLockLock(st->lock);
    }
    if (!isInSystemSleep(st) || __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE) != entryEpoch) {
        (void)drainHwOpLocked(st, entryEpoch, true, 250u);
        publishDisplayQuiescedLocked(st);
        IOLockUnlock(st->lock);
        return;
    }

    const bool canPreReplace = !st->sleepReplaceInFlight &&
                               !isClocksOffOrPartial(st) &&
                               st->state == SHENG_DISP_STATE_AWAKE &&
                               isAuditMmioReady(st) &&
                               (&native_legacy_display_prepare_sleep_replace != nullptr);
    if (canPreReplace) {
        // Publish gSleepReplaceGen strictly under st->lock so wake_async() always revokes it under st->lock.
        uint32_t expectedZero = 0u;
        if (__atomic_compare_exchange_n(&gSleepReplaceGen, &expectedZero, sleep_gen, false,
                                          __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            st->sleepReplaceInFlight = true;
            st->sleepReplaceOwnerEpoch = entryEpoch;
            publishDisplayQuiescedLocked(st);
            IOLockUnlock(st->lock);
            const bool replaced = native_legacy_display_prepare_sleep_replace(sleep_gen);
            // CAS-clear ONLY our own cookie; never clobber a successor entrant's cookie.
            uint32_t expectedMine = sleep_gen;
            (void)__atomic_compare_exchange_n(&gSleepReplaceGen, &expectedMine, 0u, false,
                                              __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
            IOLockLock(st->lock);
            if (st->sleepReplaceOwnerEpoch == entryEpoch) {
                st->sleepReplaceInFlight = false;
                st->sleepReplaceOwnerEpoch = 0u;
                publishDisplayQuiescedLocked(st);
                thread_wakeup(reinterpret_cast<event_t>(&st->sleepReplaceDoneEvent));
            }
            if (!isInSystemSleep(st) || __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE) != entryEpoch) {
                __atomic_store_n(&gSleepReplaceGen, 0u, __ATOMIC_RELEASE);
                (void)drainHwOpLocked(st, entryEpoch, true, 250u);
                publishDisplayQuiescedLocked(st);
                thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
                IOLockUnlock(st->lock);
                return;
            }
            st->preSleepReplaced = replaced;
        }
    }

    // Never enter hardware quiesce if an authorization cookie is still live or epoch changed.
    __atomic_store_n(&gSleepReplaceGen, 0u, __ATOMIC_RELEASE);
    if (!isInSystemSleep(st) || __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE) != entryEpoch) {
        (void)drainHwOpLocked(st, entryEpoch, true, 250u);
        publishDisplayQuiescedLocked(st);
        IOLockUnlock(st->lock);
        return;
    }

    if (st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        quiesceIrqsLocked(st);
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    }
    __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gExtClockReady, 0u, __ATOMIC_RELEASE);
    publishWakeSnapshot(st, SHENG_DISP_WAKE_CANCEL);
    publishDisplayQuiescedLocked(st);
    if (!st->workerStarted || st->mode < SHENG_DISP_MODE_SOFT || st->state == SHENG_DISP_STATE_FAULTED) {
        // Mode may have dropped to AUDIT/OFF or state FAULTED while a worker op remained active: drain it boundedly.
        if (!drainHwOpLocked(st, entryEpoch, false, 250u)) {
            st->quiesceTimedOut = true;
            st->quiesceTimeoutEpoch = entryEpoch;
            IOLog("sheng disp standby: early-exit cancel-drain timed out (epoch=%u state=%u mode=%u)\n",
                  entryEpoch, st->state, st->mode);
        }
        publishDisplayQuiescedLocked(st);
        thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
        IOLockUnlock(st->lock);
        return;
    }
    const uint64_t deadline = mach_absolute_time() + timeoutAbs;
    thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    bool timedOut = false;
    while ((isHwOpActive(st) || (st->state != SHENG_DISP_STATE_ASLEEP && st->state != SHENG_DISP_STATE_FAULTED)) &&
           isInSystemSleep(st) && __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE) == entryEpoch) {
        if (mach_absolute_time() >= deadline) {
            timedOut = true;
            break;
        }
        assert_wait_deadline(reinterpret_cast<event_t>(&st->awakeEvent), THREAD_UNINT, deadline);
        IOLockUnlock(st->lock);
        thread_block(THREAD_CONTINUE_NULL);
        IOLockLock(st->lock);
    }
    if (!isInSystemSleep(st) || __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE) != entryEpoch) {
        (void)drainHwOpLocked(st, entryEpoch, true, 250u);
        publishDisplayQuiescedLocked(st);
        IOLockUnlock(st->lock);
        return;
    }
    if (timedOut) {
        st->quiesceTimedOut = true;
        st->quiesceTimeoutEpoch = entryEpoch;
        if (!drainHwOpLocked(st, entryEpoch, false, 250u)) {
            IOLog("sheng disp standby: quiesce cancel-drain timed out (epoch=%u state=%u)\n",
                  entryEpoch, st->state);
        }
        publishDisplayQuiescedLocked(st);
        IOLockUnlock(st->lock);
        return;
    }
    // Only cut panel bias and gate DISP_CC when ASLEEP AND !hwOpActive AND gSleepReplaceGen==0
    // AND both INTF stop (!scanoutActive) and panel SLEEP_IN (panelQuiesced) are confirmed in entryEpoch.
    // Serialize RESET, AVEE and AVDD as one transaction. Only the longer
    // clock drain needs to drop the mutex so wake can cancel it.
    if (!isHwOpActive(st) && !__atomic_load_n(&st->dmaCancelledPending, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&st->dsiResetPendingMask, __ATOMIC_ACQUIRE) &&
        !isClocksGatePartial(st) && __atomic_load_n(&gSleepReplaceGen, __ATOMIC_ACQUIRE) == 0u &&
        sheng_disp_sleep_quiesce_can_power_off(st->state, isScanoutActive(st) ? 1 : 0, isPanelQuiesced(st) ? 1 : 0)) {
        const bool needBiasOff = sheng_panel_power_wanted(1) != 0;
        const bool needGate = st->mode >= SHENG_DISP_MODE_CLKGATE &&
                              !isClocksGated(st) && !isClocksGatePartial(st) &&
                              !(&sheng_dp_dpu_is_active && sheng_dp_dpu_is_active());
        if (needBiasOff || needGate) {
            setHwOpActive(st, true);
            __atomic_store_n(&st->hwOpEpoch, entryEpoch, __ATOMIC_RELEASE);
            __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
            publishDisplayQuiescedLocked(st);
            publishExtClockReady(st);
            if (needBiasOff) (void)sheng_panel_power_off();
            if (needGate) {
                IOLockUnlock(st->lock);
                if (!hwOpAborted(st, entryEpoch) &&
                    !(&sheng_dp_dpu_is_active && sheng_dp_dpu_is_active())) {
                    (void)gateDispCcClocks(st, entryEpoch);
                }
                IOLockLock(st->lock);
            }
            setHwOpActive(st, false);
            __atomic_store_n(&st->hwOpCancelled, false, __ATOMIC_RELEASE);
            thread_wakeup(reinterpret_cast<event_t>(&st->hwOpDoneEvent));
            thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
        }
    }
    publishDisplayQuiescedLocked(st);
    publishExtClockReady(st);
    IOLockUnlock(st->lock);
}

extern "C" void sheng_display_standby_wake_async(void) {
    // Synchronously revoke any in-flight sleep replacement cookie both before AND under st->lock.
    __atomic_store_n(&gSleepReplaceGen, 0u, __ATOMIC_RELEASE);
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st) {
        // R7-M4: null-state OFF (disp-standby=0 dpu-vblank=0 dp<3) still invalidates DPU9 layout
        // unlocked BEFORE reopening gMmioReady=1; gNullStateLock serializes claim/coalesce/publish
        // so overlapping wakes coalesce cleanly and a newer sleep_quiesce_gen() can never be overwritten.
        uint32_t myEpoch = 0u;
        nullStateLock();
        if (__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE) == kDispInitNotRequested) {
            if (__atomic_load_n(&gNullStateSleeping, __ATOMIC_ACQUIRE) == 0u &&
                __atomic_load_n(&gNullStateWakeInvalidating, __ATOMIC_ACQUIRE) != 0u) {
                __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&gExtClockReady, 0u, __ATOMIC_RELEASE);
            } else {
                myEpoch = __atomic_add_fetch(&gNullWakeEpoch, 1u, __ATOMIC_ACQ_REL);
                if (myEpoch == 0u) myEpoch = __atomic_add_fetch(&gNullWakeEpoch, 1u, __ATOMIC_ACQ_REL);
                __atomic_store_n(&gNullStateSleeping, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gNullStateWakeInvalidating, myEpoch, __ATOMIC_RELEASE);
                __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&gExtClockReady, 0u, __ATOMIC_RELEASE);
            }
        }
        nullStateUnlock();
        if (myEpoch != 0u) {
            if (&sheng_dpu9_invalidate_layout) sheng_dpu9_invalidate_layout();
            nullStateLock();
            if (__atomic_load_n(&gState, __ATOMIC_ACQUIRE) == nullptr &&
                __atomic_load_n(&gInitState, __ATOMIC_ACQUIRE) == kDispInitNotRequested &&
                __atomic_load_n(&gNullStateSleeping, __ATOMIC_ACQUIRE) == 0u &&
                __atomic_load_n(&gNullWakeEpoch, __ATOMIC_ACQUIRE) == myEpoch &&
                __atomic_load_n(&gNullStateWakeInvalidating, __ATOMIC_ACQUIRE) == myEpoch) {
                __atomic_store_n(&gNullStateWakeInvalidating, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gMmioReady, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&gStandbyWaitNeeded, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gExtClockReady, 1u, __ATOMIC_RELEASE);
                publishWakeSnapshotLocked(SHENG_DISP_WAKE_NONE);
            }
            nullStateUnlock();
        }
        return;
    }
    if (!st->lock || !st->active) return;
    uint32_t notifyWakeGen = 0u;
    bool notifyPreReplaced = false;
    bool needWorkerWake = false;
    bool kickDeferredStop = false;
    IOLockLock(st->lock);
    const bool wasSleeping = isInSystemSleep(st);
    setInSystemSleep(st, false);
    // Revoke again under st->lock to catch any quiesce that published gSleepReplaceGen while we waited for st->lock.
    __atomic_store_n(&gSleepReplaceGen, 0u, __ATOMIC_RELEASE);
    st->quiesceTimedOut = false;
    st->quiesceTimeoutEpoch = 0u;
    if (isHwOpActive(st)) __atomic_store_n(&st->hwOpCancelled, true, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(&st->sleepReplaceDoneEvent));
    uint32_t wakeEpoch = __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE);
    if (wasSleeping || st->authorizedWakeGen == 0u) {
        wakeEpoch = bumpSleepEpochLocked(st);
        notifyWakeGen = nextNonZeroGen(&gWakeAuthGenSeq);
        notifyPreReplaced = st->preSleepReplaced;
        st->preSleepReplaced = false;
        st->authorizedWakeGen = notifyWakeGen;
        st->wakeLayoutInvalidatePending = true;
        st->wakeLayoutInvalidateOwnerGen = notifyWakeGen;
        __atomic_store_n(&gAuthorizedWakeGen, notifyWakeGen, __ATOMIC_RELEASE);
    } else if (!st->wakeLayoutInvalidatePending) {
        wakeEpoch = bumpSleepEpochLocked(st);
    }
    // R7-M4: keep gMmioReady withdrawn (0) until sheng_dpu9_invalidate_layout() completes unlocked
    // so a concurrent first present in AUDIT/OFF (state==AWAKE) can never fast-flip on stale hasLayout.
    // An overlapping redundant wake while an earlier wake is invalidating MUST NOT clear
    // wakeLayoutInvalidatePending or bump sleepEpoch out from under the owning wake.
    if (notifyWakeGen != 0u || st->wakeLayoutInvalidatePending) {
        __atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);
        publishDisplayQuiescedLocked(st);
    } else {
        // DP can resume while the panel remains asleep with shared clocks on.
        if (!isHwOpActive(st) && !isClocksOffOrPartial(st) &&
            (st->state == SHENG_DISP_STATE_AWAKE ||
             st->state == SHENG_DISP_STATE_FAULTED || st->state == SHENG_DISP_STATE_ASLEEP)) {
            const bool wasReady = sheng_display_standby_mmio_ready();
            sampleAuditLocked(st);
            kickDeferredStop = syncMmioReadyLocked(st, isAuditMmioReady(st)) && !wasReady;
        } else if (st->state != SHENG_DISP_STATE_AWAKE) {
            syncMmioReadyLocked(st, false);
        } else {
            publishDisplayQuiescedLocked(st);
            publishExtClockReady(st);
        }
        // R8-m1: unconditionally wake a started worker when sleep/timeout parking clears so
        // an outstanding wantOff=true after a pre-mutation AWAKE cancel is never stranded.
        if (st->workerStarted) {
            needWorkerWake = true;
        }
    }
    IOLockUnlock(st->lock);
    if (notifyWakeGen != 0u) {
        if (&sheng_dpu9_invalidate_layout) sheng_dpu9_invalidate_layout();
        bool ownerRevalidated = false;
        IOLockLock(st->lock);
        if (!isInSystemSleep(st) &&
            __atomic_load_n(&st->sleepEpoch, __ATOMIC_ACQUIRE) == wakeEpoch &&
            st->authorizedWakeGen == notifyWakeGen &&
            st->wakeLayoutInvalidateOwnerGen == notifyWakeGen) {
            ownerRevalidated = true;
            st->wakeLayoutInvalidatePending = false;
            st->wakeLayoutInvalidateOwnerGen = 0u;
            if (!isHwOpActive(st) && !isClocksOffOrPartial(st) &&
                (st->state == SHENG_DISP_STATE_AWAKE ||
                 st->state == SHENG_DISP_STATE_FAULTED || st->state == SHENG_DISP_STATE_ASLEEP)) {
                sampleAuditLocked(st);
                kickDeferredStop = syncMmioReadyLocked(st, isAuditMmioReady(st));
            } else if (st->state != SHENG_DISP_STATE_AWAKE) {
                syncMmioReadyLocked(st, false);
            } else {
                publishDisplayQuiescedLocked(st);
                publishExtClockReady(st);
            }
            if (st->workerStarted) {
                needWorkerWake = true;
            }
            thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
        }
        IOLockUnlock(st->lock);
        if (!ownerRevalidated) return;
    }
    // Wake the worker first. The framebuffer recovery callback may wait on
    // the work-loop gate held by a first flip waiting on awakeEvent.
    if (needWorkerWake) {
        thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    }
    if (kickDeferredStop && &sheng_dpu9_kick_deferred_stop) sheng_dpu9_kick_deferred_stop();
    if (notifyWakeGen && &native_legacy_display_note_system_wake_recovery) {
        native_legacy_display_note_system_wake_recovery(notifyWakeGen, notifyPreReplaced);
    }
}

extern "C" uint32_t sheng_display_standby_sleep_replace_gen(void) {
    return __atomic_load_n(&gSleepReplaceGen, __ATOMIC_ACQUIRE);
}

extern "C" bool sheng_display_standby_is_quiesced(void) {
    return __atomic_load_n(&gDisplayQuiesced, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool sheng_display_standby_hw_busy(void) {
    return __atomic_load_n(&gDisplayHwBusy, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool sheng_display_standby_unsafe(void) {
    if (__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE) == kDispInitFailed) return true;
    return __atomic_load_n(&gDisplayUnsafe, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool sheng_display_standby_active_requires_quiesce(void) {
    return __atomic_load_n(&gActiveStandbyRequiresQuiesce, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" uint32_t sheng_display_standby_wake_gen(void) {
    return __atomic_load_n(&gAuthorizedWakeGen, __ATOMIC_ACQUIRE);
}

extern "C" bool sheng_display_standby_clocks_gated(void) {
    return __atomic_load_n(&gClocksGating, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool sheng_display_standby_mmio_enter(void) {
    return mmioEnter();
}

extern "C" void sheng_display_standby_mmio_exit(void) {
    mmioExit();
}

// Strong provider consumed by Adreno740 dispatchWithScanoutWait() (weak fallback in NativeAdrenoUserClient.cpp).
extern "C" bool native_adreno_display_wake_info(struct NativeAdrenoDisplayWakeInfo *out) {
    if (!out) return false;
    if (__builtin_expect(__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u, 0)) {
        out->done_abs = 0u;
        out->gen = 0u;
        out->state = SHENG_DISP_WAKE_CANCEL;
        return true;
    }
    for (unsigned attempt = 0; attempt < 32u; ++attempt) {
        const uint32_t s1 = __atomic_load_n(&gWakeSeq, __ATOMIC_ACQUIRE);
        if (s1 & 1u) continue;
        const uint32_t state = __atomic_load_n(&gWakeState, __ATOMIC_RELAXED);
        const uint32_t gen = __atomic_load_n(&gWakeGen, __ATOMIC_RELAXED);
        const uint64_t doneAbs = __atomic_load_n(&gWakeDoneAbs, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t s2 = __atomic_load_n(&gWakeSeq, __ATOMIC_RELAXED);
        if (s1 == s2) {
            if (__builtin_expect(__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u, 0)) {
                out->done_abs = 0u;
                out->gen = 0u;
                out->state = SHENG_DISP_WAKE_CANCEL;
                return true;
            }
            out->done_abs = doneAbs;
            out->gen = gen;
            out->state = state;
            return true;
        }
    }
    out->done_abs = 0u;
    out->gen = 0u;
    out->state = SHENG_DISP_WAKE_CONTENDED;
    return false;
}

extern "C" int sheng_dpu_vblank_register(void (*cb)(void *), void *ctx) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->vblankEnabled || !st->vblankLock) return -1;
    const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
    st->vblankCtx = ctx;
    st->vblankCb = cb;
    IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    return 0;
}

extern "C" void sheng_dpu_vblank_arm(bool enable) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->vblankEnabled) return;
    const uint32_t want = enable ? 1u : 0u;
    auto applyArm = [&]() {
        const uint32_t prev = __atomic_exchange_n(&st->vblankWanted, want, __ATOMIC_ACQ_REL);
        if (__atomic_load_n(&st->vblankSuspended, __ATOMIC_ACQUIRE) != 0u ||
            !st->extIrqReady || !st->irqRegsAccessible || isClocksOffOrPartial(st)) return;
        if (prev != want) {
            vblankApplyHwLocked(st, enable);
        } else if (enable && st->mdp.va &&
                   __atomic_load_n(&st->vblankFaulted, __ATOMIC_ACQUIRE) == 0u &&
                   (rd32(st->mdp.va, SHENG_DISP_MDP_INTR_EN) & SHENG_DISP_MDP_IRQ_INTF1_VSYNC) == 0u) {
            // Self-heal if MDP_INTR_EN lost the INTF1 VSYNC enable bit while vblankWanted remained 1.
            vblankApplyHwLocked(st, true);
        }
    };
    if (st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        applyArm();
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    } else {
        applyArm();
    }
}

extern "C" uint64_t sheng_dpu_vblank_last_abs(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    return st ? __atomic_load_n(&st->lastVblankAbs, __ATOMIC_ACQUIRE) : 0ull;
}

extern "C" void sheng_ext_vblank_register(void (*cb)(uint64_t, uint64_t, void *), void *ctx) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->vblankLock) return;
    const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
    if (cb || !ctx || ctx == st->extVblankCtx) {
        st->extVblankCtx = cb ? ctx : nullptr;
        st->extVblankCb = cb;
    }
    IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    // Unregistration runs in thread context. An IRQ may have copied the
    // registration and dropped vblankLock without scheduling its timer yet.
    if (!cb) {
        while (__atomic_load_n(&st->extVblankInFlight, __ATOMIC_ACQUIRE)) IOSleep(1);
    }
}

extern "C" void sheng_ext_vblank_enable(bool on) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->vblankLock || !st->mdp.va) return;
    const uint32_t bits = kExtIrqBits;
    auto apply = [&]() {
        __atomic_store_n(&st->extVblankWanted, on ? 1u : 0u, __ATOMIC_RELEASE);
        if (!st->extIrqReady || !st->irqRegsAccessible || isClocksOffOrPartial(st) ||
            __atomic_load_n(&st->vblankFaulted, __ATOMIC_ACQUIRE) != 0u) return;
        const uint32_t cur = rd32(st->mdp.va, SHENG_DISP_MDP_INTR_EN);
        if (on) {
            __atomic_store_n(&st->extUnderrunCount, 0u, __ATOMIC_RELAXED);
            wr32(st->mdp.va, SHENG_DISP_MDP_INTR_CLEAR, bits);
            wr32(st->mdp.va, SHENG_DISP_MDP_INTR_EN, cur | bits);
        } else {
            wr32(st->mdp.va, SHENG_DISP_MDP_INTR_EN, cur & ~bits);
            wr32(st->mdp.va, SHENG_DISP_MDP_INTR_CLEAR, bits);
        }
    };
    if (st->vblankLock) {
        const IOInterruptState is = IOSimpleLockLockDisableInterrupt(st->vblankLock);
        apply();
        IOSimpleLockUnlockEnableInterrupt(st->vblankLock, is);
    } else {
        apply();
    }
}

extern "C" uint32_t sheng_ext_vblank_count(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    return st ? __atomic_load_n(&st->extVblankCount, __ATOMIC_ACQUIRE) : 0u;
}

extern "C" uint32_t sheng_ext_underrun_count(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    return st ? __atomic_load_n(&st->extUnderrunCount, __ATOMIC_ACQUIRE) : 0u;
}

extern "C" unsigned sheng_display_standby_diag_row(unsigned index, char *row, unsigned size) {
    if (!row || !size || index >= SHENG_DISP_STANDBY_DIAG_ROWS) return 0u;
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st) return 0u;
    sheng_disp_standby_audit copy = {};
    if (st->lock) {
        IOLockLock(st->lock);
        // R7-M2: serve cached telemetry without live MMIO reads or touching worker-mutated audit while hwOpActive.
        if (index == 0u && st->active && !isHwOpActive(st)) {
            sampleAuditLocked(st);
            syncMmioReadyLocked(st, isAuditMmioReady(st));
            st->cachedRow = st->audit;
        }
        copy = st->active ? st->cachedRow : st->audit;
        IOLockUnlock(st->lock);
    } else {
        copy = st->audit;
    }
    return sheng_disp_standby_format_row(&copy, index, row, size);
}

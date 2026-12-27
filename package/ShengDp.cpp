// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi Pad 6S Pro (sheng / SM8550) USB-C DisplayPort Alt-Mode driver.
//   - Phase 1 (dp>=1): PMIC GLINK AltMode (owner 32780), FSA4480 SBU AUX switch (shared i2c_hub_2),
//     PS5169 retimer / QMP v6 Combo DP PHY coordination, DISPCC AUX clock, polled DPTX0 AUX/DPCD/EDID.
//   - Phase 2 (dp>=2 or ctrl=4): QMP v6 DP SERDES PLL, SM8550 v5/v6 swing & pre-emphasis,
//     DISPCC DPTX0 link/pixel0 clocks, DP 1.4 CR+EQ Link Training, MSA/TU/MVID/NVID, P0 hardware TPG.
//   - Phase 3 (dp>=3): SM8550 DPU 9.0 CTL_1/INTF_0 scanout pipeline & ShengExternalDisplay hotplug.
// Strictly gated behind boot-arg dp=<1|2|3>; zero side effects when unset or 0.

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "ShengDp.h"
#include "ShengDisplayStandby.h"
#include "ShengDpCore.h"
#include "ShengQmpDpTables.h"

#ifdef __APPLE__
#define SHENG_DP_RO_CONST __attribute__((section("__DATA_CONST,__const")))
#else
#define SHENG_DP_RO_CONST
#endif

extern "C" {
int sheng_i2c_hub2_xfer(uint8_t addr, uint8_t reg, uint8_t *val, int is_write) __attribute__((weak_import));
int qcom_ps5169_set_mode(uint8_t mode, bool reverse, uint16_t *outId) __attribute__((weak_import));
int qcom_qmp_set_dp_mode(bool dpActive, bool fourLane, bool reverse) __attribute__((weak_import));
void sheng_ext_vblank_enable(bool on) __attribute__((weak_import));
uint32_t sheng_ext_vblank_count(void) __attribute__((weak_import));
uint32_t sheng_ext_underrun_count(void) __attribute__((weak_import));
void sheng_ext_recover_scanout(void) __attribute__((weak_import));
void sheng_ext_display_stats(uint32_t out[12]) __attribute__((weak_import));
bool native_dpu_ubwc_ready(void) __attribute__((weak_import));
uint32_t native_dpu_ubwc_hbb(void) __attribute__((weak_import));
bool sheng_dpu9_release_dma45(void) __attribute__((weak_import));
void sheng_battery_pan_reenable(void) __attribute__((weak_import));
}

namespace {

struct RegPair {
    uint16_t off;
    uint8_t val;
};

// Linux drivers/phy/qualcomm/phy-qcom-qmp-combo.c: qmp_v4_dp_aux_init (sm8550_usb3dpphy_cfg).
static const RegPair kQmpV4AuxCfg[10] SHENG_DP_RO_CONST = {
    {SHENG_QMP_DP_PHY_AUX_CFG0, 0x00u},
    {SHENG_QMP_DP_PHY_AUX_CFG1, 0x13u},
    {SHENG_QMP_DP_PHY_AUX_CFG2, 0xa4u},
    {SHENG_QMP_DP_PHY_AUX_CFG3, 0x00u},
    {SHENG_QMP_DP_PHY_AUX_CFG4, 0x0au},
    {SHENG_QMP_DP_PHY_AUX_CFG5, 0x26u},
    {SHENG_QMP_DP_PHY_AUX_CFG6, 0x0au},
    {SHENG_QMP_DP_PHY_AUX_CFG7, 0x03u},
    {SHENG_QMP_DP_PHY_AUX_CFG8, 0xb7u},
    {SHENG_QMP_DP_PHY_AUX_CFG9, 0x03u},
};

static const uint8_t kAuxCfg1Cal[3] SHENG_DP_RO_CONST = {0x13u, 0x23u, 0x1du};

struct MmioWin {
    IOMemoryMap *map;
    uintptr_t va;
};

struct ShengDpState {
    IOLock *lock;
    MmioWin gcc39;
    MmioWin qmpPhy;
    MmioWin dispCc;
    MmioWin dpMmio;
    MmioWin mdss;

    uint8_t dpLevel; // 1=AUX/EDID, 2=Link+TPG, 3=Full DPU+ExternalDisplay
    bool dirty;
    bool quiescePending; // Poll shutdown even when no activation is scheduled.
    bool modeRestartFailed;
    bool reprobeReq;
    bool reprobeRetry; // Automatic forced-probe retry bound to attachGen.
    bool reprobeInFlight; // Explicit reprobeReq captured across unlocked window.
    bool reprobeRetryInFlight; // Attachment-scoped reprobeRetry captured across unlocked window.
    uint64_t reprobeInFlightGen;
    bool forcedPlugActive; // Current plug came from an HPD-low forced probe; preserve across plug retry.
    bool diagProbeReq;
    bool teardownReq;
    uint64_t teardownReqGen;
    bool teardownRetrying; // Retrying a previously captured explicit off; preserve newer revival controls.
    bool teardownInFlight;
    uint64_t teardownInFlightGen;
    bool tpgOnReq;
    bool tpgOnInFlight;
    uint64_t tpgCtrlSeq; // Monotonic sequence bumped by explicit TPG/off controls (3/4/5).
    uint64_t tpgOnInFlightSeq;
    uint64_t explicitOffSeq; // Monotonic sequence bumped by fresh control(1,3) explicit off.
    bool tpgOffReq;
    bool tpgOffAccepted; // Discovery clears the TPG snapshot before a retry.
    enum TpgReviveKind : uint8_t { TpgReviveNone = 0u, TpgReviveExhausted = 1u, TpgReviveExplicitOff = 2u };
    TpgReviveKind tpgReviveKind;
    uint64_t tpgReviveGen;
    bool toggleLaneMapReq;
    bool cycleModeReq;
    bool cycleModeDeferred; // Unapplied control(1,7) awaiting next eligible discovery on attachGen.
    uint64_t cycleModeDeferredGen;
    bool explicitModePending; // One-shot control(1,7) mode selection awaiting frontend plug activation.
    uint64_t explicitModeGen;
    ShengDpTiming explicitMode;
    bool liveDisplayWithdrawn; // Live display was disconnected for a pending TPG-on not yet committed.
    uint64_t liveDisplayWithdrawnGen;
    uint64_t liveDisplayGen; // attachGen that established the currently live display.

    enum RcgUpdate : uint8_t { RcgIdle, RcgPending, RcgReparentPending };
    RcgUpdate auxRcgUpdatePending;
    RcgUpdate linkRcgUpdatePending;
    RcgUpdate pixelRcgUpdatePending;
    bool auxClkOn;
    bool linkClkOn; // Own LINK_RCG from the first PLL vote until confirmed reparent.
    bool linkBranchOwned;
    bool intfBranchOwned;
    bool linkClksReady; // LINK register access requires both enable acknowledgments.
    bool pixelClkOn;
    bool pixelClkOffPending; // P0 access is unsafe until shutdown completes and the clock is enabled again.
    bool clkSetupInProgress; // True while initial AUX/pixel clock setup is actively polling/writing hardware.
    bool phyAuxReady;
    bool phyAuxRoutingValid;
    bool phyAuxFourLane;
    bool phyAuxReverse;
    bool phyPowered;
    bool dpuActive;
    bool dpuStopping; // detach submitted, ownership retained until the last poll succeeds
    bool dpuDetachLatched; // Stage 1 pipe/LM detach latched while INTF_0 stayed attached
    bool dpuCtlResetPending; // Stage 2 CTL_SW_RESET issued, awaiting bit 0 clear
    uint8_t dpuStopTimeoutLogged; // bit 0: stop poll timeout, bit 1: reset poll timeout
    bool dpuDual;
    bool dpuUbwcActive;
    volatile uint32_t dpuActiveFlag;
    volatile uint32_t dpActiveFlag;
    bool systemSleeping;
    bool wakePending;
    uint64_t wakePendingSeq;
    uint64_t pmEpoch;
    bool extClockDemanded;
    bool usbMuxTeardownPending;
    bool auxTeardownPending;
    bool pmTeardownPending;
    bool pmTeardownUsbOnly;
    bool pmTeardownReverse;
    uint64_t pmTeardownGen;
    bool routingExhausted;
    uint64_t routingExhaustedGen;
    bool explicitOff;
    uint64_t explicitOffGen;
    bool appliedActive;
    bool appliedFourLane;
    bool appliedReverse;
    uint32_t dpuWidth;
    uint32_t dpuHeight;
    uint32_t dpuIova;
    uint32_t dpuStride;
    uint32_t dpuLinearFetchCfg;
    uint8_t auxCfgIdx;
    uint8_t fsaCurEnable;
    bool fsaProbed;
    uint8_t laneMap; // SHENG_DP_LANE_MAP_STRAIGHT (0xe4) or REVERSED (0x1b)
    unsigned modeIdx;
    int lastCtrl;

    uint32_t irqWaitedMs;    // how long an HPD pulse has been looked at without a verdict, 0 none pending
    bool dpuRestarting;      // the display stopped its scanout to start it again in another mode
    bool keepValid;          // keepMode was shown by the display of keepEdid, and the cable has been attached since
    bool keepResumed;        // it was brought back after a lost link
    bool resumeTaken;
    bool keepResetBlocked;   // PAN link reset broke attachment continuity until fresh discovery completes
    uint64_t keepSince;      // when it was started
    ShengDpTiming keepMode;
    uint8_t keepEdid[128];

    ShengDpHotplugCb hotplugCb;
    void *hotplugCtx;
    bool linkReady; // The current link can be replayed to a new registration.
    bool serviceReplacePending; // A delayed service stop invalidated that link.
    bool plugPending;     // Callback captured, still waiting for the first successful start.
    bool hotplugReported; // A started display is owed a disconnect, even between modes.
    static constexpr unsigned kMaxStartRetries = 3;
    unsigned startRetries;
    uint64_t hotplugGeneration;
    uint64_t attachGen;
    uint64_t extClockDemandGen;
    unsigned hotplugInFlight;

    ShengDpAltmodeEvent alt;
    uint8_t dpcdRaw[16];
    uint8_t edidRaw[512];
    ShengDpStatusSnapshot snap;
};

// Keep static __DATA minimal; ShengDpState is allocated with IOMallocData when dp>=1.
static ShengDpState *volatile gDp = nullptr;
static volatile uint32_t gDpLevel = 0u;
static volatile uint32_t gDpSleepQuiesceFailed = 0u;
static volatile uint32_t gDpHwOwned = 0u;
static volatile uint32_t gPanEnSent = 0u;
static volatile uint32_t gPanEnAcked = 0u;
static volatile uint32_t gPanEnRetries = 0u;
static volatile uint32_t gPanRxCount = 0u;
static volatile uint32_t gPanAckSent = 0u;
static volatile uint32_t gPanLastOp = 0u;
static volatile uint32_t gPanLastLen = 0u;
static volatile uint32_t gPanLastRes = 0u;
static volatile uint32_t gEarlyAltValid = 0u;
static ShengDpAltmodeEvent gEarlyAlt = {};

inline uint32_t rd32(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + off);
}

inline void wr32(uintptr_t base, uint32_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

bool waitMask(uintptr_t base, uint32_t off, uint32_t mask, uint32_t want, unsigned tries, unsigned delayUs) {
    for (unsigned i = 0; i < tries; ++i) {
        if ((rd32(base, off) & mask) == want) return true;
        IODelay(delayUs);
    }
    return (rd32(base, off) & mask) == want;
}

bool mapWin(MmioWin &w, uint64_t pa, uint64_t size) {
    if (w.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, size);
    if (!mem) return false;
    w.map = mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    mem->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0u;
    return w.va != 0u;
}

uint32_t dpBootArgLevel() {
    unsigned v = 0u;
    return (PE_parse_boot_argn("dp", &v, sizeof(v)) && v != 0u) ? (v > 3u ? 3u : v) : 0u;
}

// ---- Board I2C: FSA4480 SBU AUX switch over shared i2c_hub_2 ----

bool fsaReadReg(uint8_t reg, uint8_t *out) {
    if (!&sheng_i2c_hub2_xfer || !out) return false;
    return sheng_i2c_hub2_xfer(SHENG_FSA4480_I2C_ADDR, reg, out, 0) == 0;
}

bool fsaWriteReg(uint8_t reg, uint8_t val) {
    if (!&sheng_i2c_hub2_xfer) return false;
    return sheng_i2c_hub2_xfer(SHENG_FSA4480_I2C_ADDR, reg, &val, 1) == 0;
}

bool fsaEnsureProbed(ShengDpState *st) {
    if (st->fsaProbed) return st->snap.fsa_ok != 0u;
    uint8_t id = 0u, en = 0u;
    const bool okId = fsaReadReg(SHENG_FSA4480_REG_DEVICE_ID, &id);
    const bool okEn = okId && fsaReadReg(SHENG_FSA4480_REG_SWITCH_ENABLE, &en);
    st->fsaProbed = okId;
    st->snap.fsa_ok = okId ? 1u : 0u;
    st->snap.fsa_id = id;
    if (okEn) st->fsaCurEnable = en;
    else st->fsaCurEnable = (uint8_t)(SHENG_FSA4480_ENABLE_DEVICE | SHENG_FSA4480_ENABLE_USB);
    return okId;
}

bool fsaConfigure(ShengDpState *st, bool dpActive, bool reverse) {
    if (!fsaEnsureProbed(st)) return false;
    ShengDpFsaPlan plan;
    sheng_dp_plan_fsa4480(dpActive ? 1 : 0, reverse ? 1 : 0, st->fsaCurEnable, &plan);
    if (plan.need_pre_disable) {
        if (!fsaWriteReg(SHENG_FSA4480_REG_SWITCH_ENABLE, plan.pre_enable)) return false;
        IODelay(40);
    }
    if (!fsaWriteReg(SHENG_FSA4480_REG_SWITCH_SELECT, plan.sel)) return false;
    if (!fsaWriteReg(SHENG_FSA4480_REG_SWITCH_ENABLE, plan.enable)) return false;
    if (plan.need_post_delay) IODelay(20);
    st->fsaCurEnable = plan.enable;
    return true;
}

// ---- SM8550 DISPCC DPTX0 clocks (dispcc-sm8550.c) ----

bool dispccBranch(uintptr_t cc, uint32_t cbcrOff, bool enable) {
    uint32_t v = rd32(cc, cbcrOff);
    if (enable) {
        v |= 1u;
        wr32(cc, cbcrOff, v);
        return waitMask(cc, cbcrOff, 1u << 31, 0u, 2000, 5);
    }
    v &= ~1u;
    wr32(cc, cbcrOff, v);
    return true;
}

bool dispccUpdateRcg(uintptr_t cc, uint32_t cmdOff, uint32_t cfg, ShengDpState::RcgUpdate &pending) {
    // The RCG accepts only one UPDATE at a time. Leave CFG untouched until
    // the old command drains. Only an oscillator UPDATE can finish rollback.
    if (!waitMask(cc, cmdOff, 1u, 0u, 2000, 5)) {
        if (!pending) pending = ShengDpState::RcgPending;
        return false;
    }
    const bool reparented = pending == ShengDpState::RcgReparentPending;
    pending = ShengDpState::RcgIdle;
    if (reparented && !cfg) return true;

    wr32(cc, cmdOff + 4u, cfg);
    pending = cfg ? ShengDpState::RcgPending : ShengDpState::RcgReparentPending;
    wr32(cc, cmdOff, rd32(cc, cmdOff) | 1u);
    if (!waitMask(cc, cmdOff, 1u, 0u, 2000, 5)) return false;
    pending = ShengDpState::RcgIdle;
    return true;
}

bool dpHwPoweredLocked(const ShengDpState *st) {
    return st->quiescePending || st->clkSetupInProgress || st->dpuActive || st->dpuStopping ||
           st->pixelClkOn || st->pixelClkOffPending ||
           st->pixelRcgUpdatePending != ShengDpState::RcgIdle ||
           st->linkClkOn || st->linkRcgUpdatePending != ShengDpState::RcgIdle ||
           st->auxClkOn || st->auxRcgUpdatePending != ShengDpState::RcgIdle ||
           st->phyPowered || st->phyAuxReady;
}

void syncDpHwOwnedLocked(const ShengDpState *st) {
    const bool owned = st && dpHwPoweredLocked(st);
    __atomic_store_n(&gDpHwOwned, owned ? 1u : 0u, __ATOMIC_RELEASE);
    if (!owned) {
        __atomic_store_n(&gDpSleepQuiesceFailed, 0u, __ATOMIC_RELEASE);
    }
}

bool dispccDisableAuxClk(ShengDpState *st) {
    if (!st->auxClkOn) return true;
    if (!st->dispCc.va) return false;
    const uintptr_t cc = st->dispCc.va;
    dispccBranch(cc, SHENG_DISPCC_DPTX0_AUX_CBCR, false);
    const bool off = waitMask(cc, SHENG_DISPCC_DPTX0_AUX_CBCR, 1u << 31, 1u << 31, 200, 5);
    st->snap.disp_aux_cbcr = rd32(cc, SHENG_DISPCC_DPTX0_AUX_CBCR);
    if (!off) {
        syncDpHwOwnedLocked(st);
        return false;
    }
    st->auxClkOn = false;
    syncDpHwOwnedLocked(st);
    return true;
}

bool dispccEnableAuxClk(ShengDpState *st) {
    if (!mapWin(st->dispCc, SHENG_DISPCC_BASE, SHENG_DISPCC_SIZE)) return false;
    const uintptr_t cc = st->dispCc.va;
    // B1-B: publish DP hardware ownership BEFORE the first GDSC/RCG write or UPDATE poll so
    // a direct prepare() observing a stalled initial AUX setup never drops MMCX/MM1 under it.
    st->clkSetupInProgress = true;
    syncDpHwOwnedLocked(st);
    // Internal DSI owns MDSS_GDSC; verify it is on and never turn it off.
    uint32_t gdsc = rd32(cc, SHENG_DISPCC_MDSS_GDSC);
    if (!(gdsc & (1u << 31))) {
        wr32(cc, SHENG_DISPCC_MDSS_GDSC, (gdsc & ~1u) | (1u << 11));
        waitMask(cc, SHENG_DISPCC_MDSS_GDSC, 1u << 31, 1u << 31, 2000, 50);
        gdsc = rd32(cc, SHENG_DISPCC_MDSS_GDSC);
    }
    st->snap.disp_gdsc = gdsc;
    if (!(gdsc & (1u << 31))) {
        st->clkSetupInProgress = false;
        syncDpHwOwnedLocked(st);
        return false;
    }
    if (!dispccUpdateRcg(cc, SHENG_DISPCC_DPTX0_AUX_RCG, 0u, st->auxRcgUpdatePending)) {
        st->clkSetupInProgress = false;
        syncDpHwOwnedLocked(st);
        return false;
    }
    // Track AUX branch ownership from the first enable write until verified CLK_OFF on disable.
    st->auxClkOn = true;
    st->clkSetupInProgress = false;
    syncDpHwOwnedLocked(st);
    const bool ok = dispccBranch(cc, SHENG_DISPCC_DPTX0_AUX_CBCR, true);
    st->snap.disp_aux_cbcr = rd32(cc, SHENG_DISPCC_DPTX0_AUX_CBCR);
    return ok;
}

bool dispccEnableLinkClks(ShengDpState *st) {
    if (!st->dispCc.va || st->linkClkOn || st->linkRcgUpdatePending) return false;
    const uintptr_t cc = st->dispCc.va;
    // Each write may take effect even if its acknowledgment times out.
    st->linkClkOn = true;
    syncDpHwOwnedLocked(st);
    // disp_cc_parent_map_7: src=1 = P_DP0_PHY_PLL_LINK_CLK
    if (!dispccUpdateRcg(cc, SHENG_DISPCC_DPTX0_LINK_RCG, 1u << 8, st->linkRcgUpdatePending)) return false;
    st->linkBranchOwned = true;
    if (!dispccBranch(cc, SHENG_DISPCC_DPTX0_LINK_CBCR, true)) return false;
    st->intfBranchOwned = true;
    if (!dispccBranch(cc, SHENG_DISPCC_DPTX0_INTF_CBCR, true)) return false;
    st->linkClksReady = true;
    return true;
}

bool dispccDisablePixelClk(ShengDpState *st) {
    // An enable write may have landed even when CLK_OFF never cleared.
    // Keep the PLL pinned through both acknowledgments, including on rollback.
    st->pixelClkOffPending = true;
    syncDpHwOwnedLocked(st);
    if (!st->dispCc.va) return false;
    const uintptr_t cc = st->dispCc.va;
    dispccBranch(cc, SHENG_DISPCC_DPTX0_PIXEL0_CBCR, false);
    if (!waitMask(cc, SHENG_DISPCC_DPTX0_PIXEL0_CBCR, 1u << 31, 1u << 31, 200, 5)) return false;
    if (!dispccUpdateRcg(cc, SHENG_DISPCC_DPTX0_PIXEL0_RCG, 0u, st->pixelRcgUpdatePending)) return false;
    st->pixelClkOn = st->pixelClkOffPending = false;
    syncDpHwOwnedLocked(st);
    return true;
}

bool dispccDisableLinkClks(ShengDpState *st) {
    if ((st->pixelClkOn || st->pixelClkOffPending || st->pixelRcgUpdatePending) && !dispccDisablePixelClk(st)) return false;
    if (!st->linkClkOn && !st->linkRcgUpdatePending) return true;
    if (!st->dispCc.va) return false;
    const uintptr_t cc = st->dispCc.va;
    st->linkClksReady = false;
    __asm__ volatile("dsb sy" ::: "memory");
    if (st->intfBranchOwned) dispccBranch(cc, SHENG_DISPCC_DPTX0_INTF_CBCR, false);
    if (st->linkBranchOwned) dispccBranch(cc, SHENG_DISPCC_DPTX0_LINK_CBCR, false);
    if (st->intfBranchOwned && waitMask(cc, SHENG_DISPCC_DPTX0_INTF_CBCR, 1u << 31, 1u << 31, 200, 5))
        st->intfBranchOwned = false;
    if (st->linkBranchOwned && waitMask(cc, SHENG_DISPCC_DPTX0_LINK_CBCR, 1u << 31, 1u << 31, 200, 5))
        st->linkBranchOwned = false;
    if (st->intfBranchOwned || st->linkBranchOwned) return false;
    if (!dispccUpdateRcg(cc, SHENG_DISPCC_DPTX0_LINK_RCG, 0u, st->linkRcgUpdatePending)) return false;
    st->linkClkOn = false;
    syncDpHwOwnedLocked(st);
    return true;
}

bool dispccEnablePixelClk(ShengDpState *st, uint32_t pclkHalfKhz, uint32_t linkRateKhz) {
    if (!st->dispCc.va || !pclkHalfKhz || st->pixelClkOffPending || st->pixelRcgUpdatePending) return false;
    const uintptr_t cc = st->dispCc.va;
    // disp_cc_parent_map_4: src=2 = P_DP0_PHY_PLL_VCO_DIV_CLK (RBR: 810 MHz, HBR/HBR2/HBR3: 1350 MHz)
    const uint32_t vcoDivKhz = (linkRateKhz == 162000u) ? 810000u : 1350000u;
    uint32_t m = 1u, n = 1u;
    sheng_dp_rational_approx(pclkHalfKhz, vcoDivKhz, 0xffffu, 0xffffu, &m, &n);
    if (m > n) m = n;

    uint32_t cfg = (2u << 8) | 0u; // src=2, hid_div=0 (/1)
    st->clkSetupInProgress = true;
    syncDpHwOwnedLocked(st);
    if (m != n) {
        cfg |= (2u << 12); // DUAL_EDGE MND mode
        wr32(cc, SHENG_DISPCC_DPTX0_PIXEL0_RCG + 0x08u, m);
        wr32(cc, SHENG_DISPCC_DPTX0_PIXEL0_RCG + 0x0cu, (~(n - m)) & 0xffffu);
        wr32(cc, SHENG_DISPCC_DPTX0_PIXEL0_RCG + 0x10u, (~n) & 0xffffu);
    } else {
        wr32(cc, SHENG_DISPCC_DPTX0_PIXEL0_RCG + 0x08u, 0u);
        wr32(cc, SHENG_DISPCC_DPTX0_PIXEL0_RCG + 0x0cu, 0u);
        wr32(cc, SHENG_DISPCC_DPTX0_PIXEL0_RCG + 0x10u, 0u);
    }
    if (!dispccUpdateRcg(cc, SHENG_DISPCC_DPTX0_PIXEL0_RCG, cfg, st->pixelRcgUpdatePending) ||
        !dispccBranch(cc, SHENG_DISPCC_DPTX0_PIXEL0_CBCR, true)) {
        dispccDisablePixelClk(st);
        st->clkSetupInProgress = false;
        syncDpHwOwnedLocked(st);
        return false;
    }
    st->snap.pixel_m = m;
    st->snap.pixel_n = n;
    st->pixelClkOn = true;
    st->clkSetupInProgress = false;
    syncDpHwOwnedLocked(st);
    return true;
}

// ---- SM8550 QMP v6 Combo DP PHY (AUX + PLL + Swing/Pre-emphasis) ----

void phyWriteTbl(uintptr_t base, const ShengQmpDpRegPair *tbl, size_t n) {
    for (size_t i = 0; i < n; ++i) wr32(base, tbl[i].off, tbl[i].val);
}

bool dpQuiesceLinkLocked(ShengDpState *st, bool keepAux);

bool phyAuxInit(ShengDpState *st, bool fourLane, bool reverse) {
    // R14-M1: invalidate cached routing before any QMP/PHY programming so a midway failure
    // can never leave stale cached lane/orientation accepted by a subsequent HPD-low shortcut.
    st->phyAuxRoutingValid = false;
    if (!mapWin(st->gcc39, SHENG_GCC_USB3_COM_AUX_PA, 0x1000u) ||
        !mapWin(st->qmpPhy, SHENG_QMP_PHY_BASE, SHENG_QMP_PHY_SIZE) ||
        !mapWin(st->dpMmio, SHENG_DP_MMIO_BASE, SHENG_DP_MMIO_SIZE)) {
        return false;
    }
    // Never assert DP_PHY_CTRL SW_RESET_PLL or power down PHY lanes while DISPCC link/pixel0
    // clocks are still running and parented to the DP PHY PLL (causes SM8550 MDSS NOC hang).
    if (st->dpuActive || st->pixelClkOn || st->pixelClkOffPending || st->linkClkOn || st->phyPowered ||
        st->auxRcgUpdatePending || st->linkRcgUpdatePending || st->pixelRcgUpdatePending) {
        if (!dpQuiesceLinkLocked(st, true)) return false;
    }
    if (&qcom_qmp_set_dp_mode) {
        if (qcom_qmp_set_dp_mode(true, fourLane, reverse) != 0) return false;
    }
    st->snap.usb_com_aux = rd32(st->gcc39.va, SHENG_GCC_USB3_COM_AUX_OFF);
    if (st->snap.usb_com_aux & (1u << 31)) return false;

    const uintptr_t ahb = st->dpMmio.va + SHENG_DP_AHB_OFF;
    st->snap.dp_hw_version = rd32(ahb, SHENG_DP_HW_VERSION);

    wr32(ahb, SHENG_DP_PHY_CTRL, 0x5u); // SW_RESET | SW_RESET_PLL
    IODelay(1000);
    wr32(ahb, SHENG_DP_PHY_CTRL, 0x0u);

    const uintptr_t serdes = st->qmpPhy.va + SHENG_QMP_DP_SERDES_OFF;
    const uintptr_t dpPhy  = st->qmpPhy.va + SHENG_QMP_DP_PHY_OFF;
    wr32(dpPhy, SHENG_QMP_DP_PHY_PD_CTL, 0x67u);
    wr32(serdes, SHENG_QMP_SERDES_BIAS_CLKBUF, 0x17u);
    for (unsigned i = 0; i < 10u; ++i) wr32(dpPhy, kQmpV4AuxCfg[i].off, kQmpV4AuxCfg[i].val);
    wr32(dpPhy, SHENG_QMP_DP_PHY_AUX_INT_MASK, 0x1fu);
    st->phyAuxReady = true;
    st->phyAuxRoutingValid = true;
    st->phyAuxFourLane = fourLane;
    st->phyAuxReverse = reverse;
    // R13-M1 / R14-M1 / R17-m2 / R20-M1: fresh QMP/mux/AUX initialization supersedes any earlier
    // interrupted teardown, exhausted routing, or explicit-off state.
    st->usbMuxTeardownPending = false;
    st->auxTeardownPending = false;
    st->pmTeardownPending = false;
    st->routingExhausted = false;
    st->explicitOff = false;
    syncDpHwOwnedLocked(st);
    return true;
}

void phyCalibrateAux(ShengDpState *st) {
    if (!st->qmpPhy.va) return;
    st->auxCfgIdx = (st->auxCfgIdx + 1u) % 3u;
    wr32(st->qmpPhy.va + SHENG_QMP_DP_PHY_OFF, SHENG_QMP_DP_PHY_AUX_CFG1, kAuxCfg1Cal[st->auxCfgIdx]);
}

bool phySetSwingPre(ShengDpState *st, uint32_t linkRateKhz, uint8_t vLevel, uint8_t pLevel) {
    if (!st->qmpPhy.va) return false;
    if (vLevel > 3u) vLevel = 3u;
    if (pLevel > 3u) pLevel = 3u;
    const bool high = (linkRateKhz > 270000u);
    const uint8_t swing = high ? kShengDpSwingHbr23[vLevel][pLevel] : kShengDpSwingHbrRbr[vLevel][pLevel];
    const uint8_t pre   = high ? kShengDpPreHbr23[vLevel][pLevel]   : kShengDpPreHbrRbr[vLevel][pLevel];
    if (swing == 0xffu || pre == 0xffu) return false;
    const uintptr_t tx0 = st->qmpPhy.va + SHENG_QMP_DP_TX0_OFF;
    const uintptr_t tx1 = st->qmpPhy.va + SHENG_QMP_DP_TX1_OFF;
    wr32(tx0, SHENG_QMP_TX_DRV_LVL, swing | 0x20u);
    wr32(tx0, SHENG_QMP_TX_EMP_POST1_LVL, pre | 0x20u);
    wr32(tx1, SHENG_QMP_TX_DRV_LVL, swing | 0x20u);
    wr32(tx1, SHENG_QMP_TX_EMP_POST1_LVL, pre | 0x20u);
    return true;
}

bool phyPllEnable(ShengDpState *st, uint32_t linkRateKhz, uint8_t lanes, bool reverse) {
    if (!st->qmpPhy.va) return false;
    const uintptr_t serdes = st->qmpPhy.va + SHENG_QMP_DP_SERDES_OFF;
    const uintptr_t tx0    = st->qmpPhy.va + SHENG_QMP_DP_TX0_OFF;
    const uintptr_t tx1    = st->qmpPhy.va + SHENG_QMP_DP_TX1_OFF;
    const uintptr_t dpPhy  = st->qmpPhy.va + SHENG_QMP_DP_PHY_OFF;

    wr32(dpPhy, SHENG_QMP_DP_PHY_SPARE0, ((reverse ? 0x20u : 0x10u) | (lanes & 0x0fu)));
    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG1, 0x0fu);
    uint32_t pdCtl = 0x01u | 0x04u | 0x20u | 0x40u; // PWRDN | AUX | PLL | CLAMP
    if (lanes == 4u || reverse)  pdCtl |= 0x08u;    // LANE_0_1
    if (lanes == 4u || !reverse) pdCtl |= 0x10u;    // LANE_2_3
    wr32(dpPhy, SHENG_QMP_DP_PHY_PD_CTL, pdCtl);

    phyWriteTbl(serdes, kShengQmpV6DpSerdes, sizeof(kShengQmpV6DpSerdes) / sizeof(kShengQmpV6DpSerdes[0]));
    uint32_t vcoDiv = 1u;
    switch (linkRateKhz) {
    case 162000u:
        phyWriteTbl(serdes, kShengQmpV6DpSerdesRbr, sizeof(kShengQmpV6DpSerdesRbr) / sizeof(kShengQmpV6DpSerdesRbr[0]));
        vcoDiv = 1u;
        break;
    case 270000u:
        phyWriteTbl(serdes, kShengQmpV6DpSerdesHbr, sizeof(kShengQmpV6DpSerdesHbr) / sizeof(kShengQmpV6DpSerdesHbr[0]));
        vcoDiv = 1u;
        break;
    case 540000u:
        phyWriteTbl(serdes, kShengQmpV6DpSerdesHbr2, sizeof(kShengQmpV6DpSerdesHbr2) / sizeof(kShengQmpV6DpSerdesHbr2[0]));
        vcoDiv = 2u;
        break;
    case 810000u:
        phyWriteTbl(serdes, kShengQmpV6DpSerdesHbr3, sizeof(kShengQmpV6DpSerdesHbr3) / sizeof(kShengQmpV6DpSerdesHbr3[0]));
        vcoDiv = 0u;
        break;
    default:
        return false;
    }

    wr32(dpPhy, SHENG_QMP_DP_PHY_VCO_DIV, vcoDiv);
    wr32(dpPhy, SHENG_QMP_DP_PHY_MODE, reverse ? 0x4cu : 0x5cu);
    wr32(dpPhy, SHENG_QMP_DP_PHY_AUX_CFG1, kAuxCfg1Cal[st->auxCfgIdx]);
    wr32(dpPhy, SHENG_QMP_DP_PHY_AUX_CFG2, 0xa4u);
    wr32(dpPhy, SHENG_QMP_DP_PHY_TX01_LANE_CTL, 0x05u);
    phyWriteTbl(tx0, kShengQmpV6DpTx, sizeof(kShengQmpV6DpTx) / sizeof(kShengQmpV6DpTx[0]));
    wr32(dpPhy, SHENG_QMP_DP_PHY_TX23_LANE_CTL, 0x05u);
    phyWriteTbl(tx1, kShengQmpV6DpTx, sizeof(kShengQmpV6DpTx) / sizeof(kShengQmpV6DpTx[0]));
    wr32(dpPhy, SHENG_QMP_DP_PHY_VCO_DIV, vcoDiv);

    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG, 0x01u);
    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG, 0x05u);
    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG, 0x01u);
    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG, 0x09u);
    wr32(serdes, SHENG_QMP_SERDES_RESETSM_CNTRL, 0x20u);

    const bool cRdy = waitMask(serdes, SHENG_QMP_SERDES_C_READY_STATUS, 1u, 1u, 100, 200);
    const bool cmn0 = waitMask(serdes, SHENG_QMP_SERDES_CMN_STATUS, 1u, 1u, 100, 200);
    const bool cmn1 = waitMask(serdes, SHENG_QMP_SERDES_CMN_STATUS, 2u, 2u, 100, 200);
    st->snap.phy_cready = rd32(serdes, SHENG_QMP_SERDES_C_READY_STATUS);
    st->snap.phy_cmn    = rd32(serdes, SHENG_QMP_SERDES_CMN_STATUS);
    if (!cRdy || !cmn0 || !cmn1) {
        st->snap.phy_stat = rd32(dpPhy, SHENG_QMP_DP_PHY_STATUS);
        return false;
    }

    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG, 0x19u);
    const bool phy0 = waitMask(dpPhy, SHENG_QMP_DP_PHY_STATUS, 1u, 1u, 100, 200);
    const bool phy1 = waitMask(dpPhy, SHENG_QMP_DP_PHY_STATUS, 2u, 2u, 100, 200);
    st->snap.phy_stat = rd32(dpPhy, SHENG_QMP_DP_PHY_STATUS);
    if (!phy0 || !phy1) return false;

    st->phyPowered = true;
    syncDpHwOwnedLocked(st);
    return true;
}

bool phyConfigureLanesPostClk(ShengDpState *st, uint32_t linkRateKhz, uint8_t lanes, bool reverse) {
    const uintptr_t tx0   = st->qmpPhy.va + SHENG_QMP_DP_TX0_OFF;
    const uintptr_t tx1   = st->qmpPhy.va + SHENG_QMP_DP_TX1_OFF;
    const uintptr_t dpPhy = st->qmpPhy.va + SHENG_QMP_DP_PHY_OFF;

    uint32_t bias0, bias1, drvr0, drvr1;
    if (lanes == 1u) {
        bias0 = reverse ? 0x3eu : 0x15u;
        bias1 = reverse ? 0x15u : 0x3eu;
        drvr0 = reverse ? 0x13u : 0x10u;
        drvr1 = reverse ? 0x10u : 0x13u;
    } else if (lanes == 2u) {
        bias0 = reverse ? 0x3fu : 0x15u;
        bias1 = reverse ? 0x15u : 0x3fu;
        drvr0 = 0x10u;
        drvr1 = 0x10u;
    } else {
        bias0 = 0x3fu;
        bias1 = 0x3fu;
        drvr0 = 0x10u;
        drvr1 = 0x10u;
    }
    wr32(tx0, SHENG_QMP_TX_HIGHZ_DRVR_EN, drvr0);
    wr32(tx0, SHENG_QMP_TX_TRANS_BIAS_EN, bias0);
    wr32(tx1, SHENG_QMP_TX_HIGHZ_DRVR_EN, drvr1);
    wr32(tx1, SHENG_QMP_TX_TRANS_BIAS_EN, bias1);

    // Sync serializer FIFO to running DISPCC link_clk.
    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG, 0x18u);
    IODelay(2000);
    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG, 0x19u);
    const bool ready = waitMask(dpPhy, SHENG_QMP_DP_PHY_STATUS, 2u, 2u, 100, 200);
    st->snap.phy_stat = rd32(dpPhy, SHENG_QMP_DP_PHY_STATUS);
    if (!ready) return false;

    wr32(tx0, SHENG_QMP_TX_POL_INV, 0x0au);
    wr32(tx1, SHENG_QMP_TX_POL_INV, 0x0au);
    wr32(tx0, SHENG_QMP_TX_DRV_LVL, 0x27u);
    wr32(tx1, SHENG_QMP_TX_DRV_LVL, 0x27u);
    wr32(tx0, SHENG_QMP_TX_EMP_POST1_LVL, 0x20u);
    wr32(tx1, SHENG_QMP_TX_EMP_POST1_LVL, 0x20u);
    (void)phySetSwingPre(st, linkRateKhz, 0u, 0u);
    return true;
}

void phyPowerOff(ShengDpState *st, bool keepAux) {
    if (!st->qmpPhy.va) return;
    const uintptr_t dpPhy = st->qmpPhy.va + SHENG_QMP_DP_PHY_OFF;
    wr32(dpPhy, SHENG_QMP_DP_PHY_CFG, 0x00u);
    IODelay(100);
    wr32(dpPhy, SHENG_QMP_DP_PHY_PD_CTL, keepAux ? 0x67u : 0x02u);
    if (!keepAux) {
        st->phyAuxReady = false;
        st->phyAuxRoutingValid = false;
    }
    st->phyPowered = false;
    syncDpHwOwnedLocked(st);
}

// ---- SM8550 DPTX0 Polled AUX Controller (IRQ masks stay 0 -> zero MDSS SPI 83 conflict) ----

void dpAuxClearPhyIrq(ShengDpState *st) {
    const uintptr_t dpPhy = st->qmpPhy.va + SHENG_QMP_DP_PHY_OFF;
    (void)rd32(dpPhy, SHENG_QMP_DP_PHY_AUX_INT_STAT);
    wr32(dpPhy, SHENG_QMP_DP_PHY_AUX_INT_CLR, 0x1fu);
    wr32(dpPhy, SHENG_QMP_DP_PHY_AUX_INT_CLR, 0x9fu);
    wr32(dpPhy, SHENG_QMP_DP_PHY_AUX_INT_CLR, 0x00u);
}

void dpAuxReset(ShengDpState *st) {
    const uintptr_t aux = st->dpMmio.va + SHENG_DP_AUX_OFF;
    const uint32_t ctrl = rd32(aux, SHENG_DP_AUX_CTRL);
    wr32(aux, SHENG_DP_AUX_CTRL, ctrl | 2u);
    IODelay(1000);
    wr32(aux, SHENG_DP_AUX_CTRL, ctrl & ~2u);
}

void dpAuxEnable(ShengDpState *st) {
    const uintptr_t ahb = st->dpMmio.va + SHENG_DP_AHB_OFF;
    const uintptr_t aux = st->dpMmio.va + SHENG_DP_AUX_OFF;
    wr32(ahb, SHENG_DP_INTR_STATUS, 0u);
    wr32(ahb, SHENG_DP_INTR_STATUS2, 0u);
    wr32(aux, SHENG_DP_HPD_INT_MASK, 0u);
    wr32(aux, SHENG_DP_HPD_REFTIMER, 0x00010013u);
    wr32(aux, SHENG_DP_HPD_EVENT_TIME_0, 0x03e800fau);
    wr32(aux, SHENG_DP_HPD_EVENT_TIME_1, 0x01f407d0u);
    wr32(aux, SHENG_DP_HPD_CTRL, 0x00000001u);
    wr32(aux, SHENG_DP_AUX_TIMEOUT_CNT, 0xffffu);
    wr32(aux, SHENG_DP_AUX_LIMITS, 0xffffu);
    dpAuxReset(st);
    wr32(aux, SHENG_DP_AUX_CTRL, rd32(aux, SHENG_DP_AUX_CTRL) | 1u);
}

int dpAuxTransferOnce(ShengDpState *st, bool native, bool isRead, uint32_t addr,
                      uint8_t *buf, uint8_t size, bool noSendAddr, bool noSendStop) {
    if (!size || size > 16u || !buf) return -4;
    const uintptr_t ahb = st->dpMmio.va + SHENG_DP_AHB_OFF;
    const uintptr_t aux = st->dpMmio.va + SHENG_DP_AUX_OFF;

    const uint32_t stale = rd32(ahb, SHENG_DP_INTR_STATUS) & SHENG_DP_INTR_AUX_ALL;
    if (stale) wr32(ahb, SHENG_DP_INTR_STATUS, stale << 1);

    uint8_t hdr[4];
    hdr[0] = static_cast<uint8_t>(((addr >> 16) & 0x0fu) | (isRead ? 0x10u : 0x00u));
    hdr[1] = static_cast<uint8_t>((addr >> 8) & 0xffu);
    hdr[2] = static_cast<uint8_t>(addr & 0xffu);
    hdr[3] = static_cast<uint8_t>(size - 1u);

    const unsigned txLen = isRead ? 0u : static_cast<unsigned>(size);
    for (unsigned i = 0; i < txLen + 4u; ++i) {
        const uint8_t b = (i < 4u) ? hdr[i] : buf[i - 4u];
        uint32_t reg = (static_cast<uint32_t>(b) << 8) & 0x0000ff00u;
        if (i == 0u) reg |= 0x80000000u;
        wr32(aux, SHENG_DP_AUX_DATA, reg);
    }

    wr32(aux, SHENG_DP_AUX_TRANS_CTRL, 0u);
    dpAuxClearPhyIrq(st);

    uint32_t tc = 0x200u; // GO
    if (!native) {
        tc |= 0x100u; // I2C
        if (noSendAddr) tc |= 0x400u;
        if (noSendStop) tc |= 0x800u;
    }
    wr32(aux, SHENG_DP_AUX_TRANS_CTRL, tc);

    uint32_t stat = 0u;
    for (unsigned i = 0; i < 2500u; ++i) {
        stat = rd32(ahb, SHENG_DP_INTR_STATUS) & SHENG_DP_INTR_AUX_ALL;
        if (stat) break;
        IODelay(20);
    }
    st->snap.aux_last_stat = stat;
    if (stat) wr32(ahb, SHENG_DP_INTR_STATUS, stat << 1);
    wr32(aux, SHENG_DP_AUX_TRANS_CTRL, rd32(aux, SHENG_DP_AUX_TRANS_CTRL) & ~0x200u);

    if (!stat || (stat & (SHENG_DP_INTR_TIMEOUT | SHENG_DP_INTR_AUX_ERR |
                          SHENG_DP_INTR_WRONG_ADDR | SHENG_DP_INTR_WRONG_CNT))) {
        ++st->snap.aux_err;
        dpAuxReset(st);
        return -3;
    }
    if (stat & (SHENG_DP_INTR_NACK_DEFER | SHENG_DP_INTR_I2C_DEFER)) return -2;
    if (stat & SHENG_DP_INTR_I2C_NACK) return -1;
    if (!(stat & SHENG_DP_INTR_AUX_DONE)) {
        ++st->snap.aux_err;
        return -3;
    }

    if (isRead) {
        wr32(aux, SHENG_DP_AUX_DATA, 0x80000000u | 1u);
        (void)rd32(aux, SHENG_DP_AUX_DATA);
        for (unsigned i = 0; i < size; ++i) {
            const uint32_t d = rd32(aux, SHENG_DP_AUX_DATA);
            buf[i] = static_cast<uint8_t>((d >> 8) & 0xffu);
        }
    }
    ++st->snap.aux_ok;
    return static_cast<int>(size);
}

bool dpcdRead(ShengDpState *st, uint32_t addr, uint8_t *buf, uint8_t size) {
    for (unsigned tries = 0; tries < 10u; ++tries) {
        const int rc = dpAuxTransferOnce(st, true, true, addr, buf, size, false, false);
        if (rc == static_cast<int>(size)) return true;
        if (rc == -3 && (tries == 3u || tries == 6u)) phyCalibrateAux(st);
        IODelay(rc == -2 ? 1000u : 2000u);
    }
    return false;
}

bool dpcdWrite(ShengDpState *st, uint32_t addr, const uint8_t *buf, uint8_t size) {
    uint8_t tmp[16];
    if (!buf || size > sizeof(tmp)) return false;
    memcpy(tmp, buf, size);
    for (unsigned tries = 0; tries < 10u; ++tries) {
        const int rc = dpAuxTransferOnce(st, true, false, addr, tmp, size, false, false);
        if (rc == static_cast<int>(size)) return true;
        if (rc == -3 && (tries == 3u || tries == 6u)) phyCalibrateAux(st);
        IODelay(rc == -2 ? 1000u : 2000u);
    }
    return false;
}

bool dpcdWriteByte(ShengDpState *st, uint32_t addr, uint8_t v) {
    return dpcdWrite(st, addr, &v, 1u);
}

bool dpI2cWriteByte(ShengDpState *st, uint8_t i2cAddr, uint8_t val, bool noStop) {
    for (unsigned tries = 0; tries < 8u; ++tries) {
        uint8_t b = val;
        if (dpAuxTransferOnce(st, false, false, i2cAddr, &b, 1u, false, noStop) == 1) return true;
        IODelay(1500);
    }
    return false;
}

bool dpI2cReadChunk(ShengDpState *st, uint8_t i2cAddr, uint8_t *dst, uint8_t len) {
    for (unsigned tries = 0; tries < 10u; ++tries) {
        if (dpAuxTransferOnce(st, false, true, i2cAddr, dst, len, false, false) == static_cast<int>(len)) return true;
        IODelay(1500);
    }
    return false;
}

bool dpReadEdidBlock(ShengDpState *st, unsigned blk, uint8_t out[128]) {
    const uint8_t seg = static_cast<uint8_t>(blk / 2u);
    const uint8_t baseOff = static_cast<uint8_t>((blk & 1u) * 128u);
    for (unsigned off = 0; off < 128u; off += 16u) {
        if (seg > 0u) (void)dpI2cWriteByte(st, 0x30u, seg, true);
        if (!dpI2cWriteByte(st, 0x50u, static_cast<uint8_t>(baseOff + off), true)) return false;
        if (!dpI2cReadChunk(st, 0x50u, out + off, 16u)) return false;
    }
    return sheng_dp_edid_checksum_ok(out) != 0;
}

// ---- Phase 2: SM8550 DPTX0 Link Training, MSA/TU/MVID, and P0 TPG ----

void dpCtrlSwReset(ShengDpState *st) {
    const uintptr_t ahb = st->dpMmio.va + SHENG_DP_AHB_OFF;
    const uint32_t v = rd32(ahb, SHENG_DP_SW_RESET);
    wr32(ahb, SHENG_DP_SW_RESET, v | 1u);
    IODelay(1000);
    wr32(ahb, SHENG_DP_SW_RESET, v & ~1u);
}

void dpCtrlMainlinkEnable(ShengDpState *st) {
    const uintptr_t lnk = st->dpMmio.va + SHENG_DP_LINK_OFF;
    uint32_t ctrl = rd32(lnk, SHENG_DP_MAINLINK_CTRL);
    ctrl &= ~(1u | 2u | (1u << 8) | (3u << 23));
    ctrl |= (1u << 25); // FB_BOUNDARY_SEL, keep FLUSH_MODE[24:23]=0
    wr32(lnk, SHENG_DP_MAINLINK_CTRL, ctrl);
    wr32(lnk, SHENG_DP_MAINLINK_CTRL, ctrl | 2u);
    wr32(lnk, SHENG_DP_MAINLINK_CTRL, ctrl);
    wr32(lnk, SHENG_DP_MAINLINK_CTRL, ctrl | 1u);
}

void dpCtrlMainlinkDisable(ShengDpState *st) {
    if (!st->dpMmio.va) return;
    const uintptr_t lnk = st->dpMmio.va + SHENG_DP_LINK_OFF;
    wr32(lnk, SHENG_DP_STATE_CTRL, 1u << 8); // PUSH_IDLE
    IODelay(2000);
    wr32(lnk, SHENG_DP_MAINLINK_CTRL, rd32(lnk, SHENG_DP_MAINLINK_CTRL) & ~1u);
    wr32(lnk, SHENG_DP_STATE_CTRL, 0u);
    wr32(lnk, SHENG_DP_SRC_CRC_CTRL, 0u);
    wr32(lnk, SHENG_DP_MISR_CTRL, 0u);
}

void dpCtrlConfigLink(ShengDpState *st, uint8_t lanes) {
    const uintptr_t lnk = st->dpMmio.va + SHENG_DP_LINK_OFF;
    wr32(lnk, SHENG_DP_LANE_MAPPING, st->laneMap);
    // Keep HBR2_COMPLIANCE_SCRAMBLER_RESET at hardware default 0x2000 (avoid ERM compliance hijack).
    wr32(lnk, SHENG_DP_HBR2_SCRAM_RESET, 0x00002000u);
    wr32(lnk, SHENG_DP_COMP_MODE_CTRL, 0u);

    uint32_t cfg = (2u << 13); // LSCLK_DIV = 1/4 LCLK
    cfg |= (static_cast<uint32_t>(lanes - 1u) << 4);
    if (st->snap.dpcd.enhanced_frame) cfg |= (1u << 6);
    cfg |= (1u << 2) | (1u << 1) | (1u << 0) | (1u << 8); // progressive | static MVID | sync clk | 8bpc
    wr32(lnk, SHENG_DP_CONFIG_CTRL, cfg);
    wr32(lnk, SHENG_DP_MISC1_MISC0, 0x01u | (1u << 5)); // sync clk + 8bpc RGB
}

bool dpCtrlSetPattern(ShengDpState *st, unsigned pat) {
    const uintptr_t lnk = st->dpMmio.va + SHENG_DP_LINK_OFF;
    wr32(lnk, SHENG_DP_STATE_CTRL, 0u);
    if (pat >= 1u && pat <= 4u) {
        const uint32_t stateBit = 1u << (pat - 1u);
        const uint32_t readyBit = 1u << (pat + 2u);
        wr32(lnk, SHENG_DP_STATE_CTRL, stateBit);
        return waitMask(lnk, SHENG_DP_MAINLINK_READY, readyBit, readyBit, 100, 100);
    }
    return true;
}

bool dpCtrlWriteLaneSwing(ShengDpState *st, uint32_t rateKhz, uint8_t lanes, uint8_t v, uint8_t p) {
    (void)phySetSwingPre(st, rateKhz, v, p);
    uint8_t byte = static_cast<uint8_t>((v & 3u) | ((p & 3u) << 3));
    if (v >= 3u) byte |= (1u << 2);
    if (p >= 3u) byte |= (1u << 5);
    uint8_t buf[4] = {byte, byte, byte, byte};
    return dpcdWrite(st, 0x00103u, buf, lanes);
}

bool dpTrainAt(ShengDpState *st, uint32_t rateKhz, uint8_t lanes, bool reverse) {
    st->snap.trained = 0u;
    st->snap.cr_ok = 0u;
    st->snap.eq_ok = 0u;

    if (!dpQuiesceLinkLocked(st, true)) return false;
    IODelay(1000);

    (void)dpcdWriteByte(st, 0x00600u, 0x01u); // Sink D0
    IODelay(2000);

    if (!phyPllEnable(st, rateKhz, lanes, reverse)) return false;
    if (!dispccEnableLinkClks(st)) return false;
    if (!phyConfigureLanesPostClk(st, rateKhz, lanes, reverse)) return false;

    const uintptr_t lnk = st->dpMmio.va + SHENG_DP_LINK_OFF;
    const uintptr_t aux = st->dpMmio.va + SHENG_DP_AUX_OFF;
    dpCtrlConfigLink(st, lanes);
    const uint32_t safeLevel = (lanes >= 4u) ? 5u : ((lanes == 2u) ? 8u : 14u);
    wr32(lnk, SHENG_DP_MAINLINK_LEVELS, (rd32(lnk, SHENG_DP_MAINLINK_LEVELS) & 0xfe0u) | safeLevel);
    dpCtrlMainlinkEnable(st);
    dpCtrlSwReset(st);
    if (!(rd32(lnk, SHENG_DP_MAINLINK_CTRL) & 1u)) {
        dpCtrlConfigLink(st, lanes);
        wr32(lnk, SHENG_DP_MAINLINK_LEVELS, (rd32(lnk, SHENG_DP_MAINLINK_LEVELS) & 0xfe0u) | safeLevel);
        dpCtrlMainlinkEnable(st);
    }
    if (!(rd32(aux, SHENG_DP_AUX_CTRL) & 1u)) dpAuxEnable(st);

    uint8_t linkCfg[2];
    linkCfg[0] = sheng_dp_khz_to_bw_code(rateKhz);
    linkCfg[1] = static_cast<uint8_t>(lanes | (st->snap.dpcd.enhanced_frame ? 0x80u : 0x00u));
    if (!dpcdWrite(st, 0x00100u, linkCfg, 2u)) return false;
    (void)dpcdWriteByte(st, 0x00107u, 0x00u);
    (void)dpcdWriteByte(st, 0x00108u, 0x01u); // ANSI 8b/10b

    // Clock Recovery (TPS1)
    uint8_t v = 0u, p = 0u;
    (void)dpCtrlSetPattern(st, 1u);
    (void)dpcdWriteByte(st, 0x00102u, 0x21u);
    (void)dpCtrlWriteLaneSwing(st, rateKhz, lanes, v, p);

    uint8_t lstat[6] = {};
    bool crOk = false;
    uint8_t sameCount = 0u;
    for (unsigned tries = 0; tries < 10u; ++tries) {
        IODelay(1000);
        if (!dpcdRead(st, 0x00202u, lstat, 6u)) break;
        if (sheng_dp_check_cr(lstat, lanes)) { crOk = true; break; }
        const uint8_t prevV = v, prevP = p;
        sheng_dp_adjust_levels(lstat, lanes, &v, &p);
        if (v == prevV && p == prevP) {
            if (++sameCount >= 5u) break;
        } else {
            sameCount = 0u;
        }
        (void)dpCtrlWriteLaneSwing(st, rateKhz, lanes, v, p);
    }
    st->snap.cr_ok = crOk ? 1u : 0u;
    st->snap.train_v = v;
    st->snap.train_p = p;
    if (!crOk) {
        (void)dpcdWriteByte(st, 0x00102u, 0x00u);
        wr32(lnk, SHENG_DP_STATE_CTRL, 0u);
        return false;
    }

    // Channel Equalization (TPS2 / TPS3 / TPS4)
    unsigned pat = 2u;
    uint8_t dpcdPat = 0x22u;
    if (st->snap.dpcd.tps4_supported) { pat = 4u; dpcdPat = 0x07u; }
    else if (st->snap.dpcd.tps3_supported) { pat = 3u; dpcdPat = 0x23u; }
    (void)dpCtrlSetPattern(st, pat);
    (void)dpcdWriteByte(st, 0x00102u, dpcdPat);
    (void)dpCtrlWriteLaneSwing(st, rateKhz, lanes, v, p);

    const uint32_t rdUs = (st->dpcdRaw[14] & 0x7fu) ? static_cast<uint32_t>(st->dpcdRaw[14] & 0x7fu) * 4000u : 4000u;
    bool eqOk = false;
    for (unsigned tries = 0; tries < 6u; ++tries) {
        IODelay(rdUs);
        if (!dpcdRead(st, 0x00202u, lstat, 6u)) break;
        if (!sheng_dp_check_cr(lstat, lanes)) break;
        if (sheng_dp_check_eq(lstat, lanes)) { eqOk = true; break; }
        sheng_dp_adjust_levels(lstat, lanes, &v, &p);
        (void)dpCtrlWriteLaneSwing(st, rateKhz, lanes, v, p);
    }

    (void)dpcdWriteByte(st, 0x00102u, 0x00u);
    wr32(lnk, SHENG_DP_STATE_CTRL, 0u);
    IODelay(1000);

    st->snap.eq_ok = eqOk ? 1u : 0u;
    st->snap.train_v = v;
    st->snap.train_p = p;
    if (eqOk) {
        st->snap.trained = 1u;
        st->snap.link_rate_khz = rateKhz;
        st->snap.link_lanes = lanes;
        st->snap.lane_map = st->laneMap;
        st->snap.stage = 6u;
    }
    return eqOk;
}

bool dpProgramStream(ShengDpState *st, const ShengDpTiming &m, bool enableTpg, bool sendVideo) {
    if (!st->snap.trained || !st->linkClksReady || !st->dpMmio.va) return false;
    const uintptr_t lnk = st->dpMmio.va + SHENG_DP_LINK_OFF;
    const uintptr_t p0  = st->dpMmio.va + SHENG_DP_P0_OFF;

    ShengDpTuParams tu;
    if (!sheng_dp_calc_tu(&m, st->snap.link_rate_khz, st->snap.link_lanes, &tu)) return false;

    // SM8550 wide_bus_supported=true (Linux dp_display.c msm_dp_desc_sc7180): PIXEL0 runs at pclk / 2.
    if (!dispccEnablePixelClk(st, m.pixel_clock_khz / 2u, st->snap.link_rate_khz)) return false;
    wr32(p0, SHENG_DP_P0_DSC_DTO, 0u);
    dpCtrlConfigLink(st, st->snap.link_lanes);

    st->snap.mvid = tu.mvid;
    st->snap.nvid = tu.nvid;
    wr32(lnk, SHENG_DP_SW_MVID, tu.mvid);
    wr32(lnk, SHENG_DP_SW_NVID, tu.nvid);

    const uint32_t hTotal = static_cast<uint32_t>(m.h_active) + m.h_blank;
    const uint32_t vTotal = static_cast<uint32_t>(m.v_active) + m.v_blank;
    const uint32_t hBackPorch = (m.h_blank > m.h_front_porch + m.h_sync_width)
        ? (static_cast<uint32_t>(m.h_blank) - m.h_front_porch - m.h_sync_width) : 16u;
    const uint32_t vBackPorch = (m.v_blank > m.v_front_porch + m.v_sync_width)
        ? (static_cast<uint32_t>(m.v_blank) - m.v_front_porch - m.v_sync_width) : 4u;
    const uint32_t hStart = m.h_sync_width + hBackPorch;
    const uint32_t vStart = m.v_sync_width + vBackPorch;

    wr32(lnk, SHENG_DP_TOTAL_HOR_VER, (vTotal << 16) | hTotal);
    wr32(lnk, SHENG_DP_START_HOR_VER, (vStart << 16) | hStart);
    wr32(lnk, SHENG_DP_HSYNC_VSYNC_POL,
         (static_cast<uint32_t>(m.v_sync_neg & 1u) << 31) |
         (static_cast<uint32_t>(m.v_sync_width) << 16) |
         (static_cast<uint32_t>(m.h_sync_neg & 1u) << 15) |
         static_cast<uint32_t>(m.h_sync_width));
    wr32(lnk, SHENG_DP_ACTIVE_HOR_VER, (static_cast<uint32_t>(m.v_active) << 16) | m.h_active);
    wr32(lnk, SHENG_DP_VALID_BOUNDARY, tu.valid_boundary);
    wr32(lnk, SHENG_DP_TU, tu.tu_size - 1u);
    wr32(lnk, SHENG_DP_VALID_BOUNDARY2, tu.valid_boundary2);

    wr32(p0, SHENG_DP_P0_STREAM_CFG, (rd32(lnk, SHENG_DP_MAINLINK_CTRL) >> 8) & 1u);
    wr32(p0, SHENG_DP_P0_INTF_CONFIG, rd32(p0, SHENG_DP_P0_INTF_CONFIG) | (1u << 4)); // DATABUS_WIDEN

    if (enableTpg) {
        const uint32_t tpgHAct = m.h_active / 2u; // widebus halves active count in P0 TPG
        const uint32_t tpgHTot = tpgHAct + hBackPorch + m.h_sync_width + m.h_front_porch;
        const uint32_t hsyncEndX = tpgHTot - m.h_front_porch - 1u;
        const uint32_t dispVStart = vStart * tpgHTot + hStart;
        const uint32_t dispVEnd = (vStart + m.v_active) * tpgHTot - m.h_front_porch - 1u;

        wr32(p0, SHENG_DP_P0_INTF_HSYNC_CTL, (tpgHTot << 16) | m.h_sync_width);
        wr32(p0, SHENG_DP_P0_INTF_VSYNC_PER_F0, vTotal * tpgHTot);
        wr32(p0, SHENG_DP_P0_INTF_VSYNC_PW_F0, m.v_sync_width * tpgHTot);
        wr32(p0, SHENG_DP_P0_INTF_VSYNC_PER_F1, 0u);
        wr32(p0, SHENG_DP_P0_INTF_VSYNC_PW_F1, 0u);
        wr32(p0, SHENG_DP_P0_DISP_HCTL, (hsyncEndX << 16) | hStart);
        wr32(p0, SHENG_DP_P0_ACTIVE_HCTL, 0u);
        wr32(p0, SHENG_DP_P0_DISP_VSTART_F0, dispVStart);
        wr32(p0, SHENG_DP_P0_DISP_VEND_F0, dispVEnd);
        wr32(p0, SHENG_DP_P0_DISP_VSTART_F1, 0u);
        wr32(p0, SHENG_DP_P0_DISP_VEND_F1, 0u);
        wr32(p0, SHENG_DP_P0_ACTIVE_VSTART_F0, 0u);
        wr32(p0, SHENG_DP_P0_ACTIVE_VEND_F0, 0u);
        wr32(p0, SHENG_DP_P0_ACTIVE_VSTART_F1, 0u);
        wr32(p0, SHENG_DP_P0_ACTIVE_VEND_F1, 0u);
        wr32(p0, SHENG_DP_P0_POLARITY_CTL, 0u);

        wr32(p0, SHENG_DP_P0_TPG_MAIN_CTRL, 0x100u); // checkered color bars
        wr32(p0, SHENG_DP_P0_TPG_VIDEO_CFG, 0x05u);  // 8-bit RGB
        wr32(p0, SHENG_DP_P0_BIST_ENABLE, 1u);
        wr32(p0, SHENG_DP_P0_TIMING_ENG_EN, rd32(p0, SHENG_DP_P0_TIMING_ENG_EN) | 0x101u);
        st->snap.tpg_enabled = 1u;
    } else {
        wr32(p0, SHENG_DP_P0_TPG_MAIN_CTRL, 0u);
        wr32(p0, SHENG_DP_P0_BIST_ENABLE, 0u);
        wr32(p0, SHENG_DP_P0_TIMING_ENG_EN, (rd32(p0, SHENG_DP_P0_TIMING_ENG_EN) & ~1u) | 0x100u);
        st->snap.tpg_enabled = 0u;
    }

    const uint32_t safeLevel = (st->snap.link_lanes >= 4u) ? 5u : ((st->snap.link_lanes == 2u) ? 8u : 14u);
    wr32(lnk, SHENG_DP_MAINLINK_LEVELS, (rd32(lnk, SHENG_DP_MAINLINK_LEVELS) & 0xfe0u) | safeLevel);
    uint32_t ml = rd32(lnk, SHENG_DP_MAINLINK_CTRL);
    ml &= ~(3u << 23);
    wr32(lnk, SHENG_DP_MAINLINK_CTRL, ml | 1u | (1u << 25));

    if (st->qmpPhy.va) {
        const uintptr_t dpPhy = st->qmpPhy.va + SHENG_QMP_DP_PHY_OFF;
        wr32(dpPhy, 0xc0u, 3u);
        wr32(dpPhy, 0xc0u, 1u);
    }
    wr32(lnk, SHENG_DP_MISR_CTRL, 0x501u);
    wr32(lnk, SHENG_DP_SRC_CRC_CTRL, 0x101u);

    if (sendVideo) {
        wr32(lnk, SHENG_DP_STATE_CTRL, 0u);
        IODelay(200);
        wr32(lnk, SHENG_DP_STATE_CTRL, 0x80u); // SEND_VIDEO
        st->snap.mainlink_ready = waitMask(lnk, SHENG_DP_MAINLINK_READY, 1u, 1u, 100, 500) ? 1u : 0u;
        st->snap.mainlink_ready_raw = rd32(lnk, SHENG_DP_MAINLINK_READY);
        if (st->snap.mainlink_ready) st->snap.stage = 7u;
    }
    st->snap.active_mode = m;
    st->snap.active_mode_valid = 1u;
    return true;
}

// ---- Phase 3: SM8550 DPU 9.0 Second Scanout Pipeline (CTL_1 + DMA4/5 + LM4/5 + PP4/5 + MERGE_3D_2 + INTF_0) ----

void dpDpuWriteSsppFrame(uintptr_t m, uint32_t dmaBase, const ShengDpSsppFrameRegs &r, bool forceCleanLinear) {
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_SIZE,       r.src_size);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_IMG_SIZE,   r.src_img_size);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_XY,         r.src_xy);
    wr32(m, dmaBase + SHENG_DPU_SSPP_OUT_SIZE,       r.out_size);
    wr32(m, dmaBase + SHENG_DPU_SSPP_OUT_XY,         r.out_xy);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC0_ADDR,      r.src0_addr);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_YSTRIDE0,   r.ystride0);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_FORMAT,     r.src_format);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_UNPACK_PAT, r.unpack_pattern);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_CONST_COLOR, r.const_color);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C0_LR,  0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C0_TB,  0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C0_REQ, r.pe_req_size);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C1_LR,  0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C1_TB,  0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C1_REQ, r.pe_req_size);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C3_LR,  0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C3_TB,  0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SW_PIX_EXT_C3_REQ, r.pe_req_size);
    if (r.ubwc_active) {
        wr32(m, dmaBase + SHENG_DPU_SSPP_SRC1_ADDR,        0u);
        wr32(m, dmaBase + SHENG_DPU_SSPP_SRC2_ADDR,        r.src2_addr);
        wr32(m, dmaBase + SHENG_DPU_SSPP_SRC3_ADDR,        0u);
        wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_YSTRIDE1,     r.ystride1);
        wr32(m, dmaBase + SHENG_DPU_SSPP_UBWC_STATIC_CTRL, r.ubwc_static_ctrl);
        wr32(m, dmaBase + SHENG_DPU_SSPP_FETCH_CONFIG,     r.fetch_config);
    } else if (forceCleanLinear) {
        wr32(m, dmaBase + SHENG_DPU_SSPP_SRC1_ADDR,        0u);
        wr32(m, dmaBase + SHENG_DPU_SSPP_SRC2_ADDR,        0u);
        wr32(m, dmaBase + SHENG_DPU_SSPP_SRC3_ADDR,        0u);
        wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_YSTRIDE1,     0u);
        wr32(m, dmaBase + SHENG_DPU_SSPP_UBWC_STATIC_CTRL, 0u);
        wr32(m, dmaBase + SHENG_DPU_SSPP_FETCH_CONFIG,     r.fetch_config);
        wr32(m, dmaBase + SHENG_DPU_SSPP_UBWC_ERROR_STATUS, SHENG_DPU_UBWC_ERR_CLEAR);
    }
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_OP_MODE, r.op_mode);
}

void dpDpuResetUbwcPipe(uintptr_t m, uint32_t dmaBase) {
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC1_ADDR,         0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC2_ADDR,         0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC3_ADDR,         0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_YSTRIDE1,      0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_UBWC_STATIC_CTRL,  0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_FETCH_CONFIG,      SHENG_DPU_FETCH_CFG_RESET);
    wr32(m, dmaBase + SHENG_DPU_SSPP_SRC_OP_MODE,       0u);
    wr32(m, dmaBase + SHENG_DPU_SSPP_UBWC_ERROR_STATUS, SHENG_DPU_UBWC_ERR_CLEAR);
}

void dpDpuObserveUbwcErrors(ShengDpState *st, uintptr_t m) {
    const uint32_t bases[2] = {SHENG_DPU_DMA4, SHENG_DPU_DMA5};
    const unsigned count = st->dpuDual ? 2u : 1u;
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t err = rd32(m, bases[i] + SHENG_DPU_SSPP_UBWC_ERROR_STATUS);
        if (err) {
            ++st->snap.dpu_ubwc_errors;
            st->snap.dpu_ubwc_last_err = err;
            wr32(m, bases[i] + SHENG_DPU_SSPP_UBWC_ERROR_STATUS, SHENG_DPU_UBWC_ERR_CLEAR);
        }
    }
}

void dpDpuProgramSspp(ShengDpState *st, uint32_t dmaBase, const ShengDpSsppFrameRegs &regs) {
    const uintptr_t m = st->mdss.va;
    uint32_t dangerLut       = rd32(m, SHENG_DPU_VIG0 + 0x060u);
    uint32_t safeLut         = rd32(m, SHENG_DPU_VIG0 + 0x064u);
    const uint32_t qosCtrl   = rd32(m, SHENG_DPU_VIG0 + 0x06cu);
    const uint32_t creq0     = rd32(m, SHENG_DPU_VIG0 + 0x074u);
    const uint32_t creq1     = rd32(m, SHENG_DPU_VIG0 + 0x078u);
    const uint32_t cdpCntl   = rd32(m, SHENG_DPU_VIG0 + 0x134u);
    const uint32_t clkCtrl   = rd32(m, SHENG_DPU_VIG0 + 0x330u);
    if (!dangerLut) dangerLut = 0x3ffffu; // sm8550_perf_data.danger_lut_tbl[0]
    if (!safeLut)   safeLut   = 0xfe00u;  // sm8550_perf_data.safe_lut_tbl[0]

    dpDpuWriteSsppFrame(m, dmaBase, regs, true);
    wr32(m, dmaBase + 0x060u, dangerLut);
    wr32(m, dmaBase + 0x064u, safeLut);
    wr32(m, dmaBase + 0x06cu, qosCtrl);
    wr32(m, dmaBase + 0x074u, creq0);
    wr32(m, dmaBase + 0x078u, creq1);
    wr32(m, dmaBase + 0x0b4u, 0u);
    wr32(m, dmaBase + 0x134u, cdpCntl);
    wr32(m, dmaBase + 0x170u, 0u);          // SSPP_MULTIRECT_OPMODE = single-rect
    wr32(m, dmaBase + 0x330u, clkCtrl);     // SSPP_CLK_CTRL (DPU 9.0 DMA block ends at +0x344)
}

bool dpDpuStopLocked(ShengDpState *st) {
    if (&sheng_ext_vblank_enable) sheng_ext_vblank_enable(false);
    if (!st->dpuActive) return true;
    if (!st->mdss.va || !st->pixelClkOn) return false;
    const uintptr_t m = st->mdss.va;
    // On SM8550 DPU 9.0, clearing CTL_INTF_ACTIVE/CTL_INTF_MASTER before
    // CTL_FLUSH disconnects CTL_1 from INTF_0's frame trigger, leaving
    // CTL_FLUSH stuck forever. Stage 1 detaches DMA4/5 and LM4/5 while
    // INTF_0, CTL_INTF_ACTIVE, CTL_INTF_MASTER, and MERGE_3D_2 stay valid so
    // the next live VSync latches the empty mixer; Stage 2 stops INTF_0,
    // resets CTL_1, clears routing, and flushes with CTL_START like Linux
    // dpu_encoder_helper_phys_cleanup().
    if (!st->dpuStopping) {
        st->dpuStopping = true;
        st->dpuDetachLatched = false;
        st->dpuCtlResetPending = false;
        st->dpuStopTimeoutLogged = 0u;
        if (st->dpuUbwcActive) dpDpuObserveUbwcErrors(st, m);
        wr32(m, SHENG_DPU_CTL1 + 0x010u, 0u);            // CTL_LAYER(LM_4)
        wr32(m, SHENG_DPU_CTL1 + 0x024u, 0u);            // CTL_LAYER(LM_5)
        wr32(m, SHENG_DPU_CTL1 + 0x0c8u, 0u);            // CTL_LAYER_EXT4(LM_4)
        wr32(m, SHENG_DPU_CTL1 + 0x0ccu, 0u);            // CTL_LAYER_EXT4(LM_5)
        wr32(m, SHENG_DPU_CTL1 + 0x0fcu, 0u);            // CTL_FETCH_PIPE_ACTIVE
        if (rd32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN) & 1u) {
            const uint32_t detachFlush = SHENG_DPU_FLUSH_DMA4 | SHENG_DPU_FLUSH_LM4 | SHENG_DPU_FLUSH_CTL |
                                         (st->dpuDual ? (SHENG_DPU_FLUSH_DMA5 | SHENG_DPU_FLUSH_LM5) : 0u);
            wr32(m, SHENG_DPU_CTL1 + 0x018u, detachFlush);
        } else {
            st->dpuDetachLatched = true;
        }
    }
    bool idle = false;
    for (unsigned ms = 0; ms < 80u; ++ms) {
        if (!st->dpuDetachLatched) {
            const bool flushDone = !rd32(m, SHENG_DPU_CTL1 + 0x018u) && !rd32(m, SHENG_DPU_CTL1 + 0x0fcu);
            const bool intfOff = !(rd32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN) & 1u) &&
                                 !(rd32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_STATUS) & SHENG_DISP_INTF_STATUS_ACTIVE);
            if (flushDone || intfOff) st->dpuDetachLatched = true;
        }
        if (st->dpuDetachLatched) {
            if (rd32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN) & 1u)
                wr32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN, 0u);
            if (!(rd32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN) & 1u) &&
                !(rd32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_STATUS) & SHENG_DISP_INTF_STATUS_ACTIVE)) {
                idle = true;
                break;
            }
        }
        IOSleep(1);
    }
    if (!idle) {
        if (!(st->dpuStopTimeoutLogged & 1u)) {
            st->dpuStopTimeoutLogged |= 1u;
            IOLog("sheng dp: dpu stop timeout d=%u ctl1=%x/%x/%x/%x i0=%x/%x\n",
                  st->dpuDetachLatched ? 1u : 0u,
                  rd32(m, SHENG_DPU_CTL1 + 0x018u), rd32(m, SHENG_DPU_CTL1 + 0x0fcu),
                  rd32(m, SHENG_DPU_CTL1 + 0x0f4u), rd32(m, SHENG_DPU_CTL1 + 0x134u),
                  rd32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN),
                  rd32(m, SHENG_DPU_INTF0 + SHENG_DISP_INTF_STATUS));
        }
        st->snap.trained = 0u;
        return false;
    }
    // Stage 2: INTF_0 is stopped and DMA4/5 are detached (or INTF_0 is idle).
    // Match Linux dpu_hw_ctl_reset_control() and phys_cleanup(): wait for
    // CTL_SW_RESET before programming teardown routing or releasing ownership.
    if (!st->dpuCtlResetPending) {
        st->dpuCtlResetPending = true;
        wr32(m, SHENG_DPU_CTL1 + 0x030u, 1u);            // CTL_SW_RESET
    }
    if (!waitMask(m, SHENG_DPU_CTL1 + 0x030u, 1u, 0u, 400u, 5u)) {
        if (!(st->dpuStopTimeoutLogged & 2u)) {
            st->dpuStopTimeoutLogged |= 2u;
            IOLog("sheng dp: dpu ctl1 reset timeout rst=%x\n", rd32(m, SHENG_DPU_CTL1 + 0x030u));
        }
        st->snap.trained = 0u;
        return false;
    }
    wr32(m, SHENG_DPU_CTL1 + 0x014u, 0xf0000000u);       // CTL_TOP (CTL_DEFAULT_GROUP_ID)
    wr32(m, SHENG_DPU_MERGE3D2 + 0x000u, 0u);            // MERGE_3D_MUX = 0
    wr32(m, SHENG_DPU_MERGE3D2 + 0x004u, 0u);            // MERGE_3D_MODE = 0 (precedes CTL_FLUSH)
    wr32(m, SHENG_DPU_LM5 + 0x000u, 0u);                 // clear LM_5 SPLIT_LEFT_RIGHT
    wr32(m, SHENG_DPU_LM5 + 0x004u, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x010u, 0u);                // CTL_LAYER(LM_4)
    wr32(m, SHENG_DPU_CTL1 + 0x024u, 0u);                // CTL_LAYER(LM_5)
    wr32(m, SHENG_DPU_CTL1 + 0x0c8u, 0u);                // CTL_LAYER_EXT4(LM_4)
    wr32(m, SHENG_DPU_CTL1 + 0x0ccu, 0u);                // CTL_LAYER_EXT4(LM_5)
    wr32(m, SHENG_DPU_CTL1 + 0x0fcu, 0u);                // CTL_FETCH_PIPE_ACTIVE
    wr32(m, SHENG_DPU_CTL1 + 0x0e4u, 0u);                // CTL_MERGE_3D_ACTIVE
    wr32(m, SHENG_DPU_CTL1 + 0x0f4u, 0u);                // CTL_INTF_ACTIVE
    wr32(m, SHENG_DPU_CTL1 + 0x134u, 0u);                // CTL_INTF_MASTER
    wr32(m, SHENG_DPU_INTF0 + 0x25cu, 0x000f000fu);      // unbind INTF_MUX
    wr32(m, SHENG_DPU_CTL1 + 0x100u, 1u << 2);           // CTL_MERGE_3D_FLUSH (MERGE_3D_2)
    wr32(m, SHENG_DPU_CTL1 + 0x110u, 1u);                // CTL_INTF_FLUSH (INTF_0)
    wr32(m, SHENG_DPU_CTL1 + 0x128u, 1u);                // CTL_PERIPH_FLUSH (INTF_0 -> DP0)
    wr32(m, SHENG_DPU_CTL1 + 0x018u,
         SHENG_DPU_FLUSH_LM4 | SHENG_DPU_FLUSH_LM5 |
         SHENG_DPU_FLUSH_MERGE3D | SHENG_DPU_FLUSH_PERIPH | SHENG_DPU_FLUSH_INTF | SHENG_DPU_FLUSH_CTL);
    wr32(m, SHENG_DPU_CTL1 + 0x01cu, 1u);                // CTL_START
    // Leave DMA4/DMA5 in clean linear defaults before releasing them back to ShengDpu9Backend.
    dpDpuResetUbwcPipe(m, SHENG_DPU_DMA4);
    if (st->dpuDual) dpDpuResetUbwcPipe(m, SHENG_DPU_DMA5);
    st->dpuActive = st->dpuStopping = st->dpuDetachLatched = st->dpuCtlResetPending = false;
    st->dpuStopTimeoutLogged = 0u;
    st->dpuDual = false;
    st->dpuUbwcActive = false;
    st->snap.dpu_active = 0u;
    st->snap.dpu_dual = 0u;
    st->snap.dpu_ubwc_active = 0u;
    // B1-B: publish remaining DP HW ownership (clocks/PHY/AUX/quiescePending) BEFORE clearing dpuActiveFlag
    // so direct prepare() never sees an unowned gap during worker teardown.
    syncDpHwOwnedLocked(st);
    __atomic_store_n(&st->dpuActiveFlag, 0u, __ATOMIC_RELEASE);
    sheng_display_standby_release_ext_clock();
    return true;
}

bool dpQuiesceLinkLocked(ShengDpState *st, bool keepAux) {
    st->quiescePending = true;
    syncDpHwOwnedLocked(st);
    st->linkReady = false;
    st->snap.trained = st->snap.active_mode_valid = 0u;
    if (st->dpuActive && !dpDpuStopLocked(st)) return false;
    if (st->dpMmio.va) {
        // Clear P0 TPG/timing engine while pixel0_clk is still running, and disable mainlink
        // while link_clk is still running. Never touch DP_P0/DP_LINK after disabling clocks or
        // resetting the DP PHY PLL (causes immediate SM8550 MDSS NOC hang).
        if (st->pixelClkOn && !st->pixelClkOffPending) {
            const uintptr_t p0 = st->dpMmio.va + SHENG_DP_P0_OFF;
            wr32(p0, SHENG_DP_P0_TPG_MAIN_CTRL, 0u);
            wr32(p0, SHENG_DP_P0_BIST_ENABLE, 0u);
            wr32(p0, SHENG_DP_P0_TIMING_ENG_EN, 0u);
        }
        if (st->linkClksReady) dpCtrlMainlinkDisable(st);
    }
    if (!dispccDisableLinkClks(st) || st->linkRcgUpdatePending || st->pixelRcgUpdatePending) return false;
    // AUX can time out before its branch is enabled. Even when keeping AUX,
    // drain its UPDATE before either PHY power-down or the next PLL reset.
    if (st->auxRcgUpdatePending && (!st->dispCc.va ||
        !dispccUpdateRcg(st->dispCc.va, SHENG_DISPCC_DPTX0_AUX_RCG, 0u, st->auxRcgUpdatePending))) return false;
    if (st->phyPowered || !keepAux) {
        phyPowerOff(st, keepAux);
    }
    if ((!keepAux || !st->phyAuxReady) && !dispccDisableAuxClk(st)) return false;
    st->quiescePending = false;
    syncDpHwOwnedLocked(st);
    return true;
}

bool dpDpuStartLocked(ShengDpState *st, const ShengDpTiming &mode, uint32_t iova, uint32_t stride, bool solidBlack) {
    if (st->systemSleeping || !st->snap.trained || !st->linkClksReady || !st->dpMmio.va) return false;
    if (!mapWin(st->mdss, SHENG_DPU_MDSS_BASE, SHENG_DPU_MDSS_SIZE)) return false;

    ShengDpDpuPlan plan;
    if (!sheng_dp_dpu_plan_mode(&mode, &plan)) return false;

    // A stream that was running is cut here, or was by the display's own stop just before.
    const bool cut = st->dpuActive || st->dpuRestarting;
    if (st->dpuActive && !dpDpuStopLocked(st)) return false;

    // Pause active DP stream cleanly before reprogramming PIXEL0_RCG / MSA / TU.
    const uintptr_t lnk = st->dpMmio.va + SHENG_DP_LINK_OFF;
    wr32(lnk, SHENG_DP_STATE_CTRL, 1u << 8); // PUSH_IDLE
    IODelay(2000);
    wr32(lnk, SHENG_DP_STATE_CTRL, 0u);

    // Train the link again after a cut: the sink loses it (a dock with an AOC 2279W: lanes=0/0 from the change of mode on) and stays dark
    // until it is trained. Also when the mode needs a higher rate than the link has.
    const uint32_t prevRate = st->snap.link_rate_khz;
    uint32_t rate = prevRate;
    if (mode.pixel_clock_khz > sheng_dp_max_pclk_for_link(prevRate, st->snap.link_lanes)) {
        const uint32_t dpcdMax = st->snap.dpcd.max_link_rate_khz;
        const uint32_t needRate = sheng_dp_choose_link_rate(&mode, st->snap.link_lanes, dpcdMax);
        if (needRate > prevRate && needRate <= dpcdMax) rate = needRate;
    }
    if (cut || rate != prevRate) {
        const uint8_t lanes = st->snap.link_lanes;
        const bool rev = st->snap.reverse != 0u;
        if (!dpTrainAt(st, rate, lanes, rev)) {
            if (rate != prevRate) (void)dpTrainAt(st, prevRate, lanes, rev);
            return false;
        }
    }

    // Prepare the stream with SEND_VIDEO off. A clock or TU failure must
    // leave the internal mixer's DMA4/5 routing intact.
    st->snap.active_mode_valid = 0u;
    st->snap.mainlink_ready = 0u;
    if (!dpProgramStream(st, mode, false, false) || !st->pixelClkOn) return false;

    // The earlier wait_awake was a snapshot. Pin the shared bank before
    // even reading VIG0, under the same lock as standby's gate decision.
    if (!sheng_display_standby_acquire_ext_clock()) {
        st->snap.active_mode_valid = 0u;
        dispccDisablePixelClk(st);
        return false;
    }
    const uintptr_t m = st->mdss.va;
    const bool dual = plan.dual_lm != 0u;
    // Clone firmware-tuned SM8550 QoS/LUT/CDP/CLK defaults from VIG0 (read-only), keeping linear fetch.
    // Clear all 3 HBB bits [20:18] (UBWC 4.0 hbbEnc) when cloning VIG0 defaults for linear fetch.
    const uint32_t rawFetch  = rd32(m, SHENG_DPU_VIG0 + 0x048u) & ~(7u << 18);
    const uint32_t fetchCfg  = rawFetch ? rawFetch : SHENG_DPU_FETCH_CFG_RESET;
    st->dpuLinearFetchCfg    = fetchCfg;
    ShengDpSsppFrameRegs left{}, right{};
    if (!sheng_dp_compute_sspp_frame(0u, 0u, plan.slice_left, plan.height, plan.width, plan.height,
                                     iova, stride, solidBlack, nullptr, SHENG_DPU_UBWC_DEFAULT_HBB, fetchCfg, &left) ||
        (dual && !sheng_dp_compute_sspp_frame(plan.slice_left, plan.slice_left, plan.slice_right, plan.height,
                                              plan.width, plan.height, iova, stride, solidBlack, nullptr,
                                              SHENG_DPU_UBWC_DEFAULT_HBB, fetchCfg, &right))) {
        st->snap.active_mode_valid = 0u;
        dispccDisablePixelClk(st);
        sheng_display_standby_release_ext_clock();
        return false;
    }

    // Reserve the pair against new CTL_0 submissions before detaching it.
    __atomic_store_n(&st->dpuActiveFlag, 1u, __ATOMIC_RELEASE);
    if (&sheng_dpu9_release_dma45 && !sheng_dpu9_release_dma45()) {
        __atomic_store_n(&st->dpuActiveFlag, 0u, __ATOMIC_RELEASE);
        st->snap.active_mode_valid = 0u;
        dispccDisablePixelClk(st);
        sheng_display_standby_release_ext_clock();
        return false;
    }

    // 1. Disable INTF_0 timing engine while reconfiguring.
    wr32(m, SHENG_DPU_INTF0 + 0x000u, 0u);

    // 2. Program DMA4 (and DMA5 when dual-LM: width > 2560 or pclk > 300 MHz).
    // Under SM8550 DPU_MIXER_SOURCESPLIT, DMA5 takes shared-pair OUT_XY.x = slice_left.
    dpDpuProgramSspp(st, SHENG_DPU_DMA4, left);
    if (dual) dpDpuProgramSspp(st, SHENG_DPU_DMA5, right);

    // 3. Program LM_4 (and LM_5 when dual) with opaque Stage-0 replace blend.
    wr32(m, SHENG_DPU_LM4 + 0x000u, 0u);
    wr32(m, SHENG_DPU_LM4 + 0x004u, (plan.height << 16) | plan.slice_left);
    wr32(m, SHENG_DPU_LM4 + 0x008u, 0u);
    wr32(m, SHENG_DPU_LM4 + 0x010u, 0u);
    wr32(m, SHENG_DPU_LM4 + 0x024u, 0x00ff0000u); // BLEND0_CONST_ALPHA (fg=0xff, bg=0)
    wr32(m, SHENG_DPU_LM4 + 0x020u, 0x00000400u); // BLEND0_OP (opaque FG)
    if (dual) {
        wr32(m, SHENG_DPU_LM5 + 0x000u, 1u << 31); // right half of LM pair (SPLIT_LEFT_RIGHT)
        wr32(m, SHENG_DPU_LM5 + 0x004u, (plan.height << 16) | plan.slice_right);
        wr32(m, SHENG_DPU_LM5 + 0x008u, 0u);
        wr32(m, SHENG_DPU_LM5 + 0x010u, 0u);
        wr32(m, SHENG_DPU_LM5 + 0x024u, 0x00ff0000u);
        wr32(m, SHENG_DPU_LM5 + 0x020u, 0x00000400u);
    } else {
        wr32(m, SHENG_DPU_LM5 + 0x000u, 0u);
        wr32(m, SHENG_DPU_LM5 + 0x004u, 0u);
    }

    // 4. Program PP_4/5 & MERGE_3D_2 (BLEND_3D_H_ROW_INT = 3 when dual, 0 when single).
    wr32(m, SHENG_DPU_PP4 + 0x0e0u, 0u);
    if (dual) wr32(m, SHENG_DPU_PP5 + 0x0e0u, 0u);
    wr32(m, SHENG_DPU_MERGE3D2 + 0x000u, 0u); // MERGE_3D_MUX
    wr32(m, SHENG_DPU_MERGE3D2 + 0x004u, dual ? 3u : 0u); // MERGE_3D_MODE

    // 5. Program INTF_0 (widebus=1, verified bit-for-bit against Linux dpu_hw_intf.c).
    wr32(m, SHENG_DPU_INTF0 + 0x25cu, 0x000f0004u); // INTF_MUX = PINGPONG_4
    wr32(m, SHENG_DPU_INTF0 + 0x008u, plan.hsync_ctl);
    wr32(m, SHENG_DPU_INTF0 + 0x00cu, plan.vsync_per_f0);
    wr32(m, SHENG_DPU_INTF0 + 0x014u, plan.vsync_pw_f0);
    wr32(m, SHENG_DPU_INTF0 + 0x03cu, plan.disp_hctl);
    wr32(m, SHENG_DPU_INTF0 + 0x01cu, plan.disp_vstart_f0);
    wr32(m, SHENG_DPU_INTF0 + 0x024u, plan.disp_vend_f0);
    wr32(m, SHENG_DPU_INTF0 + 0x040u, plan.disp_hctl);
    wr32(m, SHENG_DPU_INTF0 + 0x02cu, plan.act_vstart_f0);
    wr32(m, SHENG_DPU_INTF0 + 0x034u, plan.act_vend_f0);
    wr32(m, SHENG_DPU_INTF0 + 0x044u, 0u);
    wr32(m, SHENG_DPU_INTF0 + 0x048u, 0u);
    wr32(m, SHENG_DPU_INTF0 + 0x04cu, 0u);
    wr32(m, SHENG_DPU_INTF0 + 0x050u, plan.pol_ctl);
    wr32(m, SHENG_DPU_INTF0 + 0x0a8u, 3u); // INTF_FRAME_LINE_COUNT_EN
    wr32(m, SHENG_DPU_INTF0 + 0x004u, (1u << 29) | (1u << 30)); // INTF_CONFIG (ACTIVE_H_EN | ACTIVE_V_EN)
    wr32(m, SHENG_DPU_INTF0 + 0x090u, 0x2100u);     // INTF_PANEL_FORMAT (8bpc RGB)
    wr32(m, SHENG_DPU_INTF0 + 0x060u, 0x00000011u); // INTF_CONFIG2 (DATA_HCTL_EN | DATABUS_WIDEN)
    wr32(m, SHENG_DPU_INTF0 + 0x064u, plan.disp_hctl);
    wr32(m, SHENG_DPU_INTF0 + 0x068u, 0u);

    // 6. Program CTL_1 active path (DPU 9.0 CTL_DEFAULT_GROUP_ID << 28 = 0xf0000000, video mode).
    wr32(m, SHENG_DPU_CTL1 + 0x014u, 0xf0000000u);
    wr32(m, SHENG_DPU_CTL1 + 0x0e8u, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x0ecu, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x0f0u, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x0e4u, plan.merge_3d_active);
    wr32(m, SHENG_DPU_CTL1 + 0x0f4u, 1u); // CTL_INTF_ACTIVE (INTF_0)
    wr32(m, SHENG_DPU_CTL1 + 0x134u, 1u); // CTL_INTF_MASTER (INTF_0)
    wr32(m, SHENG_DPU_CTL1 + 0x0fcu, plan.fetch_pipe_active);

    // Clear EXT..EXT3 for LM_4 (0x50/0x80/0xb0) & LM_5 (0x54/0x84/0xb4).
    wr32(m, SHENG_DPU_CTL1 + 0x050u, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x080u, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x0b0u, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x054u, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x084u, 0u);
    wr32(m, SHENG_DPU_CTL1 + 0x0b4u, 0u);
    // SM8550 DPU_MIXER_SOURCESPLIT: dual-LM stages BOTH DMA4 (bits 3:0) and DMA5 (bits 7:4)
    // identically into LM_4 and LM_5 (verified against Linux dpu_crtc.c:_dpu_crtc_blend_setup).
    const uint32_t ext4Pair = dual ? (2u | (2u << 4)) : 2u;
    wr32(m, SHENG_DPU_CTL1 + 0x010u, 1u << 24);               // CTL_LAYER(LM_4) = BORDER_OUT
    wr32(m, SHENG_DPU_CTL1 + 0x0c8u, ext4Pair);               // CTL_LAYER_EXT4(LM_4)
    wr32(m, SHENG_DPU_CTL1 + 0x024u, dual ? (1u << 24) : 0u); // CTL_LAYER(LM_5)
    wr32(m, SHENG_DPU_CTL1 + 0x0ccu, dual ? ext4Pair : 0u);   // CTL_LAYER_EXT4(LM_5)

    // Always flush MERGE_3D_2 and LM_5/DMA_5 on start so dual->single mode switches latch MERGE_3D_MODE=0 cleanly.
    wr32(m, SHENG_DPU_CTL1 + 0x100u, 1u << 2); // CTL_MERGE_3D_FLUSH (MERGE_3D_2)
    wr32(m, SHENG_DPU_CTL1 + 0x110u, 1u); // CTL_INTF_FLUSH (INTF_0)
    wr32(m, SHENG_DPU_CTL1 + 0x128u, 1u); // CTL_PERIPH_FLUSH (INTF_0 -> DP0)
    wr32(m, SHENG_DPU_CTL1 + 0x018u,
         plan.ctl_flush_start | SHENG_DPU_FLUSH_MERGE3D | SHENG_DPU_FLUSH_LM5 | SHENG_DPU_FLUSH_DMA5);
    wr32(m, SHENG_DPU_CTL1 + 0x01cu, 1u); // CTL_START

    // 7. Enable INTF_0 timing engine & VSync IRQ, then cleanly transition SEND_VIDEO (0 -> 0x80).
    wr32(m, SHENG_DPU_INTF0 + 0x000u, 1u);
    if (&sheng_ext_vblank_enable) sheng_ext_vblank_enable(true);

    IODelay(2000);
    wr32(lnk, SHENG_DP_STATE_CTRL, 0u);
    IODelay(200);
    wr32(lnk, SHENG_DP_STATE_CTRL, 0x80u);
    st->snap.mainlink_ready = waitMask(lnk, SHENG_DP_MAINLINK_READY, 1u, 1u, 200, 500) ? 1u : 0u;
    st->snap.mainlink_ready_raw = rd32(lnk, SHENG_DP_MAINLINK_READY);

    st->dpuActive = true;
    syncDpHwOwnedLocked(st);
    st->snap.dpu_active = 1u;
    st->snap.dpu_dual = plan.dual_lm;
    st->dpuDual = dual;
    st->dpuUbwcActive = false;
    if (!st->snap.mainlink_ready) {
        // INTF_0 was already enabled. Stop it before returning the pipes
        // to CTL_0 and ask the worker to rediscover the sink.
        IOLog("sheng dp: SEND_VIDEO timeout (%x), stopping CTL_1\n", st->snap.mainlink_ready_raw);
        if (!dpQuiesceLinkLocked(st, true))
            IOLog("sheng dp: CTL_1 detach pending, retaining DMA4/5 and clocks\n");
        st->snap.trained = st->snap.active_mode_valid = 0u;
        return false;
    }
    st->dpuWidth = plan.width;
    st->dpuHeight = plan.height;
    st->dpuIova = iova;
    st->dpuStride = stride;
    st->snap.dpu_ubwc_active = 0u;
    st->snap.stage = 7u;
    __atomic_store_n(&st->dpuActiveFlag, 1u, __ATOMIC_RELEASE);
    IOLog("sheng dp: dpu start %ux%u@%u dual=%u rdy=%u(%x)\n",
          plan.width, plan.height, mode.refresh_hz, plan.dual_lm,
          st->snap.mainlink_ready, st->snap.mainlink_ready_raw);
    return true;
}

bool dpDpuFlipLocked(ShengDpState *st, uint32_t iova, uint32_t stride,
                     uint32_t width, uint32_t height, bool solidBlack,
                     const ShengDpUbwc *ubwc, uint64_t anchor = 0, const void *comp = nullptr) {
    if (st->systemSleeping || !st->dpuActive || st->dpuStopping || !st->mdss.va) return false;
    const uintptr_t m = st->mdss.va;
    if (rd32(m, SHENG_DPU_CTL1 + 0x018u)) return false; // CTL_FLUSH merges writes
    const uint32_t w = width ? width : st->dpuWidth;
    const uint32_t h = height ? height : st->dpuHeight;
    const bool dual = st->dpuDual;
    const uint32_t sliceL = dual ? (w / 2u) : w;
    const bool wasUbwc = st->dpuUbwcActive;
    const bool wantUbwc = (!solidBlack && ubwc && ubwc->active != 0u);

    if (wasUbwc) {
        dpDpuObserveUbwcErrors(st, m);
    }
    if (wantUbwc && !(&native_dpu_ubwc_ready && native_dpu_ubwc_ready())) {
        return false;
    }

    const uint32_t hbb = (wantUbwc && &native_dpu_ubwc_hbb)
        ? native_dpu_ubwc_hbb()
        : SHENG_DPU_UBWC_DEFAULT_HBB;
    const uint32_t linFetch = st->dpuLinearFetchCfg ? st->dpuLinearFetchCfg : SHENG_DPU_FETCH_CFG_RESET;

    ShengDpSsppFrameRegs regsL;
    ShengDpSsppFrameRegs regsR;
    if (!sheng_dp_compute_sspp_frame(0u, 0u, sliceL, h, w, h, iova, stride,
                                     solidBlack ? 1 : 0, wantUbwc ? ubwc : nullptr,
                                     hbb, linFetch, &regsL)) {
        return false;
    }
    if (dual && !sheng_dp_compute_sspp_frame(sliceL, sliceL, w - sliceL, h, w, h, iova, stride,
                                             solidBlack ? 1 : 0, wantUbwc ? ubwc : nullptr,
                                             hbb, linFetch, &regsR)) {
        return false;
    }

    // The registry can change while a submitter waits on the DP lock.
    if (anchor && !native_dpu_ubwc_companion_matches_layout(
            anchor, comp, wantUbwc, ubwc ? ubwc->total_bytes : 0u, ubwc ? ubwc->pixel_offset : 0u,
            ubwc ? ubwc->pixel_pitch : 0u, ubwc ? ubwc->flag_pitch : 0u)) return false;
    const bool cleanLinear = (!wantUbwc && wasUbwc);
    dpDpuWriteSsppFrame(m, SHENG_DPU_DMA4, regsL, cleanLinear);
    if (wantUbwc && !wasUbwc) {
        wr32(m, SHENG_DPU_DMA4 + SHENG_DPU_SSPP_UBWC_ERROR_STATUS, SHENG_DPU_UBWC_ERR_CLEAR);
    }
    uint32_t flush = SHENG_DPU_FLUSH_DMA4 | SHENG_DPU_FLUSH_LM4 | SHENG_DPU_FLUSH_CTL;
    if (dual) {
        dpDpuWriteSsppFrame(m, SHENG_DPU_DMA5, regsR, cleanLinear);
        if (wantUbwc && !wasUbwc) {
            wr32(m, SHENG_DPU_DMA5 + SHENG_DPU_SSPP_UBWC_ERROR_STATUS, SHENG_DPU_UBWC_ERR_CLEAR);
        }
        flush |= SHENG_DPU_FLUSH_DMA5 | SHENG_DPU_FLUSH_LM5;
    }
    wr32(m, SHENG_DPU_CTL1 + 0x018u, flush);
    st->dpuIova = iova;
    st->dpuStride = wantUbwc ? ubwc->pixel_pitch : stride;
    st->dpuUbwcActive = wantUbwc;
    st->snap.dpu_ubwc_active = wantUbwc ? 1u : 0u;
    ++st->snap.dpu_flips;
    if (wantUbwc) ++st->snap.dpu_ubwc_flips;
    return true;
}

// Discovery and the initial CTL_1 start share a retry budget. Only a successful
// activation or a new external event replenishes it. The worker polls at 100 ms.
bool retryStreamLocked(ShengDpState *st) {
    st->quiescePending = true;
    syncDpHwOwnedLocked(st);
    if (st->startRetries >= ShengDpState::kMaxStartRetries) return false;
    ++st->startRetries;
    st->dirty = true;
    return true;
}

uint64_t armWakePendingLocked(ShengDpState *st);
bool dpNeedsExtClockLocked(const ShengDpState *st);

void failedPlugLocked(ShengDpState *st) {
    const bool keepForced = st->forcedPlugActive;
    st->linkReady = st->plugPending = st->hotplugReported = st->forcedPlugActive = false;
    ++st->hotplugGeneration;
    if (retryStreamLocked(st) && keepForced) {
        st->reprobeRetry = true;
        if (!st->systemSleeping && dpNeedsExtClockLocked(st)) {
            armWakePendingLocked(st);
        }
    }
}

bool trainAndStartLocked(ShengDpState *st, bool fourLane, bool reverse, bool enableTpg, bool sendVideo) {
    if (!st->snap.dpcd_ok) return false;
    const uint8_t phyMaxLanes = fourLane ? 4u : 2u;
    const uint8_t availLanes = (st->snap.dpcd.max_lanes < phyMaxLanes) ? st->snap.dpcd.max_lanes : phyMaxLanes;
    const uint32_t maxRate = st->snap.dpcd.max_link_rate_khz ? st->snap.dpcd.max_link_rate_khz : 270000u;

    ShengDpTiming mode;
    if (st->snap.edid.valid && st->modeIdx < st->snap.edid.mode_count &&
        st->snap.edid.modes[st->modeIdx].pixel_clock_khz <= sheng_dp_max_pclk_for_link(maxRate, availLanes)) {
        mode = st->snap.edid.modes[st->modeIdx];
    } else {
        (void)sheng_dp_pick_best_mode(&st->snap.edid, availLanes, maxRate, &mode);
    }

    const uint32_t prefRate = sheng_dp_choose_link_rate(&mode, availLanes, maxRate);
    static const uint32_t kDescRates[4] SHENG_DP_RO_CONST = {810000u, 540000u, 270000u, 162000u};

    // A stalled shutdown blocks every fallback. Let the worker poll it
    // instead of waiting for the same clock once per rate and lane map.
    const auto train = [&](uint32_t rate, uint8_t lanes) {
        return !st->quiescePending && dpTrainAt(st, rate, lanes, reverse);
    };
    bool trained = train(prefRate, availLanes);
    if (!trained) {
        for (unsigned r = 0; r < 4u && !trained; ++r) {
            if (kDescRates[r] > maxRate || kDescRates[r] == prefRate) continue;
            trained = train(kDescRates[r], availLanes);
        }
    }
    if (!trained && availLanes > 2u) {
        trained = train(prefRate, 2u) || train(270000u, 2u);
    }
    if (!trained) {
        // One automatic fallback for sheng data-lanes=<3 2 1 0> PCB lane ordering if straight 0xe4 did not train.
        const uint8_t altMap = (st->laneMap == SHENG_DP_LANE_MAP_STRAIGHT)
            ? SHENG_DP_LANE_MAP_REVERSED : SHENG_DP_LANE_MAP_STRAIGHT;
        st->laneMap = altMap;
        trained = train(prefRate, availLanes) || train(270000u, availLanes);
        if (!trained) st->laneMap = (altMap == SHENG_DP_LANE_MAP_REVERSED) ? SHENG_DP_LANE_MAP_STRAIGHT : SHENG_DP_LANE_MAP_REVERSED;
    }

    if (!trained) {
        IOLog("sheng dp: link train failed rate=%u lanes=%u map=%x cr=%u eq=%u\n",
              prefRate, availLanes, st->laneMap, st->snap.cr_ok, st->snap.eq_ok);
        return false;
    }

    // Re-check chosen mode against actual trained link capacity.
    if (mode.pixel_clock_khz > sheng_dp_max_pclk_for_link(st->snap.link_rate_khz, st->snap.link_lanes)) {
        (void)sheng_dp_pick_best_mode(&st->snap.edid, st->snap.link_lanes, st->snap.link_rate_khz, &mode);
    }
    const bool ok = dpProgramStream(st, mode, enableTpg, sendVideo);
    IOLog("sheng dp: trained %u/%uln map=%x mode=%ux%u@%u tpg=%u rdy=%u(%x)\n",
          st->snap.link_rate_khz, st->snap.link_lanes, st->laneMap,
          mode.h_active, mode.v_active, mode.refresh_hz,
          st->snap.tpg_enabled, st->snap.mainlink_ready, st->snap.mainlink_ready_raw);
    return ok;
}

void clearSinkInfo(ShengDpState *st) {
    st->snap.dpcd_ok = 0u;
    memset(&st->snap.dpcd, 0, sizeof(st->snap.dpcd));
    memset(st->dpcdRaw, 0, sizeof(st->dpcdRaw));
    st->snap.sink_count = 0u;
    st->snap.edid_bytes = 0u;
    memset(&st->snap.edid, 0, sizeof(st->snap.edid));
    st->snap.trained = 0u;
    st->snap.cr_ok = 0u;
    st->snap.eq_ok = 0u;
    st->snap.tpg_enabled = 0u;
    st->snap.mainlink_ready = 0u;
    st->snap.mainlink_ready_raw = 0u;
    st->snap.active_mode_valid = 0u;
}

// Called with the DP lock held. Count both worker and registration-time
// deliveries before exposing the context. The display rechecks the generation
// after acquiring its gate so an old plug cannot undo a newer unplug.
void deliverHotplugLocked(ShengDpState *st, bool connected) {
    st->hotplugReported = false;
    const uint64_t generation = ++st->hotplugGeneration;
    const ShengDpHotplugCb cb = st->hotplugCb;
    st->plugPending = connected && cb;
    if (!cb) return;
    void *ctx = st->hotplugCtx;
    ++st->hotplugInFlight;
    IOLockUnlock(st->lock);
    cb(connected, ctx, generation);
    IOLockLock(st->lock);
    // The gate, standby or EDID setup can fail before the frontend calls
    // dpu_start. A failed start or a newer cable event already retired its token.
    if (st->plugPending && generation == st->hotplugGeneration && !st->systemSleeping)
        failedPlugLocked(st);
    if (!--st->hotplugInFlight) IOLockWakeup(st->lock, &st->hotplugInFlight, false);
}

void disconnectHotplugLocked(ShengDpState *st) {
    // Withdraw replay before dropping the lock for the disconnect callback.
    // The diagnostic snapshot stays trained until teardown has finished.
    st->linkReady = st->modeRestartFailed = st->serviceReplacePending = false;
    if (st->plugPending) {
        ++st->hotplugGeneration;
        st->plugPending = false;
    }
    if (st->hotplugReported) deliverHotplugLocked(st, false);
}

void notifyHotplugUnlocked(ShengDpState *st, bool connected) {
    IOLockLock(st->lock);
    if (!connected) disconnectHotplugLocked(st);
    else if (st->linkReady && !st->systemSleeping && !st->plugPending && !st->hotplugReported)
        deliverHotplugLocked(st, true);
    IOLockUnlock(st->lock);
}

bool teardownDpLocked(ShengDpState *st, bool usbOnly, bool reverse, bool sendSinkD3) {
    // R13-M1 / R14-m1: invalidate prior resume-mode cache immediately when real disconnect/teardown
    // begins so an interrupted teardown cannot carry stale keepValid across a physical attachment change.
    st->keepValid = false;
    st->resumeTaken = false;
    const bool needAuxForD3 = sendSinkD3 && st->phyAuxReady && st->phyAuxRoutingValid && st->snap.dpcd_ok;
    if (!dpQuiesceLinkLocked(st, needAuxForD3)) {
        st->usbMuxTeardownPending = true;
        syncDpHwOwnedLocked(st);
        return false;
    }
    if (needAuxForD3) {
        (void)dpcdWriteByte(st, 0x00600u, 0x02u); // Sink D3 while cable still attached (sleep)
        phyPowerOff(st, false);
        if (!dispccDisableAuxClk(st)) {
            st->quiescePending = true;
            st->usbMuxTeardownPending = true;
            syncDpHwOwnedLocked(st);
            return false;
        }
    }
    (void)fsaConfigure(st, false, reverse);
    if (&qcom_ps5169_set_mode) {
        uint16_t id = 0u;
        const int rc = qcom_ps5169_set_mode(usbOnly ? SHENG_PS5169_USB : SHENG_PS5169_SAFE, reverse, &id);
        st->snap.ps5169_ok = (rc == 0) ? 1u : 0u;
        if (id) st->snap.ps5169_id = id;
    }
    if (&qcom_qmp_set_dp_mode) (void)qcom_qmp_set_dp_mode(false, false, reverse);
    clearSinkInfo(st);
    st->usbMuxTeardownPending = false;
    st->auxTeardownPending = false;
    st->pmTeardownPending = false;
    st->forcedPlugActive = false;
    st->cycleModeDeferred = false;
    st->explicitModePending = false;
    st->liveDisplayWithdrawn = false;
    st->appliedActive = false;
    st->irqWaitedMs = 0u;
    st->dpuRestarting = false;
    st->keepValid = false;
    st->snap.dp_active = 0u;
    __atomic_store_n(&st->dpActiveFlag, 0u, __ATOMIC_RELEASE);
    syncDpHwOwnedLocked(st);
    st->snap.stage = 1u;
    return true;
}

// Looks at the link after an HPD pulse until it is good (SHENG_DP_IRQ_KEEP) or has been bad for too long (SHENG_DP_IRQ_LOST).
// SHENG_DP_IRQ_WAIT: something newer has to be handled first; irqWaitedMs then makes the worker come back with the time already spent.
// Called with the lock held and returns with it held, but lets go of it between two looks.
int dpSettleIrqLocked(ShengDpState *st) {
    const uint8_t lanes = st->snap.link_lanes ? st->snap.link_lanes : 4u;
    uint32_t waited = st->irqWaitedMs;
    for (bool first = true;; first = false) {
        uint8_t status[8] = {};
        const bool ok = dpcdRead(st, 0x00200u, status, sizeof(status));
        const int action = sheng_dp_irq_action(ok ? 1 : 0, status, lanes, waited);
        if (action != SHENG_DP_IRQ_WAIT || first) {
            IOLog("sheng dp: hpd pulse aux=%u sink=%x irq=%x lanes=%x/%x align=%x after %u ms: %s\n",
                  ok ? 1u : 0u, status[0], status[1], status[2], status[3], status[4], waited,
                  action == SHENG_DP_IRQ_KEEP ? "keep" : (action == SHENG_DP_IRQ_WAIT ? "wait" : "lost"));
        }
        if (action != SHENG_DP_IRQ_WAIT) {
            st->irqWaitedMs = 0u;
            return action;
        }
        IOLockUnlock(st->lock);
        IOSleep(SHENG_DP_IRQ_POLL_MS);
        IOLockLock(st->lock);
        waited += SHENG_DP_IRQ_POLL_MS;
        if (st->systemSleeping || !st->phyAuxReady) {
            st->irqWaitedMs = 0u;   // the wake, or the next plug, starts over
            return SHENG_DP_IRQ_WAIT;
        }
        if (st->dirty || st->reprobeReq || st->reprobeRetry || st->teardownReq) {
            st->irqWaitedMs = waited;
            return SHENG_DP_IRQ_WAIT;
        }
    }
}

// Whether a notification leaves the running display alone: same lanes and orientation, the display up (or between two modes), and, after an
// HPD pulse, a link that is good or becomes good again in time.
bool dpKeepRunningLocked(ShengDpState *st, const ShengDpAltmodeEvent &ev, bool fourLane, bool reverse) {
    if (st->dpuStopping || !st->appliedActive || st->appliedFourLane != fourLane || st->appliedReverse != reverse || st->snap.trained == 0u) return false;
    if (st->dpLevel >= 3u && !(st->linkReady && (st->dpuActive || st->dpuRestarting) && st->hotplugReported)) return false;
    if (!ev.hpd_irq && st->irqWaitedMs == 0u) return true;
    return st->phyAuxReady && dpSettleIrqLocked(st) != SHENG_DP_IRQ_LOST;
}

uint32_t dpMsSince(uint64_t start) {
    uint64_t ns = 0u;
    absolutetime_to_nanoseconds(mach_absolute_time() - start, &ns);
    const uint64_t ms = ns / 1000000ull;
    return ms > 0xffffffffull ? 0xffffffffu : static_cast<uint32_t>(ms);
}

void probeHardwareReadOnly(ShengDpState *st) {
    (void)fsaEnsureProbed(st);
    if (mapWin(st->gcc39, SHENG_GCC_USB3_COM_AUX_PA, 0x1000u)) {
        st->snap.usb_com_aux = rd32(st->gcc39.va, SHENG_GCC_USB3_COM_AUX_OFF);
    }
    if (mapWin(st->dispCc, SHENG_DISPCC_BASE, SHENG_DISPCC_SIZE)) {
        st->snap.disp_gdsc = rd32(st->dispCc.va, SHENG_DISPCC_MDSS_GDSC);
        st->snap.disp_aux_cbcr = rd32(st->dispCc.va, SHENG_DISPCC_DPTX0_AUX_CBCR);
    }
    if (st->auxClkOn && mapWin(st->dpMmio, SHENG_DP_MMIO_BASE, SHENG_DP_MMIO_SIZE)) {
        st->snap.dp_hw_version = rd32(st->dpMmio.va + SHENG_DP_AHB_OFF, SHENG_DP_HW_VERSION);
    }
}

bool dpConfigureMuxLocked(ShengDpState *st, bool fourLane, bool reverse) {
    // R14-M1 / R15-m1 / R15-m2: invalidate cached routing & stale sink info and mark mux
    // cleanup pending BEFORE touching FSA4480 or PS5169 so any partial mux/QMP/AUX failure
    // can never leave stale routing, stale DPCD, or an unrestored retimer/SBU switch.
    st->phyAuxRoutingValid = false;
    st->usbMuxTeardownPending = true;
    clearSinkInfo(st);
    const bool fsaOk = fsaConfigure(st, true, reverse);
    bool psOk = false;
    uint16_t psId = 0u;
    if (&qcom_ps5169_set_mode) {
        psOk = qcom_ps5169_set_mode(fourLane ? SHENG_PS5169_DP4 : SHENG_PS5169_USB_DP2, reverse, &psId) == 0;
        st->snap.ps5169_ok = psOk ? 1u : 0u;
        if (psId) st->snap.ps5169_id = psId;
    }
    if (!fsaOk || !psOk) {
        IOLog("sheng dp: mux setup failed fsa=%u(%x) ps5169=%u(%x)\n",
              fsaOk ? 1u : 0u, st->snap.fsa_id, psOk ? 1u : 0u, st->snap.ps5169_id);
        return false;
    }
    st->snap.stage = 3u;
    return true;
}

bool runDpDiscoveryLocked(ShengDpState *st, bool fourLane, bool reverse, bool hpdHigh, bool forceProbe) {
    if (!dpConfigureMuxLocked(st, fourLane, reverse)) {
        return false;
    }

    if (!dispccEnableAuxClk(st) || !phyAuxInit(st, fourLane, reverse)) {
        IOLog("sheng dp: aux init failed gdsc=%x cbcr=%x com=%x\n",
              st->snap.disp_gdsc, st->snap.disp_aux_cbcr, st->snap.usb_com_aux);
        return false;
    }
    dpAuxEnable(st);
    st->snap.stage = 4u;

    if (!hpdHigh && !forceProbe) {
        clearSinkInfo(st);
        return false;
    }

    IOSleep(20);
    clearSinkInfo(st);

    if (dpcdRead(st, 0x00000u, st->dpcdRaw, sizeof(st->dpcdRaw))) {
        st->snap.dpcd_ok = sheng_dp_dpcd_parse(st->dpcdRaw, &st->snap.dpcd) ? 1u : 0u;
        uint8_t sc = 0u;
        if (dpcdRead(st, 0x00200u, &sc, 1u)) st->snap.sink_count = sc & 0x3fu;
    }

    memset(st->edidRaw, 0, sizeof(st->edidRaw));
    if (dpReadEdidBlock(st, 0u, st->edidRaw)) {
        uint32_t total = 128u;
        unsigned ext = st->edidRaw[126];
        if (ext > 3u) ext = 3u;
        for (unsigned b = 1u; b <= ext; ++b) {
            if (!dpReadEdidBlock(st, b, st->edidRaw + b * 128u)) break;
            total = (b + 1u) * 128u;
        }
        st->snap.edid_bytes = total;
        if (sheng_dp_edid_parse(st->edidRaw, total, &st->snap.edid)) {
            st->snap.stage = 5u;
        }
    }

    IOLog("sheng dp: phase1 lanes=%u rev=%u dpcd=%u(r%x/%u/%uln) edid=%u(%s %u modes)\n",
          fourLane ? 4u : 2u, reverse ? 1u : 0u, st->snap.dpcd_ok, st->snap.dpcd.rev,
          st->snap.dpcd.max_link_rate_khz, st->snap.dpcd.max_lanes,
          st->snap.edid.valid, st->snap.edid.name[0] ? st->snap.edid.name : st->snap.edid.mfg,
          st->snap.edid.mode_count);
    return st->snap.dpcd_ok != 0u;
}

// m3: strictly monotonic demand generation bumped under st->lock on every ext-clock request
// or zero-demand cleanup cancel so a delayed request captured before teardown finishes can never
// reuse the cancel generation and undo extClockRegateWanted in ShengDisplayStandby.
uint64_t nextExtClockDemandGenLocked(ShengDpState *st) {
    return ++st->extClockDemandGen;
}

// R12-M1 / R12-m1: distinguish active DPU/link/pixel/PHY-PLL hardware (which requires shared
// standby display clocks) from steady-state HPD-low AUX retention and AUX-only USB teardown
// (ShengDisplayStandby never gates DISP_CC_AHB or DPTX0_AUX; dpHwPoweredLocked() still tracks AUX
// for PM sleep-rail protection).
bool dpHasActivePipeOrLinkLocked(const ShengDpState *st) {
    return st->dpuActive || st->dpuStopping || st->clkSetupInProgress ||
           st->linkClkOn || st->linkRcgUpdatePending != ShengDpState::RcgIdle ||
           st->pixelClkOn || st->pixelClkOffPending ||
           st->pixelRcgUpdatePending != ShengDpState::RcgIdle ||
           st->phyPowered;
}

bool dpRoutingExhaustedLocked(const ShengDpState *st) {
    return st->routingExhausted && st->routingExhaustedGen == st->attachGen;
}

bool dpExplicitOffLocked(const ShengDpState *st) {
    return st->explicitOff && st->explicitOffGen == st->attachGen;
}

bool dpPendingExplicitOffLocked(const ShengDpState *st) {
    return (st->teardownReq && st->teardownReqGen == st->attachGen) ||
           (st->teardownInFlight && st->teardownInFlightGen == st->attachGen);
}

uint64_t armWakePendingLocked(ShengDpState *st) {
    st->wakePending = true;
    return ++st->wakePendingSeq;
}

bool dpTpgOnInFlightCurrentLocked(const ShengDpState *st) {
    return st->tpgOnInFlight && st->tpgOnInFlightSeq == st->tpgCtrlSeq;
}

bool dpTentativeTpgReviveLocked(const ShengDpState *st) {
    return (st->tpgOnReq || dpTpgOnInFlightCurrentLocked(st)) &&
           st->tpgReviveKind != ShengDpState::TpgReviveNone &&
           st->tpgReviveGen == st->attachGen;
}

// R22-M1: distinguish queued work that can genuinely restore a display withdrawn by TPG-on.
// On HPD-low, lane-map or mode-cycle alone enters AUX retention without forcing discovery,
// so only explicit reprobeReq or reprobeRetry owns recovery.
bool dpHasRecoveryForWithdrawnLocked(const ShengDpState *st, bool hpdHigh) {
    if (hpdHigh) {
        return st->dirty || st->modeRestartFailed || st->reprobeReq || st->reprobeRetry ||
               st->toggleLaneMapReq || st->cycleModeReq;
    }
    return st->reprobeReq || st->reprobeRetry;
}

// R23-m2: keep modeIdx synchronized with the actually activated raw EDID timing so a later
// control(1,7) advances from the displayed mode rather than repeating it.
void syncModeIdxLocked(ShengDpState *st, const ShengDpTiming &mode) {
    if (!st->snap.edid.valid || st->snap.edid.mode_count == 0u) return;
    const int at = sheng_dp_find_mode(st->snap.edid.modes, st->snap.edid.mode_count, &mode);
    if (at >= 0) st->modeIdx = static_cast<unsigned>(at);
}

bool dpPendingForcedTrainLocked(const ShengDpState *st) {
    if (sheng_dp_altmode_is_dp_active(&st->alt, nullptr, nullptr) == 0 ||
        dpRoutingExhaustedLocked(st) || dpExplicitOffLocked(st) || dpPendingExplicitOffLocked(st)) {
        return false;
    }
    const bool forcedReprobe = (st->reprobeReq || st->reprobeRetry || st->reprobeInFlight ||
                                (st->reprobeRetryInFlight && st->reprobeInFlightGen == st->attachGen)) &&
                               st->dpLevel >= 2u;
    const bool forcedTpg = (st->tpgOnReq || dpTpgOnInFlightCurrentLocked(st)) && !st->tpgOffReq;
    return forcedReprobe || forcedTpg;
}

// m3 / R12-m1 / R14-M1 / R17-m2 / R17-m3: require a currently active, non-exhausted, non-explicit-off
// DP alt mode with HPD asserted, a pending forced stream activation, or active DPU/link/pixel/PHY-PLL
// cleanup before requesting shared standby display clocks — never ungate for stale alt_valid, ordinary
// HPD-low AUX retention, exhausted routing, or pending/completed explicit off.
bool dpNeedsExtClockLocked(const ShengDpState *st) {
    const bool activeDpAlt = sheng_dp_altmode_is_dp_active(&st->alt, nullptr, nullptr) != 0 &&
                             st->alt.hpd_state != 0u &&
                             !dpRoutingExhaustedLocked(st) &&
                             !dpExplicitOffLocked(st) &&
                             !dpPendingExplicitOffLocked(st);
    return activeDpAlt || dpPendingForcedTrainLocked(st) || dpHasActivePipeOrLinkLocked(st);
}

bool dpRequestExtClockGen(uint64_t gen) {
    if (&sheng_display_standby_request_ext_clock_gen) {
        return sheng_display_standby_request_ext_clock_gen(gen);
    }
    return &sheng_display_standby_request_ext_clock && sheng_display_standby_request_ext_clock();
}

void dpCancelExtClockGen(uint64_t gen) {
    if (&sheng_display_standby_cancel_ext_clock_gen) {
        sheng_display_standby_cancel_ext_clock_gen(gen);
    } else if (&sheng_display_standby_cancel_ext_clock) {
        sheng_display_standby_cancel_ext_clock();
    }
}

// R13-m1 / R14-M1 / R19-M1 / R20-M1: service any pending full teardown (interrupted PM
// teardown, routing-exhaustion cleanup, or interrupted ordinary USB/explicit-off AUX teardown
// after rollover/wakePending), preserving queued recovery work and always publishing a strictly
// newer cancel gen after clean shutdown before recovery re-requests shared standby clocks.
// Refreshes cleanup routing from the CURRENT st->alt snapshot whenever attachGen rolled over.
bool dpTryPendingTeardownUnlocked(ShengDpState *st, bool requireNoActivePipe) {
    IOLockLock(st->lock);
    const bool needOrdinaryAuxCleanup = st->auxTeardownPending && st->wakePending;
    if (st->systemSleeping || (!st->pmTeardownPending && !needOrdinaryAuxCleanup) ||
        dpPendingExplicitOffLocked(st) ||
        (requireNoActivePipe && dpHasActivePipeOrLinkLocked(st))) {
        IOLockUnlock(st->lock);
        return false;
    }
    if (!st->pmTeardownPending || st->pmTeardownGen != st->attachGen) {
        st->pmTeardownUsbOnly = (st->alt.mux_ctrl == SHENG_DP_MUX_USB3_DP ||
                                 st->alt.mux_ctrl == SHENG_DP_MUX_USB3_ONLY);
        st->pmTeardownReverse = (st->alt.orientation == SHENG_DP_ORI_REVERSE);
        st->pmTeardownGen = st->attachGen;
    }
    const bool tdUsbOnly = st->pmTeardownUsbOnly;
    const bool tdReverse = st->pmTeardownReverse;
    const uint64_t tdGen = st->pmTeardownGen;
    const uint32_t tdAltCount = st->snap.alt_count;
    IOLockUnlock(st->lock);

    notifyHotplugUnlocked(st, false);

    bool cancelExt = false;
    uint64_t cancelGen = 0u;
    IOLockLock(st->lock);
    const bool stillPending = st->pmTeardownPending ||
                              (st->auxTeardownPending && st->wakePending);
    if (!st->systemSleeping && stillPending &&
        st->attachGen == tdGen && st->snap.alt_count == tdAltCount &&
        !dpPendingExplicitOffLocked(st) && (!requireNoActivePipe || !dpHasActivePipeOrLinkLocked(st))) {
        if (teardownDpLocked(st, tdUsbOnly, tdReverse, false)) {
            if (st->teardownReq && st->teardownReqGen != st->attachGen) {
                st->teardownReq = false;
                st->teardownRetrying = false;
            }
            st->extClockDemanded = false;
            st->wakePending = false;
            cancelExt = true;
            cancelGen = nextExtClockDemandGenLocked(st);
            const bool hasRecoveryWork = st->dirty || st->modeRestartFailed || st->reprobeReq ||
                                         st->reprobeRetry || st->tpgOnReq ||
                                         st->toggleLaneMapReq || st->cycleModeReq;
            if (hasRecoveryWork && dpNeedsExtClockLocked(st)) {
                armWakePendingLocked(st);
            }
        }
    }
    IOLockUnlock(st->lock);
    if (cancelExt) dpCancelExtClockGen(cancelGen);
    return true;
}

void dpWorker(void *param, wait_result_t) {
    auto *st = static_cast<ShengDpState *>(param);
    thread_set_thread_name(current_thread(), "sheng-dp");

    for (;;) {
        // R14-M1: finish current-gen AUX-only pending full teardown BEFORE the shared-clock
        // wakePending 50 ms retry loop so queued reprobe/PM-wake recovery with unavailable
        // standby clocks can never strand unfinished AUX shutdown or USB mux restoration.
        if (dpTryPendingTeardownUnlocked(st, true)) {
            IOSleep(100);
            continue;
        }
        IOLockLock(st->lock);
        if (st->systemSleeping) {
            IOLockUnlock(st->lock);
            IOSleep(100);
            continue;
        }
        const bool wakePending = st->wakePending;
        if (wakePending) st->wakePending = false;
        IOLockUnlock(st->lock);

        if (wakePending) {
            IOLockLock(st->lock);
            const bool needExtClock = dpNeedsExtClockLocked(st);
            const uint64_t startAttachGen = st->attachGen;
            const uint64_t demandGen = nextExtClockDemandGenLocked(st);
            st->extClockDemanded = needExtClock;
            IOLockUnlock(st->lock);
            if (!needExtClock) {
                // R12-M1: publish cancellation and fall through immediately so an AUX-only dirty
                // detach or teardownReq runs in this pass without waiting on shared standby clocks.
                dpCancelExtClockGen(demandGen);
            } else {
                // Shared-clock readiness/request only: never call wait_awake() from DP wakePending,
                // because wait_awake() clears wantOff and wakes the internal panel even with lid closed.
                // Always publish demandGen through dpRequestExtClockGen() (including when already ready)
                // so delayed cancellations from older generations cannot re-gate clocks under this attachment.
                const bool requested = dpRequestExtClockGen(demandGen);
                {
                    IOLockLock(st->lock);
                    const bool stillSleeping = st->systemSleeping;
                    const bool sameAttach = st->attachGen == startAttachGen;
                    const bool stillNeed = dpNeedsExtClockLocked(st);
                    uint64_t cancelGen = 0u;
                    if (!stillSleeping && !stillNeed) {
                        st->extClockDemanded = false;
                        cancelGen = nextExtClockDemandGenLocked(st);
                    } else if (!stillSleeping && stillNeed && (!requested || !sameAttach)) {
                        armWakePendingLocked(st);
                    }
                    IOLockUnlock(st->lock);
                    if (stillSleeping) continue;
                    if (!stillNeed) {
                        dpCancelExtClockGen(cancelGen);
                        continue;
                    }
                    if (!sameAttach) continue;
                    if (!requested) {
                        IOSleep(50);
                        continue;
                    }
                }
                IOSleep(150);
                IOLockLock(st->lock);
                const bool stillSleeping = st->systemSleeping;
                const bool sameAttachPost = st->attachGen == startAttachGen;
                const bool stillNeedPost = dpNeedsExtClockLocked(st);
                const bool dropAfterSleep = !stillSleeping && !stillNeedPost;
                const bool restartForNewGen = !stillSleeping && !sameAttachPost && stillNeedPost;
                uint64_t cancelGenPost = 0u;
                if (dropAfterSleep) {
                    st->extClockDemanded = false;
                    cancelGenPost = nextExtClockDemandGenLocked(st);
                } else if (restartForNewGen) {
                    armWakePendingLocked(st);
                }
                IOLockUnlock(st->lock);
                if (dropAfterSleep) {
                    dpCancelExtClockGen(cancelGenPost);
                    continue;
                }
                if (stillSleeping || restartForNewGen) continue;
            }
        }

        // R13-m1 / R14-M1: finish any remaining current-gen pending full teardown that needed
        // shared clocks for active pipe/link shutdown before entering the keepAux=true quiesce poll.
        if (dpTryPendingTeardownUnlocked(st, false)) {
            IOSleep(100);
            continue;
        }
        IOLockLock(st->lock);
        if (st->systemSleeping) {
            IOLockUnlock(st->lock);
            IOSleep(100);
            continue;
        }
        // Poll a delayed detach or clock shutdown without granting a start.
        // Leave the next event queued until the last PLL user is gone.
        if (st->quiescePending && !dpQuiesceLinkLocked(st, true)) {
            syncDpHwOwnedLocked(st);
            IOLockUnlock(st->lock);
            IOSleep(100);
            continue;
        }
        syncDpHwOwnedLocked(st);
        if (st->pixelClkOffPending && !st->modeRestartFailed) (void)dispccDisablePixelClk(st);
        if (st->extClockDemanded && !dpNeedsExtClockLocked(st)) {
            const uint64_t cancelGen = nextExtClockDemandGenLocked(st);
            st->extClockDemanded = false;
            IOLockUnlock(st->lock);
            dpCancelExtClockGen(cancelGen);
            IOLockLock(st->lock);
            if (st->systemSleeping) {
                IOLockUnlock(st->lock);
                IOSleep(100);
                continue;
            }
        }
        // R17-m3: recheck wakePending (and shared-clock readiness when forced stream activation is
        // pending) under lock immediately before consuming activation work so a late revival control
        // or freshly gated standby clocks cannot bypass shared-clock readiness.
        if ((st->wakePending ||
             (dpPendingForcedTrainLocked(st) && &sheng_display_standby_ext_clock_ready &&
              !sheng_display_standby_ext_clock_ready())) &&
            !dpPendingExplicitOffLocked(st)) {
            if (!st->wakePending) armWakePendingLocked(st);
            IOLockUnlock(st->lock);
            continue;
        }
        const bool dirty = st->dirty || st->modeRestartFailed;
        const bool reprobeExplicit = st->reprobeReq;
        const bool reprobe = reprobeExplicit || st->reprobeRetry;
        const auto attachGen = st->attachGen;
        const uint64_t capPmEpoch = st->pmEpoch;
        const uint64_t capTpgCtrlSeq = st->tpgCtrlSeq;
        const uint64_t capExplicitOffSeq = st->explicitOffSeq;
        const bool diagReq = st->diagProbeReq;
        const bool tearReq = st->teardownReq;
        const uint64_t tearReqGen = st->teardownReqGen;
        const bool runTearReq = tearReq && (tearReqGen == attachGen);
        const bool tearRetrying = runTearReq && st->teardownRetrying;
        const bool tpgOn = st->tpgOnReq;
        // Discard only the redundant control, never a coalesced HPD or probe.
        const bool tpgOff = st->tpgOffReq && (st->tpgOffAccepted || st->snap.tpg_enabled);
        const bool toggleMap = st->toggleLaneMapReq;
        const bool cycleMode = st->cycleModeReq;
        st->diagProbeReq = st->teardownReq = st->teardownRetrying = false;
        if (tearRetrying) {
            // R20-m1: retrying a previously captured explicit off consumes only teardownReq,
            // preserving any newer activation controls that arrived after the off was captured.
            st->teardownInFlight = true;
            st->teardownInFlightGen = tearReqGen;
        } else {
            st->dirty = st->reprobeReq = st->reprobeRetry = false;
            st->tpgOnReq = st->tpgOffReq = st->toggleLaneMapReq = st->cycleModeReq = false;
            st->tpgOffAccepted = false;
            if (runTearReq) {
                st->tpgReviveKind = ShengDpState::TpgReviveNone;
                st->teardownInFlight = true;
                st->teardownInFlightGen = tearReqGen;
            } else {
                st->reprobeInFlight = reprobeExplicit;
                st->reprobeRetryInFlight = reprobe && !reprobeExplicit;
                st->reprobeInFlightGen = attachGen;
                if (tpgOn) {
                    // R19-m1 / R21-m2 / R21-m3: keep tpgReviveKind intact across unlocked capture
                    // ONLY when TPG-on is the sole captured activation; independent activation work
                    // retires tentative restoration immediately, and capTpgCtrlSeq binds in-flight TPG.
                    if (dirty || reprobe || toggleMap || cycleMode) {
                        st->tpgReviveKind = ShengDpState::TpgReviveNone;
                    }
                    st->tpgOnInFlight = true;
                    st->tpgOnInFlightSeq = capTpgCtrlSeq;
                } else if (dirty || reprobe || toggleMap || cycleMode) {
                    st->tpgReviveKind = ShengDpState::TpgReviveNone;
                }
            }
        }
        const ShengDpAltmodeEvent ev = st->alt;
        const auto altCount = st->snap.alt_count;
        IOLockUnlock(st->lock);

        if (&sheng_ext_recover_scanout) sheng_ext_recover_scanout();
        if (diagReq) {
            IOLockLock(st->lock);
            probeHardwareReadOnly(st);
            IOLockUnlock(st->lock);
        }
        // R14-m2 / R17-m2: honor explicit teardown ONLY if it still belongs to the current
        // attachment generation; discard superseded retries so newer dirty work is never consumed,
        // while preserving in-flight explicit off across same-attachment duplicate alt_count ticks.
        if (runTearReq) {
            notifyHotplugUnlocked(st, false);
            bool cancelExt = false;
            uint64_t cancelGen = 0u;
            IOLockLock(st->lock);
            st->teardownInFlight = false;
            if (st->attachGen != tearReqGen) {
                // R13-m2 / R14-m2: a newer cable/orientation/HPD event arrived while unlocked;
                // discard stale SAFE teardown and re-evaluate the newer attachment next pass.
                st->dirty = true;
            } else if (st->teardownReq) {
                // A newer explicit teardown request was queued while unlocked; let the next pass handle it.
            } else if (st->systemSleeping) {
                st->teardownReq = true;
                st->teardownReqGen = tearReqGen;
                st->teardownRetrying = true;
            } else if (!teardownDpLocked(st, false, false, false)) {
                st->teardownReq = true;
                st->teardownReqGen = tearReqGen;
                st->teardownRetrying = true;
                // R20-M1: record the ordinary full-teardown obligation on ANY failure (including
                // link-clock stalls) so once preliminary quiesce drains the link, pre-clock cleanup
                // finishes AUX/mux shutdown before any wakePending rollover loop.
                st->auxTeardownPending = true;
            } else {
                // R17-m2 / R17-m3 / R18-m1: retire HPD-derived shared-clock demand on successful
                // current-gen explicit off unless newer activation work arrived while unlocked.
                // Re-arm wakePending if newer work arrived while teardownInFlight suppressed clock
                // demand; if TPG-on is the sole newer activation, record TpgReviveExplicitOff so
                // a superseding control(1,5) restores explicitOff and retires clock demand.
                const bool otherNewerWork = st->dirty || st->modeRestartFailed || st->reprobeReq ||
                                            st->reprobeRetry || st->toggleLaneMapReq || st->cycleModeReq;
                const bool newerWork = otherNewerWork || st->tpgOnReq;
                if (!newerWork) {
                    st->explicitOff = true;
                    st->explicitOffGen = tearReqGen;
                    st->wakePending = false;
                } else {
                    if (st->tpgOnReq && !otherNewerWork && st->tpgReviveKind == ShengDpState::TpgReviveNone) {
                        st->tpgReviveKind = ShengDpState::TpgReviveExplicitOff;
                        st->tpgReviveGen = tearReqGen;
                    }
                    if (!st->systemSleeping && dpNeedsExtClockLocked(st)) {
                        armWakePendingLocked(st);
                    }
                }
                if (!dpNeedsExtClockLocked(st)) {
                    st->extClockDemanded = false;
                    cancelExt = true;
                    cancelGen = nextExtClockDemandGenLocked(st);
                }
            }
            IOLockUnlock(st->lock);
            if (cancelExt) dpCancelExtClockGen(cancelGen);
        } else if (dirty || reprobe || tpgOn || tpgOff || toggleMap || cycleMode) {
            int fourLane = 0, reverse = 0;
            const bool active = sheng_dp_altmode_is_dp_active(&ev, &fourLane, &reverse) != 0;
            bool wantHotplugOn = false, wantHotplugOff = false;

            // Fast idempotent path: if DP is already trained & live with identical lane/orientation
            // (e.g. redundant PD power-role/contract notify while charging through a C2DP hub),
            // do NOT disturb the running QMP DP PHY PLL or DPU INTF_0 pipeline.
            IOLockLock(st->lock);
            st->tpgOnInFlight = false;
            st->reprobeInFlight = false;
            st->reprobeRetryInFlight = false;
            if (active && ev.hpd_state != 0u && !reprobe && !tpgOn && !tpgOff && !toggleMap && !cycleMode &&
                dpKeepRunningLocked(st, ev, fourLane != 0, reverse != 0)) {
                IOLockUnlock(st->lock);
                IOSleep(100);
                continue;
            }

            // Never reset DP PHY PLL or disable DISPCC link/pixel0 clocks while DPU INTF_0 is scanning out:
            // detach ShengExternalDisplay and stop INTF_0 first before any re-discovery or retrain.
            // R21-m4: accepted HPD-low TPG-off must also quiesce P0/link/pixel/PHY (including dp<3)
            // before entering HPD-low AUX retention and cancelling shared-clock demand.
            const bool tpgCurrentPre = (st->tpgCtrlSeq == capTpgCtrlSeq);
            const bool curTpgOnPre = tpgOn && tpgCurrentPre;
            const bool capForcedReprobePre = reprobe && st->dpLevel >= 2u;
            const bool capNeedsExtClockPre = active && (st->explicitOffSeq == capExplicitOffSeq) &&
                !dpRoutingExhaustedLocked(st) && !dpExplicitOffLocked(st) && !dpPendingExplicitOffLocked(st) &&
                (ev.hpd_state != 0u || capForcedReprobePre || curTpgOnPre || dpHasActivePipeOrLinkLocked(st));
            const bool clocksReadyPre = !(&sheng_display_standby_ext_clock_ready) ||
                                        sheng_display_standby_ext_clock_ready();
            const bool needHardwareReconfig = active &&
                (dirty || reprobe || curTpgOnPre ||
                 (tpgOff && tpgCurrentPre && (st->dpLevel >= 3u || !ev.hpd_state)) ||
                 toggleMap || cycleMode);
            const bool hadLiveDisplay = (st->hotplugReported || st->plugPending || st->dpuActive || st->linkReady) &&
                                        st->liveDisplayGen == attachGen;
            const bool willDisconnect = needHardwareReconfig && (clocksReadyPre || !capNeedsExtClockPre);
            const bool skippedDisconnectForClocks = needHardwareReconfig && !willDisconnect;
            // R23-m1: track live-display withdrawal strictly for an actual pending/captured TPG-on
            // transaction whose live display belonged to THIS attachGen (never an older generation).
            const bool tpgWithdrewLiveDisplay = willDisconnect && hadLiveDisplay && curTpgOnPre;
            if (tpgWithdrewLiveDisplay && !st->snap.tpg_enabled) {
                st->liveDisplayWithdrawn = true;
                st->liveDisplayWithdrawnGen = attachGen;
            }
            if (willDisconnect) disconnectHotplugLocked(st);

            // R21-m2 / R17-m3 / R22-m3: recompute TPG/off currency and shared-clock readiness
            // after the last unlock (including any disconnect callback) before committing hardware work.
            const bool tpgCurrent = (st->tpgCtrlSeq == capTpgCtrlSeq);
            const bool curTpgOn = tpgOn && tpgCurrent;
            const bool curTpgOff = tpgOff && tpgCurrent;
            const bool tpgSuperseded = (tpgOn || tpgOff) && !tpgCurrent;
            const bool supersededByOff = (st->explicitOffSeq != capExplicitOffSeq);
            const bool capForcedReprobe = reprobe && st->dpLevel >= 2u;
            const bool capNeedsExtClock = active && !supersededByOff &&
                !dpRoutingExhaustedLocked(st) && !dpExplicitOffLocked(st) && !dpPendingExplicitOffLocked(st) &&
                (ev.hpd_state != 0u || capForcedReprobe || curTpgOn || dpHasActivePipeOrLinkLocked(st));
            const bool clocksNotReady = capNeedsExtClock &&
                &sheng_display_standby_ext_clock_ready && !sheng_display_standby_ext_clock_ready();

            // A newer TPG request supersedes this one. Preserve other pending
            // controls across both a stale snapshot and a delayed shutdown.
            const auto requeueTpg = [&] {
                if (!st->tpgOnReq && !st->tpgOffReq) {
                    st->tpgOnReq = curTpgOn;
                    st->tpgOffReq = curTpgOff;
                }
                st->tpgOffAccepted = tpgOff && st->tpgOffReq;
            };
            const auto requeue = [&] {
                if (!supersededByOff) {
                    st->dirty |= dirty;
                    st->reprobeReq |= reprobeExplicit;
                    // Drop an automatic forced-probe retry if the attachment changed.
                    if (reprobe && !reprobeExplicit && attachGen == st->attachGen) st->reprobeRetry = true;
                    st->toggleLaneMapReq |= toggleMap;
                    st->cycleModeReq |= cycleMode;
                    requeueTpg();
                }
            };
            // R19-m1 / R20-m2 / R21-m2 / R17-m3 / R22-M1: revalidate sleep state, alt_count,
            // explicit off, wakePending, PM epoch, TPG/off sequences, clock readiness (including
            // any skipped pre-check disconnect), and restored inactive state before committing.
            const bool inactiveRestored = dpExplicitOffLocked(st) || dpRoutingExhaustedLocked(st);
            if (st->systemSleeping || altCount != st->snap.alt_count || st->teardownReq ||
                st->wakePending || st->pmEpoch != capPmEpoch || inactiveRestored ||
                tpgSuperseded || supersededByOff || clocksNotReady || skippedDisconnectForClocks) {
                if (!inactiveRestored) {
                    requeue();
                    // R22-M1 / R23-m1: if TPG-on withdrew a live display (on this pass or an earlier
                    // deferred pass of the same attachGen) and was superseded without a genuine
                    // recovery owner for the current HPD state, schedule recovery on this attachment.
                    const bool hadWithdrawnObligation = tpgWithdrewLiveDisplay ||
                        (st->liveDisplayWithdrawn && st->liveDisplayWithdrawnGen == attachGen);
                    if (hadWithdrawnObligation && active && st->attachGen == attachGen &&
                        !dpPendingExplicitOffLocked(st) && !supersededByOff) {
                        const bool hasRecovery = dpHasRecoveryForWithdrawnLocked(st, ev.hpd_state != 0u);
                        if (!hasRecovery && !st->tpgOnReq) {
                            st->dirty = true;
                            if (!ev.hpd_state) st->reprobeRetry = true;
                            st->liveDisplayWithdrawn = false;
                        } else if (hasRecovery) {
                            st->liveDisplayWithdrawn = false;
                        }
                    }
                    if (!st->systemSleeping && !dpPendingExplicitOffLocked(st) &&
                        dpNeedsExtClockLocked(st) &&
                        (st->pmEpoch != capPmEpoch || !st->extClockDemanded || clocksNotReady ||
                         skippedDisconnectForClocks)) {
                        armWakePendingLocked(st);
                    }
                }
                IOLockUnlock(st->lock);
                IOSleep(100);
                continue;
            }
            if (needHardwareReconfig) {
                st->irqWaitedMs = 0u;
                if (st->keepValid && !sheng_dp_resume_again(st->keepResumed ? 1 : 0, dpMsSince(st->keepSince))) st->keepValid = false;
                // Always quiesce DPU, DP_P0, DP_LINK, DISPCC link/pixel0 clocks, and PHY PLL
                // BEFORE runDpDiscoveryLocked()/phyAuxInit() can touch DP_PHY_CTRL SW_RESET_PLL.
                if (!dpQuiesceLinkLocked(st, true)) {
                    requeue();
                    IOLockUnlock(st->lock);
                    IOSleep(100);
                    continue;
                }
            }
            // R22-M1 / R24-m2: retain liveDisplayWithdrawn and tentative tpgReviveKind across
            // pre-training discovery/deferrals while TPG-on has not yet trained; clear immediately
            // only for non-TPG activation commits.
            if (!curTpgOn || dirty || reprobe || toggleMap || cycleMode) {
                st->tpgReviveKind = ShengDpState::TpgReviveNone;
            }
            if (!curTpgOn && !st->tpgOnReq) {
                st->liveDisplayWithdrawn = false;
            }
            if (toggleMap) {
                st->laneMap = (st->laneMap == SHENG_DP_LANE_MAP_STRAIGHT)
                    ? SHENG_DP_LANE_MAP_REVERSED : SHENG_DP_LANE_MAP_STRAIGHT;
                st->snap.lane_map = st->laneMap;
            }
            if (active) {
                st->snap.dp_active = 1u;
                __atomic_store_n(&st->dpActiveFlag, 1u, __ATOMIC_RELEASE);
            }
            st->snap.four_lane = fourLane ? 1u : 0u;
            st->snap.reverse = reverse ? 1u : 0u;

            if (active) {
                const bool forceProbe = reprobe || curTpgOn;
                // R13-M1: allow the HPD-low AUX retention shortcut ONLY when no teardown is pending
                // and the already-programmed QMP/mux lane mode & orientation match this attachment.
                const bool routingMatches = st->phyAuxReady && st->phyAuxRoutingValid &&
                                            !st->usbMuxTeardownPending && !st->pmTeardownPending &&
                                            st->phyAuxFourLane == (fourLane != 0) &&
                                            st->phyAuxReverse == (reverse != 0);
                if (!ev.hpd_state && !forceProbe && routingMatches) {
                    // HPD dropped on the same DP attachment (or accepted HPD-low TPG-off):
                    // link is already safely quiesced above; keep AUX armed without resetting DP PHY PLL.
                    if (cycleMode) {
                        st->cycleModeDeferred = true;
                        st->cycleModeDeferredGen = st->attachGen;
                    }
                    clearSinkInfo(st);
                    st->appliedActive = false;
                    st->snap.stage = 4u;
                    wantHotplugOff = true;
                } else {
                    const bool reuseCachedDiscovery = !dirty && !reprobe && routingMatches && st->snap.dpcd_ok;
                    const bool freshDiscovered = !reuseCachedDiscovery &&
                        runDpDiscoveryLocked(st, fourLane != 0, reverse != 0, ev.hpd_state != 0u, forceProbe);
                    const bool discovered = reuseCachedDiscovery || freshDiscovered;
                    const bool auxInitOk = st->phyAuxReady && st->phyAuxRoutingValid &&
                                           !st->usbMuxTeardownPending && !st->pmTeardownPending &&
                                           st->phyAuxFourLane == (fourLane != 0) &&
                                           st->phyAuxReverse == (reverse != 0);
                    const bool routingFailed = !auxInitOk;
                    // R14-m1: clear PAN-reset continuity barrier ONLY when runDpDiscoveryLocked()
                    // actually ran and succeeded — never from cached discovery reuse (e.g. ctrl 6/7).
                    if (freshDiscovered && auxInitOk) st->keepResetBlocked = false;
                    // R21-m1 / R22-m1 / R23-m3: advance modeIdx AFTER discovery populates real
                    // (non-synthetic-fallback) sink modes, and carry one-shot explicitModePending
                    // into frontend plug selection.
                    const bool wantCycleMode = cycleMode ||
                        (st->cycleModeDeferred && st->cycleModeDeferredGen == st->attachGen);
                    const bool hasRealEdidModes = st->snap.edid.valid && !st->snap.edid.synthetic_fallback &&
                                                  st->snap.edid.mode_count > 0u;
                    bool cycleModeApplied = false;
                    bool explicitModeMatchedReal = false;
                    if (wantCycleMode && discovered && auxInitOk && hasRealEdidModes) {
                        st->modeIdx = (st->modeIdx + 1u) % st->snap.edid.mode_count;
                        cycleModeApplied = true;
                        st->cycleModeDeferred = false;
                        if (st->dpLevel >= 3u) {
                            st->explicitModePending = true;
                            st->explicitModeGen = st->attachGen;
                            st->explicitMode = st->snap.edid.modes[st->modeIdx];
                        }
                    } else if (!cycleModeApplied && discovered && auxInitOk &&
                               st->explicitModePending && st->explicitModeGen == st->attachGen &&
                               hasRealEdidModes) {
                        // R21-m1: resolve an already-pending explicit timing against a newly
                        // discovered (possibly reordered) real mode list before training picks modeIdx.
                        const int at = sheng_dp_find_mode(st->snap.edid.modes, st->snap.edid.mode_count,
                                                          &st->explicitMode);
                        if (at >= 0) {
                            st->modeIdx = static_cast<unsigned>(at);
                            explicitModeMatchedReal = true;
                        } else {
                            st->explicitModePending = false;
                        }
                    }
                    const bool sinkReady = discovered && sheng_dp_sink_ready_for_display(
                        st->dpLevel, st->snap.dpcd_ok, st->snap.dpcd.downstream_present,
                        st->snap.sink_count, st->snap.edid.valid, st->snap.edid.mode_count,
                        forceProbe ? 1 : 0) != 0;
                    const bool wantTpg = curTpgOn || (!curTpgOff && st->dpLevel == 2u);
                    // R22-m2: keep dp=1 AUX/EDID discovery-only unless explicit TPG (wantTpg) was
                    // requested, keeping actual link training aligned with dpPendingForcedTrainLocked().
                    const bool wantTrain = sinkReady && (wantTpg || st->dpLevel >= 2u);
                    bool retry = st->auxRcgUpdatePending || routingFailed;
                    if (curTpgOff && !needHardwareReconfig && st->dpLevel < 3u &&
                        !st->dpuActive && st->snap.trained && st->snap.active_mode_valid) {
                        (void)dpProgramStream(st, st->snap.active_mode, false, false);
                    } else if (wantTrain) {
                        // R23-m4 / R24-m2: standby can withdraw shared-clock readiness during fresh
                        // discovery's 20 ms settle/AUX reads; revalidate immediately before training,
                        // preserving tentative TPG revival and liveDisplayWithdrawn without manufacturing
                        // independent dirty work or burning retries.
                        if (&sheng_display_standby_ext_clock_ready &&
                            !sheng_display_standby_ext_clock_ready()) {
                            const bool tentativeTpgOnly = curTpgOn && !dirty && !reprobe &&
                                                          !toggleMap && !cycleMode &&
                                                          st->tpgReviveKind != ShengDpState::TpgReviveNone &&
                                                          st->tpgReviveGen == st->attachGen;
                            if (!tentativeTpgOnly) {
                                st->dirty |= dirty || (ev.hpd_state != 0u);
                            }
                            st->reprobeReq |= reprobeExplicit;
                            if (reprobe && !reprobeExplicit && attachGen == st->attachGen) {
                                st->reprobeRetry = true;
                            }
                            if (cycleMode && !cycleModeApplied) st->cycleModeReq = true;
                            requeueTpg();
                            if (!st->systemSleeping && !dpPendingExplicitOffLocked(st) &&
                                dpNeedsExtClockLocked(st)) {
                                armWakePendingLocked(st);
                            }
                            IOLockUnlock(st->lock);
                            IOSleep(100);
                            continue;
                        }
                        const bool sendVid = wantTpg || (st->dpLevel == 2u);
                        if (trainAndStartLocked(st, fourLane != 0, reverse != 0, wantTpg, sendVid)) {
                            st->tpgReviveKind = ShengDpState::TpgReviveNone;
                            st->liveDisplayWithdrawn = false;
                            st->appliedActive = true;
                            st->appliedFourLane = (fourLane != 0);
                            st->appliedReverse = (reverse != 0);
                            st->linkReady = st->dpLevel >= 3u && !wantTpg;
                            if (st->linkReady) st->liveDisplayGen = st->attachGen;
                            // Standalone streams finish here. CTL_1 must still start on a display link.
                            if (sendVid && st->snap.mainlink_ready) st->startRetries = 0;
                            wantHotplugOn = st->linkReady;
                            st->forcedPlugActive = wantHotplugOn && reprobe && !ev.hpd_state;
                            if (st->explicitModePending && st->explicitModeGen == st->attachGen) {
                                if (wantHotplugOn && st->snap.active_mode_valid) {
                                    // R21-m1: only update explicitMode when active_mode matches a real EDID timing.
                                    if (hasRealEdidModes && (cycleModeApplied || explicitModeMatchedReal) &&
                                        sheng_dp_find_mode(st->snap.edid.modes, st->snap.edid.mode_count,
                                                           &st->snap.active_mode) >= 0) {
                                        st->explicitMode = st->snap.active_mode;
                                    }
                                } else if (sendVid && st->snap.mainlink_ready) {
                                    st->explicitModePending = false;
                                }
                            }
                        } else {
                            // A blocked fallback or a partially enabled final
                            // attempt needs a new start after shutdown drains.
                            const bool streamFailed = st->snap.trained && st->dpLevel >= 3u && !wantTpg;
                            retry = st->quiescePending || !dpQuiesceLinkLocked(st, true) || streamFailed;
                        }
                    } else {
                        if (st->snap.dpcd_ok && !sinkReady) {
                            IOLog("sheng dp: idle sink dpcd=1 dwn=%u sink=%u edid=%u modes=%u (waiting for powered display)\n",
                                  st->snap.dpcd.downstream_present, st->snap.sink_count,
                                  st->snap.edid.valid, st->snap.edid.mode_count);
                        }
                        (void)dpQuiesceLinkLocked(st, true);
                        st->appliedActive = false;
                        // R15-m3 / R16-m1 / R17-m1: reset retry budget whenever routing/AUX
                        // initialized cleanly with no pending retry in the no-training branch
                        // (HPD-low retention, idle downstream branch, unanswered DPCD, or dp=1
                        // discovery-only), so a later HPD IRQ triggers rediscovery while
                        // preserving exhausted stream-training duplicate suppression (wantTrain).
                        if (auxInitOk && !retry) {
                            st->startRetries = 0;
                            st->tpgReviveKind = ShengDpState::TpgReviveNone;
                            if (!curTpgOn) st->liveDisplayWithdrawn = false;
                        }
                        if (!ev.hpd_state || !sinkReady) wantHotplugOff = true;
                    }
                    // R14-M1: schedule bounded attachment-scoped retries when mux/QMP/AUX routing
                    // setup failed even with HPD low; if routing retries exhaust, mark routing
                    // exhausted (excluding it from HPD-derived shared-clock demand) and schedule
                    // full generation-checked teardown using current USB/SAFE & orientation.
                    if ((routingFailed || (retry && (ev.hpd_state || forceProbe))) && retryStreamLocked(st)) {
                        // R22-m1: requeue unscoped cycleModeReq ONLY for an ordinary explicit cycle;
                        // deferred-only intent remains strictly inside generation-scoped cycleModeDeferred.
                        if (reprobe && attachGen == st->attachGen) st->reprobeRetry = true;
                        if (cycleMode && !cycleModeApplied) st->cycleModeReq = true;
                        requeueTpg();
                    } else if (routingFailed) {
                        st->tpgReviveKind = ShengDpState::TpgReviveNone;
                        st->liveDisplayWithdrawn = false;
                        st->cycleModeDeferred = false;
                        st->explicitModePending = false;
                        st->routingExhausted = true;
                        st->routingExhaustedGen = st->attachGen;
                        st->wakePending = false;
                        st->pmTeardownPending = true;
                        st->pmTeardownUsbOnly = (st->alt.mux_ctrl == SHENG_DP_MUX_USB3_DP ||
                                                 st->alt.mux_ctrl == SHENG_DP_MUX_USB3_ONLY);
                        st->pmTeardownReverse = (st->alt.orientation == SHENG_DP_ORI_REVERSE);
                        st->pmTeardownGen = st->attachGen;
                        st->usbMuxTeardownPending = true;
                        syncDpHwOwnedLocked(st);
                    } else if (wantCycleMode && !cycleModeApplied) {
                        // R22-m1: preserve unapplied mode-cycle intent across temporary unanswered
                        // DPCD / unavailable EDID until the next eligible discovery on this attachment.
                        st->cycleModeDeferred = true;
                        st->cycleModeDeferredGen = st->attachGen;
                    }
                }
            } else if (st->phyAuxReady || st->auxClkOn || st->auxRcgUpdatePending || st->linkClkOn ||
                       st->pixelClkOn || st->pixelClkOffPending || st->phyPowered || st->dpuActive ||
                       st->usbMuxTeardownPending || st->pmTeardownPending ||
                       st->snap.stage > 2u || st->hotplugReported) {
                wantHotplugOff = true;
            } else {
                st->appliedActive = false;
                st->snap.dp_active = 0u;
                __atomic_store_n(&st->dpActiveFlag, 0u, __ATOMIC_RELEASE);
                st->snap.stage = st->snap.alt_valid ? 2u : 1u;
            }
            IOLockUnlock(st->lock);

            if (wantHotplugOff) {
                notifyHotplugUnlocked(st, false);
                bool cancelExt = false;
                uint64_t cancelGen = 0u;
                IOLockLock(st->lock);
                if (!active) {
                    // R13-m2: revalidate sleep state, alt_count, and attachment generation after
                    // dropping st->lock for notifyHotplugUnlocked() so a newer USB3/orientation/active
                    // event is never overwritten by an obsolete SAFE/orientation mux snapshot.
                    if (st->systemSleeping) {
                        // R14-m4: if PM entered while usbMuxTeardownPending was still set, keep
                        // dirty armed so wake cannot strand USB mux restoration if PM skipped it.
                        if (st->usbMuxTeardownPending) st->dirty = true;
                    } else if (st->snap.alt_count != altCount || st->attachGen != attachGen || st->teardownReq) {
                        st->dirty = true;
                    } else if (!teardownDpLocked(st, ev.mux_ctrl == SHENG_DP_MUX_USB3_ONLY, reverse != 0, false)) {
                        st->dirty = true; // Finish USB mux teardown on the next inactive pass.
                        st->auxTeardownPending = true;
                    } else if (!dpNeedsExtClockLocked(st)) {
                        st->extClockDemanded = false;
                        cancelExt = true;
                        cancelGen = nextExtClockDemandGenLocked(st);
                    }
                } else if (!st->systemSleeping && !dpNeedsExtClockLocked(st)) {
                    st->extClockDemanded = false;
                    cancelExt = true;
                    cancelGen = nextExtClockDemandGenLocked(st);
                }
                IOLockUnlock(st->lock);
                if (cancelExt) dpCancelExtClockGen(cancelGen);
            } else if (wantHotplugOn) {
                notifyHotplugUnlocked(st, true);
            }
        }
        IOSleep(100);
    }
}

} // namespace

extern "C" {

void sheng_dp_probe(void) {
    const uint32_t lvl = dpBootArgLevel();
    if (!lvl) return;
    if (__atomic_load_n(&gDp, __ATOMIC_ACQUIRE)) return;

    auto *st = static_cast<ShengDpState *>(IOMallocData(sizeof(ShengDpState)));
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->lock = IOLockAlloc();
    if (!st->lock) {
        IOFreeData(st, sizeof(ShengDpState));
        return;
    }
    st->dpLevel = static_cast<uint8_t>(lvl);
    st->laneMap = SHENG_DP_LANE_MAP_STRAIGHT;
    st->snap.enabled = 1u;
    st->snap.dp_level = static_cast<uint8_t>(lvl);
    st->snap.stage = 1u;
    st->snap.lane_map = st->laneMap;
    __atomic_store_n(&gDpLevel, lvl, __ATOMIC_RELEASE);
    __atomic_store_n(&gDp, st, __ATOMIC_RELEASE);
    if (__atomic_exchange_n(&gEarlyAltValid, 0u, __ATOMIC_ACQ_REL)) {
        IOLockLock(st->lock);
        if (!st->snap.alt_valid) {
            st->alt = gEarlyAlt;
            st->snap.alt_valid = 1u;
            st->snap.alt_count = 1u;
            st->snap.svid = st->alt.svid;
            st->snap.mux_ctrl = st->alt.mux_ctrl;
            st->snap.pin_assign = st->alt.pin_assign;
            st->snap.hpd_state = st->alt.hpd_state;
            st->snap.reverse = (st->alt.orientation == SHENG_DP_ORI_REVERSE) ? 1u : 0u;
            st->snap.stage = 2u;
            st->dirty = true;
        }
        IOLockUnlock(st->lock);
    }

    thread_t th = nullptr;
    if (kernel_thread_start(dpWorker, st, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    }
}

uint32_t sheng_dp_altmode_start(uint8_t *out) {
    if (!out || (!__atomic_load_n(&gDpLevel, __ATOMIC_ACQUIRE) && !dpBootArgLevel())) return 0u;
    return sheng_dp_altmode_encode_pan_en(out);
}

bool sheng_dp_altmode_is_acked(void) {
    return __atomic_load_n(&gPanEnAcked, __ATOMIC_ACQUIRE) != 0u;
}

void sheng_dp_altmode_note_sent(uint32_t retries) {
    __atomic_store_n(&gPanEnSent, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gPanEnRetries, retries, __ATOMIC_RELEASE);
}

void sheng_dp_altmode_reset_link(void) {
    __atomic_store_n(&gPanEnSent, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gPanEnAcked, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gPanEnRetries, 0u, __ATOMIC_RELEASE);
    // R14-m1: PAN link reset breaks attachment continuity; invalidate cached resume mode
    // and block late resume-cache commits until fresh discovery completes.
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (st && st->lock) {
        IOLockLock(st->lock);
        st->keepValid = false;
        st->resumeTaken = false;
        st->keepResetBlocked = true;
        IOLockUnlock(st->lock);
    }
}

uint32_t sheng_dp_altmode_receive(const uint8_t *data, uint32_t length, uint8_t *out) {
    if (!__atomic_load_n(&gDpLevel, __ATOMIC_ACQUIRE) && !dpBootArgLevel()) return 0u;
    __atomic_fetch_add(&gPanRxCount, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&gPanLastLen, length, __ATOMIC_RELEASE);
    if (data && length >= 12u) {
        __atomic_store_n(&gPanLastOp, sheng_dp_le32(data + 8u), __ATOMIC_RELEASE);
    }
    if (data && length >= 16u) {
        __atomic_store_n(&gPanLastRes, sheng_dp_le32(data + 12u), __ATOMIC_RELEASE);
    }
    ShengDpAltmodeEvent ev;
    const int kind = sheng_dp_altmode_decode(data, length, &ev);
    if (kind == SHENG_DP_ALT_ACK) {
        __atomic_store_n(&gPanEnAcked, 1u, __ATOMIC_RELEASE);
        return 0u;
    }
    if (kind != SHENG_DP_ALT_NOTIFY) return 0u;

    __atomic_store_n(&gPanEnAcked, 1u, __ATOMIC_RELEASE);
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (st && st->lock) {
        IOLockLock(st->lock);
        const bool attachChanged = st->alt.mux_ctrl != ev.mux_ctrl || st->alt.orientation != ev.orientation ||
                                   st->alt.svid != ev.svid || st->alt.hpd_state != ev.hpd_state;
        if (attachChanged) {
            // A plug may be waiting for the display gate. Withdraw it now,
            // but keep a running display's disconnect (including a mode cut).
            if (st->plugPending || st->hotplugReported) ++st->hotplugGeneration;
            ++st->attachGen;
            st->reprobeRetry = false;
            st->forcedPlugActive = false;
            st->cycleModeDeferred = false;
            st->explicitModePending = false;
            st->liveDisplayWithdrawn = false;
            st->plugPending = st->linkReady = st->modeRestartFailed = st->serviceReplacePending = false;
            st->snap.trained = st->snap.active_mode_valid = 0u;
            // R15-m2: clear stale DPCD validity on EVERY attachment-generation change (including
            // HPD-only transitions) so pending blank/PM sleep cannot send D3 to an undiscovered sink,
            // while preserving keepValid independently for same-attachment HPD-low resume.
            st->snap.dpcd_ok = 0u;
            st->startRetries = 0;
            st->routingExhausted = false;
            st->explicitOff = false;
            st->tpgReviveKind = ShengDpState::TpgReviveNone;
            // R13-M1 / R14-m1: leaving DP altmode OR changing known cable orientation invalidates
            // cached resume-mode state immediately (keeping same-attachment HPD-low resume intact).
            const bool orientationChanged = st->snap.alt_valid != 0u &&
                                            st->alt.orientation != SHENG_DP_ORI_NONE &&
                                            ev.orientation != st->alt.orientation;
            if (sheng_dp_altmode_is_dp_active(&ev, nullptr, nullptr) == 0 || orientationChanged) {
                st->keepValid = false;
                st->resumeTaken = false;
            }
        }
        st->alt = ev;
        st->snap.alt_valid = 1u;
        ++st->snap.alt_count;
        st->snap.svid = ev.svid;
        st->snap.mux_ctrl = ev.mux_ctrl;
        st->snap.pin_assign = ev.pin_assign;
        st->snap.hpd_state = ev.hpd_state;
        st->snap.reverse = (ev.orientation == SHENG_DP_ORI_REVERSE) ? 1u : 0u;
        if (st->snap.stage < 2u) st->snap.stage = 2u;
        // Duplicate PD notifications cannot renew an exhausted start budget, silently undo
        // explicit off, or defeat a pending tentative TPG revival before control(1,5) cancels it.
        const bool suppressTentativeDup = !attachChanged && !ev.hpd_irq && dpTentativeTpgReviveLocked(st);
        if (st->startRetries < ShengDpState::kMaxStartRetries &&
            !dpExplicitOffLocked(st) && !dpPendingExplicitOffLocked(st) &&
            !suppressTentativeDup) {
            st->dirty = true;
            // R21-m3: a genuine independent HPD IRQ retires tentative TPG restoration immediately
            // so a subsequent control(1,5) cancels only TPG and never discards the IRQ.
            if (ev.hpd_irq) {
                st->tpgReviveKind = ShengDpState::TpgReviveNone;
            }
        }
        const bool activeDpHpd = sheng_dp_altmode_is_dp_active(&st->alt, nullptr, nullptr) != 0 &&
                                 st->alt.hpd_state != 0u &&
                                 !dpRoutingExhaustedLocked(st) &&
                                 !dpExplicitOffLocked(st) &&
                                 !dpPendingExplicitOffLocked(st);
        const bool pendingForced = dpPendingForcedTrainLocked(st);
        const bool needExtAfter = activeDpHpd || pendingForced || dpHasActivePipeOrLinkLocked(st);
        const bool isSleeping = st->systemSleeping;
        const bool wasWakePending = st->wakePending;
        const uint64_t reqAttachGen = st->attachGen;
        const uint64_t curGen = nextExtClockDemandGenLocked(st);
        uint64_t armedWakeSeq = 0u;
        if (!needExtAfter) {
            st->wakePending = false;
            st->extClockDemanded = false;
        } else if (!isSleeping) {
            // R19-m2 / R17-m3: publish readiness-pending atomically with HPD-derived or newly
            // eligible forced activation work before unlocking so dpWorker cannot consume work
            // ahead of a failing clock request, without delaying active-link teardown on inactive
            // (e.g. USB3_ONLY) events.
            st->extClockDemanded = true;
            if (((activeDpHpd && st->dirty) || pendingForced) && !wasWakePending) {
                armedWakeSeq = armWakePendingLocked(st);
            }
        }
        IOLockUnlock(st->lock);
        if (!needExtAfter) {
            dpCancelExtClockGen(curGen);
        } else if (!isSleeping) {
            // Publish curGen even when clocks are already ready so delayed older cancellations
            // cannot re-gate clocks under this attachment; revalidate under st->lock after BOTH
            // true and false returns so teardown completing while unlocked issues a strictly newer cancel.
            const bool requested = dpRequestExtClockGen(curGen);
            bool needCompensatingCancel = false;
            uint64_t cancelGen = 0u;
            IOLockLock(st->lock);
            if (!st->systemSleeping) {
                if (!dpNeedsExtClockLocked(st)) {
                    st->wakePending = false;
                    st->extClockDemanded = false;
                    needCompensatingCancel = true;
                    cancelGen = nextExtClockDemandGenLocked(st);
                } else if (requested) {
                    // R19-m2: clear wakePending ONLY if THIS call armed it and still owns wakePendingSeq.
                    if (armedWakeSeq != 0u && st->wakePendingSeq == armedWakeSeq &&
                        st->attachGen == reqAttachGen && st->extClockDemandGen == curGen) {
                        st->wakePending = false;
                    }
                } else {
                    armWakePendingLocked(st);
                    st->extClockDemanded = true;
                }
            }
            IOLockUnlock(st->lock);
            if (needCompensatingCancel) {
                dpCancelExtClockGen(cancelGen);
            }
        }
    } else {
        gEarlyAlt = ev;
        __atomic_store_n(&gEarlyAltValid, 1u, __ATOMIC_RELEASE);
    }
    if (!out) return 0u;
    __atomic_fetch_add(&gPanAckSent, 1u, __ATOMIC_RELAXED);
    return sheng_dp_altmode_encode_pan_ack(out, ev.port_idx);
}

size_t sheng_dp_format_report(char *out, size_t capacity) {
    if (!out || capacity == 0u) return 0u;
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    ShengDpStatusSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    bool haveRegs = false;
    uint32_t dbgCtlFlush = 0u, dbgCtlFetch = 0u, dbgCtlIntf = 0u, dbgCtlMaster = 0u, dbgIntfEn = 0u, dbgIntfCfg = 0u;
    uint32_t dbgQuiesce = 0u, dbgStopping = 0u, dbgDetach = 0u, dbgHpRep = 0u, dbgLinkReady = 0u, dbgRetries = 0u;
    if (st && st->lock) {
        IOLockLock(st->lock);
        snap = st->snap;
        dbgQuiesce = st->quiescePending ? 1u : 0u;
        dbgStopping = st->dpuStopping ? 1u : 0u;
        dbgDetach = st->dpuDetachLatched ? 1u : 0u;
        dbgHpRep = st->hotplugReported ? 1u : 0u;
        dbgLinkReady = st->linkReady ? 1u : 0u;
        dbgRetries = st->startRetries;
        if (st->dpuActive && st->mdss.va && !st->systemSleeping && st->pixelClkOn) {
            snap.dpu_frames = rd32(st->mdss.va, SHENG_DPU_INTF0 + 0x0acu);
            dbgCtlFlush = rd32(st->mdss.va, SHENG_DPU_CTL1 + 0x018u);
            dbgCtlFetch = rd32(st->mdss.va, SHENG_DPU_CTL1 + 0x0fcu);
            dbgCtlIntf = rd32(st->mdss.va, SHENG_DPU_CTL1 + 0x0f4u);
            dbgCtlMaster = rd32(st->mdss.va, SHENG_DPU_CTL1 + 0x134u);
            dbgIntfEn = rd32(st->mdss.va, SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN);
            dbgIntfCfg = rd32(st->mdss.va, SHENG_DPU_INTF0 + SHENG_DISP_INTF_STATUS);
            haveRegs = true;
        }
        IOLockUnlock(st->lock);
        if (&sheng_ext_vblank_count) snap.ext_vblanks = sheng_ext_vblank_count();
        if (&sheng_ext_underrun_count) snap.ext_underruns = sheng_ext_underrun_count();
    }
    snap.pan_en_sent = __atomic_load_n(&gPanEnSent, __ATOMIC_ACQUIRE) ? 1u : 0u;
    snap.pan_en_acked = __atomic_load_n(&gPanEnAcked, __ATOMIC_ACQUIRE) ? 1u : 0u;
    snap.pan_en_retries = static_cast<uint8_t>(__atomic_load_n(&gPanEnRetries, __ATOMIC_ACQUIRE) & 0xffu);
    snap.pan_rx_count = __atomic_load_n(&gPanRxCount, __ATOMIC_ACQUIRE);
    snap.pan_ack_sent = __atomic_load_n(&gPanAckSent, __ATOMIC_ACQUIRE);
    snap.pan_last_op = __atomic_load_n(&gPanLastOp, __ATOMIC_ACQUIRE);
    snap.pan_last_len = __atomic_load_n(&gPanLastLen, __ATOMIC_ACQUIRE);
    snap.pan_last_res = __atomic_load_n(&gPanLastRes, __ATOMIC_ACQUIRE);
    size_t pos = sheng_dp_format_status(out, capacity, &snap);
    if (&sheng_ext_display_stats && pos + 1u < capacity) {
        uint32_t e[12] = {};
        sheng_ext_display_stats(e);
        if (e[0] || e[5] || e[6] || e[11]) {
            const int n = snprintf(out + pos, capacity - pos,
                                   "ext conn=%u %ux%u@%u val=%u/%u(r%u) flip=%u/%u vsync=%u hp=%u\n",
                                   e[0], e[1], e[2], e[3], e[5], e[6], e[7], e[8], e[9], e[10], e[11]);
            if (n > 0) pos = (static_cast<size_t>(n) < capacity - pos) ? pos + static_cast<size_t>(n) : capacity - 1u;
        }
    }
    if (st && pos + 1u < capacity) {
        const int n = haveRegs
            ? snprintf(out + pos, capacity - pos,
                       "dbg ctl1=%x/%x/%x/%x i0=%x/%x q=%u/%u/%u/%u/%u/%u\n",
                       dbgCtlFlush, dbgCtlFetch, dbgCtlIntf, dbgCtlMaster, dbgIntfEn, dbgIntfCfg,
                       dbgQuiesce, dbgStopping, dbgDetach, dbgHpRep, dbgLinkReady, dbgRetries)
            : snprintf(out + pos, capacity - pos,
                       "dbg q=%u/%u/%u/%u/%u/%u\n",
                       dbgQuiesce, dbgStopping, dbgDetach, dbgHpRep, dbgLinkReady, dbgRetries);
        if (n > 0) pos = (static_cast<size_t>(n) < capacity - pos) ? pos + static_cast<size_t>(n) : capacity - 1u;
    }
    return pos;
}

int sheng_dp_control(int set, int value) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return -1;
    if (!set) return st->lastCtrl;
    if (value < 0 || value > 7) return -2;
    IOLockLock(st->lock);
    st->lastCtrl = value;
    bool needPanReenable = false;
    bool needSyncExtReq = false;
    uint64_t reqExtGen = 0u;
    uint64_t reqAttachGen = 0u;
    uint64_t armedWakeSeq = 0u;
    const auto ensureActivationClockReadyLocked = [&](bool wasInactive) {
        if (st->systemSleeping || !dpNeedsExtClockLocked(st)) return;
        const bool clocksGated = &sheng_display_standby_ext_clock_ready &&
                                 !sheng_display_standby_ext_clock_ready();
        if (wasInactive || clocksGated) {
            armWakePendingLocked(st);
        } else if (!st->extClockDemanded) {
            st->extClockDemanded = true;
            reqExtGen = nextExtClockDemandGenLocked(st);
            reqAttachGen = st->attachGen;
            if (!st->wakePending) armedWakeSeq = armWakePendingLocked(st);
            needSyncExtReq = true;
        }
    };
    if (value == 1) {
        const bool wasInactive = dpRoutingExhaustedLocked(st) || dpExplicitOffLocked(st);
        st->reprobeReq = true;
        st->startRetries = 0;
        st->routingExhausted = false;
        st->explicitOff = false;
        st->tpgReviveKind = ShengDpState::TpgReviveNone;
        ensureActivationClockReadyLocked(wasInactive);
        needPanReenable = !st->snap.alt_valid || !sheng_dp_altmode_is_acked();
    }
    else if (value == 2) st->diagProbeReq = true;
    else if (value == 3) {
        // R22-m3: fresh explicit off supersedes all previously queued activation controls so a
        // subsequent attachment rollover cannot activate stale queued TPG/probe/mode requests.
        ++st->tpgCtrlSeq;
        ++st->explicitOffSeq;
        st->tpgOnReq = false;
        st->tpgOffReq = false;
        st->tpgOffAccepted = false;
        st->reprobeReq = false;
        st->reprobeRetry = false;
        st->reprobeInFlight = false;
        st->reprobeRetryInFlight = false;
        st->toggleLaneMapReq = false;
        st->cycleModeReq = false;
        st->cycleModeDeferred = false;
        st->explicitModePending = false;
        st->liveDisplayWithdrawn = false;
        st->teardownReq = true;
        st->teardownReqGen = st->attachGen;
        st->teardownRetrying = false;
        st->tpgReviveKind = ShengDpState::TpgReviveNone;
        if (!dpHasActivePipeOrLinkLocked(st)) st->wakePending = false;
    }
    else if (value == 4 || value == 5) {
        const bool wasExhausted = dpRoutingExhaustedLocked(st);
        const bool wasExplicitOff = dpExplicitOffLocked(st);
        const bool wasInactive = wasExhausted || wasExplicitOff;
        ++st->tpgCtrlSeq;
        st->tpgOnReq = value == 4;
        st->tpgOffReq = value == 5;
        if (value == 4) {
            if (wasInactive) {
                // R18-m1: record which inactive state pending TPG-on alone revived so coalesced
                // control(1,5) superseding it before execution restores it and retires clock demand.
                st->tpgReviveKind = wasExhausted ? ShengDpState::TpgReviveExhausted
                                                 : ShengDpState::TpgReviveExplicitOff;
                st->tpgReviveGen = st->attachGen;
                st->startRetries = 0;
                st->routingExhausted = false;
                st->explicitOff = false;
            }
            ensureActivationClockReadyLocked(wasInactive);
        } else if (value == 5 && st->tpgReviveKind != ShengDpState::TpgReviveNone) {
            const bool sameGen = st->tpgReviveGen == st->attachGen;
            const bool otherActivation = st->dirty || st->modeRestartFailed || st->reprobeReq ||
                                         st->reprobeRetry || st->reprobeInFlight ||
                                         (st->reprobeRetryInFlight && st->reprobeInFlightGen == st->attachGen) ||
                                         st->toggleLaneMapReq || st->cycleModeReq;
            if (sameGen && !otherActivation && !st->snap.tpg_enabled && !dpHasActivePipeOrLinkLocked(st)) {
                if (st->tpgReviveKind == ShengDpState::TpgReviveExhausted) {
                    st->routingExhausted = true;
                    st->routingExhaustedGen = st->attachGen;
                    st->startRetries = ShengDpState::kMaxStartRetries;
                } else if (st->tpgReviveKind == ShengDpState::TpgReviveExplicitOff) {
                    st->explicitOff = true;
                    st->explicitOffGen = st->attachGen;
                }
                st->tpgOffReq = false;
                st->wakePending = false;
                // R24-m2: if tentative discovery already initialized AUX/mux before deferral and
                // control(1,5) restores the inactive state, schedule AUX-only cleanup ahead of wakePending.
                if (dpHwPoweredLocked(st) || st->phyAuxReady || st->usbMuxTeardownPending) {
                    st->pmTeardownPending = true;
                    st->pmTeardownUsbOnly = (st->alt.mux_ctrl == SHENG_DP_MUX_USB3_DP ||
                                             st->alt.mux_ctrl == SHENG_DP_MUX_USB3_ONLY);
                    st->pmTeardownReverse = (st->alt.orientation == SHENG_DP_ORI_REVERSE);
                    st->pmTeardownGen = st->attachGen;
                }
            }
            st->tpgReviveKind = ShengDpState::TpgReviveNone;
        } else if (value == 5 && st->liveDisplayWithdrawn &&
                   st->liveDisplayWithdrawnGen == st->attachGen && !st->snap.tpg_enabled &&
                   !dpExplicitOffLocked(st) && !dpPendingExplicitOffLocked(st) &&
                   !dpRoutingExhaustedLocked(st) &&
                   sheng_dp_altmode_is_dp_active(&st->alt, nullptr, nullptr) != 0) {
            // R22-M1: canceling a pending TPG-on that already disconnected a live display
            // (during disconnect callback or stalled link quiesce) schedules ordinary recovery
            // unless genuine recovery for this HPD state (on HPD-low, only forced reprobe) is queued.
            st->liveDisplayWithdrawn = false;
            if (!dpHasRecoveryForWithdrawnLocked(st, st->alt.hpd_state != 0u)) {
                st->dirty = true;
                if (!st->alt.hpd_state) st->reprobeRetry = true;
            }
            ensureActivationClockReadyLocked(false);
        }
    }
    else if (value == 6 || value == 7) {
        const bool wasInactive = dpRoutingExhaustedLocked(st) || dpExplicitOffLocked(st);
        if (value == 6) st->toggleLaneMapReq = true;
        else st->cycleModeReq = true;
        st->tpgReviveKind = ShengDpState::TpgReviveNone;
        // R17-m3: when lane-map or mode-cycle intentionally revives a routing-exhausted
        // or explicit-off attachment, restore its activation retry budget and arm shared-clock
        // readiness (without replenishing ordinary failed-training exhaustion).
        if (wasInactive) {
            st->startRetries = 0;
            st->routingExhausted = false;
            st->explicitOff = false;
        }
        ensureActivationClockReadyLocked(wasInactive);
    }
    IOLockUnlock(st->lock);
    if (needSyncExtReq) {
        const bool requested = dpRequestExtClockGen(reqExtGen);
        bool needCompensatingCancel = false;
        uint64_t cancelGen = 0u;
        IOLockLock(st->lock);
        if (!st->systemSleeping) {
            if (!dpNeedsExtClockLocked(st)) {
                st->wakePending = false;
                st->extClockDemanded = false;
                needCompensatingCancel = true;
                cancelGen = nextExtClockDemandGenLocked(st);
            } else if (requested) {
                if (armedWakeSeq != 0u && st->wakePendingSeq == armedWakeSeq &&
                    st->attachGen == reqAttachGen && st->extClockDemandGen == reqExtGen) {
                    st->wakePending = false;
                }
            } else {
                armWakePendingLocked(st);
                st->extClockDemanded = true;
            }
        }
        IOLockUnlock(st->lock);
        if (needCompensatingCancel) {
            dpCancelExtClockGen(cancelGen);
        }
    }
    if (needPanReenable && &sheng_battery_pan_reenable) sheng_battery_pan_reenable();
    return 0;
}

bool sheng_dp_is_ready(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool ready = st->snap.trained != 0u && st->snap.dp_active != 0u;
    IOLockUnlock(st->lock);
    return ready;
}

unsigned sheng_dp_get_edid(uint8_t *out, unsigned max_bytes) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !out || !max_bytes) return 0u;
    IOLockLock(st->lock);
    unsigned n = st->snap.edid_bytes;
    if (n > sizeof(st->edidRaw)) n = sizeof(st->edidRaw);
    if (n > max_bytes) n = max_bytes;
    if (n) memcpy(out, st->edidRaw, n);
    IOLockUnlock(st->lock);
    return n;
}

unsigned sheng_dp_get_modes(struct ShengDpTiming *out, unsigned max_modes) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !out || !max_modes) return 0u;
    IOLockLock(st->lock);
    unsigned n = st->snap.edid.mode_count;
    if (n > max_modes) n = max_modes;
    for (unsigned i = 0; i < n; ++i) out[i] = st->snap.edid.modes[i];
    IOLockUnlock(st->lock);
    return n;
}

bool sheng_dp_get_active_mode(struct ShengDpTiming *out) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !out) return false;
    IOLockLock(st->lock);
    const bool ok = st->snap.active_mode_valid != 0u;
    if (ok) *out = st->snap.active_mode;
    IOLockUnlock(st->lock);
    return ok;
}

bool sheng_dp_get_resume_mode(struct ShengDpTiming *out) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !out) return false;
    IOLockLock(st->lock);
    const bool same = st->keepValid && st->snap.edid_bytes >= sizeof(st->keepEdid) &&
                      memcmp(st->keepEdid, st->edidRaw, sizeof(st->keepEdid)) == 0;
    if (same) *out = st->keepMode;
    st->resumeTaken = same;
    IOLockUnlock(st->lock);
    return same;
}

bool sheng_dp_get_selected_mode(struct ShengDpTiming *out) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !out) return false;
    IOLockLock(st->lock);
    const bool ok = st->explicitModePending && st->explicitModeGen == st->attachGen &&
                    st->explicitMode.h_active != 0u && st->explicitMode.v_active != 0u;
    if (ok) *out = st->explicitMode;
    IOLockUnlock(st->lock);
    return ok;
}

bool sheng_dp_set_mode(const struct ShengDpTiming *mode, bool enable_tpg) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !mode) return false;
    IOLockLock(st->lock);
    const bool ok = !st->dpuActive && dpProgramStream(st, *mode, enable_tpg, enable_tpg);
    IOLockUnlock(st->lock);
    return ok;
}

void sheng_dp_get_identity(char mfg_out[4], uint16_t *prod_out, uint8_t *w_cm_out,
                           uint8_t *h_cm_out, char name_out[16]) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return;
    IOLockLock(st->lock);
    if (mfg_out) memcpy(mfg_out, st->snap.edid.mfg, 4u);
    if (prod_out) *prod_out = st->snap.edid.product_id;
    if (w_cm_out) *w_cm_out = st->snap.edid.width_cm;
    if (h_cm_out) *h_cm_out = st->snap.edid.height_cm;
    if (name_out) memcpy(name_out, st->snap.edid.name, 16u);
    IOLockUnlock(st->lock);
}

static bool hotplugCurrentLocked(ShengDpState *st, void *ctx, uint64_t generation) {
    return st->hotplugCtx == ctx && st->hotplugGeneration == generation && st->hotplugCb &&
           ((!st->plugPending && !st->hotplugReported) || (st->linkReady && st->snap.trained && !st->systemSleeping));
}

bool sheng_dp_hotplug_current(void *ctx, uint64_t generation) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool current = hotplugCurrentLocked(st, ctx, generation);
    IOLockUnlock(st->lock);
    return current;
}

bool sheng_dp_hotplug_owner(void *ctx) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool owned = st->hotplugCtx == ctx && st->hotplugCb != nullptr;
    IOLockUnlock(st->lock);
    return owned;
}

bool sheng_dp_request_ext_clock(void *ctx, uint64_t generation) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !ctx || generation == 0u) return false;
    IOLockLock(st->lock);
    const bool activeToken = st->hotplugCtx == ctx && st->hotplugGeneration == generation && st->hotplugCb != nullptr &&
                             (st->plugPending || st->hotplugReported) &&
                             (st->linkReady || st->modeRestartFailed) &&
                             st->snap.trained != 0u && !st->systemSleeping &&
                             dpNeedsExtClockLocked(st);
    if (!activeToken) {
        IOLockUnlock(st->lock);
        return false;
    }
    const uint64_t reqGen = nextExtClockDemandGenLocked(st);
    st->extClockDemanded = true;
    IOLockUnlock(st->lock);

    const bool ready = dpRequestExtClockGen(reqGen);

    bool needCompensatingCancel = false;
    bool sleepingNow = false;
    uint64_t cancelGen = 0u;
    IOLockLock(st->lock);
    sleepingNow = st->systemSleeping;
    if (!sleepingNow) {
        if (!dpNeedsExtClockLocked(st)) {
            st->wakePending = false;
            st->extClockDemanded = false;
            needCompensatingCancel = true;
            cancelGen = nextExtClockDemandGenLocked(st);
        } else if (!ready) {
            armWakePendingLocked(st);
            st->extClockDemanded = true;
        }
    }
    IOLockUnlock(st->lock);
    if (needCompensatingCancel) {
        dpCancelExtClockGen(cancelGen);
        return false;
    }
    return !sleepingNow && ready;
}

bool sheng_dp_commit_resume_mode(void *ctx, uint64_t generation) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    // A cable event can withdraw the generation during refresh or power publication.
    const bool current = hotplugCurrentLocked(st, ctx, generation) && st->hotplugReported &&
                         st->dpuActive && st->snap.active_mode_valid;
    if (current) {
        st->explicitModePending = false;
        syncModeIdxLocked(st, st->snap.active_mode);
    }
    if (current && !st->keepResetBlocked) {
        st->keepMode = st->snap.active_mode;
        memcpy(st->keepEdid, st->edidRaw, sizeof(st->keepEdid));
        st->keepSince = mach_absolute_time();
        st->keepResumed = st->resumeTaken;
        st->resumeTaken = false;
        st->keepValid = st->snap.edid_bytes >= sizeof(st->keepEdid);
    } else if (current) {
        // R14-m1: PAN link reset cleared attachment continuity; keep the running display live
        // without repopulating the resume cache until fresh discovery completes.
        st->resumeTaken = false;
        st->keepValid = false;
    }
    IOLockUnlock(st->lock);
    return current;
}

void sheng_dp_set_hotplug_cb(ShengDpHotplugCb cb, void *ctx) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return;
    IOLockLock(st->lock);
    if (!cb && ctx && st->hotplugCtx && ctx != st->hotplugCtx) {
        IOLockUnlock(st->lock);
        return;
    }
    st->hotplugCb = nullptr;
    st->hotplugCtx = nullptr;
    st->plugPending = false;
    ++st->hotplugGeneration;
    // IOLockSleep drops the DP lock while waiting. No gate is held by the caller.
    while (st->hotplugInFlight)
        IOLockSleep(st->lock, &st->hotplugInFlight, THREAD_UNINT);
    st->hotplugCb = cb;
    st->hotplugCtx = cb ? ctx : nullptr;
    st->hotplugReported = false;
    if (cb && st->serviceReplacePending) {
        // Consume this request once. The worker drains any remaining detach
        // before rediscovery, and a failed start shares the normal budget.
        st->serviceReplacePending = false;
        retryStreamLocked(st);
    } else if (cb && st->linkReady && !st->systemSleeping && !st->dpuStopping && st->dpLevel >= 3u &&
        st->snap.trained && st->snap.dp_active && !st->snap.tpg_enabled &&
        sheng_dp_sink_ready_for_display(st->dpLevel, st->snap.dpcd_ok,
            st->snap.dpcd.downstream_present, st->snap.sink_count,
            st->snap.edid.valid, st->snap.edid.mode_count, 0))
        deliverHotplugLocked(st, true);
    IOLockUnlock(st->lock);
}

uint32_t sheng_dp_max_pclk_khz(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return 0u;
    IOLockLock(st->lock);
    const uint8_t lanes = st->snap.link_lanes ? st->snap.link_lanes : (st->snap.four_lane ? 4u : 2u);
    const uint32_t maxRate = st->snap.dpcd.max_link_rate_khz ? st->snap.dpcd.max_link_rate_khz : st->snap.link_rate_khz;
    const uint32_t cap = sheng_dp_max_pclk_for_link(maxRate, lanes);
    IOLockUnlock(st->lock);
    return cap;
}

bool sheng_dp_dpu_start(const struct ShengDpTiming *mode, uint32_t iova, uint32_t stride, bool solid_black) {
    return sheng_dp_dpu_start_checked(mode, iova, stride, solid_black, nullptr, 0);
}

bool sheng_dp_dpu_start_checked(const struct ShengDpTiming *mode, uint32_t iova, uint32_t stride,
                                bool solid_black, void *ctx, uint64_t generation) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !mode) return false;
    IOLockLock(st->lock);
    // Check the delivery under the same lock as the first register access.
    if ((ctx && (!st->plugPending || !hotplugCurrentLocked(st, ctx, generation))) ||
        (st->hotplugCb && !st->linkReady && !st->modeRestartFailed)) {
        IOLockUnlock(st->lock);
        return false;
    }
    const bool restart = !st->plugPending && (st->dpuActive || st->dpuRestarting || st->modeRestartFailed);
    const bool wasReady = st->linkReady || st->modeRestartFailed;
    const bool ok = dpDpuStartLocked(st, *mode, iova, stride, solid_black);
    st->dpuRestarting = false;
    if (!ok && !st->systemSleeping) {
        st->linkReady = false;
        if (restart) {
            // A repeat on the same trained link can still repair this cut.
            st->modeRestartFailed = true;
        } else {
            failedPlugLocked(st);
        }
    }
    if (ok) {
        st->startRetries = 0;
        if (st->plugPending) {
            st->plugPending = false;
            st->hotplugReported = true;
        }
        st->liveDisplayGen = st->attachGen;
        st->forcedPlugActive = false;
        st->explicitModePending = false;
        st->liveDisplayWithdrawn = false;
        syncModeIdxLocked(st, *mode);
        // Only consume recovery for this mode. Cable and control events
        // queued during the cut still belong to the worker.
        st->modeRestartFailed = false;
        st->quiescePending = false;
        st->linkReady = wasReady;
        syncDpHwOwnedLocked(st);
    }
    IOLockUnlock(st->lock);
    return ok;
}

bool sheng_dp_dpu_flip_ubwc(uint32_t iova, uint32_t stride, uint32_t width, uint32_t height,
                            bool solid_black, const struct ShengDpUbwc *ubwc) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool ok = dpDpuFlipLocked(st, iova, stride, width, height, solid_black, ubwc);
    IOLockUnlock(st->lock);
    return ok;
}

bool sheng_dp_dpu_flip_ubwc_checked(uint32_t iova, uint32_t stride, uint32_t width, uint32_t height,
                                    const struct ShengDpUbwc *ubwc, uint64_t anchor, const void *comp) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !anchor) return false;
    IOLockLock(st->lock);
    const bool ok = dpDpuFlipLocked(st, iova, stride, width, height, false, ubwc, anchor, comp);
    IOLockUnlock(st->lock);
    return ok;
}

bool sheng_dp_dpu_flip(uint32_t iova, uint32_t stride, uint32_t width, uint32_t height, bool solid_black) {
    return sheng_dp_dpu_flip_ubwc(iova, stride, width, height, solid_black, nullptr);
}

bool sheng_dp_dpu_stop(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return !st;
    IOLockLock(st->lock);
    // An unplug takes hotplugReported back before the display stops, so with it still set this is a change of mode.
    st->dpuRestarting = st->dpuActive && st->hotplugReported;
    const bool stopped = dpDpuStopLocked(st);
    if (!stopped) {
        st->quiescePending = true;
        syncDpHwOwnedLocked(st);
        if (st->dpuRestarting) st->modeRestartFailed = true;
        // Service shutdown unregisters before retiring its mappings. Only
        // losing a replayable link here warrants a replacement activation.
        if (!st->hotplugCb && st->linkReady) {
            st->linkReady = false;
            st->serviceReplacePending = true;
        }
    }
    IOLockUnlock(st->lock);
    return stopped;
}

// Serialize the final register reads with stop and clock release.
uint32_t sheng_dp_dpu_frame_count(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return 0u;
    IOLockLock(st->lock);
    const uint32_t frame = st->dpuActive && !st->dpuStopping ? rd32(st->mdss.va, SHENG_DPU_INTF0 + 0x0acu) : 0u;
    IOLockUnlock(st->lock);
    return frame;
}

bool sheng_dp_dpu_flush_pending(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return true;
    IOLockLock(st->lock);
    const bool pending = !st->dpuActive || st->dpuStopping || rd32(st->mdss.va, SHENG_DPU_CTL1 + 0x018u);
    IOLockUnlock(st->lock);
    return pending;
}

bool sheng_dp_dpu_is_active(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    return st && __atomic_load_n(&st->dpuActiveFlag, __ATOMIC_ACQUIRE) != 0u;
}

bool sheng_dp_sleep_quiesce_failed(void) {
    return __atomic_load_n(&gDpSleepQuiesceFailed, __ATOMIC_ACQUIRE) != 0u;
}

bool sheng_dp_hw_owned(void) {
    return __atomic_load_n(&gDpHwOwned, __ATOMIC_ACQUIRE) != 0u;
}

bool sheng_dp_is_active(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    return st && __atomic_load_n(&st->dpActiveFlag, __ATOMIC_ACQUIRE) != 0u;
}

bool dpRoutingCurrentLocked(const ShengDpState *st) {
    int curFour = 0, curRev = 0;
    const bool curDpActive = sheng_dp_altmode_is_dp_active(&st->alt, &curFour, &curRev) != 0;
    return curDpActive && st->phyAuxReady && st->phyAuxRoutingValid &&
           !st->usbMuxTeardownPending && !st->pmTeardownPending &&
           st->phyAuxFourLane == (curFour != 0) &&
           st->phyAuxReverse == (curRev != 0);
}

bool sheng_dp_set_sink_power(bool on) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool ok = !st->systemSleeping && dpRoutingCurrentLocked(st) && st->snap.dpcd_ok != 0u &&
                    dpcdWriteByte(st, 0x00600u, on ? 0x01u : 0x02u);
    IOLockUnlock(st->lock);
    return ok;
}

void sheng_dp_sleep_quiesce(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return;
    IOLockLock(st->lock);
    st->systemSleeping = true;
    ++st->pmEpoch;
    st->linkReady = false;
    st->wakePending = false;
    st->extClockDemanded = false;
    st->cycleModeDeferred = false;
    st->explicitModePending = false;
    st->liveDisplayWithdrawn = false;
    const uint64_t preAttachGen = st->attachGen;
    const uint32_t preAltCount = st->snap.alt_count;
    const bool preHpdHigh = st->alt.hpd_state != 0u;
    // R14-m4: include pending mux restoration (usbMuxTeardownPending/auxTeardownPending/pmTeardownPending)
    // so PM finishes an ordinary USB teardown whose AUX clock already stopped before sleep entered.
    const bool hadHw = dpHwPoweredLocked(st) || st->phyAuxReady || st->hotplugReported ||
                       st->usbMuxTeardownPending || st->auxTeardownPending || st->pmTeardownPending;
    IOLockUnlock(st->lock);

    uint64_t cancelGen = 0u;
    if (hadHw) {
        // Detach ShengExternalDisplay synchronously (stops INTF_0, masks INTF_0 VSYNC/UNDERRUN IRQ,
        // releases SMMU slots) before tearing down DP mainlink/clocks/PHY and before ShengDisplayStandby
        // gates shared DISP_CC clocks into deep sleep.
        notifyHotplugUnlocked(st, false);
        IOLockLock(st->lock);
        // R14-m3 / R15-m2: derive USB/SAFE routing, orientation, and D3 eligibility from ONE
        // consistent post-callback snapshot under st->lock; suppress D3 unless attachment is
        // unchanged, routing is valid for this attachment, and current-attachment DPCD is valid.
        const bool pmUsbOnly = st->alt.mux_ctrl == SHENG_DP_MUX_USB3_DP || st->alt.mux_ctrl == SHENG_DP_MUX_USB3_ONLY;
        const bool pmReverse = st->alt.orientation == SHENG_DP_ORI_REVERSE;
        const bool attachUnchanged = (st->attachGen == preAttachGen && st->snap.alt_count == preAltCount);
        const bool sendSinkD3 = attachUnchanged && preHpdHigh && st->alt.hpd_state != 0u &&
                                dpRoutingCurrentLocked(st) && st->snap.dpcd_ok != 0u;
        const bool stopped = teardownDpLocked(st, pmUsbOnly, pmReverse, sendSinkD3);
        const bool stillPowered = !stopped || dpHwPoweredLocked(st);
        if (!stopped) {
            st->pmTeardownPending = true;
            st->pmTeardownUsbOnly = pmUsbOnly;
            st->pmTeardownReverse = pmReverse;
            st->pmTeardownGen = st->attachGen;
        }
        syncDpHwOwnedLocked(st);
        __atomic_store_n(&gDpSleepQuiesceFailed, stillPowered ? 1u : 0u, __ATOMIC_RELEASE);
        // m3: publish a strictly newer cancel gen after clean PM teardown so any delayed pre-sleep
        // ext-clock request captured before sleep_quiesce() is rejected by ShengDisplayStandby on wake.
        if (!stillPowered) cancelGen = nextExtClockDemandGenLocked(st);
        IOLockUnlock(st->lock);
        if (stopped && !stillPowered) IOLog("sheng dp: sleep quiesced\n");
        else IOLog("sheng dp: sleep quiesce incomplete (stopped=%u)\n", stopped ? 1u : 0u);
    } else {
        IOLockLock(st->lock);
        const bool stillPowered = dpHwPoweredLocked(st);
        syncDpHwOwnedLocked(st);
        __atomic_store_n(&gDpSleepQuiesceFailed, stillPowered ? 1u : 0u, __ATOMIC_RELEASE);
        if (!stillPowered) cancelGen = nextExtClockDemandGenLocked(st);
        IOLockUnlock(st->lock);
    }
    if (cancelGen != 0u) {
        dpCancelExtClockGen(cancelGen);
    }
}

void sheng_dp_sleep_wake(void) {
    ShengDpState *st = __atomic_load_n(&gDp, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return;
    IOLockLock(st->lock);
    const bool wasSleeping = st->systemSleeping;
    st->systemSleeping = false;
    if (wasSleeping) {
        ++st->pmEpoch;
        st->startRetries = 0;
        st->routingExhausted = false;
        st->explicitOff = false;
        st->tpgReviveKind = ShengDpState::TpgReviveNone;
        if (dpNeedsExtClockLocked(st)) {
            armWakePendingLocked(st);
            if (sheng_dp_altmode_is_dp_active(&st->alt, nullptr, nullptr) != 0 && st->alt.hpd_state != 0u) {
                st->dirty = true;
            }
        } else {
            st->wakePending = false;
        }
    }
    IOLockUnlock(st->lock);
}

} // extern "C"

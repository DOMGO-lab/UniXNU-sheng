// SPDX-License-Identifier: BSD-2-Clause-Patent
// The production pipe code of ShengDp.cpp against the part of the DPU that matters when the mode changes: registers are double buffered,
// and a block takes its new values only when a CTL flush names that block. Built by scripts/check-sheng-dp-pipe-host.py.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <vector>
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include "../ShengDp.h"
#include "../ShengDisplayStandby.h"

struct IOMemoryMap;
struct IOLock {std::mutex mutex; std::condition_variable wake; int depth;};
enum {THREAD_UNINT};
#define SHENG_DP_RO_CONST
#include "sheng-dp-types.inc"

static std::atomic<unsigned> checks;
#define CHECK(x) do {++checks; if (!(x)) {std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); std::exit(1);}} while (0)

static constexpr uintptr_t kMdss = 0x10000000, kDp = 0x20000000;
static std::map<uint32_t, uint32_t> reg;            // what software wrote
static bool latchStopped;                           // whether a flush lands while the timing engine is off
static bool timing;
static uint32_t pending, pendingMerge;
static struct {uint32_t merge, fetch, lm4, lm5, lm5Split, lm5Out;} live;   // what the hardware uses
static void latch() {
    if ((pending & SHENG_DPU_FLUSH_MERGE3D) && (pendingMerge & (1u << 2))) live.merge = reg[SHENG_DPU_MERGE3D2 + 4];
    if (pending & SHENG_DPU_FLUSH_LM4) live.lm4 = reg[SHENG_DPU_CTL1 + 0x0c8];
    if (pending & SHENG_DPU_FLUSH_LM5) {
        live.lm5 = reg[SHENG_DPU_CTL1 + 0x0cc];
        live.lm5Split = reg[SHENG_DPU_LM5 + 0x000u];
        live.lm5Out = reg[SHENG_DPU_LM5 + 0x004u];
    }
    if (pending & SHENG_DPU_FLUSH_CTL) live.fetch = reg[SHENG_DPU_CTL1 + 0x0fc];
    pending = 0;
}
static void vsync() {
    // SM8550 DPU 9.0 only latches CTL_FLUSH from a running INTF_0 while CTL_INTF_ACTIVE and CTL_INTF_MASTER stay set.
    if (timing && reg[SHENG_DPU_CTL1 + 0x0f4] == 1u && reg[SHENG_DPU_CTL1 + 0x134] == 1u) latch();
}
// Merging two halves with only one of them fetched never completes a line: the interface underruns on every frame.
static bool starved() {return live.merge == 3 && live.fetch != 0x30;}

static constexpr uintptr_t kCc = 0x30000000;
static uint32_t branch, branchEnables, activeDelay, flushDelay;
static bool branchFails, offFails, fetchStuck, mainlinkReady = true;
struct LinkBranch {
    uint32_t value = 1u << 31;
    unsigned disables = 0;
    bool stallOn = false, stallOff = false;
    void write(bool enable) {
        if (!enable) ++disables;
        value = (enable ? 1u : 0u) | ((enable ? stallOn : !stallOff) ? 1u << 31 : 0u);
    }
};
static LinkBranch auxBranch, linkBranch, intfBranch;
// UPDATE snapshots CFG. A second command while busy is ignored, and
// releasing the first acknowledgment applies only its original parent.
struct Rcg {
    bool cfgPll = false, pendingPll = false, livePll = false, busy = false;
    bool stallEnable = false, stallReparent = false;
    unsigned reparents = 0, overlaps = 0;
    void configure(uint32_t cfg) {
        if (busy) { ++overlaps; return; }
        cfgPll = cfg != 0;
    }
    void update() {
        if (busy) { ++overlaps; return; }
        busy = true;
        pendingPll = cfgPll;
        if (!pendingPll) ++reparents;
    }
    uint32_t read() {
        if (busy && !(pendingPll ? stallEnable : stallReparent)) {
            livePll = pendingPll;
            busy = false;
        }
        return busy;
    }
    bool safe() const { return !busy && !livePll && !overlaps; }
};
static Rcg auxRcg, linkRcg, pixelRcg;
static unsigned mainlinkDisables, disables, pllResets, powerOffs, fullPowerOffs, p0Writes;
static ShengDpState *gDp;
static uint32_t gDpLevel = 3, gPanRxCount, gPanLastLen, gPanLastOp, gPanLastRes, gPanEnSent, gPanEnAcked, gPanEnRetries, gPanAckSent, gEarlyAltValid;
static volatile uint32_t gDpSleepQuiesceFailed;
static volatile uint32_t gDpHwOwned;
static ShengDpAltmodeEvent gEarlyAlt;
static unsigned dpBootArgLevel() { return 3; }
static bool reserved, gated;
bool sheng_display_standby_acquire_ext_clock() {
    CHECK(!reserved);
    return reserved = !gated;
}
void sheng_display_standby_release_ext_clock() {
    CHECK(reserved);
    reserved = false;
}
static bool ctlResetStuck;
static unsigned ctlResetDelay;
static unsigned ctlSwResets, ctlStartWrites;
static bool cleanupResetSeen, cleanupPeriphSeen, cleanupIntfSeen, cleanupMergeSeen;
static bool cleanupFlushSeen, cleanupStartAfterFlush;
static uint32_t cleanupFlushMask;
static void resetCleanupTrace() {
    cleanupResetSeen = cleanupPeriphSeen = cleanupIntfSeen = cleanupMergeSeen = false;
    cleanupFlushSeen = cleanupStartAfterFlush = false;
    cleanupFlushMask = 0u;
}
static std::function<void(uintptr_t, uint32_t)> onRd;
static bool gccAuxFail = false;
static uint32_t rd32(uintptr_t base, uint32_t off) {
    if (onRd) onRd(base, off);
    if (base == 0x50000000 && off == SHENG_GCC_USB3_COM_AUX_OFF) return gccAuxFail ? (1u << 31) : 0u;
    if (base == kCc) {
        if (off == SHENG_DISPCC_DPTX0_AUX_RCG) return auxRcg.read();
        if (off == SHENG_DISPCC_DPTX0_AUX_CBCR) return auxBranch.value;
        if (off == SHENG_DISPCC_DPTX0_PIXEL0_CBCR) return branch;
        if (off == SHENG_DISPCC_DPTX0_PIXEL0_RCG) return pixelRcg.read();
        if (off == SHENG_DISPCC_DPTX0_LINK_CBCR) return linkBranch.value;
        if (off == SHENG_DISPCC_DPTX0_INTF_CBCR) return intfBranch.value;
        if (off == SHENG_DISPCC_DPTX0_LINK_RCG) return linkRcg.read();
        return 1u << 31;
    }
    if (base != kMdss) return mainlinkReady;
    CHECK(reserved);
    if (off == SHENG_DPU_CTL1 + 0x030u) {
        if (reg[off] & 1u) {
            if (ctlResetStuck) return 1u;
            if (ctlResetDelay) { --ctlResetDelay; return 1u; }
            reg[off] = 0u;
        }
        return 0u;
    }
    if (off == SHENG_DPU_CTL1 + 0x018) return pending;
    if (off == SHENG_DPU_CTL1 + 0x0fc && fetchStuck) return 0x30;
    if (off == SHENG_DPU_INTF0 + SHENG_DISP_INTF_STATUS) return timing || activeDelay;
    return reg[off];
}
static void wr32(uintptr_t base, uint32_t off, uint32_t v) {
    if (base == kCc && off == SHENG_DISPCC_DPTX0_AUX_RCG + 4u) auxRcg.configure(v);
    if (base == kCc && off == SHENG_DISPCC_DPTX0_AUX_RCG) auxRcg.update();
    if (base == kCc && off == SHENG_DISPCC_DPTX0_AUX_CBCR) auxBranch.write(v & 1u);
    if (base == kCc && off == SHENG_DISPCC_DPTX0_LINK_CBCR) linkBranch.write(v & 1u);
    if (base == kCc && off == SHENG_DISPCC_DPTX0_INTF_CBCR) intfBranch.write(v & 1u);
    if (base == kCc && off == SHENG_DISPCC_DPTX0_LINK_RCG + 4u) linkRcg.configure(v);
    if (base == kCc && off == SHENG_DISPCC_DPTX0_LINK_RCG) {
        if (!linkRcg.cfgPll) CHECK(linkBranch.value == (1u << 31) && intfBranch.value == (1u << 31));
        linkRcg.update();
    }
    if (base == kCc && off == SHENG_DISPCC_DPTX0_PIXEL0_CBCR) {
        if (v & 1u) ++branchEnables;
        else ++disables;
        const bool off = (v & 1u) ? branchFails : !offFails;
        branch = (v & 1u) | (off ? 1u << 31 : 0u);
    }
    if (base == kCc && off == SHENG_DISPCC_DPTX0_PIXEL0_RCG + 4u) pixelRcg.configure(v);
    if (base == kCc && off == SHENG_DISPCC_DPTX0_PIXEL0_RCG) pixelRcg.update();
    if (base == kDp + SHENG_DP_P0_OFF) {
        CHECK(!gDp->pixelClkOffPending && gDp->pixelClkOn);
        ++p0Writes;
    }
    if (base == kDp + SHENG_DP_LINK_OFF) CHECK(gDp->linkClksReady);
    if (base == kDp + SHENG_DP_AHB_OFF && off == SHENG_DP_PHY_CTRL && (v & 4u)) {
        CHECK(auxRcg.safe() && !gDp->auxRcgUpdatePending);
        CHECK(!gDp->linkClkOn && !gDp->pixelClkOn && !gDp->pixelClkOffPending && linkRcg.safe() && pixelRcg.safe());
        CHECK(!gDp->linkRcgUpdatePending && !gDp->pixelRcgUpdatePending);
        ++pllResets;
    }
    if (base == gDp->qmpPhy.va + SHENG_QMP_DP_PHY_OFF && off == SHENG_QMP_DP_PHY_PD_CTL) {
        CHECK(auxRcg.safe() && !gDp->auxRcgUpdatePending);
        CHECK(!gDp->pixelClkOn && !gDp->pixelClkOffPending && !gDp->linkClkOn);
        CHECK(!gDp->linkBranchOwned && !gDp->intfBranchOwned && linkRcg.safe() && pixelRcg.safe());
        CHECK(!gDp->linkRcgUpdatePending && !gDp->pixelRcgUpdatePending);
        if (gDp->phyPowered || v == 0x02u) ++powerOffs;
        if (v == 0x02u) ++fullPowerOffs;
    }
    if (base != kMdss) return;
    CHECK(reserved);
    reg[off] = v;
    if (off == SHENG_DPU_CTL1 + 0x030u && (v & 1u)) {
        CHECK(!timing && !activeDelay); // Reset CTL_1 only after INTF_0 timing and status are inactive.
        reg[SHENG_DPU_CTL1 + 0x014u] = 0u;
        reg[SHENG_DPU_CTL1 + 0x100u] = 0u;
        reg[SHENG_DPU_CTL1 + 0x110u] = 0u;
        reg[SHENG_DPU_CTL1 + 0x128u] = 0u;
        reg[off] = (ctlResetStuck || ctlResetDelay) ? 1u : 0u;
        pending = pendingMerge = 0u;
        cleanupResetSeen = true;
        cleanupPeriphSeen = cleanupIntfSeen = cleanupMergeSeen = cleanupFlushSeen = cleanupStartAfterFlush = false;
        cleanupFlushMask = 0u;
        ++ctlSwResets;
        return;
    }
    if (cleanupResetSeen && !timing) {
        if (off == SHENG_DPU_CTL1 + 0x100u && (v & (1u << 2))) cleanupMergeSeen = true;
        if (off == SHENG_DPU_CTL1 + 0x110u && (v & 1u)) cleanupIntfSeen = true;
        if (off == SHENG_DPU_CTL1 + 0x128u && (v & 1u)) cleanupPeriphSeen = true;
    }
    if (off == SHENG_DPU_CTL1 + 0x01cu && (v & 1u)) {
        ++ctlStartWrites;
        if (cleanupResetSeen && !timing && cleanupFlushSeen) {
            cleanupStartAfterFlush = true;
            if (latchStopped) latch();
            else if (!(pending & SHENG_DPU_FLUSH_DMA4)) pending = 0u;
        }
    }
    if (off == SHENG_DPU_INTF0) timing = v & 1u;
    if (off == SHENG_DPU_CTL1 + 0x018) {
        if (timing && (v & SHENG_DPU_FLUSH_DMA4)) {
            CHECK(reg[SHENG_DPU_CTL1 + 0x0f4] == 1u && reg[SHENG_DPU_CTL1 + 0x134] == 1u);
        }
        pending |= v;
        if (v & SHENG_DPU_FLUSH_MERGE3D) pendingMerge = reg[SHENG_DPU_CTL1 + 0x100];
        if (cleanupResetSeen && !timing) {
            cleanupFlushSeen = true;
            cleanupFlushMask = v;
        }
    }
}
static std::vector<unsigned> retimer;
static std::vector<bool> retimerRev;
static bool ps5169Fail = false, qmpFail = false;
static int qcom_ps5169_set_mode(uint8_t mode, bool rev, uint16_t *id) {
    retimer.push_back(mode);
    retimerRev.push_back(rev);
    *id = 0x6987;
    return ps5169Fail ? -1 : 0;
}
struct QmpCall { bool dp; bool fourLane; bool reverse; };
static std::vector<QmpCall> qmpCalls;
static int qcom_qmp_set_dp_mode(bool dp, bool fourLane, bool reverse) {
    qmpCalls.push_back({dp, fourLane, reverse});
    return qmpFail ? -1 : 0;
}
static void sheng_ext_vblank_enable(bool) {}
bool native_dpu_ubwc_companion_matches_layout(uint64_t, const void *, bool, uint32_t, uint32_t, uint32_t, uint32_t) {
    return false; // backing changed while waiting for the DP lock
}
static bool native_dpu_ubwc_ready() {return true;}
static uint32_t native_dpu_ubwc_hbb() {return SHENG_DPU_UBWC_DEFAULT_HBB;}
static bool releaseOk = true;
static unsigned releaseCalls;

static bool sheng_dpu9_release_dma45() {
    CHECK(gDp->dpuActiveFlag && gDp->pixelClkOn && gDp->snap.active_mode_valid && !timing);
    ++releaseCalls;
    return releaseOk;
}
static void IODelay(unsigned) {}
static std::function<void()> onLockUnlock;
static void IOLockLock(IOLock *l) {l->mutex.lock(); CHECK(!l->depth++);}
static void IOLockUnlock(IOLock *l) {
    CHECK(!--l->depth);
    l->mutex.unlock();
    if (onLockUnlock) onLockUnlock();
}
static std::atomic<bool> draining;
static void IOLockSleep(IOLock *l, void *, int) {
    std::unique_lock<std::mutex> guard(l->mutex, std::adopt_lock);
    draining = true;
    --l->depth;
    l->wake.wait(guard);
    ++l->depth;
    guard.release();
}
static void IOLockWakeup(IOLock *l, void *, bool) { l->wake.notify_all(); }
#define IOLog(...) ((void)0)
static bool mapWin(MmioWin &w, uint64_t, uint64_t) {return w.va != 0;}
static std::vector<uint32_t> trains;                // the rates of the link trainings
static bool trainingWorks = true, stallAfterTraining;
bool dpQuiesceLinkLocked(ShengDpState *, bool);
bool dispccEnableLinkClks(ShengDpState *);
static bool dpTrainAt(ShengDpState *st, uint32_t rate, uint8_t, bool) {
    CHECK(!timing);                                 // never under a running timing engine
    if (!dpQuiesceLinkLocked(st, true)) return false;
    trains.push_back(rate);
    st->phyPowered = true;
    if (!dispccEnableLinkClks(st)) return false;
    if (stallAfterTraining) linkBranch.stallOff = true;
    st->snap.trained = trainingWorks;
    if (trainingWorks) st->snap.link_rate_khz = rate;
    return trainingWorks;
}
static void dpCtrlConfigLink(ShengDpState *, unsigned) {}
static void dpCtrlMainlinkDisable(ShengDpState *st) {
    CHECK(st->linkClksReady && linkBranch.value == 1u && intfBranch.value == 1u);
    ++mainlinkDisables;
}
static unsigned d3Writes;
static bool dpcdWriteByte(ShengDpState *, uint32_t addr, uint8_t val) {
    if (addr == 0x00600u && val == 0x02u) ++d3Writes;
    return true;
}
static bool fsaFail = false;
static bool fsaConfigure(ShengDpState *, bool, bool) { return !fsaFail; }
using wait_result_t = int;
static int current_thread() { return 0; }
static void thread_set_thread_name(int, const char *) {}
static std::function<void()> duringWorker;
static void sheng_ext_recover_scanout() { if (duringWorker) duringWorker(); }
static void probeHardwareReadOnly(ShengDpState *) {}
static void sheng_battery_pan_reenable() {}
bool sheng_dp_altmode_is_acked() { return true; }
static unsigned standbyWaitAwakeCalls, standbyMmioReadyCalls, standbyExtClockReadyCalls, standbyExtClockReqCalls, standbyExtClockCancelCalls;
static uint64_t lastExtClockReqGen, lastExtClockCancelGen;
static bool standbyMmioReadyVal = true;
static bool standbyExtClockReadyVal = true;
static bool standbyExtClockReqVal = true;
static std::function<void()> onExtClockReq;
static std::function<bool()> onExtClockReady;
static std::function<void()> onDiscovery;
bool sheng_display_standby_wait_awake() { ++standbyWaitAwakeCalls; return true; }
bool sheng_display_standby_mmio_ready() { ++standbyMmioReadyCalls; return standbyMmioReadyVal; }
bool sheng_display_standby_ext_clock_ready() {
    ++standbyExtClockReadyCalls;
    return onExtClockReady ? onExtClockReady() : standbyExtClockReadyVal;
}
bool sheng_display_standby_request_ext_clock_gen(uint64_t gen) {
    lastExtClockReqGen = gen;
    ++standbyExtClockReqCalls;
    if (onExtClockReq) onExtClockReq();
    return standbyExtClockReqVal;
}
bool sheng_display_standby_request_ext_clock() { return sheng_display_standby_request_ext_clock_gen(0u); }
void sheng_display_standby_cancel_ext_clock_gen(uint64_t gen) {
    lastExtClockCancelGen = gen;
    ++standbyExtClockCancelCalls;
}
void sheng_display_standby_cancel_ext_clock() { sheng_display_standby_cancel_ext_clock_gen(0u); }
static unsigned discoveries;
static ShengDpStatusSnapshot dockSink;
bool dispccEnableAuxClk(ShengDpState *);
bool phyAuxInit(ShengDpState *, bool, bool);
void clearSinkInfo(ShengDpState *);
bool dpConfigureMuxLocked(ShengDpState *, bool, bool);
static bool runDpDiscoveryLocked(ShengDpState *st, bool fourLane, bool reverse, bool high, bool force) {
    CHECK(!st->linkReady && !st->hotplugReported && !st->dpuActive && !st->pixelClkOffPending);
    ++discoveries;
    // Exercise production mux setup (invalidates routing/sink info & marks usbMuxTeardownPending before FSA/PS5169).
    if (!dpConfigureMuxLocked(st, fourLane, reverse)) {
        return false;
    }
    if (!dispccEnableAuxClk(st) || !phyAuxInit(st, fourLane, reverse)) return false;
    // Read the dock independently of the snapshot that discovery clears.
    clearSinkInfo(st);
    if (!high && !force) return false;
    st->snap.dpcd_ok = dockSink.dpcd_ok;
    st->snap.dpcd = dockSink.dpcd;
    st->snap.sink_count = dockSink.sink_count;
    st->snap.edid = dockSink.edid;
    st->snap.edid_bytes = dockSink.edid_bytes;
    if (onDiscovery) onDiscovery();
    return st->snap.dpcd_ok;
}
static uint64_t nowMs;
static uint64_t mach_absolute_time() {return nowMs * 1000000ull;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t;}
static uint8_t dock[8];                             // DPCD 0x200..0x207 as the dock answers now
static bool auxAnswers = true;
static unsigned looks;
static std::function<void()> asleep;                // what happens while the worker sleeps
static bool dpcdRead(ShengDpState *st, uint32_t addr, uint8_t *buf, uint8_t size) {
    CHECK(st->lock->depth == 1 && addr == 0x200 && size == 8 && st->phyAuxReady && !st->systemSleeping);
    ++looks;
    if (auxAnswers) std::memcpy(buf, dock, size);
    return auxAnswers;
}
static void IOSleep(unsigned ms) {
    nowMs += ms;
    if (gDp->dpuStopping && ms == 1) {
        CHECK(ms == 1 && reserved && gDp->pixelClkOn && gDp->dpuActiveFlag);
        if (flushDelay) --flushDelay;
        else if (timing) vsync();
        else if (activeDelay) --activeDelay;
        return;
    }
    CHECK(gDp->lock->depth == 0);
    if (asleep) asleep();
}
#include "sheng-dp-pipe.inc"

static ShengDpTiming timingOf(uint16_t w, uint16_t h, uint32_t khz) {
    ShengDpTiming t = {};
    t.pixel_clock_khz = khz; t.h_active = w; t.h_blank = 160; t.h_front_porch = 48; t.h_sync_width = 32;
    t.v_active = h; t.v_blank = 41; t.v_front_porch = 3; t.v_sync_width = 5; t.refresh_hz = 60;
    return t;
}

static void dockSays(uint8_t sinks, uint8_t lanes, uint8_t align) {const uint8_t v[8] = {sinks, 0, lanes, 0, align, 0, 0, 0}; std::memcpy(dock, v, 8);}

// A 1080p monitor on the HDMI of a dock (2 lanes), set to 720p. The dock pulses HPD because its own output changes.
static void modeChanges() {
    ShengDpTiming fhd = timingOf(1920, 1080, 148500), hd = timingOf(1280, 720, 74250);
    IOLock lock = {};
    ShengDpAltmodeEvent pulse = {}, notice = {};
    pulse.hpd_state = notice.hpd_state = 1; pulse.hpd_irq = 1;
    ShengDpState st{};
    const auto publish = [&](const ShengDpTiming &mode) {
        CHECK(sheng_dp_dpu_start(&mode, 0, 0, true));
        CHECK(sheng_dp_commit_resume_mode(&st, st.hotplugGeneration));
    };
    const auto plug = [&] {
        if (st.dpuActive) CHECK(sheng_dp_dpu_stop());
        timing = false; pending = 0;
        st = {}; st.lock = &lock; gDp = &st; asleep = nullptr; auxAnswers = true; looks = 0; nowMs += 60000;
        st.dispCc.va = kCc; st.mdss.va = kMdss; st.dpMmio.va = kDp; st.dpLevel = 3; st.phyAuxReady = true;
        CHECK(dispccEnableLinkClks(&st));
        st.snap.trained = 1; st.snap.link_rate_khz = 270000; st.snap.link_lanes = 2; st.snap.edid_bytes = 256;
        std::memset(st.edidRaw, 0x5a, sizeof(st.edidRaw));
        st.appliedActive = st.hotplugReported = st.linkReady = true;
        st.hotplugCb = [](bool, void *, uint64_t) {};
        st.hotplugCtx = &st;
        st.hotplugGeneration = 1;
        dockSays(1, 0x77, 1);
        ShengDpTiming t;
        CHECK(!sheng_dp_get_resume_mode(&t));       // a cable just plugged in has nothing to come back to
        publish(fhd);
    };
    const auto keeps = [&](const ShengDpAltmodeEvent &ev) {
        IOLockLock(&lock); const bool r = dpKeepRunningLocked(&st, ev, false, false); IOLockUnlock(&lock); return r;
    };
    const auto change = [&](const ShengDpTiming &t) {sheng_dp_dpu_stop(); publish(t);};

    // The first picture goes out on the link just trained. Every later mode cuts the stream, and a dock then drops the link for good
    // (2279W: lanes=0/0 1.5 s after the change), so the link is trained again at the rate it had.
    trains.clear(); plug(); CHECK(trains.empty());
    change(hd); CHECK(trains == std::vector<uint32_t>({270000}) && !st.dpuRestarting && st.dpuActive);
    publish(fhd); CHECK(trains.size() == 2);        // merged plug events: no stop in between
    // A mode the link is too slow for: once, at the higher rate.
    trains.clear(); st.snap.dpcd.max_link_rate_khz = 540000; ShengDpTiming qhd = timingOf(2560, 1440, 241500);
    change(qhd); CHECK(trains == std::vector<uint32_t>({540000}));
    change(hd); CHECK(trains == std::vector<uint32_t>({540000, 540000}));     // and it stays there
    // The training fails: the worker is told to begin again instead of leaving a dark display.
    plug(); trainingWorks = false; sheng_dp_dpu_stop();
    CHECK(!sheng_dp_dpu_start(&hd, 0, 0, true) && st.modeRestartFailed && !st.dpuRestarting && !st.dpuActive && !keeps(notice));
    trainingWorks = true;

    // The dock has no display for 400 ms, or no lock for 100 ms. The picture must stay, and so the mode.
    for (const bool sink : {false, true}) {
        plug(); change(hd);
        dockSays(sink ? 1 : 0, sink ? 0x11 : 0x77, sink ? 0 : 1);
        const uint64_t t0 = nowMs, bad = sink ? 100 : 400;
        asleep = [&] {if (nowMs - t0 >= bad) dockSays(1, 0x77, 1);};
        CHECK(keeps(pulse) && nowMs - t0 == bad && !st.irqWaitedMs);
    }
    // No lock for longer: only a training helps.
    plug(); dockSays(1, 0, 0);
    {const uint64_t t0 = nowMs; CHECK(!keeps(pulse) && nowMs - t0 == SHENG_DP_LINK_SETTLE_MS);}
    // Nothing wrong: one look, no wait. A notification without a pulse: not even a look.
    plug(); looks = 0;
    CHECK(keeps(pulse) && looks == 1); CHECK(keeps(notice) && looks == 1);
    // The pulse handled between the stop and the start of the change.
    plug(); sheng_dp_dpu_stop(); CHECK(!st.dpuActive && keeps(pulse) && keeps(notice));
    publish(hd); CHECK(!st.dpuRestarting);
    // The display is not up for another reason: that is not a change of mode.
    plug(); st.hotplugReported = false; sheng_dp_dpu_stop(); CHECK(!st.dpuRestarting && !keeps(pulse));
    // Other lanes or the plug turned over: always from the start.
    plug(); st.appliedReverse = true; CHECK(!keeps(notice)); st.appliedReverse = false; st.appliedFourLane = true; CHECK(!keeps(notice));

    // The monitor is really gone, or the dock stops answering: given up after the settle time, not later.
    for (const bool answers : {true, false}) {
        plug(); dockSays(0, 0x77, 1); auxAnswers = answers;
        const uint64_t t0 = nowMs;
        CHECK(!keeps(pulse) && nowMs - t0 == SHENG_DP_IRQ_SETTLE_MS && !st.irqWaitedMs);
    }
    // The cable is pulled during the wait: the worker goes to that event at once.
    plug(); dockSays(0, 0, 0);
    {
        const uint64_t t0 = nowMs;
        asleep = [&] {if (nowMs - t0 >= 100) st.dirty = true;};
        CHECK(keeps(pulse) && nowMs - t0 == 100 && st.irqWaitedMs == 100);
        // Had it been a harmless notification, the look goes on with the time that is left.
        st.dirty = false; asleep = nullptr;
        CHECK(!keeps(notice) && nowMs - t0 == SHENG_DP_IRQ_SETTLE_MS && !st.irqWaitedMs);
    }
    // The system goes to sleep during the wait: no AUX access after that.
    plug(); dockSays(0, 0, 0); asleep = [&] {st.systemSleeping = true;};
    looks = 0; CHECK(keeps(pulse) && looks == 1 && !st.irqWaitedMs);

    // The link is lost for good and the same monitor is found again: 720p, not its preferred 1080p.
    ShengDpTiming t = {};
    plug(); change(hd);
    CHECK(sheng_dp_get_resume_mode(&t) && t.h_active == 1280 && t.v_active == 720);
    publish(t); CHECK(st.keepResumed);
    nowMs += 500; CHECK(dpMsSince(st.keepSince) == 500 && !sheng_dp_resume_again(st.keepResumed, dpMsSince(st.keepSince)));
    nowMs += SHENG_DP_RESUME_GUARD_MS; CHECK(sheng_dp_resume_again(st.keepResumed, dpMsSince(st.keepSince)));
    change(fhd); CHECK(!st.keepResumed);            // chosen by the user, not brought back
    // Another monitor on the same dock, or a cable that was unplugged: nothing is carried over.
    plug(); change(hd); st.edidRaw[8] ^= 1; CHECK(!sheng_dp_get_resume_mode(&t));
    plug(); change(hd); IOLockLock(&lock); teardownDpLocked(&st, false, false, false); IOLockUnlock(&lock); CHECK(!sheng_dp_get_resume_mode(&t));
}

// Stop races a callback waiting for the display gate. Test both registration
// replay and worker delivery, including invalidation before the gate opens.
static void hotplugDrain(bool replay) {
    IOLock lock{};
    ShengDpState st{};
    st.lock = &lock;
    gDp = &st;
    st.dpLevel = 3;
    st.snap.dp_active = st.snap.dpcd_ok = st.snap.edid.valid = st.snap.edid.mode_count = 1;
    st.snap.trained = replay;
    st.linkReady = true;
    struct Display { std::atomic<bool> entered{false}, resume{false}; };
    auto *d = new Display;
    draining = false;
    std::atomic<bool> stopped{false};
    std::thread delivery([&] {
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            auto *self = static_cast<Display *>(ctx);
            CHECK(on && sheng_dp_hotplug_current(self, gen));
            self->entered = true;
            while (!self->resume) std::this_thread::yield();
            CHECK(!sheng_dp_hotplug_current(self, gen));
        }, d);
        if (!replay) {
            st.snap.trained = 1;
            notifyHotplugUnlocked(&st, true);
        }
    });
    while (!d->entered) std::this_thread::yield();
    std::thread stop([&] {
        sheng_dp_set_hotplug_cb(nullptr, d);
        delete d;
        stopped = true;
    });
    while (!draining && !stopped) std::this_thread::yield();
    CHECK(!stopped);
    IOLockLock(&lock);
    CHECK(!st.hotplugCb && !st.hotplugCtx && st.hotplugInFlight == 1);
    IOLockUnlock(&lock);
    d->resume = true;
    delivery.join();
    stop.join();
    CHECK(stopped && !st.hotplugInFlight);
}

static void clockShutdown() {
    IOLock lock{};
    for (bool stalledBranch : {false, true}) {
        ShengDpState st{};
        st.lock = &lock; gDp = &st;
        st.dispCc.va = kCc; st.dpMmio.va = kDp; st.qmpPhy.va = 0x40000000; st.gcc39.va = 0x50000000;
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        CHECK(dispccEnablePixelClk(&st, 74250, 270000));
        const auto off = powerOffs, resets = pllResets, tries = disables, updates = pixelRcg.reparents;
        offFails = stalledBranch;
        pixelRcg.stallReparent = !stalledBranch;
        CHECK(!teardownDpLocked(&st, false, false, false));
        CHECK(st.pixelClkOn && st.pixelClkOffPending && st.phyPowered && st.linkClkOn && st.quiescePending && !st.dirty);
        const auto writes = p0Writes;
        CHECK(!phyAuxInit(&st, false, false));
        CHECK(!dispccEnablePixelClk(&st, 74250, 270000));
        CHECK(disables == tries + 2 && pixelRcg.reparents == updates + (stalledBranch ? 0 : 1));
        CHECK(p0Writes == writes && powerOffs == off && pllResets == resets);
        offFails = pixelRcg.stallReparent = false;
        CHECK(phyAuxInit(&st, false, false));
        CHECK(!st.pixelClkOn && !st.pixelClkOffPending && !st.phyPowered && !st.linkClkOn);
        CHECK(disables == tries + 3 && powerOffs == off + 1 && pllResets == resets + 1 && p0Writes == writes);

        // Even the first failed enable can own a branch with no previous "on" state.
        st.phyPowered = branchFails = offFails = true;
        CHECK(!dispccEnablePixelClk(&st, 74250, 270000));
        CHECK(!st.pixelClkOn && st.pixelClkOffPending && !dpQuiesceLinkLocked(&st, true) && st.phyPowered);
        branchFails = offFails = false;
        CHECK(dpQuiesceLinkLocked(&st, true) && !st.pixelClkOffPending && !st.phyPowered);
    }
}

static void delayedPixelUpdate() {
    IOLock lock{};
    ShengDpState st{};
    st.lock = &lock; gDp = &st;
    st.dispCc.va = kCc; st.dpMmio.va = kDp; st.qmpPhy.va = 0x40000000; st.gcc39.va = 0x50000000;
    st.phyPowered = true;
    CHECK(dispccEnableLinkClks(&st));
    const auto off = powerOffs, resets = pllResets, updates = pixelRcg.reparents;
    pixelRcg.stallEnable = pixelRcg.stallReparent = true;
    CHECK(!dispccEnablePixelClk(&st, 74250, 270000));
    CHECK(st.pixelClkOffPending && st.pixelRcgUpdatePending && pixelRcg.busy && pixelRcg.pendingPll);
    CHECK(!phyAuxInit(&st, false, false) && pixelRcg.reparents == updates && !pixelRcg.overlaps);
    pixelRcg.stallEnable = false;
    CHECK(!dpQuiesceLinkLocked(&st, true));
    CHECK(pixelRcg.livePll && pixelRcg.busy && !pixelRcg.pendingPll && st.pixelRcgUpdatePending);
    CHECK(!phyAuxInit(&st, false, false) && st.phyPowered && st.linkClkOn);
    CHECK(powerOffs == off && pllResets == resets && pixelRcg.reparents == updates + 1);
    pixelRcg.stallReparent = false;
    CHECK(phyAuxInit(&st, false, false) && !st.pixelRcgUpdatePending && !st.pixelClkOffPending);
    CHECK(powerOffs == off + 1 && pllResets == resets + 1 && pixelRcg.safe() && pixelRcg.reparents == updates + 1);
}

// Run the production worker up to its next poll, without starting a permanent thread.
static void workerPass() {
    struct Poll {};
    asleep = [] { throw Poll{}; };
    try { dpWorker(gDp, 0); } catch (const Poll &) {}
    asleep = nullptr;
    CHECK(!gDp->lock->depth);
}

static void linkClockShutdown() {
    IOLock lock{};
    enum Failure { LinkOn, IntfOn, LinkOff, IntfOff, Reparent, EnableRcg };
    for (Failure fault : {LinkOn, IntfOn, LinkOff, IntfOff, Reparent, EnableRcg}) {
        ShengDpState st{};
        st.lock = &lock; gDp = &st;
        st.dispCc.va = kCc; st.dpMmio.va = kDp; st.qmpPhy.va = 0x40000000; st.gcc39.va = 0x50000000;
        st.phyPowered = true;
        linkBranch.stallOn = fault == LinkOn;
        intfBranch.stallOn = fault == IntfOn;
        linkRcg.stallEnable = fault == EnableRcg;
        const bool enabled = fault != LinkOn && fault != IntfOn && fault != EnableRcg;
        CHECK(dispccEnableLinkClks(&st) == enabled);
        CHECK(st.linkClkOn && st.linkClksReady == enabled && linkRcg.livePll == (fault != EnableRcg));
        if (fault == LinkOn) CHECK(st.linkBranchOwned && !st.intfBranchOwned && (linkBranch.value >> 31));
        if (fault == IntfOn) CHECK(linkBranch.value == 1u && (intfBranch.value >> 31));
        const auto off = powerOffs, resets = pllResets, writes = mainlinkDisables, updates = linkRcg.reparents;
        const auto links = linkBranch.disables, intfs = intfBranch.disables;
        linkBranch.stallOff = fault == LinkOff || fault == LinkOn || fault == IntfOn;
        intfBranch.stallOff = fault == IntfOff;
        linkRcg.stallReparent = fault == Reparent || fault == EnableRcg;
        CHECK(!teardownDpLocked(&st, false, false, false));
        CHECK(st.linkClkOn && !st.linkClksReady && st.phyPowered && st.quiescePending && !st.dirty);
        CHECK(st.linkBranchOwned == linkBranch.stallOff && st.intfBranchOwned == intfBranch.stallOff);
        CHECK(!phyAuxInit(&st, false, false) && !dispccEnableLinkClks(&st));
        CHECK(linkBranch.disables == links + (fault != EnableRcg) + linkBranch.stallOff);
        CHECK(intfBranch.disables == intfs + (fault != EnableRcg && fault != LinkOn) + intfBranch.stallOff);
        CHECK(mainlinkDisables == writes + enabled && linkRcg.reparents == updates + (fault == Reparent));
        if (fault == EnableRcg) {
            CHECK(st.linkRcgUpdatePending && linkRcg.busy && linkRcg.pendingPll && !linkRcg.overlaps);
            linkRcg.stallEnable = false;
            workerPass(); // Only the PLL selection completes.
            CHECK(st.linkClkOn && st.linkRcgUpdatePending && st.quiescePending && st.phyPowered);
            CHECK(linkRcg.livePll && linkRcg.busy && !linkRcg.pendingPll && linkRcg.reparents == updates + 1);
            CHECK(!phyAuxInit(&st, false, false));
        }
        CHECK(powerOffs == off && pllResets == resets);
        linkBranch.stallOn = intfBranch.stallOn = linkBranch.stallOff = intfBranch.stallOff = linkRcg.stallReparent = false;
        workerPass();
        CHECK(!st.quiescePending && !st.phyPowered && !st.linkClkOn && !st.linkRcgUpdatePending);
        CHECK(linkRcg.safe() && linkRcg.reparents == updates + 1);
        CHECK(powerOffs == off + 1 && mainlinkDisables == writes + enabled);
        CHECK(phyAuxInit(&st, false, false) && pllResets == resets + 1);
    }
}

static void postAlt(bool high, bool reverse = false, bool irq = false) {
    uint8_t event[21]{};
    sheng_dp_put32(event, SHENG_DP_ALTMODE_OWNER);
    sheng_dp_put32(event + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
    event[13] = reverse;
    event[14] = SHENG_DP_MUX_USB3_DP;
    event[20] = (high ? 0x40 : 0) | (irq ? 0x80 : 0);
    sheng_dp_altmode_receive(event, sizeof(event), nullptr);
}

static void setupSink(ShengDpState &st, IOLock &lock) {
    st.lock = &lock; gDp = &st;
    st.dpLevel = 3; st.dispCc.va = kCc; st.mdss.va = kMdss; st.dpMmio.va = kDp;
    st.qmpPhy.va = 0x40000000; st.gcc39.va = 0x50000000;
    st.alt.svid = SHENG_DP_SVID; st.alt.mux_ctrl = SHENG_DP_MUX_USB3_DP; st.alt.hpd_state = 1;
    st.snap.alt_valid = st.snap.dpcd_ok = st.snap.edid.valid = 1;
    st.snap.edid_bytes = 128;
    st.snap.dpcd.max_lanes = st.snap.link_lanes = 2;
    st.snap.dpcd.max_link_rate_khz = 270000;
    st.snap.edid.mode_count = 2;
    st.snap.edid.modes[0] = timingOf(1920, 1080, 148500);
    st.snap.edid.modes[1] = timingOf(1280, 720, 74250);
    dockSink = st.snap;
    st.laneMap = SHENG_DP_LANE_MAP_STRAIGHT;
}

static void startExternal(bool on, void *ctx, uint64_t gen) {
    CHECK(on && sheng_dp_hotplug_current(ctx, gen));
    CHECK(sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen));
}

static void withdrawnMode() {
    IOLock lock{};
    ShengDpState st{};
    setupSink(st, lock);
    const auto hd = dockSink.edid.modes[1];
    struct WithdrawnCtx { unsigned plugs = 0; bool expectResume = false; } wctx{};
    sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
        if (!on) {
            CHECK(sheng_dp_dpu_stop());
            return;
        }
        auto &w = *static_cast<WithdrawnCtx *>(ctx);
        ShengDpTiming mode = gDp->snap.edid.modes[0];
        CHECK(sheng_dp_get_resume_mode(&mode) == w.expectResume);
        CHECK(mode.h_active == 1920 && mode.v_active == 1080);
        CHECK(sheng_dp_dpu_start_checked(&mode, 0, 0, true, ctx, gen));
        CHECK(sheng_dp_commit_resume_mode(ctx, gen));
        ++w.plugs;
    }, &wctx);
    postAlt(true);
    workerPass();
    CHECK(wctx.plugs == 1 && st.keepValid && !st.keepResumed);
    const auto generation = st.hotplugGeneration, since = st.keepSince;
    CHECK(sheng_dp_dpu_stop() && sheng_dp_dpu_start_checked(&hd, 0, 0, true, nullptr, 0));
    CHECK(st.dpuWidth == 1280 && st.dpuHeight == 720);
    postAlt(false); // HPD drops while the display publishes the new refresh rate.
    CHECK(!sheng_dp_hotplug_current(&wctx, generation));
    CHECK(!sheng_dp_commit_resume_mode(&wctx, generation));
    CHECK(st.keepValid && st.keepMode.h_active == 1920 && st.keepSince == since);
    CHECK(sheng_dp_dpu_stop());
    workerPass();
    CHECK(!st.snap.edid.valid && !st.dpuActive && st.keepValid);
    wctx.expectResume = true;
    postAlt(true);
    workerPass();
    CHECK(wctx.plugs == 2 && st.keepResumed && st.dpuWidth == 1920 && st.dpuHeight == 1080);
    // R14-m1: PAN link reset between dpu_start_checked() and sheng_dp_commit_resume_mode() keeps the
    // live display running without repopulating keepValid; cached discovery reuse (control 6/7) MUST
    // NOT clear keepResetBlocked; subsequent same-orientation replug must NOT recover the pre-reset
    // mode, and only fresh runDpDiscoveryLocked() clears keepResetBlocked for the new attachment.
    const auto genBeforeReset = st.hotplugGeneration;
    CHECK(sheng_dp_dpu_stop() && sheng_dp_dpu_start_checked(&hd, 0, 0, true, nullptr, 0));
    sheng_dp_altmode_reset_link();
    CHECK(!st.keepValid && !st.resumeTaken && st.keepResetBlocked);
    CHECK(sheng_dp_commit_resume_mode(&wctx, genBeforeReset));
    CHECK(!st.keepValid && !st.resumeTaken && st.keepResetBlocked);
    // Control 6 (lane-map) and control 7 (mode-cycle) reuse cached discovery without runDpDiscoveryLocked():
    // keepResetBlocked MUST stay true and keepValid MUST stay false after retrain & commit!
    wctx.expectResume = false;
    for (int ctrl : {6, 7}) {
        const unsigned discBeforeCtrl = discoveries;
        const unsigned plugsBeforeCtrl = wctx.plugs;
        CHECK(sheng_dp_control(1, ctrl) == 0);
        workerPass();
        CHECK(wctx.plugs == plugsBeforeCtrl + 1 && discoveries == discBeforeCtrl);
        CHECK(st.keepResetBlocked && !st.keepValid);
    }
    CHECK(wctx.plugs == 4 && st.keepResetBlocked && !st.keepValid);
    CHECK(sheng_dp_dpu_stop());
    postAlt(false);
    workerPass();
    CHECK(!st.keepValid && st.keepResetBlocked);
    // Now replug same orientation: resume mode MUST be false; fresh runDpDiscoveryLocked() clears keepResetBlocked!
    const unsigned discBeforeReplug = discoveries;
    postAlt(true);
    workerPass();
    CHECK(wctx.plugs == 5 && discoveries == discBeforeReplug + 1);
    CHECK(!st.keepResetBlocked && st.keepValid && !st.keepResumed);
    sheng_dp_set_hotplug_cb(nullptr, &wctx);
    CHECK(dpQuiesceLinkLocked(&st, true));
}

static void delayedAuxUpdate() {
    enum Case { Attached, Detached, Exhausted };
    for (Case scenario : {Attached, Detached, Exhausted}) {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        sheng_dp_set_hotplug_cb(startExternal, &st);
        const auto off = fullPowerOffs, resets = pllResets, before = discoveries, updates = auxRcg.reparents;
        if (scenario == Exhausted) st.startRetries = ShengDpState::kMaxStartRetries;
        auxRcg.stallReparent = st.dirty = true;
        workerPass();
        CHECK(st.auxRcgUpdatePending && auxRcg.busy && !st.auxClkOn);
        CHECK(!teardownDpLocked(&st, false, false, false) && !phyAuxInit(&st, false, false));
        if (scenario == Detached) {
            st.alt.mux_ctrl = SHENG_DP_MUX_USB3_ONLY;
            st.dirty = true;
        }
        for (unsigned i = 0; i < 5; ++i) {
            workerPass();
            CHECK(st.quiescePending && st.auxRcgUpdatePending && !st.snap.trained);
            CHECK(fullPowerOffs == off && pllResets == resets && discoveries == before + 1);
            CHECK(auxRcg.reparents == updates + 1 && !auxRcg.overlaps);
            CHECK(st.startRetries == (scenario == Exhausted ? ShengDpState::kMaxStartRetries : 1u));
        }
        auxRcg.stallReparent = false;
        const uint64_t genBeforeAuxDrain = st.extClockDemandGen;
        workerPass();
        CHECK(auxRcg.safe() && !st.auxRcgUpdatePending && !st.quiescePending && !st.dirty);
        CHECK(fullPowerOffs == off + (scenario != Attached));
        if (scenario != Attached) CHECK(!st.usbMuxTeardownPending && !st.pmTeardownPending && !sheng_dp_hw_owned());
        if (scenario == Exhausted) {
            CHECK(st.routingExhausted && lastExtClockCancelGen > genBeforeAuxDrain);
        }
        CHECK(discoveries == before + 1 + (scenario == Attached) && pllResets == resets + (scenario == Attached));
        CHECK(st.dpuActive == (scenario == Attached) && st.linkReady == st.dpuActive);
        if (scenario == Attached) CHECK(st.snap.trained && timing && !st.startRetries);
        sheng_dp_set_hotplug_cb(nullptr, &st);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
}

static void delayedTrainingFallback() {
    IOLock lock{};
    ShengDpState st{};
    setupSink(st, lock);
    sheng_dp_set_hotplug_cb(startExternal, &st);
    CHECK(!sheng_dp_control(1, 4));
    workerPass();
    CHECK(st.snap.tpg_enabled && !st.dpuActive);
    const auto before = trains.size();
    CHECK(!sheng_dp_control(1, 5));
    trainingWorks = false;
    stallAfterTraining = true; // Stop the TPG normally, then block the first fallback.
    workerPass();
    stallAfterTraining = false;
    trainingWorks = true;
    const auto off = powerOffs, resets = pllResets, updates = linkRcg.reparents;
    CHECK(trains.size() == before + 1 && st.linkBranchOwned && st.phyPowered && !st.snap.trained);
    for (bool holdBranch : {true, false}) {
        linkBranch.stallOff = holdBranch;
        linkRcg.stallReparent = true;
        for (unsigned i = 0; i < 4; ++i) {
            workerPass();
            CHECK(st.quiescePending && st.dirty && st.startRetries == 1);
            CHECK(!st.dpuActive && !st.linkReady && st.phyPowered && trains.size() == before + 1);
            CHECK(st.linkBranchOwned == holdBranch && linkRcg.busy == !holdBranch);
            CHECK(linkRcg.reparents == updates + !holdBranch && !linkRcg.overlaps);
            CHECK(powerOffs == off && pllResets == resets);
        }
    }
    linkRcg.stallReparent = false;
    workerPass();
    CHECK(trains.size() == before + 2 && !st.tpgOffReq && !st.snap.tpg_enabled && !st.dirty);
    CHECK(st.dpuActive && timing && st.linkReady && st.hotplugReported && !st.startRetries);
    sheng_dp_set_hotplug_cb(nullptr, &st);
    CHECK(dpQuiesceLinkLocked(&st, true));
}

static void forcedProbeRetry() {
    enum Fault { None, Aux, Fallback };
    for (Fault fault : {None, Aux, Fallback}) {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        dockSink.dpcd.downstream_present = 1;
        dockSink.sink_count = 0;
        sheng_dp_set_hotplug_cb(startExternal, &st);
        CHECK(!sheng_dp_control(1, 1));
        auxRcg.stallReparent = fault == Aux;
        trainingWorks = fault != Fallback;
        stallAfterTraining = fault == Fallback;
        workerPass();
        if (fault != None) {
            CHECK(st.quiescePending && st.dirty && st.startRetries == 1 && !st.dpuActive);
            workerPass();
            CHECK(st.startRetries == 1 && st.dirty && st.quiescePending);
            auxRcg.stallReparent = stallAfterTraining = linkBranch.stallOff = false;
            trainingWorks = true;
            workerPass();
        }
        CHECK(st.snap.edid.valid && st.snap.dpcd.downstream_present && !st.snap.sink_count);
        CHECK(st.dpuActive && timing && st.hotplugReported && st.linkReady);
        CHECK(!st.dirty && !st.reprobeReq && !st.reprobeRetry && !st.startRetries);
        sheng_dp_set_hotplug_cb(nullptr, &st);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
}

static void forcedProbeWithdrawnByHpd() {
    enum Fault { Aux, Fallback };
    for (Fault fault : {Aux, Fallback}) {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        dockSink.dpcd.downstream_present = 1;
        dockSink.sink_count = 0;
        sheng_dp_set_hotplug_cb(startExternal, &st);
        const auto beforeTrains = trains.size();
        CHECK(!sheng_dp_control(1, 1));
        auxRcg.stallReparent = fault == Aux;
        trainingWorks = fault != Fallback;
        stallAfterTraining = fault == Fallback;
        workerPass();
        CHECK(st.quiescePending && st.dirty && st.reprobeRetry && !st.reprobeReq && !st.dpuActive);
        // Harmless duplicate notification keeps automatic forced-probe intent.
        postAlt(true);
        CHECK(st.reprobeRetry);
        // HPD withdrawal invalidates automatic forced-probe intent.
        postAlt(false);
        CHECK(!st.reprobeRetry);
        auxRcg.stallReparent = stallAfterTraining = linkBranch.stallOff = false;
        trainingWorks = true;
        for (unsigned i = 0; i < 4; ++i) workerPass();
        CHECK(!st.dpuActive && !st.hotplugReported && !st.linkReady && !st.reprobeRetry);
        CHECK(trains.size() == beforeTrains + (fault == Fallback ? 1u : 0u));
        sheng_dp_set_hotplug_cb(nullptr, &st);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
    // Stale-snapshot requeue: HPD-low during the snapshot drops reprobeRetry,
    // harmless duplicate keeps it, and explicit ctrl=1 stays queued.
    {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        dockSink.dpcd.downstream_present = 1;
        dockSink.sink_count = 0;
        st.reprobeRetry = true;
        duringWorker = [&] { postAlt(true); };
        workerPass();
        duringWorker = nullptr;
        CHECK(st.reprobeRetry && !st.reprobeReq);
        duringWorker = [&] { postAlt(false); };
        workerPass();
        duringWorker = nullptr;
        CHECK(!st.reprobeRetry && !st.dpuActive && !st.hotplugReported);
        workerPass();
        CHECK(!st.dpuActive && !st.hotplugReported && !st.reprobeRetry);
        // Fresh explicit ctrl=1 remains honored via reprobeReq.
        sheng_dp_set_hotplug_cb(startExternal, &st);
        CHECK(!sheng_dp_control(1, 1));
        CHECK(st.reprobeReq && !st.reprobeRetry);
        workerPass();
        CHECK(st.dpuActive && st.hotplugReported && st.linkReady && !st.reprobeReq);
        sheng_dp_set_hotplug_cb(nullptr, &st);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
}

static void tpgRetryBudget() {
    for (unsigned level : {2u, 3u}) {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        st.dpLevel = level;
        if (level == 3) sheng_dp_set_hotplug_cb(startExternal, &st);
        CHECK(!sheng_dp_control(1, 4));
        trainingWorks = false;
        stallAfterTraining = true;
        for (unsigned n = 1; n <= ShengDpState::kMaxStartRetries; ++n) {
            linkBranch.stallOff = false;
            workerPass();
            CHECK(st.quiescePending && st.dirty && st.tpgOnReq && st.startRetries == n);
        }
        stallAfterTraining = linkBranch.stallOff = false;
        trainingWorks = true;
        workerPass();
        CHECK(st.snap.tpg_enabled && st.snap.mainlink_ready && !st.dpuActive && !st.dirty);
        CHECK(!st.startRetries);
        if (level == 2) {
            const auto before = looks;
            dockSays(1, 0x77, 1);
            postAlt(true, false, true);
            workerPass();
            CHECK(looks == before + 1 && st.snap.tpg_enabled);
        } else {
            CHECK(!sheng_dp_control(1, 5));
            trainingWorks = false;
            stallAfterTraining = true;
            workerPass();
            CHECK(st.dirty && st.quiescePending && st.startRetries == 1);
            stallAfterTraining = linkBranch.stallOff = false;
            trainingWorks = true;
            workerPass();
            CHECK(st.dpuActive && timing && st.hotplugReported && !st.snap.tpg_enabled);
            CHECK(!st.startRetries && !st.dirty && !st.tpgOffReq);
            sheng_dp_set_hotplug_cb(nullptr, &st);
        }
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
}

static void tpgOffAcrossDiscovery() {
    IOLock lock{};
    ShengDpState st{};
    setupSink(st, lock);
    st.dpLevel = 2;
    postAlt(true);
    workerPass();
    CHECK(st.snap.tpg_enabled);
    CHECK(!sheng_dp_control(1, 5));
    postAlt(true); // Coalesced HPD forces discovery, which clears the TPG snapshot.
    const auto before = discoveries;
    trainingWorks = false;
    stallAfterTraining = true;
    workerPass();
    CHECK(discoveries == before + 1 && !st.snap.tpg_enabled && st.tpgOffReq);
    CHECK(st.quiescePending && st.dirty && st.startRetries == 1);
    stallAfterTraining = linkBranch.stallOff = false;
    trainingWorks = true;
    workerPass();
    CHECK(discoveries == before + 2 && st.snap.trained && st.snap.mainlink_ready);
    CHECK(!st.snap.tpg_enabled && !st.tpgOffReq && !st.dirty);
    CHECK(dpQuiesceLinkLocked(&st, true));
}

static void stalledTrainingBudget(bool forced) {
    IOLock lock{};
    ShengDpState st{};
    setupSink(st, lock);
    sheng_dp_set_hotplug_cb(startExternal, &st);
    const auto before = trains.size();
    if (forced) {
        dockSink.dpcd.downstream_present = 1;
        CHECK(!sheng_dp_control(1, 1));
    }
    trainingWorks = false;
    stallAfterTraining = st.dirty = true;
    for (unsigned i = 0; i <= ShengDpState::kMaxStartRetries; ++i) {
        linkBranch.stallOff = false; // Let cleanup finish, then stall the next attempt.
        workerPass();
        CHECK(st.linkBranchOwned && st.quiescePending && trains.size() == before + i + 1);
        CHECK(st.dirty == (i < ShengDpState::kMaxStartRetries));
        CHECK(!st.reprobeReq);
        CHECK(st.reprobeRetry == (forced && st.dirty));
    }
    stallAfterTraining = linkBranch.stallOff = false;
    trainingWorks = true;
    for (unsigned i = 0; i < 4; ++i) {
        postAlt(true);
        workerPass();
        CHECK(!st.quiescePending && !st.phyPowered && !st.dirty && !st.dpuActive);
        CHECK(st.startRetries == ShengDpState::kMaxStartRetries && trains.size() == before + 1 + st.startRetries);
    }
    sheng_dp_set_hotplug_cb(nullptr, &st);
}

// Hold the simulated gate across an actual Alt Mode notification. Neither
// a callback recheck nor a start that raced that recheck can use the old link.
static void stalePlug() {
    for (bool flipped : {false, true}) {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        struct Gate { std::atomic<bool> waiting{false}, open{false}; } gate;
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            auto &gate = *static_cast<Gate *>(ctx);
            CHECK(on && sheng_dp_hotplug_current(ctx, gen));
            CHECK(gDp->plugPending && !gDp->hotplugReported);
            gate.waiting = true;
            while (!gate.open) std::this_thread::yield();
            CHECK(!sheng_dp_hotplug_current(ctx, gen));
            CHECK(!sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen));
        }, &gate);
        const auto releases = releaseCalls;
        st.dirty = true;
        std::thread delivery(workerPass);
        while (!gate.waiting) std::this_thread::yield();
        postAlt(flipped, flipped);
        gate.open = true;
        delivery.join();
        CHECK(st.dirty && !st.linkReady && !st.snap.trained && !st.snap.active_mode_valid && !st.hotplugReported && !st.plugPending);
        CHECK(!st.dpuActive && !st.startRetries && releaseCalls == releases);
        sheng_dp_set_hotplug_cb(nullptr, &gate);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
}

static void activationBudget() {
    for (bool early : {false, true}) {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        struct Display { bool early; unsigned plugs = 0; } display{early};
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            auto &d = *static_cast<Display *>(ctx);
            CHECK(on && sheng_dp_hotplug_current(ctx, gen));
            if (++d.plugs <= 4) {
                if (d.early) return; // standby or EDID refused the delivery
                flushDelay = 180;
                mainlinkReady = false;
                offFails = true;
            }
            CHECK(sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen) == (d.plugs > 4));
            mainlinkReady = true;
        }, &display);
        const auto before = discoveries;
        st.dirty = true;
        for (unsigned n = 1; n <= 4; ++n) {
            workerPass();
            CHECK(st.quiescePending && !st.linkReady && !st.hotplugReported && st.dirty == (n < 4));
            if (!early) {
                CHECK(st.dpuStopping && reserved);
                workerPass();
                CHECK(st.dpuStopping && reserved);
                workerPass();
                CHECK(!st.dpuActive && !reserved && st.pixelClkOffPending && st.linkClkOn);
                offFails = false;
            }
            CHECK(display.plugs == n && discoveries == before + n);
        }
        for (unsigned i = 0; i < 6; ++i) {
            postAlt(true);
            workerPass();
        }
        CHECK(st.startRetries == 3 && discoveries == before + 4 && display.plugs == 4 && !st.dirty);
        CHECK(!st.quiescePending && !st.pixelClkOn && !st.linkClkOn && !st.phyPowered && !st.dpuActive);
        postAlt(true, true);
        workerPass();
        CHECK(st.dpuActive && st.linkReady && !st.startRetries && display.plugs == 5);
        sheng_dp_set_hotplug_cb(nullptr, &display);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
}

static void replaceService() {
    enum Case { BeforeDrain, AfterDrain, FailedStarts, Unplug };
    for (Case scenario : {BeforeDrain, AfterDrain, FailedStarts, Unplug}) {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        struct Display { unsigned plugs = 0; bool fail = false; } first, next;
        const auto connect = [](bool on, void *ctx, uint64_t gen) {
            auto &display = *static_cast<Display *>(ctx);
            CHECK(on && sheng_dp_hotplug_current(ctx, gen));
            ++display.plugs;
            mainlinkReady = !display.fail;
            CHECK(sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen) == !display.fail);
            mainlinkReady = true;
        };
        sheng_dp_set_hotplug_cb(connect, &first);
        st.dirty = true;
        workerPass();
        CHECK(first.plugs == 1 && st.hotplugReported && st.dpuActive);
        const auto before = discoveries;
        // shutdownDisplay unregisters, then retireMappings times out.
        sheng_dp_set_hotplug_cb(nullptr, &first);
        fetchStuck = true;
        CHECK(!sheng_dp_dpu_stop() && st.dpuStopping && st.serviceReplacePending && !st.linkReady);
        if (scenario == BeforeDrain) sheng_dp_set_hotplug_cb(connect, &next);
        workerPass();
        CHECK(st.quiescePending && reserved && !next.plugs && discoveries == before);
        fetchStuck = false;
        if (scenario != BeforeDrain) {
            workerPass();
            CHECK(!st.quiescePending && !reserved && !st.snap.trained && !st.linkReady);
            CHECK(sheng_dp_dpu_stop()); // recoverScanout releases the retired mappings.
            workerPass();
            CHECK(st.serviceReplacePending && !st.startRetries && discoveries == before);
            if (scenario == Unplug) postAlt(false);
            next.fail = scenario == FailedStarts;
            sheng_dp_set_hotplug_cb(connect, &next);
        }
        CHECK(!next.plugs && !st.serviceReplacePending);
        for (unsigned i = 0; i < 8; ++i) workerPass();
        CHECK(first.plugs == 1 && !st.dirty && !st.quiescePending);
        if (scenario == Unplug) {
            CHECK(!next.plugs && !st.dpuActive && !st.startRetries);
        } else if (next.fail) {
            CHECK(next.plugs == ShengDpState::kMaxStartRetries && st.startRetries == next.plugs);
            CHECK(discoveries == before + next.plugs && !st.linkReady && !st.dpuActive);
            sheng_dp_set_hotplug_cb(nullptr, &next);
            sheng_dp_set_hotplug_cb(connect, &next);
            workerPass();
            CHECK(discoveries == before + ShengDpState::kMaxStartRetries);
        } else {
            CHECK(next.plugs == 1 && discoveries == before + 1 && st.hotplugReported && st.dpuActive);
            CHECK(st.linkReady && !st.startRetries && timing);
        }
        sheng_dp_set_hotplug_cb(nullptr, &next);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
}

static void pendingControls() {
    for (bool newerOff : {false, true}) {
        IOLock lock{};
        ShengDpState st{};
        setupSink(st, lock);
        CHECK(!sheng_dp_control(1, 4) && !sheng_dp_control(1, 6) && !sheng_dp_control(1, 7));
        duringWorker = [&] {
            postAlt(true, true);
            if (newerOff) CHECK(!sheng_dp_control(1, 5));
        };
        workerPass();
        duringWorker = nullptr;
        CHECK(st.dirty && st.toggleLaneMapReq && st.cycleModeReq && st.tpgOnReq != newerOff && st.tpgOffReq == newerOff);
        CHECK(!st.modeIdx && st.laneMap == SHENG_DP_LANE_MAP_STRAIGHT);
        workerPass();
        CHECK(st.appliedReverse && st.modeIdx == 1 && st.laneMap == SHENG_DP_LANE_MAP_REVERSED);
        CHECK(!st.toggleLaneMapReq && !st.cycleModeReq && !st.tpgOnReq && !st.tpgOffReq);
        CHECK(st.snap.tpg_enabled == !newerOff && st.snap.active_mode.h_active == 1280);
        workerPass();
        CHECK(st.modeIdx == 1 && st.laneMap == SHENG_DP_LANE_MAP_REVERSED);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }
}

static void hotplugRecovery() {
    IOLock lock{};
    ShengDpState st{};
    setupSink(st, lock);
    struct Display {
        unsigned plugs = 0, unplugs = 0;
        bool fail = true;
        uint64_t generation = 0;
    } display;
    const auto cb = [](bool on, void *ctx, uint64_t generation) {
        auto &d = *static_cast<Display *>(ctx);
        CHECK(sheng_dp_hotplug_current(ctx, generation) && generation > d.generation);
        d.generation = generation;
        if (on) {
            ++d.plugs;
            pixelRcg.stallEnable = d.fail; // Fail the frontend activation, after discovery programmed the stream.
            CHECK(sheng_dp_dpu_start(&gDp->snap.edid.modes[0], 0, 0, true) == !d.fail);
            pixelRcg.stallEnable = false;
        } else {
            ++d.unplugs;
            CHECK(!gDp->linkReady && sheng_dp_dpu_stop());
        }
    };
    sheng_dp_set_hotplug_cb(cb, &display);
    st.dirty = true;
    workerPass();
    CHECK(display.plugs == 1 && st.dirty && !st.linkReady && !st.hotplugReported && !st.dpuActive);
    CHECK(!sheng_dp_hotplug_current(&display, display.generation));
    display.fail = false;
    workerPass();
    CHECK(display.plugs == 2 && !display.unplugs && st.dpuActive && st.linkReady && st.hotplugReported);
    CHECK(!st.startRetries && !st.dirty);

    // Retry a failed connected mode before the worker sees the cut. A
    // coalesced cable notice still needs processing after the repair.
    const auto hd = timingOf(1280, 720, 74250);
    for (bool notice : {false, true}) {
        CHECK(sheng_dp_dpu_stop());
        releaseOk = false;
        CHECK(!sheng_dp_dpu_start(&hd, 0, 0, true) && st.modeRestartFailed && !st.linkReady);
        releaseOk = true;
        if (notice) postAlt(true);
        CHECK(sheng_dp_dpu_stop() && sheng_dp_dpu_start(&hd, 0, 0, true));
        CHECK(st.linkReady && !st.modeRestartFailed && st.dirty == notice);
        const auto before = discoveries;
        workerPass();
        CHECK(st.linkReady && st.dpuActive && timing && st.dpuWidth == 1280 && !st.dirty);
        CHECK(!display.unplugs && display.plugs == 2 && discoveries == before);
    }

    // Registration in the gap between disconnect and teardown cannot replay the trained snapshot.
    notifyHotplugUnlocked(&st, false);
    CHECK(st.snap.trained && !st.linkReady && display.unplugs == 1);
    sheng_dp_set_hotplug_cb(cb, &display);
    CHECK(display.plugs == 2 && !st.hotplugReported && !st.dpuActive);
    st.dirty = true;
    workerPass();
    CHECK(display.plugs == 3 && st.dpuActive && st.linkReady);

    const auto before = discoveries;
    const auto trained = trains.size();
    const auto generation = st.hotplugGeneration;
    CHECK(!sheng_dp_control(1, 5));
    workerPass();
    CHECK(st.dpuActive && timing && st.hotplugGeneration == generation && trains.size() == trained);
    CHECK(!sheng_dp_control(1, 5) && !sheng_dp_control(1, 1));
    workerPass();
    CHECK(discoveries == before + 1 && display.unplugs == 2 && display.plugs == 4 && st.dpuActive);
    CHECK(!sheng_dp_control(1, 5));
    CHECK(sheng_dp_dpu_stop());
    releaseOk = false;
    CHECK(!sheng_dp_dpu_start(&hd, 0, 0, true) && st.modeRestartFailed);
    releaseOk = true;
    postAlt(false);
    postAlt(true, true);
    CHECK(st.hotplugReported && !st.modeRestartFailed && !sheng_dp_dpu_start(&hd, 0, 0, true));
    workerPass();
    CHECK(discoveries == before + 2 && st.appliedReverse && display.unplugs == 3 && display.plugs == 5);

    display.fail = true;
    CHECK(!sheng_dp_control(1, 1));
    for (unsigned i = 0; i < 8; ++i) workerPass();
    CHECK(display.plugs == 9 && !st.dirty && !st.hotplugReported && !st.linkReady && !st.dpuActive);
    display.fail = false;
    CHECK(!sheng_dp_control(1, 1));
    workerPass();
    CHECK(display.plugs == 10 && st.dpuActive && !st.startRetries);
    // A real TPG transition must still detach and then reconnect CTL_1.
    CHECK(!sheng_dp_control(1, 4));
    workerPass();
    CHECK(st.snap.tpg_enabled && !st.dpuActive && !st.linkReady);
    CHECK(!sheng_dp_control(1, 5));
    offFails = true;
    const auto tpgTrains = trains.size();
    for (unsigned i = 0; i < 4; ++i) {
        workerPass();
        CHECK(st.tpgOffReq && st.quiescePending && st.pixelClkOffPending && st.phyPowered);
        CHECK(!st.linkReady && !st.startRetries && trains.size() == tpgTrains && display.plugs == 10);
    }
    offFails = false;
    workerPass();
    CHECK(!st.tpgOffReq && !st.snap.tpg_enabled && st.dpuActive && st.linkReady && display.plugs == 11);
    st.alt.mux_ctrl = SHENG_DP_MUX_USB3_ONLY;
    st.dirty = true;
    workerPass();
    CHECK(!st.linkReady && !st.dpuActive && !reserved);
}

int main() {
    const ShengDpTiming single = timingOf(2560, 1440, 241500), dual = timingOf(3840, 2160, 594000);
    IOLock lock = {};
    for (const bool stoppedFlushLands : {false, true}) {
        latchStopped = stoppedFlushLands;
        reg.clear(); timing = false; pending = 0; live = {};
        ShengDpState st = {};
        st.lock = &lock; st.dispCc.va = kCc; st.mdss.va = kMdss; st.dpMmio.va = kDp; st.snap.trained = 1;
        st.snap.link_rate_khz = 540000; st.snap.link_lanes = 4;
        gDp = &st;
        CHECK(dispccEnableLinkClks(&st));
        const auto calls = releaseCalls;
        // Exercise the real TU and stream setup with insufficient bandwidth
        // and a failing PIXEL0 clock. Neither may request a detach.
        st.snap.link_lanes = 2;
        CHECK(!sheng_dp_dpu_start(&dual, 0, 0, true));
        st.snap.link_lanes = 4;
        const auto enables = branchEnables;
        pixelRcg.stallEnable = true;
        CHECK(!sheng_dp_dpu_start(&dual, 0, 0, true));
        CHECK(branchEnables == enables && !(branch & 1u) && !st.pixelClkOn && releaseCalls == calls);
        CHECK(st.pixelClkOffPending && st.pixelRcgUpdatePending && pixelRcg.busy);
        pixelRcg.stallEnable = false;
        CHECK(dispccDisablePixelClk(&st) && pixelRcg.safe());
        branchFails = true;
        CHECK(!sheng_dp_dpu_start(&dual, 0, 0, true));
        CHECK(releaseCalls == calls && !st.dpuActiveFlag && !st.pixelClkOn && reg.empty());
        CHECK(branchEnables == enables + 1 && !(branch & 1u));
        branchFails = false;
        gated = true;
        CHECK(!sheng_dp_dpu_start(&dual, 0, 0, true));
        CHECK(!reserved && reg.empty() && !st.pixelClkOn && releaseCalls == calls);
        gated = false;
        releaseOk = false;
        CHECK(!sheng_dp_dpu_start(&dual, 0x18000000, dual.h_active * 4u, false));
        CHECK(releaseCalls == calls + 1 && !st.dpuActiveFlag && !st.dpuActive && !st.snap.dpu_active);
        CHECK(!pending && !timing && !st.pixelClkOn && !lock.depth && !st.snap.active_mode_valid);
        for (const auto &entry : reg) CHECK(entry.first == SHENG_DPU_VIG0 + 0x048u);
        releaseOk = true;
        // Failure after handoff must stop CTL_1 and request rediscovery.
        mainlinkReady = false;
        st.startRetries = 0;
        st.dirty = false;
        CHECK(!sheng_dp_dpu_start(&dual, 0, 0, true));
        CHECK(releaseCalls == calls + 2 && !st.dpuActiveFlag && !st.dpuActive && !timing);
        CHECK(st.dirty && !st.snap.active_mode_valid && !st.pixelClkOn && !st.snap.trained);
        CHECK(!reg[SHENG_DPU_CTL1 + 0x0fcu]);
        // A late SEND_VIDEO failure cannot free DMA or clocks if detach stalls.
        st.snap.trained = 1;
        CHECK(dispccEnableLinkClks(&st));
        flushDelay = 100;
        CHECK(!sheng_dp_dpu_start(&dual, 0, 0, true));
        CHECK(st.dpuStopping && st.dpuActiveFlag && st.pixelClkOn && st.linkClkOn && reserved);
        CHECK(sheng_dp_dpu_flush_pending() && !sheng_dp_dpu_frame_count());
        CHECK(dpQuiesceLinkLocked(&st, true) && !reserved && !st.dpuActiveFlag);
        mainlinkReady = true;
        st.snap.trained = 1;
        CHECK(dispccEnableLinkClks(&st));
        const auto start = [&](const ShengDpTiming &t) {
            CHECK(dpDpuStartLocked(&st, t, 0x18000000, t.h_active * 4u, false));
            vsync();
            CHECK(!starved());
            CHECK(live.merge == (t.h_active > 2560 ? 3u : 0u) && live.fetch == (t.h_active > 2560 ? 0x30u : 0x10u) && live.lm4);
            const auto beforeFlip = reg;
            CHECK(!dpDpuFlipLocked(&st, 0x1a000000, t.h_active * 4u, 0, 0, false, nullptr, 0x1000));
            CHECK(reg == beforeFlip && !pending);
            CHECK(dpDpuFlipLocked(&st, 0x1a000000, t.h_active * 4u, 0, 0, false, nullptr));
            const auto original = reg;
            CHECK(!dpDpuFlipLocked(&st, 0, 0, 0, 0, true, nullptr));
            CHECK(reg == original);
            vsync();
            CHECK(!starved());
        };
        // A dock's HDMI, a 4K monitor on one cable, the dock again.
        const uint32_t kCleanupFlush = SHENG_DPU_FLUSH_LM4 | SHENG_DPU_FLUSH_LM5 |
            SHENG_DPU_FLUSH_MERGE3D | SHENG_DPU_FLUSH_PERIPH | SHENG_DPU_FLUSH_INTF | SHENG_DPU_FLUSH_CTL;
        start(single);
        activeDelay = 34; // 30 Hz, longer than the old fixed delay
        const auto before = nowMs;
        resetCleanupTrace();
        CHECK(sheng_dp_dpu_stop() && nowMs - before >= 34 && !reserved);
        const auto prevResets = ctlSwResets, prevStarts = ctlStartWrites;
        start(dual);
        resetCleanupTrace();
        CHECK(sheng_dp_dpu_stop() && !st.dpuDetachLatched && !st.dpuCtlResetPending);
        CHECK(ctlSwResets == prevResets + 1 && ctlStartWrites == prevStarts + 2);
        CHECK(cleanupResetSeen && cleanupMergeSeen && cleanupIntfSeen && cleanupPeriphSeen &&
              cleanupFlushSeen && cleanupStartAfterFlush && cleanupFlushMask == kCleanupFlush);
        CHECK(reg[SHENG_DPU_CTL1 + 0x014u] == 0xf0000000u && !reg[SHENG_DPU_CTL1 + 0x0f4u] &&
              !reg[SHENG_DPU_CTL1 + 0x134u] && reg[SHENG_DPU_INTF0 + 0x25cu] == 0x000f000fu);
        if (latchStopped) CHECK(!live.merge && !live.lm4 && !live.lm5 && !live.lm5Split && !live.lm5Out);
        // Stop with INTF_0 already disabled must finish immediately, clear mixer state, and sequence CTL_START after CTL_FLUSH.
        start(single);
        reg[SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN] = 0u;
        timing = false;
        resetCleanupTrace();
        const auto stoppedBefore = nowMs;
        CHECK(sheng_dp_dpu_stop() && nowMs == stoppedBefore && !reserved && !st.dpuActiveFlag);
        CHECK(cleanupResetSeen && cleanupMergeSeen && cleanupIntfSeen && cleanupPeriphSeen &&
              cleanupFlushSeen && cleanupStartAfterFlush && cleanupFlushMask == kCleanupFlush);
        if (latchStopped) CHECK(!live.merge && !live.lm4 && !live.lm5 && !live.lm5Split && !live.lm5Out);
        // Delayed and stuck CTL_SW_RESET must retain ownership and avoid reissuing reset across retries.
        start(single);
        ctlResetStuck = true;
        const auto stuckResets = ctlSwResets;
        resetCleanupTrace();
        CHECK(!sheng_dp_dpu_stop() && st.dpuStopping && st.dpuDetachLatched && st.dpuCtlResetPending && reserved && st.dpuActiveFlag);
        CHECK(ctlSwResets == stuckResets + 1);
        CHECK(!sheng_dp_dpu_stop() && ctlSwResets == stuckResets + 1 && reserved && st.dpuActiveFlag);
        ctlResetStuck = false;
        ctlResetDelay = 3;
        CHECK(sheng_dp_dpu_stop() && ctlSwResets == stuckResets + 1 && !st.dpuCtlResetPending &&
              cleanupResetSeen && cleanupMergeSeen && cleanupIntfSeen && cleanupPeriphSeen &&
              cleanupFlushSeen && cleanupStartAfterFlush && cleanupFlushMask == kCleanupFlush &&
              !reserved && !st.dpuActiveFlag && !st.dpuStopping);
        // Pending detach recovers if INTF_0 becomes disabled externally between retries.
        st.snap.trained = 1;
        start(dual);
        flushDelay = 100;
        CHECK(!sheng_dp_dpu_stop() && st.dpuStopping && !st.dpuDetachLatched && reserved && st.dpuActiveFlag);
        reg[SHENG_DPU_INTF0 + SHENG_DISP_INTF_TIMING_EN] = 0u;
        timing = false;
        resetCleanupTrace();
        CHECK(sheng_dp_dpu_stop() && cleanupResetSeen && cleanupMergeSeen && cleanupIntfSeen && cleanupPeriphSeen &&
              cleanupFlushSeen && cleanupStartAfterFlush && cleanupFlushMask == kCleanupFlush &&
              !reserved && !st.dpuActiveFlag);
        if (latchStopped) CHECK(!live.merge && !live.lm4 && !live.lm5 && !live.lm5Split && !live.lm5Out);
        flushDelay = 0;
        st.snap.trained = 1;
        // The same without a stop in between, as with a resolution change or merged plug events.
        start(dual); start(single); start(dual); start(dual); start(single);
        fetchStuck = true;
        CHECK(!sheng_dp_dpu_stop() && st.dpuActive && st.dpuActiveFlag && reserved);
        CHECK(!dpDpuFlipLocked(&st, 0, 0, 0, 0, true, nullptr));
        fetchStuck = false;
        activeDelay = 300;
        CHECK(!teardownDpLocked(&st, false, false, false));
        CHECK(!sheng_dp_dpu_start(&dual, 0, 0, true));
        CHECK(st.dpuStopping && st.dpuActiveFlag && reserved && st.linkClkOn && st.pixelClkOn);
        activeDelay = 0;
        CHECK(sheng_dp_dpu_stop() && !reserved && !st.dpuActiveFlag && !st.dpuStopping);
        CHECK(dpQuiesceLinkLocked(&st, true));
    }

    // Sleep must not take the USB 3 lanes away from a dock that uses them; with all four lanes on DisplayPort there are none to keep.
    for (const uint8_t mux : {SHENG_DP_MUX_USB3_DP, SHENG_DP_MUX_DP4LN}) {
        ShengDpState st = {};
        st.lock = &lock; st.dispCc.va = kCc; st.mdss.va = kMdss; st.dpMmio.va = kDp; st.qmpPhy.va = 0x40000000; st.phyAuxReady = true; st.alt.mux_ctrl = mux;
        gDp = &st; retimer.clear();
        sheng_dp_sleep_quiesce();
        CHECK(st.systemSleeping && retimer.size() == 1);
        CHECK(retimer[0] == (mux == SHENG_DP_MUX_USB3_DP ? SHENG_PS5169_USB : SHENG_PS5169_SAFE));
        // P2: waking with no DP monitor/altmode must NOT arm wakePending (or ever call standby wait_awake).
        sheng_dp_sleep_wake();
        CHECK(!st.systemSleeping && !st.wakePending);
    }
    // P2/M5: waking WITH an active DP altmode + HPD checks/requests shared ext clock (never calls wait_awake which clears internal panel wantOff).
    {
        ShengDpState st = {};
        st.lock = &lock; st.systemSleeping = true; st.snap.alt_valid = 1u;
        st.alt.svid = SHENG_DP_SVID; st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN; st.alt.hpd_state = 1u;
        gDp = &st;
        standbyWaitAwakeCalls = 0u; standbyMmioReadyCalls = 0u;
        standbyExtClockReadyCalls = 0u; standbyExtClockReqCalls = 0u;
        standbyMmioReadyVal = false; standbyExtClockReadyVal = true; standbyExtClockReqVal = true;
        sheng_dp_sleep_wake();
        CHECK(!st.systemSleeping && st.wakePending && st.dirty);
        CHECK(standbyWaitAwakeCalls == 0u);
        standbyMmioReadyVal = true;
    }
    // m3: waking with stale historical alt_valid (HPD=0 or USB-only mux) must NOT arm wakePending or request shared clocks.
    {
        ShengDpState st = {};
        st.lock = &lock; st.systemSleeping = true; st.snap.alt_valid = 1u;
        st.alt.svid = SHENG_DP_SVID; st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN; st.alt.hpd_state = 0u;
        gDp = &st;
        sheng_dp_sleep_wake();
        CHECK(!st.systemSleeping && !st.wakePending && !st.dirty);
        st.systemSleeping = true;
        st.alt.mux_ctrl = SHENG_DP_MUX_USB3_ONLY; st.alt.hpd_state = 1u;
        sheng_dp_sleep_wake();
        CHECK(!st.systemSleeping && !st.wakePending && !st.dirty);
    }
    // B1-B: failed clock shutdown after successful DPU stop (dpuActiveFlag==0) MUST leave sheng_dp_sleep_quiesce_failed()==true
    // until teardown/recovery drains cleanly.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        st.snap.trained = 1u;
        st.phyAuxReady = true;
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        CHECK(dpDpuStartLocked(&st, st.snap.edid.modes[0], 0x18000000u, 1920u * 4u, false));
        vsync();
        CHECK(sheng_dp_dpu_is_active() && st.pixelClkOn && st.linkClkOn);
        offFails = true; // pixel clock branch refuses to turn off AFTER dpDpuStopLocked succeeds
        sheng_dp_sleep_quiesce();
        CHECK(st.systemSleeping && !st.dpuActive && !st.dpuActiveFlag && !sheng_dp_dpu_is_active());
        CHECK(st.pixelClkOn && st.pixelClkOffPending && st.quiescePending);
        CHECK(sheng_dp_sleep_quiesce_failed());
        offFails = false;
        st.systemSleeping = false;
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
        CHECK(!st.quiescePending && !st.pixelClkOn && !st.linkClkOn && !st.phyPowered);
        CHECK(!sheng_dp_sleep_quiesce_failed());
    }
    // B1-B (AUX): stuck AUX disable after DPU/pixel/link stop AND timed-out AUX enable MUST keep auxClkOn=true
    // and sheng_dp_sleep_quiesce_failed()==true until verified CLK_OFF completes.
    {
        // 1. Stuck AUX disable after DPU/pixel/link stop.
        ShengDpState st = {};
        setupSink(st, lock);
        st.snap.trained = 1u;
        CHECK(dispccEnableAuxClk(&st) && st.auxClkOn);
        st.phyAuxReady = true;
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        CHECK(dpDpuStartLocked(&st, st.snap.edid.modes[0], 0x18000000u, 1920u * 4u, false));
        vsync();
        auxBranch.stallOff = true;
        sheng_dp_sleep_quiesce();
        CHECK(st.systemSleeping && !st.dpuActive && !sheng_dp_dpu_is_active());
        CHECK(!st.pixelClkOn && !st.linkClkOn && !st.phyPowered && st.auxClkOn && st.quiescePending);
        CHECK(sheng_dp_sleep_quiesce_failed());
        auxBranch.stallOff = false;
        st.systemSleeping = false;
        workerPass();
        CHECK(!st.auxClkOn && !st.quiescePending && !sheng_dp_sleep_quiesce_failed());

        // 2. Timed-out AUX enable retains auxClkOn ownership until verified disable.
        st = {};
        setupSink(st, lock);
        auxBranch.stallOn = true;
        auxBranch.stallOff = true;
        CHECK(!dispccEnableAuxClk(&st) && st.auxClkOn);
        sheng_dp_sleep_quiesce();
        CHECK(st.auxClkOn && st.quiescePending && sheng_dp_sleep_quiesce_failed());
        auxBranch.stallOn = false;
        auxBranch.stallOff = false;
        st.systemSleeping = false;
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
        CHECK(!st.auxClkOn && !st.quiescePending && !sheng_dp_sleep_quiesce_failed());
    }
    // m3: disconnect while active link/PHY-PLL cleanup is still owned defers cancellation until worker teardown drops demand to zero.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        st.phyAuxReady = true;
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        st.extClockDemanded = true;
        standbyExtClockCancelCalls = 0u;
        lastExtClockCancelGen = 0u;
        // Deliver USB-only disconnect while link/PHY-PLL are still owned -> no premature cancel yet.
        uint8_t usbOnly[21]{};
        sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
        sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        CHECK(standbyExtClockCancelCalls == 0u && st.dirty && st.extClockDemanded);
        // Worker tears down link/PLL + PHY + AUX and detects zero-demand transition -> cancels with strictly newer extClockDemandGen.
        workerPass();
        CHECK(!st.linkClkOn && !st.phyPowered && !st.phyAuxReady && !st.auxClkOn && !st.extClockDemanded);
        CHECK(standbyExtClockCancelCalls == 1u && lastExtClockCancelGen == st.extClockDemandGen &&
              lastExtClockCancelGen > lastExtClockReqGen);
    }
    // R12-M1: unavailable standby clocks (standbyExtClockReqVal=false) MUST NOT block AUX-only USB-only teardown
    // across successive worker passes (including transient AUX disable stall); HW ownership stays true until
    // verified AUX CLK_OFF and USB retimer routing is restored, followed by a newer cancellation.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        st.phyAuxReady = true;
        st.extClockDemanded = true;
        st.wakePending = true;
        retimer.clear();
        standbyExtClockReadyVal = false;
        standbyExtClockReqVal = false;
        standbyExtClockReqCalls = 0u;
        standbyExtClockCancelCalls = 0u;
        lastExtClockCancelGen = 0u;
        uint8_t usbOnly[21]{};
        sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
        sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        CHECK(standbyExtClockReqCalls == 0u && !st.wakePending && st.dirty && sheng_dp_hw_owned());
        const uint64_t cancelAtNotify = lastExtClockCancelGen;
        CHECK(standbyExtClockCancelCalls == 1u && cancelAtNotify > 0u);
        // First pass: transient AUX disable stall retains HW ownership without blocking on standby clocks.
        auxBranch.stallOff = true;
        st.wakePending = true; // even a re-armed wakePending must not block AUX-only teardown
        workerPass();
        const uint64_t cancelAfterStall = lastExtClockCancelGen;
        CHECK(standbyExtClockReqCalls == 0u && st.auxClkOn && st.quiescePending && st.usbMuxTeardownPending &&
              st.dirty && sheng_dp_hw_owned() && cancelAfterStall > cancelAtNotify);
        // Second pass: AUX disable succeeds -> AUX released (CLK_OFF=1), usbMuxTeardownPending cleared,
        // USB3 retimer restored, and strictly newer cancel published after teardown completion.
        auxBranch.stallOff = false;
        workerPass();
        CHECK(standbyExtClockReqCalls == 0u && !st.auxClkOn && !st.phyAuxReady && !st.quiescePending &&
              !st.usbMuxTeardownPending && (auxBranch.value & (1u << 31)) != 0u);
        CHECK(!sheng_dp_hw_owned() && !retimer.empty() && retimer.back() == SHENG_PS5169_USB);
        CHECK(lastExtClockCancelGen > cancelAfterStall && lastExtClockCancelGen == st.extClockDemandGen);
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
    }
    // R12-m1: steady-state HPD-low AUX retention on an attached USB3_DP dock MUST release shared standby
    // clock demand (while preserving dpHwPoweredLocked()/gDpHwOwned), and duplicate HPD-low notifications
    // must NOT ungate sleeping panel shared clocks (even after worker execution).
    {
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_USB3_DP;
        st.alt.hpd_state = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, false, false));
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        st.extClockDemanded = true;
        standbyExtClockReqCalls = 0u;
        standbyExtClockCancelCalls = 0u;
        lastExtClockCancelGen = 0u;
        // Monitor unplugged from USB3_DP dock (HPD drops at byte 20 while USB3_DP mux at byte 14 stays active).
        uint8_t hpdLow[21]{};
        sheng_dp_put32(hpdLow, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(hpdLow + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        hpdLow[14] = SHENG_DP_MUX_USB3_DP;
        hpdLow[20] = 0u; // hpd_state = 0
        sheng_dp_altmode_receive(hpdLow, sizeof(hpdLow), nullptr);
        workerPass();
        // Link/PLL quiesced, AUX intentionally retained (gDpHwOwned==1), shared standby clock cancelled!
        CHECK(!st.linkClkOn && !st.phyPowered && st.phyAuxReady && st.phyAuxRoutingValid &&
              !st.phyAuxFourLane && !st.phyAuxReverse && st.auxClkOn && sheng_dp_hw_owned());
        CHECK(!st.extClockDemanded && standbyExtClockCancelCalls >= 1u);
        const unsigned reqBeforeDup = standbyExtClockReqCalls;
        const uint64_t cancelBeforeDup = lastExtClockCancelGen;
        const unsigned discBeforeDup = discoveries;
        // Duplicate HPD-low notification + worker pass with matching retained AUX MUST NOT request shared clocks
        // or rerun discovery.
        sheng_dp_altmode_receive(hpdLow, sizeof(hpdLow), nullptr);
        workerPass();
        CHECK(standbyExtClockReqCalls == reqBeforeDup && discoveries == discBeforeDup &&
              !st.extClockDemanded && !st.wakePending);
        CHECK(lastExtClockCancelGen > cancelBeforeDup && st.phyAuxReady && st.auxClkOn && sheng_dp_hw_owned());
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R13-M1: DP4 -> stalled link-clock USB-only detach -> reconnect (USB3_DP HPD-low, reversed orientation
    // HPD-low, or HPD-high) MUST invalidate keepValid on disconnect, reject the stale DP4 HPD-low retention
    // shortcut, reprogram QMP for the new lane count/orientation, and clear usbMuxTeardownPending.
    for (unsigned modeCase = 0u; modeCase < 3u; ++modeCase) {
        // 0 = USB3_DP HPD-low normal; 1 = DP4 HPD-low reversed; 2 = USB3_DP HPD-high normal
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false)); // DP4, normal
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        st.keepValid = true;
        // USB-only detach stalls on link-clock disable -> usbMuxTeardownPending=true, phyAuxReady=true, keepValid=false.
        uint8_t usbOnly[21]{};
        sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
        linkBranch.stallOff = true;
        sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        CHECK(!st.keepValid);
        workerPass();
        CHECK(st.usbMuxTeardownPending && st.phyAuxReady && st.phyAuxFourLane && !st.phyAuxReverse);
        // New attachment arrives while link clock stall clears.
        linkBranch.stallOff = false;
        qmpCalls.clear();
        const unsigned discBefore = discoveries;
        uint8_t nextAttach[21]{};
        sheng_dp_put32(nextAttach, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(nextAttach + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        nextAttach[13] = (modeCase == 1u) ? SHENG_DP_ORI_REVERSE : SHENG_DP_ORI_NORMAL;
        nextAttach[14] = (modeCase == 1u) ? SHENG_DP_MUX_DP4LN : SHENG_DP_MUX_USB3_DP;
        nextAttach[20] = (modeCase == 2u) ? (1u << 6) : 0u; // bit 6 = hpd_state
        sheng_dp_altmode_receive(nextAttach, sizeof(nextAttach), nullptr);
        workerPass();
        const bool wantFour = (modeCase == 1u);
        const bool wantRev = (modeCase == 1u);
        CHECK(discoveries == discBefore + 1u);
        CHECK(!st.usbMuxTeardownPending && st.phyAuxReady && st.phyAuxRoutingValid);
        CHECK(st.phyAuxFourLane == wantFour && st.phyAuxReverse == wantRev && !st.keepValid);
        CHECK(!qmpCalls.empty() && qmpCalls.back().dp &&
              qmpCalls.back().fourLane == wantFour && qmpCalls.back().reverse == wantRev);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R14-M1: failed reconnect/routing init (pre-QMP PS5169 failure, QMP failure, or post-QMP GCC AUX clock
    // failure) across ALL THREE reconnect cases MUST invalidate phyAuxRoutingValid BEFORE mux/QMP writes,
    // retain gDpHwOwned, schedule bounded attachment-scoped retry EVEN WITH HPD LOW, block stale-routing
    // HPD-low shortcuts, and recover autonomously on the next pass without another altmode notification.
    for (unsigned modeCase = 0u; modeCase < 3u; ++modeCase) {
        // 0 = USB3_DP HPD-low normal; 1 = DP4 HPD-low reversed; 2 = USB3_DP HPD-high normal
        const bool wantFour = (modeCase == 1u);
        const bool wantRev = (modeCase == 1u);
        const bool wantHpd = (modeCase == 2u);
        for (unsigned failKind = 0u; failKind < 3u; ++failKind) {
            // 0 = pre-QMP ps5169Fail, 1 = qmpFail, 2 = post-QMP gccAuxFail
            ShengDpState st = {};
            setupSink(st, lock);
            st.alt.svid = SHENG_DP_SVID;
            st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
            st.alt.orientation = SHENG_DP_ORI_NORMAL;
            st.alt.hpd_state = 1u;
            CHECK(dispccEnableAuxClk(&st));
            CHECK(phyAuxInit(&st, true, false)); // old DP4 normal routing cached
            st.phyPowered = true;
            CHECK(dispccEnableLinkClks(&st));
            // Stall USB-only detach -> usbMuxTeardownPending=true, phyAuxReady=true.
            uint8_t usbOnly[21]{};
            sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
            linkBranch.stallOff = true;
            sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
            workerPass();
            CHECK(st.usbMuxTeardownPending && st.phyAuxReady && st.phyAuxRoutingValid);
            // Reconnect arrives while link stall clears, but mux/QMP/GCC init fails transiently.
            linkBranch.stallOff = false;
            ps5169Fail = (failKind == 0u);
            qmpFail = (failKind == 1u);
            gccAuxFail = (failKind == 2u);
            uint8_t nextAttach[21]{};
            sheng_dp_put32(nextAttach, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(nextAttach + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            nextAttach[13] = wantRev ? SHENG_DP_ORI_REVERSE : SHENG_DP_ORI_NORMAL;
            nextAttach[14] = wantFour ? SHENG_DP_MUX_DP4LN : SHENG_DP_MUX_USB3_DP;
            nextAttach[20] = wantHpd ? (1u << 6) : 0u;
            sheng_dp_altmode_receive(nextAttach, sizeof(nextAttach), nullptr);
            workerPass();
            // Routing validity invalidated, HW ownership kept, bounded retry queued regardless of HPD!
            CHECK(!st.phyAuxRoutingValid && sheng_dp_hw_owned() && st.dirty && st.startRetries == 1u);
            // Clear transient fault -> autonomous recovery on next pass WITHOUT any new notification!
            ps5169Fail = qmpFail = gccAuxFail = false;
            retimer.clear();
            retimerRev.clear();
            qmpCalls.clear();
            workerPass();
            CHECK(!st.usbMuxTeardownPending && st.phyAuxReady && st.phyAuxRoutingValid);
            CHECK(st.phyAuxFourLane == wantFour && st.phyAuxReverse == wantRev && !st.dirty);
            if (!wantHpd) CHECK(st.startRetries == 0u);
            CHECK(!retimer.empty() && retimer.back() == (wantFour ? SHENG_PS5169_DP4 : SHENG_PS5169_USB_DP2) &&
                  retimerRev.back() == wantRev);
            CHECK(!qmpCalls.empty() && qmpCalls.back().dp &&
                  qmpCalls.back().fourLane == wantFour && qmpCalls.back().reverse == wantRev);
            IOLockLock(&lock);
            CHECK(teardownDpLocked(&st, false, false, false));
            IOLockUnlock(&lock);
        }
    }
    // R14-M1 (no pending teardown): active routing change failing midway (pre-QMP or QMP) must invalidate
    // old cached routing so a subsequent HPD-low event matching the OLD DP4 routing cannot take the shortcut.
    for (unsigned noTdFail = 0u; noTdFail < 2u; ++noTdFail) {
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false)); // DP4 normal cached
        ps5169Fail = (noTdFail == 0u);
        qmpFail = (noTdFail == 1u);
        uint8_t usb2Low[21]{};
        sheng_dp_put32(usb2Low, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usb2Low + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usb2Low[13] = SHENG_DP_ORI_NORMAL;
        usb2Low[14] = SHENG_DP_MUX_USB3_DP;
        usb2Low[20] = 0u;
        sheng_dp_altmode_receive(usb2Low, sizeof(usb2Low), nullptr);
        workerPass();
        CHECK(!st.phyAuxRoutingValid);
        // Now an HPD-low matching the OLD DP4 normal arrives: must run discovery, NOT skip it!
        ps5169Fail = qmpFail = false;
        const unsigned discBefore = discoveries;
        uint8_t dp4Low[21]{};
        sheng_dp_put32(dp4Low, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(dp4Low + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        dp4Low[13] = SHENG_DP_ORI_NORMAL;
        dp4Low[14] = SHENG_DP_MUX_DP4LN;
        dp4Low[20] = 0u;
        sheng_dp_altmode_receive(dp4Low, sizeof(dp4Low), nullptr);
        workerPass();
        CHECK(discoveries == discBefore + 1u && st.phyAuxRoutingValid && st.phyAuxFourLane);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R14-M1 (persistent-failure retry exhaustion): across all 3 fault points (PS5169, QMP, GCC AUX)
    // and both USB3_DP (HPD-low/high) and DP4 reversed, exhausting retries schedules full generation-
    // checked teardown using current USB/SAFE & orientation, cleanly shuts down AUX/PHY on the
    // subsequent idle poll (including after an AUX CLK_OFF stall), restores mux, releases shared clock
    // demand, and drops gDpHwOwned to 0.
    for (unsigned modeCase = 0u; modeCase < 3u; ++modeCase) {
        const bool wantFour = (modeCase == 1u);
        const bool wantRev = (modeCase == 1u);
        const bool wantHpd = (modeCase == 2u);
        for (unsigned failKind = 0u; failKind < 3u; ++failKind) {
            ShengDpState st = {};
            setupSink(st, lock);
            st.alt.svid = SHENG_DP_SVID;
            st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
            st.alt.orientation = SHENG_DP_ORI_NORMAL;
            st.alt.hpd_state = 1u;
            CHECK(dispccEnableAuxClk(&st));
            CHECK(phyAuxInit(&st, true, false));
            st.phyPowered = true;
            CHECK(dispccEnableLinkClks(&st));
            uint8_t usbOnly[21]{};
            sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
            linkBranch.stallOff = true;
            sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
            workerPass();
            CHECK(st.usbMuxTeardownPending && st.phyAuxReady && st.phyAuxRoutingValid);
            linkBranch.stallOff = false;
            ps5169Fail = (failKind == 0u);
            qmpFail = (failKind == 1u);
            gccAuxFail = (failKind == 2u);
            uint8_t nextAttach[21]{};
            sheng_dp_put32(nextAttach, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(nextAttach + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            nextAttach[13] = wantRev ? SHENG_DP_ORI_REVERSE : SHENG_DP_ORI_NORMAL;
            nextAttach[14] = wantFour ? SHENG_DP_MUX_DP4LN : SHENG_DP_MUX_USB3_DP;
            nextAttach[20] = wantHpd ? (1u << 6) : 0u;
            sheng_dp_altmode_receive(nextAttach, sizeof(nextAttach), nullptr);
            // Exhaust initial attempt + all 3 bounded retries while fault stays active.
            for (unsigned attempt = 0u; attempt <= ShengDpState::kMaxStartRetries; ++attempt) {
                workerPass();
            }
            CHECK(!st.dirty && st.startRetries == ShengDpState::kMaxStartRetries);
            CHECK(st.routingExhausted && st.routingExhaustedGen == st.attachGen && !st.wakePending);
            CHECK(st.pmTeardownPending && st.usbMuxTeardownPending && st.quiescePending && sheng_dp_hw_owned());
            CHECK(st.pmTeardownUsbOnly == !wantFour && st.pmTeardownReverse == wantRev && st.pmTeardownGen == st.attachGen);
            // R14-M1: duplicate HPD-high BEFORE idle cleanup with standby clocks unavailable MUST NOT
            // request shared clocks or set wakePending (cannot trap idle cleanup in 50ms wait loop).
            if (wantHpd) {
                standbyExtClockReqVal = false;
                const unsigned reqBeforeDup = standbyExtClockReqCalls;
                sheng_dp_altmode_receive(nextAttach, sizeof(nextAttach), nullptr);
                CHECK(standbyExtClockReqCalls == reqBeforeDup && !st.wakePending && !st.extClockDemanded && !st.dirty);
            }
            // Stall AUX CLK_OFF on first idle poll -> retains gDpHwOwned==1 and pmTeardownPending!
            auxBranch.stallOff = true;
            workerPass();
            CHECK(st.pmTeardownPending && st.usbMuxTeardownPending && st.auxClkOn && sheng_dp_hw_owned());
            // Clear AUX stall -> next idle poll completes full verified teardown even with fault still active
            // and even while standbyExtClockReqVal==false!
            auxBranch.stallOff = false;
            const auto offBefore = fullPowerOffs;
            const uint64_t genBefore = st.extClockDemandGen;
            retimer.clear();
            retimerRev.clear();
            qmpCalls.clear();
            workerPass();
            CHECK(fullPowerOffs == offBefore + 1u);
            CHECK(!st.phyAuxReady && !st.phyAuxRoutingValid && !st.auxClkOn && !st.quiescePending);
            CHECK(!st.usbMuxTeardownPending && !st.pmTeardownPending && !st.extClockDemanded && !st.dpActiveFlag);
            CHECK(!sheng_dp_hw_owned() && lastExtClockCancelGen > genBefore);
            CHECK(!retimer.empty() && retimer.back() == (wantFour ? SHENG_PS5169_SAFE : SHENG_PS5169_USB) &&
                  retimerRev.back() == wantRev);
            CHECK(!qmpCalls.empty() && !qmpCalls.back().dp && qmpCalls.back().reverse == wantRev);
            // R14-M1: duplicate HPD-high AFTER cleanup with standby clocks unavailable MUST NOT re-demand
            // shared standby clocks or set wakePending/dirty.
            if (wantHpd) {
                const unsigned reqAfter = standbyExtClockReqCalls;
                sheng_dp_altmode_receive(nextAttach, sizeof(nextAttach), nullptr);
                CHECK(standbyExtClockReqCalls == reqAfter && !st.wakePending && !st.extClockDemanded && !st.dirty);
            }
            // Extra idle poll remains quiet with zero HW owned.
            const auto offAfter = fullPowerOffs;
            workerPass();
            CHECK(fullPowerOffs == offAfter && !sheng_dp_hw_owned() && !st.extClockDemanded && !st.wakePending);
            // Manual reprobe clears routingExhausted and re-arms wakePending for HPD-high recovery.
            standbyExtClockReqVal = true;
            if (wantHpd) {
                CHECK(sheng_dp_control(1, 1) == 0);
                CHECK(!st.routingExhausted && st.reprobeReq && st.wakePending);
            }
            ps5169Fail = qmpFail = gccAuxFail = false;
        }
    }
    // R14-M1 (reprobe & HPD-high PM-wake while AUX cleanup is pending + standbyExtClockReqVal==false):
    // Pending AUX teardown MUST execute BEFORE the 50 ms wakePending loop, publish a strictly newer
    // cancel gen, restore USB mux & drop gDpHwOwned==0, preserve reprobe/dirty recovery, and then
    // complete recovery once standby clocks become available.
    for (unsigned revMode = 0u; revMode < 2u; ++revMode) {
        // 0 = control(1,1) reprobe after exhausted AUX stall; 1 = HPD-high PM wake after failed PM AUX stall
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_USB3_DP;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, false, false));
        if (revMode == 0u) {
            qmpFail = true;
            uint8_t pkt[21]{};
            sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            pkt[13] = SHENG_DP_ORI_REVERSE;
            pkt[14] = SHENG_DP_MUX_USB3_DP;
            pkt[20] = 1u << 6;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            for (unsigned a = 0u; a <= ShengDpState::kMaxStartRetries; ++a) workerPass();
            CHECK(st.routingExhausted && st.pmTeardownPending && st.auxClkOn);
            auxBranch.stallOff = true;
            workerPass();
            CHECK(st.pmTeardownPending && st.auxClkOn && sheng_dp_hw_owned());
            // Fault clears, control(1,1) arrives while standby clocks are unavailable!
            qmpFail = false;
            auxBranch.stallOff = false;
            standbyExtClockReqVal = false;
            CHECK(sheng_dp_control(1, 1) == 0);
            CHECK(!st.routingExhausted && st.reprobeReq && st.wakePending);
        } else {
            auxBranch.stallOff = true;
            sheng_dp_sleep_quiesce();
            CHECK(st.systemSleeping && st.pmTeardownPending && st.auxClkOn && sheng_dp_hw_owned());
            auxBranch.stallOff = false;
            standbyExtClockReqVal = false;
            sheng_dp_sleep_wake();
            CHECK(!st.systemSleeping && st.dirty && st.wakePending && st.pmTeardownPending);
        }
        // Pass 1 (standby clocks STILL unavailable): pending AUX cleanup runs FIRST before wakePending!
        const uint64_t genBeforeCleanup = st.extClockDemandGen;
        const auto offBeforeCleanup = fullPowerOffs;
        retimer.clear();
        workerPass();
        CHECK(fullPowerOffs == offBeforeCleanup + 1u);
        CHECK(!st.pmTeardownPending && !st.usbMuxTeardownPending && !st.auxClkOn && !st.phyAuxReady);
        CHECK(!sheng_dp_hw_owned() && !st.extClockDemanded && lastExtClockCancelGen > genBeforeCleanup);
        CHECK(!retimer.empty() && retimer.back() == SHENG_PS5169_USB);
        // Recovery intent is preserved with wakePending re-armed!
        CHECK(st.wakePending && (revMode == 0u ? st.reprobeReq : st.dirty));
        // While standby clocks remain unavailable, wakePending waits cleanly with zero HW owned.
        workerPass();
        CHECK(st.wakePending && !sheng_dp_hw_owned() && (revMode == 0u ? st.reprobeReq : st.dirty));
        // Now standby clocks become available -> wakePending completes (IOSleep(150)), then recovery runs!
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(st.phyAuxReady && st.phyAuxRoutingValid && st.appliedActive && st.snap.trained);
        CHECK(!st.reprobeReq && !st.dirty && !st.wakePending);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R14-M1 (failed PM AUX shutdown + queued control(1,3) across sleep_wake, AND control(1,3)
    // arriving during an unlocked failing dpRequestExtClockGen(), both with standbyExtClockReqVal=false):
    // Pending current-gen explicit off MUST suppress HPD-derived clock demand so worker never traps
    // in the 50 ms clock loop, immediately completes AUX/PHY/mux teardown, sets explicitOff, and drops gDpHwOwned==0.
    for (unsigned offCase = 0u; offCase < 2u; ++offCase) {
        // 0 = failed PM AUX + queued control(1,3) -> sleep_wake; 1 = control(1,3) inside failing dpRequestExtClockGen
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_USB3_DP;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, false, false));
        if (offCase == 0u) {
            CHECK(sheng_dp_control(1, 3) == 0);
            auxBranch.stallOff = true;
            sheng_dp_sleep_quiesce();
            CHECK(st.systemSleeping && st.pmTeardownPending && st.teardownReq && st.auxClkOn && sheng_dp_hw_owned());
            auxBranch.stallOff = false;
            standbyExtClockReqVal = false;
            sheng_dp_sleep_wake();
            // Pending current-gen control(1,3) suppresses HPD-derived wakePending!
            CHECK(!st.systemSleeping && !st.wakePending && !st.dirty && st.teardownReq);
            const uint64_t genBefore = st.extClockDemandGen;
            workerPass();
            CHECK(st.explicitOff && st.explicitOffGen == st.attachGen);
            CHECK(!st.pmTeardownPending && !st.usbMuxTeardownPending && !st.teardownReq && !st.auxClkOn);
            CHECK(!sheng_dp_hw_owned() && !st.extClockDemanded && !st.wakePending && lastExtClockCancelGen > genBefore);
        } else {
            st.wakePending = true;
            standbyExtClockReqVal = false;
            bool injected = false;
            onExtClockReq = [&] {
                if (!injected) {
                    injected = true;
                    CHECK(sheng_dp_control(1, 3) == 0);
                }
            };
            const uint64_t genBefore = st.extClockDemandGen;
            workerPass();
            onExtClockReq = nullptr;
            // Control 3 inside failing dpRequestExtClockGen prevented wakePending re-arm and completed teardown!
            CHECK(injected && st.explicitOff && st.explicitOffGen == st.attachGen);
            CHECK(!st.wakePending && !st.extClockDemanded && !st.teardownReq && !st.auxClkOn);
            CHECK(!sheng_dp_hw_owned() && lastExtClockCancelGen > genBefore);
        }
        standbyExtClockReqVal = true;
    }
    // R17-m2: coalesced control(1,1) -> control(1,3) after exhausted HPD-high cleanup MUST retire
    // HPD-derived shared-clock demand (explicitOff), survive a same-attachment duplicate alt_count
    // arriving DURING the unlocked explicit-off callback, AND ignore a subsequent duplicate HPD-high
    // across an additional worker pass (!dirty, 0 discovery/train, retained explicitOff, gDpHwOwned==0).
    {
        ShengDpState st = {};
        setupSink(st, lock);
        qmpFail = true;
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        for (unsigned a = 0u; a <= ShengDpState::kMaxStartRetries; ++a) workerPass();
        workerPass(); // finish exhausted cleanup
        CHECK(st.routingExhausted && !st.pmTeardownPending && !st.extClockDemanded && !sheng_dp_hw_owned());
        qmpFail = false;
        // Inject an identical duplicate HPD-high DURING the unlocked explicit-off disconnect callback!
        st.hotplugReported = true;
        bool dupDuringOff = false;
        struct DupOffCtx { bool *flag; const uint8_t *pkt; size_t len; } dctx{&dupDuringOff, pkt, sizeof(pkt)};
        st.hotplugCtx = &dctx;
        st.hotplugCb = [](bool conn, void *ctx, uint64_t) {
            auto *h = static_cast<DupOffCtx *>(ctx);
            if (!conn && !*h->flag) {
                *h->flag = true;
                sheng_dp_altmode_receive(h->pkt, static_cast<uint32_t>(h->len), nullptr);
            }
        };
        CHECK(sheng_dp_control(1, 1) == 0);
        CHECK(!st.routingExhausted && st.reprobeReq && st.wakePending);
        st.extClockDemanded = true;
        CHECK(sheng_dp_control(1, 3) == 0);
        const uint64_t genBeforeOff = st.extClockDemandGen;
        workerPass();
        st.hotplugCb = nullptr;
        st.hotplugCtx = nullptr;
        CHECK(dupDuringOff && st.explicitOff && st.explicitOffGen == st.attachGen);
        CHECK(!st.dirty && !st.extClockDemanded && !st.wakePending && !st.reprobeReq && !st.teardownReq);
        CHECK(!sheng_dp_hw_owned() && lastExtClockCancelGen > genBeforeOff);
        // Subsequent duplicate HPD-high + extra worker pass MUST keep !dirty, retained explicitOff, 0 discovery/train!
        const unsigned reqBeforeDup = standbyExtClockReqCalls;
        const unsigned discBeforeDup = discoveries;
        const auto trainsBeforeDup = trains.size();
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        CHECK(!st.dirty && standbyExtClockReqCalls == reqBeforeDup && !st.extClockDemanded && !st.wakePending);
        workerPass();
        CHECK(st.explicitOff && !st.dirty && discoveries == discBeforeDup && trains.size() == trainsBeforeDup);
        CHECK(!sheng_dp_hw_owned() && !st.extClockDemanded && !st.wakePending);
    }
    // R18-m1: coalesced control(1,4) (TPG-on) -> control(1,5) (TPG-off) on BOTH routing-exhausted AND
    // explicitly off HPD-high attachments (both pre-wakePending AND after wakePending sets extClockDemanded)
    // MUST restore the original inactive state, clear wakePending, and retire shared-clock demand.
    for (unsigned mode = 0u; mode < 4u; ++mode) {
        // 0 = exhausted pre-wake; 1 = exhausted post-wake; 2 = explicitOff pre-wake; 3 = explicitOff post-wake
        const bool fromExplicitOff = (mode >= 2u);
        const bool afterWake = (mode & 1u) != 0u;
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        if (!fromExplicitOff) {
            qmpFail = true;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            for (unsigned a = 0u; a <= ShengDpState::kMaxStartRetries; ++a) workerPass();
            workerPass();
            qmpFail = false;
            CHECK(st.routingExhausted && st.startRetries == ShengDpState::kMaxStartRetries && !st.extClockDemanded);
        } else {
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            CHECK(sheng_dp_control(1, 3) == 0);
            workerPass();
            CHECK(st.explicitOff && !st.extClockDemanded);
        }
        const unsigned reqBefore = standbyExtClockReqCalls;
        CHECK(sheng_dp_control(1, 4) == 0);
        CHECK(!st.routingExhausted && !st.explicitOff && st.tpgOnReq && st.wakePending);
        // R19-m1: an identical non-IRQ duplicate HPD-high between control(1,4) and control(1,5) MUST
        // NOT set dirty or defeat tentative TPG restoration!
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        CHECK(!st.dirty && st.tpgOnReq && st.tpgReviveKind != ShengDpState::TpgReviveNone);
        if (afterWake) {
            workerPass(); // runs wakePending (IOSleep(150) throws Poll) -> extClockDemanded==true, tpgOnReq still pending!
            CHECK(st.extClockDemanded && st.tpgOnReq && !st.wakePending);
        }
        const uint64_t genBeforeCancel = st.extClockDemandGen;
        CHECK(sheng_dp_control(1, 5) == 0);
        CHECK(!st.tpgOnReq && !st.tpgOffReq && !st.wakePending && !st.dirty);
        if (!fromExplicitOff) {
            CHECK(st.routingExhausted && st.startRetries == ShengDpState::kMaxStartRetries);
        } else {
            CHECK(st.explicitOff);
        }
        workerPass();
        CHECK(!st.extClockDemanded && !st.wakePending && !sheng_dp_hw_owned());
        if (!afterWake) CHECK(standbyExtClockReqCalls <= reqBefore + 1u);
        else CHECK(lastExtClockCancelGen > genBeforeCancel);
    }
    // R19-m1 (duplicate non-IRQ HPD-high AFTER worker captures tpgOn + stale-snapshot requeue):
    // Marker MUST survive unlocked capture and requeueTpg(), suppressing duplicate dirty so
    // superseding control(1,5) still restores explicitOff/routingExhausted and retires clock demand!
    for (bool fromExplicitOff : {false, true}) {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        if (!fromExplicitOff) {
            qmpFail = true;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            for (unsigned a = 0u; a <= ShengDpState::kMaxStartRetries; ++a) workerPass();
            workerPass();
            qmpFail = false;
            CHECK(st.routingExhausted && !st.extClockDemanded);
        } else {
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            CHECK(sheng_dp_control(1, 3) == 0);
            workerPass();
            CHECK(st.explicitOff && !st.extClockDemanded);
        }
        CHECK(sheng_dp_control(1, 4) == 0);
        workerPass(); // completes wakePending -> extClockDemanded==true, tpgOnReq still pending
        CHECK(st.extClockDemanded && st.tpgOnReq && !st.wakePending);
        bool dupAfterCap = false;
        duringWorker = [&] {
            if (!dupAfterCap) {
                dupAfterCap = true;
                CHECK(st.tpgOnInFlight && st.tpgReviveKind != ShengDpState::TpgReviveNone);
                sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            }
        };
        workerPass(); // captures tpgOn -> duringWorker injects dup -> stale-snapshot requeues tpgOn with marker intact!
        duringWorker = nullptr;
        CHECK(dupAfterCap && !st.dirty && st.tpgOnReq && st.tpgReviveKind != ShengDpState::TpgReviveNone);
        const uint64_t genBefore5 = st.extClockDemandGen;
        CHECK(sheng_dp_control(1, 5) == 0);
        CHECK(!st.tpgOnReq && !st.tpgOffReq && !st.dirty && !st.wakePending);
        if (!fromExplicitOff) CHECK(st.routingExhausted && st.startRetries == ShengDpState::kMaxStartRetries);
        else CHECK(st.explicitOff);
        workerPass();
        CHECK(!st.extClockDemanded && !sheng_dp_hw_owned() && lastExtClockCancelGen > genBefore5);
    }
    // R18-m1 (control(1,4) arriving during unlocked in-flight explicit off -> control(1,5)):
    // Successful explicit off leaving TPG-on as sole newer activation MUST record TpgReviveExplicitOff
    // and arm wakePending, so superseding control(1,5) (both pre-wake and post-wake) restores
    // explicitOff and retires clock demand!
    for (unsigned postWake = 0u; postWake < 2u; ++postWake) {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        st.extClockDemanded = true;
        st.hotplugReported = true;
        bool injected4 = false;
        st.hotplugCtx = &injected4;
        st.hotplugCb = [](bool conn, void *ctx, uint64_t) {
            auto *f = static_cast<bool *>(ctx);
            if (!conn && !*f) {
                *f = true;
                CHECK(sheng_dp_control(1, 4) == 0);
            }
        };
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        st.hotplugCb = nullptr;
        st.hotplugCtx = nullptr;
        CHECK(injected4 && st.tpgOnReq && st.wakePending);
        CHECK(st.tpgReviveKind == ShengDpState::TpgReviveExplicitOff && st.tpgReviveGen == st.attachGen);
        if (postWake == 1u) {
            workerPass(); // wakePending runs (IOSleep(150) throws Poll) -> extClockDemanded==true!
            CHECK(st.extClockDemanded && st.tpgOnReq && !st.wakePending);
        }
        const unsigned reqBefore5 = standbyExtClockReqCalls;
        const uint64_t genBefore5 = st.extClockDemandGen;
        CHECK(sheng_dp_control(1, 5) == 0);
        CHECK(st.explicitOff && !st.tpgOnReq && !st.tpgOffReq && !st.wakePending);
        workerPass();
        CHECK(st.explicitOff && !st.extClockDemanded && !sheng_dp_hw_owned());
        if (postWake == 0u) CHECK(standbyExtClockReqCalls == reqBefore5);
        else CHECK(lastExtClockCancelGen > genBefore5);
    }
    // R17-m3 & R20-m1 (revival control arriving during unlocked in-flight explicit off, BOTH when
    // teardown succeeds immediately AND when AUX stalls once and retries on the next pass, PLUS
    // forced HPD-low control(1,1) revival): MUST preserve newer activation across off retries,
    // re-arm wakePending (including HPD-low forced probe!), wait while clocks gated, then activate cleanly.
    for (int ctrl : {6, 7, 1, 4}) {
        for (bool stallAuxOnce : {false, true}) {
            ShengDpState st = {};
            setupSink(st, lock);
            qmpFail = true;
            uint8_t pkt[21]{};
            sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            pkt[13] = SHENG_DP_ORI_NORMAL;
            pkt[14] = SHENG_DP_MUX_USB3_DP;
            pkt[20] = 1u << 6;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            for (unsigned a = 0u; a <= ShengDpState::kMaxStartRetries; ++a) workerPass();
            workerPass();
            CHECK(st.routingExhausted && !st.extClockDemanded);
            qmpFail = false;
            if (stallAuxOnce) {
                CHECK(dispccEnableAuxClk(&st));
                st.phyAuxReady = true;
            }
            st.hotplugReported = true;
            struct OffRevCtx { bool done; int ctrl; } rctx{false, ctrl};
            st.hotplugCtx = &rctx;
            st.hotplugCb = [](bool conn, void *ctx, uint64_t) {
                auto *h = static_cast<OffRevCtx *>(ctx);
                if (!conn && !h->done) {
                    h->done = true;
                    CHECK(sheng_dp_control(1, h->ctrl) == 0);
                }
            };
            standbyExtClockReqVal = false;
            auxBranch.stallOff = stallAuxOnce;
            CHECK(sheng_dp_control(1, 3) == 0);
            const unsigned discBefore = discoveries;
            const auto trainsBefore = trains.size();
            workerPass();
            st.hotplugCb = nullptr;
            st.hotplugCtx = nullptr;
            if (stallAuxOnce) {
                // Pass 1 stalled on AUX CLK_OFF: teardownReq + teardownRetrying set, newer control preserved!
                CHECK(rctx.done && st.teardownReq && st.teardownRetrying && st.auxClkOn);
                auxBranch.stallOff = false;
                workerPass(); // Pass 2 retries teardown, succeeds, preserves newer control & arms wakePending!
            }
            CHECK(rctx.done && st.wakePending && !st.explicitOff && !st.routingExhausted && st.startRetries == 0u);
            // Next pass with clocks still gated waits in wakePending with 0 premature discovery/training!
            workerPass();
            CHECK(discoveries == discBefore && trains.size() == trainsBefore && st.wakePending && !sheng_dp_hw_owned());
            standbyExtClockReqVal = true;
            workerPass();
            CHECK(!st.wakePending && st.extClockDemanded);
            workerPass();
            CHECK(discoveries == discBefore + 1u && st.phyAuxReady && st.phyAuxRoutingValid);
            // R21-m1: preserved control(1,7) after explicit-off clearSinkInfo() MUST advance
            // modeIdx to 1 (1280-wide timing) once rediscovery populates mode_count > 0!
            if (ctrl == 7) {
                CHECK(st.modeIdx == 1u && !st.cycleModeReq);
                CHECK(st.snap.active_mode_valid && st.snap.active_mode.h_active == 1280u);
            } else if (ctrl == 6) {
                CHECK(st.laneMap == SHENG_DP_LANE_MAP_REVERSED && !st.toggleLaneMapReq);
            }
            IOLockLock(&lock);
            CHECK(teardownDpLocked(&st, false, false, false));
            IOLockUnlock(&lock);
        }
    }
    // R21-m1 (transient discovery failure preserves cycleModeReq until discovery succeeds once):
    {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        CHECK(st.explicitOff && st.snap.edid.mode_count == 0u && st.modeIdx == 0u);
        qmpFail = true;
        CHECK(sheng_dp_control(1, 7) == 0);
        workerPass(); // wakePending completes
        workerPass(); // discovery fails -> cycleModeReq MUST remain queued, modeIdx still 0!
        CHECK(st.cycleModeReq && st.modeIdx == 0u && st.dirty && st.startRetries == 1u);
        qmpFail = false;
        workerPass(); // discovery succeeds -> modeIdx advances ONCE to 1 (1280x720)!
        CHECK(!st.cycleModeReq && st.modeIdx == 1u);
        CHECK(st.snap.active_mode_valid && st.snap.active_mode.h_active == 1280u);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R21-m1 (integrated frontend selectPlugMode() with control(1,7) across explicit off):
    // Explicit mode selection MUST override preferred/index-0 in frontend plug selection, survive
    // a transient plug rejection, drive final DPU dimensions to 1280x720, and clear one-shot after
    // activation so a later replug without control(1,7) reverts to index-0 (1920x1080).
    {
        ShengDpState st = {};
        setupSink(st, lock);
        struct FrontendModeCtx {
            unsigned plugs = 0;
            bool failFirst = true;
            ShengDpTiming published = {};
        } fctx{};
        const auto frontendCb = [](bool on, void *ctx, uint64_t gen) {
            if (!on) { CHECK(sheng_dp_dpu_stop()); return; }
            auto &f = *static_cast<FrontendModeCtx *>(ctx);
            ++f.plugs;
            ShengDpTiming modes[4]{};
            const unsigned n = sheng_dp_get_modes(modes, 4u);
            CHECK(n == 2u);
            unsigned sel = 0u;
            ShengDpTiming chosen{};
            if (sheng_dp_get_selected_mode(&chosen)) {
                const int at = sheng_dp_find_mode(modes, n, &chosen);
                if (at >= 0) sel = static_cast<unsigned>(at);
            } else if (sheng_dp_get_resume_mode(&chosen)) {
                const int at = sheng_dp_find_mode(modes, n, &chosen);
                if (at >= 0) sel = static_cast<unsigned>(at);
            }
            if (f.failFirst) { f.failFirst = false; return; }
            CHECK(sheng_dp_dpu_start_checked(&modes[sel], 0, 0, true, ctx, gen));
            CHECK(sheng_dp_commit_resume_mode(ctx, gen));
            f.published = modes[sel];
        };
        sheng_dp_set_hotplug_cb(frontendCb, &fctx);
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        CHECK(st.explicitOff && !st.keepValid && st.snap.edid.mode_count == 0u);
        CHECK(sheng_dp_control(1, 7) == 0);
        workerPass(); // wakePending completes
        workerPass(); // 1st plug fails transiently -> explicitModePending MUST survive for retry!
        CHECK(fctx.plugs == 1u && st.modeIdx == 1u && st.explicitModePending && st.dirty);
        // R21-m1: reorder dock EDID on retry so 1280x720 moves to index 0; retry MUST resolve
        // explicitMode against the reordered list rather than overwriting it via old numeric modeIdx!
        const auto savedModes = dockSink.edid;
        dockSink.edid.modes[0] = savedModes.modes[1]; // 1280x720 at index 0
        dockSink.edid.modes[1] = savedModes.modes[0]; // 1920x1080 at index 1
        workerPass(); // retry succeeds -> resolves explicitMode (1280x720) to index 0 & activates it!
        CHECK(fctx.plugs == 2u && st.dpuActive && st.dpuWidth == 1280u && st.dpuHeight == 720u);
        CHECK(fctx.published.h_active == 1280u && fctx.published.v_active == 720u);
        CHECK(st.snap.active_mode_valid && st.snap.active_mode.h_active == 1280u);
        CHECK(st.modeIdx == 0u && !st.explicitModePending);
        // R23-m2: restore [1920x1080, 1280x720], advance to modeIdx=1 (1280x720), then explicit off +
        // normal replug (NO manual modeIdx reset): frontend picks index 0 (1920x1080) and MUST sync
        // modeIdx back to 0 so the next control(1,7) selects 1280x720 rather than repeating 1920x1080!
        dockSink.edid = savedModes;
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        CHECK(st.explicitOff && st.modeIdx == 0u);
        CHECK(sheng_dp_control(1, 7) == 0);
        workerPass(); // wakePending
        workerPass(); // rediscovers [1920, 1280] and activates modeIdx==1 (1280x720)
        CHECK(fctx.plugs == 3u && st.dpuWidth == 1280u && st.modeIdx == 1u);
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        CHECK(st.explicitOff && !st.keepValid && !st.explicitModePending && st.modeIdx == 1u);
        CHECK(sheng_dp_control(1, 1) == 0);
        workerPass(); // wakePending
        workerPass(); // normal replug picks preferred index 0 (1920x1080) AND syncs modeIdx -> 0!
        CHECK(fctx.plugs == 4u && st.dpuWidth == 1920u && st.dpuHeight == 1080u && fctx.published.h_active == 1920u);
        CHECK(st.modeIdx == 0u && !st.explicitModePending);
        CHECK(sheng_dp_control(1, 7) == 0);
        workerPass(); // next control(1,7) advances (0+1)%2 == 1 -> 1280x720 (not repeating 1920x1080)!
        CHECK(fctx.plugs == 5u && st.dpuWidth == 1280u && st.dpuHeight == 720u && fctx.published.h_active == 1280u);
        CHECK(st.modeIdx == 1u && !st.explicitModePending);
        sheng_dp_set_hotplug_cb(nullptr, &fctx);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R21-m1 (forced HPD-low retry with unreadable base EDID: valid=0, mode_count=0, synthetic_fallback=0):
    // pick_best_mode() 1080p fallback during forced training MUST NOT overwrite saved explicitMode (1280x720),
    // so a subsequent complete EDID retry still resolves & activates 1280x720!
    {
        ShengDpState st = {};
        setupSink(st, lock);
        struct MissingEdidCtx { unsigned plugs = 0; unsigned failCount = 2; ShengDpTiming published{}; } mctx{};
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            if (!on) { CHECK(sheng_dp_dpu_stop()); return; }
            auto &c = *static_cast<MissingEdidCtx *>(ctx);
            ++c.plugs;
            if (c.failCount > 0u) { --c.failCount; return; }
            ShengDpTiming modes[4]{};
            const unsigned n = sheng_dp_get_modes(modes, 4u);
            CHECK(n == 2u);
            unsigned sel = 0u;
            ShengDpTiming chosen{};
            if (sheng_dp_get_selected_mode(&chosen)) {
                const int at = sheng_dp_find_mode(modes, n, &chosen);
                if (at >= 0) sel = static_cast<unsigned>(at);
            }
            CHECK(sheng_dp_dpu_start_checked(&modes[sel], 0, 0, true, ctx, gen));
            CHECK(sheng_dp_commit_resume_mode(ctx, gen));
            c.published = modes[sel];
        }, &mctx);
        postAlt(false);
        workerPass();
        CHECK(st.phyAuxReady && !st.extClockDemanded);
        CHECK(sheng_dp_control(1, 1) == 0 && sheng_dp_control(1, 7) == 0);
        workerPass(); // 1st plug fails transiently -> explicitModePending (1280x720) & reprobeRetry preserved!
        CHECK(mctx.plugs == 1u && st.explicitModePending && st.explicitMode.h_active == 1280u && st.reprobeRetry);
        // Retry 1: unreadable base EDID (valid=0, mode_count=0, synthetic_fallback=0)!
        const auto savedEdid = dockSink.edid;
        dockSink.edid = {};
        workerPass(); // wakePending completes
        workerPass(); // forced training synthesizes 1080p via pick_best_mode(), plug #2 fails -> 1280x720 preserved!
        CHECK(mctx.plugs == 2u && st.snap.active_mode.h_active == 1920u);
        CHECK(st.explicitModePending && st.explicitMode.h_active == 1280u && st.reprobeRetry);
        // Retry 2: complete real EDID returns -> resolves saved 1280x720 and activates it!
        dockSink.edid = savedEdid;
        workerPass(); // wakePending completes
        workerPass(); // activates 1280x720 and consumes explicitModePending!
        CHECK(mctx.plugs == 3u && st.dpuWidth == 1280u && st.dpuHeight == 720u);
        CHECK(mctx.published.h_active == 1280u && st.modeIdx == 1u && !st.explicitModePending);
        sheng_dp_set_hotplug_cb(nullptr, &mctx);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R22-m1 / R23-m3 (temporary unanswered DPCD, 0-mode EDID, OR 1-mode synthetic 1080p fallback
    // with auxInitOk==true & retry==false): unapplied control(1,7) MUST be deferred on attachGen
    // without creating a retry loop, then applied once on the next genuine HPD IRQ with real modes.
    for (unsigned emptyKind = 0u; emptyKind < 3u; ++emptyKind) {
        // 0 = unanswered DPCD; 1 = valid DPCD with 0 EDID modes; 2 = R23-m3 synthetic 1080p fallback
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        CHECK(st.explicitOff && st.modeIdx == 0u && st.snap.edid.mode_count == 0u);
        const auto savedDock = dockSink;
        if (emptyKind == 0u) {
            dockSink.dpcd_ok = 0u;
        } else if (emptyKind == 1u) {
            dockSink.edid.valid = 0u;
            dockSink.edid.mode_count = 0u;
        } else {
            dockSink.edid.valid = 1u;
            dockSink.edid.mode_count = 1u;
            dockSink.edid.synthetic_fallback = 1u;
        }
        CHECK(sheng_dp_control(1, 7) == 0);
        workerPass(); // wakePending completes
        workerPass(); // routing ok, no real modes -> cycleModeDeferred armed, zero retry loop!
        CHECK(st.phyAuxReady && !st.dirty && !st.cycleModeReq && st.startRetries == 0u);
        CHECK(st.cycleModeDeferred && st.cycleModeDeferredGen == st.attachGen && st.modeIdx == 0u);
        const unsigned discIdle = discoveries;
        workerPass(); // idle pass must NOT spin retries
        CHECK(discoveries == discIdle && st.cycleModeDeferred);
        // Later genuine HPD IRQ on same attachment discovers real EDID -> applies deferred control(1,7) once!
        dockSink = savedDock;
        postAlt(true, false, true);
        workerPass();
        CHECK(!st.cycleModeDeferred && !st.cycleModeReq && st.modeIdx == 1u && st.explicitModePending);
        CHECK(st.snap.active_mode_valid && st.snap.active_mode.h_active == 1280u);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R22-m1 (routing retry on attachment G MUST keep deferred-only intent in cycleModeDeferred,
    // NEVER promoting it into unscoped cycleModeReq where attachment G+1 would consume it):
    {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t pkt[21]{}, revPkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        sheng_dp_put32(revPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(revPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        revPkt[13] = SHENG_DP_ORI_REVERSE;
        revPkt[14] = SHENG_DP_MUX_USB3_DP;
        revPkt[20] = 1u << 6;
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        const auto savedDock = dockSink;
        dockSink.dpcd_ok = 0u;
        CHECK(sheng_dp_control(1, 7) == 0);
        workerPass(); // wakePending
        workerPass(); // unanswered DPCD -> cycleModeDeferred for G
        const uint64_t genG = st.attachGen;
        CHECK(st.cycleModeDeferred && st.cycleModeDeferredGen == genG && !st.cycleModeReq);
        // Genuine HPD IRQ on G hits transient QMP failure -> retry MUST NOT promote to cycleModeReq!
        dockSink = savedDock;
        qmpFail = true;
        postAlt(true, false, true);
        workerPass();
        CHECK(st.dirty && st.startRetries == 1u && !st.cycleModeReq);
        CHECK(st.cycleModeDeferred && st.cycleModeDeferredGen == genG);
        // Attachment G+1 arrives before retry -> clears cycleModeDeferred, G+1 stays at modeIdx==0!
        qmpFail = false;
        sheng_dp_altmode_receive(revPkt, sizeof(revPkt), nullptr);
        CHECK(st.attachGen != genG && !st.cycleModeDeferred && !st.cycleModeReq);
        workerPass();
        CHECK(st.appliedReverse && st.modeIdx == 0u && !st.explicitModePending);
        CHECK(st.snap.active_mode_valid && st.snap.active_mode.h_active == 1920u);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R22-M1 (live dp=3 HPD-high display, control(1,4) withdraws live display then control(1,5)
    // supersedes it BOTH during the disconnect callback AND during stalled link quiesce):
    // Previously working display MUST schedule ordinary recovery and re-plug cleanly!
    for (unsigned cancelWhere = 0u; cancelWhere < 2u; ++cancelWhere) {
        // 0 = control(1,5) injected inside hotplugCb(false) after real sheng_dp_dpu_stop()
        // 1 = control(1,5) arrives while dpQuiesceLinkLocked() is stalled after disconnect
        ShengDpState st = {};
        setupSink(st, lock);
        struct LiveCancelCtx {
            unsigned plugs = 0, unplugs = 0;
            bool injectInDisconnect = false, injected = false;
        } lctx{};
        lctx.injectInDisconnect = (cancelWhere == 0u);
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            auto &c = *static_cast<LiveCancelCtx *>(ctx);
            if (!on) {
                ++c.unplugs;
                CHECK(sheng_dp_dpu_stop());
                if (c.injectInDisconnect && !c.injected) {
                    c.injected = true;
                    CHECK(sheng_dp_control(1, 5) == 0);
                }
                return;
            }
            ++c.plugs;
            CHECK(sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen));
        }, &lctx);
        postAlt(true);
        workerPass();
        CHECK(lctx.plugs == 1u && st.dpuActive && st.hotplugReported && st.linkReady && !st.snap.tpg_enabled);
        linkBranch.stallOff = (cancelWhere == 1u);
        CHECK(sheng_dp_control(1, 4) == 0);
        workerPass();
        if (cancelWhere == 0u) {
            CHECK(lctx.unplugs == 1u && lctx.injected && !st.dpuActive && !st.hotplugReported);
            CHECK(st.dirty && !st.tpgOnReq);
        } else {
            CHECK(lctx.unplugs == 1u && !st.dpuActive && !st.hotplugReported);
            CHECK(st.quiescePending && st.tpgOnReq && st.liveDisplayWithdrawn);
            linkBranch.stallOff = false;
            CHECK(sheng_dp_control(1, 5) == 0);
            CHECK(st.dirty && !st.tpgOnReq && !st.liveDisplayWithdrawn);
        }
        workerPass(); // ordinary recovery re-plugs the working display without TPG!
        CHECK(lctx.plugs == 2u && st.dpuActive && st.hotplugReported && st.linkReady);
        CHECK(!st.snap.tpg_enabled && !st.dirty && !st.liveDisplayWithdrawn);
        sheng_dp_set_hotplug_cb(nullptr, &lctx);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R22-M1 (live HPD-low forced-reprobe dp=3 display, control(1,4) withdraws live display,
    // control(1,6) or control(1,7) arrives BEFORE control(1,5) both in disconnect callback and
    // during stalled link quiesce): toggleLaneMapReq/cycleModeReq MUST NOT suppress forced
    // reprobeRetry on HPD-low, so the display re-plugs with the requested lane-map/mode change!
    for (int preCtrl : {6, 7}) {
        for (unsigned cancelWhere = 0u; cancelWhere < 2u; ++cancelWhere) {
            ShengDpState st = {};
            setupSink(st, lock);
            struct HpdLowCancelCtx {
                unsigned plugs = 0, unplugs = 0;
                int preCtrl = 6;
                bool injectInDisconnect = false, injected = false;
            } hctx{};
            hctx.preCtrl = preCtrl;
            hctx.injectInDisconnect = (cancelWhere == 0u);
            sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
                auto &c = *static_cast<HpdLowCancelCtx *>(ctx);
                if (!on) {
                    ++c.unplugs;
                    CHECK(sheng_dp_dpu_stop());
                    if (c.injectInDisconnect && !c.injected) {
                        c.injected = true;
                        CHECK(sheng_dp_control(1, c.preCtrl) == 0);
                        CHECK(sheng_dp_control(1, 5) == 0);
                    }
                    return;
                }
                ++c.plugs;
                ShengDpTiming m = gDp->snap.edid.modes[0];
                ShengDpTiming sel{};
                if (sheng_dp_get_selected_mode(&sel)) m = sel;
                CHECK(sheng_dp_dpu_start_checked(&m, 0, 0, true, ctx, gen));
            }, &hctx);
            postAlt(false);
            workerPass();
            CHECK(st.phyAuxReady && !st.dpuActive && !st.extClockDemanded);
            CHECK(sheng_dp_control(1, 1) == 0);
            workerPass();
            CHECK(hctx.plugs == 1u && st.dpuActive && st.hotplugReported && st.linkReady);
            linkBranch.stallOff = (cancelWhere == 1u);
            CHECK(sheng_dp_control(1, 4) == 0);
            workerPass();
            if (cancelWhere == 0u) {
                CHECK(hctx.unplugs == 1u && hctx.injected && !st.dpuActive);
                CHECK(st.dirty && st.reprobeRetry && !st.tpgOnReq && !st.liveDisplayWithdrawn);
            } else {
                CHECK(hctx.unplugs == 1u && st.quiescePending && st.tpgOnReq && st.liveDisplayWithdrawn);
                linkBranch.stallOff = false;
                CHECK(sheng_dp_control(1, preCtrl) == 0);
                CHECK(sheng_dp_control(1, 5) == 0);
                CHECK(st.dirty && st.reprobeRetry && !st.tpgOnReq && !st.liveDisplayWithdrawn);
            }
            workerPass(); // forced recovery re-plugs HPD-low display with ctrl 6/7 applied!
            CHECK(hctx.plugs == 2u && st.dpuActive && st.hotplugReported && st.linkReady && !st.snap.tpg_enabled);
            if (preCtrl == 6) CHECK(st.laneMap == SHENG_DP_LANE_MAP_REVERSED);
            else CHECK(st.dpuWidth == 1280u && st.dpuHeight == 720u && st.modeIdx == 1u);
            sheng_dp_set_hotplug_cb(nullptr, &hctx);
            IOLockLock(&lock);
            CHECK(teardownDpLocked(&st, false, false, false));
            IOLockUnlock(&lock);
        }
    }
    // R23-m1 (redundant control(1,5) during ordinary HPD-loss disconnect callback):
    // liveDisplayWithdrawn MUST NOT be set on non-TPG disconnects, so redundant control(1,5)
    // does NOT manufacture forced reprobeRetry or train an unplugged dock!
    {
        ShengDpState st = {};
        setupSink(st, lock);
        struct HpdDropCtx { unsigned plugs = 0, unplugs = 0; bool injected = false; } dctx{};
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            auto &c = *static_cast<HpdDropCtx *>(ctx);
            if (!on) {
                ++c.unplugs;
                CHECK(sheng_dp_dpu_stop());
                if (!c.injected) {
                    c.injected = true;
                    CHECK(sheng_dp_control(1, 5) == 0);
                }
                return;
            }
            ++c.plugs;
            CHECK(sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen));
        }, &dctx);
        postAlt(true);
        workerPass();
        CHECK(dctx.plugs == 1u && st.dpuActive && st.hotplugReported);
        const auto trainsAfterPlug = trains.size();
        postAlt(false);
        workerPass();
        CHECK(dctx.unplugs == 1u && dctx.injected && !st.liveDisplayWithdrawn && !st.reprobeRetry);
        CHECK(!st.dpuActive && !st.snap.trained && !st.extClockDemanded && !dpHasActivePipeOrLinkLocked(&st));
        workerPass();
        CHECK(trains.size() == trainsAfterPlug && !st.dpuActive && !st.snap.trained && !st.extClockDemanded);
        sheng_dp_set_hotplug_cb(nullptr, &dctx);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R22-M1 (2nd deferral: HPD-low stalled quiesce -> duplicate HPD -> discovery-time clock gating ->
    // control(1,6/7) + control(1,5)): liveDisplayWithdrawn MUST survive across every pre-training
    // deferral so canceling TPG-on still schedules forced reprobeRetry and recovers the display!
    for (int preCtrl : {6, 7}) {
        ShengDpState st = {};
        setupSink(st, lock);
        struct TwoDeferCtx { unsigned plugs = 0, unplugs = 0; } tctx{};
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            auto &c = *static_cast<TwoDeferCtx *>(ctx);
            if (!on) { ++c.unplugs; CHECK(sheng_dp_dpu_stop()); return; }
            ++c.plugs;
            ShengDpTiming m = gDp->snap.edid.modes[0];
            ShengDpTiming sel{};
            if (sheng_dp_get_selected_mode(&sel)) m = sel;
            CHECK(sheng_dp_dpu_start_checked(&m, 0, 0, true, ctx, gen));
        }, &tctx);
        postAlt(false);
        workerPass();
        CHECK(sheng_dp_control(1, 1) == 0);
        workerPass();
        CHECK(tctx.plugs == 1u && st.dpuActive && st.hotplugReported && st.liveDisplayGen == st.attachGen);
        // Pass 1: control(1,4) disconnects live display & stalls link quiesce -> liveDisplayWithdrawn==true!
        linkBranch.stallOff = true;
        CHECK(sheng_dp_control(1, 4) == 0);
        workerPass();
        CHECK(tctx.unplugs == 1u && st.quiescePending && st.tpgOnReq && st.liveDisplayWithdrawn);
        // Pass 2: link quiesce finishes, duplicate HPD-low forces fresh discovery, standby gates clocks
        // during discovery -> liveDisplayWithdrawn MUST remain true!
        linkBranch.stallOff = false;
        postAlt(false);
        bool gated2 = false;
        onDiscovery = [&] {
            if (!gated2) {
                gated2 = true;
                standbyExtClockReadyVal = false;
                standbyExtClockReqVal = false;
            }
        };
        workerPass();
        onDiscovery = nullptr;
        CHECK(gated2 && st.tpgOnReq && st.wakePending && st.liveDisplayWithdrawn);
        // Issue control(1,6/7) + control(1,5) while clocks are gated -> MUST schedule forced reprobeRetry!
        CHECK(sheng_dp_control(1, preCtrl) == 0);
        CHECK(sheng_dp_control(1, 5) == 0);
        CHECK(!st.liveDisplayWithdrawn && !st.tpgOnReq && st.dirty && st.reprobeRetry && st.wakePending);
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        workerPass(); // wakePending completes
        workerPass(); // forced recovery re-plugs HPD-low display with ctrl 6/7 applied!
        CHECK(tctx.plugs == 2u && st.dpuActive && st.hotplugReported && st.linkReady && !st.snap.tpg_enabled);
        if (preCtrl == 6) CHECK(st.laneMap == SHENG_DP_LANE_MAP_REVERSED);
        else CHECK(st.dpuWidth == 1280u && st.dpuHeight == 720u && st.modeIdx == 1u);
        sheng_dp_set_hotplug_cb(nullptr, &tctx);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R23-m1 (coalesced HPD-loss + pending control(1,4) -> control(1,5) in disconnect callback):
    // liveDisplayGen belongs to the OLD HPD-high generation, so control(1,4) on the NEW HPD-low
    // generation MUST NOT set liveDisplayWithdrawn or manufacture reprobeRetry when canceled!
    {
        ShengDpState st = {};
        setupSink(st, lock);
        struct CoalDropCtx { unsigned plugs = 0, unplugs = 0; bool injected = false; } cctx{};
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            auto &c = *static_cast<CoalDropCtx *>(ctx);
            if (!on) {
                ++c.unplugs;
                CHECK(sheng_dp_dpu_stop());
                if (!c.injected) {
                    c.injected = true;
                    CHECK(sheng_dp_control(1, 5) == 0);
                }
                return;
            }
            ++c.plugs;
            CHECK(sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen));
        }, &cctx);
        postAlt(true);
        workerPass();
        CHECK(cctx.plugs == 1u && st.dpuActive && st.hotplugReported && st.liveDisplayGen == st.attachGen);
        const uint64_t oldGen = st.attachGen;
        const auto trainsAfterPlug = trains.size();
        // HPD drops (new attachGen) with pending control(1,4)!
        postAlt(false);
        CHECK(st.attachGen != oldGen && st.liveDisplayGen == oldGen);
        CHECK(sheng_dp_control(1, 4) == 0);
        workerPass(); // disconnect runs -> control(1,5) cancels control(1,4) -> NO liveDisplayWithdrawn, NO reprobeRetry!
        CHECK(cctx.unplugs == 1u && cctx.injected && !st.liveDisplayWithdrawn && !st.reprobeRetry && !st.tpgOnReq);
        workerPass(); // enters ordinary HPD-low AUX retention with 0 manufactured forced training!
        CHECK(trains.size() == trainsAfterPlug && !st.dpuActive && !st.snap.trained && !st.extClockDemanded);
        CHECK(!dpHasActivePipeOrLinkLocked(&st));
        sheng_dp_set_hotplug_cb(nullptr, &cctx);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R22-m2 (dp=1 HPD-low AUX retention, gated clocks, coalesced control(1,1) + control(1,6/7)):
    // Must remain AUX/EDID discovery-only with 0 link training and 0 unguarded clock activation.
    for (int extraCtrl : {6, 7}) {
        ShengDpState st = {};
        setupSink(st, lock);
        st.dpLevel = 1u;
        uint8_t lowPkt[21]{};
        sheng_dp_put32(lowPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(lowPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        lowPkt[13] = SHENG_DP_ORI_NORMAL;
        lowPkt[14] = SHENG_DP_MUX_USB3_DP;
        lowPkt[20] = 0u;
        sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
        workerPass();
        CHECK(st.phyAuxReady && !st.extClockDemanded && !st.wakePending);
        standbyExtClockReadyVal = false;
        standbyExtClockReqVal = false;
        const unsigned discBefore = discoveries;
        const auto trainsBefore = trains.size();
        CHECK(sheng_dp_control(1, 1) == 0);
        CHECK(sheng_dp_control(1, extraCtrl) == 0);
        CHECK(!st.wakePending && !st.extClockDemanded);
        workerPass();
        CHECK(discoveries == discBefore + 1u && trains.size() == trainsBefore);
        CHECK(!st.linkClkOn && !st.pixelClkOn && !st.phyPowered && !dpHasActivePipeOrLinkLocked(&st));
        CHECK(!st.extClockDemanded && !st.wakePending);
        if (extraCtrl == 6) CHECK(st.laneMap == SHENG_DP_LANE_MAP_REVERSED);
        else CHECK(st.modeIdx == 1u);
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R22-m3 (control(1,4) superseded by fresh control(1,3) followed by reversed HPD-high rollover,
    // BOTH while queued before capture AND while captured in-flight): new attachment MUST NOT start TPG!
    for (bool whileCaptured : {false, true}) {
        ShengDpState st = {};
        setupSink(st, lock);
        auto postPkt = [](uint8_t ori, uint8_t mux, bool hpd) {
            uint8_t pkt[21]{};
            sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            pkt[13] = ori;
            pkt[14] = mux;
            pkt[20] = hpd ? (1u << 6) : 0u;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        };
        postPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_USB3_DP, true);
        workerPass();
        CHECK(st.snap.trained && !st.snap.tpg_enabled);
        CHECK(sheng_dp_control(1, 4) == 0);
        if (!whileCaptured) {
            CHECK(sheng_dp_control(1, 3) == 0);
            CHECK(!st.tpgOnReq && !st.tpgOffReq && st.teardownReq);
            postPkt(SHENG_DP_ORI_REVERSE, SHENG_DP_MUX_DP4LN, true);
            workerPass();
        } else {
            bool inj = false;
            duringWorker = [&] {
                if (!inj) {
                    inj = true;
                    CHECK(sheng_dp_control(1, 3) == 0);
                    postPkt(SHENG_DP_ORI_REVERSE, SHENG_DP_MUX_DP4LN, true);
                }
            };
            workerPass();
            duringWorker = nullptr;
            CHECK(inj && !st.tpgOnReq && st.dirty);
            workerPass();
        }
        CHECK(st.appliedActive && st.appliedReverse && st.snap.trained && !st.snap.tpg_enabled);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R22-m3 (captured explicit control(1,1) -> control(1,3) -> reversed HPD-low DP rollover
    // while worker is unlocked): fresh control(1,3) MUST clear reprobeInFlight so the new
    // AUX-only HPD-low attachment does NOT request shared standby clocks!
    {
        ShengDpState st = {};
        setupSink(st, lock);
        auto postPkt = [](uint8_t ori, uint8_t mux, bool hpd) {
            uint8_t pkt[21]{};
            sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            pkt[13] = ori;
            pkt[14] = mux;
            pkt[20] = hpd ? (1u << 6) : 0u;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        };
        postPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_USB3_DP, false);
        workerPass();
        CHECK(st.phyAuxReady && !st.extClockDemanded && !dpHasActivePipeOrLinkLocked(&st));
        CHECK(sheng_dp_control(1, 1) == 0);
        CHECK(st.reprobeReq && st.extClockDemanded && !st.wakePending);
        bool inj = false;
        unsigned reqDuringRoll = 0u;
        const auto trainsBefore = trains.size();
        duringWorker = [&] {
            if (!inj) {
                inj = true;
                CHECK(st.reprobeInFlight);
                CHECK(sheng_dp_control(1, 3) == 0);
                CHECK(!st.reprobeInFlight && !st.reprobeRetryInFlight && !st.reprobeReq);
                const unsigned reqBefore = standbyExtClockReqCalls;
                postPkt(SHENG_DP_ORI_REVERSE, SHENG_DP_MUX_USB3_DP, false);
                reqDuringRoll = standbyExtClockReqCalls - reqBefore;
            }
        };
        workerPass();
        duringWorker = nullptr;
        CHECK(inj && reqDuringRoll == 0u && !st.extClockDemanded && !st.wakePending && !st.reprobeReq);
        workerPass(); // new reversed HPD-low attachment runs AUX-only discovery with 0 training!
        CHECK(st.phyAuxReady && st.phyAuxRoutingValid && st.phyAuxReverse);
        CHECK(trains.size() == trainsBefore && !st.extClockDemanded && !dpHasActivePipeOrLinkLocked(&st));
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R21-m2 (4 -> capture -> 5 -> 6 from explicit off): superseding control(1,5) bumps tpgCtrlSeq
    // so a subsequent control(1,6) reviving explicitOff NEVER resurrects the canceled captured TPG-on.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        CHECK(st.explicitOff && !st.extClockDemanded);
        CHECK(sheng_dp_control(1, 4) == 0);
        workerPass(); // wakePending completes
        CHECK(st.tpgOnReq && st.extClockDemanded && !st.wakePending);
        bool seqInjected = false;
        duringWorker = [&] {
            if (!seqInjected) {
                seqInjected = true;
                CHECK(sheng_dp_control(1, 5) == 0);
                CHECK(st.explicitOff && !st.tpgOffReq && !st.wakePending);
                CHECK(sheng_dp_control(1, 6) == 0);
                CHECK(!st.explicitOff && st.toggleLaneMapReq && st.wakePending);
            }
        };
        workerPass();
        duringWorker = nullptr;
        CHECK(seqInjected && !st.tpgOnReq && !st.tpgOffReq && st.toggleLaneMapReq && st.wakePending);
        workerPass(); // wakePending completes
        workerPass(); // control(1,6) activates ordinary display with reversed laneMap (NOT TPG)!
        CHECK(!st.snap.tpg_enabled && st.snap.trained && st.linkReady);
        CHECK(st.laneMap == SHENG_DP_LANE_MAP_REVERSED && !st.toggleLaneMapReq);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R21-m3 (tentative control(1,4) + genuine HPD IRQ -> capture -> control(1,5)):
    // Genuine HPD IRQ retires tentative restoration so control(1,5) during unlocked capture
    // cancels ONLY TPG-on and preserves the captured HPD IRQ for normal display activation.
    for (bool fromExplicitOff : {false, true}) {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        if (!fromExplicitOff) {
            qmpFail = true;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            for (unsigned a = 0u; a <= ShengDpState::kMaxStartRetries; ++a) workerPass();
            workerPass();
            qmpFail = false;
            CHECK(st.routingExhausted && !st.extClockDemanded);
        } else {
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            CHECK(sheng_dp_control(1, 3) == 0);
            workerPass();
            CHECK(st.explicitOff && !st.extClockDemanded);
        }
        CHECK(sheng_dp_control(1, 4) == 0);
        workerPass(); // wakePending completes
        // Genuine same-attachment HPD IRQ arrives before capture -> sets dirty & retires tentative restore!
        postAlt(true, false, true);
        CHECK(st.dirty && st.tpgOnReq && st.tpgReviveKind == ShengDpState::TpgReviveNone);
        bool inj5 = false;
        duringWorker = [&] {
            if (!inj5) {
                inj5 = true;
                CHECK(sheng_dp_control(1, 5) == 0);
                CHECK(!st.explicitOff && !st.routingExhausted);
            }
        };
        workerPass(); // captures dirty+tpgOn -> control(1,5) cancels tpgOn -> requeues dirty ONLY!
        duringWorker = nullptr;
        CHECK(inj5 && st.dirty && !st.tpgOnReq && !st.explicitOff && !st.routingExhausted);
        workerPass(); // genuine HPD IRQ activates normal display without TPG!
        CHECK(!st.snap.tpg_enabled && st.snap.trained && st.linkReady && !st.dirty);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R17-m3 (direct HPD-low control(1,4) from ordinary HPD-low AUX retention with gated clocks,
    // BOTH ready==false and ready==true/req==false, PLUS HPD-low altmode making queued control(1,1/4)
    // eligible while clocks are gated): MUST arm wakePending and perform 0 premature discovery/train.
    for (unsigned mode = 0u; mode < 4u; ++mode) {
        // 0 = direct ctrl(1,4) from ordinary HPD-low retention, ready=false req=false
        // 1 = direct ctrl(1,4) from ordinary HPD-low retention, ready=true req=false (gating race)
        // 2 = queued ctrl(1,1) on USB3_ONLY -> HPD-low DP altmode while req=false (worker runs mid-req)
        // 3 = queued ctrl(1,4) on USB3_ONLY -> HPD-low DP altmode while req=false (worker runs mid-req)
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t lowPkt[21]{}, usbPkt[21]{};
        sheng_dp_put32(lowPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(lowPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        lowPkt[13] = SHENG_DP_ORI_NORMAL;
        lowPkt[14] = SHENG_DP_MUX_USB3_DP;
        lowPkt[20] = 0u; // HPD low
        sheng_dp_put32(usbPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbPkt[13] = SHENG_DP_ORI_NORMAL;
        usbPkt[14] = SHENG_DP_MUX_USB3_ONLY;
        usbPkt[20] = 0u;
        if (mode < 2u) {
            sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
            workerPass();
            CHECK(st.phyAuxReady && !st.extClockDemanded && !st.wakePending && !st.explicitOff && !st.routingExhausted);
            standbyExtClockReadyVal = (mode == 1u);
            standbyExtClockReqVal = false;
            const unsigned discBefore = discoveries;
            const auto trainsBefore = trains.size();
            CHECK(sheng_dp_control(1, 4) == 0);
            CHECK(st.tpgOnReq && st.wakePending);
            workerPass();
            CHECK(discoveries == discBefore && trains.size() == trainsBefore && st.wakePending && st.tpgOnReq);
            standbyExtClockReadyVal = true;
            standbyExtClockReqVal = true;
            workerPass(); // wakePending completes
            CHECK(!st.wakePending && st.extClockDemanded);
            workerPass(); // TPG activates
            CHECK(st.snap.tpg_enabled && st.snap.mainlink_ready && !st.tpgOnReq);
        } else {
            sheng_dp_altmode_receive(usbPkt, sizeof(usbPkt), nullptr);
            workerPass();
            CHECK(!st.extClockDemanded && !st.wakePending);
            CHECK(sheng_dp_control(1, (mode == 2u) ? 1 : 4) == 0);
            CHECK(!st.wakePending);
            standbyExtClockReqVal = false;
            const unsigned discBefore = discoveries;
            const auto trainsBefore = trains.size();
            bool ranMidReq = false;
            onExtClockReq = [&] {
                if (!ranMidReq) {
                    ranMidReq = true;
                    CHECK(st.wakePending);
                    workerPass();
                }
            };
            sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
            onExtClockReq = nullptr;
            CHECK(ranMidReq && discoveries == discBefore && trains.size() == trainsBefore);
            CHECK(st.wakePending && st.extClockDemanded);
            standbyExtClockReqVal = true;
            workerPass(); // wakePending completes
            CHECK(!st.wakePending && st.extClockDemanded);
            workerPass(); // forced activation completes
            CHECK(discoveries == discBefore + 1u && st.snap.trained);
            if (mode == 3u) CHECK(st.snap.tpg_enabled);
        }
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R17-m3 (post-capture standby clock gating via duringWorker WITHOUT any altmode or PM event,
    // for BOTH direct HPD-low control(1,4) and HPD-low control(1,1)): worker MUST recheck shared-clock
    // readiness after the last unlock, requeue captured work, arm wakePending, and avoid training!
    for (int ctrl : {4, 1}) {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t lowPkt[21]{};
        sheng_dp_put32(lowPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(lowPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        lowPkt[13] = SHENG_DP_ORI_NORMAL;
        lowPkt[14] = SHENG_DP_MUX_USB3_DP;
        lowPkt[20] = 0u;
        sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
        workerPass();
        CHECK(st.phyAuxReady && !st.extClockDemanded && !st.wakePending);
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        CHECK(sheng_dp_control(1, ctrl) == 0);
        CHECK(st.extClockDemanded && !st.wakePending);
        bool gatedPostCap = false;
        const unsigned discBefore = discoveries;
        const auto trainsBefore = trains.size();
        duringWorker = [&] {
            if (!gatedPostCap) {
                gatedPostCap = true;
                standbyExtClockReadyVal = false;
                standbyExtClockReqVal = false;
            }
        };
        workerPass();
        duringWorker = nullptr;
        CHECK(gatedPostCap && discoveries == discBefore && trains.size() == trainsBefore);
        CHECK(st.wakePending && (ctrl == 4 ? st.tpgOnReq : st.reprobeReq));
        // While clocks stay gated, worker remains in wakePending with 0 discovery/training!
        workerPass();
        CHECK(discoveries == discBefore && trains.size() == trainsBefore && st.wakePending);
        // Once clocks open, wakePending completes and forced activation succeeds!
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(discoveries == discBefore + 1u && st.snap.trained);
        if (ctrl == 4) CHECK(st.snap.tpg_enabled);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R17-m3 (readiness returning false on pre-disconnect check then true on post-check):
    // Skipping required disconnect due to !clocksReadyPre MUST reject that pass unconditionally
    // without bypassing disconnectHotplugLocked() or leaving a stale plugPending token intact!
    {
        ShengDpState st = {};
        setupSink(st, lock);
        postAlt(true);
        workerPass();
        CHECK(st.snap.trained && st.linkReady);
        st.hotplugCb = [](bool, void *, uint64_t) {};
        st.hotplugCtx = &st;
        st.plugPending = true;
        const uint64_t gen0 = ++st.hotplugGeneration;
        CHECK(sheng_dp_control(1, 7) == 0);
        unsigned readyObs = 0u;
        const auto trainsBefore = trains.size();
        onExtClockReady = [&]() -> bool {
            ++readyObs;
            return readyObs != 1u; // 1st check (clocksReadyPre) = false, 2nd check = true!
        };
        workerPass();
        onExtClockReady = nullptr;
        // Pass rejected unconditionally: plugPending untouched, cycleModeReq preserved, wakePending armed, 0 retrain!
        CHECK(readyObs >= 2u && trains.size() == trainsBefore);
        CHECK(st.plugPending && st.hotplugGeneration == gen0 && st.cycleModeReq && st.wakePending);
        // Next passes complete wakePending, withdraw plugPending cleanly, and advance modeIdx!
        workerPass(); // wakePending completes
        workerPass(); // disconnects old plugPending, retrains with modeIdx==1!
        CHECK(st.hotplugGeneration > gen0 && st.modeIdx == 1u && !st.cycleModeReq);
        st.hotplugCb = nullptr;
        st.hotplugCtx = nullptr;
        st.plugPending = false;
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R23-m4 (standby withdrawing shared-clock readiness DURING fresh discovery before training):
    // Worker MUST revalidate ext_clock_ready() immediately before trainAndStartLocked(), perform
    // 0 training, preserve activation intent without burning startRetries, and arm wakePending!
    for (int ctrl : {4, 1}) {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t lowPkt[21]{};
        sheng_dp_put32(lowPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(lowPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        lowPkt[13] = SHENG_DP_ORI_NORMAL;
        lowPkt[14] = SHENG_DP_MUX_USB3_DP;
        lowPkt[20] = 0u;
        sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
        workerPass();
        CHECK(st.phyAuxReady && !st.extClockDemanded && !st.wakePending);
        CHECK(sheng_dp_control(1, ctrl) == 0);
        CHECK(st.extClockDemanded && !st.wakePending);
        bool gatedInDisc = false;
        const auto trainsBefore = trains.size();
        onDiscovery = [&] {
            if (!gatedInDisc) {
                gatedInDisc = true;
                standbyExtClockReadyVal = false;
                standbyExtClockReqVal = false;
            }
        };
        workerPass();
        onDiscovery = nullptr;
        CHECK(gatedInDisc && trains.size() == trainsBefore && st.startRetries == 0u);
        CHECK(!st.linkClkOn && !st.pixelClkOn && !st.phyPowered && !dpHasActivePipeOrLinkLocked(&st));
        CHECK(st.wakePending && (ctrl == 4 ? st.tpgOnReq : st.reprobeReq));
        // While clocks stay gated, waits in wakePending with 0 training!
        workerPass();
        CHECK(trains.size() == trainsBefore && st.wakePending);
        // Once clocks open -> wakePending completes -> forced activation trains cleanly!
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(trains.size() == trainsBefore + 1u && st.snap.trained);
        if (ctrl == 4) CHECK(st.snap.tpg_enabled);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R24-m2 (tentative control(1,4) revival from explicitOff / routingExhausted -> discovery-time
    // clock gating -> control(1,5)): MUST preserve tpgReviveKind without manufacturing dirty, restore
    // explicitOff/routingExhausted on control(1,5), tear down newly enabled AUX/mux while clocks are
    // still gated, cancel shared-clock demand, and stay inactive when clocks return!
    for (bool fromExplicitOff : {false, true}) {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        if (!fromExplicitOff) {
            qmpFail = true;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            for (unsigned a = 0u; a <= ShengDpState::kMaxStartRetries; ++a) workerPass();
            workerPass();
            qmpFail = false;
            CHECK(st.routingExhausted && !st.extClockDemanded && !sheng_dp_hw_owned());
        } else {
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
            CHECK(sheng_dp_control(1, 3) == 0);
            workerPass();
            CHECK(st.explicitOff && !st.extClockDemanded && !sheng_dp_hw_owned());
        }
        CHECK(sheng_dp_control(1, 4) == 0);
        workerPass(); // wakePending completes -> extClockDemanded==true
        CHECK(st.tpgOnReq && st.extClockDemanded && st.tpgReviveKind != ShengDpState::TpgReviveNone);
        bool gatedInDisc = false;
        const auto trainsBefore = trains.size();
        onDiscovery = [&] {
            if (!gatedInDisc) {
                gatedInDisc = true;
                standbyExtClockReadyVal = false;
                standbyExtClockReqVal = false;
            }
        };
        workerPass(); // discovery enables AUX then standby gates clocks -> defers without setting dirty!
        onDiscovery = nullptr;
        CHECK(gatedInDisc && trains.size() == trainsBefore && st.phyAuxReady);
        CHECK(!st.dirty && st.tpgOnReq && st.wakePending && st.tpgReviveKind != ShengDpState::TpgReviveNone);
        // control(1,5) restores original inactive state and schedules AUX/mux cleanup!
        const uint64_t genBefore5 = st.extClockDemandGen;
        CHECK(sheng_dp_control(1, 5) == 0);
        CHECK(!st.dirty && !st.tpgOnReq && !st.tpgOffReq && !st.wakePending && st.pmTeardownPending);
        if (!fromExplicitOff) CHECK(st.routingExhausted && st.startRetries == ShengDpState::kMaxStartRetries);
        else CHECK(st.explicitOff);
        // Next pass (with clocks STILL gated!) cleans up AUX/mux, drops gDpHwOwned, cancels ext clocks!
        workerPass();
        CHECK(!st.pmTeardownPending && !st.phyAuxReady && !st.auxClkOn && !sheng_dp_hw_owned());
        CHECK(!st.extClockDemanded && lastExtClockCancelGen > genBefore5);
        // Clocks reopen -> extra pass MUST remain inactive with 0 discovery/training!
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        const unsigned discAfter = discoveries;
        workerPass();
        CHECK(discoveries == discAfter && trains.size() == trainsBefore && !sheng_dp_hw_owned());
        if (!fromExplicitOff) CHECK(st.routingExhausted);
        else CHECK(st.explicitOff);
    }
    // R21-m4 (dp=2 HPD-low control(1,5) with no coalesced dirty/reprobe, with & without link-off stall):
    // MUST quiesce P0/link/pixel/PHY before HPD-low AUX retention and cancel shared-clock demand.
    for (bool stallLinkOnce : {false, true}) {
        ShengDpState st = {};
        setupSink(st, lock);
        st.dpLevel = 2u;
        uint8_t lowPkt[21]{};
        sheng_dp_put32(lowPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(lowPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        lowPkt[13] = SHENG_DP_ORI_NORMAL;
        lowPkt[14] = SHENG_DP_MUX_USB3_DP;
        lowPkt[20] = 0u; // HPD low
        sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
        workerPass();
        CHECK(st.phyAuxReady && !st.extClockDemanded);
        CHECK(sheng_dp_control(1, 3) == 0);
        workerPass();
        CHECK(st.explicitOff && !st.extClockDemanded);
        CHECK(sheng_dp_control(1, 4) == 0);
        workerPass(); // wakePending completes -> extClockDemanded==true
        workerPass(); // HPD-low forced TPG activates at dp=2
        CHECK(st.snap.tpg_enabled && st.snap.trained && st.linkClkOn && st.pixelClkOn && st.phyPowered);
        CHECK(st.extClockDemanded && dpHasActivePipeOrLinkLocked(&st));
        const uint64_t genBefore = st.extClockDemandGen;
        const auto offBefore = powerOffs;
        linkBranch.stallOff = stallLinkOnce;
        CHECK(sheng_dp_control(1, 5) == 0);
        workerPass();
        if (stallLinkOnce) {
            CHECK(st.quiescePending && st.tpgOffReq && st.tpgOffAccepted && st.linkBranchOwned);
            linkBranch.stallOff = false;
            workerPass();
        }
        CHECK(!st.snap.tpg_enabled && !st.snap.trained && !st.tpgOffReq && !st.tpgOffAccepted);
        CHECK(!st.linkClkOn && !st.pixelClkOn && !st.phyPowered && !dpHasActivePipeOrLinkLocked(&st));
        CHECK(powerOffs > offBefore && st.phyAuxReady && st.auxClkOn);
        CHECK(!st.extClockDemanded && lastExtClockCancelGen > genBefore);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R17-m3 (forced HPD-low control(1,1) arriving during explicit off + transient plug rejection):
    // Forced HPD-low probe MUST arm wakePending on off completion and preserve reprobeRetry across
    // a transient plug rejection instead of dropping back to HPD-low AUX retention.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t lowPkt[21]{};
        sheng_dp_put32(lowPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(lowPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        lowPkt[13] = SHENG_DP_ORI_NORMAL;
        lowPkt[14] = SHENG_DP_MUX_USB3_DP;
        lowPkt[20] = 0u; // HPD low!
        sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
        workerPass();
        CHECK(st.phyAuxReady && !st.extClockDemanded);
        st.hotplugReported = true;
        bool inj1 = false;
        st.hotplugCtx = &inj1;
        st.hotplugCb = [](bool conn, void *ctx, uint64_t) {
            auto *f = static_cast<bool *>(ctx);
            if (!conn && !*f) { *f = true; CHECK(sheng_dp_control(1, 1) == 0); }
        };
        standbyExtClockReqVal = false;
        CHECK(sheng_dp_control(1, 3) == 0);
        const unsigned discBefore = discoveries;
        workerPass();
        st.hotplugCb = nullptr;
        st.hotplugCtx = nullptr;
        CHECK(inj1 && st.reprobeReq && st.wakePending && !st.explicitOff);
        // While clocks stay gated, waits in wakePending (0 premature discovery)!
        workerPass();
        CHECK(discoveries == discBefore && st.wakePending && st.reprobeReq);
        // Clocks open -> wakePending completes -> forced probe runs; simulate 1st plug fail -> reprobeRetry kept!
        standbyExtClockReqVal = true;
        struct ForcedDisp { unsigned plugs = 0; bool failFirst = true; } fdisp{};
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            if (!on) { CHECK(sheng_dp_dpu_stop()); return; }
            auto &d = *static_cast<ForcedDisp *>(ctx);
            ++d.plugs;
            if (d.failFirst) { d.failFirst = false; return; }
            CHECK(sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen));
        }, &fdisp);
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(fdisp.plugs == 1u && st.reprobeRetry && st.dirty && st.wakePending);
        workerPass(); // wakePending completes
        workerPass(); // retry succeeds via reprobeRetry!
        CHECK(fdisp.plugs == 2u && st.dpuActive && st.linkReady && st.hotplugReported && !st.reprobeRetry);
        sheng_dp_set_hotplug_cb(nullptr, &fdisp);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R19-m2 (successful delayed dpRequestExtClockGen() with active HW + queued off + control(1,6)):
    // Returning successful notification with armedWakeSeq==0 MUST NOT clear independently armed wakePending!
    {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, false, false));
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        st.hotplugReported = true;
        CHECK(sheng_dp_control(1, 3) == 0);
        bool inj6 = false;
        st.hotplugCtx = &inj6;
        st.hotplugCb = [](bool conn, void *ctx, uint64_t) {
            auto *f = static_cast<bool *>(ctx);
            if (!conn && !*f) { *f = true; CHECK(sheng_dp_control(1, 6) == 0); }
        };
        uint8_t dupHigh[21]{};
        sheng_dp_put32(dupHigh, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(dupHigh + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        dupHigh[13] = SHENG_DP_ORI_NORMAL;
        dupHigh[14] = SHENG_DP_MUX_USB3_DP;
        dupHigh[20] = 1u << 6;
        standbyExtClockReqVal = true;
        bool workerRanInReq = false;
        onExtClockReq = [&] {
            if (!workerRanInReq) {
                workerRanInReq = true;
                workerPass(); // executes explicit off + control(1,6) -> arms wakePending (bumping wakePendingSeq)!
                CHECK(inj6 && st.wakePending && st.toggleLaneMapReq);
            }
        };
        sheng_dp_altmode_receive(dupHigh, sizeof(dupHigh), nullptr);
        onExtClockReq = nullptr;
        st.hotplugCb = nullptr;
        st.hotplugCtx = nullptr;
        // Delayed successful return MUST NOT erase wakePending independently armed by control(1,6)!
        CHECK(workerRanInReq && st.wakePending && st.toggleLaneMapReq);
    }
    // R20-m2 (captured HPD-high activation crossing PM quiesce + wake with unchanged attachGen/alt_count):
    // Revalidation MUST see pmEpoch/wakePending change, requeue captured work, and wait for readiness!
    {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t highPkt[21]{};
        sheng_dp_put32(highPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(highPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        highPkt[13] = SHENG_DP_ORI_NORMAL;
        highPkt[14] = SHENG_DP_MUX_USB3_DP;
        highPkt[20] = 1u << 6;
        sheng_dp_altmode_receive(highPkt, sizeof(highPkt), nullptr);
        CHECK(st.dirty && !st.wakePending);
        bool pmInjected = false;
        const unsigned discBefore = discoveries;
        const auto trainsBefore = trains.size();
        duringWorker = [&] {
            if (!pmInjected) {
                pmInjected = true;
                standbyExtClockReqVal = false;
                sheng_dp_sleep_quiesce();
                sheng_dp_sleep_wake();
                CHECK(st.wakePending && st.dirty);
            }
        };
        workerPass();
        duringWorker = nullptr;
        // Captured activation was requeued without premature discovery/training!
        CHECK(pmInjected && discoveries == discBefore && trains.size() == trainsBefore);
        CHECK(st.dirty && st.wakePending && !sheng_dp_hw_owned());
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(discoveries == discBefore + 1u && st.appliedActive && st.snap.trained);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R20-m2 (captured HPD-low forced reprobeReq / reprobeRetry crossing PM quiesce+wake OR
    // identical HPD-low altmode notification while standby clocks are gated):
    // In-flight visibility + stale-snapshot requeue MUST preserve forced probe & re-arm wakePending.
    for (unsigned lowCase = 0u; lowCase < 3u; ++lowCase) {
        // 0 = explicit reprobeReq across PM quiesce+wake
        // 1 = attachment-scoped reprobeRetry across PM quiesce+wake
        // 2 = explicit reprobeReq across identical HPD-low altmode notify while clocks gated
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t lowPkt[21]{};
        sheng_dp_put32(lowPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(lowPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        lowPkt[13] = SHENG_DP_ORI_NORMAL;
        lowPkt[14] = SHENG_DP_MUX_USB3_DP;
        lowPkt[20] = 0u; // HPD low
        sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
        workerPass();
        CHECK(st.phyAuxReady && !st.extClockDemanded);
        if (lowCase == 1u) {
            st.reprobeRetry = true;
            st.extClockDemanded = true;
        } else {
            CHECK(sheng_dp_control(1, 1) == 0);
            CHECK(st.reprobeReq && st.extClockDemanded && !st.wakePending);
        }
        bool injected = false;
        const unsigned discBefore = discoveries;
        const auto trainsBefore = trains.size();
        const uint64_t cancelBefore = lastExtClockCancelGen;
        duringWorker = [&] {
            if (!injected) {
                injected = true;
                standbyExtClockReadyVal = false;
                standbyExtClockReqVal = false;
                if (lowCase < 2u) {
                    sheng_dp_sleep_quiesce();
                    sheng_dp_sleep_wake();
                    CHECK(st.wakePending);
                } else {
                    sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
                    CHECK(st.wakePending && st.extClockDemanded && lastExtClockCancelGen == cancelBefore);
                }
            }
        };
        workerPass();
        duringWorker = nullptr;
        CHECK(injected && discoveries == discBefore && trains.size() == trainsBefore);
        CHECK(st.wakePending && (lowCase == 1u ? st.reprobeRetry : st.reprobeReq));
        // While clocks stay gated, worker waits in wakePending (0 premature discovery/training)!
        workerPass();
        CHECK(discoveries == discBefore && trains.size() == trainsBefore && st.wakePending);
        // Once clocks open, wakePending completes and forced probe trains cleanly!
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(discoveries == discBefore + 1u && st.appliedActive && st.snap.trained);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R19-m2: worker pass running INSIDE sheng_dp_altmode_receive()'s unlocked dpRequestExtClockGen()
    // for HPD-low -> HPD-high while standby clocks are gated MUST see wakePending==true atomically
    // with dirty==true and perform 0 premature discovery or training until clocks become ready.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        uint8_t lowPkt[21]{}, highPkt[21]{};
        sheng_dp_put32(lowPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(lowPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        lowPkt[13] = SHENG_DP_ORI_NORMAL;
        lowPkt[14] = SHENG_DP_MUX_USB3_DP;
        lowPkt[20] = 0u;
        sheng_dp_put32(highPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(highPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        highPkt[13] = SHENG_DP_ORI_NORMAL;
        highPkt[14] = SHENG_DP_MUX_USB3_DP;
        highPkt[20] = 1u << 6;
        sheng_dp_altmode_receive(lowPkt, sizeof(lowPkt), nullptr);
        workerPass();
        CHECK(st.phyAuxReady && st.phyAuxRoutingValid && !st.extClockDemanded && !st.wakePending);
        standbyExtClockReqVal = false;
        const unsigned discBefore = discoveries;
        const auto trainsBefore = trains.size();
        bool workerRanInsideReq = false;
        onExtClockReq = [&] {
            if (!workerRanInsideReq) {
                workerRanInsideReq = true;
                CHECK(st.dirty && st.wakePending);
                workerPass();
            }
        };
        sheng_dp_altmode_receive(highPkt, sizeof(highPkt), nullptr);
        onExtClockReq = nullptr;
        CHECK(workerRanInsideReq && discoveries == discBefore && trains.size() == trainsBefore);
        CHECK(st.dirty && st.wakePending && st.extClockDemanded);
        // Once clocks open -> wakePending completes, then HPD-high discovers & trains cleanly!
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(discoveries == discBefore + 1u && st.appliedActive && st.snap.trained);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R17-m3: control(1,6) (lane-map), control(1,7) (mode-cycle), and control(1,4) (TPG-on) reviving
    // a routing-exhausted HPD-high attachment — including when injected AFTER the idle worker samples
    // wakePending=false while standby clocks are gated — MUST recheck wakePending before consuming
    // work flags (0 wasted discovery/train), restore shared clocks first, and then activate cleanly.
    for (int ctrl : {6, 7, 4}) {
        ShengDpState st = {};
        setupSink(st, lock);
        struct ReviveDisplay { unsigned plugs = 0; bool failFirst = true; } rdisp{};
        sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
            if (!on) { CHECK(sheng_dp_dpu_stop()); return; }
            auto &d = *static_cast<ReviveDisplay *>(ctx);
            ++d.plugs;
            if (d.failFirst) { d.failFirst = false; return; } // simulate transient gated clock on 1st plug
            CHECK(sheng_dp_dpu_start_checked(&gDp->snap.edid.modes[0], 0, 0, true, ctx, gen));
        }, &rdisp);
        qmpFail = true;
        uint8_t pkt[21]{};
        sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        pkt[13] = SHENG_DP_ORI_NORMAL;
        pkt[14] = SHENG_DP_MUX_USB3_DP;
        pkt[20] = 1u << 6;
        sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        for (unsigned a = 0u; a <= ShengDpState::kMaxStartRetries; ++a) workerPass();
        workerPass(); // finish exhausted cleanup
        CHECK(st.routingExhausted && st.startRetries == ShengDpState::kMaxStartRetries && !st.extClockDemanded);
        qmpFail = false;
        // Inject revival control right after worker's initial wakePending=false unlock while clocks are gated!
        standbyExtClockReqVal = false;
        unsigned unlocks = 0u;
        bool lateInjected = false;
        const unsigned discBeforeLate = discoveries;
        const auto trainsBeforeLate = trains.size();
        onLockUnlock = [&] {
            ++unlocks;
            // Unlock #1 = dpTryPendingTeardownUnlocked(true); Unlock #2 = wakePending=false snapshot!
            if (unlocks == 2u && !lateInjected) {
                lateInjected = true;
                CHECK(sheng_dp_control(1, ctrl) == 0);
            }
        };
        workerPass();
        onLockUnlock = nullptr;
        // Late control was NOT consumed before clock readiness: 0 discovery/train, control preserved, wakePending armed!
        CHECK(lateInjected && discoveries == discBeforeLate && trains.size() == trainsBeforeLate);
        CHECK(!st.routingExhausted && st.startRetries == 0u && st.wakePending && !sheng_dp_hw_owned());
        CHECK((ctrl == 6 && st.toggleLaneMapReq) || (ctrl == 7 && st.cycleModeReq) || (ctrl == 4 && st.tpgOnReq));
        // Now standby clocks open -> Pass 1 completes wakePending, Pass 2+ executes preserved control cleanly!
        standbyExtClockReqVal = true;
        const unsigned reqBefore = standbyExtClockReqCalls;
        workerPass();
        CHECK(standbyExtClockReqCalls > reqBefore && !st.wakePending && st.extClockDemanded);
        workerPass();
        if (ctrl == 4) {
            CHECK(st.snap.tpg_enabled && st.snap.mainlink_ready && st.startRetries == 0u);
        } else {
            CHECK(rdisp.plugs == 1u && st.dirty && st.startRetries == 1u);
            workerPass();
            CHECK(rdisp.plugs == 2u && st.dpuActive && st.linkReady && st.hotplugReported && st.startRetries == 0u);
        }
        sheng_dp_set_hotplug_cb(nullptr, &rdisp);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R15-m1: fresh stage-2 attachment where FSA4480 fails (!fsaOk) while PS5169 still switches to DP4
    // MUST mark usbMuxTeardownPending=true BEFORE modifying either switch so a superseding USB3_ONLY
    // notification restores PS5169 back to SHENG_PS5169_USB instead of leaving it stuck in DP4.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        st.snap.stage = 2u;
        fsaFail = true;
        retimer.clear();
        uint8_t dp4High[21]{};
        sheng_dp_put32(dp4High, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(dp4High + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        dp4High[13] = SHENG_DP_ORI_NORMAL;
        dp4High[14] = SHENG_DP_MUX_DP4LN;
        dp4High[20] = 1u << 6;
        sheng_dp_altmode_receive(dp4High, sizeof(dp4High), nullptr);
        workerPass();
        CHECK(st.usbMuxTeardownPending && st.snap.stage == 2u && !st.phyAuxReady && !st.auxClkOn);
        CHECK(!retimer.empty() && retimer.back() == SHENG_PS5169_DP4);
        fsaFail = false;
        retimer.clear();
        uint8_t usbOnly[21]{};
        sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbOnly[13] = SHENG_DP_ORI_NORMAL;
        usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
        sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        workerPass();
        CHECK(!st.usbMuxTeardownPending && !st.pmTeardownPending && !sheng_dp_hw_owned());
        CHECK(!retimer.empty() && retimer.back() == SHENG_PS5169_USB);
    }
    // R15-m2: failed routing init, orientation change, HPD-low, or coalesced HPD-low/high before
    // worker runs MUST clear snap.dpcd_ok and suppress D3 (0 writes) while preserving keepValid on
    // same-attachment HPD transitions; normal unchanged connected sleep MUST issue exactly 1 D3 write.
    for (unsigned d3Case = 0u; d3Case < 5u; ++d3Case) {
        // 0 = failed QMP init before PM; 1 = orientation change before worker;
        // 2 = HPD-low before worker (keepValid preserved); 3 = coalesced HPD-low+high before worker;
        // 4 = positive control: unchanged connected sleep issues exactly 1 D3 write!
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        st.snap.dpcd_ok = 1u;
        st.keepValid = true;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        auto sendPkt = [](uint8_t ori, uint8_t mux, bool hpd) {
            uint8_t pkt[21]{};
            sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            pkt[13] = ori;
            pkt[14] = mux;
            pkt[20] = hpd ? (1u << 6) : 0u;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        };
        qmpFail = (d3Case == 0u);
        if (d3Case <= 1u) {
            sendPkt(SHENG_DP_ORI_REVERSE, SHENG_DP_MUX_DP4LN, true);
            if (d3Case == 0u) workerPass();
            CHECK(st.snap.dpcd_ok == 0u && !st.keepValid);
        } else if (d3Case == 2u) {
            sendPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_DP4LN, false);
            CHECK(st.snap.dpcd_ok == 0u && st.keepValid);
        } else if (d3Case == 3u) {
            sendPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_DP4LN, false);
            sendPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_DP4LN, true);
            CHECK(st.snap.dpcd_ok == 0u && st.keepValid);
        }
        d3Writes = 0u;
        if (d3Case < 4u) {
            CHECK(!sheng_dp_set_sink_power(false));
            CHECK(!sheng_dp_set_sink_power(true));
            sheng_dp_sleep_quiesce();
            CHECK(d3Writes == 0u && !st.phyAuxReady && !st.phyAuxRoutingValid && !sheng_dp_hw_owned());
        } else {
            sheng_dp_sleep_quiesce();
            CHECK(d3Writes == 1u && !st.phyAuxReady && !st.phyAuxRoutingValid && !sheng_dp_hw_owned());
        }
        qmpFail = false;
    }
    // R15-m3, R16-m1 & R17-m1: an HPD-high USB3_DP dock suffering 3 transient routing failures whose
    // final retry succeeds routing with EITHER an idle downstream branch (sink_count=0), temporarily
    // unanswered DPCD (dpcd_ok=0), OR dp=1 discovery-only with valid DPCD & missing EDID MUST reset
    // startRetries=0 so a subsequent HPD IRQ triggers rediscovery (not suppressed as duplicate).
    for (unsigned noSinkCase = 0u; noSinkCase < 3u; ++noSinkCase) {
        // 0 = R15-m3 idle downstream (dpcd_ok=1, sink_count=0); 1 = R16-m1 unanswered DPCD (dpcd_ok=0);
        // 2 = R17-m1 dpLevel=1 valid DPCD + initially unavailable EDID
        ShengDpState st = {};
        setupSink(st, lock);
        const auto savedSink = dockSink;
        if (noSinkCase == 0u) {
            dockSink.dpcd.downstream_present = 1u;
            dockSink.sink_count = 0u;
            dockSink.edid.valid = 0u;
            dockSink.edid.mode_count = 0u;
        } else if (noSinkCase == 1u) {
            dockSink.dpcd_ok = 0u;
        } else {
            st.dpLevel = 1u;
            dockSink.edid.valid = 0u;
            dockSink.edid.mode_count = 0u;
            dockSink.edid_bytes = 0u;
        }
        qmpFail = true;
        uint8_t dockHigh[21]{};
        sheng_dp_put32(dockHigh, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(dockHigh + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        dockHigh[13] = SHENG_DP_ORI_NORMAL;
        dockHigh[14] = SHENG_DP_MUX_USB3_DP;
        dockHigh[20] = 1u << 6;
        sheng_dp_altmode_receive(dockHigh, sizeof(dockHigh), nullptr);
        for (unsigned i = 0u; i < ShengDpState::kMaxStartRetries; ++i) workerPass();
        CHECK(st.startRetries == ShengDpState::kMaxStartRetries && st.dirty);
        // Final retry succeeds routing -> resets startRetries=0 in ALL 3 no-training cases!
        qmpFail = false;
        workerPass();
        CHECK(st.phyAuxReady && st.phyAuxRoutingValid && !st.appliedActive);
        CHECK((st.snap.dpcd_ok != 0u) == (noSinkCase != 1u));
        CHECK(st.startRetries == 0u && !st.dirty);
        // Monitor/EDID becomes ready and dock raises HPD IRQ while HPD stays high -> must set dirty!
        dockSink = savedSink;
        uint8_t hpdIrq[21]{};
        sheng_dp_put32(hpdIrq, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(hpdIrq + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        hpdIrq[13] = SHENG_DP_ORI_NORMAL;
        hpdIrq[14] = SHENG_DP_MUX_USB3_DP;
        hpdIrq[20] = (1u << 7) | (1u << 6); // hpd_irq=1, hpd_state=1
        const unsigned discBefore = discoveries;
        sheng_dp_altmode_receive(hpdIrq, sizeof(hpdIrq), nullptr);
        CHECK(st.dirty);
        workerPass();
        if (noSinkCase < 2u) {
            CHECK(discoveries == discBefore + 1u && st.appliedActive && st.snap.trained && st.linkReady);
        } else {
            CHECK(discoveries == discBefore + 1u && st.snap.edid.valid && st.snap.edid.mode_count > 0u);
        }
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R14-m1: orientation-changing active reconnect without an intermediate inactive notification, AND
    // PAN link reset (sheng_dp_altmode_reset_link), MUST invalidate keepValid & resumeTaken (while
    // same-attachment HPD-low keeps keepValid intact).
    {
        ShengDpState st = {};
        setupSink(st, lock);
        postAlt(true, false);
        st.keepValid = true;
        st.resumeTaken = true;
        // Same-attachment HPD-low preserves keepValid.
        postAlt(false, false);
        CHECK(st.keepValid);
        // Orientation flip directly to active DP (no intermediate inactive notice) invalidates keepValid & resumeTaken.
        postAlt(true, true);
        CHECK(!st.keepValid && !st.resumeTaken);
        // PAN link reset also invalidates keepValid & resumeTaken.
        st.keepValid = true;
        st.resumeTaken = true;
        sheng_dp_altmode_reset_link();
        CHECK(!st.keepValid && !st.resumeTaken);
    }
    // R14-m2: stalled explicit teardown (control=3) records originating attachGen; if a newer USB3 or
    // active DP attachment arrives between passes (or during unlocked callback), the superseded teardown
    // is discarded without overwriting routing or consuming the newer attachment's dirty work.
    for (unsigned superCase = 0u; superCase < 2u; ++superCase) {
        // 0 = USB3_ONLY between passes; 1 = active DP4 reversed between passes
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        CHECK(sheng_dp_control(1, 3) == 0);
        CHECK(st.teardownReq && st.teardownReqGen == st.attachGen);
        const uint64_t origTearGen = st.teardownReqGen;
        auxBranch.stallOff = true;
        retimer.clear();
        workerPass();
        CHECK(st.teardownReq && st.teardownReqGen == origTearGen);
        auxBranch.stallOff = false;
        uint8_t newerPkt[21]{};
        sheng_dp_put32(newerPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(newerPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        if (superCase == 0u) {
            newerPkt[14] = SHENG_DP_MUX_USB3_ONLY;
        } else {
            newerPkt[13] = SHENG_DP_ORI_REVERSE;
            newerPkt[14] = SHENG_DP_MUX_DP4LN;
            newerPkt[20] = 1u << 6;
        }
        sheng_dp_altmode_receive(newerPkt, sizeof(newerPkt), nullptr);
        CHECK(st.attachGen != origTearGen && st.dirty);
        retimer.clear();
        retimerRev.clear();
        workerPass();
        CHECK(!st.teardownReq && !st.dirty && !st.usbMuxTeardownPending);
        if (superCase == 0u) {
            CHECK(!st.auxClkOn && retimer.size() == 1u && retimer[0] == SHENG_PS5169_USB);
        } else {
            CHECK(st.phyAuxReady && st.phyAuxRoutingValid && st.phyAuxFourLane && st.phyAuxReverse);
            CHECK(!retimer.empty() && retimer.back() == SHENG_PS5169_DP4 && retimerRev.back());
            IOLockLock(&lock);
            CHECK(teardownDpLocked(&st, false, false, false));
            IOLockUnlock(&lock);
        }
    }
    // R14-m3: if a reversed USB3_ONLY or active DP notice arrives during sheng_dp_sleep_quiesce()'s
    // unlocked disconnect callback, PM derives BOTH USB/SAFE routing AND orientation from the single
    // post-callback snapshot and suppresses D3 — BOTH on clean teardown AND on stalled AUX.
    for (unsigned injectCase = 0u; injectCase < 4u; ++injectCase) {
        // 0 = USB3_ONLY clean; 1 = USB3_ONLY stalled AUX; 2 = active DP4 reversed; 3 = active USB3_DP reversed
        const bool stallPm = (injectCase == 1u);
        const bool wantUsb = (injectCase != 2u);
        const bool activeInject = (injectCase >= 2u);
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        st.snap.reverse = 0u;
        st.snap.dpcd_ok = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        st.hotplugReported = true;
        bool injected = false;
        uint8_t revPkt[21]{};
        sheng_dp_put32(revPkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(revPkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        revPkt[13] = SHENG_DP_ORI_REVERSE;
        revPkt[14] = (injectCase == 2u) ? SHENG_DP_MUX_DP4LN
                   : (injectCase == 3u) ? SHENG_DP_MUX_USB3_DP : SHENG_DP_MUX_USB3_ONLY;
        revPkt[20] = activeInject ? (1u << 6) : 0u;
        struct PmHookCtx { bool *injected; const uint8_t *pkt; size_t len; } pctx{&injected, revPkt, sizeof(revPkt)};
        st.hotplugCtx = &pctx;
        st.hotplugCb = [](bool conn, void *ctx, uint64_t) {
            auto *h = static_cast<PmHookCtx *>(ctx);
            if (!conn && !*h->injected) {
                *h->injected = true;
                sheng_dp_altmode_receive(h->pkt, static_cast<uint32_t>(h->len), nullptr);
            }
        };
        auxBranch.stallOff = stallPm;
        retimer.clear();
        retimerRev.clear();
        qmpCalls.clear();
        d3Writes = 0u;
        sheng_dp_sleep_quiesce();
        CHECK(injected && d3Writes == 0u);
        if (!stallPm) {
            CHECK(!st.pmTeardownPending);
            CHECK(!retimer.empty() && retimer.back() == (wantUsb ? SHENG_PS5169_USB : SHENG_PS5169_SAFE) &&
                  retimerRev.back());
            CHECK(!qmpCalls.empty() && !qmpCalls.back().dp && qmpCalls.back().reverse);
            if (activeInject) {
                sheng_dp_sleep_wake();
                CHECK(st.dirty && st.wakePending);
            }
        } else {
            CHECK(st.pmTeardownPending && st.pmTeardownUsbOnly && st.pmTeardownReverse &&
                  st.pmTeardownGen == st.attachGen);
            auxBranch.stallOff = false;
            sheng_dp_sleep_wake();
            workerPass();
            CHECK(!st.pmTeardownPending && !st.usbMuxTeardownPending && !st.auxClkOn);
            CHECK(!retimer.empty() && retimer.back() == SHENG_PS5169_USB && retimerRev.back());
            CHECK(!qmpCalls.empty() && !qmpCalls.back().dp && qmpCalls.back().reverse);
        }
        st.hotplugCb = nullptr;
        st.hotplugCtx = nullptr;
    }
    // R14-m4: after stalled USB-only teardown clears AUX via preliminary quiesce (gDpHwOwned==0 while
    // usbMuxTeardownPending==true), if PM enters during unlocked wantHotplugOff disconnect, PM includes
    // usbMuxTeardownPending in hadHw and finishes USB mux restoration (clearing dpActiveFlag & pending).
    {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        st.dpActiveFlag = 1u;
        uint8_t usbOnly[21]{};
        sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
        // Pass 1: AUX disable stalls -> usbMuxTeardownPending=true, quiescePending=true, dirty=true.
        auxBranch.stallOff = true;
        sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        workerPass();
        CHECK(st.usbMuxTeardownPending && st.quiescePending && st.dirty && st.auxClkOn);
        // Pass 2: AUX stall clears; preliminary quiesce stops AUX (gDpHwOwned==0, usbMuxTeardownPending==true),
        // then PM enters during unlocked wantHotplugOff disconnect callback.
        auxBranch.stallOff = false;
        st.hotplugReported = true;
        bool pmRan = false;
        struct PmOnlyPendingCtx { ShengDpState *st; bool *ran; } m4ctx{&st, &pmRan};
        st.hotplugCtx = &m4ctx;
        st.hotplugCb = [](bool conn, void *ctx, uint64_t) {
            auto *h = static_cast<PmOnlyPendingCtx *>(ctx);
            if (!conn && !*h->ran) {
                *h->ran = true;
                // Prove usbMuxTeardownPending is the SOLE active hadHw condition when PM enters!
                CHECK(!sheng_dp_hw_owned() && !h->st->phyAuxReady && !h->st->hotplugReported &&
                      !h->st->pmTeardownPending && h->st->usbMuxTeardownPending);
                sheng_dp_sleep_quiesce();
            }
        };
        retimer.clear();
        workerPass();
        CHECK(pmRan && st.systemSleeping && !st.usbMuxTeardownPending && !st.dpActiveFlag);
        CHECK(!retimer.empty() && retimer.back() == SHENG_PS5169_USB);
        st.hotplugCb = nullptr;
        st.hotplugCtx = nullptr;
    }
    // FSA/PS5169/QMP USB restoration autonomously after sheng_dp_sleep_wake() with zero intervening
    // altmode notifications, clearing dpActiveFlag and usbMuxTeardownPending and publishing a newer cancel.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_USB3_DP;
        st.alt.orientation = SHENG_DP_ORI_REVERSE;
        st.alt.hpd_state = 0u;
        st.snap.reverse = 1u;
        st.dpActiveFlag = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, false, true));
        auxBranch.stallOff = true;
        retimer.clear();
        qmpCalls.clear();
        sheng_dp_sleep_quiesce();
        CHECK(st.systemSleeping && st.auxClkOn && !st.phyAuxReady && st.quiescePending &&
              st.usbMuxTeardownPending && st.pmTeardownPending && st.pmTeardownUsbOnly && st.pmTeardownReverse);
        CHECK(sheng_dp_sleep_quiesce_failed() && sheng_dp_hw_owned());
        // Wake with zero shared-clock demand and zero new altmode notifications.
        sheng_dp_sleep_wake();
        CHECK(!st.systemSleeping && !st.wakePending && !st.dirty && st.pmTeardownPending);
        auxBranch.stallOff = false;
        standbyExtClockCancelCalls = 0u;
        const uint64_t genBeforeWakeCleanup = st.extClockDemandGen;
        workerPass();
        CHECK(!st.auxClkOn && !st.quiescePending && !st.usbMuxTeardownPending && !st.pmTeardownPending && !st.dpActiveFlag);
        CHECK(!sheng_dp_hw_owned() && !sheng_dp_sleep_quiesce_failed());
        CHECK(!retimer.empty() && retimer.back() == SHENG_PS5169_USB);
        CHECK(!qmpCalls.empty() && !qmpCalls.back().dp && qmpCalls.back().reverse);
        CHECK(standbyExtClockCancelCalls == 1u && lastExtClockCancelGen > genBeforeWakeCleanup &&
              lastExtClockCancelGen == st.extClockDemandGen);
    }
    // R13-m2: if a newer USB3_ONLY notification arrives while DP lock is dropped in notifyHotplugUnlocked(false)
    // for an inactive SAFE teardown, the stale SAFE snapshot MUST NOT overwrite USB routing; worker requeues
    // and applies USB3_ONLY on the next pass.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        st.hotplugReported = true;
        bool injected = false;
        uint8_t usbOnly[21]{};
        sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
        struct HookCtx { bool *injected; const uint8_t *pkt; size_t len; } hctx{&injected, usbOnly, sizeof(usbOnly)};
        st.hotplugCtx = &hctx;
        st.hotplugCb = [](bool conn, void *ctx, uint64_t) {
            auto *h = static_cast<HookCtx *>(ctx);
            if (!conn && !*h->injected) {
                *h->injected = true;
                sheng_dp_altmode_receive(h->pkt, static_cast<uint32_t>(h->len), nullptr);
            }
        };
        // First deliver SAFE (mux_ctrl = 0) to start inactive teardown.
        uint8_t safePkt[21]{};
        sheng_dp_put32(safePkt, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(safePkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        safePkt[14] = 0u; // SAFE (disconnected) mux_ctrl
        retimer.clear();
        sheng_dp_altmode_receive(safePkt, sizeof(safePkt), nullptr);
        workerPass();
        // Stale SAFE teardown was aborted (retimer untouched, dirty requeued for USB3_ONLY).
        CHECK(injected && retimer.empty() && st.dirty && st.alt.mux_ctrl == SHENG_DP_MUX_USB3_ONLY);
        workerPass();
        CHECK(!st.auxClkOn && !st.phyAuxReady && !st.usbMuxTeardownPending && !st.dirty);
        CHECK(retimer.size() == 1u && retimer[0] == SHENG_PS5169_USB);
        st.hotplugCb = nullptr;
        st.hotplugCtx = nullptr;
    }
    // B1-B (initial AUX RCG poll & retryStreamLocked): sheng_dp_hw_owned() MUST already be true
    // INSIDE a stalled initial AUX RCG UPDATE poll (before dispccEnableAuxClk() returns) and after retryStreamLocked().
    {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(!sheng_dp_hw_owned());
        auxRcg.stallReparent = true;
        bool sawOwnedInsideAuxRcgPoll = false;
        onRd = [&](uintptr_t base, uint32_t off) {
            if (base == kCc && off == SHENG_DISPCC_DPTX0_AUX_RCG && auxRcg.busy) {
                sawOwnedInsideAuxRcgPoll = sheng_dp_hw_owned();
            }
        };
        CHECK(!dispccEnableAuxClk(&st));
        onRd = nullptr;
        CHECK(sawOwnedInsideAuxRcgPoll && !st.clkSetupInProgress && st.auxRcgUpdatePending && sheng_dp_hw_owned());
        auxRcg.stallReparent = false;
        CHECK(dpQuiesceLinkLocked(&st, false));
        CHECK(!st.auxRcgUpdatePending && !st.quiescePending && !sheng_dp_hw_owned());
        // retryStreamLocked() sets quiescePending and immediately publishes sheng_dp_hw_owned()==true.
        CHECK(retryStreamLocked(&st) && st.quiescePending && sheng_dp_hw_owned());
        CHECK(dpQuiesceLinkLocked(&st, false) && !sheng_dp_hw_owned());
    }
    // m3 (delayed USB-only request vs worker teardown): USB-only notify sees pending link/PHY-PLL cleanup,
    // captures demandGen G, unlocks, and gets delayed until worker teardown finishes and cancels G+1.
    // Revalidation after BOTH true and false request returns emits a strictly newer compensating cancel > G+1
    // and never re-arms wakePending or leaves extClockDemanded set.
    for (bool reqResult : {true, false}) {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        st.phyAuxReady = true;
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        st.extClockDemanded = true;
        standbyExtClockReadyVal = reqResult;
        standbyExtClockReqVal = reqResult;
        standbyExtClockReqCalls = 0u;
        standbyExtClockCancelCalls = 0u;
        lastExtClockReqGen = 0u;
        lastExtClockCancelGen = 0u;
        uint64_t workerCancelGen = 0u;
        uint64_t delayedReqGen = 0u;
        onExtClockReq = [&]() {
            delayedReqGen = lastExtClockReqGen;
            // Worker runs to completion while altmode_receive is unlocked before/during dpRequestExtClockGen.
            workerPass();
            workerCancelGen = lastExtClockCancelGen;
        };
        uint8_t usbOnly[21]{};
        sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
        sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        onExtClockReq = nullptr;
        CHECK(!st.phyAuxReady && !st.auxClkOn && !st.extClockDemanded && !st.wakePending);
        CHECK(delayedReqGen > 0u && workerCancelGen > delayedReqGen);
        CHECK(standbyExtClockCancelCalls >= 2u && lastExtClockCancelGen > workerCancelGen &&
              lastExtClockCancelGen == st.extClockDemandGen);
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
    }
    // m3 (PM sleep_quiesce vs delayed pre-sleep ext-clock request): USB-only notify sees pending link/PHY-PLL
    // cleanup, captures gen G, unlocks, and delays until sheng_dp_sleep_quiesce() tears down HW cleanly.
    // Clean PM teardown (both hadHw and !hadHw) MUST publish a strictly newer cancelGen > G so Standby
    // rejects delayed request G on wake even before sheng_dp_sleep_wake() clears st.systemSleeping,
    // while failed PM teardown (stillPowered=true) must NOT cancel shared clocks.
    for (bool withHw : {true, false}) {
        ShengDpState st = {};
        setupSink(st, lock);
        if (withHw) {
            CHECK(dispccEnableAuxClk(&st));
            st.phyAuxReady = true;
            st.phyPowered = true;
            CHECK(dispccEnableLinkClks(&st));
        } else {
            st.alt.svid = SHENG_DP_SVID;
            st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
            st.alt.hpd_state = 1u;
        }
        st.extClockDemanded = true;
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        standbyExtClockReqCalls = 0u;
        standbyExtClockCancelCalls = 0u;
        lastExtClockReqGen = 0u;
        lastExtClockCancelGen = 0u;
        uint64_t delayedReqGen = 0u;
        uint64_t pmCancelGen = 0u;
        onExtClockReq = [&]() {
            delayedReqGen = lastExtClockReqGen;
            sheng_dp_sleep_quiesce();
            pmCancelGen = lastExtClockCancelGen;
        };
        if (withHw) {
            uint8_t usbOnly[21]{};
            sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
            sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        } else {
            postAlt(true);
        }
        onExtClockReq = nullptr;
        CHECK(st.systemSleeping && !st.phyAuxReady && !st.auxClkOn && !st.extClockDemanded && !st.wakePending);
        CHECK(!sheng_dp_sleep_quiesce_failed() && !sheng_dp_hw_owned());
        CHECK(delayedReqGen > 0u && pmCancelGen > delayedReqGen && pmCancelGen == st.extClockDemandGen);
        CHECK(standbyExtClockCancelCalls >= 1u);
    }
    // Failed PM teardown (stillPowered=true) must NOT publish ext-clock cancel.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        st.phyAuxReady = true;
        auxBranch.stallOff = true;
        standbyExtClockCancelCalls = 0u;
        sheng_dp_sleep_quiesce();
        CHECK(sheng_dp_sleep_quiesce_failed() && sheng_dp_hw_owned() && standbyExtClockCancelCalls == 0u);
        auxBranch.stallOff = false;
        st.systemSleeping = false;
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R11-m2: sheng_dp_request_ext_clock() validates pending/active hotplug token under st->lock,
    // allocates strictly monotonic demandGen (never 0), rejects withdrawn hotplugs with zero standby
    // calls, and compensates if demand disappears while unlocked before/during dpRequestExtClockGen().
    {
        ShengDpState st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        st.phyAuxReady = true;
        st.hotplugCb = [](bool, void *, uint64_t) {};
        st.hotplugCtx = &st;
        st.hotplugGeneration = 7u;
        st.plugPending = true;
        st.linkReady = true;
        st.snap.trained = 1u;
        standbyExtClockReqCalls = 0u;
        standbyExtClockCancelCalls = 0u;
        lastExtClockReqGen = 0u;
        lastExtClockCancelGen = 0u;
        standbyExtClockReqVal = true;
        // 1. Valid pending plug publishes strictly monotonic demandGen > 0.
        CHECK(sheng_dp_request_ext_clock(&st, 7u));
        CHECK(standbyExtClockReqCalls == 1u && lastExtClockReqGen == st.extClockDemandGen && lastExtClockReqGen > 0u);
        // 2. Withdrawn hotplug (USB-only unplug bumped hotplugGeneration & cleared plugPending, worker tore down)
        //    calling with stale generation 7 MUST return false without touching standby at all.
        uint8_t usbOnly[21]{};
        sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
        sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
        usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
        sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        workerPass();
        CHECK(!st.plugPending && st.hotplugGeneration != 7u && !st.phyAuxReady && !st.auxClkOn);
        const unsigned reqBeforeStale = standbyExtClockReqCalls;
        CHECK(!sheng_dp_request_ext_clock(&st, 7u));
        CHECK(standbyExtClockReqCalls == reqBeforeStale);
        // 3. Active pending plug passes lock check, captures demandGen G, unlocks, and gets delayed while
        //    USB-only unplug + worker teardown completes -> compensating cancel > worker cancel fires and returns false.
        st = {};
        setupSink(st, lock);
        CHECK(dispccEnableAuxClk(&st));
        st.phyAuxReady = true;
        st.hotplugCb = [](bool, void *, uint64_t) {};
        st.hotplugCtx = &st;
        st.hotplugGeneration = 9u;
        st.plugPending = true;
        st.linkReady = true;
        st.snap.trained = 1u;
        standbyExtClockReqCalls = 0u;
        standbyExtClockCancelCalls = 0u;
        lastExtClockReqGen = 0u;
        lastExtClockCancelGen = 0u;
        uint64_t plugReqGen = 0u;
        uint64_t teardownCancelGen = 0u;
        bool hooked = false;
        onExtClockReq = [&]() {
            if (hooked) return;
            hooked = true;
            plugReqGen = lastExtClockReqGen;
            sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
            workerPass();
            teardownCancelGen = lastExtClockCancelGen;
        };
        CHECK(!sheng_dp_request_ext_clock(&st, 9u));
        onExtClockReq = nullptr;
        CHECK(plugReqGen > 0u && teardownCancelGen > plugReqGen);
        CHECK(lastExtClockCancelGen > teardownCancelGen && lastExtClockCancelGen == st.extClockDemandGen);
        CHECK(!st.extClockDemanded && !st.wakePending);
    }
    // B1-B (worker teardown): ordinary USB-only disconnect / tearReq failing AUX disable after DPU stop
    // MUST keep sheng_dp_hw_owned()==true without calling sheng_dp_sleep_quiesce() so direct prepare() vetoes rails.
    for (bool viaTearReq : {false, true}) {
        ShengDpState st = {};
        setupSink(st, lock);
        st.snap.trained = 1u;
        CHECK(dispccEnableAuxClk(&st) && st.auxClkOn && sheng_dp_hw_owned());
        st.phyAuxReady = true;
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        CHECK(dpDpuStartLocked(&st, st.snap.edid.modes[0], 0x18000000u, 1920u * 4u, false));
        vsync();
        CHECK(sheng_dp_dpu_is_active() && sheng_dp_hw_owned());
        auxBranch.stallOff = true;
        if (viaTearReq) {
            st.teardownReq = true;
        } else {
            uint8_t usbOnly[21]{};
            sheng_dp_put32(usbOnly, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(usbOnly + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            usbOnly[14] = SHENG_DP_MUX_USB3_ONLY;
            sheng_dp_altmode_receive(usbOnly, sizeof(usbOnly), nullptr);
        }
        workerPass();
        // DPU stopped & dpuActiveFlag cleared, sleep_quiesce never called, yet AUX stays owned -> sheng_dp_hw_owned()==true!
        CHECK(!st.dpuActive && !st.dpuActiveFlag && !sheng_dp_dpu_is_active());
        CHECK(!sheng_dp_sleep_quiesce_failed());
        CHECK(st.auxClkOn && st.quiescePending && sheng_dp_hw_owned());
        auxBranch.stallOff = false;
        workerPass();
        CHECK(!st.auxClkOn && !st.phyAuxReady && !st.quiescePending && !sheng_dp_hw_owned());
    }
    // m3: already-ready postAlt(true) publishes attachGen+1, and attachGen change during 150ms settle restarts wakePending.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
        standbyExtClockReqCalls = 0u;
        lastExtClockReqGen = 0u;
        postAlt(false);
        postAlt(true);
        CHECK(standbyExtClockReqCalls >= 1u && lastExtClockReqGen == st.extClockDemandGen &&
              lastExtClockReqGen > lastExtClockCancelGen);
        // Simulate attachGen bump during 150ms settle while continuing demand exists -> restarts wakePending.
        st.systemSleeping = true;
        sheng_dp_sleep_wake();
        CHECK(st.wakePending);
        standbyExtClockReqCalls = 0u;
        struct Poll {};
        unsigned sleeps = 0u;
        asleep = [&]() {
            if (++sleeps == 1u) {
                // Bump attachGen while active DP altmode still needs clocks (e.g. orientation/lane change).
                postAlt(true, true);
            } else {
                throw Poll{};
            }
        };
        try { dpWorker(&st, 0); } catch (const Poll &) {}
        asleep = nullptr;
        CHECK(!st.lock->depth);
        // Second demand pass published a strictly newer extClockDemandGen after restarting wakePending.
        CHECK(standbyExtClockReqCalls >= 2u && lastExtClockReqGen == st.extClockDemandGen);
    }
    // m3: disconnect racing queued ext-clock request inside workerPass() cancels stale demand without re-arming wakePending.
    for (bool reqResult : {true, false}) {
        ShengDpState st = {};
        setupSink(st, lock);
        st.systemSleeping = true;
        sheng_dp_sleep_wake();
        CHECK(st.wakePending && !st.systemSleeping);
        standbyExtClockReadyVal = false;
        standbyExtClockReqVal = reqResult;
        standbyExtClockReqCalls = 0u;
        standbyExtClockCancelCalls = 0u;
        unsigned cancelAfterReq = 0u;
        onExtClockReq = [&]() {
            postAlt(false);
            cancelAfterReq = standbyExtClockCancelCalls;
        };
        workerPass();
        onExtClockReq = nullptr;
        CHECK(standbyExtClockReqCalls == 1u);
        CHECK(cancelAfterReq >= 1u && standbyExtClockCancelCalls > cancelAfterReq);
        CHECK(!st.wakePending);
    }
    // m3: disconnect arriving during the 150 ms settle sleep after ext-clock request cancels stale demand.
    {
        ShengDpState st = {};
        setupSink(st, lock);
        st.systemSleeping = true;
        sheng_dp_sleep_wake();
        CHECK(st.wakePending);
        standbyExtClockReadyVal = false;
        standbyExtClockReqVal = true;
        standbyExtClockReqCalls = 0u;
        standbyExtClockCancelCalls = 0u;
        struct Poll {};
        unsigned sleeps = 0u;
        unsigned cancelAfterPost = 0u;
        asleep = [&]() {
            if (++sleeps == 1u) {
                postAlt(false);
                cancelAfterPost = standbyExtClockCancelCalls;
            } else {
                throw Poll{};
            }
        };
        try { dpWorker(&st, 0); } catch (const Poll &) {}
        asleep = nullptr;
        CHECK(!st.lock->depth);
        CHECK(standbyExtClockReqCalls == 1u);
        CHECK(cancelAfterPost >= 1u && standbyExtClockCancelCalls > cancelAfterPost);
        CHECK(!st.wakePending);
        standbyExtClockReadyVal = true;
        standbyExtClockReqVal = true;
    }
    // R19-M1: after PM AUX CLK_OFF stall saves pmTeardownGen=G, an HPD-low/high OR orientation-change
    // rollover advances attachGen while standby clocks remain unavailable; pre-clock cleanup MUST
    // refresh from the CURRENT attachment snapshot (never applying obsolete routing), drain AUX
    // shutdown (gDpHwOwned==0, cancel gen published), preserve new recovery work, and activate once clocks open.
    for (unsigned rollCase = 0u; rollCase < 2u; ++rollCase) {
        // 0 = HPD-low/high rollover; 1 = orientation+mux rollover (DP4 NORMAL -> USB3_DP REVERSE)
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        CHECK(sheng_dp_control(1, 3) == 0);
        auxBranch.stallOff = true;
        sheng_dp_sleep_quiesce();
        CHECK(st.systemSleeping && st.pmTeardownPending && !st.pmTeardownUsbOnly && !st.pmTeardownReverse);
        CHECK(st.auxClkOn && sheng_dp_hw_owned());
        auxBranch.stallOff = false;
        standbyExtClockReqVal = false;
        sheng_dp_sleep_wake();
        auto postPkt = [](uint8_t ori, uint8_t mux, bool hpd) {
            uint8_t pkt[21]{};
            sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            pkt[13] = ori;
            pkt[14] = mux;
            pkt[20] = hpd ? (1u << 6) : 0u;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        };
        if (rollCase == 0u) {
            postPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_DP4LN, false);
            postPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_DP4LN, true);
        } else {
            postPkt(SHENG_DP_ORI_REVERSE, SHENG_DP_MUX_USB3_DP, true);
        }
        CHECK(st.pmTeardownPending && st.pmTeardownGen != st.attachGen && st.dirty && st.wakePending);
        const uint64_t genBefore = st.extClockDemandGen;
        const auto offBefore = fullPowerOffs;
        retimer.clear();
        retimerRev.clear();
        qmpCalls.clear();
        workerPass();
        CHECK(fullPowerOffs == offBefore + 1u);
        CHECK(!st.pmTeardownPending && !st.usbMuxTeardownPending && !st.auxClkOn && !st.phyAuxReady);
        CHECK(!sheng_dp_hw_owned() && !st.extClockDemanded && lastExtClockCancelGen > genBefore);
        CHECK(st.dirty && st.wakePending);
        const uint8_t wantRet = (rollCase == 0u) ? SHENG_PS5169_SAFE : SHENG_PS5169_USB;
        const bool wantRev = (rollCase == 1u);
        CHECK(!retimer.empty() && retimer.back() == wantRet && retimerRev.back() == wantRev);
        CHECK(!qmpCalls.empty() && !qmpCalls.back().dp && qmpCalls.back().reverse == wantRev);
        // Once standby clocks open, wakePending completes and preserved new attachment recovers cleanly!
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(st.phyAuxReady && st.phyAuxRoutingValid && st.appliedActive && st.snap.trained);
        CHECK(st.phyAuxFourLane == (rollCase == 0u) && st.phyAuxReverse == wantRev);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R20-M1: ordinary USB-only detach AND explicit control(1,3) stalling on AUX CLK_OFF (WITHOUT PM
    // involvement) followed by HPD-high rollover while standby clocks remain unavailable MUST still
    // drain AUX shutdown & restore current mux BEFORE wakePending, drop gDpHwOwned==0, publish a
    // strictly newer cancel gen, preserve new activation work, and activate once clocks open.
    for (unsigned ordCase = 0u; ordCase < 2u; ++ordCase) {
        // 0 = ordinary USB3_ONLY detach AUX stall -> USB3_DP REVERSE HPD-high rollover
        // 1 = explicit control(1,3) AUX stall -> DP4 REVERSE HPD-high rollover
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        auto postPkt = [](uint8_t ori, uint8_t mux, bool hpd) {
            uint8_t pkt[21]{};
            sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            pkt[13] = ori;
            pkt[14] = mux;
            pkt[20] = hpd ? (1u << 6) : 0u;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        };
        auxBranch.stallOff = true;
        if (ordCase == 0u) {
            postPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_USB3_ONLY, false);
        } else {
            CHECK(sheng_dp_control(1, 3) == 0);
        }
        workerPass();
        CHECK(!st.pmTeardownPending && st.auxTeardownPending && st.usbMuxTeardownPending && st.auxClkOn && sheng_dp_hw_owned());
        // AUX stall clears; HPD-high rollover arrives while standby clocks remain unavailable!
        auxBranch.stallOff = false;
        standbyExtClockReqVal = false;
        postPkt(SHENG_DP_ORI_REVERSE, (ordCase == 0u) ? SHENG_DP_MUX_USB3_DP : SHENG_DP_MUX_DP4LN, true);
        CHECK(!st.pmTeardownPending && st.auxTeardownPending && st.dirty && st.wakePending);
        const uint64_t genBefore = st.extClockDemandGen;
        const auto offBefore = fullPowerOffs;
        retimer.clear();
        retimerRev.clear();
        qmpCalls.clear();
        workerPass();
        CHECK(fullPowerOffs == offBefore + 1u);
        CHECK(!st.auxTeardownPending && !st.usbMuxTeardownPending && !st.auxClkOn && !st.phyAuxReady);
        CHECK(!sheng_dp_hw_owned() && !st.extClockDemanded && lastExtClockCancelGen > genBefore);
        CHECK(st.dirty && st.wakePending);
        const uint8_t wantRet = (ordCase == 0u) ? SHENG_PS5169_USB : SHENG_PS5169_SAFE;
        CHECK(!retimer.empty() && retimer.back() == wantRet && retimerRev.back());
        CHECK(!qmpCalls.empty() && !qmpCalls.back().dp && qmpCalls.back().reverse);
        // Once standby clocks open -> wakePending completes -> new reversed attachment activates!
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(st.phyAuxReady && st.phyAuxRoutingValid && st.appliedActive && st.snap.trained);
        CHECK(st.phyAuxFourLane == (ordCase == 1u) && st.phyAuxReverse);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    // R20-M1 (link-clock stall Pass 1 -> preliminary link drain Pass 2 -> reversed HPD-high rollover
    // injected via duringWorker on Pass 2 while standbyExtClockReqVal=false, BOTH ordinary USB3_ONLY
    // detach AND explicit control(1,3)): Pass 1 records auxTeardownPending even while link is active,
    // Pass 2 drains the link while keeping AUX, and Pass 3 immediately finishes AUX/mux cleanup
    // BEFORE entering the 50 ms wakePending clock loop!
    for (unsigned linkCase = 0u; linkCase < 2u; ++linkCase) {
        // 0 = ordinary USB3_ONLY link stall -> link drain -> USB3_DP REVERSE HPD-high rollover
        // 1 = explicit control(1,3) link stall -> link drain -> DP4 REVERSE HPD-high rollover
        ShengDpState st = {};
        setupSink(st, lock);
        st.alt.svid = SHENG_DP_SVID;
        st.alt.mux_ctrl = SHENG_DP_MUX_DP4LN;
        st.alt.orientation = SHENG_DP_ORI_NORMAL;
        st.alt.hpd_state = 1u;
        CHECK(dispccEnableAuxClk(&st));
        CHECK(phyAuxInit(&st, true, false));
        st.phyPowered = true;
        CHECK(dispccEnableLinkClks(&st));
        st.extClockDemanded = true;
        auto postPkt = [](uint8_t ori, uint8_t mux, bool hpd) {
            uint8_t pkt[21]{};
            sheng_dp_put32(pkt, SHENG_DP_ALTMODE_OWNER);
            sheng_dp_put32(pkt + 8, (SHENG_DP_SVID << 16) | SHENG_DP_ALTMODE_OP_NOTIFY_IND);
            pkt[13] = ori;
            pkt[14] = mux;
            pkt[20] = hpd ? (1u << 6) : 0u;
            sheng_dp_altmode_receive(pkt, sizeof(pkt), nullptr);
        };
        linkBranch.stallOff = true;
        if (linkCase == 0u) {
            postPkt(SHENG_DP_ORI_NORMAL, SHENG_DP_MUX_USB3_ONLY, false);
        } else {
            CHECK(sheng_dp_control(1, 3) == 0);
        }
        // Pass 1: link-clock disable stalls; auxTeardownPending MUST be recorded despite active link!
        workerPass();
        CHECK(!st.pmTeardownPending && st.auxTeardownPending && st.usbMuxTeardownPending);
        CHECK(st.quiescePending && st.linkBranchOwned && st.auxClkOn && sheng_dp_hw_owned());
        // Pass 2: link stall clears, preliminary quiesce drains link while keeping AUX, then
        // duringWorker injects reversed HPD-high rollover with standby clocks unavailable!
        linkBranch.stallOff = false;
        bool rolledOver = false;
        duringWorker = [&] {
            if (!rolledOver) {
                rolledOver = true;
                CHECK(!dpHasActivePipeOrLinkLocked(&st) && st.auxClkOn && st.phyAuxReady && st.auxTeardownPending);
                standbyExtClockReqVal = false;
                postPkt(SHENG_DP_ORI_REVERSE, (linkCase == 0u) ? SHENG_DP_MUX_USB3_DP : SHENG_DP_MUX_DP4LN, true);
            }
        };
        workerPass();
        duringWorker = nullptr;
        CHECK(rolledOver && !st.pmTeardownPending && st.auxTeardownPending && st.usbMuxTeardownPending);
        CHECK(!dpHasActivePipeOrLinkLocked(&st) && st.auxClkOn && st.dirty && st.wakePending && !st.explicitOff);
        // Pass 3 (standby clocks STILL unavailable): pre-clock cleanup drains AUX & restores current mux!
        const uint64_t genBefore = st.extClockDemandGen;
        const auto offBefore = fullPowerOffs;
        retimer.clear();
        retimerRev.clear();
        qmpCalls.clear();
        workerPass();
        CHECK(fullPowerOffs == offBefore + 1u);
        CHECK(!st.auxTeardownPending && !st.usbMuxTeardownPending && !st.auxClkOn && !st.phyAuxReady);
        CHECK(!sheng_dp_hw_owned() && !st.extClockDemanded && lastExtClockCancelGen > genBefore);
        CHECK(st.dirty && st.wakePending);
        const uint8_t wantRet = (linkCase == 0u) ? SHENG_PS5169_USB : SHENG_PS5169_SAFE;
        CHECK(!retimer.empty() && retimer.back() == wantRet && retimerRev.back());
        CHECK(!qmpCalls.empty() && !qmpCalls.back().dp && qmpCalls.back().reverse);
        // Standby clocks open -> wakePending completes -> new reversed attachment activates!
        standbyExtClockReqVal = true;
        workerPass();
        CHECK(!st.wakePending && st.extClockDemanded);
        workerPass();
        CHECK(st.phyAuxReady && st.phyAuxRoutingValid && st.appliedActive && st.snap.trained);
        CHECK(st.phyAuxFourLane == (linkCase == 1u) && st.phyAuxReverse);
        IOLockLock(&lock);
        CHECK(teardownDpLocked(&st, false, false, false));
        IOLockUnlock(&lock);
    }
    modeChanges();
    clockShutdown();
    delayedPixelUpdate();
    linkClockShutdown();
    withdrawnMode();
    delayedAuxUpdate();
    delayedTrainingFallback();
    forcedProbeRetry();
    forcedProbeWithdrawnByHpd();
    tpgRetryBudget();
    tpgOffAcrossDiscovery();
    stalledTrainingBudget(false);
    stalledTrainingBudget(true);
    stalePlug();
    activationBudget();
    replaceService();
    pendingControls();
    hotplugRecovery();
    hotplugDrain(true);
    hotplugDrain(false);
    std::printf("PASS sheng dp pipe: %u checks\n", checks.load());
}

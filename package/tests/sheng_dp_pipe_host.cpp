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
static LinkBranch linkBranch, intfBranch;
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
static uint32_t gDpLevel = 3, gPanRxCount, gPanLastLen, gPanLastOp, gPanLastRes, gPanEnAcked, gPanAckSent, gEarlyAltValid;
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
static uint32_t rd32(uintptr_t base, uint32_t off) {
    if (base == kCc) {
        if (off == SHENG_DISPCC_DPTX0_AUX_RCG) return auxRcg.read();
        if (off == SHENG_DISPCC_DPTX0_AUX_CBCR) return 0;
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
static int qcom_ps5169_set_mode(uint8_t mode, bool, uint16_t *id) {retimer.push_back(mode); *id = 0x6987; return 0;}
static int qcom_qmp_set_dp_mode(bool, bool, bool) {return 0;}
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
static void IOLockLock(IOLock *l) {l->mutex.lock(); CHECK(!l->depth++);}
static void IOLockUnlock(IOLock *l) {CHECK(!--l->depth); l->mutex.unlock();}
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
static bool dpcdWriteByte(ShengDpState *, uint32_t, uint8_t) {return true;}
static bool fsaConfigure(ShengDpState *, bool, bool) {return true;}
using wait_result_t = int;
static int current_thread() { return 0; }
static void thread_set_thread_name(int, const char *) {}
static std::function<void()> duringWorker;
static void sheng_ext_recover_scanout() { if (duringWorker) duringWorker(); }
static void probeHardwareReadOnly(ShengDpState *) {}
static void sheng_battery_pan_reenable() {}
bool sheng_dp_altmode_is_acked() { return true; }
bool sheng_display_standby_wait_awake() { return true; }
static unsigned discoveries;
static ShengDpStatusSnapshot dockSink;
bool dispccEnableAuxClk(ShengDpState *);
bool phyAuxInit(ShengDpState *, bool, bool);
void clearSinkInfo(ShengDpState *);
static bool runDpDiscoveryLocked(ShengDpState *st, bool fourLane, bool reverse, bool high, bool force) {
    CHECK(!st->linkReady && !st->hotplugReported && !st->dpuActive && !st->pixelClkOffPending);
    ++discoveries;
    st->snap.stage = 3;
    if (!dispccEnableAuxClk(st) || !phyAuxInit(st, fourLane, reverse)) return false;
    // Read the dock independently of the snapshot that discovery clears.
    clearSinkInfo(st);
    if (!high && !force) return false;
    st->snap.dpcd_ok = dockSink.dpcd_ok;
    st->snap.dpcd = dockSink.dpcd;
    st->snap.sink_count = dockSink.sink_count;
    st->snap.edid = dockSink.edid;
    st->snap.edid_bytes = dockSink.edid_bytes;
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
    unsigned plugs = 0;
    sheng_dp_set_hotplug_cb([](bool on, void *ctx, uint64_t gen) {
        if (!on) {
            CHECK(sheng_dp_dpu_stop());
            return;
        }
        auto &plugs = *static_cast<unsigned *>(ctx);
        ShengDpTiming mode = gDp->snap.edid.modes[0];
        CHECK(sheng_dp_get_resume_mode(&mode) == (plugs != 0));
        CHECK(mode.h_active == 1920 && mode.v_active == 1080);
        CHECK(sheng_dp_dpu_start_checked(&mode, 0, 0, true, ctx, gen));
        CHECK(sheng_dp_commit_resume_mode(ctx, gen));
        ++plugs;
    }, &plugs);
    postAlt(true);
    workerPass();
    CHECK(plugs == 1 && st.keepValid && !st.keepResumed);
    const auto generation = st.hotplugGeneration, since = st.keepSince;
    CHECK(sheng_dp_dpu_stop() && sheng_dp_dpu_start_checked(&hd, 0, 0, true, nullptr, 0));
    CHECK(st.dpuWidth == 1280 && st.dpuHeight == 720);
    postAlt(false); // HPD drops while the display publishes the new refresh rate.
    CHECK(!sheng_dp_hotplug_current(&plugs, generation));
    CHECK(!sheng_dp_commit_resume_mode(&plugs, generation));
    CHECK(st.keepValid && st.keepMode.h_active == 1920 && st.keepSince == since);
    CHECK(sheng_dp_dpu_stop());
    workerPass();
    CHECK(!st.snap.edid.valid && !st.dpuActive && st.keepValid);
    postAlt(true);
    workerPass();
    CHECK(plugs == 2 && st.keepResumed && st.dpuWidth == 1920 && st.dpuHeight == 1080);
    sheng_dp_set_hotplug_cb(nullptr, &plugs);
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
        workerPass();
        CHECK(auxRcg.safe() && !st.auxRcgUpdatePending && !st.quiescePending && !st.dirty);
        CHECK(fullPowerOffs == off + (scenario == Detached));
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
        st.lock = &lock; st.dispCc.va = kCc; st.mdss.va = kMdss; st.dpMmio.va = kDp; st.phyAuxReady = true; st.alt.mux_ctrl = mux;
        gDp = &st; retimer.clear();
        sheng_dp_sleep_quiesce();
        CHECK(st.systemSleeping && retimer.size() == 1);
        CHECK(retimer[0] == (mux == SHENG_DP_MUX_USB3_DP ? SHENG_PS5169_USB : SHENG_PS5169_SAFE));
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

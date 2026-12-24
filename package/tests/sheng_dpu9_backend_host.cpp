// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan/UBSan test for package/ShengDpu9Backend.cpp against GopFramebuffer NativeDpuBackend.h
// and UniXNU-sm8550-common Sm8550Dpu9*.h.
#define SHENG_DPU9_HOST_TEST 1
#include "../ShengDpu9Backend.cpp"

static uint32_t gReleaseCallbacks = 0u;
extern "C" bool sheng_dp_dpu_is_active(void) { return false; }
extern "C" void native_dpu_scanout_released(void) { ++gReleaseCallbacks; }

#include <cassert>
#include <cstdio>
#include <unordered_map>

namespace {

constexpr uint32_t kCtlFlushOff = sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush;

struct LatchEvent {
    uint64_t atNs = 0u;
    uint32_t clearMask = 0u;
    bool fired = false;
};

struct MockRegs {
    std::unordered_map<uint32_t, uint32_t> mdss;
    std::unordered_map<uint32_t, uint32_t> mdp;
    std::unordered_map<uint32_t, uint32_t> dsi[2];
    uint64_t nowNs = 1000000000ull;
    uint64_t sleepStepNs = 1000000ull;
    uint32_t sleepCalls = 0u;
    uint32_t hbb = 15u;
    uint32_t barriers = 0u;
    uint64_t expectBusyOnFlush = 0u;
    bool flushSawBusy = false;
    LatchEvent events[4]{};
    unsigned eventCount = 0u;
    uint32_t ctlFlushReads = 0u;
    uint32_t clearOnCtlFlushRead = 0u;
    uint64_t clearOnReadMinNs = 0ull;

    void hwLatchClear(uint32_t mask) {
        mdp[kCtlFlushOff] &= ~mask;
    }

    void hwLatchClearAll() {
        mdp[kCtlFlushOff] = 0u;
    }

    void fireDueEvents() {
        for (unsigned i = 0u; i < eventCount; ++i) {
            if (!events[i].fired && nowNs >= events[i].atNs) {
                events[i].fired = true;
                hwLatchClear(events[i].clearMask);
            }
        }
    }
};

uint32_t mRdMdss(void *c, uint32_t o) { auto *m = static_cast<MockRegs *>(c); return m->mdss[o]; }
void     mWrMdss(void *c, uint32_t o, uint32_t v) { static_cast<MockRegs *>(c)->mdss[o] = v; }
uint32_t mRdMdp(void *c, uint32_t o) {
    auto *m = static_cast<MockRegs *>(c);
    if (o == kCtlFlushOff) {
        ++m->ctlFlushReads;
        m->fireDueEvents();
        if (m->clearOnCtlFlushRead != 0u && m->ctlFlushReads >= m->clearOnCtlFlushRead &&
            m->nowNs >= m->clearOnReadMinNs) {
            m->hwLatchClearAll();
            m->clearOnCtlFlushRead = 0u;
        }
    }
    return m->mdp[o];
}
void     mWrMdp(void *c, uint32_t o, uint32_t v) {
    auto *m = static_cast<MockRegs *>(c);
    if (o == kCtlFlushOff) {
        if (v != 0u && m->expectBusyOnFlush != 0u) {
            assert(gDpu9.waitCoord.scanoutBusy(m->expectBusyOnFlush));
            m->flushSawBusy = true;
        }
        // Hardware CTL_FLUSH is write-1-to-set; bits clear only via simulated hardware latch.
        m->mdp[o] |= v;
        return;
    }
    m->mdp[o] = v;
}
uint32_t mRdDsi(void *c, unsigned i, uint32_t o) { return static_cast<MockRegs *>(c)->dsi[i][o]; }
void     mWrDsi(void *c, unsigned i, uint32_t o, uint32_t v) { static_cast<MockRegs *>(c)->dsi[i][o] = v; }
// Non-identity 24 MHz Mach timebase (24 ticks per microsecond) so missing nsToAbs conversion fails tests.
constexpr uint64_t kMockTicksPerNsNum = 24ull;
constexpr uint64_t kMockTicksPerNsDen = 1000ull;
uint64_t mNsToAbs(void *, uint64_t ns) {
    return (ns * kMockTicksPerNsNum + (kMockTicksPerNsDen - 1ull)) / kMockTicksPerNsDen;
}
uint64_t mNow(void *c) { return mNsToAbs(c, static_cast<MockRegs *>(c)->nowNs); }
uint32_t mHbb(void *c) { return static_cast<MockRegs *>(c)->hbb; }
void     mBar(void *c) { ++static_cast<MockRegs *>(c)->barriers; }
void     mSleepMs(void *c, uint32_t ms) {
    auto *m = static_cast<MockRegs *>(c);
    ++m->sleepCalls;
    m->nowNs += uint64_t(ms) * m->sleepStepNs;
    // Do NOT fire events in sleepMs; fireDueEvents runs on mRdMdp so post-sleep and final-poll reads are exercised.
}

} // namespace

int main() {
    MockRegs mock;
    // Live bootloader MDSS_UBWC_DEC_HW_VERSION = UBWC 4.3 (0x40030001), FDT overrides HBB to 15.
    mock.mdss[kMdssUbwcDecHwVer] = 0x40030001u;
    mock.mdss[kMdssUbwcStaticReg] = 0u;
    mock.mdss[kMdssUbwcCtrl2Reg] = 0u;
    mock.mdss[kMdssUbwcPredModeReg] = 0u;
    mock.mdp[sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcFormat] = 0x237ffu;
    mock.mdp[sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcUnpackPat] = 0x03020001u;

    gDpu9.io = {&mock, mRdMdss, mWrMdss, mRdMdp, mWrMdp, mRdDsi, mWrDsi, mNow, mHbb, mBar, mNsToAbs, mSleepMs};
    const NativeDpuBackendOps *ops = sheng_dpu9_backend_ops();
    assert(nativeDpuBackendOpsValid(ops));
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    assert(gDpu9.topo.mixers == 2u && gDpu9.topo.sliceWidth() == 1524u);
    assert(gDpu9.ubwc.highestBankBit == 15u);
    assert(native_dpu_ubwc_ready() && native_adreno_dpu_ubwc_ready());
    assert(native_dpu_ubwc_hbb() == 15u);
    // Mainline msm_mdss_6x_setup_ubwc(): swizzle=6 | bank_spread=1<<3 | (hbb-13)=2<<4 | macrotile=1<<12
    assert(mock.mdss[kMdssUbwcStaticReg] == (6u | (1u << 3) | (2u << 4) | (1u << 12)));
    assert(mock.mdss[kMdssUbwcCtrl2Reg] == 2u);
    assert(mock.mdss[kMdssUbwcPredModeReg] == 1u);

    // 1. Fullscreen BGRA layer + overlay SmartDMA-eligible layer.
    native_dpu::LayerDesc layers[2]{};
    layers[0].active = true;
    layers[0].mrEligible = true;
    layers[0].format = native_dpu::kFmtBgra8;
    layers[0].stride = 3048u * 4u;
    layers[0].iova = 0x10000000u;
    layers[0].geom = {0, 0, 3048, 2032, 0, 0, 3048, 2032};
    layers[0].surface = {0x900000000ull, 0x900800000ull, 0x901000000ull, 0x10000000u, 6048u, 1u};

    layers[1].active = true;
    layers[1].mrEligible = true;
    layers[1].format = native_dpu::kFmtL10r;
    layers[1].stride = 400u * 4u;
    layers[1].iova = 0x12000000u;
    layers[1].geom = {0, 0, 400, 200, 100, 100, 400, 200};
    layers[1].surface = {0x902000000ull, 0x902040000ull, 0x902080000ull, 0x12000000u, 80u, 2u};

    assert(ops->canScanout(ops->context, layers, 2u));
    uint64_t hint = 0u;
    mock.expectBusyOnFlush = layers[0].surface.first;
    mock.flushSawBusy = false;
    assert(ops->present(ops->context, layers, 2u, false, &hint));
    assert(mock.flushSawBusy);
    mock.expectBusyOnFlush = 0u;
    assert(hint > 1000u && gDpu9.fullPrograms == 1u && gDpu9.fastFlips == 0u);
    assert(ops->scanoutBusy(ops->context, layers[0].surface.first));

    // Pending flush prevents early latch; clearing CTL_FLUSH latches and updates activeScanoutKeys.
    uint64_t confirm = 0u;
    assert(!ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == 0u);
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(confirm > hint && gDpu9.latches == 1u);
    assert(gReleaseCallbacks == 1u);
    native_dpu::SurfaceKey live[4]{};
    assert(ops->activeScanoutKeys(ops->context, live, 4u) == 2u);

    // 2. Same-layout fast flip with new surface key: before hardware latches CTL_FLUSH,
    //    BOTH old live key and new staged key must remain busy; after latch, old key releases
    //    and native_dpu_scanout_released() fires even with waitCoord.waiters == 0.
    const uint64_t oldKey0 = layers[0].surface.first;
    const uint64_t newKey0 = 0x904000000ull;
    layers[0].iova = 0x14000000u;
    layers[0].surface.first = newKey0;
    mock.expectBusyOnFlush = newKey0;
    mock.flushSawBusy = false;
    assert(ops->present(ops->context, layers, 2u, true, &hint));
    assert(mock.flushSawBusy);
    mock.expectBusyOnFlush = 0u;
    assert(gDpu9.fastFlips == 1u && gDpu9.fullPrograms == 1u);
    assert(!ops->pollLatched(ops->context, &confirm));
    // Unlatched commit must NOT be overwritten by a subsequent present while CTL_FLUSH is still pending.
    layers[0].surface.first = 0x905000000ull;
    assert(!ops->present(ops->context, layers, 2u, true, &hint));
    assert(ops->scanoutBusy(ops->context, newKey0));
    assert(!ops->scanoutBusy(ops->context, 0x905000000ull));
    layers[0].surface.first = newKey0;
    assert(ops->scanoutBusy(ops->context, oldKey0));
    assert(ops->scanoutBusy(ops->context, newKey0));
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(!ops->scanoutBusy(ops->context, oldKey0));
    assert(ops->scanoutBusy(ops->context, newKey0));
    assert(gReleaseCallbacks == 2u);
    // The scanoutReleased() hook is invoked BY native_dpu_scanout_released(), which
    // wakes Adreno waiters afterwards; the hook must not call back into it (recursion).
    ops->scanoutReleased(ops->context);
    assert(gReleaseCallbacks == 2u);
    layers[0].surface.first = oldKey0;

    // 3. Scaled NV12 video layer with CSC10 + QSEED4 v3.2.
    native_dpu::LayerDesc vid{};
    vid.active = true;
    vid.format = native_dpu::kFmtNv12Video;
    vid.iova = 0x20000000u;
    vid.geom = {0, 0, 1920, 1080, 0, 0, 3048, 2032};
    vid.video = {0u, 1920u * 1088u, 1920u, 1920u, 1920u * 1088u * 3u / 2u, 709u, false, false, 0u};
    vid.surface = {0x910000000ull, 0x910100000ull, 0x910200000ull, 0x20000000u, 768u, 3u};
    assert(ops->canScanout(ops->context, &vid, 1u));
    assert(ops->present(ops->context, &vid, 1u, false, &hint));
    assert(gDpu9.fullPrograms == 2u);
    assert(mock.mdp[sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppCsc10Offset] == 3u);
    assert((mock.mdp[sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppQseed4OpMode] & 1u) == 1u);

    // 4. Fence query delegates to GopFramebuffer OPT-E1 (native_adreno_surface_fence),
    //    refresh rate, VFP-scheduled DCS, and blank/stop.
    assert(ops->querySurfaceFences == nullptr);
    assert(ops->setRefreshRate(ops->context, 144u) && ops->getRefreshRate(ops->context) == 144u);
    assert(!ops->setRefreshRate(ops->context, 75u));

    const uint8_t dcs[2] = {0x51u, 0xffu};
    assert(ops->scheduleVfpDcs(ops->context, dcs, sizeof(dcs), 0u));
    const uint32_t wantSched = (1u << 28) | (kNt36532eVpw + kNt36532eVbp + 2032u + 1u);
    assert(mock.dsi[0][kDsiDmaSchedCtrl] == wantSched && mock.dsi[1][kDsiDmaSchedCtrl] == wantSched);

    // 5. Mainline UBWC 4.0 fullscreen BGRA scanout (3048x2032) + registry hooks + return to linear.
    native_dpu::LayerDesc ubwcLayer{};
    ubwcLayer.active = true;
    ubwcLayer.mrEligible = false;
    ubwcLayer.format = native_dpu::kFmtBgra8;
    ubwcLayer.stride = 12288u;
    ubwcLayer.iova = 0x30000000u;
    ubwcLayer.geom = {0, 0, 3048, 2032, 0, 0, 3048, 2032};
    ubwcLayer.ubwc = {true, 98304u, 12288u, 192u, 25067520u};
    ubwcLayer.surface = {0x920000000ull, 0x920800000ull, 0x921000000ull, 0x30000000u, 6120u, 4u};
    assert(ops->canScanout(ops->context, &ubwcLayer, 1u));
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->present(ops->context, &ubwcLayer, 1u, false, &hint));
    const uint32_t v0 = sm8550_dpu9::vigBase(0u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc0Addr] == 0x30000000u + 98304u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc1Addr] == 0u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc2Addr] == 0x30000000u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc3Addr] == 0u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcYstride0] == 12288u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcYstride1] == 192u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcFormat] == 0x800237ffu);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcUnpackPat] == 0x03010002u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppUbwcStaticCtrl] == (1u << 30));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppFetchConfig] == (0x87u | (2u << 18)));
    assert((mock.mdp[v0 + sm8550_dpu9::kSsppSrcOpMode] & (kMdpOpBwcEn | kMdpOpPeOverride)) == (kMdpOpBwcEn | kMdpOpPeOverride));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcSize] == ((2032u << 16) | 1524u));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcImgSize] == ((2032u << 16) | 3048u));
    assert(mock.mdp[v0 + kSsppSwPixExtC0Req] == ((2032u << 16) | 1524u));
    assert(native_dpu9_ubwc_diag[5] == 1u);

    // UBWC fast flip updates addresses only.
    ubwcLayer.iova = 0x32000000u;
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->present(ops->context, &ubwcLayer, 1u, true, &hint));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc0Addr] == 0x32000000u + 98304u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc2Addr] == 0x32000000u);
    assert(native_dpu9_ubwc_diag[5] == 2u);

    // Switching back to linear clears UBWC pipe state.
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->present(ops->context, &layers[0], 1u, false, &hint));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppUbwcStaticCtrl] == 0u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppFetchConfig] == 0x87u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcYstride1] == 0u);
    assert((mock.mdp[v0 + sm8550_dpu9::kSsppSrcOpMode] & kMdpOpBwcEn) == 0u);

    // Registry + DPUQ slot hooks (internal slots 0..3 and external DP slots 4..6).
    native_dpu_set_scanout_slot(0u, 0x930000000ull);
    native_dpu_set_scanout_slot(4u, 0x950000000ull);
    native_dpu_set_scanout_slot(6u, 0x960000000ull);
    assert(native_adreno_is_dpu_scanout_surface(0x930000000ull));
    assert(native_adreno_is_dpu_scanout_surface(0x950000000ull));
    assert(native_adreno_is_dpu_scanout_surface(0x960000000ull));
    assert(!native_adreno_is_dpu_scanout_surface(0x940000000ull));
    assert(native_adreno_note_ubwc_surface(0x930000000ull, 25067520u, 98304u, 12288u, 192u));
    void *compOut = nullptr;
    uint32_t uTotal = 0, uOff = 0, uPitch = 0, uFlag = 0;
    assert(native_dpu_retain_ubwc_companion(0x930000000ull, &compOut, &uTotal, &uOff, &uPitch, &uFlag));
    assert(compOut == nullptr && uTotal == 25067520u && uOff == 98304u && uPitch == 12288u && uFlag == 192u);
    assert(native_dpu_ubwc_companion_matches(0x930000000ull, nullptr, true));
    native_adreno_clear_ubwc_surface(0x930000000ull);
    assert(native_dpu_ubwc_companion_matches(0x930000000ull, nullptr, false));

    int dummyComp = 0;
    assert(native_adreno_note_ubwc_companion(0x931000000ull, &dummyComp, 25067520u, 98304u, 12288u, 192u));
    assert(native_dpu_retain_ubwc_companion(0x931000000ull, &compOut, &uTotal, &uOff, &uPitch, &uFlag));
    assert(compOut == &dummyComp);
    assert(native_dpu_ubwc_companion_matches(0x931000000ull, &dummyComp, true));
    assert(!native_dpu_ubwc_companion_matches(0x931000000ull, nullptr, true));
    native_adreno_clear_ubwc_by_companion(&dummyComp);
    assert(native_dpu_ubwc_companion_matches(0x931000000ull, &dummyComp, false));
    native_dpu_set_scanout_slot(0u, 0u);
    native_dpu_set_scanout_slot(4u, 0u);
    native_dpu_set_scanout_slot(6u, 0u);
    assert(!native_adreno_is_dpu_scanout_surface(0x930000000ull));
    assert(!native_adreno_is_dpu_scanout_surface(0x950000000ull));
    assert(!native_adreno_is_dpu_scanout_surface(0x960000000ull));

    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    // Blank must keep live key busy until hardware confirms blank CTL_FLUSH latch!
    assert(ops->blank(ops->context, true));
    assert(ops->scanoutBusy(ops->context, layers[0].surface.first));
    assert(!ops->pollLatched(ops->context, &confirm));
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(!ops->scanoutBusy(ops->context, layers[0].surface.first));
    // Stop while blank CTL_FLUSH stays pending must NOT prematurely clear slots.
    assert(ops->blank(ops->context, false));
    assert(ops->present(ops->context, layers, 2u, false, &hint));
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(ops->scanoutBusy(ops->context, layers[0].surface.first));
    ops->stop(ops->context);
    // MockRegs keeps blank CTL_FLUSH non-zero, so stop timed out and kept the key protected!
    assert(ops->scanoutBusy(ops->context, layers[0].surface.first));
    ops->stop(ops->context);
    assert(!gDpu9.started && !native_dpu_ubwc_ready());

    // 5b. Unlatched present -> blank(true) must be refused without overwriting pendingFlushMask.
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm)); // complete late latch from prior stop timeout!
    assert(!ops->scanoutBusy(ops->context, layers[0].surface.first));
    assert(!ops->scanoutBusy(ops->context, layers[1].surface.first));
    // Idle poll after retirement must return false and not bump latch count.
    const uint32_t latchesBeforeIdle = gDpu9.latches;
    assert(!ops->pollLatched(ops->context, &confirm));
    assert(gDpu9.latches == latchesBeforeIdle);

    // 5c. Separate CTL_FLUSH write-1-to-set vs hardware latch: verify BOTH clear orders
    // (LM clears first leaving residual SSPP-only bit, AND SSPP clears first leaving LM-only)
    // with both an old live key and a new staged key, plus release callback accounting.
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    // Establish live key = layers[0] (0x900000000ull).
    assert(ops->present(ops->context, layers, 1u, false, &hint));
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    const uint64_t oldLiveKey = layers[0].surface.first;
    assert(ops->scanoutBusy(ops->context, oldLiveKey));

    // Stage a distinct new key (0x940000000ull) so both live and staged keys are active.
    native_dpu::LayerDesc stagedLayer = layers[0];
    stagedLayer.surface.first = 0x940000000ull;
    stagedLayer.surface.last = 0x940800000ull;
    stagedLayer.iova = 0x14000000u;
    const uint64_t newStagedKey = stagedLayer.surface.first;
    assert(ops->present(ops->context, &stagedLayer, 1u, false, &hint));
    const uint32_t unlatchedMask = gDpu9.pendingFlushMask;
    const uint32_t lmBits = kCtlFlushLm0 | kCtlFlushLm1;
    const uint32_t ssppOnlyBits = unlatchedMask & ~lmBits;
    assert(ssppOnlyBits != 0u);
    assert((mock.mdp[kCtlFlushOff] & unlatchedMask) == unlatchedMask);

    // Blank refused while SSPP flush is still pending.
    assert(!ops->blank(ops->context, true));
    assert(gDpu9.pendingFlushMask == unlatchedMask);
    assert(ops->scanoutBusy(ops->context, oldLiveKey));
    assert(ops->scanoutBusy(ops->context, newStagedKey));

    // Stop while CTL_FLUSH stays set: ORs LM bits without clearing residual SSPP bits.
    const uint32_t relBeforeStop = gReleaseCallbacks;
    ops->stop(ops->context);
    assert(gDpu9.stopPendingClear);
    assert((gDpu9.pendingFlushMask & ssppOnlyBits) == ssppOnlyBits);
    assert((gDpu9.pendingFlushMask & lmBits) == lmBits);
    assert((mock.mdp[kCtlFlushOff] & (ssppOnlyBits | lmBits)) == (ssppOnlyBits | lmBits));
    assert(gReleaseCallbacks == relBeforeStop);
    assert(ops->scanoutBusy(ops->context, oldLiveKey));
    assert(ops->scanoutBusy(ops->context, newStagedKey));

    // Order A: Hardware clears LM bits first, leaving ONLY residual SSPP bit(s) set.
    mock.hwLatchClear(lmBits);
    assert((mock.mdp[kCtlFlushOff] & lmBits) == 0u);
    assert((mock.mdp[kCtlFlushOff] & ssppOnlyBits) == ssppOnlyBits);
    assert(!ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == relBeforeStop);
    assert(ops->scanoutBusy(ops->context, oldLiveKey));
    assert(ops->scanoutBusy(ops->context, newStagedKey));

    // Restart while ONLY residual SSPP bit is set: mask & both keys must survive restart.
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    assert((gDpu9.pendingFlushMask & ssppOnlyBits) == ssppOnlyBits);
    assert(!ops->pollLatched(ops->context, &confirm));
    assert(!ops->present(ops->context, layers, 1u, false, &hint));
    assert(gReleaseCallbacks == relBeforeStop);
    assert(ops->scanoutBusy(ops->context, oldLiveKey));
    assert(ops->scanoutBusy(ops->context, newStagedKey));

    // Now clear the residual SSPP bit: poll retires both keys and fires release callback once.
    mock.hwLatchClear(ssppOnlyBits);
    assert(mock.mdp[kCtlFlushOff] == 0u);
    assert(ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == relBeforeStop + 1u);
    assert(!ops->scanoutBusy(ops->context, oldLiveKey));
    assert(!ops->scanoutBusy(ops->context, newStagedKey));
    assert(!gDpu9.stopPendingClear && gDpu9.pendingFlushMask == 0u);

    // Order B (reverse clear order): SSPP clears first while LM bits remain set.
    assert(ops->blank(ops->context, false));
    assert(ops->present(ops->context, layers, 1u, false, &hint));
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(ops->present(ops->context, &stagedLayer, 1u, false, &hint));
    const uint32_t relBeforeOrderB = gReleaseCallbacks;
    ops->stop(ops->context);
    assert(gDpu9.stopPendingClear);
    mock.hwLatchClear(ssppOnlyBits);
    assert((mock.mdp[kCtlFlushOff] & ssppOnlyBits) == 0u);
    assert((mock.mdp[kCtlFlushOff] & lmBits) == lmBits);
    assert(!ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == relBeforeOrderB);
    assert(ops->scanoutBusy(ops->context, oldLiveKey));
    assert(ops->scanoutBusy(ops->context, newStagedKey));
    // Now clear LM bits -> poll completes and releases both keys once.
    mock.hwLatchClear(lmBits);
    assert(ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == relBeforeOrderB + 1u);
    assert(!ops->scanoutBusy(ops->context, oldLiveKey));
    assert(!ops->scanoutBusy(ops->context, newStagedKey));
    assert(!gDpu9.stopPendingClear && gDpu9.pendingFlushMask == 0u);

    // 5d. Monotonic 50 ms deadline in dpu9Stop():
    // (i) Scheduling delay: 15 ms per IOSleep(1) must exit after 4 sleeps (60 ms >= 50 ms), not 50 sleeps.
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    assert(ops->present(ops->context, layers, 1u, false, &hint));
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    mock.sleepStepNs = 15000000ull; // 15 ms per sleep
    mock.sleepCalls = 0u;
    mock.eventCount = 0u;
    ops->stop(ops->context);
    assert(mock.sleepCalls == 4u);
    assert(gDpu9.stopPendingClear);
    assert(ops->scanoutBusy(ops->context, oldLiveKey));
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(!ops->scanoutBusy(ops->context, oldLiveKey));

    // (ii) Shared Phase 1 + Phase 2 50 ms deadline: Phase 1 clears at 30 ms, Phase 2 clears at exact 50 ms.
    mock.sleepStepNs = 1000000ull; // 1 ms per sleep
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    assert(ops->present(ops->context, layers, 1u, false, &hint));
    const uint64_t t0 = mock.nowNs;
    mock.sleepCalls = 0u;
    mock.events[0] = {t0 + 30000000ull, 0xffffffffu, false};
    mock.events[1] = {t0 + 50000000ull, 0xffffffffu, false};
    mock.eventCount = 2u;
    ops->stop(ops->context);
    assert(!gDpu9.stopPendingClear);
    assert(!ops->scanoutBusy(ops->context, oldLiveKey));
    assert(mock.sleepCalls == 50u);

    // (iii) Phase 2 clearing at 51 ms (past 50 ms deadline) times out and preserves slot protection.
    mock.eventCount = 0u;
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    assert(ops->present(ops->context, layers, 1u, false, &hint));
    const uint64_t t1 = mock.nowNs;
    mock.sleepCalls = 0u;
    mock.events[0] = {t1 + 30000000ull, 0xffffffffu, false};
    mock.events[1] = {t1 + 51000000ull, 0xffffffffu, false};
    mock.eventCount = 2u;
    ops->stop(ops->context);
    assert(gDpu9.stopPendingClear);
    assert(ops->scanoutBusy(ops->context, oldLiveKey));
    assert(mock.sleepCalls == 50u);
    mock.eventCount = 0u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(!ops->scanoutBusy(ops->context, oldLiveKey));
    assert(ops->start(ops->context, 3048u, 2032u, 120u));

    // 5e. Non-identity 24 MHz clock + dedicated final pre-exit poll test:
    // Read #1 (initial), #2 (after sleep 1 @ 20ms), #3 (after sleep 2 @ 40ms),
    // #4 (post-sleep read after sleep 3 @ 60ms) MUST all remain pending;
    // only read #5 (the deadline-reached final pre-exit poll with no extra sleep) clears CTL_FLUSH.
    assert(ops->present(ops->context, layers, 1u, false, &hint));
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    mock.sleepStepNs = 20000000ull; // 20 ms per sleep -> 3 sleeps = 60 ms >= 50 ms (1,200,000 ticks @ 24 MHz)
    mock.sleepCalls = 0u;
    mock.ctlFlushReads = 0u;
    mock.eventCount = 0u;
    const uint64_t t2 = mock.nowNs;
    mock.clearOnCtlFlushRead = 5u;
    mock.clearOnReadMinNs = t2 + 60000000ull;
    ops->stop(ops->context);
    assert(mock.sleepCalls == 3u);
    assert(mock.ctlFlushReads == 5u);
    assert(mock.clearOnCtlFlushRead == 0u);
    assert(!gDpu9.stopPendingClear);
    assert(!ops->scanoutBusy(ops->context, oldLiveKey));
    mock.clearOnReadMinNs = 0ull;
    mock.sleepStepNs = 1000000ull;

    // 5f. Seqlock unstable-reader wakeup & zero duplicate callbacks (Sm8550Dpu9Sync.h c6291501):
    // Trigger real unstableReaders via scanoutBusy() observing an odd seq, then complete write.
    // (i) Empty-slot stop with unstable reader must emit 1 external release callback.
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    __atomic_fetch_add(&gDpu9.waitCoord.seq, 1u, __ATOMIC_SEQ_CST);
    assert(ops->scanoutBusy(ops->context, 0x99990001ull)); // conservative busy sets unstableReaders
    __atomic_fetch_add(&gDpu9.waitCoord.seq, 1u, __ATOMIC_SEQ_CST);
    const uint32_t relEmptyBefore = gReleaseCallbacks;
    ops->stop(ops->context);
    assert(gReleaseCallbacks == relEmptyBefore + 1u);

    // (ii) Staging (dpu9Present) with unstable reader must emit 1 external release callback immediately.
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    __atomic_fetch_add(&gDpu9.waitCoord.seq, 1u, __ATOMIC_SEQ_CST);
    assert(ops->scanoutBusy(ops->context, 0x99990002ull)); // conservative busy sets unstableReaders
    __atomic_fetch_add(&gDpu9.waitCoord.seq, 1u, __ATOMIC_SEQ_CST);
    const uint32_t relStageBefore = gReleaseCallbacks;
    assert(ops->present(ops->context, layers, 1u, false, &hint));
    assert(gReleaseCallbacks == relStageBefore + 1u);

    // (iii) Normal first promotion, replacing old live key, and blank clear must each fire EXACTLY 1 callback (no duplicates!).
    const uint32_t relFirstProm = gReleaseCallbacks;
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == relFirstProm + 1u);

    const uint32_t relReplace = gReleaseCallbacks;
    assert(ops->present(ops->context, &stagedLayer, 1u, false, &hint));
    assert(gReleaseCallbacks == relReplace); // no unstable reader, no retired key
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == relReplace + 1u); // exactly 1 (not 2!)

    const uint32_t relBlank = gReleaseCallbacks;
    assert(ops->blank(ops->context, true));
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == relBlank + 1u); // exactly 1 (not 2!)
    assert(!ops->pollLatched(ops->context, &confirm));
    assert(gReleaseCallbacks == relBlank + 1u); // idle poll: 0

    // Repeat blank(true) is idempotent.
    assert(ops->blank(ops->context, false));
    assert(ops->present(ops->context, layers, 1u, false, &hint));
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->pollLatched(ops->context, &confirm));
    assert(ops->blank(ops->context, true));
    assert(ops->blank(ops->context, true));
    mock.nowNs += 1000u;
    mock.hwLatchClearAll();
    assert(ops->blank(ops->context, true));
    assert(!ops->scanoutBusy(ops->context, layers[0].surface.first));
    ops->stop(ops->context);

    // 6. Verify UBWC 4.0 (0x40000000) maps ctrl2=2 (not 3).
    mock.mdss[kMdssUbwcDecHwVer] = 0x40000000u;
    mock.hbb = 16u;
    assert(ops->start(ops->context, 3048u, 2032u, 120u));
    assert(native_dpu_ubwc_ready());
    assert(native_dpu_ubwc_hbb() == 16u);
    assert(mock.mdss[kMdssUbwcStaticReg] == 0x103eu);
    assert(mock.mdss[kMdssUbwcCtrl2Reg] == 2u);
    assert(mock.mdss[kMdssUbwcPredModeReg] == 1u);
    ops->stop(ops->context);

    std::printf("PASS: ShengDpu9Backend host test (2-LM 3048x2032, mainline UBWC 4.0/4.3 HBB/ctrl2/pred/WZYX/PE, registry hooks, multi-layer, fast-flip, NV12+QSEED4, VFP DCS)\n");
    return 0;
}

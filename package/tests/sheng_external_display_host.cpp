// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run the external display's real validation, slot, submission and latch paths.
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <initializer_list>
#include "../ShengDpCore.h"
#include "NativeLegacyRequest.h"

using IOByteCount = uint64_t;
using addr64_t = uint64_t;
using IOReturn = int;
enum { kIOReturnSuccess, kIOReturnUnsupported, kIOReturnBadArgument, kIOReturnNotReady,
       kIOMemoryMapperNone, kIOMapAnywhere, kIOMapReadOnly, kIOMapCopybackCache };
#define IOLog(...) ((void)0)
void flush_dcache64(addr64_t, unsigned, int) {}
void extCleanDcachePoC(uintptr_t, uint64_t) {}
bool extConvertHalfToBgra(void *, uint64_t, uint64_t, const void *, uint64_t, uint64_t, uint32_t, uint32_t) {
    return false;
}
struct IOMemoryMap {
    uint32_t data[8] = {1, 2, 0, 0, 3, 4, 0, 0};
    uintptr_t getVirtualAddress() { return reinterpret_cast<uintptr_t>(data); }
    void *getBytesNoCopy() { return data; }
    uint64_t getLength() { return sizeof(data); }
};
#define OSSafeReleaseNULL(ptr) ((ptr) = nullptr)
bool native_adreno_is_dpu_scanout_surface(uint64_t);
using IOBufferMemoryDescriptor = IOMemoryMap;
static unsigned allocations, frees, releases, notifications;
void *IOMallocData(size_t bytes) { assert(bytes == 65536); ++allocations; return malloc(bytes); }
void IOFreeData(void *p, size_t bytes) { assert(bytes == 65536); ++frees; free(p); }
void native_legacy_relbufinfo_notify_dispatch(void *, uint32_t, uint64_t, uint64_t) { ++releases; }
void native_legacy_swap_info_dispatch(void *, void *) { ++notifications; }
struct IOMemoryDescriptor : IOMemoryMap {
    uint64_t length = 32;
    uint64_t getLength() { return length; }
    uint64_t anchor = 0;
    unsigned wires = 0, retains = 0;
    bool metaCast(const char *) { return true; }
    void retain() { ++retains; }
    void release() { assert(retains); --retains; }
    IOMemoryMap *map(unsigned) { return this; }
    int prepare() { ++wires; return 0; }
    void complete() {
        if (wires == 1) assert(!native_adreno_is_dpu_scanout_surface(anchor));
        assert(wires);
        --wires;
    }
    uint64_t getPhysicalSegment(uint64_t, IOByteCount *len, unsigned) {
        *len = getLength();
        return anchor;
    }
};
struct OSObject : IOMemoryDescriptor {};
uint32_t native_legacy_surface_format(OSObject *) { return 0x26424741u; }
uint32_t planes = 1, pitch = 16, generic = 4;
uint32_t native_legacy_surface_planes(OSObject *) { return planes; }
uint64_t native_legacy_surface_plane_stride(OSObject *, uint32_t n) { assert(n == 0); return pitch; }
uint64_t native_legacy_surface_stride(OSObject *) { return generic; }
uint64_t native_legacy_surface_allocation(OSObject *s) { return s->getLength(); }
uint64_t native_legacy_surface_width(OSObject *) { return 2; }
uint64_t native_legacy_surface_height(OSObject *) { return 2; }
bool descriptorOk = true;
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *s) { return descriptorOk ? s : nullptr; }
static bool gUbwcLock = true;
void ubwcLock() {}
void ubwcUnlock() {}
void syncUbwcDiag() {}
#include "external-helpers.inc"

uint32_t native_ufs_dpu_state = 1u << 31;
static bool unmapOk = true, stopOk = true, clockOk = true, sinkOn = true;
static unsigned maps, unmaps, blanks, submits;
uint32_t native_ufs_dpu_map(unsigned k, const uint64_t *p, unsigned) {
    if (!p) {
        if (!unmapOk) return 0;
        ++unmaps;
    } else ++maps;
    return k << 24;
}
static auto &entry = gUbwcEntries[0];
static bool changeDuringSubmit, changeAtFlip;
bool native_dpu_ubwc_ready() { return true; }

uint32_t frame, directStride, directIova, gExtStats[12];
bool pending, active = true, flipOk = true, startOk = true;
static unsigned starts, refreshUpdates;
static ShengDpTiming lastStart;
void native_legacy_set_refresh_properties(void *) { ++refreshUpdates; }
void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) { *t = ns; }
uint64_t mach_absolute_time() { return frame; }
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
bool sheng_dp_dpu_is_active() { return active; }
bool sheng_dp_dpu_stop() { if (stopOk) active = pending = false; return stopOk; }
bool sheng_dp_dpu_start(const ShengDpTiming *mode, uint32_t, uint32_t, bool) {
    ++starts;
    lastStart = *mode;
    active = startOk;
    return stopOk && startOk;
}
bool sheng_dp_set_sink_power(bool on) { return sinkOn = on; }
bool sheng_dp_dpu_flush_pending() { return pending; }
uint32_t sheng_dp_dpu_frame_count() {
    if (changeDuringSubmit) { entry.pixelPitch += 256; changeDuringSubmit = false; }
    return frame;
}
bool sheng_dp_dpu_flip_ubwc_checked(uint32_t iova, uint32_t stride, unsigned, unsigned, const ShengDpUbwc *u,
                                    uint64_t anchor, const void *comp) {
    assert(!pending);
    if (u) assert(comp == entry.compDesc && anchor == entry.physical && u->pixel_pitch == entry.pixelPitch);
    if (changeAtFlip) {
        entry.pixelPitch += 256;
        changeAtFlip = false;
        return false;
    }
    ++submits;
    directIova = iova;
    directStride = stride;
    return pending = flipOk;
}
bool sheng_dp_dpu_flip(uint32_t, uint32_t, unsigned, unsigned, bool black) {
    assert(!pending);
    if (black) ++blanks;
    return pending = flipOk;
}
struct Timer {
    bool armed = false;
    void setTimeoutMS(unsigned) { armed = true; }
    void setTimeoutUS(unsigned) { armed = true; }
    void cancelTimeout() { armed = false; }
};
struct OriginalLegacySwapRequest {
    uint8_t data[kRequestNext + 8]{};
    explicit OriginalLegacySwapRequest(OSObject *s) {
        uint32_t rect[] = {0, 0, 2, 2};
        memcpy(data + kRequestRect0, rect, sizeof(rect));
        memcpy(data + kRequestRect1, rect, sizeof(rect));
        memcpy(data + kRequestDims, rect + 2, 8);
        memcpy(data + kRequestSurfaces, &s, sizeof(s));
        data[kRequestMasks] = 1;
        data[kRequestMasks + 4] = s ? 0 : 1;
    }
};
struct IOMobileFramebufferLegacy {
    unsigned char storage[9200]{};
    unsigned cleanups = 0, finished = 0, failed = 0;
    virtual IOReturn collectCompletionReports(uint32_t, void *, uint32_t *, uint32_t) = 0;
    bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *r) {
        memcpy(reinterpret_cast<unsigned char *>(this) + kLegacyCurrentSwap, &r, sizeof(r));
        return true;
    }
    uint64_t timestamp() {
        uint64_t t;
        memcpy(&t, reinterpret_cast<unsigned char *>(this) + kLegacySwapInfoTime, sizeof(t));
        return t;
    }
    void completeCurrentSwap() {
        const auto before = timestamp();
        const auto reports = releases;
        if (collectCompletionReports(1, nullptr, nullptr, 0) == kIOReturnSuccess) {
            assert(releases == reports + 1 && notifications == releases && timestamp() == frame);
            ++finished;
        } else {
            assert(timestamp() == before && reports == releases && notifications == releases);
            ++failed;
        }
    }
    virtual bool are_timings_enabled() const = 0;
    virtual IOReturn setDigitalOutMode(uint32_t, uint32_t) = 0;
    virtual bool validateSwap(const OriginalLegacySwapRequest *) = 0;
    virtual void clear_up_swap_queue_gated() { ++cleanups; }
};
struct External : IOMobileFramebufferLegacy {
#include "external-swaps.inc"
    DirectSlot directSlots[kExtDirectSlots]{};
    static constexpr unsigned kValidatedCap = 16, kSwapInfoRing = 6;
    SwapInfo swapInfo[kSwapInfoRing]{};
    unsigned swapInfoRead = 0, swapInfoWrite = 0;
    const OriginalLegacySwapRequest *reportRequest = nullptr;
    bool blankNeeded = false, pmOff = false, stopPending = false;
    ShengDpTiming activeMode{}, modes[2]{};
    unsigned modeCount = 2, activeModeIdx = 0, activeTimingID = kExtTimingBase, vsyncHz = 60;
    unsigned properties = 0, dimensions = 0, announcements = 0;
    void installBootDimensions(unsigned w, unsigned h) { assert(w == activeWidth && h == activeHeight); ++dimensions; }
    void setProperty(const char *, unsigned, unsigned) { ++properties; }
    void announcePowered(bool on) { assert(on); ++announcements; }
    unsigned directRetries = 0;
    const OriginalLegacySwapRequest *directRetryFor = nullptr;
    uint64_t hwVblankAbs = 0, vsyncInterval = 16;
    void armFallbackVsync() {}
    uint64_t pages[2]{}, *pageList = pages, directClock = 0;
    uint32_t activeWidth = 2, activeHeight = 2, scratchIova = 0x7000000, scratchStride = 8, scratchBytes = 32;
    IOMemoryMap scratch, *scratchBuf = &scratch;
    Timer fence, latch, *fenceTimer = &fence, *latchTimer = &latch;
    int shownSlot = -1, pendingSlot = -1;
    bool latchArmed = false, logicalPM = true, connected = true, transferred = false, fenceCaptured = false;
    uint64_t latchStart = 0, fenceTarget = 0, fenceSince = 0;
    uint32_t latchFrameCount = 0, kicks = 0;
    const OriginalLegacySwapRequest *validated = nullptr, *latchRequest = nullptr, *fenceFor = nullptr;
    void getDisplayDimensions(uint32_t *w, uint32_t *h) { *w = activeWidth; *h = activeHeight; }
    void addValidated(const OriginalLegacySwapRequest *r) { validated = r; }
    void clearValidated() { validated = nullptr; }
    void removeValidated(const OriginalLegacySwapRequest *) { clearValidated(); }
    bool isValidated(const OriginalLegacySwapRequest *r) { return r == validated; }
    const OriginalLegacySwapRequest *pendingSwapRequest() { return validated; }
    bool dispClockReady() { return clockOk; }
    bool gpuWrote(const OriginalLegacySwapRequest *) { return true; }
    bool ensureScratch(unsigned, unsigned) { return true; }
    void kickSwapQueue() { ++kicks; kickOnce(); }
    void confirm() { ++frame; pending = false; checkLatchComplete(); }
};

static void failuresAndPower() {
    External d;
    OSObject s;
    s.anchor = 0x81000;
    OriginalLegacySwapRequest req(&s);
    const auto before = releases;
    for (unsigned i = 0; i < 5; ++i) {
        assert(d.validateSwap(&req));
        if (i == 0) d.latchTimer = nullptr;
        if (i == 1) clockOk = false;
        if (i == 2) descriptorOk = false;
        if (i == 3) flipOk = false;
        if (i == 4) s.length = 8;
        d.kickOnce();
        assert(!d.validated && !d.latchArmed && !d.transferred && !pending);
        assert(d.failed == i + 1 && !d.finished && releases == before && !d.timestamp());
        d.latchTimer = &d.latch;
        clockOk = descriptorOk = flipOk = true;
        s.length = 32;
    }

    assert(d.validateSwap(&req));
    d.kickOnce();
    assert(d.latchArmed && pending && d.pendingSlot >= 0);
    const int slot = d.pendingSlot;
    const auto priorBlanks = blanks;
    d.setPowerOnGate(false);
    ++frame;
    d.checkLatchComplete();
    assert(d.blankNeeded && blanks == priorBlanks && d.latchRequest == &req && !d.finished && sinkOn);
    d.confirm();
    assert(d.finished == 1 && releases == before + 1 && d.shownSlot == slot);
    assert(pending && d.latchArmed && d.pendingSlot == -1 && !d.latchRequest && blanks == priorBlanks + 1);
    assert(s.wires && sinkOn);
    d.confirm();
    assert(!sinkOn && d.shownSlot == -1 && !d.latchArmed && !d.transferred && releases == before + 1);
    d.setPowerOnGate(true);
    assert(sinkOn);
    assert(d.validateSwap(&req));
    d.kickOnce();
    d.cancelTransfers();
    assert(d.failed == 6 && !d.validated && d.latchArmed && releases == before + 1);
    stopOk = false;
    assert(!d.stopPipe() && d.stopPending && s.wires && d.latchArmed);
    assert(!d.startPipe(d.activeMode) && d.stopPending && s.wires); // cannot replace scratch during recovery
    stopOk = true;
    d.checkLatchComplete();
    assert(!d.stopPending && !s.wires && !d.latchArmed);
    d.connected = false;
    stopOk = false;
    assert(!d.startPipe(d.activeMode) && d.stopPending && d.latch.armed); // late SEND_VIDEO failure
    stopOk = true;
    d.checkLatchComplete();
    assert(!d.stopPending);
    active = true;
}

static void companionChanges() {
    External d;
    OSObject s[3];
    for (unsigned i = 0; i < 3; ++i) s[i].anchor = 0x91000 + i * 4096;
    IOMemoryDescriptor a, b;
    a.length = b.length = 8192;
    a.anchor = 0xa1000;
    b.anchor = 0xb1000;
    entry = {s->anchor, &a, 8192, 4096, 256, 64, 1};
    OriginalLegacySwapRequest req(s);
    assert(d.validateSwap(&req));
    d.kickOnce();
    d.confirm();
    const auto oldIova = directIova;
    const auto oldSlot = d.shownSlot;
    assert(a.wires == 1 && d.directSlots[oldSlot].compMemory == &a);
    // Eviction blocked: never submit the pinned stale slot or a CPU copy.
    for (int i = 1; i <= 2; ++i) assert(d.mapDirectSlot(s + i, s + i) >= 0);
    entry.compDesc = &b;
    unmapOk = false;
    const auto oldSubmits = submits;
    assert(d.validateSwap(&req));
    d.kickOnce();
    assert(d.fence.armed && d.validated == &req && !pending && submits == oldSubmits && a.wires == 1);
    unmapOk = true;
    changeDuringSubmit = true;
    d.kickOnce(); // same descriptor, layout changed after mapping
    assert(!pending && submits == oldSubmits && d.validated == &req);
    changeAtFlip = true;
    d.kickOnce(); // replacement while waiting for the DP lock
    assert(!pending && d.fence.armed && !b.wires && !b.retains && a.wires == 1);
    d.kickOnce();
    assert(pending && !d.fence.armed && d.pendingSlot != oldSlot && directIova != oldIova && directStride == 768);
    assert(d.directSlots[d.pendingSlot].compMemory == &b && a.wires && b.wires && s->wires == 2);
    // The pending slot must also survive a return to linear backing.
    entry = {};
    const int linear = d.mapDirectSlot(s, s);
    assert(linear >= 0 && linear != oldSlot && linear != d.pendingSlot);
    assert(!d.directSlots[linear].ubwc.active && a.wires && b.wires && s->wires == 3);
    d.confirm();
    d.releaseDirectSlots();
    assert(!a.wires && !b.wires && !s->wires);
}

static void companionFailures() {
    External d;
    OSObject s;
    IOMemoryDescriptor c;
    s.anchor = 0x2000000;
    s.length = 8u << 20;
    c.anchor = 0x4000000;
    c.length = 40u << 20;
    OriginalLegacySwapRequest req(&s);
    const auto before = releases, beforeMaps = maps, beforeSubmits = submits;
    auto invalid = [&] {
        const auto failures = d.failed;
        assert(d.validateSwap(&req));
        d.kickOnce();
        assert(d.failed == failures + 1 && !d.finished && !d.validated && !d.latchArmed && !d.fence.armed);
        assert(!s.wires && !s.retains && !c.wires && !c.retains && !native_adreno_is_dpu_scanout_surface(s.anchor));
        assert(maps == beforeMaps && submits == beforeSubmits && !pending && releases == before && !d.timestamp());
    };
    entry = {s.anchor, &c, 40u << 20, 4096, 256, 64, 1};
    invalid(); // 8 MiB anchor with a 40 MiB companion
    entry.totalBytes = 8192;
    invalid(); // allocation itself exceeds the external window
    c.length = 4096;
    invalid(); // truncated descriptor
    c.length = 8192;
    entry.pixelPitch = 4096;
    invalid(); // insufficient rows
    entry.compDesc = nullptr;
    invalid(); // registered in-place UBWC also cannot be treated as linear

    // Each request gets three timer retries. A request address can be reused.
    entry = {s.anchor, &c, 8192, 4096, 256, 64, 1};
    for (bool churn : {true, false}) {
        OSObject other[3];
        if (!churn) {
            for (unsigned i = 0; i < 3; ++i) {
                other[i].anchor = 0x20000 + i * 4096;
                assert(d.mapDirectSlot(&other[i], &other[i]) >= 0);
            }
            unmapOk = false;
        }
        const auto failures = d.failed;
        assert(d.validateSwap(&req));
        for (unsigned attempt = 0; attempt < 4; ++attempt) {
            changeDuringSubmit = churn;
            d.kickOnce();
            assert(d.fence.armed == (attempt < 3) && !pending && !d.latchArmed && !s.wires && !c.wires);
            assert(!s.retains && !c.retains && releases == before && submits == beforeSubmits);
        }
        assert(d.failed == failures + 1 && !d.validated && !d.directRetryFor && !d.finished);
        if (!churn) for (auto &o : other) assert(o.wires && native_adreno_is_dpu_scanout_surface(o.anchor));
        unmapOk = true;
        d.releaseDirectSlots();
        for (auto &o : other) assert(!o.wires && !o.retains);
    }
    assert(d.validateSwap(&req));
    d.kickOnce();
    d.confirm();
    assert(d.finished == 1 && releases == before + 1);
    d.releaseDirectSlots();
    assert(!s.wires && !s.retains && !c.wires && !c.retains);
    entry = {};
}

static void modeFailure() {
    External d;
    d.modes[0].h_active = d.modes[0].v_active = 2;
    d.modes[0].refresh_hz = 60;
    d.activeMode = d.modes[0];
    d.modes[1].h_active = 1280;
    d.modes[1].v_active = 720;
    d.modes[1].refresh_hz = 50;
    d.modes[1].pixel_clock_khz = 74250;
    const auto count = starts, refresh = refreshUpdates;
    uint32_t stats[4];
    memcpy(stats, gExtStats + 1, sizeof(stats));
    startOk = false;
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase + 1) == kIOReturnNotReady);
    assert(!active && starts == count + 1 && lastStart.h_active == 1280 && lastStart.v_active == 720);
    assert(!d.activeModeIdx && d.activeTimingID == kExtTimingBase && d.activeMode.h_active == 2);
    assert(d.activeWidth == 2 && d.activeHeight == 2 && d.vsyncHz == 60 && d.vsyncInterval == 16);
    assert(!d.dimensions && !d.properties && !d.announcements && refreshUpdates == refresh);
    assert(!memcmp(stats, gExtStats + 1, sizeof(stats)));
    startOk = true;
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase + 1) == kIOReturnSuccess);
    assert(active && starts == count + 2 && d.activeModeIdx == 1 && d.activeTimingID == kExtTimingBase + 1);
    assert(d.activeWidth == 1280 && d.activeHeight == 720 && d.vsyncHz == 50 && d.vsyncInterval == 20000000);
    assert(d.dimensions == 1 && d.properties == 3 && d.announcements == 1 && refreshUpdates == refresh + 1);
    assert(gExtStats[1] == 1280 && gExtStats[2] == 720 && gExtStats[3] == 50 && gExtStats[4] == d.activeTimingID);
    // A request for the last public mode also needs a restart if the pipe was cut.
    startOk = false;
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase) == kIOReturnNotReady);
    startOk = true;
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase + 1) == kIOReturnSuccess);
    assert(active && starts == count + 4 && lastStart.h_active == 1280);
}

static void restartAndRecovery() {
    External d;
    OSObject s;
    s.anchor = 0x71000;
    d.pageList = nullptr;
    for (unsigned i = 0; i < 2; ++i) {
        assert(d.claimMappings() && d.pageList);
        assert(d.mapDirectSlot(&s, &s) >= 0 && s.wires);
        d.retireMappings();
        assert(!d.pageList && !s.wires && frees == i + 1 && allocations == frees);
    }
    assert(d.claimMappings());
    d.scratchBuf = &d.scratch;
    d.scratchIova = 0x7000000;
    d.shownSlot = d.mapDirectSlot(&s, &s);
    const unsigned before = unmaps;
    stopOk = false;
    d.retireMappings();
    assert(!d.pageList && !d.scratchBuf && !d.claimMappings() && allocations == frees);
    External::recoverScanout();
    assert(s.wires && native_adreno_is_dpu_scanout_surface(s.anchor) && unmaps == before);
    stopOk = true;
    External::recoverScanout();
    assert(!s.wires && unmaps == before + 2 && d.claimMappings());
    d.retireMappings();
    assert(allocations == frees);
}

int main() {
    External d;
    OSObject s[5];
    for (unsigned i = 0; i < 5; ++i) s[i].anchor = 4096u * (i + 1u);
    OriginalLegacySwapRequest first(s), next(s + 2), blank(nullptr);
    assert(d.validateSwap(&first)); // generic stride is too short
    d.kickOnce();
    assert(directStride == 16 && d.latchArmed);
    d.confirm();
    assert(d.finished == 1 && releases == 1);
    d.kicks = 0;
    const int shown = d.shownSlot;
    auto *canceled = new OriginalLegacySwapRequest(s + 1);
    assert(d.validateSwap(canceled));
    d.kickOnce();
    const int armed = d.pendingSlot;
    assert(armed >= 0 && shown >= 0 && armed != shown && pending);
    d.clear_up_swap_queue_gated();
    delete canceled;
    d.clear_up_swap_queue_gated();
    assert(d.cleanups == 2 && !d.latchRequest && d.latch.armed && d.latchArmed);
    assert(d.validateSwap(&next));
    d.kickOnce();
    assert(!s[2].wires && d.pendingSlot == armed);
    // Force eviction pressure independently of the queue.
    for (unsigned i = 3; i < 5; ++i) {
        const int victim = d.mapDirectSlot(s + i, s + i);
        assert(victim >= 0 && victim != shown && victim != armed);
    }
    assert(s[0].wires && s[1].wires && !s[3].wires);
    ++frame;
    d.checkLatchComplete();
    assert(d.pendingSlot == armed && d.shownSlot == shown && !d.kicks);
    pending = false;
    frame = d.latchFrameCount;
    d.checkLatchComplete();
    assert(d.pendingSlot == armed && d.latch.armed);
    d.confirm();
    assert(d.shownSlot == armed && d.kicks == 1 && d.finished == 1);
    assert(!s[0].wires && s[1].wires && s[2].wires && d.latchRequest == &next);
    d.confirm();
    assert(d.finished == 2 && d.shownSlot == shown);

    generic = 8;
    pitch = 4;
    assert(!d.validateSwap(&next)); // reject a short plane even with a valid generic stride
    pitch = 16;
    assert(d.validateSwap(&next));
    pitch = UINT32_MAX; // stale validation must not authorize this new pitch
    d.kickOnce();
    assert(!pending && !d.latchArmed && d.failed == 1 && d.finished == 2);
    pitch = 0;
    assert(extSurfaceStride(s) == 8);
    pitch = 16;
    planes = 0;
    assert(extSurfaceStride(s) == 8);
    planes = 1;
    d.pageList = nullptr; // force scratch copy with padding between rows
    assert(d.validateSwap(&next));
    d.kickOnce();
    assert(d.scratch.data[2] == 3 && d.scratch.data[3] == 4);
    assert(d.shownSlot == shown && d.latchArmed);
    d.confirm();
    assert(d.shownSlot == -1);
    d.pageList = d.pages;
    assert(d.validateSwap(&next));
    d.kickOnce();
    d.confirm();
    flipOk = false;
    assert(d.validateSwap(&blank));
    d.kickOnce();
    assert(!d.latchArmed && d.shownSlot == shown && d.failed == 2);
    flipOk = true;
    assert(d.validateSwap(&blank));
    d.kickOnce();
    assert(d.latchArmed && d.shownSlot == shown);
    d.clear_up_swap_queue_gated();
    active = false;
    d.confirm();
    assert(d.latchArmed && s[2].wires);
    d.releaseDirectSlots(); // pipe quiesced
    for (auto &surface : s) assert(!surface.wires && !native_adreno_is_dpu_scanout_surface(surface.anchor));
    active = true;
    failuresAndPower();
    companionChanges();
    companionFailures();
    modeFailure();
    restartAndRecovery();
}

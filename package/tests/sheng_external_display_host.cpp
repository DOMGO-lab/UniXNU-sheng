// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run the external display's real validation, slot, submission and latch paths.
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <initializer_list>
#include "../ShengDpCore.h"
#include "NativeLegacyRequest.h"

using UInt32 = uint32_t;
using AbsoluteTime = uint64_t;
using IOByteCount = uint64_t;
using addr64_t = uint64_t;
using IOReturn = int;
using task_t = void *;
enum { kIOReturnSuccess, kIOReturnUnsupported, kIOReturnBadArgument, kIOReturnNotReady,
       kIOReturnCannotLock, kIOMemoryMapperNone, kIOMapAnywhere, kIOMapReadOnly, kIOMapCopybackCache };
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
static bool unmapOk = true, stopOk = true, clockOk = true, sinkOn = true, sinkPowerOk = true;
static unsigned sinkPowerOnAttempts = 0;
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
static unsigned connects, disconnects;
static uint32_t native_external_display_active;
static uint64_t generation;
static bool edidOk = true, invalidateAtStart, invalidateAtEdid, invalidateAtPower;
static bool invalidateAtRefresh;
static uint64_t publishedInterval;
static bool rawAllocationOk = true, rawPropertyOk = true;
static unsigned rawWrites, childUpdates, rawReleases;
unsigned sheng_dp_get_edid(uint8_t *out, unsigned capacity) {
    assert(capacity >= 128);
    out[8] = 0x42;
    return 128;
}
struct OSData {
    static OSData *withBytes(const uint8_t *bytes, unsigned len) {
        static OSData data;
        assert(len == 128 && bytes[8] == 0x42);
        return rawAllocationOk ? &data : nullptr;
    }
    void release() { ++rawReleases; }
};
static bool hotplugOwned = true;
bool sheng_dp_hotplug_current(void *, uint64_t token) { return hotplugOwned && token == generation; }
bool sheng_dp_hotplug_owner(void *) { return hotplugOwned; }
void native_legacy_hotplug_notify(void *, uint64_t state) {
    assert(state == native_external_display_active);
    if (state) ++connects;
    else ++disconnects;
}
unsigned sheng_dp_get_modes(ShengDpTiming *out, unsigned count) {
    assert(count >= 2);
    out[0] = {148500, 1920, 280, 88, 44, 1080, 45, 4, 5, 60, 0, 0, 0};
    out[1] = {74250, 1280, 370, 110, 40, 720, 30, 5, 5, 50, 0, 0, 1};
    return 2;
}
uint32_t sheng_dp_max_pclk_khz() { return 270000; }
static ShengDpTiming resumeMode;
static ShengDpTiming selectedMode;
bool sheng_dp_get_resume_mode(ShengDpTiming *out) {
    if (!resumeMode.h_active) return false;
    *out = resumeMode;
    return true;
}
bool sheng_dp_get_selected_mode(ShengDpTiming *out) {
    if (!selectedMode.h_active) return false;
    *out = selectedMode;
    return true;
}
bool sheng_dp_get_active_mode(ShengDpTiming *) { return false; }
static ShengDpTiming lastStart;
bool sheng_dp_commit_resume_mode(void *ctx, uint64_t token) {
    if (!active || !sheng_dp_hotplug_current(ctx, token)) return false;
    selectedMode = {};
    resumeMode = lastStart;
    return true;
}
bool native_legacy_set_refresh_properties(void *);
static uint64_t hostNowNs = 0;
static bool useHostClock = false;
void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) { *t = ns; }
uint64_t mach_absolute_time() { return useHostClock ? hostNowNs : frame; }
uint64_t mach_continuous_time() { return useHostClock ? hostNowNs : frame; }
void native_legacy_vsync_notify(void *, uint64_t, uint64_t, uint64_t) {}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
bool sheng_dp_dpu_is_active() { return active; }
bool sheng_dp_dpu_stop() { if (stopOk) active = pending = false; return stopOk; }
bool sheng_dp_dpu_start_checked(const ShengDpTiming *mode, uint32_t, uint32_t, bool, void *ctx, uint64_t token) {
    if (ctx) assert(token && token == generation);
    if (invalidateAtStart) ++generation;
    ++starts;
    lastStart = *mode;
    active = startOk;
    if (stopOk && startOk) selectedMode = {};
    return stopOk && startOk;
}
bool sheng_dp_set_sink_power(bool on) {
    if (on) ++sinkPowerOnAttempts;
    if (on && !sinkPowerOk) return false;
    sinkOn = on;
    return true;
}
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
    uint64_t deadline = 0;
    unsigned sets = 0;
    uint64_t preemptNs = 0;
    bool failNextWake = false;
    void setTimeoutMS(unsigned ms) {
        if (useHostClock && preemptNs) hostNowNs += preemptNs;
        armed = true;
        deadline = mach_absolute_time() + static_cast<uint64_t>(ms) * 1000000ull;
        ++sets;
    }
    void setTimeoutUS(unsigned us) {
        if (useHostClock && preemptNs) hostNowNs += preemptNs;
        armed = true;
        deadline = mach_absolute_time() + static_cast<uint64_t>(us) * 1000ull;
        ++sets;
    }
    IOReturn wakeAtTime(AbsoluteTime abstime) {
        if (useHostClock && preemptNs) hostNowNs += preemptNs;
        if (failNextWake) {
            failNextWake = false;
            return kIOReturnNotReady;
        }
        armed = true;
        deadline = abstime;
        ++sets;
        return kIOReturnSuccess;
    }
    void cancelTimeout() { armed = false; deadline = 0; }
};
using IOTimerEventSource = Timer;
struct Gate {
    OSObject *owner;
    bool contended = false;
    IOReturn attemptAction(IOReturn (*action)(OSObject *, void *, void *, void *, void *), void *a, void *b) {
        if (contended) { contended = false; return kIOReturnCannotLock; }
        return action(owner, a, b, nullptr, nullptr);
    }
};
struct IOWorkLoop {
    bool gated = false;
    bool inGate() const { return gated; }
    IOReturn runAction(IOReturn (*action)(OSObject *, void *, void *, void *, void *), OSObject *owner, void *arg) {
        assert(!gated);
        gated = true;
        const auto result = action(owner, arg, nullptr, nullptr, nullptr);
        gated = false;
        return result;
    }
};
void IOSleep(unsigned ms) { assert(ms == 1); ++generation; }
struct OriginalLegacySwapRequest {
    uint8_t data[kRequestNext + 8]{};
    void setNext(const OriginalLegacySwapRequest *next) { memcpy(data + kRequestNext, &next, sizeof(next)); }
    explicit OriginalLegacySwapRequest(OSObject *s = nullptr, uint32_t w = 2, uint32_t h = 2) {
        uint32_t rect[] = {0, 0, w, h};
        memcpy(data + kRequestRect0, rect, sizeof(rect));
        memcpy(data + kRequestRect1, rect, sizeof(rect));
        memcpy(data + kRequestDims, rect + 2, 8);
        memcpy(data + kRequestSurfaces, &s, sizeof(s));
        data[kRequestMasks] = 1;
        data[kRequestMasks + 4] = s ? 0 : 1;
    }
};
struct IOMobileFramebufferLegacy : OSObject {
    unsigned char storage[9200]{};
    const OriginalLegacySwapRequest *head = nullptr;
    unsigned cleanups = 0, finished = 0, failed = 0;
    virtual IOReturn collectCompletionReports(uint32_t, void *, uint32_t *, uint32_t) = 0;
    bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *r) {
        if (head != r) return false;
        head = nullptr;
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
        memset(reinterpret_cast<unsigned char *>(this) + kLegacyCurrentSwap, 0, sizeof(head));
    }
    virtual bool are_timings_enabled() const = 0;
    virtual bool getRefreshAttributes(uint64_t *, bool) { return true; }
    virtual IOReturn getDigitalModeBlock(task_t, uint32_t, uint32_t, const uint64_t *, uint32_t, uint8_t *, size_t) const = 0;
    virtual IOReturn setDigitalOutMode(uint32_t, uint32_t) = 0;
    virtual bool validateSwap(const OriginalLegacySwapRequest *) = 0;
    virtual void clear_up_swap_queue_gated() { head = nullptr; ++cleanups; }
};
struct External : IOMobileFramebufferLegacy {
    using ShengExternalDisplay = External;
#include "external-swaps.inc"
    External() : validated{}, validatedAt{}, validationSequence(0), flushWaitFor(nullptr) {}
    IOWorkLoop loop;
    IOWorkLoop *getWorkLoop() { return &loop; }
    const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *r) {
        assert(loop.gated);
        const OriginalLegacySwapRequest *next;
        memcpy(&next, r->data + kRequestNext, sizeof(next));
        return next;
    }
    DirectSlot directSlots[kExtDirectSlots]{};
    static constexpr unsigned kSwapInfoRing = 6;
    SwapInfo swapInfo[kSwapInfoRing]{};
    unsigned swapInfoRead = 0, swapInfoWrite = 0;
    const OriginalLegacySwapRequest *reportRequest = nullptr;
    bool blankNeeded = false, pmOff = false, stopPending = false, sinkPowerOnNeeded = false;
    ShengDpTiming activeMode{}, modes[kExtMaxModes]{};
    unsigned modeCount = 2, activeModeIdx = 0, activeTimingID = kExtTimingBase, vsyncHz = 60;
    unsigned properties = 0, dimensions = 0, announcements = 0;
    unsigned bootWidth = 2, bootHeight = 2;
    bool powered = false;
    void installBootDimensions(unsigned w, unsigned h) {
        assert(w == activeWidth && h == activeHeight);
        bootWidth = w;
        bootHeight = h;
        ++dimensions;
    }
    uint32_t publicWidth = 2, publicHeight = 2, publicTiming = kExtTimingBase;
    void setProperty(const char *key, unsigned value, unsigned bits) {
        assert(bits == 32);
        if (!strcmp(key, "DisplayWidth")) publicWidth = value;
        else if (!strcmp(key, "DisplayHeight")) publicHeight = value;
        else { assert(!strcmp(key, "DPTimingModeId")); publicTiming = value; }
        ++properties;
    }
    bool setProperty(const char *key, OSData *data) {
        assert(!strcmp(key, "NativeDisplayEDID") && data);
        ++rawWrites;
        return rawPropertyOk;
    }
    void publishChildEdid(const uint8_t *edid, OSData *data) {
        assert(data && edid[8] == 0x42 && rawPropertyOk);
        ++childUpdates;
    }
    void announcePowered(bool on) {
        powered = on;
        if (on && invalidateAtPower) ++generation;
        ++announcements;
    }
    bool publishIoavProperties(unsigned selected) {
        const uint32_t wantW = selectedMode.h_active ? selectedMode.h_active : resumeMode.h_active;
        assert(selected == (wantW == 1920 ? 0u : 1u));
        if (invalidateAtEdid) ++generation;
        return edidOk;
    }
    Gate gate{this}, *hotplugGate = &gate;
    Timer vsyncFallback, *vsyncFallbackTimer = &vsyncFallback;
    bool vsyncWantedFlag = false;
    bool vsyncWanted() const { return vsyncWantedFlag; }
    uint64_t lastVsyncSent = 0;
    unsigned directRetries = 0;
    const OriginalLegacySwapRequest *directRetryFor = nullptr;
    uint64_t hwVblankAbs = 0, vsyncInterval = 16;
    uint64_t pages[2]{}, *pageList = pages, directClock = 0;
    uint32_t activeWidth = 2, activeHeight = 2, scratchIova = 0x7000000, scratchStride = 8, scratchBytes = 32;
    IOMemoryMap scratch, *scratchBuf = &scratch;
    Timer fence, latch, sinkPower, *fenceTimer = &fence, *latchTimer = &latch, *sinkPowerTimer = &sinkPower;
    bool fallbackTimerArmed = false;
    uint64_t fallbackTimerDeadlineAbs = 0;
    bool sinkPowerRetryStamped = false;
    uint64_t lastSinkPowerRetryAbs = 0;
    int shownSlot = -1, pendingSlot = -1;
    bool latchArmed = false, logicalPM = true, connected = true, transferred = false, fenceCaptured = false;
    uint64_t connectedGeneration = generation;
    uint64_t latchStart = 0, fenceTarget = 0, fenceSince = 0;
    uint32_t latchFrameCount = 0, kicks = 0;
    const OriginalLegacySwapRequest *latchRequest = nullptr, *fenceFor = nullptr;
    void getDisplayDimensions(uint32_t *w, uint32_t *h) { *w = activeWidth; *h = activeHeight; }
    bool enqueue(const OriginalLegacySwapRequest *r) {
        assert(!head);
        if (!validateSwap(r)) return false;
        head = r;
        return true;
    }
    const OriginalLegacySwapRequest *pendingSwapRequest() { return head; }
    bool dispClockReady(uint64_t = 0) const { return clockOk; }
    bool gpuWrote(const OriginalLegacySwapRequest *) { return true; }
    bool ensureScratch(unsigned, unsigned) { return true; }
    void kickSwapQueue() { armFallbackVsync(); ++kicks; kickOnce(); }
    void confirm() { ++frame; pending = false; checkLatchComplete(); }
};

bool native_legacy_set_refresh_properties(void *display) {
    ++refreshUpdates;
    uint64_t words[4]{};
    assert(static_cast<External *>(display)->getRefreshAttributes(words, true));
    publishedInterval = words[0];
    if (invalidateAtRefresh) {
        invalidateAtRefresh = false;
        ++generation;
    }
    return true;
}

static void failuresAndPower() {
    External d;
    OSObject s;
    s.anchor = 0x81000;
    OriginalLegacySwapRequest req(&s);
    const auto before = releases;
    for (unsigned i = 0; i < 5; ++i) {
        assert(d.enqueue(&req));
        if (i == 0) d.latchTimer = nullptr;
        if (i == 1) clockOk = false;
        if (i == 2) descriptorOk = false;
        if (i == 3) flipOk = false;
        if (i == 4) s.length = 8;
        d.kickOnce();
        assert(!d.head && !d.latchArmed && !d.transferred && !pending);
        assert(d.failed == i + 1 && !d.finished && releases == before && !d.timestamp());
        d.latchTimer = &d.latch;
        clockOk = descriptorOk = flipOk = true;
        s.length = 32;
    }

    assert(d.enqueue(&req));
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
    // R8-M1: transient clock unavailability during setPowerOnGate(true) defers and retries D3->D0 power-on
    // via dedicated sinkPowerTimer, surviving clear_up_swap_queue_gated(), cancelTransfers(), and live mode restart.
    clockOk = false;
    d.setPowerOnGate(true);
    assert(!d.pmOff && !sinkOn && d.sinkPowerOnNeeded && d.sinkPower.armed && !d.latch.armed);
    d.clear_up_swap_queue_gated();
    assert(d.sinkPowerOnNeeded && d.sinkPower.armed);
    d.cancelTransfers();
    assert(d.sinkPowerOnNeeded && d.sinkPower.armed);
    // Live mode restart while sink power-on is still failing keeps sinkPowerTimer armed.
    clockOk = true;
    sinkPowerOk = false;
    d.modes[0].h_active = d.modes[0].v_active = 2;
    d.modes[0].refresh_hz = 60;
    d.activeMode = d.modes[0];
    d.modes[1].h_active = 1280;
    d.modes[1].v_active = 720;
    d.modes[1].refresh_hz = 50;
    d.modes[1].pixel_clock_khz = 74250;
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase + 1) == kIOReturnSuccess);
    assert(!sinkOn && d.sinkPowerOnNeeded && d.sinkPower.armed);
    sinkPowerOk = true;
    d.sinkPowerTimerFired(&d, &d.sinkPower);
    assert(sinkOn && !d.sinkPowerOnNeeded && !d.sinkPower.armed);
    // Restore 2x2 mode for remaining checks.
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase) == kIOReturnSuccess);
    // Fallback when sinkPowerTimer allocation failed: latchTimer carries D3->D0 retry and survives clear/cancel.
    d.setPowerOnGate(false);
    d.confirm();
    assert(!sinkOn);
    d.sinkPowerTimer = nullptr;
    clockOk = false;
    d.setPowerOnGate(true);
    assert(!sinkOn && d.sinkPowerOnNeeded && d.latch.armed);
    d.clear_up_swap_queue_gated();
    assert(d.sinkPowerOnNeeded && d.latch.armed);
    d.cancelTransfers();
    assert(d.sinkPowerOnNeeded && d.latch.armed);
    clockOk = true;
    d.latchTimerFired(&d, &d.latch);
    assert(sinkOn && !d.sinkPowerOnNeeded);
    d.sinkPowerTimer = &d.sinkPower;
    // R8-M1 (final vsyncFallbackTimer fallback with vsyncWanted()==false): when both sinkPowerTimer
    // and latchTimer are unavailable and no vsync subscribers exist, D3->D0 and stopPipe() MUST still
    // arm and rearm vsyncFallbackTimer until hardware recovers.
    d.setPowerOnGate(false);
    d.confirm();
    assert(!sinkOn);
    d.sinkPowerTimer = nullptr;
    d.latchTimer = nullptr;
    d.vsyncWantedFlag = false;
    d.vsyncFallback.armed = false;
    clockOk = false;
    d.setPowerOnGate(true);
    assert(!sinkOn && d.sinkPowerOnNeeded && d.vsyncFallback.armed);
    d.vsyncFallback.armed = false;
    d.fallbackVsyncFired(&d, &d.vsyncFallback);
    assert(!sinkOn && d.sinkPowerOnNeeded && d.vsyncFallback.armed); // rearmed despite !vsyncWanted()
    clockOk = true;
    d.vsyncFallback.armed = false;
    d.fallbackVsyncFired(&d, &d.vsyncFallback);
    assert(sinkOn && !d.sinkPowerOnNeeded && !d.vsyncFallback.armed);
    // Deferred stopPipe() polling via vsyncFallbackTimer when latchTimer is unavailable and !vsyncWanted().
    stopOk = false;
    assert(!d.stopPipe() && d.stopPending && d.vsyncFallback.armed);
    d.vsyncFallback.armed = false;
    d.fallbackVsyncFired(&d, &d.vsyncFallback);
    assert(d.stopPending && d.vsyncFallback.armed); // rearmed while stop still pending
    stopOk = true;
    d.vsyncFallback.armed = false;
    d.fallbackVsyncFired(&d, &d.vsyncFallback);
    assert(!d.stopPending && !d.vsyncFallback.armed);
    // Deferred stopPipe() polling via sinkPowerTimer when both latchTimer and vsyncFallbackTimer are unavailable.
    d.vsyncFallbackTimer = nullptr;
    d.sinkPowerTimer = &d.sinkPower;
    d.sinkPower.armed = false;
    stopOk = false;
    assert(!d.stopPipe() && d.stopPending && d.sinkPower.armed);
    d.setPowerOnGate(false); // must not cancel sinkPowerTimer while it polls stopPending
    assert(d.stopPending && d.sinkPower.armed);
    stopOk = true;
    d.sinkPower.armed = false;
    d.sinkPowerTimerFired(&d, &d.sinkPower);
    assert(!d.stopPending && !d.sinkPower.armed);
    d.latchTimer = &d.latch;
    d.vsyncFallbackTimer = &d.vsyncFallback;
    // R8-M1 (deadline-aware starvation test): only vsyncFallbackTimer is available (!sinkPowerTimer && !latchTimer),
    // !vsyncWanted(), sink is in D3, and repeated swaps arrive every 16.7 ms via kickSwapQueue().
    // Each kickSwapQueue() calls armFallbackVsync() and fails in kickOnce() before ensureSinkPowerOn(),
    // yet the original 20 ms D0 deadline MUST NOT be pushed back and fires on time once AUX recovers.
    {
        External df;
        useHostClock = true;
        hostNowNs = 100000000ull; // t0 = 100 ms
        df.setPowerOnGate(false);
        df.confirm();
        assert(!sinkOn);
        df.sinkPowerTimer = nullptr;
        df.latchTimer = nullptr;
        df.vsyncWantedFlag = false;
        df.cancelFallbackTimer();
        sinkPowerOk = false;
        df.setPowerOnGate(true);
        const uint64_t wantDeadline = hostNowNs + 20000000ull; // 120 ms
        assert(!sinkOn && df.sinkPowerOnNeeded && df.vsyncFallback.armed && df.vsyncFallback.deadline == wantDeadline);
        const unsigned setsAtArm = df.vsyncFallback.sets;
        // Repeated compositor swap kicks every 16.7 ms (at 116.7 ms, 118 ms, 119.5 ms) must NOT postpone deadline!
        sinkPowerOk = true;
        for (uint64_t dt : {16700000ull, 1300000ull, 1500000ull}) {
            hostNowNs += dt;
            assert(hostNowNs < wantDeadline);
            assert(df.enqueue(&req));
            df.kickSwapQueue();
            assert(!df.head && !sinkOn && df.sinkPowerOnNeeded);
            assert(df.vsyncFallback.armed && df.vsyncFallback.deadline == wantDeadline && df.vsyncFallback.sets == setsAtArm);
        }
        // Advance to deadline (120 ms) and fire the timer -> D0 recovers without starvation!
        hostNowNs = wantDeadline;
        df.vsyncFallback.armed = false;
        df.fallbackVsyncFired(&df, &df.vsyncFallback);
        assert(sinkOn && !df.sinkPowerOnNeeded && !df.vsyncFallback.armed && !df.fallbackTimerArmed);

        // Verify a strictly sooner deadline CAN still advance an existing later deadline (e.g. 100 ms -> 20 ms),
        // AND R12-m2: preemption between comparison and wakeAtTime() preserves exact wantDeadline (never pushed past 100 ms),
        // and failed wakeAtTime() leaves cached armed state unchanged.
        hostNowNs = 100000000ull; // t = 100 ms
        df.scheduleFallbackTimerUS(100000u); // deadline = 200 ms
        const uint64_t lateDeadline = hostNowNs + 100000000ull;
        assert(df.vsyncFallback.armed && df.vsyncFallback.deadline == lateDeadline);
        hostNowNs = 166000000ull; // t = 166 ms -> 33.333 ms nominal = 199.333 ms < 200 ms
        df.vsyncFallback.preemptNs = 2000000ull; // 2 ms preemption right before wakeAtTime()
        df.scheduleFallbackTimerUS(33333u);
        df.vsyncFallback.preemptNs = 0;
        assert(hostNowNs == 168000000ull);
        assert(df.vsyncFallback.armed && df.vsyncFallback.deadline == 199333000ull &&
               df.fallbackTimerDeadlineAbs == 199333000ull && df.vsyncFallback.deadline < lateDeadline);
        // Failed wakeAtTime() must NOT overwrite cached deadline/armed state.
        df.vsyncFallback.failNextWake = true;
        df.scheduleFallbackTimerUS(10000u); // would be 178 ms, but wakeAtTime fails
        assert(df.fallbackTimerArmed && df.fallbackTimerDeadlineAbs == 199333000ull &&
               df.vsyncFallback.deadline == 199333000ull);
        df.cancelFallbackTimer();
        // Failed initial wakeAtTime() leaves fallbackTimerArmed == false.
        df.vsyncFallback.failNextWake = true;
        df.scheduleFallbackTimerUS(20000u);
        assert(!df.fallbackTimerArmed && !df.vsyncFallback.armed && df.fallbackTimerDeadlineAbs == 0);
        useHostClock = false;
    }
    // R12-m3: when sinkPowerTimer is unavailable and latchTimer is borrowed for D0 retries,
    // a swap arriving while AUX fails MUST defer submission (keeping request queued, !latchArmed,
    // latchTimer armed for D0 retry); once AUX recovers, latchTimerFired() turns sink D0 on and
    // calls kickSwapQueue() which submits and completes the queued swap!
    {
        External db;
        active = true;
        db.sinkPowerTimer = nullptr;
        db.setPowerOnGate(false);
        db.confirm();
        assert(!sinkOn);
        sinkPowerOk = false;
        db.setPowerOnGate(true);
        assert(!sinkOn && db.sinkPowerOnNeeded && db.latch.armed && !db.latchArmed);
        assert(db.enqueue(&req));
        db.kickOnce();
        assert(db.head == &req && !db.latchArmed && !pending && !sinkOn && db.sinkPowerOnNeeded && db.latch.armed);
        assert(db.failed == 0 && db.finished == 0);
        // AUX recovers -> borrowed latchTimer fires -> turns sink D0 on and kicks the queued swap!
        const auto savedReleases = releases, savedNotifications = notifications;
        sinkPowerOk = true;
        db.latch.armed = false;
        db.latchTimerFired(&db, &db.latch);
        assert(sinkOn && !db.sinkPowerOnNeeded && db.latchArmed && db.latchRequest == &req && pending);
        db.confirm();
        assert(!db.latchArmed && db.finished == 1 && db.failed == 0 && releases == savedReleases + 1);
        db.releaseDirectSlots();
        releases = savedReleases;
        notifications = savedNotifications;
    }
    // R13-m3: when latchTimer is the SOLE available retry timer (!sinkPowerTimer && !vsyncFallbackTimer)
    // and is already armed for a stalled latch/blank (frame counter stalled / flush pending),
    // PM power-on AUX failure MUST still be retried from checkLatchComplete() at ~20 ms cadence
    // while preserving latchArmed and scanout-slot ownership.
    {
        External dl;
        active = true;
        useHostClock = true;
        hostNowNs = 200000000ull; // t = 200 ms
        dl.sinkPowerTimer = nullptr;
        dl.vsyncFallbackTimer = nullptr;
        assert(dl.enqueue(&req));
        dl.kickOnce();
        assert(dl.latchArmed && dl.latchRequest == &req && pending && dl.pendingSlot >= 0);
        const int stalledSlot = dl.pendingSlot;
        sinkOn = false;
        sinkPowerOk = false;
        sinkPowerOnAttempts = 0;
        dl.setPowerOnGate(true);
        assert(!sinkOn && dl.sinkPowerOnNeeded && dl.latchArmed && dl.pendingSlot == stalledSlot && sinkPowerOnAttempts == 1u);
        // Polls before 20 ms elapse must NOT hammer AUX (cadence preserved).
        sinkPowerOk = true;
        hostNowNs += 5000000ull; // +5 ms
        dl.checkLatchComplete();
        assert(!sinkOn && dl.sinkPowerOnNeeded && dl.latchArmed && dl.pendingSlot == stalledSlot && sinkPowerOnAttempts == 1u);
        hostNowNs += 10000000ull; // +15 ms total
        dl.checkLatchComplete();
        assert(!sinkOn && dl.sinkPowerOnNeeded && dl.latchArmed && dl.pendingSlot == stalledSlot && sinkPowerOnAttempts == 1u);
        // At >= 20 ms, stalled latch poll services D0 recovery while preserving latchArmed & pendingSlot!
        hostNowNs += 5000000ull; // +20 ms total
        dl.checkLatchComplete();
        assert(sinkOn && !dl.sinkPowerOnNeeded && dl.latchArmed && dl.pendingSlot == stalledSlot &&
               dl.latchRequest == &req && dl.latch.armed && sinkPowerOnAttempts == 2u);
        useHostClock = false;
        const auto savedReleases = releases, savedNotifications = notifications;
        dl.confirm();
        assert(!dl.latchArmed && dl.shownSlot == stalledSlot && dl.finished == 1);
        dl.releaseDirectSlots();
        releases = savedReleases;
        notifications = savedNotifications;
    }
    // R10-B1: disconnected setPowerOnGate() returns before touching sinkPowerTimer.
    d.connected = false;
    d.sinkPower.armed = true;
    d.setPowerOnGate(false);
    assert(!d.sinkPowerOnNeeded && d.sinkPower.armed); // untouched while disconnected
    d.sinkPower.armed = false;
    d.connected = true;
    active = true;
    // setPowerOnGate(true) arriving while stopPending=true still schedules D3->D0 once stopPipe() completes.
    d.setPowerOnGate(false);
    d.confirm();
    assert(!sinkOn);
    stopOk = false;
    assert(!d.stopPipe() && d.stopPending);
    d.setPowerOnGate(true);
    assert(d.sinkPowerOnNeeded && !sinkOn);
    stopOk = true;
    d.checkLatchComplete();
    assert(!d.stopPending && sinkOn && !d.sinkPowerOnNeeded);
    active = true;
    d.setPowerOnGate(true);
    assert(sinkOn);
    assert(d.enqueue(&req));
    d.kickOnce();
    d.cancelTransfers();
    assert(d.failed == 6 && !d.head && d.latchArmed && releases == before + 1);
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
    assert(d.enqueue(&req));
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
    assert(d.enqueue(&req));
    d.kickOnce();
    assert(d.fence.armed && d.head == &req && !pending && submits == oldSubmits && a.wires == 1);
    // Speculation can rotate through the other fifteen slots while a
    // retry waits on slot zero. Its budget and timer must survive.
    static_assert(External::kValidatedCap == 16);
    OriginalLegacySwapRequest speculative[20];
    assert(d.validated[0] == &req && d.directRetryFor == &req);
    for (unsigned i = 0; i < 20; ++i) {
        assert(d.validateSwap(&speculative[i]));
        if (i >= 15) assert(!d.isValidated(&speculative[i - 15]));
        assert(d.isValidated(&req) && d.head == &req && d.fence.armed && d.directRetries == 1);
    }
    assert(d.validateSwap(&req) && d.directRetryFor == &req);
    unmapOk = true;
    changeDuringSubmit = true;
    d.fence.armed = false;
    d.fenceTimerFired(&d, &d.fence); // same descriptor, layout changed after mapping
    assert(!pending && submits == oldSubmits && d.head == &req && d.fence.armed && d.directRetries == 2);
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
    assert(!d.head && !d.directRetryFor && !d.isValidated(&req) && d.finished == 2);
    assert(d.validateSwap(&speculative[0]) && d.validated[0] == &speculative[0]);
    d.releaseDirectSlots();
    assert(!a.wires && !b.wires && !s->wires);
}

static void abandonedValidations() {
    External d;
    constexpr unsigned cap = External::kValidatedCap;
    OriginalLegacySwapRequest speculative[cap * 3], fresh;
    // No queue insertion, retirement or cleanup for the speculative swaps.
    for (unsigned i = 0; i < cap * 3; ++i) {
        assert(d.validateSwap(&speculative[i]));
        if (i >= cap) assert(!d.isValidated(&speculative[i - cap]));
    }
    assert(d.enqueue(&fresh) && !d.isValidated(&speculative[cap * 2]));
    d.kickOnce();
    assert(d.latchArmed && d.latchRequest == &fresh);
    d.confirm();
    assert(d.finished == 1 && !d.failed && !d.isValidated(&fresh));
    // A speculative entry that outlived the cache has lost its authorization.
    d.head = &speculative[0];
    d.kickOnce();
    assert(!d.head && !d.latchArmed && !pending && d.finished == 1 && d.failed == 1);

    // A full queue has no victims. A fence retry remains protected even
    // if it disappears from the visible queue before its timer fires.
    External full;
    for (unsigned i = 0; i < cap; ++i) {
        assert(full.validateSwap(&speculative[i]));
        if (i) speculative[i - 1].setNext(&speculative[i]);
    }
    full.head = speculative;
    assert(!full.validateSwap(&fresh) && gExtStats[7] == 5);
    full.fenceFor = &speculative[cap - 1];
    speculative[cap - 2].setNext(nullptr);
    assert(!full.validateSwap(&fresh) && full.isValidated(full.fenceFor));
    speculative[cap - 3].setNext(nullptr);
    assert(full.validateSwap(&fresh) && !full.isValidated(&speculative[cap - 2]));
    assert(full.isValidated(full.fenceFor));
    for (unsigned i = 0; i < cap - 2; ++i) assert(full.isValidated(&speculative[i]));
}

static void validationBeforeEnqueue() {
    External d;
    constexpr unsigned cap = External::kValidatedCap;
    OriginalLegacySwapRequest first, old[cap - 1], a, b;
    assert(d.enqueue(&first));
    for (auto &req : old) assert(d.validateSwap(&req));
    d.kickOnce();
    d.confirm();
    assert(d.finished == 1 && !d.validated[0]);

    // A reuses the first slot. B arrives before the family queues A.
    assert(d.validateSwap(&a) && d.validated[0] == &a);
    assert(d.validateSwap(&b) && d.isValidated(&a) && !d.isValidated(&old[0]));
    d.head = &a;
    d.kickOnce();
    assert(d.latchArmed && d.latchRequest == &a);
    d.confirm();
    assert(d.finished == 2 && !d.failed);
    d.head = &b;
    d.kickOnce();
    assert(d.latchArmed && d.latchRequest == &b);
    d.confirm();
    assert(d.finished == 3 && !d.failed);
}

static void revokedFlushWait() {
    External d;
    OriginalLegacySwapRequest req, current, pressure[External::kValidatedCap * 3];
    assert(d.enqueue(&req));
    pending = true;
    d.kickOnce();
    assert(d.fence.armed && !d.directRetryFor && !d.fenceFor && !d.latchArmed);
    // Keep the timer owner and the family current swap even off the visible queue.
    d.head = nullptr;
    assert(d.enqueue(&current) && d.activateOnlyPendingSwap(&current));
    for (auto &other : pressure) assert(d.validateSwap(&other));
    assert(d.isValidated(&current) && d.isValidated(&req));
    d.completeCurrentSwap();
    d.head = &req;
    req.data[kRequestOptions] = 1;
    assert(!d.validateSwap(&req) && !d.isValidated(&req));
    req.data[kRequestOptions] = 0;
    const auto before = blanks, reports = releases;
    pending = d.fence.armed = false;
    d.fenceTimerFired(&d, &d.fence);
    assert(d.failed == 2 && !d.head && !d.finished && !pending && !d.latchArmed);
    assert(blanks == before && releases == reports && !d.isValidated(&req));

    // Revocation after submission still requires the hardware latch to drain.
    assert(d.enqueue(&req));
    d.kickOnce();
    assert(d.latchArmed && pending);
    d.removeValidated(&req);
    d.confirm();
    assert(!d.latchArmed && !d.head && d.failed == 3 && !d.finished && releases == reports);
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
        assert(d.enqueue(&req));
        d.kickOnce();
        assert(d.failed == failures + 1 && !d.finished && !d.head && !d.latchArmed && !d.fence.armed);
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
    const auto failed = d.failed;
    changeDuringSubmit = true;
    assert(d.enqueue(&req));
    d.kickOnce();
    assert(d.directRetryFor == &req && d.fence.armed);
    d.removeValidated(&req); // unexpected invalidation while the family still owns the head
    d.fence.armed = false;
    d.fenceTimerFired(&d, &d.fence);
    assert(d.failed == failed + 1 && !d.head && !d.directRetryFor && !d.fence.armed);
    assert(!d.finished && releases == before && !pending);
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
        assert(d.enqueue(&req));
        for (unsigned attempt = 0; attempt < 4; ++attempt) {
            changeDuringSubmit = churn;
            d.kickOnce();
            assert(d.fence.armed == (attempt < 3) && !pending && !d.latchArmed && !s.wires && !c.wires);
            assert(!s.retains && !c.retains && releases == before && submits == beforeSubmits);
        }
        assert(d.failed == failures + 1 && !d.head && !d.directRetryFor && !d.finished);
        if (!churn) for (auto &o : other) assert(o.wires && native_adreno_is_dpu_scanout_surface(o.anchor));
        unmapOk = true;
        d.releaseDirectSlots();
        for (auto &o : other) assert(!o.wires && !o.retains);
    }
    assert(d.enqueue(&req));
    d.kickOnce();
    d.confirm();
    assert(d.finished == 1 && releases == before + 1);
    d.releaseDirectSlots();
    assert(!s.wires && !s.retains && !c.wires && !c.retains);
    entry = {};
}

static void initialPlug() {
    External d;
    d.connected = active = false;
    d.activeMode.h_active = d.activeMode.v_active = 2;
    d.activeMode.refresh_hz = 60;
    const auto count = starts, refresh = refreshUpdates, plugs = connects;
    uint32_t stats[4];
    memcpy(stats, gExtStats + 1, sizeof(stats));
    auto plug = [&] { d.dpHotplugCallback(true, &d, ++generation); };
    auto checkMode = [&](uint32_t index, uint32_t hz) {
        uint32_t mode[11]{};
        uint64_t words[4]{};
        assert(d.getDigitalModeBlock(nullptr, 65, 0, nullptr, 0,
                                     reinterpret_cast<uint8_t *>(mode), sizeof(mode)) == kIOReturnSuccess);
        assert(mode[2] == kExtTimingBase + index && d.activeModeIdx == index && d.activeTimingID == mode[2]);
        assert(d.getRefreshAttributes(words, true) && words[0] == (1ull << 32) / hz && words[2] == words[0]);
    };
    d.gate.contended = true;
    plug(); // invalidation while attempting the gate
    clockOk = false;
    plug();
    clockOk = true;
    edidOk = false;
    plug();
    edidOk = true;
    const auto writes = rawWrites, children = childUpdates, released = rawReleases;
    rawAllocationOk = false;
    plug();
    rawAllocationOk = true;
    assert(rawWrites == writes && rawReleases == released && !d.connected && starts == count);
    rawPropertyOk = false;
    plug();
    rawPropertyOk = true;
    assert(rawWrites == writes + 1 && rawReleases == released + 1 && childUpdates == children);
    assert(!d.connected && starts == count && !d.properties && connects == plugs);
    invalidateAtEdid = true;
    plug(); // invalidation between EDID setup and start
    invalidateAtEdid = false;
    assert(starts == count && connects == plugs && !d.connected);

    startOk = false;
    plug();
    startOk = true;
    assert(starts == count + 1 && lastStart.h_active == 1280 && !active && !d.connected);
    assert(d.modeCount == 2 && d.setDigitalOutMode(kExtColorID, kExtTimingBase + 1) == kIOReturnNotReady);
    assert(starts == count + 1 && !d.properties && !d.dimensions && refreshUpdates == refresh);
    assert(d.publicWidth == 2 && d.publicHeight == 2 && d.publicTiming == kExtTimingBase);
    checkMode(0, 60);
    invalidateAtStart = true;
    plug(); // the pipe came up but the delivery was withdrawn before publication
    invalidateAtStart = false;
    assert(!active && !d.connected && !native_external_display_active && connects == plugs);
    assert(!d.dimensions && !d.properties && !d.announcements && refreshUpdates == refresh);
    assert(!memcmp(stats, gExtStats + 1, sizeof(stats)));
    assert(d.activeWidth == 2 && d.activeHeight == 2 && d.activeMode.h_active == 2 && d.vsyncInterval == 16);
    checkMode(0, 60);

    invalidateAtPower = true;
    plug();
    invalidateAtPower = false;
    assert(!active && !d.connected && !native_external_display_active && connects == plugs);
    assert(!d.dimensions && !d.properties && refreshUpdates == refresh && !memcmp(stats, gExtStats + 1, sizeof(stats)));
    assert(d.publicWidth == 2 && d.publicHeight == 2 && d.publicTiming == kExtTimingBase);
    assert(d.activeWidth == 2 && d.activeHeight == 2 && d.vsyncInterval == 16);
    checkMode(0, 60);

    invalidateAtRefresh = true;
    plug();
    assert(!invalidateAtRefresh && !active && !d.connected && !d.powered && !native_external_display_active);
    assert(connects == plugs && !gExtStats[0] && !memcmp(stats, gExtStats + 1, sizeof(stats)));
    assert(d.publicWidth == 2 && d.publicHeight == 2 && d.publicTiming == kExtTimingBase);
    assert(d.bootWidth == 2 && d.bootHeight == 2 && d.activeMode.h_active == 2 && d.activeMode.v_active == 2);
    assert(d.vsyncInterval == 16 && refreshUpdates == refresh + 2 && publishedInterval == (1ull << 32) / 60);
    checkMode(0, 60);
    plug();
    assert(active && d.connected && native_external_display_active && connects == plugs + 1);
    assert(d.publicWidth == 1280 && d.publicHeight == 720 && d.publicTiming == kExtTimingBase + 1);
    assert(childUpdates > children && rawWrites == rawReleases);
    assert(d.activeWidth == 1280 && d.activeHeight == 720 && d.vsyncInterval == 20000000);
    checkMode(1, 50);
    memcpy(stats, gExtStats + 1, sizeof(stats));
    const auto announcements = d.announcements;
    invalidateAtRefresh = true;
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase) == kIOReturnNotReady);
    assert(!invalidateAtRefresh && !active && !d.connected && !d.powered && !native_external_display_active);
    assert(d.announcements == announcements + 1 && disconnects == 1); // Only power off.
    assert(connects == plugs + 1 && !gExtStats[0] && !memcmp(stats, gExtStats + 1, sizeof(stats)));
    assert(d.publicWidth == 1280 && d.publicHeight == 720 && d.publicTiming == kExtTimingBase + 1);
    assert(d.bootWidth == 1280 && d.bootHeight == 720 && d.activeMode.pixel_clock_khz == 74250);
    assert(d.vsyncInterval == 20000000 && publishedInterval == (1ull << 32) / 50);
    checkMode(1, 50);
    d.dpHotplugCallback(false, &d, ++generation);
    assert(!active && !d.connected && !native_external_display_active && disconnects == 1);

    // The monitor prefers 720p. Only the last published choice can restore 1080p.
    plug();
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase) == kIOReturnSuccess);
    checkMode(0, 60);
    invalidateAtRefresh = true;
    assert(d.setDigitalOutMode(kExtColorID, kExtTimingBase + 1) == kIOReturnNotReady);
    assert(!invalidateAtRefresh && !active && !d.connected && lastStart.h_active == 1280);
    assert(d.publicWidth == 1920 && d.publicHeight == 1080 && d.publicTiming == kExtTimingBase);
    checkMode(0, 60);
    plug();
    assert(active && d.connected && lastStart.h_active == 1920 && lastStart.v_active == 1080);
    checkMode(0, 60);

    OriginalLegacySwapRequest blank(nullptr, 1920, 1080);
    assert(d.validateSwap(&blank));
    d.dpHotplugCallback(false, &d, ++generation);
    plug();
    assert(d.connected && !d.isValidated(&blank) && d.activeWidth == 1920 && d.activeHeight == 1080);
    const auto before = blanks, reports = releases;
    d.head = &blank;
    d.kickOnce();
    assert(!d.head && d.failed == 1 && !d.finished && !d.latchArmed && !pending);
    assert(blanks == before && releases == reports);
    d.dpHotplugCallback(false, &d, ++generation);

    // R21-m1: one-shot explicit mode selection (control(1,7)) overrides EDID preferred mode (1280x720)
    // and stale/cleared resumeMode, survives a transient start failure, and is consumed on activation.
    resumeMode = {};
    selectedMode = {148500, 1920, 280, 88, 44, 1080, 45, 4, 5, 60, 0, 0, 0};
    startOk = false;
    plug();
    startOk = true;
    assert(!d.connected && lastStart.h_active == 1920 && selectedMode.h_active == 1920);
    plug();
    assert(active && d.connected && lastStart.h_active == 1920 && lastStart.v_active == 1080);
    assert(d.activeWidth == 1920 && d.activeHeight == 1080 && d.publicWidth == 1920 && d.publicHeight == 1080);
    assert(selectedMode.h_active == 0);
    checkMode(0, 60);
    d.dpHotplugCallback(false, &d, ++generation);
    // Subsequent plug without explicit selection reverts to EDID preferred 1280x720 when resumeMode is clear.
    resumeMode = {};
    plug();
    assert(active && d.connected && d.activeWidth == 1280 && d.activeHeight == 720);
    checkMode(1, 50);
    // Explicit selection also overrides an active resumeMode (1280x720 -> 1920x1080).
    d.dpHotplugCallback(false, &d, ++generation);
    assert(resumeMode.h_active == 1280);
    selectedMode = {148500, 1920, 280, 88, 44, 1080, 45, 4, 5, 60, 0, 0, 0};
    plug();
    assert(active && d.connected && d.activeWidth == 1920 && d.activeHeight == 1080 && selectedMode.h_active == 0);
    checkMode(0, 60);
    d.dpHotplugCallback(false, &d, ++generation);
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
    assert(d.enqueue(&first)); // generic stride is too short
    d.kickOnce();
    assert(directStride == 16 && d.latchArmed);
    d.confirm();
    assert(d.finished == 1 && releases == 1);
    d.kicks = 0;
    const int shown = d.shownSlot;
    auto *canceled = new OriginalLegacySwapRequest(s + 1);
    assert(d.enqueue(canceled));
    d.kickOnce();
    const int armed = d.pendingSlot;
    assert(armed >= 0 && shown >= 0 && armed != shown && pending);
    d.clear_up_swap_queue_gated();
    delete canceled;
    d.clear_up_swap_queue_gated();
    assert(d.cleanups == 2 && !d.latchRequest && d.latch.armed && d.latchArmed);
    assert(d.enqueue(&next));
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
    assert(!d.enqueue(&next)); // reject a short plane even with a valid generic stride
    pitch = 16;
    assert(d.enqueue(&next));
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
    assert(d.enqueue(&next));
    d.kickOnce();
    assert(d.scratch.data[2] == 3 && d.scratch.data[3] == 4);
    assert(d.shownSlot == shown && d.latchArmed);
    d.confirm();
    assert(d.shownSlot == -1);
    d.pageList = d.pages;
    assert(d.enqueue(&next));
    d.kickOnce();
    d.confirm();
    flipOk = false;
    assert(d.enqueue(&blank));
    d.kickOnce();
    assert(!d.latchArmed && d.shownSlot == shown && d.failed == 2);
    flipOk = true;
    assert(d.enqueue(&blank));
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
    abandonedValidations();
    validationBeforeEnqueue();
    companionFailures();
    revokedFlushWait();
    initialPlug();
    modeFailure();
    restartAndRecovery();
}

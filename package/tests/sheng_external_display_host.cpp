// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run the external display's real validation, slot, submission and latch paths.
#include <cassert>
#include <cstdint>
#include <cstring>
#include "../ShengDpCore.h"
#include "NativeLegacyRequest.h"

using IOByteCount = uint64_t;
using addr64_t = uint64_t;
enum { kIOReturnSuccess, kIOMemoryMapperNone, kIOMapAnywhere, kIOMapReadOnly, kIOMapCopybackCache };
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
struct IOMemoryDescriptor : IOMemoryMap {
    uint64_t anchor = 0;
    unsigned wires = 0;
    bool metaCast(const char *) { return true; }
    void retain() {}
    void release() {}
    IOMemoryMap *map(unsigned) { return this; }
    int prepare() { assert(!wires); ++wires; return 0; }
    void complete() {
        assert(!native_adreno_is_dpu_scanout_surface(anchor));
        assert(wires == 1);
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
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *s) { return s; }
#include "external-helpers.inc"

uint32_t native_ufs_dpu_state = 1u << 31;
uint32_t native_ufs_dpu_map(unsigned k, const uint64_t *, unsigned) { return k << 24; }
bool native_dpu_ubwc_companion_matches(uint64_t, IOMemoryDescriptor *, bool) { return true; }
bool native_dpu_ubwc_ready() { return false; }
bool native_dpu_retain_ubwc_companion(uint64_t, IOMemoryDescriptor **, uint32_t *, uint32_t *, uint32_t *, uint32_t *) {
    return false;
}

uint32_t frame, directStride, gExtStats[12];
bool pending, active = true, flipOk = true;
uint64_t mach_absolute_time() { return frame; }
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
bool sheng_dp_dpu_is_active() { return active; }
bool sheng_dp_dpu_flush_pending() { return pending; }
uint32_t sheng_dp_dpu_frame_count() { return frame; }
bool sheng_dp_dpu_flip_ubwc(uint32_t, uint32_t stride, unsigned, unsigned, bool, const ShengDpUbwc *) {
    directStride = stride;
    return pending = true;
}
bool sheng_dp_dpu_flip(uint32_t, uint32_t, unsigned, unsigned, bool) { return pending = flipOk; }
struct Timer {
    bool armed = false;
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
    unsigned cleanups = 0;
    virtual bool are_timings_enabled() const = 0;
    virtual bool validateSwap(const OriginalLegacySwapRequest *) = 0;
    virtual void clear_up_swap_queue_gated() { ++cleanups; }
};
struct External : IOMobileFramebufferLegacy {
#include "external-swaps.inc"
    DirectSlot directSlots[kExtDirectSlots]{};
    uint64_t pages[1]{}, *pageList = pages, directClock = 0;
    uint32_t activeWidth = 2, activeHeight = 2, scratchIova = 0x7000000, scratchStride = 8, scratchBytes = 32;
    IOMemoryMap scratch, *scratchBuf = &scratch;
    Timer fence, latch, *fenceTimer = &fence, *latchTimer = &latch;
    int shownSlot = -1, pendingSlot = -1;
    bool latchArmed = false, logicalPM = true, connected = true, transferred = false, fenceCaptured = false;
    uint64_t latchStart = 0, fenceTarget = 0, fenceSince = 0;
    uint32_t latchFrameCount = 0, finished = 0, kicks = 0;
    const OriginalLegacySwapRequest *validated = nullptr, *latchRequest = nullptr, *fenceFor = nullptr;
    void getDisplayDimensions(uint32_t *w, uint32_t *h) { *w = activeWidth; *h = activeHeight; }
    void addValidated(const OriginalLegacySwapRequest *r) { validated = r; }
    void clearValidated() { validated = nullptr; }
    void removeValidated(const OriginalLegacySwapRequest *) { clearValidated(); }
    bool isValidated(const OriginalLegacySwapRequest *r) { return r == validated; }
    const OriginalLegacySwapRequest *pendingSwapRequest() { return validated; }
    bool dispClockReady() { return true; }
    bool gpuWrote(const OriginalLegacySwapRequest *) { return true; }
    bool ensureScratch(unsigned, unsigned) { return true; }
    void finishTransfer(const OriginalLegacySwapRequest *r) {
        assert(r == validated);
        ++finished;
        transferred = false;
        clearValidated();
    }
    void kickSwapQueue() { ++kicks; kickOnce(); }
    void confirm() { ++frame; pending = false; checkLatchComplete(); }
};

int main() {
    External d;
    OSObject s[5];
    for (unsigned i = 0; i < 5; ++i) s[i].anchor = 4096u * (i + 1u);
    OriginalLegacySwapRequest first(s), next(s + 2), blank(nullptr);
    assert(d.validateSwap(&first)); // generic stride is too short
    d.kickOnce();
    assert(directStride == 16 && d.latchArmed);
    d.confirm();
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
    assert(!pending && !d.latchArmed);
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
    assert(!d.latchArmed && d.shownSlot == shown);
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
}

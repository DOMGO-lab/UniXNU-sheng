// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi Pad 6S Pro (sheng / SM8550) External USB-C DisplayPort IOMobileFramebufferLegacy Driver.
//
// Publishes a second genuine IOMobileFramebufferLegacy service under /arm-io/dispext0
// (isMainDisplay() == false) when booted with dp=3 on macOS 27.3 (26C5035r).
// Backed by SM8550 DPU 9.0 CTL_1 + DMA4/5 + LM_4/5 + PP_4/5 + MERGE_3D_2 + INTF_0,
// MDSS SMMU slots 4..7 (slots 4..6 zero-copy direct, slot 7 scratch/RGhA), and
// hardware INTF_0 VSync IRQ (MDP_SSPP_TOP0_INTR bit 25 via ShengDisplayStandby.cpp).
// Architecture adapted from breezeczz/UniXNU-caihong (PadExternalDisplay).

#include "NativeLegacyRequest.h"
#include "OriginalLegacyFramebufferABI.h"
#include "NativeHalfCodes.h"
#include "ShengDp.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMpowerState.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
void flush_dcache64(addr64_t addr, unsigned count, int phys);
uint64_t mach_continuous_time(void);

// Existing IOMobileFramebufferLegacy bindings from LegacyDisplaySupport27.o / original-bindings.o
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
uint64_t native_legacy_surface_width(OSObject *);
uint64_t native_legacy_surface_height(OSObject *);
uint64_t native_legacy_surface_stride(OSObject *);
uint64_t native_legacy_surface_plane_stride(OSObject *, uint32_t) __attribute__((weak_import));
uint64_t native_legacy_surface_allocation(OSObject *);
uint32_t native_legacy_surface_format(OSObject *);
uint32_t native_legacy_surface_planes(OSObject *);

void native_legacy_vsync_notify(void *display, uint64_t timestamp, uint64_t continuousTime, uint64_t interval);
bool native_legacy_set_refresh_properties(void *display);
void native_legacy_swap_info_dispatch(void *display, void *blob);
IOReturn native_legacy_relbufinfo_notify_dispatch(void *display, uint32_t swapID, uint64_t time1, uint64_t time2);
void native_legacy_hotplug_notify(void *display, uint64_t state);

OSObject *native_legacy_ioav_timing(const void *data, uint32_t standardType, uint32_t timingStandard);
void native_legacy_ioav_timing_colors(OSObject *timing, OSArray *colors);
OSObject *native_legacy_ioav_color(uint32_t standardType, uint32_t depth, uint32_t encoding,
                                   uint32_t range, uint32_t eotf, uint32_t colorimetry,
                                   bool, const OSDictionary *, const OSDictionary *,
                                   const OSDictionary *, const OSSet *);

// Board DPU SMMU (ShengUfs), GPU fences (NativeAdreno), UBWC registry (ShengDpu9Backend), and INTF_0 VSync IRQ (ShengDisplayStandby)
uint32_t native_ufs_dpu_map(unsigned slot, const uint64_t *pages, unsigned count) __attribute__((weak_import));
extern volatile uint32_t native_ufs_dpu_state __attribute__((weak_import));
bool native_adreno_fences(uint32_t *submitted, uint32_t *retired) __attribute__((weak_import));
bool native_dpu_ubwc_ready(void) __attribute__((weak_import));
void native_dpu_set_scanout_slot(unsigned slot, uint64_t physical) __attribute__((weak_import));
void native_dpu_clear_scanout_slot_if_matches(unsigned slot, uint64_t physical) __attribute__((weak_import));
bool native_dpu_retain_ubwc_companion(uint64_t anchor_pa, IOMemoryDescriptor **out_comp,
                                      uint32_t *out_total_bytes, uint32_t *out_pixel_offset,
                                      uint32_t *out_pixel_pitch, uint32_t *out_flag_pitch) __attribute__((weak_import));
typedef void (*ShengExtVblankCb)(uint64_t absTime, uint64_t contTime, void *ctx);
void sheng_ext_vblank_register(ShengExtVblankCb cb, void *ctx) __attribute__((weak_import));
void sheng_ext_vblank_enable(bool on) __attribute__((weak_import));
bool sheng_display_standby_ext_clock_ready(void) __attribute__((weak_import));
bool sheng_display_standby_mmio_ready(void) __attribute__((weak_import));
extern volatile uint32_t sheng_system_sleeping __attribute__((weak_import));
extern volatile uint32_t native_external_display_active;

IOService *sheng_external_display_allocate(void);
void sheng_ext_display_stats(uint32_t out[12]);
}

IOReturn shengExtSendAsyncResult(io_user_reference_t *reference, IOReturn result,
                                 io_user_reference_t *args, UInt32 count, IOOptionBits options)
    __asm("__ZN12IOUserClient28sendAsyncResult64WithOptionsEPyiS0_jj");

namespace {

constexpr unsigned kIOAVElementID    = 16;
constexpr unsigned kIOAVElementScore = 24;
constexpr uint64_t kExtColorID       = 200;
constexpr uint64_t kExtTimingBase    = 2000;

// External DP uses slots 4..7. Internal DSI uses 0..3 and 8..11, writeback uses 12.
// DP maps at most 32 MiB of each 64 MiB ShengUfs slot.
constexpr unsigned kExtSmmuSlotBase = 4;
constexpr unsigned kExtDirectSlots  = 3;    // slots 4, 5, 6 for zero-copy compositor IOSurfaces
constexpr unsigned kExtScratchSlot  = 7;    // slot 7 for solid-black / RGhA conversion scratch
constexpr unsigned kExtMaxModes     = SHENG_DP_MAX_MODES;
constexpr unsigned kExtMaxPages     = 8192; // 32 MiB in 4 KiB pages (fits 3840x2160x4 = 33.18 MB)

// [0]=conn [1]=w [2]=h [3]=hz [4]=timingId [5]=valOk [6]=valRej [7]=rejReason
// [8]=flips [9]=retires [10]=vsync [11]=hotplugs
static volatile uint32_t gExtStats[12];
static uint8_t *volatile gExtHalfLut = nullptr;

inline bool extIsBgra(uint32_t fmt, uint32_t planes) {
    return (fmt == 0x42475241u && planes == 0u) || (fmt == 0x26424741u && planes <= 1u);
}

inline uint64_t extSurfaceStride(OSObject *surface) {
    if (!surface) return 0u;
    if (&native_legacy_surface_plane_stride && native_legacy_surface_format(surface) == 0x26424741u &&
        native_legacy_surface_planes(surface) == 1u) {
        const uint64_t pitch = native_legacy_surface_plane_stride(surface, 0u);
        if (pitch) return pitch;
    }
    return native_legacy_surface_stride(surface);
}

// Solid background-only swap: bit 31 updated & disabled, no active layer bits, no unknown bits
// (local helper to avoid depending on unmerged GopFramebuffer NativeLegacyRequest.h changes).
inline int extBackgroundOnlyState(uint32_t updated, uint32_t disabled, uint32_t background) {
    const uint32_t known = 0x8000000fU;
    if (((updated | disabled) & ~known) || (updated & ~disabled)) return 0;
    return (updated & 0x80000000U) != 0U && (disabled & 0x80000000U) != 0U && background != 0U;
}

inline bool extIsHalf(uint32_t fmt, uint32_t planes) {
    return (fmt == 0x52476841u && planes == 0u);
}

// Explicit PoC D-cache clean for non-coherent SM8550 DPU SMMU DMA (XNU's clean_dcache64 is a barrier
// only under __ARM_COHERENT_IO__, see NativeLegacyDisplay.cpp cleanTopCache).
static void extCleanDcachePoC(uintptr_t base, uint64_t count) {
    if (!base || !count) return;
#if defined(__aarch64__)
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t step = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 0xfu);
    const uintptr_t start = base & ~(step - 1u);
    const uintptr_t end = base + static_cast<uintptr_t>(count);
    __asm__ volatile("dsb ish" ::: "memory");
    for (uintptr_t a = start; a < end; a += step) {
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)base;
    (void)count;
#endif
}

static uint8_t *extHalfTable() {
    uint8_t *tbl = __atomic_load_n(&gExtHalfLut, __ATOMIC_ACQUIRE);
    if (tbl) return tbl;
    uint8_t *made = static_cast<uint8_t *>(IOMallocData(32768));
    if (!made) return nullptr;
    unsigned mode = 1;
    PE_parse_boot_argn("fb-half", &mode, sizeof(mode));
    const uint16_t *thresholds = (mode == 2u) ? native_half::kEncoded : native_half::kLinear;
    unsigned code = 0;
    for (unsigned bits = 0; bits < 32768u; ++bits) {
        while (code < 255u && bits >= thresholds[code]) ++code;
        made[bits] = (bits >= 0x7c00u) ? (bits == 0x7c00u ? 255u : 0u) : static_cast<uint8_t>(code);
    }
    uint8_t *expected = nullptr;
    if (!__atomic_compare_exchange_n(&gExtHalfLut, &expected, made, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        IOFreeData(made, 32768);
        return expected;
    }
    return made;
}

static bool extConvertHalfToBgra(void *dst, uint64_t dstLen, uint64_t dstStride,
                                 const void *src, uint64_t srcLen, uint64_t srcStride,
                                 uint32_t w, uint32_t h) {
    const uint8_t *tbl = extHalfTable();
    if (!tbl || !w || !h) return false;
    if (dstStride < static_cast<uint64_t>(w) * 4u || srcStride < static_cast<uint64_t>(w) * 8u) return false;
    if (dstStride * (h - 1u) + static_cast<uint64_t>(w) * 4u > dstLen) return false;
    if (srcStride * (h - 1u) + static_cast<uint64_t>(w) * 8u > srcLen) return false;
    for (uint32_t y = 0; y < h; ++y) {
        const uint64_t *in = reinterpret_cast<const uint64_t *>(static_cast<const uint8_t *>(src) + srcStride * y);
        uint32_t *out = reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(dst) + dstStride * y);
        for (uint32_t x = 0; x < w; ++x) {
            const uint64_t p = in[x];
            const uint32_t r = static_cast<uint32_t>(p) & 0xffffu;
            const uint32_t g = static_cast<uint32_t>(p >> 16) & 0xffffu;
            const uint32_t b = static_cast<uint32_t>(p >> 32) & 0xffffu;
            const uint32_t rv = (r & 0x8000u) ? 0u : tbl[r];
            const uint32_t gv = (g & 0x8000u) ? 0u : tbl[g];
            const uint32_t bv = (b & 0x8000u) ? 0u : tbl[b];
            out[x] = 0xff000000u | (rv << 16) | (gv << 8) | bv;
        }
    }
    return true;
}

__attribute__((noreturn, noinline, used))
void shengExtBackendGuard(unsigned slot, void *object, void *caller) {
    panic("ShengExternalDisplay: unimplemented IOMFB slot=%u obj=%p caller=%p conn=%u mode=%ux%u@%u",
          slot, object, caller, gExtStats[0], gExtStats[1], gExtStats[2], gExtStats[3]);
}

} // namespace

class ShengExternalDisplay : public IOMobileFramebufferLegacy {
    OSDeclareDefaultStructors(ShengExternalDisplay)

    struct DirectSlot {
        OSObject *surface;
        IOMemoryDescriptor *memory;
        IOMemoryDescriptor *compMemory;
        uint32_t iova;
        uint64_t used;
        uint64_t anchorPhysical;
        ShengDpUbwc ubwc;
    };
    struct SwapInfo {
        uint32_t swapID;
        uint32_t pad;
        uint64_t words[5];
    };
    static_assert(sizeof(SwapInfo) == 48, "IOMobileFramebufferLegacy::SwapInfoBlob");

    bool logicalPM;
    bool connected;
    bool stopPending;
    bool pmOff;
    bool blankNeeded;
    bool sinkPowerOnNeeded;
    uint64_t connectedGeneration;
    IOCommandGate *hotplugGate;
    const OriginalLegacySwapRequest *reportRequest;
    bool transferred;
    bool kicking;
    bool rekick;
    bool displayChildAttached;
    IOPMPowerState pmStates[2];

    ShengDpTiming modes[kExtMaxModes];
    unsigned modeCount;
    unsigned activeModeIdx;
    ShengDpTiming activeMode;
    uint32_t activeTimingID;
    uint32_t activeWidth;
    uint32_t activeHeight;
    uint32_t vsyncHz;
    uint64_t vsyncInterval;
    uint32_t colorRemapMode;

    IOTimerEventSource *vblankTimer;
    IOTimerEventSource *vsyncFallbackTimer;
    IOTimerEventSource *fenceTimer;
    IOTimerEventSource *latchTimer;
    IOTimerEventSource *sinkPowerTimer;
    bool fallbackTimerArmed;
    uint64_t fallbackTimerDeadlineAbs;
    bool sinkPowerRetryStamped;
    uint64_t lastSinkPowerRetryAbs;
    volatile uint64_t hwVblankAbs;
    volatile uint64_t hwVblankCont;
    volatile uint32_t hwVblankSeq;
    uint32_t lastHandledVblankSeq;
    uint64_t lastVsyncSent;

    DirectSlot directSlots[kExtDirectSlots];
    const OriginalLegacySwapRequest *directRetryFor;
    unsigned directRetries;
    uint64_t *pageList;
    uint64_t directClock;
    int shownSlot;
    int pendingSlot;
    bool latchArmed; // CTL_1 can outlive the family request, including flips to scratch.

    IOBufferMemoryDescriptor *scratchBuf;
    uint32_t scratchIova;
    uint32_t scratchBytes;
    uint32_t scratchStride;
    uint32_t scratchW;
    uint32_t scratchH;

    static constexpr unsigned kValidatedCap = 16;
    const OriginalLegacySwapRequest *validated[kValidatedCap];
    uint64_t validatedAt[kValidatedCap];
    uint64_t validationSequence;
    const OriginalLegacySwapRequest *flushWaitFor;
    const OriginalLegacySwapRequest *fenceFor;
    uint32_t fenceTarget;
    uint64_t fenceSince;
    bool fenceCaptured;

    const OriginalLegacySwapRequest *latchRequest;
    uint64_t latchStart;
    uint32_t latchFrameCount;

    static constexpr unsigned kSwapInfoRing = 6;
    SwapInfo swapInfo[kSwapInfoRing];
    unsigned swapInfoRead;
    unsigned swapInfoWrite;

    IOService *childDisplay;

    static bool putNumber(OSDictionary *d, const char *key, uint64_t value, unsigned bits = 32) {
        OSNumber *n = OSNumber::withNumber(value, bits);
        const bool ok = n && d->setObject(key, n);
        OSSafeReleaseNULL(n);
        return ok;
    }
    static bool putString(OSDictionary *d, const char *key, const char *value) {
        OSString *s = OSString::withCString(value);
        const bool ok = s && d->setObject(key, s);
        OSSafeReleaseNULL(s);
        return ok;
    }
    static OSDictionary *makePoint(uint32_t x, uint32_t y) {
        OSDictionary *d = OSDictionary::withCapacity(3);
        if (d && (!putNumber(d, "X", x) || !putNumber(d, "Y", y))) OSSafeReleaseNULL(d);
        return d;
    }
    static bool putPoint(OSDictionary *d, const char *key, uint32_t x, uint32_t y) {
        OSDictionary *v = makePoint(x, y);
        const bool ok = v && d->setObject(key, v);
        OSSafeReleaseNULL(v);
        return ok;
    }

    static void makeExternalUuid(uint8_t uuid[16]) {
        uint64_t seed = 0;
        if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
            OSData *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
            if (id && id->getLength() >= sizeof(seed)) memcpy(&seed, id->getBytesNoCopy(), sizeof(seed));
            chosen->release();
        }
        static const char label[] __attribute__((section("__DATA_CONST,__const"))) = "sheng-external-dp-0";
        uint64_t h = 0xcbf29ce484222325ull;
        for (unsigned i = 0; i < 8u; ++i) h = (h ^ ((seed >> (8u * i)) & 0xffu)) * 0x100000001b3ull;
        for (unsigned half = 0; half < 2u; ++half) {
            for (const char *c = label; *c; ++c) h = (h ^ static_cast<uint8_t>(*c)) * 0x100000001b3ull;
            h = (h ^ half) * 0x100000001b3ull;
            for (unsigned i = 0; i < 8u; ++i) uuid[half * 8u + i] = static_cast<uint8_t>(h >> (8u * i));
        }
        uuid[6] = static_cast<uint8_t>((uuid[6] & 0x0fu) | 0x50u);
        uuid[8] = static_cast<uint8_t>((uuid[8] & 0x3fu) | 0x80u);
    }

    bool isValidated(const OriginalLegacySwapRequest *request) const {
        if (!request) return false;
        for (unsigned i = 0; i < kValidatedCap; ++i) {
            if (validated[i] == request) return true;
        }
        return false;
    }
    const OriginalLegacySwapRequest *familyCurrentSwap() const {
        const OriginalLegacySwapRequest *request = nullptr;
        memcpy(&request, reinterpret_cast<const unsigned char *>(this) + kLegacyCurrentSwap, sizeof(request));
        return request;
    }
    // All cache mutations share the family queue's gate. An address can
    // be reused without the earlier validation ever reaching the queue.
    bool addValidated(const OriginalLegacySwapRequest *request) {
        unsigned slot = kValidatedCap;
        for (unsigned i = 0; i < kValidatedCap; ++i) {
            if (validated[i] == request) { slot = i; break; }
            if (!validated[i] && slot == kValidatedCap) slot = i;
        }
        if (slot == kValidatedCap) slot = oldestSpeculativeOnGate();
        if (slot == kValidatedCap) return false;
        validated[slot] = request;
        validatedAt[slot] = ++validationSequence;
        return true;
    }
    unsigned oldestSpeculativeOnGate() {
        const auto *activeRequest = familyCurrentSwap();
        const OriginalLegacySwapRequest *queued[kValidatedCap];
        unsigned count = 0;
        for (auto *node = pendingSwapRequest(); node; node = queuedAfter(node)) {
            if (count == kValidatedCap) return kValidatedCap;
            queued[count++] = node;
        }
        // Compare saved addresses only. Dereference requests exclusively
        // through the live queue above, including those behind a priority head.
        unsigned oldest = kValidatedCap;
        for (unsigned i = 0; i < kValidatedCap; ++i) {
            const auto *entry = validated[i];
            if (entry == activeRequest || entry == flushWaitFor || entry == directRetryFor ||
                entry == fenceFor || entry == latchRequest || entry == reportRequest) continue;
            unsigned j = 0;
            while (j < count && queued[j] != entry) ++j;
            if (j < count) continue;
            if (oldest == kValidatedCap || validatedAt[i] < validatedAt[oldest]) oldest = i;
        }
        return oldest;
    }
    void removeValidated(const OriginalLegacySwapRequest *request) {
        if (!request) return;
        if (flushWaitFor == request) flushWaitFor = nullptr;
        for (unsigned i = 0; i < kValidatedCap; ++i) {
            if (validated[i] == request) validated[i] = nullptr;
        }
    }
    void clearValidated() {
        flushWaitFor = nullptr;
        memset(validated, 0, sizeof(validated));
    }

    bool vsyncWanted() const {
        const void *head = nullptr;
        memcpy(&head, reinterpret_cast<const unsigned char *>(this) + kLegacyVsyncClients, sizeof(head));
        return head != nullptr;
    }

    bool ensureScratch(uint32_t w, uint32_t h) {
        if (!w || !h) return false;
        if (!&native_ufs_dpu_map || !&native_ufs_dpu_state || !(native_ufs_dpu_state >> 31)) return false;
        const uint32_t stride = (w * 4u + 63u) & ~63u;
        const uint32_t align  = (PAGE_SIZE > 16384u) ? static_cast<uint32_t>(PAGE_SIZE) : 16384u;
        const uint64_t bytes64 = (static_cast<uint64_t>(stride) * h + (align - 1u)) &
                                 ~static_cast<uint64_t>(align - 1u);
        if (!bytes64 || bytes64 > static_cast<uint64_t>(kExtMaxPages) * 4096u) return false;
        const uint32_t bytes = static_cast<uint32_t>(bytes64);

        if (scratchBuf && scratchIova && scratchBytes >= bytes && scratchW == w && scratchH == h) {
            return true;
        }
        if (scratchIova) {
            native_ufs_dpu_map(kExtScratchSlot, nullptr, 0);
            scratchIova = 0;
        }
        OSSafeReleaseNULL(scratchBuf);

        scratchBuf = IOBufferMemoryDescriptor::inTaskWithOptions(
            kernel_task, static_cast<IOOptionBits>(kIODirectionInOut), bytes, align);
        if (!scratchBuf) return false;
        void *va = scratchBuf->getBytesNoCopy();
        if (!va) {
            OSSafeReleaseNULL(scratchBuf);
            return false;
        }
        bzero(va, bytes);
        extCleanDcachePoC(reinterpret_cast<uintptr_t>(va), bytes);

        const unsigned pageCount = bytes / 4096u;
        if (!pageList || pageCount > kExtMaxPages) {
            OSSafeReleaseNULL(scratchBuf);
            return false;
        }
        for (unsigned i = 0; i < pageCount; ++i) {
            IOByteCount segLen = 0;
            const uint64_t pa = scratchBuf->getPhysicalSegment(static_cast<IOByteCount>(i) * 4096u,
                                                               &segLen, kIOMemoryMapperNone);
            if (!pa || segLen < 4096u || (pa & 4095u) || pa >= (1ULL << 36)) {
                OSSafeReleaseNULL(scratchBuf);
                return false;
            }
            pageList[i] = pa;
        }
        const uint32_t iova = native_ufs_dpu_map(kExtScratchSlot, pageList, pageCount);
        if (!iova) {
            OSSafeReleaseNULL(scratchBuf);
            return false;
        }
        scratchIova   = iova;
        scratchBytes  = bytes;
        scratchStride = stride;
        scratchW      = w;
        scratchH      = h;
        return true;
    }

    static void retireDirectSlot(unsigned slot, DirectSlot &s) {
        if (&native_dpu_clear_scanout_slot_if_matches)
            native_dpu_clear_scanout_slot_if_matches(slot, s.anchorPhysical);
        else if (&native_dpu_set_scanout_slot)
            native_dpu_set_scanout_slot(slot, 0u);
        if (s.compMemory) {
            s.compMemory->complete();
            s.compMemory->release();
        }
        if (s.memory) {
            s.memory->complete();
            s.memory->release();
        }
        s.surface->release();
        s = {};
    }

    static void releaseSlots(DirectSlot *slots) {
        for (unsigned k = 0; k < kExtDirectSlots; ++k) {
            DirectSlot &s = slots[k];
            if (s.surface) {
                if (&native_ufs_dpu_map) native_ufs_dpu_map(kExtSmmuSlotBase + k, nullptr, 0);
                retireDirectSlot(kExtSmmuSlotBase + k, s);
            }
        }
    }

    void releaseDirectSlots() {
        releaseSlots(directSlots);
        shownSlot = -1;
        pendingSlot = -1;
        latchArmed = false;
        latchRequest = nullptr;
    }

    // Slots 4..7 belong to a single pipe. If the service is destroyed
    // during a timeout, transfer just the pins to the DP worker. A new
    // service cannot claim the slots until that worker confirms the stop.
    enum PoolState : unsigned { PoolFree, PoolLive, PoolRetiring };
    static inline unsigned poolState;
    static inline DirectSlot retiredSlots[kExtDirectSlots];
    static inline IOBufferMemoryDescriptor *retiredScratch;
    static inline uint32_t retiredIova;

    static void releaseScratch(IOBufferMemoryDescriptor *&buf, uint32_t &iova) {
        if (iova && &native_ufs_dpu_map) native_ufs_dpu_map(kExtScratchSlot, nullptr, 0);
        iova = 0;
        OSSafeReleaseNULL(buf);
    }

    bool claimMappings() {
        unsigned freeState = PoolFree;
        if (!__atomic_compare_exchange_n(&poolState, &freeState, PoolLive, false,
                                         __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return false;
        pageList = static_cast<uint64_t *>(IOMallocData(kExtMaxPages * sizeof(uint64_t)));
        if (!pageList) __atomic_store_n(&poolState, PoolFree, __ATOMIC_RELEASE);
        return pageList != nullptr;
    }

    void retireMappings() {
        if (!pageList) return;
        const bool stopped = sheng_dp_dpu_stop();
        if (stopped) {
            releaseDirectSlots();
            releaseScratch(scratchBuf, scratchIova);
        } else {
            for (unsigned i = 0; i < kExtDirectSlots; ++i) {
                retiredSlots[i] = directSlots[i];
                directSlots[i] = {};
            }
            retiredScratch = scratchBuf;
            retiredIova = scratchIova;
            scratchBuf = nullptr;
            scratchIova = 0;
        }
        // pageList is only CPU staging storage for native_ufs_dpu_map.
        IOFreeData(pageList, kExtMaxPages * sizeof(uint64_t));
        pageList = nullptr;
        __atomic_store_n(&poolState, stopped ? PoolFree : PoolRetiring, __ATOMIC_RELEASE);
    }

    static bool backingMatches(const DirectSlot &slot) {
        const auto &u = slot.ubwc;
        return native_dpu_ubwc_companion_matches_layout(slot.anchorPhysical, slot.compMemory, u.active != 0u,
                                                        u.total_bytes, u.pixel_offset, u.pixel_pitch, u.flag_pitch);
    }

    static constexpr int kRetryDirect = -2;
    static constexpr int kInvalidDirect = -3;
    int mapDirectSlot(OSObject *surface, IOMemoryDescriptor *memory) {
        if (!pageList || !&native_ufs_dpu_map || !&native_ufs_dpu_state || !(native_ufs_dpu_state >> 31)) {
            return -1;
        }
        ++directClock;
        int pick = -1;
        for (unsigned k = 0; k < kExtDirectSlots; ++k) {
            if (directSlots[k].surface == surface && directSlots[k].memory == memory) {
                if (backingMatches(directSlots[k])) {
                    directSlots[k].used = directClock;
                    return static_cast<int>(k);
                }
                // A stale live slot still owns its mapping. Search for a
                // current copy first, then reuse only an unpinned slot.
                if (static_cast<int>(k) != shownSlot && static_cast<int>(k) != pendingSlot)
                    pick = static_cast<int>(k);
            }
        }
        if (pick < 0) {
            for (unsigned k = 0; k < kExtDirectSlots; ++k) {
                if (static_cast<int>(k) == shownSlot || static_cast<int>(k) == pendingSlot) continue;
                if (pick < 0 || !directSlots[k].surface ||
                    (directSlots[pick].surface && directSlots[k].used < directSlots[pick].used)) {
                    pick = static_cast<int>(k);
                }
            }
        }
        if (pick < 0) return kRetryDirect;

        const IOByteCount memLen = memory->getLength();
        if (!memLen || memLen > static_cast<IOByteCount>(kExtMaxPages) * 4096u) return -1;
        if (memory->prepare() != kIOReturnSuccess) return -1;

        IOByteCount seg0Len = 0;
        const addr64_t anchorPa = memory->getPhysicalSegment(0, &seg0Len, kIOMemoryMapperNone);
        IOMemoryDescriptor *compMem = nullptr;
        const auto abandon = [&](int result) {
            if (compMem) {
                compMem->complete();
                compMem->release();
            }
            memory->complete();
            return result;
        };
        ShengDpUbwc ubwc = {};
        if (anchorPa && !(anchorPa & 0xfffu) &&
            &native_dpu_ubwc_ready && native_dpu_ubwc_ready() &&
            &native_dpu_retain_ubwc_companion) {
            uint32_t uTotal = 0u, uOff = 0u, uPitch = 0u, uFlag = 0u;
            if (native_dpu_retain_ubwc_companion(anchorPa, &compMem, &uTotal, &uOff, &uPitch, &uFlag)) {
                ubwc = {1u, uOff, uPitch, uFlag, uTotal};
            }
        }

        // Check the retained snapshot before evicting anything. A registered
        // surface with an unusable layout has no linear fallback.
        const DirectSlot candidate{surface, memory, compMem, 0u, directClock, anchorPa, ubwc};
        if (!backingMatches(candidate)) return abandon(kRetryDirect);
        IOMemoryDescriptor *mapMem = compMem ? compMem : memory;
        const IOByteCount mapLen = mapMem->getLength();
        if (ubwc.active && (!sheng_dp_ubwc_covers(ubwc.total_bytes, ubwc.pixel_offset, ubwc.pixel_pitch,
                                                  ubwc.flag_pitch, activeWidth, activeHeight) ||
                            mapLen < ubwc.total_bytes || mapLen > static_cast<IOByteCount>(kExtMaxPages) * 4096u))
            return abandon(kInvalidDirect);
        const unsigned smmuSlot = kExtSmmuSlotBase + static_cast<unsigned>(pick);
        DirectSlot &slot = directSlots[pick];
        if (slot.surface) {
            if (!native_ufs_dpu_map(smmuSlot, nullptr, 0)) return abandon(kRetryDirect);
            retireDirectSlot(smmuSlot, slot);
        }
        unsigned count = 0;
        bool ok = (mapLen > 0 && mapLen <= static_cast<IOByteCount>(kExtMaxPages) * 4096u);
        for (IOByteCount off = 0; off < mapLen && ok; ) {
            IOByteCount segLen = 0;
            const addr64_t pa = mapMem->getPhysicalSegment(off, &segLen, kIOMemoryMapperNone);
            if (!pa || (pa & 0xfffu) || !segLen || pa >= (1ULL << 36) ||
                (segLen < mapLen - off && (segLen & 0xfffu))) {
                ok = false;
                break;
            }
            for (IOByteCount at = 0; at < segLen && off + at < mapLen; at += 4096u) {
                if (count >= kExtMaxPages) { ok = false; break; }
                pageList[count++] = pa + at;
            }
            off += segLen;
        }
        const uint32_t iova = ok ? native_ufs_dpu_map(smmuSlot, pageList, count) : 0u;
        if (!iova) return abandon(ubwc.active ? kInvalidDirect : -1);
        surface->retain();
        memory->retain();
        slot = candidate;
        slot.iova = iova;
        if (&native_dpu_set_scanout_slot) native_dpu_set_scanout_slot(smmuSlot, anchorPa);
        return pick;
    }

    unsigned selectPlugMode() {
        ShengDpTiming raw[kExtMaxModes];
        const unsigned rawCount = sheng_dp_get_modes(raw, kExtMaxModes);
        const uint32_t maxPclk = sheng_dp_max_pclk_khz();

        modeCount = 0;
        for (unsigned i = 0; i < rawCount && modeCount < kExtMaxModes; ++i) {
            const auto &m = raw[i];
            if (m.h_active < 320u || m.v_active < 240u || (m.h_active & 1u) ||
                m.h_active > 3840u || m.v_active > 2160u) {
                continue;
            }
            const uint64_t stride = (static_cast<uint64_t>(m.h_active) * 4u + 63u) & ~63ull;
            if (stride * m.v_active > static_cast<uint64_t>(kExtMaxPages) * 4096u) continue;
            if (maxPclk && m.pixel_clock_khz > maxPclk) continue;
            modes[modeCount++] = m;
        }
        if (modeCount == 0u) {
            ShengDpTiming cur = {};
            if (sheng_dp_get_active_mode(&cur) && cur.h_active && cur.v_active) {
                modes[modeCount++] = cur;
            } else {
                modes[modeCount++] = ShengDpTiming{148500u, 1920, 280, 88, 44, 1080, 45, 4, 5, 60, 0, 0, 1};
            }
        }

        unsigned selected = 0;
        for (unsigned i = 0; i < modeCount; ++i) {
            if (modes[i].preferred) { selected = i; break; }
        }
        ShengDpTiming chosen = {};
        if (sheng_dp_get_selected_mode(&chosen)) {
            const int at = sheng_dp_find_mode(modes, modeCount, &chosen);
            if (at >= 0) return static_cast<unsigned>(at);
        }
        ShengDpTiming resume = {};
        if (sheng_dp_get_resume_mode(&resume)) {
            const int at = sheng_dp_find_mode(modes, modeCount, &resume);
            if (at >= 0) selected = static_cast<unsigned>(at);
        }
        return selected;
    }

    bool publishIoavProperties(unsigned selected) {
        const auto &preferred = modes[selected];
        char mfg[4] = {};
        char name[16] = {};
        uint16_t prodId = 0;
        uint8_t wCm = 0, hCm = 0;
        sheng_dp_get_identity(mfg, &prodId, &wCm, &hCm, name);
        if (!mfg[0]) { mfg[0] = 'D'; mfg[1] = 'P'; mfg[2] = 'X'; mfg[3] = 0; }
        if (!name[0]) strlcpy(name, "External DP", sizeof(name));

        // Use IOAV colorimetry 1 (standard 8-bit sRGB) rather than 16 (NativeRGB): on external
        // displays (isMainDisplay() == false), macOS 27.3 QuartzCore maps Colorimetry=16 to
        // RGBCalibrated_8bit (enum 13), setting supportsExtendedColors=1 and allocating 2-plane
        // 10-bit 'b3a8' (MTLPixelFormatRGB10A8_2P_XR10 = 550), which NativeMetal does not map
        // and causes WindowServer to abort. Colorimetry=1 selects RGB_8bit -> 32-bit 'BGRA' (80).
        OSObject *color = native_legacy_ioav_color(2, 8, 0, 0, 0, 1, false, nullptr, nullptr, nullptr, nullptr);
        OSArray *colors = OSArray::withCapacity(1);
        OSArray *timingColors = OSArray::withCapacity(1);
        OSArray *timings = OSArray::withCapacity(modeCount);
        OSDictionary *attributes = OSDictionary::withCapacity(16);
        OSDictionary *product = OSDictionary::withCapacity(8);
        OSDictionary *chromaticity = OSDictionary::withCapacity(3);
        OSDictionary *white = makePoint(20493, 21561);
        OSDictionary *transport = OSDictionary::withCapacity(2);
        OSDictionary *source = OSDictionary::withCapacity(6);
        OSDictionary *scaling = OSDictionary::withCapacity(2);

        bool done = false;
        do {
            if (!color || !colors || !timingColors || !timings || !attributes ||
                !product || !chromaticity || !white || !transport || !source || !scaling) break;

            auto setElemId = [](OSObject *elem, uint64_t id, uint32_t score) {
                uint8_t *base = reinterpret_cast<uint8_t *>(elem);
                memcpy(base + kIOAVElementID, &id, 8);
                memcpy(base + kIOAVElementScore, &score, 4);
            };
            setElemId(color, kExtColorID, static_cast<uint32_t>(kExtColorID));
            if (!colors->setObject(color) || !timingColors->setObject(color)) break;

            bool timingsOk = true;
            for (unsigned i = 0; i < modeCount; ++i) {
                const auto &m = modes[i];
                uint8_t td[80] = {};
                auto putW = [&](unsigned off, uint32_t val) { memcpy(td + off, &val, 4); };
                const uint32_t hTotal = static_cast<uint32_t>(m.h_active) + m.h_blank;
                const uint32_t vTotal = static_cast<uint32_t>(m.v_active) + m.v_blank;
                const uint32_t hBp = (m.h_blank > m.h_front_porch + m.h_sync_width)
                    ? static_cast<uint32_t>(m.h_blank - m.h_front_porch - m.h_sync_width) : 16u;
                const uint32_t vBp = (m.v_blank > m.v_front_porch + m.v_sync_width)
                    ? static_cast<uint32_t>(m.v_blank - m.v_front_porch - m.v_sync_width) : 4u;
                const uint32_t hz = m.refresh_hz ? m.refresh_hz : 60u;

                putW(4,  hTotal);
                putW(8,  m.h_active);
                putW(12, m.h_sync_width);
                putW(16, hBp);
                putW(20, m.h_front_porch);
                putW(28, m.h_sync_neg ? 0u : 1u);
                putW(36, vTotal);
                putW(40, m.v_active);
                putW(44, m.v_sync_width);
                putW(48, vBp);
                putW(52, m.v_front_porch);
                putW(56, hz << 16);
                putW(68, m.pixel_clock_khz * 1000u);

                OSObject *te = native_legacy_ioav_timing(td, 2, 4);
                if (!te) { timingsOk = false; break; }
                const uint64_t tid = kExtTimingBase + i;
                const uint32_t score = (i == selected) ? 200000u : (100000u - i);
                setElemId(te, tid, score);
                native_legacy_ioav_timing_colors(te, timingColors);
                if (!timings->setObject(te)) { te->release(); timingsOk = false; break; }
                te->release();
            }
            if (!timingsOk) break;

            if (!putString(product, "ManufacturerID", mfg) ||
                !putNumber(product, "ProductID", prodId) ||
                !putNumber(product, "SerialNumber", 0) ||
                !putString(product, "ProductName", name)) break;

            if (!putPoint(chromaticity, "Red", 41943, 21627) ||
                !putPoint(chromaticity, "Green", 19661, 39322) ||
                !putPoint(chromaticity, "Blue", 9830, 3932) ||
                !putNumber(white, "Gamma", 144179)) break;

            if (!attributes->setObject("SupportsPQEOTF", kOSBooleanFalse) ||
                !attributes->setObject("ProductAttributes", product) ||
                !attributes->setObject("Chromaticity", chromaticity) ||
                !attributes->setObject("DefaultColorSpaceIsSRGB", kOSBooleanTrue) ||
                !attributes->setObject("DefaultWhitePoint", white) ||
                !attributes->setObject("SupportsStandby", kOSBooleanTrue) ||
                !putNumber(attributes, "ContinuousFrequencySupport", 3) ||
                !putNumber(attributes, "NativeFormatHorizontalPixels", preferred.h_active) ||
                !putNumber(attributes, "NativeFormatVerticalPixels", preferred.v_active) ||
                !putNumber(attributes, "PreciseAspectRatio", (static_cast<uint64_t>(preferred.h_active) << 16) / preferred.v_active)) break;

            if (wCm && hCm) {
                putNumber(attributes, "MaxHorizontalImageSize", wCm);
                putNumber(attributes, "MaxVerticalImageSize", hCm);
            }
            if (!putString(transport, "Upstream", "DisplayPort") ||
                !putString(transport, "Downstream", "DisplayPort")) break;
            if (!putNumber(source, "MaxSrcBufferWidth", 16384) ||
                !putNumber(source, "MaxSrcBufferHeight", 16384) ||
                !putNumber(source, "MaxSrcRectWidth", 8192) ||
                !putNumber(source, "MaxSrcRectTotal", 0) ||
                !putNumber(source, "IOMFBMaxCompressedSizeInBytes", 0)) break;
            if (!putNumber(scaling, "RGBLayer_MinScaleFraction", 1) ||
                !putNumber(scaling, "RGBLayer_MaxScale", 1)) break;

            done = setProperty("DisplayAttributes", attributes) &&
                   setProperty("Transport", transport) &&
                   setProperty("ColorElements", colors) &&
                   setProperty("TimingElements", timings) &&
                   setProperty("IOMFBMaxSrcPixels", source) &&
                   setProperty("IOMFBScalingLimits", scaling);
        } while (false);

        OSSafeReleaseNULL(attributes);
        OSSafeReleaseNULL(product);
        OSSafeReleaseNULL(chromaticity);
        OSSafeReleaseNULL(white);
        OSSafeReleaseNULL(transport);
        OSSafeReleaseNULL(source);
        OSSafeReleaseNULL(scaling);
        OSSafeReleaseNULL(colors);
        OSSafeReleaseNULL(timings);
        OSSafeReleaseNULL(timingColors);
        OSSafeReleaseNULL(color);

        return done;
    }

    bool publishEdidProperties(unsigned selected) {
        if (!publishIoavProperties(selected)) return false;
        uint8_t edid[512] = {};
        const unsigned edidLen = sheng_dp_get_edid(edid, sizeof(edid));
        if (edidLen < 128u) return true;
        OSData *edidData = OSData::withBytes(edid, edidLen);
        if (!edidData) return false;
        const bool done = setProperty("NativeDisplayEDID", edidData);
        if (done) publishChildEdid(edid, edidData);
        edidData->release();
        return done;
    }

    void publishChildEdid(const uint8_t *edid, OSData *edidData) {
        if (childDisplay) {
            childDisplay->setProperty("IODisplayEDID", edidData);
            childDisplay->setProperty("DisplayVendorID", static_cast<unsigned long long>((edid[8] << 8) | edid[9]), 32);
            childDisplay->setProperty("DisplayProductID", static_cast<unsigned long long>(edid[10] | (edid[11] << 8)), 32);
        } else if (!displayChildAttached) {
            displayChildAttached = true;
            retain();
            thread_t th = nullptr;
            if (kernel_thread_start(attachChildDisplayThread, this, &th) == KERN_SUCCESS && th) {
                thread_deallocate(th);
            } else {
                displayChildAttached = false;
                release();
            }
        }
    }

    static void attachChildDisplayThread(void *ctx, wait_result_t) {
        auto *self = static_cast<ShengExternalDisplay *>(ctx);
        const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
        OSObject *obj = (loaded == kOSReturnSuccess || loaded == kOSKextReturnStartStopError)
                            ? OSMetaClass::allocClassWithName("IODisplay")
                            : nullptr;
        IOService *disp = OSDynamicCast(IOService, obj);
        OSData *edid = OSDynamicCast(OSData, self->getProperty("NativeDisplayEDID"));
        bool attached = false;
        if (disp && edid && edid->getLength() >= 128u && disp->init()) {
            const uint8_t *b = static_cast<const uint8_t *>(edid->getBytesNoCopy());
            disp->setProperty("IODisplayEDID", edid);
            disp->setProperty("DisplayVendorID", static_cast<unsigned long long>((b[8] << 8) | b[9]), 32);
            disp->setProperty("DisplayProductID", static_cast<unsigned long long>(b[10] | (b[11] << 8)), 32);
            disp->setName("ExternalDisplay");
            attached = disp->attach(self);
            if (attached) {
                disp->retain();
                self->childDisplay = disp;
            }
        }
        IOLog("sheng ext: IODisplay %u (kext %d)\n", attached ? 1u : 0u, (int)loaded);
        OSSafeReleaseNULL(obj);
        self->release();
        thread_terminate(current_thread());
    }

    static void extVblankIsr(uint64_t absTime, uint64_t contTime, void *ctx) {
        auto *self = static_cast<ShengExternalDisplay *>(ctx);
        if (!self || !self->vblankTimer) return;
        self->hwVblankAbs = absTime;
        self->hwVblankCont = contTime;
        __atomic_fetch_add(&self->hwVblankSeq, 1u, __ATOMIC_RELEASE);
        self->vblankTimer->setTimeoutUS(1);
    }

    static void vblankTimerFired(OSObject *owner, IOTimerEventSource *) {
        static_cast<ShengExternalDisplay *>(owner)->handleVblankOnGate();
    }

    void handleVblankOnGate() {
        const uint32_t seq = __atomic_load_n(&hwVblankSeq, __ATOMIC_ACQUIRE);
        if (seq == lastHandledVblankSeq) return;
        lastHandledVblankSeq = seq;

        const uint64_t absT = hwVblankAbs ? hwVblankAbs : mach_absolute_time();
        const uint64_t contT = hwVblankCont ? hwVblankCont : mach_continuous_time();

        if (connected && vsyncWanted()) {
            lastVsyncSent = absT;
            native_legacy_vsync_notify(this, absT, contT, vsyncInterval);
            __atomic_fetch_add(&gExtStats[10], 1u, __ATOMIC_RELAXED);
        }
        checkLatchComplete();
    }

    bool fallbackRetryNeeded() const {
        if (!connected) return stopPending && !latchTimer;
        const bool needSinkRetry = sinkPowerOnNeeded && !pmOff && !stopPending &&
                                   !sinkPowerTimer && (!latchTimer || latchArmed);
        const bool needStopRetry = stopPending && !latchTimer;
        return needSinkRetry || needStopRetry;
    }

    void cancelFallbackTimer() {
        if (vsyncFallbackTimer) vsyncFallbackTimer->cancelTimeout();
        fallbackTimerArmed = false;
        fallbackTimerDeadlineAbs = 0;
    }

    void scheduleFallbackTimerUS(UInt32 us) {
        if (!vsyncFallbackTimer) return;
        uint64_t deltaAbs = 0;
        nanoseconds_to_absolutetime(static_cast<uint64_t>(us) * 1000ull, &deltaAbs);
        const uint64_t now = mach_absolute_time();
        const uint64_t wantDeadline = now + deltaAbs;
        // R8-M1 / R12-m2: preserve an existing earlier-or-equal deadline and program the exact
        // absolute deadline via wakeAtTime() so preemption before programming cannot push expiry
        // past wantDeadline; commit cached armed state only on successful scheduling.
        if (fallbackTimerArmed && fallbackTimerDeadlineAbs <= wantDeadline) {
            return;
        }
        if (vsyncFallbackTimer->wakeAtTime(static_cast<AbsoluteTime>(wantDeadline)) == kIOReturnSuccess) {
            fallbackTimerArmed = true;
            fallbackTimerDeadlineAbs = wantDeadline;
        }
    }

    static void fallbackVsyncFired(OSObject *owner, IOTimerEventSource *) {
        static_cast<ShengExternalDisplay *>(owner)->fallbackVsyncTick();
    }

    void fallbackVsyncTick() {
        fallbackTimerArmed = false;
        fallbackTimerDeadlineAbs = 0;
        if (stopPending) {
            if (stopPipe() && sinkPowerOnNeeded && connected && !pmOff) {
                if (ensureSinkPowerOn()) kickSwapQueue();
                else armSinkPowerRetry();
            }
            if (connected && vsyncWanted()) armFallbackVsync();
            return;
        }
        if (!connected) return;
        if (sinkPowerOnNeeded && !pmOff) {
            if (ensureSinkPowerOn()) {
                kickSwapQueue();
            } else if (!sinkPowerTimer && (!latchTimer || latchArmed)) {
                armSinkPowerRetry();
            }
        }
        if (!vsyncWanted()) return;
        const uint64_t now = mach_absolute_time();
        if (!lastVsyncSent || now - lastVsyncSent >= 2 * vsyncInterval) {
            lastVsyncSent = now;
            native_legacy_vsync_notify(this, now, mach_continuous_time(), vsyncInterval);
            __atomic_fetch_add(&gExtStats[10], 1u, __ATOMIC_RELAXED);
        }
        scheduleFallbackTimerUS(static_cast<UInt32>(2000000u / (vsyncHz ? vsyncHz : 60u)));
    }

    void armFallbackVsync() {
        if (!vsyncFallbackTimer) return;
        if (fallbackRetryNeeded()) {
            scheduleFallbackTimerUS(stopPending ? 100000u : 20000u);
        }
        if (connected && vsyncWanted()) {
            scheduleFallbackTimerUS(static_cast<UInt32>(2000000u / (vsyncHz ? vsyncHz : 60u)));
        }
    }

    bool gpuWrote(const OriginalLegacySwapRequest *request) {
        if (fenceFor != request) {
            fenceFor = request;
            fenceTarget = 0;
            fenceSince = 0;
            fenceCaptured = false;
        }
        if (!&native_adreno_fences) {
            fenceFor = nullptr;
            return true;
        }
        uint32_t submitted = 0, retired = 0;
        const bool known = native_adreno_fences(&submitted, &retired);
        if (known && !fenceCaptured) {
            fenceTarget = submitted;
            fenceCaptured = true;
        }
        if (known && static_cast<int32_t>(retired - fenceTarget) >= 0) {
            fenceFor = nullptr;
            return true;
        }
        if (!fenceSince) fenceSince = mach_absolute_time();
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - fenceSince, &ns);
        if (fenceTimer) fenceTimer->setTimeoutUS(ns >= 250000000ull ? 8000 : 200);
        return false;
    }

    static void fenceTimerFired(OSObject *owner, IOTimerEventSource *) {
        auto *self = static_cast<ShengExternalDisplay *>(owner);
        self->transferred = false;
        self->kickSwapQueue();
    }

    static void latchTimerFired(OSObject *owner, IOTimerEventSource *) {
        static_cast<ShengExternalDisplay *>(owner)->checkLatchComplete();
    }

    static void sinkPowerTimerFired(OSObject *owner, IOTimerEventSource *) {
        static_cast<ShengExternalDisplay *>(owner)->retrySinkPowerOn();
    }

    void armSinkPowerRetry() {
        if (!sinkPowerOnNeeded || !connected || pmOff || stopPending) return;
        if (sinkPowerTimer) {
            sinkPowerTimer->setTimeoutMS(20);
        } else if (latchTimer && !latchArmed) {
            latchTimer->setTimeoutMS(20);
        } else if (vsyncFallbackTimer) {
            scheduleFallbackTimerUS(20000u);
        }
    }

    void retrySinkPowerOn() {
        if (stopPending) {
            if (stopPipe() && sinkPowerOnNeeded && connected && !pmOff) {
                if (ensureSinkPowerOn()) kickSwapQueue();
                else armSinkPowerRetry();
            }
            return;
        }
        if (!sinkPowerOnNeeded) return;
        if (!connected || pmOff) {
            sinkPowerOnNeeded = false;
            if (sinkPowerTimer) sinkPowerTimer->cancelTimeout();
            return;
        }
        if (ensureSinkPowerOn()) {
            kickSwapQueue();
        } else {
            armSinkPowerRetry();
        }
    }

    void armLatch(const OriginalLegacySwapRequest *request, int slot, uint32_t frame) {
        transferred = true;
        latchArmed = true;
        pendingSlot = slot;
        latchRequest = request;
        latchStart = mach_absolute_time();
        latchFrameCount = frame;
        __atomic_fetch_add(&gExtStats[8], 1u, __ATOMIC_RELAXED);
        latchTimer->setTimeoutUS(2000);
    }

    // All submission, PM and cancellation paths run on the display gate.
    // Only a confirmed latch may authorize family presentation reports.
    bool retireSwap(const OriginalLegacySwapRequest *request, bool shown) {
        if (!activateOnlyPendingSwap(request)) return false;
        fenceFor = nullptr;
        directRetryFor = nullptr;
        removeValidated(request);
        reportRequest = shown ? request : nullptr;
        IOMobileFramebufferLegacy::completeCurrentSwap();
        reportRequest = nullptr;
        if (shown) __atomic_fetch_add(&gExtStats[9], 1u, __ATOMIC_RELAXED);
        return true;
    }

    void failTransfer(const OriginalLegacySwapRequest *request) {
        const bool retired = retireSwap(request, false);
        transferred = false;
        if (retired) kickSwapQueue();
    }

    void retryDirect(const OriginalLegacySwapRequest *request, int stale = -1) {
        // A registry change can race the final submit. Release the stale
        // mapping only after both CTL_1 and the SMMU have let go.
        if (stale >= 0 && stale != shownSlot && stale != pendingSlot) {
            const unsigned slot = kExtSmmuSlotBase + static_cast<unsigned>(stale);
            if (native_ufs_dpu_map(slot, nullptr, 0)) retireDirectSlot(slot, directSlots[stale]);
        }
        if (directRetryFor != request) {
            directRetryFor = request;
            directRetries = 0;
        }
        if (fenceTimer && directRetries < 3u) {
            ++directRetries;
            fenceTimer->setTimeoutUS(2000);
        } else {
            failTransfer(request);
        }
    }

    void cancelTransfers() {
        if (fenceTimer) fenceTimer->cancelTimeout();
        if (latchTimer && !stopPending && (sinkPowerTimer || !sinkPowerOnNeeded)) latchTimer->cancelTimeout();
        fenceFor = nullptr;
        directRetryFor = nullptr;
        fenceCaptured = false;
        latchRequest = nullptr;
        transferred = true;
        for (unsigned n = 0; n < kValidatedCap; ++n) {
            const auto *req = pendingSwapRequest();
            if (!req || !retireSwap(req, false)) break;
        }
        clearValidated();
        transferred = false;
    }

    bool stopPipe() {
        stopPending = !sheng_dp_dpu_stop();
        if (stopPending) {
            if (latchTimer) latchTimer->setTimeoutMS(100);
            else if (vsyncFallbackTimer) scheduleFallbackTimerUS(100000u);
            else if (sinkPowerTimer) sinkPowerTimer->setTimeoutMS(100);
            return false;
        }
        releaseDirectSlots();
        return true;
    }

    bool startPipe(const ShengDpTiming &mode, uint64_t generation = 0) {
        if (stopPending || latchArmed) return false;
        const bool scratchReady = ensureScratch(mode.h_active, mode.v_active);
        if (sheng_dp_dpu_start_checked(&mode, scratchReady ? scratchIova : 0u,
                                       scratchReady ? scratchStride : mode.h_active * 4u, true,
                                       generation ? this : nullptr, generation)) return true;
        // SEND_VIDEO may have failed after enabling INTF_0.
        stopPending = sheng_dp_dpu_is_active();
        if (stopPending) {
            if (latchTimer) latchTimer->setTimeoutMS(100);
            else if (vsyncFallbackTimer) scheduleFallbackTimerUS(100000u);
            else if (sinkPowerTimer) sinkPowerTimer->setTimeoutMS(100);
        }
        return false;
    }

    void submitPowerBlank() {
        if (!blankNeeded || latchArmed || stopPending || !connected) return;
        if (latchTimer && dispClockReady() && sheng_dp_dpu_is_active()) {
            const uint32_t frame = sheng_dp_dpu_frame_count();
            if (sheng_dp_dpu_flip(scratchIova, scratchStride, activeWidth, activeHeight, true)) {
                blankNeeded = false;
                armLatch(nullptr, -1, frame);
                return;
            }
            // A start flush can still be pending before the first family swap.
            if (sheng_dp_dpu_flush_pending()) {
                latchTimer->setTimeoutUS(2000);
                return;
            }
        }
        blankNeeded = false;
        (void)sheng_dp_set_sink_power(false);
    }

    bool ensureSinkPowerOn() {
        if (!sinkPowerOnNeeded) return true;
        if (!connected || pmOff) {
            sinkPowerOnNeeded = false;
            sinkPowerRetryStamped = false;
            lastSinkPowerRetryAbs = 0;
            if (sinkPowerTimer && !stopPending) sinkPowerTimer->cancelTimeout();
            return false;
        }
        if (stopPending) return false;
        if (!dispClockReady()) return false;
        if (!sheng_dp_set_sink_power(true)) return false;
        sinkPowerOnNeeded = false;
        sinkPowerRetryStamped = false;
        lastSinkPowerRetryAbs = 0;
        if (sinkPowerTimer) sinkPowerTimer->cancelTimeout();
        return true;
    }

    void setPowerOnGate(bool on) {
        pmOff = !on;
        blankNeeded = !on && connected;
        // R10-B1: check disconnected state before touching any timer member.
        if (!connected) {
            sinkPowerOnNeeded = false;
            sinkPowerRetryStamped = false;
            lastSinkPowerRetryAbs = 0;
            return;
        }
        if (!on) {
            sinkPowerOnNeeded = false;
            sinkPowerRetryStamped = false;
            lastSinkPowerRetryAbs = 0;
            if (sinkPowerTimer && !stopPending) sinkPowerTimer->cancelTimeout();
            if (stopPending) return;
            submitPowerBlank();
            return;
        }
        if (stopPending) {
            sinkPowerOnNeeded = true;
            sinkPowerRetryStamped = true;
            lastSinkPowerRetryAbs = mach_absolute_time();
            return;
        }
        // R8-M1: defer & retry sink D3->D0 via dedicated sinkPowerTimer (with latch/fallback backup)
        // if clocks are transiently unavailable instead of dropping power-on.
        if (dispClockReady()) {
            sinkPowerOnNeeded = !sheng_dp_set_sink_power(true);
        } else {
            sinkPowerOnNeeded = true;
        }
        if (sinkPowerOnNeeded) {
            sinkPowerRetryStamped = true;
            lastSinkPowerRetryAbs = mach_absolute_time();
            armSinkPowerRetry();
        } else {
            sinkPowerRetryStamped = false;
            lastSinkPowerRetryAbs = 0;
            if (sinkPowerTimer) sinkPowerTimer->cancelTimeout();
        }
        armFallbackVsync();
        kickSwapQueue();
    }

    void checkLatchComplete() {
        if (stopPending) {
            if (stopPipe() && sinkPowerOnNeeded && connected && !pmOff) {
                if (ensureSinkPowerOn()) kickSwapQueue();
                else armSinkPowerRetry();
            }
            return;
        }
        if (!connected) return;
        if (!latchArmed) {
            if (blankNeeded) {
                submitPowerBlank();
                return;
            }
            if (sinkPowerOnNeeded) {
                if (ensureSinkPowerOn()) kickSwapQueue();
                else if (!pmOff) armSinkPowerRetry();
            }
            return;
        }
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - latchStart, &ns);
        const uint32_t curFc = sheng_dp_dpu_frame_count();
        if (curFc == latchFrameCount || sheng_dp_dpu_flush_pending() || !sheng_dp_dpu_is_active()) {
            // R13-m3: when latchTimer is the sole available retry timer (!sinkPowerTimer && !vsyncFallbackTimer)
            // and is already armed for a stalled latch/blank, service D0 recovery at ~20 ms cadence before
            // returning early while preserving latchArmed and scanout-slot ownership.
            if (sinkPowerOnNeeded && !pmOff && !sinkPowerTimer && !vsyncFallbackTimer) {
                const uint64_t now = mach_absolute_time();
                uint64_t sinceLastNs = 0;
                if (sinkPowerRetryStamped && now >= lastSinkPowerRetryAbs) {
                    absolutetime_to_nanoseconds(now - lastSinkPowerRetryAbs, &sinceLastNs);
                }
                if (!sinkPowerRetryStamped || sinceLastNs >= 20000000ull) {
                    sinkPowerRetryStamped = true;
                    lastSinkPowerRetryAbs = now;
                    (void)ensureSinkPowerOn();
                }
            }
            if (latchTimer) latchTimer->setTimeoutUS(ns >= 50000000ull ? 8000 : 1000);
            return;
        }
        if (latchTimer) latchTimer->cancelTimeout();
        shownSlot = pendingSlot; // -1 retires the old direct slot after a scratch or blank flip.
        pendingSlot = -1;
        latchArmed = false;
        const OriginalLegacySwapRequest *req = latchRequest;
        latchRequest = nullptr;
        if (req) (void)retireSwap(req, isValidated(req));
        transferred = false;
        if (blankNeeded) submitPowerBlank();
        else if (pmOff) (void)sheng_dp_set_sink_power(false);
        else {
            if (sinkPowerOnNeeded && !ensureSinkPowerOn()) {
                armSinkPowerRetry();
            }
            kickSwapQueue();
        }
    }

    bool dispClockReady(uint64_t generation) const {
        if (&sheng_system_sleeping && __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u) {
            return false;
        }
        // R11-m2: fast read-only check when shared clocks are already ready; when requesting an
        // ungate, always validate the hotplug/active generation under DP lock and publish a
        // strictly monotonic demand generation (never generation 0) via sheng_dp_request_ext_clock().
        if (&sheng_display_standby_ext_clock_ready && sheng_display_standby_ext_clock_ready()) {
            return true;
        }
        if (&sheng_dp_request_ext_clock) {
            return sheng_dp_request_ext_clock(const_cast<ShengExternalDisplay *>(this), generation);
        }
        if (&sheng_display_standby_mmio_ready) {
            return sheng_display_standby_mmio_ready();
        }
        return true;
    }

    bool dispClockReady() const {
        return dispClockReady(connected ? connectedGeneration : 0u);
    }

    void kickOnce() {
        if (!logicalPM || !connected || transferred || latchArmed || pmOff || stopPending) return;
        const OriginalLegacySwapRequest *request = pendingSwapRequest();
        if (!request) return;
        // A queue kick can beat the timer. Leave no outstanding retry when
        // this attempt succeeds or exhausts its budget.
        if ((directRetryFor || flushWaitFor == request) && fenceTimer) fenceTimer->cancelTimeout();
        // A cache miss can mean revocation or a previous plug generation.
        // Only the family's validation path can authorize a submission.
        if (!isValidated(request)) {
            failTransfer(request);
            return;
        }
        if (!latchTimer || !dispClockReady() || !sheng_dp_dpu_is_active()) {
            failTransfer(request);
            return;
        }
        if (sinkPowerOnNeeded && !ensureSinkPowerOn()) {
            armSinkPowerRetry();
            // R12-m3: when borrowing latchTimer for D0 retries (!sinkPowerTimer), defer submission
            // and keep the validated request queued so armLatch() cannot overwrite the borrowed D0
            // retry timer under a concurrent latch stall; D0 recovery already calls kickSwapQueue().
            if (!sinkPowerTimer) return;
        }

        if (sheng_dp_dpu_flush_pending()) {
            if (!fenceTimer) { failTransfer(request); return; }
            flushWaitFor = request;
            fenceTimer->setTimeoutUS(2000);
            return;
        }
        if (flushWaitFor == request) flushWaitFor = nullptr;

        auto bytes = reinterpret_cast<const unsigned char *>(request);
        OSObject *surface = nullptr;
        memcpy(&surface, bytes + kRequestSurfaces, sizeof(surface));

        if (!surface) {
            uint32_t masks[3] = {};
            memcpy(masks, bytes + kRequestMasks, sizeof(masks));
            transferred = true;
            if (native_legacy_blank_state(masks[0], masks[1], masks[2]) &&
                ensureScratch(activeWidth, activeHeight)) {
                const uint32_t frame = sheng_dp_dpu_frame_count();
                if (sheng_dp_dpu_flip(scratchIova, scratchStride, activeWidth, activeHeight, true)) {
                    armLatch(request, -1, frame);
                    return;
                }
            }
            failTransfer(request);
            return;
        }

        if (!gpuWrote(request)) {
            if (!fenceTimer) { failTransfer(request); return; }
            transferred = true;
            return;
        }

        IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
        if (!memory || !memory->metaCast("IOMemoryDescriptor")) { failTransfer(request); return; }

        const uint32_t fmt = native_legacy_surface_format(surface);
        const uint32_t planes = native_legacy_surface_planes(surface);
        const uint64_t srcStride = extSurfaceStride(surface);
        const uint64_t allocBytes = native_legacy_surface_allocation(surface);
        const bool isHalf = extIsHalf(fmt, planes);

        if ((!isHalf && !extIsBgra(fmt, planes)) ||
            native_legacy_surface_width(surface) < activeWidth || native_legacy_surface_height(surface) < activeHeight ||
            !native_legacy_surface_bounds_bpp(activeWidth, activeHeight, isHalf ? 8u : 4u,
                                              srcStride, allocBytes, memory->getLength())) {
            failTransfer(request);
            return;
        }

        if (extIsBgra(fmt, planes) && srcStride <= 0xffffu) {
            const int slotIdx = mapDirectSlot(surface, memory);
            if (slotIdx == kInvalidDirect) {
                failTransfer(request);
                return;
            }
            if (slotIdx == kRetryDirect) {
                retryDirect(request);
                return;
            }
            if (slotIdx >= 0) {
                const DirectSlot &ds = directSlots[slotIdx];
                const ShengDpUbwc *u = ds.ubwc.active ? &ds.ubwc : nullptr;
                const uint32_t effStride = u ? u->pixel_pitch : static_cast<uint32_t>(srcStride);
                const uint32_t fcBefore = sheng_dp_dpu_frame_count();
                if (!backingMatches(ds)) {
                    retryDirect(request, slotIdx);
                    return;
                }
                if (sheng_dp_dpu_flip_ubwc_checked(ds.iova, effStride, activeWidth, activeHeight, u,
                                                   ds.anchorPhysical, ds.compMemory)) {
                    armLatch(request, slotIdx, fcBefore);
                } else if (!backingMatches(ds)) {
                    retryDirect(request, slotIdx);
                } else {
                    failTransfer(request);
                }
                return;
            }
        }

        // Never interpret a compressed backing as linear when direct mapping failed.
        if (memory->prepare() != kIOReturnSuccess) { failTransfer(request); return; }
        IOByteCount segLen = 0;
        const auto anchor = memory->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
        const bool linear = anchor && segLen &&
            native_dpu_ubwc_companion_matches_layout(anchor, nullptr, false, 0, 0, 0, 0);
        memory->complete();
        if (!linear) {
            failTransfer(request);
            return;
        }
        // Scratch slot 7 fallback (RGhA half-float conversion or direct slot unavailable)
        if (ensureScratch(activeWidth, activeHeight)) {
            IOMemoryMap *view = memory->map(kIOMapAnywhere | kIOMapReadOnly | kIOMapCopybackCache);
            if (view && view->getVirtualAddress() && view->getLength() >= allocBytes) {
                flush_dcache64(static_cast<addr64_t>(view->getVirtualAddress()),
                               static_cast<unsigned>(view->getLength()), 0);
                void *dst = scratchBuf->getBytesNoCopy();
                bool ok = false;
                if (isHalf) {
                    ok = extConvertHalfToBgra(dst, scratchBytes, scratchStride,
                                              reinterpret_cast<const void *>(view->getVirtualAddress()),
                                              view->getLength(), srcStride, activeWidth, activeHeight);
                } else {
                    const uint32_t rowBytes = activeWidth * 4u;
                    if (srcStride >= rowBytes && scratchStride >= rowBytes &&
                        srcStride * activeHeight <= view->getLength()) {
                        for (uint32_t y = 0; y < activeHeight; ++y) {
                            memcpy(static_cast<uint8_t *>(dst) + y * scratchStride,
                                   reinterpret_cast<const uint8_t *>(view->getVirtualAddress()) + y * srcStride,
                                   rowBytes);
                        }
                        ok = true;
                    }
                }
                if (ok) {
                    extCleanDcachePoC(reinterpret_cast<uintptr_t>(dst), scratchBytes);
                    const uint32_t frame = sheng_dp_dpu_frame_count();
                    if (sheng_dp_dpu_flip(scratchIova, scratchStride, activeWidth, activeHeight, false)) {
                        armLatch(request, -1, frame);
                        OSSafeReleaseNULL(view);
                        return;
                    }
                }
            }
            OSSafeReleaseNULL(view);
        }
        failTransfer(request);
    }

    static void dpHotplugCallback(bool plug, void *ctx, uint64_t generation) {
        auto *self = static_cast<ShengExternalDisplay *>(ctx);
        // A stop may race gate acquisition. Never block unconditionally
        // behind a gate owner that is draining this registration.
        // Disconnect must still run if a newer cable event bumped generation
        // while the gate was briefly contended; only unregistration cancels it.
        while (plug ? sheng_dp_hotplug_current(ctx, generation) : sheng_dp_hotplug_owner(ctx)) {
            const auto rc = self->hotplugGate->attemptAction(
                [](OSObject *owner, void *a0, void *a1, void *, void *) -> IOReturn {
                    auto *display = static_cast<ShengExternalDisplay *>(owner);
                    const uint64_t token = *static_cast<uint64_t *>(a1);
                    const bool isPlug = (a0 != nullptr);
                    if (isPlug ? sheng_dp_hotplug_current(display, token) : sheng_dp_hotplug_owner(display))
                        display->handleHotplugOnGate(isPlug, token);
                    return kIOReturnSuccess;
                }, plug ? self : nullptr, &generation);
            if (rc != kIOReturnCannotLock) break;
            IOSleep(1);
        }
    }

    void announcePowered(bool on = true) {
        const uint32_t v = on ? 1u : 0u;
        OriginalLegacyStateRequest req = {0, v, 0, v, 1, {}};
        applyStateRequest(&req, false);
    }

    void handleHotplugOnGate(bool plug, uint64_t generation) {
        __atomic_fetch_add(&gExtStats[11], 1u, __ATOMIC_RELAXED);
        if (plug) {
            if (connected || (stopPending && !stopPipe())) return;
            if (!dispClockReady(generation)) {
                IOLog("sheng ext: skip plug while display clocks sleeping\n");
                return;
            }
            const unsigned selected = selectPlugMode();
            if (!publishEdidProperties(selected)) {
                IOLog("sheng ext: EDID properties failed\n");
                return;
            }
            const auto &mode = modes[selected];
            if (!sheng_dp_hotplug_current(this, generation)) return;
            if (!startPipe(mode, generation)) {
                IOLog("sheng ext: DPU start failed %ux%u@%u\n", mode.h_active, mode.v_active, mode.refresh_hz);
                return;
            }
            if (!sheng_dp_hotplug_current(this, generation)) {
                (void)stopPipe();
                return;
            }
            // Power notification can withdraw this delivery synchronously.
            // Keep the previous public timing until the callback returns.
            announcePowered(true);
            if (!publishActiveMode(selected, generation, false)) {
                announcePowered(false);
                (void)stopPipe();
                return;
            }
            connectedGeneration = generation;
            connected = true;
            __atomic_store_n(&native_external_display_active, 1u, __ATOMIC_RELEASE);
            gExtStats[0] = 1;
            native_legacy_hotplug_notify(this, 1);
            IOLog("sheng ext: plug %ux%u@%u modes=%u tid=%u\n",
                  activeWidth, activeHeight, vsyncHz, modeCount, activeTimingID);
            armFallbackVsync();
        } else {
            disconnectOnGate();
        }
    }

    void disconnectOnGate() {
        const bool notify = connected;
        connected = false;
        __atomic_store_n(&native_external_display_active, 0u, __ATOMIC_RELEASE);
        gExtStats[0] = 0;
        cancelFallbackTimer();
        if (sinkPowerTimer) sinkPowerTimer->cancelTimeout();
        blankNeeded = false;
        sinkPowerOnNeeded = false;
        sinkPowerRetryStamped = false;
        lastSinkPowerRetryAbs = 0;
        cancelTransfers();
        (void)stopPipe();
        // The worker can deliver an unplug after a mode change has already
        // observed the withdrawn generation and disconnected this display.
        if (notify) {
            IOLog("sheng ext: unplug\n");
            announcePowered(false);
            native_legacy_hotplug_notify(this, 0);
        }
    }

    void publishBaselineLimits() {
        OSDictionary *layers = OSDictionary::withCapacity(1);
        if (layers && putNumber(layers, "MaxNumLayers", 1)) setProperty("IOMFBNumLayers", layers);
        OSSafeReleaseNULL(layers);

        OSDictionary *transport = OSDictionary::withCapacity(2);
        OSDictionary *source = OSDictionary::withCapacity(6);
        OSDictionary *scaling = OSDictionary::withCapacity(2);
        if (transport && putString(transport, "Upstream", "DisplayPort") && putString(transport, "Downstream", "DisplayPort")) {
            setProperty("Transport", transport);
        }
        if (source &&
            putNumber(source, "MaxSrcBufferWidth", 16384) &&
            putNumber(source, "MaxSrcBufferHeight", 16384) &&
            putNumber(source, "MaxSrcRectWidth", 8192) &&
            putNumber(source, "MaxSrcRectTotal", 0) &&
            putNumber(source, "IOMFBMaxCompressedSizeInBytes", 0)) {
            setProperty("IOMFBMaxSrcPixels", source);
        }
        if (scaling && putNumber(scaling, "RGBLayer_MinScaleFraction", 1) && putNumber(scaling, "RGBLayer_MaxScale", 1)) {
            setProperty("IOMFBScalingLimits", scaling);
        }
        setProperty("SupportRelbufInfoCb", 1ULL, 32);
        OSSafeReleaseNULL(transport);
        OSSafeReleaseNULL(source);
        OSSafeReleaseNULL(scaling);
    }

    void shutdownDisplay() {
        if (!pageList) return;
        // R10-B1 / R11-m1: drain external callbacks and PM callbacks outside the work-loop gate first,
        // then clear logicalPM/connected and detach/null every timer member under the work-loop gate
        // before removing and releasing saved local references outside the gate.
        sheng_dp_set_hotplug_cb(nullptr, this);
        if (&sheng_ext_vblank_register) sheng_ext_vblank_register(nullptr, this);
        if (logicalPM) PMstop();
        if (IOWorkLoop *loop = getWorkLoop()) {
            struct DetachedTimers {
                IOTimerEventSource *vblank;
                IOTimerEventSource *vsyncFallback;
                IOTimerEventSource *fence;
                IOTimerEventSource *latch;
                IOTimerEventSource *sinkPower;
            } detached = {};
            loop->runAction([](OSObject *owner, void *arg, void *, void *, void *) -> IOReturn {
                auto *self = static_cast<ShengExternalDisplay *>(owner);
                auto *d = static_cast<DetachedTimers *>(arg);
                self->logicalPM = false;
                self->connected = false;
                self->blankNeeded = false;
                self->sinkPowerOnNeeded = false;
                self->fallbackTimerArmed = false;
                self->fallbackTimerDeadlineAbs = 0;
                self->sinkPowerRetryStamped = false;
                self->lastSinkPowerRetryAbs = 0;
                self->cancelTransfers();
                if (self->vblankTimer) { self->vblankTimer->cancelTimeout(); d->vblank = self->vblankTimer; self->vblankTimer = nullptr; }
                if (self->vsyncFallbackTimer) { self->vsyncFallbackTimer->cancelTimeout(); d->vsyncFallback = self->vsyncFallbackTimer; self->vsyncFallbackTimer = nullptr; }
                if (self->fenceTimer) { self->fenceTimer->cancelTimeout(); d->fence = self->fenceTimer; self->fenceTimer = nullptr; }
                if (self->latchTimer) { self->latchTimer->cancelTimeout(); d->latch = self->latchTimer; self->latchTimer = nullptr; }
                if (self->sinkPowerTimer) { self->sinkPowerTimer->cancelTimeout(); d->sinkPower = self->sinkPowerTimer; self->sinkPowerTimer = nullptr; }
                return kIOReturnSuccess;
            }, this, &detached);
            if (hotplugGate) { loop->removeEventSource(hotplugGate); OSSafeReleaseNULL(hotplugGate); }
            if (detached.vblank) { loop->removeEventSource(detached.vblank); OSSafeReleaseNULL(detached.vblank); }
            if (detached.vsyncFallback) { loop->removeEventSource(detached.vsyncFallback); OSSafeReleaseNULL(detached.vsyncFallback); }
            if (detached.fence) { loop->removeEventSource(detached.fence); OSSafeReleaseNULL(detached.fence); }
            if (detached.latch) { loop->removeEventSource(detached.latch); OSSafeReleaseNULL(detached.latch); }
            if (detached.sinkPower) { loop->removeEventSource(detached.sinkPower); OSSafeReleaseNULL(detached.sinkPower); }
        } else {
            logicalPM = false;
        }
        __atomic_store_n(&native_external_display_active, 0u, __ATOMIC_RELEASE);
        gExtStats[0] = 0;
        retireMappings();
    }

public:
    // The single DP worker calls this outside its lock, including after unplug.
    static void recoverScanout() {
        if (__atomic_load_n(&poolState, __ATOMIC_ACQUIRE) != PoolRetiring || !sheng_dp_dpu_stop()) return;
        releaseSlots(retiredSlots);
        releaseScratch(retiredScratch, retiredIova);
        __atomic_store_n(&poolState, PoolFree, __ATOMIC_RELEASE);
    }

    void free() override {
        shutdownDisplay();
        OSSafeReleaseNULL(childDisplay);
        IOMobileFramebufferLegacy::free();
    }

    void stop(IOService *provider) override {
        shutdownDisplay();
        IOMobileFramebufferLegacy::stop(provider);
    }

    bool startHardware() override {
        // Real Apple Silicon Macs report 0 (no color remap) so mirroring uses Metal GPU cloning.
        colorRemapMode = 0;
        stopPending = pmOff = blankNeeded = sinkPowerOnNeeded = transferred = false;
        fallbackTimerArmed = false;
        fallbackTimerDeadlineAbs = 0;
        sinkPowerRetryStamped = false;
        lastSinkPowerRetryAbs = 0;
        directRetryFor = nullptr;
        reportRequest = nullptr;
        validationSequence = 0;
        clearValidated();
        activeWidth = 1920;
        activeHeight = 1080;
        vsyncHz = 60;
        activeTimingID = static_cast<uint32_t>(kExtTimingBase);
        nanoseconds_to_absolutetime(1000000000ull / 60u, &vsyncInterval);
        shownSlot = -1;
        pendingSlot = -1;
        latchArmed = false;
        latchRequest = nullptr;

        installBootDimensions(activeWidth, activeHeight);
        if (!installDefaultSurface(activeWidth, activeHeight)) {
            IOLog("sheng ext: default surface failed\n");
            return false;
        }

        uint8_t u[16];
        makeExternalUuid(u);
        char uuidStr[37];
        snprintf(uuidStr, sizeof(uuidStr),
                 "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X",
                 u[0], u[1], u[2], u[3], u[4], u[5], u[6], u[7],
                 u[8], u[9], u[10], u[11], u[12], u[13], u[14], u[15]);
        setProperty("IOMFBUUID", uuidStr);
        setProperty("external", kOSBooleanTrue);
        publishBaselineLimits();

        // Start unplugged until DP link training completes and triggers hotplug_notify(1).
        native_legacy_hotplug_notify(this, 0);
        return true;
    }

    bool start(IOService *provider) override {
        if (!IOMobileFramebufferLegacy::start(provider)) return false;

        IOWorkLoop *workLoop = getWorkLoop();
        if (!workLoop || !claimMappings()) {
            IOMobileFramebufferLegacy::stop(provider);
            return false;
        }
        hotplugGate = IOCommandGate::commandGate(this);
        if (!hotplugGate || workLoop->addEventSource(hotplugGate) != kIOReturnSuccess) {
            OSSafeReleaseNULL(hotplugGate);
            retireMappings();
            IOMobileFramebufferLegacy::stop(provider);
            return false;
        }

        // R10-B1 / R8-M1: register timers via local pointers before exposing PM/vblank/hotplug
        // callbacks so no callback can see an unregistered timer, and require at least one usable
        // retry timer (sinkPowerTimer, latchTimer, or vsyncFallbackTimer) before accepting startup.
        auto addTimer = [&](IOTimerEventSource::Action action) -> IOTimerEventSource * {
            IOTimerEventSource *t = IOTimerEventSource::timerEventSource(this, action);
            if (t && workLoop->addEventSource(t) != kIOReturnSuccess) OSSafeReleaseNULL(t);
            return t;
        };
        vblankTimer = addTimer(&ShengExternalDisplay::vblankTimerFired);
        vsyncFallbackTimer = addTimer(&ShengExternalDisplay::fallbackVsyncFired);
        fenceTimer = addTimer(&ShengExternalDisplay::fenceTimerFired);
        latchTimer = addTimer(&ShengExternalDisplay::latchTimerFired);
        sinkPowerTimer = addTimer(&ShengExternalDisplay::sinkPowerTimerFired);
        if (!sinkPowerTimer && !latchTimer && !vsyncFallbackTimer) {
            shutdownDisplay();
            IOMobileFramebufferLegacy::stop(provider);
            return false;
        }

        announcePowered(true);

        bzero(pmStates, sizeof(pmStates));
        pmStates[0].version = pmStates[1].version = 1;
        pmStates[1].capabilityFlags = kIOPMDeviceUsable;
        PMinit();
        logicalPM = initialized;
        if (logicalPM) {
            provider->joinPMtree(this);
            if (registerPowerDriver(this, pmStates, 2) == kIOReturnSuccess) {
                changePowerStateToPriv(1);
            }
        }

        if (&sheng_ext_vblank_register) {
            sheng_ext_vblank_register(&ShengExternalDisplay::extVblankIsr, this);
        }
        sheng_dp_set_hotplug_cb(&ShengExternalDisplay::dpHotplugCallback, this);

        IOLog("sheng ext: started pm=%u\n", logicalPM ? 1u : 0u);
        return true;
    }

    void registerService(IOOptionBits options = 0) override {
        IOService::registerService(options);
    }

    bool isMainDisplay() override { return false; }

#if defined(NATIVE_LEGACY_PROTECTION_BITS) && NATIVE_LEGACY_PROTECTION_BITS
    // Match GopFramebuffer#18: advertise no hardware DCP content protection on external DP.
    uint64_t protectionBits() override { return 0; }
#endif

    bool getRefreshAttributes(uint64_t *words, bool fixed) override {
        if (!IOMobileFramebufferLegacy::getRefreshAttributes(words, fixed) || !words) return false;
        const uint32_t hz = vsyncHz ? vsyncHz : 60u;
        const uint64_t interval = (1ull << 32) / hz;
        uint64_t machTime = 0;
        nanoseconds_to_absolutetime((interval * 1000000000ull) >> 32, &machTime);
        words[0] = interval;
        words[1] = machTime;
        if (fixed) {
            words[2] = interval;
            words[3] = machTime;
        }
        return true;
    }

    IOReturn setPowerState(unsigned long ordinal, IOService *device) override {
        if (!logicalPM) return IOMobileFramebufferLegacy::setPowerState(ordinal, device);
        if (ordinal > 1) return kIOReturnUnsupported;
        if (IOWorkLoop *loop = getWorkLoop()) {
            loop->runAction([](OSObject *owner, void *arg, void *, void *, void *) -> IOReturn {
                static_cast<ShengExternalDisplay *>(owner)->setPowerOnGate(arg != nullptr);
                return kIOReturnSuccess;
            }, this, ordinal ? this : nullptr);
        }
        return IOMobileFramebufferLegacy::setPowerState(ordinal, device);
    }

#if defined(NATIVE_LEGACY_DIGITAL_MODE_BLOCK) && NATIVE_LEGACY_DIGITAL_MODE_BLOCK
    IOReturn getDigitalModeBlock(task_t, uint32_t block, uint32_t offset,
                                 const uint64_t *, uint32_t parameterCount,
                                 uint8_t *output, size_t length) const override {
        if (block != 65) return kIOReturnUnsupported;
        if (offset != 0 || parameterCount != 0 || !output || length != 44) return kIOReturnBadArgument;
        const uint32_t timingId = static_cast<uint32_t>(kExtTimingBase + activeModeIdx);
        const uint32_t mode[11] = {0, static_cast<uint32_t>(kExtColorID), timingId};
        memcpy(output, mode, sizeof(mode));
        return kIOReturnSuccess;
    }
#endif

    IOReturn setDigitalOutMode(uint32_t colorID, uint32_t timingID) override {
        if (!connected || stopPending) return kIOReturnNotReady;
        const uint64_t generation = connectedGeneration;
        if (colorID != kExtColorID) return kIOReturnBadArgument;
        if (timingID < kExtTimingBase || timingID >= kExtTimingBase + modeCount) return kIOReturnBadArgument;
        const unsigned idx = timingID - static_cast<uint32_t>(kExtTimingBase);
        const ShengDpTiming &m = modes[idx];
        const bool timingChanged = (idx != activeModeIdx) || (m.h_active != activeWidth) ||
                                   (m.v_active != activeHeight) || (m.refresh_hz != vsyncHz) ||
                                   (m.pixel_clock_khz != activeMode.pixel_clock_khz);

        const bool restart = timingChanged || !sheng_dp_dpu_is_active();
        if (restart) {
            if (!dispClockReady(generation)) return kIOReturnNotReady;
            cancelTransfers();
            if (!stopPipe() || !startPipe(m)) return kIOReturnNotReady;
        }
        if (!publishActiveMode(idx, generation, restart)) {
            disconnectOnGate();
            return kIOReturnNotReady;
        }
        if (restart) {
            if (sinkPowerOnNeeded && !ensureSinkPowerOn()) armSinkPowerRetry();
            armFallbackVsync();
            IOLog("sheng ext: mode %ux%u@%u tid=%u\n", activeWidth, activeHeight, vsyncHz, activeTimingID);
        }
        return kIOReturnSuccess;
    }

    void publishTimingProperties() {
        installBootDimensions(activeWidth, activeHeight);
        setProperty("DisplayWidth", activeWidth, 32);
        setProperty("DisplayHeight", activeHeight, 32);
        setProperty("DPTimingModeId", activeTimingID, 32);
        native_legacy_set_refresh_properties(this);
    }

    bool publishActiveMode(unsigned idx, uint64_t generation, bool announceRestart) {
        if (!sheng_dp_hotplug_current(this, generation)) return false;
        // The new EDID may already have replaced modes[]. Save the actual
        // public timing, including the boot dimensions before the first plug.
        const ShengDpTiming previous = activeMode;
        const unsigned previousIdx = activeModeIdx;
        const uint32_t previousID = activeTimingID, width = activeWidth, height = activeHeight, hz = vsyncHz;
        const uint64_t interval = vsyncInterval;
        const ShengDpTiming &m = modes[idx];
        activeModeIdx  = idx;
        activeMode     = m;
        activeTimingID = static_cast<uint32_t>(kExtTimingBase + idx);
        activeWidth    = m.h_active;
        activeHeight   = m.v_active;
        vsyncHz        = m.refresh_hz ? m.refresh_hz : 60u;
        nanoseconds_to_absolutetime(1000000000ull / vsyncHz, &vsyncInterval);

        publishTimingProperties();
        if (announceRestart && sheng_dp_hotplug_current(this, generation)) announcePowered(true);
        // Only a plug or restart begins a new resume interval. Check the
        // generation under the DP lock that commits the published timing.
        const bool current = !connected || announceRestart
            ? sheng_dp_commit_resume_mode(this, generation)
            : sheng_dp_hotplug_current(this, generation);
        if (!current) {
            activeMode = previous;
            activeModeIdx = previousIdx;
            activeTimingID = previousID;
            activeWidth = width;
            activeHeight = height;
            vsyncHz = hz;
            vsyncInterval = interval;
            publishTimingProperties();
            return false;
        }

        gExtStats[1] = activeWidth;
        gExtStats[2] = activeHeight;
        gExtStats[3] = vsyncHz;
        gExtStats[4] = activeTimingID;
        return true;
    }

    bool validateSwap(const OriginalLegacySwapRequest *request) override {
        IOWorkLoop *loop = getWorkLoop();
        if (!loop) return false;
        if (loop->inGate()) return validateSwapOnGate(request);
        return loop->runAction([](OSObject *owner, void *arg, void *, void *, void *) -> IOReturn {
            auto *self = static_cast<ShengExternalDisplay *>(owner);
            const auto *req = *static_cast<const OriginalLegacySwapRequest **>(arg);
            return self->validateSwapOnGate(req) ? kIOReturnSuccess : kIOReturnNotReady;
        }, this, &request) == kIOReturnSuccess;
    }

    bool validateSwapOnGate(const OriginalLegacySwapRequest *request) {
        auto bytes = reinterpret_cast<const unsigned char *>(request);
        auto word = [&](unsigned off) {
            uint32_t v = 0;
            memcpy(&v, bytes + off, 4);
            return v;
        };
        unsigned reason = 1;
        bool accepted = false;

        if (logicalPM && connected && request) {
            reason = 2;
            OSObject *surfaces[4] = {};
            memcpy(surfaces, bytes + kRequestSurfaces, sizeof(surfaces));
            OSObject *surface = surfaces[0];
            uint32_t width = 0, height = 0;
            getDisplayDimensions(&width, &height);

            if (surface && surface->metaCast("IOSurface") &&
                !surfaces[1] && !surfaces[2] && !surfaces[3] &&
                native_legacy_single_layer_state(word(kRequestMasks), word(kRequestMasks + 4), word(kRequestMasks + 8))) {
                reason = 3;
                bool rectsOk = true;
                const unsigned rectOffsets[2] = {kRequestRect0, kRequestRect1};
                for (unsigned off : rectOffsets) {
                    uint32_t rect[4] = {};
                    memcpy(rect, bytes + off, sizeof(rect));
                    rectsOk = rectsOk && rect[0] == 0 && rect[1] == 0 && rect[2] == width && rect[3] == height;
                }
                bool optsOk = true;
                for (unsigned off = kRequestOptions; off <= kRequestOptions + 8; off += 4) {
                    optsOk = optsOk && word(off) == 0;
                }
                if (width && height && rectsOk && optsOk &&
                    word(kRequestDims) == width && word(kRequestDims + 4) == height) {
                    reason = 4;
                    IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
                    const uint32_t fmt = native_legacy_surface_format(surface);
                    const uint32_t planes = native_legacy_surface_planes(surface);
                    const uint64_t stride = extSurfaceStride(surface);
                    const uint32_t bpp = extIsHalf(fmt, planes) ? 8u : 4u;
                    if (native_legacy_surface_width(surface) >= width &&
                        native_legacy_surface_height(surface) >= height &&
                        (extIsBgra(fmt, planes) || extIsHalf(fmt, planes)) &&
                        memory && memory->metaCast("IOMemoryDescriptor") &&
                        native_legacy_surface_bounds_bpp(width, height, bpp, stride,
                                                         native_legacy_surface_allocation(surface),
                                                         memory->getLength())) {
                        reason = 0;
                        accepted = true;
                    }
                }
            } else if (!surface) {
                bool optsOk = true;
                for (unsigned off = kRequestOptions; off <= kRequestOptions + 8; off += 4) {
                    optsOk = optsOk && word(off) == 0;
                }
                const uint32_t bm0 = word(kRequestMasks);
                const uint32_t bm1 = word(kRequestMasks + 4);
                const uint32_t bm2 = word(kRequestMasks + 8);
                if (!surfaces[1] && !surfaces[2] && !surfaces[3] && width && height && optsOk &&
                    word(kRequestDims) == width && word(kRequestDims + 4) == height &&
                    (native_legacy_blank_state(bm0, bm1, bm2) ||
                     extBackgroundOnlyState(bm0, bm1, bm2))) {
                    reason = 0;
                    accepted = true;
                }
            }
        }

        if (!accepted) {
            removeValidated(request);
        } else if (!addValidated(request)) {
            accepted = false;
            reason = 5; // validation cache full
        }
        if (accepted) {
            __atomic_fetch_add(&gExtStats[5], 1u, __ATOMIC_RELAXED);
        } else {
            __atomic_fetch_add(&gExtStats[6], 1u, __ATOMIC_RELAXED);
            gExtStats[7] = reason;
        }
        return accepted;
    }

    void kickSwapQueue() override {
        armFallbackVsync();
        if (kicking) { rekick = true; return; }
        kicking = true;
        do {
            rekick = false;
            kickOnce();
        } while (rekick && !transferred);
        kicking = false;
    }

#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS && \
    defined(NATIVE_LEGACY_CLEAR_SWAP_QUEUE) && NATIVE_LEGACY_CLEAR_SWAP_QUEUE
    // The family may query slot 470 while a swap is still in flight.
    bool are_timings_enabled() const override {
        return false;
    }

    void clear_up_swap_queue_gated() override {
        if (fenceTimer) fenceTimer->cancelTimeout();
        // Cancel the family request only. CTL_1 still owns both slots until
        // the armed flip latches or the pipe stops, even across repeated clears.
        if (latchTimer && !latchArmed && !blankNeeded && !stopPending && !sinkPowerOnNeeded) latchTimer->cancelTimeout();
        fenceFor = nullptr;
        directRetryFor = nullptr;
        fenceTarget = 0;
        fenceSince = 0;
        fenceCaptured = false;
        latchRequest = nullptr;
        clearValidated();
        transferred = false;
        IOMobileFramebufferLegacy::clear_up_swap_queue_gated();
    }
#endif

    IOReturn collectCompletionReports(uint32_t swapID, void *, uint32_t *, uint32_t) override {
        auto self = reinterpret_cast<unsigned char *>(this);
        const auto *swap = reinterpret_cast<const unsigned char *>(familyCurrentSwap());
        if (!swap || swap != reinterpret_cast<const unsigned char *>(reportRequest)) return kIOReturnUnsupported;
        uint32_t dropped = 0;
        memcpy(&dropped, swap + kRequestDropReasons, 4);
        if (dropped) return kIOReturnUnsupported;
        const uint64_t nowTs = mach_absolute_time();
        const uint64_t shownTs = (hwVblankAbs && hwVblankAbs <= nowTs && nowTs - hwVblankAbs < vsyncInterval * 2ULL)
                                     ? hwVblankAbs : nowTs;
        memcpy(self + kLegacySwapInfoTime, &shownTs, sizeof(shownTs));
        if (swapID) {
            (void)native_legacy_relbufinfo_notify_dispatch(this, swapID, shownTs, shownTs);
        }
        SwapInfo &info = swapInfo[swapInfoWrite];
        info = {};
        info.swapID = swapID;
        memcpy(&info.words[0], self + kLegacySwapInfoTime, 8);
        memcpy(&info.words[2], swap + kRequestSwapInfoA, 8);
        uint32_t second = 0;
        memcpy(&second, swap + kRequestSwapInfoB, 4);
        info.words[3] = second;
        uint16_t held = 0;
        memcpy(&held, self + kLegacySwapInfoHeld, 2);
        if (held) {
            const unsigned next = (swapInfoWrite + 1u) % kSwapInfoRing;
            if (next == swapInfoRead) swapInfoRead = (swapInfoRead + 1u) % kSwapInfoRing;
            swapInfoWrite = next;
            return kIOReturnSuccess;
        }
        for (; swapInfoRead != swapInfoWrite; swapInfoRead = (swapInfoRead + 1) % kSwapInfoRing) {
            native_legacy_swap_info_dispatch(this, &swapInfo[swapInfoRead]);
        }
        native_legacy_swap_info_dispatch(this, &info);
        return kIOReturnSuccess;
    }

    IOReturn doSwapInfoNotify(void *request, const void *blob) override {
        auto r = static_cast<unsigned char *>(request);
        auto info = static_cast<const SwapInfo *>(blob);
        uint32_t mask = 0;
        memcpy(&mask, r + kNotifyMask, 4);
        uint64_t last = 0;
        memcpy(&last, r + kNotifyLastTime, 8);
        io_user_reference_t args[12] = {mask, info->swapID};
        unsigned count = 2;
        for (unsigned word = 0; word < 5u; ++word) {
            if (!((mask >> word) & 1u)) continue;
            const uint64_t value = (word == 1u)
                ? ((last && info->words[0] >= last) ? (info->words[0] - last) : 0ull)
                : info->words[word];
            const unsigned need = (mask >> 31) ? 2u : 1u;
            if (count + need > 12u) continue;
            if (need == 2u) {
                args[count++] = static_cast<uint32_t>(value);
                args[count++] = value >> 32;
            } else {
                args[count++] = value;
            }
        }
        if (info->words[0]) memcpy(r + kNotifyLastTime, &info->words[0], 8);
        return shengExtSendAsyncResult(reinterpret_cast<io_user_reference_t *>(r + kNotifyAsyncReference),
                                       kIOReturnSuccess, args, count, kIOUserNotifyOptionCanDrop);
    }

    IOReturn setNotifyTagMaskGated(uint32_t type, void *request, uint32_t mask) override {
        if (type != 3u) return kIOReturnBadArgument;
        memcpy(static_cast<unsigned char *>(request) + kNotifyMask, &mask, 4);
        return kIOReturnSuccess;
    }

    IOReturn getDotPitch(uint32_t *pitch) override {
        if (!pitch) return kIOReturnBadArgument;
        uint8_t wCm = 0, hCm = 0;
        sheng_dp_get_identity(nullptr, nullptr, &wCm, &hCm, nullptr);
        if (wCm && activeWidth) {
            *pitch = static_cast<uint32_t>((static_cast<uint64_t>(activeWidth) * 254ull + (wCm * 50ull)) / (wCm * 100ull));
            return kIOReturnSuccess;
        }
        *pitch = 96;
        return kIOReturnSuccess;
    }

    IOReturn supportedFrameInfo(uint32_t, uint32_t *count, char *key, uint32_t *mask) override {
        if (!count || !key || !mask) return kIOReturnBadArgument;
        *count = 0;
        *mask = 0;
        bzero(key, 64);
        return kIOReturnUnsupported;
    }

    IOReturn newUserClient(task_t task, void *security, UInt32 type, IOUserClient **client) override {
        return IOMobileFramebufferLegacy::newUserClient(task, security, type, client);
    }

    bool finfoSupportIOSharedQueue() override { return false; }
    IOReturn factoryPortal(void *, task_t) override { return kIOReturnUnsupported; }
    IOReturn executeFactoryConfigurations() override { return kIOReturnUnsupported; }
    IOReturn setFrameInfoNotificationState(void *request, bool enable) override {
        if (!enable && request) {
            auto *r = static_cast<unsigned char *>(request);
            const uint32_t zeroMask = 0;
            const uint64_t zeroTime = 0;
            memcpy(r + kNotifyMask, &zeroMask, 4);
            memcpy(r + kNotifyLastTime, &zeroTime, 8);
        }
        return kIOReturnSuccess;
    }
    IOReturn notifyCrcReady(uint32_t) override { return kIOReturnSuccess; }
    IOReturn setDisplayDevice(uint32_t) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(void *) override { return kIOReturnSuccess; }
    IOReturn setColorRemapMode(uint32_t mode) override { colorRemapMode = mode; return kIOReturnSuccess; }
    IOReturn getColorRemapMode(uint32_t *mode) override {
        if (!mode) return kIOReturnBadArgument;
        *mode = colorRemapMode;
        return kIOReturnSuccess;
    }
    IOReturn swapSetColorMatrix(void *, uint32_t, uint32_t) override { return kIOReturnSuccess; }

#define LEAF(n) __attribute__((noreturn, noinline)) void opaque##n() override { shengExtBackendGuard(n, this, __builtin_return_address(0)); }
    NATIVE_LEGACY_LEAVES(LEAF)
#undef LEAF
};

OSDefineMetaClassAndStructors(ShengExternalDisplay, IOMobileFramebufferLegacy)

extern "C" {
void sheng_ext_recover_scanout(void) {
    ShengExternalDisplay::recoverScanout();
}
IOService *sheng_external_display_allocate(void) {
    return new ShengExternalDisplay;
}
void sheng_ext_display_stats(uint32_t out[12]) {
    if (!out) return;
    for (unsigned i = 0; i < 12u; ++i) out[i] = gExtStats[i];
}
}

// SPDX-License-Identifier: BSD-2-Clause-Patent
// The battery as iOS reads it (boot argument battery=1, started by BatteryProbe.cpp; needs adsp=2): an IOPMPowerSource whose
// values come from the battery manager in the audio DSP over the PMIC GLINK channel (ShengBattmgr.c). powerd finds every IOPMPowerSource,
// reads CurrentCapacity/MaxCapacity, IsCharging, ExternalConnected, voltage, amperage and AdapterDetails and listens for the status change
// message updateStatus sends; the status bar, the lock screen's charging state and Settings > Battery follow from that.
//
// Design: everything runs on the service's work loop. The DSP thread's callbacks only copy a message into a small ring and signal an
// IOInterruptEventSource (no provider: a software event), so the DSP thread never waits for this driver. One request is in flight at a
// time; a 2 s timer gives up on an unanswered one. Battery notifications start a refresh at once, and a 60 s timer refreshes in any case
// (the fields that hardly change, every tenth time). Charging itself is the DSP firmware's; writes synchronize keyboard attachment and the input current
// limit on a computer's USB port (ShengBattmgr.c; boot argument usb-sdp-ma, 0 leaves the firmware's limit).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include <IOKit/pwr_mgt/RootDomain.h>
#endif
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <libkern/crypto/sha2.h>
#include <sys/random.h>
extern "C" {
#include "ShengAdc5Gen3.h"
#include "ShengAdsp.h"
#include "ShengAdspQueue.h"
#include "ShengBattmgr.h"
#include "ShengChargeAuth.h"
#include "ShengChargeThermal.h"
#include "ShengBatterySleep.h"
#include "ShengPowerPolicy.h"
#include "ThermalProbe.h"
#include "ThermalPolicy.h"
}

extern "C" bool sheng_thermal_boost_snapshot(ShengThermalBoostSnapshot *out) __attribute__((weak_import));
extern "C" volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
extern "C" volatile uint32_t sheng_gpu_busy_pm __attribute__((weak_import));
extern "C" volatile uint32_t sheng_system_sleeping __attribute__((weak_import));
extern "C" bool sheng_sched_has_active_gpu_render(void) __attribute__((weak_import));
extern "C" volatile uint32_t native_external_display_active __attribute__((weak_import));
extern "C" {volatile int32_t sheng_battery_ac_connected = -1;}

extern "C" void sheng_touch_charger_changed(int) __attribute__((weak_import));
extern "C" void qcom_dwc3_vbus(int) __attribute__((weak_import));
// The USB-C owner (32779) shares this channel: QcomDwc3 asks what is on the cable over UCSI.
extern "C" uint32_t qcom_ucsi_start(uint8_t *) __attribute__((weak_import));
extern "C" uint32_t qcom_ucsi_receive(const uint8_t *, uint32_t, uint8_t *) __attribute__((weak_import));
extern "C" uint32_t qcom_ucsi_tick(uint8_t *) __attribute__((weak_import));
extern "C" bool qcom_ucsi_polling(void) __attribute__((weak_import));
extern "C" uint32_t qcom_ucsi_request_data_host(uint8_t *) __attribute__((weak_import));
extern "C" int qcom_ucsi_data_host(void) __attribute__((weak_import));
extern "C" bool qcom_ucsi_connection(uint32_t *, uint32_t *) __attribute__((weak_import));
// The Type-C Alt-Mode owner (32780) shares PMIC_RTR_ADSP_APPS when DisplayPort bring-up is enabled (dp=1).
extern "C" uint32_t sheng_dp_altmode_start(uint8_t *) __attribute__((weak_import));
extern "C" uint32_t sheng_dp_altmode_receive(const uint8_t *, uint32_t, uint8_t *) __attribute__((weak_import));
extern "C" bool sheng_dp_altmode_is_acked(void) __attribute__((weak_import));
extern "C" void sheng_dp_altmode_note_sent(uint32_t) __attribute__((weak_import));
extern "C" void sheng_dp_altmode_reset_link(void) __attribute__((weak_import));
extern "C" bool sheng_dp_is_active(void) __attribute__((weak_import));
// [0] stage (1 class up, 2 channel registered, 3 channel up, 4 published; negative: the step that failed), [1] percent, [2] mV,
// [3] mA, [4] temperature (raw), [5] flags (bit 0 present, 1 external, 2 charging, 3 full, 4 notifications enabled), [6] refresh
// cycles, [7] answers, [8] timeouts | errors << 16, [9] notifications, [10] USB type (raw), [11] full mAh, [12] design mAh,
// [13] cycles, [14] messages dropped (ring full) | ignored << 16, [15] send refusals
extern "C" {extern volatile int32_t native_battery_stats[16];}
// The raw readings behind the values: [0] capacity property (hundredths of a percent), [1] gauge 1 remaining, [2] gauge 1 full, [3] gauge 2
// remaining, [4] gauge 2 full, [5] temperature property, [6] current property (uA, discharge positive), [7] valid field bits, [8] the field
// the last timeout skipped (-1 none)
extern "C" {volatile int32_t native_battery_raw[10];}
// The charger as the firmware reports it (-1 no reading): [0] USB online, [1] USB type, [2] adapter type, [3] the board's adapter type,
// [4] input current limit mA, [5] the most the port offers mA, [6] USB mV, [7] USB mA, [8] battery status, [9] charge type, [10] thermal
// level, [11] charge current mA, [12] adapter watts, [13] flags: bits 0..4 (cell1 auth, cell2 auth, PD auth, input suspend, smart_chg != 0)
// with valid bits 8..12, bits 16..23 charge_limit_pct, bit 24 smart_chg active, bit 25 faulted, bits 26..27 smart_chg_mode, bits 28..31
// BmSmartChg read-back low nibble; [14] limit sets | tries << 8 | port type << 16, [15] last limit result
extern "C" {volatile int32_t native_charger_stats[16];}
extern "C" {volatile int32_t native_charger_auth_stats[32];}
// Charging thermal controller telemetry (ShengAdc5Gen3.h + ShengChargeThermal.h):
// [0] flags (bit 0 enabled, 1 adc5 ready, 2 active, 3 fallback, 4 usb_hot; bits 8..9 profile; bits 10..11 jeita;
//            bits 12..15 applied_level; bits 16..19 adc5 probe code; bits 20..27 adc5 valid_mask),
// [1] virtual_mc, [2] quiet_mc, [3] cpu_mc, [4] wifi_mc, [5] charger0_mc, [6] usb_mc,
// [7] applied_level | (acked_level & 0xff) << 8 | (max_level & 0xff) << 16,
// [8] applied_fcc_ma, [9] acked_fcc_ma, [10] thermal_sets, [11] fcc_sets,
// [12] thermal_result, [13] fcc_result, [14] adc5_faults, [15] ct_ticks.
extern "C" {volatile int32_t native_charge_thermal_stats[16];}

#define SHENG_BAT_DC __attribute__((section("__DATA_CONST,__const")))

namespace {
// The keyboard thread only writes atomics. This service and its event source live for the platform lifetime.
volatile uint64_t gLimitVersion;
volatile int gKeyboardAttached = -1;
IOInterruptEventSource *volatile gKeyboardInbox;
volatile uint32_t gPanReenablePending = 0;
constexpr uint32_t kRequestMs = 2000, kRefreshMs = 60000, kRefreshChgMs = 10000, kRefreshChgLowSocMs = 8000,
                   kRefreshChgOffMs = 20000, kSlowEvery = 10, kRing = 16, kMessage = 560,
                   kDefaultUcsiDelayMs = 100, kPanInitialDelayMs = 20, kPanRetryDelayMs = 1000,
                   kPanMaxAttempts = 5;
constexpr uint64_t kSpmiCore = 0xc400000, kSpmiObs = 0xc440000, kSpmiChn = 0xc500000, kSpmiCnfg = 0xc42d000;
void adc5DelayUs(void *, uint32_t us) { IODelay(us); }
uint64_t chargeNowMs() {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000;}
void chargeRandom(void *bytes, uint32_t count) {read_random(bytes, count);}
void chargeHmac(const uint8_t *key, uint32_t keyBytes, const uint8_t *message, uint32_t bytes, uint8_t digest[32]) {
    uint8_t pad[64], inner[32];
    SHA256_CTX sha;
    for (unsigned i = 0; i < sizeof pad; ++i) pad[i] = (i < keyBytes ? key[i] : 0) ^ 0x36;
    SHA256_Init(&sha); SHA256_Update(&sha, pad, sizeof pad); SHA256_Update(&sha, message, bytes); SHA256_Final(inner, &sha);
    for (unsigned i = 0; i < sizeof pad; ++i) pad[i] ^= 0x36 ^ 0x5c;
    SHA256_Init(&sha); SHA256_Update(&sha, pad, sizeof pad); SHA256_Update(&sha, inner, sizeof inner); SHA256_Final(digest, &sha);
    bzero(pad, sizeof pad); bzero(inner, sizeof inner); bzero(&sha, sizeof sha);
}
const ShengChargeCrypto kChargeCrypto = {chargeRandom, chargeHmac};
}

class ShengBattery;
static ShengBattery *volatile gBatteryInstance;
class ShengBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(ShengBattery)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *request = nullptr, *refresh = nullptr;
    IOInterruptEventSource *inbox = nullptr;
    IOSimpleLock *ringLock = nullptr;
    struct {uint32_t length; uint32_t gen; uint64_t submitted; uint8_t data[kMessage];} ring[kRing];
    uint32_t ringHead = 0, ringCount = 0;
    uint32_t channelGen = 0, activeChannelGen = 0;
    uint64_t activeChannelEpoch = 0;
    uint64_t nextReqId = 0, inFlightReqId = 0;
    ShengAdspTx tx{};
    uint32_t userLimit = 0;
    uint64_t resyncEpoch = 0, nextResyncMs = 0;
    uint64_t inFlightTempWakeGen = 0;
    uint64_t requestOrigDeadlineMs = 0;
    uint64_t lastLoggedTermGen = 0;
    uint32_t lastLoggedTermOutcome = 0;
    uint32_t rxDrops = 0;
    volatile uint32_t channelChanged = 0;
    uint32_t ringChannelUp = 0, ringChannelLost = 0;
    uint64_t ringChannelEpoch = 0;
    static constexpr uint64_t kNormalWriteTag = UINT64_C(1) << 62;
    bool wasUp = false, published = false;
    int lastExternal = -1;  // the external power last published, -1 before a first reading
    uint32_t refreshes = 0;
    ShengBattmgr bm;
    ShengAcDebounce acDebounce;
    IOTimerEventSource *acDebounceTimer = nullptr;
    bool acDebounceArmed = false;
    bool serialPublished = false, lastChargeFaulted = false, thermalBypassEnabled = true;
    uint8_t lastSmartChgMode = 0, lastSmartChgPct = 0;
    ShengBatteryThermalBypass thermalBypassState = {};
    bool chargeThermalEnabled = true, adc5Probed = false, chargeThermalArmed = false, systemSleeping = false;
    ShengBatterySleepState sleepState = {};
    uint8_t adc5ProbeCode = 0;
    IOMemoryMap *adc5ObsMap = nullptr, *adc5WrMap = nullptr;
    struct sheng_adc5_dev adc5Dev = {};
    struct sheng_adc5_board_therms lastBoardTherms = {};
    ShengChargeThermal chargeThermal = {};
    IOTimerEventSource *chargeThermalTimer = nullptr;
    uint64_t lastCtMs = 0;
    uint32_t adc5FaultTotal = 0, ctTicks = 0;
    uint8_t lastCtProfile = 0xffu, lastCtLevel = 0xffu;
    uint32_t lastCtFccMa = 0xffffffffu;
    ShengChargeAuth auth;
    bool chargeAuthEnabled = true;
    bool cableKnown = false, usbDisconnected = false;
    uint32_t cableGeneration = 0;
    IOTimerEventSource *authTimer = nullptr;
    uint32_t sdpLimit = 0;
    ShengAdspChannel *channel = nullptr;
    IOTimerEventSource *ucsiTimer = nullptr;
    IOTimerEventSource *panTimer = nullptr;
    uint8_t ucsiOut[kMessage];
    // Brief delay before UCSI start (default 100 ms, overridable via ucsi-delay in seconds) so
    // ALTMODE_PAN_EN (20 ms, matching altmode-glink.c) goes out ahead of UCSI PPM_RESET.
    uint32_t ucsiDelayMs = kDefaultUcsiDelayMs;
    bool ucsiPending = false;
    bool panAcked = false;
    uint32_t panAttempts = 0;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    int rootAcSent = -1;    // the AC state last sent to IOPMrootDomain, -1 until first known reading
    IONotifier *sleepNotifier = nullptr;

    static IOReturn sleepWake(void *target, void *, natural_t message, IOService *, void *, vm_size_t) {
        ShengBattery *self = static_cast<ShengBattery *>(target);
        if (!self || !self->inbox) return kIOReturnSuccess;
        if (message == kIOMessageSystemWillSleep) {
            sheng_bat_sleep_request_sleep(&self->sleepState, chargeNowMs());
            self->inbox->interruptOccurred(nullptr, nullptr, 0);
        } else if (message == kIOMessageSystemHasPoweredOn || message == kIOMessageSystemWillNotSleep) {
            sheng_bat_sleep_request_wake(&self->sleepState);
            self->inbox->interruptOccurred(nullptr, nullptr, 0);
        }
        return kIOReturnSuccess;
    }
    void ensureSleepInterest() {
        if (!sleepNotifier && IOService::getPMRootDomain()) {
            sleepNotifier = registerSleepWakeInterest(&ShengBattery::sleepWake, this, nullptr);
            if (!sleepNotifier)
                IOLog("sheng battery: registerSleepWakeInterest failed; relying on ShengSleep wake/quiesce hooks\n");
        }
    }
#endif

    void finishRequest() {
        inFlightReqId = requestOrigDeadlineMs = 0;
        request->cancelTimeout();
    }

    bool submittedReply(uint64_t submitted) const {
        return inFlightReqId && submitted == inFlightReqId && sheng_adsp_result(&tx) == SHENG_TX_SUBMITTED;
    }

    bool retireUnsent() {
        if (!inFlightReqId) return false;
        sheng_adsp_cancel_req_id(channel, inFlightReqId);
        if (sheng_adsp_result(&tx) != SHENG_TX_DROPPED) {
            if (sheng_adsp_result(&tx) == SHENG_TX_SUBMITTED) sheng_battmgr_submitted(&bm);
            return false;
        }
        finishRequest();
        if (auth.pending) {
            if (auth.cancelled) auth.pending = auth.cancelled = 0;
            else sheng_charge_auth_timeout(&auth, chargeNowMs());
        } else sheng_battmgr_policy_cancel_in_flight(&bm);
        return true;
    }

    void retireCancelledAuth() {
        if (!auth.cancelled) return;
        authTimer->cancelTimeout();
        (void)retireUnsent();
    }

    bool recoverChannel() {
        if (!sheng_battmgr_needs_resync(&bm)) return false;
        if (activeChannelEpoch && resyncEpoch != activeChannelEpoch) {
            // A peer that repeatedly rejects verification must not drive a
            // tight CLOSE/OPEN loop. No further requests run during backoff.
            const uint64_t now = chargeNowMs();
            if (now < nextResyncMs) {
                request->setTimeoutMS((uint32_t)(nextResyncMs - now));
                return true;
            }
            nextResyncMs = now + kRequestMs;
            resyncEpoch = activeChannelEpoch;
            IOLog("sheng battery: ambiguous PMIC replies, reopening epoch %llu\n",
                  (unsigned long long)resyncEpoch);
            sheng_adsp_request_reopen(channel, resyncEpoch);
        }
        return true;
    }

    void sampleLimit() {
        sheng_adsp_policy_lock();
        sleepState.sampled_version = __atomic_load_n(&gLimitVersion, __ATOMIC_ACQUIRE);
        userLimit = sheng_power_read_charge_limit();
        sheng_adsp_policy_unlock();
        if (inFlightReqId && bm.suspend_in_flight >= 0 && tx.expected != sleepState.sampled_version)
            (void)retireUnsent();
    }

    bool observeCable() {
        uint32_t generation = 0, status = 0;
        if (!qcom_ucsi_connection || !qcom_ucsi_connection(&generation, &status)) return false;
        const uint64_t now = chargeNowMs();
        if (!cableKnown || generation != cableGeneration) {
            cableKnown = true; cableGeneration = generation; usbDisconnected = false;
            sheng_charge_auth_reconnect(&auth, now);
            retireCancelledAuth();
            authTimer->cancelTimeout();
            sheng_battmgr_refresh(&bm, 1);
        }
        const int connected = ((status >> 19) & 1) && !usbDisconnected;
        const int pd_sink = ((status >> 16) & 7) == 3 && !((status >> 20) & 1);
        /* Accept either UCSI PD sink OR firmware RealType PD/DRP/PPS for MiPPS auth. */
        const int real_type = ((bm.valid >> BmRealType) & 1u) ? bm.value[BmRealType] : 0;
        const int xm_pd = ((bm.valid >> BmUsbOnline) & 1u) && bm.value[BmUsbOnline] != 0 &&
                          real_type >= 6 && real_type <= 8;
        sheng_charge_auth_observe(&auth, connected, (pd_sink || xm_pd) ? 6 : 5, now);
        retireCancelledAuth();
        return true;
    }

    int sendEpoch(const void *data, uint32_t n) {
        if (!channel || !data || !n) return -2;
        if (activeChannelEpoch == 0u) return -3;
        return sheng_adsp_send_epoch(channel, data, n, activeChannelEpoch);
    }
    void ucsiSend(uint32_t n) {
        if (n) sendEpoch(ucsiOut, n);
        if (qcom_ucsi_polling && qcom_ucsi_polling()) ucsiTimer->setTimeoutMS(20);
    }
    static void ucsiTick(OSObject *owner, IOTimerEventSource *) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (self && self->wasUp && self->ucsiPending) {
            self->ucsiPending = false;
            if (qcom_ucsi_start) self->ucsiSend(qcom_ucsi_start(self->ucsiOut));
            return;
        }
        if (self && self->wasUp && qcom_ucsi_tick) self->ucsiSend(qcom_ucsi_tick(self->ucsiOut));
    }
    static void panAction(OSObject *owner, IOTimerEventSource *sender) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (!self || !self->wasUp || !self->channel || !sheng_dp_altmode_start) return;
        if (self->panAttempts > 0 && sheng_dp_altmode_is_acked && sheng_dp_altmode_is_acked()) {
            self->panAcked = true;
            return;
        }
        if (self->panAttempts >= kPanMaxAttempts) return;
        const uint32_t n = sheng_dp_altmode_start(self->ucsiOut);
        if (!n || n > kMessage) return;
        if (self->sendEpoch(self->ucsiOut, n) == 0) {
            const uint32_t retries = self->panAttempts;
            self->panAttempts++;
            if (sheng_dp_altmode_note_sent) sheng_dp_altmode_note_sent(retries);
            if (self->panAttempts < kPanMaxAttempts) sender->setTimeoutMS(kPanRetryDelayMs);
        } else {
            sender->setTimeoutMS(500);
        }
    }

    static void dspState(void *context, int up) {
        ShengBattery *self = static_cast<ShengBattery *>(context);
        uint64_t ep = 0u;
        int linkUp = up ? 1 : 0;
        if (up && self->channel) {
            sheng_adsp_channel_snapshot(self->channel, &linkUp, &ep);
        }
        IOSimpleLockLock(self->ringLock);
        self->channelGen++;
        /* M6-1: immediately reclaim stale-gen RX slots so a full ring cannot drop new-gen replies! */
        while (self->ringCount && self->ring[self->ringHead].gen != self->channelGen) {
            self->ringHead = (self->ringHead + 1) % kRing;
            self->ringCount--;
        }
        if (!linkUp) self->ringChannelLost = 1u;
        self->ringChannelUp = (linkUp && ep != 0u) ? 1u : 0u;
        self->ringChannelEpoch = (linkUp && ep != 0u) ? ep : 0u;
        IOSimpleLockUnlock(self->ringLock);
        __atomic_store_n(&self->channelChanged, 1u, __ATOMIC_RELEASE);
        self->inbox->interruptOccurred(nullptr, nullptr, 0);
    }
    static void dspReceive(void *context, const uint8_t *data, uint32_t length) {
        ShengBattery *self = static_cast<ShengBattery *>(context);
        IOSimpleLockLock(self->ringLock);
        if (self->ringCount == kRing && length <= kMessage &&
            self->ring[self->ringHead].gen != self->channelGen) {
            /* M6-1: evict stale-gen head slot before dropping a fresh-gen message. */
            self->ringHead = (self->ringHead + 1) % kRing;
            self->ringCount--;
        }
        if (self->ringCount < kRing && length <= kMessage) {
            auto &slot = self->ring[(self->ringHead + self->ringCount) % kRing];
            memcpy(slot.data, data, length);
            slot.length = length;
            slot.gen = self->channelGen;
            slot.submitted = __atomic_load_n(&self->tx.submitted_id, __ATOMIC_ACQUIRE);
            self->ringCount++;
        } else {
            __atomic_fetch_add(&self->rxDrops, 1u, __ATOMIC_RELAXED);
        }
        IOSimpleLockUnlock(self->ringLock);
        self->inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    bool ucsiExplicitlyDisconnected() {
        uint32_t generation = 0, status = 0;
        if (!qcom_ucsi_connection || !qcom_ucsi_connection(&generation, &status)) return false;
        return ((status >> 19) & 1u) == 0;
    }

    static void acDebounceAction(OSObject *owner, IOTimerEventSource *) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (!self) return;
        self->acDebounceArmed = false;
        if (self->wasUp && self->acDebounce.drop_pending) {
            sheng_battmgr_refresh(&self->bm, 0);
            self->pump();
        }
    }

    static bool mapSpmiWindow(IOMemoryMap **mapOut, volatile uint32_t **vaOut, uint64_t base, uint64_t size) {
        IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
        IOMemoryMap *m = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (mem) mem->release();
        if (!m) return false;
        *mapOut = m;
        *vaOut = reinterpret_cast<volatile uint32_t *>(m->getVirtualAddress());
        return *vaOut != nullptr;
    }

    void ensureAdc5() {
        if (adc5Probed || !chargeThermalEnabled) return;
        adc5Probed = true;
        IOMemoryMap *coreMap = nullptr, *cnfgMap = nullptr;
        volatile uint32_t *coreVa = nullptr, *cnfgVa = nullptr;
        if (!mapSpmiWindow(&coreMap, &coreVa, kSpmiCore, 0x3000) ||
            !mapSpmiWindow(&cnfgMap, &cnfgVa, kSpmiCnfg, 0x4000)) {
            adc5ProbeCode = 6u;
            if (coreMap) coreMap->release();
            if (cnfgMap) cnfgMap->release();
            IOLog("sheng battery: adc5 spmi map failed, using battery temp fallback\n");
            return;
        }
        struct br_arbiter arb = { coreVa, cnfgVa, 0u };
        struct sheng_adc5_found found = {};
        const int findRc = sheng_adc5_find(&arb, &found);
        coreMap->release();
        cnfgMap->release();
        if (findRc != 0) {
            adc5ProbeCode = (uint8_t)findRc;
            IOLog("sheng battery: adc5 find rc=%d apid=%d owner=%d, using battery temp fallback\n",
                  findRc, found.apid, found.owner);
            return;
        }
        const uint64_t obsBytes = ((uint64_t)BR_OBS_APID_STRIDE * found.apids + 0xfffu) & ~0xfffu;
        volatile uint32_t *obsBase = nullptr, *wrBase = nullptr;
        if (!mapSpmiWindow(&adc5ObsMap, &obsBase, kSpmiObs, obsBytes) ||
            !mapSpmiWindow(&adc5WrMap, &wrBase, kSpmiChn + (uint64_t)BR_CHNL_APID_STRIDE * (uint32_t)found.apid,
                           BR_CHNL_APID_STRIDE)) {
            adc5ProbeCode = 6u;
            OSSafeReleaseNULL(adc5ObsMap);
            OSSafeReleaseNULL(adc5WrMap);
            IOLog("sheng battery: adc5 channel map failed, using battery temp fallback\n");
            return;
        }
        adc5Dev.obs_ch = obsBase + (BR_OBS_APID_STRIDE * (uint32_t)found.apid) / 4u;
        adc5Dev.wr_ch = wrBase;
        adc5Dev.apid = found.apid;
        adc5Dev.owner = found.owner;
        adc5Dev.ready = 0u;
        const int probeRc = sheng_adc5_probe(&adc5Dev);
        if (probeRc != 0) {
            adc5ProbeCode = 5u;
            adc5Dev.obs_ch = nullptr;
            adc5Dev.wr_ch = nullptr;
            OSSafeReleaseNULL(adc5ObsMap);
            OSSafeReleaseNULL(adc5WrMap);
            IOLog("sheng battery: adc5 probe rc=%d type=0x%x, using battery temp fallback\n",
                  probeRc, (unsigned)adc5Dev.perph_type);
            return;
        }
        adc5ProbeCode = 0u;
        IOLog("sheng battery: adc5 ready apid=%d owner=%d type=0x%x\n",
              adc5Dev.apid, adc5Dev.owner, (unsigned)adc5Dev.perph_type);
    }

    uint32_t refreshIntervalMs() const {
        if (lastExternal != 1) return kRefreshMs;
        const bool panelOff = (&native_legacy_panel_off &&
                               __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0);
        if (panelOff) return kRefreshChgOffMs;
        ShengBatterySnapshot s;
        sheng_battmgr_snapshot(&bm, &s);
        if (s.charge_known && s.percent < 15) return kRefreshChgLowSocMs;
        return kRefreshChgMs;
    }

    void recordChargeThermalStats() {
        uint32_t flags = 0u;
        if (chargeThermalEnabled) flags |= 1u << 0;
        if (adc5Dev.ready) flags |= 1u << 1;
        if (chargeThermal.active) flags |= 1u << 2;
        if (chargeThermal.sensor_fallback) flags |= 1u << 3;
        if (chargeThermal.usb_hot) flags |= 1u << 4;
        flags |= ((uint32_t)chargeThermal.profile & 0x3u) << 8;
        flags |= ((uint32_t)chargeThermal.jeita_tier & 0x3u) << 10;
        flags |= ((uint32_t)chargeThermal.applied_level & 0xfu) << 12;
        flags |= ((uint32_t)adc5ProbeCode & 0xfu) << 16;
        flags |= (lastBoardTherms.valid_mask & 0xffu) << 20;
        native_charge_thermal_stats[0] = (int32_t)flags;
        native_charge_thermal_stats[1] = chargeThermal.has_virtual ? chargeThermal.virtual_mc : -999999;
        native_charge_thermal_stats[2] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_QUIET) ? lastBoardTherms.quiet_mc : -999999;
        native_charge_thermal_stats[3] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_CPU) ? lastBoardTherms.cpu_mc : -999999;
        native_charge_thermal_stats[4] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_WIFI) ? lastBoardTherms.wifi_mc : -999999;
        native_charge_thermal_stats[5] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_CHG0) ? lastBoardTherms.charger0_mc : -999999;
        native_charge_thermal_stats[6] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_USB) ? lastBoardTherms.usb_mc : -999999;
        const uint32_t ackLvl = bm.thermal_acked >= 0 ? (uint32_t)bm.thermal_acked : 0xffu;
        const uint32_t maxLvl = sheng_battmgr_thermal_level_max(&bm);
        native_charge_thermal_stats[7] = (int32_t)((uint32_t)chargeThermal.applied_level |
                                                   ((ackLvl & 0xffu) << 8) | ((maxLvl & 0xffu) << 16));
        native_charge_thermal_stats[8] = (int32_t)(chargeThermal.applied_fcc_ua / 1000u);
        native_charge_thermal_stats[9] = (int32_t)(bm.fcc_acked / 1000u);
        native_charge_thermal_stats[10] = (int32_t)bm.thermal_sets;
        native_charge_thermal_stats[11] = (int32_t)bm.fcc_sets;
        native_charge_thermal_stats[12] = bm.thermal_result;
        native_charge_thermal_stats[13] = bm.fcc_result;
        native_charge_thermal_stats[14] = (int32_t)adc5FaultTotal;
        native_charge_thermal_stats[15] = (int32_t)ctTicks;
    }

    void updateChargeThermalTimer(bool externalConnected) {
        if (!chargeThermalTimer) return;
        const bool shouldRun = wasUp && chargeThermalEnabled && externalConnected && !systemSleeping &&
                               sheng_bat_sleep_allows_normal_thermal(&sleepState);
        if (shouldRun) {
            if (!chargeThermalArmed) {
                chargeThermalArmed = true;
                chargeThermalTimer->setTimeoutMS(SHENG_CT_POLL_MS);
            }
        } else if (chargeThermalArmed) {
            chargeThermalArmed = false;
            chargeThermalTimer->cancelTimeout();
        }
    }

    uint32_t bypassClearState() const {
        if (userLimit != 0u) return SHENG_BAT_BYPASS_NONE;
        if (bm.charge_limit_faulted != 0u) return SHENG_BAT_BYPASS_FAILED;
        if ((sleepState.bypass_reconnected || sleepState.bypass_ctx == SHENG_BAT_BYPASS_CTX_FAILED ||
             sleepState.bypass_ctx == SHENG_BAT_BYPASS_CTX_NEED_CLEAR || bm.smart_chg_unknown) &&
            !sheng_battmgr_clear_verified(&bm)) return SHENG_BAT_BYPASS_PENDING;
        if (thermalBypassState.active != 0u ||
            bm.charge_suspended_by_us != 0u ||
            bm.suspend_wanted == 0 ||
            bm.suspend_in_flight >= 0 || bm.suspend_verify_pending)
            return SHENG_BAT_BYPASS_PENDING;
        return SHENG_BAT_BYPASS_NONE;
    }

    void logTerminalSleepIfNeeded() {
        const ShengBatSleepDiag &d = sleepState.last_term_diag;
        if (!d.valid) return;
        if (d.outcome != SHENG_BAT_SLEEP_FAILED && d.outcome != SHENG_BAT_SLEEP_TIMED_OUT &&
            d.outcome != SHENG_BAT_SLEEP_CHANNEL_DOWN)
            return;
        if (d.gen == lastLoggedTermGen && d.outcome == lastLoggedTermOutcome) return;
        lastLoggedTermGen = d.gen;
        lastLoggedTermOutcome = d.outcome;
        if ((d.outcome == SHENG_BAT_SLEEP_FAILED || d.outcome == SHENG_BAT_SLEEP_TIMED_OUT) &&
            channel && d.gen != 0u) {
            int curCancelled = 0;
            sheng_adsp_cancel_tag(channel, d.gen, inFlightReqId, &curCancelled);
            if (curCancelled || sheng_adsp_result(&tx) == SHENG_TX_DROPPED) (void)retireUnsent();
        }
        IOLog("sheng battery: sleep thermal release %s (gen=%llu th=%d/%d tries=%u res=%d amb=%u rb_c=%d fcc=%u/%umA tries=%u res=%d amb=%u rb_c=%duA ext=%d to=%u err=%u ref=%d)\n",
              sheng_bat_sleep_status_name(d.outcome), (unsigned long long)d.gen,
              (int)d.thermal_wanted, (int)d.thermal_acked, (unsigned)d.thermal_tries,
              (int)d.thermal_result, (unsigned)d.thermal_ambig, (int)d.thermal_rb,
              (unsigned)(d.fcc_wanted / 1000u), (unsigned)(d.fcc_acked / 1000u), (unsigned)d.fcc_tries,
              (int)d.fcc_result, (unsigned)d.fcc_ambig, (int)d.fcc_rb,
              lastExternal, (unsigned)bm.timeouts, (unsigned)bm.errors,
              (int)__atomic_load_n(&native_battery_stats[15], __ATOMIC_RELAXED));
    }

    void evaluateSleepState() {
        (void)sheng_bat_sleep_evaluate(&sleepState, &bm, chargeNowMs(), bypassClearState());
        logTerminalSleepIfNeeded();
    }

    void stepChargeThermal(bool externalConnected) {
        if (!chargeThermalEnabled || !wasUp || systemSleeping || !sheng_bat_sleep_allows_normal_thermal(&sleepState))
            return;
        const uint64_t now = chargeNowMs();
        const uint32_t dtMs = (lastCtMs != 0u && now >= lastCtMs)
                              ? (uint32_t)((now - lastCtMs) > 60000u ? 60000u : (now - lastCtMs))
                              : SHENG_CT_POLL_MS;
        lastCtMs = externalConnected ? now : 0u;

        ShengCtInput in = {};
        in.battery_mc = SHENG_CT_TEMP_NONE;
        in.usb_mc = SHENG_CT_TEMP_NONE;
        in.external = externalConnected ? 1u : 0u;
        in.dt_ms = dtMs;
        in.max_level = sheng_battmgr_thermal_level_max(&bm);

        if (externalConnected) {
            ensureAdc5();
            ShengBatterySnapshot s;
            sheng_battmgr_snapshot(&bm, &s);
            if (s.temperature_valid && !sleepState.wake_fresh_temp_needed)
                in.battery_mc = (int32_t)s.temperature * 10;
            if (adc5Dev.ready) {
                sheng_adc5_read_board_therms(&adc5Dev, &adc5DelayUs, nullptr, &lastBoardTherms);
                adc5FaultTotal += lastBoardTherms.faults;
                if ((lastBoardTherms.valid_mask & SHENG_ADC5_MASK_VIRTUAL) == SHENG_ADC5_MASK_VIRTUAL) {
                    in.quiet_mc = lastBoardTherms.quiet_mc;
                    in.cpu_mc = lastBoardTherms.cpu_mc;
                    in.wifi_mc = lastBoardTherms.wifi_mc;
                    in.charger0_mc = lastBoardTherms.charger0_mc;
                    in.board_valid = 1u;
                }
                if (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_USB) {
                    in.usb_mc = lastBoardTherms.usb_mc;
                    in.usb_valid = 1u;
                }
            }
            const bool panelOff = (&native_legacy_panel_off &&
                                   __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0);
            in.panel_off = panelOff ? 1u : 0u;
            in.gpu_busy_pm = (&sheng_gpu_busy_pm != nullptr)
                             ? __atomic_load_n(&sheng_gpu_busy_pm, __ATOMIC_RELAXED) : 0u;
            ctTicks++;
        } else {
            lastBoardTherms = {};
        }

        ShengCtOutput out = {};
        sheng_ct_step(&chargeThermal, &in, &out);
        const bool forceWakeWrite = externalConnected && out.virtual_mc != SHENG_CT_TEMP_NONE &&
                                    sleepState.wake_reapply_needed != 0u;
        if (!externalConnected || out.virtual_mc != SHENG_CT_TEMP_NONE)
            sleepState.wake_reapply_needed = 0u;
        if (out.write_due || forceWakeWrite) {
            sheng_battmgr_set_thermal_level(&bm, (int)out.thermal_level);
            sheng_battmgr_set_fcc_ua(&bm, out.fcc_ua);
            const uint32_t fccMa = out.fcc_ua / 1000u;
            if (out.profile != lastCtProfile || out.thermal_level != lastCtLevel || fccMa != lastCtFccMa) {
                lastCtProfile = out.profile;
                lastCtLevel = out.thermal_level;
                lastCtFccMa = fccMa;
                if (out.virtual_mc == SHENG_CT_TEMP_NONE) {
                    IOLog("sheng battery: charge-thermal prof=%u v=none lvl=%u fcc=%umA jeita=%u fb=%u\n",
                          (unsigned)out.profile, (unsigned)out.thermal_level,
                          (unsigned)fccMa, (unsigned)out.jeita_tier, (unsigned)out.sensor_fallback);
                } else {
                    IOLog("sheng battery: charge-thermal prof=%u v=%d lvl=%u fcc=%umA jeita=%u fb=%u\n",
                          (unsigned)out.profile, (int)out.virtual_mc, (unsigned)out.thermal_level,
                          (unsigned)fccMa, (unsigned)out.jeita_tier, (unsigned)out.sensor_fallback);
                }
            }
        }
        recordChargeThermalStats();
    }

    static void chargeThermalAction(OSObject *owner, IOTimerEventSource *sender) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (!self) return;
        self->chargeThermalArmed = false;
        if (!self->wasUp || !self->chargeThermalEnabled || self->systemSleeping ||
            !sheng_bat_sleep_allows_normal_thermal(&self->sleepState) || self->lastExternal != 1)
            return;
        self->stepChargeThermal(true);
        self->syncChargeLimit();
        self->pump();
        if (self->wasUp && !self->systemSleeping &&
            sheng_bat_sleep_allows_normal_thermal(&self->sleepState) && self->lastExternal == 1) {
            self->chargeThermalArmed = true;
            sender->setTimeoutMS(SHENG_CT_POLL_MS);
        }
    }

    void applyLimit(uint32_t limit) {
        sheng_battmgr_set_charge_limit_source(&bm, limit, userLimit != 0u ? 1u : 0u);
        if (!limit && bm.suspend_wanted < 0 && !bm.charge_limit_faulted && bm.smart_chg_unknown &&
            !sleepState.sleeping && wasUp)
            sheng_battmgr_force_clear_smart_chg(&bm, sleepState.bypass_saved_mode);
        if (inFlightReqId && bm.suspend_in_flight >= 0 && bm.suspend_in_flight_ver != bm.smart_chg_ver)
            (void)retireUnsent();
    }

    void syncChargeLimit() {
        static const char kModeOff[] SHENG_BAT_DC = "off";
        static const char kModeNav[] SHENG_BAT_DC = "nav";
        static const char kModeGlobal[] SHENG_BAT_DC = "global";
        uint32_t limit = userLimit;
        if (userLimit == 0u) {
            ShengBatterySnapshot s;
            sheng_battmgr_snapshot(&bm, &s);
            int32_t maxSocMc = THERMAL_NONE;
            ShengThermalBoostSnapshot tsnap;
            if (&sheng_thermal_boost_snapshot && sheng_thermal_boost_snapshot(&tsnap)) {
                for (unsigned d = 0; d < 3; ++d) {
                    if (tsnap.cpu_mc[d] != THERMAL_NONE && (maxSocMc == THERMAL_NONE || tsnap.cpu_mc[d] > maxSocMc))
                        maxSocMc = tsnap.cpu_mc[d];
                }
                if (tsnap.gpu_mc != THERMAL_NONE && (maxSocMc == THERMAL_NONE || tsnap.gpu_mc > maxSocMc))
                    maxSocMc = tsnap.gpu_mc;
            }
            const int panelOff = (&native_legacy_panel_off &&
                                  __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0) ? 1 : 0;
            /* I4-9: honor local sleep state / posted WillSleep, not only global sheng_system_sleeping. */
            const int sleeping = (systemSleeping || sleepState.sleeping ||
                                  !sheng_bat_sleep_allows_normal_thermal(&sleepState) ||
                                  (&sheng_system_sleeping &&
                                   __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0)) ? 1 : 0;
            if (panelOff || sleeping) {
                thermalBypassState = {};
                limit = userLimit;
            } else {
                const int32_t battTempMc = (s.temperature_valid && !sleepState.wake_fresh_temp_needed)
                                           ? (int32_t)s.temperature * 10 : THERMAL_NONE;
                const int32_t virtSkinMc = (chargeThermalEnabled && chargeThermal.has_virtual)
                                           ? chargeThermal.virtual_mc : THERMAL_NONE;
                limit = sheng_battery_thermal_bypass_step_v2(
                    &thermalBypassState, thermalBypassEnabled ? 1 : 0, userLimit,
                    (s.external_known && s.external) ? 1 : 0, s.present ? s.percent : -1,
                    maxSocMc, battTempMc, virtSkinMc, chargeNowMs());
            }
        } else {
            thermalBypassState = {};
        }
        applyLimit(limit);
        const uint8_t activeMode = bm.charge_suspended_by_us ? bm.smart_chg_confirmed_mode : 0u;
        const uint8_t activePct = bm.charge_suspended_by_us ? bm.smart_chg_applied_pct : 0u;
        const uint32_t rb = ((bm.valid >> BmSmartChg) & 1u) ? (uint32_t)bm.value[BmSmartChg] : 0xffffffffu;
        if (activeMode != lastSmartChgMode || activePct != lastSmartChgPct) {
            lastSmartChgMode = activeMode;
            lastSmartChgPct = activePct;
            const char *mode = activeMode == 2 ? kModeGlobal : activeMode == 1 ? kModeNav : kModeOff;
            IOLog("sheng battery: smart_chg %s %u%% rb=0x%x\n", mode, (unsigned)activePct, rb);
        }
        const bool faulted = bm.charge_limit_faulted != 0;
        if (faulted && !lastChargeFaulted) {
            IOLog("sheng battery: smart_chg %u%% fault res=%d rb=0x%x\n",
                  (unsigned)bm.charge_limit_pct, (int)bm.suspend_result, rb);
        }
        lastChargeFaulted = faulted;
    }

    void pump() {
        if (!wasUp || recoverChannel()) return;
        if (__atomic_load_n(&gLimitVersion, __ATOMIC_ACQUIRE) != sleepState.sampled_version) return;
        const uint64_t now = chargeNowMs();
        if (sheng_bat_sleep_backoff_active(&sleepState, now)) return;
        if (auth.pending || bm.suspend_in_flight >= 0 || sheng_battmgr_busy(&bm)) return;
        /* I6: do not pick or send any request while sleeping if cancelled, expired, or terminated. */
        if (!sheng_bat_sleep_can_pump(&sleepState, now)) return;
        uint8_t out[SHENG_CHARGE_REQUEST_BYTES];
        bool sentAuth = false;
        uint32_t n = sheng_battmgr_next(&bm, out);
        const bool isSleepTagged = (n != 0u) && sleepState.sleeping &&
                                   (bm.thermal_in_flight >= 0 || bm.fcc_in_flight != 0u ||
                                    bm.thermal_verify_in_flight || bm.fcc_verify_in_flight ||
                                    bm.suspend_in_flight == 0 || bm.smart_verify_in_flight);
        const bool isTempGet = (n != 0u) && bm.in_flight && bm.cursor == BmTemperature;
        if (!n) {
            if (auth.state == ChargeHostRole) {
                // While DP Alt-Mode is active (e.g. PD pass-through charging on a C-to-DP hub),
                // skip MiPPS DR_Swap so ADSP does not disrupt the active DisplayPort Alt-Mode session.
                if (&sheng_dp_is_active && sheng_dp_is_active()) {
                    auth.host_ready = -16;
                } else {
                    auth.host_ready = qcom_ucsi_data_host ? qcom_ucsi_data_host() : -95;
                    if (!auth.host_ready && qcom_ucsi_request_data_host) ucsiSend(qcom_ucsi_request_data_host(ucsiOut));
                }
            }
            n = sheng_charge_auth_next(&auth, now, out);
            sentAuth = (n != 0u);
        }
        if (!n) {
            const uint32_t delay = sheng_charge_auth_wait_ms(&auth, now);
            if (delay) authTimer->setTimeoutMS(delay);
        }
        if (!n) return;
        const bool isNormalWrite = !sentAuth && !isSleepTagged &&
            (bm.thermal_in_flight >= 0 || bm.fcc_in_flight != 0u || bm.suspend_in_flight >= 0);
        const uint64_t tag = isSleepTagged
            ? sleepState.applied_gen
            : (isNormalWrite ? (kNormalWriteTag | (sleepState.applied_gen & SHENG_BAT_SLEEP_GEN_MASK)) : 0u);
        const uint64_t reqId = ++nextReqId;
        if (activeChannelEpoch == 0u) {
            /* I4-3: never enqueue PMIC traffic with epoch 0 (disconnect bypass). */
            sheng_battmgr_send_failed(&bm);
            return;
        }
        /* B6-1: sleep deadline applies ONLY to sleep-tagged packets, never to kNormalWriteTag! */
        const uint64_t absDeadline = (isSleepTagged && sleepState.release_deadline_ms != 0u)
                                     ? sleepState.release_deadline_ms : 0u;
        tx.version = bm.suspend_in_flight >= 0 ? &gLimitVersion : nullptr;
        tx.expected = sleepState.sampled_version;
        tx.status = isSleepTagged ? &sleepState.pm_status : nullptr;
        tx.pending = (sleepState.applied_gen << 8) | SHENG_BAT_SLEEP_PENDING;
        const int sendRc = sheng_adsp_send_tracked(channel, out, n, activeChannelEpoch, tag, reqId, absDeadline, &tx);
        if (sendRc) {
            __atomic_fetch_add(&native_battery_stats[15], 1u, __ATOMIC_RELAXED);
            inFlightReqId = 0u;
            int failRes = BmIgnored;
            if (sentAuth) sheng_charge_auth_timeout(&auth, now);
            else failRes = sheng_battmgr_policy_cancel_in_flight(&bm);
            evaluateSleepState();
            const uint32_t backoffMs = sheng_bat_sleep_arm_backoff(&sleepState, now, kRequestMs);
            request->setTimeoutMS(backoffMs);
            /* M5-1: share complete cycle-end side effects + counters() after backoff is armed. */
            if (failRes == BmCycleDone) {
                completeCycle();
            } else {
                counters();
            }
            return;
        }
        inFlightReqId = reqId;
        if (isTempGet) inFlightTempWakeGen = sleepState.wake_temp_req_gen;
        requestOrigDeadlineMs = isSleepTagged ? 0u : (now + kRequestMs);
        request->setTimeoutMS(sheng_bat_sleep_request_timeout_ms(&sleepState, now, kRequestMs));
    }
    void number(const char *key, int64_t value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSNumber *n = OSNumber::withNumber((unsigned long long)value, 32);
        if (symbol && n) setPSProperty(symbol, n);
        OSSafeReleaseNULL(n); OSSafeReleaseNULL(symbol);
    }
    void flag(const char *key, bool value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        if (symbol) setPSProperty(symbol, value ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(symbol);
    }
    void string(const char *key, const char *value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSString *str = OSString::withCString(value);
        if (symbol && str) setPSProperty(symbol, str);
        OSSafeReleaseNULL(str); OSSafeReleaseNULL(symbol);
    }
    void recordRaw() {
        static const int fields[8] = {BmCapacity, BmGauge1Remaining, BmGauge1Full, BmGauge2Remaining, BmGauge2Full, BmTemperature, BmCurrent, -1};
        for (unsigned i = 0; i < 7; ++i) native_battery_raw[i] = (bm.valid >> fields[i]) & 1u ? bm.value[fields[i]] : -999999;
        native_battery_raw[7] = (int32_t)(bm.valid & 0xffffffffu);
        native_battery_raw[8] = bm.last_timeout;
        native_battery_raw[9] = (int32_t)(bm.valid >> 32);
        static const int charger[13] = {BmUsbOnline, BmUsbType, BmUsbAdapter, BmRealType, BmUsbLimit, BmUsbMax, BmUsbVoltage, BmUsbCurrent,
                                        BmStatus, BmChargeType, BmThermalLevel, BmChargeCurrent, BmPowerMax};
        static const int milli[13] = {0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 1, 0};
        if ((bm.valid >> BmUsbOnline) & 1u) {
            if (qcom_dwc3_vbus) qcom_dwc3_vbus(bm.value[BmUsbOnline]);
            if (sheng_touch_charger_changed) sheng_touch_charger_changed(bm.value[BmUsbOnline]);
        }
        for (unsigned i = 0; i < 13; ++i)
            native_charger_stats[i] = (bm.valid >> charger[i]) & 1u ? (milli[i] ? bm.value[charger[i]] / 1000 : bm.value[charger[i]]) : -1;
        static const int bits[5] = {BmAuthentic, BmSlaveAuthentic, BmPdVerified, BmInputSuspend, BmSmartChg};
        uint32_t flags = 0;
        for (unsigned i = 0; i < 5; ++i)
            if ((bm.valid >> bits[i]) & 1u)
                flags |= ((bm.value[bits[i]] != 0) ? (1u << i) : 0u) | (1u << (i + 8));
        flags |= ((uint32_t)bm.charge_limit_pct & 0xffu) << 16;
        if (bm.charge_suspended_by_us) flags |= 1u << 24;
        if (bm.charge_limit_faulted) flags |= 1u << 25;
        flags |= ((uint32_t)bm.smart_chg_mode & 0x3u) << 26;
        if ((bm.valid >> BmSmartChg) & 1u) flags |= ((uint32_t)bm.value[BmSmartChg] & 0xfu) << 28;
        native_charger_stats[13] = (int32_t)flags;
        native_charger_stats[14] = (int32_t)(bm.limit_sets | bm.limit_tries << 8 | (uint32_t)(bm.limit_port & 0xff) << 16);
        native_charger_stats[15] = bm.limit_result;
    }
    void publish() {
        syncChargeLimit();
        ShengBatterySnapshot s;
        sheng_battmgr_snapshot(&bm, &s);
        int debouncedExternal = s.external;
        const int debounceState = sheng_battmgr_ac_debounce(
            &acDebounce, s.external_known, s.external,
            ucsiExplicitlyDisconnected() ? 1 : 0, chargeNowMs(), &debouncedExternal);
        const bool acPendingDrop = debounceState == BmAcDebouncePending;
        if (acPendingDrop) {
            if (!acDebounceArmed && acDebounceTimer) {
                acDebounceArmed = true;
                acDebounceTimer->setTimeoutMS(SHENG_AC_DEBOUNCE_STEP_MS);
            }
            s.external = debouncedExternal;
            if (s.external) {
                s.warn = 0;
                s.critical = 0;
            }
        } else if (acDebounceArmed && acDebounceTimer) {
            acDebounceArmed = false;
            acDebounceTimer->cancelTimeout();
        }
        setBatteryInstalled(s.present);
        if (s.external_known) {
            setExternalConnected(s.external);
            if (!acPendingDrop) setExternalChargeCapable(s.external && !s.charge_inhibited);
            // macOS powerd reads AppleRawExternalConnected to decide whether displayed capacity may rise while charging.
            flag("AppleRawExternalConnected", s.external);
            __atomic_store_n(&sheng_battery_ac_connected, s.external ? 1 : 0, __ATOMIC_RELEASE);
            if (sheng_power_policy_set_ac) {
                sheng_power_policy_set_ac(s.external ? 1 : 0);
            } else if (&sheng_pm_settings_mask) {
                if (s.external)
                    __atomic_fetch_or(&sheng_pm_settings_mask, (uint32_t)SHENG_PM_BIT_AC_CONNECTED, __ATOMIC_RELEASE);
                else
                    __atomic_fetch_and(&sheng_pm_settings_mask, ~(uint32_t)SHENG_PM_BIT_AC_CONNECTED, __ATOMIC_RELEASE);
            }
        }
        if (s.external_known && !acPendingDrop) {
            const bool isCharging = s.status_known ? s.charging : (s.external && s.percent < 100);
            setIsCharging(isCharging);
            if (s.status_known) flag("FullyCharged", s.fully_charged);
        }
        setAtWarnLevel(s.warn);
        setAtCriticalLevel(s.critical);
        setCurrentCapacity((unsigned)s.percent);
        setMaxCapacity(100);
        setVoltage((unsigned)(s.voltage_mv > 0 ? s.voltage_mv : 0));
        setAmperage(s.current_ma);
        if (s.cycles > 0) setCycleCount((unsigned)s.cycles);
        if (!acPendingDrop) {
            setTimeRemaining(s.charging ? (s.time_to_full_min >= 0 ? s.time_to_full_min : 0xffff)
                                        : (s.time_to_empty_min >= 0 ? s.time_to_empty_min : 0xffff));
            setAdapterInfo(s.external ? (s.adapter_watts > 0 ? s.adapter_watts : 1) : 0);
        }
        if (!serialPublished) {
            if (const OSSymbol *ser = OSSymbol::withCString("SHENG-BAT-0001")) {
                setSerial(const_cast<OSSymbol *>(ser));
                ser->release();
                serialPublished = true;
            }
        }
        string(kIOPMPSBatteryHealthKey, s.health_good ? "Good" : "Check Battery");
        number("PermanentFailureStatus", 0);
        if (s.max_capacity_percent > 0) number("MaximumCapacityPercent", s.max_capacity_percent);
        number("InstantAmperage", s.current_ma);
        if (s.temperature_valid) number("Temperature", s.temperature);
        if (s.raw_mah > 0) number("AppleRawCurrentCapacity", s.raw_mah);
        if (s.full_mah > 0) {number("AppleRawMaxCapacity", s.full_mah); number("NominalChargeCapacity", s.full_mah);}
        if (s.design_mah > 0) number("DesignCapacity", s.design_mah);
        if (OSDictionary *bdata = OSDictionary::withCapacity(8)) {
            const auto putNum = [&](const char *k, int64_t v) {
                OSNumber *n = OSNumber::withNumber((unsigned long long)v, 32);
                if (n) {bdata->setObject(k, n); n->release();}
            };
            if (s.design_mah > 0) putNum("DesignCapacity", s.design_mah);
            if (s.full_mah > 0) {
                putNum("NominalChargeCapacity", s.full_mah);
                putNum("FullChargeCapacity", s.full_mah);
            }
            putNum("CycleCount", s.cycles > 0 ? s.cycles : 0);
            putNum("PermanentFailureStatus", 0);
            putNum("StateOfCharge", s.percent);
            const OSSymbol *key = OSSymbol::withCString("BatteryData");
            if (key) setPSProperty(key, bdata);
            OSSafeReleaseNULL(key);
            bdata->release();
        }
        if (!acPendingDrop) {
            static const char kChargerData[] SHENG_BAT_DC = "ChargerData";
            static const char kIsCharging[] SHENG_BAT_DC = "IsCharging";
            static const char kNotChargingReason[] SHENG_BAT_DC = "NotChargingReason";
            static const char kSlowChargingReason[] SHENG_BAT_DC = "SlowChargingReason";
            if (OSDictionary *cdata = OSDictionary::withCapacity(4)) {
                const auto putNum = [&](const char *k, uint32_t v) {
                    OSNumber *n = OSNumber::withNumber((unsigned long long)v, 32);
                    if (n) {cdata->setObject(k, n); n->release();}
                };
                const uint32_t notChargingReason = (!s.external || s.charging) ? 0u : (s.charge_inhibited ? 0x400000u : 0x1u);
                putNum(kIsCharging, s.charging ? 1u : 0u);
                putNum(kNotChargingReason, notChargingReason);
                putNum(kSlowChargingReason, 0u);
                const OSSymbol *key = OSSymbol::withCString(kChargerData);
                if (key) setPSProperty(key, cdata);
                OSSafeReleaseNULL(key);
                cdata->release();
            }
        }
        if (!acPendingDrop) {
            OSDictionary *adapter = OSDictionary::withCapacity(5);
            if (adapter) {
                OSNumber *family = OSNumber::withNumber(s.adapter_family, 32);
                if (family) {adapter->setObject(kIOPMPSAdapterDetailsFamilyKey, family); family->release();}
                if (s.external) {
                    OSNumber *w = OSNumber::withNumber((unsigned long long)s.adapter_watts, 32), *mv = OSNumber::withNumber((unsigned long long)s.adapter_mv, 32),
                             *ma = OSNumber::withNumber((unsigned long long)s.adapter_ma, 32);
                    if (w) {adapter->setObject(kIOPMPSAdapterDetailsWattsKey, w); w->release();}
                    if (mv) {adapter->setObject(kIOPMPSAdapterDetailsVoltage, mv); mv->release();}
                    if (ma) {adapter->setObject(kIOPMPSAdapterDetailsAmperageKey, ma); ma->release();}
                }
                const OSSymbol *key = OSSymbol::withCString(kIOPMPSAdapterDetailsKey);
                if (key) setPSProperty(key, adapter);
                OSSafeReleaseNULL(key);
                adapter->release();
            }
        }
        native_battery_stats[1] = s.percent; native_battery_stats[2] = s.voltage_mv; native_battery_stats[3] = s.current_ma;
        native_battery_stats[4] = s.temperature;
        native_battery_stats[5] = s.present | s.external << 1 | s.charging << 2 | s.fully_charged << 3 | bm.enabled << 4;
        native_battery_stats[10] = (bm.valid >> BmUsbType) & 1u ? bm.value[BmUsbType] : -1;
        native_battery_stats[11] = s.full_mah; native_battery_stats[12] = s.design_mah; native_battery_stats[13] = s.cycles;
        recordRaw();
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        // Synchronize IOPMrootDomain::acAdaptorConnected on the very first known reading (even when booting on battery!)
        // and on every confirmed AC edge; otherwise XNU leaves acAdaptorConnected stuck true from boot.
        if (IOPMrootDomain *root = IOService::getPMRootDomain()) {
            if (sheng_battmgr_root_ac_sync(&rootAcSent, s.external_known, s.external, 1)) {
                constexpr UInt32 kAcNotify = kIOPMSetACAdaptorConnected;
                constexpr UInt32 kSetValue = kIOPMSetValue;
                root->receivePowerNotification(s.external ? (kAcNotify | kSetValue) : kAcNotify);
                IOLog("sheng battery: root domain AC state synced to %d\n", rootAcSent);
            }
        }
#endif
        const int change = sheng_battmgr_power_change(&lastExternal, s.external_known, s.external);
        if (chargeThermalEnabled && s.external_known) {
            const bool ext = s.external != 0;
            if (!systemSleeping && sheng_bat_sleep_allows_normal_thermal(&sleepState)) {
                if (change == BmPowerConnected || change == BmPowerDisconnected ||
                    (ext && (!chargeThermal.active || sleepState.wake_reapply_needed || sleepState.wake_fresh_temp_needed))) {
                    stepChargeThermal(ext);
                    syncChargeLimit();
                }
                updateChargeThermalTimer(ext);
            } else {
                updateChargeThermalTimer(false);
            }
            if (change != BmPowerSame && refresh) refresh->setTimeoutMS(refreshIntervalMs());
        }
        (void)change;
        if (!published && !s.charge_known) return;  // no charge reading yet: 0 % would read as an empty battery
        if (!published) {
            // The properties are in place before anyone finds the service.
            published = true;
            registerService();
            native_battery_stats[0] = 4;
        }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        // Plugging or unplugging power counts as a user action (ShengBattmgr.h). powerd gets the request before the source change,
        // so the battery's shorter display sleep does not dim a display whose cable the user just moved.
        if (change != BmPowerSame) {
            const int wakeOnAc = sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_AC) ? 1 : 0;
            const int panelOff = (&native_legacy_panel_off &&
                                  __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0) ? 1 : 0;
            if (sheng_battmgr_should_request_user_active(change, wakeOnAc, panelOff)) {
                if (IOPMrootDomain *root = IOService::getPMRootDomain())
                    root->requestUserActive(this, change == BmPowerConnected ? "sheng power connected" : "sheng power disconnected");
                IOLog("sheng battery: power %s, user activity requested\n", change == BmPowerConnected ? "connected" : "disconnected");
            } else {
                IOLog("sheng battery: power %s, wake-on-ac disabled while panel off\n", change == BmPowerConnected ? "connected" : "disconnected");
            }
        }
#endif
        updateStatus();
    }
    void counters() {
        native_battery_stats[6] = (int32_t)bm.cycles_done;
        native_battery_stats[7] = (int32_t)bm.responses;
        native_battery_stats[8] = (int32_t)(bm.timeouts | bm.errors << 16);
        native_battery_stats[9] = (int32_t)bm.notifications;
        const uint32_t drops = __atomic_load_n(&rxDrops, __ATOMIC_RELAXED) & 0xffffu;
        __atomic_store_n(&native_battery_stats[14],
                         (int32_t)(drops | ((bm.ignored & 0xffffu) << 16)), __ATOMIC_RELEASE);
        native_charger_auth_stats[0] = (int32_t)auth.state;
        native_charger_auth_stats[1] = (int32_t)auth.generation;
        native_charger_auth_stats[2] = auth.result; native_charger_auth_stats[3] = auth.last_result;
        native_charger_auth_stats[4] = (int32_t)auth.gauge_verified; native_charger_auth_stats[5] = (int32_t)auth.adapter_verified;
        native_charger_auth_stats[6] = auth.pending ? (int32_t)(auth.opcode | auth.property << 8) : 0;
        native_charger_auth_stats[7] = (int32_t)auth.reads; native_charger_auth_stats[8] = (int32_t)auth.writes;
        native_charger_auth_stats[9] = (int32_t)auth.errors; native_charger_auth_stats[10] = (int32_t)auth.timeouts;
        native_charger_auth_stats[11] = (int32_t)auth.retries; native_charger_auth_stats[12] = auth.host_ready;
        native_charger_auth_stats[13] = (int32_t)auth.diagnostic_valid;
        for (unsigned i = 0; i < ChargeDiagnosticCount; ++i)
            native_charger_auth_stats[14+i] = (auth.diagnostic_valid >> i) & 1 ? auth.diagnostic[i] : -1;
        recordChargeThermalStats();
    }
    void completeCycle() {
        publish();
        if (!observeCable() && (bm.valid >> BmUsbOnline) & 1) {
            int type = (bm.valid >> BmUsbAdapter) & 1 ? bm.value[BmUsbAdapter] : 0;
            if (!type && (bm.valid >> BmUsbType) & 1) type = bm.value[BmUsbType];
            if (type < 6 && (bm.valid >> BmRealType) & 1 && bm.value[BmRealType] >= 6 && bm.value[BmRealType] <= 8)
                type = bm.value[BmRealType];
            sheng_charge_auth_observe(&auth, bm.value[BmUsbOnline], type, chargeNowMs());
            retireCancelledAuth();
        }
        evaluateSleepState();
        counters();
    }
    void handle(int result) {
        if (result == BmCycleDone) completeCycle();
        else evaluateSleepState();
        pump();
        counters();
    }

    static void inboxAction(OSObject *owner, IOInterruptEventSource *, int) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (!self || !self->channel) return;
        self->sampleLimit();
        bool channelCameUp = false;
        if (__atomic_exchange_n(&self->channelChanged, 0u, __ATOMIC_ACQ_REL)) {
            /* I5-2: take one coherent lock-protected snapshot of (up, lost, gen, epoch) and retire ONLY old-gen RX. */
            IOSimpleLockLock(self->ringLock);
            const bool up = (self->ringChannelUp != 0u && self->ringChannelEpoch != 0u);
            const bool lost = (self->ringChannelLost != 0u);
            self->ringChannelLost = 0u;
            const uint32_t snapGen = self->channelGen;
            const uint64_t snapEpoch = up ? self->ringChannelEpoch : 0u;
            self->activeChannelGen = snapGen;
            while (self->ringCount && self->ring[self->ringHead].gen != snapGen) {
                self->ringHead = (self->ringHead + 1) % kRing;
                self->ringCount--;
            }
            if (!up) {
                while (self->ringCount && self->ring[self->ringHead].gen == snapGen) {
                    self->ringHead = (self->ringHead + 1) % kRing;
                    self->ringCount--;
                }
            }
            IOSimpleLockUnlock(self->ringLock);

            const bool before = self->wasUp;
            if (lost || (!up && before)) {
                /* I5-8: on coalesced down+up (lost && up), preserve retry budget & bypass context WITHOUT
                 * publishing a transient CHANNEL_DOWN terminal status to PM! */
                (void)self->retireUnsent();
                if (up) sheng_bat_sleep_save_on_reconnect(&self->sleepState, &self->bm);
                else sheng_bat_sleep_on_channel_down(&self->sleepState, &self->bm);
                self->request->cancelTimeout();
                self->authTimer->cancelTimeout();
                if (self->ucsiTimer) self->ucsiTimer->cancelTimeout();
                if (self->panTimer) self->panTimer->cancelTimeout();
                self->ucsiPending = false;
                self->panAcked = false;
                self->panAttempts = 0;
                if (sheng_dp_altmode_reset_link) sheng_dp_altmode_reset_link();
                if (self->acDebounceTimer) self->acDebounceTimer->cancelTimeout();
                self->acDebounceArmed = false;
                if (self->chargeThermalTimer) self->chargeThermalTimer->cancelTimeout();
                self->chargeThermalArmed = false;
                self->lastCtMs = 0;
                sheng_ct_prepare_sleep(&self->chargeThermal);
                self->acDebounce.drop_pending = 0; self->acDebounce.confirms = 0;
                self->lastSmartChgMode = self->lastSmartChgPct = 0;
                self->lastChargeFaulted = false;
                sheng_battmgr_reconnect(&self->bm);
                self->bm.sleep_freeze_enable = self->sleepState.sleeping ? 1u : 0u;
                sheng_charge_auth_init(&self->auth, self->chargeAuthEnabled ? &kChargeCrypto : nullptr);
                self->cableKnown = self->usbDisconnected = false;
                self->bm.sdp_limit_ua = self->sdpLimit;
                self->wasUp = false;
                self->activeChannelEpoch = 0u;
                self->inFlightReqId = 0u;
                self->inFlightTempWakeGen = 0u;
                self->requestOrigDeadlineMs = 0;
                self->logTerminalSleepIfNeeded();
            }
            if (up && (!before || lost)) {
                self->wasUp = true;
                self->activeChannelEpoch = snapEpoch;
                channelCameUp = true;
            }

        }
        /* I5: sync physical channel_up into sleepState BEFORE sync_pm() so coalesced channelCameUp +
         * WillSleep never publishes a spurious transient CHANNEL_DOWN terminal status. */
        sheng_bat_sleep_set_channel_up(&self->sleepState, self->wasUp ? 1u : 0u);
        /* I8-B: a fresh sleep generation must not inherit a stale historical charge_limit_faulted. */
        {
            const uint64_t desired = __atomic_load_n(&self->sleepState.pm_desired, __ATOMIC_ACQUIRE);
            const uint64_t dGen = (desired >> 1) & SHENG_BAT_SLEEP_GEN_MASK;
            if ((desired & 1u) != 0u && dGen != self->sleepState.applied_gen &&
                self->userLimit == 0u && self->bm.charge_limit_faulted != 0u) {
                /* I5-6C: allow new sleep gen to proceed, but retain unknown hardware bypass state until BmSmartChg==0. */
                self->sleepState.bypass_ctx = SHENG_BAT_BYPASS_CTX_FAILED;
                self->sleepState.bypass_reconnected = 1u;
                sheng_battmgr_clear_charge_limit_fault(&self->bm);
                self->lastChargeFaulted = false;
            }
        }
        /* B8-1: synchronize current user charge-limit source BEFORE sync_pm() so coalesced
         * manual-limit removal + WillSleep (or manual-limit set while disconnected) never sees stale state! */
        self->syncChargeLimit();
        /* Always synchronize PM sleep/wake state BEFORE replaying GLINK reconnect so a coalesced
         * HasPoweredOn/WillNotSleep prevents emitting a stale sleep release on the new channel. */
        uint64_t cancelledGen = 0;
        const uint64_t nowMs = chargeNowMs();
        const uint32_t pmAct = sheng_bat_sleep_sync_pm(&self->sleepState, &self->bm, &self->chargeThermal,
                                                       nowMs, self->bypassClearState(), &cancelledGen);
        // A policy change can race a DSP-side drop. The ticket distinguishes
        // that case from a request already visible to the remote.
        if ((cancelledGen != 0u || (pmAct & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP)) && self->channel) {
            const uint64_t keepTag = self->sleepState.sleeping ? self->sleepState.applied_gen : 0u;
            int curCancelled = 0;
            sheng_adsp_cancel_other_tags(self->channel, keepTag, self->inFlightReqId, &curCancelled);
            if (curCancelled || sheng_adsp_result(&self->tx) == SHENG_TX_DROPPED) (void)self->retireUnsent();
        }
        self->logTerminalSleepIfNeeded();
        if (pmAct & SHENG_BAT_SLEEP_ACT_ENTERED_SLEEP) {
            self->systemSleeping = true;
            self->updateChargeThermalTimer(false);
            self->lastCtMs = 0;
            if (self->wasUp) {
                /* I8-C: revoke any pending automatic bypass enable BEFORE the first sleep pump()! */
                self->syncChargeLimit();
                if (self->chargeThermalEnabled) {
                    self->lastCtLevel = 0;
                    self->lastCtFccMa = SHENG_CT_FCC_DEFAULT_UA / 1000u;
                    self->recordChargeThermalStats();
                }
                /* I6-A + M1: shorten in-flight request for both chargeThermalEnabled and bypass-only
                 * without ever extending an existing shorter original deadline. */
                if ((self->chargeThermalEnabled || self->sleepState.bypass_needed) &&
                    (self->auth.pending || sheng_battmgr_busy(&self->bm))) {
                    self->request->setTimeoutMS(sheng_bat_sleep_shorten_timeout_ms(
                        &self->sleepState, nowMs, self->requestOrigDeadlineMs, kRequestMs));
                }
                self->pump();
            }
            self->evaluateSleepState();
        } else if (pmAct & SHENG_BAT_SLEEP_ACT_WOKE) {
            self->systemSleeping = false;
            self->lastCtMs = 0;
            /* M1: restore shortened request deadline; if original deadline already passed, fire immediately! */
            if ((self->auth.pending || sheng_battmgr_busy(&self->bm)) && self->requestOrigDeadlineMs != 0u) {
                if (self->requestOrigDeadlineMs <= nowMs) {
                    self->request->setTimeoutMS(1);
                } else {
                    const uint64_t rem = self->requestOrigDeadlineMs - nowMs;
                    self->request->setTimeoutMS(rem > kRequestMs ? kRequestMs : (uint32_t)rem);
                }
            }
            if (self->wasUp) {
                if (self->auth.state == ChargeDone || self->auth.state == ChargeFailed)
                    self->auth.due_ms = nowMs;
                if (sheng_dp_altmode_start && self->panTimer && !self->panAcked) {
                    self->panAttempts = 0;
                    self->panTimer->setTimeoutMS(kPanInitialDelayMs);
                }
                self->syncChargeLimit();
                if (self->chargeThermalEnabled && self->lastExternal == 1)
                    self->stepChargeThermal(true);
                sheng_battmgr_refresh(&self->bm, 1);
                self->observeCable();
                self->updateChargeThermalTimer(self->lastExternal == 1);
                self->pump();
                self->refresh->setTimeoutMS(self->refreshIntervalMs());
            }
        }
        if (channelCameUp) {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            self->ensureSleepInterest();
#endif
            const int attached = __atomic_load_n(&gKeyboardAttached, __ATOMIC_ACQUIRE);
            if (attached >= 0) sheng_battmgr_keyboard(&self->bm, attached);
            self->syncChargeLimit();
            native_battery_stats[0] = self->published ? 4 : 3;
            uint8_t enable[SHENG_BATTMGR_ENABLE_BYTES];
            self->sendEpoch(enable, sheng_battmgr_enable_request(enable));
            if (sheng_dp_altmode_start && self->panTimer) {
                self->panAcked = false;
                self->panAttempts = 0;
                self->panTimer->setTimeoutMS(kPanInitialDelayMs);
            }
            if (qcom_ucsi_start && self->ucsiDelayMs) {self->ucsiPending = true; self->ucsiTimer->setTimeoutMS(self->ucsiDelayMs);}
            else if (qcom_ucsi_start) self->ucsiSend(qcom_ucsi_start(self->ucsiOut));
            sheng_bat_sleep_on_channel_up(&self->sleepState, &self->bm, chargeNowMs());
            self->logTerminalSleepIfNeeded();
            sheng_battmgr_refresh(&self->bm, 1);
            self->pump();
            self->refresh->setTimeoutMS(kRefreshMs);
        }
        if (__atomic_exchange_n(&gPanReenablePending, 0u, __ATOMIC_ACQ_REL)) {
            if (self->wasUp && sheng_dp_altmode_start && self->panTimer) {
                self->panAcked = false;
                self->panAttempts = 0;
                self->panTimer->setTimeoutMS(20);
            }
        }
        const int attached = __atomic_load_n(&gKeyboardAttached, __ATOMIC_ACQUIRE);
        if (self->wasUp) {
            if (attached >= 0) sheng_battmgr_keyboard(&self->bm, attached);
            self->syncChargeLimit();
            self->evaluateSleepState();
            self->pump();
        }
        for (;;) {
            uint8_t data[kMessage];
            uint32_t length = 0;
            uint32_t slotGen = 0;
            uint64_t submitted = 0;
            bool genMoved = false;
            IOSimpleLockLock(self->ringLock);
            if (self->channelGen != self->activeChannelGen) {
                genMoved = true;
            } else if (self->ringCount) {
                auto &slot = self->ring[self->ringHead];
                length = slot.length;
                slotGen = slot.gen;
                submitted = slot.submitted;
                memcpy(data, slot.data, length);
                self->ringHead = (self->ringHead + 1) % kRing;
                self->ringCount--;
            }
            IOSimpleLockUnlock(self->ringLock);
            if (genMoved || !length) break;
            if (slotGen != self->activeChannelGen) continue;
            if (qcom_ucsi_receive && length >= 4 && (data[0] | data[1] << 8 | data[2] << 16 | (uint32_t)data[3] << 24) == 32779u) {
                self->ucsiSend(qcom_ucsi_receive(data, length, self->ucsiOut));
                self->observeCable();
                self->pump();
                continue;
            }
            if (sheng_dp_altmode_receive && length >= 4 &&
                ((uint32_t)data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24)) == 32780u) {
                const uint32_t reply = sheng_dp_altmode_receive(data, length, self->ucsiOut);
                if (sheng_dp_altmode_is_acked && sheng_dp_altmode_is_acked()) {
                    self->panAcked = true;
                    if (self->panTimer) self->panTimer->cancelTimeout();
                }
                if (reply && reply <= kMessage && self->channel)
                    self->sendEpoch(self->ucsiOut, reply);
                continue;
            }
            // Preserve arrival ordering even if the next request submits before RX consumption.
            if (!self->submittedReply(submitted) &&
                !(length >= 12 && (data[8] == SHENG_BATTMGR_OP_NOTIFICATION ||
                  data[8] == SHENG_BATTMGR_OP_REQUEST_NOTIFICATION) && !data[9] && !data[10] && !data[11])) continue;
            if (sheng_charge_auth_receive(&self->auth, data, length, chargeNowMs())) {
                self->finishRequest();
                if (self->auth.state == ChargeDiagnostics && !self->auth.diagnostic_cursor)
                    sheng_battmgr_refresh(&self->bm, 1);
                self->handle(BmAnswer);
                continue;
            }
            const bool onlineReply = self->bm.in_flight && self->bm.cursor == BmUsbOnline;
            const bool tempReply = self->bm.in_flight && self->bm.cursor == BmTemperature;
            const int result = sheng_battmgr_receive(&self->bm, data, length);
            if (tempReply && (result == BmAnswer || result == BmCycleDone) && ((self->bm.valid >> BmTemperature) & 1u) &&
                self->sleepState.wake_fresh_temp_needed &&
                self->inFlightTempWakeGen == self->sleepState.wake_temp_req_gen &&
                self->bm.temp_get_late == 0u) {
                /* I4-10: only clear freshness after a verified in-range sample for this wake gen. */
                ShengBatterySnapshot snap{};
                sheng_battmgr_snapshot(&self->bm, &snap);
                if (snap.temperature_valid) {
                    self->sleepState.wake_fresh_temp_needed = 0u;
                    if (self->chargeThermalEnabled && self->lastExternal == 1 && !self->systemSleeping &&
                        sheng_bat_sleep_allows_normal_thermal(&self->sleepState)) {
                        self->stepChargeThermal(true);
                        self->syncChargeLimit();
                    }
                }
            }
            if (onlineReply && (result == BmAnswer || result == BmCycleDone) && (self->bm.valid >> BmUsbOnline) & 1) {
                self->usbDisconnected = self->bm.value[BmUsbOnline] == 0;
                if (self->usbDisconnected) {
                    sheng_charge_auth_observe(&self->auth, 0, 0, chargeNowMs());
                    self->retireCancelledAuth();
                    self->authTimer->cancelTimeout();
                }
            }
            if (result == BmAnswer || result == BmCycleDone) self->finishRequest();
            self->handle(result);
        }
    }
    static void requestAction(OSObject *owner, IOTimerEventSource *) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (!self || !self->wasUp) return;
        const uint32_t before = self->bm.cycles_done;
        if (!self->inFlightReqId || self->retireUnsent()) {
            self->handle(self->bm.cycles_done != before ? BmCycleDone : BmAnswer);
            return;
        }
        self->finishRequest();
        // These replies carry no unique wire token. Fence the next request.
        if (self->auth.pending || self->bm.suspend_in_flight >= 0 ||
            self->bm.keyboard_in_flight >= 0 || self->bm.limit_in_flight)
            self->bm.get_resync_needed = 1;
        if (self->auth.pending) {
            sheng_charge_auth_timeout(&self->auth, chargeNowMs());
            self->handle(BmAnswer);
            return;
        }
        sheng_battmgr_timeout(&self->bm);
        self->handle(self->bm.cycles_done != before ? BmCycleDone : BmAnswer);
    }
    static void refreshAction(OSObject *owner, IOTimerEventSource *sender) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (!self || !self->wasUp) return;
        self->syncChargeLimit();
        sheng_battmgr_refresh(&self->bm, ++self->refreshes % kSlowEvery == 0);
        self->handle(BmAnswer);
        sender->setTimeoutMS(self->refreshIntervalMs());
    }
    static void authAction(OSObject *owner, IOTimerEventSource *) {
        ShengBattery *self = OSDynamicCast(ShengBattery, owner);
        if (self && self->wasUp) self->handle(BmAnswer);
    }

public:
    bool startBattery() {
        sheng_battmgr_init(&bm);
        sheng_battmgr_ac_debounce_init(&acDebounce);
        sheng_ct_init(&chargeThermal);
        uint32_t authentication = 1;
        PE_parse_boot_argn("charge-auth", &authentication, sizeof authentication);
        chargeAuthEnabled = authentication != 0;
        static const char kArgThermalBypass[] SHENG_BAT_DC = "battery-thermal-bypass";
        uint32_t thermalBypass = 1;
        PE_parse_boot_argn(kArgThermalBypass, &thermalBypass, sizeof thermalBypass);
        thermalBypassEnabled = thermalBypass != 0;
        static const char kArgChargeThermal[] SHENG_BAT_DC = "charge-thermal";
        uint32_t chargeThermalArg = 1;
        PE_parse_boot_argn(kArgChargeThermal, &chargeThermalArg, sizeof chargeThermalArg);
        chargeThermalEnabled = chargeThermalArg != 0;
        sheng_bat_sleep_init(&sleepState, chargeThermalEnabled ? 1u : 0u);
        sleepState.policy_lock = sheng_adsp_policy_lock;
        sleepState.policy_unlock = sheng_adsp_policy_unlock;
        sleepState.limit_version = &gLimitVersion;
        sheng_charge_auth_init(&auth, chargeAuthEnabled ? &kChargeCrypto : nullptr);
        uint32_t ma = 0;
        if (PE_parse_boot_argn("usb-sdp-ma", &ma, sizeof ma)) bm.sdp_limit_ua = ma > 3000 ? 3000000u : ma * 1000u;
        sdpLimit = bm.sdp_limit_ua;
        uint32_t delay = 0;
        if (PE_parse_boot_argn("ucsi-delay", &delay, sizeof delay)) ucsiDelayMs = delay > 600 ? 600000u : delay * 1000u;
        loop = IOWorkLoop::workLoop();
        ringLock = IOSimpleLockAlloc();
        inbox = IOInterruptEventSource::interruptEventSource(this, &ShengBattery::inboxAction);
        request = IOTimerEventSource::timerEventSource(this, &ShengBattery::requestAction);
        refresh = IOTimerEventSource::timerEventSource(this, &ShengBattery::refreshAction);
        ucsiTimer = IOTimerEventSource::timerEventSource(this, &ShengBattery::ucsiTick);
        panTimer = IOTimerEventSource::timerEventSource(this, &ShengBattery::panAction);
        authTimer = IOTimerEventSource::timerEventSource(this, &ShengBattery::authAction);
        acDebounceTimer = IOTimerEventSource::timerEventSource(this, &ShengBattery::acDebounceAction);
        chargeThermalTimer = IOTimerEventSource::timerEventSource(this, &ShengBattery::chargeThermalAction);
        if (!loop || !ringLock || !inbox || !request || !refresh || !ucsiTimer || !panTimer || !authTimer ||
            !acDebounceTimer || !chargeThermalTimer ||
            loop->addEventSource(inbox) != kIOReturnSuccess ||
            loop->addEventSource(request) != kIOReturnSuccess || loop->addEventSource(refresh) != kIOReturnSuccess ||
            loop->addEventSource(ucsiTimer) != kIOReturnSuccess || loop->addEventSource(panTimer) != kIOReturnSuccess ||
            loop->addEventSource(authTimer) != kIOReturnSuccess ||
            loop->addEventSource(acDebounceTimer) != kIOReturnSuccess ||
            loop->addEventSource(chargeThermalTimer) != kIOReturnSuccess)
            return false;
        native_battery_stats[0] = 1;
        const ShengAdspClient client = {&ShengBattery::dspState, &ShengBattery::dspReceive};
        channel = sheng_adsp_channel("PMIC_RTR_ADSP_APPS", 1024, 16, 0, &client, this);
        if (!channel) return false;
        sheng_adsp_set_tag_guard(channel, &sleepState.pm_desired, kNormalWriteTag);
        native_battery_stats[0] = 2;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        ensureSleepInterest();
#endif
        __atomic_store_n(&gKeyboardInbox, inbox, __ATOMIC_RELEASE);
        __atomic_store_n(&gBatteryInstance, this, __ATOMIC_RELEASE);
        inbox->interruptOccurred(nullptr, nullptr, 0);  // replay a cover state received before this service started
        return true;
    }
    uint32_t quiesceSleep() {
        const uint64_t gen = sheng_bat_sleep_request_sleep(&sleepState, chargeNowMs());
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
        const uint64_t deadline = sheng_bat_sleep_deadline_ms(&sleepState);
        uint32_t st = sheng_bat_sleep_quiesce_poll(&sleepState, gen);
        while (!sheng_bat_sleep_is_terminal(st)) {
            const uint64_t now = chargeNowMs();
            if (now >= deadline) {
                st = sheng_bat_sleep_mark_expired(&sleepState, gen);
                if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
                break;
            }
            const uint64_t rem = deadline - now;
            IOSleep(rem < 10u ? (uint32_t)rem : 10u);
            st = sheng_bat_sleep_quiesce_poll(&sleepState, gen);
        }
        if (st == SHENG_BAT_SLEEP_FAILED || st == SHENG_BAT_SLEEP_TIMED_OUT ||
            st == SHENG_BAT_SLEEP_CHANNEL_DOWN) {
            IOLog("sheng battery: sleep quiesce finished with %s (gen=%llu)\n",
                  sheng_bat_sleep_status_name(st), (unsigned long long)gen);
        }
        return st;
    }

    void wakeSleep() {
        sheng_bat_sleep_request_wake(&sleepState);
        if (inbox) inbox->interruptOccurred(nullptr, nullptr, 0);
    }
};
OSDefineMetaClassAndStructors(ShengBattery, IOPMPowerSource)

// Called by BatteryProbe.cpp once this file's classes are registered.
extern "C" void sheng_battery_start(void) {
    ShengBattery *battery = OSTypeAlloc(ShengBattery);
    if (!battery || !battery->init() || !battery->attach(IOService::getPlatform())) {
        if (battery) battery->release();
        native_battery_stats[0] = -1;
        return;
    }
    if (!battery->startBattery()) {
        native_battery_stats[0] = native_battery_stats[0] > 0 ? -native_battery_stats[0] - 1 : -1;
        battery->detach(IOService::getPlatform());
        battery->release();
        return;
    }
    battery->release();  // the platform's attachment keeps it
}

// Nonblocking handoff; PMIC requests stay on the battery work loop and share its one-request queue.
extern "C" void sheng_battery_keyboard_attached(int attached) {
    __atomic_store_n(&gKeyboardAttached, attached ? 1 : 0, __ATOMIC_RELEASE);
    IOInterruptEventSource *event = __atomic_load_n(&gKeyboardInbox, __ATOMIC_ACQUIRE);
    if (event) event->interruptOccurred(nullptr, nullptr, 0);
}

extern "C" void sheng_battery_write_charge_limit(uint32_t pct) {
    if (!&sheng_charge_limit_pct) return;
    // Before registration there is no FIFO or PM publisher to serialize with.
    const bool live = __atomic_load_n(&gKeyboardInbox, __ATOMIC_ACQUIRE) != nullptr;
    if (live) sheng_adsp_policy_lock();
    __atomic_store_n(&sheng_charge_limit_pct, pct, __ATOMIC_RELEASE);
    __atomic_fetch_add(&gLimitVersion, 1u, __ATOMIC_RELEASE);
    if (live) sheng_adsp_policy_unlock();
}

// Nonblocking poke when kern.unixnu_charge_limit changes at runtime so the work loop evaluates immediately.
extern "C" void sheng_battery_charge_limit_refresh(void) {
    IOInterruptEventSource *event = __atomic_load_n(&gKeyboardInbox, __ATOMIC_ACQUIRE);
    if (event) event->interruptOccurred(nullptr, nullptr, 0);
}

// Nonblocking poke from ShengDp (kern.unixnu_dp_ctrl=1) to re-send ALTMODE_PAN_EN over PMIC GLINK.
extern "C" void sheng_battery_pan_reenable(void) {
    __atomic_store_n(&gPanReenablePending, 1u, __ATOMIC_RELEASE);
    IOInterruptEventSource *event = __atomic_load_n(&gKeyboardInbox, __ATOMIC_ACQUIRE);
    if (event) event->interruptOccurred(nullptr, nullptr, 0);
}

// Called synchronously from ShengSleep on kIOMessageSystemWillSleep so thermal throttling & automatic bypass clear before CPUs halt.
extern "C" void sheng_battery_sleep_quiesce(void) {
    ShengBattery *bat = __atomic_load_n(&gBatteryInstance, __ATOMIC_ACQUIRE);
    if (!bat) return;
    (void)bat->quiesceSleep();
}

// Symmetric wake/cancel hook called from ShengSleep on WillNotSleep & HasPoweredOn so battery
// sleep state always recovers even if registerSleepWakeInterest() failed.
extern "C" void sheng_battery_sleep_wake(void) {
    ShengBattery *bat = __atomic_load_n(&gBatteryInstance, __ATOMIC_ACQUIRE);
    if (!bat) return;
    bat->wakeSleep();
}

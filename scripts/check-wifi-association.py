#!/usr/bin/env python3
"""Exercise production Apple80211, station ownership, scan and platform-sleep paths."""
from pathlib import Path
import hashlib
import json
import subprocess

root = Path(__file__).resolve().parents[1]
out = root / 'build/wifi-association'
out.mkdir(parents=True, exist_ok=True)
source = (root / 'package/WifiNet.cpp').read_text()
probe = (root / 'package/WifiProbe.cpp').read_text()
step_start = probe.index('int busy = 1;', probe.index('for (uint64_t n = 0;; ++n) {'))
step_body = probe[step_start:probe.index('const uint64_t stepNs =', step_start)]


def section(start, end):
    return source.split(start, 1)[1].split(end, 1)[0]


types = 'struct assoc_parameters {' + section('struct assoc_parameters {', 'struct link_event')
assertions = 'static_assert(sizeof(assoc_parameters)' + section(
    'static_assert(sizeof(assoc_parameters)', 'static_assert(sizeof(channels_list)')
decoder = 'int copy_in(' + section('int copy_in(', 'unsigned gResultsShown;')
join = 'int associate(apple80211req &rq) {' + section('case kAssociate: {', 'case kDisassociate:')
events = section('// events\n', 'using channel')
link_type = 'struct link_event {' + section('struct link_event {', 'static_assert(sizeof(scan_result)')
notifications = 'void post_event(' + section('void post_event(', '// ---- what the module tells us ----')
station_gate = 'static thread_t gStationOwner;' + section('static thread_t gStationOwner;', 'namespace {')
submission = 'bool lock_station_submission()' + section('bool lock_station_submission()', 'bool gKeepJoin;')
callbacks = 'void on_scan_done(' + section('void on_scan_done(', '// What the address configuration exchanges')
sleep_runtime = ('bool sleep_radio_held() {' + section('bool sleep_radio_held() {', 'bool system_sleeping() {') +
                 'bool platform_sleep_active() {' + section('bool platform_sleep_active() {', '}  // namespace'))
auto_join = 'void autoJoin(' + section('void autoJoin(', '}  // namespace')
power = 'int power(apple80211req &rq) {' + section('case kPower: {', 'case kScanReq:')
power_get = 'int power_get(apple80211req &rq) { nw_wifi_status st; visible_status(st); uint32_t w[6]{}; w[0]' + section('case kPower: w[0]', 'case kState:') + '}\n'
scan = 'int scan(apple80211req &rq, uint32_t type = kScanReq) { struct Out { uint8_t raw[5120]; } out{}; nw_wifi_status st; visible_status(st);' + section('case kScanReq: case kScanReqMultiple: {', 'case kAssociate:')
auth = 'int auth(apple80211req &rq) { uint32_t w[4]{}; w[0]' + section('case kAuthType: w[0]', 'case kPowerSave:') + '}\n'
ps_helper = 'uint32_t effective_power_save()' + section('uint32_t effective_power_save()', 'int map_state(')
ps_set = 'int powersave_set(apple80211req &rq) {' + section('case kPowerSave: {', 'case kScanCacheClear:') + '\n'
cipher_key_set = 'int cipher_key_set(apple80211req &rq) {' + section('case kCipherKey: {', 'case kLocale:') + '\n'
ps_get = 'int powersave_get(apple80211req &rq) { return answer_value(' + section('case kPowerSave: return answer_value(', 'case kCardCaps:') + '}\n'
vif_set = 'int virtual_if_state_set(apple80211req &rq) {' + section('case kVirtualIfState: {', 'case kProtocolCleanupComplete:') + '\n'
cleanup_set = 'int protocol_cleanup_set(apple80211req &rq) {' + section('case kProtocolCleanupComplete: {', 'default: return EOPNOTSUPP;') + '\n'
channels_info_get = 'int channels_info_get(apple80211req &rq) {' + section('case kChannelsInfo: {', 'case kDeviceTypeInDhcpAllow:') + '\n'
dhcp_allow_get = 'int dhcp_allow_get(apple80211req &rq) {' + section('case kDeviceTypeInDhcpAllow: {', 'case kConnectionId:') + '\n'
conn_id_get = 'int connection_id_get(apple80211req &rq) { nw_wifi_status st; visible_status(st);' + section('case kConnectionId: {', 'default: return EOPNOTSUPP;\n  }\n}') + '\n'

prefix = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cerrno>
#include <cstdio>
#include <vector>
#include "nw_abi.h"
#include "WifiScan.h"
#include "ShengWifiSleepGate.h"
#include "ShengWifiSleepLink.h"
#include "WifiScanPolicy.h"
#define SHENG_POWER_POLICY_IMPL 1
#include "ShengPowerPolicy.h"
volatile uint32_t sheng_power_mode = SHENG_PM_AUTO;
static volatile uint32_t gPowerSaveMode;
static uint64_t gLastPsScanMs;
static uint64_t mock_now_ms = 100000;
static int mock_bss_count, pool_trims;
static void nw_wifi_buffer_pool_trim_mock() { ++pool_trims; }
#define nw_wifi_buffer_pool_trim nw_wifi_buffer_pool_trim_mock
using test_user_addr_t = uintptr_t;
#define user_addr_t test_user_addr_t
struct apple80211req { uint32_t req_len; user_addr_t req_data; uint32_t req_kernel = 0; int32_t req_val = 0; };
static bool copy_fault, gUserJoin, gKeyed, gKeepJoin, had_bssid, had_key;
static uint32_t gAuthUpper;
static bool gExternalEap;
static int ent_calls, pmk_calls;
static uint8_t last_pmk[32];
static bool auto_network;
static int nw_wifi_bss_get_mock(int i, nw_bss_info *b) {
    if (!auto_network || i) return -1;
    *b = {}; b->ssid_len = 7; memcpy(b->ssid, "AutoNet", 7); return 0;
}
using thread_t = void *;
using wait_result_t = int;
static int caller, worker;
static thread_t running = &caller;
static thread_t current_thread() { return running; }
static void thread_terminate(thread_t) {}
static void log_busy() {}
static void PE_parse_boot_argn(const char *name, uint32_t *mode, size_t) {
    assert(!strcmp(name, "wifi-aj")); *mode = 2;
}
static int sheng_wifi_file(const char *, const uint8_t **file, size_t *length) {
    static const uint8_t data[] = "AutoNet\n";
    *file = data; *length = sizeof(data) - 1; return 0;
}
#define nw_wifi_bss_get nw_wifi_bss_get_mock
static sheng_wifi_air gAir;
static uint64_t gLinkUpMs;
static uint64_t continuous_ms() { return mock_now_ms; }
static constexpr uint32_t kScanReq = 10, kScanTypeCached = 3;
static bool gPower = true, gHwPowerOn = true, gLinkSuppressed, gAssocModern, gJoinPending;
static volatile uint32_t gPowerSubmitLock, gSuppLock, gLinkSuppressedGen, gScanState;
static inline bool power_enabled() { return __atomic_load_n(&gPower, __ATOMIC_ACQUIRE); }
static inline void power_lock() {
    assert(!gSuppLock && !gPowerSubmitLock && running != &worker); gPowerSubmitLock = 1;
}
static inline void power_unlock() { assert(gPowerSubmitLock && !gSuppLock); gPowerSubmitLock = 0; }
static inline void supp_lock() { assert(!gSuppLock); gSuppLock = 1; }
static inline void supp_unlock() { assert(gSuppLock); gSuppLock = 0; }
static inline bool scan_active() { return (__atomic_load_n(&gScanState, __ATOMIC_ACQUIRE) & 1u) != 0u; }
static uint64_t gLinkSuppressedMs;
static constexpr uint64_t kLinkSuppressedMaxMs = 10000;
static bool sleeping_now, recover_fail;
static int sleep_recoveries;
static sheng_wifi_sleep_gate gSleepGate;
static uint32_t gSleepApplied, gSleepRadioHeld, gSleepSuppressedGen, gSleepScanState;
static bool gSleepRadioOff;
static int gSleepLink;
#define sleep_held gSleepRadioHeld
#define sleep_target_now gSleepGate.desired
static bool system_sleeping() { return sleeping_now; }
static bool wifiM3Available() { return true; }
static int link_l2_mock(int enter) {
    if (!enter) ++sleep_recoveries;
    return recover_fail ? -1 : 0;
}
static int (*sheng_wifi_link_l2)(int) = link_l2_mock;
static void (*sheng_wifi_link_note_m3)(int) = nullptr;
static uint32_t sheng_wifi_sleep_off_enabled = 2, sheng_wifi_sleep_stats[6];
static int m3_state, enters, exits;
static bool hold_enter, hold_exit;
extern "C" int nw_wifi_m3_request(int enter) {
    assert(m3_state != NW_M3_BUSY);
    if (enter) { assert(gPowerSubmitLock); ++enters; m3_state = hold_enter ? NW_M3_BUSY : NW_M3_SUSPENDED; }
    else { ++exits; m3_state = hold_exit ? NW_M3_BUSY : NW_M3_AWAKE; }
    return 0;
}
extern "C" int nw_wifi_m3_state() { return m3_state; }
static uint32_t gConnectionId, gLastCleanedConnectionId;
static uint32_t gVirtualIfState[5];
static int gAssocResult, calls, connect_error;
extern "C" int nw_wifi_connect_enterprise(const uint8_t *, size_t, const uint8_t *) { ent_calls++; return connect_error; }
extern "C" int nw_wifi_set_pmk(const uint8_t *pmk, size_t len) {
    pmk_calls++;
    if (pmk && len >= 32) memcpy(last_pmk, pmk, 32);
    return 0;
}
static int disconnects;
enum Slot { Empty, Disconnect, Join, Scan };
static Slot ui;
static bool radio_pending, radio_enabled = true, teardown_active, hold_disconnect;
static void (*radio_drain_hook)();
static bool scan_waiting, ack_pending, join_waiting;
static unsigned sleep_ms, scans_queued, scans_merged, scans_acked;
static nw_wifi_status physical;
static void nw_wifi_status_get_mock(nw_wifi_status *st) { *st = physical; }
static void clear_connection() {
    physical = {}; physical.state = radio_enabled ? NW_STA_IDLE : NW_STA_OFF;
    join_waiting = false;
}
static void cancel_scan() {
    if (scan_waiting) ack_pending = true;
    scan_waiting = false;
}
static void nw_wifi_disconnect_mock() {
    ++disconnects; ui = Disconnect; clear_connection(); cancel_scan();
}
static int nw_wifi_teardown_pending_mock() {
    if (teardown_active && running == &caller) assert(gPowerSubmitLock && gSuppLock);
    const bool pending = radio_pending || teardown_active || ui == Disconnect;
    if (radio_pending && radio_drain_hook) radio_drain_hook();
    return pending;
}
static int power_calls, last_power;
static void (*power_on_hook)(bool submitted);
static void nw_wifi_power_mock(int enabled) {
    assert(gPowerSubmitLock && (!enabled || m3_state == NW_M3_AWAKE));
    if (enabled && power_on_hook) power_on_hook(false);
    power_calls++; last_power = enabled; radio_enabled = enabled; radio_pending = true;
    ui = Empty; cancel_scan(); clear_connection();
    if (enabled && power_on_hook) power_on_hook(true);
}
static void (*sheng_wifi_awdl_radio_power)(int) = nullptr;
static void sheng_wifi_wake() {}
static unsigned gScanCursor, gResultsShown, scan_calls;
static int scan_error; static bool scan_inject_disconnect;

static constexpr int kMillisecondScale = 1;

using thread_call_t = void *;
using thread_call_param_t = void *;
static void *thread_call_allocate(void (*)(void *, void *), void *) { return reinterpret_cast<void *>(1); }
static void clock_interval_to_deadline(unsigned, int, uint64_t *value) { *value = 1; }
static void thread_call_enter_delayed(void *, uint64_t) {}
static bool async_queued;
static void thread_call_enter(void *tc) { assert(tc && !gSuppLock); async_queued = true; }
static int nw_wifi_bss_count_mock() { return mock_bss_count; }
static void (*scan_hook)();
static int nw_wifi_scan_mock(const uint8_t *, size_t length) {
    assert(length <= 32 && gPowerSubmitLock); ++scan_calls;
    if (scan_error || !radio_enabled) return -1;
    if (scan_inject_disconnect) { ui = Disconnect; scan_inject_disconnect = false; }
    if (scan_waiting) ++scans_merged;
    else if (ui == Empty || ui == Scan) { ++scans_queued; ui = Scan; scan_waiting = true; }
    else { ++scans_acked; ack_pending = true; }
    if (scan_hook) scan_hook();
    return 0;
}
#define nw_wifi_scan nw_wifi_scan_mock
#define nw_wifi_bss_count nw_wifi_bss_count_mock
static int nw_wifi_scan_frequencies_mock(const uint8_t *ssid, size_t length, const uint32_t *, size_t) {
    return nw_wifi_scan_mock(ssid, length);
}
#define nw_wifi_scan_frequencies nw_wifi_scan_frequencies_mock
static void (*sleep_hook)();
static void IOSleep(unsigned ms) {
    assert(!gPowerSubmitLock && !gSuppLock && running != &worker);
    sleep_ms += ms;
    if (sleep_hook) sleep_hook();
    if (!radio_drain_hook) radio_pending = false;
    if (ui == Disconnect && !hold_disconnect) { clear_connection(); ui = Empty; }
}
#define nw_wifi_status_get nw_wifi_status_get_mock
#define nw_wifi_disconnect nw_wifi_disconnect_mock
#define nw_wifi_teardown_pending nw_wifi_teardown_pending_mock
#define nw_wifi_power nw_wifi_power_mock
// Stand-ins for the BSD event sink; production event serialization runs below.
static int gIf = 1;
static constexpr unsigned IFF_RUNNING = 0x40;
static constexpr unsigned KEV_VENDOR_APPLE = 1, KEV_NETWORK_CLASS = 1, KEV_DL_SUBCLASS = 2;
static constexpr unsigned KEV_DL_LINK_ON = 16, KEV_DL_LINK_OFF = 17, IFNET_FAMILY_ETHERNET = 2;
static unsigned if_flags;
struct net_event_data { uint32_t if_family, if_unit; char if_name[16]; };
struct kev_msg {
    uint32_t vendor_code, kev_class, kev_subclass, event_code;
    struct { uint32_t data_length; void *data_ptr; } dv[5];
};
struct Event { uint32_t cls, code; std::vector<uint8_t> data; };
static std::vector<Event> sent;
static int ifnet_set_flags(int, unsigned flags, unsigned mask) {
    if_flags = (if_flags & ~mask) | (flags & mask); return 0;
}
static void (*event_hook)();
static int sheng_kev_post(kev_msg *msg) {
    assert(!gSuppLock);
    if (event_hook) event_hook();
    Event event{msg->kev_class, msg->event_code, {}};
    for (auto &v : msg->dv) {
      if (!v.data_length) break;
      auto p = static_cast<uint8_t *>(v.data_ptr); event.data.insert(event.data.end(), p, p + v.data_length);
    }
    sent.push_back(event); return 0;
}
static uint8_t seen_ssid[32], seen_bssid[6];
static char seen_key[64];
static size_t seen_ssid_length, seen_key_length;
static void log(int, const char *, ...) {}
static int copyin(user_addr_t src, void *dst, size_t size) {
    if (copy_fault) return EFAULT;
    memcpy(dst, reinterpret_cast<const void *>(src), size); return 0;
}
static int copy_out(const apple80211req &rq, const void *src, size_t size) {
    memcpy(reinterpret_cast<void *>(rq.req_data), src, rq.req_len < size ? rq.req_len : size); return 0;
}
static int answer_value(apple80211req &rq, uint32_t value) {
    if (rq.req_len == 0 || !rq.req_data) { rq.req_val = static_cast<int32_t>(value); return 0; }
    const uint32_t w[2] = { 1, value }; return copy_out(rq, w, sizeof w);
}
static void (*connect_hook)();
static int nw_wifi_connect_mock(const uint8_t *ssid, size_t length, const uint8_t *bssid,
                           const char *key, size_t key_length) {
    ++calls; seen_ssid_length = length; seen_key_length = key_length;
    assert(length <= sizeof seen_ssid && key_length <= sizeof seen_key);
    memcpy(seen_ssid, ssid, length); had_bssid = bssid != nullptr; had_key = key != nullptr;
    if (bssid) memcpy(seen_bssid, bssid, 6);
    if (key) memcpy(seen_key, key, key_length);
    assert(gPowerSubmitLock && gSuppLock);
    if (connect_hook) connect_hook();
    if (!connect_error) {
        cancel_scan(); ui = Join; clear_connection(); join_waiting = true;
        physical.state = NW_STA_AUTH; physical.ssid_len = length;
        memcpy(physical.ssid, ssid, length);
    }
    return connect_error;
}
#define nw_wifi_connect nw_wifi_connect_mock
'''
fixtures = r'''
static void (*step_hook)();
extern "C" int nw_wifi_step(void) {
    assert(running == &worker && gStationOwner == &worker);
    if (step_hook) step_hook();
    return 0;
}
static bool try_worker_step(void (*hook)()) {
    assert(running == &caller && !gStationOwner);
    running = &worker;
    step_hook = hook;
''' + step_body + r'''
    assert(!gStationOwner);
    running = &caller;
    return !busy;
}
static void worker_step(void (*hook)()) {
    assert(try_worker_step(hook));
}
static void drain_radio_on() {
    assert(radio_enabled && radio_pending && ui == Empty);
    radio_pending = false;
}
static void report_old_failure() {
    assert(!nw_wifi_teardown_pending() && ui == Empty);
    clear_connection();
    ui = Disconnect;
    hold_disconnect = true; // DISCONNECT event delivery fails.
    on_connect_done(NW_RES_REJECTED);
}
static void pause_power_on(bool submitted) {
    assert(gPowerSubmitLock && !gSuppLock);
    if (!submitted) return;
    // Pause after the driver write, before the board can publish the token.
    // A step admitted before power-on can still finish with its zero token.
    if (gStationOwner == &worker) {
        running = &worker;
        step_hook = drain_radio_on;
        assert(nw_wifi_step() == 0);
        sheng_wifi_station_leave();
        running = &caller;
    } else {
        (void)try_worker_step(drain_radio_on);
    }
    if (!radio_pending) (void)try_worker_step(report_old_failure);
}
static uint8_t wire[656];
static void put32(unsigned offset, uint32_t value) { memcpy(wire + offset, &value, 4); }
static apple80211req fixture(unsigned length, unsigned key_length, unsigned cipher) {
    memset(wire, 0, sizeof wire); calls = 0; copy_fault = false; connect_error = 0;
    gUserJoin = false; gKeyed = false; gPower = true; gHwPowerOn = true; gLinkSuppressed = false; gJoinPending = false; gActiveJoinAllowed = false;
    physical = {}; physical.state = NW_STA_IDLE; sent.clear(); disconnects = 0; if_flags = 0;
    ui = Empty; hold_disconnect = radio_pending = teardown_active = false; radio_enabled = true;
    gJoinPowerCycle = gPowerCycle; gLinkUpEstablished = gJoinIsAuto = false;
    gPowerOnPending = 0; gLastDisconnectMs = 0;
    scan_waiting = join_waiting = ack_pending = false; scan_mark_done(); sleep_ms = 0;
    // Fixed offsets from the legacy wire contract and 24A446 IO80211 disassembly.
    const bool modern = length == 656;
    put32(0, 1);
    put32(modern ? 0x10 : 0x0c, 8);
    memcpy(wire + (modern ? 0x14 : 0x10), "test-net", 8);
    memcpy(wire + (modern ? 0x34 : 0x30), "\x02\x11\x22\x33\x44\x55", 6);
    put32(modern ? 0x3c : 0x38, 1);
    put32(modern ? 0x40 : 0x3c, key_length);
    put32(modern ? 0x44 : 0x40, cipher);
    for (unsigned i = 0; i < 64; ++i) wire[(modern ? 0x4c : 0x48) + i] = uint8_t(i);
    return {length, reinterpret_cast<user_addr_t>(wire)};
}
static unsigned event_count(unsigned code) {
    unsigned count = 0;
    for (const auto &ev : sent) if (ev.cls == 6 && ev.code == code) ++count;
    return count;
}
static void finish_scan() {
    assert(scan_waiting || ack_pending);
    if (ack_pending) ack_pending = false;
    else { scan_waiting = false; if (ui == Scan) ui = Empty; }
    on_scan_done();
}
static void authorize() {
    assert(ui == Join && join_waiting);
    ui = Empty; join_waiting = false; physical.state = NW_STA_UP;
    on_connect_done(NW_RES_OK);
}
static void reject_worker_step() {
    assert(running == &caller && gPowerSubmitLock);
    running = &worker;
    assert(!sheng_wifi_station_try_enter());
    running = &caller;
}
static unsigned continuations;
static void reenter_publisher() {
    if (continuations) {
        --continuations;
        schedule_link_state(++gAssocEpoch, false, false, false, 0);
    }
}
int main() {
    for (unsigned length : {592u, 656u}) {
        const unsigned shift = length == 656 ? 4 : 0;
        auto rq = fixture(length, 32, 6);
        assert(associate(rq) == 0 && calls == 1 && gUserJoin && gKeyed);
        assert(seen_ssid_length == 8 && !memcmp(seen_ssid, "test-net", 8));
        assert(had_bssid && !memcmp(seen_bssid, "\x02\x11\x22\x33\x44\x55", 6));
        assert(had_key && seen_key_length == 64);
        assert(!memcmp(seen_key, "000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f", 64));

        for (unsigned n : {8u, 63u}) {
            rq = fixture(length, n, 10); memset(wire + 0x48 + shift, 'p', n);
            assert(associate(rq) == 0 && calls == 1 && seen_key_length == n);
            assert(!memcmp(seen_key, wire + 0x48 + shift, n));
        }
        rq = fixture(length, 0, 0); memset(wire + 0x30 + shift, 0, 6);
        assert(associate(rq) == 0 && calls == 1 && !had_key && !had_bssid && !gKeyed);
        for (unsigned n : {1u, 7u, 64u, 65u}) {
            rq = fixture(length, n, 10); assert(associate(rq) == EINVAL && calls == 0);
        }
        rq = fixture(length, 31, 6); assert(associate(rq) == EINVAL && calls == 0);
        rq = fixture(length, 32, 32); assert(associate(rq) == EINVAL && calls == 0);
        for (unsigned n : {0u, 33u}) {
            rq = fixture(length, 32, 6); put32(0x0c + shift, n);
            assert(associate(rq) == EINVAL && calls == 0);
        }
        rq = fixture(length, 32, 6); put32(0, 2);
        assert(associate(rq) == EINVAL && calls == 0);
        rq = fixture(length, 32, 6); rq.req_data = 0;
        assert(associate(rq) == EINVAL && calls == 0);
        rq = fixture(length, 32, 6); copy_fault = true;
        assert(associate(rq) == EFAULT && calls == 0);
        rq = fixture(length, 32, 6); connect_error = -1;
        assert(associate(rq) == EINVAL && calls == 1);
    }
    for (unsigned n : {0u, 136u, 591u, 593u, 655u, 657u}) {
        auto rq = fixture(656, 32, 6); rq.req_len = n;
        assert(associate(rq) == EINVAL && calls == 0);
    }
    auto rq = fixture(656, 32, 6);
    assert(associate(rq) == 0);
    physical.state = NW_STA_UP; physical.ssid_len = 8;
    memcpy(physical.ssid, "test-net", 8);
    memcpy(physical.bssid, "\x02\x11\x22\x33\x44\x55", 6);
    on_connect_done(NW_RES_OK);
    assert(gAssocResult == 1 && (if_flags & IFF_RUNNING));
    assert(sent.size() == 5 && sent[1].cls == 6 && sent[1].code == 9);
    assert(sent[1].data.size() == 564 && !memcmp(sent[1].data.data(), "en0\0", 4));
    // APPLE80211_M_BSSID_CHANGED (code 3) carries the 28-byte payload with reason = 3 (LINK_UP_JOIN) at offset 0x18.
    assert(sent[3].cls == 6 && sent[3].code == 3 && sent[3].data.size() == 16 + 28);
    uint32_t bssid_reason = 0;
    memcpy(&bssid_reason, sent[3].data.data() + 16 + 0x18, 4);
    assert(bssid_reason == 3);
    // Offsets and result mapping are from the actual 26C5035r IO80211 / wifip2pd consumer (548 B).
    uint32_t actual, valid;
    memcpy(&actual, sent[1].data.data() + 16 + 0x214, 4);
    memcpy(&valid, sent[1].data.data() + 16 + 0x218, 4);
    assert(actual == 1 && valid == 1);
    assert(!memcmp(sent[1].data.data() + 16 + 0x21c, "\x02\x11\x22\x33\x44\x55", 6));
    // Even a same-name request must authenticate; never synthesize success.
    sent.clear(); const int queued = calls;
    assert(associate(rq) == 0 && calls == queued + 1 && gAssocResult == 0);
    for (const auto &event : sent) assert(event.code != 9 || event.cls != 6);
    // Switching targets drains the previous connection before queuing another join.
    wire[0x14] = 'X'; sent.clear();
    assert(associate(rq) == 0 && calls == queued + 2 && disconnects == 2 && sleep_ms == 20);
    assert(physical.state == NW_STA_AUTH && !gLinkSuppressed && seen_ssid[0] == 'X');
    wire[0x14] = 't'; physical.state = NW_STA_UP; wire[0x34] ^= 1; hold_disconnect = true;
    const unsigned before_sleep = sleep_ms;
    assert(associate(rq) == ETIMEDOUT && calls == queued + 2 && sleep_ms - before_sleep == 2000);
    wire[0x34] ^= 1; hold_disconnect = false; ui = Empty;
    gLinkSuppressed = false; calls = queued; sent.clear(); disconnects = 0;
    physical.state = NW_STA_KEYS; gAssocResult = 2;
    assert(associate(rq) == 0 && calls == queued + 1 && gAssocResult == 0);
    for (const auto &event : sent) assert(event.code != 9 || event.cls != 6);
    calls = queued; sent.clear(); disconnects = 0;
    // Power-off publishes a voluntary link-down and hides the asynchronous old snapshot.
    physical.state = NW_STA_UP;
    uint32_t off[6] = {1, 1, 0}; apple80211req pr = {sizeof off, reinterpret_cast<user_addr_t>(off)};
    assert(power(pr) == 0 && disconnects == 1 && !gPower && gLinkSuppressed);
    assert(power_calls == 1 && last_power == 0);
    assert(!(if_flags & IFF_RUNNING) && sent.size() == 6);
    assert(sent[0].cls == 1 && sent[0].code == KEV_DL_LINK_OFF);
    assert(sent[1].cls == 6 && sent[1].code == 4 && sent[1].data.size() == 48);
    assert(sent[1].data[16] == 1 && sent[1].data[32] == 0);
    assert(sent[2].code == 2 && sent[3].code == 3 && sent[4].code == 9 && sent[5].code == 1);
    assert(sent[3].data.size() == 16 + 28);
    memcpy(&bssid_reason, sent[3].data.data() + 16 + 0x18, 4);
    assert(bssid_reason == 2);
    nw_wifi_status visible; visible_status(visible);
    assert(visible.state == NW_STA_IDLE && !visible.ssid_len && !visible.bssid[0]);
    sent.clear(); on_connect_done(NW_RES_OK);
    assert(sent.empty() && !(if_flags & IFF_RUNNING));
    assert(associate(rq) == ENETDOWN && calls == queued);
    off[2] = 1; assert(power(pr) == 0 && gPower);
    assert(power_calls == 2 && last_power == 1);
    visible_status(visible); assert(visible.state == NW_STA_IDLE);
    assert(associate(rq) == 0 && calls == queued + 1 && !gLinkSuppressed); // drain, then rejoin
    physical.state = NW_STA_UP; memcpy(physical.ssid, "test-net", 8); physical.ssid_len = 8; memcpy(physical.bssid, "\x02\x11\x22\x33\x44\x55", 6); on_connect_done(NW_RES_OK);
    sent.clear(); disconnect_user(); assert(!(if_flags & IFF_RUNNING) && sent.size() == 4 && gLinkSuppressed);
    // Once asynchronous teardown reaches < NW_STA_AUTH, gLinkSuppressed clears without waiting for kAssociate.
    IOSleep(10); assert(physical.state == NW_STA_IDLE);
    visible_status(visible); assert(visible.state == NW_STA_IDLE && !gLinkSuppressed);
    // The voluntary disconnect above already published DOWN (involuntary=0) and teardown drained, so no link
    // is established. A late driver on_link_lost(16) for that finished teardown owns nothing: publishing it
    // again would report the user's own leave a second time, now labelled involuntary with the driver reason.
    // It must not emit events or change the failed association result.
    assert(!gLinkUpEstablished);
    sent.clear(); on_link_lost(16);
    assert(sent.empty() && !(if_flags & IFF_RUNNING) && gAssocResult == 2);
    uint32_t authentication[4] = {}; apple80211req ar = {sizeof authentication, reinterpret_cast<user_addr_t>(authentication)};
    gKeyed = true; assert(auth(ar) == 0);
    assert(authentication[0] == 1 && authentication[1] == 1 && authentication[2] == 0x10 && authentication[3] == 0);
    ar.req_len = 12; authentication[3] = 123; gKeyed = false;
    assert(auth(ar) == 0 && authentication[2] == 0 && authentication[3] == 123);
    gPower = true; gLinkSuppressed = false; physical.state = NW_STA_OFF;
    uint32_t radio[6]{}; apple80211req rr = {sizeof radio, reinterpret_cast<user_addr_t>(radio)};
    assert(power_get(rr) == 0 && radio[2] == 0);
    physical.state = NW_STA_IDLE; assert(power_get(rr) == 0 && radio[2] == 1);
    uint8_t scan_wire[128]{}; apple80211req sr = {sizeof scan_wire, reinterpret_cast<user_addr_t>(scan_wire)};
    scan_error = -1; assert(scan(sr) == ENETDOWN && scan_calls == 1 && !scan_active());
    scan_error = 0; assert(scan(sr) == 0 && scan_calls == 2 && scan_active());
    gPower = false; assert(scan(sr) == ENETDOWN && scan_calls == 2);
    gPower = true; gLinkSuppressed = false; gAssocModern = true; physical.state = NW_STA_IDLE;
    sent.clear(); on_connect_done(NW_RES_OK);
    assert(sent.empty()); // A callback cannot manufacture authorization from an idle snapshot.
    gJoinPending = true; on_connect_done(NW_RES_BAD_KEY);
    assert(!(if_flags & IFF_RUNNING) && gAssocResult == 21 && sent.size() == 2);
    assert(sent[1].code == 9 && sent[1].data.size() == 564);
    memcpy(&actual, sent[1].data.data() + 16 + 0x214, 4);
    memcpy(&valid, sent[1].data.data() + 16 + 0x218, 4); assert(actual == 21 && valid == 1);
    // Redundant SET POWER ON while already powered and connected must NOT nuke the live association.
    gPower = true; gLinkSuppressed = false; physical.state = NW_STA_UP;
    const int pcalls_before = power_calls, disc_before = disconnects;
    off[2] = 1; assert(power(pr) == 0 && gPower && power_calls == pcalls_before && disconnects == disc_before);
    // SET POWER ON while gPower==true but radio state is NW_STA_OFF still recovers the radio.
    physical.state = NW_STA_OFF;
    assert(power(pr) == 0 && gPower && power_calls == pcalls_before + 1 && last_power == 1);
    // Preceding kDisassociate that synchronously cleared physical.state to IDLE still drains worker teardown before kAssociate.
    rq = fixture(656, 32, 6);
    physical.state = NW_STA_IDLE; ui = Disconnect; hold_disconnect = false; gLinkSuppressed = true;
    assert(associate(rq) == 0 && calls == 1 && ui != Disconnect && !gLinkSuppressed && sleep_ms == 10);
    // Stalled pending teardown after kDisassociate times out kAssociate instead of overwriting the disconnect slot.
    rq = fixture(656, 32, 6);
    physical.state = NW_STA_IDLE; ui = Disconnect; hold_disconnect = true; gLinkSuppressed = true;
    assert(associate(rq) == ETIMEDOUT && calls == 0 && sleep_ms == 2000);
    hold_disconnect = false; ui = Empty; gLinkSuppressed = false;
    // Connection ID, protocol cleanup complete, DHCP allow, and channels info IOCTLs.
    gConnectionId = 0; gLastCleanedConnectionId = 0;
    physical.state = NW_STA_UP; gJoinPending = true; memcpy(physical.ssid, "test-net", 8); physical.ssid_len = 8; memcpy(physical.bssid, "\x02\x11\x22\x33\x44\x55", 6); on_connect_done(NW_RES_OK);
    assert(gConnectionId == 1);
    uint32_t cid = 0; apple80211req crq = {sizeof cid, reinterpret_cast<user_addr_t>(&cid)};
    assert(connection_id_get(crq) == 0 && cid == 1);
    apple80211req pcrq = {sizeof cid, reinterpret_cast<user_addr_t>(&cid)};
    assert(protocol_cleanup_set(pcrq) == 0 && gLastCleanedConnectionId == 1);
    // kVirtualIfState (503) SET on en0: 20-byte apple80211_virtual_if_state required.
    {
        memset(gVirtualIfState, 0, sizeof gVirtualIfState);
        uint32_t vif[5] = {1u, 6u, 1u, 149u, 0x10u};
        apple80211req vrq = {sizeof vif, reinterpret_cast<user_addr_t>(vif)};
        assert(virtual_if_state_set(vrq) == 0);
        assert(gVirtualIfState[0] == 1u && gVirtualIfState[1] == 6u && gVirtualIfState[3] == 149u);
        vrq.req_len = 16; assert(virtual_if_state_set(vrq) == EINVAL);
        vrq.req_len = 24; assert(virtual_if_state_set(vrq) == EINVAL);
        vrq.req_len = 20; vrq.req_data = 0; assert(virtual_if_state_set(vrq) == EINVAL);
        vrq.req_data = reinterpret_cast<user_addr_t>(vif); copy_fault = true;
        assert(virtual_if_state_set(vrq) == EFAULT);
        copy_fault = false;
    }
    apple80211req drq = {0, 0, 0, 77};
    assert(dhcp_allow_get(drq) == 0 && drq.req_val == 0);
    uint8_t chbuf[32]; memset(chbuf, 0xaa, sizeof chbuf);
    apple80211req chq = {sizeof chbuf, reinterpret_cast<user_addr_t>(chbuf)};
    assert(channels_info_get(chq) == 0);
    uint32_t ch_ver = 0; uint16_t ch_cnt = 0xffff;
    memcpy(&ch_ver, chbuf, 4); memcpy(&ch_cnt, chbuf + 0xc, 2);
    assert(ch_ver == 1 && ch_cnt == 0);
    // kPowerSave SET/GET, SHENG_PM_LOW_POWER policy integration, DMA trim on entry, and PS joined-scan throttle (never drops link/power).
    {
        gPowerSaveMode = 0; sheng_power_mode = SHENG_PM_AUTO; pool_trims = 0;
        const int pcalls0 = power_calls, disc0 = disconnects;
        apple80211req psq = {0, 0, 0, 99};
        assert(powersave_get(psq) == 0 && psq.req_val == 0);
        // Low Power Mode enables effective power save without mutating explicit kPowerSave or dropping link/power.
        sheng_power_mode = SHENG_PM_LOW_POWER;
        assert(powersave_get(psq) == 0 && psq.req_val == 1);
        sheng_power_mode = SHENG_PM_AUTO;
        assert(powersave_get(psq) == 0 && psq.req_val == 0);
        // Explicit SET via req_val, 4B buffer, 8B {version, val} buffer, Apple80211 MAX_THROUGHPUT (7), and invalid >7 rejection.
        apple80211req pss = {0, 0, 0, 1};
        assert(powersave_set(pss) == 0 && pool_trims == 1 && powersave_get(psq) == 0 && psq.req_val == 1);
        uint32_t ps8[2] = {1, 2}; apple80211req pss8 = {sizeof ps8, reinterpret_cast<user_addr_t>(ps8)};
        assert(powersave_set(pss8) == 0 && pool_trims == 1 && powersave_get(psq) == 0 && psq.req_val == 2);
        apple80211req pss7 = {0, 0, 0, 7};
        assert(powersave_set(pss7) == 0 && powersave_get(psq) == 0 && psq.req_val == 7);
        uint32_t ps4 = 8; apple80211req pss4 = {sizeof ps4, reinterpret_cast<user_addr_t>(&ps4)};
        assert(powersave_set(pss4) == EINVAL && powersave_get(psq) == 0 && psq.req_val == 7);
        ps4 = 0; assert(powersave_set(pss4) == 0 && powersave_get(psq) == 0 && psq.req_val == 0);
        assert(power_calls == pcalls0 && disconnects == disc0);
        // Joined background scan is served from cache for 60 s under PS (1/2) or LPM, but NOT throttled to 60 s under MAX_THROUGHPUT (7).
        gPower = true; gLinkSuppressed = false; physical.state = NW_STA_UP; scan_mark_done();
        mock_bss_count = 3; mock_now_ms = 200000; gLinkUpMs = 100000; gLastPsScanMs = 175000;
        sheng_power_mode = SHENG_PM_LOW_POWER;
        const unsigned sc0 = scan_calls;
        assert(scan(sr) == 0 && scan_calls == sc0);   // 25 s < 60 s -> throttled to cache
        sheng_power_mode = SHENG_PM_AUTO; gPowerSaveMode = 7; scan_mark_done();
        memset(&gAir, 0, sizeof gAir);
        assert(scan(sr) == 0 && scan_calls == sc0 + 1); // mode 7 (max throughput) scans on air and updates gLastPsScanMs = 200000
        mock_now_ms = 240000; scan_mark_done(); gPowerSaveMode = 0; sheng_power_mode = SHENG_PM_LOW_POWER;
        memset(&gAir, 0, sizeof gAir);
        assert(scan(sr) == 0 && scan_calls == sc0 + 1); // 40 s < 60 s under LPM -> throttled to cache
        mock_now_ms = 265000; scan_mark_done();
        memset(&gAir, 0, sizeof gAir);
        assert(scan(sr) == 0 && scan_calls == sc0 + 2); // 65 s >= 60 s -> on-air scan allowed
        mock_bss_count = 0; sheng_power_mode = SHENG_PM_AUTO;
    }
    // 802.1X Enterprise join, open-network (auth_upper=0x01) non-classification, NW_STA_KEYS callback, and kCipherKey PMK handoff.
    {
        gPower = true; gLinkSuppressed = false; physical.state = NW_STA_IDLE;
        calls = 0; ent_calls = 0; pmk_calls = 0; gAuthUpper = 0; gExternalEap = false;
        // Open network with auth_upper=0x01 (APPLE80211_AUTHTYPE_NONE) must NOT be treated as 802.1X.
        apple80211req orq = fixture(656, 0, 0);
        uint32_t auth_none = 0x01u;
        memcpy(reinterpret_cast<uint8_t *>(orq.req_data) + 12, &auth_none, 4);
        assert(associate(orq) == 0 && calls == 1 && ent_calls == 0 && !gExternalEap);
        // WPA2-Enterprise with auth_upper=0x04 routes to nw_wifi_connect_enterprise and reflects 0x04 in kAuthType.
        calls = 0; ent_calls = 0;
        apple80211req erq = fixture(656, 0, 0);
        uint32_t auth_ent = 0x04u;
        memcpy(reinterpret_cast<uint8_t *>(erq.req_data) + 12, &auth_ent, 4);
        assert(associate(erq) == 0 && calls == 0 && ent_calls == 1 && gExternalEap);
        uint32_t auth_out[4]{};
        apple80211req arq = {sizeof auth_out, reinterpret_cast<user_addr_t>(auth_out)};
        assert(auth(arq) == 0 && auth_out[2] == 0x04u);
        // External EAP accepts on_connect_done(NW_RES_OK) while in NW_STA_KEYS so eapolclient can start EAP.
        physical.state = NW_STA_KEYS; gJoinPending = true; memcpy(physical.ssid, "test-net", 8); physical.ssid_len = 8; memcpy(physical.bssid, "\x02\x11\x22\x33\x44\x55", 6);
        on_connect_done(NW_RES_OK);
        assert(gAssocResult == kAssocOk);
        // kCipherKey PMK handoff (cipher 7 / 9) forwards 32-byte PMK to nw_wifi_set_pmk; other ciphers ignored.
        uint8_t kbuf[64]{};
        uint32_t klen = 32u, kcipher = 7u;
        memcpy(kbuf + 4, &klen, 4); memcpy(kbuf + 8, &kcipher, 4);
        for (uint8_t i = 0; i < 32; ++i) kbuf[16 + i] = static_cast<uint8_t>(0xa0u + i);
        apple80211req krq = {sizeof kbuf, reinterpret_cast<user_addr_t>(kbuf)};
        assert(cipher_key_set(krq) == 0 && pmk_calls == 1 && last_pmk[0] == 0xa0u && last_pmk[31] == 0xbfu);
        kcipher = 4u; memcpy(kbuf + 8, &kcipher, 4);
        assert(cipher_key_set(krq) == 0 && pmk_calls == 1);
        gExternalEap = false; gAuthUpper = 0; physical.state = NW_STA_IDLE;
    }
    // Regression 1: L2 exit failure left sleep_held=true while visible_status cleared gLinkSuppressed.
    // A subsequent scan MUST still trigger sleep_radio_recover() and succeed once L2 exit succeeds.
    gPower = true; gHwPowerOn = false; gLinkSuppressed = false; sleep_held = true; sleeping_now = false;
    gSleepRadioOff = true; gSleepLink = ShengWifiLinkL2; m3_state = NW_M3_AWAKE;
    recover_fail = false; sleep_recoveries = 0; scan_calls = 0; scan_error = 0;
    physical.state = NW_STA_IDLE;
    {
        uint8_t scan_buf[512] = {};
        apple80211req srq = {sizeof scan_buf, reinterpret_cast<user_addr_t>(scan_buf)};
        assert(scan(srq) == 0);
        assert(sleep_recoveries == 1 && !sleep_held && scan_calls == 1);
    }
    // Regression 2: if sleep_radio_recover() fails, kPower(1) MUST return EIO and MUST NOT call nw_wifi_power(1).
    gPower = true; gHwPowerOn = false; sleep_held = true; sleeping_now = false; recover_fail = true;
    gSleepRadioOff = true; gSleepLink = ShengWifiLinkL2;
    power_calls = 0;
    {
        uint32_t in[6] = {0, 0, 1, 0, 0, 0};
        apple80211req prq = {sizeof in, reinterpret_cast<user_addr_t>(in)};
        assert(power(prq) == EIO);
        assert(power_calls == 0 && sleep_held && !gHwPowerOn);
    }
    // Regression 3: suppression_expired_at() boundary at 9999 ms, 10000 ms, and concurrent newer timestamp (since > now, no underflow).
    gSleepRadioOff = false; gSleepLink = ShengWifiLinkOn; radio_pending = false;
    recover_fail = false; sleep_held = false; sleeping_now = false; sleep_target_now = false; gHwPowerOn = true;
    mock_now_ms = 59999; assert(!suppression_expired_at(50000));
    mock_now_ms = 60000; assert(suppression_expired_at(50000));
    mock_now_ms = 49999; assert(!suppression_expired_at(50000));
    // Regression 4: user kPower(1) during platform sleep (even with sleep_held=false) must NOT power hardware on.
    gPower = false; gHwPowerOn = false; sleep_held = false; sleeping_now = true; sleep_target_now = true;
    power_calls = 0;
    {
        uint32_t in[6] = {0, 0, 1, 0, 0, 0};
        apple80211req prq = {sizeof in, reinterpret_cast<user_addr_t>(in)};
        assert(power(prq) == 0);
        assert(gPower && !gHwPowerOn && power_calls == 0);
    }
    // Regression 5: kPower(1) when gHwPowerOn is already true must be idempotent (never wipe an active join).
    sleeping_now = false; sleep_target_now = false; gPower = true; gHwPowerOn = true; physical.state = NW_STA_IDLE;
    power_calls = 0;
    {
        uint32_t in[6] = {0, 0, 1, 0, 0, 0};
        apple80211req prq = {sizeof in, reinterpret_cast<user_addr_t>(in)};
        assert(power(prq) == 0);
        assert(power_calls == 0);
    }
    // Regression 6: kAssociate while platform_sleep_active() or sleep_held must return ENETDOWN without queueing join.
    calls = 0; sleeping_now = false; sleep_target_now = true; gPower = true; gHwPowerOn = true;
    {
        apple80211req arq = fixture(656, 0, 0);
        assert(associate(arq) == ENETDOWN && calls == 0);
    }
    sleep_target_now = false; sleep_held = true;
    {
        apple80211req arq = fixture(656, 0, 0);
        assert(associate(arq) == ENETDOWN && calls == 0);
    }
    sleep_held = false;
    // Regression 7: clear_suppression_gen() must NOT clear a newer generation's suppression.
    uint32_t gen1 = disconnect_user();
    uint32_t gen2 = disconnect_user();
    assert(gen2 > gen1 && suppression_active());
    assert(!clear_suppression_gen(gen1) && suppression_active());
    assert(clear_suppression_gen(gen2) && !suppression_active());
    // Regression 8 (R3 Finding 4a): disconnect_user_locked enqueues nw_wifi_disconnect() BEFORE publishing suppression,
    // so visible_status() sees teardown_pending=true and does NOT prematurely clear suppression.
    ui = Empty; hold_disconnect = true; physical.state = NW_STA_IDLE; gPower = true; gHwPowerOn = true;
    uint32_t gen8 = disconnect_user();
    assert(gen8 > gen2 && ui == Disconnect && suppression_active());
    {
        nw_wifi_status vis{};
        visible_status(vis);
        assert(suppression_active()); // must NOT be cleared while teardown_pending is true
    }
    hold_disconnect = false; ui = Empty;
    assert(clear_suppression_gen(gen8));
    // Regression 9 (R3 Finding 5): kPower(0) while sleep_radio_held() is true must update gPower=false
    // WITHOUT issuing redundant nw_wifi_power(0) or nw_wifi_disconnect().
    gPower = true; gHwPowerOn = false; sleep_held = true; physical.state = NW_STA_OFF;
    power_calls = 0; disconnects = 0;
    {
        uint32_t in[6] = {0, 0, 0, 0, 0, 0};
        apple80211req prq = {sizeof in, reinterpret_cast<user_addr_t>(in)};
        assert(power(prq) == 0);
        assert(!gPower && power_calls == 0 && disconnects == 0);
    }
    sleep_held = false;
    // Regression 10 (R3 Finding 4b): Superseding an in-flight join (gJoinPending=true) via kAssociate
    // must deliver a completion notification for the superseded join before queueing the new join.
    gPower = true; gHwPowerOn = true; physical.state = NW_STA_IDLE; ui = Empty; hold_disconnect = false;
    gJoinPending = false; calls = 0;
    {
        apple80211req arq1 = fixture(656, 0, 0);
        const size_t events_before = sent.size();
        assert(associate(arq1) == 0 && gJoinPending && calls == 1);
        // Second associate while join 1 is still pending (even with physical.state == NW_STA_IDLE):
        physical.state = NW_STA_IDLE;
        assert(associate(arq1) == 0 && gJoinPending && calls == 2);
        // Superseded join 1 must have received kEvAssocDone notification!
        int assoc_done_seen = 0;
        for (size_t i = events_before; i < sent.size(); ++i) {
            if (sent[i].code == kEvAssocDone) ++assoc_done_seen;
        }
        assert(assoc_done_seen == 1);
        physical.state = NW_STA_UP; memcpy(physical.ssid, "test-net", 8); physical.ssid_len = 8; memcpy(physical.bssid, "\x02\x11\x22\x33\x44\x55", 6);
        on_connect_done(0); // join 2 completes
        assert(!gJoinPending);
    }
    // Regression 11 (R4 Important 5a): A delayed disconnect_user_notify() from an older epoch MUST NOT
    // tear down a newer association's link, while still delivering the cancelled join's kEvAssocDone.
    gPower = true; gHwPowerOn = true; ui = Empty; hold_disconnect = false;
    gJoinPending = true; gAssocModern = true;
    {
        const uint8_t oldBssid[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01};
        const uint8_t newBssid[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
        memcpy(physical.bssid, oldBssid, 6);
        power_lock();
        const DisconnectPlan stalePlan = disconnect_user_locked();
        power_unlock();
        assert(stalePlan.active && stalePlan.pendingJoin);
        assert(memcmp(stalePlan.bssid, oldBssid, 6) == 0);
        // Newer association supersedes stalePlan's epoch and brings the link UP:
        ui = Empty; physical.state = NW_STA_IDLE;
        apple80211req arqNew = fixture(656, 0, 0);
        assert(associate(arqNew) == 0 && gJoinPending);
        memcpy(physical.bssid, newBssid, 6);
        physical.state = NW_STA_UP;
        on_connect_done(0);
        assert((if_flags & IFF_RUNNING) != 0);
        // Now delayed stalePlan notification finally runs:
        disconnect_user_notify(stalePlan);
        assert((if_flags & IFF_RUNNING) != 0); // MUST NOT overwrite newer association's UP link!
        // With unified FIFO ordering, oldBssid's cancel kEvAssocDone was delivered strictly BEFORE newBssid's success kEvAssocDone!
        int seenOldIdx = -1, seenNewIdx = -1;
        for (size_t i = 0; i < sent.size(); ++i) {
            if (sent[i].code == kEvAssocDone && sent[i].data.size() >= sizeof(assoc_event27)) {
                assoc_event27 ev{};
                memcpy(&ev, sent[i].data.data() + (sent[i].data.size() - sizeof ev), sizeof ev);
                if (memcmp(ev.join_addr, oldBssid, 6) == 0) seenOldIdx = static_cast<int>(i);
                if (memcmp(ev.join_addr, newBssid, 6) == 0) seenNewIdx = static_cast<int>(i);
            }
        }
        assert(seenOldIdx >= 0 && seenNewIdx > seenOldIdx); // old cancelled join delivered in FIFO order before new join
    }
    // Regression 12 (R4 Important 5b): on_connect_done() after disconnect_user_locked() MUST NOT post link UP.
    gPower = true; gHwPowerOn = true; if_flags = 0; ui = Empty; hold_disconnect = false;
    {
        physical.state = NW_STA_IDLE;
        apple80211req arqPre = fixture(656, 0, 0);
        assert(associate(arqPre) == 0 && gJoinPending);
        physical.state = NW_STA_UP;
        power_lock();
        const DisconnectPlan dplan = disconnect_user_locked();
        power_unlock();
        on_connect_done(0);
        assert((if_flags & IFF_RUNNING) == 0);
        disconnect_user_notify(dplan);
        assert((if_flags & IFF_RUNNING) == 0);
    }
    // Regression 13 (R7 Important 2): owned kEvAssocDone MUST NEVER be dropped when a newer link state overwrites gDesiredLink before drain.
    gPower = true; gHwPowerOn = true; gLinkSuppressed = false; if_flags = 0; ui = Empty;
    {
        const uint8_t bssidA[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
        const size_t evBefore = sent.size();
        supp_lock();
        const uint64_t ep0 = ++gAssocEpoch;
        schedule_link_state_locked(ep0, true, false, false, 0, true, -55, true, true, kAssocOk, bssidA);
        // Immediately overwrite desired link state with a newer DOWN BEFORE drain runs:
        const uint64_t ep1 = ++gAssocEpoch;
        schedule_link_state_locked(ep1, false, true, true, 3);
        supp_unlock();
        drain_link_notifications();
        int assocDoneCount = 0;
        for (size_t i = evBefore; i < sent.size(); ++i) {
            if (sent[i].code == kEvAssocDone) ++assocDoneCount;
        }
        assert(assocDoneCount == 1);
        assert((if_flags & IFF_RUNNING) == 0);
    }
    // Regression 14 (R7 Important 6): driver-initiated on_link_lost() sets gLastDisconnectMs so tdPending blocks ACK-only scans until recovery.
    gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Disconnect;
    {
        __atomic_store_n(&gLastDisconnectMs, 0ull, __ATOMIC_RELEASE);
        gLinkUpEstablished = true;
        on_link_lost(7);
        assert(__atomic_load_n(&gLastDisconnectMs, __ATOMIC_ACQUIRE) != 0ull);
        uint8_t scanBuf[1600]{};
        apple80211req srq{};
        srq.req_len = sizeof scanBuf;
        srq.req_data = reinterpret_cast<test_user_addr_t>(scanBuf);
        assert(scan(srq) == EBUSY);
        ui = Empty;
    }
    // Regression 15 (R7 Important 7): failed connect rolls back gAssocResult/gExternalEap/gAuthUpper under supp_lock() with attempt ownership.
    gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty; physical.state = NW_STA_IDLE;
    {
        apple80211req arqFail = fixture(656, 0, 0);
        connect_error = -1;
        assert(associate(arqFail) == EINVAL);
        assert(!gJoinPending && gAssocResult == kAssocFailed && !gExternalEap && gAuthUpper == 0);
        connect_error = 0;
    }
    // Regression 16 (R8 Imp 1 & 4): fast power-off -> power-on clears suppression atomically under power_lock
    // AND a stale on_connect_done(0) after power-on MUST NOT post link UP!
    gPower = true; gHwPowerOn = true; gLinkSuppressed = false; if_flags = 0; ui = Empty;
    {
        physical.state = NW_STA_IDLE;
        apple80211req arq16 = fixture(656, 0, 0);
        assert(associate(arq16) == 0 && gJoinPending);
        // Simulate fast power OFF then power ON while driver state becomes IDLE and radio.pending is true:
        uint32_t pwrOff[6] = {1, 1, 0, 0, 0, 0};
        apple80211req prqOff{}; prqOff.req_len = sizeof pwrOff; prqOff.req_data = reinterpret_cast<test_user_addr_t>(pwrOff);
        assert(power(prqOff) == 0);
        physical.state = NW_STA_IDLE;
        assert(radio_pending && ui == Disconnect);
        uint32_t pwrOn[6] = {1, 1, 1, 0, 0, 0};
        apple80211req prqOn{}; prqOn.req_len = sizeof pwrOn; prqOn.req_data = reinterpret_cast<test_user_addr_t>(pwrOn);
        assert(power(prqOn) == 0);
        assert(!gLinkSuppressed); // cleared atomically under power_lock
        // Late stale on_connect_done(0) MUST NOT post link UP or overwrite gAssocResult:
        on_connect_done(0);
        assert((if_flags & IFF_RUNNING) == 0);
        assert(gAssocResult == kAssocFailed);
        ui = Empty;
    }
    // Regression 17 (R8 Imp 2): stale on_link_lost() during a new JOIN MUST NOT clobber auth state or break sync-failure rollback!
    gPower = true; gHwPowerOn = true; gLinkSuppressed = false; if_flags = 0; ui = Empty; physical.state = NW_STA_IDLE;
    {
        apple80211req arq17 = fixture(656, 12, 10);
        assert(associate(arq17) == 0 && gJoinPending && gAssocResult == kAssocPending && gAuthUpper == 0x10u);
        const uint64_t attemptBefore = gAssocEpoch;
        on_link_lost(4); // stale link_lost from previous connection!
        assert(gJoinPending && gAssocResult == kAssocPending && gAuthUpper == 0x10u && gAssocEpoch == attemptBefore);
    }
    // Regression 18 (R8 Imp 3): real DISCONNECT teardown persisted > 10 s returns ETIMEDOUT instead of ACK-only scan!
    gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Disconnect; physical.state = NW_STA_IDLE;
    {
        __atomic_store_n(&gLastDisconnectMs, 1ull, __ATOMIC_RELEASE);
        mock_now_ms = 20000ull; // > kLinkSuppressedMaxMs (10000 ms)
        uint8_t scanBuf[1600]{};
        apple80211req srq{}; srq.req_len = sizeof scanBuf; srq.req_data = reinterpret_cast<test_user_addr_t>(scanBuf);
        assert(scan(srq) == ETIMEDOUT);
        ui = Empty;
        __atomic_store_n(&gLastDisconnectMs, 0ull, __ATOMIC_RELEASE);
    }
    // Regression 19 (R8 Imp 5): full gPendingAssocQueue rejects new kAssociate with EBUSY instead of dropping owned kEvAssocDone!
    gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty; physical.state = NW_STA_IDLE;
    {
        supp_lock();
        gPendingAssocHead = 0; gPendingAssocTail = 0;
        const uint8_t b0[6] = {1, 2, 3, 4, 5, 6};
        for (unsigned i = 0; i < kPendingAssocCap - 1u; ++i) enqueue_assoc_done_locked(true, kAssocOk, b0);
        supp_unlock();
        apple80211req arqFull = fixture(656, 0, 0);
        assert(associate(arqFull) == EBUSY); // rejected without dropping any queued completion!
        supp_lock();
        assert(gPendingAssocHead == gPendingAssocTail); // drain_link_notifications() drained all 7 owned completions
        supp_unlock();
    }
    // ---- Round 9 deterministic interleaving regressions (Findings 1..7) ----
    // R9.1 (Interleaving 1): Fast off/on + stale A authorization for a different SSID/BSSID must be rejected even when B is pending.
    gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty; connect_error = 0;
    physical = {}; physical.state = NW_STA_IDLE;
    {
        apple80211req arqB = fixture(656, 0, 0);
        assert(associate(arqB) == 0);
        physical.state = NW_STA_UP;
        memcpy(physical.ssid, "WrongNet", 8); physical.ssid_len = 8;
        sent.clear();
        on_connect_done(NW_RES_OK);
        assert(sent.empty() && __atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE));
        memcpy(physical.ssid, "test-net", 8); physical.ssid_len = 8;
        on_connect_done(NW_RES_OK);
        assert(!__atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE) && gLinkUpEstablished && (if_flags & IFF_RUNNING));
    }

    // R9.2 (Interleaving 2): A established UP -> on_link_lost() arrives while B is in-flight -> B's auth is preserved
    // AND A's DOWN is STILL published (never stranded UP even if a new join fails synchronously).
    {
        gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty;
        physical = {}; physical.state = NW_STA_IDLE;
        apple80211req arqB = fixture(656, 32, 6);
        assert(associate(arqB) == 0);
        supp_lock(); gLinkUpEstablished = true; supp_unlock();
        if_flags |= IFF_RUNNING;
        sent.clear();
        on_link_lost(7);
        assert(!(if_flags & IFF_RUNNING) && !gLinkUpEstablished);
        assert(__atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE) && gActiveJoinAllowed && gKeyed);
        supp_lock();
        __atomic_store_n(&gJoinPending, false, __ATOMIC_RELEASE);
        gActiveJoinAllowed = false;
        gLinkUpEstablished = true;
        supp_unlock();
        if_flags |= IFF_RUNNING;
        physical.state = NW_STA_IDLE;
        apple80211req arqFail = fixture(656, 0, 0);
        if_flags |= IFF_RUNNING;
        supp_lock(); gLinkUpEstablished = true; supp_unlock();
        connect_error = -EINVAL;
        assert(associate(arqFail) == EINVAL);
        connect_error = 0;
        assert(!(if_flags & IFF_RUNNING) && !gLinkUpEstablished);
    }

    // R9.3 (Interleaving 3): Driver queued DISCONNECT (tdPending=1, gLastDisconnectMs=0, gPowerOnPending=0) before
    // board callback ran -> kScan MUST return EBUSY (never ACK-only fake scan!) and stamp gLastDisconnectMs.
    {
        gPower = true; gHwPowerOn = true; gLinkSuppressed = false;
        physical = {}; physical.state = NW_STA_IDLE;
        ui = Disconnect;
        __atomic_store_n(&gPowerOnPending, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gLastDisconnectMs, 0ull, __ATOMIC_RELEASE);
        uint8_t sw[128]{}; apple80211req sr = {sizeof sw, reinterpret_cast<user_addr_t>(sw)};
        unsigned scBefore = scan_calls;
        assert(scan(sr) == EBUSY);
        assert(scan_calls == scBefore);
        assert(__atomic_load_n(&gLastDisconnectMs, __ATOMIC_ACQUIRE) != 0ull);
        ui = Empty;
        __atomic_store_n(&gLastDisconnectMs, 0ull, __ATOMIC_RELEASE);
    }

    // R9.4 (Interleaving 4): Driver DISCONNECT lands between teardown pre-check and nw_wifi_scan_frequencies ->
    // post-submit check avoids falsely stamping gLastPsScanMs!
    {
        gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty;
        __atomic_store_n(&gPowerOnPending, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gLastDisconnectMs, 0ull, __ATOMIC_RELEASE);
        physical = {}; physical.state = NW_STA_IDLE;
        gLastPsScanMs = 0;
        mock_now_ms += 120000;
        scan_inject_disconnect = true;
        uint8_t sw[128]{}; apple80211req sr = {sizeof sw, reinterpret_cast<user_addr_t>(sw)};
        assert(scan(sr) == EBUSY); // ACK-only answer during queued DISCONNECT is not reported as scan success
        assert(!scan_active());
        assert(gLastPsScanMs == 0);
        assert(__atomic_load_n(&gLastDisconnectMs, __ATOMIC_ACQUIRE) != 0ull);
        ui = Empty;
        __atomic_store_n(&gLastDisconnectMs, 0ull, __ATOMIC_RELEASE);
        scan_mark_done();
    }

    // R9.5 (Interleaving 5): Power-on clears gLastDisconnectMs and publishes its cycle. A late stale
    // on_link_lost() arriving after power-on MUST NOT write gLastDisconnectMs, so scan does not fail with EBUSY!
    {
        gPower = false; gHwPowerOn = false; gLinkSuppressed = true;
        gLinkUpEstablished = false; gActiveJoinAllowed = false;
        __atomic_store_n(&gJoinPending, false, __ATOMIC_RELEASE);
        physical = {}; physical.state = NW_STA_OFF;
        uint32_t onReq[6]{}; onReq[2] = 1;
        apple80211req prOn = {sizeof onReq, reinterpret_cast<user_addr_t>(onReq)};
        // Sampling an empty slot just before the write must not retire
        // the token for the radio request that is about to be queued.
        ui = Empty; radio_pending = false;
        power_on_hook = [](bool submitted) {
            if (!submitted) (void)try_worker_step(nullptr);
        };
        assert(power(prOn) == 0);
        power_on_hook = nullptr;
        assert(__atomic_load_n(&gLastDisconnectMs, __ATOMIC_ACQUIRE) == 0ull);
        assert(sheng_wifi_pending_power_cycle() == gPowerCycle && gPowerCycle != 0);
        assert(radio_pending && ui == Empty);
        on_link_lost(3);
        assert(__atomic_load_n(&gLastDisconnectMs, __ATOMIC_ACQUIRE) == 0ull);
        mock_now_ms += 120000;
        uint8_t sw[128]{}; apple80211req sr = {sizeof sw, reinterpret_cast<user_addr_t>(sw)};
        assert(scan(sr) == 0);
        radio_pending = false; ui = Empty; scan_waiting = false;
        scan_mark_done();
    }

    // R9.6 (Interleaving 6): Hold drain owner while 7 completions enqueue -> verify ALL 7 are delivered in exact FIFO order once each!
    {
        supp_lock();
        gPendingAssocHead = 0; gPendingAssocTail = 0;
        gDesiredLinkDirty = false;
        __atomic_store_n(&gLinkDrainOwner, 1u, __ATOMIC_RELEASE);
        for (unsigned i = 0; i < kPendingAssocCap - 1u; ++i) {
            uint8_t bi[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, static_cast<uint8_t>(i + 1u)};
            enqueue_assoc_done_locked(true, kAssocOk, bi);
        }
        supp_unlock();
        sent.clear();
        drain_link_notifications();
        assert(sent.empty());
        __atomic_store_n(&gLinkDrainOwner, 0u, __ATOMIC_RELEASE);
        drain_link_notifications();
        assert(sent.size() == kPendingAssocCap - 1u);
        for (unsigned i = 0; i < kPendingAssocCap - 1u; ++i) {
            assert(sent[i].code == kEvAssocDone && sent[i].data.size() >= sizeof(assoc_event27));
            assoc_event27 ev{};
            memcpy(&ev, sent[i].data.data() + (sent[i].data.size() - sizeof ev), sizeof ev);
            const uint8_t expect[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, static_cast<uint8_t>(i + 1u)};
            assert(memcmp(ev.join_addr, expect, 6) == 0); // delivered once each, in enqueue order
        }
        supp_lock();
        assert(gPendingAssocHead == gPendingAssocTail);
        supp_unlock();
    }

    // R9.8 (Finding 1 residual): a stale FAILURE whose snapshot still names a different network must not clear a newer pending join.
    {
        gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty; connect_error = 0;
        physical = {}; physical.state = NW_STA_IDLE;
        apple80211req arqB = fixture(656, 0, 0);
        assert(associate(arqB) == 0 && gJoinPending);
        physical.state = NW_STA_IDLE;
        memcpy(physical.ssid, "WrongNet", 8); physical.ssid_len = 8;
        sent.clear();
        on_connect_done(NW_RES_REJECTED);
        assert(__atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE) && gActiveJoinAllowed && sent.empty());
        // A failure with no identity cannot be attributed board-side and is delivered to the pending join.
        physical.ssid_len = 0; memset(physical.ssid, 0, sizeof physical.ssid); memset(physical.bssid, 0, sizeof physical.bssid);
        on_connect_done(NW_RES_REJECTED);
        assert(!__atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE) && gAssocResult == kAssocFailed);
    }

    // R9.9 (Finding 1 residual): a success whose UP snapshot carries neither SSID nor BSSID is not attributable to the target.
    {
        gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty; connect_error = 0;
        physical = {}; physical.state = NW_STA_IDLE;
        apple80211req arqB = fixture(656, 0, 0);
        assert(associate(arqB) == 0 && gJoinPending);
        physical = {}; physical.state = NW_STA_UP;
        if_flags &= ~IFF_RUNNING;
        sent.clear();
        on_connect_done(NW_RES_OK);
        assert(__atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE) && sent.empty() && !(if_flags & IFF_RUNNING));
        memcpy(physical.ssid, "test-net", 8); physical.ssid_len = 8;
        on_connect_done(NW_RES_OK);
        assert(!__atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE) && (if_flags & IFF_RUNNING));
    }

    // R9.10 (Finding 3 residual): post-submit teardown older than 10 s returns ETIMEDOUT, not success.
    {
        gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty;
        __atomic_store_n(&gPowerOnPending, 0u, __ATOMIC_RELEASE);
        physical = {}; physical.state = NW_STA_IDLE;
        gLastPsScanMs = 0;
        mock_now_ms += 120000;
        // Pre-check clears a stale timestamp while idle and no teardown is queued, and the post-submit
        // check stamps the current time, so this call itself is EBUSY. Once that teardown outlives 10 s,
        // the next scan reports ETIMEDOUT instead of an ACK-only success.
        __atomic_store_n(&gLastDisconnectMs, 0ull, __ATOMIC_RELEASE);
        scan_inject_disconnect = true;
        uint8_t sw[128]{}; apple80211req sr = {sizeof sw, reinterpret_cast<user_addr_t>(sw)};
        assert(scan(sr) == EBUSY);
        assert(ui == Disconnect);
        mock_now_ms += 10000;
        assert(scan(sr) == ETIMEDOUT);
        assert(!scan_active());
        assert(gLastPsScanMs == 0);
        ui = Empty;
        __atomic_store_n(&gLastDisconnectMs, 0ull, __ATOMIC_RELEASE);
        scan_mark_done();
    }

    // R9.11 (Finding 5 gap): user kAssociate while an auto-join is authorized and the driver is still below AUTH returns EBUSY
    // and does not submit a second CONNECT. Once the driver shows AUTH, legitimate re-association still switches.
    {
        gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty; connect_error = 0;
        physical = {}; physical.state = NW_STA_IDLE;
        apple80211req arq = fixture(656, 0, 0);
        supp_lock();
        gActiveJoinAllowed = true; gJoinIsAuto = true;
        __atomic_store_n(&gJoinPending, false, __ATOMIC_RELEASE);
        supp_unlock();
        calls = 0;
        assert(associate(arq) == EBUSY && calls == 0 && gActiveJoinAllowed);
        physical.state = NW_STA_AUTH;
        ui = Empty; hold_disconnect = false;
        assert(associate(arq) == 0 && calls == 1 && gJoinPending && !gJoinIsAuto);
    }

    // R9.7 (Finding 5): wifi-aj=2 auto-join completion after gUserJoin=true MUST succeed and publish UP without kEvAssocDone!
    {
        gPower = true; gHwPowerOn = true; gLinkSuppressed = false; ui = Empty;
        __atomic_store_n(&gUserJoin, true, __ATOMIC_RELEASE);
        supp_lock();
        __atomic_store_n(&gJoinPending, false, __ATOMIC_RELEASE);
        gActiveJoinAllowed = true;
        gJoinIsAuto = true;
        gTargetSsidLen = 7; memcpy(gTargetSsid, "AutoNet", 7); gHasTargetBssid = false;
        ++gAssocEpoch;
        supp_unlock();
        physical = {}; physical.state = NW_STA_UP;
        memcpy(physical.ssid, "AutoNet", 7); physical.ssid_len = 7;
        if_flags &= ~IFF_RUNNING;
        sent.clear();
        on_connect_done(NW_RES_OK);
        assert((if_flags & IFF_RUNNING) && gLinkUpEstablished);
        for (const auto &ev : sent) assert(ev.code != kEvAssocDone);
    }

    // Delay A's failure until after a rapid power cycle and B's submission.
    // The UI slot and radio slot are independent. The old DISCONNECT is
    // overwritten by power-on, which must still allow a real scan.
    {
        auto b = fixture(656, 0, 0);
        wire[0x14] = 'A';
        assert(associate(b) == 0 && join_waiting);
        clear_connection(); ui = Disconnect;
        const auto cycleA = gJoinPowerCycle;
        off[2] = 0; assert(power(pr) == 0 && !gJoinPending);
        assert(event_count(kEvAssocDone) == 1);
        off[2] = 1; assert(power(pr) == 0 && gPowerCycle != cycleA);
        assert(ui == Empty && radio_pending && gPowerOnPending && !gLastDisconnectMs);
        sent.clear();
        on_connect_done(NW_RES_TIMEOUT);
        on_link_lost(8);
        assert(sent.empty() && gPowerOnPending && !gLastDisconnectMs);
        const unsigned queuedBefore = scans_queued;
        assert(scan(sr) == 0 && ui == Scan && scans_queued == queuedBefore + 1);
        radio_pending = false; finish_scan();
        wire[0x14] = 'B';
        connect_hook = [] {
            assert(!gJoinPending && !gActiveJoinAllowed);
            reject_worker_step();
            // Even if an old REPORT_RESULT has written DISCONNECT after the
            // final check, CONNECT replaces it and synchronously installs B.
            clear_connection(); ui = Disconnect;
        };
        assert(associate(b) == 0 && gJoinPending && gActiveJoinAllowed);
        connect_hook = nullptr;
        assert(ui == Join && physical.state == NW_STA_AUTH && physical.ssid[0] == 'B');
        assert(gJoinPowerCycle == gPowerCycle && !gPowerOnPending);
        sent.clear();
        const auto epoch = gAssocEpoch;
        for (unsigned state : {NW_STA_AUTH, NW_STA_ASSOC, NW_STA_KEYS, NW_STA_UP}) {
            physical.state = state;
            if (state >= NW_STA_ASSOC) memcpy(physical.bssid, seen_bssid, 6);
            on_connect_done(NW_RES_REJECTED);
            assert(gJoinPending && gActiveJoinAllowed && gAssocResult == kAssocPending);
            assert(!gLastDisconnectMs && gAssocEpoch == epoch && sent.empty());
        }
        authorize();
        assert(event_count(kEvAssocDone) == 1 && gLinkUpEstablished && !gJoinPending);
    }
    // Radio-on drains between steps, before any JOIN or scan admission.
    // A later stale failure queues a real DISCONNECT that fails to drain.
    {
        auto old = fixture(656, 0, 0);
        assert(associate(old) == 0);
        off[2] = 0; assert(power(pr) == 0);
        off[2] = 1; assert(power(pr) == 0 && radio_pending && gPowerOnPending);
        worker_step([] { radio_pending = false; });
        assert(!gPowerOnPending && !gLastDisconnectMs);
        worker_step([] {
            clear_connection(); ui = Disconnect;
            on_connect_done(NW_RES_TIMEOUT);
        });
        assert(!gLastDisconnectMs && !gPowerOnPending && ui == Disconnect);
        const unsigned before = scan_calls;
        const auto first = mock_now_ms;
        const auto air = gAir;
        const auto ps = gLastPsScanMs;
        assert(scan(sr) == EBUSY && gLastDisconnectMs == first);
        mock_now_ms += 10000;
        assert(scan(sr) == ETIMEDOUT && gLastDisconnectMs == first);
        assert(scan_calls == before && !ack_pending && !scan_active() && ui == Disconnect);
        assert(!memcmp(&air, &gAir, sizeof air) && gLastPsScanMs == ps);
    }
    // Delay publication at each power-on site. Without the admission guard,
    // both steps run inside nw_wifi_power() and the caller mistakes the
    // queued DISCONNECT for a radio request when it resumes.
    enum PowerPath { Ioctl, DeferredWake, SleepWake };
    for (auto path : {Ioctl, DeferredWake, SleepWake})
    for (bool inFlight : {false, true})
    for (bool contended : {false, true}) {
        auto old = fixture(656, 0, 0);
        assert(associate(old) == 0);
        if (path != SleepWake) {
            off[2] = 0; assert(power(pr) == 0);
        }
        if (path != Ioctl) {
            sleep_radio_request(1);
            assert(gSleepRadioOff == (path == SleepWake));
        }
        off[2] = 1;
        if (path == DeferredWake) assert(power(pr) == 0 && gPower && !gHwPowerOn);
        worker_step([] { radio_pending = false; ui = Empty; });
        assert(!gHwPowerOn && !gPowerOnPending && !gJoinPending);
        if (inFlight) {
            running = &worker;
            assert(sheng_wifi_station_try_enter() && !sheng_wifi_pending_power_cycle());
            running = &caller;
        }
        const int beforePower = power_calls;
        power_on_hook = pause_power_on;
        if (path == Ioctl) assert(power(pr) == 0);
        else sleep_radio_request(0);
        power_on_hook = nullptr;
        assert(power_calls == beforePower + 1 && last_power && !sleep_radio_held());
        // Retry only the steps that could not enter during submission.
        if (radio_pending) {
            assert(gPowerOnPending == gPowerCycle && !inFlight);
            worker_step(drain_radio_on);
        }
        if (ui == Empty) worker_step(report_old_failure);
        assert(!radio_pending && ui == Disconnect && hold_disconnect && !gLastDisconnectMs);
        if (contended) {
            running = &worker;
            assert(sheng_wifi_station_try_enter());
            running = &caller;
        }
        const auto first = mock_now_ms;
        const auto air = gAir;
        const auto ps = gLastPsScanMs;
        const unsigned before = scan_calls, acks = scans_acked;
        assert(scan(sr) == EBUSY && gLastDisconnectMs == first);
        mock_now_ms += 9999;
        assert(scan(sr) == EBUSY && gLastDisconnectMs == first);
        ++mock_now_ms;
        assert(scan(sr) == ETIMEDOUT && gLastDisconnectMs == first);
        assert(!gPowerOnPending && ui == Disconnect && !scan_active() && !ack_pending);
        assert(scan_calls == before && scans_acked == acks && !scan_waiting);
        assert(!memcmp(&air, &gAir, sizeof air) && gLastPsScanMs == ps);
        assert(!gPowerSubmitLock && !gSuppLock);
        if (contended) {
            running = &worker;
            assert(gStationOwner == &worker);
            sheng_wifi_station_leave();
            running = &caller;
        }
        assert(!gStationOwner);
    }
    // A step that spans another OFF/ON cannot retire that newer cycle,
    // even when the driver drains it before returning to the board.
    {
        (void)fixture(656, 0, 0);
        off[2] = 0; assert(power(pr) == 0);
        off[2] = 1; assert(power(pr) == 0);
        const auto old = gPowerCycle;
        worker_step(nullptr);
        assert(radio_pending && gPowerOnPending == old);
        worker_step([] {
            running = &caller;
            uint32_t req[6] = {1, 1, 0};
            apple80211req p = {sizeof req, reinterpret_cast<user_addr_t>(req)};
            assert(power(p) == 0);
            req[2] = 1; assert(power(p) == 0);
            running = &worker;
            radio_pending = false;
        });
        assert(gPowerCycle != old && gPowerOnPending == gPowerCycle);
        // The new owner's first step can itself dispatch a stale failure.
        // Its already-drained radio must be recognized before that dispatch.
        gLastDisconnectMs = 1;
        worker_step([] { ui = Disconnect; on_connect_done(NW_RES_REJECTED); });
        assert(!gPowerOnPending && !gLastDisconnectMs);
        assert(scan(sr) == EBUSY && gLastDisconnectMs == mock_now_ms);

        // A concurrent publisher must not make the worker spin or lose
        // the drain. Only the matching cycle may clear the pending token.
        off[2] = 0; assert(power(pr) == 0);
        off[2] = 1; assert(power(pr) == 0);
        power_lock(); supp_lock();
        running = &worker;
        radio_pending = false;
        assert(sheng_wifi_station_try_enter());
        sheng_wifi_observe_power_on(old);
        sheng_wifi_station_leave();
        assert(gPowerOnPending == gPowerCycle && gSuppLock);
        running = &caller;
        worker_step(nullptr);
        assert(!gPowerOnPending && !gLastDisconnectMs && gSuppLock && gPowerSubmitLock);
        supp_unlock(); power_unlock();
    }
    // The worker retires radio-on after the contended scan sampled the
    // driver's combined pending bit, while the scan still holds both locks.
    {
        (void)fixture(656, 0, 0);
        off[2] = 0; assert(power(pr) == 0);
        off[2] = 1; assert(power(pr) == 0);
        running = &worker;
        assert(sheng_wifi_station_try_enter());
        running = &caller;
        radio_drain_hook = [] {
            assert(gPowerSubmitLock && gSuppLock && gStationOwner == &worker);
            radio_drain_hook = nullptr;
            running = &worker;
            radio_pending = false;
            sheng_wifi_observe_power_on(gPowerCycle);
            sheng_wifi_station_leave();
            running = &caller;
        };
        const auto before = scan_calls;
        assert(scan(sr) == EBUSY && !radio_drain_hook && scan_calls == before);
        assert(!gPowerOnPending && !gLastDisconnectMs);
    }
    // JOIN without a scan proves the radio request drained. The next
    // autonomous teardown starts a fresh 10 s budget even before link_lost.
    {
        auto b = fixture(656, 0, 0);
        off[2] = 0; assert(power(pr) == 0);
        off[2] = 1; assert(power(pr) == 0 && gPowerOnPending && radio_pending);
        radio_pending = false;
        gLastDisconnectMs = 1;
        assert(associate(b) == 0 && !gPowerOnPending && !gLastDisconnectMs);
        gPowerOnPending = 1; gLastDisconnectMs = 2;
        authorize();
        assert(!gPowerOnPending && !gLastDisconnectMs);
        mock_now_ms += 120000;
        clear_connection(); ui = Disconnect;
        const auto before = scan_calls;
        assert(scan(sr) == EBUSY && scan_calls == before && gLastDisconnectMs == mock_now_ms);
        const auto first = gLastDisconnectMs;
        mock_now_ms += 9999;
        on_link_lost(7);
        assert(gLastDisconnectMs == first && scan(sr) == EBUSY);
        ++mock_now_ms;
        assert(scan(sr) == ETIMEDOUT && scan_calls == before);
        ui = Empty;
        assert(scan(sr) == 0 && !gLastDisconnectMs);
        finish_scan();
        assert(associate(b) == 0);
        clear_connection(); ui = Disconnect;
        assert(scan(sr) == EBUSY);
        const auto firstFailure = gLastDisconnectMs;
        mock_now_ms += 5000;
        on_connect_done(NW_RES_TIMEOUT);
        assert(!gJoinPending && gLastDisconnectMs == firstFailure);
        mock_now_ms += 5000;
        assert(scan(sr) == ETIMEDOUT);
    }
    // The worker can hold the station gate across a long interface teardown.
    // Only its own reentrant request may bypass protected timeout accounting.
    {
        (void)fixture(656, 0, 0);
        const unsigned before = scan_calls;
        const uint64_t first = mock_now_ms;
        running = &worker;
        assert(sheng_wifi_station_try_enter());
        assert(scan(sr) == EBUSY && !sleep_ms && !gLastDisconnectMs);
        running = &caller;
        assert(scan(sr) == EBUSY && scan_calls == before && !gLastDisconnectMs);
        ui = Disconnect;
        teardown_active = hold_disconnect = true;
        assert(scan(sr) == EBUSY && gLastDisconnectMs == first);
        mock_now_ms += 9999;
        assert(scan(sr) == EBUSY && gLastDisconnectMs == first);
        ++mock_now_ms;
        assert(scan(sr) == ETIMEDOUT && gLastDisconnectMs == first);
        assert(gStationOwner == &worker && scan_calls == before && !scan_active());
        assert(!gPowerSubmitLock && !gSuppLock);
        running = &worker;
        sheng_wifi_station_leave();
        running = &caller;
        assert(scan(sr) == ETIMEDOUT && scan_calls == before);
    }
    // Drive ACK-only, merge, synchronous rejection and a later generation.
    {
        (void)fixture(656, 0, 0);
        gAir = {}; gLastPsScanMs = 0;
        const unsigned acks = scans_acked, merges = scans_merged;
        scan_inject_disconnect = true;
        scan_hook = reject_worker_step;
        assert(scan(sr) == EBUSY && scans_acked == acks + 1 && ack_pending);
        assert(!scan_active() && !gLastPsScanMs && !gAir.every_ms);
        const ScanStart old{gScanState | 1u, true};
        finish_scan(); ui = Empty;
        assert(scan(sr) == 0 && scan_active() && scan_waiting);
        const auto active = gScanState;
        scan_rollback(old);
        assert(gScanState == active && active != old.generation);
        const uint64_t air = gLastPsScanMs;
        ++mock_now_ms;
        scan_inject_disconnect = true;
        assert(scan(sr) == EBUSY && scans_merged == merges + 1);
        assert(gScanState == active && gLastPsScanMs == air);
        ui = Empty; scan_error = -1;
        assert(scan(sr) == ENETDOWN && gScanState == active);
        scan_error = 0; scan_hook = nullptr;
        cached_scan_done(nullptr, nullptr);
        assert(gScanState == active);
        finish_scan();
        assert(!scan_active());
        // Force completion + a new start inside the failed submission, so
        // even moving rollback under power_lock cannot mask a missing CAS.
        scan_inject_disconnect = true;
        scan_hook = [] {
            assert(ack_pending); finish_scan();
            assert(scan_mark_start().started);
        };
        assert(scan(sr) == EBUSY && scan_active());
        scan_hook = nullptr; scan_mark_done();
    }
    // A scan cancelled by level-1 sleep must not absorb the first wake scan.
    {
        (void)fixture(656, 0, 0);
        sheng_wifi_sleep_off_enabled = 1;
        assert(scan(sr) == 0 && scan_active());
        const uint32_t before = gScanState;
        sleep_radio_request(1);
        assert(gSleepScanState == before && !scan_waiting && ack_pending);
        sleep_radio_request(0);
        assert(!scan_active() && !sleep_radio_held());
        finish_scan();
        assert(scan(sr) == 0 && scan_active() && gScanState != before);
        finish_scan();
        sheng_wifi_sleep_off_enabled = 2;
    }
    // Production autoJoin and sleep gate. A daemon leave is ignored in
    // mode 2. Real sleep cancels AUTH and both join paths work after wake.
    {
        auto user = fixture(656, 0, 0);
        mock_bss_count = 1; auto_network = true;
        off[2] = 0; assert(power(pr) == 0);
        off[2] = 1; assert(power(pr) == 0 && gPowerOnPending);
        radio_pending = false; gLastDisconnectMs = 1;
        autoJoin(nullptr, 0);
        assert(gKeepJoin && gActiveJoinAllowed && gJoinIsAuto && !gJoinPending && join_waiting);
        assert(!gPowerOnPending && !gLastDisconnectMs && ui == Join);
        assert(disconnect_user() == 0 && gActiveJoinAllowed && join_waiting);
        sent.clear();
        sleep_radio_request(1);
        assert(gSleepRadioOff && sleep_radio_held() && !gHwPowerOn && !join_waiting);
        assert(!gJoinPending && !gActiveJoinAllowed && !gTargetSsidLen && !gHasTargetBssid && gKeepJoin);
        assert(!event_count(kEvAssocDone) && gM3Phase == ShengM3EnterConfirmed);
        sleep_radio_request(0);
        assert(gPowerOnPending && !sleep_radio_held() && gHwPowerOn && radio_pending);
        assert(associate(user) == 0 && gJoinPending && !gJoinIsAuto);
        sent.clear();
        sleep_radio_request(1);
        assert(!gJoinPending && !gActiveJoinAllowed && event_count(kEvAssocDone) == 1);
        sleep_radio_request(0);
        on_connect_done(NW_RES_TIMEOUT);
        assert(gPowerOnPending && !gLastDisconnectMs && event_count(kEvAssocDone) == 1);
        autoJoin(nullptr, 0);
        assert(gActiveJoinAllowed && gJoinIsAuto && join_waiting);
        authorize();
        assert(gLinkUpEstablished && (if_flags & IFF_RUNNING));
        off[2] = 0; assert(power(pr) == 0);
        assert(gKeepJoin && !gLinkUpEstablished && !(if_flags & IFF_RUNNING));
        off[2] = 1; assert(power(pr) == 0);
        autoJoin(nullptr, 0);
        assert(gActiveJoinAllowed && gJoinIsAuto);
        off[2] = 0; assert(power(pr) == 0 && !gActiveJoinAllowed && !gTargetSsidLen);
        off[2] = 1; assert(power(pr) == 0 && associate(user) == 0);
        auto_network = false; mock_bss_count = 0; gKeepJoin = false;
    }
    // Run the real M3 code against one request slot. Reverse direction
    // while ENTER and EXIT are busy, then release the previous operation.
    {
        const int startEnter = enters, startExit = exits;
        hold_enter = true;
        sleep_radio_request(1);
        assert(gM3Phase == ShengM3EnterPending && enters == startEnter + 1);
        sleep_radio_request(0);
        assert(gSleepRadioOff && gM3Phase == ShengM3ExitUncertain && exits == startExit);
        sleep_radio_request(1);
        assert(enters == startEnter + 1);
        hold_enter = false; hold_exit = true; m3_state = NW_M3_SUSPENDED;
        sleep_radio_request(0);
        assert(exits == startExit + 1 && gSleepRadioOff && !gHwPowerOn);
        sleep_radio_request(1); sleep_radio_request(0);
        assert(enters == startEnter + 1 && exits == startExit + 1 && sleep_radio_held());
        hold_exit = false; m3_state = NW_M3_AWAKE;
        sleep_radio_request(0);
        assert(!sleep_radio_held() && gHwPowerOn && gM3Phase == ShengM3Idle);
    }
    // Admission never sleeps in the worker or while holding either lock.
    {
        auto b = fixture(656, 0, 0);
        running = &worker;
        assert(sheng_wifi_station_try_enter());
        assert(!lock_station_submission());
        running = &caller;
        sleep_hook = [] {
            sleep_hook = nullptr;
            running = &worker; sheng_wifi_station_leave(); running = &caller;
        };
        assert(associate(b) == 0 && !sleep_hook && !gStationOwner);
        assert(scan(sr) == EBUSY && ui == Join);
        authorize();
        clear_connection();
        connect_error = -1;
        connect_hook = reject_worker_step;
        assert(associate(b) == EINVAL && !gLinkUpEstablished && !(if_flags & IFF_RUNNING));
        connect_hook = nullptr;
        const auto count = sent.size();
        on_link_lost(8);
        assert(sent.size() == count);
    }
    // A producer re-enters on every BSD event until the 64-round drain
    // budget runs out. The preallocated continuation must finish the queue.
    {
        sent.clear(); continuations = 65;
        gLinkDrainAsync = thread_call_allocate(link_drain_async_cb, nullptr);
        event_hook = reenter_publisher;
        schedule_link_state(++gAssocEpoch, false, false, false, 0);
        assert(async_queued && sent.size() == 64 && !gLinkDrainOwner && gDesiredLinkDirty);
        async_queued = false;
        link_drain_async_cb(nullptr, nullptr);
        assert(!async_queued && !gDesiredLinkDirty && sent.size() == 66 && !gLinkDrainOwner);
        event_hook = nullptr;
    }
    puts("PASS: Apple80211 fixtures, JOIN ownership, radio drain, delayed power-on publication, contended teardown, scan generations, auto-join, sleep/M3 and async drain");
}
'''
unit = prefix + '#include <initializer_list>\n' + events + types + link_type + assertions + decoder + ps_helper + station_gate + submission + notifications + callbacks + sleep_runtime + auto_join + power + power_get + scan + auth + ps_set + cipher_key_set + ps_get + vif_set + cleanup_set + channels_info_get + dhcp_allow_get + conn_id_get + join + fixtures
(out / 'test.cpp').write_text(unit)
subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-O1', '-g',
                '-fsanitize=address,undefined', '-I', str(root / 'drivers/Ath12kWifi/include'), '-I', str(root / 'package'),
                str(out / 'test.cpp'), '-o', str(out / 'test')], check=True)
subprocess.run([str(out / 'test')], check=True)
(out / 'report.json').write_text(json.dumps({
    'passed': True, 'source_sha256': hashlib.sha256(source.encode()).hexdigest(),
    'probe_sha256': hashlib.sha256(probe.encode()).hexdigest(),
    'copyin_and_station_substituted': True, 'hardware_verified': False,
}, indent=2) + '\n')

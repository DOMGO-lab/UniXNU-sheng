#!/usr/bin/env python3
"""Host tests of the Wi-Fi platform sleep/wake serialization (package/ShengWifiSleepGate.h with
package/tests/wifi_sleep_gate_host.c), then the wiring in WifiNet.cpp: sleep and wake go through the gate, the wake clears the
disconnect suppression sleep set and posts the power and link state again, the user's power-on clears it, and a suppression that
never drains stops blocking scans."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'wifi-sleep-gate-host'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined', '-pthread',
                    str(PACKAGE / 'tests/wifi_sleep_gate_host.c'), '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True)
    sys.stderr.write(result.stderr)
    if result.returncode != 0:
        raise SystemExit('FAIL: wifi sleep gate host tests')
    print(result.stdout.strip())


def fail(message):
    raise SystemExit(f'FAIL: {message}')


net = (PACKAGE / 'WifiNet.cpp').read_text()
for marker in ('ShengWifiSleepGate.h', 'sheng_wifi_sleep_gate_request(&gSleepGate, sleeping)', 'sheng_wifi_sleep_gate_next_seq(&gSleepGate, want, seq)',
               'extern "C" void sheng_wifi_sleep_radio(int sleeping) { sleep_radio_request(sleeping ? 1 : 0); }'):
    if marker not in net:
        fail(f'WifiNet.cpp missing {marker!r}')
leave = net[net.rindex('void sleep_radio_leave() {'):net.rindex('void sleep_radio_request(')]
for marker in ('wakeClearedSup', 'post_event(kEvPowerChanged, nullptr, 0);', 'wakeEpoch = ++gAssocEpoch;', 'schedule_link_state(wakeEpoch, false, false, false, 0);',
               'applying deferred user power-on after wake'):
    if marker not in leave:
        fail(f'the wake must clear the disconnect suppression and post the state again: missing {marker!r}')
power_on = net[net.index('void submit_power_on_locked()'):net.index('extern "C" uint64_t sheng_wifi_pending_power_cycle')]
if not (power_on.index('begin_power_cycle();') < power_on.index('__atomic_store_n(&gPowerOnSubmitting, true,') <
        power_on.index('nw_wifi_power(1);') < power_on.index('nw_wifi_teardown_pending()') <
        power_on.index('__atomic_store_n(&gPowerOnPending, gPowerCycle,') < power_on.index('__atomic_store_n(&gPowerOnSubmitting, false,')):
    fail('power-on must guard worker admission through submission and cycle publication')
if net.count('nw_wifi_power(1);') != 1:
    fail('all radio-on requests must use submit_power_on_locked')
leave_main = leave[leave.rindex('gSleepLink = ShengWifiLinkOn;'):]
for wake in (leave[:leave.index('const int link = gSleepLink;')], leave_main):
    if not (wake.index('power_lock();') < wake.index('submit_power_on_locked();') < wake.index('gLinkSuppressed = false;') <
            wake.index('wakeEpoch = ++gAssocEpoch;') < wake.rindex('power_unlock();') < wake.index('post_event(kEvPowerChanged, nullptr, 0);')):
        fail('both wake paths must submit radio-on, clear suppression and capture the epoch under the power mutex before notifying')
if not (leave_main.index('power_lock();') < leave_main.index('scan_rollback({gSleepScanState,') <
        leave_main.index('__atomic_store_n(&gSleepRadioHeld, 0u,') < leave_main.rindex('power_unlock();')):
    fail('wake must retire the pre-sleep scan generation before reopening admission')
enter = net[net.rindex('bool sleep_radio_enter() {'):net.rindex('void sleep_radio_leave() {')]
if not enter.index('power_lock();') < enter.index('nw_wifi_power(0);') < enter.rindex('power_unlock();'):
    fail('sleep_radio_enter must hold power_lock() across nw_wifi_power(0)')
if 'teardown still pending after 2000 ms' not in enter:
    fail('sleep_radio_enter must skip M3/L2 if teardown is still pending after 2000 ms')
power = net[net.index('case kPower: { uint32_t in[6];'):net.index('case kScanReq: case kScanReqMultiple: {')]
if not power.rindex('power_lock();') < power.index('submit_power_on_locked();') < power.rindex('power_unlock();'):
    fail('the power ioctl must submit radio-on under the power mutex')
if 'gLinkSuppressed = false;' not in power or 'power on clears the disconnect suppression' not in power:
    fail('the user switching Wi-Fi on must clear the disconnect suppression')
scan = net[net.index('case kScanReq: case kScanReqMultiple: {'):net.index('case kAssociate: {')]
if 'suppression_expired_at(gLinkSuppressedMs)' not in scan or 'suppression_expired_at(gLastDisconnectMs) ? ETIMEDOUT : EBUSY' not in scan:
    fail('a scan must stop answering EBUSY once the disconnect suppression is older than kLinkSuppressedMaxMs')

for marker in ('sheng_wifi_sleep_gate_try_recover(&gSleepGate)', 'bool sleep_radio_recover()',
               'M3 exit timed out', 'gSleepSuppressedGen', 'gScanState', 'gPowerMtx', 'ensure_power_mtx()',
               'power_lock()', 'platform_sleep_active()', 'disconnect_user_locked(', 'disconnect_user_notify(',
               'sleep_needs_deferred_power_on()'):
    if marker not in net:
        fail(f'WifiNet.cpp missing rework invariant {marker!r}')
if scan.index('sleep_radio_recover()') > scan.index('if (gLinkSuppressed'):
    fail('scan recovery must run BEFORE suppression check')
probe = (PACKAGE / 'WifiProbe.cpp').read_text()
if 'const int rc = __atomic_load_n(&gAspmReady' not in probe:
    fail('WifiProbe.cpp must guard ASPM writes with gAspmReady inside gAspmLock')

if 'gPowerSubmitLock' in net:
    fail('WifiNet.cpp must not keep fallback gPowerSubmitLock alongside gPowerMtx')
if 'clear_suppression_any()' in net:
    fail('WifiNet.cpp must not use unconditional clear_suppression_any()')
if 'if (platform_sleep_active()) {' not in leave_main:
    fail('sleep_radio_leave must check platform_sleep_active() inside power_lock() before clearing held')
if not (enter.index('nw_wifi_m3_request(1);') < enter.rindex('power_unlock();')):
    fail('sleep_radio_enter must submit nw_wifi_m3_request(1) under power_lock() after rechecking teardown')
aspm_blk = probe[probe.index('if (gAspmLock) {'):probe.index('for (unsigned i = 0; i < s.count; ++i) s.saved[i]')]
if not (aspm_blk.index('IOLockLock(gAspmLock);') < aspm_blk.index('s.aspmWasOn =') < aspm_blk.index('IOLockUnlock(gAspmLock);')):
    fail('WifiProbe.cpp must snapshot s.aspmWasOn while holding gAspmLock')
m3_pos = enter.index('nw_wifi_m3_request(1);')
if not (m3_pos < enter.index('gSleepLink = ShengWifiLinkM3;', m3_pos) < enter.rindex('power_unlock();')):
    fail('sleep_radio_enter must set gSleepLink = ShengWifiLinkM3 under power_lock() immediately upon submitting M3')
if 'if (!gSleepRadioOff)' not in enter or 'gSleepLink == ShengWifiLinkL2' not in enter:
    fail('sleep_radio_enter must support re-entering M3/L2 when gSleepRadioOff is already true after mid-wake abort')
submit = net[net.index('bool lock_station_submission()'):net.index('struct ScanStart')]
if not (submit.index('power_lock();') < submit.index('sheng_wifi_station_try_enter()') <
        submit.index('power_unlock();') < submit.index('IOSleep(1);')):
    fail('station submission must acquire the power mutex first and release it before retry')
if not (scan.index('lock_station_submission()') < scan.index('nw_wifi_status_get(&st)') <
        scan.index('nw_wifi_teardown_pending()') < scan.index('nw_wifi_scan_frequencies(') <
        scan.index('scan_rollback(scan)') < scan.rindex('unlock_station_submission();')):
    fail('scan must recheck the station and roll back its own generation before releasing power')
if 'scan_mark_done()' in scan or 'else if (scan.started)' not in scan:
    fail('a merged scan cannot own the previous scan or stamp new history')
loop = probe[probe.index('for (uint64_t n = 0;; ++n) {'):]
if not loop.index('if (sheng_wifi_station_try_enter())') < loop.index('nw_wifi_step()') < loop.index('sheng_wifi_station_leave();'):
    fail('station callbacks must run outside JOIN/scan submission')
for block, call in ((net[net.index('case kAssociate: {'):net.index('case kDisassociate:')], 'nw_wifi_connect('),
                    (net[net.index('void autoJoin('):], 'nw_wifi_connect(')):
    if not (block.index('lock_station_submission()') < block.index('teardown_drained_locked();') <
            block.index(call) < block.index('gJoinPowerCycle = gPowerCycle;') < block.rindex('unlock_station_submission();')):
        fail('user and automatic JOINs must capture ownership under the submission guard')
if 'gAssocEpoch' not in net:
    fail('WifiNet.cpp must order disconnect/connect link notifications with gAssocEpoch')
if 'ShengM3ExitUncertain' not in net or 'gM3Phase == ShengM3Idle' not in enter:
    fail('sleep_radio_enter must guard uncertain M3 exits and never downgrade gSleepLink on NW_M3_AWAKE')
if 'schedule_link_state(' not in net or 'drain_link_notifications()' not in net:
    fail('WifiNet.cpp must serialize non-blocking link notifications via schedule_link_state/drain_link_notifications')
print('wifi sleep gate wiring: PASS')

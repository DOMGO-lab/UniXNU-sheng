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
for marker in ('clear_suppression_gen(gSleepSuppressedGen)', 'post_event(kEvPowerChanged, nullptr, 0);', 'wakeEpoch = ++gAssocEpoch;', 'schedule_link_state(wakeEpoch, false, false, false, 0);',
               'applying deferred user power-on after wake'):
    if marker not in leave:
        fail(f'the wake must clear the disconnect suppression and post the state again: missing {marker!r}')
if not leave.rindex('nw_wifi_power(1)') < leave.index('clear_suppression_gen(gSleepSuppressedGen)') < leave.rindex('post_event(kEvPowerChanged, nullptr, 0);'):
    fail('the wake clears the suppression after the radio is on, then posts the power state')
# Verify nw_wifi_power(1) runs while power_lock() is held in sleep_radio_leave
leave_main = leave[leave.rindex('gSleepLink = ShengWifiLinkOn;'):]
if not leave_main.index('power_lock();') < leave_main.index('nw_wifi_power(1);') < leave_main.rindex('power_unlock();'):
    fail('sleep_radio_leave must hold power_lock() across nw_wifi_power(1)')
enter = net[net.rindex('bool sleep_radio_enter() {'):net.rindex('void sleep_radio_leave() {')]
if not enter.index('power_lock();') < enter.index('nw_wifi_power(0);') < enter.rindex('power_unlock();'):
    fail('sleep_radio_enter must hold power_lock() across nw_wifi_power(0)')
if 'teardown still pending after 2000 ms' not in enter:
    fail('sleep_radio_enter must skip M3/L2 if teardown is still pending after 2000 ms')
power = net[net.index('case kPower: { uint32_t in[6];'):net.index('case kScanReq: case kScanReqMultiple: {')]
if 'clear_suppression_gen(supGen)' not in power or 'power on clears the disconnect suppression' not in power:
    fail('the user switching Wi-Fi on must clear the disconnect suppression')
scan = net[net.index('case kScanReq: case kScanReqMultiple: {'):net.index('case kAssociate: {')]
if '&& !expired) return EBUSY;' not in scan:
    fail('a scan must stop answering EBUSY once the disconnect suppression is older than kLinkSuppressedMaxMs')

for marker in ('sheng_wifi_sleep_gate_try_recover(&gSleepGate)', 'bool sleep_radio_recover()',
               'M3 exit timed out', 'gSleepSuppressedGen', 'gScanState', 'gPowerMtx', 'ensure_power_mtx()',
               'power_lock()', 'platform_sleep_active()', 'disconnect_user_locked(', 'disconnect_user_notify(',
               'sleep_needs_deferred_power_on()'):
    if marker not in net:
        fail(f'WifiNet.cpp missing rework invariant {marker!r}')
if scan.index('sleep_radio_recover()') > scan.index('if (suppression_active('):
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
if not (scan.index('power_lock();') < scan.index('nw_wifi_scan_frequencies(') < scan.rindex('power_unlock();')):
    fail('kScanReq must re-validate state and submit nw_wifi_scan_frequencies() under power_lock()')
if 'gAssocEpoch' not in net:
    fail('WifiNet.cpp must order disconnect/connect link notifications with gAssocEpoch')
if 'ShengM3ExitUncertain' not in net or 'gM3Phase == ShengM3Idle' not in enter:
    fail('sleep_radio_enter must guard uncertain M3 exits and never downgrade gSleepLink on NW_M3_AWAKE')
if 'schedule_link_state(' not in net or 'drain_link_notifications()' not in net:
    fail('WifiNet.cpp must serialize non-blocking link notifications via schedule_link_state/drain_link_notifications')
print('wifi sleep gate wiring: PASS')

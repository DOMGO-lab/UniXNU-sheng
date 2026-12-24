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
for marker in ('ShengWifiSleepGate.h', 'sheng_wifi_sleep_gate_request(&gSleepGate, sleeping)', 'sheng_wifi_sleep_gate_next(&gSleepGate, want)',
               'extern "C" void sheng_wifi_sleep_radio(int sleeping) { sleep_radio_request(sleeping ? 1 : 0); }'):
    if marker not in net:
        fail(f'WifiNet.cpp missing {marker!r}')
leave = net[net.rindex('void sleep_radio_leave() {'):net.rindex('void sleep_radio_request(')]
for marker in ('gLinkSuppressed = false;', 'post_event(kEvPowerChanged, nullptr, 0);', 'post_link(false);'):
    if marker not in leave:
        fail(f'the wake must clear the disconnect suppression and post the state again: missing {marker!r}')
if not leave.index('nw_wifi_power(1)') < leave.index('gLinkSuppressed = false;') < leave.index('post_event(kEvPowerChanged, nullptr, 0);'):
    fail('the wake clears the suppression after the radio is on, then posts the power state')
power = net[net.index('case kPower: { uint32_t in[6];'):net.index('case kScanReq: case kScanReqMultiple: {')]
if 'if (gPower && gLinkSuppressed) {' not in power or 'power on clears the disconnect suppression' not in power:
    fail('the user switching Wi-Fi on must clear the disconnect suppression')
scan = net[net.index('case kScanReq: case kScanReqMultiple: {'):net.index('case kAssociate: {')]
if '!suppression_expired()) return EBUSY;' not in scan:
    fail('a scan must stop answering EBUSY once the disconnect suppression is older than kLinkSuppressedMaxMs')

for marker in ('sheng_wifi_sleep_gate_try_recover(&gSleepGate)', 'bool sleep_radio_recover()',
               'M3 exit timed out', 'gSleepSuppressedGen', 'gScanGen', 'power_lock()'):
    if marker not in net:
        fail(f'WifiNet.cpp missing rework invariant {marker!r}')
if scan.index('sleep_radio_recover()') > scan.index('if (gLinkSuppressed) {'):
    fail('scan recovery must run BEFORE if (gLinkSuppressed)')
print('wifi sleep gate wiring: PASS')

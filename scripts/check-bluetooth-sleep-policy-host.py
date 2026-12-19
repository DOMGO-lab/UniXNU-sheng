#!/usr/bin/env python3
"""Host ASan/UBSan checks for BluetoothSleepPolicy.h and BluetoothProbe.cpp wiring."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

with tempfile.TemporaryDirectory(prefix='bt-sleep-policy-host-') as tmp:
    tmp_path = Path(tmp)
    for compiler, flags, name in (
        ('cc', ['-std=c11'], 'bt-sleep-policy-c'),
        ('c++', ['-x', 'c++', '-std=c++17'], 'bt-sleep-policy-cxx'),
    ):
        exe = tmp_path / name
        subprocess.run(
            [compiler, *flags, '-Wall', '-Wextra', '-Werror', '-O1', '-g',
             '-fsanitize=address,undefined', str(PACKAGE / 'tests/bluetooth_sleep_policy_host.c'),
             '-o', str(exe)],
            check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stderr.write(res.stderr)
        if res.returncode != 0:
            raise SystemExit(f'FAIL: bluetooth sleep policy host tests ({compiler})')
        print(f'{compiler}: {res.stdout.strip()}')

probe = (PACKAGE / 'BluetoothProbe.cpp').read_text()
for marker in ('BluetoothSleepPolicy.h', 'kIOMessageSystemWillPowerOn', 'sheng_bt_should_resume_for_work',
               'sheng_bt_close_grace_ms', 'sheng_bt_should_recover_core', 'sheng_bluetooth_sleep_stats',
               'sheng_sleep_phase'):
    if marker not in probe:
        raise SystemExit(f'FAIL: BluetoothProbe.cpp missing {marker!r}')

export = (PACKAGE / 'BootDiagExport.c').read_text()
if 'sheng_bluetooth_sleep_stats' not in export or '[bluetooth sleep]' not in export:
    raise SystemExit('FAIL: BootDiagExport.c missing [bluetooth sleep] export')

builder = (ROOT / 'scripts/build-gop-legacy-display-27.py').read_text()
if "'BluetoothSleepPolicy.h'" not in builder:
    raise SystemExit('FAIL: build-gop-legacy-display-27.py missing BluetoothSleepPolicy.h')

print('PASS: bluetooth sleep policy host tests and wiring invariants')

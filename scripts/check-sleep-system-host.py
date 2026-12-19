#!/usr/bin/env python3
"""Host tests of system-level platform sleep (HANDOFF TODO-3.1, second stage): the RPMh sleep/wake sets and PDC wake pin words
(package/ShengSleepSystem.h, package/QcomRpmh.c, package/tests/sheng_sleep_system_host.c), then the driver wiring
(package/ShengSleepSystem.cpp, ShengSleep.cpp, BootDiagExport.c, the builder)."""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'sheng-sleep-system-host'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                    str(PACKAGE / 'tests/sheng_sleep_system_host.c'), str(PACKAGE / 'QcomRpmh.c'), '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True)
    sys.stderr.write(result.stderr)
    if result.returncode != 0:
        raise SystemExit('FAIL: sheng sleep system host tests')
    print(result.stdout.strip())


def fail(message):
    raise SystemExit(f'FAIL: {message}')


system_src = (PACKAGE / 'ShengSleepSystem.cpp').read_text()
for marker in ('ShengSleepSystem.h', 'sheng_sleep_rpmh_plan', 'sheng_sleep_rpmh_clear', 'sheng_pdc_cfg_word', 'sheng_pdc_lid_arm',
               'armcpu_spi_attach', 'SHENG_PDC_LID_INTID', 'sheng_sleep_system_prepare', 'sheng_sleep_system_restore',
               'sheng_sleep_system_control', 'sheng_sleep_system_want_mmcx', 'sheng_sleep_system_want_mm1',
               'sheng_cpufreq_mem_sleep_votes', 'sheng_video_sleep_votes', 'xo.lvl'):
    if marker not in system_src:
        fail(f'ShengSleepSystem.cpp missing {marker!r}')
# Default off: nothing is armed unless the control was set.
if not re.search(r'volatile uint32_t sheng_sleep_system_enabled\s*;', system_src):
    fail('sheng_sleep_system_enabled must be a zero-initialized global (default off)')
# Active TCSes (0..2) belong to the drivers that vote; the sets only use 3..6.
for forbidden in ('qcom_rpmh_active_request', 'CONTROL_TRIGGER'):
    if forbidden in system_src:
        fail(f'ShengSleepSystem.cpp must not send active requests ({forbidden!r})')

sleep_src = (PACKAGE / 'ShengSleep.cpp').read_text()
for marker in ('sheng_sleep_system_prepare', 'sheng_sleep_system_restore', 'sheng_sleep_system_wake_spi', 'SHENG_PDC_LID_INTID'):
    if marker not in sleep_src:
        fail(f'ShengSleep.cpp missing {marker!r}')
prepare = sleep_src[sleep_src.index('void prepare()'):sleep_src.index('int shouldWake(')]
restore = sleep_src[sleep_src.index('void restore()'):sleep_src.index('void tick()')]
if 'sheng_sleep_system_prepare' not in prepare or 'sheng_sleep_system_restore' not in restore:
    fail('the system-level sets must be written in prepare and taken back in restore')

export_src = (PACKAGE / 'BootDiagExport.c').read_text()
for marker in ('unixnu_sleep_system', 'sheng_sleep_system_control', 'sheng_sleep_system_stats', '[sleep sys]'):
    if marker not in export_src:
        fail(f'BootDiagExport.c missing {marker!r}')
if 'unixnu_sleep_system, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,' not in export_src:
    fail('kern.unixnu_sleep_system must be root-only RW (no CTLFLAG_ANYBODY)')

for name, needle in (('CpuFreqProbe.cpp', 'sheng_cpufreq_mem_sleep_votes'), ('VideoProbe.cpp', 'sheng_video_sleep_votes')):
    if needle not in (PACKAGE / name).read_text():
        fail(f'{name} missing {needle!r}')

builder = (ROOT / 'scripts/build-gop-legacy-display-27.py').read_text()
if "'ShengSleepSystem.cpp'" not in builder or "'ShengSleepSystem.h'" not in builder:
    fail('build-gop-legacy-display-27.py does not build ShengSleepSystem.cpp')
# The lid's PDC line must never storm while awake (cd88cg: 184,000 interrupts a second): masked once attached, unmasked only for a
# sleep, masked again by the handler the moment it fires awake and after the wake.
attach_at = system_src.index('armcpu_spi_attach(SHENG_PDC_LID_INTID')
if 'armcpu_spi_mask(SHENG_PDC_LID_INTID, true)' not in system_src[attach_at:system_src.index('s.ready = true;', attach_at)]:
    fail('the lid line must be masked right after it is attached')
irq = system_src[system_src.index('void lidPdcIrq('):]
irq = irq[:irq.index('\n}\n')]
if 'armcpu_spi_mask(SHENG_PDC_LID_INTID, true)' not in irq:
    fail('the lid line handler must mask the line when it fires awake')
for marker in ('extern "C" void sheng_sleep_system_will_sleep', 'extern "C" void sheng_sleep_system_did_wake',
               'extern "C" int sheng_sleep_system_pdc_diag', 'sheng_pdc_lid_window'):
    if marker not in system_src:
        fail(f'ShengSleepSystem.cpp missing {marker!r}')
will = sleep_src[sleep_src.index('case kIOMessageSystemWillSleep:'):sleep_src.index('case kIOMessageSystemWillNotSleep:')]
if 'sheng_sleep_system_will_sleep()' not in will:
    fail('the will-sleep notification must open the lid line window')
for case in ('case kIOMessageSystemWillNotSleep:', 'case kIOMessageSystemHasPoweredOn:'):
    body = sleep_src[sleep_src.index(case):]
    body = body[:body.index('break;')]
    if 'sheng_sleep_system_did_wake()' not in body:
        fail(f'{case} must close the lid line window')
if '[sleep sys pdc]' not in export_src or 'sheng_sleep_system_pdc_diag' not in export_src:
    fail('BootDiagExport.c must report the lid line readbacks ([sleep sys pdc])')
gather = system_src[system_src.index('unsigned gatherVotes('):system_src.index('}  // namespace')]
if gather.index('s.mxcLevel') > gather.index('sheng_sleep_system_want_mmcx(control)'):
    fail('mxc.lvl must stay inside SHENG_SLEEP_SYS_RPMH (before the mmcx gate)')
if 'sheng_sleep_system_want_mm1(control) && s.mm1' not in gather:
    fail('MM1 must be gated by sheng_sleep_system_want_mm1(control)')
print('sleep system wiring: PASS')

#!/usr/bin/env python3
"""Host ASan/UBSan checks for ShengDisplayStandby.{h,cpp} and AppleARMBacklight BL_EN gating."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

with tempfile.TemporaryDirectory(prefix='display-standby-host-') as tmp:
    tmp_path = Path(tmp)
    for compiler, extra_flags, name in (
        ('cc', ['-std=c11'], 'display-standby-host-c'),
        ('c++', ['-x', 'c++', '-std=c++17'], 'display-standby-host-cxx'),
    ):
        exe = tmp_path / name
        build = subprocess.run(
            [compiler, *extra_flags, '-Wall', '-Wextra', '-Werror', '-O1', '-g',
             '-fsanitize=address,undefined', str(PACKAGE / 'tests/display_standby_host.c'),
             '-o', str(exe)],
            capture_output=True, text=True)
        if build.returncode != 0:
            sys.stderr.write(build.stderr)
            raise SystemExit(f'FAIL: display standby host tests ({compiler} build)')
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stderr.write(res.stderr)
        if res.returncode != 0:
            raise SystemExit(f'FAIL: display standby host tests ({compiler} run)')
        print(f'{compiler}: {res.stdout.strip()}')

# Verify AppleARMBacklight.cpp Stage 1A KTZ8866 BL_EN bit-6 gating wiring and safety invariants.
bl_src = (PACKAGE / 'AppleARMBacklight.cpp').read_text()
for marker in ('ShengDisplayStandby.h', 'SHENG_KTZ8866_REG_BL_EN', 'SHENG_KTZ8866_BL_EN_BIT',
               'StepReadBlEn', 'StepWriteBlEnPre', 'StepWriteBlEnPost',
               'backlight-bl-en', 'sheng_ktz8866_bl_en_value', 'native_backlight_bl_en'):
    if marker not in bl_src:
        raise SystemExit(f'FAIL: AppleARMBacklight.cpp missing {marker!r}')
for forbidden in ('0x09', 'LCD_BIAS'):
    if forbidden in bl_src:
        raise SystemExit(f'FAIL: AppleARMBacklight.cpp must NOT touch LCD_BIAS ({forbidden!r})')

# Verify ShengDisplayStandby.cpp Stage 1C/1D wiring and TDDI safety invariants.
standby_src = (PACKAGE / 'ShengDisplayStandby.cpp').read_text()
for marker in ('disp-standby', 'SHENG_DISP_MODE_AUDIT', 'sheng_disp_mmio_clocks_ready',
               'sheng_display_standby_probe', 'sheng_display_standby_diag_row',
               'sheng_display_standby_control', 'sheng_display_standby_notify',
               'sheng_display_standby_wait_awake', 'sheng_display_standby_sleep_quiesce',
               'sheng_display_standby_wake_async', 'sheng_disp_dma_pa_valid',
               'SHENG_MIPI_DCS_SET_DISPLAY_OFF', 'SHENG_MIPI_DCS_ENTER_SLEEP_MODE',
               'SHENG_MIPI_DCS_EXIT_SLEEP_MODE', 'SHENG_MIPI_DCS_SET_DISPLAY_ON',
               'sheng_touch_post_display_wake', 'gStandbyWaitNeeded'):
    if marker not in standby_src:
        raise SystemExit(f'FAIL: ShengDisplayStandby.cpp missing {marker!r}')
for forbidden in ('TLMM_BASE', '0x09', 'LCD_BIAS'):
    if forbidden in standby_src:
        raise SystemExit(f'FAIL: ShengDisplayStandby.cpp must NOT touch TDDI reset/bias ({forbidden!r})')

# Every error return in executeEnterStandby() after vblankSuspend(st) must restore DSI video regs and call vblankResume(st),
# otherwise a failed DCS 0x28/0x10 or INTF stop leaves [disp vblank] permanently stuck at susp=1.
enter_start = standby_src.index('bool executeEnterStandby(')
enter_end = standby_src.index('bool executeExitStandby(', enter_start)
enter_body = standby_src[enter_start:enter_end]
suspend_at = enter_body.index('vblankSuspend(st);')
after_suspend = enter_body[suspend_at:]
ret_positions = []
pos = 0
while True:
    idx = after_suspend.find('return false;', pos)
    if idx < 0:
        break
    ret_positions.append(idx)
    pos = idx + 1
if len(ret_positions) < 3:
    raise SystemExit(f'FAIL: expected >= 3 error returns after vblankSuspend(st), found {len(ret_positions)}')
for idx in ret_positions:
    window = after_suspend[max(0, idx - 260):idx]
    if 'vblankResume(st);' not in window:
        raise SystemExit(f'FAIL: executeEnterStandby() error return missing vblankResume(st): {window!r}')
    if 'restoreDsiVideoRegs(st);' not in window:
        raise SystemExit(f'FAIL: executeEnterStandby() error return missing restoreDsiVideoRegs(st): {window!r}')

# executeEnterStandby() runs unlocked across IOSleep(120), so it must take forSystemSleep captured under st->lock
# (combining st->inSystemSleep and sheng_system_sleeping) instead of reading st->inSystemSleep unlocked.
if 'bool forSystemSleep)' not in enter_body or 'sheng_panel_power_wanted(forSystemSleep ? 1 : 0)' not in enter_body:
    raise SystemExit('FAIL: executeEnterStandby() must use locked-captured forSystemSleep for panel bias cut')
if 'st->inSystemSleep' in enter_body:
    raise SystemExit('FAIL: executeEnterStandby() must not read st->inSystemSleep unlocked')
if '__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE)' not in standby_src:
    raise SystemExit('FAIL: standbyWorkerThread() must include sheng_system_sleeping when deciding system-sleep bias cut')
# Panel cold-init failure on wake must not send SLEEP_OUT/DISPLAY_ON and must use sheng_disp_standby_after_exit_ex().
exit_start = standby_src.index('bool executeExitStandby(')
exit_end = standby_src.index('void standbyWorkerThread(', exit_start)
exit_body = standby_src[exit_start:exit_end]
for marker in ('sheng_panel_power_needs_init()', 'if (!panelInitFailed) {', 'if ((panelInitFailed || !ok) && !finalRestore)'):
    if marker not in exit_body:
        raise SystemExit(f'FAIL: executeExitStandby() missing panel-init failure guard {marker!r}')
if 'sheng_disp_standby_after_exit_r9(' not in standby_src:
    raise SystemExit('FAIL: standbyWorkerThread() must use sheng_disp_standby_after_exit_ex() for wake failure recovery')

# standbyWaitAwakeSlow() must NEVER clear st->inSystemSleep (a late lockscreen frame must skip DPU MMIO, not cancel sleep),
# and sleep_quiesce() must arm gStandbyWaitNeeded so wait_awake() fast-path cannot bypass it.
wait_start = standby_src.index('bool standbyWaitAwakeSlow()')
wait_end = standby_src.index('extern "C" void sheng_display_standby_probe(', wait_start)
wait_body = standby_src[wait_start:wait_end]
if 'st->inSystemSleep = false;' in wait_body:
    raise SystemExit('FAIL: standbyWaitAwakeSlow() must never clear st->inSystemSleep')
if 'SHENG_DISP_WAIT_SKIP_FLIP' not in wait_body:
    raise SystemExit('FAIL: standbyWaitAwakeSlow() must return false on SHENG_DISP_WAIT_SKIP_FLIP')
quiesce_start = standby_src.index('extern "C" void sheng_display_standby_sleep_quiesce(')
quiesce_end = standby_src.index('extern "C" void sheng_display_standby_wake_async(', quiesce_start)
quiesce_body = standby_src[quiesce_start:quiesce_end]
if '__atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);' not in quiesce_body:
    raise SystemExit('FAIL: sheng_display_standby_sleep_quiesce() must arm gStandbyWaitNeeded')
# notify(true) must arm gStandbyWaitNeeded immediately so a flip calling wait_awake() during the 500 ms debounce
# cancels wantOff instead of letting the worker blank an actively flipping display.
notify_start = standby_src.index('extern "C" void sheng_display_standby_notify(')
notify_end = standby_src.index('extern "C" bool sheng_display_standby_wait_awake(', notify_start)
notify_body = standby_src[notify_start:notify_end]
if '__atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);' not in notify_body:
    raise SystemExit('FAIL: sheng_display_standby_notify(true) must arm gStandbyWaitNeeded during debounce')
if '__atomic_store_n(&gStandbyWaitNeeded, 0u, __ATOMIC_RELEASE);' not in notify_body:
    raise SystemExit('FAIL: sheng_display_standby_notify(false) must clear gStandbyWaitNeeded when awake')
# Verify BootDiagExport.c, LegacyDisplayProbe.cpp, ShengSleep.cpp, TouchProbe.cpp, and builder wiring.
export_src = (PACKAGE / 'BootDiagExport.c').read_text()
for marker in ('unixnu_panel_off_park', 'sheng_cpufreq_panel_off_park_control',
               'unixnu_disp_standby', 'sheng_display_standby_control',
               'native_backlight_bl_en', 'sheng_display_standby_diag_row'):
    if marker not in export_src:
        raise SystemExit(f'FAIL: BootDiagExport.c missing {marker!r}')
for sysctl_name in ('unixnu_panel_off_park', 'unixnu_disp_standby'):
    if f'{sysctl_name}, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,' not in export_src:
        raise SystemExit(f'FAIL: kern.{sysctl_name} must be root-only RW (no CTLFLAG_ANYBODY)')

probe_src = (PACKAGE / 'LegacyDisplayProbe.cpp').read_text()
if 'sheng_display_standby_probe' not in probe_src:
    raise SystemExit('FAIL: LegacyDisplayProbe.cpp missing sheng_display_standby_probe')

sleep_src = (PACKAGE / 'ShengSleep.cpp').read_text()
for marker in ('sheng_display_standby_sleep_quiesce', 'sheng_display_standby_wake_async'):
    if marker not in sleep_src:
        raise SystemExit(f'FAIL: ShengSleep.cpp missing {marker!r}')

touch_src = (PACKAGE / 'TouchProbe.cpp').read_text()
if 'sheng_touch_post_display_wake' not in touch_src:
    raise SystemExit('FAIL: TouchProbe.cpp missing sheng_touch_post_display_wake')

builder_src = (ROOT / 'scripts/build-gop-legacy-display-27.py').read_text()
for marker in ("'ShengDisplayStandby'", "'ShengDisplayStandby.cpp'", "'ShengDisplayStandby.h'"):
    if marker not in builder_src:
        raise SystemExit(f'FAIL: build-gop-legacy-display-27.py missing {marker}')

# R6/R7 wiring checks for sheng_display_standby_mmio_ready() and hardware safety
def require(cond, msg):
    if not cond:
        raise SystemExit(f'FAIL: {msg}')

mmio_fn = standby_src[standby_src.index('extern "C" bool sheng_display_standby_mmio_ready(void)'):standby_src.index('extern "C" void sheng_display_standby_sleep_quiesce(void)')]
require('IOLockLock' not in mmio_fn and 'IOSleep' not in mmio_fn and 'wantOff' not in mmio_fn, 'mmio_ready must be lock-free and side-effect-free')
require('sheng_disp_dpu_mmio_hw_ready(' in standby_src, 'sampleAuditLocked must include MDP CBCR in mmio_ready')
require('if (!ungateDispCcClocks(st)) {\n        return false;' in standby_src, 'executeExitStandby must stop on ungate failure')
worker_fn = standby_src[standby_src.index('void standbyWorkerThread('):standby_src.index('bool standbyWaitAwakeSlow()')]
exit_fn = standby_src[standby_src.index('bool executeExitStandby('):standby_src.index('void standbyWorkerThread(')]
wait_fast_fn = standby_src[standby_src.index('extern "C" bool sheng_display_standby_wait_awake(void)'):standby_src.index('extern "C" bool sheng_display_standby_mmio_ready(void)')]
probe_fn = standby_src[standby_src.index('extern "C" void sheng_display_standby_probe(void)'):standby_src.index('extern "C" int sheng_display_standby_control(')]
require('sheng_disp_standby_after_exit_r9(\n                action, ok ? 1 : 0, sheng_panel_power_needs_init(), isClocksGated(st) ? 1 : 0,\n                rollbackConfirmed ? 1 : 0, st->audit.consec_timeouts);' in worker_fn, 'standbyWorkerThread must call sheng_disp_standby_after_exit_r9 with clocksGated and rollbackConfirmed')
require('sheng_disp_publish_mmio_ready_after_exit(\n                ok ? 1 : 0, er.need_retry, er.next_state, st->inSystemSleep ? 1 : 0,\n                isClocksGated(st) ? 1 : 0, st->audit.mmio_ready)' in worker_fn, 'standbyWorkerThread must pass st->audit.mmio_ready to sheng_disp_publish_mmio_ready_after_exit')
require('sheng_disp_standby_plan(\n                st->mode, st->state, st->wantOff ? 1 : 0, sysSleeping ? 1 : 0, st->audit.consec_timeouts);' in worker_fn, 'standbyWorkerThread must pass sysSleeping to sheng_disp_standby_plan')
require(exit_fn.index('sheng_disp_dpu_mmio_hw_ready(gdsc, ahb, mdp)') < exit_fn.index('setupDsiLpCmd(st);'), 'executeExitStandby must re-verify DISP_CC hardware readiness BEFORE first DSI operation')
intf_rb_sec = exit_fn[exit_fn.index('if (!intfStarted)'):]
require('bool intfStopped = false;' in intf_rb_sec and 'if (!intfStopped)' in intf_rb_sec and 'sheng_disp_exit_rollback_confirmed(' in intf_rb_sec, 'executeExitStandby INTF failure rollback must verify intfStopped and DCS completion')
require('IOSleep(50);' in exit_fn and 'const bool offOk = sendDualDsiDcsShort(st, SHENG_MIPI_DCS_SET_DISPLAY_OFF, false);' in exit_fn, 'executeExitStandby rollback must check DCS results and keep 50 ms DISPLAY_OFF->SLEEP_IN delay')
require('sheng_disp_sleep_quiesce_can_power_off(st->state, isScanoutActive(st) ? 1 : 0, isPanelQuiesced(st) ? 1 : 0)' in quiesce_body and 'st->inSystemSleep = true;' in quiesce_body and '__atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);' in quiesce_body, 'sleep_quiesce must guard bias-cut/clock-gate on confirmed ASLEEP+!scanoutActive+panelQuiesced and clear gMmioReady')
require('__atomic_load_n(&gMmioReady, __ATOMIC_ACQUIRE) != 0u' in wait_fast_fn, 'wait_awake() fast-path must not pass when gMmioReady is 0')
require('kDispInitFailed' in probe_fn and 'kDispInitFailed' in wait_body, 'probe IOMallocData failure and wait_awake slow-path must track kDispInitFailed')
require('sheng_disp_cbcr_is_running(rd32(cc, rreg))' in standby_src, 'gateDispCcClocks rollback must check sheng_disp_cbcr_is_running')
require('sheng_disp_cbcr_is_running(rd32(cc, reg))' in standby_src, 'ungateDispCcClocks must check sheng_disp_cbcr_is_running')
require('__atomic_load_n(&st->clocksGated, __ATOMIC_ACQUIRE)' in standby_src and 'st->clocksGated =' not in standby_src, 'clocksGated must only be accessed atomically')
ctrl_fn = standby_src[standby_src.index('extern "C" int sheng_display_standby_control('):standby_src.index('extern "C" void sheng_display_standby_notify(')]
require(ctrl_fn.count('sheng_disp_fault_reset_plan(') >= 2, 'control() must use sheng_disp_fault_reset_plan in both low-mode and high-mode FAULTED reset branches')
require('!isClocksGated(st) && st->audit.mmio_ready != 0u' in notify_body, 'notify(false) must require !clocksGated && audit.mmio_ready')
wake_fn = standby_src[standby_src.index('extern "C" void sheng_display_standby_wake_async('):standby_src.index('extern "C" int sheng_dpu_vblank_register(')]
require('!st->active' in wake_fn and '!st->workerStarted) return;' not in wake_fn and 'syncMmioReadyLocked(st, st->audit.mmio_ready != 0u);' in wake_fn, 'wake_async() must resync gMmioReady even on no-worker audited instances')
no_worker_sec = wait_body[wait_body.index('if (!st->workerStarted)'):wait_body.index('uint64_t timeoutAbs')]
proceed_sec = wait_body[wait_body.index('if (plan == SHENG_DISP_WAIT_PROCEED)'):]
require(no_worker_sec.index('if (st->inSystemSleep)') < no_worker_sec.index('sampleAuditLocked(st);'), 'no-worker wait_awake slow-path must check inSystemSleep before sampleAuditLocked')
require('syncMmioReadyLocked(st, st->audit.mmio_ready != 0u);' in no_worker_sec and 'syncMmioReadyLocked(st, st->audit.mmio_ready != 0u);' in proceed_sec, 'standbyWaitAwakeSlow() must resync gMmioReady in both no-worker and worker PROCEED branches')

print('PASS: display standby, KTZ8866 BL_EN, and R6/R7/R8 mmio_ready wiring invariants')

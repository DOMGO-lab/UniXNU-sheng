#!/usr/bin/env python3
"""Host ASan/UBSan checks for ShengDisplayStandby.{h,cpp} and AppleARMBacklight BL_EN gating."""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

standby_src = (PACKAGE / 'ShengDisplayStandby.cpp').read_text()


def section(start, end):
    pos = standby_src.index(start)
    return standby_src[pos:standby_src.index(end, pos)]


with tempfile.TemporaryDirectory(prefix='display-standby-host-') as tmp:
    tmp_path = Path(tmp)
    (tmp_path / 'standby-state.inc').write_text(section('struct Region {', 'bool mapRegion('))
    (tmp_path / 'standby-irqs.inc').write_text(section('constexpr uint32_t kExtIrqBits', 'void sampleAuditLocked('))
    (tmp_path / 'standby-runtime.inc').write_text(
        section('bool gateDispCcClocks(', 'bool ungateDispCcClocks(') +
        section('void mdpIntrMaskClearLocked(', 'void vblankApplyHwLocked(') +
        section('extern "C" int sheng_dpu_vblank_register(', 'extern "C" void sheng_dpu_vblank_arm(') +
        section('extern "C" void sheng_ext_vblank_register(', 'extern "C" uint32_t sheng_ext_vblank_count(') +
        section('bool stopScanout(', 'void standbyWorkerThread(') +
        section('bool standbyWaitAwakeSlow()', '} // namespace') +
        section('extern "C" int sheng_display_standby_control(', 'extern "C" int sheng_dpu_vblank_register(') +
        standby_src[standby_src.index('extern "C" unsigned sheng_display_standby_diag_row('):])
    external = (PACKAGE / 'ShengExternalDisplay.cpp').read_text()
    (tmp_path / 'ext-isr.inc').write_text(external[external.index('    static void extVblankIsr('):
                                                  external.index('    static void vblankTimerFired(')])
    for compiler, extra_flags, name in (
        ('cc', ['-std=c11'], 'display-standby-host-c'),
        ('c++', ['-x', 'c++', '-std=c++17', '-DSHENG_TEST_STANDBY_RUNTIME', '-I', str(tmp_path)], 'display-standby-host-cxx'),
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
        res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=30)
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

# The worker captures the system sleep target before unlocking for the transition.
if 'bool forSystemSleep)' not in enter_body or 'sheng_panel_power_wanted(forSystemSleep ? 1 : 0)' not in enter_body:
    raise SystemExit('FAIL: executeEnterStandby() must use the captured system sleep target for panel bias cut')
if 'st->inSystemSleep' in enter_body:
    raise SystemExit('FAIL: standby entry must not read st->inSystemSleep unlocked')
if '__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE)' not in standby_src:
    raise SystemExit('FAIL: standbyWorkerThread() must include sheng_system_sleeping when deciding system-sleep bias cut')
# Panel cold-init failure on wake must not send SLEEP_OUT/DISPLAY_ON and must use sheng_disp_standby_after_exit_r9().
exit_start = standby_src.index('bool executeExitStandby(')
exit_end = standby_src.index('void standbyWorkerThread(', exit_start)
exit_body = standby_src[exit_start:exit_end]
for marker in ('sheng_panel_power_needs_init()', 'if (!panelInitFailed) {', 'if ((panelInitFailed || !ok) && !finalRestore)'):
    if marker not in exit_body:
        raise SystemExit(f'FAIL: executeExitStandby() missing panel-init failure guard {marker!r}')
if 'sheng_disp_standby_after_exit_r9(' not in standby_src:
    raise SystemExit('FAIL: standbyWorkerThread() must use sheng_disp_standby_after_exit_r9() for wake failure recovery')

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
if 'syncMmioReadyLocked(st, st->audit.mmio_ready != 0u)' not in notify_body:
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
require('st->state = er.next_state;' in worker_fn and
        'syncMmioReadyLocked(st, st->audit.mmio_ready != 0u);' in worker_fn.split('st->state = er.next_state;')[1],
        'worker must publish the shared readiness decision after exit')
require('st->mode, st->state, st->wantOff ? 1 : 0, sysSleeping ? 1 : 0, st->audit.consec_timeouts' in worker_fn,
        'worker must re-evaluate both sleep targets')
require('recovering = st->state == SHENG_DISP_STATE_RECOVERY_PENDING;' in worker_fn and
        'executeEnterStandby(st, recovering, action == SHENG_DISP_ACTION_ENTER_CLKGATE,' in worker_fn and
        'if (!prepareRecovery(st) || !rollbackExit(st)) return false;' in enter_body and
        'recovering ? SHENG_DISP_STATE_RECOVERY_PENDING' in worker_fn,
        'failed recovery stop must stay protected')
stop = section('bool stopScanout(', 'bool prepareRecovery(')
prepare = section('bool prepareRecovery(', 'bool rollbackExit(')
rollback = section('bool rollbackExit(', 'bool executeEnterStandby(')
for i in (1, 2):
    require(f'SHENG_DISP_INTF{i}_OFF + SHENG_DISP_INTF_TIMING_EN, 0u' in stop and
            f'SHENG_DISP_INTF{i}_OFF + SHENG_DISP_INTF_STATUS' in stop, 'must disable and poll both INTFs')
require('if (((s1 | s2) & SHENG_DISP_INTF_STATUS_ACTIVE) == 0u) {' in stop and
        standby_src.count('setScanoutActive(st, false);') == 1 and 'setScanoutActive(st, false);' in stop,
        'only a verified dual stop may clear scanout')
require(prepare.index('sheng_disp_dpu_mmio_hw_ready(') < prepare.index('if (isScanoutActive(st))') <
        prepare.index('if (!stopScanout(st, 40u, -25)) return false;') and
        exit_fn.index('if (!prepareRecovery(st)) return false;') < exit_fn.index('setupDsiLpCmd(st);'),
        'audit clocks and stop active scanout before DSI recovery')
early, late = exit_fn.split('if (!intfStarted)')
for branch in (early.split('if ((panelInitFailed || !ok) && !finalRestore)')[1], late.split('if (!finalRestore)')[1]):
    require('*rollbackConfirmedOut = rollbackExit(st);' in branch.split('return false;')[0],
            'each rollback branch must propagate the checked result')
require(not re.search(r'sheng_disp_exit_rollback_confirmed\s*\(\s*(1|true)', standby_src),
        'no assumed stop in rollback confirmation')
checks = ['!isScanoutActive(st) || stopScanout(st, 40u, -25)', 'if (!intfStopped)',
          'const bool offOk = sendDualDsiDcsShort(st, SHENG_MIPI_DCS_SET_DISPLAY_OFF, false);', 'IOSleep(50);',
          'const bool slpOk = sendDualDsiDcsShort(st, SHENG_MIPI_DCS_ENTER_SLEEP_MODE, false);', 'IOSleep(120);',
          'const bool panelQuiescedOk = offOk && slpOk;', 'setPanelQuiesced(st, panelQuiescedOk);',
          'sheng_disp_exit_rollback_confirmed(intfStopped, panelQuiescedOk)']
positions = [rollback.index(check) for check in checks]
require(positions == sorted(positions), 'both rollback paths require verified stop and ordered DCS results')
require('sheng_disp_sleep_quiesce_can_power_off(st->state, isScanoutActive(st) ? 1 : 0, isPanelQuiesced(st) ? 1 : 0)' in quiesce_body and
        'st->inSystemSleep = true;' in quiesce_body and '__atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);' in quiesce_body,
        'sleep_quiesce must guard bias cut and gating')
require('__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE) == kDispInitReady' in wait_fast_fn and
        '__atomic_load_n(&gMmioReady, __ATOMIC_ACQUIRE) != 0u' in wait_fast_fn,
        'wait fast path must be protected during probe')
alloc = probe_fn.split('IOMallocData(sizeof(StandbyState))', 1)[1].split('bzero(st,', 1)[0]
require('if (!st) {' in alloc and all(f'__atomic_store_n(&{key}, {val}, __ATOMIC_RELEASE);' in alloc.split('return;')[0]
        for key, val in [('gInitState', 'kDispInitFailed'), ('gMmioReady', '0u'), ('gStandbyWaitNeeded', '1u')]),
        'state allocation failure must fail closed')
require(probe_fn.index('dpLevel < 3u) return;') < probe_fn.index('__atomic_exchange_n(&claimed,') <
        probe_fn.index('__atomic_store_n(&gMmioReady, 0u,') < probe_fn.index('__atomic_store_n(&gStandbyWaitNeeded, 1u,') <
        probe_fn.index('__atomic_store_n(&gInitState, kDispInitInitializing, __ATOMIC_RELEASE)'),
        'only the requested probe owner may arm both guards before publishing initialization')
require(probe_fn.index('kDispInitInitializing') < probe_fn.index('IOMallocData(') < probe_fn.index('sampleAuditLocked(st);')
        < probe_fn.rindex('__atomic_store_n(&gState, st,') < probe_fn.index('kDispInitReady') < probe_fn.index('syncMmioReadyLocked('),
        'protect initialization through state publication')
require('sheng_disp_allow_null_state(__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE))' in wait_body,
        'null-state wait must only allow legacy pass-through')
sync = section('inline bool syncMmioReadyLocked(', 'bool mapRegion(')
for key, field in [('gMmioReady', 'mmio_ready'), ('gStandbyWaitNeeded', 'wait_needed')]:
    require(f'__atomic_store_n(&{key}, rs.{field}, __ATOMIC_RELEASE);' in sync, f'publish {key} from shared decision')
require('const bool canFlip = syncMmioReadyLocked(' in wait_body and 'const bool ready = syncMmioReadyLocked(' in wait_body,
        'waiting and PROCEED paths must honor the same readiness predicate')
require('sheng_disp_cbcr_is_running(rd32(cc, rreg))' in standby_src and 'sheng_disp_cbcr_is_running(rd32(cc, reg))' in standby_src,
        'gate rollback and ungate must verify running clocks')
require('__atomic_load_n(&st->clocksGated, __ATOMIC_ACQUIRE)' in standby_src and 'st->clocksGated =' not in standby_src,
        'clocksGated must only be accessed atomically')
ctrl_fn = section('extern "C" int sheng_display_standby_control(', 'extern "C" void sheng_display_standby_notify(')
require('sheng_disp_fault_reset_plan(' in ctrl_fn and 'st->state = fr.next_state;' in ctrl_fn and
        'syncMmioReadyLocked(' in ctrl_fn, 'apply fault reset at all modes')
wake_fn = section('extern "C" void sheng_display_standby_wake_async(', 'extern "C" int sheng_dpu_vblank_register(')
require('!st->active' in wake_fn and '!st->workerStarted) return;' not in wake_fn and 'syncMmioReadyLocked(' in wake_fn,
        'wake_async must resync even on no-worker audited instances')
no_worker = wait_body.split('if (!st->workerStarted)')[1].split('uint64_t timeoutAbs')[0]
require(no_worker.index('if (st->inSystemSleep)') < no_worker.index('sampleAuditLocked(st);') <
        no_worker.index('const bool ok = syncMmioReadyLocked('), 'check sleep before no-worker audit')
require('bool sheng_display_standby_mmio_ready(void) __attribute__((weak_import));' in
        (PACKAGE / 'ShengDisplayStandby.h').read_text(), 'preserve weak MMIO accessor')
require(mmio_fn.count('__atomic_load_n(') == 2 and '__atomic_store' not in mmio_fn and 'rd32(' not in mmio_fn,
        'MMIO query must remain a pure atomic read')
print('PASS: display standby, KTZ8866 BL_EN, bounded recovery, initialization and MMIO readiness wiring')

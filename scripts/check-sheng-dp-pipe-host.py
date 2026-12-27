#!/usr/bin/env python3
"""Run the external display's pipe start, stop, sleep teardown and mode changes against a model of the DPU's registers and of a dock."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'package'
source = (PACKAGE / 'ShengDp.cpp').read_text()


def function(signature):
    start = source.index(signature)
    opening = source.index('{', start)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


types = [function(s) + ';' for s in ('struct RegPair {', 'static const RegPair kQmpV4AuxCfg',
                                     'struct MmioWin {', 'struct ShengDpState {')]
code = [function(s) for s in ('bool waitMask(', 'bool dispccBranch(', 'bool dispccUpdateRcg(',
                              'bool dpHwPoweredLocked(', 'void syncDpHwOwnedLocked(',
                              'bool dispccDisableAuxClk(', 'bool dispccEnableAuxClk(', 'void phyPowerOff(',
                              'bool dispccEnableLinkClks(', 'bool dispccDisablePixelClk(', 'bool dispccDisableLinkClks(', 'bool dispccEnablePixelClk(',
                              'bool dpProgramStream(', 'void dpDpuWriteSsppFrame(', 'void dpDpuResetUbwcPipe(', 'void dpDpuObserveUbwcErrors(',
                              'void dpDpuProgramSspp(', 'bool dpDpuStopLocked(', 'bool dpQuiesceLinkLocked(ShengDpState *st, bool keepAux) {', 'bool dpDpuStartLocked(',
                              'bool dpDpuFlipLocked(', 'bool phyAuxInit(', 'bool retryStreamLocked(',
                              'uint64_t armWakePendingLocked(ShengDpState *st) {', 'bool dpHasActivePipeOrLinkLocked(',
                              'bool dpRoutingExhaustedLocked(',
                              'bool dpExplicitOffLocked(',
                              'bool dpPendingExplicitOffLocked(',
                              'bool dpTpgOnInFlightCurrentLocked(',
                              'bool dpTentativeTpgReviveLocked(',
                              'bool dpHasRecoveryForWithdrawnLocked(',
                              'void syncModeIdxLocked(',
                              'bool dpPendingForcedTrainLocked(',
                              'bool dpNeedsExtClockLocked(const ShengDpState *st) {',
                              'void failedPlugLocked(', 'bool trainAndStartLocked(',
                              'void clearSinkInfo(', 'bool dpConfigureMuxLocked(', 'void deliverHotplugLocked(', 'void disconnectHotplugLocked(', 'void notifyHotplugUnlocked(',
                              'static bool hotplugCurrentLocked(', 'bool sheng_dp_hotplug_current(', 'bool sheng_dp_commit_resume_mode(',
                              'void sheng_dp_set_hotplug_cb(',
                              'uint64_t nextExtClockDemandGenLocked(',
                              'bool dpRequestExtClockGen(', 'void dpCancelExtClockGen(',
                              'bool sheng_dp_request_ext_clock(',
                              'void sheng_dp_altmode_reset_link(',
                              'uint32_t sheng_dp_altmode_receive(', 'bool sheng_dp_dpu_start_checked(',
                              'bool teardownDpLocked(', 'bool sheng_dp_dpu_is_active(', 'bool sheng_dp_sleep_quiesce_failed(', 'bool sheng_dp_hw_owned(', 'bool dpRoutingCurrentLocked(', 'bool sheng_dp_set_sink_power(', 'void sheng_dp_sleep_quiesce(', 'void sheng_dp_sleep_wake(', 'int dpSettleIrqLocked(',
                              'bool dpKeepRunningLocked(', 'uint32_t dpMsSince(', 'unsigned sheng_dp_get_modes(', 'bool sheng_dp_get_resume_mode(', 'bool sheng_dp_get_selected_mode(', 'bool sheng_dp_dpu_start(',
                              'int sheng_dp_control(', 'bool dpTryPendingTeardownUnlocked(', 'void dpWorker(',
                              'bool sheng_dp_dpu_stop(', 'bool sheng_dp_dpu_flush_pending(', 'uint32_t sheng_dp_dpu_frame_count(')]
with tempfile.TemporaryDirectory() as tmp:
    out = Path(tmp)
    (out / 'sheng-dp-types.inc').write_text('\n\n'.join(types) + '\n')
    # Host register writes are synchronous, including on non-ARM builders.
    (out / 'sheng-dp-pipe.inc').write_text(('\n\n'.join(code) + '\n').replace(
        '__asm__ volatile("dsb sy" ::: "memory");', 'std::atomic_thread_fence(std::memory_order_seq_cst);'))
    exe = out / 'sheng-dp-pipe-host'
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-Wno-tautological-pointer-compare',
                    '-Wno-pointer-bool-conversion', '-Wno-address', '-Wno-unknown-warning-option', '-O1', '-g',
                    '-fsanitize=' + ('thread' if os.getenv('SHENG_DP_TSAN') == '1' else 'address,undefined'),
                    '-I', str(PACKAGE), '-I', str(out),
                    str(PACKAGE / 'tests/sheng_dp_pipe_host.cpp'), '-o', str(exe)], check=True)
    raise SystemExit(subprocess.run([str(exe)], env={**os.environ, 'UBSAN_OPTIONS': 'halt_on_error=1'}).returncode)

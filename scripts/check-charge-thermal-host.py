#!/usr/bin/env python3
"""Host ASan/UBSan test suite for PMK8550 ADC5_GEN3, Xiaomi sheng charging thermal policy, and ADSP OP_BATTERY_SET."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

REQUIRED_BATTERY_TOKENS = (
    'ShengAdc5Gen3.h',
    'ShengChargeThermal.h',
    'native_charge_thermal_stats',
    'sheng_adc5_find',
    'sheng_adc5_probe',
    'sheng_adc5_read_board_therms',
    'sheng_ct_step',
    'sheng_battmgr_set_thermal_level',
    'sheng_battmgr_set_fcc_ua',
    'sheng_battery_thermal_bypass_step_v2',
    'charge-thermal',
    'chargeThermalTimer',
    'kIOMessageSystemWillSleep',
    'kIOMessageSystemWillNotSleep',
    'ShengBatterySleep.h',
    'sheng_bat_sleep_sync_pm',
    'sheng_bat_sleep_allows_normal_thermal',
    'sheng_bat_sleep_request_sleep',
    'sheng_bat_sleep_evaluate',
    'sheng_bat_sleep_quiesce_poll',
    'sheng_bat_sleep_backoff_active',
    'sheng_battery_sleep_wake',
    'sheng_adsp_cancel_tag',
    'sheng_adsp_cancel_other_tags',
    'sheng_bat_sleep_can_pump',
    'sheng_bat_sleep_set_channel_up',
    'sheng_bat_sleep_shorten_timeout_ms',
    'logTerminalSleepIfNeeded',
    'sheng_adsp_send_epoch',
    'sheng_adsp_send_tracked',
    'sheng_adsp_request_reopen',
    'submittedReply',
    'sheng_adsp_channel_snapshot',
    'sendEpoch',
    'sheng_battmgr_send_failed',
)

battery_src = (PACKAGE / 'ShengBattery.cpp').read_text()
missing = [tok for tok in REQUIRED_BATTERY_TOKENS if tok not in battery_src]
if missing:
    raise SystemExit(f'FAIL charge-thermal contract: missing {missing} in ShengBattery.cpp')

diag_src = (PACKAGE / 'BootDiagExport.c').read_text()
if 'native_charge_thermal_stats' not in diag_src or 'charger-thermal:' not in diag_src:
    raise SystemExit('FAIL charge-thermal contract: missing charger-thermal export in BootDiagExport.c')

with tempfile.TemporaryDirectory() as tmp:
    exe_c = Path(tmp) / 'charge-thermal-host-c'
    exe_cpp = Path(tmp) / 'charge-thermal-host-cpp'
    subprocess.run([
        'cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
        str(PACKAGE / 'tests/charge_thermal_host.c'), str(PACKAGE / 'ShengBattmgr.c'), '-o', str(exe_c)
    ], check=True)
    out_c = subprocess.run([str(exe_c)], check=True, stdout=subprocess.PIPE, text=True).stdout.strip()

    # Compile the driver workloop and DSP queue against the real GLINK FIFOs.
    adsp = (PACKAGE / 'AdspProbe.cpp').read_text()
    def extract(src, start, end):
        return src[src.index(start):src.index(end, src.index(start))]
    def dsp(start, end):
        return extract(adsp, start, end)
    def battery(start, end):
        return extract(battery_src, start, end)
    (Path(tmp) / 'adsp-production.inc').write_text(
        dsp('enum MsgState', '}  // namespace') +
        dsp('struct ShengAdspChannel {', 'namespace {') +
        dsp('struct RouterInbox {', 'void routerThread(') +
        'static ShengAdspChannel gClients[1];\n' +
        dsp('void finishMessage(', 'void applyClients() {') +
        dsp('int allowPublish(', '// ---- the bring-up') +
        'void serviceFifo() {\n' + dsp('    for (unsigned i = 0; i < __atomic_load_n(&gClientCount', '    uint32_t up = 0;') + '}\n' +
        dsp('extern "C" uint64_t sheng_adsp_channel_epoch(', 'extern "C" int sheng_aoss_qmp_send(') +
        dsp('extern "C" int sheng_adsp_cancel_req_id(', 'extern "C" void sheng_battery_probe('))
    (Path(tmp) / 'battery-production.inc').write_text(
        battery('    IOTimerEventSource *request', '#if defined(XNU_TARGET_OS_OSX)') +
        battery('    void finishRequest()', '    void ucsiSend(') +
        battery('    static void dspState(', '    bool ucsiExplicitlyDisconnected(') +
        battery('    uint32_t bypassClearState(', '    void stepChargeThermal(') +
        battery('    void applyLimit(', '    void number(') +
        battery('    void completeCycle()', '    static void refreshAction('))
    (Path(tmp) / 'battery-hooks.inc').write_text(
        battery('extern "C" bool sheng_thermal_boost_snapshot', '// [0] stage') +
        battery('volatile uint64_t gLimitVersion;', 'constexpr uint64_t kSpmiCore') +
        battery('extern "C" void sheng_battery_write_charge_limit(', '// Nonblocking poke'))
    flags = ['-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined', '-I', str(PACKAGE)]
    objs = [str(Path(tmp) / 'hooks.o')]
    subprocess.run(['cc', '-std=c11', *flags, '-DHOST_HOOKS', '-c',
                    str(PACKAGE / 'tests/charge_thermal_host.c'), '-o', objs[0]], check=True)
    for name in ('QcomGlink', 'ShengBattmgr', 'ShengChargeAuth'):
        obj = str(Path(tmp) / (name + '.o'))
        subprocess.run(['cc', '-std=c11', *flags, '-c', str(PACKAGE / (name + '.c')), '-o', obj], check=True)
        objs.append(obj)
    host = Path(tmp) / 'battery-workloop'
    subprocess.run(['c++', '-std=c++17', *flags, '-I', tmp, '-x', 'c++',
                    str(PACKAGE / 'tests/charge_thermal_host.c'), '-x', 'none', *objs, '-o', str(host)], check=True)
    subprocess.run([str(host)], check=True)

    # Run the same worker turn as the kernel, with virtual time and transport.
    rpc = (PACKAGE / 'ShengFastRpc.cpp').read_text()
    def block(start, end):
        return rpc[rpc.index(start):rpc.index(end, rpc.index(start))]
    (Path(tmp) / 'fastrpc-production.inc').write_text(
        block('struct Region {', 'inline uint32_t rd32') +
        block('void onState(', 'uint32_t smmuRd(') +
        block('static uint8_t *frpcDmaVa', 'void fastrpcThread('))
    worker = Path(tmp) / 'fastrpc-worker'
    subprocess.run(['c++', '-x', 'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-O1',
                    '-fsanitize=address,undefined', '-I', tmp, '-I', str(PACKAGE),
                    str(PACKAGE / 'tests/sensors_fastrpc_host.c'), '-o', str(worker)], check=True)
    subprocess.run([str(worker)], check=True)

    # Also verify header C++17 cleanliness with -Wall -Wextra -Werror (matching kernel C++ flags).
    cpp_check = Path(tmp) / 'headers_check.cpp'
    cpp_check.write_text(
        '#include "ShengAdc5Gen3.h"\n'
        '#include "ShengChargeThermal.h"\n'
        '#include "ShengBattmgr.h"\n'
        '#include "ShengBatterySleep.h"\n'
        '#include "ThermalPolicy.h"\n'
        '#include "ShengAdspQueue.h"\n'
        'int main() {\n'
        '    ShengChargeThermal st{}; sheng_ct_init(&st);\n'
        '    int32_t mc = 0; return sheng_adc5_code_to_temp_mc(8192u, &mc) == 0 && mc == 25600 ? 0 : 1;\n'
        '}\n'
    )
    subprocess.run([
        'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', str(PACKAGE),
        str(cpp_check), '-o', str(exe_cpp)
    ], check=True)
    subprocess.run([str(exe_cpp)], check=True)

print(f'{out_c} (+ C++17 header check + {len(REQUIRED_BATTERY_TOKENS)} ShengBattery.cpp contract checks)')
sys.exit(0 if out_c.startswith('PASS') else 1)

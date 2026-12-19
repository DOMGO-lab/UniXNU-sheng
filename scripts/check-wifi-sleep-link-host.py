#!/usr/bin/env python3
"""Host tests of the Wi-Fi link across platform sleep (HANDOFF TODO-3.2): package/ShengWifiSleepLink.h with
package/tests/wifi_sleep_link_host.c, then the wiring (WifiNet.cpp, WifiProbe.cpp, BootDiagExport.c)."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'wifi-sleep-link-host'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                    str(PACKAGE / 'tests/wifi_sleep_link_host.c'), '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True)
    sys.stderr.write(result.stderr)
    if result.returncode != 0:
        raise SystemExit('FAIL: wifi sleep link host tests')
    print(result.stdout.strip())


def fail(message):
    raise SystemExit(f'FAIL: {message}')


net = (PACKAGE / 'WifiNet.cpp').read_text()
for marker in ('ShengWifiSleepLink.h', 'nw_wifi_m3_request', 'nw_wifi_m3_state', 'nw_wifi_teardown_pending', 'sheng_wifi_link_l2',
               'sheng_wifi_sleep_reached', 'SHENG_WIFI_SLEEP_M3', 'SHENG_WIFI_SLEEP_L2'):
    if marker not in net:
        fail(f'WifiNet.cpp missing {marker!r}')
# The wake undoes the steps in reverse: the link back up before M0 is asked for, the radio last.
wake = net[net.index('extern "C" void sheng_wifi_sleep_radio'):]
wake = wake[wake.index('gSleepRadioOff = false'):]
if not wake.index('sheng_wifi_link_l2(0)') < wake.index('nw_wifi_m3_request(0)') < wake.index('nw_wifi_power(1)'):
    fail('the wake must take the link out of L2, then out of M3, then turn the radio on')

probe = (PACKAGE / 'WifiProbe.cpp').read_text()
for marker in ('ShengWifiSleepLink.h', 'extern "C" int sheng_wifi_link_l2', 'sheng_pcie_cfg_save_list', 'sheng_pcie_pmcsr_word',
               'SHENG_PCIE_ELBI_PME_TURNOFF', 'sheng_pcie_ltssm_l2', 'sheng_pcie_link_up', 'SHENG_PCIE_PERST_GPIO', 'gLinkParkRequest',
               'gLinkParked', 'SHENG_PCIE_PARF_MAP_SIZE', 'sheng_pcie_sid_crc8', 'sheng_pcie_mem_window_word'):
    if marker not in probe:
        fail(f'WifiProbe.cpp missing {marker!r}')
# Exiting L2_IDLE on SM8550 DWC requires full host controller + QMP PHY reset, T_PVPERL settle with REFCLK/PHY stable,
# PERST# deassert, LTSSM_EN, iATU, CRS check, D0 before config restore, and ASPM restore from saved state.
l2_fn = probe[probe.index('extern "C" int sheng_wifi_link_l2'):probe.index('struct ControlClient')]
l2_enter = l2_fn[:l2_fn.index('if (!s.down) return 0;')]
l2_exit = l2_fn[l2_fn.index('if (!s.down) return 0;'):]
for step in ('s.aspmWasOn', 'sheng_pcie_cmd_disable_word', 'pcieHostTeardown('):
    if step not in l2_enter:
        fail(f'sheng_wifi_link_l2 enter path missing {step!r}')
for step in ('kTcsrClkref', 'pcieHostReinit(', 'SHENG_PCIE_T_PVPERL_MS', 'perst(s, 1);', 'SHENG_PCIE_PARF_LTSSM_EN',
             'pcieSetupAtu(', 'gCfg[0] != 0x110717cbu', 's.aspmWasOn'):
    if step not in l2_exit:
        fail(f'sheng_wifi_link_l2 exit path missing {step!r}')
if not (l2_exit.index('pcieHostReinit(') < l2_exit.index('SHENG_PCIE_T_PVPERL_MS') < l2_exit.index('perst(s, 1);')
        < l2_exit.index('SHENG_PCIE_PARF_LTSSM_EN') < l2_exit.index('pcieSetupAtu(') < l2_exit.index('gCfg[0] != 0x110717cbu')):
    fail('sheng_wifi_link_l2 exit order must be: host reinit -> T_PVPERL -> PERST# high -> LTSSM -> iATU -> endpoint CRS check')
if not l2_exit.index('sheng_pcie_pmcsr_word(') < l2_exit.index('s.saved[i]'):
    fail('sheng_wifi_link_l2 exit must transition endpoint to D0 before restoring saved config space')
# The worker must not touch the endpoint while the link is down: the park gate comes before nw_wifi_step in the loop.
loop = probe[probe.index('for (uint64_t n = 0;; ++n) {'):]
if not loop.index('gLinkParkRequest') < loop.index('nw_wifi_step()'):
    fail('the wireless worker must check the park request before it steps the stack')

export = (PACKAGE / 'BootDiagExport.c').read_text()
handler = export[export.index('static int unixnu_wifi_sleep_off'):]
handler = handler[:handler.index('SYSCTL_PROC')]
if 'sheng_wifi_sleep_level_valid' not in handler and 'value > 3' not in handler:
    fail('kern.unixnu_wifi_sleep_off must accept 0..3')
for marker in ('[wifi sleep]', 'm3=', 'l2='):
    if marker not in export:
        fail(f'BootDiagExport.c missing {marker!r}')
builder = (ROOT / 'scripts/build-ath12k-wifi.py').read_text()
for name in ('_nw_wifi_m3_request', '_nw_wifi_m3_state'):
    if f"'{name}'" not in builder:
        fail(f'build-ath12k-wifi.py must keep {name} (every other module global becomes _nwk_...)')
print('wifi sleep link wiring: PASS')

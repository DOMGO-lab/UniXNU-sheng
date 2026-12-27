#!/usr/bin/env python3
"""Host tests of the panel's power across sleep (HANDOFF TODO-3.3): package/ShengPanelPower.h and package/ShengDscPps.h with
package/tests/panel_power_host.c, then the wiring: ShengPanelPower.cpp is the only file that drives the rails and the reset, and
ShengDisplayStandby.cpp powers the panel up before its sleep-out (scripts/check-display-standby-host.py keeps Stages 1A-1D's files off
the bias)."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

with tempfile.TemporaryDirectory() as tmp:
    for compiler, std in (('cc', '-std=c11'), ('c++', '-std=c++17')):
        exe = Path(tmp) / f'panel-power-host-{compiler}'
        source = PACKAGE / 'tests/panel_power_host.c'
        args = [compiler, std, '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined']
        if compiler == 'c++':
            args += ['-x', 'c++']
        subprocess.run(args + [str(source), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stderr.write(result.stderr)
        if result.returncode != 0:
            raise SystemExit(f'FAIL: panel power host tests ({compiler})')
        print(f'{compiler}: {result.stdout.strip()}')


def fail(message):
    raise SystemExit(f'FAIL: {message}')


power = (PACKAGE / 'ShengPanelPower.cpp').read_text()
for marker in ('ShengPanelPower.h', 'sheng_panel_power_plan', 'sheng_panel_pin_is_output', 'sheng_nt36532e_pps',
               'sheng_nt36532e_dsc_regs', 'sheng_dsi_pack_packet',
               'sheng_nt36532e_pre_pps', 'sheng_nt36532e_post_pps', 'SHENG_PANEL_AVDD_GPIO', 'SHENG_PANEL_AVEE_GPIO',
               'SHENG_PANEL_RESET_GPIO', 'volatile uint32_t sheng_panel_bias_sleep;',
               'ShengPanelStateUninited', 'sheng_panel_state_after_on', 'sheng_panel_power_needs_init'):
    if marker not in power:
        fail(f'ShengPanelPower.cpp missing {marker!r}')

standby = (PACKAGE / 'ShengDisplayStandby.cpp').read_text()
for marker in ('sendDualDsiPacket', 'sheng_panel_power_off_abortable', 'sheng_panel_power_on_abortable(panelSend',
               'sheng_panel_power_wanted', 'sheng_panel_power_needs_init'):
    if marker not in standby:
        fail(f'ShengDisplayStandby.cpp missing {marker!r}')
for forbidden in ('TLMM_BASE', '0x09', 'LCD_BIAS', 'SHENG_PANEL_AVDD_GPIO', 'SHENG_PANEL_RESET_GPIO'):
    if forbidden in standby:
        fail(f'ShengDisplayStandby.cpp must leave the rails and the reset to ShengPanelPower.cpp ({forbidden!r})')
exit_fn = standby[standby.index('bool executeExitStandby('):]
exit_fn = exit_fn[:exit_fn.index('\n}\n')]
if not exit_fn.index('sheng_panel_power_on') < exit_fn.index('SHENG_MIPI_DCS_EXIT_SLEEP_MODE'):
    fail('the cold power-up must come before the sleep-out')
enter_fn = standby[standby.index('bool executeEnterStandby('):]
enter_fn = enter_fn[:enter_fn.index('\n}\n')]
if not enter_fn.index('SHENG_MIPI_DCS_ENTER_SLEEP_MODE') < enter_fn.index('sheng_panel_power_off'):
    fail('the bias may only go off after SLEEP_IN')

export = (PACKAGE / 'BootDiagExport.c').read_text()
for marker in ('unixnu_panel_bias_sleep', 'sheng_panel_power_control', '[panel power]'):
    if marker not in export:
        fail(f'BootDiagExport.c missing {marker!r}')
if 'unixnu_panel_bias_sleep, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,' not in export:
    fail('kern.unixnu_panel_bias_sleep must be root-only RW (no CTLFLAG_ANYBODY)')
builder = (ROOT / 'scripts/build-gop-legacy-display-27.py').read_text()
if "('ShengPanelPower', ())" not in builder:
    fail('build-gop-legacy-display-27.py does not build ShengPanelPower.cpp')
print('panel power wiring: PASS')

# Host test for real ShengPanelPower.cpp abort callback halting GPIO/reset delays and packet sends.
with tempfile.TemporaryDirectory() as tmp:
    inc = Path(tmp) / 'panel-power-abort.inc'
    s_start = power.index('struct PanelPower {')
    s_end = power.index('int setUp() {')
    e_start = power.index('extern "C" int sheng_panel_power_is_off(void)')
    inc.write_text((power[s_start:s_end] + '\n' + power[e_start:]).replace(
        '__asm__ volatile("dsb sy" ::: "memory");', '__atomic_thread_fence(__ATOMIC_SEQ_CST);'))
    driver = Path(tmp) / 'panel_power_abort_host.cpp'
    driver.write_text(r'''
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include "ShengPanelPower.h"
static unsigned gChecks = 0;
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "panel_abort:%d: FAILED: %s\n", __LINE__, #x); exit(1); } ++gChecks; } while (0)
using IOMemoryMap = void;
#define SHENG_PANEL_AVDD_GPIO 30u
#define SHENG_PANEL_AVEE_GPIO 31u
#define SHENG_PANEL_RESET_GPIO 133u
static uint64_t gNowMs = 0;
static unsigned gSleeps = 0, gSends = 0, gAbortAfterSleeps = 0;
static uint32_t gPinRegs[3][2] = {};
static uint64_t mach_absolute_time(void) { return gNowMs * 1000000ull; }
static void absolutetime_to_nanoseconds(uint64_t a, uint64_t *ns) { *ns = a; }
static void IOSleep(unsigned ms) { gNowMs += ms; ++gSleeps; }
static void IODelay(unsigned) {}
#include "panel-power-abort.inc"
static int abortCb(void *) { return gSleeps >= gAbortAfterSleeps ? 1 : 0; }
static int sendCb(void *, const uint8_t *, uint32_t) { ++gSends; return 0; }
int main() {
    PanelPower p{};
    for (unsigned i = 0; i < 3; ++i) p.va[i] = reinterpret_cast<uintptr_t>(gPinRegs[i]);
    p.ready = true;
    p.state = ShengPanelStateReady;
    gPanel = &p;
    // Abort mid-power-off delay: must not mark Off, must leave Uninited.
    gSleeps = 0; gAbortAfterSleeps = 1;
    CHECK(sheng_panel_power_off_abortable(abortCb, nullptr) == -2);
    CHECK(gSleeps == 1 && !sheng_panel_power_is_off() && sheng_panel_power_needs_init());
    // Abort mid-first-10ms-reset-delay (after AVDD=1, 1ms, AVEE=1, 1ms, Reset=0, first 5ms chunk):
    // must halt before Reset=1, send 0 init packets, and leave panel Uninited.
    p.state = ShengPanelStateOff;
    gPinRegs[0][1] = 0u;
    gPinRegs[1][1] = 0u;
    gPinRegs[2][1] = 0xdeadbeefu;
    gNowMs = 0u; gSleeps = 0u; gSends = 0u; gAbortAfterSleeps = 3u;
    CHECK(sheng_panel_power_on_abortable(sendCb, abortCb, nullptr) == -2);
    CHECK(gSleeps == 3u && gNowMs == 7u && gSends == 0u && sheng_panel_power_needs_init());
    CHECK(gPinRegs[0][1] == 2u && gPinRegs[1][1] == 2u && gPinRegs[2][1] == 0u);
    printf("panel power abort host: %u checks PASS\n", gChecks);
    return 0;
}
''')
    exe = Path(tmp) / 'panel-power-abort-host'
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-O1', '-g',
                    '-fsanitize=address,undefined', '-I', str(tmp), '-I', str(PACKAGE),
                    str(driver), '-o', str(exe)], check=True)
    res = subprocess.run([str(exe)], capture_output=True, text=True)
    sys.stderr.write(res.stderr)
    if res.returncode != 0:
        fail('panel power abort host test')
    print(res.stdout.strip())

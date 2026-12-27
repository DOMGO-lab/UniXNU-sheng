#!/usr/bin/env python3
"""Host ASan/UBSan and wiring checks for ShengDp (USB-C DisplayPort Alt-Mode)."""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

with tempfile.TemporaryDirectory(prefix='sheng-dp-host-') as tmp:
    tmp_path = Path(tmp)
    for compiler, extra_flags, name in (
        ('cc', ['-std=c11'], 'sheng-dp-core-c'),
        ('c++', ['-x', 'c++', '-std=c++17'], 'sheng-dp-core-cxx'),
    ):
        exe = tmp_path / name
        build = subprocess.run(
            [compiler, *extra_flags, '-Wall', '-Wextra', '-Werror', '-O1', '-g',
             '-fsanitize=address,undefined', str(PACKAGE / 'tests/sheng_dp_core_host.c'),
             '-o', str(exe)],
            capture_output=True, text=True)
        if build.returncode != 0:
            sys.stderr.write(build.stderr)
            raise SystemExit(f'FAIL: sheng dp host tests ({compiler} build)')
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stderr.write(res.stderr)
        if res.returncode != 0:
            raise SystemExit(f'FAIL: sheng dp host tests ({compiler} run)')
        print(f'{compiler}: {res.stdout.strip()}')

# Verify Phase 1 & Phase 2 wiring and safety invariants across board files.
dp_src = (PACKAGE / 'ShengDp.cpp').read_text()
for marker in (
    'PE_parse_boot_argn("dp"',
    'SHENG_DP_RO_CONST',
    'SHENG_GCC_USB3_COM_AUX_OFF',
    'SHENG_DP_MMIO_BASE',
    'SHENG_DISPCC_DPTX0_AUX_CBCR',
    'SHENG_DISPCC_DPTX0_LINK_CBCR',
    'SHENG_DISPCC_DPTX0_PIXEL0_CBCR',
    'SHENG_DP_HBR2_SCRAM_RESET',
    '0x00002000u',
    'SHENG_QMP_DP_PHY_PD_CTL',
    'SHENG_DP_P0_TPG_MAIN_CTRL',
    'kShengQmpV6DpSerdes',
    'kShengDpSwingHbrRbr',
    'dpTrainAt',
    'dpProgramStream',
    'wr32(ahb, SHENG_DP_INTR_STATUS, 0u)',
    'wr32(aux, SHENG_DP_HPD_INT_MASK, 0u)',
    'sheng_i2c_hub2_xfer',
    'qcom_ps5169_set_mode',
    'qcom_qmp_set_dp_mode',
    'sheng_dp_altmode_start',
    'sheng_dp_altmode_receive',
):
    if marker not in dp_src:
        raise SystemExit(f'FAIL: ShengDp.cpp missing {marker!r}')

qmp_tbl = (PACKAGE / 'ShengQmpDpTables.h').read_text()
for marker in ('kShengQmpV6DpSerdes', 'kShengDpSwingHbrRbr', 'kShengDpSwingHbr23', '__DATA_CONST,__const'):
    if marker not in qmp_tbl:
        raise SystemExit(f'FAIL: ShengQmpDpTables.h missing {marker!r}')

bat_src = (PACKAGE / 'ShengBattery.cpp').read_text()
for marker in ('sheng_dp_altmode_start', 'sheng_dp_altmode_receive', '32780u', 'sheng_dp_is_active'):
    if marker not in bat_src:
        raise SystemExit(f'FAIL: ShengBattery.cpp missing {marker!r}')

sleep_src = (PACKAGE / 'ShengSleep.cpp').read_text()
for marker in ('sheng_dp_sleep_quiesce', 'sheng_dp_sleep_wake'):
    if marker not in sleep_src:
        raise SystemExit(f'FAIL: ShengSleep.cpp missing {marker!r}')
if sleep_src.index('sheng_dp_sleep_quiesce()') > sleep_src.index('sheng_display_standby_sleep_quiesce()'):
    raise SystemExit('FAIL: ShengSleep.cpp must call sheng_dp_sleep_quiesce() BEFORE sheng_display_standby_sleep_quiesce()')

bl_src = (PACKAGE / 'AppleARMBacklight.cpp').read_text()
for marker in ('sheng_i2c_hub2_xfer', 'addr == kAddress', 'hub2XferAction', 'loop->runAction'):
    if marker not in bl_src:
        raise SystemExit(f'FAIL: AppleARMBacklight.cpp missing {marker!r}')

ldp_src = (PACKAGE / 'LegacyDisplayProbe.cpp').read_text()
for marker in ('sheng_dp_probe', 'sheng_external_display_static_init', 'sheng_ext_display_attach', 'dispext0'):
    if marker not in ldp_src:
        raise SystemExit(f'FAIL: LegacyDisplayProbe.cpp missing {marker!r}')

# Verify Phase 3 DPU 9.0, INTF_0 IRQ, ShengExternalDisplay, and SMMU slot isolation.
for marker in (
    'SHENG_DPU_CTL1',
    'SHENG_DPU_DMA4',
    'SHENG_DPU_INTF0',
    'SHENG_DPU_MERGE3D2',
    'sheng_dp_dpu_plan_mode',
    'sheng_dp_dpu_start',
    'sheng_dp_dpu_flip',
    'sheng_dp_dpu_flip_ubwc',
    'sheng_dp_dpu_stop',
    'sheng_dp_compute_sspp_frame',
    'dpDpuResetUbwcPipe',
    'dpDpuObserveUbwcErrors',
    'native_dpu_ubwc_ready',
    'native_dpu_ubwc_hbb',
    'sheng_dp_dpu_is_active',
    'sheng_dp_is_active',
    'sheng_dp_sleep_quiesce',
    'sheng_dp_sleep_wake',
    'sheng_dp_sink_ready_for_display',
    'sheng_ext_underrun_count',
    '0x00000011u',
    'dpQuiesceLinkLocked',
    'wr32(p0, SHENG_DP_P0_TIMING_ENG_EN, 0u)',
    'wr32(m, SHENG_DPU_MERGE3D2 + 0x004u, 0u)',
):
    if marker not in dp_src:
        raise SystemExit(f'FAIL: ShengDp.cpp missing Phase 3 {marker!r}')
phy_aux_fn = dp_src[dp_src.index('bool phyAuxInit('):dp_src.index('void phyCalibrateAux(')]
if 'dpQuiesceLinkLocked(st, true)' not in phy_aux_fn:
    raise SystemExit('FAIL: phyAuxInit() must quiesce active link/pixel clocks before DP_PHY_CTRL SW_RESET_PLL')
if phy_aux_fn.index('dpQuiesceLinkLocked(st, true)') > phy_aux_fn.index('SHENG_DP_PHY_CTRL, 0x5u'):
    raise SystemExit('FAIL: phyAuxInit() must call dpQuiesceLinkLocked() BEFORE SHENG_DP_PHY_CTRL SW_RESET_PLL')
if '+ 0x700u' in dp_src:
    raise SystemExit('FAIL: ShengDp.cpp must NOT write SM8650 UCSC +0x700u on SM8550 DPU 9.0 (SSPP len=0x344)')
if '0x01000011u' in dp_src or '(1u << 23)' in dp_src:
    raise SystemExit('FAIL: ShengDp.cpp must NOT write non-Linux INTF_CONFIG bit 23 or INTF_CONFIG2 bit 24')

standby_src = (PACKAGE / 'ShengDisplayStandby.cpp').read_text()
for marker in (
    'SHENG_DISP_MDP_IRQ_INTF0_VSYNC',
    'SHENG_DISP_MDP_IRQ_INTF0_UNDERRUN',
    'sheng_ext_vblank_register',
    'sheng_ext_vblank_enable',
    'sheng_ext_vblank_count',
    'sheng_ext_underrun_count',
    'sheng_dp_dpu_is_active',
):
    if marker not in standby_src:
        raise SystemExit(f'FAIL: ShengDisplayStandby.cpp missing {marker!r}')

ext_src = (PACKAGE / 'ShengExternalDisplay.cpp').read_text()
for marker in (
    'colorRemapMode = 0',
    'isMainDisplay() override { return false; }',
    'native_legacy_relbufinfo_notify_dispatch',
    'native_legacy_hotplug_notify',
    'extCleanDcachePoC',
    'sheng_external_display_allocate',
    'native_legacy_ioav_color(2, 8, 0, 0, 0, 1,',
    'extBackgroundOnlyState',
    'native_legacy_surface_bounds_bpp',
    'sheng_display_standby_ext_clock_ready',
    'sheng_system_sleeping',
    'dispClockReady',
    'native_dpu_ubwc_ready',
    'native_dpu_set_scanout_slot',
    'native_dpu_retain_ubwc_companion',
    'native_dpu_ubwc_companion_matches',
    'sheng_dp_ubwc_covers',
    'sheng_dp_dpu_flip_ubwc',
):
    if marker not in ext_src:
        raise SystemExit(f'FAIL: ShengExternalDisplay.cpp missing {marker!r}')
board_toml = (ROOT / 'board.toml').read_text()
if '"dp=3"' not in board_toml:
    raise SystemExit('FAIL: board.toml macOS kernel_args missing "dp=3"')
if 'bool sheng_dpu9_release_dma45(void)' not in dp_src:
    raise SystemExit('FAIL: DP must check the DMA4/5 handoff result')
# Run the production stream start with a failed handoff and exercise the actual
# external display overrides against the generated macOS ABI.
for check in ('check-sheng-dp-pipe-host.py', 'check-legacy-display-abi-host.py'):
    subprocess.run([sys.executable, ROOT / 'scripts' / check], check=True)
if 'native_legacy_ioav_color(2, 8, 0, 0, 0, 16,' in ext_src:
    raise SystemExit('FAIL: ShengExternalDisplay.cpp must NOT use Colorimetry=16 (triggers b3a8/mtlFmt=550 crash on external display)')

bld_src = (ROOT / 'scripts/build-gop-legacy-display-27.py').read_text()
for marker in ('ShengExternalDisplay.cpp', '__ZTV20ShengExternalDisplay', '__GLOBAL__sub_I_ShengExternalDisplay.cpp'):
    if marker not in bld_src:
        raise SystemExit(f'FAIL: build-gop-legacy-display-27.py missing {marker!r}')

# Compile the display's declarations against the actual UFS window when available.
# Standalone device checks still validate the external allocation without submodules.
slot_check = '#include <stdint.h>\n#include <stddef.h>\n'
for name in ('kExtSmmuSlotBase', 'kExtDirectSlots', 'kExtScratchSlot', 'kExtMaxPages'):
    declaration = re.search(rf'^constexpr unsigned {name}\s*=\s*[^;]+;', ext_src, re.M)
    if not declaration:
        raise SystemExit(f'FAIL: missing external display constant {name}')
    slot_check += declaration.group() + '\n'
slot_check += '''
static_assert(kExtSmmuSlotBase == 4 && kExtDirectSlots == 3);
static_assert(kExtScratchSlot == kExtSmmuSlotBase + kExtDirectSlots);
static_assert(kExtMaxPages == 8192);
'''
ufs = ROOT / 'drivers/ShengUfs'
includes = ['-I', str(ufs)]
if (ufs / 'NativeUfs.cpp').is_file():
    slot_check += '''
#include "SmmuTakeover.h"
static_assert(kDpuSmmuSlots > kDpuSmmuWritebackSlot && kDpuSmmuWritebackSlot == 12);
static_assert(kExtScratchSlot < kDpuSmmuWritebackSlot);
static_assert(kExtMaxPages <= kDpuSmmuSlotPages);
'''
    for gop in (ROOT / 'drivers/GopFramebuffer', ROOT.parent / 'GopFramebuffer',
                ROOT.parent / 'UniXNU/drivers/GopFramebuffer'):
        if (gop / 'NativeDpuBackend.h').is_file():
            includes += ['-I', str(gop)]
            slot_check += '''
#include "NativeDpuBackend.h"
constexpr unsigned dpSlots = ((1u << (kExtDirectSlots + 1)) - 1) << kExtSmmuSlotBase;
static_assert((native_dpu::kDefaultSlotMaskMultiDpSafe & dpSlots) == 0);
static_assert(native_dpu::kMaxDirectSlots <= kDpuSmmuWritebackSlot);
static_assert(native_dpu::kMaxSlotPages <= kDpuSmmuSlotPages);
'''
            break
subprocess.run(['c++', '-std=c++17', '-fsyntax-only', '-x', 'c++', *includes, '-'],
               input=slot_check, text=True, check=True)

bde_src = (PACKAGE / 'BootDiagExport.c').read_text()
for marker in ('unixnu_dp_status', 'unixnu_dp_ctrl', 'd_dp_status[] BDE_DC', 'd_dp_ctrl[] BDE_DC'):
    if marker not in bde_src:
        raise SystemExit(f'FAIL: BootDiagExport.c missing {marker!r}')

dwc3_path = ROOT / 'drivers/QcomDwc3/QcomDwc3.cpp'
if dwc3_path.is_file():
    dwc3_src = dwc3_path.read_text()
    for marker in ('qcom_ps5169_set_mode', 'qcom_qmp_set_dp_mode', 'gPhyMuxLock', 'gDpModeActive', 'gDpFourLane', 'gDpReverse'):
        if marker not in dwc3_src:
            raise SystemExit(f'FAIL: QcomDwc3.cpp missing {marker!r}')

print('PASS: sheng USB-C DP host tests and wiring invariants')

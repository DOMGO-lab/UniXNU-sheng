#!/usr/bin/env python3
"""Host tests for the touch stack: GENI SPI register model, NVT protocol/chip model, touch core, board helpers.

Run without the cross-compiler on PATH. These are model tests; none touches hardware.
"""
import subprocess
import sys
import re
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'
SPI = ROOT / 'drivers/QcomGeniSpi'
if not (SPI / 'GeniSpi.c').is_file():
    SPI = ROOT.parent / 'UniXNU/drivers/QcomGeniSpi'
FW = ROOT / '.cache/firmware/novatek/novatek_nt36532_n81a_fw_csot.bin'
CASES = [
    ('geni-spi', [SPI / 'Test/geni-spi.c', SPI / 'GeniSpi.c'], []),
    ('nvt-protocol', ['drivers/ShengNovatekTouch/Test/nvt-protocol.c', 'drivers/ShengNovatekTouch/NvtProtocol.c'],
     [str(FW)] if FW.is_file() else []),
    ('touch-core', ['drivers/ShengNovatekTouch/Test/touch-core.c', 'drivers/ShengNovatekTouch/NvtTouchCore.c'], []),
    ('touch-board', [PACKAGE / 'TouchBoardTests.c'], []),
]

with tempfile.TemporaryDirectory() as tmp:
    for name, sources, args in CASES:
        exe = Path(tmp) / name
        subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-fsanitize=address,undefined',
                        *[str(ROOT / s) for s in sources], '-o', str(exe)], check=True)
        out = subprocess.run([str(exe), *args], check=True, capture_output=True, text=True).stdout.strip().splitlines()
        print(f'{name}: {out[-1]}')
print('PASS: touch host tests (register/chip models only)')

# Every kernel archive with QUP users needs the shared GCC provider.
legacy = (ROOT / 'scripts/build-gop-legacy-display.py').read_text()
series27 = (ROOT / 'scripts/build-gop-legacy-display-27.py').read_text()
bluetooth = (ROOT / 'scripts/build-qca-bluetooth.py').read_text()
if not ("gcc_source = soc / 'Sm8550Gcc.c'" in legacy and
        'compile_command(record, gcc_source, gcc_obj,' in legacy and 'run(gcc_cmd' in legacy and
        re.search(r"'ar',\s*'rcs',\s*archive,\s*late,[^\]]*\bgcc_obj\b", legacy) and
        "gcc_sources = [gcc_source, soc / 'Sm8550GeniUart.h'" in legacy and '*gcc_sources' in legacy):
    raise SystemExit('FAIL: legacy board archive must build, link and track Sm8550Gcc')
if not ("'23F84'" in legacy and re.search(r"if gcc_only:.*?'ar', 'rcs', archive, gcc_obj\]", legacy, re.S)):
    raise SystemExit('FAIL: 23F84 needs the GCC archive with legacy display disabled')
if not (re.search(r"board_objects \+= .*'scripts/build-qca-bluetooth.py'", series27) and
        'input_objects += board_objects' in series27 and '*input_objects]' in series27 and
        re.search(r"sources \+= \[soc/f .*'Sm8550Gcc.c'", bluetooth)):
    raise SystemExit('FAIL: 27 board archive must include Sm8550Gcc through QcaBluetooth')
print('PASS: legacy and 27 board archives supply Sm8550Gcc')

# Exercise both forms of the shared QUP vote helper, including a PCIe
# update between taking a hypothetical stale snapshot and acquiring GCC.
with tempfile.TemporaryDirectory() as tmp:
    src = Path(tmp) / 'qup-votes.cpp'
    src.write_text(r'''
#include "TouchBoard.h"
#include <cassert>
#ifdef WITH_PROVIDER
static bool reject;
extern "C" bool sm8550_gcc_update32(volatile uint32_t *reg, uint32_t clear, uint32_t set) {
    assert(!clear && set == TB_VOTE_ALL);
    if (reject) return false;
    *reg |= 0x7fu;
    *reg |= set;
    return true;
}
#endif
int main() {
    assert(!sheng_qup_page_vote(0, TB_GCC_VOTE_ENABLE, TB_VOTE_ALL));
    uint32_t page[1024] = {};
    auto &reg = page[(TB_GCC_VOTE_ENABLE & 0xfff) / 4];
    reg = 1u << 30;
    const auto base = reinterpret_cast<uintptr_t>(page);
#ifdef WITH_PROVIDER
    reject = true;
    assert(!sheng_qup_page_vote(base, TB_GCC_VOTE_ENABLE, TB_VOTE_ALL) && reg == (1u << 30));
    reject = false;
#elif defined(KERNEL)
    assert(!sheng_qup_page_vote(base, TB_GCC_VOTE_ENABLE, TB_VOTE_ALL) && reg == (1u << 30));
    return 0;
#else
    reg |= 0x7fu;
#endif
    assert(sheng_qup_page_vote(base, TB_GCC_VOTE_ENABLE, TB_VOTE_ALL));
    assert(reg == ((1u << 30) | 0x7fu | TB_VOTE_ALL));
}
''')
    for flags in ([], ['-DKERNEL'], ['-DKERNEL', '-DWITH_PROVIDER']):
        exe = Path(tmp) / 'qup-votes'
        # Darwin's static linker needs an explicit allowlist for a missing weak import.
        weak = ['-Wl,-U,_sm8550_gcc_update32'] if sys.platform == 'darwin' and '-DWITH_PROVIDER' not in flags else []
        subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                        *flags, *weak, '-I', str(PACKAGE), str(src), '-o', str(exe)], check=True)
        subprocess.run([exe], check=True)
    for name, masks in [('TouchProbe', ['TB_VOTE_ALL', '1u']), ('AudioProbe', ['kVote1Bits', 'kVote2Bits', '1u']),
                        ('KeyboardProbe', ['kVoteBits', '1u']), ('AppleARMBacklight', ['kVoteBits'])]:
        source = (PACKAGE / (name + '.cpp')).read_text()
        votes = re.findall(r'!sheng_qup_(?:page_)?vote\([^;]*?, (\w+)\)', source)
        if sorted(votes) != sorted(masks):
            raise SystemExit(f'FAIL: {name} shared GCC vote masks or error handling')
    print('PASS: shared GCC set-only votes, provider rejection and standalone fallback')

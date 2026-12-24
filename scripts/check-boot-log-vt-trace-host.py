#!/usr/bin/env python3
"""Host ASan/UBSan check for VT-05: full 8-combination matrix, separate-TU type compatibility
([8][112] & [64][112]), BootLogDefaults.c -Werror build, build-time contract guard, and capacity validation."""
import ast
import importlib.util
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

PRODUCER_C = r"""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "VtHostTraceLog.h"

#ifdef PROD_CAP_8
#define PROD_CAP 8u
#elif defined(PROD_CAP_64)
#define PROD_CAP 64u
#else
#error "define PROD_CAP_8 or PROD_CAP_64"
#endif

#ifdef PROD_EXPORT_CAP
const uint32_t vt_host_trace_capacity = PROD_CAP;
#endif

char vt_host_trace[PROD_CAP][VT_HOST_TRACE_LINE_BYTES];
volatile uint32_t vt_host_trace_count = 0;

void prod_reset(void) {
  vt_host_trace_count = 0;
  memset(vt_host_trace, 0, sizeof(vt_host_trace));
}

void prod_push_line(uint32_t idx) {
  snprintf(vt_host_trace[idx % PROD_CAP], VT_HOST_TRACE_LINE_BYTES, "line-%u\nend", idx);
  vt_host_trace_count = idx + 1;
}
"""

READER_C = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "VtHostTraceLog.h"

extern __attribute__((weak_import)) char vt_host_trace[][VT_HOST_TRACE_LINE_BYTES];
extern volatile uint32_t vt_host_trace_count __attribute__((weak_import));
extern const uint32_t vt_host_trace_capacity __attribute__((weak_import));

extern void prod_reset(void);
extern void prod_push_line(uint32_t idx);

static void verify_dump(uint32_t total_written, uint32_t expect_cap) {
  prod_reset();
  for (uint32_t i = 0; i < total_written; ++i) prod_push_line(i);

  const uint32_t ring_cap = vt_host_trace_effective_capacity(&vt_host_trace_capacity);
  assert(ring_cap == expect_cap);
  if (expect_cap == 0u) {
    // Safe stop: reader must skip accessing vt_host_trace[] completely.
    assert(vt_host_trace_oldest_index(vt_host_trace_count, ring_cap) == 0u);
    return;
  }
  const uint32_t n = vt_host_trace_count;
  const uint32_t start = vt_host_trace_oldest_index(n, ring_cap);
  const uint32_t expected_start = total_written > expect_cap ? total_written - expect_cap : 0;
  assert(start == expected_start);

  uint32_t seen = 0;
  for (uint32_t i = start; i < n; ++i) {
    char row[160];
    snprintf(row, sizeof row, "[video vt log] %u %.110s", i, vt_host_trace[i % ring_cap]);
    for (char *c = row; *c; ++c) if (*c == '\n') *c = ' ';
    char want[160];
    snprintf(want, sizeof want, "[video vt log] %u line-%u end", i, i);
    assert(strcmp(row, want) == 0);
    ++seen;
  }
  assert(seen == (total_written > expect_cap ? expect_cap : total_written));
}

int main(void) {
  const uint32_t expect_cap = EXPECT_CAP;
  verify_dump(0, expect_cap);
  verify_dump(3, expect_cap);
  if (expect_cap > 0u) {
    verify_dump(expect_cap, expect_cap);
    verify_dump(expect_cap + 1, expect_cap);
    verify_dump(expect_cap * 3 + 5, expect_cap);
  } else {
    verify_dump(9, 0u);
    verify_dump(70, 0u);
  }

  const uint32_t bad_caps[] = {1u, 7u, 9u, 16u, 63u, 65u, 0xffffffffu};
  for (size_t i = 0; i < sizeof(bad_caps) / sizeof(bad_caps[0]); ++i) {
    assert(vt_host_trace_effective_capacity(&bad_caps[i]) == 0u);
  }
  const uint32_t zero_cap = 0u;
  const uint32_t expect_unexported = vt_host_trace_unexported_fallback();
  assert(vt_host_trace_effective_capacity(NULL) == expect_unexported);
  assert(vt_host_trace_effective_capacity(&zero_cap) == expect_unexported);
  return 0;
}
"""

DEFAULTS_STUB_C = r"""
#include "VtHostTraceLog.h"
__attribute__((weak, visibility("hidden"))) char vt_host_trace[VT_HOST_TRACE_MAX_CAPACITY][VT_HOST_TRACE_LINE_BYTES];
__attribute__((weak, visibility("hidden"))) volatile uint32_t vt_host_trace_count;
__attribute__((weak, visibility("hidden"))) const uint32_t vt_host_trace_capacity;
"""


def load_verify_contract_fn():
    src = (ROOT / 'scripts/build-gop-legacy-display-27.py').read_text()
    tree = ast.parse(src)
    fn_node = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'verify_vt_host_trace_contract')
    fn_src = ast.get_source_segment(src, fn_node)
    ns = {'Path': Path, 'subprocess': subprocess}
    exec(fn_src, ns)
    return ns['verify_vt_host_trace_contract']


def check_generated_bootlog_defaults(tmp: Path) -> bool:
    storage_script = ROOT.parent / 'UniXNU/scripts/build-sheng-source-storage.py'
    if not storage_script.exists():
        print('SKIP: UniXNU/scripts/build-sheng-source-storage.py not found')
        return False
    sys.path.insert(0, str(storage_script.parent))
    spec = importlib.util.spec_from_file_location('build_sheng_source_storage', storage_script)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    defaults_src = mod.weak_defaults(ROOT / 'package/BootLog.c')
    want_array = '__attribute__((weak, visibility("hidden"))) char vt_host_trace[VT_HOST_TRACE_MAX_CAPACITY][VT_HOST_TRACE_LINE_BYTES];'
    assert want_array in defaults_src, 'missing full-bound weak definition in BootLogDefaults.c'
    vt_lines = [line for line in defaults_src.splitlines() if 'vt_host_trace' in line]
    assert len(vt_lines) == 3, f'unexpected vt_host_trace defaults: {vt_lines}'
    for line in defaults_src.splitlines():
        if line.startswith('__attribute__((weak') and line.endswith(';'):
            assert '[]' not in line, f'incomplete tentative array in BootLogDefaults.c: {line}'
    vt_defaults_c = tmp / 'VtBootLogDefaults.c'
    vt_defaults_c.write_text('#include "VtHostTraceLog.h"\n' + '\n'.join(vt_lines) + '\n')
    for extra in ([], ['-DQCOM_IRIS_HEAP_TABLES']):
        cmd = [
            'clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wtentative-definition-array',
            '-fsyntax-only', '-I', str(ROOT / 'package'), *extra, str(vt_defaults_c),
        ]
        subprocess.run(cmd, check=True, timeout=60)
    print('PASS: generated BootLogDefaults.c vt_host_trace weak defs -Werror compile check (default + QCOM_IRIS_HEAP_TABLES)')
    return True


def check_bootlog_type_compat_probe(tmp: Path) -> None:
    bootlog = (ROOT / 'package/BootLog.c').read_text()
    decl_line = next(
        line.strip() for line in bootlog.splitlines()
        if 'extern __attribute__((weak_import)) char vt_host_trace' in line
    )
    probe_c = tmp / 'type_compat_probe.c'
    probe_c.write_text(
        '#include "VtHostTraceLog.h"\n'
        + decl_line + '\n'
        + '_Static_assert(__builtin_types_compatible_p(__typeof__(vt_host_trace), char[8][VT_HOST_TRACE_LINE_BYTES]),\n'
        + '               "BootLog.c vt_host_trace decl must be compatible with char[8][112]");\n'
        + '_Static_assert(__builtin_types_compatible_p(__typeof__(vt_host_trace), char[64][VT_HOST_TRACE_LINE_BYTES]),\n'
        + '               "BootLog.c vt_host_trace decl must be compatible with char[64][112]");\n'
    )
    subprocess.run(
        ['clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsyntax-only', '-I', str(ROOT / 'package'), str(probe_c)],
        check=True, timeout=30,
    )
    print('PASS: __builtin_types_compatible_p probe against real BootLog.c declaration ([8][112] & [64][112])')


def main():
    verify_contract = load_verify_contract_fn()
    run_cases = [
        ('1_exp8_reader_default',     ['-DPROD_CAP_8',  '-DPROD_EXPORT_CAP'], [],                           True,  8),
        ('2_exp8_reader_heap',        ['-DPROD_CAP_8',  '-DPROD_EXPORT_CAP'], ['-DQCOM_IRIS_HEAP_TABLES'],  True,  8),
        ('3_exp64_reader_default',    ['-DPROD_CAP_64', '-DPROD_EXPORT_CAP'], [],                           True,  64),
        ('4_exp64_reader_heap',       ['-DPROD_CAP_64', '-DPROD_EXPORT_CAP'], ['-DQCOM_IRIS_HEAP_TABLES'],  True,  64),
        ('5a_legacy64_static_weak',   ['-DPROD_CAP_64'],                      [],                           True,  64),
        ('5b_legacy64_dynamic_null',  ['-DPROD_CAP_64'],                      [],                           False, 64),
        ('6_legacy64_reader_heap',    ['-DPROD_CAP_64'],                      ['-DQCOM_IRIS_HEAP_TABLES'],  True,  0),
        ('7_legacy8_reader_heap',     ['-DPROD_CAP_8'],                       ['-DQCOM_IRIS_HEAP_TABLES'],  True,  0),
    ]
    with tempfile.TemporaryDirectory(prefix='vt05-host-') as td:
        tmp = Path(td)
        prod_c = tmp / 'producer.c'
        reader_c = tmp / 'reader.c'
        def_c = tmp / 'defaults.c'
        prod_c.write_text(PRODUCER_C)
        reader_c.write_text(READER_C)
        def_c.write_text(DEFAULTS_STUB_C)

        common = ['clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', '-g',
                  '-I', str(ROOT / 'package')]
        for name, pflags, rflags, with_defaults, expect_cap in run_cases:
            prod_o = tmp / f'{name}_prod.o'
            reader_o = tmp / f'{name}_reader.o'
            exe = tmp / name
            subprocess.run([*common, *pflags, '-c', str(prod_c), '-o', str(prod_o)], check=True, timeout=60)
            subprocess.run([*common, *rflags, f'-DEXPECT_CAP={expect_cap}u', '-c', str(reader_c), '-o', str(reader_o)],
                           check=True, timeout=60)
            objs = [str(prod_o), str(reader_o)]
            link_extra = []
            if with_defaults:
                def_o = tmp / f'{name}_def.o'
                subprocess.run([*common, '-Wtentative-definition-array', '-c', str(def_c), '-o', str(def_o)],
                               check=True, timeout=60)
                objs.append(str(def_o))
            else:
                link_extra = ['-Wl,-undefined,dynamic_lookup']
            subprocess.run(['clang', '-fsanitize=address,undefined', *objs, *link_extra, '-o', str(exe)],
                           check=True, timeout=60)
            subprocess.run([str(exe)], check=True, timeout=20)
            print('PASS:', name)

        # Combination 8 + R5 N1/N4/N5 contract tests for verify_vt_host_trace_contract().
        plain_cc = ['clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-g', '-I', str(ROOT / 'package')]
        unexp8_o = tmp / 'unexp8.o'
        unexp64_o = tmp / 'unexp64.o'
        exp8_o = tmp / 'exp8.o'
        subprocess.run([*plain_cc, '-DPROD_CAP_8', '-c', str(prod_c), '-o', str(unexp8_o)], check=True, timeout=60)
        subprocess.run([*plain_cc, '-DPROD_CAP_64', '-c', str(prod_c), '-o', str(unexp64_o)], check=True, timeout=60)
        subprocess.run([*plain_cc, '-DPROD_CAP_8', '-DPROD_EXPORT_CAP', '-c', str(prod_c), '-o', str(exp8_o)], check=True, timeout=60)

        # Conditional b42b99f-style producer (contains QCOM_IRIS_HEAP_TABLES in source, no capacity export):
        # non-heap (64-entry) MUST be accepted; heap (8-entry) MUST be rejected with DWARF/span error.
        cond_cpp = tmp / 'VtHostCond.cpp'
        cond_cpp.write_text(
            '#ifdef QCOM_IRIS_HEAP_TABLES\n'
            'char vt_host_trace[8][112];\n'
            '#else\n'
            'char vt_host_trace[64][112];\n'
            '#endif\n'
            'unsigned vt_host_trace_count;\n'
        )
        cond64_o = tmp / 'cond64.o'
        cond8_o = tmp / 'cond8.o'
        subprocess.run(['clang++', '-std=c++17', '-g', '-c', str(cond_cpp), '-o', str(cond64_o)], check=True, timeout=60)
        subprocess.run(['clang++', '-std=c++17', '-g', '-DQCOM_IRIS_HEAP_TABLES', '-c', str(cond_cpp), '-o', str(cond8_o)], check=True, timeout=60)
        verify_contract(cond64_o, cond_cpp, ())
        for flg in (('-DQCOM_IRIS_HEAP_TABLES',), ()):
            try:
                verify_contract(cond8_o, cond_cpp, flg)
            except SystemExit as e:
                assert '< 7168' in str(e) or 'DWARF declares' in str(e), str(e)
            else:
                raise AssertionError(f'conditional heap 8-entry producer was NOT rejected with flags {flg}')
        print('PASS: conditional b42b99f-style 64-entry accepted and 8-entry rejected')

        # R5 N4: Legacy fixed [64][112] producer (like d037ff9/5d78a21) MUST still be accepted even if
        # inherited compile flags contain -DQCOM_IRIS_HEAP_TABLES, because its proven DWARF type is char[64][112].
        legacy_fixed_cpp = tmp / 'VtHostLegacy64.cpp'
        legacy_fixed_cpp.write_text('char vt_host_trace[64][112];\nunsigned vt_host_trace_count;\n')
        legacy_fixed_o = tmp / 'legacy_fixed64.o'
        subprocess.run(['clang++', '-std=c++17', '-g', '-DQCOM_IRIS_HEAP_TABLES', '-c', str(legacy_fixed_cpp), '-o', str(legacy_fixed_o)], check=True, timeout=60)
        verify_contract(legacy_fixed_o, legacy_fixed_cpp, ('-DQCOM_IRIS_HEAP_TABLES',))
        print('PASS: R5 N4 legacy fixed [64][112] producer accepted under inherited -DQCOM_IRIS_HEAP_TABLES')

        # R5 N1 & N5: Unproven section span (no DWARF) MUST be rejected even when span == 7168!
        no_dwarf_64_o = tmp / 'nodwarf64.o'
        subprocess.run(['clang++', '-std=c++17', '-c', str(legacy_fixed_cpp), '-o', str(no_dwarf_64_o)], check=True, timeout=60)
        try:
            verify_contract(no_dwarf_64_o, legacy_fixed_cpp, ())
        except SystemExit as e:
            assert 'unproven section span' in str(e), str(e)
            print('PASS: R5 N1 unproven span == 7168 without DWARF rejected:', e)
        else:
            raise AssertionError('unproven section span without DWARF was NOT rejected')

        # R5 N5: Deterministic metadata tests via shimmed nm/otool/dwarfdump covering:
        # (a) missing symbol, (b) span is None, (c) padded span == 7168 without DWARF, (d) padded span > 7168 without DWARF.
        import os
        shim_dir = tmp / 'shim_bin'
        shim_dir.mkdir()
        fake_obj = tmp / 'fake.o'
        fake_obj.write_bytes(b'')
        def run_with_shim(nm_gu, nm_nm, otool_l, expect_substr):
            (shim_dir / 'nm').write_text(
                f'#!{sys.executable}\nimport sys\n'
                f'if "-gU" in sys.argv: print({nm_gu!r})\n'
                f'else: print({nm_nm!r})\n'
            )
            (shim_dir / 'otool').write_text(f'#!{sys.executable}\nprint({otool_l!r})\n')
            (shim_dir / 'dwarfdump').write_text(f'#!{sys.executable}\nimport sys; sys.exit(1)\n')
            for tool in ('nm', 'otool', 'dwarfdump'):
                (shim_dir / tool).chmod(0o755)
            old_path = os.environ['PATH']
            os.environ['PATH'] = f'{shim_dir}:{old_path}'
            try:
                verify_contract(fake_obj, cond_cpp, ())
            except SystemExit as e:
                assert expect_substr in str(e), f'expected {expect_substr!r} in {str(e)!r}'
            else:
                raise AssertionError(f'expected rejection containing {expect_substr!r}')
            finally:
                os.environ['PATH'] = old_path

        run_with_shim('_unrelated', '0000000000000000 (__DATA,__bss) external _unrelated', '', 'does not define vt_host_trace')
        run_with_shim('_vt_host_trace', '0000000000000400 (__DATA,__bss) external _vt_host_trace', '', 'could not determine span')
        run_with_shim(
            '_vt_host_trace\n_after',
            '0000000000000400 (__DATA,__bss) external _vt_host_trace\n0000000000002000 (__DATA,__bss) external _after',
            '',
            'unproven section span 7168',
        )
        run_with_shim(
            '_vt_host_trace\n_after',
            '0000000000000000 (__DATA,__bss) external _vt_host_trace\n0000000000002000 (__DATA,__bss) external _after',
            '',
            'unproven section span 8192',
        )
        print('PASS: R5 N5 deterministic metadata checks (missing sym, span is None, padded 7168, padded 8192)')

        dummy_cpp = tmp / 'VtHost.cpp'
        dummy_cpp.write_text('// dummy\n')
        try:
            verify_contract(unexp8_o, dummy_cpp, ())
        except SystemExit as e:
            assert '< 7168' in str(e), str(e)
            print('PASS: 8_unexp8_reader_default rejected at build time:', e)
        else:
            raise AssertionError('unexported 8-entry producer was NOT rejected by verify_vt_host_trace_contract()')
        verify_contract(unexp64_o, dummy_cpp, ())
        verify_contract(exp8_o, dummy_cpp, ('-DQCOM_IRIS_HEAP_TABLES',))
        print('PASS: verify_vt_host_trace_contract accepts proven 64-entry and exported 8-entry producers')

        # Invalid compile-time VT_HOST_TRACE_CAPACITY override must fail _Static_assert.
        bad_c = tmp / 'bad_cap.c'
        bad_c.write_text('#include "VtHostTraceLog.h"\nint x;\n')
        bad_res = subprocess.run(
            ['clang', '-std=c11', '-fsyntax-only', '-I', str(ROOT / 'package'), '-DVT_HOST_TRACE_CAPACITY=65u', str(bad_c)],
            capture_output=True, text=True, timeout=30,
        )
        assert bad_res.returncode != 0, 'invalid VT_HOST_TRACE_CAPACITY=65 unexpectedly compiled'
        print('PASS: invalid VT_HOST_TRACE_CAPACITY=65 rejected at compile time')

        check_bootlog_type_compat_probe(tmp)
        defaults_checked = check_generated_bootlog_defaults(tmp)

    bootlog = (ROOT / 'package/BootLog.c').read_text()
    assert 'vt_host_trace[64]' not in bootlog, 'hardcoded vt_host_trace[64] still in BootLog.c'
    assert 'vt_host_trace[i % 64]' not in bootlog, 'hardcoded % 64 still in BootLog.c'
    assert 'extern __attribute__((weak_import)) char vt_host_trace[][VT_HOST_TRACE_LINE_BYTES];' in bootlog
    assert 'vt_host_trace_effective_capacity' in bootlog
    def_status = 'BootLogDefaults.c VT weak defs -Werror' if defaults_checked else 'BootLogDefaults.c check SKIPPED'
    print(f'PASS: VT-05 full 8-combination matrix, type-compat probe, build contract, and {def_status}')


if __name__ == '__main__':
    main()

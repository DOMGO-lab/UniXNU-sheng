#!/usr/bin/env python3
"""Host ASan/UBSan check for VT-05: separate-TU type compatibility ([8][112] & [64][112]),
BootLogDefaults.c -Werror build, legacy fallback, and capacity validation."""
import importlib.util
import sys
from pathlib import Path
import subprocess
import tempfile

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
  verify_dump(expect_cap, expect_cap);
  verify_dump(expect_cap + 1, expect_cap);
  verify_dump(expect_cap * 3 + 5, expect_cap);

  const uint32_t bad_caps[] = {1u, 7u, 9u, 16u, 63u, 65u, 0xffffffffu};
  for (size_t i = 0; i < sizeof(bad_caps) / sizeof(bad_caps[0]); ++i) {
    assert(vt_host_trace_effective_capacity(&bad_caps[i]) == 0u);
  }
  const uint32_t zero_cap = 0u;
  assert(vt_host_trace_effective_capacity(NULL) == VT_HOST_TRACE_CAPACITY);
  assert(vt_host_trace_effective_capacity(&zero_cap) == VT_HOST_TRACE_CAPACITY);
  return 0;
}
"""

DEFAULTS_STUB_C = r"""
#include "VtHostTraceLog.h"
__attribute__((weak, visibility("hidden"))) char vt_host_trace[VT_HOST_TRACE_MAX_CAPACITY][VT_HOST_TRACE_LINE_BYTES];
__attribute__((weak, visibility("hidden"))) volatile uint32_t vt_host_trace_count;
__attribute__((weak, visibility("hidden"))) const uint32_t vt_host_trace_capacity;
"""


def check_generated_bootlog_defaults(tmp: Path) -> None:
    storage_script = ROOT.parent / 'UniXNU/scripts/build-sheng-source-storage.py'
    if not storage_script.exists():
        print('SKIP: UniXNU/scripts/build-sheng-source-storage.py not found')
        return
    sys.path.insert(0, str(storage_script.parent))
    spec = importlib.util.spec_from_file_location('build_sheng_source_storage', storage_script)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    defaults_src = mod.weak_defaults(ROOT / 'package/BootLog.c')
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
    print('PASS: generated BootLogDefaults.c vt_host_trace -Werror compile check (default + QCOM_IRIS_HEAP_TABLES)')


def main():
    # Separate-TU matrix covering exported 8/64 (with both reader macro states) + legacy static/dynamic fallbacks.
    cases = [
        ('exp8_reader_default',   ['-DPROD_CAP_8',  '-DPROD_EXPORT_CAP'], [],                           True,  8),
        ('exp8_reader_heap',      ['-DPROD_CAP_8',  '-DPROD_EXPORT_CAP'], ['-DQCOM_IRIS_HEAP_TABLES'],  True,  8),
        ('exp64_reader_default',  ['-DPROD_CAP_64', '-DPROD_EXPORT_CAP'], [],                           True,  64),
        ('exp64_reader_heap',     ['-DPROD_CAP_64', '-DPROD_EXPORT_CAP'], ['-DQCOM_IRIS_HEAP_TABLES'],  True,  64),
        ('legacy64_static_weak',  ['-DPROD_CAP_64'],                      [],                           True,  64),
        ('legacy64_dynamic_null', ['-DPROD_CAP_64'],                      [],                           False, 64),
        ('legacy8_static_heap',   ['-DPROD_CAP_8'],                       ['-DQCOM_IRIS_HEAP_TABLES'],  True,  8),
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
        for name, pflags, rflags, with_defaults, expect_cap in cases:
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

        # Invalid compile-time VT_HOST_TRACE_CAPACITY override must fail _Static_assert.
        bad_c = tmp / 'bad_cap.c'
        bad_c.write_text('#include "VtHostTraceLog.h"\nint x;\n')
        bad_res = subprocess.run(
            ['clang', '-std=c11', '-fsyntax-only', '-I', str(ROOT / 'package'), '-DVT_HOST_TRACE_CAPACITY=65u', str(bad_c)],
            capture_output=True, text=True, timeout=30,
        )
        assert bad_res.returncode != 0, 'invalid VT_HOST_TRACE_CAPACITY=65 unexpectedly compiled'
        print('PASS: invalid VT_HOST_TRACE_CAPACITY=65 rejected at compile time')

        check_generated_bootlog_defaults(tmp)

    bootlog = (ROOT / 'package/BootLog.c').read_text()
    assert 'vt_host_trace[64]' not in bootlog, 'hardcoded vt_host_trace[64] still in BootLog.c'
    assert 'vt_host_trace[i % 64]' not in bootlog, 'hardcoded % 64 still in BootLog.c'
    assert 'extern __attribute__((weak_import)) char vt_host_trace[][VT_HOST_TRACE_LINE_BYTES];' in bootlog
    assert 'vt_host_trace_effective_capacity' in bootlog
    print('PASS: VT-05 separate-TU compatibility ([8][112] & [64][112]), BootLogDefaults.c -Werror, and fallback matrix')


if __name__ == '__main__':
    main()

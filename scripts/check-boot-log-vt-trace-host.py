#!/usr/bin/env python3
"""Host ASan/UBSan check for VT-05: vt_host_trace ring capacity, BootLogDefaults.c -Werror build, and legacy fallback."""
import importlib.util
import sys
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "VtHostTraceLog.h"

#ifdef TEST_CAP_8
const uint32_t vt_host_trace_capacity = 8;
char vt_host_trace[8][VT_HOST_TRACE_LINE_BYTES];
#define REAL_CAP 8u
#elif defined(TEST_CAP_64)
const uint32_t vt_host_trace_capacity = 64;
char vt_host_trace[64][VT_HOST_TRACE_LINE_BYTES];
#define REAL_CAP 64u
#elif defined(TEST_LEGACY_DYNAMIC_64)
// Dynamic host link without vt_host_trace_capacity: weak_import resolves to NULL.
extern const uint32_t vt_host_trace_capacity __attribute__((weak_import));
char vt_host_trace[64][VT_HOST_TRACE_LINE_BYTES];
#define REAL_CAP 64u
#elif defined(TEST_LEGACY_STATIC_WEAK_ZERO_64)
// Static kernel link against legacy QcomIris: BootLogDefaults.c provides a zero-initialized weak definition.
__attribute__((weak, visibility("hidden"))) const uint32_t vt_host_trace_capacity;
char vt_host_trace[64][VT_HOST_TRACE_LINE_BYTES];
#define REAL_CAP 64u
#elif defined(TEST_LEGACY_STATIC_WEAK_ZERO_HEAP_8)
__attribute__((weak, visibility("hidden"))) const uint32_t vt_host_trace_capacity;
char vt_host_trace[8][VT_HOST_TRACE_LINE_BYTES];
#define REAL_CAP 8u
#else
#error "define a valid TEST_* mode"
#endif

volatile uint32_t vt_host_trace_count = 0;

static void push_line(uint32_t idx) {
  snprintf(vt_host_trace[idx % REAL_CAP], VT_HOST_TRACE_LINE_BYTES, "line-%u\nend", idx);
  vt_host_trace_count = idx + 1;
}

static void verify_dump(uint32_t total_written) {
  vt_host_trace_count = 0;
  memset(vt_host_trace, 0, sizeof(vt_host_trace));
  for (uint32_t i = 0; i < total_written; ++i) push_line(i);

  const uint32_t ring_cap = vt_host_trace_effective_capacity(&vt_host_trace_capacity);
  assert(ring_cap == REAL_CAP);
  const uint32_t n = vt_host_trace_count;
  const uint32_t start = vt_host_trace_oldest_index(n, ring_cap);
  const uint32_t expected_start = total_written > REAL_CAP ? total_written - REAL_CAP : 0;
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
  assert(seen == (total_written > REAL_CAP ? REAL_CAP : total_written));
}

int main(void) {
  verify_dump(0);
  verify_dump(3);
  verify_dump(REAL_CAP);
  verify_dump(REAL_CAP + 1);
  verify_dump(REAL_CAP * 3 + 5);
  // Invalid non-zero exported capacities must be rejected safely.
  const uint32_t bad_caps[] = {1u, 7u, 9u, 16u, 63u, 65u, 0xffffffffu};
  for (size_t i = 0; i < sizeof(bad_caps) / sizeof(bad_caps[0]); ++i) {
    assert(vt_host_trace_effective_capacity(&bad_caps[i]) == 0u);
  }
  // Unexported (NULL or 0 weak default) falls back to VT_HOST_TRACE_CAPACITY.
  const uint32_t zero_cap = 0u;
  assert(vt_host_trace_effective_capacity(NULL) == VT_HOST_TRACE_CAPACITY);
  assert(vt_host_trace_effective_capacity(&zero_cap) == VT_HOST_TRACE_CAPACITY);
  return 0;
}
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
    modes = [
        ('TEST_CAP_8', []),
        ('TEST_CAP_64', []),
        ('TEST_LEGACY_DYNAMIC_64', ['-Wl,-undefined,dynamic_lookup']),
        ('TEST_LEGACY_STATIC_WEAK_ZERO_64', []),
        ('TEST_LEGACY_STATIC_WEAK_ZERO_HEAP_8', ['-DQCOM_IRIS_HEAP_TABLES']),
    ]
    with tempfile.TemporaryDirectory(prefix='vt05-host-') as td:
        tmp = Path(td)
        src = tmp / 'harness.c'
        src.write_text(HARNESS)
        for mode, extra in modes:
            exe = tmp / mode
            cmd = [
                'clang', '-std=c11', '-Wall', '-Wextra', '-Werror',
                '-fsanitize=address,undefined', '-g',
                '-I', str(ROOT / 'package'),
                f'-D{mode}', *extra, str(src), '-o', str(exe),
            ]
            subprocess.run(cmd, check=True, timeout=60)
            subprocess.run([str(exe)], check=True, timeout=20)
            print('PASS:', mode)
        check_generated_bootlog_defaults(tmp)

    bootlog = (ROOT / 'package/BootLog.c').read_text()
    assert 'vt_host_trace[64]' not in bootlog, 'hardcoded vt_host_trace[64] still in BootLog.c'
    assert 'vt_host_trace[][VT_HOST_TRACE_LINE_BYTES]' not in bootlog, 'incomplete array breaks BootLogDefaults.c'
    assert 'vt_host_trace[i % 64]' not in bootlog, 'hardcoded % 64 still in BootLog.c'
    assert 'vt_host_trace_effective_capacity' in bootlog
    print('PASS: VT-05 vt_host_trace ring capacity (8, 64, static/dynamic legacy fallback, BootLogDefaults.c -Werror)')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Host ASan/UBSan check for VT-05: vt_host_trace ring capacity (8-entry, 64-entry, legacy fallback, and wrap-around)."""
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
#elif defined(TEST_LEGACY_64)
// No vt_host_trace_capacity symbol exported (decclose1 compatibility): weak_import resolves to NULL.
extern const uint32_t vt_host_trace_capacity __attribute__((weak_import));
char vt_host_trace[64][VT_HOST_TRACE_LINE_BYTES];
#define REAL_CAP 64u
#else
#error "define TEST_CAP_8, TEST_CAP_64, or TEST_LEGACY_64"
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
  // Invalid exported capacities (0 or >64) must be rejected safely.
  const uint32_t zero_cap = 0, huge_cap = 65;
  assert(vt_host_trace_effective_capacity(&zero_cap) == 0);
  assert(vt_host_trace_effective_capacity(&huge_cap) == 0);
  return 0;
}
"""

def main():
    with tempfile.TemporaryDirectory(prefix='vt05-host-') as td:
        tmp = Path(td)
        src = tmp / 'harness.c'
        src.write_text(HARNESS)
        for mode in ('TEST_CAP_8', 'TEST_CAP_64', 'TEST_LEGACY_64'):
            exe = tmp / mode
            cmd = [
                'clang', '-std=c11', '-Wall', '-Wextra', '-Werror',
                '-fsanitize=address,undefined', '-g',
                '-I', str(ROOT / 'package'),
                f'-D{mode}', str(src), '-o', str(exe),
            ]
            if mode == 'TEST_LEGACY_64':
                cmd += ['-Wl,-undefined,dynamic_lookup']
            subprocess.run(cmd, check=True, timeout=60)
            subprocess.run([str(exe)], check=True, timeout=20)
            print('PASS:', mode)
    # Also verify BootLog.c references VtHostTraceLog.h and no hardcoded vt_host_trace[64] or % 64 remains.
    bootlog = (ROOT / 'package/BootLog.c').read_text()
    assert 'vt_host_trace[64]' not in bootlog, 'hardcoded vt_host_trace[64] still in BootLog.c'
    assert 'vt_host_trace[i % 64]' not in bootlog, 'hardcoded % 64 still in BootLog.c'
    assert 'vt_host_trace_effective_capacity' in bootlog
    print('PASS: VT-05 vt_host_trace ring capacity (8, 64, legacy fallback, wrap-around, BootLog.c check)')

if __name__ == '__main__':
    main()

// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef SHENG_VT_HOST_TRACE_LOG_H
#define SHENG_VT_HOST_TRACE_LOG_H

#include <stdint.h>

// Shared capacity contract with QcomIris/kernel/VtHost.cpp.
// QcomIris exports extern "C" const uint32_t vt_host_trace_capacity (8 when QCOM_IRIS_HEAP_TABLES is set,
// 64 otherwise). When linked against an older QcomIris without that symbol (e.g. decclose1), BootLog.c falls
// back to VT_HOST_TRACE_CAPACITY (64 by default, or 8 when compiled with QCOM_IRIS_HEAP_TABLES).
#ifndef VT_HOST_TRACE_CAPACITY
#ifdef QCOM_IRIS_HEAP_TABLES
#define VT_HOST_TRACE_CAPACITY 8u
#else
#define VT_HOST_TRACE_CAPACITY 64u
#endif
#endif

#define VT_HOST_TRACE_LINE_BYTES 112u
#define VT_HOST_TRACE_MAX_CAPACITY 64u

static inline uint32_t vt_host_trace_effective_capacity(const uint32_t *exported_capacity) {
  if (exported_capacity) {
    const uint32_t c = *exported_capacity;
    return (c > 0u && c <= VT_HOST_TRACE_MAX_CAPACITY) ? c : 0u;
  }
  return VT_HOST_TRACE_CAPACITY;
}

static inline uint32_t vt_host_trace_oldest_index(uint32_t count, uint32_t ring_capacity) {
  if (!ring_capacity || !count) return 0u;
  return count > ring_capacity ? count - ring_capacity : 0u;
}

#endif

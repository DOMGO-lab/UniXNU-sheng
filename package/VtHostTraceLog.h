// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef SHENG_VT_HOST_TRACE_LOG_H
#define SHENG_VT_HOST_TRACE_LOG_H

#include <stdint.h>

// Shared capacity contract with QcomIris/kernel/VtHost.cpp.
// New QcomIris exports extern "C" const uint32_t vt_host_trace_capacity (8 when QCOM_IRIS_HEAP_TABLES is set,
// 64 otherwise). Legacy QcomIris (e.g. d037ff9, decclose1) does not export that symbol: in static kernel links
// BootLogDefaults.c provides a zero-initialized weak definition, and in dynamic host links weak_import resolves
// to NULL. In either unexported case, fall back to VT_HOST_TRACE_CAPACITY.
#define VT_HOST_TRACE_HEAP_CAPACITY 8u
#define VT_HOST_TRACE_MAX_CAPACITY 64u
#define VT_HOST_TRACE_LINE_BYTES 112u

#ifndef VT_HOST_TRACE_CAPACITY
#ifdef QCOM_IRIS_HEAP_TABLES
#define VT_HOST_TRACE_CAPACITY VT_HOST_TRACE_HEAP_CAPACITY
#else
#define VT_HOST_TRACE_CAPACITY VT_HOST_TRACE_MAX_CAPACITY
#endif
#endif

#if defined(__cplusplus)
static_assert(VT_HOST_TRACE_CAPACITY == VT_HOST_TRACE_HEAP_CAPACITY ||
              VT_HOST_TRACE_CAPACITY == VT_HOST_TRACE_MAX_CAPACITY,
              "VT_HOST_TRACE_CAPACITY must be 8 or 64");
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(VT_HOST_TRACE_CAPACITY == VT_HOST_TRACE_HEAP_CAPACITY ||
               VT_HOST_TRACE_CAPACITY == VT_HOST_TRACE_MAX_CAPACITY,
               "VT_HOST_TRACE_CAPACITY must be 8 or 64");
#endif

static inline uint32_t vt_host_trace_is_valid_capacity(uint32_t c) {
  return c == VT_HOST_TRACE_HEAP_CAPACITY || c == VT_HOST_TRACE_MAX_CAPACITY;
}

static inline uint32_t vt_host_trace_effective_capacity(const uint32_t *exported_capacity) {
  const uint32_t c = (!exported_capacity || *exported_capacity == 0u)
      ? (uint32_t)VT_HOST_TRACE_CAPACITY
      : *exported_capacity;
  return vt_host_trace_is_valid_capacity(c) ? c : 0u;
}

static inline uint32_t vt_host_trace_oldest_index(uint32_t count, uint32_t ring_capacity) {
  if (!ring_capacity || !count) return 0u;
  return count > ring_capacity ? count - ring_capacity : 0u;
}

#endif

// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef SHENG_VT_HOST_TRACE_LOG_H
#define SHENG_VT_HOST_TRACE_LOG_H

#include <stdint.h>

// Shared capacity contract with QcomIris/kernel/VtHost.cpp.
// New QcomIris exports extern "C" const uint32_t vt_host_trace_capacity (8 when QCOM_IRIS_HEAP_TABLES is set,
// 64 otherwise). Legacy QcomIris (e.g. d037ff9, decclose1) does not export that symbol and always defines a
// 64-entry ring: in static kernel links BootLogDefaults.c provides a zero-initialized weak definition, and in
// dynamic host links weak_import resolves to NULL.
//
// Safety rule when vt_host_trace_capacity is unexported (NULL or 0):
// - Under the default build (!QCOM_IRIS_HEAP_TABLES), fall back to 64 (legacy QcomIris compatibility);
//   build-gop-legacy-display-27.py rejects any 8-entry producer that fails to export vt_host_trace_capacity.
// - Under QCOM_IRIS_HEAP_TABLES, refuse to guess when the producer does not export its capacity (return 0
//   so BootLog safely skips reading rather than wrapping a 64-entry producer modulo 8 or trusting an
//   unverified 8-entry producer).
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

static inline uint32_t vt_host_trace_unexported_fallback(void) {
#ifdef QCOM_IRIS_HEAP_TABLES
  // Never guess 8 when the producer did not export vt_host_trace_capacity: an unexported
  // producer may be a legacy 64-entry ring (wrong-slot wrap) or an unsupported 8-entry build.
  return 0u;
#else
  return vt_host_trace_is_valid_capacity((uint32_t)VT_HOST_TRACE_CAPACITY)
      ? (uint32_t)VT_HOST_TRACE_CAPACITY
      : 0u;
#endif
}

static inline uint32_t vt_host_trace_effective_capacity(const uint32_t *exported_capacity) {
  if (!exported_capacity || *exported_capacity == 0u) {
    return vt_host_trace_unexported_fallback();
  }
  return vt_host_trace_is_valid_capacity(*exported_capacity) ? *exported_capacity : 0u;
}

static inline uint32_t vt_host_trace_oldest_index(uint32_t count, uint32_t ring_capacity) {
  if (!ring_capacity || !count) return 0u;
  return count > ring_capacity ? count - ring_capacity : 0u;
}

#endif

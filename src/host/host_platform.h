/*
 * AeroVM Layer 0 — Host OS, Compiler, Cacheline, Endianness & Bit/Float Primitives
 *
 * Self-contained pure-C11 portability layer with zero VM or guest ISA dependencies.
 */
#ifndef AEROVM_HOST_PLATFORM_H
#define AEROVM_HOST_PLATFORM_H

#if !defined(_WIN32) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE
#endif
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifndef AEROVM_CACHELINE_BYTES
#define AEROVM_CACHELINE_BYTES 64
#endif
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define AEROVM_CACHELINE_ALIGNED _Alignas(AEROVM_CACHELINE_BYTES)
#elif defined(__GNUC__) || defined(__clang__)
#define AEROVM_CACHELINE_ALIGNED __attribute__((aligned(AEROVM_CACHELINE_BYTES)))
#else
#define AEROVM_CACHELINE_ALIGNED
#endif

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <sched.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/uio.h>
#include <sys/stat.h>
#endif

#if defined(__aarch64__) && defined(__linux__)
#include <sys/auxv.h>
#elif defined(__aarch64__) && defined(__APPLE__)
#include <sys/sysctl.h>
#endif

#if defined(__GNUC__) || defined(__clang__)
#define RV_LIKELY(x)   __builtin_expect(!!(x), 1)
#define RV_UNLIKELY(x) __builtin_expect(!!(x), 0)
#define RV_INLINE      static inline __attribute__((always_inline))
#else
#define RV_LIKELY(x)   (x)
#define RV_UNLIKELY(x) (x)
#define RV_INLINE      static inline
#endif

/* ============================================================================
 * Endianness & Bit Helpers (Strict-Aliasing Safe, UB-Free)
 * ========================================================================== */

RV_INLINE uint16_t read_le16(const uint8_t *p) {
    uint16_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

RV_INLINE uint32_t read_le32(const uint8_t *p) {
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

RV_INLINE uint64_t read_le64(const uint8_t *p) {
    uint64_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

RV_INLINE void write_le16(uint8_t *p, uint16_t v) {
    memcpy(p, &v, sizeof(v));
}

RV_INLINE void write_le32(uint8_t *p, uint32_t v) {
    memcpy(p, &v, sizeof(v));
}

RV_INLINE void write_le64(uint8_t *p, uint64_t v) {
    memcpy(p, &v, sizeof(v));
}

RV_INLINE uint32_t read_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

RV_INLINE void write_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xFFU);
}

RV_INLINE int32_t sign_extend32(uint32_t val, int bits) {
    uint32_t mask = 1U << (bits - 1);
    return (int32_t)((val ^ mask) - mask);
}

RV_INLINE uint64_t sext32_to_64(uint32_t val) {
    return (uint64_t)(int64_t)(int32_t)val;
}

static inline uint64_t rv_host_monotonic_ns(void) {
#if defined(_WIN32)
    static uint64_t cached_freq = 0ULL;
    uint64_t f = __atomic_load_n(&cached_freq, __ATOMIC_ACQUIRE);
    if (RV_UNLIKELY(f == 0ULL)) {
        LARGE_INTEGER freq;
        if (QueryPerformanceFrequency(&freq) && freq.QuadPart > 0) {
            f = (uint64_t)freq.QuadPart;
            __atomic_store_n(&cached_freq, f, __ATOMIC_RELEASE);
        } else {
            return 0ULL;
        }
    }
    LARGE_INTEGER cnt;
    QueryPerformanceCounter(&cnt);
    uint64_t q = (uint64_t)cnt.QuadPart;
    uint64_t secs = q / f;
    uint64_t rem  = q % f;
#if defined(__SIZEOF_INT128__)
    return secs * 1000000000ULL + (uint64_t)(((unsigned __int128)rem * 1000000000ULL) / f);
#else
    return secs * 1000000000ULL + (rem * 1000000000ULL) / f;
#endif
#else
    struct timespec ts;
    if (RV_UNLIKELY(clock_gettime(CLOCK_MONOTONIC, &ts) != 0)) {
        return 0ULL;
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#endif
}

static inline void rv_thread_yield(void) {
#if defined(_WIN32)
    SwitchToThread();
#else
    sched_yield();
#endif
}

static inline void rv_cpu_relax(void) {
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
    __asm__ volatile("pause" ::: "memory");
#elif defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#else
    __atomic_signal_fence(__ATOMIC_SEQ_CST);
#endif
}

static inline uint32_t rv_host_online_cpus(void) {
    static uint32_t cached = 0U;
    uint32_t n = __atomic_load_n(&cached, __ATOMIC_RELAXED);
    if (RV_LIKELY(n != 0U)) return n;
#if defined(_WIN32)
    SYSTEM_INFO si;
    GetSystemInfo(&si);
    n = (si.dwNumberOfProcessors >= 1U) ? (uint32_t)si.dwNumberOfProcessors : 1U;
#else
    long sc = sysconf(_SC_NPROCESSORS_ONLN);
    n = (sc >= 1L) ? (uint32_t)sc : 1U;
#endif
    __atomic_store_n(&cached, n, __ATOMIC_RELAXED);
    return n;
}


RV_INLINE uint64_t rv_clz64(uint64_t x) {
    return (x == 0ULL) ? 64ULL : (uint64_t)__builtin_clzll(x);
}

RV_INLINE uint64_t rv_ctz64(uint64_t x) {
    return (x == 0ULL) ? 64ULL : (uint64_t)__builtin_ctzll(x);
}

RV_INLINE uint64_t rv_cpop64(uint64_t x) {
    return (uint64_t)__builtin_popcountll(x);
}

RV_INLINE uint32_t rv_clz32(uint32_t x) {
    return (x == 0U) ? 32U : (uint32_t)__builtin_clz(x);
}

RV_INLINE uint32_t rv_ctz32(uint32_t x) {
    return (x == 0U) ? 32U : (uint32_t)__builtin_ctz(x);
}

RV_INLINE uint32_t rv_cpop32(uint32_t x) {
    return (uint32_t)__builtin_popcount(x);
}

RV_INLINE uint64_t rv_rol64(uint64_t a, uint32_t sh) {
    sh &= 63U;
    return (sh == 0U) ? a : ((a << sh) | (a >> (64U - sh)));
}

RV_INLINE uint64_t rv_ror64(uint64_t a, uint32_t sh) {
    sh &= 63U;
    return (sh == 0U) ? a : ((a >> sh) | (a << (64U - sh)));
}

RV_INLINE uint32_t rv_rol32(uint32_t a, uint32_t sh) {
    sh &= 31U;
    return (sh == 0U) ? a : ((a << sh) | (a >> (32U - sh)));
}

RV_INLINE uint32_t rv_ror32(uint32_t a, uint32_t sh) {
    sh &= 31U;
    return (sh == 0U) ? a : ((a >> sh) | (a << (32U - sh)));
}

RV_INLINE uint64_t rv_orc_b(uint64_t a) {
    uint64_t lo = (a & 0x7F7F7F7F7F7F7F7FULL) + 0x7F7F7F7F7F7F7F7FULL;
    uint64_t msb = (lo | a) & 0x8080808080808080ULL;
    return (msb - (msb >> 7)) | msb;
}

RV_INLINE uint32_t f32_to_bits(float v) {
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return bits;
}

RV_INLINE float bits_to_f32(uint32_t bits) {
    float v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

RV_INLINE uint64_t f64_to_bits(double v) {
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return bits;
}

RV_INLINE double bits_to_f64(uint64_t bits) {
    double v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}



#endif /* AEROVM_HOST_PLATFORM_H */

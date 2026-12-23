/*
 * AeroVM Shared Cross-Host SIMD Batch Kernels (x86-64 SSE2, AArch64 NEON & C11 SWAR)
 *
 * Isolates host vector intrinsics inside a 4-primitive zero-overhead 128-bit HAL
 * (`jit_v128_t`), keeping all higher-level batch algorithms 100% single-source:
 *   1. `jit_simd_prefix_eq`: 16B/iter byte-equality prefix length scan (LZMA/Zstd/memcmp)
 *   2. `jit_simd_fill_pattern64`: 64B/iter multi-byte pattern broadcast fill (16/32/64-bit)
 *   3. `jit_simd_causal_lz77_copy`: Causal overlapping LZ77 sliding-window copy (dist 1..N)
 */
#ifndef AEROVM_JIT_BATCH_SIMD_H
#define AEROVM_JIT_BATCH_SIMD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* ============================================================================
 * Host 128-bit Vector Primitive HAL (Zero-Overhead Inline Traits)
 * ========================================================================== */
#if defined(__x86_64__)
#include <emmintrin.h>
#define JIT_HAS_V128 1
typedef __m128i jit_v128_t;

static inline jit_v128_t jit_v128_loadu(const uint8_t *p) {
    return _mm_loadu_si128((const __m128i *)(const void *)p);
}
static inline void jit_v128_storeu(uint8_t *p, jit_v128_t v) {
    _mm_storeu_si128((__m128i *)(void *)p, v);
}
static inline jit_v128_t jit_v128_splat64(uint64_t pat64) {
    return _mm_set1_epi64x((long long)pat64);
}
static inline bool jit_v128_find_diff16(jit_v128_t a, jit_v128_t b, size_t *out_idx) {
    unsigned mask = (unsigned)_mm_movemask_epi8(_mm_cmpeq_epi8(a, b));
    if (mask != 0xFFFFU) {
        *out_idx = (size_t)__builtin_ctz(mask ^ 0xFFFFU);
        return true;
    }
    return false;
}

#elif defined(__aarch64__)
#include <arm_neon.h>
#define JIT_HAS_V128 1
typedef uint8x16_t jit_v128_t;

static inline jit_v128_t jit_v128_loadu(const uint8_t *p) {
    return vld1q_u8(p);
}
static inline void jit_v128_storeu(uint8_t *p, jit_v128_t v) {
    vst1q_u8(p, v);
}
static inline jit_v128_t jit_v128_splat64(uint64_t pat64) {
    return vreinterpretq_u8_u64(vdupq_n_u64(pat64));
}
static inline bool jit_v128_find_diff16(jit_v128_t a, jit_v128_t b, size_t *out_idx) {
    uint8x16_t diff = vmvnq_u8(vceqq_u8(a, b));
    uint8x8_t narrow = vshrn_n_u16(vreinterpretq_u16_u8(diff), 4);
    uint64_t nibbles = vget_lane_u64(vreinterpret_u64_u8(narrow), 0);
    if (nibbles != 0ULL) {
        *out_idx = (size_t)(__builtin_ctzll(nibbles) >> 2);
        return true;
    }
    return false;
}

#else
#define JIT_HAS_V128 0
typedef struct { uint64_t lo, hi; } jit_v128_t;

static inline jit_v128_t jit_v128_loadu(const uint8_t *p) {
    jit_v128_t v;
    memcpy(&v.lo, p, 8U);
    memcpy(&v.hi, p + 8U, 8U);
    return v;
}
static inline void jit_v128_storeu(uint8_t *p, jit_v128_t v) {
    memcpy(p, &v.lo, 8U);
    memcpy(p + 8U, &v.hi, 8U);
}
static inline jit_v128_t jit_v128_splat64(uint64_t pat64) {
    jit_v128_t v = { pat64, pat64 };
    return v;
}
#endif

static inline unsigned jit_swar_first_diff8(uint64_t x) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return (unsigned)(__builtin_clzll(x) >> 3);
#else
    return (unsigned)(__builtin_ctzll(x) >> 3);
#endif
}

/* ============================================================================
 * Single-Source Host-Agnostic Vector Algorithms
 * ========================================================================== */

/* Find index `k` in `[0 .. max_len]` of the first byte where `a[k] != b[k]`. */
static inline size_t jit_simd_prefix_eq(const uint8_t *a, const uint8_t *b, size_t max_len) {
    size_t off = 0U;
#if JIT_HAS_V128
    while (off + 16U <= max_len) {
        size_t d = 0U;
        if (jit_v128_find_diff16(jit_v128_loadu(a + off), jit_v128_loadu(b + off), &d)) {
            return off + d;
        }
        off += 16U;
    }
#endif
    while (off + 8U <= max_len) {
        uint64_t wa = 0ULL, wb = 0ULL;
        memcpy(&wa, a + off, 8U);
        memcpy(&wb, b + off, 8U);
        uint64_t x = wa ^ wb;
        if (x != 0ULL) return off + (size_t)jit_swar_first_diff8(x);
        off += 8U;
    }
    while (off < max_len && a[off] == b[off]) {
        off++;
    }
    return off;
}

/* Fill `dst[0 .. bytes - 1]` with repeating little-endian 8-byte pattern `pat64`. */
static inline void jit_simd_fill_pattern64(uint8_t *dst, size_t bytes, uint64_t pat64) {
    size_t off = 0U;
    if (bytes >= 16U) {
        jit_v128_t vp = jit_v128_splat64(pat64);
        while (off + 64U <= bytes) {
            jit_v128_storeu(dst + off,       vp);
            jit_v128_storeu(dst + off + 16U, vp);
            jit_v128_storeu(dst + off + 32U, vp);
            jit_v128_storeu(dst + off + 48U, vp);
            off += 64U;
        }
        while (off + 16U <= bytes) {
            jit_v128_storeu(dst + off, vp);
            off += 16U;
        }
    }
    while (off + 8U <= bytes) {
        memcpy(dst + off, &pat64, 8U);
        off += 8U;
    }
    for (size_t r = 0U; off < bytes; ++off, ++r) {
        dst[off] = (uint8_t)(pat64 >> (r * 8U));
    }
}

/* Causal overlapping forward LZ77 copy within a single validated page (`dst == src + dist`,
 * `bytes > dist >= 1`). Preserves exact byte-by-byte `for (k=0..bytes-1) dst[k] = src[k]` semantics. */
static inline void jit_simd_causal_lz77_copy(uint8_t *dst, const uint8_t *src,
                                             size_t bytes, size_t dist) {
    if (dist == 1U) {
        memset(dst, src[0], bytes);
        return;
    }
    if (dist == 2U && bytes >= 16U) {
        uint64_t p2 = (uint64_t)src[0] | ((uint64_t)src[1] << 8);
        jit_simd_fill_pattern64(dst, bytes, p2 * 0x0001000100010001ULL);
        return;
    }
    if (dist == 4U && bytes >= 16U) {
        uint64_t p4 = (uint64_t)src[0] | ((uint64_t)src[1] << 8) |
                      ((uint64_t)src[2] << 16) | ((uint64_t)src[3] << 24);
        jit_simd_fill_pattern64(dst, bytes, p4 | (p4 << 32));
        return;
    }
    if (dist == 8U && bytes >= 16U) {
        uint64_t p8 = 0ULL;
        memcpy(&p8, src, 8U);
        jit_simd_fill_pattern64(dst, bytes, p8);
        return;
    }
    size_t off = 0U;
    if (dist >= 16U) {
        while (off + 16U <= bytes) {
            jit_v128_storeu(dst + off, jit_v128_loadu(src + off));
            off += 16U;
        }
    }
    for (; off < bytes; ++off) {
        dst[off] = src[off];
    }
}

#endif /* AEROVM_JIT_BATCH_SIMD_H */

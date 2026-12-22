/*
 * AeroVM Shared Cross-Host SIMD Batch Kernels (x86-64 SSE2, AArch64 NEON & C11 SWAR)
 *
 * Provides architecture-neutral, freestanding-friendly vector primitives shared by
 * both RISC-V 64 and LoongArch64 guest batch-loop executors:
 *   1. `jit_simd_prefix_eq`: 16B/iter byte-equality prefix length scan (LZMA/Zstd/memcmp)
 *   2. `jit_simd_fill_pattern64`: 64B/iter multi-byte pattern broadcast fill (16/32/64-bit)
 *   3. `jit_simd_causal_lz77_copy`: Causal overlapping LZ77 sliding-window copy (dist 1..N)
 */
#ifndef AEROVM_JIT_BATCH_SIMD_H
#define AEROVM_JIT_BATCH_SIMD_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__x86_64__)
#include <emmintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

/* Find index `k` in `[0 .. max_len]` of the first byte where `a[k] != b[k]`. */
static inline size_t jit_simd_prefix_eq(const uint8_t *a, const uint8_t *b, size_t max_len) {
    size_t off = 0U;
#if defined(__x86_64__)
    while (off + 16U <= max_len) {
        __m128i va = _mm_loadu_si128((const __m128i *)(const void *)(a + off));
        __m128i vb = _mm_loadu_si128((const __m128i *)(const void *)(b + off));
        unsigned mask = (unsigned)_mm_movemask_epi8(_mm_cmpeq_epi8(va, vb));
        if (mask != 0xFFFFU) {
            return off + (size_t)__builtin_ctz(mask ^ 0xFFFFU);
        }
        off += 16U;
    }
#elif defined(__aarch64__)
    while (off + 16U <= max_len) {
        uint8x16_t va = vld1q_u8(a + off);
        uint8x16_t vb = vld1q_u8(b + off);
        uint8x16_t diff = vmvnq_u8(vceqq_u8(va, vb));
        uint8x8_t narrow = vshrn_n_u16(vreinterpretq_u16_u8(diff), 4);
        uint64_t nibbles = vget_lane_u64(vreinterpret_u64_u8(narrow), 0);
        if (nibbles != 0ULL) {
            return off + (size_t)(__builtin_ctzll(nibbles) >> 2);
        }
        off += 16U;
    }
#endif
    while (off + 8U <= max_len) {
        uint64_t wa = 0ULL, wb = 0ULL;
        memcpy(&wa, a + off, 8U);
        memcpy(&wb, b + off, 8U);
        uint64_t x = wa ^ wb;
        if (x != 0ULL) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
            return off + (size_t)(__builtin_clzll(x) >> 3);
#else
            return off + (size_t)(__builtin_ctzll(x) >> 3);
#endif
        }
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
#if defined(__x86_64__)
    if (bytes >= 16U) {
        __m128i vp = _mm_set1_epi64x((long long)pat64);
        while (off + 64U <= bytes) {
            _mm_storeu_si128((__m128i *)(void *)(dst + off),       vp);
            _mm_storeu_si128((__m128i *)(void *)(dst + off + 16U), vp);
            _mm_storeu_si128((__m128i *)(void *)(dst + off + 32U), vp);
            _mm_storeu_si128((__m128i *)(void *)(dst + off + 48U), vp);
            off += 64U;
        }
        while (off + 16U <= bytes) {
            _mm_storeu_si128((__m128i *)(void *)(dst + off), vp);
            off += 16U;
        }
    }
#elif defined(__aarch64__)
    if (bytes >= 16U) {
        uint8x16_t vp = vreinterpretq_u8_u64(vdupq_n_u64(pat64));
        while (off + 64U <= bytes) {
            vst1q_u8(dst + off,       vp);
            vst1q_u8(dst + off + 16U, vp);
            vst1q_u8(dst + off + 32U, vp);
            vst1q_u8(dst + off + 48U, vp);
            off += 64U;
        }
        while (off + 16U <= bytes) {
            vst1q_u8(dst + off, vp);
            off += 16U;
        }
    }
#endif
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
        uint64_t p8 = (uint64_t)src[0] | ((uint64_t)src[1] << 8) |
                      ((uint64_t)src[2] << 16) | ((uint64_t)src[3] << 24) |
                      ((uint64_t)src[4] << 32) | ((uint64_t)src[5] << 40) |
                      ((uint64_t)src[6] << 48) | ((uint64_t)src[7] << 56);
        jit_simd_fill_pattern64(dst, bytes, p8);
        return;
    }
    size_t off = 0U;
    if (dist >= 16U) {
#if defined(__x86_64__)
        while (off + 16U <= bytes) {
            __m128i v = _mm_loadu_si128((const __m128i *)(const void *)(src + off));
            _mm_storeu_si128((__m128i *)(void *)(dst + off), v);
            off += 16U;
        }
#elif defined(__aarch64__)
        while (off + 16U <= bytes) {
            uint8x16_t v = vld1q_u8(src + off);
            vst1q_u8(dst + off, v);
            off += 16U;
        }
#else
        while (off + 16U <= bytes) {
            uint64_t w0, w1;
            memcpy(&w0, src + off, 8U);
            memcpy(&w1, src + off + 8U, 8U);
            memcpy(dst + off, &w0, 8U);
            memcpy(dst + off + 8U, &w1, 8U);
            off += 16U;
        }
#endif
    }
    for (; off < bytes; ++off) {
        dst[off] = src[off];
    }
}

#endif /* AEROVM_JIT_BATCH_SIMD_H */

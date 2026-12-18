/*
 * OC-RISC-V x86-64 SHA-NI + SSSE3 SIMD Batch Kernels
 */
#ifndef OCRISCV_JIT_SIMD_X64_H
#define OCRISCV_JIT_SIMD_X64_H

#if defined(__x86_64__) && defined(__linux__)
#include <immintrin.h>

__attribute__((target("sha,ssse3")))
static void rv64_sha256_crypto_buf(uint32_t *st, const uint32_t *w, const uint32_t *k,
                                   uint32_t vec_rounds) {
    __m128i s0 = _mm_set_epi32((int)st[0], (int)st[1], (int)st[4], (int)st[5]);
    __m128i s1 = _mm_set_epi32((int)st[2], (int)st[3], (int)st[6], (int)st[7]);
    for (uint32_t r = 0U; r < vec_rounds; r += 4U) {
        __m128i wv = _mm_loadu_si128((const __m128i *)(const void *)(w + r));
        __m128i kv = _mm_loadu_si128((const __m128i *)(const void *)(k + r));
        __m128i wk = _mm_add_epi32(wv, kv);
        s1 = _mm_sha256rnds2_epu32(s1, s0, wk);
        wk = _mm_shuffle_epi32(wk, 0x0E);
        s0 = _mm_sha256rnds2_epu32(s0, s1, wk);
    }
    uint32_t t[8] __attribute__((aligned(16)));
    _mm_storeu_si128((__m128i *)(void *)t, s0);
    _mm_storeu_si128((__m128i *)(void *)(t + 4), s1);
    st[0] = t[3]; st[1] = t[2]; st[2] = t[7]; st[3] = t[6];
    st[4] = t[1]; st[5] = t[0]; st[6] = t[5]; st[7] = t[4];
}

__attribute__((target("sha,ssse3")))
static void rv64_sha256_crypto_paged(uint32_t *st, const uint8_t *wp,
                                     const uint8_t *kp, uint32_t vec_rounds) {
    __m128i s0 = _mm_set_epi32((int)st[0], (int)st[1], (int)st[4], (int)st[5]);
    __m128i s1 = _mm_set_epi32((int)st[2], (int)st[3], (int)st[6], (int)st[7]);
    for (uint32_t r = 0U; r < vec_rounds; r += 4U) {
        __m128i wv = _mm_loadu_si128((const __m128i *)(const void *)(wp + (uint64_t)r * 4U));
        __m128i k0 = _mm_loadu_si128((const __m128i *)(const void *)(kp + (uint64_t)r * 8U));
        __m128i k1 = _mm_loadu_si128((const __m128i *)(const void *)(kp + (uint64_t)r * 8U + 16U));
        __m128i kv = _mm_castps_si128(_mm_shuffle_ps(_mm_castsi128_ps(k0),
                                                     _mm_castsi128_ps(k1),
                                                     _MM_SHUFFLE(2, 0, 2, 0)));
        __m128i wk = _mm_add_epi32(wv, kv);
        s1 = _mm_sha256rnds2_epu32(s1, s0, wk);
        wk = _mm_shuffle_epi32(wk, 0x0E);
        s0 = _mm_sha256rnds2_epu32(s0, s1, wk);
    }
    uint32_t t[8] __attribute__((aligned(16)));
    _mm_storeu_si128((__m128i *)(void *)t, s0);
    _mm_storeu_si128((__m128i *)(void *)(t + 4), s1);
    st[0] = t[3]; st[1] = t[2]; st[2] = t[7]; st[3] = t[6];
    st[4] = t[1]; st[5] = t[0]; st[6] = t[5]; st[7] = t[4];
}

__attribute__((target("sha,ssse3")))
static void rv64_sha256_schedule_vector4(uint32_t *W, uint32_t chunks) {
    __m128i w0 = _mm_loadu_si128((const __m128i *)(const void *)(W + 0));
    __m128i w1 = _mm_loadu_si128((const __m128i *)(const void *)(W + 4));
    __m128i w2 = _mm_loadu_si128((const __m128i *)(const void *)(W + 8));
    __m128i w3 = _mm_loadu_si128((const __m128i *)(const void *)(W + 12));
    uint32_t off = 16U;
    for (uint32_t g = 0U; g < chunks; ++g) {
        for (int k = 0; k < 4; ++k) {
            __m128i n = _mm_sha256msg1_epu32(w0, w1);
            __m128i tmp = _mm_alignr_epi8(w3, w2, 4);
            n = _mm_add_epi32(n, tmp);
            n = _mm_sha256msg2_epu32(n, w3);
            _mm_storeu_si128((__m128i *)(void *)(W + off), n);
            off += 4U;
            w0 = w1; w1 = w2; w2 = w3; w3 = n;
        }
    }
}
#endif /* __x86_64__ && __linux__ */

#endif /* OCRISCV_JIT_SIMD_X64_H */

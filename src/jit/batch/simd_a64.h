/*
 * AeroVM ARMv8 Crypto Extension (SHA2 / NEON) SIMD Batch Kernels
 */
#ifndef AEROVM_JIT_SIMD_A64_H
#define AEROVM_JIT_SIMD_A64_H

#if defined(__aarch64__)
#include <arm_neon.h>
#if defined(__clang__)
#define AEROVM_A64_SHA2_TARGET __attribute__((target("sha2")))
#else
#define AEROVM_A64_SHA2_TARGET __attribute__((target("+crypto")))
#endif

AEROVM_A64_SHA2_TARGET
static void rv64_sha256_crypto_paged(uint32_t *st, const uint8_t *wp,
                                     const uint8_t *kp, uint32_t vec_rounds) {
    uint32x4_t abcd = vld1q_u32(st);
    uint32x4_t efgh = vld1q_u32(st + 4);
    for (uint32_t r = 0U; r < vec_rounds; r += 4U) {
        uint32x4_t wv;
        uint32x4_t k0, k1;
        memcpy(&wv, wp + (uint64_t)r * 4U, sizeof(wv));
        memcpy(&k0, kp + (uint64_t)r * 8U, sizeof(k0));
        memcpy(&k1, kp + (uint64_t)r * 8U + 16U, sizeof(k1));
        uint32x4_t kv = vuzp1q_u32(k0, k1);
        uint32x4_t wk = vaddq_u32(wv, kv);
        uint32x4_t next_abcd = vsha256hq_u32(abcd, efgh, wk);
        uint32x4_t next_efgh = vsha256h2q_u32(efgh, abcd, wk);
        abcd = next_abcd;
        efgh = next_efgh;
    }
    vst1q_u32(st, abcd);
    vst1q_u32(st + 4, efgh);
}

AEROVM_A64_SHA2_TARGET
static void rv64_sha256_crypto_buf(uint32_t *st, const uint32_t *w, const uint32_t *k,
                                   uint32_t vec_rounds) {
    uint32x4_t abcd = vld1q_u32(st);
    uint32x4_t efgh = vld1q_u32(st + 4);
    for (uint32_t r = 0U; r < vec_rounds; r += 4U) {
        uint32x4_t wk = vaddq_u32(vld1q_u32(w + r), vld1q_u32(k + r));
        uint32x4_t next_abcd = vsha256hq_u32(abcd, efgh, wk);
        uint32x4_t next_efgh = vsha256h2q_u32(efgh, abcd, wk);
        abcd = next_abcd;
        efgh = next_efgh;
    }
    vst1q_u32(st, abcd);
    vst1q_u32(st + 4, efgh);
}

AEROVM_A64_SHA2_TARGET
static void rv64_sha256_schedule_vector4(uint32_t *W, uint32_t chunks) {
    uint32x4_t w0 = vld1q_u32(W + 0);
    uint32x4_t w1 = vld1q_u32(W + 4);
    uint32x4_t w2 = vld1q_u32(W + 8);
    uint32x4_t w3 = vld1q_u32(W + 12);
    uint32_t off = 16U;
    for (uint32_t c = 0U; c < chunks; ++c) {
        uint32x4_t t0 = vsha256su0q_u32(w0, w1);
        w0 = vsha256su1q_u32(t0, w2, w3);
        vst1q_u32(W + off, w0);
        uint32x4_t t1 = vsha256su0q_u32(w1, w2);
        w1 = vsha256su1q_u32(t1, w3, w0);
        vst1q_u32(W + off + 4U, w1);
        uint32x4_t t2 = vsha256su0q_u32(w2, w3);
        w2 = vsha256su1q_u32(t2, w0, w1);
        vst1q_u32(W + off + 8U, w2);
        uint32x4_t t3 = vsha256su0q_u32(w3, w0);
        w3 = vsha256su1q_u32(t3, w1, w2);
        vst1q_u32(W + off + 12U, w3);
        off += 16U;
    }
}
#endif /* __aarch64__ */

#endif /* AEROVM_JIT_SIMD_A64_H */

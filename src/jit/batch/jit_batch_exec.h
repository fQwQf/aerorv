/*
 * AeroVM Shared JIT Batch-Loop Runtime Execution Kernels
 *
 * Architecture-neutral page-validated memory/string/crypto loop executors,
 * backed by host SIMD helpers (simd_x64.h / simd_a64.h) and libc vector scans.
 */
#ifndef AEROVM_JIT_BATCH_EXEC_H
#define AEROVM_JIT_BATCH_EXEC_H

#include "jit_batch.h"

#if defined(__aarch64__) || (defined(__x86_64__) && defined(__linux__))
#include "simd_a64.h"
#include "simd_x64.h"

static inline uint32_t rv64_sha_ror32(uint32_t x, unsigned n) {
    return (x >> n) | (x << (32u - n));
}
typedef struct {
    uint64_t page;
    uint8_t *host; /* host address of page start */
} rv64_sha_page_t;
static inline bool rv64_sha_sext32_ok(uint64_t v) {
    return (int64_t)v == (int64_t)(int32_t)(uint32_t)v;
}
static inline int rv64_sha_softmmu_bank(const aerovm_cpu_t *ctx) {
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        if ((ctx->la64.crmd & (LA64_CRMD_PG | LA64_CRMD_DA)) != LA64_CRMD_PG) return 1;
        uint32_t plv = (uint32_t)(ctx->la64.crmd & LA64_CRMD_PLV_MASK);
        return (plv == LA64_PLV3) ? 0 : ((plv == LA64_PLV0) ? 1 : 2);
    }
    return softmmu_bank_index(ctx);
}
static bool rv64_sha_resolve_page(aerovm_cpu_t *ctx, uint64_t page, rv64_sha_page_t *out) {
    if (ctx == NULL || ctx->machine == NULL || !ctx->softmmu_initialized) return false;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[ctx->softmmu_ctx_cur];
    int bank = rv64_sha_softmmu_bank(ctx);
    if (RV_UNLIKELY(!softmmu_ensure_bank_allocated(sc, bank))) return false;
    uint32_t idx = (uint32_t)((page >> 12) & RV_SOFTMMU_MASK);
    rv64_softmmu_entry_t *e = &sc->r[bank][idx];
    uint64_t tag = __atomic_load_n(&e->tag, __ATOMIC_ACQUIRE);
    if (tag != page) {
        uint8_t *hp = rv64_softmmu_fill_r(ctx, page, page);
        if (hp == NULL || ctx->softmmu_fault_pending) {
            ctx->softmmu_fault_pending = 0U;
            return false;
        }
        tag = __atomic_load_n(&e->tag, __ATOMIC_ACQUIRE);
        if (tag != page) {
            ctx->softmmu_fault_pending = 0U;
            return false;
        }
    }
    uint64_t pa = sc->r_pa[bank][idx];
    aerovm_vm_core_t *m = ctx->machine;
    if (!ram_in_bounds_m(m, pa, 4096ULL)) {
        return false;
    }
    out->page = page;
    out->host = (uint8_t *)((uintptr_t)page + e->addend);
    return true;
}
static inline uint32_t rv64_sha_load32(const rv64_sha_page_t *pm, unsigned npm, uint64_t va) {
    uint64_t pg = va & ~0xFFFULL;
    for (unsigned i = 0; i < npm; ++i) {
        if (pm[i].page == pg) {
            uint32_t v = 0;
            memcpy(&v, pm[i].host + (va & 0xFFFULL), 4u);
            return v;
        }
    }
    return 0U;
}

int64_t rv64_jit_sha256_rounds(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count) {
    uint64_t insn_cnt = tb_count & 0xFFFFULL;
    if (ctx == NULL || ctx->machine == NULL || insn_cnt == 0U) return 0;
#if defined(__x86_64__)
    if (!rv64_host_has_sha2()) return 0;
#endif
    const bool is_la64 = RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64);
    const bool is_v2 = !is_la64 && (((tb_count >> 16) & 1ULL) != 0ULL);
    uint64_t wptr, kptr, rounds, la_idx0 = 0ULL;
    if (is_la64) {
        la_idx0 = ctx->regs[11];
        uint64_t la_end = ctx->regs[26];
        if (la_end <= la_idx0 || la_end > 64ULL) return 0;
        if (ctx->regs[25] != ctx->regs[15] || ctx->regs[28] != ctx->regs[18]) return 0;
        if (!rv64_sha_sext32_ok(ctx->regs[12]) || !rv64_sha_sext32_ok(ctx->regs[14]) ||
            !rv64_sha_sext32_ok(ctx->regs[16]) || !rv64_sha_sext32_ok(ctx->regs[25]) ||
            !rv64_sha_sext32_ok(ctx->regs[29]) || !rv64_sha_sext32_ok(ctx->regs[13]) ||
            !rv64_sha_sext32_ok(ctx->regs[20]) || !rv64_sha_sext32_ok(ctx->regs[28])) {
            return 0;
        }
        wptr = ctx->regs[23] + la_idx0 * 4ULL;
        kptr = ctx->regs[27] + la_idx0 * 8ULL;
        if ((wptr & 3ULL) != 0ULL || ((kptr + 4ULL) & 3ULL) != 0ULL) return 0;
        rounds = la_end - la_idx0;
    } else if (is_v2) {
        wptr = ctx->regs[12];
        kptr = ctx->regs[18];
        uint64_t endp = ctx->regs[21];
        if (!rv64_sha_sext32_ok(ctx->regs[14]) || !rv64_sha_sext32_ok(ctx->regs[13]) ||
            !rv64_sha_sext32_ok(ctx->regs[10]) || !rv64_sha_sext32_ok(ctx->regs[20]) ||
            !rv64_sha_sext32_ok(ctx->regs[23]) || !rv64_sha_sext32_ok(ctx->regs[15]) ||
            !rv64_sha_sext32_ok(ctx->regs[28]) || !rv64_sha_sext32_ok(ctx->regs[22])) {
            return 0;
        }
        if ((wptr & 3ULL) != 0ULL || ((kptr + 4ULL) & 3ULL) != 0ULL) return 0;
        if (endp <= kptr || ((endp - kptr) & 7ULL) != 0ULL) return 0;
        rounds = (endp - kptr) >> 3;
    } else {
        wptr = ctx->regs[12];
        kptr = ctx->regs[19];
        uint64_t endp = ctx->regs[21];
        if (!rv64_sha_sext32_ok(ctx->regs[13]) || !rv64_sha_sext32_ok(ctx->regs[14]) ||
            !rv64_sha_sext32_ok(ctx->regs[10]) || !rv64_sha_sext32_ok(ctx->regs[20]) ||
            !rv64_sha_sext32_ok(ctx->regs[24]) || !rv64_sha_sext32_ok(ctx->regs[15]) ||
            !rv64_sha_sext32_ok(ctx->regs[28]) || !rv64_sha_sext32_ok(ctx->regs[23])) {
            return 0;
        }
        if ((wptr & 3ULL) != 0ULL || ((kptr + 4ULL) & 3ULL) != 0ULL) return 0;
        if (endp <= kptr || ((endp - kptr) & 7ULL) != 0ULL) return 0;
        rounds = (endp - kptr) >> 3;
    }
    if (rounds == 0U || rounds > 64U) return 0;
    uint64_t max_rounds = budget / insn_cnt;
    bool partial = max_rounds < rounds;
    uint64_t k_rounds = partial ? max_rounds : rounds;
    if (k_rounds < 8U) return 0;
    if (rounds > (UINT64_MAX / insn_cnt)) return 0;
    uint64_t w_start = wptr;
    uint64_t w_end = w_start + k_rounds * 4ULL;
    uint64_t k_start = kptr + 4ULL;
    uint64_t k_end = kptr + k_rounds * 8ULL;
    if (w_end < w_start || k_end < k_start) return 0;
    rv64_sha_page_t wp[2], kp[2];
    unsigned nwp = 0U, nkp = 0U;
    uint64_t w_first = w_start & ~0xFFFULL;
    uint64_t w_last = (w_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = w_first;; pg += 0x1000ULL) {
        if (nwp >= 2U) return 0;
        if (!rv64_sha_resolve_page(ctx, pg, &wp[nwp++])) return 0;
        if (pg == w_last) break;
        if (pg > w_last) return 0;
    }
    uint64_t k_first = k_start & ~0xFFFULL;
    uint64_t k_last = (k_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = k_first;; pg += 0x1000ULL) {
        if (nkp >= 2U) return 0;
        if (!rv64_sha_resolve_page(ctx, pg, &kp[nkp++])) return 0;
        if (pg == k_last) break;
        if (pg > k_last) return 0;
    }
    uint32_t wbuf[64] __attribute__((aligned(16)));
    uint32_t kbuf[64] __attribute__((aligned(16)));
    bool fast_page = (nwp == 1U && nkp == 1U);
    const uint8_t *wh = NULL, *kh = NULL;
    if (fast_page) {
        wh = wp[0].host + (w_start & 0xFFFULL);
        kh = kp[0].host + (k_start & 0xFFFULL);
    } else {
        for (uint32_t i = 0U; i < (uint32_t)k_rounds; ++i) {
            wbuf[i] = rv64_sha_load32(wp, nwp, w_start + (uint64_t)i * 4ULL);
            kbuf[i] = rv64_sha_load32(kp, nkp, k_start + (uint64_t)i * 8ULL);
        }
    }
    uint32_t st[8] __attribute__((aligned(16))) = {
        (uint32_t)ctx->regs[is_la64 ? 12 : (is_v2 ? 14 : 13)],
        (uint32_t)ctx->regs[is_la64 ? 14 : (is_v2 ? 13 : 14)],
        (uint32_t)ctx->regs[is_la64 ? 16 : 10],
        (uint32_t)ctx->regs[is_la64 ? 25 : 20],
        (uint32_t)ctx->regs[is_la64 ? 29 : (is_v2 ? 23 : 24)],
        (uint32_t)ctx->regs[is_la64 ? 13 : 15],
        (uint32_t)ctx->regs[is_la64 ? 20 : 28],
        (uint32_t)ctx->regs[is_la64 ? 28 : (is_v2 ? 22 : 23)]
    };
    uint32_t vec_rounds = ((uint32_t)k_rounds - 1U) & ~3U;
    if (vec_rounds != 0U) {
        if (fast_page) rv64_sha256_crypto_paged(st, wh, kh, vec_rounds);
        else rv64_sha256_crypto_buf(st, wbuf, kbuf, vec_rounds);
    }
    uint32_t a = st[0], b = st[1], c = st[2], d = st[3];
    uint32_t e = st[4], f = st[5], g = st[6], h = st[7];
    uint32_t t1_last = 0U;
    for (uint32_t i = vec_rounds; i < (uint32_t)k_rounds; ++i) {
        uint32_t wv, kv;
        if (fast_page) {
            memcpy(&wv, wh + (uint64_t)i * 4ULL, 4u);
            memcpy(&kv, kh + (uint64_t)i * 8ULL, 4u);
        } else {
            wv = wbuf[i];
            kv = kbuf[i];
        }
        uint32_t s1 = rv64_sha_ror32(e, 6) ^ rv64_sha_ror32(e, 11) ^ rv64_sha_ror32(e, 25);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + s1 + ch + kv + wv;
        uint32_t s0 = rv64_sha_ror32(a, 2) ^ rv64_sha_ror32(a, 13) ^ rv64_sha_ror32(a, 22);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = s0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
        t1_last = t1;
    }
    #define RV_SHA_OUT(r, v) do { ctx->regs[(r)] = (uint64_t)(int64_t)(int32_t)(uint32_t)(v); } while (0)
    if (is_la64) {
        ctx->regs[11] = la_idx0 + k_rounds;
        RV_SHA_OUT(12, a);
        RV_SHA_OUT(14, b);
        RV_SHA_OUT(16, c);
        RV_SHA_OUT(15, d);
        RV_SHA_OUT(25, d);
        RV_SHA_OUT(29, e);
        RV_SHA_OUT(13, f);
        RV_SHA_OUT(20, g);
        RV_SHA_OUT(18, h);
        RV_SHA_OUT(28, h);
        RV_SHA_OUT(30, c & d);
    } else if (is_v2) {
        RV_SHA_OUT(14, a);
        RV_SHA_OUT(13, b);
        RV_SHA_OUT(10, c);
        RV_SHA_OUT(11, d);
        RV_SHA_OUT(20, d);
        ctx->regs[12] = w_start + k_rounds * 4ULL;
        RV_SHA_OUT(15, f);
        RV_SHA_OUT(17, h);
        ctx->regs[18] = kptr + k_rounds * 8ULL;
        RV_SHA_OUT(22, h);
        RV_SHA_OUT(23, e);
        RV_SHA_OUT(24, c & d);
        RV_SHA_OUT(28, g);
    } else {
        RV_SHA_OUT(13, a);
        RV_SHA_OUT(14, b);
        RV_SHA_OUT(10, c);
        RV_SHA_OUT(11, d);
        RV_SHA_OUT(20, d);
        ctx->regs[12] = w_start + k_rounds * 4ULL;
        RV_SHA_OUT(15, f);
        RV_SHA_OUT(17, h);
        ctx->regs[19] = kptr + k_rounds * 8ULL;
        RV_SHA_OUT(22, t1_last);
        RV_SHA_OUT(23, h);
        RV_SHA_OUT(24, e);
        RV_SHA_OUT(28, g);
    }
    #undef RV_SHA_OUT
    int64_t steps = (int64_t)(k_rounds * insn_cnt);
    return partial ? -steps : steps;
}

static bool rv64_sha_resolve_page_w(aerovm_cpu_t *ctx, uint64_t page, rv64_sha_page_t *out) {
    if (ctx == NULL || ctx->machine == NULL || !ctx->softmmu_initialized) return false;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[ctx->softmmu_ctx_cur];
    int bank = rv64_sha_softmmu_bank(ctx);
    if (RV_UNLIKELY(!softmmu_ensure_bank_allocated(sc, bank))) return false;
    uint32_t idx = (uint32_t)((page >> 12) & RV_SOFTMMU_MASK);
    rv64_softmmu_entry_t *e = &sc->w[bank][idx];
    uint64_t tag = __atomic_load_n(&e->tag, __ATOMIC_ACQUIRE);
    if (tag != page) {
        uint8_t *hp = rv64_softmmu_fill_w(ctx, page, page);
        if (hp == NULL || ctx->softmmu_fault_pending) {
            ctx->softmmu_fault_pending = 0U;
            return false;
        }
        tag = __atomic_load_n(&e->tag, __ATOMIC_ACQUIRE);
        if (tag != page) {
            ctx->softmmu_fault_pending = 0U;
            return false;
        }
    }
    uint64_t pa = sc->w_pa[bank][idx];
    if (RV_UNLIKELY(ctx->res_valid != 0 && (pa & ~0xFFFULL) == (ctx->res_addr & ~0xFFFULL))) return false;
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t pa_off = 0ULL;
    if (!ram_gpa_to_offset_m(m, pa, 4096ULL, &pa_off)) return false;
    if (m->num_harts > 1U) {
        uint32_t p4k = (uint32_t)(pa_off >> 12);
        if (p4k < m->smc_code_page_4k_len &&
            ((m->smc_code_page_4k != NULL && __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_ACQUIRE) != 0ULL) ||
             (m->smp_res_page_4k != NULL && __atomic_load_n(&m->smp_res_page_4k[p4k], __ATOMIC_ACQUIRE) != 0ULL))) {
            return false;
        }
    }
    out->page = page;
    out->host = (uint8_t *)((uintptr_t)page + e->addend);
    return true;
}

static inline void rv64_sha_store32(const rv64_sha_page_t *pm, unsigned npm, uint64_t va, uint32_t v) {
    uint64_t pg = va & ~0xFFFULL;
    for (unsigned i = 0; i < npm; ++i) {
        if (pm[i].page == pg) {
            memcpy(pm[i].host + (va & 0xFFFULL), &v, 4u);
            return;
        }
    }
}

int64_t rv64_jit_sha256_schedule(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count) {
    uint64_t insn_cnt = tb_count & 0xFFFFULL;
    if (ctx == NULL || ctx->machine == NULL || insn_cnt == 0U) return 0;
#if defined(__x86_64__)
    if (!rv64_host_has_sha2()) return 0;
#endif
    const bool is_la64 = RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64);
    const bool is_v2 = !is_la64 && (((tb_count >> 16) & 1ULL) != 0ULL);
    uint64_t p = ctx->regs[is_la64 ? 12 : 13];
    uint64_t endp = ctx->regs[16];
    if ((p & 3ULL) != 0ULL || endp <= p || ((endp - p) & 3ULL) != 0ULL) return 0;
    uint64_t rounds = (endp - p) >> 2;
    if (rounds == 0U || rounds > 48U) return 0;
    uint64_t max_rounds = budget / insn_cnt;
    bool partial = max_rounds < rounds;
    uint64_t k_rounds = partial ? max_rounds : rounds;
    if (k_rounds < 8U) return 0;
    if (rounds > (UINT64_MAX / insn_cnt)) return 0;
    uint64_t rd_len_words = (k_rounds + 14ULL > 16ULL) ? (k_rounds + 14ULL) : 16ULL;
    uint64_t rd_start = p;
    uint64_t rd_end = p + rd_len_words * 4ULL;
    uint64_t wr_start = p + 64ULL;
    uint64_t wr_end = p + (k_rounds + 16ULL) * 4ULL;
    if (rd_end < rd_start || wr_end < wr_start) return 0;
    rv64_sha_page_t rp[2], wp[2];
    unsigned nrp = 0U, nwp = 0U;
    uint64_t rfirst = rd_start & ~0xFFFULL;
    uint64_t rlast = (rd_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = rfirst;; pg += 0x1000ULL) {
        if (nrp >= 2U) return 0;
        if (!rv64_sha_resolve_page(ctx, pg, &rp[nrp++])) return 0;
        if (pg == rlast) break;
        if (pg > rlast) return 0;
    }
    uint64_t wfirst = wr_start & ~0xFFFULL;
    uint64_t wlast = (wr_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = wfirst;; pg += 0x1000ULL) {
        if (nwp >= 2U) return 0;
        if (!rv64_sha_resolve_page_w(ctx, pg, &wp[nwp++])) return 0;
        if (pg == wlast) break;
        if (pg > wlast) return 0;
    }
    uint32_t W[64] __attribute__((aligned(16)));
    memset(W, 0, sizeof(W));
    uint64_t rpage0 = p & ~0xFFFULL;
    bool r_single = ((p + 63ULL) & ~0xFFFULL) == rpage0;
    if (r_single) {
        for (unsigned i = 0; i < nrp; ++i) {
            if (rp[i].page == rpage0) {
                memcpy(W, rp[i].host + (p & 0xFFFULL), 64u);
                break;
            }
        }
    } else {
        for (uint32_t i = 0U; i < 16U; ++i)
            W[i] = rv64_sha_load32(rp, nrp, p + (uint64_t)i * 4ULL);
    }
    uint32_t full_groups = ((uint32_t)k_rounds / 4U) & ~3U;
    if (full_groups != 0U) rv64_sha256_schedule_vector4(W, full_groups / 4U);
    uint32_t done = full_groups * 4U;
    for (uint32_t i = done; i < (uint32_t)k_rounds; ++i) {
        uint32_t x = W[i + 14U];
        uint32_t y = W[i + 1U];
        uint32_t s1 = rv64_sha_ror32(x, 17) ^ rv64_sha_ror32(x, 19) ^ (x >> 10);
        uint32_t s0 = rv64_sha_ror32(y, 7) ^ rv64_sha_ror32(y, 18) ^ (y >> 3);
        W[i + 16U] = s1 + W[i + 9U] + s0 + W[i];
    }
    if (nwp == 1U) {
        uint8_t *dst = wp[0].host + (wr_start & 0xFFFULL);
        memcpy(dst, &W[16], (size_t)k_rounds * 4U);
    } else {
        for (uint32_t i = 0U; i < (uint32_t)k_rounds; ++i)
            rv64_sha_store32(wp, nwp, wr_start + (uint64_t)i * 4ULL, W[16U + i]);
    }
    uint32_t last = (uint32_t)k_rounds - 1U;
    uint32_t a5 = W[last + 1U];
    #define RV_SHA_OUT(r, v) do { ctx->regs[(r)] = (uint64_t)(int64_t)(int32_t)(uint32_t)(v); } while (0)
    if (is_la64) {
        ctx->regs[12] = p + k_rounds * 4ULL;
        RV_SHA_OUT(13, W[16U + last]);
        RV_SHA_OUT(14, rv64_sha_ror32(a5, 7) ^ rv64_sha_ror32(a5, 18) ^ (a5 >> 3));
        RV_SHA_OUT(15, a5 >> 3);
        RV_SHA_OUT(17, rv64_sha_ror32(a5, 18));
    } else {
        uint32_t a4 = W[last + 14U];
        uint32_t sigma1 = rv64_sha_ror32(a4, 17) ^ rv64_sha_ror32(a4, 19) ^ (a4 >> 10);
        uint32_t x14 = sigma1 + (W[last] + W[last + 9U]);
        uint32_t t17 = is_v2 ? (a5 << 14) : (a5 >> 18);
        uint32_t t10 = rv64_sha_ror32(a5, 18);
        uint32_t t11 = rv64_sha_ror32(a5, 7) ^ t10;
        uint32_t sum0 = (a5 >> 3) ^ t11;
        uint32_t x15 = sum0 + x14;
        RV_SHA_OUT(10, t10);
        RV_SHA_OUT(11, t11);
        ctx->regs[13] = p + k_rounds * 4ULL;
        RV_SHA_OUT(14, x14);
        RV_SHA_OUT(15, x15);
        RV_SHA_OUT(17, t17);
    }
    #undef RV_SHA_OUT
    int64_t sched_steps = (int64_t)(k_rounds * insn_cnt);
    return partial ? -sched_steps : sched_steps;
}

int64_t rv64_jit_sha256_loadswap(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count, uint64_t tb_pc) {
    if (ctx == NULL || ctx->machine == NULL) return 0;
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        if ((tb_count & 0xFFFFULL) != 6ULL) return 0;
        uint32_t src_r = (uint32_t)((tb_count >> 16) & 31ULL);
        uint32_t dst_r = (uint32_t)((tb_count >> 24) & 31ULL);
        uint32_t idx_r = (uint32_t)((tb_count >> 32) & 31ULL);
        uint32_t end_r = (uint32_t)((tb_count >> 40) & 31ULL);
        uint32_t tmp_r = (uint32_t)((tb_count >> 48) & 31ULL);
        uint64_t src_b = ctx->regs[src_r], dst_b = ctx->regs[dst_r];
        uint64_t idx0  = ctx->regs[idx_r], endv  = ctx->regs[end_r];
        if ((src_b & 3ULL) != 0ULL || (dst_b & 3ULL) != 0ULL) return 0;
        if ((idx0 & 3ULL) != 0ULL || (endv & 3ULL) != 0ULL || endv <= idx0) return 0;
        uint64_t words = (endv - idx0) >> 2;
        if (words == 0ULL || words > 64ULL || words * 6ULL > budget) return 0;
        uint64_t rd_s = src_b + idx0, rd_e = src_b + endv;
        uint64_t wr_s = dst_b + idx0, wr_e = dst_b + endv;
        if (rd_e < rd_s || wr_e < wr_s || (wr_s < rd_e && rd_s < wr_e)) return 0;
        rv64_sha_page_t rp[2], wp[2];
        unsigned nrp = 0U, nwp = 0U;
        for (uint64_t pg = rd_s & ~0xFFFULL;; pg += 0x1000ULL) {
            if (nrp >= 2U || !rv64_sha_resolve_page(ctx, pg, &rp[nrp++])) return 0;
            if (pg == ((rd_e - 1ULL) & ~0xFFFULL)) break;
            if (pg > ((rd_e - 1ULL) & ~0xFFFULL)) return 0;
        }
        for (uint64_t pg = wr_s & ~0xFFFULL;; pg += 0x1000ULL) {
            if (nwp >= 2U || !rv64_sha_resolve_page_w(ctx, pg, &wp[nwp++])) return 0;
            if (pg == ((wr_e - 1ULL) & ~0xFFFULL)) break;
            if (pg > ((wr_e - 1ULL) & ~0xFFFULL)) return 0;
        }
        const uint8_t *rh = (nrp == 1U) ? (rp[0].host + (rd_s & 0xFFFULL)) : NULL;
        uint8_t *wh = (nwp == 1U) ? (wp[0].host + (wr_s & 0xFFFULL)) : NULL;
        uint32_t last_val = 0U;
        for (uint64_t j = 0ULL; j < words; ++j) {
            uint32_t raw;
            if (rh != NULL) memcpy(&raw, rh + j * 4ULL, 4u);
            else            raw = rv64_sha_load32(rp, nrp, rd_s + j * 4ULL);
            last_val = __builtin_bswap32(raw);
            if (wh != NULL) memcpy(wh + j * 4ULL, &last_val, 4u);
            else            rv64_sha_store32(wp, nwp, wr_s + j * 4ULL, last_val);
        }
        ctx->regs[idx_r] = endv;
        ctx->regs[tmp_r] = (uint64_t)(int64_t)(int32_t)last_val;
        return (int64_t)(words * 6ULL);
    }
    if ((tb_count & 0xFFFFULL) != 4ULL) return 0;
    uint32_t src_r = 8U, dst_r = 19U, idx_r = 18U, end_r = 20U;
    if ((tb_count >> 16) != 0ULL) {
        src_r = (uint32_t)((tb_count >> 16) & 31ULL);
        dst_r = (uint32_t)((tb_count >> 24) & 31ULL);
        idx_r = (uint32_t)((tb_count >> 32) & 31ULL);
        end_r = (uint32_t)((tb_count >> 40) & 31ULL);
    }
    uint64_t s0 = ctx->regs[src_r];
    uint64_t s3 = ctx->regs[dst_r];
    uint64_t s2 = ctx->regs[idx_r];
    uint64_t s4 = ctx->regs[end_r];
    if ((s0 & 3ULL) != 0ULL || (s3 & 3ULL) != 0ULL) return 0;
    if ((s2 & 3ULL) != 0ULL || (s4 & 3ULL) != 0ULL || s4 <= s2) return 0;
    uint64_t words = (s4 - s2) >> 2;
    if (words == 0U || words > 64U) return 0;
    uint64_t steps = 4ULL + 20ULL * (words - 1ULL);
    if (steps > budget) return 0;
    uint64_t wr_start = s3 + s2;
    uint64_t wr_end = s3 + s4;
    if (wr_end < wr_start) return 0;
    uint64_t rd_start = 0ULL, rd_end = 0ULL;
    if (words > 1U) {
        rd_start = s0 + s2 + 4ULL;
        rd_end = s0 + s4;
        if (rd_end < rd_start || (wr_start < rd_end && rd_start < wr_end)) return 0;
    }
    rv64_sha_page_t rp[2], wp[2];
    unsigned nrp = 0U, nwp = 0U;
    uint64_t wfirst = wr_start & ~0xFFFULL;
    uint64_t wlast = (wr_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = wfirst;; pg += 0x1000ULL) {
        if (nwp >= 2U) return 0;
        if (!rv64_sha_resolve_page_w(ctx, pg, &wp[nwp++])) return 0;
        if (pg == wlast) break;
        if (pg > wlast) return 0;
    }
    if (words > 1U) {
        uint64_t rfirst = rd_start & ~0xFFFULL;
        uint64_t rlast = (rd_end - 1ULL) & ~0xFFFULL;
        for (uint64_t pg = rfirst;; pg += 0x1000ULL) {
            if (nrp >= 2U) return 0;
            if (!rv64_sha_resolve_page(ctx, pg, &rp[nrp++])) return 0;
            if (pg == rlast) break;
            if (pg > rlast) return 0;
        }
    }
    uint8_t *wh = (nwp == 1U) ? (wp[0].host + (wr_start & 0xFFFULL)) : NULL;
    const uint8_t *rh = (words > 1U && nrp == 1U) ? (rp[0].host + (rd_start & 0xFFFULL)) : NULL;
    uint32_t first_val = (uint32_t)ctx->regs[10];
    uint32_t raw = first_val;
    uint32_t last_val = first_val;
    if (wh != NULL) {
        memcpy(wh, &first_val, 4u);
    } else {
        rv64_sha_store32(wp, nwp, wr_start, first_val);
    }
    for (uint64_t j = 1U; j < words; ++j) {
        if (rh != NULL) {
            memcpy(&raw, rh + (j - 1ULL) * 4ULL, 4u);
        } else {
            raw = rv64_sha_load32(rp, nrp, s0 + s2 + j * 4ULL);
        }
        uint32_t val = __builtin_bswap32(raw);
        last_val = val;
        if (wh != NULL) {
            memcpy(wh + j * 4ULL, &val, 4u);
        } else {
            rv64_sha_store32(wp, nwp, s3 + s2 + j * 4ULL, val);
        }
    }
    ctx->regs[idx_r] = s4;
    ctx->regs[15] = s3 + s4 - 4ULL;
    if (words > 1U) {
        ctx->regs[1] = tb_pc;
        ctx->regs[10] = (uint64_t)(int64_t)(int32_t)last_val;
        ctx->regs[12] = (uint64_t)(int64_t)(int32_t)(raw << 24);
        ctx->regs[13] = 0x00ff0000ULL;
        ctx->regs[14] = (uint64_t)(((uint32_t)raw >> 8) & 0xff00U);
    }
    return (int64_t)steps;
}
#else
int64_t rv64_jit_sha256_rounds(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count) {
    (void)ctx; (void)budget; (void)tb_count;
    return 0;
}
int64_t rv64_jit_sha256_schedule(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count) {
    (void)ctx; (void)budget; (void)tb_count;
    return 0;
}
int64_t rv64_jit_sha256_loadswap(aerovm_cpu_t *ctx, uint64_t budget, uint64_t tb_count, uint64_t tb_pc) {
    (void)ctx; (void)budget; (void)tb_count; (void)tb_pc;
    return 0;
}
#endif

static const uint8_t rv64_memloop_zero_page[4096] = { 0 };
#define RV_MEMLOOP_MAX_ITERS 4096ULL
#define RV_MEMLOOP_MAX_PAGES 16U

int64_t rv64_jit_mem_loop(aerovm_cpu_t *ctx, uint64_t budget, uint64_t meta) {
    if (ctx == NULL || ctx->machine == NULL) return 0;
    aerovm_vm_core_t *m = ctx->machine;
    if (!ctx->softmmu_initialized) return 0;
    if (ctx->privilege == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL) return 0;
    uint32_t tb_count = (uint32_t)(meta & 0xFFFFULL);
    uint32_t kind = (uint32_t)((meta >> 16) & 0xFFULL);
    uint32_t shift = (uint32_t)((meta >> 24) & 0xFFULL);
    uint32_t dst_reg = (uint32_t)((meta >> 32) & 31ULL);
    uint32_t src_reg = (uint32_t)((meta >> 40) & 31ULL);
    uint32_t val_reg = (uint32_t)((meta >> 48) & 31ULL);
    uint32_t count_reg = (uint32_t)((meta >> 56) & 31ULL);
    if (tb_count == 0U || kind < 1U || kind > 5U || shift > 3U ||
        dst_reg == 0U || count_reg == 0U) {
        return 0;
    }
    const bool is_copy = (kind == 2U || kind == 3U);
    const bool is_ptr_limit = (kind == 4U || kind == 5U);
    uint32_t stride_shift = is_ptr_limit ? src_reg : shift;
    if (stride_shift > 7U) return 0;
    uint64_t elem_step = 1ULL << shift;
    uint64_t step = 1ULL << stride_shift;
    uint64_t dst_va = ctx->regs[dst_reg];
    uint64_t count;
    if (is_ptr_limit) {
        uint64_t end_va = ctx->regs[count_reg];
        if (end_va <= dst_va) return 0;
        uint64_t diff = end_va - dst_va;
        if (kind == 4U) { /* bne ptr, end */
            if ((diff & (step - 1ULL)) != 0ULL) return 0;
            count = diff >> stride_shift;
        } else { /* bltu ptr, end */
            count = ((diff - 1ULL) >> stride_shift) + 1ULL;
        }
    } else {
        count = ctx->regs[count_reg];
        if ((int64_t)count <= 0) return 0;
    }
    uint64_t max_iters = budget / tb_count;
    if (max_iters == 0ULL) return 0;
    uint64_t cap_iters = (RV_MEMLOOP_MAX_ITERS * 8ULL) >> stride_shift;
    uint64_t iters = count;
    if (iters > max_iters) iters = max_iters;
    if (iters > cap_iters) iters = cap_iters;
    uint64_t min_iters = (step >= 32ULL) ? 2ULL : 4ULL;
    if (iters < min_iters) return 0;
    uint64_t src_va = is_copy ? ctx->regs[src_reg] : 0ULL;
    if ((dst_va & (elem_step - 1ULL)) != 0ULL || (is_copy && (src_va & (elem_step - 1ULL)) != 0ULL)) {
        return 0;
    }
    uint64_t bytes = iters * step;
    if (bytes < iters || bytes > RV_MEMLOOP_MAX_ITERS * 8ULL) return 0;
    if (is_copy && dst_va < src_va + bytes && src_va < dst_va + bytes) {
        return 0;
    }
    bool xlate = needs_data_translation(ctx);
    uint64_t dst_pa_page[RV_MEMLOOP_MAX_PAGES];
    uint64_t src_pa_page[RV_MEMLOOP_MAX_PAGES];
    uint8_t *dst_host[RV_MEMLOOP_MAX_PAGES];
    const uint8_t *src_host[RV_MEMLOOP_MAX_PAGES];
    uint64_t dst_start_page = dst_va & ~0xFFFULL;
    uint64_t dst_end_page = (dst_va + bytes - 1ULL) & ~0xFFFULL;
    uint32_t dst_pages = (uint32_t)(((dst_end_page - dst_start_page) >> 12) + 1ULL);
    uint64_t src_start_page = 0ULL;
    uint32_t src_pages = 0U;
    if (is_copy) {
        src_start_page = src_va & ~0xFFFULL;
        uint64_t src_end_page = (src_va + bytes - 1ULL) & ~0xFFFULL;
        src_pages = (uint32_t)(((src_end_page - src_start_page) >> 12) + 1ULL);
    }
    if (dst_pages > RV_MEMLOOP_MAX_PAGES || src_pages > RV_MEMLOOP_MAX_PAGES) return 0;

    for (uint32_t i = 0U; i < dst_pages; ++i) {
        uint64_t va = dst_start_page + ((uint64_t)i << 12);
        uint64_t pa = va;
        uint8_t *hp = NULL;
        uint64_t tc = 0ULL, tv = 0ULL;
        if (xlate && !mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, &tc, &tv)) return 0;
        uint64_t off = 0ULL;
        if (!ram_gpa_to_offset_m(m, pa & ~0xFFFULL, 4096ULL, &off)) return 0;
        uint32_t p4k = (uint32_t)(off >> 12);
        if (p4k < m->smc_code_page_4k_len &&
            ((m->smc_code_page_4k != NULL && __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_ACQUIRE) != 0ULL) ||
             (m->num_harts > 1U && m->smp_res_page_4k != NULL &&
              __atomic_load_n(&m->smp_res_page_4k[p4k], __ATOMIC_ACQUIRE) != 0ULL))) {
            return 0;
        }
        if (RV_UNLIKELY(ctx->res_valid != 0 && (pa & ~0xFFFULL) == (ctx->res_addr & ~0xFFFULL))) {
            return 0;
        }
        dst_pa_page[i] = pa & ~0xFFFULL;
    }
    if (is_copy) {
        for (uint32_t i = 0U; i < src_pages; ++i) {
            uint64_t va = src_start_page + ((uint64_t)i << 12);
            uint64_t pa = va;
            uint8_t *hp = NULL;
            uint64_t tc = 0ULL, tv = 0ULL;
            if (xlate && !mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv)) return 0;
            if (!ram_in_bounds(ctx, pa & ~0xFFFULL, 1ULL)) return 0;
            src_pa_page[i] = pa & ~0xFFFULL;
        }
    }

    for (uint32_t i = 0U; i < dst_pages; ++i) {
        uint64_t off = ram_gpa_offset_fast_m(m, dst_pa_page[i]);
        uint8_t *page64 = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (page64 == NULL) return 0;
        dst_host[i] = page64 + (off & RV_RAM_PAGE_MASK);
    }
    if (is_copy) {
        for (uint32_t i = 0U; i < src_pages; ++i) {
            uint64_t off = ram_gpa_offset_fast_m(m, src_pa_page[i]);
            uint8_t *page64 = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
            src_host[i] = (page64 != NULL) ? (page64 + (off & RV_RAM_PAGE_MASK))
                                           : rv64_memloop_zero_page;
        }
    }

    if (!is_copy) {
        uint64_t v = (val_reg == 0U) ? 0ULL : ctx->regs[val_reg];
        uint8_t pat[8];
        uint32_t width = 1U << shift;
        bool uniform_byte = true;
        for (uint32_t b = 0U; b < width; ++b) {
            pat[b] = (uint8_t)(v >> (b * 8U));
            if (pat[b] != pat[0]) uniform_byte = false;
        }
        uint64_t cur = dst_va;
        uint64_t remaining = bytes;
        while (remaining > 0ULL) {
            uint32_t page_i = (uint32_t)(((cur & ~0xFFFULL) - dst_start_page) >> 12);
            uint32_t off = (uint32_t)(cur & 0xFFFULL);
            uint64_t chunk = 4096ULL - (uint64_t)off;
            if (chunk > remaining) chunk = remaining;
            uint8_t *dst = dst_host[page_i] + off;
            if (uniform_byte) {
                memset(dst, pat[0], (size_t)chunk);
            } else {
                for (uint64_t k = 0ULL; k < chunk; k += width) {
                    memcpy(dst + k, pat, width);
                }
            }
            cur += chunk;
            remaining -= chunk;
        }
    } else {
        uint64_t src_cur = src_va;
        uint64_t dst_cur = dst_va;
        uint64_t remaining = bytes;
        while (remaining > 0ULL) {
            uint32_t si = (uint32_t)(((src_cur & ~0xFFFULL) - src_start_page) >> 12);
            uint32_t di = (uint32_t)(((dst_cur & ~0xFFFULL) - dst_start_page) >> 12);
            uint32_t so = (uint32_t)(src_cur & 0xFFFULL);
            uint32_t doff = (uint32_t)(dst_cur & 0xFFFULL);
            uint64_t chunk = 4096ULL - (uint64_t)so;
            uint64_t dchunk = 4096ULL - (uint64_t)doff;
            if (dchunk < chunk) chunk = dchunk;
            if (chunk > remaining) chunk = remaining;
            memcpy(dst_host[di] + doff, src_host[si] + so, (size_t)chunk);
            src_cur += chunk;
            dst_cur += chunk;
            remaining -= chunk;
        }
        uint64_t last_src = src_va + bytes - (1ULL << shift);
        uint32_t li = (uint32_t)(((last_src & ~0xFFFULL) - src_start_page) >> 12);
        uint32_t lo = (uint32_t)(last_src & 0xFFFULL);
        uint32_t width = 1U << shift;
        uint64_t last_val = 0ULL;
        for (uint32_t b = 0U; b < width; ++b) {
            last_val |= ((uint64_t)src_host[li][lo + b]) << (b * 8U);
        }
        if (kind == 3U) {
            if (shift == 0U)      last_val = (uint64_t)(int64_t)(int8_t)last_val;
            else if (shift == 1U) last_val = (uint64_t)(int64_t)(int16_t)last_val;
            else if (shift == 2U) last_val = (uint64_t)(int64_t)(int32_t)last_val;
        }
        if (val_reg != 0U) ctx->regs[val_reg] = last_val;
        ctx->regs[src_reg] = src_va + bytes;
    }
    if (m->num_harts > 1U) {
        for (uint32_t i = 0U; i < dst_pages; ++i) {
            uint32_t p4k = (uint32_t)(ram_gpa_offset_fast_m(m, dst_pa_page[i]) >> 12);
            if (p4k < m->smc_code_page_4k_len) {
                if (m->smc_code_page_4k != NULL &&
                    __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_SEQ_CST) != 0ULL) {
                    rv64_smc_notify_write_page(ctx, m, p4k);
                }
                if (m->smp_res_page_4k != NULL &&
                    __atomic_load_n(&m->smp_res_page_4k[p4k], __ATOMIC_SEQ_CST) != 0ULL) {
                    invalidate_reservation(ctx, dst_pa_page[i], 4096ULL);
                }
            }
        }
    }
    ctx->regs[dst_reg] = dst_va + bytes;
    if (!is_ptr_limit) {
        ctx->regs[count_reg] = count - iters;
    }
    int64_t steps = (int64_t)(iters * (uint64_t)tb_count);
    return (iters == count) ? steps : -steps;
}

/* Page-safe guest strlen / memchr byte-scan accelerator (single-hart RAM).
 * Uses libc SIMD memchr() within each validated 4 KiB page while preserving
 * exact guest register values and fault boundaries. */
int64_t rv64_jit_byte_scan_loop(aerovm_cpu_t *ctx, uint64_t budget, uint64_t meta) {
    if (ctx == NULL || ctx->machine == NULL) return 0;
    aerovm_vm_core_t *m = ctx->machine;
    if (!ctx->softmmu_initialized) return 0;
    if (ctx->privilege == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL) return 0;

    uint32_t tb_count   = (uint32_t)(meta & 0xFFFFULL);
    uint32_t ptr_reg    = (uint32_t)((meta >> 16) & 31ULL);
    uint32_t tmp_reg    = (uint32_t)((meta >> 21) & 31ULL);
    uint32_t needle_reg = (uint32_t)((meta >> 26) & 31ULL);
    bool     is_signed  = ((meta >> 31) & 1ULL) != 0ULL;
    int32_t  load_bias  = (int32_t)(uint32_t)(meta >> 32);

    if (tb_count == 0U || ptr_reg == 0U || tmp_reg == 0U || ptr_reg == tmp_reg) {
        return 0;
    }
    uint64_t max_iters = budget / tb_count;
    if (max_iters < 8ULL) return 0;
    if (max_iters > 65536ULL) max_iters = 65536ULL;

    uint64_t needle_val = (needle_reg == 0U) ? 0ULL : ctx->regs[needle_reg];
    if (is_signed) {
        int64_t sv = (int64_t)needle_val;
        if (sv < -128LL || sv > 127LL) return 0;
    } else {
        if (needle_val > 255ULL) return 0;
    }
    uint8_t target_byte = (uint8_t)(needle_val & 0xFFULL);

    uint64_t ptr0 = ctx->regs[ptr_reg];
    uint64_t cur_va = ptr0 + (uint64_t)(int64_t)load_bias;
    bool xlate = needs_data_translation(ctx);

    uint64_t scanned = 0ULL;
    uint8_t last_byte = 0U;
    for (uint32_t pg_idx = 0U; pg_idx < RV_MEMLOOP_MAX_PAGES && scanned < max_iters; ++pg_idx) {
        uint64_t page_va = cur_va & ~0xFFFULL;
        uint64_t pa = page_va;
        uint8_t *hp = NULL;
        uint64_t tc = 0ULL, tv = 0ULL;
        if (xlate && !mmu_translate(ctx, page_va, RV_ACC_LOAD, &pa, &hp, &tc, &tv)) {
            break;
        }
        uint64_t off = 0ULL;
        if (!ram_gpa_to_offset_m(m, pa & ~0xFFFULL, 4096ULL, &off)) {
            break;
        }
        const uint8_t *page64 = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        const uint8_t *host_page = (page64 != NULL)
            ? (page64 + (off & RV_RAM_PAGE_MASK))
            : rv64_memloop_zero_page;

        uint32_t page_off = (uint32_t)(cur_va & 0xFFFULL);
        uint64_t chunk = 4096ULL - (uint64_t)page_off;
        if (chunk > max_iters - scanned) {
            chunk = max_iters - scanned;
        }
        const uint8_t *start_p = host_page + page_off;
        const void *hit = memchr(start_p, (int)target_byte, (size_t)chunk);
        if (hit != NULL) {
            uint64_t k = (uint64_t)((const uint8_t *)hit - start_p);
            uint64_t iters_done = scanned + k + 1ULL;
            ctx->regs[ptr_reg] = ptr0 + iters_done;
            ctx->regs[tmp_reg] = is_signed
                ? (uint64_t)(int64_t)(int8_t)target_byte
                : (uint64_t)target_byte;
            return (int64_t)(iters_done * (uint64_t)tb_count);
        }
        last_byte = start_p[chunk - 1ULL];
        scanned += chunk;
        cur_va += chunk;
    }

    if (scanned < 4ULL) {
        return 0;
    }
    ctx->regs[ptr_reg] = ptr0 + scanned;
    ctx->regs[tmp_reg] = is_signed
        ? (uint64_t)(int64_t)(int8_t)last_byte
        : (uint64_t)last_byte;
    return -(int64_t)(scanned * (uint64_t)tb_count);
}

#endif /* AEROVM_JIT_BATCH_EXEC_H */

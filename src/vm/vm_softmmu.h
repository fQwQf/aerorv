#ifndef AEROVM_CORE_SOFTMMU_H
#define AEROVM_CORE_SOFTMMU_H

/* ============================================================================
 * SoftMMU (3-Bank 16B Direct-Mapped TLB) & Epoch-Tagged Sv39 TLB Management
 * ========================================================================== */

static _Alignas(4096) const uint8_t k_zero_page_4k[4096] = { 0 };

/* Immutable static 4 KiB uniform pages shared across all sparse PFlash read-array slots */
#define RV_PFLASH_FF_16  0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, \
                         0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU
#define RV_PFLASH_FF_64  RV_PFLASH_FF_16, RV_PFLASH_FF_16, RV_PFLASH_FF_16, RV_PFLASH_FF_16
#define RV_PFLASH_FF_256 RV_PFLASH_FF_64, RV_PFLASH_FF_64, RV_PFLASH_FF_64, RV_PFLASH_FF_64
#define RV_PFLASH_FF_1K  RV_PFLASH_FF_256, RV_PFLASH_FF_256, RV_PFLASH_FF_256, RV_PFLASH_FF_256
static _Alignas(4096) const uint8_t k_pflash_ff_page[4096] = {
    RV_PFLASH_FF_1K, RV_PFLASH_FF_1K, RV_PFLASH_FF_1K, RV_PFLASH_FF_1K
};
static _Alignas(4096) const uint8_t k_pflash_zero_page[4096] = { 0 };

static rv64_softmmu_entry_t k_softmmu_empty[RV_SOFTMMU_SIZE];
static volatile int k_softmmu_empty_state = 0;

static void ensure_softmmu_empty_init(void) {
    if (RV_LIKELY(__atomic_load_n(&k_softmmu_empty_state, __ATOMIC_ACQUIRE) == 2)) {
        return;
    }
    int expected = 0;
    if (__atomic_compare_exchange_n(&k_softmmu_empty_state, &expected, 1, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        for (uint32_t i = 0U; i < RV_SOFTMMU_SIZE; i++) {
            k_softmmu_empty[i].tag = RV_SOFTMMU_INVALID;
            k_softmmu_empty[i].addend = 0;
        }
        __atomic_store_n(&k_softmmu_empty_state, 2, __ATOMIC_RELEASE);
    } else {
        while (__atomic_load_n(&k_softmmu_empty_state, __ATOMIC_ACQUIRE) != 2) {
            /* brief spin during one-time init */
        }
    }
}

RV_INLINE int softmmu_bank_index(const aerovm_cpu_t *ctx) {
    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    if (ctx->privilege == RV_PRIV_M || !rv64_satp_mode_is_paged(satp_mode)) {
        return 1; /* Bare / M-mode */
    }
    if (ctx->privilege == RV_PRIV_U) {
        return 0; /* U-mode Sv39 */
    }
    return ((ctx->mstatus & RV_MSTATUS_SUM) != 0ULL) ? 2 : 1; /* S-mode Sv39 */
}

static inline bool softmmu_ensure_bank_allocated(rv64_softmmu_ctx_t *sc, int b) {
    uint8_t bit = (uint8_t)(1U << (uint32_t)b);
    if (RV_LIKELY((__atomic_load_n(&sc->bank_alloc_mask, __ATOMIC_ACQUIRE) & bit) != 0U)) {
        return true;
    }
    rv64_softmmu_entry_t *nr = (rv64_softmmu_entry_t *)malloc(RV_SOFTMMU_SIZE * sizeof(rv64_softmmu_entry_t));
    rv64_softmmu_entry_t *nw = (rv64_softmmu_entry_t *)malloc(RV_SOFTMMU_SIZE * sizeof(rv64_softmmu_entry_t));
    uint64_t *nr_pa = (uint64_t *)calloc(RV_SOFTMMU_SIZE, sizeof(uint64_t));
    uint64_t *nw_pa = (uint64_t *)calloc(RV_SOFTMMU_SIZE, sizeof(uint64_t));
    uint64_t *nw_chk = (uint64_t *)calloc(64U, sizeof(uint64_t));
    if (RV_UNLIKELY(nr == NULL || nw == NULL || nr_pa == NULL || nw_pa == NULL || nw_chk == NULL)) {
        free(nr);
        free(nw);
        free(nr_pa);
        free(nw_pa);
        free(nw_chk);
        return false;
    }
    for (uint32_t i = 0U; i < RV_SOFTMMU_SIZE; i++) {
        nr[i].tag = RV_SOFTMMU_INVALID;
        nr[i].addend = 0;
        nw[i].tag = RV_SOFTMMU_INVALID;
        nw[i].addend = 0;
    }
    sc->r[b] = nr;
    sc->w[b] = nw;
    sc->r_pa[b] = nr_pa;
    sc->w_pa[b] = nw_pa;
    sc->w_pa_chunk[b] = nw_chk;
    sc->r_dirty[b] = 0ULL;
    sc->w_dirty[b] = 0ULL;
    sc->r_has_zero[b] = 0U;
    __atomic_fetch_or(&sc->bank_alloc_mask, bit, __ATOMIC_RELEASE);
    return true;
}

static void softmmu_flush_bank_r(aerovm_cpu_t *ctx, uint32_t c, int b) {
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    if ((__atomic_load_n(&sc->bank_alloc_mask, __ATOMIC_ACQUIRE) & (uint8_t)(1U << (uint32_t)b)) == 0U) {
        sc->r_dirty[b] = 0ULL;
        sc->r_has_zero[b] = 0U;
        return;
    }
    uint64_t mask = sc->r_dirty[b];
    if (mask == 0ULL) {
        sc->r_has_zero[b] = 0U;
        return;
    }
    rv64_softmmu_entry_t *tbl = sc->r[b];
    while (mask != 0ULL) {
        uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
        mask &= mask - 1ULL;
        uint32_t base = chunk << 6;
        for (uint32_t i = 0U; i < 64U; i++) {
            tbl[base + i].tag = RV_SOFTMMU_INVALID;
        }
    }
    sc->r_dirty[b] = 0ULL;
    sc->r_has_zero[b] = 0U;
}

static void softmmu_flush_bank_w(aerovm_cpu_t *ctx, uint32_t c, int b) {
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    if ((__atomic_load_n(&sc->bank_alloc_mask, __ATOMIC_ACQUIRE) & (uint8_t)(1U << (uint32_t)b)) == 0U) {
        sc->w_dirty[b] = 0ULL;
        return;
    }
    uint64_t mask = sc->w_dirty[b];
    if (mask == 0ULL) {
        return;
    }
    rv64_softmmu_entry_t *tbl = sc->w[b];
    while (mask != 0ULL) {
        uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
        mask &= mask - 1ULL;
        uint32_t base = chunk << 6;
        for (uint32_t i = 0U; i < 64U; i++) {
            tbl[base + i].tag = RV_SOFTMMU_INVALID;
        }
    }
    if (sc->w_pa_chunk[b] != NULL) {
        memset(sc->w_pa_chunk[b], 0, 64U * sizeof(uint64_t));
    }
    sc->w_dirty[b] = 0ULL;
}

static void softmmu_ctx_invalidate_meta(rv64_softmmu_ctx_t *sc) {
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        sc->bank_satp[b] = UINT64_MAX;
        sc->bank_mxr[b] = 0xFFU;
        sc->bank_is_sv39[b] = 0xFFU;
    }
}

static void softmmu_ctx_flush_all(aerovm_cpu_t *ctx, uint32_t c) {
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        softmmu_flush_bank_r(ctx, c, (int)b);
        softmmu_flush_bank_w(ctx, c, (int)b);
    }
    softmmu_ctx_invalidate_meta(&ctx->softmmu_ctx[c]);
}

static bool softmmu_init(aerovm_cpu_t *ctx) {
    ensure_softmmu_empty_init();
    ctx->softmmu_empty = k_softmmu_empty;
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        sc->valid = 0U;
        sc->bank_alloc_mask = 0U;
        sc->satp = UINT64_MAX;
        sc->lru = 0ULL;
        softmmu_ctx_invalidate_meta(sc);
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            sc->r[b] = k_softmmu_empty;
            sc->w[b] = k_softmmu_empty;
            sc->r_pa[b] = NULL;
            sc->w_pa[b] = NULL;
            sc->w_pa_chunk[b] = NULL;
            sc->r_dirty[b] = 0ULL;
            sc->w_dirty[b] = 0ULL;
            sc->r_has_zero[b] = 0U;
        }
    }
    /* Lazily materialize ONLY context 0 bank 1 (M-mode / Bare / PLV0 kernel) at boot;
     * remaining 23 (context, bank) tables allocate on-demand, saving ~288 MiB on 64-hart SMP! */
    if (!softmmu_ensure_bank_allocated(&ctx->softmmu_ctx[0], 1)) {
        return false;
    }
    ctx->softmmu_ctx_cur = 0U;
    ctx->softmmu_ctx_lru = 0ULL;
    ctx->softmmu_valid_mask = 0U;
    ctx->softmmu_initialized = 1U;
    ctx->softmmu_r_active = ctx->softmmu_ctx[0].r[1];
    ctx->softmmu_w_active = ctx->softmmu_ctx[0].w[1];
    ctx->softmmu_w_fast = ctx->softmmu_ctx[0].w[1];
    ctx->softmmu_r_pa_active = ctx->softmmu_ctx[0].r_pa[1];
    ctx->softmmu_w_pa_active = ctx->softmmu_ctx[0].w_pa[1];
    return true;
}

static void softmmu_destroy(aerovm_cpu_t *ctx) {
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        uint8_t amask = sc->bank_alloc_mask;
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            if ((amask & (1U << b)) != 0U) {
                free(sc->r[b]);
                free(sc->w[b]);
                free(sc->r_pa[b]);
                free(sc->w_pa[b]);
                free(sc->w_pa_chunk[b]);
            }
            sc->r[b] = NULL;
            sc->w[b] = NULL;
            sc->r_pa[b] = NULL;
            sc->w_pa[b] = NULL;
            sc->w_pa_chunk[b] = NULL;
        }
        sc->bank_alloc_mask = 0U;
        sc->valid = 0U;
    }
    ctx->softmmu_valid_mask = 0U;
    ctx->softmmu_initialized = 0U;
    ctx->softmmu_r_active = NULL;
    ctx->softmmu_w_active = NULL;
    ctx->softmmu_w_fast = NULL;
    ctx->softmmu_r_pa_active = NULL;
    ctx->softmmu_w_pa_active = NULL;
}

void rv64_softmmu_flush_all(aerovm_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    __atomic_store_n(&ctx->softmmu_valid_mask, 0U, __ATOMIC_RELEASE);
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        softmmu_ctx_flush_all(ctx, c);
        ctx->softmmu_ctx[c].valid = 0U;
        ctx->softmmu_ctx[c].satp = UINT64_MAX;
    }
    /* A JIT slice can refill immediately after SFENCE.VMA, before the next
     * entry sync. Keep the active bank valid so a later per-VA fence sees
     * those refills when the guest reuses the same VA for another page. */
    rv64_softmmu_sync_active(ctx);
}

static void tlb_flush_c_only(aerovm_cpu_t *ctx) {
    ctx->tlb_epoch++;
    if (RV_UNLIKELY(ctx->tlb_epoch == 0U)) {
        for (int i = 0; i < RV_TLB_SIZE; i++) {
            ctx->tlb[i].epoch = 0U;
        }
        ctx->tlb_epoch = 1U;
    }
    ctx->tlb_super_cnt = 0U;
    ctx->tlb_has_non_2m_super = 0U;
    ctx->has_nonglobal_high_exec = 0U;
    memset(ctx->tlb_super_bloom, 0, sizeof(ctx->tlb_super_bloom));
    memset(ctx->tlb_super_asid_bits, 0, sizeof(ctx->tlb_super_asid_bits));
}

void rv64_softmmu_on_satp_change(aerovm_cpu_t *ctx) {
    /* TLB entries and SoftMMU context tables are keyed by the full satp
     * (including ASID) and survive switches; SFENCE.VMA invalidates them
     * explicitly on page-table updates. This matches the Java Mmu and lets
     * guests with ASID support avoid refill storms on context switches. */
    (void)ctx;
}

static void softmmu_on_zero_page_alloc(aerovm_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (!sc->valid) continue;
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            if (sc->r_has_zero[b] != 0U) {
                softmmu_flush_bank_r(ctx, c, (int)b);
            }
        }
    }
}

static int32_t softmmu_find_context(aerovm_cpu_t *ctx, uint64_t want_satp) {
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (sc->valid && sc->satp == want_satp) {
            sc->lru = ++ctx->softmmu_ctx_lru;
            return (int32_t)c;
        }
    }
    return -1;
}

static uint32_t softmmu_select_context(aerovm_cpu_t *ctx, uint64_t want_satp) {
    int32_t hit = softmmu_find_context(ctx, want_satp);
    if (hit >= 0) {
        return (uint32_t)hit;
    }
    uint64_t seq = ++ctx->softmmu_ctx_lru;
    uint32_t victim = 0U;
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (!sc->valid) {
            victim = c;
            break;
        }
        if (sc->lru < ctx->softmmu_ctx[victim].lru) {
            victim = c;
        }
    }
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[victim];
    if (sc->valid) {
        softmmu_ctx_flush_all(ctx, victim);
    }
    sc->valid = 1U;
    sc->satp = want_satp;
    sc->lru = seq;
    __atomic_fetch_or(&ctx->softmmu_valid_mask, (uint16_t)(1U << victim), __ATOMIC_RELEASE);
    return victim;
}

static void aerovm_la64_softmmu_sync_active(aerovm_cpu_t *ctx);

void rv64_softmmu_sync_active(aerovm_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        aerovm_la64_softmmu_sync_active(ctx);
        return;
    }
    int b = softmmu_bank_index(ctx);
    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    uint8_t is_sv39 = (ctx->privilege != RV_PRIV_M && rv64_satp_mode_is_paged(satp_mode)) ? 1U : 0U;
    uint64_t want_satp = is_sv39 ? ctx->satp : 0ULL;
    uint8_t want_mxr = is_sv39 ? (uint8_t)((ctx->mstatus & RV_MSTATUS_MXR) != 0ULL) : 0U;

    uint32_t c = softmmu_select_context(ctx, want_satp);
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    if (RV_UNLIKELY(!softmmu_ensure_bank_allocated(sc, b))) {
        ctx->softmmu_r_active = (rv64_softmmu_entry_t *)ctx->softmmu_empty;
        ctx->softmmu_w_active = (rv64_softmmu_entry_t *)ctx->softmmu_empty;
        ctx->softmmu_w_fast = (rv64_softmmu_entry_t *)ctx->softmmu_empty;
        return;
    }
    if (RV_UNLIKELY(sc->bank_is_sv39[b] != is_sv39 ||
                    sc->bank_satp[b] != want_satp ||
                    sc->bank_mxr[b] != want_mxr)) {
        softmmu_flush_bank_r(ctx, c, b);
        softmmu_flush_bank_w(ctx, c, b);
        sc->bank_is_sv39[b] = is_sv39;
        sc->bank_satp[b] = want_satp;
        sc->bank_mxr[b] = want_mxr;
    }
    ctx->softmmu_ctx_cur = c;
    ctx->softmmu_r_active = sc->r[b];
    ctx->softmmu_w_active = sc->w[b];
    bool is_1hart_res = ((ctx->machine == NULL || ctx->machine->num_harts <= 1U) &&
                         ctx->res_valid != 0);
    ctx->softmmu_w_fast = is_1hart_res
                              ? (rv64_softmmu_entry_t *)ctx->softmmu_empty
                              : sc->w[b];
    ctx->softmmu_r_pa_active = sc->r_pa[b];
    ctx->softmmu_w_pa_active = sc->w_pa[b];
}

static void tlb_flush(aerovm_cpu_t *ctx);

static inline bool satp_asid_matches(uint64_t satp, uint64_t asid) {
    return ((satp & RV_SATP_ASID_MASK) >> 44) == (asid & 0xFFFFULL);
}
static inline uint32_t tlb_asid_index(uint64_t satp) {
    return (uint32_t)((satp >> 44) & 0xFFFFULL);
}
static inline bool tlb_entry_current(const aerovm_cpu_t *ctx, const rv64_tlb_entry_t *ent,
                                     uint64_t vpn, uint64_t satp) {
    return ent->epoch == ctx->tlb_epoch && ent->vpn == vpn && ent->satp == satp &&
           ent->asid_gen == ctx->tlb_asid_gen[tlb_asid_index(satp)];
}
static inline bool tlb_super_asid_test_clear(aerovm_cpu_t *ctx, uint32_t asid) {
    uint32_t byte = asid >> 3;
    uint8_t mask = (uint8_t)(1U << (asid & 7U));
    if ((ctx->tlb_super_asid_bits[byte] & mask) == 0U) return false;
    ctx->tlb_super_asid_bits[byte] &= (uint8_t)~mask;
    return true;
}

/* Invalidate translations for a single ASID (SFENCE.VMA zero, asid). */
void rv64_tlb_flush_asid(aerovm_cpu_t *ctx, uint64_t asid) {
    uint32_t a = (uint32_t)(asid & 0xFFFFULL);
    if (RV_UNLIKELY(ctx->tlb_super_cnt > RV_TLB_MAX_SUPER)) {
        (void)tlb_super_asid_test_clear(ctx, a);
        tlb_flush(ctx);
        return;
    }
    if (RV_UNLIKELY(tlb_super_asid_test_clear(ctx, a))) {
        tlb_flush(ctx);
        return;
    }
    uint32_t g = ctx->tlb_asid_gen[a] + 1U;
    if (RV_UNLIKELY(g == 0U)) {
        /* Generation wrap: invalidate everything before reusing gen 1. */
        tlb_flush(ctx);
        g = 1U;
    }
    ctx->tlb_asid_gen[a] = g;
    if (RV_LIKELY(ctx->softmmu_initialized)) {
        for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
            rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
            if (sc->valid && satp_asid_matches(sc->satp, asid)) {
                softmmu_ctx_flush_all(ctx, c);
                sc->valid = 0U;
                sc->satp = UINT64_MAX;
                __atomic_fetch_and(&ctx->softmmu_valid_mask, (uint16_t)~(1U << c), __ATOMIC_RELEASE);
            }
        }
        if (ctx->softmmu_initialized &&
            ctx->softmmu_ctx[ctx->softmmu_ctx_cur].valid == 0U) {
            /* Next run re-syncs active pointers; keep them coherent now. */
            rv64_softmmu_sync_active(ctx);
        }
    }
}

/* Invalidate one VA for a single ASID (SFENCE.VMA va, asid). */
bool rv64_tlb_flush_va_asid(aerovm_cpu_t *ctx, uint64_t va, uint64_t asid) {
    uint64_t vpn = va >> 12;
    uint32_t scnt = ctx->tlb_super_cnt;
    if (scnt != 0U) {
        if (RV_UNLIKELY(scnt > RV_TLB_MAX_SUPER)) {
            tlb_flush(ctx);
            return true;
        }
        uint32_t bidx = rv64_super_2m_bloom_idx(vpn);
        if (ctx->tlb_has_non_2m_super != 0U ||
            ((ctx->tlb_super_bloom[bidx >> 6] >> (bidx & 63U)) & 1ULL) != 0ULL) {
            for (uint32_t i = 0U; i < scnt; i++) {
                if ((vpn & ctx->tlb_super_mask[i]) == ctx->tlb_super_base[i]) {
                    tlb_flush(ctx);
                    return true;
                }
            }
        }
    }
    uint32_t idx = (uint32_t)(vpn & RV_TLB_MASK);
    rv64_tlb_entry_t *ent = &ctx->tlb[idx];
    if (ent->epoch == ctx->tlb_epoch && ent->vpn == vpn &&
        satp_asid_matches(ent->satp, asid)) {
        ent->epoch = 0U;
    }
    if (RV_LIKELY(ctx->softmmu_initialized)) {
        for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
            rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
            if (!sc->valid || !satp_asid_matches(sc->satp, asid)) continue;
            uint8_t amask = __atomic_load_n(&sc->bank_alloc_mask, __ATOMIC_ACQUIRE);
            for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
                if ((amask & (1U << b)) == 0U) continue;
                __atomic_store_n(&sc->r[b][idx].tag, RV_SOFTMMU_INVALID, __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w[b][idx].tag, RV_SOFTMMU_INVALID, __ATOMIC_RELEASE);
            }
        }
    }
    return false;
}

RV_INLINE void rv64_smp_record_w_slot(aerovm_vm_core_t *m, uint32_t p4k, uint32_t idx) {
    if (m->smp_w_slot_4k == NULL || p4k >= m->smc_code_page_4k_len) {
        return;
    }
    uint64_t want = (uint64_t)(idx & 0xFFFFU);
    uint64_t cur = __atomic_load_n(&m->smp_w_slot_4k[p4k], __ATOMIC_ACQUIRE);
    for (;;) {
        if (cur == 0xFFFEFFFEFFFEFFFEULL) return;
        uint64_t s0 = cur & 0xFFFFULL;
        uint64_t s1 = (cur >> 16) & 0xFFFFULL;
        uint64_t s2 = (cur >> 32) & 0xFFFFULL;
        uint64_t s3 = (cur >> 48) & 0xFFFFULL;
        if (s0 == want || s1 == want || s2 == want || s3 == want) return;
        uint64_t next;
        if (s0 == 0xFFFFULL)      next = (cur & ~0xFFFFULL) | want;
        else if (s1 == 0xFFFFULL) next = (cur & ~(0xFFFFULL << 16)) | (want << 16);
        else if (s2 == 0xFFFFULL) next = (cur & ~(0xFFFFULL << 32)) | (want << 32);
        else if (s3 == 0xFFFFULL) next = (cur & ~(0xFFFFULL << 48)) | (want << 48);
        else                      next = 0xFFFEFFFEFFFEFFFEULL;
        if (__atomic_compare_exchange_n(&m->smp_w_slot_4k[p4k], &cur, next, false,
                                        __ATOMIC_SEQ_CST, __ATOMIC_ACQUIRE)) {
            return;
        }
    }
}

void rv64_softmmu_mark_code_page(aerovm_cpu_t *ctx, uint32_t ram_page_4k) {
    if (RV_UNLIKELY(ctx == NULL || ctx->machine == NULL || !ctx->softmmu_initialized ||
                    (ram_page_4k & RV_JIT_ROM_PAGE_FLAG) != 0U)) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t packed = 0xFFFEFFFEFFFEFFFEULL;
    if (m->num_harts > 1U && m->smp_w_slot_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
        packed = __atomic_load_n(&m->smp_w_slot_4k[ram_page_4k], __ATOMIC_SEQ_CST);
        if (packed == 0xFFFFFFFFFFFFFFFFULL) {
            return;
        }
    }
    uint32_t vmask = (uint32_t)__atomic_load_n(&ctx->softmmu_valid_mask, __ATOMIC_ACQUIRE);
    if (vmask == 0U) {
        return;
    }
    uint64_t target_pa_page = ram_offset_to_gpa_m(m, (uint64_t)ram_page_4k << 12);
    if (packed != 0xFFFEFFFEFFFEFFFEULL) {
        uint32_t slots[4] = {
            (uint32_t)(packed & 0xFFFFULL),
            (uint32_t)((packed >> 16) & 0xFFFFULL),
            (uint32_t)((packed >> 32) & 0xFFFFULL),
            (uint32_t)((packed >> 48) & 0xFFFFULL)
        };
        uint32_t nslots = 0U;
        while (nslots < 4U && slots[nslots] < RV_SOFTMMU_SIZE) nslots++;
        while (vmask != 0U) {
            uint32_t c = (uint32_t)__builtin_ctz(vmask);
            vmask &= vmask - 1U;
            rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
            uint8_t amask = __atomic_load_n(&sc->bank_alloc_mask, __ATOMIC_ACQUIRE);
            for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
                if ((amask & (1U << b)) == 0U) continue;
                rv64_softmmu_entry_t *tbl = sc->w[b];
                for (uint32_t si = 0U; si < nslots; si++) {
                    uint32_t s = slots[si];
                    uint64_t cur_tag = __atomic_load_n(&tbl[s].tag, __ATOMIC_ACQUIRE);
                    if ((cur_tag & RV_SOFTMMU_SLOW_BIT) == 0ULL &&
                        __atomic_load_n(&sc->w_pa[b][s], __ATOMIC_RELAXED) == target_pa_page) {
                        (void)__atomic_compare_exchange_n(&tbl[s].tag, &cur_tag, cur_tag | RV_SOFTMMU_SLOW_BIT,
                                                          false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    }
                }
            }
        }
        return;
    }
    uint32_t pa_h = RV_PA_CHUNK_HASH(target_pa_page);
    while (vmask != 0U) {
        uint32_t c = (uint32_t)__builtin_ctz(vmask);
        vmask &= vmask - 1U;
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        uint8_t amask = __atomic_load_n(&sc->bank_alloc_mask, __ATOMIC_ACQUIRE);
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            if ((amask & (1U << b)) == 0U) continue;
            uint64_t mask = __atomic_load_n(&sc->w_dirty[b], __ATOMIC_ACQUIRE);
            if (sc->w_pa_chunk[b] != NULL) {
                mask &= __atomic_load_n(&sc->w_pa_chunk[b][pa_h], __ATOMIC_SEQ_CST);
            }
            if (mask == 0ULL) {
                continue;
            }
            rv64_softmmu_entry_t *tbl = sc->w[b];
            const uint64_t *pa_tbl = sc->w_pa[b];
            while (mask != 0ULL) {
                uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
                mask &= mask - 1ULL;
                uint32_t base = chunk << 6;
                for (uint32_t i = 0U; i < 64U; i++) {
                    uint32_t idx = base + i;
                    uint64_t cur_tag = __atomic_load_n(&tbl[idx].tag, __ATOMIC_ACQUIRE);
                    if ((cur_tag & RV_SOFTMMU_SLOW_BIT) == 0ULL &&
                        __atomic_load_n(&pa_tbl[idx], __ATOMIC_RELAXED) == target_pa_page) {
                        (void)__atomic_compare_exchange_n(&tbl[idx].tag, &cur_tag, cur_tag | RV_SOFTMMU_SLOW_BIT,
                                                          false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    }
                }
            }
        }
    }
}

#endif /* AEROVM_CORE_SOFTMMU_H */

/*
 * AeroVM — LoongArch64 (LA64 v1.10) MMU, DMW, Architectural TLB & SoftMMU Bridge
 *
 * Implements:
 *   1. Direct Physical Addressing (`CRMD.DA=1, PG=0`)
 *   2. Direct Mapping Windows (`DMW0..DMW3` matching `VSEG` + `PLV`)
 *   3. 64-Entry Unified Architectural MTLB (`TLBSRCH/TLBRD/TLBWR/TLBFILL/TLBCLR/TLBFLUSH/INVTLB`)
 *   4. Hardware Multi-Level Page Table Walker driven by `PWCL`/`PWCH` (`PGDL`/`PGDH`,
 *      including directory huge pages) + `LDDIR`/`LDPTE` instructions & `TLBR` refill mode
 *   5. 1-Branch Shared SoftMMU Refill (`aerovm_la64_softmmu_fill_r/w`) with full SMC coherence
 */
#ifndef AEROVM_LA64_MMU_H
#define AEROVM_LA64_MMU_H

static inline uint32_t la64_cur_plv(const aerovm_cpu_t *ctx) {
    return (uint32_t)(ctx->la64.crmd & LA64_CRMD_PLV_MASK);
}

static inline bool la64_is_paged(const aerovm_cpu_t *ctx) {
    return (ctx->la64.crmd & LA64_CRMD_PG) != 0ULL &&
           (ctx->la64.crmd & LA64_CRMD_DA) == 0ULL;
}

uint64_t aerovm_la64_mmu_context_key(const aerovm_cpu_t *ctx) {
    if (!la64_is_paged(ctx)) {
        return 0ULL;
    }
    uint64_t asid = ctx->la64.asid & 0x3FFULL;
    uint64_t dmw_mix = (ctx->la64.dmw[0] * 0x9E3779B97F4A7C15ULL) ^
                       (ctx->la64.dmw[1] * 0xBF58476D1CE4E5B9ULL) ^
                       (ctx->la64.dmw[2] << 7) ^ (ctx->la64.dmw[3] << 13);
    uint64_t root_mix = ((ctx->la64.pgdl >> 12) ^ ((ctx->la64.pgdh >> 12) << 17) ^
                         (dmw_mix >> 20)) & 0x00000FFFFFFFFFFFULL;
    /* Top nibble = 8 (RV_SATP_MODE_SV39 compatible key) so SoftMMU & JIT SATP-ID caches
     * track up to 64 live LA64 address spaces with zero flushes on context switch! */
    return (8ULL << 60) | (asid << 44) | root_mix;
}

uint64_t aerovm_la64_kernel_mmu_key(const aerovm_cpu_t *ctx) {
    if (!la64_is_paged(ctx) || ctx->la64.has_nonglobal_high_tlb != 0U) {
        return 0ULL;
    }
    uint64_t dmw_mix = ((ctx->la64.dmw[0] & 1ULL) ? (ctx->la64.dmw[0] * 0x9E3779B97F4A7C15ULL) : 0ULL) ^
                       ((ctx->la64.dmw[1] & 1ULL) ? (ctx->la64.dmw[1] * 0xBF58476D1CE4E5B9ULL) : 0ULL) ^
                       ((ctx->la64.dmw[2] & 1ULL) ? (ctx->la64.dmw[2] << 7) : 0ULL) ^
                       ((ctx->la64.dmw[3] & 1ULL) ? (ctx->la64.dmw[3] << 13) : 0ULL);
    uint64_t cfg_mix = (ctx->la64.pwcl * 0x94D049BB133111EBULL) ^
                       (ctx->la64.pwch * 0xD6E8FEB86659FD93ULL) ^
                       ((ctx->la64.stlbps & 0x3FULL) << 35);
    uint64_t root_mix = (((ctx->la64.pgdh >> 12) << 5) ^ (dmw_mix >> 20) ^ (cfg_mix >> 20)) &
                        0x00000FFFFFFFFFFFULL;
    /* Sentinel ASID 0xFFFF (outside 10-bit 0..0x3FF LA64 ASIDs) isolates kernel key in satp_cache */
    return (8ULL << 60) | (0xFFFFULL << 44) | (root_mix | 1ULL);
}

uint32_t aerovm_la64_jit_compute_flags(const aerovm_cpu_t *ctx) {
    uint32_t plv = la64_cur_plv(ctx);
    uint32_t f = TB_FLAG_LA64 | ((plv & 3U) << 5);
    if (!la64_is_paged(ctx)) {
        f |= 3U; /* Direct physical fetch mode (matches RV_PRIV_M direct physical path) */
    } else {
        /* Mapped mode: map PLV3(user)->0, PLV0(kernel)->1, PLV1/2->2, and keep exact PLV in [6:5] */
        uint32_t low = (plv == LA64_PLV3) ? 0U : (plv == LA64_PLV0) ? 1U : 2U;
        f |= low | TB_FLAG_SV39;
    }
    if ((ctx->la64.euen & LA64_EUEN_FPE) != 0ULL) {
        f |= TB_FLAG_FP_ON;
    }
    f |= TB_FLAG_TIME_OK;
    uint32_t la_rm = (ctx->la64.fcsr0 >> 8) & 3U;
    /* Map LA64 RM (0=RNE, 1=RZ, 2=RP/+inf, 3=RM/-inf) to canonical RM (0=RNE, 1=RTZ, 2=RDN, 3=RUP) */
    static const uint8_t k_rm_map[4] = { 0U, 1U, 3U, 2U };
    f |= ((uint32_t)k_rm_map[la_rm] << TB_FLAG_FRM_SHIFT);
    if (ctx->jit_clint_ticking != 0U) {
        f |= TB_FLAG_CLINT_TICK;
    }
    return f;
}

static inline int la64_softmmu_bank(const aerovm_cpu_t *ctx) {
    if (!la64_is_paged(ctx)) return 1;
    uint32_t plv = la64_cur_plv(ctx);
    if (plv == LA64_PLV3) return 0;
    if (plv == LA64_PLV0) return 1;
    return 2;
}

static void aerovm_la64_softmmu_sync_active(aerovm_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) return;
    int b = la64_softmmu_bank(ctx);
    uint8_t is_mapped = la64_is_paged(ctx) ? 1U : 0U;
    uint64_t want_key = is_mapped ? aerovm_la64_mmu_context_key(ctx) : 0ULL;
    uint8_t want_plv = (uint8_t)(la64_cur_plv(ctx) | 0x80U);

    uint32_t c = softmmu_select_context(ctx, want_key);
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    if (RV_UNLIKELY(!softmmu_ensure_bank_allocated(sc, b))) {
        ctx->softmmu_r_active = (rv64_softmmu_entry_t *)ctx->softmmu_empty;
        ctx->softmmu_w_active = (rv64_softmmu_entry_t *)ctx->softmmu_empty;
        ctx->softmmu_w_fast = (rv64_softmmu_entry_t *)ctx->softmmu_empty;
        return;
    }
    if (RV_UNLIKELY(sc->bank_is_sv39[b] != is_mapped ||
                    sc->bank_satp[b] != want_key ||
                    sc->bank_mxr[b] != want_plv)) {
        softmmu_flush_bank_r(ctx, c, b);
        softmmu_flush_bank_w(ctx, c, b);
        sc->bank_is_sv39[b] = is_mapped;
        sc->bank_satp[b] = want_key;
        sc->bank_mxr[b] = want_plv;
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

static bool la64_read_phys_u64(aerovm_cpu_t *ctx, uint64_t pa, uint64_t *out_val) {
    pa &= LA64_PHYS_MASK;
    uint64_t p_off = 0ULL;
    if (RV_LIKELY(ram_gpa_to_offset_m(ctx->machine, pa, 8ULL, &p_off))) {
        *out_val = ram_read_u64_off(ctx, p_off);
        return true;
    }
    const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(ctx->machine, pa, 8ULL);
    if (asl != NULL) {
        *out_val = read_le64(asl->data + (pa - asl->base));
        return true;
    }
    return false;
}

static bool la64_check_tlbelo_perms(uint64_t lo, uint32_t cur_plv, int acc, uint64_t *out_cause) {
    if ((lo & LA64_TLBELO_V) == 0ULL) {
        *out_cause = (acc == RV_ACC_FETCH) ? LA64_EXCCODE_PIF
                   : (acc == RV_ACC_LOAD)  ? LA64_EXCCODE_PIL
                                           : LA64_EXCCODE_PIS;
        return false;
    }
    uint32_t pte_plv = (uint32_t)((lo & LA64_TLBELO_PLV_MASK) >> LA64_TLBELO_PLV_SHIFT);
    bool rplv = (lo & LA64_TLBELO_RPLV) != 0ULL;
    if (rplv ? (cur_plv != pte_plv) : (cur_plv > pte_plv)) {
        *out_cause = LA64_EXCCODE_PPI;
        return false;
    }
    if (acc == RV_ACC_LOAD && (lo & LA64_TLBELO_NR) != 0ULL) {
        *out_cause = LA64_EXCCODE_PNR;
        return false;
    }
    if (acc == RV_ACC_FETCH && (lo & LA64_TLBELO_NX) != 0ULL) {
        *out_cause = LA64_EXCCODE_PNX;
        return false;
    }
    if (acc == RV_ACC_STORE && (lo & LA64_TLBELO_D) == 0ULL) {
        *out_cause = LA64_EXCCODE_PME;
        return false;
    }
    return true;
}

/* Map architectural TLB index (0..2047 STLB [way=10:8, set=7:0], 2048..2111 MTLB)
 * to cache-contiguous storage slot so all 8 ways of an STLB set sit adjacent in L1D. */
static inline uint32_t la64_tlb_arch_to_slot(uint32_t arch_idx) {
    if (arch_idx < LA64_STLB_ENTRIES) {
        uint32_t set = arch_idx & (LA64_STLB_SETS - 1U);
        uint32_t way = (arch_idx >> 8) & (LA64_STLB_WAYS - 1U);
        return (set << 3) | way;
    }
    return LA64_STLB_ENTRIES + ((arch_idx - LA64_STLB_ENTRIES) & (LA64_MTLB_ENTRIES - 1U));
}

static inline uint32_t la64_tlb_slot_to_arch(uint32_t slot) {
    if (slot < LA64_STLB_ENTRIES) {
        uint32_t set = slot >> 3;
        uint32_t way = slot & 7U;
        return (way << 8) | set;
    }
    return slot;
}

static inline uint8_t la64_eff_stlb_ps(const aerovm_cpu_t *ctx) {
    uint8_t ps = (uint8_t)(ctx->la64.stlbps & 0x3FULL);
    return (ps >= 12U && ps <= 30U) ? ps : 12U;
}

static inline bool la64_stlb_slot_is_noncanon(const aerovm_cpu_t *ctx, uint32_t slot, const la64_tlb_entry_t *ent) {
    if (!ent->e || slot >= LA64_STLB_ENTRIES) return false;
    uint8_t stlb_ps = la64_eff_stlb_ps(ctx);
    uint32_t set = slot >> 3;
    return (ent->ps != stlb_ps) || (((ent->vppn >> (stlb_ps + 1U)) & 0xFFULL) != (uint64_t)set);
}

static inline void la64_stlb_refresh_set_bit(aerovm_cpu_t *ctx, uint32_t set) {
    uint32_t base = set << 3;
    uint64_t any = 0ULL;
    for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
        any |= ctx->la64.tlb[base + w].e;
    }
    if (any != 0ULL) ctx->la64.stlb_set_valid[set >> 6] |= (1ULL << (set & 63U));
    else             ctx->la64.stlb_set_valid[set >> 6] &= ~(1ULL << (set & 63U));
}

static void la64_tlb_clear_entry_slot(aerovm_cpu_t *ctx, uint32_t slot) {
    la64_tlb_entry_t *ent = &ctx->la64.tlb[slot];
    if (!ent->e) return;
    if (slot < LA64_STLB_ENTRIES) {
        if (la64_stlb_slot_is_noncanon(ctx, slot, ent) && ctx->la64.stlb_noncanon_count > 0U) {
            ctx->la64.stlb_noncanon_count--;
        }
        ent->e = 0U;
        la64_stlb_refresh_set_bit(ctx, slot >> 3);
    } else {
        ent->e = 0U;
        ctx->la64.mtlb_valid_mask &= ~(1ULL << (slot - LA64_STLB_ENTRIES));
    }
}

static void la64_tlb_install_entry(aerovm_cpu_t *ctx, uint32_t arch_idx, uint64_t vppn,
                                   uint8_t ps, uint16_t asid, uint64_t lo0, uint64_t lo1, bool e) {
    if (arch_idx >= LA64_TLB_ENTRIES) {
        arch_idx = LA64_STLB_ENTRIES + (arch_idx & (LA64_MTLB_ENTRIES - 1U));
    }
    uint32_t slot = la64_tlb_arch_to_slot(arch_idx);
    la64_tlb_entry_t *ent = &ctx->la64.tlb[slot];
    if (ent->e && slot < LA64_STLB_ENTRIES &&
        la64_stlb_slot_is_noncanon(ctx, slot, ent) && ctx->la64.stlb_noncanon_count > 0U) {
        ctx->la64.stlb_noncanon_count--;
    }
    if (ps < 12U) ps = 12U;
    if (ps > 30U) ps = 30U;
    uint64_t pair_mask = ~((1ULL << (ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
    ent->vppn = vppn & pair_mask;
    ent->lo[0] = lo0;
    ent->lo[1] = lo1;
    ent->asid = (uint16_t)(asid & 0x3FFU);
    ent->ps = ps;
    ent->g = (uint8_t)(((lo0 & LA64_TLBELO_G) != 0ULL && (lo1 & LA64_TLBELO_G) != 0ULL) ? 1U : 0U);
    ent->e = e ? 1U : 0U;
    if (slot < LA64_STLB_ENTRIES) {
        if (ent->e && la64_stlb_slot_is_noncanon(ctx, slot, ent)) {
            ctx->la64.stlb_noncanon_count++;
        }
        la64_stlb_refresh_set_bit(ctx, slot >> 3);
    } else {
        uint64_t bit = 1ULL << (slot - LA64_STLB_ENTRIES);
        if (ent->e) ctx->la64.mtlb_valid_mask |= bit;
        else        ctx->la64.mtlb_valid_mask &= ~bit;
    }
    if (RV_UNLIKELY(ent->e && ps > 14U)) {
        uint64_t canon_va = (uint64_t)(((int64_t)(ent->vppn << 16)) >> 16);
        uint32_t span_ps = (uint32_t)ps + 1U;
        if (span_ps > 31U) span_ps = 31U;
        uint64_t smask = ~((1ULL << (span_ps - 12U)) - 1ULL);
        uint64_t sbase = (canon_va >> 12) & smask;
        rv64_ctx_record_superpage_mask(ctx, sbase, smask);
        if (!ent->g) {
            uint32_t a = (uint32_t)(ent->asid & 0x3FFU);
            ctx->tlb_super_asid_bits[a >> 3] |= (uint8_t)(1U << (a & 7U));
        }
        rv64_jit_record_superpage_mask(ctx, sbase, smask);
    }
}

static inline void la64_record_huge_mapping(aerovm_cpu_t *ctx, uint64_t va, uint32_t ps,
                                            uint16_t asid, bool is_global) {
    if (ps <= 14U) return;
    if (ps > 31U) ps = 31U;
    uint64_t canon_va = (uint64_t)(((int64_t)(va << 16)) >> 16);
    uint64_t smask = ~((1ULL << (ps - 12U)) - 1ULL);
    uint64_t sbase = (canon_va >> 12) & smask;
    rv64_ctx_record_superpage_mask(ctx, sbase, smask);
    if (!is_global) {
        uint32_t a = (uint32_t)(asid & 0x3FFU);
        ctx->tlb_super_asid_bits[a >> 3] |= (uint8_t)(1U << (a & 7U));
    }
    rv64_jit_record_superpage_mask(ctx, sbase, smask);
}

static inline uint32_t la64_tlb_choose_fill_arch_idx(aerovm_cpu_t *ctx, uint64_t vppn, uint8_t ps) {
    uint8_t stlb_ps = la64_eff_stlb_ps(ctx);
    uint32_t cur = ctx->la64.tlb_fill_cursor++;
    if (RV_LIKELY(ps == stlb_ps)) {
        uint32_t set = (uint32_t)((vppn >> (stlb_ps + 1U)) & (LA64_STLB_SETS - 1U));
        uint32_t way = cur & (LA64_STLB_WAYS - 1U);
        return (way << 8) | set;
    }
    return LA64_STLB_ENTRIES + (cur & (LA64_MTLB_ENTRIES - 1U));
}

/* Returns internal storage `slot` (0..2111), or -1 on miss. */
static int la64_tlb_lookup_slot(const aerovm_cpu_t *ctx, uint64_t va, uint16_t asid) {
    uint64_t va48 = va & LA64_PHYS_MASK;
    uint8_t stlb_ps = la64_eff_stlb_ps(ctx);
    uint32_t set = (uint32_t)((va48 >> (stlb_ps + 1U)) & (LA64_STLB_SETS - 1U));

    /* 1. O(1) 8-way set-associative STLB probe */
    if (((ctx->la64.stlb_set_valid[set >> 6] >> (set & 63U)) & 1ULL) != 0ULL) {
        uint64_t stlb_pair_mask = ~((1ULL << (stlb_ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
        uint64_t want_vppn = va48 & stlb_pair_mask;
        uint32_t base = set << 3;
        for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
            const la64_tlb_entry_t *ent = &ctx->la64.tlb[base + w];
            if (!ent->e) continue;
            if (!ent->g && ent->asid != asid) continue;
            if (RV_LIKELY(ent->ps == stlb_ps)) {
                if (ent->vppn == want_vppn) return (int)(base + w);
            } else {
                uint64_t pm = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
                if ((va48 & pm) == ent->vppn) return (int)(base + w);
            }
        }
    }

    /* 2. Fast bitmask-driven 64-entry fully-associative MTLB probe */
    uint64_t mm = ctx->la64.mtlb_valid_mask;
    while (mm != 0ULL) {
        uint32_t k = (uint32_t)__builtin_ctzll(mm);
        mm &= mm - 1ULL;
        uint32_t slot = LA64_STLB_ENTRIES + k;
        const la64_tlb_entry_t *ent = &ctx->la64.tlb[slot];
        if (!ent->e) continue;
        if (!ent->g && ent->asid != asid) continue;
        uint64_t pair_mask = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
        if ((va48 & pair_mask) == ent->vppn) return (int)slot;
    }

    /* 3. Rare fallback only if guest explicitly placed a non-canonical entry in STLB via TLBWR */
    if (RV_UNLIKELY(ctx->la64.stlb_noncanon_count != 0U)) {
        for (uint32_t word = 0U; word < 4U; ++word) {
            uint64_t sm = ctx->la64.stlb_set_valid[word];
            while (sm != 0ULL) {
                uint32_t b = (uint32_t)__builtin_ctzll(sm);
                sm &= sm - 1ULL;
                uint32_t s = (word << 6) | b;
                if (s == set) continue;
                uint32_t base = s << 3;
                for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                    const la64_tlb_entry_t *ent = &ctx->la64.tlb[base + w];
                    if (!ent->e || (!ent->g && ent->asid != asid)) continue;
                    uint64_t pm = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
                    if ((va48 & pm) == ent->vppn) return (int)(base + w);
                }
            }
        }
    }
    return -1;
}

/* Walk PWCL/PWCH-configured multi-level page tables starting at PGDL/PGDH.
 * Defaults cleanly to 3-level 4 KiB (39-bit: Dir2[38:30] -> Dir1[29:21] -> PT[20:12])
 * when PWCL == 0 so bare-metal tests & standard Linux tables both work out of the box. */
static bool la64_walk_page_table(aerovm_cpu_t *ctx, uint64_t va, uint32_t cur_plv, int acc,
                                 uint64_t *out_pa, uint64_t *out_cause) {
    uint64_t pgd_base = ((va >> 63) != 0ULL) ? ctx->la64.pgdh : ctx->la64.pgdl;
    pgd_base &= ~0xFFFULL;
    if (pgd_base == 0ULL) {
        *out_cause = (acc == RV_ACC_FETCH) ? LA64_EXCCODE_PIF
                   : (acc == RV_ACC_LOAD)  ? LA64_EXCCODE_PIL
                                           : LA64_EXCCODE_PIS;
        return false;
    }

    uint64_t pwcl = ctx->la64.pwcl;
    uint64_t pwch = ctx->la64.pwch;
    uint32_t ptbase  = (uint32_t)(pwcl & 0x1FU);
    uint32_t ptwidth = (uint32_t)((pwcl >> 5) & 0x1FU);
    uint32_t d_base[4], d_width[4];
    d_base[0]  = (uint32_t)((pwcl >> 10) & 0x1FU);
    d_width[0] = (uint32_t)((pwcl >> 15) & 0x1FU);
    d_base[1]  = (uint32_t)((pwcl >> 20) & 0x1FU);
    d_width[1] = (uint32_t)((pwcl >> 25) & 0x1FU);
    d_base[2]  = (uint32_t)(pwch & 0x3FU);
    d_width[2] = (uint32_t)((pwch >> 6) & 0x3FU);
    d_base[3]  = (uint32_t)((pwch >> 12) & 0x3FU);
    d_width[3] = (uint32_t)((pwch >> 18) & 0x3FU);
    uint32_t pte_shift = 3U + (uint32_t)((pwcl >> 30) & 3U);
    if (pte_shift > 5U) pte_shift = 3U;

    if (ptwidth == 0U) {
        /* Default 3-level 4 KiB layout */
        ptbase = 12U; ptwidth = 9U;
        d_base[0] = 21U; d_width[0] = 9U;
        d_base[1] = 30U; d_width[1] = 9U;
        d_base[2] = 0U;  d_width[2] = 0U;
        d_base[3] = 0U;  d_width[3] = 0U;
        pte_shift = 3U;
    }

    uint64_t table = pgd_base;
    for (int lvl = 3; lvl >= 0; --lvl) {
        if (d_width[lvl] == 0U || d_base[lvl] >= 64U) continue;
        uint64_t mask = (1ULL << d_width[lvl]) - 1ULL;
        uint64_t idx = (va >> d_base[lvl]) & mask;
        uint64_t entry = 0ULL;
        if (!la64_read_phys_u64(ctx, table + (idx << pte_shift), &entry) || entry == 0ULL) {
            *out_cause = (acc == RV_ACC_FETCH) ? LA64_EXCCODE_PIF
                       : (acc == RV_ACC_LOAD)  ? LA64_EXCCODE_PIL
                                               : LA64_EXCCODE_PIS;
            return false;
        }
        /* Check Directory Huge-Page Leaf (bit 6 = HUGE) */
        if ((entry & LA64_TLBELO_HUGE) != 0ULL) {
            uint64_t lo = entry & ~LA64_TLBELO_HGLOBAL;
            bool is_global = (entry & LA64_TLBELO_HGLOBAL) != 0ULL;
            if (is_global) lo |= LA64_TLBELO_G;
            else lo &= ~LA64_TLBELO_G;
            if (!la64_check_tlbelo_perms(lo, cur_plv, acc, out_cause)) {
                return false;
            }
            if (RV_UNLIKELY(acc == RV_ACC_FETCH && (va >> 63) != 0ULL && !is_global &&
                            ctx->la64.has_nonglobal_high_tlb == 0U)) {
                ctx->la64.has_nonglobal_high_tlb = 1U;
                rv64_jit_on_satp_change(ctx);
            }
            uint32_t ps = d_base[lvl];
            la64_record_huge_mapping(ctx, va, ps, (uint16_t)(ctx->la64.asid & 0x3FFU), is_global);
            uint64_t page_off_mask = (1ULL << ps) - 1ULL;
            uint64_t pa_base = (lo & LA64_TLBELO_PPN_MASK) & ~page_off_mask;
            *out_pa = pa_base | (va & page_off_mask);
            return true;
        }
        table = entry & LA64_PHYS_MASK & ~0xFFFULL;
    }

    uint64_t pt_mask = (1ULL << ptwidth) - 1ULL;
    uint64_t pt_idx = (va >> ptbase) & pt_mask;
    uint64_t pte0 = 0ULL, pte1 = 0ULL;
    uint64_t pair_idx = pt_idx & ~1ULL;
    if (!la64_read_phys_u64(ctx, table + (pair_idx << pte_shift), &pte0) ||
        !la64_read_phys_u64(ctx, table + ((pair_idx + 1ULL) << pte_shift), &pte1)) {
        *out_cause = (acc == RV_ACC_FETCH) ? LA64_EXCCODE_PIF
                   : (acc == RV_ACC_LOAD)  ? LA64_EXCCODE_PIL
                                           : LA64_EXCCODE_PIS;
        return false;
    }

    uint64_t lo = ((pt_idx & 1ULL) != 0ULL) ? pte1 : pte0;
    if (!la64_check_tlbelo_perms(lo, cur_plv, acc, out_cause)) {
        return false;
    }
    if (RV_UNLIKELY(acc == RV_ACC_FETCH && (va >> 63) != 0ULL &&
                    (lo & LA64_TLBELO_G) == 0ULL &&
                    ctx->la64.has_nonglobal_high_tlb == 0U)) {
        ctx->la64.has_nonglobal_high_tlb = 1U;
        rv64_jit_on_satp_change(ctx);
    }

    /* Install validated pair into architectural STLB/MTLB (updating existing slot in-place if present) */
    uint16_t cur_asid = (uint16_t)(ctx->la64.asid & 0x3FFU);
    int exist_slot = la64_tlb_lookup_slot(ctx, va, cur_asid);
    uint32_t fill_idx = (exist_slot >= 0)
        ? la64_tlb_slot_to_arch((uint32_t)exist_slot)
        : la64_tlb_choose_fill_arch_idx(ctx, va, (uint8_t)ptbase);
    la64_tlb_install_entry(ctx, fill_idx, va, (uint8_t)ptbase, cur_asid, pte0, pte1, true);
    uint64_t page_off_mask = (1ULL << ptbase) - 1ULL;
    uint64_t pa_base = (lo & LA64_TLBELO_PPN_MASK) & ~page_off_mask;
    *out_pa = pa_base | (va & page_off_mask);
    return true;
}

static bool aerovm_la64_mmu_translate(aerovm_cpu_t *ctx, uint64_t va, int acc,
                                      uint64_t *out_pa, uint8_t **out_host_page,
                                      uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t cur_plv = la64_cur_plv(ctx);

    /* 1. Direct Physical Addressing Mode (CRMD.DA = 1, CRMD.PG = 0) */
    if (!la64_is_paged(ctx)) {
        uint64_t pa = va & LA64_PHYS_MASK;
        *out_pa = pa;
        if (out_host_page != NULL) {
            *out_host_page = mmu_resolve_host_page(ctx, pa & ~0xFFFULL, acc == RV_ACC_STORE);
        }
        return true;
    }

    /* 2. Direct Mapping Windows DMW0..DMW3 (checked ahead of TLB & page tables) */
    uint64_t vseg = va >> 60;
    for (int w = 0; w < 4; ++w) {
        uint64_t dmw = ctx->la64.dmw[w];
        if (((dmw >> cur_plv) & 1ULL) != 0ULL && (dmw >> 60) == vseg) {
            uint64_t pa = va & LA64_PHYS_MASK;
            *out_pa = pa;
            if (out_host_page != NULL) {
                *out_host_page = mmu_resolve_host_page(ctx, pa & ~0xFFFULL, acc == RV_ACC_STORE);
            }
            return true;
        }
    }

    /* 3. PLV3 user-mode high-half access check & canonical 48-bit sign-extension check */
    if (cur_plv == LA64_PLV3 && (va & (1ULL << 63)) != 0ULL) {
        *trap_cause = (acc == RV_ACC_FETCH) ? LA64_CAUSE_ADEF : LA64_CAUSE_ADEM;
        *trap_tval = va;
        return false;
    }
    uint64_t canon_va = (uint64_t)(((int64_t)(va << 16)) >> 16);
    if (RV_UNLIKELY(canon_va != va)) {
        *trap_cause = (acc == RV_ACC_FETCH) ? LA64_CAUSE_ADEF : LA64_CAUSE_ADEM;
        *trap_tval = va;
        return false;
    }

    /* 4. Probe 2048-entry STLB + 64-entry MTLB */
    uint16_t cur_asid = (uint16_t)(ctx->la64.asid & 0x3FFU);
    int hit_slot = la64_tlb_lookup_slot(ctx, va, cur_asid);
    if (hit_slot >= 0) {
        const la64_tlb_entry_t *ent = &ctx->la64.tlb[hit_slot];
        uint32_t odd = (uint32_t)((va >> ent->ps) & 1ULL);
        uint64_t lo = ent->lo[odd];
        /* Under HPTW (CSR.PWCH.HPTW_En), an unpopulated sibling half (V==0) triggers HPTW re-walk
         * because Linux handle_tlb_{load,store}_ptw updates RAM PTEs without issuing INVTLB. */
        if (!((ctx->la64.pwch & LA64_PWCH_HPTW_EN) != 0ULL && (lo & LA64_TLBELO_V) == 0ULL)) {
            uint64_t ec = 0ULL;
            if (!la64_check_tlbelo_perms(lo, cur_plv, acc, &ec)) {
                *trap_cause = ec;
                *trap_tval = va;
                return false;
            }
            if (RV_UNLIKELY(acc == RV_ACC_FETCH && (va >> 63) != 0ULL && !ent->g &&
                            ((lo & LA64_TLBELO_G) == 0ULL || (ctx->la64.pwch & LA64_PWCH_HPTW_EN) == 0ULL) &&
                            ctx->la64.has_nonglobal_high_tlb == 0U)) {
                ctx->la64.has_nonglobal_high_tlb = 1U;
                rv64_jit_on_satp_change(ctx);
            }
            uint64_t page_off_mask = (1ULL << ent->ps) - 1ULL;
            uint64_t pa = ((lo & LA64_TLBELO_PPN_MASK) & ~page_off_mask) | (va & page_off_mask);
            *out_pa = pa;
            if (out_host_page != NULL) {
                *out_host_page = mmu_resolve_host_page(ctx, pa & ~0xFFFULL, acc == RV_ACC_STORE);
            }
            return true;
        }
    }

    /* 5. Software TLB Refill Exception when TLBRENTRY != 0 and HPTW_En == 0 */
    if (ctx->la64.tlbrentry != 0ULL && (ctx->la64.pwch & LA64_PWCH_HPTW_EN) == 0ULL) {
        *trap_cause = LA64_EXCCODE_TLBR;
        *trap_tval = va;
        return false;
    }

    /* 6. Hardware Multi-Level Page Table Walk (PWCL/PWCH + PGDL/PGDH) */
    uint64_t pa = 0ULL;
    uint64_t ec = 0ULL;
    if (!la64_walk_page_table(ctx, va, cur_plv, acc, &pa, &ec)) {
        *trap_cause = ec;
        *trap_tval = va;
        return false;
    }
    *out_pa = pa;
    if (out_host_page != NULL) {
        *out_host_page = mmu_resolve_host_page(ctx, pa & ~0xFFFULL, acc == RV_ACC_STORE);
    }
    return true;
}

/* SoftMMU Refill Bridge for LoongArch64 (Read & Write) */
static uint8_t *aerovm_la64_softmmu_fill_r(aerovm_cpu_t *ctx, uint64_t va, uint64_t expected_tag) {
    ctx->softmmu_fault_pending = 0U;
    uint64_t va_page = va & ~0xFFFULL;
    if (RV_UNLIKELY(va_page != expected_tag || !ctx->softmmu_initialized)) {
        return NULL;
    }
    uint64_t pa = 0ULL, tc = 0ULL, tv = 0ULL;
    uint8_t *hp = NULL;
    if (RV_UNLIKELY(!aerovm_la64_mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv))) {
        ctx->softmmu_fault_pending = 1U;
        ctx->softmmu_fault_cause = tc;
        ctx->softmmu_fault_tval = tv;
        return NULL;
    }
    uint64_t pa_page = pa & ~0xFFFULL;
    uint32_t c = ctx->softmmu_ctx_cur;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    int bank = la64_softmmu_bank(ctx);
    if (RV_UNLIKELY(!softmmu_ensure_bank_allocated(sc, bank))) return NULL;
    uint32_t idx = (uint32_t)((va_page >> 12) & RV_SOFTMMU_MASK);
    aerovm_vm_core_t *m = ctx->machine;

    if (hp == NULL) {
        uint64_t ram_off = 0ULL;
        if (ram_gpa_to_offset_m(m, pa_page, 4096ULL, &ram_off)) {
            uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
            uint8_t *backing = (m->num_harts > 1U)
                ? ram_get_or_alloc_page_m(m, ctx, page_idx)
                : __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
            if (backing != NULL) {
                hp = backing + (ram_off & 0xF000ULL);
            } else {
                hp = (uint8_t *)(uintptr_t)k_zero_page_4k;
                sc->r_has_zero[bank] = 1U;
            }
        } else {
            uint64_t vram_off = 0ULL;
            if (vram_resolve_offset(ctx, pa_page, 4096ULL, &vram_off)) {
                hp = ((uint8_t *)m->vram_pixels) + vram_off;
            } else {
                const uint8_t *pf_hp = pflash_resolve_read_page(ctx, pa_page);
                if (pf_hp != NULL) {
                    hp = (uint8_t *)(uintptr_t)pf_hp;
                } else {
                    hp = aux_mem_resolve_page_m(m, pa_page, false);
                    if (hp == NULL) return NULL;
                }
            }
        }
    }

    intptr_t addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    sc->r_pa[bank][idx] = pa_page;
    sc->r[bank][idx].addend = addend;
    __atomic_store_n(&sc->r[bank][idx].tag, va_page, __ATOMIC_RELEASE);
    __atomic_store_n(&sc->r_dirty[bank], sc->r_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);

    /* 64 KiB host-slot prefill (16 x 4 KiB) for direct physical (DA=1) & DMW0..DMW3 windows */
    if (m->ram_size >= (1ULL << 16) && (m->ram_base & 0xFFFFULL) == 0ULL &&
        ram_in_bounds_m(m, pa_page, 4096ULL)) {
        bool is_direct = !la64_is_paged(ctx);
        if (!is_direct) {
            uint32_t cur_plv = la64_cur_plv(ctx);
            uint64_t vseg = va >> 60;
            for (int w = 0; w < 4; ++w) {
                uint64_t dmw = ctx->la64.dmw[w];
                if (((dmw >> cur_plv) & 1ULL) != 0ULL && (dmw >> 60) == vseg) {
                    is_direct = true;
                    break;
                }
            }
        }
        if (is_direct) {
            uint64_t pa_slot = pa_page & ~0xFFFFULL;
            uint64_t ram_off_slot = 0ULL;
            if (ram_gpa_to_offset_m(m, pa_slot, 1ULL << 16, &ram_off_slot)) {
                uint32_t slot_idx = (uint32_t)(ram_off_slot >> RV_RAM_PAGE_SHIFT);
                if (slot_idx < m->page_count) {
                    uint8_t *backing = __atomic_load_n(&m->pages[slot_idx], __ATOMIC_ACQUIRE);
                    uint64_t va_slot = va_page & ~0xFFFFULL;
                    if (backing != NULL && (intptr_t)((uintptr_t)backing - (uintptr_t)va_slot) == addend) {
                        uint64_t dirty = sc->r_dirty[bank];
                        for (uint32_t i = 0U; i < 16U; ++i) {
                            uint64_t vs = va_slot + ((uint64_t)i << 12);
                            uint64_t ps = pa_slot + ((uint64_t)i << 12);
                            uint32_t idx_i = (uint32_t)((vs >> 12) & RV_SOFTMMU_MASK);
                            sc->r_pa[bank][idx_i] = ps;
                            sc->r[bank][idx_i].addend = addend;
                            __atomic_store_n(&sc->r[bank][idx_i].tag, vs, __ATOMIC_RELEASE);
                            dirty |= (1ULL << (idx_i >> 6));
                        }
                        __atomic_store_n(&sc->r_dirty[bank], dirty, __ATOMIC_RELEASE);
                    }
                }
            }
        }
    }
    return hp + (va & 0xFFFULL);
}

static uint8_t *aerovm_la64_softmmu_fill_w(aerovm_cpu_t *ctx, uint64_t va, uint64_t expected_tag_and_flags) {
    ctx->softmmu_fault_pending = 0U;
    bool is_sc = (expected_tag_and_flags & 1ULL) != 0ULL;
    uint64_t expected_tag = expected_tag_and_flags & ~1ULL;
    uint64_t va_page = va & ~0xFFFULL;
    if (RV_UNLIKELY(va_page != expected_tag || !ctx->softmmu_initialized)) {
        return NULL;
    }
    aerovm_vm_core_t *m = ctx->machine;
    uint32_t c = ctx->softmmu_ctx_cur;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    int bank = la64_softmmu_bank(ctx);
    if (RV_UNLIKELY(!softmmu_ensure_bank_allocated(sc, bank))) return NULL;
    uint32_t idx = (uint32_t)((va_page >> 12) & RV_SOFTMMU_MASK);
    if (RV_UNLIKELY(!is_sc && m->num_harts == 1U && ctx->res_valid != 0)) {
        if (__atomic_load_n(&sc->w[bank][idx].tag, __ATOMIC_ACQUIRE) == va_page &&
            sc->w_pa[bank][idx] != (ctx->res_addr & ~0xFFFULL)) {
            return (uint8_t *)((uintptr_t)va + sc->w[bank][idx].addend);
        }
    }

    uint64_t pa = 0ULL, tc = 0ULL, tv = 0ULL;
    uint8_t *hp = NULL;
    if (RV_UNLIKELY(!aerovm_la64_mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, &tc, &tv))) {
        ctx->softmmu_fault_pending = 1U;
        ctx->softmmu_fault_cause = tc;
        ctx->softmmu_fault_tval = tv;
        return NULL;
    }
    uint64_t pa_page = pa & ~0xFFFULL;
    if (RV_UNLIKELY(!is_sc && m->num_harts == 1U && ctx->res_valid != 0 &&
                    pa_page == (ctx->res_addr & ~0xFFFULL))) {
        return NULL;
    }
    uint64_t ram_off = 0ULL;
    if (!ram_gpa_to_offset_m(m, pa_page, 4096ULL, &ram_off)) {
        if (!is_sc) {
            uint8_t *aux_hp = aux_mem_resolve_page_m(m, pa_page, true);
            if (aux_hp != NULL) return aux_hp + (va & 0xFFFULL);
        }
        return NULL;
    }
    uint32_t page4k = (uint32_t)(ram_off >> 12);
    bool slow_pg = (m->smc_code_page_4k != NULL && page4k < m->smc_code_page_4k_len &&
                    __atomic_load_n(&m->smc_code_page_4k[page4k], __ATOMIC_ACQUIRE) != 0ULL) ||
                   (!is_sc && m->num_harts > 1U && m->smp_res_page_4k != NULL &&
                    page4k < m->smc_code_page_4k_len &&
                    __atomic_load_n(&m->smp_res_page_4k[page4k], __ATOMIC_ACQUIRE) != 0ULL);
    if (RV_UNLIKELY(slow_pg)) {
        __atomic_store_n(&sc->w_pa[bank][idx], pa_page, __ATOMIC_RELEASE);
        __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);
        __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_RELEASE);
        return NULL;
    }
    if (hp == NULL) {
        uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
        uint8_t *backing = ram_get_or_alloc_page_m(m, ctx, page_idx);
        if (backing == NULL) return NULL;
        hp = backing + (ram_off & 0xF000ULL);
    }

    if (m->num_harts > 1U) {
        rv64_smp_record_w_slot(m, page4k, idx);
    }
    intptr_t addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    __atomic_store_n(&sc->w_pa[bank][idx], pa_page, __ATOMIC_SEQ_CST);
    sc->w[bank][idx].addend = addend;
    __atomic_fetch_or(&sc->w_pa_chunk[bank][RV_PA_CHUNK_HASH(pa_page)], 1ULL << (idx >> 6), __ATOMIC_SEQ_CST);
    __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_SEQ_CST);
    __atomic_store_n(&sc->w[bank][idx].tag, va_page, __ATOMIC_SEQ_CST);
    if (m->num_harts > 1U && page4k < m->smc_code_page_4k_len) {
        bool slow_after = (m->smc_code_page_4k != NULL &&
                           __atomic_load_n(&m->smc_code_page_4k[page4k], __ATOMIC_SEQ_CST) != 0ULL) ||
                          (!is_sc && m->smp_res_page_4k != NULL &&
                           __atomic_load_n(&m->smp_res_page_4k[page4k], __ATOMIC_SEQ_CST) != 0ULL);
        if (RV_UNLIKELY(slow_after)) {
            __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_SEQ_CST);
            return NULL;
        }
    }

    if (!is_sc && (m->num_harts > 1U || ctx->res_valid == 0) &&
        m->ram_size >= (1ULL << 16) && (m->ram_base & 0xFFFFULL) == 0ULL) {
        bool is_direct = !la64_is_paged(ctx);
        if (!is_direct) {
            uint32_t cur_plv = la64_cur_plv(ctx);
            uint64_t vseg = va >> 60;
            for (int w = 0; w < 4; ++w) {
                uint64_t dmw = ctx->la64.dmw[w];
                if (((dmw >> cur_plv) & 1ULL) != 0ULL && (dmw >> 60) == vseg) {
                    is_direct = true;
                    break;
                }
            }
        }
        if (is_direct) {
            uint64_t pa_slot = pa_page & ~0xFFFFULL;
            uint64_t ram_off_slot = 0ULL;
            if (ram_gpa_to_offset_m(m, pa_slot, 1ULL << 16, &ram_off_slot)) {
                uint32_t slot_idx = (uint32_t)(ram_off_slot >> RV_RAM_PAGE_SHIFT);
                if (slot_idx < m->page_count) {
                    uint8_t *backing = __atomic_load_n(&m->pages[slot_idx], __ATOMIC_ACQUIRE);
                    uint64_t va_slot = va_page & ~0xFFFFULL;
                    if (backing != NULL && (intptr_t)((uintptr_t)backing - (uintptr_t)va_slot) == addend) {
                        uint64_t *smc = m->smc_code_page_4k;
                        uint64_t *res_map = m->smp_res_page_4k;
                        uint32_t smc_len = m->smc_code_page_4k_len;
                        uint64_t dirty = sc->w_dirty[bank];
                        uint32_t base_pa4k = (uint32_t)(ram_off_slot >> 12);
                        if (m->num_harts == 1U) {
                            for (uint32_t i = 0U; i < 16U; ++i) {
                                uint64_t vs = va_slot + ((uint64_t)i << 12);
                                uint64_t ps = pa_slot + ((uint64_t)i << 12);
                                uint32_t idx_i = (uint32_t)((vs >> 12) & RV_SOFTMMU_MASK);
                                uint32_t pa4k = base_pa4k + i;
                                bool code = (smc != NULL && pa4k < smc_len &&
                                             __atomic_load_n(&smc[pa4k], __ATOMIC_ACQUIRE) != 0ULL);
                                sc->w_pa[bank][idx_i] = ps;
                                sc->w[bank][idx_i].addend = code ? 0 : addend;
                                if (!code) sc->w_pa_chunk[bank][RV_PA_CHUNK_HASH(ps)] |= (1ULL << (idx_i >> 6));
                                __atomic_store_n(&sc->w[bank][idx_i].tag,
                                                 code ? (vs | RV_SOFTMMU_SLOW_BIT) : vs, __ATOMIC_RELEASE);
                                dirty |= 1ULL << (idx_i >> 6);
                            }
                            __atomic_store_n(&sc->w_dirty[bank], dirty, __ATOMIC_RELEASE);
                        } else {
                            for (uint32_t i = 0U; i < 16U; ++i) {
                                uint64_t vs = va_slot + ((uint64_t)i << 12);
                                uint64_t ps = pa_slot + ((uint64_t)i << 12);
                                uint32_t idx_i = (uint32_t)((vs >> 12) & RV_SOFTMMU_MASK);
                                uint32_t pa4k = base_pa4k + i;
                                bool slow_i = (smc != NULL && pa4k < smc_len &&
                                               __atomic_load_n(&smc[pa4k], __ATOMIC_ACQUIRE) != 0ULL) ||
                                              (res_map != NULL && pa4k < smc_len &&
                                               __atomic_load_n(&res_map[pa4k], __ATOMIC_ACQUIRE) != 0ULL);
                                if (!slow_i) {
                                    rv64_smp_record_w_slot(m, pa4k, idx_i);
                                }
                                __atomic_store_n(&sc->w_pa[bank][idx_i], ps, __ATOMIC_SEQ_CST);
                                sc->w[bank][idx_i].addend = slow_i ? 0 : addend;
                                dirty |= 1ULL << (idx_i >> 6);
                                if (!slow_i) __atomic_fetch_or(&sc->w_pa_chunk[bank][RV_PA_CHUNK_HASH(ps)], 1ULL << (idx_i >> 6), __ATOMIC_SEQ_CST);
                                __atomic_store_n(&sc->w_dirty[bank], dirty, __ATOMIC_SEQ_CST);
                                __atomic_store_n(&sc->w[bank][idx_i].tag,
                                                 slow_i ? (vs | RV_SOFTMMU_SLOW_BIT) : vs, __ATOMIC_SEQ_CST);
                                if (!slow_i && pa4k < smc_len) {
                                    if ((smc != NULL && __atomic_load_n(&smc[pa4k], __ATOMIC_SEQ_CST) != 0ULL) ||
                                        (res_map != NULL && __atomic_load_n(&res_map[pa4k], __ATOMIC_SEQ_CST) != 0ULL)) {
                                        sc->w[bank][idx_i].addend = 0;
                                        __atomic_store_n(&sc->w[bank][idx_i].tag, vs | RV_SOFTMMU_SLOW_BIT, __ATOMIC_SEQ_CST);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    return hp + (va & 0xFFFULL);
}

#endif /* AEROVM_LA64_MMU_H */

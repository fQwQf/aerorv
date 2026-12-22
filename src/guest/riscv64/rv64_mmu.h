#ifndef AEROVM_CORE_MMU_H
#define AEROVM_CORE_MMU_H

/* ============================================================================
 * Sv39 MMU & 1024-Entry Direct-Mapped TLB (Exact Mmu.java Parity)
 * ========================================================================== */

enum {
    RV_ACC_FETCH = 0,
    RV_ACC_LOAD  = 1,
    RV_ACC_STORE = 2
};

RV_INLINE uint64_t mmu_page_fault_cause(int acc) {
    if (acc == RV_ACC_FETCH) return RV_CAUSE_INSN_PAGE_FAULT;
    if (acc == RV_ACC_LOAD)  return RV_CAUSE_LOAD_PAGE_FAULT;
    return RV_CAUSE_STORE_PAGE_FAULT;
}

RV_INLINE uint64_t mmu_access_fault_cause(int acc) {
    if (acc == RV_ACC_FETCH) return RV_CAUSE_INSN_ACCESS_FAULT;
    if (acc == RV_ACC_LOAD)  return RV_CAUSE_LOAD_ACCESS_FAULT;
    return RV_CAUSE_STORE_ACCESS_FAULT;
}

RV_INLINE bool mmu_check_perms(uint8_t flags, int acc, int eff_priv, uint64_t mstatus) {
    bool is_user = (flags & RV_PTE_U) != 0;
    if (eff_priv == RV_PRIV_U) {
        if (!is_user) {
            return false;
        }
    } else {
        if (is_user) {
            if (acc == RV_ACC_FETCH) {
                return false;
            }
            if ((mstatus & RV_MSTATUS_SUM) == 0ULL) {
                return false;
            }
        }
    }

    if ((flags & RV_PTE_A) == 0) {
        return false;
    }

    if (acc == RV_ACC_FETCH) {
        return (flags & RV_PTE_X) != 0;
    }
    if (acc == RV_ACC_LOAD) {
        return (flags & RV_PTE_R) != 0 ||
               ((mstatus & RV_MSTATUS_MXR) != 0ULL && (flags & RV_PTE_X) != 0);
    }
    return (flags & RV_PTE_W) != 0 && (flags & RV_PTE_D) != 0;
}

static inline void rv64_ctx_record_superpage_mask(aerovm_cpu_t *ctx, uint64_t sbase, uint64_t smask) {
    uint32_t scnt = ctx->tlb_super_cnt;
    if (scnt > RV_TLB_MAX_SUPER) {
        return;
    }
    bool is_2m = (smask == RV_SUPER_2M_MASK);
    uint32_t bidx = 0U;
    uint64_t bbit = 0ULL;
    if (is_2m) {
        bidx = rv64_super_2m_bloom_idx(sbase);
        bbit = 1ULL << (bidx & 63U);
        if ((ctx->tlb_super_bloom[bidx >> 6] & bbit) != 0ULL) {
            for (uint32_t si = 0U; si < scnt; si++) {
                if (ctx->tlb_super_base[si] == sbase && ctx->tlb_super_mask[si] == smask) {
                    return;
                }
            }
        }
    } else {
        for (uint32_t si = 0U; si < scnt; si++) {
            if (ctx->tlb_super_base[si] == sbase && ctx->tlb_super_mask[si] == smask) {
                return;
            }
        }
    }
    if (scnt < RV_TLB_MAX_SUPER) {
        ctx->tlb_super_base[scnt] = sbase;
        ctx->tlb_super_mask[scnt] = smask;
        ctx->tlb_super_cnt = scnt + 1U;
        if (is_2m) {
            ctx->tlb_super_bloom[bidx >> 6] |= bbit;
        } else {
            ctx->tlb_has_non_2m_super = 1U;
        }
    } else {
        ctx->tlb_super_cnt = RV_TLB_MAX_SUPER + 1U;
    }
}

RV_INLINE uint8_t *mmu_resolve_host_page(aerovm_cpu_t *ctx, uint64_t pa_page_base, bool alloc_on_write) {
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t ram_off = 0ULL;
    if (ram_gpa_to_offset_m(m, pa_page_base, 4096ULL, &ram_off)) {
        {
            uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
            uint8_t *backing = alloc_on_write
                ? ram_get_or_alloc_page_m(m, ctx, page_idx)
                : __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
            if (backing != NULL) {
                return backing + (ram_off & 0xF000ULL);
            }
        }
    }
    return NULL;
}

static bool mmu_hw_update_pte_ad(aerovm_cpu_t *ctx, uint64_t pte_addr, uint64_t set_bits, uint64_t *io_pte) {
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t off = 0ULL;
    if (RV_LIKELY(ram_gpa_to_offset_m(m, pte_addr, 8ULL, &off))) {
        uint32_t pidx = (uint32_t)(off >> RV_RAM_PAGE_SHIFT);
        uint32_t poff = (uint32_t)(off & RV_RAM_PAGE_MASK);
        uint8_t *pg = ram_get_or_alloc_page_m(m, ctx, pidx);
        if (pg == NULL) return false;
        uint64_t cur = read_le64(pg + poff);
        cur |= set_bits;
        write_le64(pg + poff, cur);
        *io_pte = cur;
        return true;
    }
    rv64_aux_mem_slot_t *asl = aux_mem_find_m(m, pte_addr, 8ULL);
    if (asl != NULL && !asl->read_only) {
        uint8_t *p = asl->data + (pte_addr - asl->base);
        uint64_t cur = read_le64(p) | set_bits;
        write_le64(p, cur);
        *io_pte = cur;
        return true;
    }
    return false;
}

static bool mmu_walk_paged(aerovm_cpu_t *ctx, uint64_t va, uint64_t vpn, uint32_t tlb_idx,
                           uint64_t satp, int top_level, int acc, int eff_priv, uint64_t mstatus,
                           uint64_t *out_pa, uint8_t **out_host_page,
                           uint64_t *trap_cause, uint64_t *trap_tval) {
    uint64_t table_base = (satp & RV_PPN_MASK) << 12;

    for (int level = top_level; level >= 0; level--) {
        uint64_t vpn_part = (va >> (12 + level * 9)) & 0x1FFULL;
        uint64_t pte_addr = table_base + (vpn_part << 3);

        uint64_t pte = 0ULL;
        uint64_t pte_off = 0ULL;
        if (RV_LIKELY(ram_gpa_to_offset_m(ctx->machine, pte_addr, 8ULL, &pte_off))) {
            pte = ram_read_u64_off(ctx, pte_off);
        } else {
            const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(ctx->machine, pte_addr, 8ULL);
            if (asl == NULL) {
                *trap_cause = mmu_access_fault_cause(acc);
                *trap_tval = va;
                return false;
            }
            pte = read_le64(asl->data + (pte_addr - asl->base));
        }

        if ((pte & RV_PTE_RESERVED_MASK) != 0ULL) {
            *trap_cause = mmu_page_fault_cause(acc);
            *trap_tval = va;
            return false;
        }
        if ((pte & RV_PTE_V) == 0ULL || ((pte & RV_PTE_R) == 0ULL && (pte & RV_PTE_W) != 0ULL)) {
            *trap_cause = mmu_page_fault_cause(acc);
            *trap_tval = va;
            return false;
        }

        bool is_leaf = (pte & (RV_PTE_R | RV_PTE_X)) != 0ULL;
        if (!is_leaf) {
            if (level == 0 || (pte & (RV_PTE_D | RV_PTE_A | RV_PTE_U)) != 0ULL) {
                *trap_cause = mmu_page_fault_cause(acc);
                *trap_tval = va;
                return false;
            }
            table_base = ((pte >> 10) & RV_PPN_MASK) << 12;
            continue;
        }

        /* Leaf PTE */
        uint64_t ppn = (pte >> 10) & RV_PPN_MASK;
        if (level > 0) {
            uint64_t align_mask = (1ULL << (level * 9)) - 1ULL;
            if ((ppn & align_mask) != 0ULL) {
                *trap_cause = mmu_page_fault_cause(acc);
                *trap_tval = va;
                return false;
            }
        }

        uint8_t flags = (uint8_t)(pte & 0xFFULL);
        if (RV_UNLIKELY(ctx->sbi.fwft_pte_ad_hw != 0U)) {
            uint8_t hyp_flags = (uint8_t)(flags | RV_PTE_A | ((acc == RV_ACC_STORE) ? RV_PTE_D : 0U));
            if (mmu_check_perms(hyp_flags, acc, eff_priv, mstatus)) {
                uint64_t need_ad = RV_PTE_A | ((acc == RV_ACC_STORE) ? RV_PTE_D : 0ULL);
                if ((pte & need_ad) != need_ad) {
                    if (!mmu_hw_update_pte_ad(ctx, pte_addr, need_ad, &pte)) {
                        *trap_cause = mmu_access_fault_cause(acc);
                        *trap_tval = va;
                        return false;
                    }
                    flags = (uint8_t)(pte & 0xFFULL);
                }
            }
        }
        if (!mmu_check_perms(flags, acc, eff_priv, mstatus)) {
            *trap_cause = mmu_page_fault_cause(acc);
            *trap_tval = va;
            return false;
        }
        if (RV_UNLIKELY(acc == RV_ACC_FETCH && (va >> 63) != 0ULL && (flags & RV_PTE_G) == 0U)) {
            ctx->has_nonglobal_high_exec = 1U;
        }

        uint64_t resolved_ppn;
        if (level == 0) {
            resolved_ppn = ppn;
        } else {
            uint64_t low_mask = (1ULL << (level * 9)) - 1ULL;
            resolved_ppn = (ppn & ~low_mask) | (vpn & low_mask);
        }

        uint64_t pa_base = resolved_ppn << 12;
        uint8_t *host_page = mmu_resolve_host_page(ctx, pa_base, acc == RV_ACC_STORE);

        rv64_tlb_entry_t *ent = &ctx->tlb[tlb_idx];
        ent->satp = satp;
        ent->vpn = vpn;
        ent->ppn = resolved_ppn;
        ent->host_page = host_page;
        ent->ram_page_4k = (host_page != NULL) ? (uint32_t)(ram_gpa_offset_fast_m(ctx->machine, pa_base) >> 12) : 0U;
        ent->epoch = ctx->tlb_epoch;
        ent->flags = flags;
        ent->level = (uint8_t)level;
        ent->asid_gen = ctx->tlb_asid_gen[tlb_asid_index(satp)];
        if (RV_UNLIKELY(level > 0)) {
            if ((flags & RV_PTE_G) == 0U) {
                uint32_t sa = tlb_asid_index(satp);
                ctx->tlb_super_asid_bits[sa >> 3] |= (uint8_t)(1U << (sa & 7U));
            }
            uint64_t smask = ~((1ULL << (level * 9)) - 1ULL);
            uint64_t sbase = vpn & smask;
            rv64_ctx_record_superpage_mask(ctx, sbase, smask);
        }

        *out_pa = pa_base | (va & 0xFFFULL);
        if (out_host_page != NULL) {
            *out_host_page = host_page;
        }
        return true;
    }

    *trap_cause = mmu_page_fault_cause(acc);
    *trap_tval = va;
    return false;
}

static bool aerovm_la64_mmu_translate(aerovm_cpu_t *ctx, uint64_t va, int acc,
                                      uint64_t *out_pa, uint8_t **out_host_page,
                                      uint64_t *trap_cause, uint64_t *trap_tval);
static uint8_t *aerovm_la64_softmmu_fill_r(aerovm_cpu_t *ctx, uint64_t va, uint64_t expected_tag);
static uint8_t *aerovm_la64_softmmu_fill_w(aerovm_cpu_t *ctx, uint64_t va, uint64_t expected_tag_and_flags);
static int aerovm_la64_handle_trap(aerovm_cpu_t *ctx, uint64_t packed_cause, uint64_t tval);

RV_INLINE bool mmu_translate(aerovm_cpu_t *ctx, uint64_t va, int acc,
                             uint64_t *out_pa, uint8_t **out_host_page,
                             uint64_t *trap_cause, uint64_t *trap_tval) {
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        return aerovm_la64_mmu_translate(ctx, va, acc, out_pa, out_host_page, trap_cause, trap_tval);
    }
    int eff_priv = ctx->privilege;
    uint64_t mstatus = ctx->mstatus;
    if (eff_priv == RV_PRIV_M && acc != RV_ACC_FETCH && (mstatus & RV_MSTATUS_MPRV) != 0ULL) {
        eff_priv = (int)((mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
    }
    if (eff_priv == RV_PRIV_M) {
        *out_pa = va;
        if (out_host_page != NULL) {
            *out_host_page = NULL;
        }
        return true;
    }

    uint64_t satp = ctx->satp;
    uint32_t mode = (uint32_t)((satp >> 60) & 0xFULL);
    if (mode == RV_SATP_MODE_BARE) {
        *out_pa = va;
        if (out_host_page != NULL) {
            *out_host_page = NULL;
        }
        return true;
    }
    int top_level;
    uint32_t sign_shift;
    if (RV_LIKELY(mode == RV_SATP_MODE_SV39)) {
        top_level = 2;
        sign_shift = 64U - 39U;
    } else if (mode == RV_SATP_MODE_SV48 && (ctx->isa.mmu_modes & AEROVM_MMU_SV48) != 0U) {
        top_level = 3;
        sign_shift = 64U - 48U;
    } else if (mode == RV_SATP_MODE_SV57 && (ctx->isa.mmu_modes & AEROVM_MMU_SV57) != 0U) {
        top_level = 4;
        sign_shift = 64U - 57U;
    } else {
        *trap_cause = mmu_page_fault_cause(acc);
        *trap_tval = va;
        return false;
    }

    /* Canonical Sv39/Sv48/Sv57 VA sign-extension check */
    uint64_t canon_va = (uint64_t)(((int64_t)(va << sign_shift)) >> sign_shift);
    if (RV_UNLIKELY(canon_va != va)) {
        *trap_cause = mmu_page_fault_cause(acc);
        *trap_tval = va;
        return false;
    }

    uint64_t vpn = va >> 12;
    uint32_t idx = (uint32_t)(vpn & RV_TLB_MASK);
    rv64_tlb_entry_t *ent = &ctx->tlb[idx];
    if (RV_LIKELY(tlb_entry_current(ctx, ent, vpn, satp))) {
        if (RV_LIKELY(mmu_check_perms(ent->flags, acc, eff_priv, mstatus))) {
            uint64_t pa_base = ent->ppn << 12;
            uint8_t *hp = ent->host_page;
            if (hp == NULL) {
                hp = mmu_resolve_host_page(ctx, pa_base, acc == RV_ACC_STORE);
                if (hp != NULL) {
                    ent->host_page = hp;
                    ent->ram_page_4k = (uint32_t)(ram_gpa_offset_fast_m(ctx->machine, pa_base) >> 12);
                }
            }
            *out_pa = pa_base | (va & 0xFFFULL);
            if (out_host_page != NULL) {
                *out_host_page = hp;
            }
            return true;
        }
        /* Fall through to walk on permission/D-bit mismatch so PTE upgrades in RAM are seen */
    }

    return mmu_walk_paged(ctx, va, vpn, idx, satp, top_level, acc, eff_priv, mstatus,
                         out_pa, out_host_page, trap_cause, trap_tval);
}

bool rv64_mmu_translate_fetch(aerovm_cpu_t *ctx, uint64_t va, uint64_t *out_pa, uint8_t **out_host_page) {
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    return mmu_translate(ctx, va, RV_ACC_FETCH, out_pa, out_host_page, &tc, &tv);
}

const uint8_t *rv64_ram_host_page_ro(const aerovm_cpu_t *ctx, uint64_t pa_page_base) {
    if (ctx == NULL || ctx->machine == NULL || (pa_page_base & 0xFFFULL) != 0ULL) {
        return NULL;
    }
    const aerovm_vm_core_t *m = ctx->machine;
    uint64_t ram_off = 0ULL;
    if (ram_gpa_to_offset_m(m, pa_page_base, 4096ULL, &ram_off)) {
        uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
        const uint8_t *backing = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
        return (backing != NULL) ? (backing + (ram_off & 0xF000ULL)) : k_zero_page_4k;
    }
    const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(m, pa_page_base, 4096ULL);
    if (asl != NULL) {
        return asl->data + (pa_page_base - asl->base);
    }
    return NULL;
}

bool rv64_mmu_translate_fetch_ex(aerovm_cpu_t *ctx, uint64_t va, uint64_t *out_pa,
                                 uint8_t **out_host_page, uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!mmu_translate(ctx, va, RV_ACC_FETCH, out_pa, out_host_page, trap_cause, trap_tval)) {
        return false;
    }
    if (RV_LIKELY(ctx->arch == AEROVM_ARCH_RISCV64) &&
        ctx->privilege != RV_PRIV_M && rv64_satp_mode_is_paged((uint32_t)((ctx->satp >> 60) & 0xFULL))) {
        uint64_t vpn = va >> 12;
        uint32_t idx = (uint32_t)(vpn & RV_TLB_MASK);
        uint8_t lvl = tlb_entry_current(ctx, &ctx->tlb[idx], vpn, ctx->satp)
                          ? ctx->tlb[idx].level : 0U;
        if (RV_UNLIKELY(lvl > 0U)) {
            rv64_jit_record_superpage(ctx, vpn, lvl);
        }
    }
    return true;
}

/* Bounded 2 MiB superpage fast refill: when an S-mode level-1 leaf is walked,
 * install all 16 4 KiB SoftMMU entries backed by the active 64 KiB host RAM
 * slot. This avoids 15 subsequent Sv39 walks/C refills per sequential slot
 * without touching the 512-entry superpage prefill that thrashes the 4K table.
 * Write prefill is single-hart and marks executable pages SLOW_BIT. */
static void softmmu_sp_prefill_r(aerovm_cpu_t *ctx, uint64_t va, uint64_t va_page,
                                 uint64_t pa_page, uint32_t c, int bank, intptr_t addend) {
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t ram_off = 0ULL;
    if (RV_UNLIKELY(m == NULL || m->ram_size < (1ULL << 16) ||
                    (m->ram_base & 0xFFFFULL) != 0ULL ||
                    !ram_gpa_to_offset_m(m, pa_page, 4096ULL, &ram_off) ||
                    ctx->privilege != RV_PRIV_S)) {
        return;
    }
    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    if (!rv64_satp_mode_is_paged(satp_mode)) {
        return;
    }
    uint64_t vpn = va >> 12;
    rv64_tlb_entry_t *ent = &ctx->tlb[vpn & RV_TLB_MASK];
    if (!tlb_entry_current(ctx, ent, vpn, ctx->satp) || ent->level != 1U) {
        return;
    }
    if (ram_off > m->ram_size || m->ram_size - ram_off < (1ULL << 16)) {
        return;
    }
    uint32_t slot_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
    if (slot_idx >= m->page_count) {
        return;
    }
    uint8_t *backing = __atomic_load_n(&m->pages[slot_idx], __ATOMIC_ACQUIRE);
    if (backing == NULL) {
        return;
    }
    uint64_t va_slot = va_page & ~0xFFFFULL;
    if ((intptr_t)((uintptr_t)backing - (uintptr_t)va_slot) != addend) {
        return;
    }
    uint64_t pa_slot = pa_page - (va_page - va_slot);
    uint64_t dirty = sc->r_dirty[bank];
    for (uint32_t i = 0U; i < 16U; i++) {
        uint64_t vs = va_slot + ((uint64_t)i << 12);
        uint64_t ps = pa_slot + ((uint64_t)i << 12);
        uint32_t idx_i = (uint32_t)((vs >> 12) & RV_SOFTMMU_MASK);
        sc->r_pa[bank][idx_i] = ps;
        sc->r[bank][idx_i].addend = addend;
        __atomic_store_n(&sc->r[bank][idx_i].tag, vs, __ATOMIC_RELEASE);
        dirty |= 1ULL << (idx_i >> 6);
    }
    __atomic_store_n(&sc->r_dirty[bank], dirty, __ATOMIC_RELEASE);
}

static void softmmu_sp_prefill_w(aerovm_cpu_t *ctx, uint64_t va, uint64_t va_page,
                                 uint64_t pa_page, uint32_t c, int bank, intptr_t addend) {
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t ram_off = 0ULL;
    if (RV_UNLIKELY(m == NULL || (m->num_harts == 1U && ctx->res_valid != 0) ||
                    m->ram_size < (1ULL << 16) || (m->ram_base & 0xFFFFULL) != 0ULL ||
                    !ram_gpa_to_offset_m(m, pa_page, 4096ULL, &ram_off) ||
                    ctx->privilege != RV_PRIV_S)) {
        return;
    }
    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    if (!rv64_satp_mode_is_paged(satp_mode)) {
        return;
    }
    uint64_t vpn = va >> 12;
    rv64_tlb_entry_t *ent = &ctx->tlb[vpn & RV_TLB_MASK];
    if (!tlb_entry_current(ctx, ent, vpn, ctx->satp) || ent->level != 1U) {
        return;
    }
    if (ram_off > m->ram_size || m->ram_size - ram_off < (1ULL << 16)) {
        return;
    }
    uint32_t slot_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
    if (slot_idx >= m->page_count) {
        return;
    }
    uint8_t *backing = __atomic_load_n(&m->pages[slot_idx], __ATOMIC_ACQUIRE);
    if (backing == NULL) {
        return;
    }
    uint64_t va_slot = va_page & ~0xFFFFULL;
    if ((intptr_t)((uintptr_t)backing - (uintptr_t)va_slot) != addend) {
        return;
    }
    uint64_t pa_slot = pa_page - (va_page - va_slot);
    uint64_t *smc = m->smc_code_page_4k;
    uint64_t *res_map = m->smp_res_page_4k;
    uint32_t smc_len = m->smc_code_page_4k_len;
    uint64_t dirty = sc->w_dirty[bank];
    if (m->num_harts == 1U) {
        for (uint32_t i = 0U; i < 16U; i++) {
            uint64_t vs = va_slot + ((uint64_t)i << 12);
            uint64_t ps = pa_slot + ((uint64_t)i << 12);
            uint32_t idx_i = (uint32_t)((vs >> 12) & RV_SOFTMMU_MASK);
            uint32_t pa4k = (uint32_t)(ram_gpa_offset_fast_m(m, ps) >> 12);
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
        for (uint32_t i = 0U; i < 16U; i++) {
            uint64_t vs = va_slot + ((uint64_t)i << 12);
            uint64_t ps = pa_slot + ((uint64_t)i << 12);
            uint32_t idx_i = (uint32_t)((vs >> 12) & RV_SOFTMMU_MASK);
            uint32_t pa4k = (uint32_t)(ram_gpa_offset_fast_m(m, ps) >> 12);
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

uint8_t *rv64_softmmu_fill_r(aerovm_cpu_t *ctx, uint64_t va, uint64_t expected_tag) {
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        return aerovm_la64_softmmu_fill_r(ctx, va, expected_tag);
    }
    ctx->softmmu_fault_pending = 0U;
    uint64_t va_page = va & ~0xFFFULL;
    if (RV_UNLIKELY(va_page != expected_tag || !ctx->softmmu_initialized)) {
        return NULL;
    }
    if (RV_UNLIKELY(ctx->privilege == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL)) {
        return NULL;
    }

    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    bool sv39 = (ctx->privilege != RV_PRIV_M) && rv64_satp_mode_is_paged(satp_mode);
    if (RV_UNLIKELY(ctx->privilege != RV_PRIV_M && satp_mode != RV_SATP_MODE_BARE && !sv39)) {
        return NULL;
    }

    uint32_t c = ctx->softmmu_ctx_cur;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    int bank = softmmu_bank_index(ctx);
    if (RV_UNLIKELY(!softmmu_ensure_bank_allocated(sc, bank))) {
        return NULL;
    }
    uint32_t idx = (uint32_t)((va_page >> 12) & RV_SOFTMMU_MASK);
    uint64_t pa_page = va_page;
    uint8_t *hp = NULL;

    aerovm_vm_core_t *m = ctx->machine;
    if (sv39) {
        uint64_t pa = 0ULL;
        uint64_t tc = 0ULL;
        uint64_t tv = 0ULL;
        if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv))) {
            ctx->softmmu_fault_pending = 1U;
            ctx->softmmu_fault_cause = tc;
            ctx->softmmu_fault_tval = tv;
            return NULL;
        }
        pa_page = pa & ~0xFFFULL;
        if (RV_UNLIKELY(hp == NULL)) {
            /* Single-hart: map unallocated sparse page to zero page.
             * Multi-hart SMP: allocate real backing page via lock-free CAS to guarantee release/acquire coherence! */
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
                        if (hp == NULL) {
                            return NULL;
                        }
                    }
                }
            }
        }
    } else {
        uint64_t ram_off = 0ULL;
        if (RV_LIKELY(ram_gpa_to_offset_m(m, pa_page, 4096ULL, &ram_off))) {
            uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
            uint8_t *backing = (m->num_harts > 1U)
                ? ram_get_or_alloc_page_m(m, ctx, page_idx)
                : __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
            if (RV_LIKELY(backing != NULL)) {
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
                    if (hp == NULL) {
                        return NULL;
                    }
                }
            }
        }
    }

    intptr_t addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    sc->r_pa[bank][idx] = pa_page;
    sc->r[bank][idx].addend = addend;
    __atomic_store_n(&sc->r[bank][idx].tag, va_page, __ATOMIC_RELEASE);
    __atomic_store_n(&sc->r_dirty[bank], sc->r_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);
    if (RV_UNLIKELY(ctx->privilege == RV_PRIV_S)) {
        softmmu_sp_prefill_r(ctx, va, va_page, pa_page, c, bank, addend);
    }
    return hp + (va & 0xFFFULL);
}

uint8_t *rv64_softmmu_fill_w(aerovm_cpu_t *ctx, uint64_t va, uint64_t expected_tag_and_flags) {
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        return aerovm_la64_softmmu_fill_w(ctx, va, expected_tag_and_flags);
    }
    ctx->softmmu_fault_pending = 0U;
    bool is_sc = (expected_tag_and_flags & 1ULL) != 0ULL;
    uint64_t expected_tag = expected_tag_and_flags & ~1ULL;
    uint64_t va_page = va & ~0xFFFULL;
    if (RV_UNLIKELY(va_page != expected_tag || !ctx->softmmu_initialized)) {
        return NULL;
    }
    aerovm_vm_core_t *m = ctx->machine;
    if (RV_UNLIKELY(ctx->privilege == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL)) {
        return NULL;
    }

    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    bool sv39 = (ctx->privilege != RV_PRIV_M) && rv64_satp_mode_is_paged(satp_mode);
    if (RV_UNLIKELY(ctx->privilege != RV_PRIV_M && satp_mode != RV_SATP_MODE_BARE && !sv39)) {
        return NULL;
    }

    uint32_t c = ctx->softmmu_ctx_cur;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    int bank = softmmu_bank_index(ctx);
    if (RV_UNLIKELY(!softmmu_ensure_bank_allocated(sc, bank))) {
        return NULL;
    }
    uint32_t idx = (uint32_t)((va_page >> 12) & RV_SOFTMMU_MASK);
    if (RV_UNLIKELY(!is_sc && m->num_harts == 1U && ctx->res_valid != 0)) {
        if (__atomic_load_n(&sc->w[bank][idx].tag, __ATOMIC_ACQUIRE) == va_page &&
            sc->w_pa[bank][idx] != (ctx->res_addr & ~0xFFFULL)) {
            return (uint8_t *)((uintptr_t)va + sc->w[bank][idx].addend);
        }
    }
    uint64_t pa_page = va_page;
    uint8_t *hp = NULL;
    bool mapped_vram = false;
    if (sv39) {
        uint64_t pa = 0ULL;
        uint64_t tc = 0ULL;
        uint64_t tv = 0ULL;
        if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, &tc, &tv))) {
            ctx->softmmu_fault_pending = 1U;
            ctx->softmmu_fault_cause = tc;
            ctx->softmmu_fault_tval = tv;
            return NULL;
        }
        pa_page = pa & ~0xFFFULL;
        if (RV_UNLIKELY(hp == NULL)) {
            uint64_t vram_off = 0ULL;
            if (!is_sc && vram_resolve_offset(ctx, pa_page, 4096ULL, &vram_off) && (vram_off & 0xFFFULL) == 0ULL) {
                uint32_t vpage = (uint32_t)(vram_off >> 12);
                if (RV_LIKELY(vpage < RV_VRAM_MAX_PAGES)) {
                    uint32_t pw = vpage >> 6;
                    uint64_t pbit = 1ULL << (vpage & 63U);
                    if ((__atomic_load_n(&m->vram_dirty_pages[pw], __ATOMIC_RELAXED) & pbit) == 0ULL) {
                        uint64_t prev = __atomic_fetch_or(&m->vram_dirty_pages[pw], pbit, __ATOMIC_SEQ_CST);
                        if ((prev & pbit) == 0ULL) {
                            __atomic_fetch_add(&m->vram_dirty_page_count, 1U, __ATOMIC_RELAXED);
                        }
                    }
                    vram_mark_page_dirty_tiles_m(m, vpage);
                    hp = ((uint8_t *)m->vram_pixels) + vram_off;
                    mapped_vram = true;
                }
            }
            if (hp == NULL && !is_sc) {
                hp = aux_mem_resolve_page_m(m, pa_page, true);
            }
            if (hp == NULL) {
                return NULL;
            }
        } else {
            uint32_t p4k = (uint32_t)(ram_gpa_offset_fast_m(m, pa_page) >> 12);
            bool slow_pg = (m->smc_code_page_4k != NULL && p4k < m->smc_code_page_4k_len &&
                            __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_ACQUIRE) != 0ULL) ||
                           (!is_sc && m->num_harts > 1U && m->smp_res_page_4k != NULL &&
                            p4k < m->smc_code_page_4k_len &&
                            __atomic_load_n(&m->smp_res_page_4k[p4k], __ATOMIC_ACQUIRE) != 0ULL);
            if (RV_UNLIKELY(slow_pg)) {
                __atomic_store_n(&sc->w_pa[bank][idx], pa_page, __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_RELEASE);
                return NULL;
            }
        }
    } else {
        uint64_t ram_off = 0ULL;
        if (RV_LIKELY(ram_gpa_to_offset_m(m, pa_page, 4096ULL, &ram_off))) {
            uint32_t p4k = (uint32_t)(ram_off >> 12);
            bool slow_pg = (m->smc_code_page_4k != NULL && p4k < m->smc_code_page_4k_len &&
                            __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_ACQUIRE) != 0ULL) ||
                           (!is_sc && m->num_harts > 1U && m->smp_res_page_4k != NULL &&
                            p4k < m->smc_code_page_4k_len &&
                            __atomic_load_n(&m->smp_res_page_4k[p4k], __ATOMIC_ACQUIRE) != 0ULL);
            if (RV_UNLIKELY(slow_pg)) {
                __atomic_store_n(&sc->w_pa[bank][idx], pa_page, __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_RELEASE);
                return NULL;
            }
            uint8_t *backing = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT));
            if (RV_UNLIKELY(backing == NULL)) {
                return NULL;
            }
            hp = backing + (ram_off & 0xF000ULL);
        } else {
            uint64_t vram_off = 0ULL;
            if (!is_sc && vram_resolve_offset(ctx, pa_page, 4096ULL, &vram_off) && (vram_off & 0xFFFULL) == 0ULL) {
                uint32_t vpage = (uint32_t)(vram_off >> 12);
                if (RV_LIKELY(vpage < RV_VRAM_MAX_PAGES)) {
                    uint32_t pw = vpage >> 6;
                    uint64_t pbit = 1ULL << (vpage & 63U);
                    if ((__atomic_load_n(&m->vram_dirty_pages[pw], __ATOMIC_RELAXED) & pbit) == 0ULL) {
                        uint64_t prev = __atomic_fetch_or(&m->vram_dirty_pages[pw], pbit, __ATOMIC_SEQ_CST);
                        if ((prev & pbit) == 0ULL) {
                            __atomic_fetch_add(&m->vram_dirty_page_count, 1U, __ATOMIC_RELAXED);
                        }
                    }
                    vram_mark_page_dirty_tiles_m(m, vpage);
                    hp = ((uint8_t *)m->vram_pixels) + vram_off;
                    mapped_vram = true;
                }
            }
            if (hp == NULL && !is_sc) {
                hp = aux_mem_resolve_page_m(m, pa_page, true);
            }
            if (hp == NULL) {
                return NULL;
            }
        }
    }

    if (RV_UNLIKELY(!is_sc && m->num_harts == 1U && ctx->res_valid != 0 &&
                    pa_page == (ctx->res_addr & ~0xFFFULL))) {
        return NULL;
    }
    if (mapped_vram) {
        /* Set vram_softmmu_mapped_w BEFORE installing softmmu_w with SEQ_CST so concurrent
         * nativeDrainVramDirtyTiles cannot miss a freshly-mapped VRAM write entry! */
        ctx->vram_w_seen_gen = __atomic_load_n(&m->vram_w_flush_gen, __ATOMIC_ACQUIRE);
        __atomic_store_n(&m->vram_softmmu_mapped_w, 1U, __ATOMIC_SEQ_CST);
    }
    uint64_t dek_off = 0ULL;
    bool in_ram_w = !mapped_vram && (m->num_harts > 1U) && ram_gpa_to_offset_m(m, pa_page, 4096ULL, &dek_off);
    if (in_ram_w) {
        rv64_smp_record_w_slot(m, (uint32_t)(dek_off >> 12), idx);
    }
    intptr_t addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    __atomic_store_n(&sc->w_pa[bank][idx], pa_page, __ATOMIC_SEQ_CST);
    sc->w[bank][idx].addend = addend;
    __atomic_fetch_or(&sc->w_pa_chunk[bank][RV_PA_CHUNK_HASH(pa_page)], 1ULL << (idx >> 6), __ATOMIC_SEQ_CST);
    __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_SEQ_CST);
    __atomic_store_n(&sc->w[bank][idx].tag, va_page, __ATOMIC_SEQ_CST);
    /* Dekker re-check for SMP cross-hart SMC & page-scoped LR/LL reservations! */
    if (in_ram_w) {
        uint32_t p4k_chk = (uint32_t)(dek_off >> 12);
        if (p4k_chk < m->smc_code_page_4k_len) {
            bool slow_after = (m->smc_code_page_4k != NULL &&
                               __atomic_load_n(&m->smc_code_page_4k[p4k_chk], __ATOMIC_SEQ_CST) != 0ULL) ||
                              (!is_sc && m->smp_res_page_4k != NULL &&
                               __atomic_load_n(&m->smp_res_page_4k[p4k_chk], __ATOMIC_SEQ_CST) != 0ULL);
            if (RV_UNLIKELY(slow_after)) {
                __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_SEQ_CST);
                return NULL;
            }
        }
    }
    if (RV_UNLIKELY(ctx->privilege == RV_PRIV_S)) {
        if (!is_sc) {
            softmmu_sp_prefill_w(ctx, va, va_page, pa_page, c, bank, addend);
        }
    }
    return hp + (va & 0xFFFULL);
}

RV_INLINE bool needs_data_translation(const aerovm_cpu_t *ctx) {
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        return true;
    }
    if (ctx->satp == 0ULL) {
        return false;
    }
    if (ctx->privilege != RV_PRIV_M) {
        return true;
    }
    uint64_t mstatus = ctx->mstatus;
    if ((mstatus & RV_MSTATUS_MPRV) == 0ULL) {
        return false;
    }
    int mpp = (int)((mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
    return mpp != RV_PRIV_M;
}

RV_INLINE void hart_res_lock(aerovm_cpu_t *hc) {
    while (__atomic_exchange_n(&hc->res_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        /* Per-hart reservation lock: zero cross-hart contention unless colliding on same 4K page */
    }
}
RV_INLINE void hart_res_unlock(aerovm_cpu_t *hc) {
    __atomic_store_n(&hc->res_lock, 0U, __ATOMIC_RELEASE);
}

/* Arm an architectural LR/LL reservation on `pa` with loaded value `val`.
 * In SMP, marks ONLY the target 4 KiB physical page in `m->smp_res_page_4k[p4k]` and
 * sets `RV_SOFTMMU_SLOW_BIT` on SoftMMU write entries pointing to `pa & ~0xFFFULL`,
 * keeping 1-branch inline stores 100% active on all other 4 KiB pages! */
RV_INLINE void arm_reservation_ex(aerovm_cpu_t *ctx, uint64_t pa, uint64_t val, bool la64_scq_eligible) {
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t ram_off = 0ULL;
    bool in_ram = (m != NULL) && ram_gpa_to_offset_m(m, pa, 8ULL, &ram_off);
    uint64_t scq_hi = 0ULL;
    uint8_t scq_ok = 0U;
    if (RV_UNLIKELY(la64_scq_eligible && (pa & 0xFULL) == 0ULL && in_ram)) {
        scq_hi = ram_read_u64_off(ctx, ram_off + 8ULL);
        scq_ok = 1U;
    }
    if (m != NULL && m->num_harts > 1U) {
        uint64_t my_bit = 1ULL << ctx->hart_id;
        uint32_t p4k = UINT32_MAX;
        uint64_t res_off = 0ULL;
        if (m->smp_res_page_4k != NULL && ram_gpa_to_offset_m(m, pa, 4ULL, &res_off)) {
            uint32_t cand = (uint32_t)(res_off >> 12);
            if (cand < m->smc_code_page_4k_len) p4k = cand;
        }
        uint64_t prev_page_mask = 0ULL;
        hart_res_lock(ctx);
        int32_t was_valid = ctx->res_valid;
        uint32_t old_p4k = ctx->res_page_4k;
        if (old_p4k != p4k && old_p4k < m->smc_code_page_4k_len && m->smp_res_page_4k != NULL) {
            __atomic_fetch_and(&m->smp_res_page_4k[old_p4k], ~my_bit, __ATOMIC_SEQ_CST);
        }
        ctx->res_addr = pa;
        ctx->lr_res_val = val;
        ctx->la64.scq_val_hi = scq_hi;
        ctx->la64.scq_valid = scq_ok;
        ctx->res_page_4k = p4k;
        __atomic_store_n(&ctx->res_valid, 1, __ATOMIC_RELEASE);
        if (!was_valid) {
            __atomic_fetch_add(&m->smp_res_active_count, 1U, __ATOMIC_SEQ_CST);
        }
        if (p4k != UINT32_MAX) {
            prev_page_mask = __atomic_fetch_or(&m->smp_res_page_4k[p4k], my_bit, __ATOMIC_SEQ_CST);
        }
        hart_res_unlock(ctx);

        if (p4k != UINT32_MAX) {
            if (prev_page_mask == 0ULL) {
                for (uint32_t h = 0U; h < m->num_harts; h++) {
                    if (m->harts[h] != NULL) {
                        rv64_softmmu_mark_code_page(m->harts[h], p4k);
                    }
                }
            } else if ((prev_page_mask & my_bit) == 0ULL) {
                rv64_softmmu_mark_code_page(ctx, p4k);
            }
        }
        return;
    }
    ctx->res_addr = pa;
    ctx->lr_res_val = val;
    ctx->la64.scq_val_hi = scq_hi;
    ctx->la64.scq_valid = scq_ok;
    ctx->res_valid = 1;
    if (ctx->softmmu_initialized && ctx->softmmu_w_active != NULL) {
        ctx->softmmu_w_fast = (rv64_softmmu_entry_t *)ctx->softmmu_empty;
    }
}

RV_INLINE void arm_reservation(aerovm_cpu_t *ctx, uint64_t pa, uint64_t val) {
    arm_reservation_ex(ctx, pa, val, false);
}

RV_INLINE void set_reservation_valid(aerovm_cpu_t *ctx, int valid) {
    if (valid) {
        arm_reservation_ex(ctx, ctx->res_addr, ctx->lr_res_val, ctx->la64.scq_valid != 0U);
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    if (m != NULL && m->num_harts > 1U) {
        if (__atomic_load_n(&ctx->res_valid, __ATOMIC_RELAXED) == 0 &&
            ctx->res_page_4k == UINT32_MAX) {
            ctx->la64.scq_valid = 0U;
            return;
        }
        uint64_t my_bit = 1ULL << ctx->hart_id;
        hart_res_lock(ctx);
        int32_t was_valid = ctx->res_valid;
        uint32_t old_p4k = ctx->res_page_4k;
        __atomic_store_n(&ctx->res_valid, 0, __ATOMIC_RELEASE);
        ctx->la64.scq_valid = 0U;
        ctx->res_page_4k = UINT32_MAX;
        if (old_p4k < m->smc_code_page_4k_len && m->smp_res_page_4k != NULL) {
            __atomic_fetch_and(&m->smp_res_page_4k[old_p4k], ~my_bit, __ATOMIC_SEQ_CST);
        }
        if (was_valid) {
            __atomic_fetch_sub(&m->smp_res_active_count, 1U, __ATOMIC_SEQ_CST);
        }
        hart_res_unlock(ctx);
        return;
    }
    ctx->res_valid = 0;
    ctx->la64.scq_valid = 0U;
    if (ctx->softmmu_initialized && ctx->softmmu_w_active != NULL) {
        ctx->softmmu_w_fast = ctx->softmmu_w_active;
    }
}

RV_INLINE void invalidate_reservation(aerovm_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    if (RV_UNLIKELY(width == 0ULL)) {
        return;
    }
    uint64_t last_byte = phys_addr + width - 1ULL;
    aerovm_vm_core_t *m = ctx->machine;
    if (m != NULL && m->num_harts > 1U) {
        if (RV_LIKELY(__atomic_load_n(&m->smp_res_active_count, __ATOMIC_ACQUIRE) == 0U)) {
            return;
        }
        uint64_t cand_mask = UINT64_MAX;
        uint64_t off0 = 0ULL;
        if (m->smp_res_page_4k != NULL && ram_gpa_to_offset_m(m, phys_addr, 1ULL, &off0)) {
            uint32_t p0 = (uint32_t)(off0 >> 12);
            uint64_t off1 = off0;
            (void)ram_gpa_to_offset_m(m, last_byte, 1ULL, &off1);
            uint32_t p1 = (uint32_t)(off1 >> 12);
            cand_mask = 0ULL;
            if (p0 < m->smc_code_page_4k_len) {
                cand_mask |= __atomic_load_n(&m->smp_res_page_4k[p0], __ATOMIC_ACQUIRE);
            }
            if (p1 != p0 && p1 < m->smc_code_page_4k_len) {
                cand_mask |= __atomic_load_n(&m->smp_res_page_4k[p1], __ATOMIC_ACQUIRE);
            }
            if (cand_mask == 0ULL) {
                return;
            }
        }
        while (cand_mask != 0ULL) {
            uint32_t h = (uint32_t)__builtin_ctzll(cand_mask);
            cand_mask &= cand_mask - 1ULL;
            if (h >= m->num_harts) break;
            aerovm_cpu_t *hc = m->harts[h];
            if (hc == NULL || __atomic_load_n(&hc->res_valid, __ATOMIC_ACQUIRE) == 0) {
                continue;
            }
            hart_res_lock(hc);
            if (hc->res_valid != 0) {
                uint64_t gmask = RV_UNLIKELY(hc->la64.scq_valid != 0U) ? ~0xFULL : ~7ULL;
                uint64_t res_granule = hc->res_addr & gmask;
                if (res_granule == (phys_addr & gmask) || res_granule == (last_byte & gmask)) {
                    uint32_t old_p4k = hc->res_page_4k;
                    __atomic_store_n(&hc->res_valid, 0, __ATOMIC_RELEASE);
                    hc->la64.scq_valid = 0U;
                    hc->res_page_4k = UINT32_MAX;
                    if (old_p4k < m->smc_code_page_4k_len && m->smp_res_page_4k != NULL) {
                        __atomic_fetch_and(&m->smp_res_page_4k[old_p4k],
                                           ~(1ULL << h), __ATOMIC_SEQ_CST);
                    }
                    __atomic_fetch_sub(&m->smp_res_active_count, 1U, __ATOMIC_SEQ_CST);
                }
            }
            hart_res_unlock(hc);
        }
        return;
    }
    if (RV_UNLIKELY(ctx->res_valid != 0)) {
        uint64_t gmask = RV_UNLIKELY(ctx->la64.scq_valid != 0U) ? ~0xFULL : ~7ULL;
        uint64_t res_granule = ctx->res_addr & gmask;
        if (res_granule == (phys_addr & gmask) || res_granule == (last_byte & gmask)) {
            set_reservation_valid(ctx, 0);
        }
    }
}

void rv64_jit_helper_smp_lr_arm(aerovm_cpu_t *ctx, uint64_t pa, uint64_t val) {
    bool scq_ok = (pa & 1ULL) != 0ULL;
    arm_reservation_ex(ctx, pa & ~1ULL, val, scq_ok);
}

void rv64_jit_helper_smp_clear_res(aerovm_cpu_t *ctx) {
    set_reservation_valid(ctx, 0);
}

void rv64_jit_helper_smp_inval_remote_res(aerovm_cpu_t *ctx, uint64_t pa, uint64_t width) {
    invalidate_reservation(ctx, pa, width);
}

uint64_t rv64_jit_helper_smp_sc_exec(aerovm_cpu_t *ctx, uint64_t pa,
                                     uint64_t store_val, uint64_t host_ptr_and_width) {
    aerovm_vm_core_t *m = ctx->machine;
    bool is_d = (host_ptr_and_width & 1ULL) != 0ULL;
    void *host_ptr = (void *)(uintptr_t)(host_ptr_and_width & ~1ULL);
    uint64_t exp_val = 0ULL;
    bool ok = false;

    hart_res_lock(ctx);
    int32_t was_valid = ctx->res_valid;
    uint32_t old_p4k = ctx->res_page_4k;
    if (was_valid != 0 && ctx->res_addr == pa) {
        ok = true;
        exp_val = ctx->lr_res_val;
    }
    __atomic_store_n(&ctx->res_valid, 0, __ATOMIC_RELEASE);
    ctx->la64.scq_valid = 0U;
    ctx->res_page_4k = UINT32_MAX;
    if (m != NULL) {
        if (old_p4k < m->smc_code_page_4k_len && m->smp_res_page_4k != NULL) {
            __atomic_fetch_and(&m->smp_res_page_4k[old_p4k],
                               ~(1ULL << ctx->hart_id), __ATOMIC_SEQ_CST);
        }
        if (was_valid) {
            __atomic_fetch_sub(&m->smp_res_active_count, 1U, __ATOMIC_SEQ_CST);
        }
    }
    hart_res_unlock(ctx);

    if (!ok || host_ptr == NULL) {
        return 1ULL;
    }
    bool cas_ok;
    if (!is_d) {
        uint32_t e32 = (uint32_t)exp_val;
        cas_ok = __atomic_compare_exchange_n((uint32_t *)host_ptr, &e32, (uint32_t)store_val,
                                             false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
    } else {
        uint64_t e64 = exp_val;
        cas_ok = __atomic_compare_exchange_n((uint64_t *)host_ptr, &e64, store_val,
                                             false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
    }
    if (cas_ok) {
        invalidate_reservation(ctx, pa, is_d ? 8ULL : 4ULL);
        uint64_t smc_off = 0ULL;
        if (m != NULL && ram_gpa_to_offset_m(m, pa, is_d ? 8ULL : 4ULL, &smc_off)) {
            rv64_jit_smc_write_range(ctx, smc_off, is_d ? 8U : 4U);
        }
        return 0ULL;
    }
    return 1ULL;
}

/* ============================================================================
 * Trap & Interrupt Delivery (Exact RiscVCpu.java Parity)
 * ========================================================================== */

RV_INLINE void rv64_sbi_record_pmu_fw_event(aerovm_cpu_t *ctx, uint32_t fw_event_code);

static int handle_trap(aerovm_cpu_t *ctx, uint64_t cause, uint64_t tval) {
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        return aerovm_la64_handle_trap(ctx, cause, tval);
    }
    set_reservation_valid(ctx, 0);
    bool is_interrupt = (cause & RV_INTERRUPT_BIT) != 0ULL;
    uint64_t cause_code = cause & ~RV_INTERRUPT_BIT;
    if (RV_UNLIKELY(!is_interrupt && ctx->sbi.pmu_fw_active_count != 0U)) {
        if (cause_code == RV_CAUSE_LOAD_MISALIGNED)
            rv64_sbi_record_pmu_fw_event(ctx, AEROVM_SBI_PMU_FW_MISALIGNED_LOAD);
        else if (cause_code == RV_CAUSE_STORE_MISALIGNED)
            rv64_sbi_record_pmu_fw_event(ctx, AEROVM_SBI_PMU_FW_MISALIGNED_STORE);
        else if (cause_code == RV_CAUSE_LOAD_ACCESS_FAULT)
            rv64_sbi_record_pmu_fw_event(ctx, AEROVM_SBI_PMU_FW_ACCESS_LOAD);
        else if (cause_code == RV_CAUSE_STORE_ACCESS_FAULT)
            rv64_sbi_record_pmu_fw_event(ctx, AEROVM_SBI_PMU_FW_ACCESS_STORE);
        else if (cause_code == RV_CAUSE_ILLEGAL_INSN)
            rv64_sbi_record_pmu_fw_event(ctx, AEROVM_SBI_PMU_FW_ILLEGAL_INSN);
    }

    bool delegate_to_s = false;
    if (ctx->privilege <= RV_PRIV_S && cause_code < 64ULL) {
        uint64_t deleg = is_interrupt ? ctx->mideleg : ctx->medeleg;
        delegate_to_s = ((deleg >> cause_code) & 1ULL) != 0ULL;
    }

    if (delegate_to_s) {
        uint64_t stvec = ctx->stvec;
        if (stvec == 0ULL) {
            ctx->last_trap_cause = cause;
            ctx->last_trap_tval = tval;
            return RV_EXIT_UNHANDLED_TRAP;
        }

        ctx->sepc = ctx->pc & ~1ULL;
        ctx->scause = cause;
        ctx->stval = tval;

        uint64_t mstatus = ctx->mstatus;
        bool sie = (mstatus & RV_MSTATUS_SIE) != 0ULL;
        uint64_t next_mstatus = mstatus & ~(RV_MSTATUS_SIE | RV_MSTATUS_SPIE | RV_MSTATUS_SPP);
        if (sie) {
            next_mstatus |= RV_MSTATUS_SPIE;
        }
        if (ctx->privilege == RV_PRIV_S) {
            next_mstatus |= RV_MSTATUS_SPP;
        }
        csr_set_mstatus(ctx, next_mstatus);
        ctx->privilege = RV_PRIV_S;

        uint64_t base = stvec & ~3ULL;
        uint64_t mode = stvec & 3ULL;
        ctx->pc = (is_interrupt && mode == 1ULL) ? (base + (cause_code << 2)) : base;
        return RV_EXIT_BUDGET;
    }

    uint64_t mtvec = ctx->mtvec;
    if (mtvec == 0ULL) {
        ctx->last_trap_cause = cause;
        ctx->last_trap_tval = tval;
        return RV_EXIT_UNHANDLED_TRAP;
    }

    ctx->mepc = ctx->pc & ~1ULL;
    ctx->mcause = cause;
    ctx->mtval = tval;

    uint64_t mstatus = ctx->mstatus;
    bool mie = (mstatus & RV_MSTATUS_MIE) != 0ULL;
    uint64_t next_mstatus = mstatus & ~(RV_MSTATUS_MIE | RV_MSTATUS_MPIE | RV_MSTATUS_MPP_MASK);
    if (mie) {
        next_mstatus |= RV_MSTATUS_MPIE;
    }
    next_mstatus |= ((uint64_t)(uint32_t)ctx->privilege) << RV_MSTATUS_MPP_SHIFT;
    csr_set_mstatus(ctx, next_mstatus);
    ctx->privilege = RV_PRIV_M;

    uint64_t base = mtvec & ~3ULL;
    uint64_t mode = mtvec & 3ULL;
    ctx->pc = (is_interrupt && mode == 1ULL) ? (base + (cause_code << 2)) : base;
    return RV_EXIT_BUDGET;
}

RV_INLINE int64_t select_highest_priority_irq(uint64_t pending_mask) {
    if (pending_mask & RV_MIP_MEIP) return (int64_t)RV_IRQ_M_EXT;
    if (pending_mask & RV_MIP_MSIP) return (int64_t)RV_IRQ_M_SOFT;
    if (pending_mask & RV_MIP_MTIP) return (int64_t)RV_IRQ_M_TIMER;
    if (pending_mask & RV_MIP_SEIP) return (int64_t)RV_IRQ_S_EXT;
    if (pending_mask & RV_MIP_SSIP) return (int64_t)RV_IRQ_S_SOFT;
    if (pending_mask & RV_MIP_STIP) return (int64_t)RV_IRQ_S_TIMER;
    return -1;
}

/* Returns: 0 = no irq, 1 = irq handled (continue), 2 = unhandled trap */
static int check_pending_interrupt(aerovm_cpu_t *ctx) {
    uint64_t pending = rv64_mip_load_atomic(ctx) & ctx->mie;
    if (RV_LIKELY(pending == 0ULL)) {
        return 0;
    }

    uint64_t mideleg = ctx->mideleg;
    uint64_t mstatus = ctx->mstatus;

    /* Machine-mode interrupts */
    uint64_t m_pending = pending & ~mideleg;
    bool m_enabled = (ctx->privilege < RV_PRIV_M) || ((mstatus & RV_MSTATUS_MIE) != 0ULL);
    if (m_enabled && m_pending != 0ULL) {
        int64_t irq = select_highest_priority_irq(m_pending);
        if (irq >= 0) {
            int res = handle_trap(ctx, RV_INTERRUPT_BIT | (uint64_t)irq, 0ULL);
            return (res == RV_EXIT_UNHANDLED_TRAP) ? 2 : 1;
        }
    }

    /* Supervisor-mode interrupts */
    uint64_t s_pending = pending & mideleg;
    bool s_enabled = (ctx->privilege < RV_PRIV_S) ||
                     (ctx->privilege == RV_PRIV_S && (mstatus & RV_MSTATUS_SIE) != 0ULL);
    if (s_enabled && s_pending != 0ULL) {
        int64_t irq = select_highest_priority_irq(s_pending);
        if (irq >= 0) {
            int res = handle_trap(ctx, RV_INTERRUPT_BIT | (uint64_t)irq, 0ULL);
            return (res == RV_EXIT_UNHANDLED_TRAP) ? 2 : 1;
        }
    }

    return 0;
}

#endif /* AEROVM_CORE_MMU_H */

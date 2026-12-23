/*
 * AeroVM Layer 1 — Unified ISA-Agnostic SoftMMU Entry Installation & Bulk Prefill Engine
 *
 * Shared across all guest MMU frontends (`rv64_mmu.h`, `la64_mmu.h`, and future ISAs).
 * Each guest frontend performs only its architectural VA -> (PA, permissions, granule)
 * translation, then delegates host-page resolution, VRAM dirty-tile tracking, single-hart
 * & SMP Dekker LR/LL..SC reservation / SMC code-page write guards, `w_pa_chunk` 64-bucket
 * dirty indexing, and 64 KiB host-slot aligned bulk prefill to these `RV_INLINE` templates.
 *
 * Zero-overhead guarantee: `RV_INLINE` (`__attribute__((always_inline))`) expands inline
 * inside each guest's translation unit with constant folding and zero function-call penalty.
 */
#ifndef AEROVM_VM_SOFTMMU_FILL_H
#define AEROVM_VM_SOFTMMU_FILL_H

RV_INLINE uint8_t *vm_softmmu_resolve_r_host_page(aerovm_vm_core_t *m, aerovm_cpu_t *ctx,
                                                  rv64_softmmu_ctx_t *sc, int bank,
                                                  uint64_t pa_page) {
    uint64_t ram_off = 0ULL;
    if (RV_LIKELY(ram_gpa_to_offset_m(m, pa_page, 4096ULL, &ram_off))) {
        uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
        uint8_t *backing = (m->num_harts > 1U)
            ? ram_get_or_alloc_page_m(m, ctx, page_idx)
            : __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
        if (RV_LIKELY(backing != NULL)) {
            return backing + (ram_off & 0xF000ULL);
        }
        sc->r_has_zero[bank] = 1U;
        return (uint8_t *)(uintptr_t)k_zero_page_4k;
    }
    uint64_t vram_off = 0ULL;
    if (vram_resolve_offset(ctx, pa_page, 4096ULL, &vram_off)) {
        return ((uint8_t *)m->vram_pixels) + vram_off;
    }
    const uint8_t *pf_hp = pflash_resolve_read_page(ctx, pa_page);
    if (pf_hp != NULL) {
        return (uint8_t *)(uintptr_t)pf_hp;
    }
    return aux_mem_resolve_page_m(m, pa_page, false);
}

RV_INLINE intptr_t vm_softmmu_publish_r_entry(rv64_softmmu_ctx_t *sc, int bank, uint32_t idx,
                                              uint64_t va_page, uint64_t pa_page,
                                              const uint8_t *hp) {
    intptr_t addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    sc->r_pa[bank][idx] = pa_page;
    sc->r[bank][idx].addend = addend;
    __atomic_store_n(&sc->r[bank][idx].tag, va_page, __ATOMIC_RELEASE);
    __atomic_store_n(&sc->r_dirty[bank], sc->r_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);
    return addend;
}

RV_INLINE void vm_softmmu_prefill_64k_r(aerovm_vm_core_t *m, rv64_softmmu_ctx_t *sc, int bank,
                                        uint64_t va_page, uint64_t pa_page, intptr_t addend) {
    uint64_t va_slot = va_page & ~0xFFFFULL;
    uint64_t pa_slot = pa_page - (va_page - va_slot);
    uint64_t ram_off_slot = 0ULL;
    if (!ram_gpa_to_offset_m(m, pa_slot, 1ULL << 16, &ram_off_slot)) {
        return;
    }
    uint32_t slot_idx = (uint32_t)(ram_off_slot >> RV_RAM_PAGE_SHIFT);
    if (slot_idx >= m->page_count) {
        return;
    }
    uint8_t *backing = __atomic_load_n(&m->pages[slot_idx], __ATOMIC_ACQUIRE);
    if (backing == NULL || (intptr_t)((uintptr_t)backing - (uintptr_t)va_slot) != addend) {
        return;
    }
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

RV_INLINE uint8_t *vm_softmmu_install_w_entry(aerovm_vm_core_t *m, aerovm_cpu_t *ctx,
                                              rv64_softmmu_ctx_t *sc, int bank, uint32_t idx,
                                              uint64_t va_page, uint64_t pa_page,
                                              uint8_t *hp_hint, bool is_sc,
                                              intptr_t *out_addend) {
    uint8_t *hp = hp_hint;
    bool mapped_vram = false;
    bool in_ram = false;
    uint32_t p4k = 0U;

    if (hp != NULL) {
        in_ram = true;
        p4k = (uint32_t)(ram_gpa_offset_fast_m(m, pa_page) >> 12);
    } else {
        uint64_t ram_off = 0ULL;
        if (RV_LIKELY(ram_gpa_to_offset_m(m, pa_page, 4096ULL, &ram_off))) {
            in_ram = true;
            p4k = (uint32_t)(ram_off >> 12);
        }
    }

    if (RV_LIKELY(in_ram)) {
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
        if (hp == NULL) {
            uint64_t ram_off = (uint64_t)p4k << 12;
            uint8_t *backing = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT));
            if (RV_UNLIKELY(backing == NULL)) {
                return NULL;
            }
            hp = backing + (ram_off & 0xF000ULL);
        }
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

    if (RV_UNLIKELY(!is_sc && m->num_harts == 1U && ctx->res_valid != 0 &&
                    pa_page == (ctx->res_addr & ~0xFFFULL))) {
        return NULL;
    }
    if (mapped_vram) {
        ctx->vram_w_seen_gen = __atomic_load_n(&m->vram_w_flush_gen, __ATOMIC_ACQUIRE);
        __atomic_store_n(&m->vram_softmmu_mapped_w, 1U, __ATOMIC_SEQ_CST);
    }

    bool smp_ram_w = in_ram && (m->num_harts > 1U);
    if (smp_ram_w) {
        rv64_smp_record_w_slot(m, p4k, idx);
    }

    intptr_t addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    __atomic_store_n(&sc->w_pa[bank][idx], pa_page, __ATOMIC_SEQ_CST);
    sc->w[bank][idx].addend = addend;
    __atomic_fetch_or(&sc->w_pa_chunk[bank][RV_PA_CHUNK_HASH(pa_page)], 1ULL << (idx >> 6), __ATOMIC_SEQ_CST);
    __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_SEQ_CST);
    __atomic_store_n(&sc->w[bank][idx].tag, va_page, __ATOMIC_SEQ_CST);

    if (smp_ram_w && p4k < m->smc_code_page_4k_len) {
        bool slow_after = (m->smc_code_page_4k != NULL &&
                           __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_SEQ_CST) != 0ULL) ||
                          (!is_sc && m->smp_res_page_4k != NULL &&
                           __atomic_load_n(&m->smp_res_page_4k[p4k], __ATOMIC_SEQ_CST) != 0ULL);
        if (RV_UNLIKELY(slow_after)) {
            __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_SEQ_CST);
            return NULL;
        }
    }

    if (out_addend != NULL) {
        *out_addend = addend;
    }
    return hp;
}

RV_INLINE void vm_softmmu_prefill_64k_w(aerovm_vm_core_t *m, rv64_softmmu_ctx_t *sc, int bank,
                                        uint64_t va_page, uint64_t pa_page, intptr_t addend) {
    uint64_t va_slot = va_page & ~0xFFFFULL;
    uint64_t pa_slot = pa_page - (va_page - va_slot);
    uint64_t ram_off_slot = 0ULL;
    if (!ram_gpa_to_offset_m(m, pa_slot, 1ULL << 16, &ram_off_slot)) {
        return;
    }
    uint32_t slot_idx = (uint32_t)(ram_off_slot >> RV_RAM_PAGE_SHIFT);
    if (slot_idx >= m->page_count) {
        return;
    }
    uint8_t *backing = __atomic_load_n(&m->pages[slot_idx], __ATOMIC_ACQUIRE);
    if (backing == NULL || (intptr_t)((uintptr_t)backing - (uintptr_t)va_slot) != addend) {
        return;
    }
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
            dirty |= (1ULL << (idx_i >> 6));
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
            dirty |= (1ULL << (idx_i >> 6));
            if (!slow_i) {
                __atomic_fetch_or(&sc->w_pa_chunk[bank][RV_PA_CHUNK_HASH(ps)], 1ULL << (idx_i >> 6), __ATOMIC_SEQ_CST);
            }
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

#endif /* AEROVM_VM_SOFTMMU_FILL_H */

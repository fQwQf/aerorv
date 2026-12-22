#ifndef AEROVM_CORE_APERTURES_H
#define AEROVM_CORE_APERTURES_H

/* ============================================================================
 * Native Linear 32bpp VRAM Aperture (Zero JNI VM-Exit, 32x32 Dirty Tiles,
 * Direct SoftMMU Mapping + QEMU Dirty-Page Tracking + Dual Aperture Support)
 * ========================================================================== */

#define RV_VRAM_MAX_BYTES (16ULL * 1024ULL * 1024ULL)
#define RV_VRAM_MAX_TILES (64U * 64U)
#define RV_VRAM_MAX_PAGES (RV_VRAM_MAX_BYTES >> 12) /* 4,096 x 4 KiB pages */

RV_INLINE uint64_t vram_compute_recip(uint32_t w) {
    if (w == 0U) {
        return 0ULL;
    }
    /* Exact ceil(2^40 / w): for all 0 <= idx < 2^22 and 1 <= w <= 262144,
     * ((uint64_t)idx * recip) >> 40 == idx / w with zero overflow and zero division! */
    return ((1ULL << 40) + (uint64_t)w - 1ULL) / (uint64_t)w;
}

RV_INLINE uint32_t vram_div_w_m(const aerovm_vm_core_t *m, uint32_t pixel_idx) {
    return (uint32_t)(((uint64_t)pixel_idx * m->vram_w_recip_mul) >> 40);
}

RV_INLINE bool vram_resolve_offset_m(const aerovm_vm_core_t *m, uint64_t phys_addr, uint64_t width, uint64_t *out_off) {
    uint64_t vsz = __atomic_load_n(&m->vram_size, __ATOMIC_ACQUIRE);
    if (RV_UNLIKELY(vsz == 0ULL || width > vsz || m->vram_pixels == NULL)) {
        return false;
    }
    uint64_t max_off = vsz - width;
    if (m->vram_base != 0ULL) {
        uint64_t off = phys_addr - m->vram_base;
        if (off <= max_off) {
            *out_off = off;
            return true;
        }
    }
    if (m->vram_alias_base != 0ULL) {
        uint64_t off = phys_addr - m->vram_alias_base;
        if (off <= max_off) {
            *out_off = off;
            return true;
        }
    }
    return false;
}

RV_INLINE bool vram_resolve_offset(const aerovm_cpu_t *ctx, uint64_t phys_addr, uint64_t width, uint64_t *out_off) {
    return vram_resolve_offset_m(ctx->machine, phys_addr, width, out_off);
}

RV_INLINE bool vram_in_bounds(const aerovm_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    uint64_t off = 0ULL;
    return vram_resolve_offset_m(ctx->machine, phys_addr, width, &off);
}

RV_INLINE void vram_or_tile_bit_m(aerovm_vm_core_t *m, uint32_t tile_idx) {
    uint32_t word_idx = tile_idx >> 6;
    if (RV_LIKELY(word_idx < 64U)) {
        uint64_t mask = 1ULL << (tile_idx & 63U);
        if ((__atomic_load_n(&m->vram_dirty_tiles[word_idx], __ATOMIC_RELAXED) & mask) == 0ULL) {
            __atomic_fetch_or(&m->vram_dirty_tiles[word_idx], mask, __ATOMIC_SEQ_CST);
        }
    }
}

RV_INLINE void vram_or_tile_range_m(aerovm_vm_core_t *m, uint32_t tile_start, uint32_t tile_end_incl) {
    uint32_t w_lo = tile_start >> 6;
    uint32_t w_hi = tile_end_incl >> 6;
    if (w_hi >= 64U) {
        w_hi = 63U;
    }
    for (uint32_t wi = w_lo; wi <= w_hi; wi++) {
        uint32_t b_lo = (wi == w_lo) ? (tile_start & 63U) : 0U;
        uint32_t b_hi = (wi == w_hi) ? (tile_end_incl & 63U) : 63U;
        uint32_t cnt = b_hi - b_lo + 1U;
        uint64_t mask = (cnt >= 64U) ? ~0ULL : (((1ULL << cnt) - 1ULL) << b_lo);
        if ((__atomic_load_n(&m->vram_dirty_tiles[wi], __ATOMIC_RELAXED) & mask) != mask) {
            __atomic_fetch_or(&m->vram_dirty_tiles[wi], mask, __ATOMIC_SEQ_CST);
        }
    }
}

RV_INLINE void vram_mark_pixel_dirty(aerovm_cpu_t *ctx, uint32_t pixel_idx) {
    aerovm_vm_core_t *m = ctx->machine;
    if (pixel_idx >= m->vram_scanout_pixels) {
        return;
    }
    uint32_t w = m->vram_w;
    uint32_t py = vram_div_w_m(m, pixel_idx);
    uint32_t px = pixel_idx - py * w;
    uint32_t tile_idx = (py >> 5) * m->vram_tiles_x + (px >> 5);
    vram_or_tile_bit_m(m, tile_idx);
    if (RV_UNLIKELY(__atomic_load_n(&m->vram_has_writes, __ATOMIC_RELAXED) == 0U)) {
        __atomic_store_n(&m->vram_has_writes, 1U, __ATOMIC_RELEASE);
    }
}

/* Marks all 32x32 tiles intersecting a 4 KiB VRAM page (1,024 pixels = 1..2 scanlines) with
 * ZERO integer division and minimal (often 0!) atomic operations. */
static void vram_mark_page_dirty_tiles_m(aerovm_vm_core_t *m, uint32_t vpage_4k) {
    uint32_t scanout = m->vram_scanout_pixels;
    uint32_t p_start = vpage_4k << 10;
    if (p_start >= scanout || m->vram_w == 0U || m->vram_tiles_x == 0U) {
        return;
    }
    uint32_t p_last = p_start + 1023U;
    if (p_last >= scanout) {
        p_last = scanout - 1U;
    }
    uint32_t w = m->vram_w;
    uint32_t tx = m->vram_tiles_x;
    uint32_t y0 = vram_div_w_m(m, p_start);
    uint32_t x0 = p_start - y0 * w;
    uint32_t y1 = vram_div_w_m(m, p_last);
    uint32_t x1 = p_last - y1 * w;
    uint32_t ty0 = y0 >> 5;
    uint32_t ty1 = y1 >> 5;

    for (uint32_t ty = ty0; ty <= ty1; ty++) {
        uint32_t row_base = ty * tx;
        uint32_t band_y0 = ty << 5;
        uint32_t band_y1 = band_y0 + 31U;
        uint32_t sy0 = (y0 > band_y0) ? y0 : band_y0;
        uint32_t sy1 = (y1 < band_y1) ? y1 : band_y1;
        if (sy0 == sy1) {
            uint32_t lx0 = (sy0 == y0) ? (x0 >> 5) : 0U;
            uint32_t lx1 = (sy1 == y1) ? (x1 >> 5) : (tx - 1U);
            vram_or_tile_range_m(m, row_base + lx0, row_base + lx1);
        } else if (sy1 == sy0 + 1U && sy0 == y0 && sy1 == y1) {
            uint32_t tx_hi_prev = x1 >> 5;
            uint32_t tx_lo_curr = x0 >> 5;
            if (tx_lo_curr <= tx_hi_prev + 1U) {
                vram_or_tile_range_m(m, row_base, row_base + tx - 1U);
            } else {
                vram_or_tile_range_m(m, row_base, row_base + tx_hi_prev);
                vram_or_tile_range_m(m, row_base + tx_lo_curr, row_base + tx - 1U);
            }
        } else {
            vram_or_tile_range_m(m, row_base, row_base + tx - 1U);
        }
    }

    if (RV_UNLIKELY(__atomic_load_n(&m->vram_has_writes, __ATOMIC_RELAXED) == 0U)) {
        __atomic_store_n(&m->vram_has_writes, 1U, __ATOMIC_RELEASE);
    }
}

/* Atomically invalidates only VRAM entries cached in softmmu_w across all 3 banks (< 2 us)
 * so the next frame's stores re-trigger QEMU dirty-page tracking cleanly without racing JIT! */
void rv64_softmmu_invalidate_vram_w(aerovm_cpu_t *ctx) {
    if (RV_UNLIKELY(ctx == NULL || ctx->machine == NULL || !ctx->softmmu_initialized)) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t vb1 = m->vram_base;
    uint64_t vb2 = m->vram_alias_base;
    uint64_t vsz = m->vram_size;
    if (vsz < 4096ULL || (vb1 == 0ULL && vb2 == 0ULL)) {
        return;
    }
    uint64_t max_off = vsz - 4096ULL;
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (!sc->valid) continue;
        uint8_t amask = __atomic_load_n(&sc->bank_alloc_mask, __ATOMIC_ACQUIRE);
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            if ((amask & (1U << b)) == 0U) continue;
            uint64_t mask = __atomic_load_n(&sc->w_dirty[b], __ATOMIC_ACQUIRE);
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
                    if ((cur_tag & RV_SOFTMMU_SLOW_BIT) != 0ULL) {
                        continue;
                    }
                    uint64_t pa = __atomic_load_n(&pa_tbl[idx], __ATOMIC_RELAXED);
                    bool is_vram = (vb1 != 0ULL && (pa - vb1) <= max_off) ||
                                   (vb2 != 0ULL && (pa - vb2) <= max_off);
                    if (is_vram) {
                        (void)__atomic_compare_exchange_n(&tbl[idx].tag, &cur_tag, RV_SOFTMMU_INVALID,
                                                          false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    }
                }
            }
        }
    }
}


/*
 * Thread-safe cross-hart SoftMMU (and optional JIT) flush barrier.
 * Never mutates another concurrently executing hart's SoftMMU/JIT tables directly: instead
 * enqueues smc_flush_all + RV_EXIT_FLAG_SMC and waits until every hart is either outside
 * run_hart_slice_core (in_slice == 0, guaranteeing flush on next entry) or has already drained
 * our target sequence number (smc_ack_seq >= target_seq).
 */
static void machine_sync_flush_all_harts(aerovm_vm_core_t *m, bool flush_jit) {
    if (m == NULL) {
        return;
    }
    if (m->num_harts <= 1U) {
        aerovm_cpu_t *h0 = m->harts[0];
        if (h0 != NULL && __atomic_load_n(&h0->in_slice, __ATOMIC_SEQ_CST) == 0U) {
            if (flush_jit) {
                rv64_jit_flush(h0);
            }
            rv64_softmmu_flush_all(h0);
            return;
        }
    }
    uint64_t target_seq[RV_MAX_HARTS];
    uint8_t flag_bit = flush_jit ? 1U : 2U;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        aerovm_cpu_t *hart = m->harts[h];
        target_seq[h] = 0ULL;
        if (hart == NULL) {
            continue;
        }
        while (__atomic_exchange_n(&hart->smc_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
        hart->smc_flush_all |= flag_bit;
        if (flush_jit) {
            hart->smc_inv_count = 0U;
        }
        uint64_t seq = hart->smc_req_seq + 1ULL;
        hart->smc_req_seq = seq;
        target_seq[h] = seq;
        __atomic_store_n(&hart->smc_lock, 0U, __ATOMIC_RELEASE);
        __atomic_fetch_or(&hart->async_exit_flags, RV_EXIT_FLAG_SMC, __ATOMIC_SEQ_CST);
    }
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        aerovm_cpu_t *hart = m->harts[h];
        if (hart == NULL || target_seq[h] == 0ULL) {
            continue;
        }
        uint32_t spins = 0U;
        while (__atomic_load_n(&hart->in_slice, __ATOMIC_SEQ_CST) != 0U &&
               __atomic_load_n(&hart->smc_ack_seq, __ATOMIC_ACQUIRE) < target_seq[h]) {
            if (++spins >= 256U) {
                rv_thread_yield();
            }
        }
    }
}

static void machine_flush_softmmu_all_harts(aerovm_vm_core_t *m) {
    machine_sync_flush_all_harts(m, false);
}

RV_INLINE uint64_t vram_read(const aerovm_cpu_t *ctx, uint64_t off, int width) {
    const uint8_t *base = ((const uint8_t *)ctx->machine->vram_pixels) + off;
    switch (width) {
        case 1: return (uint64_t)base[0];
        case 2: return (uint64_t)read_le16(base);
        case 4: return (uint64_t)read_le32(base);
        default: return read_le64(base);
    }
}

RV_INLINE void vram_write(aerovm_cpu_t *ctx, uint64_t off, int width, uint64_t val) {
    aerovm_vm_core_t *m = ctx->machine;
    uint8_t first_write = (__atomic_load_n(&m->vram_has_writes, __ATOMIC_RELAXED) == 0U) ? 1U : 0U;
    uint32_t scanout = m->vram_scanout_pixels;
    if (width == 4 && (off & 3ULL) == 0ULL) {
        uint32_t idx = (uint32_t)(off >> 2);
        uint32_t nv = (uint32_t)val;
        uint32_t ov = m->vram_pixels[idx];
        m->vram_pixels[idx] = nv;
        if (idx < scanout && (nv != ov || first_write != 0U)) {
            vram_mark_pixel_dirty(ctx, idx);
        }
        return;
    }
    if (width == 8 && (off & 3ULL) == 0ULL) {
        uint32_t idx0 = (uint32_t)(off >> 2);
        uint32_t lo = (uint32_t)val;
        uint32_t hi = (uint32_t)(val >> 32);
        uint32_t o0 = m->vram_pixels[idx0];
        uint32_t o1 = m->vram_pixels[idx0 + 1U];
        m->vram_pixels[idx0] = lo;
        m->vram_pixels[idx0 + 1U] = hi;
        bool d0 = (idx0 < scanout) && (lo != o0 || first_write != 0U);
        bool d1 = (idx0 + 1U < scanout) && (hi != o1 || first_write != 0U);
        if (d0 || d1) {
            uint32_t w = m->vram_w;
            uint32_t py0 = vram_div_w_m(m, idx0);
            uint32_t px0 = idx0 - py0 * w;
            if (d0) {
                vram_or_tile_bit_m(m, (py0 >> 5) * m->vram_tiles_x + (px0 >> 5));
            }
            if (d1) {
                uint32_t px1 = px0 + 1U;
                uint32_t py1 = py0;
                if (RV_UNLIKELY(px1 >= w)) {
                    px1 = 0U;
                    py1 = py0 + 1U;
                }
                if (!d0 || (px1 & 31U) == 0U) {
                    vram_or_tile_bit_m(m, (py1 >> 5) * m->vram_tiles_x + (px1 >> 5));
                }
            }
            if (RV_UNLIKELY(first_write != 0U)) {
                __atomic_store_n(&m->vram_has_writes, 1U, __ATOMIC_RELEASE);
            }
        }
        return;
    }

    /* 1-byte, 2-byte, or unaligned 4/8-byte store */
    uint32_t p_first = (uint32_t)(off >> 2);
    uint32_t p_last = (uint32_t)((off + (uint64_t)(width - 1)) >> 2);
    uint32_t saved[3];
    uint32_t p_count = p_last - p_first + 1U;
    for (uint32_t i = 0U; i < p_count; i++) {
        saved[i] = m->vram_pixels[p_first + i];
    }
    uint8_t *dst = ((uint8_t *)m->vram_pixels) + off;
    for (int i = 0; i < width; i++) {
        dst[i] = (uint8_t)((val >> (i * 8)) & 0xFFULL);
    }
    for (uint32_t i = 0U; i < p_count; i++) {
        uint32_t pi = p_first + i;
        if (pi < scanout && (m->vram_pixels[pi] != saved[i] || first_write != 0U)) {
            vram_mark_pixel_dirty(ctx, pi);
            first_write = 0U;
        }
    }
}

static void vram_destroy_m(aerovm_vm_core_t *m) {
    if (m == NULL) {
        return;
    }
    bool had_vram = (m->vram_pixels != NULL || m->vram_size != 0ULL);
    __atomic_store_n(&m->vram_size, 0ULL, __ATOMIC_SEQ_CST);
    if (had_vram) {
        machine_flush_softmmu_all_harts(m);
    }
    free(m->vram_pixels);
    m->vram_pixels = NULL;
    m->vram_base = 0ULL;
    m->vram_alias_base = 0ULL;
    m->vram_w = 0U;
    m->vram_h = 0U;
    m->vram_scanout_pixels = 0U;
    m->vram_tiles_x = 0U;
    m->vram_tiles_y = 0U;
    m->vram_w_recip_mul = 0ULL;
    memset(m->vram_dirty_tiles, 0, sizeof(m->vram_dirty_tiles));
    memset(m->vram_dirty_pages, 0, sizeof(m->vram_dirty_pages));
    __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_has_writes, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_RELEASE);
}

/* ============================================================================
 * Sparse 64 KiB PFlash0/PFlash1 Read-Array Mirror (Zero VM-Exit Read & XIP)
 * ========================================================================== */

static void pflash_destroy_slot_m(aerovm_vm_core_t *m, uint32_t slot) {
    if (m == NULL || slot >= RV_MAX_PFLASH_SLOTS) {
        return;
    }
    rv64_pflash_slot_t *pf = &m->pflash[slot];
    bool had_mapping = (pf->size != 0ULL);
    bool had_jit_tb = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
    __atomic_store_n(&pf->array_mode, 0U, __ATOMIC_SEQ_CST);
    pf->size = 0ULL;
    pf->base = 0ULL;
    if (had_mapping || had_jit_tb) {
        machine_sync_flush_all_harts(m, had_jit_tb);
    }
    if (pf->chunks_64k != NULL) {
        for (uint32_t i = 0U; i < pf->num_chunks; i++) {
            free(pf->chunks_64k[i]);
        }
        free(pf->chunks_64k);
        pf->chunks_64k = NULL;
    }
    free(pf->default_fill);
    pf->default_fill = NULL;
    pf->num_chunks = 0U;
    pf->has_jit_tb = 0U;
}

static void pflash_destroy_all_m(aerovm_vm_core_t *m) {
    if (m == NULL) {
        return;
    }
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        pflash_destroy_slot_m(m, s);
    }
}

const uint8_t *rv64_pflash_resolve_read_page(const aerovm_cpu_t *ctx, uint64_t pa_page,
                                             uint32_t *out_slot, uint32_t *out_page_4k) {
    const aerovm_vm_core_t *m = ctx->machine;
    pa_page &= ~0xFFFULL;
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        const rv64_pflash_slot_t *pf = &m->pflash[s];
        if (pf->size < 4096ULL || __atomic_load_n(&pf->array_mode, __ATOMIC_ACQUIRE) == 0U ||
            pf->chunks_64k == NULL || pf->default_fill == NULL) {
            continue;
        }
        uint64_t off = pa_page - pf->base;
        if (off > pf->size - 4096ULL) {
            continue;
        }
        uint32_t chunk_idx = (uint32_t)(off >> RV_PFLASH_CHUNK_SHIFT);
        if (RV_UNLIKELY(chunk_idx >= pf->num_chunks)) {
            continue;
        }
        if (out_slot != NULL) {
            *out_slot = s;
        }
        if (out_page_4k != NULL) {
            *out_page_4k = (uint32_t)(off >> 12);
        }
        const uint8_t *chunk = __atomic_load_n(&pf->chunks_64k[chunk_idx], __ATOMIC_ACQUIRE);
        if (chunk != NULL) {
            return chunk + (off & 0xF000ULL);
        }
        return (pf->default_fill[chunk_idx] == 0U) ? k_pflash_zero_page : k_pflash_ff_page;
    }
    return NULL;
}

RV_INLINE const uint8_t *pflash_resolve_read_page(const aerovm_cpu_t *ctx, uint64_t pa_page) {
    return rv64_pflash_resolve_read_page(ctx, pa_page, NULL, NULL);
}

RV_INLINE bool pflash_read_phys(const aerovm_cpu_t *ctx, uint64_t pa, int width, uint64_t *out_val) {
    const aerovm_vm_core_t *m = ctx->machine;
    uint64_t uwidth = (uint64_t)(uint32_t)width;
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        const rv64_pflash_slot_t *pf = &m->pflash[s];
        if (pf->size < uwidth || __atomic_load_n(&pf->array_mode, __ATOMIC_ACQUIRE) == 0U ||
            pf->chunks_64k == NULL || pf->default_fill == NULL) {
            continue;
        }
        uint64_t off = pa - pf->base;
        if (off > pf->size - uwidth) {
            continue;
        }
        uint32_t page_off = (uint32_t)(off & 0xFFFULL);
        if (RV_LIKELY(page_off <= (uint32_t)(4096 - width))) {
            uint32_t chunk_idx = (uint32_t)(off >> RV_PFLASH_CHUNK_SHIFT);
            const uint8_t *chunk = __atomic_load_n(&pf->chunks_64k[chunk_idx], __ATOMIC_ACQUIRE);
            const uint8_t *pg = (chunk != NULL)
                ? (chunk + (off & 0xF000ULL))
                : ((pf->default_fill[chunk_idx] == 0U) ? k_pflash_zero_page : k_pflash_ff_page);
            switch (width) {
                case 1: *out_val = (uint64_t)pg[page_off]; break;
                case 2: *out_val = (uint64_t)read_le16(pg + page_off); break;
                case 4: *out_val = (uint64_t)read_le32(pg + page_off); break;
                default: *out_val = read_le64(pg + page_off); break;
            }
            return true;
        }
        uint64_t raw = 0ULL;
        for (int i = 0; i < width; i++) {
            uint64_t o = off + (uint64_t)i;
            uint32_t ci = (uint32_t)(o >> RV_PFLASH_CHUNK_SHIFT);
            const uint8_t *ch = __atomic_load_n(&pf->chunks_64k[ci], __ATOMIC_ACQUIRE);
            uint8_t b = (ch != NULL) ? ch[o & RV_PFLASH_CHUNK_MASK] : pf->default_fill[ci];
            raw |= ((uint64_t)b) << (i * 8);
        }
        *out_val = raw;
        return true;
    }
    return false;
}

RV_INLINE uint8_t *ram_get_or_alloc_page_m(aerovm_vm_core_t *m, aerovm_cpu_t *ctx, uint32_t page_idx) {
    uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
    if (RV_UNLIKELY(page == NULL)) {
        uint8_t *fresh = (uint8_t *)calloc(1U, RV_RAM_PAGE_SIZE);
        if (fresh == NULL) {
            return NULL;
        }
        uint8_t *expected = NULL;
        if (__atomic_compare_exchange_n(&m->pages[page_idx], &expected, fresh, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            page = fresh;
            if (m->num_harts == 1U && ctx != NULL) {
                softmmu_on_zero_page_alloc(ctx);
            }
        } else {
            free(fresh);
            page = expected;
        }
    }
    return page;
}

RV_INLINE uint8_t *ram_get_or_alloc_page(aerovm_cpu_t *ctx, uint32_t page_idx) {
    return ram_get_or_alloc_page_m(ctx->machine, ctx, page_idx);
}

RV_INLINE uint8_t ram_read_u8_off_m(const aerovm_vm_core_t *m, uint64_t off) {
    const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
    return page ? page[off & RV_RAM_PAGE_MASK] : 0U;
}

RV_INLINE uint8_t ram_read_u8_off(const aerovm_cpu_t *ctx, uint64_t off) {
    return ram_read_u8_off_m(ctx->machine, off);
}

RV_INLINE void ram_write_u8_off(aerovm_cpu_t *ctx, uint64_t off, uint8_t val) {
    uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
    if (RV_LIKELY(page != NULL)) {
        page[off & RV_RAM_PAGE_MASK] = val;
        rv64_jit_smc_write_range(ctx, off, 1U);
    }
}

RV_INLINE uint16_t ram_read_u16_off_m(const aerovm_vm_core_t *m, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 2U)) {
        const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        return page ? read_le16(page + page_off) : 0U;
    }
    return (uint16_t)((uint16_t)ram_read_u8_off_m(m, off) |
                      ((uint16_t)ram_read_u8_off_m(m, off + 1ULL) << 8));
}

RV_INLINE uint16_t ram_read_u16_off(const aerovm_cpu_t *ctx, uint64_t off) {
    return ram_read_u16_off_m(ctx->machine, off);
}

RV_INLINE uint32_t ram_read_u32_off_m(const aerovm_vm_core_t *m, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 4U)) {
        const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        return page ? read_le32(page + page_off) : 0U;
    }
    return (uint32_t)ram_read_u8_off_m(m, off) |
           ((uint32_t)ram_read_u8_off_m(m, off + 1ULL) << 8) |
           ((uint32_t)ram_read_u8_off_m(m, off + 2ULL) << 16) |
           ((uint32_t)ram_read_u8_off_m(m, off + 3ULL) << 24);
}

RV_INLINE uint32_t ram_read_u32_off(const aerovm_cpu_t *ctx, uint64_t off) {
    return ram_read_u32_off_m(ctx->machine, off);
}

RV_INLINE uint64_t ram_read_u64_off_m(const aerovm_vm_core_t *m, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 8U)) {
        const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        return page ? read_le64(page + page_off) : 0ULL;
    }
    uint64_t r = 0ULL;
    for (uint32_t i = 0; i < 8U; i++) {
        r |= ((uint64_t)ram_read_u8_off_m(m, off + (uint64_t)i)) << (i * 8U);
    }
    return r;
}

RV_INLINE uint64_t ram_read_u64_off(const aerovm_cpu_t *ctx, uint64_t off) {
    return ram_read_u64_off_m(ctx->machine, off);
}

RV_INLINE void ram_write_u16_off(aerovm_cpu_t *ctx, uint64_t off, uint16_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 2U)) {
        uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le16(page + page_off, val);
            rv64_jit_smc_write_range(ctx, off, 2U);
        }
        return;
    }
    ram_write_u8_off(ctx, off, (uint8_t)(val & 0xFFU));
    ram_write_u8_off(ctx, off + 1ULL, (uint8_t)(val >> 8));
}

RV_INLINE void ram_write_u32_off(aerovm_cpu_t *ctx, uint64_t off, uint32_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 4U)) {
        uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le32(page + page_off, val);
            rv64_jit_smc_write_range(ctx, off, 4U);
        }
        return;
    }
    ram_write_u8_off(ctx, off, (uint8_t)(val & 0xFFU));
    ram_write_u8_off(ctx, off + 1ULL, (uint8_t)((val >> 8) & 0xFFU));
    ram_write_u8_off(ctx, off + 2ULL, (uint8_t)((val >> 16) & 0xFFU));
    ram_write_u8_off(ctx, off + 3ULL, (uint8_t)((val >> 24) & 0xFFU));
}

RV_INLINE void ram_write_u64_off(aerovm_cpu_t *ctx, uint64_t off, uint64_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 8U)) {
        uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le64(page + page_off, val);
            rv64_jit_smc_write_range(ctx, off, 8U);
        }
        return;
    }
    for (uint32_t i = 0; i < 8U; i++) {
        ram_write_u8_off(ctx, off + (uint64_t)i, (uint8_t)((val >> (i * 8U)) & 0xFFU));
    }
}

RV_INLINE void ram_write_u8_off_m(aerovm_vm_core_t *m, uint64_t off, uint8_t val) {
    uint8_t *page = ram_get_or_alloc_page_m(m, (m->num_harts == 1U) ? m->harts[0] : NULL,
                                            (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
    if (RV_LIKELY(page != NULL)) {
        page[off & RV_RAM_PAGE_MASK] = val;
        rv64_jit_smc_write_range_machine(m, off, 1U);
    }
}

RV_INLINE void ram_write_u16_off_m(aerovm_vm_core_t *m, uint64_t off, uint16_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 2U)) {
        uint8_t *page = ram_get_or_alloc_page_m(m, (m->num_harts == 1U) ? m->harts[0] : NULL,
                                                (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le16(page + page_off, val);
            rv64_jit_smc_write_range_machine(m, off, 2U);
        }
        return;
    }
    ram_write_u8_off_m(m, off, (uint8_t)(val & 0xFFU));
    ram_write_u8_off_m(m, off + 1ULL, (uint8_t)(val >> 8));
}

RV_INLINE void ram_write_u32_off_m(aerovm_vm_core_t *m, uint64_t off, uint32_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 4U)) {
        uint8_t *page = ram_get_or_alloc_page_m(m, (m->num_harts == 1U) ? m->harts[0] : NULL,
                                                (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le32(page + page_off, val);
            rv64_jit_smc_write_range_machine(m, off, 4U);
        }
        return;
    }
    ram_write_u8_off_m(m, off, (uint8_t)(val & 0xFFU));
    ram_write_u8_off_m(m, off + 1ULL, (uint8_t)((val >> 8) & 0xFFU));
    ram_write_u8_off_m(m, off + 2ULL, (uint8_t)((val >> 16) & 0xFFU));
    ram_write_u8_off_m(m, off + 3ULL, (uint8_t)((val >> 24) & 0xFFU));
}

RV_INLINE void ram_write_u64_off_m(aerovm_vm_core_t *m, uint64_t off, uint64_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 8U)) {
        uint8_t *page = ram_get_or_alloc_page_m(m, (m->num_harts == 1U) ? m->harts[0] : NULL,
                                                (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le64(page + page_off, val);
            rv64_jit_smc_write_range_machine(m, off, 8U);
        }
        return;
    }
    for (uint32_t i = 0; i < 8U; i++) {
        ram_write_u8_off_m(m, off + (uint64_t)i, (uint8_t)((val >> (i * 8U)) & 0xFFU));
    }
}

RV_INLINE bool ram_page_in_cow_m(const aerovm_vm_core_t *m, const uint8_t *page) {
    if (m == NULL || m->ram_cow_base == NULL || page == NULL) {
        return false;
    }
    uintptr_t p = (uintptr_t)page;
    uintptr_t base = (uintptr_t)m->ram_cow_base;
    return p >= base && p - base < (uintptr_t)m->ram_cow_len;
}

static void ram_cow_release_m(aerovm_vm_core_t *m) {
#if !defined(_WIN32)
    if (m != NULL && m->ram_cow_base != NULL) {
        munmap(m->ram_cow_base, m->ram_cow_len);
    }
#endif
    if (m != NULL) {
        m->ram_cow_base = NULL;
        m->ram_cow_len = 0U;
    }
}

static void ram_clear_m(aerovm_vm_core_t *m) {
    if (m == NULL) {
        return;
    }
    if (m->pages != NULL) {
        for (uint32_t i = 0; i < m->page_count; i++) {
            uint8_t *page = __atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE);
            if (page != NULL) {
                if (!ram_page_in_cow_m(m, page)) {
                    free(page);
                }
                __atomic_store_n(&m->pages[i], NULL, __ATOMIC_RELEASE);
            }
        }
    }
    ram_cow_release_m(m);
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL) {
            tlb_flush(m->harts[h]);
            rv64_jit_flush(m->harts[h]);
        }
    }
    if (m->smc_code_page_4k != NULL && m->smc_code_page_4k_len > 0U) {
        memset(m->smc_code_page_4k, 0, (size_t)m->smc_code_page_4k_len * sizeof(uint64_t));
    }
    if (m->smp_res_page_4k != NULL && m->smc_code_page_4k_len > 0U) {
        memset(m->smp_res_page_4k, 0, (size_t)m->smc_code_page_4k_len * sizeof(uint64_t));
    }
    if (m->smp_w_slot_4k != NULL && m->smc_code_page_4k_len > 0U) {
        memset(m->smp_w_slot_4k, 0xFF, (size_t)m->smc_code_page_4k_len * sizeof(uint64_t));
    }
    __atomic_store_n(&m->smp_res_active_count, 0U, __ATOMIC_RELEASE);
}


/* ============================================================================
 * Auxiliary Physical Memory Slots (BootROM / SRAM / L2-LIM)
 * ========================================================================== */

static inline rv64_aux_mem_slot_t *aux_mem_find_m(aerovm_vm_core_t *m, uint64_t phys_addr, uint64_t len) {
    if (RV_LIKELY(m == NULL || m->aux_mem_count == 0U)) {
        return NULL;
    }
    for (uint32_t i = 0U; i < m->aux_mem_count; ++i) {
        rv64_aux_mem_slot_t *sl = &m->aux_mem[i];
        if (sl->data != NULL && sl->size >= len &&
            phys_addr >= sl->base && (phys_addr - sl->base) <= (sl->size - len)) {
            return sl;
        }
    }
    return NULL;
}

static inline const rv64_aux_mem_slot_t *aux_mem_find_const_m(const aerovm_vm_core_t *m, uint64_t phys_addr, uint64_t len) {
    if (RV_LIKELY(m == NULL || m->aux_mem_count == 0U)) {
        return NULL;
    }
    for (uint32_t i = 0U; i < m->aux_mem_count; ++i) {
        const rv64_aux_mem_slot_t *sl = &m->aux_mem[i];
        if (sl->data != NULL && sl->size >= len &&
            phys_addr >= sl->base && (phys_addr - sl->base) <= (sl->size - len)) {
            return sl;
        }
    }
    return NULL;
}

static inline uint8_t *aux_mem_resolve_page_m(aerovm_vm_core_t *m, uint64_t pa_page_base, bool for_write) {
    rv64_aux_mem_slot_t *sl = aux_mem_find_m(m, pa_page_base, 4096ULL);
    if (sl == NULL) {
        return NULL;
    }
    if (for_write) {
        if (sl->read_only != 0U || __atomic_load_n(&sl->has_jit_tb, __ATOMIC_ACQUIRE) != 0U) {
            return NULL;
        }
    }
    return sl->data + (pa_page_base - sl->base);
}

static inline void aux_mem_flush_jit_m(aerovm_vm_core_t *m, rv64_aux_mem_slot_t *sl) {
    uint64_t mask = __atomic_load_n(&sl->has_jit_tb, __ATOMIC_ACQUIRE);
    if (mask == 0ULL || m == NULL) {
        return;
    }
    for (uint32_t h = 0U; h < m->num_harts && h < 64U; ++h) {
        if (((mask >> h) & 1ULL) != 0ULL && m->harts[h] != NULL) {
            rv64_jit_flush(m->harts[h]);
        }
    }
}

const uint8_t *rv64_aux_mem_resolve_exec_page(aerovm_cpu_t *ctx, uint64_t pa_page_base,
                                              uint32_t *out_slot, uint32_t *out_page_4k) {
    if (ctx == NULL || ctx->machine == NULL || ctx->machine->aux_mem_count == 0U) {
        return NULL;
    }
    aerovm_vm_core_t *m = ctx->machine;
    for (uint32_t i = 0U; i < m->aux_mem_count; ++i) {
        rv64_aux_mem_slot_t *sl = &m->aux_mem[i];
        if (sl->data != NULL && sl->size >= 4096ULL &&
            pa_page_base >= sl->base && (pa_page_base - sl->base) <= (sl->size - 4096ULL)) {
            uint64_t off = pa_page_base - sl->base;
            uint64_t bit = 1ULL << ctx->hart_id;
            uint64_t prev = __atomic_fetch_or(&sl->has_jit_tb, bit, __ATOMIC_SEQ_CST);
            if (sl->read_only == 0U && prev == 0ULL) {
                /* Drop any fast-path softmmu_w entry on writable SRAM so future stores trap to SMC check */
                for (uint32_t h = 0U; h < m->num_harts; ++h) {
                    if (m->harts[h] != NULL) {
                        rv64_softmmu_flush_all(m->harts[h]);
                    }
                }
            }
            if (out_slot != NULL) *out_slot = i;
            if (out_page_4k != NULL) *out_page_4k = (uint32_t)(off >> 12);
            return sl->data + off;
        }
    }
    return NULL;
}

static void aux_mem_destroy_all_m(aerovm_vm_core_t *m) {
    if (m == NULL) return;
    for (uint32_t i = 0U; i < RV_MAX_AUX_MEM_SLOTS; ++i) {
        free(m->aux_mem[i].data);
        memset(&m->aux_mem[i], 0, sizeof(m->aux_mem[i]));
    }
    m->aux_mem_count = 0U;
}

#endif /* AEROVM_CORE_APERTURES_H */

#ifndef AEROVM_RV64_RVV_MEM_INT_H
#define AEROVM_RV64_RVV_MEM_INT_H

/* ============================================================================
 * RVV 1.0 Vector Execution Unit (VLEN = 128, ELEN = 64 — Exact VectorUnit.java Parity)
 * ========================================================================== */

RV_INLINE uint8_t vec_read_byte(const aerovm_cpu_t *ctx, uint32_t base_reg, uint32_t byte_off) {
    uint32_t reg = base_reg + (byte_off >> 4);
    uint32_t off = byte_off & 15U;
    uint64_t w = ctx->vregs[(reg << 1) + (off >> 3)];
    return (uint8_t)((w >> ((off & 7U) << 3)) & 0xFFULL);
}

RV_INLINE void vec_write_byte(aerovm_cpu_t *ctx, uint32_t base_reg, uint32_t byte_off, uint8_t val) {
    uint32_t reg = base_reg + (byte_off >> 4);
    uint32_t off = byte_off & 15U;
    uint32_t idx = (reg << 1) + (off >> 3);
    uint32_t sh = (off & 7U) << 3;
    ctx->vregs[idx] = (ctx->vregs[idx] & ~(0xFFULL << sh)) | ((uint64_t)val << sh);
}

RV_INLINE uint64_t vec_get_elem_u(const aerovm_cpu_t *ctx, uint32_t base_reg, uint32_t elem_idx, uint32_t sew_bytes) {
    uint32_t byte_off = elem_idx * sew_bytes;
    uint32_t reg = base_reg + (byte_off >> 4);
    uint32_t off = byte_off & 15U;
    uint64_t w = ctx->vregs[(reg << 1) + (off >> 3)];
    uint32_t sh = (off & 7U) << 3;
    if (sew_bytes == 1U) return (w >> sh) & 0xFFULL;
    if (sew_bytes == 2U) return (w >> sh) & 0xFFFFULL;
    if (sew_bytes == 4U) return (w >> sh) & 0xFFFFFFFFULL;
    return w;
}

RV_INLINE int64_t vec_sign_extend(uint64_t val, uint32_t sew_bytes) {
    if (sew_bytes == 1U) return (int64_t)(int8_t)val;
    if (sew_bytes == 2U) return (int64_t)(int16_t)val;
    if (sew_bytes == 4U) return (int64_t)(int32_t)val;
    return (int64_t)val;
}

RV_INLINE uint64_t vec_mask_sew(uint64_t val, uint32_t sew_bytes) {
    if (sew_bytes == 1U) return val & 0xFFULL;
    if (sew_bytes == 2U) return val & 0xFFFFULL;
    if (sew_bytes == 4U) return val & 0xFFFFFFFFULL;
    return val;
}

RV_INLINE int64_t vec_get_elem_s(const aerovm_cpu_t *ctx, uint32_t base_reg, uint32_t elem_idx, uint32_t sew_bytes) {
    return vec_sign_extend(vec_get_elem_u(ctx, base_reg, elem_idx, sew_bytes), sew_bytes);
}

RV_INLINE void vec_set_elem(aerovm_cpu_t *ctx, uint32_t base_reg, uint32_t elem_idx, uint32_t sew_bytes, uint64_t val) {
    uint32_t byte_off = elem_idx * sew_bytes;
    uint32_t reg = base_reg + (byte_off >> 4);
    uint32_t off = byte_off & 15U;
    uint32_t idx = (reg << 1) + (off >> 3);
    uint32_t sh = (off & 7U) << 3;
    if (sew_bytes == 1U) {
        ctx->vregs[idx] = (ctx->vregs[idx] & ~(0xFFULL << sh)) | ((val & 0xFFULL) << sh);
    } else if (sew_bytes == 2U) {
        ctx->vregs[idx] = (ctx->vregs[idx] & ~(0xFFFFULL << sh)) | ((val & 0xFFFFULL) << sh);
    } else if (sew_bytes == 4U) {
        ctx->vregs[idx] = (ctx->vregs[idx] & ~(0xFFFFFFFFULL << sh)) | ((val & 0xFFFFFFFFULL) << sh);
    } else {
        ctx->vregs[idx] = val;
    }
}

RV_INLINE void vec_buf_set_elem(uint64_t *buf, uint32_t elem_idx, uint32_t sew_bytes, uint64_t val) {
    uint32_t byte_off = elem_idx * sew_bytes;
    uint32_t idx = byte_off >> 3;
    uint32_t sh = (byte_off & 7U) << 3;
    if (sew_bytes == 1U) {
        buf[idx] = (buf[idx] & ~(0xFFULL << sh)) | ((val & 0xFFULL) << sh);
    } else if (sew_bytes == 2U) {
        buf[idx] = (buf[idx] & ~(0xFFFFULL << sh)) | ((val & 0xFFFFULL) << sh);
    } else if (sew_bytes == 4U) {
        buf[idx] = (buf[idx] & ~(0xFFFFFFFFULL << sh)) | ((val & 0xFFFFFFFFULL) << sh);
    } else {
        buf[idx] = val;
    }
}

RV_INLINE bool vec_get_mask_bit(const aerovm_cpu_t *ctx, uint32_t mask_reg, uint32_t elem_idx) {
    uint64_t w = ctx->vregs[(mask_reg << 1) + (elem_idx >> 6)];
    return ((w >> (elem_idx & 63U)) & 1ULL) != 0ULL;
}

RV_INLINE void vec_set_mask_bit(uint64_t mask_buf[2], uint32_t elem_idx, bool bit) {
    uint32_t wi = elem_idx >> 6;
    uint64_t m = 1ULL << (elem_idx & 63U);
    if (bit) {
        mask_buf[wi] |= m;
    } else {
        mask_buf[wi] &= ~m;
    }
}

static bool vec_decode_vtype(uint64_t vtype, uint32_t *out_sew_shift, int32_t *out_lmul_s,
                             uint32_t *out_vlmax, uint32_t *out_nreg) {
    if ((vtype & ~0xFFULL) != 0ULL) {
        return false;
    }
    uint32_t vlmul = (uint32_t)(vtype & 0x7ULL);
    uint32_t vsew = (uint32_t)((vtype >> 3) & 0x7ULL);
    if (vlmul == 4U || vsew > 3U) {
        return false;
    }
    int32_t lmul_s = ((vlmul & 4U) != 0U) ? ((int32_t)vlmul - 8) : (int32_t)vlmul;
    if (lmul_s < (int32_t)vsew - 3) {
        return false;
    }
    *out_sew_shift = vsew;
    *out_lmul_s = lmul_s;
    *out_vlmax = 1U << (uint32_t)(4 + lmul_s - (int32_t)vsew);
    *out_nreg = (lmul_s > 0) ? (1U << (uint32_t)lmul_s) : 1U;
    return true;
}

RV_INLINE int vec_width_to_eew_shift(uint32_t width) {
    if (width == 0U) return 0;
    if (width == 5U) return 1;
    if (width == 6U) return 2;
    if (width == 7U) return 3;
    return -1;
}

RV_INLINE bool vec_aligned_group(uint32_t reg, uint32_t nreg) {
    return (reg & (nreg - 1U)) == 0U && (reg + nreg) <= 32U;
}

RV_INLINE bool vec_ranges_overlap(uint32_t a_start, uint32_t a_len, uint32_t b_start, uint32_t b_len) {
    return a_start < (b_start + b_len) && b_start < (a_start + a_len);
}

static bool vec_mem_read(aerovm_cpu_t *ctx, uint64_t va, uint32_t width, uint64_t *out_val,
                         uint64_t *trap_cause, uint64_t *trap_tval) {
    bool xlate = needs_data_translation(ctx);
    uint64_t pa = va;
    uint8_t *hp = NULL;

    if (xlate) {
        uint32_t page_off = (uint32_t)(va & 0xFFFULL);
        if (RV_LIKELY(page_off <= (4096U - width))) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, trap_cause, trap_tval))) {
                return false;
            }
            if (RV_LIKELY(hp != NULL)) {
                if (width == 1U)      *out_val = hp[page_off];
                else if (width == 2U) *out_val = read_le16(hp + page_off);
                else if (width == 4U) *out_val = read_le32(hp + page_off);
                else                  *out_val = read_le64(hp + page_off);
                return true;
            }
        } else {
            uint64_t pas[8];
            for (uint32_t i = 0U; i < width; i++) {
                if (RV_UNLIKELY(!mmu_translate(ctx, va + (uint64_t)i, RV_ACC_LOAD, &pas[i], NULL, trap_cause, trap_tval))) {
                    return false;
                }
            }
            uint64_t raw = 0ULL;
            for (uint32_t i = 0U; i < width; i++) {
                uint8_t b;
                uint64_t voff = 0ULL;
                if (ram_in_bounds(ctx, pas[i], 1ULL)) {
                    b = ram_read_u8_off(ctx, ram_gpa_offset_fast_m(ctx->machine, pas[i]));
                } else if (vram_resolve_offset(ctx, pas[i], 1ULL, &voff)) {
                    b = (uint8_t)vram_read(ctx, voff, 1);
                } else {
                    const uint8_t *pf_pg = pflash_resolve_read_page(ctx, pas[i] & ~0xFFFULL);
                    if (pf_pg == NULL) {
                        *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
                        *trap_tval = pas[i];
                        return false;
                    }
                    b = pf_pg[pas[i] & 0xFFFULL];
                }
                raw |= ((uint64_t)b) << (i * 8U);
            }
            *out_val = raw;
            return true;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        uint64_t off = ram_gpa_offset_fast_m(ctx->machine, pa);
        if (width == 1U)      *out_val = ram_read_u8_off(ctx, off);
        else if (width == 2U) *out_val = ram_read_u16_off(ctx, off);
        else if (width == 4U) *out_val = ram_read_u32_off(ctx, off);
        else                  *out_val = ram_read_u64_off(ctx, off);
        return true;
    }
    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)width, &voff)) {
            *out_val = vram_read(ctx, voff, (int)width);
            return true;
        }
    }
    {
        uint64_t pf_val = 0ULL;
        if (pflash_read_phys(ctx, pa, (int)width, &pf_val)) {
            *out_val = pf_val;
            return true;
        }
    }
    *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
    *trap_tval = pa;
    return false;
}

static bool vec_mem_write(aerovm_cpu_t *ctx, uint64_t va, uint32_t width, uint64_t val,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    bool xlate = needs_data_translation(ctx);
    uint64_t pa = va;
    uint8_t *hp = NULL;

    if (xlate) {
        uint32_t page_off = (uint32_t)(va & 0xFFFULL);
        if (RV_LIKELY(page_off <= (4096U - width))) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, trap_cause, trap_tval))) {
                return false;
            }
            if (RV_LIKELY(hp != NULL)) {
                invalidate_reservation(ctx, pa, (uint64_t)width);
                if (width == 1U)      hp[page_off] = (uint8_t)val;
                else if (width == 2U) write_le16(hp + page_off, (uint16_t)val);
                else if (width == 4U) write_le32(hp + page_off, (uint32_t)val);
                else                  write_le64(hp + page_off, val);
                rv64_jit_smc_write_range(ctx, ram_gpa_offset_fast_m(ctx->machine, pa), width);
                return true;
            }
        } else {
            uint64_t pas[8];
            for (uint32_t i = 0U; i < width; i++) {
                if (RV_UNLIKELY(!mmu_translate(ctx, va + (uint64_t)i, RV_ACC_STORE, &pas[i], NULL, trap_cause, trap_tval))) {
                    return false;
                }
                if (!ram_in_bounds(ctx, pas[i], 1ULL) && !vram_in_bounds(ctx, pas[i], 1ULL)) {
                    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                    *trap_tval = pas[i];
                    return false;
                }
            }
            for (uint32_t i = 0U; i < width; i++) {
                invalidate_reservation(ctx, pas[i], 1ULL);
                uint8_t b = (uint8_t)((val >> (i * 8U)) & 0xFFULL);
                if (ram_in_bounds(ctx, pas[i], 1ULL)) {
                    ram_write_u8_off(ctx, ram_gpa_offset_fast_m(ctx->machine, pas[i]), b);
                } else {
                    uint64_t voff = 0ULL;
                    (void)vram_resolve_offset(ctx, pas[i], 1ULL, &voff);
                    vram_write(ctx, voff, 1, (uint64_t)b);
                }
            }
            return true;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        invalidate_reservation(ctx, pa, (uint64_t)width);
        uint64_t off = ram_gpa_offset_fast_m(ctx->machine, pa);
        if (width == 1U)      ram_write_u8_off(ctx, off, (uint8_t)val);
        else if (width == 2U) ram_write_u16_off(ctx, off, (uint16_t)val);
        else if (width == 4U) ram_write_u32_off(ctx, off, (uint32_t)val);
        else                  ram_write_u64_off(ctx, off, val);
        return true;
    }
    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)width, &voff)) {
            invalidate_reservation(ctx, pa, (uint64_t)width);
            vram_write(ctx, voff, (int)width, val);
            return true;
        }
    }
    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
    *trap_tval = pa;
    return false;
}

static bool vec_try_bulk_read(aerovm_cpu_t *ctx, uint64_t va, uint32_t total_bytes, uint8_t *dst) {
    if (total_bytes == 0U) {
        return true;
    }
    uint32_t page_off = (uint32_t)(va & 0xFFFULL);
    if (RV_UNLIKELY(page_off + total_bytes > 4096U)) {
        return false;
    }
    uint64_t pa = va;
    uint8_t *hp = NULL;
    if (needs_data_translation(ctx)) {
        uint64_t dtc = 0ULL;
        uint64_t dtv = 0ULL;
        if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &dtc, &dtv))) {
            return false;
        }
        if (RV_LIKELY(hp != NULL)) {
            memcpy(dst, hp + page_off, total_bytes);
            return true;
        }
    }
    aerovm_vm_core_t *m = ctx->machine;
    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)total_bytes))) {
        uint64_t ram_off = ram_gpa_offset_fast_m(m, pa);
        if (RV_LIKELY((ram_off & RV_RAM_PAGE_MASK) + (uint64_t)total_bytes <= RV_RAM_PAGE_SIZE)) {
            const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
            if (RV_LIKELY(page != NULL)) {
                memcpy(dst, page + (ram_off & RV_RAM_PAGE_MASK), total_bytes);
            } else {
                memset(dst, 0, total_bytes);
            }
            return true;
        }
    }
    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)total_bytes, &voff)) {
            memcpy(dst, ((const uint8_t *)m->vram_pixels) + voff, total_bytes);
            return true;
        }
    }
    {
        const uint8_t *pf_pg = pflash_resolve_read_page(ctx, pa & ~0xFFFULL);
        if (pf_pg != NULL) {
            memcpy(dst, pf_pg + (pa & 0xFFFULL), total_bytes);
            return true;
        }
    }
    return false;
}

static bool vec_try_bulk_write(aerovm_cpu_t *ctx, uint64_t va, uint32_t total_bytes, const uint8_t *src) {
    if (total_bytes == 0U) {
        return true;
    }
    uint32_t page_off = (uint32_t)(va & 0xFFFULL);
    if (RV_UNLIKELY(page_off + total_bytes > 4096U)) {
        return false;
    }
    uint64_t pa = va;
    uint8_t *hp = NULL;
    aerovm_vm_core_t *m = ctx->machine;
    if (needs_data_translation(ctx)) {
        uint64_t dtc = 0ULL;
        uint64_t dtv = 0ULL;
        if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, &dtc, &dtv))) {
            return false;
        }
        if (RV_LIKELY(hp != NULL)) {
            invalidate_reservation(ctx, pa, (uint64_t)total_bytes);
            memcpy(hp + page_off, src, total_bytes);
            rv64_jit_smc_write_range(ctx, ram_gpa_offset_fast_m(m, pa), total_bytes);
            return true;
        }
    }
    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)total_bytes))) {
        uint64_t ram_off = ram_gpa_offset_fast_m(m, pa);
        if (RV_LIKELY((ram_off & RV_RAM_PAGE_MASK) + (uint64_t)total_bytes <= RV_RAM_PAGE_SIZE)) {
            uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT));
            if (RV_LIKELY(page != NULL)) {
                invalidate_reservation(ctx, pa, (uint64_t)total_bytes);
                memcpy(page + (ram_off & RV_RAM_PAGE_MASK), src, total_bytes);
                rv64_jit_smc_write_range(ctx, ram_off, total_bytes);
                return true;
            }
        }
    }
    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)total_bytes, &voff)) {
            invalidate_reservation(ctx, pa, (uint64_t)total_bytes);
            memcpy(((uint8_t *)m->vram_pixels) + voff, src, total_bytes);
            uint32_t p0 = (uint32_t)(voff >> 12);
            uint32_t p1 = (uint32_t)((voff + (uint64_t)total_bytes - 1ULL) >> 12);
            vram_mark_page_dirty_tiles_m(m, p0);
            if (p1 != p0) {
                vram_mark_page_dirty_tiles_m(m, p1);
            }
            return true;
        }
    }
    return false;
}

static bool execute_vector_load(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
    aerovm_note_state_dirty(ctx, RV_STATE_DIRTY_VEC);
    if (!csr_is_vector_enabled(ctx)) goto illegal;
    uint32_t width = (insn >> 12) & 0x7U;
    int eew_shift_i = vec_width_to_eew_shift(width);
    uint32_t mew = (insn >> 28) & 0x1U;
    if (eew_shift_i < 0 || mew != 0U) goto illegal;
    uint32_t eew_shift = (uint32_t)eew_shift_i;
    uint32_t eew_bytes = 1U << eew_shift;
    uint32_t vd = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    bool vm = ((insn >> 25) & 0x1U) != 0U;
    uint32_t mop = (insn >> 26) & 0x3U;
    uint32_t nf = (insn >> 29) & 0x7U;
    uint64_t base_addr = ctx->regs[rs1];

    /* Whole-register load (vl1r/vl2r/vl4r/vl8r) — ignores vill & vl! */
    if (mop == 0U && rs2 == 0x08U) {
        uint32_t nreg = nf + 1U;
        if (!vm || (nreg != 1U && nreg != 2U && nreg != 4U && nreg != 8U) || !vec_aligned_group(vd, nreg)) {
            goto illegal;
        }
        uint32_t total_elems = (nreg * RV_VLENB) / eew_bytes;
        uint32_t vstart = (uint32_t)ctx->vstart;
        if (RV_LIKELY(vstart == 0U)) {
            if (RV_LIKELY(vec_try_bulk_read(ctx, base_addr, nreg * RV_VLENB, (uint8_t *)&ctx->vregs[vd << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
        for (uint32_t i = vstart; i < total_elems; i++) {
            uint64_t val = 0ULL;
            if (!vec_mem_read(ctx, base_addr + (uint64_t)i * (uint64_t)eew_bytes, eew_bytes, &val, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                if (i > vstart) csr_mark_vector_dirty(ctx);
                return false;
            }
            vec_set_elem(ctx, vd, i, eew_bytes, val);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    uint32_t sew_shift = 0U, vlmax = 0U, data_nreg = 0U;
    int32_t lmul_s = 0;
    if (!vec_decode_vtype(ctx->vtype, &sew_shift, &lmul_s, &vlmax, &data_nreg)) goto illegal;
    uint32_t sew_bytes = 1U << sew_shift;
    uint32_t vl = (ctx->vl > (uint64_t)vlmax) ? vlmax : (uint32_t)ctx->vl;
    uint32_t vstart = (uint32_t)ctx->vstart;

    /* Mask load (vlm.v) */
    if (mop == 0U && rs2 == 0x0BU) {
        if (!vm || nf != 0U || width != 0U) goto illegal;
        uint32_t evl = (vl + 7U) >> 3;
        if (RV_LIKELY(vstart == 0U)) {
            if (RV_LIKELY(vec_try_bulk_read(ctx, base_addr, evl, (uint8_t *)&ctx->vregs[vd << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
        for (uint32_t i = vstart; i < evl; i++) {
            uint64_t val = 0ULL;
            if (!vec_mem_read(ctx, base_addr + (uint64_t)i, 1U, &val, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                if (i > vstart) csr_mark_vector_dirty(ctx);
                return false;
            }
            vec_write_byte(ctx, vd, i, (uint8_t)val);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    if (mop == 0U || mop == 2U) {
        bool is_ff = false;
        if (mop == 0U) {
            if (rs2 == 0x10U) is_ff = true;
            else if (rs2 != 0x00U) goto illegal;
        }
        int32_t emul_s = lmul_s + (int32_t)eew_shift - (int32_t)sew_shift;
        if (emul_s < -3 || emul_s > 3) goto illegal;
        uint32_t nreg_f = (emul_s > 0) ? (1U << (uint32_t)emul_s) : 1U;
        uint32_t nfields = nf + 1U;
        if (nfields * nreg_f > 8U || !vec_aligned_group(vd, nreg_f) || (vd + nfields * nreg_f) > 32U) goto illegal;
        if (!vm && vd == 0U) goto illegal;
        if (RV_LIKELY(mop == 0U && vm && nf == 0U && vstart == 0U)) {
            uint32_t total_bytes = vl * eew_bytes;
            if (RV_LIKELY(vec_try_bulk_read(ctx, base_addr, total_bytes, (uint8_t *)&ctx->vregs[vd << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
        int64_t stride = (mop == 2U) ? (int64_t)ctx->regs[rs2] : (int64_t)(nfields * eew_bytes);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t elem_base = base_addr + ((uint64_t)i * (uint64_t)stride);
            for (uint32_t f = 0U; f < nfields; f++) {
                uint64_t val = 0ULL;
                if (!vec_mem_read(ctx, elem_base + (uint64_t)(f * eew_bytes), eew_bytes, &val, trap_cause, trap_tval)) {
                    if (is_ff && i > 0U) {
                        ctx->vl = (uint64_t)i;
                        ctx->vstart = 0ULL;
                        csr_mark_vector_dirty(ctx);
                        return true;
                    }
                    ctx->vstart = (uint64_t)i;
                    if (i > vstart) csr_mark_vector_dirty(ctx);
                    return false;
                }
                vec_set_elem(ctx, vd + f * nreg_f, i, eew_bytes, val);
            }
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* Indexed load (mop == 1 or 3) */
    int32_t idx_emul_s = lmul_s + (int32_t)eew_shift - (int32_t)sew_shift;
    if (idx_emul_s < -3 || idx_emul_s > 3) goto illegal;
    uint32_t idx_nreg = (idx_emul_s > 0) ? (1U << (uint32_t)idx_emul_s) : 1U;
    uint32_t nfields = nf + 1U;
    if (nfields * data_nreg > 8U || !vec_aligned_group(vd, data_nreg) ||
        (vd + nfields * data_nreg) > 32U || !vec_aligned_group(rs2, idx_nreg)) goto illegal;
    if (!vm && vd == 0U) goto illegal;
    uint64_t indices[128];
    for (uint32_t i = vstart; i < vl; i++) {
        indices[i] = vec_get_elem_u(ctx, rs2, i, eew_bytes);
    }
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t elem_base = base_addr + indices[i];
        for (uint32_t f = 0U; f < nfields; f++) {
            uint64_t val = 0ULL;
            if (!vec_mem_read(ctx, elem_base + (uint64_t)(f * sew_bytes), sew_bytes, &val, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                if (i > vstart) csr_mark_vector_dirty(ctx);
                return false;
            }
            vec_set_elem(ctx, vd + f * data_nreg, i, sew_bytes, val);
        }
    }
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_vector_store(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
    aerovm_note_state_dirty(ctx, RV_STATE_DIRTY_VEC);
    if (!csr_is_vector_enabled(ctx)) goto illegal;
    uint32_t width = (insn >> 12) & 0x7U;
    int eew_shift_i = vec_width_to_eew_shift(width);
    uint32_t mew = (insn >> 28) & 0x1U;
    if (eew_shift_i < 0 || mew != 0U) goto illegal;
    uint32_t eew_shift = (uint32_t)eew_shift_i;
    uint32_t eew_bytes = 1U << eew_shift;
    uint32_t vs3 = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    bool vm = ((insn >> 25) & 0x1U) != 0U;
    uint32_t mop = (insn >> 26) & 0x3U;
    uint32_t nf = (insn >> 29) & 0x7U;
    uint64_t base_addr = ctx->regs[rs1];

    /* Whole-register store (vs1r/vs2r/vs4r/vs8r) — ignores vill & vl! */
    if (mop == 0U && rs2 == 0x08U) {
        uint32_t nreg = nf + 1U;
        if (!vm || width != 0U || (nreg != 1U && nreg != 2U && nreg != 4U && nreg != 8U) ||
            !vec_aligned_group(vs3, nreg)) {
            goto illegal;
        }
        uint32_t total_bytes = nreg * RV_VLENB;
        uint32_t vstart = (uint32_t)ctx->vstart;
        if (RV_LIKELY(vstart == 0U)) {
            if (RV_LIKELY(vec_try_bulk_write(ctx, base_addr, total_bytes, (const uint8_t *)&ctx->vregs[vs3 << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
        for (uint32_t i = vstart; i < total_bytes; i++) {
            uint8_t b = vec_read_byte(ctx, vs3, i);
            if (!vec_mem_write(ctx, base_addr + (uint64_t)i, 1U, (uint64_t)b, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                return false;
            }
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    uint32_t sew_shift = 0U, vlmax = 0U, data_nreg = 0U;
    int32_t lmul_s = 0;
    if (!vec_decode_vtype(ctx->vtype, &sew_shift, &lmul_s, &vlmax, &data_nreg)) goto illegal;
    uint32_t sew_bytes = 1U << sew_shift;
    uint32_t vl = (ctx->vl > (uint64_t)vlmax) ? vlmax : (uint32_t)ctx->vl;
    uint32_t vstart = (uint32_t)ctx->vstart;

    /* Mask store (vsm.v) */
    if (mop == 0U && rs2 == 0x0BU) {
        if (!vm || nf != 0U || width != 0U) goto illegal;
        uint32_t evl = (vl + 7U) >> 3;
        if (RV_LIKELY(vstart == 0U)) {
            if (RV_LIKELY(vec_try_bulk_write(ctx, base_addr, evl, (const uint8_t *)&ctx->vregs[vs3 << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
        for (uint32_t i = vstart; i < evl; i++) {
            uint8_t b = vec_read_byte(ctx, vs3, i);
            if (!vec_mem_write(ctx, base_addr + (uint64_t)i, 1U, (uint64_t)b, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                return false;
            }
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    if (mop == 0U || mop == 2U) {
        if (mop == 0U && rs2 != 0x00U) goto illegal;
        int32_t emul_s = lmul_s + (int32_t)eew_shift - (int32_t)sew_shift;
        if (emul_s < -3 || emul_s > 3) goto illegal;
        uint32_t nreg_f = (emul_s > 0) ? (1U << (uint32_t)emul_s) : 1U;
        uint32_t nfields = nf + 1U;
        if (nfields * nreg_f > 8U || !vec_aligned_group(vs3, nreg_f) || (vs3 + nfields * nreg_f) > 32U) goto illegal;
        if (RV_LIKELY(mop == 0U && vm && nf == 0U && vstart == 0U)) {
            uint32_t total_bytes = vl * eew_bytes;
            if (RV_LIKELY(vec_try_bulk_write(ctx, base_addr, total_bytes, (const uint8_t *)&ctx->vregs[vs3 << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
        int64_t stride = (mop == 2U) ? (int64_t)ctx->regs[rs2] : (int64_t)(nfields * eew_bytes);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t elem_base = base_addr + ((uint64_t)i * (uint64_t)stride);
            for (uint32_t f = 0U; f < nfields; f++) {
                uint64_t val = vec_get_elem_u(ctx, vs3 + f * nreg_f, i, eew_bytes);
                if (!vec_mem_write(ctx, elem_base + (uint64_t)(f * eew_bytes), eew_bytes, val, trap_cause, trap_tval)) {
                    ctx->vstart = (uint64_t)i;
                    return false;
                }
            }
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* Indexed store (mop == 1 or 3) */
    int32_t idx_emul_s = lmul_s + (int32_t)eew_shift - (int32_t)sew_shift;
    if (idx_emul_s < -3 || idx_emul_s > 3) goto illegal;
    uint32_t idx_nreg = (idx_emul_s > 0) ? (1U << (uint32_t)idx_emul_s) : 1U;
    uint32_t nfields = nf + 1U;
    if (nfields * data_nreg > 8U || !vec_aligned_group(vs3, data_nreg) ||
        (vs3 + nfields * data_nreg) > 32U || !vec_aligned_group(rs2, idx_nreg)) goto illegal;
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t elem_base = base_addr + vec_get_elem_u(ctx, rs2, i, eew_bytes);
        for (uint32_t f = 0U; f < nfields; f++) {
            uint64_t val = vec_get_elem_u(ctx, vs3 + f * data_nreg, i, sew_bytes);
            if (!vec_mem_write(ctx, elem_base + (uint64_t)(f * sew_bytes), sew_bytes, val, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                return false;
            }
        }
    }
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool vec_add_carry(uint64_t a_u, uint64_t b_u, uint64_t carry, uint32_t sew_bytes) {
    if (sew_bytes < 8U) {
        return ((a_u + b_u + carry) >> (sew_bytes << 3)) != 0ULL;
    }
    uint64_t s1 = a_u + b_u;
    bool c1 = s1 < a_u;
    uint64_t s2 = s1 + carry;
    bool c2 = s2 < s1;
    return c1 || c2;
}

static bool vec_sub_borrow(uint64_t a_u, uint64_t b_u, uint64_t borrow) {
    bool b1 = a_u < b_u;
    uint64_t d = a_u - b_u;
    bool b2 = d < borrow;
    return b1 || b2;
}

static bool execute_vec_muldiv_macc(aerovm_cpu_t *ctx, uint32_t insn, bool is_vx, uint32_t f6, bool vm,
                                    uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_bytes,
                                    uint32_t sew_bits, uint32_t nreg, uint32_t vl, uint32_t vstart,
                                    uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) ||
        (!is_vx && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        goto illegal;
    }
    if (f6 != 0x20U && f6 != 0x21U && f6 != 0x22U && f6 != 0x23U && f6 != 0x24U && f6 != 0x25U &&
        f6 != 0x26U && f6 != 0x27U && f6 != 0x29U && f6 != 0x2BU && f6 != 0x2DU && f6 != 0x2FU) {
        goto illegal;
    }
    uint64_t x_val = is_vx ? ctx->regs[rs1] : 0ULL;
    uint64_t min_signed = 0x8000000000000000ULL >> (64U - sew_bits);
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t vs2_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
        int64_t vs2_s = vec_sign_extend(vs2_u, sew_bytes);
        uint64_t op1_u = vec_mask_sew(is_vx ? x_val : vec_get_elem_u(ctx, rs1, i, sew_bytes), sew_bytes);
        int64_t op1_s = vec_sign_extend(op1_u, sew_bytes);
        uint64_t vd_u = vec_get_elem_u(ctx, vd, i, sew_bytes);
        uint64_t res = 0ULL;
        switch (f6) {
            case 0x20U: res = (op1_u == 0ULL) ? ~0ULL : (vs2_u / op1_u); break;
            case 0x21U:
                if (op1_s == 0) res = ~0ULL;
                else if (vs2_u == min_signed && op1_s == -1) res = min_signed;
                else res = (uint64_t)(vs2_s / op1_s);
                break;
            case 0x22U: res = (op1_u == 0ULL) ? vs2_u : (vs2_u % op1_u); break;
            case 0x23U:
                if (op1_s == 0) res = (uint64_t)vs2_s;
                else if (vs2_u == min_signed && op1_s == -1) res = 0ULL;
                else res = (uint64_t)(vs2_s % op1_s);
                break;
            case 0x24U:
                res = (sew_bytes == 8U)
                    ? (uint64_t)(((unsigned __int128)vs2_u * (unsigned __int128)op1_u) >> 64)
                    : ((vs2_u * op1_u) >> sew_bits);
                break;
            case 0x25U: res = vs2_u * op1_u; break;
            case 0x26U:
                res = (sew_bytes == 8U)
                    ? (uint64_t)((unsigned __int128)((__int128)vs2_s * (__int128)(uint64_t)op1_u) >> 64)
                    : ((uint64_t)((int64_t)((uint64_t)vs2_s * op1_u)) >> sew_bits);
                break;
            case 0x27U:
                res = (sew_bytes == 8U)
                    ? (uint64_t)((unsigned __int128)((__int128)vs2_s * (__int128)op1_s) >> 64)
                    : ((uint64_t)(vs2_s * op1_s) >> sew_bits);
                break;
            case 0x29U: res = (op1_u * vd_u) + vs2_u; break;
            case 0x2BU: res = vs2_u - (op1_u * vd_u); break;
            case 0x2DU: res = (op1_u * vs2_u) + vd_u; break;
            case 0x2FU: res = vd_u - (op1_u * vs2_u); break;
            default: goto illegal;
        }
        vec_buf_set_elem(out, i, sew_bytes, res);
    }
    memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;
illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_vec_widening(aerovm_cpu_t *ctx, uint32_t insn, bool is_vx, uint32_t f6, bool vm,
                                 uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_shift,
                                 uint32_t sew_bytes, int32_t lmul_s, uint32_t nreg, uint32_t vl,
                                 uint32_t vstart, uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t wide_shift = sew_shift + 1U;
    int32_t wide_lmul = lmul_s + 1;
    if (wide_shift > 3U || wide_lmul > 3) goto illegal;
    uint32_t wide_bytes = 1U << wide_shift;
    uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
    bool vs2_wide = (f6 >= 0x34U && f6 <= 0x37U);
    uint32_t vs2_nreg = vs2_wide ? wide_nreg : nreg;
    if (!vec_aligned_group(vd, wide_nreg) || !vec_aligned_group(vs2, vs2_nreg) ||
        (!is_vx && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        goto illegal;
    }
    if ((f6 == 0x3EU && !is_vx) || f6 == 0x39U) goto illegal;
    uint64_t x_val = is_vx ? ctx->regs[rs1] : 0ULL;
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)wide_nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint32_t s2b = vs2_wide ? wide_bytes : sew_bytes;
        uint64_t vs2_u = vec_get_elem_u(ctx, vs2, i, s2b);
        int64_t vs2_s = vec_sign_extend(vs2_u, s2b);
        uint64_t op1_u = vec_mask_sew(is_vx ? x_val : vec_get_elem_u(ctx, rs1, i, sew_bytes), sew_bytes);
        int64_t op1_s = vec_sign_extend(op1_u, sew_bytes);
        uint64_t vd_u = vec_get_elem_u(ctx, vd, i, wide_bytes);
        uint64_t res = 0ULL;
        switch (f6) {
            case 0x30U: case 0x34U: res = vs2_u + op1_u; break;
            case 0x31U: case 0x35U: res = (uint64_t)vs2_s + (uint64_t)op1_s; break;
            case 0x32U: case 0x36U: res = vs2_u - op1_u; break;
            case 0x33U: case 0x37U: res = (uint64_t)vs2_s - (uint64_t)op1_s; break;
            case 0x38U: res = vs2_u * op1_u; break;
            case 0x3AU: res = (uint64_t)((int64_t)((uint64_t)vs2_s * op1_u)); break;
            case 0x3BU: res = (uint64_t)(vs2_s * op1_s); break;
            case 0x3CU: res = vd_u + (op1_u * vs2_u); break;
            case 0x3DU: res = vd_u + (uint64_t)(op1_s * vs2_s); break;
            case 0x3EU: res = vd_u + (op1_u * (uint64_t)vs2_s); break;
            case 0x3FU: res = vd_u + ((uint64_t)op1_s * vs2_u); break;
            default: goto illegal;
        }
        vec_buf_set_elem(out, i, wide_bytes, res);
    }
    memcpy(&ctx->vregs[vd << 1], out, (size_t)wide_nreg * 16U);
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;
illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}


#endif /* AEROVM_RV64_RVV_MEM_INT_H */

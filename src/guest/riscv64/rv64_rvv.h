#ifndef AEROVM_CORE_RVV_H
#define AEROVM_CORE_RVV_H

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
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_VEC;
#endif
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
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_VEC;
#endif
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

/* ============================================================================
 * RVV 1.0 Fixed-Point & Floating-Point Vector Helpers
 * ========================================================================== */

RV_INLINE uint64_t vec_vxrm_round_bits(uint64_t vd0, uint64_t vd1, bool sticky, uint32_t vxrm) {
    switch (vxrm) {
        case 0U: return vd1;                                                   /* rnu */
        case 1U: return vd1 & ((sticky || vd0 != 0ULL) ? 1ULL : 0ULL);         /* rne */
        case 2U: return 0ULL;                                                  /* rdn */
        default: return (vd0 == 0ULL && (vd1 != 0ULL || sticky)) ? 1ULL : 0ULL; /* rod */
    }
}

RV_INLINE uint64_t vec_vxrm_round_u64(uint64_t v, uint32_t d, uint32_t vxrm) {
    if (d == 0U) return 0ULL;
    uint64_t vd1 = (v >> (d - 1U)) & 1ULL;
    uint64_t vd0 = (d < 64U) ? ((v >> d) & 1ULL) : 0ULL;
    bool sticky = (d >= 2U) && ((v & ((1ULL << (d - 1U)) - 1ULL)) != 0ULL);
    return vec_vxrm_round_bits(vd0, vd1, sticky, vxrm);
}

static bool execute_vec_avg(aerovm_cpu_t *ctx, uint32_t insn, bool is_vx, uint32_t f6, bool vm,
                            uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_bytes,
                            uint32_t nreg, uint32_t vl, uint32_t vstart,
                            uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) ||
        (!is_vx && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }
    uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
    uint64_t x_val = is_vx ? ctx->regs[rs1] : 0ULL;
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
        int64_t a_s = vec_sign_extend(a_u, sew_bytes);
        uint64_t b_u = vec_mask_sew(is_vx ? x_val : vec_get_elem_u(ctx, rs1, i, sew_bytes), sew_bytes);
        int64_t b_s = vec_sign_extend(b_u, sew_bytes);
        uint64_t res = 0ULL;
        switch (f6) {
            case 0x08U: { /* vaaddu */
                uint64_t sum = a_u + b_u;
                uint64_t carry = (sew_bytes == 8U && sum < a_u) ? 1ULL : 0ULL;
                uint64_t sh = (carry << 63) | (sum >> 1);
                res = sh + vec_vxrm_round_bits(sh & 1ULL, sum & 1ULL, false, vxrm);
                break;
            }
            case 0x09U: { /* vaadd */
                if (sew_bytes < 8U) {
                    int64_t sum = a_s + b_s;
                    int64_t sh = sum >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)sum & 1ULL, false, vxrm);
                } else {
                    int64_t sh = (a_s & b_s) + ((a_s ^ b_s) >> 1);
                    uint64_t v0 = (uint64_t)(a_s ^ b_s) & 1ULL;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, v0, false, vxrm);
                }
                break;
            }
            case 0x0AU: { /* vasubu */
                if (sew_bytes < 8U) {
                    int64_t d = (int64_t)a_u - (int64_t)b_u;
                    int64_t sh = d >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)d & 1ULL, false, vxrm);
                } else {
                    uint64_t diff = a_u - b_u;
                    uint64_t borrow = (a_u < b_u) ? 1ULL : 0ULL;
                    uint64_t sh = (borrow << 63) | (diff >> 1);
                    res = sh + vec_vxrm_round_bits(sh & 1ULL, diff & 1ULL, false, vxrm);
                }
                break;
            }
            default: { /* 0x0BU: vasub */
                if (sew_bytes < 8U) {
                    int64_t d = a_s - b_s;
                    int64_t sh = d >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)d & 1ULL, false, vxrm);
                } else {
                    uint64_t diff = (uint64_t)a_s - (uint64_t)b_s;
                    uint64_t sign64 = (a_s < b_s) ? 1ULL : 0ULL;
                    uint64_t sh = (sign64 << 63) | (diff >> 1);
                    res = sh + vec_vxrm_round_bits(sh & 1ULL, diff & 1ULL, false, vxrm);
                }
                break;
            }
        }
        vec_buf_set_elem(out, i, sew_bytes, res);
    }
    memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;
}

static const uint8_t k_vfrsqrt7_table[128] = {
     52U,  51U,  50U,  48U,  47U,  46U,  44U,  43U,  42U,  41U,  40U,  39U,  38U,  36U,  35U,  34U,
     33U,  32U,  31U,  30U,  30U,  29U,  28U,  27U,  26U,  25U,  24U,  23U,  23U,  22U,  21U,  20U,
     19U,  19U,  18U,  17U,  16U,  16U,  15U,  14U,  14U,  13U,  12U,  12U,  11U,  10U,  10U,   9U,
      9U,   8U,   7U,   7U,   6U,   6U,   5U,   4U,   4U,   3U,   3U,   2U,   2U,   1U,   1U,   0U,
    127U, 125U, 123U, 121U, 119U, 118U, 116U, 114U, 113U, 111U, 109U, 108U, 106U, 105U, 103U, 102U,
    100U,  99U,  97U,  96U,  95U,  93U,  92U,  91U,  90U,  88U,  87U,  86U,  85U,  84U,  83U,  82U,
     80U,  79U,  78U,  77U,  76U,  75U,  74U,  73U,  72U,  71U,  70U,  70U,  69U,  68U,  67U,  66U,
     65U,  64U,  63U,  63U,  62U,  61U,  60U,  59U,  59U,  58U,  57U,  56U,  56U,  55U,  54U,  53U
};

static const uint8_t k_vfrec7_table[128] = {
    127U, 125U, 123U, 121U, 119U, 117U, 116U, 114U, 112U, 110U, 109U, 107U, 105U, 104U, 102U, 100U,
     99U,  97U,  96U,  94U,  93U,  91U,  90U,  88U,  87U,  85U,  84U,  83U,  81U,  80U,  79U,  77U,
     76U,  75U,  74U,  72U,  71U,  70U,  69U,  68U,  66U,  65U,  64U,  63U,  62U,  61U,  60U,  59U,
     58U,  57U,  56U,  55U,  54U,  53U,  52U,  51U,  50U,  49U,  48U,  47U,  46U,  45U,  44U,  43U,
     42U,  41U,  40U,  40U,  39U,  38U,  37U,  36U,  35U,  35U,  34U,  33U,  32U,  31U,  31U,  30U,
     29U,  28U,  28U,  27U,  26U,  25U,  25U,  24U,  23U,  23U,  22U,  21U,  21U,  20U,  19U,  19U,
     18U,  17U,  17U,  16U,  15U,  15U,  14U,  14U,  13U,  12U,  12U,  11U,  11U,  10U,   9U,   9U,
      8U,   8U,   7U,   7U,   6U,   5U,   5U,   4U,   4U,   3U,   3U,   2U,   2U,   1U,   1U,   0U
};

RV_INLINE uint32_t fp_canon_f32_bits(float val) {
    if (isnan(val)) return RV_CANONICAL_NAN_F;
    return f32_to_bits(val);
}

static uint32_t vec_fp_rsqrt7_f32(aerovm_cpu_t *ctx, uint32_t bits) {
    uint32_t sign = bits >> 31;
    uint32_t exp_raw = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp_raw == 0xFFU) {
        if (frac != 0U) {
            if (fp_is_snan_f(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        if (sign != 0U) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return 0x00000000U; /* +Inf -> +0.0 */
    }
    if (exp_raw == 0U && frac == 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 31) | 0x7F800000U; /* +-0.0 -> +-Inf */
    }
    if (sign != 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return RV_CANONICAL_NAN_F;
    }
    int32_t exp = (int32_t)exp_raw;
    uint32_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x00800000U) == 0U) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x7FFFFFU;
    }
    uint32_t idx = (((uint32_t)exp & 1U) << 6) | (sig >> 17);
    uint32_t out_exp = (uint32_t)((3 * 127 - 1 - exp) >> 1);
    uint32_t out_sig = (uint32_t)k_vfrsqrt7_table[idx] << 16;
    return (out_exp << 23) | out_sig;
}

static uint64_t vec_fp_rsqrt7_f64(aerovm_cpu_t *ctx, uint64_t bits) {
    uint64_t sign = bits >> 63;
    uint32_t exp_raw = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_raw == 0x7FFU) {
        if (frac != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        if (sign != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        return 0ULL; /* +Inf -> +0.0 */
    }
    if (exp_raw == 0U && frac == 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 63) | 0x7FF0000000000000ULL;
    }
    if (sign != 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return RV_CANONICAL_NAN_D;
    }
    int32_t exp = (int32_t)exp_raw;
    uint64_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x0010000000000000ULL) == 0ULL) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x000FFFFFFFFFFFFFULL;
    }
    uint32_t idx = (((uint32_t)exp & 1U) << 6) | (uint32_t)(sig >> 46);
    uint64_t out_exp = (uint64_t)((3 * 1023 - 1 - exp) >> 1);
    uint64_t out_sig = (uint64_t)k_vfrsqrt7_table[idx] << 45;
    return (out_exp << 52) | out_sig;
}

static uint32_t vec_fp_rec7_f32(aerovm_cpu_t *ctx, uint32_t bits, uint32_t rm) {
    uint32_t sign = bits >> 31;
    uint32_t exp_raw = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp_raw == 0xFFU) {
        if (frac != 0U) {
            if (fp_is_snan_f(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return sign << 31; /* +-Inf -> +-0.0 */
    }
    if (exp_raw == 0U && frac == 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 31) | 0x7F800000U;
    }
    int32_t exp = (int32_t)exp_raw;
    uint32_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x00800000U) == 0U) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x7FFFFFU;
    }
    int32_t out_exp = 2 * 127 - 1 - exp;
    if (out_exp >= 255) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        bool clamp_max = (rm == 1U) || (rm == 2U && sign == 0U) || (rm == 3U && sign != 0U);
        return (sign << 31) | (clamp_max ? 0x7F7FFFFFU : 0x7F800000U);
    }
    uint32_t t = (uint32_t)k_vfrec7_table[sig >> 16];
    if (out_exp <= 0) {
        uint32_t shift_sub = (out_exp == 0) ? 15U : 14U;
        return (sign << 31) | ((0x80U | t) << shift_sub);
    }
    return (sign << 31) | ((uint32_t)out_exp << 23) | (t << 16);
}

static uint64_t vec_fp_rec7_f64(aerovm_cpu_t *ctx, uint64_t bits, uint32_t rm) {
    uint64_t sign = bits >> 63;
    uint32_t exp_raw = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_raw == 0x7FFU) {
        if (frac != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        return sign << 63;
    }
    if (exp_raw == 0U && frac == 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 63) | 0x7FF0000000000000ULL;
    }
    int32_t exp = (int32_t)exp_raw;
    uint64_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x0010000000000000ULL) == 0ULL) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x000FFFFFFFFFFFFFULL;
    }
    int32_t out_exp = 2 * 1023 - 1 - exp;
    if (out_exp >= 2047) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        bool clamp_max = (rm == 1U) || (rm == 2U && sign == 0ULL) || (rm == 3U && sign != 0ULL);
        return (sign << 63) | (clamp_max ? 0x7FEFFFFFFFFFFFFFULL : 0x7FF0000000000000ULL);
    }
    uint64_t t = (uint64_t)k_vfrec7_table[sig >> 45];
    if (out_exp <= 0) {
        uint32_t shift_sub = (out_exp == 0) ? 44U : 43U;
        return (sign << 63) | ((0x80ULL | t) << shift_sub);
    }
    return (sign << 63) | ((uint64_t)out_exp << 52) | (t << 45);
}

static uint32_t vec_fp_cvt_rod_f64_to_f32(aerovm_cpu_t *ctx, uint64_t bits) {
    uint32_t sign = (uint32_t)(bits >> 63);
    uint32_t exp_d = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac_d = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_d == 0x7FFU) {
        if (frac_d != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return (sign << 31) | 0x7F800000U;
    }
    if (exp_d == 0U && frac_d == 0ULL) {
        return sign << 31;
    }
    if (exp_d == 0U) {
        /* All f64 subnormals strictly underflow f32 min subnormal -> +-min_subnormal (odd!) */
        csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
        return (sign << 31) | 1U;
    }
    int32_t e = (int32_t)exp_d - 1023;
    if (e >= 128) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        return (sign << 31) | 0x7F7FFFFFU;
    }
    if (e >= -126) {
        uint32_t out_exp = (uint32_t)(e + 127);
        uint32_t top23 = (uint32_t)(frac_d >> 29);
        if ((frac_d & 0x1FFFFFFFULL) != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            top23 |= 1U;
        }
        return (sign << 31) | (out_exp << 23) | top23;
    }
    if (e >= -149) {
        uint32_t shift = (uint32_t)(-126 - e) + 29U; /* 30..52 */
        uint64_t sig53 = 0x0010000000000000ULL | frac_d;
        uint32_t sub = (uint32_t)(sig53 >> shift);
        if ((sig53 & ((1ULL << shift) - 1ULL)) != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
            sub |= 1U;
        }
        return (sign << 31) | sub;
    }
    csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
    return (sign << 31) | 1U;
}

static uint64_t vec_fp_cvt_to_int(aerovm_cpu_t *ctx, double v, uint32_t dst_bytes, bool is_signed, uint32_t rm) {
    if (dst_bytes == 2U) {
        if (is_signed) {
            if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x7FFFULL; }
            double r = fp_round_to_integral(v, rm);
            if (r >= 32768.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x7FFFULL; }
            if (r < -32768.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x8000ULL; }
            if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            return (uint64_t)(uint16_t)(int16_t)r;
        }
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFULL; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 65536.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFULL; }
        if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(uint16_t)(uint32_t)r;
    }
    if (dst_bytes == 4U) {
        if (is_signed) {
            if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MAX; }
            double r = fp_round_to_integral(v, rm);
            if (r >= 2147483648.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MAX; }
            if (r < -2147483648.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MIN; }
            if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            return (uint64_t)(uint32_t)(int32_t)r;
        }
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFFFFFULL; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 4294967296.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFFFFFULL; }
        if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(uint32_t)(uint64_t)r;
    }
    if (is_signed) {
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MAX; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 9223372036854775808.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MAX; }
        if (r < -9223372036854775808.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MIN; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(int64_t)r;
    }
    if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return UINT64_MAX; }
    double r = fp_round_to_integral(v, rm);
    if (r >= 18446744073709551616.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return UINT64_MAX; }
    if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
    if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
    return (uint64_t)r;
}

static bool execute_op_f(aerovm_cpu_t *ctx, uint32_t insn, bool is_vf, uint32_t f6, bool vm,
                         uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_shift,
                         uint32_t sew_bytes, int32_t lmul_s, uint32_t nreg, uint32_t vl,
                         uint32_t vstart, uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_fp_enabled(ctx)) goto illegal;
    uint32_t frm = (ctx->fcsr >> 5) & 0x7U;

    /* 1. vfmv.f.s (OPFVV f6=0x10) & vfmv.s.f (OPFVF f6=0x10) */
    if (f6 == 0x10U) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!is_vf) {
            if (!vm || rs1 != 0U) goto illegal;
            if (sew_shift == 2U) {
                ctx->fregs[vd] = fp_box_f32_bits((uint32_t)vec_get_elem_u(ctx, vs2, 0U, 4U));
            } else {
                ctx->fregs[vd] = vec_get_elem_u(ctx, vs2, 0U, 8U);
            }
            ctx->vstart = 0ULL;
            csr_mark_fp_dirty(ctx);
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (!vm || vs2 != 0U) goto illegal;
        if (vl > 0U && vstart == 0U) {
            uint64_t val = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
            vec_set_elem(ctx, vd, 0U, sew_bytes, val);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 2. FP Reductions (OPFVV only): vfred{u,o}sum, vfred{min,max}, vfwred{u,o}sum */
    if (!is_vf && (f6 == 0x01U || f6 == 0x03U || f6 == 0x05U || f6 == 0x07U || f6 == 0x31U || f6 == 0x33U)) {
        bool is_wide = (f6 == 0x31U || f6 == 0x33U);
        bool uses_frm = (f6 == 0x01U || f6 == 0x03U || is_wide);
        if (uses_frm && frm > 4U) goto illegal;
        if (is_wide ? (sew_shift != 2U) : (sew_shift != 2U && sew_shift != 3U)) goto illegal;
        if (vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
        if (vl > 0U) {
            uint32_t dst_bytes = is_wide ? 8U : sew_bytes;
            uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, dst_bytes);
            for (uint32_t i = 0U; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                if (is_wide) {
                    uint32_t e_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (fp_is_snan_f(e_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    double e_d = (double)bits_to_f32(e_bits);
                    uint64_t e_d_bits = fp_canon_f64(e_d);
                    double a_d = bits_to_f64(acc);
                    fp_check_addsub_flags_d(ctx, acc, e_d_bits, a_d, bits_to_f64(e_d_bits), false);
                    acc = fp_canon_f64(fp_add_f64(a_d, bits_to_f64(e_d_bits), frm));
                } else if (sew_shift == 2U) {
                    uint32_t a_bits = (uint32_t)acc;
                    uint32_t b_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (f6 == 0x05U || f6 == 0x07U) {
                        acc = (uint64_t)fp_minmax_f32(ctx, a_bits, b_bits, f6 == 0x07U);
                    } else {
                        float a_f = bits_to_f32(a_bits);
                        float b_f = bits_to_f32(b_bits);
                        fp_check_addsub_flags_f(ctx, a_bits, b_bits, a_f, b_f, false);
                        acc = (uint64_t)fp_canon_f32_bits(fp_add_f32(a_f, b_f, frm));
                    }
                } else {
                    uint64_t b_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                    if (f6 == 0x05U || f6 == 0x07U) {
                        acc = fp_minmax_f64(ctx, acc, b_bits, f6 == 0x07U);
                    } else {
                        double a_d = bits_to_f64(acc);
                        double b_d = bits_to_f64(b_bits);
                        fp_check_addsub_flags_d(ctx, acc, b_bits, a_d, b_d, false);
                        acc = fp_canon_f64(fp_add_f64(a_d, b_d, frm));
                    }
                }
            }
            vec_set_elem(ctx, vd, 0U, dst_bytes, acc);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 3. VFUNARY0 (OPFVV f6=0x12): single-width, widening, narrowing FP/Int conversions */
    if (!is_vf && f6 == 0x12U) {
        if (rs1 <= 7U) { /* Single-width vfcvt */
            if (rs1 == 4U || rs1 == 5U) goto illegal;
            if (sew_shift != 2U && sew_shift != 3U) goto illegal;
            bool is_rtz = (rs1 == 6U || rs1 == 7U);
            if (!is_rtz && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = is_rtz ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (rs1 == 0U || rs1 == 1U || rs1 == 6U || rs1 == 7U) {
                    bool is_signed = (rs1 == 1U || rs1 == 7U);
                    double v = (sew_shift == 2U)
                        ? (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U))
                        : bits_to_f64(vec_get_elem_u(ctx, vs2, i, 8U));
                    res = vec_fp_cvt_to_int(ctx, v, sew_bytes, is_signed, rm);
                } else if (rs1 == 2U) { /* vfcvt.f.xu.v */
                    uint64_t u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 2U) ? (uint64_t)fp_canon_f32_bits((float)(uint32_t)u)
                                            : fp_canon_f64((double)u);
                } else { /* rs1 == 3U: vfcvt.f.x.v */
                    int64_t s = vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 2U) ? (uint64_t)fp_canon_f32_bits((float)(int32_t)s)
                                            : fp_canon_f64((double)s);
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (rs1 <= 15U) { /* Widening vfwcvt (rs1 = 8..12, 14, 15) */
            if (rs1 == 13U) goto illegal;
            bool int_to_fp = (rs1 == 10U || rs1 == 11U);
            if (int_to_fp) {
                if (sew_shift != 1U && sew_shift != 2U) goto illegal; /* SEW=16 (i16/u16->f32) or SEW=32 (i32/u32->f64) */
            } else {
                if (sew_shift != 2U) goto illegal; /* SEW=32 only (f32 -> i64/u64/f64) */
            }
            int32_t wide_lmul = lmul_s + 1;
            if (wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            uint32_t wide_bytes = sew_bytes << 1;
            bool uses_frm = (rs1 == 8U || rs1 == 9U);
            if (uses_frm && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, wide_nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = (rs1 == 14U || rs1 == 15U) ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)wide_nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (rs1 == 8U || rs1 == 9U || rs1 == 14U || rs1 == 15U) {
                    bool is_signed = (rs1 == 9U || rs1 == 15U);
                    double v = (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U));
                    res = vec_fp_cvt_to_int(ctx, v, 8U, is_signed, rm);
                } else if (rs1 == 10U) { /* vfwcvt.f.xu.v */
                    uint64_t u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 1U) ? (uint64_t)fp_canon_f32_bits((float)(uint32_t)u)
                                            : fp_canon_f64((double)(uint32_t)u);
                } else if (rs1 == 11U) { /* vfwcvt.f.x.v */
                    int64_t s = vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 1U) ? (uint64_t)fp_canon_f32_bits((float)(int32_t)s)
                                            : fp_canon_f64((double)(int32_t)s);
                } else { /* rs1 == 12U: vfwcvt.f.f.v (f32 -> f64) */
                    uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (fp_is_snan_f(a_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    res = fp_canon_f64((double)bits_to_f32(a_bits));
                }
                vec_buf_set_elem(out, i, wide_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)wide_nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (rs1 <= 23U) { /* Narrowing vfncvt (rs1 = 16..23) */
            bool fp_to_int = (rs1 == 16U || rs1 == 17U || rs1 == 22U || rs1 == 23U);
            if (fp_to_int) {
                if (sew_shift != 1U && sew_shift != 2U) goto illegal; /* SEW=16 (f32->i16/u16) or SEW=32 (f64->i32/u32) */
            } else {
                if (sew_shift != 2U) goto illegal; /* SEW=32 only (i64/u64/f64 -> f32) */
            }
            int32_t wide_lmul = lmul_s + 1;
            if (wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            bool uses_frm = (rs1 == 16U || rs1 == 17U || rs1 == 18U || rs1 == 19U || rs1 == 20U);
            if (uses_frm && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, wide_nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = (rs1 == 22U || rs1 == 23U) ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (fp_to_int) {
                    bool is_signed = (rs1 == 17U || rs1 == 23U);
                    double v = (sew_shift == 1U)
                        ? (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U))
                        : bits_to_f64(vec_get_elem_u(ctx, vs2, i, 8U));
                    res = vec_fp_cvt_to_int(ctx, v, sew_bytes, is_signed, rm);
                } else if (rs1 == 18U) { /* vfncvt.f.xu.w (u64 -> f32) */
                    res = (uint64_t)fp_canon_f32_bits((float)vec_get_elem_u(ctx, vs2, i, 8U));
                } else if (rs1 == 19U) { /* vfncvt.f.x.w (i64 -> f32) */
                    res = (uint64_t)fp_canon_f32_bits((float)vec_get_elem_s(ctx, vs2, i, 8U));
                } else if (rs1 == 20U) { /* vfncvt.f.f.w (f64 -> f32) */
                    uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                    if (fp_is_snan_d(a_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    res = (uint64_t)fp_canon_f32_bits((float)bits_to_f64(a_bits));
                } else { /* rs1 == 21U: vfncvt.rod.f.f.w */
                    res = (uint64_t)vec_fp_cvt_rod_f64_to_f32(ctx, vec_get_elem_u(ctx, vs2, i, 8U));
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        goto illegal;
    }

    /* 4. VFUNARY1 (OPFVV f6=0x13): vfsqrt.v (0), vfrsqrt7.v (4), vfrec7.v (5), vfclass.v (16) */
    if (!is_vf && f6 == 0x13U) {
        if (rs1 != 0U && rs1 != 4U && rs1 != 5U && rs1 != 16U) goto illegal;
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if ((rs1 == 0U || rs1 == 5U) && frm > 4U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t res = 0ULL;
            if (sew_shift == 2U) {
                uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                if (rs1 == 0U) {
                    float a = bits_to_f32(a_bits);
                    if (fp_is_snan_f(a_bits) || a < 0.0f) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    float r = (a_bits == RV_SIGN_MASK_F) ? -0.0f : sqrtf(a);
                    res = (uint64_t)fp_canon_f32_bits(r);
                } else if (rs1 == 4U) {
                    res = (uint64_t)vec_fp_rsqrt7_f32(ctx, a_bits);
                } else if (rs1 == 5U) {
                    res = (uint64_t)vec_fp_rec7_f32(ctx, a_bits, frm);
                } else {
                    res = fp_classify_f32(a_bits);
                }
            } else {
                uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                if (rs1 == 0U) {
                    double a = bits_to_f64(a_bits);
                    if (fp_is_snan_d(a_bits) || a < 0.0) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    double r = (a_bits == RV_SIGN_MASK_D) ? -0.0 : sqrt(a);
                    res = fp_canon_f64(r);
                } else if (rs1 == 4U) {
                    res = vec_fp_rsqrt7_f64(ctx, a_bits);
                } else if (rs1 == 5U) {
                    res = vec_fp_rec7_f64(ctx, a_bits, frm);
                } else {
                    res = fp_classify_f64(a_bits);
                }
            }
            vec_buf_set_elem(out, i, sew_bytes, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 5. FP Comparisons (mask-producing): vmfeq (0x18), vmfle (0x19), vmflt (0x1B), vmfne (0x1C), vmfgt (0x1D vf), vmfge (0x1F vf) */
    if (f6 == 0x18U || f6 == 0x19U || f6 == 0x1BU || f6 == 0x1CU || f6 == 0x1DU || f6 == 0x1FU) {
        if ((f6 == 0x1DU || f6 == 0x1FU) && !is_vf) goto illegal;
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vs2, nreg) || (!is_vf && !vec_aligned_group(rs1, nreg))) goto illegal;
        uint64_t f_scalar = is_vf
            ? ((sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1])
            : 0ULL;
        uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            bool bit = false;
            if (sew_shift == 2U) {
                uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                uint32_t b_bits = is_vf ? (uint32_t)f_scalar : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
                float a = bits_to_f32(a_bits);
                float b = bits_to_f32(b_bits);
                bool a_nan = isnan(a);
                bool b_nan = isnan(b);
                if (f6 == 0x18U || f6 == 0x1CU) {
                    if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = (f6 == 0x18U) ? (!a_nan && !b_nan && a == b) : (a_nan || b_nan || a != b);
                } else if (a_nan || b_nan) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = false;
                } else {
                    if (f6 == 0x19U) bit = (a <= b);
                    else if (f6 == 0x1BU) bit = (a < b);
                    else if (f6 == 0x1DU) bit = (a > b);
                    else bit = (a >= b);
                }
            } else {
                uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                uint64_t b_bits = is_vf ? f_scalar : vec_get_elem_u(ctx, rs1, i, 8U);
                double a = bits_to_f64(a_bits);
                double b = bits_to_f64(b_bits);
                bool a_nan = isnan(a);
                bool b_nan = isnan(b);
                if (f6 == 0x18U || f6 == 0x1CU) {
                    if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = (f6 == 0x18U) ? (!a_nan && !b_nan && a == b) : (a_nan || b_nan || a != b);
                } else if (a_nan || b_nan) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = false;
                } else {
                    if (f6 == 0x19U) bit = (a <= b);
                    else if (f6 == 0x1BU) bit = (a < b);
                    else if (f6 == 0x1DU) bit = (a > b);
                    else bit = (a >= b);
                }
            }
            vec_set_mask_bit(dst_mask, i, bit);
        }
        ctx->vregs[vd << 1] = dst_mask[0];
        ctx->vregs[(vd << 1) + 1] = dst_mask[1];
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 6. vfmerge.vfm (is_vf, f6=0x17, vm=0) & vfmv.v.f (is_vf, f6=0x17, vm=1, vs2=0) */
    if (is_vf && f6 == 0x17U) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t f_scalar = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
        uint64_t out[16];
        if (vm) {
            if (vs2 != 0U) goto illegal;
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                vec_buf_set_elem(out, i, sew_bytes, f_scalar);
            }
        } else {
            if (!vec_aligned_group(vs2, nreg)) goto illegal;
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                uint64_t val = vec_get_mask_bit(ctx, 0U, i) ? f_scalar : vec_get_elem_u(ctx, vs2, i, sew_bytes);
                vec_buf_set_elem(out, i, sew_bytes, val);
            }
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 7. vfslide1up.vf (0x0E) & vfslide1down.vf (0x0F) */
    if (is_vf && (f6 == 0x0EU || f6 == 0x0FU)) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t f_scalar = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t val = (f6 == 0x0EU)
                ? ((i == 0U) ? f_scalar : vec_get_elem_u(ctx, vs2, i - 1U, sew_bytes))
                : ((i == vl - 1U) ? f_scalar : vec_get_elem_u(ctx, vs2, i + 1U, sew_bytes));
            vec_buf_set_elem(out, i, sew_bytes, val);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 8. Widening FP Arithmetic & FMA: 0x30, 0x32, 0x34, 0x36, 0x38, 0x3C..0x3F */
    if (f6 == 0x30U || f6 == 0x32U || f6 == 0x34U || f6 == 0x36U || f6 == 0x38U ||
        (f6 >= 0x3CU && f6 <= 0x3FU)) {
        if (sew_shift != 2U) goto illegal; /* SEW=32 -> EEW=64 only */
        if (frm > 4U) goto illegal;
        int32_t wide_lmul = lmul_s + 1;
        if (wide_lmul > 3) goto illegal;
        uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
        bool vs2_wide = (f6 == 0x34U || f6 == 0x36U);
        uint32_t vs2_nreg = vs2_wide ? wide_nreg : nreg;
        if (!vec_aligned_group(vd, wide_nreg) || !vec_aligned_group(vs2, vs2_nreg) ||
            (!is_vf && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
            goto illegal;
        }
        uint32_t f_scalar_bits = is_vf ? fp_unbox_f32_bits(ctx->fregs[rs1]) : 0U;
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)wide_nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint32_t op1_f32 = is_vf ? f_scalar_bits : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
            if (fp_is_snan_f(op1_f32)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            double op1_d = (double)bits_to_f32(op1_f32);
            uint64_t op1_d_bits = fp_canon_f64(op1_d);

            uint64_t vs2_d_bits;
            if (vs2_wide) {
                vs2_d_bits = vec_get_elem_u(ctx, vs2, i, 8U);
            } else {
                uint32_t vs2_f32 = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                if (fp_is_snan_f(vs2_f32)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                vs2_d_bits = fp_canon_f64((double)bits_to_f32(vs2_f32));
            }
            double vs2_d = bits_to_f64(vs2_d_bits);
            double op1_dc = bits_to_f64(op1_d_bits);
            uint64_t res = 0ULL;
            if (f6 == 0x30U || f6 == 0x34U) { /* vfwadd */
                fp_check_addsub_flags_d(ctx, vs2_d_bits, op1_d_bits, vs2_d, op1_dc, false);
                res = fp_canon_f64(fp_add_f64(vs2_d, op1_dc, frm));
            } else if (f6 == 0x32U || f6 == 0x36U) { /* vfwsub */
                fp_check_addsub_flags_d(ctx, vs2_d_bits, op1_d_bits, vs2_d, op1_dc, true);
                res = fp_canon_f64(fp_add_f64(vs2_d, bits_to_f64(op1_d_bits ^ RV_SIGN_MASK_D), frm));
            } else if (f6 == 0x38U) { /* vfwmul */
                if ((isinf(vs2_d) && op1_dc == 0.0) || (vs2_d == 0.0 && isinf(op1_dc))) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                }
                res = fp_canon_f64(vs2_d * op1_dc);
            } else { /* 0x3C..0x3F: vfwmacc, vfwnmacc, vfwmsac, vfwnmsac */
                uint64_t vd_d_bits = vec_get_elem_u(ctx, vd, i, 8U);
                if (fp_is_snan_d(vd_d_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                bool neg_prod = (f6 & 1U) != 0U;
                bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                double a_f = bits_to_f64(neg_prod ? (op1_d_bits ^ RV_SIGN_MASK_D) : op1_d_bits);
                double c_f = bits_to_f64(neg_add ? (vd_d_bits ^ RV_SIGN_MASK_D) : vd_d_bits);
                res = fp_canon_f64(fp_fma_f64(ctx, a_f, vs2_d, c_f, frm));
            }
            vec_buf_set_elem(out, i, 8U, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)wide_nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 9. Single-width FP ALU, Min/Max, Sgnj, Div, Mul, FMA */
    if (sew_shift != 2U && sew_shift != 3U) goto illegal;
    if ((f6 == 0x21U || f6 == 0x27U) && !is_vf) goto illegal;
    bool valid_f6 = (f6 == 0x00U || f6 == 0x02U || f6 == 0x04U || f6 == 0x06U ||
                     f6 == 0x08U || f6 == 0x09U || f6 == 0x0AU ||
                     f6 == 0x20U || f6 == 0x21U || f6 == 0x24U || f6 == 0x27U ||
                     (f6 >= 0x28U && f6 <= 0x2FU));
    if (!valid_f6) goto illegal;
    bool uses_frm = (f6 == 0x00U || f6 == 0x02U || f6 == 0x20U || f6 == 0x21U ||
                     f6 == 0x24U || f6 == 0x27U || (f6 >= 0x28U && f6 <= 0x2FU));
    if (uses_frm && frm > 4U) goto illegal;
    if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) ||
        (!is_vf && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        goto illegal;
    }
    uint64_t f_scalar = is_vf
        ? ((sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1])
        : 0ULL;
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t res = 0ULL;
        if (sew_shift == 2U) {
            uint32_t vs2_b = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
            uint32_t op1_b = is_vf ? (uint32_t)f_scalar : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
            float vs2_f = bits_to_f32(vs2_b);
            float op1_f = bits_to_f32(op1_b);
            switch (f6) {
                case 0x00U: /* vfadd */
                    fp_check_addsub_flags_f(ctx, vs2_b, op1_b, vs2_f, op1_f, false);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(vs2_f, op1_f, frm));
                    break;
                case 0x02U: /* vfsub */
                    fp_check_addsub_flags_f(ctx, vs2_b, op1_b, vs2_f, op1_f, true);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(vs2_f, bits_to_f32(op1_b ^ RV_SIGN_MASK_F), frm));
                    break;
                case 0x27U: /* vfrsub: op1 - vs2 */
                    fp_check_addsub_flags_f(ctx, op1_b, vs2_b, op1_f, vs2_f, true);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(op1_f, bits_to_f32(vs2_b ^ RV_SIGN_MASK_F), frm));
                    break;
                case 0x04U: /* vfmin */
                    res = (uint64_t)fp_minmax_f32(ctx, vs2_b, op1_b, false);
                    break;
                case 0x06U: /* vfmax */
                    res = (uint64_t)fp_minmax_f32(ctx, vs2_b, op1_b, true);
                    break;
                case 0x08U: /* vfsgnj */
                    res = (uint64_t)((vs2_b & ~RV_SIGN_MASK_F) | (op1_b & RV_SIGN_MASK_F));
                    break;
                case 0x09U: /* vfsgnjn */
                    res = (uint64_t)((vs2_b & ~RV_SIGN_MASK_F) | ((~op1_b) & RV_SIGN_MASK_F));
                    break;
                case 0x0AU: /* vfsgnjx */
                    res = (uint64_t)(vs2_b ^ (op1_b & RV_SIGN_MASK_F));
                    break;
                case 0x24U: /* vfmul */
                    if (fp_is_snan_f(vs2_b) || fp_is_snan_f(op1_b) ||
                        (isinf(vs2_f) && op1_f == 0.0f) || (vs2_f == 0.0f && isinf(op1_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    res = (uint64_t)fp_canon_f32_bits(vs2_f * op1_f);
                    break;
                case 0x20U: /* vfdiv: vs2 / op1 */
                    if (fp_is_snan_f(vs2_b) || fp_is_snan_f(op1_b) ||
                        (vs2_f == 0.0f && op1_f == 0.0f) || (isinf(vs2_f) && isinf(op1_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (op1_f == 0.0f && !isnan(vs2_f) && !isinf(vs2_f)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = (uint64_t)fp_canon_f32_bits(vs2_f / op1_f);
                    break;
                case 0x21U: /* vfrdiv: op1 / vs2 */
                    if (fp_is_snan_f(op1_b) || fp_is_snan_f(vs2_b) ||
                        (op1_f == 0.0f && vs2_f == 0.0f) || (isinf(op1_f) && isinf(vs2_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (vs2_f == 0.0f && !isnan(op1_f) && !isinf(op1_f)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = (uint64_t)fp_canon_f32_bits(op1_f / vs2_f);
                    break;
                default: { /* 0x28..0x2F FMA */
                    uint32_t vd_b = (uint32_t)vec_get_elem_u(ctx, vd, i, 4U);
                    bool is_macc = (f6 & 4U) != 0U;
                    uint32_t m1_b = op1_b;
                    uint32_t m2_b = is_macc ? vs2_b : vd_b;
                    uint32_t add_b = is_macc ? vd_b : vs2_b;
                    if (fp_is_snan_f(m1_b) || fp_is_snan_f(m2_b) || fp_is_snan_f(add_b)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    bool neg_prod = (f6 & 1U) != 0U;
                    bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                    float a_f = bits_to_f32(neg_prod ? (m1_b ^ RV_SIGN_MASK_F) : m1_b);
                    float b_f = bits_to_f32(m2_b);
                    float c_f = bits_to_f32(neg_add ? (add_b ^ RV_SIGN_MASK_F) : add_b);
                    res = (uint64_t)fp_canon_f32_bits(fp_fma_f32(ctx, a_f, b_f, c_f, frm));
                    break;
                }
            }
        } else {
            uint64_t vs2_b = vec_get_elem_u(ctx, vs2, i, 8U);
            uint64_t op1_b = is_vf ? f_scalar : vec_get_elem_u(ctx, rs1, i, 8U);
            double vs2_d = bits_to_f64(vs2_b);
            double op1_d = bits_to_f64(op1_b);
            switch (f6) {
                case 0x00U:
                    fp_check_addsub_flags_d(ctx, vs2_b, op1_b, vs2_d, op1_d, false);
                    res = fp_canon_f64(fp_add_f64(vs2_d, op1_d, frm));
                    break;
                case 0x02U:
                    fp_check_addsub_flags_d(ctx, vs2_b, op1_b, vs2_d, op1_d, true);
                    res = fp_canon_f64(fp_add_f64(vs2_d, bits_to_f64(op1_b ^ RV_SIGN_MASK_D), frm));
                    break;
                case 0x27U:
                    fp_check_addsub_flags_d(ctx, op1_b, vs2_b, op1_d, vs2_d, true);
                    res = fp_canon_f64(fp_add_f64(op1_d, bits_to_f64(vs2_b ^ RV_SIGN_MASK_D), frm));
                    break;
                case 0x04U:
                    res = fp_minmax_f64(ctx, vs2_b, op1_b, false);
                    break;
                case 0x06U:
                    res = fp_minmax_f64(ctx, vs2_b, op1_b, true);
                    break;
                case 0x08U:
                    res = (vs2_b & ~RV_SIGN_MASK_D) | (op1_b & RV_SIGN_MASK_D);
                    break;
                case 0x09U:
                    res = (vs2_b & ~RV_SIGN_MASK_D) | ((~op1_b) & RV_SIGN_MASK_D);
                    break;
                case 0x0AU:
                    res = vs2_b ^ (op1_b & RV_SIGN_MASK_D);
                    break;
                case 0x24U:
                    if (fp_is_snan_d(vs2_b) || fp_is_snan_d(op1_b) ||
                        (isinf(vs2_d) && op1_d == 0.0) || (vs2_d == 0.0 && isinf(op1_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    res = fp_canon_f64(vs2_d * op1_d);
                    break;
                case 0x20U:
                    if (fp_is_snan_d(vs2_b) || fp_is_snan_d(op1_b) ||
                        (vs2_d == 0.0 && op1_d == 0.0) || (isinf(vs2_d) && isinf(op1_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (op1_d == 0.0 && !isnan(vs2_d) && !isinf(vs2_d)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = fp_canon_f64(vs2_d / op1_d);
                    break;
                case 0x21U:
                    if (fp_is_snan_d(op1_b) || fp_is_snan_d(vs2_b) ||
                        (op1_d == 0.0 && vs2_d == 0.0) || (isinf(op1_d) && isinf(vs2_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (vs2_d == 0.0 && !isnan(op1_d) && !isinf(op1_d)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = fp_canon_f64(op1_d / vs2_d);
                    break;
                default: { /* 0x28..0x2F FMA */
                    uint64_t vd_b = vec_get_elem_u(ctx, vd, i, 8U);
                    bool is_macc = (f6 & 4U) != 0U;
                    uint64_t m1_b = op1_b;
                    uint64_t m2_b = is_macc ? vs2_b : vd_b;
                    uint64_t add_b = is_macc ? vd_b : vs2_b;
                    if (fp_is_snan_d(m1_b) || fp_is_snan_d(m2_b) || fp_is_snan_d(add_b)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    bool neg_prod = (f6 & 1U) != 0U;
                    bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                    double a_d = bits_to_f64(neg_prod ? (m1_b ^ RV_SIGN_MASK_D) : m1_b);
                    double b_d = bits_to_f64(m2_b);
                    double c_d = bits_to_f64(neg_add ? (add_b ^ RV_SIGN_MASK_D) : add_b);
                    res = fp_canon_f64(fp_fma_f64(ctx, a_d, b_d, c_d, frm));
                    break;
                }
            }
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

static bool execute_op_v(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_VEC | RV_STATE_DIRTY_FP;
#endif
    if (!csr_is_vector_enabled(ctx)) goto illegal;
    uint32_t f3 = (insn >> 12) & 0x7U;
    uint32_t vd = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t vs2 = (insn >> 20) & 0x1FU;

    /* Configuration: vsetvli / vsetivli / vsetvl */
    if (f3 == 7U) {
        bool is_imm_avl = false;
        uint64_t new_vtype = 0ULL;
        if ((insn & 0x80000000U) == 0U) {
            new_vtype = (uint64_t)((insn >> 20) & 0x7FFU);
        } else if ((insn & 0xC0000000U) == 0xC0000000U) {
            is_imm_avl = true;
            new_vtype = (uint64_t)((insn >> 20) & 0x3FFU);
        } else if ((insn >> 25) == 0x40U) {
            new_vtype = ctx->regs[vs2];
        } else {
            goto illegal;
        }
        uint32_t sew_s = 0U, vlmax = 0U, nreg = 0U;
        int32_t lmul_s = 0;
        if (!vec_decode_vtype(new_vtype, &sew_s, &lmul_s, &vlmax, &nreg)) {
            ctx->vtype = RV_VTYPE_VILL;
            ctx->vl = 0ULL;
            ctx->vstart = 0ULL;
            if (vd != 0U) ctx->regs[vd] = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        uint64_t new_vl;
        if (is_imm_avl) {
            uint64_t avl = (uint64_t)rs1;
            new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
        } else if (rs1 != 0U) {
            uint64_t avl = ctx->regs[rs1];
            new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
        } else if (vd != 0U) {
            new_vl = (uint64_t)vlmax;
        } else {
            uint32_t old_sew = 0U, old_vlmax = 0U, old_nreg = 0U;
            int32_t old_lmul = 0;
            if (!vec_decode_vtype(ctx->vtype, &old_sew, &old_lmul, &old_vlmax, &old_nreg) || old_vlmax != vlmax) {
                ctx->vtype = RV_VTYPE_VILL;
                ctx->vl = 0ULL;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            new_vl = (ctx->vl > (uint64_t)vlmax) ? (uint64_t)vlmax : ctx->vl;
        }
        ctx->vtype = new_vtype & 0xFFULL;
        ctx->vl = new_vl;
        ctx->vstart = 0ULL;
        if (vd != 0U) ctx->regs[vd] = new_vl;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    bool vm = ((insn >> 25) & 0x1U) != 0U;
    uint32_t f6 = (insn >> 26) & 0x3FU;

    /* Whole-register move (vmv1r/2r/4r/8r.v) — ignores vill & vl! */
    if (f3 == 3U && f6 == 0x27U && vm) {
        uint32_t nreg = rs1 + 1U;
        if ((nreg != 1U && nreg != 2U && nreg != 4U && nreg != 8U) ||
            !vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg)) {
            goto illegal;
        }
        if (vd != vs2) {
            memmove(&ctx->vregs[vd << 1], &ctx->vregs[vs2 << 1], (size_t)nreg * 16U);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    uint32_t sew_shift = 0U, vlmax = 0U, nreg = 0U;
    int32_t lmul_s = 0;
    if (!vec_decode_vtype(ctx->vtype, &sew_shift, &lmul_s, &vlmax, &nreg)) goto illegal;
    uint32_t sew_bytes = 1U << sew_shift;
    uint32_t sew_bits = sew_bytes << 3;
    uint32_t vl = (ctx->vl > (uint64_t)vlmax) ? vlmax : (uint32_t)ctx->vl;
    uint32_t vstart = (uint32_t)ctx->vstart;

    /* OPFVV (1), OPFVF (5) */
    if (f3 == 1U || f3 == 5U) {
        return execute_op_f(ctx, insn, f3 == 5U, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes,
                            lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
    }

    /* OPIVV (0), OPIVI (3), OPIVX (4) */
    if (f3 == 0U || f3 == 3U || f3 == 4U) {
        bool is_vv = (f3 == 0U);
        bool is_vi = (f3 == 3U);
        bool is_vx = (f3 == 4U);
        uint64_t simm5 = (uint64_t)(int64_t)sign_extend32(rs1, 5);
        uint64_t uimm5 = (uint64_t)rs1;
        uint64_t scalar = is_vx ? ctx->regs[rs1] : simm5;
        uint64_t sh_scalar = is_vx ? ctx->regs[rs1] : uimm5;

        /* Widening integer reductions (OPIVV only): vwredsumu.vs (0x30), vwredsum.vs (0x31) */
        if (is_vv && (f6 == 0x30U || f6 == 0x31U)) {
            if (sew_shift > 2U || vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
            if (vl > 0U) {
                uint32_t wide_bytes = sew_bytes << 1;
                uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, wide_bytes);
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t elem = (f6 == 0x30U)
                        ? vec_get_elem_u(ctx, vs2, i, sew_bytes)
                        : (uint64_t)vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    acc = vec_mask_sew(acc + elem, wide_bytes);
                }
                vec_set_elem(ctx, vd, 0U, wide_bytes, acc);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x2CU || f6 == 0x2DU || f6 == 0x2EU || f6 == 0x2FU) { /* vnsrl / vnsra / vnclipu / vnclip */
            uint32_t wide_shift = sew_shift + 1U;
            int32_t wide_lmul = lmul_s + 1;
            if (wide_shift > 3U || wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            uint32_t wide_bytes = 1U << wide_shift;
            uint32_t wide_mask = (wide_bytes << 3) - 1U;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, wide_nreg) ||
                (is_vv && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) goto illegal;
            uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
            uint64_t max_u = (1ULL << sew_bits) - 1ULL;
            int64_t min_s = -(1LL << (sew_bits - 1U));
            int64_t max_s = (1LL << (sew_bits - 1U)) - 1LL;
            bool sat = false;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & wide_mask);
                uint64_t res;
                if (f6 == 0x2CU) {
                    res = vec_get_elem_u(ctx, vs2, i, wide_bytes) >> sh;
                } else if (f6 == 0x2DU) {
                    res = (uint64_t)(vec_get_elem_s(ctx, vs2, i, wide_bytes) >> sh);
                } else if (f6 == 0x2EU) { /* vnclipu */
                    uint64_t a_u = vec_get_elem_u(ctx, vs2, i, wide_bytes);
                    uint64_t v = (sh == 0U) ? a_u : ((a_u >> sh) + vec_vxrm_round_u64(a_u, sh, vxrm));
                    if (v > max_u) { res = max_u; sat = true; }
                    else { res = v; }
                } else { /* 0x2FU: vnclip */
                    int64_t a_s = vec_get_elem_s(ctx, vs2, i, wide_bytes);
                    int64_t v = (sh == 0U) ? a_s : ((a_s >> sh) + (int64_t)vec_vxrm_round_u64((uint64_t)a_s, sh, vxrm));
                    if (v > max_s) { res = (uint64_t)max_s; sat = true; }
                    else if (v < min_s) { res = (uint64_t)min_s; sat = true; }
                    else { res = (uint64_t)v; }
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            if (sat) ctx->vcsr |= 1U;
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if ((f6 >= 0x18U && f6 <= 0x1FU) || f6 == 0x11U || f6 == 0x13U) {
            if ((f6 == 0x1AU || f6 == 0x1BU || f6 == 0x13U) && is_vi) goto illegal;
            if ((f6 == 0x1EU || f6 == 0x1FU) && is_vv) goto illegal;
            if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
            uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
            for (uint32_t i = vstart; i < vl; i++) {
                if (f6 != 0x11U && f6 != 0x13U && !vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                int64_t a_s = vec_sign_extend(a_u, sew_bytes);
                uint64_t b_u = vec_mask_sew(is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar, sew_bytes);
                int64_t b_s = vec_sign_extend(b_u, sew_bytes);
                bool bit = false;
                switch (f6) {
                    case 0x11U: bit = vec_add_carry(a_u, b_u, vm ? 0ULL : (vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL), sew_bytes); break;
                    case 0x13U: bit = vec_sub_borrow(a_u, b_u, vm ? 0ULL : (vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL)); break;
                    case 0x18U: bit = (a_u == b_u); break;
                    case 0x19U: bit = (a_u != b_u); break;
                    case 0x1AU: bit = (a_u < b_u); break;
                    case 0x1BU: bit = (a_s < b_s); break;
                    case 0x1CU: bit = (a_u <= b_u); break;
                    case 0x1DU: bit = (a_s <= b_s); break;
                    case 0x1EU: bit = (a_u > b_u); break;
                    case 0x1FU: bit = (a_s > b_s); break;
                    default: goto illegal;
                }
                vec_set_mask_bit(dst_mask, i, bit);
            }
            ctx->vregs[vd << 1] = dst_mask[0];
            ctx->vregs[(vd << 1) + 1] = dst_mask[1];
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (!vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;

        if (f6 == 0x17U) { /* vmv.v.* / vmerge.* */
            uint64_t out[16];
            if (vm) {
                if (vs2 != 0U || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    uint64_t val = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else {
                if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    uint64_t val = vec_get_mask_bit(ctx, 0U, i)
                        ? (is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar)
                        : vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x10U || f6 == 0x12U) { /* vadc / vsbc */
            if (vm || (f6 == 0x12U && is_vi) || !vec_aligned_group(vs2, nreg) ||
                (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                uint64_t a = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                uint64_t b = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar;
                uint64_t c = vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL;
                vec_buf_set_elem(out, i, sew_bytes, (f6 == 0x10U) ? (a + b + c) : (a - b - c));
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x0CU || f6 == 0x0EU || f6 == 0x0FU) { /* vrgather / vslideup / vslidedown */
            if (!vec_aligned_group(vs2, nreg)) goto illegal;
            uint64_t out[16];
            if (f6 == 0x0CU) {
                if (is_vv && !vec_aligned_group(rs1, nreg)) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t idx = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar;
                    uint64_t val = (idx < (uint64_t)vlmax) ? vec_get_elem_u(ctx, vs2, (uint32_t)idx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else if (f6 == 0x0EU && is_vv) {
                int32_t idx_emul = lmul_s + 1 - (int32_t)sew_shift;
                if (idx_emul < -3 || idx_emul > 3) goto illegal;
                uint32_t idx_nreg = (idx_emul > 0) ? (1U << (uint32_t)idx_emul) : 1U;
                if (!vec_aligned_group(rs1, idx_nreg)) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t idx = vec_get_elem_u(ctx, rs1, i, 2U);
                    uint64_t val = (idx < (uint64_t)vlmax) ? vec_get_elem_u(ctx, vs2, (uint32_t)idx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else if (f6 == 0x0EU) { /* vslideup */
                uint64_t off = sh_scalar;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                uint32_t start = (off > (uint64_t)vstart) ? ((off < (uint64_t)vl) ? (uint32_t)off : vl) : vstart;
                for (uint32_t i = start; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, vec_get_elem_u(ctx, vs2, i - (uint32_t)off, sew_bytes));
                }
            } else { /* vslidedown */
                if (is_vv) goto illegal;
                uint64_t off = sh_scalar;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t sidx = (uint64_t)i + off;
                    uint64_t val = (sidx < (uint64_t)vlmax && sidx >= (uint64_t)i)
                        ? vec_get_elem_u(ctx, vs2, (uint32_t)sidx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
        if ((f6 == 0x02U || f6 == 0x04U || f6 == 0x05U || f6 == 0x06U || f6 == 0x07U ||
             f6 == 0x22U || f6 == 0x23U || f6 == 0x27U) && is_vi) goto illegal;
        if (f6 == 0x03U && is_vv) goto illegal;
        if (f6 != 0x00U && f6 != 0x02U && f6 != 0x03U && f6 != 0x04U && f6 != 0x05U && f6 != 0x06U &&
            f6 != 0x07U && f6 != 0x09U && f6 != 0x0AU && f6 != 0x0BU &&
            f6 != 0x20U && f6 != 0x21U && f6 != 0x22U && f6 != 0x23U && f6 != 0x25U &&
            f6 != 0x27U && f6 != 0x28U && f6 != 0x29U && f6 != 0x2AU && f6 != 0x2BU) {
            goto illegal;
        }
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        uint32_t sh_mask = sew_bits - 1U;
        uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
        uint64_t max_u = (sew_bits == 64U) ? UINT64_MAX : ((1ULL << sew_bits) - 1ULL);
        int64_t min_s = (sew_bits == 64U) ? INT64_MIN : -(1LL << (sew_bits - 1U));
        int64_t max_s = (sew_bits == 64U) ? INT64_MAX : ((1LL << (sew_bits - 1U)) - 1LL);
        bool sat = false;
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
            int64_t a_s = vec_sign_extend(a_u, sew_bytes);
            uint64_t b_u = vec_mask_sew(is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar, sew_bytes);
            int64_t b_s = vec_sign_extend(b_u, sew_bytes);
            uint64_t res = 0ULL;
            switch (f6) {
                case 0x00U: res = a_u + b_u; break;
                case 0x02U: res = a_u - b_u; break;
                case 0x03U: res = b_u - a_u; break;
                case 0x04U: res = (a_u < b_u) ? a_u : b_u; break;
                case 0x05U: res = (a_s < b_s) ? (uint64_t)a_s : (uint64_t)b_s; break;
                case 0x06U: res = (a_u > b_u) ? a_u : b_u; break;
                case 0x07U: res = (a_s > b_s) ? (uint64_t)a_s : (uint64_t)b_s; break;
                case 0x09U: res = a_u & b_u; break;
                case 0x0AU: res = a_u | b_u; break;
                case 0x0BU: res = a_u ^ b_u; break;
                case 0x20U: { /* vsaddu */
                    if (a_u > max_u - b_u) { res = max_u; sat = true; }
                    else { res = a_u + b_u; }
                    break;
                }
                case 0x21U: { /* vsadd */
                    if (sew_bits < 64U) {
                        int64_t sum = a_s + b_s;
                        if (sum > max_s) { res = (uint64_t)max_s; sat = true; }
                        else if (sum < min_s) { res = (uint64_t)min_s; sat = true; }
                        else { res = (uint64_t)sum; }
                    } else {
                        int64_t sum = (int64_t)((uint64_t)a_s + (uint64_t)b_s);
                        if (((a_s ^ sum) & (b_s ^ sum)) < 0) {
                            res = (a_s < 0) ? (uint64_t)INT64_MIN : (uint64_t)INT64_MAX;
                            sat = true;
                        } else {
                            res = (uint64_t)sum;
                        }
                    }
                    break;
                }
                case 0x22U: { /* vssubu */
                    if (a_u < b_u) { res = 0ULL; sat = true; }
                    else { res = a_u - b_u; }
                    break;
                }
                case 0x23U: { /* vssub */
                    if (sew_bits < 64U) {
                        int64_t diff = a_s - b_s;
                        if (diff > max_s) { res = (uint64_t)max_s; sat = true; }
                        else if (diff < min_s) { res = (uint64_t)min_s; sat = true; }
                        else { res = (uint64_t)diff; }
                    } else {
                        int64_t diff = (int64_t)((uint64_t)a_s - (uint64_t)b_s);
                        if (((a_s ^ b_s) & (a_s ^ diff)) < 0) {
                            res = (a_s < 0) ? (uint64_t)INT64_MIN : (uint64_t)INT64_MAX;
                            sat = true;
                        } else {
                            res = (uint64_t)diff;
                        }
                    }
                    break;
                }
                case 0x25U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = a_u << sh;
                    break;
                }
                case 0x27U: { /* vsmul */
                    if (a_s == min_s && b_s == min_s) {
                        res = (uint64_t)max_s;
                        sat = true;
                    } else if (sew_bits < 64U) {
                        int64_t p = a_s * b_s;
                        uint32_t d = sew_bits - 1U;
                        res = (uint64_t)(p >> d) + vec_vxrm_round_u64((uint64_t)p, d, vxrm);
                    } else {
                        __int128 p = (__int128)a_s * (__int128)b_s;
                        uint64_t lo = (uint64_t)p;
                        uint64_t q = (uint64_t)((unsigned __int128)p >> 63);
                        uint64_t vd1 = (lo >> 62) & 1ULL;
                        uint64_t vd0 = (lo >> 63) & 1ULL;
                        bool sticky = (lo & ((1ULL << 62) - 1ULL)) != 0ULL;
                        res = q + vec_vxrm_round_bits(vd0, vd1, sticky, vxrm);
                    }
                    break;
                }
                case 0x28U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = a_u >> sh;
                    break;
                }
                case 0x29U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (uint64_t)(a_s >> sh);
                    break;
                }
                case 0x2AU: { /* vssrl */
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (sh == 0U) ? a_u : ((a_u >> sh) + vec_vxrm_round_u64(a_u, sh, vxrm));
                    break;
                }
                case 0x2BU: { /* vssra */
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (sh == 0U) ? (uint64_t)a_s : ((uint64_t)(a_s >> sh) + vec_vxrm_round_u64((uint64_t)a_s, sh, vxrm));
                    break;
                }
                default: goto illegal;
            }
            vec_buf_set_elem(out, i, sew_bytes, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        if (sat) ctx->vcsr |= 1U;
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* OPMVV (2) */
    if (f3 == 2U) {
        if (f6 >= 0x18U && f6 <= 0x1FU) { /* Mask logical */
            if (!vm) goto illegal;
            uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
            for (uint32_t i = vstart; i < vl; i++) {
                bool a = vec_get_mask_bit(ctx, vs2, i);
                bool b = vec_get_mask_bit(ctx, rs1, i);
                bool r = false;
                switch (f6) {
                    case 0x18U: r = a && !b; break;
                    case 0x19U: r = a && b; break;
                    case 0x1AU: r = a || b; break;
                    case 0x1BU: r = a ^ b; break;
                    case 0x1CU: r = a || !b; break;
                    case 0x1DU: r = !(a && b); break;
                    case 0x1EU: r = !(a || b); break;
                    default:    r = !(a ^ b); break;
                }
                vec_set_mask_bit(dst_mask, i, r);
            }
            ctx->vregs[vd << 1] = dst_mask[0];
            ctx->vregs[(vd << 1) + 1] = dst_mask[1];
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x10U) { /* vmv.x.s, vcpop.m, vfirst.m */
            if (rs1 == 0x00U) {
                if (!vm) goto illegal;
                if (vd != 0U) ctx->regs[vd] = (uint64_t)vec_get_elem_s(ctx, vs2, 0U, sew_bytes);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x10U) {
                if (vstart != 0U) goto illegal;
                uint64_t cnt = 0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if ((vm || vec_get_mask_bit(ctx, 0U, i)) && vec_get_mask_bit(ctx, vs2, i)) cnt++;
                }
                if (vd != 0U) ctx->regs[vd] = cnt;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x11U) {
                if (vstart != 0U) goto illegal;
                uint64_t first = ~0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if ((vm || vec_get_mask_bit(ctx, 0U, i)) && vec_get_mask_bit(ctx, vs2, i)) {
                        first = (uint64_t)i;
                        break;
                    }
                }
                if (vd != 0U) ctx->regs[vd] = first;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            goto illegal;
        }

        if (f6 == 0x14U) { /* vmsbf.m, vmsof.m, vmsif.m, viota.m, vid.v */
            if (rs1 == 0x01U || rs1 == 0x02U || rs1 == 0x03U) {
                if (vstart != 0U || vd == vs2 || (!vm && vd == 0U)) goto illegal;
                uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
                bool seen = false;
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    bool sb = vec_get_mask_bit(ctx, vs2, i);
                    bool ob = false;
                    if (!seen) {
                        if (sb) {
                            seen = true;
                            ob = (rs1 == 0x02U || rs1 == 0x03U);
                        } else {
                            ob = (rs1 == 0x01U || rs1 == 0x03U);
                        }
                    }
                    vec_set_mask_bit(dst_mask, i, ob);
                }
                ctx->vregs[vd << 1] = dst_mask[0];
                ctx->vregs[(vd << 1) + 1] = dst_mask[1];
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x10U) { /* viota.m */
                if (vstart != 0U || !vec_aligned_group(vd, nreg) || (!vm && vd == 0U) ||
                    vec_ranges_overlap(vd, nreg, vs2, 1U)) goto illegal;
                uint64_t out[16];
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                uint64_t acc = 0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, acc);
                    if (vec_get_mask_bit(ctx, vs2, i)) acc++;
                }
                memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x11U) { /* vid.v */
                if (vs2 != 0U || !vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;
                uint64_t out[16];
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, (uint64_t)i);
                }
                memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            goto illegal;
        }

        if (f6 == 0x12U) { /* vzext / vsext */
            uint32_t delta = 0U;
            bool is_signed = false;
            if (rs1 == 0x02U)      { delta = 3U; is_signed = false; }
            else if (rs1 == 0x03U) { delta = 3U; is_signed = true; }
            else if (rs1 == 0x04U) { delta = 2U; is_signed = false; }
            else if (rs1 == 0x05U) { delta = 2U; is_signed = true; }
            else if (rs1 == 0x06U) { delta = 1U; is_signed = false; }
            else if (rs1 == 0x07U) { delta = 1U; is_signed = true; }
            else goto illegal;
            if (sew_shift < delta || (lmul_s - (int32_t)delta) < -3) goto illegal;
            uint32_t src_bytes = 1U << (sew_shift - delta);
            int32_t src_lmul = lmul_s - (int32_t)delta;
            uint32_t src_nreg = (src_lmul > 0) ? (1U << (uint32_t)src_lmul) : 1U;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, src_nreg) || (!vm && vd == 0U)) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t v = is_signed ? (uint64_t)vec_get_elem_s(ctx, vs2, i, src_bytes)
                                       : vec_get_elem_u(ctx, vs2, i, src_bytes);
                vec_buf_set_elem(out, i, sew_bytes, v);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x17U) { /* vcompress.vm */
            if (!vm || vstart != 0U || !vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg)) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            uint32_t di = 0U;
            for (uint32_t i = 0U; i < vl; i++) {
                if (vec_get_mask_bit(ctx, rs1, i)) {
                    vec_buf_set_elem(out, di++, sew_bytes, vec_get_elem_u(ctx, vs2, i, sew_bytes));
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 <= 0x07U) { /* Single-width integer reductions */
            if (vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
            if (vl > 0U) {
                uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, sew_bytes);
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t elem = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    switch (f6) {
                        case 0x00U: acc = vec_mask_sew(acc + elem, sew_bytes); break;
                        case 0x01U: acc &= elem; break;
                        case 0x02U: acc |= elem; break;
                        case 0x03U: acc ^= elem; break;
                        case 0x04U: if (elem < acc) acc = elem; break;
                        case 0x05U: if (vec_sign_extend(elem, sew_bytes) < vec_sign_extend(acc, sew_bytes)) acc = elem; break;
                        case 0x06U: if (elem > acc) acc = elem; break;
                        case 0x07U: if (vec_sign_extend(elem, sew_bytes) > vec_sign_extend(acc, sew_bytes)) acc = elem; break;
                        default: goto illegal;
                    }
                }
                vec_set_elem(ctx, vd, 0U, sew_bytes, acc);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 >= 0x08U && f6 <= 0x0BU) { /* vaaddu, vaadd, vasubu, vasub */
            return execute_vec_avg(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_bytes, nreg, vl, vstart, trap_cause, trap_tval);
        }

        if (f6 >= 0x20U && f6 <= 0x2FU) {
            return execute_vec_muldiv_macc(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_bytes, sew_bits, nreg, vl, vstart, trap_cause, trap_tval);
        }
        if (f6 >= 0x30U && f6 <= 0x3FU) {
            return execute_vec_widening(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes, lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
        }
        goto illegal;
    }

    /* OPMVX (6) */
    if (f3 == 6U) {
        if (f6 >= 0x08U && f6 <= 0x0BU) { /* vaaddu.vx, vaadd.vx, vasubu.vx, vasub.vx */
            return execute_vec_avg(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_bytes, nreg, vl, vstart, trap_cause, trap_tval);
        }
        if (f6 == 0x10U) { /* vmv.s.x */
            if (!vm || vs2 != 0U) goto illegal;
            if (vl > 0U && vstart == 0U) {
                vec_set_elem(ctx, vd, 0U, sew_bytes, ctx->regs[rs1]);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (f6 == 0x0EU || f6 == 0x0FU) { /* vslide1up / vslide1down */
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint64_t x_val = ctx->regs[rs1];
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t v = (f6 == 0x0EU)
                    ? ((i == 0U) ? x_val : vec_get_elem_u(ctx, vs2, i - 1U, sew_bytes))
                    : ((i == vl - 1U) ? x_val : vec_get_elem_u(ctx, vs2, i + 1U, sew_bytes));
                vec_buf_set_elem(out, i, sew_bytes, v);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (f6 >= 0x20U && f6 <= 0x2FU) {
            return execute_vec_muldiv_macc(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_bytes, sew_bits, nreg, vl, vstart, trap_cause, trap_tval);
        }
        if (f6 >= 0x30U && f6 <= 0x3FU) {
            return execute_vec_widening(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes, lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
        }
        goto illegal;
    }

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

/* Shared by the interpreter and translated privileged-instruction exits. */
static bool execute_privileged(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *next_pc) {
    uint32_t f7 = insn >> 25, rd = (insn >> 7) & 31, rs1 = (insn >> 15) & 31;
    uint32_t rs2 = (insn >> 20) & 31;
    if (insn == 0x10200073U) { /* SRET */
        if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U || ctx->privilege < RV_PRIV_S) return false;
        uint64_t mstatus = ctx->mstatus;
        if (ctx->privilege == RV_PRIV_S && (mstatus & RV_MSTATUS_TSR) != 0ULL) return false;
        set_reservation_valid(ctx, 0);
        int spp = ((mstatus & RV_MSTATUS_SPP) != 0ULL) ? RV_PRIV_S : RV_PRIV_U;
        bool spie = (mstatus & RV_MSTATUS_SPIE) != 0ULL;
        uint64_t next_mstatus = (mstatus & ~(RV_MSTATUS_SIE | RV_MSTATUS_SPP | RV_MSTATUS_MPRV)) |
                                RV_MSTATUS_SPIE;
        if (spie) next_mstatus |= RV_MSTATUS_SIE;
        csr_set_mstatus(ctx, next_mstatus);
        ctx->privilege = spp;
        *next_pc = ctx->sepc;
    } else if (insn == 0x30200073U) { /* MRET */
        if (ctx->privilege != RV_PRIV_M) return false;
        set_reservation_valid(ctx, 0);
        uint64_t mstatus = ctx->mstatus;
        int mpp = (int)((mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
        bool mpie = (mstatus & RV_MSTATUS_MPIE) != 0ULL;
        uint64_t next_mstatus = (mstatus & ~(RV_MSTATUS_MIE | RV_MSTATUS_MPP_MASK)) |
                                RV_MSTATUS_MPIE;
        if (mpie) next_mstatus |= RV_MSTATUS_MIE;
        if (mpp != RV_PRIV_M) next_mstatus &= ~RV_MSTATUS_MPRV;
        csr_set_mstatus(ctx, next_mstatus);
        ctx->privilege = mpp;
        *next_pc = ctx->mepc;
    } else if (f7 == 0x09U && rd == 0U) { /* SFENCE.VMA */
        if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U || ctx->privilege < RV_PRIV_S) return false;
        if (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TVM) != 0ULL) return false;
        bool all_asid = (rs2 == 0U);
        uint64_t asid = all_asid ? 0ULL : (ctx->regs[rs2] & 0xFFFFULL);
        if (rs1 == 0U) {
            if (all_asid) {
                tlb_flush(ctx);
                rv64_jit_invalidate_va_cache(ctx);
            } else {
                rv64_tlb_flush_asid(ctx, asid);
                rv64_jit_invalidate_va_asid(ctx, asid);
            }
        } else {
            uint64_t sf_va = ctx->regs[rs1];
            bool flushed_all = all_asid ? rv64_tlb_flush_va(ctx, sf_va)
                                        : rv64_tlb_flush_va_asid(ctx, sf_va, asid);
            if (flushed_all) {
                rv64_jit_invalidate_va_cache(ctx);
            } else {
                rv64_jit_invalidate_va_page(ctx, sf_va);
            }
        }
    } else return false;
    return true;
}
#if RV_JIT_A64
int64_t rv64_jit_helper_priv(aerovm_cpu_t *ctx, uint64_t insn, uint64_t len, uint64_t retired) {
    uint64_t pc = ctx->pc + len;
    if (!execute_privileged(ctx, (uint32_t)insn, &pc))
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ILLEGAL_INSN, insn, retired);
    ctx->pc = pc;
    ctx->jit_flags_dirty = 1;
    ctx->jit_check_irq = 2;
    return retired + 1;
}
#endif


/* Zicboz cbo.zero: zero the aligned 64-byte cache block containing rs1.
 * Uses architectural store permission/translation and SMC notification so
 * zeroed code pages are invalidated just like ordinary stores. Non-RAM
 * targets raise a store access fault (CMOs on device memory are unspecified). */
static int execute_cbo_zero(aerovm_cpu_t *ctx, uint32_t rs1, uint64_t next_pc,
                            uint64_t *trap_cause, uint64_t *trap_tval) {
    (void)next_pc;
    uint64_t base_va = ctx->regs[rs1] & ~(uint64_t)(RV_ZICBOZ_BLOCK_SIZE - 1U);
    bool xlate = needs_data_translation(ctx);
    aerovm_vm_core_t *m = ctx->machine;
    for (uint32_t off = 0U; off < RV_ZICBOZ_BLOCK_SIZE; off += 8U) {
        uint64_t va = base_va + off;
        uint64_t pa = va;
        uint8_t *hp = NULL;
        if (xlate) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, trap_cause, trap_tval))) {
                return STEP_TRAP;
            }
        }
        if (m == NULL || !ram_in_bounds(ctx, pa, 8ULL) || (xlate && hp == NULL)) {
            *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
            *trap_tval = va;
            return STEP_TRAP;
        }
        invalidate_reservation(ctx, pa, 8ULL);
        if (xlate) {
            write_le64(hp + (pa & 0xFFFULL), 0ULL);
        } else {
            ram_write_u64_off(ctx, ram_gpa_offset_fast_m(m, pa), 0ULL);
        }
        rv64_jit_smc_write_range(ctx, ram_gpa_offset_fast_m(m, pa), 8U);
    }
    return STEP_OK;
}

RV_INLINE int execute_insn32(aerovm_cpu_t *ctx, uint32_t insn, int insn_len,
                             uint64_t *out_next_pc, uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t opcode = insn & 0x7FU;
    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t f3 = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t f7 = (insn >> 25) & 0x7FU;

    uint64_t ext = ctx->isa.ext_mask;
    uint64_t pc_align_mask = ((ext & AEROVM_EXT_C) != 0ULL) ? 1ULL : 3ULL;
    uint64_t next_pc = ctx->pc + (uint64_t)(uint32_t)insn_len;

    switch (opcode) {
        case 0x37: { /* LUI */
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(insn & 0xFFFFF000U);
            break;
        }
        case 0x17: { /* AUIPC */
            if (rd != 0U) ctx->regs[rd] = ctx->pc + sext32_to_64(insn & 0xFFFFF000U);
            break;
        }
        case 0x6F: { /* JAL */
            uint64_t target = ctx->pc + imm_j(insn);
            if (RV_UNLIKELY((target & pc_align_mask) != 0ULL)) {
                *trap_cause = RV_CAUSE_INSN_MISALIGNED;
                *trap_tval = target;
                return STEP_TRAP;
            }
            if (rd != 0U) ctx->regs[rd] = next_pc;
            next_pc = target;
            break;
        }
        case 0x67: { /* JALR */
            if (RV_UNLIKELY(f3 != 0U)) goto illegal;
            uint64_t target = (ctx->regs[rs1] + imm_i(insn)) & ~1ULL;
            if (RV_UNLIKELY((target & pc_align_mask) != 0ULL)) {
                *trap_cause = RV_CAUSE_INSN_MISALIGNED;
                *trap_tval = target;
                return STEP_TRAP;
            }
            if (rd != 0U) ctx->regs[rd] = next_pc;
            next_pc = target;
            break;
        }
        case 0x63: { /* BRANCH */
            uint64_t a = ctx->regs[rs1];
            uint64_t b = ctx->regs[rs2];
            bool taken;
            switch (f3) {
                case 0: taken = (a == b); break;
                case 1: taken = (a != b); break;
                case 4: taken = ((int64_t)a < (int64_t)b); break;
                case 5: taken = ((int64_t)a >= (int64_t)b); break;
                case 6: taken = (a < b); break;
                case 7: taken = (a >= b); break;
                default: goto illegal;
            }
            if (taken) {
                uint64_t target = ctx->pc + imm_b(insn);
                if (RV_UNLIKELY((target & pc_align_mask) != 0ULL)) {
                    *trap_cause = RV_CAUSE_INSN_MISALIGNED;
                    *trap_tval = target;
                    return STEP_TRAP;
                }
                next_pc = target;
            }
            break;
        }
        case 0x03: { /* LOAD */
            uint64_t addr = ctx->regs[rs1] + imm_i(insn);
            uint64_t raw = 0ULL;
            int width;
            bool is_signed;
            switch (f3) {
                case 0: width = 1; is_signed = true;  break; /* LB */
                case 1: width = 2; is_signed = true;  break; /* LH */
                case 2: width = 4; is_signed = true;  break; /* LW */
                case 3: width = 8; is_signed = false; break; /* LD */
                case 4: width = 1; is_signed = false; break; /* LBU */
                case 5: width = 2; is_signed = false; break; /* LHU */
                case 6: width = 4; is_signed = false; break; /* LWU */
                default: goto illegal;
            }
            int st = guest_load(ctx, addr, width, is_signed, false, rd, next_pc, &raw, trap_cause, trap_tval);
            if (RV_UNLIKELY(st != STEP_OK)) return st;
            if (rd != 0U) {
                uint64_t val;
                if (width == 1)      val = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                else if (width == 2) val = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                else if (width == 4) val = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                else                 val = raw;
                ctx->regs[rd] = val;
            }
            break;
        }
        case 0x07: { /* LOAD-FP (FLW, FLD) + Vector Load (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!csr_is_fp_enabled(ctx) || (f3 == 3U && (ext & AEROVM_EXT_D) == 0ULL)) goto illegal;
                uint64_t addr = ctx->regs[rs1] + imm_i(insn);
                int width = (f3 == 2U) ? 4 : 8;
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, false, true, rd, next_pc, &raw, trap_cause, trap_tval);
                if (RV_UNLIKELY(st != STEP_OK)) return st;
                ctx->fregs[rd] = (width == 4) ? fp_box_f32_bits((uint32_t)raw) : raw;
#if RV_JIT_A64
                ctx->state_dirty |= RV_STATE_DIRTY_FP;
#endif
                csr_mark_fp_dirty(ctx);
            } else {
                if ((ext & AEROVM_EXT_V) == 0ULL || !execute_vector_load(ctx, insn, trap_cause, trap_tval)) { if ((ext & AEROVM_EXT_V) == 0ULL) goto illegal; return STEP_TRAP; }
            }
            break;
        }
        case 0x23: { /* STORE */
            uint64_t addr = ctx->regs[rs1] + imm_s(insn);
            uint64_t val = ctx->regs[rs2];
            int width;
            switch (f3) {
                case 0: width = 1; break;
                case 1: width = 2; break;
                case 2: width = 4; break;
                case 3: width = 8; break;
                default: goto illegal;
            }
            int st = guest_store(ctx, addr, width, val, next_pc, trap_cause, trap_tval);
            if (RV_UNLIKELY(st != STEP_OK)) return st;
            break;
        }
        case 0x27: { /* STORE-FP (FSW, FSD) + Vector Store (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!csr_is_fp_enabled(ctx) || (f3 == 3U && (ext & AEROVM_EXT_D) == 0ULL)) goto illegal;
                uint64_t addr = ctx->regs[rs1] + imm_s(insn);
                int width = (f3 == 2U) ? 4 : 8;
                uint64_t val = ctx->fregs[rs2];
                int st = guest_store(ctx, addr, width, val, next_pc, trap_cause, trap_tval);
                if (RV_UNLIKELY(st != STEP_OK)) return st;
            } else {
                if ((ext & AEROVM_EXT_V) == 0ULL || !execute_vector_store(ctx, insn, trap_cause, trap_tval)) { if ((ext & AEROVM_EXT_V) == 0ULL) goto illegal; return STEP_TRAP; }
            }
            break;
        }
        case 0x43:
        case 0x47:
        case 0x4B:
        case 0x4F: { /* FMADD / FMSUB / FNMSUB / FNMADD */
            if ((((insn >> 25) & 3U) == 1U && (ext & AEROVM_EXT_D) == 0ULL) || (ext & AEROVM_EXT_F) == 0ULL) goto illegal;
            if (!execute_fma(ctx, opcode, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x53: { /* OP-FP */
            if ((ext & AEROVM_EXT_F) == 0ULL || (((f7 & 1U) != 0U || f7 == 0x20U) && (ext & AEROVM_EXT_D) == 0ULL)) goto illegal;
            if (!execute_op_fp(ctx, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x57: { /* OP-V (RVV 1.0) */
            if ((ext & AEROVM_EXT_V) == 0ULL) goto illegal;
            if (!execute_op_v(ctx, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x13: { /* OP-IMM (64-bit) */
            uint64_t a = ctx->regs[rs1];
            uint64_t imm = imm_i(insn);
            uint64_t res;
            switch (f3) {
                case 0: res = a + imm; break;
                case 2: res = ((int64_t)a < (int64_t)imm) ? 1ULL : 0ULL; break;
                case 3: res = (a < imm) ? 1ULL : 0ULL; break;
                case 4: res = a ^ imm; break;
                case 6: res = a | imm; break;
                case 7: res = a & imm; break;
                case 1: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    uint32_t shamt = imm12 & 0x3FU;
                    if (top6 == 0x00U) {
                        res = a << shamt;
                    } else if (top6 == 0x0AU && (ext & AEROVM_EXT_ZBS) != 0ULL) { /* BSETI (Zbs) */
                        res = a | (1ULL << shamt);
                    } else if (top6 == 0x12U && (ext & AEROVM_EXT_ZBS) != 0ULL) { /* BCLRI (Zbs) */
                        res = a & ~(1ULL << shamt);
                    } else if (top6 == 0x1AU && (ext & AEROVM_EXT_ZBS) != 0ULL) { /* BINVI (Zbs) */
                        res = a ^ (1ULL << shamt);
                    } else if (imm12 == 0x600U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CLZ (Zbb) */
                        res = rv_clz64(a);
                    } else if (imm12 == 0x601U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CTZ (Zbb) */
                        res = rv_ctz64(a);
                    } else if (imm12 == 0x602U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CPOP (Zbb) */
                        res = rv_cpop64(a);
                    } else if (imm12 == 0x604U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* SEXT.B (Zbb) */
                        res = (uint64_t)(int64_t)(int8_t)a;
                    } else if (imm12 == 0x605U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* SEXT.H (Zbb) */
                        res = (uint64_t)(int64_t)(int16_t)a;
                    } else {
                        goto illegal;
                    }
                    break;
                }
                case 5: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    uint32_t shamt = imm12 & 0x3FU;
                    if (top6 == 0x00U) {
                        res = a >> shamt;
                    } else if (top6 == 0x10U) {
                        res = (uint64_t)((int64_t)a >> shamt);
                    } else if (top6 == 0x18U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* RORI (Zbb) */
                        res = rv_ror64(a, shamt);
                    } else if (top6 == 0x12U && (ext & AEROVM_EXT_ZBS) != 0ULL) { /* BEXTI (Zbs) */
                        res = (a >> shamt) & 1ULL;
                    } else if (imm12 == 0x287U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* ORC.B (Zbb) */
                        res = rv_orc_b(a);
                    } else if (imm12 == 0x6B8U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* REV8 (Zbb RV64) */
                        res = __builtin_bswap64(a);
                    } else {
                        goto illegal;
                    }
                    break;
                }
                default: goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            break;
        }
        case 0x1B: { /* OP-IMM-32 (RV64I word ops + Zba SLLI.UW + Zbb CLZW/CTZW/CPOPW/RORIW) */
            uint32_t a = (uint32_t)ctx->regs[rs1];
            uint32_t res;
            switch (f3) {
                case 0: /* ADDIW */
                    res = a + (uint32_t)imm_i(insn);
                    break;
                case 1: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    if (f7 == 0x00U) { /* SLLIW */
                        res = a << (rs2 & 0x1FU);
                    } else if (top6 == 0x02U && (ext & AEROVM_EXT_ZBA) != 0ULL) { /* SLLI.UW (Zba: full 64-bit) */
                        if (rd != 0U) ctx->regs[rd] = ((uint64_t)a) << (imm12 & 0x3FU);
                        goto op_imm_32_done;
                    } else if (imm12 == 0x600U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CLZW (Zbb) */
                        res = rv_clz32(a);
                    } else if (imm12 == 0x601U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CTZW (Zbb) */
                        res = rv_ctz32(a);
                    } else if (imm12 == 0x602U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CPOPW (Zbb) */
                        res = rv_cpop32(a);
                    } else {
                        goto illegal;
                    }
                    break;
                }
                case 5: /* SRLIW / SRAIW / RORIW */
                    if (f7 == 0x00U) {
                        res = a >> (rs2 & 0x1FU);
                    } else if (f7 == 0x20U) {
                        res = (uint32_t)((int32_t)a >> (rs2 & 0x1FU));
                    } else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* RORIW (Zbb) */
                        res = rv_ror32(a, rs2 & 0x1FU);
                    } else {
                        goto illegal;
                    }
                    break;
                default: goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(res);
op_imm_32_done:
            break;
        }
        case 0x33: { /* OP (64-bit R-type + RV64M) */
            uint64_t a = ctx->regs[rs1];
            uint64_t b = ctx->regs[rs2];
            uint64_t res;
            if (f7 == 0x01U) {
                if ((ext & AEROVM_EXT_M) == 0ULL) goto illegal;
                switch (f3) {
                    case 0: res = a * b; break;
                    case 1: /* MULH */
                        res = (uint64_t)((unsigned __int128)((__int128)(int64_t)a * (__int128)(int64_t)b) >> 64);
                        break;
                    case 2: /* MULHSU */
                        res = (uint64_t)((unsigned __int128)((__int128)(int64_t)a * (__int128)(uint64_t)b) >> 64);
                        break;
                    case 3: /* MULHU */
                        res = (uint64_t)(((unsigned __int128)a * (unsigned __int128)b) >> 64);
                        break;
                    case 4: /* DIV */
                        if (b == 0ULL) res = UINT64_MAX;
                        else if ((int64_t)a == INT64_MIN && (int64_t)b == -1LL) res = (uint64_t)INT64_MIN;
                        else res = (uint64_t)((int64_t)a / (int64_t)b);
                        break;
                    case 5: /* DIVU */
                        res = (b == 0ULL) ? UINT64_MAX : (a / b);
                        break;
                    case 6: /* REM */
                        if (b == 0ULL) res = a;
                        else if ((int64_t)a == INT64_MIN && (int64_t)b == -1LL) res = 0ULL;
                        else res = (uint64_t)((int64_t)a % (int64_t)b);
                        break;
                    case 7: /* REMU */
                        res = (b == 0ULL) ? a : (a % b);
                        break;
                    default: goto illegal;
                }
            } else {
                switch (f3) {
                    case 0:
                        if (f7 == 0x00U) res = a + b;
                        else if (f7 == 0x20U) res = a - b;
                        else goto illegal;
                        break;
                    case 1:
                        if (f7 == 0x00U) res = a << (b & 0x3FU);
                        else if (f7 == 0x14U && (ext & AEROVM_EXT_ZBS)) res = a | (1ULL << (b & 0x3FU)); /* BSET */
                        else if (f7 == 0x24U && (ext & AEROVM_EXT_ZBS)) res = a & ~(1ULL << (b & 0x3FU)); /* BCLR */
                        else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB)) res = rv_rol64(a, (uint32_t)b); /* ROL */
                        else if (f7 == 0x34U && (ext & AEROVM_EXT_ZBS)) res = a ^ (1ULL << (b & 0x3FU)); /* BINV */
                        else goto illegal;
                        break;
                    case 2:
                        if (f7 == 0x00U) res = ((int64_t)a < (int64_t)b) ? 1ULL : 0ULL;
                        else if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA)) res = (a << 1) + b; /* SH1ADD */
                        else goto illegal;
                        break;
                    case 3:
                        if (f7 != 0x00U) goto illegal;
                        res = (a < b) ? 1ULL : 0ULL;
                        break;
                    case 4:
                        if (f7 == 0x00U) res = a ^ b;
                        else if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB)) res = ((int64_t)a < (int64_t)b) ? a : b; /* MIN */
                        else if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA)) res = (a << 2) + b; /* SH2ADD */
                        else if (f7 == 0x20U && (ext & AEROVM_EXT_ZBB)) res = ~(a ^ b); /* XNOR */
                        else goto illegal;
                        break;
                    case 5:
                        if (f7 == 0x00U) res = a >> (b & 0x3FU);
                        else if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB)) res = (a < b) ? a : b; /* MINU */
                        else if (f7 == 0x07U && (ext & AEROVM_EXT_ZICOND)) res = (b == 0ULL) ? 0ULL : a; /* CZERO.EQZ */
                        else if (f7 == 0x20U) res = (uint64_t)((int64_t)a >> (b & 0x3FU));
                        else if (f7 == 0x24U && (ext & AEROVM_EXT_ZBS)) res = (a >> (b & 0x3FU)) & 1ULL; /* BEXT */
                        else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB)) res = rv_ror64(a, (uint32_t)b); /* ROR */
                        else goto illegal;
                        break;
                    case 6:
                        if (f7 == 0x00U) res = a | b;
                        else if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB)) res = ((int64_t)a > (int64_t)b) ? a : b; /* MAX */
                        else if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA)) res = (a << 3) + b; /* SH3ADD */
                        else if (f7 == 0x20U && (ext & AEROVM_EXT_ZBB)) res = a | ~b; /* ORN */
                        else goto illegal;
                        break;
                    case 7:
                        if (f7 == 0x00U) res = a & b;
                        else if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB)) res = (a > b) ? a : b; /* MAXU */
                        else if (f7 == 0x07U && (ext & AEROVM_EXT_ZICOND)) res = (b != 0ULL) ? 0ULL : a; /* CZERO.NEZ */
                        else if (f7 == 0x20U && (ext & AEROVM_EXT_ZBB)) res = a & ~b; /* ANDN */
                        else goto illegal;
                        break;
                    default: goto illegal;
                }
            }
            if (rd != 0U) ctx->regs[rd] = res;
            break;
        }
        case 0x3B: { /* OP-32 (RV64I/M word R-type + Zba *.UW + Zbb ZEXT.H/ROLW/RORW) */
            if (f7 == 0x04U && f3 == 0U && (ext & AEROVM_EXT_ZBA)) { /* ADD.UW (Zba: full 64-bit) */
                if (rd != 0U) ctx->regs[rd] = ((uint64_t)(uint32_t)ctx->regs[rs1]) + ctx->regs[rs2];
                break;
            }
            if (f7 == 0x10U && (f3 == 2U || f3 == 4U || f3 == 6U) && (ext & AEROVM_EXT_ZBA)) { /* SH{1,2,3}ADD.UW (Zba: full 64-bit) */
                uint32_t sh = f3 >> 1;
                if (rd != 0U) ctx->regs[rd] = (((uint64_t)(uint32_t)ctx->regs[rs1]) << sh) + ctx->regs[rs2];
                break;
            }
            if (f7 == 0x04U && f3 == 4U && rs2 == 0U && (ext & AEROVM_EXT_ZBB)) { /* ZEXT.H (Zbb RV64) */
                if (rd != 0U) ctx->regs[rd] = (uint64_t)(uint16_t)ctx->regs[rs1];
                break;
            }
            uint32_t a = (uint32_t)ctx->regs[rs1];
            uint32_t b = (uint32_t)ctx->regs[rs2];
            uint32_t res;
            if (f7 == 0x01U) {
                if ((ext & AEROVM_EXT_M) == 0ULL) goto illegal;
                switch (f3) {
                    case 0: res = a * b; break;
                    case 4: /* DIVW */
                        if (b == 0U) res = UINT32_MAX;
                        else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = (uint32_t)INT32_MIN;
                        else res = (uint32_t)((int32_t)a / (int32_t)b);
                        break;
                    case 5: /* DIVUW */
                        res = (b == 0U) ? UINT32_MAX : (a / b);
                        break;
                    case 6: /* REMW */
                        if (b == 0U) res = a;
                        else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = 0U;
                        else res = (uint32_t)((int32_t)a % (int32_t)b);
                        break;
                    case 7: /* REMUW */
                        res = (b == 0U) ? a : (a % b);
                        break;
                    default: goto illegal;
                }
            } else {
                switch (f3) {
                    case 0:
                        if (f7 == 0x00U) res = a + b;
                        else if (f7 == 0x20U) res = a - b;
                        else goto illegal;
                        break;
                    case 1:
                        if (f7 == 0x00U) res = a << (b & 0x1FU);
                        else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB)) res = rv_rol32(a, b); /* ROLW */
                        else goto illegal;
                        break;
                    case 5:
                        if (f7 == 0x00U) res = a >> (b & 0x1FU);
                        else if (f7 == 0x20U) res = (uint32_t)((int32_t)a >> (b & 0x1FU));
                        else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB)) res = rv_ror32(a, b); /* RORW */
                        else goto illegal;
                        break;
                    default: goto illegal;
                }
            }
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(res);
            break;
        }
        case 0x0F: { /* MISC-MEM (FENCE, FENCE.I, Zicboz cbo.zero) */
            if (f3 == 2U) {
                /* cbo.zero: funct12=0x004, rd=0, any rs1 */
                if ((ext & AEROVM_EXT_ZICBOZ) == 0ULL || (insn >> 20) != 0x004U || rd != 0U) {
                    goto illegal;
                }
                int st = execute_cbo_zero(ctx, rs1, next_pc, trap_cause, trap_tval);
                if (st != STEP_OK) {
                    return st;
                }
                break;
            }
            if (f3 != 0U && (f3 != 1U || (ext & AEROVM_EXT_ZIFENCEI) == 0ULL)) {
                goto illegal;
            }
            if (ctx->num_harts > 1U) {
                if (f3 == 0U) {
                    uint32_t pred = (insn >> 24) & 0xFU;
                    uint32_t succ = (insn >> 20) & 0xFU;
                    /* Weakly ordered hosts also need load/load and store/store barriers. */
#if defined(__aarch64__)
                    if (pred && succ) {
#else
                    if ((pred & 5U) != 0U && (succ & 10U) != 0U) {
#endif
                        __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    }
                } else {
                    __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    (void)rv64_process_async_flags(ctx);
                }
            }
            break;
        }
        case 0x2F: { /* AMO (RV64A) */
            if ((ext & AEROVM_EXT_A) == 0ULL) goto illegal;
            if (!execute_atomic(ctx, insn, rd, f3, rs1, rs2, trap_cause, trap_tval)) {
                return STEP_TRAP;
            }
            break;
        }
        case 0x73: { /* SYSTEM */
            if (f3 == 0U) {
                if (insn == 0x00000073U) { /* ECALL */
                    if (ctx->privilege == RV_PRIV_U) {
                        *trap_cause = RV_CAUSE_ECALL_U;
                        *trap_tval = 0ULL;
                        return STEP_TRAP;
                    } else if (ctx->privilege == RV_PRIV_S) {
                        if (ctx->host_sbi_enabled != 0) {
                            ctx->pending_ecall_len = insn_len;
                            return STEP_SBI_ECALL;
                        }
                        *trap_cause = RV_CAUSE_ECALL_S;
                        *trap_tval = 0ULL;
                        return STEP_TRAP;
                    } else {
                        ctx->pending_ecall_len = insn_len;
                        return STEP_ECALL;
                    }
                } else if (insn == 0x00100073U) { /* EBREAK */
                    *trap_cause = RV_CAUSE_BREAKPOINT;
                    *trap_tval = ctx->pc;
                    return STEP_TRAP;
                } else if (insn == 0x10500073U) { /* WFI */
                    if (ctx->privilege == RV_PRIV_U ||
                        (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TW) != 0ULL)) {
                        goto illegal;
                    }
                    *out_next_pc = next_pc;
                    return STEP_WFI;
                } else if (!execute_privileged(ctx, insn, &next_pc)) {
                    goto illegal;
                }
            } else {
                if ((ext & AEROVM_EXT_ZICSR) == 0ULL) goto illegal;
                if (!execute_csr(ctx, insn, rd, f3, rs1, trap_cause, trap_tval)) {
                    return STEP_TRAP;
                }
            }
            break;
        }
        case 0x0B:
        case 0x2B:
        case 0x5B:
        case 0x7B: {
            uint32_t slot = (opcode == 0x0BU) ? 0U : (opcode == 0x2BU) ? 1U : (opcode == 0x5BU) ? 2U : 3U;
            aerovm_vm_core_t *cm = ctx->machine;
            if (cm == NULL || cm->custom_insn[slot] == NULL) goto illegal;
            if (!cm->custom_insn[slot](cm->public_handle, ctx->hart_id, insn,
                                       cm->custom_insn_user[slot], &next_pc)) {
                goto illegal;
            }
            ctx->regs[0] = 0ULL;
            break;
        }
        default:
            goto illegal;
    }

    *out_next_pc = next_pc;
    return STEP_OK;

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return STEP_TRAP;
}

#endif /* AEROVM_CORE_RVV_H */

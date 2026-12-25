/*
 * AeroVM Layer 2 — RISC-V 64 (RV64IMACFD + Zba/Zbb/Zbs/Zicond) Scalar Reference Interpreter
 */
#ifndef AEROVM_GUEST_RV64_INTERP_H
#define AEROVM_GUEST_RV64_INTERP_H

/* ============================================================================
 * Instruction Immediates & Core RV64IMACFD Execution
 * ========================================================================== */

RV_INLINE uint64_t imm_i(uint32_t insn) {
    return (uint64_t)(int64_t)sign_extend32(insn >> 20, 12);
}

RV_INLINE uint64_t imm_s(uint32_t insn) {
    uint32_t raw = ((insn >> 7) & 0x1FU) | (((insn >> 25) & 0x7FU) << 5);
    return (uint64_t)(int64_t)sign_extend32(raw, 12);
}

RV_INLINE uint64_t imm_b(uint32_t insn) {
    uint32_t raw = (((insn >> 31) & 1U) << 12) | (((insn >> 7) & 1U) << 11) |
                   (((insn >> 25) & 0x3FU) << 5) | (((insn >> 8) & 0xFU) << 1);
    return (uint64_t)(int64_t)sign_extend32(raw, 13);
}

RV_INLINE uint64_t imm_j(uint32_t insn) {
    uint32_t raw = (((insn >> 31) & 1U) << 20) | (((insn >> 12) & 0xFFU) << 12) |
                   (((insn >> 20) & 1U) << 11) | (((insn >> 21) & 0x3FFU) << 1);
    return (uint64_t)(int64_t)sign_extend32(raw, 21);
}

enum {
    STEP_OK         = 0,
    STEP_TRAP       = 1,
    STEP_ECALL      = 2,
    STEP_SBI_ECALL  = 3,
    STEP_WFI        = 4,
    STEP_MMIO_READ  = 5,
    STEP_MMIO_WRITE = 6
};

/*
 * Performs a guest load of width 1/2/4/8 bytes at virtual address `va`.
 * Returns STEP_OK (storing value into *out_val), STEP_TRAP, or STEP_MMIO_READ.
 */
RV_INLINE bool fast_uart_tx_append(aerovm_vm_core_t *m, uint8_t ch) {
    if (RV_UNLIKELY(m == NULL || m->fast_uart_tx_ring == NULL)) {
        return false;
    }
    while (__atomic_exchange_n(&m->fast_uart_tx_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    uint32_t cap = m->fast_uart_tx_cap;
    uint32_t count = __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_RELAXED);
    uint32_t tail = m->fast_uart_tx_tail;
    if (RV_UNLIKELY(count >= cap)) {
        m->fast_uart_tx_head = (m->fast_uart_tx_head + 1U) % cap;
        count--;
    }
    m->fast_uart_tx_ring[tail] = ch;
    tail++;
    if (tail >= cap) tail = 0U;
    m->fast_uart_tx_tail = tail;
    __atomic_store_n(&m->fast_uart_tx_count, count + 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
    return true;
}

RV_INLINE int guest_load(aerovm_cpu_t *ctx, uint64_t va, int width, bool is_signed, bool is_fp,
                         uint32_t rd, uint64_t next_pc, uint64_t *out_val,
                         uint64_t *trap_cause, uint64_t *trap_tval) {
    bool xlate = needs_data_translation(ctx);
    uint64_t pa = va;
    uint8_t *hp = NULL;

    if (xlate) {
        uint32_t page_off = (uint32_t)(va & 0xFFFULL);
        if (RV_LIKELY(page_off <= (uint32_t)(4096 - width))) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, trap_cause, trap_tval))) {
                return STEP_TRAP;
            }
            if (RV_LIKELY(hp != NULL)) {
                uint64_t raw;
                switch (width) {
                    case 1: raw = hp[page_off]; break;
                    case 2: raw = read_le16(hp + page_off); break;
                    case 4: raw = read_le32(hp + page_off); break;
                    default: raw = read_le64(hp + page_off); break;
                }
                *out_val = raw;
                return STEP_OK;
            }
        } else {
            /* Cross-4KiB-page virtual load */
            uint64_t pas[8];
            aerovm_vm_core_t *m = ctx->machine;
            bool all_ram = true;
            bool all_vram = (m->vram_pixels != NULL);
            bool all_fast = true;
            for (int i = 0; i < width; i++) {
                if (RV_UNLIKELY(!mmu_translate(ctx, va + (uint64_t)i, RV_ACC_LOAD, &pas[i], NULL, trap_cause, trap_tval))) {
                    return STEP_TRAP;
                }
                bool in_ram = ram_in_bounds(ctx, pas[i], 1ULL);
                bool in_vram = vram_in_bounds(ctx, pas[i], 1ULL);
                if (!in_ram) {
                    all_ram = false;
                }
                if (all_vram && !in_vram) {
                    all_vram = false;
                }
                if (!in_ram && !in_vram && pflash_resolve_read_page(ctx, pas[i] & ~0xFFFULL) == NULL) {
                    all_fast = false;
                }
            }
            if (all_ram) {
                uint64_t raw = 0ULL;
                for (int i = 0; i < width; i++) {
                    raw |= ((uint64_t)ram_read_u8_off(ctx, ram_gpa_offset_fast_m(m, pas[i]))) << (i * 8);
                }
                *out_val = raw;
                return STEP_OK;
            }
            if (all_vram) {
                uint64_t raw = 0ULL;
                for (int i = 0; i < width; i++) {
                    uint64_t voff = 0ULL;
                    (void)vram_resolve_offset(ctx, pas[i], 1ULL, &voff);
                    raw |= vram_read(ctx, voff, 1) << (i * 8);
                }
                *out_val = raw;
                return STEP_OK;
            }
            if (all_fast) {
                uint64_t raw = 0ULL;
                for (int i = 0; i < width; i++) {
                    uint8_t b;
                    uint64_t voff = 0ULL;
                    if (ram_in_bounds(ctx, pas[i], 1ULL)) {
                        b = ram_read_u8_off(ctx, ram_gpa_offset_fast_m(m, pas[i]));
                    } else if (vram_resolve_offset(ctx, pas[i], 1ULL, &voff)) {
                        b = (uint8_t)vram_read(ctx, voff, 1);
                    } else {
                        const uint8_t *pf_pg = pflash_resolve_read_page(ctx, pas[i] & ~0xFFFULL);
                        b = pf_pg[pas[i] & 0xFFFULL];
                    }
                    raw |= ((uint64_t)b) << (i * 8);
                }
                *out_val = raw;
                return STEP_OK;
            }
            /* Check if contiguous MMIO */
            bool contiguous = true;
            for (int i = 1; i < width; i++) {
                if (pas[i] != pas[0] + (uint64_t)i) {
                    contiguous = false;
                    break;
                }
            }
            if (!contiguous) {
                *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
                *trap_tval = pas[0];
                return STEP_TRAP;
            }
            pa = pas[0];
            goto mmio_handoff;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        uint64_t off = ram_gpa_offset_fast_m(ctx->machine, pa);
        switch (width) {
            case 1: *out_val = ram_read_u8_off(ctx, off); break;
            case 2: *out_val = ram_read_u16_off(ctx, off); break;
            case 4: *out_val = ram_read_u32_off(ctx, off); break;
            default: *out_val = ram_read_u64_off(ctx, off); break;
        }
        return STEP_OK;
    }

    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)width, &voff)) {
            *out_val = vram_read(ctx, voff, width);
            return STEP_OK;
        }
    }

    {
        uint64_t pf_val = 0ULL;
        if (pflash_read_phys(ctx, pa, width, &pf_val)) {
            *out_val = pf_val;
            return STEP_OK;
        }
    }

    if (RV_UNLIKELY(ctx->machine->aux_mem_count > 0U)) {
        const rv64_aux_mem_slot_t *asl = aux_mem_find_const_m(ctx->machine, pa, (uint64_t)width);
        if (asl != NULL) {
            const uint8_t *ap = asl->data + (pa - asl->base);
            switch (width) {
                case 1: *out_val = ap[0]; break;
                case 2: *out_val = read_le16(ap); break;
                case 4: *out_val = read_le32(ap); break;
                default: *out_val = read_le64(ap); break;
            }
            return STEP_OK;
        }
    }

mmio_handoff:
    {
        aerovm_vm_core_t *fam = ctx->machine;
        uint64_t fbase = (fam != NULL) ? __atomic_load_n(&fam->fast_uart_base, __ATOMIC_ACQUIRE) : 0ULL;
        if (RV_UNLIKELY(fbase != 0ULL) &&
            pa == fbase + 5ULL && width == 1 && !is_fp &&
            __atomic_load_n(&fam->fast_uart_rx_pending, __ATOMIC_ACQUIRE) == 0U) {
            *out_val = 0x60ULL; /* LSR_THRE | LSR_TEMT */
            return STEP_OK;
        }
    }
    ctx->mmio_pending = 1;
    ctx->mmio_is_write = 0;
    ctx->mmio_rd = (int32_t)rd;
    ctx->mmio_is_fp = is_fp ? 1 : 0;
    ctx->mmio_is_signed = is_signed ? 1 : 0;
    ctx->mmio_width = width;
    ctx->mmio_next_pc = next_pc;
    ctx->mmio_va = va;
    ctx->mmio_phys_addr = pa;
    ctx->mmio_write_val = 0ULL;
    return STEP_MMIO_READ;
}

/*
 * Performs a guest store of width 1/2/4/8 bytes at virtual address `va`.
 * Returns STEP_OK, STEP_TRAP, or STEP_MMIO_WRITE.
 */
RV_INLINE int guest_store(aerovm_cpu_t *ctx, uint64_t va, int width, uint64_t val, uint64_t next_pc,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    bool xlate = needs_data_translation(ctx);
    uint64_t pa = va;
    uint8_t *hp = NULL;

    if (xlate) {
        uint32_t page_off = (uint32_t)(va & 0xFFFULL);
        if (RV_LIKELY(page_off <= (uint32_t)(4096 - width))) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, trap_cause, trap_tval))) {
                return STEP_TRAP;
            }
            if (RV_LIKELY(hp != NULL)) {
                invalidate_reservation(ctx, pa, (uint64_t)width);
                switch (width) {
                    case 1: hp[page_off] = (uint8_t)val; break;
                    case 2: write_le16(hp + page_off, (uint16_t)val); break;
                    case 4: write_le32(hp + page_off, (uint32_t)val); break;
                    default: write_le64(hp + page_off, val); break;
                }
                rv64_jit_smc_write_range(ctx, ram_gpa_offset_fast_m(ctx->machine, pa), (uint32_t)width);
                return STEP_OK;
            }
        } else {
            /* Translate all byte addresses first so second-page fault leaves memory unmodified */
            uint64_t pas[8];
            aerovm_vm_core_t *m = ctx->machine;
            bool all_ram = true;
            bool all_vram = (m->vram_pixels != NULL);
            for (int i = 0; i < width; i++) {
                if (RV_UNLIKELY(!mmu_translate(ctx, va + (uint64_t)i, RV_ACC_STORE, &pas[i], NULL, trap_cause, trap_tval))) {
                    return STEP_TRAP;
                }
                if (!ram_in_bounds(ctx, pas[i], 1ULL)) {
                    all_ram = false;
                }
                if (all_vram && !vram_in_bounds(ctx, pas[i], 1ULL)) {
                    all_vram = false;
                }
            }
            if (all_ram) {
                for (int i = 0; i < width; i++) {
                    invalidate_reservation(ctx, pas[i], 1ULL);
                    ram_write_u8_off(ctx, ram_gpa_offset_fast_m(m, pas[i]),
                                     (uint8_t)((val >> (i * 8)) & 0xFFULL));
                }
                return STEP_OK;
            }
            if (all_vram) {
                for (int i = 0; i < width; i++) {
                    uint64_t voff = 0ULL;
                    (void)vram_resolve_offset(ctx, pas[i], 1ULL, &voff);
                    invalidate_reservation(ctx, pas[i], 1ULL);
                    vram_write(ctx, voff, 1, (val >> (i * 8)) & 0xFFULL);
                }
                return STEP_OK;
            }
            bool contiguous = true;
            for (int i = 1; i < width; i++) {
                if (pas[i] != pas[0] + (uint64_t)i) {
                    contiguous = false;
                    break;
                }
            }
            if (!contiguous) {
                *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                *trap_tval = pas[0];
                return STEP_TRAP;
            }
            pa = pas[0];
            goto mmio_handoff;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        invalidate_reservation(ctx, pa, (uint64_t)width);
        uint64_t off = ram_gpa_offset_fast_m(ctx->machine, pa);
        switch (width) {
            case 1: ram_write_u8_off(ctx, off, (uint8_t)val); break;
            case 2: ram_write_u16_off(ctx, off, (uint16_t)val); break;
            case 4: ram_write_u32_off(ctx, off, (uint32_t)val); break;
            default: ram_write_u64_off(ctx, off, val); break;
        }
        return STEP_OK;
    }

    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)width, &voff)) {
            invalidate_reservation(ctx, pa, (uint64_t)width);
            vram_write(ctx, voff, width, val);
            return STEP_OK;
        }
    }

    if (RV_UNLIKELY(ctx->machine->aux_mem_count > 0U)) {
        rv64_aux_mem_slot_t *asl = aux_mem_find_m(ctx->machine, pa, (uint64_t)width);
        if (asl != NULL) {
            if (asl->read_only != 0U) {
                *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                *trap_tval = pa;
                return STEP_TRAP;
            }
            invalidate_reservation(ctx, pa, (uint64_t)width);
            uint8_t *ap = asl->data + (pa - asl->base);
            switch (width) {
                case 1: ap[0] = (uint8_t)val; break;
                case 2: write_le16(ap, (uint16_t)val); break;
                case 4: write_le32(ap, (uint32_t)val); break;
                default: write_le64(ap, val); break;
            }
            aux_mem_flush_jit_m(ctx->machine, asl);
            return STEP_OK;
        }
    }

mmio_handoff:
    {
        aerovm_vm_core_t *fam = ctx->machine;
        uint64_t fbase = (fam != NULL) ? __atomic_load_n(&fam->fast_uart_base, __ATOMIC_ACQUIRE) : 0ULL;
        if (RV_UNLIKELY(fbase != 0ULL) &&
            pa == fbase && width <= 4 &&
            __atomic_load_n(&fam->fast_uart_tx_enabled, __ATOMIC_ACQUIRE) != 0U) {
            invalidate_reservation(ctx, pa, (uint64_t)width);
            if (RV_LIKELY(fast_uart_tx_append(fam, (uint8_t)val))) {
                return STEP_OK;
            }
        }
    }
    invalidate_reservation(ctx, pa, (uint64_t)width);
    ctx->mmio_pending = 1;
    ctx->mmio_is_write = 1;
    ctx->mmio_rd = 0;
    ctx->mmio_is_fp = 0;
    ctx->mmio_is_signed = 0;
    ctx->mmio_width = width;
    ctx->mmio_next_pc = next_pc;
    ctx->mmio_va = va;
    ctx->mmio_phys_addr = pa;
    ctx->mmio_write_val = val;
    return STEP_MMIO_WRITE;
}

static bool execute_atomic(aerovm_cpu_t *ctx, uint32_t insn, uint32_t rd, uint32_t f3,
                           uint32_t rs1, uint32_t rs2,
                           uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t f5 = (insn >> 27) & 0x1FU;

    aerovm_vm_core_t *m = ctx->machine;
    const bool is_la64 = RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64);

    /* Validate RV64A / canonical LA64 AMCAS (f5=0x05) encoding before alignment or translation. */
    if (f3 != 2U && f3 != 3U) {
        goto illegal;
    }
    bool is_lr = (f5 == 0x02U);
    bool is_sc = (f5 == 0x03U);
    if (is_lr) {
        if (rs2 != 0U) {
            goto illegal;
        }
    } else if (!is_sc &&
               !(is_la64 && f5 == 0x05U) &&
               f5 != 0x01U && f5 != 0x00U && f5 != 0x04U &&
               f5 != 0x0CU && f5 != 0x08U && f5 != 0x10U &&
               f5 != 0x14U && f5 != 0x18U && f5 != 0x1CU) {
        goto illegal;
    }
    const uint64_t sc_ok_val   = is_la64 ? 1ULL : 0ULL;
    const uint64_t sc_fail_val = is_la64 ? 0ULL : 1ULL;
    bool smp = (ctx->num_harts > 1U);
    uint64_t addr = ctx->regs[rs1];
    bool xlate = needs_data_translation(ctx);

    if (f3 == 2U) { /* 32-bit .W */
        if ((addr & 3ULL) != 0ULL) {
            *trap_cause = is_la64 ? LA64_EXCCODE_ALE : (is_lr ? RV_CAUSE_LOAD_MISALIGNED : RV_CAUSE_STORE_MISALIGNED);
            *trap_tval = addr;
            return false;
        }
        if (is_lr) { /* LR.W */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_LOAD, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            if (!ram_in_bounds(ctx, pa, 4ULL)) {
                *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_LOAD_ACCESS_FAULT;
                *trap_tval = is_la64 ? addr : pa;
                return false;
            }
            uint64_t off = ram_gpa_offset_fast_m(m, pa);
            uint32_t val;
            if (smp) {
                uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                if (RV_UNLIKELY(page == NULL)) {
                    *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_LOAD_ACCESS_FAULT;
                    *trap_tval = is_la64 ? addr : pa;
                    return false;
                }
                uint32_t *ptr = (uint32_t *)(page + (off & RV_RAM_PAGE_MASK));
                val = __atomic_load_n(ptr, __ATOMIC_SEQ_CST);
            } else {
                val = ram_read_u32_off(ctx, off);
            }
            arm_reservation(ctx, pa, (uint64_t)val);
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(val);
            return true;
        }
        if (is_sc) { /* SC.W */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
            set_reservation_valid(ctx, 0);
            if (ok) {
                if (!ram_in_bounds(ctx, pa, 4ULL)) {
                    *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_STORE_ACCESS_FAULT;
                    *trap_tval = is_la64 ? addr : pa;
                    return false;
                }
                uint64_t off = ram_gpa_offset_fast_m(m, pa);
                if (smp) {
                    uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                    if (RV_UNLIKELY(page == NULL)) {
                        *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_STORE_ACCESS_FAULT;
                        *trap_tval = is_la64 ? addr : pa;
                        return false;
                    }
                    uint32_t *ptr = (uint32_t *)(page + (off & RV_RAM_PAGE_MASK));
                    uint32_t expected = (uint32_t)ctx->lr_res_val;
                    uint32_t desired = (uint32_t)ctx->regs[rs2];
                    bool cas_ok = __atomic_compare_exchange_n(ptr, &expected, desired, false,
                                                              __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    if (cas_ok) {
                        invalidate_reservation(ctx, pa, 4ULL);
                        rv64_jit_smc_write_range(ctx, off, 4U);
                    }
                    if (rd != 0U) ctx->regs[rd] = cas_ok ? sc_ok_val : sc_fail_val;
                } else {
                    ram_write_u32_off(ctx, off, (uint32_t)ctx->regs[rs2]);
                    if (rd != 0U) ctx->regs[rd] = sc_ok_val;
                }
            } else {
                if (rd != 0U) ctx->regs[rd] = sc_fail_val;
            }
            return true;
        }
        uint64_t pa = addr;
        if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
            return false;
        }
        if (!ram_in_bounds(ctx, pa, 4ULL)) {
            *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_STORE_ACCESS_FAULT;
            *trap_tval = is_la64 ? addr : pa;
            return false;
        }
        uint64_t off = ram_gpa_offset_fast_m(m, pa);
        uint32_t src_u = (uint32_t)ctx->regs[rs2];
        uint32_t old_u;
        if (smp) {
            uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
            if (RV_UNLIKELY(page == NULL)) {
                *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_STORE_ACCESS_FAULT;
                *trap_tval = is_la64 ? addr : pa;
                return false;
            }
            uint32_t *ptr = (uint32_t *)(page + (off & RV_RAM_PAGE_MASK));
            switch (f5) {
                case 0x01: old_u = __atomic_exchange_n(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x00: old_u = __atomic_fetch_add(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x04: old_u = __atomic_fetch_xor(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x05: {
                    uint32_t exp_u = (uint32_t)ctx->regs[rd];
                    __atomic_compare_exchange_n(ptr, &exp_u, src_u, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                    old_u = exp_u;
                    break;
                }
                case 0x0C: old_u = __atomic_fetch_and(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x08: old_u = __atomic_fetch_or(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x10:
                case 0x14:
                case 0x18:
                case 0x1C: {
                    old_u = __atomic_load_n(ptr, __ATOMIC_RELAXED);
                    for (;;) {
                        uint32_t new_u;
                        if (f5 == 0x10U)      new_u = ((int32_t)old_u < (int32_t)src_u) ? old_u : src_u;
                        else if (f5 == 0x14U) new_u = ((int32_t)old_u > (int32_t)src_u) ? old_u : src_u;
                        else if (f5 == 0x18U) new_u = (old_u < src_u) ? old_u : src_u;
                        else                  new_u = (old_u > src_u) ? old_u : src_u;
                        if (__atomic_compare_exchange_n(ptr, &old_u, new_u, true,
                                                        __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
                            break;
                        }
                    }
                    break;
                }
                default: goto illegal;
            }
            invalidate_reservation(ctx, pa, 4ULL);
            rv64_jit_smc_write_range(ctx, off, 4U);
        } else {
            old_u = ram_read_u32_off(ctx, off);
            int32_t old_s = (int32_t)old_u;
            int32_t src_s = (int32_t)src_u;
            uint32_t new_u;
            switch (f5) {
                case 0x01: new_u = src_u; break;
                case 0x00: new_u = old_u + src_u; break;
                case 0x04: new_u = old_u ^ src_u; break;
                case 0x05: new_u = (old_u == (uint32_t)ctx->regs[rd]) ? src_u : old_u; break;
                case 0x0C: new_u = old_u & src_u; break;
                case 0x08: new_u = old_u | src_u; break;
                case 0x10: new_u = (old_s < src_s) ? old_u : src_u; break;
                case 0x14: new_u = (old_s > src_s) ? old_u : src_u; break;
                case 0x18: new_u = (old_u < src_u) ? old_u : src_u; break;
                case 0x1C: new_u = (old_u > src_u) ? old_u : src_u; break;
                default: goto illegal;
            }
            invalidate_reservation(ctx, pa, 4ULL);
            ram_write_u32_off(ctx, off, new_u);
        }
        if (rd != 0U) ctx->regs[rd] = sext32_to_64(old_u);
        return true;
    } else { /* 64-bit .D */
        if ((addr & 7ULL) != 0ULL) {
            *trap_cause = is_la64 ? LA64_EXCCODE_ALE : (is_lr ? RV_CAUSE_LOAD_MISALIGNED : RV_CAUSE_STORE_MISALIGNED);
            *trap_tval = addr;
            return false;
        }
        if (is_lr) { /* LR.D */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_LOAD, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            if (!ram_in_bounds(ctx, pa, 8ULL)) {
                *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_LOAD_ACCESS_FAULT;
                *trap_tval = is_la64 ? addr : pa;
                return false;
            }
            uint64_t off = ram_gpa_offset_fast_m(m, pa);
            uint64_t val;
            if (smp) {
                uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                if (RV_UNLIKELY(page == NULL)) {
                    *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_LOAD_ACCESS_FAULT;
                    *trap_tval = is_la64 ? addr : pa;
                    return false;
                }
                uint64_t *ptr = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
                val = __atomic_load_n(ptr, __ATOMIC_SEQ_CST);
            } else {
                val = ram_read_u64_off(ctx, off);
            }
            arm_reservation_ex(ctx, pa, val, is_la64);
            if (rd != 0U) ctx->regs[rd] = val;
            return true;
        }
        if (is_sc) { /* SC.D */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
            set_reservation_valid(ctx, 0);
            if (ok) {
                if (!ram_in_bounds(ctx, pa, 8ULL)) {
                    *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_STORE_ACCESS_FAULT;
                    *trap_tval = is_la64 ? addr : pa;
                    return false;
                }
                uint64_t off = ram_gpa_offset_fast_m(m, pa);
                if (smp) {
                    uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                    if (RV_UNLIKELY(page == NULL)) {
                        *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_STORE_ACCESS_FAULT;
                        *trap_tval = is_la64 ? addr : pa;
                        return false;
                    }
                    uint64_t *ptr = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
                    uint64_t expected = ctx->lr_res_val;
                    uint64_t desired = ctx->regs[rs2];
                    bool cas_ok = __atomic_compare_exchange_n(ptr, &expected, desired, false,
                                                              __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    if (cas_ok) {
                        invalidate_reservation(ctx, pa, 8ULL);
                        rv64_jit_smc_write_range(ctx, off, 8U);
                    }
                    if (rd != 0U) ctx->regs[rd] = cas_ok ? sc_ok_val : sc_fail_val;
                } else {
                    ram_write_u64_off(ctx, off, ctx->regs[rs2]);
                    if (rd != 0U) ctx->regs[rd] = sc_ok_val;
                }
            } else {
                if (rd != 0U) ctx->regs[rd] = sc_fail_val;
            }
            return true;
        }
        uint64_t pa = addr;
        if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
            return false;
        }
        if (!ram_in_bounds(ctx, pa, 8ULL)) {
            *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_STORE_ACCESS_FAULT;
            *trap_tval = is_la64 ? addr : pa;
            return false;
        }
        uint64_t off = ram_gpa_offset_fast_m(m, pa);
        uint64_t src_u = ctx->regs[rs2];
        uint64_t old_u;
        if (smp) {
            uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
            if (RV_UNLIKELY(page == NULL)) {
                *trap_cause = is_la64 ? LA64_CAUSE_ADEM : RV_CAUSE_STORE_ACCESS_FAULT;
                *trap_tval = is_la64 ? addr : pa;
                return false;
            }
            uint64_t *ptr = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
            switch (f5) {
                case 0x01: old_u = __atomic_exchange_n(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x00: old_u = __atomic_fetch_add(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x04: old_u = __atomic_fetch_xor(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x05: {
                    uint64_t exp_u = ctx->regs[rd];
                    __atomic_compare_exchange_n(ptr, &exp_u, src_u, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                    old_u = exp_u;
                    break;
                }
                case 0x0C: old_u = __atomic_fetch_and(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x08: old_u = __atomic_fetch_or(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x10:
                case 0x14:
                case 0x18:
                case 0x1C: {
                    old_u = __atomic_load_n(ptr, __ATOMIC_RELAXED);
                    for (;;) {
                        uint64_t new_u;
                        if (f5 == 0x10U)      new_u = ((int64_t)old_u < (int64_t)src_u) ? old_u : src_u;
                        else if (f5 == 0x14U) new_u = ((int64_t)old_u > (int64_t)src_u) ? old_u : src_u;
                        else if (f5 == 0x18U) new_u = (old_u < src_u) ? old_u : src_u;
                        else                  new_u = (old_u > src_u) ? old_u : src_u;
                        if (__atomic_compare_exchange_n(ptr, &old_u, new_u, true,
                                                        __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
                            break;
                        }
                    }
                    break;
                }
                default: goto illegal;
            }
            invalidate_reservation(ctx, pa, 8ULL);
            rv64_jit_smc_write_range(ctx, off, 8U);
        } else {
            old_u = ram_read_u64_off(ctx, off);
            int64_t old_s = (int64_t)old_u;
            int64_t src_s = (int64_t)src_u;
            uint64_t new_u;
            switch (f5) {
                case 0x01: new_u = src_u; break;
                case 0x00: new_u = old_u + src_u; break;
                case 0x04: new_u = old_u ^ src_u; break;
                case 0x05: new_u = (old_u == ctx->regs[rd]) ? src_u : old_u; break;
                case 0x0C: new_u = old_u & src_u; break;
                case 0x08: new_u = old_u | src_u; break;
                case 0x10: new_u = (old_s < src_s) ? old_u : src_u; break;
                case 0x14: new_u = (old_s > src_s) ? old_u : src_u; break;
                case 0x18: new_u = (old_u < src_u) ? old_u : src_u; break;
                case 0x1C: new_u = (old_u > src_u) ? old_u : src_u; break;
                default: goto illegal;
            }
            invalidate_reservation(ctx, pa, 8ULL);
            ram_write_u64_off(ctx, off, new_u);
        }
        if (rd != 0U) ctx->regs[rd] = old_u;
        return true;
    }

illegal:
    *trap_cause = is_la64 ? LA64_EXCCODE_INE : RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_csr(aerovm_cpu_t *ctx, uint32_t insn, uint32_t rd, uint32_t f3, uint32_t rs1,
                        uint64_t *trap_cause, uint64_t *trap_tval) {
    int csr = (int)((insn >> 20) & 0xFFFU);
    bool wrote = false;
    uint64_t old_val = 0ULL;

    switch (f3) {
        case 1: { /* CSRRW */
            uint64_t src = ctx->regs[rs1];
            if (rd != 0U) {
                if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            }
            if (!csr_write(ctx, csr, src, ctx->privilege, trap_cause, trap_tval)) goto illegal;
            wrote = true;
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 2: { /* CSRRS */
            uint64_t src = ctx->regs[rs1];
            if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            if (rs1 != 0U) {
                if (!csr_write(ctx, csr, old_val | src, ctx->privilege, trap_cause, trap_tval)) goto illegal;
                wrote = true;
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 3: { /* CSRRC */
            uint64_t src = ctx->regs[rs1];
            if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            if (rs1 != 0U) {
                if (!csr_write(ctx, csr, old_val & ~src, ctx->privilege, trap_cause, trap_tval)) goto illegal;
                wrote = true;
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 5: { /* CSRRWI */
            uint64_t zimm = (uint64_t)(rs1 & 0x1FU);
            if (rd != 0U) {
                if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            }
            if (!csr_write(ctx, csr, zimm, ctx->privilege, trap_cause, trap_tval)) goto illegal;
            wrote = true;
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 6: { /* CSRRSI */
            uint64_t zimm = (uint64_t)(rs1 & 0x1FU);
            if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            if (zimm != 0ULL) {
                if (!csr_write(ctx, csr, old_val | zimm, ctx->privilege, trap_cause, trap_tval)) goto illegal;
                wrote = true;
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 7: { /* CSRRCI */
            uint64_t zimm = (uint64_t)(rs1 & 0x1FU);
            if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            if (zimm != 0ULL) {
                if (!csr_write(ctx, csr, old_val & ~zimm, ctx->privilege, trap_cause, trap_tval)) goto illegal;
                wrote = true;
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        default:
            *trap_cause = RV_CAUSE_ILLEGAL_INSN;
            goto illegal;
    }

    if (wrote && csr == RV_CSR_SATP) {
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
    return true;

illegal:
    /* Privileged spec §3.1.16 / §4.1.9: mtval/stval holds the faulting instruction encoding
     * (required by Linux riscv_v_first_use_handler() on lazy VS=Off CSR accesses such as vlenb). */
    if (*trap_cause == RV_CAUSE_ILLEGAL_INSN) {
        *trap_tval = (uint64_t)insn;
    }
    return false;
}



#endif /* AEROVM_GUEST_RV64_INTERP_H */

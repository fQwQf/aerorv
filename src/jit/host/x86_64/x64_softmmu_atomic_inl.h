/*
 * AeroVM Layer 3 (x86-64 Host Backend) — 1-Branch Inline SoftMMU, Chain Exits & Atomics
 */
#ifndef AEROVM_JIT_X64_SOFTMMU_ATOMIC_INL_H
#define AEROVM_JIT_X64_SOFTMMU_ATOMIC_INL_H

/* ============================================================================
 * Slow-Path Patching & VA-Independent Chainable Exits (Same-Page & Cross-Page!)
 * ========================================================================== */

static inline uint32_t jit_pack_slow_meta(const jit_slow_stub_t *st) {
    return ((uint32_t)(st->insn_off & 0x1FFFU)) |
           (((uint32_t)(st->retired_before & 0xFFU)) << 13) |
           (st->need_interp ? (1U << 21) : 0U) |
           (st->check_irq ? (1U << 22) : 0U);
}

static inline uint64_t jit_pack_mem_slow_meta(const jit_slow_stub_t *st) {
    return ((uint64_t)st->insn) |
           (((uint64_t)(st->insn_off & 0x1FFFU)) << 32) |
           (((uint64_t)(st->retired_before & 0x7FU)) << 45) |
           (((st->insn_len == 4U) ? 1ULL : 0ULL) << 52) |
           (((uint64_t)(st->slow_kind & 7U)) << 53);
}

static uint16_t jit_alloc_slow_stub_ex(jit_ctx_t *jc, uint16_t insn_off, uint16_t retired_before,
                                       bool need_interp, bool check_irq) {
    uint16_t idx = jc->num_slow_stubs++;
    jit_slow_stub_t *st = &jc->slow_stubs[idx];
    st->insn = 0U;
    st->insn_off = insn_off;
    st->retired_before = retired_before;
    st->insn_len = 4U;
    st->slow_kind = SLOW_KIND_IRQ_CHECK;
    st->dirty_gpr_mask = jit_current_dirty_gpr_mask(jc);
    st->dirty_fpr_mask = jit_current_dirty_fpr_mask(jc);
    st->fp_dirty_before = jc->fp_dirty_so_far && !jc->fp_dirty_inline;
    st->fp_flags_before = jc->fp_flags_so_far;
    st->need_interp = need_interp;
    st->check_irq = check_irq;
    st->has_direct_patch = false;
    return idx;
}

static uint16_t jit_alloc_mem_slow_stub(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                                        uint8_t slow_kind, uint16_t insn_off, uint16_t retired_before) {
    uint16_t idx = jc->num_slow_stubs++;
    jit_slow_stub_t *st = &jc->slow_stubs[idx];
    st->insn = insn;
    st->insn_off = insn_off;
    st->retired_before = retired_before;
    st->insn_len = insn_len;
    st->slow_kind = slow_kind;
    st->dirty_gpr_mask = jit_current_dirty_gpr_mask(jc);
    st->dirty_fpr_mask = jit_current_dirty_fpr_mask(jc);
    st->fp_dirty_before = jc->fp_dirty_so_far && !jc->fp_dirty_inline;
    st->fp_flags_before = jc->fp_flags_so_far;
    st->need_interp = false;
    st->check_irq = false;
    st->has_direct_patch = false;
    return idx;
}

/* Invalidate all active per-load-site SoftMMU tags (`tag = 1`).
 * Preserves RAX, RCX, RDX, R8 and EFLAGS! */
static void jit_emit_load_cache_inval_all(jit_ctx_t *jc) {
    for (uint8_t s = 0U; s < jc->num_load_cache_slots; s++) {
        if (jc->cache_tag_reg[s] >= 0) {
            emit_mov_r32_imm32(&jc->b, jc->cache_tag_reg[s], (uint32_t)RV_JIT_MEM_CACHE_INVALID_TAG);
        } else {
            emit_mov_m64_imm32(&jc->b, X64_RSP, X64_CACHE_STACK_BASE + (int32_t)s * 16,
                               (int32_t)RV_JIT_MEM_CACHE_INVALID_TAG);
        }
    }
}

static void jit_emit_call_c_helper(jit_ctx_t *jc, uint64_t fn_addr) {
    emit_mov_r64_imm64(&jc->b, X64_R8, fn_addr);
    emit_call_to(&jc->b, jc->jit->helper_call_off);
    jit_emit_load_cache_inval_all(jc);
}

static void jit_emit_call_c_helper_fast(jit_ctx_t *jc, uint64_t fn_addr) {
    emit_mov_r64_imm64(&jc->b, X64_R8, fn_addr);
    emit_call_to(&jc->b, jc->jit->helper_call_fast_off);
    jit_emit_load_cache_inval_all(jc);
}

static void jit_emit_call_c_helper_auto(jit_ctx_t *jc, uint64_t fn_addr) {
    if (JIT_LIKELY(jc->num_fpr_slots == 0 && !jc->tb_uses_fp_flags)) {
        jit_emit_call_c_helper_fast(jc, fn_addr);
    } else {
        jit_emit_call_c_helper(jc, fn_addr);
    }
}

static void jit_add_slow_patch(jit_ctx_t *jc, uint32_t patch_off, uint16_t stub_idx) {
    if (jc->num_slow_patches < JIT_MAX_SLOW_PATCHES) {
        jc->slow_patches[jc->num_slow_patches].patch_off = patch_off;
        jc->slow_patches[jc->num_slow_patches].stub_idx = stub_idx;
        jc->num_slow_patches++;
        jc->slow_stubs[stub_idx].has_direct_patch = true;
    } else {
        jc->b.overflow = true;
    }
}

static void jit_emit_jcc_slow(jit_ctx_t *jc, uint8_t cc, uint16_t stub_idx) {
    uint32_t poff = emit_jcc_rel32_placeholder(&jc->b, cc);
    jit_add_slow_patch(jc, poff, stub_idx);
}

static uint16_t jit_alloc_refill_stub(jit_ctx_t *jc, uint16_t slow_stub_idx, uint8_t kind) {
    uint16_t idx = jc->num_refill_stubs++;
    jit_refill_stub_t *rf = &jc->refill_stubs[idx];
    rf->resume_off = 0U;
    rf->slow_stub_idx = slow_stub_idx;
    rf->kind = kind;
    return idx;
}

static void jit_emit_jcc_refill(jit_ctx_t *jc, uint8_t cc, uint16_t refill_idx) {
    uint32_t poff = emit_jcc_rel32_placeholder(&jc->b, cc);
    if (jc->num_refill_patches < JIT_MAX_REFILL_PATCHES) {
        jc->refill_patches[jc->num_refill_patches].patch_off = poff;
        jc->refill_patches[jc->num_refill_patches].refill_idx = refill_idx;
        jc->num_refill_patches++;
    } else {
        jc->b.overflow = true;
    }
}

/* Emit a VA-independent self-loop back-edge (assumes r12 was pre-decremented by tb_count in pre-header). */
static void jit_emit_self_loop_backedge(jit_ctx_t *jc) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    /* Budget decrement & unconditional async exit check (1-hart & SMP) so STOP/PAUSE/IRQ exit in <10 us! */
    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)jc->tb_count);
    uint32_t jl_exit = emit_jcc_rel32_placeholder(b, X64_CC_L);
    emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, async_exit_flags), 0);
    if (jc->is_poll_spin_loop) {
        uint32_t jne_async = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        /* sub byte ptr [rbx + ple_spin_cnt], 1 (80 AB disp32 01); jnz tb_body_off */
        emit_u8(b, 0x80U);
        emit_u8(b, 0xABU);
        emit_u32(b, (uint32_t)offsetof(aerovm_cpu_t, ple_spin_cnt));
        emit_u8(b, 1U);
        emit_jcc_to(b, X64_CC_NE, jc->tb_body_off);
        /* 16 invariant spin iterations elapsed without memory change: request directed host yield! */
        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, ple_yield_hint), 1U);
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jne_async, b->pos);
        }
    } else {
        emit_jcc_to(b, X64_CC_E, jc->tb_body_off);
    }
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jl_exit, b->pos);
    }

    /* Budget exhausted or async exit pending: restore exact remaining r12 & commit */
    emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)jc->tb_count);
    jit_emit_flush_slots(jc, jit_current_dirty_gpr_mask(jc), jit_current_dirty_fpr_mask(jc));
    bool need_fs_dirty = jc->fp_dirty_so_far && !jc->fp_dirty_inline;
    if (jc->fp_flags_so_far) {
        jit_emit_harvest_mxcsr(b, !need_fs_dirty);
    }
    if (need_fs_dirty) {
        jit_emit_mark_fp_dirty(b);
    }
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    if (jc->tb_start_page_off != 0U) {
        emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)jc->tb_start_page_off);
    }
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_jmp_to(b, jc->jit->exit_epilogue_off);
}

/* Emit a VA-independent chainable exit for `target = cur_va_page + target_delta`:
 * - Same-page targets (on non-cross-page TBs): permanent direct `jmp rel32` patching!
 * - Bare / M-mode cross-page targets (VA == PA strictly; delta fits int32):
 *   updates `cur_va_page` + unlinkable direct `jmp rel32` patching!
 * - Sv39 cross-page targets (and >2GiB relative jumps): inline SATP-tagged L1 lookup
 *   (100% sound under aliased VAs in the same or different SATPs, and stays inside x86_64
 *   across SATP context switches without re-patching C exits!).
 */
static void jit_emit_chainable_exit_delta(jit_ctx_t *jc, int64_t target_delta, bool sub_budget) {
    jit_buf_t *b = &jc->b;
    if (sub_budget && jc->tb_count > 0U) {
        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)jc->tb_count);
    }

    if (jc->is_single_step) {
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
        if (fit_i32((uint64_t)target_delta)) {
            if (target_delta != 0LL) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)target_delta);
            }
        } else {
            emit_mov_r64_imm64(b, X64_RCX, (uint64_t)target_delta);
            emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
        }
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
        emit_jmp_to(b, jc->jit->exit_epilogue_off);
        return;
    }

    bool same_page = !jc->is_cross_page_tb && (target_delta >= 0LL && target_delta < 4096LL);
    if (same_page) {
        if (jc->is_shared_smp) {
            /* Pad so the 20B exit sequence sits within one 64B cacheline AND the 4-byte
             * rel32 operand after 0xE9 is naturally 4-byte aligned for atomic patching! */
            uint32_t rem64 = 64U - (b->pos & 63U);
            if (JIT_UNLIKELY(rem64 < 24U)) {
                for (uint32_t pad = 0U; pad < rem64; ++pad) emit_u8(b, 0x90U);
            }
            while (((b->pos + 1U) & 3U) != 0U) {
                emit_u8(b, 0x90U);
            }
        }
        (void)emit_jmp_rel32_placeholder(b); /* patch_off is at (ret_addr - code_buf - 19)! */
        uint32_t packed = (jc->tb_flags << 12) | (uint32_t)(target_delta & 0xFFFLL);
        emit_mov_r32_imm32(b, X64_RAX, packed);       /* 5B */
        emit_mov_r32_imm32(b, X64_RCX, jc->pa_page1); /* 5B */
        emit_call_to(b, jc->jit->chain_exit_same_off);/* 5B -> total 20B! */
        return;
    }

    bool fetch_sv39 = (jc->priv != RV_PRIV_M) && ((jc->tb_flags & TB_FLAG_SV39) != 0U);
    int64_t page_delta = target_delta & ~0xFFFLL;
    uint32_t page_off = (uint32_t)(target_delta & 0xFFFLL);
    bool allow_cross_chain = !jc->is_shared_smp &&
                             (!fetch_sv39 || (jc->pa_page1 & RV_JIT_ROM_PAGE_FLAG) == 0U) &&
                             fit_i32((uint64_t)page_delta);
    if (allow_cross_chain) {
        if (page_delta != 0LL) {
            emit_alu_m64_imm(b, ALU_EXT_ADD, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page), (int32_t)page_delta);
        }
        /* Keep the entire 20B cross-page exit sequence inside one 64B cache line so
         * both JMP rel32 (patch_off) and CALL rel32 (patch_off + 15) patch atomically. */
        uint32_t rem64 = 64U - (b->pos & 63U);
        if (JIT_UNLIKELY(rem64 < 20U)) {
            for (uint32_t pad = 0U; pad < rem64; ++pad) emit_u8(b, 0x90U);
        }
        (void)emit_jmp_rel32_placeholder(b); /* patch_off is at (ret_addr - code_buf - 19)! */
        uint32_t packed = (jc->tb_flags << 12) | page_off;
        emit_mov_r32_imm32(b, X64_RAX, packed);         /* 5B */
        emit_mov_r32_imm32(b, X64_RCX, jc->pa_page1);   /* 5B */
        emit_call_to(b, jc->jit->chain_exit_cross_off); /* 5B -> total 20B + add! */
        return;
    }

    /* Sv39 cross-page targets & >2GiB relative jumps: inline SATP-tagged L1 lookup */
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    if (fit_i32((uint64_t)target_delta)) {
        if (target_delta != 0LL) {
            emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)target_delta);
        }
    } else {
        emit_mov_r64_imm64(b, X64_RCX, (uint64_t)target_delta);
        emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
    }
    emit_mov_r32_imm32(b, X64_R8, jc->tb_flags);
    emit_jmp_to(b, jc->jit->l1_lookup_off);
}

/* Emit an exit to a compile-time absolute VA (e.g. LUI+ADDI+JALR): SATP-tagged L1 lookup. */
static void jit_emit_abs_exit(jit_ctx_t *jc, uint64_t target_va, bool sub_budget) {
    jit_buf_t *b = &jc->b;
    if (sub_budget && jc->tb_count > 0U) {
        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)jc->tb_count);
    }
    emit_mov_r64_imm64(b, X64_RAX, target_va);
    if (jc->is_single_step) {
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
        emit_jmp_to(b, jc->jit->exit_epilogue_off);
        return;
    }
    emit_mov_r32_imm32(b, X64_R8, jc->tb_flags);
    emit_jmp_to(b, jc->jit->l1_lookup_off);
}

/* Emit an inline SATP-tagged L1 VA jump-cache lookup for dynamic JALR/RET.
 * Input: RAX = target_va (aligned & ~1), R8D = expected tb_flags, RBX = ctx.
 * ic_slot >= 0 enables a per-site monomorphic call-site cache in ctx->jit_icache
 * (misses fill it from the shared L1 lookup). Clobbers only RAX, RCX, RDX, R8.
 * On L1 miss it stores pc and exits to the dispatcher exactly like the shared
 * l1_lookup_off trampoline. */
static inline uint32_t emit_jcc_rel8_placeholder(jit_buf_t *b, uint8_t cc) {
    emit_u8(b, (uint8_t)(0x70U | (cc & 0x0FU)));
    uint32_t patch_off = b->pos;
    emit_u8(b, 0U);
    return patch_off;
}

static inline void patch_rel8(uint8_t *buf, uint32_t patch_off, uint32_t target_off) {
    buf[patch_off] = (uint8_t)(int8_t)((int32_t)target_off - (int32_t)(patch_off + 1U));
}

static void jit_emit_l1_lookup_inline(jit_ctx_t *jc, int ic_slot) {
    jit_buf_t *b = &jc->b;
    if (ic_slot >= 0) {
        /* Compact per-site IC check with 2-byte rel8 JNEs (-12B/site) and va_pc-first
         * comparison order: hit -> direct TB jump; miss -> fast early reject into
         * shared trampoline L1 lookup + IC fill. */
        emit_mov_r64_m64(b, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_icache));
        int32_t off = (int32_t)((uint32_t)ic_slot * (uint32_t)sizeof(rv64_l1_entry_t));
        if (off != 0) {
            emit_lea_disp(b, X64_RDX, X64_RDX, off);
        }
        emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
        uint32_t m_va = emit_jcc_rel8_placeholder(b, X64_CC_NE);
        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_tag));
        emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
        uint32_t m_tag = emit_jcc_rel8_placeholder(b, X64_CC_NE);
        emit_alu_r32_m32(b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
        uint32_t m_flg = emit_jcc_rel8_placeholder(b, X64_CC_NE);
        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4096);
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page), X64_RAX);
        emit_jmp_m64(b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel8(b->buf, m_va,  b->pos);
            patch_rel8(b->buf, m_tag, b->pos);
            patch_rel8(b->buf, m_flg, b->pos);
        }
        emit_jmp_to(b, jc->jit->ic_miss_off);
        return;
    }
    uint32_t ic_dummy[1]; (void)ic_dummy;
    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 1U);
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 15U);
    emit_alu_r32_r32(b, 0x33U, X64_RDX, X64_RCX);
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 29U);
    emit_alu_r32_r32(b, 0x33U, X64_RDX, X64_RCX);
    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_tag));
    emit_alu_r32_r32(b, 0x33U, X64_RDX, X64_RCX);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_L1_MASK);
    emit_shift_r64_imm(b, SH_EXT_SHL, X64_RDX, 5U);
    emit_alu_r64_m64(b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_cache));
    emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
    uint32_t lm1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
    uint32_t lm2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r32_m32(b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
    uint32_t lm3 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4096);
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page), X64_RAX);
    emit_jmp_m64(b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, lm1, b->pos);
        patch_rel32(b->buf, lm2, b->pos);
        patch_rel32(b->buf, lm3, b->pos);
    }
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_jmp_to(b, jc->jit->exit_epilogue_off);
}

/* ============================================================================
 * Inline SoftMMU Load & Store Codegen (~8 x86_64 insns, Unified Bare & Sv39!)
 * ========================================================================== */

static void jit_emit_va_compute(jit_ctx_t *jc, uint32_t rs1, int32_t imm) {
    jit_buf_t *b = &jc->b;
    if (rs1 == 0U) {
        emit_mov_r64_imm64(b, X64_RAX, (uint64_t)(int64_t)imm);
        return;
    }
    if (jc->const_kind[rs1] == CONST_ABS) {
        uint64_t addr = jc->const_val[rs1] + (uint64_t)(int64_t)imm;
        emit_mov_r64_imm64(b, X64_RAX, addr);
        return;
    }
    if (jc->const_kind[rs1] == CONST_PCREL) {
        int64_t total = (int64_t)(int32_t)jc->const_val[rs1] + (int64_t)imm;
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
        if (fit_i32((uint64_t)total)) {
            if (total != 0LL) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)total);
            }
        } else {
            emit_mov_r64_imm64(b, X64_RCX, (uint64_t)total);
            emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
        }
        return;
    }
    int hr = jit_get_gpr_hreg_read(jc, rs1);
    if (hr >= 0) {
        if (imm != 0) {
            emit_lea_disp(b, X64_RAX, hr, imm);
        } else {
            emit_mov_r64_r64(b, X64_RAX, hr);
        }
    } else {
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
        if (imm != 0) {
            emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, imm);
        }
    }
}

/* Emit single-compare SoftMMU lookup (unified Bare & Sv39, zero extra SMC/LR-SC checks!).
 * Input:  RAX = va, tlb_base_reg = R13 (tlb_r) or R14 (tlb_w) or R8 (SC real tlb_w)
 * Output: RAX = host_ptr (and if save_va_to_r8: R8 = va, RCX = ((va >> 8) & 0xFFF0))
 */
static void jit_emit_softmmu_translate(jit_ctx_t *jc, int tlb_base_reg, int width,
                                       uint16_t stub_idx, uint8_t refill_kind,
                                       bool save_va_to_r8) {
    jit_buf_t *b = &jc->b;
    uint16_t refill_idx = jit_alloc_refill_stub(jc, stub_idx, refill_kind);

    /* idx*16 = (va >> 8) & 0xFFF0 */
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF0);

    /* expected_tag = (va + (width - 1)) & ~0xFFFULL (catches cross-page, wrap, invalid, bit-0 slow!) */
    if (width > 1) {
        emit_lea_disp(b, X64_RDX, X64_RAX, width - 1);
    } else {
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    }
    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RDX, -4096);

    /* Single compare against tlb_base[idx].tag */
    emit_alu_r64_sib(b, 0x3BU, X64_RDX, tlb_base_reg, X64_RCX, 0, 0);
    jit_emit_jcc_refill(jc, X64_CC_NE, refill_idx);

    if (save_va_to_r8) {
        if (tlb_base_reg == X64_R8) {
            /* tlb_base is in R8: preserve va via RDX before overwriting R8 */
            emit_mov_r64_r64(b, X64_RDX, X64_RAX);
            emit_alu_r64_sib(b, 0x03U, X64_RAX, X64_R8, X64_RCX, 0, 8);
            emit_mov_r64_r64(b, X64_R8, X64_RDX);
        } else {
            emit_mov_r64_r64(b, X64_R8, X64_RAX);
            emit_alu_r64_sib(b, 0x03U, X64_RAX, tlb_base_reg, X64_RCX, 0, 8);
        }
    } else {
        /* RAX = va + tlb_base[idx].addend -> host_ptr! */
        emit_alu_r64_sib(b, 0x03U, X64_RAX, tlb_base_reg, X64_RCX, 0, 8);
    }

    jc->refill_stubs[refill_idx].resume_off = b->pos;
}

static void jit_emit_load_ex(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                             uint32_t rd, uint32_t rs1, int32_t imm, uint32_t idx_g,
                             int width, bool is_signed, bool is_fp,
                             uint16_t insn_off, uint16_t retired_before,
                             int cache_slot) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);

    uint32_t slow_insn = JIT_UNLIKELY(idx_g != 0U) ? (insn & ~1U) : insn;
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, slow_insn, insn_len, SLOW_KIND_LD, insn_off, retired_before);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    if (JIT_UNLIKELY(idx_g != 0U)) {
        int hb = (rs1 != 0U && jc->const_kind[rs1] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, rs1) : -1;
        int hi = (jc->const_kind[idx_g] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, idx_g) : -1;
        if (hb >= 0 && hi >= 0) {
            emit_lea_sib(b, X64_RAX, hb, hi, 0, 0);
        } else {
            jit_emit_va_compute(jc, rs1, 0);
            if (hi >= 0) {
                emit_alu_r64_r64(b, 0x03U, X64_RAX, hi);
            } else {
                jit_load_gpr64(jc, X64_RCX, idx_g);
                emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
            }
        }
    } else {
        jit_emit_va_compute(jc, rs1, imm);
    }

    if (cache_slot >= 0 && cache_slot < (int)jc->num_load_cache_slots &&
        jc->num_load_cache_jobs < X64_MAX_LOAD_CACHE_JOBS) {
        int r_tag = jc->cache_tag_reg[cache_slot];
        int r_add = jc->cache_add_reg[cache_slot];
        int32_t off_tag = X64_CACHE_STACK_BASE + cache_slot * 16;
        int32_t off_add = off_tag + 8;

        /* Single-branch aligned page check: (va & (-4096 | (width - 1))) == cached_tag.
         * Bit 11 is 0 for all 64-bit VAs (never matches INVALID_TAG = 0x800), and matching
         * a 4 KiB-aligned page P proves both same-page start and natural alignment! */
        int32_t align_page_mask = -4096 | (width - 1);
        emit_mov_r64_r64(b, X64_RCX, X64_RAX);
        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, align_page_mask);
        if (r_tag >= 0) emit_alu_r64_r64(b, 0x3BU, X64_RCX, r_tag);
        else            emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RSP, off_tag);
        uint32_t miss1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        int idx_reg = r_add;
        if (r_add < 0) {
            emit_mov_r64_m64(b, X64_RDX, X64_RSP, off_add);
            idx_reg = X64_RDX;
        }
        uint32_t resume_off = b->pos;
        x64_load_cache_job_t *cj = &jc->load_cache_jobs[jc->num_load_cache_jobs++];
        cj->miss_patch1 = miss1;
        cj->resume_off = resume_off;
        cj->slow_stub_idx = stub_idx;
        cj->slot = (uint8_t)cache_slot;
        cj->width = (uint8_t)width;
        cj->is_store = false;

        if (!is_fp) {
            if (rd != 0U) {
                int hr = jit_get_gpr_hreg_write(jc, rd);
                int dst = (hr >= 0) ? hr : X64_RAX;
                emit_load_gpr_sib(b, width, is_signed, dst, X64_RAX, idx_reg, 0);
                if (hr < 0) {
                    emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                }
            }
            return;
        }
        /* For FLW/FLD: form host_ptr = RAX + idx_reg and share NaN-box/XMM tail below */
        emit_alu_r64_r64(b, 0x03U, X64_RAX, idx_reg);
    } else {
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
        jit_emit_softmmu_translate(jc, X64_R8, width, stub_idx, REFILL_READ, false);
    }

    if (is_fp) {
        if (width == 4) {
            emit_mov_r32_m32(b, X64_RAX, X64_RAX, 0);
            if (JIT_LIKELY(jit_tb_fp32_nan_boxed(jc->tb_flags))) {
                emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
            }
            emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
        } else {
            int hx = jit_get_fpr_xmm_write(jc, rd);
            if (hx >= 0) {
                emit_movq_xmm_m64(b, hx, X64_RAX, 0);
            } else {
                emit_mov_r64_m64(b, X64_RAX, X64_RAX, 0);
                emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
            }
        }
        jc->fp_dirty_so_far = true;
        if (jc->fp_dirty_inline) {
            jit_emit_mark_fp_dirty(b);
        }
    } else if (rd != 0U) {
        int hr = jit_get_gpr_hreg_write(jc, rd);
        int dst = (hr >= 0) ? hr : X64_RAX;
        if (width == 1) {
            if (is_signed) emit_movsx_r64_m8(b, dst, X64_RAX, 0);
            else           emit_movzx_r32_m8(b, dst, X64_RAX, 0);
        } else if (width == 2) {
            if (is_signed) emit_movsx_r64_m16(b, dst, X64_RAX, 0);
            else           emit_movzx_r32_m16(b, dst, X64_RAX, 0);
        } else if (width == 4) {
            if (is_signed) emit_movsxd_r64_m32(b, dst, X64_RAX, 0);
            else           emit_mov_r32_m32(b, dst, X64_RAX, 0);
        } else {
            emit_mov_r64_m64(b, dst, X64_RAX, 0);
        }
        if (hr < 0) {
            emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
        }
    }
}

static void jit_emit_load(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                          uint32_t rd, uint32_t rs1, int32_t imm,
                          int width, bool is_signed, bool is_fp,
                          uint16_t insn_off, uint16_t retired_before) {
    jit_emit_load_ex(jc, insn, insn_len, rd, rs1, imm, 0U, width, is_signed, is_fp,
                     insn_off, retired_before, -1);
}

/* Emit coalesced same-base multi-load burst:
 * 1 SoftMMU range check for `[base + min_off .. base + min_off + span - 1]`
 * followed by `len` single-instruction `[rax + rel_disp]` loads! */
static bool jit_emit_load_burst(jit_ctx_t *jc, const jit_insn_t *insns, uint16_t i,
                                const jit_load_burst_t *bl) {
    if (jc->mprv_active || jc->num_burst_stubs >= X64_MAX_BURST_STUBS ||
        (!jc->is_self_loop && bl->len < 3U && bl->span > 64U)) {
        return false;
    }
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    if (jc->gpr_to_slot[bl->base] >= 0) {
        (void)jit_get_gpr_hreg_read(jc, bl->base);
    }

    /* Snapshot exact pre-burst allocator/const state for out-of-line cold fallback */
    x64_burst_stub_t *bs = &jc->burst_stubs[jc->num_burst_stubs++];
    bs->head_idx = i;
    bs->len = bl->len;
    bs->is_store = false;
    bs->fp_dirty_so_far = jc->fp_dirty_so_far;
    bs->fp_flags_so_far = jc->fp_flags_so_far;
    memcpy(bs->slot_loaded, jc->slot_loaded, sizeof(bs->slot_loaded));
    memcpy(bs->slot_dirty, jc->slot_dirty, sizeof(bs->slot_dirty));
    bs->const_pending_mask = jc->const_pending_mask;
    memcpy(bs->const_kind, jc->const_kind, sizeof(bs->const_kind));
    memcpy(bs->const_val, jc->const_val, sizeof(bs->const_val));

    /* Compute RAX = va_min = base + min_off */
    jit_emit_va_compute(jc, bl->base, (int32_t)bl->min_off);
    emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));

    /* idx*16 = (va_min >> 8) & 0xFFF0 */
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF0);

    /* expected_tag = (va_min + span - 1) & ~0xFFFULL: single compare proves the
     * ENTIRE `[va_min .. va_min + span - 1]` range lies on one valid 4 KiB page! */
    if (bl->span > 1U) {
        emit_lea_disp(b, X64_RDX, X64_RAX, (int32_t)bl->span - 1);
    } else {
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    }
    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RDX, -4096);
    emit_alu_r64_sib(b, 0x3BU, X64_RDX, X64_R8, X64_RCX, 0, 0);
    bs->miss_patch_off = emit_jcc_rel32_placeholder(b, X64_CC_NE);

    /* RAX = host_min = va_min + tlb[idx].addend */
    emit_alu_r64_sib(b, 0x03U, X64_RAX, X64_R8, X64_RCX, 0, 8);

    for (uint8_t m = 0U; m < bl->len; m++) {
        const jit_insn_t *ld = &insns[i + m];
        if (ld->rd == 0U) continue;
        int32_t rel = jit_ld_imm_in(ld) - (int32_t)bl->min_off;
        uint32_t f3 = ld->f3;
        int width = (f3 == 0U || f3 == 4U) ? 1 :
                    (f3 == 1U || f3 == 5U) ? 2 :
                    (f3 == 2U || f3 == 6U) ? 4 : 8;
        bool is_signed = (f3 <= 2U);
        int hr = jit_get_gpr_hreg_write(jc, ld->rd);
        int dst = (hr >= 0) ? hr : X64_RCX; /* keep RAX = host_min intact! */
        if (width == 1) {
            if (is_signed) emit_movsx_r64_m8(b, dst, X64_RAX, rel);
            else           emit_movzx_r32_m8(b, dst, X64_RAX, rel);
        } else if (width == 2) {
            if (is_signed) emit_movsx_r64_m16(b, dst, X64_RAX, rel);
            else           emit_movzx_r32_m16(b, dst, X64_RAX, rel);
        } else if (width == 4) {
            if (is_signed) emit_movsxd_r64_m32(b, dst, X64_RAX, rel);
            else           emit_mov_r32_m32(b, dst, X64_RAX, rel);
        } else {
            emit_mov_r64_m64(b, dst, X64_RAX, rel);
        }
        if (hr < 0) {
            emit_mov_m64_r64(b, X64_RBX, rv_reg_off(ld->rd), X64_RCX);
        }
    }
    bs->done_off = b->pos;
    return true;
}

static inline bool x64_store_is_zero(const jit_ctx_t *jc, const jit_insn_t *st) {
    return st->rs2 == 0U ||
           (jc->const_kind[st->rs2] == CONST_ABS && jc->const_val[st->rs2] == 0ULL);
}

/* Emit coalesced same-base multi-store burst against pinned `X64_R14` (`softmmu_w_fast`),
 * merging contiguous zero-stores into 128-bit SSE2 `pxor + movdqu` (16B) and `movq $0` (8B)! */
static bool jit_emit_store_burst(jit_ctx_t *jc, const jit_insn_t *insns, uint16_t i,
                                 const jit_load_burst_t *bl) {
    if (jc->mprv_active || jc->num_burst_stubs >= X64_MAX_BURST_STUBS ||
        (!jc->is_self_loop && bl->len < 3U && bl->span > 64U)) {
        return false;
    }
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    if (jc->gpr_to_slot[bl->base] >= 0) {
        (void)jit_get_gpr_hreg_read(jc, bl->base);
    }

    x64_burst_stub_t *bs = &jc->burst_stubs[jc->num_burst_stubs++];
    bs->head_idx = i;
    bs->len = bl->len;
    bs->is_store = true;
    bs->fp_dirty_so_far = jc->fp_dirty_so_far;
    bs->fp_flags_so_far = jc->fp_flags_so_far;
    memcpy(bs->slot_loaded, jc->slot_loaded, sizeof(bs->slot_loaded));
    memcpy(bs->slot_dirty, jc->slot_dirty, sizeof(bs->slot_dirty));
    bs->const_pending_mask = jc->const_pending_mask;
    memcpy(bs->const_kind, jc->const_kind, sizeof(bs->const_kind));
    memcpy(bs->const_val, jc->const_val, sizeof(bs->const_val));

    jit_emit_va_compute(jc, bl->base, (int32_t)bl->min_off);
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF0);
    if (bl->span > 1U) {
        emit_lea_disp(b, X64_RDX, X64_RAX, (int32_t)bl->span - 1);
    } else {
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    }
    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RDX, -4096);
    emit_alu_r64_sib(b, 0x3BU, X64_RDX, X64_R14, X64_RCX, 0, 0);
    bs->miss_patch_off = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r64_sib(b, 0x03U, X64_RAX, X64_R14, X64_RCX, 0, 8);

    bool xmm0_zero = false;
    uint8_t m = 0U;
    while (m < bl->len) {
        const jit_insn_t *st = &insns[i + m];
        int32_t rel = jit_st_imm_in(st) - (int32_t)bl->min_off;
        uint32_t f3 = st->f3;
        int width = 1 << f3;

        /* 128-bit SSE2 zero-store merge: 2x adjacent 64-bit zero stores -> `movdqu [rax+rel], xmm0` */
        if (f3 == 3U && x64_store_is_zero(jc, st) && (uint8_t)(m + 1U) < bl->len) {
            const jit_insn_t *st1 = &insns[i + m + 1U];
            int32_t rel1 = jit_st_imm_in(st1) - (int32_t)bl->min_off;
            if (st1->f3 == 3U && x64_store_is_zero(jc, st1) &&
                (rel1 == rel + 8 || rel1 == rel - 8)) {
                if (!xmm0_zero) {
                    emit_sse2_p_rr(b, 0xEFU, 0, 0); /* pxor xmm0, xmm0 */
                    xmm0_zero = true;
                }
                emit_movdqu_m128_xmm(b, X64_RAX, (rel1 < rel) ? rel1 : rel, 0);
                m = (uint8_t)(m + 2U);
                continue;
            }
        }
        /* 128-bit / 64-bit zero-store merge for adjacent 32-bit zero stores */
        if (f3 == 2U && x64_store_is_zero(jc, st)) {
            if ((uint8_t)(m + 3U) < bl->len) {
                const jit_insn_t *s1 = &insns[i + m + 1U];
                const jit_insn_t *s2 = &insns[i + m + 2U];
                const jit_insn_t *s3 = &insns[i + m + 3U];
                int32_t r1 = jit_st_imm_in(s1) - (int32_t)bl->min_off;
                int32_t r2 = jit_st_imm_in(s2) - (int32_t)bl->min_off;
                int32_t r3 = jit_st_imm_in(s3) - (int32_t)bl->min_off;
                if (s1->f3 == 2U && s2->f3 == 2U && s3->f3 == 2U &&
                    x64_store_is_zero(jc, s1) && x64_store_is_zero(jc, s2) && x64_store_is_zero(jc, s3) &&
                    ((r1 == rel + 4 && r2 == rel + 8 && r3 == rel + 12) ||
                     (r1 == rel - 4 && r2 == rel - 8 && r3 == rel - 12))) {
                    if (!xmm0_zero) {
                        emit_sse2_p_rr(b, 0xEFU, 0, 0);
                        xmm0_zero = true;
                    }
                    emit_movdqu_m128_xmm(b, X64_RAX, (r3 < rel) ? r3 : rel, 0);
                    m = (uint8_t)(m + 4U);
                    continue;
                }
            }
            if ((uint8_t)(m + 1U) < bl->len) {
                const jit_insn_t *s1 = &insns[i + m + 1U];
                int32_t r1 = jit_st_imm_in(s1) - (int32_t)bl->min_off;
                if (s1->f3 == 2U && x64_store_is_zero(jc, s1) &&
                    (r1 == rel + 4 || r1 == rel - 4)) {
                    emit_mov_m64_imm32(b, X64_RAX, (r1 < rel) ? r1 : rel, 0);
                    m = (uint8_t)(m + 2U);
                    continue;
                }
            }
        }

        if (x64_store_is_zero(jc, st)) {
            if (width == 8)      emit_mov_m64_imm32(b, X64_RAX, rel, 0);
            else if (width == 4) emit_mov_m32_imm32(b, X64_RAX, rel, 0U);
            else if (width == 1) emit_mov_m8_imm8(b, X64_RAX, rel, 0U);
            else {
                emit_xor_r32_r32(b, X64_RCX, X64_RCX);
                emit_mov_m16_r16(b, X64_RAX, rel, X64_RCX);
            }
            m++;
            continue;
        }
        int hr2 = (st->rs2 != 0U && jc->const_kind[st->rs2] == CONST_NONE)
            ? jit_get_gpr_hreg_read(jc, st->rs2) : -1;
        int val_reg = (hr2 >= 0) ? hr2 : X64_RCX;
        if (hr2 < 0) {
            jit_load_gpr64(jc, X64_RCX, st->rs2);
        }
        if (width == 1)      emit_mov_m8_r8(b, X64_RAX, rel, val_reg);
        else if (width == 2) emit_mov_m16_r16(b, X64_RAX, rel, val_reg);
        else if (width == 4) emit_mov_m32_r32(b, X64_RAX, rel, val_reg);
        else                 emit_mov_m64_r64(b, X64_RAX, rel, val_reg);
        m++;
    }
    bs->done_off = b->pos;
    return true;
}

static void jit_emit_store_ex(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                              uint32_t rs1, uint32_t rs2, int32_t imm, uint32_t idx_g,
                              int width, bool is_fp,
                              uint16_t insn_off, uint16_t retired_before,
                              int cache_slot) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);

    uint32_t slow_insn = JIT_UNLIKELY(idx_g != 0U) ? (insn & ~1U) : insn;
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, slow_insn, insn_len, SLOW_KIND_ST, insn_off, retired_before);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    if (JIT_UNLIKELY(idx_g != 0U)) {
        int hb = (rs1 != 0U && jc->const_kind[rs1] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, rs1) : -1;
        int hi = (jc->const_kind[idx_g] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, idx_g) : -1;
        if (hb >= 0 && hi >= 0) {
            emit_lea_sib(b, X64_RAX, hb, hi, 0, 0);
        } else {
            jit_emit_va_compute(jc, rs1, 0);
            if (hi >= 0) {
                emit_alu_r64_r64(b, 0x03U, X64_RAX, hi);
            } else {
                jit_load_gpr64(jc, X64_RCX, idx_g);
                emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
            }
        }
    } else {
        jit_emit_va_compute(jc, rs1, imm);
    }

    if (cache_slot >= 0 && cache_slot < (int)jc->num_load_cache_slots &&
        jc->num_load_cache_jobs < X64_MAX_LOAD_CACHE_JOBS) {
        int r_tag = jc->cache_tag_reg[cache_slot];
        int r_add = jc->cache_add_reg[cache_slot];
        int32_t off_tag = X64_CACHE_STACK_BASE + cache_slot * 16;
        int32_t off_add = off_tag + 8;

        int32_t align_page_mask = -4096 | (width - 1);
        emit_mov_r64_r64(b, X64_RCX, X64_RAX);
        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, align_page_mask);
        if (r_tag >= 0) emit_alu_r64_r64(b, 0x3BU, X64_RCX, r_tag);
        else            emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RSP, off_tag);
        uint32_t miss1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        int idx_reg = r_add;
        if (r_add < 0) {
            emit_mov_r64_m64(b, X64_RDX, X64_RSP, off_add);
            idx_reg = X64_RDX;
        }
        uint32_t resume_off = b->pos;
        x64_load_cache_job_t *cj = &jc->load_cache_jobs[jc->num_load_cache_jobs++];
        cj->miss_patch1 = miss1;
        cj->resume_off = resume_off;
        cj->slow_stub_idx = stub_idx;
        cj->slot = (uint8_t)cache_slot;
        cj->width = (uint8_t)width;
        cj->is_store = true;

        if (!is_fp) {
            int val_reg = X64_RCX;
            int hr2 = (rs2 != 0U && jc->const_kind[rs2] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, rs2) : -1;
            if (hr2 >= 0) {
                val_reg = hr2;
            } else {
                jit_load_gpr64(jc, X64_RCX, rs2);
            }
            emit_store_gpr_sib(b, width, val_reg, X64_RAX, idx_reg, 0);
            return;
        }
        emit_alu_r64_r64(b, 0x03U, X64_RAX, idx_reg);
    } else {
        jit_emit_softmmu_translate(jc, X64_R14, width, stub_idx, REFILL_WRITE, false);
    }

    int val_reg = X64_RCX;
    if (is_fp) {
        if (width == 8) {
            int hx = jit_get_fpr_xmm_read(jc, rs2);
            if (hx >= 0) {
                emit_movq_r64_xmm(b, X64_RCX, hx);
            } else {
                emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_freg_off(rs2));
            }
        } else {
            emit_mov_r32_m32(b, X64_RCX, X64_RBX, rv_freg_off(rs2));
        }
    } else {
        int hr2 = (rs2 != 0U && jc->const_kind[rs2] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, rs2) : -1;
        if (hr2 >= 0) {
            val_reg = hr2;
        } else {
            jit_load_gpr64(jc, X64_RCX, rs2);
        }
    }

    if (width == 1)      emit_mov_m8_r8(b, X64_RAX, 0, val_reg);
    else if (width == 2) emit_mov_m16_r16(b, X64_RAX, 0, val_reg);
    else if (width == 4) emit_mov_m32_r32(b, X64_RAX, 0, val_reg);
    else                 emit_mov_m64_r64(b, X64_RAX, 0, val_reg);
}

/* ============================================================================
 * Inline RV64A Atomics (LR.W/D, SC.W/D, AMO*.W/D — Unified SoftMMU!)
 * ========================================================================== */

static void jit_emit_atomic(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                            uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2,
                            uint32_t f5, uint16_t insn_off, uint16_t retired_before) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    jit_emit_load_cache_inval_all(jc);

    int width = (f3 == 2U) ? 4 : 8;
    bool is_lr = (f5 == 0x02U);
    bool is_sc = (f5 == 0x03U);
    bool is_amcas = (f5 == 0x05U);
    uint8_t fused_mode = (retired_before < AEROVM_JIT_IR_MAX_INSNS) ? jc->fused_lr_sc[retired_before] : 0U;

    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, insn_len, SLOW_KIND_AMO, insn_off, retired_before);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    /* RAX = virtual address (ctx->regs[rs1]) */
    jit_load_gpr64(jc, X64_RAX, rs1);

    /* Natural alignment check (required by RV64A / LA64; misaligned traps via interpreter) */
    emit_test_r8_imm8(b, X64_RAX, (uint8_t)(width - 1));
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

    if (is_amcas) {
        /* LA64 AMCAS[_DB].{W,D}: SoftMMU write via R14 (page-scoped SLOW_BIT catches active reservations!) */
        jit_emit_softmmu_translate(jc, X64_R14, 1, stub_idx, REFILL_WRITE, false);
        emit_mov_r64_r64(b, X64_RDX, X64_RAX); /* RDX = host_ptr */
        if (width == 4) {
            jit_load_gpr32(jc, X64_R8, rs2); /* R8D = new_val (rk) */
            jit_load_gpr32(jc, X64_RAX, rd); /* EAX = cmp_val (rd) */
            emit_lock_cmpxchg_m32_r32(b, X64_RDX, X64_R8);
            if (rd != 0U) {
                emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                jit_store_gpr64(jc, rd, X64_RAX);
            }
        } else {
            jit_load_gpr64(jc, X64_R8, rs2); /* R8  = new_val (rk) */
            jit_load_gpr64(jc, X64_RAX, rd); /* RAX = cmp_val (rd) */
            emit_lock_cmpxchg_m64_r64(b, X64_RDX, X64_R8);
            if (rd != 0U) {
                jit_store_gpr64(jc, rd, X64_RAX);
            }
        }
        return;
    }

    if (is_lr) {
        /* LR.W / LR.D / LL.W / LL.D: SoftMMU read lookup */
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
        jit_emit_softmmu_translate(jc, X64_R8, 1, stub_idx, REFILL_READ, true);
        if (jc->is_smp && ((insn >> 25) & 1U) != 0U) {
            emit_mfence(b);
        }
        /* Arrives with RAX = host_ptr, R8 = va, RCX = ((va >> 8) & 0xFFF0) */
        if (width == 4) {
            emit_movsxd_r64_m32(b, X64_RDX, X64_RAX, 0);
            if (JIT_UNLIKELY(jit_tb_has_scq_reservation(jc->tb_flags) && !jc->is_smp)) {
                emit_mov_m8_imm8(b, X64_RBX, (int32_t)(offsetof(aerovm_cpu_t, la64) + offsetof(aerovm_la64_state_t, scq_valid)), 0U);
            }
        } else {
            emit_mov_r64_m64(b, X64_RDX, X64_RAX, 0);
            if (JIT_UNLIKELY(jit_tb_has_scq_reservation(jc->tb_flags) && !jc->is_smp)) {
                emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, lr_res_val), X64_RDX);
                emit_mov_m8_imm8(b, X64_RBX, (int32_t)(offsetof(aerovm_cpu_t, la64) + offsetof(aerovm_la64_state_t, scq_valid)), 0U);
                emit_test_r8_imm8(b, X64_R8, 8U);
                uint32_t jnz_unaligned16 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                emit_mov_r64_m64(b, X64_R14, X64_RAX, 8);
                emit_mov_m64_r64(b, X64_RBX, (int32_t)(offsetof(aerovm_cpu_t, la64) + offsetof(aerovm_la64_state_t, scq_val_hi)), X64_R14);
                emit_mov_m8_imm8(b, X64_RBX, (int32_t)(offsetof(aerovm_cpu_t, la64) + offsetof(aerovm_la64_state_t, scq_valid)), 1U);
                if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jnz_unaligned16, b->pos);
            }
        }
        emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 1U); /* idx * 8 */
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_pa_active));
        emit_mov_r64_sib(b, X64_RAX, X64_RAX, X64_RCX, 0, 0); /* pa_page */
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0xFFF);      /* va & 0xFFF */
        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RAX);          /* R8 = exact pa */
        if (!jc->is_smp) {
            emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 1U);
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_addr), X64_R8);
            emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_empty));
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
            jit_store_gpr64(jc, rd, X64_RDX);
            return;
        }
        if (fused_mode == 1U) {
            /* Same-TB fused LR/LL..SC (including cmpxchg): populate dedicated hart-local
             * fused_res_* fields with ZERO global smp_res_page_4k writes! If a prior unfused
             * LR left res_valid != 0, cleanly disarm it on the cold branch so smp_res_active_count
             * and smp_res_page_4k never leak! */
            emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fused_res_valid), 1U);
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fused_res_addr), X64_R8);
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fused_res_val), X64_RDX);
            jit_store_gpr64(jc, rd, X64_RDX);
            emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0);
            uint32_t je_no_stale = emit_jcc_rel32_placeholder(b, X64_CC_E);
            {
                uint64_t fn_clr = 0ULL;
                void (*p_clr)(aerovm_cpu_t *) = rv64_jit_helper_smp_clear_res;
                memcpy(&fn_clr, &p_clr, sizeof(fn_clr));
                jit_emit_call_c_helper_auto(jc, fn_clr);
            }
            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, je_no_stale, b->pos);
            return;
        }
        /* Unfused SMP LR/LL: stay inside TB and arm 4 KiB page-scoped reservation via fast C helper! */
        if (rd != 0U) {
            jit_store_gpr64(jc, rd, X64_RDX);
        }
        emit_mov_r64_r64(b, X64_RAX, X64_R8);  /* arg1 = pa (bit 0 = 1 if LA64 64-bit LL.D) */
        if (JIT_UNLIKELY(jit_tb_has_scq_reservation(jc->tb_flags) && width == 8)) {
            emit_alu_r64_imm(b, ALU_EXT_OR, X64_RAX, 1);
        }
        emit_mov_r64_r64(b, X64_RCX, X64_RDX); /* arg2 = val */
        uint64_t fn_arm = 0ULL;
        void (*p_arm)(aerovm_cpu_t *, uint64_t, uint64_t) = rv64_jit_helper_smp_lr_arm;
        memcpy(&fn_arm, &p_arm, sizeof(fn_arm));
        jit_emit_call_c_helper_auto(jc, fn_arm);
        return;
    }

    if (is_sc) {
        /* SC.W / SC.D: probe softmmu_w_active via R8 (checks PTE writable/dirty & SMC code page!) */
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
        jit_emit_softmmu_translate(jc, X64_R8, 1, stub_idx, REFILL_WRITE_SC, true);
        /* Arrives with RAX = host_ptr, R8 = va, RCX = ((va >> 8) & 0xFFF0) */
        emit_mov_r64_r64(b, X64_RDX, X64_RAX); /* RDX = host_ptr */
        emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 1U); /* idx * 8 */
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_pa_active));
        emit_mov_r64_sib(b, X64_RAX, X64_RAX, X64_RCX, 0, 0); /* pa_page */
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0xFFF);
        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RAX); /* R8 = exact pa */

        /* Load rs2 unconditionally BEFORE branching so lazy slot_loaded state is always valid! */
        jit_load_gpr64(jc, X64_RCX, rs2);

        if (jc->is_smp && fused_mode != 2U) {
            /* Unfused SMP SC: execute atomic disarm + CAS + remote reservation break without exiting TB! */
            emit_mov_r64_r64(b, X64_RAX, X64_R8); /* arg1 = pa */
            if (width == 8) {
                emit_alu_r64_imm(b, ALU_EXT_OR, X64_RDX, 1);
            }
            uint64_t fn_sc = 0ULL;
            uint64_t (*p_sc)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_smp_sc_exec;
            memcpy(&fn_sc, &p_sc, sizeof(fn_sc));
            jit_emit_call_c_helper_auto(jc, fn_sc);
            if (JIT_UNLIKELY(jit_tb_sc_returns_one_on_ok(jc->tb_flags))) {
                emit_alu_r32_imm(b, ALU_EXT_XOR, X64_RAX, 1);
            }
            jit_store_gpr64(jc, rd, X64_RAX);
            return;
        }

        int32_t rv_off = jc->is_smp
            ? (int32_t)offsetof(aerovm_cpu_t, fused_res_valid)
            : (int32_t)offsetof(aerovm_cpu_t, res_valid);
        int32_t ra_off = jc->is_smp
            ? (int32_t)offsetof(aerovm_cpu_t, fused_res_addr)
            : (int32_t)offsetof(aerovm_cpu_t, res_addr);
        if (!jc->is_smp) {
            emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
        }
        emit_cmp_m32_imm(b, X64_RBX, rv_off, 0);
        uint32_t je_fail1 = emit_jcc_rel32_placeholder(b, X64_CC_E);
        emit_mov_m32_imm32(b, X64_RBX, rv_off, 0U);
        emit_alu_r64_m64(b, 0x3BU, X64_R8, X64_RBX, ra_off);
        uint32_t jne_fail2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        if (jc->is_smp) {
            /* Fused SMP LR/LL..SC (atomic_op & cmpxchg): direct inline LOCK CMPXCHG! */
            if (width == 4) {
                emit_mov_r32_m32(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fused_res_val));
                emit_lock_cmpxchg_m32_r32(b, X64_RDX, X64_RCX);
            } else {
                emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fused_res_val));
                emit_lock_cmpxchg_m64_r64(b, X64_RDX, X64_RCX);
            }
            uint32_t jne_cas_fail = emit_jcc_rel32_placeholder(b, X64_CC_NE);
            /* CAS succeeded! Check read-only `m->smp_res_active_count == 0` (99.999% true) */
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, machine));
            emit_cmp_m32_imm(b, X64_RAX, (int32_t)offsetof(aerovm_vm_core_t, smp_res_active_count), 0);
            uint32_t je_no_rem = emit_jcc_rel32_placeholder(b, X64_CC_E);
            emit_mov_r64_r64(b, X64_RAX, X64_R8);
            emit_mov_r32_imm32(b, X64_RCX, (uint32_t)width);
            {
                uint64_t fn_inv = 0ULL;
                void (*p_inv)(aerovm_cpu_t *, uint64_t, uint64_t) = rv64_jit_helper_smp_inval_remote_res;
                memcpy(&fn_inv, &p_inv, sizeof(fn_inv));
                jit_emit_call_c_helper_auto(jc, fn_inv);
            }
            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, je_no_rem, b->pos);
            emit_xor_r32_r32(b, X64_RAX, X64_RAX);
            uint32_t jmp_sc_ok = emit_jmp_rel32_placeholder(b);

            if (JIT_LIKELY(!b->overflow)) {
                patch_rel32(b->buf, jne_cas_fail, b->pos);
                patch_rel32(b->buf, je_fail1, b->pos);
                patch_rel32(b->buf, jne_fail2, b->pos);
            }
            emit_mov_r32_imm32(b, X64_RAX, 1U);
            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jmp_sc_ok, b->pos);
        } else {
            if (width == 4) emit_mov_m32_r32(b, X64_RDX, 0, X64_RCX);
            else            emit_mov_m64_r64(b, X64_RDX, 0, X64_RCX);
            emit_xor_r32_r32(b, X64_RAX, X64_RAX);
            uint32_t jmp_sc_done = emit_jmp_rel32_placeholder(b);

            if (JIT_LIKELY(!b->overflow)) {
                patch_rel32(b->buf, je_fail1, b->pos);
                patch_rel32(b->buf, jne_fail2, b->pos);
            }
            emit_mov_r32_imm32(b, X64_RAX, 1U);
            if (JIT_LIKELY(!b->overflow)) {
                patch_rel32(b->buf, jmp_sc_done, b->pos);
            }
        }
        if (JIT_UNLIKELY(jit_tb_sc_returns_one_on_ok(jc->tb_flags))) {
            emit_alu_r32_imm(b, ALU_EXT_XOR, X64_RAX, 1);
        }
        jit_store_gpr64(jc, rd, X64_RAX);
        return;
    }

    /* AMO*: SoftMMU write via R14 (reservation-empty view forces the slow path). */
    jit_emit_softmmu_translate(jc, X64_R14, 1, stub_idx, REFILL_WRITE, false);
    emit_mov_r64_r64(b, X64_RDX, X64_RAX); /* RDX = host_ptr */

    /* Load src = rs2 into R8 BEFORE loading/writing rd */
    if (width == 4) {
        jit_load_gpr32(jc, X64_R8, rs2);
        if (jc->is_smp) {
            if (f5 == 0x01U) { /* AMOSWAP.W -> LOCK XCHG */
                emit_mov_r32_r32(b, X64_RAX, X64_R8);
                emit_lock_xchg_m32_r32(b, X64_RDX, X64_RAX);
            } else if (f5 == 0x00U) { /* AMOADD.W -> LOCK XADD */
                emit_mov_r32_r32(b, X64_RAX, X64_R8);
                emit_lock_xadd_m32_r32(b, X64_RDX, X64_RAX);
            } else { /* AMO{XOR,AND,OR,MIN,MAX,MINU,MAXU}.W -> LOCK CMPXCHG retry loop */
                emit_mov_r32_m32(b, X64_RAX, X64_RDX, 0);
                uint32_t retry_off = b->pos;
                emit_mov_r32_r32(b, X64_RCX, X64_RAX);
                switch (f5) {
                    case 0x04U: emit_alu_r32_r32(b, 0x33U, X64_RCX, X64_R8); break;
                    case 0x0CU: emit_alu_r32_r32(b, 0x23U, X64_RCX, X64_R8); break;
                    case 0x08U: emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_R8); break;
                    case 0x10U:
                        emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r32_r32(b, X64_CC_L, X64_RCX, X64_R8);
                        break;
                    case 0x14U:
                        emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r32_r32(b, X64_CC_G, X64_RCX, X64_R8);
                        break;
                    case 0x18U:
                        emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r32_r32(b, X64_CC_B, X64_RCX, X64_R8);
                        break;
                    default:
                        emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r32_r32(b, X64_CC_A, X64_RCX, X64_R8);
                        break;
                }
                emit_lock_cmpxchg_m32_r32(b, X64_RDX, X64_RCX);
                emit_jcc_to(b, X64_CC_NE, retry_off);
            }
        } else {
            emit_mov_r32_m32(b, X64_RAX, X64_RDX, 0); /* EAX = old_u */
            emit_mov_r32_r32(b, X64_RCX, X64_RAX);    /* ECX = new_u */
            switch (f5) {
                case 0x01U: emit_mov_r32_r32(b, X64_RCX, X64_R8); break; /* AMOSWAP */
                case 0x00U: emit_alu_r32_r32(b, 0x03U, X64_RCX, X64_R8); break; /* AMOADD */
                case 0x04U: emit_alu_r32_r32(b, 0x33U, X64_RCX, X64_R8); break; /* AMOXOR */
                case 0x0CU: emit_alu_r32_r32(b, 0x23U, X64_RCX, X64_R8); break; /* AMOAND */
                case 0x08U: emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_R8); break; /* AMOOR */
                case 0x10U: /* AMOMIN */
                    emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r32_r32(b, X64_CC_L, X64_RCX, X64_R8);
                    break;
                case 0x14U: /* AMOMAX */
                    emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r32_r32(b, X64_CC_G, X64_RCX, X64_R8);
                    break;
                case 0x18U: /* AMOMINU */
                    emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r32_r32(b, X64_CC_B, X64_RCX, X64_R8);
                    break;
                default: /* 0x1CU AMOMAXU */
                    emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r32_r32(b, X64_CC_A, X64_RCX, X64_R8);
                    break;
            }
            emit_mov_m32_r32(b, X64_RDX, 0, X64_RCX);
        }
        if (rd != 0U) {
            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
            jit_store_gpr64(jc, rd, X64_RAX);
        }
    } else {
        jit_load_gpr64(jc, X64_R8, rs2);
        if (jc->is_smp) {
            if (f5 == 0x01U) { /* AMOSWAP.D -> LOCK XCHG */
                emit_mov_r64_r64(b, X64_RAX, X64_R8);
                emit_lock_xchg_m64_r64(b, X64_RDX, X64_RAX);
            } else if (f5 == 0x00U) { /* AMOADD.D -> LOCK XADD */
                emit_mov_r64_r64(b, X64_RAX, X64_R8);
                emit_lock_xadd_m64_r64(b, X64_RDX, X64_RAX);
            } else { /* AMO{XOR,AND,OR,MIN,MAX,MINU,MAXU}.D -> LOCK CMPXCHG retry loop */
                emit_mov_r64_m64(b, X64_RAX, X64_RDX, 0);
                uint32_t retry_off = b->pos;
                emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                switch (f5) {
                    case 0x04U: emit_alu_r64_r64(b, 0x33U, X64_RCX, X64_R8); break;
                    case 0x0CU: emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_R8); break;
                    case 0x08U: emit_alu_r64_r64(b, 0x0BU, X64_RCX, X64_R8); break;
                    case 0x10U:
                        emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r64_r64(b, X64_CC_L, X64_RCX, X64_R8);
                        break;
                    case 0x14U:
                        emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r64_r64(b, X64_CC_G, X64_RCX, X64_R8);
                        break;
                    case 0x18U:
                        emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r64_r64(b, X64_CC_B, X64_RCX, X64_R8);
                        break;
                    default:
                        emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r64_r64(b, X64_CC_A, X64_RCX, X64_R8);
                        break;
                }
                emit_lock_cmpxchg_m64_r64(b, X64_RDX, X64_RCX);
                emit_jcc_to(b, X64_CC_NE, retry_off);
            }
        } else {
            emit_mov_r64_m64(b, X64_RAX, X64_RDX, 0); /* RAX = old_u */
            emit_mov_r64_r64(b, X64_RCX, X64_RAX);    /* RCX = new_u */
            switch (f5) {
                case 0x01U: emit_mov_r64_r64(b, X64_RCX, X64_R8); break;
                case 0x00U: emit_alu_r64_r64(b, 0x03U, X64_RCX, X64_R8); break;
                case 0x04U: emit_alu_r64_r64(b, 0x33U, X64_RCX, X64_R8); break;
                case 0x0CU: emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_R8); break;
                case 0x08U: emit_alu_r64_r64(b, 0x0BU, X64_RCX, X64_R8); break;
                case 0x10U:
                    emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r64_r64(b, X64_CC_L, X64_RCX, X64_R8);
                    break;
                case 0x14U:
                    emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r64_r64(b, X64_CC_G, X64_RCX, X64_R8);
                    break;
                case 0x18U:
                    emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r64_r64(b, X64_CC_B, X64_RCX, X64_R8);
                    break;
                default:
                    emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r64_r64(b, X64_CC_A, X64_RCX, X64_R8);
                    break;
            }
            emit_mov_m64_r64(b, X64_RDX, 0, X64_RCX);
        }
        if (rd != 0U) {
            jit_store_gpr64(jc, rd, X64_RAX);
        }
    }
}


#endif /* AEROVM_JIT_X64_SOFTMMU_ATOMIC_INL_H */

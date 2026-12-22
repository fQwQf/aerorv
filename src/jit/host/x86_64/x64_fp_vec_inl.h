/*
 * AeroVM Layer 3 (x86-64 Host Backend) — IEEE-754 FPU (SSE2/FMA3), Exact Div/Rem & RVV 1.0 Vector
 */
#ifndef AEROVM_JIT_X64_FP_VEC_INL_H
#define AEROVM_JIT_X64_FP_VEC_INL_H

/* ============================================================================
 * RV64F / RV64D Inline SSE2 / FMA3 Codegen Helpers
 * ========================================================================== */

/* Unbox RV64F single-precision value from ctx->fregs[f] into `dst_gpr` (low 32 bits).
 * Clobbers RDX and EFLAGS.
 */
static void jit_unbox_f32_to_gpr_ex(jit_buf_t *b, int dst_gpr, uint32_t f, bool is_la64) {
    if (JIT_UNLIKELY(is_la64)) {
        emit_mov_r32_m32(b, dst_gpr, X64_RBX, rv_freg_off(f));
        return;
    }
    emit_mov_r64_m64(b, dst_gpr, X64_RBX, rv_freg_off(f));
    emit_mov_r64_r64(b, X64_RDX, dst_gpr);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 32U);
    emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RDX, -1);
    uint32_t je_ok = emit_jcc_rel32_placeholder(b, X64_CC_E);
    emit_mov_r32_imm32(b, dst_gpr, RV_CANONICAL_NAN_F);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, je_ok, b->pos);
    }
}

static void jit_unbox_f32_to_xmm_ex(jit_buf_t *b, int dst_xmm, uint32_t f, bool is_la64) {
    if (JIT_UNLIKELY(is_la64)) {
        emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_freg_off(f));
        emit_movd_xmm_r32(b, dst_xmm, X64_RAX);
        return;
    }
    jit_unbox_f32_to_gpr_ex(b, X64_RAX, f, false);
    emit_movd_xmm_r32(b, dst_xmm, X64_RAX);
}
#define jit_unbox_f32_to_gpr(buf_p, dg, fr) jit_unbox_f32_to_gpr_ex((buf_p), (dg), (fr), (jc_ptr->tb_flags & TB_FLAG_LA64) != 0U)
#define jit_unbox_f32_to_xmm(buf_p, dx, fr) jit_unbox_f32_to_xmm_ex((buf_p), (dx), (fr), (jc_ptr->tb_flags & TB_FLAG_LA64) != 0U)

/* Canonicalize NaN in `xmm` (double) to RV_CANONICAL_NAN_D (0x7FF8000000000000). */
static void jit_canon_nan_d(jit_buf_t *b, int xmm) {
    emit_ucomisd(b, xmm, xmm);
    uint32_t jnp_ok = emit_jcc_rel32_placeholder(b, X64_CC_NP);
    emit_mov_r64_imm64(b, X64_RAX, RV_CANONICAL_NAN_D);
    emit_movq_xmm_r64(b, xmm, X64_RAX);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jnp_ok, b->pos);
    }
}

/* Canonicalize NaN in `xmm` (float) and NaN-box store to ctx->fregs[rd]. */
static void jit_canon_box_store_f32_ex(jit_buf_t *b, uint32_t rd, int xmm, bool is_la64) {
    emit_ucomiss(b, xmm, xmm);
    uint32_t jnp_ok = emit_jcc_rel32_placeholder(b, X64_CC_NP);
    if (JIT_UNLIKELY(is_la64)) {
        emit_mov_r32_imm32(b, X64_RAX, RV_CANONICAL_NAN_F);
    } else {
        emit_mov_r64_imm64(b, X64_RAX, RV_NAN_BOX_MASK | (uint64_t)RV_CANONICAL_NAN_F);
    }
    uint32_t jmp_store = emit_jmp_rel32_placeholder(b);

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jnp_ok, b->pos);
    }
    emit_movd_r32_xmm(b, X64_RAX, xmm); /* zero-extends eax -> rax */
    if (JIT_LIKELY(!is_la64)) {
        emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
    }

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jmp_store, b->pos);
    }
    emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
}
#define jit_canon_box_store_f32(buf_p, rd_v, xm) jit_canon_box_store_f32_ex((buf_p), (rd_v), (xm), (jc_ptr->tb_flags & TB_FLAG_LA64) != 0U)

static void jit_note_fp_write(jit_ctx_t *jc) {
    jc->fp_dirty_so_far = true;
    if (jc->fp_dirty_inline) {
        jit_emit_mark_fp_dirty(&jc->b);
    }
}

/* ============================================================================
 * RV64M Inline Division / Remainder (Exact RISC-V Edge Cases)
 * ========================================================================== */

static void jit_emit_divrem64(jit_ctx_t *jc, uint32_t rd, uint32_t rs1, uint32_t rs2,
                              bool is_signed, bool is_rem) {
    if (rd == 0U) return;
    jit_buf_t *b = &jc->b;
    jit_inval_zf(jc);

    jit_load_gpr64(jc, X64_RAX, rs1);
    jit_load_gpr64(jc, X64_RCX, rs2);

    emit_test_r64_r64(b, X64_RCX, X64_RCX);
    uint32_t jz_zero = emit_jcc_rel32_placeholder(b, X64_CC_E);

    uint32_t jmp_ovf_done = 0U;
    if (is_signed) {
        emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RCX, -1);
        uint32_t jne_div1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        emit_mov_r64_imm64(b, X64_R8, 0x8000000000000000ULL);
        emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_R8);
        uint32_t jne_div2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        if (is_rem) {
            emit_xor_r32_r32(b, X64_RDX, X64_RDX);
        }
        jmp_ovf_done = emit_jmp_rel32_placeholder(b);

        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jne_div1, b->pos);
            patch_rel32(b->buf, jne_div2, b->pos);
        }
        emit_cqo(b);
        emit_idiv_r64(b, X64_RCX);
    } else {
        emit_xor_r32_r32(b, X64_RDX, X64_RDX);
        emit_div_r64(b, X64_RCX);
    }
    uint32_t jmp_normal_done = emit_jmp_rel32_placeholder(b);

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_zero, b->pos);
    }
    if (is_rem) {
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    } else {
        emit_mov_r64_imm64(b, X64_RAX, UINT64_MAX);
    }

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jmp_normal_done, b->pos);
        if (is_signed) {
            patch_rel32(b->buf, jmp_ovf_done, b->pos);
        }
    }
    jit_store_gpr64(jc, rd, is_rem ? X64_RDX : X64_RAX);
}

static void jit_emit_divrem32(jit_ctx_t *jc, uint32_t rd, uint32_t rs1, uint32_t rs2,
                              bool is_signed, bool is_rem) {
    if (rd == 0U) return;
    jit_buf_t *b = &jc->b;
    jit_inval_zf(jc);

    jit_load_gpr32(jc, X64_RAX, rs1);
    jit_load_gpr32(jc, X64_RCX, rs2);

    emit_test_r32_r32(b, X64_RCX, X64_RCX);
    uint32_t jz_zero = emit_jcc_rel32_placeholder(b, X64_CC_E);

    uint32_t jmp_ovf_done = 0U;
    if (is_signed) {
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, -1);
        uint32_t jne_div1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)0x80000000U);
        uint32_t jne_div2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        if (is_rem) {
            emit_xor_r32_r32(b, X64_RDX, X64_RDX);
        }
        jmp_ovf_done = emit_jmp_rel32_placeholder(b);

        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jne_div1, b->pos);
            patch_rel32(b->buf, jne_div2, b->pos);
        }
        emit_cdq(b);
        emit_idiv_r32(b, X64_RCX);
    } else {
        emit_xor_r32_r32(b, X64_RDX, X64_RDX);
        emit_div_r32(b, X64_RCX);
    }
    uint32_t jmp_normal_done = emit_jmp_rel32_placeholder(b);

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_zero, b->pos);
    }
    if (is_rem) {
        emit_mov_r32_r32(b, X64_RDX, X64_RAX);
    } else {
        emit_mov_r32_imm32(b, X64_RAX, UINT32_MAX);
    }

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jmp_normal_done, b->pos);
        if (is_signed) {
            patch_rel32(b->buf, jmp_ovf_done, b->pos);
        }
    }
    emit_movsxd_r64_r32(b, X64_RAX, is_rem ? X64_RDX : X64_RAX);
    jit_store_gpr64(jc, rd, X64_RAX);
}

/* ============================================================================
 * RVV 1.0 Mid-TB Helper & Baseline x86-64 SSE2 Inline Vector Codegen
 * ========================================================================== */

static void jit_emit_vec_mid(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i) {
    jit_buf_t *b = &jc->b;
    uint32_t insn = in->insn;
    uint32_t op   = in->opcode;
    uint32_t rd   = in->rd;
    uint32_t f3   = in->f3;

    jit_flush_const_pending(jc);
    jit_inval_zf(jc);

    /* Flush dirty GPR and FPR slots so C helper sees exact guest architectural state */
    uint8_t dirty_gpr = jit_current_dirty_gpr_mask(jc);
    uint8_t dirty_fpr = jit_current_dirty_fpr_mask(jc);
    if (dirty_gpr != 0U || dirty_fpr != 0U) {
        jit_emit_flush_slots(jc, dirty_gpr, dirty_fpr);
        if (!jc->is_self_loop) {
            for (int s = 0; s < jc->num_gpr_slots; s++) {
                jc->slot_dirty[s] = false;
            }
            for (int s = 0; s < jc->num_fpr_slots; s++) {
                jc->fpr_dirty[s] = false;
            }
        }
    }

    uint16_t trap_stub = jit_alloc_mem_slow_stub(jc, insn, in->len, SLOW_KIND_VEC, in->page_off, i);

    emit_mov_r32_imm32(b, X64_RAX, insn);
    uint64_t fn_vm = 0ULL;
    int64_t (*p_vm)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_vec_mid;
    memcpy(&fn_vm, &p_vm, sizeof(fn_vm));
    jit_emit_call_c_helper(jc, fn_vm);

    emit_test_r32_r32(b, X64_RAX, X64_RAX);
    if (op == 0x27U) {
        uint32_t jz_ok = emit_jcc_rel32_placeholder(b, X64_CC_E);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, 1);
        jit_emit_jcc_slow(jc, X64_CC_E, trap_stub);
        uint16_t smc_stub = jit_alloc_slow_stub_ex(jc, (uint16_t)(in->page_off + in->len),
                                                   (uint16_t)(i + 1U), false, false);
        uint32_t jmp_smc = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, jmp_smc, smc_stub);
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jz_ok, b->pos);
        }
    } else {
        jit_emit_jcc_slow(jc, X64_CC_NE, trap_stub);
    }

    bool writes_gpr = (op == 0x57U) &&
                      (f3 == 7U || (f3 == 2U && ((insn >> 26) & 0x3FU) == 0x10U));
    if (writes_gpr && rd != 0U) {
        jc->const_kind[rd] = CONST_NONE;
        jc->const_pending_mask &= ~(1U << rd);
        int hs = jc->gpr_to_slot[rd];
        if (hs >= 0) {
            emit_mov_r64_m64(b, k_gpr_slot_regs[hs], X64_RBX, rv_reg_off(rd));
            jc->slot_loaded[hs] = true;
            if (!jc->is_self_loop) {
                jc->slot_dirty[hs] = false;
            }
        }
    }

    bool writes_fpr = (op == 0x57U) &&
                      (f3 == 1U && ((insn >> 26) & 0x3FU) == 0x10U);
    if (writes_fpr) {
        int fs = jc->fpr_to_slot[rd];
        if (fs >= 0) {
            emit_movq_xmm_m64(b, k_fpr_slot_xmms[fs], X64_RBX, rv_freg_off(rd));
            jc->fpr_loaded[fs] = true;
            if (!jc->is_self_loop) {
                jc->fpr_dirty[fs] = false;
            }
        }
    }

    jc->known_vtype_valid = false;
    jc->known_vl_is_vlmax = false;
    jc->known_vstart_zero = true;
    jc->vs_dirty_emitted = true;
}

static void jit_emit_vec_mem(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i, bool is_store) {
    jit_buf_t *b = &jc->b;
    uint32_t insn = in->insn;
    uint32_t vreg = in->rd;   /* vd (load) or vs3 (store) */
    uint32_t rs1  = in->rs1;
    uint32_t rs2  = in->rs2;
    uint32_t nf   = (insn >> 29) & 0x7U;
    int eew_shift_i = jit_vec_width_to_eew_shift(in->f3);
    if (eew_shift_i < 0) {
        jit_emit_vec_mid(jc, in, i);
        return;
    }

    /* Whole-register load/store (vl{1,2,4,8}r / vs{1,2,4,8}r) — ignores vtype & vl! */
    if (rs2 == 0x08U) {
        uint32_t nreg = nf + 1U;
        uint32_t full_bytes = nreg * RV_VLENB;
        jit_flush_const_pending(jc);
        jit_inval_zf(jc);
        uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, in->len, SLOW_KIND_VEC, in->page_off, i);
        if (jc->mprv_active) {
            uint32_t poff = emit_jmp_rel32_placeholder(b);
            jit_add_slow_patch(jc, poff, stub_idx);
            return;
        }
        if (!jc->known_vstart_zero) {
            emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
        }
        jit_load_gpr64(jc, X64_RAX, rs1);
        if (!is_store) {
            emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
        }
        jit_emit_softmmu_translate(jc, is_store ? X64_R14 : X64_R8, (int)full_bytes,
                                   stub_idx, is_store ? REFILL_WRITE : REFILL_READ, false);
        for (uint32_t k = 0U; k < nreg; k++) {
            if (is_store) {
                emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vreg + k));
                emit_movdqu_m128_xmm(b, X64_RAX, (int32_t)(k * 16U), 0);
            } else {
                emit_movdqu_xmm_m128(b, 0, X64_RAX, (int32_t)(k * 16U));
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vreg + k), 0);
            }
        }
        if (!jc->vs_dirty_emitted) {
            jit_emit_mark_vs_dirty(b);
            jc->vs_dirty_emitted = true;
        }
        jc->known_vstart_zero = true;
        return;
    }

    /* Unit-stride unmasked vle{8,16,32,64}.v / vse{8,16,32,64}.v */
    uint32_t sew_s = jc->known_sew_shift;
    int32_t  lmul_s = jc->known_lmul_s;
    uint32_t vlmax = jc->known_vlmax;
    uint32_t nreg_v = jc->known_nreg;
    uint64_t spec_vtype = jc->known_vtype;
    bool need_vtype_guard = false;

    if (!jc->known_vtype_valid) {
        spec_vtype = jc->compile_vtype_hint;
        if (!jit_vec_decode_vtype(spec_vtype, &sew_s, &lmul_s, &vlmax, &nreg_v)) {
            jit_emit_vec_mid(jc, in, i);
            return;
        }
        need_vtype_guard = true;
    }

    int32_t emul_s = lmul_s + eew_shift_i - (int32_t)sew_s;
    if (emul_s < 0 || emul_s > 3) {
        jit_emit_vec_mid(jc, in, i);
        return;
    }
    uint32_t nreg_f = 1U << (uint32_t)emul_s;
    if (!jit_vec_aligned_group(vreg, nreg_f)) {
        jit_emit_vec_mid(jc, in, i);
        return;
    }

    uint32_t full_bytes = nreg_f * RV_VLENB;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, in->len, SLOW_KIND_VEC, in->page_off, i);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    if (need_vtype_guard) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)vlmax);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }

    jit_load_gpr64(jc, X64_RAX, rs1);
    if (!is_store) {
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
    }
    jit_emit_softmmu_translate(jc, is_store ? X64_R14 : X64_R8, (int)full_bytes,
                               stub_idx, is_store ? REFILL_WRITE : REFILL_READ, false);
    for (uint32_t k = 0U; k < nreg_f; k++) {
        if (is_store) {
            emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vreg + k));
            emit_movdqu_m128_xmm(b, X64_RAX, (int32_t)(k * 16U), 0);
        } else {
            emit_movdqu_xmm_m128(b, 0, X64_RAX, (int32_t)(k * 16U));
            emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vreg + k), 0);
        }
    }
    if (!jc->vs_dirty_emitted) {
        jit_emit_mark_vs_dirty(b);
        jc->vs_dirty_emitted = true;
    }
    jc->known_vtype_valid = true;
    jc->known_vtype = spec_vtype & 0xFFULL;
    jc->known_sew_shift = sew_s;
    jc->known_lmul_s = lmul_s;
    jc->known_vlmax = vlmax;
    jc->known_nreg = nreg_v;
    jc->known_vstart_zero = true;
    jc->known_vl_is_vlmax = true;
}

static uint16_t x86_vec_common_guards(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i,
                                      uint64_t spec_vtype, bool need_vtype_guard) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, in->insn, in->len, SLOW_KIND_VEC,
                                                 in->page_off, i);
    if (need_vtype_guard) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype),
                         (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        uint32_t vlmax = 0U, nreg = 0U;
        int32_t lmul = 0;
        uint32_t sew_s = 0U;
        if (jit_vec_decode_vtype(spec_vtype, &sew_s, &lmul, &vlmax, &nreg)) {
            emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl),
                             (int32_t)vlmax);
            jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
        }
    }
    return stub_idx;
}
static void x86_vec_finish(jit_ctx_t *jc, uint64_t spec_vtype, uint32_t sew_s, int32_t lmul_s,
                           uint32_t vlmax, uint32_t nreg) {
    jit_buf_t *b = &jc->b;
    if (!jc->vs_dirty_emitted) {
        jit_emit_mark_vs_dirty(b);
        jc->vs_dirty_emitted = true;
    }
    jc->known_vtype_valid = true;
    jc->known_vtype = spec_vtype & 0xFFULL;
    jc->known_sew_shift = sew_s;
    jc->known_lmul_s = lmul_s;
    jc->known_vlmax = vlmax;
    jc->known_nreg = nreg;
    jc->known_vstart_zero = true;
    jc->known_vl_is_vlmax = true;
}
static void x86_emit_vec_mask_cmp(jit_ctx_t *jc, const jit_insn_t *in, uint32_t sew, uint32_t lmax,
                                  uint32_t nreg) {
    jit_buf_t *b = &jc->b;
    bool vv = (in->f3 == 0U);
    bool vm = ((in->insn >> 25) & 1U) != 0U;
    bool vmsne = (((in->insn >> 26) & 0x3FU) == 0x19U);
    emit_sse2_p_rr(b, 0xEFU, 2, 2); /* pxor xmm2,xmm2 (computed mask accumulator) */
    if (!vv) {
        if (in->f3 == 3U) emit_mov_r64_imm64(b, X64_RAX, (uint64_t)(int64_t)jit_sign_extend32(in->rs1, 5));
        else jit_load_gpr64(jc, X64_RAX, in->rs1);
        emit_sse2_splat_rax(b, 1, sew);
    }
    uint32_t elems = 16U >> sew;
    for (uint32_t k = 0U; k < nreg; ++k) {
        if (vv) {
            emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rs2 + k));
            emit_movdqu_xmm_m128(b, 1, X64_RBX, rv_vreg_off(in->rs1 + k));
        } else {
            emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rs2 + k));
        }
        emit_sse2_p_rr(b, (sew == 0U) ? 0x74U : (sew == 1U) ? 0x75U : 0x76U, 0, 1);
        if (sew == 1U) {
            emit_sse2_p_rr(b, 0x63U, 0, 0); /* packsswb xmm0,xmm0 */
            emit_pmovmskb_r32_xmm(b, X64_RAX, 0);
            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0xFF);
        } else if (sew == 2U) {
            emit_sse2_p_rr(b, 0x6BU, 0, 0); /* packssdw */
            emit_sse2_p_rr(b, 0x63U, 0, 0); /* packsswb */
            emit_pmovmskb_r32_xmm(b, X64_RAX, 0);
            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x0F);
        } else {
            emit_pmovmskb_r32_xmm(b, X64_RAX, 0);
        }
        uint32_t bitoff = k * elems;
        emit_movq_xmm_r64(b, 0, X64_RAX);
        if (bitoff < 64U) {
            if (bitoff != 0U) emit_psllq_imm(b, 0, (uint8_t)bitoff);
        } else {
            uint32_t sh = bitoff - 64U;
            if (sh != 0U) emit_psllq_imm(b, 0, (uint8_t)sh);
            emit_pslldq_imm(b, 0, 8U);
        }
        emit_sse2_p_rr(b, 0xEBU, 2, 0); /* por xmm2,xmm0 */
    }
    uint64_t rlo = (lmax >= 64U) ? ~0ULL : (lmax == 0U ? 0ULL : ((1ULL << lmax) - 1ULL));
    uint64_t rhi = (lmax <= 64U) ? 0ULL : (lmax >= 128U ? ~0ULL : ((1ULL << (lmax - 64U)) - 1ULL));
    emit_mov_r64_imm64(b, X64_RAX, rlo);
    emit_movq_xmm_r64(b, 1, X64_RAX);
    emit_mov_r64_imm64(b, X64_RAX, rhi);
    emit_movq_xmm_r64(b, 0, X64_RAX);
    emit_sse2_p_rr(b, 0x6CU, 1, 0); /* punpcklqdq xmm1,xmm0: range mask */
    if (vmsne) {
        emit_sse2_p_rr(b, 0x76U, 0, 0); /* pcmpeqd xmm0,xmm0: all ones */
        emit_sse2_p_rr(b, 0xEFU, 2, 0); /* pxor xmm2,xmm0: invert */
    }
    emit_sse2_p_rr(b, 0xDBU, 2, 1); /* pand xmm2, range */
    if (!vm) {
        emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(0U));
        emit_sse2_p_rr(b, 0xDBU, 0, 1); /* active = v0 & range */
        emit_movdqu_xmm_m128(b, 1, X64_RBX, rv_vreg_off(in->rd));
        emit_sse2_p_rr(b, 0xDBU, 2, 0); /* comp & active */
        emit_sse2_p_rr(b, 0xDFU, 0, 1); /* pandn: (~active)&old */
        emit_sse2_p_rr(b, 0xEBU, 0, 2);
        emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(in->rd), 0);
    } else {
        emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rd));
        emit_sse2_p_rr(b, 0xDBU, 2, 1);
        emit_sse2_p_rr(b, 0xDFU, 1, 0); /* (~range)&old */
        emit_sse2_p_rr(b, 0xEBU, 1, 2);
        emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(in->rd), 1);
    }
}
static void x86_emit_vec_mask_reduce(jit_ctx_t *jc, const jit_insn_t *in, uint32_t lmax,
                                     bool is_vcpop) {
    jit_buf_t *b = &jc->b;
    bool vm = ((in->insn >> 25) & 1U) != 0U;
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_vreg_off(in->rs2));
    emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_vreg_off(in->rs2) + 8);
    if (!vm) {
        emit_mov_r64_m64(b, X64_RDX, X64_RBX, rv_vreg_off(0U));
        emit_mov_r64_m64(b, X64_R8, X64_RBX, rv_vreg_off(0U) + 8);
        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
        emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_R8);
    }
    if (lmax < 64U) {
        uint64_t mask = (lmax == 0U) ? 0ULL : ((1ULL << lmax) - 1ULL);
        emit_mov_r64_imm64(b, X64_R8, mask);
        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_R8);
        emit_xor_r32_r32(b, X64_RCX, X64_RCX);
    } else if (lmax == 64U) {
        emit_xor_r32_r32(b, X64_RCX, X64_RCX);
    } else if (lmax < 128U) {
        uint64_t mask = (1ULL << (lmax - 64U)) - 1ULL;
        emit_mov_r64_imm64(b, X64_R8, mask);
        emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_R8);
    }
    if (is_vcpop) {
        emit_popcnt_r64_r64(b, X64_RAX, X64_RAX);
        emit_popcnt_r64_r64(b, X64_RCX, X64_RCX);
        emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
        jit_store_gpr64(jc, in->rd, X64_RAX);
    } else {
        emit_test_r64_r64(b, X64_RAX, X64_RAX);
        uint32_t jz_low = emit_jcc_rel32_placeholder(b, X64_CC_E);
        if (jc->jit->has_tzcnt) emit_tzcnt_r64_r64(b, X64_RAX, X64_RAX);
        else emit_bsf_r64_r64(b, X64_RAX, X64_RAX);
        uint32_t jmp_done1 = emit_jmp_rel32_placeholder(b);
        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_low, b->pos);
        emit_test_r64_r64(b, X64_RCX, X64_RCX);
        uint32_t jz_none = emit_jcc_rel32_placeholder(b, X64_CC_E);
        if (jc->jit->has_tzcnt) emit_tzcnt_r64_r64(b, X64_RCX, X64_RCX);
        else emit_bsf_r64_r64(b, X64_RCX, X64_RCX);
        emit_lea_disp(b, X64_RAX, X64_RCX, 64);
        uint32_t jmp_done2 = emit_jmp_rel32_placeholder(b);
        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_none, b->pos);
        emit_mov_r64_imm64(b, X64_RAX, ~0ULL);
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jmp_done1, b->pos);
            patch_rel32(b->buf, jmp_done2, b->pos);
        }
        jit_store_gpr64(jc, in->rd, X64_RAX);
    }
}
static void x86_emit_vec_mul(jit_ctx_t *jc, const jit_insn_t *in, uint32_t sew, uint32_t nreg) {
    jit_buf_t *b = &jc->b;
    bool vv = (in->f3 == 2U);
    for (uint32_t k = 0U; k < nreg; ++k) {
        if (!vv) {
            jit_load_gpr64(jc, X64_RAX, in->rs1);
            emit_sse2_splat_rax(b, 1, sew);
        }
        emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rs2 + k));
        if (vv) emit_movdqu_xmm_m128(b, 1, X64_RBX, rv_vreg_off(in->rs1 + k));
        if (sew == 1U) {
            emit_sse2_p_rr(b, 0xD5U, 0, 1); /* pmullw xmm0,xmm1 */
        } else {
            emit_movdqa_xmm_xmm(b, 2, 0);
            emit_sse2_p_rr(b, 0xF4U, 0, 1); /* pmuludq xmm0,xmm1 */
            emit_psrlq_imm(b, 2, 32U);
            emit_psrlq_imm(b, 1, 32U);
            emit_sse2_p_rr(b, 0xF4U, 2, 1);
            emit_shufps(b, 0, 2, 0x88U);
            emit_pshufd(b, 0, 0, 0xD8U);
        }
        emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(in->rd + k), 0);
    }
}
static void x86_emit_vec_ext(jit_ctx_t *jc, const jit_insn_t *in, uint32_t sew, uint32_t nreg,
                             uint32_t delta, bool is_signed) {
    jit_buf_t *b = &jc->b;
    uint32_t src_sew = sew - delta;
    emit_sse2_p_rr(b, 0xEFU, 2, 2); /* xmm2 = zero */
    for (uint32_t k = 0U; k < nreg; ++k) {
        uint32_t src_base = (k * 16U) >> delta;
        uint32_t src_reg = src_base >> 4;
        uint32_t intra = src_base & 15U;
        emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rs2 + src_reg));
        if (intra != 0U) emit_psrldq_imm(b, 0, (uint8_t)intra);
        for (uint32_t step = src_sew; step < sew; ++step) {
            if (step == 0U) {
                emit_sse2_p_rr(b, 0x60U, 0, 2); /* punpcklbw xmm0,xmm2 */
                if (is_signed) {
                    emit_psllw_imm(b, 0, 8U);
                    emit_psraw_imm(b, 0, 8U);
                }
            } else if (step == 1U) {
                if (is_signed) {
                    emit_movdqa_xmm_xmm(b, 1, 0);
                    emit_psraw_imm(b, 1, 15U);
                    emit_sse2_p_rr(b, 0x61U, 0, 1);
                } else {
                    emit_sse2_p_rr(b, 0x61U, 0, 2);
                }
            } else {
                if (is_signed) {
                    emit_movdqa_xmm_xmm(b, 1, 0);
                    emit_psrad_imm(b, 1, 31U);
                    emit_sse2_p_rr(b, 0x62U, 0, 1);
                } else {
                    emit_sse2_p_rr(b, 0x62U, 0, 2);
                }
            }
        }
        emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(in->rd + k), 0);
    }
}
static bool jit_emit_x86_vec_special(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i) {
    uint32_t f3 = in->f3;
    uint32_t f6 = (in->insn >> 26) & 0x3FU;
    bool vm = ((in->insn >> 25) & 1U) != 0U;
    bool is_mask_cmp = (f3 == 0U || f3 == 3U || f3 == 4U) && (f6 == 0x18U || f6 == 0x19U);
    bool is_mask_red = f3 == 2U && f6 == 0x10U && (in->rs1 == 0x10U || in->rs1 == 0x11U);
    bool is_vext = f3 == 2U && f6 == 0x12U && in->rs1 >= 2U && in->rs1 <= 7U;
    bool is_vmul = (f3 == 2U || f3 == 6U) && f6 == 0x25U;
    if (!is_mask_cmp && !is_mask_red && !is_vext && !is_vmul) return false;
    uint64_t spec_vtype = jc->known_vtype_valid ? jc->known_vtype : jc->compile_vtype_hint;
    uint32_t sew = 0U, vlmax = 0U, nreg = 0U;
    int32_t lmul = 0;
    if (!jit_vec_decode_vtype(spec_vtype, &sew, &lmul, &vlmax, &nreg)) {
        jit_emit_vec_mid(jc, in, i);
        return true;
    }
    bool need_vtype_guard = !jc->known_vtype_valid;
    uint32_t vext_delta = 0U;
    bool vext_signed = false;
    bool ok = true;
    if (is_mask_cmp) {
        ok = (lmul >= 0) && (sew <= 2U) && jit_vec_aligned_group(in->rs2, nreg) &&
             (f3 != 0U || jit_vec_aligned_group(in->rs1, nreg));
    } else if (is_mask_red) {
        ok = (in->rs1 != 0x10U) || jc->jit->has_popcnt;
    } else if (is_vext) {
        if (in->rs1 == 2U || in->rs1 == 3U) { vext_delta = 3U; vext_signed = (in->rs1 == 3U); }
        else if (in->rs1 == 4U || in->rs1 == 5U) { vext_delta = 2U; vext_signed = (in->rs1 == 5U); }
        else { vext_delta = 1U; vext_signed = (in->rs1 == 7U); }
        int32_t src_lmul = lmul - (int32_t)vext_delta;
        uint32_t src_nreg = (src_lmul > 0) ? (1U << (uint32_t)src_lmul) : 1U;
        if (lmul < 0 || sew < vext_delta || src_lmul < -3 ||
            !jit_vec_aligned_group(in->rd, nreg) ||
            !jit_vec_aligned_group(in->rs2, src_nreg)) ok = false;
        if (ok) {
            uint32_t last_base = (((nreg - 1U) * 16U) >> vext_delta);
            if ((uint32_t)in->rs2 + (last_base >> 4) >= 32U) ok = false;
        }
    } else if (is_vmul) {
        ok = (lmul >= 0) && vm && (sew == 1U || sew == 2U) &&
             jit_vec_aligned_group(in->rd, nreg) &&
             jit_vec_aligned_group(in->rs2, nreg) &&
             (f3 != 2U || jit_vec_aligned_group(in->rs1, nreg));
    }
    if (!ok) {
        jit_emit_vec_mid(jc, in, i);
        return true;
    }
    (void)x86_vec_common_guards(jc, in, i, spec_vtype, need_vtype_guard);
    if (is_mask_cmp) x86_emit_vec_mask_cmp(jc, in, sew, vlmax, nreg);
    else if (is_mask_red) x86_emit_vec_mask_reduce(jc, in, vlmax, in->rs1 == 0x10U);
    else if (is_vext) x86_emit_vec_ext(jc, in, sew, nreg, vext_delta, vext_signed);
    else x86_emit_vec_mul(jc, in, sew, nreg);
    x86_vec_finish(jc, spec_vtype, sew, lmul, vlmax, nreg);
    return true;
}

static void jit_emit_op_v(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i) {
    jit_buf_t *b = &jc->b;
    uint32_t insn = in->insn;
    uint32_t f3   = in->f3;
    uint32_t vd   = in->rd;
    uint32_t rs1  = in->rs1;
    uint32_t vs2  = in->rs2;
    uint32_t f6   = (insn >> 26) & 0x3FU;

    /* 1. Inline vsetvli / vsetivli (ZERO C helper calls, NEVER traps when vs_on!) */
    if (f3 == 7U) {
        bool is_imm_avl = (insn & 0xC0000000U) == 0xC0000000U;
        uint64_t new_vtype = is_imm_avl ? (uint64_t)((insn >> 20) & 0x3FFU)
                                        : (uint64_t)((insn >> 20) & 0x7FFU);
        uint32_t sew_s = 0U, vlmax = 0U, nreg = 0U;
        int32_t lmul_s = 0;
        if (!jit_vec_decode_vtype(new_vtype, &sew_s, &lmul_s, &vlmax, &nreg)) {
            jit_emit_vec_mid(jc, in, i);
            return;
        }
        uint64_t stored_vtype = new_vtype & 0xFFULL;
        bool vl_is_full = false;
        if (is_imm_avl) {
            uint64_t new_vl = ((uint64_t)rs1 <= (uint64_t)vlmax) ? (uint64_t)rs1 : (uint64_t)vlmax;
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)new_vl);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            if (vd != 0U) {
                jit_set_gpr_const(jc, vd, new_vl);
            }
            vl_is_full = (new_vl == (uint64_t)vlmax);
        } else if (rs1 == 0U && vd != 0U) {
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)vlmax);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            jit_set_gpr_const(jc, vd, (uint64_t)vlmax);
            vl_is_full = true;
        } else if (jit_is_abs_const(jc, rs1)) {
            uint64_t avl = jc->const_val[rs1];
            uint64_t new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)new_vl);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            if (vd != 0U) {
                jit_set_gpr_const(jc, vd, new_vl);
            }
            vl_is_full = (new_vl == (uint64_t)vlmax);
        } else {
            jit_inval_zf(jc);
            jit_load_gpr64(jc, X64_RAX, rs1);
            emit_mov_r32_imm32(b, X64_RCX, vlmax);
            emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)vlmax);
            emit_cmovcc_r64_r64(b, X64_CC_A, X64_RAX, X64_RCX);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), X64_RAX);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            if (vd != 0U) {
                jit_store_gpr64(jc, vd, X64_RAX);
            }
        }
        if (!jc->vs_dirty_emitted) {
            jit_emit_mark_vs_dirty(b);
            jc->vs_dirty_emitted = true;
        }
        jc->known_vtype_valid = true;
        jc->known_vtype = stored_vtype;
        jc->known_sew_shift = sew_s;
        jc->known_lmul_s = lmul_s;
        jc->known_vlmax = vlmax;
        jc->known_nreg = nreg;
        jc->known_vstart_zero = true;
        jc->known_vl_is_vlmax = vl_is_full;
        return;
    }

    /* 2. Inline whole-register move vmv{1,2,4,8}r.v (ignores vill & vl!) */
    if (f3 == 3U && f6 == 0x27U) {
        uint32_t nreg = rs1 + 1U;
        if (vd != vs2) {
            for (uint32_t k = 0U; k < nreg; k++) {
                emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vs2 + k));
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
            }
        }
        if (!jc->known_vstart_zero) {
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            jc->known_vstart_zero = true;
        }
        if (!jc->vs_dirty_emitted) {
            jit_emit_mark_vs_dirty(b);
            jc->vs_dirty_emitted = true;
        }
        return;
    }

    if (jit_emit_x86_vec_special(jc, in, i)) return;

    /* 3. Hot unmasked integer vector ALU ops via baseline x86-64 SSE2 */
    uint32_t sew_s = jc->known_sew_shift;
    int32_t  lmul_s = jc->known_lmul_s;
    uint32_t vlmax = jc->known_vlmax;
    uint32_t nreg = jc->known_nreg;
    uint64_t spec_vtype = jc->known_vtype;
    bool need_vtype_guard = false;

    if (!jc->known_vtype_valid) {
        spec_vtype = jc->compile_vtype_hint;
        if (!jit_vec_decode_vtype(spec_vtype, &sew_s, &lmul_s, &vlmax, &nreg)) {
            jit_emit_vec_mid(jc, in, i);
            return;
        }
        need_vtype_guard = true;
    }

    if (lmul_s < 0 || !jit_vec_aligned_group(vd, nreg) ||
        (f6 != 0x17U && !jit_vec_aligned_group(vs2, nreg)) ||
        (f3 == 0U && !jit_vec_aligned_group(rs1, nreg))) {
        jit_emit_vec_mid(jc, in, i);
        return;
    }

    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, in->len, SLOW_KIND_VEC, in->page_off, i);

    if (need_vtype_guard) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)vlmax);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }

    if (f3 != 0U) {
        if (f3 == 3U) {
            uint64_t simm5 = (uint64_t)(int64_t)jit_sign_extend32(rs1, 5);
            emit_mov_r64_imm64(b, X64_RAX, simm5);
        } else {
            jit_load_gpr64(jc, X64_RAX, rs1);
        }
        emit_sse2_splat_rax(b, 1, sew_s);
    }

    if (f6 == 0x17U) { /* vmv.v.v / vmv.v.i / vmv.v.x */
        if (f3 == 0U) {
            if (vd != rs1) {
                for (uint32_t k = 0U; k < nreg; k++) {
                    emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(rs1 + k));
                    emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
                }
            }
        } else {
            for (uint32_t k = 0U; k < nreg; k++) {
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 1);
            }
        }
    } else {
        static const uint8_t k_padd[4] = { 0xFCU, 0xFDU, 0xFEU, 0xD4U };
        static const uint8_t k_psub[4] = { 0xF8U, 0xF9U, 0xFAU, 0xFBU };
        uint8_t sse_op = (f6 == 0x00U) ? k_padd[sew_s] :
                         (f6 == 0x02U || f6 == 0x03U) ? k_psub[sew_s] :
                         (f6 == 0x09U) ? 0xDBU :
                         (f6 == 0x0AU) ? 0xEBU : 0xEFU;
        for (uint32_t k = 0U; k < nreg; k++) {
            if (f6 == 0x03U) { /* vrsub.vi / vrsub.vx: scalar - vs2 */
                emit_movdqa_xmm_xmm(b, 0, 1);
                emit_movdqu_xmm_m128(b, 2, X64_RBX, rv_vreg_off(vs2 + k));
                emit_sse2_p_rr(b, sse_op, 0, 2);
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
            } else if (f3 == 0U) {
                emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vs2 + k));
                emit_movdqu_xmm_m128(b, 1, X64_RBX, rv_vreg_off(rs1 + k));
                emit_sse2_p_rr(b, sse_op, 0, 1);
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
            } else {
                emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vs2 + k));
                emit_sse2_p_rr(b, sse_op, 0, 1);
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
            }
        }
    }

    if (!jc->vs_dirty_emitted) {
        jit_emit_mark_vs_dirty(b);
        jc->vs_dirty_emitted = true;
    }
    jc->known_vtype_valid = true;
    jc->known_vtype = spec_vtype & 0xFFULL;
    jc->known_sew_shift = sew_s;
    jc->known_lmul_s = lmul_s;
    jc->known_vlmax = vlmax;
    jc->known_nreg = nreg;
    jc->known_vstart_zero = true;
    jc->known_vl_is_vlmax = true;
}


static inline void x64_emit_op_fp_fma(jit_ctx_t *jc_ptr, const jit_insn_t *in,
                                      uint32_t insn, uint32_t op, uint32_t rd,
                                      uint32_t f3, uint32_t rs1, uint32_t rs2,
                                      uint32_t f7, uint32_t flags) {
    jit_buf_t *b = &jc_ptr->b;
    switch (op) {
            case 0x43U:
            case 0x47U:
            case 0x4BU:
            case 0x4FU: { /* FMADD / FMSUB / FNMSUB / FNMADD (FMA3 hardware!) */
                jit_inval_zf(jc_ptr);
                uint32_t fmt = (insn >> 25) & 0x3U;
                uint32_t rs3 = in->rs3;
                /* RISC-V -> x86 FMA3 opcode mapping:
                 *   0x43 FMADD  +(a*b)+c -> 0xA9 VFMADD213
                 *   0x47 FMSUB  +(a*b)-c -> 0xAB VFMSUB213
                 *   0x4B FNMSUB -(a*b)+c -> 0xAD VFNMADD213
                 *   0x4F FNMADD -(a*b)-c -> 0xAF VFNMSUB213
                 */
                uint8_t fma_op = (op == 0x43U) ? 0xA9U :
                                 (op == 0x47U) ? 0xABU :
                                 (op == 0x4BU) ? 0xADU : 0xAFU;
                if (fmt == 1U) {
                    /* Double-precision FMA3 directly on pinned XMM3..XMM5 when possible! */
                    int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                    int x2 = jit_get_fpr_xmm_read(jc_ptr, rs2);
                    int x3 = jit_get_fpr_xmm_read(jc_ptr, rs3);
                    int xd = jit_get_fpr_xmm_write(jc_ptr, rd);

                    if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                    if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }
                    if (x3 < 0) { emit_movq_xmm_m64(b, 2, X64_RBX, rv_freg_off(rs3)); x3 = 2; }

                    int dst_xmm;
                    if (xd >= 0 && xd != x2 && xd != x3) {
                        if (xd != x1) emit_movsd_xmm_xmm(b, xd, x1);
                        dst_xmm = xd;
                    } else {
                        emit_movsd_xmm_xmm(b, 0, x1);
                        dst_xmm = 0;
                    }
                    emit_fma3_213(b, true, fma_op, dst_xmm, x2, x3);
                    jit_canon_nan_d(b, dst_xmm);
                    if (xd >= 0) {
                        if (dst_xmm != xd) emit_movsd_xmm_xmm(b, xd, dst_xmm);
                    } else {
                        emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                    }
                } else {
                    /* Single-precision FMA3 with exact NaN-unboxing & NaN-boxing */
                    jit_unbox_f32_to_xmm(b, 0, rs1);
                    jit_unbox_f32_to_xmm(b, 1, rs2);
                    jit_unbox_f32_to_xmm(b, 2, rs3);
                    emit_fma3_213(b, false, fma_op, 0, 1, 2);
                    jit_canon_box_store_f32(b, rd, 0);
                }
                jc_ptr->fp_flags_so_far = true;
                jit_note_fp_write(jc_ptr);
                break;
            }

            case 0x53U: { /* OP-FP (SSE2) */
                jit_inval_zf(jc_ptr);
                switch (f7) {
                    case 0x01U: case 0x05U: case 0x09U: case 0x0DU: { /* FADD/FSUB/FMUL/FDIV.D */
                        uint8_t sse_op = (f7 == 0x01U) ? 0x58U :
                                         (f7 == 0x05U) ? 0x5CU :
                                         (f7 == 0x09U) ? 0x59U : 0x5EU;
                        int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                        int x2 = jit_get_fpr_xmm_read(jc_ptr, rs2);
                        int xd = jit_get_fpr_xmm_write(jc_ptr, rd);

                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }

                        int dst_xmm;
                        if (xd >= 0 && xd != x2) {
                            if (xd != x1) emit_movsd_xmm_xmm(b, xd, x1);
                            dst_xmm = xd;
                        } else {
                            emit_movsd_xmm_xmm(b, 0, x1);
                            dst_xmm = 0;
                        }
                        emit_sse_sd(b, sse_op, dst_xmm, x2);
                        jit_canon_nan_d(b, dst_xmm);
                        if (xd >= 0) {
                            if (dst_xmm != xd) emit_movsd_xmm_xmm(b, xd, dst_xmm);
                        } else {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jc_ptr->fp_flags_so_far = true;
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x2DU: { /* FSQRT.D */
                        int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                        int xd = jit_get_fpr_xmm_write(jc_ptr, rd);
                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        int dst_xmm = (xd >= 0) ? xd : 0;
                        emit_sse_sd(b, 0x51U, dst_xmm, x1);
                        jit_canon_nan_d(b, dst_xmm);
                        if (xd < 0) {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jc_ptr->fp_flags_so_far = true;
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x00U: case 0x04U: case 0x08U: case 0x0CU: { /* FADD/FSUB/FMUL/FDIV.S */
                        uint8_t sse_op = (f7 == 0x00U) ? 0x58U :
                                         (f7 == 0x04U) ? 0x5CU :
                                         (f7 == 0x08U) ? 0x59U : 0x5EU;
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        jit_unbox_f32_to_xmm(b, 1, rs2);
                        emit_sse_ss(b, sse_op, 0, 1);
                        jit_canon_box_store_f32(b, rd, 0);
                        jc_ptr->fp_flags_so_far = true;
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x2CU: { /* FSQRT.S */
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        emit_sse_ss(b, 0x51U, 0, 0);
                        jit_canon_box_store_f32(b, rd, 0);
                        jc_ptr->fp_flags_so_far = true;
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x10U: { /* FSGNJ / FSGNJN / FSGNJX .S */
                        jit_unbox_f32_to_gpr(b, X64_RAX, rs1);
                        jit_unbox_f32_to_gpr(b, X64_RCX, rs2);
                        if (f3 == 0U) {
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x7FFFFFFF);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)0x80000000U);
                            emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RCX);
                        } else if (f3 == 1U) {
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x7FFFFFFF);
                            emit_not_r32(b, X64_RCX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)0x80000000U);
                            emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RCX);
                        } else {
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)0x80000000U);
                            emit_alu_r32_r32(b, 0x33U, X64_RAX, X64_RCX);
                        }
                        if (JIT_LIKELY((jc_ptr->tb_flags & TB_FLAG_LA64) == 0U)) {
                            emit_mov_r64_imm64(b, X64_RDX, RV_NAN_BOX_MASK);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
                        }
                        emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x11U: { /* FSGNJ / FSGNJN / FSGNJX .D */
                        int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                        int x2 = jit_get_fpr_xmm_read(jc_ptr, rs2);
                        if (x1 >= 0) emit_movq_r64_xmm(b, X64_RAX, x1);
                        else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                        if (x2 >= 0) emit_movq_r64_xmm(b, X64_RCX, x2);
                        else         emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_freg_off(rs2));
                        emit_mov_r64_imm64(b, X64_RDX, RV_SIGN_MASK_D);
                        if (f3 == 0U) {
                            emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX); /* rcx &= SIGN */
                            emit_not_r64(b, X64_RDX);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX); /* rax &= ~SIGN */
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        } else if (f3 == 1U) {
                            emit_not_r64(b, X64_RCX);
                            emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                            emit_not_r64(b, X64_RDX);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        } else {
                            emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                            emit_alu_r64_r64(b, 0x33U, X64_RAX, X64_RCX);
                        }
                        int xd = jit_get_fpr_xmm_write(jc_ptr, rd);
                        if (xd >= 0) emit_movq_xmm_r64(b, xd, X64_RAX);
                        else         emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x14U: { /* FMIN.S / FMAX.S (inline ordered-unequal fast path + exact NaN/±0 cold fallback!) */
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        jit_unbox_f32_to_xmm(b, 1, rs2);
                        emit_ucomiss(b, 0, 1);
                        uint32_t je_cold = emit_jcc_rel32_placeholder(b, X64_CC_E); /* NaN (ZF=1,PF=1) OR equal (ZF=1, incl ±0.0) */
                        uint32_t jpick1 = emit_jcc_rel32_placeholder(b, (f3 == 0U) ? X64_CC_B : X64_CC_AE);
                        emit_movd_r32_xmm(b, X64_RAX, 1);
                        uint32_t jmp_box = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jpick1, b->pos);
                        }
                        emit_movd_r32_xmm(b, X64_RAX, 0);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_box, b->pos);
                        }
                        emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(jc_ptr);
                        uint32_t jmp_done = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, je_cold, b->pos);
                        }
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        uint64_t fn_fp = 0ULL;
                        int64_t (*p_fp)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
                        memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
                        jit_emit_call_c_helper(jc_ptr, fn_fp);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_done, b->pos);
                        }
                        jc_ptr->fp_flags_so_far = true;
                        break;
                    }
                    case 0x15U: { /* FMIN.D / FMAX.D (inline ordered-unequal fast path + exact NaN/±0 cold fallback!) */
                        int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                        int x2 = jit_get_fpr_xmm_read(jc_ptr, rs2);
                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }
                        emit_ucomisd(b, x1, x2);
                        uint32_t je_cold = emit_jcc_rel32_placeholder(b, X64_CC_E); /* NaN OR equal (incl ±0.0) */
                        int slot_d = jc_ptr->fpr_to_slot[rd];
                        int dst_xmm = (slot_d >= 0) ? k_fpr_slot_xmms[slot_d] : 0;
                        uint32_t jpick1 = emit_jcc_rel32_placeholder(b, (f3 == 0U) ? X64_CC_B : X64_CC_AE);
                        emit_movsd_xmm_xmm(b, dst_xmm, x2);
                        uint32_t jmp_picked = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jpick1, b->pos);
                        }
                        emit_movsd_xmm_xmm(b, dst_xmm, x1);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_picked, b->pos);
                        }
                        if (slot_d < 0) {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jit_note_fp_write(jc_ptr);
                        uint32_t jmp_done = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, je_cold, b->pos);
                        }
                        uint8_t dirty_fpr = jit_current_dirty_fpr_mask(jc_ptr);
                        if (dirty_fpr != 0U) {
                            jit_emit_flush_slots(jc_ptr, 0U, dirty_fpr);
                        }
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        uint64_t fn_fp = 0ULL;
                        int64_t (*p_fp)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
                        memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
                        jit_emit_call_c_helper(jc_ptr, fn_fp);
                        if (slot_d >= 0) {
                            emit_movq_xmm_m64(b, k_fpr_slot_xmms[slot_d], X64_RBX, rv_freg_off(rd));
                        }
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_done, b->pos);
                        }
                        if (slot_d >= 0) {
                            jc_ptr->fpr_loaded[slot_d] = true;
                            jc_ptr->fpr_dirty[slot_d] = true;
                            jc_ptr->fpr_ever_written[slot_d] = true;
                        }
                        jc_ptr->fp_flags_so_far = true;
                        break;
                    }
                    case 0x60U:
                    case 0x61U: { /* FCVT.{W,WU,L,LU}.{S,D} (inline SSE2 RNE/RTZ + exact NaN/ovf/NX parity!) */
                        bool is_d = (f7 == 0x61U);
                        bool trunc = (jit_eff_rm(f3, flags) == 1U);
                        int src_xmm;
                        if (is_d) {
                            src_xmm = jit_get_fpr_xmm_read(jc_ptr, rs1);
                            if (src_xmm < 0) {
                                emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1));
                                src_xmm = 0;
                            }
                        } else {
                            jit_unbox_f32_to_xmm(b, 0, rs1);
                            src_xmm = 0;
                        }

                        uint32_t jcold_lu = 0U;
                        uint32_t jcold_main = 0U;
                        if (rs2 == 3U) {
                            /* LU: pre-check bits < +2^63 BEFORE cvts*2si so [2^63, 2^64) NEVER sets MXCSR.IE! */
                            if (is_d) {
                                emit_movq_r64_xmm(b, X64_RCX, src_xmm);
                                emit_mov_r64_imm64(b, X64_RDX, 0x43E0000000000000ULL);
                                emit_alu_r64_r64(b, 0x3BU, X64_RCX, X64_RDX);
                                jcold_lu = emit_jcc_rel32_placeholder(b, X64_CC_AE);
                                emit_cvtsd2si_r64(b, X64_RAX, src_xmm, trunc);
                            } else {
                                emit_movd_r32_xmm(b, X64_RCX, src_xmm);
                                emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, (int32_t)0x5F000000U);
                                jcold_lu = emit_jcc_rel32_placeholder(b, X64_CC_AE);
                                emit_cvtss2si_r64(b, X64_RAX, src_xmm, trunc);
                            }
                            /* Exact NX check: convert RAX back & compare against src_xmm */
                            if (is_d) {
                                emit_cvtsi2sd_r64(b, 2, X64_RAX);
                                emit_ucomisd(b, 2, src_xmm);
                            } else {
                                emit_cvtsi2ss_r64(b, 2, X64_RAX);
                                emit_ucomiss(b, 2, src_xmm);
                            }
                        } else if (rs2 == 0U) { /* W: signed 32-bit, sign-extended to 64 */
                            if (is_d) emit_cvtsd2si_r32(b, X64_RAX, src_xmm, trunc);
                            else      emit_cvtss2si_r32(b, X64_RAX, src_xmm, trunc);
                            emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)0x80000000U);
                            jcold_main = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            if (is_d) {
                                emit_cvtsi2sd_r32(b, 2, X64_RAX);
                                emit_ucomisd(b, 2, src_xmm);
                            } else {
                                emit_cvtsi2ss_r32(b, 2, X64_RAX);
                                emit_ucomiss(b, 2, src_xmm);
                            }
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        } else if (rs2 == 1U) { /* WU: unsigned 32-bit, sign-extended from bit 31 to 64 */
                            if (is_d) emit_cvtsd2si_r64(b, X64_RAX, src_xmm, trunc);
                            else      emit_cvtss2si_r64(b, X64_RAX, src_xmm, trunc);
                            emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                            emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 32U);
                            emit_test_r64_r64(b, X64_RCX, X64_RCX);
                            jcold_main = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                            if (is_d) {
                                emit_cvtsi2sd_r64(b, 2, X64_RAX);
                                emit_ucomisd(b, 2, src_xmm);
                            } else {
                                emit_cvtsi2ss_r64(b, 2, X64_RAX);
                                emit_ucomiss(b, 2, src_xmm);
                            }
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        } else { /* L: signed 64-bit */
                            if (is_d) emit_cvtsd2si_r64(b, X64_RAX, src_xmm, trunc);
                            else      emit_cvtss2si_r64(b, X64_RAX, src_xmm, trunc);
                            emit_mov_r64_imm64(b, X64_RCX, 0x8000000000000000ULL);
                            emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_RCX);
                            jcold_main = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            if (is_d) {
                                emit_cvtsi2sd_r64(b, 2, X64_RAX);
                                emit_ucomisd(b, 2, src_xmm);
                            } else {
                                emit_cvtsi2ss_r64(b, 2, X64_RAX);
                                emit_ucomiss(b, 2, src_xmm);
                            }
                        }
                        /* Note: movsxd does NOT modify EFLAGS! ZF from ucomis{d,s} is still live! */
                        uint32_t je_exact = emit_jcc_rel32_placeholder(b, X64_CC_E);
                        emit_or_m32_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fcsr), (int8_t)RV_FP_FLAG_NX);
                        jit_emit_mark_fp_dirty(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, je_exact, b->pos);
                        }
                        uint32_t jmp_done = emit_jmp_rel32_placeholder(b);

                        /* Cold fallback: NaN, overflow, INT_MIN, or LU >= 2^63 */
                        if (JIT_LIKELY(!b->overflow)) {
                            if (rs2 == 3U) patch_rel32(b->buf, jcold_lu, b->pos);
                            else           patch_rel32(b->buf, jcold_main, b->pos);
                        }
                        uint8_t dirty_fpr = jit_current_dirty_fpr_mask(jc_ptr);
                        if (dirty_fpr != 0U) {
                            jit_emit_flush_slots(jc_ptr, 0U, dirty_fpr);
                        }
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        uint64_t fn_fp = 0ULL;
                        int64_t (*p_fp)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
                        memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
                        jit_emit_call_c_helper(jc_ptr, fn_fp);
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rd));
                        }
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_done, b->pos);
                        }
                        jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        jc_ptr->fp_flags_so_far = true;
                        break;
                    }
                    case 0x50U: { /* FLE.S / FLT.S / FEQ.S */
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        jit_unbox_f32_to_xmm(b, 1, rs2);
                        if (f3 == 2U) { /* FEQ.S */
                            emit_ucomiss(b, 0, 1);
                            emit_setcc_r8(b, 0x94U, X64_RAX); /* sete al */
                            emit_setcc_r8(b, 0x9BU, X64_RDX); /* setnp dl */
                            emit_alu_r32_r32(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        } else if (f3 == 1U) { /* FLT.S: b > a */
                            emit_comiss(b, 1, 0);
                            emit_setcc_r8(b, 0x97U, X64_RAX); /* seta al */
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        } else { /* FLE.S: b >= a */
                            emit_comiss(b, 1, 0);
                            emit_setcc_r8(b, 0x93U, X64_RAX); /* setae al */
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        }
                        jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        jc_ptr->fp_flags_so_far = true;
                        break;
                    }
                    case 0x51U: { /* FLE.D / FLT.D / FEQ.D */
                        int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                        int x2 = jit_get_fpr_xmm_read(jc_ptr, rs2);
                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }
                        if (f3 == 2U) { /* FEQ.D */
                            emit_ucomisd(b, x1, x2);
                            emit_setcc_r8(b, 0x94U, X64_RAX);
                            emit_setcc_r8(b, 0x9BU, X64_RDX);
                            emit_alu_r32_r32(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        } else if (f3 == 1U) { /* FLT.D: b > a */
                            emit_comisd(b, x2, x1);
                            emit_setcc_r8(b, 0x97U, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        } else { /* FLE.D: b >= a */
                            emit_comisd(b, x2, x1);
                            emit_setcc_r8(b, 0x93U, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        }
                        jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        jc_ptr->fp_flags_so_far = true;
                        break;
                    }
                    case 0x52U:
                    case 0x54U: { /* LA64 FCMP.cond.{D,S} $fcc[cd], fj, fk */
                        const bool is_s_cmp = (f7 == 0x54U);
                        uint32_t cd = rd & 7U;
                        uint32_t ccode = in->rs3;
                        int x1, x2;
                        if (is_s_cmp) {
                            jit_unbox_f32_to_xmm(b, 0, rs1);
                            jit_unbox_f32_to_xmm(b, 1, rs2);
                            x1 = 0; x2 = 1;
                        } else {
                            x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                            x2 = jit_get_fpr_xmm_read(jc_ptr, rs2);
                            if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                            if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }
                        }
                        if (ccode == 0x0U) {
                            emit_xor_r32_r32(b, X64_RAX, X64_RAX);
                        } else if (ccode == 0x1U || ccode == 0x3U) {
                            if (is_s_cmp) emit_ucomiss(b, x2, x1);
                            else          emit_ucomisd(b, x2, x1);
                            emit_setcc_r8(b, (ccode == 0x1U) ? 0x97U : 0x93U, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        } else if (ccode == 0x2U) {
                            if (is_s_cmp) emit_ucomiss(b, x1, x2);
                            else          emit_ucomisd(b, x1, x2);
                            emit_setcc_r8(b, 0x94U, X64_RAX);
                            emit_setcc_r8(b, 0x9BU, X64_RDX);
                            emit_alu_r32_r32(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        } else if (ccode == 0xCU) {
                            if (is_s_cmp) emit_ucomiss(b, x1, x2);
                            else          emit_ucomisd(b, x1, x2);
                            emit_setcc_r8(b, 0x95U, X64_RAX);
                            emit_setcc_r8(b, 0x9AU, X64_RDX);
                            emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RDX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        } else {
                            uint8_t sop = (ccode == 0x4U) ? 0x9AU :
                                          (ccode == 0x5U) ? 0x92U :
                                          (ccode == 0x6U) ? 0x94U :
                                          (ccode == 0x7U) ? 0x96U :
                                          (ccode == 0x8U) ? 0x95U : 0x9BU;
                            if (is_s_cmp) emit_ucomiss(b, x1, x2);
                            else          emit_ucomisd(b, x1, x2);
                            emit_setcc_r8(b, sop, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        }
                        emit_movzx_r32_m8(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)(~(1U << cd) & 0xFFU));
                        if (cd != 0U) emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, (uint8_t)cd);
                        emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_RAX);
                        emit_mov_m8_r8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc), X64_RCX);
                        break;
                    }
                    case 0x56U: { /* LA64 FFINT.{D,S}.{W,L} & FTINTRZ.{W,L}.{D,S} */
                        uint32_t sub = in->rs3;
                        if (sub == 0U || sub == 1U) { /* FFINT.D.W / FFINT.D.L (100% branch-free SSE2!) */
                            if (sub == 0U) {
                                emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                            } else {
                                int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                                if (x1 >= 0) emit_movq_r64_xmm(b, X64_RAX, x1);
                                else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                            }
                            int xd = jit_get_fpr_xmm_write(jc_ptr, rd);
                            int dst_xmm = (xd >= 0) ? xd : 0;
                            if (sub == 0U) emit_cvtsi2sd_r32(b, dst_xmm, X64_RAX);
                            else           emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                            if (xd < 0) emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                            jit_note_fp_write(jc_ptr);
                            break;
                        }
                        if (sub == 2U || sub == 3U) { /* FTINTRZ.W.D / FTINTRZ.L.D (inline SSE2 + overflow cold guard) */
                            int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                            if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                            uint32_t jcold;
                            if (sub == 2U) {
                                emit_cvtsd2si_r32(b, X64_RAX, x1, true);
                                emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)0x80000000U);
                                jcold = emit_jcc_rel32_placeholder(b, X64_CC_E);
                                emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                            } else {
                                emit_cvtsd2si_r64(b, X64_RAX, x1, true);
                                emit_mov_r64_imm64(b, X64_RCX, 0x8000000000000000ULL);
                                emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_RCX);
                                jcold = emit_jcc_rel32_placeholder(b, X64_CC_E);
                                int xd = jit_get_fpr_xmm_write(jc_ptr, rd);
                                if (xd >= 0) emit_movq_xmm_r64(b, xd, X64_RAX);
                                else         emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                            }
                            uint32_t jdone = emit_jmp_rel32_placeholder(b);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jcold, b->pos);
                            uint8_t dirty_fpr = jit_current_dirty_fpr_mask(jc_ptr);
                            if (dirty_fpr != 0U) jit_emit_flush_slots(jc_ptr, 0U, dirty_fpr);
                            emit_mov_r32_imm32(b, X64_RAX, insn);
                            uint64_t fn_fc = 0ULL;
                            int64_t (*p_fc)(aerovm_cpu_t *, uint64_t) = aerovm_la64_jit_helper_fp_conv;
                            memcpy(&fn_fc, &p_fc, sizeof(fn_fc));
                            jit_emit_call_c_helper(jc_ptr, fn_fc);
                            if (sub == 3U && jc_ptr->fpr_to_slot[rd] >= 0) {
                                emit_movq_xmm_m64(b, k_fpr_slot_xmms[jc_ptr->fpr_to_slot[rd]], X64_RBX, rv_freg_off(rd));
                            }
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jdone, b->pos);
                            jit_note_fp_write(jc_ptr);
                            break;
                        }
                        /* Sub-ops 4..7 (FFINT.S.* / FTINTRZ.*.S): inline helper without ending TB */
                        uint8_t dirty_fpr = jit_current_dirty_fpr_mask(jc_ptr);
                        if (dirty_fpr != 0U) jit_emit_flush_slots(jc_ptr, 0U, dirty_fpr);
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        uint64_t fn_fc = 0ULL;
                        int64_t (*p_fc)(aerovm_cpu_t *, uint64_t) = aerovm_la64_jit_helper_fp_conv;
                        memcpy(&fn_fc, &p_fc, sizeof(fn_fc));
                        jit_emit_call_c_helper(jc_ptr, fn_fc);
                        if (sub == 7U || sub == 9U || sub == 11U) {
                            int xd = jit_get_fpr_xmm_write(jc_ptr, rd);
                            if (xd >= 0) emit_movq_xmm_m64(b, xd, X64_RBX, rv_freg_off(rd));
                        } else if (jc_ptr->fpr_to_slot[rd] >= 0) {
                            emit_movq_xmm_m64(b, k_fpr_slot_xmms[jc_ptr->fpr_to_slot[rd]], X64_RBX, rv_freg_off(rd));
                        }
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x20U: { /* FCVT.S.D */
                        int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        emit_cvtsd2ss(b, 0, x1);
                        jit_canon_box_store_f32(b, rd, 0);
                        jc_ptr->fp_flags_so_far = true;
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x21U: { /* FCVT.D.S */
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        int xd = jit_get_fpr_xmm_write(jc_ptr, rd);
                        int dst_xmm = (xd >= 0) ? xd : 0;
                        emit_cvtss2sd(b, dst_xmm, 0);
                        jit_canon_nan_d(b, dst_xmm);
                        if (xd < 0) {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jc_ptr->fp_flags_so_far = true;
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x68U: { /* FCVT.S.{W,WU,L,LU} */
                        if (rs2 == 0U) {
                            jit_load_gpr32(jc_ptr, X64_RAX, rs1);
                            emit_cvtsi2ss_r32(b, 0, X64_RAX);
                        } else if (rs2 == 1U) {
                            jit_load_gpr32(jc_ptr, X64_RAX, rs1); /* zero-extended 32->64 in RAX */
                            emit_cvtsi2ss_r64(b, 0, X64_RAX);
                        } else if (rs2 == 2U) {
                            jit_load_gpr64(jc_ptr, X64_RAX, rs1);
                            emit_cvtsi2ss_r64(b, 0, X64_RAX);
                        } else { /* LU: unsigned 64-bit -> float (exact IEEE-754 RNE) */
                            jit_load_gpr64(jc_ptr, X64_RAX, rs1);
                            emit_test_r64_r64(b, X64_RAX, X64_RAX);
                            uint32_t js_big = emit_jcc_rel32_placeholder(b, X64_CC_S);
                            emit_cvtsi2ss_r64(b, 0, X64_RAX);
                            uint32_t jmp_done = emit_jmp_rel32_placeholder(b);
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, js_big, b->pos);
                            }
                            emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                            emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 1U);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 1);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            emit_cvtsi2ss_r64(b, 0, X64_RAX);
                            emit_sse_ss(b, 0x58U, 0, 0); /* addss xmm0, xmm0 */
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, jmp_done, b->pos);
                            }
                        }
                        emit_movd_r32_xmm(b, X64_RAX, 0);
                        emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x69U: { /* FCVT.D.{W,WU,L,LU} */
                        int xd = jit_get_fpr_xmm_write(jc_ptr, rd);
                        int dst_xmm = (xd >= 0) ? xd : 0;
                        if (rs2 == 0U) {
                            jit_load_gpr32(jc_ptr, X64_RAX, rs1);
                            emit_cvtsi2sd_r32(b, dst_xmm, X64_RAX);
                        } else if (rs2 == 1U) {
                            jit_load_gpr32(jc_ptr, X64_RAX, rs1); /* zero-extended 32->64 in RAX */
                            emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                        } else if (rs2 == 2U) {
                            jit_load_gpr64(jc_ptr, X64_RAX, rs1);
                            emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                        } else { /* LU: unsigned 64-bit -> double (exact IEEE-754 RNE) */
                            jit_load_gpr64(jc_ptr, X64_RAX, rs1);
                            emit_test_r64_r64(b, X64_RAX, X64_RAX);
                            uint32_t js_big = emit_jcc_rel32_placeholder(b, X64_CC_S);
                            emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                            uint32_t jmp_done = emit_jmp_rel32_placeholder(b);
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, js_big, b->pos);
                            }
                            emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                            emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 1U);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 1);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                            emit_sse_sd(b, 0x58U, dst_xmm, dst_xmm); /* addsd dst, dst */
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, jmp_done, b->pos);
                            }
                        }
                        if (xd < 0) {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x70U: { /* FMV.X.W (sign-extend low 32 bits) */
                        if (rd != 0U) {
                            int hd = jit_get_gpr_hreg_write(jc_ptr, rd);
                            if (hd >= 0) {
                                emit_movsxd_r64_m32(b, hd, X64_RBX, rv_freg_off(rs1));
                            } else {
                                emit_movsxd_r64_m32(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                                emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                            }
                        }
                        break;
                    }
                    case 0x71U: { /* FMV.X.D */
                        if (rd != 0U) {
                            int x1 = jit_get_fpr_xmm_read(jc_ptr, rs1);
                            int hd = jit_get_gpr_hreg_write(jc_ptr, rd);
                            if (x1 >= 0 && hd >= 0) {
                                emit_movq_r64_xmm(b, hd, x1);
                            } else if (x1 >= 0) {
                                emit_movq_m64_xmm(b, X64_RBX, rv_reg_off(rd), x1);
                            } else if (hd >= 0) {
                                emit_mov_r64_m64(b, hd, X64_RBX, rv_freg_off(rs1));
                            } else {
                                emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                                emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                            }
                        }
                        break;
                    }
                    case 0x78U: { /* FMV.W.X / LA64 MOVGR2FR.W */
                        jit_load_gpr32(jc_ptr, X64_RAX, rs1);
                        if (JIT_LIKELY((jc_ptr->tb_flags & TB_FLAG_LA64) == 0U)) {
                            emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        }
                        emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    case 0x79U: { /* FMV.D.X */
                        int h1 = (jc_ptr->const_kind[rs1] != CONST_NONE) ? -1 : jit_get_gpr_hreg_read(jc_ptr, rs1);
                        int xd = jit_get_fpr_xmm_write(jc_ptr, rd);
                        if (h1 >= 0 && xd >= 0) {
                            emit_movq_xmm_r64(b, xd, h1);
                        } else if (h1 >= 0) {
                            emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), h1);
                        } else {
                            jit_load_gpr64(jc_ptr, X64_RAX, rs1);
                            if (xd >= 0) emit_movq_xmm_r64(b, xd, X64_RAX);
                            else         emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        }
                        jit_note_fp_write(jc_ptr);
                        break;
                    }
                    default:
                        break;
                }
                break;
            }

        default:
            break;
    }
}

#endif /* AEROVM_JIT_X64_FP_VEC_INL_H */

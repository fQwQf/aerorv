/* x86-64 idiom accelerator prologue emission & Pass-1.5 fused SuperOp lowering. */
/* ============================================================================
 * Pass 2: Optimizing Codegen
 * ========================================================================== */

static uint8_t branch_cc_from_f3(uint32_t f3, bool invert) {
    uint8_t cc;
    switch (f3) {
        case 0U: case 2U: cc = X64_CC_E;  break;
        case 1U: case 3U: cc = X64_CC_NE; break;
        case 4U: cc = X64_CC_L;  break;
        case 5U: cc = X64_CC_GE; break;
        case 6U: cc = X64_CC_B;  break;
        default: cc = X64_CC_AE; break;
    }
    return invert ? (uint8_t)(cc ^ 1U) : cc;
}

static bool eval_branch_const(uint32_t f3, uint64_t a, uint64_t b) {
    switch (f3) {
        case 0U: return a == b;
        case 1U: return a != b;
        case 4U: return (int64_t)a < (int64_t)b;
        case 5U: return (int64_t)a >= (int64_t)b;
        case 6U: return a < b;
        default: return a >= b;
    }
}

static bool next_insn_is_bz_on_reg(const jit_insn_t *insns, uint16_t count, uint16_t idx, uint32_t reg) {
    if (reg == 0U || idx + 1U >= count) return false;
    const jit_insn_t *nxt = &insns[idx + 1U];
    if (nxt->opcode != 0x63U) return false;
    if (nxt->f3 != 0U && nxt->f3 != 1U) return false;
    return (nxt->rs1 == reg && nxt->rs2 == 0U) || (nxt->rs2 == reg && nxt->rs1 == 0U);
}


/* ============================================================================
 * x86_64 SHA-256 guest-loop recognition and helper emission
 * ========================================================================== */
/* Emit a prologue helper call for SHA-256 acceleration. The helper runs before
 * any pinned-register slots are loaded/synced (guest state lives in ctx->regs).
 * Positive return: budget -= steps and chain-exit to exit_pc.
 * Negative (loop partial): budget += rc (subtract executed steps) and exit with
 * PC at loop start so the dispatcher resumes the remaining budget cleanly.
 * Zero: fall through to the normal translated body. */
static void x64_emit_idiom_helper(jit_ctx_t *jc, const aerovm_jit_idiom_match_t *im,
                                  uint64_t tb_pc) {
    jit_buf_t *b = &jc->b;
    uint8_t pg_end = 0U, pg_start = 0U;
    uint32_t pg_min = 0U, pg_min_start = 0U;
    uint32_t jb_short = 0U, jb_min_start = 0U;
    bool has_pg = jit_idiom_decode_preguard(im, &pg_end, &pg_start, &pg_min, &pg_min_start);
    if (has_pg) {
        if (pg_min_start > 0U) {
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(pg_start));
            emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)pg_min_start);
            jb_min_start = emit_jcc_rel32_placeholder(b, X64_CC_B);
        }
        if (pg_start == 0U) {
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(pg_end));
            emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)pg_min);
        } else {
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(pg_end));
            emit_alu_r64_m64(b, 0x2BU, X64_RAX, X64_RBX, rv_reg_off(pg_start)); /* sub rax, start */
            emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)pg_min);
        }
        jb_short = emit_jcc_rel32_placeholder(b, X64_CC_B);
    }
    emit_mov_r64_r64(b, X64_RAX, X64_R12);
    if (im->meta <= 0xFFFFFFFFULL) {
        emit_mov_r32_imm32(b, X64_RCX, (uint32_t)im->meta);
    } else {
        emit_mov_r64_imm64(b, X64_RCX, im->meta);
    }
    if (im->is_4arg_pc) {
        emit_mov_r64_imm64(b, X64_RDX, tb_pc);
    }
    emit_mov_r64_imm64(b, X64_R8, (uint64_t)im->fn_addr);
    emit_call_to(b, jc->jit->helper_call_fast_off);
    emit_test_r64_r64(b, X64_RAX, X64_RAX);
    uint32_t jz_fail = emit_jcc_rel32_placeholder(b, X64_CC_E);
    uint32_t js_partial = 0U;
    if (!im->is_4arg_pc) {
        js_partial = emit_jcc_rel32_placeholder(b, X64_CC_S);
    }
    emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX); /* sub r12, steps */
    int64_t exit_delta = (int64_t)(im->exit_pc - (tb_pc & ~0xFFFULL));
    jit_emit_chainable_exit_delta(jc, exit_delta, false);
    if (!im->is_4arg_pc) {
        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, js_partial, b->pos);
        emit_alu_r64_r64(b, 0x03U, X64_R12, X64_RAX); /* add r12, negative rc */
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
        uint32_t start_off = (uint32_t)(tb_pc & 0xFFFULL);
        if (start_off != 0U) emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)start_off);
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
        emit_jmp_to(b, jc->jit->exit_epilogue_off);
    }
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_fail, b->pos);
        if (has_pg) {
            patch_rel32(b->buf, jb_short, b->pos);
            if (pg_min_start > 0U) patch_rel32(b->buf, jb_min_start, b->pos);
        }
    }
}

static inline jit_target_caps_t x64_target_caps(void) {
    jit_target_caps_t caps;
    caps.cap_mask = AEROVM_JIT_CAP_ROR |
                    AEROVM_JIT_CAP_NOT_COMBINE |
                    AEROVM_JIT_CAP_ADDR_ZEXT |
                    AEROVM_JIT_CAP_BITFIELD_EXT |
                    AEROVM_JIT_CAP_WIDTH_EXT |
                    AEROVM_JIT_CAP_LOAD_BURST |
                    AEROVM_JIT_CAP_STORE_BURST |
                    AEROVM_JIT_CAP_ALU_IMM32;
    /* 1-insn zero-extract for all widths 1..32 (MOVZX r8/r16, MOV r32, or AND r32, mask) */
    caps.ext_zero_mask = 0x00000001FFFFFFFEULL;
    /* 1-insn sign-extract for widths 8, 16, 32 (MOVSX r8/r16, MOVSXD r32) */
    caps.ext_sign_mask = (1ULL << 8) | (1ULL << 16) | (1ULL << 32);
    /* Fold NOT temp + AND/OR/XOR (using BMI1 3-op ANDN when available) */
    caps.not_combine_mask = (uint8_t)((1U << 4) | (1U << 6) | (1U << 7));
    /* LEA [base + zext32(idx) * (1 << k)] supports k in 0..3 */
    caps.max_addr_zext_shift = 3U;
    return caps;
}

static bool x64_emit_superop(jit_ctx_t *jc, uint16_t i,
                             const jit_opt_plan_t *plan) {
    if (!plan->has_state || plan->state[i] != AEROVM_JIT_IR_SUPEROP_HEAD) {
        return false;
    }
    const jit_superop_t *s = &plan->sop[i];
    jit_buf_t *eb = &jc->b;

    switch (s->kind) {
    case AEROVM_JIT_SOP_ROR: {
        uint8_t src = s->src0, dst = s->dst, sh = s->imm0;
        bool is_w = (s->flags & 1U) != 0U;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, src);
        if (jit_is_abs_const(jc, src)) {
            uint64_t res = is_w
                ? (uint64_t)(int64_t)(int32_t)jit_ror32((uint32_t)jc->const_val[src], sh)
                : jit_ror64(jc->const_val[src], sh);
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        int hs = jit_get_gpr_hreg_read(jc, src);
        int hd = jit_get_gpr_hreg_write(jc, dst);
        int work = (hd >= 0) ? hd : X64_RAX;
        if (is_w) {
            if (hs >= 0) {
                if (work != hs) emit_mov_r32_r32(eb, work, hs);
            } else {
                emit_mov_r32_m32(eb, work, X64_RBX, rv_reg_off(src));
            }
            jit_inval_zf(jc);
            emit_shift_r32_imm(eb, SH_EXT_ROR, work, sh);
            if (!(plan->has_omit_ext && plan->omit_ext[i])) emit_movsxd_r64_r32(eb, work, work);
        } else {
            if (hs >= 0) emit_mov_r64_r64(eb, work, hs);
            else         emit_mov_r64_m64(eb, work, X64_RBX, rv_reg_off(src));
            jit_inval_zf(jc);
            emit_shift_r64_imm(eb, SH_EXT_ROR, work, sh);
        }
        if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_NOT_LOGIC: {
        uint8_t src = s->src0, other = s->src1, dst = s->dst, op = s->imm0;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, src);
        jit_ensure_not_pcrel(jc, other);
        if (jit_is_abs_const(jc, other) && jit_is_abs_const(jc, src)) {
            uint64_t a = jc->const_val[other];
            uint64_t v = jc->const_val[src];
            uint64_t res = (op == 7U) ? (a & ~v) :
                           (op == 6U) ? (a | ~v) : ~(a ^ v);
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        jit_inval_zf(jc);
        if (op == 7U && jc->jit->has_tzcnt) {
            int hs = (src != 0U && jc->const_kind[src] == CONST_NONE)
                ? jit_get_gpr_hreg_read(jc, src) : -1;
            int ho = (other != 0U && jc->const_kind[other] == CONST_NONE)
                ? jit_get_gpr_hreg_read(jc, other) : -1;
            if (hs < 0) { jit_load_gpr64(jc, X64_RCX, src); hs = X64_RCX; }
            if (ho < 0) { jit_load_gpr64(jc, X64_RAX, other); ho = X64_RAX; }
            int hd = jit_get_gpr_hreg_write(jc, dst);
            int dreg = (hd >= 0) ? hd : X64_RAX;
            emit_bmi1_andn(eb, true, dreg, hs, ho);
            if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
            return true;
        }
        jit_load_gpr64(jc, X64_RAX, other);
        jit_load_gpr64(jc, X64_RCX, src);
        if (op == 4U) {
            emit_alu_r64_r64(eb, 0x33U, X64_RAX, X64_RCX);
            emit_not_r64(eb, X64_RAX);
        } else {
            emit_not_r64(eb, X64_RCX);
            emit_alu_r64_r64(eb, (op == 6U) ? 0x0BU : 0x23U, X64_RAX, X64_RCX);
        }
        jit_store_gpr64(jc, dst, X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_SCALED_ADDR_UW: {
        uint8_t base = s->src0, idx = s->src1, dst = s->dst, shift = s->imm0;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, idx);
        if (jit_is_abs_const(jc, base) && jit_is_abs_const(jc, idx)) {
            uint64_t res = jc->const_val[base] +
                           (((uint64_t)(uint32_t)jc->const_val[idx]) << shift);
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        if (jc->zf_reg == (int)dst) jit_inval_zf(jc);
        if (base == 0U) {
            jit_load_gpr32(jc, X64_RAX, idx);
            if (shift != 0U) {
                jit_inval_zf(jc);
                emit_shift_r64_imm(eb, SH_EXT_SHL, X64_RAX, shift);
            }
            jit_store_gpr64(jc, dst, X64_RAX);
            return true;
        }
        int hb = (jc->const_kind[base] == CONST_NONE)
            ? jit_get_gpr_hreg_read(jc, base) : -1;
        if (hb < 0) {
            jit_load_gpr64(jc, X64_RCX, base);
            hb = X64_RCX;
        }
        /* Read idx BEFORE mutating dst slot metadata so `dst == idx` stays coherent */
        if (shift == 0U) {
            /* 1-cycle Fast LEA [base + index*1] across all 4 ports */
            jit_load_gpr32(jc, X64_RAX, idx);
            int hd = jit_get_gpr_hreg_write(jc, dst);
            int dreg = (hd >= 0) ? hd : X64_RAX;
            emit_lea_sib(eb, dreg, hb, X64_RAX, 0, 0);
            if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
            return true;
        }
        /* shift in 1..3: emit wide-port `shl + add` instead of 3-cycle Port-1-only Slow-LEA */
        jit_inval_zf(jc);
        int hi = (jc->const_kind[idx] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, idx) : -1;
        int hd_peek = (jc->gpr_to_slot[dst] >= 0) ? k_gpr_slot_regs[(int)jc->gpr_to_slot[dst]] : -1;
        if (hd_peek >= 0 && hd_peek != hb) {
            if (hi >= 0) emit_mov_r32_r32(eb, hd_peek, hi);
            else         jit_load_gpr32(jc, hd_peek, idx);
            int hd = jit_get_gpr_hreg_write(jc, dst);
            emit_shift_r64_imm(eb, SH_EXT_SHL, hd, shift);
            emit_alu_r64_r64(eb, 0x03U, hd, hb);
            jc->zf_reg = (int)dst;
            return true;
        }
        jit_load_gpr32(jc, X64_RAX, idx);
        emit_shift_r64_imm(eb, SH_EXT_SHL, X64_RAX, shift);
        int hd = jit_get_gpr_hreg_write(jc, dst);
        if (hd >= 0) {
            if (hd == hb) {
                emit_alu_r64_r64(eb, 0x03U, hd, X64_RAX);
            } else {
                emit_alu_r64_r64(eb, 0x03U, X64_RAX, hb);
                emit_mov_r64_r64(eb, hd, X64_RAX);
            }
            jc->zf_reg = (int)dst;
        } else {
            emit_alu_r64_r64(eb, 0x03U, X64_RAX, hb);
            emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
        }
        return true;
    }

    case AEROVM_JIT_SOP_BITFIELD_EXT: {
        uint8_t src = s->src0, dst = s->dst, shift = s->imm0, width = s->imm1;
        bool is_w = (s->flags & 1U) != 0U;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, src);
        uint32_t mask = (1U << width) - 1U;
        if (jit_is_abs_const(jc, src)) {
            uint64_t v = is_w ? (uint64_t)(uint32_t)jc->const_val[src]
                              : jc->const_val[src];
            jit_set_gpr_const(jc, dst, (v >> shift) & (uint64_t)mask);
            return true;
        }
        int hs = jit_get_gpr_hreg_read(jc, src);
        int hd = jit_get_gpr_hreg_write(jc, dst);
        int work = (hd >= 0) ? hd : X64_RAX;
        if (is_w) {
            if (hs >= 0) {
                if (work != hs) emit_mov_r32_r32(eb, work, hs);
            } else {
                emit_mov_r32_m32(eb, work, X64_RBX, rv_reg_off(src));
            }
            jit_inval_zf(jc);
            emit_shift_r32_imm(eb, SH_EXT_SHR, work, shift);
        } else {
            if (hs >= 0) emit_mov_r64_r64(eb, work, hs);
            else         emit_mov_r64_m64(eb, work, X64_RBX, rv_reg_off(src));
            jit_inval_zf(jc);
            emit_shift_r64_imm(eb, SH_EXT_SHR, work, shift);
        }
        emit_alu_r32_imm(eb, ALU_EXT_AND, work, (int32_t)mask);
        if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_WIDTH_EXT: {
        uint8_t src = s->src0, dst = s->dst, width = s->imm0;
        bool arith = (s->flags & 1U) != 0U;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, src);
        if (jit_is_abs_const(jc, src)) {
            uint64_t v = jc->const_val[src];
            unsigned sh = 64U - (unsigned)width;
            uint64_t res = arith
                ? (uint64_t)((int64_t)(v << sh) >> sh)
                : ((v << sh) >> sh);
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        jit_load_gpr32(jc, X64_RAX, src);
        if (arith) {
            if (width == 8U)       emit_movsx_r64_r8(eb, X64_RAX, X64_RAX);
            else if (width == 16U) emit_movsx_r64_r16(eb, X64_RAX, X64_RAX);
            else                   emit_movsxd_r64_r32(eb, X64_RAX, X64_RAX);
        } else {
            if (width == 8U)       emit_movzx_r32_r8(eb, X64_RAX, X64_RAX);
            else if (width == 16U) emit_movzx_r32_r16(eb, X64_RAX, X64_RAX);
            else if (width < 32U) {
                jit_inval_zf(jc);
                emit_alu_r32_imm(eb, ALU_EXT_AND, X64_RAX, (int32_t)((1U << width) - 1U));
            }
        }
        jit_store_gpr64(jc, dst, X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_INT_MADD: {
        uint8_t a = s->src0, b_reg = s->src1, acc = s->src2, dst = s->dst;
        bool is_w = (s->flags & 1U) != 0U;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, a);
        jit_ensure_not_pcrel(jc, b_reg);
        jit_ensure_not_pcrel(jc, acc);
        jit_inval_zf(jc);
        if (is_w) {
            jit_load_gpr32(jc, X64_RAX, a);
            jit_load_gpr32(jc, X64_RCX, b_reg);
            emit_imul_r32_r32(eb, X64_RAX, X64_RCX);
            jit_load_gpr32(jc, X64_RCX, acc);
            emit_alu_r32_r32(eb, 0x03U, X64_RAX, X64_RCX);
            if (!(plan->has_omit_ext && plan->omit_ext[i])) emit_movsxd_r64_r32(eb, X64_RAX, X64_RAX);
        } else {
            jit_load_gpr64(jc, X64_RAX, a);
            jit_load_gpr64(jc, X64_RCX, b_reg);
            emit_imul_r64_r64(eb, X64_RAX, X64_RCX);
            jit_load_gpr64(jc, X64_RCX, acc);
            emit_alu_r64_r64(eb, 0x03U, X64_RAX, X64_RCX);
        }
        jit_store_gpr64(jc, dst, X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_ALU_IMM32: {
        uint8_t src = s->src0, dst = s->dst, f3 = s->imm0;
        bool is_w = (s->flags & 1U) != 0U;
        int32_t simm = s->simm32;
        if (dst == 0U) return true;
        if (f3 == 0U && !is_w && jit_is_pcrel(jc, src)) {
            int64_t total = (int64_t)(int32_t)jc->const_val[src] + (int64_t)simm;
            if (fit_i32((uint64_t)total)) {
                jit_set_gpr_pcrel(jc, dst, (int32_t)total);
                return true;
            }
        }
        jit_ensure_not_pcrel(jc, src);
        if (jit_is_abs_const(jc, src)) {
            uint64_t av = jc->const_val[src];
            uint64_t im = (uint64_t)(int64_t)simm;
            uint64_t res = (f3 == 0U) ? (av + im) :
                           (f3 == 4U) ? (av ^ im) :
                           (f3 == 6U) ? (av | im) : (av & im);
            if (is_w) res = (uint64_t)(int64_t)(int32_t)res;
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        uint8_t alu_ext = (f3 == 0U) ? ALU_EXT_ADD :
                          (f3 == 4U) ? ALU_EXT_XOR :
                          (f3 == 6U) ? ALU_EXT_OR  : ALU_EXT_AND;
        int hs = (src != 0U && jc->const_kind[src] == CONST_NONE)
            ? jit_get_gpr_hreg_read(jc, src) : -1;
        int hd = jit_get_gpr_hreg_write(jc, dst);
        int work = (hd >= 0) ? hd : X64_RAX;
        if (is_w) {
            if (hs >= 0) {
                if (work != hs) emit_mov_r32_r32(eb, work, hs);
            } else {
                jit_load_gpr32(jc, work, src);
            }
            if (simm != 0 || f3 == 7U) {
                jit_inval_zf(jc);
                emit_alu_r32_imm(eb, alu_ext, work, simm);
            }
            if (!(plan->has_omit_ext && plan->omit_ext[i])) emit_movsxd_r64_r32(eb, work, work);
        } else if (f3 == 0U && hs >= 0 && simm != 0) {
            /* 3-operand 64-bit LEA dst, [src + simm32] (no MOV, no flag clobber!) */
            emit_lea_disp(eb, work, hs, simm);
        } else {
            if (hs >= 0) {
                if (work != hs) emit_mov_r64_r64(eb, work, hs);
            } else {
                jit_load_gpr64(jc, work, src);
            }
            if (simm != 0 || f3 == 7U) {
                jit_inval_zf(jc);
                emit_alu_r64_imm(eb, alu_ext, work, simm);
            }
        }
        if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), work);
        return true;
    }

    default:
        return false;
    }
}


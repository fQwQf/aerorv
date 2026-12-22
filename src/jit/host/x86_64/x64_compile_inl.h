/*
 * AeroVM Layer 3 (x86-64 Host Backend) — Pass-2 Optimizing Compiler Driver & Backend Vtable
 */
#ifndef AEROVM_JIT_X64_COMPILE_INL_H
#define AEROVM_JIT_X64_COMPILE_INL_H

#include "jit/host/x86_64/x64_regalloc_inl.h"
#include "jit/host/x86_64/x64_softmmu_atomic_inl.h"
#include "jit/host/x86_64/x64_fp_vec_inl.h"
#include "jit/host/x86_64/x64_system_inl.h"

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

static uint32_t x64_compile(rv64_jit_state_t *jit, aerovm_cpu_t *ctx,
                            const jit_tb_front_t *front,
                            uint32_t tb_start_off, uint32_t tb_buf_cap) {
    const jit_insn_t *insns = front->insns;
    uint16_t count = front->count;
    uint64_t start_pc = front->start_pc;
    uint64_t cur_pc = front->cur_pc;
    uint64_t page_base_va = front->page_base_va;
    uint32_t ram_page_4k = front->ram_page_4k;
    uint32_t flags = front->flags;
    bool ended_with_term = front->ended_with_term;
    bool is_cross_page_tb = front->is_cross_page_tb;
    bool is_self_loop = front->is_self_loop;
    bool is_single_step = front->is_single_step;
    bool tb_uses_fp_flags = front->tb_uses_fp_flags;
    bool tb_writes_fp = front->tb_writes_fp;
    bool has_slow_before_first_fp_write = front->has_slow_before_first_fp_write;
    const uint16_t *gpr_score = front->gpr_score;
    const bool *gpr_written = front->gpr_written;
    const uint16_t *fpr_d_score = front->fpr_d_score;
    const bool *fpr_d_written = front->fpr_d_written;
    const bool *fpr_used_s = front->fpr_used_s;
    jit_ctx_t jc;
    memset(&jc, 0, offsetof(jit_ctx_t, slow_stubs));
    jc.b.buf = jit->code_buf;
    jc.b.pos = tb_start_off;
    jc.b.cap = tb_buf_cap;
    jc.jit = jit;
    jc.tb_start_pc = start_pc;
    jc.tb_page_base = page_base_va;
    jc.tb_start_page_off = (uint16_t)(start_pc & 0xFFFULL);
    jc.tb_flags = flags;
    jc.pa_page1 = ram_page_4k;
    jc.is_cross_page_tb = is_cross_page_tb;
    jc.tb_count = count;
    jc.priv = (int)(flags & 3U);
    jc.mprv_active = (jc.priv == RV_PRIV_M) && ((flags & TB_FLAG_MPRV) != 0U);
    jc.sum = (flags & TB_FLAG_SUM) != 0U;
    jc.mxr = (flags & TB_FLAG_MXR) != 0U;
    jc.fp_on = (flags & TB_FLAG_FP_ON) != 0U;
    jc.vs_on = (flags & TB_FLAG_VS_ON) != 0U;
    jc.is_self_loop = is_self_loop;
    jc.is_single_step = is_single_step;
    jc.is_smp = (ctx->num_harts > 1U);
    jc.is_shared_smp = jit->is_shared_smp;
    jc.is_overcommit = (ctx->machine != NULL && ctx->machine->is_overcommit != 0U);
    jc.tb_uses_fp_flags = tb_uses_fp_flags;
    jc.tb_writes_fp = tb_writes_fp;
    jc.fp_dirty_inline = has_slow_before_first_fp_write;
    jc.compile_vtype_hint = ctx->vtype;
    jc.zf_reg = -1;
    jc.const_kind[0] = CONST_ABS;
    jc.const_val[0] = 0ULL;

    (void)fpr_used_s;
    memset(jc.gpr_to_slot, -1, sizeof(jc.gpr_to_slot));
    if (jit->compile_has_fp_op) {
        memset(jc.fpr_to_slot, -1, sizeof(jc.fpr_to_slot));
    }

    aerovm_jit_idiom_match_t idiom_match = {0};
    bool has_idiom = jit_match_registered_idiom(ctx, insns, count, is_self_loop, flags,
                                                start_pc, jit->host_caps, jit->is_smp,
                                                &idiom_match);

    /* Bitmask-driven top-K GPR slot selection (visits ONLY active candidates!) */
    uint32_t g_cand = jit->compile_gpr_mask;
    for (int s = 0; s < JIT_NUM_GPR_SLOTS && g_cand != 0U; s++) {
        uint32_t m = g_cand;
        int best_g = -1;
        uint16_t best_sc = 0U;
        while (m != 0U) {
            int g = __builtin_ctz(m);
            m &= m - 1U;
            if (gpr_score[g] > best_sc) {
                best_sc = gpr_score[g];
                best_g = g;
            }
        }
        if (best_g < 0) break;
        g_cand &= ~(1U << best_g);
        jc.gpr_to_slot[best_g] = (int8_t)s;
        jc.slot_to_gpr[s] = (uint8_t)best_g;
        jc.slot_ever_written[s] = gpr_written[best_g];
        jc.num_gpr_slots++;
    }

    /* Bitmask-driven top-M Double-FP slot selection (skipped completely on integer TBs!) */
    uint32_t f_cand = jit->compile_fpr_d_mask;
    for (int s = 0; s < JIT_NUM_FPR_SLOTS && f_cand != 0U; s++) {
        uint32_t m = f_cand;
        int best_f = -1;
        uint16_t best_sc = 0U;
        while (m != 0U) {
            int f = __builtin_ctz(m);
            m &= m - 1U;
            if (fpr_d_score[f] > best_sc) {
                best_sc = fpr_d_score[f];
                best_f = f;
            }
        }
        if (best_f < 0) break;
        f_cand &= ~(1U << best_f);
        jc.fpr_to_slot[best_f] = (int8_t)s;
        jc.slot_to_fpr[s] = (uint8_t)best_f;
        jc.fpr_ever_written[s] = fpr_d_written[best_f];
        jc.num_fpr_slots++;
    }

    /* ========================================================================
     * TB Prologue & Pre-Header
     * ====================================================================== */
    /* Entry budget check: cmp r12, count; jl entry_budget_exit */
    emit_alu_r64_imm(&jc.b, ALU_EXT_CMP, X64_R12, (int32_t)count);
    jc.entry_budget_jl_off = emit_jcc_rel32_placeholder(&jc.b, X64_CC_L);
    /* Low-overhead unconditional async exit check (STOP/PAUSE/IRQ/RFENCE/SMC on both 1-hart and SMP) */
    emit_cmp_m32_imm(&jc.b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, async_exit_flags), 0);
    jc.entry_async_jne_off = emit_jcc_rel32_placeholder(&jc.b, X64_CC_NE);

    if (has_idiom) {
        x64_emit_idiom_helper(&jc, &idiom_match, start_pc);
    }

    if (tb_uses_fp_flags) {
        /* Clear MXCSR sticky bits once in pre-header (ZERO times inside self-loop!) */
        emit_ldmxcsr(&jc.b, X64_RSP, 4);
    }

    jit_target_caps_t caps = x64_target_caps();
    jit_opt_plan_t *plan_ptr = &jit->scratch_plan;
    jit_run_opt_pipeline(insns, count, &caps, false, is_single_step,
                         front->tb_traits, front->load_clobber_mask,
                         front->tb_traits_valid, plan_ptr);
    const uint8_t *omit_ext = plan_ptr->has_omit_ext ? plan_ptr->omit_ext : k_jit_zero_u8;
    const uint8_t *state_arr = plan_ptr->has_state ? plan_ptr->state : k_jit_zero_u8;
    const jit_load_burst_t *burst_arr = plan_ptr->has_burst ? plan_ptr->burst : k_jit_zero_burst;

    if (jc.is_self_loop && jc.is_overcommit && !is_single_step &&
        count <= 10U && !tb_writes_fp) {
        /* Exact compiler theorem for pure memory-polling spin-wait loops (e.g. LA64/RV64
         * csd_lock_wait, qspinlock, smp_cond_load_relaxed where LA64 cpu_relax() is empty):
         * if all ops are inline, there are >=1 loads and 0 stores/AMOs/system writes, and
         * no GPR is both read-before-write and written ((rbw_mask & wr_mask) == 0), then
         * iteration k+1 cannot terminate unless another thread modifies memory! */
        uint32_t rbw_mask = 0U, wr_mask = 0U;
        bool has_ld = false, pure_poll = true;
        for (uint16_t pi = 0U; pi < count; pi++) {
            const jit_insn_t *pin = &insns[pi];
            if (pin->ikind != IKIND_INLINE) { pure_poll = false; break; }
            uint32_t pop = pin->opcode;
            if (pop == 0x23U || pop == 0x27U || pop == 0x2FU || pop == 0x73U || pop == 0x07U || pop == 0x57U) {
                pure_poll = false;
                break;
            }
            if (pop == 0x03U) has_ld = true;
            if (pin->rs1 != 0U && (wr_mask & (1U << pin->rs1)) == 0U) rbw_mask |= (1U << pin->rs1);
            if (pin->rs2 != 0U && (wr_mask & (1U << pin->rs2)) == 0U &&
                (pop == 0x33U || pop == 0x3BU || pop == 0x63U)) {
                rbw_mask |= (1U << pin->rs2);
            }
            if (pin->rd != 0U && pop != 0x63U) {
                wr_mask |= (1U << pin->rd);
            }
        }
        if (pure_poll && has_ld && (rbw_mask & wr_mask) == 0U) {
            jc.is_poll_spin_loop = true;
            uint8_t ple_win = (jit->ple_poll_window != 0U) ? jit->ple_poll_window : 16U;
            emit_mov_m8_imm8(&jc.b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, ple_spin_cnt), ple_win);
        }
    }

    if (jc.is_self_loop) {
        /* Pre-decrement r12 by count for iteration 0; back-edge becomes single `sub+jge`! */
        emit_alu_r64_imm(&jc.b, ALU_EXT_SUB, X64_R12, (int32_t)count);
        /* Pre-header: load all loop-live cached GPRs & FPRs ONCE before loop body */
        for (int s = 0; s < jc.num_gpr_slots; s++) {
            emit_mov_r64_m64(&jc.b, k_gpr_slot_regs[s], X64_RBX, rv_reg_off(jc.slot_to_gpr[s]));
            jc.slot_loaded[s] = true;
            jc.slot_dirty[s] = jc.slot_ever_written[s];
        }
        for (int s = 0; s < jc.num_fpr_slots; s++) {
            emit_movq_xmm_m64(&jc.b, k_fpr_slot_xmms[s], X64_RBX, rv_freg_off(jc.slot_to_fpr[s]));
            jc.fpr_loaded[s] = true;
            jc.fpr_dirty[s] = jc.fpr_ever_written[s];
        }
        if (tb_uses_fp_flags) {
            jc.fp_flags_so_far = true;
        }
        if (tb_writes_fp && !jc.fp_dirty_inline) {
            jc.fp_dirty_so_far = true;
        }
        /* Allocate up to 6 per-site SoftMMU (tag, addend) slots for non-burst
         * loop loads (1-hart & SMP: back-edge async_exit_flags check catches RFENCE!)
         * and 1-hart loop scalar stores. */
        if (!jc.mprv_active && !is_single_step) {
            uint8_t want_slots = 0U;
            for (uint16_t li = 0U; li < count && want_slots < X64_MAX_LOAD_CACHE_SLOTS; li++) {
                if (state_arr[li] == AEROVM_JIT_IR_DEAD_SKIP || burst_arr[li].len >= 2U || burst_arr[li].member != 0U) {
                    continue;
                }
                const jit_insn_t *lin = &insns[li];
                bool is_eligible_ld = (lin->ikind == IKIND_INLINE) &&
                    ((lin->opcode == 0x03U) ||
                     (lin->opcode == 0x07U && (lin->f3 == 2U || lin->f3 == 3U)));
                bool is_eligible_st = !jc.is_smp && (lin->ikind == IKIND_INLINE) &&
                    ((lin->opcode == 0x23U) ||
                     (lin->opcode == 0x27U && (lin->f3 == 2U || lin->f3 == 3U)));
                if (is_eligible_ld && lin->rs1 != 0U &&
                    ((plan_ptr->load_clobber_mask & (1U << lin->rs1)) == 0U)) {
                    want_slots++;
                } else if (is_eligible_st && lin->rs1 != 0U) {
                    want_slots++;
                }
            }
            int free_reg_idx = jc.num_gpr_slots;
            for (uint8_t s = 0U; s < want_slots; s++) {
                if (free_reg_idx + 1 < JIT_NUM_GPR_SLOTS) {
                    jc.cache_tag_reg[s] = (int8_t)k_gpr_slot_regs[free_reg_idx];
                    jc.cache_add_reg[s] = (int8_t)k_gpr_slot_regs[free_reg_idx + 1];
                    free_reg_idx += 2;
                } else {
                    jc.cache_tag_reg[s] = -1;
                    jc.cache_add_reg[s] = -1;
                }
            }
            jc.num_load_cache_slots = want_slots;
            jit_emit_load_cache_inval_all(&jc);
        }
    }

    /* Detect same-TB LR/LL .. [forward-exit-branch / pure-ALU / superop] .. SC pairs (atomic_op & cmpxchg)
     * for zero-global-state inline LOCK CMPXCHG fusion! */
    if (jc.is_smp && !is_single_step && !jc.mprv_active) {
        for (uint16_t li = 0U; li + 1U < count; li++) {
            const jit_insn_t *lr_in = &insns[li];
            if (state_arr[li] == AEROVM_JIT_IR_DEAD_SKIP ||
                state_arr[li] == AEROVM_JIT_IR_SUPEROP_HEAD ||
                lr_in->is_inlined_jal) continue;
            if (lr_in->ikind != IKIND_INLINE || lr_in->opcode != 0x2FU || (lr_in->f7 >> 2) != 0x02U) continue;
            uint32_t addr_reg = lr_in->rs1;
            if (lr_in->rd != 0U && lr_in->rd == addr_reg) continue;
            uint16_t lim = (uint16_t)((li + 10U < count) ? (li + 10U) : (count - 1U));
            int64_t min_br_target_off = INT64_MAX;
            for (uint16_t ki = (uint16_t)(li + 1U); ki <= lim; ki++) {
                if (state_arr[ki] == AEROVM_JIT_IR_DEAD_SKIP) continue;
                if (state_arr[ki] == AEROVM_JIT_IR_SUPEROP_HEAD) {
                    if (plan_ptr->sop[ki].dst != 0U && plan_ptr->sop[ki].dst == addr_reg) break;
                    continue;
                }
                const jit_insn_t *kin = &insns[ki];
                if (kin->ikind != IKIND_INLINE || kin->is_inlined_jal) break;
                if (kin->opcode == 0x2FU && (kin->f7 >> 2) == 0x03U) {
                    int64_t after_sc_off = (int64_t)kin->page_off + (int64_t)kin->len;
                    if (kin->f3 == lr_in->f3 && kin->rs1 == addr_reg &&
                        min_br_target_off >= after_sc_off) {
                        jc.fused_lr_sc[li] = 1U;
                        jc.fused_lr_sc[ki] = 2U;
                        li = ki;
                    }
                    break;
                }
                uint32_t mop = kin->opcode;
                if (mop == 0x63U && ki + 1U < count && jit_br_imm_in(kin) > 0) {
                    int64_t tgt_off = (int64_t)kin->page_off + jit_br_imm_in(kin);
                    if (tgt_off < min_br_target_off) min_br_target_off = tgt_off;
                    continue;
                }
                bool pure_alu = (mop == 0x13U || mop == 0x1BU || mop == 0x33U || mop == 0x3BU || mop == 0x37U);
                if (!pure_alu || (kin->rd != 0U && kin->rd == addr_reg)) {
                    break;
                }
            }
        }
    }

    jc.tb_body_off = jc.b.pos;
    uint8_t next_load_cache_slot = 0U;

    /* ========================================================================
     * PASS 2: Emit Optimized x86_64 Machine Code
     * ====================================================================== */
    for (uint16_t i = 0U; i < count; i++) {
        if (state_arr[i] == AEROVM_JIT_IR_DEAD_SKIP) continue;
        if (x64_emit_superop(&jc, i, plan_ptr)) continue;
        const jit_insn_t *in = &insns[i];
        uint32_t insn = in->insn;
        uint32_t op   = in->opcode;
        uint32_t rd   = in->rd;
        uint32_t f3   = in->f3;
        uint32_t rs1  = in->rs1;
        uint32_t rs2  = in->rs2;
        uint32_t f7   = in->f7;
        jit_buf_t *b  = &jc.b;

        if (in->ikind == IKIND_ILLEGAL) {
            jit_emit_full_exit_commit(&jc);
            if (jc.is_self_loop) {
                emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)count);
            }
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
            if (in->page_off != 0U) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
            }
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
            emit_mov_r64_imm64(b, X64_RAX, RV_CAUSE_ILLEGAL_INSN);
            emit_mov_r64_imm64(b, X64_RCX, (uint64_t)insn);
            emit_mov_r32_imm32(b, X64_RDX, (uint32_t)i);
            uint64_t fn_trap = 0ULL;
            int64_t (*p_trap)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_trap;
            memcpy(&fn_trap, &p_trap, sizeof(fn_trap));
            jit_emit_call_c_helper(&jc, fn_trap);
            emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX);
            emit_jmp_to(b, jit->exit_epilogue_off);
            continue;
        }

        if (in->ikind == IKIND_SYS_HELPER) {
            jit_emit_full_exit_commit(&jc);
            if (jc.is_self_loop) {
                emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)count);
            }
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
            if (in->page_off != 0U) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
            }
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);

            if (op == 0x57U || op == 0x07U || op == 0x27U) { /* RVV 1.0 vector instruction */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_vec = 0ULL;
                int64_t (*p_vec)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_vec;
                memcpy(&fn_vec, &p_vec, sizeof(fn_vec));
                jit_emit_call_c_helper(&jc, fn_vec);
            } else if (f3 == 0U && insn == 0x00000073U) { /* Non-delegated ECALL */
                emit_mov_r32_imm32(b, X64_RAX, (uint32_t)in->len);
                emit_mov_r32_imm32(b, X64_RCX, (uint32_t)i);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_ec = 0ULL;
                int64_t (*p_ec)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_ecall;
                memcpy(&fn_ec, &p_ec, sizeof(fn_ec));
                jit_emit_call_c_helper(&jc, fn_ec);
            } else if (f3 == 0U && insn == 0x00100073U) { /* EBREAK */
                emit_mov_r64_r64(b, X64_RCX, X64_RAX); /* tval = pc */
                emit_mov_r64_imm64(b, X64_RAX, RV_CAUSE_BREAKPOINT);
                emit_mov_r32_imm32(b, X64_RDX, (uint32_t)i);
                uint64_t fn_trap = 0ULL;
                int64_t (*p_trap)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_trap;
                memcpy(&fn_trap, &p_trap, sizeof(fn_trap));
                jit_emit_call_c_helper(&jc, fn_trap);
            } else if (f3 == 0U && insn == 0x10500073U) { /* WFI */
                emit_mov_r32_imm32(b, X64_RAX, (uint32_t)in->len);
                emit_mov_r32_imm32(b, X64_RCX, (uint32_t)i);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_wfi = 0ULL;
                int64_t (*p_wfi)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_wfi;
                memcpy(&fn_wfi, &p_wfi, sizeof(fn_wfi));
                jit_emit_call_c_helper(&jc, fn_wfi);
            } else if (op == 0x0FU && f3 == 2U) { /* Zicboz cbo.zero */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_cbo = 0ULL;
                int64_t (*p_cbo)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_cbo_zero;
                memcpy(&fn_cbo, &p_cbo, sizeof(fn_cbo));
                jit_emit_call_c_helper(&jc, fn_cbo);
            } else if (op == 0x0BU || op == 0x2BU || op == 0x5BU || op == 0x7BU) { /* Custom-0..3 */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_cust = 0ULL;
                int64_t (*p_cust)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_custom_insn;
                memcpy(&fn_cust, &p_cust, sizeof(fn_cust));
                jit_emit_call_c_helper(&jc, fn_cust);
            } else { /* Generic & trapping CSRs via execute_csr() with live counter/CLINT sync! */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_csr = 0ULL;
                int64_t (*p_csr)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_csr;
                memcpy(&fn_csr, &p_csr, sizeof(fn_csr));
                jit_emit_call_c_helper(&jc, fn_csr);
            }
            emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX);
            emit_jmp_to(b, jit->exit_epilogue_off);
            continue;
        }

        if (in->ikind == IKIND_VEC_MID) {
            jit_emit_vec_mid(&jc, in, i);
            continue;
        }

        if (in->ikind == IKIND_FP_MID) {
            jit_flush_const_pending(&jc);
            jit_inval_zf(&jc);
            for (int s = 0; s < jc.num_fpr_slots; s++) {
                if (jc.is_self_loop ? jc.fpr_ever_written[s] : jc.fpr_dirty[s]) {
                    emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(jc.slot_to_fpr[s]), k_fpr_slot_xmms[s]);
                    if (!jc.is_self_loop) {
                        jc.fpr_dirty[s] = false;
                    }
                }
            }
            emit_mov_r32_imm32(b, X64_RAX, insn);
            uint64_t fn_fp = 0ULL;
            int64_t (*p_fp)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
            memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
            jit_emit_call_c_helper(&jc, fn_fp);
            bool writes_gpr = (op == 0x53U && (f7 == 0x60U || f7 == 0x61U || f7 == 0x70U || f7 == 0x71U));
            if (writes_gpr) {
                if (rd != 0U) {
                    jc.const_kind[rd] = CONST_NONE;
                    jc.const_pending_mask &= ~(1U << rd);
                    int hs = jc.gpr_to_slot[rd];
                    if (hs >= 0) {
                        emit_mov_r64_m64(b, k_gpr_slot_regs[hs], X64_RBX, rv_reg_off(rd));
                        jc.slot_loaded[hs] = true;
                        if (!jc.is_self_loop) {
                            jc.slot_dirty[hs] = false;
                        }
                    }
                }
            } else {
                int fs = jc.fpr_to_slot[rd];
                if (fs >= 0) {
                    emit_movq_xmm_m64(b, k_fpr_slot_xmms[fs], X64_RBX, rv_freg_off(rd));
                    jc.fpr_loaded[fs] = true;
                    if (!jc.is_self_loop) {
                        jc.fpr_dirty[fs] = false;
                    }
                }
            }
            continue;
        }

        switch (op) {
            case 0x37U: { /* LUI */
                if (rd != 0U) {
                    uint64_t val = (uint64_t)(int64_t)(int32_t)(insn & 0xFFFFF000U);
                    jit_set_gpr_const(&jc, rd, val);
                }
                break;
            }

            case 0x17U: { /* AUIPC / LA64 PCALAU12I & PCADDI (100% VA-independent PC-relative!) */
                if (rd != 0U) {
                    int64_t imm_pc = JIT_UNLIKELY(in->jal_link_off == 8U)
                        ? (int64_t)(int32_t)insn
                        : (int64_t)(int32_t)(insn & 0xFFFFF000U);
                    int64_t page_adj = JIT_UNLIKELY(in->jal_link_off == 5U) ? 0LL : (int64_t)in->page_off;
                    jit_set_gpr_pcrel(&jc, rd, (int32_t)(imm_pc + page_adj));
                }
                break;
            }

            case 0x13U: { /* OP-IMM (64-bit) */
                if (rd == 0U) break;
                if (JIT_UNLIKELY(in->jal_link_off >= 3U)) {
                    uint32_t src_r = (in->jal_link_off == 3U) ? rd : rs1;
                    jit_ensure_not_pcrel(&jc, src_r);
                    if (in->jal_link_off == 3U) { /* LA64 LU32I.D */
                        uint64_t hi = (uint64_t)(uint32_t)((int32_t)insn >> 12) << 32;
                        if (jit_is_abs_const(&jc, rd)) {
                            jit_set_gpr_const(&jc, rd, (jc.const_val[rd] & 0xFFFFFFFFULL) | hi);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr32(&jc, X64_RAX, rd); /* zero-extends low 32 bits -> RAX */
                            if (hi != 0ULL) {
                                emit_mov_r64_imm64(b, X64_RCX, hi);
                                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            }
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else if (in->jal_link_off == 4U) { /* LA64 LU52I.D */
                        uint64_t hi = ((uint64_t)((insn >> 20) & 0xFFFU)) << 52;
                        if (jit_is_abs_const(&jc, rs1)) {
                            jit_set_gpr_const(&jc, rd, (jc.const_val[rs1] & 0x000FFFFFFFFFFFFFULL) | hi);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            emit_mov_r64_imm64(b, X64_RCX, 0x000FFFFFFFFFFFFFULL);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            if (hi != 0ULL) {
                                emit_mov_r64_imm64(b, X64_RCX, hi);
                                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            }
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else if (in->jal_link_off == 6U) { /* LA64 BSTRPICK.D / BSTRPICK.W(width<32) */
                        uint32_t imm12 = (insn >> 20) & 0xFFFU;
                        uint32_t msb = (imm12 >> 6) & 0x3FU;
                        uint32_t lsb = imm12 & 0x3FU;
                        uint32_t width = msb - lsb + 1U;
                        uint64_t fmask = (width >= 64U) ? UINT64_MAX : ((1ULL << width) - 1ULL);
                        if (jit_is_abs_const(&jc, rs1)) {
                            jit_set_gpr_const(&jc, rd, (jc.const_val[rs1] >> lsb) & fmask);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            if (lsb != 0U) emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, (uint8_t)lsb);
                            if (width < 32U) {
                                emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, (int32_t)(uint32_t)fmask);
                            } else if (width == 32U) {
                                emit_mov_r32_r32(b, X64_RAX, X64_RAX);
                            } else if (lsb + width < 64U) {
                                emit_mov_r64_imm64(b, X64_RCX, fmask);
                                emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            }
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else if (in->jal_link_off == 9U) { /* LA64 ADDU16I.D rd, rj, si16 */
                        int32_t simm32 = (int32_t)(insn & 0xFFFF0000U);
                        if (jit_is_abs_const(&jc, rs1)) {
                            jit_set_gpr_const(&jc, rd, jc.const_val[rs1] + (uint64_t)(int64_t)simm32);
                        } else {
                            jit_inval_zf(&jc);
                            int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                            int hd = jit_get_gpr_hreg_write(&jc, rd);
                            int dst = (hd >= 0) ? hd : X64_RAX;
                            if (h1 >= 0 && simm32 != 0) {
                                emit_lea_disp(b, dst, h1, simm32);
                            } else {
                                if (h1 >= 0) { if (dst != h1) emit_mov_r64_r64(b, dst, h1); }
                                else         emit_mov_r64_m64(b, dst, X64_RBX, rv_reg_off(rs1));
                                if (simm32 != 0) emit_alu_r64_imm(b, ALU_EXT_ADD, dst, simm32);
                            }
                            if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                        }
                    } else if (in->jal_link_off == 11U) { /* LA64 CPUCFG rd, rj */
                        if (jit_is_abs_const(&jc, rs1)) {
                            uint32_t idx = (uint32_t)jc.const_val[rs1];
                            uint64_t val = (idx < 0x14U) ? (uint64_t)ctx->la64.cpucfg[idx] : 0ULL;
                            jit_set_gpr_const(&jc, rd, val);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            emit_xor_r32_r32(b, X64_RCX, X64_RCX);
                            emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, 0x14);
                            uint32_t jae_oor = emit_jcc_rel32_placeholder(b, X64_CC_AE);
                            emit_mov_r32_sib(b, X64_RCX, X64_RBX, X64_RAX, 2,
                                             (int32_t)offsetof(aerovm_cpu_t, la64.cpucfg));
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, jae_oor, b->pos);
                            }
                            jit_store_gpr64(&jc, rd, X64_RCX);
                        }
                    } else { /* jal_link_off == 10U: LA64 REVB.4H (0) / REVB.2W (1) / REVH.2W (2) / REVH.D (3) */
                        uint32_t kind = (insn >> 20) & 3U;
                        if (jit_is_abs_const(&jc, rs1)) {
                            uint64_t vj = jc.const_val[rs1];
                            uint64_t res;
                            if (kind == 0U) {
                                res = ((vj & 0x00FF00FF00FF00FFULL) << 8) | ((vj & 0xFF00FF00FF00FF00ULL) >> 8);
                            } else if (kind == 1U) {
                                res = ((uint64_t)__builtin_bswap32((uint32_t)vj)) |
                                      ((uint64_t)__builtin_bswap32((uint32_t)(vj >> 32)) << 32);
                            } else if (kind == 2U) {
                                res = ((vj & 0x0000FFFF0000FFFFULL) << 16) | ((vj & 0xFFFF0000FFFF0000ULL) >> 16);
                            } else {
                                res = ((vj & 0xFFFFULL) << 48) | (((vj >> 16) & 0xFFFFULL) << 32) |
                                      (((vj >> 32) & 0xFFFFULL) << 16) | ((vj >> 48) & 0xFFFFULL);
                            }
                            jit_set_gpr_const(&jc, rd, res);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            if (kind == 1U) { /* REVB.2W: bswap64 + ror64 32 */
                                emit_bswap_r64(b, X64_RAX);
                                emit_shift_r64_imm(b, SH_EXT_ROR, X64_RAX, 32U);
                            } else if (kind == 2U) { /* REVH.2W */
                                emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                                emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 16U);
                                emit_mov_r64_imm64(b, X64_RDX, 0x0000FFFF0000FFFFULL);
                                emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                                emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
                                emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, 16U);
                                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            } else { /* REVB.4H (kind == 0) or REVH.D (kind == 3: bswap64 + REVB.4H) */
                                if (kind == 3U) emit_bswap_r64(b, X64_RAX);
                                emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                                emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
                                emit_mov_r64_imm64(b, X64_RDX, 0x00FF00FF00FF00FFULL);
                                emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                                emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
                                emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, 8U);
                                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            }
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    }
                    break;
                }
                int32_t imm = JIT_UNLIKELY(in->jal_link_off != 0U)
                                  ? (int32_t)((insn >> 20) & 0xFFFU)
                                  : jit_imm_i(insn);

                /* VA-independent AUIPC + ADDI (and LA64 PCALAU12I + ORI ui12!) folding! */
                if (jit_is_pcrel(&jc, rs1) &&
                    (f3 == 0U || (f3 == 6U && imm >= 0 && imm <= 0xFFF &&
                                  ((uint32_t)jc.const_val[rs1] & 0xFFFU) == 0U))) {
                    int64_t total = (int64_t)(int32_t)jc.const_val[rs1] + (int64_t)imm;
                    if (fit_i32((uint64_t)total)) {
                        jit_set_gpr_pcrel(&jc, rd, (int32_t)total);
                        break;
                    }
                }
                jit_ensure_not_pcrel(&jc, rs1);

                /* Zbb / Zbs OP-IMM instructions */
                if ((f3 == 1U && (insn >> 26) != 0x00U) ||
                    (f3 == 5U && (insn >> 26) != 0x00U && (insn >> 26) != 0x10U)) {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    uint8_t shamt = (uint8_t)(imm12 & 0x3FU);
                    if (jit_is_abs_const(&jc, rs1)) {
                        uint64_t a = jc.const_val[rs1];
                        uint64_t res;
                        if (f3 == 1U) {
                            if (top6 == 0x0AU)      res = a | (1ULL << shamt);
                            else if (top6 == 0x12U) res = a & ~(1ULL << shamt);
                            else if (top6 == 0x1AU) res = a ^ (1ULL << shamt);
                            else if (imm12 == 0x600U) res = jit_clz64(a);
                            else if (imm12 == 0x601U) res = jit_ctz64(a);
                            else if (imm12 == 0x602U) res = jit_cpop64(a);
                            else if (imm12 == 0x604U) res = (uint64_t)(int64_t)(int8_t)a;
                            else                      res = (uint64_t)(int64_t)(int16_t)a;
                        } else {
                            if (top6 == 0x18U)        res = jit_ror64(a, shamt);
                            else if (top6 == 0x12U)   res = (a >> shamt) & 1ULL;
                            else if (imm12 == 0x287U) res = jit_orc_b(a);
                            else                      res = __builtin_bswap64(a);
                        }
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    if (f3 == 1U) {
                        if (top6 == 0x0AU)        emit_bt_r64_imm8(b, 5, X64_RAX, shamt); /* BSETI */
                        else if (top6 == 0x12U)   emit_bt_r64_imm8(b, 6, X64_RAX, shamt); /* BCLRI */
                        else if (top6 == 0x1AU)   emit_bt_r64_imm8(b, 7, X64_RAX, shamt); /* BINVI */
                        else if (imm12 == 0x600U) jit_emit_clz64(jit, b);                 /* CLZ */
                        else if (imm12 == 0x601U) jit_emit_ctz64(jit, b);                 /* CTZ */
                        else if (imm12 == 0x602U) jit_emit_cpop64(jit, b);                /* CPOP */
                        else if (imm12 == 0x604U) emit_movsx_r64_r8(b, X64_RAX, X64_RAX); /* SEXT.B */
                        else                      emit_movsx_r64_r16(b, X64_RAX, X64_RAX);/* SEXT.H */
                    } else {
                        if (top6 == 0x18U) { /* RORI */
                            if (shamt != 0U) emit_shift_r64_imm(b, SH_EXT_ROR, X64_RAX, shamt);
                        } else if (top6 == 0x12U) { /* BEXTI */
                            emit_bt_r64_imm8(b, 4, X64_RAX, shamt);
                            emit_setcc_r8(b, 0x92U, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        } else if (imm12 == 0x287U) { /* ORC.B */
                            jit_emit_orc_b(b);
                        } else { /* REV8 */
                            emit_bswap_r64(b, X64_RAX);
                        }
                    }
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Scaled-Index Address Fusion: SLLI tmp, idx, 1/2/3 + ADD dst, base, tmp -> LEA! */
                if (f3 == 1U && (insn >> 26) == 0x00U && i + 1U < count &&
                    !jit_opt_insn_has_superop(plan_ptr, i) &&
                    !jit_opt_insn_has_superop(plan_ptr, (unsigned)i + 1U)) {
                    uint8_t shamt = (uint8_t)((insn >> 20) & 0x3FU);
                    const jit_insn_t *nxt = &insns[i + 1U];
                    if (shamt >= 1U && shamt <= 3U && !jit_is_abs_const(&jc, rs1) &&
                        nxt->opcode == 0x33U && nxt->f3 == 0U && nxt->f7 == 0x00U && nxt->rd != 0U) {
                        uint32_t base_g = 0U;
                        if (nxt->rs2 == rd && nxt->rs1 != 0U) base_g = nxt->rs1;
                        else if (nxt->rs1 == rd && nxt->rs2 != 0U) base_g = nxt->rs2;
                        if (base_g != 0U && base_g != rd &&
                            (nxt->rd == rd || jit_ir_reg_dead_after(insns, plan_ptr, count, (unsigned)i + 2U, rd))) {
                            int h_idx = jit_get_gpr_hreg_read(&jc, rs1);
                            if (h_idx < 0) { jit_load_gpr64(&jc, X64_RAX, rs1); h_idx = X64_RAX; }
                            int h_base = (jc.const_kind[base_g] != CONST_NONE) ? -1 : jit_get_gpr_hreg_read(&jc, base_g);
                            if (h_base < 0) { jit_load_gpr64(&jc, X64_RCX, base_g); h_base = X64_RCX; }
                            int h_dst = jit_get_gpr_hreg_write(&jc, nxt->rd);
                            int dst_r = (h_dst >= 0) ? h_dst : X64_RDX;
                            emit_lea_sib(b, dst_r, h_base, h_idx, (int)shamt, 0);
                            if (h_dst < 0) {
                                emit_mov_m64_r64(b, X64_RBX, rv_reg_off(nxt->rd), dst_r);
                            }
                            if (nxt->rd != rd) {
                                jc.const_kind[rd] = CONST_NONE;
                                jc.const_pending_mask &= ~(1U << rd);
                            }
                            if (jc.zf_reg == (int)rd || jc.zf_reg == (int)nxt->rd) jit_inval_zf(&jc);
                            i++; /* consumed nxt! */
                            break;
                        }
                    }
                }

                /* Compile-time constant folding when rs1 is known absolute constant */
                if (jit_is_abs_const(&jc, rs1)) {
                    uint64_t a = jc.const_val[rs1];
                    uint64_t im = (uint64_t)(int64_t)imm;
                    uint64_t res;
                    if (f3 == 0U)      res = a + im;
                    else if (f3 == 2U) res = ((int64_t)a < (int64_t)im) ? 1ULL : 0ULL;
                    else if (f3 == 3U) res = (a < im) ? 1ULL : 0ULL;
                    else if (f3 == 4U) res = a ^ im;
                    else if (f3 == 6U) res = a | im;
                    else if (f3 == 7U) res = a & im;
                    else if (f3 == 1U) res = a << ((insn >> 20) & 0x3FU);
                    else {
                        uint32_t sh = (insn >> 20) & 0x3FU;
                        res = ((insn >> 26) == 0x00U) ? (a >> sh) : (uint64_t)((int64_t)a >> sh);
                    }
                    jit_set_gpr_const(&jc, rd, res);
                    break;
                }

                if (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U) {
                    int ext = (f3 == 0U) ? ALU_EXT_ADD :
                              (f3 == 4U) ? ALU_EXT_XOR :
                              (f3 == 6U) ? ALU_EXT_OR  : ALU_EXT_AND;
                    int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);

                    if (f3 == 0U && imm != 0 && h1 >= 0 && hd >= 0 && hd != h1 &&
                        !next_insn_is_bz_on_reg(insns, count, i, rd)) {
                        /* Non-destructive 3-op ADDI via LEA (1 insn, doesn't clobber flags) */
                        emit_lea_disp(b, hd, h1, imm);
                        if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    } else if (hd >= 0) {
                        if (h1 >= 0) {
                            emit_mov_r64_r64(b, hd, h1);
                        } else {
                            emit_mov_r64_m64(b, hd, X64_RBX, rv_reg_off(rs1));
                        }
                        if (f3 == 7U || imm != 0) {
                            emit_alu_r64_imm(b, ext, hd, imm);
                            jc.zf_reg = (int)rd;
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                    } else if (rd == rs1 && h1 < 0) {
                        if (f3 == 7U || imm != 0) {
                            emit_alu_m64_imm(b, ext, X64_RBX, rv_reg_off(rd), imm);
                            jc.zf_reg = (int)rd;
                        }
                    } else {
                        if (h1 >= 0) emit_mov_r64_r64(b, X64_RAX, h1);
                        else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                        if (f3 == 7U || imm != 0) {
                            emit_alu_r64_imm(b, ext, X64_RAX, imm);
                            jc.zf_reg = (int)rd;
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                } else if (f3 == 2U || f3 == 3U) { /* SLTI / SLTIU */
                    int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                    if (h1 >= 0) {
                        emit_alu_r64_imm(b, ALU_EXT_CMP, h1, imm);
                    } else {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                        emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, imm);
                    }
                    jit_inval_zf(&jc);
                    emit_setcc_r8(b, (f3 == 2U) ? 0x9CU : 0x92U, X64_RAX);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    if (hd >= 0) {
                        emit_movzx_r32_r8(b, hd, X64_RAX);
                    } else {
                        emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                } else { /* SLLI / SRLI / SRAI */
                    uint8_t shamt = (uint8_t)((insn >> 20) & 0x3FU);
                    int ext = (f3 == 1U) ? SH_EXT_SHL :
                              ((insn >> 26) == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                    int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    if (f3 == 1U && shamt == 1U && h1 >= 0 && hd >= 0 && hd != h1) {
                        /* SLLI dst, src, 1 -> single LEA dst, [src + src]! */
                        emit_lea_sib(b, hd, h1, h1, 0, 0);
                        if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    } else if (hd >= 0) {
                        if (h1 >= 0) emit_mov_r64_r64(b, hd, h1);
                        else         emit_mov_r64_m64(b, hd, X64_RBX, rv_reg_off(rs1));
                        if (shamt != 0U) {
                            emit_shift_r64_imm(b, ext, hd, shamt);
                            jit_inval_zf(&jc);
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                    } else if (rd == rs1 && h1 < 0) {
                        if (shamt != 0U) {
                            emit_shift_m64_imm(b, ext, X64_RBX, rv_reg_off(rd), shamt);
                            jit_inval_zf(&jc);
                        }
                    } else {
                        if (h1 >= 0) emit_mov_r64_r64(b, X64_RAX, h1);
                        else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                        if (shamt != 0U) {
                            emit_shift_r64_imm(b, ext, X64_RAX, shamt);
                            jit_inval_zf(&jc);
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                }
                break;
            }

            case 0x1BU: { /* OP-IMM-32 (ADDIW, SLLIW, SRLIW, SRAIW + Zba SLLI.UW + Zbb CLZW/CTZW/CPOPW/RORIW) */
                if (rd == 0U) break;
                jit_ensure_not_pcrel(&jc, rs1);
                {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    if (f3 == 1U && top6 == 0x02U) { /* SLLI.UW (Zba: full 64-bit) */
                        uint8_t shamt = (uint8_t)(imm12 & 0x3FU);
                        if (jit_is_abs_const(&jc, rs1)) {
                            jit_set_gpr_const(&jc, rd, ((uint64_t)(uint32_t)jc.const_val[rs1]) << shamt);
                            break;
                        }
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        if (shamt != 0U) {
                            emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, shamt);
                            jit_inval_zf(&jc);
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (f3 == 1U && (imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U)) {
                        if (jit_is_abs_const(&jc, rs1)) {
                            uint32_t a = (uint32_t)jc.const_val[rs1];
                            uint32_t res = (imm12 == 0x600U) ? jit_clz32(a) :
                                           (imm12 == 0x601U) ? jit_ctz32(a) : jit_cpop32(a);
                            jit_set_gpr_const(&jc, rd, (uint64_t)res);
                            break;
                        }
                        jit_inval_zf(&jc);
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        if (imm12 == 0x600U)      jit_emit_clz32(jit, b);
                        else if (imm12 == 0x601U) jit_emit_ctz32(jit, b);
                        else                      jit_emit_cpop32(jit, b);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (f3 == 5U && f7 == 0x30U) { /* RORIW (Zbb) */
                        uint8_t shamt = (uint8_t)(rs2 & 0x1FU);
                        if (jit_is_abs_const(&jc, rs1)) {
                            uint32_t res = jit_ror32((uint32_t)jc.const_val[rs1], shamt);
                            jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                            break;
                        }
                        jit_inval_zf(&jc);
                        int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int work = (hd >= 0) ? hd : X64_RAX;
                        if (shamt == 0U) {
                            if (!omit_ext[i]) {
                                if (h1 >= 0) emit_movsxd_r64_r32(b, work, h1);
                                else         emit_movsxd_r64_m32(b, work, X64_RBX, rv_reg_off(rs1));
                            } else if (h1 >= 0) {
                                if (work != h1) emit_mov_r32_r32(b, work, h1);
                            } else {
                                emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                            }
                        } else {
                            if (h1 >= 0) {
                                if (work != h1) emit_mov_r32_r32(b, work, h1);
                            } else {
                                emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                            }
                            emit_shift_r32_imm(b, SH_EXT_ROR, work, shamt);
                            if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                        }
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                        break;
                    }
                }
                if (jit_is_abs_const(&jc, rs1)) {
                    uint32_t a = (uint32_t)jc.const_val[rs1];
                    uint32_t res;
                    if (f3 == 0U)      res = a + (uint32_t)jit_imm_i(insn);
                    else if (f3 == 1U) res = a << (rs2 & 0x1FU);
                    else               res = (f7 == 0x00U) ? (a >> (rs2 & 0x1FU))
                                                           : (uint32_t)((int32_t)a >> (rs2 & 0x1FU));
                    jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                    break;
                }
                jit_inval_zf(&jc);
                int32_t imm32 = (f3 == 0U) ? jit_imm_i(insn) : 0;
                uint8_t shamt = (uint8_t)(rs2 & 0x1FU);
                bool is_nop32 = (f3 == 0U) ? (imm32 == 0) : (shamt == 0U);
                int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                int hd = jit_get_gpr_hreg_write(&jc, rd);
                int work = (hd >= 0) ? hd : X64_RAX;
                if (is_nop32) {
                    /* SEXT.W (addiw rd, rs1, 0 / slliw rd, rs1, 0): 1-insn in-place! */
                    if (!omit_ext[i]) {
                        if (h1 >= 0) emit_movsxd_r64_r32(b, work, h1);
                        else         emit_movsxd_r64_m32(b, work, X64_RBX, rv_reg_off(rs1));
                    } else if (h1 >= 0) {
                        if (work != h1) emit_mov_r32_r32(b, work, h1);
                    } else {
                        emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                    }
                } else {
                    if (h1 >= 0) {
                        if (work != h1) emit_mov_r32_r32(b, work, h1);
                    } else {
                        emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                    }
                    if (f3 == 0U) {
                        emit_alu_r32_imm(b, ALU_EXT_ADD, work, imm32);
                    } else {
                        int ext = (f3 == 1U) ? SH_EXT_SHL : (f7 == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                        emit_shift_r32_imm(b, ext, work, shamt);
                    }
                    if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                }
                if (hd < 0) {
                    emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                }
                break;
            }

            case 0x33U: { /* OP (64-bit R-type + RV64M + LA64 32x32->64 / ALSL4 / NOR) */
                if (rd == 0U) break;
                jit_ensure_not_pcrel(&jc, rs1);
                jit_ensure_not_pcrel(&jc, rs2);
                if (JIT_UNLIKELY(f7 == 0x02U || f7 == 0x03U)) {
                    jit_inval_zf(&jc);
                    if (f7 == 0x03U && f3 == 1U) { /* LA64 BYTEPICK.D rd, rj(rs1), rk(rs2), sh */
                        uint8_t sh = (uint8_t)(in->jal_link_off & 63U);
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        jit_load_gpr64(&jc, X64_RCX, rs2);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, sh);
                        emit_shift_r64_imm(b, SH_EXT_SHL, X64_RCX, (uint8_t)(64U - sh));
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (f7 == 0x03U) { /* LA64 BSTRINS.D rd(rs1), rj(rs2), msbd, lsbd */
                        uint32_t msb = (in->jal_link_off >> 6) & 0x3FU;
                        uint32_t lsb = in->jal_link_off & 0x3FU;
                        uint32_t width = msb - lsb + 1U;
                        uint64_t fmask = (width >= 64U) ? UINT64_MAX : ((1ULL << width) - 1ULL);
                        uint64_t smask = fmask << lsb;
                        if (width >= 64U) {
                            jit_load_gpr64(&jc, X64_RAX, rs2);
                        } else {
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            jit_load_gpr64(&jc, X64_RCX, rs2);
                            if (lsb != 0U) emit_shift_r64_imm(b, SH_EXT_SHL, X64_RCX, (uint8_t)lsb);
                            emit_mov_r64_imm64(b, X64_RDX, smask);
                            emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                            emit_not_r64(b, X64_RDX);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (f3 == 0U) { /* LA64 MULW.D.W */
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_movsxd_r64_r32(b, X64_RCX, X64_RCX);
                        emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 1U) { /* LA64 MULW.D.WU */
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 2U) { /* LA64 ALSL.D sa2=3: (rs1 << 4) + rs2 */
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, 4U);
                        jit_load_gpr64(&jc, X64_RCX, rs2);
                        emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 3U) { /* LA64 NOR: ~(rs1 | rs2) */
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        jit_load_gpr64(&jc, X64_RCX, rs2);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        emit_not_r64(b, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else { /* f3 = 4..7: LA64 ALSL.WU (sh = f3 - 3, zero-extended 32->64) */
                        uint8_t sh = (uint8_t)(f3 - 3U);
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, sh);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_alu_r32_r32(b, 0x03U, X64_RAX, X64_RCX); /* 32-bit ADD auto-zero-extends EAX -> RAX! */
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }
                if (f7 == 0x01U) {
                    /* RV64M */
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2) && f3 == 0U) {
                        jit_set_gpr_const(&jc, rd, jc.const_val[rs1] * jc.const_val[rs2]);
                        break;
                    }
                    jit_inval_zf(&jc);
                    switch (f3) {
                        case 0U: { /* MUL */
                            int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                            int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                            if (h1 >= 0 && h2 >= 0) {
                                int hd = jit_get_gpr_hreg_write(&jc, rd);
                                if (hd >= 0 && hd != h2) {
                                    emit_mov_r64_r64(b, hd, h1);
                                    emit_imul_r64_r64(b, hd, h2);
                                } else {
                                    emit_mov_r64_r64(b, X64_RAX, h1);
                                    emit_imul_r64_r64(b, X64_RAX, h2);
                                    if (hd >= 0) emit_mov_r64_r64(b, hd, X64_RAX);
                                    else         emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                                }
                            } else {
                                jit_load_gpr64(&jc, X64_RAX, rs1);
                                if (h2 >= 0) {
                                    emit_imul_r64_r64(b, X64_RAX, h2);
                                } else if (!jit_is_abs_const(&jc, rs2)) {
                                    emit_imul_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs2));
                                } else {
                                    jit_load_gpr64(&jc, X64_RCX, rs2);
                                    emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                                }
                                jit_store_gpr64(&jc, rd, X64_RAX);
                            }
                            break;
                        }
                        case 1U: /* MULH */
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            jit_load_gpr64(&jc, X64_RCX, rs2);
                            emit_imul1_r64(b, X64_RCX);
                            jit_store_gpr64(&jc, rd, X64_RDX);
                            break;
                        case 2U: /* MULHSU */
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            jit_load_gpr64(&jc, X64_RCX, rs2);
                            emit_mov_r64_r64(b, X64_R8, X64_RAX);
                            emit_mul_r64(b, X64_RCX);
                            emit_shift_r64_imm(b, SH_EXT_SAR, X64_R8, 63U);
                            emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX);
                            emit_alu_r64_r64(b, 0x2BU, X64_RDX, X64_R8);
                            jit_store_gpr64(&jc, rd, X64_RDX);
                            break;
                        case 3U: /* MULHU */
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            jit_load_gpr64(&jc, X64_RCX, rs2);
                            emit_mul_r64(b, X64_RCX);
                            jit_store_gpr64(&jc, rd, X64_RDX);
                            break;
                        case 4U: jit_emit_divrem64(&jc, rd, rs1, rs2, true,  false); break;
                        case 5U: jit_emit_divrem64(&jc, rd, rs1, rs2, false, false); break;
                        case 6U: jit_emit_divrem64(&jc, rd, rs1, rs2, true,  true);  break;
                        default: jit_emit_divrem64(&jc, rd, rs1, rs2, false, true);  break;
                    }
                    break;
                }

                /* Zba: SH1ADD / SH2ADD / SH3ADD -> single x86 LEA! */
                if (f7 == 0x10U) {
                    int scale = (int)(f3 >> 1);
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        jit_set_gpr_const(&jc, rd, (jc.const_val[rs1] << scale) + jc.const_val[rs2]);
                        break;
                    }
                    int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    if (h1 < 0) { jit_load_gpr64(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                    if (h2 < 0) { jit_load_gpr64(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    int dst = (hd >= 0) ? hd : X64_RDX;
                    emit_lea_sib(b, dst, h2, h1, scale, 0);
                    if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                    if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    break;
                }

                /* Zbb: MIN / MINU / MAX / MAXU */
                if (f7 == 0x05U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t a = jc.const_val[rs1];
                        uint64_t v = jc.const_val[rs2];
                        uint64_t res;
                        if (f3 == 4U)      res = ((int64_t)a < (int64_t)v) ? a : v;
                        else if (f3 == 5U) res = (a < v) ? a : v;
                        else if (f3 == 6U) res = ((int64_t)a > (int64_t)v) ? a : v;
                        else               res = (a > v) ? a : v;
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr64(&jc, X64_RCX, rs2);
                    emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_RCX);
                    uint8_t cc = (f3 == 4U) ? X64_CC_G :
                                 (f3 == 5U) ? X64_CC_A :
                                 (f3 == 6U) ? X64_CC_L : X64_CC_B;
                    emit_cmovcc_r64_r64(b, cc, X64_RAX, X64_RCX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Zbb: XNOR / ORN / ANDN */
                if (f7 == 0x20U && (f3 == 4U || f3 == 6U || f3 == 7U)) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t a = jc.const_val[rs1];
                        uint64_t v = jc.const_val[rs2];
                        uint64_t res = (f3 == 4U) ? ~(a ^ v) :
                                       (f3 == 6U) ? (a | ~v) : (a & ~v);
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    if (f3 == 7U && jit->has_tzcnt) {
                        int h2 = (rs2 != 0U && jc.const_kind[rs2] == CONST_NONE)
                            ? jit_get_gpr_hreg_read(&jc, rs2) : -1;
                        int h1 = (rs1 != 0U && jc.const_kind[rs1] == CONST_NONE)
                            ? jit_get_gpr_hreg_read(&jc, rs1) : -1;
                        if (h2 < 0) { jit_load_gpr64(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                        if (h1 < 0) { jit_load_gpr64(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int dst = (hd >= 0) ? hd : X64_RAX;
                        emit_bmi1_andn(b, true, dst, h2, h1);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                        break;
                    }
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr64(&jc, X64_RCX, rs2);
                    if (f3 == 4U) {
                        emit_alu_r64_r64(b, 0x33U, X64_RAX, X64_RCX);
                        emit_not_r64(b, X64_RAX);
                    } else {
                        emit_not_r64(b, X64_RCX);
                        emit_alu_r64_r64(b, (f3 == 6U) ? 0x0BU : 0x23U, X64_RAX, X64_RCX);
                    }
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Zbb: ROL / ROR */
                if (f7 == 0x30U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t res = (f3 == 1U)
                            ? jit_rol64(jc.const_val[rs1], (uint32_t)jc.const_val[rs2])
                            : jit_ror64(jc.const_val[rs1], (uint32_t)jc.const_val[rs2]);
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr32(&jc, X64_RCX, rs2);
                    emit_shift_r64_cl(b, (f3 == 1U) ? SH_EXT_ROL : SH_EXT_ROR, X64_RAX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Zicond: CZERO.EQZ (f3=5) / CZERO.NEZ (f3=7) */
                if (f7 == 0x07U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t a = jc.const_val[rs1];
                        uint64_t c = jc.const_val[rs2];
                        uint64_t res = (f3 == 5U) ? ((c == 0ULL) ? 0ULL : a)
                                                  : ((c != 0ULL) ? 0ULL : a);
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    if (rs1 == 0U || (f3 == 5U && rs2 == 0U)) {
                        jit_set_gpr_const(&jc, rd, 0ULL);
                        break;
                    }
                    if (f3 == 7U && rs2 == 0U) {
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr64(&jc, X64_RCX, rs2);
                    emit_xor_r32_r32(b, X64_RDX, X64_RDX);
                    emit_test_r64_r64(b, X64_RCX, X64_RCX);
                    emit_cmovcc_r64_r64(b, (f3 == 5U) ? X64_CC_E : X64_CC_NE, X64_RAX, X64_RDX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Zbs: BSET / BCLR / BINV / BEXT */
                if (f7 == 0x14U || f7 == 0x24U || f7 == 0x34U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t a = jc.const_val[rs1];
                        uint32_t bit = (uint32_t)(jc.const_val[rs2] & 0x3FU);
                        uint64_t res;
                        if (f3 == 5U)           res = (a >> bit) & 1ULL;
                        else if (f7 == 0x14U)   res = a | (1ULL << bit);
                        else if (f7 == 0x24U)   res = a & ~(1ULL << bit);
                        else                    res = a ^ (1ULL << bit);
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr64(&jc, X64_RCX, rs2);
                    if (f3 == 5U) { /* BEXT */
                        emit_bt_r64_r64(b, 0xA3U, X64_RAX, X64_RCX);
                        emit_setcc_r8(b, 0x92U, X64_RAX);
                        emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                    } else {
                        uint8_t op2 = (f7 == 0x14U) ? 0xABU : (f7 == 0x24U ? 0xB3U : 0xBBU);
                        emit_bt_r64_r64(b, op2, X64_RAX, X64_RCX);
                    }
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Both operands constant -> fold! */
                if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                    uint64_t a = jc.const_val[rs1];
                    uint64_t v = jc.const_val[rs2];
                    uint64_t res;
                    switch (f3) {
                        case 0U: res = (f7 == 0x00U) ? (a + v) : (a - v); break;
                        case 1U: res = a << (v & 0x3FU); break;
                        case 2U: res = ((int64_t)a < (int64_t)v) ? 1ULL : 0ULL; break;
                        case 3U: res = (a < v) ? 1ULL : 0ULL; break;
                        case 4U: res = a ^ v; break;
                        case 5U: res = (f7 == 0x00U) ? (a >> (v & 0x3FU))
                                                     : (uint64_t)((int64_t)a >> (v & 0x3FU)); break;
                        case 6U: res = a | v; break;
                        default: res = a & v; break;
                    }
                    jit_set_gpr_const(&jc, rd, res);
                    break;
                }

                if (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U) {
                    uint8_t op_rm = (f3 == 0U) ? ((f7 == 0x00U) ? 0x03U : 0x2BU) :
                                    (f3 == 4U) ? 0x33U :
                                    (f3 == 6U) ? 0x0BU : 0x23U;
                    int alu_ext = (f3 == 0U) ? ((f7 == 0x00U) ? ALU_EXT_ADD : ALU_EXT_SUB) :
                                  (f3 == 4U) ? ALU_EXT_XOR :
                                  (f3 == 6U) ? ALU_EXT_OR : ALU_EXT_AND;

                    /* Constant RHS folded as imm32 */
                    if (jit_is_abs_const(&jc, rs2) && fit_i32(jc.const_val[rs2])) {
                        int32_t imm = (int32_t)(int64_t)jc.const_val[rs2];
                        int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        if (hd >= 0) {
                            if (h1 >= 0) emit_mov_r64_r64(b, hd, h1);
                            else         emit_mov_r64_m64(b, hd, X64_RBX, rv_reg_off(rs1));
                            if (f3 == 7U || imm != 0) {
                                emit_alu_r64_imm(b, alu_ext, hd, imm);
                                jc.zf_reg = (int)rd;
                            } else if (jc.zf_reg == (int)rd) {
                                jit_inval_zf(&jc);
                            }
                        } else {
                            if (h1 >= 0) emit_mov_r64_r64(b, X64_RAX, h1);
                            else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            if (f3 == 7U || imm != 0) {
                                emit_alu_r64_imm(b, alu_ext, X64_RAX, imm);
                                jc.zf_reg = (int)rd;
                            } else if (jc.zf_reg == (int)rd) {
                                jit_inval_zf(&jc);
                            }
                            emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                        }
                        break;
                    }

                    /* Register-to-register fast path!
                     * Snapshot rs1/rs2 constant state BEFORE jit_get_gpr_hreg_write(rd)
                     * so rd == rs1 and rd == rs2 never observe cleared is_const[].
                     */
                    bool rs1_const = jit_is_abs_const(&jc, rs1);
                    uint64_t rs1_cval = jc.const_val[rs1];
                    bool rs2_const = jit_is_abs_const(&jc, rs2);
                    uint64_t rs2_cval = jc.const_val[rs2];
                    int h1 = rs1_const ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = rs2_const ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    int hd_slot = jc.gpr_to_slot[rd];

                    /* Non-destructive 3-op ADD via LEA when dst != src1 && dst != src2 */
                    if (f3 == 0U && f7 == 0x00U && h1 >= 0 && h2 >= 0 && hd_slot >= 0 &&
                        rd != rs1 && rd != rs2 && !next_insn_is_bz_on_reg(insns, count, i, rd)) {
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        emit_lea_sib(b, hd, h1, h2, 0, 0);
                        break;
                    }

                    /* In-place in pinned destination register (safe whenever rd != rs2, or commutative & rd == rs2!) */
                    if (hd_slot >= 0 && (rd != rs2 || (f3 != 0U || f7 == 0x00U))) {
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        if (rd == rs2 && rd != rs1) {
                            /* Commutative op with rd == rs2: dst = dst op rs1 */
                            if (rs2_const) {
                                emit_mov_r64_imm64(b, hd, rs2_cval);
                            }
                            if (h1 >= 0) {
                                emit_alu_r64_r64(b, op_rm, hd, h1);
                            } else if (!rs1_const) {
                                emit_alu_r64_m64(b, op_rm, hd, X64_RBX, rv_reg_off(rs1));
                            } else {
                                emit_mov_r64_imm64(b, X64_RAX, rs1_cval);
                                emit_alu_r64_r64(b, op_rm, hd, X64_RAX);
                            }
                        } else {
                            if (h1 >= 0) emit_mov_r64_r64(b, hd, h1);
                            else if (rs1_const) emit_mov_r64_imm64(b, hd, rs1_cval);
                            else emit_mov_r64_m64(b, hd, X64_RBX, rv_reg_off(rs1));

                            if (h2 >= 0) {
                                emit_alu_r64_r64(b, op_rm, hd, h2);
                            } else if (!rs2_const) {
                                emit_alu_r64_m64(b, op_rm, hd, X64_RBX, rv_reg_off(rs2));
                            } else {
                                emit_mov_r64_imm64(b, X64_RAX, rs2_cval);
                                emit_alu_r64_r64(b, op_rm, hd, X64_RAX);
                            }
                        }
                        jc.zf_reg = (int)rd;
                    } else {
                        /* General path via RAX (handles SUB with rd == rs2 and unpinned rd) */
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        if (h2 >= 0) {
                            emit_alu_r64_r64(b, op_rm, X64_RAX, h2);
                        } else if (!rs2_const) {
                            emit_alu_r64_m64(b, op_rm, X64_RAX, X64_RBX, rv_reg_off(rs2));
                        } else {
                            emit_mov_r64_imm64(b, X64_RCX, rs2_cval);
                            emit_alu_r64_r64(b, op_rm, X64_RAX, X64_RCX);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        jc.zf_reg = (int)rd;
                    }
                } else if (f3 == 1U || f3 == 5U) { /* SLL / SRL / SRA */
                    int sh_ext = (f3 == 1U) ? SH_EXT_SHL : (f7 == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                    if (jit_is_abs_const(&jc, rs2)) {
                        uint8_t shamt = (uint8_t)(jc.const_val[rs2] & 0x3FU);
                        int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int dst = (hd >= 0) ? hd : X64_RAX;
                        if (h1 >= 0) emit_mov_r64_r64(b, dst, h1);
                        else         emit_mov_r64_m64(b, dst, X64_RBX, rv_reg_off(rs1));
                        if (shamt != 0U) {
                            emit_shift_r64_imm(b, sh_ext, dst, shamt);
                            jit_inval_zf(&jc);
                        }
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                        break;
                    }
                    if (jit->has_bmi2) {
                        /* BMI2 shlx / shrx / sarx: zero RCX contention, 3-operand, preserves flags! */
                        int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                        int h2 = jit_get_gpr_hreg_read(&jc, rs2);
                        if (h1 < 0) { jit_load_gpr64(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                        if (h2 < 0) { jit_load_gpr64(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int dst = (hd >= 0) ? hd : X64_RDX;
                        emit_bmi2_shift(b, true, sh_ext, dst, h1, h2);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                        if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    } else {
                        jit_inval_zf(&jc);
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_shift_r64_cl(b, sh_ext, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                } else { /* SLT / SLTU */
                    jit_inval_zf(&jc);
                    int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    int lhs = (h1 >= 0) ? h1 : X64_RAX;
                    if (h1 < 0) jit_load_gpr64(&jc, X64_RAX, rs1);
                    if (jit_is_abs_const(&jc, rs2) && fit_i32(jc.const_val[rs2])) {
                        emit_alu_r64_imm(b, ALU_EXT_CMP, lhs, (int32_t)(int64_t)jc.const_val[rs2]);
                    } else if (h2 >= 0) {
                        emit_alu_r64_r64(b, 0x3BU, lhs, h2);
                    } else if (!jit_is_abs_const(&jc, rs2)) {
                        emit_alu_r64_m64(b, 0x3BU, lhs, X64_RBX, rv_reg_off(rs2));
                    } else {
                        emit_mov_r64_imm64(b, X64_RCX, jc.const_val[rs2]);
                        emit_alu_r64_r64(b, 0x3BU, lhs, X64_RCX);
                    }
                    emit_setcc_r8(b, (f3 == 2U) ? 0x9CU : 0x92U, X64_RAX);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    if (hd >= 0) {
                        emit_movzx_r32_r8(b, hd, X64_RAX);
                    } else {
                        emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                }
                break;
            }

            case 0x3BU: { /* OP-32 (RV64I/M 32-bit word R-type + LA64 ALSL.W / REVB.2H / BSTRINS.W) */
                if (rd == 0U) break;
                jit_ensure_not_pcrel(&jc, rs1);
                jit_ensure_not_pcrel(&jc, rs2);
                if (JIT_UNLIKELY(f7 == 0x02U || f7 == 0x03U)) {
                    jit_inval_zf(&jc);
                    if (f7 == 0x03U) { /* LA64 BSTRINS.W */
                        uint32_t msb = (in->jal_link_off >> 5) & 0x1FU;
                        uint32_t lsb = in->jal_link_off & 0x1FU;
                        uint32_t width = msb - lsb + 1U;
                        uint32_t fmask = (width >= 32U) ? 0xFFFFFFFFU : ((1U << width) - 1U);
                        uint32_t smask = fmask << lsb;
                        if (width >= 32U) {
                            jit_load_gpr32(&jc, X64_RAX, rs2);
                        } else {
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            jit_load_gpr32(&jc, X64_RCX, rs2);
                            if (lsb != 0U) emit_shift_r32_imm(b, SH_EXT_SHL, X64_RCX, (uint8_t)lsb);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)smask);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, (int32_t)(~smask));
                            emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RCX);
                        }
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 4U) { /* LA64 REVB.2H: bswap64 + shr32 + ror32 16 + movsxd */
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_bswap_r64(b, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 32U);
                        emit_shift_r32_imm(b, SH_EXT_ROR, X64_RAX, 16U);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 5U || f3 == 6U) { /* LA64 MULH.W (f3=5) / MULH.WU (f3=6) */
                        if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                            uint64_t res = (f3 == 5U)
                                ? (uint64_t)(((int64_t)(int32_t)jc.const_val[rs1] * (int64_t)(int32_t)jc.const_val[rs2]) >> 32)
                                : (uint64_t)(int64_t)(int32_t)(uint32_t)(((uint64_t)(uint32_t)jc.const_val[rs1] * (uint64_t)(uint32_t)jc.const_val[rs2]) >> 32);
                            jit_set_gpr_const(&jc, rd, res);
                        } else if (f3 == 5U) {
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            jit_load_gpr32(&jc, X64_RCX, rs2);
                            emit_movsxd_r64_r32(b, X64_RCX, X64_RCX);
                            emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                            emit_shift_r64_imm(b, SH_EXT_SAR, X64_RAX, 32U);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        } else {
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            jit_load_gpr32(&jc, X64_RCX, rs2);
                            emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                            emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 32U);
                            if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else { /* f3 = 0..3: LA64 ALSL.W (sh = f3 + 1, sign-extended 32->64) */
                        uint8_t sh = (uint8_t)(f3 + 1U);
                        if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                            uint32_t res = (((uint32_t)jc.const_val[rs1]) << sh) + (uint32_t)jc.const_val[rs2];
                            jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                        } else {
                            /* Materialize/read rs1 & rs2 BEFORE jit_get_gpr_hreg_write(rd) so rd == rs1
                             * or rd == rs2 never wipes a pending CONST_ABS before jit_load_gpr32()! */
                            int h1 = (rs1 != 0U && jc.const_kind[rs1] == CONST_NONE) ? jit_get_gpr_hreg_read(&jc, rs1) : -1;
                            int h2 = (rs2 != 0U && jc.const_kind[rs2] == CONST_NONE) ? jit_get_gpr_hreg_read(&jc, rs2) : -1;
                            if (sh <= 3U && h1 >= 0 && h2 >= 0) {
                                int hd = jit_get_gpr_hreg_write(&jc, rd);
                                int work = (hd >= 0) ? hd : X64_RAX;
                                emit_lea_sib(b, work, h2, h1, (int)sh, 0);
                                if (omit_ext[i]) emit_mov_r32_r32(b, work, work);
                                else             emit_movsxd_r64_r32(b, work, work);
                                if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), work);
                            } else {
                                if (h1 >= 0) emit_mov_r32_r32(b, X64_RAX, h1);
                                else         jit_load_gpr32(&jc, X64_RAX, rs1);
                                emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, sh);
                                if (h2 >= 0) {
                                    emit_alu_r32_r32(b, 0x03U, X64_RAX, h2);
                                } else {
                                    jit_load_gpr32(&jc, X64_RCX, rs2);
                                    emit_alu_r32_r32(b, 0x03U, X64_RAX, X64_RCX);
                                }
                                int hd = jit_get_gpr_hreg_write(&jc, rd);
                                int work = (hd >= 0) ? hd : X64_RAX;
                                if (!omit_ext[i]) {
                                    emit_movsxd_r64_r32(b, work, X64_RAX);
                                } else if (work != X64_RAX) {
                                    emit_mov_r32_r32(b, work, X64_RAX);
                                }
                                if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), work);
                            }
                        }
                    }
                    break;
                }
                if (f7 == 0x01U) {
                    jit_inval_zf(&jc);
                    switch (f3) {
                        case 0U: { /* MULW (in-place on pinned GPRs, zero EAX bounce!) */
                            if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                                uint32_t res = (uint32_t)jc.const_val[rs1] * (uint32_t)jc.const_val[rs2];
                                jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                                break;
                            }
                            bool rs1_const = jit_is_abs_const(&jc, rs1);
                            uint32_t rs1_cval = (uint32_t)jc.const_val[rs1];
                            bool rs2_const = jit_is_abs_const(&jc, rs2);
                            uint32_t rs2_cval = (uint32_t)jc.const_val[rs2];
                            int h1 = rs1_const ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                            int h2 = rs2_const ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                            int hd = jit_get_gpr_hreg_write(&jc, rd);
                            int work = (hd >= 0) ? hd : X64_RAX;
                            if (hd >= 0 && rd == rs2 && rd != rs1) {
                                if (rs2_const) emit_mov_r32_imm32(b, work, rs2_cval);
                                if (h1 >= 0) {
                                    emit_imul_r32_r32(b, work, h1);
                                } else if (!rs1_const) {
                                    emit_imul_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                                } else {
                                    emit_mov_r32_imm32(b, X64_RCX, rs1_cval);
                                    emit_imul_r32_r32(b, work, X64_RCX);
                                }
                            } else {
                                if (h1 >= 0) {
                                    if (work != h1) emit_mov_r32_r32(b, work, h1);
                                } else if (rs1_const) {
                                    emit_mov_r32_imm32(b, work, rs1_cval);
                                } else {
                                    emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                                }
                                if (h2 >= 0) {
                                    emit_imul_r32_r32(b, work, h2);
                                } else if (!rs2_const) {
                                    emit_imul_r32_m32(b, work, X64_RBX, rv_reg_off(rs2));
                                } else {
                                    emit_mov_r32_imm32(b, X64_RCX, rs2_cval);
                                    emit_imul_r32_r32(b, work, X64_RCX);
                                }
                            }
                            if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                            if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                            break;
                        }
                        case 4U: jit_emit_divrem32(&jc, rd, rs1, rs2, true,  false); break;
                        case 5U: jit_emit_divrem32(&jc, rd, rs1, rs2, false, false); break;
                        case 6U: jit_emit_divrem32(&jc, rd, rs1, rs2, true,  true);  break;
                        default: jit_emit_divrem32(&jc, rd, rs1, rs2, false, true);  break;
                    }
                    break;
                }

                /* Zba: ADD.UW / SH1ADD.UW / SH2ADD.UW / SH3ADD.UW (full 64-bit result) */
                if ((f7 == 0x04U && f3 == 0U) || f7 == 0x10U) {
                    int scale = (f7 == 0x04U) ? 0 : (int)(f3 >> 1);
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t res = (((uint64_t)(uint32_t)jc.const_val[rs1]) << scale) + jc.const_val[rs2];
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_load_gpr32(&jc, X64_RAX, rs1); /* zero-extends low 32 bits into RAX */
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    if (h2 < 0) { jit_load_gpr64(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    int dst = (hd >= 0) ? hd : X64_RDX;
                    emit_lea_sib(b, dst, h2, X64_RAX, scale, 0);
                    if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                    if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    break;
                }

                /* Zbb: ZEXT.H (RV64: full 64-bit zero-extended low 16 bits) */
                if (f7 == 0x04U && f3 == 4U && rs2 == 0U) {
                    if (jit_is_abs_const(&jc, rs1)) {
                        jit_set_gpr_const(&jc, rd, (uint64_t)(uint16_t)jc.const_val[rs1]);
                        break;
                    }
                    int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    if (h1 >= 0 && hd >= 0) {
                        emit_movzx_r32_r16(b, hd, h1);
                    } else {
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_movzx_r32_r16(b, X64_RAX, X64_RAX);
                        if (hd >= 0) emit_mov_r64_r64(b, hd, X64_RAX);
                        else         emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    break;
                }

                /* Zbb: ROLW / RORW (32-bit rotate, sign-extended to 64-bit) */
                if (f7 == 0x30U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint32_t res = (f3 == 1U)
                            ? jit_rol32((uint32_t)jc.const_val[rs1], (uint32_t)jc.const_val[rs2])
                            : jit_ror32((uint32_t)jc.const_val[rs1], (uint32_t)jc.const_val[rs2]);
                        jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr32(&jc, X64_RAX, rs1);
                    jit_load_gpr32(&jc, X64_RCX, rs2);
                    emit_shift_r32_cl(b, (f3 == 1U) ? SH_EXT_ROL : SH_EXT_ROR, X64_RAX);
                    if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                    uint32_t a = (uint32_t)jc.const_val[rs1];
                    uint32_t v = (uint32_t)jc.const_val[rs2];
                    uint32_t res;
                    if (f3 == 0U)      res = (f7 == 0x00U) ? (a + v) : (a - v);
                    else if (f3 == 1U) res = a << (v & 0x1FU);
                    else               res = (f7 == 0x00U) ? (a >> (v & 0x1FU))
                                                           : (uint32_t)((int32_t)a >> (v & 0x1FU));
                    jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                    break;
                }

                jit_inval_zf(&jc);
                if (f3 == 0U) {
                    if (f7 == 0x20U && rs1 == 0U) {
                        /* NEGW (subw rd, x0, rs2): 1-insn NEG r32 directly in pinned reg! */
                        int h2 = jit_get_gpr_hreg_read(&jc, rs2);
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int work = (hd >= 0) ? hd : X64_RAX;
                        if (h2 >= 0) {
                            if (work != h2) emit_mov_r32_r32(b, work, h2);
                        } else {
                            emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs2));
                        }
                        emit_neg_r32(b, work);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                        break;
                    }
                    bool rs1_const = jit_is_abs_const(&jc, rs1);
                    uint32_t rs1_cval = (uint32_t)jc.const_val[rs1];
                    bool rs2_const = jit_is_abs_const(&jc, rs2);
                    uint32_t rs2_cval = (uint32_t)jc.const_val[rs2];
                    int h1 = rs1_const ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = rs2_const ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    int hd_slot = jc.gpr_to_slot[rd];
                    uint8_t op32 = (f7 == 0x00U) ? 0x03U : 0x2BU;
                    int alu_ext = (f7 == 0x00U) ? ALU_EXT_ADD : ALU_EXT_SUB;

                    if (hd_slot >= 0 && (rd != rs2 || f7 == 0x00U)) {
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        if (rd == rs2 && rd != rs1) {
                            if (rs2_const) emit_mov_r32_imm32(b, hd, rs2_cval);
                            if (h1 >= 0) {
                                emit_alu_r32_r32(b, 0x03U, hd, h1);
                            } else if (!rs1_const) {
                                emit_alu_r32_m32(b, 0x03U, hd, X64_RBX, rv_reg_off(rs1));
                            } else if (rs1_cval != 0U) {
                                emit_alu_r32_imm(b, ALU_EXT_ADD, hd, (int32_t)rs1_cval);
                            } else if (omit_ext[i]) {
                                emit_mov_r32_r32(b, hd, hd);
                            }
                        } else {
                            if (h1 >= 0) {
                                if (hd != h1) emit_mov_r32_r32(b, hd, h1);
                            } else if (rs1_const) {
                                emit_mov_r32_imm32(b, hd, rs1_cval);
                            } else {
                                emit_mov_r32_m32(b, hd, X64_RBX, rv_reg_off(rs1));
                            }
                            if (h2 >= 0) {
                                emit_alu_r32_r32(b, op32, hd, h2);
                            } else if (!rs2_const) {
                                emit_alu_r32_m32(b, op32, hd, X64_RBX, rv_reg_off(rs2));
                            } else if (rs2_cval != 0U) {
                                emit_alu_r32_imm(b, alu_ext, hd, (int32_t)rs2_cval);
                            } else if (hd == h1 && omit_ext[i]) {
                                emit_mov_r32_r32(b, hd, hd);
                            }
                        }
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, hd, hd);
                    } else {
                        if (h1 >= 0) emit_mov_r32_r32(b, X64_RAX, h1);
                        else if (rs1_const) emit_mov_r32_imm32(b, X64_RAX, rs1_cval);
                        else emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                        if (h2 >= 0) {
                            emit_alu_r32_r32(b, op32, X64_RAX, h2);
                        } else if (!rs2_const) {
                            emit_alu_r32_m32(b, op32, X64_RAX, X64_RBX, rv_reg_off(rs2));
                        } else if (rs2_cval != 0U) {
                            emit_alu_r32_imm(b, alu_ext, X64_RAX, (int32_t)rs2_cval);
                        }
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                } else {
                    int sh_ext = (f3 == 1U) ? SH_EXT_SHL : (f7 == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                    if (jit->has_bmi2 && !jit_is_abs_const(&jc, rs2)) {
                        int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                        int h2 = jit_get_gpr_hreg_read(&jc, rs2);
                        if (h1 < 0) { jit_load_gpr32(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                        if (h2 < 0) { jit_load_gpr32(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int dst = (hd >= 0) ? hd : X64_RAX;
                        emit_bmi2_shift(b, false, sh_ext, dst, h1, h2);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, dst, dst);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    } else {
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_shift_r32_cl(b, sh_ext, X64_RAX);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                }
                break;
            }

            case 0x03U: { /* LOAD (with Same-Base Burst Coalescing & Hot-Loop Page Cache) */
                if (burst_arr[i].len >= 2U && jit_emit_load_burst(&jc, insns, i, &burst_arr[i])) {
                    i += (uint16_t)(burst_arr[i].len - 1U);
                    break;
                }
                int width = (f3 == 0U || f3 == 4U) ? 1 :
                            (f3 == 1U || f3 == 5U) ? 2 :
                            (f3 == 2U || f3 == 6U) ? 4 : 8;
                bool is_signed = (f3 <= 2U);
                uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                int cslot = -1;
                if (next_load_cache_slot < jc.num_load_cache_slots &&
                    rs1 != 0U && ((plan_ptr->load_clobber_mask & (1U << rs1)) == 0U) &&
                    burst_arr[i].len < 2U && burst_arr[i].member == 0U) {
                    cslot = (int)(next_load_cache_slot++);
                }
                jit_emit_load_ex(&jc, insn, in->len, rd, rs1, jit_ld_imm_in(in), idx_g,
                                 width, is_signed, false, in->page_off, i, cslot);
                break;
            }

            case 0x23U: { /* STORE (with Same-Base Store-Burst + SSE2 Zero-Merge & Hot-Loop Cache) */
                if (burst_arr[i].len >= 2U && jit_emit_store_burst(&jc, insns, i, &burst_arr[i])) {
                    i += (uint16_t)(burst_arr[i].len - 1U);
                    break;
                }
                int width = (f3 == 0U) ? 1 : (f3 == 1U) ? 2 : (f3 == 2U) ? 4 : 8;
                uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                int cslot = -1;
                if (!jc.is_smp && next_load_cache_slot < jc.num_load_cache_slots && rs1 != 0U &&
                    burst_arr[i].len < 2U && burst_arr[i].member == 0U) {
                    cslot = (int)(next_load_cache_slot++);
                }
                jit_emit_store_ex(&jc, insn, in->len, rs1, rs2, jit_st_imm_in(in), idx_g,
                                  width, false, in->page_off, i, cslot);
                break;
            }

            case 0x07U: { /* LOAD-FP (FLW, FLD) or RVV 1.0 Inline Vector Load */
                if (f3 == 2U || f3 == 3U) {
                    int width = (f3 == 2U) ? 4 : 8;
                    uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                    int cslot = -1;
                    if (next_load_cache_slot < jc.num_load_cache_slots &&
                        rs1 != 0U && ((plan_ptr->load_clobber_mask & (1U << rs1)) == 0U)) {
                        cslot = (int)(next_load_cache_slot++);
                    }
                    jit_emit_load_ex(&jc, insn, in->len, rd, rs1, jit_imm_i(insn), idx_g,
                                     width, false, true, in->page_off, i, cslot);
                } else {
                    jit_emit_vec_mem(&jc, in, i, false);
                }
                break;
            }

            case 0x27U: { /* STORE-FP (FSW, FSD) or RVV 1.0 Inline Vector Store */
                if (f3 == 2U || f3 == 3U) {
                    int width = (f3 == 2U) ? 4 : 8;
                    uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                    int cslot = -1;
                    if (!jc.is_smp && next_load_cache_slot < jc.num_load_cache_slots && rs1 != 0U) {
                        cslot = (int)(next_load_cache_slot++);
                    }
                    jit_emit_store_ex(&jc, insn, in->len, rs1, rs2, jit_imm_s(insn), idx_g,
                                      width, true, in->page_off, i, cslot);
                } else {
                    jit_emit_vec_mem(&jc, in, i, true);
                }
                break;
            }

            case 0x57U: { /* RVV 1.0 Inline Vector Config / Move / SSE2 ALU */
                jit_emit_op_v(&jc, in, i);
                break;
            }

            case 0x2FU: { /* RV64A Atomics */
                uint32_t f5 = (insn >> 27) & 0x1FU;
                jit_emit_atomic(&jc, insn, in->len, rd, f3, rs1, rs2, f5, in->page_off, i);
                break;
            }

            case 0x43U:
            case 0x47U:
            case 0x4BU:
            case 0x4FU:
            case 0x53U:
                x64_emit_op_fp_fma(&jc, in, insn, op, rd, f3, rs1, rs2, f7, flags);
                break;

            case 0x73U:
                x64_emit_op_system(&jc, jit, ctx, in, insn, rd, f3, rs1, rs2, i, count);
                break;

            case 0x6FU: { /* JAL (either trace-inlined or TB terminator; 100% VA-independent!) */
                if (in->is_inlined_jal) {
                    if (rd != 0U) {
                        jit_set_gpr_pcrel(&jc, rd, (int32_t)in->jal_link_off);
                    }
                    break;
                }
                int64_t target_delta = (int64_t)in->page_off + jit_jal_imm_in(in);
                int32_t link_off     = (int32_t)in->page_off + (int32_t)in->len;
                if (rd != 0U) {
                    jit_set_gpr_pcrel(&jc, rd, link_off);
                }
                if (jc.is_self_loop && target_delta == (int64_t)jc.tb_start_page_off) {
                    jit_emit_self_loop_backedge(&jc);
                } else {
                    jit_emit_full_exit_commit(&jc);
                    jit_emit_chainable_exit_delta(&jc, target_delta, !jc.is_self_loop);
                }
                break;
            }

            case 0x63U: { /* BRANCH (mid-TB traced fall-through OR terminal TB exit!) */
                int64_t taken_delta = (int64_t)in->page_off + jit_br_imm_in(in);
                int64_t fall_delta  = (int64_t)in->page_off + (int64_t)in->len;
                bool is_fcc_br = JIT_UNLIKELY(f3 == 2U || f3 == 3U);

                if (!is_fcc_br) {
                    jit_ensure_not_pcrel(&jc, rs1);
                    jit_ensure_not_pcrel(&jc, rs2);
                }

                if (i + 1U < count) {
                    /* Mid-TB forward conditional branch: flush pending consts (preserves ZF!),
                     * emit out-of-line cold taken exit, and fall straight through to insns[i+1]! */
                    jit_flush_const_pending(&jc);
                    if (!is_fcc_br && jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        if (!eval_branch_const(f3, jc.const_val[rs1], jc.const_val[rs2])) {
                            break; /* provably not-taken: 0 instructions! */
                        }
                        if (jc.num_mid_br_stubs >= X64_MAX_MID_BR_STUBS) {
                            b->overflow = true;
                            break;
                        }
                        x64_mid_br_stub_t *mbr = &jc.mid_br_stubs[jc.num_mid_br_stubs++];
                        mbr->patch_off = emit_jmp_rel32_placeholder(b);
                        mbr->taken_delta = taken_delta;
                        mbr->retired = (uint16_t)(i + 1U);
                        mbr->dirty_gpr_mask = jit_current_dirty_gpr_mask(&jc);
                        mbr->dirty_fpr_mask = jit_current_dirty_fpr_mask(&jc);
                        mbr->fp_dirty_before = jc.fp_dirty_so_far && !jc.fp_dirty_inline;
                        mbr->fp_flags_before = jc.fp_flags_so_far;
                        break;
                    }
                    bool zf_ok = (!is_fcc_br && (f3 == 0U || f3 == 1U) && jc.zf_reg > 0 &&
                                  ((rs1 == (uint32_t)jc.zf_reg && rs2 == 0U) ||
                                   (rs2 == (uint32_t)jc.zf_reg && rs1 == 0U)));
                    if (is_fcc_br) {
                        emit_movzx_r32_m8(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                        emit_test_r8_imm8(b, X64_RAX, (uint8_t)(1U << (in->rs3 & 7U)));
                        jit_inval_zf(&jc);
                    } else if (!zf_ok) {
                        int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                        int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                        if (jit_is_abs_const(&jc, rs2) && fit_i32(jc.const_val[rs2])) {
                            int32_t imm = (int32_t)(int64_t)jc.const_val[rs2];
                            if (h1 >= 0) {
                                if (imm == 0) emit_test_r64_r64(b, h1, h1);
                                else          emit_alu_r64_imm(b, ALU_EXT_CMP, h1, imm);
                            } else {
                                emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, rv_reg_off(rs1), imm);
                            }
                        } else if (h1 >= 0 && h2 >= 0) {
                            emit_alu_r64_r64(b, 0x3BU, h1, h2);
                        } else {
                            int lhs = (h1 >= 0) ? h1 : X64_RAX;
                            if (h1 < 0) jit_load_gpr64(&jc, X64_RAX, rs1);
                            if (h2 >= 0) {
                                emit_alu_r64_r64(b, 0x3BU, lhs, h2);
                            } else if (!jit_is_abs_const(&jc, rs2)) {
                                emit_alu_r64_m64(b, 0x3BU, lhs, X64_RBX, rv_reg_off(rs2));
                            } else {
                                emit_mov_r64_imm64(b, X64_RCX, jc.const_val[rs2]);
                                emit_alu_r64_r64(b, 0x3BU, lhs, X64_RCX);
                            }
                        }
                        jit_inval_zf(&jc);
                    }
                    if (jc.num_mid_br_stubs >= X64_MAX_MID_BR_STUBS) {
                        b->overflow = true;
                        break;
                    }
                    x64_mid_br_stub_t *mbr = &jc.mid_br_stubs[jc.num_mid_br_stubs++];
                    mbr->patch_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, false));
                    mbr->taken_delta = taken_delta;
                    mbr->retired = (uint16_t)(i + 1U);
                    mbr->dirty_gpr_mask = jit_current_dirty_gpr_mask(&jc);
                    mbr->dirty_fpr_mask = jit_current_dirty_fpr_mask(&jc);
                    mbr->fp_dirty_before = jc.fp_dirty_so_far && !jc.fp_dirty_inline;
                    mbr->fp_flags_before = jc.fp_flags_so_far;
                    break;
                }

                /* Compile-time constant branch folding */
                if (!is_fcc_br && jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                    bool taken = eval_branch_const(f3, jc.const_val[rs1], jc.const_val[rs2]);
                    int64_t dst_delta = taken ? taken_delta : fall_delta;
                    if (jc.is_self_loop && dst_delta == (int64_t)jc.tb_start_page_off) {
                        jit_emit_self_loop_backedge(&jc);
                    } else {
                        jit_emit_full_exit_commit(&jc);
                        jit_emit_chainable_exit_delta(&jc, dst_delta, !jc.is_self_loop);
                    }
                    break;
                }

                /* Degenerate self-loop where both targets == start_pc */
                if (jc.is_self_loop &&
                    taken_delta == (int64_t)jc.tb_start_page_off &&
                    fall_delta == (int64_t)jc.tb_start_page_off) {
                    jit_emit_self_loop_backedge(&jc);
                    break;
                }

                /* Compare-and-Branch Macro-Fusion: reuse live ZF if testing zf_reg against x0! */
                bool is_hot_self_loop_br = (jc.is_self_loop && taken_delta == (int64_t)jc.tb_start_page_off);
                bool need_fs_dirty = jc.fp_dirty_so_far && !jc.fp_dirty_inline;
                bool need_fp_commit = !is_hot_self_loop_br && (jc.fp_flags_so_far || need_fs_dirty);

                bool zf_fused = (!is_fcc_br && !need_fp_commit && (f3 == 0U || f3 == 1U) && jc.zf_reg > 0 &&
                                 ((rs1 == (uint32_t)jc.zf_reg && rs2 == 0U) ||
                                  (rs2 == (uint32_t)jc.zf_reg && rs1 == 0U)));

                if (need_fp_commit) {
                    /* Hoist FP harvest/dirty ONCE before branch compare (never duplicated on both arms!) */
                    if (jc.fp_flags_so_far) {
                        jit_emit_harvest_mxcsr(b, !need_fs_dirty);
                    }
                    if (need_fs_dirty) {
                        jit_emit_mark_fp_dirty(b);
                    }
                }

                if (is_fcc_br) {
                    emit_movzx_r32_m8(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                    emit_test_r8_imm8(b, X64_RAX, (uint8_t)(1U << (in->rs3 & 7U)));
                    jit_inval_zf(&jc);
                } else if (!zf_fused) {
                    int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    if (jit_is_abs_const(&jc, rs2) && fit_i32(jc.const_val[rs2])) {
                        int32_t imm = (int32_t)(int64_t)jc.const_val[rs2];
                        if (h1 >= 0) {
                            if (imm == 0) emit_test_r64_r64(b, h1, h1);
                            else          emit_alu_r64_imm(b, ALU_EXT_CMP, h1, imm);
                        } else {
                            emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, rv_reg_off(rs1), imm);
                        }
                    } else if (h1 >= 0 && h2 >= 0) {
                        emit_alu_r64_r64(b, 0x3BU, h1, h2);
                    } else {
                        int lhs = (h1 >= 0) ? h1 : X64_RAX;
                        if (h1 < 0) jit_load_gpr64(&jc, X64_RAX, rs1);
                        if (h2 >= 0) {
                            emit_alu_r64_r64(b, 0x3BU, lhs, h2);
                        } else if (!jit_is_abs_const(&jc, rs2)) {
                            emit_alu_r64_m64(b, 0x3BU, lhs, X64_RBX, rv_reg_off(rs2));
                        } else {
                            emit_mov_r64_imm64(b, X64_RCX, jc.const_val[rs2]);
                            emit_alu_r64_r64(b, 0x3BU, lhs, X64_RCX);
                        }
                    }
                }

                if (is_hot_self_loop_br) {
                    /* Hot self-loop: branch NOT-taken jumps out; taken falls straight into back-edge! */
                    uint32_t saved_const_pending_mask = jc.const_pending_mask;
                    uint32_t jcc_exit_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, true));
                    jit_emit_self_loop_backedge(&jc);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jcc_exit_off, b->pos);
                    }
                    jc.const_pending_mask = saved_const_pending_mask;
                    jit_emit_full_exit_commit(&jc);
                    jit_emit_chainable_exit_delta(&jc, fall_delta, false /* r12 already decremented! */);
                } else {
                    /* Hoist ALL shared exit commits (consts + dirty slots + lea r12) ONCE — ZERO EFLAGS touched! */
                    jit_flush_const_pending(&jc);
                    jit_emit_flush_slots(&jc, jit_current_dirty_gpr_mask(&jc), jit_current_dirty_fpr_mask(&jc));
                    if (!jc.is_self_loop && jc.tb_count > 0U) {
                        emit_lea_disp(b, X64_R12, X64_R12, -(int32_t)jc.tb_count);
                    }
                    uint32_t jcc_taken_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, false));
                    jit_emit_chainable_exit_delta(&jc, fall_delta, false);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jcc_taken_off, b->pos);
                    }
                    jit_emit_chainable_exit_delta(&jc, taken_delta, false);
                }
                break;
            }

            case 0x67U: { /* JALR (PC-rel folded -> direct chainable!, abs const/dynamic -> SATP-tagged L1!) */
                int32_t imm = jit_jalr_imm_in(in);
                int32_t link_off = (int32_t)in->page_off + (int32_t)in->len;

                /* Commit all dirty regs + MXCSR + mstatus.FS BEFORE computing target (zero reg clashes!) */
                jit_flush_const_pending(&jc);
                jit_emit_flush_slots(&jc, jit_current_dirty_gpr_mask(&jc), jit_current_dirty_fpr_mask(&jc));
                bool need_fs_dirty = jc.fp_dirty_so_far && !jc.fp_dirty_inline;
                if (jc.fp_flags_so_far) {
                    jit_emit_harvest_mxcsr(b, !need_fs_dirty);
                }
                if (need_fs_dirty) {
                    jit_emit_mark_fp_dirty(b);
                }

                if (jit_is_pcrel(&jc, rs1)) {
                    /* VA-independent AUIPC+JALR or inlined leaf RET! Direct same-page/cross-page chainable! */
                    int64_t target_delta = ((int64_t)(int32_t)jc.const_val[rs1] + (int64_t)imm) & ~1LL;
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        emit_lea_disp(b, X64_RAX, X64_RAX, link_off);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    jit_emit_chainable_exit_delta(&jc, target_delta, true);
                    break;
                }

                if (jit_is_abs_const(&jc, rs1)) {
                    uint64_t target_pc = (jc.const_val[rs1] + (uint64_t)(int64_t)imm) & ~1ULL;
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        emit_lea_disp(b, X64_RAX, X64_RAX, link_off);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    jit_emit_abs_exit(&jc, target_pc, true);
                    break;
                }

                /* Compute dynamic target into RAX BEFORE writing rd (handles rd == rs1!) */
                int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                if (h1 >= 0) {
                    if (imm != 0) emit_lea_disp(b, X64_RAX, h1, imm);
                    else          emit_mov_r64_r64(b, X64_RAX, h1);
                } else {
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                    if (imm != 0) emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, imm);
                }
                emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -2);

                if (rd != 0U) {
                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RCX, X64_RCX, link_off);
                    emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RCX);
                }

                emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);

                if (is_single_step) {
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                /* Inline SATP-tagged L1 VA Jump Cache lookup: RET sites inline the L1
                 * probe (independent host PC per return site for ITTAGE), call-like JALR
                 * sites add a monomorphic per-site Ic entry; indirect jumps keep the
                 * compact shared dispatcher. */
                emit_mov_r32_imm32(b, X64_R8, flags);
                bool is_ret = (rd == 0U && rs1 == 1U && imm == 0);
                if (is_ret) {
                    jit_emit_l1_lookup_inline(&jc, -1);
                } else if (jit->ic_used < RV_JIT_IC_SIZE) {
                    int slot = (int)jit->ic_used++;
                    jit_emit_l1_lookup_inline(&jc, slot);
                } else if (rd == 0U) {
                    jit_emit_l1_lookup_inline(&jc, -1);
                } else {
                    emit_jmp_to(b, jit->l1_lookup_off);
                }
                break;
            }

            case 0x0FU: /* FENCE / FENCE.I / PAUSE */
                if (jc.is_smp) {
                    if (f3 == 0U) {
                        bool is_pause_hint = (insn == 0x0100000FU);
                        if (is_pause_hint) {
                            emit_u8(b, 0xF3U);
                            emit_u8(b, 0x90U); /* x86 PAUSE */
                        } else {
                            /* On x86-64 TSO, any StoreLoad ({W,O} -> {R,I}) ordering requires MFENCE! */
                            uint32_t pred = (insn >> 24) & 0xFU;
                            uint32_t succ = (insn >> 20) & 0xFU;
                            if ((pred & 5U) != 0U && (succ & 10U) != 0U) {
                                emit_mfence(b);
                            }
                        }
                        if (jc.is_overcommit && (is_pause_hint || in->jal_link_off == 0x800DU)) {
                            /* Optimistically spin 64 PAUSE/DBAR hints (~150 ns), then atomically raise
                             * RV_EXIT_FLAG_PLE so the current self-loop or next chained TB header exits
                             * cleanly with 100% intact slot/const state and bit-exact R12! */
                            emit_u8(b, 0x80U);
                            emit_u8(b, 0xABU);
                            emit_u32(b, (uint32_t)offsetof(aerovm_cpu_t, ple_spin_cnt));
                            emit_u8(b, (jit->ple_poll_window == 16U) ? 16U : 4U);
                            uint32_t jae_skip_ple = emit_jcc_rel32_placeholder(b, X64_CC_AE);
                            /* lock or dword ptr [rbx + async_exit_flags], RV_EXIT_FLAG_PLE (F0 81 8B disp32 imm32) */
                            emit_u8(b, 0xF0U);
                            emit_u8(b, 0x81U);
                            emit_u8(b, 0x8BU);
                            emit_u32(b, (uint32_t)offsetof(aerovm_cpu_t, async_exit_flags));
                            emit_u32(b, (uint32_t)RV_EXIT_FLAG_PLE);
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, jae_skip_ple, b->pos);
                            }
                            jit_inval_zf(&jc);
                        }
                    } else if (f3 == 1U) {
                        /* SMP FENCE.I: exit TB so rv64_jit_run drains any pending cross-hart SMC! */
                        int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                        jit_emit_full_exit_commit(&jc);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                    }
                }
                break;

            default:
                break;
        }
    }

    /* Fallthrough exit (100% VA-independent; ZERO stop_for_interp!) */
    if (!ended_with_term) {
        int64_t fall_delta = (int64_t)(cur_pc - page_base_va);
        jit_emit_full_exit_commit(&jc);
        jit_emit_chainable_exit_delta(&jc, fall_delta, true);
    }

    /* Cold fallbacks for coalesced same-base multi-load bursts (handles TLB refill,
     * cross-page straddling structs, MMIO, and exact per-load fault retirement). */
    for (uint16_t bi = 0U; bi < jc.num_burst_stubs; bi++) {
        const x64_burst_stub_t *bs = &jc.burst_stubs[bi];
        if (JIT_LIKELY(!jc.b.overflow)) {
            patch_rel32(jc.b.buf, bs->miss_patch_off, jc.b.pos);
        }
        bool saved_fp_dirty = jc.fp_dirty_so_far;
        bool saved_fp_flags = jc.fp_flags_so_far;
        jc.fp_dirty_so_far = bs->fp_dirty_so_far;
        jc.fp_flags_so_far = bs->fp_flags_so_far;
        memcpy(jc.slot_loaded, bs->slot_loaded, sizeof(jc.slot_loaded));
        memcpy(jc.slot_dirty, bs->slot_dirty, sizeof(jc.slot_dirty));
        jc.const_pending_mask = bs->const_pending_mask;
        memcpy(jc.const_kind, bs->const_kind, sizeof(jc.const_kind));
        memcpy(jc.const_val, bs->const_val, sizeof(jc.const_val));
        jit_inval_zf(&jc);
        for (uint8_t m = 0U; m < bs->len; m++) {
            uint16_t idx = (uint16_t)(bs->head_idx + m);
            const jit_insn_t *mi = &insns[idx];
            if (bs->is_store) {
                int sw = 1 << mi->f3;
                jit_emit_store_ex(&jc, mi->insn, mi->len, mi->rs1, mi->rs2, jit_st_imm_in(mi),
                                  0U, sw, false, mi->page_off, idx, -1);
            } else {
                uint32_t lf3 = mi->f3;
                int lw = (lf3 == 0U || lf3 == 4U) ? 1 :
                         (lf3 == 1U || lf3 == 5U) ? 2 :
                         (lf3 == 2U || lf3 == 6U) ? 4 : 8;
                jit_emit_load(&jc, mi->insn, mi->len, mi->rd, mi->rs1, jit_ld_imm_in(mi),
                              lw, lf3 <= 2U, false, mi->page_off, idx);
            }
        }
        jc.fp_dirty_so_far = saved_fp_dirty;
        jc.fp_flags_so_far = saved_fp_flags;
        emit_jmp_to(&jc.b, bs->done_off);
    }

    /* Cold per-site SoftMMU page-cache fill stubs for loop loads & stores
     * (probes softmmu_r_active or pinned R14 = softmmu_w_fast inline first;
     * on SoftMMU miss delegates to shared refill_stub). */
    for (uint16_t ci = 0U; ci < jc.num_load_cache_jobs; ci++) {
        const x64_load_cache_job_t *cj = &jc.load_cache_jobs[ci];
        uint32_t stub_pos = jc.b.pos;
        if (JIT_LIKELY(!jc.b.overflow)) {
            patch_rel32(jc.b.buf, cj->miss_patch1, stub_pos);
        }
        int r_tag = jc.cache_tag_reg[cj->slot];
        int r_add = jc.cache_add_reg[cj->slot];
        int32_t off_tag = X64_CACHE_STACK_BASE + (int32_t)cj->slot * 16;
        int32_t off_add = off_tag + 8;

        uint16_t refill_idx = jit_alloc_refill_stub(&jc, cj->slow_stub_idx,
                                                    cj->is_store ? REFILL_WRITE : REFILL_READ);
        int tlb_reg = X64_R14;
        if (!cj->is_store) {
            emit_mov_r64_m64(&jc.b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
            tlb_reg = X64_R8;
        }
        emit_mov_r64_r64(&jc.b, X64_RCX, X64_RAX);
        emit_shift_r64_imm(&jc.b, SH_EXT_SHR, X64_RCX, 8U);
        emit_alu_r32_imm(&jc.b, ALU_EXT_AND, X64_RCX, 0xFFF0);
        if (cj->width > 1U) {
            emit_lea_disp(&jc.b, X64_RDX, X64_RAX, (int32_t)cj->width - 1);
        } else {
            emit_mov_r64_r64(&jc.b, X64_RDX, X64_RAX);
        }
        emit_alu_r64_imm(&jc.b, ALU_EXT_AND, X64_RDX, -4096);
        emit_alu_r64_sib(&jc.b, 0x3BU, X64_RDX, tlb_reg, X64_RCX, 0, 0);
        jit_emit_jcc_refill(&jc, X64_CC_NE, refill_idx);

        /* SoftMMU active table HIT: populate cache slot and resume! */
        if (r_tag >= 0) {
            emit_mov_r64_r64(&jc.b, r_tag, X64_RDX);
            emit_mov_r64_sib(&jc.b, r_add, tlb_reg, X64_RCX, 0, 8);
        } else {
            emit_mov_m64_r64(&jc.b, X64_RSP, off_tag, X64_RDX);
            emit_mov_r64_sib(&jc.b, X64_RDX, tlb_reg, X64_RCX, 0, 8);
            emit_mov_m64_r64(&jc.b, X64_RSP, off_add, X64_RDX);
        }
        emit_jmp_to(&jc.b, cj->resume_off);

        /* Return point after non-NULL rv64_softmmu_fill_r (RAX = host_ptr, R8 = va) */
        jc.refill_stubs[refill_idx].resume_off = jc.b.pos;
        emit_alu_r64_r64(&jc.b, 0x2BU, X64_RAX, X64_R8); /* RAX = host_ptr - va = addend */
        emit_mov_r64_r64(&jc.b, X64_RDX, X64_R8);
        emit_alu_r64_imm(&jc.b, ALU_EXT_AND, X64_RDX, -4096); /* RDX = va_page = tag */
        if (r_tag >= 0) {
            emit_mov_r64_r64(&jc.b, r_tag, X64_RDX);
            emit_mov_r64_r64(&jc.b, r_add, X64_RAX);
        } else {
            emit_mov_m64_r64(&jc.b, X64_RSP, off_tag, X64_RDX);
            emit_mov_m64_r64(&jc.b, X64_RSP, off_add, X64_RAX);
            emit_mov_r64_r64(&jc.b, X64_RDX, X64_RAX);
        }
        emit_mov_r64_r64(&jc.b, X64_RAX, X64_R8);
        emit_jmp_to(&jc.b, cj->resume_off);
    }

    /* Out-of-line cold exits for mid-TB forward conditional branches */
    for (uint16_t mi = 0U; mi < jc.num_mid_br_stubs; mi++) {
        const x64_mid_br_stub_t *mbr = &jc.mid_br_stubs[mi];
        if (JIT_LIKELY(!jc.b.overflow)) {
            patch_rel32(jc.b.buf, mbr->patch_off, jc.b.pos);
        }
        if (jc.is_self_loop) {
            int32_t refund = (int32_t)count - (int32_t)mbr->retired;
            if (refund != 0) {
                emit_alu_r64_imm(&jc.b, ALU_EXT_ADD, X64_R12, refund);
            }
        } else if (mbr->retired > 0U) {
            emit_alu_r64_imm(&jc.b, ALU_EXT_SUB, X64_R12, (int32_t)mbr->retired);
        }
        jit_emit_flush_slots(&jc, mbr->dirty_gpr_mask, mbr->dirty_fpr_mask);
        if (mbr->fp_flags_before) {
            jit_emit_harvest_mxcsr(&jc.b, !mbr->fp_dirty_before);
        }
        if (mbr->fp_dirty_before) {
            jit_emit_mark_fp_dirty(&jc.b);
        }
        jit_emit_chainable_exit_delta(&jc, mbr->taken_delta, false);
    }

    /* Ultra-compact cold entry budget exit stub (r12 < count at TB entry: 7..10 bytes!) */
    uint32_t entry_budget_exit_off = jc.b.pos;
    if (jc.tb_start_page_off == 0U) {
        emit_xor_r32_r32(&jc.b, X64_RAX, X64_RAX);
    } else {
        emit_mov_r32_imm32(&jc.b, X64_RAX, (uint32_t)jc.tb_start_page_off);
    }
    emit_jmp_to(&jc.b, jit->entry_budget_exit_off);
    if (JIT_LIKELY(!jc.b.overflow)) {
        patch_rel32(jc.b.buf, jc.entry_budget_jl_off, entry_budget_exit_off);
        if (jc.entry_async_jne_off != 0U) {
            patch_rel32(jc.b.buf, jc.entry_async_jne_off, entry_budget_exit_off);
        }
    }

    /* Deduplicate per-TB slow-exit flush epilogues (usually only 0..2 per TB!) */
    jit_flush_exit_t flush_exits[JIT_MAX_FLUSH_EXITS];
    uint16_t num_flush_exits = 0U;
    uint32_t stub_flush_target[JIT_MAX_SLOW_STUBS];

    for (uint16_t s = 0U; s < jc.num_slow_stubs; s++) {
        const jit_slow_stub_t *st = &jc.slow_stubs[s];
        bool is_mem_slow = (st->slow_kind != SLOW_KIND_IRQ_CHECK);
        uint32_t common_target = is_mem_slow ? jit->slow_mem_exit_off : jit->slow_exit_common_off;
        if (!jc.is_self_loop &&
            st->dirty_gpr_mask == 0U && st->dirty_fpr_mask == 0U &&
            !st->fp_dirty_before && !st->fp_flags_before) {
            stub_flush_target[s] = common_target;
            continue;
        }
        int found = -1;
        for (uint16_t k = 0U; k < num_flush_exits; k++) {
            if (flush_exits[k].dirty_gpr_mask == st->dirty_gpr_mask &&
                flush_exits[k].dirty_fpr_mask == st->dirty_fpr_mask &&
                flush_exits[k].fp_dirty_before == st->fp_dirty_before &&
                flush_exits[k].fp_flags_before == st->fp_flags_before &&
                flush_exits[k].is_mem_slow == is_mem_slow) {
                found = (int)k;
                break;
            }
        }
        if (found < 0 && num_flush_exits < JIT_MAX_FLUSH_EXITS) {
            found = (int)num_flush_exits++;
            jit_flush_exit_t *fe = &flush_exits[found];
            fe->dirty_gpr_mask = st->dirty_gpr_mask;
            fe->dirty_fpr_mask = st->dirty_fpr_mask;
            fe->fp_dirty_before = st->fp_dirty_before;
            fe->fp_flags_before = st->fp_flags_before;
            fe->is_mem_slow = is_mem_slow;
            fe->code_off = jc.b.pos;
            if (jc.is_self_loop) {
                emit_alu_r64_imm(&jc.b, ALU_EXT_ADD, X64_R12, (int32_t)count);
            }
            jit_emit_flush_slots(&jc, fe->dirty_gpr_mask, fe->dirty_fpr_mask);
            if (fe->fp_flags_before) {
                jit_emit_harvest_mxcsr(&jc.b, !fe->fp_dirty_before);
            }
            if (fe->fp_dirty_before) {
                jit_emit_mark_fp_dirty(&jc.b);
            }
            emit_jmp_to(&jc.b, common_target);
        }
        if (found >= 0) {
            stub_flush_target[s] = flush_exits[found].code_off;
        } else {
            jc.b.overflow = true;
            stub_flush_target[s] = common_target;
        }
    }

    /* Ultra-compact Cold SoftMMU Refill Stubs (jump directly to shared slow-mem C helper on NULL!) */
    for (uint16_t r = 0U; r < jc.num_refill_stubs; r++) {
        uint32_t r_off = jc.b.pos;
        for (uint16_t p = 0U; p < jc.num_refill_patches; p++) {
            if (jc.refill_patches[p].refill_idx == r && JIT_LIKELY(!jc.b.overflow)) {
                patch_rel32(jc.b.buf, jc.refill_patches[p].patch_off, r_off);
            }
        }
        const jit_refill_stub_t *rf = &jc.refill_stubs[r];
        uint32_t tramp = (rf->kind == REFILL_READ)     ? jit->softmmu_refill_r_off :
                         (rf->kind == REFILL_WRITE)    ? jit->softmmu_refill_w_off :
                                                         jit->softmmu_refill_w_sc_off;
        jit_emit_load_cache_inval_all(&jc);
        emit_call_to(&jc.b, tramp);
        emit_test_r64_r64(&jc.b, X64_RAX, X64_RAX);
        emit_jcc_to(&jc.b, X64_CC_NE, rf->resume_off);
        const jit_slow_stub_t *st = &jc.slow_stubs[rf->slow_stub_idx];
        emit_mov_r64_imm64(&jc.b, X64_R8, jit_pack_mem_slow_meta(st));
        emit_jmp_to(&jc.b, stub_flush_target[rf->slow_stub_idx]);
    }

    /* Ultra-compact Direct Cold Slow Stubs (atomics alignment / MPRV / CSRRSI IRQ) */
    for (uint16_t s = 0U; s < jc.num_slow_stubs; s++) {
        const jit_slow_stub_t *st = &jc.slow_stubs[s];
        if (!st->has_direct_patch) {
            continue;
        }
        uint32_t stub_off = jc.b.pos;
        for (uint16_t p = 0U; p < jc.num_slow_patches; p++) {
            if (jc.slow_patches[p].stub_idx == s && JIT_LIKELY(!jc.b.overflow)) {
                patch_rel32(jc.b.buf, jc.slow_patches[p].patch_off, stub_off);
            }
        }
        if (st->slow_kind != SLOW_KIND_IRQ_CHECK) {
            emit_mov_r64_imm64(&jc.b, X64_R8, jit_pack_mem_slow_meta(st));
        } else {
            emit_mov_r32_imm32(&jc.b, X64_R8, jit_pack_slow_meta(st));
        }
        emit_jmp_to(&jc.b, stub_flush_target[s]);
    }

    if (JIT_UNLIKELY(jc.b.overflow || (!is_single_step && jit->tb_alloc_used >= RV_JIT_MAX_TBS))) {
        return 0U;
    }

    return jc.b.pos;
}


static bool x64_backend_init_hart(const aerovm_jit_code_arena_t *arena,
                                  const aerovm_jit_core_abi_t *core_abi,
                                  void *backend_user,
                                  uint32_t *out_trampoline_end,
                                  aerovm_jit_enter_fn *out_enter_fn,
                                  void **out_hart_priv) {
    (void)core_abi;
    (void)backend_user;
    rv64_jit_state_t *jit = (rv64_jit_state_t *)arena->jit_handle;
    jit_emit_trampoline(jit);
    *out_trampoline_end = jit->trampoline_end;
    memcpy(out_enter_fn, &jit->enter_fn, sizeof(*out_enter_fn));
    *out_hart_priv = jit;
    return true;
}

static uint32_t x64_backend_compile_tb(const aerovm_jit_code_arena_t *arena,
                                       void *hart_priv,
                                       void *cpu_ctx,
                                       const aerovm_jit_tb_front_t *front,
                                       uint32_t tb_start_off,
                                       uint32_t tb_buf_cap,
                                       bool is_tier0,
                                       void *backend_user) {
    (void)arena;
    (void)is_tier0;
    (void)backend_user;
    return x64_compile((rv64_jit_state_t *)hart_priv, (aerovm_cpu_t *)cpu_ctx,
                       front, tb_start_off, tb_buf_cap);
}

static void x64_backend_patch_chain(const aerovm_jit_code_arena_t *arena,
                                    void *hart_priv,
                                    uint32_t patch_off,
                                    uint32_t target_off,
                                    void *backend_user) {
    (void)arena;
    (void)backend_user;
    jit_set_chain((rv64_jit_state_t *)hart_priv, patch_off, target_off);
}

static void x64_backend_patch_cross_l1_fallback(const aerovm_jit_code_arena_t *arena,
                                                void *hart_priv,
                                                uint32_t pending_patch_off,
                                                void *backend_user) {
    (void)arena;
    (void)backend_user;
    rv64_jit_state_t *jit = (rv64_jit_state_t *)hart_priv;
    if (jit->chain_l1_cross_off != 0U) {
        jit_set_chain(jit, pending_patch_off + 15U, jit->chain_l1_cross_off);
    }
}

static const aerovm_jit_backend_t k_aerovm_jit_backend_x86_64 = {
    .name                     = "x86_64",
    .host_arch                = "x86_64",
    .description              = "Built-in x86-64 two-pass optimizing DBT (BMI1/BMI2 + AVX/FMA3 + SHA-NI + SoftMMU L1)",
    .max_tb_insns             = 96U,
    .retry_insns              = 1U,
    .max_tb_bytes             = 24576U,
    .supports_tier0           = false,
    .allow_tail_self_loop     = false,
    .tier0_entry_patch_disp   = 0U,
    .init_hart                = x64_backend_init_hart,
    .destroy_hart             = NULL,
    .compile_tb               = x64_backend_compile_tb,
    .patch_chain              = x64_backend_patch_chain,
    .patch_cross_l1_fallback  = x64_backend_patch_cross_l1_fallback,
    .backend_user             = NULL,
};


#endif /* AEROVM_JIT_X64_COMPILE_INL_H */

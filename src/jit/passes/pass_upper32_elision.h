/*
 * Pass 110 (`upper32-elision`): Backward 32-Bit Liveness & Sign-Extension Elision
 */
#ifndef AEROVM_JIT_PASS_UPPER32_ELISION_H
#define AEROVM_JIT_PASS_UPPER32_ELISION_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_upper32_elision(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    if (ctx->count == 0U) return 0U;
    aerovm_jit_opt_ensure_omit_ext(ctx);

    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    uint8_t *omit_ext = ctx->plan->omit_ext;
    bool lazy_traps = ctx->lazy_s32 && ctx->plan->has_s32;
    const uint32_t *s32_before = lazy_traps ? ctx->plan->s32_before : NULL;
    uint32_t need_full = 0xFFFFFFFFU;
    uint32_t elided = 0U;

    for (int i = (int)count - 1; i >= 0; --i) {
        const jit_insn_t *in = &insns[i];
        uint32_t rd = in->rd, rs1 = in->rs1, rs2 = in->rs2;
        switch (in->opcode) {
        case 0x03U: case 0x23U:
            if (lazy_traps) {
                uint32_t src = rs1 ? (1U << rs1) : 0U;
                if (in->jal_link_off == 2U && in->rs3) src |= 1U << in->rs3;
                if (in->opcode == 0x23U && in->f3 == 3U && rs2) src |= 1U << rs2;
                if (in->opcode == 0x03U && rd) need_full &= ~(1U << rd);
                need_full |= src;
            } else {
                need_full = 0xFFFFFFFFU;
            }
            break;
        case 0x2FU: case 0x07U: case 0x27U:
        case 0x53U: case 0x57U: case 0x43U: case 0x47U: case 0x4BU: case 0x4FU:
        case 0x73U:
            need_full = 0xFFFFFFFFU;
            break;
        case 0x13U: case 0x33U: {
            bool narrow = false;
            unsigned f3 = in->f3, f7 = in->f7;
            if (!lazy_traps) {
                if (in->opcode == 0x13U) {
                    narrow = (in->jal_link_off <= 1U) && (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U);
                } else if (f7 == 0U) {
                    narrow = (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U);
                } else if (f7 == 0x20U) {
                    narrow = (f3 != 5U);
                } else if (f7 == 0x01U) {
                    narrow = (f3 == 0U);
                }
            } else {
                if (in->opcode == 0x13U && in->jal_link_off == 0U && f3 == 0U && jit_imm_i(in->insn) == 0) {
                    narrow = true;
                } else if (in->opcode == 0x13U && in->jal_link_off <= 1U && (f3 == 4U || f3 == 6U || f3 == 7U)) {
                    narrow = (rs1 == 0U) ||
                             (s32_before != NULL && ((s32_before[i] >> rs1) & 1U) != 0U);
                } else if (in->opcode == 0x33U && f7 == 0U && (f3 == 4U || f3 == 6U || f3 == 7U)) {
                    bool s1 = (rs1 == 0U) ||
                              (s32_before != NULL && ((s32_before[i] >> rs1) & 1U) != 0U);
                    bool s2 = (rs2 == 0U) ||
                              (s32_before != NULL && ((s32_before[i] >> rs2) & 1U) != 0U);
                    narrow = s1 && s2;
                }
            }
            bool low_only = (rd != 0U) && ((need_full & (1U << rd)) == 0U) && narrow;
            if (rd) need_full &= ~(1U << rd);
            if (!low_only) {
                if (rs1) need_full |= 1U << rs1;
                if (in->opcode == 0x33U && rs2) need_full |= 1U << rs2;
            }
            break;
        }
        case 0x1BU: case 0x3BU: {
            bool zba_full = (in->opcode == 0x3BU && in->f7 == 0x10U &&
                             (in->f3 == 2U || in->f3 == 4U || in->f3 == 6U));
            bool add_uw = (in->opcode == 0x3BU && in->f7 == 0x04U && in->f3 == 0U);
            bool zext_h = (in->opcode == 0x3BU && in->f7 == 0x04U && in->f3 == 4U && in->rs2 == 0U);
            if (zba_full || add_uw) {
                if (rd) need_full &= ~(1U << rd);
                if (rs2) need_full |= 1U << rs2;
            } else if (zext_h) {
                if (rd) need_full &= ~(1U << rd);
            } else {
                uint32_t imm12 = (in->insn >> 20) & 0xFFFU;
                bool bit31_zero =
                    (in->opcode == 0x1BU && in->f3 == 5U && in->f7 == 0x00U && in->rs2 != 0U) ||
                    (in->opcode == 0x1BU && in->f3 == 1U &&
                     (imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U));
                bool omit = (rd != 0U) && (bit31_zero || ((need_full & (1U << rd)) == 0U));
                if (omit) {
                    omit_ext[i] = 1U;
                    elided++;
                }
                if (rd) need_full &= ~(1U << rd);
            }
            break;
        }
        case 0x37U: case 0x17U: case 0x6FU:
            if (rd) need_full &= ~(1U << rd);
            break;
        case 0x67U:
            if (rd) need_full &= ~(1U << rd);
            if (rs1) need_full |= 1U << rs1;
            break;
        case 0x63U:
            if (rs1) need_full |= 1U << rs1;
            if (rs2) need_full |= 1U << rs2;
            need_full = 0xFFFFFFFFU;
            break;
        case 0x0FU:
            break;
        default:
            need_full = 0xFFFFFFFFU;
            break;
        }
    }
    return elided;
}

#endif /* AEROVM_JIT_PASS_UPPER32_ELISION_H */

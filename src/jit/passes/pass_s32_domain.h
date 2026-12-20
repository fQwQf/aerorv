/*
 * Pass 100 (`s32-domain`): Forward Sign-Extended 32-Bit Domain Analysis
 */
#ifndef AEROVM_JIT_PASS_S32_DOMAIN_H
#define AEROVM_JIT_PASS_S32_DOMAIN_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_s32_domain(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    if (!ctx->lazy_s32 || ctx->count == 0U) return 0U;
    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    uint32_t *s32_before = ctx->plan->s32_before;
    uint32_t mask = 0U;

    for (unsigned i = 0U; i < count; ++i) {
        s32_before[i] = mask;
        const jit_insn_t *in = &insns[i];
        uint32_t rd = in->rd, r1 = in->rs1, r2 = in->rs2;
        switch (in->opcode) {
        case 0x1BU:
            if (rd) mask |= 1U << rd;
            break;
        case 0x3BU:
            if (rd) {
                bool non_s32 = (in->f7 == 0x10U && (in->f3 == 2U || in->f3 == 4U || in->f3 == 6U)) ||
                               (in->f7 == 0x04U && in->f3 == 0U);
                if (non_s32) mask &= ~(1U << rd);
                else         mask |= 1U << rd;
            }
            break;
        case 0x13U: {
            bool s32 = false;
            if (in->jal_link_off > 1U) {
                s32 = false;
            } else if (in->f3 == 0U) {
                if (jit_imm_i(in->insn) == 0) s32 = (r1 == 0U) || ((mask >> r1) & 1U);
            } else if (in->f3 == 4U || in->f3 == 6U || in->f3 == 7U) {
                s32 = (r1 == 0U) || ((mask >> r1) & 1U);
            } else if (in->f3 == 5U && ((in->insn >> 26) & 0x3FU) == 0x10U) {
                s32 = (r1 == 0U) || ((mask >> r1) & 1U);
            }
            if (rd) {
                if (s32) mask |= 1U << rd;
                else     mask &= ~(1U << rd);
            }
            break;
        }
        case 0x33U: {
            bool s32 = false;
            if (in->f7 == 0U && (in->f3 == 4U || in->f3 == 6U || in->f3 == 7U)) {
                s32 = ((r1 == 0U) || ((mask >> r1) & 1U)) &&
                      ((r2 == 0U) || ((mask >> r2) & 1U));
            } else if (in->f7 == 0U && in->f3 == 0U && r2 == 0U) {
                s32 = (r1 == 0U) || ((mask >> r1) & 1U);
            }
            if (rd) {
                if (s32) mask |= 1U << rd;
                else     mask &= ~(1U << rd);
            }
            break;
        }
        case 0x37U:
            if (rd) mask |= 1U << rd;
            break;
        case 0x17U: case 0x6FU: case 0x67U:
            if (rd) mask &= ~(1U << rd);
            break;
        case 0x03U:
            if (rd) {
                bool s32 = (in->f3 <= 2U || in->f3 == 4U || in->f3 == 5U);
                if (s32) mask |= 1U << rd;
                else     mask &= ~(1U << rd);
            }
            break;
        case 0x63U: case 0x23U: case 0x0FU:
            break;
        default:
            if (rd) mask &= ~(1U << rd);
            if (JIT_UNLIKELY(in->opcode == 0x73U && in->f3 == 4U && in->rs1 != 0U)) mask &= ~(1U << in->rs1);
            break;
        }
    }
    ctx->plan->has_s32 = true;
    return 1U;
}

#endif /* AEROVM_JIT_PASS_S32_DOMAIN_H */

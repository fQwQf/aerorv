/*
 * Pass 250 (`fuse-int-madd`): `MUL/MULW + ADD/ADDW` -> `JIT_SOP_INT_MADD`
 */
#ifndef OCRISCV_JIT_PASS_FUSE_INT_MADD_H
#define OCRISCV_JIT_PASS_FUSE_INT_MADD_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_fuse_int_madd(ocriscv_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    uint32_t hits = 0U;

    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *add = &insns[i];
        bool w = (add->opcode == 0x3BU);
        if (add->ikind != IKIND_INLINE ||
            (add->opcode != 0x33U && add->opcode != 0x3BU) ||
            add->f3 != 0U || add->f7 != 0U || add->rd == 0U ||
            !jit_ir_is_unclaimed(plan, i))
            continue;
        for (int side = 0; side < 2; ++side) {
            unsigned t = side ? add->rs2 : add->rs1;
            unsigned acc = side ? add->rs1 : add->rs2;
            if (t == 0U || t == acc) continue;
            int j = -1;
            for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
                if (jit_ir_state_at(plan, (unsigned)k) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_ir_writes_gpr(insns, plan, (unsigned)k, t)) {
                    if (jit_ir_is_unclaimed(plan, (unsigned)k) &&
                        in->opcode == (w ? 0x3BU : 0x33U)) j = k;
                    break;
                }
                if (jit_ir_reads_gpr(insns, plan, (unsigned)k, t)) break;
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (j < 0) continue;
            const jit_insn_t *mul = &insns[j];
            if (mul->opcode != (w ? 0x3BU : 0x33U) || mul->f3 != 0U || mul->f7 != 1U ||
                mul->rd != t)
                continue;
            bool ok = true;
            for (unsigned t2 = (unsigned)j + 1U; t2 < i; ++t2) {
                if (jit_ir_state_at(plan, t2) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
                if (jit_ir_writes_gpr(insns, plan, t2, mul->rs1) ||
                    jit_ir_writes_gpr(insns, plan, t2, mul->rs2)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) continue;
            if (add->rd != t && !jit_ir_reg_dead_after(insns, plan, count, i + 1U, t)) continue;

            ocriscv_jit_opt_ensure_state(ctx);
            plan->state[j] = OCRISCV_JIT_IR_DEAD_SKIP;
            ocriscv_jit_opt_emit_superop(ctx, i, OCRISCV_JIT_SOP_INT_MADD,
                                         add->rd, mul->rs1, mul->rs2, (uint8_t)acc,
                                         0U, 0U, w ? 1U : 0U, 0);
            hits++;
            break;
        }
    }
    return hits;
}

#endif /* OCRISCV_JIT_PASS_FUSE_INT_MADD_H */

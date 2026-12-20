/*
 * Pass 210 (`fuse-not-logic`): `XORI -1` + `AND/OR/XOR` -> `JIT_SOP_NOT_LOGIC`
 */
#ifndef AEROVM_JIT_PASS_FUSE_NOT_LOGIC_H
#define AEROVM_JIT_PASS_FUSE_NOT_LOGIC_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_fuse_not_logic(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    uint8_t mask = ctx->caps->not_combine_mask;
    if (mask == 0U) return 0U;

    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    uint32_t hits = 0U;

    for (unsigned i = 0U; i < count; ++i) {
        if (!jit_ir_is_unclaimed(plan, i)) continue;
        const jit_insn_t *ni = &insns[i];
        if (ni->ikind != IKIND_INLINE || ni->opcode != 0x13U || ni->f3 != 4U ||
            ni->jal_link_off != 0U || jit_imm_i(ni->insn) != -1 ||
            ni->rd == 0U || ni->rd == ni->rs1) continue;

        unsigned kmax = i + 4U;
        if (kmax >= count) kmax = count - 1U;
        bool found = false;
        for (unsigned k = i + 1U; k <= kmax && !found; ++k) {
            if (!jit_ir_is_unclaimed(plan, k)) continue;
            const jit_insn_t *cb = &insns[k];
            if (cb->ikind != IKIND_INLINE || cb->opcode != 0x33U || cb->f7 != 0U ||
                cb->rd == 0U || ((mask >> cb->f3) & 1U) == 0U) continue;
            unsigned temp = ni->rd;
            unsigned other;
            if (cb->rs1 == temp && cb->rs2 != temp) other = cb->rs2;
            else if (cb->rs2 == temp && cb->rs1 != temp) other = cb->rs1;
            else continue;
            if (cb->rd != temp && !jit_ir_reg_dead_after(insns, plan, count, k + 1U, temp)) continue;

            bool ok = true;
            for (unsigned t = i + 1U; t < k && ok; ++t) {
                if (jit_ir_state_at(plan, t) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *mid = &insns[t];
                if (!jit_pure_alu(mid)) { ok = false; break; }
                if (jit_ir_reads_gpr(insns, plan, t, temp) ||
                    jit_ir_writes_gpr(insns, plan, t, temp) ||
                    jit_ir_writes_gpr(insns, plan, t, ni->rs1)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) continue;

            aerovm_jit_opt_ensure_state(ctx);
            plan->state[i] = AEROVM_JIT_IR_DEAD_SKIP;
            aerovm_jit_opt_emit_superop(ctx, k, AEROVM_JIT_SOP_NOT_LOGIC,
                                         cb->rd, ni->rs1, (uint8_t)other, 0U,
                                         cb->f3, 0U, 0U, 0);
            hits++;
            found = true;
        }
    }
    return hits;
}

#endif /* AEROVM_JIT_PASS_FUSE_NOT_LOGIC_H */

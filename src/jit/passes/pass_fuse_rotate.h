/*
 * Pass 200 (`fuse-rotate`): Windowed Non-Adjacent 2-Shift + Combine -> `JIT_SOP_ROR`
 */
#ifndef AEROVM_JIT_PASS_FUSE_ROTATE_H
#define AEROVM_JIT_PASS_FUSE_ROTATE_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_fuse_rotate(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    uint32_t hits = 0U;

    for (unsigned i = 0U; i < count; ++i) {
        if (!jit_ir_is_unclaimed(plan, i)) continue;
        const jit_insn_t *sh1 = &insns[i];
        jit_shift_desc_t s1;
        if (!jit_decode_shift(sh1, &s1) || s1.arith) continue;
        if (!sh1->rd || !sh1->rs1 || sh1->rd == sh1->rs1) continue;
        unsigned jmax = (i + 5U < count) ? (i + 5U) : (count - 1U);
        bool found = false;
        for (unsigned j = i + 1U; j <= jmax && !found; ++j) {
            if (!jit_ir_is_unclaimed(plan, j)) continue;
            const jit_insn_t *sh2 = &insns[j];
            jit_shift_desc_t s2;
            if (!jit_decode_shift(sh2, &s2) || s2.arith) continue;
            if (s1.w != s2.w || s1.left == s2.left) continue;
            if (!s1.sh || !s2.sh || s1.sh + s2.sh != (s1.w ? 32U : 64U)) continue;
            if (sh1->rs1 != sh2->rs1) continue;
            if (!sh2->rd || sh1->rd == sh2->rd || sh2->rd == sh2->rs1) continue;
            unsigned kmax = j + 4U;
            if (kmax >= count) kmax = count - 1U;
            for (unsigned k = j + 1U; k <= kmax; ++k) {
                if (!jit_ir_is_unclaimed(plan, k)) continue;
                const jit_insn_t *cb = &insns[k];
                bool cw;
                unsigned cf3;
                /* In RV64I (without Zbb), SLLIW sign-extends bit 31 and SRLIW (1..31)
                 * zero-extends into [63:31] with disjoint set bits, so GCC/Clang combine
                 * 32-bit rotates using 64-bit OR/XOR/ADD (0x33, cw == false) as well as
                 * 32-bit ADDW (0x3B, cw == true). Only 64-bit shifts combined by a 32-bit
                 * ADDW (!s1.w && cw) would truncate bits [63:32] and must be rejected. */
                if (!jit_decode_combine(cb, &cw, &cf3) || (!s1.w && cw)) continue;
                if (!cb->rd) continue;
                bool ops_ok = (cb->rs1 == sh1->rd && cb->rs2 == sh2->rd) ||
                              (cb->rs1 == sh2->rd && cb->rs2 == sh1->rd);
                bool op_ok = (cf3 == 0U && cb->f7 == 0U) || cf3 == 4U || cf3 == 6U;
                if (!ops_ok || !op_ok) continue;

                bool skip1, skip2;
                if (cb->rd == sh1->rd) {
                    skip1 = true;
                    skip2 = jit_ir_reg_dead_after(insns, plan, count, k + 1U, sh2->rd);
                } else if (cb->rd == sh2->rd) {
                    skip2 = true;
                    skip1 = jit_ir_reg_dead_after(insns, plan, count, k + 1U, sh1->rd);
                } else {
                    skip1 = jit_ir_reg_dead_after(insns, plan, count, k + 1U, sh1->rd);
                    skip2 = jit_ir_reg_dead_after(insns, plan, count, k + 1U, sh2->rd);
                    if (!skip1 && !skip2) continue;
                }

                bool ok = true;
                for (unsigned t = i + 1U; t < k && ok; ++t) {
                    if (t == j) continue;
                    if (jit_ir_state_at(plan, t) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                    const jit_insn_t *mid = &insns[t];
                    if (!jit_pure_alu(mid)) { ok = false; break; }
                    if (jit_ir_reads_gpr(insns, plan, t, sh1->rd) ||
                        jit_ir_writes_gpr(insns, plan, t, sh1->rd) ||
                        jit_ir_reads_gpr(insns, plan, t, sh2->rd) ||
                        jit_ir_writes_gpr(insns, plan, t, sh2->rd) ||
                        jit_ir_writes_gpr(insns, plan, t, sh1->rs1)) {
                        ok = false;
                        break;
                    }
                }
                if (!ok) continue;

                aerovm_jit_opt_ensure_state(ctx);
                plan->state[i] = skip1 ? AEROVM_JIT_IR_DEAD_SKIP : AEROVM_JIT_IR_LIVE_TEMP;
                plan->state[j] = skip2 ? AEROVM_JIT_IR_DEAD_SKIP : AEROVM_JIT_IR_LIVE_TEMP;
                aerovm_jit_opt_emit_superop(ctx, k, AEROVM_JIT_SOP_ROR,
                                             cb->rd, sh1->rs1, 0U, 0U,
                                             (uint8_t)(s1.left ? s2.sh : s1.sh), 0U,
                                             s1.w ? 1U : 0U, 0);
                hits++;
                found = true;
                break;
            }
        }
    }
    return hits;
}

#endif /* AEROVM_JIT_PASS_FUSE_ROTATE_H */

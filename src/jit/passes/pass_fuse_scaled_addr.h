/*
 * Pass 220 (`fuse-scaled-addr`): `SLLI 32 + SRLI (32-k) + ADD` -> `JIT_SOP_SCALED_ADDR_UW`
 */
#ifndef OCRISCV_JIT_PASS_FUSE_SCALED_ADDR_H
#define OCRISCV_JIT_PASS_FUSE_SCALED_ADDR_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_fuse_scaled_addr(ocriscv_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    uint8_t max_shift = ctx->caps->max_addr_zext_shift;
    unsigned min_srli = (max_shift <= 32U) ? (32U - (unsigned)max_shift) : 32U;
    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    uint32_t hits = 0U;

    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *add = &insns[i];
        if (add->ikind != IKIND_INLINE || add->opcode != 0x33U || add->f3 != 0U ||
            add->f7 != 0U || add->rd == 0U || !jit_ir_is_unclaimed(plan, i))
            continue;
        for (int side = 0; side < 2; ++side) {
            unsigned sdst = side ? add->rs2 : add->rs1;
            unsigned base = side ? add->rs1 : add->rs2;
            if (sdst == 0U || sdst == base) continue;
            int sj = -1;
            for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
                if (jit_ir_state_at(plan, (unsigned)k) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_ir_writes_gpr(insns, plan, (unsigned)k, sdst)) {
                    if (jit_ir_is_unclaimed(plan, (unsigned)k) &&
                        in->opcode == 0x13U && in->f3 == 5U) sj = k;
                    break;
                }
                if (jit_ir_reads_gpr(insns, plan, (unsigned)k, sdst)) break;
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (sj < 0) continue;
            const jit_insn_t *srli = &insns[sj];
            if ((srli->insn >> 26) != 0U) continue;
            unsigned sh = (srli->insn >> 20) & 0x3FU;
            if (sh < min_srli || sh > 32U) continue;
            unsigned kshift = 32U - sh;
            unsigned tmp = srli->rs1;
            if (tmp == 0U || tmp == srli->rd) continue;

            int p = -1;
            for (int k = sj - 1; k >= 0 && (unsigned)((unsigned)sj - (unsigned)k) <= 8U; --k) {
                if (jit_ir_state_at(plan, (unsigned)k) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_ir_writes_gpr(insns, plan, (unsigned)k, tmp)) {
                    if (jit_ir_is_unclaimed(plan, (unsigned)k) &&
                        in->opcode == 0x13U && in->f3 == 1U) p = k;
                    break;
                }
                if (jit_ir_reads_gpr(insns, plan, (unsigned)k, tmp)) break;
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (p < 0) continue;
            const jit_insn_t *slli = &insns[p];
            if ((slli->insn >> 26) != 0U || ((slli->insn >> 20) & 0x3FU) != 32U ||
                slli->rd != tmp) continue;
            unsigned idx = slli->rs1;
            if (idx == tmp) continue;

            bool ok = true;
            for (unsigned t = (unsigned)p + 1U; t < (unsigned)sj; ++t) {
                if (jit_ir_state_at(plan, t) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *mid = &insns[t];
                if (jit_ir_reads_gpr(insns, plan, t, tmp) ||
                    jit_state_observing(mid) || !jit_pure_alu(mid)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) continue;
            for (unsigned t = (unsigned)p + 1U; t < i; ++t) {
                if (t == (unsigned)sj) continue;
                if (jit_ir_state_at(plan, t) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *mid = &insns[t];
                if (jit_state_observing(mid) || !jit_pure_alu(mid)) { ok = false; break; }
                if (jit_ir_writes_gpr(insns, plan, t, idx) && t != (unsigned)sj) {
                    ok = false;
                    break;
                }
            }
            if (!ok) continue;

            bool skip_srli = (add->rd == sdst) ||
                             jit_ir_reg_dead_after(insns, plan, count, i + 1U, sdst);
            if (sdst == idx && !skip_srli) continue;
            if (skip_srli && sdst == idx) {
                for (unsigned t = (unsigned)sj + 1U; t < i; ++t) {
                    if (jit_ir_reads_gpr(insns, plan, t, idx)) { ok = false; break; }
                }
                if (!ok) continue;
            }
            bool skip_slli = skip_srli &&
                             jit_ir_reg_dead_after(insns, plan, count, (unsigned)sj + 1U, tmp);

            ocriscv_jit_opt_ensure_state(ctx);
            plan->state[p] = skip_slli ? OCRISCV_JIT_IR_DEAD_SKIP : OCRISCV_JIT_IR_LIVE_TEMP;
            plan->state[sj] = skip_srli ? OCRISCV_JIT_IR_DEAD_SKIP : OCRISCV_JIT_IR_LIVE_TEMP;
            ocriscv_jit_opt_emit_superop(ctx, i, OCRISCV_JIT_SOP_SCALED_ADDR_UW,
                                         add->rd, (uint8_t)base, (uint8_t)idx, 0U,
                                         (uint8_t)kshift, 0U, 0U, 0);

            int pi = -1;
            for (int k = p - 1; k >= 0 && (unsigned)((unsigned)p - (unsigned)k) <= 8U; --k) {
                if (jit_ir_state_at(plan, (unsigned)k) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_ir_writes_gpr(insns, plan, (unsigned)k, idx)) {
                    if (jit_ir_is_unclaimed(plan, (unsigned)k) &&
                        (in->opcode == 0x1BU || in->opcode == 0x3BU)) pi = k;
                    break;
                }
                if (jit_ir_reads_gpr(insns, plan, (unsigned)k, idx)) break;
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (pi >= 0 && insns[pi].rd == idx && base != idx &&
                (add->rd == idx || jit_ir_reg_dead_after(insns, plan, count, i + 1U, idx))) {
                bool only_low = true;
                for (unsigned t = (unsigned)pi + 1U; t < i; ++t) {
                    if (t == (unsigned)p || t == (unsigned)sj) continue;
                    if (jit_ir_state_at(plan, t) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
                    if (jit_ir_reads_gpr(insns, plan, t, idx) ||
                        jit_ir_writes_gpr(insns, plan, t, idx)) {
                        only_low = false;
                        break;
                    }
                }
                if (only_low) {
                    ocriscv_jit_opt_ensure_omit_ext(ctx);
                    plan->omit_ext[pi] = 1U;
                }
            }
            hits++;
            break;
        }
    }
    return hits;
}

#endif /* OCRISCV_JIT_PASS_FUSE_SCALED_ADDR_H */

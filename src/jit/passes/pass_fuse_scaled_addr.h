/*
 * Pass 220 (`fuse-scaled-addr`): `SLLI 32 + SRLI (32-k) + ADD` -> `JIT_SOP_SCALED_ADDR_UW`
 *
 * Supports both distinct-temp (`slli t0, idx, 32; srli t1, t0, 32-k`) and in-place
 * temp (`slli t0, idx, 32; srli t0, t0, 32-k`, standard GCC 14 RV64 codegen), as well
 * as multi-use sharing across 2+ `add base_m, t` consumers in the same TB (promoting
 * `srli` and `slli` from `LIVE_TEMP` to `DEAD_SKIP` once all consumers fuse).
 */
#ifndef AEROVM_JIT_PASS_FUSE_SCALED_ADDR_H
#define AEROVM_JIT_PASS_FUSE_SCALED_ADDR_H

#include "jit_pass_helpers.h"

static inline bool jit_ir_can_share_shift(const jit_opt_plan_t *plan, unsigned idx) {
    uint8_t st = jit_ir_state_at(plan, idx);
    return st == AEROVM_JIT_IR_NORMAL || st == AEROVM_JIT_IR_LIVE_TEMP;
}

static inline uint32_t jit_pass_run_fuse_scaled_addr(aerovm_jit_opt_ctx_t *ctx, void *user) {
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
            for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 12U; --k) {
                if (jit_ir_state_at(plan, (unsigned)k) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_ir_writes_gpr(insns, plan, (unsigned)k, sdst)) {
                    if (jit_ir_can_share_shift(plan, (unsigned)k) &&
                        in->opcode == 0x13U && in->f3 == 5U && in->jal_link_off == 0U) {
                        sj = k;
                    }
                    break;
                }
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (sj < 0) continue;
            const jit_insn_t *srli = &insns[sj];
            if ((srli->insn >> 26) != 0U) continue;
            unsigned sh = (srli->insn >> 20) & 0x3FU;
            if (sh < min_srli || sh > 32U) continue;
            unsigned kshift = 32U - sh;
            unsigned tmp = srli->rs1;
            if (tmp == 0U) continue;

            int p = -1;
            for (int k = sj - 1; k >= 0 && (unsigned)((unsigned)sj - (unsigned)k) <= 8U; --k) {
                if (jit_ir_state_at(plan, (unsigned)k) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_ir_writes_gpr(insns, plan, (unsigned)k, tmp)) {
                    if (jit_ir_can_share_shift(plan, (unsigned)k) &&
                        in->opcode == 0x13U && in->f3 == 1U && in->jal_link_off == 0U) {
                        p = k;
                    }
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
                if (jit_ir_state_at(plan, t) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *mid = &insns[t];
                if (jit_ir_reads_gpr(insns, plan, t, tmp) ||
                    jit_ir_writes_gpr(insns, plan, t, tmp) ||
                    jit_state_observing(mid) || !jit_pure_alu(mid)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) continue;
            for (unsigned t = (unsigned)p + 1U; t < i; ++t) {
                if (t == (unsigned)sj) continue;
                if (jit_ir_state_at(plan, t) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *mid = &insns[t];
                if (jit_state_observing(mid) || !jit_pure_alu(mid)) { ok = false; break; }
                if (jit_ir_writes_gpr(insns, plan, t, idx) && t != (unsigned)sj) {
                    ok = false;
                    break;
                }
            }
            if (!ok) continue;

            if (sdst == idx) {
                /* If `srli` overwrote `idx`, `srli` MUST become DEAD_SKIP immediately! */
                if (jit_ir_state_at(plan, (unsigned)sj) != AEROVM_JIT_IR_NORMAL) continue;
                bool can_kill_srli = (add->rd == sdst) ||
                                     jit_ir_reg_dead_after(insns, plan, count, i + 1U, sdst);
                if (!can_kill_srli) continue;
                for (unsigned t = (unsigned)sj + 1U; t < i; ++t) {
                    if (jit_ir_reads_gpr(insns, plan, t, idx)) { ok = false; break; }
                }
                if (!ok) continue;
            }

            aerovm_jit_opt_ensure_state(ctx);
            aerovm_jit_opt_emit_superop(ctx, i, AEROVM_JIT_SOP_SCALED_ADDR_UW,
                                         add->rd, (uint8_t)base, (uint8_t)idx, 0U,
                                         (uint8_t)kshift, 0U, 0U, 0);

            bool skip_srli = (sdst == idx) || jit_ir_reg_dead_after(insns, plan, count, (unsigned)sj + 1U, sdst);
            plan->state[sj] = skip_srli ? AEROVM_JIT_IR_DEAD_SKIP : AEROVM_JIT_IR_LIVE_TEMP;
            bool skip_slli = skip_srli &&
                             jit_ir_reg_dead_after(insns, plan, count, (unsigned)p + 1U, tmp);
            plan->state[p] = skip_slli ? AEROVM_JIT_IR_DEAD_SKIP : AEROVM_JIT_IR_LIVE_TEMP;

            int pi = -1;
            for (int k = p - 1; k >= 0 && (unsigned)((unsigned)p - (unsigned)k) <= 8U; --k) {
                if (jit_ir_state_at(plan, (unsigned)k) == AEROVM_JIT_IR_DEAD_SKIP) continue;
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
                    if (jit_ir_state_at(plan, t) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                    if (plan->has_state && plan->state[t] == AEROVM_JIT_IR_SUPEROP_HEAD &&
                        plan->sop[t].kind == AEROVM_JIT_SOP_SCALED_ADDR_UW &&
                        plan->sop[t].src1 == idx && plan->sop[t].src0 != idx &&
                        plan->sop[t].dst != idx) {
                        continue;
                    }
                    if (jit_ir_reads_gpr(insns, plan, t, idx) ||
                        jit_ir_writes_gpr(insns, plan, t, idx)) {
                        only_low = false;
                        break;
                    }
                }
                if (only_low) {
                    aerovm_jit_opt_ensure_omit_ext(ctx);
                    plan->omit_ext[pi] = 1U;
                }
            }
            hits++;
            break;
        }
    }
    return hits;
}

#endif /* AEROVM_JIT_PASS_FUSE_SCALED_ADDR_H */

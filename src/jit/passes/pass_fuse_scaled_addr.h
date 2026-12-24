/*
 * Pass 220 (`fuse-scaled-addr`):
 *   1. RV64I `SLLI 32 + SRLI (32-k) + ADD/SHnADD` -> `JIT_SOP_SCALED_ADDR_UW`
 *   2. RV64-Zba `ZEXT.W` & LoongArch64 `BSTRPICK.D(31,0)` + `ADD.D / SH{1..3}ADD / ALSL.D(sa2=0..2)`
 *      -> `JIT_SOP_SCALED_ADDR_UW`
 *
 * Supports distinct-temp, in-place temp, multi-use sharing across 2+ consumers in the
 * same TB (promoting temporaries from `LIVE_TEMP` to `DEAD_SKIP` once all consumers fuse),
 * and upstream 32-bit producer `MOVSXD`/`SXTW` elision (`omit_ext`).
 */
#ifndef AEROVM_JIT_PASS_FUSE_SCALED_ADDR_H
#define AEROVM_JIT_PASS_FUSE_SCALED_ADDR_H

#include "jit_pass_helpers.h"

static inline bool jit_ir_can_share_shift(const jit_opt_plan_t *plan, unsigned idx) {
    uint8_t st = jit_ir_state_at(plan, idx);
    return st == AEROVM_JIT_IR_NORMAL || st == AEROVM_JIT_IR_LIVE_TEMP;
}

static inline bool jit_ir_is_zext_w(const jit_insn_t *in) {
    return in->ikind == IKIND_INLINE && in->opcode == 0x3BU &&
           in->f3 == 0U && in->rs2 == 0U && in->f7 == 0x04U &&
           in->jal_link_off == 0U;
}

static inline void jit_scaled_addr_try_omit_upstream_ext(aerovm_jit_opt_ctx_t *ctx,
                                                         int prod_anchor,
                                                         unsigned skip_a,
                                                         unsigned skip_b,
                                                         unsigned consumer_i,
                                                         unsigned add_rd,
                                                         unsigned base,
                                                         unsigned idx) {
    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    int pi = -1;
    for (int k = prod_anchor - 1; k >= 0 && (unsigned)((unsigned)prod_anchor - (unsigned)k) <= 8U; --k) {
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
        (add_rd == idx || jit_ir_reg_dead_after(insns, plan, count, consumer_i + 1U, idx))) {
        bool only_low = true;
        for (unsigned t = (unsigned)pi + 1U; t < consumer_i; ++t) {
            if (t == skip_a || t == skip_b) continue;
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
}

static inline uint32_t jit_pass_run_fuse_scaled_addr(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    uint8_t max_shift = ctx->caps->max_addr_zext_shift;
    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    uint32_t hits = 0U;

    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *add = &insns[i];
        if (add->ikind != IKIND_INLINE || add->opcode != 0x33U || add->jal_link_off != 0U ||
            add->rd == 0U || !jit_ir_is_unclaimed(plan, i))
            continue;

        bool is_plain_add = (add->f3 == 0U && add->f7 == 0U);
        bool is_shnadd    = (add->f7 == 0x10U &&
                             (add->f3 == 2U || add->f3 == 4U || add->f3 == 6U));
        if (!is_plain_add && !is_shnadd) continue;

        unsigned add_shift = is_shnadd ? ((unsigned)add->f3 >> 1) : 0U;
        if (add_shift > (unsigned)max_shift) continue;
        unsigned rem_max_shift = (unsigned)max_shift - add_shift;
        unsigned min_srli = (rem_max_shift <= 32U) ? (32U - rem_max_shift) : 32U;

        /* For SH{1..3}ADD / ALSL.D, only rs1 (side == 0) is the shifted index operand. */
        int max_side = is_plain_add ? 2 : 1;
        for (int side = 0; side < max_side; ++side) {
            unsigned sdst = side ? add->rs2 : add->rs1;
            unsigned base = side ? add->rs1 : add->rs2;
            if (sdst == 0U || sdst == base) continue;

            int sj = -1;
            bool sj_is_zext_w = false;
            for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 12U; --k) {
                if (jit_ir_state_at(plan, (unsigned)k) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_ir_writes_gpr(insns, plan, (unsigned)k, sdst)) {
                    if (jit_ir_can_share_shift(plan, (unsigned)k)) {
                        if (in->opcode == 0x13U && in->f3 == 5U && in->jal_link_off == 0U) {
                            sj = k;
                            sj_is_zext_w = false;
                        } else if (jit_ir_is_zext_w(in)) {
                            sj = k;
                            sj_is_zext_w = true;
                        }
                    }
                    break;
                }
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (sj < 0) continue;

            /* Path A: 2-instruction ZEXT.W / LA64 BSTRPICK.D(31,0) + ADD / SH{1..3}ADD / ALSL.D */
            if (sj_is_zext_w) {
                const jit_insn_t *zext = &insns[sj];
                unsigned idx = zext->rs1;
                if (idx == 0U) continue;
                bool ok = true;
                for (unsigned t = (unsigned)sj + 1U; t < i; ++t) {
                    if (jit_ir_state_at(plan, t) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                    const jit_insn_t *mid = &insns[t];
                    if (jit_state_observing(mid) || !jit_pure_alu(mid) ||
                        jit_ir_writes_gpr(insns, plan, t, idx)) {
                        ok = false;
                        break;
                    }
                }
                if (!ok) continue;
                if (jit_ir_state_at(plan, (unsigned)sj) != AEROVM_JIT_IR_NORMAL) continue;
                bool can_kill_zext = (add->rd == sdst) ||
                                     jit_ir_reg_dead_after(insns, plan, count, i + 1U, sdst);
                if (!can_kill_zext) continue;
                for (unsigned t = (unsigned)sj + 1U; t < i; ++t) {
                    if (jit_ir_state_at(plan, t) == AEROVM_JIT_IR_DEAD_SKIP) continue;
                    if (jit_ir_reads_gpr(insns, plan, t, sdst)) { ok = false; break; }
                }
                if (!ok) continue;
                aerovm_jit_opt_ensure_state(ctx);
                aerovm_jit_opt_emit_superop(ctx, i, AEROVM_JIT_SOP_SCALED_ADDR_UW,
                                             add->rd, (uint8_t)base, (uint8_t)idx, 0U,
                                             (uint8_t)add_shift, 0U, 0U, 0);
                plan->state[sj] = AEROVM_JIT_IR_DEAD_SKIP;
                jit_scaled_addr_try_omit_upstream_ext(ctx, sj, (unsigned)sj, (unsigned)sj,
                                                      i, add->rd, base, idx);
                hits++;
                break;
            }

            /* Path B: 3-instruction SLLI 32 + SRLI (32-k) + ADD / SH{1..3}ADD */
            const jit_insn_t *srli = &insns[sj];
            if ((srli->insn >> 26) != 0U) continue;
            unsigned sh = (srli->insn >> 20) & 0x3FU;
            if (sh < min_srli || sh > 32U) continue;
            unsigned kshift = (32U - sh) + add_shift;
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

            jit_scaled_addr_try_omit_upstream_ext(ctx, p, (unsigned)p, (unsigned)sj,
                                                  i, add->rd, base, idx);
            hits++;
            break;
        }
    }
    return hits;
}

#endif /* AEROVM_JIT_PASS_FUSE_SCALED_ADDR_H */

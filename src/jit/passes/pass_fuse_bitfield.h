/*
 * Pass 230 (`fuse-bitfield`): Right-Shift + `ANDI (2^w - 1)` -> `JIT_SOP_BITFIELD_EXT`
 */
#ifndef AEROVM_JIT_PASS_FUSE_BITFIELD_H
#define AEROVM_JIT_PASS_FUSE_BITFIELD_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_fuse_bitfield(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    uint32_t hits = 0U;

    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *andi = &insns[i];
        /* Keep `i + 1U >= count` so a fall-through TB's final instruction is
         * never marked DEAD_SKIP before the TB-end fall-through chain exit. */
        if (andi->ikind != IKIND_INLINE || andi->opcode != 0x13U || andi->f3 != 7U ||
            andi->jal_link_off > 1U ||
            andi->rd == 0U || andi->rs1 == 0U || !jit_ir_is_unclaimed(plan, i) ||
            i + 1U >= count)
            continue;
        {
            const jit_insn_t *nx = &insns[i + 1U];
            if (nx->ikind == IKIND_INLINE && nx->opcode == 0x63U &&
                (nx->f3 == 0U || nx->f3 == 1U) &&
                ((nx->rs1 == andi->rd && nx->rs2 == 0U) ||
                 (nx->rs2 == andi->rd && nx->rs1 == 0U)))
                continue; /* preserve ANDI + BEQ/BNE zero-test flag fusion */
        }
        int64_t imm = (andi->jal_link_off != 0U) ? (int64_t)((andi->insn >> 20) & 0xFFFU) : jit_imm_i(andi->insn);
        if (imm <= 0 || imm >= 2048) continue;
        unsigned mask = (unsigned)imm;
        if ((mask & (mask + 1U)) != 0U) continue;
        unsigned width = (unsigned)__builtin_ctz(mask + 1U);
        if (width == 0U || width > 11U) continue;

        int j = -1;
        for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
            if (jit_ir_state_at(plan, (unsigned)k) == AEROVM_JIT_IR_DEAD_SKIP) continue;
            const jit_insn_t *in = &insns[k];
            if (in->ikind != IKIND_INLINE) break;
            if (jit_ir_writes_gpr(insns, plan, (unsigned)k, andi->rs1)) {
                if (jit_ir_is_unclaimed(plan, (unsigned)k) &&
                    (in->opcode == 0x13U || in->opcode == 0x1BU)) j = k;
                break;
            }
            if (jit_ir_reads_gpr(insns, plan, (unsigned)k, andi->rs1)) break;
            if (jit_state_observing(in) || !jit_pure_alu(in)) break;
        }
        if (j < 0) continue;
        const jit_insn_t *sh = &insns[j];
        bool w = (sh->opcode == 0x1BU);
        if ((!w && sh->opcode != 0x13U) || sh->f3 != 5U) continue;
        unsigned top6 = sh->insn >> 26;
        if (top6 != 0U && top6 != 0x10U) continue;
        unsigned shamt = (sh->insn >> 20) & (w ? 31U : 63U);
        unsigned shwidth = w ? 32U : 64U;
        if (shamt == 0U || shamt + width > shwidth) continue;

        bool ok = true;
        for (unsigned t = (unsigned)j + 1U; t < i; ++t) {
            if (jit_ir_state_at(plan, t) == AEROVM_JIT_IR_DEAD_SKIP) continue;
            const jit_insn_t *mid = &insns[t];
            if (jit_state_observing(mid) || !jit_pure_alu(mid)) { ok = false; break; }
            if (jit_ir_reads_gpr(insns, plan, t, sh->rd) ||
                jit_ir_writes_gpr(insns, plan, t, sh->rd)) { ok = false; break; }
            if (andi->rd != sh->rd &&
                (jit_ir_reads_gpr(insns, plan, t, andi->rd) ||
                 jit_ir_writes_gpr(insns, plan, t, andi->rd))) {
                ok = false;
                break;
            }
        }
        if (!ok) continue;
        if (andi->rd != sh->rd &&
            !jit_ir_reg_dead_after(insns, plan, count, i + 1U, sh->rd)) continue;

        aerovm_jit_opt_ensure_state(ctx);
        plan->state[i] = AEROVM_JIT_IR_DEAD_SKIP;
        aerovm_jit_opt_emit_superop(ctx, (unsigned)j, AEROVM_JIT_SOP_BITFIELD_EXT,
                                     andi->rd, sh->rs1, 0U, 0U,
                                     (uint8_t)shamt, (uint8_t)width,
                                     w ? 1U : 0U, 0);
        hits++;
    }
    return hits;
}

#endif /* AEROVM_JIT_PASS_FUSE_BITFIELD_H */

/*
 * Pass 240 (`fuse-width-ext`): `SLLI(k) + SRLI/SRAI(k)` -> `JIT_SOP_WIDTH_EXT`
 */
#ifndef OCRISCV_JIT_PASS_FUSE_WIDTH_EXT_H
#define OCRISCV_JIT_PASS_FUSE_WIDTH_EXT_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_fuse_width_ext(ocriscv_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    uint64_t ext_zero_mask = ctx->caps->ext_zero_mask;
    uint64_t ext_sign_mask = ctx->caps->ext_sign_mask;
    if (ext_zero_mask == 0ULL && ext_sign_mask == 0ULL) return 0U;

    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    uint32_t hits = 0U;

    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *sh2 = &insns[i];
        if (sh2->ikind != IKIND_INLINE || sh2->rd == 0U || sh2->rs1 == 0U ||
            !jit_ir_is_unclaimed(plan, i))
            continue;
        if (sh2->opcode != 0x13U && sh2->opcode != 0x1BU) continue;
        bool w = (sh2->opcode == 0x1BU);
        if (sh2->f3 != 5U) continue;
        unsigned top6 = sh2->insn >> 26;
        if (top6 != 0U && top6 != 0x10U) continue;
        bool arith = (top6 == 0x10U);
        unsigned sh = (sh2->insn >> 20) & (w ? 31U : 63U);
        unsigned wbits = w ? 32U : 64U;
        if (sh == 0U || sh >= wbits) continue;
        unsigned width = wbits - sh;
        uint64_t allowed = arith ? ext_sign_mask : ext_zero_mask;
        if (width >= 64U || ((allowed >> width) & 1ULL) == 0ULL) continue;

        unsigned tmp = sh2->rs1;
        int j = -1;
        for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
            if (jit_ir_state_at(plan, (unsigned)k) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
            const jit_insn_t *in = &insns[k];
            if (in->ikind != IKIND_INLINE) break;
            if (jit_ir_writes_gpr(insns, plan, (unsigned)k, tmp)) {
                if (jit_ir_is_unclaimed(plan, (unsigned)k) &&
                    in->opcode == (w ? 0x1BU : 0x13U) && in->f3 == 1U &&
                    (in->insn >> 26) == 0U &&
                    ((in->insn >> 20) & (w ? 31U : 63U)) == sh)
                    j = k;
                break;
            }
            if (jit_ir_reads_gpr(insns, plan, (unsigned)k, tmp)) break;
            if (jit_state_observing(in) || !jit_pure_alu(in)) break;
        }
        if (j < 0) continue;
        const jit_insn_t *sh1 = &insns[j];
        unsigned src = sh1->rs1;

        bool ok = true;
        for (unsigned t = (unsigned)j + 1U; t < i; ++t) {
            if (jit_ir_state_at(plan, t) == OCRISCV_JIT_IR_DEAD_SKIP) continue;
            const jit_insn_t *mid = &insns[t];
            if (jit_state_observing(mid) || !jit_pure_alu(mid)) { ok = false; break; }
            if (jit_ir_reads_gpr(insns, plan, t, tmp) ||
                jit_ir_writes_gpr(insns, plan, t, tmp) ||
                jit_ir_writes_gpr(insns, plan, t, src)) {
                ok = false;
                break;
            }
        }
        if (!ok) continue;
        if (tmp != sh2->rd && !jit_ir_reg_dead_after(insns, plan, count, i + 1U, tmp)) continue;

        ocriscv_jit_opt_ensure_state(ctx);
        plan->state[j] = OCRISCV_JIT_IR_DEAD_SKIP;
        ocriscv_jit_opt_emit_superop(ctx, i, OCRISCV_JIT_SOP_WIDTH_EXT,
                                     sh2->rd, (uint8_t)src, 0U, 0U,
                                     (uint8_t)width, 0U,
                                     arith ? 1U : 0U, 0);
        hits++;
    }
    return hits;
}

#endif /* OCRISCV_JIT_PASS_FUSE_WIDTH_EXT_H */

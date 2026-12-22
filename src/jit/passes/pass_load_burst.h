/*
 * Pass 300 (`coalesce-load-burst`): Same-Base Contiguous Load SoftMMU Coalescing
 *
 * Shared across RISC-V 64 (`LB/LH/LW/LD/LBU/LHU/LWU`) and LoongArch64
 * (`LD.{B,H,W,D,BU,HU,WU}`, `LDPTR.{W,D}`), feeding both x86-64 and AArch64.
 */
#ifndef AEROVM_JIT_PASS_LOAD_BURST_H
#define AEROVM_JIT_PASS_LOAD_BURST_H

#include "jit_pass_helpers.h"

static inline bool jit_is_coalesceable_load(const jit_insn_t *in) {
    return in->ikind == IKIND_INLINE &&
           in->opcode == 0x03U &&
           in->f3 <= 6U &&
           (in->jal_link_off == 0U || (in->jal_link_off & 0xC000U) == 0x4000U);
}

static inline uint32_t jit_pass_run_load_burst(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    const jit_insn_t *insns = ctx->insns;
    unsigned count = ctx->count;
    jit_opt_plan_t *plan = ctx->plan;
    if (count < 2U) return 0U;

    if (!plan->has_burst) {
        memset(plan->burst, 0, count * sizeof(plan->burst[0]));
        plan->has_burst = true;
    }

    uint32_t bursts = 0U;
    unsigned i = 0U;
    while (i + 1U < count) {
        const jit_insn_t *h = &insns[i];
        if (jit_ir_state_at(plan, i) == AEROVM_JIT_IR_DEAD_SKIP ||
            !jit_is_coalesceable_load(h) ||
            h->rs1 == 0U || h->rd == h->rs1) {
            i++;
            continue;
        }
        uint8_t base = h->rs1;
        int32_t d0 = jit_ld_imm_in(h);
        int32_t w0 = (h->f3 == 0U || h->f3 == 4U) ? 1 :
                     (h->f3 == 1U || h->f3 == 5U) ? 2 :
                     (h->f3 == 2U || h->f3 == 6U) ? 4 : 8;
        int32_t min_off = d0;
        int32_t max_last = d0 + w0 - 1;
        unsigned len = 1U;
        while (i + len < count && len < 12U) {
            const jit_insn_t *nx = &insns[i + len];
            if (jit_ir_state_at(plan, i + len) == AEROVM_JIT_IR_DEAD_SKIP ||
                !jit_is_coalesceable_load(nx) || nx->rs1 != base) {
                break;
            }
            int32_t dk = jit_ld_imm_in(nx);
            int32_t wk = (nx->f3 == 0U || nx->f3 == 4U) ? 1 :
                         (nx->f3 == 1U || nx->f3 == 5U) ? 2 :
                         (nx->f3 == 2U || nx->f3 == 6U) ? 4 : 8;
            int32_t nmin = (dk < min_off) ? dk : min_off;
            int32_t nmax = (dk + wk - 1 > max_last) ? (dk + wk - 1) : max_last;
            if ((nmax - nmin) >= 4096) {
                break;
            }
            min_off = nmin;
            max_last = nmax;
            len++;
            if (nx->rd == base) {
                break;
            }
        }
        if (len >= 2U) {
            plan->burst[i].len = (uint8_t)len;
            plan->burst[i].base = base;
            plan->burst[i].min_off = (int16_t)min_off;
            plan->burst[i].span = (uint16_t)(max_last - min_off + 1);
            for (unsigned m = 1U; m < len; ++m) {
                plan->burst[i + m].member = 1U;
            }
            bursts++;
            i += len;
        } else {
            i++;
        }
    }
    return bursts;
}

#endif /* AEROVM_JIT_PASS_LOAD_BURST_H */

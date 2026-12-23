/*
 * Shared Stateless Instruction Trait & Post-Rewrite IR Dataflow Helpers
 * for AeroVM Pluggable Pass-1.5 Optimization Passes.
 */
#ifndef AEROVM_JIT_PASS_HELPERS_H
#define AEROVM_JIT_PASS_HELPERS_H

#include "../jit_ir.h"
#include <string.h>

typedef struct {
    bool     w;
    bool     left;
    bool     arith;
    unsigned sh;
} jit_shift_desc_t;

static inline void aerovm_jit_opt_ensure_state(aerovm_jit_opt_ctx_t *ctx) {
    if (!ctx->plan->has_state) {
        memset(ctx->plan->state, 0, ctx->count);
        ctx->plan->has_state = true;
    }
}

static inline void aerovm_jit_opt_ensure_omit_ext(aerovm_jit_opt_ctx_t *ctx) {
    if (!ctx->plan->has_omit_ext) {
        memset(ctx->plan->omit_ext, 0, ctx->count);
        ctx->plan->has_omit_ext = true;
    }
}

static inline void aerovm_jit_opt_emit_superop(aerovm_jit_opt_ctx_t *ctx,
                                                unsigned idx,
                                                uint8_t kind, uint8_t dst,
                                                uint8_t src0, uint8_t src1, uint8_t src2,
                                                uint8_t imm0, uint8_t imm1, uint8_t flags,
                                                int32_t simm32) {
    aerovm_jit_opt_ensure_state(ctx);
    ctx->plan->state[idx] = AEROVM_JIT_IR_SUPEROP_HEAD;
    aerovm_jit_superop_t *s = &ctx->plan->sop[idx];
    s->kind = kind;
    s->dst = dst;
    s->src0 = src0;
    s->src1 = src1;
    s->src2 = src2;
    s->imm0 = imm0;
    s->imm1 = imm1;
    s->flags = flags;
    s->simm32 = simm32;
    ctx->plan->has_any_superop = true;
}

static inline uint8_t jit_ir_state_at(const jit_opt_plan_t *plan, unsigned idx) {
    return plan->has_state ? plan->state[idx] : AEROVM_JIT_IR_NORMAL;
}

static inline bool jit_ir_is_unclaimed(const jit_opt_plan_t *plan, unsigned idx) {
    return !plan->has_state || plan->state[idx] == AEROVM_JIT_IR_NORMAL;
}

static inline bool jit_opt_insn_has_superop(const jit_opt_plan_t *plan, unsigned idx) {
    return plan->has_state && plan->state[idx] != AEROVM_JIT_IR_NORMAL;
}

static inline bool jit_decode_shift(const jit_insn_t *in, jit_shift_desc_t *out) {
    if (in->ikind != IKIND_INLINE || in->jal_link_off != 0U) return false;
    if (in->opcode != 0x13U && in->opcode != 0x1BU) return false;
    if (in->f3 != 1U && in->f3 != 5U) return false;
    bool w = (in->opcode == 0x1BU);
    unsigned f6 = (in->insn >> 26) & 0x3FU;
    if (w && ((in->insn >> 25) & 1U)) return false;
    unsigned sh = (in->insn >> 20) & (w ? 31U : 63U);
    if (in->f3 == 1U) {
        if (f6 != 0U) return false;
        out->left = true;
        out->arith = false;
    } else {
        if (f6 == 0U) {
            out->left = false;
            out->arith = false;
        } else if (f6 == 0x10U) {
            out->left = false;
            out->arith = true;
        } else {
            return false;
        }
    }
    out->w = w;
    out->sh = sh;
    return true;
}

static inline bool jit_decode_combine(const jit_insn_t *in, bool *w, unsigned *f3) {
    if (in->ikind != IKIND_INLINE || in->jal_link_off != 0U) return false;
    if (in->opcode != 0x33U && in->opcode != 0x3BU) return false;
    *w = (in->opcode == 0x3BU);
    *f3 = in->f3;
    if (in->f3 == 0U) return in->f7 == 0U || in->f7 == 0x20U;
    if (*w) return false;
    if (in->f3 == 4U || in->f3 == 6U || in->f3 == 7U) return in->f7 == 0U;
    return false;
}

static inline bool jit_state_observing(const jit_insn_t *in) {
    switch (in->opcode) {
    case 0x03U: case 0x23U: case 0x2FU: case 0x07U: case 0x27U:
    case 0x53U: case 0x57U: case 0x43U: case 0x47U: case 0x4BU: case 0x4FU:
    case 0x73U:
        return true;
    default:
        return false;
    }
}

static inline bool jit_pure_alu(const jit_insn_t *in) {
    if (in->ikind != IKIND_INLINE) return false;
    switch (in->opcode) {
    case 0x13U: case 0x17U: case 0x1BU: case 0x33U: case 0x37U: case 0x3BU:
        return true;
    default:
        return false;
    }
}

static inline bool jit_reads_gpr(const jit_insn_t *in, unsigned g) {
    switch (in->opcode) {
    case 0x13U: case 0x1BU: return in->rs1 == g;
    case 0x33U: case 0x3BU: return in->rs1 == g || in->rs2 == g;
    case 0x03U: return in->rs1 == g || (in->jal_link_off == 2U && in->rs3 == g);
    case 0x67U: return in->rs1 == g;
    case 0x23U: return in->rs1 == g || in->rs2 == g || (in->jal_link_off == 2U && in->rs3 == g);
    case 0x2FU: case 0x63U: return in->rs1 == g || in->rs2 == g;
    case 0x37U: case 0x17U: case 0x6FU: return false;
    default: return true;
    }
}

static inline bool jit_writes_gpr(const jit_insn_t *in, unsigned g) {
    switch (in->opcode) {
    case 0x37U: case 0x17U: case 0x6FU:
    case 0x13U: case 0x1BU: case 0x33U: case 0x3BU:
        return in->rd == g;
    default:
        return false;
    }
}

/* Post-rewrite IR GPR dataflow queries: transparently respect `DEAD_SKIP` and
 * `SUPEROP_HEAD` from ANY upstream pass (built-in or external plugin) without
 * cross-pass side-array coupling. */
static inline bool jit_ir_reads_gpr(const jit_insn_t *insns, const jit_opt_plan_t *plan,
                                    unsigned idx, unsigned g) {
    if (g == 0U) return false;
    if (plan != NULL && plan->has_state) {
        uint8_t st = plan->state[idx];
        if (st == AEROVM_JIT_IR_DEAD_SKIP) return false;
        if (st == AEROVM_JIT_IR_SUPEROP_HEAD) {
            const jit_superop_t *s = &plan->sop[idx];
            return s->src0 == g || s->src1 == g || s->src2 == g;
        }
    }
    return jit_reads_gpr(&insns[idx], g);
}

static inline bool jit_ir_writes_gpr(const jit_insn_t *insns, const jit_opt_plan_t *plan,
                                     unsigned idx, unsigned g) {
    if (g == 0U) return false;
    if (plan != NULL && plan->has_state) {
        uint8_t st = plan->state[idx];
        if (st == AEROVM_JIT_IR_DEAD_SKIP) return false;
        if (st == AEROVM_JIT_IR_SUPEROP_HEAD) {
            return plan->sop[idx].dst == g;
        }
    }
    return jit_writes_gpr(&insns[idx], g);
}

static inline bool jit_reg_dead_after(const jit_insn_t *insns, unsigned count,
                                      unsigned start, unsigned g) {
    if (g == 0U) return true;
    for (unsigned k = start; k < count; ++k) {
        const jit_insn_t *in = &insns[k];
        if (in->ikind != IKIND_INLINE) return false;
        if (jit_reads_gpr(in, g)) return false;
        if (jit_state_observing(in)) return false;
        if (in->opcode == 0x63U || in->opcode == 0x67U ||
            (in->opcode == 0x6FU && !in->is_inlined_jal)) return false;
        if (jit_writes_gpr(in, g)) return true;
    }
    return false;
}

static inline bool jit_ir_reg_dead_after(const jit_insn_t *insns, const jit_opt_plan_t *plan,
                                         unsigned count, unsigned start, unsigned g) {
    if (g == 0U) return true;
    for (unsigned k = start; k < count; ++k) {
        if (plan != NULL && plan->has_state && plan->state[k] == AEROVM_JIT_IR_DEAD_SKIP) {
            continue;
        }
        const jit_insn_t *in = &insns[k];
        if (in->ikind != IKIND_INLINE) return false;
        if (jit_ir_reads_gpr(insns, plan, k, g)) return false;
        if (jit_state_observing(in)) return false;
        if (in->opcode == 0x63U || in->opcode == 0x67U ||
            (in->opcode == 0x6FU && !in->is_inlined_jal)) return false;
        if (jit_ir_writes_gpr(insns, plan, k, g)) return true;
    }
    return false;
}


static inline bool jit_is_coalesceable_mem(const jit_insn_t *in, bool is_store) {
    if (in->ikind != IKIND_INLINE) return false;
    if (!(in->jal_link_off == 0U || (in->jal_link_off & 0xC000U) == 0x4000U)) return false;
    return is_store ? (in->opcode == 0x23U && in->f3 <= 3U)
                    : (in->opcode == 0x03U && in->f3 <= 6U);
}

static inline int32_t jit_mem_access_bytes(const jit_insn_t *in, bool is_store) {
    if (is_store) return 1 << in->f3;
    return (in->f3 == 0U || in->f3 == 4U) ? 1 :
           (in->f3 == 1U || in->f3 == 5U) ? 2 :
           (in->f3 == 2U || in->f3 == 6U) ? 4 : 8;
}

static inline uint32_t jit_pass_coalesce_mem_burst(aerovm_jit_opt_ctx_t *ctx,
                                                   bool is_store,
                                                   unsigned max_burst_len) {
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
            !jit_is_coalesceable_mem(h, is_store) ||
            h->rs1 == 0U || (!is_store && h->rd == h->rs1)) {
            i++;
            continue;
        }
        uint8_t base = h->rs1;
        int32_t d0 = is_store ? jit_st_imm_in(h) : jit_ld_imm_in(h);
        int32_t w0 = jit_mem_access_bytes(h, is_store);
        int32_t min_off = d0;
        int32_t max_last = d0 + w0 - 1;
        unsigned len = 1U;
        while (i + len < count && len < max_burst_len) {
            const jit_insn_t *nx = &insns[i + len];
            if (jit_ir_state_at(plan, i + len) == AEROVM_JIT_IR_DEAD_SKIP ||
                !jit_is_coalesceable_mem(nx, is_store) || nx->rs1 != base) {
                break;
            }
            int32_t dk = is_store ? jit_st_imm_in(nx) : jit_ld_imm_in(nx);
            int32_t wk = jit_mem_access_bytes(nx, is_store);
            int32_t nmin = (dk < min_off) ? dk : min_off;
            int32_t nmax = (dk + wk - 1 > max_last) ? (dk + wk - 1) : max_last;
            if ((nmax - nmin) >= 4096) {
                break;
            }
            min_off = nmin;
            max_last = nmax;
            len++;
            if (!is_store && nx->rd == base) {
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

#endif /* AEROVM_JIT_PASS_HELPERS_H */

/*
 * AeroVM JIT Host-Independent Register Slot Planner, Spin-Poll Analyzer & Constant Flow
 *
 * Shared across `x86_64`, `aarch64`, and external JIT backend plugins:
 *   1. `jit_select_top_k_regs`: Bitmask-driven O(popcount) top-K hot register selector.
 *   2. `jit_analyze_pure_poll_spin_loop`: Compiler-proven invariant memory-polling spin detector.
 *   3. `jit_const_flow_t`: Non-adjacent TB-wide compile-time ABS & PC-relative value tracker.
 */
#ifndef AEROVM_JIT_REGALLOC_PLAN_H
#define AEROVM_JIT_REGALLOC_PLAN_H

#include "jit_ir.h"
#include <string.h>

static inline unsigned jit_select_top_k_regs(const uint16_t *score, uint32_t cand_mask,
                                             uint16_t min_score, unsigned max_slots,
                                             bool skip_zero_reg, uint8_t *out_regs) {
    unsigned nsel = 0U;
    uint32_t cand = skip_zero_reg ? (cand_mask & ~1U) : cand_mask;
    while (nsel < max_slots && cand != 0U) {
        uint32_t m = cand;
        int best_g = -1;
        uint16_t best_sc = 0U;
        while (m != 0U) {
            int g = __builtin_ctz(m);
            m &= m - 1U;
            uint16_t sc = score[g];
            if (sc >= min_score && sc > best_sc) {
                best_sc = sc;
                best_g = g;
            }
        }
        if (best_g < 0) {
            break;
        }
        cand &= ~(1U << best_g);
        out_regs[nsel++] = (uint8_t)best_g;
    }
    return nsel;
}

static inline bool jit_analyze_pure_poll_spin_loop(const jit_insn_t *insns, uint16_t count,
                                                   bool tb_writes_fp) {
    if (count == 0U || count > 10U || tb_writes_fp) {
        return false;
    }
    uint32_t rbw_mask = 0U, wr_mask = 0U;
    bool has_ld = false;
    for (uint16_t pi = 0U; pi < count; pi++) {
        const jit_insn_t *pin = &insns[pi];
        if (pin->ikind != IKIND_INLINE) return false;
        uint32_t pop = pin->opcode;
        if (pop == 0x23U || pop == 0x27U || pop == 0x2FU ||
            pop == 0x73U || pop == 0x07U || pop == 0x57U) {
            return false;
        }
        if (pop == 0x03U) has_ld = true;
        if (pin->rs1 != 0U && (wr_mask & (1U << pin->rs1)) == 0U) rbw_mask |= (1U << pin->rs1);
        if (pin->rs2 != 0U && (wr_mask & (1U << pin->rs2)) == 0U &&
            (pop == 0x33U || pop == 0x3BU || pop == 0x63U)) {
            rbw_mask |= (1U << pin->rs2);
        }
        if (pin->rd != 0U && pop != 0x63U) {
            wr_mask |= (1U << pin->rd);
        }
    }
    return has_ld && (rbw_mask & wr_mask) == 0U;
}

enum {
    JIT_CF_NONE  = 0U,
    JIT_CF_ABS   = 1U,
    JIT_CF_PCREL = 2U,
};

typedef struct jit_const_flow {
    uint8_t  kind[32];
    uint64_t val[32];
} jit_const_flow_t;

static inline void jit_cf_init(jit_const_flow_t *cf) {
    memset(cf, 0, sizeof(*cf));
    cf->kind[0] = JIT_CF_ABS;
    cf->val[0]  = 0ULL;
}

static inline void jit_cf_kill(jit_const_flow_t *cf, uint32_t rd) {
    if (rd != 0U && rd < 32U) {
        cf->kind[rd] = JIT_CF_NONE;
    }
}

static inline void jit_cf_set_abs(jit_const_flow_t *cf, uint32_t rd, uint64_t v) {
    if (rd != 0U && rd < 32U) {
        cf->kind[rd] = JIT_CF_ABS;
        cf->val[rd]  = v;
    }
}

static inline void jit_cf_set_pcrel(jit_const_flow_t *cf, uint32_t rd, uint64_t target_va) {
    if (rd != 0U && rd < 32U) {
        cf->kind[rd] = JIT_CF_PCREL;
        cf->val[rd]  = target_va;
    }
}

#endif /* AEROVM_JIT_REGALLOC_PLAN_H */

/*
 * AeroVM JIT Shared Rewritable Micro-Array IR, Target Capabilities & Plan
 *
 * Bridges Pass-1 frontend decoding/tracing, the pluggable Pass-1.5 optimization
 * pass pipeline (`src/jit/passes/`), the loop idiom registry, and static/dynamic
 * ISA codegen backends (`x86_64`, `aarch64`, and external `.so`/`.dll` plugins).
 */
#ifndef AEROVM_JIT_IR_H
#define AEROVM_JIT_IR_H

#include "../aerovm_jit.h"
#include "aerovm_plugin.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * RISC-V Immediate Decode & CPU Context Offset Helpers
 * ========================================================================== */

static inline int32_t jit_sign_extend32(uint32_t val, int bits) {
    uint32_t mask = 1U << (bits - 1);
    return (int32_t)((val ^ mask) - mask);
}

static inline int32_t jit_imm_i(uint32_t insn) {
    return jit_sign_extend32(insn >> 20, 12);
}

static inline int32_t jit_imm_s(uint32_t insn) {
    uint32_t raw = ((insn >> 7) & 0x1FU) | (((insn >> 25) & 0x7FU) << 5);
    return jit_sign_extend32(raw, 12);
}

static inline int64_t jit_imm_b(uint32_t insn) {
    uint32_t raw = (((insn >> 31) & 1U) << 12) | (((insn >> 7) & 1U) << 11) |
                   (((insn >> 25) & 0x3FU) << 5) | (((insn >> 8) & 0xFU) << 1);
    return (int64_t)jit_sign_extend32(raw, 13);
}

static inline int64_t jit_imm_j(uint32_t insn) {
    uint32_t raw = (((insn >> 31) & 1U) << 20) | (((insn >> 12) & 0xFFU) << 12) |
                   (((insn >> 20) & 1U) << 11) | (((insn >> 21) & 0x3FFU) << 1);
    return (int64_t)jit_sign_extend32(raw, 21);
}

static inline int64_t jit_br_imm_in(const aerovm_jit_insn_t *in) {
    return __builtin_expect(in->jal_link_off == 7U, 0)
               ? (int64_t)(int32_t)in->insn
               : jit_imm_b(in->insn);
}

static inline int64_t jit_jal_imm_in(const aerovm_jit_insn_t *in) {
    return __builtin_expect(!in->is_inlined_jal && in->jal_link_off == 7U, 0)
               ? (int64_t)(int32_t)in->insn
               : jit_imm_j(in->insn);
}

static inline int32_t jit_jalr_imm_in(const aerovm_jit_insn_t *in) {
    return __builtin_expect(in->jal_link_off == 7U, 0)
               ? (int32_t)in->insn
               : jit_imm_i(in->insn);
}

static inline int32_t jit_ld_imm_in(const aerovm_jit_insn_t *in) {
    return __builtin_expect((in->jal_link_off & 0xC000U) == 0x4000U, 0)
               ? (int32_t)(int16_t)(uint16_t)((in->jal_link_off & 0x3FFFU) << 2)
               : jit_imm_i(in->insn);
}

static inline int32_t jit_st_imm_in(const aerovm_jit_insn_t *in) {
    return __builtin_expect((in->jal_link_off & 0xC000U) == 0x4000U, 0)
               ? (int32_t)(int16_t)(uint16_t)((in->jal_link_off & 0x3FFFU) << 2)
               : jit_imm_s(in->insn);
}

static inline int32_t rv_reg_off(uint32_t reg) {
    return (int32_t)(reg * 8U);
}

static inline int32_t rv_freg_off(uint32_t freg) {
    return (int32_t)(offsetof(aerovm_cpu_t, fregs) + freg * 8U);
}

static inline int32_t rv_vreg_off(uint32_t v) {
    return (int32_t)(offsetof(aerovm_cpu_t, vregs) + (size_t)v * 16U);
}

static inline bool jit_vec_decode_vtype(uint64_t vtype, uint32_t *out_sew_shift,
                                        int32_t *out_lmul_s, uint32_t *out_vlmax,
                                        uint32_t *out_nreg) {
    if ((vtype & ~0xFFULL) != 0ULL) {
        return false;
    }
    uint32_t vlmul = (uint32_t)(vtype & 0x7ULL);
    uint32_t vsew  = (uint32_t)((vtype >> 3) & 0x7ULL);
    if (vlmul == 4U || vsew > 3U) {
        return false;
    }
    int32_t lmul_s = ((vlmul & 4U) != 0U) ? ((int32_t)vlmul - 8) : (int32_t)vlmul;
    if (lmul_s < (int32_t)vsew - 3) {
        return false;
    }
    *out_sew_shift = vsew;
    *out_lmul_s = lmul_s;
    *out_vlmax = 1U << (uint32_t)(4 + lmul_s - (int32_t)vsew);
    *out_nreg = (lmul_s > 0) ? (1U << (uint32_t)lmul_s) : 1U;
    return true;
}

static inline int jit_vec_width_to_eew_shift(uint32_t width) {
    if (width == 0U) return 0;
    if (width == 5U) return 1;
    if (width == 6U) return 2;
    if (width == 7U) return 3;
    return -1;
}

static inline bool jit_vec_aligned_group(uint32_t reg, uint32_t nreg) {
    return (reg & (nreg - 1U)) == 0U && (reg + nreg) <= 32U;
}

/* ============================================================================
 * Translation Block Flags & Unified Rewritable IR Aliases
 * ========================================================================== */

#define TB_FLAG_MPRV          (1U << 2)
#define TB_FLAG_SUM           (1U << 3)
#define TB_FLAG_MXR           (1U << 4)
#define TB_FLAG_SV39          (1U << 7)
#define TB_FLAG_FP_ON         (1U << 8)
#define TB_FLAG_FRM_SHIFT     9U
#define TB_FLAG_TIME_OK       (1U << 12)
#define TB_FLAG_TSR           (1U << 13)
#define TB_FLAG_TVM           (1U << 14)
#define TB_FLAG_ECALL_U_DELEG (1U << 15)
#define TB_FLAG_TW            (1U << 16)
#define TB_FLAG_CLINT_TICK    (1U << 17)
/* Bit 18 is reserved for TB_FLAG_LA64 / TB_FLAG_RAW_FP32;
 * bits 0..19 pack into x86-64 (flags << 12) | page_off. */
#define TB_FLAG_RAW_FP32      (1U << 18)
#define TB_FLAG_VS_ON         (1U << 19)

/* Canonical IR instruction extension tags (`aerovm_jit_insn_t::jal_link_off` when `!is_inlined_jal`) */
enum {
    JIT_IR_EXT_NONE          = 0U,
    JIT_IR_EXT_ZIMM12        = 1U,      /* 12-bit zero-extended ALU immediate */
    JIT_IR_EXT_MEM_INDEXED   = 2U,      /* Indexed load/store `rs1 + rs3` */
    JIT_IR_EXT_INSERT_HI32   = 3U,      /* Insert 20-bit imm into [51:32], zero [63:52] */
    JIT_IR_EXT_INSERT_HI52   = 4U,      /* Insert 12-bit imm into [63:52], keep [51:0] */
    JIT_IR_EXT_PCREL_PAGE4K  = 5U,      /* 4K-page-aligned PC base `(pc & ~0xFFF) + imm` */
    JIT_IR_EXT_BF_PICK       = 6U,      /* Bitfield extract `[msb:lsb]` */
    JIT_IR_EXT_DIRECT_SIMM32 = 7U,      /* Signed 32-bit branch/jump offset in `in->insn` */
    JIT_IR_EXT_PCREL_SIMM32  = 8U,      /* `pc + (int32_t)in->insn` */
    JIT_IR_EXT_ADD_HI16      = 9U,      /* `rs1 + (int32_t)(insn & 0xFFFF0000U)` */
    JIT_IR_EXT_BYTESWAP_VEC  = 10U,     /* Sub-word byte/halfword swap */
    JIT_IR_EXT_CPU_ID_READ   = 11U,     /* Architectural CPU feature word lookup */
    JIT_IR_EXT_MEM_DISP14_W4 = 0x4000U, /* Word-aligned 16-bit displacement `LDPTR/STPTR` */

    JIT_SYS_INLINE_ESTAT_SYNC = 0x8000U,
    JIT_SYS_INLINE_SYSCALL    = 0x8001U,
    JIT_SYS_INLINE_EXCRET     = 0x8002U,
    JIT_SYS_INLINE_MOVCF2GR   = 0x8003U,
    JIT_SYS_INLINE_MOVGR2CF   = 0x8004U,
    JIT_SYS_INLINE_MOVFCSR2GR = 0x8005U,
    JIT_SYS_INLINE_TICLR_WR   = 0x8006U,
    JIT_SYS_INLINE_TICLR_XCHG = 0x8007U,
    JIT_SYS_INLINE_IDLE_HINT  = 0x800DU,
};

static inline bool jit_tb_fp32_nan_boxed(uint32_t tb_flags) {
    return (tb_flags & TB_FLAG_RAW_FP32) == 0U;
}

static inline bool jit_tb_sc_returns_one_on_ok(uint32_t tb_flags) {
    return (tb_flags & TB_FLAG_RAW_FP32) != 0U;
}

static inline bool jit_tb_has_scq_reservation(uint32_t tb_flags) {
    return (tb_flags & TB_FLAG_RAW_FP32) != 0U;
}

static inline bool jit_tb_rdtime_adds_cntc(uint32_t tb_flags) {
    return (tb_flags & TB_FLAG_RAW_FP32) != 0U;
}

static inline int64_t jit_ir_pcrel_imm(const aerovm_jit_insn_t *in) {
    return __builtin_expect(in->jal_link_off == JIT_IR_EXT_PCREL_SIMM32, 0)
               ? (int64_t)(int32_t)in->insn
               : (int64_t)(int32_t)(in->insn & 0xFFFFF000U);
}

static inline uint64_t jit_ir_pcrel_base(const aerovm_jit_insn_t *in) {
    return __builtin_expect(in->jal_link_off == JIT_IR_EXT_PCREL_PAGE4K, 0)
               ? (in->pc & ~0xFFFULL)
               : in->pc;
}

static inline int32_t jit_ir_pcrel_page_off(const aerovm_jit_insn_t *in) {
    int64_t page_adj = __builtin_expect(in->jal_link_off == JIT_IR_EXT_PCREL_PAGE4K, 0)
                           ? 0LL
                           : (int64_t)in->page_off;
    return (int32_t)(jit_ir_pcrel_imm(in) + page_adj);
}

static inline bool jit_ir_eval_branch_const(uint32_t f3, uint64_t a, uint64_t b) {
    switch (f3) {
        case 0U: return a == b;
        case 1U: return a != b;
        case 4U: return (int64_t)a <  (int64_t)b;
        case 5U: return (int64_t)a >= (int64_t)b;
        case 6U: return a <  b;
        case 7U: return a >= b;
        default: return false;
    }
}

static inline uint32_t jit_compute_flags(const aerovm_cpu_t *ctx) {
    if (__builtin_expect(ctx->arch == AEROVM_ARCH_LOONGARCH64, 0)) {
        return aerovm_la64_jit_compute_flags(ctx);
    }
    int priv = ctx->privilege & 3;
    uint32_t f = (uint32_t)priv;
    uint64_t ms = ctx->mstatus;
    if (ms & RV_MSTATUS_MPRV) f |= TB_FLAG_MPRV;
    if (ms & RV_MSTATUS_SUM)  f |= TB_FLAG_SUM;
    if (ms & RV_MSTATUS_MXR)  f |= TB_FLAG_MXR;
    if (ms & RV_MSTATUS_TSR)  f |= TB_FLAG_TSR;
    if (ms & RV_MSTATUS_TVM)  f |= TB_FLAG_TVM;
    if (ms & RV_MSTATUS_TW)   f |= TB_FLAG_TW;
    f |= (uint32_t)(((ms & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT) << 5);
    if (rv64_satp_mode_is_paged((uint32_t)((ctx->satp >> 60) & 0xFULL))) {
        f |= TB_FLAG_SV39;
    }
    if ((ms & RV_MSTATUS_FS_MASK) != RV_MSTATUS_FS_OFF) {
        f |= TB_FLAG_FP_ON;
    }
    if ((ms & RV_MSTATUS_VS_MASK) != RV_MSTATUS_VS_OFF) {
        f |= TB_FLAG_VS_ON;
    }
    f |= (((ctx->fcsr >> 5) & 0x7U) << TB_FLAG_FRM_SHIFT);
    if (ctx->jit_clint_ticking != 0U) {
        f |= TB_FLAG_CLINT_TICK;
    }
    {
        bool time_ok = (priv == RV_PRIV_M) ||
                       (priv == RV_PRIV_S && (ctx->mcounteren & 2ULL) != 0ULL) ||
                       (priv == RV_PRIV_U && (ctx->mcounteren & 2ULL) != 0ULL &&
                        (ctx->scounteren & 2ULL) != 0ULL);
        if (time_ok) {
            f |= TB_FLAG_TIME_OK;
        }
    }
    if (priv == RV_PRIV_U && (ctx->medeleg & (1ULL << RV_CAUSE_ECALL_U)) != 0ULL &&
        ctx->stvec != 0ULL) {
        f |= TB_FLAG_ECALL_U_DELEG;
    }
    return f;
}

static inline uint32_t jit_eff_rm(uint32_t rm_field, uint32_t flags) {
    return (rm_field == 7U) ? ((flags >> TB_FLAG_FRM_SHIFT) & 0x7U) : rm_field;
}

enum {
    IKIND_INLINE     = AEROVM_IKIND_INLINE,
    IKIND_FP_MID     = AEROVM_IKIND_FP_MID,
    IKIND_SYS_HELPER = AEROVM_IKIND_SYS_HELPER,
    IKIND_ILLEGAL    = AEROVM_IKIND_ILLEGAL,
    IKIND_VEC_MID    = AEROVM_IKIND_VEC_MID,
};

enum {
    SLOW_KIND_IRQ_CHECK = 0,
    SLOW_KIND_LD        = 1,
    SLOW_KIND_ST        = 2,
    SLOW_KIND_AMO       = 3,
    SLOW_KIND_VEC       = 4,
};

#define JIT_MAX_SLOW_STUBS 96

typedef aerovm_jit_insn_t        jit_insn_t;
typedef aerovm_jit_superop_t     jit_superop_t;
typedef aerovm_jit_load_burst_t  jit_load_burst_t;
typedef aerovm_jit_target_caps_t jit_target_caps_t;
typedef aerovm_jit_opt_plan_t    jit_opt_plan_t;
typedef aerovm_jit_tb_front_t    jit_tb_front_t;

#endif /* AEROVM_JIT_IR_H */

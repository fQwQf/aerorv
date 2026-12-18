/*
 * OC-RISC-V JIT Shared Micro-Array IR, Target Capabilities & Optimization Plan
 *
 * Defines the architecture-independent representation between Pass-1 frontend
 * decoding/tracing and Pass-2 ISA-specific lowering (x86-64 and AArch64).
 */
#ifndef OCRISCV_JIT_IR_H
#define OCRISCV_JIT_IR_H

#include "../ocriscv_jit.h"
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

static inline int32_t rv_reg_off(uint32_t reg) {
    return (int32_t)(reg * 8U);
}

static inline int32_t rv_freg_off(uint32_t freg) {
    return (int32_t)(offsetof(rv64_cpu_t, fregs) + freg * 8U);
}

static inline int32_t rv_vreg_off(uint32_t v) {
    return (int32_t)(offsetof(rv64_cpu_t, vregs) + (size_t)v * 16U);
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
 * Translation Block Flags & Decoded Instruction Micro-Array
 * ========================================================================== */

/* TB flag bit layout (ALL bits are invariant across JIT-translated ops; fits in 20 bits):
 *   bits 0..1  : ctx->privilege (0=U, 1=S, 3=M)
 *   bit  2     : mstatus.MPRV
 *   bit  3     : mstatus.SUM
 *   bit  4     : mstatus.MXR
 *   bits 5..6  : mstatus.MPP (0..3)
 *   bit  7     : Sv39 enabled in satp ((satp >> 60) == 8)
 *   bit  8     : FP enabled ((mstatus & FS_MASK) != 0)
 *   bits 9..11 : FP dynamic rounding mode frm ((fcsr >> 5) & 7)
 *   bit  12    : CSR_TIME readable inline (counteren permits)
 *   bit  13    : mstatus.TSR (trap SRET in S-mode)
 *   bit  14    : mstatus.TVM (trap SFENCE.VMA / SATP in S-mode)
 *   bit  15    : Delegated U-mode ECALL inline eligible
 *   bit  16    : mstatus.TW (trap WFI in S-mode)
 *   bit  17    : CLINT actively ticking (jit_clint_ticking != 0)
 *   bit  18    : Single-step / budget-tail TB (TB_FLAG_SINGLE_STEP)
 *   bit  19    : Vector enabled ((mstatus & VS_MASK) != 0)
 */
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
#define TB_FLAG_SINGLE_STEP   (1U << 18)
#define TB_FLAG_VS_ON         (1U << 19)

static inline uint32_t jit_compute_flags(const rv64_cpu_t *ctx) {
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
    IKIND_INLINE     = 0,
    IKIND_FP_MID     = 1,
    IKIND_SYS_HELPER = 2,
    IKIND_ILLEGAL    = 3,
    IKIND_VEC_MID    = 4
};

enum {
    SLOW_KIND_IRQ_CHECK = 0,
    SLOW_KIND_LD        = 1,
    SLOW_KIND_ST        = 2,
    SLOW_KIND_AMO       = 3,
    SLOW_KIND_VEC       = 4
};

#define JIT_MAX_SLOW_STUBS 96

typedef struct {
    uint64_t pc;
    uint32_t insn;
    uint16_t page_off;     /* offset within cur_va_page (0..0xFFE) */
    uint16_t jal_link_off; /* offset within cur_va_page for inlined JAL link */
    uint8_t  len;
    uint8_t  opcode;
    uint8_t  rd, rs1, rs2, rs3;
    uint8_t  f3, f7;
    uint8_t  ikind;        /* IKIND_INLINE / IKIND_FP_MID / IKIND_SYS_HELPER / IKIND_ILLEGAL / IKIND_VEC_MID */
    bool     is_inlined_jal;
} jit_insn_t;

/* Pass-1 Frontend summary passed uniformly to backend translators. */
typedef struct {
    const jit_insn_t *insns;
    uint16_t count;
    uint64_t start_pc;
    uint64_t cur_pc;
    uint64_t page_base_va;
    uint32_t ram_page_4k;
    uint32_t flags;
    bool     ended_with_term;
    bool     is_cross_page_tb;
    bool     is_self_loop;
    bool     is_single_step;
    bool     tb_uses_fp_flags;
    bool     tb_writes_fp;
    bool     has_slow_before_first_fp_write;
    uint16_t *gpr_score;
    const bool *gpr_written;
    const uint16_t *fpr_d_score;
    const bool *fpr_d_written;
    const bool *fpr_used_s;
} jit_tb_front_t;

/* ============================================================================
 * Backend Target Capability Descriptor & Pass-1.5 Super-Op Annotations
 * ========================================================================== */

typedef struct {
    uint64_t ext_zero_mask;       /* bit w (1..63): single-insn zero-extract of low w bits */
    uint64_t ext_sign_mask;       /* bit w (1..63): single-insn sign-extract of low w bits */
    uint8_t  not_combine_mask;    /* bit f3 (4=XNOR, 6=ORN, 7=ANDN) */
    uint8_t  max_addr_zext_shift; /* max k for base + (zext32(idx) << k) */
    bool     has_ror;             /* non-adjacent 2-shift + combine -> ROR */
    bool     has_addr_zext;       /* SLLI 32 + SRLI (32-k) + ADD -> zext scaled add */
    bool     has_bitfield_extract;/* SRLI/SRAI + ANDI mask -> bitfield extract */
    bool     has_int_madd;        /* MUL/MULW + ADD/ADDW -> MADD */
    bool     has_load_burst;      /* coalesce contiguous same-base 0x03 loads */
} jit_target_caps_t;

typedef struct { uint8_t valid, src, sh, w; } jit_rot_fuse_t;
typedef struct { uint8_t valid, src, other, op; } jit_not_fuse_t;
typedef struct { uint8_t valid, idx, base, shift; } jit_addr_fuse_t;
typedef struct { uint8_t valid, src, dst, shift, width, w; } jit_bf_fuse_t;
typedef struct { uint8_t valid, src, width, arith; } jit_ext_fuse_t;
typedef struct { uint8_t valid, a, b, acc, w; } jit_madd_fuse_t;

/* Contiguous same-base integer GPR load burst (`len >= 2` at burst head):
 * one single SoftMMU bounds/tag check validates `[base + min_off .. base + max_last]`
 * within a single 4 KiB page and emits `len` direct `[host_min + rel_off]` loads. */
typedef struct {
    uint8_t  len;      /* >= 2 at burst head, 0 otherwise */
    uint8_t  member;   /* 1 for non-head members covered by an earlier burst head */
    uint8_t  base;     /* shared rs1 (1..31) */
    int16_t  min_off;  /* minimum byte offset from base */
    uint16_t span;     /* (max_last - min_off + 1), in 1..4096 */
} jit_load_burst_t;

typedef struct {
    uint32_t         s32_before[RV_JIT_MAX_TB_INSNS];
    uint8_t          omit_ext[RV_JIT_MAX_TB_INSNS];
    uint8_t          skip[RV_JIT_MAX_TB_INSNS]; /* 0=normal, 1=omit dead temp, 2=live temp reserved */
    jit_rot_fuse_t   rot[RV_JIT_MAX_TB_INSNS];
    jit_not_fuse_t   notf[RV_JIT_MAX_TB_INSNS];
    jit_addr_fuse_t  af[RV_JIT_MAX_TB_INSNS];
    jit_bf_fuse_t    bf[RV_JIT_MAX_TB_INSNS];
    jit_ext_fuse_t   extf[RV_JIT_MAX_TB_INSNS];
    jit_madd_fuse_t  madd[RV_JIT_MAX_TB_INSNS];
    jit_load_burst_t burst[RV_JIT_MAX_TB_INSNS];
    uint32_t         load_clobber_mask; /* GPRs written by 0x03 loads inside this TB */
    bool             has_s32;
    bool             has_omit_ext;
    bool             has_skip;
    bool             has_rot;
    bool             has_notf;
    bool             has_af;
    bool             has_bf;
    bool             has_extf;
    bool             has_madd;
    bool             has_burst;
    bool             has_any_superop;
} jit_opt_plan_t;

#endif /* OCRISCV_JIT_IR_H */

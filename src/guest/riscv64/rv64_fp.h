#ifndef AEROVM_CORE_FP_H
#define AEROVM_CORE_FP_H

/* ============================================================================
 * RV64C Compressed Instruction Expander (Exact CompressedDecoder.java Parity)
 * ========================================================================== */

RV_INLINE uint32_t enc_r(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t f7) {
    return ((f7 & 0x7FU) << 25) | ((rs2 & 0x1FU) << 20) | ((rs1 & 0x1FU) << 15) |
           ((f3 & 0x7U) << 12) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_i(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t imm12) {
    return ((imm12 & 0xFFFU) << 20) | ((rs1 & 0x1FU) << 15) |
           ((f3 & 0x7U) << 12) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_s(uint32_t op, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t imm12) {
    return (((imm12 >> 5) & 0x7FU) << 25) | ((rs2 & 0x1FU) << 20) |
           ((rs1 & 0x1FU) << 15) | ((f3 & 0x7U) << 12) | ((imm12 & 0x1FU) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_b(uint32_t op, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t imm13) {
    return (((imm13 >> 12) & 0x1U) << 31) | (((imm13 >> 5) & 0x3FU) << 25) |
           ((rs2 & 0x1FU) << 20) | ((rs1 & 0x1FU) << 15) | ((f3 & 0x7U) << 12) |
           (((imm13 >> 1) & 0xFU) << 8) | (((imm13 >> 11) & 0x1U) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_u(uint32_t op, uint32_t rd, uint32_t imm32) {
    return (imm32 & 0xFFFFF000U) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_j(uint32_t op, uint32_t rd, uint32_t imm21) {
    return (((imm21 >> 20) & 0x1U) << 31) | (((imm21 >> 1) & 0x3FFU) << 21) |
           (((imm21 >> 11) & 0x1U) << 20) | (((imm21 >> 12) & 0xFFU) << 12) |
           ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

bool rv64_expand_compressed(uint32_t insn16, uint32_t *out_insn) {
    uint32_t insn = insn16 & 0xFFFFU;
    uint32_t quad = insn & 0x3U;
    uint32_t f3 = (insn >> 13) & 0x7U;

    if (quad == 0U) {
        uint32_t rdp = 8U + ((insn >> 2) & 0x7U);
        uint32_t rs1p = 8U + ((insn >> 7) & 0x7U);
        switch (f3) {
            case 0: {
                uint32_t nzuimm = (((insn >> 11) & 0x3U) << 4) | (((insn >> 7) & 0xFU) << 6) |
                                  (((insn >> 6) & 0x1U) << 2) | (((insn >> 5) & 0x1U) << 3);
                if (nzuimm == 0U) return false;
                *out_insn = enc_i(0x13U, rdp, 0U, 2U, nzuimm);
                return true;
            }
            case 1: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 5) & 0x3U) << 6);
                *out_insn = enc_i(0x07U, rdp, 3U, rs1p, uimm);
                return true;
            }
            case 2: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 6) & 0x1U) << 2) |
                                (((insn >> 5) & 0x1U) << 6);
                *out_insn = enc_i(0x03U, rdp, 2U, rs1p, uimm);
                return true;
            }
            case 3: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 5) & 0x3U) << 6);
                *out_insn = enc_i(0x03U, rdp, 3U, rs1p, uimm);
                return true;
            }
            case 5: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 5) & 0x3U) << 6);
                *out_insn = enc_s(0x27U, 3U, rs1p, rdp, uimm);
                return true;
            }
            case 6: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 6) & 0x1U) << 2) |
                                (((insn >> 5) & 0x1U) << 6);
                *out_insn = enc_s(0x23U, 2U, rs1p, rdp, uimm);
                return true;
            }
            case 7: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 5) & 0x3U) << 6);
                *out_insn = enc_s(0x23U, 3U, rs1p, rdp, uimm);
                return true;
            }
            default:
                return false;
        }
    }

    if (quad == 1U) {
        uint32_t rd = (insn >> 7) & 0x1FU;
        uint32_t bit12 = (insn >> 12) & 0x1U;
        switch (f3) {
            case 0: {
                uint32_t imm = (uint32_t)sign_extend32((bit12 << 5) | ((insn >> 2) & 0x1FU), 6);
                *out_insn = enc_i(0x13U, rd, 0U, rd, imm);
                return true;
            }
            case 1: {
                if (rd == 0U) return false;
                uint32_t imm = (uint32_t)sign_extend32((bit12 << 5) | ((insn >> 2) & 0x1FU), 6);
                *out_insn = enc_i(0x1BU, rd, 0U, rd, imm);
                return true;
            }
            case 2: {
                uint32_t imm = (uint32_t)sign_extend32((bit12 << 5) | ((insn >> 2) & 0x1FU), 6);
                *out_insn = enc_i(0x13U, rd, 0U, 0U, imm);
                return true;
            }
            case 3: {
                if (rd == 2U) {
                    uint32_t raw = (bit12 << 9) | (((insn >> 6) & 0x1U) << 4) |
                                   (((insn >> 5) & 0x1U) << 6) | (((insn >> 3) & 0x3U) << 7) |
                                   (((insn >> 2) & 0x1U) << 5);
                    int32_t nzimm = sign_extend32(raw, 10);
                    if (nzimm == 0) return false;
                    *out_insn = enc_i(0x13U, 2U, 0U, 2U, (uint32_t)nzimm);
                    return true;
                } else {
                    uint32_t raw = (bit12 << 5) | ((insn >> 2) & 0x1FU);
                    if (raw == 0U) return false;
                    uint32_t imm = ((uint32_t)sign_extend32(raw, 6)) << 12;
                    *out_insn = enc_u(0x37U, rd, imm);
                    return true;
                }
            }
            case 4: {
                uint32_t f2 = (insn >> 10) & 0x3U;
                uint32_t rdp = 8U + ((insn >> 7) & 0x7U);
                uint32_t shamt = (bit12 << 5) | ((insn >> 2) & 0x1FU);
                switch (f2) {
                    case 0:
                        *out_insn = enc_i(0x13U, rdp, 5U, rdp, shamt);
                        return true;
                    case 1:
                        *out_insn = enc_i(0x13U, rdp, 5U, rdp, 0x400U | shamt);
                        return true;
                    case 2: {
                        uint32_t imm = (uint32_t)sign_extend32(shamt, 6);
                        *out_insn = enc_i(0x13U, rdp, 7U, rdp, imm);
                        return true;
                    }
                    case 3: {
                        uint32_t op2 = (insn >> 5) & 0x3U;
                        uint32_t rs2p = 8U + ((insn >> 2) & 0x7U);
                        if (bit12 == 0U) {
                            switch (op2) {
                                case 0: *out_insn = enc_r(0x33U, rdp, 0U, rdp, rs2p, 0x20U); return true;
                                case 1: *out_insn = enc_r(0x33U, rdp, 4U, rdp, rs2p, 0x00U); return true;
                                case 2: *out_insn = enc_r(0x33U, rdp, 6U, rdp, rs2p, 0x00U); return true;
                                case 3: *out_insn = enc_r(0x33U, rdp, 7U, rdp, rs2p, 0x00U); return true;
                                default: return false;
                            }
                        } else {
                            switch (op2) {
                                case 0: *out_insn = enc_r(0x3BU, rdp, 0U, rdp, rs2p, 0x20U); return true;
                                case 1: *out_insn = enc_r(0x3BU, rdp, 0U, rdp, rs2p, 0x00U); return true;
                                default: return false;
                            }
                        }
                    }
                    default:
                        return false;
                }
            }
            case 5: {
                uint32_t raw = (bit12 << 11) | (((insn >> 11) & 0x1U) << 4) |
                               (((insn >> 9) & 0x3U) << 8) | (((insn >> 8) & 0x1U) << 10) |
                               (((insn >> 7) & 0x1U) << 6) | (((insn >> 6) & 0x1U) << 7) |
                               (((insn >> 3) & 0x7U) << 1) | (((insn >> 2) & 0x1U) << 5);
                uint32_t off = (uint32_t)sign_extend32(raw, 12);
                *out_insn = enc_j(0x6FU, 0U, off);
                return true;
            }
            case 6:
            case 7: {
                uint32_t rs1p = 8U + ((insn >> 7) & 0x7U);
                uint32_t raw = (bit12 << 8) | (((insn >> 10) & 0x3U) << 3) |
                               (((insn >> 5) & 0x3U) << 6) | (((insn >> 3) & 0x3U) << 1) |
                               (((insn >> 2) & 0x1U) << 5);
                uint32_t off = (uint32_t)sign_extend32(raw, 9);
                *out_insn = enc_b(0x63U, (f3 == 6U) ? 0U : 1U, rs1p, 0U, off);
                return true;
            }
            default:
                return false;
        }
    }

    if (quad == 2U) {
        uint32_t rd = (insn >> 7) & 0x1FU;
        uint32_t rs2 = (insn >> 2) & 0x1FU;
        uint32_t bit12 = (insn >> 12) & 0x1U;
        switch (f3) {
            case 0: {
                uint32_t shamt = (bit12 << 5) | rs2;
                *out_insn = enc_i(0x13U, rd, 1U, rd, shamt);
                return true;
            }
            case 1: {
                uint32_t uimm = (bit12 << 5) | (((insn >> 5) & 0x3U) << 3) |
                                (((insn >> 2) & 0x7U) << 6);
                *out_insn = enc_i(0x07U, rd, 3U, 2U, uimm);
                return true;
            }
            case 2: {
                if (rd == 0U) return false;
                uint32_t uimm = (bit12 << 5) | (((insn >> 4) & 0x7U) << 2) |
                                (((insn >> 2) & 0x3U) << 6);
                *out_insn = enc_i(0x03U, rd, 2U, 2U, uimm);
                return true;
            }
            case 3: {
                if (rd == 0U) return false;
                uint32_t uimm = (bit12 << 5) | (((insn >> 5) & 0x3U) << 3) |
                                (((insn >> 2) & 0x7U) << 6);
                *out_insn = enc_i(0x03U, rd, 3U, 2U, uimm);
                return true;
            }
            case 4: {
                if (bit12 == 0U) {
                    if (rs2 == 0U) {
                        if (rd == 0U) return false;
                        *out_insn = enc_i(0x67U, 0U, 0U, rd, 0U);
                        return true;
                    }
                    *out_insn = enc_r(0x33U, rd, 0U, 0U, rs2, 0x00U);
                    return true;
                } else {
                    if (rs2 == 0U) {
                        if (rd == 0U) {
                            *out_insn = 0x00100073U; /* EBREAK */
                            return true;
                        }
                        *out_insn = enc_i(0x67U, 1U, 0U, rd, 0U);
                        return true;
                    }
                    *out_insn = enc_r(0x33U, rd, 0U, rd, rs2, 0x00U);
                    return true;
                }
            }
            case 5: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 7) & 0x7U) << 6);
                *out_insn = enc_s(0x27U, 3U, 2U, rs2, uimm);
                return true;
            }
            case 6: {
                uint32_t uimm = (((insn >> 9) & 0xFU) << 2) | (((insn >> 7) & 0x3U) << 6);
                *out_insn = enc_s(0x23U, 2U, 2U, rs2, uimm);
                return true;
            }
            case 7: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 7) & 0x7U) << 6);
                *out_insn = enc_s(0x23U, 3U, 2U, rs2, uimm);
                return true;
            }
            default:
                return false;
        }
    }

    return false;
}

/* ============================================================================
 * RV64F / RV64D Floating-Point Unit (Exact FpUnit.java Parity)
 * ========================================================================== */

RV_INLINE uint64_t fp_box_f32_bits(uint32_t bits) {
    return RV_NAN_BOX_MASK | (uint64_t)bits;
}

RV_INLINE uint64_t fp_box_f32(float val) {
    if (isnan(val)) {
        return fp_box_f32_bits(RV_CANONICAL_NAN_F);
    }
    return fp_box_f32_bits(f32_to_bits(val));
}

RV_INLINE uint32_t fp_unbox_f32_bits(uint64_t reg) {
    if ((reg & RV_NAN_BOX_MASK) != RV_NAN_BOX_MASK) {
        return RV_CANONICAL_NAN_F;
    }
    return (uint32_t)reg;
}

RV_INLINE uint64_t fp_canon_f64(double val) {
    if (isnan(val)) {
        return RV_CANONICAL_NAN_D;
    }
    return f64_to_bits(val);
}

RV_INLINE bool fp_is_snan_f(uint32_t bits) {
    return (bits & 0x7F800000U) == 0x7F800000U &&
           (bits & 0x00400000U) == 0U &&
           (bits & 0x003FFFFFU) != 0U;
}

RV_INLINE bool fp_is_snan_d(uint64_t bits) {
    return (bits & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL &&
           (bits & 0x0008000000000000ULL) == 0ULL &&
           (bits & 0x0007FFFFFFFFFFFFULL) != 0ULL;
}

static bool fp_resolve_rm(const aerovm_cpu_t *ctx, uint32_t rm, uint32_t insn,
                          uint32_t *out_rm, uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t eff = (rm == 7U) ? ((ctx->fcsr >> 5) & 0x7U) : rm;
    if (eff > 4U) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }
    *out_rm = eff;
    return true;
}

static float fp_add_f32(float a, float b, uint32_t rm) {
    if (a == 0.0f && b == 0.0f) {
        bool a_neg = (f32_to_bits(a) & RV_SIGN_MASK_F) != 0U;
        bool b_neg = (f32_to_bits(b) & RV_SIGN_MASK_F) != 0U;
        if (a_neg != b_neg) {
            return (rm == 2U) ? -0.0f : +0.0f;
        }
        return a;
    }
    float res = a + b;
    if (res == 0.0f && !isnan(a) && !isnan(b) && rm == 2U) {
        return -0.0f;
    }
    return res;
}

static double fp_add_f64(double a, double b, uint32_t rm) {
    if (a == 0.0 && b == 0.0) {
        bool a_neg = (f64_to_bits(a) & RV_SIGN_MASK_D) != 0ULL;
        bool b_neg = (f64_to_bits(b) & RV_SIGN_MASK_D) != 0ULL;
        if (a_neg != b_neg) {
            return (rm == 2U) ? -0.0 : +0.0;
        }
        return a;
    }
    double res = a + b;
    if (res == 0.0 && !isnan(a) && !isnan(b) && rm == 2U) {
        return -0.0;
    }
    return res;
}

static void fp_check_addsub_flags_f(aerovm_cpu_t *ctx, uint32_t a_bits, uint32_t b_bits,
                                    float a, float b, bool is_sub) {
    if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return;
    }
    if (isinf(a) && isinf(b)) {
        bool same_sign = ((a_bits ^ b_bits) & RV_SIGN_MASK_F) == 0U;
        if (is_sub ? same_sign : !same_sign) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        }
    }
}

static void fp_check_addsub_flags_d(aerovm_cpu_t *ctx, uint64_t a_bits, uint64_t b_bits,
                                    double a, double b, bool is_sub) {
    if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return;
    }
    if (isinf(a) && isinf(b)) {
        bool same_sign = ((a_bits ^ b_bits) & RV_SIGN_MASK_D) == 0ULL;
        if (is_sub ? same_sign : !same_sign) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        }
    }
}

static float fp_fma_f32(aerovm_cpu_t *ctx, float a, float b, float c, uint32_t rm) {
    if (isnan(a) || isnan(b) || isnan(c)) {
        return bits_to_f32(RV_CANONICAL_NAN_F);
    }
    if ((isinf(a) && b == 0.0f) || (a == 0.0f && isinf(b))) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return bits_to_f32(RV_CANONICAL_NAN_F);
    }
    if (isinf(a) || isinf(b)) {
        float prod = a * b;
        if (isinf(c) && ((f32_to_bits(prod) ^ f32_to_bits(c)) & RV_SIGN_MASK_F) != 0U) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return bits_to_f32(RV_CANONICAL_NAN_F);
        }
        return prod;
    }
    if (isinf(c)) {
        return c;
    }
    if (a == 0.0f || b == 0.0f) {
        return fp_add_f32(a * b, c, rm);
    }
    float res = fmaf(a, b, c);
    if (res == 0.0f && ((double)a * (double)b + (double)c == 0.0)) {
        return (rm == 2U) ? -0.0f : +0.0f;
    }
    return res;
}

static double fp_fma_f64(aerovm_cpu_t *ctx, double a, double b, double c, uint32_t rm) {
    if (isnan(a) || isnan(b) || isnan(c)) {
        return bits_to_f64(RV_CANONICAL_NAN_D);
    }
    if ((isinf(a) && b == 0.0) || (a == 0.0 && isinf(b))) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return bits_to_f64(RV_CANONICAL_NAN_D);
    }
    if (isinf(a) || isinf(b)) {
        double prod = a * b;
        if (isinf(c) && ((f64_to_bits(prod) ^ f64_to_bits(c)) & RV_SIGN_MASK_D) != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return bits_to_f64(RV_CANONICAL_NAN_D);
        }
        return prod;
    }
    if (isinf(c)) {
        return c;
    }
    if (a == 0.0 || b == 0.0) {
        return fp_add_f64(a * b, c, rm);
    }
    double res = fma(a, b, c);
    if (res == 0.0) {
        /* Distinguish exact cancellation from underflow to signed zero */
        if (a * b == -c) {
            return (rm == 2U) ? -0.0 : +0.0;
        }
    }
    return res;
}

static uint32_t fp_minmax_f32(aerovm_cpu_t *ctx, uint32_t a_bits, uint32_t b_bits, bool is_max) {
    if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
    }
    float a = bits_to_f32(a_bits);
    float b = bits_to_f32(b_bits);
    bool a_nan = isnan(a);
    bool b_nan = isnan(b);
    if (a_nan && b_nan) return RV_CANONICAL_NAN_F;
    if (a_nan) return b_bits;
    if (b_nan) return a_bits;
    if (a == 0.0f && b == 0.0f) {
        if (is_max) {
            return ((a_bits & RV_SIGN_MASK_F) == 0U) ? a_bits : b_bits;
        }
        return ((a_bits & RV_SIGN_MASK_F) != 0U) ? a_bits : b_bits;
    }
    if (is_max) {
        return (a > b) ? a_bits : b_bits;
    }
    return (a < b) ? a_bits : b_bits;
}

static uint64_t fp_minmax_f64(aerovm_cpu_t *ctx, uint64_t a_bits, uint64_t b_bits, bool is_max) {
    if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
    }
    double a = bits_to_f64(a_bits);
    double b = bits_to_f64(b_bits);
    bool a_nan = isnan(a);
    bool b_nan = isnan(b);
    if (a_nan && b_nan) return RV_CANONICAL_NAN_D;
    if (a_nan) return b_bits;
    if (b_nan) return a_bits;
    if (a == 0.0 && b == 0.0) {
        if (is_max) {
            return ((a_bits & RV_SIGN_MASK_D) == 0ULL) ? a_bits : b_bits;
        }
        return ((a_bits & RV_SIGN_MASK_D) != 0ULL) ? a_bits : b_bits;
    }
    if (is_max) {
        return (a > b) ? a_bits : b_bits;
    }
    return (a < b) ? a_bits : b_bits;
}

static double fp_round_to_integral(double v, uint32_t rm) {
    if (isinf(v) || isnan(v)) {
        return v;
    }
    /* All doubles with |v| >= 2^52 are already exact integers */
    if (fabs(v) >= 4503599627370496.0) {
        return v;
    }
    switch (rm) {
        case 0: { /* RNE (round to nearest, ties to even — independent of FPU rounding mode) */
            double fl = floor(v);
            double diff = v - fl;
            if (diff > 0.5) return fl + 1.0;
            if (diff < 0.5) return fl;
            return (((int64_t)fl & 1LL) == 0LL) ? fl : (fl + 1.0);
        }
        case 1: /* RTZ */
            return (v >= 0.0) ? floor(v) : ceil(v);
        case 2: /* RDN */
            return floor(v);
        case 3: /* RUP */
            return ceil(v);
        case 4: { /* RMM (round to nearest, ties away from zero) */
            if (v >= 0.0) {
                double fl = floor(v);
                return (v - fl >= 0.5) ? (fl + 1.0) : fl;
            }
            double ce = ceil(v);
            return (ce - v >= 0.5) ? (ce - 1.0) : ce;
        }
        default: {
            double fl = floor(v);
            double diff = v - fl;
            if (diff > 0.5) return fl + 1.0;
            if (diff < 0.5) return fl;
            return (((int64_t)fl & 1LL) == 0LL) ? fl : (fl + 1.0);
        }
    }
}

static bool fp_convert_to_int(aerovm_cpu_t *ctx, double v, uint32_t rs2, uint32_t rm, uint32_t insn,
                              uint64_t *out_val, uint64_t *trap_cause, uint64_t *trap_tval) {
    switch (rs2) {
        case 0: { /* W: signed 32-bit, sign-extended to 64 */
            if (isnan(v)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)(int64_t)INT32_MAX;
                return true;
            }
            double r = fp_round_to_integral(v, rm);
            if (r >= 2147483648.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)(int64_t)INT32_MAX;
                return true;
            }
            if (r < -2147483648.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)(int64_t)INT32_MIN;
                return true;
            }
            if (r != v) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            }
            *out_val = (uint64_t)(int64_t)(int32_t)r;
            return true;
        }
        case 1: { /* WU: unsigned 32-bit, sign-extended from bit 31 to 64 */
            if (isnan(v)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = UINT64_MAX;
                return true;
            }
            double r = fp_round_to_integral(v, rm);
            if (r >= 4294967296.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = UINT64_MAX;
                return true;
            }
            if (r < 0.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = 0ULL;
                return true;
            }
            if (r != v) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            }
            *out_val = sext32_to_64((uint32_t)(uint64_t)r);
            return true;
        }
        case 2: { /* L: signed 64-bit */
            if (isnan(v)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)INT64_MAX;
                return true;
            }
            double r = fp_round_to_integral(v, rm);
            if (r >= 9223372036854775808.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)INT64_MAX;
                return true;
            }
            if (r < -9223372036854775808.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)INT64_MIN;
                return true;
            }
            if (r != v) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            }
            *out_val = (uint64_t)(int64_t)r;
            return true;
        }
        case 3: { /* LU: unsigned 64-bit */
            if (isnan(v)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = UINT64_MAX;
                return true;
            }
            double r = fp_round_to_integral(v, rm);
            if (r >= 18446744073709551616.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = UINT64_MAX;
                return true;
            }
            if (r < 0.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = 0ULL;
                return true;
            }
            if (r != v) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            }
            *out_val = (uint64_t)r;
            return true;
        }
        default:
            *trap_cause = RV_CAUSE_ILLEGAL_INSN;
            *trap_tval = (uint64_t)insn;
            return false;
    }
}

static uint64_t fp_classify_f32(uint32_t bits) {
    bool neg = (bits & RV_SIGN_MASK_F) != 0U;
    uint32_t exp = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;

    if (exp == 0xFFU) {
        if (frac == 0U) return neg ? (1ULL << 0) : (1ULL << 7);
        return ((frac & 0x400000U) != 0U) ? (1ULL << 9) : (1ULL << 8);
    }
    if (exp == 0U) {
        if (frac == 0U) return neg ? (1ULL << 3) : (1ULL << 4);
        return neg ? (1ULL << 2) : (1ULL << 5);
    }
    return neg ? (1ULL << 1) : (1ULL << 6);
}

static uint64_t fp_classify_f64(uint64_t bits) {
    bool neg = (bits & RV_SIGN_MASK_D) != 0ULL;
    uint32_t exp = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;

    if (exp == 0x7FFU) {
        if (frac == 0ULL) return neg ? (1ULL << 0) : (1ULL << 7);
        return ((frac & 0x0008000000000000ULL) != 0ULL) ? (1ULL << 9) : (1ULL << 8);
    }
    if (exp == 0U) {
        if (frac == 0ULL) return neg ? (1ULL << 3) : (1ULL << 4);
        return neg ? (1ULL << 2) : (1ULL << 5);
    }
    return neg ? (1ULL << 1) : (1ULL << 6);
}

static bool execute_fma(aerovm_cpu_t *ctx, uint32_t opcode, uint32_t insn,
                        uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_fp_enabled(ctx)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_FP;
#endif

    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t rm;
    if (!fp_resolve_rm(ctx, (insn >> 12) & 0x7U, insn, &rm, trap_cause, trap_tval)) {
        return false;
    }
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t fmt = (insn >> 25) & 0x3U;
    uint32_t rs3 = (insn >> 27) & 0x1FU;

    bool neg_prod = (opcode == 0x4BU || opcode == 0x4FU);
    bool neg_add = (opcode == 0x47U || opcode == 0x4FU);

    if (fmt == 0U) {
        uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
        uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
        uint32_t c_bits = fp_unbox_f32_bits(ctx->fregs[rs3]);
        if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits) || fp_is_snan_f(c_bits)) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        }
        float a = bits_to_f32(neg_prod ? (a_bits ^ RV_SIGN_MASK_F) : a_bits);
        float b = bits_to_f32(b_bits);
        float c = bits_to_f32(neg_add ? (c_bits ^ RV_SIGN_MASK_F) : c_bits);
        float res = fp_fma_f32(ctx, a, b, c, rm);
        ctx->fregs[rd] = fp_box_f32(res);
        csr_mark_fp_dirty(ctx);
        return true;
    } else if (fmt == 1U) {
        uint64_t a_bits = ctx->fregs[rs1];
        uint64_t b_bits = ctx->fregs[rs2];
        uint64_t c_bits = ctx->fregs[rs3];
        if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits) || fp_is_snan_d(c_bits)) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        }
        double a = bits_to_f64(neg_prod ? (a_bits ^ RV_SIGN_MASK_D) : a_bits);
        double b = bits_to_f64(b_bits);
        double c = bits_to_f64(neg_add ? (c_bits ^ RV_SIGN_MASK_D) : c_bits);
        double res = fp_fma_f64(ctx, a, b, c, rm);
        ctx->fregs[rd] = fp_canon_f64(res);
        csr_mark_fp_dirty(ctx);
        return true;
    }

    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_op_fp(aerovm_cpu_t *ctx, uint32_t insn,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_fp_enabled(ctx)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_FP;
#endif

    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t f3 = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t f7 = (insn >> 25) & 0x7FU;
    uint32_t rm;

    switch (f7) {
        case 0x00: { /* FADD.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            fp_check_addsub_flags_f(ctx, a_bits, b_bits, a, b, false);
            ctx->fregs[rd] = fp_box_f32(fp_add_f32(a, b, rm));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x01: { /* FADD.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            fp_check_addsub_flags_d(ctx, a_bits, b_bits, a, b, false);
            ctx->fregs[rd] = fp_canon_f64(fp_add_f64(a, b, rm));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x04: { /* FSUB.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            fp_check_addsub_flags_f(ctx, a_bits, b_bits, a, b, true);
            ctx->fregs[rd] = fp_box_f32(fp_add_f32(a, bits_to_f32(b_bits ^ RV_SIGN_MASK_F), rm));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x05: { /* FSUB.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            fp_check_addsub_flags_d(ctx, a_bits, b_bits, a, b, true);
            ctx->fregs[rd] = fp_canon_f64(fp_add_f64(a, bits_to_f64(b_bits ^ RV_SIGN_MASK_D), rm));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x08: { /* FMUL.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits) ||
                (isinf(a) && b == 0.0f) || (a == 0.0f && isinf(b))) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            ctx->fregs[rd] = fp_box_f32(a * b);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x09: { /* FMUL.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits) ||
                (isinf(a) && b == 0.0) || (a == 0.0 && isinf(b))) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            ctx->fregs[rd] = fp_canon_f64(a * b);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x0C: { /* FDIV.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits) ||
                (a == 0.0f && b == 0.0f) || (isinf(a) && isinf(b))) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            } else if (b == 0.0f && !isnan(a) && !isinf(a)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
            }
            ctx->fregs[rd] = fp_box_f32(a / b);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x0D: { /* FDIV.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits) ||
                (a == 0.0 && b == 0.0) || (isinf(a) && isinf(b))) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            } else if (b == 0.0 && !isnan(a) && !isinf(a)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
            }
            ctx->fregs[rd] = fp_canon_f64(a / b);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x2C: { /* FSQRT.S */
            if (rs2 != 0U) goto illegal;
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            float a = bits_to_f32(a_bits);
            if (fp_is_snan_f(a_bits) || a < 0.0f) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            float res = (a_bits == RV_SIGN_MASK_F) ? -0.0f : (float)sqrt((double)a);
            ctx->fregs[rd] = fp_box_f32(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x2D: { /* FSQRT.D */
            if (rs2 != 0U) goto illegal;
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            double a = bits_to_f64(a_bits);
            if (fp_is_snan_d(a_bits) || a < 0.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            double res = (a_bits == RV_SIGN_MASK_D) ? -0.0 : sqrt(a);
            ctx->fregs[rd] = fp_canon_f64(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x10: { /* FSGNJ.S / FSGNJN.S / FSGNJX.S */
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            uint32_t res;
            if (f3 == 0U) res = (a_bits & ~RV_SIGN_MASK_F) | (b_bits & RV_SIGN_MASK_F);
            else if (f3 == 1U) res = (a_bits & ~RV_SIGN_MASK_F) | ((~b_bits) & RV_SIGN_MASK_F);
            else if (f3 == 2U) res = a_bits ^ (b_bits & RV_SIGN_MASK_F);
            else goto illegal;
            ctx->fregs[rd] = fp_box_f32_bits(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x11: { /* FSGNJ.D / FSGNJN.D / FSGNJX.D */
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            uint64_t res;
            if (f3 == 0U) res = (a_bits & ~RV_SIGN_MASK_D) | (b_bits & RV_SIGN_MASK_D);
            else if (f3 == 1U) res = (a_bits & ~RV_SIGN_MASK_D) | ((~b_bits) & RV_SIGN_MASK_D);
            else if (f3 == 2U) res = a_bits ^ (b_bits & RV_SIGN_MASK_D);
            else goto illegal;
            ctx->fregs[rd] = res;
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x14: { /* FMIN.S / FMAX.S */
            if (f3 != 0U && f3 != 1U) goto illegal;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            ctx->fregs[rd] = fp_box_f32_bits(fp_minmax_f32(ctx, a_bits, b_bits, f3 == 1U));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x15: { /* FMIN.D / FMAX.D */
            if (f3 != 0U && f3 != 1U) goto illegal;
            ctx->fregs[rd] = fp_minmax_f64(ctx, ctx->fregs[rs1], ctx->fregs[rs2], f3 == 1U);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x20: { /* FCVT.S.D */
            if (rs2 != 1U) goto illegal;
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            if (fp_is_snan_d(a_bits)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            ctx->fregs[rd] = fp_box_f32((float)bits_to_f64(a_bits));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x21: { /* FCVT.D.S */
            if (rs2 != 0U) goto illegal;
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            if (fp_is_snan_f(a_bits)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            ctx->fregs[rd] = fp_canon_f64((double)bits_to_f32(a_bits));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x50: { /* FLE.S / FLT.S / FEQ.S */
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            bool a_nan = isnan(a);
            bool b_nan = isnan(b);
            uint64_t res;
            if (f3 == 0U) {
                if (a_nan || b_nan) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); res = 0ULL; }
                else res = (a <= b) ? 1ULL : 0ULL;
            } else if (f3 == 1U) {
                if (a_nan || b_nan) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); res = 0ULL; }
                else res = (a < b) ? 1ULL : 0ULL;
            } else if (f3 == 2U) {
                if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                res = (!a_nan && !b_nan && a == b) ? 1ULL : 0ULL;
            } else {
                goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            return true;
        }
        case 0x51: { /* FLE.D / FLT.D / FEQ.D */
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            bool a_nan = isnan(a);
            bool b_nan = isnan(b);
            uint64_t res;
            if (f3 == 0U) {
                if (a_nan || b_nan) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); res = 0ULL; }
                else res = (a <= b) ? 1ULL : 0ULL;
            } else if (f3 == 1U) {
                if (a_nan || b_nan) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); res = 0ULL; }
                else res = (a < b) ? 1ULL : 0ULL;
            } else if (f3 == 2U) {
                if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                res = (!a_nan && !b_nan && a == b) ? 1ULL : 0ULL;
            } else {
                goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            return true;
        }
        case 0x60: { /* FCVT.{W,WU,L,LU}.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            double v = (double)bits_to_f32(fp_unbox_f32_bits(ctx->fregs[rs1]));
            uint64_t res;
            if (!fp_convert_to_int(ctx, v, rs2, rm, insn, &res, trap_cause, trap_tval)) return false;
            if (rd != 0U) ctx->regs[rd] = res;
            return true;
        }
        case 0x61: { /* FCVT.{W,WU,L,LU}.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            double v = bits_to_f64(ctx->fregs[rs1]);
            uint64_t res;
            if (!fp_convert_to_int(ctx, v, rs2, rm, insn, &res, trap_cause, trap_tval)) return false;
            if (rd != 0U) ctx->regs[rd] = res;
            return true;
        }
        case 0x68: { /* FCVT.S.{W,WU,L,LU} */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t src = ctx->regs[rs1];
            float res;
            switch (rs2) {
                case 0: res = (float)(int32_t)src; break;
                case 1: res = (float)(uint32_t)src; break;
                case 2: res = (float)(int64_t)src; break;
                case 3: res = (float)(uint64_t)src; break;
                default: goto illegal;
            }
            ctx->fregs[rd] = fp_box_f32(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x69: { /* FCVT.D.{W,WU,L,LU} */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t src = ctx->regs[rs1];
            double res;
            switch (rs2) {
                case 0: res = (double)(int32_t)src; break;
                case 1: res = (double)(uint32_t)src; break;
                case 2: res = (double)(int64_t)src; break;
                case 3: res = (double)(uint64_t)src; break;
                default: goto illegal;
            }
            ctx->fregs[rd] = fp_canon_f64(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x70: { /* FMV.X.W / FCLASS.S */
            if (rs2 != 0U) goto illegal;
            if (f3 == 0U) {
                if (rd != 0U) ctx->regs[rd] = sext32_to_64((uint32_t)ctx->fregs[rs1]);
                return true;
            } else if (f3 == 1U) {
                if (rd != 0U) ctx->regs[rd] = fp_classify_f32(fp_unbox_f32_bits(ctx->fregs[rs1]));
                return true;
            }
            goto illegal;
        }
        case 0x71: { /* FMV.X.D / FCLASS.D */
            if (rs2 != 0U) goto illegal;
            if (f3 == 0U) {
                if (rd != 0U) ctx->regs[rd] = ctx->fregs[rs1];
                return true;
            } else if (f3 == 1U) {
                if (rd != 0U) ctx->regs[rd] = fp_classify_f64(ctx->fregs[rs1]);
                return true;
            }
            goto illegal;
        }
        case 0x78: { /* FMV.W.X */
            if (rs2 != 0U || f3 != 0U) goto illegal;
            ctx->fregs[rd] = fp_box_f32_bits((uint32_t)ctx->regs[rs1]);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x79: { /* FMV.D.X */
            if (rs2 != 0U || f3 != 0U) goto illegal;
            ctx->fregs[rd] = ctx->regs[rs1];
            csr_mark_fp_dirty(ctx);
            return true;
        }
        default:
            goto illegal;
    }

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

#endif /* AEROVM_CORE_FP_H */

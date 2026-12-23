#ifndef AEROVM_RV64_RVV_FP_H
#define AEROVM_RV64_RVV_FP_H

/* ============================================================================
 * RVV 1.0 Fixed-Point & Floating-Point Vector Helpers
 * ========================================================================== */

RV_INLINE uint64_t vec_vxrm_round_bits(uint64_t vd0, uint64_t vd1, bool sticky, uint32_t vxrm) {
    switch (vxrm) {
        case 0U: return vd1;                                                   /* rnu */
        case 1U: return vd1 & ((sticky || vd0 != 0ULL) ? 1ULL : 0ULL);         /* rne */
        case 2U: return 0ULL;                                                  /* rdn */
        default: return (vd0 == 0ULL && (vd1 != 0ULL || sticky)) ? 1ULL : 0ULL; /* rod */
    }
}

RV_INLINE uint64_t vec_vxrm_round_u64(uint64_t v, uint32_t d, uint32_t vxrm) {
    if (d == 0U) return 0ULL;
    uint64_t vd1 = (v >> (d - 1U)) & 1ULL;
    uint64_t vd0 = (d < 64U) ? ((v >> d) & 1ULL) : 0ULL;
    bool sticky = (d >= 2U) && ((v & ((1ULL << (d - 1U)) - 1ULL)) != 0ULL);
    return vec_vxrm_round_bits(vd0, vd1, sticky, vxrm);
}

static bool execute_vec_avg(aerovm_cpu_t *ctx, uint32_t insn, bool is_vx, uint32_t f6, bool vm,
                            uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_bytes,
                            uint32_t nreg, uint32_t vl, uint32_t vstart,
                            uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) ||
        (!is_vx && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }
    uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
    uint64_t x_val = is_vx ? ctx->regs[rs1] : 0ULL;
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
        int64_t a_s = vec_sign_extend(a_u, sew_bytes);
        uint64_t b_u = vec_mask_sew(is_vx ? x_val : vec_get_elem_u(ctx, rs1, i, sew_bytes), sew_bytes);
        int64_t b_s = vec_sign_extend(b_u, sew_bytes);
        uint64_t res = 0ULL;
        switch (f6) {
            case 0x08U: { /* vaaddu */
                uint64_t sum = a_u + b_u;
                uint64_t carry = (sew_bytes == 8U && sum < a_u) ? 1ULL : 0ULL;
                uint64_t sh = (carry << 63) | (sum >> 1);
                res = sh + vec_vxrm_round_bits(sh & 1ULL, sum & 1ULL, false, vxrm);
                break;
            }
            case 0x09U: { /* vaadd */
                if (sew_bytes < 8U) {
                    int64_t sum = a_s + b_s;
                    int64_t sh = sum >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)sum & 1ULL, false, vxrm);
                } else {
                    int64_t sh = (a_s & b_s) + ((a_s ^ b_s) >> 1);
                    uint64_t v0 = (uint64_t)(a_s ^ b_s) & 1ULL;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, v0, false, vxrm);
                }
                break;
            }
            case 0x0AU: { /* vasubu */
                if (sew_bytes < 8U) {
                    int64_t d = (int64_t)a_u - (int64_t)b_u;
                    int64_t sh = d >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)d & 1ULL, false, vxrm);
                } else {
                    uint64_t diff = a_u - b_u;
                    uint64_t borrow = (a_u < b_u) ? 1ULL : 0ULL;
                    uint64_t sh = (borrow << 63) | (diff >> 1);
                    res = sh + vec_vxrm_round_bits(sh & 1ULL, diff & 1ULL, false, vxrm);
                }
                break;
            }
            default: { /* 0x0BU: vasub */
                if (sew_bytes < 8U) {
                    int64_t d = a_s - b_s;
                    int64_t sh = d >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)d & 1ULL, false, vxrm);
                } else {
                    uint64_t diff = (uint64_t)a_s - (uint64_t)b_s;
                    uint64_t sign64 = (a_s < b_s) ? 1ULL : 0ULL;
                    uint64_t sh = (sign64 << 63) | (diff >> 1);
                    res = sh + vec_vxrm_round_bits(sh & 1ULL, diff & 1ULL, false, vxrm);
                }
                break;
            }
        }
        vec_buf_set_elem(out, i, sew_bytes, res);
    }
    memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;
}

static const uint8_t k_vfrsqrt7_table[128] = {
     52U,  51U,  50U,  48U,  47U,  46U,  44U,  43U,  42U,  41U,  40U,  39U,  38U,  36U,  35U,  34U,
     33U,  32U,  31U,  30U,  30U,  29U,  28U,  27U,  26U,  25U,  24U,  23U,  23U,  22U,  21U,  20U,
     19U,  19U,  18U,  17U,  16U,  16U,  15U,  14U,  14U,  13U,  12U,  12U,  11U,  10U,  10U,   9U,
      9U,   8U,   7U,   7U,   6U,   6U,   5U,   4U,   4U,   3U,   3U,   2U,   2U,   1U,   1U,   0U,
    127U, 125U, 123U, 121U, 119U, 118U, 116U, 114U, 113U, 111U, 109U, 108U, 106U, 105U, 103U, 102U,
    100U,  99U,  97U,  96U,  95U,  93U,  92U,  91U,  90U,  88U,  87U,  86U,  85U,  84U,  83U,  82U,
     80U,  79U,  78U,  77U,  76U,  75U,  74U,  73U,  72U,  71U,  70U,  70U,  69U,  68U,  67U,  66U,
     65U,  64U,  63U,  63U,  62U,  61U,  60U,  59U,  59U,  58U,  57U,  56U,  56U,  55U,  54U,  53U
};

static const uint8_t k_vfrec7_table[128] = {
    127U, 125U, 123U, 121U, 119U, 117U, 116U, 114U, 112U, 110U, 109U, 107U, 105U, 104U, 102U, 100U,
     99U,  97U,  96U,  94U,  93U,  91U,  90U,  88U,  87U,  85U,  84U,  83U,  81U,  80U,  79U,  77U,
     76U,  75U,  74U,  72U,  71U,  70U,  69U,  68U,  66U,  65U,  64U,  63U,  62U,  61U,  60U,  59U,
     58U,  57U,  56U,  55U,  54U,  53U,  52U,  51U,  50U,  49U,  48U,  47U,  46U,  45U,  44U,  43U,
     42U,  41U,  40U,  40U,  39U,  38U,  37U,  36U,  35U,  35U,  34U,  33U,  32U,  31U,  31U,  30U,
     29U,  28U,  28U,  27U,  26U,  25U,  25U,  24U,  23U,  23U,  22U,  21U,  21U,  20U,  19U,  19U,
     18U,  17U,  17U,  16U,  15U,  15U,  14U,  14U,  13U,  12U,  12U,  11U,  11U,  10U,   9U,   9U,
      8U,   8U,   7U,   7U,   6U,   5U,   5U,   4U,   4U,   3U,   3U,   2U,   2U,   1U,   1U,   0U
};

RV_INLINE uint32_t fp_canon_f32_bits(float val) {
    if (isnan(val)) return RV_CANONICAL_NAN_F;
    return f32_to_bits(val);
}

static uint32_t vec_fp_rsqrt7_f32(aerovm_cpu_t *ctx, uint32_t bits) {
    uint32_t sign = bits >> 31;
    uint32_t exp_raw = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp_raw == 0xFFU) {
        if (frac != 0U) {
            if (fp_is_snan_f(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        if (sign != 0U) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return 0x00000000U; /* +Inf -> +0.0 */
    }
    if (exp_raw == 0U && frac == 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 31) | 0x7F800000U; /* +-0.0 -> +-Inf */
    }
    if (sign != 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return RV_CANONICAL_NAN_F;
    }
    int32_t exp = (int32_t)exp_raw;
    uint32_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x00800000U) == 0U) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x7FFFFFU;
    }
    uint32_t idx = (((uint32_t)exp & 1U) << 6) | (sig >> 17);
    uint32_t out_exp = (uint32_t)((3 * 127 - 1 - exp) >> 1);
    uint32_t out_sig = (uint32_t)k_vfrsqrt7_table[idx] << 16;
    return (out_exp << 23) | out_sig;
}

static uint64_t vec_fp_rsqrt7_f64(aerovm_cpu_t *ctx, uint64_t bits) {
    uint64_t sign = bits >> 63;
    uint32_t exp_raw = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_raw == 0x7FFU) {
        if (frac != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        if (sign != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        return 0ULL; /* +Inf -> +0.0 */
    }
    if (exp_raw == 0U && frac == 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 63) | 0x7FF0000000000000ULL;
    }
    if (sign != 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return RV_CANONICAL_NAN_D;
    }
    int32_t exp = (int32_t)exp_raw;
    uint64_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x0010000000000000ULL) == 0ULL) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x000FFFFFFFFFFFFFULL;
    }
    uint32_t idx = (((uint32_t)exp & 1U) << 6) | (uint32_t)(sig >> 46);
    uint64_t out_exp = (uint64_t)((3 * 1023 - 1 - exp) >> 1);
    uint64_t out_sig = (uint64_t)k_vfrsqrt7_table[idx] << 45;
    return (out_exp << 52) | out_sig;
}

static uint32_t vec_fp_rec7_f32(aerovm_cpu_t *ctx, uint32_t bits, uint32_t rm) {
    uint32_t sign = bits >> 31;
    uint32_t exp_raw = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp_raw == 0xFFU) {
        if (frac != 0U) {
            if (fp_is_snan_f(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return sign << 31; /* +-Inf -> +-0.0 */
    }
    if (exp_raw == 0U && frac == 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 31) | 0x7F800000U;
    }
    int32_t exp = (int32_t)exp_raw;
    uint32_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x00800000U) == 0U) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x7FFFFFU;
    }
    int32_t out_exp = 2 * 127 - 1 - exp;
    if (out_exp >= 255) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        bool clamp_max = (rm == 1U) || (rm == 2U && sign == 0U) || (rm == 3U && sign != 0U);
        return (sign << 31) | (clamp_max ? 0x7F7FFFFFU : 0x7F800000U);
    }
    uint32_t t = (uint32_t)k_vfrec7_table[sig >> 16];
    if (out_exp <= 0) {
        uint32_t shift_sub = (out_exp == 0) ? 15U : 14U;
        return (sign << 31) | ((0x80U | t) << shift_sub);
    }
    return (sign << 31) | ((uint32_t)out_exp << 23) | (t << 16);
}

static uint64_t vec_fp_rec7_f64(aerovm_cpu_t *ctx, uint64_t bits, uint32_t rm) {
    uint64_t sign = bits >> 63;
    uint32_t exp_raw = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_raw == 0x7FFU) {
        if (frac != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        return sign << 63;
    }
    if (exp_raw == 0U && frac == 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 63) | 0x7FF0000000000000ULL;
    }
    int32_t exp = (int32_t)exp_raw;
    uint64_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x0010000000000000ULL) == 0ULL) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x000FFFFFFFFFFFFFULL;
    }
    int32_t out_exp = 2 * 1023 - 1 - exp;
    if (out_exp >= 2047) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        bool clamp_max = (rm == 1U) || (rm == 2U && sign == 0ULL) || (rm == 3U && sign != 0ULL);
        return (sign << 63) | (clamp_max ? 0x7FEFFFFFFFFFFFFFULL : 0x7FF0000000000000ULL);
    }
    uint64_t t = (uint64_t)k_vfrec7_table[sig >> 45];
    if (out_exp <= 0) {
        uint32_t shift_sub = (out_exp == 0) ? 44U : 43U;
        return (sign << 63) | ((0x80ULL | t) << shift_sub);
    }
    return (sign << 63) | ((uint64_t)out_exp << 52) | (t << 45);
}

static uint32_t vec_fp_cvt_rod_f64_to_f32(aerovm_cpu_t *ctx, uint64_t bits) {
    uint32_t sign = (uint32_t)(bits >> 63);
    uint32_t exp_d = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac_d = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_d == 0x7FFU) {
        if (frac_d != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return (sign << 31) | 0x7F800000U;
    }
    if (exp_d == 0U && frac_d == 0ULL) {
        return sign << 31;
    }
    if (exp_d == 0U) {
        /* All f64 subnormals strictly underflow f32 min subnormal -> +-min_subnormal (odd!) */
        csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
        return (sign << 31) | 1U;
    }
    int32_t e = (int32_t)exp_d - 1023;
    if (e >= 128) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        return (sign << 31) | 0x7F7FFFFFU;
    }
    if (e >= -126) {
        uint32_t out_exp = (uint32_t)(e + 127);
        uint32_t top23 = (uint32_t)(frac_d >> 29);
        if ((frac_d & 0x1FFFFFFFULL) != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            top23 |= 1U;
        }
        return (sign << 31) | (out_exp << 23) | top23;
    }
    if (e >= -149) {
        uint32_t shift = (uint32_t)(-126 - e) + 29U; /* 30..52 */
        uint64_t sig53 = 0x0010000000000000ULL | frac_d;
        uint32_t sub = (uint32_t)(sig53 >> shift);
        if ((sig53 & ((1ULL << shift) - 1ULL)) != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
            sub |= 1U;
        }
        return (sign << 31) | sub;
    }
    csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
    return (sign << 31) | 1U;
}

static uint64_t vec_fp_cvt_to_int(aerovm_cpu_t *ctx, double v, uint32_t dst_bytes, bool is_signed, uint32_t rm) {
    if (dst_bytes == 2U) {
        if (is_signed) {
            if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x7FFFULL; }
            double r = fp_round_to_integral(v, rm);
            if (r >= 32768.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x7FFFULL; }
            if (r < -32768.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x8000ULL; }
            if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            return (uint64_t)(uint16_t)(int16_t)r;
        }
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFULL; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 65536.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFULL; }
        if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(uint16_t)(uint32_t)r;
    }
    if (dst_bytes == 4U) {
        if (is_signed) {
            if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MAX; }
            double r = fp_round_to_integral(v, rm);
            if (r >= 2147483648.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MAX; }
            if (r < -2147483648.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MIN; }
            if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            return (uint64_t)(uint32_t)(int32_t)r;
        }
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFFFFFULL; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 4294967296.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFFFFFULL; }
        if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(uint32_t)(uint64_t)r;
    }
    if (is_signed) {
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MAX; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 9223372036854775808.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MAX; }
        if (r < -9223372036854775808.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MIN; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(int64_t)r;
    }
    if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return UINT64_MAX; }
    double r = fp_round_to_integral(v, rm);
    if (r >= 18446744073709551616.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return UINT64_MAX; }
    if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
    if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
    return (uint64_t)r;
}

static bool execute_op_f(aerovm_cpu_t *ctx, uint32_t insn, bool is_vf, uint32_t f6, bool vm,
                         uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_shift,
                         uint32_t sew_bytes, int32_t lmul_s, uint32_t nreg, uint32_t vl,
                         uint32_t vstart, uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_fp_enabled(ctx)) goto illegal;
    uint32_t frm = (ctx->fcsr >> 5) & 0x7U;

    /* 1. vfmv.f.s (OPFVV f6=0x10) & vfmv.s.f (OPFVF f6=0x10) */
    if (f6 == 0x10U) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!is_vf) {
            if (!vm || rs1 != 0U) goto illegal;
            if (sew_shift == 2U) {
                ctx->fregs[vd] = fp_box_f32_bits((uint32_t)vec_get_elem_u(ctx, vs2, 0U, 4U));
            } else {
                ctx->fregs[vd] = vec_get_elem_u(ctx, vs2, 0U, 8U);
            }
            ctx->vstart = 0ULL;
            csr_mark_fp_dirty(ctx);
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (!vm || vs2 != 0U) goto illegal;
        if (vl > 0U && vstart == 0U) {
            uint64_t val = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
            vec_set_elem(ctx, vd, 0U, sew_bytes, val);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 2. FP Reductions (OPFVV only): vfred{u,o}sum, vfred{min,max}, vfwred{u,o}sum */
    if (!is_vf && (f6 == 0x01U || f6 == 0x03U || f6 == 0x05U || f6 == 0x07U || f6 == 0x31U || f6 == 0x33U)) {
        bool is_wide = (f6 == 0x31U || f6 == 0x33U);
        bool uses_frm = (f6 == 0x01U || f6 == 0x03U || is_wide);
        if (uses_frm && frm > 4U) goto illegal;
        if (is_wide ? (sew_shift != 2U) : (sew_shift != 2U && sew_shift != 3U)) goto illegal;
        if (vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
        if (vl > 0U) {
            uint32_t dst_bytes = is_wide ? 8U : sew_bytes;
            uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, dst_bytes);
            for (uint32_t i = 0U; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                if (is_wide) {
                    uint32_t e_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (fp_is_snan_f(e_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    double e_d = (double)bits_to_f32(e_bits);
                    uint64_t e_d_bits = fp_canon_f64(e_d);
                    double a_d = bits_to_f64(acc);
                    fp_check_addsub_flags_d(ctx, acc, e_d_bits, a_d, bits_to_f64(e_d_bits), false);
                    acc = fp_canon_f64(fp_add_f64(a_d, bits_to_f64(e_d_bits), frm));
                } else if (sew_shift == 2U) {
                    uint32_t a_bits = (uint32_t)acc;
                    uint32_t b_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (f6 == 0x05U || f6 == 0x07U) {
                        acc = (uint64_t)fp_minmax_f32(ctx, a_bits, b_bits, f6 == 0x07U);
                    } else {
                        float a_f = bits_to_f32(a_bits);
                        float b_f = bits_to_f32(b_bits);
                        fp_check_addsub_flags_f(ctx, a_bits, b_bits, a_f, b_f, false);
                        acc = (uint64_t)fp_canon_f32_bits(fp_add_f32(a_f, b_f, frm));
                    }
                } else {
                    uint64_t b_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                    if (f6 == 0x05U || f6 == 0x07U) {
                        acc = fp_minmax_f64(ctx, acc, b_bits, f6 == 0x07U);
                    } else {
                        double a_d = bits_to_f64(acc);
                        double b_d = bits_to_f64(b_bits);
                        fp_check_addsub_flags_d(ctx, acc, b_bits, a_d, b_d, false);
                        acc = fp_canon_f64(fp_add_f64(a_d, b_d, frm));
                    }
                }
            }
            vec_set_elem(ctx, vd, 0U, dst_bytes, acc);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 3. VFUNARY0 (OPFVV f6=0x12): single-width, widening, narrowing FP/Int conversions */
    if (!is_vf && f6 == 0x12U) {
        if (rs1 <= 7U) { /* Single-width vfcvt */
            if (rs1 == 4U || rs1 == 5U) goto illegal;
            if (sew_shift != 2U && sew_shift != 3U) goto illegal;
            bool is_rtz = (rs1 == 6U || rs1 == 7U);
            if (!is_rtz && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = is_rtz ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (rs1 == 0U || rs1 == 1U || rs1 == 6U || rs1 == 7U) {
                    bool is_signed = (rs1 == 1U || rs1 == 7U);
                    double v = (sew_shift == 2U)
                        ? (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U))
                        : bits_to_f64(vec_get_elem_u(ctx, vs2, i, 8U));
                    res = vec_fp_cvt_to_int(ctx, v, sew_bytes, is_signed, rm);
                } else if (rs1 == 2U) { /* vfcvt.f.xu.v */
                    uint64_t u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 2U) ? (uint64_t)fp_canon_f32_bits((float)(uint32_t)u)
                                            : fp_canon_f64((double)u);
                } else { /* rs1 == 3U: vfcvt.f.x.v */
                    int64_t s = vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 2U) ? (uint64_t)fp_canon_f32_bits((float)(int32_t)s)
                                            : fp_canon_f64((double)s);
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (rs1 <= 15U) { /* Widening vfwcvt (rs1 = 8..12, 14, 15) */
            if (rs1 == 13U) goto illegal;
            bool int_to_fp = (rs1 == 10U || rs1 == 11U);
            if (int_to_fp) {
                if (sew_shift != 1U && sew_shift != 2U) goto illegal; /* SEW=16 (i16/u16->f32) or SEW=32 (i32/u32->f64) */
            } else {
                if (sew_shift != 2U) goto illegal; /* SEW=32 only (f32 -> i64/u64/f64) */
            }
            int32_t wide_lmul = lmul_s + 1;
            if (wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            uint32_t wide_bytes = sew_bytes << 1;
            bool uses_frm = (rs1 == 8U || rs1 == 9U);
            if (uses_frm && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, wide_nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = (rs1 == 14U || rs1 == 15U) ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)wide_nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (rs1 == 8U || rs1 == 9U || rs1 == 14U || rs1 == 15U) {
                    bool is_signed = (rs1 == 9U || rs1 == 15U);
                    double v = (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U));
                    res = vec_fp_cvt_to_int(ctx, v, 8U, is_signed, rm);
                } else if (rs1 == 10U) { /* vfwcvt.f.xu.v */
                    uint64_t u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 1U) ? (uint64_t)fp_canon_f32_bits((float)(uint32_t)u)
                                            : fp_canon_f64((double)(uint32_t)u);
                } else if (rs1 == 11U) { /* vfwcvt.f.x.v */
                    int64_t s = vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 1U) ? (uint64_t)fp_canon_f32_bits((float)(int32_t)s)
                                            : fp_canon_f64((double)(int32_t)s);
                } else { /* rs1 == 12U: vfwcvt.f.f.v (f32 -> f64) */
                    uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (fp_is_snan_f(a_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    res = fp_canon_f64((double)bits_to_f32(a_bits));
                }
                vec_buf_set_elem(out, i, wide_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)wide_nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (rs1 <= 23U) { /* Narrowing vfncvt (rs1 = 16..23) */
            bool fp_to_int = (rs1 == 16U || rs1 == 17U || rs1 == 22U || rs1 == 23U);
            if (fp_to_int) {
                if (sew_shift != 1U && sew_shift != 2U) goto illegal; /* SEW=16 (f32->i16/u16) or SEW=32 (f64->i32/u32) */
            } else {
                if (sew_shift != 2U) goto illegal; /* SEW=32 only (i64/u64/f64 -> f32) */
            }
            int32_t wide_lmul = lmul_s + 1;
            if (wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            bool uses_frm = (rs1 == 16U || rs1 == 17U || rs1 == 18U || rs1 == 19U || rs1 == 20U);
            if (uses_frm && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, wide_nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = (rs1 == 22U || rs1 == 23U) ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (fp_to_int) {
                    bool is_signed = (rs1 == 17U || rs1 == 23U);
                    double v = (sew_shift == 1U)
                        ? (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U))
                        : bits_to_f64(vec_get_elem_u(ctx, vs2, i, 8U));
                    res = vec_fp_cvt_to_int(ctx, v, sew_bytes, is_signed, rm);
                } else if (rs1 == 18U) { /* vfncvt.f.xu.w (u64 -> f32) */
                    res = (uint64_t)fp_canon_f32_bits((float)vec_get_elem_u(ctx, vs2, i, 8U));
                } else if (rs1 == 19U) { /* vfncvt.f.x.w (i64 -> f32) */
                    res = (uint64_t)fp_canon_f32_bits((float)vec_get_elem_s(ctx, vs2, i, 8U));
                } else if (rs1 == 20U) { /* vfncvt.f.f.w (f64 -> f32) */
                    uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                    if (fp_is_snan_d(a_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    res = (uint64_t)fp_canon_f32_bits((float)bits_to_f64(a_bits));
                } else { /* rs1 == 21U: vfncvt.rod.f.f.w */
                    res = (uint64_t)vec_fp_cvt_rod_f64_to_f32(ctx, vec_get_elem_u(ctx, vs2, i, 8U));
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        goto illegal;
    }

    /* 4. VFUNARY1 (OPFVV f6=0x13): vfsqrt.v (0), vfrsqrt7.v (4), vfrec7.v (5), vfclass.v (16) */
    if (!is_vf && f6 == 0x13U) {
        if (rs1 != 0U && rs1 != 4U && rs1 != 5U && rs1 != 16U) goto illegal;
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if ((rs1 == 0U || rs1 == 5U) && frm > 4U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t res = 0ULL;
            if (sew_shift == 2U) {
                uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                if (rs1 == 0U) {
                    float a = bits_to_f32(a_bits);
                    if (fp_is_snan_f(a_bits) || a < 0.0f) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    float r = (a_bits == RV_SIGN_MASK_F) ? -0.0f : sqrtf(a);
                    res = (uint64_t)fp_canon_f32_bits(r);
                } else if (rs1 == 4U) {
                    res = (uint64_t)vec_fp_rsqrt7_f32(ctx, a_bits);
                } else if (rs1 == 5U) {
                    res = (uint64_t)vec_fp_rec7_f32(ctx, a_bits, frm);
                } else {
                    res = fp_classify_f32(a_bits);
                }
            } else {
                uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                if (rs1 == 0U) {
                    double a = bits_to_f64(a_bits);
                    if (fp_is_snan_d(a_bits) || a < 0.0) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    double r = (a_bits == RV_SIGN_MASK_D) ? -0.0 : sqrt(a);
                    res = fp_canon_f64(r);
                } else if (rs1 == 4U) {
                    res = vec_fp_rsqrt7_f64(ctx, a_bits);
                } else if (rs1 == 5U) {
                    res = vec_fp_rec7_f64(ctx, a_bits, frm);
                } else {
                    res = fp_classify_f64(a_bits);
                }
            }
            vec_buf_set_elem(out, i, sew_bytes, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 5. FP Comparisons (mask-producing): vmfeq (0x18), vmfle (0x19), vmflt (0x1B), vmfne (0x1C), vmfgt (0x1D vf), vmfge (0x1F vf) */
    if (f6 == 0x18U || f6 == 0x19U || f6 == 0x1BU || f6 == 0x1CU || f6 == 0x1DU || f6 == 0x1FU) {
        if ((f6 == 0x1DU || f6 == 0x1FU) && !is_vf) goto illegal;
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vs2, nreg) || (!is_vf && !vec_aligned_group(rs1, nreg))) goto illegal;
        uint64_t f_scalar = is_vf
            ? ((sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1])
            : 0ULL;
        uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            bool bit = false;
            if (sew_shift == 2U) {
                uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                uint32_t b_bits = is_vf ? (uint32_t)f_scalar : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
                float a = bits_to_f32(a_bits);
                float b = bits_to_f32(b_bits);
                bool a_nan = isnan(a);
                bool b_nan = isnan(b);
                if (f6 == 0x18U || f6 == 0x1CU) {
                    if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = (f6 == 0x18U) ? (!a_nan && !b_nan && a == b) : (a_nan || b_nan || a != b);
                } else if (a_nan || b_nan) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = false;
                } else {
                    if (f6 == 0x19U) bit = (a <= b);
                    else if (f6 == 0x1BU) bit = (a < b);
                    else if (f6 == 0x1DU) bit = (a > b);
                    else bit = (a >= b);
                }
            } else {
                uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                uint64_t b_bits = is_vf ? f_scalar : vec_get_elem_u(ctx, rs1, i, 8U);
                double a = bits_to_f64(a_bits);
                double b = bits_to_f64(b_bits);
                bool a_nan = isnan(a);
                bool b_nan = isnan(b);
                if (f6 == 0x18U || f6 == 0x1CU) {
                    if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = (f6 == 0x18U) ? (!a_nan && !b_nan && a == b) : (a_nan || b_nan || a != b);
                } else if (a_nan || b_nan) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = false;
                } else {
                    if (f6 == 0x19U) bit = (a <= b);
                    else if (f6 == 0x1BU) bit = (a < b);
                    else if (f6 == 0x1DU) bit = (a > b);
                    else bit = (a >= b);
                }
            }
            vec_set_mask_bit(dst_mask, i, bit);
        }
        ctx->vregs[vd << 1] = dst_mask[0];
        ctx->vregs[(vd << 1) + 1] = dst_mask[1];
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 6. vfmerge.vfm (is_vf, f6=0x17, vm=0) & vfmv.v.f (is_vf, f6=0x17, vm=1, vs2=0) */
    if (is_vf && f6 == 0x17U) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t f_scalar = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
        uint64_t out[16];
        if (vm) {
            if (vs2 != 0U) goto illegal;
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                vec_buf_set_elem(out, i, sew_bytes, f_scalar);
            }
        } else {
            if (!vec_aligned_group(vs2, nreg)) goto illegal;
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                uint64_t val = vec_get_mask_bit(ctx, 0U, i) ? f_scalar : vec_get_elem_u(ctx, vs2, i, sew_bytes);
                vec_buf_set_elem(out, i, sew_bytes, val);
            }
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 7. vfslide1up.vf (0x0E) & vfslide1down.vf (0x0F) */
    if (is_vf && (f6 == 0x0EU || f6 == 0x0FU)) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t f_scalar = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t val = (f6 == 0x0EU)
                ? ((i == 0U) ? f_scalar : vec_get_elem_u(ctx, vs2, i - 1U, sew_bytes))
                : ((i == vl - 1U) ? f_scalar : vec_get_elem_u(ctx, vs2, i + 1U, sew_bytes));
            vec_buf_set_elem(out, i, sew_bytes, val);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 8. Widening FP Arithmetic & FMA: 0x30, 0x32, 0x34, 0x36, 0x38, 0x3C..0x3F */
    if (f6 == 0x30U || f6 == 0x32U || f6 == 0x34U || f6 == 0x36U || f6 == 0x38U ||
        (f6 >= 0x3CU && f6 <= 0x3FU)) {
        if (sew_shift != 2U) goto illegal; /* SEW=32 -> EEW=64 only */
        if (frm > 4U) goto illegal;
        int32_t wide_lmul = lmul_s + 1;
        if (wide_lmul > 3) goto illegal;
        uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
        bool vs2_wide = (f6 == 0x34U || f6 == 0x36U);
        uint32_t vs2_nreg = vs2_wide ? wide_nreg : nreg;
        if (!vec_aligned_group(vd, wide_nreg) || !vec_aligned_group(vs2, vs2_nreg) ||
            (!is_vf && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
            goto illegal;
        }
        uint32_t f_scalar_bits = is_vf ? fp_unbox_f32_bits(ctx->fregs[rs1]) : 0U;
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)wide_nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint32_t op1_f32 = is_vf ? f_scalar_bits : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
            if (fp_is_snan_f(op1_f32)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            double op1_d = (double)bits_to_f32(op1_f32);
            uint64_t op1_d_bits = fp_canon_f64(op1_d);

            uint64_t vs2_d_bits;
            if (vs2_wide) {
                vs2_d_bits = vec_get_elem_u(ctx, vs2, i, 8U);
            } else {
                uint32_t vs2_f32 = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                if (fp_is_snan_f(vs2_f32)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                vs2_d_bits = fp_canon_f64((double)bits_to_f32(vs2_f32));
            }
            double vs2_d = bits_to_f64(vs2_d_bits);
            double op1_dc = bits_to_f64(op1_d_bits);
            uint64_t res = 0ULL;
            if (f6 == 0x30U || f6 == 0x34U) { /* vfwadd */
                fp_check_addsub_flags_d(ctx, vs2_d_bits, op1_d_bits, vs2_d, op1_dc, false);
                res = fp_canon_f64(fp_add_f64(vs2_d, op1_dc, frm));
            } else if (f6 == 0x32U || f6 == 0x36U) { /* vfwsub */
                fp_check_addsub_flags_d(ctx, vs2_d_bits, op1_d_bits, vs2_d, op1_dc, true);
                res = fp_canon_f64(fp_add_f64(vs2_d, bits_to_f64(op1_d_bits ^ RV_SIGN_MASK_D), frm));
            } else if (f6 == 0x38U) { /* vfwmul */
                if ((isinf(vs2_d) && op1_dc == 0.0) || (vs2_d == 0.0 && isinf(op1_dc))) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                }
                res = fp_canon_f64(vs2_d * op1_dc);
            } else { /* 0x3C..0x3F: vfwmacc, vfwnmacc, vfwmsac, vfwnmsac */
                uint64_t vd_d_bits = vec_get_elem_u(ctx, vd, i, 8U);
                if (fp_is_snan_d(vd_d_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                bool neg_prod = (f6 & 1U) != 0U;
                bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                double a_f = bits_to_f64(neg_prod ? (op1_d_bits ^ RV_SIGN_MASK_D) : op1_d_bits);
                double c_f = bits_to_f64(neg_add ? (vd_d_bits ^ RV_SIGN_MASK_D) : vd_d_bits);
                res = fp_canon_f64(fp_fma_f64(ctx, a_f, vs2_d, c_f, frm));
            }
            vec_buf_set_elem(out, i, 8U, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)wide_nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 9. Single-width FP ALU, Min/Max, Sgnj, Div, Mul, FMA */
    if (sew_shift != 2U && sew_shift != 3U) goto illegal;
    if ((f6 == 0x21U || f6 == 0x27U) && !is_vf) goto illegal;
    bool valid_f6 = (f6 == 0x00U || f6 == 0x02U || f6 == 0x04U || f6 == 0x06U ||
                     f6 == 0x08U || f6 == 0x09U || f6 == 0x0AU ||
                     f6 == 0x20U || f6 == 0x21U || f6 == 0x24U || f6 == 0x27U ||
                     (f6 >= 0x28U && f6 <= 0x2FU));
    if (!valid_f6) goto illegal;
    bool uses_frm = (f6 == 0x00U || f6 == 0x02U || f6 == 0x20U || f6 == 0x21U ||
                     f6 == 0x24U || f6 == 0x27U || (f6 >= 0x28U && f6 <= 0x2FU));
    if (uses_frm && frm > 4U) goto illegal;
    if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) ||
        (!is_vf && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        goto illegal;
    }
    uint64_t f_scalar = is_vf
        ? ((sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1])
        : 0ULL;
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t res = 0ULL;
        if (sew_shift == 2U) {
            uint32_t vs2_b = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
            uint32_t op1_b = is_vf ? (uint32_t)f_scalar : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
            float vs2_f = bits_to_f32(vs2_b);
            float op1_f = bits_to_f32(op1_b);
            switch (f6) {
                case 0x00U: /* vfadd */
                    fp_check_addsub_flags_f(ctx, vs2_b, op1_b, vs2_f, op1_f, false);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(vs2_f, op1_f, frm));
                    break;
                case 0x02U: /* vfsub */
                    fp_check_addsub_flags_f(ctx, vs2_b, op1_b, vs2_f, op1_f, true);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(vs2_f, bits_to_f32(op1_b ^ RV_SIGN_MASK_F), frm));
                    break;
                case 0x27U: /* vfrsub: op1 - vs2 */
                    fp_check_addsub_flags_f(ctx, op1_b, vs2_b, op1_f, vs2_f, true);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(op1_f, bits_to_f32(vs2_b ^ RV_SIGN_MASK_F), frm));
                    break;
                case 0x04U: /* vfmin */
                    res = (uint64_t)fp_minmax_f32(ctx, vs2_b, op1_b, false);
                    break;
                case 0x06U: /* vfmax */
                    res = (uint64_t)fp_minmax_f32(ctx, vs2_b, op1_b, true);
                    break;
                case 0x08U: /* vfsgnj */
                    res = (uint64_t)((vs2_b & ~RV_SIGN_MASK_F) | (op1_b & RV_SIGN_MASK_F));
                    break;
                case 0x09U: /* vfsgnjn */
                    res = (uint64_t)((vs2_b & ~RV_SIGN_MASK_F) | ((~op1_b) & RV_SIGN_MASK_F));
                    break;
                case 0x0AU: /* vfsgnjx */
                    res = (uint64_t)(vs2_b ^ (op1_b & RV_SIGN_MASK_F));
                    break;
                case 0x24U: /* vfmul */
                    if (fp_is_snan_f(vs2_b) || fp_is_snan_f(op1_b) ||
                        (isinf(vs2_f) && op1_f == 0.0f) || (vs2_f == 0.0f && isinf(op1_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    res = (uint64_t)fp_canon_f32_bits(vs2_f * op1_f);
                    break;
                case 0x20U: /* vfdiv: vs2 / op1 */
                    if (fp_is_snan_f(vs2_b) || fp_is_snan_f(op1_b) ||
                        (vs2_f == 0.0f && op1_f == 0.0f) || (isinf(vs2_f) && isinf(op1_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (op1_f == 0.0f && !isnan(vs2_f) && !isinf(vs2_f)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = (uint64_t)fp_canon_f32_bits(vs2_f / op1_f);
                    break;
                case 0x21U: /* vfrdiv: op1 / vs2 */
                    if (fp_is_snan_f(op1_b) || fp_is_snan_f(vs2_b) ||
                        (op1_f == 0.0f && vs2_f == 0.0f) || (isinf(op1_f) && isinf(vs2_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (vs2_f == 0.0f && !isnan(op1_f) && !isinf(op1_f)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = (uint64_t)fp_canon_f32_bits(op1_f / vs2_f);
                    break;
                default: { /* 0x28..0x2F FMA */
                    uint32_t vd_b = (uint32_t)vec_get_elem_u(ctx, vd, i, 4U);
                    bool is_macc = (f6 & 4U) != 0U;
                    uint32_t m1_b = op1_b;
                    uint32_t m2_b = is_macc ? vs2_b : vd_b;
                    uint32_t add_b = is_macc ? vd_b : vs2_b;
                    if (fp_is_snan_f(m1_b) || fp_is_snan_f(m2_b) || fp_is_snan_f(add_b)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    bool neg_prod = (f6 & 1U) != 0U;
                    bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                    float a_f = bits_to_f32(neg_prod ? (m1_b ^ RV_SIGN_MASK_F) : m1_b);
                    float b_f = bits_to_f32(m2_b);
                    float c_f = bits_to_f32(neg_add ? (add_b ^ RV_SIGN_MASK_F) : add_b);
                    res = (uint64_t)fp_canon_f32_bits(fp_fma_f32(ctx, a_f, b_f, c_f, frm));
                    break;
                }
            }
        } else {
            uint64_t vs2_b = vec_get_elem_u(ctx, vs2, i, 8U);
            uint64_t op1_b = is_vf ? f_scalar : vec_get_elem_u(ctx, rs1, i, 8U);
            double vs2_d = bits_to_f64(vs2_b);
            double op1_d = bits_to_f64(op1_b);
            switch (f6) {
                case 0x00U:
                    fp_check_addsub_flags_d(ctx, vs2_b, op1_b, vs2_d, op1_d, false);
                    res = fp_canon_f64(fp_add_f64(vs2_d, op1_d, frm));
                    break;
                case 0x02U:
                    fp_check_addsub_flags_d(ctx, vs2_b, op1_b, vs2_d, op1_d, true);
                    res = fp_canon_f64(fp_add_f64(vs2_d, bits_to_f64(op1_b ^ RV_SIGN_MASK_D), frm));
                    break;
                case 0x27U:
                    fp_check_addsub_flags_d(ctx, op1_b, vs2_b, op1_d, vs2_d, true);
                    res = fp_canon_f64(fp_add_f64(op1_d, bits_to_f64(vs2_b ^ RV_SIGN_MASK_D), frm));
                    break;
                case 0x04U:
                    res = fp_minmax_f64(ctx, vs2_b, op1_b, false);
                    break;
                case 0x06U:
                    res = fp_minmax_f64(ctx, vs2_b, op1_b, true);
                    break;
                case 0x08U:
                    res = (vs2_b & ~RV_SIGN_MASK_D) | (op1_b & RV_SIGN_MASK_D);
                    break;
                case 0x09U:
                    res = (vs2_b & ~RV_SIGN_MASK_D) | ((~op1_b) & RV_SIGN_MASK_D);
                    break;
                case 0x0AU:
                    res = vs2_b ^ (op1_b & RV_SIGN_MASK_D);
                    break;
                case 0x24U:
                    if (fp_is_snan_d(vs2_b) || fp_is_snan_d(op1_b) ||
                        (isinf(vs2_d) && op1_d == 0.0) || (vs2_d == 0.0 && isinf(op1_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    res = fp_canon_f64(vs2_d * op1_d);
                    break;
                case 0x20U:
                    if (fp_is_snan_d(vs2_b) || fp_is_snan_d(op1_b) ||
                        (vs2_d == 0.0 && op1_d == 0.0) || (isinf(vs2_d) && isinf(op1_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (op1_d == 0.0 && !isnan(vs2_d) && !isinf(vs2_d)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = fp_canon_f64(vs2_d / op1_d);
                    break;
                case 0x21U:
                    if (fp_is_snan_d(op1_b) || fp_is_snan_d(vs2_b) ||
                        (op1_d == 0.0 && vs2_d == 0.0) || (isinf(op1_d) && isinf(vs2_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (vs2_d == 0.0 && !isnan(op1_d) && !isinf(op1_d)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = fp_canon_f64(op1_d / vs2_d);
                    break;
                default: { /* 0x28..0x2F FMA */
                    uint64_t vd_b = vec_get_elem_u(ctx, vd, i, 8U);
                    bool is_macc = (f6 & 4U) != 0U;
                    uint64_t m1_b = op1_b;
                    uint64_t m2_b = is_macc ? vs2_b : vd_b;
                    uint64_t add_b = is_macc ? vd_b : vs2_b;
                    if (fp_is_snan_d(m1_b) || fp_is_snan_d(m2_b) || fp_is_snan_d(add_b)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    bool neg_prod = (f6 & 1U) != 0U;
                    bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                    double a_d = bits_to_f64(neg_prod ? (m1_b ^ RV_SIGN_MASK_D) : m1_b);
                    double b_d = bits_to_f64(m2_b);
                    double c_d = bits_to_f64(neg_add ? (add_b ^ RV_SIGN_MASK_D) : add_b);
                    res = fp_canon_f64(fp_fma_f64(ctx, a_d, b_d, c_d, frm));
                    break;
                }
            }
        }
        vec_buf_set_elem(out, i, sew_bytes, res);
    }
    memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;
illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}


#endif /* AEROVM_RV64_RVV_FP_H */

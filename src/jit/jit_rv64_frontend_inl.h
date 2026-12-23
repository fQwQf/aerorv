/* RISC-V 64 Pass-1 instruction classifier for AeroVM's cross-ISA JIT pipeline. */
/* ============================================================================
 * Pass 1: Instruction Classification, Decode, Trace-Inlining & Usage Analysis
 * ========================================================================== */

static uint8_t jit_classify_system(const aerovm_cpu_t *ctx, uint32_t insn, uint32_t flags,
                                   bool *out_is_term, bool *out_uses_slow,
                                   bool *out_is_status_csr) {
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t f7  = (insn >> 25) & 0x7FU;
    int priv     = (int)(flags & 3U);

    *out_is_status_csr = false;

    if (f3 == 0U) {
        if (insn == 0x00000073U) { /* ECALL */
            *out_is_term = true;
            if ((flags & TB_FLAG_ECALL_U_DELEG) != 0U) {
                return IKIND_INLINE;
            }
            return IKIND_SYS_HELPER;
        }
        if (insn == 0x00100073U) { /* EBREAK */
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        }
        if (insn == 0x10200073U) { /* SRET */
            *out_is_term = true;
            if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U || priv < RV_PRIV_S || (priv == RV_PRIV_S && (flags & TB_FLAG_TSR) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        if (insn == 0x30200073U) { /* MRET */
            *out_is_term = true;
            if (priv != RV_PRIV_M) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        if (insn == 0x10500073U) { /* WFI */
            *out_is_term = true;
            if (priv == RV_PRIV_U || (priv == RV_PRIV_S && (flags & TB_FLAG_TW) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_SYS_HELPER;
        }
        if (f7 == 0x09U && rd == 0U) { /* SFENCE.VMA */
            *out_is_term = true;
            if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U || priv < RV_PRIV_S || (priv == RV_PRIV_S && (flags & TB_FLAG_TVM) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        *out_is_term = true;
        return IKIND_ILLEGAL;
    }

    if (f3 == 4U || (ctx->isa.ext_mask & AEROVM_EXT_ZICSR) == 0ULL) {
        *out_is_term = true;
        return IKIND_ILLEGAL;
    }

    uint32_t csr = (insn >> 20) & 0xFFFU;
    if ((((csr >> 8) & 0x3U) == (uint32_t)RV_PRIV_S) && (ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U) {
        *out_is_term = true;
        return IKIND_SYS_HELPER;
    }
    if (csr == RV_CSR_MSTATUS || csr == RV_CSR_SSTATUS ||
        csr == RV_CSR_FFLAGS || csr == RV_CSR_FRM || csr == RV_CSR_FCSR ||
        csr == RV_CSR_VSTART || csr == RV_CSR_VXSAT || csr == RV_CSR_VXRM ||
        csr == RV_CSR_VCSR || csr == RV_CSR_VL || csr == RV_CSR_VTYPE || csr == RV_CSR_VLENB) {
        *out_is_status_csr = true;
    }

    int req_priv = (int)((csr >> 8) & 0x3U);
    if (priv < req_priv) {
        *out_is_term = true;
        return IKIND_SYS_HELPER; /* execute_csr sets exact tval = insn! */
    }

    bool is_pure_read = (f3 == 2U || f3 == 3U || f3 == 6U || f3 == 7U) && (rs1 == 0U);
    bool is_read_only = (((csr >> 10) & 0x3U) == 0x3U);
    if (!is_pure_read && is_read_only) {
        *out_is_term = true;
        return IKIND_SYS_HELPER; /* execute_csr sets exact tval = insn! */
    }

    switch (csr) {
        /* FP CSRs: fflags, frm, fcsr (inline when FP_ON, trapping via helper_csr when FS=OFF!) */
        case RV_CSR_FFLAGS:
            if ((flags & TB_FLAG_FP_ON) == 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            return IKIND_INLINE;
        case RV_CSR_FRM:
        case RV_CSR_FCSR:
            if ((flags & TB_FLAG_FP_ON) == 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            if (!is_pure_read) {
                *out_is_term = true; /* FRM may change TB_FLAG_FRM */
            }
            return IKIND_INLINE;

        /* SATP: pure read inline; write inline inside rv64_jit_run (trapping TVM -> helper_csr) */
        case RV_CSR_SATP:
            if (priv == RV_PRIV_S && (flags & TB_FLAG_TVM) != 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            if (!is_pure_read) {
                *out_is_term = true;
                if (ctx->isa.mmu_modes != (AEROVM_MMU_BARE | AEROVM_MMU_SV39)) {
                    return IKIND_SYS_HELPER;
                }
            }
            return IKIND_INLINE;

        /* Pure read-only CSRs */
        case RV_CSR_MHARTID:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_TIME:
            /* Pure read of time stays inline mid-TB on both backends via the
             * CLINT-flushing rdtime_at helper (no TB exit). */
            if (is_pure_read && ((flags & TB_FLAG_TIME_OK) != 0U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_MCYCLE:
        case RV_CSR_MINSTRET:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_CYCLE:
        case RV_CSR_INSTRET:
            if (is_pure_read && priv == RV_PRIV_M) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_SIP:
            if (is_pure_read && ((flags & TB_FLAG_CLINT_TICK) == 0U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_MSTATUS:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;

        /* Simple non-side-effect S/M CSRs: full R/W/RS/RC/RWI/RSI/RCI inline! */
        case RV_CSR_SSCRATCH:
        case RV_CSR_MSCRATCH:
        case RV_CSR_SEPC:
        case RV_CSR_SCAUSE:
        case RV_CSR_STVAL:
        case RV_CSR_STVEC:
            return IKIND_INLINE;

        /* SSTATUS: pure reads + CSRRCI inline; CSRRSI inline with cold IRQ check; register writes terminate TB */
        case RV_CSR_SSTATUS:
            if (is_pure_read || f3 == 7U) {
                return IKIND_INLINE;
            }
            if (f3 == 6U) {
                if ((rs1 & 2U) != 0U) {
                    *out_uses_slow = true; /* cold conditional IRQ exit stub */
                }
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_INLINE;

        /* SIE: pure reads inline; writes terminate TB to recheck pending IRQs */
        case RV_CSR_SIE:
            if (!is_pure_read) {
                *out_is_term = true;
            }
            return IKIND_INLINE;

        default:
            /* ALL other CSRs (mcycle, minstret, cycle, instret, misa, medeleg, mideleg, mie,
             * mtvec, mcounteren, scounteren, mip, pmp*, mvendorid, unknown CSRs, etc.)!
             */
            *out_is_term = true;
            return IKIND_SYS_HELPER;
    }
}


static uint8_t jit_classify_insn(const aerovm_cpu_t *ctx, const rv64_jit_state_t *jit, uint32_t insn, uint32_t flags,
                                 bool *out_is_term, bool *out_uses_slow,
                                 bool *out_uses_fp_flags, bool *out_writes_fp,
                                 bool *out_is_fp_op, bool *out_is_vec_op, bool *out_is_status_csr) {
    uint32_t op  = insn & 0x7FU;
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t f7  = (insn >> 25) & 0x7FU;
    uint64_t ext = ctx->isa.ext_mask;
    bool has_f   = (ext & AEROVM_EXT_F) != 0ULL;
    bool has_d   = (ext & AEROVM_EXT_D) != 0ULL;
    bool fp_on   = has_f && ((flags & TB_FLAG_FP_ON) != 0U);
    bool vs_on   = ((ext & AEROVM_EXT_V) != 0ULL) && ((flags & TB_FLAG_VS_ON) != 0U);

    *out_is_term = false;
    *out_uses_slow = false;
    *out_uses_fp_flags = false;
    *out_writes_fp = false;
    *out_is_fp_op = false;
    *out_is_vec_op = false;
    *out_is_status_csr = false;

    switch (op) {
        case 0x37U: /* LUI */
        case 0x17U: /* AUIPC */
            return IKIND_INLINE;

        case 0x13U: { /* OP-IMM (+ Zbb + Zbs) */
            if (f3 == 0U || f3 == 2U || f3 == 3U || f3 == 4U || f3 == 6U || f3 == 7U) return IKIND_INLINE;
            uint32_t top6 = insn >> 26;
            uint32_t imm12 = (insn >> 20) & 0xFFFU;
            if (f3 == 1U) {
                if (top6 == 0x00U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBS) && (top6 == 0x0AU || top6 == 0x12U || top6 == 0x1AU)) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBB) && (imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U ||
                                                imm12 == 0x604U || imm12 == 0x605U)) return IKIND_INLINE;
            } else if (f3 == 5U) {
                if (top6 == 0x00U || top6 == 0x10U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBS) && top6 == 0x12U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBB) && (top6 == 0x18U || imm12 == 0x287U || imm12 == 0x6B8U)) return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x1BU: { /* OP-IMM-32 (+ Zba SLLI.UW + Zbb CLZW/CTZW/CPOPW/RORIW) */
            if (f3 == 0U) return IKIND_INLINE;
            uint32_t top6 = insn >> 26;
            uint32_t imm12 = (insn >> 20) & 0xFFFU;
            if (f3 == 1U) {
                if (f7 == 0x00U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBA) && top6 == 0x02U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBB) && (imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U)) return IKIND_INLINE;
            } else if (f3 == 5U) {
                if (f7 == 0x00U || f7 == 0x20U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBB) && f7 == 0x30U) return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x33U: /* OP (+ RV64M + Zba/Zbb/Zbs + Zicond) */
            if (f7 == 0x00U) return IKIND_INLINE;
            if (f7 == 0x01U && (ext & AEROVM_EXT_M)) return IKIND_INLINE;
            if (f7 == 0x20U && (f3 == 0U || f3 == 5U)) return IKIND_INLINE;
            if (f7 == 0x20U && (ext & AEROVM_EXT_ZBB) && (f3 == 4U || f3 == 6U || f3 == 7U)) return IKIND_INLINE;
            if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA) && (f3 == 2U || f3 == 4U || f3 == 6U)) return IKIND_INLINE;
            if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB) && f3 >= 4U) return IKIND_INLINE;
            if (f7 == 0x07U && (ext & AEROVM_EXT_ZICOND) && (f3 == 5U || f3 == 7U)) return IKIND_INLINE;
            if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB) && (f3 == 1U || f3 == 5U)) return IKIND_INLINE;
            if ((ext & AEROVM_EXT_ZBS) && (f7 == 0x14U || f7 == 0x24U || f7 == 0x34U) && f3 == 1U) return IKIND_INLINE;
            if ((ext & AEROVM_EXT_ZBS) && f7 == 0x24U && f3 == 5U) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x3BU: /* OP-32 (+ RV64M + Zba *.UW + Zbb ZEXT.H/ROLW/RORW) */
            if (f7 == 0x01U && (ext & AEROVM_EXT_M) && (f3 == 0U || f3 >= 4U)) return IKIND_INLINE;
            if (f7 == 0x04U && f3 == 0U && (ext & AEROVM_EXT_ZBA)) return IKIND_INLINE;
            if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA) && (f3 == 2U || f3 == 4U || f3 == 6U)) return IKIND_INLINE;
            if (f7 == 0x04U && f3 == 4U && rs2 == 0U && (ext & AEROVM_EXT_ZBB)) return IKIND_INLINE;
            if ((f3 == 0U || f3 == 5U) && (f7 == 0x00U || f7 == 0x20U)) return IKIND_INLINE;
            if (f3 == 1U && f7 == 0x00U) return IKIND_INLINE;
            if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB) && (f3 == 1U || f3 == 5U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x03U: /* LOAD */
            if (f3 != 7U) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x23U: /* STORE */
            if (f3 <= 3U) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x07U: /* LOAD-FP (FLW, FLD) + Vector Load (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!fp_on || (f3 == 3U && !has_d)) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_uses_slow = true;
                *out_writes_fp = true;
                *out_is_fp_op = true;
                return IKIND_INLINE;
            }
            if (!vs_on || (f3 != 0U && f3 != 5U && f3 != 6U && f3 != 7U)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_vec_op = true;
            *out_uses_slow = true;
            {
                bool vm = ((insn >> 25) & 0x1U) != 0U;
                uint32_t mop = (insn >> 26) & 0x3U;
                uint32_t mew = (insn >> 28) & 0x1U;
                uint32_t nf  = (insn >> 29) & 0x7U;
                if (mop == 0U && mew == 0U && vm) {
                    if (rs2 == 0x00U && nf == 0U) {
                        return IKIND_INLINE;
                    }
                    if (rs2 == 0x08U) {
                        uint32_t nreg = nf + 1U;
                        if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                            jit_vec_aligned_group(rd, nreg)) {
                            return IKIND_INLINE;
                        }
                    }
                }
            }
            return IKIND_VEC_MID;

        case 0x27U: /* STORE-FP (FSW, FSD) + Vector Store (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!fp_on || (f3 == 3U && !has_d)) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_uses_slow = true;
                *out_is_fp_op = true;
                return IKIND_INLINE;
            }
            if (!vs_on || (f3 != 0U && f3 != 5U && f3 != 6U && f3 != 7U)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_vec_op = true;
            *out_uses_slow = true;
            {
                bool vm = ((insn >> 25) & 0x1U) != 0U;
                uint32_t mop = (insn >> 26) & 0x3U;
                uint32_t mew = (insn >> 28) & 0x1U;
                uint32_t nf  = (insn >> 29) & 0x7U;
                if (mop == 0U && mew == 0U && vm) {
                    if (rs2 == 0x00U && nf == 0U) {
                        return IKIND_INLINE;
                    }
                    if (rs2 == 0x08U && f3 == 0U) {
                        uint32_t nreg = nf + 1U;
                        if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                            jit_vec_aligned_group(rd, nreg)) {
                            return IKIND_INLINE;
                        }
                    }
                }
            }
            return IKIND_VEC_MID;

        case 0x2FU: { /* RV64A Atomics */
            if ((ext & AEROVM_EXT_A) == 0ULL || (f3 != 2U && f3 != 3U)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            uint32_t f5 = (insn >> 27) & 0x1FU;
            if (f5 == 0x02U) {
                if (rs2 != 0U) { *out_is_term = true; return IKIND_ILLEGAL; }
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            if (f5 == 0x03U || f5 == 0x01U || f5 == 0x00U || f5 == 0x04U ||
                f5 == 0x0CU || f5 == 0x08U || f5 == 0x10U || f5 == 0x14U ||
                f5 == 0x18U || f5 == 0x1CU) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x43U:
        case 0x47U:
        case 0x4BU:
        case 0x4FU: { /* FMADD / FMSUB / FNMSUB / FNMADD */
            uint32_t fmt = (insn >> 25) & 0x3U;
            uint32_t eff_rm = jit_eff_rm(f3, flags);
            if (!fp_on || (fmt != 0U && fmt != 1U) || (fmt == 1U && !has_d) || eff_rm > 4U) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_fp_op = true;
            if (jit->has_fma3 && eff_rm != 2U) {
                *out_uses_fp_flags = true;
                *out_writes_fp = true;
                return IKIND_INLINE;
            }
            return IKIND_FP_MID;
        }

        case 0x53U: { /* OP-FP */
            if (!fp_on || (((f7 & 1U) != 0U || f7 == 0x20U) && !has_d)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            switch (f7) {
                case 0x00U: case 0x01U: /* FADD.S/D */
                case 0x04U: case 0x05U: { /* FSUB.S/D */
                    uint32_t eff_rm = jit_eff_rm(f3, flags);
                    if (eff_rm > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    if (eff_rm != 2U) {
                        *out_uses_fp_flags = true;
                        *out_writes_fp = true;
                        return IKIND_INLINE;
                    }
                    return IKIND_FP_MID;
                }
                case 0x08U: case 0x09U: /* FMUL.S/D */
                case 0x0CU: case 0x0DU: { /* FDIV.S/D */
                    if (jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                }
                case 0x2CU: case 0x2DU: { /* FSQRT.S/D */
                    if (rs2 != 0U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                }
                case 0x10U: case 0x11U: /* FSGNJ/N/X.S/D */
                    if (f3 > 2U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x14U: case 0x15U: /* FMIN/FMAX.S/D (inline fast path + NaN/±0.0 cold fallback!) */
                    if (f3 > 1U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x20U: /* FCVT.S.D */
                    if (rs2 != 1U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x21U: /* FCVT.D.S */
                    if (rs2 != 0U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x50U: case 0x51U: /* FLE/FLT/FEQ.S/D */
                    if (f3 > 2U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    return IKIND_INLINE;
                case 0x60U: case 0x61U: { /* FCVT.{W,WU,L,LU}.{S,D} (inline SSE2 for RNE/RTZ + exact NaN/ovf/NX!) */
                    uint32_t eff_rm = jit_eff_rm(f3, flags);
                    if (rs2 > 3U || eff_rm > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    if (eff_rm == 0U || eff_rm == 1U) {
                        *out_uses_fp_flags = true;
                        return IKIND_INLINE;
                    }
                    return IKIND_FP_MID;
                }
                case 0x68U: case 0x69U: /* FCVT.{S,D}.{W,WU,L,LU} */
                    if (rs2 > 3U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x70U: case 0x71U: /* FMV.X.{W,D} / FCLASS.{S,D} */
                    if (rs2 != 0U || (f3 != 0U && f3 != 1U)) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    return (f3 == 0U) ? IKIND_INLINE : IKIND_FP_MID;
                case 0x78U: case 0x79U: /* FMV.{W,D}.X */
                    if (rs2 != 0U || f3 != 0U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                default:
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
            }
        }

        case 0x57U: { /* OP-V (RVV 1.0 — mid-TB + inline SSE2, never terminates TB when vs_on!) */
            if (!vs_on) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            if (f3 == 1U || f3 == 5U) {
                if (!fp_on) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_is_fp_op = true;
            }
            *out_is_vec_op = true;
            if (f3 == 7U) {
                bool is_vsetvli  = (insn & 0x80000000U) == 0U;
                bool is_vsetivli = (insn & 0xC0000000U) == 0xC0000000U;
                if ((is_vsetvli && !(rs1 == 0U && rd == 0U)) || is_vsetivli) {
                    uint64_t zimm = is_vsetivli ? (uint64_t)((insn >> 20) & 0x3FFU)
                                                : (uint64_t)((insn >> 20) & 0x7FFU);
                    uint32_t ss = 0U, vm_max = 0U, nr = 0U;
                    int32_t lm = 0;
                    if (jit_vec_decode_vtype(zimm, &ss, &lm, &vm_max, &nr)) {
                        return IKIND_INLINE;
                    }
                }
                *out_uses_slow = true;
                return IKIND_VEC_MID;
            }
            bool vm = ((insn >> 25) & 0x1U) != 0U;
            uint32_t f6 = (insn >> 26) & 0x3FU;
            if (f3 == 3U && f6 == 0x27U && vm) {
                uint32_t nreg = rs1 + 1U;
                if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                    jit_vec_aligned_group(rd, nreg) && jit_vec_aligned_group(rs2, nreg)) {
                    return IKIND_INLINE;
                }
            }
            *out_uses_slow = true;
            if (f6 == 0x18U || f6 == 0x19U) {
                if (f3 == 0U || f3 == 3U || f3 == 4U) return IKIND_INLINE;
            }
            if (f3 == 2U && f6 == 0x10U && (rs1 == 0x10U || rs1 == 0x11U)) return IKIND_INLINE;
            if (f3 == 2U && f6 == 0x12U && vm && rs1 >= 2U && rs1 <= 7U) return IKIND_INLINE;
            if ((f3 == 2U || f3 == 6U) && f6 == 0x25U && vm) return IKIND_INLINE;
            if (vm && (f3 == 0U || f3 == 3U || f3 == 4U)) {
                if ((f6 == 0x17U && rs2 == 0U) ||
                    f6 == 0x00U ||
                    (f6 == 0x02U && f3 != 3U) ||
                    (f6 == 0x03U && f3 != 0U) ||
                    f6 == 0x09U || f6 == 0x0AU || f6 == 0x0BU) {
                    return IKIND_INLINE;
                }
            }
            return IKIND_VEC_MID;
        }

        case 0x63U: /* BRANCH */
            *out_is_term = true;
            if (f3 == 2U || f3 == 3U) return IKIND_ILLEGAL;
            return IKIND_INLINE;

        case 0x6FU: /* JAL */
            *out_is_term = true;
            return IKIND_INLINE;

        case 0x67U: /* JALR */
            *out_is_term = true;
            if (f3 != 0U) return IKIND_ILLEGAL;
            return IKIND_INLINE;

        case 0x0FU: /* FENCE, FENCE.I, Zicboz cbo.zero */
            if (f3 == 0U) return IKIND_INLINE;
            if (f3 == 1U && (ext & AEROVM_EXT_ZIFENCEI)) {
                if (jit != NULL && jit->is_smp) {
                    *out_is_term = true;
                }
                return IKIND_INLINE;
            }
            if (f3 == 2U && (ext & AEROVM_EXT_ZICBOZ) && (insn & 0xFFF07F80U) == 0x00402000U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x73U: /* SYSTEM / CSRs */
            return jit_classify_system(ctx, insn, flags, out_is_term, out_uses_slow, out_is_status_csr);

        case 0x0BU:
        case 0x2BU:
        case 0x5BU:
        case 0x7BU: {
            uint32_t slot = (op == 0x0BU) ? 0U : (op == 0x2BU) ? 1U : (op == 0x5BU) ? 2U : 3U;
            *out_is_term = true;
            if (ctx->machine != NULL && ((ctx->machine->custom_insn_mask >> slot) & 1U) != 0U) {
                return IKIND_SYS_HELPER;
            }
            return IKIND_ILLEGAL;
        }

        default:
            *out_is_term = true;
            return IKIND_ILLEGAL;
    }
}


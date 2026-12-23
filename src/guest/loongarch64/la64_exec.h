/* LoongArch64 v1.10 floating-point helpers & single-instruction execution semantics. */
#ifndef AEROVM_LA64_EXEC_H
#define AEROVM_LA64_EXEC_H

/* Update LA64 FCSR0 Cause[28:24] & Flags[20:16] (1=I, 2=U, 4=O, 8=Z, 16=V).
 * Returns true iff an enabled FPE trap must be raised synchronously. */
static inline bool la64_update_fcsr0_exc(aerovm_cpu_t *ctx, uint32_t exc) {
    exc &= 0x1FU;
    ctx->la64.fcsr0 = (ctx->la64.fcsr0 & ~(0x1FU << 24)) | (exc << 24);
    if (exc == 0U) return false;
    if ((ctx->la64.fcsr0 & 0x1FU & exc) != 0U) return true;
    ctx->la64.fcsr0 |= (exc << 16);
    return false;
}

static inline bool la64_ftint_exec(aerovm_cpu_t *ctx, double v, uint32_t rm,
                                   bool is_64, uint64_t *out_bits) {
    uint32_t exc = 0U;
    if (__builtin_isnan(v)) {
        *out_bits = 0ULL;
        exc = 16U; /* FP_INVALID (LA64 v1.10 returns 0 on NaN!) */
    } else {
        double r = la64_round_f64_rm(v, rm);
        if (!is_64) {
            if (r >= 2147483648.0) {
                *out_bits = (uint32_t)INT32_MAX;
                exc = 16U;
            } else if (r < -2147483648.0) {
                *out_bits = (uint32_t)INT32_MIN;
                exc = 16U;
            } else {
                *out_bits = (uint32_t)(int32_t)r;
                if (r != v) exc = 1U; /* FP_INEXACT */
            }
        } else {
            if (r >= 9223372036854775808.0) {
                *out_bits = (uint64_t)INT64_MAX;
                exc = 16U;
            } else if (r < -9223372036854775808.0) {
                *out_bits = (uint64_t)INT64_MIN;
                exc = 16U;
            } else {
                *out_bits = (uint64_t)(int64_t)r;
                if (r != v) exc = 1U; /* FP_INEXACT */
            }
        }
    }
    return la64_update_fcsr0_exc(ctx, exc);
}

static inline bool la64_frint_exec(aerovm_cpu_t *ctx, bool is_s, uint64_t in_bits, uint64_t *out_bits) {
    uint32_t rm = (ctx->la64.fcsr0 >> 8) & 3U;
    uint32_t exc = 0U;
    if (is_s) {
        uint32_t u = (uint32_t)in_bits;
        float fv = bits_to_f32(u);
        if (__builtin_isnan(fv)) {
            if ((u & 0x00400000U) == 0U) exc = 16U;
            *out_bits = RV_CANONICAL_NAN_F;
        } else {
            double r = la64_round_f64_rm((double)fv, rm);
            if (r != (double)fv) exc = 1U;
            *out_bits = (uint64_t)f32_to_bits((float)r);
        }
    } else {
        double dv = bits_to_f64(in_bits);
        if (__builtin_isnan(dv)) {
            if ((in_bits & 0x0008000000000000ULL) == 0ULL) exc = 16U;
            *out_bits = RV_CANONICAL_NAN_D;
        } else {
            double r = la64_round_f64_rm(dv, rm);
            if (r != dv) exc = 1U;
            *out_bits = f64_to_bits(r);
        }
    }
    return la64_update_fcsr0_exc(ctx, exc);
}

static inline bool la64_flogb_exec(aerovm_cpu_t *ctx, bool is_s, uint64_t in_bits, uint64_t *out_bits) {
    uint32_t exc = 0U;
    if (is_s) {
        uint32_t u = (uint32_t)in_bits;
        uint32_t exp = (u >> 23) & 0xFFU;
        uint32_t frac = u & 0x7FFFFFU;
        if (exp == 0xFFU && frac != 0U) {
            if ((u & 0x00400000U) == 0U) exc = 16U;
            *out_bits = RV_CANONICAL_NAN_F;
        } else if ((u & 0x7FFFFFFFU) == 0U) {
            exc = 8U; /* FP_DIV0 */
            *out_bits = 0xFF800000ULL;
        } else if ((u >> 31) != 0U) {
            exc = 16U; /* FP_INVALID for negative input */
            *out_bits = RV_CANONICAL_NAN_F;
        } else if (exp == 0xFFU) {
            *out_bits = 0x7F800000ULL;
        } else if (exp == 0U) {
            int lz = __builtin_clz(frac) - 8;
            *out_bits = (uint64_t)f32_to_bits((float)(-126 - lz));
        } else {
            *out_bits = (uint64_t)f32_to_bits((float)((int)exp - 127));
        }
    } else {
        uint32_t exp = (uint32_t)((in_bits >> 52) & 0x7FFULL);
        uint64_t frac = in_bits & 0x000FFFFFFFFFFFFFULL;
        if (exp == 0x7FFU && frac != 0ULL) {
            if ((in_bits & 0x0008000000000000ULL) == 0ULL) exc = 16U;
            *out_bits = RV_CANONICAL_NAN_D;
        } else if ((in_bits & 0x7FFFFFFFFFFFFFFFULL) == 0ULL) {
            exc = 8U; /* FP_DIV0 */
            *out_bits = 0xFFF0000000000000ULL;
        } else if ((in_bits >> 63) != 0ULL) {
            exc = 16U; /* FP_INVALID for negative input */
            *out_bits = RV_CANONICAL_NAN_D;
        } else if (exp == 0x7FFU) {
            *out_bits = 0x7FF0000000000000ULL;
        } else if (exp == 0U) {
            int lz = __builtin_clzll(frac) - 11;
            *out_bits = f64_to_bits((double)(-1022 - lz));
        } else {
            *out_bits = f64_to_bits((double)((int)exp - 1023));
        }
    }
    return la64_update_fcsr0_exc(ctx, exc);
}

static uint32_t la64_fclass_f32(uint32_t bits) {
    uint32_t sign = bits >> 31;
    uint32_t exp  = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp == 0xFFU && frac != 0U) return ((frac & 0x400000U) != 0U) ? (1U << 1) : (1U << 0); /* qNaN / sNaN */
    if (exp == 0xFFU) return sign ? (1U << 2) : (1U << 6); /* -inf / +inf */
    if (exp == 0U && frac == 0U) return sign ? (1U << 5) : (1U << 9); /* -0 / +0 */
    if (exp == 0U) return sign ? (1U << 4) : (1U << 8); /* -subnorm / +subnorm */
    return sign ? (1U << 3) : (1U << 7); /* -norm / +norm */
}

static uint64_t la64_fclass_f64(uint64_t bits) {
    uint32_t sign = (uint32_t)(bits >> 63);
    uint32_t exp  = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp == 0x7FFU && frac != 0ULL) return ((frac & 0x0008000000000000ULL) != 0ULL) ? (1ULL << 1) : (1ULL << 0);
    if (exp == 0x7FFU) return sign ? (1ULL << 2) : (1ULL << 6);
    if (exp == 0U && frac == 0ULL) return sign ? (1ULL << 5) : (1ULL << 9);
    if (exp == 0U) return sign ? (1ULL << 4) : (1ULL << 8);
    return sign ? (1ULL << 3) : (1ULL << 7);
}

/* Execute one 32-bit LoongArch64 instruction.
 * Returns STEP_OK, STEP_TRAP, STEP_WFI, STEP_MMIO_READ, or STEP_MMIO_WRITE. */
static int aerovm_la64_exec_insn(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *io_next_pc,
                                 uint64_t *trap_cause, uint64_t *trap_tval) {
    const uint64_t pc = ctx->pc;
    const uint64_t seq_pc = pc + 4ULL;
    *io_next_pc = seq_pc;

    const uint32_t rd  = insn & 0x1FU;
    const uint32_t rj  = (insn >> 5) & 0x1FU;
    const uint32_t rk  = (insn >> 10) & 0x1FU;
    const uint32_t op6 = insn >> 26;

    /* 1. Major Branch & Jump Group (0x10..0x1B: BEQZ..BGEU) */
    if (op6 >= 0x10U && op6 <= 0x1BU) {
        if (op6 == 0x10U || op6 == 0x11U) { /* BEQZ / BNEZ */
            uint32_t raw21 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x1FU) << 16);
            int64_t offs = (int64_t)sign_extend32(raw21, 21) << 2;
            bool cond = (op6 == 0x10U) ? (ctx->regs[rj] == 0ULL) : (ctx->regs[rj] != 0ULL);
            if (cond) *io_next_pc = pc + (uint64_t)offs;
            return STEP_OK;
        }
        if (op6 == 0x12U) { /* BCEQZ / BCNEZ */
            if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
                *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
            }
            uint32_t sub = (insn >> 8) & 3U;
            if (sub > 1U) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint32_t cj = (insn >> 5) & 7U;
            uint32_t raw21 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x1FU) << 16);
            int64_t offs = (int64_t)sign_extend32(raw21, 21) << 2;
            bool bit = ((ctx->la64.fcc >> cj) & 1U) != 0U;
            if ((sub == 0U) ? !bit : bit) *io_next_pc = pc + (uint64_t)offs;
            return STEP_OK;
        }
        if (op6 == 0x13U) { /* JIRL */
            int64_t offs = (int64_t)sign_extend32((insn >> 10) & 0xFFFFU, 16) << 2;
            uint64_t target = ctx->regs[rj] + (uint64_t)offs;
            if (rd != 0U) ctx->regs[rd] = seq_pc;
            *io_next_pc = target;
            return STEP_OK;
        }
        if (op6 == 0x14U || op6 == 0x15U) { /* B / BL */
            uint32_t raw26 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x3FFU) << 16);
            int64_t offs = (int64_t)sign_extend32(raw26, 26) << 2;
            if (op6 == 0x15U) ctx->regs[1] = seq_pc;
            *io_next_pc = pc + (uint64_t)offs;
            return STEP_OK;
        }
        /* 0x16..0x1B: BEQ, BNE, BLT, BGE, BLTU, BGEU (compare rj vs rd!) */
        int64_t offs = (int64_t)sign_extend32((insn >> 10) & 0xFFFFU, 16) << 2;
        uint64_t a = ctx->regs[rj], b = ctx->regs[rd];
        bool taken = false;
        switch (op6) {
            case 0x16U: taken = (a == b); break;
            case 0x17U: taken = (a != b); break;
            case 0x18U: taken = ((int64_t)a < (int64_t)b); break;
            case 0x19U: taken = ((int64_t)a >= (int64_t)b); break;
            case 0x1AU: taken = (a < b); break;
            case 0x1BU: taken = (a >= b); break;
            default: break;
        }
        if (taken) *io_next_pc = pc + (uint64_t)offs;
        return STEP_OK;
    }

    /* 2. 16-bit & 20-bit Immediate Group (0x10000000..0x1FFFFFFF) */
    if (op6 == 0x04U) { /* ADDU16I.D */
        int64_t imm = (int64_t)(int32_t)(((insn >> 10) & 0xFFFFU) << 16);
        if (rd != 0U) ctx->regs[rd] = ctx->regs[rj] + (uint64_t)imm;
        return STEP_OK;
    }
    if ((insn >> 25) >= 0x0AU && (insn >> 25) <= 0x0FU) {
        uint32_t si20 = (insn >> 5) & 0xFFFFFU;
        uint64_t res = 0ULL;
        switch (insn >> 25) {
            case 0x0AU: /* LU12I.W */
                res = sext32_to_64(si20 << 12);
                break;
            case 0x0BU: /* LU32I.D */
                res = (ctx->regs[rd] & 0xFFFFFFFFULL) | ((uint64_t)(uint32_t)sign_extend32(si20, 20) << 32);
                break;
            case 0x0CU: /* PCADDI */
                res = pc + (uint64_t)((int64_t)sign_extend32(si20, 20) << 2);
                break;
            case 0x0DU: /* PCALAU12I */
                res = (pc + sext32_to_64(si20 << 12)) & ~0xFFFULL;
                break;
            case 0x0EU: /* PCADDU12I */
                res = pc + sext32_to_64(si20 << 12);
                break;
            case 0x0FU: /* PCADDU18I */
                res = pc + (uint64_t)((int64_t)sign_extend32(si20, 20) << 18);
                break;
            default: break;
        }
        if (rd != 0U) ctx->regs[rd] = res;
        return STEP_OK;
    }

    /* 3. Standard 12-bit Offset Loads & Stores (0x28000000..0x2BFFFFFF) */
    uint32_t op10 = insn >> 22;
    if (op10 >= 0x0A0U && op10 <= 0x0AFU) {
        int64_t si12 = (int64_t)sign_extend32((insn >> 10) & 0xFFFU, 12);
        uint64_t addr = ctx->regs[rj] + (uint64_t)si12;
        if (op10 == 0x0ABU) return STEP_OK; /* PRELD */
        if (op10 >= 0x0ACU) { /* FLD.S, FST.S, FLD.D, FST.D */
            if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
                *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
            }
            bool is_store = (op10 == 0x0ADU || op10 == 0x0AFU);
            int width = (op10 <= 0x0ADU) ? 4 : 8;
            if (!is_store) {
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, false, true, rd, seq_pc, &raw, trap_cause, trap_tval);
                if (st == STEP_OK) ctx->fregs[rd] = (width == 4) ? (raw & 0xFFFFFFFFULL) : raw;
                return st;
            } else {
                uint64_t val = (width == 4) ? (ctx->fregs[rd] & 0xFFFFFFFFULL) : ctx->fregs[rd];
                return guest_store(ctx, addr, width, val, seq_pc, trap_cause, trap_tval);
            }
        }
        bool is_store = (op10 >= 0x0A4U && op10 <= 0x0A7U);
        if (!is_store) {
            bool is_signed = (op10 <= 0x0A3U);
            uint32_t sz_idx = is_signed ? (op10 - 0x0A0U) : (op10 - 0x0A8U);
            int width = 1 << sz_idx;
            uint64_t raw = 0ULL;
            int st = guest_load(ctx, addr, width, is_signed, false, rd, seq_pc, &raw, trap_cause, trap_tval);
            if (st == STEP_OK && rd != 0U) {
                if (width == 1)      ctx->regs[rd] = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                else if (width == 2) ctx->regs[rd] = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                else if (width == 4) ctx->regs[rd] = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                else                 ctx->regs[rd] = raw;
            }
            return st;
        } else {
            int width = 1 << (op10 - 0x0A4U);
            return guest_store(ctx, addr, width, ctx->regs[rd], seq_pc, trap_cause, trap_tval);
        }
    }

    /* 4. LL/SC & LDPTR/STPTR (0x20000000..0x27FFFFFF) */
    uint32_t op8 = insn >> 24;
    if (op8 >= 0x20U && op8 <= 0x27U) {
        int64_t offs = (int64_t)sign_extend32((insn >> 10) & 0x3FFFU, 14) << 2;
        uint64_t addr = ctx->regs[rj] + (uint64_t)offs;
        int width = ((op8 & 2U) != 0U) ? 8 : 4;
        if ((addr & ((uint64_t)width - 1ULL)) != 0ULL) {
            *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
        }
        if (op8 >= 0x24U) { /* LDPTR.W, STPTR.W, LDPTR.D, STPTR.D */
            if ((op8 & 1U) == 0U) {
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, true, false, rd, seq_pc, &raw, trap_cause, trap_tval);
                if (st == STEP_OK && rd != 0U) {
                    ctx->regs[rd] = (width == 4) ? sext32_to_64((uint32_t)raw) : raw;
                }
                return st;
            } else {
                return guest_store(ctx, addr, width, ctx->regs[rd], seq_pc, trap_cause, trap_tval);
            }
        }
        /* LL.W (0x20), SC.W (0x21), LL.D (0x22), SC.D (0x23) */
        uint64_t pa = 0ULL;
        if (!aerovm_la64_mmu_translate(ctx, addr, (op8 & 1U) ? RV_ACC_STORE : RV_ACC_LOAD, &pa, NULL, trap_cause, trap_tval)) {
            return STEP_TRAP;
        }
        uint64_t off = 0ULL;
        if (!ram_gpa_to_offset_m(ctx->machine, pa, (uint64_t)width, &off)) {
            *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP;
        }
        if ((op8 & 1U) == 0U) { /* LL.W / LL.D */
            uint64_t val = (width == 4) ? sext32_to_64(ram_read_u32_off(ctx, off)) : ram_read_u64_off(ctx, off);
            arm_reservation_ex(ctx, pa, val, width == 8);
            if (rd != 0U) ctx->regs[rd] = val;
            return STEP_OK;
        } else { /* SC.W / SC.D (LA64 writes 1 on success, 0 on failure into rd!) */
            bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
            set_reservation_valid(ctx, 0);
            uint64_t store_val = ctx->regs[rd];
            if (ok) {
                if (ctx->machine->num_harts > 1U) {
                    uint8_t *page = ram_get_or_alloc_page_m(ctx->machine, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                    if (page == NULL) { ok = false; }
                    else if (width == 4) {
                        uint32_t exp32 = (uint32_t)ctx->lr_res_val;
                        ok = __atomic_compare_exchange_n((uint32_t *)(page + (off & RV_RAM_PAGE_MASK)), &exp32,
                                                         (uint32_t)store_val, false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    } else {
                        uint64_t exp64 = ctx->lr_res_val;
                        ok = __atomic_compare_exchange_n((uint64_t *)(page + (off & RV_RAM_PAGE_MASK)), &exp64,
                                                         store_val, false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    }
                    if (ok) {
                        invalidate_reservation(ctx, pa, (uint64_t)width);
                        rv64_jit_smc_write_range(ctx, off, (uint32_t)width);
                    }
                } else {
                    if (width == 4) ram_write_u32_off(ctx, off, (uint32_t)store_val);
                    else            ram_write_u64_off(ctx, off, store_val);
                }
            }
            if (rd != 0U) ctx->regs[rd] = ok ? 1ULL : 0ULL;
            return STEP_OK;
        }
    }

    /* 5. Indexed Loads/Stores, Atomics (AM* / AMCAS*) & Barriers (0x38000000..0x387FFFFF) */
    if (op6 == 0x0EU) {
        uint32_t hi17 = insn >> 15;
        if (hi17 == 0x70E4U || hi17 == 0x70E5U) { /* DBAR / IBAR */
            return STEP_OK;
        }
        /* Indexed LDX / STX / FLDX / FSTX (0x38000000..0x383FFFFF, step 0x40000 -> hi17 & ~7) */
        if ((insn & 0xFFC00000U) == 0x38000000U && (hi17 & 7U) == 0U) {
            uint32_t idx_op = (insn >> 18) & 0xFU;
            uint64_t addr = ctx->regs[rj] + ctx->regs[rk];
            if (idx_op == 0xBU) return STEP_OK; /* PRELDX */
            if (idx_op >= 0xCU) { /* FLDX.S, FLDX.D, FSTX.S, FSTX.D */
                if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
                    *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
                }
                bool is_st = (idx_op >= 0xEU);
                int width = ((idx_op & 1U) != 0U) ? 8 : 4;
                if (!is_st) {
                    uint64_t raw = 0ULL;
                    int st = guest_load(ctx, addr, width, false, true, rd, seq_pc, &raw, trap_cause, trap_tval);
                    if (st == STEP_OK) ctx->fregs[rd] = (width == 4) ? (raw & 0xFFFFFFFFULL) : raw;
                    return st;
                } else {
                    uint64_t val = (width == 4) ? (ctx->fregs[rd] & 0xFFFFFFFFULL) : ctx->fregs[rd];
                    return guest_store(ctx, addr, width, val, seq_pc, trap_cause, trap_tval);
                }
            }
            bool is_st = (idx_op >= 4U && idx_op <= 7U);
            if (!is_st) {
                bool is_signed = (idx_op <= 3U);
                int width = 1 << (is_signed ? idx_op : (idx_op - 8U));
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, is_signed, false, rd, seq_pc, &raw, trap_cause, trap_tval);
                if (st == STEP_OK && rd != 0U) {
                    if (width == 1)      ctx->regs[rd] = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                    else if (width == 2) ctx->regs[rd] = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                    else if (width == 4) ctx->regs[rd] = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                    else                 ctx->regs[rd] = raw;
                }
                return st;
            } else {
                int width = 1 << (idx_op - 4U);
                return guest_store(ctx, addr, width, ctx->regs[rd], seq_pc, trap_cause, trap_tval);
            }
        }
        /* LA64 v1.10 LLACQ.{W,D} & SCREL.{W,D} (op22 = 0x0E15E0..0x0E15E3) */
        uint32_t op22_at = insn >> 10;
        if (op22_at >= 0x0E15E0U && op22_at <= 0x0E15E3U) {
            int width = ((op22_at & 2U) != 0U) ? 8 : 4;
            bool is_sc_op = ((op22_at & 1U) != 0U);
            uint64_t addr = ctx->regs[rj];
            if ((addr & ((uint64_t)width - 1ULL)) != 0ULL) {
                *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t pa = 0ULL;
            if (!aerovm_la64_mmu_translate(ctx, addr, is_sc_op ? RV_ACC_STORE : RV_ACC_LOAD, &pa, NULL, trap_cause, trap_tval)) {
                return STEP_TRAP;
            }
            uint64_t off = 0ULL;
            if (!ram_gpa_to_offset_m(ctx->machine, pa, (uint64_t)width, &off)) {
                *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP;
            }
            if (!is_sc_op) { /* LLACQ.W / LLACQ.D */
                __atomic_thread_fence(__ATOMIC_ACQUIRE);
                uint64_t val = (width == 4) ? sext32_to_64(ram_read_u32_off(ctx, off)) : ram_read_u64_off(ctx, off);
                arm_reservation_ex(ctx, pa, val, width == 8);
                if (rd != 0U) ctx->regs[rd] = val;
                return STEP_OK;
            } else { /* SCREL.W / SCREL.D */
                __atomic_thread_fence(__ATOMIC_RELEASE);
                bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
                set_reservation_valid(ctx, 0);
                uint64_t store_val = ctx->regs[rd];
                if (ok) {
                    if (ctx->machine->num_harts > 1U) {
                        uint8_t *page = ram_get_or_alloc_page_m(ctx->machine, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                        if (page == NULL) { ok = false; }
                        else if (width == 4) {
                            uint32_t exp32 = (uint32_t)ctx->lr_res_val;
                            ok = __atomic_compare_exchange_n((uint32_t *)(page + (off & RV_RAM_PAGE_MASK)), &exp32,
                                                             (uint32_t)store_val, false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                        } else {
                            uint64_t exp64 = ctx->lr_res_val;
                            ok = __atomic_compare_exchange_n((uint64_t *)(page + (off & RV_RAM_PAGE_MASK)), &exp64,
                                                             store_val, false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                        }
                        if (ok) {
                            invalidate_reservation(ctx, pa, (uint64_t)width);
                            rv64_jit_smc_write_range(ctx, off, (uint32_t)width);
                        }
                    } else {
                        if (width == 4) ram_write_u32_off(ctx, off, (uint32_t)store_val);
                        else            ram_write_u64_off(ctx, off, store_val);
                    }
                }
                if (rd != 0U) ctx->regs[rd] = ok ? 1ULL : 0ULL;
                return STEP_OK;
            }
        }
        /* LA64 v1.10 SC.Q rd, rk, rj (hi17 = 0x70AE: 16-byte atomic quadword store-conditional) */
        if (hi17 == 0x70AEU) {
            uint64_t addr = ctx->regs[rj];
            if ((addr & 0xFULL) != 0ULL) {
                *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t pa = 0ULL;
            if (!aerovm_la64_mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
                return STEP_TRAP;
            }
            uint64_t off = 0ULL;
            if (!ram_gpa_to_offset_m(ctx->machine, pa, 16ULL, &off)) {
                *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t val_lo = ctx->regs[rd];
            uint64_t val_hi = ctx->regs[rk];
            uint64_t exp_lo = ctx->lr_res_val;
            uint64_t exp_hi = ctx->la64.scq_val_hi;
            bool ok = (ctx->res_valid != 0) && (ctx->la64.scq_valid != 0U) && (ctx->res_addr == pa);
            set_reservation_valid(ctx, 0);
            if (ok) {
                aerovm_vm_core_t *m = ctx->machine;
                uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                if (page == NULL) {
                    ok = false;
                } else {
                    while (__atomic_exchange_n(&m->smp_res_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
                    uint64_t *p64 = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
                    uint64_t cur_lo = __atomic_load_n(&p64[0], __ATOMIC_SEQ_CST);
                    uint64_t cur_hi = __atomic_load_n(&p64[1], __ATOMIC_SEQ_CST);
                    if (cur_lo == exp_lo && cur_hi == exp_hi) {
                        __atomic_store_n(&p64[0], val_lo, __ATOMIC_SEQ_CST);
                        __atomic_store_n(&p64[1], val_hi, __ATOMIC_SEQ_CST);
                    } else {
                        ok = false;
                    }
                    __atomic_store_n(&m->smp_res_lock, 0U, __ATOMIC_RELEASE);
                    if (ok) {
                        invalidate_reservation(ctx, pa, 16ULL);
                        rv64_jit_smc_write_range(ctx, off, 16U);
                    }
                }
            }
            if (rd != 0U) ctx->regs[rd] = ok ? 1ULL : 0ULL;
            return STEP_OK;
        }
        /* AMCAS[_DB].{B,H,W,D} (hi17 = 0x70B0..0x70B7) */
        if (hi17 >= 0x70B0U && hi17 <= 0x70B7U) {
            int width = 1 << (hi17 & 3U);
            uint64_t addr = ctx->regs[rj];
            if ((addr & ((uint64_t)width - 1ULL)) != 0ULL) {
                *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t pa = 0ULL;
            if (!aerovm_la64_mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) return STEP_TRAP;
            uint64_t off = 0ULL;
            if (!ram_gpa_to_offset_m(ctx->machine, pa, (uint64_t)width, &off)) { *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP; }
            uint8_t *page = ram_get_or_alloc_page_m(ctx->machine, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
            if (page == NULL) { *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP; }
            uint8_t *ptr = page + (off & RV_RAM_PAGE_MASK);
            uint64_t old_val = 0ULL, cmp_val = ctx->regs[rd], new_val = ctx->regs[rk];
            if (width == 1) {
                uint8_t e = (uint8_t)cmp_val;
                __atomic_compare_exchange_n(ptr, &e, (uint8_t)new_val, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                old_val = (uint64_t)(int64_t)(int8_t)e;
            } else if (width == 2) {
                uint16_t e = (uint16_t)cmp_val;
                __atomic_compare_exchange_n((uint16_t *)ptr, &e, (uint16_t)new_val, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                old_val = (uint64_t)(int64_t)(int16_t)e;
            } else if (width == 4) {
                uint32_t e = (uint32_t)cmp_val;
                __atomic_compare_exchange_n((uint32_t *)ptr, &e, (uint32_t)new_val, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                old_val = sext32_to_64(e);
            } else {
                uint64_t e = cmp_val;
                __atomic_compare_exchange_n((uint64_t *)ptr, &e, new_val, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                old_val = e;
            }
            invalidate_reservation(ctx, pa, (uint64_t)width);
            rv64_jit_smc_write_range(ctx, off, (uint32_t)width);
            if (rd != 0U) ctx->regs[rd] = old_val;
            return STEP_OK;
        }
        /* AMSWAP..AMMIN[_DB].{W,D,WU,DU} (hi17 = 0x70C0..0x70E3) */
        if (hi17 >= 0x70C0U && hi17 <= 0x70E3U) {
            if (rd != 0U && (rd == rj || rd == rk)) {
                *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
            }
            uint32_t kind = hi17 - 0x70C0U;
            if (kind >= 18U) kind -= 18U;
            bool is_d = (kind & 1U) != 0U;
            uint32_t fn = kind >> 1; /* 0=swap,1=add,2=and,3=or,4=xor,5=max,6=min,7=maxu,8=minu */
            int width = is_d ? 8 : 4;
            uint64_t addr = ctx->regs[rj];
            if ((addr & ((uint64_t)width - 1ULL)) != 0ULL) {
                *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t pa = 0ULL;
            if (!aerovm_la64_mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) return STEP_TRAP;
            uint64_t off = 0ULL;
            if (!ram_gpa_to_offset_m(ctx->machine, pa, (uint64_t)width, &off)) { *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP; }
            uint8_t *page = ram_get_or_alloc_page_m(ctx->machine, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
            if (page == NULL) { *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP; }
            uint64_t src = ctx->regs[rk];
            uint64_t old_out = 0ULL;
            if (!is_d) {
                uint32_t *ptr = (uint32_t *)(page + (off & RV_RAM_PAGE_MASK));
                uint32_t s32 = (uint32_t)src, old32 = __atomic_load_n(ptr, __ATOMIC_RELAXED);
                for (;;) {
                    uint32_t nw = old32;
                    switch (fn) {
                        case 0U: nw = s32; break;
                        case 1U: nw = old32 + s32; break;
                        case 2U: nw = old32 & s32; break;
                        case 3U: nw = old32 | s32; break;
                        case 4U: nw = old32 ^ s32; break;
                        case 5U: nw = ((int32_t)old32 > (int32_t)s32) ? old32 : s32; break;
                        case 6U: nw = ((int32_t)old32 < (int32_t)s32) ? old32 : s32; break;
                        case 7U: nw = (old32 > s32) ? old32 : s32; break;
                        case 8U: nw = (old32 < s32) ? old32 : s32; break;
                        default: break;
                    }
                    if (__atomic_compare_exchange_n(ptr, &old32, nw, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) break;
                }
                old_out = sext32_to_64(old32);
            } else {
                uint64_t *ptr = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
                uint64_t old64 = __atomic_load_n(ptr, __ATOMIC_RELAXED);
                for (;;) {
                    uint64_t nw = old64;
                    switch (fn) {
                        case 0U: nw = src; break;
                        case 1U: nw = old64 + src; break;
                        case 2U: nw = old64 & src; break;
                        case 3U: nw = old64 | src; break;
                        case 4U: nw = old64 ^ src; break;
                        case 5U: nw = ((int64_t)old64 > (int64_t)src) ? old64 : src; break;
                        case 6U: nw = ((int64_t)old64 < (int64_t)src) ? old64 : src; break;
                        case 7U: nw = (old64 > src) ? old64 : src; break;
                        case 8U: nw = (old64 < src) ? old64 : src; break;
                        default: break;
                    }
                    if (__atomic_compare_exchange_n(ptr, &old64, nw, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) break;
                }
                old_out = old64;
            }
            invalidate_reservation(ctx, pa, (uint64_t)width);
            rv64_jit_smc_write_range(ctx, off, (uint32_t)width);
            if (rd != 0U) ctx->regs[rd] = old_out;
            return STEP_OK;
        }
    }

    /* 6. 12-bit Immediate ALU Group (0x02000000..0x03FFFFFF) */
    if (op10 >= 0x008U && op10 <= 0x00FU) {
        uint32_t raw12 = (insn >> 10) & 0xFFFU;
        int64_t si12 = (int64_t)sign_extend32(raw12, 12);
        uint64_t src = ctx->regs[rj], res = 0ULL;
        switch (op10) {
            case 0x008U: res = ((int64_t)src < si12) ? 1ULL : 0ULL; break;          /* SLTI */
            case 0x009U: res = (src < (uint64_t)si12) ? 1ULL : 0ULL; break;         /* SLTUI */
            case 0x00AU: res = sext32_to_64((uint32_t)src + (uint32_t)si12); break; /* ADDI.W */
            case 0x00BU: res = src + (uint64_t)si12; break;                         /* ADDI.D */
            case 0x00CU: res = (src & 0x000FFFFFFFFFFFFFULL) | ((uint64_t)raw12 << 52); break; /* LU52I.D */
            case 0x00DU: res = src & (uint64_t)raw12; break;                        /* ANDI (zero-ext!) */
            case 0x00EU: res = src | (uint64_t)raw12; break;                        /* ORI  (zero-ext!) */
            case 0x00FU: res = src ^ (uint64_t)raw12; break;                        /* XORI (zero-ext!) */
            default: break;
        }
        if (rd != 0U) ctx->regs[rd] = res;
        return STEP_OK;
    }

    /* 7. Privileged CSR / IOCSR / TLB / ERTN / IDLE Group (0x04000000..0x064FFFFF) */
    if (op6 == 0x01U) {
        if (la64_cur_plv(ctx) != LA64_PLV0) {
            /* CACOP hit-invalidate (code[4:3]==2) is permitted in PLV3 */
            if (op10 == 0x018U && ((rd >> 3) & 3U) == 2U) return STEP_OK;
            *trap_cause = LA64_EXCCODE_IPE; *trap_tval = insn; return STEP_TRAP;
        }
        if (op8 == 0x04U) { /* CSRRD / CSRWR / CSRXCHG */
            uint32_t csr = (insn >> 10) & 0x3FFFU;
            uint64_t old_val = aerovm_la64_csr_read(ctx, csr);
            if (rj == 1U) { /* CSRWR */
                aerovm_la64_csr_write(ctx, csr, ctx->regs[rd]);
            } else if (rj >= 2U) { /* CSRXCHG */
                uint64_t mask = ctx->regs[rj];
                uint64_t nw = (old_val & ~mask) | (ctx->regs[rd] & mask);
                aerovm_la64_csr_write(ctx, csr, nw);
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            return STEP_OK;
        }
        if (op10 == 0x018U) return STEP_OK; /* CACOP */
        if ((insn >> 18) == 0x0190U) { /* LDDIR rd, rj, level */
            uint32_t level = (insn >> 10) & 0xFFU;
            uint64_t base = ctx->regs[rj];
            if ((base & LA64_TLBELO_HUGE) != 0ULL || level > 4U) {
                if (rd != 0U) ctx->regs[rd] = base;
                return STEP_OK;
            }
            uint64_t badv = ctx->la64.in_tlbr ? ctx->la64.tlbrbadv : ctx->la64.badv;
            uint64_t pwcl = ctx->la64.pwcl, pwch = ctx->la64.pwch;
            uint32_t db = 0U, dw = 0U;
            if (level == 1U)      { db = (uint32_t)((pwcl >> 10) & 0x1FU); dw = (uint32_t)((pwcl >> 15) & 0x1FU); }
            else if (level == 2U) { db = (uint32_t)((pwcl >> 20) & 0x1FU); dw = (uint32_t)((pwcl >> 25) & 0x1FU); }
            else if (level == 3U) { db = (uint32_t)(pwch & 0x3FU);         dw = (uint32_t)((pwch >> 6) & 0x3FU); }
            else if (level == 4U) { db = (uint32_t)((pwch >> 12) & 0x3FU); dw = (uint32_t)((pwch >> 18) & 0x3FU); }
            if (dw == 0U && (level == 1U || level == 2U)) { db = (level == 1U) ? 21U : 30U; dw = 9U; }
            uint64_t idx = (dw > 0U) ? ((badv >> db) & ((1ULL << dw) - 1ULL)) : 0ULL;
            uint64_t val = 0ULL;
            (void)la64_read_phys_u64(ctx, (base & ~0xFFFULL) + (idx << 3), &val);
            if ((val & LA64_TLBELO_HUGE) != 0ULL && db >= 13U && ctx->la64.in_tlbr != 0U) {
                uint8_t hps = (uint8_t)(db - 1U);
                uint64_t pair_mask = ~((1ULL << db) - 1ULL) & LA64_PHYS_MASK;
                ctx->la64.tlbrehi = (badv & pair_mask) | (uint64_t)hps;
            }
            if (rd != 0U) ctx->regs[rd] = val;
            return STEP_OK;
        }
        if ((insn >> 18) == 0x0191U) { /* LDPTE rj, seq */
            uint32_t seq = (insn >> 10) & 0xFFU;
            uint64_t base = ctx->regs[rj];
            uint64_t badv = ctx->la64.in_tlbr ? ctx->la64.tlbrbadv : ctx->la64.badv;
            if ((base & LA64_TLBELO_HUGE) != 0ULL) {
                uint8_t hps = ctx->la64.in_tlbr
                    ? (uint8_t)(ctx->la64.tlbrehi & 0x3FULL)
                    : (uint8_t)((ctx->la64.tlbidx >> LA64_TLBIDX_PS_SHIFT) & 0x3FULL);
                if (hps < 12U) hps = 20U;
                uint64_t lo = base & ~(LA64_TLBELO_HUGE | LA64_TLBELO_HGLOBAL);
                if ((base & LA64_TLBELO_HGLOBAL) != 0ULL) lo |= LA64_TLBELO_G;
                uint64_t pair_ppn_mask = ~((1ULL << (hps + 1U)) - 1ULL) & LA64_TLBELO_PPN_MASK;
                lo = (lo & ~LA64_TLBELO_PPN_MASK) | (lo & pair_ppn_mask);
                if ((seq & 1U) != 0U) lo += (1ULL << hps);
                if (seq == 0U) ctx->la64.tlbrelo0 = lo;
                else           ctx->la64.tlbrelo1 = lo;
            } else {
                uint32_t ptbase = (uint32_t)(ctx->la64.pwcl & 0x1FU);
                uint32_t ptwidth = (uint32_t)((ctx->la64.pwcl >> 5) & 0x1FU);
                if (ptwidth == 0U) { ptbase = 12U; ptwidth = 9U; }
                uint64_t idx = ((badv >> ptbase) & ((1ULL << ptwidth) - 1ULL) & ~1ULL) | (seq & 1ULL);
                uint64_t pte = 0ULL;
                (void)la64_read_phys_u64(ctx, (base & ~0xFFFULL) + (idx << 3), &pte);
                if (seq == 0U) ctx->la64.tlbrelo0 = pte;
                else           ctx->la64.tlbrelo1 = pte;
            }
            return STEP_OK;
        }
        uint32_t op22 = insn >> 10;
        if (op22 >= 0x19200U && op22 <= 0x19203U) { /* IOCSRRD.{B,H,W,D} */
            int w = 1 << (op22 - 0x19200U);
            uint64_t v = la64_iocsr_read(ctx, (uint32_t)ctx->regs[rj], w);
            if (rd != 0U) ctx->regs[rd] = v;
            return STEP_OK;
        }
        if (op22 >= 0x19204U && op22 <= 0x19207U) { /* IOCSRWR.{B,H,W,D} */
            int w = 1 << (op22 - 0x19204U);
            la64_iocsr_write(ctx, (uint32_t)ctx->regs[rj], ctx->regs[rd], w);
            return STEP_OK;
        }
        if (insn == 0x06482000U || insn == 0x06482400U) { /* TLBCLR / TLBFLUSH */
            uint16_t cur_asid = (uint16_t)(ctx->la64.asid & 0x3FFU);
            uint32_t arch_idx = (uint32_t)(ctx->la64.tlbidx & LA64_TLBIDX_IDX_MASK);
            if (insn == 0x06482000U && arch_idx < LA64_STLB_ENTRIES) {
                uint32_t set = arch_idx & (LA64_STLB_SETS - 1U);
                for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                    uint32_t sl = (set << 3) | w;
                    if (!ctx->la64.tlb[sl].g && ctx->la64.tlb[sl].asid == cur_asid) {
                        la64_tlb_clear_entry_slot(ctx, sl);
                    }
                }
            } else if (insn == 0x06482400U && arch_idx < LA64_STLB_ENTRIES) {
                uint32_t set = arch_idx & (LA64_STLB_SETS - 1U);
                for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                    la64_tlb_clear_entry_slot(ctx, (set << 3) | w);
                }
            } else {
                uint64_t mm = ctx->la64.mtlb_valid_mask;
                while (mm != 0ULL) {
                    uint32_t k = (uint32_t)__builtin_ctzll(mm);
                    mm &= mm - 1ULL;
                    uint32_t sl = LA64_STLB_ENTRIES + k;
                    if (insn == 0x06482400U || (!ctx->la64.tlb[sl].g && ctx->la64.tlb[sl].asid == cur_asid)) {
                        la64_tlb_clear_entry_slot(ctx, sl);
                    }
                }
            }
            tlb_flush(ctx);
            rv64_jit_invalidate_va_cache(ctx);
            return STEP_OK;
        }
        if (insn == 0x06482800U) { /* TLBSRCH */
            int hit_slot = la64_tlb_lookup_slot(ctx, ctx->la64.tlbehi, (uint16_t)(ctx->la64.asid & 0x3FFU));
            if (hit_slot >= 0) {
                uint32_t arch_idx = la64_tlb_slot_to_arch((uint32_t)hit_slot);
                ctx->la64.tlbidx = (ctx->la64.tlbidx & LA64_TLBIDX_PS_MASK) | (uint64_t)arch_idx;
            } else {
                ctx->la64.tlbidx |= LA64_TLBIDX_NE;
            }
            return STEP_OK;
        }
        if (insn == 0x06482C00U) { /* TLBRD */
            uint32_t arch_idx = (uint32_t)(ctx->la64.tlbidx & LA64_TLBIDX_IDX_MASK);
            if (arch_idx < LA64_TLB_ENTRIES) {
                const la64_tlb_entry_t *ent = &ctx->la64.tlb[la64_tlb_arch_to_slot(arch_idx)];
                if (ent->e) {
                    ctx->la64.tlbehi = ent->vppn;
                    ctx->la64.tlbelo0 = ent->lo[0] | (ent->g ? LA64_TLBELO_G : 0ULL);
                    ctx->la64.tlbelo1 = ent->lo[1] | (ent->g ? LA64_TLBELO_G : 0ULL);
                    ctx->la64.tlbidx = (uint64_t)arch_idx | ((uint64_t)ent->ps << LA64_TLBIDX_PS_SHIFT);
                    ctx->la64.asid = (ctx->la64.asid & ~0x3FFULL) | ent->asid;
                    return STEP_OK;
                }
            }
            ctx->la64.tlbidx = (uint64_t)arch_idx | LA64_TLBIDX_NE;
            ctx->la64.tlbehi = 0ULL;
            ctx->la64.tlbelo0 = 0ULL;
            ctx->la64.tlbelo1 = 0ULL;
            return STEP_OK;
        }
        if (insn == 0x06483000U || insn == 0x06483400U) { /* TLBWR / TLBFILL */
            bool in_refill = ctx->la64.in_tlbr != 0U;
            uint64_t ehi = in_refill ? (ctx->la64.tlbrehi & ~0x1FFFULL) : ctx->la64.tlbehi;
            uint8_t ps   = in_refill ? (uint8_t)(ctx->la64.tlbrehi & 0x3FULL)
                                     : (uint8_t)((ctx->la64.tlbidx >> LA64_TLBIDX_PS_SHIFT) & 0x3FULL);
            if (ps == 0U) ps = la64_eff_stlb_ps(ctx);
            uint16_t cur_asid = (uint16_t)(ctx->la64.asid & 0x3FFU);
            uint32_t arch_idx = (insn == 0x06483000U)
                ? (uint32_t)(ctx->la64.tlbidx & LA64_TLBIDX_IDX_MASK)
                : la64_tlb_choose_fill_arch_idx(ctx, ehi, ps);
            if (arch_idx >= LA64_TLB_ENTRIES) {
                arch_idx = LA64_STLB_ENTRIES + (arch_idx & (LA64_MTLB_ENTRIES - 1U));
            }
            uint32_t slot = la64_tlb_arch_to_slot(arch_idx);
            bool replaced_valid = (ctx->la64.tlb[slot].e != 0U) ||
                                  (la64_tlb_lookup_slot(ctx, ehi, cur_asid) >= 0);
            uint64_t lo0 = in_refill ? ctx->la64.tlbrelo0 : ctx->la64.tlbelo0;
            uint64_t lo1 = in_refill ? ctx->la64.tlbrelo1 : ctx->la64.tlbelo1;
            bool e = in_refill ? true : ((ctx->la64.tlbidx & LA64_TLBIDX_NE) == 0ULL);
            la64_tlb_install_entry(ctx, arch_idx, ehi, ps, cur_asid, lo0, lo1, e);
            if (replaced_valid) {
                tlb_flush(ctx);
                rv64_jit_invalidate_va_cache(ctx);
            }
            return STEP_OK;
        }
        if (insn == 0x06483800U) { /* ERTN */
            bool was_tlbr = (ctx->la64.in_tlbr != 0U);
            if (was_tlbr) {
                uint64_t p = ctx->la64.tlbrprmd;
                ctx->la64.crmd = (ctx->la64.crmd & ~(LA64_CRMD_PLV_MASK | LA64_CRMD_IE | LA64_CRMD_DA | LA64_CRMD_WE)) |
                                 (p & LA64_PRMD_PPLV_MASK) |
                                 ((p & LA64_PRMD_PIE) ? LA64_CRMD_IE : 0ULL) |
                                 ((p & LA64_PRMD_PWE) ? LA64_CRMD_WE : 0ULL) |
                                 LA64_CRMD_PG;
                ctx->la64.in_tlbr = 0U;
                *io_next_pc = ctx->la64.tlbrera & ~3ULL;
            } else {
                uint64_t p = ctx->la64.prmd;
                ctx->la64.crmd = (ctx->la64.crmd & ~(LA64_CRMD_PLV_MASK | LA64_CRMD_IE | LA64_CRMD_WE)) |
                                 (p & LA64_PRMD_PPLV_MASK) |
                                 ((p & LA64_PRMD_PIE) ? LA64_CRMD_IE : 0ULL) |
                                 ((p & LA64_PRMD_PWE) ? LA64_CRMD_WE : 0ULL);
                if ((ctx->la64.llbctl & 4ULL) != 0ULL) ctx->la64.llbctl &= ~4ULL;
                else set_reservation_valid(ctx, 0);
                *io_next_pc = ctx->la64.era & ~3ULL;
            }
            la64_sync_priv_mirror(ctx);
            rv64_softmmu_sync_active(ctx);
            if (was_tlbr) {
                rv64_jit_on_satp_change(ctx);
            }
            return STEP_OK;
        }
        if ((insn >> 15) == 0x00C91U) { /* IDLE */
            return STEP_WFI;
        }
        if ((insn >> 15) == 0x00C93U) { /* INVTLB op, rj(asid), rk(va) */
            uint32_t inv_op = rd;
            if (inv_op > 6U) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint16_t asid = (uint16_t)(ctx->regs[rj] & 0x3FFULL);
            uint64_t raw_va = ctx->regs[rk];
            uint64_t va = raw_va & LA64_PHYS_MASK;
            uint32_t max_killed_ps = la64_eff_stlb_ps(ctx);
            uint32_t ptbase = (uint32_t)(ctx->la64.pwcl & 0x1FU);
            if (ptbase > max_killed_ps) max_killed_ps = ptbase;
            if ((inv_op == 5U || inv_op == 6U) && RV_LIKELY(ctx->la64.stlb_noncanon_count == 0U)) {
                uint8_t stlb_ps = la64_eff_stlb_ps(ctx);
                uint32_t set = (uint32_t)((va >> (stlb_ps + 1U)) & (LA64_STLB_SETS - 1U));
                if (((ctx->la64.stlb_set_valid[set >> 6] >> (set & 63U)) & 1ULL) != 0ULL) {
                    uint32_t base = set << 3;
                    for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                        const la64_tlb_entry_t *ent = &ctx->la64.tlb[base + w];
                        if (!ent->e) continue;
                        uint64_t pm = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
                        bool match = ((va & pm) == ent->vppn);
                        bool kill = (inv_op == 5U) ? (ent->g == 0U && ent->asid == asid && match)
                                                   : ((ent->g != 0U || ent->asid == asid) && match);
                        if (kill) { if (ent->ps > max_killed_ps) max_killed_ps = ent->ps; la64_tlb_clear_entry_slot(ctx, base + w); }
                    }
                }
            } else {
                for (uint32_t word = 0U; word < 4U; ++word) {
                    uint64_t sm = ctx->la64.stlb_set_valid[word];
                    while (sm != 0ULL) {
                        uint32_t b = (uint32_t)__builtin_ctzll(sm);
                        sm &= sm - 1ULL;
                        uint32_t base = ((word << 6) | b) << 3;
                        for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                            const la64_tlb_entry_t *ent = &ctx->la64.tlb[base + w];
                            if (!ent->e) continue;
                            uint64_t pm = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
                            bool va_match = ((va & pm) == ent->vppn);
                            bool kill = false;
                            switch (inv_op) {
                                case 0U: case 1U: kill = true; break;
                                case 2U: kill = (ent->g != 0U); break;
                                case 3U: kill = (ent->g == 0U); break;
                                case 4U: kill = (ent->g == 0U && ent->asid == asid); break;
                                case 5U: kill = (ent->g == 0U && ent->asid == asid && va_match); break;
                                case 6U: kill = ((ent->g != 0U || ent->asid == asid) && va_match); break;
                                default: break;
                            }
                            if (kill) { if (ent->ps > max_killed_ps) max_killed_ps = ent->ps; la64_tlb_clear_entry_slot(ctx, base + w); }
                        }
                    }
                }
            }
            uint64_t mm = ctx->la64.mtlb_valid_mask;
            while (mm != 0ULL) {
                uint32_t k = (uint32_t)__builtin_ctzll(mm);
                mm &= mm - 1ULL;
                uint32_t sl = LA64_STLB_ENTRIES + k;
                const la64_tlb_entry_t *ent = &ctx->la64.tlb[sl];
                if (!ent->e) continue;
                uint64_t pm = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
                bool va_match = ((va & pm) == ent->vppn);
                bool kill = false;
                switch (inv_op) {
                    case 0U: case 1U: kill = true; break;
                    case 2U: kill = (ent->g != 0U); break;
                    case 3U: kill = (ent->g == 0U); break;
                    case 4U: kill = (ent->g == 0U && ent->asid == asid); break;
                    case 5U: kill = (ent->g == 0U && ent->asid == asid && va_match); break;
                    case 6U: kill = ((ent->g != 0U || ent->asid == asid) && va_match); break;
                    default: break;
                }
                if (kill) { if (ent->ps > max_killed_ps) max_killed_ps = ent->ps; la64_tlb_clear_entry_slot(ctx, sl); }
            }
            if (inv_op == 4U) {
                rv64_tlb_flush_asid(ctx, (uint64_t)asid);
                rv64_jit_invalidate_va_asid(ctx, (uint64_t)asid);
            } else if ((inv_op == 5U || inv_op == 6U) && max_killed_ps <= 14U) {
                uint64_t pair_bytes = 1ULL << (max_killed_ps + 1U);
                uint64_t canon_va = (uint64_t)(((int64_t)(va << 16)) >> 16);
                uint64_t base_va = canon_va & ~(pair_bytes - 1ULL);
                bool flushed_all = false;
                for (uint64_t off = 0ULL; off < pair_bytes; off += 0x1000ULL) {
                    bool all = (inv_op == 5U)
                        ? rv64_tlb_flush_va_asid(ctx, base_va + off, (uint64_t)asid)
                        : rv64_tlb_flush_va(ctx, base_va + off);
                    if (all) {
                        flushed_all = true;
                        break;
                    }
                    rv64_jit_invalidate_va_page(ctx, base_va + off);
                }
                if (flushed_all) {
                    rv64_jit_invalidate_va_cache(ctx);
                }
            } else {
                if (inv_op == 0U || inv_op == 1U || inv_op == 3U) {
                    ctx->la64.has_nonglobal_high_tlb = 0U;
                }
                tlb_flush(ctx);
                rv64_jit_invalidate_va_cache(ctx);
            }
            return STEP_OK;
        }
    }

    /* 8. Floating-Point 4R FMA, FCMP & FSEL Group (0x08000000..0x0DFFFFFF) */
    if (op6 == 0x02U || op6 == 0x03U) {
        if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
            *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
        }
        uint32_t fa = (insn >> 15) & 0x1FU;
        if (op6 == 0x02U) { /* FMADD / FMSUB / FNMADD / FNMSUB */
            uint32_t sub = (insn >> 20) & 0xFU;
            bool is_d = (sub == 2U || sub == 6U || sub == 0xAU || sub == 0xEU);
            bool is_s = (sub == 1U || sub == 5U || sub == 9U   || sub == 0xDU);
            if (!is_d && !is_s) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint32_t kind = sub >> 2; /* 0=madd, 1=msub, 2=nmadd, 3=nmsub */
            if (is_s) {
                float vj = bits_to_f32((uint32_t)ctx->fregs[rj]);
                float vk = bits_to_f32((uint32_t)ctx->fregs[rk]);
                float va = bits_to_f32((uint32_t)ctx->fregs[fa]);
                float r = (kind == 0U) ? __builtin_fmaf(vj, vk, va) :
                          (kind == 1U) ? __builtin_fmaf(vj, vk, -va) :
                          (kind == 2U) ? -__builtin_fmaf(vj, vk, va) : -__builtin_fmaf(vj, vk, -va);
                ctx->fregs[rd] = (uint64_t)f32_to_bits(r);
            } else {
                double vj = bits_to_f64(ctx->fregs[rj]);
                double vk = bits_to_f64(ctx->fregs[rk]);
                double va = bits_to_f64(ctx->fregs[fa]);
                double r = (kind == 0U) ? __builtin_fma(vj, vk, va) :
                           (kind == 1U) ? __builtin_fma(vj, vk, -va) :
                           (kind == 2U) ? -__builtin_fma(vj, vk, va) : -__builtin_fma(vj, vk, -va);
                ctx->fregs[rd] = f64_to_bits(r);
            }
            return STEP_OK;
        }
        if ((insn >> 18) == 0x0340U) { /* FSEL fd, fj, fk, ca */
            uint32_t ca = (insn >> 15) & 7U;
            ctx->fregs[rd] = (((ctx->la64.fcc >> ca) & 1U) != 0U) ? ctx->fregs[rk] : ctx->fregs[rj];
            return STEP_OK;
        }
        if (((insn >> 20) == 0x0C1U || (insn >> 20) == 0x0C2U) && ((insn >> 3) & 3U) == 0U) { /* FCMP.cond.{S,D} */
            bool is_d = ((insn >> 20) == 0x0C2U);
            uint32_t cond = (insn >> 15) & 0x1FU;
            uint32_t cd = insn & 7U;
            bool un, eq = false, lt = false;
            if (!is_d) {
                float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
                float b = bits_to_f32((uint32_t)ctx->fregs[rk]);
                un = __builtin_isnan(a) || __builtin_isnan(b);
                if (!un) { eq = (a == b); lt = (a < b); }
            } else {
                double a = bits_to_f64(ctx->fregs[rj]);
                double b = bits_to_f64(ctx->fregs[rk]);
                un = __builtin_isnan(a) || __builtin_isnan(b);
                if (!un) { eq = (a == b); lt = (a < b); }
            }
            uint32_t ccode = cond >> 1;
            bool res = false;
            switch (ccode) {
                case 0x0U: res = false; break;            /* AF */
                case 0x1U: res = lt; break;               /* LT */
                case 0x2U: res = eq; break;               /* EQ */
                case 0x3U: res = lt || eq; break;         /* LE */
                case 0x4U: res = un; break;               /* UN */
                case 0x5U: res = un || lt; break;         /* ULT */
                case 0x6U: res = un || eq; break;         /* UEQ */
                case 0x7U: res = un || lt || eq; break;   /* ULE */
                case 0x8U: res = !un && !eq; break;       /* NE */
                case 0xAU: res = !un; break;              /* OR */
                case 0xCU: res = un || !eq; break;        /* UNE */
                default: *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
            }
            if (res) ctx->la64.fcc |= (uint8_t)(1U << cd);
            else     ctx->la64.fcc &= (uint8_t)~(1U << cd);
            return STEP_OK;
        }
    }

    /* 9. Primary Opcode 0x00 Group (2R, 3R, Imm-Shift, Bitfield & FPU 2R/3R) */
    if (op6 == 0x00U) {
        /* 9a. Bitfield Insert / Pick (0x00600000..0x00FFFFFF) */
        if ((insn >> 22) == 0x002U || (insn >> 22) == 0x003U) { /* BSTRINS.D / BSTRPICK.D */
            uint32_t msbd = (insn >> 16) & 0x3FU;
            uint32_t lsbd = (insn >> 10) & 0x3FU;
            if (msbd < lsbd) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint32_t width = msbd - lsbd + 1U;
            uint64_t fmask = (width == 64U) ? UINT64_MAX : ((1ULL << width) - 1ULL);
            if ((insn >> 22) == 0x003U) { /* BSTRPICK.D */
                if (rd != 0U) ctx->regs[rd] = (ctx->regs[rj] >> lsbd) & fmask;
            } else { /* BSTRINS.D */
                uint64_t smask = fmask << lsbd;
                if (rd != 0U) ctx->regs[rd] = (ctx->regs[rd] & ~smask) | ((ctx->regs[rj] << lsbd) & smask);
            }
            return STEP_OK;
        }
        if ((insn >> 21) == 0x003U) { /* BSTRINS.W / BSTRPICK.W */
            uint32_t msbw = (insn >> 16) & 0x1FU;
            uint32_t lsbw = (insn >> 10) & 0x1FU;
            if (msbw < lsbw) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint32_t width = msbw - lsbw + 1U;
            uint32_t fmask = (width == 32U) ? 0xFFFFFFFFU : ((1U << width) - 1U);
            if (((insn >> 15) & 1U) != 0U) { /* BSTRPICK.W */
                uint32_t v = ((uint32_t)ctx->regs[rj] >> lsbw) & fmask;
                if (rd != 0U) ctx->regs[rd] = sext32_to_64(v);
            } else { /* BSTRINS.W */
                uint32_t smask = fmask << lsbw;
                uint32_t v = ((uint32_t)ctx->regs[rd] & ~smask) | (((uint32_t)ctx->regs[rj] << lsbw) & smask);
                if (rd != 0U) ctx->regs[rd] = sext32_to_64(v);
            }
            return STEP_OK;
        }

        /* 9b. Immediate Shifts & Rotates (0x00408000..0x004FFFFF) */
        uint32_t hi16 = insn >> 16;
        uint32_t hi17 = insn >> 15;
        if (hi17 == 0x0081U) { if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)ctx->regs[rj] << rk); return STEP_OK; }
        if (hi16 == 0x0041U) { if (rd) ctx->regs[rd] = ctx->regs[rj] << ((insn >> 10) & 0x3FU); return STEP_OK; }
        if (hi17 == 0x0089U) { if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)ctx->regs[rj] >> rk); return STEP_OK; }
        if (hi16 == 0x0045U) { if (rd) ctx->regs[rd] = ctx->regs[rj] >> ((insn >> 10) & 0x3FU); return STEP_OK; }
        if (hi17 == 0x0091U) { if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)((int32_t)ctx->regs[rj] >> rk)); return STEP_OK; }
        if (hi16 == 0x0049U) { if (rd) ctx->regs[rd] = (uint64_t)((int64_t)ctx->regs[rj] >> ((insn >> 10) & 0x3FU)); return STEP_OK; }
        if (hi17 == 0x0099U) { if (rd) ctx->regs[rd] = sext32_to_64(rv_ror32((uint32_t)ctx->regs[rj], rk)); return STEP_OK; }
        if (hi16 == 0x004DU) { if (rd) ctx->regs[rd] = rv_ror64(ctx->regs[rj], (insn >> 10) & 0x3FU); return STEP_OK; }

        /* 9c. FPU 2R & 3R Arithmetic / Conversion / Move (0x01000000..0x014BFFFF) */
        if (op8 == 0x01U) {
            if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
                *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
            }
            if (hi17 >= 0x0201U && hi17 <= 0x0226U) {
                bool is_d = ((hi17 & 1U) == 0U);
                if (!is_d) {
                    float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
                    float b = bits_to_f32((uint32_t)ctx->fregs[rk]);
                    float r = 0.0f;
                    switch (hi17) {
                        case 0x0201U: r = a + b; break;
                        case 0x0205U: r = a - b; break;
                        case 0x0209U: r = a * b; break;
                        case 0x020DU: r = a / b; break;
                        case 0x0211U: r = __builtin_isnan(a) ? b : (__builtin_isnan(b) ? a : (a > b ? a : b)); break;
                        case 0x0215U: r = __builtin_isnan(a) ? b : (__builtin_isnan(b) ? a : (a < b ? a : b)); break;
                        case 0x0219U: r = (__builtin_fabsf(a) >= __builtin_fabsf(b)) ? a : b; break;
                        case 0x021DU: r = (__builtin_fabsf(a) <= __builtin_fabsf(b)) ? a : b; break;
                        case 0x0221U: r = __builtin_isnan(a) ? bits_to_f32((uint32_t)RV_CANONICAL_NAN_F) : (float)la64_scalbn_f64((double)a, (int64_t)(int32_t)(uint32_t)ctx->fregs[rk]); break; /* FSCALEB.S */
                        case 0x0225U: ctx->fregs[rd] = ((uint32_t)ctx->fregs[rj] & 0x7FFFFFFFU) | ((uint32_t)ctx->fregs[rk] & 0x80000000U); return STEP_OK;
                        default: *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = (uint64_t)f32_to_bits(r);
                } else {
                    double a = bits_to_f64(ctx->fregs[rj]);
                    double b = bits_to_f64(ctx->fregs[rk]);
                    double r = 0.0;
                    switch (hi17) {
                        case 0x0202U: r = a + b; break;
                        case 0x0206U: r = a - b; break;
                        case 0x020AU: r = a * b; break;
                        case 0x020EU: r = a / b; break;
                        case 0x0212U: r = __builtin_isnan(a) ? b : (__builtin_isnan(b) ? a : (a > b ? a : b)); break;
                        case 0x0216U: r = __builtin_isnan(a) ? b : (__builtin_isnan(b) ? a : (a < b ? a : b)); break;
                        case 0x021AU: r = (__builtin_fabs(a) >= __builtin_fabs(b)) ? a : b; break;
                        case 0x021EU: r = (__builtin_fabs(a) <= __builtin_fabs(b)) ? a : b; break;
                        case 0x0222U: r = __builtin_isnan(a) ? bits_to_f64(RV_CANONICAL_NAN_D) : la64_scalbn_f64(a, (int64_t)ctx->fregs[rk]); break; /* FSCALEB.D */
                        case 0x0226U: ctx->fregs[rd] = (ctx->fregs[rj] & 0x7FFFFFFFFFFFFFFFULL) | (ctx->fregs[rk] & 0x8000000000000000ULL); return STEP_OK;
                        default: *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = f64_to_bits(r);
                }
                return STEP_OK;
            }
            uint32_t op22 = insn >> 10;
            switch (op22) {
                case 0x04501U: ctx->fregs[rd] = (uint32_t)ctx->fregs[rj] & 0x7FFFFFFFU; return STEP_OK; /* FABS.S */
                case 0x04502U: ctx->fregs[rd] = ctx->fregs[rj] & 0x7FFFFFFFFFFFFFFFULL; return STEP_OK; /* FABS.D */
                case 0x04505U: ctx->fregs[rd] = ((uint32_t)ctx->fregs[rj]) ^ 0x80000000U; return STEP_OK; /* FNEG.S */
                case 0x04506U: ctx->fregs[rd] = ctx->fregs[rj] ^ 0x8000000000000000ULL; return STEP_OK;   /* FNEG.D */
                case 0x0450DU: ctx->fregs[rd] = la64_fclass_f32((uint32_t)ctx->fregs[rj]); return STEP_OK;
                case 0x0450EU: ctx->fregs[rd] = la64_fclass_f64(ctx->fregs[rj]); return STEP_OK;
                case 0x04511U: {
                    float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
                    ctx->fregs[rd] = (a < 0.0f) ? RV_CANONICAL_NAN_F : f32_to_bits((float)__builtin_sqrt((double)a));
                    return STEP_OK;
                }
                case 0x04512U: {
                    double a = bits_to_f64(ctx->fregs[rj]);
                    ctx->fregs[rd] = (a < 0.0) ? RV_CANONICAL_NAN_D : f64_to_bits(__builtin_sqrt(a));
                    return STEP_OK;
                }
                case 0x04515U: /* FRECIP.S */
                case 0x0451DU: /* FRECIPE.S (LA64 v1.10) */
                    ctx->fregs[rd] = (uint64_t)f32_to_bits(1.0f / bits_to_f32((uint32_t)ctx->fregs[rj]));
                    return STEP_OK;
                case 0x04516U: /* FRECIP.D */
                case 0x0451EU: /* FRECIPE.D (LA64 v1.10) */
                    ctx->fregs[rd] = f64_to_bits(1.0 / bits_to_f64(ctx->fregs[rj]));
                    return STEP_OK;
                case 0x04519U: /* FRSQRT.S */
                case 0x04521U: { /* FRSQRTE.S (LA64 v1.10) */
                    float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
                    ctx->fregs[rd] = (a < 0.0f) ? RV_CANONICAL_NAN_F : (uint64_t)f32_to_bits(1.0f / (float)__builtin_sqrt((double)a));
                    return STEP_OK;
                }
                case 0x0451AU: /* FRSQRT.D */
                case 0x04522U: { /* FRSQRTE.D (LA64 v1.10) */
                    double a = bits_to_f64(ctx->fregs[rj]);
                    ctx->fregs[rd] = (a < 0.0) ? RV_CANONICAL_NAN_D : f64_to_bits(1.0 / __builtin_sqrt(a));
                    return STEP_OK;
                }
                case 0x04525U: ctx->fregs[rd] = (uint32_t)ctx->fregs[rj]; return STEP_OK; /* FMOV.S */
                case 0x04526U: ctx->fregs[rd] = ctx->fregs[rj]; return STEP_OK;           /* FMOV.D */
                case 0x04529U: ctx->fregs[rd] = (uint32_t)ctx->regs[rj]; return STEP_OK;  /* MOVGR2FR.W */
                case 0x0452AU: ctx->fregs[rd] = ctx->regs[rj]; return STEP_OK;            /* MOVGR2FR.D */
                case 0x0452BU: ctx->fregs[rd] = (ctx->fregs[rd] & 0xFFFFFFFFULL) | ((ctx->regs[rj] & 0xFFFFFFFFULL) << 32); return STEP_OK;
                case 0x0452DU: if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)ctx->fregs[rj]); return STEP_OK; /* MOVFR2GR.S */
                case 0x0452EU: if (rd) ctx->regs[rd] = ctx->fregs[rj]; return STEP_OK;                         /* MOVFR2GR.D */
                case 0x0452FU: if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)(ctx->fregs[rj] >> 32)); return STEP_OK;
                case 0x04530U: { /* MOVGR2FCSR */
                    uint32_t fcs = rd & 3U, v = (uint32_t)ctx->regs[rj];
                    if (fcs == 0U)      ctx->la64.fcsr0 = v & 0x1F1F031FU;
                    else if (fcs == 1U) ctx->la64.fcsr0 = (ctx->la64.fcsr0 & ~0x1FU) | (v & 0x1FU);
                    else if (fcs == 2U) ctx->la64.fcsr0 = (ctx->la64.fcsr0 & ~0x1F1F0000U) | (v & 0x1F1F0000U);
                    else                ctx->la64.fcsr0 = (ctx->la64.fcsr0 & ~0x300U) | (v & 0x300U);
                    return STEP_OK;
                }
                case 0x04532U: { /* MOVFCSR2GR */
                    uint32_t fcs = rj & 3U, v = ctx->la64.fcsr0;
                    if (fcs == 1U)      v &= 0x1FU;
                    else if (fcs == 2U) v &= 0x1F1F0000U;
                    else if (fcs == 3U) v &= 0x300U;
                    if (rd) ctx->regs[rd] = (uint64_t)v;
                    return STEP_OK;
                }
                case 0x04534U: /* MOVFR2CF */
                    if (ctx->fregs[rj] & 1ULL) ctx->la64.fcc |= (uint8_t)(1U << (rd & 7U));
                    else                       ctx->la64.fcc &= (uint8_t)~(1U << (rd & 7U));
                    return STEP_OK;
                case 0x04535U: /* MOVCF2FR */
                    ctx->fregs[rd] = (uint64_t)((ctx->la64.fcc >> (rj & 7U)) & 1U);
                    return STEP_OK;
                case 0x04536U: /* MOVGR2CF */
                    if (ctx->regs[rj] & 1ULL) ctx->la64.fcc |= (uint8_t)(1U << (rd & 7U));
                    else                      ctx->la64.fcc &= (uint8_t)~(1U << (rd & 7U));
                    return STEP_OK;
                case 0x04537U: /* MOVCF2GR */
                    if (rd) ctx->regs[rd] = (uint64_t)((ctx->la64.fcc >> (rj & 7U)) & 1U);
                    return STEP_OK;
                case 0x04646U: ctx->fregs[rd] = f32_to_bits((float)bits_to_f64(ctx->fregs[rj])); return STEP_OK;  /* FCVT.S.D */
                case 0x04649U: ctx->fregs[rd] = f64_to_bits((double)bits_to_f32((uint32_t)ctx->fregs[rj])); return STEP_OK; /* FCVT.D.S */
                case 0x04744U: ctx->fregs[rd] = f32_to_bits((float)(int32_t)ctx->fregs[rj]); return STEP_OK;      /* FFINT.S.W */
                case 0x04746U: ctx->fregs[rd] = f32_to_bits((float)(int64_t)ctx->fregs[rj]); return STEP_OK;      /* FFINT.S.L */
                case 0x04748U: ctx->fregs[rd] = f64_to_bits((double)(int32_t)ctx->fregs[rj]); return STEP_OK;     /* FFINT.D.W */
                case 0x0474AU: ctx->fregs[rd] = f64_to_bits((double)(int64_t)ctx->fregs[rj]); return STEP_OK;     /* FFINT.D.L */
                case 0x04509U: case 0x0450AU: { /* FLOGB.S / FLOGB.D */
                    uint64_t out_b = 0ULL;
                    if (la64_flogb_exec(ctx, op22 == 0x04509U, ctx->fregs[rj], &out_b)) {
                        *trap_cause = LA64_EXCCODE_FPE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = out_b;
                    return STEP_OK;
                }
                case 0x04681U: case 0x04682U: case 0x04689U: case 0x0468AU: /* FTINTRM.{W,L}.{S,D} */
                case 0x04691U: case 0x04692U: case 0x04699U: case 0x0469AU: /* FTINTRP.{W,L}.{S,D} */
                case 0x046A1U: case 0x046A2U: case 0x046A9U: case 0x046AAU: /* FTINTRZ.{W,L}.{S,D} */
                case 0x046B1U: case 0x046B2U: case 0x046B9U: case 0x046BAU: /* FTINTRNE.{W,L}.{S,D} */
                case 0x046C1U: case 0x046C2U: case 0x046C9U: case 0x046CAU: { /* FTINT.{W,L}.{S,D} */
                    uint32_t grp = (op22 >> 4) & 0xFU; /* 8=RM, 9=RP, A=RZ, B=RNE, C=FCSR0.RM */
                    uint32_t rm = (grp == 0x8U) ? 3U :
                                  (grp == 0x9U) ? 2U :
                                  (grp == 0xAU) ? 1U :
                                  (grp == 0xBU) ? 0U : ((ctx->la64.fcsr0 >> 8) & 3U);
                    bool is_d_in  = ((op22 & 0x3U) == 2U);
                    bool is_l_out = ((op22 & 0x8U) != 0U);
                    double dv = is_d_in ? bits_to_f64(ctx->fregs[rj])
                                        : (double)bits_to_f32((uint32_t)ctx->fregs[rj]);
                    uint64_t out_b = 0ULL;
                    if (la64_ftint_exec(ctx, dv, rm, is_l_out, &out_b)) {
                        *trap_cause = LA64_EXCCODE_FPE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = out_b;
                    return STEP_OK;
                }
                case 0x04791U: case 0x04792U: { /* FRINT.S / FRINT.D */
                    uint64_t out_b = 0ULL;
                    if (la64_frint_exec(ctx, op22 == 0x04791U, ctx->fregs[rj], &out_b)) {
                        *trap_cause = LA64_EXCCODE_FPE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = out_b;
                    return STEP_OK;
                }
                default: break;
            }
        }

        /* 9d. 2R Integer / Bitwise / RDTIME / CPUCFG (0x00001000..0x00006FFF) */
        if ((insn >> 15) == 0U) {
            uint32_t op22 = insn >> 10;
            uint64_t vj = ctx->regs[rj], res = 0ULL;
            switch (op22) {
                case 0x04U: res = rv_clz32(~(uint32_t)vj); break; /* CLO.W */
                case 0x05U: res = rv_clz32((uint32_t)vj); break;  /* CLZ.W */
                case 0x06U: res = rv_ctz32(~(uint32_t)vj); break; /* CTO.W */
                case 0x07U: res = rv_ctz32((uint32_t)vj); break;  /* CTZ.W */
                case 0x08U: res = rv_clz64(~vj); break;           /* CLO.D */
                case 0x09U: res = rv_clz64(vj); break;            /* CLZ.D */
                case 0x0AU: res = rv_ctz64(~vj); break;           /* CTO.D */
                case 0x0BU: res = rv_ctz64(vj); break;            /* CTZ.D */
                case 0x0CU: { /* REVB.2H */
                    uint32_t w = (uint32_t)vj;
                    uint32_t r = ((w & 0x00FF00FFU) << 8) | ((w & 0xFF00FF00U) >> 8);
                    res = sext32_to_64(r);
                    break;
                }
                case 0x0DU: /* REVB.4H */
                    res = ((vj & 0x00FF00FF00FF00FFULL) << 8) | ((vj & 0xFF00FF00FF00FF00ULL) >> 8);
                    break;
                case 0x0EU: /* REVB.2W */
                    res = ((uint64_t)__builtin_bswap32((uint32_t)vj)) |
                          ((uint64_t)__builtin_bswap32((uint32_t)(vj >> 32)) << 32);
                    break;
                case 0x0FU: res = __builtin_bswap64(vj); break; /* REVB.D */
                case 0x10U: /* REVH.2W */
                    res = (((vj & 0x0000FFFF0000FFFFULL) << 16) | ((vj & 0xFFFF0000FFFF0000ULL) >> 16));
                    break;
                case 0x11U: /* REVH.D */
                    res = ((vj & 0xFFFFULL) << 48) | (((vj >> 16) & 0xFFFFULL) << 32) |
                          (((vj >> 32) & 0xFFFFULL) << 16) | ((vj >> 48) & 0xFFFFULL);
                    break;
                case 0x12U: { /* BITREV.4B */
                    uint32_t r = ((uint32_t)la64_bitrev8((uint8_t)vj)) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 8)) << 8) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 16)) << 16) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 24)) << 24);
                    res = sext32_to_64(r);
                    break;
                }
                case 0x13U: { /* BITREV.8B */
                    uint64_t r = 0ULL;
                    for (int b = 0; b < 8; ++b) r |= (uint64_t)la64_bitrev8((uint8_t)(vj >> (b * 8))) << (b * 8);
                    res = r;
                    break;
                }
                case 0x14U: { /* BITREV.W */
                    uint32_t r = ((uint32_t)la64_bitrev8((uint8_t)vj) << 24) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 8)) << 16) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 16)) << 8) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 24)));
                    res = sext32_to_64(r);
                    break;
                }
                case 0x15U: { /* BITREV.D */
                    uint64_t r = 0ULL;
                    for (int b = 0; b < 8; ++b) r |= (uint64_t)la64_bitrev8((uint8_t)(vj >> (b * 8))) << ((7 - b) * 8);
                    res = r;
                    break;
                }
                case 0x16U: res = (uint64_t)(int64_t)(int16_t)vj; break; /* EXT.W.H */
                case 0x17U: res = (uint64_t)(int64_t)(int8_t)vj; break;  /* EXT.W.B */
                case 0x18U: case 0x19U: case 0x1AU: { /* RDTIMEL.W / RDTIMEH.W / RDTIME.D */
                    uint64_t t = rv64_jit_helper_rdtime(ctx) + ctx->la64.cntc;
                    uint64_t v = (op22 == 0x18U) ? sext32_to_64((uint32_t)t) :
                                 (op22 == 0x19U) ? sext32_to_64((uint32_t)(t >> 32)) : t;
                    if (rd != 0U) ctx->regs[rd] = v;
                    if (rj != 0U && rj != rd) ctx->regs[rj] = ctx->la64.tid;
                    return STEP_OK;
                }
                case 0x1BU: /* CPUCFG */
                    res = (uint64_t)la64_cpucfg_read((uint32_t)vj);
                    break;
                default:
                    *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            return STEP_OK;
        }

        /* 9e. 3R Integer / Shift / Mul / Div / CRC / SYSCALL / BREAK */
        uint64_t a = ctx->regs[rj], b = ctx->regs[rk], res = 0ULL;
        if (hi17 == 0x0002U) { /* ASRTLE.D */
            if ((int64_t)a > (int64_t)b) { *trap_cause = LA64_EXCCODE_BCE; *trap_tval = 0ULL; return STEP_TRAP; }
            return STEP_OK;
        }
        if (hi17 == 0x0003U) { /* ASRTGT.D */
            if ((int64_t)a <= (int64_t)b) { *trap_cause = LA64_EXCCODE_BCE; *trap_tval = 0ULL; return STEP_TRAP; }
            return STEP_OK;
        }
        if ((hi17 >> 2) == 0x0002U) { /* ALSL.W */
            uint32_t sh = (hi17 & 3U) + 1U;
            if (rd) ctx->regs[rd] = sext32_to_64(((uint32_t)a << sh) + (uint32_t)b);
            return STEP_OK;
        }
        if ((hi17 >> 2) == 0x0003U) { /* ALSL.WU */
            uint32_t sh = (hi17 & 3U) + 1U;
            if (rd) ctx->regs[rd] = (uint64_t)(uint32_t)(((uint32_t)a << sh) + (uint32_t)b);
            return STEP_OK;
        }
        if ((hi17 >> 2) == 0x0004U) { /* BYTEPICK.W */
            uint32_t sa2 = hi17 & 3U;
            uint64_t cat = ((uint64_t)(uint32_t)b << 32) | (uint64_t)(uint32_t)a;
            if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)(cat >> (sa2 * 8U)));
            return STEP_OK;
        }
        if ((hi17 >> 3) == 0x0003U) { /* BYTEPICK.D */
            uint32_t sa3 = hi17 & 7U;
            uint64_t v = (sa3 == 0U) ? a : ((a >> (sa3 * 8U)) | (b << (64U - sa3 * 8U)));
            if (rd) ctx->regs[rd] = v;
            return STEP_OK;
        }
        if ((hi17 >> 2) == 0x0016U) { /* ALSL.D */
            uint32_t sh = (hi17 & 3U) + 1U;
            if (rd) ctx->regs[rd] = (a << sh) + b;
            return STEP_OK;
        }
        if (hi17 >= 0x0048U && hi17 <= 0x004FU) { /* CRC.W.* / CRCC.W.* */
            int bytes = 1 << (hi17 & 3U);
            uint32_t poly = (hi17 >= 0x004CU) ? 0x82F63B78U : 0xEDB88320U;
            if (rd) ctx->regs[rd] = sext32_to_64(la64_crc32_step((uint32_t)b, a, bytes, poly));
            return STEP_OK;
        }
        if (hi17 == 0x0054U) { *trap_cause = LA64_EXCCODE_BRK; *trap_tval = insn; return STEP_TRAP; }
        if (hi17 == 0x0056U) { *trap_cause = LA64_EXCCODE_SYS; *trap_tval = insn; return STEP_TRAP; }

        switch (hi17) {
            case 0x0020U: res = sext32_to_64((uint32_t)a + (uint32_t)b); break;           /* ADD.W */
            case 0x0021U: res = a + b; break;                                             /* ADD.D */
            case 0x0022U: res = sext32_to_64((uint32_t)a - (uint32_t)b); break;           /* SUB.W */
            case 0x0023U: res = a - b; break;                                             /* SUB.D */
            case 0x0024U: res = ((int64_t)a < (int64_t)b) ? 1ULL : 0ULL; break;           /* SLT */
            case 0x0025U: res = (a < b) ? 1ULL : 0ULL; break;                             /* SLTU */
            case 0x0026U: res = (b == 0ULL) ? 0ULL : a; break;                            /* MASKEQZ */
            case 0x0027U: res = (b != 0ULL) ? 0ULL : a; break;                            /* MASKNEZ */
            case 0x0028U: res = ~(a | b); break;                                          /* NOR */
            case 0x0029U: res = a & b; break;                                             /* AND */
            case 0x002AU: res = a | b; break;                                             /* OR */
            case 0x002BU: res = a ^ b; break;                                             /* XOR */
            case 0x002CU: res = a | ~b; break;                                            /* ORN */
            case 0x002DU: res = a & ~b; break;                                            /* ANDN */
            case 0x002EU: res = sext32_to_64((uint32_t)a << (b & 31U)); break;            /* SLL.W */
            case 0x002FU: res = sext32_to_64((uint32_t)a >> (b & 31U)); break;            /* SRL.W */
            case 0x0030U: res = sext32_to_64((uint32_t)((int32_t)a >> (b & 31U))); break; /* SRA.W */
            case 0x0031U: res = a << (b & 63U); break;                                    /* SLL.D */
            case 0x0032U: res = a >> (b & 63U); break;                                    /* SRL.D */
            case 0x0033U: res = (uint64_t)((int64_t)a >> (b & 63U)); break;               /* SRA.D */
            case 0x0036U: res = sext32_to_64(rv_ror32((uint32_t)a, (uint32_t)b)); break;  /* ROTR.W */
            case 0x0037U: res = rv_ror64(a, (uint32_t)b); break;                          /* ROTR.D */
            case 0x0038U: res = sext32_to_64((uint32_t)((int32_t)a * (int32_t)b)); break; /* MUL.W */
            case 0x0039U: res = (uint64_t)(((int64_t)(int32_t)a * (int64_t)(int32_t)b) >> 32); break; /* MULH.W */
            case 0x003AU: res = sext32_to_64((uint32_t)(((uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b) >> 32)); break; /* MULH.WU */
            case 0x003BU: res = a * b; break;                                             /* MUL.D */
            case 0x003CU: {                                                               /* MULH.D */
#if defined(__SIZEOF_INT128__)
                res = (uint64_t)(((__int128)(int64_t)a * (__int128)(int64_t)b) >> 64);
#else
                res = mulh_signed64((int64_t)a, (int64_t)b);
#endif
                break;
            }
            case 0x003DU: {                                                               /* MULH.DU */
#if defined(__SIZEOF_INT128__)
                res = (uint64_t)(((unsigned __int128)a * (unsigned __int128)b) >> 64);
#else
                res = mulh_unsigned64(a, b);
#endif
                break;
            }
            case 0x003EU: res = (uint64_t)((int64_t)(int32_t)a * (int64_t)(int32_t)b); break;   /* MULW.D.W */
            case 0x003FU: res = (uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b; break;           /* MULW.D.WU */
            case 0x0040U: { /* DIV.W */
                int32_t sa = (int32_t)a, sb = (int32_t)b;
                res = (sb == 0) ? UINT64_MAX : ((sa == INT32_MIN && sb == -1) ? sext32_to_64((uint32_t)INT32_MIN) : sext32_to_64((uint32_t)(sa / sb)));
                break;
            }
            case 0x0041U: { /* MOD.W */
                int32_t sa = (int32_t)a, sb = (int32_t)b;
                res = (sb == 0) ? sext32_to_64((uint32_t)sa) : ((sa == INT32_MIN && sb == -1) ? 0ULL : sext32_to_64((uint32_t)(sa % sb)));
                break;
            }
            case 0x0042U: { /* DIV.WU */
                uint32_t ua = (uint32_t)a, ub = (uint32_t)b;
                res = (ub == 0U) ? UINT64_MAX : sext32_to_64(ua / ub);
                break;
            }
            case 0x0043U: { /* MOD.WU */
                uint32_t ua = (uint32_t)a, ub = (uint32_t)b;
                res = (ub == 0U) ? sext32_to_64(ua) : sext32_to_64(ua % ub);
                break;
            }
            case 0x0044U: { /* DIV.D */
                int64_t sa = (int64_t)a, sb = (int64_t)b;
                res = (sb == 0) ? UINT64_MAX : ((sa == INT64_MIN && sb == -1) ? (uint64_t)INT64_MIN : (uint64_t)(sa / sb));
                break;
            }
            case 0x0045U: { /* MOD.D */
                int64_t sa = (int64_t)a, sb = (int64_t)b;
                res = (sb == 0) ? (uint64_t)sa : ((sa == INT64_MIN && sb == -1) ? 0ULL : (uint64_t)(sa % sb));
                break;
            }
            case 0x0046U: res = (b == 0ULL) ? UINT64_MAX : (a / b); break;                /* DIV.DU */
            case 0x0047U: res = (b == 0ULL) ? a : (a % b); break;                         /* MOD.DU */
            default:
                *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
        }
        if (rd != 0U) ctx->regs[rd] = res;
        return STEP_OK;
    }

    *trap_cause = LA64_EXCCODE_INE;
    *trap_tval = insn;
    return STEP_TRAP;
}


#endif /* AEROVM_LA64_EXEC_H */

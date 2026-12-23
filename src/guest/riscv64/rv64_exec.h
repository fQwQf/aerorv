/* RISC-V 64 privileged & scalar 32-bit instruction execution semantics. */
#ifndef AEROVM_RV64_EXEC_H
#define AEROVM_RV64_EXEC_H

/* Shared by the interpreter and translated privileged-instruction exits. */
static bool execute_privileged(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *next_pc) {
    uint32_t f7 = insn >> 25, rd = (insn >> 7) & 31, rs1 = (insn >> 15) & 31;
    uint32_t rs2 = (insn >> 20) & 31;
    if (insn == 0x10200073U) { /* SRET */
        if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U || ctx->privilege < RV_PRIV_S) return false;
        uint64_t mstatus = ctx->mstatus;
        if (ctx->privilege == RV_PRIV_S && (mstatus & RV_MSTATUS_TSR) != 0ULL) return false;
        set_reservation_valid(ctx, 0);
        int spp = ((mstatus & RV_MSTATUS_SPP) != 0ULL) ? RV_PRIV_S : RV_PRIV_U;
        bool spie = (mstatus & RV_MSTATUS_SPIE) != 0ULL;
        uint64_t next_mstatus = (mstatus & ~(RV_MSTATUS_SIE | RV_MSTATUS_SPP | RV_MSTATUS_MPRV)) |
                                RV_MSTATUS_SPIE;
        if (spie) next_mstatus |= RV_MSTATUS_SIE;
        csr_set_mstatus(ctx, next_mstatus);
        ctx->privilege = spp;
        *next_pc = ctx->sepc;
    } else if (insn == 0x30200073U) { /* MRET */
        if (ctx->privilege != RV_PRIV_M) return false;
        set_reservation_valid(ctx, 0);
        uint64_t mstatus = ctx->mstatus;
        int mpp = (int)((mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
        bool mpie = (mstatus & RV_MSTATUS_MPIE) != 0ULL;
        uint64_t next_mstatus = (mstatus & ~(RV_MSTATUS_MIE | RV_MSTATUS_MPP_MASK)) |
                                RV_MSTATUS_MPIE;
        if (mpie) next_mstatus |= RV_MSTATUS_MIE;
        if (mpp != RV_PRIV_M) next_mstatus &= ~RV_MSTATUS_MPRV;
        csr_set_mstatus(ctx, next_mstatus);
        ctx->privilege = mpp;
        *next_pc = ctx->mepc;
    } else if (f7 == 0x09U && rd == 0U) { /* SFENCE.VMA */
        if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U || ctx->privilege < RV_PRIV_S) return false;
        if (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TVM) != 0ULL) return false;
        bool all_asid = (rs2 == 0U);
        uint64_t asid = all_asid ? 0ULL : (ctx->regs[rs2] & 0xFFFFULL);
        if (rs1 == 0U) {
            if (all_asid) {
                tlb_flush(ctx);
                rv64_jit_invalidate_va_cache(ctx);
            } else {
                rv64_tlb_flush_asid(ctx, asid);
                rv64_jit_invalidate_va_asid(ctx, asid);
            }
        } else {
            uint64_t sf_va = ctx->regs[rs1];
            bool flushed_all = all_asid ? rv64_tlb_flush_va(ctx, sf_va)
                                        : rv64_tlb_flush_va_asid(ctx, sf_va, asid);
            if (flushed_all) {
                rv64_jit_invalidate_va_cache(ctx);
            } else {
                rv64_jit_invalidate_va_page(ctx, sf_va);
            }
        }
    } else return false;
    return true;
}
#if RV_JIT_A64
int64_t rv64_jit_helper_priv(aerovm_cpu_t *ctx, uint64_t insn, uint64_t len, uint64_t retired) {
    uint64_t pc = ctx->pc + len;
    if (!execute_privileged(ctx, (uint32_t)insn, &pc))
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ILLEGAL_INSN, insn, retired);
    ctx->pc = pc;
    ctx->jit_flags_dirty = 1;
    ctx->jit_check_irq = 2;
    return retired + 1;
}
#endif


/* Zicboz cbo.zero: zero the aligned 64-byte cache block containing rs1.
 * Uses architectural store permission/translation and SMC notification so
 * zeroed code pages are invalidated just like ordinary stores. Non-RAM
 * targets raise a store access fault (CMOs on device memory are unspecified). */
static int execute_cbo_zero(aerovm_cpu_t *ctx, uint32_t rs1, uint64_t next_pc,
                            uint64_t *trap_cause, uint64_t *trap_tval) {
    (void)next_pc;
    uint64_t base_va = ctx->regs[rs1] & ~(uint64_t)(RV_ZICBOZ_BLOCK_SIZE - 1U);
    bool xlate = needs_data_translation(ctx);
    aerovm_vm_core_t *m = ctx->machine;
    for (uint32_t off = 0U; off < RV_ZICBOZ_BLOCK_SIZE; off += 8U) {
        uint64_t va = base_va + off;
        uint64_t pa = va;
        uint8_t *hp = NULL;
        if (xlate) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, trap_cause, trap_tval))) {
                return STEP_TRAP;
            }
        }
        if (m == NULL || !ram_in_bounds(ctx, pa, 8ULL) || (xlate && hp == NULL)) {
            uint64_t vram_off = 0ULL;
            if (m != NULL && vram_resolve_offset(ctx, pa, 8ULL, &vram_off)) {
                vram_write(ctx, vram_off, 8, 0ULL);
                continue;
            }
            *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
            *trap_tval = va;
            return STEP_TRAP;
        }
        invalidate_reservation(ctx, pa, 8ULL);
        if (xlate) {
            write_le64(hp + (pa & 0xFFFULL), 0ULL);
        } else {
            ram_write_u64_off(ctx, ram_gpa_offset_fast_m(m, pa), 0ULL);
        }
        rv64_jit_smc_write_range(ctx, ram_gpa_offset_fast_m(m, pa), 8U);
    }
    return STEP_OK;
}

RV_INLINE int execute_insn32(aerovm_cpu_t *ctx, uint32_t insn, int insn_len,
                             uint64_t *out_next_pc, uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t opcode = insn & 0x7FU;
    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t f3 = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t f7 = (insn >> 25) & 0x7FU;

    uint64_t ext = ctx->isa.ext_mask;
    uint64_t pc_align_mask = ((ext & AEROVM_EXT_C) != 0ULL) ? 1ULL : 3ULL;
    uint64_t next_pc = ctx->pc + (uint64_t)(uint32_t)insn_len;

    switch (opcode) {
        case 0x37: { /* LUI */
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(insn & 0xFFFFF000U);
            break;
        }
        case 0x17: { /* AUIPC */
            if (rd != 0U) ctx->regs[rd] = ctx->pc + sext32_to_64(insn & 0xFFFFF000U);
            break;
        }
        case 0x6F: { /* JAL */
            uint64_t target = ctx->pc + imm_j(insn);
            if (RV_UNLIKELY((target & pc_align_mask) != 0ULL)) {
                *trap_cause = RV_CAUSE_INSN_MISALIGNED;
                *trap_tval = target;
                return STEP_TRAP;
            }
            if (rd != 0U) ctx->regs[rd] = next_pc;
            next_pc = target;
            break;
        }
        case 0x67: { /* JALR */
            if (RV_UNLIKELY(f3 != 0U)) goto illegal;
            uint64_t target = (ctx->regs[rs1] + imm_i(insn)) & ~1ULL;
            if (RV_UNLIKELY((target & pc_align_mask) != 0ULL)) {
                *trap_cause = RV_CAUSE_INSN_MISALIGNED;
                *trap_tval = target;
                return STEP_TRAP;
            }
            if (rd != 0U) ctx->regs[rd] = next_pc;
            next_pc = target;
            break;
        }
        case 0x63: { /* BRANCH */
            uint64_t a = ctx->regs[rs1];
            uint64_t b = ctx->regs[rs2];
            bool taken;
            switch (f3) {
                case 0: taken = (a == b); break;
                case 1: taken = (a != b); break;
                case 4: taken = ((int64_t)a < (int64_t)b); break;
                case 5: taken = ((int64_t)a >= (int64_t)b); break;
                case 6: taken = (a < b); break;
                case 7: taken = (a >= b); break;
                default: goto illegal;
            }
            if (taken) {
                uint64_t target = ctx->pc + imm_b(insn);
                if (RV_UNLIKELY((target & pc_align_mask) != 0ULL)) {
                    *trap_cause = RV_CAUSE_INSN_MISALIGNED;
                    *trap_tval = target;
                    return STEP_TRAP;
                }
                next_pc = target;
            }
            break;
        }
        case 0x03: { /* LOAD */
            uint64_t addr = ctx->regs[rs1] + imm_i(insn);
            uint64_t raw = 0ULL;
            int width;
            bool is_signed;
            switch (f3) {
                case 0: width = 1; is_signed = true;  break; /* LB */
                case 1: width = 2; is_signed = true;  break; /* LH */
                case 2: width = 4; is_signed = true;  break; /* LW */
                case 3: width = 8; is_signed = false; break; /* LD */
                case 4: width = 1; is_signed = false; break; /* LBU */
                case 5: width = 2; is_signed = false; break; /* LHU */
                case 6: width = 4; is_signed = false; break; /* LWU */
                default: goto illegal;
            }
            int st = guest_load(ctx, addr, width, is_signed, false, rd, next_pc, &raw, trap_cause, trap_tval);
            if (RV_UNLIKELY(st != STEP_OK)) return st;
            if (rd != 0U) {
                uint64_t val;
                if (width == 1)      val = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                else if (width == 2) val = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                else if (width == 4) val = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                else                 val = raw;
                ctx->regs[rd] = val;
            }
            break;
        }
        case 0x07: { /* LOAD-FP (FLW, FLD) + Vector Load (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!csr_is_fp_enabled(ctx) || (f3 == 3U && (ext & AEROVM_EXT_D) == 0ULL)) goto illegal;
                uint64_t addr = ctx->regs[rs1] + imm_i(insn);
                int width = (f3 == 2U) ? 4 : 8;
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, false, true, rd, next_pc, &raw, trap_cause, trap_tval);
                if (RV_UNLIKELY(st != STEP_OK)) return st;
                ctx->fregs[rd] = (width == 4) ? fp_box_f32_bits((uint32_t)raw) : raw;
                aerovm_note_state_dirty(ctx, RV_STATE_DIRTY_FP);
                csr_mark_fp_dirty(ctx);
            } else {
                if ((ext & AEROVM_EXT_V) == 0ULL || !execute_vector_load(ctx, insn, trap_cause, trap_tval)) { if ((ext & AEROVM_EXT_V) == 0ULL) goto illegal; return STEP_TRAP; }
            }
            break;
        }
        case 0x23: { /* STORE */
            uint64_t addr = ctx->regs[rs1] + imm_s(insn);
            uint64_t val = ctx->regs[rs2];
            int width;
            switch (f3) {
                case 0: width = 1; break;
                case 1: width = 2; break;
                case 2: width = 4; break;
                case 3: width = 8; break;
                default: goto illegal;
            }
            int st = guest_store(ctx, addr, width, val, next_pc, trap_cause, trap_tval);
            if (RV_UNLIKELY(st != STEP_OK)) return st;
            break;
        }
        case 0x27: { /* STORE-FP (FSW, FSD) + Vector Store (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!csr_is_fp_enabled(ctx) || (f3 == 3U && (ext & AEROVM_EXT_D) == 0ULL)) goto illegal;
                uint64_t addr = ctx->regs[rs1] + imm_s(insn);
                int width = (f3 == 2U) ? 4 : 8;
                uint64_t val = ctx->fregs[rs2];
                int st = guest_store(ctx, addr, width, val, next_pc, trap_cause, trap_tval);
                if (RV_UNLIKELY(st != STEP_OK)) return st;
            } else {
                if ((ext & AEROVM_EXT_V) == 0ULL || !execute_vector_store(ctx, insn, trap_cause, trap_tval)) { if ((ext & AEROVM_EXT_V) == 0ULL) goto illegal; return STEP_TRAP; }
            }
            break;
        }
        case 0x43:
        case 0x47:
        case 0x4B:
        case 0x4F: { /* FMADD / FMSUB / FNMSUB / FNMADD */
            if ((((insn >> 25) & 3U) == 1U && (ext & AEROVM_EXT_D) == 0ULL) || (ext & AEROVM_EXT_F) == 0ULL) goto illegal;
            if (!execute_fma(ctx, opcode, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x53: { /* OP-FP */
            if ((ext & AEROVM_EXT_F) == 0ULL || (((f7 & 1U) != 0U || f7 == 0x20U) && (ext & AEROVM_EXT_D) == 0ULL)) goto illegal;
            if (!execute_op_fp(ctx, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x57: { /* OP-V (RVV 1.0) */
            if ((ext & AEROVM_EXT_V) == 0ULL) goto illegal;
            if (!execute_op_v(ctx, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x13: { /* OP-IMM (64-bit) */
            uint64_t a = ctx->regs[rs1];
            uint64_t imm = imm_i(insn);
            uint64_t res;
            switch (f3) {
                case 0: res = a + imm; break;
                case 2: res = ((int64_t)a < (int64_t)imm) ? 1ULL : 0ULL; break;
                case 3: res = (a < imm) ? 1ULL : 0ULL; break;
                case 4: res = a ^ imm; break;
                case 6: res = a | imm; break;
                case 7: res = a & imm; break;
                case 1: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    uint32_t shamt = imm12 & 0x3FU;
                    if (top6 == 0x00U) {
                        res = a << shamt;
                    } else if (top6 == 0x0AU && (ext & AEROVM_EXT_ZBS) != 0ULL) { /* BSETI (Zbs) */
                        res = a | (1ULL << shamt);
                    } else if (top6 == 0x12U && (ext & AEROVM_EXT_ZBS) != 0ULL) { /* BCLRI (Zbs) */
                        res = a & ~(1ULL << shamt);
                    } else if (top6 == 0x1AU && (ext & AEROVM_EXT_ZBS) != 0ULL) { /* BINVI (Zbs) */
                        res = a ^ (1ULL << shamt);
                    } else if (imm12 == 0x600U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CLZ (Zbb) */
                        res = rv_clz64(a);
                    } else if (imm12 == 0x601U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CTZ (Zbb) */
                        res = rv_ctz64(a);
                    } else if (imm12 == 0x602U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CPOP (Zbb) */
                        res = rv_cpop64(a);
                    } else if (imm12 == 0x604U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* SEXT.B (Zbb) */
                        res = (uint64_t)(int64_t)(int8_t)a;
                    } else if (imm12 == 0x605U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* SEXT.H (Zbb) */
                        res = (uint64_t)(int64_t)(int16_t)a;
                    } else {
                        goto illegal;
                    }
                    break;
                }
                case 5: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    uint32_t shamt = imm12 & 0x3FU;
                    if (top6 == 0x00U) {
                        res = a >> shamt;
                    } else if (top6 == 0x10U) {
                        res = (uint64_t)((int64_t)a >> shamt);
                    } else if (top6 == 0x18U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* RORI (Zbb) */
                        res = rv_ror64(a, shamt);
                    } else if (top6 == 0x12U && (ext & AEROVM_EXT_ZBS) != 0ULL) { /* BEXTI (Zbs) */
                        res = (a >> shamt) & 1ULL;
                    } else if (imm12 == 0x287U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* ORC.B (Zbb) */
                        res = rv_orc_b(a);
                    } else if (imm12 == 0x6B8U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* REV8 (Zbb RV64) */
                        res = __builtin_bswap64(a);
                    } else {
                        goto illegal;
                    }
                    break;
                }
                default: goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            break;
        }
        case 0x1B: { /* OP-IMM-32 (RV64I word ops + Zba SLLI.UW + Zbb CLZW/CTZW/CPOPW/RORIW) */
            uint32_t a = (uint32_t)ctx->regs[rs1];
            uint32_t res;
            switch (f3) {
                case 0: /* ADDIW */
                    res = a + (uint32_t)imm_i(insn);
                    break;
                case 1: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    if (f7 == 0x00U) { /* SLLIW */
                        res = a << (rs2 & 0x1FU);
                    } else if (top6 == 0x02U && (ext & AEROVM_EXT_ZBA) != 0ULL) { /* SLLI.UW (Zba: full 64-bit) */
                        if (rd != 0U) ctx->regs[rd] = ((uint64_t)a) << (imm12 & 0x3FU);
                        goto op_imm_32_done;
                    } else if (imm12 == 0x600U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CLZW (Zbb) */
                        res = rv_clz32(a);
                    } else if (imm12 == 0x601U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CTZW (Zbb) */
                        res = rv_ctz32(a);
                    } else if (imm12 == 0x602U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* CPOPW (Zbb) */
                        res = rv_cpop32(a);
                    } else {
                        goto illegal;
                    }
                    break;
                }
                case 5: /* SRLIW / SRAIW / RORIW */
                    if (f7 == 0x00U) {
                        res = a >> (rs2 & 0x1FU);
                    } else if (f7 == 0x20U) {
                        res = (uint32_t)((int32_t)a >> (rs2 & 0x1FU));
                    } else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB) != 0ULL) { /* RORIW (Zbb) */
                        res = rv_ror32(a, rs2 & 0x1FU);
                    } else {
                        goto illegal;
                    }
                    break;
                default: goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(res);
op_imm_32_done:
            break;
        }
        case 0x33: { /* OP (64-bit R-type + RV64M) */
            uint64_t a = ctx->regs[rs1];
            uint64_t b = ctx->regs[rs2];
            uint64_t res;
            if (f7 == 0x01U) {
                if ((ext & AEROVM_EXT_M) == 0ULL) goto illegal;
                switch (f3) {
                    case 0: res = a * b; break;
                    case 1: /* MULH */
                        res = (uint64_t)((unsigned __int128)((__int128)(int64_t)a * (__int128)(int64_t)b) >> 64);
                        break;
                    case 2: /* MULHSU */
                        res = (uint64_t)((unsigned __int128)((__int128)(int64_t)a * (__int128)(uint64_t)b) >> 64);
                        break;
                    case 3: /* MULHU */
                        res = (uint64_t)(((unsigned __int128)a * (unsigned __int128)b) >> 64);
                        break;
                    case 4: /* DIV */
                        if (b == 0ULL) res = UINT64_MAX;
                        else if ((int64_t)a == INT64_MIN && (int64_t)b == -1LL) res = (uint64_t)INT64_MIN;
                        else res = (uint64_t)((int64_t)a / (int64_t)b);
                        break;
                    case 5: /* DIVU */
                        res = (b == 0ULL) ? UINT64_MAX : (a / b);
                        break;
                    case 6: /* REM */
                        if (b == 0ULL) res = a;
                        else if ((int64_t)a == INT64_MIN && (int64_t)b == -1LL) res = 0ULL;
                        else res = (uint64_t)((int64_t)a % (int64_t)b);
                        break;
                    case 7: /* REMU */
                        res = (b == 0ULL) ? a : (a % b);
                        break;
                    default: goto illegal;
                }
            } else {
                switch (f3) {
                    case 0:
                        if (f7 == 0x00U) res = a + b;
                        else if (f7 == 0x20U) res = a - b;
                        else goto illegal;
                        break;
                    case 1:
                        if (f7 == 0x00U) res = a << (b & 0x3FU);
                        else if (f7 == 0x14U && (ext & AEROVM_EXT_ZBS)) res = a | (1ULL << (b & 0x3FU)); /* BSET */
                        else if (f7 == 0x24U && (ext & AEROVM_EXT_ZBS)) res = a & ~(1ULL << (b & 0x3FU)); /* BCLR */
                        else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB)) res = rv_rol64(a, (uint32_t)b); /* ROL */
                        else if (f7 == 0x34U && (ext & AEROVM_EXT_ZBS)) res = a ^ (1ULL << (b & 0x3FU)); /* BINV */
                        else goto illegal;
                        break;
                    case 2:
                        if (f7 == 0x00U) res = ((int64_t)a < (int64_t)b) ? 1ULL : 0ULL;
                        else if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA)) res = (a << 1) + b; /* SH1ADD */
                        else goto illegal;
                        break;
                    case 3:
                        if (f7 != 0x00U) goto illegal;
                        res = (a < b) ? 1ULL : 0ULL;
                        break;
                    case 4:
                        if (f7 == 0x00U) res = a ^ b;
                        else if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB)) res = ((int64_t)a < (int64_t)b) ? a : b; /* MIN */
                        else if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA)) res = (a << 2) + b; /* SH2ADD */
                        else if (f7 == 0x20U && (ext & AEROVM_EXT_ZBB)) res = ~(a ^ b); /* XNOR */
                        else goto illegal;
                        break;
                    case 5:
                        if (f7 == 0x00U) res = a >> (b & 0x3FU);
                        else if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB)) res = (a < b) ? a : b; /* MINU */
                        else if (f7 == 0x07U && (ext & AEROVM_EXT_ZICOND)) res = (b == 0ULL) ? 0ULL : a; /* CZERO.EQZ */
                        else if (f7 == 0x20U) res = (uint64_t)((int64_t)a >> (b & 0x3FU));
                        else if (f7 == 0x24U && (ext & AEROVM_EXT_ZBS)) res = (a >> (b & 0x3FU)) & 1ULL; /* BEXT */
                        else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB)) res = rv_ror64(a, (uint32_t)b); /* ROR */
                        else goto illegal;
                        break;
                    case 6:
                        if (f7 == 0x00U) res = a | b;
                        else if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB)) res = ((int64_t)a > (int64_t)b) ? a : b; /* MAX */
                        else if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA)) res = (a << 3) + b; /* SH3ADD */
                        else if (f7 == 0x20U && (ext & AEROVM_EXT_ZBB)) res = a | ~b; /* ORN */
                        else goto illegal;
                        break;
                    case 7:
                        if (f7 == 0x00U) res = a & b;
                        else if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB)) res = (a > b) ? a : b; /* MAXU */
                        else if (f7 == 0x07U && (ext & AEROVM_EXT_ZICOND)) res = (b != 0ULL) ? 0ULL : a; /* CZERO.NEZ */
                        else if (f7 == 0x20U && (ext & AEROVM_EXT_ZBB)) res = a & ~b; /* ANDN */
                        else goto illegal;
                        break;
                    default: goto illegal;
                }
            }
            if (rd != 0U) ctx->regs[rd] = res;
            break;
        }
        case 0x3B: { /* OP-32 (RV64I/M word R-type + Zba *.UW + Zbb ZEXT.H/ROLW/RORW) */
            if (f7 == 0x04U && f3 == 0U && (ext & AEROVM_EXT_ZBA)) { /* ADD.UW (Zba: full 64-bit) */
                if (rd != 0U) ctx->regs[rd] = ((uint64_t)(uint32_t)ctx->regs[rs1]) + ctx->regs[rs2];
                break;
            }
            if (f7 == 0x10U && (f3 == 2U || f3 == 4U || f3 == 6U) && (ext & AEROVM_EXT_ZBA)) { /* SH{1,2,3}ADD.UW (Zba: full 64-bit) */
                uint32_t sh = f3 >> 1;
                if (rd != 0U) ctx->regs[rd] = (((uint64_t)(uint32_t)ctx->regs[rs1]) << sh) + ctx->regs[rs2];
                break;
            }
            if (f7 == 0x04U && f3 == 4U && rs2 == 0U && (ext & AEROVM_EXT_ZBB)) { /* ZEXT.H (Zbb RV64) */
                if (rd != 0U) ctx->regs[rd] = (uint64_t)(uint16_t)ctx->regs[rs1];
                break;
            }
            uint32_t a = (uint32_t)ctx->regs[rs1];
            uint32_t b = (uint32_t)ctx->regs[rs2];
            uint32_t res;
            if (f7 == 0x01U) {
                if ((ext & AEROVM_EXT_M) == 0ULL) goto illegal;
                switch (f3) {
                    case 0: res = a * b; break;
                    case 4: /* DIVW */
                        if (b == 0U) res = UINT32_MAX;
                        else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = (uint32_t)INT32_MIN;
                        else res = (uint32_t)((int32_t)a / (int32_t)b);
                        break;
                    case 5: /* DIVUW */
                        res = (b == 0U) ? UINT32_MAX : (a / b);
                        break;
                    case 6: /* REMW */
                        if (b == 0U) res = a;
                        else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = 0U;
                        else res = (uint32_t)((int32_t)a % (int32_t)b);
                        break;
                    case 7: /* REMUW */
                        res = (b == 0U) ? a : (a % b);
                        break;
                    default: goto illegal;
                }
            } else {
                switch (f3) {
                    case 0:
                        if (f7 == 0x00U) res = a + b;
                        else if (f7 == 0x20U) res = a - b;
                        else goto illegal;
                        break;
                    case 1:
                        if (f7 == 0x00U) res = a << (b & 0x1FU);
                        else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB)) res = rv_rol32(a, b); /* ROLW */
                        else goto illegal;
                        break;
                    case 5:
                        if (f7 == 0x00U) res = a >> (b & 0x1FU);
                        else if (f7 == 0x20U) res = (uint32_t)((int32_t)a >> (b & 0x1FU));
                        else if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB)) res = rv_ror32(a, b); /* RORW */
                        else goto illegal;
                        break;
                    default: goto illegal;
                }
            }
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(res);
            break;
        }
        case 0x0F: { /* MISC-MEM (FENCE, FENCE.I, Zicboz cbo.zero) */
            if (f3 == 2U) {
                /* cbo.zero: funct12=0x004, rd=0, any rs1 */
                if ((ext & AEROVM_EXT_ZICBOZ) == 0ULL || (insn >> 20) != 0x004U || rd != 0U) {
                    goto illegal;
                }
                int st = execute_cbo_zero(ctx, rs1, next_pc, trap_cause, trap_tval);
                if (st != STEP_OK) {
                    return st;
                }
                break;
            }
            if (f3 != 0U && (f3 != 1U || (ext & AEROVM_EXT_ZIFENCEI) == 0ULL)) {
                goto illegal;
            }
            if (ctx->num_harts > 1U) {
                if (f3 == 0U) {
                    uint32_t pred = (insn >> 24) & 0xFU;
                    uint32_t succ = (insn >> 20) & 0xFU;
                    /* Weakly ordered hosts also need load/load and store/store barriers. */
#if defined(__aarch64__)
                    if (pred && succ) {
#else
                    if ((pred & 5U) != 0U && (succ & 10U) != 0U) {
#endif
                        __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    }
                } else {
                    __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    (void)rv64_process_async_flags(ctx);
                }
            }
            break;
        }
        case 0x2F: { /* AMO (RV64A) */
            if ((ext & AEROVM_EXT_A) == 0ULL) goto illegal;
            if (!execute_atomic(ctx, insn, rd, f3, rs1, rs2, trap_cause, trap_tval)) {
                return STEP_TRAP;
            }
            break;
        }
        case 0x73: { /* SYSTEM */
            if (f3 == 0U) {
                if (insn == 0x00000073U) { /* ECALL */
                    if (ctx->privilege == RV_PRIV_U) {
                        *trap_cause = RV_CAUSE_ECALL_U;
                        *trap_tval = 0ULL;
                        return STEP_TRAP;
                    } else if (ctx->privilege == RV_PRIV_S) {
                        if (ctx->host_sbi_enabled != 0) {
                            ctx->pending_ecall_len = insn_len;
                            return STEP_SBI_ECALL;
                        }
                        *trap_cause = RV_CAUSE_ECALL_S;
                        *trap_tval = 0ULL;
                        return STEP_TRAP;
                    } else {
                        ctx->pending_ecall_len = insn_len;
                        return STEP_ECALL;
                    }
                } else if (insn == 0x00100073U) { /* EBREAK */
                    *trap_cause = RV_CAUSE_BREAKPOINT;
                    *trap_tval = ctx->pc;
                    return STEP_TRAP;
                } else if (insn == 0x10500073U) { /* WFI */
                    if (ctx->privilege == RV_PRIV_U ||
                        (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TW) != 0ULL)) {
                        goto illegal;
                    }
                    *out_next_pc = next_pc;
                    return STEP_WFI;
                } else if (!execute_privileged(ctx, insn, &next_pc)) {
                    goto illegal;
                }
            } else {
                if ((ext & AEROVM_EXT_ZICSR) == 0ULL) goto illegal;
                if (!execute_csr(ctx, insn, rd, f3, rs1, trap_cause, trap_tval)) {
                    return STEP_TRAP;
                }
            }
            break;
        }
        case 0x0B:
        case 0x2B:
        case 0x5B:
        case 0x7B: {
            uint32_t slot = (opcode == 0x0BU) ? 0U : (opcode == 0x2BU) ? 1U : (opcode == 0x5BU) ? 2U : 3U;
            aerovm_vm_core_t *cm = ctx->machine;
            if (cm == NULL || cm->custom_insn[slot] == NULL) goto illegal;
            if (!cm->custom_insn[slot](cm->public_handle, ctx->hart_id, insn,
                                       cm->custom_insn_user[slot], &next_pc)) {
                goto illegal;
            }
            ctx->regs[0] = 0ULL;
            break;
        }
        default:
            goto illegal;
    }

    *out_next_pc = next_pc;
    return STEP_OK;

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return STEP_TRAP;
}

#endif /* AEROVM_RV64_EXEC_H */

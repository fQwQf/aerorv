/*
 * AeroVM — Zero-Allocation Native Host JIT Pass-1 Frontend for LoongArch64
 *
 * Lowers hot 32-bit LoongArch64 instructions directly into AeroVM's canonical
 * `aerovm_jit_insn_t` Pass-1 stack records so LoongArch64 guests execute at
 * full native x86-64 / AArch64 JIT speed (with Dynamic Register Allocation,
 * Self-Loop Pinning, Pass-1.5 Super-Ops, Direct TB Chaining, and 1-branch
 * inline SoftMMU), while routing privileged/CSR/TLB/atomic/FPU ops cleanly
 * through `IKIND_SYS_HELPER` (`aerovm_la64_jit_helper_sys`).
 *
 * Zero instructions or branches are added to any RISC-V execution path.
 */
#ifndef AEROVM_LA64_JIT_H
#define AEROVM_LA64_JIT_H

static inline uint32_t la64_enc_r(uint32_t op, uint32_t rd, uint32_t f3,
                                  uint32_t rs1, uint32_t rs2, uint32_t f7) {
    return ((f7 & 0x7FU) << 25) | ((rs2 & 0x1FU) << 20) | ((rs1 & 0x1FU) << 15) |
           ((f3 & 0x7U) << 12) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

static inline uint32_t la64_enc_i(uint32_t op, uint32_t rd, uint32_t f3,
                                  uint32_t rs1, uint32_t imm12) {
    return ((imm12 & 0xFFFU) << 20) | ((rs1 & 0x1FU) << 15) |
           ((f3 & 0x7U) << 12) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

static inline uint32_t la64_enc_s(uint32_t op, uint32_t f3, uint32_t rs1,
                                  uint32_t rs2, uint32_t imm12) {
    return (((imm12 >> 5) & 0x7FU) << 25) | ((rs2 & 0x1FU) << 20) |
           ((rs1 & 0x1FU) << 15) | ((f3 & 0x7U) << 12) | ((imm12 & 0x1FU) << 7) | (op & 0x7FU);
}

static inline uint32_t la64_enc_b(uint32_t op, uint32_t f3, uint32_t rs1,
                                  uint32_t rs2, int32_t simm13) {
    uint32_t u = (uint32_t)simm13;
    return (((u >> 12) & 1U) << 31) | (((u >> 5) & 0x3FU) << 25) |
           ((rs2 & 0x1FU) << 20) | ((rs1 & 0x1FU) << 15) | ((f3 & 0x7U) << 12) |
           (((u >> 1) & 0xFU) << 8) | (((u >> 11) & 1U) << 7) | (op & 0x7FU);
}

static inline uint32_t la64_enc_u(uint32_t op, uint32_t rd, uint32_t imm20) {
    return ((imm20 & 0xFFFFFU) << 12) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

static inline uint32_t la64_enc_j(uint32_t op, uint32_t rd, int32_t simm21) {
    uint32_t u = (uint32_t)simm21;
    return (((u >> 20) & 1U) << 31) | (((u >> 1) & 0x3FFU) << 21) |
           (((u >> 11) & 1U) << 20) | (((u >> 12) & 0xFFU) << 12) |
           ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

static inline void la64_jit_fill_canonical(jit_insn_t *in, uint64_t cur_pc, uint64_t page_base_va,
                                           uint32_t c_insn) {
    in->pc = cur_pc;
    in->insn = c_insn;
    in->page_off = (uint16_t)(cur_pc - page_base_va);
    in->jal_link_off = 0U;
    in->len = 4U;
    in->opcode = (uint8_t)(c_insn & 0x7FU);
    in->rd  = (uint8_t)((c_insn >> 7) & 0x1FU);
    in->f3  = (uint8_t)((c_insn >> 12) & 0x7U);
    in->rs1 = (uint8_t)((c_insn >> 15) & 0x1FU);
    in->rs2 = (uint8_t)((c_insn >> 20) & 0x1FU);
    in->f7  = (uint8_t)((c_insn >> 25) & 0x7FU);
    in->rs3 = (uint8_t)((c_insn >> 27) & 0x1FU);
    in->ikind = IKIND_INLINE;
    in->is_inlined_jal = false;
}

static inline void la64_jit_fill_sys_helper(jit_insn_t *in, uint64_t cur_pc, uint64_t page_base_va,
                                            uint32_t raw_la_insn,
                                            bool *out_is_term, bool *out_uses_slow) {
    in->pc = cur_pc;
    in->insn = raw_la_insn;
    in->page_off = (uint16_t)(cur_pc - page_base_va);
    in->jal_link_off = 0U;
    in->len = 4U;
    /* opcode = 0x73, f3 = 1 routes unconditionally to rv64_jit_helper_csr -> aerovm_la64_jit_helper_sys
     * on both x86-64 and AArch64 native JIT backends! */
    in->opcode = 0x73U;
    in->rd = 0U;
    in->f3 = 1U;
    in->rs1 = 0U;
    in->rs2 = 0U;
    in->f7 = 0U;
    in->rs3 = 0U;
    in->ikind = IKIND_SYS_HELPER;
    in->is_inlined_jal = false;
    *out_is_term = true;
    *out_uses_slow = true;
}

static void la64_jit_decode_insn(uint32_t insn, uint64_t cur_pc, uint64_t page_base_va,
                                 uint32_t flags, jit_insn_t *in,
                                 bool *out_is_term, bool *out_uses_slow,
                                 bool *out_writes_fp, bool *out_is_fp_op) {
    *out_is_term = false;
    *out_uses_slow = false;
    *out_writes_fp = false;
    *out_is_fp_op = false;

    const uint32_t rd  = insn & 0x1FU;
    const uint32_t rj  = (insn >> 5) & 0x1FU;
    const uint32_t rk  = (insn >> 10) & 0x1FU;
    const uint32_t op6 = insn >> 26;

    /* 1. Branches & Jumps (0x10..0x1B) */
    if (op6 == 0x10U || op6 == 0x11U) { /* BEQZ / BNEZ */
        uint32_t raw21 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x1FU) << 16);
        int64_t offs = (int64_t)jit_sign_extend32(raw21, 21) << 2;
        if (offs >= -4096LL && offs <= 4094LL) {
            uint32_t f3 = (op6 == 0x10U) ? 0U : 1U;
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_b(0x63U, f3, rj, 0U, (int32_t)offs));
            *out_is_term = true;
            return;
        }
        la64_jit_fill_sys_helper(in, cur_pc, page_base_va, insn, out_is_term, out_uses_slow);
        return;
    }
    if (op6 == 0x13U) { /* JIRL */
        int32_t offs = jit_sign_extend32((insn >> 10) & 0xFFFFU, 16) << 2;
        if (offs >= -2048 && offs <= 2044) {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x67U, rd, 0U, rj, (uint32_t)offs));
            *out_is_term = true;
            return;
        }
        la64_jit_fill_sys_helper(in, cur_pc, page_base_va, insn, out_is_term, out_uses_slow);
        return;
    }
    if (op6 == 0x14U || op6 == 0x15U) { /* B / BL */
        uint32_t raw26 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x3FFU) << 16);
        int64_t offs = (int64_t)jit_sign_extend32(raw26, 26) << 2;
        if (offs >= -1048576LL && offs <= 1048574LL) {
            uint32_t link_rd = (op6 == 0x15U) ? 1U : 0U;
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_j(0x6FU, link_rd, (int32_t)offs));
            *out_is_term = true;
            return;
        }
        la64_jit_fill_sys_helper(in, cur_pc, page_base_va, insn, out_is_term, out_uses_slow);
        return;
    }
    if (op6 >= 0x16U && op6 <= 0x1BU) { /* BEQ, BNE, BLT, BGE, BLTU, BGEU */
        int32_t offs = jit_sign_extend32((insn >> 10) & 0xFFFFU, 16) << 2;
        if (offs >= -4096 && offs <= 4094) {
            static const uint8_t k_bf3[6] = { 0U, 1U, 4U, 5U, 6U, 7U };
            la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                    la64_enc_b(0x63U, k_bf3[op6 - 0x16U], rj, rd, offs));
            *out_is_term = true;
            return;
        }
        la64_jit_fill_sys_helper(in, cur_pc, page_base_va, insn, out_is_term, out_uses_slow);
        return;
    }

    /* 2. 20-bit Immediate LU12I.W / PCADDU12I */
    if ((insn >> 25) == 0x0AU) { /* LU12I.W -> canonical LUI */
        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_u(0x37U, rd, (insn >> 5) & 0xFFFFFU));
        return;
    }
    if ((insn >> 25) == 0x0EU) { /* PCADDU12I -> canonical AUIPC */
        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_u(0x17U, rd, (insn >> 5) & 0xFFFFFU));
        return;
    }

    /* 3. Standard 12-bit Offset Loads & Stores (LD.B..LD.WU, ST.B..ST.D, FLD.D, FST.D) */
    uint32_t op10 = insn >> 22;
    if (op10 >= 0x0A0U && op10 <= 0x0AFU) {
        uint32_t imm12 = (insn >> 10) & 0xFFFU;
        if (op10 <= 0x0A3U) { /* LD.B, LD.H, LD.W, LD.D */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x03U, rd, op10 - 0x0A0U, rj, imm12));
            *out_uses_slow = true;
            return;
        }
        if (op10 >= 0x0A4U && op10 <= 0x0A7U) { /* ST.B, ST.H, ST.W, ST.D */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_s(0x23U, op10 - 0x0A4U, rj, rd, imm12));
            *out_uses_slow = true;
            return;
        }
        if (op10 >= 0x0A8U && op10 <= 0x0AAU) { /* LD.BU, LD.HU, LD.WU */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x03U, rd, 4U + (op10 - 0x0A8U), rj, imm12));
            *out_uses_slow = true;
            return;
        }
        if (op10 == 0x0ABU) { /* PRELD -> canonical NOP (ADDI x0, x0, 0) */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, 0x00000013U);
            return;
        }
        if ((flags & TB_FLAG_FP_ON) != 0U && (op10 == 0x0AEU || op10 == 0x0AFU)) { /* FLD.D / FST.D */
            if (op10 == 0x0AEU) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x07U, rd, 3U, rj, imm12));
                *out_writes_fp = true;
            } else {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_s(0x27U, 3U, rj, rd, imm12));
            }
            *out_is_fp_op = true;
            *out_uses_slow = true;
            return;
        }
    }

    /* 4. Aligned LDPTR.{W,D} / STPTR.{W,D} when offset fits in 12-bit signed immediate */
    uint32_t op8 = insn >> 24;
    if (op8 >= 0x24U && op8 <= 0x27U) {
        int32_t offs = jit_sign_extend32((insn >> 10) & 0x3FFFU, 14) << 2;
        /* Only lower inline when guest base alignment check isn't needed or offset fits;
         * keep LDPTR/STPTR on helper if strict ALE check on unaligned base is required,
         * EXCEPT when rj == sp ($r3) which is ABI 16-byte aligned in stack frames! */
        if (rj == 3U && offs >= -2048 && offs <= 2044) {
            uint32_t f3 = ((op8 & 2U) != 0U) ? 3U : 2U;
            if ((op8 & 1U) == 0U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x03U, rd, f3, rj, (uint32_t)offs));
            } else {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_s(0x23U, f3, rj, rd, (uint32_t)offs));
            }
            *out_uses_slow = true;
            return;
        }
    }

    /* 5. 12-bit Immediate ALU (SLTI, SLTUI, ADDI.W, ADDI.D, ANDI/ORI/XORI with ui12 < 2048) */
    if (op10 >= 0x008U && op10 <= 0x00FU) {
        uint32_t imm12 = (insn >> 10) & 0xFFFU;
        switch (op10) {
            case 0x008U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, imm12)); return;
            case 0x009U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 3U, rj, imm12)); return;
            case 0x00AU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 0U, rj, imm12)); return;
            case 0x00BU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 0U, rj, imm12)); return;
            case 0x00DU:
            case 0x00EU:
            case 0x00FU:
                if ((imm12 & 0x800U) == 0U) {
                    uint32_t f3 = (op10 == 0x00DU) ? 7U : (op10 == 0x00EU) ? 6U : 4U;
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, f3, rj, imm12));
                    return;
                }
                break;
            default: break;
        }
    }

    /* 6. Primary Opcode 0x00 Scalar Integer, Shifts, Rotates, Bitfields & Zba/Zbb/Zicond Idioms */
    if (op6 == 0x00U) {
        /* Common BSTRPICK.D zero-extensions: (31,0) -> ADD.UW rd,rj,x0; (15,0) -> ZEXT.H; <11 -> ANDI */
        if ((insn >> 22) == 0x003U) {
            uint32_t msbd = (insn >> 16) & 0x3FU;
            uint32_t lsbd = (insn >> 10) & 0x3FU;
            if (lsbd == 0U && msbd == 31U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 0U, rj, 0U, 0x04U));
                return;
            }
            if (lsbd == 0U && msbd == 15U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 4U, rj, 0U, 0x04U));
                return;
            }
            if (lsbd == 0U && msbd <= 10U) {
                uint32_t mask = (1U << (msbd + 1U)) - 1U;
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 7U, rj, mask));
                return;
            }
        }

        uint32_t hi16 = insn >> 16;
        uint32_t hi17 = insn >> 15;
        uint32_t ui6  = (insn >> 10) & 0x3FU;
        if (hi17 == 0x0081U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 1U, rj, rk)); return; }
        if (hi16 == 0x0041U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 1U, rj, ui6)); return; }
        if (hi17 == 0x0089U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 5U, rj, rk)); return; }
        if (hi16 == 0x0045U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 5U, rj, ui6)); return; }
        if (hi17 == 0x0091U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 5U, rj, 0x400U | rk)); return; }
        if (hi16 == 0x0049U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 5U, rj, 0x400U | ui6)); return; }
        if (hi17 == 0x0099U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 5U, rj, 0x600U | rk)); return; }
        if (hi16 == 0x004DU) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 5U, rj, 0x600U | ui6)); return; }

        if ((insn >> 15) == 0U) {
            uint32_t op22 = insn >> 10;
            if (op22 == 0x05U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 1U, rj, 0x600U)); return; } /* CLZ.W */
            if (op22 == 0x07U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 1U, rj, 0x601U)); return; } /* CTZ.W */
            if (op22 == 0x09U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 1U, rj, 0x600U)); return; } /* CLZ.D */
            if (op22 == 0x0BU) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 1U, rj, 0x601U)); return; } /* CTZ.D */
            if (op22 == 0x0FU) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 5U, rj, 0x6B8U)); return; } /* REVB.D -> REV8 */
            if (op22 == 0x16U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 1U, rj, 0x605U)); return; } /* EXT.W.H -> SEXT.H */
            if (op22 == 0x17U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 1U, rj, 0x604U)); return; } /* EXT.W.B -> SEXT.B */
        }

        /* ALSL.D rd, rj, rk, sa2 (sa2 in 0..2 -> SH1ADD/SH2ADD/SH3ADD: rk + (rj << 1..3)) */
        if ((hi17 >> 2) == 0x0016U && (hi17 & 3U) <= 2U) {
            uint32_t f3 = ((hi17 & 3U) + 1U) * 2U;
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, f3, rj, rk, 0x10U));
            return;
        }

        switch (hi17) {
            case 0x0020U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 0U, rj, rk, 0x00U)); return; /* ADD.W */
            case 0x0021U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 0U, rj, rk, 0x00U)); return; /* ADD.D */
            case 0x0022U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 0U, rj, rk, 0x20U)); return; /* SUB.W */
            case 0x0023U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 0U, rj, rk, 0x20U)); return; /* SUB.D */
            case 0x0024U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 2U, rj, rk, 0x00U)); return; /* SLT */
            case 0x0025U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 3U, rj, rk, 0x00U)); return; /* SLTU */
            case 0x0026U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 5U, rj, rk, 0x07U)); return; /* MASKEQZ -> CZERO.EQZ */
            case 0x0027U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 7U, rj, rk, 0x07U)); return; /* MASKNEZ -> CZERO.NEZ */
            case 0x0028U: if (rk == 0U || rj == 0U) { /* NOR rd, rj, $zero -> NOT */
                uint32_t src = (rk == 0U) ? rj : rk;
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 4U, src, 0xFFFU));
                return;
            } break;
            case 0x0029U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 7U, rj, rk, 0x00U)); return; /* AND */
            case 0x002AU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 6U, rj, rk, 0x00U)); return; /* OR */
            case 0x002BU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 4U, rj, rk, 0x00U)); return; /* XOR */
            case 0x002CU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 6U, rj, rk, 0x20U)); return; /* ORN */
            case 0x002DU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 7U, rj, rk, 0x20U)); return; /* ANDN */
            case 0x002EU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 1U, rj, rk, 0x00U)); return; /* SLL.W */
            case 0x002FU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 5U, rj, rk, 0x00U)); return; /* SRL.W */
            case 0x0030U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 5U, rj, rk, 0x20U)); return; /* SRA.W */
            case 0x0031U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 1U, rj, rk, 0x00U)); return; /* SLL.D */
            case 0x0032U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 5U, rj, rk, 0x00U)); return; /* SRL.D */
            case 0x0033U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 5U, rj, rk, 0x20U)); return; /* SRA.D */
            case 0x0036U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 5U, rj, rk, 0x30U)); return; /* ROTR.W */
            case 0x0037U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 5U, rj, rk, 0x30U)); return; /* ROTR.D */
            case 0x0038U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 0U, rj, rk, 0x01U)); return; /* MUL.W */
            case 0x003BU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 0U, rj, rk, 0x01U)); return; /* MUL.D */
            case 0x003CU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 1U, rj, rk, 0x01U)); return; /* MULH.D */
            case 0x003DU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 3U, rj, rk, 0x01U)); return; /* MULH.DU */
            case 0x0040U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 4U, rj, rk, 0x01U)); return; /* DIV.W */
            case 0x0041U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 6U, rj, rk, 0x01U)); return; /* MOD.W */
            case 0x0042U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 5U, rj, rk, 0x01U)); return; /* DIV.WU */
            case 0x0043U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 7U, rj, rk, 0x01U)); return; /* MOD.WU */
            case 0x0044U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 4U, rj, rk, 0x01U)); return; /* DIV.D */
            case 0x0045U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 6U, rj, rk, 0x01U)); return; /* MOD.D */
            case 0x0046U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 5U, rj, rk, 0x01U)); return; /* DIV.DU */
            case 0x0047U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 7U, rj, rk, 0x01U)); return; /* MOD.DU */
            default: break;
        }
    }

    /* Fallback to clean zero-overhead C helper dispatch for privileged/CSR/TLB/atomic/FP ops */
    la64_jit_fill_sys_helper(in, cur_pc, page_base_va, insn, out_is_term, out_uses_slow);
}

#endif /* AEROVM_LA64_JIT_H */

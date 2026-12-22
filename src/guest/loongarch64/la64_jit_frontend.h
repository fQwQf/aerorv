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

static inline uint32_t la64_enc_r4(uint32_t op, uint32_t rd, uint32_t rm,
                                   uint32_t rs1, uint32_t rs2, uint32_t fmt, uint32_t rs3) {
    return ((rs3 & 0x1FU) << 27) | ((fmt & 0x3U) << 25) | ((rs2 & 0x1FU) << 20) |
           ((rs1 & 0x1FU) << 15) | ((rm & 0x7U) << 12) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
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

/* Map side-effect-free LoongArch64 CSRs to direct 64-bit field offsets inside `aerovm_la64_state_t`.
 * Returns -1 if CSR read has dynamic behavior (e.g., ESTAT/PGD/TVAL/TICLR/LLBCTL/TLBRERA/PERFCNTR).
 * Sets `*out_scratch_rw = true` iff 64-bit writes have zero masking/MMU/IRQ/TB-flag side effects. */
static inline int32_t la64_jit_csr_direct_off(uint32_t csr, bool *out_scratch_rw) {
    *out_scratch_rw = false;
    switch (csr) {
        case LA64_CSR_CRMD:      return (int32_t)offsetof(aerovm_la64_state_t, crmd);
        case LA64_CSR_PRMD:      return (int32_t)offsetof(aerovm_la64_state_t, prmd);
        case LA64_CSR_EUEN:      return (int32_t)offsetof(aerovm_la64_state_t, euen);
        case LA64_CSR_MISC:      *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, misc);
        case LA64_CSR_ECFG:      return (int32_t)offsetof(aerovm_la64_state_t, ecfg);
        case LA64_CSR_ERA:       *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, era);
        case LA64_CSR_BADV:      *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, badv);
        case LA64_CSR_BADI:      return (int32_t)offsetof(aerovm_la64_state_t, badi);
        case LA64_CSR_EENTRY:    return (int32_t)offsetof(aerovm_la64_state_t, eentry);
        case LA64_CSR_TLBIDX:    return (int32_t)offsetof(aerovm_la64_state_t, tlbidx);
        case LA64_CSR_TLBEHI:    return (int32_t)offsetof(aerovm_la64_state_t, tlbehi);
        case LA64_CSR_TLBELO0:   *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, tlbelo0);
        case LA64_CSR_TLBELO1:   *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, tlbelo1);
        case LA64_CSR_ASID:      return (int32_t)offsetof(aerovm_la64_state_t, asid);
        case LA64_CSR_PGDL:      return (int32_t)offsetof(aerovm_la64_state_t, pgdl);
        case LA64_CSR_PGDH:      return (int32_t)offsetof(aerovm_la64_state_t, pgdh);
        case LA64_CSR_PWCL:      return (int32_t)offsetof(aerovm_la64_state_t, pwcl);
        case LA64_CSR_PWCH:      return (int32_t)offsetof(aerovm_la64_state_t, pwch);
        case LA64_CSR_STLBPS:    return (int32_t)offsetof(aerovm_la64_state_t, stlbps);
        case LA64_CSR_RVACFG:    return (int32_t)offsetof(aerovm_la64_state_t, rvacfg);
        case LA64_CSR_PRCFG1:    return (int32_t)offsetof(aerovm_la64_state_t, prcfg1);
        case LA64_CSR_PRCFG2:    return (int32_t)offsetof(aerovm_la64_state_t, prcfg2);
        case LA64_CSR_PRCFG3:    return (int32_t)offsetof(aerovm_la64_state_t, prcfg3);
        case LA64_CSR_SAVE0: case LA64_CSR_SAVE1: case LA64_CSR_SAVE2: case LA64_CSR_SAVE3:
        case LA64_CSR_SAVE4: case LA64_CSR_SAVE5: case LA64_CSR_SAVE6: case LA64_CSR_SAVE7:
            *out_scratch_rw = true;
            return (int32_t)(offsetof(aerovm_la64_state_t, save) + (size_t)(csr - LA64_CSR_SAVE0) * sizeof(uint64_t));
        case LA64_CSR_TID:       *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, tid);
        case LA64_CSR_TCFG:      return (int32_t)offsetof(aerovm_la64_state_t, tcfg);
        case LA64_CSR_CNTC:      return (int32_t)offsetof(aerovm_la64_state_t, cntc);
        case LA64_CSR_IMPCTL1:   *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, impctl1);
        case LA64_CSR_IMPCTL2:   *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, impctl2);
        case LA64_CSR_TLBRENTRY: return (int32_t)offsetof(aerovm_la64_state_t, tlbrentry);
        case LA64_CSR_TLBRBADV:  *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, tlbrbadv);
        case LA64_CSR_TLBRSAVE:  *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, tlbrsave);
        case LA64_CSR_TLBRELO0:  *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, tlbrelo0);
        case LA64_CSR_TLBRELO1:  *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, tlbrelo1);
        case LA64_CSR_TLBREHI:   *out_scratch_rw = true; return (int32_t)offsetof(aerovm_la64_state_t, tlbrehi);
        case LA64_CSR_TLBRPRMD:  return (int32_t)offsetof(aerovm_la64_state_t, tlbrprmd);
        case LA64_CSR_DMW0: case LA64_CSR_DMW1: case LA64_CSR_DMW2: case LA64_CSR_DMW3:
            return (int32_t)(offsetof(aerovm_la64_state_t, dmw) + (size_t)(csr - LA64_CSR_DMW0) * sizeof(uint64_t));
        default:
            return -1;
    }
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

    /* 1. Branches & Jumps (0x10..0x1B: full architectural displacement range!) */
    if (op6 == 0x10U || op6 == 0x11U) { /* BEQZ / BNEZ (±4 MiB) */
        uint32_t raw21 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x1FU) << 16);
        int64_t offs = (int64_t)jit_sign_extend32(raw21, 21) << 2;
        uint32_t f3 = (op6 == 0x10U) ? 0U : 1U;
        if (offs >= -4096LL && offs <= 4094LL) {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_b(0x63U, f3, rj, 0U, (int32_t)offs));
        } else {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_b(0x63U, f3, rj, 0U, 0));
            in->insn = (uint32_t)(int32_t)offs;
            in->jal_link_off = 7U;
        }
        *out_is_term = true;
        return;
    }
#if !RV_JIT_A64
    if (op6 == 0x12U && (flags & TB_FLAG_FP_ON) != 0U) { /* BCEQZ / BCNEZ on $fcc[cj] (±4 MiB) */
        uint32_t sub = (insn >> 8) & 3U;
        if (sub <= 1U) {
            uint32_t cj = (insn >> 5) & 7U;
            uint32_t raw21 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x1FU) << 16);
            int64_t offs = (int64_t)jit_sign_extend32(raw21, 21) << 2;
            uint32_t f3 = (sub == 0U) ? 2U : 3U;
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_b(0x63U, f3, 0U, 0U, 0));
            in->rs3 = (uint8_t)cj;
            in->insn = (uint32_t)(int32_t)offs;
            in->jal_link_off = 7U;
            *out_is_term = true;
            *out_is_fp_op = true;
            return;
        }
    }
    if (op6 == 0x13U) { /* JIRL (±128 KiB) */
        int32_t offs = jit_sign_extend32((insn >> 10) & 0xFFFFU, 16) << 2;
        if (offs >= -2048 && offs <= 2044) {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x67U, rd, 0U, rj, (uint32_t)offs));
        } else {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x67U, rd, 0U, rj, 0U));
            in->insn = (uint32_t)offs;
            in->jal_link_off = 7U;
        }
        *out_is_term = true;
        return;
    }
#endif
    if (op6 == 0x14U || op6 == 0x15U) { /* B / BL (±128 MiB) */
        uint32_t raw26 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x3FFU) << 16);
        int64_t offs = (int64_t)jit_sign_extend32(raw26, 26) << 2;
        uint32_t link_rd = (op6 == 0x15U) ? 1U : 0U;
        if (offs >= -1048576LL && offs <= 1048574LL) {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_j(0x6FU, link_rd, (int32_t)offs));
        } else {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_j(0x6FU, link_rd, 0));
            in->insn = (uint32_t)(int32_t)offs;
            in->jal_link_off = 7U;
        }
        *out_is_term = true;
        return;
    }
    if (op6 >= 0x16U && op6 <= 0x1BU) { /* BEQ, BNE, BLT, BGE, BLTU, BGEU (±128 KiB) */
        int32_t offs = jit_sign_extend32((insn >> 10) & 0xFFFFU, 16) << 2;
        static const uint8_t k_bf3[6] = { 0U, 1U, 4U, 5U, 6U, 7U };
        if (offs >= -4096 && offs <= 4094) {
            la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                    la64_enc_b(0x63U, k_bf3[op6 - 0x16U], rj, rd, offs));
        } else {
            la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                    la64_enc_b(0x63U, k_bf3[op6 - 0x16U], rj, rd, 0));
            in->insn = (uint32_t)offs;
            in->jal_link_off = 7U;
        }
        *out_is_term = true;
        return;
    }

    /* 2. 16-bit / 20-bit Immediate ADDU16I.D / LU12I.W / LU32I.D / PCADDI / PCALAU12I / PCADDU12I */
    if (op6 == 0x04U) { /* ADDU16I.D rd, rj, si16 */
        uint32_t imm20 = ((insn >> 10) & 0xFFFFU) << 4;
        if (rj == 0U) {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_u(0x37U, rd, imm20));
        } else {
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_u(0x13U, rd, imm20));
            in->f3 = 2U;
            in->rs1 = (uint8_t)rj;
            in->jal_link_off = 9U;
        }
        return;
    }
    if ((insn >> 25) == 0x0AU) { /* LU12I.W -> canonical LUI */
        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_u(0x37U, rd, (insn >> 5) & 0xFFFFFU));
        return;
    }
    if ((insn >> 25) == 0x0BU) { /* LU32I.D -> inline upper-32 merge (jal_link_off = 3U) */
        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_u(0x13U, rd, (insn >> 5) & 0xFFFFFU));
        in->f3 = 2U;
        in->rs1 = (uint8_t)rd;
        in->jal_link_off = 3U;
        return;
    }
    if ((insn >> 25) == 0x0CU) { /* PCADDI -> VA-independent PC-relative disp22 (jal_link_off = 8U) */
        int32_t disp22 = jit_sign_extend32((insn >> 5) & 0xFFFFFU, 20) << 2;
        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_u(0x17U, rd, 0U));
        in->insn = (uint32_t)disp22;
        in->jal_link_off = 8U;
        return;
    }
    if ((insn >> 25) == 0x0DU) { /* PCALAU12I -> page-aligned VA-independent AUIPC (jal_link_off = 5U) */
        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_u(0x17U, rd, (insn >> 5) & 0xFFFFFU));
        in->jal_link_off = 5U;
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
        if ((flags & TB_FLAG_FP_ON) != 0U && op10 >= 0x0ACU && op10 <= 0x0AFU) { /* FLD.S, FST.S, FLD.D, FST.D */
            uint32_t f3 = (op10 <= 0x0ADU) ? 2U : 3U;
            if ((op10 & 1U) == 0U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x07U, rd, f3, rj, imm12));
                *out_writes_fp = true;
            } else {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_s(0x27U, f3, rj, rd, imm12));
            }
            *out_is_fp_op = true;
            *out_uses_slow = true;
            return;
        }
    }

    /* 4. Inline LL.{W,D} / SC.{W,D} (si14 == 0 -> shared 0x2FU LR/SC) & Aligned LDPTR/STPTR */
    uint32_t op8 = insn >> 24;
    if (op8 >= 0x20U && op8 <= 0x23U) {
        uint32_t u14 = (insn >> 10) & 0x3FFFU;
        if (u14 == 0U) {
            uint32_t f3 = ((op8 & 2U) != 0U) ? 3U : 2U;
            if ((op8 & 1U) == 0U) { /* LL.W / LL.D -> canonical LR.{W,D}.aqrl */
                la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                        la64_enc_r(0x2FU, rd, f3, rj, 0U, (0x02U << 2) | 3U));
            } else { /* SC.W / SC.D -> canonical SC.{W,D}.aqrl (rs2=rd; LA64 ^1 polarity via TB_FLAG_LA64) */
                la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                        la64_enc_r(0x2FU, rd, f3, rj, rd, (0x03U << 2) | 3U));
            }
            *out_uses_slow = true;
            return;
        }
    }
    if (op8 >= 0x24U && op8 <= 0x27U) {
        uint32_t u14 = (insn >> 10) & 0x3FFFU;
        int32_t offs = (int32_t)(int16_t)(uint16_t)(u14 << 2);
        uint32_t f3 = ((op8 & 2U) != 0U) ? 3U : 2U;
        if (offs >= -2048 && offs <= 2044) {
            if ((op8 & 1U) == 0U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x03U, rd, f3, rj, (uint32_t)offs));
            } else {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_s(0x23U, f3, rj, rd, (uint32_t)offs));
            }
        } else {
            uint32_t hi2 = (u14 >> 12) & 3U;
            if ((op8 & 1U) == 0U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x03U, rd, f3, rj, u14 & 0xFFFU));
            } else {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_s(0x23U, f3, rj, rd, u14 & 0xFFFU));
            }
            in->insn = (in->insn & ~0x7FU) | (0x41U | (hi2 << 4));
            in->jal_link_off = (uint16_t)(0x4000U | u14);
        }
        *out_uses_slow = true;
        return;
    }

    /* 5. 12-bit Immediate ALU (SLTI, SLTUI, ADDI.W, ADDI.D, and full 12-bit zero-ext ANDI/ORI/XORI) */
    if (op10 >= 0x008U && op10 <= 0x00FU) {
        uint32_t imm12 = (insn >> 10) & 0xFFFU;
        switch (op10) {
            case 0x008U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, imm12)); return;
            case 0x009U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 3U, rj, imm12)); return;
            case 0x00AU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 0U, rj, imm12)); return;
            case 0x00BU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 0U, rj, imm12)); return;
            case 0x00CU: /* LU52I.D -> inline bits[63:52] merge (jal_link_off = 4U) */
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, imm12));
                in->jal_link_off = 4U;
                return;
            case 0x00DU:
            case 0x00EU:
            case 0x00FU: {
                uint32_t f3 = (op10 == 0x00DU) ? 7U : (op10 == 0x00EU) ? 6U : 4U;
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, f3, rj, imm12));
                if ((imm12 & 0x800U) != 0U) {
                    in->jal_link_off = 1U; /* zero-extend imm12 [0x800..0xFFF] */
                }
                return;
            }
            default: break;
        }
    }

    /* 5a. Indexed Register+Register Loads/Stores (LDX.*, STX.*, FLDX.D, FSTX.D) & Barriers */
    if (op6 == 0x0EU) {
        uint32_t hi17_m = insn >> 15;
        if (hi17_m == 0x70E4U) { /* DBAR hint -> exact canonical FENCE pred, succ */
            uint32_t hint = insn & 0x7FFFU;
            uint32_t fence_ir = 0x0FF0000FU;
            if (hint == 0x700U) {
                fence_ir = 0x0220000FU; /* LLDBAR: speculative LL load guard (fence r, r) */
            } else if ((hint & 0xFFE0U) == 0U) {
                uint32_t pred = (((hint & 0x8U) == 0U) ? 2U : 0U) | (((hint & 0x4U) == 0U) ? 1U : 0U);
                uint32_t succ = (((hint & 0x2U) == 0U) ? 2U : 0U) | (((hint & 0x1U) == 0U) ? 1U : 0U);
                if (pred != 0U && succ != 0U) {
                    fence_ir = (pred << 24) | (succ << 20) | 0x0FU;
                }
            }
            la64_jit_fill_canonical(in, cur_pc, page_base_va, fence_ir);
            if (hint == 0U) in->jal_link_off = 0x800DU;
            return;
        }
        if (hi17_m == 0x70E5U) { /* IBAR -> canonical FENCE.I */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, 0x0000100FU);
            return;
        }
        if (hi17_m == 0x7058U) { /* PRELDX -> canonical NOP */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, 0x00000013U);
            return;
        }
        /* LA64 v1.10 LLACQ.{W,D} / SCREL.{W,D} (op22 = 0x0E15E0..0x0E15E3) -> inline 0x2FU LR/SC.aqrl */
        {
            uint32_t op22_m = insn >> 10;
            if (op22_m >= 0x0E15E0U && op22_m <= 0x0E15E3U) {
                uint32_t f3 = ((op22_m & 2U) != 0U) ? 3U : 2U;
                if ((op22_m & 1U) == 0U) {
                    la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                            la64_enc_r(0x2FU, rd, f3, rj, 0U, (0x02U << 2) | 3U));
                } else {
                    la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                            la64_enc_r(0x2FU, rd, f3, rj, rd, (0x03U << 2) | 3U));
                }
                *out_uses_slow = true;
                return;
            }
        }
        if ((hi17_m & 0x7U) == 0U) {
            uint32_t sub_m = (hi17_m >> 3);
            if (sub_m >= 0xE00U && sub_m <= 0xE03U) { /* LDX.B, LDX.H, LDX.W, LDX.D */
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x03U, rd, sub_m - 0xE00U, rj, rk));
                if (rk != 0U) { in->jal_link_off = 2U; in->rs3 = (uint8_t)rk; }
                *out_uses_slow = true;
                return;
            }
            if (sub_m >= 0xE04U && sub_m <= 0xE07U) { /* STX.B, STX.H, STX.W, STX.D */
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_s(0x23U, sub_m - 0xE04U, rj, rd, rk));
                if (rk != 0U) { in->jal_link_off = 2U; in->rs3 = (uint8_t)rk; }
                *out_uses_slow = true;
                return;
            }
            if (sub_m >= 0xE08U && sub_m <= 0xE0AU) { /* LDX.BU, LDX.HU, LDX.WU */
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x03U, rd, 4U + (sub_m - 0xE08U), rj, rk));
                if (rk != 0U) { in->jal_link_off = 2U; in->rs3 = (uint8_t)rk; }
                *out_uses_slow = true;
                return;
            }
            if ((flags & TB_FLAG_FP_ON) != 0U && sub_m >= 0xE0CU && sub_m <= 0xE0FU) { /* FLDX.S/D, FSTX.S/D */
                uint32_t f3 = ((sub_m & 1U) != 0U) ? 3U : 2U;
                if (sub_m <= 0xE0DU) {
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x07U, rd, f3, rj, rk));
                    *out_writes_fp = true;
                } else {
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_s(0x27U, f3, rj, rd, rk));
                }
                if (rk != 0U) { in->jal_link_off = 2U; in->rs3 = (uint8_t)rk; }
                *out_is_fp_op = true;
                *out_uses_slow = true;
                return;
            }
        }
#if defined(__x86_64__) || defined(_M_X64)
        /* Inline AMCAS[_DB].{W,D} (hi17 = 0x70B2, 0x70B3, 0x70B6, 0x70B7) -> shared 0x2FU f5=0x05 LOCK CMPXCHG */
        if ((hi17_m == 0x70B2U || hi17_m == 0x70B3U || hi17_m == 0x70B6U || hi17_m == 0x70B7U) &&
            !(rd != 0U && rd == rj)) {
            uint32_t f3 = ((hi17_m & 1U) != 0U) ? 3U : 2U;
            uint32_t f7 = (0x05U << 2) | ((hi17_m >= 0x70B6U) ? 3U : 0U);
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x2FU, rd, f3, rj, rk, f7));
            *out_uses_slow = true;
            return;
        }
#endif
        /* Inline AMSWAP..AMMIN_U[_DB].{W,D} (hi17 = 0x70C0..0x70E3) via shared 0x2FU RV64A backend */
        if (hi17_m >= 0x70C0U && hi17_m <= 0x70E3U && !(rd != 0U && (rd == rj || rd == rk))) {
            static const uint8_t k_amo_f5[9] = {
                0x01U, /* AMSWAP */
                0x00U, /* AMADD  */
                0x0CU, /* AMAND  */
                0x08U, /* AMOR   */
                0x04U, /* AMXOR  */
                0x14U, /* AMMAX  */
                0x10U, /* AMMIN  */
                0x1CU, /* AMMAX_U */
                0x18U  /* AMMIN_U */
            };
            uint32_t kind = hi17_m - 0x70C0U;
            bool is_db = (kind >= 18U);
            if (is_db) kind -= 18U;
            uint32_t f3 = ((kind & 1U) != 0U) ? 3U : 2U;
            uint32_t f7 = ((uint32_t)k_amo_f5[kind >> 1] << 2) | (is_db ? 3U : 0U);
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x2FU, rd, f3, rj, rk, f7));
            *out_uses_slow = true;
            return;
        }
    }

    /* 5b. Inline PLV0 Side-Effect-Free CSRRD, Scratch CSRWR/CSRXCHG (SAVE0..7/TID/ERA/BADV) & CACOP */
    if (op6 == 0x01U) {
        const bool is_plv0 = ((flags & (3U << 5)) == 0U);
        if (op10 == 0x018U && (is_plv0 || ((rd >> 3) & 3U) == 2U)) { /* CACOP -> NOP */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, 0x00000013U);
            return;
        }
#if !RV_JIT_A64
        if (is_plv0 && insn == 0x06483800U) { /* PLV0 ERTN -> inline non-TLBR exception return! */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, 0x10200073U);
            in->insn = insn;
            in->jal_link_off = 0x8002U;
            *out_is_term = true;
            return;
        }
#endif
        if (is_plv0 && op8 == 0x04U) {
            uint32_t csr = (insn >> 10) & 0x3FFFU;
            if (csr == LA64_CSR_CPUID && rj == 0U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 2U, 0U, RV_CSR_MHARTID));
                return;
            }
#if !RV_JIT_A64
            if (csr == LA64_CSR_ESTAT && rj == 0U && (flags & TB_FLAG_CLINT_TICK) == 0U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 2U, 0U, 0U));
                in->jal_link_off = 0x8000U;
                return;
            }
#endif
#if !RV_JIT_A64
            if (csr == LA64_CSR_TICLR && rj >= 1U) {
                if (rj == 1U) {
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 1U, rd, 0U));
                    in->jal_link_off = 0x8006U;
                } else {
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x73U, rd, 3U, rj, rd, 0U));
                    in->jal_link_off = 0x8007U;
                }
                return;
            }
#endif
            if (csr == 0x300U || csr == 0x301U || csr == 0x380U || csr == 0x381U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 0U, 0U, 0U));
                return;
            }
            bool scratch_rw = false;
            int32_t off = la64_jit_csr_direct_off(csr, &scratch_rw);
            if (off >= 0 && off <= 4096) {
                if (rj == 0U) { /* CSRRD rd, csr (non-TB-terminating 1-insn load!) */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 2U, 0U, 0U));
                    in->jal_link_off = (uint16_t)(1U + (uint32_t)off);
                    return;
                }
                if (scratch_rw && rj == 1U) { /* CSRWR rd, scratch_csr */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 1U, rd, 0U));
                    in->jal_link_off = (uint16_t)(1U + (uint32_t)off);
                    return;
                }
                if (scratch_rw && rj >= 2U) { /* CSRXCHG rd, rj, scratch_csr */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x73U, rd, 3U, rj, rd, 0U));
                    in->jal_link_off = (uint16_t)(1U + (uint32_t)off);
                    return;
                }
                if (csr == LA64_CSR_CRMD && rj >= 2U) { /* PLV0 CSRXCHG CRMD (local_irq_save/restore) */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x73U, rd, 5U, rj, rd, 0U));
                    in->jal_link_off = (uint16_t)(1U + (uint32_t)off);
                    *out_uses_slow = true;
                    return;
                }
                if (csr == LA64_CSR_PRMD) { /* PLV0 CSRWR/CSRXCHG PRMD (& 0xFULL) */
                    if (rj == 1U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 6U, rd, 0U));
                    } else {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x73U, rd, 7U, rj, rd, 0U));
                    }
                    in->jal_link_off = (uint16_t)(1U + (uint32_t)off);
                    return;
                }
            }
        }
    }

#if !RV_JIT_A64
    /* 5c. Single & Double-Precision Floating-Point FMA & FCMP.cond.{S,D} */
    if (op6 == 0x03U && (flags & TB_FLAG_FP_ON) != 0U &&
        ((insn >> 20) == 0x0C1U || (insn >> 20) == 0x0C2U) && ((insn >> 3) & 3U) == 0U) {
        bool is_s = ((insn >> 20) == 0x0C1U);
        uint32_t ccode = ((insn >> 15) & 0x1FU) >> 1;
        if (ccode <= 8U || ccode == 0xAU || ccode == 0xCU) {
            uint32_t cd = insn & 7U;
            la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                    la64_enc_r(0x53U, cd, is_s ? 1U : 0U, rj, rk, is_s ? 0x54U : 0x52U));
            in->rs3 = (uint8_t)ccode;
            *out_is_fp_op = true;
            return;
        }
    }
#endif
    if (op6 == 0x02U && (flags & TB_FLAG_FP_ON) != 0U) {
        uint32_t sub = (insn >> 20) & 0xFU;
        bool is_d = (sub == 2U || sub == 6U || sub == 0xAU || sub == 0xEU);
        bool is_s = (sub == 1U || sub == 5U || sub == 9U   || sub == 0xDU);
        if (is_d || is_s) {
            uint32_t fa = (insn >> 15) & 0x1FU;
            uint32_t kind = sub >> 2;
            uint32_t fma_op = (kind == 0U) ? 0x43U :
                              (kind == 1U) ? 0x47U :
                              (kind == 2U) ? 0x4FU : 0x4BU;
            la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                    la64_enc_r4(fma_op, rd, 7U, rj, rk, is_d ? 1U : 0U, fa));
            *out_writes_fp = true;
            *out_is_fp_op = true;
            return;
        }
    }

    /* 6. Primary Opcode 0x00 Scalar Integer, Shifts, Rotates, Bitfields, Zba/Zbb/Zicond, RDTIME & FP32/FP64 */
    if (op6 == 0x00U) {
        /* Single & Double-Precision FP 2R/3R Arithmetic, Conversions, Sign-Injection & GPR<->FPR Moves */
        if (op8 == 0x01U && (flags & TB_FLAG_FP_ON) != 0U) {
            uint32_t hi17_fp = insn >> 15;
            switch (hi17_fp) {
                case 0x0201U: /* FADD.S */
                case 0x0205U: /* FSUB.S */
                case 0x0209U: /* FMUL.S */
                case 0x020DU: { /* FDIV.S */
                    uint32_t f7 = (hi17_fp == 0x0201U) ? 0x00U :
                                  (hi17_fp == 0x0205U) ? 0x04U :
                                  (hi17_fp == 0x0209U) ? 0x08U : 0x0CU;
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 7U, rj, rk, f7));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                }
                case 0x0202U: /* FADD.D */
                case 0x0206U: /* FSUB.D */
                case 0x020AU: /* FMUL.D */
                case 0x020EU: { /* FDIV.D */
                    uint32_t f7 = (hi17_fp == 0x0202U) ? 0x01U :
                                  (hi17_fp == 0x0206U) ? 0x05U :
                                  (hi17_fp == 0x020AU) ? 0x09U : 0x0DU;
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 7U, rj, rk, f7));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                }
                case 0x0225U: /* FCOPYSIGN.S -> FSGNJ.S */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 0U, rj, rk, 0x10U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x0226U: /* FCOPYSIGN.D -> FSGNJ.D */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 0U, rj, rk, 0x11U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                default: break;
            }
            uint32_t op22_fp = insn >> 10;
            switch (op22_fp) {
                case 0x04501U: /* FABS.S -> FSGNJX.S */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 2U, rj, rj, 0x10U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x04502U: /* FABS.D -> FSGNJX.D */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 2U, rj, rj, 0x11U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x04505U: /* FNEG.S -> FSGNJN.S */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 1U, rj, rj, 0x10U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x04506U: /* FNEG.D -> FSGNJN.D */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 1U, rj, rj, 0x11U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x04511U: /* FSQRT.S */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 7U, rj, 0U, 0x2CU));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x04512U: /* FSQRT.D */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 7U, rj, 0U, 0x2DU));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
#if !RV_JIT_A64
                case 0x04515U: /* FRECIP.S */
                case 0x0451DU: /* FRECIPE.S */
                case 0x04516U: /* FRECIP.D */
                case 0x0451EU: /* FRECIPE.D */
                case 0x04519U: /* FRSQRT.S */
                case 0x04521U: /* FRSQRTE.S */
                case 0x0451AU: /* FRSQRT.D */
                case 0x04522U: { /* FRSQRTE.D */
                    uint32_t sub = (op22_fp == 0x04515U || op22_fp == 0x0451DU) ? 8U :
                                   (op22_fp == 0x04516U || op22_fp == 0x0451EU) ? 9U :
                                   (op22_fp == 0x04519U || op22_fp == 0x04521U) ? 10U : 11U;
                    la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                            la64_enc_r4(0x53U, rd, 0U, rj, 0U, 3U, sub));
                    in->f7 = 0x56U;
                    in->rs3 = (uint8_t)sub;
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                }
#endif
                case 0x04525U: /* FMOV.S -> FSGNJ.S */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 0U, rj, rj, 0x10U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x04526U: /* FMOV.D -> FSGNJ.D */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 0U, rj, rj, 0x11U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x04529U: /* MOVGR2FR.W -> FMV.W.X (zero-ext under TB_FLAG_LA64) */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 0U, rj, 0U, 0x78U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x0452AU: /* MOVGR2FR.D -> FMV.D.X */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 0U, rj, 0U, 0x79U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x0452DU: /* MOVFR2GR.S -> FMV.X.W */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 0U, rj, 0U, 0x70U));
                    *out_is_fp_op = true; return;
                case 0x0452EU: /* MOVFR2GR.D -> FMV.X.D */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 0U, rj, 0U, 0x71U));
                    *out_is_fp_op = true; return;
#if !RV_JIT_A64
                case 0x04532U: /* MOVFCSR2GR rd, fcsr[rj&3] */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 2U, 0U, 0U));
                    in->rs3 = (uint8_t)(rj & 3U);
                    in->jal_link_off = 0x8005U;
                    *out_is_fp_op = true; return;
                case 0x04536U: /* MOVGR2CF fcc[rd&7], rj */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, 0U, 1U, rj, 0U));
                    in->rs3 = (uint8_t)(rd & 7U);
                    in->jal_link_off = 0x8004U;
                    *out_is_fp_op = true; return;
                case 0x04537U: /* MOVCF2GR rd, fcc[rj&7] */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 2U, 0U, 0U));
                    in->rs3 = (uint8_t)(rj & 7U);
                    in->jal_link_off = 0x8003U;
                    *out_is_fp_op = true; return;
#endif
                case 0x04646U: /* FCVT.S.D */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 7U, rj, 1U, 0x20U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                case 0x04649U: /* FCVT.D.S */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x53U, rd, 7U, rj, 0U, 0x21U));
                    *out_writes_fp = true; *out_is_fp_op = true; return;
#if !RV_JIT_A64
                case 0x04748U: /* FFINT.D.W */
                case 0x0474AU: /* FFINT.D.L */
                case 0x046A2U: /* FTINTRZ.W.D */
                case 0x046AAU: /* FTINTRZ.L.D */
                case 0x04744U: /* FFINT.S.W */
                case 0x04746U: /* FFINT.S.L */
                case 0x046A1U: /* FTINTRZ.W.S */
                case 0x046A9U: /* FTINTRZ.L.S */
                case 0x04681U: case 0x04682U: case 0x04689U: case 0x0468AU: /* FTINTRM.{W,L}.{S,D} */
                case 0x04691U: case 0x04692U: case 0x04699U: case 0x0469AU: /* FTINTRP.{W,L}.{S,D} */
                case 0x046B1U: case 0x046B2U: case 0x046B9U: case 0x046BAU: /* FTINTRNE.{W,L}.{S,D} */
                case 0x046C1U: case 0x046C2U: case 0x046C9U: case 0x046CAU: /* FTINT.{W,L}.{S,D} */
                case 0x04791U: case 0x04792U: /* FRINT.{S,D} */
                case 0x04509U: case 0x0450AU: { /* FLOGB.{S,D} */
                    uint32_t sub;
                    if (op22_fp == 0x04748U)      sub = 0U;
                    else if (op22_fp == 0x0474AU) sub = 1U;
                    else if (op22_fp == 0x046A2U) sub = 2U;
                    else if (op22_fp == 0x046AAU) sub = 3U;
                    else if (op22_fp == 0x04744U) sub = 4U;
                    else if (op22_fp == 0x04746U) sub = 5U;
                    else if (op22_fp == 0x046A1U) sub = 6U;
                    else if (op22_fp == 0x046A9U) sub = 7U;
                    else if (op22_fp == 0x04791U) sub = 28U;
                    else if (op22_fp == 0x04792U) sub = 29U;
                    else if (op22_fp == 0x04509U) sub = 30U;
                    else if (op22_fp == 0x0450AU) sub = 31U;
                    else {
                        uint32_t grp = (op22_fp >> 4) & 0xFU; /* 8=RM, 9=RP, B=RNE, C=FCSR */
                        uint32_t gidx = (grp == 0x8U) ? 0U : (grp == 0x9U) ? 1U : (grp == 0xBU) ? 2U : 3U;
                        uint32_t lbit = ((op22_fp & 0x8U) != 0U) ? 2U : 0U;
                        uint32_t dbit = ((op22_fp & 0x3U) == 2U) ? 1U : 0U;
                        sub = 12U + (gidx << 2) + lbit + dbit;
                    }
                    la64_jit_fill_canonical(in, cur_pc, page_base_va,
                                            la64_enc_r4(0x53U, rd, 0U, rj, 0U, 3U, sub));
                    in->f7 = 0x56U;
                    in->rs3 = (uint8_t)sub;
                    *out_writes_fp = true; *out_is_fp_op = true; return;
                }
#endif
                default: break;
            }
        }
        /* General 64-bit & 32-bit Bitfield Pick / Insert (BSTRPICK.D/W, BSTRINS.D/W) */
        if ((insn >> 22) == 0x003U || (insn >> 22) == 0x002U) {
            uint32_t msbd = (insn >> 16) & 0x3FU;
            uint32_t lsbd = (insn >> 10) & 0x3FU;
            if (msbd >= lsbd) {
                if ((insn >> 22) == 0x003U) { /* BSTRPICK.D */
                    if (lsbd == 0U && msbd == 63U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 0U, rj, 0U));
                    } else if (lsbd == 0U && msbd == 31U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 0U, rj, 0U, 0x04U));
                    } else if (lsbd == 0U && msbd == 15U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 4U, rj, 0U, 0x04U));
                    } else if (lsbd == 0U && msbd <= 10U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 7U, rj, (1U << (msbd + 1U)) - 1U));
                    } else {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, (msbd << 6) | lsbd));
                        in->jal_link_off = 6U;
                    }
                } else { /* BSTRINS.D (reads both rd and rj, writes rd) */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 0U, rd, rj, 0x03U));
                    in->jal_link_off = (uint16_t)((msbd << 6) | lsbd);
                }
                return;
            }
        }
        if ((insn >> 21) == 0x003U) { /* BSTRINS.W / BSTRPICK.W */
            uint32_t msbw = (insn >> 16) & 0x1FU;
            uint32_t lsbw = (insn >> 10) & 0x1FU;
            if (msbw >= lsbw) {
                if (((insn >> 15) & 1U) != 0U) { /* BSTRPICK.W */
                    if (lsbw == 0U && msbw == 31U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x1BU, rd, 0U, rj, 0U));
                    } else if (lsbw == 0U && msbw == 15U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 4U, rj, 0U, 0x04U));
                    } else if (lsbw == 0U && msbw <= 10U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 7U, rj, (1U << (msbw + 1U)) - 1U));
                    } else {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, (msbw << 6) | lsbw));
                        in->jal_link_off = 6U;
                    }
                } else { /* BSTRINS.W (reads low32 of rd & rj, sign-extends 32->64) */
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 0U, rd, rj, 0x03U));
                    in->jal_link_off = (uint16_t)((msbw << 5) | lsbw);
                }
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
            if (op22 == 0x0CU) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 4U, rj, 0U, 0x02U)); return; } /* REVB.2H */
            if (op22 == 0x0DU) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, 0U)); in->jal_link_off = 10U; return; } /* REVB.4H */
            if (op22 == 0x0EU) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, 1U)); in->jal_link_off = 10U; return; } /* REVB.2W */
            if (op22 == 0x0FU) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 5U, rj, 0x6B8U)); return; } /* REVB.D -> REV8 */
            if (op22 == 0x10U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, 2U)); in->jal_link_off = 10U; return; } /* REVH.2W */
            if (op22 == 0x11U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, 3U)); in->jal_link_off = 10U; return; } /* REVH.D */
            if (op22 == 0x16U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 1U, rj, 0x605U)); return; } /* EXT.W.H -> SEXT.H */
            if (op22 == 0x17U) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 1U, rj, 0x604U)); return; } /* EXT.W.B -> SEXT.B */
            if (op22 == 0x1BU) { la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 2U, rj, 0U)); in->jal_link_off = 11U; return; } /* CPUCFG rd, rj */
            if (op22 == 0x1AU && (flags & TB_FLAG_TIME_OK) != 0U) { /* RDTIME.D rd, rj -> shared inline RV_CSR_TIME + optional TID */
                if (rd == 0U) {
                    if (rj == 0U) {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, 0x00000013U);
                    } else {
                        la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rj, 2U, 0U, 0U));
                        in->jal_link_off = (uint16_t)(1U + (uint32_t)offsetof(aerovm_la64_state_t, tid));
                    }
                } else if (rj != 0U && rj != rd) {
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 4U, rj, RV_CSR_TIME));
                } else {
                    la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x73U, rd, 2U, 0U, RV_CSR_TIME));
                }
                return;
            }
        }

        /* ALSL.W & ALSL.WU (32-bit scaled array indexing: ((uint32_t)rj << (sa2+1)) + (uint32_t)rk) */
        if ((hi17 >> 2) == 0x0002U) { /* ALSL.W (sign-extended 32->64) */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, hi17 & 3U, rj, rk, 0x02U));
            return;
        }
        if ((hi17 >> 2) == 0x0003U) { /* ALSL.WU (zero-extended 32->64) */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 4U + (hi17 & 3U), rj, rk, 0x02U));
            return;
        }
        /* BYTEPICK.D rd, rj, rk, sa3 */
        if ((hi17 >> 3) == 0x0003U) {
            uint32_t sa3 = hi17 & 7U;
            if (sa3 == 0U) {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_i(0x13U, rd, 0U, rj, 0U));
            } else {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 1U, rj, rk, 0x03U));
                in->jal_link_off = (uint16_t)(sa3 * 8U);
            }
            return;
        }
        /* ALSL.D rd, rj, rk, sa2 (sa2 in 0..2 -> SH1ADD..SH3ADD; sa2 == 3 -> (rj << 4) + rk) */
        if ((hi17 >> 2) == 0x0016U) {
            if ((hi17 & 3U) <= 2U) {
                uint32_t f3 = ((hi17 & 3U) + 1U) * 2U;
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, f3, rj, rk, 0x10U));
            } else {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 2U, rj, rk, 0x02U));
            }
            return;
        }

        if (hi17 == 0x0056U) { /* SYSCALL code -> inline PLV0 exception entry! */
            la64_jit_fill_canonical(in, cur_pc, page_base_va, 0x00000073U);
            in->insn = insn;
            in->jal_link_off = 0x8001U;
            *out_is_term = true;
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
            } else {
                la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 3U, rj, rk, 0x02U));
            } return;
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
            case 0x0039U: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 5U, rj, rk, 0x02U)); return; /* MULH.W */
            case 0x003AU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x3BU, rd, 6U, rj, rk, 0x02U)); return; /* MULH.WU */
            case 0x003BU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 0U, rj, rk, 0x01U)); return; /* MUL.D */
            case 0x003CU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 1U, rj, rk, 0x01U)); return; /* MULH.D */
            case 0x003DU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 3U, rj, rk, 0x01U)); return; /* MULH.DU */
            case 0x003EU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 0U, rj, rk, 0x02U)); return; /* MULW.D.W */
            case 0x003FU: la64_jit_fill_canonical(in, cur_pc, page_base_va, la64_enc_r(0x33U, rd, 1U, rj, rk, 0x02U)); return; /* MULW.D.WU */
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

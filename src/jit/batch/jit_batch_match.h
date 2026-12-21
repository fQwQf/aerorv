/*
 * AeroVM Architecture-Neutral Guest Batch-Loop & Crypto Pattern Matchers
 *
 * Shared by both x86_64 and AArch64 JIT backends. Recognizes idiomatic RV64GC
 * memset/memcpy loops, strlen/memchr byte-scan loops, and SHA-256 inner loops.
 */
#ifndef AEROVM_JIT_BATCH_MATCH_H
#define AEROVM_JIT_BATCH_MATCH_H

#include "jit_batch.h"

static bool jit_resolve_fetch_page(aerovm_cpu_t *ctx, uint64_t va, uint32_t flags,
                                   uint64_t *out_pa, const uint8_t **out_host_page,
                                   uint32_t *out_ram_page_4k, uint32_t *out_limit_4k,
                                   bool *out_is_zero_page,
                                   uint64_t *out_trap_cause, uint64_t *out_trap_tval);

static bool jit_fetch_insn_at(aerovm_cpu_t *ctx, uint64_t pc, uint32_t flags,
                              uint32_t *out_insn, uint8_t *out_len) {
    uint64_t pa = 0ULL, tc = 0ULL, tv = 0ULL;
    const uint8_t *hp = NULL;
    uint32_t p4k = 0U, lim = 0U;
    bool zero = false;
    if (!jit_resolve_fetch_page(ctx, pc, flags, &pa, &hp, &p4k, &lim, &zero, &tc, &tv)) {
        return false;
    }
    uint32_t off = (uint32_t)(pc & 0xFFFULL);
    if (off + 2U > lim) return false;
    uint16_t low = 0U;
    if (!zero) {
        if (hp == NULL) return false;
        memcpy(&low, hp + off, 2U);
    }
    if ((low & 3U) != 3U) {
        uint32_t insn = 0U;
        if (!rv64_expand_compressed(low, &insn)) return false;
        *out_insn = insn;
        *out_len = 2U;
        return true;
    }
    uint16_t high = 0U;
    if (off + 4U <= lim) {
        if (!zero) memcpy(&high, hp + off + 2U, 2U);
    } else if (off == 0xFFEU && lim == 0x1000U) {
        uint64_t pa2 = 0ULL, tc2 = 0ULL, tv2 = 0ULL;
        const uint8_t *hp2 = NULL;
        uint32_t p4k2 = 0U, lim2 = 0U;
        bool zero2 = false;
        if (!jit_resolve_fetch_page(ctx, (pc & ~0xFFFULL) + 0x1000ULL, flags,
                                    &pa2, &hp2, &p4k2, &lim2, &zero2, &tc2, &tv2) || lim2 < 2U) {
            return false;
        }
        if (!zero2) {
            if (hp2 == NULL) return false;
            memcpy(&high, hp2, 2U);
        }
    } else {
        return false;
    }
    *out_insn = (uint32_t)low | ((uint32_t)high << 16);
    *out_len = 4U;
    return true;
}

static bool jit_match_mem_loop(const jit_insn_t *insns, unsigned count, bool loop, jit_mem_loop_t *out) {
    if (!loop || out == NULL || count < 3U) return false;
    for (unsigned i = 0U; i < count; ++i) {
        if (insns[i].ikind != IKIND_INLINE || insns[i].jal_link_off != 0U) return false;
    }
    uint64_t start_pc = insns[0].pc;
    const jit_insn_t *last = &insns[count - 1U];
    if (last->opcode != 0x63U) return false;
    if ((uint64_t)(last->pc + (uint64_t)jit_imm_b(last->insn)) != start_pc) return false;

    /* 1. Down-counted memset (4-insn) & memcpy (6-insn):
     *    Accepts `bne creg, x0`, `bne x0, creg`, `blt x0, creg` (LA64 __memset/__memcpy), and `bltu x0, creg`. */
    uint32_t creg = 0U;
    if (last->f3 == 1U) {
        if (last->rs1 != 0U && last->rs2 == 0U) creg = last->rs1;
        else if (last->rs2 != 0U && last->rs1 == 0U) creg = last->rs2;
    } else if ((last->f3 == 4U || last->f3 == 6U) && last->rs1 == 0U && last->rs2 != 0U) {
        creg = last->rs2;
    }
    if (creg != 0U) {
        if (count == 4U) {
            /* sb/sh/sw/sd val,0(ptr); addi ptr,ptr,width; addi count,count,-1; bne/blt(x0,count) */
            const jit_insn_t *st = &insns[0];
            if (st->opcode != 0x23U || st->f3 > 3U) return false;
            if ((st->insn & 0xFE000F80U) != 0U) return false;
            uint32_t ptr = st->rs1, val = st->rs2;
            if (ptr == 0U || ptr == creg || val == ptr || val == creg) return false;
            uint32_t step = 1U << st->f3;
            const jit_insn_t *a1 = &insns[1], *a2 = &insns[2];
            if (a1->opcode != 0x13U || a1->f3 != 0U || a1->rd != ptr || a1->rs1 != ptr ||
                jit_imm_i(a1->insn) != (int32_t)step) return false;
            if (a2->opcode != 0x13U || a2->f3 != 0U || a2->rd != creg || a2->rs1 != creg ||
                jit_imm_i(a2->insn) != -1) return false;
            *out = (jit_mem_loop_t){ .kind = 1U, .shift = st->f3, .dst_reg = (uint8_t)ptr,
                                     .val_reg = (uint8_t)val, .count_reg = (uint8_t)creg,
                                     .exit_pc = last->pc + last->len };
            return true;
        }
        if (count == 6U) {
            /* lb/lh/lw/ld/lbu/lhu/lwu tmp,0(src); sb/sh/sw/sd tmp,0(dst);
             * addi {src,dst} (either order); addi count,count,-1; bne/blt(x0,count) */
            const jit_insn_t *ld = &insns[0], *st = &insns[1];
            if (ld->opcode != 0x03U || (ld->insn & 0xFFF00000U) != 0U || ld->f3 > 6U) return false;
            uint8_t shift = (ld->f3 <= 3U) ? ld->f3 : (uint8_t)(ld->f3 - 4U);
            uint8_t kind = (ld->f3 <= 2U) ? 3U : 2U; /* kind=3 preserves sign-extended last_val */
            if (st->opcode != 0x23U || st->f3 != shift || (st->insn & 0xFE000F80U) != 0U) return false;
            uint32_t tmp = ld->rd, src = ld->rs1, dst = st->rs1;
            if (tmp == 0U || src == 0U || dst == 0U ||
                tmp == src || tmp == dst || tmp == creg ||
                src == dst || src == creg || dst == creg) return false;
            if (st->rs2 != tmp) return false;
            uint32_t step = 1U << shift;
            const jit_insn_t *a1 = &insns[2], *a2 = &insns[3], *a3 = &insns[4];
            if (a1->opcode != 0x13U || a1->f3 != 0U || a1->rd != a1->rs1 || jit_imm_i(a1->insn) != (int32_t)step) return false;
            if (a2->opcode != 0x13U || a2->f3 != 0U || a2->rd != a2->rs1 || jit_imm_i(a2->insn) != (int32_t)step) return false;
            if (!((a1->rd == src && a2->rd == dst) || (a1->rd == dst && a2->rd == src))) return false;
            if (a3->opcode != 0x13U || a3->f3 != 0U || a3->rd != creg || a3->rs1 != creg ||
                jit_imm_i(a3->insn) != -1) return false;
            *out = (jit_mem_loop_t){ .kind = kind, .shift = shift, .dst_reg = (uint8_t)dst,
                                     .src_reg = (uint8_t)src, .val_reg = (uint8_t)tmp,
                                     .count_reg = (uint8_t)creg, .exit_pc = last->pc + last->len };
            return true;
        }
        return false;
    }

    /* 2. Pointer-limit single & unrolled contiguous store loops (`clear_page`, `__memset_fast`, pointer-end memset):
     *    `N` stores (`N in {1,2,4,8,16}`) of identical `val_reg` & width `w = 1<<f3` covering `[0..stride)`
     *    plus 1 `addi ptr, ptr, stride` (`stride <= 128`) and terminal `bne ptr, end` / `bltu ptr, end`. */
    if (count >= 3U && count <= 18U && (last->f3 == 1U || last->f3 == 6U) &&
        last->rs1 != 0U && last->rs2 != 0U && last->rs1 != last->rs2) {
        int addi_idx = -1;
        uint32_t ptr = 0U, val = 0U, st_f3 = 0U;
        bool have_st = false;
        int32_t stride = 0;
        for (unsigned i = 0U; i + 1U < count; ++i) {
            const jit_insn_t *in = &insns[i];
            if (in->opcode == 0x13U && in->f3 == 0U && in->rd != 0U && in->rd == in->rs1) {
                if (addi_idx >= 0) return false;
                addi_idx = (int)i;
                stride = jit_imm_i(in->insn);
            } else if (in->opcode == 0x23U && in->f3 <= 3U) {
                if (!have_st) {
                    ptr = in->rs1;
                    val = in->rs2;
                    st_f3 = in->f3;
                    have_st = true;
                } else if (in->rs1 != ptr || in->rs2 != val || in->f3 != st_f3) {
                    return false;
                }
            } else {
                return false;
            }
        }
        if (!have_st || addi_idx < 0 || ptr == 0U || insns[addi_idx].rd != ptr) return false;
        if (stride <= 0 || stride > 128 || (stride & (stride - 1)) != 0) return false;
        uint32_t end_reg = 0U;
        if (last->f3 == 1U) {
            end_reg = (last->rs1 == ptr) ? last->rs2 : (last->rs2 == ptr) ? last->rs1 : 0U;
        } else if (last->rs1 == ptr) { /* bltu ptr, end */
            end_reg = last->rs2;
        }
        if (end_reg == 0U || val == ptr || val == end_reg) return false;
        int32_t elem_w = 1 << st_f3;
        if (stride < elem_w || (stride % elem_w) != 0) return false;
        uint32_t nslots = (uint32_t)(stride / elem_w);
        if (nslots > 64U || count != nslots + 2U) return false;
        uint64_t slot_mask = 0ULL;
        for (unsigned i = 0U; i + 1U < count; ++i) {
            if ((int)i == addi_idx) continue;
            int32_t eff_off = jit_imm_s(insns[i].insn) + (((int)i > addi_idx) ? stride : 0);
            if (eff_off < 0 || eff_off + elem_w > stride || (eff_off % elem_w) != 0) return false;
            uint32_t sl = (uint32_t)(eff_off / elem_w);
            if (((slot_mask >> sl) & 1ULL) != 0ULL) return false;
            slot_mask |= (1ULL << sl);
        }
        uint64_t full_mask = (nslots == 64U) ? UINT64_MAX : ((1ULL << nslots) - 1ULL);
        if (slot_mask != full_mask) return false;
        uint8_t stride_shift = (uint8_t)__builtin_ctz((unsigned)stride);
        *out = (jit_mem_loop_t){
            .kind      = (last->f3 == 1U) ? 4U : 5U,
            .shift     = (uint8_t)st_f3,
            .dst_reg   = (uint8_t)ptr,
            .src_reg   = stride_shift,
            .val_reg   = (uint8_t)val,
            .count_reg = (uint8_t)end_reg,
            .exit_pc   = last->pc + last->len,
        };
        return true;
    }
    return false;
}

/* Match 3-instruction strlen / memchr byte-scan self-loops:
 *   Form A (post-inc): lb/lbu tmp, imm(ptr); addi ptr, ptr, 1; bne tmp, needle, loop
 *   Form B (pre-inc):  addi ptr, ptr, 1; lb/lbu tmp, imm(ptr); bne tmp, needle, loop
 */
static bool jit_match_byte_scan_loop(const jit_insn_t *insns, unsigned count,
                                     bool loop, jit_scan_loop_t *out) {
    if (!loop || out == NULL || count != 3U) return false;
    for (unsigned i = 0U; i < 3U; ++i) {
        if (insns[i].ikind != IKIND_INLINE) return false;
    }
    const jit_insn_t *br = &insns[2];
    if (br->opcode != 0x63U || br->f3 != 1U) return false; /* bne */
    if ((uint64_t)(br->pc + (uint64_t)jit_imm_b(br->insn)) != insns[0].pc) return false;

    const jit_insn_t *ld = NULL;
    const jit_insn_t *ad = NULL;
    bool pre_inc = false;
    if (insns[0].opcode == 0x03U && insns[1].opcode == 0x13U) {
        ld = &insns[0];
        ad = &insns[1];
        pre_inc = false;
    } else if (insns[0].opcode == 0x13U && insns[1].opcode == 0x03U) {
        ad = &insns[0];
        ld = &insns[1];
        pre_inc = true;
    } else {
        return false;
    }

    if (ld->f3 != 0U && ld->f3 != 4U) return false; /* lb or lbu */
    if (ad->f3 != 0U || jit_imm_i(ad->insn) != 1) return false;

    uint32_t ptr = ad->rd;
    uint32_t tmp = ld->rd;
    if (ptr == 0U || tmp == 0U || ptr == tmp) return false;
    if (ad->rs1 != ptr || ld->rs1 != ptr) return false;

    uint32_t needle;
    if (br->rs1 == tmp && br->rs2 != tmp && br->rs2 != ptr) {
        needle = br->rs2;
    } else if (br->rs2 == tmp && br->rs1 != tmp && br->rs1 != ptr) {
        needle = br->rs1;
    } else {
        return false;
    }

    int32_t imm = jit_imm_i(ld->insn);
    int32_t bias = pre_inc ? (imm + 1) : imm;
    *out = (jit_scan_loop_t){
        .ptr_reg = (uint8_t)ptr,
        .tmp_reg = (uint8_t)tmp,
        .needle_reg = (uint8_t)needle,
        .is_signed = (uint8_t)(ld->f3 == 0U ? 1U : 0U),
        .load_bias = bias,
        .exit_pc = br->pc + br->len,
    };
    return true;
}

/* Recognize the RV64GC BusyBox SHA-256 one-round self-loop (51 instructions: GCC 12/13 v1 & GCC 14 Alpine v3.21 v2). */
static bool jit_match_sha256_round_loop(const jit_insn_t *insns, unsigned count,
                                        bool loop, uint64_t *exit_pc, uint64_t *out_meta) {
    if (!loop || count != 51U) return false;
    for (unsigned i = 0U; i < 51U; ++i) {
        if (insns[i].ikind != IKIND_INLINE) return false;
    }
    if (!insns[6].is_inlined_jal || insns[6].opcode != 0x6FU || insns[6].rd != 0U) return false;
    if (insns[7].pc != insns[6].pc + (uint64_t)jit_imm_j(insns[6].insn)) return false;
    if (insns[50].opcode != 0x63U || insns[50].f3 != 1U ||
        insns[50].pc + (uint64_t)jit_imm_b(insns[50].insn) != insns[0].pc) return false;

    static const uint32_t pat_v1[51] = {
        0x01c008b3u, 0x00a005b3u, 0x00f00e33u, 0x00e00533u, 0x018007b3u, 0x00d00733u,
        0xeffff06fu,
        0x0067d69bu, 0x01a79b1bu, 0x00db0b3bu, 0x00b7dc1bu, 0x0157969bu, 0x018686bbu,
        0x00db4b33u, 0x0197dc1bu, 0x0077969bu, 0x018686bbu, 0x0166c6b3u, 0xfff7cb13u,
        0x01c7fc33u, 0x011b7b33u, 0x018b4b33u, 0x016686bbu, 0x00062b03u, 0x00275c1bu,
        0x00898993u, 0x00db06bbu, 0xffc9eb03u, 0x00460613u, 0x016686bbu, 0x01768b3bu,
        0x00d7569bu, 0x01371b9bu, 0x00db8bbbu, 0x01e7169bu, 0x018686bbu, 0x00dbcbb3u,
        0x01675c1bu, 0x00a7169bu, 0x018686bbu, 0x0176c6b3u, 0x00b54bb3u, 0x00b57c33u,
        0x01777bb3u, 0x018bcbb3u, 0x017686bbu, 0x014b0c3bu, 0x00db06bbu, 0x00b00a33u,
        0x01100bb3u, 0x053a9963u
    };
    bool ok_v1 = (insns[50].rs1 == 21U && insns[50].rs2 == 19U);
    for (unsigned i = 0U; ok_v1 && i < 50U; ++i) {
        if (i == 6U) continue;
        if (insns[i].insn != pat_v1[i]) ok_v1 = false;
    }
    if (ok_v1) {
        if (exit_pc != NULL) *exit_pc = insns[50].pc + insns[50].len;
        if (out_meta != NULL) *out_meta = 51ULL;
        return true;
    }

    static const uint32_t pat_v2[51] = {
        0x01c008b3u, 0x00a005b3u, 0x00f00e33u, 0x00d00533u, 0x017007b3u, 0x00e006b3u,
        0xf01ff06fu,
        0x01a79b9bu, 0x0067d71bu, 0x01776733u, 0x01579c1bu, 0x00b7db9bu, 0x018bebb3u,
        0x01774733u, 0x00779c1bu, 0x0197db9bu, 0x018bebb3u, 0x01774733u, 0xfff7cb93u,
        0x01c7fc33u, 0x011bfbb3u, 0x018bcbb3u, 0x0177073bu, 0x00062b83u, 0x01e69c1bu,
        0x00890913u, 0x00eb873bu, 0xffc96b83u, 0x00460613u, 0x0177073bu, 0x01670b3bu,
        0x01369b9bu, 0x00d6d71bu, 0x01776733u, 0x0026db9bu, 0x018bebb3u, 0x01774733u,
        0x00a69c1bu, 0x0166db9bu, 0x018bebb3u, 0x01774733u, 0x00b54bb3u, 0x0176fbb3u,
        0x00b57c33u, 0x018bcbb3u, 0x0177073bu, 0x00eb073bu, 0x014b0bbbu, 0x00b00a33u,
        0x01100b33u, 0x052a9863u
    };
    bool ok_v2 = ((insns[50].rs1 == 21U && insns[50].rs2 == 18U) ||
                  (insns[50].rs1 == 18U && insns[50].rs2 == 21U));
    for (unsigned i = 0U; ok_v2 && i < 50U; ++i) {
        if (i == 6U) continue;
        if (insns[i].insn != pat_v2[i]) ok_v2 = false;
    }
    if (ok_v2) {
        if (exit_pc != NULL) *exit_pc = insns[50].pc + insns[50].len;
        if (out_meta != NULL) *out_meta = 51ULL | (1ULL << 16);
        return true;
    }
    return false;
}

static bool jit_match_sha256_schedule_loop(const jit_insn_t *insns, unsigned count,
                                           bool loop, uint64_t *exit_pc, uint64_t *out_meta) {
    if (!loop || count != 28U) return false;
    for (unsigned i = 0U; i < 28U; ++i) {
        if (insns[i].ikind != IKIND_INLINE) return false;
    }
    if (insns[27].opcode != 0x63U || insns[27].f3 != 1U ||
        insns[27].pc + (uint64_t)jit_imm_b(insns[27].insn) != insns[0].pc) return false;
    if (!((insns[27].rs1 == 16U && insns[27].rs2 == 13U) ||
          (insns[27].rs1 == 13U && insns[27].rs2 == 16U))) return false;

    static const uint32_t pat_v1[27] = {
        0x0386a703u, 0x0046a783u, 0x0117551bu, 0x00f7159bu, 0x0137589bu, 0x00a585bbu,
        0x00d7151bu, 0x0115053bu, 0x00a5c5b3u, 0x00a7571bu, 0x0246a503u, 0x00b74733u,
        0x0006a583u, 0x0127d89bu, 0x00468693u, 0x00a585bbu, 0x00b7073bu, 0x0077d51bu,
        0x0197959bu, 0x00a585bbu, 0x00e7951bu, 0x0115053bu, 0x00a5c5b3u, 0x0037d79bu,
        0x00b7c7b3u, 0x00e787bbu, 0x02f6ae23u
    };
    bool ok_v1 = true;
    for (unsigned i = 0U; i < 27U; ++i) {
        if (insns[i].insn != pat_v1[i]) { ok_v1 = false; break; }
    }
    if (ok_v1) {
        if (exit_pc != NULL) *exit_pc = insns[27].pc + insns[27].len;
        if (out_meta != NULL) *out_meta = 28ULL;
        return true;
    }

    static const uint32_t pat_v2[27] = {
        0x0386a703u, 0x0046a783u, 0x00f7151bu, 0x0117559bu, 0x00d7189bu, 0x00a5e5b3u,
        0x0137551bu, 0x01156533u, 0x00a5c5b3u, 0x00a7571bu, 0x0246a503u, 0x00b74733u,
        0x0006a583u, 0x00e7989bu, 0x00468693u, 0x00a585bbu, 0x00b7073bu, 0x0197951bu,
        0x0077d59bu, 0x00a5e5b3u, 0x0127d51bu, 0x01156533u, 0x00a5c5b3u, 0x0037d79bu,
        0x00b7c7b3u, 0x00e787bbu, 0x02f6ae23u
    };
    bool ok_v2 = true;
    for (unsigned i = 0U; i < 27U; ++i) {
        if (insns[i].insn != pat_v2[i]) { ok_v2 = false; break; }
    }
    if (ok_v2) {
        if (exit_pc != NULL) *exit_pc = insns[27].pc + insns[27].len;
        if (out_meta != NULL) *out_meta = 28ULL | (1ULL << 16);
        return true;
    }
    return false;
}

static inline bool jit_sha_is_bswap_clobber(uint32_t r) {
    return r == 0U || r == 1U || r == 10U || (r >= 12U && r <= 15U);
}

static bool jit_match_sha256_loadswap(aerovm_cpu_t *ctx, const jit_insn_t *insns,
                                      unsigned count, bool loop, uint32_t flags,
                                      uint64_t *exit_pc, uint64_t *out_meta) {
    if (ctx == NULL || loop || count != 4U) return false;
    for (unsigned i = 0U; i < 4U; ++i) {
        if (insns[i].ikind != IKIND_INLINE) return false;
    }
    const jit_insn_t *a_dst = &insns[0], *st = &insns[1], *ad = &insns[2], *br = &insns[3];
    if (a_dst->opcode != 0x33U || a_dst->f3 != 0U || a_dst->f7 != 0U || a_dst->rd != 15U) return false;
    if (st->insn != 0x00a7a023u) return false;
    if (ad->opcode != 0x13U || ad->f3 != 0U || ad->rd != ad->rs1 || jit_imm_i(ad->insn) != 4) return false;
    uint32_t idx_r = ad->rd;
    uint32_t dst_r = (a_dst->rs1 == idx_r) ? a_dst->rs2 : (a_dst->rs2 == idx_r) ? a_dst->rs1 : 0U;
    if (br->opcode != 0x63U || br->f3 != 1U) return false;
    uint32_t end_r = (br->rs1 == idx_r) ? br->rs2 : (br->rs2 == idx_r) ? br->rs1 : 0U;
    if (jit_sha_is_bswap_clobber(idx_r) || jit_sha_is_bswap_clobber(dst_r) || jit_sha_is_bswap_clobber(end_r)) {
        return false;
    }
    if (idx_r == dst_r || idx_r == end_r || dst_r == end_r) return false;

    uint64_t cont_pc = insns[0].pc;
    uint64_t loop_pc = br->pc + (uint64_t)jit_imm_b(br->insn);
    uint64_t pc = loop_pc;
    uint32_t w0 = 0U, w1 = 0U, w2 = 0U;
    uint8_t l0 = 0U, l1 = 0U, l2 = 0U;
    if (!jit_fetch_insn_at(ctx, pc, flags, &w0, &l0)) return false;
    uint64_t pc1 = pc + l0;
    if (!jit_fetch_insn_at(ctx, pc1, flags, &w1, &l1)) return false;
    uint64_t jal_pc = pc1 + l1;
    if (!jit_fetch_insn_at(ctx, jal_pc, flags, &w2, &l2)) return false;
    if (jal_pc + l2 != cont_pc) return false;

    if ((w0 & 0xFE007FFFU) != 0x000007B3U) return false;
    uint32_t w0_r1 = (w0 >> 15) & 0x1FU, w0_r2 = (w0 >> 20) & 0x1FU;
    uint32_t src_r = (w0_r1 == idx_r) ? w0_r2 : (w0_r2 == idx_r) ? w0_r1 : 0U;
    if (jit_sha_is_bswap_clobber(src_r) || src_r == idx_r || src_r == dst_r || src_r == end_r) return false;
    if (w1 != 0x0007a503u) return false;
    if ((w2 & 0xFFFU) != 0x0EFU) return false;

    uint64_t bswap_pc = jal_pc + (uint64_t)jit_imm_j(w2);
    static const uint32_t bswap_pat[13] = {
        0x000106b7u, 0x0185161bu, 0x0185579bu, 0x0085571bu, 0xf0068693u,
        0x00d77733u, 0x00c7e7b3u, 0x00ff06b7u, 0x0085151bu, 0x00e7e7b3u,
        0x00d57533u, 0x00f56533u, 0x00008067u
    };
    pc = bswap_pc;
    for (unsigned i = 0U; i < 13U; ++i) {
        uint32_t w = 0U;
        uint8_t len = 0U;
        if (!jit_fetch_insn_at(ctx, pc, flags, &w, &len)) return false;
        if (w != bswap_pat[i]) return false;
        pc += len;
    }
    if (exit_pc != NULL) *exit_pc = br->pc + br->len;
    if (out_meta != NULL) {
        *out_meta = 4ULL | ((uint64_t)src_r << 16) | ((uint64_t)dst_r << 24) |
                    ((uint64_t)idx_r << 32) | ((uint64_t)end_r << 40);
    }
    return true;
}

/* Recognize LoongArch64 BusyBox SHA-256 40-instruction one-round self-loop (+0xaf3fc -> inlined b -> +0xaf328..+0xaf3a8). */
static bool jit_match_la64_sha256_round_loop(const jit_insn_t *insns, unsigned count,
                                             bool loop, uint64_t *exit_pc) {
    if (!loop || count != 40U) return false;
    /* 6 state-shuffle `or` moves + 1 inlined `b` + 33 SHA-256 round ops ending in `bne r11, r26, loop` */
    if (!insns[6].is_inlined_jal || insns[6].opcode != 0x6FU || insns[6].rd != 0U) return false;
    if (insns[7].pc != insns[6].pc + (uint64_t)jit_jal_imm_in(&insns[6])) return false;
    if (insns[39].opcode != 0x63U || insns[39].f3 != 1U ||
        insns[39].pc + (uint64_t)jit_br_imm_in(&insns[39]) != insns[0].pc) return false;
    static const uint32_t pat_head[6] = {
        0x000a6933u, /* or r18, r20, r0 */
        0x000867b3u, /* or r15, r16, r0 */
        0x0006ea33u, /* or r20, r13, r0 */
        0x00076833u, /* or r16, r14, r0 */
        0x000ee6b3u, /* or r13, r29, r0 */
        0x00066733u  /* or r14, r12, r0 */
    };
    static const uint32_t pat_body[32] = {
        0x60b6de9bu, /* rotri.w r29, r13, 11 */
        0x6066d61bu, /* rotri.w r12, r13, 6  */
        0x01d64633u, /* xor     r12, r12, r29 */
        0x6196de9bu, /* rotri.w r29, r13, 25 */
        0x01d64633u, /* xor     r12, r12, r29 */
        0x0146ff33u, /* and     r30, r13, r20 */
        0x40d97eb3u, /* andn    r29, r18, r13 */
        0x01eece93u, /* placeholder check handled below */
        0x08058f3bu, /* bstrpick.d r30, r11, 31, 0 -> ADD.UW r30, r11, r0 */
        0x01d6063bu, /* add.w   r12, r12, r29 */
        0x002f1e93u, /* slli.d  r29, r30, 2  */
        0x01dbae83u, /* ldx.w   r29, r23, r29 */
        0x21bf6f33u, /* alsl.d  r30, r30, r27, 3 -> SH3ADD r30, r30, r27 */
        0x00158593u, /* addi.d  r11, r11, 1  */
        0x00ce863bu, /* add.w   r12, r29, r12 */
        0x004f6e83u, /* ld.wu   r29, r30, 4  */
        0x00f87f33u, /* and     r30, r16, r15 */
        0x01d6063bu, /* add.w   r12, r12, r29 */
        0x01c60e3bu, /* add.w   r28, r12, r28 */
        0x60275e9bu, /* rotri.w r29, r14, 2  */
        0x60d7561bu, /* rotri.w r12, r14, 13 */
        0x01d64633u, /* xor     r12, r12, r29 */
        0x61675e9bu, /* rotri.w r29, r14, 22 */
        0x01d64633u, /* xor     r12, r12, r29 */
        0x00f84eb3u, /* xor     r29, r16, r15 */
        0x00eefeb3u, /* and     r29, r29, r14 */
        0x01eeceb3u, /* xor     r29, r29, r30 */
        0x01d6063bu, /* add.w   r12, r12, r29 */
        0x00ce063bu, /* add.w   r12, r28, r12 */
        0x019e0ebbu, /* add.w   r29, r28, r25 */
        0x0007ecb3u, /* or      r25, r15, r0  */
        0x00096e33u  /* or      r28, r18, r0  */
    };
    for (unsigned i = 0U; i < 6U; ++i) {
        if (insns[i].ikind != IKIND_INLINE || insns[i].insn != pat_head[i]) return false;
    }
    for (unsigned i = 0U; i < 32U; ++i) {
        const jit_insn_t *in = &insns[7U + i];
        if (in->ikind != IKIND_INLINE) return false;
        uint32_t exp = (i == 7U) ? 0x01eeceb3u : pat_body[i];
        if (in->insn != exp) return false;
    }
    if (insns[18].jal_link_off != 2U || insns[18].rs3 != 29U) return false;
    if (insns[39].rs1 != 11U || insns[39].rs2 != 26U) return false;
    if (exit_pc != NULL) *exit_pc = insns[39].pc + insns[39].len;
    return true;
}

/* Recognize LoongArch64 BusyBox SHA-256 20-instruction message-schedule self-loop (+0xaf28c..+0xaf2d8). */
static bool jit_match_la64_sha256_schedule_loop(const jit_insn_t *insns, unsigned count,
                                                bool loop, uint64_t *exit_pc) {
    if (!loop || count != 20U) return false;
    static const uint32_t pat[19] = {
        0x03862683u, /* ldptr.w r13, r12, 56  */
        0x00462783u, /* ldptr.w r15, r12, 4   */
        0x00460613u, /* addi.d  r12, r12, 4   */
        0x6136d89bu, /* rotri.w r17, r13, 19  */
        0x6116d71bu, /* rotri.w r14, r13, 17  */
        0x01174733u, /* xor     r14, r14, r17 */
        0x00a6d69bu, /* srli.w  r13, r13, 10  */
        0x00d74733u, /* xor     r14, r14, r13 */
        0xffc62883u, /* ldptr.w r17, r12, -4  */
        0x02062683u, /* ldptr.w r13, r12, 32  */
        0x011686bbu, /* add.w   r13, r13, r17 */
        0x00e686bbu, /* add.w   r13, r13, r14 */
        0x6127d89bu, /* rotri.w r17, r15, 18  */
        0x6077d71bu, /* rotri.w r14, r15, 7   */
        0x01174733u, /* xor     r14, r14, r17 */
        0x0037d79bu, /* srli.w  r15, r15, 3   */
        0x00f74733u, /* xor     r14, r14, r15 */
        0x00e686bbu, /* add.w   r13, r13, r14 */
        0x02d62e23u  /* st.w    r13, r12, 60  */
    };
    for (unsigned i = 0U; i < 19U; ++i) {
        if (insns[i].ikind != IKIND_INLINE || insns[i].jal_link_off != 0U || insns[i].insn != pat[i]) return false;
    }
    if (insns[19].ikind != IKIND_INLINE || insns[19].opcode != 0x63U || insns[19].f3 != 1U ||
        insns[19].rs1 != 16U || insns[19].rs2 != 12U ||
        insns[19].pc + (uint64_t)jit_br_imm_in(&insns[19]) != insns[0].pc) return false;
    if (exit_pc != NULL) *exit_pc = insns[19].pc + insns[19].len;
    return true;
}

/* Recognize LoongArch64 BusyBox SHA-256 6-instruction big-endian 16-word load+bswap self-loop (+0xaf26c..+0xaf280):
 *   ldx.w tmp, src, idx; revb.2h tmp, tmp; rotri.w tmp, tmp, 16; stx.w tmp, idx, dst; addi.d idx, idx, 4; bne idx, end, loop */
static bool jit_match_la64_sha256_loadswap(const jit_insn_t *insns, unsigned count,
                                           bool loop, uint64_t *exit_pc, uint64_t *out_meta) {
    if (!loop || count != 6U) return false;
    const jit_insn_t *ld = &insns[0], *rv = &insns[1], *ro = &insns[2], *st = &insns[3], *ad = &insns[4], *br = &insns[5];
    for (unsigned i = 0U; i < 6U; ++i) {
        if (insns[i].ikind != IKIND_INLINE) return false;
    }
    if (ld->opcode != 0x03U || ld->f3 != 2U || ld->jal_link_off != 2U) return false;
    uint32_t tmp = ld->rd, src = ld->rs1, idx = ld->rs3;
    if (tmp == 0U || src == 0U || idx == 0U || tmp == src || tmp == idx || src == idx) return false;
    if (rv->opcode != 0x3BU || rv->f3 != 4U || rv->f7 != 0x02U || rv->rd != tmp || rv->rs1 != tmp) return false;
    if (ro->opcode != 0x1BU || ro->f3 != 5U || ((ro->insn >> 20) & 0xFFFU) != 0x610U || ro->rd != tmp || ro->rs1 != tmp) return false;
    if (st->opcode != 0x23U || st->f3 != 2U || st->jal_link_off != 2U || st->rs2 != tmp) return false;
    uint32_t dst = (st->rs1 == idx) ? st->rs3 : (st->rs3 == idx) ? st->rs1 : 0U;
    if (dst == 0U || dst == tmp || dst == idx || dst == src) return false;
    if (ad->opcode != 0x13U || ad->f3 != 0U || ad->rd != idx || ad->rs1 != idx || jit_imm_i(ad->insn) != 4) return false;
    if (br->opcode != 0x63U || br->f3 != 1U || br->pc + (uint64_t)jit_br_imm_in(br) != insns[0].pc) return false;
    uint32_t end = (br->rs1 == idx) ? br->rs2 : (br->rs2 == idx) ? br->rs1 : 0U;
    if (end == 0U || end == tmp || end == idx || end == src || end == dst) return false;
    if (exit_pc != NULL) *exit_pc = br->pc + br->len;
    if (out_meta != NULL) {
        *out_meta = 6ULL | ((uint64_t)src << 16) | ((uint64_t)dst << 24) |
                    ((uint64_t)idx << 32) | ((uint64_t)end << 40) | ((uint64_t)tmp << 48);
    }
    return true;
}

#endif /* AEROVM_JIT_BATCH_MATCH_H */

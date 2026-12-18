/*
 * OC-RISC-V Architecture-Neutral Guest Batch-Loop & Crypto Pattern Matchers
 *
 * Shared by both x86_64 and AArch64 JIT backends. Recognizes idiomatic RV64GC
 * memset/memcpy loops, strlen/memchr byte-scan loops, and SHA-256 inner loops.
 */
#ifndef OCRISCV_JIT_BATCH_MATCH_H
#define OCRISCV_JIT_BATCH_MATCH_H

#include "jit_batch.h"

static bool jit_resolve_fetch_page(rv64_cpu_t *ctx, uint64_t va, uint32_t flags,
                                   uint64_t *out_pa, const uint8_t **out_host_page,
                                   uint32_t *out_ram_page_4k, uint32_t *out_limit_4k,
                                   bool *out_is_zero_page,
                                   uint64_t *out_trap_cause, uint64_t *out_trap_tval);

static bool jit_fetch_insn_at(rv64_cpu_t *ctx, uint64_t pc, uint32_t flags,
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
    if (off + 4U > lim) return false;
    uint16_t high = 0U;
    if (!zero) memcpy(&high, hp + off + 2U, 2U);
    *out_insn = (uint32_t)low | ((uint32_t)high << 16);
    *out_len = 4U;
    return true;
}

static bool jit_match_mem_loop(const jit_insn_t *insns, unsigned count, bool loop, jit_mem_loop_t *out) {
    if (!loop || out == NULL || count == 0U) return false;
    for (unsigned i = 0U; i < count; ++i) {
        if (insns[i].ikind != IKIND_INLINE) return false;
    }
    uint64_t start_pc = insns[0].pc;
    const jit_insn_t *last = &insns[count - 1U];
    if (last->opcode != 0x63U || last->f3 != 1U) return false; /* bne */
    uint32_t creg = 0U;
    if (last->rs1 != 0U && last->rs2 == 0U) creg = last->rs1;
    else if (last->rs2 != 0U && last->rs1 == 0U) creg = last->rs2;
    else return false;
    if ((uint64_t)(last->pc + (uint64_t)jit_imm_b(last->insn)) != start_pc) return false;
    if (count == 4U) {
        /* sb/sh/sw/sd val,0(ptr); addi ptr,ptr,width; addi count,count,-1; bne count,x0,loop */
        const jit_insn_t *st = &insns[0];
        if (st->opcode != 0x23U || st->f3 > 3U) return false;
        if ((st->insn & 0xFE000F80U) != 0U) return false;
        uint32_t ptr = st->rs1, val = st->rs2;
        if (ptr == 0U || creg == 0U || ptr == creg || val == ptr || val == creg) return false;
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
        /* lbu/lhu/lwu/ld tmp,0(src); sb/sh/sw/sd tmp,0(dst);
         * addi src,src,width; addi dst,dst,width; addi count,count,-1; bne */
        const jit_insn_t *ld = &insns[0], *st = &insns[1];
        if (ld->opcode != 0x03U || (ld->insn & 0xFFF00000U) != 0U) return false;
        uint8_t shift;
        if (ld->f3 == 3U) shift = 3U;
        else if (ld->f3 == 4U) shift = 0U;
        else if (ld->f3 == 5U) shift = 1U;
        else if (ld->f3 == 6U) shift = 2U;
        else return false;
        if (st->opcode != 0x23U || st->f3 != shift || (st->insn & 0xFE000F80U) != 0U) return false;
        uint32_t tmp = ld->rd, src = ld->rs1, dst = st->rs1;
        if (tmp == 0U || src == 0U || dst == 0U || creg == 0U ||
            tmp == src || tmp == dst || tmp == creg ||
            src == dst || src == creg || dst == creg) return false;
        if (st->rs2 != tmp) return false;
        uint32_t step = 1U << shift;
        const jit_insn_t *a1 = &insns[2], *a2 = &insns[3], *a3 = &insns[4];
        if (a1->opcode != 0x13U || a1->f3 != 0U || a1->rd != src || a1->rs1 != src ||
            jit_imm_i(a1->insn) != (int32_t)step) return false;
        if (a2->opcode != 0x13U || a2->f3 != 0U || a2->rd != dst || a2->rs1 != dst ||
            jit_imm_i(a2->insn) != (int32_t)step) return false;
        if (a3->opcode != 0x13U || a3->f3 != 0U || a3->rd != creg || a3->rs1 != creg ||
            jit_imm_i(a3->insn) != -1) return false;
        *out = (jit_mem_loop_t){ .kind = 2U, .shift = shift, .dst_reg = (uint8_t)dst,
                                 .src_reg = (uint8_t)src, .val_reg = (uint8_t)tmp,
                                 .count_reg = (uint8_t)creg, .exit_pc = last->pc + last->len };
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

/* Recognize the RV64GC SHA-256 one-round self-loop (51 instructions). */
static bool jit_match_sha256_round_loop(const jit_insn_t *insns, unsigned count,
                                        bool loop, uint64_t *exit_pc) {
    if (!loop || count != 51U) return false;
    static const uint32_t pat[51] = {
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
    for (unsigned i = 0U; i < 51U; ++i) {
        const jit_insn_t *in = &insns[i];
        if (in->ikind != IKIND_INLINE || in->insn != pat[i]) return false;
    }
    if (!insns[6].is_inlined_jal || insns[6].rd != 0U) return false;
    if (insns[7].pc != insns[6].pc + (uint64_t)jit_imm_j(insns[6].insn)) return false;
    if (insns[50].opcode != 0x63U ||
        insns[50].pc + (uint64_t)jit_imm_b(insns[50].insn) != insns[0].pc) return false;
    if (exit_pc != NULL) *exit_pc = insns[50].pc + insns[50].len;
    return true;
}

static bool jit_match_sha256_schedule_loop(const jit_insn_t *insns, unsigned count,
                                           bool loop, uint64_t *exit_pc) {
    if (!loop || count != 28U) return false;
    static const uint32_t pat[28] = {
        0x0386a703u, 0x0046a783u, 0x0117551bu, 0x00f7159bu, 0x0137589bu, 0x00a585bbu,
        0x00d7151bu, 0x0115053bu, 0x00a5c5b3u, 0x00a7571bu, 0x0246a503u, 0x00b74733u,
        0x0006a583u, 0x0127d89bu, 0x00468693u, 0x00a585bbu, 0x00b7073bu, 0x0077d51bu,
        0x0197959bu, 0x00a585bbu, 0x00e7951bu, 0x0115053bu, 0x00a5c5b3u, 0x0037d79bu,
        0x00b7c7b3u, 0x00e787bbu, 0x02f6ae23u, 0xfad819e3u
    };
    for (unsigned i = 0U; i < 28U; ++i) {
        const jit_insn_t *in = &insns[i];
        if (in->ikind != IKIND_INLINE || in->insn != pat[i]) return false;
    }
    if (insns[27].opcode != 0x63U ||
        insns[27].pc + (uint64_t)jit_imm_b(insns[27].insn) != insns[0].pc) return false;
    if (exit_pc != NULL) *exit_pc = insns[27].pc + insns[27].len;
    return true;
}

static bool jit_match_sha256_loadswap(rv64_cpu_t *ctx, const jit_insn_t *insns,
                                      unsigned count, bool loop, uint32_t flags,
                                      uint64_t *exit_pc) {
    if (ctx == NULL || loop || count != 4U) return false;
    static const uint32_t cont[4] = {
        0x012987b3u, 0x00a7a023u, 0x00490913u, 0xff4917e3u
    };
    for (unsigned i = 0U; i < 4U; ++i) {
        if (insns[i].ikind != IKIND_INLINE || insns[i].insn != cont[i]) return false;
    }
    if (insns[3].opcode != 0x63U) return false;
    uint64_t cont_pc = insns[0].pc;
    uint64_t loop_pc = insns[3].pc + (uint64_t)jit_imm_b(insns[3].insn);
    static const uint32_t call_pat[3] = {
        0x012407b3u, 0x0007a503u, 0x7ab090efu
    };
    uint64_t pc = loop_pc;
    uint64_t jal_pc = 0ULL;
    for (unsigned i = 0U; i < 3U; ++i) {
        uint32_t w = 0U;
        uint8_t len = 0U;
        if (!jit_fetch_insn_at(ctx, pc, flags, &w, &len)) return false;
        if (w != call_pat[i]) return false;
        if (i == 2U) jal_pc = pc;
        pc += len;
    }
    if (pc != cont_pc) return false;
    uint64_t bswap_pc = jal_pc + (uint64_t)jit_imm_j(call_pat[2]);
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
    if (exit_pc != NULL) *exit_pc = insns[3].pc + insns[3].len;
    return true;
}

#endif /* OCRISCV_JIT_BATCH_MATCH_H */

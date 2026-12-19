/*
 * OC-RISC-V Architecture-Independent Pass-1.5 Dataflow Proofs & Super-Op Fusions
 *
 * Shared across x86-64 and AArch64 backends, gated solely by jit_target_caps_t:
 *   1. Forward S32 sign-extended 32-bit domain proof (jit_compute_s32_domain).
 *   2. Backward upper-32-bit liveness & narrow 64-bit propagation (jit_analyze_upper32),
 *      eliminating redundant SXTW / MOVSXD sign-extensions across both *W chains and
 *      64-bit bitwise/add/sub/mul operators whose upper 32 bits are never observed.
 *   3. Non-adjacent 2-shift + combine rotate recognition (jit_find_rotates).
 *   4. Negated-temporary logical combine recognition (jit_find_not_fuses).
 *   5. Zero-extended 32-bit scaled-index address generation (jit_find_addr_fuses).
 *   6. Shifted immediate bitfield extraction (jit_find_bitfield_fuses).
 *   7. Left+right shift zero/sign bit-width truncation (jit_find_ext_fuses).
 *   8. Integer multiply-accumulate recognition (jit_find_madd_fuses).
 */
#ifndef OCRISCV_JIT_OPT_COMMON_H
#define OCRISCV_JIT_OPT_COMMON_H

#include "jit_ir.h"
#include <string.h>

typedef struct {
    bool     w;
    bool     left;
    bool     arith;
    unsigned sh;
} jit_shift_desc_t;

static inline bool jit_decode_shift(const jit_insn_t *in, jit_shift_desc_t *out) {
    if (in->ikind != IKIND_INLINE) return false;
    if (in->opcode != 0x13U && in->opcode != 0x1BU) return false;
    if (in->f3 != 1U && in->f3 != 5U) return false;
    bool w = (in->opcode == 0x1BU);
    unsigned f6 = (in->insn >> 26) & 0x3FU;
    if (w && ((in->insn >> 25) & 1U)) return false;
    unsigned sh = (in->insn >> 20) & (w ? 31U : 63U);
    if (in->f3 == 1U) {
        if (f6 != 0U) return false;
        out->left = true;
        out->arith = false;
    } else {
        if (f6 == 0U) {
            out->left = false;
            out->arith = false;
        } else if (f6 == 0x10U) {
            out->left = false;
            out->arith = true;
        } else {
            return false;
        }
    }
    out->w = w;
    out->sh = sh;
    return true;
}

static inline bool jit_decode_combine(const jit_insn_t *in, bool *w, unsigned *f3) {
    if (in->ikind != IKIND_INLINE) return false;
    if (in->opcode != 0x33U && in->opcode != 0x3BU) return false;
    *w = (in->opcode == 0x3BU);
    *f3 = in->f3;
    if (in->f3 == 0U) return in->f7 == 0U || in->f7 == 0x20U;
    if (*w) return false;
    if (in->f3 == 4U || in->f3 == 6U || in->f3 == 7U) return in->f7 == 0U;
    return false;
}

static inline bool jit_state_observing(const jit_insn_t *in) {
    switch (in->opcode) {
    case 0x03U: case 0x23U: case 0x2FU: case 0x07U: case 0x27U:
    case 0x53U: case 0x57U: case 0x43U: case 0x47U: case 0x4BU: case 0x4FU:
    case 0x73U:
        return true;
    default:
        return false;
    }
}

static inline bool jit_pure_alu(const jit_insn_t *in) {
    if (in->ikind != IKIND_INLINE) return false;
    switch (in->opcode) {
    case 0x13U: case 0x17U: case 0x1BU: case 0x33U: case 0x37U: case 0x3BU:
        return true;
    default:
        return false;
    }
}

static inline bool jit_reads_gpr(const jit_insn_t *in, unsigned g) {
    switch (in->opcode) {
    case 0x13U: case 0x1BU: return in->rs1 == g;
    case 0x33U: case 0x3BU: return in->rs1 == g || in->rs2 == g;
    case 0x03U: case 0x67U: return in->rs1 == g;
    case 0x23U: case 0x2FU: case 0x63U: return in->rs1 == g || in->rs2 == g;
    case 0x37U: case 0x17U: case 0x6FU: return false;
    default: return true;
    }
}

static inline bool jit_writes_gpr(const jit_insn_t *in, unsigned g) {
    switch (in->opcode) {
    case 0x37U: case 0x17U: case 0x6FU:
    case 0x13U: case 0x1BU: case 0x33U: case 0x3BU:
        return in->rd == g;
    default:
        return false;
    }
}

/* True if the value of guest GPR g after insns[start-1] is provably
 * overwritten before any read, trap/observation point, or TB exit
 * (including mid-TB forward conditional branch taken exits). */
static inline bool jit_reg_dead_after(const jit_insn_t *insns, unsigned count,
                                      unsigned start, unsigned g) {
    if (g == 0U) return true;
    for (unsigned k = start; k < count; ++k) {
        const jit_insn_t *in = &insns[k];
        if (in->ikind != IKIND_INLINE) return false;
        if (jit_reads_gpr(in, g)) return false;
        if (jit_state_observing(in)) return false;
        if (in->opcode == 0x63U || in->opcode == 0x67U ||
            (in->opcode == 0x6FU && !in->is_inlined_jal)) return false;
        if (jit_writes_gpr(in, g)) return true;
    }
    return false;
}

/* Forward S32 domain analysis: tracks registers guaranteed to satisfy
 * architectural_value == sign_extend_64(low32(value)) at each PC boundary. */
static inline void jit_compute_s32_domain(const jit_insn_t *insns, unsigned count,
                                          uint32_t *s32_before) {
    uint32_t mask = 0U;
    for (unsigned i = 0U; i < count; ++i) {
        s32_before[i] = mask;
        const jit_insn_t *in = &insns[i];
        uint32_t rd = in->rd, r1 = in->rs1, r2 = in->rs2;
        switch (in->opcode) {
        case 0x1BU: case 0x3BU:
            if (rd) mask |= 1U << rd;
            break;
        case 0x13U: {
            bool s32 = false;
            if (in->f3 == 0U) {
                if (jit_imm_i(in->insn) == 0) s32 = (r1 == 0U) || ((mask >> r1) & 1U);
            } else if (in->f3 == 4U || in->f3 == 6U || in->f3 == 7U) {
                s32 = (r1 == 0U) || ((mask >> r1) & 1U);
            } else if (in->f3 == 5U && ((in->insn >> 26) & 0x3FU) == 0x10U) {
                s32 = (r1 == 0U) || ((mask >> r1) & 1U);
            }
            if (rd) {
                if (s32) mask |= 1U << rd;
                else     mask &= ~(1U << rd);
            }
            break;
        }
        case 0x33U: {
            bool s32 = false;
            if (in->f7 == 0U && (in->f3 == 4U || in->f3 == 6U || in->f3 == 7U)) {
                s32 = ((r1 == 0U) || ((mask >> r1) & 1U)) &&
                      ((r2 == 0U) || ((mask >> r2) & 1U));
            } else if (in->f7 == 0U && in->f3 == 0U && r2 == 0U) {
                s32 = (r1 == 0U) || ((mask >> r1) & 1U);
            }
            if (rd) {
                if (s32) mask |= 1U << rd;
                else     mask &= ~(1U << rd);
            }
            break;
        }
        case 0x37U:
            if (rd) mask |= 1U << rd;
            break;
        case 0x17U: case 0x6FU: case 0x67U:
            if (rd) mask &= ~(1U << rd);
            break;
        case 0x03U:
            if (rd) {
                bool s32 = (in->f3 <= 2U || in->f3 == 4U || in->f3 == 5U);
                if (s32) mask |= 1U << rd;
                else     mask &= ~(1U << rd);
            }
            break;
        case 0x63U: case 0x23U: case 0x0FU:
            break;
        default:
            if (rd) mask &= ~(1U << rd);
            break;
        }
    }
}

/* Unified backward 32-bit upper-half requirement analysis.
 * Both x86-64 (EAX ops) and AArch64 (Wd ops) zero-extend 32-bit operations to
 * 64 bits, whereas RV64 *W ops sign-extend bit 31. Sign-extension (MOVSXD/SXTW)
 * can be omitted whenever no downstream consumer or mid-TB exit observes the
 * upper 32 bits before redefinition — including through 64-bit bitwise, ADD/SUB,
 * and MUL operations whose own result is only consumed in its low 32 bits! */
static inline void jit_analyze_upper32(const jit_insn_t *insns, unsigned count,
                                       uint8_t *omit_ext, bool lazy_traps,
                                       const uint32_t *s32_before) {
    uint32_t need_full = 0xFFFFFFFFU;
    for (int i = (int)count - 1; i >= 0; --i) {
        const jit_insn_t *in = &insns[i];
        uint32_t rd = in->rd, rs1 = in->rs1, rs2 = in->rs2;
        switch (in->opcode) {
        case 0x03U: case 0x23U:
            if (lazy_traps) {
                uint32_t src = rs1 ? (1U << rs1) : 0U;
                if (in->opcode == 0x23U && in->f3 == 3U && rs2) src |= 1U << rs2;
                if (in->opcode == 0x03U && rd) need_full &= ~(1U << rd);
                need_full |= src;
            } else {
                need_full = 0xFFFFFFFFU;
            }
            break;
        case 0x2FU: case 0x07U: case 0x27U:
        case 0x53U: case 0x57U: case 0x43U: case 0x47U: case 0x4BU: case 0x4FU:
        case 0x73U:
            need_full = 0xFFFFFFFFU;
            break;
        case 0x13U: case 0x33U: {
            bool narrow = false;
            unsigned f3 = in->f3, f7 = in->f7;
            if (!lazy_traps) {
                if (in->opcode == 0x13U) {
                    narrow = (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U);
                } else if (f7 == 0U) {
                    narrow = (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U);
                } else if (f7 == 0x20U) {
                    narrow = (f3 != 5U); /* SUB / XNOR / ORN / ANDN */
                } else if (f7 == 0x01U) {
                    narrow = (f3 == 0U); /* MUL low 32 bits */
                }
            } else {
                if (in->opcode == 0x13U && f3 == 0U && jit_imm_i(in->insn) == 0) {
                    narrow = true; /* MV */
                } else if (in->opcode == 0x13U && (f3 == 4U || f3 == 6U || f3 == 7U)) {
                    narrow = (rs1 == 0U) ||
                             (s32_before != NULL && ((s32_before[i] >> rs1) & 1U) != 0U);
                } else if (in->opcode == 0x33U && f7 == 0U && (f3 == 4U || f3 == 6U || f3 == 7U)) {
                    bool s1 = (rs1 == 0U) ||
                              (s32_before != NULL && ((s32_before[i] >> rs1) & 1U) != 0U);
                    bool s2 = (rs2 == 0U) ||
                              (s32_before != NULL && ((s32_before[i] >> rs2) & 1U) != 0U);
                    narrow = s1 && s2;
                }
            }
            bool low_only = (rd != 0U) && ((need_full & (1U << rd)) == 0U) && narrow;
            if (rd) need_full &= ~(1U << rd);
            if (!low_only) {
                if (rs1) need_full |= 1U << rs1;
                if (in->opcode == 0x33U && rs2) need_full |= 1U << rs2;
            }
            break;
        }
        case 0x1BU: case 0x3BU: {
            bool zba_full = (in->opcode == 0x3BU && in->f7 == 0x10U &&
                             (in->f3 == 2U || in->f3 == 4U || in->f3 == 6U));
            bool add_uw = (in->opcode == 0x3BU && in->f7 == 0x04U && in->f3 == 0U);
            bool zext_h = (in->opcode == 0x3BU && in->f7 == 0x04U && in->f3 == 4U && in->rs2 == 0U);
            if (zba_full || add_uw) {
                if (rd) need_full &= ~(1U << rd);
                if (rs2) need_full |= 1U << rs2;
            } else if (zext_h) {
                if (rd) need_full &= ~(1U << rd);
            } else {
                uint32_t imm12 = (in->insn >> 20) & 0xFFFU;
                bool bit31_zero =
                    (in->opcode == 0x1BU && in->f3 == 5U && in->f7 == 0x00U && in->rs2 != 0U) ||
                    (in->opcode == 0x1BU && in->f3 == 1U &&
                     (imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U));
                bool omit = (rd != 0U) && (bit31_zero || ((need_full & (1U << rd)) == 0U));
                omit_ext[i] = (uint8_t)omit;
                if (rd) need_full &= ~(1U << rd);
            }
            break;
        }
        case 0x37U: case 0x17U: case 0x6FU:
            if (rd) need_full &= ~(1U << rd);
            break;
        case 0x67U:
            if (rd) need_full &= ~(1U << rd);
            if (rs1) need_full |= 1U << rs1;
            break;
        case 0x63U:
            if (rs1) need_full |= 1U << rs1;
            if (rs2) need_full |= 1U << rs2;
            /* Taken branch exits TB and observes full architectural register state. */
            need_full = 0xFFFFFFFFU;
            break;
        case 0x0FU:
            break;
        default:
            need_full = 0xFFFFFFFFU;
            break;
        }
    }
}

/* Recognize non-adjacent complementary logical shift pairs combined by ADD/OR/XOR. */
static inline void jit_find_rotates(const jit_insn_t *insns, unsigned count,
                                    uint8_t *skip, jit_rot_fuse_t *rot) {
    for (unsigned i = 0U; i < count; ++i) {
        if (skip[i]) continue;
        const jit_insn_t *sh1 = &insns[i];
        jit_shift_desc_t s1;
        if (!jit_decode_shift(sh1, &s1) || s1.arith) continue;
        if (!sh1->rd || !sh1->rs1 || sh1->rd == sh1->rs1) continue;
        unsigned jmax = (i + 5U < count) ? (i + 5U) : (count - 1U);
        bool found = false;
        for (unsigned j = i + 1U; j <= jmax && !found; ++j) {
            if (skip[j] || rot[j].valid) continue;
            const jit_insn_t *sh2 = &insns[j];
            jit_shift_desc_t s2;
            if (!jit_decode_shift(sh2, &s2) || s2.arith) continue;
            if (s1.w != s2.w || s1.left == s2.left) continue;
            if (!s1.sh || !s2.sh || s1.sh + s2.sh != (s1.w ? 32U : 64U)) continue;
            if (sh1->rs1 != sh2->rs1) continue;
            if (!sh2->rd || sh1->rd == sh2->rd || sh2->rd == sh2->rs1) continue;
            unsigned kmax = j + 4U;
            if (kmax >= count) kmax = count - 1U;
            for (unsigned k = j + 1U; k <= kmax; ++k) {
                if (skip[k] || rot[k].valid) continue;
                const jit_insn_t *cb = &insns[k];
                bool cw;
                unsigned cf3;
                if (!jit_decode_combine(cb, &cw, &cf3) || cw != s1.w) continue;
                if (!cb->rd) continue;
                bool ops_ok = (cb->rs1 == sh1->rd && cb->rs2 == sh2->rd) ||
                              (cb->rs1 == sh2->rd && cb->rs2 == sh1->rd);
                bool op_ok = (cf3 == 0U && cb->f7 == 0U) || cf3 == 4U || cf3 == 6U;
                if (!ops_ok || !op_ok) continue;
                bool skip1, skip2;
                if (cb->rd == sh1->rd) {
                    skip1 = true;
                    skip2 = jit_reg_dead_after(insns, count, k + 1U, sh2->rd);
                } else if (cb->rd == sh2->rd) {
                    skip2 = true;
                    skip1 = jit_reg_dead_after(insns, count, k + 1U, sh1->rd);
                } else {
                    skip1 = jit_reg_dead_after(insns, count, k + 1U, sh1->rd);
                    skip2 = jit_reg_dead_after(insns, count, k + 1U, sh2->rd);
                    if (!skip1 && !skip2) continue;
                }
                bool ok = true;
                for (unsigned t = i + 1U; t < k && ok; ++t) {
                    if (t == j) continue;
                    if (skip[t] == 1U) continue;
                    const jit_insn_t *mid = &insns[t];
                    if (!jit_pure_alu(mid)) { ok = false; break; }
                    if (rot[t].valid) {
                        if (rot[t].src == sh1->rd || rot[t].src == sh2->rd ||
                            jit_writes_gpr(mid, sh1->rd) || jit_writes_gpr(mid, sh2->rd) ||
                            jit_writes_gpr(mid, sh1->rs1)) {
                            ok = false;
                            break;
                        }
                    } else if (jit_reads_gpr(mid, sh1->rd) || jit_writes_gpr(mid, sh1->rd) ||
                               jit_reads_gpr(mid, sh2->rd) || jit_writes_gpr(mid, sh2->rd) ||
                               jit_writes_gpr(mid, sh1->rs1)) {
                        ok = false;
                        break;
                    }
                }
                if (!ok) continue;
                skip[i] = skip1 ? 1U : 2U;
                skip[j] = skip2 ? 1U : 2U;
                rot[k].valid = 1U;
                rot[k].src = sh1->rs1;
                rot[k].sh = (uint8_t)(s1.left ? s2.sh : s1.sh);
                rot[k].w = s1.w ? 1U : 0U;
                found = true;
                break;
            }
        }
    }
}

/* Fold XORI(temp, src, -1) + AND/OR/XOR(rd, other, temp) when temp is dead. */
static inline void jit_find_not_fuses(const jit_insn_t *insns, unsigned count,
                                      uint8_t not_combine_mask, uint8_t *skip,
                                      const jit_rot_fuse_t *rot, jit_not_fuse_t *notf) {
    if (not_combine_mask == 0U) return;
    for (unsigned i = 0U; i < count; ++i) {
        if (skip[i] || rot[i].valid || notf[i].valid) continue;
        const jit_insn_t *ni = &insns[i];
        if (ni->ikind != IKIND_INLINE || ni->opcode != 0x13U || ni->f3 != 4U ||
            jit_imm_i(ni->insn) != -1 || ni->rd == 0U || ni->rd == ni->rs1) continue;
        unsigned kmax = i + 4U;
        if (kmax >= count) kmax = count - 1U;
        bool found = false;
        for (unsigned k = i + 1U; k <= kmax && !found; ++k) {
            if (skip[k] == 1U || rot[k].valid || notf[k].valid) continue;
            const jit_insn_t *cb = &insns[k];
            if (cb->ikind != IKIND_INLINE || cb->opcode != 0x33U || cb->f7 != 0U ||
                cb->rd == 0U || ((not_combine_mask >> cb->f3) & 1U) == 0U) continue;
            unsigned temp = ni->rd;
            unsigned other;
            if (cb->rs1 == temp && cb->rs2 != temp) other = cb->rs2;
            else if (cb->rs2 == temp && cb->rs1 != temp) other = cb->rs1;
            else continue;
            if (cb->rd != temp && !jit_reg_dead_after(insns, count, k + 1U, temp)) continue;
            bool ok = true;
            for (unsigned t = i + 1U; t < k && ok; ++t) {
                if (skip[t] == 1U) continue;
                const jit_insn_t *mid = &insns[t];
                if (!jit_pure_alu(mid)) { ok = false; break; }
                if (rot[t].valid) {
                    if (rot[t].src == temp || jit_writes_gpr(mid, temp) ||
                        jit_writes_gpr(mid, ni->rs1)) { ok = false; break; }
                } else if (jit_reads_gpr(mid, temp) || jit_writes_gpr(mid, temp) ||
                           jit_writes_gpr(mid, ni->rs1)) { ok = false; break; }
            }
            if (!ok) continue;
            skip[i] = 1U;
            notf[k].valid = 1U;
            notf[k].src = (uint8_t)ni->rs1;
            notf[k].other = (uint8_t)other;
            notf[k].op = (uint8_t)cb->f3;
            found = true;
        }
    }
}

/* Fold SLLI(tmp, idx, 32) + SRLI(sdst, tmp, 32-k) + ADD(rd, base, sdst) into
 * zero-extended 32-bit scaled-index address generation (`LEA` SIB on x86-64
 * for k <= 3, `ADD UXTW #k` on AArch64 for k <= 4), propagating omit_ext to idx. */
static inline void jit_find_addr_fuses(const jit_insn_t *insns, unsigned count,
                                       uint8_t max_shift, uint8_t *skip,
                                       const jit_rot_fuse_t *rot, const jit_not_fuse_t *notf,
                                       uint8_t *omit_ext, jit_addr_fuse_t *af) {
    unsigned min_srli = (max_shift <= 32U) ? (32U - (unsigned)max_shift) : 32U;
    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *add = &insns[i];
        if (add->ikind != IKIND_INLINE || add->opcode != 0x33U || add->f3 != 0U ||
            add->f7 != 0U || add->rd == 0U || skip[i] || rot[i].valid || notf[i].valid)
            continue;
        for (int side = 0; side < 2; ++side) {
            unsigned sdst = side ? add->rs2 : add->rs1;
            unsigned base = side ? add->rs1 : add->rs2;
            if (sdst == 0U || sdst == base) continue;
            int sj = -1;
            for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_writes_gpr(in, sdst)) {
                    if (in->opcode == 0x13U && in->f3 == 5U) sj = k;
                    break;
                }
                if (jit_reads_gpr(in, sdst)) break;
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (sj < 0) continue;
            const jit_insn_t *srli = &insns[sj];
            if (skip[sj] || rot[sj].valid || notf[sj].valid) continue;
            if ((srli->insn >> 26) != 0U) continue;
            unsigned sh = (srli->insn >> 20) & 0x3FU;
            if (sh < min_srli || sh > 32U) continue;
            unsigned kshift = 32U - sh;
            unsigned tmp = srli->rs1;
            if (tmp == 0U || tmp == srli->rd) continue;
            int p = -1;
            for (int k = sj - 1; k >= 0 && (unsigned)((unsigned)sj - (unsigned)k) <= 8U; --k) {
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_writes_gpr(in, tmp)) {
                    if (in->opcode == 0x13U && in->f3 == 1U) p = k;
                    break;
                }
                if (jit_reads_gpr(in, tmp)) break;
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (p < 0) continue;
            const jit_insn_t *slli = &insns[p];
            if (skip[p] || rot[p].valid || notf[p].valid) continue;
            if ((slli->insn >> 26) != 0U || ((slli->insn >> 20) & 0x3FU) != 32U ||
                slli->rd != tmp) continue;
            unsigned idx = slli->rs1;
            if (idx == tmp) continue;
            bool ok = true;
            for (unsigned t = (unsigned)p + 1U; t < (unsigned)sj; ++t) {
                const jit_insn_t *mid = &insns[t];
                if (jit_reads_gpr(mid, tmp) || jit_state_observing(mid) ||
                    !jit_pure_alu(mid)) { ok = false; break; }
            }
            if (!ok) continue;
            for (unsigned t = (unsigned)p + 1U; t < i; ++t) {
                if (t == (unsigned)sj) continue;
                const jit_insn_t *mid = &insns[t];
                if (jit_state_observing(mid) || !jit_pure_alu(mid)) { ok = false; break; }
                if (jit_writes_gpr(mid, idx) && t != (unsigned)sj) { ok = false; break; }
            }
            if (!ok) continue;
            bool skip_srli = (add->rd == sdst) ||
                             jit_reg_dead_after(insns, count, i + 1U, sdst);
            if (sdst == idx && !skip_srli) continue;
            if (skip_srli && sdst == idx) {
                for (unsigned t = (unsigned)sj + 1U; t < i; ++t) {
                    if (jit_reads_gpr(&insns[t], idx)) { ok = false; break; }
                }
                if (!ok) continue;
            }
            bool skip_slli = skip_srli &&
                             jit_reg_dead_after(insns, count, (unsigned)sj + 1U, tmp);
            if (skip_slli) skip[p] = 1U;
            if (skip_srli) skip[sj] = 1U;
            af[i].valid = 1U;
            af[i].idx = (uint8_t)idx;
            af[i].base = (uint8_t)base;
            af[i].shift = (uint8_t)kshift;
            if (omit_ext != NULL) {
                int pi = -1;
                for (int k = p - 1; k >= 0 && (unsigned)((unsigned)p - (unsigned)k) <= 8U; --k) {
                    const jit_insn_t *in = &insns[k];
                    if (in->ikind != IKIND_INLINE) break;
                    if (jit_writes_gpr(in, idx)) {
                        if (in->opcode == 0x1BU || in->opcode == 0x3BU) pi = k;
                        break;
                    }
                    if (jit_reads_gpr(in, idx)) break;
                    if (jit_state_observing(in) || !jit_pure_alu(in)) break;
                }
                if (pi >= 0 && insns[pi].rd == idx && !skip[pi] &&
                    !rot[pi].valid && !notf[pi].valid && base != idx &&
                    (add->rd == idx ||
                     jit_reg_dead_after(insns, count, i + 1U, idx))) {
                    bool only_low = true;
                    for (unsigned t = (unsigned)pi + 1U; t < i; ++t) {
                        if (t == (unsigned)p || t == (unsigned)sj) continue;
                        if (skip[t]) continue;
                        if (jit_reads_gpr(&insns[t], idx) ||
                            jit_writes_gpr(&insns[t], idx)) { only_low = false; break; }
                    }
                    if (only_low) omit_ext[pi] = 1U;
                }
            }
            break;
        }
    }
}

/* Fold right-shift + ANDI(2^w - 1) into bitfield extract at the shift site. */
static inline void jit_find_bitfield_fuses(const jit_insn_t *insns, unsigned count,
                                           uint8_t *skip, const jit_rot_fuse_t *rot,
                                           const jit_not_fuse_t *notf, jit_bf_fuse_t *bf) {
    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *andi = &insns[i];
        if (andi->ikind != IKIND_INLINE || andi->opcode != 0x13U || andi->f3 != 7U ||
            andi->rd == 0U || andi->rs1 == 0U || skip[i] || rot[i].valid || notf[i].valid ||
            i + 1U >= count)
            continue;
        {
            const jit_insn_t *nx = &insns[i + 1U];
            if (nx->ikind == IKIND_INLINE && nx->opcode == 0x63U &&
                (nx->f3 == 0U || nx->f3 == 1U) &&
                ((nx->rs1 == andi->rd && nx->rs2 == 0U) ||
                 (nx->rs2 == andi->rd && nx->rs1 == 0U)))
                continue; /* preserve ANDI + BEQ/BNE zero-test flag fusion */
        }
        int64_t imm = jit_imm_i(andi->insn);
        if (imm <= 0 || imm >= 2048) continue;
        unsigned mask = (unsigned)imm;
        if ((mask & (mask + 1U)) != 0U) continue;
        unsigned width = (unsigned)__builtin_ctz(mask + 1U);
        if (width == 0U || width > 11U) continue;
        int j = -1;
        for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
            const jit_insn_t *in = &insns[k];
            if (in->ikind != IKIND_INLINE) break;
            if (jit_writes_gpr(in, andi->rs1)) {
                if (in->opcode == 0x13U || in->opcode == 0x1BU) j = k;
                break;
            }
            if (jit_reads_gpr(in, andi->rs1)) break;
            if (jit_state_observing(in) || !jit_pure_alu(in)) break;
        }
        if (j < 0) continue;
        const jit_insn_t *sh = &insns[j];
        if (skip[j] || rot[j].valid || notf[j].valid || bf[j].valid) continue;
        bool w = (sh->opcode == 0x1BU);
        if ((!w && sh->opcode != 0x13U) || sh->f3 != 5U) continue;
        unsigned top6 = sh->insn >> 26;
        if (top6 != 0U && top6 != 0x10U) continue;
        unsigned shamt = (sh->insn >> 20) & (w ? 31U : 63U);
        unsigned shwidth = w ? 32U : 64U;
        if (shamt == 0U || shamt + width > shwidth) continue;
        bool ok = true;
        for (unsigned t = (unsigned)j + 1U; t < i; ++t) {
            const jit_insn_t *mid = &insns[t];
            if (jit_state_observing(mid) || !jit_pure_alu(mid)) { ok = false; break; }
            if (jit_reads_gpr(mid, sh->rd) || jit_writes_gpr(mid, sh->rd)) { ok = false; break; }
            if (andi->rd != sh->rd &&
                (jit_reads_gpr(mid, andi->rd) || jit_writes_gpr(mid, andi->rd))) {
                ok = false;
                break;
            }
        }
        if (!ok) continue;
        if (andi->rd != sh->rd &&
            !jit_reg_dead_after(insns, count, i + 1U, sh->rd)) continue;
        skip[i] = 1U;
        bf[j].valid = 1U;
        bf[j].src = (uint8_t)sh->rs1;
        bf[j].dst = (uint8_t)andi->rd;
        bf[j].shift = (uint8_t)shamt;
        bf[j].width = (uint8_t)width;
        bf[j].w = w ? 1U : 0U;
    }
}

/* Fold SLLI/SLLIW(k) + SRLI/SRLIW/SRAI/SRAIW(k) into single-insn zero/sign
 * extraction for target-supported bit widths (1..63 on AArch64 UBFX/SBFX;
 * 1..32 zero-ext via MOVZX/MOV32/AND32 and 8/16/32 sign-ext via MOVSX on x86-64). */
static inline void jit_find_ext_fuses(const jit_insn_t *insns, unsigned count,
                                      uint64_t ext_zero_mask, uint64_t ext_sign_mask,
                                      uint8_t *skip, const jit_rot_fuse_t *rot,
                                      const jit_not_fuse_t *notf, const jit_bf_fuse_t *bf,
                                      jit_ext_fuse_t *extf) {
    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *sh2 = &insns[i];
        if (sh2->ikind != IKIND_INLINE || sh2->rd == 0U || sh2->rs1 == 0U ||
            skip[i] || rot[i].valid || notf[i].valid || bf[i].valid)
            continue;
        if (sh2->opcode != 0x13U && sh2->opcode != 0x1BU) continue;
        bool w = (sh2->opcode == 0x1BU);
        if (sh2->f3 != 5U) continue;
        unsigned top6 = sh2->insn >> 26;
        if (top6 != 0U && top6 != 0x10U) continue;
        bool arith = (top6 == 0x10U);
        unsigned sh = (sh2->insn >> 20) & (w ? 31U : 63U);
        unsigned wbits = w ? 32U : 64U;
        if (sh == 0U || sh >= wbits) continue;
        unsigned width = wbits - sh;
        uint64_t allowed = arith ? ext_sign_mask : ext_zero_mask;
        if (width >= 64U || ((allowed >> width) & 1ULL) == 0ULL) continue;
        unsigned tmp = sh2->rs1;
        int j = -1;
        for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
            const jit_insn_t *in = &insns[k];
            if (in->ikind != IKIND_INLINE) break;
            if (jit_writes_gpr(in, tmp)) {
                if (in->opcode == (w ? 0x1BU : 0x13U) && in->f3 == 1U &&
                    (in->insn >> 26) == 0U &&
                    ((in->insn >> 20) & (w ? 31U : 63U)) == sh)
                    j = k;
                break;
            }
            if (jit_reads_gpr(in, tmp)) break;
            if (jit_state_observing(in) || !jit_pure_alu(in)) break;
        }
        if (j < 0) continue;
        const jit_insn_t *sh1 = &insns[j];
        if (skip[j] || rot[j].valid || notf[j].valid || bf[j].valid) continue;
        unsigned src = sh1->rs1;
        bool ok = true;
        for (unsigned t = (unsigned)j + 1U; t < i; ++t) {
            const jit_insn_t *mid = &insns[t];
            if (jit_state_observing(mid) || !jit_pure_alu(mid)) { ok = false; break; }
            if (jit_reads_gpr(mid, tmp) || jit_writes_gpr(mid, tmp) ||
                jit_writes_gpr(mid, src)) { ok = false; break; }
        }
        if (!ok) continue;
        if (tmp != sh2->rd && !jit_reg_dead_after(insns, count, i + 1U, tmp)) continue;
        skip[j] = 1U;
        extf[i].valid = 1U;
        extf[i].src = (uint8_t)src;
        extf[i].width = (uint8_t)width;
        extf[i].arith = arith ? 1U : 0U;
    }
}

/* Fold MUL/MULW(t, a, b) + ADD/ADDW(rd, acc, t) into MADD when t is dead. */
static inline void jit_find_madd_fuses(const jit_insn_t *insns, unsigned count,
                                       uint8_t *skip, const jit_rot_fuse_t *rot,
                                       const jit_not_fuse_t *notf, const jit_addr_fuse_t *af,
                                       jit_madd_fuse_t *madd) {
    for (unsigned i = 0U; i < count; ++i) {
        const jit_insn_t *add = &insns[i];
        bool w = (add->opcode == 0x3BU);
        if (add->ikind != IKIND_INLINE ||
            (add->opcode != 0x33U && add->opcode != 0x3BU) ||
            add->f3 != 0U || add->f7 != 0U || add->rd == 0U ||
            skip[i] || rot[i].valid || notf[i].valid || af[i].valid) continue;
        for (int side = 0; side < 2; ++side) {
            unsigned t = side ? add->rs2 : add->rs1;
            unsigned acc = side ? add->rs1 : add->rs2;
            if (t == 0U || t == acc) continue;
            int j = -1;
            for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (jit_writes_gpr(in, t)) {
                    if (in->opcode == (w ? 0x3BU : 0x33U)) j = k;
                    break;
                }
                if (jit_reads_gpr(in, t)) break;
                if (jit_state_observing(in) || !jit_pure_alu(in)) break;
            }
            if (j < 0) continue;
            const jit_insn_t *mul = &insns[j];
            if (mul->opcode != (w ? 0x3BU : 0x33U) || mul->f3 != 0U || mul->f7 != 1U ||
                mul->rd != t || skip[j] || rot[j].valid || notf[j].valid || af[j].valid)
                continue;
            bool ok = true;
            for (unsigned t2 = (unsigned)j + 1U; t2 < i; ++t2) {
                const jit_insn_t *mid = &insns[t2];
                if (jit_writes_gpr(mid, mul->rs1) || jit_writes_gpr(mid, mul->rs2)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) continue;
            if (add->rd != t && !jit_reg_dead_after(insns, count, i + 1U, t)) continue;
            skip[j] = 1U;
            madd[i].valid = 1U;
            madd[i].a = mul->rs1;
            madd[i].b = mul->rs2;
            madd[i].acc = (uint8_t)acc;
            madd[i].w = w ? 1U : 0U;
            break;
        }
    }
}

/* Coalesce contiguous same-base integer GPR loads (e.g. struct multi-field reads
 * `lw a5,12(a7); lw t4,8(a7); ld a7,0(a7)` and function epilogue restores
 * `ld ra,40(sp); ld s0,32(sp); ...`) whose combined byte span fits < 4096B. */
static inline void jit_find_load_bursts(const jit_insn_t *insns, unsigned count,
                                        const uint8_t *skip, jit_load_burst_t *burst) {
    unsigned i = 0U;
    while (i + 1U < count) {
        const jit_insn_t *h = &insns[i];
        if (skip[i] == 1U || h->ikind != IKIND_INLINE || h->opcode != 0x03U ||
            h->rs1 == 0U || h->rd == h->rs1) {
            i++;
            continue;
        }
        uint8_t base = h->rs1;
        int32_t d0 = jit_imm_i(h->insn);
        int32_t w0 = (h->f3 == 0U || h->f3 == 4U) ? 1 :
                     (h->f3 == 1U || h->f3 == 5U) ? 2 :
                     (h->f3 == 2U || h->f3 == 6U) ? 4 : 8;
        int32_t min_off = d0;
        int32_t max_last = d0 + w0 - 1;
        unsigned len = 1U;
        while (i + len < count && len < 12U) {
            const jit_insn_t *nx = &insns[i + len];
            if (skip[i + len] == 1U || nx->ikind != IKIND_INLINE ||
                nx->opcode != 0x03U || nx->rs1 != base) {
                break;
            }
            int32_t dk = jit_imm_i(nx->insn);
            int32_t wk = (nx->f3 == 0U || nx->f3 == 4U) ? 1 :
                         (nx->f3 == 1U || nx->f3 == 5U) ? 2 :
                         (nx->f3 == 2U || nx->f3 == 6U) ? 4 : 8;
            int32_t nmin = (dk < min_off) ? dk : min_off;
            int32_t nmax = (dk + wk - 1 > max_last) ? (dk + wk - 1) : max_last;
            if ((nmax - nmin) >= 4096) {
                break;
            }
            min_off = nmin;
            max_last = nmax;
            len++;
            /* If this load overwrites `base` (e.g. `ld a7, 0(a7)`), it MUST be the last in the burst! */
            if (nx->rd == base) {
                break;
            }
        }
        if (len >= 2U) {
            burst[i].len = (uint8_t)len;
            burst[i].base = base;
            burst[i].min_off = (int16_t)min_off;
            burst[i].span = (uint16_t)(max_last - min_off + 1);
            for (unsigned m = 1U; m < len; ++m) {
                burst[i + m].member = 1U;
            }
            i += len;
        } else {
            i++;
        }
    }
}

static const jit_opt_plan_t k_jit_empty_opt_plan;

/* Execute the Pass-1.5 architecture-independent optimization pipeline with
 * single-pass instruction trait gating so cold basic blocks without candidate
 * opcodes pay zero disjoint-array memset or O(N*W) scan overhead. */
static inline void jit_build_opt_plan(const jit_insn_t *insns, unsigned count,
                                      const jit_target_caps_t *caps,
                                      bool lazy_traps, bool tier0,
                                      jit_opt_plan_t *plan) {
    plan->load_clobber_mask = 0U;
    plan->has_s32 = false;
    plan->has_omit_ext = false;
    plan->has_skip = false;
    plan->has_rot = false;
    plan->has_notf = false;
    plan->has_af = false;
    plan->has_bf = false;
    plan->has_extf = false;
    plan->has_madd = false;
    plan->has_burst = false;
    plan->has_any_superop = false;

    unsigned n_imm_shifts = 0U;
    unsigned n_loads = 0U;
    bool has_w_prod = false;
    bool has_not = false;
    bool has_mul = false;

    for (unsigned k = 0U; k < count; ++k) {
        const jit_insn_t *in = &insns[k];
        uint8_t op = in->opcode;
        if (op == 0x03U) {
            n_loads++;
            if (in->rd != 0U) {
                plan->load_clobber_mask |= (1U << in->rd);
            }
        } else if (op == 0x13U) {
            if (in->f3 == 1U || in->f3 == 5U) {
                n_imm_shifts++;
            } else if (in->f3 == 4U && (in->insn >> 20) == 0xFFFU) {
                has_not = true;
            }
        } else if (op == 0x1BU) {
            has_w_prod = true;
            if (in->f3 == 1U || in->f3 == 5U) {
                n_imm_shifts++;
            }
        } else if (op == 0x3BU) {
            has_w_prod = true;
            if (in->f7 == 0x01U && in->f3 == 0U) {
                has_mul = true;
            }
        } else if (op == 0x33U) {
            if (in->f7 == 0x01U && in->f3 == 0U) {
                has_mul = true;
            }
        } else if (op == 0x37U) {
            has_w_prod = true;
        }
    }

    if (tier0 || count == 0U) {
        return;
    }

    if (lazy_traps) {
        jit_compute_s32_domain(insns, count, plan->s32_before);
        plan->has_s32 = true;
    }
    if (lazy_traps || has_w_prod || n_imm_shifts >= 2U) {
        memset(plan->omit_ext, 0, count);
        plan->has_omit_ext = true;
        if (lazy_traps || has_w_prod) {
            jit_analyze_upper32(insns, count, plan->omit_ext, lazy_traps,
                                lazy_traps ? plan->s32_before : NULL);
        }
    }

    bool want_superop = (n_imm_shifts >= 1U) || has_not || (caps->has_int_madd && has_mul);
    if (want_superop && count >= 2U) {
        memset(plan->skip, 0, count);
        plan->has_skip = true;

        const jit_rot_fuse_t *rot_view = k_jit_empty_opt_plan.rot;
        const jit_not_fuse_t *not_view = k_jit_empty_opt_plan.notf;
        const jit_addr_fuse_t *af_view = k_jit_empty_opt_plan.af;
        const jit_bf_fuse_t *bf_view = k_jit_empty_opt_plan.bf;

        if (caps->has_ror && n_imm_shifts >= 2U && count >= 3U) {
            memset(plan->rot, 0, count * sizeof(plan->rot[0]));
            jit_find_rotates(insns, count, plan->skip, plan->rot);
            plan->has_rot = true;
            plan->has_any_superop = true;
            rot_view = plan->rot;
        }
        if (caps->not_combine_mask != 0U && has_not) {
            memset(plan->notf, 0, count * sizeof(plan->notf[0]));
            jit_find_not_fuses(insns, count, caps->not_combine_mask,
                               plan->skip, rot_view, plan->notf);
            plan->has_notf = true;
            plan->has_any_superop = true;
            not_view = plan->notf;
        }
        if (caps->has_addr_zext && n_imm_shifts >= 2U && count >= 3U) {
            memset(plan->af, 0, count * sizeof(plan->af[0]));
            jit_find_addr_fuses(insns, count, caps->max_addr_zext_shift,
                                plan->skip, rot_view, not_view,
                                plan->omit_ext, plan->af);
            plan->has_af = true;
            plan->has_any_superop = true;
            af_view = plan->af;
        }
        if (caps->has_bitfield_extract && n_imm_shifts >= 1U) {
            memset(plan->bf, 0, count * sizeof(plan->bf[0]));
            jit_find_bitfield_fuses(insns, count, plan->skip, rot_view,
                                    not_view, plan->bf);
            plan->has_bf = true;
            plan->has_any_superop = true;
            bf_view = plan->bf;
        }
        if ((caps->ext_zero_mask != 0ULL || caps->ext_sign_mask != 0ULL) &&
            n_imm_shifts >= 2U) {
            memset(plan->extf, 0, count * sizeof(plan->extf[0]));
            jit_find_ext_fuses(insns, count, caps->ext_zero_mask, caps->ext_sign_mask,
                               plan->skip, rot_view, not_view, bf_view, plan->extf);
            plan->has_extf = true;
            plan->has_any_superop = true;
        }
        if (caps->has_int_madd && has_mul) {
            memset(plan->madd, 0, count * sizeof(plan->madd[0]));
            jit_find_madd_fuses(insns, count, plan->skip, rot_view,
                                not_view, af_view, plan->madd);
            plan->has_madd = true;
            plan->has_any_superop = true;
        }
    }

    if (caps->has_load_burst && n_loads >= 2U) {
        memset(plan->burst, 0, count * sizeof(plan->burst[0]));
        const uint8_t *skip_view = plan->has_skip ? plan->skip : k_jit_empty_opt_plan.skip;
        jit_find_load_bursts(insns, count, skip_view, plan->burst);
        plan->has_burst = true;
    }
}

static inline bool jit_opt_insn_has_superop(const jit_opt_plan_t *plan, unsigned idx) {
    if (!plan->has_any_superop) return false;
    return (plan->has_skip && plan->skip[idx] != 0U) ||
           (plan->has_rot  && plan->rot[idx].valid) ||
           (plan->has_notf && plan->notf[idx].valid) ||
           (plan->has_af   && plan->af[idx].valid) ||
           (plan->has_bf   && plan->bf[idx].valid) ||
           (plan->has_extf && plan->extf[idx].valid) ||
           (plan->has_madd && plan->madd[idx].valid);
}

#endif /* OCRISCV_JIT_OPT_COMMON_H */

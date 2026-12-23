/* RISC-V 64 RVV 1.0 Vector Execution Unit (VLEN=128, ELEN=64). */
#ifndef AEROVM_RV64_RVV_H
#define AEROVM_RV64_RVV_H

#include "guest/riscv64/rv64_rvv_mem_int.h"
#include "guest/riscv64/rv64_rvv_fp.h"

static bool execute_op_v(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
    aerovm_note_state_dirty(ctx, RV_STATE_DIRTY_VEC | RV_STATE_DIRTY_FP);
    if (!csr_is_vector_enabled(ctx)) goto illegal;
    uint32_t f3 = (insn >> 12) & 0x7U;
    uint32_t vd = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t vs2 = (insn >> 20) & 0x1FU;

    /* Configuration: vsetvli / vsetivli / vsetvl */
    if (f3 == 7U) {
        bool is_imm_avl = false;
        uint64_t new_vtype = 0ULL;
        if ((insn & 0x80000000U) == 0U) {
            new_vtype = (uint64_t)((insn >> 20) & 0x7FFU);
        } else if ((insn & 0xC0000000U) == 0xC0000000U) {
            is_imm_avl = true;
            new_vtype = (uint64_t)((insn >> 20) & 0x3FFU);
        } else if ((insn >> 25) == 0x40U) {
            new_vtype = ctx->regs[vs2];
        } else {
            goto illegal;
        }
        uint32_t sew_s = 0U, vlmax = 0U, nreg = 0U;
        int32_t lmul_s = 0;
        if (!vec_decode_vtype(new_vtype, &sew_s, &lmul_s, &vlmax, &nreg)) {
            ctx->vtype = RV_VTYPE_VILL;
            ctx->vl = 0ULL;
            ctx->vstart = 0ULL;
            if (vd != 0U) ctx->regs[vd] = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        uint64_t new_vl;
        if (is_imm_avl) {
            uint64_t avl = (uint64_t)rs1;
            new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
        } else if (rs1 != 0U) {
            uint64_t avl = ctx->regs[rs1];
            new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
        } else if (vd != 0U) {
            new_vl = (uint64_t)vlmax;
        } else {
            uint32_t old_sew = 0U, old_vlmax = 0U, old_nreg = 0U;
            int32_t old_lmul = 0;
            if (!vec_decode_vtype(ctx->vtype, &old_sew, &old_lmul, &old_vlmax, &old_nreg) || old_vlmax != vlmax) {
                ctx->vtype = RV_VTYPE_VILL;
                ctx->vl = 0ULL;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            new_vl = (ctx->vl > (uint64_t)vlmax) ? (uint64_t)vlmax : ctx->vl;
        }
        ctx->vtype = new_vtype & 0xFFULL;
        ctx->vl = new_vl;
        ctx->vstart = 0ULL;
        if (vd != 0U) ctx->regs[vd] = new_vl;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    bool vm = ((insn >> 25) & 0x1U) != 0U;
    uint32_t f6 = (insn >> 26) & 0x3FU;

    /* Whole-register move (vmv1r/2r/4r/8r.v) — ignores vill & vl! */
    if (f3 == 3U && f6 == 0x27U && vm) {
        uint32_t nreg = rs1 + 1U;
        if ((nreg != 1U && nreg != 2U && nreg != 4U && nreg != 8U) ||
            !vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg)) {
            goto illegal;
        }
        if (vd != vs2) {
            memmove(&ctx->vregs[vd << 1], &ctx->vregs[vs2 << 1], (size_t)nreg * 16U);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    uint32_t sew_shift = 0U, vlmax = 0U, nreg = 0U;
    int32_t lmul_s = 0;
    if (!vec_decode_vtype(ctx->vtype, &sew_shift, &lmul_s, &vlmax, &nreg)) goto illegal;
    uint32_t sew_bytes = 1U << sew_shift;
    uint32_t sew_bits = sew_bytes << 3;
    uint32_t vl = (ctx->vl > (uint64_t)vlmax) ? vlmax : (uint32_t)ctx->vl;
    uint32_t vstart = (uint32_t)ctx->vstart;

    /* OPFVV (1), OPFVF (5) */
    if (f3 == 1U || f3 == 5U) {
        return execute_op_f(ctx, insn, f3 == 5U, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes,
                            lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
    }

    /* OPIVV (0), OPIVI (3), OPIVX (4) */
    if (f3 == 0U || f3 == 3U || f3 == 4U) {
        bool is_vv = (f3 == 0U);
        bool is_vi = (f3 == 3U);
        bool is_vx = (f3 == 4U);
        uint64_t simm5 = (uint64_t)(int64_t)sign_extend32(rs1, 5);
        uint64_t uimm5 = (uint64_t)rs1;
        uint64_t scalar = is_vx ? ctx->regs[rs1] : simm5;
        uint64_t sh_scalar = is_vx ? ctx->regs[rs1] : uimm5;

        /* Widening integer reductions (OPIVV only): vwredsumu.vs (0x30), vwredsum.vs (0x31) */
        if (is_vv && (f6 == 0x30U || f6 == 0x31U)) {
            if (sew_shift > 2U || vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
            if (vl > 0U) {
                uint32_t wide_bytes = sew_bytes << 1;
                uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, wide_bytes);
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t elem = (f6 == 0x30U)
                        ? vec_get_elem_u(ctx, vs2, i, sew_bytes)
                        : (uint64_t)vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    acc = vec_mask_sew(acc + elem, wide_bytes);
                }
                vec_set_elem(ctx, vd, 0U, wide_bytes, acc);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x2CU || f6 == 0x2DU || f6 == 0x2EU || f6 == 0x2FU) { /* vnsrl / vnsra / vnclipu / vnclip */
            uint32_t wide_shift = sew_shift + 1U;
            int32_t wide_lmul = lmul_s + 1;
            if (wide_shift > 3U || wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            uint32_t wide_bytes = 1U << wide_shift;
            uint32_t wide_mask = (wide_bytes << 3) - 1U;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, wide_nreg) ||
                (is_vv && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) goto illegal;
            uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
            uint64_t max_u = (1ULL << sew_bits) - 1ULL;
            int64_t min_s = -(1LL << (sew_bits - 1U));
            int64_t max_s = (1LL << (sew_bits - 1U)) - 1LL;
            bool sat = false;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & wide_mask);
                uint64_t res;
                if (f6 == 0x2CU) {
                    res = vec_get_elem_u(ctx, vs2, i, wide_bytes) >> sh;
                } else if (f6 == 0x2DU) {
                    res = (uint64_t)(vec_get_elem_s(ctx, vs2, i, wide_bytes) >> sh);
                } else if (f6 == 0x2EU) { /* vnclipu */
                    uint64_t a_u = vec_get_elem_u(ctx, vs2, i, wide_bytes);
                    uint64_t v = (sh == 0U) ? a_u : ((a_u >> sh) + vec_vxrm_round_u64(a_u, sh, vxrm));
                    if (v > max_u) { res = max_u; sat = true; }
                    else { res = v; }
                } else { /* 0x2FU: vnclip */
                    int64_t a_s = vec_get_elem_s(ctx, vs2, i, wide_bytes);
                    int64_t v = (sh == 0U) ? a_s : ((a_s >> sh) + (int64_t)vec_vxrm_round_u64((uint64_t)a_s, sh, vxrm));
                    if (v > max_s) { res = (uint64_t)max_s; sat = true; }
                    else if (v < min_s) { res = (uint64_t)min_s; sat = true; }
                    else { res = (uint64_t)v; }
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            if (sat) ctx->vcsr |= 1U;
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if ((f6 >= 0x18U && f6 <= 0x1FU) || f6 == 0x11U || f6 == 0x13U) {
            if ((f6 == 0x1AU || f6 == 0x1BU || f6 == 0x13U) && is_vi) goto illegal;
            if ((f6 == 0x1EU || f6 == 0x1FU) && is_vv) goto illegal;
            if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
            uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
            for (uint32_t i = vstart; i < vl; i++) {
                if (f6 != 0x11U && f6 != 0x13U && !vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                int64_t a_s = vec_sign_extend(a_u, sew_bytes);
                uint64_t b_u = vec_mask_sew(is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar, sew_bytes);
                int64_t b_s = vec_sign_extend(b_u, sew_bytes);
                bool bit = false;
                switch (f6) {
                    case 0x11U: bit = vec_add_carry(a_u, b_u, vm ? 0ULL : (vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL), sew_bytes); break;
                    case 0x13U: bit = vec_sub_borrow(a_u, b_u, vm ? 0ULL : (vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL)); break;
                    case 0x18U: bit = (a_u == b_u); break;
                    case 0x19U: bit = (a_u != b_u); break;
                    case 0x1AU: bit = (a_u < b_u); break;
                    case 0x1BU: bit = (a_s < b_s); break;
                    case 0x1CU: bit = (a_u <= b_u); break;
                    case 0x1DU: bit = (a_s <= b_s); break;
                    case 0x1EU: bit = (a_u > b_u); break;
                    case 0x1FU: bit = (a_s > b_s); break;
                    default: goto illegal;
                }
                vec_set_mask_bit(dst_mask, i, bit);
            }
            ctx->vregs[vd << 1] = dst_mask[0];
            ctx->vregs[(vd << 1) + 1] = dst_mask[1];
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (!vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;

        if (f6 == 0x17U) { /* vmv.v.* / vmerge.* */
            uint64_t out[16];
            if (vm) {
                if (vs2 != 0U || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    uint64_t val = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else {
                if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    uint64_t val = vec_get_mask_bit(ctx, 0U, i)
                        ? (is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar)
                        : vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x10U || f6 == 0x12U) { /* vadc / vsbc */
            if (vm || (f6 == 0x12U && is_vi) || !vec_aligned_group(vs2, nreg) ||
                (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                uint64_t a = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                uint64_t b = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar;
                uint64_t c = vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL;
                vec_buf_set_elem(out, i, sew_bytes, (f6 == 0x10U) ? (a + b + c) : (a - b - c));
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x0CU || f6 == 0x0EU || f6 == 0x0FU) { /* vrgather / vslideup / vslidedown */
            if (!vec_aligned_group(vs2, nreg)) goto illegal;
            uint64_t out[16];
            if (f6 == 0x0CU) {
                if (is_vv && !vec_aligned_group(rs1, nreg)) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t idx = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar;
                    uint64_t val = (idx < (uint64_t)vlmax) ? vec_get_elem_u(ctx, vs2, (uint32_t)idx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else if (f6 == 0x0EU && is_vv) {
                int32_t idx_emul = lmul_s + 1 - (int32_t)sew_shift;
                if (idx_emul < -3 || idx_emul > 3) goto illegal;
                uint32_t idx_nreg = (idx_emul > 0) ? (1U << (uint32_t)idx_emul) : 1U;
                if (!vec_aligned_group(rs1, idx_nreg)) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t idx = vec_get_elem_u(ctx, rs1, i, 2U);
                    uint64_t val = (idx < (uint64_t)vlmax) ? vec_get_elem_u(ctx, vs2, (uint32_t)idx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else if (f6 == 0x0EU) { /* vslideup */
                uint64_t off = sh_scalar;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                uint32_t start = (off > (uint64_t)vstart) ? ((off < (uint64_t)vl) ? (uint32_t)off : vl) : vstart;
                for (uint32_t i = start; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, vec_get_elem_u(ctx, vs2, i - (uint32_t)off, sew_bytes));
                }
            } else { /* vslidedown */
                if (is_vv) goto illegal;
                uint64_t off = sh_scalar;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t sidx = (uint64_t)i + off;
                    uint64_t val = (sidx < (uint64_t)vlmax && sidx >= (uint64_t)i)
                        ? vec_get_elem_u(ctx, vs2, (uint32_t)sidx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
        if ((f6 == 0x02U || f6 == 0x04U || f6 == 0x05U || f6 == 0x06U || f6 == 0x07U ||
             f6 == 0x22U || f6 == 0x23U || f6 == 0x27U) && is_vi) goto illegal;
        if (f6 == 0x03U && is_vv) goto illegal;
        if (f6 != 0x00U && f6 != 0x02U && f6 != 0x03U && f6 != 0x04U && f6 != 0x05U && f6 != 0x06U &&
            f6 != 0x07U && f6 != 0x09U && f6 != 0x0AU && f6 != 0x0BU &&
            f6 != 0x20U && f6 != 0x21U && f6 != 0x22U && f6 != 0x23U && f6 != 0x25U &&
            f6 != 0x27U && f6 != 0x28U && f6 != 0x29U && f6 != 0x2AU && f6 != 0x2BU) {
            goto illegal;
        }
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        uint32_t sh_mask = sew_bits - 1U;
        uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
        uint64_t max_u = (sew_bits == 64U) ? UINT64_MAX : ((1ULL << sew_bits) - 1ULL);
        int64_t min_s = (sew_bits == 64U) ? INT64_MIN : -(1LL << (sew_bits - 1U));
        int64_t max_s = (sew_bits == 64U) ? INT64_MAX : ((1LL << (sew_bits - 1U)) - 1LL);
        bool sat = false;
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
            int64_t a_s = vec_sign_extend(a_u, sew_bytes);
            uint64_t b_u = vec_mask_sew(is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar, sew_bytes);
            int64_t b_s = vec_sign_extend(b_u, sew_bytes);
            uint64_t res = 0ULL;
            switch (f6) {
                case 0x00U: res = a_u + b_u; break;
                case 0x02U: res = a_u - b_u; break;
                case 0x03U: res = b_u - a_u; break;
                case 0x04U: res = (a_u < b_u) ? a_u : b_u; break;
                case 0x05U: res = (a_s < b_s) ? (uint64_t)a_s : (uint64_t)b_s; break;
                case 0x06U: res = (a_u > b_u) ? a_u : b_u; break;
                case 0x07U: res = (a_s > b_s) ? (uint64_t)a_s : (uint64_t)b_s; break;
                case 0x09U: res = a_u & b_u; break;
                case 0x0AU: res = a_u | b_u; break;
                case 0x0BU: res = a_u ^ b_u; break;
                case 0x20U: { /* vsaddu */
                    if (a_u > max_u - b_u) { res = max_u; sat = true; }
                    else { res = a_u + b_u; }
                    break;
                }
                case 0x21U: { /* vsadd */
                    if (sew_bits < 64U) {
                        int64_t sum = a_s + b_s;
                        if (sum > max_s) { res = (uint64_t)max_s; sat = true; }
                        else if (sum < min_s) { res = (uint64_t)min_s; sat = true; }
                        else { res = (uint64_t)sum; }
                    } else {
                        int64_t sum = (int64_t)((uint64_t)a_s + (uint64_t)b_s);
                        if (((a_s ^ sum) & (b_s ^ sum)) < 0) {
                            res = (a_s < 0) ? (uint64_t)INT64_MIN : (uint64_t)INT64_MAX;
                            sat = true;
                        } else {
                            res = (uint64_t)sum;
                        }
                    }
                    break;
                }
                case 0x22U: { /* vssubu */
                    if (a_u < b_u) { res = 0ULL; sat = true; }
                    else { res = a_u - b_u; }
                    break;
                }
                case 0x23U: { /* vssub */
                    if (sew_bits < 64U) {
                        int64_t diff = a_s - b_s;
                        if (diff > max_s) { res = (uint64_t)max_s; sat = true; }
                        else if (diff < min_s) { res = (uint64_t)min_s; sat = true; }
                        else { res = (uint64_t)diff; }
                    } else {
                        int64_t diff = (int64_t)((uint64_t)a_s - (uint64_t)b_s);
                        if (((a_s ^ b_s) & (a_s ^ diff)) < 0) {
                            res = (a_s < 0) ? (uint64_t)INT64_MIN : (uint64_t)INT64_MAX;
                            sat = true;
                        } else {
                            res = (uint64_t)diff;
                        }
                    }
                    break;
                }
                case 0x25U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = a_u << sh;
                    break;
                }
                case 0x27U: { /* vsmul */
                    if (a_s == min_s && b_s == min_s) {
                        res = (uint64_t)max_s;
                        sat = true;
                    } else if (sew_bits < 64U) {
                        int64_t p = a_s * b_s;
                        uint32_t d = sew_bits - 1U;
                        res = (uint64_t)(p >> d) + vec_vxrm_round_u64((uint64_t)p, d, vxrm);
                    } else {
                        __int128 p = (__int128)a_s * (__int128)b_s;
                        uint64_t lo = (uint64_t)p;
                        uint64_t q = (uint64_t)((unsigned __int128)p >> 63);
                        uint64_t vd1 = (lo >> 62) & 1ULL;
                        uint64_t vd0 = (lo >> 63) & 1ULL;
                        bool sticky = (lo & ((1ULL << 62) - 1ULL)) != 0ULL;
                        res = q + vec_vxrm_round_bits(vd0, vd1, sticky, vxrm);
                    }
                    break;
                }
                case 0x28U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = a_u >> sh;
                    break;
                }
                case 0x29U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (uint64_t)(a_s >> sh);
                    break;
                }
                case 0x2AU: { /* vssrl */
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (sh == 0U) ? a_u : ((a_u >> sh) + vec_vxrm_round_u64(a_u, sh, vxrm));
                    break;
                }
                case 0x2BU: { /* vssra */
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (sh == 0U) ? (uint64_t)a_s : ((uint64_t)(a_s >> sh) + vec_vxrm_round_u64((uint64_t)a_s, sh, vxrm));
                    break;
                }
                default: goto illegal;
            }
            vec_buf_set_elem(out, i, sew_bytes, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        if (sat) ctx->vcsr |= 1U;
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* OPMVV (2) */
    if (f3 == 2U) {
        if (f6 >= 0x18U && f6 <= 0x1FU) { /* Mask logical */
            if (!vm) goto illegal;
            uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
            for (uint32_t i = vstart; i < vl; i++) {
                bool a = vec_get_mask_bit(ctx, vs2, i);
                bool b = vec_get_mask_bit(ctx, rs1, i);
                bool r = false;
                switch (f6) {
                    case 0x18U: r = a && !b; break;
                    case 0x19U: r = a && b; break;
                    case 0x1AU: r = a || b; break;
                    case 0x1BU: r = a ^ b; break;
                    case 0x1CU: r = a || !b; break;
                    case 0x1DU: r = !(a && b); break;
                    case 0x1EU: r = !(a || b); break;
                    default:    r = !(a ^ b); break;
                }
                vec_set_mask_bit(dst_mask, i, r);
            }
            ctx->vregs[vd << 1] = dst_mask[0];
            ctx->vregs[(vd << 1) + 1] = dst_mask[1];
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x10U) { /* vmv.x.s, vcpop.m, vfirst.m */
            if (rs1 == 0x00U) {
                if (!vm) goto illegal;
                if (vd != 0U) ctx->regs[vd] = (uint64_t)vec_get_elem_s(ctx, vs2, 0U, sew_bytes);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x10U) {
                if (vstart != 0U) goto illegal;
                uint64_t cnt = 0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if ((vm || vec_get_mask_bit(ctx, 0U, i)) && vec_get_mask_bit(ctx, vs2, i)) cnt++;
                }
                if (vd != 0U) ctx->regs[vd] = cnt;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x11U) {
                if (vstart != 0U) goto illegal;
                uint64_t first = ~0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if ((vm || vec_get_mask_bit(ctx, 0U, i)) && vec_get_mask_bit(ctx, vs2, i)) {
                        first = (uint64_t)i;
                        break;
                    }
                }
                if (vd != 0U) ctx->regs[vd] = first;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            goto illegal;
        }

        if (f6 == 0x14U) { /* vmsbf.m, vmsof.m, vmsif.m, viota.m, vid.v */
            if (rs1 == 0x01U || rs1 == 0x02U || rs1 == 0x03U) {
                if (vstart != 0U || vd == vs2 || (!vm && vd == 0U)) goto illegal;
                uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
                bool seen = false;
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    bool sb = vec_get_mask_bit(ctx, vs2, i);
                    bool ob = false;
                    if (!seen) {
                        if (sb) {
                            seen = true;
                            ob = (rs1 == 0x02U || rs1 == 0x03U);
                        } else {
                            ob = (rs1 == 0x01U || rs1 == 0x03U);
                        }
                    }
                    vec_set_mask_bit(dst_mask, i, ob);
                }
                ctx->vregs[vd << 1] = dst_mask[0];
                ctx->vregs[(vd << 1) + 1] = dst_mask[1];
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x10U) { /* viota.m */
                if (vstart != 0U || !vec_aligned_group(vd, nreg) || (!vm && vd == 0U) ||
                    vec_ranges_overlap(vd, nreg, vs2, 1U)) goto illegal;
                uint64_t out[16];
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                uint64_t acc = 0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, acc);
                    if (vec_get_mask_bit(ctx, vs2, i)) acc++;
                }
                memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x11U) { /* vid.v */
                if (vs2 != 0U || !vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;
                uint64_t out[16];
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, (uint64_t)i);
                }
                memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            goto illegal;
        }

        if (f6 == 0x12U) { /* vzext / vsext */
            uint32_t delta = 0U;
            bool is_signed = false;
            if (rs1 == 0x02U)      { delta = 3U; is_signed = false; }
            else if (rs1 == 0x03U) { delta = 3U; is_signed = true; }
            else if (rs1 == 0x04U) { delta = 2U; is_signed = false; }
            else if (rs1 == 0x05U) { delta = 2U; is_signed = true; }
            else if (rs1 == 0x06U) { delta = 1U; is_signed = false; }
            else if (rs1 == 0x07U) { delta = 1U; is_signed = true; }
            else goto illegal;
            if (sew_shift < delta || (lmul_s - (int32_t)delta) < -3) goto illegal;
            uint32_t src_bytes = 1U << (sew_shift - delta);
            int32_t src_lmul = lmul_s - (int32_t)delta;
            uint32_t src_nreg = (src_lmul > 0) ? (1U << (uint32_t)src_lmul) : 1U;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, src_nreg) || (!vm && vd == 0U)) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t v = is_signed ? (uint64_t)vec_get_elem_s(ctx, vs2, i, src_bytes)
                                       : vec_get_elem_u(ctx, vs2, i, src_bytes);
                vec_buf_set_elem(out, i, sew_bytes, v);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x17U) { /* vcompress.vm */
            if (!vm || vstart != 0U || !vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg)) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            uint32_t di = 0U;
            for (uint32_t i = 0U; i < vl; i++) {
                if (vec_get_mask_bit(ctx, rs1, i)) {
                    vec_buf_set_elem(out, di++, sew_bytes, vec_get_elem_u(ctx, vs2, i, sew_bytes));
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 <= 0x07U) { /* Single-width integer reductions */
            if (vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
            if (vl > 0U) {
                uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, sew_bytes);
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t elem = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    switch (f6) {
                        case 0x00U: acc = vec_mask_sew(acc + elem, sew_bytes); break;
                        case 0x01U: acc &= elem; break;
                        case 0x02U: acc |= elem; break;
                        case 0x03U: acc ^= elem; break;
                        case 0x04U: if (elem < acc) acc = elem; break;
                        case 0x05U: if (vec_sign_extend(elem, sew_bytes) < vec_sign_extend(acc, sew_bytes)) acc = elem; break;
                        case 0x06U: if (elem > acc) acc = elem; break;
                        case 0x07U: if (vec_sign_extend(elem, sew_bytes) > vec_sign_extend(acc, sew_bytes)) acc = elem; break;
                        default: goto illegal;
                    }
                }
                vec_set_elem(ctx, vd, 0U, sew_bytes, acc);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 >= 0x08U && f6 <= 0x0BU) { /* vaaddu, vaadd, vasubu, vasub */
            return execute_vec_avg(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_bytes, nreg, vl, vstart, trap_cause, trap_tval);
        }

        if (f6 >= 0x20U && f6 <= 0x2FU) {
            return execute_vec_muldiv_macc(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_bytes, sew_bits, nreg, vl, vstart, trap_cause, trap_tval);
        }
        if (f6 >= 0x30U && f6 <= 0x3FU) {
            return execute_vec_widening(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes, lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
        }
        goto illegal;
    }

    /* OPMVX (6) */
    if (f3 == 6U) {
        if (f6 >= 0x08U && f6 <= 0x0BU) { /* vaaddu.vx, vaadd.vx, vasubu.vx, vasub.vx */
            return execute_vec_avg(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_bytes, nreg, vl, vstart, trap_cause, trap_tval);
        }
        if (f6 == 0x10U) { /* vmv.s.x */
            if (!vm || vs2 != 0U) goto illegal;
            if (vl > 0U && vstart == 0U) {
                vec_set_elem(ctx, vd, 0U, sew_bytes, ctx->regs[rs1]);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (f6 == 0x0EU || f6 == 0x0FU) { /* vslide1up / vslide1down */
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint64_t x_val = ctx->regs[rs1];
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t v = (f6 == 0x0EU)
                    ? ((i == 0U) ? x_val : vec_get_elem_u(ctx, vs2, i - 1U, sew_bytes))
                    : ((i == vl - 1U) ? x_val : vec_get_elem_u(ctx, vs2, i + 1U, sew_bytes));
                vec_buf_set_elem(out, i, sew_bytes, v);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (f6 >= 0x20U && f6 <= 0x2FU) {
            return execute_vec_muldiv_macc(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_bytes, sew_bits, nreg, vl, vstart, trap_cause, trap_tval);
        }
        if (f6 >= 0x30U && f6 <= 0x3FU) {
            return execute_vec_widening(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes, lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
        }
        goto illegal;
    }

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}


#include "guest/riscv64/rv64_exec.h"

#endif /* AEROVM_RV64_RVV_H */

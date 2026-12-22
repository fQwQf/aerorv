/* VLEN=128 fits one Q register. Guard speculative VTYPE against live
 * state: unlike privilege and FS/VS, VTYPE is not part of the TB key. */
static void vec_dirty(a64_t *b) {
    a64_mark_state_dirty(b, RV_STATE_DIRTY_VEC);
    ld(b, 4, CPU_OFF(mstatus));
    imm(b, 5, RV_MSTATUS_VS_DIRTY | RV_MSTATUS_SD);
    rrr(b, 0xaa000000, 4, 4, 5);
    st(b, 4, CPU_OFF(mstatus));
}
static void qmem(a64_t *b, bool load, int reg, int base, unsigned index) {
    rr(b, (load ? 0x3dc00000 : 0x3d800000) | (index << 10), reg, base);
}
static void vec_ldr_x(a64_t *b, int rt, int rn, unsigned off) {
    assert((off & 7U) == 0U && (off >> 3) < 4096U);
    word(b, 0xf9400000U | ((off >> 3) << 10) | ((uint32_t)rn << 5) | (uint32_t)rt);
}
static void vec_str_x(a64_t *b, int rt, int rn, unsigned off) {
    assert((off & 7U) == 0U && (off >> 3) < 4096U);
    word(b, 0xf9000000U | ((off >> 3) << 10) | ((uint32_t)rn << 5) | (uint32_t)rt);
}
static void vec_pack_mask_q(a64_t *b, uint32_t sew) {
    /* Pack lane compare result in v0 into bitmask in x3 (bits 0..elems-1). */
    if (sew == 0U) {
        imm(b, 0, 0x8040201008040201ULL);
        word(b, 0x4e000c00U | (8U << 16) | (0U << 5) | 2U); /* dup v2.2d, x0 */
        word(b, 0x4e221c00U); /* and v0.16b, v0.16b, v2.16b */
        word(b, 0x0e31b801U); /* addv b1, v0.8b */
        word(b, 0x6e004002U); /* ext v2.16b, v0.16b, v0.16b, #8 */
        word(b, 0x0e31b842U); /* addv b2, v2.8b */
        word(b, 0x0e013c23U); /* umov w3, v1.b[0] */
        word(b, 0x0e013c41U); /* umov w1, v2.b[0] */
        a64_emit_shift_imm(b, 1, 1, true, false, true, 8U);
        rrr(b, 0x2a000000U, 3, 3, 1); /* orr w3, w3, w1 */
    } else if (sew == 1U) {
        imm(b, 0, 0x0008000400020001ULL);
        imm(b, 1, 0x0080004000200010ULL);
        word(b, 0x9e670002U); /* fmov d2, x0 */
        word(b, 0x4e181c22U); /* mov v2.d[1], x1 */
        word(b, 0x4e221c00U); /* and v0.16b, v0.16b, v2.16b */
        word(b, 0x4e71b801U); /* addv h1, v0.8h */
        word(b, 0x0e023c23U); /* umov w3, v1.h[0] */
    } else if (sew == 2U) {
        imm(b, 0, 0x0000000200000001ULL);
        imm(b, 1, 0x0000000800000004ULL);
        word(b, 0x9e670002U);
        word(b, 0x4e181c22U);
        word(b, 0x4e221c00U);
        word(b, 0x4eb1b801U); /* addv s1, v0.4s */
        word(b, 0x0e043c23U); /* umov w3, v1.s[0] */
    } else {
        word(b, 0x4e083c03U); /* mov x3, v0.d[0] */
        word(b, 0x4e183c05U); /* mov x5, v0.d[1] */
        imm(b, 0, 1ULL);
        rrr(b, 0x8a000000U, 3, 3, 0);
        rrr(b, 0x8a000000U, 5, 5, 0);
        a64_emit_shift_imm(b, 5, 5, true, false, false, 1U);
        rrr(b, 0xaa000000U, 3, 3, 5);
    }
}
static void vec_mask_cmp_body(a64_t *b, const jit_insn_t *in, uint32_t sew, uint32_t lmax, uint32_t nreg) {
    addi(b, 4, CTX, CPU_OFF(vregs));
    bool vv = (in->f3 == 0U);
    bool vmsne = (((in->insn >> 26) & 0x3FU) == 0x19U);
    bool vm = ((in->insn >> 25) & 1U) != 0U;
    if (!vv) {
        if (in->f3 == 3U) imm(b, 2, (uint64_t)(int64_t)jit_sign_extend32(in->rs1, 5));
        else { int s = read_gpr(b, in->rs1, 2); mov(b, 2, s); }
        word(b, 0x4e000c00U | ((1U << sew) << 16) | (2U << 5) | 2U); /* dup v2, scalar */
    }
    mov(b, 16, ZR);
    mov(b, 17, ZR);
    uint32_t elems = 16U >> sew;
    for (uint32_t k = 0U; k < nreg; ++k) {
        if (vv) {
            qmem(b, true, 2, 4, in->rs1 + k);
            qmem(b, true, 1, 4, in->rs2 + k);
        } else {
            qmem(b, true, 1, 4, in->rs2 + k);
        }
        word(b, 0x6e208c00U | (sew << 22) | (2U << 16) | (1U << 5) | 0U); /* cmeq v0, v1, v2 */
        vec_pack_mask_q(b, sew);
        uint32_t bitoff = k * elems;
        if (bitoff < 64U) {
            if (bitoff != 0U) a64_emit_shift_imm(b, 3, 3, true, false, false, bitoff);
            rrr(b, 0xaa000000U, 16, 16, 3);
        } else {
            uint32_t sh = bitoff - 64U;
            if (sh != 0U) a64_emit_shift_imm(b, 3, 3, true, false, false, sh);
            rrr(b, 0xaa000000U, 17, 17, 3);
        }
    }
    uint64_t rlo = (lmax >= 64U) ? ~0ULL : (lmax == 0U ? 0ULL : ((1ULL << lmax) - 1ULL));
    uint64_t rhi = (lmax <= 64U) ? 0ULL : (lmax >= 128U ? ~0ULL : ((1ULL << (lmax - 64U)) - 1ULL));
    imm(b, 0, rlo);
    imm(b, 1, rhi);
    if (vmsne) {
        imm(b, 2, ~0ULL);
        rrr(b, 0xca000000U, 16, 16, 2);
        rrr(b, 0xca000000U, 17, 17, 2);
    }
    rrr(b, 0x8a000000U, 16, 16, 0);
    rrr(b, 0x8a000000U, 17, 17, 1);
    if (!vm) {
        vec_ldr_x(b, 2, 4, 0U);
        vec_ldr_x(b, 3, 4, 8U);
        rrr(b, 0x8a000000U, 2, 2, 0);
        rrr(b, 0x8a000000U, 3, 3, 1);
        vec_ldr_x(b, 0, 4, (uint32_t)in->rd * 16U);
        vec_ldr_x(b, 1, 4, (uint32_t)in->rd * 16U + 8U);
        rrr(b, 0x8a200000U, 0, 0, 2);
        rrr(b, 0x8a200000U, 1, 1, 3);
        rrr(b, 0x8a000000U, 16, 16, 2);
        rrr(b, 0x8a000000U, 17, 17, 3);
        rrr(b, 0xaa000000U, 0, 0, 16);
        rrr(b, 0xaa000000U, 1, 1, 17);
        vec_str_x(b, 0, 4, (uint32_t)in->rd * 16U);
        vec_str_x(b, 1, 4, (uint32_t)in->rd * 16U + 8U);
    } else {
        vec_ldr_x(b, 2, 4, (uint32_t)in->rd * 16U);
        vec_ldr_x(b, 3, 4, (uint32_t)in->rd * 16U + 8U);
        rrr(b, 0x8a200000U, 2, 2, 0);
        rrr(b, 0x8a200000U, 3, 3, 1);
        rrr(b, 0x8a000000U, 16, 16, 0);
        rrr(b, 0x8a000000U, 17, 17, 1);
        rrr(b, 0xaa000000U, 2, 2, 16);
        rrr(b, 0xaa000000U, 3, 3, 17);
        vec_str_x(b, 2, 4, (uint32_t)in->rd * 16U);
        vec_str_x(b, 3, 4, (uint32_t)in->rd * 16U + 8U);
    }
}
static void vec_mask_reduce_body(a64_t *b, const jit_insn_t *in, uint32_t lmax, bool is_vcpop) {
    addi(b, 4, CTX, CPU_OFF(vregs));
    vec_ldr_x(b, 2, 4, (uint32_t)in->rs2 * 16U);
    vec_ldr_x(b, 3, 4, (uint32_t)in->rs2 * 16U + 8U);
    bool vm = ((in->insn >> 25) & 1U) != 0U;
    if (!vm) {
        vec_ldr_x(b, 0, 4, 0U);
        vec_ldr_x(b, 1, 4, 8U);
        rrr(b, 0x8a000000U, 2, 2, 0);
        rrr(b, 0x8a000000U, 3, 3, 1);
    }
    uint64_t rlo = (lmax >= 64U) ? ~0ULL : (lmax == 0U ? 0ULL : ((1ULL << lmax) - 1ULL));
    uint64_t rhi = (lmax <= 64U) ? 0ULL : (lmax >= 128U ? ~0ULL : ((1ULL << (lmax - 64U)) - 1ULL));
    imm(b, 0, rlo);
    imm(b, 1, rhi);
    rrr(b, 0x8a000000U, 2, 2, 0);
    rrr(b, 0x8a000000U, 3, 3, 1);
    if (is_vcpop) {
        word(b, 0x9e670000U | (2U << 5) | 0U); /* fmov d0, x2 */
        word(b, 0x4e181c00U | (3U << 5) | 0U); /* mov v0.d[1], x3 */
        word(b, 0x4e205800U); /* cnt v0.16b, v0.16b */
        word(b, 0x4e31b800U); /* addv b0, v0.16b */
        word(b, 0x0e013c00U); /* umov w0, v0.b[0] */
        write_gpr(b, in->rd, 0);
    } else {
        word(b, 0xdac00000U | (2U << 5) | 0U); /* rbit x0, x2 */
        word(b, 0xdac01000U);                  /* clz x0, x0 */
        word(b, 0xdac00000U | (3U << 5) | 1U); /* rbit x1, x3 */
        word(b, 0xdac01000U | (1U << 5) | 1U); /* clz x1, x1 */
        addi(b, 1, 1, 64);
        imm(b, 2, 64ULL);
        cmp(b, 0, 2);
        select_reg(b, 3, 0, 1, LO);
        imm(b, 2, 128ULL);
        cmp(b, 3, 2);
        imm(b, 4, ~0ULL);
        select_reg(b, 3, 4, 3, EQ);
        write_gpr(b, in->rd, 3);
    }
}
static void vec_mul_body(a64_t *b, const jit_insn_t *in, uint32_t sew, uint32_t nreg) {
    addi(b, 4, CTX, CPU_OFF(vregs));
    bool vv = (in->f3 == 2U);
    if (!vv) {
        int s = read_gpr(b, in->rs1, 2);
        mov(b, 2, s);
        word(b, 0x4e000c00U | ((1U << sew) << 16) | (2U << 5) | 1U); /* dup v1, scalar */
    }
    for (uint32_t k = 0U; k < nreg; ++k) {
        qmem(b, true, 0, 4, in->rs2 + k);
        if (vv) qmem(b, true, 1, 4, in->rs1 + k);
        word(b, 0x4e209c00U | (sew << 22) | (1U << 16) | 0U); /* mul v0, v0, v1 */
        qmem(b, false, 0, 4, in->rd + k);
    }
}
static void vec_ext_body(a64_t *b, const jit_insn_t *in, uint32_t sew, uint32_t nreg,
                         uint32_t delta, bool is_signed) {
    static const uint32_t k_uxt[3] = {0x2f08a400U, 0x2f10a400U, 0x2f20a400U};
    addi(b, 4, CTX, CPU_OFF(vregs));
    uint32_t src_sew = sew - delta;
    for (uint32_t k = 0U; k < nreg; ++k) {
        uint32_t src_base = (k * 16U) >> delta;
        uint32_t src_reg = src_base >> 4;
        uint32_t intra = src_base & 15U;
        qmem(b, true, 0, 4, in->rs2 + src_reg);
        if (intra != 0U) word(b, 0x6e000000U | (intra << 11)); /* ext v0, v0, v0, #intra */
        for (uint32_t t = 0U; t < delta; ++t) {
            uint32_t w = k_uxt[src_sew + t];
            if (is_signed) w &= ~0x20000000U;
            word(b, w);
        }
        qmem(b, false, 0, 4, in->rd + k);
    }
}
static bool vec_fast(a64_t *b, const jit_insn_t *in, unsigned i, uint64_t *hint) {
    if (in->ikind != IKIND_INLINE) return false;
    unsigned f = in->insn >> 26;
    bool mem = in->opcode != 0x57, store = in->opcode == 0x27;
    bool whole = mem ? in->rs2 == 8 : f == 0x27;
    if (mem && (b->flags & TB_FLAG_MPRV) && (b->flags & 3) == RV_PRIV_M) return false;
    bool config = !mem && in->f3 == 7;
    if (config) *hint = (in->insn >> 20) & 255;
    uint32_t sew = 0, max = 0, nr = 0;
    int32_t lmul = 0;
    if (!whole && !jit_vec_decode_vtype(*hint, &sew, &lmul, &max, &nr)) return false;
    bool is_mask_cmp = !mem && (in->f3 == 0U || in->f3 == 3U || in->f3 == 4U) &&
                       (f == 0x18U || f == 0x19U);
    bool is_mask_red = !mem && in->f3 == 2U && f == 0x10U &&
                       (in->rs1 == 0x10U || in->rs1 == 0x11U);
    bool is_vext = !mem && in->f3 == 2U && f == 0x12U && in->rs1 >= 2U && in->rs1 <= 7U;
    bool is_vmul = !mem && (in->f3 == 2U || in->f3 == 6U) && f == 0x25U;
    bool vm_bit = ((in->insn >> 25) & 1U) != 0U;
    uint32_t vext_delta = 0U;
    bool vext_signed = false;
    uint32_t vext_src_nreg = 1U;
    if (is_vext) {
        switch (in->rs1) {
        case 2U: vext_delta = 3U; vext_signed = false; break;
        case 3U: vext_delta = 3U; vext_signed = true; break;
        case 4U: vext_delta = 2U; vext_signed = false; break;
        case 5U: vext_delta = 2U; vext_signed = true; break;
        case 6U: vext_delta = 1U; vext_signed = false; break;
        default: vext_delta = 1U; vext_signed = true; break;
        }
    }
    if (config) {
        imm(b, 0, *hint);
        st(b, 0, CPU_OFF(vtype));
        st(b, ZR, CPU_OFF(vstart));
        imm(b, 1, max);
        if (in->insn >> 31) imm(b, 1, in->rs1 < max ? in->rs1 : max);
        else if (in->rs1) {
            int avl = read_gpr(b, in->rs1, 2);
            cmp(b, avl, 1);
            select_reg(b, 1, avl, 1, LO);
        }
        st(b, 1, CPU_OFF(vl));
        write_gpr(b, in->rd, 1);
        vec_dirty(b);
        return true;
    }
    if (whole) nr = mem ? (in->insn >> 29)+1 : in->rs1+1u;
    else if (mem) {
        int emul = lmul + jit_vec_width_to_eew_shift(in->f3) - (int)sew;
        if (emul < 0 || emul > 3) return false;
        nr = 1u << emul;
    } else if (is_mask_cmp) {
        if (lmul < 0 || !jit_vec_aligned_group(in->rs2, nr) ||
            (in->f3 == 0U && !jit_vec_aligned_group(in->rs1, nr))) return false;
    } else if (is_mask_red) {
        nr = 1U;
    } else if (is_vext) {
        if (lmul < 0 || sew < vext_delta) return false;
        int32_t src_lmul = lmul - (int32_t)vext_delta;
        if (src_lmul < -3) return false;
        vext_src_nreg = (src_lmul > 0) ? (1U << (uint32_t)src_lmul) : 1U;
        if (!jit_vec_aligned_group(in->rs2, vext_src_nreg)) return false;
        uint32_t last_base = (((nr - 1U) * 16U) >> vext_delta);
        if ((uint32_t)in->rs2 + (last_base >> 4) >= 32U) return false;
    } else if (is_vmul) {
        if (lmul < 0 || !vm_bit || sew > 2U ||
            !jit_vec_aligned_group(in->rs2, nr) ||
            (in->f3 == 2U && !jit_vec_aligned_group(in->rs1, nr))) return false;
    } else if (lmul < 0 || (f != 0x17 && !jit_vec_aligned_group(in->rs2, nr)) ||
               (in->f3 == 0 && !jit_vec_aligned_group(in->rs1, nr))) return false;
    if (!whole && !is_mask_cmp && !is_mask_red && !jit_vec_aligned_group(in->rd, nr)) return false;
    uint32_t miss[4], n = 0;
    ld(b, 0, CPU_OFF(vstart));
    cmp(b, 0, ZR);
    miss[n++] = label(b, NE);
    if (!whole) {
        ld(b, 0, CPU_OFF(vtype));
        imm(b, 1, *hint);
        cmp(b, 0, 1);
        miss[n++] = label(b, NE);
        ld(b, 0, CPU_OFF(vl));
        imm(b, 1, max);
        cmp(b, 0, 1);
        miss[n++] = label(b, NE);
    }
    if (mem) {
        int va = translate_mem(b, in, i, store, 0, 0U, nr * RV_VLENB, (uintptr_t)rv64_jit_helper_vec_slow, -1);
        rrr(b, 0x8b000000, 0, 0, va); /* host_ptr = addend + va for qmem */
        addi(b, 4, CTX, CPU_OFF(vregs));
        for (unsigned k = 0; k < nr; k++) {
            qmem(b, true, 0, store ? 4 : 0, store ? in->rd + k : k);
            qmem(b, false, 0, store ? 0 : 4, store ? k : in->rd + k);
        }
    } else if (is_mask_cmp) {
        vec_mask_cmp_body(b, in, sew, max, nr);
    } else if (is_mask_red) {
        vec_mask_reduce_body(b, in, max, in->rs1 == 0x10U);
    } else if (is_vext) {
        vec_ext_body(b, in, sew, nr, vext_delta, vext_signed);
    } else if (is_vmul) {
        vec_mul_body(b, in, sew, nr);
    } else {
        addi(b, 4, CTX, CPU_OFF(vregs));
        if (!whole && in->f3) {
            if (in->f3 == 3) imm(b, 2, jit_sign_extend32(in->rs1, 5));
            else mov(b, 2, read_gpr(b, in->rs1, 2));
            word(b, 0x4e000c41 | (1u << (16+sew))); /* dup */
        }
        for (unsigned k = 0; k < nr; ++k) {
            if (whole || !in->f3) qmem(b, true, 1, 4, (whole ? in->rs2 : in->rs1)+k);
            if (whole || f == 0x17) qmem(b, false, 1, 4, in->rd+k);
            else {
                qmem(b, true, 0, 4, in->rs2+k);
                switch (f) {
                case 0: word(b, 0x4e218402 | (sew << 22)); break;
                case 2: word(b, 0x6e218402 | (sew << 22)); break;
                case 3: word(b, 0x6e208422 | (sew << 22)); break;
                case 9: word(b, 0x4e211c02); break;
                case 10: word(b, 0x4ea11c02); break;
                default: word(b, 0x6e211c02); break;
                }
                qmem(b, false, 2, 4, in->rd+k);
            }
        }
    }
    vec_dirty(b);
    uint32_t done = label(b, 14);
    for (unsigned j = 0; j < n; j++) bind(b, miss[j]);
    slow(b, in, i, (uintptr_t)rv64_jit_helper_vec_slow);
    bind(b, done);
    return true;
}

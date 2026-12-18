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
    } else if (lmul < 0 || (f != 0x17 && !jit_vec_aligned_group(in->rs2, nr)) ||
               (in->f3 == 0 && !jit_vec_aligned_group(in->rs1, nr))) return false;
    if (!jit_vec_aligned_group(in->rd, nr)) return false;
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
        int va = translate_mem(b, in, i, store, 0, nr * RV_VLENB, (uintptr_t)rv64_jit_helper_vec_slow, -1);
        rrr(b, 0x8b000000, 0, 0, va); /* host_ptr = addend + va for qmem */
        addi(b, 4, CTX, CPU_OFF(vregs));
        for (unsigned k = 0; k < nr; k++) {
            qmem(b, true, 0, store ? 4 : 0, store ? in->rd + k : k);
            qmem(b, false, 0, store ? 0 : 4, store ? k : in->rd + k);
        }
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

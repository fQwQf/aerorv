/* RV64A. Only naturally aligned RAM with a clean SoftMMU translation
 * reaches the exclusive sequence. Keep LR's physical address and value
 * across TBs and JNI exits, never the host exclusive monitor. */
static void atomic_mem(a64_t *b, const jit_insn_t *in, unsigned i) {
    a64_cache_invalidate_all(b); /* AMO may allocate/refill a page */
    unsigned op = in->insn >> 27;
    bool lr = op == 2, sc = op == 3, wide = in->f3 == 3;
    uint32_t size = wide ? 0xc0000000u : 0x80000000u;
    uint32_t sf = wide ? 0x80000000u : 0;
    uint32_t fail[5], nf = 0;
    int base = read_gpr(b, in->rs1, 1);
    mov(b, 1, base);
    rr(b, wide ? 0xf240081f : 0xf240041f, ZR, 1); /* tst va,#7 or #3 */
    fail[nf++] = label(b, NE);
    if (!lr && !sc) {
        memop(b, true, 4, CTX, CPU_OFF(res_valid), 2);
        cmp(b, 4, ZR);
        fail[nf++] = label(b, NE);
    }
    rr(b, 0x9274cc00, 2, 1);
    rr(b, 0xd34c5c00, 4, 1);
    ld(b, 3, lr ? CPU_OFF(softmmu_r_active) : CPU_OFF(softmmu_w_active));
    rrr(b, 0x8b001000, 3, 3, 4);
    ld_tag(b, 5, 3);
    cmp(b, 5, 2);
    uint32_t hit = label(b, EQ);
    if (sc) addi(b, 2, 2, 1);
    spill_vpins(b);
    mov(b, 0, CTX);
    call(b, lr ? (uintptr_t)rv64_softmmu_fill_r : (uintptr_t)rv64_softmmu_fill_w);
    reload_vpins(b);
    cmp(b, 0, ZR);
    fail[nf++] = label(b, EQ);
    mov(b, 1, read_gpr(b, in->rs1, 1));
    rr(b, 0xd34c5c00, 4, 1);
    uint32_t refilled = label(b, 14); /* always */
    bind(b, hit);
    memop(b, true, 0, 3, 8, 3);
    rrr(b, 0x8b000000, 0, 0, 1);
    bind(b, refilled);
    ld(b, 5, lr ? CPU_OFF(softmmu_r_pa_active) : CPU_OFF(softmmu_w_pa_active));
    rrr(b, 0xf8607800, 6, 5, 4); /* ldr x6,[x5,x4,lsl #3] */
    rr(b, 0x92402c00, 1, 1);
    rrr(b, 0xaa000000, 6, 6, 1);
    ld(b, 5, CPU_OFF(machine));
    memop(b, true, 1, 5, offsetof(aerovm_vm_core_t, ram_base), 3);
    memop(b, true, 2, 5, offsetof(aerovm_vm_core_t, ram_size), 3);
    rrr(b, 0xcb000000, 1, 6, 1);
    cmp(b, 1, 2);
    uint32_t ram = label(b, LO);
    for (unsigned n = 0; n < nf; n++) bind(b, fail[n]);
    slow(b, in, i, (uintptr_t)rv64_jit_helper_amo_slow);
    bind(b, ram);

    if (lr) {
        if (in->insn & (1u << 25)) word(b, 0xd5033bbf);
        rr(b, size | 0x08dffc00, 8, 0); /* ldar */
        st(b, 6, CPU_OFF(res_addr));
        st(b, 8, CPU_OFF(lr_res_val));
        if (jit_tb_has_scq_reservation(b->flags)) {
            addi(b, 5, CTX, (int64_t)(offsetof(aerovm_cpu_t, la64) + offsetof(aerovm_la64_state_t, scq_valid)));
            memop(b, false, ZR, 5, 0, 0);
            if (wide) {
                imm(b, 4, 8);
                rrr(b, 0xea000000u, ZR, 6, 4); /* tst x6, x4 (pa & 8) */
                uint32_t unaligned16 = label(b, NE);
                memop(b, true, 4, 0, 8, 3);    /* ldr x4, [x0, #8] */
                st(b, 4, (unsigned)(offsetof(aerovm_cpu_t, la64) + offsetof(aerovm_la64_state_t, scq_val_hi)));
                imm(b, 3, 1);
                memop(b, false, 3, 5, 0, 0);
                bind(b, unaligned16);
            }
        }
        imm(b, 3, 1);
        memop(b, false, 3, CTX, CPU_OFF(res_valid), 2);
        ld(b, 4, CPU_OFF(softmmu_empty));
        st(b, 4, CPU_OFF(softmmu_w_fast));
    } else if (op == 5U) {
        /* Canonical AMCAS.{W,D}: compare `[x0]` against `rd`, store `rs2` on match, write old `[x0]` to `rd` */
        int src = read_gpr(b, in->rs2, 2);
        int exp_r = read_gpr(b, in->rd, 3);
        uint32_t retry = b->pos;
        rr(b, size | 0x085ffc00u, 8, 0); /* ldaxr w8/x8, [x0] */
        rrr(b, sf | 0x6b000000u, ZR, 8, exp_r); /* cmp w8/x8, exp_r */
        uint32_t cas_mismatch = label(b, NE);
        rrr(b, size | 0x0800fc00u, src, 0, 9); /* stlxr w9, src, [x0] */
        word(b, 0x35000009u | (((retry - b->pos) >> 2 & 0x7ffffu) << 5)); /* cbnz w9, retry */
        uint32_t cas_done = label(b, 14);
        bind(b, cas_mismatch);
        word(b, 0xd5033f5fu); /* clrex */
        bind(b, cas_done);
    } else {
        int src = read_gpr(b, in->rs2, 2);
        uint32_t bad = 0, mismatch = 0;
        if (sc) {
            imm(b, 8, 1);
            memop(b, true, 3, CTX, CPU_OFF(res_valid), 2);
            memop(b, false, ZR, CTX, CPU_OFF(res_valid), 2);
            ld(b, 4, CPU_OFF(softmmu_w_active));
            st(b, 4, CPU_OFF(softmmu_w_fast));
            cmp(b, 3, ZR);
            bad = label(b, EQ);
            ld(b, 4, CPU_OFF(res_addr));
            cmp(b, 4, 6);
            mismatch = label(b, NE);
            ld(b, 5, CPU_OFF(lr_res_val));
        }
        uint32_t retry = b->pos;
        rr(b, size | 0x085ffc00, 8, 0); /* ldaxr */
        uint32_t changed = 0;
        if (sc && b->jit->is_smp) {
            rrr(b, sf | 0x6b000000, ZR, 8, 5);
            changed = label(b, NE);
        }
        switch (op) {
        case 1: case 3: mov(b, 7, src); break;
        case 0: rrr(b, 0x8b000000, 7, 8, src); break;
        case 4: rrr(b, 0xca000000, 7, 8, src); break;
        case 8: rrr(b, 0xaa000000, 7, 8, src); break;
        case 12: rrr(b, 0x8a000000, 7, 8, src); break;
        default:
            rrr(b, sf | 0x6b000000, ZR, 8, src);
            select_reg(b, 7, 8, src, ((op & 8) ? LO : LT) ^ ((op >> 2) & 1));
        }
        rrr(b, size | 0x0800fc00, 7, 0, 9); /* stlxr w9 */
        word(b, 0x35000009 | (((retry - b->pos) >> 2 & 0x7ffff) << 5)); /* cbnz */
        if (sc) {
            mov(b, 8, ZR);
            if (changed) {
                uint32_t ok = label(b, 14);
                bind(b, changed);
                word(b, 0xd5033f5f); /* clrex */
                imm(b, 8, 1);
                bind(b, ok);
            }
            bind(b, bad);
            bind(b, mismatch);
            if (jit_tb_sc_returns_one_on_ok(b->flags)) word(b, 0xd2400108u); /* eor x8, x8, #1 */
        }
    }
    if (!wide && !sc) rr(b, 0x93407c00, 8, 8);
    write_gpr(b, in->rd, 8);
}

/* JALR lookup mirrors the dispatcher. The target's prologue enforces
 * budget and polls interrupts even on a hit. */
static void indirect(a64_t *b, int ic_slot) {
    _Static_assert(RV_JIT_L1_MASK == 0x7fff, "A64 L1 index");
    uint32_t ic_miss[3];
    unsigned ic_n = 0;
    if (ic_slot >= 0) {
        /* Monomorphic inline cache for call-like JALR sites. */
        uint32_t off = (uint32_t)ic_slot * (uint32_t)sizeof(rv64_l1_entry_t);
        ld(b, 6, CPU_OFF(jit_icache));
        if (off <= 4095u) {
            if (off) addi(b, 6, 6, off);
        } else {
            imm(b, 5, off);
            rrr(b, 0x8b000000, 6, 6, 5);
        }
        ld(b, 2, CPU_OFF(jit_l1_tag));
        memop(b, true, 3, 6, 0, 3);
        cmp(b, 3, 1);
        ic_miss[ic_n++] = label(b, NE);
        memop(b, true, 3, 6, 16, 3);
        cmp(b, 3, 2);
        ic_miss[ic_n++] = label(b, NE);
        memop(b, true, 3, 6, 24, 2);
        imm(b, 5, b->flags);
        rrr(b, 0x6b00001f, ZR, 3, 5); /* cmp w3, w5 */
        ic_miss[ic_n++] = label(b, NE);
        memop(b, true, 3, 6, 8, 3);
        mov(b, PC, 1);
        word(b, 0xd61f0060); /* br x3 */
        for (unsigned k = 0; k < ic_n; ++k) bind(b, ic_miss[k]);
    } else {
        ld(b, 2, CPU_OFF(jit_l1_tag));
    }
    ld(b, 4, CPU_OFF(jit_l1_cache));
    rrr(b, 0xca400000 | (1 << 10), 5, 2, 1);
    rrr(b, 0xca400000 | (15 << 10), 5, 5, 1);
    rrr(b, 0xca400000 | (29 << 10), 5, 5, 1);
    rr(b, 0x92403800, 5, 5);
    rrr(b, 0x8b001400, 4, 4, 5);
    memop(b, true, 3, 4, 0, 3);
    cmp(b, 3, 1);
    uint32_t pc = label(b, NE);
    memop(b, true, 3, 4, 16, 3);
    cmp(b, 3, 2);
    uint32_t tag = label(b, NE);
    memop(b, true, 3, 4, 24, 2);
    imm(b, 5, b->flags);
    cmp(b, 3, 5);
    uint32_t flags = label(b, NE);
    memop(b, true, 3, 4, 8, 3);
    if (ic_slot >= 0) {
        memop(b, false, 1, 6, 0, 3);
        memop(b, false, 3, 6, 8, 3);
        memop(b, false, 2, 6, 16, 3);
        memop(b, false, 5, 6, 24, 2);
    }
    mov(b, PC, 1);
    word(b, 0xd61f0060); /* br x3 */
    bind(b, pc);
    bind(b, tag);
    bind(b, flags);
    st(b, 1, CPU_OFF(pc));
    leave(b);
}

/* Permissions and read-only CSR encodings were checked by pass 1. */
static bool csr_fast(a64_t *b, const jit_insn_t *in, unsigned i) {
    if (in->ikind != IKIND_INLINE || !in->f3) return false;
    if (in->jal_link_off != 0U) {
        if (in->jal_link_off >= 0x8000U) {
            if (in->jal_link_off != 0x8000U) return false;
            ld(b, 0, (unsigned)offsetof(aerovm_cpu_t, la64.estat));
            imm(b, 2, ~LA64_ESTAT_IS_HWI0);
            rrr(b, 0x8a000000u, 0, 0, 2);
            ld(b, 1, CPU_OFF(mip));
            imm(b, 2, RV_MIP_MEIP | RV_MIP_SEIP);
            rrr(b, 0xea000000u, ZR, 1, 2);
            uint32_t no_hwi = label(b, EQ);
            imm(b, 2, LA64_ESTAT_IS_HWI0);
            rrr(b, 0xaa000000u, 0, 0, 2);
            bind(b, no_hwi);
            memop(b, true, 1, CTX, (unsigned)offsetof(aerovm_cpu_t, la64.ipi_status), 2);
            memop(b, true, 2, CTX, (unsigned)offsetof(aerovm_cpu_t, la64.ipi_enable), 2);
            rrr(b, 0x6a000000u, ZR, 1, 2);
            uint32_t no_ipi = label(b, EQ);
            imm(b, 2, LA64_ESTAT_IS_IPI);
            rrr(b, 0xaa000000u, 0, 0, 2);
            bind(b, no_ipi);
            st(b, 0, (unsigned)offsetof(aerovm_cpu_t, la64.estat));
            write_gpr(b, in->rd, 0);
            return true;
        }
        if (in->f3 == 5U) return false;
        unsigned coff = (unsigned)offsetof(aerovm_cpu_t, la64) + (unsigned)(in->jal_link_off - 1U);
        ld(b, 0, coff);
        if (in->f3 == 1U || in->f3 == 6U) {
            int v = read_gpr(b, in->rs1, 1);
            if (in->f3 == 6U) {
                imm(b, 2, 0xF);
                rrr(b, 0x8a000000u, 1, v, 2);
                st(b, 1, coff);
            } else {
                st(b, v, coff);
            }
        } else if (in->f3 == 3U || in->f3 == 7U) {
            int m = read_gpr(b, in->rs1, 1);
            int v = read_gpr(b, in->rs2, 2);
            rrr(b, 0x8a000000u, 3, v, m);
            rrr(b, 0x8a200000u, 4, 0, m);
            rrr(b, 0xaa000000u, 4, 4, 3);
            if (in->f3 == 7U) {
                imm(b, 2, 0xF);
                rrr(b, 0x8a000000u, 4, 4, 2);
            }
            st(b, 4, coff);
        }
        write_gpr(b, in->rd, 0);
        return true;
    }
    unsigned csr = in->insn >> 20, op = in->f3 & 3, off;
    bool write = (in->f3 != 4U) && (op == 1 || in->rs1);
    switch (csr) {
    case RV_CSR_MHARTID:
        memop(b, true, 0, CTX, CPU_OFF(hart_id), 2);
        write_gpr(b, in->rd, 0);
        return true;
    case RV_CSR_TIME:
        if (write || (b->flags & TB_FLAG_TIME_OK) == 0U) return false;
        sync_regs(b);
        mov(b, 0, CTX);
        addi(b, 1, BUD, -(int64_t)i);
        call(b, (uintptr_t)rv64_jit_helper_rdtime_at);
        reload_vpins(b);
        sync_doubles(b, true);
        if ((b->flags & TB_FLAG_LA64) != 0U) {
            ld(b, 1, (unsigned)offsetof(aerovm_cpu_t, la64.cntc));
            rrr(b, 0x8b000000u, 0, 0, 1);
        }
        write_gpr(b, in->rd, 0);
        if (in->f3 == 4U && in->rs1 != 0U) {
            ld(b, 1, (unsigned)offsetof(aerovm_cpu_t, la64.tid));
            write_gpr(b, in->rs1, 1);
        }
        return true;
    case RV_CSR_FFLAGS: case RV_CSR_FRM: case RV_CSR_FCSR: {
        bool fflags = (csr == RV_CSR_FFLAGS);
        bool frm = (csr == RV_CSR_FRM);
        memop(b, true, 0, CTX, CPU_OFF(fcsr), 2);
        if (fflags) {
            imm(b, 1, 0x1F);
            rrr(b, 0x8a000000, 2, 0, 1);
        } else if (frm) {
            a64_emit_shift_imm(b, 2, 0, false, false, true, 5);
            imm(b, 1, 7);
            rrr(b, 0x8a000000, 2, 2, 1);
        } else {
            imm(b, 1, 0xFF);
            rrr(b, 0x8a000000, 2, 0, 1);
        }
        if (write) {
            if (in->f3 & 4U) {
                imm(b, 3, in->rs1);
            } else {
                int src = read_gpr(b, in->rs1, 3);
                mov(b, 3, src);
            }
            if (op == 1U) mov(b, 4, 3);
            else if (op == 2U) rrr(b, 0xaa000000, 4, 2, 3);
            else rrr(b, 0x8a200000, 4, 2, 3);
            if (fflags) {
                imm(b, 1, 0x1F);
                rrr(b, 0x8a000000, 4, 4, 1);
                imm(b, 1, ~0x1F);
                rrr(b, 0x8a000000, 0, 0, 1);
                rrr(b, 0xaa000000, 0, 0, 4);
            } else if (frm) {
                imm(b, 1, 7);
                rrr(b, 0x8a000000, 4, 4, 1);
                a64_emit_shift_imm(b, 4, 4, true, false, true, 5);
                imm(b, 1, 0x1F);
                rrr(b, 0x8a000000, 0, 0, 1);
                rrr(b, 0xaa000000, 0, 0, 4);
            } else {
                imm(b, 1, 0xFF);
                rrr(b, 0x8a000000, 4, 4, 1);
                mov(b, 0, 4);
            }
            memop(b, false, 0, CTX, CPU_OFF(fcsr), 2);
            fp_dirty(b);
            if (frm || csr == RV_CSR_FCSR) {
                imm(b, 1, 1);
                memop(b, false, 1, CTX, CPU_OFF(jit_flags_dirty), 0);
            }
        }
        write_gpr(b, in->rd, 2);
        return true;
    }
    case RV_CSR_SSTATUS: case RV_CSR_MSTATUS: case RV_CSR_SATP:
        if (write && csr == RV_CSR_SATP) {
            /* Inline SATP write/modify with full ASID field (terminates TB). */
            ld(b, 2, CPU_OFF(satp)); /* x2 = old satp */
            mov(b, 0, 2);            /* x0 = kept value for unsupported modes */
            if (in->f3 & 4U) {
                imm(b, 3, in->rs1);
            } else {
                int src = read_gpr(b, in->rs1, 3);
                mov(b, 3, src);
            }
            if (op == 1U) mov(b, 4, 3);
            else if (op == 2U) rrr(b, 0xaa000000, 4, 2, 3);
            else rrr(b, 0x8a200000, 4, 2, 3);
            a64_emit_shift_imm(b, 5, 4, false, false, false, 60);
            cmp(b, 5, ZR);
            uint32_t bare = label(b, EQ);
            imm(b, 6, 8);
            cmp(b, 5, 6);
            uint32_t keep = label(b, NE);
            imm(b, 6, RV_PPN_MASK | RV_SATP_ASID_MASK);
            rrr(b, 0x8a000000, 0, 4, 6);
            imm(b, 6, ((uint64_t)RV_SATP_MODE_SV39) << 60);
            rrr(b, 0xaa000000, 0, 0, 6);
            uint32_t stored = b->pos;
            jump(b, 0); /* placeholder -> done */
            bind(b, bare);
            imm(b, 6, RV_PPN_MASK);
            rrr(b, 0x8a000000, 0, 4, 6);
            bind(b, keep);
            /* patch jump(0) inserted before bare to here */
            uint32_t done = b->pos;
            uint32_t *jw = (uint32_t *)(b->jit->writable + stored);
            *jw = a64_jump(stored, done);
            st(b, 0, CPU_OFF(satp));
            write_gpr(b, in->rd, 2);
            imm(b, 1, 1);
            memop(b, false, 1, CTX, CPU_OFF(jit_satp_changed), 0);
            memop(b, false, 1, CTX, CPU_OFF(jit_flags_dirty), 0);
            imm(b, 1, 2);
            memop(b, false, 1, CTX, CPU_OFF(jit_check_irq), 0);
            return true;
        }
        if (write) {
            if (csr != RV_CSR_SSTATUS) return false;
            if (in->f3 == 7U && (in->rs1 & ~2U) == 0U) {
                /* CSRRCI sstatus clears SIE only: never terminates TB. */
                ld(b, 0, CPU_OFF(mstatus));
                mov(b, 1, 0);
                imm(b, 2, RV_SSTATUS_READ_MASK);
                rrr(b, 0x8a000000, 1, 1, 2);
                write_gpr(b, in->rd, 1);
                if (in->rs1 & 2U) {
                    imm(b, 2, ~RV_MSTATUS_SIE);
                    rrr(b, 0x8a000000, 0, 0, 2);
                    st(b, 0, CPU_OFF(mstatus));
                }
                return true;
            }
            if ((in->f3 == 1U || in->f3 == 2U || in->f3 == 3U || in->f3 == 5U)) {
                /* Full SSTATUS write/read-modify-write (terminates TB): preserve
                 * exact WARL/SD semantics and force flag+IRQ resync on exit. */
                ld(b, 0, CPU_OFF(mstatus));
                imm(b, 1, RV_SSTATUS_READ_MASK);
                rrr(b, 0x8a000000, 2, 0, 1); /* x2 = old_sstatus */
                if (in->f3 == 5U) {
                    imm(b, 3, in->rs1);
                } else {
                    int src = read_gpr(b, in->rs1, 3);
                    mov(b, 3, src);
                }
                if (in->f3 == 1U || in->f3 == 5U) mov(b, 4, 3);
                else if (in->f3 == 2U) rrr(b, 0xaa000000, 4, 2, 3); /* ORR */
                else rrr(b, 0x8a200000, 4, 2, 3);                  /* BIC */
                imm(b, 5, RV_SSTATUS_WRITE_MASK);
                rrr(b, 0x8a000000, 4, 4, 5);
                imm(b, 5, ~RV_SSTATUS_WRITE_MASK);
                rrr(b, 0x8a000000, 0, 0, 5);
                rrr(b, 0xaa000000, 0, 0, 4);
                imm(b, 5, RV_MSTATUS_UXL_64 | RV_MSTATUS_SXL_64);
                rrr(b, 0xaa000000, 0, 0, 5);
                /* Recompute SD from FS/VS DIRTY exactly as csr_set_mstatus. */
                uint32_t N, img, ims;
                if (a64_encode_logical_imm(~RV_MSTATUS_SD, &N, &img, &ims)) {
                    word(b, 0x92000000u | (N << 22) | (img << 16) | (ims << 10) |
                             ((uint32_t)0 << 5) | 0u);
                } else {
                    imm(b, 6, ~RV_MSTATUS_SD);
                    rrr(b, 0x8a000000, 0, 0, 6);
                }
                a64_emit_shift_imm(b, 5, 0, false, false, false, 9);
                imm(b, 6, 0x33);
                rrr(b, 0x8a000000, 5, 5, 6);
                addi(b, 5, 5, 0x11);
                imm(b, 6, 0x44);
                rrr(b, 0x8a000000, 5, 5, 6);
                cmp(b, 5, ZR);
                uint32_t no_sd = label(b, EQ);
                if (a64_encode_logical_imm(RV_MSTATUS_SD, &N, &img, &ims)) {
                    word(b, 0xb2000000u | (N << 22) | (img << 16) | (ims << 10) |
                             ((uint32_t)0 << 5) | 0u);
                } else {
                    imm(b, 6, RV_MSTATUS_SD);
                    rrr(b, 0xaa000000, 0, 0, 6);
                }
                bind(b, no_sd);
                st(b, 0, CPU_OFF(mstatus));
                write_gpr(b, in->rd, 2);
                imm(b, 1, 0x0201U); /* jit_flags_dirty=1, jit_check_irq=2 */
                memop(b, false, 1, CTX, CPU_OFF(jit_flags_dirty), 1);
                return true;
            }
            return false;
        }
        ld(b, 0, csr == RV_CSR_SATP ? CPU_OFF(satp) : CPU_OFF(mstatus));
        if (csr == RV_CSR_SSTATUS) {
            imm(b, 1, RV_SSTATUS_READ_MASK);
            rrr(b, 0x8a000000, 0, 0, 1);
        }
        write_gpr(b, in->rd, 0);
        return true;
    case RV_CSR_SSCRATCH: off = CPU_OFF(sscratch); break;
    case RV_CSR_MSCRATCH: off = CPU_OFF(mscratch); break;
    case RV_CSR_SEPC: off = CPU_OFF(sepc); break;
    case RV_CSR_STVAL: off = CPU_OFF(stval); break;
    case RV_CSR_STVEC: off = CPU_OFF(stvec); break;
    case RV_CSR_SCAUSE: off = CPU_OFF(scause); break;
    default: return false;
    }
    ld(b, 0, off);
    if (write) {
        if (in->f3 & 4) imm(b, 1, in->rs1);
        else mov(b, 1, read_gpr(b, in->rs1, 1));
        if (op != 1) rrr(b, op == 2 ? 0xaa000000 : 0x8a200000, 1, 0, 1);
        if (csr == RV_CSR_SEPC) rr(b, 0x927ff800, 1, 1);
        if (csr == RV_CSR_STVEC) rr(b, 0x927ef800, 1, 1);
        st(b, 1, off);
    }
    write_gpr(b, in->rd, 0);
    return true;
}

/* Pin all D operands of arithmetic-only loops in volatile d16..d31.
 * Only the exceptional FP path may call out, and it spills and reloads. */
static void pin_doubles(a64_t *b, const jit_insn_t *insns, unsigned count) {
    uint32_t used = 0;
    for (unsigned i = 0; i < count; ++i) {
        const jit_insn_t *in = insns+i;
        switch (in->opcode) {
        case 0x13: case 0x1b: case 0x33: case 0x3b: case 0x37:
        case 0x17: case 0x63: case 0x6f: continue;
        case 0x53:
            if (in->f7 != 1 && in->f7 != 5 && in->f7 != 9 && in->f7 != 13) return;
            break;
        case 0x43: case 0x47: case 0x4b: case 0x4f:
            if (!(in->f7 & 1)) return;
            used |= 1u << in->rs3;
            break;
        default: return;
        }
        used |= (1u << in->rs1) | (1u << in->rs2) | (1u << in->rd);
    }
    if (__builtin_popcount(used) > 16) return;
    for (unsigned reg = 16; used; used &= used-1)
        b->fp_slot[__builtin_ctz(used)] = reg++;
    sync_doubles(b, true);
}

/* Use host F/D instructions on the common path. Non-finite results,
 * invalid NaN boxes and cancellation with directed rounding go through
 * the shared FP helper for canonical NaNs, signed zero and NV/DZ. */
static void fp_op(a64_t *b, const jit_insn_t *in) {
    if (in->opcode == 0x53U && (in->f7 == 0x52U || in->f7 == 0x54U)) {
        sync_doubles(b, false);
        sync_regs(b);
        mov(b, 0, CTX);
        imm(b, 1, in->insn);
        call(b, (uintptr_t)aerovm_la64_jit_helper_fcmp_d);
        reload_vpins(b);
        sync_doubles(b, true);
        return;
    }
    if (in->opcode == 0x53U && in->f7 == 0x56U) {
        sync_doubles(b, false);
        sync_regs(b);
        mov(b, 0, CTX);
        imm(b, 1, in->insn);
        call(b, (uintptr_t)aerovm_la64_jit_helper_fp_conv);
        reload_vpins(b);
        sync_doubles(b, true);
        fp_dirty(b);
        return;
    }
    bool fused = in->opcode != 0x53;
    unsigned kind = in->f7 & ~1u;
    bool dbl = (in->f7 & 1) != 0;
    uint32_t type = dbl ? 0x400000 : 0;
    uint32_t cold[5], n = 0, done = 0;
    if (fused || kind == 0x2c || (kind <= 12 && !(kind & 3))) {
        unsigned inputs[] = {in->rs1, in->rs2, in->rs3};
        unsigned num = fused ? 3 : kind == 0x2c ? 1 : 2;
        for (unsigned j = 0; j < num; j++) {
            if (b->fp_slot[inputs[j]]) {
                rr(b, 0x1e604000, j, b->fp_slot[inputs[j]]);
                continue;
            }
            ld(b, j, rv_freg_off(inputs[j]));
            if (!dbl && (b->flags & TB_FLAG_LA64) == 0U) {
                rr(b, 0xd360fc00, 4, j);
                rr(b, 0x31000400, ZR, 4);
                cold[n++] = label(b, NE);
            }
            rr(b, dbl ? 0x9e670000 : 0x1e270000, j, j);
        }
        if (fused) {
            if (in->opcode & 8) rr(b, type | 0x1e214000, 0, 0);
            if (in->opcode & 4) rr(b, type | 0x1e214000, 2, 2);
            word(b, type | 0x1f010803);
        } else if (kind == 0x2c) word(b, type | 0x1e21c003);
        else {
            static const uint32_t ops[] = {0x1e212803,0x1e213803,0x1e210803,0x1e211803};
            word(b, type | ops[kind >> 2]);
        }
        rr(b, dbl ? 0x9e660000 : 0x1e260000, 3, 3);
        rr(b, dbl ? 0xd374f800 : 0xd3577800, 4, 3);
        rr(b, 0xf1000000 | ((dbl ? 2047 : 255) << 10), ZR, 4);
        cold[n++] = label(b, EQ);
        if (fused || jit_eff_rm(in->f3, b->flags) == 2) {
            cmp(b, 4, ZR);
            cold[n++] = label(b, EQ);
        }
        if (!dbl && (b->flags & TB_FLAG_LA64) == 0U) rr(b, 0xb2607c00, 3, 3);
        if (b->fp_slot[in->rd]) rr(b, 0x1e604000, b->fp_slot[in->rd], 3);
        else st(b, 3, rv_freg_off(in->rd));
        fp_dirty(b);
        done = label(b, 14);
    }
    for (unsigned j = 0; j < n; ++j) bind(b, cold[j]);
    sync_regs(b);
    mov(b, 0, CTX);
    imm(b, 1, in->insn);
    call(b, (uintptr_t)rv64_jit_helper_fp_mid);
    reload_vpins(b);
    if (b->slot[in->rd]) ld(b, b->slot[in->rd], rv_reg_off(in->rd));
    sync_doubles(b, true);
    if (done) bind(b, done);
}

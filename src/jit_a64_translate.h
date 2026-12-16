/* Pass 2. Guest PCs are always relative to the run-time entry PC, so
 * physical TBs may be shared by arbitrary virtual aliases. */
static int read_gpr(a64_t *b, unsigned g, int temp) {
    if (!g) return ZR;
    if (b->slot[g]) return b->slot[g];
    ld(b, temp, rv_reg_off(g));
    return temp;
}
static void write_gpr(a64_t *b, unsigned g, int src) {
    if (!g) return;
    if (b->slot[g]) {
        mov(b, b->slot[g], src);
        b->dirty |= 1u << g;
    } else st(b, src, rv_reg_off(g));
}
static void sync_doubles(a64_t *b, bool load) {
    for (int g = 0; g < 32; ++g) {
        if (b->fp_slot[g])
            rr(b, (load ? 0xfd400000 : 0xfd000000) | (rv_freg_off(g) << 7), b->fp_slot[g], CTX);
    }
}
static void sync_regs(a64_t *b) {
    sync_doubles(b, false);
    for (unsigned mask = b->dirty; mask; mask &= mask-1) {
        unsigned g = __builtin_ctz(mask);
        st(b, b->slot[g], rv_reg_off(g));
    }
}
static void cmp(a64_t *b, int a, int c) { rrr(b, 0xeb00001f, ZR, a, c); }
static void select_reg(a64_t *b, int d, int a, int c, unsigned cond) {
    rrr(b, 0x9a800000 | (cond << 12), d, a, c);
}
static void set_cond(a64_t *b, int d, unsigned cond) {
    rrr(b, 0x9a800400 | ((cond ^ 1) << 12), d, ZR, ZR);
}
static void bitop(a64_t *b, int d, int x, int y, unsigned op, bool extract) {
    if (extract) {
        rrr(b, 0x9ac02400, d, x, y); /* lsrv */
        rr(b, 0x92400000, d, d);
    } else {
        imm(b, 3, 1);
        rrr(b, 0x9ac02000, 3, 3, y);
        rrr(b, op == 0x14 ? 0xaa000000 : op == 0x24 ? 0x8a200000 : 0xca000000, d, x, 3);
    }
}
static void muldiv(a64_t *b, int d, int x, int y, unsigned f, uint32_t sf) {
    if (!f) rrr(b, sf | 0x1b007c00, d, x, y);
    else if (f == 1) rrr(b, 0x9b407c00, d, x, y);
    else if (f == 3) rrr(b, 0x9bc07c00, d, x, y);
    else if (f == 2) {
        rr(b, 0x937ffc00, 3, x); /* asr #63 */
        rrr(b, 0x8a000000, 3, 3, y);
        rrr(b, 0x9bc07c00, d, x, y);
        rrr(b, 0xcb000000, d, d, 3);
    } else {
        /* SDIV wraps MIN/-1. Division by zero returns 0 on Arm, -1
         * on RISC-V. MSUB gives the right remainder in both cases. */
        rrr(b, sf | ((f & 1) ? 0x1ac00800 : 0x1ac00c00), 3, x, y);
        if (f >= 6) rrr(b, sf | 0x1b008000 | (x << 10), d, 3, y);
        else {
            rrr(b, sf | 0x6b000000, ZR, y, ZR);
            rrr(b, sf | 0x5a801000, d, 3, ZR); /* csinv ne */
        }
    }
}
static void alu(a64_t *b, const jit_insn_t *in) {
    if (!in->rd) return;
    int d = b->slot[in->rd] ? b->slot[in->rd] : 0;
    unsigned f = in->f3, k = in->f7, n = in->insn >> 20;
    bool immediate = !(in->opcode & 32);
    bool w = (in->opcode & 8) != 0;
    uint32_t sf = w ? 0 : 0x80000000u;
    int x = read_gpr(b, in->rs1, 1);
    if (immediate && f == 0) {
        addi(b, d, x, jit_imm_i(in->insn));
    } else if (immediate && f == 1 && (n >> 4) == 0x60) {
        if (n == 0x604 || n == 0x605) rr(b, n == 0x604 ? 0x93401c00 : 0x93403c00, d, x);
        else if (n == 0x602) {
            rr(b, sf ? 0x9e670000 : 0x1e270000, 0, x);
            word(b, 0x0e205800); /* cnt v0.8b,v0.8b */
            word(b, 0x0e31b800); /* addv b0,v0.8b */
            rr(b, 0x0e013c00, d, 0);
        } else {
            if (n == 0x601) { rr(b, sf | 0x5ac00000, d, x); x = d; }
            rr(b, sf | 0x5ac01000, d, x);
        }
    } else if (immediate && f == 5 && n == 0x6b8) rr(b, 0xdac00c00, d, x);
    else if (immediate && f == 5 && n == 0x287) {
        rr(b, 0x9e670000, 0, x);
        word(b, 0x0e208c00); /* cmtst v0.8b,v0.8b,v0.8b */
        rr(b, 0x9e660000, d, 0);
    } else {
        int y;
        if (immediate) {
            y = 2;
            if (f == 1 || f == 5) {
                imm(b, y, n & 63);
                k &= ~1u;
            } else {
                imm(b, y, jit_imm_i(in->insn));
                k = 0;
            }
        } else y = read_gpr(b, in->rs2, 2);
        if (k == 1) muldiv(b, d, x, y, f, sf);
        else if (k == 4 && f == 4) rr(b, 0xd3403c00, d, x);
        else if (k == 4 || k == 0x10) {
            if (w) rr(b, 0xd3407c00, 3, x);
            if (immediate) rrr(b, 0x9ac02000, d, 3, y);
            else rrr(b, 0x8b000000 | ((f/2) << 10), d, y, w ? 3 : x);
            w = false;
        } else if (k == 5) {
            cmp(b, x, y);
            select_reg(b, d, x, y, (f & 1 ? LO : LT) ^ ((f >> 1) & 1));
        } else if (k == 0x14 || k == 0x24 || k == 0x34) bitop(b, d, x, y, k, f == 5);
        else if (k == 0x30) {
            if (f == 1) { rrr(b, 0xcb000000, 3, ZR, y); y = 3; }
            rrr(b, sf | 0x1ac02c00, d, x, y);
        } else if (f == 2 || f == 3) {
            cmp(b, x, y);
            set_cond(b, d, f == 2 ? LT : LO);
        } else {
            static const uint32_t base[] = {0x0b000000,0x1ac02000,0,0,0x4a000000,0x1ac02400,0x2a000000,0x0a000000};
            uint32_t op = base[f];
            if (k == 32) op += f == 0 ? 0x40000000 : f == 5 ? 0x400 : 0x200000;
            rrr(b, sf | op, d, x, y);
        }
    }
    if (w) rr(b, 0x93407c00, d, d);
    write_gpr(b, in->rd, d);
}

static void save_pc(a64_t *b, uint64_t pc) {
    addi(b, 5, PC, (int64_t)(pc - b->start));
    st(b, 5, CPU_OFF(pc));
}
static void exit_call(a64_t *b, uintptr_t fn) {
    mov(b, 0, CTX);
    call(b, fn);
    rrr(b, 0xcb000000, BUD, BUD, 0);
    leave(b);
}
static void slow(a64_t *b, const jit_insn_t *in, unsigned i, uintptr_t fn) {
    sync_regs(b);
    save_pc(b, in->pc);
    imm(b, 1, in->insn);
    imm(b, 2, in->len);
    imm(b, 3, i);
    exit_call(b, fn);
}
static void system_exit(a64_t *b, const jit_insn_t *in, unsigned i) {
    sync_regs(b);
    save_pc(b, in->pc);
    if (in->ikind == IKIND_ILLEGAL || in->insn == 0x100073) {
        bool bp = in->ikind != IKIND_ILLEGAL;
        imm(b, 1, bp ? RV_CAUSE_BREAKPOINT : RV_CAUSE_ILLEGAL_INSN);
        if (bp) mov(b, 2, 5);
        else imm(b, 2, in->insn);
        imm(b, 3, i);
        exit_call(b, (uintptr_t)rv64_jit_helper_trap);
    } else if (in->insn == 0x73 || in->insn == 0x10500073) {
        imm(b, 1, in->len);
        imm(b, 2, i);
        mov(b, 3, BUD);
        exit_call(b, in->insn == 0x73 ? (uintptr_t)rv64_jit_helper_ecall : (uintptr_t)rv64_jit_helper_wfi);
    } else if (in->opcode == 0x73 && in->f3 == 0) {
        imm(b, 1, in->insn);
        imm(b, 2, in->len);
        imm(b, 3, i);
        exit_call(b, (uintptr_t)rv64_jit_helper_priv);
    } else {
        imm(b, 1, in->insn);
        imm(b, 2, (i << 8) | in->len);
        mov(b, 3, BUD);
        exit_call(b, in->opcode == 0x73 ? (uintptr_t)rv64_jit_helper_csr : (uintptr_t)rv64_jit_helper_vec);
    }
}

#include "jit_a64_atomic.h"

static void fp_dirty(a64_t *b) {
    /* Pass 1 separates FP from writes to status CSRs. */
    if (b->fp_marked) return;
    b->fp_marked = true;
    ld(b, 4, CPU_OFF(mstatus));
    imm(b, 5, RV_MSTATUS_FS_DIRTY | RV_MSTATUS_SD);
    rrr(b, 0xaa000000, 4, 4, 5);
    st(b, 4, CPU_OFF(mstatus));
}

#include "jit_a64_fast.h"

/* x1 = VA, x2 = expected tag including the last byte. Refill preserves
 * cached guest registers. A null refill exits via the precise helper. */
static void translate_mem(a64_t *b, const jit_insn_t *in, unsigned i, bool store,
                          int disp, unsigned width, uintptr_t fn) {
    uint32_t reserved = 0;
    if (store) {
        memop(b, true, 5, CTX, CPU_OFF(res_valid), 2);
        cmp(b, 5, ZR);
        reserved = label(b, NE);
    }
    int base = read_gpr(b, in->rs1, 1);
    addi(b, 1, base, disp);
    addi(b, 2, 1, width-1);
    rr(b, 0x9274cc00, 2, 2);
    rr(b, 0xd34c5c00, 4, 1);
    ld(b, 3, store ? CPU_OFF(softmmu_w_active) : CPU_OFF(softmmu_r_active));
    rrr(b, 0x8b001000, 3, 3, 4);
    rr(b, 0xc8dffc00, 5, 3);
    cmp(b, 5, 2);
    uint32_t hit = label(b, EQ);
    mov(b, 0, CTX);
    call(b, store ? (uintptr_t)rv64_softmmu_fill_w : (uintptr_t)rv64_softmmu_fill_r);
    cmp(b, 0, ZR);
    uint32_t refill = label(b, NE);
    if (store) bind(b, reserved);
    slow(b, in, i, fn);
    bind(b, hit);
    memop(b, true, 0, 3, 8, 3);
    rrr(b, 0x8b000000, 0, 0, 1);
    bind(b, refill);
}

#include "jit_a64_vector.h"

static void memory(a64_t *b, const jit_insn_t *in, unsigned i) {
    bool store = (in->opcode & 32) != 0;
    bool fp = (in->opcode & 4) != 0;
    unsigned size = in->f3 & 3;
    uintptr_t fn = store ? (uintptr_t)rv64_jit_helper_st_slow : (uintptr_t)rv64_jit_helper_ld_slow;
    translate_mem(b, in, i, store, store ? jit_imm_s(in->insn) : jit_imm_i(in->insn), 1u << size, fn);
    if (store) {
        int v;
        if (fp) { ld(b, 2, rv_freg_off(in->rs2)); v = 2; }
        else v = read_gpr(b, in->rs2, 2);
        memop(b, false, v, 0, 0, size);
    } else {
        if (!fp && in->f3 < 3) rr(b, 0x39800000 | (size << 30), 1, 0);
        else memop(b, true, 1, 0, 0, size);
        if (fp) {
            if (size == 2) rr(b, 0xb2607c00, 1, 1);
            st(b, 1, rv_freg_off(in->rd));
            fp_dirty(b);
        } else write_gpr(b, in->rd, 1);
    }
}

/* Check the asynchronous exit word even on direct and pinned backedges. */
static void guard(a64_t *b, unsigned count, bool loop) {
    addi(b, 4, CTX, CPU_OFF(async_exit_flags));
    rr(b, 0x88dffc00, 4, 4);
    cmp(b, 4, ZR);
    uint32_t stop = label(b, NE);
    rr(b, 0xf1000000 | (count << 10), ZR, BUD);
    uint32_t ok = label(b, HS);
    bind(b, stop);
    if (loop) sync_regs(b);
    leave(b);
    bind(b, ok);
}

static void direct(a64_t *b, uint64_t dest, unsigned count) {
    addi(b, BUD, BUD, -(int)count);
    if (b->loop && dest == b->start) {
        jump(b, b->loop);
        return;
    }
    sync_regs(b);
    save_pc(b, dest);
    if (!b->unlinked) {
        _Static_assert(CPU_OFF(jit_last_patch_flags) == CPU_OFF(jit_last_patch_off)+4, "paired patch metadata");
        uint32_t patch = b->pos;
        word(b, A64_NOP);
        imm(b, 1, patch | ((uint64_t)b->flags << 32));
        st(b, 1, CPU_OFF(jit_last_patch_off));
        imm(b, 1, b->page);
        memop(b, false, 1, CTX, CPU_OFF(jit_last_patch_pa_page), 2);
        imm(b, 1, (dest >> 12) != (b->start >> 12));
        memop(b, false, 1, CTX, CPU_OFF(jit_last_patch_is_cross), 0);
    }
    leave(b);
}

static uint32_t a64_compile(rv64_jit_state_t *jit, const jit_insn_t *insns, unsigned count,
                            uint32_t flags, uint32_t page, uint16_t *score, bool loop,
                            bool unlinked, uint32_t start, uint32_t cap, uint64_t vtype) {
    a64_t code = {.jit=jit, .pos=start, .cap=cap, .start=insns->pc, .flags=flags,
                  .page=page, .unlinked=unlinked};
    a64_t *b = &code;
    word(b, 0xd503249f); /* bti j */
    if (!loop) guard(b, count, false);
    ld(b, PC, CPU_OFF(pc));
    for (int reg = 22; reg <= 28; reg++) {
        unsigned best = 0;
        for (unsigned g = 1; g < 32; ++g)
            if (score[g] > score[best]) best = g;
        if (!best) break;
        b->slot[best] = reg;
        score[best] = 0;
        ld(b, reg, rv_reg_off(best));
        if (loop) b->dirty |= 1u << best;
    }
    if (loop) {
        pin_doubles(b, insns, count);
        b->loop = b->pos;
        guard(b, count, true);
    }
    for (unsigned i = 0; i < count; ++i) {
        const jit_insn_t *in = &insns[i];
        uint64_t next = in->pc + in->len;
        if (in->ikind == IKIND_ILLEGAL) {
            system_exit(b, in, i);
            goto done;
        }
        /* Both instructions retire together. Single-step TBs contain only
         * one instruction, so folding cannot obscure a budget exit. */
        const jit_insn_t *next_in = i+1 < count ? in+1 : NULL;
        if (next_in && in->rd && (in->opcode == 0x37 || in->opcode == 0x17) &&
            next_in->opcode == 0x13 && !next_in->f3 &&
            next_in->rs1 == in->rd && next_in->rd == in->rd) {
            int64_t val = (int32_t)(in->insn & ~4095u) + (int64_t)jit_imm_i(next_in->insn);
            if (in->opcode == 0x37) imm(b, 0, val);
            else addi(b, 0, PC, (int64_t)(in->pc - b->start) + val);
            write_gpr(b, in->rd, 0);
            ++i;
            if (i+1 == count) direct(b, next_in->pc + next_in->len, count);
            continue;
        }
        switch (in->opcode) {
        case 0x37:
            imm(b, 0, (int32_t)(in->insn & ~4095u));
            write_gpr(b, in->rd, 0);
            break;
        case 0x17:
            addi(b, 0, PC, (int64_t)(in->pc - b->start) + (int32_t)(in->insn & ~4095u));
            write_gpr(b, in->rd, 0);
            break;
        case 0x13: case 0x1b: case 0x33: case 0x3b:
            alu(b, in);
            break;
        case 0x63: {
            static const unsigned cond[] = {EQ,NE,0,0,LT,GE,LO,HS};
            int x = read_gpr(b, in->rs1, 1), y = read_gpr(b, in->rs2, 2);
            cmp(b, x, y);
            uint32_t other = label(b, cond[in->f3] ^ 1);
            direct(b, in->pc + jit_imm_b(in->insn), i+1);
            bind(b, other);
            direct(b, next, i+1);
            goto done;
        }
        case 0x6f:
            addi(b, 0, PC, next - b->start);
            write_gpr(b, in->rd, 0);
            if (in->is_inlined_jal && i+1 < count) break;
            direct(b, in->pc + jit_imm_j(in->insn), i+1);
            goto done;
        case 0x67:
            addi(b, 1, read_gpr(b, in->rs1, 1), jit_imm_i(in->insn));
            rr(b, 0x927ff800, 1, 1);
            addi(b, 0, PC, next - b->start);
            write_gpr(b, in->rd, 0);
            sync_regs(b);
            st(b, 1, CPU_OFF(pc));
            addi(b, BUD, BUD, -(int)(i+1));
            if (unlinked) leave(b);
            else indirect(b);
            goto done;
        case 0x73:
            if (csr_fast(b, in)) break;
            system_exit(b, in, i);
            goto done;
        case 0x0f:
            word(b, 0xd5033bbf); /* dmb ish */
            break;
        case 0x2f:
            if ((flags & TB_FLAG_MPRV) && (flags & 3) == RV_PRIV_M) {
                slow(b, in, i, (uintptr_t)rv64_jit_helper_amo_slow);
                goto done;
            }
            atomic_mem(b, in, i);
            break;
        case 0x57: case 0x07: case 0x27:
            if (in->opcode == 0x57 || (in->f3 != 2 && in->f3 != 3)) {
                if (vec_fast(b, in, i, &vtype)) break;
                system_exit(b, in, i);
                goto done;
            }
            /* fall through */
        case 0x03: case 0x23:
            if ((flags & TB_FLAG_MPRV) && (flags & 3) == RV_PRIV_M) {
                slow(b, in, i, (in->opcode & 32) ? (uintptr_t)rv64_jit_helper_st_slow :
                                                    (uintptr_t)rv64_jit_helper_ld_slow);
                goto done;
            }
            memory(b, in, i);
            break;
        case 0x53: case 0x43: case 0x47: case 0x4b: case 0x4f:
            fp_op(b, in);
            break;
        default:
            system_exit(b, in, i);
            goto done;
        }
        if (i+1 == count) direct(b, next, count);
    }
done:
    if (b->overflow) return 0;
    a64_publish(jit, start, b->pos);
    return b->pos;
}

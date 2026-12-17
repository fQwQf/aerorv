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
    uint32_t mask = b->dirty;
    while (mask) {
        unsigned g = __builtin_ctz(mask);
        if (g < 31u && (mask & (1u << (g + 1u))) &&
            b->slot[g] && b->slot[g + 1u]) {
            stp_ctx(b, b->slot[g], b->slot[g + 1u], g * 8u);
            mask &= ~(3u << g);
        } else {
            st(b, b->slot[g], rv_reg_off(g));
            mask &= mask - 1u;
        }
    }
}
/* Caller-saved host registers used as extra self-loop guest GPR pins.
 * C helper calls may clobber them: spill before the call, reload after. */
static bool a64_is_vpin(int reg) {
    return (reg >= 7 && reg <= 15) || reg == 18 || reg == 30;
}
static void spill_vpins(a64_t *b) {
    for (unsigned g = 1; g < 32; ++g)
        if (a64_is_vpin(b->slot[g])) st(b, b->slot[g], rv_reg_off(g));
}
static void reload_vpins(a64_t *b) {
    for (unsigned g = 1; g < 32; ++g)
        if (a64_is_vpin(b->slot[g])) ld(b, b->slot[g], rv_reg_off(g));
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
static void a64_emit_shift_imm(a64_t *b, int d, int n, bool left, bool arith, bool w, unsigned sh) {
    uint32_t base, immr, imms;
    if (w) {
        base = arith ? 0x13000000u : 0x53000000u;
        imms = left ? (31u - sh) : 31u;
        immr = left ? ((32u - sh) & 31u) : (sh & 31u);
    } else {
        base = arith ? 0x93400000u : 0xd3400000u;
        imms = left ? (63u - sh) : 63u;
        immr = left ? ((64u - sh) & 63u) : (sh & 63u);
    }
    word(b, base | (immr << 16) | (imms << 10) | ((uint32_t)n << 5) | (uint32_t)d);
}
/* Encode a 64-bit value as an AArch64 logical bitmask immediate. */
static bool a64_encode_logical_imm(uint64_t val, uint32_t *out_N,
                                   uint32_t *out_immr, uint32_t *out_imms) {
    for (unsigned esize = 2; esize <= 64; esize <<= 1) {
        uint64_t mask = (esize == 64) ? ~0ULL : ((1ULL << esize) - 1ULL);
        uint64_t pat = val & mask;
        bool repeat = true;
        for (unsigned off = esize; off < 64; off += esize) {
            if (((val >> off) & mask) != pat) { repeat = false; break; }
        }
        if (!repeat) continue;
        if (pat == 0ULL || pat == mask) continue;
        unsigned ones = (unsigned)__builtin_popcountll(pat);
        if (ones == 0U || ones >= esize) continue;
        uint64_t omask = (ones == 64U) ? ~0ULL : ((1ULL << ones) - 1ULL);
        for (unsigned r = 0; r < esize; ++r) {
            uint64_t rot;
            if (r == 0) rot = omask & mask;
            else if (esize == 64) rot = (omask >> r) | (omask << (64 - r));
            else rot = ((omask >> r) | (omask << (esize - r))) & mask;
            if (rot == pat) {
                if (esize == 64) {
                    *out_N = 1U; *out_immr = r; *out_imms = ones - 1U;
                } else {
                    uint32_t upper = ((~(uint32_t)(esize - 1U) & 0x3FU) << 1) & 0x3FU;
                    *out_N = 0U; *out_immr = r;
                    *out_imms = upper | (ones - 1U);
                }
                return true;
            }
        }
    }
    return false;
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
    } else if (immediate && (f == 1 || f == 5) && !(w && (in->insn & (1u << 25))) &&
               ((f == 1 && (in->insn >> 26) == 0) ||
                (f == 5 && ((in->insn >> 26) == 0 || (in->insn >> 26) == 0x10)))) {
        unsigned shamt = (in->insn >> 20) & (w ? 31u : 63u);
        a64_emit_shift_imm(b, d, x, f == 1, (in->insn >> 26) == 0x10, w, shamt);
    } else if (immediate && !w && (f == 4 || f == 6 || f == 7)) {
        int64_t immv = jit_imm_i(in->insn);
        if (f == 4 && immv == -1) {
            word(b, 0xaa200000u | ((uint32_t)x << 16) | ((uint32_t)ZR << 5) | (uint32_t)d);
        } else {
            uint32_t N = 0, immr = 0, imms = 0;
            if (a64_encode_logical_imm((uint64_t)immv, &N, &immr, &imms)) {
                uint32_t base = (f == 7) ? 0x92000000u : (f == 6) ? 0xb2000000u : 0xd2000000u;
                word(b, base | (N << 22) | (immr << 16) | (imms << 10) |
                         ((uint32_t)x << 5) | (uint32_t)d);
            } else {
                int y = 2; imm(b, y, (uint64_t)immv);
                rrr(b, (f == 7) ? 0x8a000000u : (f == 6) ? 0xaa000000u : 0xca000000u,
                    d, x, y);
            }
        }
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
    if (w && !b->omit_sxtw) rr(b, 0x93407c00, d, d);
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
static void slow_body(a64_t *b, uint64_t pc, uint32_t insn, uint8_t len,
                      uint16_t idx, uintptr_t fn) {
    sync_regs(b);
    save_pc(b, pc);
    imm(b, 1, insn);
    imm(b, 2, len);
    imm(b, 3, idx);
    exit_call(b, fn);
}
static void slow(a64_t *b, const jit_insn_t *in, unsigned i, uintptr_t fn) {
    /* Emit only a branch in the hot path; the register spill, pc save and
     * helper call are appended in the TB's cold section at the end. */
    if (b->slow_n < A64_MAX_SLOW_JOBS) {
        a64_slow_job_t *j = &b->slow_jobs[b->slow_n++];
        j->branch_off = b->pos;
        j->pc = in->pc;
        j->insn = in->insn;
        j->idx = (uint16_t)i;
        j->len = in->len;
        j->fn = fn;
        word(b, 0x14000000u); /* placeholder B -> cold stub */
        return;
    }
    slow_body(b, in->pc, in->insn, in->len, (uint16_t)i, fn);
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

static void a64_patch_branch19(rv64_jit_state_t *jit, uint32_t off, uint32_t target) {
    uint32_t w = 0;
    memcpy(&w, jit->writable + off, 4);
    w |= ((uint32_t)((target - off) >> 2) & 0x7ffffu) << 5;
    memcpy(jit->writable + off, &w, 4);
}
/* x1 = VA, x2 = expected tag including the last byte. Refill preserves
 * cached guest registers. A null refill exits via the precise helper.
 * Hot path falls through on TLB hit; miss/refill and slow exit are emitted
 * in the TB cold section at the end. */
static void translate_mem(a64_t *b, const jit_insn_t *in, unsigned i, bool store,
                          int disp, unsigned width, uintptr_t fn) {
    int base = read_gpr(b, in->rs1, 1);
    addi(b, 1, base, disp);
    if (width == 1) {
        rr(b, 0x9274cc00, 2, 1);
    } else {
        addi(b, 2, 1, width-1);
        rr(b, 0x9274cc00, 2, 2);
    }
    rr(b, 0xd34c5c00, 4, 1);
    ld(b, 3, store ? CPU_OFF(softmmu_w_fast) : CPU_OFF(softmmu_r_active));
    rrr(b, 0x8b001000, 3, 3, 4);
    uint32_t reserved_br = 0;
    if (!b->jit->is_smp) {
        word(b, 0xa9400065u); /* ldp x5, x0, [x3] (tag, addend) */
        cmp(b, 5, 2);
    } else {
        ld_tag(b, 5, 3);
        cmp(b, 5, 2);
    }
    uint32_t miss_br = b->pos;
    word(b, 0x54000001u); /* b.ne cold miss */
    if (b->jit->is_smp) {
        memop(b, true, 0, 3, 8, 3);
    }
    if (b->mem_n >= A64_MAX_MEM_JOBS) {
        b->overflow = true;
        return;
    }
    a64_mem_job_t *j = &b->mem_jobs[b->mem_n++];
    j->miss_br = miss_br;
    j->reserved_br = reserved_br;
    j->resume_off = b->pos;
    j->pc = in->pc;
    j->insn = in->insn;
    j->idx = (uint16_t)i;
    j->len = in->len;
    j->is_store = store ? 1U : 0U;
    j->fn = fn;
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
        rrr(b, 0x38206800u | (size << 30), v, 0, 1); /* str [x0 addend + x1 va] */
    } else {
        if (!fp && in->f3 < 3) rrr(b, 0x38a06800u | (size << 30), 1, 0, 1);
        else rrr(b, 0x38606800u | (size << 30), 1, 0, 1);
        if (fp) {
            if (size == 2) rr(b, 0xb2607c00, 1, 1);
            st(b, 1, rv_freg_off(in->rd));
            fp_dirty(b);
        } else write_gpr(b, in->rd, 1);
    }
}

/* Check the asynchronous exit word even on direct and pinned backedges. */
static void guard(a64_t *b, unsigned count, bool loop) {
    if (!b->jit->is_smp) {
        memop(b, true, 4, CTX, CPU_OFF(async_exit_flags), 2);
        b->cold_lbl0 = b->pos;
        word(b, 0x35000000u | 4u); /* cbnz w4 */
    } else {
        addi(b, 4, CTX, CPU_OFF(async_exit_flags));
        rr(b, 0x88dffc00, 4, 4);
        b->cold_lbl0 = b->pos;
        word(b, 0x35000000u | 4u);
    }
    rr(b, 0xf1000000 | (count << 10), ZR, BUD);
    b->cold_lbl1 = b->pos;
    word(b, 0x54000000u | LO); /* b.lo budget exit */
    b->has_cold = true;
    b->cold_sync = loop;
}

static void direct(a64_t *b, uint64_t dest, unsigned count) {
    addi(b, BUD, BUD, -(int)count);
    if (b->loop && dest == b->start) {
        jump(b, b->loop);
        return;
    }
    sync_regs(b);
    addi(b, PC, PC, (int64_t)(dest - b->start));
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
    /* Only reached when the exit has not been patched into a direct B. */
    st(b, PC, CPU_OFF(pc));
    leave(b);
}

/* Decode RV64 immediate shifts. opcode 0x13 = 64-bit, 0x1b = 32-bit W. */
typedef struct { bool w, left, arith; unsigned sh; } a64_shift_t;
static bool a64_decode_shift(const jit_insn_t *in, a64_shift_t *out) {
    if (in->ikind != IKIND_INLINE) return false;
    if (in->opcode != 0x13 && in->opcode != 0x1b) return false;
    if (in->f3 != 1 && in->f3 != 5) return false;
    bool w = in->opcode == 0x1b;
    unsigned f6 = (in->insn >> 26) & 0x3fu;
    if (w && ((in->insn >> 25) & 1u)) return false;
    unsigned sh = (in->insn >> 20) & (w ? 31u : 63u);
    if (in->f3 == 1) {
        if (f6 != 0) return false;
        out->left = true; out->arith = false;
    } else {
        if (f6 == 0) { out->left = false; out->arith = false; }
        else if (f6 == 0x10) { out->left = false; out->arith = true; }
        else return false;
    }
    out->w = w; out->sh = sh;
    return true;
}
/* Decode RV64I/M register-register integer ADD/SUB(XOR/OR/AND) with f7=0. */
static bool a64_decode_combine(const jit_insn_t *in, bool *w, unsigned *f3) {
    if (in->ikind != IKIND_INLINE) return false;
    if (in->opcode != 0x33 && in->opcode != 0x3b) return false;
    *w = in->opcode == 0x3b;
    *f3 = in->f3;
    if (in->f3 == 0) return in->f7 == 0 || in->f7 == 0x20;
    /* RV64 has no 32-bit logical word ops; only ADDW/SUBW are valid W combines. */
    if (*w) return false;
    if (in->f3 == 4 || in->f3 == 6 || in->f3 == 7) return in->f7 == 0;
    return false;
}
static bool a64_state_observing(const jit_insn_t *in) {
    switch (in->opcode) {
    case 0x03: case 0x23: case 0x2f: case 0x07: case 0x27:
    case 0x53: case 0x57: case 0x43: case 0x47: case 0x4b: case 0x4f:
    case 0x73:
        return true;
    default:
        return false;
    }
}
static bool a64_reads_gpr(const jit_insn_t *in, unsigned g) {
    switch (in->opcode) {
    case 0x13: case 0x1b: return in->rs1 == g;
    case 0x33: case 0x3b: return in->rs1 == g || in->rs2 == g;
    case 0x03: case 0x67: return in->rs1 == g;
    case 0x23: case 0x2f: case 0x63: return in->rs1 == g || in->rs2 == g;
    case 0x37: case 0x17: case 0x6f: return false;
    default: return true;
    }
}
static bool a64_writes_gpr(const jit_insn_t *in, unsigned g) {
    switch (in->opcode) {
    case 0x37: case 0x17: case 0x6f:
    case 0x13: case 0x1b: case 0x33: case 0x3b:
        return in->rd == g;
    default:
        return false;
    }
}
/* True if the value of guest GPR g after insns[start-1] is provably
 * overwritten before any read, trap point or TB exit. */
static bool a64_reg_dead_after(const jit_insn_t *insns, unsigned count, unsigned start, unsigned g) {
    if (g == 0) return true;
    for (unsigned k = start; k < count; ++k) {
        const jit_insn_t *in = &insns[k];
        if (in->ikind != IKIND_INLINE) return false;
        if (a64_reads_gpr(in, g)) return false;
        if (a64_state_observing(in)) return false;
        if (in->opcode == 0x63 || in->opcode == 0x67 ||
            (in->opcode == 0x6f && !in->is_inlined_jal)) return false;
        if (a64_writes_gpr(in, g)) return true;
    }
    return false;
}
static void a64_emit_shifted_alu(a64_t *b, unsigned f3, uint8_t f7, bool w,
                                 int d, int n, int m, unsigned stype, unsigned sh) {
    uint32_t base;
    if (f3 == 0) {
        if (f7 == 0x20) base = w ? 0x4b000000u : 0xcb000000u;
        else            base = w ? 0x0b000000u : 0x8b000000u;
    } else if (f3 == 4) base = w ? 0x4a000000u : 0xca000000u;
    else if (f3 == 6) base = w ? 0x2a000000u : 0xaa000000u;
    else               base = w ? 0x0a000000u : 0x8a000000u;
    word(b, base | (stype << 22) | ((uint32_t)m << 16) | (sh << 10) |
             ((uint32_t)n << 5) | (uint32_t)d);
}
static void a64_emit_ror(a64_t *b, bool w, int d, int n, unsigned rot) {
    word(b, (w ? 0x13800000u : 0x93c00000u) | ((uint32_t)n << 16) |
             (rot << 10) | ((uint32_t)n << 5) | (uint32_t)d);
}
/* Peephole fusions over the decoded micro-array:
 *  - SLLI/SRLI/SRAI + ADD/SUB/XOR/OR/AND -> single shifted AArch64 ALU op
 *  - logical shift pair + ADD/OR/XOR -> single ROR/EXTR
 * Returns number of extra instructions consumed (0, 2 or 3). */
typedef struct { uint8_t valid, src, sh, w; } a64_rot_t;
static unsigned a64_try_fuse_alu(a64_t *b, const jit_insn_t *insns, unsigned i,
                                 unsigned count, const uint8_t *omit_ext,
                                 const uint8_t *skip, const a64_rot_t *rot) {
    if (skip[i] || rot[i].valid) return 0;
    const jit_insn_t *sh1 = &insns[i];
    a64_shift_t s1;
    if (!a64_decode_shift(sh1, &s1)) return 0;
    if (i + 1 >= count || skip[i + 1] || rot[i + 1].valid) return 0;
    const jit_insn_t *cb = &insns[i + 1];
    bool cw; unsigned cf3;
    if (!a64_decode_combine(cb, &cw, &cf3) || s1.w != cw) return 0;
    if (!sh1->rd || !cb->rd) return 0;
    if (!(cb->rs1 == sh1->rd || cb->rs2 == sh1->rd)) return 0;
    if (cb->rs1 == sh1->rd && cb->rs2 == sh1->rd) return 0;
    unsigned other = (cb->rs1 == sh1->rd) ? cb->rs2 : cb->rs1;
    if (cf3 == 0 && cb->f7 == 0x20 && cb->rs2 != sh1->rd) return 0;
    if (cb->rd != sh1->rd && !a64_reg_dead_after(insns, count, i + 2, sh1->rd)) return 0;
    int d = b->slot[cb->rd] ? b->slot[cb->rd] : 0;
    int rm = read_gpr(b, sh1->rs1, 2);
    int rn = read_gpr(b, other, 1);
    unsigned stype = s1.left ? 0u : (s1.arith ? 2u : 1u);
    a64_emit_shifted_alu(b, cf3, cb->f7, cw, d, rn, rm, stype, s1.sh);
    if (cw && !omit_ext[i + 1]) rr(b, 0x93407c00, d, d);
    write_gpr(b, cb->rd, d);
    return 2;
}

/* Backward 32-bit upper-half requirement analysis. RV64 *W ops sign-extend
 * bit 31 into the upper half, while AArch64 W ops zero-extend. A W result
 * only needs SXTW when some later consumer (or an observable state point)
 * can read the upper 32 bits before the register is overwritten. */
static void a64_analyze_upper32(const jit_insn_t *insns, unsigned count, uint8_t *omit_ext) {
    uint32_t need_full = 0xFFFFFFFFu;
    for (int i = (int)count - 1; i >= 0; --i) {
        const jit_insn_t *in = &insns[i];
        uint32_t rd = in->rd, rs1 = in->rs1, rs2 = in->rs2;
        switch (in->opcode) {
        case 0x03: case 0x23: case 0x2f: case 0x07: case 0x27:
        case 0x53: case 0x57: case 0x43: case 0x47: case 0x4b: case 0x4f:
        case 0x73:
            /* May trap or call a helper mid-TB: architectural state at any
             * point during the instruction is fully observable. */
            need_full = 0xFFFFFFFFu;
            break;
        case 0x13: case 0x33: {
            /* A 64-bit integer op whose result is only consumed as a low
             * 32-bit value can be treated as a 32-bit producer: its low half
             * depends only on the low halves of its operands. Bitwise ops,
             * add/sub and mul have this property; shifts and comparisons do
             * not (right shifts read the upper half, comparisons compare all
             * 64 bits). */
            bool narrow = false;
            unsigned f3 = in->f3, f7 = in->f7;
            if (in->opcode == 0x13) {
                narrow = (f3 == 0 || f3 == 4 || f3 == 6 || f3 == 7);
            } else if (f7 == 0) {
                narrow = (f3 == 0 || f3 == 4 || f3 == 6 || f3 == 7);
            } else if (f7 == 0x20) {
                narrow = (f3 != 5); /* add/sub and logical bitwise variants */
            } else if (f7 == 0x01) {
                narrow = (f3 == 0); /* MUL low half */
            }
            bool low_only = rd != 0 && !(need_full & (1u << rd)) && narrow;
            if (rd) need_full &= ~(1u << rd);
            if (!low_only) {
                if (rs1) need_full |= 1u << rs1;
                if (in->opcode == 0x33 && rs2) need_full |= 1u << rs2;
            }
            break;
        }
        case 0x1b: case 0x3b: {
            bool omit = rd != 0 && !(need_full & (1u << rd));
            omit_ext[i] = (uint8_t)omit;
            if (rs1 || (in->opcode == 0x3b && rs2)) { /* low-32-only source reads */ }
            if (rd) need_full &= ~(1u << rd);
            break;
        }
        case 0x37: case 0x17: case 0x6f:
            if (rd) need_full &= ~(1u << rd);
            break;
        case 0x67:
            if (rd) need_full &= ~(1u << rd);
            if (rs1) need_full |= 1u << rs1;
            break;
        case 0x63:
            if (rs1) need_full |= 1u << rs1;
            if (rs2) need_full |= 1u << rs2;
            break;
        case 0x0f:
            break;
        default:
            need_full = 0xFFFFFFFFu;
            break;
        }
    }
}

/* Find sign/rotate idioms beyond the adjacent 3-instruction window.
 * The C compiler frequently interleaves independent shifts of the same
 * source and only combines (x >> r) + (x << (W-r)) several instructions
 * later. Mark the two shifts as skipped and attach a single ROR to the
 * combining instruction. Only pure ALU instructions may sit between them;
 * shift temporaries must be unobservable and dead after the combine. */
static bool a64_pure_alu(const jit_insn_t *in) {
    if (in->ikind != IKIND_INLINE) return false;
    switch (in->opcode) {
    case 0x13: case 0x17: case 0x1b: case 0x33: case 0x37: case 0x3b:
        return true;
    default:
        return false;
    }
}
static void a64_find_rotates(const jit_insn_t *insns, unsigned count,
                             uint8_t *skip, a64_rot_t *rot) {
    /* skip[i]: 0 = normal, 1 = omit shift (its result is dead), 2 = shift
     * kept for its own architectural value but reserved by a rotate. */
    memset(skip, 0, count);
    memset(rot, 0, count * sizeof(*rot));
    for (unsigned i = 0; i < count; ++i) {
        if (skip[i]) continue;
        const jit_insn_t *sh1 = &insns[i];
        a64_shift_t s1;
        if (!a64_decode_shift(sh1, &s1)) continue;
        if (!sh1->rd || !sh1->rs1 || sh1->rd == sh1->rs1) continue;
        unsigned jmax = i + 5u < count ? i + 5u : count - 1u;
        bool found = false;
        for (unsigned j = i + 1u; j <= jmax && !found; ++j) {
            if (skip[j] || rot[j].valid) continue;
            const jit_insn_t *sh2 = &insns[j];
            a64_shift_t s2;
            if (!a64_decode_shift(sh2, &s2)) continue;
            if (s1.w != s2.w || s1.left == s2.left) continue;
            if (!s1.sh || !s2.sh || s1.sh + s2.sh != (s1.w ? 32u : 64u)) continue;
            if (sh1->rs1 != sh2->rs1) continue;
            if (!sh2->rd || sh1->rd == sh2->rd) continue;
            if (sh2->rd == sh2->rs1) continue;
            unsigned kmax = j + 4u;
            if (kmax >= count) kmax = count - 1u;
            for (unsigned k = j + 1u; k <= kmax; ++k) {
                if (skip[k] || rot[k].valid) continue;
                const jit_insn_t *cb = &insns[k];
                bool cw; unsigned cf3;
                if (!a64_decode_combine(cb, &cw, &cf3) || cw != s1.w) continue;
                if (!cb->rd) continue;
                bool ops_ok = (cb->rs1 == sh1->rd && cb->rs2 == sh2->rd) ||
                              (cb->rs1 == sh2->rd && cb->rs2 == sh1->rd);
                bool op_ok = (cf3 == 0 && cb->f7 == 0) || cf3 == 4 || cf3 == 6;
                if (!ops_ok || !op_ok) continue;
                bool skip1, skip2;
                if (cb->rd == sh1->rd) {
                    skip1 = true; /* combine overwrites this temp */
                    skip2 = a64_reg_dead_after(insns, count, k + 1u, sh2->rd);
                } else if (cb->rd == sh2->rd) {
                    skip2 = true;
                    skip1 = a64_reg_dead_after(insns, count, k + 1u, sh1->rd);
                } else {
                    skip1 = a64_reg_dead_after(insns, count, k + 1u, sh1->rd);
                    skip2 = a64_reg_dead_after(insns, count, k + 1u, sh2->rd);
                    if (!skip1 && !skip2) continue; /* ROR would replace only the add */
                }
                bool ok = true;
                for (unsigned t = i + 1u; t < k && ok; ++t) {
                    if (t == j) continue;
                    if (skip[t] == 1u) continue; /* omitted shift has no live effect */
                    const jit_insn_t *mid = &insns[t];
                    if (!a64_pure_alu(mid)) { ok = false; break; }
                    if (rot[t].valid) {
                        /* This intervening instruction is already folded to ROR and
                         * only reads rot[t].src at runtime. */
                        if (rot[t].src == sh1->rd || rot[t].src == sh2->rd ||
                            a64_writes_gpr(mid, sh1->rd) || a64_writes_gpr(mid, sh2->rd) ||
                            a64_writes_gpr(mid, sh1->rs1)) {
                            ok = false;
                            break;
                        }
                    } else if (a64_reads_gpr(mid, sh1->rd) || a64_writes_gpr(mid, sh1->rd) ||
                        a64_reads_gpr(mid, sh2->rd) || a64_writes_gpr(mid, sh2->rd) ||
                        a64_writes_gpr(mid, sh1->rs1)) {
                        ok = false;
                        break;
                    }
                }
                if (!ok) continue;
                skip[i] = skip1 ? 1u : 2u;
                skip[j] = skip2 ? 1u : 2u;
                rot[k].valid = 1u;
                rot[k].src = sh1->rs1;
                rot[k].sh = (uint8_t)(s1.left ? s2.sh : s1.sh);
                rot[k].w = s1.w ? 1u : 0u;
                found = true;
                break;
            }
        }
    }
}

static uint32_t a64_compile(rv64_jit_state_t *jit, const jit_insn_t *insns, unsigned count,
                            uint32_t flags, uint32_t page, uint16_t *score, bool loop,
                            bool unlinked, uint32_t start, uint32_t cap, uint64_t vtype) {
    a64_t code = {.jit=jit, .pos=start, .cap=cap, .start=insns->pc, .flags=flags,
                  .page=page, .unlinked=unlinked};
    a64_t *b = &code;
    word(b, 0xd503249f); /* bti j */
    if (!loop) guard(b, count, false);
    static const int pinned_slots[] = {22, 23, 24, 25, 26, 27, 28, 29, 10, 11, 12, 13, 14, 15, 18, 30, 7, 8, 9};
    bool has_atomic = false;
    for (unsigned i = 0; i < count; ++i)
        if (insns[i].opcode == 0x2f) { has_atomic = true; break; }
    uint8_t sel_g[20], sel_r[20];
    unsigned nsel = 0;
    unsigned npins = sizeof(pinned_slots) / sizeof(pinned_slots[0]);
    unsigned min_score = loop ? 1U : 3U;
    for (unsigned ps = 0; ps < npins; ++ps) {
        int reg = pinned_slots[ps];
        if (has_atomic && reg >= 7 && reg <= 9) continue;
        unsigned best = 0;
        for (unsigned g = 1; g < 32; ++g)
            if (score[g] > best && score[g] >= min_score) best = g;
        if (!best) break;
        b->slot[best] = reg;
        score[best] = 0;
        if (loop) b->dirty |= 1u << best;
        sel_g[nsel] = (uint8_t)best;
        sel_r[nsel] = (uint8_t)reg;
        ++nsel;
    }
    /* Load pinned guest regs, pairing consecutive slots with LDP. */
    for (unsigned a = 1; a < nsel; ++a) {
        uint8_t g = sel_g[a], r = sel_r[a];
        unsigned j = a;
        while (j > 0 && sel_g[j - 1] > g) {
            sel_g[j] = sel_g[j - 1]; sel_r[j] = sel_r[j - 1]; --j;
        }
        sel_g[j] = g; sel_r[j] = r;
    }
    for (unsigned k = 0; k < nsel;) {
        if (k + 1 < nsel && sel_g[k + 1] == sel_g[k] + 1u) {
            ldp_ctx(b, sel_r[k], sel_r[k + 1], (unsigned)sel_g[k] * 8u);
            k += 2;
        } else {
            ld(b, sel_r[k], rv_reg_off(sel_g[k]));
            ++k;
        }
    }
    if (loop) {
        pin_doubles(b, insns, count);
        b->loop = b->pos;
        guard(b, count, true);
    }
    uint8_t omit_ext[RV_JIT_MAX_TB_INSNS];
    memset(omit_ext, 0, count);
    a64_analyze_upper32(insns, count, omit_ext);
    uint8_t skip_rot[RV_JIT_MAX_TB_INSNS];
    a64_rot_t rot[RV_JIT_MAX_TB_INSNS];
    a64_find_rotates(insns, count, skip_rot, rot);
    for (unsigned i = 0; i < count; ++i) {
        const jit_insn_t *in = &insns[i];
        if (skip_rot[i] == 1u) continue;
        b->omit_sxtw = omit_ext[i] != 0;
        uint64_t next = in->pc + in->len;
        if (rot[i].valid) {
            int d = b->slot[in->rd] ? b->slot[in->rd] : 0;
            int n = read_gpr(b, rot[i].src, 1);
            a64_emit_ror(b, rot[i].w != 0, d, n, rot[i].sh);
            if (rot[i].w && !omit_ext[i]) rr(b, 0x93407c00, d, d);
            write_gpr(b, in->rd, d);
            if (i + 1u == count) direct(b, next, count);
            continue;
        }
        if (in->ikind == IKIND_ILLEGAL) {
            system_exit(b, in, i);
            goto done;
        }
        /* Peephole fusions before generic per-op lowering. */
        unsigned fused = (skip_rot[i] == 0u)
            ? a64_try_fuse_alu(b, insns, i, count, omit_ext, skip_rot, rot) : 0u;
        if (fused) {
            i += fused - 1;
            if (i + 1 == count) {
                const jit_insn_t *last = &insns[i];
                direct(b, last->pc + last->len, count);
            }
            continue;
        }
        /* Both instructions retire together. Single-step TBs contain only
         * one instruction, so folding cannot obscure a budget exit. */
        const jit_insn_t *next_in = i+1 < count ? in+1 : NULL;
        /* PC-relative AUIPC + JALR (PIE call/return idiom) -> direct chainable branch. */
        if (next_in && in->opcode == 0x17 && in->rd && next_in->opcode == 0x67 &&
            next_in->rs1 == in->rd && next_in->ikind == IKIND_INLINE) {
            int64_t hi = (int64_t)(int32_t)(in->insn & ~4095u);
            uint64_t target = ((in->pc + hi + (int64_t)jit_imm_i(next_in->insn)) & ~1ULL);
            if (in->rd != next_in->rd) {
                addi(b, 0, PC, (int64_t)(in->pc - b->start) + hi);
                write_gpr(b, in->rd, 0);
            }
            if (next_in->rd) {
                addi(b, 0, PC, (int64_t)(next_in->pc + next_in->len - b->start));
                write_gpr(b, next_in->rd, 0);
            }
            direct(b, target, (unsigned)i + 2U);
            goto done;
        }
        if (next_in && in->rd && (in->opcode == 0x37 || in->opcode == 0x17) &&
            ((next_in->opcode == 0x13 && !next_in->f3) ||
             (in->opcode == 0x37 && next_in->opcode == 0x1b && !next_in->f3)) &&
            next_in->rs1 == in->rd && next_in->rd == in->rd) {
            int64_t val;
            if (next_in->opcode == 0x1b) {
                /* LUI + ADDIW: truncate to 32 bits, then sign-extend bit 31. */
                uint32_t v32 = (uint32_t)(in->insn & ~4095u) + (uint32_t)jit_imm_i(next_in->insn);
                val = (int64_t)(int32_t)v32;
            } else {
                val = (int32_t)(in->insn & ~4095u) + (int64_t)jit_imm_i(next_in->insn);
            }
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
            addi(b, BUD, BUD, -(int)(i+1));
            if (unlinked) { st(b, 1, CPU_OFF(pc)); leave(b); }
            else {
                bool is_ret = (in->rd == 0U && in->rs1 == 1U && jit_imm_i(in->insn) == 0);
                int slot = -1;
                if (!is_ret && b->jit->ic_used < RV_JIT_IC_SIZE)
                    slot = (int)b->jit->ic_used++;
                indirect(b, slot);
            }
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
    for (uint16_t sj = 0; sj < b->slow_n; ++sj) {
        a64_slow_job_t *j = &b->slow_jobs[sj];
        uint32_t target = b->pos;
        uint32_t insn_word = 0x14000000u | (((target - j->branch_off) >> 2) & 0x03ffffffu);
        memcpy(jit->writable + j->branch_off, &insn_word, 4);
        slow_body(b, j->pc, j->insn, j->len, j->idx, j->fn);
    }
    if (b->overflow) return 0;
    for (uint16_t mj = 0; mj < b->mem_n; ++mj) {
        a64_mem_job_t *j = &b->mem_jobs[mj];
        uint32_t target = b->pos;
        a64_patch_branch19(jit, j->miss_br, target);
        if (j->reserved_br) a64_patch_branch19(jit, j->reserved_br, target);
        spill_vpins(b);
        st(b, 1, CPU_OFF(jit_mem_va));
        mov(b, 0, CTX);
        call(b, j->is_store ? (uintptr_t)rv64_softmmu_fill_w : (uintptr_t)rv64_softmmu_fill_r);
        reload_vpins(b);
        ld(b, 1, CPU_OFF(jit_mem_va));
        cmp(b, 0, ZR);
        uint32_t ok_br = b->pos;
        word(b, 0xb5000000u); /* cbnz x0 -> refill ok */
        slow_body(b, j->pc, j->insn, j->len, j->idx, j->fn);
        a64_patch_branch19(jit, ok_br, b->pos);
        rrr(b, 0xcb000000, 0, 0, 1); /* addend = host_ptr - va */
        uint32_t back = b->pos;
        word(b, 0x14000000u | (((j->resume_off - back) >> 2) & 0x03ffffffu));
    }
    if (b->overflow) return 0;
    if (b->has_cold) {
        bind(b, b->cold_lbl0);
        bind(b, b->cold_lbl1);
        st(b, PC, CPU_OFF(pc));
        if (b->cold_sync) sync_regs(b);
        leave(b);
    }
    if (b->overflow) return 0;
    a64_publish(jit, start, b->pos);
    return b->pos;
}

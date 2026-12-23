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
    return (reg >= 7 && reg <= 15) || reg == 30 ||
#if RV_JIT_A64_X18_PIN
           reg == 18;
#else
           false;
#endif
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
    if (immediate && in->jal_link_off >= 3U) {
        if (in->jal_link_off == 3U) {
            uint64_t hi = (uint64_t)(uint32_t)((int32_t)in->insn >> 12) << 32;
            int x_lu = read_gpr(b, in->rd, 1);
            rr(b, 0x53007c00u, d, x_lu);
            if (hi) { imm(b, 2, (int64_t)hi); rrr(b, 0xaa000000u, d, d, 2); }
        } else if (in->jal_link_off == 4U) {
            uint64_t hi = ((uint64_t)((in->insn >> 20) & 0xFFFU)) << 52;
            imm(b, 2, 0x000FFFFFFFFFFFFFLL);
            rrr(b, 0x8a000000u, d, x, 2);
            if (hi) { imm(b, 2, (int64_t)hi); rrr(b, 0xaa000000u, d, d, 2); }
        } else if (in->jal_link_off == 6U) { /* BSTRPICK.D -> UBFX Xd, Xn, #lsb, #width */
            uint32_t imm12 = (in->insn >> 20) & 0xFFFU;
            uint32_t msb = (imm12 >> 6) & 0x3FU;
            uint32_t lsb = imm12 & 0x3FU;
            word(b, 0xd3400000u | (lsb << 16) | (msb << 10) | ((uint32_t)x << 5) | (uint32_t)d);
        } else if (in->jal_link_off == 9U) { /* ADDU16I.D */
            int32_t simm32 = (int32_t)(in->insn & 0xFFFF0000U);
            addi(b, d, x, simm32);
        } else if (in->jal_link_off == 11U) { /* LA64 CPUCFG rd, rj */
            rr(b, 0x53007c00u, 2, x);
            imm(b, 3, 0x14);
            cmp(b, 2, 3);
            mov(b, d, ZR);
            uint32_t oor = label(b, HS);
            addi(b, 3, CTX, (int64_t)offsetof(aerovm_cpu_t, la64.cpucfg));
            rrr(b, 0xb8607800u, d, 3, 2);
            bind(b, oor);
        } else { /* jal_link_off == 10U: REVB.4H (0) / REVB.2W (1) / REVH.2W (2) / REVH.D (3) */
            uint32_t kind = (in->insn >> 20) & 3U;
            if (kind == 0U) {
                rr(b, 0xdac00400u, d, x);
            } else if (kind == 1U) {
                rr(b, 0xdac00800u, d, x);
            } else if (kind == 2U) {
                rr(b, 0xdac00800u, d, x);
                rr(b, 0xdac00400u, d, d);
            } else {
                rr(b, 0xdac00c00u, d, x);
                rr(b, 0xdac00400u, d, d);
            }
        }
        write_gpr(b, in->rd, d);
        return;
    }
    if (!immediate && (k == 0x02U || k == 0x03U)) {
        int y = read_gpr(b, in->rs2, 2);
        if (k == 0x03U && !w && f == 1U) { /* BYTEPICK.D -> EXTR Xd, Xm(y), Xn(x), #sh */
            uint32_t sh = in->jal_link_off & 63U;
            word(b, 0x93c00000u | ((uint32_t)y << 16) | (sh << 10) | ((uint32_t)x << 5) | (uint32_t)d);
            write_gpr(b, in->rd, d);
            return;
        }
        if (k == 0x03U) { /* BSTRINS.D / BSTRINS.W */
            uint32_t msb = w ? ((in->jal_link_off >> 5) & 0x1FU) : ((in->jal_link_off >> 6) & 0x3FU);
            uint32_t lsb = w ? (in->jal_link_off & 0x1FU) : (in->jal_link_off & 0x3FU);
            uint32_t width = msb - lsb + 1U;
            uint64_t fmask = (width >= 64U) ? ~0ULL : ((1ULL << width) - 1ULL);
            uint64_t smask = fmask << lsb;
            mov(b, 3, x);
            uint32_t bfi_base = w ? 0x33000000u : 0xb3400000u;
            uint32_t mod = w ? 32U : 64U;
            uint32_t immr = (mod - lsb) & (mod - 1U);
            uint32_t imms = width - 1U;
            (void)smask;
            word(b, bfi_base | (immr << 16) | (imms << 10) | ((uint32_t)y << 5) | 3U);
            if (w && !b->omit_sxtw) rr(b, 0x93407c00u, d, 3);
            else mov(b, d, 3);
            write_gpr(b, in->rd, d);
            return;
        }
        if (w) {
            if (f == 4U) { /* REVB.2H: REV16 Wd, Wn */
                rr(b, 0x5ac00400u, d, x);
            } else if (f == 5U) { /* MULH.W: SMULL Xd, Wn, Wm + ASR Xd, Xd, #32 */
                rrr(b, 0x9b207c00u, d, x, y);
                a64_emit_shift_imm(b, d, d, false, true, false, 32U);
            } else if (f == 6U) { /* MULH.WU: UMULL Xd, Wn, Wm + LSR Xd, Xd, #32 */
                rrr(b, 0x9ba07c00u, d, x, y);
                a64_emit_shift_imm(b, d, d, false, false, false, 32U);
            } else { /* ALSL.W: ADD Wd, Wm, Wn, LSL #(f+1) */
                word(b, 0x0b000000u | ((uint32_t)x << 16) | ((f + 1U) << 10) | ((uint32_t)y << 5) | (uint32_t)d);
            }
            if (f != 5U && !b->omit_sxtw) rr(b, 0x93407c00u, d, d);
        } else {
            if (f == 0U)      rrr(b, 0x9b207c00u, d, x, y); /* smull xd, wn, wm */
            else if (f == 1U) rrr(b, 0x9ba07c00u, d, x, y); /* umull xd, wn, wm */
            else if (f == 2U) rrr(b, 0x8b001000u, d, y, x); /* add xd, xm, xn, lsl #4 */
            else if (f == 3U) { rrr(b, 0xaa000000u, d, x, y); word(b, 0xaa2003e0u | ((uint32_t)d << 16) | (uint32_t)d); }
            else { /* f = 4..7: ALSL.WU: ADD Wd, Wm, Wn, LSL #(f-3) (auto zero-extends to Xd) */
                word(b, 0x0b000000u | ((uint32_t)x << 16) | ((f - 3U) << 10) | ((uint32_t)y << 5) | (uint32_t)d);
            }
        }
        write_gpr(b, in->rd, d);
        return;
    }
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
        int64_t immv = in->jal_link_off ? (int64_t)((in->insn >> 20) & 0xFFFU) : jit_imm_i(in->insn);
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
                imm(b, y, in->jal_link_off ? (int64_t)((in->insn >> 20) & 0xFFFU) : jit_imm_i(in->insn));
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
        } else if (k == 7) { /* Zicond: CZERO.EQZ (f=5) / CZERO.NEZ (f=7) */
            cmp(b, y, ZR);
            select_reg(b, d, ZR, x, (f == 5) ? EQ : NE);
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
    if (in->ikind == IKIND_ILLEGAL || (in->f3 == 0 && in->insn == 0x100073)) {
        bool bp = in->ikind != IKIND_ILLEGAL;
        imm(b, 1, bp ? RV_CAUSE_BREAKPOINT : RV_CAUSE_ILLEGAL_INSN);
        if (bp) mov(b, 2, 5);
        else imm(b, 2, in->insn);
        imm(b, 3, i);
        exit_call(b, (uintptr_t)rv64_jit_helper_trap);
    } else if (in->f3 == 0 && in->jal_link_off < JIT_SYS_INLINE_SYSCALL && (in->insn == 0x73 || in->insn == 0x10500073)) {
        imm(b, 1, in->len);
        imm(b, 2, i);
        mov(b, 3, BUD);
        exit_call(b, in->insn == 0x73 ? (uintptr_t)rv64_jit_helper_ecall : (uintptr_t)rv64_jit_helper_wfi);
    } else if (in->opcode == 0x73 && in->f3 == 0 && in->jal_link_off < JIT_SYS_INLINE_SYSCALL) {
        imm(b, 1, in->insn);
        imm(b, 2, in->len);
        imm(b, 3, i);
        exit_call(b, (uintptr_t)rv64_jit_helper_priv);
    } else if (in->opcode == 0x0f && in->f3 == 2) {
        imm(b, 1, in->insn);
        imm(b, 2, (i << 8) | in->len);
        mov(b, 3, BUD);
        exit_call(b, (uintptr_t)rv64_jit_helper_cbo_zero);
    } else if (in->opcode == 0x0b || in->opcode == 0x2b || in->opcode == 0x5b || in->opcode == 0x7b) {
        imm(b, 1, in->insn);
        imm(b, 2, (i << 8) | in->len);
        mov(b, 3, BUD);
        exit_call(b, (uintptr_t)rv64_jit_helper_custom_insn);
    } else {
        imm(b, 1, in->insn);
        imm(b, 2, (i << 8) | in->len);
        mov(b, 3, BUD);
        exit_call(b, in->opcode == 0x73 ? (uintptr_t)rv64_jit_helper_csr : (uintptr_t)rv64_jit_helper_vec);
    }
}

#include "jit_a64_atomic.h"

static void a64_mark_state_dirty(a64_t *b, unsigned bit) {
    memop(b, true, 4, CTX, CPU_OFF(state_dirty), 2);
    imm(b, 5, bit);
    rrr(b, 0x2a000000, 4, 4, 5);
    memop(b, false, 4, CTX, CPU_OFF(state_dirty), 2);
}

static void fp_dirty(a64_t *b) {
    /* Pass 1 separates FP from writes to status CSRs. */
    if (b->fp_marked) return;
    b->fp_marked = true;
    a64_mark_state_dirty(b, RV_STATE_DIRTY_FP);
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
static int translate_mem(a64_t *b, const jit_insn_t *in, unsigned i, bool store,
                         int disp, unsigned idx_reg, unsigned width, uintptr_t fn, int cache_slot) {
    int base = read_gpr(b, in->rs1, 1);
    int va;
    if (idx_reg != 0U) {
        int ix = read_gpr(b, idx_reg, 2);
        rrr(b, 0x8b000000u, 1, base, ix);
        va = 1;
    } else if (disp == 0) {
        va = base;
    } else {
        addi(b, 1, base, disp);
        va = 1;
    }
    bool page_cache = (!store && cache_slot >= 0 && cache_slot < (int)b->cache_n &&
                       in->opcode == 0x03);
    if (page_cache) {
        if (b->cache_job_n >= A64_MAX_CACHE_JOBS) {
            b->overflow = true;
            return va;
        }
        uint8_t cache_tag = b->cache_tag[cache_slot];
        uint8_t cache_add = b->cache_add[cache_slot];
        /* 1-insn aligned page check: (va & (-4096 | (width - 1))) == cache_tag.
         * Bit 11 is 0 for all 64-bit VAs (never matches 0x800), and matching a
         * 4 KiB-aligned page P proves both same-page start and natural alignment. */
        uint32_t mask_op = (width == 1u) ? 0x9274cc00u :
                           (width == 2u) ? 0x9274d000u :
                           (width == 4u) ? 0x9274d400u : 0x9274d800u;
        rr(b, mask_op, 2, va);
        cmp(b, cache_tag, 2);
        uint32_t miss_br = label(b, NE);
        mov(b, 0, cache_add);
        uint32_t resume_label = b->pos;
        a64_cache_job_t *cj = &b->cache_jobs[b->cache_job_n++];
        cj->miss_branch_off = miss_br;
        cj->resume_label = resume_label;
        cj->pc = in->pc;
        cj->insn = (idx_reg != 0U) ? (in->insn & ~1U) : in->insn;
        cj->idx = (uint16_t)i;
        cj->len = in->len;
        cj->va_reg = (uint8_t)va;
        cj->cache_slot = (uint8_t)cache_slot;
        cj->fix_mask = b->s32_before ? b->s32_before[i] : 0u;
        return va;
    }
    if (width == 1) {
        rr(b, 0x9274cc00, 2, va);
    } else {
        addi(b, 2, va, width-1);
        rr(b, 0x9274cc00, 2, 2);
    }
    rr(b, 0xd34c5c00, 4, va);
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
        return va;
    }
    a64_mem_job_t *j = &b->mem_jobs[b->mem_n++];
    j->miss_br = miss_br;
    j->reserved_br = reserved_br;
    j->resume_off = b->pos;
    j->fix_mask = b->s32_before ? b->s32_before[i] : 0u;
    j->pc = in->pc;
    j->insn = (idx_reg != 0U) ? (in->insn & ~1U) : in->insn;
    j->idx = (uint16_t)i;
    j->len = in->len;
    j->is_store = store ? 1U : 0U;
    j->fn = fn;
    j->va_reg = (uint8_t)va;
    j->fix_tag = 0U;
    return va;
}
#include "jit_a64_vector.h"

/* Coalesced same-base multi-load / multi-store SoftMMU burst emitter for AArch64:
 * 1 SoftMMU range check for `[base + min_off .. base + min_off + span - 1]`, followed
 * by 128-bit/64-bit `LDP` / `LDPSW` / `STP` / `STP xzr,xzr` pairs from `x6 = host_min`! */
static bool a64_emit_mem_burst(a64_t *b, const jit_insn_t *insns, unsigned i,
                               const jit_load_burst_t *bl, bool is_store, bool is_loop) {
    if (b->burst_n >= A64_MAX_BURST_JOBS ||
        (!is_loop && bl->len < 3U && bl->span > 64U)) {
        return false;
    }
    uint32_t pre_dirty = b->dirty;
    int base = read_gpr(b, bl->base, 1);
    if (bl->min_off == 0) mov(b, 1, base);
    else                  addi(b, 1, base, (int64_t)bl->min_off);
    if (bl->span == 1U) {
        rr(b, 0x9274cc00u, 2, 1);
    } else {
        addi(b, 2, 1, (int64_t)bl->span - 1);
        rr(b, 0x9274cc00u, 2, 2);
    }
    rr(b, 0xd34c5c00u, 4, 1);
    ld(b, 3, is_store ? CPU_OFF(softmmu_w_fast) : CPU_OFF(softmmu_r_active));
    rrr(b, 0x8b001000u, 3, 3, 4);
    if (!b->jit->is_smp) {
        word(b, 0xa9400065u); /* ldp x5, x0, [x3] */
        cmp(b, 5, 2);
    } else {
        ld_tag(b, 5, 3);
        cmp(b, 5, 2);
    }
    uint32_t miss_br = b->pos;
    word(b, 0x54000001u); /* b.ne cold burst fallback */
    if (b->jit->is_smp) {
        memop(b, true, 0, 3, 8, 3);
    }
    rrr(b, 0x8b000000u, 6, 1, 0); /* x6 = host_min = va_min + addend */

    uint8_t m = 0U;
    while (m < bl->len) {
        const jit_insn_t *mi = &insns[i + m];
        if (is_store) {
            int32_t rel = jit_st_imm_in(mi) - (int32_t)bl->min_off;
            unsigned sz = mi->f3 & 3U;
            int32_t w = 1 << sz;
            /* Pair adjacent 64b or 32b stores into 128-bit/64-bit `STP` (including `STP xzr,xzr`!) */
            if ((sz == 3U || sz == 2U) && (rel & (w - 1)) == 0 && (uint8_t)(m + 1U) < bl->len) {
                const jit_insn_t *nx = &insns[i + m + 1U];
                int32_t rel1 = jit_st_imm_in(nx) - (int32_t)bl->min_off;
                int32_t lo_rel = (rel1 < rel) ? rel1 : rel;
                int32_t max_stp = (sz == 3U) ? 504 : 252;
                if ((nx->f3 & 3U) == sz && (rel1 == rel + w || rel1 == rel - w) &&
                    lo_rel >= 0 && lo_rel <= max_stp) {
                    const jit_insn_t *lo_in = (rel1 < rel) ? nx : mi;
                    const jit_insn_t *hi_in = (rel1 < rel) ? mi : nx;
                    int r_lo = read_gpr(b, lo_in->rs2, 1);
                    int r_hi = read_gpr(b, hi_in->rs2, 2);
                    uint32_t imm7 = (uint32_t)(lo_rel >> sz) & 0x7Fu;
                    uint32_t opc = (sz == 3U) ? 0xa9000000u : 0x29000000u;
                    word(b, opc | (imm7 << 15) | ((uint32_t)r_hi << 10) | (6u << 5) | (uint32_t)r_lo);
                    m = (uint8_t)(m + 2U);
                    continue;
                }
            }
            int v = read_gpr(b, mi->rs2, 2);
            if ((rel & (w - 1)) == 0) {
                word(b, 0x39000000u | (sz << 30) | (((uint32_t)rel >> sz) << 10) | (6u << 5) | (uint32_t)v);
            } else {
                addi(b, 4, 6, rel);
                word(b, 0x39000000u | (sz << 30) | (4u << 5) | (uint32_t)v);
            }
            m++;
        } else {
            if (mi->rd == 0U) { m++; continue; }
            int32_t rel = jit_ld_imm_in(mi) - (int32_t)bl->min_off;
            unsigned sz = mi->f3 & 3U;
            int32_t w = 1 << sz;
            /* Pair adjacent 64b (`LDP Xt`), 32b unsigned (`LDP Wt`), or 32b signed (`LDPSW Xt`) loads! */
            if ((mi->f3 == 3U || mi->f3 == 6U || mi->f3 == 2U) &&
                (rel & (w - 1)) == 0 && (uint8_t)(m + 1U) < bl->len) {
                const jit_insn_t *nx = &insns[i + m + 1U];
                int32_t rel1 = jit_ld_imm_in(nx) - (int32_t)bl->min_off;
                int32_t lo_rel = (rel1 < rel) ? rel1 : rel;
                int32_t max_ldp = (sz == 3U) ? 504 : 252;
                if (nx->rd != 0U && nx->rd != mi->rd && nx->f3 == mi->f3 &&
                    (rel1 == rel + w || rel1 == rel - w) &&
                    lo_rel >= 0 && lo_rel <= max_ldp) {
                    const jit_insn_t *lo_in = (rel1 < rel) ? nx : mi;
                    const jit_insn_t *hi_in = (rel1 < rel) ? mi : nx;
                    int d_lo = b->slot[lo_in->rd] ? (int)b->slot[lo_in->rd] : 1;
                    int d_hi = b->slot[hi_in->rd] ? (int)b->slot[hi_in->rd] : 2;
                    uint32_t imm7 = (uint32_t)(lo_rel >> sz) & 0x7Fu;
                    uint32_t opc = (mi->f3 == 3U) ? 0xa9400000u :
                                   (mi->f3 == 6U) ? 0x29400000u : 0x69400000u;
                    word(b, opc | (imm7 << 15) | ((uint32_t)d_hi << 10) | (6u << 5) | (uint32_t)d_lo);
                    write_gpr(b, lo_in->rd, d_lo);
                    write_gpr(b, hi_in->rd, d_hi);
                    m = (uint8_t)(m + 2U);
                    continue;
                }
            }
            int d = b->slot[mi->rd] ? (int)b->slot[mi->rd] : 1;
            uint32_t base_op = (mi->f3 < 3U) ? 0x39800000u : 0x39400000u;
            if ((rel & (w - 1)) == 0) {
                word(b, base_op | (sz << 30) | (((uint32_t)rel >> sz) << 10) | (6u << 5) | (uint32_t)d);
            } else {
                addi(b, 4, 6, rel);
                word(b, base_op | (sz << 30) | (4u << 5) | (uint32_t)d);
            }
            write_gpr(b, mi->rd, d);
            m++;
        }
    }

    a64_burst_job_t *bj = &b->burst_jobs[b->burst_n++];
    bj->miss_br = miss_br;
    bj->done_off = b->pos;
    bj->pre_dirty = pre_dirty;
    bj->head_idx = (uint16_t)i;
    bj->len = bl->len;
    bj->is_store = is_store ? 1U : 0U;
    return true;
}

static void memory(a64_t *b, const jit_insn_t *in, unsigned i, int cache_slot) {
    bool store = (in->opcode & 32) != 0;
    bool fp = (in->opcode & 4) != 0;
    unsigned size = in->f3 & 3;
    uintptr_t fn = store ? (uintptr_t)rv64_jit_helper_st_slow : (uintptr_t)rv64_jit_helper_ld_slow;
    bool indexed = (in->jal_link_off == 2U);
    int va = translate_mem(b, in, i, store, indexed ? 0 : (store ? jit_st_imm_in(in) : jit_ld_imm_in(in)),
                           indexed ? in->rs3 : 0U, 1u << size, fn, cache_slot);
    if (store) {
        int v;
        if (fp) { ld(b, 2, rv_freg_off(in->rs2)); v = 2; }
        else v = read_gpr(b, in->rs2, 2);
        rrr(b, 0x38206800u | (size << 30), v, 0, va); /* str [x0 addend + va] */
    } else {
        int d = (!fp && in->rd && b->slot[in->rd]) ? (int)b->slot[in->rd] : 1;
        if (!fp && in->f3 < 3) rrr(b, 0x38a06800u | (size << 30), d, 0, va);
        else rrr(b, 0x38606800u | (size << 30), d, 0, va);
        if (fp) {
            if (size == 2 && jit_tb_fp32_nan_boxed(b->flags)) rr(b, 0xb2607c00, 1, 1);
            st(b, 1, rv_freg_off(in->rd));
            fp_dirty(b);
        } else write_gpr(b, in->rd, d);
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
    bool cross = (dest >> 12) != (b->start >> 12);
    if (!b->unlinked && !(b->partial && cross)) {
        _Static_assert(CPU_OFF(jit_last_patch_flags) == CPU_OFF(jit_last_patch_off)+4, "paired patch metadata");
        uint32_t patch = b->pos;
        word(b, A64_NOP);
        imm(b, 1, patch | ((uint64_t)b->flags << 32));
        st(b, 1, CPU_OFF(jit_last_patch_off));
        imm(b, 1, b->page);
        memop(b, false, 1, CTX, CPU_OFF(jit_last_patch_pa_page), 2);
        imm(b, 1, cross);
        memop(b, false, 1, CTX, CPU_OFF(jit_last_patch_is_cross), 0);
    }
    /* Only reached when the exit has not been patched into a direct B. */
    st(b, PC, CPU_OFF(pc));
    leave(b);
}

/* Chainable exit used by native accelerated helpers: the helper already
 * materialized architectural guest state in ctx, so no register sync or budget
 * subtract is needed here. */
static void a64_exit_chain_no_sync(a64_t *b, uint64_t dest) {
    addi(b, PC, PC, (int64_t)(dest - b->start));
    if (!b->unlinked) {
        uint32_t patch = b->pos;
        word(b, A64_NOP);
        imm(b, 1, patch | ((uint64_t)b->flags << 32));
        st(b, 1, CPU_OFF(jit_last_patch_off));
        imm(b, 1, b->page);
        memop(b, false, 1, CTX, CPU_OFF(jit_last_patch_pa_page), 2);
        imm(b, 1, (dest >> 12) != (b->start >> 12));
        memop(b, false, 1, CTX, CPU_OFF(jit_last_patch_is_cross), 0);
    }
    st(b, PC, CPU_OFF(pc));
    leave(b);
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
/* AArch64-specific shifted-register ALU peephole:
 * SLLI/SRLI/SRAI + ADD/SUB/XOR/OR/AND -> single barrel-shifted A64 ALU op. */
static unsigned a64_try_fuse_alu(a64_t *b, const jit_insn_t *insns, unsigned i,
                                 unsigned count, const jit_opt_plan_t *plan) {
    if (jit_opt_insn_has_superop(plan, i)) return 0;
    const jit_insn_t *sh1 = &insns[i];
    jit_shift_desc_t s1;
    if (!jit_decode_shift(sh1, &s1)) return 0;
    if (i + 1u >= count || jit_opt_insn_has_superop(plan, i + 1u)) return 0;
    const jit_insn_t *cb = &insns[i + 1u];
    bool cw; unsigned cf3;
    if (!jit_decode_combine(cb, &cw, &cf3) || s1.w != cw) return 0;
    if (!sh1->rd || !cb->rd) return 0;
    if (!(cb->rs1 == sh1->rd || cb->rs2 == sh1->rd)) return 0;
    if (cb->rs1 == sh1->rd && cb->rs2 == sh1->rd) return 0;
    unsigned other = (cb->rs1 == sh1->rd) ? cb->rs2 : cb->rs1;
    if (cf3 == 0 && cb->f7 == 0x20 && cb->rs2 != sh1->rd) return 0;
    if (cb->rd != sh1->rd && !jit_ir_reg_dead_after(insns, plan, count, i + 2u, sh1->rd)) return 0;
    int d = b->slot[cb->rd] ? b->slot[cb->rd] : 0;
    int rm = read_gpr(b, sh1->rs1, 2);
    int rn = read_gpr(b, other, 1);
    unsigned stype = s1.left ? 0u : (s1.arith ? 2u : 1u);
    a64_emit_shifted_alu(b, cf3, cb->f7, cw, d, rn, rm, stype, s1.sh);
    if (cw && !(plan->has_omit_ext && plan->omit_ext[i + 1u])) rr(b, 0x93407c00, d, d);
    write_gpr(b, cb->rd, d);
    return 2;
}

static inline jit_target_caps_t a64_target_caps(void) {
    jit_target_caps_t caps;
    caps.cap_mask = AEROVM_JIT_CAP_ROR |
                    AEROVM_JIT_CAP_NOT_COMBINE |
                    AEROVM_JIT_CAP_ADDR_ZEXT |
                    AEROVM_JIT_CAP_BITFIELD_EXT |
                    AEROVM_JIT_CAP_WIDTH_EXT |
                    AEROVM_JIT_CAP_INT_MADD |
                    AEROVM_JIT_CAP_LOAD_BURST |
                    AEROVM_JIT_CAP_STORE_BURST |
                    AEROVM_JIT_CAP_ALU_IMM32;
    caps.ext_zero_mask = ~1ULL; /* UBFX supports widths 1..63 */
    caps.ext_sign_mask = ~1ULL; /* SBFX supports widths 1..63 */
    caps.not_combine_mask = (uint8_t)((1U << 4) | (1U << 6) | (1U << 7)); /* EON / ORN / BIC */
    caps.max_addr_zext_shift = 4U; /* ADD Xd, Xn, Wm, UXTW #0..4 */
    return caps;
}

static void a64_emit_loop_idiom_accel(a64_t *b, const aerovm_jit_idiom_match_t *im) {
    uint8_t pg_end = 0U, pg_start = 0U;
    uint32_t pg_min = 0U, pg_min_start = 0U;
    uint32_t short_br = 0U, min_start_br = 0U;
    bool has_pg = jit_idiom_decode_preguard(im, &pg_end, &pg_start, &pg_min, &pg_min_start);
    if (has_pg) {
        if (pg_min_start > 0U) {
            int rs0 = read_gpr(b, pg_start, 4);
            imm(b, 5, pg_min_start);
            cmp(b, rs0, 5);
            min_start_br = label(b, LO);
        }
        int re = read_gpr(b, pg_end, 4);
        if (pg_start == 0U) {
            mov(b, 4, re);
        } else {
            int rs = read_gpr(b, pg_start, 5);
            rrr(b, 0xcb000000u, 4, re, rs); /* sub x4, end, start */
        }
        imm(b, 5, pg_min);
        cmp(b, 4, 5);
        short_br = label(b, LO); /* unsigned < pg_min -> stay in pinned inline loop! */
    }
    if (!b->jit->is_smp) {
        memop(b, true, 4, CTX, CPU_OFF(async_exit_flags), 2);
    } else {
        addi(b, 6, CTX, CPU_OFF(async_exit_flags));
        rr(b, 0x88dffc00, 4, 6);
    }
    cmp(b, 4, ZR);
    uint32_t skip_br = label(b, NE);
    sync_regs(b);
    mov(b, 0, CTX);
    mov(b, 1, BUD);
    imm(b, 2, im->meta);
    if (im->is_4arg_pc) mov(b, 3, PC);
    call(b, im->fn_addr);
    cmp(b, 0, ZR);
    uint32_t partial_br = label(b, LT);
    uint32_t fail_br = label(b, EQ);
    rrr(b, 0xcb000000, BUD, BUD, 0);
    a64_exit_chain_no_sync(b, im->exit_pc);
    bind(b, partial_br);
    rrr(b, 0xcb000000, 1, ZR, 0);
    rrr(b, 0xcb000000, BUD, BUD, 1);
    bind(b, fail_br);
    for (unsigned g = 1U; g < 32U; ++g) {
        if (b->slot[g]) ld(b, b->slot[g], rv_reg_off((unsigned)g));
    }
    bind(b, skip_br);
    if (has_pg) {
        bind(b, short_br);
        if (pg_min_start > 0U) bind(b, min_start_br);
    }
}

static void a64_emit_nonloop_idiom_accel(a64_t *b, const aerovm_jit_idiom_match_t *im) {
    mov(b, 0, CTX);
    mov(b, 1, BUD);
    imm(b, 2, im->meta);
    if (im->is_4arg_pc) mov(b, 3, PC);
    call(b, im->fn_addr);
    cmp(b, 0, ZR);
    uint32_t fail_br = label(b, 13 /* LE */);
    rrr(b, 0xcb000000, BUD, BUD, 0);
    a64_exit_chain_no_sync(b, im->exit_pc);
    bind(b, fail_br);
}

static uint32_t a64_compile(rv64_jit_state_t *jit, aerovm_cpu_t *ctx,
                            const jit_tb_front_t *front,
                            uint32_t start, uint32_t cap, bool tier0) {
    const jit_insn_t *insns = front->insns;
    unsigned count = front->count;
    uint32_t flags = front->flags;
    uint32_t page = front->ram_page_4k;
    uint16_t *score = front->gpr_score;
    bool loop = front->is_self_loop;
    bool unlinked = front->is_cross_page_tb;
    bool partial = front->is_single_step;
    uint64_t vtype = front->compile_vtype_hint;
    rv64_tb_t *hot_tb = (rv64_tb_t *)front->hot_tb_ptr;
    a64_t code = {.jit=jit, .pos=start, .cap=cap, .start=insns->pc, .flags=flags,
                  .page=page, .unlinked=unlinked, .partial=partial, .s32_before=NULL};
    a64_t *b = &code;
    aerovm_jit_idiom_match_t idiom_match = {0};
    bool has_idiom = jit_match_registered_idiom(ctx, insns, count, loop, flags,
                                                insns->pc, jit->host_caps, jit->is_smp,
                                                &idiom_match);
    word(b, 0xd503249f); /* bti j */
    if (tier0 && hot_tb != NULL) {
        /* Lightweight execution heat counter for Tier-0 -> Tier-1 promotion.
         * Clobbers only x16..x18 before any pinned guest register is loaded. */
        imm(b, 16, (uintptr_t)&hot_tb->hot_hits);
        memop(b, true, 17, 16, 0, 1);   /* ldrh w17,[x16] */
        addi(b, 17, 17, 1);
        memop(b, false, 17, 16, 0, 1);  /* strh w17,[x16] */
        imm(b, 18, RV_JIT_TIER0_HOT);
        cmp(b, 17, 18);
        uint32_t keep_tier0 = label(b, NE);
        st(b, PC, CPU_OFF(pc));
        st(b, PC, CPU_OFF(jit_tier_va));
        leave(b);
        bind(b, keep_tier0);
    }
    if (!loop) {
        guard(b, count, false);
        if (has_idiom) a64_emit_nonloop_idiom_accel(b, &idiom_match);
    }
    static const int pinned_slots[] = {
        22, 23, 24, 25, 26, 27, 28, 29, 10, 11, 12, 13, 14, 15,
#if RV_JIT_A64_X18_PIN
        18,
#endif
        30, 7, 8, 9
    };
    bool has_atomic = false;
    for (unsigned i = 0; i < count; ++i)
        if (insns[i].opcode == 0x2f) { has_atomic = true; break; }
    uint8_t avail_pins[20];
    unsigned navail_pins = 0U;
    unsigned npins = sizeof(pinned_slots) / sizeof(pinned_slots[0]);
    if (tier0 && npins > 8U) npins = 8U; /* small cold window: light pin set */
    for (unsigned ps = 0U; ps < npins; ++ps) {
        int reg = pinned_slots[ps];
        if (has_atomic && reg >= 7 && reg <= 9) continue;
        avail_pins[navail_pins++] = (uint8_t)reg;
    }
    uint8_t sel_g[20], sel_r[20];
    uint32_t g_cand = jit->compile_gpr_mask ? jit->compile_gpr_mask : 0xFFFFFFFEU;
    uint16_t min_score = (uint16_t)(loop ? (tier0 ? 2U : 1U) : 6U);
    unsigned nsel = jit_select_top_k_regs(score, g_cand, min_score, navail_pins, true, sel_g);
    for (unsigned k = 0U; k < nsel; ++k) {
        uint8_t best = sel_g[k];
        uint8_t reg  = avail_pins[k];
        b->slot[best] = reg;
        if (loop) b->dirty |= 1u << best;
        sel_r[k] = reg;
    }
    bool lazy_ok = !tier0 && loop &&
        !(((flags & TB_FLAG_MPRV) != 0U) && ((flags & 3U) == (uint32_t)RV_PRIV_M));
    uint32_t used = 0u;
    if (lazy_ok) {
        for (unsigned i = 0; i < count; ++i) {
            const jit_insn_t *in = &insns[i];
            if (in->ikind != IKIND_INLINE || in->jal_link_off > 1U) { lazy_ok = false; break; }
            unsigned rd = in->rd, r1 = in->rs1, r2 = in->rs2;
            switch (in->opcode) {
            case 0x03:
                if (r1) used |= 1u << r1;
                if (rd) used |= 1u << rd;
                break;
            case 0x23:
                if (r1) used |= 1u << r1;
                if (r2) used |= 1u << r2;
                break;
            case 0x13: case 0x1b: case 0x33: case 0x3b:
                if (r1) used |= 1u << r1;
                if ((in->opcode == 0x33 || in->opcode == 0x3b) && r2) used |= 1u << r2;
                if (rd) used |= 1u << rd;
                break;
            case 0x37: case 0x17: case 0x6f:
                if (rd) used |= 1u << rd;
                break;
            case 0x63:
                if (r1) used |= 1u << r1;
                if (r2) used |= 1u << r2;
                break;
            default:
                lazy_ok = false;
                break;
            }
        }
        if (lazy_ok) {
            for (unsigned g = 1; g < 32; ++g) {
                if ((used & (1u << g)) && !b->slot[g]) { lazy_ok = false; break; }
            }
        }
    }
    if (loop && !tier0) {
        unsigned load_sites = 0U;
        for (unsigned li = 0U; li < count; ++li) {
            if (insns[li].opcode == 0x03U) load_sites++;
        }
        if (load_sites > 4U) load_sites = 4U;
        if (load_sites > 0U) {
            uint32_t used_regs = 0U;
            for (unsigned s = 0; s < nsel; ++s) used_regs |= 1u << sel_r[s];
            if (has_atomic) used_regs |= (1u << 7) | (1u << 8) | (1u << 9);
            static const int cache_regs[] = {12, 13, 14, 15, 10, 11,
                                             22, 23, 24, 25, 26, 27, 28, 29, 7, 8, 9};
            uint8_t chosen[8];
            unsigned nch = 0U, need = load_sites * 2U;
            for (unsigned ci = 0U; ci < sizeof(cache_regs) / sizeof(cache_regs[0]) && nch < need; ++ci) {
                int r = cache_regs[ci];
                if (used_regs & (1u << r)) continue;
                chosen[nch++] = (uint8_t)r;
            }
            unsigned slots = nch / 2U;
            if (slots > 4U) slots = 4U;
            b->cache_n = (uint8_t)slots;
            for (unsigned s = 0U; s < slots; ++s) {
                b->cache_tag[s] = chosen[2U * s];
                b->cache_add[s] = chosen[2U * s + 1U];
                imm(b, b->cache_tag[s], RV_JIT_MEM_CACHE_INVALID_TAG);
            }
        }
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
        if (has_idiom) a64_emit_loop_idiom_accel(b, &idiom_match);
        b->loop = b->pos;
        guard(b, count, true);
    }
    bool lazy_sxtw = lazy_ok;
    jit_target_caps_t caps = a64_target_caps();
    jit_opt_plan_t *plan_ptr = &jit->scratch_plan;
    jit_run_opt_pipeline(insns, count, &caps, lazy_sxtw, tier0,
                         front->tb_traits, front->load_clobber_mask,
                         front->tb_traits_valid, plan_ptr);
    b->s32_before = plan_ptr->has_s32 ? plan_ptr->s32_before : NULL;
    const uint8_t *omit_ext = plan_ptr->has_omit_ext ? plan_ptr->omit_ext : k_jit_zero_u8;
    const uint8_t *state_arr = plan_ptr->has_state ? plan_ptr->state : k_jit_zero_u8;
    const jit_load_burst_t *burst_arr = plan_ptr->has_burst ? plan_ptr->burst : k_jit_zero_burst;
    jit_const_flow_t cf;
    jit_cf_init(&cf);
    uint8_t next_cache_slot = 0U;
    for (unsigned i = 0; i < count; ++i) {
        const jit_insn_t *in = &insns[i];
        uint8_t istate = state_arr[i];
        if (istate == AEROVM_JIT_IR_DEAD_SKIP) continue;
        b->omit_sxtw = omit_ext[i] != 0;
        uint64_t next = in->pc + in->len;
        if (istate == AEROVM_JIT_IR_SUPEROP_HEAD) {
            const jit_superop_t *s = &plan_ptr->sop[i];
            switch (s->kind) {
            case AEROVM_JIT_SOP_ROR: {
                int d = b->slot[s->dst] ? b->slot[s->dst] : 0;
                int n = read_gpr(b, s->src0, 1);
                bool is_w = (s->flags & 1U) != 0U;
                a64_emit_ror(b, is_w, d, n, s->imm0);
                if (is_w && !omit_ext[i]) rr(b, 0x93407c00, d, d);
                write_gpr(b, s->dst, d);
                break;
            }
            case AEROVM_JIT_SOP_NOT_LOGIC: {
                int d = b->slot[s->dst] ? b->slot[s->dst] : 0;
                int rn = read_gpr(b, s->src1, 1);
                int rm = read_gpr(b, s->src0, 2);
                uint32_t base = (s->imm0 == 7U) ? 0x8a200000u :
                                (s->imm0 == 6U) ? 0xaa200000u : 0xca200000u;
                rrr(b, base, d, rn, rm);
                write_gpr(b, s->dst, d);
                break;
            }
            case AEROVM_JIT_SOP_SCALED_ADDR_UW: {
                int d = b->slot[s->dst] ? b->slot[s->dst] : 0;
                int rn;
                if (s->src0 == 0u) {
                    mov(b, 1, ZR);
                    rn = 1;
                } else {
                    rn = read_gpr(b, s->src0, 1);
                }
                int rm;
                if (s->src1 == 0u) rm = ZR;
                else if (b->slot[s->src1]) rm = b->slot[s->src1];
                else { ld(b, 2, rv_reg_off(s->src1)); rm = 2; }
                word(b, 0x8b200000u | ((uint32_t)rm << 16) | (2u << 13) |
                         ((uint32_t)s->imm0 << 10) |
                         ((uint32_t)rn << 5) | (uint32_t)d);
                write_gpr(b, s->dst, d);
                break;
            }
            case AEROVM_JIT_SOP_BITFIELD_EXT: {
                int d = b->slot[s->dst] ? b->slot[s->dst] : 0;
                int n = read_gpr(b, s->src0, 1);
                uint32_t base = (s->flags & 1U) ? 0x53000000u : 0xd3400000u;
                word(b, base | ((uint32_t)s->imm0 << 16) |
                         ((uint32_t)(s->imm0 + s->imm1 - 1U) << 10) |
                         ((uint32_t)n << 5) | (uint32_t)d);
                write_gpr(b, s->dst, d);
                break;
            }
            case AEROVM_JIT_SOP_WIDTH_EXT: {
                int d = b->slot[s->dst] ? b->slot[s->dst] : 0;
                int n = read_gpr(b, s->src0, 1);
                uint32_t base = (s->flags & 1U) ? 0x93400000u : 0xd3400000u;
                word(b, base | ((uint32_t)(s->imm0 - 1U) << 10) |
                         ((uint32_t)n << 5) | (uint32_t)d);
                write_gpr(b, s->dst, d);
                break;
            }
            case AEROVM_JIT_SOP_INT_MADD: {
                int d = b->slot[s->dst] ? b->slot[s->dst] : 0;
                int rn = read_gpr(b, s->src0, 1);
                int rm = read_gpr(b, s->src1, 2);
                int ra = read_gpr(b, s->src2, 3);
                bool is_w = (s->flags & 1U) != 0U;
                uint32_t base = is_w ? 0x1b000000u : 0x9b000000u;
                word(b, base | ((uint32_t)rm << 16) | ((uint32_t)ra << 10) |
                         ((uint32_t)rn << 5) | (uint32_t)d);
                if (is_w && !omit_ext[i]) rr(b, 0x93407c00, d, d);
                write_gpr(b, s->dst, d);
                break;
            }
            case AEROVM_JIT_SOP_ALU_IMM32: {
                if (s->dst != 0U) {
                    int d = b->slot[s->dst] ? b->slot[s->dst] : 0;
                    int rn = read_gpr(b, s->src0, 1);
                    bool is_w = (s->flags & 1U) != 0U;
                    uint32_t sf = is_w ? 0u : 0x80000000u;
                    uint64_t imm_val = is_w ? (uint64_t)(uint32_t)s->simm32
                                            : (uint64_t)(int64_t)s->simm32;
                    imm(b, 2, imm_val);
                    uint32_t op_base = (s->imm0 == 0U) ? 0x0b000000u :
                                       (s->imm0 == 4U) ? 0x4a000000u :
                                       (s->imm0 == 6U) ? 0x2a000000u : 0x0a000000u;
                    rrr(b, sf | op_base, d, rn, 2);
                    if (is_w && !omit_ext[i]) rr(b, 0x93407c00, d, d);
                    write_gpr(b, s->dst, d);
                }
                break;
            }
            default:
                break;
            }
            jit_cf_kill(&cf, s->dst);
            if (i + 1u == count) direct(b, next, count);
            continue;
        }
        if (in->ikind == IKIND_ILLEGAL) {
            system_exit(b, in, i);
            goto done;
        }
        /* ANDI + BEQ/BNE rd,x0 fusion: the zero test consumes the masked value
         * directly. For a single-bit mask emit a TBZ/TBNZ on the source (still
         * materializing rd for architectural liveness); for other encodable
         * masks use ANDS flags + conditional branch, eliminating the compare. */
        if (i + 1u < count && state_arr[i] == AEROVM_JIT_IR_NORMAL && state_arr[i + 1u] == AEROVM_JIT_IR_NORMAL &&
            in->ikind == IKIND_INLINE && in->opcode == 0x13 && in->f3 == 7 && in->jal_link_off == 0U &&
            in->rd != 0u && in->rs1 != 0u &&
            insns[i + 1u].ikind == IKIND_INLINE && insns[i + 1u].opcode == 0x63 &&
            (insns[i + 1u].f3 == 0u || insns[i + 1u].f3 == 1u)) {
            const jit_insn_t *ain = in;
            const jit_insn_t *br = &insns[i + 1u];
            bool br_zero_rs2 = (br->rs2 == 0u && br->rs1 == ain->rd);
            bool br_zero_rs1 = (br->rs1 == 0u && br->rs2 == ain->rd);
            if (br_zero_rs2 || br_zero_rs1) {
                uint64_t imm = (uint64_t)(int64_t)jit_imm_i(ain->insn);
                uint32_t N = 0, immr = 0, imms = 0;
                bool encodable = a64_encode_logical_imm(imm, &N, &immr, &imms);
                if (encodable) {
                    bool one_bit = (imm != 0ULL) && ((imm & (imm - 1ULL)) == 0ULL) &&
                                   (imm < 4096ULL);
                    if (one_bit) {
                        unsigned bit = (unsigned)__builtin_ctzll(imm);
                        alu(b, ain);
                        int src = read_gpr(b, ain->rs1, 1);
                        uint32_t other = b->pos;
                        uint32_t test_op = (br->f3 == 0u) ? 1u : 0u; /* BEQ: skip when bit set (tbnz); BNE: skip when clear (tbz) */
                        uint32_t tb = 0x36000000u | (test_op << 24) |
                                      (((bit >> 5) & 1u) << 31) |
                                      ((bit & 31u) << 19) | (uint32_t)src;
                        word(b, tb);
                        direct(b, br->pc + jit_br_imm_in(br), i + 2u);
                        uint32_t delta = (b->pos - other) >> 2;
                        uint32_t *w = (uint32_t *)(jit->writable + other);
                        *w |= (delta & 0x3fffu) << 5;
                        direct(b, br->pc + br->len, i + 2u);
                        goto done;
                    }
                    int d = b->slot[ain->rd] ? b->slot[ain->rd] : 2;
                    int x = read_gpr(b, ain->rs1, 1);
                    word(b, 0xf2000000u | (N << 22) | (immr << 16) | (imms << 10) |
                             ((uint32_t)x << 5) | (uint32_t)d);
                    write_gpr(b, ain->rd, d);
                    static const unsigned cond[] = {EQ, NE, EQ, NE, LT, GE, LO, HS};
                    uint32_t other = label(b, cond[br->f3] ^ 1);
                    direct(b, br->pc + jit_br_imm_in(br), i + 2u);
                    bind(b, other);
                    direct(b, br->pc + br->len, i + 2u);
                    goto done;
                }
            }
        }
        /* Peephole fusions before generic per-op lowering. */
        unsigned fused = (state_arr[i] == AEROVM_JIT_IR_NORMAL)
            ? a64_try_fuse_alu(b, insns, i, count, plan_ptr) : 0u;
        if (fused) {
            for (unsigned fk = 0U; fk < fused; ++fk) jit_cf_kill(&cf, insns[i + fk].rd);
            i += fused - 1;
            if (i + 1 == count) {
                const jit_insn_t *last = &insns[i];
                direct(b, last->pc + last->len, count);
            }
            continue;
        }
        /* Fast adjacent LUI/AUIPC/PCALAU12I + JALR/ADDI/ADDIW fusion (elides dead intermediate write!). */
        const jit_insn_t *next_in = i+1 < count ? in+1 : NULL;
        if (next_in && in->opcode == 0x17 && in->rd && next_in->opcode == 0x67 &&
            next_in->rs1 == in->rd && next_in->ikind == IKIND_INLINE) {
            int64_t hi = jit_ir_pcrel_imm(in);
            uint64_t base_pc = jit_ir_pcrel_base(in);
            uint64_t target = ((base_pc + hi + (int64_t)jit_jalr_imm_in(next_in)) & ~1ULL);
            if (in->rd != next_in->rd) {
                addi(b, 0, PC, (int64_t)(base_pc - b->start) + hi);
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
            next_in->jal_link_off == 0U &&
            ((next_in->opcode == 0x13 && !next_in->f3) ||
             (in->opcode == 0x37 && next_in->opcode == 0x1b && !next_in->f3)) &&
            next_in->rs1 == in->rd && next_in->rd == in->rd) {
            int64_t hi = (in->opcode == 0x37) ? (int64_t)(int32_t)(in->insn & ~4095u) : jit_ir_pcrel_imm(in);
            int64_t val;
            if (next_in->opcode == 0x1b) {
                uint32_t v32 = (uint32_t)hi + (uint32_t)jit_imm_i(next_in->insn);
                val = (int64_t)(int32_t)v32;
            } else {
                val = hi + (int64_t)jit_imm_i(next_in->insn);
            }
            if (in->opcode == 0x37) {
                imm(b, 0, (uint64_t)val);
                jit_cf_set_abs(&cf, in->rd, (uint64_t)val);
            } else {
                uint64_t base_pc = jit_ir_pcrel_base(in);
                addi(b, 0, PC, (int64_t)(base_pc - b->start) + val);
                jit_cf_set_pcrel(&cf, in->rd, base_pc + (uint64_t)val);
            }
            write_gpr(b, in->rd, 0);
            ++i;
            if (i+1 == count) direct(b, next_in->pc + next_in->len, count);
            continue;
        }
        switch (in->opcode) {
        case 0x37: {
            uint64_t cval = (uint64_t)(int64_t)(int32_t)(in->insn & ~4095u);
            imm(b, 0, cval);
            write_gpr(b, in->rd, 0);
            jit_cf_set_abs(&cf, in->rd, cval);
            break;
        }
        case 0x17: {
            int64_t imm_pc = jit_ir_pcrel_imm(in);
            uint64_t base_pc = jit_ir_pcrel_base(in);
            addi(b, 0, PC, (int64_t)(base_pc - b->start) + imm_pc);
            write_gpr(b, in->rd, 0);
            jit_cf_set_pcrel(&cf, in->rd, base_pc + (uint64_t)imm_pc);
            break;
        }
        case 0x13: case 0x1b: case 0x33: case 0x3b:
            if ((in->opcode == 0x13U || in->opcode == 0x1bU) && in->f3 == 0U &&
                in->jal_link_off == 0U && in->rd != 0U && cf.kind[in->rs1] != JIT_CF_NONE) {
                int64_t add_imm = jit_imm_i(in->insn);
                if (cf.kind[in->rs1] == JIT_CF_ABS) {
                    uint64_t nv = (in->opcode == 0x1bU)
                        ? (uint64_t)(int64_t)(int32_t)((uint32_t)cf.val[in->rs1] + (uint32_t)add_imm)
                        : (cf.val[in->rs1] + (uint64_t)add_imm);
                    int d = b->slot[in->rd] ? b->slot[in->rd] : 0;
                    imm(b, d, nv);
                    write_gpr(b, in->rd, d);
                    jit_cf_set_abs(&cf, in->rd, nv);
                    break;
                }
                if (in->opcode == 0x13U && cf.kind[in->rs1] == JIT_CF_PCREL) {
                    uint64_t nva = cf.val[in->rs1] + (uint64_t)add_imm;
                    int d = b->slot[in->rd] ? b->slot[in->rd] : 0;
                    addi(b, d, PC, (int64_t)(nva - b->start));
                    write_gpr(b, in->rd, d);
                    jit_cf_set_pcrel(&cf, in->rd, nva);
                    break;
                }
            }
            alu(b, in);
            jit_cf_kill(&cf, in->rd);
            break;
        case 0x63: {
            static const unsigned cond[] = {EQ,NE,EQ,NE,LT,GE,LO,HS};
            uint64_t taken = in->pc + (uint64_t)jit_br_imm_in(in);
            bool forward = taken > in->pc;
            bool interior = (i + 1u < count) && forward && (taken != next);
            bool is_fcc_br = (in->f3 == 2U || in->f3 == 3U);
            bool zero_rs = !is_fcc_br && (in->f3 == 0U || in->f3 == 1U) &&
                           ((in->rs1 == 0U) != (in->rs2 == 0U));
            if (interior) {
                uint32_t br_off;
                if (is_fcc_br) {
                    memop(b, true, 1, CTX, CPU_OFF(la64.fcc), 0);
                    imm(b, 2, 1U << (in->rs3 & 7U));
                    rrr(b, 0x6a000000u, ZR, 1, 2);
                    br_off = label(b, cond[in->f3]);
                } else if (zero_rs) {
                    unsigned r = in->rs1 ? in->rs1 : in->rs2;
                    int x = read_gpr(b, r, 1);
                    br_off = label_cbz(b, x, in->f3 == 1U);
                } else {
                    int x = read_gpr(b, in->rs1, 1), y = read_gpr(b, in->rs2, 2);
                    cmp(b, x, y);
                    br_off = label(b, cond[in->f3]);
                }
                if (b->br_n >= A64_MAX_BR_JOBS) { b->overflow = true; goto done; }
                a64_br_job_t *bj = &b->br_jobs[b->br_n++];
                bj->br_off = br_off;
                bj->dirty = b->dirty;
                bj->target = taken;
                bj->idx = (uint16_t)i;
                break; /* next iteration emits the fall-through instruction inline */
            }
            /* Terminal branch: emit both chainable exits. */
            if (zero_rs) {
                unsigned r = in->rs1 ? in->rs1 : in->rs2;
                int x = read_gpr(b, r, 1);
                bool branch_nz = (in->f3 == 1U);
                if (forward) {
                    uint32_t taken_lbl = label_cbz(b, x, branch_nz);
                    direct(b, next, i+1);
                    bind(b, taken_lbl);
                    direct(b, taken, i+1);
                } else {
                    uint32_t fall_lbl = label_cbz(b, x, !branch_nz);
                    direct(b, taken, i+1);
                    bind(b, fall_lbl);
                    direct(b, next, i+1);
                }
            } else {
                if (is_fcc_br) {
                    memop(b, true, 1, CTX, CPU_OFF(la64.fcc), 0);
                    imm(b, 2, 1U << (in->rs3 & 7U));
                    rrr(b, 0x6a000000u, ZR, 1, 2);
                } else {
                    int x = read_gpr(b, in->rs1, 1), y = read_gpr(b, in->rs2, 2);
                    cmp(b, x, y);
                }
                if (forward) {
                    uint32_t taken_lbl = label(b, cond[in->f3]);
                    direct(b, next, i+1);
                    bind(b, taken_lbl);
                    direct(b, taken, i+1);
                } else {
                    uint32_t fall_lbl = label(b, cond[in->f3] ^ 1);
                    direct(b, taken, i+1);
                    bind(b, fall_lbl);
                    direct(b, next, i+1);
                }
            }
            goto done;
        }
        case 0x6f:
            if (in->rd) {
                addi(b, 0, PC, next - b->start);
                write_gpr(b, in->rd, 0);
                jit_cf_set_pcrel(&cf, in->rd, next);
            }
            if (in->is_inlined_jal && i+1 < count) break;
            direct(b, in->pc + jit_jal_imm_in(in), i+1);
            goto done;
        case 0x67:
            /* Non-adjacent PC-relative JALR/JIRL (e.g. `AUIPC/PCALAU12I ... -> JALR/JIRL`) -> direct chain! */
            if (cf.kind[in->rs1] == JIT_CF_PCREL) {
                uint64_t target = (cf.val[in->rs1] + (uint64_t)(int64_t)jit_jalr_imm_in(in)) & ~1ULL;
                if (in->rd) {
                    addi(b, 0, PC, next - b->start);
                    write_gpr(b, in->rd, 0);
                }
                direct(b, target, i + 1U);
                goto done;
            }
            addi(b, 1, read_gpr(b, in->rs1, 1), jit_jalr_imm_in(in));
            rr(b, 0x927ff800, 1, 1);
            addi(b, 0, PC, next - b->start);
            write_gpr(b, in->rd, 0);
            sync_regs(b);
            addi(b, BUD, BUD, -(int)(i+1));
            if (unlinked) { st(b, 1, CPU_OFF(pc)); leave(b); }
            else {
                int slot = -1;
                bool is_ret = (in->rd == 0U && in->rs1 == 1U && jit_jalr_imm_in(in) == 0);
                if (!is_ret && b->jit->ic_used < RV_JIT_IC_SIZE)
                    slot = (int)b->jit->ic_used++;
                indirect(b, slot);
            }
            goto done;
        case 0x73:
            /* Decode has checked privilege, TVM and the reserved fields.
             * Return to the dispatcher before fetching from the new mapping.
             * SFENCE.VMA itself changes neither privilege nor the timer. */
            if (in->ikind == IKIND_INLINE && in->f3 == 0 && in->f7 == 0x09) {
                sync_regs(b);
                if (in->rs1)
                    st(b, read_gpr(b, in->rs1, 1), CPU_OFF(jit_sfence_va));
                imm(b, 0, (in->rs2 << 2) | (in->rs1 ? 2U : 1U));
                memop(b, false, 0, CTX, CPU_OFF(jit_sfence_pending), 0);
                save_pc(b, next);
                addi(b, BUD, BUD, -(int)(i + 1U));
                leave(b);
                goto done;
            }
            if (csr_fast(b, in, i)) {
                jit_cf_kill(&cf, in->rd);
                if (in->f3 == 4U) jit_cf_kill(&cf, in->rs1);
                break;
            }
            if (in->jal_link_off != 0U && in->f3 == 5U) {
                jit_insn_t raw_in = *in;
                raw_in.insn = 0x04000000U | ((uint32_t)in->rs1 << 5) | (uint32_t)in->rd;
                system_exit(b, &raw_in, i);
                goto done;
            }
            system_exit(b, in, i);
            goto done;
        case 0x0f:
            if (in->f3 == 2U) {
                system_exit(b, in, i);
                goto done;
            }
            if (in->f3 == 1U) {
                if (jit->is_smp) {
                    /* SMP FENCE.I: exit the TB without chain-patching so the
                     * dispatcher drains pending cross-hart SMC invalidation. */
                    sync_regs(b);
                    addi(b, BUD, BUD, -(int)(i + 1U));
                    addi(b, PC, PC, (int64_t)(next - b->start));
                    st(b, PC, CPU_OFF(pc));
                    leave(b);
                    goto done;
                }
                break; /* single-hart inline coherent FENCE.I */
            }
            if (in->f3 == 0U) {
                if (in->insn == 0x0100000FU) {
                    word(b, 0xd503203fu); /* yield (Zihintpause PAUSE) */
                    break;
                }
                uint32_t pred = (in->insn >> 24) & 0xFU;
                uint32_t succ = (in->insn >> 20) & 0xFU;
                if (pred != 0U && succ != 0U) {
                    if ((pred & ~0x2U) == 0U && (succ & ~0x2U) == 0U) {
                        word(b, 0xd50339bfu); /* dmb ishld: load->load */
                    } else if ((pred & ~0x1U) == 0U && (succ & ~0x1U) == 0U) {
                        word(b, 0xd5033abfu); /* dmb ishst: store->store */
                    } else {
                        word(b, 0xd5033bbfu); /* dmb ish: full/mixed/IO */
                    }
                }
            }
            break;
        case 0x2f:
            if ((flags & TB_FLAG_MPRV) && (flags & 3) == RV_PRIV_M) {
                slow(b, in, i, (uintptr_t)rv64_jit_helper_amo_slow);
                goto done;
            }
            if (jit->is_smp && (((in->insn >> 27) == 2U) || ((in->insn >> 27) == 3U))) {
                /* SMP LR/SC: use the precise C helper so cross-hart reservation
                 * invalidation and same-value ABA detection stay coherent. */
                slow(b, in, i, (uintptr_t)rv64_jit_helper_amo_slow);
                goto done;
            }
            atomic_mem(b, in, i);
            jit_cf_kill(&cf, in->rd);
            break;
        case 0x57: case 0x07: case 0x27:
            if (in->opcode == 0x57 || (in->f3 != 2 && in->f3 != 3)) {
                if (vec_fast(b, in, i, &vtype)) {
                    jit_cf_kill(&cf, in->rd);
                    break;
                }
                system_exit(b, in, i);
                goto done;
            }
            /* fall through */
        case 0x03: case 0x23: {
            if ((flags & TB_FLAG_MPRV) && (flags & 3) == RV_PRIV_M) {
                slow(b, in, i, (in->opcode & 32) ? (uintptr_t)rv64_jit_helper_st_slow :
                                                    (uintptr_t)rv64_jit_helper_ld_slow);
                goto done;
            }
            if ((in->opcode == 0x03U || in->opcode == 0x23U) &&
                burst_arr[i].len >= 2U &&
                a64_emit_mem_burst(b, insns, i, &burst_arr[i], in->opcode == 0x23U, loop)) {
                if (in->opcode == 0x03U) {
                    for (uint8_t bm = 0U; bm < burst_arr[i].len; ++bm) {
                        jit_cf_kill(&cf, insns[i + bm].rd);
                    }
                }
                i += (unsigned)(burst_arr[i].len - 1U);
                if (i + 1U == count) {
                    const jit_insn_t *last_b = &insns[i];
                    direct(b, last_b->pc + last_b->len, count);
                }
                continue;
            }
            int cache_slot = -1;
            if (in->opcode == 0x03U && next_cache_slot < b->cache_n) {
                cache_slot = next_cache_slot++;
            }
            memory(b, in, i, cache_slot);
            if (in->opcode == 0x03U) jit_cf_kill(&cf, in->rd);
            break;
        }
        case 0x53: case 0x43: case 0x47: case 0x4b: case 0x4f:
            fp_op(b, in);
            if (in->opcode == 0x53U) jit_cf_kill(&cf, in->rd);
            break;
        default:
            system_exit(b, in, i);
            goto done;
        }
        if (i+1 == count) direct(b, next, count);
    }
done:
    if (b->overflow) return 0;
    for (uint16_t bj = 0; bj < b->br_n; ++bj) {
        a64_br_job_t *j = &b->br_jobs[bj];
        uint32_t target = b->pos;
        uint32_t dist = target - j->br_off;
        if (dist >= (1u << 20)) { b->overflow = true; break; }
        uint32_t *w = (uint32_t *)(jit->writable + j->br_off);
        *w |= (dist >> 2) << 5;
        uint32_t saved_dirty = b->dirty;
        b->dirty = j->dirty;
        direct(b, j->target, (unsigned)j->idx + 1U);
        b->dirty = saved_dirty;
    }
    if (b->overflow) return 0;
    for (uint16_t bji = 0; bji < b->burst_n; ++bji) {
        a64_burst_job_t *bj = &b->burst_jobs[bji];
        a64_patch_branch19(jit, bj->miss_br, b->pos);
        uint32_t saved_dirty = b->dirty;
        b->dirty = bj->pre_dirty;
        for (uint8_t m = 0U; m < bj->len; ++m) {
            unsigned idx = (unsigned)bj->head_idx + m;
            memory(b, &insns[idx], idx, -1);
        }
        b->dirty = saved_dirty;
        jump(b, bj->done_off);
    }
    if (b->overflow) return 0;
    for (uint16_t sj = 0; sj < b->slow_n; ++sj) {
        a64_slow_job_t *j = &b->slow_jobs[sj];
        uint32_t target = b->pos;
        uint32_t insn_word = 0x14000000u | (((target - j->branch_off) >> 2) & 0x03ffffffu);
        memcpy(jit->writable + j->branch_off, &insn_word, 4);
        slow_body(b, j->pc, j->insn, j->len, j->idx, j->fn);
    }
    if (b->overflow) return 0;
    for (uint16_t cj_i = 0; cj_i < b->cache_job_n; ++cj_i) {
        a64_cache_job_t *cj = &b->cache_jobs[cj_i];
        uint32_t stub = b->pos;
        a64_patch_branch19(jit, cj->miss_branch_off, stub);
        unsigned cwidth = 1u << ((cj->insn >> 12) & 3u);
        if (cwidth == 1u) {
            rr(b, 0x9274cc00u, 2, cj->va_reg);
        } else {
            addi(b, 2, cj->va_reg, (int)cwidth - 1);
            rr(b, 0x9274cc00u, 2, 2);
        }
        rr(b, 0xd34c5c00, 4, cj->va_reg);
        ld(b, 3, CPU_OFF(softmmu_r_active));
        rrr(b, 0x8b001000, 3, 3, 4);
        word(b, 0xa9400065u); /* ldp x5, x0, [x3] */
        cmp(b, 5, 2);
        uint32_t fill_miss = b->pos;
        word(b, 0x54000001u); /* b.ne fill cold stub (patched below) */
        uint32_t fill_resume = b->pos;
        uint8_t ctag = b->cache_tag[cj->cache_slot];
        uint8_t cadd = b->cache_add[cj->cache_slot];
        mov(b, ctag, 2);
        mov(b, cadd, 0);
        uint32_t back = b->pos;
        word(b, 0x14000000u | ((((uint32_t)cj->resume_label - back) >> 2) & 0x03ffffffu));
        if (b->mem_n >= A64_MAX_MEM_JOBS) { b->overflow = true; break; }
        a64_mem_job_t *j = &b->mem_jobs[b->mem_n++];
        j->miss_br = fill_miss;
        j->reserved_br = 0U;
        j->resume_off = fill_resume;
        j->fix_mask = cj->fix_mask;
        j->pc = cj->pc;
        j->insn = cj->insn;
        j->idx = cj->idx;
        j->len = cj->len;
        j->is_store = 0U;
        j->va_reg = cj->va_reg;
        j->fix_tag = 1U;
        j->fn = (uintptr_t)rv64_jit_helper_ld_slow;
    }
    if (b->overflow) return 0;
    for (uint16_t mj = 0; mj < b->mem_n; ++mj) {
        a64_mem_job_t *j = &b->mem_jobs[mj];
        uint32_t target = b->pos;
        a64_patch_branch19(jit, j->miss_br, target);
        if (j->reserved_br) a64_patch_branch19(jit, j->reserved_br, target);
        a64_cache_invalidate_all(b); /* mappings may change on refill/trap */
        if (j->va_reg != 1) mov(b, 1, j->va_reg);
        spill_vpins(b);
        st(b, 1, CPU_OFF(jit_mem_va));
        mov(b, 0, CTX);
        call(b, j->is_store ? (uintptr_t)rv64_softmmu_fill_w : (uintptr_t)rv64_softmmu_fill_r);
        reload_vpins(b);
        ld(b, 1, CPU_OFF(jit_mem_va));
        cmp(b, 0, ZR);
        uint32_t ok_br = b->pos;
        word(b, 0xb5000000u); /* cbnz x0 -> refill ok */
        if (j->fix_mask != 0u) {
            for (unsigned g = 1; g < 32; ++g) {
                if ((j->fix_mask & (1u << g)) && b->slot[g]) {
                    int sr = b->slot[g];
                    rr(b, 0x93407c00, sr, sr); /* sxtw fixup before trap helper */
                }
            }
        }
        slow_body(b, j->pc, j->insn, j->len, j->idx, j->fn);
        a64_patch_branch19(jit, ok_br, b->pos);
        rrr(b, 0xcb000000, 0, 0, 1); /* addend = host_ptr - va */
        if (j->fix_tag) {
            /* rv64_softmmu_fill_r succeeded, so (va & -4096) == expected_tag. */
            rr(b, 0x9274cc00u, 2, 1);
        }
        uint32_t back = b->pos;
        word(b, 0x14000000u | (((j->resume_off - back) >> 2) & 0x03ffffffu));
    }
    if (b->overflow) return 0;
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

static bool a64_backend_init_hart(const aerovm_jit_code_arena_t *arena,
                                  const aerovm_jit_core_abi_t *core_abi,
                                  void *backend_user,
                                  uint32_t *out_trampoline_end,
                                  aerovm_jit_enter_fn *out_enter_fn,
                                  void **out_hart_priv) {
    (void)core_abi;
    (void)backend_user;
    rv64_jit_state_t *jit = (rv64_jit_state_t *)arena->jit_handle;
    jit_emit_trampoline(jit);
    *out_trampoline_end = jit->trampoline_end;
    memcpy(out_enter_fn, &jit->enter_fn, sizeof(*out_enter_fn));
    *out_hart_priv = jit;
    return true;
}

static uint32_t a64_backend_compile_tb(const aerovm_jit_code_arena_t *arena,
                                       void *hart_priv,
                                       void *cpu_ctx,
                                       const aerovm_jit_tb_front_t *front,
                                       uint32_t tb_start_off,
                                       uint32_t tb_buf_cap,
                                       bool is_tier0,
                                       void *backend_user) {
    (void)arena;
    (void)backend_user;
    return a64_compile((rv64_jit_state_t *)hart_priv, (aerovm_cpu_t *)cpu_ctx,
                       front, tb_start_off, tb_buf_cap, is_tier0);
}

static void a64_backend_patch_chain(const aerovm_jit_code_arena_t *arena,
                                    void *hart_priv,
                                    uint32_t patch_off,
                                    uint32_t target_off,
                                    void *backend_user) {
    (void)arena;
    (void)backend_user;
    jit_set_chain((rv64_jit_state_t *)hart_priv, patch_off, target_off);
}

static const aerovm_jit_backend_t k_aerovm_jit_backend_aarch64 = {
    .name                     = "aarch64",
    .host_arch                = "aarch64",
    .description              = "Built-in AAPCS64 Tier-0/Tier-1 optimizing DBT (NEON + ARMv8-SHA2 + 19-GPR pinning)",
    .max_tb_insns             = 255U,
    .retry_insns              = 32U,
    .max_tb_bytes             = 262144U,
    .supports_tier0           = true,
    .allow_tail_self_loop     = true,
    .tier0_entry_patch_disp   = 4U,
    .init_hart                = a64_backend_init_hart,
    .destroy_hart             = NULL,
    .compile_tb               = a64_backend_compile_tb,
    .patch_chain              = a64_backend_patch_chain,
    .patch_cross_l1_fallback  = NULL,
    .backend_user             = NULL,
};

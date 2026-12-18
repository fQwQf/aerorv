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
    } else if (in->opcode == 0x0f && in->f3 == 2) {
        imm(b, 1, in->insn);
        imm(b, 2, (i << 8) | in->len);
        mov(b, 3, BUD);
        exit_call(b, (uintptr_t)rv64_jit_helper_cbo_zero);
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
                         int disp, unsigned width, uintptr_t fn, int cache_slot) {
    int base = read_gpr(b, in->rs1, 1);
    int va;
    if (disp == 0) {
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
        if (width == 1) {
            rr(b, 0x9274cc00, 2, va);
        } else {
            addi(b, 2, va, width-1);
            rr(b, 0x9274cc00, 2, 2);
        }
        cmp(b, cache_tag, 2);
        uint32_t miss_br = label(b, NE);
        mov(b, 0, cache_add);
        uint32_t resume_label = b->pos;
        a64_cache_job_t *cj = &b->cache_jobs[b->cache_job_n++];
        cj->miss_branch_off = miss_br;
        cj->resume_label = resume_label;
        cj->pc = in->pc;
        cj->insn = in->insn;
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
    j->insn = in->insn;
    j->idx = (uint16_t)i;
    j->len = in->len;
    j->is_store = store ? 1U : 0U;
    j->fn = fn;
    j->va_reg = (uint8_t)va;
    j->fix_tag = 0U;
    return va;
}
#include "jit_a64_vector.h"

static void memory(a64_t *b, const jit_insn_t *in, unsigned i, int cache_slot) {
    bool store = (in->opcode & 32) != 0;
    bool fp = (in->opcode & 4) != 0;
    unsigned size = in->f3 & 3;
    uintptr_t fn = store ? (uintptr_t)rv64_jit_helper_st_slow : (uintptr_t)rv64_jit_helper_ld_slow;
    int va = translate_mem(b, in, i, store, store ? jit_imm_s(in->insn) : jit_imm_i(in->insn),
                           1u << size, fn, cache_slot);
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
            if (size == 2) rr(b, 0xb2607c00, 1, 1);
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
typedef struct { uint8_t valid, src, other, op; } a64_not_t;
static unsigned a64_try_fuse_alu(a64_t *b, const jit_insn_t *insns, unsigned i,
                                 unsigned count, const uint8_t *omit_ext,
                                 const uint8_t *skip, const a64_rot_t *rot,
                                 const a64_not_t *notf) {
    if (skip[i] || rot[i].valid || notf[i].valid) return 0;
    const jit_insn_t *sh1 = &insns[i];
    a64_shift_t s1;
    if (!a64_decode_shift(sh1, &s1)) return 0;
    if (i + 1 >= count || skip[i + 1] || rot[i + 1].valid || notf[i + 1].valid) return 0;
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

/* Conservative forward analysis of guests regs whose architectural value is
 * guaranteed to equal sign_extend(low32(value)) at each instruction boundary.
 * Used by the lazy-sxtw path to decide which W ops can stay unextended and
 * which registers need a cold-path sxtw fixup before a potentially trapping
 * load. Consumed only inside pure-integer + load loop TBs. */
static void a64_compute_s32_domain(const jit_insn_t *insns, unsigned count,
                                   uint32_t *s32_before) {
    uint32_t mask = 0u;
    for (unsigned i = 0; i < count; ++i) {
        s32_before[i] = mask;
        const jit_insn_t *in = &insns[i];
        uint32_t rd = in->rd, r1 = in->rs1, r2 = in->rs2;
        switch (in->opcode) {
        case 0x1b: case 0x3b:
            if (rd) mask |= 1u << rd;
            break;
        case 0x13: {
            bool s32 = false;
            if (in->f3 == 0) {
                if (jit_imm_i(in->insn) == 0) s32 = (r1 == 0) || ((mask >> r1) & 1u);
                else s32 = false;
            } else if (in->f3 == 4 || in->f3 == 6 || in->f3 == 7) {
                s32 = (r1 == 0) || ((mask >> r1) & 1u);
            } else if (in->f3 == 5 && ((in->insn >> 26) & 0x3fu) == 0x10u) {
                /* 64-bit arithmetic right shift preserves S32. */
                s32 = (r1 == 0) || ((mask >> r1) & 1u);
            }
            if (rd) {
                if (s32) mask |= 1u << rd; else mask &= ~(1u << rd);
            }
            break;
        }
        case 0x33: {
            bool s32 = false;
            if (in->f7 == 0 && (in->f3 == 4 || in->f3 == 6 || in->f3 == 7)) {
                s32 = ((r1 == 0) || ((mask >> r1) & 1u)) &&
                      ((r2 == 0) || ((mask >> r2) & 1u));
            } else if (in->f7 == 0 && in->f3 == 0 && r2 == 0) {
                s32 = (r1 == 0) || ((mask >> r1) & 1u);
            }
            if (rd) {
                if (s32) mask |= 1u << rd; else mask &= ~(1u << rd);
            }
            break;
        }
        case 0x37:
            if (rd) mask |= 1u << rd;
            break;
        case 0x17: case 0x6f: case 0x67:
            if (rd) mask &= ~(1u << rd);
            break;
        case 0x03:
            if (rd) {
                bool s32 = (in->f3 <= 2U || in->f3 == 4U || in->f3 == 5U);
                if (s32) mask |= 1u << rd; else mask &= ~(1u << rd);
            }
            break;
        case 0x63: case 0x23: case 0x0f:
            break;
        default:
            if (rd) mask &= ~(1u << rd);
            break;
        }
    }
}

/* Backward 32-bit upper-half requirement analysis. RV64 *W ops sign-extend
 * bit 31 into the upper half, while AArch64 W ops zero-extend. A W result
 * only needs SXTW when some later consumer (or an observable state point)
 * can read the upper 32 bits before the register is overwritten. */
static void a64_analyze_upper32(const jit_insn_t *insns, unsigned count, uint8_t *omit_ext,
                                bool lazy_traps, const uint32_t *s32_before) {
    uint32_t need_full = 0xFFFFFFFFu;
    for (int i = (int)count - 1; i >= 0; --i) {
        const jit_insn_t *in = &insns[i];
        uint32_t rd = in->rd, rs1 = in->rs1, rs2 = in->rs2;
        switch (in->opcode) {
        case 0x03: case 0x23:
            if (lazy_traps) {
                uint32_t src = rs1 ? (1u << rs1) : 0u;
                if (in->opcode == 0x23 && in->f3 == 3 && rs2) src |= 1u << rs2;
                if (in->opcode == 0x03 && rd) need_full &= ~(1u << rd);
                need_full |= src;
            } else {
                /* May trap mid-TB: architectural state at any point during
                 * the instruction is fully observable. */
                need_full = 0xFFFFFFFFu;
            }
            break;
        case 0x2f: case 0x07: case 0x27:
        case 0x53: case 0x57: case 0x43: case 0x47: case 0x4b: case 0x4f:
        case 0x73:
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
            if (!lazy_traps) {
                if (in->opcode == 0x13) {
                    narrow = (f3 == 0 || f3 == 4 || f3 == 6 || f3 == 7);
                } else if (f7 == 0) {
                    narrow = (f3 == 0 || f3 == 4 || f3 == 6 || f3 == 7);
                } else if (f7 == 0x20) {
                    narrow = (f3 != 5); /* add/sub and logical bitwise variants */
                } else if (f7 == 0x01) {
                    narrow = (f3 == 0); /* MUL low half */
                }
            } else {
                /* Lazy traps: only preserve the upper half if sources are
                 * provably S32 (then bitwise results remain S32 and cold-path
                 * sxtw fixes traps), or for an exact 64-bit move. Arithmetic
                 * and MUL upper halves are not recoverable from low 32 bits. */
                if (in->opcode == 0x13 && f3 == 0 && jit_imm_i(in->insn) == 0) {
                    narrow = true; /* MV */
                } else if (in->opcode == 0x13 && (f3 == 4 || f3 == 6 || f3 == 7)) {
                    narrow = (rs1 == 0) ||
                             (s32_before != NULL && ((s32_before[i] >> rs1) & 1u) != 0u);
                } else if (in->opcode == 0x33 && f7 == 0 && (f3 == 4 || f3 == 6 || f3 == 7)) {
                    bool s1 = (rs1 == 0) ||
                              (s32_before != NULL && ((s32_before[i] >> rs1) & 1u) != 0u);
                    bool s2 = (rs2 == 0) ||
                              (s32_before != NULL && ((s32_before[i] >> rs2) & 1u) != 0u);
                    narrow = s1 && s2;
                }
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
            bool zba_full = in->opcode == 0x3b && in->f7 == 0x10 &&
                            (in->f3 == 2 || in->f3 == 4 || in->f3 == 6);
            bool add_uw = in->opcode == 0x3b && in->f7 == 0x04 && in->f3 == 0;
            bool zext_h = in->opcode == 0x3b && in->f7 == 0x04 && in->f3 == 4 && in->rs2 == 0;
            if (zba_full || add_uw) {
                /* SH{1,2,3}ADD.UW / ADD.UW produce full 64-bit results and
                 * consume the full upper 32 bits of rs2; only rs1 is zext.w. */
                if (rd) need_full &= ~(1u << rd);
                if (rs2) need_full |= 1u << rs2;
            } else if (zext_h) {
                /* ZEXT.H zero-extends the low 16 bits to a canonical 64-bit value. */
                if (rd) need_full &= ~(1u << rd);
            } else {
                bool omit = rd != 0 && !(need_full & (1u << rd));
                omit_ext[i] = (uint8_t)omit;
                if (rd) need_full &= ~(1u << rd);
            }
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
            /* The taken path exits here and observes full architectural state. */
            need_full = 0xFFFFFFFFu;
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

/* Fold NOT(temp,src) + AND/OR/XOR dest,other,temp into BIC/ORN/EON when the
 * negated temporary is dead after the combine and only pure ALU instructions
 * sit in between. */
static void a64_find_not_fuses(const jit_insn_t *insns, unsigned count,
                               uint8_t *skip, const a64_rot_t *rot, a64_not_t *notf) {
    memset(notf, 0, count * sizeof(*notf));
    for (unsigned i = 0; i < count; ++i) {
        if (skip[i] || rot[i].valid || notf[i].valid) continue;
        const jit_insn_t *ni = &insns[i];
        if (ni->ikind != IKIND_INLINE || ni->opcode != 0x13 || ni->f3 != 4 ||
            jit_imm_i(ni->insn) != -1 || ni->rd == 0 || ni->rd == ni->rs1) continue;
        unsigned kmax = i + 4u;
        if (kmax >= count) kmax = count - 1u;
        bool found = false;
        for (unsigned k = i + 1u; k <= kmax && !found; ++k) {
            if (skip[k] == 1u || rot[k].valid || notf[k].valid) continue;
            const jit_insn_t *cb = &insns[k];
            if (cb->ikind != IKIND_INLINE || cb->opcode != 0x33 || cb->f7 != 0 ||
                (cb->f3 != 4 && cb->f3 != 6 && cb->f3 != 7) || cb->rd == 0) continue;
            unsigned temp = ni->rd;
            unsigned other;
            if (cb->rs1 == temp && cb->rs2 != temp) other = cb->rs2;
            else if (cb->rs2 == temp && cb->rs1 != temp) other = cb->rs1;
            else continue;
            if (cb->rd != temp && !a64_reg_dead_after(insns, count, k + 1u, temp)) continue;
            bool ok = true;
            for (unsigned t = i + 1u; t < k && ok; ++t) {
                if (skip[t] == 1u) continue;
                const jit_insn_t *mid = &insns[t];
                if (!a64_pure_alu(mid)) { ok = false; break; }
                if (rot[t].valid) {
                    if (rot[t].src == temp || a64_writes_gpr(mid, temp) ||
                        a64_writes_gpr(mid, ni->rs1)) { ok = false; break; }
                } else if (a64_reads_gpr(mid, temp) || a64_writes_gpr(mid, temp) ||
                           a64_writes_gpr(mid, ni->rs1)) { ok = false; break; }
            }
            if (!ok) continue;
            skip[i] = 1u;
            notf[k].valid = 1u;
            notf[k].src = (uint8_t)ni->rs1;
            notf[k].other = (uint8_t)other;
            notf[k].op = (uint8_t)cb->f3;
            found = true;
        }
    }
}

/* AArch64 address-generation fusion: `(zext32(idx) << k) + base` and
 * `(idx >> s) & mask` can use the extended-register addressing and UBFX
 * forms directly.  W-shaped intermediates are tracked so their redundant
 * SXTW can be dropped when only low 32 bits are observed. */
typedef struct { uint8_t valid, idx, base, shift; } a64_addr_t;
typedef struct { uint8_t valid, src, dst, shift, width, w; } a64_bf_t;
typedef struct { uint8_t valid, a, b, acc, w; } a64_madd_t;
typedef struct { uint8_t valid, src, width, arith; } a64_ext_t;

static void a64_find_addr_fuses(const jit_insn_t *insns, unsigned count,
                                uint8_t *skip, const a64_rot_t *rot,
                                const a64_not_t *notf, uint8_t *omit_ext,
                                a64_addr_t *af) {
    memset(af, 0, count * sizeof(*af));
    for (unsigned i = 0; i < count; ++i) {
        const jit_insn_t *add = &insns[i];
        if (add->ikind != IKIND_INLINE || add->opcode != 0x33 || add->f3 != 0 ||
            add->f7 != 0 || add->rd == 0 || skip[i] || rot[i].valid || notf[i].valid)
            continue;
        for (int side = 0; side < 2; ++side) {
            unsigned sdst = side ? add->rs2 : add->rs1;
            unsigned base = side ? add->rs1 : add->rs2;
            if (sdst == 0 || sdst == base) continue;
            /* Find the SRLI that produced the ADD's shifted operand. */
            int sj = -1;
            for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8u; --k) {
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (a64_writes_gpr(in, sdst)) {
                    if (in->opcode == 0x13 && in->f3 == 5) sj = k;
                    break;
                }
                if (a64_reads_gpr(in, sdst)) break;
                if (a64_state_observing(in) || !a64_pure_alu(in)) break;
            }
            if (sj < 0) continue;
            const jit_insn_t *srli = &insns[sj];
            if (skip[sj] || rot[sj].valid || notf[sj].valid) continue;
            if ((srli->insn >> 26) != 0) continue; /* logical right shift */
            unsigned sh = (srli->insn >> 20) & 0x3fU;
            if (sh < 28U || sh > 32U) continue; /* k = 32 - sh in [0,4] */
            unsigned kshift = 32U - sh;
            unsigned tmp = srli->rs1;
            if (tmp == 0 || tmp == srli->rd) continue;
            /* The SRLI source must be SLLI-by-32 of a 32-bit index. */
            int p = -1;
            for (int k = sj - 1; k >= 0 && (unsigned)((unsigned)sj - (unsigned)k) <= 8u; --k) {
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (a64_writes_gpr(in, tmp)) {
                    if (in->opcode == 0x13 && in->f3 == 1) p = k;
                    break;
                }
                if (a64_reads_gpr(in, tmp)) break;
                if (a64_state_observing(in) || !a64_pure_alu(in)) break;
            }
            if (p < 0) continue;
            const jit_insn_t *slli = &insns[p];
            if (skip[p] || rot[p].valid || notf[p].valid) continue;
            if ((slli->insn >> 26) != 0 || ((slli->insn >> 20) & 0x3fU) != 32U ||
                slli->rd != tmp) continue;
            unsigned idx = slli->rs1;
            if (idx == tmp) continue;
            bool ok = true;
            for (unsigned t = (unsigned)p + 1u; t < (unsigned)sj; ++t) {
                const jit_insn_t *mid = &insns[t];
                if (a64_reads_gpr(mid, tmp) || a64_state_observing(mid) ||
                    !a64_pure_alu(mid)) { ok = false; break; }
            }
            if (!ok) continue;
            /* No intervening observation may change the original index value
             * before the ADD reads low32(idx). */
            for (unsigned t = (unsigned)p + 1u; t < i; ++t) {
                if (t == (unsigned)sj) continue;
                const jit_insn_t *mid = &insns[t];
                if (a64_state_observing(mid) || !a64_pure_alu(mid)) { ok = false; break; }
                if (a64_writes_gpr(mid, idx) && t != (unsigned)sj) { ok = false; break; }
            }
            if (!ok) continue;
            bool skip_srli = (add->rd == sdst) ||
                             a64_reg_dead_after(insns, count, i + 1U, sdst);
            if (sdst == idx && !skip_srli) continue;
            if (skip_srli && sdst == idx) {
                for (unsigned t = (unsigned)sj + 1u; t < i; ++t) {
                    if (a64_reads_gpr(&insns[t], idx)) { ok = false; break; }
                }
                if (!ok) continue;
            }
            bool skip_slli = skip_srli &&
                             a64_reg_dead_after(insns, count, (unsigned)sj + 1U, tmp);
            if (skip_slli) skip[p] = 1u;
            if (skip_srli) skip[sj] = 1u;
            af[i].valid = 1u;
            af[i].idx = (uint8_t)idx;
            af[i].base = (uint8_t)base;
            af[i].shift = (uint8_t)kshift;
            /* Omit the producer's SXTW when the fused ADD is the only consumer
             * of the W result and the register is overwritten/dead afterwards. */
            if (omit_ext != NULL) {
                int pi = -1;
                for (int k = p - 1; k >= 0 && (unsigned)((unsigned)p - (unsigned)k) <= 8u; --k) {
                    const jit_insn_t *in = &insns[k];
                    if (in->ikind != IKIND_INLINE) break;
                    if (a64_writes_gpr(in, idx)) {
                        if (in->opcode == 0x1b || in->opcode == 0x3b) pi = k;
                        break;
                    }
                    if (a64_reads_gpr(in, idx)) break;
                    if (a64_state_observing(in) || !a64_pure_alu(in)) break;
                }
                if (pi >= 0 && insns[pi].rd == idx && !skip[pi] &&
                    !rot[pi].valid && !notf[pi].valid && base != idx &&
                    (add->rd == idx ||
                     a64_reg_dead_after(insns, count, i + 1U, idx))) {
                    bool only_low = true;
                    for (unsigned t = (unsigned)pi + 1u; t < i; ++t) {
                        if (t == (unsigned)p || t == (unsigned)sj) continue;
                        if (skip[t]) continue;
                        if (a64_reads_gpr(&insns[t], idx) ||
                            a64_writes_gpr(&insns[t], idx)) { only_low = false; break; }
                    }
                    if (only_low) omit_ext[pi] = 1u;
                }
            }
            break;
        }
    }
}

/* Fuse a right shift followed by ANDI-mask into one UBFX.  The shift and the
 * mask may be separated by independent pure ALU instructions; emit UBFX at
 * the shift so the source value is consumed before any later rewrite. */
static void a64_find_bitfield_fuses(const jit_insn_t *insns, unsigned count,
                                    uint8_t *skip, const a64_rot_t *rot,
                                    const a64_not_t *notf, a64_bf_t *bf) {
    memset(bf, 0, count * sizeof(*bf));
    for (unsigned i = 0; i < count; ++i) {
        const jit_insn_t *andi = &insns[i];
        if (andi->ikind != IKIND_INLINE || andi->opcode != 0x13 || andi->f3 != 7 ||
            andi->rd == 0 || andi->rs1 == 0 || skip[i] || rot[i].valid || notf[i].valid ||
            i + 1u >= count)
            continue;
        if (i + 1u < count) {
            const jit_insn_t *nx = &insns[i + 1u];
            if (nx->ikind == IKIND_INLINE && nx->opcode == 0x63 &&
                (nx->f3 == 0u || nx->f3 == 1u) &&
                ((nx->rs1 == andi->rd && nx->rs2 == 0u) ||
                 (nx->rs2 == andi->rd && nx->rs1 == 0u)))
                continue; /* keep the ANDI+branch zero-test fusion */
        }
        int64_t imm = jit_imm_i(andi->insn);
        if (imm <= 0 || imm >= 2048) continue;
        unsigned mask = (unsigned)imm;
        if ((mask & (mask + 1U)) != 0U) continue;
        unsigned width = (unsigned)__builtin_ctz(mask + 1U);
        if (width == 0 || width > 11) continue;
        int j = -1;
        for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8u; --k) {
            const jit_insn_t *in = &insns[k];
            if (in->ikind != IKIND_INLINE) break;
            if (a64_writes_gpr(in, andi->rs1)) {
                if (in->opcode == 0x13 || in->opcode == 0x1b) j = k;
                break;
            }
            if (a64_reads_gpr(in, andi->rs1)) break;
            if (a64_state_observing(in) || !a64_pure_alu(in)) break;
        }
        if (j < 0) continue;
        const jit_insn_t *sh = &insns[j];
        if (skip[j] || rot[j].valid || notf[j].valid || bf[j].valid) continue;
        bool w = sh->opcode == 0x1b;
        if ((!w && sh->opcode != 0x13) || sh->f3 != 5) continue;
        unsigned top6 = sh->insn >> 26;
        if (top6 != 0 && top6 != 0x10) continue;
        unsigned shamt = (sh->insn >> 20) & (w ? 31U : 63U);
        unsigned shwidth = w ? 32U : 64U;
        if (shamt == 0 || shamt + width > shwidth) continue;
        bool ok = true;
        for (unsigned t = (unsigned)j + 1u; t < i; ++t) {
            const jit_insn_t *mid = &insns[t];
            if (a64_state_observing(mid) || !a64_pure_alu(mid)) { ok = false; break; }
            if (a64_reads_gpr(mid, sh->rd) || a64_writes_gpr(mid, sh->rd)) { ok = false; break; }
            if (andi->rd != sh->rd &&
                (a64_reads_gpr(mid, andi->rd) || a64_writes_gpr(mid, andi->rd))) {
                ok = false;
                break;
            }
        }
        if (!ok) continue;
        if (andi->rd != sh->rd &&
            !a64_reg_dead_after(insns, count, i + 1U, sh->rd)) continue;
        skip[i] = 1u;
        bf[j].valid = 1u;
        bf[j].src = (uint8_t)sh->rs1;
        bf[j].dst = (uint8_t)andi->rd;
        bf[j].shift = (uint8_t)shamt;
        bf[j].width = (uint8_t)width;
        bf[j].w = w ? 1u : 0u;
    }
}

/* Fuse (SLLI/SLLIW k) + (SRLI/SRLIW/SRAI/SRAIW k) into one A64
 * UBFX/SBFX extension of the low (width-k) source bits. Intervening pure
 * ALU instructions are allowed when they do not observe the shift temp or
 * alter the retained source. */
static void a64_find_ext_fuses(const jit_insn_t *insns, unsigned count,
                               uint8_t *skip, const a64_rot_t *rot,
                               const a64_not_t *notf, const a64_bf_t *bf,
                               a64_ext_t *extf) {
    memset(extf, 0, count * sizeof(*extf));
    for (unsigned i = 0; i < count; ++i) {
        const jit_insn_t *sh2 = &insns[i];
        if (sh2->ikind != IKIND_INLINE || sh2->rd == 0 || sh2->rs1 == 0 ||
            skip[i] || rot[i].valid || notf[i].valid || bf[i].valid)
            continue;
        bool w = false;
        if (sh2->opcode == 0x13 || sh2->opcode == 0x1b) w = sh2->opcode == 0x1b;
        else continue;
        if (sh2->f3 != 5) continue;
        unsigned top6 = sh2->insn >> 26;
        if (top6 != 0 && top6 != 0x10) continue;
        bool arith = top6 == 0x10;
        unsigned sh = (sh2->insn >> 20) & (w ? 31U : 63U);
        unsigned wbits = w ? 32U : 64U;
        if (sh == 0 || sh >= wbits) continue;
        unsigned tmp = sh2->rs1;
        int j = -1;
        for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8u; --k) {
            const jit_insn_t *in = &insns[k];
            if (in->ikind != IKIND_INLINE) break;
            if (a64_writes_gpr(in, tmp)) {
                if ((in->opcode == (w ? 0x1b : 0x13)) && in->f3 == 1 &&
                    (in->insn >> 26) == 0 &&
                    ((in->insn >> 20) & (w ? 31U : 63U)) == sh)
                    j = k;
                break;
            }
            if (a64_reads_gpr(in, tmp)) break;
            if (a64_state_observing(in) || !a64_pure_alu(in)) break;
        }
        if (j < 0) continue;
        const jit_insn_t *sh1 = &insns[j];
        if (skip[j] || rot[j].valid || notf[j].valid || bf[j].valid) continue;
        unsigned src = sh1->rs1;
        bool ok = true;
        for (unsigned t = (unsigned)j + 1u; t < i; ++t) {
            const jit_insn_t *mid = &insns[t];
            if (a64_state_observing(mid) || !a64_pure_alu(mid)) { ok = false; break; }
            if (a64_writes_gpr(mid, src)) { ok = false; break; }
        }
        if (!ok) continue;
        if (tmp != sh2->rd && !a64_reg_dead_after(insns, count, i + 1U, tmp)) continue;
        skip[j] = 1u;
        extf[i].valid = 1u;
        extf[i].src = (uint8_t)src;
        extf[i].width = (uint8_t)(wbits - sh);
        extf[i].arith = arith ? 1U : 0U;
    }
}

/* Fuse MULW+MADDW / MUL+ADD into AArch64 MADD when the product temp is dead. */
static void a64_find_madd_fuses(const jit_insn_t *insns, unsigned count,
                                uint8_t *skip, const a64_rot_t *rot,
                                const a64_not_t *notf, const a64_addr_t *af,
                                a64_madd_t *madd) {
    memset(madd, 0, count * sizeof(*madd));
    for (unsigned i = 0; i < count; ++i) {
        const jit_insn_t *add = &insns[i];
        bool w = add->opcode == 0x3b;
        if (add->ikind != IKIND_INLINE ||
            (add->opcode != 0x33 && add->opcode != 0x3b) ||
            add->f3 != 0 || add->f7 != 0 || add->rd == 0 ||
            skip[i] || rot[i].valid || notf[i].valid ||
            (af != NULL && af[i].valid)) continue;
        for (int side = 0; side < 2; ++side) {
            unsigned t = side ? add->rs2 : add->rs1;
            unsigned acc = side ? add->rs1 : add->rs2;
            if (t == 0 || t == acc) continue;
            int j = -1;
            for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8u; --k) {
                const jit_insn_t *in = &insns[k];
                if (in->ikind != IKIND_INLINE) break;
                if (a64_writes_gpr(in, t)) {
                    if (in->opcode == (w ? 0x3b : 0x33)) j = k;
                    break;
                }
                if (a64_reads_gpr(in, t)) break;
                if (a64_state_observing(in) || !a64_pure_alu(in)) break;
            }
            if (j < 0) continue;
            const jit_insn_t *mul = &insns[j];
            if (mul->opcode != (w ? 0x3b : 0x33) || mul->f3 != 0 || mul->f7 != 1 ||
                mul->rd != t || skip[j] || rot[j].valid || notf[j].valid ||
                (af != NULL && af[j].valid)) continue;
            bool ok = true;
            for (unsigned t2 = (unsigned)j + 1u; t2 < i; ++t2) {
                const jit_insn_t *mid = &insns[t2];
                if (a64_writes_gpr(mid, mul->rs1) || a64_writes_gpr(mid, mul->rs2)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) continue;
            if (add->rd != t &&
                !a64_reg_dead_after(insns, count, i + 1U, t)) continue;
            skip[j] = 1u;
            madd[i].valid = 1u;
            madd[i].a = mul->rs1;
            madd[i].b = mul->rs2;
            madd[i].acc = (uint8_t)acc;
            madd[i].w = w ? 1u : 0u;
            break;
        }
    }
}

/* Recognize the RV64GC SHA-256 one-round self-loop emitted by the guest
 * SHA-256 implementation. The loop body is verified instruction-by-instruction
 * (including the cyclic working-register moves and inlined jump) before the
 * native SHA2 helper may replace all remaining rounds of the loop. */
static bool a64_match_sha256_round_loop(const jit_insn_t *insns, unsigned count,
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

/* Recognize the RV64GC SHA-256 message-schedule self-loop. */
static bool a64_match_sha256_schedule_loop(const jit_insn_t *insns, unsigned count,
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

static void a64_emit_sha256_sched_accel(a64_t *b, uint64_t exit_pc, unsigned count) {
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
    imm(b, 2, count);
    call(b, (uintptr_t)rv64_jit_sha256_schedule);
    cmp(b, 0, ZR);
    uint32_t partial_br = label(b, LT);
    uint32_t fail_br = label(b, EQ);
    rrr(b, 0xcb000000, BUD, BUD, 0);
    a64_exit_chain_no_sync(b, exit_pc);
    bind(b, partial_br);
    rrr(b, 0xcb000000, 1, ZR, 0); /* x1 = -x0 (steps) */
    rrr(b, 0xcb000000, BUD, BUD, 1);
    bind(b, fail_br);
    for (unsigned g = 1U; g < 32U; ++g) {
        if (b->slot[g]) ld(b, b->slot[g], rv_reg_off((unsigned)g));
    }
    bind(b, skip_br);
}

static void a64_emit_mem_loop_accel(a64_t *b, uint64_t exit_pc, unsigned count, uint64_t meta) {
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
    imm(b, 2, meta);
    call(b, (uintptr_t)rv64_jit_mem_loop);
    cmp(b, 0, ZR);
    uint32_t partial_br = label(b, LT);
    uint32_t fail_br = label(b, EQ);
    rrr(b, 0xcb000000, BUD, BUD, 0);
    a64_exit_chain_no_sync(b, exit_pc);
    bind(b, partial_br);
    rrr(b, 0xcb000000, 1, ZR, 0);
    rrr(b, 0xcb000000, BUD, BUD, 1);
    bind(b, fail_br);
    for (unsigned g = 1U; g < 32U; ++g) {
        if (b->slot[g]) ld(b, b->slot[g], rv_reg_off((unsigned)g));
    }
    (void)count;
    bind(b, skip_br);
}

static void a64_emit_sha256_accel(a64_t *b, uint64_t exit_pc, unsigned count) {
    /* Respect pending asynchronous exits before taking the accelerated path. */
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
    imm(b, 2, count);
    call(b, (uintptr_t)rv64_jit_sha256_rounds);
    cmp(b, 0, ZR);
    uint32_t partial_br = label(b, LT);
    uint32_t fail_br = label(b, EQ);
    rrr(b, 0xcb000000, BUD, BUD, 0);
    a64_exit_chain_no_sync(b, exit_pc);
    bind(b, partial_br);
    rrr(b, 0xcb000000, 1, ZR, 0); /* x1 = -x0 (steps) */
    rrr(b, 0xcb000000, BUD, BUD, 1);
    bind(b, fail_br);
    for (unsigned g = 1U; g < 32U; ++g) {
        if (b->slot[g]) ld(b, b->slot[g], rv_reg_off((unsigned)g));
    }
    bind(b, skip_br);
}

static bool jit_resolve_fetch_page(rv64_cpu_t *ctx, uint64_t va, uint32_t flags,
                                   uint64_t *out_pa, const uint8_t **out_host_page,
                                   uint32_t *out_ram_page_4k, uint32_t *out_limit_4k,
                                   bool *out_is_zero_page, uint64_t *out_trap_cause,
                                   uint64_t *out_trap_tval);

static bool a64_fetch_insn_at(rv64_cpu_t *ctx, uint64_t pc, uint32_t flags,
                              uint32_t *out_insn, uint8_t *out_len) {
    uint64_t pa = 0ULL, tc = 0ULL, tv = 0ULL;
    const uint8_t *hp = NULL;
    uint32_t p4k = 0U, lim = 0U;
    bool zero = false;
    if (!jit_resolve_fetch_page(ctx, pc, flags, &pa, &hp, &p4k, &lim, &zero, &tc, &tv)) return false;
    uint32_t off = (uint32_t)(pc & 0xFFFULL);
    if (off + 2U > lim) return false;
    uint16_t low = 0U;
    if (!zero) {
        if (hp == NULL) return false;
        memcpy(&low, hp + off, 2u);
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
    if (!zero) memcpy(&high, hp + off + 2U, 2u);
    *out_insn = (uint32_t)low | ((uint32_t)high << 16);
    *out_len = 4U;
    return true;
}

/* Recognizes the 16-word big-endian input loading loop, which calls a helper
 * function to byte-swap each word. The continuation TB, call-site TB and the
 * callee bytes are all verified before the native load/bswap/store helper may
 * replace the remaining iterations of the loop. */
static bool a64_match_sha256_loadswap(rv64_cpu_t *ctx, const jit_insn_t *insns,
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
        uint32_t w = 0U; uint8_t len = 0U;
        if (!a64_fetch_insn_at(ctx, pc, flags, &w, &len)) return false;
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
        uint32_t w = 0U; uint8_t len = 0U;
        if (!a64_fetch_insn_at(ctx, pc, flags, &w, &len)) return false;
        if (w != bswap_pat[i]) return false;
        pc += len;
    }
    if (exit_pc != NULL) *exit_pc = insns[3].pc + insns[3].len;
    return true;
}

static void a64_emit_sha256_loadswap_accel(a64_t *b, uint64_t exit_pc, unsigned count) {
    mov(b, 0, CTX);
    mov(b, 1, BUD);
    imm(b, 2, count);
    mov(b, 3, PC);
    call(b, (uintptr_t)rv64_jit_sha256_loadswap);
    cmp(b, 0, ZR);
    uint32_t fail_br = label(b, EQ);
    rrr(b, 0xcb000000, BUD, BUD, 0);
    a64_exit_chain_no_sync(b, exit_pc);
    bind(b, fail_br);
}

static uint32_t a64_compile(rv64_jit_state_t *jit, rv64_cpu_t *ctx, const jit_insn_t *insns, unsigned count,
                            uint32_t flags, uint32_t page, uint16_t *score, bool loop,
                            bool unlinked, bool partial, uint32_t start, uint32_t cap, uint64_t vtype,
                            bool tier0, rv64_tb_t *hot_tb) {
    a64_t code = {.jit=jit, .pos=start, .cap=cap, .start=insns->pc, .flags=flags,
                  .page=page, .unlinked=unlinked, .partial=partial, .s32_before=NULL};
    a64_t *b = &code;
    uint64_t sha_load_exit_pc = 0ULL;
    bool sha_load_accel = !loop && ctx != NULL &&
                          a64_match_sha256_loadswap(ctx, insns, count, loop, flags,
                                                    &sha_load_exit_pc);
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
        if (sha_load_accel) a64_emit_sha256_loadswap_accel(b, sha_load_exit_pc, count);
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
    uint8_t sel_g[20], sel_r[20];
    unsigned nsel = 0;
    unsigned npins = sizeof(pinned_slots) / sizeof(pinned_slots[0]);
    if (tier0 && npins > 8U) npins = 8U; /* small cold window: light pin set */
    unsigned min_score = loop ? (tier0 ? 2U : 1U) : 6U;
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
    bool lazy_ok = !tier0 && loop &&
        !(((flags & TB_FLAG_MPRV) != 0U) && ((flags & 3U) == (uint32_t)RV_PRIV_M));
    uint32_t used = 0u;
    if (lazy_ok) {
        for (unsigned i = 0; i < count; ++i) {
            const jit_insn_t *in = &insns[i];
            if (in->ikind != IKIND_INLINE) { lazy_ok = false; break; }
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
    if (loop && !tier0 && !jit->is_smp) {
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
                imm(b, b->cache_tag[s], 1u);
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
    uint64_t sha_exit_pc = 0ULL;
    bool sha_round_accel = loop && jit->has_sha2 && !jit->is_smp &&
                           a64_match_sha256_round_loop(insns, count, loop, &sha_exit_pc);
    bool sha_sched_accel = !sha_round_accel && loop && jit->has_sha2 && !jit->is_smp &&
                           a64_match_sha256_schedule_loop(insns, count, loop, &sha_exit_pc);
    jit_mem_loop_t a64_mem_ml;
    bool a64_mem_loop_accel = !sha_round_accel && !sha_sched_accel && loop && !jit->is_smp &&
                              jit_match_mem_loop(insns, count, loop, &a64_mem_ml);
    if (loop) {
        pin_doubles(b, insns, count);
        if (sha_round_accel) a64_emit_sha256_accel(b, sha_exit_pc, count);
        else if (sha_sched_accel) a64_emit_sha256_sched_accel(b, sha_exit_pc, count);
        else if (a64_mem_loop_accel) {
            a64_emit_mem_loop_accel(b, a64_mem_ml.exit_pc, count,
                                    jit_mem_loop_meta(&a64_mem_ml, count));
        }
        b->loop = b->pos;
        guard(b, count, true);
    }
    uint32_t s32_before[RV_JIT_MAX_TB_INSNS];
    bool lazy_sxtw = lazy_ok;
    uint8_t omit_ext[RV_JIT_MAX_TB_INSNS];
    memset(omit_ext, 0, count);
    uint8_t skip_rot[RV_JIT_MAX_TB_INSNS];
    a64_rot_t rot[RV_JIT_MAX_TB_INSNS];
    a64_not_t notf[RV_JIT_MAX_TB_INSNS];
    a64_addr_t af[RV_JIT_MAX_TB_INSNS];
    a64_bf_t bf[RV_JIT_MAX_TB_INSNS];
    a64_ext_t extf[RV_JIT_MAX_TB_INSNS];
    a64_madd_t madd[RV_JIT_MAX_TB_INSNS];
    if (!tier0) {
        if (lazy_sxtw) a64_compute_s32_domain(insns, count, s32_before);
        b->s32_before = lazy_sxtw ? s32_before : NULL;
        a64_analyze_upper32(insns, count, omit_ext, lazy_sxtw, s32_before);
        a64_find_rotates(insns, count, skip_rot, rot);
        a64_find_not_fuses(insns, count, skip_rot, rot, notf);
        a64_find_addr_fuses(insns, count, skip_rot, rot, notf, omit_ext, af);
        a64_find_bitfield_fuses(insns, count, skip_rot, rot, notf, bf);
        a64_find_ext_fuses(insns, count, skip_rot, rot, notf, bf, extf);
        a64_find_madd_fuses(insns, count, skip_rot, rot, notf, af, madd);
    } else {
        /* Tier-0: skip multi-pass dataflow/rotation analyses; keep basic
         * immediate/shift-combine fusions only. */
        b->s32_before = NULL;
        memset(skip_rot, 0, count);
        memset(rot, 0, count * sizeof(a64_rot_t));
        memset(notf, 0, count * sizeof(a64_not_t));
        memset(af, 0, count * sizeof(a64_addr_t));
        memset(bf, 0, count * sizeof(a64_bf_t));
        memset(extf, 0, count * sizeof(a64_ext_t));
        memset(madd, 0, count * sizeof(a64_madd_t));
    }
    uint8_t next_cache_slot = 0U;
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
        if (notf[i].valid) {
            int d = b->slot[in->rd] ? b->slot[in->rd] : 0;
            int rn = read_gpr(b, notf[i].other, 1);
            int rm = read_gpr(b, notf[i].src, 2);
            uint32_t base = notf[i].op == 7 ? 0x8a200000u :
                            notf[i].op == 6 ? 0xaa200000u : 0xca200000u;
            rrr(b, base, d, rn, rm);
            write_gpr(b, in->rd, d);
            if (i + 1u == count) direct(b, next, count);
            continue;
        }
        if (af[i].valid) {
            int d = b->slot[in->rd] ? b->slot[in->rd] : 0;
            int rn;
            if (af[i].base == 0u) {
                /* Extended-register ADD encodes Rn=31 as SP, not XZR. */
                mov(b, 1, ZR);
                rn = 1;
            } else {
                rn = read_gpr(b, af[i].base, 1);
            }
            int rm;
            if (af[i].idx == 0u) rm = ZR;
            else if (b->slot[af[i].idx]) rm = b->slot[af[i].idx];
            else { ld(b, 2, rv_reg_off(af[i].idx)); rm = 2; }
            word(b, 0x8b200000u | ((uint32_t)rm << 16) | (2u << 13) |
                     ((uint32_t)af[i].shift << 10) |
                     ((uint32_t)rn << 5) | (uint32_t)d);
            write_gpr(b, in->rd, d);
            if (i + 1u == count) direct(b, next, count);
            continue;
        }
        if (bf[i].valid) {
            int d = b->slot[bf[i].dst] ? b->slot[bf[i].dst] : 0;
            int n = read_gpr(b, bf[i].src, 1);
            uint32_t base = bf[i].w ? 0x53000000u : 0xd3400000u;
            word(b, base | ((uint32_t)bf[i].shift << 16) |
                     ((uint32_t)(bf[i].shift + bf[i].width - 1U) << 10) |
                     ((uint32_t)n << 5) | (uint32_t)d);
            write_gpr(b, bf[i].dst, d);
            if (i + 1u == count) direct(b, next, count);
            continue;
        }
        if (extf[i].valid) {
            int d = b->slot[in->rd] ? b->slot[in->rd] : 0;
            int n = read_gpr(b, extf[i].src, 1);
            uint32_t base = extf[i].arith ? 0x93400000u : 0xd3400000u;
            word(b, base | ((uint32_t)(extf[i].width - 1U) << 10) |
                     ((uint32_t)n << 5) | (uint32_t)d);
            write_gpr(b, in->rd, d);
            if (i + 1u == count) direct(b, next, count);
            continue;
        }
        if (madd[i].valid) {
            int d = b->slot[in->rd] ? b->slot[in->rd] : 0;
            int rn = read_gpr(b, madd[i].a, 1);
            int rm = read_gpr(b, madd[i].b, 2);
            int ra = read_gpr(b, madd[i].acc, 3);
            uint32_t base = madd[i].w ? 0x1b000000u : 0x9b000000u;
            word(b, base | ((uint32_t)rm << 16) | ((uint32_t)ra << 10) |
                     ((uint32_t)rn << 5) | (uint32_t)d);
            if (madd[i].w && !omit_ext[i]) rr(b, 0x93407c00, d, d);
            write_gpr(b, in->rd, d);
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
        if (i + 1u < count && skip_rot[i] == 0u && skip_rot[i + 1u] == 0u &&
            in->ikind == IKIND_INLINE && in->opcode == 0x13 && in->f3 == 7 &&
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
                        direct(b, br->pc + jit_imm_b(br->insn), i + 2u);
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
                    static const unsigned cond[] = {EQ, NE, 0, 0, LT, GE, LO, HS};
                    uint32_t other = label(b, cond[br->f3] ^ 1);
                    direct(b, br->pc + jit_imm_b(br->insn), i + 2u);
                    bind(b, other);
                    direct(b, br->pc + br->len, i + 2u);
                    goto done;
                }
            }
        }
        /* Peephole fusions before generic per-op lowering. */
        unsigned fused = (skip_rot[i] == 0u)
            ? a64_try_fuse_alu(b, insns, i, count, omit_ext, skip_rot, rot, notf) : 0u;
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
            uint64_t taken = in->pc + (uint64_t)jit_imm_b(in->insn);
            bool forward = taken > in->pc;
            bool interior = (i + 1u < count) && forward && (taken != next);
            bool zero_rs = (in->f3 == 0U || in->f3 == 1U) &&
                           ((in->rs1 == 0U) != (in->rs2 == 0U));
            if (interior) {
                uint32_t br_off;
                if (zero_rs) {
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
                int x = read_gpr(b, in->rs1, 1), y = read_gpr(b, in->rs2, 2);
                cmp(b, x, y);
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
            }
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
                int slot = -1;
                if (b->jit->ic_used < RV_JIT_IC_SIZE)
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
            if (csr_fast(b, in, i)) break;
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
            break;
        case 0x57: case 0x07: case 0x27:
            if (in->opcode == 0x57 || (in->f3 != 2 && in->f3 != 3)) {
                if (vec_fast(b, in, i, &vtype)) break;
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
            int cache_slot = -1;
            if (in->opcode == 0x03U && next_cache_slot < b->cache_n) {
                cache_slot = next_cache_slot++;
            }
            memory(b, in, i, cache_slot);
            break;
        }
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
            /* The C refill helper clobbers x2; restore the expected page tag
             * for the cache update at resume_off (x1 still holds VA). */
            unsigned width = 1u << ((j->insn >> 12) & 3u);
            if (width == 1u) {
                rr(b, 0x9274cc00, 2, 1);
            } else {
                addi(b, 2, 1, (int)width - 1);
                rr(b, 0x9274cc00, 2, 2);
            }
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

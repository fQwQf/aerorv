/* Deterministic differential test. Include the C execution core to use its
 * private machine constructor and instruction oracle without a JVM. */
#include "../src/ocriscv_native.c"
#include <stdio.h>
#include <inttypes.h>
#include <assert.h>

static uint64_t seed = UINT64_C(0xc001d00d5555abcd);
static uint64_t random64(void) {
    seed ^= seed << 13;
    seed ^= seed >> 7;
    seed ^= seed << 17;
    return seed;
}

static uint32_t instruction(void) {
    static const uint32_t ops[] = {
        0x33, 0x40000033, 0x1033, 0x2033, 0x3033, 0x4033, 0x5033, 0x40005033, 0x6033, 0x7033,
        0x3b, 0x4000003b, 0x103b, 0x503b, 0x4000503b, 0x60001033, 0x60005033, 0x6000103b,
        0x02000033, 0x02001033, 0x02002033, 0x02003033, 0x02004033, 0x02005033, 0x02006033,
        0x02007033, 0x0200003b, 0x0200403b, 0x0200503b, 0x0200603b, 0x0200703b,
        0x20002033, 0x2000403b, 0x20006033, 0x0a004033, 0x0a005033, 0x0a006033, 0x0a007033,
        0x48001033, 0x48005033, 0x28001033, 0x68001033, 0x40004033, 0x40006033, 0x40007033,
        0x53, 0x02000053, 0x08000053, 0x0a000053, 0x12000053, 0x1a000053,
        0x43, 0x02000043, 0x02000047, 0x0200004b, 0x0200004f
    };
    uint32_t regs = random64() & 0x01ff8f80u;
    switch (random64() % 8) {
    case 0: return (random64() & 0xffffff80u) | 0x37; /* LUI */
    case 1: return (random64() & 0xffff8f80u) | 0x13;
    case 2: return (random64() & 0xffff8f80u) | 0x1b;
    case 3: return regs | 0x4000501b;
    default: return regs | ops[random64() % (sizeof(ops)/sizeof(*ops))];
    }
}


static uint32_t t_enc_i(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, int32_t imm) {
    return (((uint32_t)imm & 0xfffu) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
static uint32_t t_enc_r(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t f7) {
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
static uint32_t t_enc_shift(bool w, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t sh, bool arith) {
    return ((arith ? 0x10u : 0u) << 26) | ((sh & (w ? 31u : 63u)) << 20) |
           (rs1 << 15) | (f3 << 12) | (rd << 7) | (w ? 0x1bu : 0x13u);
}
static uint32_t enc_a(uint32_t funct5, uint32_t f3, uint32_t rd, uint32_t rs1, uint32_t rs2, uint32_t aqrl) {
    return ((funct5 & 0x1fu) << 27) | ((rs2 & 0x1fu) << 20) | (rs1 << 15) |
           ((f3 & 0x7u) << 12) | (rd << 7) | ((aqrl & 0x3u) << 25) | 0x2fu;
}
static void check_directed(rv64_machine_t *m, const char *name, const uint32_t *body, unsigned n) {
    rv64_cpu_t *ref = m->harts[0], *jit = m->harts[1];
    uint32_t prog[96];
    for (unsigned i = 0; i < 96; ++i) prog[i] = i < n ? body[i] : 0x00000013u; /* NOP */
    static const unsigned budgets[] = {1, 2, 3, 5, 7, 11, 97};
    for (unsigned trial = 0; trial < 16; ++trial) {
        for (unsigned g = 0; g < 32; ++g) {
            if (g) ref->regs[g] = jit->regs[g] = random64();
            ref->fregs[g] = jit->fregs[g] = random64();
        }
        ref->pc = jit->pc = 0x80000000ULL;
        ref->fcsr = jit->fcsr = 0;
        for (unsigned i = 0; i < 96; ++i) ram_write_u32_off(jit, i * 4, prog[i]);
        unsigned pc = 0, bi = trial % (sizeof(budgets)/sizeof(budgets[0]));
        while (pc < 96) {
            unsigned budget = budgets[bi++ % (sizeof(budgets)/sizeof(budgets[0]))];
            if (budget > 96 - pc) budget = 96 - pc;
            for (unsigned j = 0; j < budget; ++j) {
                uint64_t npc, tc, tv;
                int rc = execute_insn32(ref, prog[pc + j], 4, &npc, &tc, &tv);
                if (rc != STEP_OK) {
                    fprintf(stderr, "directed %s bad insn pc=%u j=%u word=%08x rc=%d\n",
                            name, pc, j, prog[pc + j], rc);
                    abort();
                }
                ref->pc = npc;
            }
            rv64_clint_live_t clint = {.jit_budget_base = budget};
            int64_t left = rv64_jit_run(jit, budget, &clint);
            if (left || jit->pc != ref->pc || ref->fcsr != jit->fcsr || ref->mstatus != jit->mstatus ||
                memcmp(ref->regs, jit->regs, sizeof(ref->regs)) ||
                memcmp(ref->fregs, jit->fregs, sizeof(ref->fregs))) {
                fprintf(stderr, "directed %s trial %u pc %u budget %u jitpc %#" PRIx64 "\n",
                        name, trial, pc, budget, jit->pc);
                for (unsigned g = 0; g < 32; ++g)
                    if (ref->regs[g] != jit->regs[g])
                        fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, ref->regs[g], jit->regs[g]);
                exit(1);
            }
            pc += budget;
        }
    }
}
static void check_control_program(rv64_machine_t *m, const char *name,
                                  const uint32_t *prog, unsigned n, unsigned steps) {
    rv64_cpu_t *ref = m->harts[0], *jit = m->harts[1];
    for (unsigned g = 0; g < 32; ++g) {
        if (g) ref->regs[g] = jit->regs[g] = random64();
        ref->fregs[g] = jit->fregs[g] = random64();
    }
    ref->pc = jit->pc = 0x80000000ULL;
    ref->fcsr = jit->fcsr = 0;
    for (unsigned i = 0; i < 16; ++i) ram_write_u32_off(jit, i * 4, i < n ? prog[i] : 0x00000013u);
    for (unsigned i = 0; i < steps; ++i) {
        uint64_t insn_off = (ref->pc - 0x80000000ULL) / 4ULL;
        uint32_t insn = insn_off < 16 ? (insn_off < n ? prog[insn_off] : 0x00000013u) : 0x00000013u;
        uint64_t npc = 0, tc = 0, tv = 0;
        int rc = execute_insn32(ref, insn, 4, &npc, &tc, &tv);
        assert(rc == STEP_OK);
        ref->pc = npc;
    }
    rv64_clint_live_t clint = {.jit_budget_base = (int64_t)steps};
    int64_t left = rv64_jit_run(jit, (int64_t)steps, &clint);
    if (left || jit->pc != ref->pc || memcmp(ref->regs, jit->regs, sizeof(ref->regs))) {
        fprintf(stderr, "control %s FAIL left=%" PRId64 " pc=%#" PRIx64 "/%#" PRIx64 "\n",
                name, left, jit->pc, ref->pc);
        for (unsigned g = 0; g < 32; ++g)
            if (ref->regs[g] != jit->regs[g])
                fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, ref->regs[g], jit->regs[g]);
        exit(1);
    }
}

/* LR/SC reservation semantics need independent backing RAM for the reference
 * hart and the JIT hart because ordinary stores mutate memory. */
static void check_atomic_reservation(void) {
    const uint64_t base = 0x80000000ULL, size = 1ULL << 20;
    rv64_machine_t *rm = create_machine(base, size, 1U);
    rv64_machine_t *jm = create_machine(base, size, 2U);
    assert(rm && jm);
    rv64_cpu_t *ref = rm->harts[0], *jit = jm->harts[1];
    const uint32_t prog[21] = {
        enc_u(0x17, 5, 0),
        t_enc_i(0x13, 5, 0, 5, 0x400),
        t_enc_i(0x13, 6, 0, 0, 0x123),
        enc_s(0x23, 2, 5, 6, 0),            /* sw x6,0(x5) */
        enc_s(0x23, 3, 5, 6, 0),            /* sd x6,0(x5) */
        enc_a(0x02, 2, 8, 5, 0, 0),         /* lr.w x8,(x5) */
        t_enc_i(0x13, 9, 0, 0, 0x456),
        enc_s(0x23, 2, 5, 9, 0),            /* sw x9,0(x5): invalidates reservation */
        t_enc_i(0x13, 10, 0, 0, 0x789),
        enc_a(0x03, 2, 11, 5, 10, 0),       /* sc.w x11,x10,(x5): must fail */
        t_enc_i(0x03, 12, 2, 5, 0),         /* lw x12,0(x5): 0x456 */
        enc_a(0x02, 2, 13, 5, 0, 0),        /* lr.w x13,(x5) */
        enc_s(0x23, 2, 5, 9, 8),            /* sw x9,8(x5): other granule */
        enc_a(0x03, 2, 14, 5, 10, 0),       /* sc.w x14,x10,(x5): must succeed */
        t_enc_i(0x03, 15, 2, 5, 0),         /* lw x15,0(x5): 0x789 */
        enc_a(0x02, 3, 16, 5, 0, 0),        /* lr.d x16,(x5) */
        enc_s(0x23, 3, 5, 9, 0),            /* sd x9,0(x5): invalidates reservation */
        enc_a(0x03, 3, 17, 5, 10, 0),       /* sc.d x17,x10,(x5): must fail */
        enc_a(0x02, 3, 18, 5, 0, 0),        /* lr.d x18,(x5) */
        enc_a(0x03, 3, 19, 5, 10, 0),       /* sc.d x19,x10,(x5): must succeed */
        t_enc_i(0x03, 20, 3, 5, 0),         /* ld x20,0(x5): 0x789 */
    };
    const unsigned budgets[] = {1, 2, 3, 5, 7, 11, 97};
    for (unsigned trial = 0; trial < 8; ++trial) {
        for (unsigned g = 0; g < 32; ++g) {
            if (g) ref->regs[g] = jit->regs[g] = random64();
            ref->fregs[g] = jit->fregs[g] = random64();
        }
        ref->pc = jit->pc = base;
        ref->fcsr = jit->fcsr = 0;
        for (unsigned i = 0; i < 96; ++i) {
            uint32_t w = i < 21 ? prog[i] : 0x00000013u;
            ram_write_u32_off(ref, i * 4, w);
            ram_write_u32_off(jit, i * 4, w);
        }
        for (unsigned off = 0x3f0; off < 0x430; off += 8) {
            uint64_t v = random64();
            /* write through the data stores in the program; clear initial cells first */
            uint32_t lo = (uint32_t)v, hi = (uint32_t)(v >> 32);
            ram_write_u32_off(ref, off, lo); ram_write_u32_off(ref, off + 4, hi);
            ram_write_u32_off(jit, off, lo); ram_write_u32_off(jit, off + 4, hi);
        }
        unsigned pc = 0, bi = trial % 7;
        while (pc < 96) {
            unsigned budget = budgets[bi++ % 7];
            if (budget > 96 - pc) budget = 96 - pc;
            for (unsigned j = 0; j < budget; ++j) {
                const uint32_t insn = pc + j < 21 ? prog[pc + j] : 0x00000013u;
                uint64_t npc = 0, tc = 0, tv = 0;
                int rc = execute_insn32(ref, insn, 4, &npc, &tc, &tv);
                assert(rc == STEP_OK);
                ref->pc = npc;
            }
            rv64_clint_live_t clint = { .jit_budget_base = (int64_t)budget };
            int64_t left = rv64_jit_run(jit, (int64_t)budget, &clint);
            if (left || jit->pc != ref->pc ||
                memcmp(ref->regs, jit->regs, sizeof(ref->regs))) {
                fprintf(stderr, "atomic_resv FAIL trial %u pc %u budget %u left %" PRId64 "\n",
                        trial, pc, budget, left);
                for (unsigned g = 0; g < 32; ++g)
                    if (ref->regs[g] != jit->regs[g])
                        fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, ref->regs[g], jit->regs[g]);
                exit(1);
            }
            for (unsigned off = 0x3f0; off < 0x430; off += 8) {
                if (ram_read_u64_off(ref, off) != ram_read_u64_off(jit, off)) {
                    fprintf(stderr, "atomic_resv mem FAIL off=%#x\n", off);
                    exit(1);
                }
            }
            pc += budget;
        }
    }
    destroy_machine(jm);
    destroy_machine(rm);
}
static void directed_tests(rv64_machine_t *m) {
    /* LUI + ADDI / ADDIW constant pairs (including 32-bit sign-wrap). */
    const uint32_t luipairs[] = {
        t_enc_i(0x37, 5, 0, 0, 0x24207),
        t_enc_i(0x1b, 5, 0, 5, 219),
        t_enc_i(0x37, 6, 0, 0, (int32_t)0xd76aa000),
        t_enc_i(0x1b, 6, 0, 6, 1144),
        t_enc_i(0x37, 7, 0, 0, 0x12345),
        t_enc_i(0x13, 7, 0, 7, -7),
        enc_r(0x33, 8, 0, 5, 6, 0),
        enc_r(0x33, 9, 0, 7, 8, 0),
    };
    check_directed(m, "luipairs", luipairs, sizeof(luipairs)/4);
    /* 32-bit rotate chain, temp overwritten, full-64 consumers force SXTW. */
    const uint32_t rot32[] = {
        t_enc_i(0x1b, 5, 0, 0, -123),
        t_enc_shift(true, 6, 5, 5, 20, false),
        t_enc_shift(true, 5, 1, 5, 12, false),
        t_enc_r(0x3b, 5, 0, 5, 6, 0),
        t_enc_i(0x1b, 6, 0, 0, 7),
        t_enc_r(0x3b, 7, 0, 5, 0, 0),
        t_enc_r(0x33, 8, 0, 7, 0, 0),
        t_enc_shift(true, 9, 5, 5, 7, false),
        t_enc_shift(true, 5, 1, 5, 25, false),
        t_enc_r(0x3b, 5, 0, 5, 9, 0),
        t_enc_i(0x1b, 9, 0, 0, 1),
        t_enc_r(0x33, 10, 0, 5, 0, 0),
        t_enc_r(0x3b, 11, 0, 7, 6, 0),
        t_enc_r(0x33, 12, 0, 11, 8, 0),
    };
    check_directed(m, "rot32", rot32, sizeof(rot32)/4);
    /* Rotate where the shift temp stays live: must preserve temp sign-extension. */
    const uint32_t rotlive[] = {
        t_enc_i(0x1b, 5, 0, 0, -999),
        t_enc_shift(true, 6, 5, 5, 12, false),
        t_enc_shift(true, 5, 1, 5, 20, false),
        t_enc_r(0x3b, 5, 0, 5, 6, 0),
        t_enc_r(0x3b, 8, 0, 6, 0, 0),
        t_enc_r(0x33, 9, 0, 5, 0, 0),
        t_enc_r(0x33, 10, 0, 8, 9, 0),
    };
    check_directed(m, "rotlive", rotlive, sizeof(rotlive)/4);
    /* 64-bit rotate with XOR combine. */
    const uint32_t rot64[] = {
        t_enc_i(0x13, 5, 0, 0, -1234),
        t_enc_shift(false, 6, 5, 5, 51, false),
        t_enc_shift(false, 5, 1, 5, 13, false),
        t_enc_r(0x33, 5, 4, 5, 6, 0),
        t_enc_i(0x13, 6, 0, 0, 5),
        t_enc_r(0x33, 8, 0, 5, 0, 0),
    };
    check_directed(m, "rot64", rot64, sizeof(rot64)/4);
    /* Shift + ALU barrel-shifter fusions (all ops/directions). */
    const uint32_t shiftalu[] = {
        t_enc_i(0x1b, 5, 0, 0, -77),
        t_enc_shift(false, 6, 1, 5, 5, false),
        t_enc_r(0x33, 5, 0, 5, 6, 0),           /* add with temp dead */
        t_enc_i(0x13, 6, 0, 0, 9),
        t_enc_shift(false, 7, 5, 5, 3, false),
        t_enc_r(0x33, 8, 4, 7, 5, 0),           /* xor with other dest */
        t_enc_i(0x13, 7, 0, 0, 1),
        t_enc_shift(false, 9, 5, 5, 9, true),
        t_enc_r(0x33, 5, 7, 9, 5, 0),           /* and in-place */
        t_enc_i(0x13, 9, 0, 0, 1),
        t_enc_shift(true, 10, 1, 5, 4, false),
        t_enc_r(0x3b, 11, 0, 8, 10, 0x20),      /* subw temp as rs2 */
        t_enc_i(0x1b, 10, 0, 0, 1),
        t_enc_shift(true, 12, 1, 5, 4, false),
        t_enc_r(0x3b, 13, 0, 12, 8, 0x20),      /* subw temp as rs1: must not fuse */
        t_enc_i(0x1b, 12, 0, 0, 1),
        t_enc_r(0x33, 14, 0, 11, 13, 0),
    };
    check_directed(m, "shiftalu", shiftalu, sizeof(shiftalu)/4);
    /* Immediate shifts at boundary 0/31/32/63 for both widths. */
    const uint32_t shifts[] = {
        t_enc_i(0x13, 5, 0, 0, -559038737),
        t_enc_shift(false, 6, 1, 5, 0, false),
        t_enc_shift(false, 7, 5, 5, 0, false),
        t_enc_shift(false, 8, 5, 5, 0, true),
        t_enc_shift(false, 9, 1, 5, 32, false),
        t_enc_shift(false, 10, 5, 5, 32, false),
        t_enc_shift(false, 11, 5, 5, 32, true),
        t_enc_shift(false, 12, 1, 5, 63, false),
        t_enc_shift(false, 13, 5, 5, 63, false),
        t_enc_shift(false, 14, 5, 5, 63, true),
        t_enc_shift(true, 15, 1, 5, 0, false),
        t_enc_shift(true, 16, 5, 5, 0, false),
        t_enc_shift(true, 17, 5, 5, 0, true),
        t_enc_shift(true, 18, 1, 5, 17, false),
        t_enc_shift(true, 19, 5, 5, 17, false),
        t_enc_shift(true, 20, 5, 5, 17, true),
        t_enc_shift(true, 21, 1, 5, 31, false),
        t_enc_shift(true, 22, 5, 5, 31, false),
        t_enc_shift(true, 23, 5, 5, 31, true),
        t_enc_r(0x33, 24, 0, 15, 23, 0),
    };
    check_directed(m, "shifts", shifts, sizeof(shifts)/4);
    /* Word sequence split across TBs (live-out must stay canonical). */
    const uint32_t split[] = {
        t_enc_i(0x1b, 5, 0, 0, -2),
        t_enc_i(0x1b, 6, 0, 5, 1),              /* addiw x6,x5,1 */
        t_enc_r(0x3b, 7, 0, 6, 0, 0),
        t_enc_i(0x13, 8, 0, 0, 0),
        t_enc_i(0x13, 9, 0, 0, 0),
        t_enc_i(0x13, 10, 0, 0, 0),
        t_enc_i(0x13, 11, 0, 0, 0),
        t_enc_r(0x33, 12, 0, 6, 7, 0),          /* full-64 consumer after NOP gap */
        t_enc_shift(true, 13, 5, 12, 31, false),
        t_enc_shift(true, 12, 1, 12, 1, false),
        t_enc_r(0x3b, 12, 0, 12, 13, 0),
        t_enc_r(0x33, 14, 0, 12, 13, 0),
    };
    check_directed(m, "split", split, sizeof(split)/4);
    /* Logical immediates: encodable bitmasks, MVN, fallback constants. */
    const uint32_t logimm[] = {
        t_enc_i(0x13, 5, 0, 0, -559038737),
        t_enc_i(0x13, 6, 7, 5, 0),
        t_enc_i(0x13, 7, 7, 5, 0xff),
        t_enc_i(0x13, 8, 7, 5, -3),
        t_enc_i(0x13, 9, 7, 5, 0x7ff),
        t_enc_i(0x13, 10, 6, 5, 0xff),
        t_enc_i(0x13, 11, 6, 5, 1),
        t_enc_i(0x13, 12, 6, 5, -2048),
        t_enc_i(0x13, 13, 4, 5, 0xff),
        t_enc_i(0x13, 14, 4, 5, -1),
        t_enc_i(0x13, 15, 4, 5, 0x555),
        t_enc_i(0x13, 5, 4, 5, -1),
        t_enc_i(0x13, 16, 7, 5, 0x555),
        t_enc_r(0x33, 17, 0, 7, 8, 0),
    };
    check_directed(m, "logimm", logimm, sizeof(logimm)/4);
    /* AUIPC + JALR direct call/return idiom and chained loops. */
    const uint32_t auipc_jalr[] = {
        enc_u(0x17, 5, 0),
        enc_i(0x67, 1, 0, 5, 16),
        enc_i(0x13, 12, 0, 12, 1),
        enc_b(0x63, 0, 0, 0, (uint32_t)-8),
        enc_i(0x13, 1, 0, 1, 100),
        enc_b(0x63, 0, 0, 0, (uint32_t)-12),
    };
    check_control_program(m, "auipc_jalr", auipc_jalr, sizeof(auipc_jalr)/4, 101);
    /* Non-adjacent AUIPC+ADDI+JALR exercises the per-site inline cache. */
    const uint32_t ic_jalr[] = {
        enc_u(0x17, 5, 0),
        enc_i(0x13, 5, 0, 5, 20),
        enc_i(0x67, 1, 0, 5, 0),
        enc_i(0x13, 12, 0, 12, 1),
        enc_b(0x63, 0, 0, 0, (uint32_t)-8),
        enc_i(0x13, 1, 0, 1, 100),
        enc_b(0x63, 0, 0, 0, (uint32_t)-12),
    };
    check_control_program(m, "ic_jalr", ic_jalr, sizeof(ic_jalr)/4, 101);
    /* Cold TLB miss/refill store+load path (including SMP branch variant). */
    const uint32_t mem_cold[] = {
        enc_u(0x17, 20, 0),
        enc_i(0x13, 20, 0, 20, 0x100),
        enc_i(0x13, 5, 0, 0, 0x5a5),
        enc_s(0x23, 2, 20, 5, 0),
        enc_i(0x03, 6, 2, 20, 0),
        enc_r(0x33, 7, 0, 6, 5, 0),
        enc_b(0x63, 0, 0, 0, 0),
    };
    check_control_program(m, "mem_cold", mem_cold, sizeof(mem_cold)/4, 101);
}

static void setup_sv39_superpage(rv64_cpu_t *ctx) {
    /* Map VA 0x40000000..0x401fffff (2 MiB leaf at level 1) linearly to
     * PA 0x80000000..0x801fffff; code lives at VA 0x40000000. */
    const uint64_t root_pa = 0x80200000ULL;
    const uint64_t l1_pa = 0x80201000ULL;
    const uint64_t leaf_pa = 0x80000000ULL;
    uint64_t pte_leaf = ((leaf_pa >> 12) << 10) | 0xcfULL; /* V R W X A D */
    uint64_t pte_ptr = ((l1_pa >> 12) << 10) | 0x1ULL;    /* V */
    ram_write_u64_off(ctx, (root_pa - ctx->machine->ram_base) + 1ULL * 8ULL, pte_ptr);
    ram_write_u64_off(ctx, (l1_pa - ctx->machine->ram_base) + 0ULL * 8ULL, pte_leaf);
    ctx->satp = (8ULL << 60) | (root_pa >> 12);
    ctx->privilege = RV_PRIV_S;
    ctx->pc = 0x40000000ULL;
}

static void check_superpage_refill(uint32_t num_harts) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t size = 4ULL << 20;
    rv64_machine_t *rm = create_machine(base, size, 1U);
    rv64_machine_t *jm = create_machine(base, size, num_harts);
    assert(rm && jm);
    rv64_cpu_t *ref = rm->harts[0];
    rv64_cpu_t *jit = jm->harts[num_harts - 1U];
    /* Write/read 4 KiB pages inside one 2 MiB superpage, crossing two
     * independent 64 KiB host slots. The later pages must use the
     * superpage cold-refill cache rather than falling back for each page. */
    const uint32_t prog[] = {
        enc_u(0x37, 5, 0x40001000U),            /* slot 0, page +0x1000 */
        enc_i(0x13, 6, 0, 0, 0x111),
        enc_s(0x23, 2, 5, 6, 0),                /* sw x6,0(x5) */
        enc_u(0x37, 5, 0x40002000U),            /* slot 0, page +0x2000 */
        enc_i(0x13, 6, 0, 0, 0x222),
        enc_s(0x23, 2, 5, 6, 0),                /* sw fast write refill */
        enc_i(0x03, 7, 2, 5, 0),                /* lw x7 (first read fill) */
        enc_u(0x37, 5, 0x40010000U),            /* slot 1, page +0x10000 */
        enc_i(0x13, 6, 0, 0, 0x333),
        enc_s(0x23, 2, 5, 6, 0),                /* sw allocate slot 1 */
        enc_u(0x37, 5, 0x40011000U),            /* slot 1, page +0x11000 */
        enc_i(0x13, 6, 0, 0, 0x444),
        enc_s(0x23, 2, 5, 6, 0),                /* sw fast write refill */
        enc_i(0x03, 8, 2, 5, 0),                /* lw x8 fast read refill */
        enc_u(0x37, 5, 0x40012000U),            /* slot 1, page +0x12000 (zero) */
        enc_i(0x03, 9, 2, 5, 0),                /* lw x9 fast read refill */
        enc_i(0x6f, 0, 0, 0, 0),                /* jal x0,0 */
    };
    const unsigned n = sizeof(prog) / sizeof(prog[0]);
    for (unsigned i = 0; i < n; ++i) {
        ram_write_u32_off(ref, i * 4, prog[i]);
        ram_write_u32_off(jit, i * 4, prog[i]);
    }
    setup_sv39_superpage(ref);
    setup_sv39_superpage(jit);
    for (unsigned g = 1; g < 32; ++g) ref->regs[g] = jit->regs[g] = 0;
    for (unsigned i = 0; i + 1 < n; ++i) {
        ref->pc = 0x40000000ULL + (uint64_t)i * 4ULL;
        uint64_t npc = 0, tc = 0, tv = 0;
        int rc = execute_insn32(ref, prog[i], 4, &npc, &tc, &tv);
        if (rc != STEP_OK) {
            fprintf(stderr, "superpage ref harts=%u i=%u insn=%08x rc=%d tc=%" PRIx64 " tv=%" PRIx64 " pc=%" PRIx64 "\n",
                    num_harts, i, prog[i], rc, tc, tv, ref->pc);
            exit(1);
        }
    }
    rv64_clint_live_t clint = {.jit_budget_base = 256};
    int64_t left = rv64_jit_run(jit, 256, &clint);
    if (left || memcmp(ref->regs, jit->regs, sizeof(ref->regs))) {
        fprintf(stderr, "superpage prefill harts=%u FAIL left=%" PRId64 "\n", num_harts, left);
        for (unsigned g = 0; g < 32; ++g)
            if (ref->regs[g] != jit->regs[g])
                fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, ref->regs[g], jit->regs[g]);
        exit(1);
    }
    if (jit->regs[7] != 0x222 || jit->regs[8] != 0x444 || jit->regs[9] != 0) {
        fprintf(stderr, "superpage prefill harts=%u bad values x7=%#" PRIx64
                        " x8=%#" PRIx64 " x9=%#" PRIx64 "\n",
                num_harts, jit->regs[7], jit->regs[8], jit->regs[9]);
        exit(1);
    }
    /* The S-mode level-1 fill must have prefilled all 16 4 KiB entries of
     * the active 64 KiB host slots, including pages the guest never touched. */
    uint32_t idx0 = (uint32_t)((0x40003000ULL >> 12) & RV_SOFTMMU_MASK);
    uint32_t idx1 = (uint32_t)((0x40013000ULL >> 12) & RV_SOFTMMU_MASK);
    if ((num_harts == 1U &&
         (jit->softmmu_w[1][idx0].tag != 0x40003000ULL ||
          jit->softmmu_w[1][idx1].tag != 0x40013000ULL)) ||
        jit->softmmu_r[1][idx0].tag != 0x40003000ULL ||
        jit->softmmu_r[1][idx1].tag != 0x40013000ULL) {
        fprintf(stderr, "superpage prefill harts=%u table not prefilled w=%" PRIx64
                        " r=%" PRIx64 "\n", num_harts,
                jit->softmmu_w[1][idx0].tag, jit->softmmu_r[1][idx0].tag);
        exit(1);
    }
    uint32_t v2000 = ram_read_u32_off(jit, 0x2000 >> 0);
    uint32_t v10000 = ram_read_u32_off(jit, 0x10000);
    uint32_t v11000 = ram_read_u32_off(jit, 0x11000);
    if (v2000 != 0x222 || v10000 != 0x333 || v11000 != 0x444) {
        fprintf(stderr, "superpage prefill harts=%u bad RAM %x %x %x\n",
                num_harts, v2000, v10000, v11000);
        exit(1);
    }
    destroy_machine(jm);
    destroy_machine(rm);
}

static void check_mem_widths(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t size = 1ULL << 20;
    rv64_machine_t *rm = create_machine(base, size, 1U);
    rv64_machine_t *jm = create_machine(base, size, 1U);
    assert(rm && jm);
    rv64_cpu_t *ref = rm->harts[0];
    rv64_cpu_t *jit = jm->harts[0];
    const uint32_t prog[] = {
        enc_u(0x17, 5, 0),                      /* auipc x5,0 */
        enc_i(0x13, 5, 0, 5, 0x100),            /* data = base + 0x100 */
        enc_i(0x13, 6, 0, 0, 0x80),
        enc_s(0x23, 0, 5, 6, 0),                /* sb 0x80 */
        enc_i(0x03, 7, 0, 5, 0),                /* lb */
        enc_i(0x03, 8, 4, 5, 0),                /* lbu */
        enc_u(0x37, 6, 0x8000U),                /* lui x6,0x8 */
        enc_s(0x23, 1, 5, 6, 8),                /* sh */
        enc_i(0x03, 9, 1, 5, 8),                /* lh */
        enc_i(0x03, 10, 5, 5, 8),               /* lhu */
        enc_u(0x37, 6, 0x80000000U),            /* lui x6,0x80000 */
        enc_s(0x23, 2, 5, 6, 16),               /* sw */
        enc_i(0x03, 11, 2, 5, 16),              /* lw */
        enc_i(0x03, 12, 6, 5, 16),              /* lwu */
        enc_i(0x13, 6, 0, 0, -1),
        enc_s(0x23, 3, 5, 6, 24),               /* sd -1 */
        enc_i(0x03, 13, 3, 5, 24),              /* ld */
        enc_i(0x6f, 0, 0, 0, 0),                /* jal x0,0 */
    };
    const unsigned n = sizeof(prog) / sizeof(prog[0]);
    for (unsigned i = 0; i < n; ++i) {
        ram_write_u32_off(ref, i * 4, prog[i]);
        ram_write_u32_off(jit, i * 4, prog[i]);
    }
    for (unsigned g = 1; g < 32; ++g) ref->regs[g] = jit->regs[g] = 0;
    for (unsigned i = 0; i + 1 < n; ++i) {
        ref->pc = base + (uint64_t)i * 4ULL;
        uint64_t npc = 0, tc = 0, tv = 0;
        int rc = execute_insn32(ref, prog[i], 4, &npc, &tc, &tv);
        assert(rc == STEP_OK);
    }
    rv64_clint_live_t clint = {.jit_budget_base = 256};
    int64_t left = rv64_jit_run(jit, 256, &clint);
    if (left || memcmp(ref->regs, jit->regs, sizeof(ref->regs)) ||
        jit->regs[7] != (uint64_t)-128LL || jit->regs[8] != 0x80ULL ||
        jit->regs[9] != (uint64_t)-32768LL || jit->regs[10] != 0x8000ULL ||
        jit->regs[11] != 0xffffffff80000000ULL || jit->regs[12] != 0x80000000ULL ||
        jit->regs[13] != UINT64_MAX) {
        fprintf(stderr, "mem_widths FAIL left=%" PRId64 "\n", left);
        for (unsigned g = 0; g < 32; ++g)
            if (ref->regs[g] != jit->regs[g])
                fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, ref->regs[g], jit->regs[g]);
        exit(1);
    }
    destroy_machine(jm);
    destroy_machine(rm);
}

int main(void) {
    const uint64_t base = 0x80000000;
    rv64_machine_t *m = create_machine(base, 1u << 20, 2);
    assert(m);
    rv64_cpu_t *ref = m->harts[0], *jit = m->harts[1];
    assert(rv64_jit_is_active(jit));
    for (unsigned trial = 0; trial < 2048; ++trial) {
        uint32_t program[96];
        for (unsigned g = 0; g < 32; ++g) {
            if (g) ref->regs[g] = jit->regs[g] = random64();
            uint64_t bits = random64();
            if (g & 1) bits |= UINT64_C(0xffffffff00000000);
            ref->fregs[g] = jit->fregs[g] = bits;
        }
        ref->pc = jit->pc = base;
        ref->fcsr = jit->fcsr = 0;
        for (unsigned i = 0; i < 96; ++i) {
            program[i] = instruction();
            ram_write_u32_off(jit, i * 4, program[i]);
        }
        /* Reuse the same physical address to exercise invalidation and SS cache. */
        for (unsigned pc = 0; pc < 96;) {
            unsigned budget = 1 + random64() % 96;
            if (budget > 96-pc) budget = 96-pc;
            for (unsigned j = 0; j < budget; ++j) {
                uint64_t npc, tc, tv;
                int rc = execute_insn32(ref, program[pc+j], 4, &npc, &tc, &tv);
                assert(rc == STEP_OK);
                ref->pc = npc;
            }
            rv64_clint_live_t clint = {.jit_budget_base=budget};
            int64_t left = rv64_jit_run(jit, budget, &clint);
            if (left || jit->pc != ref->pc || ref->fcsr != jit->fcsr || ref->mstatus != jit->mstatus ||
                memcmp(ref->regs, jit->regs, sizeof(ref->regs)) ||
                memcmp(ref->fregs, jit->fregs, sizeof(ref->fregs))) {
                fprintf(stderr, "trial %u, instruction %u, budget %u, PC %#" PRIx64 "\n",
                        trial, pc, budget, jit->pc);
                for (unsigned g = 0; g < 32; ++g) {
                    if (ref->regs[g] != jit->regs[g] || ref->fregs[g] != jit->fregs[g])
                        fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 " f%u=%#" PRIx64 "/%#" PRIx64 "\n",
                                g, ref->regs[g], jit->regs[g], g, ref->fregs[g], jit->fregs[g]);
                }
                return 1;
            }
            pc += budget;
        }
    }
    assert(jit->jit_exec_steps == 2048u * 96 && !jit->jit_fallback_steps);
    printf("JIT differential parity OK (%" PRIu64 " instructions)\n", jit->jit_exec_steps);
    directed_tests(m);
    check_atomic_reservation();
    check_mem_widths();
    check_superpage_refill(1U);
    check_superpage_refill(2U);
    printf("JIT directed fusion/SXTW/mem-widths + superpage prefill OK\n");
    destroy_machine(m);
    return 0;
}

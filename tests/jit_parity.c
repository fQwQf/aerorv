/* Deterministic differential test. Include the C execution core to use its
 * private machine constructor and instruction oracle without a JVM. */
#include "../src/aerovm_core.c"
#include <stdio.h>
#include <inttypes.h>
#include <assert.h>
#include <pthread.h>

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
static void check_directed(aerovm_vm_core_t *m, const char *name, const uint32_t *body, unsigned n) {
    aerovm_cpu_t *ref = m->harts[0], *jit = m->harts[1];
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
        for (unsigned i = 0; i < 1024; ++i)
            ram_write_u32_off(jit, i * 4, i < 96 ? prog[i] : 0x00000013u);
        unsigned pc = 0, bi = trial % (sizeof(budgets)/sizeof(budgets[0]));
        while (pc < 96) {
            unsigned budget = budgets[bi++ % (sizeof(budgets)/sizeof(budgets[0]))];
            if (budget > 96 - pc) budget = 96 - pc;
            for (unsigned j = 0; j < budget; ++j) {
                uint64_t off = (ref->pc - m->ram_base) / 4ULL;
                uint32_t word = off < 96U ? prog[off] : 0x00000013u;
                uint64_t npc, tc, tv;
                int rc = execute_insn32(ref, word, 4, &npc, &tc, &tv);
                if (rc != STEP_OK) {
                    fprintf(stderr, "directed %s bad insn pc=%u j=%u word=%08x rc=%d\n",
                            name, pc, j, word, rc);
                    abort();
                }
                ref->pc = npc;
            }
            rv64_clint_live_t clint = {.jit_budget_base = budget};
            int64_t left = rv64_jit_run(jit, budget, &clint);
            if (left || jit->pc != ref->pc || ref->fcsr != jit->fcsr || ref->mstatus != jit->mstatus ||
                memcmp(ref->regs, jit->regs, sizeof(ref->regs)) ||
                memcmp(ref->fregs, jit->fregs, sizeof(ref->fregs))) {
                fprintf(stderr, "directed %s trial %u pc %u budget %u left %" PRId64 " refpc %#" PRIx64 " jitpc %#" PRIx64 " fcsr %x/%x mstatus %#" PRIx64 "/%#" PRIx64 "\n",
                        name, trial, pc, budget, left, ref->pc, jit->pc,
                        ref->fcsr, jit->fcsr, ref->mstatus, jit->mstatus);
                for (unsigned g = 0; g < 32; ++g)
                    if (ref->regs[g] != jit->regs[g])
                        fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, ref->regs[g], jit->regs[g]);
                exit(1);
            }
            pc += budget;
        }
    }
}
static void check_control_program(aerovm_vm_core_t *m, const char *name,
                                  const uint32_t *prog, unsigned n, unsigned steps) {
    aerovm_cpu_t *ref = m->harts[0], *jit = m->harts[1];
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
    aerovm_vm_core_t *rm = create_machine(base, size, 1U);
    aerovm_vm_core_t *jm = create_machine(base, size, 2U);
    assert(rm && jm);
    aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[1];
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
static uint32_t t_enc_csr(uint32_t f3, uint32_t rd, uint32_t csr, uint32_t rs1) {
    return (csr << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | 0x73u;
}

/* Differential test for inline CSR read/modify/write forms: SSTATUS (including
 * exact WARL/SD recomputation), FFLAGS/FRM/FCSR, and SATP ASID preservation. */
static void check_csr_forms(void) {
    const uint64_t base = 0x80000000ULL, size = 1ULL << 20;
    aerovm_vm_core_t *m = create_machine(base, size, 2U);
    assert(m);
    aerovm_cpu_t *ref = m->harts[0], *jit = m->harts[1];
    (void)ref; (void)jit;
    uint32_t prog[64];
    unsigned n = 0;
    /* SSTATUS read/write/set/clear/immediate forms with varied source regs. */
    prog[n++] = t_enc_csr(1, 5, RV_CSR_SSTATUS, 6);
    prog[n++] = t_enc_csr(1, 0, RV_CSR_SSTATUS, 7);
    prog[n++] = t_enc_csr(2, 8, RV_CSR_SSTATUS, 9);
    prog[n++] = t_enc_csr(3, 10, RV_CSR_SSTATUS, 11);
    prog[n++] = t_enc_csr(5, 12, RV_CSR_SSTATUS, 0x1f);
    prog[n++] = t_enc_csr(6, 13, RV_CSR_SSTATUS, 0x02);
    prog[n++] = t_enc_csr(7, 14, RV_CSR_SSTATUS, 0x02);
    prog[n++] = t_enc_csr(7, 15, RV_CSR_SSTATUS, 0x1f);
    prog[n++] = t_enc_csr(2, 16, RV_CSR_SSTATUS, 0);
    prog[n++] = t_enc_csr(2, 0, RV_CSR_SSTATUS, 20); /* restore FS=DIRTY */
    /* FP CSRs: FFLAGS / FRM / FCSR all operation forms. */
    prog[n++] = t_enc_csr(1, 5, RV_CSR_FFLAGS, 6);
    prog[n++] = t_enc_csr(2, 7, RV_CSR_FFLAGS, 8);
    prog[n++] = t_enc_csr(3, 9, RV_CSR_FFLAGS, 10);
    prog[n++] = t_enc_csr(5, 11, RV_CSR_FFLAGS, 7);
    prog[n++] = t_enc_csr(6, 12, RV_CSR_FFLAGS, 0x1a);
    prog[n++] = t_enc_csr(7, 13, RV_CSR_FFLAGS, 0x05);
    prog[n++] = t_enc_csr(2, 14, RV_CSR_FFLAGS, 0);
    prog[n++] = t_enc_csr(1, 5, RV_CSR_FRM, 6);
    prog[n++] = t_enc_csr(2, 7, RV_CSR_FRM, 8);
    prog[n++] = t_enc_csr(3, 9, RV_CSR_FRM, 10);
    prog[n++] = t_enc_csr(7, 11, RV_CSR_FRM, 5);
    prog[n++] = t_enc_csr(1, 5, RV_CSR_FCSR, 6);
    prog[n++] = t_enc_csr(2, 7, RV_CSR_FCSR, 8);
    prog[n++] = t_enc_csr(3, 9, RV_CSR_FCSR, 10);
    prog[n++] = t_enc_csr(5, 11, RV_CSR_FCSR, 0x1f);
    prog[n++] = t_enc_csr(2, 12, RV_CSR_FCSR, 0);
    /* SATP writes in M-mode (no translation active) check ASID preservation. */
    prog[n++] = t_enc_csr(1, 5, RV_CSR_SATP, 6);
    prog[n++] = t_enc_csr(2, 7, RV_CSR_SATP, 8);
    prog[n++] = t_enc_csr(3, 9, RV_CSR_SATP, 10);
    prog[n++] = t_enc_csr(5, 11, RV_CSR_SATP, 0x0a);
    prog[n++] = t_enc_csr(2, 12, RV_CSR_SATP, 0);
    assert(n <= 64U);
    const unsigned budgets[] = {1, 2, 3, 5, 7, 11, 97};
    for (unsigned trial = 0; trial < 48; ++trial) {
        for (unsigned g = 1; g < 32; ++g)
            ref->regs[g] = jit->regs[g] = random64();
        ref->regs[20] = jit->regs[20] = 3ULL << RV_MSTATUS_FS_SHIFT;
        ref->pc = jit->pc = base;
        ref->privilege = jit->privilege = RV_PRIV_M;
        uint64_t ms = RV_DEFAULT_MSTATUS |
            (random64() & (RV_MSTATUS_WRITE_MASK | RV_MSTATUS_SD));
        /* Keep FP enabled (FS != OFF) so FP CSR tests execute without trapping. */
        ms = (ms & ~RV_MSTATUS_FS_MASK) |
             (((random64() % 3U) + 1U) << RV_MSTATUS_FS_SHIFT);
        ref->mstatus = jit->mstatus = ms;
        ref->fcsr = jit->fcsr = (uint32_t)(random64() & 0xFFU);
        ref->satp = jit->satp = 0ULL;
        for (unsigned i = 0; i < n; ++i)
            ram_write_u32_off(jit, (uint64_t)i * 4ULL, prog[i]);
        unsigned pc = 0, bi = trial % (sizeof(budgets) / sizeof(budgets[0]));
        while (pc < n) {
            unsigned budget = budgets[bi++ % (sizeof(budgets) / sizeof(budgets[0]))];
            if (budget > n - pc) budget = n - pc;
            for (unsigned j = 0; j < budget; ++j) {
                uint64_t npc = 0, tc = 0, tv = 0;
                int rc = execute_insn32(ref, prog[pc + j], 4, &npc, &tc, &tv);
                if (rc != STEP_OK) {
                    fprintf(stderr, "csr_forms ref bad insn pc=%u rc=%d\\n", pc + j, rc);
                    abort();
                }
                ref->pc = npc;
            }
            rv64_clint_live_t clint = { .jit_budget_base = (int64_t)budget };
            int64_t left = rv64_jit_run(jit, (int64_t)budget, &clint);
            if (left || jit->pc != ref->pc || jit->fcsr != ref->fcsr ||
                jit->mstatus != ref->mstatus || jit->satp != ref->satp ||
                memcmp(ref->regs, jit->regs, sizeof(ref->regs))) {
                fprintf(stderr, "csr_forms FAIL trial=%u pc=%u budget=%u left=%" PRId64 "\\n",
                        trial, pc, budget, left);
                fprintf(stderr, "  pc %#" PRIx64 "/%#" PRIx64 " mstatus %#" PRIx64 "/%#" PRIx64
                                " fcsr %x/%x satp %#" PRIx64 "/%#" PRIx64 "\\n",
                        ref->pc, jit->pc, ref->mstatus, jit->mstatus, ref->fcsr, jit->fcsr,
                        ref->satp, jit->satp);
                for (unsigned g = 0; g < 32; ++g)
                    if (ref->regs[g] != jit->regs[g])
                        fprintf(stderr, "  x%u=%#" PRIx64 "/%#" PRIx64 "\\n",
                                g, ref->regs[g], jit->regs[g]);
                exit(1);
            }
            pc += budget;
        }
    }
    destroy_machine(m);
}

/* Cross-hart LR/SC: an ordinary fast-path store from another hart must make
 * the holder's SC fail via the host atomic CAS even though the holder's local
 * reservation flag was not cleared by the writer. */
static void check_cross_hart_reservation(void) {
    const uint64_t base = 0x80000000ULL, size = 1ULL << 20;
    aerovm_vm_core_t *m = create_machine(base, size, 2U);
    assert(m != NULL);
    aerovm_cpu_t *h0 = m->harts[0], *h1 = m->harts[1];
    const uint32_t lr = enc_a(0x02, 2, 5, 6, 0, 0);      /* lr.w x5,(x6) */
    const uint32_t sc = enc_a(0x03, 2, 7, 6, 8, 0);      /* sc.w x7,x8,(x6) */
    const uint32_t sw = enc_s(0x23, 2, 6, 9, 0);         /* sw x9,0(x6) */
    ram_write_u32_off(h0, 0x0000, lr);
    ram_write_u32_off(h0, 0x0004, sc);
    ram_write_u32_off(h0, 0x0100, sw);
    ram_write_u32_off(h0, 0x2000, 0x11111111u);
    h0->privilege = h1->privilege = RV_PRIV_M;
    h0->mstatus = h1->mstatus = RV_DEFAULT_MSTATUS;
    h0->satp = h1->satp = 0ULL;
    h0->regs[6] = base + 0x2000ULL;
    h1->regs[6] = base + 0x2000ULL;
    h0->regs[8] = 0x22222222ULL;
    h1->regs[9] = 0x11111111ULL; /* same-value ABA store must still break reservation */
    h0->pc = base;
    h1->pc = base + 0x100ULL;
    rv64_clint_live_t c0 = { .jit_budget_base = 1 };
    int64_t l0 = rv64_jit_run(h0, 1, &c0);
    assert(l0 == 0 && h0->pc == base + 4ULL && h0->res_valid == 1);
    assert(h0->regs[5] == 0x11111111ULL && h0->lr_res_val == 0x11111111ULL);
    rv64_clint_live_t c1 = { .jit_budget_base = 1 };
    int64_t l1 = rv64_jit_run(h1, 1, &c1);
    assert(l1 == 0 && h1->pc == base + 0x104ULL);
    assert(ram_read_u32_off(h0, 0x2000) == 0x11111111u);
    /* Cross-hart store (even same value) must have broken h0's reservation. */
    assert(h0->res_valid == 0);
    rv64_clint_live_t c2 = { .jit_budget_base = 1 };
    int64_t l2 = rv64_jit_run(h0, 1, &c2);
    assert(l2 == 0 && h0->pc == base + 8ULL);
    assert(h0->regs[7] == 1ULL && h0->res_valid == 0);
    assert(ram_read_u32_off(h0, 0x2000) == 0x11111111u);
    destroy_machine(m);
}

/* Dynamic call/return driven by a function pointer loaded from guest RAM:
 * exercises inline RET L1 lookup, the per-site call-like JALR IC (hit, target
 * change miss/fill), and return-site chaining on both JIT backends. */
static int run_dynamic_call_trial(unsigned chunk) {
    const uint64_t base = 0x80000000ULL;
    const uint32_t funA = 0x80U, funB = 0x90U;
    aerovm_vm_core_t *rm = create_machine(base, 1ULL << 20, 1U);
    aerovm_vm_core_t *jm = create_machine(base, 1ULL << 20, 1U);
    if (rm == NULL || jm == NULL) return 1;
    aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];
    uint32_t prog[0x40 / 4];
    memset(prog, 0, sizeof(prog));
    prog[0x00 / 4] = enc_u(0x17, 20, 0);                  /* auipc x20,0 */
    prog[0x04 / 4] = enc_i(0x13, 20, 0, 20, 0x100);       /* addi x20,x20,0x100 */
    prog[0x08 / 4] = enc_i(0x13, 12, 0, 0, 0);            /* x12 = 0 */
    prog[0x0c / 4] = enc_i(0x13, 13, 0, 0, 50);           /* x13 = 50 */
    prog[0x10 / 4] = enc_i(0x03, 5, 3, 20, 0);            /* ld x5,0(x20) */
    prog[0x14 / 4] = enc_i(0x67, 1, 0, 5, 0);             /* jalr x1,0(x5) */
    prog[0x18 / 4] = enc_i(0x13, 13, 0, 13, -1);          /* x13-- */
    prog[0x1c / 4] = enc_b(0x63, 1, 13, 0, -12);          /* bne x13,x0,0x10 */
    prog[0x20 / 4] = enc_i(0x03, 6, 3, 20, 8);            /* ld x6,8(x20) */
    prog[0x24 / 4] = enc_s(0x23, 3, 20, 6, 0);            /* sd x6,0(x20) */
    prog[0x28 / 4] = enc_i(0x13, 13, 0, 0, 50);           /* x13 = 50 */
    prog[0x2c / 4] = enc_i(0x03, 5, 3, 20, 0);            /* ld x5,0(x20) */
    prog[0x30 / 4] = enc_i(0x67, 1, 0, 5, 0);             /* jalr x1,0(x5) */
    prog[0x34 / 4] = enc_i(0x13, 13, 0, 13, -1);          /* x13-- */
    prog[0x38 / 4] = enc_b(0x63, 1, 13, 0, -12);          /* bne x13,x0,0x2c */
    for (unsigned i = 0; i < sizeof(prog) / 4; ++i) {
        ram_write_u32_off(ref, i * 4U, prog[i]);
        ram_write_u32_off(jit, i * 4U, prog[i]);
    }
    const uint32_t fnA[2] = { enc_i(0x13, 12, 0, 12, 1), enc_i(0x67, 0, 0, 1, 0) };
    const uint32_t fnB[2] = { enc_i(0x13, 12, 0, 12, 3), enc_i(0x67, 0, 0, 1, 0) };
    for (unsigned i = 0; i < 2; ++i) {
        ram_write_u32_off(ref, funA + i * 4U, fnA[i]);
        ram_write_u32_off(jit, funA + i * 4U, fnA[i]);
        ram_write_u32_off(ref, funB + i * 4U, fnB[i]);
        ram_write_u32_off(jit, funB + i * 4U, fnB[i]);
    }
    ram_write_u64_off(ref, 0x100U, base + funA);
    ram_write_u64_off(jit, 0x100U, base + funA);
    ram_write_u64_off(ref, 0x108U, base + funB);
    ram_write_u64_off(jit, 0x108U, base + funB);
    for (unsigned g = 1; g < 32; ++g) {
        ref->regs[g] = jit->regs[g] = 0;
    }
    ref->pc = jit->pc = base;
    ref->mstatus = jit->mstatus = RV_DEFAULT_MSTATUS;
    ref->privilege = jit->privilege = RV_PRIV_M;
    /* 4 setup + 50*6 + 3 setup + 50*6 = 607 retired instructions. */
    const unsigned total = 607;
    for (unsigned i = 0; i < total; ++i) {
        uint32_t insn = ram_read_u32_off(ref, (uint32_t)(ref->pc - base));
        uint64_t npc = 0, tc = 0, tv = 0;
        if (execute_insn32(ref, insn, 4, &npc, &tc, &tv) != STEP_OK) {
            fprintf(stderr, "dynamic_call_ret ref failed at step %u pc=%#" PRIx64 "\n", i, ref->pc);
            destroy_machine(rm); destroy_machine(jm);
            return 1;
        }
        ref->pc = npc;
    }
    unsigned done = 0;
    while (done < total) {
        int64_t budget = (int64_t)(chunk == 0U ? (total - done) : chunk);
        if (budget > (int64_t)(total - done)) budget = (int64_t)(total - done);
        rv64_clint_live_t clint = { .jit_budget_base = budget };
        int64_t left = rv64_jit_run(jit, budget, &clint);
        if (left != 0) {
            fprintf(stderr, "dynamic_call_ret jit budget left=%" PRId64 " chunk=%u done=%u pc=%#" PRIx64 "\n",
                    left, chunk, done, jit->pc);
            destroy_machine(rm); destroy_machine(jm);
            return 1;
        }
        done += (unsigned)budget;
    }
    if (jit->pc != ref->pc || memcmp(ref->regs, jit->regs, sizeof(ref->regs)) != 0 ||
        jit->regs[12] != 200ULL) {
        fprintf(stderr, "dynamic_call_ret FAIL chunk=%u pc=%#" PRIx64 "/%#" PRIx64 " x12=%" PRIu64 "/%" PRIu64 "\n",
                chunk, jit->pc, ref->pc, jit->regs[12], ref->regs[12]);
        for (unsigned g = 1; g < 32; ++g) {
            if (ref->regs[g] != jit->regs[g]) {
                fprintf(stderr, "  x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, jit->regs[g], ref->regs[g]);
            }
        }
        destroy_machine(rm); destroy_machine(jm);
        return 1;
    }
    destroy_machine(rm);
    destroy_machine(jm);
    return 0;
}

static void check_dynamic_call_ret(void) {
    static const unsigned chunks[] = { 0U, 1U, 3U, 7U, 64U };
    for (unsigned i = 0; i < sizeof(chunks) / sizeof(chunks[0]); ++i) {
        if (run_dynamic_call_trial(chunks[i]) != 0) {
            fprintf(stderr, "check_dynamic_call_ret failed (chunk=%u)\n", chunks[i]);
            exit(1);
        }
    }
}

#if RV_JIT_A64 || defined(__x86_64__) || defined(_M_X64)
static uint32_t enc_v(uint32_t f6, bool vm, uint32_t rd, uint32_t f3,
                      uint32_t rs1, uint32_t vs2) {
    return (f6 << 26) | ((vm ? 1U : 0U) << 25) | (vs2 << 20) | (rs1 << 15) |
           (f3 << 12) | (rd << 7) | 0x57U;
}
static uint32_t enc_vsetivli(uint32_t rd, uint32_t avl, uint32_t vtype) {
    return 0xC0000000U | ((vtype & 0x3FFU) << 20) | ((avl & 0x1FU) << 15) |
           (7U << 12) | (rd << 7) | 0x57U;
}
static void check_rvv_directed(aerovm_vm_core_t *m, const char *name,
                               const uint32_t *body, unsigned n) {
    aerovm_cpu_t *ref = m->harts[0], *jit = m->harts[1];
    uint32_t prog[64];
    for (unsigned i = 0; i < 64; ++i) prog[i] = i < n ? body[i] : 0x00000013u;
    static const unsigned budgets[] = {1, 2, 3, 4, 5, 7, 11};
    for (unsigned trial = 0; trial < 24; ++trial) {
        ref->regs[0] = jit->regs[0] = 0ULL;
        for (unsigned g = 0; g < 32; ++g) {
            if (g) ref->regs[g] = jit->regs[g] = random64();
            ref->fregs[g] = jit->fregs[g] = random64();
        }
        for (unsigned i = 0; i < (unsigned)(sizeof(ref->vregs)/sizeof(ref->vregs[0])); ++i)
            ref->vregs[i] = jit->vregs[i] = random64();
        ref->pc = jit->pc = 0x80000000ULL;
        ref->vtype = jit->vtype = 0ULL;
        ref->vl = jit->vl = 0ULL;
        ref->vstart = jit->vstart = 0ULL;
        ref->vcsr = jit->vcsr = (uint32_t)(random64() & 7U);
        ref->fcsr = jit->fcsr = 0U;
        ref->mstatus = jit->mstatus = RV_DEFAULT_MSTATUS | RV_MSTATUS_VS_INITIAL | RV_MSTATUS_FS_INITIAL;
        for (unsigned i = 0; i < 1024; ++i)
            ram_write_u32_off(jit, i * 4, i < 64 ? prog[i] : 0x00000013u);
        unsigned pc = 0;
        for (unsigned step = 0; step < 120 && pc < 64; ) {
            unsigned budget = budgets[(trial + step) % (sizeof(budgets)/sizeof(budgets[0]))];
            if (step + budget > 120) budget = 120 - step;
            if (budget > 64 - pc) budget = 64 - pc;
            if (budget == 0) break;
            for (unsigned j = 0; j < budget; ++j) {
                uint64_t off = (ref->pc - m->ram_base) / 4ULL;
                uint32_t word = off < 64U ? prog[off] : 0x00000013u;
                uint64_t npc = 0, tc = 0, tv = 0;
                int rc = execute_insn32(ref, word, 4, &npc, &tc, &tv);
                if (rc != STEP_OK) {
                    fprintf(stderr, "rvv directed %s bad insn pc=%u word=%08x rc=%d\n",
                            name, pc, word, rc);
                    exit(1);
                }
                ref->pc = npc;
            }
            rv64_clint_live_t clint = {.jit_budget_base = (int64_t)budget};
            int64_t left = rv64_jit_run(jit, (int64_t)budget, &clint);
            step += budget;
            pc += budget;
            if (left || jit->pc != ref->pc || ref->vtype != jit->vtype ||
                ref->vl != jit->vl || ref->vstart != jit->vstart ||
                ref->vcsr != jit->vcsr || ref->mstatus != jit->mstatus ||
                memcmp(ref->vregs, jit->vregs, sizeof(ref->vregs)) ||
                memcmp(ref->regs, jit->regs, sizeof(ref->regs))) {
                fprintf(stderr, "rvv directed %s trial %u pc %u budget %u left %" PRId64
                        " refpc=%#" PRIx64 " jitpc=%#" PRIx64 " vt=%#" PRIx64 "/%#" PRIx64
                        " vl=%" PRIu64 "/%" PRIu64 " vstart=%" PRIu64 "/%" PRIu64
                        " vcsr=%x/%x mstatus=%#" PRIx64 "/%#" PRIx64 "\n",
                        name, trial, pc, budget, left, ref->pc, jit->pc,
                        ref->vtype, jit->vtype, ref->vl, jit->vl,
                        ref->vstart, jit->vstart, ref->vcsr, jit->vcsr,
                        ref->mstatus, jit->mstatus);
                for (unsigned i = 0; i < (unsigned)(sizeof(ref->vregs)/sizeof(ref->vregs[0])); ++i)
                    if (ref->vregs[i] != jit->vregs[i])
                        fprintf(stderr, "vregw%u=%#" PRIx64 "/%#" PRIx64 "\n",
                                i, ref->vregs[i], jit->vregs[i]);
                for (unsigned g = 1; g < 32; ++g)
                    if (ref->regs[g] != jit->regs[g])
                        fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n",
                                g, ref->regs[g], jit->regs[g]);
                exit(1);
            }
        }
    }
}
static void rvv_directed_tests(aerovm_vm_core_t *m) {
    uint32_t mask8[] = {
        enc_vsetivli(0, 16, 0x00),                 /* e8, m1, vl=16 */
        enc_v(0x19, true, 4, 0, 8, 9),             /* vmsne.vv v4, v8, v9 */
        enc_v(0x10, true, 5, 2, 0x11, 4),          /* vfirst.m x5, v4 */
        enc_v(0x10, true, 6, 2, 0x10, 4),          /* vcpop.m x6, v4 */
        enc_v(0x18, true, 6, 3, 31, 8),            /* vmseq.vi v6, v8, -1 */
        enc_v(0x19, false, 7, 4, 10, 9),           /* vmsne.vx v7, v9, x10 (masked) */
        enc_v(0x19, true, 5, 3, 0, 8),             /* vmsne.vi v5, v8, 0 */
        enc_v(0x10, false, 15, 2, 0x11, 7),        /* vfirst.m x15, v7 (masked) */
        enc_v(0x10, false, 16, 2, 0x10, 5),        /* vcpop.m x16, v5 (masked) */
    };
    uint32_t m2[] = {
        enc_vsetivli(0, 32, 0x02),                 /* e8, m2, vl=32 */
        enc_v(0x19, true, 3, 0, 16, 8),            /* vmsne.vv v3, v16, v8 (group 2) */
        enc_v(0x10, true, 5, 2, 0x11, 3),          /* vfirst.m x5, v3 */
        enc_v(0x10, true, 6, 2, 0x10, 3),          /* vcpop.m x6, v3 */
        enc_vsetivli(0, 16, 0x09),                 /* e16, m2, vl=16 */
        enc_v(0x19, false, 4, 0, 10, 8),           /* vmsne.vv v4, v10, v8 (masked) */
        enc_v(0x10, true, 7, 2, 0x11, 4),          /* vfirst.m x7, v4 */
    };
    uint32_t ext_mul[] = {
        enc_vsetivli(0, 8, 0x08),                  /* e16, m1 */
        enc_v(0x12, true, 12, 2, 6, 16),           /* vzext.vf2 v12, v16 */
        enc_v(0x12, true, 14, 2, 7, 17),           /* vsext.vf2 v14, v17 */
        enc_v(0x25, true, 20, 2, 18, 19),          /* vmul.vv v20, v18, v19 */
        enc_v(0x25, true, 22, 6, 11, 20),          /* vmul.vx v22, v20, x11 */
        enc_vsetivli(0, 4, 0x10),                  /* e32, m1 */
        enc_v(0x12, true, 24, 2, 4, 28),           /* vzext.vf4 v24, v28 */
        enc_v(0x12, true, 26, 2, 5, 29),           /* vsext.vf4 v26, v29 */
        enc_v(0x25, true, 30, 2, 24, 25),          /* vmul.vv v30, v24, v25 */
        enc_vsetivli(0, 4, 0x00),                  /* e8, m1, vl=4 */
        enc_v(0x25, true, 2, 2, 6, 7),             /* vmul.vv v2, v6, v7 */
    };
    check_rvv_directed(m, "rvv_mask8", mask8, sizeof(mask8)/4);
    check_rvv_directed(m, "rvv_mask_lmul2", m2, sizeof(m2)/4);
    check_rvv_directed(m, "rvv_ext_mul", ext_mul, sizeof(ext_mul)/4);
}
#endif

static void directed_tests(aerovm_vm_core_t *m) {
#if RV_JIT_A64 || defined(__x86_64__) || defined(_M_X64)
    rvv_directed_tests(m);
#endif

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
    /* Forward conditional branch fall-through trace and CBZ/CBNZ lowering. */
    const uint32_t branchtrace[] = {
        t_enc_i(0x1b, 5, 0, 12, -123),              /* addiw x5,x12,-123 */
        enc_b(0x63, 0, 5, 5, 12u),                  /* beq x5,x5,+12 -> idx4 */
        t_enc_i(0x1b, 5, 0, 6, 1),                  /* skipped */
        t_enc_i(0x13, 7, 0, 8, 5),                  /* skipped */
        enc_r(0x33, 9, 0, 5, 14, 0),                /* add x9,x5,x14 */
        enc_b(0x63, 1, 15, 0, 12u),                 /* bne x15,x0,+12 -> idx8 */
        t_enc_i(0x13, 10, 0, 0, 7),                 /* fall-through */
        enc_r(0x33, 11, 0, 9, 10, 0),
        t_enc_i(0x1b, 16, 0, 17, 7),                /* target of idx5 */
        enc_b(0x63, 7, 18, 19, 12u),                /* bgeu x18,x19,+12 -> idx12 */
        t_enc_i(0x13, 20, 0, 0, 3),
        enc_r(0x33, 21, 0, 20, 16, 0),
        enc_r(0x33, 22, 0, 21, 9, 0),
        enc_b(0x63, 4, 23, 24, 12u),                /* blt x23,x24,+12 -> idx16 */
        t_enc_i(0x1b, 25, 0, 26, -1),
        enc_r(0x33, 27, 0, 25, 22, 0),
        enc_r(0x33, 28, 0, 27, 5, 0),
        t_enc_i(0x1b, 29, 0, 30, 5),
        enc_r(0x33, 31, 0, 29, 28, 0),
        enc_r(0x33, 6, 0, 31, 0, 0),
    };
    check_directed(m, "branchtrace", branchtrace, sizeof(branchtrace)/4);
    /* AArch64 P0 fusions: uxtw-scaled address add, UBFX mask, W multiply-add.
     * Include x0 bases, aliasing base/index, live temporaries and kept shifts. */
    const uint32_t addrfuse[] = {
        t_enc_i(0x1b, 5, 0, 0, -123),
        t_enc_r(0x3b, 5, 0, 12, 0, 0),              /* addw x5,x12,x0 */
        t_enc_shift(false, 6, 1, 5, 32, false),      /* slli x6,x5,32 */
        t_enc_shift(false, 5, 5, 6, 31, false),      /* srli x5,x6,31 */
        t_enc_r(0x33, 5, 0, 5, 0, 0),                /* add x5,x5,x0 (base x0) */
        t_enc_shift(false, 7, 1, 8, 32, false),
        t_enc_shift(false, 9, 5, 7, 31, false),
        t_enc_r(0x33, 10, 0, 9, 8, 0),               /* base == index register */
        t_enc_i(0x1b, 5, 0, 12, 0),
        t_enc_shift(false, 6, 1, 5, 32, false),
        t_enc_shift(false, 7, 5, 6, 31, false),
        t_enc_r(0x33, 9, 0, 7, 11, 0),               /* index live-out */
        t_enc_shift(false, 13, 1, 14, 32, false),
        t_enc_shift(false, 15, 5, 13, 31, false),
        t_enc_r(0x33, 16, 0, 15, 17, 0),
        t_enc_r(0x33, 18, 0, 13, 19, 0),             /* slli temp live */
        t_enc_shift(false, 20, 1, 21, 32, false),
        t_enc_shift(false, 22, 5, 20, 31, false),
        t_enc_r(0x33, 23, 0, 22, 24, 0),
        t_enc_r(0x33, 25, 0, 22, 26, 0),             /* srli temp live */
        t_enc_shift(false, 27, 1, 28, 32, false),
        t_enc_shift(false, 29, 5, 27, 30, false),
        t_enc_r(0x33, 7, 0, 29, 9, 0),               /* no alias, rd reused */
        t_enc_shift(false, 27, 1, 28, 30, false),
        t_enc_shift(false, 29, 5, 27, 30, false),
        t_enc_r(0x33, 7, 0, 29, 9, 0),               /* scale 2 */
        t_enc_r(0x33, 8, 0, 7, 10, 0),
    };
    check_directed(m, "addrfuse", addrfuse, sizeof(addrfuse)/4);
    const uint32_t bitfieldfuse[] = {
        t_enc_i(0x1b, 5, 0, 0, -32768),
        t_enc_r(0x3b, 5, 0, 12, 0, 0),
        t_enc_shift(true, 6, 5, 5, 2, true),         /* sraiw x6,x5,2 */
        t_enc_shift(true, 5, 5, 5, 5, true),         /* sraiw x5,x5,5 */
        t_enc_i(0x13, 6, 7, 6, 15),                  /* andi x6,x6,15 */
        t_enc_i(0x13, 5, 7, 5, 127),                 /* andi x5,x5,127 */
        t_enc_r(0x3b, 6, 0, 6, 5, 1),                /* mulw x6,x6,x5 */
        t_enc_r(0x3b, 9, 0, 10, 6, 0),               /* addw x9,x10,x6 */
        t_enc_shift(true, 8, 5, 9, 4, false),        /* srliw x8,x9,4 */
        t_enc_i(0x13, 8, 7, 8, 31),
        t_enc_shift(false, 11, 5, 9, 8, false),      /* srli x11,x9,8 */
        t_enc_i(0x13, 11, 7, 11, 255),
        t_enc_shift(true, 12, 5, 13, 3, true),       /* sraiw x12,x13,3 */
        t_enc_i(0x1b, 13, 0, 13, 1),                 /* clobber source after */
        t_enc_i(0x13, 12, 7, 12, 7),                 /* andi x12,x12,7 */
        t_enc_i(0x13, 12, 0, 12, 0),                 /* dead temp overwrite */
        t_enc_r(0x33, 14, 0, 12, 13, 0),
    };
    check_directed(m, "bitfieldfuse", bitfieldfuse, sizeof(bitfieldfuse)/4);
    const uint32_t extfuse[] = {
        t_enc_i(0x1b, 5, 0, 0, -12345),
        t_enc_shift(true, 6, 1, 5, 16, false),       /* slliw x6,x5,16 */
        t_enc_i(0x1b, 13, 0, 13, 1),                 /* interleaved */
        t_enc_shift(true, 6, 5, 6, 16, true),        /* sraiw x6,x6,16 */
        t_enc_shift(true, 7, 1, 5, 24, false),
        t_enc_shift(true, 7, 5, 7, 24, false),
        t_enc_shift(true, 8, 1, 5, 16, false),
        t_enc_shift(true, 8, 5, 8, 16, true),
        t_enc_shift(true, 9, 1, 5, 16, false),
        t_enc_shift(true, 9, 5, 9, 16, false),       /* zero-extend variant */
        t_enc_shift(false, 10, 1, 5, 48, false),
        t_enc_shift(false, 10, 5, 10, 48, true),
        t_enc_shift(false, 11, 1, 5, 56, false),
        t_enc_shift(false, 11, 5, 11, 56, false),
        t_enc_shift(false, 12, 1, 5, 32, false),
        t_enc_shift(false, 12, 5, 12, 32, true),
        t_enc_shift(true, 14, 1, 5, 16, false),      /* tmp x14 != dst x15 */
        t_enc_shift(true, 15, 5, 14, 16, true),
        t_enc_r(0x33, 16, 0, 14, 0, 0),              /* x14 live: keep low32 */
        t_enc_shift(true, 17, 1, 5, 16, false),
        t_enc_i(0x13, 5, 0, 5, 1),                   /* source changes between */
        t_enc_shift(true, 17, 5, 17, 16, true),
        t_enc_r(0x33, 18, 0, 5, 17, 0),
        t_enc_i(0x1b, 5, 0, 0, 0),
        t_enc_shift(true, 19, 1, 5, 16, false),
        t_enc_shift(true, 19, 5, 19, 16, true),
    };
    check_directed(m, "extfuse", extfuse, sizeof(extfuse)/4);
    const uint32_t maddfuse[] = {
        t_enc_i(0x1b, 5, 0, 0, -77),
        t_enc_r(0x3b, 6, 0, 7, 8, 1),                /* mulw x6,x7,x8 */
        t_enc_r(0x3b, 9, 0, 10, 6, 0),               /* addw x9,x10,x6 */
        t_enc_i(0x1b, 6, 0, 6, 1),                   /* temp overwritten */
        t_enc_r(0x3b, 11, 0, 12, 13, 1),             /* mulw x11,x12,x13 */
        t_enc_r(0x3b, 11, 0, 11, 14, 0),             /* addw x11,x11,x14 */
        t_enc_r(0x3b, 15, 0, 16, 17, 1),             /* mulw x15,x16,x17 */
        t_enc_r(0x3b, 18, 0, 19, 15, 0),             /* addw x18,x19,x15 */
        t_enc_r(0x33, 20, 0, 15, 21, 0),             /* temp live: no fuse */
        t_enc_r(0x33, 22, 0, 23, 24, 1),             /* mul x22,x23,x24 */
        t_enc_r(0x33, 25, 0, 26, 22, 0),             /* add x25,x26,x22 */
        t_enc_r(0x33, 27, 0, 28, 29, 1),             /* mul x27,x28,x29 */
        t_enc_r(0x33, 27, 0, 27, 30, 0),             /* add x27,x27,x30 */
        t_enc_r(0x33, 31, 0, 22, 25, 0),
    };
    check_directed(m, "maddfuse", maddfuse, sizeof(maddfuse)/4);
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
    const uint32_t andi_branch[] = {
        enc_i(0x13, 5, 0, 0, 0x15),
        enc_i(0x13, 6, 7, 5, 1),
        enc_b(0x63, 0, 6, 0, 8),
        enc_i(0x13, 7, 0, 7, 1),
        enc_i(0x13, 8, 7, 5, 0xff),
        enc_b(0x63, 1, 8, 0, 8),
        enc_i(0x13, 7, 0, 7, 10),
        enc_i(0x13, 9, 7, 5, 2),
        enc_b(0x63, 0, 9, 0, 8),
        enc_i(0x13, 7, 0, 7, 2),
        enc_i(0x13, 9, 7, 5, 0x1f),
        enc_b(0x63, 1, 9, 0, 8),
        enc_i(0x13, 7, 0, 7, 4),
        enc_b(0x63, 0, 0, 0, 0),
    };
    check_control_program(m, "andi_branch", andi_branch, sizeof(andi_branch)/4, 40);
    /* Repeated call/return loop: RET uses the inline L1 lookup path. */
    const uint32_t retloop[] = {
        enc_u(0x17, 5, 0),
        enc_i(0x13, 5, 0, 5, 20),
        enc_i(0x67, 1, 0, 5, 0),
        enc_i(0x13, 12, 0, 12, 1),
        enc_b(0x63, 0, 0, 0, (uint32_t)-16),
        enc_i(0x67, 0, 0, 1, 0),
    };
    check_control_program(m, "retloop", retloop, sizeof(retloop)/4, 60);
    /* FENCE pred/succ variants (A64 selects dmb ishld/ishst/ish; x86 TSO mfence). */
    const uint32_t fence_variants[] = {
        t_enc_i(0x13, 12, 0, 0, 0),
        0x0220000fu, /* fence r,r */
        t_enc_i(0x13, 12, 0, 12, 1),
        0x0110000fu, /* fence w,w */
        t_enc_i(0x13, 12, 0, 12, 1),
        0x0210000fu, /* fence r,w */
        t_enc_i(0x13, 12, 0, 12, 1),
        0x0120000fu, /* fence w,r */
        t_enc_i(0x13, 12, 0, 12, 1),
        0x0ff0000fu, /* fence iorw,iorw */
        t_enc_i(0x13, 12, 0, 12, 1),
    };
    check_control_program(m, "fence_variants", fence_variants, sizeof(fence_variants)/4, 11);
}

static void setup_sv39_superpage(aerovm_cpu_t *ctx) {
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


static void check_lazy_memory_loops(void) {
    const uint64_t base = 0x80000000ULL, size = 1ULL << 20;
    for (unsigned mode = 0; mode < 5; ++mode) {
        aerovm_vm_core_t *rm = create_machine(base, size, 1U);
        aerovm_vm_core_t *jm = create_machine(base, size, 1U);
        assert(rm && jm);
        aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];
        uint32_t prog[96];
        unsigned n = 0;
        if (mode == 0) {
            prog[n++] = t_enc_i(0x03, 9, 2, 6, 0);
            prog[n++] = t_enc_r(0x3b, 8, 0, 8, 9, 0);
            prog[n++] = t_enc_i(0x03, 10, 6, 7, 0);
            prog[n++] = t_enc_r(0x33, 8, 0, 8, 10, 0);
            prog[n++] = t_enc_i(0x13, 6, 0, 6, 4);
            prog[n++] = t_enc_i(0x13, 7, 0, 7, 4);
            prog[n++] = t_enc_i(0x13, 5, 0, 5, -1);
            prog[n++] = enc_b(0x63, 1, 5, 0, -28u); /* bne x5,x0, loop */
            prog[n++] = enc_b(0x63, 0, 0, 0, 0u);  /* beq x0,x0, . */
        } else if (mode == 1) {
            prog[n++] = t_enc_i(0x03, 9, 2, 6, 1);     /* misaligned lw */
            prog[n++] = t_enc_r(0x3b, 8, 0, 8, 9, 0);
            prog[n++] = t_enc_i(0x03, 10, 2, 6, 4093); /* page-crossing lw */
            prog[n++] = t_enc_r(0x3b, 8, 0, 8, 10, 0);
            prog[n++] = t_enc_i(0x13, 5, 0, 5, -1);
            prog[n++] = enc_b(0x63, 1, 5, 0, -20u);    /* branch at 0x14 -> 0 */
            prog[n++] = enc_b(0x63, 0, 0, 0, 0u);     /* beq x0,x0, . */
        } else if (mode == 2) {
            /* Lazy sxtw correctness across a misaligned/trapping load:
             * W results feed both S32 bitwise chains (fixable by cold fixup)
             * and a 64-bit xor with a non-S32 register (must materialize). */
            prog[n++] = t_enc_r(0x3b, 11, 0, 12, 0, 0); /* addw x11,x12,x0 */
            prog[n++] = t_enc_r(0x33, 13, 4, 11, 12, 0); /* xor x13,x11,x12 */
            prog[n++] = t_enc_r(0x3b, 14, 0, 12, 0, 0); /* addw x14,x12,x0 */
            prog[n++] = t_enc_r(0x33, 15, 4, 11, 14, 0); /* xor x15,x11,x14 */
            prog[n++] = t_enc_r(0x3b, 16, 0, 12, 0, 0); /* addw x16,x12,x0 */
            prog[n++] = t_enc_i(0x03, 9, 2, 6, 1);     /* misaligned lw (trap) */
            prog[n++] = t_enc_r(0x33, 8, 0, 8, 13, 0);
            prog[n++] = t_enc_r(0x33, 8, 0, 8, 15, 0);
            prog[n++] = t_enc_r(0x33, 8, 0, 8, 16, 0);
            prog[n++] = t_enc_i(0x13, 5, 0, 5, -1);
            prog[n++] = enc_b(0x63, 1, 5, 0, -40u);    /* branch at 0x28 -> 0 */
            prog[n++] = enc_b(0x63, 0, 0, 0, 0u);
        } else if (mode == 3) {
            /* Mixed load/store loop with the normal write-table path. */
            prog[n++] = t_enc_i(0x03, 9, 2, 6, 0);      /* lw x9,0(x6) */
            prog[n++] = t_enc_r(0x3b, 10, 0, 9, 8, 0);  /* addw x10,x9,x8 */
            prog[n++] = enc_s(0x23, 2, 7, 10, 0);      /* sw x10,0(x7) */
            prog[n++] = t_enc_i(0x03, 11, 2, 7, 0);     /* lw x11,0(x7) */
            prog[n++] = t_enc_r(0x3b, 8, 0, 8, 11, 0);  /* addw x8,x8,x11 */
            prog[n++] = t_enc_i(0x13, 6, 0, 6, 4);
            prog[n++] = t_enc_i(0x13, 7, 0, 7, 4);
            prog[n++] = t_enc_i(0x13, 5, 0, 5, -1);
            prog[n++] = enc_b(0x63, 1, 5, 0, -32u);     /* branch at 0x20 -> 0 */
            prog[n++] = enc_b(0x63, 0, 0, 0, 0u);
        } else {
            /* Lazy sxtw fixup before a trapping page-crossing store helper. */
            prog[n++] = t_enc_r(0x3b, 11, 0, 12, 0, 0); /* addw x11,x12,x0 */
            prog[n++] = enc_s(0x23, 2, 7, 11, 4095);   /* sw x11,4095(x7) */
            prog[n++] = t_enc_r(0x3b, 8, 0, 8, 11, 0);
            prog[n++] = t_enc_i(0x13, 5, 0, 5, -1);
            prog[n++] = enc_b(0x63, 1, 5, 0, -16u);    /* branch at 0x10 -> 0 */
            prog[n++] = enc_b(0x63, 0, 0, 0, 0u);
        }
        for (unsigned i = n; i < 96; ++i) prog[i] = 0x00000013u;
        for (unsigned i = 0; i < 0x3000; ++i) {
            uint8_t b = (uint8_t)(i * 37u + (i >> 8) * 11u + 3u);
            if (i >= 0x1000) {
                ram_write_u8_off(ref, i, b);
                ram_write_u8_off(jit, i, b);
            }
        }
        for (unsigned i = 0; i < 96; ++i) {
            ram_write_u32_off(ref, i * 4u, prog[i]);
            ram_write_u32_off(jit, i * 4u, prog[i]);
        }
        for (unsigned g = 0; g < 32; ++g) {
            ref->regs[g] = jit->regs[g] = 0;
        }
        ref->regs[5] = jit->regs[5] = 5;
        ref->regs[6] = jit->regs[6] = base + 0x1000;
        ref->regs[7] = jit->regs[7] = base + 0x1100;
        ref->regs[8] = jit->regs[8] = 0;
        ref->regs[12] = jit->regs[12] = 0x123456789abcdef0ULL;
        ref->pc = jit->pc = base;
        const unsigned budgets[] = {1, 2, 3, 5, 7, 11, 97};
        unsigned done = 0, bi = 0;
        while (done < 160) {
            unsigned budget = budgets[bi++ % 7];
            if (budget > 160 - done) budget = 160 - done;
            for (unsigned j = 0; j < budget; ++j) {
                uint64_t off = (ref->pc - base) / 4ULL;
                uint32_t insn = off < 96 ? prog[off] : 0x00000013u;
                uint64_t npc, tc, tv;
                int rc = execute_insn32(ref, insn, 4, &npc, &tc, &tv);
                assert(rc == STEP_OK);
                ref->pc = npc;
            }
            rv64_clint_live_t clint = { .jit_budget_base = (int64_t)budget };
            int64_t left = rv64_jit_run(jit, (int64_t)budget, &clint);
            if (left || jit->pc != ref->pc || memcmp(ref->regs, jit->regs, sizeof(ref->regs))) {
                fprintf(stderr, "lazy-memory mode %u FAIL step %u budget %u left %" PRId64 " pc %#" PRIx64 "/%#" PRIx64 "\n",
                        mode, done, budget, left, ref->pc, jit->pc);
                for (unsigned g = 0; g < 32; ++g)
                    if (ref->regs[g] != jit->regs[g])
                        fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, ref->regs[g], jit->regs[g]);
                exit(1);
            }
            for (unsigned off = 0; off < 0x3000; off += 4u) {
                if (ram_read_u32_off(ref, off) != ram_read_u32_off(jit, off)) {
                    fprintf(stderr, "lazy-memory mode %u RAM mismatch off=%#x\n", mode, off);
                    exit(1);
                }
            }
            done += budget;
        }
        destroy_machine(jm);
        destroy_machine(rm);
    }
}
/* Linux reuses a single fixmap VA for writes to different physical code pages.
 * Keep both fences in one slice so a new dispatch cannot hide a stale bank. */
static void check_sfence_fixmap_remap(unsigned rs2, bool split) {
    aerovm_vm_core_t *m = create_machine(0x80000000ULL, 4ULL << 20, 1U);
    assert(m);
    aerovm_cpu_t *ctx = m->harts[0];
    setup_sv39_superpage(ctx);
    ctx->satp |= 7ULL << 44;
    /* Adjacent to the code superpage, map 0x40200000 via a level-0 PTE.
     * The guest edits that PTE through the original linear mapping. */
    const uint64_t pte_off = 0x1f0000;
    ram_write_u64_off(ctx, 0x201008, (0x801f0ULL << 10) | 1);
    ram_write_u64_off(ctx, pte_off, (0x80210ULL << 10) | 0xc7);
    ram_write_u32_off(ctx, 0x220000, 0x222);
    ctx->regs[5] = 0x40200000;
    ctx->regs[6] = 0x111;
    ctx->regs[8] = 0x40000000 + pte_off;
    ctx->regs[9] = (0x80220ULL << 10) | 0xc7;
    ctx->regs[11] = 0x333;
    const uint32_t prog[] = {
        enc_i(0x13, 31, 0, 0, 7),        /* ASID in a dirty GPR */
        0x12000073 | (rs2 << 20),        /* all VAs */
        enc_s(0x23, 2, 5, 6, 0),         /* populate write bank */
        enc_i(0x03, 7, 2, 5, 0),         /* populate read bank */
        enc_s(0x23, 3, 8, 9, 0),         /* replace PTE */
        0x12028073 | (rs2 << 20),        /* one VA */
        enc_i(0x03, 10, 2, 5, 0),
        enc_s(0x23, 2, 5, 11, 0),
        0x0000006f,                      /* jal zero,0 */
    };
    for (unsigned i = 0; i < sizeof(prog) / sizeof(prog[0]); ++i)
        ram_write_u32_off(ctx, i * 4, prog[i]);
    int64_t raw[14];
    ctx->jit_enabled = 1;
    if (split) {
        int32_t first = run_hart_slice_core_raw(ctx, 6, NULL, raw);
        assert(first == AEROVM_EXIT_BUDGET && ctx->jit_sfence_pending == 0);
        assert(ctx->pc == 0x40000018ULL);
    }
    int32_t rc = run_hart_slice_core_raw(ctx, 256, NULL, raw);
    assert(rc == AEROVM_EXIT_BUDGET && ctx->jit != NULL);
    assert(ctx->regs[7] == 0x111 && ctx->regs[10] == 0x222);
    assert(ram_read_u32_off(ctx, 0x210000) == 0x111);
    assert(ram_read_u32_off(ctx, 0x220000) == 0x333);
    destroy_machine(m);
}

/* Per-ASID TLB generation counters: independent ASIDs, ASID reuse, wrap,
 * per-VA invalidation and the superpage full-flush fallback. */
static void check_asid_generation(void) {
    const uint64_t ram = 0x80000000ULL;
    aerovm_vm_core_t *m = create_machine(ram, 4ULL << 20, 1U);
    assert(m);
    aerovm_cpu_t *ctx = m->harts[0];
    const uint64_t root_pa = ram + 0x300000ULL;
    const uint64_t l1_pa   = ram + 0x301000ULL;
    const uint64_t l0_pa   = ram + 0x302000ULL;
    const uint64_t va      = 0x40000000ULL;
    const uint64_t paA     = ram + 0x100000ULL;
    const uint64_t paB     = ram + 0x200000ULL;
    const uint64_t paC     = ram + 0x210000ULL;
    ctx->privilege = RV_PRIV_S;
    ctx->mstatus = 0;
    ctx->satp = (8ULL << 60) | (5ULL << 44) | (root_pa >> 12);
    memset(ctx->tlb_super_asid_bits, 0, sizeof(ctx->tlb_super_asid_bits));
    rv64_tlb_flush_all(ctx);
    const uint64_t root_off = root_pa - ram;
    const uint64_t l1_off = l1_pa - ram;
    const uint64_t l0_off = l0_pa - ram;
    ram_write_u64_off(ctx, root_off + 1ULL * 8ULL, ((l1_pa >> 12) << 10) | 1ULL);
    ram_write_u64_off(ctx, l1_off, ((l0_pa >> 12) << 10) | 1ULL);
    ram_write_u64_off(ctx, l0_off, ((paA >> 12) << 10) | 0xcfULL);
    uint64_t pa = 0ULL, tc = 0ULL, tv = 0ULL;
    uint8_t *hp = NULL;
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paA);
    ram_write_u64_off(ctx, l0_off, ((paB >> 12) << 10) | 0xcfULL);
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paA);
    rv64_tlb_flush_asid(ctx, 6ULL);
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paA);
    rv64_tlb_flush_asid(ctx, 5ULL);
    assert(ctx->tlb_asid_gen[5] == 1U);
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paB);
    const uint64_t va2 = va + 0x1000ULL;
    const uint64_t p2a = ram + 0x120000ULL;
    const uint64_t p2b = ram + 0x220000ULL;
    ram_write_u64_off(ctx, l0_off + 1ULL * 8ULL, ((p2a >> 12) << 10) | 0xcfULL);
    assert(mmu_translate(ctx, va2, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == p2a);
    ram_write_u64_off(ctx, l0_off + 1ULL * 8ULL, ((p2b >> 12) << 10) | 0xcfULL);
    ram_write_u64_off(ctx, l0_off, ((paC >> 12) << 10) | 0xcfULL);
    assert(!rv64_tlb_flush_va_asid(ctx, va, 5ULL));
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paC);
    assert(mmu_translate(ctx, va2, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == p2a);
    ctx->tlb_asid_gen[5] = 0xFFFFFFFFU;
    ram_write_u64_off(ctx, l0_off, ((paB >> 12) << 10) | 0xcfULL);
    rv64_tlb_flush_asid(ctx, 5ULL);
    assert(ctx->tlb_asid_gen[5] == 1U);
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paB);
    rv64_tlb_flush_all(ctx);
    memset(ctx->tlb_super_asid_bits, 0, sizeof(ctx->tlb_super_asid_bits));
    const uint64_t paS1 = ram;
    const uint64_t paS2 = ram + 0x200000ULL;
    ram_write_u64_off(ctx, l1_off, ((paS1 >> 12) << 10) | 0xcfULL);
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paS1);
    const uint32_t tidx = (uint32_t)((va >> 12) & RV_TLB_MASK);
    assert(ctx->tlb[tidx].level == 1U);
    assert((ctx->tlb_super_asid_bits[5U >> 3] & (uint8_t)(1U << 5U)) != 0U);
    ram_write_u64_off(ctx, l1_off, ((paS2 >> 12) << 10) | 0xcfULL);
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paS1);
    rv64_tlb_flush_asid(ctx, 5ULL);
    assert((ctx->tlb_super_asid_bits[5U >> 3] & (uint8_t)(1U << 5U)) == 0U);
    assert(mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv));
    assert((pa & ~0xFFFULL) == paS2);
    destroy_machine(m);
}

static void check_superpage_refill(uint32_t num_harts) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t size = 4ULL << 20;
    aerovm_vm_core_t *rm = create_machine(base, size, 1U);
    aerovm_vm_core_t *jm = create_machine(base, size, num_harts);
    assert(rm && jm);
    aerovm_cpu_t *ref = rm->harts[0];
    aerovm_cpu_t *jit = jm->harts[num_harts - 1U];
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
    const rv64_softmmu_ctx_t *smc = &jit->softmmu_ctx[jit->softmmu_ctx_cur];
    if ((num_harts == 1U &&
         (smc->w[1][idx0].tag != 0x40003000ULL ||
          smc->w[1][idx1].tag != 0x40013000ULL)) ||
        smc->r[1][idx0].tag != 0x40003000ULL ||
        smc->r[1][idx1].tag != 0x40013000ULL) {
        fprintf(stderr, "superpage prefill harts=%u table not prefilled w=%" PRIx64
                        " r=%" PRIx64 "\n", num_harts,
                smc->w[1][idx0].tag, smc->r[1][idx0].tag);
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

/* AArch64 per-TB last-page load cache: exercise zero-page allocation,
 * store invalidation and repeated same-page load hits against the interpreter. */
static void check_load_page_cache(void) {
    const uint64_t base = 0x80000000ULL, size = 4ULL << 20;
    aerovm_vm_core_t *rm = create_machine(base, size, 1U);
    aerovm_vm_core_t *jm = create_machine(base, size, 1U);
    assert(rm && jm);
    aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];
    uint32_t prog[64];
    for (unsigned i = 0; i < 64; ++i) prog[i] = t_enc_i(0x13, 0, 0, 0, 0);
    prog[0] = t_enc_i(0x03, 9, 3, 6, 0);           /* ld x9,0(x6): zero page */
    prog[1] = t_enc_i(0x13, 10, 0, 10, -1);        /* addi x10,x10,-1 */
    prog[2] = enc_s(0x23, 3, 6, 10, 0);            /* sd x10,0(x6): allocate */
    prog[3] = t_enc_i(0x03, 11, 3, 6, 0);          /* ld x11,0(x6): refill */
    prog[4] = t_enc_i(0x03, 9, 3, 6, 0);           /* ld x9,0(x6): cache hit */
    prog[5] = enc_b(0x63, 1, 10, 0, (uint32_t)-20u); /* bnez x10, loop */
    for (unsigned i = 0; i < 64; ++i) {
        ram_write_u32_off(ref, i * 4U, prog[i]);
        ram_write_u32_off(jit, i * 4U, prog[i]);
    }
    for (unsigned g = 0; g < 32; ++g) ref->regs[g] = jit->regs[g] = 0;
    ref->regs[10] = jit->regs[10] = 5;
    ref->regs[6] = jit->regs[6] = base + 0x12000ULL;
    ref->pc = jit->pc = base;
    const unsigned budgets[] = {1, 2, 3, 5, 7, 11, 97};
    unsigned steps = 0, bi = 0;
    while (steps < 48) {
        unsigned budget = budgets[bi++ % 7];
        if (budget > 48 - steps) budget = 48 - steps;
        for (unsigned j = 0; j < budget; ++j) {
            uint64_t off = (ref->pc - base) / 4ULL;
            uint32_t insn = off < 64 ? prog[off] : 0x00000013u;
            uint64_t npc, tc, tv;
            int rc = execute_insn32(ref, insn, 4, &npc, &tc, &tv);
            assert(rc == STEP_OK);
            ref->pc = npc;
        }
        rv64_clint_live_t clint = {.jit_budget_base = (int64_t)budget};
        int64_t left = rv64_jit_run(jit, (int64_t)budget, &clint);
        if (left || jit->pc != ref->pc || memcmp(ref->regs, jit->regs, sizeof(ref->regs))) {
            fprintf(stderr, "load-page-cache FAIL step %u budget %u left %" PRId64 "\n",
                    steps, budget, left);
            for (unsigned g = 0; g < 32; ++g)
                if (ref->regs[g] != jit->regs[g])
                    fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, jit->regs[g], ref->regs[g]);
            exit(1);
        }
        if (ram_read_u32_off(ref, 0x12000) != ram_read_u32_off(jit, 0x12000) ||
            ram_read_u32_off(ref, 0x12004) != ram_read_u32_off(jit, 0x12004)) {
            fprintf(stderr, "load-page-cache RAM mismatch step=%u\n", steps);
            exit(1);
        }
        steps += budget;
    }
    destroy_machine(rm);
    destroy_machine(jm);
}

static void check_mem_widths(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t size = 1ULL << 20;
    aerovm_vm_core_t *rm = create_machine(base, size, 1U);
    aerovm_vm_core_t *jm = create_machine(base, size, 1U);
    assert(rm && jm);
    aerovm_cpu_t *ref = rm->harts[0];
    aerovm_cpu_t *jit = jm->harts[0];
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


#if RV_JIT_A64 || (defined(__x86_64__) && defined(__linux__))
static uint32_t sha_test_ror32(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
static uint64_t sha_test_sext(uint32_t x) { return (uint64_t)(int64_t)(int32_t)x; }
static uint64_t sha_test_rng = 0x123456789abcdefULL;
static uint32_t sha_test_rnd(void) {
    sha_test_rng ^= sha_test_rng << 13;
    sha_test_rng ^= sha_test_rng >> 7;
    sha_test_rng ^= sha_test_rng << 17;
    return (uint32_t)(sha_test_rng >> 16);
}
static void check_sha_test_round(uint64_t Woff, uint64_t Koff, unsigned rounds,
                                 unsigned budget, int noncanon, int unaligned) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *m = create_machine(base, 1ULL << 20, 1U);
    assert(m != NULL);
    aerovm_cpu_t *c = m->harts[0];
    uint64_t W = base + Woff, K = base + Koff;
    uint64_t kptr = K - 4ULL, endp = kptr + 8ULL * rounds;
    uint32_t init[64], kinit[64];
    for (unsigned i = 0; i < rounds; ++i) {
        init[i] = sha_test_rnd();
        kinit[i] = sha_test_rnd();
        ram_write_u32_off(c, Woff + 4ULL * i, init[i]);
        ram_write_u32_off(c, Koff + 8ULL * i, kinit[i]);
    }
    uint32_t st[8];
    for (int i = 0; i < 8; ++i) st[i] = sha_test_rnd();
    static const int sregs[8] = {13, 14, 10, 20, 24, 15, 28, 23};
    for (int i = 0; i < 8; ++i) c->regs[sregs[i]] = sha_test_sext(st[i]);
    c->regs[12] = W; c->regs[19] = kptr; c->regs[21] = endp;
    if (noncanon) c->regs[13] ^= 0x100000000ULL;
    if (unaligned) c->regs[12] |= 1ULL;
    uint64_t old[32];
    memcpy(old, c->regs, sizeof(old));
    unsigned k = rounds;
    int partial = 0;
    if (budget / 51U < k) { k = budget / 51U; partial = 1; }
    if (!noncanon && !unaligned && k >= 8U) {
        uint32_t a = st[0], b = st[1], cc = st[2], d = st[3];
        uint32_t e = st[4], f = st[5], g = st[6], h = st[7], t1last = 0;
        for (unsigned i = 0; i < k; ++i) {
            uint32_t s1 = sha_test_ror32(e, 6) ^ sha_test_ror32(e, 11) ^ sha_test_ror32(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = h + s1 + ch + kinit[i] + init[i];
            uint32_t s0 = sha_test_ror32(a, 2) ^ sha_test_ror32(a, 13) ^ sha_test_ror32(a, 22);
            uint32_t maj = (a & b) ^ (a & cc) ^ (b & cc);
            uint32_t t2 = s0 + maj;
            h = g; g = f; f = e; e = d + t1;
            d = cc; cc = b; b = a; a = t1 + t2; t1last = t1;
        }
        int64_t rc = rv64_jit_sha256_rounds(c, budget, 51);
        int64_t expected_rc = partial ? -(int64_t)(k * 51U) : (int64_t)(k * 51U);
        assert(rc == expected_rc);
        assert(c->regs[13] == sha_test_sext(a) && c->regs[14] == sha_test_sext(b));
        assert(c->regs[10] == sha_test_sext(cc) && c->regs[11] == sha_test_sext(d));
        assert(c->regs[20] == sha_test_sext(d) && c->regs[15] == sha_test_sext(f));
        assert(c->regs[17] == sha_test_sext(h) && c->regs[23] == sha_test_sext(h));
        assert(c->regs[24] == sha_test_sext(e) && c->regs[28] == sha_test_sext(g));
        assert(c->regs[22] == sha_test_sext(t1last));
        assert(c->regs[12] == W + 4ULL * k && c->regs[19] == kptr + 8ULL * k);
        assert(c->regs[21] == endp);
    } else {
        assert(rv64_jit_sha256_rounds(c, budget, 51) == 0);
        assert(memcmp(old, c->regs, sizeof(old)) == 0);
    }
    destroy_machine(m);
}
static void check_sha_test_sched(uint64_t voff, unsigned rounds, unsigned budget, int cross) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *m = create_machine(base, 1ULL << 20, 1U);
    assert(m != NULL);
    aerovm_cpu_t *c = m->harts[0];
    uint64_t p = base + voff;
    uint32_t init[64];
    for (int i = 0; i < 64; ++i) {
        init[i] = sha_test_rnd();
        ram_write_u32_off(c, voff + 4ULL * i, init[i]);
    }
    unsigned k = rounds;
    int partial = 0;
    if (budget / 28U < k) { k = budget / 28U; partial = 1; }
    uint32_t W[64];
    memcpy(W, init, sizeof(W));
    uint64_t x10 = 0, x11 = 0, x13 = p, x14 = 0, x15 = 0, x17 = 0;
    for (unsigned i = 0; i < k; ++i) {
        uint32_t a4 = W[i + 14], a5 = W[i + 1];
        uint32_t v10 = a4 >> 17, v11 = a4 << 15, v17 = a4 >> 19;
        v11 += v10; uint32_t t10 = a4 << 13; t10 += v17; v11 ^= t10;
        uint32_t v14 = a4 >> 10; v14 ^= v11;
        uint32_t w9 = W[i + 9], wi = W[i];
        v17 = a5 >> 18; x13 += 4;
        v14 += wi + w9;
        v10 = a5 >> 7; v11 = a5 << 25; v11 += v10; t10 = a5 << 14; t10 += v17; v11 ^= t10;
        uint32_t v15 = a5 >> 3; v15 ^= v11; v15 += v14;
        W[i + 16] = v15;
        x10 = sha_test_sext(t10); x11 = sha_test_sext(v11);
        x14 = sha_test_sext(v14); x15 = sha_test_sext(v15); x17 = sha_test_sext(v17);
    }
    for (int i = 0; i < 64; ++i) ram_write_u32_off(c, voff + 4ULL * i, init[i]);
    c->regs[13] = p;
    c->regs[16] = p + 4ULL * rounds;
    c->regs[10] = c->regs[11] = c->regs[14] = c->regs[15] = c->regs[17] = 0x1111;
    int64_t rc = rv64_jit_sha256_schedule(c, budget, 28);
    if (k >= 8U) {
        int64_t expected_rc = partial ? -(int64_t)(k * 28U) : (int64_t)(k * 28U);
        assert(rc == expected_rc);
        for (unsigned i = 16; i < k + 16; ++i)
            assert(ram_read_u32_off(c, voff + 4ULL * i) == W[i]);
        assert(c->regs[13] == p + 4ULL * k);
        assert(c->regs[10] == x10 && c->regs[11] == x11 && c->regs[14] == x14);
        assert(c->regs[15] == x15 && c->regs[17] == x17);
    } else {
        assert(rc == 0);
    }
    (void)cross;
    destroy_machine(m);
}
static void check_sha_test_loadswap(uint64_t inoff, uint64_t woff, unsigned words, unsigned budget) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *m = create_machine(base, 1ULL << 20, 1U);
    assert(m != NULL);
    aerovm_cpu_t *c = m->harts[0];
    uint32_t in[16];
    for (unsigned i = 0; i < words; ++i) {
        in[i] = sha_test_rnd();
        ram_write_u32_off(c, inoff + 4ULL * i, in[i]);
    }
    uint64_t s0 = base + inoff, s3 = base + woff, s2 = 0, s4 = 4ULL * words;
    uint32_t first = 0x11223344U;
    c->regs[8] = s0; c->regs[19] = s3; c->regs[18] = s2; c->regs[20] = s4;
    c->regs[10] = sha_test_sext(first);
    uint64_t old[32];
    memcpy(old, c->regs, sizeof(old));
    uint64_t tb_pc = 0x1545a10ULL;
    uint64_t steps = 4ULL + 20ULL * (words - 1ULL);
    int64_t rc = rv64_jit_sha256_loadswap(c, budget, 4, tb_pc);
    if (budget < steps) {
        assert(rc == 0);
        assert(memcmp(old, c->regs, sizeof(old)) == 0);
        destroy_machine(m);
        return;
    }
    assert(rc == (int64_t)steps);
    uint32_t last_val = first, last_raw = 0;
    for (unsigned j = 0; j < words; ++j) {
        uint32_t exp = (j == 0) ? first : __builtin_bswap32(in[j]);
        assert(ram_read_u32_off(c, woff + 4ULL * j) == exp);
        last_val = exp;
        if (j > 0) last_raw = in[j];
    }
    assert(c->regs[18] == s4 && c->regs[15] == s3 + s4 - 4ULL);
    if (words == 1) {
        assert(c->regs[10] == sha_test_sext(first));
        assert(c->regs[1] == old[1] && c->regs[12] == old[12]);
        assert(c->regs[13] == old[13] && c->regs[14] == old[14]);
    } else {
        assert(c->regs[1] == tb_pc && c->regs[10] == sha_test_sext(last_val));
        assert(c->regs[12] == sha_test_sext(last_raw << 24));
        assert(c->regs[13] == 0x00ff0000ULL);
        assert(c->regs[14] == (uint64_t)(((uint32_t)last_raw >> 8) & 0xff00U));
    }
    destroy_machine(m);
}
static void check_sha_helpers(void) {
    for (unsigned n = 1; n <= 64; ++n) {
        check_sha_test_round(0x20000, 0x30000, n, 100000, 0, 0);
        check_sha_test_loadswap(0x50000, 0x60000, n <= 16 ? n : 16, 100000);
    }
    for (unsigned n = 1; n <= 48; ++n)
        check_sha_test_sched(0x40000, n, 100000, 0);
    check_sha_test_round(0x20000, 0x30000, 63, 51 * 20, 0, 0);
    check_sha_test_round(0x20000, 0x30000, 63, 51 * 37, 0, 0);
    check_sha_test_round(0x20000, 0x30000, 63, 51 * 7, 0, 0);
    check_sha_test_round(0x20f80, 0x30f80, 63, 100000, 0, 0);
    check_sha_test_round(0x20000, 0x30000, 63, 100000, 1, 0);
    check_sha_test_round(0x20000, 0x30000, 63, 100000, 0, 1);
    check_sha_test_sched(0x40f80, 48, 100000, 1);
    check_sha_test_sched(0x40000, 48, 28 * 20, 0);
    check_sha_test_sched(0x40000, 48, 28 * 37, 0);
    check_sha_test_sched(0x40000, 48, 28 * 7, 0);
    check_sha_test_loadswap(0x50f80, 0x60f80, 16, 100000);
    check_sha_test_loadswap(0x50000, 0x60000, 16, 100);
    check_sha_test_loadswap(0x50000, 0x60000, 1, 100000);
}
#endif

#if RV_JIT_A64
/* A >48-instruction cold window must compile as Tier-0 (48 insns), count hot
 * executions, and promote to the full 255-instruction Tier-1 block without
 * corrupting chained execution or budget accounting. */
static void check_tier_upgrade(void) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *m = create_machine(base, 1ULL << 20, 2U);
    assert(m);
    aerovm_cpu_t *jit = m->harts[1];
    uint32_t prog[64];
    unsigned n = 0;
    for (unsigned i = 0; i < 60; ++i)
        prog[n++] = t_enc_i(0x13, 6, 0, 6, 1); /* addi x6,x6,1 */
    prog[n++] = t_enc_i(0x13, 5, 0, 5, -1);   /* addi x5,x5,-1 */
    int32_t loop_off = -(int32_t)(n * 4U);
    prog[n++] = enc_b(0x63, 1, 5, 0, loop_off); /* bne x5,x0,start */
    prog[n++] = enc_b(0x63, 0, 0, 0, 0);      /* beq x0,x0,. */
    assert(n == 63);
    for (unsigned i = 0; i < n; ++i) ram_write_u32_off(jit, i * 4U, prog[i]);
    jit->pc = base;
    jit->regs[5] = 10U;
    jit->regs[6] = 0U;
    const int64_t steps = 63 * 30;
    rv64_clint_live_t clint = {.jit_budget_base = steps};
    int64_t left = rv64_jit_run(jit, steps, &clint);
    if (left != 0 || jit->regs[5] != 0U || jit->regs[6] != 600U ||
        jit->pc != base + 62ULL * 4ULL) {
        fprintf(stderr, "tierupgrade FAIL left=%" PRId64 " x5=%#" PRIx64
                " x6=%#" PRIx64 " pc=%#" PRIx64 "\n",
                left, jit->regs[5], jit->regs[6], jit->pc);
        exit(1);
    }
    rv64_jit_state_t *js = jit->jit;
    bool saw_t0 = false, saw_t1 = false;
    for (uint32_t i = 0; i < js->tb_alloc_used; ++i) {
        rv64_tb_t *tb = &js->tb_pool[i];
        if (!tb->valid || tb->pa_pc != base) continue;
        if (tb->tier == 0U && tb->insn_count == RV_JIT_TIER0_MAX_INSNS) saw_t0 = true;
        if (tb->tier == 1U && tb->insn_count > RV_JIT_TIER0_MAX_INSNS) saw_t1 = true;
    }
    if (!saw_t0 || !saw_t1) {
        fprintf(stderr, "tierupgrade FAIL saw_t0=%d saw_t1=%d\n", saw_t0, saw_t1);
        exit(1);
    }
    destroy_machine(m);
}
#endif


static void check_byte_scan_accel(void) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *rm = create_machine(base, 1ULL << 20, 1U);
    aerovm_vm_core_t *jm = create_machine(base, 1ULL << 20, 1U);
    assert(rm != NULL && jm != NULL);
    aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];

    /* Populate a 9000-byte non-zero buffer crossing 3 x 4 KiB pages at +0x10f80 */
    const uint32_t str_off = 0x10f80U;
    for (uint32_t i = 0U; i < 9000U; ++i) {
        uint8_t ch = (uint8_t)(1U + (i % 251U));
        if (ch == 0xFEU) ch = 0x7FU;
        ram_write_u8_off(ref, str_off + i, ch);
        ram_write_u8_off(jit, str_off + i, ch);
    }
    ram_write_u8_off(ref, str_off + 6789U, 0xFEU); /* signed -2 marker */
    ram_write_u8_off(jit, str_off + 6789U, 0xFEU);
    ram_write_u8_off(ref, str_off + 8999U, 0x00U); /* NUL terminator */
    ram_write_u8_off(jit, str_off + 8999U, 0x00U);

    /* Loop 1 (offset 0x000, post-increment lbu strlen):
     *   lbu x6, 0(x5); addi x5, x5, 1; bne x6, x0, 0x000; addi x9, x0, 42; jal x0, 0
     * Loop 2 (offset 0x100, pre-increment signed lb memchr for -2):
     *   addi x5, x5, 1; lb x6, -1(x5); bne x6, x7, 0x100; addi x9, x0, 99; jal x0, 0
     */
    const uint32_t p1[] = {
        t_enc_i(0x03, 6, 4, 5, 0),
        t_enc_i(0x13, 5, 0, 5, 1),
        enc_b(0x63, 1, 6, 0, -8),
        t_enc_i(0x13, 9, 0, 0, 42),
        0x0000006fu,
    };
    const uint32_t p2[] = {
        t_enc_i(0x13, 5, 0, 5, 1),
        t_enc_i(0x03, 6, 0, 5, -1),
        enc_b(0x63, 1, 7, 6, -8),
        t_enc_i(0x13, 9, 0, 0, 99),
        0x0000006fu,
    };
    for (unsigned i = 0; i < 5U; ++i) {
        ram_write_u32_off(ref, i * 4U, p1[i]);
        ram_write_u32_off(jit, i * 4U, p1[i]);
        ram_write_u32_off(ref, 0x100U + i * 4U, p2[i]);
        ram_write_u32_off(jit, 0x100U + i * 4U, p2[i]);
    }

    /* Run both programs in prime/partial budget slices and compare vs interpreter step-by-step */
    for (int mode = 0; mode < 2; ++mode) {
        uint64_t entry = (mode == 0) ? base : (base + 0x100ULL);
        for (unsigned g = 1; g < 32U; ++g) ref->regs[g] = jit->regs[g] = 0ULL;
        ref->pc = jit->pc = entry;
        ref->regs[5] = jit->regs[5] = base + str_off;
        ref->regs[7] = jit->regs[7] = (mode == 1) ? (uint64_t)(int64_t)-2 : 0ULL;

        const unsigned total_steps = (mode == 0) ? (9000U * 3U + 4U) : (6790U * 3U + 4U);
        const unsigned slices[] = { 17U, 101U, 4099U, 12007U, 50000U };
        unsigned done = 0U, si = 0U;
        while (done < total_steps) {
            unsigned b = slices[si++ % 5U];
            if (b > total_steps - done) b = total_steps - done;
            for (unsigned s = 0; s < b; ++s) {
                uint32_t insn = ram_read_u32_off(ref, (uint32_t)(ref->pc - base));
                uint64_t npc = 0, tc = 0, tv = 0;
                int rc = execute_insn32(ref, insn, 4, &npc, &tc, &tv);
                assert(rc == STEP_OK);
                ref->pc = npc;
            }
            rv64_clint_live_t cl = { .jit_budget_base = (int64_t)b };
            int64_t rem = rv64_jit_run(jit, (int64_t)b, &cl);
            if (rem != 0 || ref->pc != jit->pc || memcmp(ref->regs, jit->regs, sizeof(ref->regs)) != 0) {
                fprintf(stderr, "byte_scan_accel FAIL mode=%d done=%u b=%u rem=%" PRId64 " pc=%#" PRIx64 "/%#" PRIx64 "\n",
                        mode, done, b, rem, jit->pc, ref->pc);
                for (unsigned g = 0; g < 32U; ++g) {
                    if (ref->regs[g] != jit->regs[g]) {
                        fprintf(stderr, "  x%u jit=%#" PRIx64 " ref=%#" PRIx64 "\n", g, jit->regs[g], ref->regs[g]);
                    }
                }
                exit(1);
            }
            done += b;
        }
        assert(jit->regs[9] == (mode == 0 ? 42ULL : 99ULL));
    }
    destroy_machine(rm);
    destroy_machine(jm);
}

static void check_mem_loop_accel(void) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *m = create_machine(base, 1ULL << 20, 2U);
    assert(m != NULL);
    aerovm_cpu_t *c = m->harts[1];
    for (uint32_t off = 0; off < 4096U; ++off) {
        ram_write_u8_off(c, 0x4000U + off, (uint8_t)(off * 37U + 11U));
        ram_write_u8_off(c, 0x5000U + off, 0u);
        ram_write_u8_off(c, 0x3000U + off, 0u);
    }
    /* byte memset loop at offset 0 */
    ram_write_u32_off(c, 0x000U, enc_s(0x23, 0, 5, 6, 0));        /* sb x6,0(x5) */
    ram_write_u32_off(c, 0x004U, t_enc_i(0x13, 5, 0, 5, 1));      /* addi x5,x5,1 */
    ram_write_u32_off(c, 0x008U, t_enc_i(0x13, 7, 0, 7, -1));     /* addi x7,x7,-1 */
    ram_write_u32_off(c, 0x00cU, enc_b(0x63, 1, 7, 0, -12));      /* bne x7,x0,0 */
    ram_write_u32_off(c, 0x010U, t_enc_i(0x13, 9, 0, 0, 77));     /* addi x9,x0,77 */
    ram_write_u32_off(c, 0x014U, 0x0000006fu);                    /* jal x0,0 */
    /* byte memcpy loop at offset 0x100 */
    ram_write_u32_off(c, 0x100U, t_enc_i(0x03, 6, 4, 5, 0));      /* lbu x6,0(x5) */
    ram_write_u32_off(c, 0x104U, enc_s(0x23, 0, 7, 6, 0));        /* sb x6,0(x7) */
    ram_write_u32_off(c, 0x108U, t_enc_i(0x13, 5, 0, 5, 1));      /* addi x5,x5,1 */
    ram_write_u32_off(c, 0x10cU, t_enc_i(0x13, 7, 0, 7, 1));      /* addi x7,x7,1 */
    ram_write_u32_off(c, 0x110U, t_enc_i(0x13, 8, 0, 8, -1));     /* addi x8,x8,-1 */
    ram_write_u32_off(c, 0x114U, enc_b(0x63, 1, 8, 0, -20));      /* bne x8,x0,0x100 */
    ram_write_u32_off(c, 0x118U, t_enc_i(0x13, 9, 0, 0, 55));     /* addi x9,x0,55 */
    ram_write_u32_off(c, 0x11cU, 0x0000006fu);                    /* jal x0,0 */

    c->privilege = RV_PRIV_M;
    c->satp = 0ULL;
    c->res_valid = 0;
    /* memset 1000 bytes, partial-budget slices */
    c->pc = base;
    c->regs[5] = base + 0x3000ULL;
    c->regs[6] = 0x5aULL;
    c->regs[7] = 1000ULL;
    c->regs[9] = 0ULL;
    int64_t budget = 1000LL * 4LL + 8LL;
    while (budget > 0) {
        rv64_clint_live_t next = {.jit_budget_base = budget};
        int64_t rem = rv64_jit_run(c, budget, &next);
        budget = rem;
    }
    assert(c->regs[7] == 0ULL && c->regs[9] == 77ULL);
    assert(c->regs[5] == base + 0x3000ULL + 1000ULL);
    for (uint32_t off = 0; off < 1000U; ++off) {
        if (ram_read_u8_off(c, 0x3000U + off) != 0x5aU) {
            fprintf(stderr, "memloop memset mismatch off=%u\n", off);
            exit(1);
        }
    }
    /* memcpy 1000 bytes with 200-iteration slice chunks */
    c->pc = base + 0x100ULL;
    c->regs[5] = base + 0x4000ULL;
    c->regs[6] = 0ULL;
    c->regs[7] = base + 0x5000ULL;
    c->regs[8] = 1000ULL;
    c->regs[9] = 0ULL;
    for (int slice = 0; slice < 20; ++slice) {
        rv64_clint_live_t next = {.jit_budget_base = 1200LL};
        int64_t rem = rv64_jit_run(c, 1200LL, &next);
        assert(rem == 0);
    }
    /* enough budget for the trailing addi + jal? use a final slice */
    rv64_clint_live_t tail = {.jit_budget_base = 16LL};
    (void)rv64_jit_run(c, 16LL, &tail);
    assert(c->regs[8] == 0ULL && c->regs[9] == 55ULL);
    assert(c->regs[5] == base + 0x4000ULL + 1000ULL);
    assert(c->regs[7] == base + 0x5000ULL + 1000ULL);
    assert(c->regs[6] == (uint64_t)((999U * 37U + 11U) & 0xFFU));
    for (uint32_t off = 0; off < 1000U; ++off) {
        if (ram_read_u8_off(c, 0x5000U + off) != (uint8_t)(off * 37U + 11U)) {
            fprintf(stderr, "memloop memcpy mismatch off=%u\n", off);
            exit(1);
        }
    }
    destroy_machine(m);
}

static void check_cbo_zero(void) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *m = create_machine(base, 1ULL << 20, 2U);
    assert(m != NULL);
    aerovm_cpu_t *c = m->harts[1];
    const uint64_t mem_off = 0x2000ULL;
    for (uint32_t off = 0x1F00U; off < 0x2100U; off += 4U) {
        ram_write_u32_off(c, off, 0xAAAAAAAAu);
    }
    const uint32_t cbo_zero_a5 = (0x004U << 20) | (5U << 15) | (2U << 12) | 0x0FU;
    ram_write_u32_off(c, 0, cbo_zero_a5);
    c->pc = base;
    c->privilege = RV_PRIV_M;
    c->satp = 0ULL;
    c->regs[5] = base + mem_off + 0x13ULL; /* block-alignment down */
    rv64_clint_live_t clint = {.jit_budget_base = 1};
    int64_t left = rv64_jit_run(c, 1, &clint);
    if (left != 0 || c->pc != base + 4ULL || c->regs[5] != base + mem_off + 0x13ULL) {
        fprintf(stderr, "cbo.zero control failed left=%" PRId64 " pc=%#" PRIx64 "\n", left, c->pc);
        exit(1);
    }
    for (uint32_t off = 0x1F00U; off < 0x2100U; off += 4U) {
        uint32_t v = ram_read_u32_off(c, off);
        bool in_block = (off >= mem_off) && (off < mem_off + 64U);
        uint32_t expect = in_block ? 0U : 0xAAAAAAAAu;
        if (v != expect) {
            fprintf(stderr, "cbo.zero memory mismatch off=%#" PRIx32 " got=%#" PRIx32 " expect=%#" PRIx32 "\n",
                    off, v, expect);
            exit(1);
        }
    }
    destroy_machine(m);
}

typedef struct {
    aerovm_cpu_t *hart;
    int64_t budget;
    int done;
    int64_t ret;
} qsbr_thread_arg_t;

static void *qsbr_jit_worker(void *arg) {
    qsbr_thread_arg_t *a = (qsbr_thread_arg_t *)arg;
    rv64_clint_live_t cl = { .jit_budget_base = a->budget };
    a->ret = rv64_jit_run(a->hart, a->budget, &cl);
    __atomic_store_n(&a->done, 1, __ATOMIC_RELEASE);
    return NULL;
}

/* Cross-hart QSBR reclaim test: a peer hart executes a long self-loop JIT
 * critical section while this hart flushes/reuses its TB code buffer. The
 * barrier must force the peer out of compiled code to a quiescent boundary
 * (RV_EXIT_FLAG_JIT_QSBR), wait for it, then safely reset TB descriptors/code
 * and clear the request. Also exercises the TB-pool-full eviction path. */
static void check_qsbr_reclaim(void) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *m = create_machine(base, 1ULL << 20, 2U);
    assert(m != NULL);
    aerovm_cpu_t *h0 = m->harts[0], *h1 = m->harts[1];

    /* h1: tight self-loop incrementing x1 and publishing it to RAM so the
     * parent can observe active execution while x1 stays JIT-pinned. */
    ram_write_u32_off(h1, 0x100U, t_enc_i(0x13, 1, 0, 1, 1)); /* addi x1,x1,1 */
    ram_write_u32_off(h1, 0x104U, enc_s(0x23, 2, 2, 1, 0));    /* sw x1,0(x2) */
    ram_write_u32_off(h1, 0x108U, enc_b(0x63, 0, 0, 0, (uint32_t)-8)); /* beq x0,x0,0x100 */
    ram_write_u32_off(h1, 0x2000U, 0U);
    /* h0: simple straight-line TB. */
    ram_write_u32_off(h0, 0x000U, t_enc_i(0x13, 2, 0, 2, 1));
    ram_write_u32_off(h0, 0x004U, t_enc_i(0x13, 3, 0, 3, 1));
    ram_write_u32_off(h0, 0x008U, 0x00000013u);

    for (uint32_t h = 0U; h < 2U; ++h) {
        aerovm_cpu_t *c = m->harts[h];
        c->pc = base + (h == 1U ? 0x100ULL : 0ULL);
        c->privilege = RV_PRIV_M;
        c->satp = 0ULL;
        c->mstatus = RV_DEFAULT_MSTATUS;
        c->res_valid = 0;
    }
    h0->regs[2] = 0; h0->regs[3] = 0;
    h1->regs[1] = 0;
    h1->regs[2] = base + 0x2000ULL;
    assert(rv64_jit_ensure_init(h0));
    rv64_clint_live_t c0 = {.jit_budget_base = 1};
    assert(rv64_jit_run(h0, 1, &c0) == 0);
    assert(h0->jit->tb_alloc_used >= 1U);

    /* 1) Explicit flush while h1 is actively executing compiled code. */
    qsbr_thread_arg_t arg = { .hart = h1, .budget = (1LL << 40), .done = 0 };
    pthread_t th;
    assert(pthread_create(&th, NULL, qsbr_jit_worker, &arg) == 0);
    int ready = 0;
    for (uint32_t i = 0U; i < 200000U; ++i) {
        if (__atomic_load_n(&h1->jit_in_run, __ATOMIC_ACQUIRE) != 0U &&
            ram_read_u32_off(h1, 0x2000U) != 0U) {
            ready = 1;
            break;
        }
        sched_yield();
    }
    assert(ready);
    rv64_jit_flush(h0);
    int peer_done = 0;
    for (uint32_t i = 0U; i < 200000U; ++i) {
        if (__atomic_load_n(&arg.done, __ATOMIC_ACQUIRE) != 0) {
            peer_done = 1;
            break;
        }
        sched_yield();
    }
    assert(peer_done);
    pthread_join(th, NULL);
    assert((__atomic_load_n(&h1->async_exit_flags, __ATOMIC_ACQUIRE) & RV_EXIT_FLAG_JIT_QSBR) == 0U);
    assert(__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) == 0U);
    assert(h0->jit->tb_alloc_used == 0U);
    assert(h0->jit->code_used == h0->jit->trampoline_end);
    assert(__atomic_load_n(&h1->regs[1], __ATOMIC_ACQUIRE) > 0ULL);

    /* Peer can safely execute again after reclamation. */
    h1->pc = base + 0x100ULL; h1->regs[1] = 0; h1->regs[2] = base + 0x2000ULL;
    ram_write_u32_off(h1, 0x2000U, 0U);
    rv64_clint_live_t c1 = {.jit_budget_base = 64};
    assert(rv64_jit_run(h1, 64, &c1) == 0);
    assert(__atomic_load_n(&h1->regs[1], __ATOMIC_ACQUIRE) > 0ULL);
    /* Flushed hart recompiles and runs correctly. */
    h0->pc = base; h0->regs[2] = 0; h0->regs[3] = 0;
    rv64_clint_live_t c0b = {.jit_budget_base = 2};
    assert(rv64_jit_run(h0, 2, &c0b) == 0);
    assert(h0->regs[2] == 1ULL && h0->regs[3] == 1ULL);
    assert(h0->jit->tb_alloc_used >= 1U);

    /* 2) Force TB-pool-full eviction path under a concurrent active peer. */
    h1->pc = base + 0x100ULL; h1->regs[1] = 0; h1->regs[2] = base + 0x2000ULL;
    ram_write_u32_off(h1, 0x2000U, 0U);
    qsbr_thread_arg_t arg2 = { .hart = h1, .budget = (1LL << 40), .done = 0 };
    pthread_t th2;
    assert(pthread_create(&th2, NULL, qsbr_jit_worker, &arg2) == 0);
    ready = 0;
    for (uint32_t i = 0U; i < 200000U; ++i) {
        if (__atomic_load_n(&h1->jit_in_run, __ATOMIC_ACQUIRE) != 0U &&
            ram_read_u32_off(h1, 0x2000U) != 0U) {
            ready = 1;
            break;
        }
        sched_yield();
    }
    assert(ready);
    ram_write_u32_off(h0, 0x020U, t_enc_i(0x13, 2, 0, 2, 1));
    h0->pc = base + 0x020ULL;
    h0->regs[2] = 0; h0->regs[3] = 0;
    h0->jit->tb_alloc_used = RV_JIT_MAX_TBS; /* force compile path pre-flush */
    rv64_clint_live_t c0c = {.jit_budget_base = 1};
    assert(rv64_jit_run(h0, 1, &c0c) == 0);
    peer_done = 0;
    for (uint32_t i = 0U; i < 200000U; ++i) {
        if (__atomic_load_n(&arg2.done, __ATOMIC_ACQUIRE) != 0) {
            peer_done = 1;
            break;
        }
        sched_yield();
    }
    assert(peer_done);
    pthread_join(th2, NULL);
    assert(__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) == 0U);
    assert((__atomic_load_n(&h1->async_exit_flags, __ATOMIC_ACQUIRE) & RV_EXIT_FLAG_JIT_QSBR) == 0U);
    assert(h0->jit->tb_alloc_used >= 1U && h0->jit->tb_alloc_used < RV_JIT_MAX_TBS);
    assert(h0->regs[2] == 1ULL);

    destroy_machine(m);
}



/* Verify Commit 4 optimizations across partial budgets against the C interpreter:
 * 1) Unified forward-branch fall-through tracing into a 2-condition while self-loop
 *    with 8 live Double-FP registers (XMM3..XMM10) + iter-0 early exit preserving
 *    mstatus.FS = INITIAL/CLEAN when no FP op executes.
 * 2) Contiguous same-base multi-load burst coalescing (`rd_last == base`, negative
 *    & positive offsets, unprefilled page refill, and cross-4K-page straddling struct).
 * 3) Hot-loop per-load-site SoftMMU `(tag, addend)` page cache (register-backed &
 *    L1-stack-backed slots, forward/backward striding, and unaligned page crossing). */
static void check_commit4_tracing_and_loads(void) {
    const uint64_t base = 0x80000000ULL, size = 1ULL << 20;
    const unsigned budgets[] = {1, 2, 3, 5, 7, 13, 97};

    /* (1) Traced 2-condition FP64 loop: iter-0 exit (mode=0), mid-TB exit (mode=1),
     *     and back-edge exit (mode=2), pinning 8 Double-FP registers f8..f15. */
    for (unsigned mode = 0; mode < 3; ++mode) {
        aerovm_vm_core_t *rm = create_machine(base, size, 1U);
        aerovm_vm_core_t *jm = create_machine(base, size, 1U);
        assert(rm && jm);
        aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];
        /* fadd.d rd, rs1, rs2 (rm=RNE=000): funct7=0x01, opcode=0x53 */
        /* fmul.d rd, rs1, rs2 (rm=RNE=000): funct7=0x09, opcode=0x53 */
        const uint32_t prog[] = {
            enc_b(0x63, 0, 5, 6, 48u),              /* 00: beq x5, x6, +48 -> idx 12 (exit) */
            enc_r(0x53,  8, 0,  8,  9, 0x01),       /* 04: fadd.d f8,  f8,  f9  */
            enc_r(0x53,  9, 0,  9, 10, 0x09),       /* 08: fmul.d f9,  f9,  f10 */
            enc_r(0x53, 10, 0, 10, 11, 0x01),       /* 0c: fadd.d f10, f10, f11 */
            enc_r(0x53, 11, 0, 11, 12, 0x09),       /* 10: fmul.d f11, f11, f12 */
            enc_r(0x53, 12, 0, 12, 13, 0x01),       /* 14: fadd.d f12, f12, f13 */
            enc_r(0x53, 13, 0, 13, 14, 0x09),       /* 18: fmul.d f13, f13, f14 */
            enc_r(0x53, 14, 0, 14, 15, 0x01),       /* 1c: fadd.d f14, f14, f15 */
            enc_r(0x53, 15, 0, 15,  8, 0x01),       /* 20: fadd.d f15, f15, f8  */
            t_enc_i(0x13, 5, 0, 5, 1),              /* 24: addi x5, x5, 1       */
            t_enc_i(0x13, 7, 0, 7, -1),             /* 28: addi x7, x7, -1      */
            enc_b(0x63, 1, 7, 0, (uint32_t)-44),    /* 2c: bne x7, x0, -44 -> idx 0 */
            t_enc_i(0x13, 10, 0, 5, 100),           /* 30: addi x10, x5, 100    */
            enc_b(0x63, 0, 0, 0, 0u),               /* 34: beq x0, x0, .        */
        };
        const unsigned n = sizeof(prog) / sizeof(prog[0]);
        for (unsigned i = 0; i < n; ++i) {
            ram_write_u32_off(ref, i * 4U, prog[i]);
            ram_write_u32_off(jit, i * 4U, prog[i]);
        }
        for (unsigned g = 0; g < 32; ++g) {
            ref->regs[g] = jit->regs[g] = 0;
            /* Deterministic finite IEEE-754 doubles (1.0 + g * 0.0625) */
            double dv = 1.0 + (double)g * 0.0625;
            uint64_t bits = 0;
            memcpy(&bits, &dv, sizeof(bits));
            ref->fregs[g] = jit->fregs[g] = bits;
        }
        ref->mstatus = jit->mstatus = RV_DEFAULT_MSTATUS | RV_MSTATUS_FS_INITIAL;
        ref->fcsr = jit->fcsr = 0;
        ref->pc = jit->pc = base;
        if (mode == 0) {
            /* Iter-0 forward branch exit: mstatus.FS MUST stay INITIAL (no FP executed)! */
            ref->regs[5] = jit->regs[5] = 7;
            ref->regs[6] = jit->regs[6] = 7;
            ref->regs[7] = jit->regs[7] = 10;
        } else if (mode == 1) {
            /* Runs 8 full FP64 iterations, then exits via mid-TB forward branch */
            ref->regs[5] = jit->regs[5] = 0;
            ref->regs[6] = jit->regs[6] = 8;
            ref->regs[7] = jit->regs[7] = 20;
        } else {
            /* Runs 9 full FP64 iterations, then exits via back-edge bne */
            ref->regs[5] = jit->regs[5] = 0;
            ref->regs[6] = jit->regs[6] = 25;
            ref->regs[7] = jit->regs[7] = 9;
        }
        unsigned done = 0, bi = 0;
        while (done < 180) {
            unsigned budget = budgets[bi++ % 7];
            if (budget > 180 - done) budget = 180 - done;
            for (unsigned j = 0; j < budget; ++j) {
                uint64_t off = (ref->pc - base) / 4ULL;
                uint32_t insn = off < n ? prog[off] : 0x00000013u;
                uint64_t npc, tc, tv;
                int rc = execute_insn32(ref, insn, 4, &npc, &tc, &tv);
                assert(rc == STEP_OK);
                ref->pc = npc;
            }
            rv64_clint_live_t clint = {.jit_budget_base = (int64_t)budget};
            int64_t left = rv64_jit_run(jit, (int64_t)budget, &clint);
            if (left || jit->pc != ref->pc || jit->mstatus != ref->mstatus ||
                jit->fcsr != ref->fcsr ||
                memcmp(ref->regs, jit->regs, sizeof(ref->regs)) ||
                memcmp(ref->fregs, jit->fregs, sizeof(ref->fregs))) {
                fprintf(stderr, "commit4_fp_trace mode=%u FAIL step=%u budget=%u left=%" PRId64
                        " pc=%#" PRIx64 "/%#" PRIx64 " mstatus=%#" PRIx64 "/%#" PRIx64
                        " fcsr=%x/%x\n",
                        mode, done, budget, left, ref->pc, jit->pc,
                        ref->mstatus, jit->mstatus, ref->fcsr, jit->fcsr);
                exit(1);
            }
            done += budget;
        }
        destroy_machine(jm);
        destroy_machine(rm);
    }

    /* (2) Coalesced same-base multi-load burst + cross-page straddling struct +
     *     hot-loop per-site SoftMMU page cache (3 strided bases across page boundaries). */
    {
        aerovm_vm_core_t *rm = create_machine(base, size, 1U);
        aerovm_vm_core_t *jm = create_machine(base, size, 1U);
        assert(rm && jm);
        aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];

        /* Populate 4 pages (0x1000..0x4FFF) with deterministic non-zero bytes */
        for (unsigned off = 0x1000; off < 0x5000; ++off) {
            uint8_t b = (uint8_t)((off * 73U + (off >> 6) * 29U + 0x5AU) & 0xFFU);
            ram_write_u8_off(ref, off, b);
            ram_write_u8_off(jit, off, b);
        }
        /* Build a 3-node circular linked list for same-base burst `a7` (x17):
         * Node 0 at +0x1040 (same page), Node 1 at +0x1FF8 (straddles 0x1FFF->0x2007!),
         * Node 2 at +0x3020 (distinct unprefilled page), back to Node 0!
         * Layout relative to node ptr `p`: [-4]=i32, [+0]=next_ptr(u64), [+8]=u32, [+12]=i16 */
        const uint64_t n0 = base + 0x1040ULL;
        const uint64_t n1 = base + 0x1FF8ULL;
        const uint64_t n2 = base + 0x3020ULL;
        ram_write_u64_off(ref, 0x1040, n1); ram_write_u64_off(jit, 0x1040, n1);
        ram_write_u64_off(ref, 0x1FF8, n2); ram_write_u64_off(jit, 0x1FF8, n2);
        ram_write_u64_off(ref, 0x3020, n0); ram_write_u64_off(jit, 0x3020, n0);

        const uint32_t prog[] = {
            /* Burst on x17 (`lw`, `lwu`, `lh`, `ld x17,0(x17)` where last load clobbers base!): */
            t_enc_i(0x03, 11, 2, 17, -4),           /* lw  x11, -4(x17) */
            t_enc_i(0x03, 12, 6, 17,  8),           /* lwu x12,  8(x17) */
            t_enc_i(0x03, 13, 1, 17, 12),           /* lh  x13, 12(x17) */
            t_enc_i(0x03, 17, 3, 17,  0),           /* ld  x17,  0(x17) (clobbers base -> terminates burst) */
            /* 3 strided non-clobbered bases (x6 forward +129, x7 backward -67, x8 unaligned +37): */
            t_enc_i(0x03, 14, 2,  6,  0),           /* lw  x14,  0(x6)  (cache slot 0) */
            t_enc_i(0x03, 15, 3,  7,  0),           /* ld  x15,  0(x7)  (cache slot 1, crosses 4K boundary) */
            t_enc_i(0x03, 16, 4,  8,  3),           /* lbu x16,  3(x8)  (cache slot 2) */
            /* Mix all loaded values into accumulator x9 */
            t_enc_r(0x33,  9, 0,  9, 11, 0x00),
            t_enc_r(0x33,  9, 4,  9, 12, 0x00),
            t_enc_r(0x33,  9, 0,  9, 13, 0x00),
            t_enc_r(0x33,  9, 4,  9, 14, 0x00),
            t_enc_r(0x33,  9, 0,  9, 15, 0x00),
            t_enc_r(0x33,  9, 4,  9, 16, 0x00),
            /* Advance strided pointers across page boundaries */
            t_enc_i(0x13,  6, 0,  6,  129),
            t_enc_i(0x13,  7, 0,  7,  -67),
            t_enc_i(0x13,  8, 0,  8,   37),
            t_enc_i(0x13,  5, 0,  5,   -1),
            enc_b(0x63, 1, 5, 0, (uint32_t)-68),    /* bne x5, x0, loop */
            enc_b(0x63, 0, 0, 0, 0u),
        };
        const unsigned n = sizeof(prog) / sizeof(prog[0]);
        for (unsigned i = 0; i < n; ++i) {
            ram_write_u32_off(ref, i * 4U, prog[i]);
            ram_write_u32_off(jit, i * 4U, prog[i]);
        }
        for (unsigned g = 0; g < 32; ++g) ref->regs[g] = jit->regs[g] = 0;
        ref->regs[5]  = jit->regs[5]  = 45;                 /* 45 iterations -> crosses multiple 4K pages */
        ref->regs[6]  = jit->regs[6]  = base + 0x1E00ULL;   /* crosses 0x2000 & 0x3000 */
        ref->regs[7]  = jit->regs[7]  = base + 0x3103ULL;   /* unaligned backward across 0x3000 & 0x2000 */
        ref->regs[8]  = jit->regs[8]  = base + 0x2FD0ULL;   /* crosses 0x3000 */
        ref->regs[17] = jit->regs[17] = n0;
        ref->pc = jit->pc = base;

        unsigned done = 0, bi = 0;
        while (done < 900) {
            unsigned budget = budgets[bi++ % 7];
            if (budget > 900 - done) budget = 900 - done;
            for (unsigned j = 0; j < budget; ++j) {
                uint64_t off = (ref->pc - base) / 4ULL;
                uint32_t insn = off < n ? prog[off] : 0x00000013u;
                uint64_t npc, tc, tv;
                int rc = execute_insn32(ref, insn, 4, &npc, &tc, &tv);
                assert(rc == STEP_OK);
                ref->pc = npc;
            }
            rv64_clint_live_t clint = {.jit_budget_base = (int64_t)budget};
            int64_t left = rv64_jit_run(jit, (int64_t)budget, &clint);
            if (left || jit->pc != ref->pc || memcmp(ref->regs, jit->regs, sizeof(ref->regs))) {
                fprintf(stderr, "commit4_burst_and_cache FAIL step=%u budget=%u left=%" PRId64
                        " pc=%#" PRIx64 "/%#" PRIx64 "\n",
                        done, budget, left, ref->pc, jit->pc);
                for (unsigned g = 0; g < 32; ++g)
                    if (ref->regs[g] != jit->regs[g])
                        fprintf(stderr, "x%u=%#" PRIx64 "/%#" PRIx64 "\n", g, ref->regs[g], jit->regs[g]);
                exit(1);
            }
            done += budget;
        }
        destroy_machine(jm);
        destroy_machine(rm);
    }
}

static void check_pass15_superops(aerovm_vm_core_t *m) {
    /* 1. Non-adjacent 32/64-bit rotates (both dead-temp skip=1 and live-temp skip=2),
     *    plus SRAI+SLLI anti-rotate guard (must NOT falsely fold SRAI into ROR!). */
    const uint32_t prog_rot[] = {
        /* 64-bit non-adjacent rotate with dead shift temps (skip=1,1) */
        t_enc_shift(false, 6, 1, 5, 19, false),    /* slli x6, x5, 19 */
        t_enc_i(0x13, 10, 0, 10, 7),               /* intervening pure ALU */
        t_enc_shift(false, 7, 5, 5, 45, false),    /* srli x7, x5, 45 */
        t_enc_i(0x13, 11, 4, 11, 0x55),            /* intervening pure ALU */
        t_enc_r(0x33, 8, 6, 6, 7, 0x00),           /* or x8, x6, x7 -> ROR64(x5,45) */
        t_enc_i(0x13, 6, 0, 0, 1),                 /* kill x6 */
        t_enc_i(0x13, 7, 0, 0, 2),                 /* kill x7 */
        /* 32-bit non-adjacent rotate where one shift temp remains live (skip=2) */
        t_enc_shift(true, 12, 5, 9, 11, false),    /* srliw x12, x9, 11 (live later!) */
        t_enc_shift(true, 13, 1, 9, 21, false),    /* slliw x13, x9, 21 (dead) */
        t_enc_r(0x3b, 14, 0, 12, 13, 0x00),        /* addw x14, x12, x13 -> ROR32(x9,11) */
        t_enc_i(0x13, 13, 0, 0, 3),                /* kill x13 while x12 stays live! */
        /* Anti-rotate: SRAIW + SLLIW must NOT become ROR32 when sign bit is 1 */
        t_enc_shift(true, 15, 5, 9, 7, true),      /* sraiw x15, x9, 7 */
        t_enc_shift(true, 16, 1, 9, 25, false),    /* slliw x16, x9, 25 */
        t_enc_r(0x3b, 15, 0, 15, 16, 0x00),        /* addw x15, x15, x16 */
        t_enc_i(0x13, 16, 0, 0, 0),                /* kill x16 */
    };
    check_directed(m, "pass15_rotates", prog_rot, sizeof(prog_rot) / sizeof(prog_rot[0]));

    /* 2. Negated-temp logical combines (ANDN/BIC via BMI1, ORN, XNOR) across pure ALU. */
    const uint32_t prog_not[] = {
        t_enc_i(0x13, 6, 4, 5, -1),                /* xori x6, x5, -1 (not x6, x5) */
        t_enc_i(0x13, 20, 0, 20, 13),              /* intervening ALU */
        t_enc_r(0x33, 7, 7, 8, 6, 0x00),           /* and x7, x8, x6 -> ANDN/BIC */
        t_enc_i(0x13, 6, 0, 0, 0),                 /* kill x6 */
        t_enc_i(0x13, 9, 4, 10, -1),               /* not x9, x10 */
        t_enc_r(0x33, 11, 6, 9, 12, 0x00),         /* or x11, x9, x12 -> ORN */
        t_enc_i(0x13, 9, 0, 0, 0),                 /* kill x9 */
        t_enc_i(0x13, 13, 4, 14, -1),              /* not x13, x14 */
        t_enc_r(0x33, 15, 4, 16, 13, 0x00),        /* xor x15, x16, x13 -> XNOR */
        t_enc_i(0x13, 13, 0, 0, 0),                /* kill x13 */
    };
    check_directed(m, "pass15_not_combines", prog_not, sizeof(prog_not) / sizeof(prog_not[0]));

    /* 3. Zero-extended 32-bit scaled address fusion (k = 0, 1, 2, 3, 4) with negative *W idx. */
    const uint32_t prog_addr[] = {
        t_enc_i(0x1b, 6, 0, 5, -17),               /* addiw x6, x5, -17 (negative upper32!) */
        t_enc_shift(false, 7, 1, 6, 32, false),    /* slli x7, x6, 32 */
        t_enc_shift(false, 7, 5, 7, 30, false),    /* srli x7, x7, 30 (k=2 -> *4) */
        t_enc_r(0x33, 8, 0, 9, 7, 0x00),           /* add x8, x9, x7 -> LEA [x9 + zext32(x6)*4] */
        t_enc_i(0x13, 7, 0, 0, 0),                 /* kill x7 */
        t_enc_i(0x13, 6, 0, 0, 0),                 /* kill x6 (tests omit_ext propagation!) */
        /* k=3 (*8) and k=4 (*16: fused on A64, unfused fallback on x64) */
        t_enc_shift(false, 10, 1, 11, 32, false),
        t_enc_shift(false, 10, 5, 10, 29, false),  /* k=3 */
        t_enc_r(0x33, 12, 0, 13, 10, 0x00),
        t_enc_i(0x13, 10, 0, 0, 0),
        t_enc_shift(false, 14, 1, 11, 32, false),
        t_enc_shift(false, 14, 5, 14, 28, false),  /* k=4 */
        t_enc_r(0x33, 15, 0, 13, 14, 0x00),
        t_enc_i(0x13, 14, 0, 0, 0),
    };
    check_directed(m, "pass15_addr_zext", prog_addr, sizeof(prog_addr) / sizeof(prog_addr[0]));

    /* 4. Bitfield extract (SRLI/SRAIW + ANDI mask) & arbitrary-width ext (w=5,13,24,31,8,16,32). */
    const uint32_t prog_bf_ext[] = {
        t_enc_shift(false, 6, 5, 5, 13, false),    /* srli x6, x5, 13 */
        t_enc_i(0x13, 21, 0, 21, 1),               /* intervening ALU */
        t_enc_i(0x13, 7, 7, 6, 0x3ff),             /* andi x7, x6, 0x3ff (10-bit extract) */
        t_enc_i(0x13, 6, 0, 0, 0),                 /* kill x6 */
        t_enc_shift(true, 8, 5, 9, 7, true),       /* sraiw x8, x9, 7 */
        t_enc_i(0x13, 10, 7, 8, 0x7f),             /* andi x10, x8, 0x7f (7-bit extract) */
        t_enc_i(0x13, 8, 0, 0, 0),                 /* kill x8 */
        /* Arbitrary-width zero-extension (w=13 and w=24 and w=31) */
        t_enc_shift(false, 11, 1, 12, 51, false),  /* slli x11, x12, 51 */
        t_enc_shift(false, 13, 5, 11, 51, false),  /* srli x13, x11, 51 -> zext 13-bit */
        t_enc_i(0x13, 11, 0, 0, 0),
        t_enc_shift(false, 14, 1, 12, 40, false),  /* slli x14, x12, 40 */
        t_enc_shift(false, 15, 5, 14, 40, false),  /* srli x15, x14, 40 -> zext 24-bit */
        t_enc_i(0x13, 14, 0, 0, 0),
        t_enc_shift(true, 16, 1, 12, 1, false),    /* slliw x16, x12, 1 */
        t_enc_shift(true, 16, 5, 16, 1, false),    /* srliw x16, x16, 1 -> zext 31-bit */
    };
    check_directed(m, "pass15_bf_and_ext", prog_bf_ext, sizeof(prog_bf_ext) / sizeof(prog_bf_ext[0]));

    /* 5. Upper32 narrow 64-bit propagation (CRC32-like *W -> 64-bit XOR/AND/ADD/MUL -> *W sink). */
    const uint32_t prog_upper32[] = {
        t_enc_i(0x1b, 6, 0, 5, -1),                /* addiw x6, x5, -1 */
        t_enc_r(0x3b, 7, 0, 0, 6, 0x20),           /* subw x7, x0, x6 (negw) */
        t_enc_shift(true, 8, 5, 6, 1, false),      /* srliw x8, x6, 1 */
        t_enc_r(0x33, 9, 7, 7, 10, 0x00),          /* 64-bit and x9, x7, x10 */
        t_enc_r(0x33, 9, 4, 9, 8, 0x00),           /* 64-bit xor x9, x9, x8 */
        t_enc_r(0x33, 9, 0, 9, 11, 0x01),          /* 64-bit mul x9, x9, x11 */
        t_enc_i(0x1b, 9, 0, 9, 0),                 /* sext.w x9, x9 (low32 sink!) */
        t_enc_i(0x13, 6, 0, 0, 0),                 /* kill x6..x8 so upper32 was truly dead */
        t_enc_i(0x13, 7, 0, 0, 0),
        t_enc_i(0x13, 8, 0, 0, 0),
    };
    check_directed(m, "pass15_upper32_narrow", prog_upper32, sizeof(prog_upper32) / sizeof(prog_upper32[0]));
}


static bool test_custom0_handler(aerovm_machine_t *vm, uint32_t hart_id,
                                 uint32_t insn, void *user, uint64_t *io_next_pc) {
    (void)io_next_pc;
    uint32_t *calls = (uint32_t *)user;
    if (calls) (*calls)++;
    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    if (f3 != 0U) return false;
    aerovm_cpu_t *c = vm->m->harts[hart_id];
    uint64_t a = c->regs[rs1];
    uint64_t b = c->regs[rs2];
    if (rd != 0U) {
        c->regs[rd] = (a * 3ULL) ^ (b + 0x9E3779B97F4A7C15ULL);
    }
    return true;
}

static bool test_custom_csr_read(aerovm_machine_t *vm, uint32_t hart_id,
                                 uint32_t csr, int priv, void *user, uint64_t *out_value) {
    (void)vm;
    (void)hart_id;
    (void)priv;
    uint64_t *reg = (uint64_t *)user;
    if (csr != 0x800U) return false;
    *out_value = *reg;
    return true;
}

static bool test_custom_csr_write(aerovm_machine_t *vm, uint32_t hart_id,
                                  uint32_t csr, int priv, uint64_t value, void *user) {
    (void)vm;
    (void)hart_id;
    (void)priv;
    uint64_t *reg = (uint64_t *)user;
    if (csr != 0x800U) return false;
    *reg = (value & 0xFFFFFFFFULL) | 0xCAFE000000000000ULL;
    return true;
}


static void check_commit9_bottleneck_optimizations(void) {
    const uint64_t base = 0x80000000ULL;
    aerovm_vm_core_t *rm = create_machine(base, 4ULL << 20, 1U);
    aerovm_vm_core_t *jm = create_machine(base, 4ULL << 20, 1U);
    assert(rm != NULL && jm != NULL);
    aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];
    assert(rv64_jit_is_active(jit));

    /* (A) In-place 32-bit word (0x1B / 0x3B) GPR aliasing & bit-31-zero omit_ext parity:
     *     Tests rd==rs1, rd==rs2, rd==rs1==rs2 on pinned & unpinned registers,
     *     SRLIW shamt=0 (bit 31 = 1 -> MUST sign-extend!) vs shamt>=1 (bit 31 = 0 -> omit_ext)
     *     consumed directly by 64-bit SLTU/SRLI/ADD, NEGW, MULW, RORIW, CLZW/CTZW/CPOPW. */
    const uint32_t word_prog[] = {
        t_enc_i(0x1b, 10, 0, 10, -17),                 /* addiw a0, a0, -17 (rd==rs1 pinned) */
        t_enc_shift(true, 11, 5, 11, 0, false),        /* srliw a1, a1, 0  (bit31=1 -> sign-ext!) */
        t_enc_shift(false, 12, 5, 11, 33, false),      /* srli  a2, a1, 33 (64-bit consumer of upper32!) */
        t_enc_shift(true, 13, 5, 13, 1, false),        /* srliw a3, a3, 1  (bit31=0 -> omit_ext!) */
        t_enc_shift(false, 14, 5, 13, 31, false),      /* srli  a4, a3, 31 (must be 0!) */
        t_enc_shift(true, 15, 5, 15, 7, true),         /* sraiw a5, a5, 7  (rd==rs1) */
        t_enc_shift(true,  8, 1,  8, 5, false),        /* slliw s0, s0, 5  (rd==rs1) */
        enc_r(0x3b,  9, 0,  0,  9, 0x20),              /* negw  s1, s1     (subw s1, x0, s1: rd==rs2!) */
        enc_r(0x3b, 10, 0, 11, 10, 0x20),              /* subw  a0, a1, a0 (rd==rs2!) */
        enc_r(0x3b, 11, 0, 11, 11, 0x00),              /* addw  a1, a1, a1 (rd==rs1==rs2!) */
        enc_r(0x3b, 12, 0, 13, 12, 0x01),              /* mulw  a2, a3, a2 (rd==rs2!) */
        enc_r(0x3b, 13, 0, 13, 13, 0x01),              /* mulw  a3, a3, a3 (rd==rs1==rs2!) */
        enc_r(0x3b, 14, 1, 15, 14, 0x00),              /* sllw  a4, a5, a4 (rd==rs2!) */
        enc_r(0x3b, 15, 5,  8, 15, 0x20),              /* sraw  a5, s0, a5 (rd==rs2!) */
        (0x30U << 25) | (13U << 20) | (8U << 15) | (5U << 12) | (8U << 7) | 0x1BU, /* roriw s0, s0, 13 */
        (0x600U << 20) | (10U << 15) | (1U << 12) | (16U << 7) | 0x1BU,            /* clzw  a6, a0 */
        (0x601U << 20) | (10U << 15) | (1U << 12) | (17U << 7) | 0x1BU,            /* ctzw  a7, a0 */
        (0x602U << 20) | (10U << 15) | (1U << 12) | (18U << 7) | 0x1BU,            /* cpopw s2, a0 */
        enc_r(0x33, 19, 3, 16, 11, 0x00),              /* sltu  s3, a6, a1 (64-bit consumer of clzw & addw) */
    };
    const unsigned wn = (unsigned)(sizeof(word_prog) / sizeof(word_prog[0]));
    for (unsigned trial = 0; trial < 64; ++trial) {
        for (unsigned g = 1; g < 32; ++g) {
            uint64_t v = random64();
            if ((g + trial) % 3U == 0U) v |= 0x80000000ULL;
            if ((g + trial) % 5U == 0U) v |= 0xFFFFFFFF00000000ULL;
            ref->regs[g] = jit->regs[g] = v;
        }
        ref->pc = jit->pc = base;
        for (unsigned i = 0; i < wn; ++i) {
            ram_write_u32_off(ref, i * 4U, word_prog[i]);
            ram_write_u32_off(jit, i * 4U, word_prog[i]);
        }
        rv64_jit_flush(jit);
        for (unsigned i = 0; i < wn; ++i) {
            uint64_t npc = 0, tc = 0, tv = 0;
            assert(execute_insn32(ref, word_prog[i], 4, &npc, &tc, &tv) == STEP_OK);
            ref->pc = npc;
        }
        rv64_clint_live_t cl = { .jit_budget_base = (int64_t)wn };
        assert(rv64_jit_run(jit, (int64_t)wn, &cl) == 0);
        assert(ref->pc == jit->pc);
        assert(memcmp(ref->regs, jit->regs, sizeof(ref->regs)) == 0);
    }

    /* (B) Hot-loop 1-branch SoftMMU load & store site cache across aligned, unaligned,
     *     and cross-4K-page straddling addresses + LR.W/SC.W reservation invalidation
     *     when a cached hot-loop store overwrites the reserved address! */
    for (uint32_t off = 0x10000U; off < 0x18000U; off += 4U) {
        uint32_t init_v = 0x13579BDFU ^ (off * 2654435761U);
        ram_write_u32_off(ref, off, init_v);
        ram_write_u32_off(jit, off, init_v);
    }
    const uint32_t lr_w_x20_x18 = (0x02U << 27) | (2U << 12) | (18U << 15) | (20U << 7) | 0x2FU;
    const uint32_t sc_w_x21_x19_x18 = (0x03U << 27) | (19U << 20) | (18U << 15) | (2U << 12) | (21U << 7) | 0x2FU;
    const uint32_t loop_prog[] = {
        /* 0x00: take LR.W reservation on 0(x18) before entering the cached-store loop */
        lr_w_x20_x18,
        /* 0x04: hot self-loop reading unaligned/cross-page & storing 32-bit/64-bit across pages */
        t_enc_i(0x03, 11, 2,  6,  0),                  /* lw  x11, 0(x6)  (straddles 4K boundary on odd steps!) */
        t_enc_i(0x03, 12, 3,  7,  0),                  /* ld  x12, 0(x7)  (straddles 4K boundary!) */
        t_enc_r(0x33, 11, 4, 11,  5, 0x00),            /* xor x11, x11, x5 */
        t_enc_r(0x33, 12, 0, 12, 11, 0x00),            /* add x12, x12, x11 */
        enc_s(0x23, 2,  8, 11,  0),                    /* sw  x11, 0(x8)  (cached loop store: hits x18 & crosses 4K!) */
        enc_s(0x23, 3,  9, 12,  0),                    /* sd  x12, 0(x9)  (cached loop store: unaligned & crosses 4K!) */
        t_enc_i(0x13,  6, 0,  6,  3),                  /* stride +3 (unaligned + page-crossing) */
        t_enc_i(0x13,  7, 0,  7,  5),                  /* stride +5 (unaligned + page-crossing) */
        t_enc_i(0x13,  8, 0,  8,  4),                  /* stride +4 (aligned -> hits cached fast store path, hits x18!) */
        t_enc_i(0x13,  9, 0,  9,  7),                  /* stride +7 (alternates aligned/unaligned + crosses 4K!) */
        t_enc_i(0x13,  5, 0,  5, -1),                  /* addi x5, x5, -1 */
        enc_b(0x63, 1, 5, 0, (uint32_t)-44),           /* bne  x5, x0, 0x04 */
        /* 0x34: attempt SC.W to 0(x18) — MUST fail (x21 == 1) because cached sw touched 0(x18)! */
        sc_w_x21_x19_x18,
        0x0000006FU,
    };
    const unsigned ln = (unsigned)(sizeof(loop_prog) / sizeof(loop_prog[0]));
    for (unsigned i = 0; i < ln; ++i) {
        ram_write_u32_off(ref, 0x200U + i * 4U, loop_prog[i]);
        ram_write_u32_off(jit, 0x200U + i * 4U, loop_prog[i]);
    }
    rv64_jit_flush(jit);
    for (unsigned g = 0; g < 32; ++g) ref->regs[g] = jit->regs[g] = 0ULL;
    ref->privilege = jit->privilege = RV_PRIV_M;
    ref->satp = jit->satp = 0ULL;
    ref->res_valid = jit->res_valid = 0U;
    ref->pc = jit->pc = base + 0x200ULL;
    ref->regs[5]  = jit->regs[5]  = 80ULL;
    ref->regs[6]  = jit->regs[6]  = base + 0x10FA1ULL;
    ref->regs[7]  = jit->regs[7]  = base + 0x11F93ULL;
    ref->regs[8]  = jit->regs[8]  = base + 0x13FC0ULL; /* crosses 0x14000 & hits x18 at +0x13FD0! */
    ref->regs[9]  = jit->regs[9]  = base + 0x15FA0ULL; /* crosses 0x16000! */
    ref->regs[18] = jit->regs[18] = base + 0x13FD0ULL;
    ref->regs[19] = jit->regs[19] = 0xCAFEBABEULL;

    const unsigned total_loop_steps = 1U + 80U * 12U + 1U;
    for (unsigned s = 0; s < total_loop_steps; ++s) {
        uint32_t insn = ram_read_u32_off(ref, (uint32_t)(ref->pc - base));
        uint64_t npc = 0, tc = 0, tv = 0;
        assert(execute_insn32(ref, insn, 4, &npc, &tc, &tv) == STEP_OK);
        ref->pc = npc;
    }
    /* Execute JIT in slices to exercise both loop-entry and back-edge paths */
    int64_t rem_steps = (int64_t)total_loop_steps;
    const int64_t chunks[] = { 1, 37, 199, 500, 500 };
    for (unsigned ci = 0; rem_steps > 0; ++ci) {
        int64_t b = chunks[ci < 5U ? ci : 4U];
        if (b > rem_steps) b = rem_steps;
        rv64_clint_live_t cl = { .jit_budget_base = b };
        assert(rv64_jit_run(jit, b, &cl) == 0);
        rem_steps -= b;
    }
    assert(ref->pc == jit->pc);
    assert(jit->regs[21] == 1ULL && ref->regs[21] == 1ULL); /* SC.W MUST fail after cached store hit! */
    assert(memcmp(ref->regs, jit->regs, sizeof(ref->regs)) == 0);
    for (uint32_t off = 0x13F00U; off < 0x16400U; off += 4U) {
        assert(ram_read_u32_off(ref, off) == ram_read_u32_off(jit, off));
    }

    /* (C) L1-warm inline same-page chain patching + Sv39 VA-aliased cross-page jump
     *     (chain_l1_cross_off) + selective per-ASID SFENCE.VMA L1 preservation! */
    /* Map VA 0x40000000 AND alias VA 0x40002000 to the SAME physical code page ram+0x4000,
     * and VA 0x40001000 to physical code page ram+0x5000 under Sv39 ASID 9. */
    const uint64_t root_off = 0x300000ULL, l1_off = 0x301000ULL, l0_off = 0x302000ULL;
    for (uint32_t off = 0x300000U; off < 0x303000U; off += 8U) {
        ram_write_u64_off(jit, off, 0ULL);
    }
    ram_write_u64_off(jit, root_off + 1ULL * 8ULL, (((base + l1_off) >> 12) << 10) | 1ULL);
    ram_write_u64_off(jit, l1_off + 0ULL * 8ULL,   (((base + l0_off) >> 12) << 10) | 1ULL);
    /* VPN[0]=0 (0x40000000) -> base+0x4000 (R|X|V|A) */
    ram_write_u64_off(jit, l0_off + 0ULL * 8ULL,   (((base + 0x4000ULL) >> 12) << 10) | 0x4BULL);
    /* VPN[0]=1 (0x40001000) -> base+0x5000 (R|X|V|A) */
    ram_write_u64_off(jit, l0_off + 1ULL * 8ULL,   (((base + 0x5000ULL) >> 12) << 10) | 0x4BULL);
    /* VPN[0]=2 (0x40002000) -> ALSO base+0x4000 (VA alias -> forces RV_VA_PAGE_ALIASED / !can_cross!) */
    ram_write_u64_off(jit, l0_off + 2ULL * 8ULL,   (((base + 0x4000ULL) >> 12) << 10) | 0x4BULL);

    /* Code on base+0x4000:
     *   +0x00: addi x10, x10, 1; jal x0, +0x20 (same-page jump to +0x20)
     *   +0x20: addi x10, x10, 10; auipc x6, 1; jalr x0, x6, -32 -> jumps cross-page tocur_page + 0x1000!
     *          Wait: use direct cross-page JAL +0xFE0 from +0x20 -> cur_page + 0x1000! */
    ram_write_u32_off(jit, 0x4000U, t_enc_i(0x13, 10, 0, 10, 1));
    ram_write_u32_off(jit, 0x4004U, 0x01c0006FU); /* jal x0, +28 -> +0x20 */
    ram_write_u32_off(jit, 0x4020U, t_enc_i(0x13, 10, 0, 10, 10));
    /* jal x0, +0xFDC from +0x24 -> cur_page + 0x1000: imm = 0xFDC */
    {
        uint32_t imm = 0xFDCU;
        uint32_t jal_cross = (((imm >> 20) & 1U) << 31) |
                             (((imm >> 1) & 0x3FFU) << 21) |
                             (((imm >> 11) & 1U) << 20) |
                             (((imm >> 12) & 0xFFU) << 12) | 0x6FU;
        ram_write_u32_off(jit, 0x4024U, jal_cross);
    }
    /* Code on base+0x5000 (VA 0x40001000): addi x10, x10, 100; jal x0, 0 */
    ram_write_u32_off(jit, 0x5000U, t_enc_i(0x13, 10, 0, 10, 100));
    ram_write_u32_off(jit, 0x5004U, 0x0000006FU);
    /* If alias 0x40002024 jumps +0xFDC, it lands at VA 0x40003000! Map VPN[0]=3 -> base+0x6000! */
    ram_write_u64_off(jit, l0_off + 3ULL * 8ULL, (((base + 0x6000ULL) >> 12) << 10) | 0x4BULL);
    ram_write_u32_off(jit, 0x6000U, t_enc_i(0x13, 10, 0, 10, 500));
    ram_write_u32_off(jit, 0x6004U, 0x0000006FU);

    rv64_jit_flush(jit);
    rv64_tlb_flush_all(jit);
    jit->privilege = RV_PRIV_S;
    jit->mstatus = RV_DEFAULT_MSTATUS;
    jit->satp = (8ULL << 60) | (9ULL << 44) | ((base + root_off) >> 12);

    /* Pre-warm target +0x20 into L1 first so +0x00 -> +0x20 hits inline chain_exit_same_off! */
    jit->regs[10] = 0ULL;
    jit->pc = 0x40000020ULL;
    {
        rv64_clint_live_t cl = { .jit_budget_base = 2 };
        assert(rv64_jit_run(jit, 2, &cl) == 0);
        assert(jit->pc == 0x40001000ULL && jit->regs[10] == 10ULL);
    }
    /* Now execute from 0x40000000 (hits L1-warm +0x20 inline!) AND from alias 0x40002000:
     * If cross-page chain were unsafely patched on physical page 0x4000, 0x40002024 would
     * wrongly jump to 0x5000 (+100) instead of 0x6000 (+500)! With alias unlinking +
     * chain_l1_cross_off, BOTH 0x40000000 (+111) and 0x40002000 (+511) must be 100% exact! */
    for (int round = 0; round < 4; ++round) {
        jit->regs[10] = 0ULL;
        jit->pc = 0x40000000ULL;
        rv64_clint_live_t cl1 = { .jit_budget_base = 5 };
        assert(rv64_jit_run(jit, 5, &cl1) == 0);
        assert(jit->regs[10] == 111ULL && jit->pc == 0x40001004ULL);

        jit->regs[10] = 0ULL;
        jit->pc = 0x40002000ULL;
        rv64_clint_live_t cl2 = { .jit_budget_base = 5 };
        assert(rv64_jit_run(jit, 5, &cl2) == 0);
        assert(jit->regs[10] == 511ULL && jit->pc == 0x40003004ULL);
    }
    /* Verify flushing a DIFFERENT ASID (ASID 12) preserves ASID 9's va_gen! */
    uint64_t gen_before = jit->jit->va_gen;
    jit->regs[5] = 12ULL;
    jit->jit_sfence_pending = (uint8_t)((5U << 2) | 1U);
    {
        jit->pc = 0x40001004ULL;
        rv64_clint_live_t cl3 = { .jit_budget_base = 1 };
        assert(rv64_jit_run(jit, 1, &cl3) == 0);
    }
    assert(jit->jit->va_gen == gen_before);
    /* Verify data-page SFENCE.VMA at same 16 MiB modulo (0x41000000) ALSO preserves va_gen! */
    jit->jit_sfence_va = 0x41000000ULL;
    jit->jit_sfence_pending = 2U;
    {
        jit->pc = 0x40001004ULL;
        rv64_clint_live_t cl4 = { .jit_budget_base = 1 };
        assert(rv64_jit_run(jit, 1, &cl4) == 0);
    }
    assert(jit->jit->va_gen == gen_before);

    destroy_machine(jm);
    destroy_machine(rm);
}

static void check_isa_zicond_and_custom_parity(void) {
    const uint64_t base = 0x80000000ULL;
    aerovm_machine_t *vm = aerovm_create(base, 1ULL << 20, 2U);
    assert(vm != NULL);
    aerovm_vm_core_t *m = vm->m;
    aerovm_cpu_t *ref = m->harts[0];
    aerovm_cpu_t *jit = m->harts[1];
    ref->jit_enabled = 0;
    jit->jit_enabled = 1;
    assert(rv64_jit_is_active(jit));

    aerovm_clint_t clint_api;
    memset(&clint_api, 0, sizeof(clint_api));
    clint_api.mtimecmp = ~0ULL;
    clint_api.stimecmp = ~0ULL;
    aerovm_slice_result_t sr_ref, sr_jit;

    /* 1. Zicond (czero.eqz / czero.nez) differential parity */
    assert(aerovm_set_cpu_profile(vm, "max"));
    ref->jit_enabled = 0;
    jit->jit_enabled = 1;

    const uint32_t zicond_prog[] = {
        t_enc_i(0x13, 5, 0, 0, 123),                 /* li x5, 123 */
        t_enc_i(0x13, 6, 0, 0, 0),                   /* li x6, 0 */
        t_enc_i(0x13, 7, 0, 0, 9),                   /* li x7, 9 */
        enc_r(0x33, 8,  5, 5, 6, 0x07),              /* czero.eqz x8, x5, x6 -> 0 */
        enc_r(0x33, 9,  5, 5, 7, 0x07),              /* czero.eqz x9, x5, x7 -> 123 */
        enc_r(0x33, 10, 7, 5, 6, 0x07),              /* czero.nez x10, x5, x6 -> 123 */
        enc_r(0x33, 11, 7, 5, 7, 0x07),              /* czero.nez x11, x5, x7 -> 0 */
        enc_r(0x33, 12, 5, 1, 2, 0x07),              /* czero.eqz x12, x1, x2 */
        enc_r(0x33, 13, 7, 1, 2, 0x07),              /* czero.nez x13, x1, x2 */
        enc_r(0x33, 14, 5, 3, 0, 0x07),              /* czero.eqz x14, x3, x0 -> 0 */
        enc_r(0x33, 15, 7, 3, 0, 0x07),              /* czero.nez x15, x3, x0 -> x3 */
        enc_r(0x33, 16, 5, 0, 4, 0x07),              /* czero.eqz x16, x0, x4 -> 0 */
        enc_r(0x33, 17, 7, 0, 4, 0x07),              /* czero.nez x17, x0, x4 -> 0 */
        enc_r(0x33, 1,  5, 1, 3, 0x07),              /* czero.eqz x1, x1, x3 (rd==rs1) */
        enc_r(0x33, 2,  7, 4, 2, 0x07),              /* czero.nez x2, x4, x2 (rd==rs2) */
        enc_r(0x33, 0,  5, 3, 4, 0x07),              /* czero.eqz x0, x3, x4 (rd==0) */
    };
    const unsigned zn = (unsigned)(sizeof(zicond_prog) / sizeof(zicond_prog[0]));
    for (unsigned trial = 0; trial < 64; ++trial) {
        ref->regs[0] = jit->regs[0] = 0ULL;
        for (unsigned g = 1; g < 32; ++g) {
            uint64_t v = ((trial + g) % 3U == 0U) ? 0ULL : random64();
            ref->regs[g] = jit->regs[g] = v;
        }
        ref->pc = jit->pc = base;
        for (unsigned i = 0; i < zn; ++i) {
            ram_write_u32_off(jit, i * 4U, zicond_prog[i]);
        }
        rv64_jit_flush(jit);

        assert(aerovm_run_slice(vm, 0U, (int32_t)zn, &clint_api, &sr_ref) == AEROVM_EXIT_BUDGET);
        assert(aerovm_run_slice(vm, 1U, (int32_t)zn, &clint_api, &sr_jit) == AEROVM_EXIT_BUDGET);
        assert(sr_ref.steps_executed == (int64_t)zn && sr_jit.steps_executed == (int64_t)zn);
        assert(ref->pc == jit->pc);
        assert(memcmp(ref->regs, jit->regs, sizeof(ref->regs)) == 0);
    }

    /* 2. ISA extension gating parity (trap to mtvec on disabled extensions) */
    const uint64_t trap_vec = base + 0x2000ULL;
    ram_write_u32_off(jit, 0x2000U, 0x00000013U); /* nop at trap handler */

    struct {
        const char *isa_str;
        uint32_t insn_word;
    } gate_cases[] = {
        { "max,-zicond", enc_r(0x33, 8, 5, 1, 2, 0x07) }, /* czero.eqz */
        { "rv64imac,-m", enc_r(0x33, 8, 0, 1, 2, 0x01) }, /* mul */
        { "rv64imac",    enc_r(0x33, 8, 7, 1, 2, 0x20) }, /* andn (Zbb) */
        { "rv64imac",    0x0020F453U                   }, /* fadd.s */
        { "rv64ima",     0x00130285U                   }, /* c.addi x5, 1 */
    };
    for (unsigned ci = 0; ci < sizeof(gate_cases) / sizeof(gate_cases[0]); ++ci) {
        assert(aerovm_set_cpu_profile(vm, gate_cases[ci].isa_str));
        ref->jit_enabled = 0;
        jit->jit_enabled = 1;
        ref->mtvec = jit->mtvec = trap_vec;
        ref->privilege = jit->privilege = RV_PRIV_M;
        ref->mstatus = jit->mstatus = RV_DEFAULT_MSTATUS;
        csr_set_mstatus(ref, ref->mstatus);
        csr_set_mstatus(jit, jit->mstatus);
        ref->pc = jit->pc = base + 0x400ULL;
        ref->mcause = jit->mcause = 0ULL;
        ref->mepc = jit->mepc = 0ULL;
        ref->mtval = jit->mtval = 0ULL;
        ram_write_u32_off(jit, 0x400U, gate_cases[ci].insn_word);
        rv64_jit_flush(jit);

        assert(aerovm_run_slice(vm, 0U, 1, &clint_api, &sr_ref) == AEROVM_EXIT_BUDGET);
        assert(aerovm_run_slice(vm, 1U, 1, &clint_api, &sr_jit) == AEROVM_EXIT_BUDGET);

        assert(ref->mcause == RV_CAUSE_ILLEGAL_INSN);
        assert(jit->mcause == ref->mcause);
        assert(jit->mepc == ref->mepc);
        assert(jit->mtval == ref->mtval);
        assert(jit->pc == ref->pc && jit->pc == trap_vec);
    }

    /* 3. Custom opcode (0x0B) & Custom CSR (0x800) differential parity */
    assert(aerovm_set_cpu_profile(vm, "rv64gcv"));
    ref->jit_enabled = 0;
    jit->jit_enabled = 1;
    uint32_t cust_calls = 0U;
    uint64_t cust_csr_val = 0x12345678ULL;
    assert(aerovm_register_custom_insn(vm, 0U, test_custom0_handler, &cust_calls));
    assert(aerovm_register_custom_csr(vm, test_custom_csr_read, test_custom_csr_write, &cust_csr_val));

    const uint32_t cust_prog[] = {
        t_enc_i(0x13, 5, 0, 0, 42),                  /* li x5, 42 */
        t_enc_i(0x13, 6, 0, 0, 99),                  /* li x6, 99 */
        enc_r(0x0B, 7, 0, 5, 6, 0x00),               /* custom0 x7, x5, x6 */
        t_enc_i(0x73, 8, 1, 7, (int32_t)0x800),      /* csrrw x8, 0x800, x7 */
        t_enc_i(0x73, 9, 2, 0, (int32_t)0x800),      /* csrr  x9, 0x800 */
    };
    const unsigned cn = (unsigned)(sizeof(cust_prog) / sizeof(cust_prog[0]));
    for (unsigned i = 0; i < cn; ++i) {
        ram_write_u32_off(jit, 0x800U + i * 4U, cust_prog[i]);
    }
    rv64_jit_flush(jit);

    cust_csr_val = 0x12345678ULL;
    memset(ref->regs, 0, sizeof(ref->regs));
    ref->pc = base + 0x800ULL;
    assert(aerovm_run_slice(vm, 0U, (int32_t)cn, &clint_api, &sr_ref) == AEROVM_EXIT_BUDGET);

    cust_csr_val = 0x12345678ULL;
    memset(jit->regs, 0, sizeof(jit->regs));
    jit->pc = base + 0x800ULL;
    assert(aerovm_run_slice(vm, 1U, (int32_t)cn, &clint_api, &sr_jit) == AEROVM_EXIT_BUDGET);

    assert(ref->pc == jit->pc);
    assert(memcmp(ref->regs, jit->regs, sizeof(ref->regs)) == 0);
    assert(cust_calls == 2U);

    aerovm_destroy(vm);
}


static uint32_t jp_la_2ri12(uint32_t op10, int32_t imm12, uint32_t rj, uint32_t rd) {
    return (op10 << 22) | (((uint32_t)imm12 & 0xFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t jp_la_1ri21(uint32_t op6, uint32_t rj, int32_t offs21_words) {
    uint32_t u = (uint32_t)offs21_words & 0x1FFFFFU;
    return (op6 << 26) | ((u & 0xFFFFU) << 10) | ((rj & 31U) << 5) | ((u >> 16) & 0x1FU);
}
static uint32_t jp_la_i26(uint32_t op6, int32_t offs26_words) {
    uint32_t u = (uint32_t)offs26_words & 0x3FFFFFFU;
    return (op6 << 26) | ((u & 0xFFFFU) << 10) | ((u >> 16) & 0x3FFU);
}

static void check_cross_isa_tb_chaining_and_page_va(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 1ULL << 20;
    aerovm_machine_t *vm = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    assert(vm != NULL);
    aerovm_set_jit_enabled(vm, true);
    aerovm_cpu_t *cpu = vm->m->harts[0];
    assert(rv64_jit_is_active(cpu));

    /* Part A: Direct LA64 cross-page TB chaining (verifies TB_FLAG_LA64 fits in 20-bit x86-64 exit packing) */
    uint32_t p0[3] = {
        jp_la_2ri12(0x00BU, 1, 4, 4),    /* ADDI.D $r4, $r4, 1 */
        jp_la_2ri12(0x00BU, -1, 5, 5),   /* ADDI.D $r5, $r5, -1 */
        jp_la_i26(0x14U, 1022),          /* B base + 0x1000 */
    };
    uint32_t p1[2] = {
        jp_la_1ri21(0x11U, 5, -1024),    /* BNEZ $r5, base + 0x000 */
        0x06488000U,                     /* IDLE 0 */
    };
    assert(aerovm_ram_write(vm, base, p0, sizeof(p0)));
    assert(aerovm_ram_write(vm, base + 0x1000ULL, p1, sizeof(p1)));
    aerovm_reset(vm, 0U, base);
    aerovm_set_reg(vm, 0U, 4U, 0ULL);
    aerovm_set_reg(vm, 0U, 5U, 64ULL);

    aerovm_slice_result_t sr;
    memset(&sr, 0, sizeof(sr));
    assert(aerovm_run_slice(vm, 0U, 10000, NULL, &sr) == AEROVM_EXIT_WFI);
    assert(aerovm_get_reg(vm, 0U, 4U) == 64ULL);
    assert(cpu->jit->cross_chain_cnt >= 2U);
    aerovm_destroy(vm);

    /* Part B: Sv39 page-straddling TB (pa_page2) must NOT falsely mark pa_page2 as RV_VA_PAGE_ALIASED,
     * while true same-SATP VA aliasing MUST mark RV_VA_PAGE_ALIASED and unlink cross-page chains! */
    aerovm_machine_t *svm = aerovm_create(base, ram_sz, 1U);
    assert(svm != NULL);
    aerovm_set_jit_enabled(svm, true);
    aerovm_cpu_t *scpu = svm->m->harts[0];
    assert(rv64_jit_is_active(scpu));

    const uint64_t l2_pa = base + 0x10000ULL;
    const uint64_t l1_pa = base + 0x11000ULL;
    const uint64_t l0_pa = base + 0x12000ULL;
    const uint64_t p0_pa = base + 0x20000ULL;
    const uint64_t p1_pa = base + 0x21000ULL;
    const uint64_t p2_pa = base + 0x22000ULL;
    for (uint32_t off = 0x10000U; off < 0x28000U; off += 4U) {
        ram_write_u32_off(scpu, off, 0U);
    }

    uint64_t pte_l2 = ((l1_pa >> 12) << 10) | 0x01ULL;
    uint64_t pte_l1 = ((l0_pa >> 12) << 10) | 0x01ULL;
    uint64_t flags_rwx = 0xCFULL; /* V|R|W|X|A|D (S-mode executable) */
    uint64_t pte_p0 = ((p0_pa >> 12) << 10) | flags_rwx;
    uint64_t pte_p1 = ((p1_pa >> 12) << 10) | flags_rwx;
    uint64_t pte_p2 = ((p2_pa >> 12) << 10) | flags_rwx;
    ram_write_u64_off(scpu, (uint32_t)(l2_pa - base) + 0U * 8U, pte_l2);
    ram_write_u64_off(scpu, (uint32_t)(l1_pa - base) + 0U * 8U, pte_l1);
    ram_write_u64_off(scpu, (uint32_t)(l0_pa - base) + 0x10U * 8U, pte_p0);
    ram_write_u64_off(scpu, (uint32_t)(l0_pa - base) + 0x11U * 8U, pte_p1);
    ram_write_u64_off(scpu, (uint32_t)(l0_pa - base) + 0x12U * 8U, pte_p2);
    ram_write_u64_off(scpu, (uint32_t)(l0_pa - base) + 0x14U * 8U, pte_p1); /* alias of P1 at VA 0x14000 */

    ram_write_u32_off(scpu, (uint32_t)(p0_pa - base + 0xFFCU), t_enc_i(0x13, 10, 0, 10, 1));
    ram_write_u32_off(scpu, (uint32_t)(p1_pa - base + 0x000U), t_enc_i(0x13, 10, 0, 10, 2));
    ram_write_u32_off(scpu, (uint32_t)(p1_pa - base + 0x004U), 0x0040006FU); /* jal x0, +4 */
    ram_write_u32_off(scpu, (uint32_t)(p1_pa - base + 0x008U), t_enc_i(0x13, 10, 0, 10, 4));
    ram_write_u32_off(scpu, (uint32_t)(p1_pa - base + 0x00CU), t_enc_i(0x13, 11, 0, 11, -1));
    {
        uint32_t off = 0xFF0U;
        uint32_t jal_p2 = (((off >> 20) & 1U) << 31) | (((off >> 1) & 0x3FFU) << 21) |
                          (((off >> 11) & 1U) << 20) | (((off >> 12) & 0xFFU) << 12) | 0x6FU;
        ram_write_u32_off(scpu, (uint32_t)(p1_pa - base + 0x010U), jal_p2);
    }
    {
        uint32_t off = (uint32_t)(-0xFF8);
        uint32_t bne_p1 = (((off >> 12) & 1U) << 31) | (((off >> 5) & 0x3FU) << 25) |
                          (0U << 20) | (11U << 15) | (1U << 12) |
                          (((off >> 1) & 0xFU) << 8) | (((off >> 11) & 1U) << 7) | 0x63U;
        ram_write_u32_off(scpu, (uint32_t)(p2_pa - base + 0x000U), bne_p1);
    }
    ram_write_u32_off(scpu, (uint32_t)(p2_pa - base + 0x004U), 0x00100073U); /* ebreak */

    rv64_jit_flush(scpu);
    rv64_tlb_flush_all(scpu);
    scpu->privilege = RV_PRIV_S;
    scpu->mstatus = RV_DEFAULT_MSTATUS;
    scpu->satp = (8ULL << 60) | (l2_pa >> 12); /* Sv39 */
    scpu->stvec = 0x18000ULL;
    scpu->regs[10] = 0ULL;
    scpu->regs[11] = 16ULL;
    scpu->pc = 0x10FFCULL;

    memset(&sr, 0, sizeof(sr));
    (void)aerovm_run_slice(svm, 0U, 5000, NULL, &sr);
    assert(scpu->regs[10] == 3ULL + 16ULL * 4ULL);

    uint32_t p1_idx = (uint32_t)((p1_pa - base) >> 12);
    assert(scpu->jit->page_va[p1_idx].va_page == 0x11000ULL);
    assert(scpu->jit->page_va[p1_idx].va_page != RV_VA_PAGE_ALIASED);
    assert(scpu->jit->cross_chain_cnt >= 2U);

    /* Now execute via the aliased VA 0x14008 under the SAME SATP -> must mark RV_VA_PAGE_ALIASED & unlink! */
    scpu->regs[11] = 1ULL;
    scpu->pc = 0x14008ULL;
    (void)aerovm_run_slice(svm, 0U, 16, NULL, &sr);
    assert(scpu->jit->page_va[p1_idx].va_page == RV_VA_PAGE_ALIASED);
    assert(scpu->jit->cross_chain_cnt == 0U);

    aerovm_destroy(svm);
}

static void check_wave3_sha256_v2_and_res_store_fastpath(void) {
    const uint64_t base = 0x80000000ULL, size = 1ULL << 20;

    /* 1. Single-hart active LR reservation: cross-page store & mem_loop stay fast without clearing
     *    unrelated reservation, while same-granule store MUST clear reservation! */
    {
        aerovm_vm_core_t *rm = create_machine(base, size, 1U);
        aerovm_vm_core_t *jm = create_machine(base, size, 1U);
        assert(rm && jm);
        aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];
        const uint32_t prog[] = {
            (0x02U << 27) | (0U << 20) | (6U << 15) | (3U << 12) | (10U << 7) | 0x2FU, /* lr.d x10, (x6) */
            enc_s(0x23, 3, 7, 8, 0),            /* loop: sd x8, 0(x7) */
            t_enc_i(0x13, 7, 0, 7, 8),          /* addi x7, x7, 8 */
            enc_b(0x63, 1, 7, 9, (uint32_t)-8), /* bne x7, x9, loop */
            enc_s(0x23, 3, 6, 8, 16),           /* sd x8, 16(x6) (disjoint granule on same page) */
            (0x03U << 27) | (8U << 20) | (6U << 15) | (3U << 12) | (11U << 7) | 0x2FU, /* sc.d x11, x8, (x6) -> 0 */
            (0x02U << 27) | (0U << 20) | (6U << 15) | (3U << 12) | (10U << 7) | 0x2FU, /* lr.d x10, (x6) */
            enc_s(0x23, 2, 6, 8, 4),            /* sw x8, 4(x6) (same granule -> invalidates reservation!) */
            (0x03U << 27) | (8U << 20) | (6U << 15) | (3U << 12) | (12U << 7) | 0x2FU, /* sc.d x12, x8, (x6) -> 1 */
            enc_b(0x63, 0, 0, 0, 0U)
        };
        const unsigned n = (unsigned)(sizeof(prog) / sizeof(prog[0]));
        for (unsigned i = 0; i < n; ++i) {
            ram_write_u32_off(ref, i * 4U, prog[i]);
            ram_write_u32_off(jit, i * 4U, prog[i]);
        }
        ref->regs[6] = jit->regs[6] = base + 0x2000ULL;
        ref->regs[7] = jit->regs[7] = base + 0x4000ULL;
        ref->regs[8] = jit->regs[8] = 0xCAFEBABE12345678ULL;
        ref->regs[9] = jit->regs[9] = base + 0x4080ULL;
        ref->pc = jit->pc = base;
        for (unsigned step = 0; step < 60; ++step) {
            uint32_t insn = ram_read_u32_off(ref, ref->pc - base);
            uint64_t npc, tc, tv;
            assert(execute_insn32(ref, insn, 4, &npc, &tc, &tv) == STEP_OK);
            ref->pc = npc;
        }
        rv64_clint_live_t cl = { .jit_budget_base = 60 };
        assert(rv64_jit_run(jit, 60, &cl) == 0);
        assert(jit->pc == ref->pc);
        assert(memcmp(ref->regs, jit->regs, sizeof(ref->regs)) == 0);
        assert(jit->regs[11] == 0ULL && jit->regs[12] == 1ULL);
        for (uint64_t off = 0x2000ULL; off < 0x4100ULL; off += 8ULL) {
            assert(ram_read_u64_off(ref, off) == ram_read_u64_off(jit, off));
        }
        destroy_machine(jm);
        destroy_machine(rm);
    }

#if RV_JIT_A64 || (defined(__x86_64__) && defined(__linux__))
    if (rv64_host_has_sha2()) {
        static const uint32_t sched_v2[28] = {
            0x0386a703u, 0x0046a783u, 0x00f7151bu, 0x0117559bu, 0x00d7189bu, 0x00a5e5b3u,
            0x0137551bu, 0x01156533u, 0x00a5c5b3u, 0x00a7571bu, 0x0246a503u, 0x00b74733u,
            0x0006a583u, 0x00e7989bu, 0x00468693u, 0x00a585bbu, 0x00b7073bu, 0x0197951bu,
            0x0077d59bu, 0x00a5e5b3u, 0x0127d51bu, 0x01156533u, 0x00a5c5b3u, 0x0037d79bu,
            0x00b7c7b3u, 0x00e787bbu, 0x02f6ae23u, 0xfad819e3u
        };
        static const uint32_t round_v2_head[6] = {
            0x01c008b3u, 0x00a005b3u, 0x00f00e33u, 0x00d00533u, 0x017007b3u, 0x00e006b3u
        };
        static const uint32_t round_v2_body[44] = {
            0x01a79b9bu, 0x0067d71bu, 0x01776733u, 0x01579c1bu, 0x00b7db9bu, 0x018bebb3u,
            0x01774733u, 0x00779c1bu, 0x0197db9bu, 0x018bebb3u, 0x01774733u, 0xfff7cb93u,
            0x01c7fc33u, 0x011bfbb3u, 0x018bcbb3u, 0x0177073bu, 0x00062b83u, 0x01e69c1bu,
            0x00890913u, 0x00eb873bu, 0xffc96b83u, 0x00460613u, 0x0177073bu, 0x01670b3bu,
            0x01369b9bu, 0x00d6d71bu, 0x01776733u, 0x0026db9bu, 0x018bebb3u, 0x01774733u,
            0x00a69c1bu, 0x0166db9bu, 0x018bebb3u, 0x01774733u, 0x00b54bb3u, 0x0176fbb3u,
            0x00b57c33u, 0x018bcbb3u, 0x0177073bu, 0x00eb073bu, 0x014b0bbbu, 0x00b00a33u,
            0x01100b33u, 0x052a9863u
        };
        const unsigned budgets[2] = { 500U, 5000U };
        for (int trial = 0; trial < 2; ++trial) {
            aerovm_vm_core_t *rm = create_machine(base, size, 1U);
            aerovm_vm_core_t *jm = create_machine(base, size, 1U);
            assert(rm && jm);
            aerovm_cpu_t *ref = rm->harts[0], *jit = jm->harts[0];
            for (unsigned i = 0; i < 27U; ++i) {
                ram_write_u32_off(ref, i * 4U, sched_v2[i]);
                ram_write_u32_off(jit, i * 4U, sched_v2[i]);
            }
            uint32_t sched_bne = enc_b(0x63, 1, 16, 13, (uint32_t)(-27 * 4));
            ram_write_u32_off(ref, 27U * 4U, sched_bne);
            ram_write_u32_off(jit, 27U * 4U, sched_bne);
            ram_write_u32_off(ref, 28U * 4U, enc_b(0x63, 0, 0, 0, 0U));
            ram_write_u32_off(jit, 28U * 4U, enc_b(0x63, 0, 0, 0, 0U));

            for (unsigned i = 0; i < 43U; ++i) {
                ram_write_u32_off(ref, 0x200U + i * 4U, round_v2_body[i]);
                ram_write_u32_off(jit, 0x200U + i * 4U, round_v2_body[i]);
            }
            uint32_t bne_to_head = enc_b(0x63, 1, 21, 18, 8U);
            ram_write_u32_off(ref, 0x2ACU, bne_to_head);
            ram_write_u32_off(jit, 0x2ACU, bne_to_head);
            ram_write_u32_off(ref, 0x2B0U, enc_b(0x63, 0, 0, 0, 0U));
            ram_write_u32_off(jit, 0x2B0U, enc_b(0x63, 0, 0, 0, 0U));
            for (unsigned i = 0; i < 6U; ++i) {
                ram_write_u32_off(ref, 0x2B4U + i * 4U, round_v2_head[i]);
                ram_write_u32_off(jit, 0x2B4U + i * 4U, round_v2_head[i]);
            }
            int32_t jdisp = -0xCC;
            uint32_t jal_body = (((uint32_t)(jdisp >> 20) & 1U) << 31) |
                                (((uint32_t)(jdisp >> 1) & 0x3FFU) << 21) |
                                (((uint32_t)(jdisp >> 11) & 1U) << 20) |
                                (((uint32_t)(jdisp >> 12) & 0xFFU) << 12) | 0x6FU;
            ram_write_u32_off(ref, 0x2CCU, jal_body);
            ram_write_u32_off(jit, 0x2CCU, jal_body);

            for (unsigned i = 0; i < 16U; ++i) {
                uint32_t wv = 0x13579BDFU ^ (i * 0x9E3779B9U);
                ram_write_u32_off(ref, 0x4000U + i * 4U, wv);
                ram_write_u32_off(jit, 0x4000U + i * 4U, wv);
            }
            for (unsigned i = 0; i < 64U; ++i) {
                uint32_t kv = 0x428A2F98U + i * 0x11111113U;
                ram_write_u32_off(ref, 0x5000U + i * 8U + 4U, kv);
                ram_write_u32_off(jit, 0x5000U + i * 8U + 4U, kv);
            }

            ref->regs[13] = jit->regs[13] = base + 0x4000ULL;
            ref->regs[16] = jit->regs[16] = base + 0x4000ULL + 48ULL * 4ULL;
            ref->regs[18] = jit->regs[18] = 17ULL;
            ref->regs[19] = jit->regs[19] = 19ULL;
            ref->regs[20] = jit->regs[20] = 7ULL;
            ref->regs[21] = jit->regs[21] = 18ULL;
            ref->pc = jit->pc = base;

            aerovm_jit_idiom_reset_stats();
            unsigned bgt = budgets[trial];
            for (unsigned s = 0; s < bgt; ++s) {
                uint32_t insn = ram_read_u32_off(ref, ref->pc - base);
                uint64_t npc, tc, tv;
                assert(execute_insn32(ref, insn, 4, &npc, &tc, &tv) == STEP_OK);
                ref->pc = npc;
            }
            rv64_clint_live_t cl1 = { .jit_budget_base = (int64_t)bgt };
            assert(rv64_jit_run(jit, (int64_t)bgt, &cl1) == 0);
            assert(jit->pc == ref->pc);
            assert(memcmp(ref->regs, jit->regs, sizeof(ref->regs)) == 0);
            for (unsigned i = 0; i < 64U; ++i) {
                assert(ram_read_u32_off(ref, 0x4000U + i * 4U) == ram_read_u32_off(jit, 0x4000U + i * 4U));
            }

            static const uint32_t iv[8] = {
                0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
            };
            ref->regs[14] = jit->regs[14] = (uint64_t)(int64_t)(int32_t)iv[0];
            ref->regs[13] = jit->regs[13] = (uint64_t)(int64_t)(int32_t)iv[1];
            ref->regs[10] = jit->regs[10] = (uint64_t)(int64_t)(int32_t)iv[2];
            ref->regs[20] = jit->regs[20] = (uint64_t)(int64_t)(int32_t)iv[3];
            ref->regs[23] = jit->regs[23] = (uint64_t)(int64_t)(int32_t)iv[4];
            ref->regs[15] = jit->regs[15] = (uint64_t)(int64_t)(int32_t)iv[5];
            ref->regs[28] = jit->regs[28] = (uint64_t)(int64_t)(int32_t)iv[6];
            ref->regs[22] = jit->regs[22] = (uint64_t)(int64_t)(int32_t)iv[7];
            ref->regs[12] = jit->regs[12] = base + 0x4000ULL;
            ref->regs[18] = jit->regs[18] = base + 0x5000ULL;
            ref->regs[21] = jit->regs[21] = base + 0x5000ULL + 64ULL * 8ULL;
            ref->regs[25] = jit->regs[25] = 6ULL;
            ref->regs[26] = jit->regs[26] = 11ULL;
            ref->regs[27] = jit->regs[27] = 25ULL;
            ref->regs[8]  = jit->regs[8]  = 2ULL;
            ref->regs[9]  = jit->regs[9]  = 13ULL;
            ref->regs[16] = jit->regs[16] = 22ULL;
            ref->pc = jit->pc = base + 0x2B4ULL;

            unsigned rbgt = (trial == 0) ? 700U : 4000U;
            for (unsigned s = 0; s < rbgt; ++s) {
                uint32_t insn = ram_read_u32_off(ref, ref->pc - base);
                uint64_t npc, tc, tv;
                assert(execute_insn32(ref, insn, 4, &npc, &tc, &tv) == STEP_OK);
                ref->pc = npc;
            }
            rv64_clint_live_t cl2 = { .jit_budget_base = (int64_t)rbgt };
            assert(rv64_jit_run(jit, (int64_t)rbgt, &cl2) == 0);
            assert(jit->pc == ref->pc);
            assert(memcmp(ref->regs, jit->regs, sizeof(ref->regs)) == 0);
            uint64_t total_matches = 0ULL;
            for (size_t k = 0; k < aerovm_jit_idiom_count(); ++k) {
                total_matches += aerovm_jit_idiom_matches(k);
            }
            assert(total_matches >= 2ULL);
            destroy_machine(jm);
            destroy_machine(rm);
        }
    }
#endif
}


static void check_wave4_selective_inval_super_bloom_shared_kernel(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t size = 16ULL << 20; /* 16 MiB RAM */
    aerovm_machine_t *vm = aerovm_create(base, size, 1U);
    assert(vm != NULL);
    aerovm_set_jit_enabled(vm, true);
    aerovm_cpu_t *c = vm->m->harts[0];
    assert(rv64_jit_ensure_init(c));

    /* Layout Sv39 page tables:
     *   pgd1_pa (+0x010000, ASID 1) and pgd2_pa (+0x011000, ASID 2) SHARE identical upper-half kernel PGD!
     *   pgd3_pa (+0x012000, ASID 3) has a DISTINCT upper-half kernel PGD!
     *   High-half kernel code pages: VA 0xFFFFFFFF80000000 (+0x020000) -> cross-page JAL to 0xFFFFFFFF80001000 (+0x021000)
     *   Also map 24 x 2 MiB global kernel megapages (RV_PTE_G) > old 16-entry cap!
     *   Low-half user/supervisor code page: VA 0x0000000000040000 -> remapped from pa_a (+0x030000) to pa_b (+0x031000)
     *   plus SMC physical modification on pa_b (+0x031000) -> must selectively invalidate with ZERO va_gen++!
     */
    const uint64_t pgd1_pa = base + 0x010000ULL;
    const uint64_t pgd2_pa = base + 0x011000ULL;
    const uint64_t pgd3_pa = base + 0x012000ULL;
    const uint64_t kl1_pa  = base + 0x013000ULL;
    const uint64_t kl0_pa  = base + 0x014000ULL;
    const uint64_t kl1_alt = base + 0x015000ULL;
    const uint64_t kl0_alt = base + 0x016000ULL;
    const uint64_t ul1_1   = base + 0x017000ULL;
    const uint64_t ul0_1   = base + 0x018000ULL;
    const uint64_t ul1_2   = base + 0x019000ULL;
    const uint64_t ul0_2   = base + 0x01A000ULL;

    const uint64_t kcode0  = base + 0x020000ULL;
    const uint64_t kcode1  = base + 0x021000ULL;
    const uint64_t kcode_alt = base + 0x022000ULL;
    const uint64_t ucode_a = base + 0x030000ULL;
    const uint64_t ucode_b = base + 0x031000ULL;

    for (uint64_t off = 0x010000ULL; off < 0x034000ULL; off += 8ULL) {
        ram_write_u64_off(c, off, 0ULL);
    }

    const uint64_t pte_ptr = RV_PTE_V;
    const uint64_t pte_krx = RV_PTE_V | RV_PTE_R | RV_PTE_X | RV_PTE_G | RV_PTE_A;
    const uint64_t pte_krw_g = RV_PTE_V | RV_PTE_R | RV_PTE_W | RV_PTE_G | RV_PTE_A | RV_PTE_D;
    const uint64_t pte_srx = RV_PTE_V | RV_PTE_R | RV_PTE_X | RV_PTE_A;

    /* High-half 0xFFFFFFFF80000000: VPN2 = 510, VPN1 = 0, VPN0 = 0..1 */
    ram_write_u64_off(c, kl1_pa - base + 0U * 8U, ((kl0_pa >> 12) << 10) | pte_ptr);
    ram_write_u64_off(c, kl0_pa - base + 0U * 8U, ((kcode0 >> 12) << 10) | pte_krx);
    ram_write_u64_off(c, kl0_pa - base + 1U * 8U, ((kcode1 >> 12) << 10) | pte_krx);
    /* 24 x 2 MiB global kernel megapages at VPN2=510, VPN1=1..24 (> old 16 superpage cap!) */
    for (uint32_t m = 1U; m <= 24U; ++m) {
        uint64_t mp_pa = base + 0x200000ULL + ((uint64_t)((m - 1U) & 3U) << 21);
        ram_write_u64_off(c, kl1_pa - base + (uint64_t)m * 8ULL, ((mp_pa >> 12) << 10) | pte_krw_g);
    }

    /* Alternate upper-half PGD for ASID 3 */
    ram_write_u64_off(c, kl1_alt - base + 0U * 8U, ((kl0_alt >> 12) << 10) | pte_ptr);
    ram_write_u64_off(c, kl0_alt - base + 0U * 8U, ((kcode_alt >> 12) << 10) | (pte_krx & ~RV_PTE_G));
    ram_write_u64_off(c, kl0_alt - base + 1U * 8U, ((kcode1 >> 12) << 10) | (pte_krx & ~RV_PTE_G));

    ram_write_u64_off(c, pgd1_pa - base + 510U * 8U, ((kl1_pa >> 12) << 10) | pte_ptr);
    ram_write_u64_off(c, pgd2_pa - base + 510U * 8U, ((kl1_pa >> 12) << 10) | pte_ptr);
    ram_write_u64_off(c, pgd3_pa - base + 510U * 8U, ((kl1_alt >> 12) << 10) | pte_ptr);

    /* Low-half VA 0x40000 (VPN2=0, VPN1=0, VPN0=0x40): ASID 1 -> ucode_a, ASID 2 -> ucode_b */
    ram_write_u64_off(c, pgd1_pa - base + 0U * 8U, ((ul1_1 >> 12) << 10) | pte_ptr);
    ram_write_u64_off(c, ul1_1   - base + 0U * 8U, ((ul0_1 >> 12) << 10) | pte_ptr);
    ram_write_u64_off(c, ul0_1   - base + 0x40U * 8U, ((ucode_a >> 12) << 10) | pte_srx);

    ram_write_u64_off(c, pgd2_pa - base + 0U * 8U, ((ul1_2 >> 12) << 10) | pte_ptr);
    ram_write_u64_off(c, ul1_2   - base + 0U * 8U, ((ul0_2 >> 12) << 10) | pte_ptr);
    ram_write_u64_off(c, ul0_2   - base + 0x40U * 8U, ((ucode_b >> 12) << 10) | pte_srx);

    /* Populate kcode0: touch all 24 global megapages, indirect-call 0x40000 via x6 (populates IC!),
     * then cross-page JAL +0x1000 to kcode1! */
    uint32_t k0[64];
    unsigned kn = 0U;
    for (unsigned m = 1U; m <= 24U; ++m) {
        /* ld x7, 0(x15); add x15, x15, x16 (stride 2 MiB across 24 global superpages) */
        k0[kn++] = t_enc_i(0x03, 7, 3, 15, 0);
        k0[kn++] = enc_r(0x33, 15, 0, 15, 16, 0);
    }
    k0[kn++] = t_enc_i(0x67, 1, 0, 6, 0); /* jalr x1, 0(x6) -> calls VA 0x40000 via IC */
    int32_t delta_k1 = (int32_t)(0x1000 - (int)(kn * 4U));
    k0[kn++] = (((uint32_t)delta_k1 >> 20) & 1U) << 31 |
               (((uint32_t)delta_k1 >> 1) & 0x3FFU) << 21 |
               (((uint32_t)delta_k1 >> 11) & 1U) << 20 |
               (((uint32_t)delta_k1 >> 12) & 0xFFU) << 12 | 0x6FU; /* jal x0, kcode1 */
    for (unsigned i = 0U; i < kn; ++i) {
        ram_write_u32_off(c, kcode0 - base + i * 4U, k0[i]);
    }
    /* kcode_alt adds 500 instead of calling ucode */
    ram_write_u32_off(c, kcode_alt - base + 0U, t_enc_i(0x13, 10, 0, 10, 500));
    ram_write_u32_off(c, kcode_alt - base + 4U, 0x00100073U); /* ebreak */

    /* kcode1: addi x10, x10, 7; ebreak */
    ram_write_u32_off(c, kcode1 - base + 0U, t_enc_i(0x13, 10, 0, 10, 7));
    ram_write_u32_off(c, kcode1 - base + 4U, 0x00100073U);

    /* ucode_a: addi x10, x10, 11; jalr x0, 0(x1) */
    ram_write_u32_off(c, ucode_a - base + 0U, t_enc_i(0x13, 10, 0, 10, 11));
    ram_write_u32_off(c, ucode_a - base + 4U, t_enc_i(0x67, 0, 0, 1, 0));
    /* ucode_b: addi x10, x10, 29; jalr x0, 0(x1) */
    ram_write_u32_off(c, ucode_b - base + 0U, t_enc_i(0x13, 10, 0, 10, 29));
    ram_write_u32_off(c, ucode_b - base + 4U, t_enc_i(0x67, 0, 0, 1, 0));

    const uint64_t satp1 = (8ULL << 60) | (1ULL << 44) | (pgd1_pa >> 12);
    const uint64_t satp2 = (8ULL << 60) | (2ULL << 44) | (pgd2_pa >> 12);
    const uint64_t satp3 = (8ULL << 60) | (3ULL << 44) | (pgd3_pa >> 12);

    rv64_jit_flush(c);
    rv64_tlb_flush_all(c);
    c->privilege = RV_PRIV_S;
    c->mstatus = RV_DEFAULT_MSTATUS;
    c->stvec = 0xFFFFFFFF80001004ULL; /* ebreak target */
    c->satp = satp1;

    aerovm_slice_result_t sr;
    /* Run twice under SATP1 to compile & link high-half kernel cross-page chain + IC */
    for (int r = 0; r < 2; ++r) {
        c->pc = 0xFFFFFFFF80000000ULL;
        c->regs[6] = 0x40000ULL;
        c->regs[10] = 0ULL;
        c->regs[15] = 0xFFFFFFFF80200000ULL;
        c->regs[16] = 1ULL << 21;
        memset(&sr, 0, sizeof(sr));
        (void)aerovm_run_slice(vm, 0U, 512, NULL, &sr);
        assert(c->regs[10] == 18ULL);
    }
    assert(c->tlb_super_cnt == 24U);
    uint64_t gen_before = c->jit->va_gen;
    uint64_t ktag1 = c->jit_l1_tag_high;
    assert(c->jit->cross_chain_cnt >= 1U);

    /* Switch to SATP2 (shares kernel upper PGD): kernel tag & high-half cross-chain MUST survive! */
    c->satp = satp2;
    rv64_softmmu_on_satp_change(c);
    rv64_jit_on_satp_change(c);
    assert(c->jit_l1_tag_high == ktag1);
    assert(c->jit->cross_chain_cnt >= 1U);
    c->pc = 0xFFFFFFFF80000000ULL;
    c->regs[6] = 0x40000ULL;
    c->regs[10] = 0ULL;
    c->regs[15] = 0xFFFFFFFF80200000ULL;
    c->regs[16] = 1ULL << 21;
    (void)aerovm_run_slice(vm, 0U, 512, NULL, &sr);
    assert(c->regs[10] == 36ULL); /* 29 (ucode_b!) + 7 (kcode1) */

    /* SFENCE.VMA zero, asid=2 MUST NOT trigger full flush despite 24 active global 2M superpages! */
    rv64_tlb_flush_asid(c, 2ULL);
    rv64_jit_invalidate_va_asid(c, 2ULL);
    assert(c->tlb_super_cnt == 24U);
    assert(c->jit->va_gen == gen_before);
    assert(c->jit->cross_chain_cnt >= 1U);

    /* Remap VA 0x40000 in ASID 2 from ucode_b -> ucode_a and run selective single-page invalidation! */
    ram_write_u64_off(c, ul0_2 - base + 0x40U * 8U, ((ucode_a >> 12) << 10) | pte_srx);
    assert(!rv64_tlb_flush_va_asid(c, 0x40000ULL, 2ULL));
    rv64_jit_invalidate_va_page(c, 0x40000ULL);
    assert(c->jit->va_gen == gen_before); /* ZERO global va_gen++ flush! */
    c->pc = 0xFFFFFFFF80000000ULL;
    c->regs[6] = 0x40000ULL;
    c->regs[10] = 0ULL;
    c->regs[15] = 0xFFFFFFFF80200000ULL;
    c->regs[16] = 1ULL << 21;
    (void)aerovm_run_slice(vm, 0U, 512, NULL, &sr);
    assert(c->regs[10] == 18ULL); /* 11 (remapped ucode_a!) + 7 — IC & L1 selectively invalidated! */

    /* Modify ucode_a in place via guest physical page write + selective rv64_jit_invalidate_phys_page! */
    ram_write_u32_off(c, ucode_a - base + 0U, t_enc_i(0x13, 10, 0, 10, 53));
    rv64_jit_invalidate_phys_page(c, (uint32_t)((ucode_a - base) >> 12));
    assert(c->jit->va_gen == gen_before); /* O(k) selective phys invalidation kept va_gen intact! */
    c->pc = 0xFFFFFFFF80000000ULL;
    c->regs[6] = 0x40000ULL;
    c->regs[10] = 0ULL;
    c->regs[15] = 0xFFFFFFFF80200000ULL;
    c->regs[16] = 1ULL << 21;
    (void)aerovm_run_slice(vm, 0U, 512, NULL, &sr);
    assert(c->regs[10] == 60ULL); /* 53 (modified ucode_a!) + 7 */

    /* Switch to SATP3 (distinct upper-half PGD): MUST isolate kernel tag & unlink old kernel chain! */
    c->satp = satp3;
    rv64_softmmu_on_satp_change(c);
    rv64_jit_on_satp_change(c);
    assert(c->jit_l1_tag_high != ktag1);
    assert(c->jit->cross_chain_cnt == 0U);
    c->pc = 0xFFFFFFFF80000000ULL;
    c->regs[10] = 0ULL;
    (void)aerovm_run_slice(vm, 0U, 64, NULL, &sr);
    assert(c->regs[10] == 500ULL);

    aerovm_destroy(vm);
}


static void check_rv64i_ror32_and_zba_scaled_addr(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t size = 2ULL << 20;
    aerovm_vm_core_t *rm = create_machine(base, size, 1U);
    aerovm_vm_core_t *jm = create_machine(base, size, 1U);
    assert(rm && jm);
    aerovm_cpu_t *ref = rm->harts[0];
    aerovm_cpu_t *jit = jm->harts[0];

    size_t rot_idx = 0U, sa_idx = 0U;
    for (size_t i = 0U; i < aerovm_jit_opt_pass_count(); ++i) {
        const aerovm_jit_opt_pass_t *p = aerovm_jit_opt_pass_at(i);
        if (strcmp(p->name, "fuse-rotate") == 0) rot_idx = i;
        else if (strcmp(p->name, "fuse-scaled-addr") == 0) sa_idx = i;
    }
    uint64_t rot_before = 0ULL, sa_before = 0ULL, inv_dummy = 0ULL;
    aerovm_jit_opt_pass_stats(rot_idx, &inv_dummy, &rot_before);
    aerovm_jit_opt_pass_stats(sa_idx, &inv_dummy, &sa_before);

    /* Dirty upper-32 bits in x5/x6 to prove RV64I SLLIW+SRLIW+OR/XOR/ADD and ZEXT.W+SH2ADD soundness */
    const uint32_t prog[] = {
        /* 1) SLLIW x7, x5, 25 + SRLIW x8, x5, 7 + 64-bit OR x7, x7, x8 -> ROR32(x5, 7) */
        enc_i(0x1BU, 7, 1, 5, 25),
        enc_i(0x1BU, 8, 5, 5, 7),
        enc_r(0x33U, 7, 6, 7, 8, 0x00U),
        /* 2) SLLIW x10, x5, 13 + SRLIW x11, x5, 19 + 64-bit XOR x11, x10, x11 -> ROR32(x5, 19) */
        enc_i(0x1BU, 10, 1, 5, 13),
        enc_i(0x1BU, 11, 5, 5, 19),
        enc_r(0x33U, 11, 4, 10, 11, 0x00U),
        /* 3) SLLIW x13, x5, 31 + SRLIW x14, x5, 1 + 64-bit ADD x15, x13, x14 + overwrite x13 -> ROR32(x5, 1) */
        enc_i(0x1BU, 13, 1, 5, 31),
        enc_i(0x1BU, 14, 5, 5, 1),
        enc_r(0x33U, 15, 0, 13, 14, 0x00U),
        enc_i(0x13U, 13, 0, 0, 0),
        /* 4) Zba ZEXT.W x16, x6 + SH2ADD x16, x16, x18 -> x18 + (zext32(x6) << 2) */
        enc_r(0x3BU, 16, 0, 6, 0, 0x04U),
        enc_r(0x33U, 16, 4, 16, 18, 0x10U),
        /* 5) Zba ZEXT.W x19, x6 + ADD x19, x18, x19 -> x18 + zext32(x6) */
        enc_r(0x3BU, 19, 0, 6, 0, 0x04U),
        enc_r(0x33U, 19, 0, 18, 19, 0x00U),
        enc_i(0x6FU, 0, 0, 0, 0),
    };
    const unsigned n = (unsigned)(sizeof(prog) / sizeof(prog[0]));
    for (unsigned i = 0U; i < n; ++i) {
        ram_write_u32_off(ref, i * 4U, prog[i]);
        ram_write_u32_off(jit, i * 4U, prog[i]);
    }
    for (unsigned g = 1U; g < 32U; ++g) ref->regs[g] = jit->regs[g] = 0ULL;
    ref->regs[5]  = jit->regs[5]  = 0xDEADBEEF89ABCDEFULL;
    ref->regs[6]  = jit->regs[6]  = 0xCAFEBABEF0000123ULL;
    ref->regs[18] = jit->regs[18] = 0x0000000180004000ULL;

    for (unsigned i = 0U; i + 1U < n; ++i) {
        ref->pc = base + (uint64_t)i * 4ULL;
        uint64_t npc = 0ULL, tc = 0ULL, tv = 0ULL;
        int rc = execute_insn32(ref, prog[i], 4, &npc, &tc, &tv);
        assert(rc == STEP_OK);
    }
    rv64_clint_live_t clint = {.jit_budget_base = n - 1U};
    int64_t left = rv64_jit_run(jit, (int64_t)(n - 1U), &clint);
    assert(left == 0);
    assert(memcmp(ref->regs, jit->regs, sizeof(ref->regs)) == 0);

    uint64_t rot_after = 0ULL, sa_after = 0ULL;
    aerovm_jit_opt_pass_stats(rot_idx, &inv_dummy, &rot_after);
    aerovm_jit_opt_pass_stats(sa_idx, &inv_dummy, &sa_after);
    assert(rot_after >= rot_before + 3ULL);
    assert(sa_after >= sa_before + 2ULL);

    destroy_machine(rm);
    destroy_machine(jm);
}

int main(void) {
    const uint64_t base = 0x80000000;
    aerovm_vm_core_t *m = create_machine(base, 1u << 20, 2);
    assert(m);
    aerovm_cpu_t *ref = m->harts[0], *jit = m->harts[1];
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
    check_pass15_superops(m);
    check_commit4_tracing_and_loads();
    check_csr_forms();
    check_atomic_reservation();
    check_cross_hart_reservation();
    check_lazy_memory_loops();
    check_load_page_cache();
    check_mem_widths();
    check_dynamic_call_ret();
    check_cbo_zero();
    check_mem_loop_accel();
    check_byte_scan_accel();
    check_qsbr_reclaim();
#if !RV_JIT_A64 && (defined(__x86_64__) || defined(_M_X64))
    if (!rv64_jit_rel32_alignment_selftest()) {
        fprintf(stderr, "x86 rel32 alignment selftest FAILED\n");
        return 1;
    }
#endif
#if RV_JIT_A64 || (defined(__x86_64__) && defined(__linux__))
    if (rv64_host_has_sha2()) check_sha_helpers();
#endif
    check_sfence_fixmap_remap(0, false);
    check_sfence_fixmap_remap(31, false);
    check_sfence_fixmap_remap(31, true);
    check_asid_generation();
    check_superpage_refill(1U);
    check_superpage_refill(2U);
#if RV_JIT_A64
    check_tier_upgrade();
#endif
    check_isa_zicond_and_custom_parity();
    check_commit9_bottleneck_optimizations();
    check_cross_isa_tb_chaining_and_page_va();
    check_wave3_sha256_v2_and_res_store_fastpath();
    check_wave4_selective_inval_super_bloom_shared_kernel();
    check_rv64i_ror32_and_zba_scaled_addr();
    printf("JIT directed fusion/SXTW/mem-widths + superpage prefill + SHA helpers + Wave-4 OK\n");
    destroy_machine(m);
    return 0;
}

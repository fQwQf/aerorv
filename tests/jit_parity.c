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
    destroy_machine(m);
    return 0;
}

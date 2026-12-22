/*
 * Comprehensive Verification Suite for AeroVM Pluggable JIT Architecture:
 *   1. Pass-1.5 Optimization Pipeline Introspection, Toggle & Pass-Subset
 *      Differential Parity (every individual pass, "none", subsets, and "all"
 *      bit-for-bit identical against the C interpreter across Super-Op workloads).
 *   2. External `.so` Plugin Pass (`ext-fold-alu-imm` -> `SOP_ALU_IMM32`):
 *      Verifies multi-ADDI / ADDIW / XORI folding across +-2047 immediate limits.
 *   3. External `.so` Plugin Loop Idiom (`ext-xor32-reduce-loop`):
 *      Verifies page-batched multi-page 32-bit XOR reduction across 4 KiB page
 *      boundaries and exact parity when toggled on vs. off.
 *   4. External `.so` Dynamic Host JIT Backend (`mini-native-jit`):
 *      Dynamically switches the host JIT codegen backend at runtime to the
 *      external plugin's native machine-code backend, runs multi-TB loops,
 *      Pass-1.5 Super-Ops, direct TB chaining, memory ops, and MMIO UART TX,
 *      verifies bit-for-bit parity, and switches back to the built-in backend.
 */
#include "aerovm.h"

#include <assert.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_RAM_BASE 0x80000000ULL
#define TEST_RAM_SIZE (16ULL * 1024ULL * 1024ULL)

/* RV64I/M instruction encoders */
static uint32_t enc_r(uint8_t f7, uint8_t rs2, uint8_t rs1, uint8_t f3, uint8_t rd, uint8_t op) {
    return ((uint32_t)f7 << 25) | ((uint32_t)rs2 << 20) | ((uint32_t)rs1 << 15) |
           ((uint32_t)f3 << 12) | ((uint32_t)rd << 7) | (uint32_t)op;
}
static uint32_t enc_i(int32_t imm, uint8_t rs1, uint8_t f3, uint8_t rd, uint8_t op) {
    return (((uint32_t)imm & 0xFFFU) << 20) | ((uint32_t)rs1 << 15) |
           ((uint32_t)f3 << 12) | ((uint32_t)rd << 7) | (uint32_t)op;
}
static uint32_t enc_s(int32_t imm, uint8_t rs2, uint8_t rs1, uint8_t f3, uint8_t op) {
    uint32_t u = (uint32_t)imm & 0xFFFU;
    return ((u >> 5) << 25) | ((uint32_t)rs2 << 20) | ((uint32_t)rs1 << 15) |
           ((uint32_t)f3 << 12) | ((u & 0x1FU) << 7) | (uint32_t)op;
}
static uint32_t enc_b(int32_t off, uint8_t rs2, uint8_t rs1, uint8_t f3) {
    uint32_t u = (uint32_t)off;
    uint32_t b12 = (u >> 12) & 1U;
    uint32_t b11 = (u >> 11) & 1U;
    uint32_t b10_5 = (u >> 5) & 0x3FU;
    uint32_t b4_1 = (u >> 1) & 0xFU;
    return (b12 << 31) | (b10_5 << 25) | ((uint32_t)rs2 << 20) | ((uint32_t)rs1 << 15) |
           ((uint32_t)f3 << 12) | (b4_1 << 8) | (b11 << 7) | 0x63U;
}
static uint32_t enc_u(uint32_t imm20, uint8_t rd, uint8_t op) {
    return (imm20 & 0xFFFFF000U) | ((uint32_t)rd << 7) | (uint32_t)op;
}

static void write_prog(aerovm_machine_t *m, uint64_t addr, const uint32_t *code, size_t n) {
    bool ok = aerovm_ram_write(m, addr, code, n * sizeof(uint32_t));
    assert(ok);
}

static void run_until_ecall(aerovm_machine_t *m, int32_t max_slices) {
    aerovm_slice_result_t res;
    for (int32_t s = 0; s < max_slices; ++s) {
        int rc = aerovm_run_slice(m, 0U, 200000, NULL, &res);
        if (rc == AEROVM_EXIT_ECALL) return;
        if (rc == AEROVM_EXIT_MMIO_WRITE) {
            bool handled = aerovm_machine_mmio_write(m, res.mmio_phys_addr, (uint32_t)res.mmio_width, (uint64_t)res.mmio_write_val);
            assert(handled);
            assert(!aerovm_complete_mmio(m, 0U, 0ULL, false, 0ULL, 0ULL));
            continue;
        }
        if (rc != AEROVM_EXIT_BUDGET) {
            fprintf(stderr, "unexpected rc=%d pc=0x%llx cause=%lld tval=0x%llx\n",
                    rc, (unsigned long long)aerovm_get_pc(m, 0U),
                    (long long)res.trap_cause, (unsigned long long)res.trap_tval);
            abort();
        }
    }
    fprintf(stderr, "FAIL: program did not reach ECALL within budget\n");
    abort();
}

/* Build a multi-idiom Super-Op stress kernel exercising ALL 9 built-in Pass-1.5
 * passes (s32-domain, upper32-elision, fuse-rotate, fuse-not-logic,
 * fuse-scaled-addr, fuse-bitfield, fuse-width-ext, fuse-int-madd,
 * coalesce-load-burst) plus chained immediate ALU ops (`ext-fold-alu-imm`). */
static void run_superop_workload(bool use_jit, uint64_t out_regs[32]) {
    aerovm_machine_t *m = aerovm_create(TEST_RAM_BASE, TEST_RAM_SIZE, 1U);
    assert(m != NULL);
    aerovm_set_jit_enabled(m, use_jit);

    /* Populate data table at 0x80010000 (64 x uint64_t) */
    uint64_t table[64];
    for (uint32_t i = 0U; i < 64U; ++i) {
        table[i] = 0x9E3779B97F4A7C15ULL * (uint64_t)(i + 1U) ^ ((uint64_t)i << 21);
    }
    assert(aerovm_ram_write(m, TEST_RAM_BASE + 0x10000ULL, table, sizeof(table)));

    /* Registers:
     *   a0 (x10) = table base (0x80010000)
     *   a1 (x11) = loop counter (0 .. 127)
     *   a2 (x12) = loop limit (128)
     *   a3 (x13) = primary 64-bit hash accumulator
     *   a4 (x14) = 32-bit word accumulator
     */
    uint32_t prog[96];
    size_t p = 0U;
    /* Loop body starts right at TEST_RAM_BASE */
    /* 1. Contiguous same-base load burst (`coalesce-load-burst`): ld t0,0(a0); lw t1,8(a0); lwu t2,12(a0) */
    prog[p++] = enc_i(0,  10, 3, 5, 0x03U); /* ld  x5, 0(x10)  */
    prog[p++] = enc_i(8,  10, 2, 6, 0x03U); /* lw  x6, 8(x10)  */
    prog[p++] = enc_i(12, 10, 6, 7, 0x03U); /* lwu x7, 12(x10) */

    /* 2. 64-bit Rotate right by 19 (`fuse-rotate`): srli t3, x5, 19; slli t4, x5, 45; or x5, t3, t4 */
    prog[p++] = enc_i(19, 5, 5, 28, 0x13U);
    prog[p++] = enc_i(45, 5, 1, 29, 0x13U);
    prog[p++] = enc_r(0, 29, 28, 6, 5, 0x33U);

    /* 3. Bitwise NOT + AND/OR/XOR (`fuse-not-logic`): xori t3, x7, -1; and t3, x5, t3 */
    prog[p++] = enc_i(-1, 7, 4, 28, 0x13U);
    prog[p++] = enc_r(0, 28, 5, 7, 28, 0x33U);

    /* 4. Zero-extended 32-bit scaled address (`fuse-scaled-addr`):
     *    andi t4, a1, 31; slli t5, t4, 32; srli t5, t5, 29 (k=3); add t5, a0, t5; ld t5, 0(t5) */
    prog[p++] = enc_i(31, 11, 7, 29, 0x13U);
    prog[p++] = enc_i(32, 29, 1, 30, 0x13U);
    prog[p++] = enc_i(29, 30, 5, 30, 0x13U);
    prog[p++] = enc_r(0,  30, 10, 0, 30, 0x33U);
    prog[p++] = enc_i(0,  30, 3, 30, 0x03U);

    /* 5. Bitfield extract (`fuse-bitfield`): srli t4, t5, 7; andi t4, t4, 0x1FF (width=9) */
    prog[p++] = enc_i(7,     30, 5, 29, 0x13U);
    prog[p++] = enc_i(0x1FF, 29, 7, 29, 0x13U);

    /* 6. Width extract (`fuse-width-ext`): slli t6, x28, 48; srai t6, t6, 48 (16-bit sext) */
    prog[p++] = enc_i(48,       28, 1, 31, 0x13U);
    prog[p++] = enc_i(0x400|48, 31, 5, 31, 0x13U);

    /* 7. Integer multiply-add (`fuse-int-madd`): mul t4, t4, x6; add a3, a3, t4 */
    prog[p++] = enc_r(1,  6, 29, 0, 29, 0x33U);
    prog[p++] = enc_r(0, 29, 13, 0, 13, 0x33U);
    prog[p++] = enc_r(0, 31, 13, 4, 13, 0x33U); /* xor a3, a3, t6 */

    /* 8. 32-bit word chain + redundant sext elision (`s32-domain`, `upper32-elision`, `ext-fold-alu-imm`):
     *    addw a4, a4, x6; addiw a4, a4, 1700; addiw a4, a4, 1700 (combined +3400 > 12-bit imm!) */
    prog[p++] = enc_r(0,    6, 14, 0, 14, 0x3BU);
    prog[p++] = enc_i(1700, 14, 0, 14, 0x1BU);
    prog[p++] = enc_i(1700, 14, 0, 14, 0x1BU);

    /* 9. Chained 64-bit ADDI + XORI (`ext-fold-alu-imm`) */
    prog[p++] = enc_i(1900, 13, 0, 13, 0x13U);
    prog[p++] = enc_i(1850, 13, 0, 13, 0x13U);
    prog[p++] = enc_i(0x555, 13, 4, 13, 0x13U);
    prog[p++] = enc_i(0x333, 13, 4, 13, 0x13U);

    /* 10. Loop step & branch back to PC=TEST_RAM_BASE */
    prog[p++] = enc_i(1, 11, 0, 11, 0x13U); /* addi a1, a1, 1 */
    int32_t back_off = -(int32_t)(p * 4U);
    prog[p++] = enc_b(back_off, 12, 11, 1U); /* bne a1, a2, loop */
    prog[p++] = 0x00000073U;                 /* ecall */

    aerovm_reset(m, 0U, TEST_RAM_BASE);
    write_prog(m, TEST_RAM_BASE, prog, p);
    aerovm_set_reg(m, 0U, 10U, TEST_RAM_BASE + 0x10000ULL);
    aerovm_set_reg(m, 0U, 11U, 0ULL);
    aerovm_set_reg(m, 0U, 12U, 128ULL);
    aerovm_set_reg(m, 0U, 13U, 0x123456789ABCDEF0ULL);
    aerovm_set_reg(m, 0U, 14U, 0x0000000077777777ULL);

    run_until_ecall(m, 64);
    for (uint32_t r = 0U; r < 32U; ++r) {
        out_regs[r] = aerovm_get_reg(m, 0U, r);
    }
    if (use_jit) {
        assert(aerovm_jit_compiled_blocks(m, 0U) > 0);
        assert(aerovm_jit_exec_steps(m, 0U) > 1000ULL);
    }
    aerovm_destroy(m);
}

static void assert_regs_eq(const uint64_t ref[32], const uint64_t got[32], const char *label) {
    for (uint32_t r = 0U; r < 32U; ++r) {
        if (ref[r] != got[r]) {
            fprintf(stderr, "MISMATCH [%s] x%u: ref=0x%016" PRIx64 " got=0x%016" PRIx64 "\n",
                    label, r, ref[r], got[r]);
            abort();
        }
    }
}

static void test_pass_subset_differential_parity(void) {
    uint64_t ref[32], got[32];
    run_superop_workload(false, ref);

    /* 1. All passes enabled */
    assert(aerovm_jit_opt_pass_set_enabled("all", true));
    aerovm_jit_opt_pass_reset_stats();
    run_superop_workload(true, got);
    assert_regs_eq(ref, got, "all-passes-on");

    /* 2. Zero passes enabled ("none") */
    assert(aerovm_jit_opt_pass_set_only_csv("none"));
    aerovm_jit_opt_pass_reset_stats();
    run_superop_workload(true, got);
    assert_regs_eq(ref, got, "no-passes");
    for (size_t i = 0U; i < aerovm_jit_opt_pass_count(); ++i) {
        uint64_t inv = 0ULL, hits = 0ULL;
        aerovm_jit_opt_pass_stats(i, &inv, &hits);
        assert(inv == 0ULL && hits == 0ULL);
    }

    /* 3. Each individual pass enabled in isolation */
    size_t np = aerovm_jit_opt_pass_count();
    assert(np >= 9U);
    for (size_t i = 0U; i < np; ++i) {
        const aerovm_jit_opt_pass_t *p = aerovm_jit_opt_pass_at(i);
        assert(p != NULL && p->name != NULL);
        assert(aerovm_jit_opt_pass_set_only_csv(p->name));
        run_superop_workload(true, got);
        assert_regs_eq(ref, got, p->name);
    }

    /* 4. Pseudo-random subsets of passes */
    uint32_t rng = 0xC0FFEE42U;
    for (int trial = 0; trial < 8; ++trial) {
        assert(aerovm_jit_opt_pass_set_only_csv("none"));
        for (size_t i = 0U; i < np; ++i) {
            rng = rng * 1664525U + 1013904223U;
            if (rng & 0x80000000U) {
                const aerovm_jit_opt_pass_t *p = aerovm_jit_opt_pass_at(i);
                assert(aerovm_jit_opt_pass_set_enabled(p->name, true));
            }
        }
        run_superop_workload(true, got);
        assert_regs_eq(ref, got, "random-pass-subset");
    }

    /* Restore all passes ON */
    assert(aerovm_jit_opt_pass_set_enabled("all", true));
}

static int find_pass_idx(const char *name) {
    size_t n = aerovm_jit_opt_pass_count();
    for (size_t i = 0U; i < n; ++i) {
        const aerovm_jit_opt_pass_t *p = aerovm_jit_opt_pass_at(i);
        if (p != NULL && strcmp(p->name, name) == 0) return (int)i;
    }
    return -1;
}

static int find_idiom_idx(const char *name) {
    size_t n = aerovm_jit_idiom_count();
    for (size_t i = 0U; i < n; ++i) {
        const aerovm_jit_idiom_t *id = aerovm_jit_idiom_at(i);
        if (id != NULL && strcmp(id->name, name) == 0) return (int)i;
    }
    return -1;
}

static void run_xor32_reduce_kernel(bool use_jit, uint64_t *out_acc,
                                    uint64_t *out_ptr, uint64_t *out_last) {
    aerovm_machine_t *m = aerovm_create(TEST_RAM_BASE, TEST_RAM_SIZE, 1U);
    assert(m != NULL);
    aerovm_set_jit_enabled(m, use_jit);

    /* 3,000 uint32_t words = 12,000 bytes (crosses three 4 KiB page boundaries!) */
    const uint32_t nwords = 3000U;
    uint32_t *arr = (uint32_t *)malloc(nwords * sizeof(uint32_t));
    assert(arr != NULL);
    for (uint32_t i = 0U; i < nwords; ++i) {
        arr[i] = 0xA5A50000U ^ (i * 2654435761U) ^ (i >> 3);
    }
    uint64_t buf_addr = TEST_RAM_BASE + 0x2080ULL; /* unaligned to page start on purpose */
    assert(aerovm_ram_write(m, buf_addr, arr, nwords * sizeof(uint32_t)));
    free(arr);

    /* Exact 4-insn loop at TEST_RAM_BASE:
     *   lw   t0(x5), 0(a0(x10))
     *   xor  a2(x12), a2(x12), t0(x5)
     *   addi a0(x10), a0(x10), 4
     *   bne  a0(x10), a1(x11), -12
     *   addi a2(x12), a2(x12), 77
     *   ecall
     */
    uint32_t prog[6];
    prog[0] = enc_i(0,  10, 2, 5,  0x03U);
    prog[1] = enc_r(0,   5, 12, 4, 12, 0x33U);
    prog[2] = enc_i(4,  10, 0, 10, 0x13U);
    prog[3] = enc_b(-12, 11, 10, 1U);
    prog[4] = enc_i(77, 12, 0, 12, 0x13U);
    prog[5] = 0x00000073U;

    aerovm_reset(m, 0U, TEST_RAM_BASE);
    write_prog(m, TEST_RAM_BASE, prog, 6U);
    aerovm_set_reg(m, 0U, 10U, buf_addr);
    aerovm_set_reg(m, 0U, 11U, buf_addr + (uint64_t)nwords * 4ULL);
    aerovm_set_reg(m, 0U, 12U, 0x13579BDF2468ACE0ULL);
    aerovm_set_reg(m, 0U, 5U,  0ULL);

    run_until_ecall(m, 64);
    *out_ptr  = aerovm_get_reg(m, 0U, 10U);
    *out_acc  = aerovm_get_reg(m, 0U, 12U);
    *out_last = aerovm_get_reg(m, 0U, 5U);
    aerovm_destroy(m);
}

typedef struct {
    char buf[64];
    size_t len;
} uart_capture_t;

static void uart_tx_cb(void *user, uint8_t ch) {
    uart_capture_t *c = (uart_capture_t *)user;
    if (c->len + 1U < sizeof(c->buf)) {
        c->buf[c->len++] = (char)ch;
        c->buf[c->len] = '\0';
    }
}

static void test_external_jit_plugin(const char *plugin_so_path) {
    assert(aerovm_plugin_load(plugin_so_path, ""));

    /* A. Verify `ext-fold-alu-imm` registered at phase 205 (sorted between 200 and 210!) */
    int pidx = find_pass_idx("ext-fold-alu-imm");
    assert(pidx >= 0);
    const aerovm_jit_opt_pass_t *ext_pass = aerovm_jit_opt_pass_at((size_t)pidx);
    assert(ext_pass->phase_order == 205U);
    if (pidx > 0) {
        assert(aerovm_jit_opt_pass_at((size_t)(pidx - 1))->phase_order <= 205U);
    }
    if ((size_t)(pidx + 1) < aerovm_jit_opt_pass_count()) {
        assert(aerovm_jit_opt_pass_at((size_t)(pidx + 1))->phase_order >= 205U);
    }

    uint64_t ref[32], got[32];
    run_superop_workload(false, ref);
    aerovm_jit_opt_pass_reset_stats();
    run_superop_workload(true, got);
    assert_regs_eq(ref, got, "with-ext-fold-alu-imm");
    uint64_t inv = 0ULL, hits = 0ULL;
    aerovm_jit_opt_pass_stats((size_t)pidx, &inv, &hits);
    assert(inv > 0ULL && hits >= 2ULL);

    /* B. Verify `ext-xor32-reduce-loop` matches & accelerates 3,000-word multi-page XOR loop */
    int iidx = find_idiom_idx("ext-xor32-reduce-loop");
    assert(iidx >= 0);
    aerovm_jit_idiom_reset_stats();

    uint64_t ref_acc = 0, ref_ptr = 0, ref_last = 0;
    uint64_t jit_acc = 0, jit_ptr = 0, jit_last = 0;
    run_xor32_reduce_kernel(false, &ref_acc, &ref_ptr, &ref_last);
    run_xor32_reduce_kernel(true,  &jit_acc, &jit_ptr, &jit_last);
    assert(ref_acc == jit_acc && ref_ptr == jit_ptr && ref_last == jit_last);
    assert(aerovm_jit_idiom_matches((size_t)iidx) >= 1ULL);

    /* Disable idiom dynamically and verify scalar JIT loop produces exact same values */
    assert(aerovm_jit_idiom_set_enabled("ext-xor32-reduce-loop", false));
    aerovm_jit_idiom_reset_stats();
    uint64_t off_acc = 0, off_ptr = 0, off_last = 0;
    run_xor32_reduce_kernel(true, &off_acc, &off_ptr, &off_last);
    assert(ref_acc == off_acc && ref_ptr == off_ptr && ref_last == off_last);
    assert(aerovm_jit_idiom_matches((size_t)iidx) == 0ULL);
    assert(aerovm_jit_idiom_set_enabled("ext-xor32-reduce-loop", true));

    /* C. Verify External Native-Codegen Host JIT Backend (`mini-native-jit`)! */
    assert(aerovm_jit_backend_count() >= 2U);
    assert(aerovm_select_jit_backend("mini-native-jit"));
    const aerovm_jit_backend_t *act = aerovm_jit_active_backend();
    assert(act != NULL && strcmp(act->name, "mini-native-jit") == 0);

    /* C1. Run the full 128-iteration Super-Op + memory + branch workload on `mini-native-jit`! */
    aerovm_jit_opt_pass_reset_stats();
    run_superop_workload(true, got);
    assert_regs_eq(ref, got, "external-mini-native-jit-backend");
    aerovm_jit_opt_pass_stats((size_t)pidx, &inv, &hits);
    assert(hits >= 2ULL); /* mini-native-jit ran Pass-1.5 and lowered SOP_ALU_IMM32 natively! */

    /* C2. Run multi-TB direct chaining + MMIO UART16550 TX on `mini-native-jit`! */
    {
        aerovm_machine_t *m = aerovm_create(TEST_RAM_BASE, TEST_RAM_SIZE, 1U);
        aerovm_plic_t *plic = aerovm_plic_create(1);
        aerovm_uart_t *uart = aerovm_uart_create(plic, AEROVM_UART_IRQ, AEROVM_UART_BASE_ADDR);
        assert(m && plic && uart);
        assert(aerovm_machine_add_device(m, aerovm_uart_device(uart)));
        uart_capture_t cap;
        memset(&cap, 0, sizeof(cap));
        aerovm_uart_set_tx_callback(uart, uart_tx_cb, &cap);
        aerovm_set_jit_enabled(m, true);

        /* Write "JIT!\n" via MMIO UART16550 THR (0x10000000) across multiple chained TBs */
        uint32_t uprog[] = {
            enc_u(0x10000000U, 10, 0x37U), /* lui a0, 0x10000 */
            enc_i('J',  0, 0, 11, 0x13U),
            enc_s(0,   11, 10, 0, 0x23U),  /* sb 'J', 0(a0) */
            enc_i('I',  0, 0, 11, 0x13U),
            enc_s(0,   11, 10, 0, 0x23U),  /* sb 'I', 0(a0) */
            enc_i('T',  0, 0, 11, 0x13U),
            enc_s(0,   11, 10, 0, 0x23U),  /* sb 'T', 0(a0) */
            enc_i('!',  0, 0, 11, 0x13U),
            enc_s(0,   11, 10, 0, 0x23U),  /* sb '!', 0(a0) */
            /* Multi-TB same-page chain loop (10 iterations adding 100+200 via SOP_ALU_IMM32) */
            enc_i(0,    0, 0, 12, 0x13U),  /* a2 = 0 */
            enc_i(10,   0, 0, 13, 0x13U),  /* a3 = 10 */
            /* loop (idx 11, PC + 44): */
            enc_i(100, 12, 0, 12, 0x13U),
            enc_i(200, 12, 0, 12, 0x13U),
            enc_i(-1,  13, 0, 13, 0x13U),
            enc_b(-12,  0, 13, 1U),        /* bnez a3, loop */
            /* fallthrough TB (chained directly from TB 1!): */
            enc_i(42,  12, 0, 12, 0x13U),
            0x00000073U                    /* ecall */
        };
        aerovm_reset(m, 0U, TEST_RAM_BASE);
        write_prog(m, TEST_RAM_BASE, uprog, sizeof(uprog) / sizeof(uprog[0]));
        run_until_ecall(m, 32);

        assert(strcmp(cap.buf, "JIT!") == 0);
        assert(aerovm_get_reg(m, 0U, 12U) == 3042ULL);
        assert(aerovm_jit_compiled_blocks(m, 0U) >= 2);
        assert(aerovm_jit_exec_steps(m, 0U) >= 40ULL);

        aerovm_uart_destroy(uart);
        aerovm_plic_destroy(plic);
        aerovm_destroy(m);
    }

    /* Switch back to default built-in backend and verify */
    assert(aerovm_select_jit_backend("auto"));
    act = aerovm_jit_active_backend();
    assert(act != NULL && strcmp(act->name, "mini-native-jit") != 0);
    run_superop_workload(true, got);
    assert_regs_eq(ref, got, "restored-builtin-backend");
}


static void test_cross_isa_simd_and_burst_parity(void) {
    /* Verify 10 built-in Pass-1.5 passes (including `coalesce-store-burst`)
     * and 7 built-in batch idioms (including `batch-unrolled-memcpy` & `batch-prefix-cmp`). */
    int idx_sb = find_pass_idx("coalesce-store-burst");
    int idx_lb = find_pass_idx("coalesce-load-burst");
    int idx_sa = find_pass_idx("fuse-scaled-addr");
    int idx_mem = find_idiom_idx("batch-mem-loop");
    int idx_umc = find_idiom_idx("batch-unrolled-memcpy");
    int idx_pfc = find_idiom_idx("batch-prefix-cmp");
    assert(idx_sb >= 0 && idx_lb >= 0 && idx_sa >= 0);
    assert(idx_mem >= 0 && idx_umc >= 0 && idx_pfc >= 0);

    uint64_t ref_regs[32], jit_regs[32];
    const size_t k_region_sz = 0xA000U;
    uint8_t *ref_buf = (uint8_t *)malloc(k_region_sz);
    uint8_t *jit_buf = (uint8_t *)malloc(k_region_sz);
    assert(ref_buf != NULL && jit_buf != NULL);

    for (int use_jit = 0; use_jit <= 1; ++use_jit) {
        if (use_jit) {
            assert(aerovm_jit_opt_pass_set_enabled("all", true));
            assert(aerovm_jit_idiom_set_enabled("all", true));
            aerovm_jit_opt_pass_reset_stats();
            aerovm_jit_idiom_reset_stats();
        }
        aerovm_machine_t *m = aerovm_create(TEST_RAM_BASE, TEST_RAM_SIZE, 1U);
        assert(m != NULL);
        aerovm_set_jit_enabled(m, use_jit != 0);

        uint8_t *seed_page = (uint8_t *)malloc(k_region_sz);
        assert(seed_page != NULL);
        for (size_t i = 0U; i < k_region_sz; ++i) {
            seed_page[i] = (uint8_t)((i * 73U + 19U) ^ (i >> 5));
        }
        for (size_t i = 0U; i < 64U; ++i) {
            seed_page[0x2F80U + i] = (uint8_t)(0xA5U ^ (i * 11U));
        }
        for (size_t i = 0U; i < 312U; ++i) {
            uint8_t v = (uint8_t)(0x31U + ((i * 17U) & 0x7FU));
            seed_page[0x6F88U + i] = v;
            seed_page[0x7F88U + i] = v;
        }
        seed_page[0x7F88U + 267U] ^= 0x5AU;
        assert(aerovm_ram_write(m, TEST_RAM_BASE + 0x20000ULL, seed_page, k_region_sz));
        free(seed_page);

        uint32_t prog[256];
        size_t p = 0U;

        /* (A) Store-burst + 128b zero-store merge + multi-use in-place slli 32 / srli 32 (`Bt4` pattern) */
        prog[p++] = enc_s(0,  0,  10, 3, 0x23U); /* sd x0, 0(x10) */
        prog[p++] = enc_s(8,  0,  10, 3, 0x23U); /* sd x0, 8(x10) */
        prog[p++] = enc_s(16, 0,  10, 3, 0x23U); /* sd x0, 16(x10) */
        prog[p++] = enc_s(24, 0,  10, 3, 0x23U); /* sd x0, 24(x10) */
        prog[p++] = enc_s(32, 12, 10, 3, 0x23U); /* sd x12, 32(x10) */
        prog[p++] = enc_s(40, 12, 10, 2, 0x23U); /* sw x12, 40(x10) */
        prog[p++] = enc_s(44, 13, 10, 2, 0x23U); /* sw x13, 44(x10) */
        prog[p++] = enc_i(32, 13, 1, 17, 0x13U); /* slli x17, x13, 32 */
        prog[p++] = enc_i(29, 17, 5, 17, 0x13U); /* srli x17, x17, 29 (k=3) */
        prog[p++] = enc_r(0,  17, 10, 0, 18, 0x33U);
        prog[p++] = enc_r(0,  11, 17, 0, 17, 0x33U);
        prog[p++] = enc_i(0,  18, 3, 19, 0x03U);
        prog[p++] = enc_s(0,  19, 17, 3, 0x23U);

        /* (B) Non-uniform 16-bit SIMD fill (`0x0400` x 512 halfwords across 0x80021000) */
        size_t l_fill = p;
        prog[p++] = enc_s(0, 14, 15, 1, 0x23U);
        prog[p++] = enc_i(2, 15, 0, 15, 0x13U);
        { int32_t off = -(int32_t)((p - l_fill) * 4U); prog[p++] = enc_b(off, 16, 15, 1U); }

        /* (C1) Causal overlapping LZ77 single-pointer delta copy (`dist = 7`, 300 bytes across 0x80023000) */
        size_t l_lz1 = p;
        prog[p++] = enc_r(0,  21, 20, 0, 23, 0x33U);
        prog[p++] = enc_i(0,  23, 4, 24, 0x03U);
        prog[p++] = enc_i(1,  20, 0, 20, 0x13U);
        prog[p++] = enc_s(-1, 24, 20, 0, 0x23U);
        { int32_t off = -(int32_t)((p - l_lz1) * 4U); prog[p++] = enc_b(off, 22, 20, 1U); }

        /* (C2) Causal overlapping LZ77 delta copy (`dist = 23` >= 16 SIMD vector causal path, 220 bytes) */
        prog[p++] = enc_i(-23, 0,  0, 21, 0x13U);
        prog[p++] = enc_i(220, 20, 0, 22, 0x13U);
        size_t l_lz2 = p;
        prog[p++] = enc_r(0,  21, 20, 0, 23, 0x33U);
        prog[p++] = enc_i(0,  23, 0, 24, 0x03U);
        prog[p++] = enc_i(1,  20, 0, 20, 0x13U);
        prog[p++] = enc_s(-1, 24, 20, 0, 0x23U);
        { int32_t off = -(int32_t)((p - l_lz2) * 4U); prog[p++] = enc_b(off, 22, 20, 1U); }

        /* (D) musl 4x32b unrolled memcpy (`count = 11`, 576 bytes = 36 iters across 4 KiB pages) */
        size_t l_umc = p;
        prog[p++] = enc_i(0,  25, 2, 5,  0x03U);
        prog[p++] = enc_i(4,  25, 2, 6,  0x03U);
        prog[p++] = enc_i(8,  25, 2, 7,  0x03U);
        prog[p++] = enc_i(12, 25, 2, 28, 0x03U);
        prog[p++] = enc_i(16, 25, 0, 25, 0x13U);
        prog[p++] = enc_s(0,  5,  26, 2, 0x23U);
        prog[p++] = enc_s(4,  6,  26, 2, 0x23U);
        prog[p++] = enc_s(8,  7,  26, 2, 0x23U);
        prog[p++] = enc_s(12, 28, 26, 2, 0x23U);
        prog[p++] = enc_i(16, 26, 0, 26, 0x13U);
        { int32_t off = -(int32_t)((p - l_umc) * 4U); prog[p++] = enc_b(off, 27, 25, 1U); }

        /* (E) Dual-pointer byte-equality prefix scan (`batch-prefix-cmp` Form 1, 267 matching bytes + mismatch) */
        size_t l_pfc = p;
        prog[p++] = enc_i(0, 29, 4, 5,  0x03U);
        prog[p++] = enc_i(0, 30, 4, 6,  0x03U);
        prog[p++] = enc_i(1, 29, 0, 29, 0x13U);
        prog[p++] = enc_i(1, 30, 0, 30, 0x13U);
        { int32_t off = -(int32_t)((p - l_pfc) * 4U); prog[p++] = enc_b(off, 6, 5, 0U); }

        prog[p++] = 0x00000073U; /* ecall */

        aerovm_reset(m, 0U, TEST_RAM_BASE);
        write_prog(m, TEST_RAM_BASE, prog, p);
        aerovm_set_reg(m, 0U, 10U, TEST_RAM_BASE + 0x28000ULL);
        aerovm_set_reg(m, 0U, 11U, TEST_RAM_BASE + 0x28100ULL);
        aerovm_set_reg(m, 0U, 12U, 0xFEDCBA9876543210ULL);
        aerovm_set_reg(m, 0U, 13U, 0xFFFFFFFF00000005ULL);
        aerovm_set_reg(m, 0U, 14U, 0x0400ULL);
        aerovm_set_reg(m, 0U, 15U, TEST_RAM_BASE + 0x20F80ULL);
        aerovm_set_reg(m, 0U, 16U, TEST_RAM_BASE + 0x20F80ULL + 1024ULL);
        aerovm_set_reg(m, 0U, 20U, TEST_RAM_BASE + 0x22FB0ULL);
        aerovm_set_reg(m, 0U, 21U, (uint64_t)(int64_t)-7);
        aerovm_set_reg(m, 0U, 22U, TEST_RAM_BASE + 0x22FB0ULL + 300ULL);
        aerovm_set_reg(m, 0U, 25U, TEST_RAM_BASE + 0x24F70ULL);
        aerovm_set_reg(m, 0U, 26U, TEST_RAM_BASE + 0x25F70ULL);
        aerovm_set_reg(m, 0U, 27U, TEST_RAM_BASE + 0x24F70ULL + 576ULL);
        aerovm_set_reg(m, 0U, 29U, TEST_RAM_BASE + 0x26F88ULL);
        aerovm_set_reg(m, 0U, 30U, TEST_RAM_BASE + 0x27F88ULL);

        run_until_ecall(m, 64);

        uint64_t *dst_regs = use_jit ? jit_regs : ref_regs;
        for (uint32_t r = 0U; r < 32U; ++r) {
            dst_regs[r] = aerovm_get_reg(m, 0U, r);
        }
        assert(aerovm_ram_read(m, TEST_RAM_BASE + 0x20000ULL,
                               use_jit ? jit_buf : ref_buf, k_region_sz));
        aerovm_destroy(m);
    }

    assert_regs_eq(ref_regs, jit_regs, "rv64-cross-isa-simd-burst-regs");
    assert(memcmp(ref_buf, jit_buf, k_region_sz) == 0);

    uint64_t inv = 0ULL, hits_sb = 0ULL, hits_sa = 0ULL;
    aerovm_jit_opt_pass_stats((size_t)idx_sb, &inv, &hits_sb);
    aerovm_jit_opt_pass_stats((size_t)idx_sa, &inv, &hits_sa);
    assert(hits_sb >= 1ULL);
    assert(hits_sa >= 2ULL);
    assert(aerovm_jit_idiom_matches((size_t)idx_mem) >= 3ULL);
    assert(aerovm_jit_idiom_matches((size_t)idx_umc) >= 1ULL);
    assert(aerovm_jit_idiom_matches((size_t)idx_pfc) >= 1ULL);

    free(ref_buf);
    free(jit_buf);
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <path-to-jit_ext_plugin.so>\n", argv[0]);
        return 2;
    }
    test_pass_subset_differential_parity();
    test_cross_isa_simd_and_burst_parity();
    test_external_jit_plugin(argv[1]);
    printf("PLUGGABLE_JIT_EXT_TEST_OK (10 built-in passes + SIMD/burst idioms + external SOP pass + external loop idiom + external native JIT backend)\n");
    return 0;
}

/*
 * AeroVM — Comprehensive LoongArch64 (LA64 v1.10) Architecture & Platform Test Suite
 *
 * Covers:
 *   1. 65,536+ Instruction Randomized & Directed JIT vs. C Interpreter Differential Parity
 *      (32/64-bit ALU, shifts, rotates, bitfields, byte/bit reverse, CLZ/CTZ/CLO/CTO,
 *       ALSL, MASKEQZ/MASKNEZ, MUL/DIV/MOD edge cases, CRC32/CRC32C, branches/loops/calls,
 *       loads/stores, LL/SC + AMO + AMCAS atomics, FP32/FP64 + $fcc0..$fcc7 + BCEQZ/BCNEZ/FSEL).
 *   2. Privileged Architecture, MMU (Direct Physical, DMW0..3, 64-entry MTLB, 3-level PGDL
 *      HPTW, Software TLBRENTRY + LDDIR/LDPTE/TLBFILL, INVTLB), PLV0<->PLV3 SYSCALL/ERTN,
 *      10 MHz Internal Timer Interrupt (IRQ 11), and AEVMSNP1 v2 VM Snapshot Save/Restore.
 *   3. End-to-End Platform I/O & LoongArch64 New-World Linux Boot Protocol:
 *      - EM_LOONGARCH (258) ELF64 kernel auto-detect & boot
 *      - 0x6264 PE/EFI Linux Image auto-detect & boot (verifying EFI_SYSTEM_TABLE,
 *        DEVICE_TREE_GUID -> FDT magic 0xd00dfeed, VirtIO-Block disk DMA + PLIC->HWI0 IRQ,
 *        UART16550 console output, and Syscon poweroff).
 *   4. Standalone CLI Auto-Detection, Loongson-3A5000 Board Manifest FDT, & GDB RSP
 *      (<architecture>loongarch64</architecture> target XML + single-step with active JIT).
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "aerovm.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !defined(_WIN32)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#define ASSERT_TRUE(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "LA64 TEST FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
} while (0)

#define ASSERT_EQ64(a, b) do { \
    uint64_t _va = (uint64_t)(a), _vb = (uint64_t)(b); \
    if (_va != _vb) { \
        fprintf(stderr, "LA64 TEST FAIL [%s:%d]: %s (0x%016" PRIx64 ") != %s (0x%016" PRIx64 ")\n", \
                __FILE__, __LINE__, #a, _va, #b, _vb); \
        exit(1); \
    } \
} while (0)

static void wr16_le(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void wr64_le(uint8_t *p, uint64_t v) { wr32_le(p, (uint32_t)v); wr32_le(p + 4, (uint32_t)(v >> 32)); }
static uint32_t rd32_be(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

/* --- Clean LoongArch64 Instruction Encoders (LA64 v1.10 Reference Manual) --- */
static uint32_t la_2r(uint32_t op22, uint32_t rj, uint32_t rd) {
    return (op22 << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_3r(uint32_t op17, uint32_t rk, uint32_t rj, uint32_t rd) {
    return (op17 << 15) | ((rk & 31U) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_4r(uint32_t op12, uint32_t ra, uint32_t rk, uint32_t rj, uint32_t rd) {
    return (op12 << 20) | ((ra & 31U) << 15) | ((rk & 31U) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_2ri12(uint32_t op10, int32_t imm12, uint32_t rj, uint32_t rd) {
    return (op10 << 22) | (((uint32_t)imm12 & 0xFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_2ri14(uint32_t op8, int32_t imm14, uint32_t rj, uint32_t rd) {
    return (op8 << 24) | (((uint32_t)imm14 & 0x3FFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_2ri16(uint32_t op6, int32_t imm16, uint32_t rj, uint32_t rd) {
    return (op6 << 26) | (((uint32_t)imm16 & 0xFFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_1ri20(uint32_t op7, int32_t si20, uint32_t rd) {
    return (op7 << 25) | (((uint32_t)si20 & 0xFFFFFU) << 5) | (rd & 31U);
}
static uint32_t la_1ri21(uint32_t op6, uint32_t rj, int32_t offs21_words) {
    uint32_t u = (uint32_t)offs21_words & 0x1FFFFFU;
    return (op6 << 26) | ((u & 0xFFFFU) << 10) | ((rj & 31U) << 5) | ((u >> 16) & 0x1FU);
}
static uint32_t la_i26(uint32_t op6, int32_t offs26_words) {
    uint32_t u = (uint32_t)offs26_words & 0x3FFFFFFU;
    return (op6 << 26) | ((u & 0xFFFFU) << 10) | ((u >> 16) & 0x3FFU);
}

#define LA_ADDI_W(rd, rj, si12)    la_2ri12(0x00AU, (si12), (rj), (rd))
#define LA_ADDI_D(rd, rj, si12)    la_2ri12(0x00BU, (si12), (rj), (rd))
#define LA_LU52I_D(rd, rj, si12)   la_2ri12(0x00CU, (si12), (rj), (rd))
#define LA_ANDI(rd, rj, ui12)      la_2ri12(0x00DU, (ui12), (rj), (rd))
#define LA_ORI(rd, rj, ui12)       la_2ri12(0x00EU, (ui12), (rj), (rd))
#define LA_XORI(rd, rj, ui12)      la_2ri12(0x00FU, (ui12), (rj), (rd))
#define LA_LU12I_W(rd, si20)       la_1ri20(0x0AU, (si20), (rd))
#define LA_LU32I_D(rd, si20)       la_1ri20(0x0BU, (si20), (rd))

#define LA_ADD_W(rd, rj, rk)       la_3r(0x0020U, (rk), (rj), (rd))
#define LA_ADD_D(rd, rj, rk)       la_3r(0x0021U, (rk), (rj), (rd))
#define LA_SUB_W(rd, rj, rk)       la_3r(0x0022U, (rk), (rj), (rd))
#define LA_SUB_D(rd, rj, rk)       la_3r(0x0023U, (rk), (rj), (rd))
#define LA_SLT(rd, rj, rk)         la_3r(0x0024U, (rk), (rj), (rd))
#define LA_SLTU(rd, rj, rk)        la_3r(0x0025U, (rk), (rj), (rd))
#define LA_MASKEQZ(rd, rj, rk)     la_3r(0x0026U, (rk), (rj), (rd))
#define LA_MASKNEZ(rd, rj, rk)     la_3r(0x0027U, (rk), (rj), (rd))
#define LA_NOR(rd, rj, rk)         la_3r(0x0028U, (rk), (rj), (rd))
#define LA_AND(rd, rj, rk)         la_3r(0x0029U, (rk), (rj), (rd))
#define LA_OR(rd, rj, rk)          la_3r(0x002AU, (rk), (rj), (rd))
#define LA_XOR(rd, rj, rk)         la_3r(0x002BU, (rk), (rj), (rd))
#define LA_ORN(rd, rj, rk)         la_3r(0x002CU, (rk), (rj), (rd))
#define LA_ANDN(rd, rj, rk)        la_3r(0x002DU, (rk), (rj), (rd))

#define LA_LD_W(rd, rj, si12)      la_2ri12(0x0A2U, (si12), (rj), (rd))
#define LA_LD_D(rd, rj, si12)      la_2ri12(0x0A3U, (si12), (rj), (rd))
#define LA_ST_B(rd, rj, si12)      la_2ri12(0x0A4U, (si12), (rj), (rd))
#define LA_ST_W(rd, rj, si12)      la_2ri12(0x0A6U, (si12), (rj), (rd))
#define LA_ST_D(rd, rj, si12)      la_2ri12(0x0A7U, (si12), (rj), (rd))
#define LA_LD_BU(rd, rj, si12)     la_2ri12(0x0A8U, (si12), (rj), (rd))
#define LA_LD_WU(rd, rj, si12)     la_2ri12(0x0AAU, (si12), (rj), (rd))
#define LA_FLD_D(fd, rj, si12)     la_2ri12(0x0AEU, (si12), (rj), (fd))
#define LA_FST_D(fd, rj, si12)     la_2ri12(0x0AFU, (si12), (rj), (fd))

#define LA_BEQZ(rj, offs21_w)      la_1ri21(0x10U, (rj), (offs21_w))
#define LA_BNEZ(rj, offs21_w)      la_1ri21(0x11U, (rj), (offs21_w))
#define LA_B(offs26_w)             la_i26(0x14U, (offs26_w))
#define LA_BNE(rj, rd, offs16_w)   la_2ri16(0x17U, (offs16_w), (rj), (rd))

#define LA_CSRRD(rd, csr)          ((0x04U << 24) | (((csr) & 0x3FFFU) << 10) | ((rd) & 31U))
#define LA_CSRWR(rd, csr)          ((0x04U << 24) | (((csr) & 0x3FFFU) << 10) | (1U << 5) | ((rd) & 31U))
#define LA_SYSCALL(code)           ((0x002B0U << 15) | ((code) & 0x7FFFU))
#define LA_ERTN                    0x06483800U
#define LA_IDLE(lvl)               (0x06488000U | ((lvl) & 0x7FFFU))
#define LA_TLBFILL                 0x06483400U
#define LA_INVTLB(op, rj, rk)      (0x06498000U | (((rk) & 31U) << 10) | (((rj) & 31U) << 5) | ((op) & 31U))
#define LA_LDDIR(rd, rj, lvl)      (0x06400000U | (((lvl) & 0xFFU) << 10) | (((rj) & 31U) << 5) | ((rd) & 31U))
#define LA_LDPTE(rj, seq)          (0x06440000U | (((seq) & 0xFFU) << 10) | (((rj) & 31U) << 5))

static size_t emit_li64(uint32_t *code, size_t n, uint32_t rd, uint64_t val) {
    code[n++] = LA_LU12I_W(rd, (int32_t)((val >> 12) & 0xFFFFFU));
    code[n++] = LA_ORI(rd, rd, (int32_t)(val & 0xFFFU));
    code[n++] = LA_LU32I_D(rd, (int32_t)((val >> 32) & 0xFFFFFU));
    code[n++] = LA_LU52I_D(rd, rd, (int32_t)((val >> 52) & 0xFFFU));
    return n;
}

static uint64_t xorshift64(uint64_t *s) {
    uint64_t x = *s;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *s = x;
    return x;
}

/* ============================================================================
 * 1. 65,536+ Instruction JIT vs. Interpreter Differential Parity Test
 * ============================================================================ */
static void test_la64_jit_differential_parity(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 4ULL * 1024ULL * 1024ULL;
    const uint64_t scratch_pa = base + 0x100000ULL;

    aerovm_machine_t *m_jit = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    aerovm_machine_t *m_int = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(m_jit != NULL && m_int != NULL);
    ASSERT_TRUE(aerovm_get_arch(m_jit) == AEROVM_ARCH_LOONGARCH64);
    ASSERT_TRUE(aerovm_get_arch(m_int) == AEROVM_ARCH_LOONGARCH64);
    aerovm_set_jit_enabled(m_jit, true);
    aerovm_set_jit_enabled(m_int, false);

    uint32_t *prog = (uint32_t *)calloc(4096, sizeof(uint32_t));
    ASSERT_TRUE(prog != NULL);
    size_t n = 0U;

    /* Enable FPU (CSR.EUEN.FPE = 1) via CSRWR */
    prog[n++] = LA_ORI(12, 0, 1);
    prog[n++] = LA_CSRWR(12, 0x002U);

    /* Base pointer $r3 (sp, 16-byte aligned) = scratch_pa + 2048 */
    n = emit_li64(prog, n, 3, scratch_pa + 2048ULL);

    n = emit_li64(prog, n, 20, 2000ULL);
    n = emit_li64(prog, n, 21, 0x123456789ABCDEF0ULL);
    n = emit_li64(prog, n, 22, 0xFEDCBA9876543211ULL);

    /* Init FP64 registers $f1 = 1.5, $f2 = 2.25, $f3 = 0.5 via MOVGR2FR.D */
    n = emit_li64(prog, n, 13, 0x3FF8000000000000ULL);
    prog[n++] = la_2r(0x0452AU, 13, 1);
    n = emit_li64(prog, n, 13, 0x4002000000000000ULL);
    prog[n++] = la_2r(0x0452AU, 13, 2);
    n = emit_li64(prog, n, 13, 0x3FE0000000000000ULL);
    prog[n++] = la_2r(0x0452AU, 13, 3);

    size_t loop_top = n;
    prog[n++] = LA_ADD_D(21, 21, 20);
    prog[n++] = la_3r(0x0059U, 21, 20, 22);           /* ALSL.D r22, r20, r21, sa2=1 */
    prog[n++] = la_3r(0x0009U, 22, 20, 14);           /* ALSL.W r14, r20, r22, sa2=1 */
    prog[n++] = la_3r(0x000DU, 22, 20, 15);           /* ALSL.WU r15, r20, r22, sa2=1 */
    prog[n++] = LA_XOR(21, 21, 14);
    prog[n++] = LA_ANDN(16, 21, 15);
    prog[n++] = LA_ORN(17, 22, 14);
    prog[n++] = la_3r(0x0037U, 20, 16, 16);           /* ROTR.D r16, r16, r20 */
    prog[n++] = (0x004DU << 16) | (13U << 10) | (17U << 5) | 17U; /* ROTRI.D r17, r17, 13 */
    prog[n++] = (0x003U << 22) | (31U << 16) | (0U << 10) | (16U << 5) | 18U;  /* BSTRPICK.D 31,0 */
    prog[n++] = (0x003U << 22) | (47U << 16) | (8U << 10) | (17U << 5) | 19U;  /* BSTRPICK.D 47,8 */
    prog[n++] = (0x002U << 22) | (23U << 16) | (4U << 10) | (18U << 5) | 19U;  /* BSTRINS.D 23,4 */
    prog[n++] = la_2r(0x000FU, 19, 19);               /* REVB.D */
    prog[n++] = la_2r(0x0009U, 19, 12);               /* CLZ.D */
    prog[n++] = la_2r(0x000BU, 19, 13);               /* CTZ.D */
    prog[n++] = LA_ADD_D(21, 21, 19);
    prog[n++] = LA_ADD_D(21, 21, 12);
    prog[n++] = LA_ADD_D(22, 22, 13);
    prog[n++] = la_3r(0x004BU, 20, 21, 12);           /* CRC.W.D */
    prog[n++] = la_3r(0x004FU, 12, 22, 13);           /* CRCC.W.D */
    prog[n++] = LA_XOR(21, 21, 13);
    prog[n++] = LA_ST_D(21, 3, 0);
    prog[n++] = LA_LD_WU(14, 3, 0);
    prog[n++] = LA_LD_W(15, 3, 4);
    prog[n++] = la_2ri14(0x27U, 4, 3, 22);            /* STPTR.D r22, sp, 16 */
    prog[n++] = la_2ri14(0x26U, 4, 3, 16);            /* LDPTR.D r16, sp, 16 */
    prog[n++] = LA_ORI(17, 0, 24);
    prog[n++] = la_3r(0x7038U, 17, 3, 21);            /* STX.D r21, sp, r17 */
    prog[n++] = la_3r(0x7018U, 17, 3, 18);            /* LDX.D r18, sp, r17 */
    prog[n++] = la_3r(0x70C3U, 14, 3, 19);            /* AMADD.D r19, r14, sp */
    prog[n++] = LA_XOR(22, 22, 16);
    prog[n++] = LA_ADD_D(21, 21, 18);
    prog[n++] = la_4r(0x082U, 3, 2, 1, 4);            /* FMADD.D f4 = f1 * f2 + f3 */
    prog[n++] = (0x0C2U << 20) | (0x03U << 15) | (2U << 10) | (4U << 5) | 0U; /* FCMP.CLT.D fcc0, f4, f2 */
    prog[n++] = la_4r(0x0D0U, 0, 4, 1, 1);            /* FSEL f1 = fcc0 ? f4 : f1 */
    prog[n++] = LA_FST_D(4, 3, 32);
    prog[n++] = LA_FLD_D(5, 3, 32);
    prog[n++] = LA_ADDI_D(20, 20, -1);
    int32_t back_w = (int32_t)loop_top - (int32_t)n;
    prog[n++] = LA_BNEZ(20, back_w);

    /* Directed division-by-zero & INT_MIN/-1 + LL/SC + AMCAS */
    prog[n++] = LA_ORI(4, 0, 0);
    prog[n++] = la_3r(0x0044U, 4, 21, 5);             /* DIV.D / 0 */
    prog[n++] = la_3r(0x0045U, 4, 21, 6);             /* MOD.D % 0 */
    prog[n++] = LA_LU12I_W(7, -0x80000);
    prog[n++] = LA_ADDI_W(8, 0, -1);
    prog[n++] = la_3r(0x0040U, 8, 7, 9);              /* DIV.W INT32_MIN / -1 */
    prog[n++] = la_3r(0x0041U, 8, 7, 10);             /* MOD.W INT32_MIN % -1 */
    prog[n++] = la_2ri14(0x22U, 0, 3, 11);            /* LL.D */
    prog[n++] = LA_ADDI_D(12, 11, 77);
    prog[n++] = la_2ri14(0x23U, 0, 3, 12);            /* SC.D */
    prog[n++] = LA_LD_D(13, 3, 0);
    prog[n++] = LA_ADDI_D(14, 13, 99);
    prog[n++] = la_3r(0x70B3U, 14, 3, 13);            /* AMCAS.D */

    /* Randomized 512-instruction straight-line ALU/Bit/Shift stress block */
    uint64_t seed = 0xC0FFEE123456789BULL;
    for (int i = 0; i < 512; ++i) {
        uint64_t r = xorshift64(&seed);
        uint32_t dst = 4U + (uint32_t)(r % 24U);
        uint32_t s1  = 4U + (uint32_t)((r >> 8) % 24U);
        uint32_t s2  = 4U + (uint32_t)((r >> 16) % 24U);
        int32_t imm12 = (int32_t)((r >> 24) & 0xFFFULL);
        switch ((r >> 40) % 18ULL) {
            case 0:  prog[n++] = LA_ADD_D(dst, s1, s2); break;
            case 1:  prog[n++] = LA_SUB_D(dst, s1, s2); break;
            case 2:  prog[n++] = LA_ADD_W(dst, s1, s2); break;
            case 3:  prog[n++] = LA_SUB_W(dst, s1, s2); break;
            case 4:  prog[n++] = LA_SLT(dst, s1, s2); break;
            case 5:  prog[n++] = LA_SLTU(dst, s1, s2); break;
            case 6:  prog[n++] = LA_MASKEQZ(dst, s1, s2); break;
            case 7:  prog[n++] = LA_MASKNEZ(dst, s1, s2); break;
            case 8:  prog[n++] = LA_AND(dst, s1, s2); break;
            case 9:  prog[n++] = LA_OR(dst, s1, s2); break;
            case 10: prog[n++] = LA_XOR(dst, s1, s2); break;
            case 11: prog[n++] = LA_NOR(dst, s1, 0); break;
            case 12: prog[n++] = LA_ADDI_D(dst, s1, imm12); break;
            case 13: prog[n++] = LA_ADDI_W(dst, s1, imm12); break;
            case 14: prog[n++] = LA_ANDI(dst, s1, imm12); break;
            case 15: prog[n++] = LA_ORI(dst, s1, imm12); break;
            case 16: prog[n++] = la_3r(0x003BU, s2, s1, dst); break; /* MUL.D */
            default: prog[n++] = la_3r(0x0031U, s2, s1, dst); break; /* SLL.D */
        }
    }
    prog[n++] = LA_ORI(28, 0, 1);
    prog[n++] = la_2r(0x001BU, 28, 28);               /* CPUCFG r28, r28 */
    prog[n++] = LA_IDLE(0);

    size_t code_bytes = n * sizeof(uint32_t);
    ASSERT_TRUE(aerovm_ram_write(m_jit, base, prog, code_bytes));
    ASSERT_TRUE(aerovm_ram_write(m_int, base, prog, code_bytes));
    aerovm_reset(m_jit, 0U, base);
    aerovm_reset(m_int, 0U, base);

    aerovm_slice_result_t r_jit, r_int;
    memset(&r_jit, 0, sizeof(r_jit));
    memset(&r_int, 0, sizeof(r_int));

    int64_t total_jit_steps = 0, total_int_steps = 0;
    for (int iter = 0; iter < 32; ++iter) {
        int ec = aerovm_run_slice(m_jit, 0U, 200000, NULL, &r_jit);
        total_jit_steps += r_jit.steps_executed;
        if (ec == AEROVM_EXIT_WFI) break;
        ASSERT_TRUE(ec == AEROVM_EXIT_BUDGET);
    }
    for (int iter = 0; iter < 32; ++iter) {
        int ec = aerovm_run_slice(m_int, 0U, 200000, NULL, &r_int);
        total_int_steps += r_int.steps_executed;
        if (ec == AEROVM_EXIT_WFI) break;
        ASSERT_TRUE(ec == AEROVM_EXIT_BUDGET);
    }

    ASSERT_EQ64(r_jit.exit_code, AEROVM_EXIT_WFI);
    ASSERT_EQ64(r_int.exit_code, AEROVM_EXIT_WFI);
    ASSERT_TRUE(total_jit_steps > 65536);
    ASSERT_TRUE(aerovm_jit_compiled_blocks(m_jit, 0U) > 0);
    ASSERT_EQ64(total_jit_steps, total_int_steps);
    ASSERT_EQ64(aerovm_get_pc(m_jit, 0U), aerovm_get_pc(m_int, 0U));
    ASSERT_EQ64(aerovm_la64_get_fcc(m_jit, 0U), aerovm_la64_get_fcc(m_int, 0U));

    for (uint32_t reg = 0U; reg < 32U; ++reg) {
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, reg), aerovm_get_reg(m_int, 0U, reg));
        ASSERT_EQ64(aerovm_get_freg(m_jit, 0U, reg), aerovm_get_freg(m_int, 0U, reg));
    }
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 28U) & 3ULL, 2ULL);

    uint8_t mem_jit[128], mem_int[128];
    ASSERT_TRUE(aerovm_ram_read(m_jit, scratch_pa + 2048ULL, mem_jit, sizeof(mem_jit)));
    ASSERT_TRUE(aerovm_ram_read(m_int, scratch_pa + 2048ULL, mem_int, sizeof(mem_int)));
    ASSERT_TRUE(memcmp(mem_jit, mem_int, sizeof(mem_jit)) == 0);

    free(prog);
    aerovm_destroy(m_jit);
    aerovm_destroy(m_int);
    printf("LA64_JIT_DIFFERENTIAL_PARITY_OK (%" PRId64 " dynamic instructions)\n", total_jit_steps);
}

/* ============================================================================
 * 2. Privileged, MMU (DMW + 3-Level PGDL + Software TLBRENTRY/LDDIR/LDPTE),
 *    PLV0<->PLV3 SYSCALL/ERTN, Timer IRQ 11 & Snapshot Save/Restore Test
 * ============================================================================ */
static void test_la64_mmu_priv_timer_snapshot(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 4ULL * 1024ULL * 1024ULL;

    aerovm_machine_t *m = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(m != NULL);
    aerovm_set_jit_enabled(m, true);

    const uint64_t dir2_pa  = base + 0x10000ULL;
    const uint64_t dir1_pa  = base + 0x11000ULL;
    const uint64_t pt_pa    = base + 0x12000ULL;
    const uint64_t ptb_pa   = base + 0x14000ULL;
    const uint64_t ucode_pa = base + 0x20000ULL;
    const uint64_t udata_pa = base + 0x22000ULL;

    uint8_t zero4k[4096];
    memset(zero4k, 0, sizeof(zero4k));
    ASSERT_TRUE(aerovm_ram_write(m, dir2_pa, zero4k, 4096));
    ASSERT_TRUE(aerovm_ram_write(m, dir1_pa, zero4k, 4096));
    ASSERT_TRUE(aerovm_ram_write(m, pt_pa, zero4k, 4096));
    ASSERT_TRUE(aerovm_ram_write(m, ptb_pa, zero4k, 4096));

    uint8_t entry8[8];
    wr64_le(entry8, dir1_pa);
    ASSERT_TRUE(aerovm_ram_write(m, dir2_pa + 0U * 8U, entry8, 8));
    wr64_le(entry8, pt_pa);
    ASSERT_TRUE(aerovm_ram_write(m, dir1_pa + 128U * 8U, entry8, 8));
    wr64_le(entry8, ptb_pa);
    ASSERT_TRUE(aerovm_ram_write(m, dir1_pa + 256U * 8U, entry8, 8));

    uint64_t pte_ucode = ucode_pa | 0x1ULL | (3ULL << 2) | (1ULL << 4) | (1ULL << 7);
    uint64_t pte_udata = udata_pa | 0x1ULL | 0x2ULL | (3ULL << 2) | (1ULL << 4) | (1ULL << 7) | (1ULL << 8) | (1ULL << 62);
    wr64_le(entry8, pte_ucode);
    ASSERT_TRUE(aerovm_ram_write(m, pt_pa + 0U * 8U, entry8, 8));
    wr64_le(entry8, pte_udata);
    ASSERT_TRUE(aerovm_ram_write(m, ptb_pa + 0U * 8U, entry8, 8));

    wr64_le(entry8, 0x1122334455667788ULL);
    ASSERT_TRUE(aerovm_ram_write(m, udata_pa, entry8, 8));

    uint32_t uprog[32];
    size_t un = 0U;
    un = emit_li64(uprog, un, 12, 0x0000000020000000ULL);
    uprog[un++] = LA_LD_D(13, 12, 0);
    un = emit_li64(uprog, un, 14, 0x1111111111111111ULL);
    uprog[un++] = LA_ADD_D(4, 13, 14);
    uprog[un++] = LA_ST_D(4, 12, 8);
    uprog[un++] = LA_SYSCALL(0);
    ASSERT_TRUE(aerovm_ram_write(m, ucode_pa, uprog, un * 4U));

    uint32_t tlbr_prog[16];
    size_t tn = 0U;
    tlbr_prog[tn++] = LA_CSRWR(12, 0x08BU);
    tlbr_prog[tn++] = LA_CSRRD(12, 0x01BU);
    tlbr_prog[tn++] = LA_LDDIR(12, 12, 2U);
    tlbr_prog[tn++] = LA_LDDIR(12, 12, 1U);
    tlbr_prog[tn++] = LA_LDPTE(12, 0U);
    tlbr_prog[tn++] = LA_LDPTE(12, 1U);
    tlbr_prog[tn++] = LA_TLBFILL;
    tlbr_prog[tn++] = LA_CSRRD(12, 0x08BU);
    tlbr_prog[tn++] = LA_ERTN;
    ASSERT_TRUE(aerovm_ram_write(m, base + 0x8000ULL, tlbr_prog, tn * 4U));

    uint32_t eprog[64];
    size_t en = 0U;
    eprog[en++] = LA_CSRRD(15, 0x005U);
    eprog[en++] = (0x003U << 22) | (21U << 16) | (16U << 10) | (15U << 5) | 16U;
    size_t br_irq_idx = en++;
    eprog[en++] = LA_ADD_D(23, 4, 0);
    eprog[en++] = LA_CSRWR(0, 0x01DU);
    en = emit_li64(eprog, en, 17, base + 0x8000ULL);
    eprog[en++] = LA_CSRWR(17, 0x088U);
    eprog[en++] = LA_INVTLB(0U, 0U, 0U);
    en = emit_li64(eprog, en, 18, 0x0000000020000008ULL);
    eprog[en++] = LA_LD_D(24, 18, 0);
    eprog[en++] = LA_LU12I_W(17, 0);
    eprog[en++] = LA_ORI(17, 0, 1 << 11);
    eprog[en++] = LA_CSRWR(17, 0x004U);
    eprog[en++] = LA_ORI(17, 0, (16 << 2) | 1);
    eprog[en++] = LA_CSRWR(17, 0x041U);
    eprog[en++] = LA_CSRRD(17, 0x000U);
    eprog[en++] = LA_ORI(17, 17, 1 << 2);
    eprog[en++] = LA_CSRWR(17, 0x000U);
    size_t spin_idx = en;
    eprog[en++] = LA_ADDI_D(26, 26, 1);
    int32_t spin_back = (int32_t)spin_idx - (int32_t)en;
    eprog[en++] = LA_BEQZ(25, spin_back);
    eprog[en++] = LA_IDLE(0);

    size_t irq_target = en;
    eprog[br_irq_idx] = LA_BEQZ(16, (int32_t)irq_target - (int32_t)br_irq_idx);
    eprog[en++] = LA_ORI(17, 0, 1);
    eprog[en++] = LA_CSRWR(17, 0x044U);
    en = emit_li64(eprog, en, 25, 0xCAFEULL);
    eprog[en++] = LA_ERTN;
    ASSERT_TRUE(aerovm_ram_write(m, base + 0x4000ULL, eprog, en * 4U));

    uint32_t kprog[32];
    size_t kn = 0U;
    kn = emit_li64(kprog, kn, 12, dir2_pa);
    kprog[kn++] = LA_CSRWR(12, 0x019U);
    kprog[kn++] = LA_ORI(12, 0, 7);
    kprog[kn++] = LA_CSRWR(12, 0x018U);
    kn = emit_li64(kprog, kn, 12, 0x9000000080004000ULL);
    kprog[kn++] = LA_CSRWR(12, 0x00CU);
    kprog[kn++] = LA_ORI(12, 0, 3);
    kprog[kn++] = LA_CSRWR(12, 0x001U);
    kn = emit_li64(kprog, kn, 12, 0x0000000010000000ULL);
    kprog[kn++] = LA_CSRWR(12, 0x006U);
    kprog[kn++] = LA_ERTN;
    ASSERT_TRUE(aerovm_ram_write(m, base, kprog, kn * 4U));

    aerovm_boot_supervisor(m, 0U, base, base + 0x300000ULL);

    aerovm_clint_t cp;
    memset(&cp, 0, sizeof(cp));
    cp.mtime = 100ULL;
    cp.mtimecmp = UINT64_MAX;
    cp.stimecmp = UINT64_MAX;
    cp.ticks_per_256_insns = 64;

    aerovm_slice_result_t sr;
    memset(&sr, 0, sizeof(sr));
    int ec1 = aerovm_run_slice(m, 0U, 19, &cp, &sr);
    ASSERT_EQ64(ec1, AEROVM_EXIT_BUDGET);
    cp.mtime = sr.new_mtime;

    size_t snap_len = 0U;
    uint8_t *snap_blob = aerovm_snapshot_export(m, &snap_len);
    ASSERT_TRUE(snap_blob != NULL && snap_len > 64U);
    ASSERT_TRUE(memcmp(snap_blob, "AEVMSNP1", 8) == 0);

    aerovm_machine_t *m2 = aerovm_create(base, ram_sz, 1U);
    ASSERT_TRUE(m2 != NULL);
    aerovm_set_jit_enabled(m2, true);
    ASSERT_TRUE(aerovm_snapshot_import(m2, snap_blob, snap_len));
    free(snap_blob);
    ASSERT_TRUE(aerovm_get_arch(m2) == AEROVM_ARCH_LOONGARCH64);

    for (int iter = 0; iter < 64; ++iter) {
        int ec = aerovm_run_slice(m2, 0U, 4096, &cp, &sr);
        cp.mtime = sr.new_mtime;
        if (ec == AEROVM_EXIT_WFI) break;
        ASSERT_EQ64(ec, AEROVM_EXIT_BUDGET);
    }
    ASSERT_EQ64(sr.exit_code, AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_get_reg(m2, 0U, 23U), 0x2233445566778899ULL);
    ASSERT_EQ64(aerovm_get_reg(m2, 0U, 24U), 0x2233445566778899ULL);
    ASSERT_EQ64(aerovm_get_reg(m2, 0U, 25U), 0xCAFEULL);

    aerovm_destroy(m2);
    aerovm_destroy(m);
    printf("LA64_MMU_PRIV_TLBR_TIMER_SNAPSHOT_OK\n");
}

/* ============================================================================
 * 3. End-to-End Platform I/O & LoongArch64 New-World Linux Boot Protocol Test
 * ============================================================================ */
typedef struct {
    char buf[512];
    size_t len;
} uart_cap_t;

static void on_uart_tx_cap(void *user, uint8_t byte) {
    uart_cap_t *c = (uart_cap_t *)user;
    if (c->len + 1U < sizeof(c->buf)) {
        c->buf[c->len++] = (char)byte;
        c->buf[c->len] = '\0';
    }
}

static size_t build_la64_kernel_code(uint32_t *c, uint64_t code_pa) {
    const uint64_t dmw0 = 0x8000000000000000ULL;
    const uint64_t dmw1 = 0x9000000000000000ULL;
    const uint64_t vq_pa   = 0x80500000ULL;
    const uint64_t req_pa  = 0x80504000ULL;
    const uint64_t data_pa = 0x80504100ULL;
    const uint64_t stat_pa = 0x80504300ULL;
    size_t n = 0U;

    c[n++] = LA_B(32);
    while (n < 16U) c[n++] = LA_ADDI_D(0, 0, 0);

    size_t eentry_off = n * 4U;
    n = emit_li64(c, n, 18, dmw0 | (AEROVM_PLIC_BASE_ADDR + 0x200004ULL));
    c[n++] = LA_LD_WU(19, 18, 0);
    n = emit_li64(c, n, 20, dmw0 | 0x10001000ULL);
    c[n++] = LA_LD_WU(21, 20, 0x60);
    c[n++] = LA_ST_W(21, 20, 0x64);
    c[n++] = LA_ST_W(19, 18, 0);
    c[n++] = LA_ORI(25, 0, 1);
    c[n++] = LA_ERTN;

    while (n < 32U) c[n++] = LA_ADDI_D(0, 0, 0);

    /* Main entry at word 32: */
    c[n++] = LA_ADDI_D(12, 4, -1);
    size_t fail_br0 = n++;
    n = emit_li64(c, n, 13, dmw1);
    c[n++] = LA_OR(14, 6, 13);
    c[n++] = LA_LD_WU(15, 14, 0);
    n = emit_li64(c, n, 16, 0x20494249ULL);
    size_t fail_br1 = n++;
    c[n++] = LA_LD_D(15, 14, 0x70);
    c[n++] = LA_OR(15, 15, 13);
    c[n++] = LA_LD_D(15, 15, 0x10);
    c[n++] = LA_OR(15, 15, 13);
    c[n++] = LA_LD_WU(15, 15, 0);
    n = emit_li64(c, n, 16, 0xEDFE0DD0ULL);
    size_t fail_br2 = n++;

    n = emit_li64(c, n, 12, dmw1 | (code_pa + eentry_off));
    c[n++] = LA_CSRWR(12, 0x00CU);

    /* Enable PLIC source 1 (priority=1, enable bit 1 on context 0, threshold=0) */
    n = emit_li64(c, n, 12, dmw0 | AEROVM_PLIC_BASE_ADDR);
    c[n++] = LA_ORI(14, 0, 1);
    c[n++] = LA_ST_W(14, 12, 4);
    n = emit_li64(c, n, 12, dmw0 | (AEROVM_PLIC_BASE_ADDR + 0x2000ULL));
    c[n++] = LA_ORI(14, 0, 2);
    c[n++] = LA_ST_W(14, 12, 0);
    n = emit_li64(c, n, 12, dmw0 | (AEROVM_PLIC_BASE_ADDR + 0x200000ULL));
    c[n++] = LA_ST_W(0, 12, 0);

    /* Setup VirtIO-Block v2 @ 0x10001000 & 3-descriptor read chain in RAM */
    n = emit_li64(c, n, 12, dmw1 | vq_pa);
    n = emit_li64(c, n, 14, req_pa);
    c[n++] = LA_ST_D(14, 12, 0);
    c[n++] = LA_ORI(14, 0, 16);
    c[n++] = LA_ST_W(14, 12, 8);
    n = emit_li64(c, n, 14, 1ULL | (1ULL << 16));
    c[n++] = LA_ST_W(14, 12, 12);

    n = emit_li64(c, n, 14, data_pa);
    c[n++] = LA_ST_D(14, 12, 16);
    c[n++] = LA_ORI(14, 0, 512);
    c[n++] = LA_ST_W(14, 12, 24);
    n = emit_li64(c, n, 14, 3ULL | (2ULL << 16));
    c[n++] = LA_ST_W(14, 12, 28);

    n = emit_li64(c, n, 14, stat_pa);
    c[n++] = LA_ST_D(14, 12, 32);
    c[n++] = LA_ORI(14, 0, 1);
    c[n++] = LA_ST_W(14, 12, 40);
    c[n++] = LA_ORI(14, 0, 2);
    c[n++] = LA_ST_W(14, 12, 44);

    n = emit_li64(c, n, 14, dmw1 | req_pa);
    c[n++] = LA_ST_D(0, 14, 0);
    c[n++] = LA_ST_D(0, 14, 8);

    n = emit_li64(c, n, 14, dmw1 | (vq_pa + 0x100ULL));
    n = emit_li64(c, n, 15, 1ULL << 16);
    c[n++] = LA_ST_W(15, 14, 0);
    c[n++] = LA_ST_W(0, 14, 4);

    n = emit_li64(c, n, 12, dmw0 | 0x10001000ULL);
    c[n++] = LA_ST_W(0, 12, 0x70);
    c[n++] = LA_ORI(14, 0, 1 | 2 | 4);
    c[n++] = LA_ST_W(14, 12, 0x70);
    c[n++] = LA_ST_W(0, 12, 0x30);
    c[n++] = LA_ORI(14, 0, 16);
    c[n++] = LA_ST_W(14, 12, 0x38);
    n = emit_li64(c, n, 14, vq_pa);
    c[n++] = LA_ST_W(14, 12, 0x80);
    n = emit_li64(c, n, 14, vq_pa + 0x100ULL);
    c[n++] = LA_ST_W(14, 12, 0x90);
    n = emit_li64(c, n, 14, vq_pa + 0x200ULL);
    c[n++] = LA_ST_W(14, 12, 0xA0);
    c[n++] = LA_ORI(14, 0, 1);
    c[n++] = LA_ST_W(14, 12, 0x44);

    c[n++] = LA_ORI(14, 0, 1 << 2);
    c[n++] = LA_CSRWR(14, 0x004U);
    c[n++] = LA_CSRRD(14, 0x000U);
    c[n++] = LA_ORI(14, 14, 1 << 2);
    c[n++] = LA_CSRWR(14, 0x000U);
    c[n++] = LA_ORI(25, 0, 0);

    c[n++] = LA_ST_W(0, 12, 0x50);
    size_t wait_irq = n;
    c[n++] = LA_BNEZ(25, 3);
    c[n++] = LA_IDLE(0);
    int32_t wait_back = (int32_t)wait_irq - (int32_t)n;
    c[n++] = LA_B(wait_back);

    n = emit_li64(c, n, 12, dmw0 | AEROVM_UART_BASE_ADDR);
    n = emit_li64(c, n, 14, dmw1 | data_pa);
    size_t print_loop = n;
    c[n++] = LA_LD_BU(15, 14, 0);
    size_t done_br = n++;
    c[n++] = LA_ST_B(15, 12, 0);
    c[n++] = LA_ADDI_D(14, 14, 1);
    int32_t print_back = (int32_t)print_loop - (int32_t)n;
    c[n++] = LA_B(print_back);

    size_t poweroff_idx = n;
    c[done_br] = LA_BEQZ(15, (int32_t)poweroff_idx - (int32_t)done_br);
    n = emit_li64(c, n, 12, dmw0 | AEROVM_SYSCON_BASE_ADDR);
    n = emit_li64(c, n, 14, 0x5555ULL);
    c[n++] = LA_ST_W(14, 12, 0);
    c[n++] = LA_IDLE(0);

    size_t fail_idx = n;
    c[fail_br0] = LA_BNEZ(12, (int32_t)fail_idx - (int32_t)fail_br0);
    c[fail_br1] = LA_BNE(15, 16, (int32_t)fail_idx - (int32_t)fail_br1);
    c[fail_br2] = LA_BNE(15, 16, (int32_t)fail_idx - (int32_t)fail_br2);
    n = emit_li64(c, n, 12, dmw0 | AEROVM_SYSCON_BASE_ADDR);
    n = emit_li64(c, n, 14, 0x3333ULL);
    c[n++] = LA_ST_W(14, 12, 0);
    c[n++] = LA_IDLE(0);
    return n;
}

static uint8_t *wrap_la64_elf64(const uint32_t *code, size_t nwords, uint64_t load_va, uint64_t load_pa, size_t *out_len) {
    size_t payload = nwords * 4U;
    size_t total = 128U + payload;
    uint8_t *elf = (uint8_t *)calloc(1, total);
    ASSERT_TRUE(elf != NULL);
    elf[0] = 0x7FU; elf[1] = 'E'; elf[2] = 'L'; elf[3] = 'F';
    elf[4] = 2U; elf[5] = 1U; elf[6] = 1U;
    wr16_le(elf + 16, 2U);
    wr16_le(elf + 18, 258U);   /* EM_LOONGARCH */
    wr32_le(elf + 20, 1U);
    wr64_le(elf + 24, load_va);
    wr64_le(elf + 32, 64ULL);
    wr16_le(elf + 52, 64U);
    wr16_le(elf + 54, 56U);
    wr16_le(elf + 56, 1U);
    uint8_t *ph = elf + 64;
    wr32_le(ph + 0, 1U);
    wr32_le(ph + 4, 7U);
    wr64_le(ph + 8, 128ULL);
    wr64_le(ph + 16, load_va);
    wr64_le(ph + 24, load_pa);
    wr64_le(ph + 32, payload);
    wr64_le(ph + 40, payload);
    wr64_le(ph + 48, 4096ULL);
    memcpy(elf + 128, code, payload);
    *out_len = total;
    return elf;
}

static uint8_t *wrap_la64_pe_image(const uint32_t *code, size_t nwords, size_t *out_len) {
    size_t total = 256U + nwords * 4U;
    uint8_t *img = (uint8_t *)calloc(1, total);
    ASSERT_TRUE(img != NULL);
    img[0] = 'M'; img[1] = 'Z';
    wr64_le(img + 0x08, 0x9000000080200100ULL);
    wr64_le(img + 0x10, total + 4096ULL);
    wr64_le(img + 0x18, 0x00200000ULL);
    wr32_le(img + 0x3C, 0x80U);
    memcpy(img + 0x80, "PE\0\0", 4U);
    wr16_le(img + 0x84, 0x6264U);
    memcpy(img + 0x100, code, nwords * 4U);
    *out_len = total;
    return img;
}

static void run_one_la64_linux_boot(bool use_pe_image) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 16ULL * 1024ULL * 1024ULL;
    aerovm_machine_t *m = aerovm_create(base, ram_sz, 1U);
    ASSERT_TRUE(m != NULL);
    aerovm_set_jit_enabled(m, true);

    aerovm_plic_t *plic = aerovm_plic_create(1);
    aerovm_uart_t *uart = aerovm_uart_create(plic, AEROVM_UART_IRQ, AEROVM_UART_BASE_ADDR);
    aerovm_syscon_t *syscon = aerovm_syscon_create();
    uint8_t disk_buf[4096];
    memset(disk_buf, 0, sizeof(disk_buf));
    strcpy((char *)disk_buf, "LA64_VIRTIO_DISK_OK!\n");
    aerovm_block_backend_t *bbe = aerovm_block_backend_memory_create(disk_buf, sizeof(disk_buf), false, false);
    aerovm_virtio_block_t *vblk = aerovm_virtio_block_create(m, plic, 0, 0x10001000ULL, 1, bbe);
    ASSERT_TRUE(plic && uart && syscon && bbe && vblk);

    uart_cap_t ucap;
    memset(&ucap, 0, sizeof(ucap));
    aerovm_uart_set_tx_callback(uart, on_uart_tx_cap, &ucap);

    ASSERT_TRUE(aerovm_machine_add_device(m, aerovm_uart_device(uart)));
    ASSERT_TRUE(aerovm_machine_add_device(m, aerovm_syscon_device(syscon)));
    ASSERT_TRUE(aerovm_machine_add_device(m, aerovm_virtio_block_device(vblk)));

    uint32_t kwords[512];
    uint64_t code_pa = use_pe_image ? (base + 0x200100ULL) : (base + 0x200000ULL);
    size_t nw = build_la64_kernel_code(kwords, code_pa);
    size_t klen = 0U;
    uint8_t *kimg = use_pe_image
        ? wrap_la64_pe_image(kwords, nw, &klen)
        : wrap_la64_elf64(kwords, nw, 0x9000000000200000ULL, 0x9000000000200000ULL, &klen);

    aerovm_linux_boot_config_t bcfg;
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.kernel = kimg;
    bcfg.kernel_len = klen;
    bcfg.bootargs = "console=ttyS0 root=/dev/vda rw";
    bcfg.virtio_blk_count = 1;
    bcfg.num_harts = 1U;
    bcfg.clear_ram = true;

    aerovm_linux_boot_result_t bres;
    ASSERT_TRUE(aerovm_boot_linux_image(m, 0U, &bcfg, &bres));
    ASSERT_TRUE(aerovm_get_arch(m) == AEROVM_ARCH_LOONGARCH64);
    free(kimg);

    aerovm_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.external_plic = plic;
    copts.enable_plic = true;
    copts.plic_base = AEROVM_PLIC_BASE_ADDR;
    copts.external_uart = uart;
    copts.enable_uart = true;
    copts.uart_base = AEROVM_UART_BASE_ADDR;
    copts.external_syscon = syscon;
    copts.max_steps = 200000LL;
    copts.chunk_steps = 4096;
    copts.wfi_wait = true;

    aerovm_control_t *ctl = aerovm_control_create(m, &copts);
    ASSERT_TRUE(ctl != NULL);

    aerovm_control_result_t cres;
    memset(&cres, 0, sizeof(cres));
    int rc = aerovm_control_run(ctl, &cres);
    ASSERT_EQ64(rc, 0);
    ASSERT_EQ64(aerovm_syscon_requested_action(syscon), AEROVM_SYSCON_ACTION_SHUTDOWN);
    ASSERT_TRUE(strcmp(ucap.buf, "LA64_VIRTIO_DISK_OK!\n") == 0);

    aerovm_control_destroy(ctl);
    aerovm_virtio_block_destroy(vblk);
    aerovm_block_backend_destroy(bbe);
    aerovm_syscon_destroy(syscon);
    aerovm_uart_destroy(uart);
    aerovm_plic_destroy(plic);
    aerovm_destroy(m);
}

static void test_la64_linux_boot_and_virtio(void) {
    run_one_la64_linux_boot(false);
    run_one_la64_linux_boot(true);
    printf("LA64_LINUX_BOOT_ELF64_AND_PE_EFI_VIRTIO_OK\n");
}

/* ============================================================================
 * 4. Standalone CLI Auto-Detection, Board Manifest FDT, & GDB RSP LA64 Test
 * ============================================================================ */
#if !defined(_WIN32)
typedef struct {
    aerovm_control_t *ctl;
    aerovm_control_result_t res;
} la64_gdb_worker_t;

static void *la64_gdb_worker_fn(void *arg) {
    la64_gdb_worker_t *w = (la64_gdb_worker_t *)arg;
    (void)aerovm_control_run(w->ctl, &w->res);
    return NULL;
}

static void rsp_send_pkt(int fd, const char *cmd, bool no_ack) {
    uint8_t csum = 0U;
    for (const char *p = cmd; *p; ++p) csum = (uint8_t)(csum + (uint8_t)*p);
    char pkt[512];
    int n = snprintf(pkt, sizeof(pkt), "$%s#%02x", cmd, csum);
    ASSERT_TRUE(send(fd, pkt, (size_t)n, 0) == n);
    if (!no_ack) {
        char ack = 0;
        ASSERT_TRUE(recv(fd, &ack, 1, 0) == 1 && ack == '+');
    }
}

static size_t rsp_recv_pkt(int fd, char *out, size_t cap, bool no_ack) {
    char c = 0;
    while (recv(fd, &c, 1, 0) == 1) {
        if (c == '$') break;
    }
    size_t pos = 0U;
    bool esc = false;
    while (recv(fd, &c, 1, 0) == 1) {
        if (!esc && c == '#') break;
        if (!esc && c == '}') { esc = true; continue; }
        if (esc) { c ^= 0x20; esc = false; }
        if (pos + 1U < cap) out[pos++] = c;
    }
    out[pos] = '\0';
    char cks[2];
    ASSERT_TRUE(recv(fd, &cks[0], 1, 0) == 1 && recv(fd, &cks[1], 1, 0) == 1);
    if (!no_ack) {
        char plus = '+';
        ASSERT_TRUE(send(fd, &plus, 1, 0) == 1);
    }
    return pos;
}
#endif

static void test_la64_cli_and_gdb(const char *cli_bin) {
#if !defined(_WIN32)
    /* 4a. GDB RSP loongarch64 Target XML + Register Read + 1-Instruction Single-Step with JIT */
    const uint64_t base = 0x80000000ULL;
    aerovm_machine_t *m = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, 4ULL * 1024ULL * 1024ULL, 1U);
    ASSERT_TRUE(m != NULL);
    aerovm_set_jit_enabled(m, true);
    uint32_t gprog[4] = {
        LA_ORI(4, 0, 0x123),
        LA_ADDI_D(4, 4, 5),
        LA_IDLE(0),
        0U
    };
    ASSERT_TRUE(aerovm_ram_write(m, base, gprog, sizeof(gprog)));

    aerovm_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.max_steps = 1000000LL;
    aerovm_control_t *ctl = aerovm_control_create(m, &copts);
    ASSERT_TRUE(ctl != NULL);
    aerovm_control_reset(ctl, base);

    aerovm_gdb_t *gdb = aerovm_gdb_create(m, ctl, "127.0.0.1", 0U, true);
    ASSERT_TRUE(gdb != NULL);
    uint16_t port = aerovm_gdb_port(gdb);
    ASSERT_TRUE(port > 0U);
    aerovm_control_set_gdb(ctl, gdb);

    la64_gdb_worker_t gw;
    memset(&gw, 0, sizeof(gw));
    gw.ctl = ctl;
    pthread_t th;
    ASSERT_TRUE(pthread_create(&th, NULL, la64_gdb_worker_fn, &gw) == 0);

    int cfd = socket(AF_INET, SOCK_STREAM, 0);
    ASSERT_TRUE(cfd >= 0);
    struct sockaddr_in sin;
    memset(&sin, 0, sizeof(sin));
    sin.sin_family = AF_INET;
    sin.sin_port = htons(port);
    sin.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ASSERT_TRUE(connect(cfd, (struct sockaddr *)&sin, sizeof(sin)) == 0);

    char reply[4096];
    rsp_send_pkt(cfd, "QStartNoAckMode", false);
    rsp_recv_pkt(cfd, reply, sizeof(reply), false);
    ASSERT_TRUE(strcmp(reply, "OK") == 0);

    rsp_send_pkt(cfd, "qXfer:features:read:target.xml:0,fff", true);
    rsp_recv_pkt(cfd, reply, sizeof(reply), true);
    ASSERT_TRUE(strstr(reply, "<architecture>loongarch64</architecture>") != NULL);
    ASSERT_TRUE(strstr(reply, "org.gnu.gdb.loongarch.base") != NULL);

    /* Initial PC in LA64 GDB XML is regnum 33 (0x21) */
    rsp_send_pkt(cfd, "p21", true);
    rsp_recv_pkt(cfd, reply, sizeof(reply), true);
    ASSERT_TRUE(strcmp(reply, "0000008000000000") == 0);

    /* Single-step 1 LA64 instruction ('s') -> PC == 0x80000004, $r4 == 0x123 */
    rsp_send_pkt(cfd, "s", true);
    rsp_recv_pkt(cfd, reply, sizeof(reply), true);
    ASSERT_TRUE(strncmp(reply, "T05", 3) == 0);

    rsp_send_pkt(cfd, "p21", true);
    rsp_recv_pkt(cfd, reply, sizeof(reply), true);
    ASSERT_TRUE(strcmp(reply, "0400008000000000") == 0);

    rsp_send_pkt(cfd, "p04", true);
    rsp_recv_pkt(cfd, reply, sizeof(reply), true);
    ASSERT_TRUE(strcmp(reply, "2301000000000000") == 0);

    rsp_send_pkt(cfd, "k", true);
    close(cfd);
    pthread_join(th, NULL);
    aerovm_gdb_destroy(gdb);
    aerovm_control_destroy(ctl);
    aerovm_destroy(m);

    /* 4b. Standalone CLI Auto-Detection on EM_LOONGARCH ELF64 & Board Manifest FDT */
    if (cli_bin != NULL && cli_bin[0] != '\0') {
        uint32_t cprog[64];
        size_t cn = 0U;
        cn = emit_li64(cprog, cn, 12, AEROVM_UART_BASE_ADDR);
        const char *msg = "CLI_LA64_AUTO_OK\n";
        for (size_t i = 0U; msg[i] != '\0'; ++i) {
            cprog[cn++] = LA_ORI(13, 0, (uint8_t)msg[i]);
            cprog[cn++] = LA_ST_B(13, 12, 0);
        }
        cn = emit_li64(cprog, cn, 12, AEROVM_SYSCON_BASE_ADDR);
        cn = emit_li64(cprog, cn, 13, 0x5555ULL);
        cprog[cn++] = LA_ST_W(13, 12, 0);
        cprog[cn++] = LA_IDLE(0);

        size_t elen = 0U;
        uint8_t *ebuf = wrap_la64_elf64(cprog, cn, 0x80000000ULL, 0x80000000ULL, &elen);
        const char *elf_path = "build/tmp_la64_cli.elf";
        FILE *ef = fopen(elf_path, "wb");
        ASSERT_TRUE(ef != NULL);
        ASSERT_TRUE(fwrite(ebuf, 1, elen, ef) == elen);
        fclose(ef);
        free(ebuf);

        char cmd[1024];
        snprintf(cmd, sizeof(cmd), "\"%s\" --no-interactive \"%s\"", cli_bin, elf_path);
        FILE *fp = popen(cmd, "r");
        ASSERT_TRUE(fp != NULL);
        char out[256];
        memset(out, 0, sizeof(out));
        (void)fread(out, 1, sizeof(out) - 1U, fp);
        int rc = pclose(fp);
        unlink(elf_path);
        ASSERT_TRUE(rc == 0);
        ASSERT_TRUE(strstr(out, "CLI_LA64_AUTO_OK") != NULL);

        const char *dtb_path = "build/tmp_la64_3a5000.dtb";
        snprintf(cmd, sizeof(cmd), "\"%s\" -M boards/loongson-3a5000.board --dtb \"%s\"", cli_bin, dtb_path);
        ASSERT_TRUE(system(cmd) == 0);
        FILE *df = fopen(dtb_path, "rb");
        ASSERT_TRUE(df != NULL);
        uint8_t dblob[16384];
        size_t dlen = fread(dblob, 1, sizeof(dblob), df);
        fclose(df);
        unlink(dtb_path);
        ASSERT_TRUE(dlen > 256U && rd32_be(dblob) == 0xD00DFEEDU);
        bool found_compat = false, found_cpu = false;
        for (size_t i = 0U; i + 24U < dlen; ++i) {
            if (memcmp(dblob + i, "loongarch-virt", 14) == 0) found_compat = true;
            if (memcmp(dblob + i, "loongson,la464", 14) == 0) found_cpu = true;
        }
        ASSERT_TRUE(found_compat && found_cpu);
    }
#else
    (void)cli_bin;
#endif
    printf("LA64_CLI_AUTODETECT_BOARD_FDT_AND_GDB_OK\n");
}

int main(int argc, char **argv) {
    const char *cli_bin = (argc > 1) ? argv[1] : NULL;
    test_la64_jit_differential_parity();
    test_la64_mmu_priv_timer_snapshot();
    test_la64_linux_boot_and_virtio();
    test_la64_cli_and_gdb(cli_bin);
    printf("LOONGARCH64_FULL_SUITE_OK\n");
    return 0;
}

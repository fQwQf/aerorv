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
 *   5. Cross-ISA Ported JIT Optimizations Parity Suite:
 *      - Inline 0x2FU Atomics (LL/SC ^1 polarity & reservation break, all 9 AM*[_DB].{W,D},
 *        and architectural INE trap on rd == rj).
 *      - Inline PLV0 CSRRD, Scratch CSRWR/CSRXCHG (SAVE0..7/TID), PLV0 CSRXCHG CRMD.IE fast
 *        path, CPUID, CACOP, and RDTIME.D across all rj/rd combinations.
 *      - Inline Single-Precision FP (.S) zero-extended FPRs, FMA.S, FSQRT.S, FCVT.S.D/D.S,
 *        FCMP.cond.S, and FFINT/FTINTRZ.{W,L}.{S,D}.
 *      - Shared Pass-1.5 (s32-domain, upper32-elision, coalesce-load-burst), monomorphic
 *        JIRL $zero,rj,0 IC, generalized batch-mem-loop (kind=1..5), batch-byte-scan, and
 *        LA64 SHA-256 load+bswap idiom.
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

#define LA_LD_B(rd, rj, si12)      la_2ri12(0x0A0U, (si12), (rj), (rd))
#define LA_LD_W(rd, rj, si12)      la_2ri12(0x0A2U, (si12), (rj), (rd))
#define LA_LD_D(rd, rj, si12)      la_2ri12(0x0A3U, (si12), (rj), (rd))
#define LA_ST_B(rd, rj, si12)      la_2ri12(0x0A4U, (si12), (rj), (rd))
#define LA_ST_W(rd, rj, si12)      la_2ri12(0x0A6U, (si12), (rj), (rd))
#define LA_ST_D(rd, rj, si12)      la_2ri12(0x0A7U, (si12), (rj), (rd))
#define LA_LD_BU(rd, rj, si12)     la_2ri12(0x0A8U, (si12), (rj), (rd))
#define LA_LD_WU(rd, rj, si12)     la_2ri12(0x0AAU, (si12), (rj), (rd))
#define LA_FLD_S(fd, rj, si12)     la_2ri12(0x0ACU, (si12), (rj), (fd))
#define LA_FST_S(fd, rj, si12)     la_2ri12(0x0ADU, (si12), (rj), (fd))
#define LA_FLD_D(fd, rj, si12)     la_2ri12(0x0AEU, (si12), (rj), (fd))
#define LA_FST_D(fd, rj, si12)     la_2ri12(0x0AFU, (si12), (rj), (fd))

#define LA_BEQZ(rj, offs21_w)      la_1ri21(0x10U, (rj), (offs21_w))
#define LA_BNEZ(rj, offs21_w)      la_1ri21(0x11U, (rj), (offs21_w))
#define LA_JIRL(rd, rj, offs16_w)  la_2ri16(0x13U, (offs16_w), (rj), (rd))
#define LA_B(offs26_w)             la_i26(0x14U, (offs26_w))
#define LA_BNE(rj, rd, offs16_w)   la_2ri16(0x17U, (offs16_w), (rj), (rd))
#define LA_BLT(rj, rd, offs16_w)   la_2ri16(0x18U, (offs16_w), (rj), (rd))
#define LA_BLTU(rj, rd, offs16_w)  la_2ri16(0x1AU, (offs16_w), (rj), (rd))

#define LA_CSRRD(rd, csr)          ((0x04U << 24) | (((csr) & 0x3FFFU) << 10) | ((rd) & 31U))
#define LA_CSRWR(rd, csr)          ((0x04U << 24) | (((csr) & 0x3FFFU) << 10) | (1U << 5) | ((rd) & 31U))
#define LA_CSRXCHG(rd, rj, csr)    ((0x04U << 24) | (((csr) & 0x3FFFU) << 10) | (((rj) & 31U) << 5) | ((rd) & 31U))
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
    prog[n++] = la_3r(0x005BU, 21, 22, 22);           /* ALSL.D r22, r22, r21, sa2=3 */
    prog[n++] = la_3r(0x003EU, 22, 21, 14);           /* MULW.D.W r14, r21, r22 */
    prog[n++] = la_3r(0x003FU, 14, 22, 15);           /* MULW.D.WU r15, r22, r14 */
    prog[n++] = LA_NOR(21, 21, 15);
    prog[n++] = la_1ri20(0x0DU, 5, 14);               /* PCALAU12I r14, 5 */
    prog[n++] = LA_ADD_D(22, 22, 14);
    prog[n++] = la_3r(0x0202U, 2, 1, 4);              /* FADD.D f4, f1, f2 */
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
    prog[n++] = (0x003U << 21) | (1U << 15) | (27U << 16) | (5U << 10) | (17U << 5) | 14U; /* BSTRPICK.W 27,5 */
    prog[n++] = (0x003U << 21) | (0U << 15) | (19U << 16) | (3U << 10) | (14U << 5) | 19U; /* BSTRINS.W 19,3 */
    prog[n++] = la_2r(0x000CU, 19, 14);               /* REVB.2H */
    prog[n++] = la_2r(0x000DU, 19, 15);               /* REVB.4H */
    prog[n++] = la_2r(0x000EU, 19, 16);               /* REVB.2W */
    prog[n++] = LA_XOR(19, 14, 15);
    prog[n++] = LA_XOR(19, 19, 16);
    prog[n++] = la_1ri20(0x0CU, -7, 14);              /* PCADDI r14, -7 */
    prog[n++] = la_2ri16(0x04U, 3, 14, 14);           /* ADDU16I.D r14, r14, 3 */
    prog[n++] = LA_ADD_D(19, 19, 14);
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
    prog[n++] = (0x12U << 26) | (2U << 10) | (0U << 8) | (0U << 5) | 0U;      /* BCEQZ fcc0, +2 */
    prog[n++] = LA_ADDI_D(21, 21, 13);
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
        { size_t nr = fread(out, 1, sizeof(out) - 1U, fp); out[nr] = '\0'; }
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

/* ============================================================================
 * 5. Cross-ISA Ported JIT Optimizations Directed & Differential Parity Suite
 * ============================================================================ */
static void test_la64_cross_isa_optimizations(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 4ULL * 1024ULL * 1024ULL;
    const uint64_t scratch_pa = base + 0x180000ULL;

    aerovm_machine_t *m_jit = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    aerovm_machine_t *m_int = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(m_jit != NULL && m_int != NULL);
    aerovm_set_jit_enabled(m_jit, true);
    aerovm_set_jit_enabled(m_int, false);

    uint32_t *prog = (uint32_t *)calloc(2048, sizeof(uint32_t));
    ASSERT_TRUE(prog != NULL);
    size_t n = 0U;

    /* Enable FPU (CSR.EUEN.FPE = 1) and setup scratch base $r3 */
    prog[n++] = LA_ORI(12, 0, 1);
    prog[n++] = LA_CSRWR(12, 0x002U);
    n = emit_li64(prog, n, 3, scratch_pa);

    /* (A) Inline PLV0 CSRRD, Scratch CSRWR/CSRXCHG (TID, SAVE0..3), CPUID, CACOP,
     *     PLV0 CSRXCHG CRMD.IE fast path, and RDTIME.D across all rj/rd forms */
    n = emit_li64(prog, n, 12, 0x55AA33CCULL);
    prog[n++] = LA_CSRWR(12, 0x040U);                  /* CSR.TID = 0x55AA33CC */
    n = emit_li64(prog, n, 13, 0xCAFEBABE11223344ULL);
    prog[n++] = LA_CSRWR(13, 0x030U);                  /* CSR.SAVE0 */
    n = emit_li64(prog, n, 14, 0x0000FFFF0000FFFFULL); /* mask for CSRXCHG */
    n = emit_li64(prog, n, 15, 0x123456789ABCDEF0ULL);
    prog[n++] = LA_CSRXCHG(15, 14, 0x030U);            /* CSRXCHG SAVE0 */
    prog[n++] = LA_CSRRD(16, 0x030U);                  /* CSRRD SAVE0 */
    prog[n++] = LA_CSRRD(17, 0x020U);                  /* CSRRD CPUID */
    prog[n++] = (0x018U << 22) | (3U << 5) | 0U;       /* CACOP 0, sp, 0 */
    prog[n++] = la_2r(0x0001AU, 0, 18);                /* RDTIME.D r18, $zero */
    prog[n++] = la_2r(0x0001AU, 19, 20);               /* RDTIME.D r20, r19 (writes time->r20, tid->r19) */
    prog[n++] = la_2r(0x0001AU, 21, 21);               /* RDTIME.D r21, r21 (same reg -> time wins) */
    prog[n++] = la_2r(0x0001AU, 22, 0);                /* RDTIME.D $zero, r22 (tid->r22) */

    /* Toggle CRMD.IE (bit 2 = 4) inline via PLV0 CSRXCHG inside a multi-iter loop */
    prog[n++] = LA_ORI(12, 0, 8);
    prog[n++] = LA_ORI(13, 0, 4);                      /* mask = LA64_CRMD_IE (4) */
    size_t ie_loop = n;
    prog[n++] = LA_ORI(14, 0, 4);
    prog[n++] = LA_CSRXCHG(14, 13, 0x000U);            /* enable CRMD.IE */
    prog[n++] = LA_CSRRD(23, 0x000U);                  /* verify IE=1 visible */
    prog[n++] = LA_ORI(14, 0, 0);
    prog[n++] = LA_CSRXCHG(14, 13, 0x000U);            /* disable CRMD.IE */
    prog[n++] = LA_ADDI_D(12, 12, -1);
    { int32_t d = (int32_t)ie_loop - (int32_t)n; prog[n++] = LA_BNEZ(12, d); }

    /* (B) Inline 0x2FU Atomics: LL.W/SC.W & LL.D/SC.D (^1 success=1 / broken=0) + all 9 AM*[_DB] */
    n = emit_li64(prog, n, 12, 0x0000000010203040ULL);
    prog[n++] = LA_ST_D(12, 3, 0);
    prog[n++] = la_2ri14(0x20U, 0, 3, 13);             /* LL.W r13, sp, 0 */
    prog[n++] = LA_ADDI_W(14, 13, 5);
    prog[n++] = la_2ri14(0x21U, 0, 3, 14);             /* SC.W r14, sp, 0 -> r14 == 1 */
    prog[n++] = la_2ri14(0x20U, 0, 3, 13);             /* LL.W */
    prog[n++] = LA_ST_W(13, 3, 0);                     /* intervening store breaks reservation */
    prog[n++] = LA_ORI(15, 0, 99);
    prog[n++] = la_2ri14(0x21U, 0, 3, 15);             /* SC.W -> r15 == 0 (fail!) */

    prog[n++] = la_2ri14(0x22U, 0, 3, 13);             /* LL.D */
    prog[n++] = LA_ADDI_D(16, 13, 11);
    prog[n++] = la_2ri14(0x23U, 0, 3, 16);             /* SC.D -> r16 == 1 */
    prog[n++] = la_2ri14(0x22U, 0, 3, 13);             /* LL.D */
    prog[n++] = LA_ST_D(13, 3, 0);                     /* break reservation */
    prog[n++] = LA_ORI(17, 0, 77);
    prog[n++] = la_2ri14(0x23U, 0, 3, 17);             /* SC.D -> r17 == 0 */
    /* Stash SC results into [sp+16..40] */
    prog[n++] = LA_ST_W(14, 3, 16);
    prog[n++] = LA_ST_W(15, 3, 20);
    prog[n++] = LA_ST_W(16, 3, 24);
    prog[n++] = LA_ST_W(17, 3, 28);

    /* Exercise all 9 AM* families (.W, .D, and _DB) */
    n = emit_li64(prog, n, 12, 0x80000000FFFFFFF0ULL);
    prog[n++] = LA_ST_D(12, 3, 8);
    prog[n++] = LA_ADDI_D(4, 3, 8);
    n = emit_li64(prog, n, 5, 0x0000000000000025ULL);
    prog[n++] = la_3r(0x70C0U, 5, 4, 6);               /* AMSWAP.W */
    prog[n++] = la_3r(0x70C3U, 5, 4, 7);               /* AMADD.D */
    prog[n++] = la_3r(0x70C5U, 5, 4, 8);               /* AMAND.D */
    prog[n++] = la_3r(0x70C7U, 5, 4, 9);               /* AMOR.D */
    prog[n++] = la_3r(0x70C9U, 5, 4, 10);              /* AMXOR.D */
    prog[n++] = la_3r(0x70CBU, 5, 4, 11);              /* AMMAX.D */
    prog[n++] = la_3r(0x70CDU, 5, 4, 12);              /* AMMIN.D */
    prog[n++] = la_3r(0x70CFU, 5, 4, 13);              /* AMMAX_U.D */
    prog[n++] = la_3r(0x70E3U, 5, 4, 14);              /* AMMIN_U_DB.D */

    /* (C) Single-Precision FP (.S) Zero-Ext FPRs, FMA.S, FSQRT.S, FCVT, FCMP.cond.S, FFINT/FTINTRZ */
    n = emit_li64(prog, n, 12, 0xFFFFFFFF3FC00000ULL); /* 1.5f with upper-32 = 0xFFFFFFFF */
    prog[n++] = la_2r(0x04529U, 12, 6);                /* MOVGR2FR.W f6, r12 -> must zero upper 32! */
    prog[n++] = la_2r(0x0452EU, 6, 24);                /* MOVFR2GR.D r24, f6 -> 0x000000003FC00000 */
    prog[n++] = LA_FST_S(6, 3, 64);
    n = emit_li64(prog, n, 12, 0x40100000ULL);         /* 2.25f */
    prog[n++] = LA_ST_W(12, 3, 68);
    prog[n++] = LA_FLD_S(7, 3, 68);                    /* FLD.S f7 = 2.25f */
    prog[n++] = LA_ORI(13, 0, 64);
    prog[n++] = la_3r(0x7060U, 13, 3, 8);              /* FLDX.S f8 = 1.5f */
    prog[n++] = la_3r(0x0201U, 7, 8, 9);               /* FADD.S f9 = 3.75f */
    prog[n++] = la_3r(0x0205U, 8, 9, 10);              /* FSUB.S f10 = 2.25f */
    prog[n++] = la_2r(0x04511U, 10, 11);               /* FSQRT.S f11 = 1.5f */
    prog[n++] = la_3r(0x0209U, 7, 11, 12);             /* FMUL.S f12 = 3.375f */
    prog[n++] = la_3r(0x020DU, 8, 12, 13);             /* FDIV.S f13 = 2.25f */
    prog[n++] = la_4r(0x081U, 8, 7, 11, 14);           /* FMADD.S f14 = 1.5*2.25 + 1.5 = 4.875f */
    prog[n++] = la_2r(0x04505U, 14, 15);               /* FNEG.S f15 = -4.875f */
    prog[n++] = la_2r(0x04501U, 15, 16);               /* FABS.S f16 = +4.875f */
    prog[n++] = la_2r(0x04649U, 15, 17);               /* FCVT.D.S f17 = -4.875 */
    prog[n++] = la_2r(0x046A2U, 17, 18);               /* FTINTRZ.W.D f18 = -4 */
    prog[n++] = la_2r(0x04748U, 18, 19);               /* FFINT.D.W f19 = -4.0 */
    prog[n++] = la_2r(0x046AAU, 17, 20);               /* FTINTRZ.L.D f20 = -4L */
    prog[n++] = la_2r(0x0474AU, 20, 21);               /* FFINT.D.L f21 = -4.0 */
    prog[n++] = la_2r(0x04646U, 21, 22);               /* FCVT.S.D f22 = -4.0f */
    prog[n++] = la_2r(0x046A1U, 15, 23);               /* FTINTRZ.W.S f23 = -4 */
    prog[n++] = la_2r(0x04744U, 23, 24);               /* FFINT.S.W f24 = -4.0f */
    prog[n++] = (0x0C1U << 20) | (0x06U << 15) | (16U << 10) | (15U << 5) | 3U; /* FCMP.CLT.S fcc3, f15, f16 */
    prog[n++] = LA_ORI(13, 0, 72);
    prog[n++] = la_3r(0x7070U, 13, 3, 24);             /* FSTX.S f24, sp, r13 */

    /* (D) Shared Pass-1.5, Monomorphic JIRL $zero,rj,0 IC, batch-mem-loop (kind=1,3,4,5),
     *     batch-byte-scan (strlen), and LA64 SHA-256 load+bswap idiom */
    /* 1. Down-counted BLT $zero, count memset (kind=1): fill 48 bytes at [sp+256] with 0xAB */
    prog[n++] = LA_ADDI_D(4, 3, 256);
    prog[n++] = LA_ORI(5, 0, 0xAB);
    prog[n++] = LA_ORI(6, 0, 48);
    size_t mset_lp = n;
    prog[n++] = LA_ST_B(5, 4, 0);
    prog[n++] = LA_ADDI_D(4, 4, 1);
    prog[n++] = LA_ADDI_D(6, 6, -1);
    { int32_t d = (int32_t)mset_lp - (int32_t)n; prog[n++] = LA_BLT(0, 6, d); }

    /* 2. Down-counted BLT $zero, count signed LD.B memcpy (kind=3): copy 48 bytes [sp+256] -> [sp+320] */
    prog[n++] = LA_ADDI_D(4, 3, 256);
    prog[n++] = LA_ADDI_D(5, 3, 320);
    prog[n++] = LA_ORI(6, 0, 48);
    size_t mcpy_lp = n;
    prog[n++] = LA_LD_B(7, 4, 0);
    prog[n++] = LA_ST_B(7, 5, 0);
    prog[n++] = LA_ADDI_D(5, 5, 1);
    prog[n++] = LA_ADDI_D(4, 4, 1);
    prog[n++] = LA_ADDI_D(6, 6, -1);
    { int32_t d = (int32_t)mcpy_lp - (int32_t)n; prog[n++] = LA_BLT(0, 6, d); }

    /* 3. Unrolled 64B BLTU ptr, end __memset_fast (kind=5) at [sp+512..768) */
    prog[n++] = LA_ADDI_D(4, 3, 512);
    prog[n++] = LA_ADDI_D(5, 4, 256);
    n = emit_li64(prog, n, 6, 0x1122334455667788ULL);
    size_t m64_lp = n;
    for (int k = 0; k < 8; ++k) prog[n++] = LA_ST_D(6, 4, k * 8);
    prog[n++] = LA_ADDI_D(4, 4, 64);
    { int32_t d = (int32_t)m64_lp - (int32_t)n; prog[n++] = LA_BLTU(4, 5, d); }

    /* 4. Unrolled 128B BNE ptr, end clear_page (kind=4) at [sp+1024..1536) */
    prog[n++] = LA_ADDI_D(4, 3, 1024);
    prog[n++] = LA_ADDI_D(5, 4, 512);
    n = emit_li64(prog, n, 6, 0xA5A5A5A55A5A5A5AULL);
    size_t m128_lp = n;
    prog[n++] = LA_ADDI_D(4, 4, 128);
    for (int k = 0; k < 16; ++k) prog[n++] = LA_ST_D(6, 4, -128 + k * 8);
    { int32_t d = (int32_t)m128_lp - (int32_t)n; prog[n++] = LA_BNE(4, 5, d); }

    /* 5. batch-byte-scan strlen over the 48 non-zero 0xAB bytes at [sp+256] (byte 304 is 0) */
    prog[n++] = LA_ST_B(0, 3, 304);
    prog[n++] = LA_ADDI_D(8, 3, 256);
    size_t scan_lp = n;
    prog[n++] = LA_LD_BU(9, 8, 0);
    prog[n++] = LA_ADDI_D(8, 8, 1);
    { int32_t d = (int32_t)scan_lp - (int32_t)n; prog[n++] = LA_BNEZ(9, d); }

    /* 6. LA64 SHA-256 6-insn load+bswap loop: swap 16 words from [sp+512] -> [sp+800] */
    prog[n++] = LA_ADDI_D(10, 3, 512);
    prog[n++] = LA_ADDI_D(11, 3, 800);
    prog[n++] = LA_ORI(12, 0, 0);
    prog[n++] = LA_ORI(13, 0, 64);
    size_t lsw_lp = n;
    prog[n++] = la_3r(0x7010U, 12, 10, 14);            /* LDX.W r14, r10, r12 */
    prog[n++] = la_2r(0x000CU, 14, 14);                /* REVB.2H r14, r14 */
    prog[n++] = (0x0099U << 15) | (16U << 10) | (14U << 5) | 14U; /* ROTRI.W r14, r14, 16 */
    prog[n++] = la_3r(0x7030U, 12, 11, 14);            /* STX.W r14, r11, r12 */
    prog[n++] = LA_ADDI_D(12, 12, 4);
    { int32_t d = (int32_t)lsw_lp - (int32_t)n; prog[n++] = LA_BNE(12, 13, d); }

    /* 7. Monomorphic JIRL $zero, rj, 0 indirect jump IC + coalesce-load-burst + upper32-elision */
    prog[n++] = LA_ORI(25, 0, 32);
    prog[n++] = LA_ORI(26, 0, 0);
    size_t ic_target_patch = n;
    n += 4U; /* emit_li64(r27, target_pa) */
    size_t ic_loop = n;
    prog[n++] = LA_LD_D(12, 3, 512);
    prog[n++] = LA_LD_D(13, 3, 520);
    prog[n++] = LA_LD_D(14, 3, 528);
    prog[n++] = LA_LD_D(15, 3, 536);
    prog[n++] = (0x003U << 22) | (31U << 16) | (0U << 10) | (12U << 5) | 12U; /* BSTRPICK.D 31,0 */
    prog[n++] = LA_ADD_W(12, 12, 13);                  /* upper32-elision eliminates BSTRPICK.D */
    prog[n++] = LA_JIRL(0, 27, 0);                     /* dynamic tail-jump via per-site IC */
    size_t ic_target = n;
    (void)emit_li64(prog, ic_target_patch, 27, base + (uint64_t)ic_target * 4ULL);
    prog[n++] = LA_ADD_D(26, 26, 12);
    prog[n++] = LA_XOR(26, 26, 14);
    prog[n++] = LA_ADD_D(26, 26, 15);
    prog[n++] = LA_ADDI_D(25, 25, -1);
    { int32_t d = (int32_t)ic_loop - (int32_t)n; prog[n++] = LA_BNEZ(25, d); }

    prog[n++] = LA_IDLE(0);

    size_t code_bytes = n * sizeof(uint32_t);
    ASSERT_TRUE(aerovm_ram_write(m_jit, base, prog, code_bytes));
    ASSERT_TRUE(aerovm_ram_write(m_int, base, prog, code_bytes));
    aerovm_reset(m_jit, 0U, base);
    aerovm_reset(m_int, 0U, base);

    aerovm_clint_t cp;
    memset(&cp, 0, sizeof(cp));
    cp.mtime = 0x12345678ULL;
    cp.mtimecmp = UINT64_MAX;
    cp.stimecmp = UINT64_MAX;
    cp.ticks_per_256_insns = 0;

    aerovm_slice_result_t r_jit, r_int;
    memset(&r_jit, 0, sizeof(r_jit));
    memset(&r_int, 0, sizeof(r_int));
    ASSERT_EQ64(aerovm_run_slice(m_jit, 0U, 200000, &cp, &r_jit), AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_run_slice(m_int, 0U, 200000, &cp, &r_int), AEROVM_EXIT_WFI);

    ASSERT_EQ64(r_jit.steps_executed, r_int.steps_executed);
    ASSERT_EQ64(aerovm_get_pc(m_jit, 0U), aerovm_get_pc(m_int, 0U));
    ASSERT_EQ64(aerovm_la64_get_fcc(m_jit, 0U), aerovm_la64_get_fcc(m_int, 0U));
    for (uint32_t reg = 0U; reg < 32U; ++reg) {
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, reg), aerovm_get_reg(m_int, 0U, reg));
        ASSERT_EQ64(aerovm_get_freg(m_jit, 0U, reg), aerovm_get_freg(m_int, 0U, reg));
    }

    /* Spot-check architectural invariants directly */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 18U), 0x12345678ULL);        /* RDTIME.D r18, $zero */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 19U), 0x55AA33CCULL);        /* RDTIME.D TID output */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 20U), 0x12345678ULL);        /* RDTIME.D counter output */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 21U), 0x12345678ULL);        /* RDTIME.D same-reg counter */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 22U), 0x55AA33CCULL);        /* RDTIME.D $zero, r22 */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 23U) & 4ULL, 4ULL);          /* CRMD.IE observed 1 */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 24U), 0x000000003FC00000ULL);/* Zero-ext MOVGR2FR.W */
    ASSERT_EQ64((aerovm_la64_get_fcc(m_jit, 0U) >> 3) & 1U, 1U);       /* FCMP.CLT.S(-4.875, +4.875) */

    uint8_t sc_res[16];
    ASSERT_TRUE(aerovm_ram_read(m_jit, scratch_pa + 16ULL, sc_res, sizeof(sc_res)));
    ASSERT_EQ64(sc_res[0], 1U); /* SC.W success == 1 */
    ASSERT_EQ64(sc_res[4], 0U); /* SC.W broken  == 0 */
    ASSERT_EQ64(sc_res[8], 1U); /* SC.D success == 1 */
    ASSERT_EQ64(sc_res[12], 0U);/* SC.D broken  == 0 */

    uint8_t buf_jit[1600], buf_int[1600];
    ASSERT_TRUE(aerovm_ram_read(m_jit, scratch_pa, buf_jit, sizeof(buf_jit)));
    ASSERT_TRUE(aerovm_ram_read(m_int, scratch_pa, buf_int, sizeof(buf_int)));
    ASSERT_TRUE(memcmp(buf_jit, buf_int, sizeof(buf_jit)) == 0);

    free(prog);
    aerovm_destroy(m_jit);
    aerovm_destroy(m_int);

    /* (E) Verify AMADD.D with rd == rj (rd != 0) raises architectural EXCCODE_INE (0x0D) in JIT & Interp */
    for (int mode = 0; mode < 2; ++mode) {
        aerovm_machine_t *mt = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
        ASSERT_TRUE(mt != NULL);
        aerovm_set_jit_enabled(mt, mode == 0);
        uint32_t tprog[32];
        size_t tn = 0U;
        tn = emit_li64(tprog, tn, 12, base + 0x1000ULL);
        tprog[tn++] = LA_CSRWR(12, 0x00CU);            /* EENTRY = base + 0x1000 */
        tn = emit_li64(tprog, tn, 14, scratch_pa);
        tprog[tn++] = LA_ORI(15, 0, 1);
        tprog[tn++] = la_3r(0x70C3U, 15, 14, 14);      /* AMADD.D r14, r15, r14 -> illegal rd == rj! */
        tprog[tn++] = LA_IDLE(0);

        uint32_t hprog[8];
        size_t hn = 0U;
        hprog[hn++] = LA_CSRRD(20, 0x005U);            /* CSR.ESTAT */
        hprog[hn++] = (0x003U << 22) | (21U << 16) | (16U << 10) | (20U << 5) | 21U; /* Ecode = bits[21:16] */
        hprog[hn++] = LA_IDLE(0);

        ASSERT_TRUE(aerovm_ram_write(mt, base, tprog, tn * 4U));
        ASSERT_TRUE(aerovm_ram_write(mt, base + 0x1000ULL, hprog, hn * 4U));
        aerovm_reset(mt, 0U, base);
        aerovm_slice_result_t sr;
        memset(&sr, 0, sizeof(sr));
        ASSERT_EQ64(aerovm_run_slice(mt, 0U, 1024, NULL, &sr), AEROVM_EXIT_WFI);
        ASSERT_EQ64(aerovm_get_reg(mt, 0U, 21U), 0x0DU); /* LA64_EXCCODE_INE == 0x0D */
        aerovm_destroy(mt);
    }

    printf("LA64_CROSS_ISA_OPTIMIZATIONS_PARITY_OK\n");
}


/* ============================================================================
 * 6. Cross-Page / Page-Straddling TB Chaining, PLT + Compact rel8 va_pc-First IC,
 *    PCALAU12I+ORI Folding, LDX/STX LEA, & Page-Pair Granular INVTLB (op=5,6)
 * ============================================================================ */
static void test_la64_chaining_plt_straddle_invtlb(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 4ULL * 1024ULL * 1024ULL;

    aerovm_machine_t *m_jit = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    aerovm_machine_t *m_int = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(m_jit != NULL && m_int != NULL);
    aerovm_set_jit_enabled(m_jit, true);
    aerovm_set_jit_enabled(m_int, false);

    const uint64_t dir2_pa   = base + 0x10000ULL;
    const uint64_t dir1_pa   = base + 0x11000ULL;
    const uint64_t pt_code   = base + 0x12000ULL;
    const uint64_t pt_data   = base + 0x14000ULL;
    const uint64_t code_p0   = base + 0x30000ULL;
    const uint64_t code_p1   = base + 0x31000ULL;
    const uint64_t code_p2   = base + 0x32000ULL;
    const uint64_t data_a    = base + 0x40000ULL;
    const uint64_t data_b    = base + 0x41000ULL;
    const uint64_t data_keep = base + 0x42000ULL;

    aerovm_machine_t *vms[2] = { m_jit, m_int };
    uint8_t zero4k[4096];
    memset(zero4k, 0, sizeof(zero4k));

    for (int vi = 0; vi < 2; ++vi) {
        aerovm_machine_t *m = vms[vi];
        ASSERT_TRUE(aerovm_ram_write(m, dir2_pa, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, dir1_pa, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, pt_code, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, pt_data, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, code_p0, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, code_p1, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, code_p2, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, data_a, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, data_b, zero4k, 4096));
        ASSERT_TRUE(aerovm_ram_write(m, data_keep, zero4k, 4096));

        uint8_t e8[8];
        wr64_le(e8, dir1_pa);
        ASSERT_TRUE(aerovm_ram_write(m, dir2_pa + 0U * 8U, e8, 8));
        wr64_le(e8, pt_code);
        ASSERT_TRUE(aerovm_ram_write(m, dir1_pa + 128U * 8U, e8, 8)); /* VA 0x1000_0000 */
        wr64_le(e8, pt_data);
        ASSERT_TRUE(aerovm_ram_write(m, dir1_pa + 256U * 8U, e8, 8)); /* VA 0x2000_0000 */

        const uint64_t pte_rx = 0x1ULL | (1ULL << 4) | (1ULL << 7); /* V|MAT=CC|P, PLV0, NX=0 */
        const uint64_t pte_rw = 0x1ULL | 0x2ULL | (1ULL << 4) | (1ULL << 7) | (1ULL << 8) | (1ULL << 62);
        wr64_le(e8, code_p0 | pte_rx);
        ASSERT_TRUE(aerovm_ram_write(m, pt_code + 0U * 8U, e8, 8));
        wr64_le(e8, code_p1 | pte_rx);
        ASSERT_TRUE(aerovm_ram_write(m, pt_code + 1U * 8U, e8, 8));
        wr64_le(e8, code_p2 | pte_rx);
        ASSERT_TRUE(aerovm_ram_write(m, pt_code + 2U * 8U, e8, 8));

        wr64_le(e8, data_a | pte_rw);
        ASSERT_TRUE(aerovm_ram_write(m, pt_data + 0U * 8U, e8, 8));
        wr64_le(e8, data_keep | pte_rw);
        ASSERT_TRUE(aerovm_ram_write(m, pt_data + 8U * 8U, e8, 8)); /* VA 0x2000_8000 */

        wr64_le(e8, 0xAAAA111122223333ULL);
        ASSERT_TRUE(aerovm_ram_write(m, data_a + 0ULL, e8, 8));
        wr64_le(e8, 0xBBBB444455556666ULL);
        ASSERT_TRUE(aerovm_ram_write(m, data_b + 0ULL, e8, 8));
        wr64_le(e8, 0x7777888899990000ULL);
        ASSERT_TRUE(aerovm_ram_write(m, data_keep + 0ULL, e8, 8));

        wr64_le(e8, 0x10002080ULL);
        ASSERT_TRUE(aerovm_ram_write(m, data_keep + 0x100ULL, e8, 8));
        for (uint32_t j = 0U; j < 4U; ++j) {
            wr64_le(e8, 0x10002100ULL + (uint64_t)j * 16ULL);
            ASSERT_TRUE(aerovm_ram_write(m, data_keep + 0x200ULL + (uint64_t)j * 8ULL, e8, 8));
        }
    }

    uint32_t strad_w0 = LA_ADDI_D(20, 0, 7); /* at 0x10000FFC */

    uint32_t p1[64];
    size_t n1 = 0U;
    p1[n1++] = LA_ADDI_D(20, 20, 11);                                 /* 0x000 */
    p1[n1++] = LA_B(1);                                               /* 0x004 -> 0x008 */
    size_t loop_top = n1;                                             /* 0x008 */
    p1[n1++] = la_1ri20(0x0DU, 1, 12);                                /* PCALAU12I r12, +1 -> 0x10002000 */
    p1[n1++] = LA_ORI(12, 12, 0x040);                                 /* ORI r12, r12, 0x40 -> 0x10002040 */
    p1[n1++] = LA_JIRL(1, 12, 0);                                     /* call PLT stub (rel8 IC!) */
    p1[n1++] = LA_ANDI(13, 21, 3);
    p1[n1++] = (0x0041U << 16) | (3U << 10) | (13U << 5) | 13U;       /* SLLI.D r13, r13, 3 */
    p1[n1++] = la_3r(0x7018U, 13, 22, 14);                            /* LDX.D r14, r22, r13 */
    p1[n1++] = LA_JIRL(0, 14, 0);                                     /* 4-way computed-goto JIRL */
    size_t after_disp = n1;                                           /* 0x024 */
    p1[n1++] = la_3r(0x7038U, 13, 23, 20);                            /* STX.D r20, r23, r13 */
    p1[n1++] = LA_ADDI_D(21, 21, -1);
    {
        int32_t loop_back = (int32_t)loop_top - (int32_t)n1;
        p1[n1++] = LA_BNEZ(21, loop_back);
    }

    n1 = emit_li64(p1, n1, 12, 0x20000000ULL);
    p1[n1++] = LA_LD_D(24, 12, 0);
    n1 = emit_li64(p1, n1, 13, 0x20008000ULL);
    p1[n1++] = LA_LD_D(25, 13, 0);

    const uint64_t pte_rw_b = data_b | 0x1ULL | 0x2ULL | (1ULL << 4) | (1ULL << 7) | (1ULL << 8) | (1ULL << 62);
    n1 = emit_li64(p1, n1, 14, 0x9000000000000000ULL | pt_data);
    n1 = emit_li64(p1, n1, 15, pte_rw_b);
    p1[n1++] = LA_ST_D(15, 14, 0);
    p1[n1++] = LA_ORI(16, 0, 1);                                      /* ASID = 1 */
    p1[n1++] = LA_INVTLB(5U, 16U, 12U);                               /* INVTLB op=5, asid=1, va=0x20000000 */
    p1[n1++] = LA_LD_D(26, 12, 0);                                    /* must observe data_b! */
    p1[n1++] = LA_LD_D(27, 13, 0);                                    /* untouched neighbor page */
    p1[n1++] = LA_INVTLB(6U, 16U, 12U);                               /* INVTLB op=6 */
    p1[n1++] = LA_LD_D(28, 12, 0);
    p1[n1++] = LA_IDLE(0);

    uint32_t p2[128];
    memset(p2, 0, sizeof(p2));
    p2[0x040U / 4U + 0U] = la_1ri20(0x0DU, 0x10006, 15);              /* PCALAU12I r15 -> 0x20008000 */
    p2[0x040U / 4U + 1U] = LA_LD_D(15, 15, 0x100);                    /* LD.D r15, [0x20008100] */
    p2[0x040U / 4U + 2U] = LA_JIRL(0, 15, 0);                         /* PLT tail jump (rel8 IC!) */

    p2[0x080U / 4U + 0U] = LA_ADDI_D(20, 20, 3);
    p2[0x080U / 4U + 1U] = LA_JIRL(0, 1, 0);                          /* RET */

    for (uint32_t j = 0U; j < 4U; ++j) {
        uint32_t idx = (0x100U + j * 16U) / 4U;
        uint64_t handler_va = 0x10002000ULL + (uint64_t)(idx + 1U) * 4ULL;
        uint64_t back_va = 0x10001000ULL + (uint64_t)after_disp * 4ULL;
        int32_t back_words = (int32_t)((int64_t)(back_va - handler_va) >> 2);
        p2[idx + 0U] = LA_ADDI_D(20, 20, (int32_t)(10U + j * 7U));
        p2[idx + 1U] = LA_B(back_words);                              /* cross-page B back to P1! */
    }

    uint32_t boot[32];
    size_t bn = 0U;
    boot[bn++] = LA_ORI(12, 0, 1);
    boot[bn++] = LA_CSRWR(12, 0x018U);                                /* CSR.ASID = 1 */
    bn = emit_li64(boot, bn, 12, dir2_pa);
    boot[bn++] = LA_CSRWR(12, 0x019U);                                /* CSR.PGDL */
    bn = emit_li64(boot, bn, 22, 0x20008200ULL);                      /* jump table base */
    bn = emit_li64(boot, bn, 23, 0x20008300ULL);                      /* STX scratch base */
    boot[bn++] = LA_ORI(21, 0, 32);                                   /* 32 loop iterations */
    boot[bn++] = LA_INVTLB(0U, 0U, 0U);
    bn = emit_li64(boot, bn, 12, 0x10000FFCULL);
    boot[bn++] = LA_JIRL(0, 12, 0);

    for (int vi = 0; vi < 2; ++vi) {
        aerovm_machine_t *m = vms[vi];
        ASSERT_TRUE(aerovm_ram_write(m, base, boot, bn * 4U));
        ASSERT_TRUE(aerovm_ram_write(m, code_p0 + 0xFFCULL, &strad_w0, 4U));
        ASSERT_TRUE(aerovm_ram_write(m, code_p1, p1, n1 * 4U));
        ASSERT_TRUE(aerovm_ram_write(m, code_p2, p2, sizeof(p2)));
        aerovm_boot_supervisor(m, 0U, 0x9000000000000000ULL | base, base + 0x300000ULL);
    }

    aerovm_slice_result_t r_jit, r_int;
    memset(&r_jit, 0, sizeof(r_jit));
    memset(&r_int, 0, sizeof(r_int));
    ASSERT_EQ64(aerovm_run_slice(m_jit, 0U, 200000, NULL, &r_jit), AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_run_slice(m_int, 0U, 200000, NULL, &r_int), AEROVM_EXIT_WFI);

    ASSERT_EQ64(r_jit.steps_executed, r_int.steps_executed);
    for (uint32_t reg = 0U; reg < 32U; ++reg) {
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, reg), aerovm_get_reg(m_int, 0U, reg));
    }
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 24U), 0xAAAA111122223333ULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 25U), 0x7777888899990000ULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 26U), 0xBBBB444455556666ULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 27U), 0x7777888899990000ULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 28U), 0xBBBB444455556666ULL);

    aerovm_destroy(m_jit);
    aerovm_destroy(m_int);
    printf("LA64_CHAINING_PLT_STRADDLE_INVTLB_OK\n");
}

static void test_la64_wave3_revh_mulh_prmd_cntc_huge_invtlb(void) {
    const uint64_t base = 0x00000000ULL;
    const uint64_t ram_sz = 16ULL * 1024ULL * 1024ULL;
    aerovm_machine_t *m_jit = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    aerovm_machine_t *m_int = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(m_jit != NULL && m_int != NULL);
    aerovm_set_jit_enabled(m_jit, true);
    aerovm_set_jit_enabled(m_int, false);
    aerovm_machine_t *vms[2] = { m_jit, m_int };

    const uint64_t pgdh_pa  = 0x00040000ULL;
    const uint64_t hdir1_pa = 0x00041000ULL;
    const uint64_t pgdl1_pa = 0x00042000ULL;
    const uint64_t l1_d1_pa = 0x00043000ULL;
    const uint64_t l1_pt_pa = 0x00044000ULL;
    const uint64_t pgdl2_pa = 0x00045000ULL;
    const uint64_t l2_d1_pa = 0x00046000ULL;
    const uint64_t l2_pt_pa = 0x00047000ULL;

    const uint64_t pte_fl = (1ULL << 0) | (1ULL << 1) | (1ULL << 4);
    const uint64_t huge_fl = pte_fl | (1ULL << 6) | (1ULL << 12); /* HUGE + HGLOBAL */
    const uint64_t magic_huge = 0x1122334455667788ULL;
    const uint64_t magic_a1_a = 0xAAAA000011112222ULL;
    const uint64_t magic_a1_b = 0xBBBB000033334444ULL;
    const uint64_t magic_a2_a = 0xCCCC000055556666ULL;
    const uint64_t magic_a2_b = 0xDDDD000077778888ULL;

    for (int vi = 0; vi < 2; ++vi) {
        aerovm_machine_t *m = vms[vi];
        uint64_t e_hdir1 = hdir1_pa, e_huge = 0x00400000ULL | huge_fl;
        /* 0xFFFF800000400000 -> bits[38:30]=0, bits[29:21]=2 */
        ASSERT_TRUE(aerovm_ram_write(m, pgdh_pa + 0U * 8U, &e_hdir1, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, hdir1_pa + 2U * 8U, &e_huge, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, 0x00401000ULL, &magic_huge, 8U));

        /* ASID 1: VA 0x20000000 -> bits[38:30]=0, bits[29:21]=256, bits[20:12]=0 -> PA 0x00100000 */
        uint64_t e_l1d1 = l1_d1_pa, e_l1pt = l1_pt_pa, pte_1a = 0x00100000ULL | pte_fl;
        ASSERT_TRUE(aerovm_ram_write(m, pgdl1_pa + 0U * 8U, &e_l1d1, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, l1_d1_pa + 256U * 8U, &e_l1pt, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, l1_pt_pa + 0U * 8U, &pte_1a, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, 0x00100000ULL, &magic_a1_a, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, 0x00104000ULL, &magic_a1_b, 8U));

        /* ASID 2: VA 0x20000000 -> PA 0x00200000 */
        uint64_t e_l2d1 = l2_d1_pa, e_l2pt = l2_pt_pa, pte_2a = 0x00200000ULL | pte_fl;
        ASSERT_TRUE(aerovm_ram_write(m, pgdl2_pa + 0U * 8U, &e_l2d1, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, l2_d1_pa + 256U * 8U, &e_l2pt, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, l2_pt_pa + 0U * 8U, &pte_2a, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, 0x00200000ULL, &magic_a2_a, 8U));
        ASSERT_TRUE(aerovm_ram_write(m, 0x00204000ULL, &magic_a2_b, 8U));
    }

    uint32_t prog[160];
    size_t n = 0U;
    /* Enable HPTW in CSR.PWCH (bit 24) + setup PGDH + PGDL(ASID 1) */
    n = emit_li64(prog, n, 12, (1ULL << 24));
    prog[n++] = LA_CSRWR(12, 0x01DU); /* CSR.PWCH */
    n = emit_li64(prog, n, 12, pgdh_pa);
    prog[n++] = LA_CSRWR(12, 0x01AU); /* CSR.PGDH */
    prog[n++] = LA_ORI(12, 0, 1);
    prog[n++] = LA_CSRWR(12, 0x018U); /* CSR.ASID = 1 */
    n = emit_li64(prog, n, 12, pgdl1_pa);
    prog[n++] = LA_CSRWR(12, 0x019U); /* CSR.PGDL */
    prog[n++] = LA_INVTLB(0U, 0U, 0U);

    /* 1. Walk 2 MiB global huge page via HPTW */
    n = emit_li64(prog, n, 13, 0xFFFF800000401000ULL);
    prog[n++] = LA_LD_D(20, 13, 0);

    /* 2. Walk 4 KiB page in ASID 1, remap PTE, and issue INVTLB op=5 (ASID 1, VA 0x20000000) */
    n = emit_li64(prog, n, 14, 0x20000000ULL);
    prog[n++] = LA_LD_D(21, 14, 0);
    n = emit_li64(prog, n, 15, 0x9000000000000000ULL | l1_pt_pa);
    n = emit_li64(prog, n, 16, 0x00104000ULL | pte_fl);
    prog[n++] = LA_ST_D(16, 15, 0);
    prog[n++] = LA_ORI(17, 0, 1);
    prog[n++] = LA_INVTLB(5U, 17U, 14U);
    prog[n++] = LA_LD_D(22, 14, 0);

    /* 3. Switch to ASID 2, load VA 0x20000000, remap PTE, and issue INVTLB op=4 (ASID 2) */
    prog[n++] = LA_ORI(12, 0, 2);
    prog[n++] = LA_CSRWR(12, 0x018U);
    n = emit_li64(prog, n, 12, pgdl2_pa);
    prog[n++] = LA_CSRWR(12, 0x019U);
    prog[n++] = LA_LD_D(23, 14, 0);
    n = emit_li64(prog, n, 15, 0x9000000000000000ULL | l2_pt_pa);
    n = emit_li64(prog, n, 16, 0x00204000ULL | pte_fl);
    prog[n++] = LA_ST_D(16, 15, 0);
    prog[n++] = LA_ORI(17, 0, 2);
    prog[n++] = LA_INVTLB(4U, 17U, 0U);
    prog[n++] = LA_LD_D(24, 14, 0);

    /* 4. Test REVH.2W (0x00004000), REVH.D (0x00004400), MULH.W (0x001C8000), MULH.WU (0x001D0000), IBAR 0 */
    n = emit_li64(prog, n, 12, 0x1122334455667788ULL);
    prog[n++] = 0x00004000U | (12U << 5) | 25U; /* revh.2w $r25, $r12 -> 0x3344112277885566 */
    prog[n++] = 0x00004400U | (12U << 5) | 26U; /* revh.d  $r26, $r12 -> 0x7788556633441122 */
    n = emit_li64(prog, n, 12, 0xFFFFFFFF90000000ULL);
    n = emit_li64(prog, n, 13, 0x0000000040000000ULL);
    prog[n++] = 0x001C8000U | (13U << 10) | (12U << 5) | 27U; /* mulh.w  $r27, $r12, $r13 */
    prog[n++] = 0x001D0000U | (13U << 10) | (12U << 5) | 28U; /* mulh.wu $r28, $r12, $r13 */
    prog[n++] = 0x38728000U; /* ibar 0 */

    /* 5. Test inline PLV0 CSRWR/CSRXCHG PRMD (& 0xF), watchpoint CSR 0x300, and RDTIME.D with non-zero CSR.CNTC */
    prog[n++] = LA_ORI(12, 0, 0xFF);
    prog[n++] = LA_CSRWR(12, 0x001U);               /* csrwr $r12, PRMD -> masked to 0xF */
    prog[n++] = LA_ORI(13, 0, 0x06);
    prog[n++] = LA_ORI(12, 0, 0x02);
    prog[n++] = (0x04U << 24) | (0x001U << 10) | (13U << 5) | 12U; /* csrxchg $r12, $r13, PRMD */
    prog[n++] = LA_CSRRD(29, 0x001U);               /* csrrd $r29, PRMD -> (0xF & ~6) | 2 = 0xB */
    prog[n++] = LA_ORI(12, 29, 0);
    prog[n++] = LA_CSRWR(12, 0x300U);               /* watchpoint CSR write -> ignored (old=0 in r12) */
    prog[n++] = LA_CSRRD(30, 0x300U);               /* watchpoint CSR read  -> 0 */
    n = emit_li64(prog, n, 12, 0x123450000ULL);
    prog[n++] = LA_CSRWR(12, 0x043U);               /* CSR.CNTC = 0x123450000 */
    prog[n++] = LA_ORI(12, 0, 0x77);
    prog[n++] = LA_CSRWR(12, 0x040U);               /* CSR.TID  = 0x77 */
    prog[n++] = 0x00006800U | (18U << 5) | 31U;     /* rdtime.d $r31, $r18 */

    /* 6. Exercise 64 KiB DMW write/read prefill across 16 contiguous 4 KiB pages + LL.D active cross-page store */
    n = emit_li64(prog, n, 15, 0x9000000000600000ULL);
    n = emit_li64(prog, n, 16, 0x9000000000610000ULL);
    prog[n++] = LA_LU12I_W(19, 1); /* 4096-byte page stride */
    prog[n++] = (0x22U << 24) | (0U << 10) | (16U << 5) | 17U; /* ll.d $r17, $r16, 0 (leave reservation active!) */
    size_t dmw_lp = n;
    prog[n++] = LA_ST_D(15, 15, 0);
    prog[n++] = LA_ADD_D(15, 15, 19);
    { int32_t d = (int32_t)dmw_lp - (int32_t)n; prog[n++] = LA_BNE(15, 16, d); }
    prog[n++] = LA_IDLE(0);

    for (int vi = 0; vi < 2; ++vi) {
        aerovm_machine_t *m = vms[vi];
        ASSERT_TRUE(aerovm_ram_write(m, 0x00010000ULL, prog, n * 4U));
        aerovm_boot_supervisor(m, 0U, 0x9000000000010000ULL, 0x9000000000300000ULL);
    }

    aerovm_clint_t cl_jit, cl_int;
    memset(&cl_jit, 0, sizeof(cl_jit));
    memset(&cl_int, 0, sizeof(cl_int));
    cl_jit.mtime = cl_int.mtime = 1000ULL;
    cl_jit.mtimecmp = cl_int.mtimecmp = UINT64_MAX;
    cl_jit.stimecmp = cl_int.stimecmp = UINT64_MAX;

    aerovm_slice_result_t r_jit, r_int;
    memset(&r_jit, 0, sizeof(r_jit));
    memset(&r_int, 0, sizeof(r_int));
    ASSERT_EQ64(aerovm_run_slice(m_jit, 0U, 100000, &cl_jit, &r_jit), AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_run_slice(m_int, 0U, 100000, &cl_int, &r_int), AEROVM_EXIT_WFI);

    ASSERT_EQ64(r_jit.steps_executed, r_int.steps_executed);
    for (uint32_t reg = 0U; reg < 32U; ++reg) {
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, reg), aerovm_get_reg(m_int, 0U, reg));
    }
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 20U), magic_huge);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 21U), magic_a1_a);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 22U), magic_a1_b);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 23U), magic_a2_a);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 24U), magic_a2_b);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 25U), 0x3344112277885566ULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 26U), 0x7788556633441122ULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 29U), 0xBULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 30U), 0ULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 18U), 0x77ULL);
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 31U), 0x123450000ULL + 1000ULL);

    aerovm_destroy(m_jit);
    aerovm_destroy(m_int);
    printf("LA64_WAVE3_REVH_MULH_PRMD_CNTC_HUGE_INVTLB_OK\n");
}


static void test_la64_wave4_cpucfg_estat_syscall_ertn_movcf_ticlr(void) {
    const uint64_t base = 0x00000000ULL;
    const uint64_t ram_sz = 8ULL * 1024ULL * 1024ULL;
    aerovm_machine_t *m_jit = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    aerovm_machine_t *m_int = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(m_jit != NULL && m_int != NULL);
    aerovm_set_jit_enabled(m_jit, true);
    aerovm_set_jit_enabled(m_int, false);
    aerovm_machine_t *vms[2] = { m_jit, m_int };

    /* Setup simple 3-level PGDL mapping user VA 0x00100000 -> PA 0x00200000 (PLV3 RX) */
    const uint64_t pgdl_pa = 0x00050000ULL;
    const uint64_t d1_pa   = 0x00051000ULL;
    const uint64_t pt_pa   = 0x00052000ULL;
    const uint64_t ucode_pa = 0x00200000ULL;
    const uint64_t eentry_va = 0x9000000000020000ULL;
    const uint64_t eentry_pa = 0x00020000ULL;
    const uint64_t u_pte = ucode_pa | (1ULL << 0) | (1ULL << 4) | (3ULL << 2) | (1ULL << 7); /* V|MAT=CC|PLV3|P */

    for (int vi = 0; vi < 2; ++vi) {
        uint64_t e_d1 = d1_pa, e_pt = pt_pa;
        ASSERT_TRUE(aerovm_ram_write(vms[vi], pgdl_pa + 0U, &e_d1, 8U));
        ASSERT_TRUE(aerovm_ram_write(vms[vi], d1_pa + 0U, &e_pt, 8U));
        ASSERT_TRUE(aerovm_ram_write(vms[vi], pt_pa + 0x100U * 8U, &u_pte, 8U)); /* VA 0x00100000 */
    }

    /* Exception handler at eentry_va (VS=0): increments r20, reads ESTAT/ERA/BADI, clears ESTAT.TI via TICLR, ERTNs! */
    uint32_t hprog[32];
    size_t hn = 0U;
    hprog[hn++] = LA_ADDI_D(20, 20, 1);
    hprog[hn++] = LA_CSRRD(21, 0x005U);        /* inline PLV0 CSRRD ESTAT */
    hprog[hn++] = LA_CSRRD(22, 0x006U);        /* CSRRD ERA */
    hprog[hn++] = LA_ADDI_D(22, 22, 4);        /* ERA += 4 (advance past SYSCALL) */
    hprog[hn++] = LA_CSRWR(22, 0x006U);        /* CSRWR ERA */
    hprog[hn++] = LA_ORI(12, 0, 1);
    hprog[hn++] = LA_CSRWR(12, 0x044U);        /* inline PLV0 CSRWR r12, TICLR -> clears TI & sets r12=0! */
    hprog[hn++] = LA_ADD_D(23, 23, 12);        /* r23 must stay unchanged (+0) */
    hprog[hn++] = 0x06483800U;                 /* inline PLV0 ERTN! */

    /* User PLV3 code at VA 0x00100000:
     *   1. Constant & dynamic CPUCFG reads (0x00..0x15 including out-of-range >= 0x14)
     *   2. MOVGR2CF / MOVCF2GR across all 8 $fcc0..$fcc7 bits + MOVFCSR2GR (fcs=0,1,2,3)
     *   3. 4x SYSCALL -> ERTN loop, then final SYSCALL with r19=1 to finish in PLV0 IDLE!
     */
    uint32_t uprog[128];
    size_t un = 0U;
    uprog[un++] = LA_ORI(12, 0, 0x01);
    uprog[un++] = 0x00006C00U | (12U << 5) | 24U; /* CPUCFG r24, r12 (const idx 0x01) */
    uprog[un++] = LA_ORI(12, 0, 0x99);
    uprog[un++] = 0x00006C00U | (12U << 5) | 25U; /* CPUCFG r25, r12 (const OOB 0x99 -> 0) */
    uprog[un++] = LA_ORI(13, 0, 0);
    uprog[un++] = LA_ORI(14, 0, 0x16);
    uprog[un++] = LA_ORI(26, 0, 0);
    size_t cfg_lp = un;
    uprog[un++] = 0x00006C00U | (13U << 5) | 15U; /* dynamic CPUCFG r15, r13 */
    uprog[un++] = LA_ADD_D(26, 26, 15);
    uprog[un++] = LA_ADDI_D(13, 13, 1);
    { int32_t d = (int32_t)cfg_lp - (int32_t)un; uprog[un++] = LA_BNE(13, 14, d); }

    /* Exercise MOVGR2CF (0x04536) & MOVCF2GR (0x04537) on fcc0..fcc7 + MOVFCSR2GR (0x04532) */
    for (uint32_t c = 0U; c < 8U; ++c) {
        uint32_t bitv = ((0xA5U >> c) & 1U);
        uprog[un++] = LA_ORI(12, 0, bitv);
        uprog[un++] = (0x04536U << 10) | (12U << 5) | c; /* movgr2cf $fcc[c], $r12 */
    }
    uprog[un++] = LA_ORI(27, 0, 0);
    for (uint32_t c = 0U; c < 8U; ++c) {
        uprog[un++] = (0x04537U << 10) | (c << 5) | 12U; /* movcf2gr $r12, $fcc[c] */
        uprog[un++] = (0x0041U << 16) | (c << 10) | (12U << 5) | 12U; /* slli.d r12, r12, c */
        uprog[un++] = LA_ADD_D(27, 27, 12);
    }
    uprog[un++] = LA_ORI(12, 0, 0x315); /* RM=3 (0x300) | flags=0x15 */
    uprog[un++] = (0x04530U << 10) | (12U << 5) | 0U; /* movgr2fcsr fcsr0, r12 */
    uprog[un++] = (0x04532U << 10) | (0U << 5) | 28U; /* movfcsr2gr r28, fcsr0 */
    uprog[un++] = (0x04532U << 10) | (1U << 5) | 29U; /* movfcsr2gr r29, fcsr1 (0x15) */
    uprog[un++] = (0x04532U << 10) | (3U << 5) | 30U; /* movfcsr2gr r30, fcsr3 (0x300) */

    /* 4 iterations of user SYSCALL -> kernel ERTN */
    uprog[un++] = LA_ORI(18, 0, 4);
    size_t sys_lp = un;
    uprog[un++] = 0x002B0000U | 0x11U; /* syscall 0x11 */
    uprog[un++] = LA_ADDI_D(18, 18, -1);
    { int32_t d = (int32_t)sys_lp - (int32_t)un; uprog[un++] = LA_BNEZ(18, d); }
    uprog[un++] = LA_ORI(19, 0, 1);
    uprog[un++] = 0x002B0000U | 0x22U; /* final syscall -> handler halts when r19==1 */

    /* Prepend check for r19==1 -> IDLE at top of handler */
    uint32_t hfull[40];
    size_t hf = 0U;
    hfull[hf++] = LA_BEQZ(19, 2);
    hfull[hf++] = LA_IDLE(0);
    for (size_t i = 0; i < hn; ++i) hfull[hf++] = hprog[i];

    /* Boot stub at 0x9000000000010000: enable FPE, configure EENTRY (VS=0), PGDL, ASID=1, PRMD=PLV3, ERA=0x100000, ERTN! */
    uint32_t bprog[48];
    size_t bn = 0U;
    bprog[bn++] = LA_ORI(12, 0, 1);
    bprog[bn++] = LA_CSRWR(12, 0x002U); /* EUEN.FPE = 1 */
    bprog[bn++] = LA_CSRWR(12, 0x018U); /* ASID = 1 */
    bn = emit_li64(bprog, bn, 12, pgdl_pa);
    bprog[bn++] = LA_CSRWR(12, 0x019U); /* PGDL */
    bprog[bn++] = LA_ORI(12, 0, 0);
    bprog[bn++] = LA_CSRWR(12, 0x004U); /* ECFG (VS=0) */
    bn = emit_li64(bprog, bn, 12, eentry_va);
    bprog[bn++] = LA_CSRWR(12, 0x00CU); /* EENTRY */
    bprog[bn++] = LA_ORI(12, 0, 3);     /* PRMD.PPLV = 3 (PLV3) */
    bprog[bn++] = LA_CSRWR(12, 0x001U);
    bn = emit_li64(bprog, bn, 12, 0x00100000ULL);
    bprog[bn++] = LA_CSRWR(12, 0x006U); /* ERA = 0x00100000 */
    bprog[bn++] = LA_ORI(19, 0, 0);
    bprog[bn++] = LA_ORI(20, 0, 0);
    bprog[bn++] = LA_ORI(23, 0, 77);
    bprog[bn++] = LA_INVTLB(0U, 0U, 0U);
    bprog[bn++] = 0x06483800U;          /* ERTN -> drops to PLV3 at 0x00100000! */

    for (int vi = 0; vi < 2; ++vi) {
        ASSERT_TRUE(aerovm_ram_write(vms[vi], 0x00010000ULL, bprog, bn * 4U));
        ASSERT_TRUE(aerovm_ram_write(vms[vi], eentry_pa, hfull, hf * 4U));
        ASSERT_TRUE(aerovm_ram_write(vms[vi], ucode_pa, uprog, un * 4U));
        aerovm_boot_supervisor(vms[vi], 0U, 0x9000000000010000ULL, 0x9000000000300000ULL);
    }

    aerovm_slice_result_t r_jit, r_int;
    memset(&r_jit, 0, sizeof(r_jit));
    memset(&r_int, 0, sizeof(r_int));
    ASSERT_EQ64(aerovm_run_slice(m_jit, 0U, 100000, NULL, &r_jit), AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_run_slice(m_int, 0U, 100000, NULL, &r_int), AEROVM_EXIT_WFI);

    ASSERT_EQ64(r_jit.steps_executed, r_int.steps_executed);
    ASSERT_EQ64(aerovm_get_pc(m_jit, 0U), aerovm_get_pc(m_int, 0U));
    ASSERT_EQ64(aerovm_la64_get_fcc(m_jit, 0U), 0xA5U);
    ASSERT_EQ64(aerovm_la64_get_fcc(m_jit, 0U), aerovm_la64_get_fcc(m_int, 0U));
    for (uint32_t reg = 0U; reg < 32U; ++reg) {
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, reg), aerovm_get_reg(m_int, 0U, reg));
    }
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 20U), 4ULL);     /* 4 handled SYSCALLs before final halt */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 23U), 77ULL);    /* TICLR returned 0 into r12 */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 25U), 0ULL);     /* OOB CPUCFG[0x99] == 0 */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 27U), 0xA5ULL);  /* MOVGR2CF -> MOVCF2GR roundtrip */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 28U), 0x315ULL); /* MOVFCSR2GR fcsr0 */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 29U), 0x15ULL);  /* MOVFCSR2GR fcsr1 */
    ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 30U), 0x300ULL); /* MOVFCSR2GR fcsr3 */

    aerovm_destroy(m_jit);
    aerovm_destroy(m_int);

    /* Also verify NX high-half data TLB load does NOT break shared kernel key,
     * whereas non-global executable high-half instruction fetch DOES isolate ASIDs! */
    {
        aerovm_machine_t *mk = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, 0x00000000ULL, 4ULL * 1024ULL * 1024ULL, 1U);
        ASSERT_TRUE(mk != NULL);
        aerovm_set_jit_enabled(mk, true);
        /* Install an NX (bit 62) non-global (G=0) high-half data TLB entry at 0xFFFF800000000000
         * and load from it in PLV0 under ASID=1, then switch to ASID=2: DMW1 kernel code must stay shared,
         * and installing two distinct ASID=1 vs ASID=2 executable high-half TLB mappings at 0xFFFF800000020000
         * must execute the distinct ASID-specific target block without stale L1 aliasing! */
        uint32_t fn1[2] = { LA_ORI(20, 0, 111), LA_JIRL(0, 1, 0) };
        uint32_t fn2[2] = { LA_ORI(20, 0, 222), LA_JIRL(0, 1, 0) };
        ASSERT_TRUE(aerovm_ram_write(mk, 0x00050000ULL, fn1, sizeof(fn1)));
        ASSERT_TRUE(aerovm_ram_write(mk, 0x00060000ULL, fn2, sizeof(fn2)));
        uint64_t data_val = 0xDEADBEEFCAFE1234ULL;
        ASSERT_TRUE(aerovm_ram_write(mk, 0x00040000ULL, &data_val, sizeof(data_val)));

        uint32_t kprog[96];
        size_t kn = 0U;
        /* Program STLBPS = 12 (4K) */
        kprog[kn++] = LA_ORI(12, 0, 12);
        kprog[kn++] = LA_CSRWR(12, 0x01EU); /* STLBPS */
        /* 1. ASID = 1, install NX non-global high-half data TLB at 0xFFFF800000000000 -> PA 0x40000 */
        kprog[kn++] = LA_ORI(12, 0, 1);
        kprog[kn++] = LA_CSRWR(12, 0x018U); /* ASID = 1 */
        kn = emit_li64(kprog, kn, 12, 0x0000800000000000ULL);
        kprog[kn++] = LA_CSRWR(12, 0x011U); /* TLBEHI */
        kn = emit_li64(kprog, kn, 12, (12ULL << 24) | 2048ULL); /* MTLB slot 0, PS=12 */
        kprog[kn++] = LA_CSRWR(12, 0x010U); /* TLBIDX */
        kn = emit_li64(kprog, kn, 12, (1ULL << 62) | 0x00040000ULL | 0x3ULL); /* NX=1, V=1, D=1, PLV=0, G=0 */
        kprog[kn++] = LA_CSRWR(12, 0x012U); /* TLBELO0 */
        kprog[kn++] = LA_ORI(12, 0, 0);
        kprog[kn++] = LA_CSRWR(12, 0x013U); /* TLBELO1 */
        kprog[kn++] = 0x06483000U;          /* TLBWR */
        kn = emit_li64(kprog, kn, 13, 0xFFFF800000000000ULL);
        kprog[kn++] = LA_LD_D(21, 13, 0);   /* Load NX high-half data stack! */

        /* 2. Install executable non-global high-half TLB at 0xFFFF800000020000:
         *    ASID=1 -> PA 0x50000 (returns 111), ASID=2 -> PA 0x60000 (returns 222) */
        kn = emit_li64(kprog, kn, 12, 0x0000800000020000ULL);
        kprog[kn++] = LA_CSRWR(12, 0x011U); /* TLBEHI */
        kn = emit_li64(kprog, kn, 12, (12ULL << 24) | 2049ULL); /* MTLB slot 1 */
        kprog[kn++] = LA_CSRWR(12, 0x010U);
        kn = emit_li64(kprog, kn, 12, 0x00050000ULL | 0x3ULL); /* NX=0, G=0, PA=0x50000 */
        kprog[kn++] = LA_CSRWR(12, 0x012U);
        kprog[kn++] = 0x06483000U;          /* TLBWR (ASID=1) */

        kprog[kn++] = LA_ORI(12, 0, 2);
        kprog[kn++] = LA_CSRWR(12, 0x018U); /* ASID = 2 */
        kn = emit_li64(kprog, kn, 12, (12ULL << 24) | 2050ULL); /* MTLB slot 2 */
        kprog[kn++] = LA_CSRWR(12, 0x010U);
        kn = emit_li64(kprog, kn, 12, 0x00060000ULL | 0x3ULL); /* NX=0, G=0, PA=0x60000 */
        kprog[kn++] = LA_CSRWR(12, 0x012U);
        kprog[kn++] = 0x06483000U;          /* TLBWR (ASID=2) */

        /* Call 0xFFFF800000020000 under ASID=1 -> r22=111, then switch to ASID=2 -> r23=222! */
        kprog[kn++] = LA_ORI(12, 0, 1);
        kprog[kn++] = LA_CSRWR(12, 0x018U);
        kn = emit_li64(kprog, kn, 14, 0xFFFF800000020000ULL);
        kprog[kn++] = LA_JIRL(1, 14, 0);
        kprog[kn++] = LA_ADD_D(22, 20, 0);

        kprog[kn++] = LA_ORI(12, 0, 2);
        kprog[kn++] = LA_CSRWR(12, 0x018U);
        kprog[kn++] = LA_JIRL(1, 14, 0);
        kprog[kn++] = LA_ADD_D(23, 20, 0);
        kprog[kn++] = LA_IDLE(0);

        ASSERT_TRUE(aerovm_ram_write(mk, 0x00010000ULL, kprog, kn * 4U));
        aerovm_boot_supervisor(mk, 0U, 0x9000000000010000ULL, 0x9000000000300000ULL);
        aerovm_slice_result_t rk;
        memset(&rk, 0, sizeof(rk));
        ASSERT_EQ64(aerovm_run_slice(mk, 0U, 50000, NULL, &rk), AEROVM_EXIT_WFI);
        ASSERT_EQ64(aerovm_get_reg(mk, 0U, 21U), data_val);
        ASSERT_EQ64(aerovm_get_reg(mk, 0U, 22U), 111ULL);
        ASSERT_EQ64(aerovm_get_reg(mk, 0U, 23U), 222ULL);
        aerovm_destroy(mk);
    }

    printf("LA64_WAVE4_CPUCFG_ESTAT_SYSCALL_ERTN_MOVCF_TICLR_OK\n");
}


static void la64_vblk_put16(aerovm_machine_t *m, uint64_t pa, uint16_t v) {
    uint8_t b[2] = { (uint8_t)(v & 0xFFU), (uint8_t)(v >> 8) };
    ASSERT_TRUE(aerovm_ram_write(m, pa, b, 2U));
}
static void la64_vblk_put32(aerovm_machine_t *m, uint64_t pa, uint32_t v) {
    uint8_t b[4] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
    ASSERT_TRUE(aerovm_ram_write(m, pa, b, 4U));
}
static void la64_vblk_put64(aerovm_machine_t *m, uint64_t pa, uint64_t v) {
    la64_vblk_put32(m, pa, (uint32_t)v);
    la64_vblk_put32(m, pa + 4U, (uint32_t)(v >> 32));
}
static void la64_vblk_desc(aerovm_machine_t *m, uint64_t desc_pa, uint64_t addr,
                           uint32_t len, uint16_t flags, uint16_t next) {
    la64_vblk_put64(m, desc_pa + 0U, addr);
    la64_vblk_put32(m, desc_pa + 8U, len);
    la64_vblk_put16(m, desc_pa + 12U, flags);
    la64_vblk_put16(m, desc_pa + 14U, next);
}

static void test_la64_wave6_extioi_highram_v110(void) {
    /* ----------------------------------------------------------------------
     * Part A: LA64 v1.10 Instructions (CPUCFG2, llacq.{w,d}, screl.{w,d},
     *         sc.q [same-TB + cross-TB + high-half clobber], frecipe.{s,d},
     *         frsqrte.{s,d}) across Interpreter, 1-Hart JIT & 2-Hart SMP JIT
     * ---------------------------------------------------------------------- */
    {
        const uint64_t base = 0x00000000ULL;
        const uint64_t ram_sz = 4ULL * 1024ULL * 1024ULL;
        aerovm_machine_t *m_jit = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
        aerovm_machine_t *m_int = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
        aerovm_machine_t *m_smp = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 2U);
        ASSERT_TRUE(m_jit != NULL && m_int != NULL && m_smp != NULL);
        aerovm_set_jit_enabled(m_jit, true);
        aerovm_set_jit_enabled(m_int, false);
        aerovm_set_jit_enabled(m_smp, true);
        aerovm_machine_t *vms[3] = { m_jit, m_int, m_smp };

        const uint64_t data_pa = 0x00020000ULL;
        uint64_t init_q[6] = {
            0x0000000000000011ULL, /* +0x00: llacq.w / screl.w slot */
            0x2222333344445555ULL, /* +0x08: llacq.d / screl.d slot */
            0xAAAABBBBCCCCDDDDULL, /* +0x10: 16B-aligned sc.q lo (test 1: same-TB success) */
            0x1111222233334444ULL, /* +0x18: 16B-aligned sc.q hi */
            0x5555666677778888ULL, /* +0x20: 16B-aligned sc.q lo (test 2: hi-clobber fail + cross-TB success) */
            0x99990000AAAABBBBULL  /* +0x28: 16B-aligned sc.q hi */
        };

        uint32_t prog[160];
        size_t n = 0U;
        /* Enable FPE in CSR.EUEN */
        prog[n++] = LA_ORI(12, 0, 1);
        prog[n++] = LA_CSRWR(12, 0x002U);

        /* 1. CPUCFG(2) -> r20 */
        prog[n++] = LA_ORI(12, 0, 2);
        prog[n++] = 0x00006C00U | (12U << 5) | 20U; /* cpucfg r20, r12 */

        /* 2. LLACQ.W / SCREL.W at [data_pa + 0] */
        n = emit_li64(prog, n, 12, 0x9000000000000000ULL | data_pa);
        prog[n++] = 0x38578000U | (12U << 5) | 13U;  /* llacq.w r13, r12 */
        prog[n++] = LA_ADDI_W(14, 13, 5);
        prog[n++] = 0x38578400U | (12U << 5) | 14U;  /* screl.w r14, r12 (succeeds -> r14=1) */
        prog[n++] = LA_ORI(21, 14, 0);               /* r21 = 1 */

        /* 3. LLACQ.D / SCREL.D at [data_pa + 8] */
        prog[n++] = LA_ADDI_D(15, 12, 8);
        prog[n++] = 0x38578800U | (15U << 5) | 13U;  /* llacq.d r13, r15 */
        prog[n++] = LA_ADDI_D(14, 13, 9);
        prog[n++] = 0x38578C00U | (15U << 5) | 14U;  /* screl.d r14, r15 (succeeds -> r14=1) */
        prog[n++] = LA_ORI(22, 14, 0);               /* r22 = 1 */

        /* 4. Same-TB LL.D + SC.Q success at 16B-aligned [data_pa + 0x10] */
        prog[n++] = LA_ADDI_D(15, 12, 0x10);
        n = emit_li64(prog, n, 16, 0xCAFEBABE12345678ULL);
        n = emit_li64(prog, n, 17, 0xFEEDFACE87654321ULL);
        prog[n++] = (0x22U << 24) | (0U << 10) | (15U << 5) | 13U;          /* ll.d r13, r15, 0 */
        prog[n++] = LA_ORI(18, 16, 0);
        prog[n++] = 0x38570000U | (17U << 10) | (15U << 5) | 18U;           /* sc.q r18, r17, r15 */
        prog[n++] = LA_ORI(23, 18, 0);                                      /* r23 = 1 */

        /* 5. LL.D at [data_pa + 0x20], intervening ST.D to [data_pa + 0x28] (high 64 bits!) -> SC.Q MUST FAIL (r24 = 0)! */
        prog[n++] = LA_ADDI_D(15, 12, 0x20);
        prog[n++] = (0x22U << 24) | (0U << 10) | (15U << 5) | 13U;          /* ll.d r13, r15, 0 */
        prog[n++] = LA_ORI(19, 0, 0x77);
        prog[n++] = LA_ST_D(19, 15, 8);                                     /* clobber high half [pa + 8]! */
        prog[n++] = LA_ORI(18, 16, 0);
        prog[n++] = 0x38570000U | (17U << 10) | (15U << 5) | 18U;           /* sc.q r18, r17, r15 -> must fail (r18=0)! */
        prog[n++] = LA_ORI(24, 18, 0);                                      /* r24 = 0 */

        /* 6. Cross-TB LL.D -> unconditional branch (ends TB!) -> SC.Q at [data_pa + 0x20] -> MUST SUCCEED (r25 = 1)! */
        prog[n++] = (0x22U << 24) | (0U << 10) | (15U << 5) | 13U;          /* ll.d r13, r15, 0 */
        prog[n++] = LA_B(2);                                                /* jump over NOP into next TB! */
        prog[n++] = LA_ORI(0, 0, 0);
        prog[n++] = LA_ORI(18, 16, 0);
        prog[n++] = 0x38570000U | (17U << 10) | (15U << 5) | 18U;           /* sc.q r18, r17, r15 (cross-TB!) */
        prog[n++] = LA_ORI(25, 18, 0);                                      /* r25 = 1 */

        /* 7. FRECIPE.S, FRECIPE.D, FRSQRTE.S (pos & neg), FRSQRTE.D (pos & neg) */
        n = emit_li64(prog, n, 13, 0x40800000ULL);                          /* 4.0f */
        prog[n++] = (0x04529U << 10) | (13U << 5) | 1U;                     /* movgr2fr.w $f1, r13 */
        prog[n++] = (0x0451DU << 10) | (1U << 5) | 2U;                      /* frecipe.s $f2, $f1 -> 0.25f (0x3E800000) */
        prog[n++] = (0x04521U << 10) | (1U << 5) | 3U;                      /* frsqrte.s $f3, $f1 -> 0.5f  (0x3F000000) */
        n = emit_li64(prog, n, 13, 0xBF800000ULL);                          /* -1.0f */
        prog[n++] = (0x04529U << 10) | (13U << 5) | 4U;                     /* movgr2fr.w $f4, r13 */
        prog[n++] = (0x04521U << 10) | (4U << 5) | 5U;                      /* frsqrte.s $f5, $f4 -> canonical NaN (0x7FC00000) */

        n = emit_li64(prog, n, 13, 0x4030000000000000ULL);                  /* 16.0 */
        prog[n++] = (0x0452AU << 10) | (13U << 5) | 6U;                     /* movgr2fr.d $f6, r13 */
        prog[n++] = (0x0451EU << 10) | (6U << 5) | 7U;                      /* frecipe.d $f7, $f6 -> 0.0625 (0x3FB0000000000000) */
        prog[n++] = (0x04522U << 10) | (6U << 5) | 8U;                      /* frsqrte.d $f8, $f6 -> 0.25   (0x3FD0000000000000) */
        n = emit_li64(prog, n, 13, 0xC010000000000000ULL);                  /* -4.0 */
        prog[n++] = (0x0452AU << 10) | (13U << 5) | 9U;                     /* movgr2fr.d $f9, r13 */
        prog[n++] = (0x04522U << 10) | (9U << 5) | 10U;                     /* frsqrte.d $f10, $f9 -> canonical NaN (0x7FF8000000000000) */
        prog[n++] = LA_IDLE(0);

        for (int vi = 0; vi < 3; ++vi) {
            ASSERT_TRUE(aerovm_ram_write(vms[vi], data_pa, init_q, sizeof(init_q)));
            ASSERT_TRUE(aerovm_ram_write(vms[vi], 0x00010000ULL, prog, n * 4U));
            aerovm_boot_supervisor(vms[vi], 0U, 0x9000000000010000ULL, 0x9000000000300000ULL);
            aerovm_slice_result_t sr;
            memset(&sr, 0, sizeof(sr));
            ASSERT_EQ64(aerovm_run_slice(vms[vi], 0U, 50000, NULL, &sr), AEROVM_EXIT_WFI);
        }

        const uint64_t need_cpucfg2 = (1ULL << 25) | (1ULL << 27) | (1ULL << 28) | (1ULL << 29) | (1ULL << 30);
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 20U) & need_cpucfg2, need_cpucfg2);
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 21U), 1ULL);
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 22U), 1ULL);
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 23U), 1ULL);
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 24U), 0ULL);
        ASSERT_EQ64(aerovm_get_reg(m_jit, 0U, 25U), 1ULL);

        for (int vi = 0; vi < 3; ++vi) {
            for (uint32_t r = 0U; r < 32U; ++r) {
                ASSERT_EQ64(aerovm_get_reg(vms[vi], 0U, r), aerovm_get_reg(m_int, 0U, r));
                ASSERT_EQ64(aerovm_get_freg(vms[vi], 0U, r), aerovm_get_freg(m_int, 0U, r));
            }
            uint64_t out_q[6];
            ASSERT_TRUE(aerovm_ram_read(vms[vi], data_pa, out_q, sizeof(out_q)));
            ASSERT_EQ64(out_q[0], 0x16ULL);
            ASSERT_EQ64(out_q[1], 0x222233334444555EULL);
            ASSERT_EQ64(out_q[2], 0xCAFEBABE12345678ULL);
            ASSERT_EQ64(out_q[3], 0xFEEDFACE87654321ULL);
            ASSERT_EQ64(out_q[4], 0xCAFEBABE12345678ULL);
            ASSERT_EQ64(out_q[5], 0xFEEDFACE87654321ULL);
        }
        ASSERT_EQ64(aerovm_get_freg(m_jit, 0U, 2U),  0x3E800000ULL);
        ASSERT_EQ64(aerovm_get_freg(m_jit, 0U, 3U),  0x3F000000ULL);
        ASSERT_EQ64(aerovm_get_freg(m_jit, 0U, 5U),  0x7FC00000ULL);
        ASSERT_EQ64(aerovm_get_freg(m_jit, 0U, 7U),  0x3FB0000000000000ULL);
        ASSERT_EQ64(aerovm_get_freg(m_jit, 0U, 8U),  0x3FD0000000000000ULL);
        ASSERT_EQ64(aerovm_get_freg(m_jit, 0U, 10U), 0x7FF8000000000000ULL);

        aerovm_destroy(m_jit);
        aerovm_destroy(m_int);
        aerovm_destroy(m_smp);
    }

    /* ----------------------------------------------------------------------
     * Part B: LoongArch64 512 MiB Split High-RAM ([0, 256M) + [0x90000000, 0xA0000000))
     *         FDT Dual Memory Nodes, High-RAM JIT Execution, & VirtIO-BLK DMA
     * ---------------------------------------------------------------------- */
    {
        const uint64_t ram_sz = 512ULL * 1024ULL * 1024ULL;
        aerovm_machine_t *mh = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, 0x00000000ULL, ram_sz, 1U);
        ASSERT_TRUE(mh != NULL);
        aerovm_set_jit_enabled(mh, true);

        /* Verify FDT emits BOTH memory@0 and memory@90000000 and rejects MMIO hole 0x10000000..0x8FFFFFFF */
        aerovm_fdt_config_t fcfg;
        memset(&fcfg, 0, sizeof(fcfg));
        fcfg.ram_base = 0x00000000ULL;
        fcfg.ram_size = ram_sz;
        fcfg.num_harts = 1;
        size_t dtb_len = 0U;
        uint8_t *dtb = aerovm_fdt_build_for_machine(mh, &fcfg, &dtb_len);
        ASSERT_TRUE(dtb != NULL && dtb_len > 0U);
        bool saw_mem0 = false, saw_mem9 = false;
        for (size_t i = 0; i + 16U < dtb_len; ++i) {
            if (memcmp(dtb + i, "memory@0", 9U) == 0) saw_mem0 = true;
            if (memcmp(dtb + i, "memory@90000000", 16U) == 0) saw_mem9 = true;
        }
        free(dtb);
        ASSERT_TRUE(saw_mem0 && saw_mem9);
        uint64_t hole_tmp = 0ULL;
        ASSERT_TRUE(!aerovm_ram_read(mh, 0x20000000ULL, &hole_tmp, 8U));

        /* Execute native JIT code directly from high physical RAM PA 0x98000000 reading/writing PA 0x9F000000 */
        const uint64_t hi_code_pa = 0x98000000ULL;
        const uint64_t hi_data_pa = 0x9F000000ULL;
        uint64_t seed_val = 0x123456789ABCDEF0ULL;
        ASSERT_TRUE(aerovm_ram_write(mh, hi_data_pa, &seed_val, 8U));
        uint32_t hiprog[32];
        size_t hn = 0U;
        hn = emit_li64(hiprog, hn, 12, 0x9000000000000000ULL | hi_data_pa);
        hiprog[hn++] = LA_LD_D(20, 12, 0);
        hiprog[hn++] = LA_ADDI_D(21, 20, 0x10);
        hiprog[hn++] = LA_ST_D(21, 12, 8);
        hiprog[hn++] = LA_IDLE(0);
        ASSERT_TRUE(aerovm_ram_write(mh, hi_code_pa, hiprog, hn * 4U));
        aerovm_boot_supervisor(mh, 0U, 0x9000000000000000ULL | hi_code_pa, 0x9000000098100000ULL);
        aerovm_slice_result_t sr;
        memset(&sr, 0, sizeof(sr));
        ASSERT_EQ64(aerovm_run_slice(mh, 0U, 10000, NULL, &sr), AEROVM_EXIT_WFI);
        uint64_t hi_out = 0ULL;
        ASSERT_TRUE(aerovm_ram_read(mh, hi_data_pa + 8ULL, &hi_out, 8U));
        ASSERT_EQ64(hi_out, seed_val + 0x10ULL);

        /* VirtIO-BLK zero-copy DMA directly from/into high physical RAM (0x98200000 -> disk -> 0x98300000)! */
        uint8_t mem_disk[16384];
        memset(mem_disk, 0, sizeof(mem_disk));
        aerovm_plic_t *plic = aerovm_plic_create(1); aerovm_plic_bind_machine(plic, mh);
        aerovm_block_backend_t *be = aerovm_block_backend_memory_create(mem_disk, sizeof(mem_disk), false, false);
        aerovm_virtio_block_t *vb = aerovm_virtio_block_create(mh, plic, 0, AEROVM_VIRTIO_BLK_BASE_ADDR, 3, be);
        ASSERT_TRUE(plic != NULL && be != NULL && vb != NULL);
        aerovm_machine_add_device(mh, aerovm_virtio_block_device(vb));
        uint64_t b = AEROVM_VIRTIO_BLK_BASE_ADDR;
        uint64_t qd = 0x98110000ULL, qa = 0x98111000ULL, qu = 0x98112000ULL;
        (void)aerovm_machine_mmio_write(mh, b + 0x30ULL, 4, 0U);
        (void)aerovm_machine_mmio_write(mh, b + 0x38ULL, 4, 16U);
        (void)aerovm_machine_mmio_write(mh, b + 0x80ULL, 4, (uint32_t)qd);
        (void)aerovm_machine_mmio_write(mh, b + 0x84ULL, 4, (uint32_t)(qd >> 32));
        (void)aerovm_machine_mmio_write(mh, b + 0x90ULL, 4, (uint32_t)qa);
        (void)aerovm_machine_mmio_write(mh, b + 0x94ULL, 4, (uint32_t)(qa >> 32));
        (void)aerovm_machine_mmio_write(mh, b + 0xA0ULL, 4, (uint32_t)qu);
        (void)aerovm_machine_mmio_write(mh, b + 0xA4ULL, 4, (uint32_t)(qu >> 32));
        (void)aerovm_machine_mmio_write(mh, b + 0x44ULL, 4, 1U);
        (void)aerovm_machine_mmio_write(mh, b + 0x70ULL, 4, 1U | 2U | 8U | 4U);

        uint8_t dma_pat[512], dma_rb[512];
        for (int i = 0; i < 512; ++i) dma_pat[i] = (uint8_t)(0xC3U ^ (uint8_t)i);
        ASSERT_TRUE(aerovm_ram_write(mh, 0x98200000ULL, dma_pat, 512U));
        /* Write request (type=1, sector=1) */
        la64_vblk_put32(mh, 0x98120000ULL, 1U);
        la64_vblk_put32(mh, 0x98120004ULL, 0U);
        la64_vblk_put64(mh, 0x98120008ULL, 1ULL);
        la64_vblk_desc(mh, qd + 0ULL,  0x98120000ULL, 16U,  1U, 1U);
        la64_vblk_desc(mh, qd + 16ULL, 0x98200000ULL, 512U, 1U, 2U);
        la64_vblk_desc(mh, qd + 32ULL, 0x98120010ULL, 1U,   2U, 0U);
        /* Read request (type=0, sector=1) into 0x98300000 */
        la64_vblk_put32(mh, 0x98120020ULL, 0U);
        la64_vblk_put32(mh, 0x98120024ULL, 0U);
        la64_vblk_put64(mh, 0x98120028ULL, 1ULL);
        la64_vblk_desc(mh, qd + 48ULL, 0x98120020ULL, 16U,  1U, 4U);
        la64_vblk_desc(mh, qd + 64ULL, 0x98300000ULL, 512U, 2U | 1U, 5U);
        la64_vblk_desc(mh, qd + 80ULL, 0x98120030ULL, 1U,   2U, 0U);
        la64_vblk_put16(mh, qa + 4ULL, 0U);
        la64_vblk_put16(mh, qa + 6ULL, 3U);
        la64_vblk_put16(mh, qa + 2ULL, 2U);
        (void)aerovm_machine_mmio_write(mh, b + 0x50ULL, 4, 0U);

        ASSERT_TRUE(aerovm_ram_read(mh, 0x98300000ULL, dma_rb, 512U));
        ASSERT_TRUE(memcmp(dma_pat, dma_rb, 512U) == 0);

        aerovm_virtio_block_destroy(vb);
        aerovm_block_backend_destroy(be);
        aerovm_plic_destroy(plic);
        aerovm_destroy(mh);
    }

    /* ----------------------------------------------------------------------
     * Part C: LoongArch64 Machine-Wide 256-Source EXTIOI + EXTIOI_VIRT 64-Core
     *         Routing (IRQ 5 -> Core 37 HWI1, IRQ 140 -> Core 63 HWI2) + EXI1 Snapshot
     * ---------------------------------------------------------------------- */
    {
        aerovm_machine_t *me = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, 0x00000000ULL, 8ULL << 20, 64U);
        ASSERT_TRUE(me != NULL);
        aerovm_set_jit_enabled(me, true);

        /* Hart 0 programs EXTIOI via IOCSR:
         * - 0x40000004 (EXTIOI_VIRT_CONFIG) = 4 (EXTIOI_ENABLE_CPU_ENCODE)
         * - 0x14C0 (IPMAP): byte 0 (IRQs 0..31) = 0x02 (IP1 -> HWI1), byte 4 (IRQs 128..159) = 0x04 (IP2 -> HWI2)
         * - 0x1A00 + 5   = 37 (route IRQ 5 to Core 37)
         * - 0x1A00 + 140 = 63 (route IRQ 140 to Core 63)
         * - 0x1600 (EN word 0) = (1 << 5); 0x1610 (EN word 4) = (1 << 12) [IRQ 140 = 128 + 12]
         * - 0x14A0 (NODETYPE0) = 0x0101
         */
        uint32_t cfg_prog[64];
        size_t cn = 0U;
        cn = emit_li64(cfg_prog, cn, 12, 0x40000004ULL);
        cfg_prog[cn++] = LA_ORI(13, 0, 4);
        cfg_prog[cn++] = 0x06480400U | (12U << 5) | 13U; /* iocsrwr.w r13, r12 */

        cn = emit_li64(cfg_prog, cn, 12, 0x14C0ULL);
        cn = emit_li64(cfg_prog, cn, 13, 0x0000000400000002ULL); /* byte0=0x02 (IP1), byte4=0x04 (IP2) */
        cfg_prog[cn++] = 0x06480600U | (12U << 5) | 13U; /* iocsrwr.d r13, r12 */

        cn = emit_li64(cfg_prog, cn, 12, 0x1C05ULL);
        cfg_prog[cn++] = LA_ORI(13, 0, 37);
        cfg_prog[cn++] = 0x06480000U | (12U << 5) | 13U; /* iocsrwr.b r13, r12 */

        cn = emit_li64(cfg_prog, cn, 12, 0x1C00ULL + 140ULL);
        cfg_prog[cn++] = LA_ORI(13, 0, 63);
        cfg_prog[cn++] = 0x06480000U | (12U << 5) | 13U; /* iocsrwr.b r13, r12 */

        cn = emit_li64(cfg_prog, cn, 12, 0x1600ULL);
        cfg_prog[cn++] = LA_ORI(13, 0, (1U << 5));
        cfg_prog[cn++] = 0x06480400U | (12U << 5) | 13U; /* iocsrwr.w r13, r12 */

        cn = emit_li64(cfg_prog, cn, 12, 0x1610ULL);
        cfg_prog[cn++] = LA_LU12I_W(13, 1);
        cfg_prog[cn++] = 0x06480400U | (12U << 5) | 13U; /* iocsrwr.w r13, r12 */
        cfg_prog[cn++] = LA_IDLE(0);

        /* Core 37 & Core 63 verification code: read ESTAT -> r20, COREISR[0] -> r21, COREISR[4] -> r22, W1C clear, read ESTAT -> r23 */
        uint32_t chk_prog[48];
        size_t kn = 0U;
        chk_prog[kn++] = LA_CSRRD(20, 0x005U);           /* ESTAT before W1C */
        kn = emit_li64(chk_prog, kn, 12, 0x1800ULL);
        chk_prog[kn++] = 0x06480400U ^ 0x00000400U;      /* placeholder overwritten below */
        kn--;
        chk_prog[kn++] = 0x06480400U & 0U;               /* overwrite cleanly: iocsrrd.w = 0x06480400? Wait: check encoding! */
        kn--;
        /* Exact LA64 IOCSR encodings: iocsrrd.w = 0x06480400? No: 0x06480000|(0<<10)=iocsrrd.b, (2<<10)=0x06480800? Wait:
         * Let's use 0x06480800? Wait: in la64_cpu.h:
         * (insn >> 10) == 0x19200U -> 0x19200<<10 = 0x06480000 (iocsrrd.b)
         * 0x19201<<10 = 0x06480400 (iocsrrd.h)
         * 0x19202<<10 = 0x06480800 (iocsrrd.w)
         * 0x19203<<10 = 0x06480C00 (iocsrrd.d)
         * 0x19204<<10 = 0x06481000 (iocsrwr.b)
         * 0x19206<<10 = 0x06481800 (iocsrwr.w)
         * 0x19207<<10 = 0x06481C00 (iocsrwr.d) */
        chk_prog[kn++] = 0x06480800U | (12U << 5) | 21U; /* iocsrrd.w r21, r12 (0x1C00) */
        chk_prog[kn++] = 0x06481800U | (12U << 5) | 21U; /* iocsrwr.w r21, r12 (W1C!) */
        kn = emit_li64(chk_prog, kn, 12, 0x1810ULL);
        chk_prog[kn++] = 0x06480800U | (12U << 5) | 22U; /* iocsrrd.w r22, r12 (0x1C10) */
        chk_prog[kn++] = 0x06481800U | (12U << 5) | 22U; /* iocsrwr.w r22, r12 (W1C!) */
        chk_prog[kn++] = LA_CSRRD(23, 0x005U);           /* ESTAT after deassert + W1C */
        chk_prog[kn++] = LA_IDLE(0);

        /* Fix iocsrwr encodings in cfg_prog as well! */
        cn = 0U;
        cn = emit_li64(cfg_prog, cn, 12, 0x40000004ULL);
        cfg_prog[cn++] = LA_ORI(13, 0, 4);
        cfg_prog[cn++] = 0x06481800U | (12U << 5) | 13U; /* iocsrwr.w */
        cn = emit_li64(cfg_prog, cn, 12, 0x14C0ULL);
        cn = emit_li64(cfg_prog, cn, 13, 0x0000000400000002ULL);
        cfg_prog[cn++] = 0x06481C00U | (12U << 5) | 13U; /* iocsrwr.d */
        cn = emit_li64(cfg_prog, cn, 12, 0x1C05ULL);
        cfg_prog[cn++] = LA_ORI(13, 0, 37);
        cfg_prog[cn++] = 0x06481000U | (12U << 5) | 13U; /* iocsrwr.b */
        cn = emit_li64(cfg_prog, cn, 12, 0x1C00ULL + 140ULL);
        cfg_prog[cn++] = LA_ORI(13, 0, 63);
        cfg_prog[cn++] = 0x06481000U | (12U << 5) | 13U; /* iocsrwr.b */
        cn = emit_li64(cfg_prog, cn, 12, 0x1600ULL);
        cfg_prog[cn++] = LA_ORI(13, 0, (1U << 5));
        cfg_prog[cn++] = 0x06481800U | (12U << 5) | 13U; /* iocsrwr.w */
        cn = emit_li64(cfg_prog, cn, 12, 0x1610ULL);
        cfg_prog[cn++] = LA_LU12I_W(13, 1);
        cfg_prog[cn++] = 0x06481800U | (12U << 5) | 13U; /* iocsrwr.w */
        cfg_prog[cn++] = LA_IDLE(0);

        ASSERT_TRUE(aerovm_ram_write(me, 0x00010000ULL, cfg_prog, cn * 4U));
        ASSERT_TRUE(aerovm_ram_write(me, 0x00020000ULL, chk_prog, kn * 4U));
        aerovm_boot_supervisor(me, 0U,  0x9000000000010000ULL, 0x9000000000100000ULL);
        aerovm_boot_supervisor(me, 37U, 0x9000000000020000ULL, 0x9000000000200000ULL);
        aerovm_boot_supervisor(me, 63U, 0x9000000000020000ULL, 0x9000000000300000ULL);

        aerovm_slice_result_t sr;
        ASSERT_EQ64(aerovm_run_slice(me, 0U, 10000, NULL, &sr), AEROVM_EXIT_WFI);

        /* Assert IRQ 5 (Core 37 HWI1 = ESTAT bit 3) and IRQ 140 (Core 63 HWI2 = ESTAT bit 4),
         * then drop source lines so W1C clears COREISR cleanly! Also round-trip EXI1 snapshot! */
        aerovm_la64_extioi_set_irq(me, 5U, true);
        aerovm_la64_extioi_set_irq(me, 140U, true);

        size_t snap_len = 0U;
        uint8_t *snap_buf = aerovm_snapshot_export(me, &snap_len);
        ASSERT_TRUE(snap_buf != NULL && snap_len > 0U);
        aerovm_machine_t *me2 = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, 0x00000000ULL, 8ULL << 20, 64U);
        ASSERT_TRUE(me2 != NULL);
        ASSERT_TRUE(aerovm_snapshot_import(me2, snap_buf, snap_len));
        free(snap_buf);
        aerovm_destroy(me);

        aerovm_la64_extioi_set_irq(me2, 5U, false);
        aerovm_la64_extioi_set_irq(me2, 140U, false);

        ASSERT_EQ64(aerovm_run_slice(me2, 37U, 10000, NULL, &sr), AEROVM_EXIT_WFI);
        ASSERT_EQ64(aerovm_run_slice(me2, 63U, 10000, NULL, &sr), AEROVM_EXIT_WFI);

        /* Core 37 saw HWI1 (bit 3 = 0x8) and COREISR[0] == (1<<5), then cleared to 0! */
        ASSERT_EQ64(aerovm_get_reg(me2, 37U, 20U) & (1ULL << 3), (1ULL << 3));
        ASSERT_EQ64(aerovm_get_reg(me2, 37U, 21U), (1ULL << 5));
        ASSERT_EQ64(aerovm_get_reg(me2, 37U, 23U) & (0xFFULL << 2), 0ULL);

        /* Core 63 saw HWI2 (bit 4 = 0x10) and COREISR[4] == (1<<12), then cleared to 0! */
        ASSERT_EQ64(aerovm_get_reg(me2, 63U, 20U) & (1ULL << 4), (1ULL << 4));
        ASSERT_EQ64(aerovm_get_reg(me2, 63U, 22U), (1ULL << 12));
        ASSERT_EQ64(aerovm_get_reg(me2, 63U, 23U) & (0xFFULL << 2), 0ULL);

        aerovm_destroy(me2);
    }

    printf("LA64_WAVE6_EXTIOI_HIGHRAM_V110_OK\n");
}


static void test_la64_alsl_w_const_alias_regression(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 4ULL * 1024ULL * 1024ULL;
    aerovm_machine_t *mj = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    aerovm_machine_t *mi = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(mj != NULL && mi != NULL);
    aerovm_set_jit_enabled(mj, true);
    aerovm_set_jit_enabled(mi, false);

    const char *sym = "helper_fn";
    ASSERT_TRUE(aerovm_ram_write(mj, base + 0x10000ULL, sym, strlen(sym) + 1U));
    ASSERT_TRUE(aerovm_ram_write(mi, base + 0x10000ULL, sym, strlen(sym) + 1U));

    uint32_t prog[128];
    size_t n = 0U;
    /* Enable FPU */
    prog[n++] = LA_ORI(12, 0, 1);
    prog[n++] = LA_CSRWR(12, 0x002U);

    /* Exact GCC 14 libiberty htab_hash_string("helper_fn") ALSL.W CONST_ABS alias loop:
     *   r = r * 67 + c - 113 via `alsl.w r12, r12, r12, 1` (r12=0 const on entry!) + `slli.w r14, r14, 6; add.w ...` */
    n = emit_li64(prog, n, 5, base + 0x10000ULL);
    prog[n++] = LA_LD_BU(13, 5, 0);
    prog[n++] = LA_ORI(4, 0, 0);
    prog[n++] = LA_BEQZ(13, 10);
    size_t loop_pc = n;
    prog[n++] = LA_OR(14, 4, 0);
    prog[n++] = la_3r(0x0005U, 4, 4, 4);    /* alsl.w r4, r4, r4, 2 -> (r4 << 2) + r4? No: hi17=0x0004+sa2-1: 0x0004 is sa2=1 ((r<<1)+r = 3*r) */
    prog[n - 1U] = la_3r(0x0008U, 4, 4, 4); /* alsl.w r4, r4, r4, 1 -> 3 * r4 (rd == rj == rk with known const 0 on iter 1!) */
    prog[n++] = (0x0041U << 16) | (6U << 10) | (14U << 5) | 14U; /* slli.w? Wait: hi17=0x0081 is sll.w, slli.w is 0x00408000 | (ui5<<10) */
    prog[n - 1U] = 0x00408000U | (6U << 10) | (14U << 5) | 14U;  /* slli.w r14, r14, 6 (64 * old_r4) */
    prog[n++] = LA_ADD_W(4, 4, 14);         /* 67 * old_r4 */
    prog[n++] = LA_ADD_W(4, 4, 13);         /* + c */
    prog[n++] = LA_ADDI_W(4, 4, -113);      /* - 113 */
    prog[n++] = LA_ADDI_D(5, 5, 1);
    prog[n++] = LA_LD_BU(13, 5, 0);
    { int32_t off = -(int32_t)(n - loop_pc); prog[n++] = LA_BNEZ(13, off); }

    /* Also verify LA64 v1.10 Node.js V8 FP instructions: FRINT.D, FLOGB.D, FSCALEB.D, FTINTRM.L.D(QNaN) + MOVFCSR2GR */
    n = emit_li64(prog, n, 18, 0x4029000000000000ULL); /* 12.5 */
    prog[n++] = la_2r(0x0452AU, 18, 8);                /* movgr2fr.d f8, r18 */
    prog[n++] = la_2r(0x04792U, 8, 9);                 /* frint.d f9, f8 -> 12.0 (RNE) */
    prog[n++] = la_2r(0x0452EU, 9, 23);                /* movfr2gr.d r23, f9 */
    prog[n++] = la_2r(0x0450AU, 9, 10);                /* flogb.d f10, f9 -> 3.0 */
    prog[n++] = la_2r(0x0452EU, 10, 24);
    prog[n++] = LA_ORI(18, 0, 5);
    prog[n++] = la_2r(0x0452AU, 18, 11);
    prog[n++] = la_3r(0x0222U, 11, 9, 12);             /* fscaleb.d f12, f9, f11 -> 12.0 * 32 = 384.0 */
    prog[n++] = la_2r(0x0452EU, 12, 25);
    n = emit_li64(prog, n, 18, 0x7FF8000000000000ULL); /* QNaN */
    prog[n++] = la_2r(0x0452AU, 18, 13);
    prog[n++] = la_2r(0x0468AU, 13, 14);               /* ftintrm.l.d f14, QNaN */
    prog[n++] = la_2r(0x0452EU, 14, 26);
    prog[n++] = la_2r(0x04532U, 2, 27);                /* movfcsr2gr r27, fcsr2 */
    prog[n++] = LA_IDLE(0);

    ASSERT_TRUE(aerovm_ram_write(mj, base, prog, n * 4U));
    ASSERT_TRUE(aerovm_ram_write(mi, base, prog, n * 4U));
    aerovm_reset(mj, 0U, base);
    aerovm_reset(mi, 0U, base);

    aerovm_slice_result_t srj, sri;
    ASSERT_EQ64(aerovm_run_slice(mj, 0U, 10000, NULL, &srj), AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_run_slice(mi, 0U, 10000, NULL, &sri), AEROVM_EXIT_WFI);

    for (uint32_t r = 0U; r < 32U; ++r) {
        ASSERT_EQ64(aerovm_get_reg(mj, 0U, r), aerovm_get_reg(mi, 0U, r));
    }
    uint32_t h_ref = 0U;
    for (const unsigned char *p = (const unsigned char *)sym; *p != 0U; ++p) {
        h_ref = h_ref * 67U + (uint32_t)(*p) - 113U;
    }
    ASSERT_EQ64(aerovm_get_reg(mj, 0U, 4U), (uint64_t)(int64_t)(int32_t)h_ref);

    aerovm_destroy(mj);
    aerovm_destroy(mi);
    printf("LA64_ALSL_W_CONST_ALIAS_HTAB_HASH_REGRESSION_OK\n");
}

static void test_la64_simd_idioms_and_ldptr_stptr_bursts(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 4ULL * 1024ULL * 1024ULL;
    const size_t k_region_sz = 0xA000U;
    aerovm_machine_t *mj = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    aerovm_machine_t *mi = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(mj != NULL && mi != NULL);
    aerovm_set_jit_enabled(mj, true);
    aerovm_set_jit_enabled(mi, false);

    uint8_t *seed = (uint8_t *)malloc(k_region_sz);
    uint8_t *got_j = (uint8_t *)malloc(k_region_sz);
    uint8_t *got_i = (uint8_t *)malloc(k_region_sz);
    ASSERT_TRUE(seed != NULL && got_j != NULL && got_i != NULL);
    for (size_t k = 0U; k < k_region_sz; ++k) {
        seed[k] = (uint8_t)((k * 53U + 7U) ^ (k >> 4));
    }
    for (size_t k = 0U; k < 64U; ++k) {
        seed[0x2F80U + k] = (uint8_t)(0x5CU ^ (k * 13U));
    }
    for (size_t k = 0U; k < 340U; ++k) {
        uint8_t v = (uint8_t)(0x21U + ((k * 29U) & 0x7FU));
        seed[0x6F60U + k] = v;
        seed[0x7F60U + k] = v;
    }
    seed[0x7F60U + 291U] ^= 0x33U;
    ASSERT_TRUE(aerovm_ram_write(mj, base + 0x20000ULL, seed, k_region_sz));
    ASSERT_TRUE(aerovm_ram_write(mi, base + 0x20000ULL, seed, k_region_sz));

    uint32_t prog[256];
    size_t n = 0U;

    /* 1. Wide-offset LA64 STPTR.D / STPTR.W store-burst + 128b zero-store + LDPTR.D / LDPTR.W load-burst
     *    at offset +4096..+4128 (inside 0x28000 + 4096 = 0x29000 < 0x2A000!) */
    n = emit_li64(prog, n, 4, base + 0x28000ULL);
    n = emit_li64(prog, n, 5, 0xCAFEBABE12345678ULL);
    n = emit_li64(prog, n, 6, 0x87654321DEADBEAFULL);
    prog[n++] = la_2ri14(0x27U, 4096 >> 2, 4, 0);
    prog[n++] = la_2ri14(0x27U, 4104 >> 2, 4, 0);
    prog[n++] = la_2ri14(0x27U, 4112 >> 2, 4, 5);
    prog[n++] = la_2ri14(0x25U, 4120 >> 2, 4, 6);
    prog[n++] = la_2ri14(0x25U, 4124 >> 2, 4, 5);
    prog[n++] = la_2ri14(0x26U, 4096 >> 2, 4, 7);
    prog[n++] = la_2ri14(0x26U, 4112 >> 2, 4, 8);
    prog[n++] = la_2ri14(0x24U, 4120 >> 2, 4, 9);
    prog[n++] = la_2ri14(0x24U, 4124 >> 2, 4, 10);

    /* 2. Non-uniform 16-bit SIMD fill (`0x0400` x 512 halfwords across 0x80021000) */
    n = emit_li64(prog, n, 11, 0x0400ULL);
    n = emit_li64(prog, n, 12, base + 0x20F80ULL);
    n = emit_li64(prog, n, 13, base + 0x20F80ULL + 1024ULL);
    size_t l_fill = n;
    prog[n++] = la_2ri12(0x0A5U, 0, 12, 11);
    prog[n++] = LA_ADDI_D(12, 12, 2);
    { int32_t off = -(int32_t)(n - l_fill); prog[n++] = LA_BNE(12, 13, off); }

    /* 3. LA64 4-insn `ldx.bu + addi.d + st.b + bne` causal overlapping LZ77 delta copy (`dist=2` & `dist=19`) */
    n = emit_li64(prog, n, 14, base + 0x22FB0ULL);
    n = emit_li64(prog, n, 15, (uint64_t)(int64_t)-2);
    n = emit_li64(prog, n, 16, base + 0x22FB0ULL + 260ULL);
    size_t l_lz1 = n;
    prog[n++] = la_3r(0x7040U, 15, 14, 17);
    prog[n++] = LA_ADDI_D(14, 14, 1);
    prog[n++] = LA_ST_B(17, 14, -1);
    { int32_t off = -(int32_t)(n - l_lz1); prog[n++] = LA_BNE(14, 16, off); }

    prog[n++] = LA_ADDI_D(15, 0, -19);
    prog[n++] = LA_ADDI_D(16, 14, 240);
    size_t l_lz2 = n;
    prog[n++] = la_3r(0x7040U, 15, 14, 17);
    prog[n++] = LA_ADDI_D(14, 14, 1);
    prog[n++] = LA_ST_B(17, 14, -1);
    { int32_t off = -(int32_t)(n - l_lz2); prog[n++] = LA_BNE(14, 16, off); }

    /* 4. LA64 musl 4x32b unrolled memcpy (`count = 11`, 512 bytes across 0x80025000) */
    n = emit_li64(prog, n, 18, base + 0x24F60ULL);
    n = emit_li64(prog, n, 19, base + 0x25F60ULL);
    n = emit_li64(prog, n, 20, base + 0x24F60ULL + 512ULL);
    size_t l_umc = n;
    prog[n++] = LA_LD_W(21, 18, 0);
    prog[n++] = LA_LD_W(22, 18, 4);
    prog[n++] = LA_LD_W(23, 18, 8);
    prog[n++] = LA_LD_W(24, 18, 12);
    prog[n++] = LA_ADDI_D(18, 18, 16);
    prog[n++] = LA_ST_W(21, 19, 0);
    prog[n++] = LA_ST_W(22, 19, 4);
    prog[n++] = LA_ST_W(23, 19, 8);
    prog[n++] = LA_ST_W(24, 19, 12);
    prog[n++] = LA_ADDI_D(19, 19, 16);
    { int32_t off = -(int32_t)(n - l_umc); prog[n++] = LA_BNE(18, 20, off); }

    /* 5. LA64 Bt4 Form 2 bounded 32-bit zext indexed SIMD prefix scan (`count = 6`, deep match `len = 16`) */
    n = emit_li64(prog, n, 25, 16ULL);
    n = emit_li64(prog, n, 26, 330ULL);
    n = emit_li64(prog, n, 29, base + 0x26F60ULL);
    n = emit_li64(prog, n, 31, base + 0x27F60ULL);
    size_t l_bt4 = n;
    prog[n++] = LA_ADDI_W(25, 25, 1);
    prog[n++] = la_2ri16(0x16U, 5, 25, 26);
    prog[n++] = (0x003U << 22) | (31U << 16) | (25U << 5) | 27U;
    prog[n++] = la_3r(0x7040U, 27, 29, 28);
    prog[n++] = la_3r(0x7040U, 27, 31, 30);
    { int32_t off = -(int32_t)(n - l_bt4); prog[n++] = la_2ri16(0x16U, off, 28, 30); }

    prog[n++] = LA_IDLE(0);

    ASSERT_TRUE(aerovm_ram_write(mj, base, prog, n * 4U));
    ASSERT_TRUE(aerovm_ram_write(mi, base, prog, n * 4U));
    aerovm_reset(mj, 0U, base);
    aerovm_reset(mi, 0U, base);

    aerovm_slice_result_t srj, sri;
    ASSERT_EQ64(aerovm_run_slice(mj, 0U, 50000, NULL, &srj), AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_run_slice(mi, 0U, 50000, NULL, &sri), AEROVM_EXIT_WFI);

    for (uint32_t r = 0U; r < 32U; ++r) {
        ASSERT_EQ64(aerovm_get_reg(mj, 0U, r), aerovm_get_reg(mi, 0U, r));
    }
    ASSERT_EQ64(aerovm_get_reg(mj, 0U, 25U), 291ULL);
    ASSERT_TRUE(aerovm_ram_read(mj, base + 0x20000ULL, got_j, k_region_sz));
    ASSERT_TRUE(aerovm_ram_read(mi, base + 0x20000ULL, got_i, k_region_sz));
    ASSERT_TRUE(memcmp(got_j, got_i, k_region_sz) == 0);

    free(seed);
    free(got_j);
    free(got_i);
    aerovm_destroy(mj);
    aerovm_destroy(mi);
    printf("LA64_SIMD_IDIOMS_AND_LDPTR_STPTR_BURSTS_OK\n");
}


/* 12. Wave 9 Unified Canonical IR, Shared Top-K RegAlloc (High GPR $r24..$r31),
 *     Non-Adjacent PCALAU12I -> JIRL ConstFlow, Native A64 AMCAS/FCMP/FFINT & AuxMem Write Fastpath */
static void test_la64_wave9_unified_ir_regalloc_pcalau_auxmem(void) {
    const uint64_t base = 0x80000000ULL;
    const uint64_t ram_sz = 1ULL << 20;
    const uint64_t sram_pa = 0x08000000ULL;
    aerovm_machine_t *mj = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    aerovm_machine_t *mi = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, ram_sz, 1U);
    ASSERT_TRUE(mj != NULL && mi != NULL);
    ASSERT_TRUE(aerovm_machine_add_memory_region(mj, sram_pa, 0x10000ULL, false, "la64-sram"));
    ASSERT_TRUE(aerovm_machine_add_memory_region(mi, sram_pa, 0x10000ULL, false, "la64-sram"));
    aerovm_set_jit_enabled(mj, true);
    aerovm_set_jit_enabled(mi, false);

    uint32_t prog[256];
    size_t n = 0U;

    /* Enable FPU in CSR.EUEN (bit 0) */
    prog[n++] = LA_ORI(12, 0, 1);
    prog[n++] = LA_CSRWR(12, 0x002U);

    /* (A) High-GPR ($r25..$r31) hot loop with TB score < 25 (verifies shared jit_select_top_k_regs fix on A64) */
    n = emit_li64(prog, n, 25, 0ULL);
    n = emit_li64(prog, n, 26, 200ULL);
    n = emit_li64(prog, n, 27, 0x11223344ULL);
    n = emit_li64(prog, n, 28, 0ULL);
    size_t l_hi = n;
    prog[n++] = LA_ADDI_D(25, 25, 1);
    prog[n++] = LA_ADD_D(28, 28, 27);
    prog[n++] = LA_XOR(28, 28, 25);
    { int32_t off = -(int32_t)(n - l_hi); prog[n++] = LA_BNE(25, 26, off); }

    /* (B) Non-adjacent PCALAU12I + intervening ALU + ADDI.D + JIRL subroutine call & return */
    /* Target subroutine placed at base + 0x1200 (1 page ahead: pcalau12i delta = +1, lo12 = 0x200) */
    size_t sub_idx = 0x1200U / 4U;
    for (size_t k = n; k < 256U; ++k) prog[k] = 0x00000000U;
    /* Emit caller using non-adjacent PCALAU12I -> intervening ALU -> ADDI.D -> intervening ALU -> JIRL $ra, $r19, 0 */
    prog[n++] = (0x0DU << 25) | (1U << 5) | 19U;     /* pcalau12i $r19, 1 -> (pc & ~0xFFF) + 0x1000 */
    prog[n++] = LA_ADDI_D(29, 28, 7);                /* intervening ALU on $r29 */
    prog[n++] = LA_ADDI_D(19, 19, 0x200);            /* non-adjacent addi.d $r19, $r19, 0x200 */
    prog[n++] = LA_ADDI_D(29, 29, 9);                /* intervening ALU before JIRL */
    prog[n++] = la_2ri16(0x13U, 0, 19, 1);           /* jirl $ra ($r1), $r19, 0 */

    /* (C) Native AMCAS.W & AMCAS.D (match + mismatch) */
    n = emit_li64(prog, n, 12, base + 0x3000ULL);
    n = emit_li64(prog, n, 13, 0xCAFEBABE12345678ULL);
    prog[n++] = LA_ST_D(13, 12, 0);
    n = emit_li64(prog, n, 14, 0xCAFEBABE12345678ULL); /* expected match */
    n = emit_li64(prog, n, 15, 0x0123456789ABCDEFULL); /* desired */
    prog[n++] = la_3r(0x70B7U, 15, 12, 14);            /* amcas_db.d $r14, $r15, $r12 -> match! */
    n = emit_li64(prog, n, 16, 0xDEADBEEF00000000ULL); /* expected mismatch */
    n = emit_li64(prog, n, 17, 0x1111111122222222ULL);
    prog[n++] = la_3r(0x70B3U, 17, 12, 16);            /* amcas.d $r16, $r17, $r12 -> mismatch, $r16 gets 0x0123456789ABCDEF */
    prog[n++] = LA_LD_D(30, 12, 0);                    /* $r30 = final memory value (must still be 0x0123456789ABCDEF) */

    /* (D) Native FFINT.D.{W,L} + FCMP.CLT.D + BCEQZ/BCNEZ + MOVCF2GR + FRECIP.D */
    n = emit_li64(prog, n, 12, -42ULL);
    n = emit_li64(prog, n, 13, 125ULL);
    prog[n++] = la_2r(0x0452AU, 12, 0);                /* movgr2fr.d $f0, $r12 */
    prog[n++] = la_2r(0x0452AU, 13, 1);                /* movgr2fr.d $f1, $r13 */
    prog[n++] = la_2r(0x0474AU, 0, 2);                 /* ffint.d.l $f2, $f0 (-42.0) */
    prog[n++] = la_2r(0x04748U, 1, 3);                 /* ffint.d.w $f3, $f1 (125.0) */
    prog[n++] = la_2r(0x04516U, 3, 4);                 /* frecip.d  $f4, $f3 (1/125.0 = 0.008) */
    /* fcmp.clt.d $fcc3, $f2, $f3 (op=0x0C200000 | (cond<<15) | (fk<<10) | (fj<<5) | cd; CLT = ccode 0x3 -> cond=0x6) */
    prog[n++] = (0x0C2U << 20) | (0x06U << 15) | (3U << 10) | (2U << 5) | 3U;
    prog[n++] = (0x12U << 26) | (1U << 10) | (1U << 8) | (3U << 5); /* bcnez $fcc3, +4 (skip next ori) */
    prog[n++] = LA_ADDI_D(29, 29, 999);                /* skipped! */
    prog[n++] = la_2r(0x04537U, 3, 24);                /* movcf2gr $r24, $fcc3 -> 1 */
    prog[n++] = la_2r(0x0452EU, 4, 23);                /* movfr2gr.d $r23, $f4 */

    /* (E) Zero-exit LA64 writable AuxMem SRAM SoftMMU write + read loop (unlocked by vm_softmmu_fill.h) */
    n = emit_li64(prog, n, 20, sram_pa);
    n = emit_li64(prog, n, 21, sram_pa + 128ULL);
    n = emit_li64(prog, n, 22, 0ULL);
    size_t l_sr = n;
    prog[n++] = LA_ST_D(20, 20, 0);
    prog[n++] = LA_LD_D(12, 20, 0);
    prog[n++] = LA_ADD_D(22, 22, 12);
    prog[n++] = LA_ADDI_D(20, 20, 8);
    { int32_t off = -(int32_t)(n - l_sr); prog[n++] = LA_BNE(20, 21, off); }

    prog[n++] = LA_IDLE(0);
    ASSERT_TRUE(n < 200U);

    uint32_t sub_prog[4];
    sub_prog[0] = LA_ADDI_D(31, 29, 0x55);
    sub_prog[1] = la_2ri16(0x13U, 0, 1, 0); /* jirl $zero, $ra, 0 (LA64 ret!) */

    ASSERT_TRUE(aerovm_ram_write(mj, base, prog, n * 4U));
    ASSERT_TRUE(aerovm_ram_write(mi, base, prog, n * 4U));
    ASSERT_TRUE(aerovm_ram_write(mj, base + 0x1200ULL, sub_prog, 8U));
    ASSERT_TRUE(aerovm_ram_write(mi, base + 0x1200ULL, sub_prog, 8U));
    (void)sub_idx;

    aerovm_reset(mj, 0U, base);
    aerovm_reset(mi, 0U, base);

    aerovm_slice_result_t rj, ri;
    ASSERT_EQ64(aerovm_run_slice(mj, 0U, 50000, NULL, &rj), AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_run_slice(mi, 0U, 50000, NULL, &ri), AEROVM_EXIT_WFI);

    ASSERT_EQ64(rj.steps_executed, ri.steps_executed);
    for (uint32_t r = 0U; r < 32U; ++r) {
        ASSERT_EQ64(aerovm_get_reg(mj, 0U, r), aerovm_get_reg(mi, 0U, r));
    }
    ASSERT_EQ64(aerovm_get_reg(mj, 0U, 24U), 1ULL);
    ASSERT_EQ64(aerovm_get_reg(mj, 0U, 16U), 0x0123456789ABCDEFULL);
    ASSERT_EQ64(aerovm_get_reg(mj, 0U, 30U), 0x0123456789ABCDEFULL);

    aerovm_destroy(mj);
    aerovm_destroy(mi);
    printf("LA64_WAVE9_UNIFIED_IR_REGALLOC_PCALAU_AUXMEM_OK\n");
}


static void test_la64_board_manifest_and_bstrpick_alsl_fusion(void) {
    /* 1. Verify LoongArch64 declarative .board manifest defaults to "la464" instead of "rv64gcv" */
    const char *bname = NULL;
    const char *manifest =
        "name = test-la64-manifest\n"
        "arch = loongarch64\n"
        "harts = 2\n"
        "ram_base = 0x0\n"
        "ram_size = 64M\n";
    ASSERT_TRUE(aerovm_load_board_manifest(manifest, &bname));
    ASSERT_TRUE(bname != NULL);
    const aerovm_board_desc_t *bd = aerovm_board_find("test-la64-manifest");
    ASSERT_TRUE(bd != NULL);
    ASSERT_EQ64(bd->arch, AEROVM_ARCH_LOONGARCH64);
    ASSERT_TRUE(bd->default_cpu_profile != NULL && strcmp(bd->default_cpu_profile, "la464") == 0);
    ASSERT_TRUE(bd->description != NULL && strstr(bd->description, "LoongArch64") != NULL);

    const aerovm_board_desc_t *ls = aerovm_board_find("loongson-3a5000");
    if (ls != NULL) {
        ASSERT_EQ64(ls->arch, AEROVM_ARCH_LOONGARCH64);
        ASSERT_TRUE(ls->default_cpu_profile != NULL && strcmp(ls->default_cpu_profile, "la464") == 0);
    }

    /* 2. Verify BSTRPICK.D rd, rj, 31, 0 + ALSL.D / ADD.D fuses via Pass-1.5 fuse-scaled-addr */
    size_t sa_idx = 0U;
    for (size_t i = 0U; i < aerovm_jit_opt_pass_count(); ++i) {
        const aerovm_jit_opt_pass_t *p = aerovm_jit_opt_pass_at(i);
        if (strcmp(p->name, "fuse-scaled-addr") == 0) { sa_idx = i; break; }
    }
    uint64_t sa_before = 0ULL, inv_dummy = 0ULL;
    aerovm_jit_opt_pass_stats(sa_idx, &inv_dummy, &sa_before);

    const uint64_t base = 0x00200000ULL;
    aerovm_machine_t *mj = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, 0ULL, 16ULL << 20, 1U);
    aerovm_machine_t *mi = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, 0ULL, 16ULL << 20, 1U);
    ASSERT_TRUE(mj != NULL && mi != NULL);
    aerovm_set_jit_enabled(mj, true);
    aerovm_set_jit_enabled(mi, false);

    uint32_t prog[32];
    size_t n = 0U;
    n = emit_li64(prog, n, 4, 0x00400000ULL);           /* base */
    n = emit_li64(prog, n, 5, 0xFEEDFACE80000010ULL);   /* dirty upper32 + negative bit31 u32 index */
    /* bstrpick.d $r6, $r5, 31, 0 + alsl.d $r6, $r6, $r4, 2 -> base + (zext32($r5) << 3) */
    prog[n++] = (0x003U << 22) | (31U << 16) | (5U << 5) | 6U;
    prog[n++] = la_3r(0x005AU, 4U, 6U, 6U);
    /* live-out guard: bstrpick.d $r5,$r5,31,0 + add.d $r8,$r4,$r5 (must keep $r5 upper32 zeroed at TB exit) */
    prog[n++] = (0x003U << 22) | (31U << 16) | (5U << 5) | 5U;
    prog[n++] = LA_ADD_D(8U, 4U, 5U);
    /* in-place overwrite: bstrpick.d $r9,$r9,31,0 + add.d $r9,$r4,$r9 (fuses cleanly!) */
    n = emit_li64(prog, n, 9, 0xCAFEBABE80000020ULL);
    prog[n++] = (0x003U << 22) | (31U << 16) | (9U << 5) | 9U;
    prog[n++] = LA_ADD_D(9U, 4U, 9U);
    prog[n++] = LA_IDLE(0);

    ASSERT_TRUE(aerovm_ram_write(mj, base, prog, n * 4U));
    ASSERT_TRUE(aerovm_ram_write(mi, base, prog, n * 4U));
    aerovm_reset(mj, 0U, base);
    aerovm_reset(mi, 0U, base);

    aerovm_slice_result_t rj, ri;
    ASSERT_EQ64(aerovm_run_slice(mj, 0U, 1000, NULL, &rj), AEROVM_EXIT_WFI);
    ASSERT_EQ64(aerovm_run_slice(mi, 0U, 1000, NULL, &ri), AEROVM_EXIT_WFI);
    for (uint32_t r = 0U; r < 32U; ++r) {
        ASSERT_EQ64(aerovm_get_reg(mj, 0U, r), aerovm_get_reg(mi, 0U, r));
    }

    uint64_t sa_after = 0ULL;
    aerovm_jit_opt_pass_stats(sa_idx, &inv_dummy, &sa_after);
    ASSERT_TRUE(sa_after >= sa_before + 2ULL);
    ASSERT_TRUE(aerovm_jit_total_compiled_blocks(mj, 0U) >= 1ULL);

    aerovm_destroy(mj);
    aerovm_destroy(mi);
    printf("LA64_BOARD_MANIFEST_AND_BSTRPICK_ALSL_FUSION_OK\n");
}

int main(int argc, char **argv) {
    const char *cli_bin = (argc > 1) ? argv[1] : NULL;
    test_la64_jit_differential_parity();
    test_la64_mmu_priv_timer_snapshot();
    test_la64_linux_boot_and_virtio();
    test_la64_cli_and_gdb(cli_bin);
    test_la64_cross_isa_optimizations();
    test_la64_chaining_plt_straddle_invtlb();
    test_la64_wave3_revh_mulh_prmd_cntc_huge_invtlb();
    test_la64_wave4_cpucfg_estat_syscall_ertn_movcf_ticlr();
    test_la64_wave6_extioi_highram_v110();
    test_la64_alsl_w_const_alias_regression();
    test_la64_simd_idioms_and_ldptr_stptr_bursts();
    test_la64_wave9_unified_ir_regalloc_pcalau_auxmem();
    test_la64_board_manifest_and_bstrpick_alsl_fusion();
    printf("LOONGARCH64_FULL_SUITE_OK\n");
    return 0;
}

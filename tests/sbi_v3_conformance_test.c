/*
 * Ratified RISC-V SBI v3.0 Full Conformance & Fast-Path Suite (`sbi_v3_conformance_test.c`)
 *
 * Verifies full compliance with RISC-V SBI v3.0 (ratified July 2025) across BOTH
 * the Native Host JIT (x86-64 / AArch64) and the Pure-C Interpreter:
 *   1. Binary Encoding (signed 32-bit EID/FID, error codes 0..-14, hart masks)
 *   2. BASE (0x10, FID 0..6, v3.0 0x03000000, configurable impl_id, CPU profile IDs)
 *   3. TIME (0x54494D45) & Legacy v0.1 (0x00..0x08) strictly preserving a1
 *   4. sPI  (0x00735049) & RFNC (0x52464E43, FID 0..6) edge cases
 *   5. DBCN (0x4442434E, FID 0..2) across DDR RAM, writable SRAM, and RO BootROM
 *   6. PMU  (0x00504D55, FID 0..8 incl. v2.0 4 KiB snapshot & v3.0 event_get_info)
 *   7. FWFT (0x46574654, FID 0..1: MISALIGNED_EXC_DELEG, live Sv39 PTE_AD_HW_UPDATING
 *           hardware Svadu page-table A/D bit updates, and LOCK enforcement)
 *   8. STA  (0x00535441, FID 0: 64-byte aligned struct sbi_sta_struct)
 *   9. HSM  (0x0048534D, FID 0..3) & SUSP (0x53555350, FID 0) SMP + non-retentive resume
 *  10. "sbi_v3" VM Snapshot Save/Restore & Dynamic Plugin Custom SBI Extension (0x0A000042)
 */
#include "aerovm.h"

#include <assert.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RAM_BASE 0x80000000ULL
#define RAM_SIZE (16ULL * 1024ULL * 1024ULL)

/* Standard SBI v3.0 EIDs & Error Codes */
#define EID_BASE 0x00000010ULL
#define EID_TIME 0x54494D45ULL
#define EID_SPI  0x00735049ULL
#define EID_RFNC 0x52464E43ULL
#define EID_HSM  0x0048534DULL
#define EID_SRST 0x53525354ULL
#define EID_PMU  0x00504D55ULL
#define EID_DBCN 0x4442434EULL
#define EID_SUSP 0x53555350ULL
#define EID_STA  0x00535441ULL
#define EID_FWFT 0x46574654ULL

#define SBI_OK                   (0LL)
#define SBI_ERR_FAILED           (-1LL)
#define SBI_ERR_NOT_SUPPORTED    (-2LL)
#define SBI_ERR_INVALID_PARAM    (-3LL)
#define SBI_ERR_DENIED           (-4LL)
#define SBI_ERR_INVALID_ADDRESS  (-5LL)
#define SBI_ERR_ALREADY_AVAIL    (-6LL)
#define SBI_ERR_ALREADY_STARTED  (-7LL)
#define SBI_ERR_ALREADY_STOPPED  (-8LL)
#define SBI_ERR_NO_SHMEM         (-9LL)
#define SBI_ERR_DENIED_LOCKED    (-14LL)

/* Tiny RV64I/Zicsr instruction encoders */
static uint32_t rv_ecall(void) { return 0x00000073U; }
static uint32_t rv_sret(void)  { return 0x10200073U; }
static uint32_t rv_sfence_vma(void) { return 0x12000073U; }
static uint32_t rv_nop(void)   { return 0x00000013U; }
static uint32_t rv_addi(uint32_t rd, uint32_t rs1, int32_t imm) {
    return (((uint32_t)imm & 0xFFFU) << 20) | (rs1 << 15) | (0U << 12) | (rd << 7) | 0x13U;
}
static uint32_t rv_lui(uint32_t rd, uint32_t imm20) {
    return ((imm20 & 0xFFFFFU) << 12) | (rd << 7) | 0x37U;
}
static uint32_t rv_sd(uint32_t rs2, uint32_t rs1, int32_t imm) {
    uint32_t u = (uint32_t)imm & 0xFFFU;
    return ((u >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (3U << 12) | ((u & 0x1FU) << 7) | 0x23U;
}
static uint32_t rv_bne(uint32_t rs1, uint32_t rs2, int32_t off) {
    uint32_t u = (uint32_t)off & 0x1FFFU;
    return (((u >> 12) & 1U) << 31) | (((u >> 5) & 0x3FU) << 25) |
           (rs2 << 20) | (rs1 << 15) | (1U << 12) |
           (((u >> 1) & 0xFU) << 8) | (((u >> 11) & 1U) << 7) | 0x63U;
}
static uint32_t rv_csrrw(uint32_t rd, uint32_t csr, uint32_t rs1) {
    return ((csr & 0xFFFU) << 20) | (rs1 << 15) | (1U << 12) | (rd << 7) | 0x73U;
}
static uint32_t rv_csrrs(uint32_t rd, uint32_t csr, uint32_t rs1) {
    return ((csr & 0xFFFU) << 20) | (rs1 << 15) | (2U << 12) | (rd << 7) | 0x73U;
}

static void write_le32_h(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}
static void write_le64_h(uint8_t *p, uint64_t v) {
    for (unsigned i = 0U; i < 8U; ++i) p[i] = (uint8_t)(v >> (8U * i));
}
static uint32_t read_le32_h(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t read_le64_h(const uint8_t *p) {
    uint64_t v = 0ULL;
    for (unsigned i = 0U; i < 8U; ++i) v |= (uint64_t)p[i] << (8U * i);
    return v;
}

typedef struct {
    char     tx_buf[4096];
    size_t   tx_len;
    aerovm_machine_t *m;
    aerovm_control_t *ctl;
    bool     use_jit;
} sbi_harness_t;

static void harness_uart_tx(void *user, uint8_t ch) {
    sbi_harness_t *h = (sbi_harness_t *)user;
    if (h->tx_len + 1U < sizeof(h->tx_buf)) {
        h->tx_buf[h->tx_len++] = (char)ch;
        h->tx_buf[h->tx_len] = '\0';
    }
}

static void harness_init(sbi_harness_t *h, uint32_t num_harts, bool use_jit, const char *cpu_profile) {
    memset(h, 0, sizeof(*h));
    h->use_jit = use_jit;
    h->m = aerovm_create(RAM_BASE, RAM_SIZE, num_harts);
    assert(h->m != NULL);
    aerovm_set_jit_enabled(h->m, use_jit);
    if (cpu_profile != NULL) {
        bool ok = aerovm_set_cpu_profile(h->m, cpu_profile);
        assert(ok);
    }
    /* Add writable SRAM (0x0C000000, 64 KiB) and read-only BootROM (0x00010000, 16 KiB) */
    assert(aerovm_machine_add_memory_region(h->m, 0x0C000000ULL, 0x10000ULL, false, "test_sram"));
    assert(aerovm_machine_add_memory_region(h->m, 0x00010000ULL, 0x04000ULL, true,  "test_bootrom"));

    aerovm_control_options_t opt;
    memset(&opt, 0, sizeof(opt));
    opt.uart_base = AEROVM_CONTROL_DEFAULT_UART;
    opt.plic_base = AEROVM_PLIC_BASE_ADDR;
    opt.enable_uart = true;
    opt.enable_plic = true;
    opt.uart_tx = harness_uart_tx;
    opt.uart_user = h;
    opt.max_steps = 50000;
    opt.chunk_steps = 1024;
    opt.wfi_wait = true;
    h->ctl = aerovm_control_create(h->m, &opt);
    assert(h->ctl != NULL);

    /* Place a deterministic ECALL + SRST shutdown stub at RAM_BASE:
     *   0x80000000: ecall          (executes caller-populated SBI request)
     *   0x80000004: addi t0, a0, 0 (save sbiret.error in x5/t0)
     *   0x80000008: addi t1, a1, 0 (save sbiret.value in x6/t1)
     *   0x8000000C: lui  a7, 0x53525 ; addi a7, a7, 0x354 (SRST = 0x53525354)
     *   0x80000014: addi a6, x0, 0
     *   0x80000018: addi a0, x0, 0 (SHUTDOWN)
     *   0x8000001C: addi a1, x0, 0 (NONE)
     *   0x80000020: ecall          */
    uint32_t stub[] = {
        rv_ecall(),
        rv_addi(5, 10, 0),
        rv_addi(6, 11, 0),
        rv_lui(17, 0x53525U),
        rv_addi(17, 17, 0x354),
        rv_addi(16, 0, 0),
        rv_addi(10, 0, 0),
        rv_addi(11, 0, 0),
        rv_ecall()
    };
    uint8_t raw[sizeof(stub)];
    for (size_t i = 0U; i < sizeof(stub) / 4U; ++i) write_le32_h(raw + i * 4U, stub[i]);
    assert(aerovm_ram_write(h->m, RAM_BASE, raw, sizeof(raw)));
    aerovm_boot_supervisor(h->m, 0U, RAM_BASE, 0ULL);
    aerovm_set_hart_state(h->m, 0U, 2);
}

static void harness_destroy(sbi_harness_t *h) {
    if (h->ctl) aerovm_control_destroy(h->ctl);
    if (h->m) aerovm_destroy(h->m);
    memset(h, 0, sizeof(*h));
}

/* Execute a single SBI ECALL on Hart 0 without resetting per-hart SBI state */
static void sbi_call(sbi_harness_t *h, uint64_t eid, uint64_t fid,
                     uint64_t a0, uint64_t a1, uint64_t a2,
                     uint64_t a3, uint64_t a4, uint64_t a5,
                     int64_t *out_err, uint64_t *out_val) {
    aerovm_set_hart_state(h->m, 0U, 2);
    aerovm_set_pc(h->m, 0U, RAM_BASE);
    aerovm_set_reg(h->m, 0U, 17U, eid);
    aerovm_set_reg(h->m, 0U, 16U, fid);
    aerovm_set_reg(h->m, 0U, 10U, a0);
    aerovm_set_reg(h->m, 0U, 11U, a1);
    aerovm_set_reg(h->m, 0U, 12U, a2);
    aerovm_set_reg(h->m, 0U, 13U, a3);
    aerovm_set_reg(h->m, 0U, 14U, a4);
    aerovm_set_reg(h->m, 0U, 15U, a5);

    aerovm_control_result_t res;
    int rc = aerovm_control_run(h->ctl, &res);
    assert(rc == 0);
    assert(!res.unhandled_trap && !res.unhandled_mmio && !res.max_steps_reached);
    if (out_err) *out_err = (int64_t)aerovm_get_reg(h->m, 0U, 5U);
    if (out_val) *out_val = aerovm_get_reg(h->m, 0U, 6U);
}

/* ============================================================================
 * 1. BASE, Binary Encoding, TIME, Legacy v0.1, sPI, RFNC & DBCN Conformance
 * ========================================================================== */
static void test_base_encoding_legacy_dbcn_rfnc(bool use_jit) {
    sbi_harness_t h;
    harness_init(&h, 4U, use_jit, "sifive-u74");

    int64_t err = 0;
    uint64_t val = 0;

    /* BASE FID 0: ratified SBI v3.0 (0x03000000) */
    sbi_call(&h, EID_BASE, 0ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x03000000ULL);

    /* Verify BASE was serviced in Tier-1 Zero-VM-Exit fast-path (only SRST hit slowpath!) */
    uint64_t fp = 0, sp = 0;
    aerovm_sbi_stats(h.m, 0U, &fp, &sp);
    assert(fp == 1ULL && sp == 1ULL);

    /* BASE FID 1 & 2: default & configurable Implementation ID (including ID=0 BBL) */
    sbi_call(&h, EID_BASE, 1ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x4F435256ULL);
    sbi_call(&h, EID_BASE, 2ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x00030000ULL);

    aerovm_set_sbi_identity(h.m, 0ULL, 0x00030001ULL);
    sbi_call(&h, EID_BASE, 1ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0ULL);
    sbi_call(&h, EID_BASE, 2ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x00030001ULL);

    aerovm_set_sbi_identity(h.m, 12ULL, 0x00030000ULL);
    sbi_call(&h, EID_BASE, 1ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 12ULL);

    /* BASE FID 4..6: sifive-u74 CPU profile machine IDs */
    sbi_call(&h, EID_BASE, 4ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x489ULL);
    sbi_call(&h, EID_BASE, 5ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x8000000000000007ULL);
    sbi_call(&h, EID_BASE, 6ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x20191004ULL);

    /* BASE FID 3: probe all 11 ratified extensions + Legacy 0x00..0x08 + negative/unsupported */
    const uint64_t supported_eids[] = {
        0x00ULL, 0x01ULL, 0x02ULL, 0x03ULL, 0x04ULL, 0x05ULL, 0x06ULL, 0x07ULL, 0x08ULL,
        EID_BASE, EID_TIME, EID_SPI, EID_RFNC, EID_HSM, EID_SRST,
        EID_PMU, EID_DBCN, EID_SUSP, EID_STA, EID_FWFT
    };
    for (size_t i = 0U; i < sizeof(supported_eids) / sizeof(supported_eids[0]); ++i) {
        sbi_call(&h, EID_BASE, 3ULL, supported_eids[i], 0, 0, 0, 0, 0, &err, &val);
        assert(err == SBI_OK && val == 1ULL);
    }
    const uint64_t unsupported_eids[] = {
        0x09ULL, 0x43505043ULL /* CPPC */, 0x4E41434CULL /* NACL */, 0x00535345ULL /* SSE */,
        0x80000000ULL /* s32 negative */, ~0ULL, (1ULL << 32) | EID_BASE
    };
    for (size_t i = 0U; i < sizeof(unsupported_eids) / sizeof(unsupported_eids[0]); ++i) {
        sbi_call(&h, EID_BASE, 3ULL, unsupported_eids[i], 0, 0, 0, 0, 0, &err, &val);
        assert(err == SBI_OK && val == 0ULL);
    }

    /* Binary Encoding §3.1: negative / >INT32_MAX EID or FID rejected with NOT_SUPPORTED (-2) */
    sbi_call(&h, ~0ULL, 0ULL, 0, 0x1234ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_NOT_SUPPORTED && val == 0ULL);
    sbi_call(&h, 0x80000000ULL, 0ULL, 0, 0x1234ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_NOT_SUPPORTED && val == 0ULL);
    sbi_call(&h, EID_BASE, ~0ULL, 0, 0x1234ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_NOT_SUPPORTED && val == 0ULL);
    sbi_call(&h, EID_BASE, (1ULL << 32), 0, 0x1234ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_NOT_SUPPORTED && val == 0ULL);

    /* Legacy v0.1 MUST preserve a1 across all calls (0x00, 0x01, 0x02, 0x03, 0x04, 0x05) */
    const uint64_t magic_a1 = 0xDEADBEEFCAFEBABEULL;
    sbi_call(&h, 0x00ULL /* SET_TIMER */, 999ULL, ~0ULL, magic_a1, 0, 0, 0, 0, &err, &val);
    assert(err == 0LL && val == magic_a1);
    sbi_call(&h, 0x01ULL /* PUTCHAR */, 0ULL, 'L', magic_a1, 0, 0, 0, 0, &err, &val);
    assert(err == 0LL && val == magic_a1);
    assert(h.tx_len == 1U && h.tx_buf[0] == 'L');
    sbi_call(&h, 0x02ULL /* GETCHAR empty */, 0ULL, 0, magic_a1, 0, 0, 0, 0, &err, &val);
    assert(err == -1LL && val == magic_a1);
    assert(aerovm_control_inject_input(h.ctl, "Q", 1U) == 1U);
    sbi_call(&h, 0x02ULL /* GETCHAR 'Q' */, 0ULL, 0, magic_a1, 0, 0, 0, 0, &err, &val);
    assert(err == (int64_t)'Q' && val == magic_a1);
    sbi_call(&h, 0x03ULL /* CLEAR_IPI */, 0ULL, 0, magic_a1, 0, 0, 0, 0, &err, &val);
    assert(err == 0LL && val == magic_a1);

    uint8_t ipi_mask_le[8];
    write_le64_h(ipi_mask_le, 0x2ULL); /* hart 1 */
    assert(aerovm_ram_write(h.m, RAM_BASE + 0x1000ULL, ipi_mask_le, 8U));
    sbi_call(&h, 0x04ULL /* SEND_IPI */, 0ULL, RAM_BASE + 0x1000ULL, magic_a1, 0, 0, 0, 0, &err, &val);
    assert(err == 0LL && val == magic_a1);
    assert((aerovm_read_csr_debug(h.m, 1U, 0x344U /* mip */) & (1ULL << 1)) != 0ULL);

    /* TIME (0x54494D45, FID 0): arm stimecmp = 0 -> immediate STIP pending in mip (bit 5), then clear */
    sbi_call(&h, EID_TIME, 0ULL, 0ULL, magic_a1, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0ULL);
    assert((aerovm_read_csr_debug(h.m, 0U, 0x344U) & (1ULL << 5)) != 0ULL);
    sbi_call(&h, EID_TIME, 0ULL, ~0ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0ULL);
    assert((aerovm_read_csr_debug(h.m, 0U, 0x344U) & (1ULL << 5)) == 0ULL);

    /* sPI & RFNC strict hart_mask / hart_mask_base conformance (4-hart machine: harts 0..3) */
    sbi_call(&h, EID_SPI, 0ULL, 0x10ULL /* bit 4 invalid! */, 0ULL /* base 0 */, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    sbi_call(&h, EID_SPI, 0ULL, 0x04ULL /* base 2 + bit 2 = hart 4 invalid! */, 2ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    /* binary-encoding.adoc §3.3: hart_mask == 0 ignores hart_mask_base even when >= num_harts */
    sbi_call(&h, EID_SPI, 0ULL, 0ULL, 999ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    /* Broadcast hart_mask_base == ~0ULL */
    sbi_call(&h, EID_SPI, 0ULL, 0ULL, ~0ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    assert((aerovm_read_csr_debug(h.m, 3U, 0x344U) & (1ULL << 1)) != 0ULL);

    /* RFNC (0x52464E43): FID 0..2 valid, wraparound overflow -> INVALID_ADDRESS, >16b ASID -> INVALID_PARAM,
     * FID 3..6 (HFENCE.*) -> NOT_SUPPORTED when H extension is absent */
    sbi_call(&h, EID_RFNC, 0ULL, 0xFULL, 0ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    sbi_call(&h, EID_RFNC, 1ULL, 0xFULL, 0ULL, 0x80000000ULL, 4096ULL, 0, 0, &err, &val);
    assert(err == SBI_OK);
    sbi_call(&h, EID_RFNC, 1ULL, 0xFULL, 0ULL, ~0xFFULL, 0x200ULL /* overflow */, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_ADDRESS);
    sbi_call(&h, EID_RFNC, 2ULL, 0xFULL, 0ULL, 0x80000000ULL, 4096ULL, 0x10000ULL /* >16b ASID */, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    for (uint64_t hfid = 3ULL; hfid <= 6ULL; ++hfid) {
        sbi_call(&h, EID_RFNC, hfid, 0x1ULL, 0ULL, 0, 0, 0, 0, &err, &val);
        assert(err == SBI_ERR_NOT_SUPPORTED);
    }

    /* DBCN (0x4442434E, FID 0..2) across DDR RAM, writable SRAM (0x0C000000), and RO BootROM (0x00010000) */
    h.tx_len = 0U;
    assert(aerovm_ram_write(h.m, RAM_BASE + 0x2000ULL, "RAM-", 4U));
    assert(aerovm_ram_write(h.m, 0x0C000100ULL, "SRAM-", 5U));
    assert(aerovm_ram_write(h.m, 0x00010040ULL, "ROM", 3U));

    sbi_call(&h, EID_DBCN, 0ULL, 4ULL, RAM_BASE + 0x2000ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 4ULL);
    sbi_call(&h, EID_DBCN, 0ULL, 5ULL, 0x0C000100ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 5ULL);
    sbi_call(&h, EID_DBCN, 0ULL, 3ULL, 0x00010040ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 3ULL);
    sbi_call(&h, EID_DBCN, 2ULL /* write_byte */, '!', 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0ULL);
    assert(strcmp(h.tx_buf, "RAM-SRAM-ROM!") == 0);

    /* DBCN RV64 base_addr_hi != 0 and unmapped PA MUST return SBI_ERR_INVALID_ADDRESS (-5) */
    sbi_call(&h, EID_DBCN, 0ULL, 4ULL, RAM_BASE + 0x2000ULL, 1ULL /* bad hi! */, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_ADDRESS);
    sbi_call(&h, EID_DBCN, 0ULL, 4ULL, 0x70000000ULL /* unmapped */, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_ADDRESS);

    /* DBCN FID 1 (console_read): succeeds into SRAM, rejects read-only BootROM */
    assert(aerovm_control_inject_input(h.ctl, "HELLO", 5U) == 5U);
    sbi_call(&h, EID_DBCN, 1ULL, 8ULL, 0x00010080ULL /* RO BootROM! */, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_ADDRESS);
    sbi_call(&h, EID_DBCN, 1ULL, 8ULL, 0x0C000200ULL /* RW SRAM */, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 5ULL);
    char rbuf[6] = {0};
    assert(aerovm_ram_read(h.m, 0x0C000200ULL, rbuf, 5U));
    assert(memcmp(rbuf, "HELLO", 5U) == 0);

    harness_destroy(&h);
}

/* ============================================================================
 * 2. PMU v3.0 (FID 0..8 incl. Snapshot Shmem & event_get_info) & STA v3.0
 * ========================================================================== */
static void test_pmu_v3_and_sta(bool use_jit) {
    sbi_harness_t h;
    harness_init(&h, 2U, use_jit, NULL);

    int64_t err = 0;
    uint64_t val = 0;

    /* PMU FID 0 & 1: 11 counters (3 HW: cycle/time/instret + 8 FW) */
    sbi_call(&h, EID_PMU, 0ULL, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 11ULL);
    sbi_call(&h, EID_PMU, 1ULL, 0ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && (val & 0xFFFULL) == 0xC00ULL && ((val >> 63) & 1ULL) == 0ULL);
    sbi_call(&h, EID_PMU, 1ULL, 2ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && (val & 0xFFFULL) == 0xC02ULL);
    sbi_call(&h, EID_PMU, 1ULL, 3ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && ((val >> 63) & 1ULL) == 1ULL);
    sbi_call(&h, EID_PMU, 1ULL, 11ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);

    /* PMU FID 8 (SBI v3.0 sbi_pmu_event_get_info): 16-byte aligned batch query */
    const uint64_t ev_tbl_pa = RAM_BASE + 0x4000ULL;
    uint8_t ev_tbl[4 * 16];
    memset(ev_tbl, 0xAA, sizeof(ev_tbl));
    /* Entry 0: HW_CPU_CYCLES (0x00001) -> supported (1) */
    write_le32_h(ev_tbl + 0U,  0x00001U); write_le64_h(ev_tbl + 8U,  0ULL);
    /* Entry 1: HW_INSTRUCTIONS (0x00002) -> supported (1) */
    write_le32_h(ev_tbl + 16U, 0x00002U); write_le64_h(ev_tbl + 24U, 0ULL);
    /* Entry 2: HW_BRANCH_MISSES (0x00006) -> unsupported (0) */
    write_le32_h(ev_tbl + 32U, 0x00006U); write_le64_h(ev_tbl + 40U, 0ULL);
    /* Entry 3: FW_SET_TIMER (0xF0005) -> supported (1) */
    write_le32_h(ev_tbl + 48U, 0xF0005U); write_le64_h(ev_tbl + 56U, 0ULL);
    assert(aerovm_ram_write(h.m, ev_tbl_pa, ev_tbl, sizeof(ev_tbl)));

    /* Unaligned shmem_lo -> INVALID_PARAM */
    sbi_call(&h, EID_PMU, 8ULL, ev_tbl_pa + 8ULL, 0ULL, 4ULL, 0ULL, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    /* Valid batch query */
    sbi_call(&h, EID_PMU, 8ULL, ev_tbl_pa, 0ULL, 4ULL, 0ULL, 0, 0, &err, &val);
    assert(err == SBI_OK);
    assert(aerovm_ram_read(h.m, ev_tbl_pa, ev_tbl, sizeof(ev_tbl)));
    assert(read_le32_h(ev_tbl + 4U)  == 1U);
    assert(read_le32_h(ev_tbl + 20U) == 1U);
    assert(read_le32_h(ev_tbl + 36U) == 0U);
    assert(read_le32_h(ev_tbl + 52U) == 1U);

    /* Reserved bits [31:20] in event_idx -> INVALID_PARAM */
    write_le32_h(ev_tbl + 0U, (1U << 20) | 0x00001U);
    assert(aerovm_ram_write(h.m, ev_tbl_pa, ev_tbl, 16U));
    sbi_call(&h, EID_PMU, 8ULL, ev_tbl_pa, 0ULL, 1ULL, 0ULL, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);

    /* Configure HW_INSTRUCTIONS (counter 2) & FW_SET_TIMER (counter 3) */
    sbi_call(&h, EID_PMU, 2ULL /* cfg_match */, 0ULL, 0x7FFULL, 0x6ULL /* CLEAR|AUTO_START */, 0x00002ULL, 0ULL, 0, &err, &val);
    assert(err == SBI_OK && val == 2ULL);
    sbi_call(&h, EID_PMU, 2ULL /* cfg_match */, 0ULL, 0x7FFULL, 0x6ULL /* CLEAR|AUTO_START */, 0xF0005ULL, 0ULL, 0, &err, &val);
    assert(err == SBI_OK && val == 3ULL);

    /* Starting an already started counter returns SBI_ERR_ALREADY_STARTED (-7) */
    sbi_call(&h, EID_PMU, 3ULL /* start */, 3ULL, 1ULL, 0ULL, 0ULL, 0, 0, &err, &val);
    assert(err == SBI_ERR_ALREADY_STARTED);

    /* Trigger two SBI TIME set_timer calls -> FW counter 3 increments by 2, HW instret > 0 */
    sbi_call(&h, EID_TIME, 0ULL, ~0ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    sbi_call(&h, EID_TIME, 0ULL, ~0ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);

    sbi_call(&h, EID_PMU, 5ULL /* fw_read */, 3ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 2ULL);
    sbi_call(&h, EID_PMU, 6ULL /* fw_read_hi == 0 on RV64 */, 3ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0ULL);

    /* STOP with TAKE_SNAPSHOT before snapshot shmem is configured -> SBI_ERR_NO_SHMEM (-9) */
    sbi_call(&h, EID_PMU, 4ULL /* stop */, 2ULL, 0x3ULL /* ctrs 2 & 3 */, 0x2ULL /* TAKE_SNAPSHOT */, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_NO_SHMEM);

    /* FID 7: register 4 KiB-aligned PMU snapshot shared memory at RAM_BASE + 0x5000 */
    const uint64_t snap_pa = RAM_BASE + 0x5000ULL;
    sbi_call(&h, EID_PMU, 7ULL, snap_pa + 64ULL /* unaligned */, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    sbi_call(&h, EID_PMU, 7ULL, snap_pa, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);

    /* Stop counters 2 & 3 with TAKE_SNAPSHOT */
    sbi_call(&h, EID_PMU, 4ULL, 2ULL, 0x3ULL, 0x2ULL /* TAKE_SNAPSHOT */, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    uint8_t snap_hdr[24];
    assert(aerovm_ram_read(h.m, snap_pa, snap_hdr, sizeof(snap_hdr)));
    uint64_t snap_instret = read_le64_h(snap_hdr + 8U);
    uint64_t snap_fw_timer = read_le64_h(snap_hdr + 16U);
    assert(snap_instret >= 4ULL && snap_fw_timer == 2ULL);

    /* Stopping again without RESET -> SBI_ERR_ALREADY_STOPPED (-8) */
    sbi_call(&h, EID_PMU, 4ULL, 3ULL, 0x1ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_ALREADY_STOPPED);

    /* Update snapshot relative slot 1 (counter 3) to 100 and start with INIT_SNAPSHOT */
    write_le64_h(snap_hdr + 16U, 100ULL);
    assert(aerovm_ram_write(h.m, snap_pa, snap_hdr, sizeof(snap_hdr)));
    sbi_call(&h, EID_PMU, 3ULL /* start */, 2ULL, 0x3ULL, 0x2ULL /* INIT_SNAPSHOT */, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    sbi_call(&h, EID_TIME, 0ULL, ~0ULL, 0, 0, 0, 0, 0, &err, &val);
    sbi_call(&h, EID_PMU, 5ULL /* fw_read */, 3ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 101ULL);

    /* STA (0x00535441, FID 0): 64-byte aligned struct sbi_sta_struct */
    const uint64_t sta_pa = RAM_BASE + 0x6000ULL;
    uint8_t dirty64[64];
    memset(dirty64, 0xFF, sizeof(dirty64));
    assert(aerovm_ram_write(h.m, sta_pa, dirty64, sizeof(dirty64)));

    sbi_call(&h, EID_STA, 0ULL, sta_pa + 32ULL /* not 64B aligned */, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    sbi_call(&h, EID_STA, 0ULL, sta_pa, 0ULL, 1ULL /* non-zero flags */, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    sbi_call(&h, EID_STA, 0ULL, sta_pa, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    assert(aerovm_ram_read(h.m, sta_pa, dirty64, sizeof(dirty64)));
    uint32_t sta_seq = read_le32_h(dirty64 + 0U);
    assert(sta_seq >= 2U && (sta_seq & 1U) == 0U); /* valid even sequence */
    assert(read_le32_h(dirty64 + 4U) == 0U && read_le64_h(dirty64 + 8U) == 0ULL && dirty64[16] == 0U);
    sbi_call(&h, EID_STA, 0ULL, ~0ULL, ~0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);

    harness_destroy(&h);
}

/* ============================================================================
 * 3. FWFT v3.0 Conformance & Live Sv39 PTE_AD_HW_UPDATING (Svadu) Page-Table Test
 * ========================================================================== */
static void test_fwft_v3_and_svadu_mmu(bool use_jit) {
    sbi_harness_t h;
    harness_init(&h, 1U, use_jit, NULL);

    int64_t err = 0;
    uint64_t val = 0;

    /* Default FWFT values: MISALIGNED_EXC_DELEG (0) == 1, PTE_AD_HW_UPDATING (4) == 0 */
    sbi_call(&h, EID_FWFT, 1ULL /* GET */, 0ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 1ULL);
    sbi_call(&h, EID_FWFT, 1ULL /* GET */, 4ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0ULL);

    /* Unsupported standard features (1,2,3,5) -> NOT_SUPPORTED (-2); reserved (>=6) -> DENIED (-4) */
    const uint64_t unsup_feats[] = { 1ULL, 2ULL, 3ULL, 5ULL };
    for (size_t i = 0U; i < 4U; ++i) {
        sbi_call(&h, EID_FWFT, 1ULL, unsup_feats[i], 0, 0, 0, 0, 0, &err, &val);
        assert(err == SBI_ERR_NOT_SUPPORTED);
        sbi_call(&h, EID_FWFT, 0ULL, unsup_feats[i], 1ULL, 0ULL, 0, 0, 0, &err, &val);
        assert(err == SBI_ERR_NOT_SUPPORTED);
    }
    sbi_call(&h, EID_FWFT, 1ULL, 6ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_DENIED);
    sbi_call(&h, EID_FWFT, 0ULL, 0x80000000ULL, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_DENIED);
    sbi_call(&h, EID_FWFT, 0ULL, (1ULL << 33) /* >UINT32_MAX */, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);

    /* Toggle MISALIGNED_EXC_DELEG -> 0 and lock it */
    sbi_call(&h, EID_FWFT, 0ULL /* SET */, 0ULL, 0ULL, 1ULL /* LOCK */, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    assert((aerovm_read_csr_debug(h.m, 0U, 0x302U /* medeleg */) & ((1ULL << 4) | (1ULL << 6))) == 0ULL);
    /* Subsequent SET returns SBI_ERR_DENIED_LOCKED (-14) */
    sbi_call(&h, EID_FWFT, 0ULL /* SET */, 0ULL, 1ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_DENIED_LOCKED);

    /*
     * Build a real 1-level Sv39 gigapage + 3-level 4 KiB leaf page table in RAM:
     *   Root PT at 0x80010000:
     *     VPN[2] = 2 (VA 0x80000000..0xBFFFFFFF): 1 GiB identity leaf (V|R|W|X|A|D = 0xCF)
     *     VPN[2] = 0 (VA 0x00000000..0x3FFFFFFF): pointer to L1 PT at 0x80011000
     *   L1 PT at 0x80011000:
     *     VPN[1] = 0: pointer to L0 PT at 0x80012000
     *   L0 PT at 0x80012000:
     *     VPN[0] = 0x10 (VA 0x00010000 -> PA 0x80020000): 4 KiB RW leaf with A=0, D=0! (V|R|W = 0x07)
     */
    const uint64_t pt_root = RAM_BASE + 0x10000ULL;
    const uint64_t pt_l1   = RAM_BASE + 0x11000ULL;
    const uint64_t pt_l0   = RAM_BASE + 0x12000ULL;
    const uint64_t data_pa = RAM_BASE + 0x20000ULL;
    const uint64_t test_va = 0x00010000ULL;
    const uint64_t code_pa = RAM_BASE + 0x14000ULL;
    const uint64_t trap_pa = RAM_BASE + 0x15000ULL;

    uint8_t zero_pg[4096];
    memset(zero_pg, 0, sizeof(zero_pg));
    assert(aerovm_ram_write(h.m, pt_root, zero_pg, 4096U));
    assert(aerovm_ram_write(h.m, pt_l1,   zero_pg, 4096U));
    assert(aerovm_ram_write(h.m, pt_l0,   zero_pg, 4096U));
    assert(aerovm_ram_write(h.m, data_pa, zero_pg, 4096U));

    uint8_t pte8[8];
    /* Root[2]: PPN = 0x80000000 >> 12 = 0x80000, flags = V|R|W|X|A|D (0xCF) */
    write_le64_h(pte8, (0x80000ULL << 10) | 0xCFULL);
    assert(aerovm_ram_write(h.m, pt_root + 2U * 8U, pte8, 8U));
    /* Root[0] -> pt_l1 */
    write_le64_h(pte8, ((pt_l1 >> 12) << 10) | 0x01ULL);
    assert(aerovm_ram_write(h.m, pt_root + 0U * 8U, pte8, 8U));
    /* L1[0] -> pt_l0 */
    write_le64_h(pte8, ((pt_l0 >> 12) << 10) | 0x01ULL);
    assert(aerovm_ram_write(h.m, pt_l1 + 0U * 8U, pte8, 8U));
    /* L0[0x10] -> data_pa with V|R|W ONLY (A=0, D=0 -> 0x07)! */
    const uint64_t leaf_pte_addr = pt_l0 + 0x10U * 8U;
    write_le64_h(pte8, ((data_pa >> 12) << 10) | 0x07ULL);
    assert(aerovm_ram_write(h.m, leaf_pte_addr, pte8, 8U));

    /* Trap handler at trap_pa: records scause in s2 (x18), advances sepc by 4, and executes sret */
    uint32_t trap_code[] = {
        rv_csrrs(18, 0x142U /* scause */, 0),
        rv_csrrs(19, 0x141U /* sepc */, 0),
        rv_addi(19, 19, 4),
        rv_csrrw(0, 0x141U /* sepc */, 19),
        rv_sret()
    };
    uint8_t trap_raw[sizeof(trap_code)];
    for (size_t i = 0U; i < sizeof(trap_code) / 4U; ++i) write_le32_h(trap_raw + i * 4U, trap_code[i]);
    assert(aerovm_ram_write(h.m, trap_pa, trap_raw, sizeof(trap_raw)));

    /* Guest test sequence at code_pa:
     *   csrw stvec, s0 (x8 = trap_pa)
     *   csrw satp,  s1 (x9 = (8ULL << 60) | (pt_root >> 12))
     *   sfence.vma
     *   sd   s3, 0(s4) (x19 = 0x55AA112233447788, x20 = test_va)
     *   csrw satp, x0
     *   sfence.vma
     *   SRST shutdown */
    uint32_t mmu_prog[] = {
        rv_csrrw(0, 0x105U /* stvec */, 8),
        rv_csrrw(0, 0x180U /* satp */,  9),
        rv_sfence_vma(),
        rv_sd(21, 20, 0),
        rv_csrrw(0, 0x180U /* satp */,  0),
        rv_sfence_vma(),
        rv_lui(17, 0x53525U),
        rv_addi(17, 17, 0x354),
        rv_addi(16, 0, 0),
        rv_addi(10, 0, 0),
        rv_addi(11, 0, 0),
        rv_ecall()
    };
    uint8_t mmu_raw[sizeof(mmu_prog)];
    for (size_t i = 0U; i < sizeof(mmu_prog) / 4U; ++i) write_le32_h(mmu_raw + i * 4U, mmu_prog[i]);
    assert(aerovm_ram_write(h.m, code_pa, mmu_raw, sizeof(mmu_raw)));

    const uint64_t satp_sv39 = (8ULL << 60) | (pt_root >> 12);
    const uint64_t store_magic = 0x55AA112233447788ULL;

    /* Run 1: PTE_AD_HW_UPDATING == 0 (Svade): store MUST trap with Store Page Fault (scause == 15) */
    aerovm_set_hart_state(h.m, 0U, 2);
    aerovm_set_pc(h.m, 0U, code_pa);
    aerovm_set_reg(h.m, 0U, 8U,  trap_pa);
    aerovm_set_reg(h.m, 0U, 9U,  satp_sv39);
    aerovm_set_reg(h.m, 0U, 18U, 0xDEADULL);
    aerovm_set_reg(h.m, 0U, 20U, test_va);
    aerovm_set_reg(h.m, 0U, 21U, store_magic);
    aerovm_control_result_t res;
    assert(aerovm_control_run(h.ctl, &res) == 0);
    assert(aerovm_get_reg(h.m, 0U, 18U) == 15ULL); /* Store/AMO Page Fault! */
    assert(aerovm_ram_read(h.m, leaf_pte_addr, pte8, 8U));
    assert((read_le64_h(pte8) & 0xC0ULL) == 0ULL);  /* PTE A & D untouched */

    /* Enable PTE_AD_HW_UPDATING == 1 (Svadu) via FWFT.set with LOCK */
    sbi_call(&h, EID_FWFT, 0ULL /* SET */, 4ULL /* PTE_AD_HW_UPDATING */, 1ULL, 1ULL /* LOCK */, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    sbi_call(&h, EID_FWFT, 1ULL /* GET */, 4ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 1ULL);

    /* Run 2: PTE_AD_HW_UPDATING == 1 (Svadu): store succeeds with ZERO fault and hardware sets PTE.A|PTE.D! */
    aerovm_set_hart_state(h.m, 0U, 2);
    aerovm_set_pc(h.m, 0U, code_pa);
    aerovm_set_reg(h.m, 0U, 8U,  trap_pa);
    aerovm_set_reg(h.m, 0U, 9U,  satp_sv39);
    aerovm_set_reg(h.m, 0U, 18U, 0xBEEFULL);
    aerovm_set_reg(h.m, 0U, 20U, test_va);
    aerovm_set_reg(h.m, 0U, 21U, store_magic);
    assert(aerovm_control_run(h.ctl, &res) == 0);
    assert(aerovm_get_reg(h.m, 0U, 18U) == 0xBEEFULL); /* No trap taken! */

    assert(aerovm_ram_read(h.m, leaf_pte_addr, pte8, 8U));
    assert((read_le64_h(pte8) & 0xC0ULL) == 0xC0ULL);   /* Hardware updated PTE.A (bit 6) & PTE.D (bit 7)! */
    uint8_t data8[8];
    assert(aerovm_ram_read(h.m, data_pa, data8, 8U));
    assert(read_le64_h(data8) == store_magic);

    harness_destroy(&h);
}

/* ============================================================================
 * 4. HSM (FID 0..3) & SUSP (FID 0) Multi-Hart SMP + Non-Retentive FWFT Retention
 * ========================================================================== */
static void test_hsm_smp_and_susp(bool use_jit) {
    sbi_harness_t h;
    harness_init(&h, 2U, use_jit, NULL);

    int64_t err = 0;
    uint64_t val = 0;

    /* Initially Hart 0 is STARTED (0), Hart 1 is STOPPED (1) */
    sbi_call(&h, EID_HSM, 2ULL /* get_status */, 0ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0ULL);
    sbi_call(&h, EID_HSM, 2ULL /* get_status */, 1ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 1ULL);
    sbi_call(&h, EID_HSM, 2ULL /* get_status */, 2ULL /* out of range */, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);

    /* Starting already started Hart 0 -> SBI_ERR_ALREADY_AVAILABLE (-6) */
    sbi_call(&h, EID_HSM, 0ULL /* hart_start */, 0ULL, RAM_BASE, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_ALREADY_AVAIL);
    /* Misaligned or unmapped start_addr -> SBI_ERR_INVALID_ADDRESS (-5) */
    sbi_call(&h, EID_HSM, 0ULL, 1ULL, RAM_BASE + 1ULL /* odd PC! */, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_ADDRESS);
    sbi_call(&h, EID_HSM, 0ULL, 1ULL, 0x70000000ULL /* unmapped */, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_ADDRESS);

    /* Lock FWFT PTE_AD_HW_UPDATING = 1 on Hart 0 before testing non-retentive suspend */
    sbi_call(&h, EID_FWFT, 0ULL /* SET */, 4ULL, 1ULL, 1ULL /* LOCK */, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);

    /* Place Hart 1 entry stub at RAM_BASE + 0x8000:
     *   stores a0 (hartid=1) to [a1 + 0] and a1 (opaque) to [a1 + 8], then calls HSM hart_stop (FID 1) */
    const uint64_t h1_entry = RAM_BASE + 0x8000ULL;
    const uint64_t h1_mbox  = RAM_BASE + 0x9000ULL;
    uint32_t h1_prog[] = {
        rv_sd(10, 11, 0),
        rv_sd(11, 11, 8),
        rv_lui(17, 0x00485U),
        rv_addi(17, 17, 0x34D), /* EID_HSM = 0x0048534D */
        rv_addi(16, 0, 1),      /* FID 1 = sbi_hart_stop */
        rv_ecall()
    };
    uint8_t h1_raw[sizeof(h1_prog)];
    for (size_t i = 0U; i < sizeof(h1_prog) / 4U; ++i) write_le32_h(h1_raw + i * 4U, h1_prog[i]);
    assert(aerovm_ram_write(h.m, h1_entry, h1_raw, sizeof(h1_raw)));

    /* Place resume stub at RAM_BASE + 0xA000:
     *   saves a0 -> x5, a1 -> x6, and executes SRST shutdown */
    const uint64_t resume_pa = RAM_BASE + 0xA000ULL;
    uint32_t res_prog[] = {
        rv_addi(5, 10, 0),
        rv_addi(6, 11, 0),
        rv_lui(17, 0x53525U),
        rv_addi(17, 17, 0x354),
        rv_addi(16, 0, 0),
        rv_addi(10, 0, 0),
        rv_addi(11, 0, 0),
        rv_ecall()
    };
    uint8_t res_raw[sizeof(res_prog)];
    for (size_t i = 0U; i < sizeof(res_prog) / 4U; ++i) write_le32_h(res_raw + i * 4U, res_prog[i]);
    assert(aerovm_ram_write(h.m, resume_pa, res_raw, sizeof(res_raw)));

    /* Mark Hart 1 transiently STARTED without running it to test SUSP denial when >1 hart active */
    aerovm_set_hart_state(h.m, 1U, 2);
    aerovm_set_pc(h.m, 1U, h1_entry);
    /* Wait: test SUSP denial directly on a 1-ECALL Hart 0 test while Hart 1 loops on NOPs */
    uint32_t spin_prog[] = { rv_nop(), rv_bne(0, 0, 0) /* fallthrough nop */, rv_addi(0, 0, 0), rv_bne(10, 0, -4) };
    uint8_t spin_raw[sizeof(spin_prog)];
    for (size_t i = 0U; i < sizeof(spin_prog) / 4U; ++i) write_le32_h(spin_raw + i * 4U, spin_prog[i]);
    assert(aerovm_ram_write(h.m, RAM_BASE + 0xB000ULL, spin_raw, sizeof(spin_raw)));
    aerovm_set_pc(h.m, 1U, RAM_BASE + 0xB000ULL);
    aerovm_set_reg(h.m, 1U, 10U, 1ULL);
    sbi_call(&h, EID_SUSP, 0ULL, 0ULL /* SUSPEND_TO_RAM */, resume_pa, 0x777ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_DENIED); /* Denied because Hart 1 is STARTED! */
    aerovm_set_hart_state(h.m, 1U, 1); /* Stop Hart 1 */

    /* Now start Hart 1 via HSM.hart_start(1, h1_entry, h1_mbox) and let it run to hart_stop! */
    uint32_t h0_wait[] = {
        /* 0: call HSM.hart_start(1, h1_entry, h1_mbox) */
        rv_ecall(),
        /* Poll HSM.hart_get_status(1) until a1 == 1 (STOPPED) */
        rv_lui(17, 0x00485U),
        rv_addi(17, 17, 0x34D),
        rv_addi(16, 0, 2),
        rv_addi(10, 0, 1),
        rv_ecall(),
        rv_addi(7, 0, 1),
        rv_bne(11, 7, -16),
        /* SRST shutdown */
        rv_lui(17, 0x53525U),
        rv_addi(17, 17, 0x354),
        rv_addi(16, 0, 0),
        rv_addi(10, 0, 0),
        rv_addi(11, 0, 0),
        rv_ecall()
    };
    uint8_t h0_raw[sizeof(h0_wait)];
    for (size_t i = 0U; i < sizeof(h0_wait) / 4U; ++i) write_le32_h(h0_raw + i * 4U, h0_wait[i]);
    assert(aerovm_ram_write(h.m, RAM_BASE + 0xC000ULL, h0_raw, sizeof(h0_raw)));

    aerovm_set_hart_state(h.m, 0U, 2);
    aerovm_set_pc(h.m, 0U, RAM_BASE + 0xC000ULL);
    aerovm_set_reg(h.m, 0U, 17U, EID_HSM);
    aerovm_set_reg(h.m, 0U, 16U, 0ULL);
    aerovm_set_reg(h.m, 0U, 10U, 1ULL);
    aerovm_set_reg(h.m, 0U, 11U, h1_entry);
    aerovm_set_reg(h.m, 0U, 12U, h1_mbox);
    aerovm_control_result_t res;
    assert(aerovm_control_run(h.ctl, &res) == 0);

    uint8_t mbox_out[16];
    assert(aerovm_ram_read(h.m, h1_mbox, mbox_out, 16U));
    assert(read_le64_h(mbox_out + 0U) == 1ULL);
    assert(read_le64_h(mbox_out + 8U) == h1_mbox);
    assert(aerovm_get_hart_state(h.m, 1U) == 1);

    /* HSM FID 3: retentive suspend (0x00000000) & invalid suspend_type (0x1234 -> INVALID_PARAM) */
    sbi_call(&h, EID_HSM, 3ULL, 0ULL, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    sbi_call(&h, EID_HSM, 3ULL, 0x1234ULL, resume_pa, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);

    /* HSM FID 3: non-retentive suspend (0x80000000 zero-extended AND RV64 LP64/LUI sign-extended 0xFFFFFFFF80000000) */
    sbi_call(&h, EID_HSM, 3ULL, 0x80000000ULL, resume_pa, 0xABCD1234ULL, 0, 0, 0, &err, &val);
    assert(err == 0LL && val == 0xABCD1234ULL);
    sbi_call(&h, EID_HSM, 3ULL, 0xFFFFFFFF80000000ULL, resume_pa, 0xCAFE5678ULL, 0, 0, 0, &err, &val);
    assert(err == 0LL && val == 0xCAFE5678ULL);

    /* SRST (0x53525354, FID 0): error conformance + COLD_REBOOT (1) & WARM_REBOOT (2) + vendor reset_reason */
    sbi_call(&h, EID_SRST, 1ULL /* bad FID */, 0ULL, 0ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_NOT_SUPPORTED);
    sbi_call(&h, EID_SRST, 0ULL, 3ULL /* reserved reset_type */, 0ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    sbi_call(&h, EID_SRST, 0ULL, 1ULL, 2ULL /* reserved reset_reason */, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    sbi_call(&h, EID_SRST, 0ULL, (1ULL << 32) | 1ULL /* invalid upper 32b */, 0ULL, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    {
        /* Direct ECALL at RAM_BASE triggers COLD_REBOOT (exit_value=1, reboot=true) and WARM_REBOOT (exit_value=2) */
        aerovm_control_result_t srst_res;
        aerovm_set_hart_state(h.m, 0U, 2);
        aerovm_set_pc(h.m, 0U, RAM_BASE);
        aerovm_set_reg(h.m, 0U, 17U, EID_SRST);
        aerovm_set_reg(h.m, 0U, 16U, 0ULL);
        aerovm_set_reg(h.m, 0U, 10U, 1ULL /* COLD_REBOOT */);
        aerovm_set_reg(h.m, 0U, 11U, 0xFFFFFFFFF0000001ULL /* LP64 sign-extended vendor reason */);
        assert(aerovm_control_run(h.ctl, &srst_res) == 0);
        assert(srst_res.reboot && srst_res.exit_value == 1ULL);

        aerovm_set_hart_state(h.m, 0U, 2);
        aerovm_set_pc(h.m, 0U, RAM_BASE);
        aerovm_set_reg(h.m, 0U, 17U, EID_SRST);
        aerovm_set_reg(h.m, 0U, 16U, 0ULL);
        aerovm_set_reg(h.m, 0U, 10U, 2ULL /* WARM_REBOOT */);
        aerovm_set_reg(h.m, 0U, 11U, 1ULL /* SYS_FAILURE */);
        assert(aerovm_control_run(h.ctl, &srst_res) == 0);
        assert(srst_res.reboot && srst_res.exit_value == 2ULL);
    }

    /* Verify FWFT PTE_AD_HW_UPDATING == 1 AND its LOCK survived non-retentive suspend! */
    sbi_call(&h, EID_FWFT, 1ULL /* GET */, 4ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 1ULL);
    sbi_call(&h, EID_FWFT, 0ULL /* SET */, 4ULL, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_DENIED_LOCKED);

    /* SUSP (0x53555350, FID 0): SUSPEND_TO_RAM succeeds now that Hart 1 is STOPPED */
    sbi_call(&h, EID_SUSP, 0ULL, 1ULL /* bad sleep_type */, resume_pa, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_INVALID_PARAM);
    sbi_call(&h, EID_SUSP, 0ULL, 0ULL /* SUSPEND_TO_RAM */, resume_pa, 0x5555AAAAULL, 0, 0, 0, &err, &val);
    assert(err == 0LL && val == 0x5555AAAAULL);

    harness_destroy(&h);
}

/* ============================================================================
 * 5. "sbi_v3" Snapshot Codec & Dynamic Plugin Custom SBI Extension (0x0A000042)
 * ========================================================================== */
static void test_snapshot_and_custom_plugin_sbi(const char *plugin_path, bool use_jit) {
    sbi_harness_t h1;
    harness_init(&h1, 1U, use_jit, NULL);

    int64_t err = 0;
    uint64_t val = 0;

    aerovm_set_sbi_identity(h1.m, 0x99ULL, 0x00030005ULL);
    sbi_call(&h1, EID_FWFT, 0ULL /* SET */, 4ULL, 1ULL, 1ULL /* LOCK */, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);
    sbi_call(&h1, EID_PMU, 2ULL /* cfg_match */, 0ULL, 0x7FFULL, 0x6ULL, 0xF0005ULL, 0ULL, 0, &err, &val);
    assert(err == SBI_OK && val == 3ULL);
    sbi_call(&h1, EID_TIME, 0ULL, ~0ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK);

    size_t snap_len = 0U;
    uint8_t *snap_bytes = aerovm_snapshot_export(h1.m, &snap_len);
    assert(snap_bytes != NULL && snap_len > 0U);
    harness_destroy(&h1);

    /* Import into a brand-new machine and verify all SBI v3.0 state survived intact */
    sbi_harness_t h2;
    harness_init(&h2, 1U, use_jit, NULL);
    assert(aerovm_snapshot_import(h2.m, snap_bytes, snap_len));
    free(snap_bytes);

    sbi_call(&h2, EID_BASE, 1ULL /* impl_id */, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x99ULL);
    sbi_call(&h2, EID_BASE, 2ULL /* impl_ver */, 0, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 0x00030005ULL);
    sbi_call(&h2, EID_FWFT, 1ULL /* GET */, 4ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 1ULL);
    sbi_call(&h2, EID_FWFT, 0ULL /* SET locked! */, 4ULL, 0ULL, 0ULL, 0, 0, 0, &err, &val);
    assert(err == SBI_ERR_DENIED_LOCKED);
    sbi_call(&h2, EID_TIME, 0ULL, ~0ULL, 0, 0, 0, 0, 0, &err, &val);
    sbi_call(&h2, EID_PMU, 5ULL /* fw_read */, 3ULL, 0, 0, 0, 0, 0, &err, &val);
    assert(err == SBI_OK && val == 2ULL);

    /* Dynamic .so plugin custom SBI extension (0x0A000042, "ext-sbi-fw-calc") */
    if (plugin_path != NULL) {
        assert(aerovm_plugin_load(plugin_path, NULL));
        /* BASE.probe_ext(0x0A000042) returns custom probe value 0x30042 in Tier-1! */
        sbi_call(&h2, EID_BASE, 3ULL, 0x0A000042ULL, 0, 0, 0, 0, 0, &err, &val);
        assert(err == SBI_OK && val == 0x30042ULL);
        /* Custom FID 0: 7 * 9 + 5 == 68 */
        sbi_call(&h2, 0x0A000042ULL, 0ULL, 7ULL, 9ULL, 5ULL, 0, 0, 0, &err, &val);
        assert(err == SBI_OK && val == 68ULL);
        /* Custom FID 1: (hart << 32) | (0x123 ^ 0x5B1300) */
        sbi_call(&h2, 0x0A000042ULL, 1ULL, 0x123ULL, 0, 0, 0, 0, 0, &err, &val);
        assert(err == SBI_OK && val == (0x123ULL ^ 0x5B1300ULL));
        /* Unknown custom FID 99 -> SBI_ERR_NOT_SUPPORTED (-2) */
        sbi_call(&h2, 0x0A000042ULL, 99ULL, 0, 0, 0, 0, 0, 0, &err, &val);
        assert(err == SBI_ERR_NOT_SUPPORTED);
    }

    harness_destroy(&h2);
}

int main(int argc, char **argv) {
    const char *plugin_path = (argc > 1) ? argv[1] : NULL;
    for (int mode = 0; mode < 2; ++mode) {
        bool use_jit = (mode == 1);
        test_base_encoding_legacy_dbcn_rfnc(use_jit);
        test_pmu_v3_and_sta(use_jit);
        test_fwft_v3_and_svadu_mmu(use_jit);
        test_hsm_smp_and_susp(use_jit);
        test_snapshot_and_custom_plugin_sbi(plugin_path, use_jit);
    }
    printf("SBI_V3_CONFORMANCE_TEST_OK\n");
    return 0;
}

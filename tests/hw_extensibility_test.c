/*
 * Comprehensive Hardware & Peripheral Extensibility Verification Suite:
 *   1. Per-VM O(log N) interval-pruned MMIO bus, LIFO overlays, hot-unplug,
 *      multi-VM isolation, and generic aerovm_host_region_t mapper.
 *   2. Self-describing plugin peripheral aerovm_soc_dma_t: Guest MMIO
 *      MEMSET/MEMCPY/CRC32-IEEE, active-JIT SMC coherence, PLIC IRQ delivery,
 *      dynamic FDT node emission, and AEVMSNP1 v2 snapshot persistence.
 *   3. CPU core profiles, heterogeneous SMP (duo-hetero: C910 + RV64IMAC),
 *      T-Head vendor CSRs, and dynamic per-hart FDT ISA/MMU generation.
 *   4. 4-level Sv48 & 5-level Sv57 virtual memory fetch/load/store under JIT,
 *      plus Sstc S-mode stimecmp timer interrupt control.
 *   5. Multi-slot physical memory (BootROM + TCM SRAM + DDR) on minimal-mcu:
 *      BootROM XIP under JIT, SRAM code execution + SMC store invalidation,
 *      BootROM write-protection STORE_ACCESS_FAULT, and SRAM snapshot restore.
 */
#include "aerovm.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "HW_EXT_TEST FAIL at %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static uint32_t enc_r(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t f7) {
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
static uint32_t enc_i(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, int32_t imm) {
    return (((uint32_t)imm & 0xFFFU) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
static uint32_t enc_s(uint32_t op, uint32_t f3, uint32_t rs1, uint32_t rs2, int32_t imm) {
    uint32_t u = (uint32_t)imm & 0xFFFU;
    return ((u >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((u & 0x1FU) << 7) | op;
}
static uint32_t enc_u(uint32_t op, uint32_t rd, uint32_t imm20) {
    return (imm20 << 12) | (rd << 7) | op;
}

static bool blob_contains_str(const uint8_t *blob, size_t len, const char *needle) {
    size_t nl = strlen(needle);
    if (nl == 0U || len < nl) return false;
    for (size_t i = 0U; i <= len - nl; ++i) {
        if (memcmp(blob + i, needle, nl) == 0) return true;
    }
    return false;
}

typedef struct dummy_mmio_ctx {
    uint64_t tag;
    uint64_t last_write;
} dummy_mmio_ctx_t;

static uint64_t dummy_mmio_read(void *user, uint64_t offset, uint32_t width) {
    dummy_mmio_ctx_t *d = (dummy_mmio_ctx_t *)user;
    (void)width;
    return d->tag ^ offset ^ d->last_write;
}

static void dummy_mmio_write(void *user, uint64_t offset, uint32_t width, uint64_t val) {
    dummy_mmio_ctx_t *d = (dummy_mmio_ctx_t *)user;
    (void)offset;
    (void)width;
    d->last_write = val;
}

static const aerovm_device_ops_t k_dummy_ops = {
    .read = dummy_mmio_read,
    .write = dummy_mmio_write,
};

/* 1. O(log N) MMIO bus, LIFO overlay, hot-unplug, multi-VM isolation & host_region */
static int test_mmio_bus_and_host_region(void) {
    aerovm_machine_t *vm1 = aerovm_create(0x80000000ULL, 4ULL << 20, 1U);
    aerovm_machine_t *vm2 = aerovm_create(0x80000000ULL, 4ULL << 20, 1U);
    CHECK(vm1 != NULL && vm2 != NULL);

    /* Register 28 out-of-order MMIO devices on vm1 to exercise sorted O(log N) + interval pruning */
    dummy_mmio_ctx_t ctxs[28];
    aerovm_device_t devs[28];
    static const uint32_t perm[28] = {
        19, 3, 27, 0, 14, 8, 22, 1, 25, 11, 6, 17, 2, 24,
        9, 20, 5, 13, 26, 4, 16, 7, 21, 10, 18, 12, 23, 15
    };
    for (int k = 0; k < 28; ++k) {
        uint32_t idx = perm[k];
        memset(&ctxs[idx], 0, sizeof(ctxs[idx]));
        ctxs[idx].tag = 0xA50000ULL + idx;
        memset(&devs[idx], 0, sizeof(devs[idx]));
        devs[idx].name = "dummy-dev";
        devs[idx].base = 0x11000000ULL + (uint64_t)idx * 0x2000ULL;
        devs[idx].size = 0x1000ULL;
        devs[idx].ops = &k_dummy_ops;
        devs[idx].ctx = &ctxs[idx];
        CHECK(aerovm_machine_add_device(vm1, &devs[idx]));
    }

    for (uint32_t idx = 0U; idx < 28U; ++idx) {
        uint64_t addr = 0x11000000ULL + (uint64_t)idx * 0x2000ULL + 0x18ULL;
        uint64_t rv = 0ULL;
        CHECK(aerovm_machine_mmio_write(vm1, addr, 4U, 0x100ULL + idx));
        CHECK(aerovm_machine_mmio_read(vm1, addr, 4U, &rv));
        CHECK(rv == ((0xA50000ULL + idx) ^ 0x18ULL ^ (0x100ULL + idx)));
        /* Unmapped gap between devices must return false cleanly */
        CHECK(!aerovm_machine_mmio_read(vm1, addr + 0x1000ULL, 4U, &rv));
    }

    /* LIFO overlay priority + hot-unplug fallback */
    dummy_mmio_ctx_t over_ctx = { .tag = 0xBEEF0000ULL, .last_write = 0ULL };
    aerovm_device_t over_dev;
    memset(&over_dev, 0, sizeof(over_dev));
    over_dev.name = "overlay-subwindow";
    over_dev.base = 0x11000000ULL + 5ULL * 0x2000ULL + 0x200ULL;
    over_dev.size = 0x100ULL;
    over_dev.ops = &k_dummy_ops;
    over_dev.ctx = &over_ctx;
    CHECK(aerovm_machine_add_device(vm1, &over_dev));

    uint64_t v = 0ULL;
    CHECK(aerovm_machine_mmio_read(vm1, over_dev.base + 8ULL, 4U, &v));
    CHECK(v == (0xBEEF0000ULL ^ 8ULL));
    /* Underlying wide region outside overlay sub-window still hits devs[5] */
    CHECK(aerovm_machine_mmio_read(vm1, 0x11000000ULL + 5ULL * 0x2000ULL + 0x18ULL, 4U, &v));
    CHECK(v == ((0xA50005ULL) ^ 0x18ULL ^ 0x105ULL));
    /* Remove overlay -> sub-window falls back to devs[5] */
    CHECK(aerovm_machine_remove_device(vm1, &over_dev));
    CHECK(aerovm_machine_mmio_read(vm1, over_dev.base + 8ULL, 4U, &v));
    CHECK(v == ((0xA50005ULL) ^ 0x208ULL ^ 0x105ULL));

    /* Multi-VM isolation + generic aerovm_host_region_t */
    uint8_t backing1[64], backing2[64];
    memset(backing1, 0x11, sizeof(backing1));
    memset(backing2, 0x22, sizeof(backing2));
    aerovm_host_region_t *hr1 = aerovm_host_region_create(backing1, 0x10050000ULL, sizeof(backing1), false, "hr-rw");
    aerovm_host_region_t *hr2 = aerovm_host_region_create(backing2, 0x10050000ULL, sizeof(backing2), true,  "hr-ro");
    CHECK(hr1 != NULL && hr2 != NULL);
    CHECK(aerovm_machine_add_device(vm1, aerovm_host_region_device(hr1)));
    CHECK(aerovm_machine_add_device(vm2, aerovm_host_region_device(hr2)));

    CHECK(aerovm_machine_mmio_write(vm1, 0x10050008ULL, 8U, 0x0123456789ABCDEFULL));
    uint64_t r1 = 0ULL, r2 = 0ULL;
    CHECK(aerovm_machine_mmio_read(vm1, 0x10050008ULL, 8U, &r1));
    CHECK(aerovm_machine_mmio_read(vm2, 0x10050008ULL, 8U, &r2));
    CHECK(r1 == 0x0123456789ABCDEFULL);
    CHECK(r2 == 0x2222222222222222ULL);
    /* Write to read-only host region is ignored */
    CHECK(aerovm_machine_mmio_write(vm2, 0x10050008ULL, 4U, 0xDEADBEEFULL));
    CHECK(aerovm_machine_mmio_read(vm2, 0x10050008ULL, 4U, &r2));
    CHECK(r2 == 0x22222222ULL);

    aerovm_destroy(vm1);
    aerovm_destroy(vm2);
    aerovm_host_region_destroy(hr1);
    aerovm_host_region_destroy(hr2);
    return 0;
}

/* 2. Canonical plugin peripheral aerovm_soc_dma_t: Guest MMIO + SMC + IRQ + FDT + Snapshot */
static int test_soc_dma_plugin(void) {
    const uint64_t ram_base = 0x80000000ULL;
    aerovm_machine_t *vm = aerovm_create(ram_base, 8ULL << 20, 1U);
    aerovm_plic_t *plic = aerovm_plic_create(1);
    aerovm_soc_dma_t *dma = aerovm_soc_dma_create(vm, plic, AEROVM_SOC_DMA_DEFAULT_IRQ, AEROVM_SOC_DMA_BASE_ADDR);
    CHECK(vm != NULL && plic != NULL && dma != NULL);
    CHECK(aerovm_machine_add_device(vm, aerovm_soc_dma_device(dma)));

    /* Enable PLIC IRQ 22 for context 0 (M-mode) */
    aerovm_plic_write32(plic, 4ULL * AEROVM_SOC_DMA_DEFAULT_IRQ, 1U);
    aerovm_plic_write32(plic, 0x002000ULL, (1U << AEROVM_SOC_DMA_DEFAULT_IRQ));
    aerovm_plic_write32(plic, 0x200000ULL, 0U);

    /* Verify self-describing FDT node emission */
    aerovm_fdt_config_t fcfg;
    memset(&fcfg, 0, sizeof(fcfg));
    fcfg.ram_base = ram_base;
    fcfg.ram_size = 8ULL << 20;
    fcfg.num_harts = 1U;
    size_t fdt_len = 0U;
    uint8_t *fdt = aerovm_fdt_build_for_machine(vm, &fcfg, &fdt_len);
    CHECK(fdt != NULL && fdt_len > 128U);
    CHECK(blob_contains_str(fdt, fdt_len, "dma@10014000"));
    CHECK(blob_contains_str(fdt, fdt_len, "aerovm,soc-dma-1.0"));
    free(fdt);

    /* IEEE CRC-32 ("123456789") = 0xCBF43926 via Guest-executed MMIO under JIT */
    CHECK(aerovm_ram_write(vm, ram_base + 0x10000ULL, "123456789", 9U));
    /* Target function at 0x80004000: li a0, 11; ret */
    uint32_t fn_old[2] = { enc_i(0x13, 10, 0, 0, 11), enc_i(0x67, 0, 0, 1, 0) };
    /* Replacement function at 0x80020000: li a0, 77; ret */
    uint32_t fn_new[2] = { enc_i(0x13, 10, 0, 0, 77), enc_i(0x67, 0, 0, 1, 0) };
    CHECK(aerovm_ram_write(vm, ram_base + 0x4000ULL, fn_old, sizeof(fn_old)));
    CHECK(aerovm_ram_write(vm, ram_base + 0x20000ULL, fn_new, sizeof(fn_new)));

    const int32_t cmd_crc32  = (int32_t)(AEROVM_SOC_DMA_CTRL_OP(AEROVM_SOC_DMA_OP_CRC32) |
                                         AEROVM_SOC_DMA_CTRL_START);
    const int32_t cmd_memcpy = (int32_t)(AEROVM_SOC_DMA_CTRL_IRQ_EN |
                                         AEROVM_SOC_DMA_CTRL_OP(AEROVM_SOC_DMA_OP_MEMCPY) |
                                         AEROVM_SOC_DMA_CTRL_START);
    const int32_t cmd_memset = (int32_t)(AEROVM_SOC_DMA_CTRL_IRQ_EN |
                                         AEROVM_SOC_DMA_CTRL_OP(AEROVM_SOC_DMA_OP_MEMSET) |
                                         AEROVM_SOC_DMA_CTRL_START);

    /* Guest driver program at 0x80000000 (note: s7/x23 holds unsigned 0x80000000ULL
     * because RV64 LUI sign-extends bit 31):
     *   1) Call 0x80004000 -> s1 = 11 (compiles & caches JIT TB at 0x80004000!)
     *   2) Program DMA (s0 = 0x10014000) to CRC32 9 bytes at 0x80010000 -> s2 = REG_CRC_RESULT
     *   3) Program DMA with IRQ_EN to MEMCPY 8 bytes from 0x80020000 -> 0x80004000 (overwriting JIT TB!)
     *   4) Call 0x80004000 again -> s3 = 77 (proves DMA write invalidated JIT TB!)
     *   5) Program DMA with IRQ_EN to MEMSET 4096 bytes at 0x80030000 with 0x5A
     *   6) ecall
     */
    const uint32_t prog[] = {
        /* s7 (x23) = 1ULL << 31 = 0x0000000080000000ULL; s0 = 0x10014000 */
        enc_i(0x13, 23, 0, 0, 1),                     /* li s7, 1 */
        enc_i(0x13, 23, 1, 23, 31),                   /* slli s7, s7, 31 */
        enc_u(0x37, 8, 0x10014U),                     /* lui s0, 0x10014 */

        /* t0 = s7 + 0x4000 = 0x80004000 */
        enc_u(0x37, 5, 0x00004U),                     /* lui t0, 0x4 */
        enc_r(0x33, 5, 0, 23, 5, 0),                  /* add t0, s7, t0 */
        enc_i(0x67, 1, 0, 5, 0),                      /* jalr ra, 0(t0) */
        enc_i(0x13, 9, 0, 10, 0),                     /* mv s1, a0 (expect 11) */

        /* CRC32("123456789") at s7 + 0x10000 with initial seed 0 */
        enc_u(0x37, 6, 0x00010U),
        enc_r(0x33, 6, 0, 23, 6, 0),                  /* t1 = 0x80010000 */
        enc_s(0x23, 3, 8, 6, AEROVM_SOC_DMA_REG_SRC_LO),
        enc_i(0x13, 6, 0, 0, 9),                      /* li t1, 9 */
        enc_s(0x23, 2, 8, 6, AEROVM_SOC_DMA_REG_LEN),
        enc_i(0x13, 6, 0, 0, 0),                      /* li t1, 0 (CRC init) */
        enc_s(0x23, 2, 8, 6, AEROVM_SOC_DMA_REG_FILL),
        enc_i(0x13, 6, 0, 0, cmd_crc32),
        enc_s(0x23, 2, 8, 6, AEROVM_SOC_DMA_REG_CTRL),
        enc_i(0x03, 18, 6, 8, AEROVM_SOC_DMA_REG_CRC_RESULT), /* lwu s2, CRC_RESULT(s0) */

        /* DMA MEMCPY fn_new (0x80020000) -> fn_old (0x80004000) + IRQ_EN */
        enc_u(0x37, 6, 0x00020U),
        enc_r(0x33, 6, 0, 23, 6, 0),                  /* t1 = 0x80020000 */
        enc_s(0x23, 3, 8, 6, AEROVM_SOC_DMA_REG_SRC_LO),
        enc_u(0x37, 6, 0x00004U),
        enc_r(0x33, 6, 0, 23, 6, 0),                  /* t1 = 0x80004000 */
        enc_s(0x23, 3, 8, 6, AEROVM_SOC_DMA_REG_DST_LO),
        enc_i(0x13, 6, 0, 0, 8),
        enc_s(0x23, 2, 8, 6, AEROVM_SOC_DMA_REG_LEN),
        enc_i(0x13, 6, 0, 0, cmd_memcpy),
        enc_s(0x23, 2, 8, 6, AEROVM_SOC_DMA_REG_CTRL),

        /* Re-invoke 0x80004000 immediately! */
        enc_u(0x37, 5, 0x00004U),
        enc_r(0x33, 5, 0, 23, 5, 0),                  /* t0 = 0x80004000 */
        enc_i(0x67, 1, 0, 5, 0),                      /* jalr ra, 0(t0) */
        enc_i(0x13, 19, 0, 10, 0),                    /* mv s3, a0 (expect 77!) */

        /* DMA MEMSET 4096 bytes at 0x80030000 with 0x5A + IRQ_EN */
        enc_u(0x37, 6, 0x00030U),
        enc_r(0x33, 6, 0, 23, 6, 0),                  /* t1 = 0x80030000 */
        enc_s(0x23, 3, 8, 6, AEROVM_SOC_DMA_REG_DST_LO),
        enc_u(0x37, 6, 0x00001U),                     /* lui t1, 1 (4096) */
        enc_s(0x23, 2, 8, 6, AEROVM_SOC_DMA_REG_LEN),
        enc_i(0x13, 6, 0, 0, 0x5A),
        enc_s(0x23, 2, 8, 6, AEROVM_SOC_DMA_REG_FILL),
        enc_i(0x13, 6, 0, 0, cmd_memset),
        enc_s(0x23, 2, 8, 6, AEROVM_SOC_DMA_REG_CTRL),

        0x00000073U,                                  /* ecall */
    };
    CHECK(aerovm_ram_write(vm, ram_base, prog, sizeof(prog)));
    aerovm_reset(vm, 0U, ram_base);

    aerovm_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.max_steps = 10000;
    copts.chunk_steps = 4096;
    copts.plic_base = AEROVM_PLIC_BASE_ADDR;
    copts.external_plic = plic;
    copts.enable_plic = true;
    aerovm_control_t *ctl = aerovm_control_create(vm, &copts);
    CHECK(ctl != NULL);
    aerovm_control_result_t cres;
    (void)aerovm_control_run(ctl, &cres);
    CHECK(!cres.unhandled_trap && !cres.unhandled_mmio);

    CHECK(aerovm_get_reg(vm, 0U, 9U) == 11ULL);               /* s1: initial JIT call */
    CHECK(aerovm_get_reg(vm, 0U, 18U) == 0xCBF43926ULL);      /* s2: IEEE CRC-32("123456789") */
    CHECK(aerovm_get_reg(vm, 0U, 19U) == 77ULL);              /* s3: post-DMA SMC JIT call! */
    CHECK(aerovm_soc_dma_xfer_count(dma) == 3U);
    CHECK(aerovm_soc_dma_last_crc32(dma) == 0xCBF43926U);

    uint8_t fill_chk[16];
    CHECK(aerovm_ram_read(vm, ram_base + 0x30FF0ULL, fill_chk, sizeof(fill_chk)));
    for (size_t i = 0U; i < sizeof(fill_chk); ++i) CHECK(fill_chk[i] == 0x5AU);

    /* PLIC IRQ 22 must be pending until STATUS W1C */
    uint32_t claimed = aerovm_plic_read32(plic, 0x200004ULL);
    CHECK(claimed == (uint32_t)AEROVM_SOC_DMA_DEFAULT_IRQ);
    aerovm_plic_write32(plic, 0x200004ULL, claimed);

    /* Snapshot export -> mutate DMA state -> import -> verify automatic plugin codec restoration */
    size_t snap_len = 0U;
    uint8_t *snap = aerovm_snapshot_export(vm, &snap_len);
    CHECK(snap != NULL && snap_len > 0U);
    CHECK(aerovm_machine_mmio_write(vm, AEROVM_SOC_DMA_BASE_ADDR + AEROVM_SOC_DMA_REG_FILL, 4U, 0x1234U));
    CHECK(aerovm_machine_mmio_write(vm, AEROVM_SOC_DMA_BASE_ADDR + AEROVM_SOC_DMA_REG_STATUS, 4U, 0x3U));
    CHECK(aerovm_snapshot_import(vm, snap, snap_len));
    free(snap);

    uint64_t rest_seed = 0ULL, rest_status = 0ULL;
    CHECK(aerovm_machine_mmio_read(vm, AEROVM_SOC_DMA_BASE_ADDR + AEROVM_SOC_DMA_REG_FILL, 4U, &rest_seed));
    CHECK(aerovm_machine_mmio_read(vm, AEROVM_SOC_DMA_BASE_ADDR + AEROVM_SOC_DMA_REG_STATUS, 4U, &rest_status));
    CHECK(rest_seed == 0x5AULL);
    CHECK((rest_status & (AEROVM_SOC_DMA_STATUS_DONE | AEROVM_SOC_DMA_STATUS_IRQ_PENDING)) ==
          (AEROVM_SOC_DMA_STATUS_DONE | AEROVM_SOC_DMA_STATUS_IRQ_PENDING));

    aerovm_control_destroy(ctl);
    aerovm_soc_dma_destroy(dma);
    aerovm_plic_destroy(plic);
    aerovm_destroy(vm);
    return 0;
}

/* 3. Heterogeneous SMP board ('duo-hetero'), T-Head vendor CSRs, and dynamic FDT */
static int test_hetero_board_and_profiles(void) {
    const aerovm_board_desc_t *bd = aerovm_board_find("duo-hetero");
    CHECK(bd != NULL && bd->default_harts == 2U);

    aerovm_machine_t *vm = aerovm_create(bd->ram_base, 8ULL << 20, bd->default_harts);
    CHECK(vm != NULL);
    CHECK(aerovm_board_apply_machine(bd, vm, NULL));

    aerovm_isa_config_t isa0, isa1;
    CHECK(aerovm_get_hart_isa(vm, 0U, &isa0));
    CHECK(aerovm_get_hart_isa(vm, 1U, &isa1));
    CHECK((isa0.ext_mask & AEROVM_EXT_V) != 0ULL);
    CHECK((isa0.mmu_modes & AEROVM_MMU_SV48) != 0U);
    CHECK((isa1.ext_mask & AEROVM_EXT_F) == 0ULL);
    CHECK((isa1.ext_mask & AEROVM_EXT_V) == 0ULL);
    CHECK((isa1.ext_mask & AEROVM_EXT_M) != 0ULL);
    /* T-Head mvendorid = 0x5B7 and th.mxstatus (0x7C0) on Hart 0 */
    CHECK(aerovm_read_csr_debug(vm, 0U, 0xF11U) == 0x5B7ULL);
    CHECK((aerovm_read_csr_debug(vm, 0U, 0x7C0U) & 0x00600000ULL) != 0ULL);

    /* Dynamic FDT on duo-hetero must emit distinct per-hart ISA/MMU + mmio-sram */
    aerovm_fdt_config_t fcfg;
    memset(&fcfg, 0, sizeof(fcfg));
    fcfg.ram_base = bd->ram_base;
    fcfg.ram_size = 8ULL << 20;
    fcfg.num_harts = 2U;
    size_t fdt_len = 0U;
    uint8_t *fdt = aerovm_fdt_build_for_machine(vm, &fcfg, &fdt_len);
    CHECK(fdt != NULL);
    CHECK(blob_contains_str(fdt, fdt_len, "riscv,sv48"));
    CHECK(blob_contains_str(fdt, fdt_len, "rv64imac_zicsr_zifencei"));
    CHECK(blob_contains_str(fdt, fdt_len, "sram@8000000"));
    CHECK(blob_contains_str(fdt, fdt_len, "mmio-sram"));
    free(fdt);

    aerovm_destroy(vm);
    return 0;
}

/* 4. 4-level Sv48 & 5-level Sv57 virtual memory fetch/load/store under JIT + Sstc stimecmp */
static int test_sv48_sv57_and_sstc_jit(void) {
    const uint64_t ram_base = 0x80000000ULL;
    aerovm_machine_t *vm = aerovm_create(ram_base, 4ULL << 20, 1U);
    CHECK(vm != NULL);
    CHECK(aerovm_set_cpu_profile(vm, "max"));

    /* Place S-mode test code at PA = 0x80010000 and data page at PA = 0x80011000:
     *   Code at VA_CODE:
     *     ld   a1, 0(a2)                 # load magic from VA_DATA
     *     addi a1, a1, 0x22
     *     sd   a1, 8(a2)                 # store to VA_DATA + 8
     *     csrrw x0, stimecmp(0x14D), a3  # program Sstc stimecmp = 0 -> raise STIP!
     *     csrr  a4, sip(0x144)           # observe STIP (bit 5)
     *     csrrw x0, stimecmp(0x14D), a5  # clear STIP with ~0ULL
     *     csrr  a6, sip(0x144)           # observe STIP cleared!
     *     li    a7, 8                    # SBI legacy shutdown -> AEROVM_EXIT_SBI_ECALL
     *     ecall
     */
    const uint32_t s_code[] = {
        enc_i(0x03, 11, 3, 12, 0),                    /* ld a1, 0(a2) */
        enc_i(0x13, 11, 0, 11, 0x22),                 /* addi a1, a1, 0x22 */
        enc_s(0x23, 3, 12, 11, 8),                    /* sd a1, 8(a2) */
        enc_i(0x73, 0, 1, 13, 0x14D),                 /* csrw stimecmp, a3 */
        enc_i(0x73, 14, 2, 0, 0x144),                 /* csrr a4, sip */
        enc_i(0x73, 0, 1, 15, 0x14D),                 /* csrw stimecmp, a5 */
        enc_i(0x73, 16, 2, 0, 0x144),                 /* csrr a6, sip */
        enc_i(0x13, 17, 0, 0, 8),                     /* li a7, 8 */
        0x00000073U,                                  /* ecall (SBI exit) */
    };
    CHECK(aerovm_ram_write(vm, ram_base + 0x10000ULL, s_code, sizeof(s_code)));
    uint64_t magic_in = 0x1122334455667700ULL;
    CHECK(aerovm_ram_write(vm, ram_base + 0x11000ULL, &magic_in, 8U));

    struct {
        uint64_t mode;
        int levels;
        uint64_t va_code;
        uint64_t va_data;
        uint64_t pt_base;
    } modes[2] = {
        { 9ULL,  4, 0x0000555540000000ULL, 0x0000555540001000ULL, ram_base + 0x20000ULL },
        { 10ULL, 5, 0x0055000040000000ULL, 0x0055000040001000ULL, ram_base + 0x30000ULL },
    };

    for (int mi = 0; mi < 2; ++mi) {
        uint64_t root_pa = modes[mi].pt_base;
        CHECK(aerovm_ram_zero(vm, root_pa, 0x8000U));
        for (int lv = modes[mi].levels - 1; lv >= 1; --lv) {
            uint64_t tbl_pa = root_pa + (uint64_t)(modes[mi].levels - 1 - lv) * 0x1000ULL;
            uint64_t next_pa = tbl_pa + 0x1000ULL;
            uint64_t idx = (modes[mi].va_code >> (12 + lv * 9)) & 0x1FFULL;
            uint64_t pte = ((next_pa >> 12) << 10) | 0x01ULL; /* V=1 non-leaf */
            CHECK(aerovm_ram_write(vm, tbl_pa + idx * 8ULL, &pte, 8U));
        }
        uint64_t leaf_tbl = root_pa + (uint64_t)(modes[mi].levels - 1) * 0x1000ULL;
        uint64_t idx_c = (modes[mi].va_code >> 12) & 0x1FFULL;
        uint64_t idx_d = (modes[mi].va_data >> 12) & 0x1FFULL;
        uint64_t pte_c = (((ram_base + 0x10000ULL) >> 12) << 10) | 0xCFULL; /* V|R|W|X|A|D */
        uint64_t pte_d = (((ram_base + 0x11000ULL) >> 12) << 10) | 0xC7ULL; /* V|R|W|A|D */
        CHECK(aerovm_ram_write(vm, leaf_tbl + idx_c * 8ULL, &pte_c, 8U));
        CHECK(aerovm_ram_write(vm, leaf_tbl + idx_d * 8ULL, &pte_d, 8U));

        uint64_t satp_val = (modes[mi].mode << 60) | (root_pa >> 12);
        CHECK(aerovm_ram_write(vm, ram_base + 0x100ULL, &satp_val, 8U));
        CHECK(aerovm_ram_write(vm, ram_base + 0x108ULL, &modes[mi].va_code, 8U));
        uint64_t zero64 = 0ULL;
        CHECK(aerovm_ram_write(vm, ram_base + 0x11008ULL, &zero64, 8U));

        aerovm_boot_supervisor(vm, 0U, ram_base, 0ULL);
        aerovm_set_privilege(vm, 0U, 3);
        aerovm_set_host_sbi_enabled(vm, true);

        const uint32_t boot_tramp[] = {
            /* t0 (x5) pre-loaded with 0x80000000ULL */
            enc_i(0x03, 6, 3, 5, 0x100),              /* ld t1, satp_val(t0) */
            enc_i(0x03, 7, 3, 5, 0x108),              /* ld t2, va_code(t0) */
            enc_i(0x73, 0, 1, 6, 0x180),              /* csrw satp, t1 */
            enc_i(0x73, 0, 1, 7, 0x341),              /* csrw mepc, t2 */
            enc_i(0x13, 6, 0, 0, 0x222),              /* t1 = 0x222 (SSIP|STIP|SEIP) */
            enc_i(0x73, 0, 2, 6, 0x303),              /* csrs mideleg, t1 */
            enc_u(0x37, 6, 0x00002U),                 /* t1 = 0x2000 */
            enc_i(0x13, 6, 0, 6, -2048),              /* t1 = 0x1800 (MPP mask) */
            enc_i(0x73, 0, 3, 6, 0x300),              /* csrc mstatus, 0x1800 */
            enc_u(0x37, 6, 0x00001U),                 /* t1 = 0x1000 */
            enc_i(0x13, 6, 0, 6, -2048),              /* t1 = 0x0800 (MPP = S) */
            enc_i(0x73, 0, 2, 6, 0x300),              /* csrs mstatus, 0x0800 */
            0x12000073U,                              /* sfence.vma */
            0x30200073U,                              /* mret -> S-mode @ va_code */
        };
        CHECK(aerovm_ram_write(vm, ram_base, boot_tramp, sizeof(boot_tramp)));
        aerovm_set_reg(vm, 0U, 5U, ram_base);           /* t0 = 0x80000000ULL */
        aerovm_set_reg(vm, 0U, 12U, modes[mi].va_data); /* a2 = va_data */
        aerovm_set_reg(vm, 0U, 13U, 0ULL);              /* a3 = 0 (arm stimecmp <= mtime) */
        aerovm_set_reg(vm, 0U, 15U, ~0ULL);             /* a5 = ~0ULL (disarm stimecmp) */

        aerovm_clint_t clint;
        memset(&clint, 0, sizeof(clint));
        clint.mtime = 100ULL;
        clint.mtimecmp = ~0ULL;
        clint.stimecmp = ~0ULL;
        aerovm_slice_result_t sr;
        int rc = aerovm_run_slice(vm, 0U, 64, &clint, &sr);
        CHECK(rc == AEROVM_EXIT_SBI_ECALL);

        uint64_t stored = 0ULL;
        CHECK(aerovm_ram_read(vm, ram_base + 0x11008ULL, &stored, 8U));
        CHECK(stored == (magic_in + 0x22ULL));
        /* Sstc verification: a4 saw STIP (1<<5), a6 saw STIP cleared (0)! */
        CHECK((aerovm_get_reg(vm, 0U, 14U) & (1ULL << 5)) != 0ULL);
        CHECK((aerovm_get_reg(vm, 0U, 16U) & (1ULL << 5)) == 0ULL);
    }

    aerovm_destroy(vm);
    return 0;
}

/* 5. Multi-slot physical memory (BootROM + TCM SRAM + DDR) & minimal-mcu XIP + SMC + RO trap */
static int test_minimal_mcu_bootrom_sram(void) {
    const aerovm_board_desc_t *bd = aerovm_board_find("minimal-mcu");
    CHECK(bd != NULL && bd->reset_vector == 0x00010000ULL && bd->aux_mem_count == 2U);

    aerovm_machine_t *vm = aerovm_create(bd->ram_base, bd->default_ram_size, bd->default_harts);
    CHECK(vm != NULL);
    CHECK(aerovm_board_apply_machine(bd, vm, NULL));
    CHECK(aerovm_machine_memory_region_count(vm) == 2U);

    /* Reject overlapping memory regions */
    CHECK(!aerovm_machine_add_memory_region(vm, 0x08000000ULL, 0x1000ULL, false, "dup"));
    CHECK(!aerovm_machine_add_memory_region(vm, 0x80000000ULL, 0x1000ULL, false, "ddr-overlap"));

    /* BootROM @ 0x00010000, Trap handler @ 0x00010200, TCM SRAM @ 0x08000000:
     *   1) Write 'li a0, 33; ret' into SRAM @ 0x08000000 and call it -> s1 = 33 (JIT compiles SRAM!)
     *   2) Overwrite 0x08000000 with 'li a0, 88' via guest SW and call it -> s2 = 88 (SRAM SMC!)
     *   3) Write 0x12345000 to SRAM @ 0x08000100
     *   4) Attempt SW to BootROM @ 0x00010400 -> traps to mtvec (0x00010200), where handler
     *      reads mcause into s3 (=7 STORE_ACCESS_FAULT), mtval into s4 (=0x00010400), and ecalls!
     */
    const uint32_t trap_handler[] = {
        enc_i(0x73, 19, 2, 0, 0x342),                 /* csrr s3, mcause */
        enc_i(0x73, 20, 2, 0, 0x343),                 /* csrr s4, mtval */
        0x00000073U,                                  /* ecall */
    };
    CHECK(aerovm_ram_write(vm, 0x00010200ULL, trap_handler, sizeof(trap_handler)));

    uint32_t insn_li33 = enc_i(0x13, 10, 0, 0, 33);
    uint32_t insn_li88 = enc_i(0x13, 10, 0, 0, 88);
    uint32_t insn_ret  = enc_i(0x67, 0, 0, 1, 0);
    CHECK(aerovm_ram_write(vm, 0x00010300ULL, &insn_li33, 4U));
    CHECK(aerovm_ram_write(vm, 0x00010304ULL, &insn_ret,  4U));
    CHECK(aerovm_ram_write(vm, 0x00010308ULL, &insn_li88, 4U));

    const uint32_t rom_prog[] = {
        /* Set mtvec = 0x00010200 */
        enc_u(0x37, 5, 0x00010U),
        enc_i(0x13, 5, 0, 5, 0x200),
        enc_i(0x73, 0, 1, 5, 0x305),                  /* csrw mtvec, t0 */

        /* Copy fn (li a0, 33; ret) from BootROM 0x10300 into SRAM 0x08000000 */
        enc_u(0x37, 5, 0x00010U),
        enc_i(0x03, 6, 2, 5, 0x300),                  /* lw t1, 0x300(t0) */
        enc_i(0x03, 7, 2, 5, 0x304),                  /* lw t2, 0x304(t0) */
        enc_u(0x37, 8, 0x08000U),                     /* s0 = 0x08000000 (SRAM) */
        enc_s(0x23, 2, 8, 6, 0),                      /* sw t1, 0(s0) */
        enc_s(0x23, 2, 8, 7, 4),                      /* sw t2, 4(s0) */

        /* Call SRAM function -> s1 = 33 */
        enc_i(0x67, 1, 0, 8, 0),                      /* jalr ra, 0(s0) */
        enc_i(0x13, 9, 0, 10, 0),                     /* mv s1, a0 */

        /* Patch SRAM 0(s0) with li a0, 88 and call again -> s2 = 88 */
        enc_u(0x37, 5, 0x00010U),
        enc_i(0x03, 6, 2, 5, 0x308),                  /* lw t1, 0x308(t0) */
        enc_s(0x23, 2, 8, 6, 0),                      /* sw t1, 0(s0) */
        enc_i(0x67, 1, 0, 8, 0),                      /* jalr ra, 0(s0) */
        enc_i(0x13, 18, 0, 10, 0),                    /* mv s2, a0 */

        /* Store marker word in SRAM @ 0x08000100 */
        enc_u(0x37, 6, 0x12345U),
        enc_s(0x23, 2, 8, 6, 0x100),                  /* sw t1, 0x100(s0) */

        /* Attempt forbidden guest store to read-only BootROM @ 0x00010400 -> MUST fault! */
        enc_u(0x37, 5, 0x00010U),
        enc_s(0x23, 2, 5, 6, 0x400),                  /* sw t1, 0x400(0x00010000) */
        0x00000073U,
    };
    CHECK(aerovm_ram_write(vm, 0x00010000ULL, rom_prog, sizeof(rom_prog)));
    aerovm_reset(vm, 0U, bd->reset_vector);

    aerovm_clint_t clint;
    memset(&clint, 0, sizeof(clint));
    clint.mtimecmp = ~0ULL;
    clint.stimecmp = ~0ULL;
    aerovm_slice_result_t sr;
    int rc = aerovm_run_slice(vm, 0U, 128, &clint, &sr);
    CHECK(rc == AEROVM_EXIT_ECALL);

    CHECK(aerovm_get_reg(vm, 0U, 9U) == 33ULL);               /* s1: first SRAM XIP call */
    CHECK(aerovm_get_reg(vm, 0U, 18U) == 88ULL);              /* s2: post-SMC SRAM XIP call */
    CHECK(aerovm_get_reg(vm, 0U, 19U) == 7ULL);               /* s3: RV_CAUSE_STORE_ACCESS_FAULT */
    CHECK(aerovm_get_reg(vm, 0U, 20U) == 0x00010400ULL);      /* s4: faulting BootROM PA */

    /* Verify SRAM snapshot persistence across export/import */
    uint32_t sram_word = 0U;
    CHECK(aerovm_ram_read(vm, 0x08000100ULL, &sram_word, 4U));
    CHECK(sram_word == 0x12345000U);

    size_t snap_len = 0U;
    uint8_t *snap = aerovm_snapshot_export(vm, &snap_len);
    CHECK(snap != NULL && snap_len > 0U);
    CHECK(aerovm_ram_zero(vm, 0x08000100ULL, 4U));
    CHECK(aerovm_ram_read(vm, 0x08000100ULL, &sram_word, 4U) && sram_word == 0U);
    CHECK(aerovm_snapshot_import(vm, snap, snap_len));
    free(snap);
    CHECK(aerovm_ram_read(vm, 0x08000100ULL, &sram_word, 4U));
    CHECK(sram_word == 0x12345000U);

    aerovm_destroy(vm);
    return 0;
}

int main(void) {
    if (test_mmio_bus_and_host_region() != 0) return 1;
    if (test_soc_dma_plugin() != 0) return 1;
    if (test_hetero_board_and_profiles() != 0) return 1;
    if (test_sv48_sv57_and_sstc_jit() != 0) return 1;
    if (test_minimal_mcu_bootrom_sram() != 0) return 1;
    printf("HW_EXTENSIBILITY_TEST_OK\n");
    return 0;
}

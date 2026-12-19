/*
 * Comprehensive Hardware & Peripheral Extensibility Verification Suite:
 *   1. Per-VM O(log N) interval-pruned MMIO bus, LIFO overlays, hot-unplug,
 *      multi-VM isolation, and generic ocriscv_host_region_t mapper.
 *   2. Self-describing plugin peripheral ocriscv_soc_dma_t: Guest MMIO
 *      MEMSET/MEMCPY/CRC32-IEEE, active-JIT SMC coherence, PLIC IRQ delivery,
 *      dynamic FDT node emission, and OCRSNAP1 v2 snapshot persistence.
 *   3. CPU core profiles, heterogeneous SMP (duo-hetero: C910 + RV64IMAC),
 *      T-Head vendor CSRs, and dynamic per-hart FDT ISA/MMU generation.
 *   4. 4-level Sv48 & 5-level Sv57 virtual memory fetch/load/store under JIT,
 *      plus Sstc S-mode stimecmp timer interrupt control.
 *   5. Multi-slot physical memory (BootROM + TCM SRAM + DDR) on minimal-mcu:
 *      BootROM XIP under JIT, SRAM code execution + SMC store invalidation,
 *      BootROM write-protection STORE_ACCESS_FAULT, and SRAM snapshot restore.
 */
#include "ocriscv.h"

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

static const ocriscv_device_ops_t k_dummy_ops = {
    .read = dummy_mmio_read,
    .write = dummy_mmio_write,
};

/* 1. O(log N) MMIO bus, LIFO overlay, hot-unplug, multi-VM isolation & host_region */
static int test_mmio_bus_and_host_region(void) {
    ocriscv_machine_t *vm1 = ocriscv_create(0x80000000ULL, 4ULL << 20, 1U);
    ocriscv_machine_t *vm2 = ocriscv_create(0x80000000ULL, 4ULL << 20, 1U);
    CHECK(vm1 != NULL && vm2 != NULL);

    /* Register 28 out-of-order MMIO devices on vm1 to exercise sorted O(log N) + interval pruning */
    dummy_mmio_ctx_t ctxs[28];
    ocriscv_device_t devs[28];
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
        CHECK(ocriscv_machine_add_device(vm1, &devs[idx]));
    }

    for (uint32_t idx = 0U; idx < 28U; ++idx) {
        uint64_t addr = 0x11000000ULL + (uint64_t)idx * 0x2000ULL + 0x18ULL;
        uint64_t rv = 0ULL;
        CHECK(ocriscv_machine_mmio_write(vm1, addr, 4U, 0x100ULL + idx));
        CHECK(ocriscv_machine_mmio_read(vm1, addr, 4U, &rv));
        CHECK(rv == ((0xA50000ULL + idx) ^ 0x18ULL ^ (0x100ULL + idx)));
        /* Unmapped gap between devices must return false cleanly */
        CHECK(!ocriscv_machine_mmio_read(vm1, addr + 0x1000ULL, 4U, &rv));
    }

    /* LIFO overlay priority + hot-unplug fallback */
    dummy_mmio_ctx_t over_ctx = { .tag = 0xBEEF0000ULL, .last_write = 0ULL };
    ocriscv_device_t over_dev;
    memset(&over_dev, 0, sizeof(over_dev));
    over_dev.name = "overlay-subwindow";
    over_dev.base = 0x11000000ULL + 5ULL * 0x2000ULL + 0x200ULL;
    over_dev.size = 0x100ULL;
    over_dev.ops = &k_dummy_ops;
    over_dev.ctx = &over_ctx;
    CHECK(ocriscv_machine_add_device(vm1, &over_dev));

    uint64_t v = 0ULL;
    CHECK(ocriscv_machine_mmio_read(vm1, over_dev.base + 8ULL, 4U, &v));
    CHECK(v == (0xBEEF0000ULL ^ 8ULL));
    /* Underlying wide region outside overlay sub-window still hits devs[5] */
    CHECK(ocriscv_machine_mmio_read(vm1, 0x11000000ULL + 5ULL * 0x2000ULL + 0x18ULL, 4U, &v));
    CHECK(v == ((0xA50005ULL) ^ 0x18ULL ^ 0x105ULL));
    /* Remove overlay -> sub-window falls back to devs[5] */
    CHECK(ocriscv_machine_remove_device(vm1, &over_dev));
    CHECK(ocriscv_machine_mmio_read(vm1, over_dev.base + 8ULL, 4U, &v));
    CHECK(v == ((0xA50005ULL) ^ 0x208ULL ^ 0x105ULL));

    /* Multi-VM isolation + generic ocriscv_host_region_t */
    uint8_t backing1[64], backing2[64];
    memset(backing1, 0x11, sizeof(backing1));
    memset(backing2, 0x22, sizeof(backing2));
    ocriscv_host_region_t *hr1 = ocriscv_host_region_create(backing1, 0x10050000ULL, sizeof(backing1), false, "hr-rw");
    ocriscv_host_region_t *hr2 = ocriscv_host_region_create(backing2, 0x10050000ULL, sizeof(backing2), true,  "hr-ro");
    CHECK(hr1 != NULL && hr2 != NULL);
    CHECK(ocriscv_machine_add_device(vm1, ocriscv_host_region_device(hr1)));
    CHECK(ocriscv_machine_add_device(vm2, ocriscv_host_region_device(hr2)));

    CHECK(ocriscv_machine_mmio_write(vm1, 0x10050008ULL, 8U, 0x0123456789ABCDEFULL));
    uint64_t r1 = 0ULL, r2 = 0ULL;
    CHECK(ocriscv_machine_mmio_read(vm1, 0x10050008ULL, 8U, &r1));
    CHECK(ocriscv_machine_mmio_read(vm2, 0x10050008ULL, 8U, &r2));
    CHECK(r1 == 0x0123456789ABCDEFULL);
    CHECK(r2 == 0x2222222222222222ULL);
    /* Write to read-only host region is ignored */
    CHECK(ocriscv_machine_mmio_write(vm2, 0x10050008ULL, 4U, 0xDEADBEEFULL));
    CHECK(ocriscv_machine_mmio_read(vm2, 0x10050008ULL, 4U, &r2));
    CHECK(r2 == 0x22222222ULL);

    ocriscv_destroy(vm1);
    ocriscv_destroy(vm2);
    ocriscv_host_region_destroy(hr1);
    ocriscv_host_region_destroy(hr2);
    return 0;
}

/* 2. Canonical plugin peripheral ocriscv_soc_dma_t: Guest MMIO + SMC + IRQ + FDT + Snapshot */
static int test_soc_dma_plugin(void) {
    const uint64_t ram_base = 0x80000000ULL;
    ocriscv_machine_t *vm = ocriscv_create(ram_base, 8ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_soc_dma_t *dma = ocriscv_soc_dma_create(vm, plic, OCRISCV_SOC_DMA_DEFAULT_IRQ, OCRISCV_SOC_DMA_BASE_ADDR);
    CHECK(vm != NULL && plic != NULL && dma != NULL);
    CHECK(ocriscv_machine_add_device(vm, ocriscv_soc_dma_device(dma)));

    /* Enable PLIC IRQ 22 for context 0 (M-mode) */
    ocriscv_plic_write32(plic, 4ULL * OCRISCV_SOC_DMA_DEFAULT_IRQ, 1U);
    ocriscv_plic_write32(plic, 0x002000ULL, (1U << OCRISCV_SOC_DMA_DEFAULT_IRQ));
    ocriscv_plic_write32(plic, 0x200000ULL, 0U);

    /* Verify self-describing FDT node emission */
    ocriscv_fdt_config_t fcfg;
    memset(&fcfg, 0, sizeof(fcfg));
    fcfg.ram_base = ram_base;
    fcfg.ram_size = 8ULL << 20;
    fcfg.num_harts = 1U;
    size_t fdt_len = 0U;
    uint8_t *fdt = ocriscv_fdt_build_for_machine(vm, &fcfg, &fdt_len);
    CHECK(fdt != NULL && fdt_len > 128U);
    CHECK(blob_contains_str(fdt, fdt_len, "dma@10014000"));
    CHECK(blob_contains_str(fdt, fdt_len, "ocriscv,soc-dma-1.0"));
    free(fdt);

    /* IEEE CRC-32 ("123456789") = 0xCBF43926 via Guest-executed MMIO under JIT */
    CHECK(ocriscv_ram_write(vm, ram_base + 0x10000ULL, "123456789", 9U));
    /* Target function at 0x80004000: li a0, 11; ret */
    uint32_t fn_old[2] = { enc_i(0x13, 10, 0, 0, 11), enc_i(0x67, 0, 0, 1, 0) };
    /* Replacement function at 0x80020000: li a0, 77; ret */
    uint32_t fn_new[2] = { enc_i(0x13, 10, 0, 0, 77), enc_i(0x67, 0, 0, 1, 0) };
    CHECK(ocriscv_ram_write(vm, ram_base + 0x4000ULL, fn_old, sizeof(fn_old)));
    CHECK(ocriscv_ram_write(vm, ram_base + 0x20000ULL, fn_new, sizeof(fn_new)));

    const int32_t cmd_crc32  = (int32_t)(OCRISCV_SOC_DMA_CTRL_OP(OCRISCV_SOC_DMA_OP_CRC32) |
                                         OCRISCV_SOC_DMA_CTRL_START);
    const int32_t cmd_memcpy = (int32_t)(OCRISCV_SOC_DMA_CTRL_IRQ_EN |
                                         OCRISCV_SOC_DMA_CTRL_OP(OCRISCV_SOC_DMA_OP_MEMCPY) |
                                         OCRISCV_SOC_DMA_CTRL_START);
    const int32_t cmd_memset = (int32_t)(OCRISCV_SOC_DMA_CTRL_IRQ_EN |
                                         OCRISCV_SOC_DMA_CTRL_OP(OCRISCV_SOC_DMA_OP_MEMSET) |
                                         OCRISCV_SOC_DMA_CTRL_START);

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
        enc_s(0x23, 3, 8, 6, OCRISCV_SOC_DMA_REG_SRC_LO),
        enc_i(0x13, 6, 0, 0, 9),                      /* li t1, 9 */
        enc_s(0x23, 2, 8, 6, OCRISCV_SOC_DMA_REG_LEN),
        enc_i(0x13, 6, 0, 0, 0),                      /* li t1, 0 (CRC init) */
        enc_s(0x23, 2, 8, 6, OCRISCV_SOC_DMA_REG_FILL),
        enc_i(0x13, 6, 0, 0, cmd_crc32),
        enc_s(0x23, 2, 8, 6, OCRISCV_SOC_DMA_REG_CTRL),
        enc_i(0x03, 18, 6, 8, OCRISCV_SOC_DMA_REG_CRC_RESULT), /* lwu s2, CRC_RESULT(s0) */

        /* DMA MEMCPY fn_new (0x80020000) -> fn_old (0x80004000) + IRQ_EN */
        enc_u(0x37, 6, 0x00020U),
        enc_r(0x33, 6, 0, 23, 6, 0),                  /* t1 = 0x80020000 */
        enc_s(0x23, 3, 8, 6, OCRISCV_SOC_DMA_REG_SRC_LO),
        enc_u(0x37, 6, 0x00004U),
        enc_r(0x33, 6, 0, 23, 6, 0),                  /* t1 = 0x80004000 */
        enc_s(0x23, 3, 8, 6, OCRISCV_SOC_DMA_REG_DST_LO),
        enc_i(0x13, 6, 0, 0, 8),
        enc_s(0x23, 2, 8, 6, OCRISCV_SOC_DMA_REG_LEN),
        enc_i(0x13, 6, 0, 0, cmd_memcpy),
        enc_s(0x23, 2, 8, 6, OCRISCV_SOC_DMA_REG_CTRL),

        /* Re-invoke 0x80004000 immediately! */
        enc_u(0x37, 5, 0x00004U),
        enc_r(0x33, 5, 0, 23, 5, 0),                  /* t0 = 0x80004000 */
        enc_i(0x67, 1, 0, 5, 0),                      /* jalr ra, 0(t0) */
        enc_i(0x13, 19, 0, 10, 0),                    /* mv s3, a0 (expect 77!) */

        /* DMA MEMSET 4096 bytes at 0x80030000 with 0x5A + IRQ_EN */
        enc_u(0x37, 6, 0x00030U),
        enc_r(0x33, 6, 0, 23, 6, 0),                  /* t1 = 0x80030000 */
        enc_s(0x23, 3, 8, 6, OCRISCV_SOC_DMA_REG_DST_LO),
        enc_u(0x37, 6, 0x00001U),                     /* lui t1, 1 (4096) */
        enc_s(0x23, 2, 8, 6, OCRISCV_SOC_DMA_REG_LEN),
        enc_i(0x13, 6, 0, 0, 0x5A),
        enc_s(0x23, 2, 8, 6, OCRISCV_SOC_DMA_REG_FILL),
        enc_i(0x13, 6, 0, 0, cmd_memset),
        enc_s(0x23, 2, 8, 6, OCRISCV_SOC_DMA_REG_CTRL),

        0x00000073U,                                  /* ecall */
    };
    CHECK(ocriscv_ram_write(vm, ram_base, prog, sizeof(prog)));
    ocriscv_reset(vm, 0U, ram_base);

    ocriscv_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.max_steps = 10000;
    copts.chunk_steps = 4096;
    copts.plic_base = OCRISCV_PLIC_BASE_ADDR;
    copts.external_plic = plic;
    copts.enable_plic = true;
    ocriscv_control_t *ctl = ocriscv_control_create(vm, &copts);
    CHECK(ctl != NULL);
    ocriscv_control_result_t cres;
    (void)ocriscv_control_run(ctl, &cres);
    CHECK(!cres.unhandled_trap && !cres.unhandled_mmio);

    CHECK(ocriscv_get_reg(vm, 0U, 9U) == 11ULL);               /* s1: initial JIT call */
    CHECK(ocriscv_get_reg(vm, 0U, 18U) == 0xCBF43926ULL);      /* s2: IEEE CRC-32("123456789") */
    CHECK(ocriscv_get_reg(vm, 0U, 19U) == 77ULL);              /* s3: post-DMA SMC JIT call! */
    CHECK(ocriscv_soc_dma_xfer_count(dma) == 3U);
    CHECK(ocriscv_soc_dma_last_crc32(dma) == 0xCBF43926U);

    uint8_t fill_chk[16];
    CHECK(ocriscv_ram_read(vm, ram_base + 0x30FF0ULL, fill_chk, sizeof(fill_chk)));
    for (size_t i = 0U; i < sizeof(fill_chk); ++i) CHECK(fill_chk[i] == 0x5AU);

    /* PLIC IRQ 22 must be pending until STATUS W1C */
    uint32_t claimed = ocriscv_plic_read32(plic, 0x200004ULL);
    CHECK(claimed == (uint32_t)OCRISCV_SOC_DMA_DEFAULT_IRQ);
    ocriscv_plic_write32(plic, 0x200004ULL, claimed);

    /* Snapshot export -> mutate DMA state -> import -> verify automatic plugin codec restoration */
    size_t snap_len = 0U;
    uint8_t *snap = ocriscv_snapshot_export(vm, &snap_len);
    CHECK(snap != NULL && snap_len > 0U);
    CHECK(ocriscv_machine_mmio_write(vm, OCRISCV_SOC_DMA_BASE_ADDR + OCRISCV_SOC_DMA_REG_FILL, 4U, 0x1234U));
    CHECK(ocriscv_machine_mmio_write(vm, OCRISCV_SOC_DMA_BASE_ADDR + OCRISCV_SOC_DMA_REG_STATUS, 4U, 0x3U));
    CHECK(ocriscv_snapshot_import(vm, snap, snap_len));
    free(snap);

    uint64_t rest_seed = 0ULL, rest_status = 0ULL;
    CHECK(ocriscv_machine_mmio_read(vm, OCRISCV_SOC_DMA_BASE_ADDR + OCRISCV_SOC_DMA_REG_FILL, 4U, &rest_seed));
    CHECK(ocriscv_machine_mmio_read(vm, OCRISCV_SOC_DMA_BASE_ADDR + OCRISCV_SOC_DMA_REG_STATUS, 4U, &rest_status));
    CHECK(rest_seed == 0x5AULL);
    CHECK((rest_status & (OCRISCV_SOC_DMA_STATUS_DONE | OCRISCV_SOC_DMA_STATUS_IRQ_PENDING)) ==
          (OCRISCV_SOC_DMA_STATUS_DONE | OCRISCV_SOC_DMA_STATUS_IRQ_PENDING));

    ocriscv_control_destroy(ctl);
    ocriscv_soc_dma_destroy(dma);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(vm);
    return 0;
}

/* 3. Heterogeneous SMP board ('duo-hetero'), T-Head vendor CSRs, and dynamic FDT */
static int test_hetero_board_and_profiles(void) {
    const ocriscv_board_desc_t *bd = ocriscv_board_find("duo-hetero");
    CHECK(bd != NULL && bd->default_harts == 2U);

    ocriscv_machine_t *vm = ocriscv_create(bd->ram_base, 8ULL << 20, bd->default_harts);
    CHECK(vm != NULL);
    CHECK(ocriscv_board_apply_machine(bd, vm, NULL));

    ocriscv_isa_config_t isa0, isa1;
    CHECK(ocriscv_get_hart_isa(vm, 0U, &isa0));
    CHECK(ocriscv_get_hart_isa(vm, 1U, &isa1));
    CHECK((isa0.ext_mask & OCRISCV_EXT_V) != 0ULL);
    CHECK((isa0.mmu_modes & OCRISCV_MMU_SV48) != 0U);
    CHECK((isa1.ext_mask & OCRISCV_EXT_F) == 0ULL);
    CHECK((isa1.ext_mask & OCRISCV_EXT_V) == 0ULL);
    CHECK((isa1.ext_mask & OCRISCV_EXT_M) != 0ULL);
    /* T-Head mvendorid = 0x5B7 and th.mxstatus (0x7C0) on Hart 0 */
    CHECK(ocriscv_read_csr_debug(vm, 0U, 0xF11U) == 0x5B7ULL);
    CHECK((ocriscv_read_csr_debug(vm, 0U, 0x7C0U) & 0x00600000ULL) != 0ULL);

    /* Dynamic FDT on duo-hetero must emit distinct per-hart ISA/MMU + mmio-sram */
    ocriscv_fdt_config_t fcfg;
    memset(&fcfg, 0, sizeof(fcfg));
    fcfg.ram_base = bd->ram_base;
    fcfg.ram_size = 8ULL << 20;
    fcfg.num_harts = 2U;
    size_t fdt_len = 0U;
    uint8_t *fdt = ocriscv_fdt_build_for_machine(vm, &fcfg, &fdt_len);
    CHECK(fdt != NULL);
    CHECK(blob_contains_str(fdt, fdt_len, "riscv,sv48"));
    CHECK(blob_contains_str(fdt, fdt_len, "rv64imac_zicsr_zifencei"));
    CHECK(blob_contains_str(fdt, fdt_len, "sram@8000000"));
    CHECK(blob_contains_str(fdt, fdt_len, "mmio-sram"));
    free(fdt);

    ocriscv_destroy(vm);
    return 0;
}

/* 4. 4-level Sv48 & 5-level Sv57 virtual memory fetch/load/store under JIT + Sstc stimecmp */
static int test_sv48_sv57_and_sstc_jit(void) {
    const uint64_t ram_base = 0x80000000ULL;
    ocriscv_machine_t *vm = ocriscv_create(ram_base, 4ULL << 20, 1U);
    CHECK(vm != NULL);
    CHECK(ocriscv_set_cpu_profile(vm, "max"));

    /* Place S-mode test code at PA = 0x80010000 and data page at PA = 0x80011000:
     *   Code at VA_CODE:
     *     ld   a1, 0(a2)                 # load magic from VA_DATA
     *     addi a1, a1, 0x22
     *     sd   a1, 8(a2)                 # store to VA_DATA + 8
     *     csrrw x0, stimecmp(0x14D), a3  # program Sstc stimecmp = 0 -> raise STIP!
     *     csrr  a4, sip(0x144)           # observe STIP (bit 5)
     *     csrrw x0, stimecmp(0x14D), a5  # clear STIP with ~0ULL
     *     csrr  a6, sip(0x144)           # observe STIP cleared!
     *     li    a7, 8                    # SBI legacy shutdown -> OCRISCV_EXIT_SBI_ECALL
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
    CHECK(ocriscv_ram_write(vm, ram_base + 0x10000ULL, s_code, sizeof(s_code)));
    uint64_t magic_in = 0x1122334455667700ULL;
    CHECK(ocriscv_ram_write(vm, ram_base + 0x11000ULL, &magic_in, 8U));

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
        CHECK(ocriscv_ram_zero(vm, root_pa, 0x8000U));
        for (int lv = modes[mi].levels - 1; lv >= 1; --lv) {
            uint64_t tbl_pa = root_pa + (uint64_t)(modes[mi].levels - 1 - lv) * 0x1000ULL;
            uint64_t next_pa = tbl_pa + 0x1000ULL;
            uint64_t idx = (modes[mi].va_code >> (12 + lv * 9)) & 0x1FFULL;
            uint64_t pte = ((next_pa >> 12) << 10) | 0x01ULL; /* V=1 non-leaf */
            CHECK(ocriscv_ram_write(vm, tbl_pa + idx * 8ULL, &pte, 8U));
        }
        uint64_t leaf_tbl = root_pa + (uint64_t)(modes[mi].levels - 1) * 0x1000ULL;
        uint64_t idx_c = (modes[mi].va_code >> 12) & 0x1FFULL;
        uint64_t idx_d = (modes[mi].va_data >> 12) & 0x1FFULL;
        uint64_t pte_c = (((ram_base + 0x10000ULL) >> 12) << 10) | 0xCFULL; /* V|R|W|X|A|D */
        uint64_t pte_d = (((ram_base + 0x11000ULL) >> 12) << 10) | 0xC7ULL; /* V|R|W|A|D */
        CHECK(ocriscv_ram_write(vm, leaf_tbl + idx_c * 8ULL, &pte_c, 8U));
        CHECK(ocriscv_ram_write(vm, leaf_tbl + idx_d * 8ULL, &pte_d, 8U));

        uint64_t satp_val = (modes[mi].mode << 60) | (root_pa >> 12);
        CHECK(ocriscv_ram_write(vm, ram_base + 0x100ULL, &satp_val, 8U));
        CHECK(ocriscv_ram_write(vm, ram_base + 0x108ULL, &modes[mi].va_code, 8U));
        uint64_t zero64 = 0ULL;
        CHECK(ocriscv_ram_write(vm, ram_base + 0x11008ULL, &zero64, 8U));

        ocriscv_boot_supervisor(vm, 0U, ram_base, 0ULL);
        ocriscv_set_privilege(vm, 0U, 3);
        ocriscv_set_host_sbi_enabled(vm, true);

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
        CHECK(ocriscv_ram_write(vm, ram_base, boot_tramp, sizeof(boot_tramp)));
        ocriscv_set_reg(vm, 0U, 5U, ram_base);           /* t0 = 0x80000000ULL */
        ocriscv_set_reg(vm, 0U, 12U, modes[mi].va_data); /* a2 = va_data */
        ocriscv_set_reg(vm, 0U, 13U, 0ULL);              /* a3 = 0 (arm stimecmp <= mtime) */
        ocriscv_set_reg(vm, 0U, 15U, ~0ULL);             /* a5 = ~0ULL (disarm stimecmp) */

        ocriscv_clint_t clint;
        memset(&clint, 0, sizeof(clint));
        clint.mtime = 100ULL;
        clint.mtimecmp = ~0ULL;
        clint.stimecmp = ~0ULL;
        ocriscv_slice_result_t sr;
        int rc = ocriscv_run_slice(vm, 0U, 64, &clint, &sr);
        CHECK(rc == OCRISCV_EXIT_SBI_ECALL);

        uint64_t stored = 0ULL;
        CHECK(ocriscv_ram_read(vm, ram_base + 0x11008ULL, &stored, 8U));
        CHECK(stored == (magic_in + 0x22ULL));
        /* Sstc verification: a4 saw STIP (1<<5), a6 saw STIP cleared (0)! */
        CHECK((ocriscv_get_reg(vm, 0U, 14U) & (1ULL << 5)) != 0ULL);
        CHECK((ocriscv_get_reg(vm, 0U, 16U) & (1ULL << 5)) == 0ULL);
    }

    ocriscv_destroy(vm);
    return 0;
}

/* 5. Multi-slot physical memory (BootROM + TCM SRAM + DDR) & minimal-mcu XIP + SMC + RO trap */
static int test_minimal_mcu_bootrom_sram(void) {
    const ocriscv_board_desc_t *bd = ocriscv_board_find("minimal-mcu");
    CHECK(bd != NULL && bd->reset_vector == 0x00010000ULL && bd->aux_mem_count == 2U);

    ocriscv_machine_t *vm = ocriscv_create(bd->ram_base, bd->default_ram_size, bd->default_harts);
    CHECK(vm != NULL);
    CHECK(ocriscv_board_apply_machine(bd, vm, NULL));
    CHECK(ocriscv_machine_memory_region_count(vm) == 2U);

    /* Reject overlapping memory regions */
    CHECK(!ocriscv_machine_add_memory_region(vm, 0x08000000ULL, 0x1000ULL, false, "dup"));
    CHECK(!ocriscv_machine_add_memory_region(vm, 0x80000000ULL, 0x1000ULL, false, "ddr-overlap"));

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
    CHECK(ocriscv_ram_write(vm, 0x00010200ULL, trap_handler, sizeof(trap_handler)));

    uint32_t insn_li33 = enc_i(0x13, 10, 0, 0, 33);
    uint32_t insn_li88 = enc_i(0x13, 10, 0, 0, 88);
    uint32_t insn_ret  = enc_i(0x67, 0, 0, 1, 0);
    CHECK(ocriscv_ram_write(vm, 0x00010300ULL, &insn_li33, 4U));
    CHECK(ocriscv_ram_write(vm, 0x00010304ULL, &insn_ret,  4U));
    CHECK(ocriscv_ram_write(vm, 0x00010308ULL, &insn_li88, 4U));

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
    CHECK(ocriscv_ram_write(vm, 0x00010000ULL, rom_prog, sizeof(rom_prog)));
    ocriscv_reset(vm, 0U, bd->reset_vector);

    ocriscv_clint_t clint;
    memset(&clint, 0, sizeof(clint));
    clint.mtimecmp = ~0ULL;
    clint.stimecmp = ~0ULL;
    ocriscv_slice_result_t sr;
    int rc = ocriscv_run_slice(vm, 0U, 128, &clint, &sr);
    CHECK(rc == OCRISCV_EXIT_ECALL);

    CHECK(ocriscv_get_reg(vm, 0U, 9U) == 33ULL);               /* s1: first SRAM XIP call */
    CHECK(ocriscv_get_reg(vm, 0U, 18U) == 88ULL);              /* s2: post-SMC SRAM XIP call */
    CHECK(ocriscv_get_reg(vm, 0U, 19U) == 7ULL);               /* s3: RV_CAUSE_STORE_ACCESS_FAULT */
    CHECK(ocriscv_get_reg(vm, 0U, 20U) == 0x00010400ULL);      /* s4: faulting BootROM PA */

    /* Verify SRAM snapshot persistence across export/import */
    uint32_t sram_word = 0U;
    CHECK(ocriscv_ram_read(vm, 0x08000100ULL, &sram_word, 4U));
    CHECK(sram_word == 0x12345000U);

    size_t snap_len = 0U;
    uint8_t *snap = ocriscv_snapshot_export(vm, &snap_len);
    CHECK(snap != NULL && snap_len > 0U);
    CHECK(ocriscv_ram_zero(vm, 0x08000100ULL, 4U));
    CHECK(ocriscv_ram_read(vm, 0x08000100ULL, &sram_word, 4U) && sram_word == 0U);
    CHECK(ocriscv_snapshot_import(vm, snap, snap_len));
    free(snap);
    CHECK(ocriscv_ram_read(vm, 0x08000100ULL, &sram_word, 4U));
    CHECK(sram_word == 0x12345000U);

    ocriscv_destroy(vm);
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

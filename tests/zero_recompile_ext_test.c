/*
 * End-to-End Verification for Zero-Recompile Extensibility (`zero_recompile_ext_test.c`):
 *   1. Dynamic `.so`/`.dll` plugin loading (`ocriscv_plugin_load`) registering:
 *      - Custom CPU profile `"acme-x1"` (`mvendorid = 0xAC1E`)
 *      - Custom `compatible = "acme,xor-dma-v1"` peripheral driver
 *      - Custom RISC-V instruction (`custom-0` `0x0B`) & custom CSR (`0x808`)
 *   2. Reverse FDT v17 (`.dtb`) machine construction (`ocriscv_create_from_dtb`):
 *      - Heterogeneous 2-hart `/cpus` (`Hart 0` RV64GCV+Sv48, `Hart 1` RV64IMAC+Bare)
 *      - Multi-slot memory (`/memory@80000000` + `mmio-sram@8000000` + `mtd-rom@10000`)
 *      - Automatic `/soc/xor-dma@10024000` probing with custom FDT prop `acme,xor-key`
 *      - Guest RV64 JIT execution of custom op `0x0B`, custom CSR `0x808`, XOR-DMA to
 *        SRAM, PLIC IRQ 27 delivery, `.emit_fdt` round-trip & snapshot save/restore!
 *   3. External `.board` manifest loading (`ocriscv_board_find(path)` + `apply_devices`)
 *      and directory auto-discovery (`starfive-jh7110`, `spacemit-k1`).
 */
#include "ocriscv.h"

#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t enc_i(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, int32_t imm) {
    return (((uint32_t)imm & 0xFFFU) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
static uint32_t enc_s(uint32_t op, uint32_t f3, uint32_t rs1, uint32_t rs2, int32_t imm) {
    uint32_t u = (uint32_t)imm & 0xFFFU;
    return ((u >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((u & 0x1FU) << 7) | op;
}
static uint32_t enc_r(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t f7) {
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
static uint32_t enc_u(uint32_t op, uint32_t rd, uint32_t imm20) {
    return (imm20 << 12) | (rd << 7) | op;
}

/* Minimal self-contained FDT v17 blob writer to synthesize a realistic vendor SoC `.dtb` */
typedef struct {
    uint8_t sbuf[4096];
    size_t slen;
    char tbuf[1024];
    size_t tlen;
} test_fdt_t;

static void tf_be32(test_fdt_t *f, uint32_t v) {
    assert(f->slen + 4U <= sizeof(f->sbuf));
    f->sbuf[f->slen++] = (uint8_t)(v >> 24);
    f->sbuf[f->slen++] = (uint8_t)(v >> 16);
    f->sbuf[f->slen++] = (uint8_t)(v >> 8);
    f->sbuf[f->slen++] = (uint8_t)v;
}
static void tf_begin(test_fdt_t *f, const char *name) {
    tf_be32(f, 1U);
    size_t l = strlen(name) + 1U;
    assert(f->slen + l + 4U <= sizeof(f->sbuf));
    memcpy(f->sbuf + f->slen, name, l);
    f->slen += l;
    while ((f->slen & 3U) != 0U) f->sbuf[f->slen++] = 0U;
}
static void tf_end(test_fdt_t *f) { tf_be32(f, 2U); }
static uint32_t tf_str(test_fdt_t *f, const char *s) {
    size_t l = strlen(s) + 1U;
    uint32_t off = (uint32_t)f->tlen;
    assert(f->tlen + l <= sizeof(f->tbuf));
    memcpy(f->tbuf + f->tlen, s, l);
    f->tlen += l;
    return off;
}
static void tf_prop(test_fdt_t *f, const char *name, const void *data, size_t len) {
    uint32_t noff = tf_str(f, name);
    tf_be32(f, 3U);
    tf_be32(f, (uint32_t)len);
    tf_be32(f, noff);
    if (len > 0U) {
        assert(f->slen + len + 4U <= sizeof(f->sbuf));
        memcpy(f->sbuf + f->slen, data, len);
        f->slen += len;
        while ((f->slen & 3U) != 0U) f->sbuf[f->slen++] = 0U;
    }
}
static void tf_prop_str(test_fdt_t *f, const char *name, const char *val) {
    tf_prop(f, name, val, strlen(val) + 1U);
}
static void tf_prop_u32(test_fdt_t *f, const char *name, uint32_t v) {
    uint8_t b[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
    tf_prop(f, name, b, 4U);
}
static void tf_prop_reg64(test_fdt_t *f, uint64_t base, uint64_t size) {
    uint8_t b[16];
    uint32_t cells[4] = { (uint32_t)(base >> 32), (uint32_t)base, (uint32_t)(size >> 32), (uint32_t)size };
    for (int i = 0; i < 4; ++i) {
        b[i*4+0] = (uint8_t)(cells[i] >> 24);
        b[i*4+1] = (uint8_t)(cells[i] >> 16);
        b[i*4+2] = (uint8_t)(cells[i] >> 8);
        b[i*4+3] = (uint8_t)cells[i];
    }
    tf_prop(f, "reg", b, 16U);
}

static uint8_t *build_vendor_soc_dtb(size_t *out_len) {
    test_fdt_t f;
    memset(&f, 0, sizeof(f));
    tf_begin(&f, "");
    tf_prop_u32(&f, "#address-cells", 2U);
    tf_prop_u32(&f, "#size-cells", 2U);
    tf_prop_str(&f, "model", "ACME Zero-Recompile Heterogeneous SoC");

    tf_begin(&f, "chosen");
    tf_prop_str(&f, "bootargs", "console=ttyS0,115200 acme_npu=on");
    tf_end(&f);

    tf_begin(&f, "memory@80000000");
    tf_prop_str(&f, "device_type", "memory");
    tf_prop_reg64(&f, 0x80000000ULL, 16ULL * 1024ULL * 1024ULL);
    tf_end(&f);

    tf_begin(&f, "cpus");
    tf_prop_u32(&f, "#address-cells", 1U);
    tf_prop_u32(&f, "#size-cells", 0U);

    /* Hart 0: Application core with Sv48 + Zicond + real-world Linux DTB hint tags */
    tf_begin(&f, "cpu@0");
    tf_prop_str(&f, "device_type", "cpu");
    tf_prop_u32(&f, "reg", 0U);
    tf_prop_str(&f, "riscv,isa", "rv64imafdcv_zicsr_zifencei_zba_zbb_zicond_zihintpause_zicntr");
    tf_prop_str(&f, "mmu-type", "riscv,sv48");
    tf_end(&f);

    /* Hart 1: Embedded RT monitor core without FPU/Vector/MMU */
    tf_begin(&f, "cpu@1");
    tf_prop_str(&f, "device_type", "cpu");
    tf_prop_u32(&f, "reg", 1U);
    tf_prop_str(&f, "riscv,isa", "rv64imac_zicsr_zifencei");
    tf_prop_str(&f, "mmu-type", "riscv,none");
    tf_end(&f);
    tf_end(&f); /* /cpus */

    tf_begin(&f, "soc");
    tf_prop_u32(&f, "#address-cells", 2U);
    tf_prop_u32(&f, "#size-cells", 2U);
    tf_prop_str(&f, "compatible", "simple-bus");

    tf_begin(&f, "plic@c000000");
    tf_prop_str(&f, "compatible", "sifive,plic-1.0.0");
    tf_prop_reg64(&f, 0x0C000000ULL, 0x04000000ULL);
    tf_end(&f);

    tf_begin(&f, "clint@2000000");
    tf_prop_str(&f, "compatible", "riscv,clint0");
    tf_prop_reg64(&f, 0x02000000ULL, 0x00010000ULL);
    tf_end(&f);

    tf_begin(&f, "serial@10000000");
    tf_prop_str(&f, "compatible", "ns16550a");
    tf_prop_reg64(&f, 0x10000000ULL, 0x1000ULL);
    tf_end(&f);

    tf_begin(&f, "sram@8000000");
    tf_prop_str(&f, "compatible", "mmio-sram");
    tf_prop_str(&f, "label", "acme-sram");
    tf_prop_reg64(&f, 0x08000000ULL, 128ULL * 1024ULL);
    tf_end(&f);

    tf_begin(&f, "rom@10000");
    tf_prop_str(&f, "compatible", "mtd-rom");
    tf_prop_str(&f, "label", "acme-bootrom");
    tf_prop_reg64(&f, 0x00010000ULL, 64ULL * 1024ULL);
    tf_end(&f);

    /* Third-party plugin peripheral node with custom vendor FDT property! */
    tf_begin(&f, "xor-dma@10024000");
    const char compat_list[] = "acme,xor-dma-v2-backcompat\0acme,xor-dma-v1";
    tf_prop(&f, "compatible", compat_list, sizeof(compat_list));
    tf_prop_reg64(&f, 0x10024000ULL, 0x1000ULL);
    tf_prop_u32(&f, "interrupts", 27U);
    tf_prop_u32(&f, "acme,xor-key", 0xCAFE1234U);
    tf_end(&f);

    tf_end(&f); /* /soc */
    tf_end(&f); /* / */
    tf_be32(&f, 9U); /* FDT_END */

    size_t off_mem = 40U;
    size_t off_struct = off_mem + 16U;
    size_t off_str = off_struct + f.slen;
    size_t total = (off_str + f.tlen + 7U) & ~7U;
    uint8_t *blob = (uint8_t *)calloc(1U, total);
    assert(blob != NULL);
    #define WB32(o, val) do { \
        uint32_t _x = (uint32_t)(val); \
        blob[(o)+0] = (uint8_t)(_x >> 24); blob[(o)+1] = (uint8_t)(_x >> 16); \
        blob[(o)+2] = (uint8_t)(_x >> 8);  blob[(o)+3] = (uint8_t)_x; \
    } while (0)
    WB32(0, 0xd00dfeedU);
    WB32(4, total);
    WB32(8, off_struct);
    WB32(12, off_str);
    WB32(16, off_mem);
    WB32(20, 17U);
    WB32(24, 16U);
    WB32(28, 0U);
    WB32(32, f.tlen);
    WB32(36, f.slen);
    memcpy(blob + off_struct, f.sbuf, f.slen);
    memcpy(blob + off_str, f.tbuf, f.tlen);
    #undef WB32
    *out_len = total;
    return blob;
}

static void run_guest_until_ecall(ocriscv_machine_t *m, uint32_t hart, int32_t max_steps) {
    ocriscv_clint_t cl;
    memset(&cl, 0, sizeof(cl));
    cl.mtimecmp = ~0ULL;
    cl.stimecmp = ~0ULL;
    cl.ticks_per_256_insns = 64;

    int32_t rem = max_steps;
    while (rem > 0) {
        ocriscv_slice_result_t sr;
        int rc = ocriscv_run_slice(m, hart, rem, &cl, &sr);
        rem -= (int32_t)sr.steps_executed;
        if (rc == OCRISCV_EXIT_MMIO_READ) {
            uint64_t val = 0ULL;
            bool ok = ocriscv_machine_mmio_read(m, sr.mmio_phys_addr, sr.mmio_width, &val);
            assert(ok);
            assert(!ocriscv_complete_mmio(m, hart, val, false, 0, 0));
        } else if (rc == OCRISCV_EXIT_MMIO_WRITE) {
            bool ok = ocriscv_machine_mmio_write(m, sr.mmio_phys_addr, sr.mmio_width, sr.mmio_write_val);
            assert(ok);
            assert(!ocriscv_complete_mmio(m, hart, 0, false, 0, 0));
        } else if (rc == OCRISCV_EXIT_ECALL) {
            return;
        } else {
            assert(rc == OCRISCV_EXIT_BUDGET);
        }
    }
    assert(!"guest did not reach ECALL within budget");
}

int main(int argc, char **argv) {
    assert(argc >= 2 && "usage: zero_recompile_ext_test <path-to-acme_plugin.so> [manifest_dir]");
    const char *plugin_path = argv[1];

    /* 1. Verify external `boards/<name>.board` auto-discovery works with zero C edits */
    const ocriscv_board_desc_t *jh = ocriscv_board_find("starfive-jh7110");
    const ocriscv_board_desc_t *k1 = ocriscv_board_find("spacemit-k1");
    assert(jh != NULL && jh->default_harts == 4U);
    assert(k1 != NULL && k1->default_harts == 2U);

    /* 2. Dynamically load standalone third-party plugin (.so) */
    assert(ocriscv_plugin_load(plugin_path, "seed=0x13572468"));
    assert(ocriscv_plugin_count() >= 1U);
    const ocriscv_cpu_profile_t *acme_cpu = ocriscv_find_cpu_profile("acme-x1");
    assert(acme_cpu != NULL && acme_cpu->isa.mvendorid == 0xAC1EULL && acme_cpu->isa.marchid == 0x2027ULL);

    /* 3. Reverse FDT (`DTB-as-Board`) zero-code instantiation + JIT guest execution */
    size_t dtb_len = 0U;
    uint8_t *dtb = build_vendor_soc_dtb(&dtb_len);
    ocriscv_dtb_board_info_t dinfo;
    assert(ocriscv_fdt_inspect_dtb(dtb, dtb_len, &dinfo));
    assert(dinfo.num_harts == 2U);
    assert(dinfo.ram_base == 0x80000000ULL && dinfo.ram_size == 16ULL * 1024ULL * 1024ULL);
    assert(dinfo.aux_mem_count == 2U);
    assert(strcmp(dinfo.bootargs, "console=ttyS0,115200 acme_npu=on") == 0);

    ocriscv_plic_t *plic = NULL;
    ocriscv_machine_t *vm = ocriscv_create_from_dtb(dtb, dtb_len, &plic, NULL);
    assert(vm != NULL && plic != NULL);

    /* Verify heterogeneous harts configured directly from DTB! */
    ocriscv_isa_config_t h0_isa, h1_isa;
    assert(ocriscv_get_hart_isa(vm, 0U, &h0_isa));
    assert(ocriscv_get_hart_isa(vm, 1U, &h1_isa));
    assert((h0_isa.ext_mask & OCRISCV_EXT_V) != 0ULL && (h0_isa.ext_mask & OCRISCV_EXT_ZICOND) != 0ULL);
    assert((h0_isa.mmu_modes & OCRISCV_MMU_SV48) != 0ULL);
    assert((h1_isa.ext_mask & OCRISCV_EXT_V) == 0ULL && (h1_isa.ext_mask & OCRISCV_EXT_F) == 0ULL);
    assert(h1_isa.mmu_modes == OCRISCV_MMU_BARE);

    /* Seed 16 bytes in DDR at 0x80002000 for plugin XOR-DMA -> SRAM at 0x08000100 */
    const uint32_t src_words[4] = { 0x11111111U, 0x22222222U, 0x33333333U, 0x44444444U };
    assert(ocriscv_ram_write(vm, 0x80002000ULL, src_words, sizeof(src_words)));

    /* Guest RV64 program executed under JIT on Hart 0:
     *   x5  = 0x10024000 (plugin MMIO base from DTB)
     *   x10 = lw 0(x5)   -> MAGIC ("ACME" = 0x41434D45)
     *   x11 = lw 4(x5)   -> KEY from DTB `acme,xor-key` (0xCAFE1234)
     *   x12 = csrr 0x808 -> plugin_seed (0x13572468)
     *   csrw 0x808, x11  -> update CSR 0x808 to 0xCAFE1234
     *   x13 = custom-0(x6=0x01020304, x7=0x00FF00FF) -> bswap32(0x01020304) ^ 0x00FF00FF ^ 0xCAFE1234
     *   Program XOR-DMA: SRC=0x80002000, DST=0x08000100 (SRAM!), LEN=16, CTRL=3 (START|IRQ_EN)
     *   x14 = lw 0(0x08000100) (JIT fast SoftMMU load from SRAM!)
     *   ecall
     */
    const uint32_t prog[] = {
        enc_u(0x37, 5, 0x10024U),                       /* lui  x5, 0x10024 (0x10024000) */
        enc_i(0x03, 10, 2, 5, 0x00),                    /* lw   x10, 0x00(x5) -> MAGIC */
        enc_i(0x03, 11, 2, 5, 0x04),                    /* lw   x11, 0x04(x5) -> KEY */
        enc_i(0x73, 12, 2, 0, 0x808),                   /* csrrs x12, 0x808, x0 */
        enc_i(0x73,  0, 1, 11, 0x808),                  /* csrrw x0,  0x808, x11 */
        enc_r(0x0B, 13, 0, 6, 7, 0x00),                 /* custom-0 x13, x6, x7 */
        enc_s(0x23,  2, 5, 8, 0x08),                    /* sw   x8,  SRC_LO */
        enc_s(0x23,  2, 5, 0, 0x0C),                    /* sw   x0,  SRC_HI */
        enc_s(0x23,  2, 5, 9, 0x10),                    /* sw   x9,  DST_LO */
        enc_s(0x23,  2, 5, 0, 0x14),                    /* sw   x0,  DST_HI */
        enc_i(0x13, 15, 0, 0, 16),                      /* addi x15, x0, 16 */
        enc_s(0x23,  2, 5, 15, 0x18),                   /* sw   x15, LEN */
        enc_i(0x13, 15, 0, 0, 3),                       /* addi x15, x0, 3 (START|IRQ_EN) */
        enc_s(0x23,  2, 5, 15, 0x1C),                   /* sw   x15, CTRL */
        enc_i(0x03, 14, 6, 9, 0),                       /* lwu  x14, 0(x9) from SRAM! */
        0x00000073U,                                    /* ecall */
    };
    assert(ocriscv_ram_write(vm, 0x80000000ULL, prog, sizeof(prog)));
    ocriscv_reset(vm, 0U, 0x80000000ULL);
    ocriscv_set_jit_enabled(vm, true);
    ocriscv_set_reg(vm, 0U, 6U, 0x01020304ULL);
    ocriscv_set_reg(vm, 0U, 7U, 0x00FF00FFULL);
    ocriscv_set_reg(vm, 0U, 8U, 0x80002000ULL);
    ocriscv_set_reg(vm, 0U, 9U, 0x08000100ULL);

    run_guest_until_ecall(vm, 0U, 256);

    assert((uint32_t)ocriscv_get_reg(vm, 0U, 10U) == 0x41434D45U);
    assert((uint32_t)ocriscv_get_reg(vm, 0U, 11U) == 0xCAFE1234U);
    assert(ocriscv_get_reg(vm, 0U, 12U) == 0x13572468ULL);
    uint64_t expect_c0 = (uint64_t)0x04030201U ^ 0x00FF00FFULL ^ 0xFFFFFFFFCAFE1234ULL;
    assert(ocriscv_get_reg(vm, 0U, 13U) == expect_c0);
    assert(ocriscv_get_reg(vm, 0U, 14U) == (uint64_t)(0x11111111U ^ 0xCAFE1234U));
    assert(ocriscv_plic_is_irq_pending(plic, 27));

    /* Verify plugin `.emit_fdt` and `.save_state`/`.load_state` round-trip */
    ocriscv_fdt_config_t fcfg;
    memset(&fcfg, 0, sizeof(fcfg));
    fcfg.ram_base = 0x80000000ULL;
    fcfg.ram_size = 16ULL * 1024ULL * 1024ULL;
    fcfg.num_harts = 2U;
    size_t emitted_len = 0U;
    uint8_t *emitted_dtb = ocriscv_fdt_build_for_machine(vm, &fcfg, &emitted_len);
    assert(emitted_dtb != NULL && emitted_len > 64U);
    bool saw_compat = false;
    for (size_t i = 0U; i + 15U < emitted_len; ++i) {
        if (memcmp(emitted_dtb + i, "acme,xor-dma-v1", 15U) == 0) { saw_compat = true; break; }
    }
    assert(saw_compat);
    free(emitted_dtb);

    size_t snap_len = 0U;
    uint8_t *snap = ocriscv_snapshot_export(vm, &snap_len);
    assert(snap != NULL && snap_len > 0U);
    /* Corrupt key via MMIO, restore snapshot, and confirm key + xfer_cnt restored! */
    assert(ocriscv_machine_mmio_write(vm, 0x10024004ULL, 4U, 0xDEADBEEFU));
    assert(ocriscv_snapshot_import(vm, snap, snap_len));
    uint64_t restored_key = 0ULL, restored_cnt = 0ULL;
    assert(ocriscv_machine_mmio_read(vm, 0x10024004ULL, 4U, &restored_key) && restored_key == 0xCAFE1234ULL);
    assert(ocriscv_machine_mmio_read(vm, 0x10024024ULL, 4U, &restored_cnt) && restored_cnt == 1ULL);
    free(snap);

    ocriscv_plic_destroy(plic);
    ocriscv_destroy(vm);
    free(dtb);

    /* 4. External `.board` manifest string/file zero-code instantiation */
    const char *manifest =
        "name = acme-custom-board\n"
        "description = Runtime-loaded ACME board manifest\n"
        "harts = 1\n"
        "cpu = acme-x1\n"
        "ram_base = 0x80000000\n"
        "ram_size = 8M\n"
        "sram = fast-sram@0x08000000:64K\n"
        "device = acme,xor-dma-v1@0x10028000:0x1000:irq=29:key=0x55AA33CC\n";
    const char *bname = NULL;
    assert(ocriscv_load_board_manifest(manifest, &bname) && bname != NULL);
    const ocriscv_board_desc_t *cbd = ocriscv_board_find("acme-custom-board");
    assert(cbd != NULL);

    ocriscv_machine_t *vm2 = ocriscv_create(cbd->ram_base, cbd->default_ram_size, cbd->default_harts);
    ocriscv_plic_t *plic2 = ocriscv_plic_create(1);
    assert(vm2 != NULL && plic2 != NULL);
    assert(ocriscv_board_apply_machine(cbd, vm2, NULL));
    assert(ocriscv_notify_machine_init(vm2, plic2));
    assert(ocriscv_board_apply_devices(cbd, vm2, plic2));

    assert(ocriscv_read_csr_debug(vm2, 0U, 0xF11U) == 0xAC1EULL); /* mvendorid from plugin CPU profile! */
    uint64_t mm_magic = 0ULL, mm_key = 0ULL;
    assert(ocriscv_machine_mmio_read(vm2, 0x10028000ULL, 4U, &mm_magic) && mm_magic == 0x41434D45ULL);
    assert(ocriscv_machine_mmio_read(vm2, 0x10028004ULL, 4U, &mm_key) && mm_key == 0x55AA33CCULL);

    ocriscv_plic_destroy(plic2);
    ocriscv_destroy(vm2);

    printf("ZERO_RECOMPILE_EXT_TEST_OK\n");
    return 0;
}

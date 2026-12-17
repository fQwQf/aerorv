#include "ocriscv.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t addi(unsigned rd, unsigned rs1, int imm) {
    return (((uint32_t)imm & 0xfffu) << 20) | (rs1 << 15) | (0u << 12) | (rd << 7) | 0x13u;
}
static uint32_t lui(unsigned rd, uint32_t imm20) {
    return (imm20 << 12) | (rd << 7) | 0x37u;
}
static uint32_t sw(unsigned rs2, unsigned rs1, int imm) {
    uint32_t u = (uint32_t)imm;
    return (((u >> 5) & 0x7fu) << 25) | (rs2 << 20) | (rs1 << 15) |
           (2u << 12) | ((u & 0x1fu) << 7) | 0x23u;
}
static uint32_t bne(unsigned rs1, unsigned rs2, int off) {
    uint32_t u = (uint32_t)off;
    return (((u >> 12) & 1u) << 31) | (((u >> 5) & 0x3fu) << 25) |
           (rs2 << 20) | (rs1 << 15) | (1u << 12) |
           (((u >> 1) & 0xfu) << 8) | (((u >> 11) & 1u) << 7) | 0x63u;
}

static uint32_t be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
static uint32_t csrrs(unsigned rd, unsigned csr, unsigned rs1) {
    return (csr << 20) | (rs1 << 15) | (2u << 12) | (rd << 7) | 0x73u;
}
static uint32_t srli(unsigned rd, unsigned rs1, unsigned sh) {
    return ((sh & 0x3fu) << 20) | (rs1 << 15) | (5u << 12) | (rd << 7) | 0x13u;
}
static uint32_t andi(unsigned rd, unsigned rs1, int imm) {
    return (((uint32_t)imm & 0xfffu) << 20) | (rs1 << 15) | (7u << 12) | (rd << 7) | 0x13u;
}

static int test_plic(void) {
    ocriscv_plic_t *p = ocriscv_plic_create(2);
    if (p == NULL || ocriscv_plic_num_harts(p) != 2 || ocriscv_plic_num_contexts(p) != 4 ||
        ocriscv_plic_state_version(p) != 1ULL) {
        fprintf(stderr, "plic: create/geometry failed\n");
        return 1;
    }
    /* priority source 5 = 3, source 6 = 7; enable ctx1 (hart0 S) bits 5|6; threshold 1 */
    ocriscv_plic_write32(p, 5ULL * 4ULL, 3U);
    ocriscv_plic_write32(p, 6ULL * 4ULL, 7U);
    ocriscv_plic_write32(p, 0x2080ULL, (1U << 5) | (1U << 6));
    ocriscv_plic_write32(p, 0x201000ULL, 1U);
    if (ocriscv_plic_read32(p, 5ULL * 4ULL) != 3U || ocriscv_plic_read32(p, 0x2080ULL) != ((1U << 5) | (1U << 6))) {
        fprintf(stderr, "plic: priority/enable readback failed\n");
        return 1;
    }
    ocriscv_plic_set_irq_level(p, 5, true);
    ocriscv_plic_set_irq_level(p, 6, true);
    if (!ocriscv_plic_is_irq_pending(p, 5) || !ocriscv_plic_is_irq_pending(p, 6) ||
        !ocriscv_plic_has_pending_for_context(p, 1)) {
        fprintf(stderr, "plic: pending state failed\n");
        return 1;
    }
    if ((ocriscv_plic_pending_mip_bits(p, 0) & OCRISCV_MIP_SEIP) == 0ULL ||
        ocriscv_plic_pending_mip_bits(p, 0) != OCRISCV_MIP_SEIP) {
        fprintf(stderr, "plic: ctx1 SEIP mapping failed (%llx)\n",
                (unsigned long long)ocriscv_plic_pending_mip_bits(p, 0));
        return 1;
    }
    if (ocriscv_plic_pending_mip_bits(p, 1) != 0ULL) {
        fprintf(stderr, "plic: hart1 should not see hart0 pending\n");
        return 1;
    }
    uint32_t claim = ocriscv_plic_read32(p, 0x201004ULL);
    if (claim != 6U) {
        fprintf(stderr, "plic: priority arbitration claim=%u expected 6\n", claim);
        return 1;
    }
    if (ocriscv_plic_is_irq_pending(p, 6) || !ocriscv_plic_is_irq_pending(p, 5)) {
        fprintf(stderr, "plic: claim did not clear only claimed source\n");
        return 1;
    }
    /* complete source 6 while level is high -> re-assert pending */
    ocriscv_plic_write32(p, 0x201004ULL, 6U);
    if (!ocriscv_plic_is_irq_pending(p, 6)) {
        fprintf(stderr, "plic: level-triggered complete did not re-assert\n");
        return 1;
    }
    /* unsigned priority compare: source 4 priority 0xffffffff beats source 5 (3) */
    ocriscv_plic_write32(p, 4ULL * 4ULL, 0xffffffffU);
    ocriscv_plic_write32(p, 0x2080ULL, (1U << 4) | (1U << 5) | (1U << 6));
    ocriscv_plic_set_irq_level(p, 4, true);
    if (ocriscv_plic_read32(p, 0x201004ULL) != 4U) {
        fprintf(stderr, "plic: unsigned priority compare failed\n");
        return 1;
    }
    /* byte/halfword MMIO merge + read extraction */
    ocriscv_plic_write8(p, 7ULL * 4ULL + 1ULL, 0x12U);
    ocriscv_plic_write8(p, 7ULL * 4ULL + 3ULL, 0x34U);
    if ((ocriscv_plic_read32(p, 7ULL * 4ULL) & 0xffff0000U) != 0x34000000U &&
        (ocriscv_plic_read32(p, 7ULL * 4ULL) & 0xffff0000U) != 0x34000000U) {
        fprintf(stderr, "plic: byte write merge failed\n");
        return 1;
    }
    uint32_t pri7 = ocriscv_plic_read32(p, 7ULL * 4ULL);
    if ((pri7 >> 8 & 0xffU) != 0x12U || (pri7 >> 24 & 0xffU) != 0x34U) {
        fprintf(stderr, "plic: byte lanes wrong %08x\n", pri7);
        return 1;
    }
    if ((ocriscv_plic_read16(p, 7ULL * 4ULL) & 0xff00U) != 0x1200U) {
        fprintf(stderr, "plic: read16 extraction failed\n");
        return 1;
    }
    /* export/import/reset */
    uint32_t pri[64]; uint64_t en[16]; uint32_t th[16];
    uint64_t lev = 0, pend = 0, clm = 0;
    ocriscv_plic_export_state(p, pri, en, th, &lev, &pend, &clm);
    uint64_t before_ver = ocriscv_plic_state_version(p);
    ocriscv_plic_reset(p);
    if (ocriscv_plic_state_version(p) <= before_ver || ocriscv_plic_is_irq_pending(p, 5) ||
        ocriscv_plic_read32(p, 5ULL * 4ULL) != 0U) {
        fprintf(stderr, "plic: reset failed\n");
        return 1;
    }
    ocriscv_plic_import_state(p, pri, en, th, lev, pend, clm);
    if (ocriscv_plic_read32(p, 5ULL * 4ULL) != 3U || ocriscv_plic_read32(p, 0x2080ULL) !=
        ((1U << 4) | (1U << 5) | (1U << 6)) || !ocriscv_plic_is_irq_pending(p, 5)) {
        fprintf(stderr, "plic: import restore failed\n");
        return 1;
    }
    ocriscv_plic_destroy(p);
    return 0;
}

static int test_fdt(void) {
    ocriscv_fdt_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.ram_base = 0x80000000ULL;
    cfg.ram_size = 128ULL << 20;
    cfg.initrd_start = 0x88000000ULL;
    cfg.initrd_end = 0x89000000ULL;
    cfg.bootargs = "console=ttyS0 root=/dev/vda";
    cfg.virtio_blk_count = 2;
    cfg.num_harts = 4;
    cfg.flags = OCRISCV_FDT_VIRTIO_NET | OCRISCV_FDT_VIRTIO_CONSOLE | OCRISCV_FDT_VIRTIO_INPUT |
                OCRISCV_FDT_VIRTIO_GPU | OCRISCV_FDT_GFX_ACCEL | OCRISCV_FDT_OC_BRIDGE |
                OCRISCV_FDT_VIRTIO_SCSI | OCRISCV_FDT_VIRTIO_SOUND | OCRISCV_FDT_ISA_SB16 |
                OCRISCV_FDT_PFLASH | OCRISCV_FDT_FW_CFG | OCRISCV_FDT_GOLDFISH_RTC | OCRISCV_FDT_PCI_ECAM;
    cfg.framebuffer_base = 0x70000000ULL;
    cfg.framebuffer_width = 1024;
    cfg.framebuffer_height = 768;
    static const uint8_t seed[64] = { 1, 2, 3, 4, 5 };
    cfg.rng_seed = seed;
    size_t len = 0;
    uint8_t *b = ocriscv_fdt_build(&cfg, &len);
    if (b == NULL || len < 40U || (len & 7U) != 0U || be32(b) != 0xd00dfeedU) {
        fprintf(stderr, "fdt: invalid header/build\n");
        free(b);
        return 1;
    }
    uint32_t total = be32(b + 4), off_struct = be32(b + 8), off_strings = be32(b + 12);
    uint32_t off_mem = be32(b + 16), ver = be32(b + 20), last = be32(b + 24);
    uint32_t strsz = be32(b + 32), structsz = be32(b + 36);
    if (total != len || off_mem != 40U || off_struct != 56U || ver != 17U || last != 16U ||
        off_strings != off_struct + structsz || off_strings + strsz > len) {
        fprintf(stderr, "fdt: header fields wrong total=%u len=%zu\n", total, len);
        free(b);
        return 1;
    }
    /* minimal structure scan: count nodes and find required property strings */
    size_t nodes = 0;
    int depth = 0;
    uint32_t p = off_struct;
    uint32_t end = off_struct + structsz;
    int saw_cboz = 0, saw_isa = 0, saw_pci = 0, saw_seed = 0, saw_mem = 0;
    while (p + 4U <= end) {
        uint32_t tok = be32(b + p);
        p += 4U;
        if (tok == 1U) {
            nodes++;
            depth++;
            const char *nm = (const char *)(b + p);
            size_t nlen = 0U;
            while (p + nlen < end && b[p + nlen] != 0U) nlen++;
            if (strcmp(nm, "memory@80000000") == 0) saw_mem = 1;
            p = (uint32_t)((p + nlen + 1U + 3U) & ~3U);
        } else if (tok == 2U) {
            depth--;
        } else if (tok == 3U) {
            if (p + 8U > end) { free(b); return 1; }
            uint32_t plen = be32(b + p);
            uint32_t noff = be32(b + p + 4U);
            p += 8U;
            if (noff < strsz) {
                const char *name = (const char *)(b + off_strings + noff);
                if (strcmp(name, "riscv,cboz-block-size") == 0 && plen == 4U && p + 4U <= end &&
                    be32(b + p) == 64U) saw_cboz = 1;
                if (strcmp(name, "riscv,isa") == 0) saw_isa = 1;
                if (strcmp(name, "rng-seed") == 0 && plen == 64U && p + 64U <= end &&
                    memcmp(b + p, seed, 64U) == 0) saw_seed = 1;
            }
            p += plen;
            p = (p + 3U) & ~3U;
            if (p > end) { free(b); return 1; }
        } else if (tok == 9U) {
            break;
        } else if (tok == 4U) {
            continue;
        } else {
            fprintf(stderr, "fdt: unknown token %u at %u\n", tok, p - 4U);
            free(b);
            return 1;
        }
    }
    const char *pci_name = "pci@30000000";
    for (size_t i = 0; i + strlen(pci_name) < len; ++i) {
        if (memcmp(b + i, pci_name, strlen(pci_name)) == 0) { saw_pci = 1; break; }
    }
    if (depth != 0 || nodes < 18 || !saw_cboz || !saw_isa || !saw_seed || !saw_mem || !saw_pci) {
        fprintf(stderr, "fdt: structure missing nodes=%zu depth=%d cboz=%d isa=%d seed=%d mem=%d pci=%d\n",
                nodes, depth, saw_cboz, saw_isa, saw_seed, saw_mem, saw_pci);
        free(b);
        return 1;
    }
    free(b);
    return 0;
}

typedef struct { char buf[64]; size_t len; } uart_sink_t;
static void capture_uart(void *user, uint8_t ch) {
    uart_sink_t *s = (uart_sink_t *)user;
    if (s->len < sizeof(s->buf)) s->buf[s->len++] = (char)ch;
}

static int test_control_loop(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    if (m == NULL) return 1;
    uart_sink_t sink; memset(&sink, 0, sizeof(sink));
    ocriscv_control_options_t opts;
    memset(&opts, 0, sizeof(opts));
    opts.uart_base = 0x10000000ULL;
    opts.plic_base = OCRISCV_PLIC_BASE_ADDR;
    opts.max_steps = 1000000;
    opts.enable_uart = true;
    opts.enable_plic = true;
    opts.uart_tx = capture_uart;
    opts.uart_user = &sink;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &opts);
    if (ctl == NULL) { ocriscv_destroy(m); return 1; }
    /* Guest: print 'K' to UART, then read MIP bit 11 (MEIP), reduce to a0, ecall. */
    uint32_t prog[] = {
        lui(7, 0x10000u),
        addi(8, 0, 'K'),
        sw(8, 7, 0),
        csrrs(10, 0x344U, 0),
        srli(10, 10, 11),
        andi(10, 10, 1),
        0x00000073u
    };
    if (!ocriscv_ram_write(m, base, prog, sizeof(prog))) {
        ocriscv_control_destroy(ctl); ocriscv_destroy(m); return 1;
    }
    ocriscv_control_reset(ctl, base);
    /* Configure internal PLIC source 5 for hart0 M context and raise it. */
    ocriscv_plic_t *p = ocriscv_control_plic(ctl);
    ocriscv_plic_write32(p, 5ULL * 4ULL, 1U);          /* priority */
    ocriscv_plic_write32(p, 0x2000ULL, 1U << 5);       /* enable ctx0 */
    ocriscv_plic_write32(p, 0x200000ULL, 0U);          /* threshold */
    ocriscv_plic_set_irq_level(p, 5, true);
    ocriscv_control_result_t res;
    int rc = ocriscv_control_run(ctl, &res);
    if (rc != 1 || res.exit_code != 1) {
        fprintf(stderr, "control: PLIC MIP dispatch failed rc=%d exit=%d steps=%lld\n",
                rc, res.exit_code, (long long)res.steps_executed);
        ocriscv_control_destroy(ctl); ocriscv_destroy(m); return 1;
    }
    if (sink.len != 1U || sink.buf[0] != 'K') {
        fprintf(stderr, "control: UART capture failed len=%zu\n", sink.len);
        ocriscv_control_destroy(ctl); ocriscv_destroy(m); return 1;
    }
    ocriscv_control_destroy(ctl);
    ocriscv_destroy(m);
    return 0;
}

int main(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    if (m == NULL) {
        fprintf(stderr, "core_api_test: create failed\n");
        return 1;
    }
    uint32_t prog[] = {
        addi(5, 0, 100),     /* x5 = 100 */
        addi(6, 0, 0),       /* x6 = 0 */
        addi(6, 6, 1),       /* loop: x6++ */
        addi(5, 5, -1),      /* x5-- */
        bne(5, 0, -8),       /* bne x5,x0,loop (pc-8 = addi x6) */
        addi(10, 0, 7),      /* a0 = 7 */
        0x00000073u,         /* ecall */
        lui(7, 0x10000u),    /* x7 = 0x10000000 UART THR */
        addi(8, 0, 'A'),
        sw(8, 7, 0),         /* store -> MMIO exit */
    };
    if (!ocriscv_ram_write(m, base, prog, sizeof(prog))) {
        fprintf(stderr, "core_api_test: ram write failed\n");
        return 1;
    }
    uint32_t check = 0;
    if (!ocriscv_ram_read(m, base + 4U, &check, sizeof(check)) || check != prog[1]) {
        fprintf(stderr, "core_api_test: ram readback failed\n");
        return 1;
    }
    ocriscv_reset(m, 0U, base);
    ocriscv_slice_result_t res;
    int64_t steps = 0;
    int rc = 0;
    for (int i = 0; i < 1000; ++i) {
        rc = ocriscv_run_slice(m, 0U, 256, NULL, &res);
        steps += res.steps_executed;
        if (rc == OCRISCV_EXIT_ECALL) break;
        if (rc != OCRISCV_EXIT_BUDGET) {
            fprintf(stderr, "core_api_test: unexpected exit %d at steps=%lld\n", rc, (long long)steps);
            return 1;
        }
    }
    if (rc != OCRISCV_EXIT_ECALL || ocriscv_get_reg(m, 0U, 6U) != 100U ||
        ocriscv_get_reg(m, 0U, 10U) != 7U) {
        fprintf(stderr, "core_api_test: loop/ecall failed rc=%d x6=%llu a0=%llu\n",
                rc, (unsigned long long)ocriscv_get_reg(m, 0U, 6U),
                (unsigned long long)ocriscv_get_reg(m, 0U, 10U));
        return 1;
    }
    ocriscv_reset(m, 0U, base + 7U * 4U);
    bool saw_mmio = false;
    for (int i = 0; i < 100; ++i) {
        rc = ocriscv_run_slice(m, 0U, 32, NULL, &res);
        if (rc == OCRISCV_EXIT_MMIO_WRITE) {
            if (res.mmio_phys_addr != 0x10000000ULL || (res.mmio_write_val & 0xffU) != 'A') {
                fprintf(stderr, "core_api_test: bad MMIO write %llx %llu\n",
                        (unsigned long long)res.mmio_phys_addr,
                        (unsigned long long)res.mmio_write_val);
                return 1;
            }
            saw_mmio = true;
            if (ocriscv_complete_mmio(m, 0U, 0ULL, false, 0ULL, 0ULL)) {
                fprintf(stderr, "core_api_test: complete_mmio reported unhandled trap\n");
                return 1;
            }
            continue;
        }
        if (rc == OCRISCV_EXIT_BUDGET) continue;
        break;
    }
    if (!saw_mmio) {
        fprintf(stderr, "core_api_test: MMIO exit not observed\n");
        return 1;
    }
    ocriscv_destroy(m);
    if (test_plic() != 0 || test_fdt() != 0 || test_control_loop() != 0) {
        return 1;
    }
    printf("CORE_API_TEST_OK\n");
    return 0;
}

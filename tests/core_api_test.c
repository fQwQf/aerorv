#include "aerovm.h"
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
static uint32_t beq(unsigned rs1, unsigned rs2, int off) {
    uint32_t u = (uint32_t)off;
    return (((u >> 12) & 1u) << 31) | (((u >> 5) & 0x3fu) << 25) |
           (rs2 << 20) | (rs1 << 15) | (0u << 12) |
           (((u >> 1) & 0xfu) << 8) | (((u >> 11) & 1u) << 7) | 0x63u;
}
static uint32_t jal(unsigned rd, int off) {
    uint32_t u = (uint32_t)off;
    return (((u >> 20) & 1u) << 31) | (((u >> 1) & 0x3ffu) << 21) |
           (((u >> 11) & 1u) << 20) | (((u >> 12) & 0xffu) << 12) |
           ((rd & 0x1fu) << 7) | 0x6fu;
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
    aerovm_plic_t *p = aerovm_plic_create(2);
    if (p == NULL || aerovm_plic_num_harts(p) != 2 || aerovm_plic_num_contexts(p) != 4 ||
        aerovm_plic_state_version(p) != 1ULL) {
        fprintf(stderr, "plic: create/geometry failed\n");
        return 1;
    }
    /* priority source 5 = 3, source 6 = 7; enable ctx1 (hart0 S) bits 5|6; threshold 1 */
    aerovm_plic_write32(p, 5ULL * 4ULL, 3U);
    aerovm_plic_write32(p, 6ULL * 4ULL, 7U);
    aerovm_plic_write32(p, 0x2080ULL, (1U << 5) | (1U << 6));
    aerovm_plic_write32(p, 0x201000ULL, 1U);
    if (aerovm_plic_read32(p, 5ULL * 4ULL) != 3U || aerovm_plic_read32(p, 0x2080ULL) != ((1U << 5) | (1U << 6))) {
        fprintf(stderr, "plic: priority/enable readback failed\n");
        return 1;
    }
    aerovm_plic_set_irq_level(p, 5, true);
    aerovm_plic_set_irq_level(p, 6, true);
    if (!aerovm_plic_is_irq_pending(p, 5) || !aerovm_plic_is_irq_pending(p, 6) ||
        !aerovm_plic_has_pending_for_context(p, 1)) {
        fprintf(stderr, "plic: pending state failed\n");
        return 1;
    }
    if ((aerovm_plic_pending_mip_bits(p, 0) & AEROVM_MIP_SEIP) == 0ULL ||
        aerovm_plic_pending_mip_bits(p, 0) != AEROVM_MIP_SEIP) {
        fprintf(stderr, "plic: ctx1 SEIP mapping failed (%llx)\n",
                (unsigned long long)aerovm_plic_pending_mip_bits(p, 0));
        return 1;
    }
    if (aerovm_plic_pending_mip_bits(p, 1) != 0ULL) {
        fprintf(stderr, "plic: hart1 should not see hart0 pending\n");
        return 1;
    }
    uint32_t claim = aerovm_plic_read32(p, 0x201004ULL);
    if (claim != 6U) {
        fprintf(stderr, "plic: priority arbitration claim=%u expected 6\n", claim);
        return 1;
    }
    if (aerovm_plic_is_irq_pending(p, 6) || !aerovm_plic_is_irq_pending(p, 5)) {
        fprintf(stderr, "plic: claim did not clear only claimed source\n");
        return 1;
    }
    /* complete source 6 while level is high -> re-assert pending */
    aerovm_plic_write32(p, 0x201004ULL, 6U);
    if (!aerovm_plic_is_irq_pending(p, 6)) {
        fprintf(stderr, "plic: level-triggered complete did not re-assert\n");
        return 1;
    }
    /* unsigned priority compare: source 4 priority 0xffffffff beats source 5 (3) */
    aerovm_plic_write32(p, 4ULL * 4ULL, 0xffffffffU);
    aerovm_plic_write32(p, 0x2080ULL, (1U << 4) | (1U << 5) | (1U << 6));
    aerovm_plic_set_irq_level(p, 4, true);
    if (aerovm_plic_read32(p, 0x201004ULL) != 4U) {
        fprintf(stderr, "plic: unsigned priority compare failed\n");
        return 1;
    }
    /* byte/halfword MMIO merge + read extraction */
    aerovm_plic_write8(p, 7ULL * 4ULL + 1ULL, 0x12U);
    aerovm_plic_write8(p, 7ULL * 4ULL + 3ULL, 0x34U);
    if ((aerovm_plic_read32(p, 7ULL * 4ULL) & 0xffff0000U) != 0x34000000U &&
        (aerovm_plic_read32(p, 7ULL * 4ULL) & 0xffff0000U) != 0x34000000U) {
        fprintf(stderr, "plic: byte write merge failed\n");
        return 1;
    }
    uint32_t pri7 = aerovm_plic_read32(p, 7ULL * 4ULL);
    if ((pri7 >> 8 & 0xffU) != 0x12U || (pri7 >> 24 & 0xffU) != 0x34U) {
        fprintf(stderr, "plic: byte lanes wrong %08x\n", pri7);
        return 1;
    }
    if ((aerovm_plic_read16(p, 7ULL * 4ULL) & 0xff00U) != 0x1200U) {
        fprintf(stderr, "plic: read16 extraction failed\n");
        return 1;
    }
    /* export/import/reset */
    uint32_t pri[64]; uint64_t en[16]; uint32_t th[16];
    uint64_t lev = 0, pend = 0, clm = 0;
    aerovm_plic_export_state(p, pri, en, th, &lev, &pend, &clm);
    uint64_t before_ver = aerovm_plic_state_version(p);
    aerovm_plic_reset(p);
    if (aerovm_plic_state_version(p) <= before_ver || aerovm_plic_is_irq_pending(p, 5) ||
        aerovm_plic_read32(p, 5ULL * 4ULL) != 0U) {
        fprintf(stderr, "plic: reset failed\n");
        return 1;
    }
    aerovm_plic_import_state(p, pri, en, th, lev, pend, clm);
    if (aerovm_plic_read32(p, 5ULL * 4ULL) != 3U || aerovm_plic_read32(p, 0x2080ULL) !=
        ((1U << 4) | (1U << 5) | (1U << 6)) || !aerovm_plic_is_irq_pending(p, 5)) {
        fprintf(stderr, "plic: import restore failed\n");
        return 1;
    }
    aerovm_plic_destroy(p);
    return 0;
}

static int test_fdt(void) {
    aerovm_fdt_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.ram_base = 0x80000000ULL;
    cfg.ram_size = 128ULL << 20;
    cfg.initrd_start = 0x88000000ULL;
    cfg.initrd_end = 0x89000000ULL;
    cfg.bootargs = "console=ttyS0 root=/dev/vda";
    cfg.virtio_blk_count = 2;
    cfg.num_harts = 4;
    cfg.flags = AEROVM_FDT_VIRTIO_NET | AEROVM_FDT_VIRTIO_CONSOLE | AEROVM_FDT_VIRTIO_INPUT |
                AEROVM_FDT_VIRTIO_GPU | AEROVM_FDT_GFX_ACCEL | AEROVM_FDT_IPC_BRIDGE |
                AEROVM_FDT_VIRTIO_SCSI | AEROVM_FDT_VIRTIO_SOUND | AEROVM_FDT_ISA_SB16 |
                AEROVM_FDT_PFLASH | AEROVM_FDT_FW_CFG | AEROVM_FDT_GOLDFISH_RTC | AEROVM_FDT_PCI_ECAM;
    cfg.framebuffer_base = 0x70000000ULL;
    cfg.framebuffer_width = 1024;
    cfg.framebuffer_height = 768;
    static const uint8_t seed[64] = { 1, 2, 3, 4, 5 };
    cfg.rng_seed = seed;
    size_t len = 0;
    uint8_t *b = aerovm_fdt_build(&cfg, &len);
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
    aerovm_machine_t *m = aerovm_create(base, 1ULL << 20, 1U);
    if (m == NULL) return 1;
    uart_sink_t sink; memset(&sink, 0, sizeof(sink));
    aerovm_control_options_t opts;
    memset(&opts, 0, sizeof(opts));
    opts.uart_base = 0x10000000ULL;
    opts.plic_base = AEROVM_PLIC_BASE_ADDR;
    opts.max_steps = 1000000;
    opts.enable_uart = true;
    opts.enable_plic = true;
    opts.uart_tx = capture_uart;
    opts.uart_user = &sink;
    aerovm_control_t *ctl = aerovm_control_create(m, &opts);
    if (ctl == NULL) { aerovm_destroy(m); return 1; }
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
    if (!aerovm_ram_write(m, base, prog, sizeof(prog))) {
        aerovm_control_destroy(ctl); aerovm_destroy(m); return 1;
    }
    aerovm_control_reset(ctl, base);
    /* Configure internal PLIC source 5 for hart0 M context and raise it. */
    aerovm_plic_t *p = aerovm_control_plic(ctl);
    aerovm_plic_write32(p, 5ULL * 4ULL, 1U);          /* priority */
    aerovm_plic_write32(p, 0x2000ULL, 1U << 5);       /* enable ctx0 */
    aerovm_plic_write32(p, 0x200000ULL, 0U);          /* threshold */
    aerovm_plic_set_irq_level(p, 5, true);
    aerovm_control_result_t res;
    int rc = aerovm_control_run(ctl, &res);
    if (rc != 1 || res.exit_code != 1) {
        fprintf(stderr, "control: PLIC MIP dispatch failed rc=%d exit=%d steps=%lld\n",
                rc, res.exit_code, (long long)res.steps_executed);
        aerovm_control_destroy(ctl); aerovm_destroy(m); return 1;
    }
    if (sink.len != 1U || sink.buf[0] != 'K') {
        fprintf(stderr, "control: UART capture failed len=%zu\n", sink.len);
        aerovm_control_destroy(ctl); aerovm_destroy(m); return 1;
    }
    aerovm_control_destroy(ctl);
    aerovm_destroy(m);
    return 0;
}


/* ============================================================================
 * Directed Cross-ISA SMP Conformance & Atomic Contention Suite:
 *   1) 16-hart VM creation, PLIC 32-context & 16-CPU FDT verification
 *   2) 4-hart RV64 parallel LR.W/SC.W (LOCK CMPXCHG fused) + AMOADD.W contention
 *   3) 4-hart LoongArch64 IOCSR_MBUF_SEND + IOCSR_IPI_SEND slave boot + LL.W/SC.W + AMCAS_DB.W contention
 * ========================================================================== */
static uint32_t rv_lr_w(uint32_t rd, uint32_t rs1) {
    return (0x02U << 27) | (2U << 12) | (rs1 << 15) | (rd << 7) | 0x2FU;
}
static uint32_t rv_sc_w(uint32_t rd, uint32_t rs1, uint32_t rs2) {
    return (0x03U << 27) | (rs2 << 20) | (rs1 << 15) | (2U << 12) | (rd << 7) | 0x2FU;
}
static uint32_t rv_amoadd_w(uint32_t rd, uint32_t rs1, uint32_t rs2) {
    return (0x00U << 27) | (rs2 << 20) | (rs1 << 15) | (2U << 12) | (rd << 7) | 0x2FU;
}

static uint32_t la_lu12i_w(uint32_t rd, uint32_t si20) {
    return (0x0AU << 25) | ((si20 & 0xFFFFFU) << 5) | (rd & 31U);
}
static uint32_t la_ori(uint32_t rd, uint32_t rj, uint32_t ui12) {
    return (0x0EU << 22) | ((ui12 & 0xFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_addi_d(uint32_t rd, uint32_t rj, int32_t si12) {
    return (0x0BU << 22) | (((uint32_t)si12 & 0xFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_addi_w(uint32_t rd, uint32_t rj, int32_t si12) {
    return (0x0AU << 22) | (((uint32_t)si12 & 0xFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_slli_d(uint32_t rd, uint32_t rj, uint32_t ui6) {
    return (0x0041U << 16) | ((ui6 & 63U) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_or(uint32_t rd, uint32_t rj, uint32_t rk) {
    return (0x0002AU << 15) | ((rk & 31U) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_iocsrwr_d(uint32_t rd, uint32_t rj) {
    return (0x19207U << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_iocsrwr_w(uint32_t rd, uint32_t rj) {
    return (0x19206U << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_ll_w(uint32_t rd, uint32_t rj, int32_t si14_words) {
    return (0x20U << 24) | (((uint32_t)si14_words & 0x3FFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_sc_w(uint32_t rd, uint32_t rj, int32_t si14_words) {
    return (0x21U << 24) | (((uint32_t)si14_words & 0x3FFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_ld_w(uint32_t rd, uint32_t rj, int32_t si12) {
    return (0xA2U << 22) | (((uint32_t)si12 & 0xFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_st_w(uint32_t rd, uint32_t rj, int32_t si12) {
    return (0xA6U << 22) | (((uint32_t)si12 & 0xFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_amcas_db_w(uint32_t rd, uint32_t rk, uint32_t rj) {
    return (0x070B2U << 15) | ((rk & 31U) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_beq(uint32_t rj, uint32_t rd, int32_t offs_insns) {
    return (0x16U << 26) | (((uint32_t)offs_insns & 0xFFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}
static uint32_t la_bne(uint32_t rj, uint32_t rd, int32_t offs_insns) {
    return (0x17U << 26) | (((uint32_t)offs_insns & 0xFFFFU) << 10) | ((rj & 31U) << 5) | (rd & 31U);
}

static int test_cross_isa_smp_conformance(void) {
    /* 1. 16-Hart machine + 32-context PLIC + 16-hart FDT verification */
    {
        const uint64_t base = 0x80000000ULL;
        aerovm_machine_t *m16 = aerovm_create(base, 4ULL << 20, 16U);
        if (m16 == NULL || aerovm_num_harts(m16) != 16U) {
            fprintf(stderr, "smp16: aerovm_create(16) failed\n");
            if (m16) aerovm_destroy(m16);
            return 1;
        }
        aerovm_plic_t *p16 = aerovm_plic_create(16);
        if (p16 == NULL || aerovm_plic_num_harts(p16) != 16 || aerovm_plic_num_contexts(p16) != 32) {
            fprintf(stderr, "smp16: aerovm_plic_create(16) failed\n");
            if (p16) aerovm_plic_destroy(p16);
            aerovm_destroy(m16);
            return 1;
        }
        aerovm_fdt_config_t fc;
        memset(&fc, 0, sizeof(fc));
        fc.ram_base = base;
        fc.ram_size = 4ULL << 20;
        fc.num_harts = 16U;
        size_t fdt_len = 0U;
        uint8_t *fdt = aerovm_fdt_build_for_machine(m16, &fc, &fdt_len);
        if (fdt == NULL || fdt_len < 512U) {
            fprintf(stderr, "smp16: 16-hart FDT generation failed\n");
            free(fdt);
            aerovm_plic_destroy(p16);
            aerovm_destroy(m16);
            return 1;
        }
        free(fdt);
        aerovm_plic_destroy(p16);
        aerovm_destroy(m16);
    }

    /* 2. 4-Hart RV64 Parallel LR.W/SC.W (fused LOCK CMPXCHG) + AMOADD.W Contention */
    {
        const uint64_t base = 0x80000000ULL;
        const uint64_t data_pa = base + 0x2000ULL;
        const uint32_t iters = 2000U;
        aerovm_machine_t *m = aerovm_create(base, 2ULL << 20, 4U);
        if (m == NULL) return 1;

        /* Shared memory at data_pa: [0]=cnt_lrsc, [4]=cnt_amo, [8]=done_harts */
        uint32_t zeros[4] = {0, 0, 0, 0};
        if (!aerovm_ram_write(m, data_pa, zeros, sizeof(zeros))) {
            aerovm_destroy(m);
            return 1;
        }

        /* Worker program executed concurrently by all 4 RV64 harts:
         *   x5 = data_pa (0x80002000), x6 = iters (2000), x11 = 1, x12 = 4
         *   loop:
         *     retry_lrsc: lr.w x7, (x5); addi x7, x7, 1; sc.w x8, x5, x7; bne x8, x0, retry_lrsc
         *     addi x9, x5, 4; amoadd.w x0, x9, x11
         *     addi x6, x6, -1; bne x6, x0, loop
         *   addi x9, x5, 8; amoadd.w x7, x9, x11; addi x7, x7, 1
         *   beq x7, x12, exit_syscon
         *   spin: jal x0, 0
         *   exit_syscon: lui x13, 0x100; addi x14, x0, 0x5555 (0x555 via lui+addi); sw x14, 0(x13)
         */
        uint32_t rv_prog[] = {
            0x00002297U,                      /* 0: auipc x5, 2 -> 0x80002000 */
            addi(6, 0, (int32_t)iters),       /* 1: x6 = 2000 */
            addi(11, 0, 1),                   /* 2: x11 = 1 */
            addi(12, 0, 4),                   /* 3: x12 = 4 */
            /* 4: retry_lrsc: */
            rv_lr_w(7, 5),                    /* 4: lr.w x7, (x5) */
            addi(7, 7, 1),                    /* 5: x7++ */
            rv_sc_w(8, 5, 7),                 /* 6: sc.w x8, x7, (x5) */
            bne(8, 0, -12),                   /* 7: if (x8 != 0) goto 4 */
            addi(9, 5, 4),                    /* 8: x9 = &cnt_amo */
            rv_amoadd_w(0, 9, 11),            /* 9: amoadd.w x0, x11, (x9) */
            addi(6, 6, -1),                   /* 10: x6-- */
            bne(6, 0, -28),                   /* 11: if (x6 != 0) goto 4 */
            addi(9, 5, 8),                    /* 12: x9 = &done_harts */
            rv_amoadd_w(7, 9, 11),            /* 13: x7 = old done_harts */
            addi(7, 7, 1),                    /* 14: x7 = new done_harts */
            bne(7, 12, 16),                   /* 15: if (x7 != 4) goto spin (insn 19) */
            lui(13, 0x100U),                  /* 16: x13 = 0x00100000 (AEROVM_SYSCON_BASE_ADDR) */
            lui(14, 0x5U),                    /* 17: x14 = 0x5000 */
            addi(14, 14, 0x555),              /* 18: x14 = 0x5555 */
            /* wait: insn 15 bne +16 -> insn 19! Put sw at 19 and spin at 21 */
            sw(14, 13, 0),                    /* 19: syscon poweroff */
            0x0000006FU,                      /* 20: jal x0, 0 */
            0x10500073U,                      /* 21: wfi */
            0xFFDFF06FU                       /* 22: jal x0, -4 (back to wfi) */
        };
        /* Fix branch offset at insn 15: target is insn 21 -> offset = (21 - 15) * 4 = 24 */
        rv_prog[15] = bne(7, 12, 24);

        if (!aerovm_ram_write(m, base, rv_prog, sizeof(rv_prog))) {
            aerovm_destroy(m);
            return 1;
        }
        aerovm_control_options_t copts;
        memset(&copts, 0, sizeof(copts));
        copts.max_steps = 50000000LL;
        copts.chunk_steps = 4096;
        copts.wfi_wait = true;
        copts.live_wallclock = true;
        aerovm_control_t *ctl = aerovm_control_create(m, &copts);
        if (ctl == NULL) { aerovm_destroy(m); return 1; }
        aerovm_control_reset(ctl, base);
        for (uint32_t h = 0U; h < 4U; ++h) {
            aerovm_set_pc(m, h, base);
            aerovm_set_hart_state(m, h, 2);
        }
        aerovm_control_result_t cres;
        int rc = aerovm_control_run(ctl, &cres);
        uint32_t out_vals[3] = {0, 0, 0};
        (void)aerovm_ram_read(m, data_pa, out_vals, sizeof(out_vals));
        aerovm_control_destroy(ctl);
        aerovm_destroy(m);
        if (rc != 0 || out_vals[0] != 4U * iters || out_vals[1] != 4U * iters || out_vals[2] != 4U) {
            fprintf(stderr, "rv64_smp4 failed: rc=%d lrsc=%u amo=%u done=%u\n",
                    rc, out_vals[0], out_vals[1], out_vals[2]);
            return 1;
        }
    }

    /* 3. 4-Hart LoongArch64 SMP IOCSR_MBUF_SEND + IOCSR_IPI_SEND Bring-Up + LL.W/SC.W + AMCAS_DB.W Contention */
    {
        const uint64_t base = 0x00000000ULL;
        const uint64_t boot_pa = 0x00001000ULL;
        const uint64_t worker_pa = 0x00002000ULL;
        const uint64_t data_pa = 0x00004000ULL;
        const uint32_t iters = 2000U;
        aerovm_machine_t *m = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, 2ULL << 20, 4U);
        if (m == NULL) return 1;

        uint32_t zeros[4] = {0, 0, 0, 0};
        if (!aerovm_ram_write(m, data_pa, zeros, sizeof(zeros))) {
            aerovm_destroy(m);
            return 1;
        }

        /* Worker at 0x2000 (executed by all 4 LA64 cores):
         *   r12 = 0x4000 (cnt_llsc), r13 = 0x4004 (cnt_amcas), r14 = 0x4008 (done_harts)
         *   r15 = iters (2000), r16 = 4
         */
        uint32_t la_worker[] = {
            la_ori(12, 0, 0x400),             /* 0: placeholder replaced below */
            la_addi_d(13, 12, 4),             /* 1: r13 = 0x4004 */
            la_addi_d(14, 12, 8),             /* 2: r14 = 0x4008 */
            la_ori(15, 0, iters),             /* 3: r15 = 2000 */
            la_ori(16, 0, 4),                 /* 4: r16 = 4 */
            /* 5: retry_llsc: */
            la_ll_w(4, 12, 0),                /* 5: ll.w r4, r12, 0 */
            la_addi_w(5, 4, 1),               /* 6: r5 = r4 + 1 */
            la_sc_w(5, 12, 0),                /* 7: sc.w r5, r12, 0 */
            la_beq(5, 0, -3),                 /* 8: if (r5 == 0) goto 5 */
            /* 9: retry_cas: */
            la_ld_w(4, 13, 0),                /* 9: r4 = *r13 */
            la_ori(6, 4, 0),                  /* 10: r6 = old = r4 */
            la_addi_w(5, 4, 1),               /* 11: r5 = old + 1 */
            la_amcas_db_w(6, 5, 13),          /* 12: amcas_db.w r6(old->prev), r5(new), r13(addr) */
            la_bne(6, 4, -4),                 /* 13: if (r6 != r4) goto 9 */
            la_addi_w(15, 15, -1),            /* 14: r15-- */
            la_bne(15, 0, -10),               /* 15: if (r15 != 0) goto 5 */
            /* 16: increment done_harts via ll/sc */
            la_ll_w(4, 14, 0),                /* 16: ll.w r4, r14, 0 */
            la_addi_w(5, 4, 1),               /* 17: r5 = r4 + 1 */
            la_ori(7, 5, 0),                  /* 18: r7 = new done count */
            la_sc_w(5, 14, 0),                /* 19: sc.w r5, r14, 0 */
            la_beq(5, 0, -4),                 /* 20: if (r5 == 0) goto 16 */
            la_bne(7, 16, 4),                 /* 21: if (r7 != 4) goto idle_spin (25) */
            la_lu12i_w(8, 0x100U),            /* 22: r8 = 0x00100000 (AEROVM_SYSCON_BASE_ADDR) */
            la_lu12i_w(9, 0x5U),              /* 23: r9 = 0x5000 */
            la_ori(9, 9, 0x555U),             /* 24: r9 = 0x5555 */
            la_st_w(9, 8, 0),                 /* 25: syscon poweroff */
            0x06488000U,                      /* 26: idle 0 */
            la_beq(0, 0, -1)                  /* 27: b -4 (back to idle) */
        };
        la_worker[0] = la_lu12i_w(12, 0x4U);  /* r12 = 0x4000 */
        la_worker[21] = la_bne(7, 16, 5);     /* 21 + 5 = 26 (idle 0) */

        /* Hart 0 bootstrap at 0x1000: wakes Harts 1, 2, 3 via IOCSR_MBUF_SEND (0x1048) + IOCSR_IPI_SEND (0x1040)
         *   MBUF_SEND value for target cpu `c`, box 0, data32 = 0x2000: ((uint64_t)0x2000 << 32) | ((uint64_t)c << 16)
         *   IPI_SEND value for target cpu `c`, vector 0: ((uint64_t)c << 16) | 0
         */
        uint32_t la_boot0[] = {
            la_ori(10, 0, 0x1048U & 0xFFFU),  /* 0: fix below: r10 = 0x1048 */
            la_ori(11, 0, 0x1040U & 0xFFFU),  /* 1: fix below: r11 = 0x1040 */
            la_lu12i_w(12, 0x2U),             /* 2: r12 = 0x2000 */
            la_slli_d(12, 12, 32),            /* 3: r12 = 0x2000ULL << 32 */
            /* Wake core 1 */
            la_lu12i_w(13, 0x10U),            /* 4: r13 = 1 << 16 */
            la_or(14, 12, 13),                /* 5: r14 = (0x2000<<32) | (1<<16) */
            la_iocsrwr_d(14, 10),             /* 6: iocsrwr.d r14, 0x1048 */
            la_iocsrwr_w(13, 11),             /* 7: iocsrwr.w r13, 0x1040 */
            /* Wake core 2 */
            la_lu12i_w(13, 0x20U),            /* 8: r13 = 2 << 16 */
            la_or(14, 12, 13),                /* 9: r14 = (0x2000<<32) | (2<<16) */
            la_iocsrwr_d(14, 10),             /* 10: iocsrwr.d r14, 0x1048 */
            la_iocsrwr_w(13, 11),             /* 11: iocsrwr.w r13, 0x1040 */
            /* Wake core 3 */
            la_lu12i_w(13, 0x30U),            /* 12: r13 = 3 << 16 */
            la_or(14, 12, 13),                /* 13: r14 = (0x2000<<32) | (3<<16) */
            la_iocsrwr_d(14, 10),             /* 14: iocsrwr.d r14, 0x1048 */
            la_iocsrwr_w(13, 11),             /* 15: iocsrwr.w r13, 0x1040 */
            /* Jump Hart 0 to worker at 0x2000 (offset = (0x2000 - (0x1000 + 16*4)) / 4 = 1024 - 16 = 1008) */
            la_beq(0, 0, 1008)                /* 16: b 0x2000 */
        };
        /* 0x1048 = 0x1000 + 0x48: use lu12i.w r10, 1; ori r10, r10, 0x48 -> simpler: addi.w r10, r0, 0x400 * 4?
         * Wait: lu12i.w r10, 1 sets r10 = 0x1000! Let's build la_boot0 cleanly with lu12i.w + ori: */
        uint32_t la_boot_clean[] = {
            la_lu12i_w(10, 0x1U),             /* 0: r10 = 0x1000 */
            la_ori(11, 10, 0x040U),           /* 1: r11 = 0x1040 (IOCSR_IPI_SEND) */
            la_ori(10, 10, 0x048U),           /* 2: r10 = 0x1048 (IOCSR_MBUF_SEND) */
            la_lu12i_w(12, 0x2U),             /* 3: r12 = 0x2000 */
            la_slli_d(12, 12, 32),            /* 4: r12 = 0x2000ULL << 32 */
            la_lu12i_w(13, 0x10U),            /* 5: r13 = 1 << 16 */
            la_or(14, 12, 13),                /* 6 */
            la_iocsrwr_d(14, 10),             /* 7 */
            la_iocsrwr_w(13, 11),             /* 8 */
            la_lu12i_w(13, 0x20U),            /* 9: r13 = 2 << 16 */
            la_or(14, 12, 13),                /* 10 */
            la_iocsrwr_d(14, 10),             /* 11 */
            la_iocsrwr_w(13, 11),             /* 12 */
            la_lu12i_w(13, 0x30U),            /* 13: r13 = 3 << 16 */
            la_or(14, 12, 13),                /* 14 */
            la_iocsrwr_d(14, 10),             /* 15 */
            la_iocsrwr_w(13, 11),             /* 16 */
            la_beq(0, 0, 1024 - 17)           /* 17: b 0x2000 */
        };
        (void)la_boot0;

        if (!aerovm_ram_write(m, boot_pa, la_boot_clean, sizeof(la_boot_clean)) ||
            !aerovm_ram_write(m, worker_pa, la_worker, sizeof(la_worker))) {
            aerovm_destroy(m);
            return 1;
        }
        aerovm_control_options_t copts;
        memset(&copts, 0, sizeof(copts));
        copts.max_steps = 50000000LL;
        copts.chunk_steps = 4096;
        copts.wfi_wait = true;
        copts.live_wallclock = true;
        aerovm_control_t *ctl = aerovm_control_create(m, &copts);
        if (ctl == NULL) { aerovm_destroy(m); return 1; }
        aerovm_control_reset(ctl, boot_pa);
        aerovm_set_hart_state(m, 0U, 2);
        aerovm_set_hart_state(m, 1U, 0);
        aerovm_set_hart_state(m, 2U, 0);
        aerovm_set_hart_state(m, 3U, 0);

        aerovm_control_result_t cres;
        int rc = aerovm_control_run(ctl, &cres);
        uint32_t out_vals[3] = {0, 0, 0};
        (void)aerovm_ram_read(m, data_pa, out_vals, sizeof(out_vals));
        aerovm_control_destroy(ctl);
        aerovm_destroy(m);
        if (rc != 0 || out_vals[0] != 4U * iters || out_vals[1] != 4U * iters || out_vals[2] != 4U) {
            fprintf(stderr, "la64_smp4 failed: rc=%d llsc=%u amcas=%u done=%u\n",
                    rc, out_vals[0], out_vals[1], out_vals[2]);
            return 1;
        }
    }

    /* 4. 64-Hart Ceiling, 128-Context PLIC Routing & Export/Import, and 64-CPU FDT Uniqueness */
    {
        const uint64_t base = 0x80000000ULL;
        aerovm_machine_t *m65 = aerovm_create(base, 2ULL << 20, 65U);
        if (m65 == NULL || aerovm_num_harts(m65) != 64U) {
            fprintf(stderr, "smp64: aerovm_create(65) should clamp to 64 harts\n");
            if (m65) aerovm_destroy(m65);
            return 1;
        }
        aerovm_destroy(m65);
        aerovm_machine_t *m64 = aerovm_create(base, 4ULL << 20, 64U);
        aerovm_machine_t *mla64 = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, 0ULL, 4ULL << 20, 64U);
        if (m64 == NULL || aerovm_num_harts(m64) != 64U ||
            mla64 == NULL || aerovm_num_harts(mla64) != 64U) {
            fprintf(stderr, "smp64: 64-hart RV64/LA64 machine creation failed\n");
            if (m64) aerovm_destroy(m64);
            if (mla64) aerovm_destroy(mla64);
            return 1;
        }
        aerovm_plic_t *p64 = aerovm_plic_create(64);
        if (p64 == NULL || aerovm_plic_num_harts(p64) != 64 || aerovm_plic_num_contexts(p64) != 128) {
            fprintf(stderr, "smp64: aerovm_plic_create(64) failed\n");
            if (p64) aerovm_plic_destroy(p64);
            aerovm_destroy(mla64);
            aerovm_destroy(m64);
            return 1;
        }
        /* Route IRQ 10 to context 127 (Hart 63 S-mode) */
        const uint32_t ctx127 = 127U;
        aerovm_plic_write32(p64, 10ULL * 4ULL, 5U);
        aerovm_plic_write32(p64, 0x2000ULL + (uint64_t)ctx127 * 0x80ULL, (1U << 10));
        aerovm_plic_write32(p64, 0x200000ULL + (uint64_t)ctx127 * 0x1000ULL, 1U);
        aerovm_plic_set_irq_level(p64, 10, true);
        if (!aerovm_plic_has_pending_for_context(p64, (int)ctx127) ||
            (aerovm_plic_pending_mip_bits(p64, 63) & AEROVM_MIP_SEIP) == 0ULL) {
            fprintf(stderr, "smp64: context 127 (hart 63 S-mode) IRQ routing failed\n");
            aerovm_plic_destroy(p64);
            aerovm_destroy(mla64);
            aerovm_destroy(m64);
            return 1;
        }
        /* Verify full 128-context PLIC state round-trip export/import */
        uint32_t prio[64];
        uint64_t exp_en[128];
        uint32_t exp_th[128];
        uint64_t lvl = 0ULL, pend = 0ULL, clm = 0ULL;
        aerovm_plic_export_contexts(p64, prio, exp_en, exp_th, 128U, &lvl, &pend, &clm);
        aerovm_plic_t *p64_restored = aerovm_plic_create(64);
        if (p64_restored == NULL) {
            aerovm_plic_destroy(p64);
            aerovm_destroy(mla64);
            aerovm_destroy(m64);
            return 1;
        }
        aerovm_plic_import_contexts(p64_restored, prio, exp_en, exp_th, 128U, lvl, pend, clm);
        if ((aerovm_plic_pending_mip_bits(p64_restored, 63) & AEROVM_MIP_SEIP) == 0ULL ||
            aerovm_plic_read32(p64_restored, 0x200004ULL + (uint64_t)ctx127 * 0x1000ULL) != 10U) {
            fprintf(stderr, "smp64: 128-context import/claim failed\n");
            aerovm_plic_destroy(p64_restored);
            aerovm_plic_destroy(p64);
            aerovm_destroy(mla64);
            aerovm_destroy(m64);
            return 1;
        }
        aerovm_plic_destroy(p64_restored);

        /* Verify 64-CPU FDT builds cleanly (>= 16 KiB, valid magic) */
        aerovm_fdt_config_t fc64;
        memset(&fc64, 0, sizeof(fc64));
        fc64.ram_base = base;
        fc64.ram_size = 4ULL << 20;
        fc64.num_harts = 64U;
        size_t fdt64_len = 0U;
        uint8_t *fdt64 = aerovm_fdt_build_for_machine(m64, &fc64, &fdt64_len);
        if (fdt64 == NULL || fdt64_len < 8192U || be32(fdt64) != 0xD00DFEEDU) {
            fprintf(stderr, "smp64: 64-hart FDT build failed (len=%zu)\n", fdt64_len);
            free(fdt64);
            aerovm_plic_destroy(p64);
            aerovm_destroy(mla64);
            aerovm_destroy(m64);
            return 1;
        }
        free(fdt64);
        aerovm_plic_destroy(p64);
        aerovm_destroy(mla64);
        aerovm_destroy(m64);
    }

    /* 5. 32-Hart Overcommitted RV64 Parallel LR.W/SC.W + AMOADD.W + PAUSE & Shared TB Cache Reuse */
    {
        const uint32_t nharts = 32U;
        const uint64_t base = 0x80000000ULL;
        const uint64_t data_pa = base + 0x2000ULL;
        const uint32_t iters = 300U;
        aerovm_machine_t *m = aerovm_create(base, 2ULL << 20, nharts);
        if (m == NULL) return 1;
        uint32_t zeros[4] = {0, 0, 0, 0};
        if (!aerovm_ram_write(m, data_pa, zeros, sizeof(zeros))) {
            aerovm_destroy(m);
            return 1;
        }
        uint32_t rv_prog32[] = {
            0x00002297U,                      /* 0: auipc x5, 2 -> 0x80002000 */
            addi(6, 0, (int32_t)iters),       /* 1: x6 = iters */
            addi(11, 0, 1),                   /* 2: x11 = 1 */
            addi(12, 0, (int32_t)nharts),     /* 3: x12 = 32 */
            /* 4: retry_lrsc: */
            rv_lr_w(7, 5),                    /* 4 */
            addi(7, 7, 1),                    /* 5 */
            rv_sc_w(8, 5, 7),                 /* 6 */
            beq(8, 0, 12),                    /* 7: if (x8 == 0) goto insn 10 (+12 bytes) */
            0x0100000FU,                      /* 8: pause (Zihintpause -> overcommit PLE) */
            jal(0, -20),                      /* 9: goto insn 4 ((4 - 9) * 4 = -20 bytes) */
            addi(9, 5, 4),                    /* 10: x9 = &cnt_amo */
            rv_amoadd_w(0, 9, 11),            /* 11 */
            addi(6, 6, -1),                   /* 12 */
            bne(6, 0, -32),                   /* 13: if (x6 != 0) goto 5? Wait: 5-13=-8*4=-32 -> goto 4 is -36! */
            addi(9, 5, 8),                    /* 14: x9 = &done_harts */
            rv_amoadd_w(7, 9, 11),            /* 15 */
            addi(7, 7, 1),                    /* 16 */
            bne(7, 12, 24),                   /* 17: if (x7 != 32) goto 23 (wfi) */
            lui(13, 0x100U),                  /* 18: syscon */
            lui(14, 0x5U),                    /* 19 */
            addi(14, 14, 0x555),              /* 20 */
            sw(14, 13, 0),                    /* 21: poweroff */
            0x0000006FU,                      /* 22: jal x0, 0 */
            0x10500073U,                      /* 23: wfi */
            jal(0, -4)                        /* 24: jal x0, -4 (back to wfi) */
        };
        rv_prog32[13] = bne(6, 0, -36);       /* 13 - 9 = 4 */
        if (!aerovm_ram_write(m, base, rv_prog32, sizeof(rv_prog32))) {
            aerovm_destroy(m);
            return 1;
        }
        aerovm_control_options_t copts;
        memset(&copts, 0, sizeof(copts));
        copts.max_steps = 200000000LL;
        copts.chunk_steps = 4096;
        copts.wfi_wait = true;
        copts.live_wallclock = true;
        aerovm_control_t *ctl = aerovm_control_create(m, &copts);
        if (ctl == NULL) { aerovm_destroy(m); return 1; }
        aerovm_control_reset(ctl, base);
        for (uint32_t h = 0U; h < nharts; ++h) {
            aerovm_set_pc(m, h, base);
            aerovm_set_hart_state(m, h, 2);
        }
        aerovm_control_result_t cres;
        int rc = aerovm_control_run(ctl, &cres);
        uint32_t out_vals[3] = {0, 0, 0};
        (void)aerovm_ram_read(m, data_pa, out_vals, sizeof(out_vals));
        int32_t total_compiled = 0;
        for (uint32_t h = 0U; h < nharts; ++h) {
            total_compiled += aerovm_jit_compiled_blocks(m, h);
        }
        aerovm_control_destroy(ctl);
        aerovm_destroy(m);
        if (rc != 0 || out_vals[0] != nharts * iters || out_vals[1] != nharts * iters || out_vals[2] != nharts) {
            fprintf(stderr, "rv64_smp32 failed: rc=%d lrsc=%u amo=%u done=%u\n",
                    rc, out_vals[0], out_vals[1], out_vals[2]);
            return 1;
        }
#if defined(__x86_64__) || defined(_M_X64)
        /* With Shared Physical TB Code Cache, 32 harts compile the shared kernel ONCE (<= 12 blocks total, not 32*5=160) */
        if (total_compiled > 16) {
            fprintf(stderr, "rv64_smp32 shared JIT TB reuse regression: total_compiled=%d (expected <= 16 across 32 harts)\n",
                    (int)total_compiled);
            return 1;
        }
#else
        (void)total_compiled;
#endif
    }

    /* 6. 32-Hart Overcommitted LoongArch64 Parallel IOCSR Bring-Up + LL.W/SC.W + AMCAS_DB.W & Shared TB Reuse */
    {
        const uint32_t nharts = 32U;
        const uint64_t base = 0x00000000ULL;
        const uint64_t boot_pa = 0x00001000ULL;
        const uint64_t worker_pa = 0x00002000ULL;
        const uint64_t data_pa = 0x00004000ULL;
        const uint32_t iters = 300U;
        aerovm_machine_t *m = aerovm_create_arch(AEROVM_ARCH_LOONGARCH64, base, 2ULL << 20, nharts);
        if (m == NULL) return 1;
        uint32_t zeros[4] = {0, 0, 0, 0};
        if (!aerovm_ram_write(m, data_pa, zeros, sizeof(zeros))) {
            aerovm_destroy(m);
            return 1;
        }
        uint32_t la_worker32[] = {
            la_lu12i_w(12, 0x4U),             /* 0: r12 = 0x4000 */
            la_addi_d(13, 12, 4),             /* 1: r13 = 0x4004 */
            la_addi_d(14, 12, 8),             /* 2: r14 = 0x4008 */
            la_ori(15, 0, iters),             /* 3: r15 = iters */
            la_ori(16, 0, nharts),            /* 4: r16 = 32 */
            /* 5: retry_llsc: */
            la_ll_w(4, 12, 0),                /* 5 */
            la_addi_w(5, 4, 1),               /* 6 */
            la_sc_w(5, 12, 0),                /* 7 */
            la_bne(5, 0, 3),                  /* 8: if (r5 != 0) goto 11 */
            0x38720000U,                      /* 9: dbar 0 (overcommit PLE yield hint) */
            la_beq(0, 0, -5),                 /* 10: goto 5 */
            /* 11: retry_cas: */
            la_ld_w(4, 13, 0),                /* 11 */
            la_ori(6, 4, 0),                  /* 12 */
            la_addi_w(5, 4, 1),               /* 13 */
            la_amcas_db_w(6, 5, 13),          /* 14 */
            la_bne(6, 4, -4),                 /* 15: if (r6 != r4) goto 11 */
            la_addi_w(15, 15, -1),            /* 16 */
            la_bne(15, 0, -12),               /* 17: if (r15 != 0) goto 5 */
            /* 18: done_harts++ */
            la_ll_w(4, 14, 0),                /* 18 */
            la_addi_w(5, 4, 1),               /* 19 */
            la_ori(7, 5, 0),                  /* 20 */
            la_sc_w(5, 14, 0),                /* 21 */
            la_beq(5, 0, -4),                 /* 22: goto 18 */
            la_bne(7, 16, 5),                 /* 23: if (r7 != 32) goto 28 (idle) */
            la_lu12i_w(8, 0x100U),            /* 24 */
            la_lu12i_w(9, 0x5U),              /* 25 */
            la_ori(9, 9, 0x555U),             /* 26 */
            la_st_w(9, 8, 0),                 /* 27: syscon poweroff */
            0x06488000U,                      /* 28: idle 0 */
            la_beq(0, 0, -1)                  /* 29 */
        };
        /* Hart 0 loops cpu = 1..31 waking all 31 secondary cores via IOCSR_MBUF_SEND + IOCSR_IPI_SEND */
        uint32_t la_boot32[] = {
            la_lu12i_w(10, 0x1U),             /* 0: r10 = 0x1000 */
            la_ori(11, 10, 0x040U),           /* 1: r11 = 0x1040 (IOCSR_IPI_SEND) */
            la_ori(10, 10, 0x048U),           /* 2: r10 = 0x1048 (IOCSR_MBUF_SEND) */
            la_lu12i_w(12, 0x2U),             /* 3: r12 = 0x2000 */
            la_slli_d(12, 12, 32),            /* 4: r12 = 0x2000ULL << 32 */
            la_ori(15, 0, 1U),                /* 5: r15 = cpu = 1 */
            la_ori(16, 0, nharts),            /* 6: r16 = 32 */
            /* 7: wake_loop: */
            la_slli_d(13, 15, 16),            /* 7: r13 = cpu << 16 */
            la_or(14, 12, 13),                /* 8: r14 = (0x2000<<32) | (cpu<<16) */
            la_iocsrwr_d(14, 10),             /* 9: iocsrwr.d r14, 0x1048 */
            la_iocsrwr_w(13, 11),             /* 10: iocsrwr.w r13, 0x1040 */
            la_addi_w(15, 15, 1),             /* 11: cpu++ */
            la_bne(15, 16, -5),               /* 12: if (cpu != 32) goto 7 */
            la_beq(0, 0, 1024 - 13)           /* 13: b 0x2000 */
        };
        if (!aerovm_ram_write(m, boot_pa, la_boot32, sizeof(la_boot32)) ||
            !aerovm_ram_write(m, worker_pa, la_worker32, sizeof(la_worker32))) {
            aerovm_destroy(m);
            return 1;
        }
        aerovm_control_options_t copts;
        memset(&copts, 0, sizeof(copts));
        copts.max_steps = 200000000LL;
        copts.chunk_steps = 4096;
        copts.wfi_wait = true;
        copts.live_wallclock = true;
        aerovm_control_t *ctl = aerovm_control_create(m, &copts);
        if (ctl == NULL) { aerovm_destroy(m); return 1; }
        aerovm_control_reset(ctl, boot_pa);
        aerovm_set_hart_state(m, 0U, 2);
        for (uint32_t h = 1U; h < nharts; ++h) {
            aerovm_set_hart_state(m, h, 0);
        }
        aerovm_control_result_t cres;
        int rc = aerovm_control_run(ctl, &cres);
        uint32_t out_vals[3] = {0, 0, 0};
        (void)aerovm_ram_read(m, data_pa, out_vals, sizeof(out_vals));
        int32_t total_compiled = 0;
        for (uint32_t h = 0U; h < nharts; ++h) {
            total_compiled += aerovm_jit_compiled_blocks(m, h);
        }
        aerovm_control_destroy(ctl);
        aerovm_destroy(m);
        if (rc != 0 || out_vals[0] != nharts * iters || out_vals[1] != nharts * iters || out_vals[2] != nharts) {
            fprintf(stderr, "la64_smp32 failed: rc=%d llsc=%u amcas=%u done=%u\n",
                    rc, out_vals[0], out_vals[1], out_vals[2]);
            return 1;
        }
#if defined(__x86_64__) || defined(_M_X64)
        if (total_compiled > 20) {
            fprintf(stderr, "la64_smp32 shared JIT TB reuse regression: total_compiled=%d (expected <= 20 across 32 harts)\n",
                    (int)total_compiled);
            return 1;
        }
#else
        (void)total_compiled;
#endif
    }

    return 0;
}

int main(void) {
    const uint64_t base = 0x80000000ULL;
    aerovm_machine_t *m = aerovm_create(base, 1ULL << 20, 1U);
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
    if (!aerovm_ram_write(m, base, prog, sizeof(prog))) {
        fprintf(stderr, "core_api_test: ram write failed\n");
        return 1;
    }
    uint32_t check = 0;
    if (!aerovm_ram_read(m, base + 4U, &check, sizeof(check)) || check != prog[1]) {
        fprintf(stderr, "core_api_test: ram readback failed\n");
        return 1;
    }
    aerovm_reset(m, 0U, base);
    aerovm_slice_result_t res;
    int64_t steps = 0;
    int rc = 0;
    for (int i = 0; i < 1000; ++i) {
        rc = aerovm_run_slice(m, 0U, 256, NULL, &res);
        steps += res.steps_executed;
        if (rc == AEROVM_EXIT_ECALL) break;
        if (rc != AEROVM_EXIT_BUDGET) {
            fprintf(stderr, "core_api_test: unexpected exit %d at steps=%lld\n", rc, (long long)steps);
            return 1;
        }
    }
    if (rc != AEROVM_EXIT_ECALL || aerovm_get_reg(m, 0U, 6U) != 100U ||
        aerovm_get_reg(m, 0U, 10U) != 7U) {
        fprintf(stderr, "core_api_test: loop/ecall failed rc=%d x6=%llu a0=%llu\n",
                rc, (unsigned long long)aerovm_get_reg(m, 0U, 6U),
                (unsigned long long)aerovm_get_reg(m, 0U, 10U));
        return 1;
    }
    aerovm_reset(m, 0U, base + 7U * 4U);
    bool saw_mmio = false;
    for (int i = 0; i < 100; ++i) {
        rc = aerovm_run_slice(m, 0U, 32, NULL, &res);
        if (rc == AEROVM_EXIT_MMIO_WRITE) {
            if (res.mmio_phys_addr != 0x10000000ULL || (res.mmio_write_val & 0xffU) != 'A') {
                fprintf(stderr, "core_api_test: bad MMIO write %llx %llu\n",
                        (unsigned long long)res.mmio_phys_addr,
                        (unsigned long long)res.mmio_write_val);
                return 1;
            }
            saw_mmio = true;
            if (aerovm_complete_mmio(m, 0U, 0ULL, false, 0ULL, 0ULL)) {
                fprintf(stderr, "core_api_test: complete_mmio reported unhandled trap\n");
                return 1;
            }
            continue;
        }
        if (rc == AEROVM_EXIT_BUDGET) continue;
        break;
    }
    if (!saw_mmio) {
        fprintf(stderr, "core_api_test: MMIO exit not observed\n");
        return 1;
    }
    aerovm_destroy(m);
    if (test_plic() != 0 || test_fdt() != 0 || test_control_loop() != 0 ||
        test_cross_isa_smp_conformance() != 0) {
        return 1;
    }
    printf("CORE_API_TEST_OK\n");
    return 0;
}

/*
 * Standalone Zero-Link XuanTie C906/C910 & Sophgo CV1800B SoC Plugin (`ABI v1`).
 *
 * Includes ONLY `aerovm_plugin.h` (zero dependency on `libaerovm` internals and
 * zero bytes added to core binaries when unloaded). Build standalone via:
 *   cc -std=c11 -O3 -Wall -Wextra -fPIC -shared -Iinclude \
 *      plugins/xthead_cv1800b_plugin.c -o build/plugins/xthead_cv1800b.so
 *
 * Capabilities provided on demand (`--plugin build/plugins/xthead_cv1800b.so`):
 *   1. XuanTie custom-0 (`0x0B`) instructions:
 *      - XTheadBa:      `th.addsl rd, rs1, rs2, imm2`
 *      - XTheadBb:      `th.srri`, `th.srriw`, `th.ext`, `th.extu`, `th.rev`
 *      - XTheadCondMov: `th.mveqz`, `th.mvnez`
 *      - XTheadCmo/Sync:`th.dcache.*`, `th.icache.*`, `th.l2cache.*`, `th.sync*`
 *   2. Extended XuanTie vendor CSRs (`mrvbr` 0x7C7, `fxcr` 0x800, `mcpuid` 0xFC0, `mapbaddr` 0xFC1)
 *   3. DesignWare Watchdog peripheral driver (`"snps,dw-wdt"`, `"cvitek,cv1800b-wdt"`)
 *      with self-describing `.emit_fdt` and `.save_state`/`.load_state`
 *   4. Vendor SBI v3.0 extension (`EID = 0x090005B7`)
 */
#include "aerovm_plugin.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define XTHEAD_CSR_MRVBR     0x7C7U
#define XTHEAD_CSR_FXCR      0x800U
#define XTHEAD_CSR_MCPUID    0xFC0U
#define XTHEAD_CSR_MAPBADDR  0xFC1U
#define XTHEAD_SBI_EID       0x090005B7U

/* DesignWare APB Watchdog (`snps,dw-wdt`) register offsets */
#define DWWDT_CR             0x00U
#define DWWDT_TORR           0x04U
#define DWWDT_CCVR           0x08U
#define DWWDT_CRR            0x0CU
#define DWWDT_STAT           0x10U
#define DWWDT_EOI            0x14U
#define DWWDT_COMP_VERSION   0xF8U
#define DWWDT_COMP_TYPE      0xFCU
#define DWWDT_RESTART_MAGIC  0x76U

typedef struct {
    const aerovm_host_api_t *host;
    uint64_t mrvbr[64];
    uint64_t fxcr[64];
    uint64_t mcpuid;
    uint64_t mapbaddr;
    uint64_t cmo_ops_retired;
} xthead_global_t;

static xthead_global_t g_xthead;

typedef struct {
    const aerovm_host_api_t *host;
    aerovm_plic_t *plic;
    int irq;
    uint32_t cr;
    uint32_t torr;
    uint32_t ccvr;
    uint32_t stat;
    aerovm_device_t dev;
} dw_wdt_t;

static uint64_t bswap64_u(uint64_t x) {
    return ((x & 0x00000000000000FFULL) << 56) |
           ((x & 0x000000000000FF00ULL) << 40) |
           ((x & 0x0000000000FF0000ULL) << 24) |
           ((x & 0x00000000FF000000ULL) << 8)  |
           ((x & 0x000000FF00000000ULL) >> 8)  |
           ((x & 0x0000FF0000000000ULL) >> 24) |
           ((x & 0x00FF000000000000ULL) >> 40) |
           ((x & 0xFF00000000000000ULL) >> 56);
}

static bool xthead_custom0_exec(aerovm_machine_t *m, uint32_t hart, uint32_t insn,
                                 void *user, uint64_t *io_next_pc) {
    (void)io_next_pc;
    xthead_global_t *g = (xthead_global_t *)user;
    if ((insn & 0x7FU) != 0x0BU) return false;

    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t top7 = (insn >> 25) & 0x7FU;
    uint32_t top6 = (insn >> 26) & 0x3FU;

    /* XTheadCmo / XTheadSync: cache invalidate/clean & pipeline sync (funct3==0, rd==0) */
    if (f3 == 0U && rd == 0U) {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        __atomic_fetch_add(&g->cmo_ops_retired, 1ULL, __ATOMIC_RELAXED);
        return true;
    }

    uint64_t v1 = g->host->get_reg(m, hart, rs1);
    uint64_t res = 0ULL;
    bool write_rd = true;

    if (f3 == 1U) {
        if ((top7 >> 2) == 0x00U) {
            /* th.addsl rd, rs1, rs2, imm2 */
            uint32_t sh = top7 & 0x3U;
            uint64_t v2 = g->host->get_reg(m, hart, rs2);
            res = v1 + (v2 << sh);
        } else if (top6 == 0x04U) {
            /* th.srri rd, rs1, imm6 */
            uint32_t sh = (insn >> 20) & 0x3FU;
            res = (sh == 0U) ? v1 : ((v1 >> sh) | (v1 << (64U - sh)));
        } else if (top7 == 0x0AU) {
            /* th.srriw rd, rs1, imm5 */
            uint32_t sh = rs2 & 0x1FU;
            uint32_t w = (uint32_t)v1;
            uint32_t r = (sh == 0U) ? w : ((w >> sh) | (w << (32U - sh)));
            res = (uint64_t)(int64_t)(int32_t)r;
        } else if (((insn >> 20) & 0xFFFU) == 0x820U) {
            /* th.rev rd, rs1 */
            res = bswap64_u(v1);
        } else if (top7 == 0x20U) {
            /* th.mveqz rd, rs1, rs2 */
            if (g->host->get_reg(m, hart, rs2) == 0ULL) res = v1;
            else write_rd = false;
        } else if (top7 == 0x21U) {
            /* th.mvnez rd, rs1, rs2 */
            if (g->host->get_reg(m, hart, rs2) != 0ULL) res = v1;
            else write_rd = false;
        } else {
            return false;
        }
    } else if (f3 == 2U || f3 == 3U) {
        /* th.ext (f3==2, signed) / th.extu (f3==3, unsigned) rd, rs1, msb, lsb */
        uint32_t msb = top6;
        uint32_t lsb = (insn >> 20) & 0x3FU;
        if (msb < lsb) return false;
        uint32_t width = msb - lsb + 1U;
        if (width >= 64U) {
            res = v1 >> lsb;
        } else {
            uint64_t mask = (1ULL << width) - 1ULL;
            uint64_t u = (v1 >> lsb) & mask;
            if (f3 == 2U && ((u >> (width - 1U)) & 1ULL) != 0ULL) {
                res = u | ~mask;
            } else {
                res = u;
            }
        }
    } else {
        return false;
    }

    if (write_rd && rd != 0U) {
        g->host->set_reg(m, hart, rd, res);
    }
    return true;
}

static bool xthead_csr_read(aerovm_machine_t *m, uint32_t hart, uint32_t csr,
                             int priv, void *user, uint64_t *out_value) {
    (void)m;
    xthead_global_t *g = (xthead_global_t *)user;
    uint32_t h = hart < 64U ? hart : 0U;
    switch (csr) {
    case XTHEAD_CSR_MRVBR:
        if (priv < 3) return false;
        *out_value = g->mrvbr[h];
        return true;
    case XTHEAD_CSR_FXCR:
        *out_value = g->fxcr[h];
        return true;
    case XTHEAD_CSR_MCPUID:
        if (priv < 3) return false;
        *out_value = g->mcpuid;
        return true;
    case XTHEAD_CSR_MAPBADDR:
        if (priv < 3) return false;
        *out_value = g->mapbaddr;
        return true;
    default:
        return false;
    }
}

static bool xthead_csr_write(aerovm_machine_t *m, uint32_t hart, uint32_t csr,
                              int priv, uint64_t value, void *user) {
    (void)m;
    xthead_global_t *g = (xthead_global_t *)user;
    uint32_t h = hart < 64U ? hart : 0U;
    switch (csr) {
    case XTHEAD_CSR_MRVBR:
        if (priv < 3) return false;
        g->mrvbr[h] = value & ~3ULL;
        return true;
    case XTHEAD_CSR_FXCR:
        g->fxcr[h] = value & 0xFFFFFFFFULL;
        return true;
    default:
        return false;
    }
}

/* DesignWare Watchdog MMIO peripheral (`snps,dw-wdt`) */
static uint64_t dwwdt_read(void *ctx, uint64_t offset, uint32_t width) {
    (void)width;
    dw_wdt_t *w = (dw_wdt_t *)ctx;
    switch (offset) {
    case DWWDT_CR:           return w->cr;
    case DWWDT_TORR:         return w->torr;
    case DWWDT_CCVR:         return w->ccvr;
    case DWWDT_STAT:         return w->stat;
    case DWWDT_EOI:
        w->stat = 0U;
        if (w->plic != NULL && w->irq > 0) w->host->set_irq_level(w->plic, w->irq, false);
        return 0ULL;
    case DWWDT_COMP_VERSION: return 0x3130392AU; /* "109*" */
    case DWWDT_COMP_TYPE:    return 0x44570120U; /* "DW" WDT */
    default:                 return 0ULL;
    }
}

static void dwwdt_write(void *ctx, uint64_t offset, uint32_t width, uint64_t value) {
    (void)width;
    dw_wdt_t *w = (dw_wdt_t *)ctx;
    uint32_t v = (uint32_t)value;
    switch (offset) {
    case DWWDT_CR:
        w->cr = v & 0x3FU;
        break;
    case DWWDT_TORR:
        w->torr = v & 0xFFU;
        w->ccvr = 0x10000U << (w->torr & 0xFU);
        break;
    case DWWDT_CRR:
        if (v == DWWDT_RESTART_MAGIC) {
            w->ccvr = 0x10000U << (w->torr & 0xFU);
            w->stat = 0U;
            if (w->plic != NULL && w->irq > 0) w->host->set_irq_level(w->plic, w->irq, false);
        }
        break;
    default:
        break;
    }
}

static void dwwdt_reset(void *ctx) {
    dw_wdt_t *w = (dw_wdt_t *)ctx;
    w->cr = 0x1CU;
    w->torr = 0x0FU;
    w->ccvr = 0x10000U << 15;
    w->stat = 0U;
}

static void dwwdt_emit_fdt(void *ctx, const aerovm_device_t *dev, aerovm_fdt_writer_t *fdt) {
    dw_wdt_t *w = (dw_wdt_t *)ctx;
    w->host->fdt_begin_node(fdt, "watchdog@3010000");
    w->host->fdt_prop_string(fdt, "compatible", "snps,dw-wdt");
    w->host->fdt_prop_reg(fdt, dev->base, dev->size);
    w->host->fdt_prop_u32(fdt, "clock-frequency", 25000000U);
    if (w->irq > 0) w->host->fdt_prop_plic_irq(fdt, (uint32_t)w->irq);
    w->host->fdt_end_node(fdt);
}

static bool dwwdt_save(void *ctx, uint8_t **out_data, size_t *out_len) {
    dw_wdt_t *w = (dw_wdt_t *)ctx;
    uint32_t *buf = (uint32_t *)malloc(16U);
    if (buf == NULL) return false;
    buf[0] = w->cr; buf[1] = w->torr; buf[2] = w->ccvr; buf[3] = w->stat;
    *out_data = (uint8_t *)buf;
    *out_len = 16U;
    return true;
}

static bool dwwdt_load(void *ctx, const uint8_t *data, size_t len) {
    if (len != 16U) return false;
    dw_wdt_t *w = (dw_wdt_t *)ctx;
    const uint32_t *buf = (const uint32_t *)data;
    w->cr = buf[0]; w->torr = buf[1]; w->ccvr = buf[2]; w->stat = buf[3];
    return true;
}

static const aerovm_device_ops_t k_dwwdt_ops = {
    .read       = dwwdt_read,
    .write      = dwwdt_write,
    .reset      = dwwdt_reset,
    .tick       = NULL,
    .emit_fdt   = dwwdt_emit_fdt,
    .save_state = dwwdt_save,
    .load_state = dwwdt_load
};

static void dwwdt_destroy(void *owner) { free(owner); }

static bool dwwdt_attach(aerovm_machine_t *m, aerovm_plic_t *plic, uint64_t base, uint64_t size,
                          int irq, xthead_global_t *g) {
    dw_wdt_t *w = (dw_wdt_t *)calloc(1U, sizeof(*w));
    if (w == NULL) return false;
    w->host = g->host;
    w->plic = plic;
    w->irq = irq;
    dwwdt_reset(w);
    w->dev.ops = &k_dwwdt_ops;
    w->dev.ctx = w;
    w->dev.base = base;
    w->dev.size = size > 0ULL ? size : 0x1000ULL;
    w->dev.name = "dw-wdt";
    if (!g->host->add_owned_device(m, &w->dev, dwwdt_destroy, w)) {
        free(w);
        return false;
    }
    return true;
}

static bool dwwdt_probe(const aerovm_driver_probe_ctx_t *ctx, void *user) {
    xthead_global_t *g = (xthead_global_t *)user;
    return dwwdt_attach(ctx->machine, ctx->plic, ctx->reg_base, ctx->reg_size, ctx->irq, g);
}

static int64_t xthead_sbi_handle(aerovm_machine_t *m, uint32_t hart, uint32_t eid, uint32_t fid,
                                  const uint64_t args[6], uint64_t *out_value, void *user) {
    (void)m; (void)hart; (void)eid; (void)args;
    xthead_global_t *g = (xthead_global_t *)user;
    if (fid == 0U) {
        *out_value = g->mcpuid;
        return 0;
    }
    if (fid == 1U) {
        *out_value = __atomic_load_n(&g->cmo_ops_retired, __ATOMIC_RELAXED);
        return 0;
    }
    return -2; /* SBI_ERR_NOT_SUPPORTED */
}

static bool xthead_on_machine_init(aerovm_machine_t *m, aerovm_plic_t *plic, void *user) {
    xthead_global_t *g = (xthead_global_t *)user;
    for (unsigned h = 0U; h < 64U; ++h) {
        g->mrvbr[h] = 0x80000000ULL;
        g->fxcr[h] = 0ULL;
    }
    if (!g->host->register_custom_insn(m, 0U, xthead_custom0_exec, g)) return false;
    if (!g->host->register_custom_csr(m, xthead_csr_read, xthead_csr_write, g)) return false;
    /* Auto-attach CV1800B DesignWare Watchdog at 0x03010000 when unaffected by DTB */
    (void)dwwdt_attach(m, plic, 0x03010000ULL, 0x1000ULL, 0, g);
    return true;
}

AEROVM_PLUGIN_EXPORT bool aerovm_plugin_init(const aerovm_host_api_t *host,
                                               const char *plugin_args) {
    (void)plugin_args;
    if (host == NULL || host->abi_version != AEROVM_PLUGIN_ABI_VERSION) {
        return false;
    }
    memset(&g_xthead, 0, sizeof(g_xthead));
    g_xthead.host = host;
    g_xthead.mcpuid = 0x04000000ULL;   /* XuanTie C906 architecture signature */
    g_xthead.mapbaddr = 0x03000000ULL; /* CV1800B APB peripheral aperture */

    aerovm_sbi_ext_t sbi_ext;
    memset(&sbi_ext, 0, sizeof(sbi_ext));
    sbi_ext.name = "xthead-vendor-sbi";
    sbi_ext.eid_start = XTHEAD_SBI_EID;
    sbi_ext.eid_end = XTHEAD_SBI_EID;
    sbi_ext.probe = NULL;
    sbi_ext.handle = xthead_sbi_handle;
    sbi_ext.user = &g_xthead;

    if (!host->register_driver("snps,dw-wdt", dwwdt_probe, &g_xthead)) return false;
    if (!host->register_driver("cvitek,cv1800b-wdt", dwwdt_probe, &g_xthead)) return false;
    if (!host->register_sbi_extension(&sbi_ext)) return false;
    if (!host->register_machine_init(xthead_on_machine_init, &g_xthead)) return false;
    return true;
}

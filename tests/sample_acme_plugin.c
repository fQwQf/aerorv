/*
 * Standalone Third-Party Hardware & ISA Extension Plugin (`sample_acme_plugin.c`)
 *
 * Compiled independently as a shared library (.so / .dylib / .dll) WITHOUT
 * linking against libocriscv:
 *   cc -O2 -Wall -Wextra -std=c11 -shared -fPIC -Inative/include \
 *      native/tests/sample_acme_plugin.c -o acme_plugin.so
 *
 * Demonstrates 100% zero-recompile addition of:
 *   1. Custom CPU core profile: "acme-x1" (mvendorid=0xAC1E, marchid=0x2027)
 *   2. FDT `compatible` peripheral driver: "acme,xor-dma-v1" (reads custom FDT
 *      property `acme,xor-key` or `.board` `key=...`, performs XOR stream DMA
 *      across DDR/SRAM, asserts PLIC IRQ, emits FDT node & VM snapshots)
 *   3. Custom RISC-V opcode `custom-0` (0x0B): `rd = bswap32(rs1_lo32) ^ rs2 ^ seed`
 *      and custom CSR `0x808` (`ACME_SEED_CSR`), fully functional under JIT!
 */
#include "ocriscv_plugin.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ACME_XOR_DMA_MAGIC    0x41434D45U /* "ACME" */
#define ACME_REG_MAGIC        0x00U
#define ACME_REG_KEY          0x04U
#define ACME_REG_SRC_LO       0x08U
#define ACME_REG_SRC_HI       0x0CU
#define ACME_REG_DST_LO       0x10U
#define ACME_REG_DST_HI       0x14U
#define ACME_REG_LEN          0x18U
#define ACME_REG_CTRL         0x1CU /* bit0=START, bit1=IRQ_EN, bit2=IRQ_ACK */
#define ACME_REG_STATUS       0x20U /* bit0=DONE,  bit1=ERR,    bit2=IRQ_PEND */
#define ACME_REG_XFER_CNT     0x24U

typedef struct {
    const ocriscv_host_api_t *host;
    uint64_t plugin_seed;
    uint64_t csr_808;
} acme_global_t;

static acme_global_t g_acme;

typedef struct {
    const ocriscv_host_api_t *host;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    uint32_t xor_key;
    uint64_t src_addr;
    uint64_t dst_addr;
    uint32_t byte_len;
    uint32_t status;
    uint32_t xfer_cnt;
    char name_buf[64];
    ocriscv_device_t dev;
} acme_xor_dma_t;

static uint32_t bswap32_u(uint32_t x) {
    return ((x >> 24) & 0xFFU) | ((x >> 8) & 0xFF00U) |
           ((x << 8) & 0xFF0000U) | ((x << 24) & 0xFF000000U);
}

static uint64_t acme_mmio_read(void *ctx, uint64_t offset, uint32_t width) {
    acme_xor_dma_t *d = (acme_xor_dma_t *)ctx;
    if (width != 4U) return 0ULL;
    switch ((uint32_t)offset) {
        case ACME_REG_MAGIC:    return ACME_XOR_DMA_MAGIC;
        case ACME_REG_KEY:      return d->xor_key;
        case ACME_REG_SRC_LO:   return (uint32_t)d->src_addr;
        case ACME_REG_SRC_HI:   return (uint32_t)(d->src_addr >> 32);
        case ACME_REG_DST_LO:   return (uint32_t)d->dst_addr;
        case ACME_REG_DST_HI:   return (uint32_t)(d->dst_addr >> 32);
        case ACME_REG_LEN:      return d->byte_len;
        case ACME_REG_STATUS:   return d->status;
        case ACME_REG_XFER_CNT: return d->xfer_cnt;
        default:                return 0ULL;
    }
}

static void acme_mmio_write(void *ctx, uint64_t offset, uint32_t width, uint64_t value) {
    acme_xor_dma_t *d = (acme_xor_dma_t *)ctx;
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    switch ((uint32_t)offset) {
        case ACME_REG_KEY:
            d->xor_key = v;
            break;
        case ACME_REG_SRC_LO:
            d->src_addr = (d->src_addr & 0xFFFFFFFF00000000ULL) | (uint64_t)v;
            break;
        case ACME_REG_SRC_HI:
            d->src_addr = (d->src_addr & 0x00000000FFFFFFFFULL) | ((uint64_t)v << 32);
            break;
        case ACME_REG_DST_LO:
            d->dst_addr = (d->dst_addr & 0xFFFFFFFF00000000ULL) | (uint64_t)v;
            break;
        case ACME_REG_DST_HI:
            d->dst_addr = (d->dst_addr & 0x00000000FFFFFFFFULL) | ((uint64_t)v << 32);
            break;
        case ACME_REG_LEN:
            d->byte_len = v;
            break;
        case ACME_REG_CTRL:
            if ((v & 4U) != 0U) { /* IRQ_ACK */
                d->status &= ~4U;
                if (d->plic != NULL && d->irq > 0) {
                    d->host->set_irq_level(d->plic, d->irq, false);
                }
            }
            if ((v & 1U) != 0U) { /* START */
                d->status &= ~(1U | 2U);
                if ((d->byte_len & 3U) != 0U || d->byte_len > (1U << 20)) {
                    d->status |= 2U;
                    break;
                }
                uint8_t buf[256];
                uint32_t done = 0U;
                bool ok = true;
                while (done < d->byte_len) {
                    uint32_t chunk = d->byte_len - done;
                    if (chunk > sizeof(buf)) chunk = (uint32_t)sizeof(buf);
                    if (!d->host->phys_read(d->machine, d->src_addr + done, buf, chunk)) {
                        ok = false;
                        break;
                    }
                    for (uint32_t off = 0U; off < chunk; off += 4U) {
                        uint32_t w = (uint32_t)buf[off] |
                                     ((uint32_t)buf[off + 1U] << 8) |
                                     ((uint32_t)buf[off + 2U] << 16) |
                                     ((uint32_t)buf[off + 3U] << 24);
                        w ^= d->xor_key;
                        buf[off + 0U] = (uint8_t)w;
                        buf[off + 1U] = (uint8_t)(w >> 8);
                        buf[off + 2U] = (uint8_t)(w >> 16);
                        buf[off + 3U] = (uint8_t)(w >> 24);
                    }
                    if (!d->host->phys_write(d->machine, d->dst_addr + done, buf, chunk)) {
                        ok = false;
                        break;
                    }
                    done += chunk;
                }
                if (ok) {
                    d->status |= 1U;
                    d->xfer_cnt++;
                    if ((v & 2U) != 0U) {
                        d->status |= 4U;
                        if (d->plic != NULL && d->irq > 0) {
                            d->host->set_irq_level(d->plic, d->irq, true);
                        }
                    }
                } else {
                    d->status |= 2U;
                }
            }
            break;
        default:
            break;
    }
}

static void acme_reset(void *ctx) {
    acme_xor_dma_t *d = (acme_xor_dma_t *)ctx;
    d->src_addr = 0ULL;
    d->dst_addr = 0ULL;
    d->byte_len = 0U;
    d->status = 0U;
    if (d->plic != NULL && d->irq > 0) {
        d->host->set_irq_level(d->plic, d->irq, false);
    }
}

static void acme_emit_fdt(void *ctx, const ocriscv_device_t *dev, ocriscv_fdt_writer_t *w) {
    acme_xor_dma_t *d = (acme_xor_dma_t *)ctx;
    char node[64];
    snprintf(node, sizeof(node), "xor-dma@%" PRIx64, dev->base);
    d->host->fdt_begin_node(w, node);
    d->host->fdt_prop_string(w, "compatible", "acme,xor-dma-v1");
    d->host->fdt_prop_reg(w, dev->base, dev->size);
    if (d->irq > 0) d->host->fdt_prop_plic_irq(w, (uint32_t)d->irq);
    d->host->fdt_prop_u32(w, "acme,xor-key", d->xor_key);
    d->host->fdt_end_node(w);
}

typedef struct {
    uint32_t xor_key;
    uint32_t byte_len;
    uint32_t status;
    uint32_t xfer_cnt;
    uint64_t src_addr;
    uint64_t dst_addr;
} acme_snap_t;

static bool acme_save_state(void *ctx, uint8_t **out_data, size_t *out_len) {
    acme_xor_dma_t *d = (acme_xor_dma_t *)ctx;
    acme_snap_t *s = (acme_snap_t *)malloc(sizeof(*s));
    if (s == NULL) return false;
    s->xor_key = d->xor_key;
    s->byte_len = d->byte_len;
    s->status = d->status;
    s->xfer_cnt = d->xfer_cnt;
    s->src_addr = d->src_addr;
    s->dst_addr = d->dst_addr;
    *out_data = (uint8_t *)s;
    *out_len = sizeof(*s);
    return true;
}

static bool acme_load_state(void *ctx, const uint8_t *data, size_t len) {
    acme_xor_dma_t *d = (acme_xor_dma_t *)ctx;
    if (data == NULL || len != sizeof(acme_snap_t)) return false;
    acme_snap_t s;
    memcpy(&s, data, sizeof(s));
    d->xor_key = s.xor_key;
    d->byte_len = s.byte_len;
    d->status = s.status;
    d->xfer_cnt = s.xfer_cnt;
    d->src_addr = s.src_addr;
    d->dst_addr = s.dst_addr;
    return true;
}

static const ocriscv_device_ops_t k_acme_ops = {
    .read = acme_mmio_read,
    .write = acme_mmio_write,
    .reset = acme_reset,
    .tick = NULL,
    .emit_fdt = acme_emit_fdt,
    .save_state = acme_save_state,
    .load_state = acme_load_state,
};

static void acme_destroy_owned(void *owner) {
    free(owner);
}

static bool acme_driver_probe(const ocriscv_driver_probe_ctx_t *ctx, void *user) {
    acme_global_t *g = (acme_global_t *)user;
    acme_xor_dma_t *d = (acme_xor_dma_t *)calloc(1U, sizeof(*d));
    if (d == NULL) return false;
    d->host = g->host;
    d->machine = ctx->machine;
    d->plic = ctx->plic;
    d->irq = ctx->irq;
    d->xor_key = 0xA5A55A5AU;

    uint32_t fdt_key = 0U;
    if (g->host->fdt_prop_read_u32(ctx, "acme,xor-key", &fdt_key)) {
        d->xor_key = fdt_key;
    } else if (ctx->args != NULL) {
        const char *kp = strstr(ctx->args, "key=");
        if (kp != NULL) {
            d->xor_key = (uint32_t)strtoull(kp + 4, NULL, 0);
        }
    }

    snprintf(d->name_buf, sizeof(d->name_buf), "acme-xor-dma");
    d->dev.ops = &k_acme_ops;
    d->dev.ctx = d;
    d->dev.base = ctx->reg_base;
    d->dev.size = ctx->reg_size ? ctx->reg_size : 0x1000ULL;
    d->dev.name = d->name_buf;

    if (!g->host->add_owned_device(ctx->machine, &d->dev, acme_destroy_owned, d)) {
        free(d);
        return false;
    }
    return true;
}

/* Custom-0 (0x0B) R-type instruction: rd = (uint64_t)bswap32((uint32_t)rs1) ^ rs2 ^ csr_808 */
static bool acme_custom0_insn(ocriscv_machine_t *m, uint32_t hart, uint32_t insn,
                              void *user, uint64_t *io_next_pc) {
    (void)io_next_pc;
    acme_global_t *g = (acme_global_t *)user;
    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    if (rd != 0U) {
        uint64_t v1 = g->host->get_reg(m, hart, rs1);
        uint64_t v2 = g->host->get_reg(m, hart, rs2);
        uint64_t res = (uint64_t)bswap32_u((uint32_t)v1) ^ v2 ^ g->csr_808;
        g->host->set_reg(m, hart, rd, res);
    }
    return true;
}

static bool acme_csr_read(ocriscv_machine_t *m, uint32_t hart, uint32_t csr,
                          int priv, void *user, uint64_t *out_value) {
    (void)m; (void)hart; (void)priv;
    acme_global_t *g = (acme_global_t *)user;
    if (csr != 0x808U) return false;
    *out_value = g->csr_808;
    return true;
}

static bool acme_csr_write(ocriscv_machine_t *m, uint32_t hart, uint32_t csr,
                           int priv, uint64_t value, void *user) {
    (void)m; (void)hart; (void)priv;
    acme_global_t *g = (acme_global_t *)user;
    if (csr != 0x808U) return false;
    g->csr_808 = value;
    return true;
}

static bool acme_on_machine_init(ocriscv_machine_t *m, ocriscv_plic_t *plic, void *user) {
    (void)plic;
    acme_global_t *g = (acme_global_t *)user;
    return g->host->register_custom_insn(m, 0U, acme_custom0_insn, g) &&
           g->host->register_custom_csr(m, acme_csr_read, acme_csr_write, g);
}

OCRISCV_PLUGIN_EXPORT bool ocriscv_plugin_init(const ocriscv_host_api_t *host, const char *plugin_args) {
    if (host == NULL || host->abi_version != OCRISCV_PLUGIN_ABI_VERSION) return false;
    g_acme.host = host;
    g_acme.plugin_seed = 0x13572468ULL;
    if (plugin_args != NULL) {
        const char *sp = strstr(plugin_args, "seed=");
        if (sp != NULL) g_acme.plugin_seed = (uint64_t)strtoull(sp + 5, NULL, 0);
    }
    g_acme.csr_808 = g_acme.plugin_seed;

    ocriscv_cpu_profile_t prof;
    memset(&prof, 0, sizeof(prof));
    prof.name = "acme-x1";
    prof.description = "ACME X1 custom RV64GCV + Zicond/Bitmanip AI processor core";
    prof.isa.ext_mask = OCRISCV_EXT_RV64GCV_DEFAULT | OCRISCV_EXT_SSTC;
    prof.isa.priv_mask = OCRISCV_PRIV_MSU;
    prof.isa.mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39 | OCRISCV_MMU_SV48;
    prof.isa.vlen_bits = 128U;
    prof.isa.cbom_bytes = 64U;
    prof.isa.mvendorid = 0xAC1EULL;
    prof.isa.marchid = 0x2027ULL;
    prof.isa.mimpid = 0x00010000ULL;

    if (!host->register_cpu_profile(&prof)) return false;
    if (!host->register_driver("acme,xor-dma-v1", acme_driver_probe, &g_acme)) return false;
    if (!host->register_machine_init(acme_on_machine_init, &g_acme)) return false;
    return true;
}

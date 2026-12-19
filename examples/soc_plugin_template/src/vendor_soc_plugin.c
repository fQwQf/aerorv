/*
 * OC-RISC-V External SoC Peripheral & Custom ISA Plugin Template (ABI v1)
 *
 * Zero-link standalone C11 shared library (.so / .dylib / .dll):
 *   cc -std=c11 -O3 -Wall -Wextra -fPIC -shared -I./include \
 *      src/vendor_soc_plugin.c -o build/vendor_soc_plugin.so
 *
 * Reference capabilities demonstrated in this template:
 *   1. Custom CPU Profile ("vendor-rv64-core"): RV64GCV + Zba/Zbb/Zbs + Zicond + Sstc
 *   2. MMIO + DMA + Periodic Timer + PLIC IRQ Peripheral ("vendor,crc-timer-v1"):
 *      - Computes IEEE 802.3 CRC-32 over arbitrary guest DDR/SRAM buffers via DMA
 *      - Optionally writes the 32-bit digest back to guest physical memory (`DST`)
 *      - Supports a nanosecond deadline timer via `.tick(ctx, now_ns)`
 *      - Drives level-triggered PLIC interrupts with clean `IRQ_ACK` deassertion
 *      - Self-describes its FDT node via `.emit_fdt` and snapshots via `.save_state`/`.load_state`
 *   3. Custom RISC-V Instruction (`custom-0`, opcode `0x0B`):
 *      - R-type `funct7=0x01, funct3=0x0`: `rd = (uint64_t)bitrev32((uint32_t)rs1) ^ rs2 ^ csr_810`
 *   4. Custom RISC-V CSR (`0x810`, `CSR_VENDOR_KEY`): per-hart or SoC key register
 */

#include "ocriscv_plugin.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * 1. Register Map & Hardware Constants (`vendor,crc-timer-v1`)
 * ========================================================================== */

#define VENDOR_DEV_MAGIC        0x56435243U /* "VCRC" */
#define VENDOR_CUSTOM_CSR_KEY   0x810U

#define REG_MAGIC               0x00U /* RO: 0x56435243 ("VCRC")               */
#define REG_SEED                0x04U /* RW: Initial CRC-32 seed (0xFFFFFFFF)  */
#define REG_SRC_LO              0x08U /* RW: DMA source physical addr [31:0]   */
#define REG_SRC_HI              0x0CU /* RW: DMA source physical addr [63:32]  */
#define REG_DST_LO              0x10U /* RW: Optional writeback addr [31:0]    */
#define REG_DST_HI              0x14U /* RW: Optional writeback addr [63:32]   */
#define REG_LEN                 0x18U /* RW: DMA transfer byte length          */
#define REG_CTRL                0x1CU /* WO: Control command bits              */
#define REG_STATUS              0x20U /* RO: Status flags                      */
#define REG_CRC_RESULT          0x24U /* RO: Final IEEE 802.3 CRC-32 digest    */
#define REG_TIMER_DELTA_NS      0x28U /* RW: One-shot timer delta in ns        */
#define REG_IRQ_COUNT           0x2CU /* RO: Total IRQ assertion counter       */

/* REG_CTRL command bits */
#define CTRL_DMA_START          (1U << 0)
#define CTRL_DMA_WRITEBACK      (1U << 1)
#define CTRL_IRQ_ENABLE         (1U << 2)
#define CTRL_IRQ_ACK            (1U << 3)
#define CTRL_TIMER_ARM          (1U << 4)

/* REG_STATUS flag bits */
#define STATUS_DMA_DONE         (1U << 0)
#define STATUS_DMA_ERROR        (1U << 1)
#define STATUS_IRQ_PENDING      (1U << 2)
#define STATUS_TIMER_FIRED      (1U << 3)
#define STATUS_TIMER_ARMED      (1U << 4)

#define VENDOR_DMA_MAX_BYTES    (4U * 1024U * 1024U)

typedef struct {
    const ocriscv_host_api_t *host;
    uint64_t default_csr_key;
    uint64_t csr_key[8];
} vendor_plugin_global_t;

static vendor_plugin_global_t g_vendor;

typedef struct {
    const ocriscv_host_api_t *host;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;

    uint32_t seed;
    uint64_t src_addr;
    uint64_t dst_addr;
    uint32_t byte_len;
    uint32_t status;
    uint32_t crc_result;
    uint32_t timer_delta_ns;
    uint32_t irq_count;
    bool timer_irq_en;
    uint64_t last_now_ns;
    uint64_t timer_deadline_ns;

    char name_buf[64];
    ocriscv_device_t dev;
} vendor_crc_timer_t;

/* ============================================================================
 * 2. Bit-Manipulation & IEEE 802.3 CRC-32 Helpers
 * ========================================================================== */

static uint32_t bitrev32_u(uint32_t x) {
    x = ((x >> 1) & 0x55555555U) | ((x & 0x55555555U) << 1);
    x = ((x >> 2) & 0x33333333U) | ((x & 0x33333333U) << 2);
    x = ((x >> 4) & 0x0F0F0F0FU) | ((x & 0x0F0F0F0FU) << 4);
    x = ((x >> 8) & 0x00FF00FFU) | ((x & 0x00FF00FFU) << 8);
    return (x >> 16) | (x << 16);
}

static uint32_t crc32_ieee_update(uint32_t crc, const uint8_t *buf, size_t len) {
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint32_t)buf[i];
        for (unsigned b = 0U; b < 8U; ++b) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return crc;
}

static void vendor_raise_irq(vendor_crc_timer_t *d) {
    d->status |= STATUS_IRQ_PENDING;
    d->irq_count++;
    if (d->plic != NULL && d->irq > 0) {
        d->host->set_irq_level(d->plic, d->irq, true);
    }
}

static void vendor_clear_irq(vendor_crc_timer_t *d) {
    d->status &= ~STATUS_IRQ_PENDING;
    if (d->plic != NULL && d->irq > 0) {
        d->host->set_irq_level(d->plic, d->irq, false);
    }
}

/* ============================================================================
 * 3. MMIO Read / Write / Reset / Tick / FDT / Snapshot Callbacks
 * ========================================================================== */

static uint64_t vendor_mmio_read(void *ctx, uint64_t offset, uint32_t width) {
    vendor_crc_timer_t *d = (vendor_crc_timer_t *)ctx;
    if (width != 4U) return 0ULL;
    switch ((uint32_t)offset) {
        case REG_MAGIC:          return VENDOR_DEV_MAGIC;
        case REG_SEED:           return d->seed;
        case REG_SRC_LO:         return (uint32_t)d->src_addr;
        case REG_SRC_HI:         return (uint32_t)(d->src_addr >> 32);
        case REG_DST_LO:         return (uint32_t)d->dst_addr;
        case REG_DST_HI:         return (uint32_t)(d->dst_addr >> 32);
        case REG_LEN:            return d->byte_len;
        case REG_STATUS:         return d->status;
        case REG_CRC_RESULT:     return d->crc_result;
        case REG_TIMER_DELTA_NS: return d->timer_delta_ns;
        case REG_IRQ_COUNT:      return d->irq_count;
        default:                 return 0ULL;
    }
}

static void vendor_mmio_write(void *ctx, uint64_t offset, uint32_t width, uint64_t value) {
    vendor_crc_timer_t *d = (vendor_crc_timer_t *)ctx;
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;

    switch ((uint32_t)offset) {
        case REG_SEED:
            d->seed = v;
            break;
        case REG_SRC_LO:
            d->src_addr = (d->src_addr & 0xFFFFFFFF00000000ULL) | (uint64_t)v;
            break;
        case REG_SRC_HI:
            d->src_addr = (d->src_addr & 0x00000000FFFFFFFFULL) | ((uint64_t)v << 32);
            break;
        case REG_DST_LO:
            d->dst_addr = (d->dst_addr & 0xFFFFFFFF00000000ULL) | (uint64_t)v;
            break;
        case REG_DST_HI:
            d->dst_addr = (d->dst_addr & 0x00000000FFFFFFFFULL) | ((uint64_t)v << 32);
            break;
        case REG_LEN:
            d->byte_len = v;
            break;
        case REG_TIMER_DELTA_NS:
            d->timer_delta_ns = v;
            break;
        case REG_CTRL:
            if ((v & CTRL_IRQ_ACK) != 0U) {
                d->status &= ~STATUS_TIMER_FIRED;
                vendor_clear_irq(d);
            }
            if ((v & CTRL_TIMER_ARM) != 0U) {
                d->timer_deadline_ns = d->last_now_ns + (uint64_t)d->timer_delta_ns;
                d->timer_irq_en = ((v & CTRL_IRQ_ENABLE) != 0U);
                d->status = (d->status & ~STATUS_TIMER_FIRED) | STATUS_TIMER_ARMED;
            }
            if ((v & CTRL_DMA_START) != 0U) {
                d->status &= ~(STATUS_DMA_DONE | STATUS_DMA_ERROR);
                if (d->byte_len > VENDOR_DMA_MAX_BYTES) {
                    d->status |= STATUS_DMA_ERROR;
                    break;
                }
                uint8_t chunk_buf[512];
                uint32_t crc = d->seed;
                uint32_t done = 0U;
                bool ok = true;
                while (done < d->byte_len) {
                    uint32_t n = d->byte_len - done;
                    if (n > sizeof(chunk_buf)) n = (uint32_t)sizeof(chunk_buf);
                    if (!d->host->phys_read(d->machine, d->src_addr + done, chunk_buf, n)) {
                        ok = false;
                        break;
                    }
                    crc = crc32_ieee_update(crc, chunk_buf, n);
                    done += n;
                }
                crc ^= 0xFFFFFFFFU;
                if (ok && (v & CTRL_DMA_WRITEBACK) != 0U) {
                    uint8_t out_le[4] = {
                        (uint8_t)(crc & 0xFFU),
                        (uint8_t)((crc >> 8) & 0xFFU),
                        (uint8_t)((crc >> 16) & 0xFFU),
                        (uint8_t)((crc >> 24) & 0xFFU),
                    };
                    if (!d->host->phys_write(d->machine, d->dst_addr, out_le, sizeof(out_le))) {
                        ok = false;
                    }
                }
                if (ok) {
                    d->crc_result = crc;
                    d->status |= STATUS_DMA_DONE;
                    if ((v & CTRL_IRQ_ENABLE) != 0U) {
                        vendor_raise_irq(d);
                    }
                } else {
                    d->status |= STATUS_DMA_ERROR;
                }
            }
            break;
        default:
            break;
    }
}

static void vendor_reset(void *ctx) {
    vendor_crc_timer_t *d = (vendor_crc_timer_t *)ctx;
    d->src_addr = 0ULL;
    d->dst_addr = 0ULL;
    d->byte_len = 0U;
    d->status = 0U;
    d->crc_result = 0U;
    d->timer_delta_ns = 0U;
    d->timer_irq_en = false;
    d->timer_deadline_ns = 0ULL;
    vendor_clear_irq(d);
}

static void vendor_tick(void *ctx, uint64_t now_ns) {
    vendor_crc_timer_t *d = (vendor_crc_timer_t *)ctx;
    d->last_now_ns = now_ns;
    if ((d->status & STATUS_TIMER_ARMED) != 0U && now_ns >= d->timer_deadline_ns) {
        d->status = (d->status & ~STATUS_TIMER_ARMED) | STATUS_TIMER_FIRED;
        if (d->timer_irq_en) {
            vendor_raise_irq(d);
        }
    }
}

static void vendor_emit_fdt(void *ctx, const ocriscv_device_t *dev, ocriscv_fdt_writer_t *w) {
    vendor_crc_timer_t *d = (vendor_crc_timer_t *)ctx;
    char node_name[64];
    snprintf(node_name, sizeof(node_name), "crc-timer@%" PRIx64, dev->base);
    d->host->fdt_begin_node(w, node_name);
    d->host->fdt_prop_string(w, "compatible", "vendor,crc-timer-v1");
    d->host->fdt_prop_reg(w, dev->base, dev->size);
    if (d->irq > 0) {
        d->host->fdt_prop_plic_irq(w, (uint32_t)d->irq);
    }
    d->host->fdt_prop_u32(w, "vendor,seed", d->seed);
    d->host->fdt_end_node(w);
}

typedef struct {
    uint32_t magic;
    uint32_t seed;
    uint64_t src_addr;
    uint64_t dst_addr;
    uint32_t byte_len;
    uint32_t status;
    uint32_t crc_result;
    uint32_t timer_delta_ns;
    uint32_t irq_count;
    uint32_t timer_irq_en;
    uint64_t last_now_ns;
    uint64_t timer_deadline_ns;
} vendor_snapshot_v1_t;

static bool vendor_save_state(void *ctx, uint8_t **out_data, size_t *out_len) {
    vendor_crc_timer_t *d = (vendor_crc_timer_t *)ctx;
    vendor_snapshot_v1_t *s = (vendor_snapshot_v1_t *)malloc(sizeof(*s));
    if (s == NULL) return false;
    s->magic = VENDOR_DEV_MAGIC;
    s->seed = d->seed;
    s->src_addr = d->src_addr;
    s->dst_addr = d->dst_addr;
    s->byte_len = d->byte_len;
    s->status = d->status;
    s->crc_result = d->crc_result;
    s->timer_delta_ns = d->timer_delta_ns;
    s->irq_count = d->irq_count;
    s->timer_irq_en = d->timer_irq_en ? 1U : 0U;
    s->last_now_ns = d->last_now_ns;
    s->timer_deadline_ns = d->timer_deadline_ns;
    *out_data = (uint8_t *)s;
    *out_len = sizeof(*s);
    return true;
}

static bool vendor_load_state(void *ctx, const uint8_t *data, size_t len) {
    vendor_crc_timer_t *d = (vendor_crc_timer_t *)ctx;
    if (data == NULL || len != sizeof(vendor_snapshot_v1_t)) return false;
    vendor_snapshot_v1_t s;
    memcpy(&s, data, sizeof(s));
    if (s.magic != VENDOR_DEV_MAGIC) return false;
    d->seed = s.seed;
    d->src_addr = s.src_addr;
    d->dst_addr = s.dst_addr;
    d->byte_len = s.byte_len;
    d->status = s.status;
    d->crc_result = s.crc_result;
    d->timer_delta_ns = s.timer_delta_ns;
    d->irq_count = s.irq_count;
    d->timer_irq_en = (s.timer_irq_en != 0U);
    d->last_now_ns = s.last_now_ns;
    d->timer_deadline_ns = s.timer_deadline_ns;
    if (d->plic != NULL && d->irq > 0) {
        d->host->set_irq_level(d->plic, d->irq, (d->status & STATUS_IRQ_PENDING) != 0U);
    }
    return true;
}

static const ocriscv_device_ops_t k_vendor_crc_timer_ops = {
    .read = vendor_mmio_read,
    .write = vendor_mmio_write,
    .reset = vendor_reset,
    .tick = vendor_tick,
    .emit_fdt = vendor_emit_fdt,
    .save_state = vendor_save_state,
    .load_state = vendor_load_state,
};

static void vendor_destroy_owned(void *owner) {
    free(owner);
}

/* ============================================================================
 * 4. FDT / `.board` Driver Probe Factory
 * ========================================================================== */

static bool vendor_crc_timer_probe(const ocriscv_driver_probe_ctx_t *ctx, void *driver_user) {
    vendor_plugin_global_t *g = (vendor_plugin_global_t *)driver_user;
    vendor_crc_timer_t *d = (vendor_crc_timer_t *)calloc(1U, sizeof(*d));
    if (d == NULL) return false;

    d->host = g->host;
    d->machine = ctx->machine;
    d->plic = ctx->plic;
    d->irq = ctx->irq;
    d->seed = 0xFFFFFFFFU;

    /* 1. Prefer FDT property `vendor,seed` when instantiated from --board-dtb */
    uint32_t fdt_seed = 0U;
    if (g->host->fdt_prop_read_u32(ctx, "vendor,seed", &fdt_seed)) {
        d->seed = fdt_seed;
    } else if (ctx->args != NULL) {
        /* 2. Fall back to `.board` manifest `device = ...:seed=0x...` argument */
        const char *sp = strstr(ctx->args, "seed=");
        if (sp != NULL) {
            d->seed = (uint32_t)strtoull(sp + 5, NULL, 0);
        }
    }

    snprintf(d->name_buf, sizeof(d->name_buf), "vendor-crc-timer");
    d->dev.ops = &k_vendor_crc_timer_ops;
    d->dev.ctx = d;
    d->dev.base = ctx->reg_base;
    d->dev.size = (ctx->reg_size != 0ULL) ? ctx->reg_size : 0x1000ULL;
    d->dev.name = d->name_buf;

    if (!g->host->add_owned_device(ctx->machine, &d->dev, vendor_destroy_owned, d)) {
        free(d);
        return false;
    }
    return true;
}

/* ============================================================================
 * 5. Custom Instruction (`custom-0` / `0x0B`) & Custom CSR (`0x810`)
 * ========================================================================== */

static bool vendor_custom0_insn(ocriscv_machine_t *m, uint32_t hart, uint32_t insn,
                                void *user, uint64_t *io_next_pc) {
    (void)io_next_pc;
    vendor_plugin_global_t *g = (vendor_plugin_global_t *)user;
    uint32_t funct3 = (insn >> 12) & 0x7U;
    uint32_t funct7 = (insn >> 25) & 0x7FU;
    if (funct3 != 0U || funct7 != 0x01U) {
        /* Unrecognized sub-encoding raises a precise Illegal Instruction trap */
        return false;
    }

    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    if (rd != 0U) {
        uint64_t v1 = g->host->get_reg(m, hart, rs1);
        uint64_t v2 = g->host->get_reg(m, hart, rs2);
        uint64_t key = (hart < 8U) ? g->csr_key[hart] : g->default_csr_key;
        uint64_t out = (uint64_t)bitrev32_u((uint32_t)v1) ^ v2 ^ key;
        g->host->set_reg(m, hart, rd, out);
    }
    return true;
}

static bool vendor_csr_read(ocriscv_machine_t *m, uint32_t hart, uint32_t csr,
                            int priv, void *user, uint64_t *out_value) {
    (void)m;
    (void)priv;
    vendor_plugin_global_t *g = (vendor_plugin_global_t *)user;
    if (csr != VENDOR_CUSTOM_CSR_KEY) return false;
    *out_value = (hart < 8U) ? g->csr_key[hart] : g->default_csr_key;
    return true;
}

static bool vendor_csr_write(ocriscv_machine_t *m, uint32_t hart, uint32_t csr,
                             int priv, uint64_t value, void *user) {
    (void)m;
    (void)priv;
    vendor_plugin_global_t *g = (vendor_plugin_global_t *)user;
    if (csr != VENDOR_CUSTOM_CSR_KEY) return false;
    if (hart < 8U) g->csr_key[hart] = value;
    return true;
}

static bool vendor_on_machine_init(ocriscv_machine_t *m, ocriscv_plic_t *plic, void *user) {
    (void)plic;
    vendor_plugin_global_t *g = (vendor_plugin_global_t *)user;
    for (unsigned h = 0U; h < 8U; ++h) {
        g->csr_key[h] = g->default_csr_key;
    }
    return g->host->register_custom_insn(m, 0U, vendor_custom0_insn, g) &&
           g->host->register_custom_csr(m, vendor_csr_read, vendor_csr_write, g);
}

/* ============================================================================
 * 6. Plugin Entry Point (`ocriscv_plugin_init`)
 * ========================================================================== */

OCRISCV_PLUGIN_EXPORT bool ocriscv_plugin_init(const ocriscv_host_api_t *host,
                                               const char *plugin_args) {
    if (host == NULL || host->abi_version != OCRISCV_PLUGIN_ABI_VERSION) {
        return false;
    }

    memset(&g_vendor, 0, sizeof(g_vendor));
    g_vendor.host = host;
    g_vendor.default_csr_key = 0x55AA55AAULL;

    if (plugin_args != NULL) {
        const char *kp = strstr(plugin_args, "key=");
        if (kp != NULL) {
            g_vendor.default_csr_key = (uint64_t)strtoull(kp + 4, NULL, 0);
        }
    }

    ocriscv_cpu_profile_t prof;
    memset(&prof, 0, sizeof(prof));
    prof.name = "vendor-rv64-core";
    prof.description = "Vendor custom RV64GCV + Zba/Zbb/Zbs + Zicond + Sstc SoC core";
    prof.isa.ext_mask = OCRISCV_EXT_RV64GCV_DEFAULT | OCRISCV_EXT_SSTC;
    prof.isa.priv_mask = OCRISCV_PRIV_MSU;
    prof.isa.mmu_modes = OCRISCV_MMU_BARE | OCRISCV_MMU_SV39 | OCRISCV_MMU_SV48;
    prof.isa.vlen_bits = 128U;
    prof.isa.cbom_bytes = 64U;
    prof.isa.mvendorid = 0x050CULL;
    prof.isa.marchid = 0x20270001ULL;
    prof.isa.mimpid = 0x00010000ULL;

    if (!host->register_cpu_profile(&prof)) return false;
    if (!host->register_driver("vendor,crc-timer-v1", vendor_crc_timer_probe, &g_vendor)) return false;
    if (!host->register_machine_init(vendor_on_machine_init, &g_vendor)) return false;
    return true;
}

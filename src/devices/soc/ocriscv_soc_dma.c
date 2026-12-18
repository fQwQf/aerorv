/* Canonical plugin peripheral reference: SoC DMA & IEEE-802.3 CRC32 offload engine
 * demonstrating MMIO registers, SMC-coherent guest RAM DMA, PLIC IRQ assertion,
 * self-describing FDT node emission, and OCRSNAP1 state serialization. */
#include "ocriscv_platform_internal.h"
#include "ocriscv_snap_codec.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct ocriscv_soc_dma {
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    uint64_t src_addr;
    uint64_t dst_addr;
    uint32_t length;
    uint32_t fill_value;
    uint32_t ctrl;
    uint32_t status;
    uint32_t crc_result;
    uint32_t xfer_count;
    ocriscv_device_t dev;
};

static uint32_t crc32_ieee_step(uint32_t crc_init, const uint8_t *buf, size_t len) {
    uint32_t crc = ~crc_init;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint32_t)buf[i];
        for (unsigned b = 0U; b < 8U; ++b) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

static void soc_dma_sync_irq(ocriscv_soc_dma_t *d) {
    if (d == NULL || d->plic == NULL || d->irq <= 0) return;
    bool irq_en = (d->ctrl & OCRISCV_SOC_DMA_CTRL_IRQ_EN) != 0U;
    bool done_or_err = (d->status & (OCRISCV_SOC_DMA_STATUS_DONE | OCRISCV_SOC_DMA_STATUS_ERR)) != 0U;
    bool assert_line = irq_en && done_or_err;
    if (assert_line) {
        d->status |= OCRISCV_SOC_DMA_STATUS_IRQ_PENDING;
    } else {
        d->status &= ~OCRISCV_SOC_DMA_STATUS_IRQ_PENDING;
    }
    ocriscv_plic_set_irq_level(d->plic, d->irq, assert_line);
}

static void soc_dma_execute(ocriscv_soc_dma_t *d, uint32_t cmd) {
    if (d == NULL || d->machine == NULL) return;
    uint32_t op = (cmd >> 1) & 0x3U;
    uint8_t scratch[4096];
    bool ok = true;

    if (op == OCRISCV_SOC_DMA_OP_MEMCPY) {
        uint64_t rem = d->length;
        uint64_t s = d->src_addr;
        uint64_t dst = d->dst_addr;
        /* Handle overlapping forward copies safely via temporary heap buffer when needed */
        if (rem > 0ULL && dst > s && dst - s < rem) {
            if (rem > (64ULL << 20)) {
                ok = false;
            } else {
                uint8_t *tmp = (uint8_t *)malloc((size_t)rem);
                if (tmp == NULL) {
                    ok = false;
                } else {
                    ok = ocriscv_ram_read(d->machine, s, tmp, (size_t)rem) &&
                         ocriscv_ram_write(d->machine, dst, tmp, (size_t)rem);
                    free(tmp);
                }
            }
        } else {
            while (rem > 0ULL) {
                size_t chunk = (rem > sizeof(scratch)) ? sizeof(scratch) : (size_t)rem;
                if (!ocriscv_ram_read(d->machine, s, scratch, chunk) ||
                    !ocriscv_ram_write(d->machine, dst, scratch, chunk)) {
                    ok = false;
                    break;
                }
                s += chunk;
                dst += chunk;
                rem -= chunk;
            }
        }
    } else if (op == OCRISCV_SOC_DMA_OP_MEMSET) {
        uint8_t byte_val = (uint8_t)(d->fill_value & 0xFFU);
        if (byte_val == 0U && d->length > 0U) {
            ok = ocriscv_ram_zero(d->machine, d->dst_addr, (size_t)d->length);
        } else {
            memset(scratch, byte_val, sizeof(scratch));
            uint64_t rem = d->length;
            uint64_t dst = d->dst_addr;
            while (rem > 0ULL) {
                size_t chunk = (rem > sizeof(scratch)) ? sizeof(scratch) : (size_t)rem;
                if (!ocriscv_ram_write(d->machine, dst, scratch, chunk)) {
                    ok = false;
                    break;
                }
                dst += chunk;
                rem -= chunk;
            }
        }
    } else if (op == OCRISCV_SOC_DMA_OP_CRC32) {
        uint32_t crc = d->fill_value;
        uint64_t rem = d->length;
        uint64_t s = d->src_addr;
        while (rem > 0ULL) {
            size_t chunk = (rem > sizeof(scratch)) ? sizeof(scratch) : (size_t)rem;
            if (!ocriscv_ram_read(d->machine, s, scratch, chunk)) {
                ok = false;
                break;
            }
            crc = crc32_ieee_step(crc, scratch, chunk);
            s += chunk;
            rem -= chunk;
        }
        if (ok) d->crc_result = crc;
    } else {
        ok = false;
    }

    if (ok) {
        d->status = (d->status & ~OCRISCV_SOC_DMA_STATUS_ERR) | OCRISCV_SOC_DMA_STATUS_DONE;
        d->xfer_count++;
    } else {
        d->status = (d->status & ~OCRISCV_SOC_DMA_STATUS_DONE) | OCRISCV_SOC_DMA_STATUS_ERR;
    }
    soc_dma_sync_irq(d);
}

static uint32_t soc_dma_read32(const ocriscv_soc_dma_t *d, uint64_t off) {
    switch (off) {
        case OCRISCV_SOC_DMA_REG_MAGIC:      return OCRISCV_SOC_DMA_MAGIC;
        case OCRISCV_SOC_DMA_REG_VERSION:    return 0x00010000U;
        case OCRISCV_SOC_DMA_REG_SRC_LO:     return (uint32_t)(d->src_addr & 0xFFFFFFFFULL);
        case OCRISCV_SOC_DMA_REG_SRC_HI:     return (uint32_t)(d->src_addr >> 32);
        case OCRISCV_SOC_DMA_REG_DST_LO:     return (uint32_t)(d->dst_addr & 0xFFFFFFFFULL);
        case OCRISCV_SOC_DMA_REG_DST_HI:     return (uint32_t)(d->dst_addr >> 32);
        case OCRISCV_SOC_DMA_REG_LEN:        return d->length;
        case OCRISCV_SOC_DMA_REG_FILL:       return d->fill_value;
        case OCRISCV_SOC_DMA_REG_CTRL:       return d->ctrl;
        case OCRISCV_SOC_DMA_REG_STATUS:     return d->status;
        case OCRISCV_SOC_DMA_REG_CRC_RESULT: return d->crc_result;
        case OCRISCV_SOC_DMA_REG_XFER_COUNT: return d->xfer_count;
        default:                             return 0U;
    }
}

static void soc_dma_write32(ocriscv_soc_dma_t *d, uint64_t off, uint32_t val) {
    switch (off) {
        case OCRISCV_SOC_DMA_REG_SRC_LO:
            d->src_addr = (d->src_addr & 0xFFFFFFFF00000000ULL) | (uint64_t)val;
            break;
        case OCRISCV_SOC_DMA_REG_SRC_HI:
            d->src_addr = (d->src_addr & 0x00000000FFFFFFFFULL) | ((uint64_t)val << 32);
            break;
        case OCRISCV_SOC_DMA_REG_DST_LO:
            d->dst_addr = (d->dst_addr & 0xFFFFFFFF00000000ULL) | (uint64_t)val;
            break;
        case OCRISCV_SOC_DMA_REG_DST_HI:
            d->dst_addr = (d->dst_addr & 0x00000000FFFFFFFFULL) | ((uint64_t)val << 32);
            break;
        case OCRISCV_SOC_DMA_REG_LEN:
            d->length = val;
            break;
        case OCRISCV_SOC_DMA_REG_FILL:
            d->fill_value = val;
            break;
        case OCRISCV_SOC_DMA_REG_CTRL:
            /* Retain IRQ_EN & OP mode; START and IRQ_ACK are self-clearing triggers */
            d->ctrl = val & (OCRISCV_SOC_DMA_CTRL_IRQ_EN | (0x3U << 1));
            if ((val & OCRISCV_SOC_DMA_CTRL_IRQ_ACK) != 0U) {
                d->status &= ~(OCRISCV_SOC_DMA_STATUS_DONE | OCRISCV_SOC_DMA_STATUS_ERR);
                soc_dma_sync_irq(d);
            }
            if ((val & OCRISCV_SOC_DMA_CTRL_START) != 0U) {
                soc_dma_execute(d, val);
            } else {
                soc_dma_sync_irq(d);
            }
            break;
        case OCRISCV_SOC_DMA_REG_STATUS:
            /* W1C on DONE and ERR bits */
            d->status &= ~(val & (OCRISCV_SOC_DMA_STATUS_DONE | OCRISCV_SOC_DMA_STATUS_ERR));
            soc_dma_sync_irq(d);
            break;
        default:
            break;
    }
}

static uint64_t soc_dma_read_op(void *ctx, uint64_t offset, uint32_t width) {
    const ocriscv_soc_dma_t *d = (const ocriscv_soc_dma_t *)ctx;
    if (d == NULL) return 0ULL;
    if (width == 8U && (offset & 7ULL) == 0ULL) {
        uint64_t lo = (uint64_t)soc_dma_read32(d, offset);
        uint64_t hi = (uint64_t)soc_dma_read32(d, offset + 4ULL);
        return lo | (hi << 32);
    }
    if (width == 4U && (offset & 3ULL) == 0ULL) {
        return (uint64_t)soc_dma_read32(d, offset);
    }
    uint64_t word = (uint64_t)soc_dma_read32(d, offset & ~3ULL);
    uint32_t shift = (uint32_t)((offset & 3ULL) * 8ULL);
    uint64_t mask = (width == 1U) ? 0xFFULL : 0xFFFFULL;
    return (word >> shift) & mask;
}

static void soc_dma_write_op(void *ctx, uint64_t offset, uint32_t width, uint64_t value) {
    ocriscv_soc_dma_t *d = (ocriscv_soc_dma_t *)ctx;
    if (d == NULL) return;
    if (width == 8U && (offset & 7ULL) == 0ULL) {
        soc_dma_write32(d, offset, (uint32_t)(value & 0xFFFFFFFFULL));
        soc_dma_write32(d, offset + 4ULL, (uint32_t)(value >> 32));
        return;
    }
    if (width == 4U && (offset & 3ULL) == 0ULL) {
        soc_dma_write32(d, offset, (uint32_t)value);
    }
}

static void soc_dma_reset_op(void *ctx) {
    ocriscv_soc_dma_t *d = (ocriscv_soc_dma_t *)ctx;
    if (d == NULL) return;
    d->src_addr = 0ULL;
    d->dst_addr = 0ULL;
    d->length = 0U;
    d->fill_value = 0U;
    d->ctrl = 0U;
    d->status = 0U;
    d->crc_result = 0U;
    d->xfer_count = 0U;
    soc_dma_sync_irq(d);
}

static void soc_dma_emit_fdt_op(void *ctx, const ocriscv_device_t *dev, ocriscv_fdt_writer_t *fdt) {
    const ocriscv_soc_dma_t *d = (const ocriscv_soc_dma_t *)ctx;
    if (d == NULL || dev == NULL || fdt == NULL) return;
    char node_name[64];
    snprintf(node_name, sizeof(node_name), "dma@%llx", (unsigned long long)dev->base);
    ocriscv_fdt_begin_node(fdt, node_name);
    ocriscv_fdt_prop_string(fdt, "compatible", "ocriscv,soc-dma-1.0");
    ocriscv_fdt_prop_reg(fdt, dev->base, dev->size);
    ocriscv_fdt_prop_empty(fdt, "dma-coherent");
    if (d->irq > 0) {
        ocriscv_fdt_prop_plic_irq(fdt, (uint32_t)d->irq);
    }
    ocriscv_fdt_end_node(fdt);
}

static bool soc_dma_save_op(void *ctx, uint8_t **out_data, size_t *out_len) {
    const ocriscv_soc_dma_t *d = (const ocriscv_soc_dma_t *)ctx;
    if (d == NULL) return false;
    snapw_t w;
    memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x444D4131U); /* "DMA1" */
    snapw_u64(&w, d->src_addr);
    snapw_u64(&w, d->dst_addr);
    snapw_u32(&w, d->length);
    snapw_u32(&w, d->fill_value);
    snapw_u32(&w, d->ctrl);
    snapw_u32(&w, d->status);
    snapw_u32(&w, d->crc_result);
    snapw_u32(&w, d->xfer_count);
    return snapw_finish(&w, out_data, out_len);
}

static bool soc_dma_load_op(void *ctx, const uint8_t *data, size_t len) {
    ocriscv_soc_dma_t *d = (ocriscv_soc_dma_t *)ctx;
    if (d == NULL) return false;
    snapr_t r;
    snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x444D4131U) return false;
    d->src_addr = snapr_u64(&r);
    d->dst_addr = snapr_u64(&r);
    d->length = snapr_u32(&r);
    d->fill_value = snapr_u32(&r);
    d->ctrl = snapr_u32(&r);
    d->status = snapr_u32(&r);
    d->crc_result = snapr_u32(&r);
    d->xfer_count = snapr_u32(&r);
    if (r.fail) return false;
    soc_dma_sync_irq(d);
    return true;
}

static const ocriscv_device_ops_t k_soc_dma_ops = {
    .read = soc_dma_read_op,
    .write = soc_dma_write_op,
    .reset = soc_dma_reset_op,
    .tick = NULL,
    .emit_fdt = soc_dma_emit_fdt_op,
    .save_state = soc_dma_save_op,
    .load_state = soc_dma_load_op,
};

ocriscv_soc_dma_t *ocriscv_soc_dma_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                          int irq, uint64_t base_addr) {
    if (machine == NULL) return NULL;
    ocriscv_soc_dma_t *d = (ocriscv_soc_dma_t *)calloc(1U, sizeof(*d));
    if (d == NULL) return NULL;
    d->machine = machine;
    d->plic = plic;
    d->irq = irq;
    d->dev.ops = &k_soc_dma_ops;
    d->dev.ctx = d;
    d->dev.base = (base_addr != 0ULL) ? base_addr : OCRISCV_SOC_DMA_BASE_ADDR;
    d->dev.size = OCRISCV_SOC_DMA_SIZE;
    d->dev.name = "soc-dma";
    return d;
}

void ocriscv_soc_dma_destroy(ocriscv_soc_dma_t *dma) {
    free(dma);
}

ocriscv_device_t *ocriscv_soc_dma_device(ocriscv_soc_dma_t *dma) {
    return dma != NULL ? &dma->dev : NULL;
}

uint32_t ocriscv_soc_dma_xfer_count(const ocriscv_soc_dma_t *dma) {
    return dma != NULL ? dma->xfer_count : 0U;
}

uint32_t ocriscv_soc_dma_last_crc32(const ocriscv_soc_dma_t *dma) {
    return dma != NULL ? dma->crc_result : 0U;
}

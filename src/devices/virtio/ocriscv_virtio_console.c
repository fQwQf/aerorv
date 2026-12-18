/* Pure-C VirtIO-MMIO v2 console device core. */
#include "ocriscv_virtio_common.h"
#include "ocriscv_snap_codec.h"
#include <stdio.h>
#include <stdlib.h>

#define VCON_MAGIC 0x74726976U
#define VCON_DEVICE_ID 3U
#define VCON_VENDOR 0x554D4551U
#define VCON_QUEUE_RX 0U
#define VCON_QUEUE_TX 1U
#define VCON_NUM_QUEUES 2U
#define VCON_QUEUE_NUM_MAX 256U
#define VCON_RX_BUF_SIZE 16384U
#define VCON_MAX_TX_CHUNK 65536U
#define VCON_F_VERSION_1 (1ULL << 32)
#define VCON_F_SIZE (1ULL << 0)
#define VCON_F_EMERG_WRITE (1ULL << 2)
#define VCON_S_DRIVER_OK 0x04U
#define VCON_INT_VRING 1U
#define VCON_INT_CONFIG 2U
#define VCON_REG_BASE 0x100ULL

struct ocriscv_virtio_console {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    uint8_t *rx_buf;
    uint32_t rx_head, rx_tail, rx_count;
    uint32_t cols, rows;
    ocriscv_vqueue_t queues[VCON_NUM_QUEUES];
    uint32_t status, dev_feat_sel, drv_feat_sel;
    uint64_t drv_feat;
    uint32_t queue_sel, irq_status, cfg_gen;
    bool tx_activity;
    ocriscv_console_tx_fn tx_fn;
    void *tx_user;
};

static void vcon_update_irq(ocriscv_virtio_console_t *c) {
    if (c->plic) ocriscv_plic_set_irq_level(c->plic, c->irq, c->irq_status != 0);
}
static void vcon_enqueue_rx_locked(ocriscv_virtio_console_t *c, uint8_t b) {
    if (c->rx_count >= VCON_RX_BUF_SIZE) return;
    c->rx_buf[c->rx_tail] = b;
    c->rx_tail = (c->rx_tail + 1U) % VCON_RX_BUF_SIZE;
    c->rx_count++;
}
static int vcon_dequeue_rx_locked(ocriscv_virtio_console_t *c) {
    if (c->rx_count == 0U) return -1;
    int b = c->rx_buf[c->rx_head];
    c->rx_head = (c->rx_head + 1U) % VCON_RX_BUF_SIZE;
    c->rx_count--;
    return b;
}
static uint64_t vcon_features(const ocriscv_virtio_console_t *c) {
    (void)c;
    return VCON_F_VERSION_1 | VCON_F_SIZE | VCON_F_EMERG_WRITE;
}
static ocriscv_vqueue_t *vcon_selected_queue(ocriscv_virtio_console_t *c) {
    return c->queue_sel < VCON_NUM_QUEUES ? &c->queues[c->queue_sel] : NULL;
}
static uint8_t vcon_config_byte(const ocriscv_virtio_console_t *c, int off) {
    switch (off) {
    case 0: return (uint8_t)(c->cols & 0xFFU);
    case 1: return (uint8_t)((c->cols >> 8) & 0xFFU);
    case 2: return (uint8_t)(c->rows & 0xFFU);
    case 3: return (uint8_t)((c->rows >> 8) & 0xFFU);
    case 4: return 1U;
    default: return 0U;
    }
}
static void vcon_flush_rx_locked(ocriscv_virtio_console_t *c) {
    ocriscv_vqueue_t *rx = &c->queues[VCON_QUEUE_RX];
    if (!rx->ready || rx->num == 0U || c->rx_count == 0U) return;
    bool any = false;
    uint32_t maxit = rx->num ? rx->num : 1U;
    for (uint32_t it = 0; it < maxit && c->rx_count > 0U; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(c->machine, rx, &head)) break;
        ocriscv_vdesc_t descs[256];
        size_t n = ovq_fetch_chain(c->machine, rx, head, descs, 256U);
        uint32_t written = 0;
        for (size_t i = 0; i < n && c->rx_count > 0U; ++i) {
            if ((descs[i].flags & 2U) == 0U || descs[i].len == 0U) continue;
            uint32_t count = descs[i].len < c->rx_count ? descs[i].len : c->rx_count;
            uint8_t tmp[512];
            uint32_t left = count, pos = 0;
            while (left > 0U) {
                uint32_t chunk = left > sizeof(tmp) ? (uint32_t)sizeof(tmp) : left;
                for (uint32_t k = 0; k < chunk; ++k) {
                    int b = vcon_dequeue_rx_locked(c);
                    tmp[k] = b < 0 ? 0 : (uint8_t)b;
                }
                ocriscv_ram_write(c->machine, descs[i].addr + pos, tmp, chunk);
                pos += chunk; left -= chunk;
            }
            written += count;
        }
        ovq_push_used(c->machine, rx, head, written);
        any = true;
    }
    if (any) { c->irq_status |= VCON_INT_VRING; vcon_update_irq(c); }
}
static void vcon_process_tx(ocriscv_virtio_console_t *c) {
    ocriscv_vqueue_t *tx = &c->queues[VCON_QUEUE_TX];
    if (!tx->ready || tx->num == 0U) return;
    bool any = false;
    ocriscv_console_tx_fn fn = c->tx_fn;
    void *user = c->tx_user;
    uint32_t maxit = tx->num ? tx->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(c->machine, tx, &head)) break;
        ocriscv_vdesc_t descs[256];
        size_t n = ovq_fetch_chain(c->machine, tx, head, descs, 256U);
        size_t total = 0;
        for (size_t i = 0; i < n; ++i) {
            if ((descs[i].flags & 2U) || descs[i].len == 0U) continue;
            total += descs[i].len > VCON_MAX_TX_CHUNK - total ? VCON_MAX_TX_CHUNK - total : descs[i].len;
            if (total >= VCON_MAX_TX_CHUNK) break;
        }
        if (total > 0U) {
            uint8_t *raw = (uint8_t *)malloc(total);
            if (raw != NULL) {
                size_t pos = 0;
                for (size_t i = 0; i < n && pos < total; ++i) {
                    if ((descs[i].flags & 2U) || descs[i].len == 0U) continue;
                    size_t take = descs[i].len < total - pos ? descs[i].len : total - pos;
                    if (!ocriscv_ram_read(c->machine, descs[i].addr, raw + pos, take)) break;
                    pos += take;
                }
                c->tx_activity = true;
                if (fn != NULL && pos > 0U) fn(user, raw, pos);
                free(raw);
            }
        }
        ovq_push_used(c->machine, tx, head, 0);
        any = true;
    }
    if (any) { c->irq_status |= VCON_INT_VRING; vcon_update_irq(c); }
}
static void vcon_reset_internal(ocriscv_virtio_console_t *c) {
    c->status = 0; c->dev_feat_sel = 0; c->drv_feat = 0; c->drv_feat_sel = 0;
    c->queue_sel = 0; c->irq_status = 0; c->tx_activity = false;
    c->rx_head = c->rx_tail = c->rx_count = 0;
    memset(c->queues, 0, sizeof(c->queues));
    vcon_update_irq(c);
}
static uint64_t vcon_read(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_virtio_console_t *c = (ocriscv_virtio_console_t *)ctx;
    if (width == 1U) {
        if (off >= VCON_REG_BASE) return vcon_config_byte(c, (int)(off - VCON_REG_BASE));
        uint32_t w = (uint32_t)vcon_read(ctx, off & ~3ULL, 4U);
        return (w >> ((off & 3ULL) * 8ULL)) & 0xFFU;
    }
    if (width == 2U) {
        if (off >= VCON_REG_BASE) {
            int base = (int)(off - VCON_REG_BASE);
            return (uint32_t)vcon_config_byte(c, base) | ((uint32_t)vcon_config_byte(c, base + 1) << 8);
        }
        uint32_t w = (uint32_t)vcon_read(ctx, off & ~3ULL, 4U);
        return (w >> ((off & 2ULL) * 8ULL)) & 0xFFFFU;
    }
    if (width == 8U) {
        uint64_t lo = vcon_read(ctx, off, 4U) & 0xFFFFFFFFULL;
        uint64_t hi = vcon_read(ctx, off + 4ULL, 4U) & 0xFFFFFFFFULL;
        return lo | (hi << 32);
    }
    if (off >= VCON_REG_BASE) {
        int base = (int)(off - VCON_REG_BASE);
        return (uint64_t)vcon_config_byte(c, base) | ((uint64_t)vcon_config_byte(c, base + 1) << 8) |
               ((uint64_t)vcon_config_byte(c, base + 2) << 16) | ((uint64_t)vcon_config_byte(c, base + 3) << 24);
    }
    ocriscv_vqueue_t *q = vcon_selected_queue(c);
    switch (off) {
    case 0x000: return VCON_MAGIC;
    case 0x004: return 2U;
    case 0x008: return VCON_DEVICE_ID;
    case 0x00C: return VCON_VENDOR;
    case 0x010: { uint64_t f = vcon_features(c); return c->dev_feat_sel == 0 ? (uint32_t)f : (c->dev_feat_sel == 1 ? (uint32_t)(f >> 32) : 0U); }
    case 0x034: return q ? VCON_QUEUE_NUM_MAX : 0U;
    case 0x044: return (q && q->ready) ? 1U : 0U;
    case 0x060: return c->irq_status;
    case 0x070: return c->status;
    case 0x080: return q ? (uint32_t)q->desc_addr : 0U;
    case 0x084: return q ? (uint32_t)(q->desc_addr >> 32) : 0U;
    case 0x090: return q ? (uint32_t)q->avail_addr : 0U;
    case 0x094: return q ? (uint32_t)(q->avail_addr >> 32) : 0U;
    case 0x0A0: return q ? (uint32_t)q->used_addr : 0U;
    case 0x0A4: return q ? (uint32_t)(q->used_addr >> 32) : 0U;
    case 0x0FC: return c->cfg_gen;
    default: return 0U;
    }
}
static void vcon_emit_emerg(ocriscv_virtio_console_t *c, uint8_t b) {
    c->tx_activity = true;
    if (c->tx_fn) c->tx_fn(c->tx_user, &b, 1U);
}
static void vcon_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_virtio_console_t *c = (ocriscv_virtio_console_t *)ctx;
    if (width == 1U || width == 2U) {
        if (off == VCON_REG_BASE + 8ULL) vcon_emit_emerg(c, (uint8_t)(value & 0xFFU));
        return;
    }
    if (width == 8U) {
        vcon_write(ctx, off, 4U, value & 0xFFFFFFFFULL);
        vcon_write(ctx, off + 4ULL, 4U, value >> 32);
        return;
    }
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    if (off == VCON_REG_BASE + 8ULL) { vcon_emit_emerg(c, (uint8_t)v); return; }
    ocriscv_vqueue_t *q = vcon_selected_queue(c);
    switch (off) {
    case 0x014: c->dev_feat_sel = v; break;
    case 0x020:
        if (c->drv_feat_sel == 0) c->drv_feat = (c->drv_feat & 0xFFFFFFFF00000000ULL) | v;
        else if (c->drv_feat_sel == 1) c->drv_feat = (c->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
        break;
    case 0x024: c->drv_feat_sel = v; break;
    case 0x030: c->queue_sel = v; break;
    case 0x038: if (q) q->num = (v & 0xFFFFU) < VCON_QUEUE_NUM_MAX ? (v & 0xFFFFU) : VCON_QUEUE_NUM_MAX; break;
    case 0x044: if (q) { q->ready = (v & 1U) != 0U; if (!q->ready) { q->last_avail_idx = 0; q->last_used_idx = 0; } } break;
    case 0x050:
        if (v == VCON_QUEUE_TX) { vcon_process_tx(c); vcon_flush_rx_locked(c); }
        else if (v == VCON_QUEUE_RX) vcon_flush_rx_locked(c);
        break;
    case 0x064: c->irq_status &= ~v; vcon_update_irq(c); break;
    case 0x070:
        if (v == 0U) vcon_reset_internal(c);
        else {
            bool was_ok = (c->status & VCON_S_DRIVER_OK) != 0U;
            c->status = v & 0xFFU;
            bool is_ok = (c->status & VCON_S_DRIVER_OK) != 0U;
            if (is_ok) {
                vcon_flush_rx_locked(c);
                if (!was_ok && (c->drv_feat & VCON_F_SIZE) != 0ULL) {
                    c->irq_status |= VCON_INT_CONFIG;
                    vcon_update_irq(c);
                }
            }
        }
        break;
    case 0x080: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x084: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x090: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x094: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x0A0: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x0A4: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    default: break;
    }
}
static void vcon_reset_op(void *ctx) { vcon_reset_internal((ocriscv_virtio_console_t *)ctx); }
static void vcon_tick_op(void *ctx, uint64_t now_ns) { (void)now_ns; vcon_flush_rx_locked((ocriscv_virtio_console_t *)ctx); }
static const ocriscv_device_ops_t k_vcon_ops = {
    .read = vcon_read, .write = vcon_write, .reset = vcon_reset_op, .tick = vcon_tick_op
};
static bool vcon_snap_save(void *user, uint8_t **out, size_t *out_len) {
    ocriscv_virtio_console_t *c = (ocriscv_virtio_console_t *)user;
    if (c == NULL) return false;
    snapw_t w; memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x56434F31U); /* "VCO1" */
    snapw_u32(&w, c->cols);
    snapw_u32(&w, c->rows);
    snapw_u32(&w, c->status);
    snapw_u32(&w, c->dev_feat_sel);
    snapw_u32(&w, c->drv_feat_sel);
    snapw_u64(&w, c->drv_feat);
    snapw_u32(&w, c->queue_sel);
    snapw_u32(&w, c->irq_status);
    snapw_u32(&w, c->cfg_gen);
    snapw_u8(&w, c->tx_activity ? 1U : 0U);
    for (unsigned q = 0U; q < VCON_NUM_QUEUES; ++q) {
        snapw_u32(&w, c->queues[q].num);
        snapw_u8(&w, c->queues[q].ready ? 1U : 0U);
        snapw_u64(&w, c->queues[q].desc_addr);
        snapw_u64(&w, c->queues[q].avail_addr);
        snapw_u64(&w, c->queues[q].used_addr);
        snapw_u32(&w, c->queues[q].last_avail_idx);
        snapw_u32(&w, c->queues[q].last_used_idx);
    }
    snapw_u32(&w, c->rx_head);
    snapw_u32(&w, c->rx_tail);
    snapw_u32(&w, c->rx_count);
    snapw_put(&w, c->rx_buf, VCON_RX_BUF_SIZE);
    return snapw_finish(&w, out, out_len);
}
static bool vcon_snap_load(void *user, const uint8_t *data, size_t len) {
    ocriscv_virtio_console_t *c = (ocriscv_virtio_console_t *)user;
    if (c == NULL || data == NULL) return false;
    snapr_t r; snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x56434F31U) return false;
    c->cols = snapr_u32(&r);
    c->rows = snapr_u32(&r);
    c->status = snapr_u32(&r);
    c->dev_feat_sel = snapr_u32(&r);
    c->drv_feat_sel = snapr_u32(&r);
    c->drv_feat = snapr_u64(&r);
    c->queue_sel = snapr_u32(&r);
    c->irq_status = snapr_u32(&r);
    c->cfg_gen = snapr_u32(&r);
    c->tx_activity = snapr_u8(&r) != 0U;
    for (unsigned q = 0U; q < VCON_NUM_QUEUES; ++q) {
        c->queues[q].num = snapr_u32(&r);
        c->queues[q].ready = snapr_u8(&r) != 0U;
        c->queues[q].desc_addr = snapr_u64(&r);
        c->queues[q].avail_addr = snapr_u64(&r);
        c->queues[q].used_addr = snapr_u64(&r);
        c->queues[q].last_avail_idx = (uint16_t)snapr_u32(&r);
        c->queues[q].last_used_idx = (uint16_t)snapr_u32(&r);
    }
    c->rx_head = snapr_u32(&r);
    c->rx_tail = snapr_u32(&r);
    c->rx_count = snapr_u32(&r);
    if (r.fail || c->rx_head >= VCON_RX_BUF_SIZE || c->rx_tail >= VCON_RX_BUF_SIZE ||
        c->rx_count > VCON_RX_BUF_SIZE) return false;
    if (!snapr_get(&r, c->rx_buf, VCON_RX_BUF_SIZE)) return false;
    vcon_update_irq(c);
    return true;
}

ocriscv_virtio_console_t *ocriscv_virtio_console_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                         int irq, uint64_t base_addr,
                                                         uint32_t cols, uint32_t rows) {
    ocriscv_virtio_console_t *c = (ocriscv_virtio_console_t *)calloc(1, sizeof(*c));
    if (!c) return NULL;
    c->rx_buf = (uint8_t *)calloc(1, VCON_RX_BUF_SIZE);
    if (!c->rx_buf) { free(c); return NULL; }
    c->machine = machine; c->plic = plic; c->irq = irq;
    c->cols = cols ? cols : 80; c->rows = rows ? rows : 24;
    c->dev.ops = &k_vcon_ops; c->dev.ctx = c; c->dev.base = base_addr;
    c->dev.size = 0x1000ULL; c->dev.name = "virtio-console";
    if (machine != NULL) {
        (void)ocriscv_snapshot_register(machine, "virtio-console", c, vcon_snap_save, vcon_snap_load);
    }
    return c;
}
void ocriscv_virtio_console_destroy(ocriscv_virtio_console_t *c) { if (c) { free(c->rx_buf); free(c); } }
ocriscv_device_t *ocriscv_virtio_console_device(ocriscv_virtio_console_t *c) { return c ? &c->dev : NULL; }
void ocriscv_virtio_console_set_tx_callback(ocriscv_virtio_console_t *c, ocriscv_console_tx_fn fn, void *user) {
    if (c) { c->tx_fn = fn; c->tx_user = user; }
}
void ocriscv_virtio_console_set_size(ocriscv_virtio_console_t *c, uint32_t cols, uint32_t rows) {
    if (!c) return;
    c->cols = cols; c->rows = rows; c->cfg_gen++;
    if (c->status & VCON_S_DRIVER_OK) { c->irq_status |= VCON_INT_CONFIG; vcon_update_irq(c); }
}
size_t ocriscv_virtio_console_push_rx(ocriscv_virtio_console_t *c, const void *data, size_t len) {
    if (!c || !data) return 0;
    const uint8_t *p = (const uint8_t *)data;
    size_t n = 0;
    for (size_t i = 0; i < len; ++i) {
        if (c->rx_count >= VCON_RX_BUF_SIZE) break;
        vcon_enqueue_rx_locked(c, p[i]); n++;
    }
    if (c->status & VCON_S_DRIVER_OK) vcon_flush_rx_locked(c);
    return n;
}
size_t ocriscv_virtio_console_pending_rx(const ocriscv_virtio_console_t *c) { return c ? c->rx_count : 0U; }
size_t ocriscv_virtio_console_available_rx_space(const ocriscv_virtio_console_t *c) {
    return c ? (VCON_RX_BUF_SIZE - c->rx_count) : 0U;
}
bool ocriscv_virtio_console_driver_ready(const ocriscv_virtio_console_t *c) {
    return c && (c->status & VCON_S_DRIVER_OK) && c->queues[VCON_QUEUE_TX].ready;
}

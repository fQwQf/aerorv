/* Pure-C VirtIO-MMIO v2 network device core. */
#include "ocriscv_virtio_common.h"
#include <stdlib.h>

#define VNET_MAGIC 0x74726976U
#define VNET_DEVICE_ID 1U
#define VNET_VENDOR 0x554D4551U
#define VNET_QUEUE_RX 0U
#define VNET_QUEUE_TX 1U
#define VNET_NUM_QUEUES 2U
#define VNET_QUEUE_NUM_MAX 256U
#define VNET_HDR_SIZE 12U
#define VNET_MAX_TX (VNET_HDR_SIZE + 65536U)
#define VNET_F_VERSION_1 (1ULL << 32)
#define VNET_F_MAC (1ULL << 5)
#define VNET_F_STATUS (1ULL << 16)
#define VNET_S_LINK_UP 1U

struct ocriscv_virtio_net {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    uint8_t mac[6];
    ocriscv_vqueue_t queues[VNET_NUM_QUEUES];
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status, cfg_gen;
    uint64_t drv_feat;
    bool link_up;
    bool closed;
    ocriscv_net_backend_t *backend;
};

static void vnet_update_irq(ocriscv_virtio_net_t *n) {
    if (n->plic) ocriscv_plic_set_irq_level(n->plic, n->irq, n->irq_status != 0);
}
static uint64_t vnet_features(const ocriscv_virtio_net_t *n) {
    (void)n;
    return VNET_F_VERSION_1 | VNET_F_MAC | VNET_F_STATUS;
}
static bool vnet_is_link_up(const ocriscv_virtio_net_t *n) {
    return n->link_up && n->backend != NULL && !n->closed;
}
static ocriscv_vqueue_t *vnet_selected_q(ocriscv_virtio_net_t *n) {
    return n->queue_sel < VNET_NUM_QUEUES ? &n->queues[n->queue_sel] : NULL;
}
static uint8_t vnet_config_byte(const ocriscv_virtio_net_t *n, int off) {
    if (off >= 0 && off < 6) return n->mac[off];
    uint16_t link = vnet_is_link_up(n) ? VNET_S_LINK_UP : 0U;
    if (off == 6) return (uint8_t)link;
    if (off == 7) return (uint8_t)(link >> 8);
    return 0;
}
static void vnet_process_tx(ocriscv_virtio_net_t *n) {
    ocriscv_vqueue_t *tx = &n->queues[VNET_QUEUE_TX];
    if (n->closed || !tx->ready || tx->num == 0U || n->backend == NULL) return;
    bool any = false;
    uint32_t maxit = tx->num ? tx->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(n->machine, tx, &head)) break;
        ocriscv_vdesc_t descs[256];
        size_t cnt = ovq_fetch_chain(n->machine, tx, head, descs, 256U);
        uint64_t total = 0;
        bool oversized = false;
        for (size_t i = 0; i < cnt; ++i) {
            if ((descs[i].flags & 2U) || descs[i].len == 0U) continue;
            if (descs[i].len > VNET_MAX_TX - total) { oversized = true; break; }
            total += descs[i].len;
        }
        if (!oversized && total > VNET_HDR_SIZE) {
            size_t frame_len = (size_t)(total - VNET_HDR_SIZE);
            uint8_t *raw = (uint8_t *)malloc((size_t)total);
            if (raw) {
                size_t pos = 0;
                for (size_t i = 0; i < cnt && pos < total; ++i) {
                    if ((descs[i].flags & 2U) || descs[i].len == 0U) continue;
                    size_t take = descs[i].len < total - pos ? descs[i].len : total - pos;
                    if (!ocriscv_ram_read(n->machine, descs[i].addr, raw + pos, take)) { pos = 0; break; }
                    pos += take;
                }
                if (pos > VNET_HDR_SIZE && n->backend->on_guest_tx != NULL &&
                    n->backend->on_guest_tx(n->backend->user, raw + VNET_HDR_SIZE, frame_len)) {
                    /* delivered */
                }
                free(raw);
            }
        }
        ovq_push_used(n->machine, tx, head, 0);
        any = true;
    }
    if (any) { n->irq_status |= 1U; vnet_update_irq(n); }
}
static void vnet_flush_rx(ocriscv_virtio_net_t *n) {
    ocriscv_vqueue_t *rx = &n->queues[VNET_QUEUE_RX];
    if (n->closed || !rx->ready || rx->num == 0U || n->backend == NULL || n->backend->has_rx == NULL) return;
    bool any = false;
    uint32_t maxit = rx->num ? rx->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        if (!n->backend->has_rx(n->backend->user)) break;
        if (rx->last_avail_idx == ovq_rd16(n->machine, rx->avail_addr + 2ULL)) break;
        uint8_t frame[65536];
        size_t flen = n->backend->poll_rx ? n->backend->poll_rx(n->backend->user, frame, sizeof(frame)) : 0U;
        if (flen == 0U) break;
        uint32_t head = 0;
        if (!ovq_next_avail(n->machine, rx, &head)) {
            /* no guest buffer: backend should requeue or drop; drop for simple interface */
            break;
        }
        ocriscv_vdesc_t descs[256];
        size_t cnt = ovq_fetch_chain(n->machine, rx, head, descs, 256U);
        uint8_t *packet = (uint8_t *)calloc(1, VNET_HDR_SIZE + flen);
        if (!packet) break;
        memcpy(packet + VNET_HDR_SIZE, frame, flen);
        size_t total = VNET_HDR_SIZE + flen;
        size_t written = 0;
        for (size_t i = 0; i < cnt && written < total; ++i) {
            if ((descs[i].flags & 2U) == 0U || descs[i].len == 0U) continue;
            size_t take = descs[i].len < total - written ? descs[i].len : total - written;
            ocriscv_ram_write(n->machine, descs[i].addr, packet + written, take);
            written += take;
        }
        free(packet);
        ovq_push_used(n->machine, rx, head, (uint32_t)written);
        any = true;
    }
    if (any) { n->irq_status |= 1U; vnet_update_irq(n); }
}
static void vnet_reset_internal(ocriscv_virtio_net_t *n) {
    n->status = 0; n->dev_feat_sel = 0; n->drv_feat = 0; n->drv_feat_sel = 0;
    n->queue_sel = 0; n->irq_status = 0;
    memset(n->queues, 0, sizeof(n->queues));
    if (n->backend && n->backend->reset) n->backend->reset(n->backend->user);
    vnet_update_irq(n);
}
static uint64_t vnet_read(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_virtio_net_t *n = (ocriscv_virtio_net_t *)ctx;
    if (width == 1U) {
        if (off >= 0x100ULL) return vnet_config_byte(n, (int)(off - 0x100ULL));
        return ((uint32_t)vnet_read(ctx, off & ~3ULL, 4U) >> ((off & 3ULL) * 8ULL)) & 0xFFU;
    }
    if (width == 2U) {
        if (off >= 0x100ULL) {
            int b = (int)(off - 0x100ULL);
            return (uint32_t)vnet_config_byte(n, b) | ((uint32_t)vnet_config_byte(n, b + 1) << 8);
        }
        return ((uint32_t)vnet_read(ctx, off & ~3ULL, 4U) >> ((off & 2ULL) * 8ULL)) & 0xFFFFU;
    }
    if (width == 8U) {
        return (vnet_read(ctx, off, 4U) & 0xFFFFFFFFULL) | ((vnet_read(ctx, off + 4, 4U) & 0xFFFFFFFFULL) << 32);
    }
    if (off >= 0x100ULL) {
        int b = (int)(off - 0x100ULL);
        return (uint64_t)vnet_config_byte(n, b) | ((uint64_t)vnet_config_byte(n, b + 1) << 8) |
               ((uint64_t)vnet_config_byte(n, b + 2) << 16) | ((uint64_t)vnet_config_byte(n, b + 3) << 24);
    }
    ocriscv_vqueue_t *q = vnet_selected_q(n);
    switch (off) {
    case 0x000: return VNET_MAGIC;
    case 0x004: return 2U;
    case 0x008: return n->backend ? VNET_DEVICE_ID : 0U;
    case 0x00C: return VNET_VENDOR;
    case 0x010: { uint64_t f = vnet_features(n); return n->dev_feat_sel == 0 ? (uint32_t)f : (n->dev_feat_sel == 1 ? (uint32_t)(f >> 32) : 0U); }
    case 0x034: return q ? VNET_QUEUE_NUM_MAX : 0U;
    case 0x044: return (q && q->ready) ? 1U : 0U;
    case 0x060: return n->irq_status;
    case 0x070: return n->status;
    case 0x080: return q ? (uint32_t)q->desc_addr : 0U;
    case 0x084: return q ? (uint32_t)(q->desc_addr >> 32) : 0U;
    case 0x090: return q ? (uint32_t)q->avail_addr : 0U;
    case 0x094: return q ? (uint32_t)(q->avail_addr >> 32) : 0U;
    case 0x0A0: return q ? (uint32_t)q->used_addr : 0U;
    case 0x0A4: return q ? (uint32_t)(q->used_addr >> 32) : 0U;
    case 0x0FC: return n->cfg_gen;
    default: return 0U;
    }
}
static void vnet_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_virtio_net_t *n = (ocriscv_virtio_net_t *)ctx;
    if (width == 1U || width == 2U) return;
    if (width == 8U) { vnet_write(ctx, off, 4U, value); vnet_write(ctx, off + 4, 4U, value >> 32); return; }
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    ocriscv_vqueue_t *q = vnet_selected_q(n);
    switch (off) {
    case 0x014: n->dev_feat_sel = v; break;
    case 0x020:
        if (n->drv_feat_sel == 0) n->drv_feat = (n->drv_feat & 0xFFFFFFFF00000000ULL) | v;
        else if (n->drv_feat_sel == 1) n->drv_feat = (n->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
        break;
    case 0x024: n->drv_feat_sel = v; break;
    case 0x030: n->queue_sel = v; break;
    case 0x038: if (q) q->num = (v & 0xFFFFU) < VNET_QUEUE_NUM_MAX ? (v & 0xFFFFU) : VNET_QUEUE_NUM_MAX; break;
    case 0x044: if (q) { q->ready = (v & 1U) != 0; if (!q->ready) { q->last_avail_idx = 0; q->last_used_idx = 0; } } break;
    case 0x050:
        if (v == VNET_QUEUE_TX) { vnet_process_tx(n); vnet_flush_rx(n); }
        else if (v == VNET_QUEUE_RX) vnet_flush_rx(n);
        break;
    case 0x064: n->irq_status &= ~v; vnet_update_irq(n); break;
    case 0x070: if (v == 0U) vnet_reset_internal(n); else n->status = v & 0xFF; break;
    case 0x080: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x084: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x090: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x094: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x0A0: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x0A4: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    default: break;
    }
}
static void vnet_reset_op(void *ctx) { vnet_reset_internal((ocriscv_virtio_net_t *)ctx); }
static void vnet_tick_op(void *ctx, uint64_t now_ns) {
    (void)now_ns;
    ocriscv_virtio_net_t *n = (ocriscv_virtio_net_t *)ctx;
    if (n->backend && n->backend->poll) n->backend->poll(n->backend->user);
    vnet_flush_rx(n);
}
static const ocriscv_device_ops_t k_vnet_ops = {
    .read = vnet_read, .write = vnet_write, .reset = vnet_reset_op, .tick = vnet_tick_op
};
ocriscv_virtio_net_t *ocriscv_virtio_net_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                 int irq, uint64_t base_addr, ocriscv_net_backend_t *backend,
                                                 const uint8_t mac[6]) {
    ocriscv_virtio_net_t *n = (ocriscv_virtio_net_t *)calloc(1, sizeof(*n));
    if (!n) return NULL;
    n->machine = machine; n->plic = plic; n->irq = irq; n->backend = backend;
    if (mac) memcpy(n->mac, mac, 6);
    else { static const uint8_t def[6] = {0x52,0x54,0x00,0x12,0x34,0x56}; memcpy(n->mac, def, 6); }
    n->link_up = true;
    n->dev.ops = &k_vnet_ops; n->dev.ctx = n; n->dev.base = base_addr;
    n->dev.size = 0x1000ULL; n->dev.name = "virtio-net";
    return n;
}
void ocriscv_virtio_net_destroy(ocriscv_virtio_net_t *n) {
    if (!n) return;
    if (n->backend && n->backend->close) n->backend->close(n->backend->user);
    free(n);
}
ocriscv_device_t *ocriscv_virtio_net_device(ocriscv_virtio_net_t *n) { return n ? &n->dev : NULL; }
void ocriscv_virtio_net_init_link_up(ocriscv_virtio_net_t *n, bool up) { if (n) n->link_up = up; }
void ocriscv_virtio_net_set_link_up(ocriscv_virtio_net_t *n, bool up) {
    if (!n || n->link_up == up) return;
    n->link_up = up; n->cfg_gen++;
    if (n->status & 4U) { n->irq_status |= 2U; vnet_update_irq(n); }
}
bool ocriscv_virtio_net_is_link_up(const ocriscv_virtio_net_t *n) { return n && vnet_is_link_up(n); }
void ocriscv_virtio_net_poll(ocriscv_virtio_net_t *n) {
    if (!n || n->closed) return;
    if (n->backend && n->backend->poll) n->backend->poll(n->backend->user);
    vnet_flush_rx(n);
}
void ocriscv_virtio_net_get_mac(const ocriscv_virtio_net_t *n, uint8_t out[6]) {
    if (!n || !out) return;
    memcpy(out, n->mac, 6);
}
void ocriscv_virtio_net_set_mac(ocriscv_virtio_net_t *n, const uint8_t mac[6]) {
    if (n && mac) memcpy(n->mac, mac, 6);
}

/* Pure-C reusable VirtIO-MMIO v2 multiport console base engine. */
#include "ocriscv_multiport_internal.h"
#include <stdlib.h>
#include <string.h>

#define MP_MAGIC 0x74726976U
#define MP_DEVICE_ID 3U
#define MP_VENDOR 0x554D4551U

static void mp_update_irq(ocriscv_mp_console_t *mp) {
    if (mp->plic) ocriscv_plic_set_irq_level(mp->plic, mp->irq, mp->irq_status != 0);
}
static void mp_free_rx_locked(ocriscv_mp_console_t *mp) {
    for (uint32_t i = 0; i < mp->rx_count; ++i) {
        ocriscv_mp_rx_chunk_t *c = &mp->rx_chunks[(mp->rx_head + i) % OCRISCV_MP_MAX_RX_CHUNKS];
        free(c->data); c->data = NULL;
    }
    mp->rx_head = mp->rx_tail = mp->rx_count = 0;
    mp->rx_queued_bytes = 0;
}
static void mp_free_ctrl_locked(ocriscv_mp_console_t *mp) {
    for (uint32_t i = 0; i < mp->ctrl_count; ++i) {
        uint32_t idx = (mp->ctrl_head + i) % OCRISCV_MP_MAX_CTRL_MSG;
        free(mp->ctrl_msgs[idx]); mp->ctrl_msgs[idx] = NULL; mp->ctrl_lens[idx] = 0;
    }
    mp->ctrl_head = mp->ctrl_tail = mp->ctrl_count = 0;
}
static size_t mp_write_stream(ocriscv_machine_t *m, const ocriscv_vdesc_t *d, size_t n, bool writable,
                               uint64_t off, const uint8_t *src, size_t len) {
    size_t total = 0;
    for (size_t i = 0; i < n; ++i) if (((d[i].flags & 2U) != 0U) == writable) total += d[i].len;
    if (off >= total || len == 0) return 0;
    if ((uint64_t)len > total - off) len = (size_t)(total - off);
    size_t copied = 0, cursor = 0;
    for (size_t i = 0; i < n && copied < len; ++i) {
        if (((d[i].flags & 2U) != 0U) != writable) continue;
        uint64_t end = cursor + d[i].len;
        if (end > off + copied) {
            uint64_t seg = (off + copied) - cursor;
            size_t avail = d[i].len - (size_t)seg;
            size_t take = len - copied < avail ? len - copied : avail;
            if (writable) ocriscv_ram_write(m, d[i].addr + seg, src + copied, take);
            else ocriscv_ram_read(m, d[i].addr + seg, (void *)(src + copied), take);
            copied += take;
        }
        cursor = end;
    }
    return copied;
}
static uint8_t *mp_read_chain(ocriscv_machine_t *m, const ocriscv_vdesc_t *d, size_t n, size_t cap,
                              size_t *out_len) {
    size_t total = 0;
    for (size_t i = 0; i < n; ++i) {
        if ((d[i].flags & 2U) == 0U) {
            size_t remain = cap > total ? cap - total : 0;
            total += d[i].len < remain ? d[i].len : remain;
        }
    }
    if (total == 0) { *out_len = 0; return NULL; }
    uint8_t *buf = (uint8_t *)malloc(total);
    if (!buf) { *out_len = 0; return NULL; }
    size_t pos = 0;
    for (size_t i = 0; i < n && pos < total; ++i) {
        if ((d[i].flags & 2U) != 0U) continue;
        size_t take = d[i].len < total - pos ? d[i].len : total - pos;
        ocriscv_ram_read(m, d[i].addr, buf + pos, take);
        pos += take;
    }
    *out_len = pos;
    return buf;
}
static void mp_enqueue_ctrl(ocriscv_mp_console_t *mp, uint32_t port, uint16_t event, uint16_t value,
                            const uint8_t *extra, size_t extra_len) {
    if (mp->ctrl_count >= OCRISCV_MP_MAX_CTRL_MSG) return;
    size_t len = 8 + extra_len;
    uint8_t *msg = (uint8_t *)malloc(len);
    if (!msg) return;
    msg[0]=(uint8_t)port; msg[1]=(uint8_t)(port>>8); msg[2]=(uint8_t)(port>>16); msg[3]=(uint8_t)(port>>24);
    msg[4]=(uint8_t)event; msg[5]=(uint8_t)(event>>8);
    msg[6]=(uint8_t)value; msg[7]=(uint8_t)(value>>8);
    if (extra_len) memcpy(msg + 8, extra, extra_len);
    mp->ctrl_msgs[mp->ctrl_tail] = msg; mp->ctrl_lens[mp->ctrl_tail] = len;
    mp->ctrl_tail = (mp->ctrl_tail + 1U) % OCRISCV_MP_MAX_CTRL_MSG;
    mp->ctrl_count++;
}
static void mp_flush_ctrl(ocriscv_mp_console_t *mp) {
    ocriscv_vqueue_t *q = &mp->queues[OCRISCV_MP_QUEUE_CTRL_RX];
    if (!q->ready || q->num == 0U || mp->ctrl_count == 0U) return;
    bool any = false;
    uint32_t maxit = q->num ? q->num : 1U;
    for (uint32_t it = 0; it < maxit && mp->ctrl_count > 0U; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(mp->machine, q, &head)) break;
        ocriscv_vdesc_t descs[256];
        size_t n = ovq_fetch_chain(mp->machine, q, head, descs, 256U);
        uint8_t *msg = mp->ctrl_msgs[mp->ctrl_head];
        size_t len = mp->ctrl_lens[mp->ctrl_head];
        mp->ctrl_msgs[mp->ctrl_head] = NULL; mp->ctrl_lens[mp->ctrl_head] = 0;
        mp->ctrl_head = (mp->ctrl_head + 1U) % OCRISCV_MP_MAX_CTRL_MSG;
        mp->ctrl_count--;
        size_t written = mp_write_stream(mp->machine, descs, n, true, 0, msg, len);
        free(msg);
        ovq_push_used(mp->machine, q, head, (uint32_t)written);
        any = true;
    }
    if (any) { mp->irq_status |= OCRISCV_MP_INT_VRING; mp_update_irq(mp); }
}
static bool mp_promote_rx(ocriscv_mp_console_t *mp) {
    if (mp->on_rx_space) return mp->on_rx_space(mp->owner);
    return false;
}
static void mp_flush_port_rx(ocriscv_mp_console_t *mp) {
    ocriscv_vqueue_t *q = &mp->queues[OCRISCV_MP_QUEUE_PORT_RX];
    if (!q->ready || q->num == 0U) return;
    mp_promote_rx(mp);
    if (mp->rx_count == 0U) return;
    bool any = false;
    uint32_t maxit = q->num ? q->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        if (mp->rx_count == 0U) { if (!mp_promote_rx(mp)) break; }
        if (mp->rx_count == 0U) break;
        uint32_t head = 0;
        if (!ovq_next_avail(mp->machine, q, &head)) break;
        ocriscv_vdesc_t descs[256];
        size_t n = ovq_fetch_chain(mp->machine, q, head, descs, 256U);
        size_t written = 0;
        for (size_t i = 0; i < n && mp->rx_count > 0U; ++i) {
            if ((descs[i].flags & 2U) == 0U || descs[i].len == 0U) continue;
            size_t dpos = 0;
            while (dpos < descs[i].len && mp->rx_count > 0U) {
                ocriscv_mp_rx_chunk_t *c = &mp->rx_chunks[mp->rx_head];
                size_t remain = c->len - c->off;
                size_t take = descs[i].len - dpos < remain ? descs[i].len - dpos : remain;
                ocriscv_ram_write(mp->machine, descs[i].addr + dpos, c->data + c->off, take);
                c->off += take; dpos += take; written += take; mp->rx_queued_bytes -= take;
                if (c->off >= c->len) {
                    free(c->data); c->data = NULL;
                    mp->rx_head = (mp->rx_head + 1U) % OCRISCV_MP_MAX_RX_CHUNKS;
                    mp->rx_count--;
                }
            }
        }
        ovq_push_used(mp->machine, q, head, (uint32_t)written);
        any = true;
        mp_promote_rx(mp);
    }
    if (any) { mp->irq_status |= OCRISCV_MP_INT_VRING; mp_update_irq(mp); }
}
bool ocriscv_mp_send_rx(ocriscv_mp_console_t *mp, const uint8_t *data, size_t len, bool flush_now, bool droppable) {
    if (!mp || !data || len == 0) return true;
    if (flush_now && mp->rx_queued_bytes + len > mp->max_rx_queue_bytes) mp_flush_port_rx(mp);
    if (mp->rx_queued_bytes + len > mp->max_rx_queue_bytes) return false;
    if (mp->rx_count >= OCRISCV_MP_MAX_RX_CHUNKS) return false;
    uint8_t *copy = (uint8_t *)malloc(len);
    if (!copy) return false;
    memcpy(copy, data, len);
    ocriscv_mp_rx_chunk_t *c = &mp->rx_chunks[mp->rx_tail];
    c->data = copy; c->len = len; c->off = 0; c->droppable = droppable;
    mp->rx_tail = (mp->rx_tail + 1U) % OCRISCV_MP_MAX_RX_CHUNKS;
    mp->rx_count++; mp->rx_queued_bytes += len;
    if (flush_now) mp_flush_port_rx(mp);
    return true;
}
void ocriscv_mp_clear_rx(ocriscv_mp_console_t *mp) { if (mp) mp_free_rx_locked(mp); }
void ocriscv_mp_poll(ocriscv_mp_console_t *mp) { if (!mp) return; mp_flush_ctrl(mp); mp_flush_port_rx(mp); }
static void mp_process_port_tx(ocriscv_mp_console_t *mp) {
    ocriscv_vqueue_t *q = &mp->queues[OCRISCV_MP_QUEUE_PORT_TX];
    if (!q->ready || q->num == 0U) return;
    bool any = false;
    uint32_t maxit = q->num ? q->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(mp->machine, q, &head)) break;
        ocriscv_vdesc_t descs[256];
        size_t n = ovq_fetch_chain(mp->machine, q, head, descs, 256U);
        size_t len = 0;
        uint8_t *raw = mp_read_chain(mp->machine, descs, n, mp->max_tx_chunk_bytes, &len);
        if (raw && len > 0U && mp->on_port_tx) mp->on_port_tx(mp->owner, raw, len);
        free(raw);
        ovq_push_used(mp->machine, q, head, 0);
        any = true;
    }
    if (any) { mp->irq_status |= OCRISCV_MP_INT_VRING; mp_update_irq(mp); }
    mp_flush_port_rx(mp);
}
static void mp_process_ctrl_tx(ocriscv_mp_console_t *mp) {
    ocriscv_vqueue_t *q = &mp->queues[OCRISCV_MP_QUEUE_CTRL_TX];
    if (!q->ready || q->num == 0U) return;
    bool any = false;
    uint32_t maxit = q->num ? q->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(mp->machine, q, &head)) break;
        ocriscv_vdesc_t descs[256];
        size_t n = ovq_fetch_chain(mp->machine, q, head, descs, 256U);
        uint8_t msg[256];
        size_t got = 0;
        for (size_t i = 0; i < n && got < sizeof(msg); ++i) {
            if (descs[i].flags & 2U) continue;
            size_t take = descs[i].len < sizeof(msg) - got ? descs[i].len : sizeof(msg) - got;
            ocriscv_ram_read(mp->machine, descs[i].addr, msg + got, take);
            got += take;
        }
        if (got >= 8U) {
            uint32_t port = (uint32_t)msg[0] | ((uint32_t)msg[1]<<8) | ((uint32_t)msg[2]<<16) | ((uint32_t)msg[3]<<24);
            uint16_t event = (uint16_t)(msg[4] | (msg[5]<<8));
            uint16_t val = (uint16_t)(msg[6] | (msg[7]<<8));
            if (event == OCRISCV_MP_CTRL_DEVICE_READY) {
                if (val != 0U) {
                    mp->device_ready = true;
                    if (mp->port_available && !mp->port_added) {
                        mp->port_added = true;
                        mp_enqueue_ctrl(mp, 0, OCRISCV_MP_CTRL_DEVICE_ADD, 0, NULL, 0);
                    }
                }
            } else if (event == OCRISCV_MP_CTRL_PORT_READY) {
                if (port == 0U && val != 0U && mp->port_available && mp->port_added) {
                    mp->port_ready = true;
                    size_t nl = strlen(mp->port_name);
                    if (nl > 240U) nl = 240U;
                    uint8_t name[241];
                    memcpy(name, mp->port_name, nl); name[nl] = 0;
                    mp_enqueue_ctrl(mp, 0, OCRISCV_MP_CTRL_PORT_NAME, 1, name, nl + 1U);
                    mp->host_port_open = true;
                    mp_enqueue_ctrl(mp, 0, OCRISCV_MP_CTRL_PORT_OPEN, 1, NULL, 0);
                }
            } else if (event == OCRISCV_MP_CTRL_PORT_OPEN && port == 0U) {
                if (val != 0U && mp->port_available && mp->port_added) {
                    mp->guest_port_open = true;
                    if (mp->on_port_open) mp->on_port_open(mp->owner);
                } else {
                    mp->guest_port_open = false;
                    mp_free_rx_locked(mp);
                    if (mp->on_port_close) mp->on_port_close(mp->owner);
                }
            }
        }
        ovq_push_used(mp->machine, q, head, 0);
        any = true;
    }
    if (any) { mp->irq_status |= OCRISCV_MP_INT_VRING; mp_update_irq(mp); }
    mp_flush_ctrl(mp);
}
static void mp_reset_internal(ocriscv_mp_console_t *mp) {
    mp->status = 0; mp->dev_feat_sel = 0; mp->drv_feat = 0; mp->drv_feat_sel = 0; mp->queue_sel = 0;
    mp->irq_status = 0; mp->cfg_gen = 0;
    mp->device_ready = mp->port_ready = mp->host_port_open = mp->guest_port_open = false;
    mp->port_added = false;
    memset(mp->queues, 0, sizeof(mp->queues));
    mp_free_ctrl_locked(mp);
    mp_free_rx_locked(mp);
    if (mp->on_reset) mp->on_reset(mp->owner);
    mp_update_irq(mp);
}
void ocriscv_mp_reset(ocriscv_mp_console_t *mp) { if (mp) mp_reset_internal(mp); }
void ocriscv_mp_set_port_available(ocriscv_mp_console_t *mp, bool available, bool flush_now) {
    if (!mp || mp->port_available == available) return;
    mp->port_available = available;
    if (available) {
        if (mp->device_ready && !mp->port_added) {
            mp->port_added = true; mp->port_ready = false; mp->host_port_open = mp->guest_port_open = false;
            mp_enqueue_ctrl(mp, 0, OCRISCV_MP_CTRL_DEVICE_ADD, 0, NULL, 0);
            if (flush_now) mp_flush_ctrl(mp);
        }
    } else {
        bool was_open = mp->guest_port_open || mp->host_port_open;
        mp->guest_port_open = mp->host_port_open = mp->port_ready = false;
        mp_free_rx_locked(mp);
        if (mp->on_port_close) mp->on_port_close(mp->owner);
        if (mp->device_ready && mp->port_added) {
            mp->port_added = false;
            if (was_open) mp_enqueue_ctrl(mp, 0, OCRISCV_MP_CTRL_PORT_OPEN, 0, NULL, 0);
            mp_enqueue_ctrl(mp, 0, OCRISCV_MP_CTRL_DEVICE_REMOVE, 0, NULL, 0);
            if (flush_now) mp_flush_ctrl(mp);
        }
    }
}
void ocriscv_mp_set_initial_port_available(ocriscv_mp_console_t *mp, bool available) {
    if (!mp) return;
    mp->port_available = available;
    if (!available) {
        mp->port_added = false; mp->port_ready = false;
        mp->host_port_open = mp->guest_port_open = false;
    }
}
static uint8_t mp_config_byte(int off) {
    if (off == 4) return 1U;
    return 0U;
}
static uint64_t mp_read_op(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_mp_console_t *mp = (ocriscv_mp_console_t *)ctx;
    if (off >= OCRISCV_MP_REG_BASE) {
        uint64_t v = 0;
        for (uint32_t i = 0; i < width; ++i) v |= (uint64_t)mp_config_byte((int)(off - OCRISCV_MP_REG_BASE + i)) << (i * 8U);
        return v;
    }
    if (width == 4U && (off & 3ULL) == 0ULL) {
        ocriscv_vqueue_t *q = mp->queue_sel < OCRISCV_MP_NUM_QUEUES ? &mp->queues[mp->queue_sel] : NULL;
        switch (off) {
        case 0x000: return MP_MAGIC;
        case 0x004: return 2U;
        case 0x008: return MP_DEVICE_ID;
        case 0x00C: return MP_VENDOR;
        case 0x010: { uint64_t f = (1ULL << 32) | (1ULL << 1); return mp->dev_feat_sel == 0 ? (uint32_t)f : (mp->dev_feat_sel == 1 ? (uint32_t)(f >> 32) : 0U); }
        case 0x034: return q ? OCRISCV_MP_QUEUE_NUM_MAX : 0U;
        case 0x044: return q && q->ready ? 1U : 0U;
        case 0x060: return mp->irq_status;
        case 0x070: return mp->status;
        case 0x080: return q ? (uint32_t)q->desc_addr : 0U;
        case 0x084: return q ? (uint32_t)(q->desc_addr >> 32) : 0U;
        case 0x090: return q ? (uint32_t)q->avail_addr : 0U;
        case 0x094: return q ? (uint32_t)(q->avail_addr >> 32) : 0U;
        case 0x0A0: return q ? (uint32_t)q->used_addr : 0U;
        case 0x0A4: return q ? (uint32_t)(q->used_addr >> 32) : 0U;
        case 0x0B0: case 0x0B4: return 0xFFFFFFFFU;
        case 0x0FC: return mp->cfg_gen;
        default: return 0U;
        }
    }
    uint64_t res = 0;
    for (uint32_t i = 0; i < width; ++i) {
        uint64_t a = off + i;
        uint32_t w = (uint32_t)mp_read_op(ctx, a & ~3ULL, 4U);
        res |= (uint64_t)((w >> ((a & 3ULL) * 8ULL)) & 0xFFU) << (i * 8U);
    }
    return res;
}
static void mp_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_mp_console_t *mp = (ocriscv_mp_console_t *)ctx;
    if (off >= OCRISCV_MP_REG_BASE) return;
    if (width == 8U) { mp_write_op(ctx, off, 4U, value & 0xFFFFFFFFULL); mp_write_op(ctx, off + 4, 4U, value >> 32); return; }
    if (width != 4U) {
        if (off + width <= OCRISCV_MP_REG_BASE) {
            uint32_t w = (uint32_t)mp_read_op(ctx, off & ~3ULL, 4U);
            uint32_t shift = (uint32_t)((off & 3ULL) * 8ULL);
            uint32_t mask = width == 1U ? 0xFFU : 0xFFFFU;
            uint32_t nv = (w & ~(mask << shift)) | (((uint32_t)value & mask) << shift);
            mp_write_op(ctx, off & ~3ULL, 4U, nv);
        }
        return;
    }
    uint32_t v = (uint32_t)value;
    ocriscv_vqueue_t *q = mp->queue_sel < OCRISCV_MP_NUM_QUEUES ? &mp->queues[mp->queue_sel] : NULL;
    switch (off) {
    case 0x014: mp->dev_feat_sel = v; break;
    case 0x020: if (mp->drv_feat_sel == 0) mp->drv_feat = (mp->drv_feat & 0xFFFFFFFF00000000ULL) | v; else if (mp->drv_feat_sel == 1) mp->drv_feat = (mp->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x024: mp->drv_feat_sel = v; break;
    case 0x030: mp->queue_sel = v; break;
    case 0x038: if (q) q->num = (v & 0xFFFFU) < OCRISCV_MP_QUEUE_NUM_MAX ? (v & 0xFFFFU) : OCRISCV_MP_QUEUE_NUM_MAX; break;
    case 0x044: if (q) { q->ready = (v & 1U) != 0U; if (!q->ready) { q->last_avail_idx = 0; q->last_used_idx = 0; } } break;
    case 0x050:
        if (v == OCRISCV_MP_QUEUE_PORT_TX) mp_process_port_tx(mp);
        else if (v == OCRISCV_MP_QUEUE_PORT_RX) mp_flush_port_rx(mp);
        else if (v == OCRISCV_MP_QUEUE_CTRL_TX) mp_process_ctrl_tx(mp);
        else if (v == OCRISCV_MP_QUEUE_CTRL_RX) mp_flush_ctrl(mp);
        break;
    case 0x064: mp->irq_status &= ~v; mp_update_irq(mp); break;
    case 0x070:
        if (v == 0U) mp_reset_internal(mp);
        else { mp->status = v & 0xFFU; if (mp->status & OCRISCV_MP_S_DRIVER_OK) { mp_flush_ctrl(mp); mp_flush_port_rx(mp); } }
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
static void mp_reset_op(void *ctx) { mp_reset_internal((ocriscv_mp_console_t *)ctx); }
static void mp_tick_op(void *ctx, uint64_t now_ns) { (void)now_ns; mp_flush_ctrl((ocriscv_mp_console_t *)ctx); mp_flush_port_rx((ocriscv_mp_console_t *)ctx); }
static const ocriscv_device_ops_t k_mp_ops = { .read = mp_read_op, .write = mp_write_op, .reset = mp_reset_op, .tick = mp_tick_op };
void ocriscv_mp_init(ocriscv_mp_console_t *mp, ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                     int irq, uint64_t base_addr, const char *port_name, void *owner,
                     size_t max_tx_chunk, size_t max_rx_queue) {
    memset(mp, 0, sizeof(*mp));
    mp->machine = machine; mp->plic = plic; mp->irq = irq; mp->base_addr = base_addr;
    mp->owner = owner;
    if (port_name) { strncpy(mp->port_name, port_name, sizeof(mp->port_name) - 1); }
    mp->max_tx_chunk_bytes = max_tx_chunk < 4096U ? 4096U : max_tx_chunk;
    mp->max_rx_queue_bytes = max_rx_queue < 4096U ? 4096U : max_rx_queue;
    mp->port_available = true;
    mp->dev.ops = &k_mp_ops; mp->dev.ctx = mp; mp->dev.base = base_addr;
    mp->dev.size = 0x1000ULL; mp->dev.name = "virtio-console-multiport";
}
void ocriscv_mp_destroy(ocriscv_mp_console_t *mp) {
    if (!mp) return;
    mp_free_ctrl_locked(mp);
    mp_free_rx_locked(mp);
}
bool ocriscv_mp_is_driver_ready(const ocriscv_mp_console_t *mp) {
    return mp && (mp->status & OCRISCV_MP_S_DRIVER_OK) && mp->queues[OCRISCV_MP_QUEUE_PORT_RX].ready &&
           mp->queues[OCRISCV_MP_QUEUE_PORT_RX].num > 0U;
}
bool ocriscv_mp_is_device_ready(const ocriscv_mp_console_t *mp) { return mp && mp->device_ready; }
bool ocriscv_mp_is_port_ready(const ocriscv_mp_console_t *mp) { return mp && mp->port_ready; }
bool ocriscv_mp_is_guest_port_open(const ocriscv_mp_console_t *mp) { return mp && mp->guest_port_open; }
bool ocriscv_mp_is_host_port_open(const ocriscv_mp_console_t *mp) { return mp && mp->host_port_open; }
uint32_t ocriscv_mp_interrupt_status(const ocriscv_mp_console_t *mp) { return mp ? mp->irq_status : 0; }
size_t ocriscv_mp_pending_rx_bytes(const ocriscv_mp_console_t *mp) { return mp ? mp->rx_queued_bytes : 0; }
uint32_t ocriscv_mp_pending_ctrl_count(const ocriscv_mp_console_t *mp) { return mp ? mp->ctrl_count : 0; }

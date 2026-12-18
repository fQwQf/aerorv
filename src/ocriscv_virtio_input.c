/* Pure-C VirtIO-MMIO v2 input device core (keyboard / absolute pointer). */
#include "ocriscv_virtio_common.h"
#include <stdlib.h>

#define VINP_MAGIC 0x74726976U
#define VINP_DEVICE_ID 18U
#define VINP_VENDOR 0x554D4551U
#define VINP_QUEUE_EVENT 0U
#define VINP_QUEUE_STATUS 1U
#define VINP_NUM_QUEUES 2U
#define VINP_QUEUE_NUM_MAX 64U
#define VINP_F_VERSION_1 (1ULL << 32)
#define VINP_S_DRIVER_OK 0x04U
#define VINP_EVENT_SIZE 8U
#define VINP_MAX_PENDING 1024U
#define VINP_CFG_UNION_SIZE 128U

#define EV_SYN 0x00U
#define EV_KEY 0x01U
#define EV_REL 0x02U
#define EV_ABS 0x03U
#define EV_REP 0x14U
#define SYN_REPORT 0x00U
#define ABS_X 0x00U
#define ABS_Y 0x01U
#define REL_HWHEEL 0x06U
#define REL_WHEEL 0x08U
#define BTN_LEFT 0x110U
#define BTN_RIGHT 0x111U
#define BTN_MIDDLE 0x112U
#define BTN_SIDE 0x113U
#define BTN_EXTRA 0x114U
#define CFG_ID_NAME 0x01U
#define CFG_ID_SERIAL 0x02U
#define CFG_ID_DEVIDS 0x03U
#define CFG_PROP_BITS 0x10U
#define CFG_EV_BITS 0x11U
#define CFG_ABS_INFO 0x12U
#define KEYBOARD_NAME "OC-RISC-V VirtIO Keyboard"
#define KEYBOARD_SERIAL "ocriscv-kbd-0"
#define POINTER_NAME "OC-RISC-V VirtIO Tablet"
#define POINTER_SERIAL "ocriscv-tablet-0"

typedef struct vinput_event { uint16_t type, code; int32_t value; } vinput_event_t;

struct ocriscv_virtio_input {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    ocriscv_input_role_t role;
    ocriscv_vqueue_t queues[VINP_NUM_QUEUES];
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status;
    uint64_t drv_feat;
    vinput_event_t *events;
    uint32_t ev_head, ev_tail, ev_count;
    uint8_t cfg_select, cfg_subsel, cfg_size;
    uint8_t cfg_union[VINP_CFG_UNION_SIZE];
    bool keys[256];
    uint32_t buttons_mask;
    uint32_t pending_count;
};

static void vinp_update_irq(ocriscv_virtio_input_t *in) {
    if (in->plic) ocriscv_plic_set_irq_level(in->plic, in->irq, in->irq_status != 0);
}
static const char *vinp_name(const ocriscv_virtio_input_t *in) {
    return in->role == OCRISCV_INPUT_POINTER_TABLET ? POINTER_NAME : KEYBOARD_NAME;
}
static const char *vinp_serial(const ocriscv_virtio_input_t *in) {
    return in->role == OCRISCV_INPUT_POINTER_TABLET ? POINTER_SERIAL : KEYBOARD_SERIAL;
}
static void vinp_set_bit(uint8_t *bm, int bit) {
    int idx = bit >> 3;
    if (idx >= 0 && (size_t)idx < VINP_CFG_UNION_SIZE) bm[idx] |= (uint8_t)(1U << (bit & 7));
}
static void vinp_put_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void vinp_put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void vinp_rebuild_config(ocriscv_virtio_input_t *in) {
    memset(in->cfg_union, 0, sizeof(in->cfg_union));
    in->cfg_size = 0;
    if (in->cfg_select == CFG_ID_NAME || in->cfg_select == CFG_ID_SERIAL) {
        const char *s = in->cfg_select == CFG_ID_NAME ? vinp_name(in) : vinp_serial(in);
        size_t len = strlen(s);
        if (len > VINP_CFG_UNION_SIZE) len = VINP_CFG_UNION_SIZE;
        memcpy(in->cfg_union, s, len);
        in->cfg_size = (uint8_t)len;
    } else if (in->cfg_select == CFG_ID_DEVIDS) {
        vinp_put_le16(in->cfg_union + 0, 0x0006);
        vinp_put_le16(in->cfg_union + 2, 0x0627);
        vinp_put_le16(in->cfg_union + 4, in->role == OCRISCV_INPUT_POINTER_TABLET ? 2U : 1U);
        vinp_put_le16(in->cfg_union + 6, 1U);
        in->cfg_size = 8;
    } else if (in->cfg_select == CFG_PROP_BITS) {
        in->cfg_size = 0;
    } else if (in->cfg_select == CFG_EV_BITS) {
        if (in->role == OCRISCV_INPUT_POINTER_TABLET) {
            if (in->cfg_subsel == EV_KEY) {
                vinp_set_bit(in->cfg_union, BTN_LEFT);
                vinp_set_bit(in->cfg_union, BTN_RIGHT);
                vinp_set_bit(in->cfg_union, BTN_MIDDLE);
                vinp_set_bit(in->cfg_union, BTN_SIDE);
                vinp_set_bit(in->cfg_union, BTN_EXTRA);
                in->cfg_size = (uint8_t)((BTN_EXTRA >> 3) + 1);
            } else if (in->cfg_subsel == EV_REL) {
                vinp_set_bit(in->cfg_union, REL_HWHEEL);
                vinp_set_bit(in->cfg_union, REL_WHEEL);
                in->cfg_size = (uint8_t)((REL_WHEEL >> 3) + 1);
            } else if (in->cfg_subsel == EV_ABS) {
                vinp_set_bit(in->cfg_union, ABS_X);
                vinp_set_bit(in->cfg_union, ABS_Y);
                in->cfg_size = 1;
            }
        } else {
            if (in->cfg_subsel == EV_KEY) {
                for (int k = 1; k <= 248; ++k) vinp_set_bit(in->cfg_union, k);
                in->cfg_size = 32;
            } else if (in->cfg_subsel == EV_REP) {
                vinp_set_bit(in->cfg_union, 0);
                vinp_set_bit(in->cfg_union, 1);
                in->cfg_size = 1;
            }
        }
    } else if (in->cfg_select == CFG_ABS_INFO) {
        if (in->role == OCRISCV_INPUT_POINTER_TABLET &&
            (in->cfg_subsel == ABS_X || in->cfg_subsel == ABS_Y)) {
            vinp_put_le32(in->cfg_union + 0, 0U);
            vinp_put_le32(in->cfg_union + 4, 32767U);
            vinp_put_le32(in->cfg_union + 8, 0U);
            vinp_put_le32(in->cfg_union + 12, 0U);
            vinp_put_le32(in->cfg_union + 16, 0U);
            in->cfg_size = 20;
        }
    }
}
static uint8_t vinp_config_byte(const ocriscv_virtio_input_t *in, int off) {
    if (off == 0) return in->cfg_select;
    if (off == 1) return in->cfg_subsel;
    if (off == 2) return in->cfg_size;
    if (off >= 8 && (size_t)off < 8U + VINP_CFG_UNION_SIZE) return in->cfg_union[off - 8];
    return 0;
}
static void vinp_write_config_byte(ocriscv_virtio_input_t *in, int off, int val) {
    if (off == 0) { in->cfg_select = (uint8_t)val; vinp_rebuild_config(in); }
    else if (off == 1) { in->cfg_subsel = (uint8_t)val; vinp_rebuild_config(in); }
}
static bool vinp_driver_ready(const ocriscv_virtio_input_t *in) {
    return (in->status & VINP_S_DRIVER_OK) != 0U && in->queues[VINP_QUEUE_EVENT].ready &&
           in->queues[VINP_QUEUE_EVENT].num > 0U;
}
static void vinp_enqueue_event(ocriscv_virtio_input_t *in, uint16_t type, uint16_t code, int32_t value) {
    if (in->ev_count >= VINP_MAX_PENDING) {
        in->ev_head = (in->ev_head + 1U) % VINP_MAX_PENDING;
        in->ev_count--;
    }
    in->events[in->ev_tail].type = type;
    in->events[in->ev_tail].code = code;
    in->events[in->ev_tail].value = value;
    in->ev_tail = (in->ev_tail + 1U) % VINP_MAX_PENDING;
    in->ev_count++;
    in->pending_count++;
}
static bool vinp_flush_events(ocriscv_virtio_input_t *in) {
    if (!vinp_driver_ready(in) || in->ev_count == 0U) return false;
    ocriscv_vqueue_t *evq = &in->queues[VINP_QUEUE_EVENT];
    bool any = false;
    uint32_t maxit = evq->num ? evq->num : 1U;
    for (uint32_t it = 0; it < maxit && in->ev_count > 0U; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(in->machine, evq, &head)) break;
        vinput_event_t ev = in->events[in->ev_head];
        in->ev_head = (in->ev_head + 1U) % VINP_MAX_PENDING;
        in->ev_count--;
        if (in->pending_count > 0) in->pending_count--;
        uint8_t raw[VINP_EVENT_SIZE];
        vinp_put_le16(raw + 0, ev.type);
        vinp_put_le16(raw + 2, ev.code);
        vinp_put_le32(raw + 4, (uint32_t)ev.value);
        ocriscv_vdesc_t descs[64];
        size_t n = ovq_fetch_chain(in->machine, evq, head, descs, 64U);
        uint32_t written = 0;
        for (size_t i = 0; i < n && written < VINP_EVENT_SIZE; ++i) {
            if ((descs[i].flags & 2U) == 0U || descs[i].len == 0U) continue;
            uint32_t take = descs[i].len < VINP_EVENT_SIZE - written ? descs[i].len : VINP_EVENT_SIZE - written;
            ocriscv_ram_write(in->machine, descs[i].addr, raw + written, take);
            written += take;
        }
        ovq_push_used(in->machine, evq, head, written);
        any = true;
    }
    if (any) { in->irq_status |= 1U; vinp_update_irq(in); }
    return any;
}
static void vinp_drain_status(ocriscv_virtio_input_t *in) {
    ocriscv_vqueue_t *stq = &in->queues[VINP_QUEUE_STATUS];
    if (!stq->ready || stq->num == 0U) return;
    bool any = false;
    uint32_t maxit = stq->num ? stq->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(in->machine, stq, &head)) break;
        ovq_push_used(in->machine, stq, head, 0);
        any = true;
    }
    if (any) { in->irq_status |= 1U; vinp_update_irq(in); }
}
static ocriscv_vqueue_t *vinp_selected_q(ocriscv_virtio_input_t *in) {
    return in->queue_sel < VINP_NUM_QUEUES ? &in->queues[in->queue_sel] : NULL;
}
static void vinp_push_syn2(ocriscv_virtio_input_t *in, int type, int code, int value) {
    vinp_enqueue_event(in, (uint16_t)type, (uint16_t)code, value);
    vinp_enqueue_event(in, EV_SYN, SYN_REPORT, 0);
    vinp_flush_events(in);
}
static void vinp_reset_internal(ocriscv_virtio_input_t *in) {
    in->status = 0; in->dev_feat_sel = 0; in->drv_feat = 0; in->drv_feat_sel = 0;
    in->queue_sel = 0; in->irq_status = 0;
    memset(in->queues, 0, sizeof(in->queues));
    in->ev_head = in->ev_tail = in->ev_count = 0;
    memset(in->keys, 0, sizeof(in->keys));
    in->buttons_mask = 0; in->pending_count = 0;
    in->cfg_select = 0; in->cfg_subsel = 0; in->cfg_size = 0;
    memset(in->cfg_union, 0, sizeof(in->cfg_union));
    vinp_update_irq(in);
}
static uint64_t vinp_read(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_virtio_input_t *in = (ocriscv_virtio_input_t *)ctx;
    if (width == 1U) {
        if (off >= 0x100ULL) return vinp_config_byte(in, (int)(off - 0x100ULL));
        return ((uint32_t)vinp_read(ctx, off & ~3ULL, 4U) >> ((off & 3ULL) * 8ULL)) & 0xFFU;
    }
    if (width == 2U) {
        if (off >= 0x100ULL) {
            int b = (int)(off - 0x100ULL);
            return (uint32_t)vinp_config_byte(in, b) | ((uint32_t)vinp_config_byte(in, b + 1) << 8);
        }
        return ((uint32_t)vinp_read(ctx, off & ~3ULL, 4U) >> ((off & 2ULL) * 8ULL)) & 0xFFFFU;
    }
    if (width == 8U) {
        return (vinp_read(ctx, off, 4U) & 0xFFFFFFFFULL) | ((vinp_read(ctx, off + 4, 4U) & 0xFFFFFFFFULL) << 32);
    }
    if (off >= 0x100ULL) {
        int b = (int)(off - 0x100ULL);
        return (uint64_t)vinp_config_byte(in, b) | ((uint64_t)vinp_config_byte(in, b + 1) << 8) |
               ((uint64_t)vinp_config_byte(in, b + 2) << 16) | ((uint64_t)vinp_config_byte(in, b + 3) << 24);
    }
    ocriscv_vqueue_t *q = vinp_selected_q(in);
    switch (off) {
    case 0x000: return VINP_MAGIC;
    case 0x004: return 2U;
    case 0x008: return VINP_DEVICE_ID;
    case 0x00C: return VINP_VENDOR;
    case 0x010: return in->dev_feat_sel == 0 ? (uint32_t)VINP_F_VERSION_1 : (in->dev_feat_sel == 1 ? (uint32_t)(VINP_F_VERSION_1 >> 32) : 0U);
    case 0x034: return q ? VINP_QUEUE_NUM_MAX : 0U;
    case 0x044: return (q && q->ready) ? 1U : 0U;
    case 0x060: return in->irq_status;
    case 0x070: return in->status;
    case 0x080: return q ? (uint32_t)q->desc_addr : 0U;
    case 0x084: return q ? (uint32_t)(q->desc_addr >> 32) : 0U;
    case 0x090: return q ? (uint32_t)q->avail_addr : 0U;
    case 0x094: return q ? (uint32_t)(q->avail_addr >> 32) : 0U;
    case 0x0A0: return q ? (uint32_t)q->used_addr : 0U;
    case 0x0A4: return q ? (uint32_t)(q->used_addr >> 32) : 0U;
    default: return 0U;
    }
}
static void vinp_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_virtio_input_t *in = (ocriscv_virtio_input_t *)ctx;
    if (width == 1U) { if (off >= 0x100ULL) vinp_write_config_byte(in, (int)(off - 0x100ULL), (int)value); return; }
    if (width == 2U) {
        if (off >= 0x100ULL) {
            int b = (int)(off - 0x100ULL);
            vinp_write_config_byte(in, b, (int)value & 0xFF);
            vinp_write_config_byte(in, b + 1, (int)(value >> 8) & 0xFF);
        }
        return;
    }
    if (width == 8U) { vinp_write(ctx, off, 4U, value); vinp_write(ctx, off + 4, 4U, value >> 32); return; }
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    if (off >= 0x100ULL) {
        int b = (int)(off - 0x100ULL);
        vinp_write_config_byte(in, b, (int)v & 0xFF);
        vinp_write_config_byte(in, b + 1, (int)(v >> 8) & 0xFF);
        vinp_write_config_byte(in, b + 2, (int)(v >> 16) & 0xFF);
        vinp_write_config_byte(in, b + 3, (int)(v >> 24) & 0xFF);
        return;
    }
    ocriscv_vqueue_t *q = vinp_selected_q(in);
    switch (off) {
    case 0x014: in->dev_feat_sel = v; break;
    case 0x020:
        if (in->drv_feat_sel == 0) in->drv_feat = (in->drv_feat & 0xFFFFFFFF00000000ULL) | v;
        else if (in->drv_feat_sel == 1) in->drv_feat = (in->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
        break;
    case 0x024: in->drv_feat_sel = v; break;
    case 0x030: in->queue_sel = v; break;
    case 0x038: if (q) q->num = (v & 0xFFFFU) < VINP_QUEUE_NUM_MAX ? (v & 0xFFFFU) : VINP_QUEUE_NUM_MAX; break;
    case 0x044: if (q) { q->ready = (v & 1U) != 0; if (!q->ready) { q->last_avail_idx = 0; q->last_used_idx = 0; } } break;
    case 0x050: if (v == VINP_QUEUE_EVENT) vinp_flush_events(in); else if (v == VINP_QUEUE_STATUS) vinp_drain_status(in); break;
    case 0x064: in->irq_status &= ~v; vinp_update_irq(in); break;
    case 0x070:
        if (v == 0U) vinp_reset_internal(in);
        else {
            in->status = v & 0xFFU;
            if ((in->status & VINP_S_DRIVER_OK) != 0U && in->ev_count > 0U) vinp_flush_events(in);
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
static void vinp_reset_op(void *ctx) { vinp_reset_internal((ocriscv_virtio_input_t *)ctx); }
static void vinp_tick_op(void *ctx, uint64_t now_ns) { (void)now_ns; vinp_flush_events((ocriscv_virtio_input_t *)ctx); }
static const ocriscv_device_ops_t k_vinp_ops = {
    .read = vinp_read, .write = vinp_write, .reset = vinp_reset_op, .tick = vinp_tick_op
};
ocriscv_virtio_input_t *ocriscv_virtio_input_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                     int irq, uint64_t base_addr,
                                                     ocriscv_input_role_t role) {
    ocriscv_virtio_input_t *in = (ocriscv_virtio_input_t *)calloc(1, sizeof(*in));
    if (!in) return NULL;
    in->events = (vinput_event_t *)calloc(VINP_MAX_PENDING, sizeof(vinput_event_t));
    if (!in->events) { free(in); return NULL; }
    in->machine = machine; in->plic = plic; in->irq = irq; in->role = role;
    in->dev.ops = &k_vinp_ops; in->dev.ctx = in; in->dev.base = base_addr;
    in->dev.size = 0x1000ULL; in->dev.name = role == OCRISCV_INPUT_POINTER_TABLET ? "virtio-input-tablet" : "virtio-input-keyboard";
    return in;
}
void ocriscv_virtio_input_destroy(ocriscv_virtio_input_t *in) { if (in) { free(in->events); free(in); } }
ocriscv_device_t *ocriscv_virtio_input_device(ocriscv_virtio_input_t *in) { return in ? &in->dev : NULL; }
bool ocriscv_virtio_input_driver_ready(const ocriscv_virtio_input_t *in) { return in && vinp_driver_ready(in); }
uint32_t ocriscv_virtio_input_pending_count(const ocriscv_virtio_input_t *in) { return in ? in->pending_count : 0U; }
void ocriscv_virtio_input_push_event(ocriscv_virtio_input_t *in, uint16_t type, uint16_t code, int32_t value) {
    if (!in) return;
    vinp_enqueue_event(in, type, code, value);
    vinp_flush_events(in);
}
void ocriscv_virtio_input_push_key(ocriscv_virtio_input_t *in, uint32_t linux_key, bool pressed) {
    if (!in || linux_key >= 256U) return;
    if (in->keys[linux_key] == pressed) return;
    in->keys[linux_key] = pressed;
    vinp_push_syn2(in, EV_KEY, (int)linux_key, pressed ? 1 : 0);
}
bool ocriscv_virtio_input_is_key_pressed(const ocriscv_virtio_input_t *in, uint32_t key) {
    return in && key < 256U && in->keys[key];
}
void ocriscv_virtio_input_release_all_keys(ocriscv_virtio_input_t *in) {
    if (!in) return;
    for (uint32_t k = 1; k < 256U; ++k) {
        if (in->keys[k]) { in->keys[k] = false; vinp_push_syn2(in, EV_KEY, (int)k, 0); }
    }
}
void ocriscv_virtio_input_push_mouse_move(ocriscv_virtio_input_t *in, int32_t norm_x, int32_t norm_y) {
    if (!in) return;
    if (norm_x < 0) norm_x = 0;
    if (norm_x > 32767) norm_x = 32767;
    if (norm_y < 0) norm_y = 0;
    if (norm_y > 32767) norm_y = 32767;
    vinp_enqueue_event(in, EV_ABS, ABS_X, norm_x);
    vinp_enqueue_event(in, EV_ABS, ABS_Y, norm_y);
    vinp_enqueue_event(in, EV_SYN, SYN_REPORT, 0);
    vinp_flush_events(in);
}
void ocriscv_virtio_input_push_mouse_button(ocriscv_virtio_input_t *in, uint32_t linux_btn, bool pressed) {
    if (!in) return;
    uint32_t bit = linux_btn >= 0x110U && linux_btn <= 0x114U ? (1U << (linux_btn - 0x110U)) : 0U;
    if (bit && (pressed == ((in->buttons_mask & bit) != 0U))) return;
    if (bit) { if (pressed) in->buttons_mask |= bit; else in->buttons_mask &= ~bit; }
    vinp_push_syn2(in, EV_KEY, (int)linux_btn, pressed ? 1 : 0);
}
bool ocriscv_virtio_input_is_mouse_button_pressed(const ocriscv_virtio_input_t *in, uint32_t linux_btn) {
    if (!in || linux_btn < 0x110U || linux_btn > 0x114U) return false;
    return (in->buttons_mask & (1U << (linux_btn - 0x110U))) != 0U;
}
void ocriscv_virtio_input_release_all_buttons(ocriscv_virtio_input_t *in) {
    if (!in) return;
    for (uint32_t b = 0; b < 5; ++b) {
        if (in->buttons_mask & (1U << b)) {
            in->buttons_mask &= ~(1U << b);
            vinp_push_syn2(in, EV_KEY, (int)(0x110U + b), 0);
        }
    }
}
void ocriscv_virtio_input_push_mouse_wheel(ocriscv_virtio_input_t *in, int32_t delta) {
    if (in) vinp_push_syn2(in, EV_REL, REL_WHEEL, delta);
}
void ocriscv_virtio_input_push_mouse_hwheel(ocriscv_virtio_input_t *in, int32_t delta) {
    if (in) vinp_push_syn2(in, EV_REL, REL_HWHEEL, delta);
}
bool ocriscv_virtio_input_flush_events(ocriscv_virtio_input_t *in) { return in ? vinp_flush_events(in) : false; }

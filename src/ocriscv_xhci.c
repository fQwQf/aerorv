/* Pure-C xHCI USB PCI host controller core (1b36:000d) with UAC1/UMS device support. */
#include "ocriscv_platform_internal.h"
#include <stdlib.h>
#include <string.h>

#define XH_CAP_BASE 0x0000U
#define XH_OP_BASE 0x0040U
#define XH_RT_BASE 0x1000U
#define XH_DB_BASE 0x2000U
#define XH_CAP_CAPLEN_HCIVERSION 0x00U
#define XH_CAP_HCSPARAMS1 0x04U
#define XH_CAP_HCSPARAMS2 0x08U
#define XH_CAP_HCSPARAMS3 0x0CU
#define XH_CAP_HCCPARAMS1 0x10U
#define XH_CAP_DBOFF 0x14U
#define XH_CAP_RTSOFF 0x18U
#define XH_CAP_HCCPARAMS2 0x1CU
#define XH_OP_USBCMD 0x40U
#define XH_OP_USBSTS 0x44U
#define XH_OP_PAGESIZE 0x48U
#define XH_OP_DNCTRL 0x54U
#define XH_OP_CRCR_LO 0x58U
#define XH_OP_CRCR_HI 0x5CU
#define XH_OP_DCBAAP_LO 0x70U
#define XH_OP_DCBAAP_HI 0x74U
#define XH_OP_CONFIG 0x78U
#define XH_OP_PORTS_BASE 0x440U
#define XH_PORT_STRIDE 0x10U
#define XH_RT_MFINDEX 0x1000U
#define XH_RT_IR0 0x1020U
#define XH_RT_IMAN 0x00U
#define XH_RT_IMOD 0x04U
#define XH_RT_ERSTSZ 0x08U
#define XH_RT_ERSTBA_LO 0x10U
#define XH_RT_ERSTBA_HI 0x14U
#define XH_RT_ERDP_LO 0x18U
#define XH_RT_ERDP_HI 0x1CU
#define XH_MAX_SLOTS 16
#define XH_MAX_PORTS 13
#define XH_MAX_DCI 31
#define XH_USBCMD_RS 1U
#define XH_USBCMD_HCRST 2U
#define XH_USBCMD_INTE 4U
#define XH_USBSTS_EINT 8U
#define XH_USBSTS_PCD 16U
#define XH_PORTSC_CCS 1U
#define XH_PORTSC_PED 2U
#define XH_PORTSC_PR 16U
#define XH_PORTSC_PP 512U
#define XH_PORTSC_SPEED_SHIFT 10
#define XH_PORTSC_PIC_SHIFT 14
#define XH_PORTSC_LWS 0x10000U
#define XH_PORTSC_CSC (1U << 17)
#define XH_PORTSC_PEC (1U << 18)
#define XH_PORTSC_WRC (1U << 19)
#define XH_PORTSC_OCC (1U << 20)
#define XH_PORTSC_PRC (1U << 21)
#define XH_PORTSC_PLC (1U << 22)
#define XH_PORTSC_CEC (1U << 23)
#define XH_PORTSC_CHANGE_MASK (XH_PORTSC_CSC|XH_PORTSC_PEC|XH_PORTSC_WRC|XH_PORTSC_OCC|XH_PORTSC_PRC|XH_PORTSC_PLC|XH_PORTSC_CEC)
#define XH_IMAN_IP 1U
#define XH_IMAN_IE 2U
#define XH_ERDP_EHB 8U
#define XH_TRB_NORMAL 1U
#define XH_TRB_SETUP 2U
#define XH_TRB_DATA 3U
#define XH_TRB_STATUS 4U
#define XH_TRB_ISOCH 5U
#define XH_TRB_LINK 6U
#define XH_TRB_EVENT_DATA 7U
#define XH_TRB_NOOP 8U
#define XH_CMD_ENABLE_SLOT 9U
#define XH_CMD_DISABLE_SLOT 10U
#define XH_CMD_ADDRESS_DEVICE 11U
#define XH_CMD_CONFIGURE_ENDPOINT 12U
#define XH_CMD_EVALUATE_CONTEXT 13U
#define XH_CMD_RESET_ENDPOINT 14U
#define XH_CMD_STOP_ENDPOINT 15U
#define XH_CMD_SET_TR_DEQUEUE 16U
#define XH_CMD_RESET_DEVICE 17U
#define XH_CMD_NOOP 23U
#define XH_EVT_TRANSFER 32U
#define XH_EVT_COMMAND_COMPLETION 33U
#define XH_EVT_PORT_STATUS_CHANGE 34U
#define XH_TRB_CYCLE 1U
#define XH_TRB_TC 2U
#define XH_TRB_ED 4U
#define XH_TRB_ISP 4U
#define XH_TRB_CHAIN 16U
#define XH_TRB_IOC 32U
#define XH_TRB_IDT 64U
#define XH_TRB_BSR 512U
#define XH_TRB_DIR 0x10000U
#define XH_COMP_SUCCESS 1U
#define XH_COMP_USB_ERROR 4U
#define XH_COMP_TRB_ERROR 5U
#define XH_COMP_STALL 6U
#define XH_COMP_NO_SLOTS 9U
#define XH_COMP_SLOT_NOT_ENABLED 11U
#define XH_COMP_EP_NOT_ENABLED 12U
#define XH_COMP_SHORT_PACKET 13U
#define XH_COMP_PARAMETER_ERROR 17U
#define XH_COMP_STOPPED 26U
#define XH_EP_DISABLED 0
#define XH_EP_RUNNING 1
#define XH_EP_TYPE_ISOCH_OUT 1
#define XH_EP_TYPE_BULK_OUT 2
#define XH_EP_TYPE_INTR_OUT 3
#define XH_EP_TYPE_CONTROL 4
#define XH_EP_TYPE_ISOCH_IN 5
#define XH_EP_TYPE_BULK_IN 6
#define XH_EP_TYPE_INTR_IN 7
#define XH_ISOCH_FRAME_NS 1000000ULL

typedef struct xh_ep {
    int state, type, max_pkt;
    uint64_t dequeue;
    bool cycle;
    uint64_t next_due_ns;
} xh_ep_t;
typedef struct xh_slot {
    bool enabled;
    int state, port, address;
    uint64_t out_ctx;
    xh_ep_t eps[XH_MAX_DCI + 1];
} xh_slot_t;
typedef struct xh_port {
    ocriscv_usb_device_t *dev;
    bool enabled;
    int pls, pic;
    uint32_t change_bits, wake_bits;
    bool psc_sent;
} xh_port_t;
struct ocriscv_xhci_usb {
    ocriscv_pci_device_t *pci;
    ocriscv_pci_bus_t *bus;
    int slot, irq_irq;
    ocriscv_machine_t *machine;
    ocriscv_audio_clock_fn clock_fn;
    void *clock_user;
    xh_port_t ports[XH_MAX_PORTS];
    xh_slot_t slots[XH_MAX_SLOTS + 1];
    uint32_t usbcmd, usbsts, pagesize, dnctrl, config, iman, imod, erstsz, erstba_lo, erstba_hi, erdp_lo, erdp_hi;
    uint64_t crcr, dcbaap;
    bool cmd_cycle;
    uint64_t event_ring_base;
    uint32_t event_ring_size, event_idx;
    bool event_cycle, event_ready;
    bool intx;
    ocriscv_usb_hid_t *kbd, *tablet;
    uint64_t port_resets, isoch_out_completed, isoch_in_completed;
};
static uint64_t xh_now(const ocriscv_xhci_usb_t *x) { return x->clock_fn ? x->clock_fn(x->clock_user) : ocriscv_host_monotonic_ns(); }
static uint16_t xh_rd16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t xh_rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static uint64_t xh_rd64(const uint8_t *p) { return (uint64_t)xh_rd32(p) | ((uint64_t)xh_rd32(p + 4) << 32); }
static void xh_wr32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void xh_wr64(uint8_t *p, uint64_t v) { xh_wr32(p, (uint32_t)v); xh_wr32(p + 4, (uint32_t)(v >> 32)); }
static bool xh_ram_read(ocriscv_xhci_usb_t *x, uint64_t addr, void *dst, size_t len) { return ocriscv_ram_read(x->machine, addr, dst, len); }
static bool xh_ram_write(ocriscv_xhci_usb_t *x, uint64_t addr, const void *src, size_t len) { return ocriscv_ram_write(x->machine, addr, src, len); }
static void xh_refresh_intx(ocriscv_xhci_usb_t *x) {
    x->intx = (x->usbcmd & XH_USBCMD_INTE) && (x->iman & XH_IMAN_IE) && (x->iman & XH_IMAN_IP) && (x->usbsts & XH_USBSTS_EINT);
    ocriscv_pci_device_set_intx(x->pci, x->intx);
}
static void xh_push_event(ocriscv_xhci_usb_t *x, uint64_t param, uint32_t status, uint32_t ctrl_no_cycle) {
    if (!x->event_ready || x->event_ring_base == 0 || x->event_ring_size == 0) return;
    if (x->event_idx >= x->event_ring_size) { x->event_idx = 0; x->event_cycle = !x->event_cycle; }
    uint8_t raw[16]; xh_wr64(raw, param); xh_wr32(raw + 8, status);
    uint32_t ctrl = ctrl_no_cycle | (x->event_cycle ? 1U : 0U);
    xh_wr32(raw + 12, ctrl);
    xh_ram_write(x, x->event_ring_base + (uint64_t)x->event_idx * 16U, raw, 16);
    x->event_idx++;
    if (x->event_idx >= x->event_ring_size) { x->event_idx = 0; x->event_cycle = !x->event_cycle; }
    x->iman |= XH_IMAN_IP; x->usbsts |= XH_USBSTS_EINT; xh_refresh_intx(x);
}
static void xh_push_cmd_completion(ocriscv_xhci_usb_t *x, uint64_t trb_addr, uint32_t code, uint8_t slot_id) {
    xh_push_event(x, trb_addr, code << 24, (XH_EVT_COMMAND_COMPLETION << 10) | ((uint32_t)slot_id << 24));
}
static void xh_push_transfer_event(ocriscv_xhci_usb_t *x, uint8_t slot_id, int dci, uint32_t code, uint32_t transfer_len, bool ed, uint64_t param) {
    xh_push_event(x, param, (uint32_t)(code << 24) | (transfer_len & 0xFFFFFFU),
                  (XH_EVT_TRANSFER << 10) | ((uint32_t)slot_id << 24) | ((uint32_t)dci << 16) | (ed ? XH_TRB_ED : 0U));
}
static void xh_port_send_psc(ocriscv_xhci_usb_t *x, int port) {
    if (port < 1 || port > XH_MAX_PORTS) return;
    xh_port_t *p = &x->ports[port - 1];
    if (p->psc_sent || (p->change_bits & XH_PORTSC_CSC) == 0 || (x->usbcmd & XH_USBCMD_RS) == 0) return;
    xh_push_event(x, (uint64_t)port << 24, 0, XH_EVT_PORT_STATUS_CHANGE << 10);
    p->psc_sent = true;
}
static void xh_reset_controller(ocriscv_xhci_usb_t *x) {
    x->usbcmd = 0; x->usbsts = 0; x->pagesize = 1; x->dnctrl = 0; x->config = 0;
    x->iman = 0; x->imod = 0; x->erstsz = 0; x->erstba_lo = x->erstba_hi = 0; x->erdp_lo = x->erdp_hi = 0;
    x->crcr = 0; x->dcbaap = 0; x->cmd_cycle = false; x->event_ready = false; x->event_ring_base = 0; x->event_ring_size = 0;
    x->event_idx = 0; x->event_cycle = true;
    for (int i = 0; i <= XH_MAX_SLOTS; ++i) memset(&x->slots[i], 0, sizeof(x->slots[i]));
    for (int p = 0; p < XH_MAX_PORTS; ++p) {
        x->ports[p].enabled = false; x->ports[p].pls = 5; x->ports[p].pic = 0;
        x->ports[p].change_bits = x->ports[p].dev ? XH_PORTSC_CSC : 0U; x->ports[p].psc_sent = false;
    }
    xh_refresh_intx(x);
}
static uint32_t xh_port_read(const ocriscv_xhci_usb_t *x, int port) {
    const xh_port_t *p = &x->ports[port - 1];
    uint32_t v = XH_PORTSC_PP;
    if (p->dev) { v |= XH_PORTSC_CCS | ((uint32_t)(ocriscv_usb_device_port_speed(p->dev) & 0xF) << XH_PORTSC_SPEED_SHIFT); }
    if (p->enabled) v |= XH_PORTSC_PED;
    v |= ((uint32_t)p->pls & 0xF) << 5;
    v |= ((uint32_t)p->pic & 3) << XH_PORTSC_PIC_SHIFT;
    v |= p->change_bits & XH_PORTSC_CHANGE_MASK;
    v |= p->wake_bits & (0x0E000000U);
    return v;
}
static int xh_find_slot_for_port(const ocriscv_xhci_usb_t *x, int port) {
    for (int s = 1; s <= XH_MAX_SLOTS; ++s) if (x->slots[s].enabled && x->slots[s].port == port) return s;
    return -1;
}
static bool xh_ep_enabled(const xh_ep_t *e) { return e->state == XH_EP_RUNNING && e->dequeue != 0; }
static void xh_advance_deq(xh_ep_t *e) { e->dequeue += 16ULL; }
static bool xh_td_link(ocriscv_xhci_usb_t *x, xh_ep_t *e) {
    uint8_t raw[16]; if (!xh_ram_read(x, e->dequeue, raw, 16)) return false;
    uint64_t param = xh_rd64(raw); uint32_t ctrl = xh_rd32(raw + 12);
    if ((ctrl & 0x3FFU) == 0) return false;
    uint32_t type = (ctrl >> 10) & 0x3F;
    if (type == XH_TRB_LINK) {
        uint64_t next = param & ~0xFULL;
        if (!next) return false;
        e->dequeue = next;
        if (ctrl & XH_TRB_TC) e->cycle = !e->cycle;
        return true;
    }
    return false;
}
static bool xh_trb_ready(ocriscv_xhci_usb_t *x, xh_ep_t *e, uint8_t raw[16], uint32_t *out_ctrl) {
    if (!xh_ep_enabled(e)) return false;
    for (int guard = 0; guard < 8; ++guard) {
        if (!xh_ram_read(x, e->dequeue, raw, 16)) return false;
        uint32_t ctrl = xh_rd32(raw + 12);
        uint32_t type = (ctrl >> 10) & 0x3F;
        if (type == XH_TRB_LINK) {
            if (!xh_td_link(x, e)) return false;
            continue;
        }
        if (((ctrl & 1U) != 0U) != e->cycle) return false;
        *out_ctrl = ctrl; return true;
    }
    return false;
}
static bool xh_process_ep0_td(ocriscv_xhci_usb_t *x, int slot_id, uint64_t now) {
    (void)now;
    xh_slot_t *s = &x->slots[slot_id]; xh_ep_t *e = &s->eps[1];
    uint8_t raw[16]; uint32_t ctrl = 0;
    if (!xh_trb_ready(x, e, raw, &ctrl)) return false;
    uint32_t type = (ctrl >> 10) & 0x3F;
    if (type != XH_TRB_SETUP) return false;
    uint64_t setup = xh_rd64(raw);
    uint8_t sbytes[8]; xh_wr64(sbytes, setup);
    uint8_t bm = sbytes[0], req = sbytes[1];
    uint16_t w_value = xh_rd16(sbytes + 2), w_index = xh_rd16(sbytes + 4), w_len = xh_rd16(sbytes + 6);
    uint64_t setup_addr = e->dequeue;
    xh_advance_deq(e);
    if (s->port < 1 || s->port > XH_MAX_PORTS || !x->ports[s->port - 1].dev) return true;
    ocriscv_usb_device_t *dev = x->ports[s->port - 1].dev;
    int result_len = -1;
    uint8_t resp[4096];
    bool has_data = false, data_in = false;
    uint64_t data_addr = 0; uint32_t data_len = 0, data_ioc = 0, data_trb_len = 0;
    for (int guard = 0; guard < 8; ++guard) {
        if (!xh_trb_ready(x, e, raw, &ctrl)) break;
        uint32_t t = (ctrl >> 10) & 0x3F;
        if (t != XH_TRB_DATA && t != XH_TRB_STATUS) break;
        xh_advance_deq(e);
        if (t == XH_TRB_DATA) {
            has_data = true; data_addr = xh_rd64(raw); data_len = xh_rd32(raw + 8) & 0xFFFFU;
            data_in = (ctrl & XH_TRB_DIR) != 0; data_ioc = ctrl & XH_TRB_IOC;
            data_trb_len = data_len;
            if (data_len > sizeof(resp)) data_len = (uint32_t)sizeof(resp);
            uint8_t outbuf[4096];
            if (!data_in && data_len > 0) xh_ram_read(x, data_addr, outbuf, data_len);
            int n = ocriscv_usb_device_control(dev, bm, req, w_value, w_index, w_len,
                                                data_in ? NULL : outbuf, data_in ? 0U : data_len, resp, sizeof(resp));
            result_len = n;
            if (n >= 0 && data_in) {
                size_t cp = (size_t)n < data_len ? (size_t)n : data_len;
                if (cp > 0) xh_ram_write(x, data_addr, resp, cp);
            }
            if (data_ioc) {
                uint32_t code = (result_len < 0) ? XH_COMP_STALL
                                : (((uint32_t)result_len < data_trb_len) ? XH_COMP_SHORT_PACKET : XH_COMP_SUCCESS);
                uint32_t resid = (result_len < 0) ? data_trb_len : (data_trb_len - (uint32_t)result_len);
                xh_push_transfer_event(x, (uint8_t)slot_id, 1, code, resid, false, data_addr);
            }
        } else {
            if (!has_data) {
                result_len = ocriscv_usb_device_control(dev, bm, req, w_value, w_index, w_len,
                                                         NULL, 0U, resp, sizeof(resp));
            }
            uint32_t code = (result_len >= 0) ? XH_COMP_SUCCESS : XH_COMP_STALL;
            if (ctrl & XH_TRB_IOC) xh_push_transfer_event(x, (uint8_t)slot_id, 1, code, 0, false, setup_addr);
            return true;
        }
    }
    return true;
}
static bool xh_process_ep_td(ocriscv_xhci_usb_t *x, int slot_id, int dci, xh_ep_t *e, uint64_t now, bool isoch_only) {
    (void)now;
    uint8_t raw[16]; uint32_t ctrl = 0;
    if (!xh_trb_ready(x, e, raw, &ctrl)) return false;
    uint32_t type = (ctrl >> 10) & 0x3F;
    bool out_dir = (e->type == XH_EP_TYPE_ISOCH_OUT || e->type == XH_EP_TYPE_BULK_OUT || e->type == XH_EP_TYPE_INTR_OUT);
    bool isoch = (e->type == XH_EP_TYPE_ISOCH_OUT || e->type == XH_EP_TYPE_ISOCH_IN);
    if (isoch_only && !isoch) return false;
    xh_slot_t *s = &x->slots[slot_id];
    ocriscv_usb_device_t *dev = (s->port >= 1 && s->port <= XH_MAX_PORTS) ? x->ports[s->port - 1].dev : NULL;
    if (!dev) return false;
    if (out_dir) {
        uint8_t *buf = NULL; size_t total = 0, cap = 0;
        uint64_t event_param = 0; bool event_data = false, ioc_seen = false; uint64_t ioc_addr = 0;
        for (int guard = 0; guard < 64; ++guard) {
            uint64_t param = xh_rd64(raw); uint32_t len = xh_rd32(raw + 8) & 0xFFFFU;
            if (type == XH_TRB_EVENT_DATA) {
                event_data = true; event_param = param;
                if (ctrl & XH_TRB_IOC) { ioc_seen = true; ioc_addr = e->dequeue; }
            } else {
                if (len > 0) {
                    if (total + len > cap) { size_t nc = cap ? cap * 2 : 256; while (nc < total + len) nc *= 2; uint8_t *nb = (uint8_t *)realloc(buf, nc); if (!nb) break; buf = nb; cap = nc; }
                    if (!xh_ram_read(x, param, buf + total, len)) break;
                    total += len;
                }
                if (ctrl & XH_TRB_IOC) { ioc_seen = true; ioc_addr = e->dequeue; }
            }
            xh_advance_deq(e);
            if (!(ctrl & XH_TRB_CHAIN)) break;
            if (!xh_trb_ready(x, e, raw, &ctrl)) break;
            type = (ctrl >> 10) & 0x3F;
        }
        int accepted = isoch ? ocriscv_usb_device_isoch_out(dev, dci, buf, total) : (ocriscv_usb_device_bulk_out(dev, dci, buf, total) ? (int)total : 0);
        free(buf);
        if (isoch) x->isoch_out_completed++;
        if (ioc_seen || isoch) {
            uint32_t tlen = (uint32_t)(accepted > 0 ? accepted : 0);
            xh_push_transfer_event(x, (uint8_t)slot_id, dci, XH_COMP_SUCCESS, tlen, event_data, event_param);
            (void)ioc_addr;
        }
        return true;
    } else {
        uint64_t param = xh_rd64(raw); uint32_t req_len = xh_rd32(raw + 8) & 0xFFFFU;
        uint32_t ioc = ctrl & XH_TRB_IOC;
        if ((e->type == XH_EP_TYPE_INTR_IN || e->type == XH_EP_TYPE_BULK_IN) &&
            !ocriscv_usb_device_is_bulk_in_ready(dev, dci)) return false;
        xh_advance_deq(e);
        if (req_len > 1024U * 1024U) req_len = 1024U * 1024U;
        uint8_t *buf = (uint8_t *)malloc(req_len ? req_len : 1U);
        if (!buf) return true;
        int n = isoch ? ocriscv_usb_device_isoch_in(dev, dci, buf, req_len)
                      : ocriscv_usb_device_bulk_in(dev, dci, buf, req_len);
        if (n < 0) {
            xh_push_transfer_event(x, (uint8_t)slot_id, dci, XH_COMP_STALL, 0, false, 0);
            free(buf); return true;
        }
        if ((size_t)n > req_len) n = (int)req_len;
        if (n > 0) xh_ram_write(x, param, buf, (size_t)n);
        free(buf);
        if (isoch) x->isoch_in_completed++;
        uint32_t code = ((uint32_t)n < req_len) ? XH_COMP_SHORT_PACKET : XH_COMP_SUCCESS;
        uint32_t resid = req_len - (uint32_t)n;
        if (ioc || isoch) xh_push_transfer_event(x, (uint8_t)slot_id, dci, code, resid, false, 0);
        return true;
    }
}
static void xh_process_ep(ocriscv_xhci_usb_t *x, int slot_id, int dci, uint64_t now, bool doorbell) {
    if (slot_id < 1 || slot_id > XH_MAX_SLOTS || dci < 1 || dci > XH_MAX_DCI) return;
    xh_slot_t *s = &x->slots[slot_id]; xh_ep_t *e = &s->eps[dci];
    if (!xh_ep_enabled(e)) return;
    if (dci == 1 || e->type == XH_EP_TYPE_CONTROL) {
        for (int guard = 0; guard < 64; ++guard) if (!xh_process_ep0_td(x, slot_id, now)) break;
        return;
    }
    bool isoch = (e->type == XH_EP_TYPE_ISOCH_OUT || e->type == XH_EP_TYPE_ISOCH_IN);
    if (!isoch) {
        for (int guard = 0; guard < 64; ++guard) if (!xh_process_ep_td(x, slot_id, dci, e, now, false)) break;
        return;
    }
    uint64_t saved_due = e->next_due_ns;
    if (e->next_due_ns == 0) e->next_due_ns = now;
    if (now < e->next_due_ns) return;
    int budget = 1;
    if (!doorbell) {
        uint64_t diff = now - e->next_due_ns;
        budget = (int)(diff / XH_ISOCH_FRAME_NS) + 1;
        if (budget > 8) budget = 8;
    }
    int processed = 0;
    for (int i = 0; i < budget; ++i) {
        if (!xh_process_ep_td(x, slot_id, dci, e, now, true)) break;
        e->next_due_ns += XH_ISOCH_FRAME_NS;
        processed++;
    }
    if (processed == 0) e->next_due_ns = saved_due;
}
static uint64_t xh_slot_output_ctx(const ocriscv_xhci_usb_t *x, int slot_id) {
    if (slot_id < 1 || slot_id > XH_MAX_SLOTS || x->dcbaap == 0) return 0;
    uint8_t raw[8]; if (!ocriscv_ram_read(x->machine, x->dcbaap + (uint64_t)slot_id * 8ULL, raw, 8)) return 0;
    return xh_rd64(raw);
}
static void xh_cmd_ring(ocriscv_xhci_usb_t *x) {
    if ((x->usbcmd & XH_USBCMD_RS) == 0 || (x->crcr & ~0xFULL) == 0) return;
    uint64_t deq = x->crcr & ~0xFULL;
    bool cycle = (x->crcr & 1ULL) != 0;
    for (int steps = 0; steps < 256; ++steps) {
        uint8_t raw[16];
        if (!xh_ram_read(x, deq, raw, 16)) break;
        uint64_t param = xh_rd64(raw); uint32_t ctrl = xh_rd32(raw + 12);
        if (((ctrl & 1U) != 0U) != cycle) break;
        uint32_t type = (ctrl >> 10) & 0x3F;
        if (type == XH_TRB_LINK) {
            uint64_t next = param & ~0xFULL; if (!next) break;
            deq = next; if (ctrl & XH_TRB_TC) cycle = !cycle;
            continue;
        }
        uint64_t trb_addr = deq;
        deq += 16ULL;
        uint8_t slot_id = (uint8_t)((ctrl >> 24) & 0xFF);
        switch (type) {
        case XH_CMD_ENABLE_SLOT: {
            int limit = (int)(x->config & 0xFF); if (limit <= 0 || limit > XH_MAX_SLOTS) limit = XH_MAX_SLOTS;
            int found = 0; for (int s = 1; s <= limit; ++s) if (!x->slots[s].enabled) { found = s; break; }
            if (found) { memset(&x->slots[found], 0, sizeof(x->slots[found])); x->slots[found].enabled = true; xh_push_cmd_completion(x, trb_addr, XH_COMP_SUCCESS, (uint8_t)found); }
            else xh_push_cmd_completion(x, trb_addr, XH_COMP_NO_SLOTS, 0);
            break;
        }
        case XH_CMD_DISABLE_SLOT:
            if (slot_id < 1 || slot_id > XH_MAX_SLOTS || !x->slots[slot_id].enabled) xh_push_cmd_completion(x, trb_addr, XH_COMP_SLOT_NOT_ENABLED, slot_id);
            else { memset(&x->slots[slot_id], 0, sizeof(x->slots[slot_id])); xh_push_cmd_completion(x, trb_addr, XH_COMP_SUCCESS, slot_id); }
            break;
        case XH_CMD_ADDRESS_DEVICE: {
            if (slot_id < 1 || slot_id > XH_MAX_SLOTS || !x->slots[slot_id].enabled) { xh_push_cmd_completion(x, trb_addr, XH_COMP_SLOT_NOT_ENABLED, slot_id); break; }
            uint64_t in_ctx = param & ~0xFULL, out_ctx = xh_slot_output_ctx(x, slot_id);
            uint8_t in_slot[32], in_ep0[32];
            if (!in_ctx || !out_ctx || !xh_ram_read(x, in_ctx + 0x20ULL, in_slot, 32) || !xh_ram_read(x, in_ctx + 0x40ULL, in_ep0, 32)) { xh_push_cmd_completion(x, trb_addr, XH_COMP_PARAMETER_ERROR, slot_id); break; }
            int port = (xh_rd32(in_slot + 4) >> 16) & 0xFF;
            if (port < 1 || port > XH_MAX_PORTS || !x->ports[port - 1].dev) { xh_push_cmd_completion(x, trb_addr, XH_COMP_USB_ERROR, slot_id); break; }
            xh_slot_t *s = &x->slots[slot_id];
            s->port = port; s->out_ctx = out_ctx;
            int usb_addr = (ctrl & XH_TRB_BSR) ? 0 : slot_id;
            s->address = usb_addr; s->state = (ctrl & XH_TRB_BSR) ? 1 : 2;
            ocriscv_usb_device_set_address(x->ports[port - 1].dev, usb_addr);
            memset(&s->eps[1], 0, sizeof(s->eps[1]));
            s->eps[1].state = XH_EP_RUNNING;
            s->eps[1].type = (int)((xh_rd32(in_ep0 + 4) >> 3) & 7);
            s->eps[1].max_pkt = (int)((xh_rd32(in_ep0 + 4) >> 16) & 0xFFFF);
            uint64_t tr_deq = xh_rd64(in_ep0 + 8);
            s->eps[1].dequeue = tr_deq & ~0xFULL; s->eps[1].cycle = (tr_deq & 1ULL) != 0ULL;
            uint8_t out_slot[32]; memcpy(out_slot, in_slot, 32); xh_wr32(out_slot + 12, (xh_rd32(out_slot + 12) & 0x07FFFF00U) | ((uint32_t)s->state << 27) | (uint32_t)usb_addr);
            xh_ram_write(x, out_ctx, out_slot, 32);
            uint8_t ep_out[32]; memcpy(ep_out, in_ep0, 32); xh_wr32(ep_out, (xh_rd32(ep_out) & ~7U) | XH_EP_RUNNING);
            xh_ram_write(x, out_ctx + 0x20ULL, ep_out, 32);
            xh_push_cmd_completion(x, trb_addr, XH_COMP_SUCCESS, slot_id);
            break;
        }
        case XH_CMD_CONFIGURE_ENDPOINT: {
            if (slot_id < 1 || slot_id > XH_MAX_SLOTS || !x->slots[slot_id].enabled) { xh_push_cmd_completion(x, trb_addr, XH_COMP_SLOT_NOT_ENABLED, slot_id); break; }
            uint64_t in_ctx = param & ~0xFULL, out_ctx = xh_slot_output_ctx(x, slot_id);
            if (!in_ctx || !out_ctx) { xh_push_cmd_completion(x, trb_addr, XH_COMP_PARAMETER_ERROR, slot_id); break; }
            uint32_t drop = 0, add = 0; uint8_t flags[8];
            if (!xh_ram_read(x, in_ctx, flags, 8)) { xh_push_cmd_completion(x, trb_addr, XH_COMP_TRB_ERROR, slot_id); break; }
            drop = xh_rd32(flags); add = xh_rd32(flags + 4);
            xh_slot_t *s = &x->slots[slot_id];
            for (int dci = 2; dci <= XH_MAX_DCI; ++dci) {
                if ((drop & (1U << dci)) && !(add & (1U << dci))) memset(&s->eps[dci], 0, sizeof(s->eps[dci]));
                if (add & (1U << dci)) {
                    uint8_t ep[32]; uint64_t in_ep = in_ctx + 0x20ULL + (uint64_t)dci * 0x20ULL;
                    if (!xh_ram_read(x, in_ep, ep, 32)) continue;
                    xh_ep_t *e = &s->eps[dci];
                    e->state = XH_EP_RUNNING;
                    e->type = (int)((xh_rd32(ep + 4) >> 3) & 7);
                    e->max_pkt = (int)((xh_rd32(ep + 4) >> 16) & 0xFFFF);
                    uint64_t deq = xh_rd64(ep + 8);
                    e->dequeue = deq & ~0xFULL; e->cycle = (deq & 1ULL) != 0ULL; e->next_due_ns = 0;
                    xh_wr32(ep, (xh_rd32(ep) & ~7U) | XH_EP_RUNNING);
                    xh_ram_write(x, out_ctx + (uint64_t)dci * 0x20ULL, ep, 32);
                }
            }
            s->state = 3;
            xh_push_cmd_completion(x, trb_addr, XH_COMP_SUCCESS, slot_id);
            break;
        }
        case XH_CMD_STOP_ENDPOINT: {
            if (slot_id < 1 || slot_id > XH_MAX_SLOTS || !x->slots[slot_id].enabled) { xh_push_cmd_completion(x, trb_addr, XH_COMP_SLOT_NOT_ENABLED, slot_id); break; }
            int dci = (int)((ctrl >> 16) & 0x1F);
            xh_ep_t *e = (dci >= 1 && dci <= XH_MAX_DCI) ? &x->slots[slot_id].eps[dci] : NULL;
            if (!e || e->state != XH_EP_RUNNING) { xh_push_cmd_completion(x, trb_addr, XH_COMP_EP_NOT_ENABLED, slot_id); break; }
            uint8_t raw2[16]; uint32_t c2 = 0;
            if (xh_trb_ready(x, e, raw2, &c2)) {
                xh_push_transfer_event(x, slot_id, dci, XH_COMP_STOPPED, 0, false, xh_rd64(raw2));
            }
            ocriscv_usb_device_endpoint_reset(x->ports[x->slots[slot_id].port - 1].dev, dci);
            xh_push_cmd_completion(x, trb_addr, XH_COMP_SUCCESS, slot_id);
            break;
        }
        case XH_CMD_SET_TR_DEQUEUE: {
            if (slot_id < 1 || slot_id > XH_MAX_SLOTS || !x->slots[slot_id].enabled) { xh_push_cmd_completion(x, trb_addr, XH_COMP_SLOT_NOT_ENABLED, slot_id); break; }
            int dci = (int)((ctrl >> 16) & 0x1F);
            xh_ep_t *e = (dci >= 1 && dci <= XH_MAX_DCI) ? &x->slots[slot_id].eps[dci] : NULL;
            if (!e) { xh_push_cmd_completion(x, trb_addr, XH_COMP_EP_NOT_ENABLED, slot_id); break; }
            e->dequeue = param & ~0xFULL; e->cycle = (param & 1ULL) != 0ULL; e->next_due_ns = 0;
            xh_push_cmd_completion(x, trb_addr, XH_COMP_SUCCESS, slot_id);
            break;
        }
        case XH_CMD_RESET_ENDPOINT: {
            if (slot_id < 1 || slot_id > XH_MAX_SLOTS || !x->slots[slot_id].enabled) { xh_push_cmd_completion(x, trb_addr, XH_COMP_SLOT_NOT_ENABLED, slot_id); break; }
            int dci = (int)((ctrl >> 16) & 0x1F);
            if (dci >= 1 && dci <= XH_MAX_DCI) ocriscv_usb_device_endpoint_reset(x->ports[x->slots[slot_id].port - 1].dev, dci);
            xh_push_cmd_completion(x, trb_addr, XH_COMP_SUCCESS, slot_id);
            break;
        }
        case XH_CMD_RESET_DEVICE:
        case XH_CMD_EVALUATE_CONTEXT:
        case XH_CMD_NOOP:
        case 22:
            xh_push_cmd_completion(x, trb_addr, XH_COMP_SUCCESS, slot_id);
            break;
        default:
            xh_push_cmd_completion(x, trb_addr, XH_COMP_TRB_ERROR, slot_id);
            break;
        }
    }
    x->crcr = deq | (x->crcr & 0xFULL);
}
static void xh_setup_event_ring(ocriscv_xhci_usb_t *x) {
    if (x->erstsz == 0 || x->erstba_lo == 0) { x->event_ready = false; return; }
    uint64_t erst = ((uint64_t)x->erstba_hi << 32) | x->erstba_lo;
    uint8_t entry[16];
    if (!ocriscv_ram_read(x->machine, erst, entry, 16)) { x->event_ready = false; return; }
    x->event_ring_base = xh_rd64(entry);
    x->event_ring_size = xh_rd32(entry + 8);
    x->event_ready = x->event_ring_base != 0 && x->event_ring_size > 0;
    if (x->event_ready) { x->event_idx = 0; x->event_cycle = true; }
}
static uint64_t xh_read_bar(void *ctx, int bar, uint64_t off, uint32_t width) {
    ocriscv_xhci_usb_t *x = (ocriscv_xhci_usb_t *)ctx;
    if (bar != 0 || off + width > OCRISCV_XHCI_BAR_MMIO_SIZE) return (1ULL << (width * 8U)) - 1ULL;
    uint64_t res = 0;
    for (uint32_t i = 0; i < width; ++i) {
        uint64_t a = off + i;
        uint32_t word = 0;
        if (a >= XH_OP_PORTS_BASE && a < XH_OP_PORTS_BASE + (uint64_t)XH_MAX_PORTS * XH_PORT_STRIDE) {
            int port = (int)((a - XH_OP_PORTS_BASE) / XH_PORT_STRIDE) + 1;
            word = xh_port_read(x, port);
        } else switch (a & ~3ULL) {
        case XH_CAP_CAPLEN_HCIVERSION: word = 0x01000040U; break;
        case XH_CAP_HCSPARAMS1: word = ((uint32_t)XH_MAX_PORTS << 24) | (1U << 8) | (uint32_t)XH_MAX_SLOTS; break;
        case XH_CAP_HCSPARAMS2: word = 0x00000070U; break;
        case XH_CAP_HCCPARAMS1: word = 0x00080001U; break;
        case XH_CAP_DBOFF: word = XH_DB_BASE; break;
        case XH_CAP_RTSOFF: word = XH_RT_BASE; break;
        case 0x20U: word = 0x02000402U; break;
        case 0x24U: word = 0x20425355U; break;
        case 0x28U: word = (11U << 8) | 1U; break;
        case 0x2CU: word = 0; break;
        case 0x30U: word = 0x03000002U; break;
        case 0x34U: word = 0x20425355U; break;
        case 0x38U: word = (2U << 8) | 12U; break;
        case 0x3CU: word = 0; break;
        case XH_OP_USBCMD: word = x->usbcmd; break;
        case XH_OP_USBSTS: word = x->usbsts | ((x->usbcmd & XH_USBCMD_RS) ? 0U : 1U); break;
        case XH_OP_PAGESIZE: word = x->pagesize; break;
        case XH_OP_CONFIG: word = x->config; break;
        case XH_OP_CRCR_LO: word = (uint32_t)x->crcr; break;
        case XH_OP_CRCR_HI: word = (uint32_t)(x->crcr >> 32); break;
        case XH_OP_DCBAAP_LO: word = (uint32_t)x->dcbaap; break;
        case XH_OP_DCBAAP_HI: word = (uint32_t)(x->dcbaap >> 32); break;
        case XH_RT_MFINDEX: word = (uint32_t)((xh_now(x) / 125000ULL) & 0xFFFFFFU); break;
        case XH_RT_IR0 + XH_RT_IMAN: word = x->iman; break;
        case XH_RT_IR0 + XH_RT_IMOD: word = x->imod; break;
        case XH_RT_IR0 + XH_RT_ERSTSZ: word = x->erstsz; break;
        case XH_RT_IR0 + XH_RT_ERSTBA_LO: word = x->erstba_lo; break;
        case XH_RT_IR0 + XH_RT_ERSTBA_HI: word = x->erstba_hi; break;
        case XH_RT_IR0 + XH_RT_ERDP_LO: word = x->erdp_lo; break;
        case XH_RT_IR0 + XH_RT_ERDP_HI: word = x->erdp_hi; break;
        default: word = 0; break;
        }
        res |= (uint64_t)((word >> ((a & 3U) * 8U)) & 0xFFU) << (i * 8U);
    }
    return res;
}
static void xh_write_op4(ocriscv_xhci_usb_t *x, uint32_t off, uint32_t val) {
    if (off == XH_OP_USBCMD) {
        if (val & XH_USBCMD_HCRST) { xh_reset_controller(x); return; }
        bool was = (x->usbcmd & XH_USBCMD_RS) != 0;
        x->usbcmd = val & (XH_USBCMD_RS|XH_USBCMD_INTE|8U|0x400U|0x800U);
        if ((x->usbcmd & XH_USBCMD_RS) && !was) { for (int p = 1; p <= XH_MAX_PORTS; ++p) xh_port_send_psc(x, p); }
        xh_refresh_intx(x);
    } else if (off == XH_OP_USBSTS) { x->usbsts &= ~val; xh_refresh_intx(x); }
    else if (off == XH_OP_PAGESIZE) x->pagesize = val;
    else if (off == XH_OP_DNCTRL) x->dnctrl = val;
    else if (off == XH_OP_CONFIG) x->config = val;
    else if (off == XH_OP_CRCR_LO) { x->crcr = (x->crcr & 0xFFFFFFFF00000000ULL) | (val & 0xFFFFFFF0U); x->cmd_cycle = (val & 1U) != 0; x->crcr = (x->crcr & ~1ULL) | (x->cmd_cycle ? 1ULL : 0ULL); }
    else if (off == XH_OP_CRCR_HI) x->crcr = (x->crcr & 0xFFFFFFFFULL) | ((uint64_t)val << 32);
    else if (off == XH_OP_DCBAAP_LO) x->dcbaap = (x->dcbaap & 0xFFFFFFFF00000000ULL) | val;
    else if (off == XH_OP_DCBAAP_HI) x->dcbaap = (x->dcbaap & 0xFFFFFFFFULL) | ((uint64_t)val << 32);
}
static void xh_write_bar(void *ctx, int bar, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_xhci_usb_t *x = (ocriscv_xhci_usb_t *)ctx;
    if (bar != 0 || off + width > OCRISCV_XHCI_BAR_MMIO_SIZE) return;
    if (width == 8) {
        xh_write_bar(ctx, bar, off, 4, (uint64_t)(uint32_t)value);
        xh_write_bar(ctx, bar, off + 4, 4, (uint64_t)(uint32_t)(value >> 32));
        return;
    }
    if (off >= XH_OP_PORTS_BASE && off < XH_OP_PORTS_BASE + (uint64_t)XH_MAX_PORTS * XH_PORT_STRIDE) {
        int port = (int)((off - XH_OP_PORTS_BASE) / XH_PORT_STRIDE) + 1;
        xh_port_t *p = &x->ports[port - 1];
        uint32_t v = (uint32_t)value;
        if (width == 4) {
            v = (uint32_t)value;
            p->change_bits &= ~(v & XH_PORTSC_CHANGE_MASK);
            p->pic = (int)((v & (3U << XH_PORTSC_PIC_SHIFT)) >> XH_PORTSC_PIC_SHIFT);
            p->wake_bits = v & 0x0E000000U;
            if ((v & XH_PORTSC_LWS) != 0) { int newp = (int)((v >> 5) & 0xF); if (newp != p->pls) { p->pls = newp; p->change_bits |= XH_PORTSC_PLC; } }
            if (v & XH_PORTSC_PR) {
                if (p->dev) { x->port_resets++; p->enabled = true; p->pls = 0; p->change_bits |= XH_PORTSC_PRC; p->psc_sent = false; ocriscv_usb_device_reset(p->dev, false); }
            }
            if (v & XH_PORTSC_PED) { /* keep enabled */ }
        }
        return;
    }
    if (off == XH_RT_IR0 + XH_RT_IMAN && width == 4) {
        if ((uint32_t)value & XH_IMAN_IP) { x->iman &= ~XH_IMAN_IP; x->usbsts &= ~XH_USBSTS_EINT; }
        x->iman = (x->iman & ~XH_IMAN_IE) | ((uint32_t)value & XH_IMAN_IE);
        xh_refresh_intx(x); return;
    }
    if (off == XH_RT_IR0 + XH_RT_IMOD && width == 4) { x->imod = (uint32_t)value; return; }
    if (off == XH_RT_IR0 + XH_RT_ERSTSZ && width == 4) { x->erstsz = (uint32_t)value; xh_setup_event_ring(x); return; }
    if (off == XH_RT_IR0 + XH_RT_ERSTBA_LO && width == 4) { x->erstba_lo = (uint32_t)value; xh_setup_event_ring(x); return; }
    if (off == XH_RT_IR0 + XH_RT_ERSTBA_HI && width == 4) { x->erstba_hi = (uint32_t)value; xh_setup_event_ring(x); return; }
    if (off == XH_RT_IR0 + XH_RT_ERDP_LO && width == 4) {
        x->erdp_lo = (uint32_t)value & ~0x7U;
        if ((uint32_t)value & XH_ERDP_EHB) { x->iman &= ~XH_IMAN_IP; x->usbsts &= ~XH_USBSTS_EINT; }
        xh_refresh_intx(x); return;
    }
    if (off == XH_RT_IR0 + XH_RT_ERDP_HI && width == 4) { x->erdp_hi = (uint32_t)value; return; }
    if (off >= XH_DB_BASE && off < XH_DB_BASE + (uint64_t)(XH_MAX_SLOTS + 1) * 4ULL && width == 4) {
        int target = (int)((off - XH_DB_BASE) / 4U);
        if (target == 0) xh_cmd_ring(x);
        else if (target <= XH_MAX_SLOTS) {
            uint32_t dci = (uint32_t)value & 0xFFU;
            uint64_t now = xh_now(x);
            if (dci == 0) { for (int d = 1; d <= XH_MAX_DCI; ++d) xh_process_ep(x, target, d, now, true); }
            else xh_process_ep(x, target, (int)dci, now, true);
        }
        return;
    }
    if (width == 4) xh_write_op4(x, (uint32_t)off, (uint32_t)value);
}
static void xh_reset_op(void *ctx) { xh_reset_controller((ocriscv_xhci_usb_t *)ctx); }
static const ocriscv_pci_device_ops_t k_xhci_ops = { .read_bar = xh_read_bar, .write_bar = xh_write_bar, .reset = xh_reset_op };
ocriscv_xhci_usb_t *ocriscv_xhci_usb_create(ocriscv_pci_bus_t *bus, int slot, ocriscv_machine_t *machine) {
    if (!bus || !machine) return NULL;
    ocriscv_xhci_usb_t *x = (ocriscv_xhci_usb_t *)calloc(1, sizeof(*x));
    if (!x) return NULL;
    x->bus = bus; x->slot = slot; x->machine = machine;
    for (int p = 0; p < XH_MAX_PORTS; ++p) { x->ports[p].pls = 5; x->ports[p].pic = 0; }
    x->pci = ocriscv_pci_device_create(0x1B36, 0x000D, 0x01, 0x0C0330, 0x1AF4, 0x1100, 1, &k_xhci_ops, x);
    if (!x->pci) { free(x); return NULL; }
    ocriscv_pci_device_set_config_byte(x->pci, 0x60, 0x30);
    ocriscv_pci_device_set_config_byte(x->pci, 0x61, 0x00);
    ocriscv_pci_device_define_memory_bar(x->pci, 0, OCRISCV_XHCI_BAR_MMIO_SIZE);
    if (!ocriscv_pci_bus_attach(bus, slot, x->pci)) { ocriscv_pci_device_destroy(x->pci); free(x); return NULL; }
    xh_reset_controller(x);
    x->kbd = ocriscv_usb_hid_create(false);
    x->tablet = ocriscv_usb_hid_create(true);
    if (x->kbd) (void)ocriscv_xhci_usb_attach_port_device(x, 1, ocriscv_usb_hid_device(x->kbd));
    if (x->tablet) (void)ocriscv_xhci_usb_attach_port_device(x, 2, ocriscv_usb_hid_device(x->tablet));
    return x;
}
void ocriscv_xhci_usb_destroy(ocriscv_xhci_usb_t *x) {
    if (!x) return;
    if (x->bus) ocriscv_pci_bus_detach(x->bus, x->slot);
    ocriscv_pci_device_destroy(x->pci);
    if (x->kbd) ocriscv_usb_hid_destroy(x->kbd);
    if (x->tablet) ocriscv_usb_hid_destroy(x->tablet);
    free(x);
}
ocriscv_pci_device_t *ocriscv_xhci_usb_pci_device(ocriscv_xhci_usb_t *x) { return x ? x->pci : NULL; }
void ocriscv_xhci_usb_set_clock(ocriscv_xhci_usb_t *x, ocriscv_audio_clock_fn fn, void *user) { if (x) { x->clock_fn = fn; x->clock_user = user; } }
bool ocriscv_xhci_usb_attach_port_device(ocriscv_xhci_usb_t *x, int port, ocriscv_usb_device_t *dev) {
    if (!x || !dev || port < 1 || port > XH_MAX_PORTS) return false;
    xh_port_t *p = &x->ports[port - 1];
    if (p->dev) return false;
    p->dev = dev; p->enabled = false; p->pls = 5; p->pic = 0; p->change_bits = XH_PORTSC_CSC; p->psc_sent = false;
    ocriscv_usb_device_reset(dev, false);
    return true;
}
ocriscv_usb_device_t *ocriscv_xhci_usb_detach_port_device(ocriscv_xhci_usb_t *x, int port) {
    if (!x || port < 1 || port > XH_MAX_PORTS) return NULL;
    xh_port_t *p = &x->ports[port - 1];
    ocriscv_usb_device_t *d = p->dev;
    if (!d) return NULL;
    p->dev = NULL; p->enabled = false; p->pls = 5; p->change_bits |= XH_PORTSC_CSC; p->psc_sent = false;
    int slot = xh_find_slot_for_port(x, port);
    if (slot > 0) memset(&x->slots[slot], 0, sizeof(x->slots[slot]));
    if (port == 1 && x->kbd && d == ocriscv_usb_hid_device(x->kbd)) x->kbd = NULL;
    if (port == 2 && x->tablet && d == ocriscv_usb_hid_device(x->tablet)) x->tablet = NULL;
    return d;
}
ocriscv_usb_hid_t *ocriscv_xhci_usb_keyboard(ocriscv_xhci_usb_t *x) { return x ? x->kbd : NULL; }
ocriscv_usb_hid_t *ocriscv_xhci_usb_tablet(ocriscv_xhci_usb_t *x) { return x ? x->tablet : NULL; }
bool ocriscv_xhci_usb_push_hid_key(ocriscv_xhci_usb_t *x, int usage, bool pressed) { return x && x->kbd ? ocriscv_usb_hid_push_key(x->kbd, usage, pressed) : false; }
int ocriscv_xhci_usb_release_all_keys(ocriscv_xhci_usb_t *x) { return x && x->kbd ? ocriscv_usb_hid_release_all_keys(x->kbd) : 0; }
void ocriscv_xhci_usb_push_mouse_move_pixel(ocriscv_xhci_usb_t *x, int px, int py, int w, int h) { if (x && x->tablet) ocriscv_usb_hid_push_mouse_pixel(x->tablet, px, py, w, h); }
void ocriscv_xhci_usb_push_mouse_button(ocriscv_xhci_usb_t *x, int b, bool p) { if (x && x->tablet) ocriscv_usb_hid_push_mouse_button(x->tablet, b, p); }
void ocriscv_xhci_usb_push_mouse_wheel(ocriscv_xhci_usb_t *x, int d) { if (x && x->tablet) ocriscv_usb_hid_push_mouse_wheel(x->tablet, d); }
int ocriscv_xhci_usb_keyboard_leds(const ocriscv_xhci_usb_t *x) { return x && x->kbd ? ocriscv_usb_hid_keyboard_leds(x->kbd) : 0; }
uint64_t ocriscv_xhci_usb_keyboard_completed_reports(const ocriscv_xhci_usb_t *x) { return x && x->kbd ? ocriscv_usb_hid_completed_reports(x->kbd) : 0; }
uint64_t ocriscv_xhci_usb_tablet_completed_reports(const ocriscv_xhci_usb_t *x) { return x && x->tablet ? ocriscv_usb_hid_completed_reports(x->tablet) : 0; }
void ocriscv_xhci_usb_poll(ocriscv_xhci_usb_t *x) {
    if (!x) return;
    if ((x->usbcmd & XH_USBCMD_RS) == 0) return;
    for (int p = 1; p <= XH_MAX_PORTS; ++p) xh_port_send_psc(x, p);
    uint64_t now = xh_now(x);
    for (int s = 1; s <= XH_MAX_SLOTS; ++s) {
        if (!x->slots[s].enabled) continue;
        for (int d = 1; d <= XH_MAX_DCI; ++d) {
            xh_ep_t *e = &x->slots[s].eps[d];
            if (!xh_ep_enabled(e)) continue;
            if (e->type == XH_EP_TYPE_CONTROL) continue;
            xh_process_ep(x, s, d, now, false);
        }
    }
}
int ocriscv_xhci_usb_event_count(const ocriscv_xhci_usb_t *x) { return x ? (int)x->event_idx : 0; }

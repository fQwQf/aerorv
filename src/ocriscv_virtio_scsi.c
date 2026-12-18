/* Pure-C VirtIO-MMIO v2 SCSI host adapter core (device ID 8). */
#include "ocriscv_virtio_common.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VSC_MAGIC 0x74726976U
#define VSC_DEVICE_ID 8U
#define VSC_VENDOR 0x554D4551U
#define VSC_NUM_QUEUES 3U
#define VSC_QUEUE_CONTROL 0U
#define VSC_QUEUE_EVENT 1U
#define VSC_QUEUE_REQUEST 2U
#define VSC_QUEUE_NUM_MAX 128U
#define VSC_MAX_TARGETS 24
#define VSC_MAX_TRANSFER (16U * 1024U * 1024U)
#define VSC_DMA_CHUNK (64U * 1024U)
#define VSC_MAX_EVENTS 64U
#define VSC_MAX_DESCS 256U
#define VSC_FIXED_SENSE_LEN 18U
#define VSC_CMD_REQ_PREFIX_LEN 19U
#define VSC_CMD_RESP_PREFIX_LEN 12U
#define VSC_EVENT_STRUCT_SIZE 16U
#define VSC_F_VERSION_1 (1ULL << 32)
#define VSC_F_HOTPLUG (1ULL << 1)
#define VSC_F_CHANGE (1ULL << 2)
#define VSC_S_DRIVER_OK 0x04U
#define VSC_MMIO_INT_VRING 1U
#define VSC_MMIO_INT_CONFIG 2U
#define VSC_S_OK 0U
#define VSC_S_OVERRUN 1U
#define VSC_S_BAD_TARGET 3U
#define VSC_S_FAILURE 9U
#define VSC_S_FN_COMPLETE 0U
#define VSC_S_FN_REJECTED 11U
#define VSC_S_INCORRECT_LUN 12U
#define VSC_T_TMF 0U
#define VSC_T_AN_QUERY 1U
#define VSC_T_AN_SUBSCRIBE 2U
#define VSC_T_TRANSPORT_RESET 1U
#define VSC_T_ASYNC_NOTIFY 2U
#define VSC_T_PARAM_CHANGE 3U
#define VSC_T_EVENTS_MISSED 0x80000000U
#define VSC_EVT_ASYNC_MEDIA_CHANGE (1U << 4)
#define VSC_EVT_ASYNC_OPERATIONAL_CHANGE (1U << 1)
#define VSC_SCSI_STATUS_GOOD 0x00U
#define VSC_SCSI_STATUS_CHECK_CONDITION 0x02U
#define VSC_TYPE_DISK 0x00U
#define VSC_TYPE_ROM 0x05U
#define VSC_CDB_TEST_UNIT_READY 0x00U
#define VSC_CDB_REQUEST_SENSE 0x03U
#define VSC_CDB_FORMAT_UNIT 0x04U
#define VSC_CDB_INQUIRY 0x12U
#define VSC_CDB_MODE_SELECT_6 0x15U
#define VSC_CDB_MODE_SENSE_6 0x1AU
#define VSC_CDB_START_STOP_UNIT 0x1BU
#define VSC_CDB_PREVENT_ALLOW_MEDIUM_REMOVAL 0x1EU
#define VSC_CDB_READ_FORMAT_CAPACITIES 0x23U
#define VSC_CDB_READ_CAPACITY_10 0x25U
#define VSC_CDB_READ_10 0x28U
#define VSC_CDB_WRITE_10 0x2AU
#define VSC_CDB_SYNCHRONIZE_CACHE_10 0x35U
#define VSC_CDB_READ_TOC 0x43U
#define VSC_CDB_GET_CONFIGURATION 0x46U
#define VSC_CDB_GET_EVENT_STATUS_NOTIFICATION 0x4AU
#define VSC_CDB_READ_DISC_INFORMATION 0x51U
#define VSC_CDB_READ_TRACK_INFORMATION 0x52U
#define VSC_CDB_RESERVE_TRACK 0x53U
#define VSC_CDB_MODE_SELECT_10 0x55U
#define VSC_CDB_MODE_SENSE_10 0x5AU
#define VSC_CDB_CLOSE_TRACK_SESSION 0x5BU
#define VSC_CDB_READ_BUFFER_CAPACITY 0x5CU
#define VSC_CDB_SEND_CUE_SHEET 0x5DU
#define VSC_CDB_READ_16 0x88U
#define VSC_CDB_WRITE_16 0x8AU
#define VSC_CDB_SYNCHRONIZE_CACHE_16 0x91U
#define VSC_CDB_SERVICE_ACTION_IN_16 0x9EU
#define VSC_CDB_REPORT_LUNS 0xA0U
#define VSC_CDB_BLANK 0xA1U
#define VSC_CDB_READ_12 0xA8U
#define VSC_CDB_WRITE_12 0xAAU
#define VSC_CDB_GET_PERFORMANCE 0xACU
#define VSC_CDB_READ_DISC_STRUCTURE 0xADU
#define VSC_CDB_SET_STREAMING 0xB6U
#define VSC_CDB_SET_CD_SPEED 0xBBU
#define VSC_CDB_MECHANISM_STATUS 0xBDU
#define VSC_SENSE_NO_SENSE 0x00
#define VSC_SENSE_NOT_READY 0x02
#define VSC_SENSE_MEDIUM_ERROR 0x03
#define VSC_SENSE_ILLEGAL_REQUEST 0x05
#define VSC_SENSE_UNIT_ATTENTION 0x06
#define VSC_SENSE_DATA_PROTECT 0x07
#define VSC_SENSE_BLANK_CHECK 0x08
#define VSC_ASC_NONE 0x00
#define VSC_ASC_LUN_NOT_READY 0x04
#define VSC_ASC_WRITE_ERROR 0x0C
#define VSC_ASC_UNRECOVERED_READ_ERROR 0x11
#define VSC_ASC_INVALID_COMMAND_OPCODE 0x20
#define VSC_ASC_LBA_OUT_OF_RANGE 0x21
#define VSC_ASC_INVALID_FIELD_IN_CDB 0x24
#define VSC_ASC_LUN_NOT_SUPPORTED 0x25
#define VSC_ASC_INVALID_FIELD_IN_PARAM_LIST 0x26
#define VSC_ASC_WRITE_PROTECTED 0x27
#define VSC_ASC_MEDIUM_MAY_HAVE_CHANGED 0x28
#define VSC_ASC_PARAMETERS_CHANGED 0x2A
#define VSC_ASCQ_CAPACITY_DATA_CHANGED 0x09
#define VSC_ASC_MEDIUM_NOT_PRESENT 0x3A
#define VSC_GESN_NO_CHANGE 0U
#define VSC_GESN_NEW_MEDIA 2U
#define VSC_GESN_REMOVAL 3U
#define VSC_GESN_CHANGED 4U

typedef struct vsc_target {
    bool attached;
    ocriscv_scsi_target_kind_t kind;
    ocriscv_block_backend_t *backend;
    bool optical_burner;
    char product_id[24];
    char label[64];
    int ua_asc, ua_ascq, last_sk, last_asc, last_ascq, gesn_event;
    bool prevent_removal;
    uint32_t subscribed_events;
    uint8_t write_params[52];
} vsc_target_t;
typedef struct vsc_event { uint32_t event; int target; int lun; uint32_t reason; } vsc_event_t;
typedef struct vsc_result {
    int virtio_resp;
    int scsi_status;
    uint32_t sense_len;
    uint8_t sense[VSC_FIXED_SENSE_LEN];
    uint32_t data_in_written;
    int64_t resid;
} vsc_result_t;
struct ocriscv_virtio_scsi {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    ocriscv_vqueue_t queues[VSC_NUM_QUEUES];
    vsc_target_t targets[VSC_MAX_TARGETS];
    vsc_event_t events[VSC_MAX_EVENTS];
    uint32_t ev_head, ev_tail, ev_count;
    int guest_ejects[16];
    uint32_t ge_head, ge_tail, ge_count;
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status, cfg_gen;
    uint64_t drv_feat;
    uint32_t sense_size, cdb_size, raw_sense_size, raw_cdb_size;
    bool events_missed;
    ocriscv_scsi_eject_fn eject_fn;
    void *eject_user;
};
static uint32_t vsc_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static uint16_t vsc_be16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0]<<8) | p[1]); }
static uint32_t vsc_be32(const uint8_t *p) { return ((uint32_t)p[0]<<24) | ((uint32_t)p[1]<<16) | ((uint32_t)p[2]<<8) | p[3]; }
static uint64_t vsc_be64(const uint8_t *p) { return ((uint64_t)vsc_be32(p)<<32) | vsc_be32(p + 4); }
static void vsc_wr32le(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void vsc_wr16be(uint8_t *p, uint16_t v) { p[0]=(uint8_t)(v>>8); p[1]=(uint8_t)v; }
static void vsc_wr32be(uint8_t *p, uint32_t v) { p[0]=(uint8_t)(v>>24); p[1]=(uint8_t)(v>>16); p[2]=(uint8_t)(v>>8); p[3]=(uint8_t)v; }
static void vsc_wr64be(uint8_t *p, uint64_t v) { vsc_wr32be(p, (uint32_t)(v>>32)); vsc_wr32be(p + 4, (uint32_t)v); }
static void vsc_update_irq(ocriscv_virtio_scsi_t *s) {
    if (s->plic) ocriscv_plic_set_irq_level(s->plic, s->irq, s->irq_status != 0);
}
static uint32_t vsc_sector_size(const vsc_target_t *t) {
    return t->kind == OCRISCV_SCSI_TARGET_OPTICAL ? OCRISCV_SCSI_SECTOR_OPTICAL : OCRISCV_SCSI_SECTOR_DISK;
}
static bool vsc_is_removable(const vsc_target_t *t) { return t->kind == OCRISCV_SCSI_TARGET_OPTICAL || t->kind == OCRISCV_SCSI_TARGET_FLOPPY; }
static uint8_t vsc_scsi_type(const vsc_target_t *t) { return t->kind == OCRISCV_SCSI_TARGET_OPTICAL ? VSC_TYPE_ROM : VSC_TYPE_DISK; }
static uint64_t vsc_total_blocks(const vsc_target_t *t) {
    if (!t->backend) return 0;
    uint64_t size = ocriscv_block_backend_size(t->backend);
    uint32_t ss = vsc_sector_size(t);
    if (t->kind == OCRISCV_SCSI_TARGET_OPTICAL) return (size + ss - 1ULL) / ss;
    return size / ss;
}
static bool vsc_read_only_effective(const vsc_target_t *t) {
    if (t->kind == OCRISCV_SCSI_TARGET_OPTICAL && !t->optical_burner) return true;
    return t->backend == NULL || ocriscv_block_backend_is_read_only(t->backend);
}
static void vsc_init_write_params(uint8_t p[52], bool changeable) {
    memset(p, 0, 52);
    p[0] = 0x05;
    p[1] = 0x32;
    if (changeable) {
        p[2] = 0x7F; p[3] = 0xFF; p[4] = 0x0F; p[5] = 0xFF; p[7] = 0x3F; p[8] = 0xFF;
        for (int i = 10; i < 16; ++i) p[i] = 0xFF;
    } else {
        p[2] = 0x01; p[3] = 0x04; p[4] = 0x08; p[13] = 16; p[15] = 150;
    }
}
static void vsc_set_product(vsc_target_t *t, const char *pid) {
    if (pid && *pid) {
        memset(t->product_id, ' ', 16);
        size_t n = strlen(pid);
        if (n > 16) n = 16;
        memcpy(t->product_id, pid, n);
        t->product_id[16] = 0;
    } else {
        const char *def = t->kind == OCRISCV_SCSI_TARGET_OPTICAL ? (t->optical_burner ? "Optical Burner  " : "Optical CD-ROM  ")
                        : (t->kind == OCRISCV_SCSI_TARGET_FLOPPY ? "OC Floppy Drive " : "OC External HDD ");
        memset(t->product_id, ' ', 16);
        memcpy(t->product_id, def, strlen(def) > 16 ? 16 : strlen(def));
        t->product_id[16] = 0;
    }
}
static size_t vsc_stream_total(const ocriscv_vdesc_t *d, size_t n, bool writable) {
    size_t total = 0;
    for (size_t i = 0; i < n; ++i) if (((d[i].flags & 2U) != 0U) == writable) total += d[i].len;
    return total;
}
static size_t vsc_stream_rw(ocriscv_machine_t *m, const ocriscv_vdesc_t *d, size_t n, bool writable,
                            uint64_t off, uint8_t *buf, size_t len, bool write) {
    size_t total = vsc_stream_total(d, n, writable);
    if (off >= total || len == 0U) return 0U;
    if ((uint64_t)len > total - off) len = (size_t)(total - off);
    size_t copied = 0, cursor = 0;
    for (size_t i = 0; i < n && copied < len; ++i) {
        if (((d[i].flags & 2U) != 0U) != writable || d[i].len == 0U) continue;
        uint64_t seg_end = cursor + d[i].len;
        if (seg_end > off + copied) {
            uint64_t seg_off = (off + copied) - cursor;
            size_t avail = d[i].len - (size_t)seg_off;
            size_t take = len - copied < avail ? len - copied : avail;
            if (write) ocriscv_ram_write(m, d[i].addr + seg_off, buf + copied, take);
            else ocriscv_ram_read(m, d[i].addr + seg_off, buf + copied, take);
            copied += take;
        }
        cursor = seg_end;
    }
    return copied;
}
static void vsc_set_check(vsc_result_t *r, int sk, int asc, int ascq, int64_t resid) {
    r->virtio_resp = VSC_S_OK;
    r->scsi_status = VSC_SCSI_STATUS_CHECK_CONDITION;
    r->sense_len = VSC_FIXED_SENSE_LEN;
    memset(r->sense, 0, sizeof(r->sense));
    r->sense[0] = 0x70;
    r->sense[2] = (uint8_t)(sk & 0x0F);
    r->sense[7] = VSC_FIXED_SENSE_LEN - 8;
    r->sense[12] = (uint8_t)(asc & 0xFF);
    r->sense[13] = (uint8_t)(ascq & 0xFF);
    r->data_in_written = 0;
    r->resid = resid > 0 ? resid : 0;
}
static void vsc_record_sense(vsc_target_t *t, int sk, int asc, int ascq) {
    t->last_sk = sk & 0x0F; t->last_asc = asc & 0xFF; t->last_ascq = ascq & 0xFF;
}
static void vsc_fail(vsc_target_t *t, vsc_result_t *r, int sk, int asc, int ascq, int64_t resid) {
    vsc_record_sense(t, sk, asc, ascq);
    vsc_set_check(r, sk, asc, ascq, resid);
}
static void vsc_write_data_in(ocriscv_machine_t *m, const ocriscv_vdesc_t *d, size_t n, size_t resp_hdr_len,
                              const uint8_t *payload, size_t plen, uint32_t alloc_len, uint64_t data_in_cap,
                              vsc_result_t *r) {
    uint64_t limit = alloc_len;
    if (limit > data_in_cap) limit = data_in_cap;
    size_t to_write = plen < limit ? plen : (size_t)limit;
    if (to_write > 0U) vsc_stream_rw(m, d, n, true, resp_hdr_len, (uint8_t *)payload, to_write, true);
    r->data_in_written = (uint32_t)to_write;
    int64_t residual = (int64_t)data_in_cap - (int64_t)to_write;
    r->resid = residual > 0 ? residual : 0;
}
static void vsc_lba_to_msf(uint64_t lba, uint8_t out[3]) {
    uint64_t frames = lba + 150ULL;
    out[2] = (uint8_t)(frames % 75ULL);
    uint64_t total_sec = frames / 75ULL;
    out[1] = (uint8_t)(total_sec % 60ULL);
    out[0] = (uint8_t)(total_sec / 60ULL > 99ULL ? 99ULL : total_sec / 60ULL);
}
static void vsc_write_toc_addr(uint8_t *dst, uint64_t lba, bool msf) {
    if (msf) { dst[0] = 0; uint8_t m[3]; vsc_lba_to_msf(lba, m); memcpy(dst + 1, m, 3); }
    else vsc_wr32be(dst, (uint32_t)(lba > 0xFFFFFFFFULL ? 0xFFFFFFFFULL : lba));
}
static uint8_t vsc_optical_profile(const vsc_target_t *t) {
    if (!t->backend) return 0x00;
    uint64_t size = ocriscv_block_backend_size(t->backend);
    if (size > 4700000000ULL) return 0x0040;
    if (size > 700ULL * 1024ULL * 1024ULL) return 0x0010;
    return 0x0008;
}
static size_t vsc_build_mode_pages(const vsc_target_t *t, int page_code, int pc, uint8_t *out, size_t cap) {
    uint8_t tmp[256];
    size_t len = 0;
    uint8_t err_rec[12] = {0};
    err_rec[0] = 0x01; err_rec[1] = 10;
    if (pc == 1) { err_rec[2] = 0x37; err_rec[3] = 0xFF; err_rec[8] = 0xFF; }
    else { err_rec[3] = 5; err_rec[8] = 5; }
    uint8_t cache[20] = {0}; cache[0] = 0x08; cache[1] = 18;
    if (pc != 1) cache[2] = vsc_read_only_effective(t) ? 0x00 : 0x04;
    uint8_t info[12] = {0}; info[0] = 0x1C; info[1] = 10;
    uint8_t caps[28] = {0}; caps[0] = 0x2A; caps[1] = 26;
    if (pc != 1) {
        if (t->optical_burner) {
            caps[2]=0x3F; caps[3]=0x17; caps[4]=0x71; caps[6]=0x29;
            vsc_wr16be(caps+8,0x1B90); vsc_wr16be(caps+12,0x0800); vsc_wr16be(caps+14,0x1B90);
            vsc_wr16be(caps+18,0x1B90); vsc_wr16be(caps+20,0x1B90); vsc_wr16be(caps+26,0x1B90);
        } else {
            caps[2]=0x3B; caps[3]=0x00; caps[4]=0x71; caps[6]=0x29;
            vsc_wr16be(caps+8,0x1B90); vsc_wr16be(caps+12,0x0800); vsc_wr16be(caps+14,0x1B90);
        }
    }
    uint8_t wp[52];
    if (pc == 1) vsc_init_write_params(wp, true);
    else if (pc == 2) vsc_init_write_params(wp, false);
    else memcpy(wp, t->write_params, sizeof(wp));
    if (page_code == 0x00) return 0;
    if (page_code == 0x01) { memcpy(out, err_rec, 12); return 12; }
    if (page_code == 0x05 && t->optical_burner) { memcpy(out, wp, 52); return 52; }
    if (page_code == 0x08) { memcpy(out, cache, 20); return 20; }
    if (page_code == 0x1C) { memcpy(out, info, 12); return 12; }
    if (page_code == 0x2A && t->kind == OCRISCV_SCSI_TARGET_OPTICAL) { memcpy(out, caps, 28); return 28; }
    if (page_code == 0x3F) {
        (void)tmp;
        len = 0;
        const uint8_t *parts[4]; size_t lens[4]; int pcnt = 0;
        parts[pcnt] = err_rec; lens[pcnt++] = 12;
        if (t->kind == OCRISCV_SCSI_TARGET_OPTICAL && t->optical_burner) { parts[pcnt] = wp; lens[pcnt++] = 52; }
        parts[pcnt] = cache; lens[pcnt++] = 20;
        if (t->kind == OCRISCV_SCSI_TARGET_OPTICAL) { parts[pcnt] = caps; lens[pcnt++] = 28; }
        for (int i = 0; i < pcnt && len + lens[i] <= cap; ++i) { memcpy(out + len, parts[i], lens[i]); len += lens[i]; }
        return len;
    }
    return (size_t)-1;
}
static void vsc_emit_event(ocriscv_virtio_scsi_t *s, uint32_t type, int target, int lun, uint32_t reason);
static void vsc_enqueue_event(ocriscv_virtio_scsi_t *s, uint32_t type, int target, int lun, uint32_t reason) {
    if (s->ev_count >= VSC_MAX_EVENTS) {
        s->events_missed = true;
        s->ev_head = (s->ev_head + 1U) % VSC_MAX_EVENTS;
        s->ev_count--;
    }
    vsc_event_t *ev = &s->events[s->ev_tail];
    ev->event = type; ev->target = target; ev->lun = lun; ev->reason = reason;
    s->ev_tail = (s->ev_tail + 1U) % VSC_MAX_EVENTS;
    s->ev_count++;
}
static void vsc_flush_events(ocriscv_virtio_scsi_t *s) {
    ocriscv_vqueue_t *eq = &s->queues[VSC_QUEUE_EVENT];
    if ((s->status & VSC_S_DRIVER_OK) == 0U || !eq->ready || eq->num == 0U || s->ev_count == 0U) return;
    bool any = false;
    uint32_t maxit = eq->num ? eq->num : 1U;
    for (uint32_t it = 0; it < maxit && s->ev_count > 0U; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(s->machine, eq, &head)) break;
        ocriscv_vdesc_t descs[VSC_MAX_DESCS];
        size_t n = ovq_fetch_chain(s->machine, eq, head, descs, VSC_MAX_DESCS);
        vsc_event_t *ev = &s->events[s->ev_head];
        s->ev_head = (s->ev_head + 1U) % VSC_MAX_EVENTS;
        s->ev_count--;
        uint8_t pkt[VSC_EVENT_STRUCT_SIZE];
        memset(pkt, 0, sizeof(pkt));
        uint32_t word = ev->event;
        if (s->events_missed) { word |= VSC_T_EVENTS_MISSED; s->events_missed = false; }
        vsc_wr32le(pkt, word);
        pkt[4] = 1; pkt[5] = (uint8_t)(ev->target & 0xFF);
        pkt[6] = (uint8_t)((ev->lun >> 8) & 0x3F); pkt[7] = (uint8_t)(ev->lun & 0xFF);
        vsc_wr32le(pkt + 12, ev->reason);
        uint32_t written = (uint32_t)vsc_stream_rw(s->machine, descs, n, true, 0, pkt, sizeof(pkt), true);
        ovq_push_used(s->machine, eq, head, written);
        any = true;
    }
    if (any) { s->irq_status |= VSC_MMIO_INT_VRING; vsc_update_irq(s); }
}
static void vsc_process_control(ocriscv_virtio_scsi_t *s) {
    ocriscv_vqueue_t *cq = &s->queues[VSC_QUEUE_CONTROL];
    if (!cq->ready || cq->num == 0U) return;
    bool any = false;
    uint32_t maxit = cq->num ? cq->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(s->machine, cq, &head)) break;
        ocriscv_vdesc_t descs[VSC_MAX_DESCS];
        size_t n = ovq_fetch_chain(s->machine, cq, head, descs, VSC_MAX_DESCS);
        size_t out_total = vsc_stream_total(descs, n, false);
        size_t in_total = vsc_stream_total(descs, n, true);
        if (out_total < 4U || in_total < 1U) { ovq_push_used(s->machine, cq, head, 0); continue; }
        uint8_t buf[32]; memset(buf, 0, sizeof(buf));
        vsc_stream_rw(s->machine, descs, n, false, 0, buf, out_total < sizeof(buf) ? out_total : sizeof(buf), false);
        uint32_t ctrl_type = vsc_le32(buf);
        uint8_t resp[5]; memset(resp, 0, sizeof(resp)); uint32_t rlen = 1;
        if (ctrl_type == VSC_T_TMF) {
            int code = VSC_S_FN_REJECTED;
            if (out_total >= 24U) {
                uint32_t subtype = vsc_le32(buf + 4);
                int target = buf[8] == 1 ? (int)buf[9] : -1;
                int lun_hi = buf[10] & 0x3F, lun_lo = buf[11];
                int lun = (buf[12]|buf[13]|buf[14]|buf[15]) ? 0xFFFF : (lun_hi << 8) | lun_lo;
                if (subtype <= 7U) {
                    if (lun != 0) code = VSC_S_INCORRECT_LUN;
                    else {
                        if (target >= 0 && target < VSC_MAX_TARGETS && s->targets[target].attached &&
                            (subtype == 4U || subtype == 5U)) {
                            vsc_target_t *t = &s->targets[target];
                            t->last_sk = VSC_SENSE_NO_SENSE; t->last_asc = VSC_ASC_NONE; t->last_ascq = 0;
                        }
                        code = VSC_S_FN_COMPLETE;
                    }
                }
            }
            resp[0] = (uint8_t)code; rlen = 1;
        } else if (ctrl_type == VSC_T_AN_QUERY || ctrl_type == VSC_T_AN_SUBSCRIBE) {
            uint32_t supported = VSC_EVT_ASYNC_OPERATIONAL_CHANGE | VSC_EVT_ASYNC_MEDIA_CHANGE;
            uint32_t actual = 0; int code = VSC_S_FN_REJECTED;
            if (out_total >= 16U) {
                int target = buf[4] == 1 ? (int)buf[5] : -1;
                int lun_hi = buf[6] & 0x3F, lun_lo = buf[7];
                int lun = (buf[8]|buf[9]|buf[10]|buf[11]) ? 0xFFFF : (lun_hi << 8) | lun_lo;
                uint32_t requested = vsc_le32(buf + 12);
                if (target < 0 || target >= VSC_MAX_TARGETS || !s->targets[target].attached) code = VSC_S_BAD_TARGET;
                else if (lun != 0) code = VSC_S_INCORRECT_LUN;
                else {
                    actual = requested & supported;
                    if (ctrl_type == VSC_T_AN_SUBSCRIBE) s->targets[target].subscribed_events = actual;
                    code = VSC_S_OK;
                }
            }
            vsc_wr32le(resp, actual); resp[4] = (uint8_t)code; rlen = 5;
        }
        uint32_t written = (uint32_t)vsc_stream_rw(s->machine, descs, n, true, 0, resp, rlen, true);
        ovq_push_used(s->machine, cq, head, written);
        any = true;
    }
    if (any) { s->irq_status |= VSC_MMIO_INT_VRING; vsc_update_irq(s); }
}
static bool vsc_ua_exempt(uint8_t opcode) {
    return opcode == VSC_CDB_INQUIRY || opcode == VSC_CDB_REPORT_LUNS || opcode == VSC_CDB_REQUEST_SENSE ||
           opcode == VSC_CDB_GET_EVENT_STATUS_NOTIFICATION || opcode == VSC_CDB_GET_CONFIGURATION ||
           opcode == VSC_CDB_MECHANISM_STATUS;
}
static void vsc_inquiry(vsc_target_t *t, const uint8_t *cdb, vsc_result_t *r, ocriscv_machine_t *m,
                        const ocriscv_vdesc_t *descs, size_t n, size_t resp_off, size_t resp_len, uint64_t data_in_cap) {
    bool evpd = (cdb[1] & 1U) != 0;
    uint8_t page = cdb[2];
    uint16_t alloc = vsc_be16(cdb + 3);
    uint8_t data[64];
    if (!evpd) {
        if (page != 0) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_FIELD_IN_CDB, 0, data_in_cap); return; }
        memset(data, 0, 36);
        data[0] = (uint8_t)(vsc_scsi_type(t) & 0x1F);
        data[1] = vsc_is_removable(t) ? 0x80 : 0x00;
        data[2] = 0x05; data[3] = 0x02; data[4] = 31; data[7] = 0x02;
        memset(data + 8, ' ', 8); memcpy(data + 8, "OCRISCV", 7);
        memset(data + 16, ' ', 16); memcpy(data + 16, t->product_id, strlen(t->product_id) > 16 ? 16 : strlen(t->product_id));
        memset(data + 32, ' ', 4); memcpy(data + 32, "0.15", 4);
        vsc_write_data_in(m, descs, n, resp_off, data, 36, alloc, data_in_cap, r);
        return;
    }
    if (page == 0x00) {
        uint8_t d[7] = { (uint8_t)(vsc_scsi_type(t) & 0x1F), 0, 0, 3, 0, 0x80, 0x83 };
        vsc_write_data_in(m, descs, n, resp_off, d, sizeof(d), alloc, data_in_cap, r);
    } else if (page == 0x80) {
        char serial[32];
        int tgt = 0;
        for (int i = 0; i < VSC_MAX_TARGETS; ++i) if (&t[i] == t) tgt = i;
        snprintf(serial, sizeof(serial), "OCRISCV-SCSI-T%02d", tgt);
        size_t sl = strlen(serial);
        data[0] = (uint8_t)(vsc_scsi_type(t) & 0x1F); data[1] = 0x80; data[2] = 0; data[3] = (uint8_t)sl;
        memcpy(data + 4, serial, sl);
        vsc_write_data_in(m, descs, n, resp_off, data, 4 + sl, alloc, data_in_cap, r);
    } else if (page == 0x83) {
        int tgt = 0; for (int i = 0; i < VSC_MAX_TARGETS; ++i) if (&t[i] == t) tgt = i;
        char id[48]; snprintf(id, sizeof(id), "OCRISCV OCRISCV-SCSI-T%02d", tgt);
        size_t il = strlen(id); size_t dl = 4 + il;
        data[0] = (uint8_t)(vsc_scsi_type(t) & 0x1F); data[1] = 0x83; vsc_wr16be(data + 2, (uint16_t)dl);
        data[4] = 0x02; data[5] = 0x01; data[6] = 0; data[7] = (uint8_t)il; memcpy(data + 8, id, il);
        vsc_write_data_in(m, descs, n, resp_off, data, 4 + dl, alloc, data_in_cap, r);
    } else {
        vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_FIELD_IN_CDB, 0, data_in_cap);
    }
    (void)resp_len;
}

static void vsc_handle_cmd(ocriscv_virtio_scsi_t *s, vsc_target_t *t, uint8_t opcode, const uint8_t *cdb,
                           ocriscv_machine_t *m, const ocriscv_vdesc_t *descs, size_t nd, size_t req_off,
                           size_t resp_off, uint64_t data_out_len, uint64_t data_in_cap, vsc_result_t *r) {
    uint8_t data[256];
    switch (opcode) {
    case VSC_CDB_TEST_UNIT_READY:
        if (!t->backend) vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, 0);
        else vsc_record_sense(t, VSC_SENSE_NO_SENSE, VSC_ASC_NONE, 0);
        return;
    case VSC_CDB_REQUEST_SENSE: {
        int sk = VSC_SENSE_NO_SENSE, asc = VSC_ASC_NONE, ascq = 0;
        if (t->ua_asc != 0) { sk = VSC_SENSE_UNIT_ATTENTION; asc = t->ua_asc; ascq = t->ua_ascq; t->ua_asc = 0; t->ua_ascq = 0; }
        else if (t->last_sk != VSC_SENSE_NO_SENSE || t->last_asc != VSC_ASC_NONE) {
            sk = t->last_sk; asc = t->last_asc; ascq = t->last_ascq;
            t->last_sk = VSC_SENSE_NO_SENSE; t->last_asc = VSC_ASC_NONE; t->last_ascq = 0;
        } else if (!t->backend) { sk = VSC_SENSE_NOT_READY; asc = VSC_ASC_MEDIUM_NOT_PRESENT; }
        memset(data, 0, VSC_FIXED_SENSE_LEN);
        data[0] = 0x70; data[2] = (uint8_t)(sk & 0x0F); data[7] = VSC_FIXED_SENSE_LEN - 8;
        data[12] = (uint8_t)asc; data[13] = (uint8_t)ascq;
        vsc_write_data_in(m, descs, nd, resp_off, data, VSC_FIXED_SENSE_LEN, cdb[4], data_in_cap, r);
        return;
    }
    case VSC_CDB_INQUIRY:
        vsc_inquiry(t, cdb, r, m, descs, nd, resp_off, 0, data_in_cap);
        return;
    case VSC_CDB_REPORT_LUNS: {
        uint32_t alloc = vsc_be32(cdb + 6);
        memset(data, 0, 16); vsc_wr32be(data, 8);
        vsc_write_data_in(m, descs, nd, resp_off, data, 16, alloc, data_in_cap, r);
        return;
    }
    case VSC_CDB_READ_CAPACITY_10: {
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, data_in_cap); return; }
        uint64_t blocks = vsc_total_blocks(t);
        uint64_t last = blocks > 0 ? blocks - 1 : 0;
        if (last > 0xFFFFFFFFULL) last = 0xFFFFFFFFULL;
        memset(data, 0, 8); vsc_wr32be(data, (uint32_t)last); vsc_wr32be(data + 4, vsc_sector_size(t));
        vsc_write_data_in(m, descs, nd, resp_off, data, 8, 8, data_in_cap, r);
        return;
    }
    case VSC_CDB_SERVICE_ACTION_IN_16: {
        if ((cdb[1] & 0x1F) != 0x10U) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_FIELD_IN_CDB, 0, data_in_cap); return; }
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, data_in_cap); return; }
        uint64_t blocks = vsc_total_blocks(t);
        uint64_t last = blocks > 0 ? blocks - 1 : 0;
        uint32_t alloc = vsc_be32(cdb + 10);
        memset(data, 0, 32); vsc_wr64be(data, last); vsc_wr32be(data + 8, vsc_sector_size(t));
        vsc_write_data_in(m, descs, nd, resp_off, data, 32, alloc, data_in_cap, r);
        return;
    }
    default: break;
    }
    if (opcode == VSC_CDB_READ_10 || opcode == VSC_CDB_READ_12 || opcode == VSC_CDB_READ_16) {
        uint64_t lba = 0, blocks = 0;
        if (opcode == VSC_CDB_READ_10) { lba = vsc_be32(cdb + 2); blocks = vsc_be16(cdb + 7); }
        else if (opcode == VSC_CDB_READ_12) { lba = vsc_be32(cdb + 2); blocks = vsc_be32(cdb + 6); }
        else { lba = vsc_be64(cdb + 2); blocks = vsc_be32(cdb + 10); }
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, data_in_cap); return; }
        uint32_t ss = vsc_sector_size(t);
        uint64_t total = vsc_total_blocks(t);
        if (blocks == 0) {
            if (total > 0 && lba >= total) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_LBA_OUT_OF_RANGE, 0, data_in_cap); return; }
            r->resid = (int64_t)data_in_cap; return;
        }
        if (lba >= total || blocks > total - lba) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_LBA_OUT_OF_RANGE, 0, data_in_cap); return; }
        if (blocks > VSC_MAX_TRANSFER / ss) { r->virtio_resp = VSC_S_OVERRUN; r->resid = (int64_t)data_in_cap; return; }
        uint64_t bytes = blocks * ss;
        if (bytes > data_in_cap) { r->virtio_resp = VSC_S_OVERRUN; r->resid = (int64_t)data_in_cap; return; }
        uint8_t *chunk = (uint8_t *)malloc(VSC_DMA_CHUNK);
        if (!chunk) { vsc_fail(t, r, VSC_SENSE_MEDIUM_ERROR, VSC_ASC_UNRECOVERED_READ_ERROR, 0, data_in_cap); return; }
        uint64_t backend_size = ocriscv_block_backend_size(t->backend);
        uint64_t cur = lba * ss, transferred = 0;
        bool ok = true;
        while (transferred < bytes) {
            size_t n = (size_t)((bytes - transferred) < VSC_DMA_CHUNK ? (bytes - transferred) : VSC_DMA_CHUNK);
            if (cur < backend_size) {
                size_t avail = (size_t)((backend_size - cur) < n ? (backend_size - cur) : n);
                if (!ocriscv_block_backend_read(t->backend, cur, chunk, avail)) { ok = false; break; }
                if (avail < n) memset(chunk + avail, 0, n - avail);
            } else memset(chunk, 0, n);
            vsc_stream_rw(m, descs, nd, true, resp_off + transferred, chunk, n, true);
            cur += n; transferred += n;
        }
        free(chunk);
        if (!ok) { vsc_fail(t, r, VSC_SENSE_MEDIUM_ERROR, VSC_ASC_UNRECOVERED_READ_ERROR, 0, data_in_cap); return; }
        r->data_in_written = (uint32_t)transferred;
        int64_t res = (int64_t)data_in_cap - (int64_t)transferred;
        r->resid = res > 0 ? res : 0;
        return;
    }
    if (opcode == VSC_CDB_WRITE_10 || opcode == VSC_CDB_WRITE_12 || opcode == VSC_CDB_WRITE_16) {
        uint64_t lba = 0, blocks = 0;
        if (opcode == VSC_CDB_WRITE_10) { lba = vsc_be32(cdb + 2); blocks = vsc_be16(cdb + 7); }
        else if (opcode == VSC_CDB_WRITE_12) { lba = vsc_be32(cdb + 2); blocks = vsc_be32(cdb + 6); }
        else { lba = vsc_be64(cdb + 2); blocks = vsc_be32(cdb + 10); }
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, data_out_len); return; }
        if (vsc_read_only_effective(t)) { vsc_fail(t, r, VSC_SENSE_DATA_PROTECT, VSC_ASC_WRITE_PROTECTED, 0, data_out_len); return; }
        uint32_t ss = vsc_sector_size(t);
        uint64_t total = vsc_total_blocks(t);
        if (blocks == 0) { r->resid = (int64_t)data_out_len; return; }
        if (lba >= total || blocks > total - lba) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_LBA_OUT_OF_RANGE, 0, data_out_len); return; }
        if (blocks > VSC_MAX_TRANSFER / ss) { r->virtio_resp = VSC_S_OVERRUN; r->resid = (int64_t)data_out_len; return; }
        uint64_t bytes = blocks * ss;
        if (bytes > data_out_len) { r->virtio_resp = VSC_S_OVERRUN; r->resid = (int64_t)data_out_len; return; }
        uint8_t *chunk = (uint8_t *)malloc(VSC_DMA_CHUNK);
        if (!chunk) { vsc_fail(t, r, VSC_SENSE_MEDIUM_ERROR, VSC_ASC_WRITE_ERROR, 0, data_out_len); return; }
        uint64_t cur = lba * ss, transferred = 0; bool ok = true;
        while (transferred < bytes) {
            size_t n = (size_t)((bytes - transferred) < VSC_DMA_CHUNK ? (bytes - transferred) : VSC_DMA_CHUNK);
            vsc_stream_rw(m, descs, nd, false, req_off + transferred, chunk, n, false);
            if (!ocriscv_block_backend_write(t->backend, cur, chunk, n)) { ok = false; break; }
            cur += n; transferred += n;
        }
        free(chunk);
        if (!ok) { vsc_fail(t, r, VSC_SENSE_MEDIUM_ERROR, VSC_ASC_WRITE_ERROR, 0, data_out_len); return; }
        int64_t res = (int64_t)data_out_len - (int64_t)transferred;
        r->resid = res > 0 ? res : 0;
        vsc_record_sense(t, VSC_SENSE_NO_SENSE, VSC_ASC_NONE, 0);
        return;
    }
    if (opcode == VSC_CDB_MODE_SENSE_6 || opcode == VSC_CDB_MODE_SENSE_10) {
        int pc = (cdb[2] >> 6) & 3, page = cdb[2] & 0x3F;
        uint32_t alloc = opcode == VSC_CDB_MODE_SENSE_6 ? cdb[4] : vsc_be16(cdb + 7);
        uint8_t pages[256]; size_t plen = vsc_build_mode_pages(t, page, pc, pages, sizeof(pages));
        if (plen == (size_t)-1) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_FIELD_IN_CDB, 0, data_in_cap); return; }
        if (opcode == VSC_CDB_MODE_SENSE_6) {
            size_t total = 4 + plen;
            memset(data, 0, 4); data[0] = (uint8_t)(total - 1 > 255 ? 255 : total - 1);
            if (vsc_read_only_effective(t)) data[2] = 0x80;
            memcpy(data + 4, pages, plen);
            vsc_write_data_in(m, descs, nd, resp_off, data, total, alloc, data_in_cap, r);
        } else {
            size_t total = 8 + plen;
            memset(data, 0, 8); vsc_wr16be(data, (uint16_t)(total - 2));
            if (vsc_read_only_effective(t)) data[3] = 0x80;
            memcpy(data + 8, pages, plen);
            vsc_write_data_in(m, descs, nd, resp_off, data, total, alloc, data_in_cap, r);
        }
        return;
    }
    if (opcode == VSC_CDB_MODE_SELECT_6 || opcode == VSC_CDB_MODE_SELECT_10) {
        int param_len = opcode == VSC_CDB_MODE_SELECT_6 ? cdb[4] : vsc_be16(cdb + 7);
        int hdr = opcode == VSC_CDB_MODE_SELECT_6 ? 4 : 8;
        if (param_len == 0) { r->resid = (int64_t)data_out_len; vsc_record_sense(t, VSC_SENSE_NO_SENSE, VSC_ASC_NONE, 0); return; }
        if ((uint64_t)param_len > data_out_len) { r->virtio_resp = VSC_S_OVERRUN; r->resid = (int64_t)data_out_len; return; }
        if (param_len < hdr || param_len > 4096) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_FIELD_IN_PARAM_LIST, 0, data_out_len); return; }
        uint8_t *buf = (uint8_t *)malloc((size_t)param_len);
        if (!buf) { vsc_fail(t, r, VSC_SENSE_MEDIUM_ERROR, VSC_ASC_WRITE_ERROR, 0, data_out_len); return; }
        vsc_stream_rw(m, descs, nd, false, req_off, buf, (size_t)param_len, false);
        int bdlen = opcode == VSC_CDB_MODE_SELECT_6 ? buf[3] : vsc_be16(buf + 6);
        int off = hdr + bdlen; bool ok = off <= param_len;
        while (ok && off < param_len) {
            if (off + 2 > param_len) { ok = false; break; }
            int pc2 = buf[off] & 0x3F, plen2 = buf[off + 1];
            if (off + 2 + plen2 > param_len) { ok = false; break; }
            if (pc2 == 0x05) {
                if (!t->optical_burner || plen2 < 8 || plen2 > 50) { ok = false; break; }
                if ((buf[off + 2] & 0x0F) > 2) { ok = false; break; }
                size_t cp = (size_t)(2 + plen2); if (cp > sizeof(t->write_params)) cp = sizeof(t->write_params);
                memcpy(t->write_params, buf + off, cp); t->write_params[0] = 0x05; t->write_params[1] = 0x32;
            } else if (pc2 != 0x01 && pc2 != 0x08 && pc2 != 0x1C && pc2 != 0x2A) { ok = false; break; }
            off += 2 + plen2;
        }
        free(buf);
        if (!ok) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_FIELD_IN_PARAM_LIST, 0, data_out_len); return; }
        r->resid = data_out_len > (uint64_t)param_len ? (int64_t)(data_out_len - (uint64_t)param_len) : 0;
        vsc_record_sense(t, VSC_SENSE_NO_SENSE, VSC_ASC_NONE, 0);
        return;
    }
    if (opcode == VSC_CDB_PREVENT_ALLOW_MEDIUM_REMOVAL) {
        t->prevent_removal = (cdb[4] & 1U) != 0;
        vsc_record_sense(t, VSC_SENSE_NO_SENSE, VSC_ASC_NONE, 0);
        return;
    }
    if (opcode == VSC_CDB_START_STOP_UNIT) {
        bool start = (cdb[4] & 1U) != 0, loej = (cdb[4] & 2U) != 0;
        if (loej && !start && vsc_is_removable(t)) {
            int tgt = (int)(t - s->targets);
            if (s->ge_count < 16) {
                s->guest_ejects[s->ge_tail] = tgt;
                s->ge_tail = (s->ge_tail + 1U) % 16; s->ge_count++;
            }
            if (s->eject_fn) s->eject_fn(s->eject_user, tgt);
        }
        vsc_record_sense(t, VSC_SENSE_NO_SENSE, VSC_ASC_NONE, 0);
        return;
    }
    if (opcode == VSC_CDB_SYNCHRONIZE_CACHE_10 || opcode == VSC_CDB_SYNCHRONIZE_CACHE_16) {
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, 0); return; }
        if (!vsc_read_only_effective(t) && !ocriscv_block_backend_flush(t->backend)) {
            vsc_fail(t, r, VSC_SENSE_MEDIUM_ERROR, VSC_ASC_WRITE_ERROR, 0, 0); return;
        }
        vsc_record_sense(t, VSC_SENSE_NO_SENSE, VSC_ASC_NONE, 0);
        return;
    }
    if (opcode == VSC_CDB_READ_FORMAT_CAPACITIES) {
        uint16_t alloc = vsc_be16(cdb + 7);
        memset(data, 0, 12);
        if (t->backend) {
            uint64_t blocks = t->kind == OCRISCV_SCSI_TARGET_OPTICAL && !vsc_read_only_effective(t)
                                ? vsc_total_blocks(t) : vsc_total_blocks(t);
            uint32_t cur = (uint32_t)(blocks > 0xFFFFFFFFULL ? 0xFFFFFFFFULL : blocks);
            data[3] = 8; vsc_wr32be(data + 4, cur); data[8] = 0x02; data[10] = 0x08;
        } else {
            data[3] = 8; vsc_wr32be(data + 4, 0); data[8] = 0x03; data[10] = 0x08;
        }
        vsc_write_data_in(m, descs, nd, resp_off, data, 12, alloc, data_in_cap, r);
        return;
    }
    if (opcode == VSC_CDB_READ_TOC) {
        if (t->kind != OCRISCV_SCSI_TARGET_OPTICAL) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0, data_in_cap); return; }
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, data_in_cap); return; }
        bool msf = (cdb[1] & 2U) != 0;
        int format = cdb[2] & 0x0F;
        if (format == 0) format = (cdb[9] >> 6) & 3;
        uint16_t alloc = vsc_be16(cdb + 7);
        uint64_t lead = vsc_total_blocks(t);
        if (format == 0) {
            memset(data, 0, 20); vsc_wr16be(data, 18); data[2] = 1; data[3] = 1;
            data[5] = 0x14; data[6] = 0x01; vsc_write_toc_addr(data + 8, 0, msf);
            data[13] = 0x14; data[14] = 0xAA; vsc_write_toc_addr(data + 16, lead, msf);
            vsc_write_data_in(m, descs, nd, resp_off, data, 20, alloc, data_in_cap, r);
        } else if (format == 1) {
            memset(data, 0, 12); vsc_wr16be(data, 10); data[2] = 1; data[3] = 1;
            data[5] = 0x14; data[6] = 0x01; vsc_write_toc_addr(data + 8, 0, msf);
            vsc_write_data_in(m, descs, nd, resp_off, data, 12, alloc, data_in_cap, r);
        } else if (format == 2) {
            memset(data, 0, 48); vsc_wr16be(data, 46); data[2] = 1; data[3] = 1;
            uint8_t msf_buf[3];
            data[4] = 1; data[5] = 0x14; data[7] = 0xA0; data[12] = 1;
            data[15] = 1; data[16] = 0x14; data[18] = 0xA1; data[23] = 1;
            data[26] = 1; data[27] = 0x14; data[29] = 0xA2; vsc_lba_to_msf(lead, msf_buf); data[34]=msf_buf[0]; data[35]=msf_buf[1]; data[36]=msf_buf[2];
            data[37] = 1; data[38] = 0x14; data[40] = 0x01; vsc_lba_to_msf(0, msf_buf); data[45]=msf_buf[0]; data[46]=msf_buf[1]; data[47]=msf_buf[2];
            vsc_write_data_in(m, descs, nd, resp_off, data, 48, alloc, data_in_cap, r);
        } else if (format == 4 && t->optical_burner) {
            memset(data, 0, 28); vsc_wr16be(data, 26); data[4] = 0x41; data[5] = 0x40;
            data[8] = 97; data[9] = 26; data[10] = 0;
            uint8_t msf_buf[3]; vsc_lba_to_msf(lead, msf_buf); data[12]=msf_buf[0]; data[13]=msf_buf[1]; data[14]=msf_buf[2];
            vsc_write_data_in(m, descs, nd, resp_off, data, 28, alloc, data_in_cap, r);
        } else vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_FIELD_IN_CDB, 0, data_in_cap);
        return;
    }
    if (opcode == VSC_CDB_GET_CONFIGURATION) {
        if (t->kind != OCRISCV_SCSI_TARGET_OPTICAL) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0, data_in_cap); return; }
        int rt = cdb[1] & 3; uint16_t start = vsc_be16(cdb + 2), alloc = vsc_be16(cdb + 7);
        uint8_t profile = vsc_optical_profile(t);
        uint8_t body[256]; size_t blen = 0;
        #define ADD_FEAT(ptr, len) do { if (blen + (len) <= sizeof(body)) { memcpy(body + blen, (ptr), (len)); blen += (len); } } while (0)
        uint8_t f0[4 + 9 * 4]; memset(f0, 0, sizeof(f0)); vsc_wr16be(f0, 0x0000); f0[2] = 3; f0[3] = t->optical_burner ? 36 : 12;
        static const uint16_t bp[9] = {0x0043,0x0041,0x0040,0x0014,0x0011,0x0010,0x000A,0x0009,0x0008};
        static const uint16_t rop[3] = {0x0040,0x0010,0x0008};
        const uint16_t *profiles = t->optical_burner ? bp : rop; int np = t->optical_burner ? 9 : 3;
        for (int i = 0; i < np; ++i) { vsc_wr16be(f0 + 4 + i * 4, profiles[i]); f0[6 + i * 4] = profiles[i] == profile ? 1 : 0; }
        ADD_FEAT(f0, 4 + np * 4);
        uint8_t f1[12]; memset(f1, 0, sizeof(f1)); vsc_wr16be(f1, 0x0001); f1[2] = 0x0B; f1[3] = 8; f1[7] = 1; f1[8] = 1; ADD_FEAT(f1, 12);
        uint8_t f2[8]; memset(f2, 0, sizeof(f2)); vsc_wr16be(f2, 0x0002); f2[2] = 0x07; f2[3] = 4; f2[4] = 2; ADD_FEAT(f2, 8);
        uint8_t f3[8]; memset(f3, 0, sizeof(f3)); vsc_wr16be(f3, 0x0003); f3[2] = 0x03; f3[3] = 4; f3[4] = 0x29; ADD_FEAT(f3, 8);
        uint8_t f10[12]; memset(f10, 0, sizeof(f10)); vsc_wr16be(f10, 0x0010); f10[2] = t->backend ? 1 : 0; f10[3] = 8; vsc_wr32be(f10+4, 2048); vsc_wr16be(f10+8, 1); ADD_FEAT(f10, 12);
        bool is_cd = profile == 0x0008 || profile == 0x0009 || profile == 0x000A;
        uint8_t f1e[8]; memset(f1e, 0, sizeof(f1e)); vsc_wr16be(f1e, 0x001E); f1e[2] = is_cd ? 1 : 0; f1e[3] = 4; ADD_FEAT(f1e, 8);
        uint8_t f1f[8]; memset(f1f, 0, sizeof(f1f)); vsc_wr16be(f1f, 0x001F); f1f[2] = (profile == 0x0010 || profile == 0x0011 || profile == 0x0014) ? 1 : 0; f1f[3] = 4; ADD_FEAT(f1f, 8);
        if (t->optical_burner) {
            bool ro = vsc_read_only_effective(t);
            uint8_t f20[16]; memset(f20, 0, sizeof(f20)); vsc_wr16be(f20, 0x0020); f20[2] = 4; f20[3] = 12; vsc_wr32be(f20+4, (uint32_t)(vsc_total_blocks(t) > 0 ? vsc_total_blocks(t)-1 : 0)); vsc_wr32be(f20+8, 2048); vsc_wr16be(f20+12, 32); ADD_FEAT(f20, 16);
            uint8_t f21[12]; memset(f21, 0, sizeof(f21)); vsc_wr16be(f21, 0x0021); f21[2] = ro ? 4 : 5; f21[3] = 8; vsc_wr16be(f21+4, 0x0100); f21[6]=1; f21[7]=1; f21[8]=16; ADD_FEAT(f21, 12);
            uint8_t f23[4]; memset(f23, 0, sizeof(f23)); vsc_wr16be(f23, 0x0023); f23[2] = (profile == 0x000A || profile == 0x0014 || profile == 0x0043) ? 1 : 0; ADD_FEAT(f23, 4);
            uint8_t f2d[8]; memset(f2d, 0, sizeof(f2d)); vsc_wr16be(f2d, 0x002D); f2d[2] = ro ? 4 : 5; f2d[3]=4; f2d[4]=0x46; vsc_wr16be(f2d+6,0x0100); ADD_FEAT(f2d, 8);
            uint8_t f2e[8]; memset(f2e, 0, sizeof(f2e)); vsc_wr16be(f2e, 0x002E); f2e[2] = ro ? 4 : 5; f2e[3]=4; f2e[4]=0x64; f2e[6]=0x10; ADD_FEAT(f2e, 8);
            uint8_t f2f[8]; memset(f2f, 0, sizeof(f2f)); vsc_wr16be(f2f, 0x002F); f2f[2] = ro ? 4 : 5; f2f[3]=4; f2f[4]=0x46; ADD_FEAT(f2f, 8);
        }
        uint8_t f40[32]; memset(f40, 0, sizeof(f40)); vsc_wr16be(f40, 0x0040); f40[2] = profile >= 0x0040 ? 1 : 0; f40[3] = 28; vsc_wr16be(f40+8,1); vsc_wr16be(f40+16,1); vsc_wr16be(f40+24,1); ADD_FEAT(f40, 32);
        if (t->optical_burner) { uint8_t f41[24]; memset(f41, 0, sizeof(f41)); vsc_wr16be(f41, 0x0041); f41[2] = (profile == 0x0041 || profile == 0x0043) ? 1 : 0; f41[3] = 20; vsc_wr16be(f41+8,1); vsc_wr16be(f41+16,1); ADD_FEAT(f41, 24); }
        #undef ADD_FEAT
        (void)rt; (void)start;
        size_t total = 8 + blen; memset(data, 0, 8);
        vsc_wr32be(data, (uint32_t)(total - 4)); vsc_wr16be(data + 6, profile);
        if (total > sizeof(data)) total = sizeof(data);
        if (blen > 248) blen = 248;
        memcpy(data + 8, body, blen); total = 8 + blen;
        vsc_write_data_in(m, descs, nd, resp_off, data, total, alloc, data_in_cap, r);
        return;
    }
    if (opcode == VSC_CDB_GET_EVENT_STATUS_NOTIFICATION) {
        if (t->kind != OCRISCV_SCSI_TARGET_OPTICAL) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0, data_in_cap); return; }
        if ((cdb[1] & 1U) == 0) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_FIELD_IN_CDB, 0, data_in_cap); return; }
        uint8_t cls = cdb[4]; uint16_t alloc = vsc_be16(cdb + 7);
        if (cls & 0x10U) {
            memset(data, 0, 8); vsc_wr16be(data, 4); data[2] = 0x04; data[3] = 0x10;
            data[4] = (uint8_t)(t->gesn_event & 0x0F); data[5] = t->backend ? 0x02 : 0x00;
            if (alloc >= 8 && data_in_cap >= 8 && t->gesn_event != VSC_GESN_NO_CHANGE) t->gesn_event = VSC_GESN_NO_CHANGE;
            vsc_write_data_in(m, descs, nd, resp_off, data, 8, alloc, data_in_cap, r);
        } else {
            memset(data, 0, 4); data[2] = 0x80; data[3] = 0x10;
            vsc_write_data_in(m, descs, nd, resp_off, data, 4, alloc, data_in_cap, r);
        }
        return;
    }
    if (opcode == VSC_CDB_MECHANISM_STATUS) {
        if (t->kind != OCRISCV_SCSI_TARGET_OPTICAL) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0, data_in_cap); return; }
        memset(data, 0, 8);
        vsc_write_data_in(m, descs, nd, resp_off, data, 8, vsc_be16(cdb + 8), data_in_cap, r);
        return;
    }
    if (opcode == VSC_CDB_READ_DISC_INFORMATION) {
        if (t->kind != OCRISCV_SCSI_TARGET_OPTICAL) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0, data_in_cap); return; }
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, data_in_cap); return; }
        memset(data, 0, 34); vsc_wr16be(data, 32); data[2] = 0x0E; data[3] = 1; data[4] = 1; data[5] = 1; data[6] = 1; data[7] = 0x20;
        for (int i = 16; i < 24; ++i) data[i] = 0xFF;
        vsc_write_data_in(m, descs, nd, resp_off, data, 34, vsc_be16(cdb + 7), data_in_cap, r);
        return;
    }
    if (opcode == VSC_CDB_READ_TRACK_INFORMATION) {
        if (t->kind != OCRISCV_SCSI_TARGET_OPTICAL) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0, data_in_cap); return; }
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, data_in_cap); return; }
        uint64_t blocks = vsc_total_blocks(t), lra = blocks > 0 ? blocks - 1 : 0;
        memset(data, 0, 36); vsc_wr16be(data, 34); data[2] = 1; data[3] = 1; data[5] = 0x04; data[6] = 0x01; data[7] = 0x03;
        vsc_wr32be(data + 12, (uint32_t)(blocks > 0xFFFFFFFFULL ? 0xFFFFFFFFULL : blocks));
        vsc_wr32be(data + 20, 16); vsc_wr32be(data + 24, (uint32_t)(blocks > 0xFFFFFFFFULL ? 0xFFFFFFFFULL : blocks));
        vsc_wr32be(data + 28, (uint32_t)(lra > 0xFFFFFFFFULL ? 0xFFFFFFFFULL : lra));
        vsc_write_data_in(m, descs, nd, resp_off, data, 36, vsc_be16(cdb + 7), data_in_cap, r);
        return;
    }
    if (opcode == VSC_CDB_READ_BUFFER_CAPACITY) {
        if (t->kind != OCRISCV_SCSI_TARGET_OPTICAL) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0, data_in_cap); return; }
        bool block_mode = (cdb[1] & 1U) != 0;
        uint32_t total_units = block_mode ? (2U * 1024U * 1024U / 2048U) : (2U * 1024U * 1024U);
        memset(data, 0, 8); vsc_wr32be(data, total_units); vsc_wr32be(data + 4, total_units / 2);
        vsc_write_data_in(m, descs, nd, resp_off, data, 8, vsc_be16(cdb + 7), data_in_cap, r);
        return;
    }
    if (opcode == VSC_CDB_FORMAT_UNIT || opcode == VSC_CDB_BLANK || opcode == VSC_CDB_CLOSE_TRACK_SESSION ||
        opcode == VSC_CDB_RESERVE_TRACK || opcode == VSC_CDB_SEND_CUE_SHEET || opcode == VSC_CDB_SET_STREAMING ||
        opcode == VSC_CDB_SET_CD_SPEED || opcode == VSC_CDB_GET_PERFORMANCE || opcode == VSC_CDB_READ_DISC_STRUCTURE) {
        if (t->kind != OCRISCV_SCSI_TARGET_OPTICAL) { vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0, data_in_cap); return; }
        if (!t->backend) { vsc_fail(t, r, VSC_SENSE_NOT_READY, VSC_ASC_MEDIUM_NOT_PRESENT, 0, data_in_cap); return; }
        if ((opcode == VSC_CDB_FORMAT_UNIT || opcode == VSC_CDB_BLANK || opcode == VSC_CDB_SEND_CUE_SHEET) && !t->optical_burner) {
            vsc_fail(t, r, VSC_SENSE_DATA_PROTECT, VSC_ASC_WRITE_PROTECTED, 0, data_out_len); return;
        }
        vsc_record_sense(t, VSC_SENSE_NO_SENSE, VSC_ASC_NONE, 0);
        return;
    }
    vsc_fail(t, r, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_INVALID_COMMAND_OPCODE, 0,
             data_in_cap > data_out_len ? (int64_t)data_in_cap : (int64_t)data_out_len);
}
static int vsc_handle_request(ocriscv_virtio_scsi_t *s, const ocriscv_vdesc_t *descs, size_t n) {
    size_t req_hdr_len = VSC_CMD_REQ_PREFIX_LEN + s->cdb_size;
    size_t resp_hdr_len = VSC_CMD_RESP_PREFIX_LEN + s->sense_size;
    size_t out_total = vsc_stream_total(descs, n, false);
    size_t in_total = vsc_stream_total(descs, n, true);
    if (in_total < resp_hdr_len) return 0;
    uint64_t data_out_len = out_total > req_hdr_len ? out_total - req_hdr_len : 0U;
    uint64_t data_in_cap = in_total - resp_hdr_len;
    vsc_result_t res; memset(&res, 0, sizeof(res));
    res.resid = (int64_t)(data_in_cap > (uint64_t)INT_MAX ? INT_MAX : data_in_cap);
    if (out_total < req_hdr_len) {
        res.virtio_resp = VSC_S_FAILURE;
    } else {
        uint8_t hdr[VSC_CMD_REQ_PREFIX_LEN + 32];
        if (s->cdb_size > 32) { /* cdb max 256; clamp read */ }
        vsc_stream_rw(s->machine, descs, n, false, 0, hdr, req_hdr_len > sizeof(hdr) ? sizeof(hdr) : req_hdr_len, false);
        int target = hdr[0] == 1 ? (int)hdr[1] : -1;
        int lun_hi = hdr[2] & 0x3F, lun_lo = hdr[3];
        int lun = (hdr[4] | hdr[5] | hdr[6] | hdr[7]) ? 0xFFFF : (lun_hi << 8) | lun_lo;
        uint8_t cdb[256]; memset(cdb, 0, sizeof(cdb));
        size_t cdb_read = s->cdb_size < sizeof(cdb) ? s->cdb_size : sizeof(cdb);
        if (req_hdr_len > 32) {
            vsc_stream_rw(s->machine, descs, n, false, VSC_CMD_REQ_PREFIX_LEN, cdb, cdb_read, false);
        } else memcpy(cdb, hdr + VSC_CMD_REQ_PREFIX_LEN, cdb_read);
        if (target < 0 || target >= VSC_MAX_TARGETS || !s->targets[target].attached) {
            res.virtio_resp = VSC_S_BAD_TARGET;
            res.resid = (int64_t)(data_in_cap > data_out_len ? data_in_cap : data_out_len);
            if (res.resid > INT_MAX) res.resid = INT_MAX;
        } else {
            vsc_target_t *t = &s->targets[target];
            uint8_t opcode = cdb[0];
            if (lun != 0) {
                if (opcode == VSC_CDB_INQUIRY) {
                    uint16_t alloc = vsc_be16(cdb + 3);
                    uint8_t data[36]; memset(data, 0, sizeof(data));
                    data[0] = 0x7F; data[2] = 5; data[3] = 2; data[4] = 31;
                    memset(data + 8, ' ', 8); memcpy(data + 8, "OCRISCV", 7);
                    memset(data + 16, ' ', 16); memcpy(data + 16, "No LUN", 6);
                    memset(data + 32, ' ', 4); memcpy(data + 32, "0.15", 4);
                    vsc_write_data_in(s->machine, descs, n, resp_hdr_len, data, 36, alloc, data_in_cap, &res);
                } else if (opcode == VSC_CDB_REQUEST_SENSE) {
                    uint8_t data[VSC_FIXED_SENSE_LEN]; memset(data, 0, sizeof(data));
                    data[0] = 0x70; data[2] = VSC_SENSE_ILLEGAL_REQUEST; data[7] = VSC_FIXED_SENSE_LEN - 8;
                    data[12] = VSC_ASC_LUN_NOT_SUPPORTED;
                    vsc_write_data_in(s->machine, descs, n, resp_hdr_len, data, VSC_FIXED_SENSE_LEN, cdb[4], data_in_cap, &res);
                } else {
                    vsc_set_check(&res, VSC_SENSE_ILLEGAL_REQUEST, VSC_ASC_LUN_NOT_SUPPORTED, 0, (int64_t)(data_in_cap > data_out_len ? data_in_cap : data_out_len));
                }
            } else if (t->ua_asc != 0 && !vsc_ua_exempt(opcode)) {
                int asc = t->ua_asc, ascq = t->ua_ascq;
                t->ua_asc = 0; t->ua_ascq = 0;
                vsc_record_sense(t, VSC_SENSE_UNIT_ATTENTION, asc, ascq);
                vsc_set_check(&res, VSC_SENSE_UNIT_ATTENTION, asc, ascq, (int64_t)(data_in_cap > data_out_len ? data_in_cap : data_out_len));
            } else {
                vsc_handle_cmd(s, t, opcode, cdb, s->machine, descs, n, req_hdr_len, resp_hdr_len, data_out_len, data_in_cap, &res);
            }
        }
    }
    uint8_t rh[VSC_CMD_RESP_PREFIX_LEN + 96];
    size_t rh_len = resp_hdr_len < sizeof(rh) ? resp_hdr_len : sizeof(rh);
    memset(rh, 0, rh_len);
    uint32_t copy_sense = res.sense_len < s->sense_size ? res.sense_len : s->sense_size;
    vsc_wr32le(rh, copy_sense);
    vsc_wr32le(rh + 4, (uint32_t)res.resid);
    rh[10] = (uint8_t)res.scsi_status;
    rh[11] = (uint8_t)res.virtio_resp;
    if (copy_sense > 0 && VSC_CMD_RESP_PREFIX_LEN + copy_sense <= rh_len)
        memcpy(rh + VSC_CMD_RESP_PREFIX_LEN, res.sense, copy_sense);
    vsc_stream_rw(s->machine, descs, n, true, 0, rh, rh_len, true);
    return (int)(rh_len + res.data_in_written);
}
static void vsc_process_requests(ocriscv_virtio_scsi_t *s) {
    ocriscv_vqueue_t *rq = &s->queues[VSC_QUEUE_REQUEST];
    if (!rq->ready || rq->num == 0U) return;
    bool any = false;
    uint32_t maxit = rq->num ? rq->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(s->machine, rq, &head)) break;
        ocriscv_vdesc_t descs[VSC_MAX_DESCS];
        size_t n = ovq_fetch_chain(s->machine, rq, head, descs, VSC_MAX_DESCS);
        int written = vsc_handle_request(s, descs, n);
        ovq_push_used(s->machine, rq, head, (uint32_t)(written > 0 ? written : 0));
        any = true;
    }
    if (any) { s->irq_status |= VSC_MMIO_INT_VRING; vsc_update_irq(s); }
}
static void vsc_reset_internal(ocriscv_virtio_scsi_t *s) {
    s->status = 0; s->dev_feat_sel = 0; s->drv_feat = 0; s->drv_feat_sel = 0; s->queue_sel = 0;
    s->irq_status = 0; s->cfg_gen = 0; s->sense_size = 96; s->cdb_size = 32;
    s->raw_sense_size = 96; s->raw_cdb_size = 32; s->events_missed = false;
    memset(s->queues, 0, sizeof(s->queues));
    s->ev_head = s->ev_tail = s->ev_count = 0;
    s->ge_head = s->ge_tail = s->ge_count = 0;
    vsc_update_irq(s);
}
static uint8_t vsc_config_byte(const ocriscv_virtio_scsi_t *s, int off) {
    uint32_t words[9] = { 1U, 126U, 256U, 64U, 16U, s->sense_size, s->cdb_size, 0U, 23U };
    if (off < 0 || off >= 36) return 0;
    if (off >= 28 && off < 30) return 0;
    if (off >= 30 && off < 32) return (uint8_t)((23U >> ((off - 30) * 8)) & 0xFF);
    if (off >= 32) return 0;
    uint32_t w = words[off >> 2];
    return (uint8_t)((w >> ((off & 3) * 8)) & 0xFF);
}
static uint64_t vsc_read_op(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_virtio_scsi_t *s = (ocriscv_virtio_scsi_t *)ctx;
    if (off >= 0x100ULL) {
        uint64_t v = 0;
        for (uint32_t i = 0; i < width; ++i) v |= (uint64_t)vsc_config_byte(s, (int)(off - 0x100ULL + i)) << (i * 8U);
        return v;
    }
    if (width == 4U && (off & 3ULL) == 0ULL) {
        if (off == 0x000) return VSC_MAGIC;
        if (off == 0x004) return 2U;
        if (off == 0x008) return VSC_DEVICE_ID;
        if (off == 0x00C) return VSC_VENDOR;
        if (off == 0x010) { uint64_t f = VSC_F_VERSION_1 | VSC_F_HOTPLUG | VSC_F_CHANGE; return s->dev_feat_sel == 0 ? (uint32_t)f : (s->dev_feat_sel == 1 ? (uint32_t)(f >> 32) : 0U); }
        if (off == 0x034) return s->queue_sel < VSC_NUM_QUEUES ? VSC_QUEUE_NUM_MAX : 0U;
        if (off == 0x044) { ocriscv_vqueue_t *q = s->queue_sel < VSC_NUM_QUEUES ? &s->queues[s->queue_sel] : NULL; return q && q->ready ? 1U : 0U; }
        if (off == 0x060) return s->irq_status;
        if (off == 0x070) return s->status;
        if (off == 0x080 || off == 0x084 || off == 0x090 || off == 0x094 || off == 0x0A0 || off == 0x0A4) {
            ocriscv_vqueue_t *q = s->queue_sel < VSC_NUM_QUEUES ? &s->queues[s->queue_sel] : NULL;
            if (!q) return 0U;
            uint64_t v = (off < 0x090) ? q->desc_addr : (off < 0x0A0 ? q->avail_addr : q->used_addr);
            return (uint32_t)((off & 4ULL) ? (v >> 32) : v);
        }
        if (off == 0x0FC) return s->cfg_gen;
        return 0U;
    }
    uint64_t res = 0;
    for (uint32_t i = 0; i < width; ++i) {
        uint64_t a = off + i;
        uint32_t w = (uint32_t)vsc_read_op(ctx, a & ~3ULL, 4U);
        res |= (uint64_t)((w >> ((a & 3ULL) * 8ULL)) & 0xFFU) << (i * 8U);
    }
    return res;
}
static void vsc_write_cfg_byte(ocriscv_virtio_scsi_t *s, uint64_t off, uint8_t val) {
    if (off >= 0x114ULL && off < 0x118ULL) {
        int sh = (int)((off - 0x114ULL) * 8ULL);
        s->raw_sense_size = (s->raw_sense_size & ~(0xFFU << sh)) | ((uint32_t)val << sh);
        if (s->raw_sense_size >= VSC_FIXED_SENSE_LEN && s->raw_sense_size <= 256U) s->sense_size = s->raw_sense_size;
    } else if (off >= 0x118ULL && off < 0x11CULL) {
        int sh = (int)((off - 0x118ULL) * 8ULL);
        s->raw_cdb_size = (s->raw_cdb_size & ~(0xFFU << sh)) | ((uint32_t)val << sh);
        if (s->raw_cdb_size >= 16U && s->raw_cdb_size <= 256U) s->cdb_size = s->raw_cdb_size;
    }
}
static void vsc_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_virtio_scsi_t *s = (ocriscv_virtio_scsi_t *)ctx;
    if (off >= 0x100ULL) {
        if (off + width > 0x1000ULL) return;
        for (uint32_t i = 0; i < width; ++i) vsc_write_cfg_byte(s, off + i, (uint8_t)(value >> (i * 8U)));
        return;
    }
    if (width == 8U) { vsc_write_op(ctx, off, 4U, value & 0xFFFFFFFFULL); vsc_write_op(ctx, off + 4, 4U, value >> 32); return; }
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    ocriscv_vqueue_t *q = s->queue_sel < VSC_NUM_QUEUES ? &s->queues[s->queue_sel] : NULL;
    switch (off) {
    case 0x014: s->dev_feat_sel = v; break;
    case 0x020: if (s->drv_feat_sel == 0) s->drv_feat = (s->drv_feat & 0xFFFFFFFF00000000ULL) | v; else if (s->drv_feat_sel == 1) s->drv_feat = (s->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x024: s->drv_feat_sel = v; break;
    case 0x030: s->queue_sel = v; break;
    case 0x038: if (q) q->num = (v & 0xFFFFU) < VSC_QUEUE_NUM_MAX ? (v & 0xFFFFU) : VSC_QUEUE_NUM_MAX; break;
    case 0x044: if (q) { q->ready = (v & 1U) != 0U; if (!q->ready) { q->last_avail_idx = 0; q->last_used_idx = 0; } } break;
    case 0x050: if (v == VSC_QUEUE_CONTROL) vsc_process_control(s); else if (v == VSC_QUEUE_EVENT) vsc_flush_events(s); else if (v == VSC_QUEUE_REQUEST) vsc_process_requests(s); break;
    case 0x064: s->irq_status &= ~v; vsc_update_irq(s); break;
    case 0x070: if (v == 0U) vsc_reset_internal(s); else { s->status = v & 0xFFU; if (s->status & VSC_S_DRIVER_OK) vsc_flush_events(s); } break;
    case 0x080: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x084: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x090: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x094: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x0A0: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x0A4: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    default: break;
    }
}
static void vsc_reset_op(void *ctx) { vsc_reset_internal((ocriscv_virtio_scsi_t *)ctx); }
static void vsc_tick_op(void *ctx, uint64_t now_ns) { (void)now_ns; vsc_flush_events((ocriscv_virtio_scsi_t *)ctx); }
static const ocriscv_device_ops_t k_vsc_ops = { .read = vsc_read_op, .write = vsc_write_op, .reset = vsc_reset_op, .tick = vsc_tick_op };
ocriscv_virtio_scsi_t *ocriscv_virtio_scsi_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                   int irq, uint64_t base_addr) {
    ocriscv_virtio_scsi_t *s = (ocriscv_virtio_scsi_t *)calloc(1, sizeof(*s));
    if (!s) return NULL;
    s->machine = machine; s->plic = plic; s->irq = irq;
    s->sense_size = s->raw_sense_size = 96; s->cdb_size = s->raw_cdb_size = 32;
    s->dev.ops = &k_vsc_ops; s->dev.ctx = s; s->dev.base = base_addr;
    s->dev.size = 0x1000ULL; s->dev.name = "virtio-scsi";
    return s;
}
void ocriscv_virtio_scsi_destroy(ocriscv_virtio_scsi_t *s) { if (s) free(s); }
ocriscv_device_t *ocriscv_virtio_scsi_device(ocriscv_virtio_scsi_t *s) { return s ? &s->dev : NULL; }
void ocriscv_virtio_scsi_set_eject_callback(ocriscv_virtio_scsi_t *s, ocriscv_scsi_eject_fn fn, void *user) {
    if (s) { s->eject_fn = fn; s->eject_user = user; }
}
bool ocriscv_virtio_scsi_attach_target(ocriscv_virtio_scsi_t *s, int target, ocriscv_scsi_target_kind_t kind,
                                        ocriscv_block_backend_t *backend, const char *product_id, const char *label,
                                        bool optical_burner, bool emit_rescan) {
    if (!s || target < 0 || target >= VSC_MAX_TARGETS) return false;
    vsc_target_t *t = &s->targets[target];
    memset(t, 0, sizeof(*t));
    t->attached = true; t->kind = kind; t->backend = backend;
    t->optical_burner = optical_burner && kind == OCRISCV_SCSI_TARGET_OPTICAL;
    vsc_set_product(t, product_id);
    if (label) { strncpy(t->label, label, sizeof(t->label) - 1); }
    vsc_init_write_params(t->write_params, false);
    if (emit_rescan) vsc_emit_event(s, VSC_T_TRANSPORT_RESET, target, 0, 1U);
    return true;
}
ocriscv_block_backend_t *ocriscv_virtio_scsi_detach_target(ocriscv_virtio_scsi_t *s, int target, bool emit_removed) {
    if (!s || target < 0 || target >= VSC_MAX_TARGETS) return NULL;
    ocriscv_block_backend_t *prev = s->targets[target].backend;
    s->targets[target].attached = false;
    s->targets[target].backend = NULL;
    if (emit_removed) vsc_emit_event(s, VSC_T_TRANSPORT_RESET, target, 0, 2U);
    return prev;
}
ocriscv_block_backend_t *ocriscv_virtio_scsi_replace_media(ocriscv_virtio_scsi_t *s, int target,
                                                            ocriscv_block_backend_t *new_backend,
                                                            const char *label, bool flush_event) {
    if (!s || target < 0 || target >= VSC_MAX_TARGETS || !s->targets[target].attached) return NULL;
    vsc_target_t *t = &s->targets[target];
    ocriscv_block_backend_t *prev = t->backend;
    bool had = prev != NULL, has = new_backend != NULL;
    t->backend = new_backend;
    if (label) { strncpy(t->label, label, sizeof(t->label) - 1); t->label[sizeof(t->label)-1] = 0; }
    else if (!has) t->label[0] = 0;
    t->ua_asc = VSC_ASC_MEDIUM_MAY_HAVE_CHANGED; t->ua_ascq = 0;
    t->gesn_event = !had && has ? VSC_GESN_NEW_MEDIA : (had && !has ? VSC_GESN_REMOVAL : VSC_GESN_CHANGED);
    uint32_t reason = (VSC_ASC_PARAMETERS_CHANGED & 0xFFU) | ((VSC_ASCQ_CAPACITY_DATA_CHANGED & 0xFFU) << 8);
    if (t->kind == OCRISCV_SCSI_TARGET_OPTICAL && (t->subscribed_events & VSC_EVT_ASYNC_MEDIA_CHANGE)) {
        vsc_enqueue_event(s, VSC_T_ASYNC_NOTIFY, target, 0, VSC_EVT_ASYNC_MEDIA_CHANGE);
    }
    vsc_enqueue_event(s, VSC_T_PARAM_CHANGE, target, 0, reason);
    if (flush_event) vsc_flush_events(s);
    return prev;
}
ocriscv_block_backend_t *ocriscv_virtio_scsi_eject_media(ocriscv_virtio_scsi_t *s, int target) {
    return ocriscv_virtio_scsi_replace_media(s, target, NULL, NULL, true);
}
ocriscv_block_backend_t *ocriscv_virtio_scsi_get_backend(ocriscv_virtio_scsi_t *s, int target) {
    return (s && target >= 0 && target < VSC_MAX_TARGETS && s->targets[target].attached) ? s->targets[target].backend : NULL;
}
int ocriscv_virtio_scsi_target_count(const ocriscv_virtio_scsi_t *s) {
    if (!s) return 0;
    int c = 0; for (int i = 0; i < VSC_MAX_TARGETS; ++i) if (s->targets[i].attached) c++;
    return c;
}
int ocriscv_virtio_scsi_find_free_target(const ocriscv_virtio_scsi_t *s, int start_target, int end_target) {
    if (!s) return -1;
    if (start_target < 0) start_target = 0;
    if (end_target >= VSC_MAX_TARGETS) end_target = VSC_MAX_TARGETS - 1;
    for (int i = start_target; i <= end_target; ++i) if (!s->targets[i].attached) return i;
    return -1;
}
bool ocriscv_virtio_scsi_target_has_media(const ocriscv_virtio_scsi_t *s, int target) {
    return s && target >= 0 && target < VSC_MAX_TARGETS && s->targets[target].attached && s->targets[target].backend != NULL;
}
bool ocriscv_virtio_scsi_target_read_only(const ocriscv_virtio_scsi_t *s, int target) {
    return s && target >= 0 && target < VSC_MAX_TARGETS && s->targets[target].attached && vsc_read_only_effective(&s->targets[target]);
}
const char *ocriscv_virtio_scsi_target_product_id(const ocriscv_virtio_scsi_t *s, int target) {
    return (s && target >= 0 && target < VSC_MAX_TARGETS && s->targets[target].attached) ? s->targets[target].product_id : NULL;
}
static void vsc_emit_event(ocriscv_virtio_scsi_t *s, uint32_t type, int target, int lun, uint32_t reason) {
    vsc_enqueue_event(s, type, target, lun, reason);
    vsc_flush_events(s);
}
void ocriscv_virtio_scsi_enqueue_event(ocriscv_virtio_scsi_t *s, uint32_t event_type, int target, int lun, uint32_t reason) {
    if (s) vsc_enqueue_event(s, event_type, target, lun, reason);
}
void ocriscv_virtio_scsi_push_event(ocriscv_virtio_scsi_t *s, uint32_t event_type, int target, int lun, uint32_t reason) {
    if (s) vsc_emit_event(s, event_type, target, lun, reason);
}
void ocriscv_virtio_scsi_poll_events(ocriscv_virtio_scsi_t *s) { if (s) vsc_flush_events(s); }
void ocriscv_virtio_scsi_poll(ocriscv_virtio_scsi_t *s) { if (s) vsc_flush_events(s); }
int ocriscv_virtio_scsi_pending_event_count(const ocriscv_virtio_scsi_t *s) { return s ? (int)s->ev_count : 0; }
bool ocriscv_virtio_scsi_pop_guest_eject(ocriscv_virtio_scsi_t *s, int *out_target) {
    if (!s || s->ge_count == 0U || !out_target) return false;
    *out_target = s->guest_ejects[s->ge_head];
    s->ge_head = (s->ge_head + 1U) % 16; s->ge_count--;
    return true;
}
bool ocriscv_virtio_scsi_driver_ready(const ocriscv_virtio_scsi_t *s) {
    return s && (s->status & VSC_S_DRIVER_OK) && s->queues[VSC_QUEUE_REQUEST].ready && s->queues[VSC_QUEUE_REQUEST].num > 0;
}
uint32_t ocriscv_virtio_scsi_interrupt_status(const ocriscv_virtio_scsi_t *s) { return s ? s->irq_status : 0; }
uint32_t ocriscv_virtio_scsi_status(const ocriscv_virtio_scsi_t *s) { return s ? s->status : 0; }

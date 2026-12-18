/* Pure-C VirtIO-MMIO v2 Sound device core (virtio-snd, device ID 25). */
#include "ocriscv_virtio_common.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define VSND_MAGIC 0x74726976U
#define VSND_DEVICE_ID 0x19U
#define VSND_VENDOR 0x554D4551U
#define VSND_NUM_QUEUES 4U
#define VSND_QUEUE_CONTROL 0U
#define VSND_QUEUE_EVENT 1U
#define VSND_QUEUE_TX 2U
#define VSND_QUEUE_RX 3U
#define VSND_QUEUE_NUM_MAX 256U
#define VSND_NUM_STREAMS 2U
#define VSND_NUM_CONTROLS 4U
#define VSND_F_VERSION_1 (1ULL << 32)
#define VSND_F_CTLS (1ULL << 0)
#define VSND_STREAM_PLAYBACK 0
#define VSND_STREAM_CAPTURE 1
#define VSND_R_JACK_INFO 0x0001U
#define VSND_R_PCM_INFO 0x0100U
#define VSND_R_PCM_SET_PARAMS 0x0101U
#define VSND_R_PCM_PREPARE 0x0102U
#define VSND_R_PCM_RELEASE 0x0103U
#define VSND_R_PCM_START 0x0104U
#define VSND_R_PCM_STOP 0x0105U
#define VSND_R_CHMAP_INFO 0x0200U
#define VSND_R_CTL_INFO 0x0300U
#define VSND_R_CTL_ENUM_ITEMS 0x0301U
#define VSND_R_CTL_READ 0x0302U
#define VSND_R_CTL_WRITE 0x0303U
#define VSND_S_OK 0x8000U
#define VSND_S_BAD_MSG 0x8001U
#define VSND_S_NOT_SUPP 0x8002U
#define VSND_S_IO_ERR 0x8003U
#define VSND_PCM_FMT_S16 5U
#define VSND_PCM_RATE_44100 6U
#define VSND_PCM_RATE_48000 7U
#define VSND_CTL_ROLE_VOLUME 1U
#define VSND_CTL_ROLE_MUTE 2U
#define VSND_CTL_ROLE_GAIN 3U
#define VSND_CTL_TYPE_BOOLEAN 0U
#define VSND_CTL_TYPE_INTEGER 1U
#define VSND_CTL_ACCESS_RW 3U
#define VSND_STATE_IDLE 0
#define VSND_STATE_PARAMS_SET 1
#define VSND_STATE_PREPARED 2
#define VSND_STATE_RUNNING 3
#define VSND_MAX_XFER_BYTES (256U * 1024U)
#define VSND_MAX_PENDING_XFERS 64U
#define VSND_MAX_DESC 256U
#define VSND_MAX_PACE_LAG_NS 100000000ULL
#define VSND_CTL_VOL_MAX 100

typedef struct vsnd_pcm_state {
    int state;
    int channels;
    int sample_rate;
    uint32_t buffer_bytes;
    uint32_t period_bytes;
    uint64_t next_due_ns;
} vsnd_pcm_state_t;
typedef struct vsnd_pending {
    uint32_t head_idx;
    uint32_t pcm_len;
    uint8_t *tx_pcm;
} vsnd_pending_t;
struct ocriscv_virtio_sound {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    uint64_t base_addr;
    ocriscv_vqueue_t queues[VSND_NUM_QUEUES];
    vsnd_pcm_state_t streams[VSND_NUM_STREAMS];
    vsnd_pending_t pending_tx[VSND_MAX_PENDING_XFERS];
    uint32_t pending_tx_head, pending_tx_tail, pending_tx_count;
    vsnd_pending_t pending_rx[VSND_MAX_PENDING_XFERS];
    uint32_t pending_rx_head, pending_rx_tail, pending_rx_count;
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status, cfg_gen;
    uint64_t drv_feat;
    bool closed;
    ocriscv_audio_host_t *host;
    int playback_vol_left, playback_vol_right;
    bool playback_switch;
    int capture_vol;
    bool capture_switch;
    uint64_t control_requests, tx_transfers_completed, rx_transfers_completed;
};
static uint32_t vsnd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void vsnd_wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void vsnd_wr64(uint8_t *p, uint64_t v) {
    vsnd_wr32(p, (uint32_t)v); vsnd_wr32(p + 4, (uint32_t)(v >> 32));
}
static void vsnd_update_irq(ocriscv_virtio_sound_t *s) {
    if (s->plic) ocriscv_plic_set_irq_level(s->plic, s->irq, s->irq_status != 0);
}
static void vsnd_sync_host(ocriscv_virtio_sound_t *s) {
    if (s->host && s->host->set_stream_active) {
        bool pb = s->streams[0].state == VSND_STATE_RUNNING;
        bool cap = s->streams[1].state == VSND_STATE_RUNNING;
        s->host->set_stream_active(s->host->user, pb, cap);
    }
}
static void vsnd_clear_pending(ocriscv_virtio_sound_t *s) {
    for (uint32_t i = 0; i < s->pending_tx_count; ++i) {
        vsnd_pending_t *p = &s->pending_tx[(s->pending_tx_head + i) % VSND_MAX_PENDING_XFERS];
        free(p->tx_pcm);
    }
    s->pending_tx_head = s->pending_tx_tail = s->pending_tx_count = 0U;
    s->pending_rx_head = s->pending_rx_tail = s->pending_rx_count = 0U;
}
static int16_t vsnd_clamp_i16(long v) {
    if (v > 32767L) return 32767;
    if (v < -32768L) return -32768;
    return (int16_t)v;
}
static void vsnd_scale_s16(uint8_t *pcm, size_t byte_len, double gain) {
    size_t limit = byte_len & ~(size_t)1U;
    for (size_t p = 0; p < limit; p += 2) {
        int16_t v = (int16_t)((uint16_t)pcm[p] | ((uint16_t)pcm[p + 1] << 8));
        int16_t out = vsnd_clamp_i16(lround((double)v * gain));
        pcm[p] = (uint8_t)out;
        pcm[p + 1] = (uint8_t)((uint16_t)out >> 8);
    }
}
static void vsnd_apply_playback_mixer(const ocriscv_virtio_sound_t *s, uint8_t *pcm, size_t byte_len, int channels) {
    if (!s->playback_switch || (s->playback_vol_left == 0 && s->playback_vol_right == 0)) {
        memset(pcm, 0, byte_len);
        return;
    }
    if (s->playback_vol_left == VSND_CTL_VOL_MAX && s->playback_vol_right == VSND_CTL_VOL_MAX) return;
    if (channels == 2) {
        double gl = (double)s->playback_vol_left / (double)VSND_CTL_VOL_MAX;
        double gr = (double)s->playback_vol_right / (double)VSND_CTL_VOL_MAX;
        size_t limit = byte_len & ~(size_t)3U;
        for (size_t p = 0; p < limit; p += 4) {
            int16_t l = (int16_t)((uint16_t)pcm[p] | ((uint16_t)pcm[p + 1] << 8));
            int16_t r = (int16_t)((uint16_t)pcm[p + 2] | ((uint16_t)pcm[p + 3] << 8));
            int16_t sl = vsnd_clamp_i16(lround((double)l * gl));
            int16_t sr = vsnd_clamp_i16(lround((double)r * gr));
            pcm[p] = (uint8_t)sl; pcm[p + 1] = (uint8_t)((uint16_t)sl >> 8);
            pcm[p + 2] = (uint8_t)sr; pcm[p + 3] = (uint8_t)((uint16_t)sr >> 8);
        }
    } else {
        double gain = ((double)(s->playback_vol_left + s->playback_vol_right) * 0.5) / (double)VSND_CTL_VOL_MAX;
        vsnd_scale_s16(pcm, byte_len, gain);
    }
}
static void vsnd_apply_capture_mixer(const ocriscv_virtio_sound_t *s, uint8_t *pcm, size_t byte_len) {
    if (byte_len == 0U) return;
    if (!s->capture_switch || s->capture_vol == 0) { memset(pcm, 0, byte_len); return; }
    if (s->capture_vol == VSND_CTL_VOL_MAX) return;
    vsnd_scale_s16(pcm, byte_len, (double)s->capture_vol / (double)VSND_CTL_VOL_MAX);
}
static uint64_t vsnd_duration_ns(uint32_t pcm_bytes, int sample_rate, int channels) {
    int bytes_per_frame = channels * 2;
    if (bytes_per_frame < 2) bytes_per_frame = 2;
    uint64_t frames = pcm_bytes / (uint32_t)bytes_per_frame;
    if (frames == 0U) frames = 1U;
    uint64_t rate = sample_rate < 8000 ? 8000U : (uint64_t)sample_rate;
    return (frames * 1000000000ULL + rate / 2ULL) / rate;
}
static int vsnd_read_chain(ocriscv_machine_t *m, const ocriscv_vdesc_t *d, size_t n,
                           bool writable, uint8_t *out, size_t cap) {
    size_t total = 0;
    for (size_t i = 0; i < n; ++i) {
        bool is_w = (d[i].flags & 2U) != 0U;
        if (is_w == writable) total += d[i].len;
    }
    if (total > cap) total = cap;
    size_t pos = 0;
    for (size_t i = 0; i < n && pos < total; ++i) {
        bool is_w = (d[i].flags & 2U) != 0U;
        if (is_w != writable) continue;
        size_t take = d[i].len < total - pos ? d[i].len : total - pos;
        if (take > 0U && !ocriscv_ram_read(m, d[i].addr, out + pos, take)) break;
        pos += take;
    }
    return (int)pos;
}
static uint32_t vsnd_write_writable(ocriscv_machine_t *m, const ocriscv_vdesc_t *d, size_t n,
                                    const uint8_t *src, size_t len) {
    size_t pos = 0;
    for (size_t i = 0; i < n && pos < len; ++i) {
        if ((d[i].flags & 2U) == 0U || d[i].len == 0U) continue;
        size_t take = d[i].len < len - pos ? d[i].len : len - pos;
        ocriscv_ram_write(m, d[i].addr, src + pos, take);
        pos += take;
    }
    return (uint32_t)pos;
}
static uint32_t vsnd_status_response(uint8_t *out, uint32_t status) {
    vsnd_wr32(out, status);
    vsnd_wr32(out + 4, 0);
    return 8U;
}
static void vsnd_complete_tx(ocriscv_virtio_sound_t *s, vsnd_pending_t *xfer) {
    ocriscv_vdesc_t descs[VSND_MAX_DESC];
    ocriscv_vqueue_t *q = &s->queues[VSND_QUEUE_TX];
    size_t n = ovq_fetch_chain(s->machine, q, xfer->head_idx, descs, VSND_MAX_DESC);
    uint8_t st[8];
    vsnd_status_response(st, VSND_S_OK);
    uint32_t written = vsnd_write_writable(s->machine, descs, n, st, sizeof(st));
    ovq_push_used(s->machine, q, xfer->head_idx, written);
}
static void vsnd_complete_rx_zero(ocriscv_virtio_sound_t *s, vsnd_pending_t *xfer) {
    ocriscv_vdesc_t descs[VSND_MAX_DESC];
    ocriscv_vqueue_t *q = &s->queues[VSND_QUEUE_RX];
    size_t n = ovq_fetch_chain(s->machine, q, xfer->head_idx, descs, VSND_MAX_DESC);
    uint8_t st[8];
    vsnd_status_response(st, VSND_S_OK);
    /* Write status after zero PCM region by filling writable chain with status at pcm_len */
    uint32_t pcm_len = xfer->pcm_len;
    size_t pos = 0;
    bool status_written = false;
    uint32_t total = pcm_len + 8U;
    for (size_t i = 0; i < n && pos < total; ++i) {
        if ((descs[i].flags & 2U) == 0U || descs[i].len == 0U) continue;
        size_t take = descs[i].len < total - pos ? descs[i].len : total - pos;
        uint8_t *tmp = (uint8_t *)calloc(1, take);
        if (!tmp) break;
        size_t st_off = 0;
        if (pos < pcm_len && pos + take > pcm_len) st_off = pcm_len - pos;
        else if (pos >= pcm_len) st_off = 0;
        if (pos >= pcm_len || (pos < pcm_len && pos + take > pcm_len)) {
            size_t copy = take - st_off;
            if (copy > 8U) copy = 8U;
            memcpy(tmp + st_off, st, copy);
            status_written = true;
        }
        ocriscv_ram_write(s->machine, descs[i].addr, tmp, take);
        free(tmp);
        pos += take;
    }
    (void)status_written;
    ovq_push_used(s->machine, q, xfer->head_idx, (uint32_t)(pos > total ? total : pos));
}
static void vsnd_flush_stream(ocriscv_virtio_sound_t *s, int stream_id) {
    bool any = false;
    if (stream_id == VSND_STREAM_PLAYBACK) {
        while (s->pending_tx_count > 0U) {
            vsnd_pending_t *x = &s->pending_tx[s->pending_tx_head];
            s->pending_tx_head = (s->pending_tx_head + 1U) % VSND_MAX_PENDING_XFERS;
            s->pending_tx_count--;
            vsnd_complete_tx(s, x);
            free(x->tx_pcm); x->tx_pcm = NULL;
            any = true;
        }
    } else if (stream_id == VSND_STREAM_CAPTURE) {
        while (s->pending_rx_count > 0U) {
            vsnd_pending_t *x = &s->pending_rx[s->pending_rx_head];
            s->pending_rx_head = (s->pending_rx_head + 1U) % VSND_MAX_PENDING_XFERS;
            s->pending_rx_count--;
            vsnd_complete_rx_zero(s, x);
            any = true;
        }
    }
    if (any) { s->irq_status |= 1U; vsnd_update_irq(s); }
}
static void vsnd_process_control(ocriscv_virtio_sound_t *s) {
    ocriscv_vqueue_t *q = &s->queues[VSND_QUEUE_CONTROL];
    if (!q->ready || q->num == 0U) return;
    bool any = false;
    uint32_t maxit = q->num ? q->num : 1U;
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(s->machine, q, &head)) break;
        ocriscv_vdesc_t descs[VSND_MAX_DESC];
        size_t n = ovq_fetch_chain(s->machine, q, head, descs, VSND_MAX_DESC);
        uint8_t req[4096];
        int req_len = vsnd_read_chain(s->machine, descs, n, false, req, sizeof(req));
        uint8_t resp[4 + 4 * 256];
        uint32_t resp_len = 4U;
        uint32_t code = req_len >= 4 ? vsnd_le32(req) : 0xFFFFFFFFU;
        uint32_t status = VSND_S_OK;
        if (req_len < 4) {
            status = VSND_S_BAD_MSG;
        } else if (code == VSND_R_PCM_INFO) {
            if (req_len < 16) status = VSND_S_BAD_MSG;
            else {
                uint32_t start = vsnd_le32(req + 4), count = vsnd_le32(req + 8), esz = vsnd_le32(req + 12);
                if (start > VSND_NUM_STREAMS || count > VSND_NUM_STREAMS - start || esz < 32U || esz > 256U) status = VSND_S_BAD_MSG;
                else {
                    resp_len = 4U + count * esz;
                    memset(resp, 0, resp_len);
                    vsnd_wr32(resp, VSND_S_OK);
                    for (uint32_t i = 0; i < count; ++i) {
                        uint32_t sid = start + i;
                        uint8_t *e = resp + 4U + (size_t)i * esz;
                        vsnd_wr64(e + 8, 1ULL << VSND_PCM_FMT_S16);
                        vsnd_wr64(e + 16, (1ULL << VSND_PCM_RATE_44100) | (1ULL << VSND_PCM_RATE_48000));
                        e[24] = (uint8_t)(sid == 0 ? 0 : 1);
                        e[25] = (uint8_t)(sid == 0 ? 2 : 1);
                        e[26] = 2;
                    }
                    status = VSND_S_OK;
                }
            }
        } else if (code == VSND_R_PCM_SET_PARAMS) {
            if (req_len < 24) status = VSND_S_BAD_MSG;
            else {
                uint32_t sid = vsnd_le32(req + 4), buf_bytes = vsnd_le32(req + 8), per_bytes = vsnd_le32(req + 12);
                uint8_t ch = req[20], fmt = req[21], rate_idx = req[22];
                if (sid >= VSND_NUM_STREAMS) status = VSND_S_BAD_MSG;
                else if (fmt != VSND_PCM_FMT_S16 || (ch != 1U && ch != 2U)) status = VSND_S_NOT_SUPP;
                else if (rate_idx != VSND_PCM_RATE_44100 && rate_idx != VSND_PCM_RATE_48000) status = VSND_S_NOT_SUPP;
                else {
                    vsnd_pcm_state_t *st = &s->streams[sid];
                    st->channels = ch;
                    st->sample_rate = rate_idx == VSND_PCM_RATE_48000 ? 48000 : 44100;
                    st->buffer_bytes = buf_bytes;
                    st->period_bytes = per_bytes;
                    st->state = VSND_STATE_PARAMS_SET;
                }
            }
        } else if (code == VSND_R_PCM_PREPARE || code == VSND_R_PCM_START || code == VSND_R_PCM_STOP || code == VSND_R_PCM_RELEASE) {
            if (req_len < 8) status = VSND_S_BAD_MSG;
            else {
                uint32_t sid = vsnd_le32(req + 4);
                if (sid >= VSND_NUM_STREAMS) status = VSND_S_BAD_MSG;
                else {
                    vsnd_pcm_state_t *st = &s->streams[sid];
                    if (code == VSND_R_PCM_START) st->state = VSND_STATE_RUNNING;
                    else if (code == VSND_R_PCM_RELEASE) { st->state = VSND_STATE_IDLE; st->next_due_ns = 0; }
                    else if (code == VSND_R_PCM_STOP) { st->state = VSND_STATE_PREPARED; st->next_due_ns = 0; }
                    else { st->state = VSND_STATE_PREPARED; st->next_due_ns = 0; }
                    vsnd_sync_host(s);
                    if (code != VSND_R_PCM_START) vsnd_flush_stream(s, (int)sid);
                }
            }
        } else if (code == VSND_R_CTL_INFO) {
            if (req_len < 16) status = VSND_S_BAD_MSG;
            else {
                uint32_t start = vsnd_le32(req + 4), count = vsnd_le32(req + 8), esz = vsnd_le32(req + 12);
                if (start > VSND_NUM_CONTROLS || count > VSND_NUM_CONTROLS - start || esz < 92U || esz > 256U) status = VSND_S_BAD_MSG;
                else {
                    resp_len = 4U + count * esz;
                    memset(resp, 0, resp_len);
                    vsnd_wr32(resp, VSND_S_OK);
                    uint32_t value_off = esz >= 96U ? 72U : 68U;
                    for (uint32_t i = 0; i < count; ++i) {
                        uint32_t cid = start + i;
                        uint8_t *e = resp + 4U + (size_t)i * esz;
                        const char *name = "";
                        if (cid == 0) { vsnd_wr32(e + 4, VSND_CTL_ROLE_VOLUME); vsnd_wr32(e + 8, VSND_CTL_TYPE_INTEGER); vsnd_wr32(e + 12, VSND_CTL_ACCESS_RW); vsnd_wr32(e + 16, 2); name = "Master Playback Volume"; vsnd_wr32(e + value_off, 0); vsnd_wr32(e + value_off + 4, 100); vsnd_wr32(e + value_off + 8, 1); }
                        else if (cid == 1) { vsnd_wr32(e + 4, VSND_CTL_ROLE_MUTE); vsnd_wr32(e + 8, VSND_CTL_TYPE_BOOLEAN); vsnd_wr32(e + 12, VSND_CTL_ACCESS_RW); vsnd_wr32(e + 16, 1); name = "Master Playback Switch"; }
                        else if (cid == 2) { vsnd_wr32(e + 4, VSND_CTL_ROLE_GAIN); vsnd_wr32(e + 8, VSND_CTL_TYPE_INTEGER); vsnd_wr32(e + 12, VSND_CTL_ACCESS_RW); vsnd_wr32(e + 16, 1); name = "Capture Volume"; vsnd_wr32(e + value_off, 0); vsnd_wr32(e + value_off + 4, 100); vsnd_wr32(e + value_off + 8, 1); }
                        else { vsnd_wr32(e + 4, VSND_CTL_ROLE_MUTE); vsnd_wr32(e + 8, VSND_CTL_TYPE_BOOLEAN); vsnd_wr32(e + 12, VSND_CTL_ACCESS_RW); vsnd_wr32(e + 16, 1); name = "Capture Switch"; }
                        size_t nl = strlen(name);
                        if (nl > 43U) nl = 43U;
                        memcpy(e + 24, name, nl);
                    }
                    status = VSND_S_OK;
                }
            }
        } else if (code == VSND_R_CTL_READ) {
            if (req_len < 8) status = VSND_S_BAD_MSG;
            else {
                uint32_t cid = vsnd_le32(req + 4);
                if (cid >= VSND_NUM_CONTROLS) status = VSND_S_BAD_MSG;
                else {
                    resp_len = 4U + 512U;
                    memset(resp, 0, resp_len);
                    vsnd_wr32(resp, VSND_S_OK);
                    if (cid == 0) { vsnd_wr32(resp + 4, (uint32_t)s->playback_vol_left); vsnd_wr32(resp + 8, (uint32_t)s->playback_vol_right); }
                    else if (cid == 1) vsnd_wr32(resp + 4, s->playback_switch ? 1U : 0U);
                    else if (cid == 2) vsnd_wr32(resp + 4, (uint32_t)s->capture_vol);
                    else vsnd_wr32(resp + 4, s->capture_switch ? 1U : 0U);
                }
            }
        } else if (code == VSND_R_CTL_WRITE) {
            if (req_len < 12) status = VSND_S_BAD_MSG;
            else {
                uint32_t cid = vsnd_le32(req + 4);
                if (cid >= VSND_NUM_CONTROLS) status = VSND_S_BAD_MSG;
                else if (cid == 0) {
                    if (req_len < 16) status = VSND_S_BAD_MSG;
                    else {
                        int vl = (int)vsnd_le32(req + 8), vr = (int)vsnd_le32(req + 12);
                        if (vl < 0 || vl > 100 || vr < 0 || vr > 100) status = VSND_S_BAD_MSG;
                        else { s->playback_vol_left = vl; s->playback_vol_right = vr; }
                    }
                } else if (cid == 1) s->playback_switch = vsnd_le32(req + 8) != 0U;
                else if (cid == 2) {
                    int v = (int)vsnd_le32(req + 8);
                    if (v < 0 || v > 100) status = VSND_S_BAD_MSG; else s->capture_vol = v;
                } else s->capture_switch = vsnd_le32(req + 8) != 0U;
            }
        } else if (code == VSND_R_JACK_INFO || code == VSND_R_CHMAP_INFO) {
            status = VSND_S_BAD_MSG;
        } else {
            status = VSND_S_NOT_SUPP;
        }
        if (resp_len == 4U) { vsnd_wr32(resp, status); resp_len = 4U; }
        else if (status != VSND_S_OK) { resp_len = 4U; vsnd_wr32(resp, status); }
        uint32_t written = vsnd_write_writable(s->machine, descs, n, resp, resp_len);
        ovq_push_used(s->machine, q, head, written);
        s->control_requests++;
        any = true;
    }
    if (any) { s->irq_status |= 1U; vsnd_update_irq(s); }
}
static void vsnd_ingest_tx(ocriscv_virtio_sound_t *s) {
    ocriscv_vqueue_t *q = &s->queues[VSND_QUEUE_TX];
    if (!q->ready || q->num == 0U) return;
    uint32_t maxit = q->num ? q->num : 1U;
    for (uint32_t it = 0; it < maxit && s->pending_tx_count < VSND_MAX_PENDING_XFERS; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(s->machine, q, &head)) break;
        ocriscv_vdesc_t descs[VSND_MAX_DESC];
        size_t n = ovq_fetch_chain(s->machine, q, head, descs, VSND_MAX_DESC);
        uint8_t *raw = (uint8_t *)malloc(VSND_MAX_XFER_BYTES + 4U);
        if (!raw) break;
        int raw_len = vsnd_read_chain(s->machine, descs, n, false, raw, VSND_MAX_XFER_BYTES + 4U);
        if (raw_len < 4 || vsnd_le32(raw) != VSND_STREAM_PLAYBACK) {
            uint8_t st[8];
            vsnd_status_response(st, VSND_S_BAD_MSG);
            uint32_t w = vsnd_write_writable(s->machine, descs, n, st, sizeof(st));
            ovq_push_used(s->machine, q, head, w);
            s->irq_status |= 1U; vsnd_update_irq(s);
            free(raw);
            continue;
        }
        uint32_t pcm_len = (uint32_t)(raw_len - 4);
        uint8_t *pcm = (uint8_t *)malloc(pcm_len ? pcm_len : 1U);
        if (!pcm) { free(raw); break; }
        if (pcm_len) memcpy(pcm, raw + 4, pcm_len);
        free(raw);
        vsnd_pending_t *p = &s->pending_tx[s->pending_tx_tail];
        p->head_idx = head; p->pcm_len = pcm_len; p->tx_pcm = pcm;
        s->pending_tx_tail = (s->pending_tx_tail + 1U) % VSND_MAX_PENDING_XFERS;
        s->pending_tx_count++;
    }
}
static void vsnd_ingest_rx(ocriscv_virtio_sound_t *s) {
    ocriscv_vqueue_t *q = &s->queues[VSND_QUEUE_RX];
    if (!q->ready || q->num == 0U) return;
    uint32_t maxit = q->num ? q->num : 1U;
    for (uint32_t it = 0; it < maxit && s->pending_rx_count < VSND_MAX_PENDING_XFERS; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(s->machine, q, &head)) break;
        ocriscv_vdesc_t descs[VSND_MAX_DESC];
        size_t n = ovq_fetch_chain(s->machine, q, head, descs, VSND_MAX_DESC);
        uint8_t hdr[16];
        int hdr_len = vsnd_read_chain(s->machine, descs, n, false, hdr, sizeof(hdr));
        size_t total_write = 0;
        for (size_t i = 0; i < n; ++i) if ((descs[i].flags & 2U) != 0U) total_write += descs[i].len;
        if (hdr_len < 4 || vsnd_le32(hdr) != VSND_STREAM_CAPTURE || total_write < 8U) {
            uint8_t st[8];
            vsnd_status_response(st, VSND_S_BAD_MSG);
            uint32_t w = vsnd_write_writable(s->machine, descs, n, st, sizeof(st));
            ovq_push_used(s->machine, q, head, w);
            s->irq_status |= 1U; vsnd_update_irq(s);
            continue;
        }
        size_t pcm_len = total_write - 8U;
        if (pcm_len > VSND_MAX_XFER_BYTES) pcm_len = VSND_MAX_XFER_BYTES;
        vsnd_pending_t *p = &s->pending_rx[s->pending_rx_tail];
        p->head_idx = head; p->pcm_len = (uint32_t)pcm_len; p->tx_pcm = NULL;
        s->pending_rx_tail = (s->pending_rx_tail + 1U) % VSND_MAX_PENDING_XFERS;
        s->pending_rx_count++;
    }
}
static bool vsnd_drain_tx(ocriscv_virtio_sound_t *s, uint64_t now_ns) {
    vsnd_pcm_state_t *st = &s->streams[VSND_STREAM_PLAYBACK];
    if (st->state != VSND_STATE_RUNNING) return false;
    if (s->pending_tx_count == 0U) {
        if (st->next_due_ns != 0ULL && now_ns > st->next_due_ns && now_ns - st->next_due_ns > VSND_MAX_PACE_LAG_NS) st->next_due_ns = 0ULL;
        return false;
    }
    if (st->next_due_ns == 0ULL || (now_ns > st->next_due_ns && now_ns - st->next_due_ns > VSND_MAX_PACE_LAG_NS)) st->next_due_ns = now_ns;
    if (now_ns < st->next_due_ns) return false;
    vsnd_pending_t *x = &s->pending_tx[s->pending_tx_head];
    s->pending_tx_head = (s->pending_tx_head + 1U) % VSND_MAX_PENDING_XFERS;
    s->pending_tx_count--;
    if (s->host && (!s->host->is_closed || !s->host->is_closed(s->host->user)) && s->host->write_playback_le && x->pcm_len > 0U) {
        uint8_t *mixed = (uint8_t *)malloc(x->pcm_len);
        if (mixed) {
            memcpy(mixed, x->tx_pcm, x->pcm_len);
            vsnd_apply_playback_mixer(s, mixed, x->pcm_len, st->channels);
            s->host->write_playback_le(s->host->user, mixed, x->pcm_len, (uint32_t)st->sample_rate, (uint32_t)st->channels);
            free(mixed);
        }
    }
    vsnd_complete_tx(s, x);
    free(x->tx_pcm); x->tx_pcm = NULL;
    s->tx_transfers_completed++;
    uint64_t period = vsnd_duration_ns(x->pcm_len, st->sample_rate, st->channels);
    if (now_ns > st->next_due_ns && now_ns - st->next_due_ns > period) st->next_due_ns = now_ns + period;
    else st->next_due_ns += period;
    return true;
}
static bool vsnd_drain_rx(ocriscv_virtio_sound_t *s, uint64_t now_ns) {
    vsnd_pcm_state_t *st = &s->streams[VSND_STREAM_CAPTURE];
    if (st->state != VSND_STATE_RUNNING) return false;
    if (s->pending_rx_count == 0U) {
        if (st->next_due_ns != 0ULL && now_ns > st->next_due_ns && now_ns - st->next_due_ns > VSND_MAX_PACE_LAG_NS) st->next_due_ns = 0ULL;
        return false;
    }
    if (st->next_due_ns == 0ULL || (now_ns > st->next_due_ns && now_ns - st->next_due_ns > VSND_MAX_PACE_LAG_NS)) st->next_due_ns = now_ns;
    if (now_ns < st->next_due_ns) return false;
    vsnd_pending_t *x = &s->pending_rx[s->pending_rx_head];
    s->pending_rx_head = (s->pending_rx_head + 1U) % VSND_MAX_PENDING_XFERS;
    s->pending_rx_count--;
    uint8_t *out = (uint8_t *)calloc(1U, (size_t)x->pcm_len + 8U);
    if (out) {
        if (s->host && (!s->host->is_closed || !s->host->is_closed(s->host->user)) && s->host->read_capture_le && x->pcm_len > 0U) {
            s->host->read_capture_le(s->host->user, out, x->pcm_len, (uint32_t)st->sample_rate, (uint32_t)st->channels);
            vsnd_apply_capture_mixer(s, out, x->pcm_len);
        }
        vsnd_wr32(out + x->pcm_len, VSND_S_OK);
        vsnd_wr32(out + x->pcm_len + 4, 0);
        ocriscv_vdesc_t descs[VSND_MAX_DESC];
        ocriscv_vqueue_t *q = &s->queues[VSND_QUEUE_RX];
        size_t n = ovq_fetch_chain(s->machine, q, x->head_idx, descs, VSND_MAX_DESC);
        uint32_t written = vsnd_write_writable(s->machine, descs, n, out, (size_t)x->pcm_len + 8U);
        ovq_push_used(s->machine, q, x->head_idx, written);
        free(out);
    }
    s->rx_transfers_completed++;
    uint64_t period = vsnd_duration_ns(x->pcm_len, st->sample_rate, st->channels);
    if (now_ns > st->next_due_ns && now_ns - st->next_due_ns > period) st->next_due_ns = now_ns + period;
    else st->next_due_ns += period;
    return true;
}
static void vsnd_reset_internal(ocriscv_virtio_sound_t *s) {
    s->status = 0; s->dev_feat_sel = 0; s->drv_feat = 0; s->drv_feat_sel = 0; s->queue_sel = 0;
    s->irq_status = 0; s->cfg_gen = 0;
    s->playback_vol_left = s->playback_vol_right = VSND_CTL_VOL_MAX;
    s->playback_switch = true; s->capture_vol = VSND_CTL_VOL_MAX; s->capture_switch = true;
    memset(s->queues, 0, sizeof(s->queues));
    for (int i = 0; i < 2; ++i) {
        s->streams[i].state = VSND_STATE_IDLE;
        s->streams[i].channels = i == 0 ? 2 : 1;
        s->streams[i].sample_rate = 48000;
        s->streams[i].buffer_bytes = 0; s->streams[i].period_bytes = 0; s->streams[i].next_due_ns = 0;
    }
    vsnd_clear_pending(s);
    vsnd_sync_host(s);
    vsnd_update_irq(s);
}
static uint8_t vsnd_config_byte(int rel) {
    static const uint32_t cfg[4] = { 0U, 2U, 0U, 4U };
    if (rel < 0 || rel >= 16) return 0U;
    uint32_t w = cfg[rel >> 2];
    return (uint8_t)((w >> ((rel & 3) * 8)) & 0xFFU);
}
static uint64_t vsnd_read_op(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_virtio_sound_t *s = (ocriscv_virtio_sound_t *)ctx;
    if (off >= 0x100ULL) {
        uint64_t val = 0;
        for (uint32_t i = 0; i < width; ++i) val |= (uint64_t)vsnd_config_byte((int)(off - 0x100ULL + i)) << (i * 8U);
        return val;
    }
    if (width == 4U && (off & 3ULL) == 0ULL) {
        ocriscv_vqueue_t *q = s->queue_sel < VSND_NUM_QUEUES ? &s->queues[s->queue_sel] : NULL;
        switch (off) {
        case 0x000: return VSND_MAGIC;
        case 0x004: return 2U;
        case 0x008: return VSND_DEVICE_ID;
        case 0x00C: return VSND_VENDOR;
        case 0x010: { uint64_t f = VSND_F_VERSION_1 | VSND_F_CTLS; return s->dev_feat_sel == 0 ? (uint32_t)f : (s->dev_feat_sel == 1 ? (uint32_t)(f >> 32) : 0U); }
        case 0x034: return q ? VSND_QUEUE_NUM_MAX : 0U;
        case 0x044: return q && q->ready ? 1U : 0U;
        case 0x060: return s->irq_status;
        case 0x070: return s->status;
        case 0x0FC: return s->cfg_gen;
        default: return 0U;
        }
    }
    uint64_t res = 0;
    for (uint32_t i = 0; i < width; ++i) {
        uint64_t addr = off + i;
        uint32_t w = (uint32_t)vsnd_read_op(ctx, addr & ~3ULL, 4U);
        res |= (uint64_t)((w >> ((addr & 3ULL) * 8ULL)) & 0xFFU) << (i * 8U);
    }
    return res;
}
static void vsnd_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_virtio_sound_t *s = (ocriscv_virtio_sound_t *)ctx;
    if (off >= 0x100ULL || off + width > 0x1000ULL) return;
    if (width == 8U) {
        uint64_t lo = value & 0xFFFFFFFFULL, hi = value >> 32;
        vsnd_write_op(ctx, off, 4U, lo);
        vsnd_write_op(ctx, off + 4ULL, 4U, hi);
        return;
    }
    uint32_t val = (uint32_t)value;
    ocriscv_vqueue_t *q = s->queue_sel < VSND_NUM_QUEUES ? &s->queues[s->queue_sel] : NULL;
    switch (off) {
    case 0x014: s->dev_feat_sel = val; break;
    case 0x020:
        if (s->drv_feat_sel == 0) s->drv_feat = (s->drv_feat & 0xFFFFFFFF00000000ULL) | (val & 0xFFFFFFFFULL);
        else if (s->drv_feat_sel == 1) s->drv_feat = (s->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)val << 32);
        break;
    case 0x024: s->drv_feat_sel = val; break;
    case 0x030: s->queue_sel = val; break;
    case 0x038: if (q) q->num = (val & 0xFFFFU) < VSND_QUEUE_NUM_MAX ? (val & 0xFFFFU) : VSND_QUEUE_NUM_MAX; break;
    case 0x044: if (q) { q->ready = val != 0U; if (!q->ready) { q->last_avail_idx = 0; q->last_used_idx = 0; } } break;
    case 0x050:
        if (val == VSND_QUEUE_CONTROL) vsnd_process_control(s);
        else if (val == VSND_QUEUE_TX) { vsnd_ingest_tx(s); ocriscv_virtio_sound_poll(s); }
        else if (val == VSND_QUEUE_RX) { vsnd_ingest_rx(s); ocriscv_virtio_sound_poll(s); }
        else if (val == VSND_QUEUE_EVENT) { /* eventq unused */ }
        break;
    case 0x064: s->irq_status &= ~val; vsnd_update_irq(s); break;
    case 0x070: if (val == 0U) vsnd_reset_internal(s); else s->status = val; break;
    case 0x080: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFF00000000ULL) | val; break;
    case 0x084: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFFULL) | ((uint64_t)val << 32); break;
    case 0x090: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFF00000000ULL) | val; break;
    case 0x094: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFFULL) | ((uint64_t)val << 32); break;
    case 0x0A0: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFF00000000ULL) | val; break;
    case 0x0A4: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFFULL) | ((uint64_t)val << 32); break;
    default: break;
    }
}
static void vsnd_reset_op(void *ctx) { vsnd_reset_internal((ocriscv_virtio_sound_t *)ctx); }
static void vsnd_tick_op(void *ctx, uint64_t now_ns) { ocriscv_virtio_sound_poll_at((ocriscv_virtio_sound_t *)ctx, now_ns); }
static const ocriscv_device_ops_t k_vsnd_ops = { .read = vsnd_read_op, .write = vsnd_write_op, .reset = vsnd_reset_op, .tick = vsnd_tick_op };

ocriscv_virtio_sound_t *ocriscv_virtio_sound_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                    int irq, uint64_t base_addr, ocriscv_audio_host_t *host) {
    ocriscv_virtio_sound_t *s = (ocriscv_virtio_sound_t *)calloc(1, sizeof(*s));
    if (!s) return NULL;
    s->machine = machine; s->plic = plic; s->irq = irq; s->host = host;
    s->playback_vol_left = s->playback_vol_right = VSND_CTL_VOL_MAX;
    s->playback_switch = true; s->capture_vol = VSND_CTL_VOL_MAX; s->capture_switch = true;
    s->streams[0].channels = 2; s->streams[1].channels = 1;
    s->streams[0].sample_rate = s->streams[1].sample_rate = 48000;
    s->dev.ops = &k_vsnd_ops; s->dev.ctx = s; s->dev.base = base_addr;
    s->dev.size = 0x1000ULL; s->dev.name = "virtio-sound";
    return s;
}
void ocriscv_virtio_sound_destroy(ocriscv_virtio_sound_t *s) {
    if (!s) return;
    vsnd_clear_pending(s);
    free(s);
}
ocriscv_device_t *ocriscv_virtio_sound_device(ocriscv_virtio_sound_t *s) { return s ? &s->dev : NULL; }
void ocriscv_virtio_sound_set_host(ocriscv_virtio_sound_t *s, ocriscv_audio_host_t *host) {
    if (s) { s->host = host; vsnd_sync_host(s); }
}
bool ocriscv_virtio_sound_poll_at(ocriscv_virtio_sound_t *s, uint64_t now_ns) {
    if (!s || s->closed) return false;
    if (s->queues[VSND_QUEUE_TX].ready && s->pending_tx_count < VSND_MAX_PENDING_XFERS && s->streams[0].state >= VSND_STATE_PREPARED)
        vsnd_ingest_tx(s);
    if (s->queues[VSND_QUEUE_RX].ready && s->pending_rx_count < VSND_MAX_PENDING_XFERS && s->streams[1].state >= VSND_STATE_PREPARED)
        vsnd_ingest_rx(s);
    bool done = false;
    if (vsnd_drain_tx(s, now_ns)) done = true;
    if (vsnd_drain_rx(s, now_ns)) done = true;
    if (done) { s->irq_status |= 1U; vsnd_update_irq(s); }
    return done;
}
bool ocriscv_virtio_sound_poll(ocriscv_virtio_sound_t *s) {
    return ocriscv_virtio_sound_poll_at(s, ocriscv_host_monotonic_ns());
}
int ocriscv_virtio_sound_stream_state(const ocriscv_virtio_sound_t *s, int stream_id) {
    if (!s || stream_id < 0 || stream_id >= 2) return VSND_STATE_IDLE;
    return s->streams[stream_id].state;
}
bool ocriscv_virtio_sound_any_stream_running(const ocriscv_virtio_sound_t *s) {
    return s && (s->streams[0].state == VSND_STATE_RUNNING || s->streams[1].state == VSND_STATE_RUNNING);
}
bool ocriscv_virtio_sound_has_pending_transfers(const ocriscv_virtio_sound_t *s) {
    return s && (s->pending_tx_count > 0U || s->pending_rx_count > 0U);
}
int ocriscv_virtio_sound_playback_volume_left(const ocriscv_virtio_sound_t *s) { return s ? s->playback_vol_left : 0; }
int ocriscv_virtio_sound_playback_volume_right(const ocriscv_virtio_sound_t *s) { return s ? s->playback_vol_right : 0; }
bool ocriscv_virtio_sound_playback_switch_on(const ocriscv_virtio_sound_t *s) { return s && s->playback_switch; }
int ocriscv_virtio_sound_capture_volume(const ocriscv_virtio_sound_t *s) { return s ? s->capture_vol : 0; }
bool ocriscv_virtio_sound_capture_switch_on(const ocriscv_virtio_sound_t *s) { return s && s->capture_switch; }
uint64_t ocriscv_virtio_sound_control_requests(const ocriscv_virtio_sound_t *s) { return s ? s->control_requests : 0ULL; }
uint64_t ocriscv_virtio_sound_tx_transfers_completed(const ocriscv_virtio_sound_t *s) { return s ? s->tx_transfers_completed : 0ULL; }
uint64_t ocriscv_virtio_sound_rx_transfers_completed(const ocriscv_virtio_sound_t *s) { return s ? s->rx_transfers_completed : 0ULL; }
uint32_t ocriscv_virtio_sound_status(const ocriscv_virtio_sound_t *s) { return s ? s->status : 0U; }

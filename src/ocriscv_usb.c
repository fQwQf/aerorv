/* Pure-C USB device cores: UAC 1.0 full-duplex audio + USB Mass Storage BOT. */
#include "../include/ocriscv.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct usb_ops {
    int speed;
    void (*reset)(void *impl, bool clear);
    void (*set_address)(void *impl, int addr);
    int (*get_address)(const void *impl);
    int (*control)(void *impl, int bm_request_type, int b_request, int w_value, int w_index, int w_length,
                   const uint8_t *out_data, size_t out_len, uint8_t *resp, size_t resp_cap);
    bool (*is_bulk_in_ready)(const void *impl, int dci);
    bool (*bulk_out)(void *impl, int dci, const uint8_t *data, size_t len);
    int (*bulk_in)(void *impl, int dci, uint8_t *dst, size_t max_len);
    int (*isoch_out)(void *impl, int dci, const uint8_t *data, size_t len);
    int (*isoch_in)(void *impl, int dci, uint8_t *dst, size_t max_len);
    bool (*isoch_active)(const void *impl, int dci);
    void (*endpoint_reset)(void *impl, int dci);
} usb_ops_t;
struct ocriscv_usb_device {
    const usb_ops_t *ops;
    void *impl;
    int address;
};
int ocriscv_usb_device_port_speed(const ocriscv_usb_device_t *d) { return (d && d->ops) ? d->ops->speed : 0; }
void ocriscv_usb_device_reset(ocriscv_usb_device_t *d, bool clear) {
    if (!d) return;
    d->address = 0;
    if (d->ops->reset) d->ops->reset(d->impl, clear);
}
void ocriscv_usb_device_set_address(ocriscv_usb_device_t *d, int address) {
    if (!d) return;
    d->address = address & 0x7F;
    if (d->ops->set_address) d->ops->set_address(d->impl, d->address);
}
int ocriscv_usb_device_get_address(const ocriscv_usb_device_t *d) { return d ? d->address : 0; }
int ocriscv_usb_device_control(ocriscv_usb_device_t *d, int bm_request_type, int b_request, int w_value,
                               int w_index, int w_length, const uint8_t *out_data, size_t out_len,
                               uint8_t *resp, size_t resp_cap) {
    if (!d || !d->ops->control) return -1;
    return d->ops->control(d->impl, bm_request_type, b_request, w_value, w_index, w_length, out_data, out_len, resp, resp_cap);
}
bool ocriscv_usb_device_is_bulk_in_ready(const ocriscv_usb_device_t *d, int dci) {
    return d && d->ops->is_bulk_in_ready && d->ops->is_bulk_in_ready(d->impl, dci);
}
bool ocriscv_usb_device_bulk_out(ocriscv_usb_device_t *d, int dci, const uint8_t *data, size_t len) {
    return d && d->ops->bulk_out && d->ops->bulk_out(d->impl, dci, data, len);
}
int ocriscv_usb_device_bulk_in(ocriscv_usb_device_t *d, int dci, uint8_t *dst, size_t max_len) {
    return (d && d->ops->bulk_in) ? d->ops->bulk_in(d->impl, dci, dst, max_len) : -1;
}
int ocriscv_usb_device_isoch_out(ocriscv_usb_device_t *d, int dci, const uint8_t *data, size_t len) {
    return (d && d->ops->isoch_out) ? d->ops->isoch_out(d->impl, dci, data, len) : 0;
}
int ocriscv_usb_device_isoch_in(ocriscv_usb_device_t *d, int dci, uint8_t *dst, size_t max_len) {
    return (d && d->ops->isoch_in) ? d->ops->isoch_in(d->impl, dci, dst, max_len) : 0;
}
bool ocriscv_usb_device_is_isoch_active(const ocriscv_usb_device_t *d, int dci) {
    return d && d->ops->isoch_active && d->ops->isoch_active(d->impl, dci);
}
void ocriscv_usb_device_endpoint_reset(ocriscv_usb_device_t *d, int dci) {
    if (d && d->ops->endpoint_reset) d->ops->endpoint_reset(d->impl, dci);
}

/* ---------------- USB Audio Class 1.0 ---------------- */
#define UA_IF_AC 0
#define UA_IF_OUT 1
#define UA_IF_IN 2
#define UA_ID_IT_PB 1
#define UA_ID_FU_SPK 2
#define UA_ID_OT_SPK 3
#define UA_ID_IT_MIC 4
#define UA_ID_FU_MIC 5
#define UA_ID_OT_CAP 6
#define UA_EP_OUT_ADDR 0x02
#define UA_EP_IN_ADDR 0x83
#define UA_EP_OUT_DCI 4
#define UA_EP_IN_DCI 7
#define UA_SET_CUR 0x01
#define UA_GET_CUR 0x81
#define UA_SET_MIN 0x02
#define UA_GET_MIN 0x82
#define UA_SET_MAX 0x03
#define UA_GET_MAX 0x83
#define UA_SET_RES 0x04
#define UA_GET_RES 0x84
#define UA_SPK_VOL_MIN (-16 * 256)
#define UA_SPK_VOL_MAX 0
#define UA_SPK_VOL_RES 256
#define UA_MIC_VOL_MIN (-6 * 256)
#define UA_MIC_VOL_MAX (3 * 256)
#define UA_MIC_VOL_RES 256
#define UA_VOL_SILENCE ((int16_t)0x8000)
static const uint8_t ua_device_desc[18] = {
    18, 0x01, 0x00, 0x02, 0xEF, 0x02, 0x01, 64,
    (uint8_t)(OCRISCV_USB_VID & 0xFF), (uint8_t)(OCRISCV_USB_VID >> 8),
    (uint8_t)(OCRISCV_USB_AUDIO_PID & 0xFF), (uint8_t)(OCRISCV_USB_AUDIO_PID >> 8),
    0x00, 0x01, 1, 2, 3, 1
};
static const uint8_t ua_config_desc[] = {
    9, 0x02, 0xE4, 0x00, 3, 1, 0, 0x80, 50,
    8, 0x0B, 0, 3, 0x01, 0, 0, 2,
    9, 0x04, 0, 0, 0, 0x01, 0x01, 0x00, 0,
    10, 0x24, 0x01, 0x00, 0x01, 0x42, 0x00, 2, 1, 2,
    12, 0x24, 0x02, 1, 0x01, 0x01, 0, 2, 0x03, 0x00, 0, 0,
    10, 0x24, 0x06, 2, 1, 1, 0x01, 0x02, 0x02, 0,
    9, 0x24, 0x03, 3, 0x01, 0x03, 0, 2, 0,
    12, 0x24, 0x02, 4, 0x01, 0x02, 0, 2, 0x03, 0x00, 0, 0,
    10, 0x24, 0x06, 5, 4, 1, 0x01, 0x02, 0x02, 0,
    9, 0x24, 0x03, 6, 0x01, 0x01, 0, 5, 0,
    9, 0x04, 1, 0, 0, 0x01, 0x02, 0x00, 0,
    9, 0x04, 1, 1, 1, 0x01, 0x02, 0x00, 0,
    7, 0x24, 0x01, 1, 1, 0x01, 0x00,
    14, 0x24, 0x02, 0x01, 2, 2, 16, 2, 0x80, 0xBB, 0x00, 0x44, 0xAC, 0x00,
    9, 0x05, UA_EP_OUT_ADDR, 0x0D, 196, 0, 1, 0, 0,
    7, 0x25, 0x01, 0x01, 0, 0, 0,
    9, 0x04, 2, 0, 0, 0x01, 0x02, 0x00, 0,
    9, 0x04, 2, 1, 1, 0x01, 0x02, 0x00, 0,
    7, 0x24, 0x01, 6, 1, 0x01, 0x00,
    14, 0x24, 0x02, 0x01, 1, 2, 16, 2, 0x80, 0xBB, 0x00, 0x44, 0xAC, 0x00,
    9, 0x05, UA_EP_IN_ADDR, 0x0D, 100, 0, 1, 0, 0,
    7, 0x25, 0x01, 0x01, 0, 0, 0,
    9, 0x04, 2, 2, 1, 0x01, 0x02, 0x00, 0,
    7, 0x24, 0x01, 6, 1, 0x01, 0x00,
    14, 0x24, 0x02, 0x01, 2, 2, 16, 2, 0x80, 0xBB, 0x00, 0x44, 0xAC, 0x00,
    9, 0x05, UA_EP_IN_ADDR, 0x0D, 196, 0, 1, 0, 0,
    7, 0x25, 0x01, 0x01, 0, 0, 0
};
static const uint8_t ua_str_lang[4] = {4,0x03,0x09,0x04};
static uint8_t ua_str_mfg[18], ua_str_prod[38], ua_str_ser[10];
static bool ua_strings_init;
static void ua_init_strings(void) {
    if (ua_strings_init) return;
    static const char *mfg="OC-RISCV", *prod="OC-RISCV USB Audio", *ser="0003";
    const char *src[3] = { mfg, prod, ser }; uint8_t *dst[3] = { ua_str_mfg, ua_str_prod, ua_str_ser };
    for (int k = 0; k < 3; ++k) {
        int n = (int)strlen(src[k]); dst[k][0] = (uint8_t)(2 + n * 2); dst[k][1] = 0x03;
        for (int i = 0; i < n; ++i) { dst[k][2+i*2] = (uint8_t)src[k][i]; dst[k][3+i*2] = 0; }
    }
    ua_strings_init = true;
}
struct ocriscv_usb_audio {
    ocriscv_usb_device_t dev;
    ocriscv_audio_host_t *host;
    int address, configuration, playback_alt, capture_alt;
    bool remote_wakeup, speaker_muted, mic_muted;
    int16_t speaker_vol_l, speaker_vol_r, mic_vol_l, mic_vol_r;
    int playback_rate, capture_rate, capture_frac;
    uint64_t control_transfers, class_control, stalled, class_stalled, playback_packets, capture_packets;
};
static bool ua_host_open(const ocriscv_usb_audio_t *a) { return a->host && (!a->host->is_closed || !a->host->is_closed(a->host->user)); }
static void ua_sync_streams(ocriscv_usb_audio_t *a) {
    if (!a->host || !a->host->set_stream_active) return;
    bool pb = a->configuration == 1 && a->playback_alt != 0;
    bool cap = a->configuration == 1 && a->capture_alt != 0;
    a->host->set_stream_active(a->host->user, pb, cap);
}
static int16_t ua_clamp_vol(int16_t v, int16_t mn, int16_t mx) {
    if (v == UA_VOL_SILENCE) return v;
    if (v < mn) return mn; if (v > mx) return mx; return v;
}
static double ua_vol_gain(int16_t v) {
    if (v == UA_VOL_SILENCE) return 0.0;
    if (v == 0) return 1.0;
    return pow(10.0, ((double)v / 256.0) / 20.0);
}
static int16_t ua_scale(int16_t s, double g) {
    if (g == 1.0) return s;
    long v = lround((double)s * g);
    if (v > 32767) v = 32767; if (v < -32768) v = -32768; return (int16_t)v;
}
static int ua_truncate(const uint8_t *src, size_t srclen, int wlen, uint8_t *resp, size_t cap) {
    size_t n = (size_t)wlen;
    if ((int)wlen < 0) return -1;
    if (n > srclen) n = srclen;
    if (n > cap) n = cap;
    if (n) memcpy(resp, src, n);
    return (int)n;
}
static int ua_le16(int16_t v, uint8_t out[2]) { out[0]=(uint8_t)v; out[1]=(uint8_t)((uint16_t)v >> 8); return 2; }
static int ua_control(void *impl, int bm, int req, int wval, int widx, int wlen, const uint8_t *out, size_t out_len,
                      uint8_t *resp, size_t cap) {
    ocriscv_usb_audio_t *a = (ocriscv_usb_audio_t *)impl;
    a->control_transfers++;
    int type = (bm >> 5) & 3, recip = bm & 0x1F; bool dirin = (bm & 0x80) != 0;
    uint8_t tmp[64]; int n = -1;
    if (type == 0 && recip == 0) {
        switch (req) {
        case 0x00: if (dirin) { tmp[0] = a->remote_wakeup ? 2 : 0; tmp[1] = 0; n = ua_truncate(tmp,2,wlen,resp,cap); } break;
        case 0x01: if (!dirin && wval == 1) { a->remote_wakeup = false; n = 0; } break;
        case 0x03: if (!dirin && wval == 1) { a->remote_wakeup = true; n = 0; } break;
        case 0x05: if (!dirin) { ocriscv_usb_device_set_address(&a->dev, wval); n = 0; } break;
        case 0x06: if (dirin) {
            int dtype = (wval >> 8) & 0xFF, idx = wval & 0xFF; ua_init_strings();
            if (dtype == 1) n = ua_truncate(ua_device_desc, sizeof(ua_device_desc), wlen, resp, cap);
            else if (dtype == 2) n = ua_truncate(ua_config_desc, sizeof(ua_config_desc), wlen, resp, cap);
            else if (dtype == 3) {
                if (idx == 0) n = ua_truncate(ua_str_lang, 4, wlen, resp, cap);
                else if (idx == 1) n = ua_truncate(ua_str_mfg, ua_str_mfg[0], wlen, resp, cap);
                else if (idx == 2) n = ua_truncate(ua_str_prod, ua_str_prod[0], wlen, resp, cap);
                else if (idx == 3) n = ua_truncate(ua_str_ser, ua_str_ser[0], wlen, resp, cap);
            }
        } break;
        case 0x08: if (dirin) { tmp[0] = (uint8_t)a->configuration; n = ua_truncate(tmp,1,wlen,resp,cap); } break;
        case 0x09: if (!dirin) { int cfg = wval & 0xFF; if (cfg == 0 || cfg == 1) { a->configuration = cfg; if (!cfg) { a->playback_alt = 0; a->capture_alt = 0; } ua_sync_streams(a); n = 0; } } break;
        default: break;
        }
    } else if (type == 0 && recip == 1) {
        int iface = widx & 0xFF;
        if (iface <= UA_IF_IN) {
            switch (req) {
            case 0x00: if (dirin) { tmp[0]=tmp[1]=0; n=ua_truncate(tmp,2,wlen,resp,cap); } break;
            case 0x01: case 0x03: if (!dirin) n = 0; break;
            case 0x0A: if (dirin) { tmp[0]=(uint8_t)(iface == UA_IF_OUT ? a->playback_alt : (iface == UA_IF_IN ? a->capture_alt : 0)); n=ua_truncate(tmp,1,wlen,resp,cap); } break;
            case 0x0B: if (!dirin) {
                int alt = wval & 0xFF;
                if (iface == UA_IF_AC) { if (alt == 0) n = 0; }
                else if (iface == UA_IF_OUT) { if (alt == 0 || alt == 1) { a->playback_alt = alt; ua_sync_streams(a); n = 0; } }
                else if (iface == UA_IF_IN) { if (alt >= 0 && alt <= 2) { a->capture_alt = alt; a->capture_frac = 0; ua_sync_streams(a); n = 0; } }
            } break;
            default: break;
            }
        }
    } else if (type == 0 && recip == 2) {
        switch (req) {
        case 0x00: if (dirin) { tmp[0]=tmp[1]=0; n=ua_truncate(tmp,2,wlen,resp,cap); } break;
        case 0x01: case 0x03: if (!dirin && wval == 0) n = 0; break;
        default: break;
        }
    } else if (type == 1 && recip == 1) {
        a->class_control++;
        int iface = widx & 0xFF, entity = (widx >> 8) & 0xFF, cs = (wval >> 8) & 0xFF, cn = wval & 0xFF;
        if (iface == UA_IF_AC && (entity == UA_ID_FU_SPK || entity == UA_ID_FU_MIC)) {
            bool spk = entity == UA_ID_FU_SPK;
            if (cs == 0x01) {
                if (dirin && req == UA_GET_CUR) { tmp[0] = (uint8_t)(spk ? a->speaker_muted : a->mic_muted); n = ua_truncate(tmp,1,wlen,resp,cap); }
                else if (!dirin && req == UA_SET_CUR && out && out_len >= 1) { if (spk) a->speaker_muted = out[0] != 0; else a->mic_muted = out[0] != 0; n = 0; }
            } else if (cs == 0x02) {
                int16_t mn = spk ? UA_SPK_VOL_MIN : UA_MIC_VOL_MIN, mx = spk ? UA_SPK_VOL_MAX : UA_MIC_VOL_MAX;
                int16_t res = spk ? UA_SPK_VOL_RES : UA_MIC_VOL_RES;
                int16_t vl = spk ? a->speaker_vol_l : a->mic_vol_l, vr = spk ? a->speaker_vol_r : a->mic_vol_r;
                if (dirin) {
                    if (req == UA_GET_CUR) { int16_t v = cn == 2 ? vr : (cn == 1 ? vl : (int16_t)((vl + vr) >> 1)); ua_le16(v,tmp); n=ua_truncate(tmp,2,wlen,resp,cap); }
                    else if (req == UA_GET_MIN) { ua_le16(mn,tmp); n=ua_truncate(tmp,2,wlen,resp,cap); }
                    else if (req == UA_GET_MAX) { ua_le16(mx,tmp); n=ua_truncate(tmp,2,wlen,resp,cap); }
                    else if (req == UA_GET_RES) { ua_le16(res,tmp); n=ua_truncate(tmp,2,wlen,resp,cap); }
                } else if (req == UA_SET_CUR && out && out_len >= 2) {
                    int16_t v = ua_clamp_vol((int16_t)((uint16_t)out[0] | ((uint16_t)out[1] << 8)), mn, mx);
                    if (cn == 1) { if (spk) a->speaker_vol_l = v; else a->mic_vol_l = v; }
                    else if (cn == 2) { if (spk) a->speaker_vol_r = v; else a->mic_vol_r = v; }
                    else { if (spk) { a->speaker_vol_l = v; a->speaker_vol_r = v; } else { a->mic_vol_l = v; a->mic_vol_r = v; } }
                    n = 0;
                } else if (req == UA_SET_RES) n = 0;
            }
        }
    } else if (type == 1 && recip == 2) {
        a->class_control++;
        int ep = widx & 0xFF, cs = (wval >> 8) & 0xFF;
        if (cs == 0x01 && (ep == UA_EP_OUT_ADDR || ep == UA_EP_IN_ADDR)) {
            bool pb = ep == UA_EP_OUT_ADDR;
            if (dirin) {
                int rate = pb ? a->playback_rate : a->capture_rate;
                if (req == UA_GET_CUR) { tmp[0]=(uint8_t)rate; tmp[1]=(uint8_t)(rate>>8); tmp[2]=(uint8_t)(rate>>16); n=ua_truncate(tmp,3,wlen,resp,cap); }
                else if (req == UA_GET_MIN) { int r=44100; tmp[0]=(uint8_t)r; tmp[1]=(uint8_t)(r>>8); tmp[2]=(uint8_t)(r>>16); n=ua_truncate(tmp,3,wlen,resp,cap); }
                else if (req == UA_GET_MAX) { int r=48000; tmp[0]=(uint8_t)r; tmp[1]=(uint8_t)(r>>8); tmp[2]=(uint8_t)(r>>16); n=ua_truncate(tmp,3,wlen,resp,cap); }
                else if (req == UA_GET_RES) { int r=3900; tmp[0]=(uint8_t)r; tmp[1]=(uint8_t)(r>>8); tmp[2]=(uint8_t)(r>>16); n=ua_truncate(tmp,3,wlen,resp,cap); }
            } else if (req == UA_SET_CUR && out && out_len >= 3) {
                int r = out[0] | (out[1] << 8) | (out[2] << 16);
                int chosen = (r == 48000 || r == 44100) ? r : ((r < 8000 || r > 192000) ? -1 : (abs(r - 44100) < abs(r - 48000) ? 44100 : 48000));
                if (chosen > 0) { if (pb) a->playback_rate = chosen; else { a->capture_rate = chosen; a->capture_frac = 0; } n = 0; }
            }
        }
    }
    if (n < 0) { a->stalled++; if (type == 1) a->class_stalled++; }
    return n;
}
static int ua_isoch_out(void *impl, int dci, const uint8_t *data, size_t len) {
    ocriscv_usb_audio_t *a = (ocriscv_usb_audio_t *)impl;
    if (dci != UA_EP_OUT_DCI || !data || len == 0) return 0;
    a->playback_packets++;
    if (!ua_host_open(a) || a->playback_alt == 0 || !a->host->write_playback_le) return (int)len;
    size_t frames = len / 4; if (frames == 0) return (int)len;
    uint8_t *out = (uint8_t *)malloc(frames * 4U);
    if (!out) return (int)len;
    double gl = ua_vol_gain(a->speaker_vol_l), gr = ua_vol_gain(a->speaker_vol_r);
    if (a->speaker_muted) gl = gr = 0.0;
    for (size_t f = 0; f < frames; ++f) {
        int16_t l = (int16_t)((uint16_t)data[f*4] | ((uint16_t)data[f*4+1] << 8));
        int16_t r = (int16_t)((uint16_t)data[f*4+2] | ((uint16_t)data[f*4+3] << 8));
        l = ua_scale(l, gl); r = ua_scale(r, gr);
        out[f*4]=(uint8_t)l; out[f*4+1]=(uint8_t)((uint16_t)l>>8);
        out[f*4+2]=(uint8_t)r; out[f*4+3]=(uint8_t)((uint16_t)r>>8);
    }
    a->host->write_playback_le(a->host->user, out, frames * 4U, (uint32_t)a->playback_rate, 2);
    free(out); return (int)len;
}
static int ua_isoch_in(void *impl, int dci, uint8_t *dst, size_t max_len) {
    ocriscv_usb_audio_t *a = (ocriscv_usb_audio_t *)impl;
    if (dci != UA_EP_IN_DCI || !dst || max_len == 0) return 0;
    int channels = a->capture_alt == 2 ? 2 : 1;
    size_t max_frames = max_len / (size_t)(channels * 2);
    a->capture_frac += a->capture_rate;
    int frames = a->capture_frac / 1000; a->capture_frac %= 1000;
    if ((size_t)frames > max_frames) frames = (int)max_frames;
    size_t bytes = (size_t)frames * (size_t)channels * 2U;
    memset(dst, 0, bytes);
    if (frames > 0 && a->capture_alt != 0 && !a->mic_muted && ua_host_open(a) && a->host->read_capture_le) {
        a->host->read_capture_le(a->host->user, dst, bytes, (uint32_t)a->capture_rate, (uint32_t)channels);
        double gl = ua_vol_gain(a->mic_vol_l), gr = ua_vol_gain(a->mic_vol_r);
        for (int f = 0; f < frames; ++f) for (int c = 0; c < channels; ++c) {
            size_t o = (size_t)f * (size_t)channels * 2U + (size_t)c * 2U;
            int16_t s = (int16_t)((uint16_t)dst[o] | ((uint16_t)dst[o+1] << 8));
            s = ua_scale(s, c == 0 ? gl : gr);
            dst[o] = (uint8_t)s; dst[o+1] = (uint8_t)((uint16_t)s >> 8);
        }
    }
    a->capture_packets++; return (int)bytes;
}
static bool ua_isoch_active(const void *impl, int dci) {
    const ocriscv_usb_audio_t *a = (const ocriscv_usb_audio_t *)impl;
    if (dci == UA_EP_OUT_DCI) return a->configuration == 1 && a->playback_alt != 0;
    if (dci == UA_EP_IN_DCI) return a->configuration == 1 && a->capture_alt != 0;
    return false;
}
static void ua_reset_impl(void *impl, bool clear) {
    ocriscv_usb_audio_t *a = (ocriscv_usb_audio_t *)impl;
    a->address = 0; a->configuration = 0; a->playback_alt = 0; a->capture_alt = 0;
    a->remote_wakeup = false; a->playback_rate = 48000; a->capture_rate = 48000; a->capture_frac = 0;
    if (!clear) { a->speaker_muted = false; a->speaker_vol_l = a->speaker_vol_r = 0; a->mic_muted = false; a->mic_vol_l = a->mic_vol_r = 0; }
    ua_sync_streams(a);
}
static void ua_set_addr(void *impl, int addr) { ((ocriscv_usb_audio_t *)impl)->address = addr; }
static int ua_get_addr(const void *impl) { return ((const ocriscv_usb_audio_t *)impl)->address; }
static const usb_ops_t k_ua_ops = { .speed = OCRISCV_USB_PORT_SPEED_FULL, .reset = ua_reset_impl, .set_address = ua_set_addr,
    .get_address = ua_get_addr, .control = ua_control, .isoch_out = ua_isoch_out, .isoch_in = ua_isoch_in, .isoch_active = ua_isoch_active };
ocriscv_usb_audio_t *ocriscv_usb_audio_create(ocriscv_audio_host_t *host) {
    ocriscv_usb_audio_t *a = (ocriscv_usb_audio_t *)calloc(1, sizeof(*a));
    if (!a) return NULL;
    a->host = host; a->playback_rate = 48000; a->capture_rate = 48000;
    a->dev.ops = &k_ua_ops; a->dev.impl = a;
    return a;
}
void ocriscv_usb_audio_destroy(ocriscv_usb_audio_t *a) { free(a); }
ocriscv_usb_device_t *ocriscv_usb_audio_device(ocriscv_usb_audio_t *a) { return a ? &a->dev : NULL; }
void ocriscv_usb_audio_set_host(ocriscv_usb_audio_t *a, ocriscv_audio_host_t *host) { if (a) { a->host = host; ua_sync_streams(a); } }
int ocriscv_usb_audio_configuration(const ocriscv_usb_audio_t *a) { return a ? a->configuration : 0; }
int ocriscv_usb_audio_playback_alt(const ocriscv_usb_audio_t *a) { return a ? a->playback_alt : 0; }
int ocriscv_usb_audio_capture_alt(const ocriscv_usb_audio_t *a) { return a ? a->capture_alt : 0; }
int ocriscv_usb_audio_playback_rate(const ocriscv_usb_audio_t *a) { return a ? a->playback_rate : 0; }
int ocriscv_usb_audio_capture_rate(const ocriscv_usb_audio_t *a) { return a ? a->capture_rate : 0; }
int16_t ocriscv_usb_audio_speaker_vol_left(const ocriscv_usb_audio_t *a) { return a ? a->speaker_vol_l : 0; }
int16_t ocriscv_usb_audio_speaker_vol_right(const ocriscv_usb_audio_t *a) { return a ? a->speaker_vol_r : 0; }
bool ocriscv_usb_audio_speaker_muted(const ocriscv_usb_audio_t *a) { return a && a->speaker_muted; }
uint64_t ocriscv_usb_audio_stalled_control_transfers(const ocriscv_usb_audio_t *a) { return a ? a->stalled : 0; }

/* ---------------- USB Mass Storage BOT ---------------- */
#define MS_EP_OUT_ADDR 0x01
#define MS_EP_IN_ADDR 0x82
#define MS_EP_OUT_DCI 2
#define MS_EP_IN_DCI 5
#define MS_BULK_MAX_PACKET 512
#define MS_MAX_TRANSFER (16U * 1024U * 1024U)
#define MS_CBW_SIZE 31
#define MS_CSW_SIZE 13
#define MS_CBW_SIG 0x43425355U
#define MS_CSW_SIG 0x53425355U
#define MS_PHASE_CBW 0
#define MS_PHASE_DATA_IN 1
#define MS_PHASE_DATA_OUT 2
#define MS_PHASE_CSW 3
static uint8_t ms_dev_desc[18] = { 18,1,0x00,0x02,0x08,0x06,0x50,64,0x27,0x06,0,0,0x00,0x01,1,2,3,1 };
static const uint8_t ms_qual_desc[10] = { 10,0x06,0x00,0x02,0x00,0x00,0x00,64,1,0 };
static uint8_t ms_cfg_disk[32], ms_other_disk[32], ms_cfg_cd[32], ms_other_cd[32];
static uint8_t ms_str_lang[4]={4,0x03,0x09,0x04}, ms_str_mfg[18], ms_str_prod_disk[64], ms_str_prod_cd[64], ms_str_ser[10];
static bool ms_tables_init;
static void ms_build_config(uint8_t cfg[32], uint8_t other[32], uint8_t pid, uint16_t maxpkt) {
    uint8_t base[32] = { 9,0x02,32,0,1,1,0,0x80,50,
        9,0x04,0,0,2,0x08,0x06,0x50,0,
        7,0x05,0x01,0x02, maxpkt&0xFF, maxpkt>>8, 0,
        7,0x05,0x82,0x02, maxpkt&0xFF, maxpkt>>8, 0 };
    memcpy(cfg, base, 32); other[1] = 0x07; memcpy(other+2, cfg+2, 30);
    cfg[10] = 0x27; other[10] = 0x27; (void)pid;
    memcpy(ms_dev_desc+8, &pid, 1);
    uint16_t vid = OCRISCV_USB_VID, dpid = pid;
    ms_dev_desc[8]=(uint8_t)vid; ms_dev_desc[9]=(uint8_t)(vid>>8); ms_dev_desc[10]=(uint8_t)dpid; ms_dev_desc[11]=(uint8_t)(dpid>>8);
}
static void ms_make_string(uint8_t *dst, const char *s) {
    int n=(int)strlen(s); dst[0]=(uint8_t)(2+n*2); dst[1]=0x03; for (int i=0;i<n;++i){ dst[2+i*2]=(uint8_t)s[i]; dst[3+i*2]=0; }
}
static void ms_init_tables(void) {
    if (ms_tables_init) return;
    ms_build_config(ms_cfg_disk, ms_other_disk, OCRISCV_USB_MSD_DISK_PID, MS_BULK_MAX_PACKET);
    ms_build_config(ms_cfg_cd, ms_other_cd, OCRISCV_USB_MSD_CDROM_PID, MS_BULK_MAX_PACKET);
    ms_make_string(ms_str_mfg, "OC-RISCV"); ms_make_string(ms_str_prod_disk, "OC-RISCV USB Hard Disk");
    ms_make_string(ms_str_prod_cd, "OC-RISCV USB CD-ROM"); ms_make_string(ms_str_ser, "0010");
    ms_tables_init = true;
}
struct ocriscv_usb_mass_storage {
    ocriscv_usb_device_t dev;
    ocriscv_block_backend_t *backend;
    uint32_t sector_size;
    bool removable, cdrom;
    int address, configuration;
    int phase;
    uint32_t cbw_tag;
    uint32_t expected_len;
    uint8_t *data_in;
    size_t data_in_len, data_in_off;
    uint8_t *data_out;
    size_t data_out_expected, data_out_off;
    bool data_out_skip;
    uint8_t cdb[16];
    uint8_t cdb_len;
    uint8_t csw[MS_CSW_SIZE];
    uint8_t sense_key, sense_asc, sense_ascq;
    uint64_t completed_commands;
};
static uint32_t ms_le32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static void ms_wr32le(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static uint16_t ms_be16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0]<<8)|p[1]); }
static uint32_t ms_be32(const uint8_t *p) { return ((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3]; }
static void ms_wr_be32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)(v>>24); p[1]=(uint8_t)(v>>16); p[2]=(uint8_t)(v>>8); p[3]=(uint8_t)v; }
static void ms_set_sense(ocriscv_usb_mass_storage_t *m, int key, int asc, int ascq) { m->sense_key=(uint8_t)key; m->sense_asc=(uint8_t)asc; m->sense_ascq=(uint8_t)ascq; }
static void ms_prepare_csw(ocriscv_usb_mass_storage_t *m, uint32_t tag, uint32_t residue, uint8_t status) {
    ms_wr32le(m->csw, MS_CSW_SIG); ms_wr32le(m->csw+4, tag); ms_wr32le(m->csw+8, residue); m->csw[12]=status;
}
static uint64_t ms_total_blocks(const ocriscv_usb_mass_storage_t *m) {
    if (!m->backend) return 0;
    uint64_t sz = ocriscv_block_backend_size(m->backend);
    return (m->cdrom ? (sz + 2047U) / 2048U : sz / m->sector_size);
}
static int ms_exec_scsi_in(ocriscv_usb_mass_storage_t *m, uint8_t *out, int max_len) {
    const uint8_t *c = m->cdb; uint8_t op = c[0];
    if (op == 0x12) { /* INQUIRY */
        int alloc = ms_be16(c+3); uint8_t d[36]; memset(d,0,36);
        d[0]= m->cdrom ? 5 : 0; d[1]= m->removable ? 0x80 : 0; d[2]=5; d[3]=2; d[4]=31; d[7]=2;
        memcpy(d+8,"OCRISCV ",8); memcpy(d+16,m->cdrom?"OC-RISCV USB CD ":"OC-RISCV USB HDD",16); memcpy(d+32,"0.15",4);
        int n = alloc < 36 ? alloc : 36; if (n > max_len) n = max_len; memcpy(out,d,(size_t)n); return n;
    }
    if (op == 0x03) { /* REQUEST SENSE */
        uint8_t d[18]; memset(d,0,18); d[0]=0x70; d[2]=m->sense_key&0x0F; d[7]=10; d[12]=m->sense_asc; d[13]=m->sense_ascq;
        int alloc = c[4]; int n = alloc < 18 ? alloc : 18; if (n > max_len) n = max_len; memcpy(out,d,(size_t)n);
        m->sense_key=0; m->sense_asc=0; m->sense_ascq=0; return n;
    }
    if (op == 0xA0) { memset(out,0,16); ms_wr_be32(out,8); int n=16; if (n>max_len)n=max_len; return n; }
    if (op == 0x25) { if (!m->backend) { ms_set_sense(m,2,0x3A,0); return -1; } uint64_t tb=ms_total_blocks(m); uint64_t last=tb>0?tb-1:0; if(last>0xFFFFFFFFULL) last=0xFFFFFFFFULL; memset(out,0,8); ms_wr_be32(out,(uint32_t)last); ms_wr_be32(out+4,m->sector_size); int n=8; if(n>max_len)n=max_len; return n; }
    if (op == 0x9E && (c[1]&0x1F)==0x10) { if (!m->backend) { ms_set_sense(m,2,0x3A,0); return -1; } uint64_t tb=ms_total_blocks(m); uint64_t last=tb>0?tb-1:0; memset(out,0,32); ms_wr_be32(out,(uint32_t)(last>>32)); ms_wr_be32(out+4,(uint32_t)last); ms_wr_be32(out+8,m->sector_size); int alloc=ms_be32(c+10); int n=alloc<32?alloc:32; if(n>max_len)n=max_len; return n; }
    if (op == 0x23) { memset(out,0,12); out[3]=8; uint64_t tb=ms_total_blocks(m); ms_wr_be32(out+4,(uint32_t)(tb>0xFFFFFFFFULL?0xFFFFFFFFULL:tb)); out[8]=(m->backend&&tb>0)?2:3; out[9]=(uint8_t)(m->sector_size>>16); out[10]=(uint8_t)(m->sector_size>>8); out[11]=(uint8_t)m->sector_size; int alloc=ms_be16(c+7); int n=alloc<12?alloc:12; if(n>max_len)n=max_len; return n; }
    if (op == 0x28 || op == 0xA8 || op == 0x88) {
        if (!m->backend) { ms_set_sense(m,2,0x3A,0); return -1; }
        uint64_t lba, blocks;
        if (op == 0x28) { lba = ms_be32(c+2); blocks = ms_be16(c+7); }
        else if (op == 0xA8) { lba = ms_be32(c+2); blocks = ms_be32(c+6); }
        else { lba = ((uint64_t)ms_be32(c+2)<<32) | ms_be32(c+6); blocks = ms_be32(c+10); }
        uint64_t tb = ms_total_blocks(m);
        if (blocks == 0) return 0;
        if (lba >= tb || blocks > tb - lba) { ms_set_sense(m,5,0x21,0); return -1; }
        if (blocks > MS_MAX_TRANSFER / m->sector_size) { ms_set_sense(m,5,0x24,0); return -1; }
        size_t bytes = (size_t)(blocks * m->sector_size);
        uint8_t *buf = (uint8_t *)malloc(bytes);
        if (!buf) { ms_set_sense(m,3,0x11,0); return -1; }
        uint64_t boff = lba * m->sector_size, bsize = ocriscv_block_backend_size(m->backend);
        if (boff >= bsize) { memset(buf,0,bytes); }
        else {
            size_t avail = (size_t)((bsize - boff) < bytes ? (bsize - boff) : bytes);
            if (!ocriscv_block_backend_read(m->backend, boff, buf, avail)) { free(buf); ms_set_sense(m,3,0x11,0); return -1; }
            if (avail < bytes) memset(buf + avail, 0, bytes - avail);
        }
        size_t n = bytes; if (n > (size_t)max_len) n = (size_t)max_len; memcpy(out, buf, n); free(buf);
        m->data_in_len = bytes; return (int)bytes;
    }
    if (op == 0x1A || op == 0x5A) { int alloc = op==0x1A ? c[4] : ms_be16(c+7); uint8_t d[20]; memset(d,0,20); if(op==0x1A){d[0]=3;} else {d[0]=0; d[1]=6;} int n=alloc< (op==0x1A?4:8) ? alloc : (op==0x1A?4:8); if(n>max_len)n=max_len; memcpy(out,d,(size_t)n); return n; }
    ms_set_sense(m,5,0x20,0); return -1;
}
static int ms_exec_scsi_out(ocriscv_usb_mass_storage_t *m, const uint8_t *data, size_t len) {
    const uint8_t *c = m->cdb; uint8_t op = c[0];
    if (op == 0x2A || op == 0xAA || op == 0x8A) {
        if (!m->backend) { ms_set_sense(m,2,0x3A,0); return 1; }
        if (ocriscv_block_backend_is_read_only(m->backend)) { ms_set_sense(m,7,0x27,0); return 1; }
        uint64_t lba, blocks;
        if (op == 0x2A) { lba = ms_be32(c+2); blocks = ms_be16(c+7); }
        else if (op == 0xAA) { lba = ms_be32(c+2); blocks = ms_be32(c+6); }
        else { lba = ((uint64_t)ms_be32(c+2)<<32) | ms_be32(c+6); blocks = ms_be32(c+10); }
        uint64_t tb = ms_total_blocks(m);
        if (blocks == 0) return 0;
        if (lba >= tb || blocks > tb - lba || blocks * m->sector_size > len) { ms_set_sense(m,5,0x21,0); return 1; }
        if (!ocriscv_block_backend_write(m->backend, lba * m->sector_size, data, (size_t)(blocks * m->sector_size))) { ms_set_sense(m,3,0x0C,0); return 1; }
        return 0;
    }
    ms_set_sense(m,5,0x20,0); return 1;
}
static bool ms_handle_cbw(ocriscv_usb_mass_storage_t *m, const uint8_t *data, size_t len) {
    if (len != MS_CBW_SIZE || ms_le32(data) != MS_CBW_SIG) return false;
    uint32_t tag = ms_le32(data + 4), expected = ms_le32(data + 8);
    uint8_t flags = data[12], lun = data[13] & 0x0F, cblen = data[14] & 0x1F;
    if (expected > MS_MAX_TRANSFER) { ms_set_sense(m,5,0x24,0); ms_prepare_csw(m, tag, MS_MAX_TRANSFER, 1); m->phase = MS_PHASE_CSW; return false; }
    m->cbw_tag = tag; m->expected_len = expected; m->cdb_len = cblen < 16 ? cblen : 16;
    memset(m->cdb, 0, sizeof(m->cdb)); memcpy(m->cdb, data + 15, m->cdb_len);
    if (lun != 0 || cblen < 1 || cblen > 16) { ms_set_sense(m,5,lun?0x25:0x24,0); ms_prepare_csw(m,tag,expected,1); if (expected==0) m->phase=MS_PHASE_CSW; else if (flags&0x80) { m->data_in_len=0; m->data_in_off=0; m->phase=MS_PHASE_DATA_IN; } else { m->data_out_expected=expected; m->data_out_off=0; m->data_out_skip=true; m->phase=MS_PHASE_DATA_OUT; } return true; }
    if (expected == 0) {
        int status = 0; uint8_t op = m->cdb[0];
        if (op == 0x00 || op == 0x1B || op == 0x1E || op == 0x35 || op == 0x91) {
            if (op == 0x00 && !m->backend) { ms_set_sense(m,2,0x3A,0); status=1; }
            else if ((op == 0x35 || op == 0x91) && m->backend && !ocriscv_block_backend_is_read_only(m->backend)) ocriscv_block_backend_flush(m->backend);
        } else { ms_set_sense(m,5,0x20,0); status=1; }
        ms_prepare_csw(m, tag, 0, (uint8_t)status); m->phase = MS_PHASE_CSW; return true;
    }
    if (flags & 0x80) {
        size_t alloc = expected + 64U;
        uint8_t *buf = (uint8_t *)calloc(1, alloc);
        if (!buf) { ms_prepare_csw(m,tag,expected,1); m->data_in=buf; m->data_in_len=0; m->data_in_off=0; m->phase=MS_PHASE_DATA_IN; return true; }
        int n = ms_exec_scsi_in(m, buf, (int)alloc);
        if (n < 0) { free(buf); m->data_in=NULL; m->data_in_len=0; m->data_in_off=0; ms_prepare_csw(m,tag,expected,1); }
        else { size_t bounded = (size_t)n > expected ? expected : (size_t)n; m->data_in=buf; m->data_in_len=bounded; m->data_in_off=0; ms_prepare_csw(m,tag,(uint32_t)(expected - bounded),0); }
        m->phase = MS_PHASE_DATA_IN; return true;
    }
    m->data_out_expected = expected; m->data_out_off = 0; m->data_out_skip = false;
    m->data_out = (uint8_t *)malloc(expected ? expected : 1U);
    if (!m->data_out) { ms_prepare_csw(m,tag,expected,1); m->phase=MS_PHASE_CSW; return true; }
    m->phase = MS_PHASE_DATA_OUT; return true;
}
static void ms_reset_bot(ocriscv_usb_mass_storage_t *m) {
    free(m->data_in); m->data_in=NULL; m->data_in_len=m->data_in_off=0;
    free(m->data_out); m->data_out=NULL; m->data_out_expected=m->data_out_off=0;
    m->phase = MS_PHASE_CBW; m->data_out_skip = false;
}
static bool ms_bulk_out(void *impl, int dci, const uint8_t *data, size_t len) {
    ocriscv_usb_mass_storage_t *m = (ocriscv_usb_mass_storage_t *)impl;
    if (dci != MS_EP_OUT_DCI || !data) return false;
    if (m->phase == MS_PHASE_CBW) return ms_handle_cbw(m, data, len);
    if (m->phase == MS_PHASE_DATA_OUT) {
        size_t remaining = m->data_out_expected - m->data_out_off;
        if (len > remaining) { free(m->data_out); m->data_out=NULL; ms_prepare_csw(m,m->cbw_tag,0,2); m->phase=MS_PHASE_CSW; return false; }
        if (!m->data_out_skip && len > 0 && m->data_out) memcpy(m->data_out + m->data_out_off, data, len);
        m->data_out_off += len;
        if (m->data_out_off >= m->data_out_expected) {
            int status = 1;
            if (!m->data_out_skip) status = ms_exec_scsi_out(m, m->data_out, m->data_out_expected);
            ms_prepare_csw(m, m->cbw_tag, status ? (uint32_t)m->data_out_expected : 0, (uint8_t)status);
            free(m->data_out); m->data_out = NULL; m->phase = MS_PHASE_CSW;
        }
        return true;
    }
    return false;
}
static bool ms_bulk_in_ready(const void *impl, int dci) {
    const ocriscv_usb_mass_storage_t *m = (const ocriscv_usb_mass_storage_t *)impl;
    return dci == MS_EP_IN_DCI && (m->phase == MS_PHASE_DATA_IN || m->phase == MS_PHASE_CSW);
}
static int ms_bulk_in(void *impl, int dci, uint8_t *dst, size_t max_len) {
    ocriscv_usb_mass_storage_t *m = (ocriscv_usb_mass_storage_t *)impl;
    if (dci != MS_EP_IN_DCI || !dst) return -1;
    if (m->phase == MS_PHASE_DATA_IN) {
        size_t avail = m->data_in_len > m->data_in_off ? m->data_in_len - m->data_in_off : 0;
        if (avail == 0) { free(m->data_in); m->data_in=NULL; m->data_in_len=m->data_in_off=0; m->phase=MS_PHASE_CSW; return 0; }
        size_t take = avail < max_len ? avail : max_len;
        memcpy(dst, m->data_in + m->data_in_off, take); m->data_in_off += take;
        if (m->data_in_off >= m->data_in_len) { free(m->data_in); m->data_in=NULL; m->data_in_len=m->data_in_off=0; m->phase=MS_PHASE_CSW; }
        return (int)take;
    }
    if (m->phase == MS_PHASE_CSW) {
        size_t n = MS_CSW_SIZE < max_len ? MS_CSW_SIZE : max_len; memcpy(dst, m->csw, n);
        m->phase = MS_PHASE_CBW; m->completed_commands++;
        return (int)n;
    }
    return -1;
}
static void ms_reset_impl(void *impl, bool clear) {
    ocriscv_usb_mass_storage_t *m = (ocriscv_usb_mass_storage_t *)impl;
    m->address = 0; m->configuration = 0; (void)clear; ms_reset_bot(m); ms_set_sense(m,0,0,0);
}
static void ms_set_addr(void *impl, int address) { ((ocriscv_usb_mass_storage_t *)impl)->address = address; }
static int ms_get_addr(const void *impl) { return ((const ocriscv_usb_mass_storage_t *)impl)->address; }
static int ms_control(void *impl, int bm, int req, int wval, int widx, int wlen, const uint8_t *out, size_t out_len,
                      uint8_t *resp, size_t cap) {
    (void)out; (void)out_len;
    ocriscv_usb_mass_storage_t *m = (ocriscv_usb_mass_storage_t *)impl;
    ms_init_tables();
    int type=(bm>>5)&3, recip=bm&0x1F; bool dirin=(bm&0x80)!=0; uint8_t tmp[64]; int n=-1;
    if (type == 1 && recip == 1 && (widx & 0xFF) == 0) {
        if (dirin && req == 0xFE) { tmp[0]=0; n=ua_truncate(tmp,1,wlen,resp,cap); }
        else if (!dirin && req == 0xFF && wval == 0 && wlen == 0) { ms_reset_bot(m); n=0; }
        return n;
    }
    if (type == 0 && recip == 0) {
        switch (req) {
        case 0x00: if (dirin) { tmp[0]=1; tmp[1]=0; n=ua_truncate(tmp,2,wlen,resp,cap); } break;
        case 0x01: case 0x03: if (!dirin) n = 0; break;
        case 0x05: if (!dirin) { ocriscv_usb_device_set_address(&m->dev, wval); n=0; } break;
        case 0x06: if (dirin) {
            int dtype=(wval>>8)&0xFF, idx=wval&0xFF;
            if (dtype == 1) {
                uint8_t d[18]; memcpy(d, ms_dev_desc, 18); uint8_t pid = m->cdrom ? OCRISCV_USB_MSD_CDROM_PID : OCRISCV_USB_MSD_DISK_PID;
                uint16_t vid = OCRISCV_USB_VID; d[8]=(uint8_t)vid; d[9]=(uint8_t)(vid>>8); d[10]=pid; d[11]=0; n=ua_truncate(d,18,wlen,resp,cap);
            } else if (dtype == 2) n = ua_truncate(m->cdrom ? ms_cfg_cd : ms_cfg_disk, 32, wlen, resp, cap);
            else if (dtype == 6) n = ua_truncate(ms_qual_desc, 10, wlen, resp, cap);
            else if (dtype == 7) n = ua_truncate(m->cdrom ? ms_other_cd : ms_other_disk, 32, wlen, resp, cap);
            else if (dtype == 3) {
                if (idx == 0) n = ua_truncate(ms_str_lang,4,wlen,resp,cap);
                else if (idx == 1) n = ua_truncate(ms_str_mfg, ms_str_mfg[0], wlen, resp, cap);
                else if (idx == 2) n = ua_truncate(m->cdrom ? ms_str_prod_cd : ms_str_prod_disk, (m->cdrom?ms_str_prod_cd:ms_str_prod_disk)[0], wlen, resp, cap);
                else if (idx == 3) n = ua_truncate(ms_str_ser, ms_str_ser[0], wlen, resp, cap);
            }
        } break;
        case 0x08: if (dirin) { tmp[0]=(uint8_t)m->configuration; n=ua_truncate(tmp,1,wlen,resp,cap); } break;
        case 0x09: if (!dirin) { int cfg=wval&0xFF; if (cfg==0||cfg==1) { m->configuration=cfg; ms_reset_bot(m); n=0; } } break;
        default: break;
        }
    } else if (type == 0 && recip == 1) {
        if ((widx & 0xFF) == 0) {
            switch (req) {
            case 0x00: if (dirin) { tmp[0]=tmp[1]=0; n=ua_truncate(tmp,2,wlen,resp,cap); } break;
            case 0x01: case 0x03: if (!dirin) n=0; break;
            case 0x0A: if (dirin) { tmp[0]=0; n=ua_truncate(tmp,1,wlen,resp,cap); } break;
            case 0x0B: if (!dirin && wval == 0) n=0; break;
            default: break;
            }
        }
    } else if (type == 0 && recip == 2) {
        if (req == 0x00 && dirin) { tmp[0]=tmp[1]=0; n=ua_truncate(tmp,2,wlen,resp,cap); }
        else if (req == 0x01 && !dirin && wval == 0) { int ep=widx&0xFF; if (ep==MS_EP_IN_ADDR) ocriscv_usb_device_endpoint_reset(&m->dev, MS_EP_IN_DCI); else if (ep==MS_EP_OUT_ADDR) ocriscv_usb_device_endpoint_reset(&m->dev, MS_EP_OUT_DCI); n=0; }
        else if (req == 0x03 && !dirin && wval == 0) n=0;
    }
    return n;
}
static void ms_ep_reset(void *impl, int dci) {
    ocriscv_usb_mass_storage_t *m = (ocriscv_usb_mass_storage_t *)impl;
    if (dci == MS_EP_IN_DCI && m->phase == MS_PHASE_DATA_IN) { free(m->data_in); m->data_in=NULL; m->data_in_len=m->data_in_off=0; m->phase=MS_PHASE_CSW; }
    else if (dci == MS_EP_OUT_DCI && m->phase == MS_PHASE_DATA_OUT) { free(m->data_out); m->data_out=NULL; m->phase=MS_PHASE_CSW; }
}
static const usb_ops_t k_ms_ops = { .speed = OCRISCV_USB_PORT_SPEED_FULL, .reset = ms_reset_impl, .set_address = ms_set_addr,
    .get_address = ms_get_addr, .control = ms_control, .is_bulk_in_ready = ms_bulk_in_ready, .bulk_out = ms_bulk_out,
    .bulk_in = ms_bulk_in, .endpoint_reset = ms_ep_reset };
ocriscv_usb_mass_storage_t *ocriscv_usb_mass_storage_create(ocriscv_block_backend_t *backend, uint32_t sector_size,
                                                             bool removable, bool cdrom) {
    ocriscv_usb_mass_storage_t *m = (ocriscv_usb_mass_storage_t *)calloc(1, sizeof(*m));
    if (!m) return NULL;
    m->backend = backend; m->sector_size = sector_size ? sector_size : (cdrom ? 2048U : 512U);
    m->removable = removable; m->cdrom = cdrom; m->phase = MS_PHASE_CBW;
    m->dev.ops = &k_ms_ops; m->dev.impl = m;
    return m;
}
void ocriscv_usb_mass_storage_destroy(ocriscv_usb_mass_storage_t *m) {
    if (!m) return;
    ms_reset_bot(m); free(m);
}
ocriscv_usb_device_t *ocriscv_usb_mass_storage_device(ocriscv_usb_mass_storage_t *m) { return m ? &m->dev : NULL; }
uint64_t ocriscv_usb_mass_storage_completed_commands(const ocriscv_usb_mass_storage_t *m) { return m ? m->completed_commands : 0ULL; }

/* ---------------- USB HID boot keyboard / absolute tablet ---------------- */
#define HID_MAX_REPORTS 64
#define HID_REPORT_MAX 8
struct ocriscv_usb_hid {
    ocriscv_usb_device_t dev;
    bool tablet;
    int address, configuration, protocol, idle, leds;
    bool remote_wakeup;
    int modifier_mask;
    int pressed_count;
    uint8_t pressed[6];
    int buttons, abs_x, abs_y;
    uint8_t reports[HID_MAX_REPORTS][HID_REPORT_MAX];
    uint8_t report_len[HID_MAX_REPORTS];
    int rq_head, rq_count;
    uint64_t completed_reports, control_transfers;
};
static const uint8_t hid_kbd_report_desc[64] = {
    0x05,0x01, 0x09,0x06, 0xA1,0x01, 0x75,0x01, 0x95,0x08, 0x05,0x07, 0x19,0xE0, 0x29,0xE7,
    0x15,0x00, 0x25,0x01, 0x81,0x02, 0x95,0x01, 0x75,0x08, 0x81,0x01, 0x95,0x05, 0x75,0x01,
    0x05,0x08, 0x19,0x01, 0x29,0x05, 0x91,0x02, 0x95,0x01, 0x75,0x03, 0x91,0x01, 0x95,0x06,
    0x75,0x08, 0x15,0x00, 0x26,0xFF,0x00, 0x05,0x07, 0x19,0x00, 0x29,0xFF, 0x81,0x00, 0xC0
};
static const uint8_t hid_tablet_report_desc[74] = {
    0x05,0x01, 0x09,0x02, 0xA1,0x01, 0x09,0x01, 0xA1,0x00, 0x05,0x09, 0x19,0x01, 0x29,0x05,
    0x15,0x00, 0x25,0x01, 0x95,0x05, 0x75,0x01, 0x81,0x02, 0x95,0x01, 0x75,0x03, 0x81,0x01,
    0x05,0x01, 0x09,0x30, 0x09,0x31, 0x15,0x00, 0x26,0xFF,0x7F, 0x35,0x00, 0x46,0xFF,0x7F,
    0x75,0x10, 0x95,0x02, 0x81,0x02, 0x05,0x01, 0x09,0x38, 0x15,0x81, 0x25,0x7F, 0x35,0x00,
    0x45,0x00, 0x75,0x08, 0x95,0x01, 0x81,0x06, 0xC0, 0xC0
};
static const uint8_t hid_device_desc_kbd[18] = {18,1,0x00,0x02,0,0,0,64,0x27,0x06,0x01,0x00,0x00,0x01,1,2,3,1};
static const uint8_t hid_device_desc_tab[18] = {18,1,0x00,0x02,0,0,0,64,0x27,0x06,0x02,0x00,0x00,0x01,1,2,3,1};
static int hid_trunc(const uint8_t *src, size_t len, int wlen, uint8_t *out, size_t cap) {
    if (!out || cap == 0) return 0;
    size_t n = len; if (wlen >= 0 && (size_t)wlen < n) n = (size_t)wlen; if (n > cap) n = cap;
    if (n) memcpy(out, src, n); return (int)n;
}
static int hid_config_desc(ocriscv_usb_hid_t *h, uint8_t *out, size_t cap) {
    uint8_t d[34] = {
        9,2,34,0,1,1,0,0xA0,50,
        9,4,0,0,1,3,(uint8_t)(h->tablet ? 0 : 1),(uint8_t)(h->tablet ? 0 : 1),0,
        9,0x21,0x11,0x01,0,1,0x22,(uint8_t)(h->tablet ? 74 : 64),0,
        7,5,0x81,3,8,0,10
    };
    return hid_trunc(d, sizeof(d), 0xFFFF, out, cap);
}
static int hid_string_desc(const char *s, uint8_t *out, size_t cap, int wlen) {
    size_t l = strlen(s); if (l > 126) l = 126;
    uint8_t d[256]; d[0] = (uint8_t)(2 + l * 2); d[1] = 3;
    for (size_t i = 0; i < l; ++i) { d[2 + i*2] = (uint8_t)s[i]; d[2 + i*2 + 1] = 0; }
    return hid_trunc(d, d[0], wlen, out, cap);
}
static void hid_enqueue(ocriscv_usb_hid_t *h, const uint8_t *rep, int len, bool coalesce_move) {
    if (coalesce_move && h->tablet && len == 6 && rep[5] == 0 && h->rq_count > 0) {
        int last = (h->rq_head + h->rq_count - 1) % HID_MAX_REPORTS;
        if (h->report_len[last] == 6 && h->reports[last][5] == 0 && h->reports[last][0] == rep[0]) {
            memcpy(h->reports[last] + 1, rep + 1, 5); return;
        }
    }
    if (h->rq_count >= HID_MAX_REPORTS) { h->rq_head = (h->rq_head + 1) % HID_MAX_REPORTS; h->rq_count--; }
    int idx = (h->rq_head + h->rq_count) % HID_MAX_REPORTS;
    memcpy(h->reports[idx], rep, (size_t)len); h->report_len[idx] = (uint8_t)len; h->rq_count++;
}
static void hid_build_report(const ocriscv_usb_hid_t *h, int wheel, uint8_t *out, int *len) {
    if (h->tablet) {
        int w = wheel < -127 ? -127 : (wheel > 127 ? 127 : wheel);
        out[0] = (uint8_t)(h->buttons & 0x1F);
        out[1] = (uint8_t)(h->abs_x & 0xFF); out[2] = (uint8_t)((h->abs_x >> 8) & 0xFF);
        out[3] = (uint8_t)(h->abs_y & 0xFF); out[4] = (uint8_t)((h->abs_y >> 8) & 0xFF);
        out[5] = (uint8_t)w; *len = 6;
    } else {
        out[0] = (uint8_t)h->modifier_mask; out[1] = 0;
        for (int i = 0; i < 6; ++i) out[2 + i] = h->pressed[i];
        *len = 8;
    }
}
static void hid_reset_impl(void *impl, bool clear) {
    ocriscv_usb_hid_t *h = (ocriscv_usb_hid_t *)impl;
    h->address = 0; h->configuration = 0; h->protocol = 1; h->idle = 0; h->leds = 0; h->remote_wakeup = false;
    h->rq_head = h->rq_count = 0;
    if (clear) { h->modifier_mask = 0; memset(h->pressed, 0, sizeof(h->pressed)); h->pressed_count = 0; h->buttons = 0; }
}
static void hid_set_addr(void *impl, int addr) { ((ocriscv_usb_hid_t *)impl)->address = addr; }
static int hid_get_addr(const void *impl) { return ((const ocriscv_usb_hid_t *)impl)->address; }
static int hid_control(void *impl, int bm, int req, int wval, int widx, int wlen, const uint8_t *out_data, size_t out_len,
                       uint8_t *resp, size_t cap) {
    ocriscv_usb_hid_t *h = (ocriscv_usb_hid_t *)impl;
    h->control_transfers++;
    int type = (bm >> 5) & 3, recip = bm & 0x1F; bool dirin = (bm & 0x80) != 0;
    uint8_t tmp[256]; int n = -1;
    if (type == 0 && recip == 0) {
        switch (req) {
        case 0x00: if (dirin) { tmp[0] = h->remote_wakeup ? 2 : 0; tmp[1] = 0; n = hid_trunc(tmp, 2, wlen, resp, cap); } break;
        case 0x01: if (!dirin && wval == 1) { h->remote_wakeup = false; n = 0; } break;
        case 0x03: if (!dirin && wval == 1) { h->remote_wakeup = true; n = 0; } break;
        case 0x05: if (!dirin) { h->address = wval & 0x7F; n = 0; } break;
        case 0x06: if (dirin) {
            int dt = (wval >> 8) & 0xFF, di = wval & 0xFF;
            if (dt == 1) n = hid_trunc(h->tablet ? hid_device_desc_tab : hid_device_desc_kbd, 18, wlen, resp, cap);
            else if (dt == 2) n = hid_config_desc(h, resp, cap);
            else if (dt == 3) {
                if (di == 0) { tmp[0] = 4; tmp[1] = 3; tmp[2] = 0x09; tmp[3] = 0x04; n = hid_trunc(tmp, 4, wlen, resp, cap); }
                else if (di == 1) n = hid_string_desc("OC-RISCV", resp, cap, wlen);
                else if (di == 2) n = hid_string_desc(h->tablet ? "USB HID Tablet" : "USB HID Keyboard", resp, cap, wlen);
                else if (di == 3) n = hid_string_desc(h->tablet ? "0002" : "0001", resp, cap, wlen);
            }
        } break;
        case 0x08: if (dirin) { tmp[0] = (uint8_t)h->configuration; n = hid_trunc(tmp, 1, wlen, resp, cap); } break;
        case 0x09: if (!dirin) { int cfg = wval & 0xFF; if (cfg == 0 || cfg == 1) { h->configuration = cfg; n = 0; } } break;
        default: break;
        }
    } else if (type == 0 && recip == 1) {
        if ((widx & 0xFF) != 0) return -1;
        switch (req) {
        case 0x00: if (dirin) { tmp[0]=tmp[1]=0; n=hid_trunc(tmp,2,wlen,resp,cap); } break;
        case 0x01: case 0x03: if (!dirin) n = 0; break;
        case 0x06: if (dirin) {
            int dt = (wval >> 8) & 0xFF;
            if (dt == 0x21) { uint8_t cfg[34]; hid_config_desc(h, cfg, sizeof(cfg)); n = hid_trunc(cfg + 18, 9, wlen, resp, cap); }
            else if (dt == 0x22) n = hid_trunc(h->tablet ? hid_tablet_report_desc : hid_kbd_report_desc, h->tablet ? 74 : 64, wlen, resp, cap);
        } break;
        case 0x0A: if (dirin) { tmp[0] = 0; n = hid_trunc(tmp, 1, wlen, resp, cap); } break;
        case 0x0B: if (!dirin && wval == 0) n = 0; break;
        default: break;
        }
    } else if (type == 0 && recip == 2) {
        switch (req) {
        case 0x00: if (dirin) { tmp[0]=tmp[1]=0; n=hid_trunc(tmp,2,wlen,resp,cap); } break;
        case 0x01: case 0x03: if (!dirin && wval == 0) n = 0; break;
        default: break;
        }
    } else if (type == 1 && recip == 1) {
        switch (req) {
        case 0x01: if (dirin) { uint8_t r[8]; int rl=0; hid_build_report(h,0,r,&rl); n=hid_trunc(r,(size_t)rl,wlen,resp,cap); } break;
        case 0x02: if (dirin) { tmp[0]=(uint8_t)h->idle; n=hid_trunc(tmp,1,wlen,resp,cap); } break;
        case 0x03: if (dirin) { tmp[0]=(uint8_t)h->protocol; n=hid_trunc(tmp,1,wlen,resp,cap); } break;
        case 0x09: if (!dirin) { if (!h->tablet && out_data && out_len > 0) h->leds = out_data[0]; n = 0; } break;
        case 0x0A: if (!dirin) { h->idle = (wval >> 8) & 0xFF; n = 0; } break;
        case 0x0B: if (!dirin) { h->protocol = wval & 0xFF; n = 0; } break;
        default: break;
        }
    }
    return n;
}
static bool hid_bulk_in_ready(const void *impl, int dci) { const ocriscv_usb_hid_t *h = (const ocriscv_usb_hid_t *)impl; return dci == OCRISCV_USB_HID_EP1_IN_DCI && h->rq_count > 0; }
static int hid_bulk_in(void *impl, int dci, uint8_t *dst, size_t max_len) {
    ocriscv_usb_hid_t *h = (ocriscv_usb_hid_t *)impl;
    if (dci != OCRISCV_USB_HID_EP1_IN_DCI) return -1;
    if (h->rq_count == 0) return 0;
    int len = h->report_len[h->rq_head];
    if ((size_t)len > max_len) len = (int)max_len;
    memcpy(dst, h->reports[h->rq_head], (size_t)len);
    h->rq_head = (h->rq_head + 1) % HID_MAX_REPORTS; h->rq_count--;
    h->completed_reports++;
    return len;
}
static void hid_ep_reset(void *impl, int dci) { ocriscv_usb_hid_t *h = (ocriscv_usb_hid_t *)impl; if (dci == OCRISCV_USB_HID_EP1_IN_DCI) { h->rq_head = h->rq_count = 0; } }
static const usb_ops_t k_hid_ops = { .speed = OCRISCV_USB_PORT_SPEED_FULL, .reset = hid_reset_impl, .set_address = hid_set_addr,
    .get_address = hid_get_addr, .control = hid_control, .is_bulk_in_ready = hid_bulk_in_ready, .bulk_in = hid_bulk_in,
    .endpoint_reset = hid_ep_reset };
ocriscv_usb_hid_t *ocriscv_usb_hid_create(bool tablet) {
    ocriscv_usb_hid_t *h = (ocriscv_usb_hid_t *)calloc(1, sizeof(*h));
    if (!h) return NULL;
    h->tablet = tablet; h->protocol = 1;
    h->dev.ops = &k_hid_ops; h->dev.impl = h;
    return h;
}
void ocriscv_usb_hid_destroy(ocriscv_usb_hid_t *h) { free(h); }
ocriscv_usb_device_t *ocriscv_usb_hid_device(ocriscv_usb_hid_t *h) { return h ? &h->dev : NULL; }
bool ocriscv_usb_hid_push_key(ocriscv_usb_hid_t *h, int usage, bool pressed) {
    if (!h || h->tablet || usage <= 0 || usage > 0xFF) return false;
    if (usage >= 0xE0 && usage <= 0xE7) {
        int bit = 1 << (usage - 0xE0); int next = pressed ? (h->modifier_mask | bit) : (h->modifier_mask & ~bit);
        if (next == h->modifier_mask) return false;
        h->modifier_mask = next;
    } else if (pressed) {
        for (int i = 0; i < h->pressed_count; ++i) if (h->pressed[i] == usage) return false;
        if (h->pressed_count < 6) h->pressed[h->pressed_count++] = (uint8_t)usage;
        else { memmove(h->pressed, h->pressed + 1, 5); h->pressed[5] = (uint8_t)usage; }
    } else {
        int idx = -1; for (int i = 0; i < h->pressed_count; ++i) if (h->pressed[i] == usage) { idx = i; break; }
        if (idx < 0) return false;
        for (int i = idx; i < h->pressed_count - 1; ++i) h->pressed[i] = h->pressed[i + 1];
        h->pressed[--h->pressed_count] = 0;
    }
    uint8_t r[8]; int rl = 0; hid_build_report(h, 0, r, &rl); hid_enqueue(h, r, rl, false);
    return true;
}
int ocriscv_usb_hid_release_all_keys(ocriscv_usb_hid_t *h) {
    if (!h || h->tablet) return 0;
    int count = h->pressed_count; int mod = h->modifier_mask;
    for (int i = 0; i < 8; ++i) if (mod & (1 << i)) count++;
    if (!count) return 0;
    h->modifier_mask = 0; memset(h->pressed, 0, sizeof(h->pressed)); h->pressed_count = 0;
    uint8_t r[8]; int rl = 0; hid_build_report(h, 0, r, &rl); hid_enqueue(h, r, rl, false);
    return count;
}
bool ocriscv_usb_hid_is_key_pressed(const ocriscv_usb_hid_t *h, int usage) {
    if (!h || h->tablet) return false;
    if (usage >= 0xE0 && usage <= 0xE7) return (h->modifier_mask & (1 << (usage - 0xE0))) != 0;
    for (int i = 0; i < h->pressed_count; ++i) if (h->pressed[i] == usage) return true;
    return false;
}
static int hid_clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
void ocriscv_usb_hid_push_mouse_move(ocriscv_usb_hid_t *h, int nx, int ny) {
    if (!h || !h->tablet) return;
    h->abs_x = hid_clamp(nx, 0, 32767); h->abs_y = hid_clamp(ny, 0, 32767);
    uint8_t r[8]; int rl = 0; hid_build_report(h, 0, r, &rl); hid_enqueue(h, r, rl, true);
}
void ocriscv_usb_hid_push_mouse_pixel(ocriscv_usb_hid_t *h, int px, int py, int w, int hh) {
    if (!h || !h->tablet) return;
    int mx = w > 1 ? w - 1 : 1, my = hh > 1 ? hh - 1 : 1;
    int x = hid_clamp(px, 0, mx), y = hid_clamp(py, 0, my);
    ocriscv_usb_hid_push_mouse_move(h, (int)(((long long)x * 32767) / mx), (int)(((long long)y * 32767) / my));
}
void ocriscv_usb_hid_push_mouse_button(ocriscv_usb_hid_t *h, int button, bool pressed) {
    if (!h || !h->tablet || button < 0 || button > 4) return;
    int bit = 1 << button;
    if (pressed) h->buttons |= bit; else h->buttons &= ~bit;
    uint8_t r[8]; int rl = 0; hid_build_report(h, 0, r, &rl); hid_enqueue(h, r, rl, false);
}
int ocriscv_usb_hid_release_all_buttons(ocriscv_usb_hid_t *h) {
    if (!h || !h->tablet || !(h->buttons & 0x1F)) return 0;
    int held = h->buttons & 0x1F, count = 0; while (held) { count += held & 1; held >>= 1; }
    h->buttons = 0; uint8_t r[8]; int rl = 0; hid_build_report(h, 0, r, &rl); hid_enqueue(h, r, rl, false);
    return count;
}
void ocriscv_usb_hid_push_mouse_wheel(ocriscv_usb_hid_t *h, int delta) {
    if (!h || !h->tablet || delta == 0) return;
    uint8_t r[8]; int rl = 0; hid_build_report(h, delta, r, &rl); hid_enqueue(h, r, rl, false);
}
int ocriscv_usb_hid_keyboard_leds(const ocriscv_usb_hid_t *h) { return h ? h->leds : 0; }
int ocriscv_usb_hid_pending_reports(const ocriscv_usb_hid_t *h) { return h ? h->rq_count : 0; }
int ocriscv_usb_hid_abs_x(const ocriscv_usb_hid_t *h) { return h ? h->abs_x : 0; }
int ocriscv_usb_hid_abs_y(const ocriscv_usb_hid_t *h) { return h ? h->abs_y : 0; }
int ocriscv_usb_hid_buttons(const ocriscv_usb_hid_t *h) { return h ? h->buttons : 0; }
uint64_t ocriscv_usb_hid_completed_reports(const ocriscv_usb_hid_t *h) { return h ? h->completed_reports : 0; }
uint64_t ocriscv_usb_hid_control_transfers(const ocriscv_usb_hid_t *h) { return h ? h->control_transfers : 0; }

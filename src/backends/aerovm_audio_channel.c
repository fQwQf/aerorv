/* Pure-C host audio channel ring/mixer + IMA-ADPCM codec (Opus uses aerovm_opus). */
#include "aerovm.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define AC_RATE 48000U
#define AC_CHANNELS 2U
typedef struct ac_ring { int16_t *data; size_t cap, head, count; bool phase_valid; double phase; } ac_ring_t;
struct aerovm_audio_channel {
    ac_ring_t pb, cap;
    bool pb_active, cap_active, closed;
    uint32_t capacity_frames;
    bool has_bound_host;
    aerovm_audio_host_t bound_host;
};
static void ac_ring_reset(ac_ring_t *r) { r->head = r->count = 0; r->phase = 0.0; r->phase_valid = false; }
static void ac_ring_free(ac_ring_t *r) { free(r->data); r->data = NULL; }
static bool ac_ring_push(ac_ring_t *r, int16_t l, int16_t rr) {
    if (!r->data || r->cap == 0) return false;
    if (r->count == r->cap) { r->head = (r->head + 1U) % r->cap; r->count--; }
    size_t slot = (r->head + r->count) % r->cap;
    r->data[slot * 2U] = l; r->data[slot * 2U + 1U] = rr; r->count++;
    return true;
}
static bool ac_ring_pop(ac_ring_t *r, int16_t *l, int16_t *rr) {
    if (!r->data || r->count == 0) return false;
    *l = r->data[r->head * 2U]; *rr = r->data[r->head * 2U + 1U];
    r->head = (r->head + 1U) % r->cap; r->count--;
    return true;
}
aerovm_audio_channel_t *aerovm_audio_channel_create(uint32_t capacity_frames) {
    if (capacity_frames < 64U) capacity_frames = 64U;
    aerovm_audio_channel_t *ch = (aerovm_audio_channel_t *)calloc(1, sizeof(*ch));
    if (!ch) return NULL;
    ch->pb.cap = ch->cap.cap = capacity_frames;
    ch->pb.data = (int16_t *)calloc((size_t)capacity_frames * 2U, sizeof(int16_t));
    ch->cap.data = (int16_t *)calloc((size_t)capacity_frames * 2U, sizeof(int16_t));
    if (!ch->pb.data || !ch->cap.data) { ac_ring_free(&ch->pb); ac_ring_free(&ch->cap); free(ch); return NULL; }
    ch->capacity_frames = capacity_frames;
    return ch;
}
void aerovm_audio_channel_destroy(aerovm_audio_channel_t *ch) {
    if (!ch) return;
    ac_ring_free(&ch->pb); ac_ring_free(&ch->cap); free(ch);
}
static void ac_flush_bound_playback(aerovm_audio_channel_t *ch) {
    if (!ch || !ch->has_bound_host || !ch->bound_host.write_playback_le) return;
    uint8_t le_buf[256U * 4U];
    while (ch->pb.count > 0U) {
        size_t batch = ch->pb.count < 256U ? ch->pb.count : 256U;
        for (size_t i = 0U; i < batch; ++i) {
            int16_t l = 0, r = 0;
            (void)ac_ring_pop(&ch->pb, &l, &r);
            uint16_t ul = (uint16_t)l, ur = (uint16_t)r;
            le_buf[i * 4U + 0U] = (uint8_t)ul;
            le_buf[i * 4U + 1U] = (uint8_t)(ul >> 8);
            le_buf[i * 4U + 2U] = (uint8_t)ur;
            le_buf[i * 4U + 3U] = (uint8_t)(ur >> 8);
        }
        if (!ch->bound_host.write_playback_le(ch->bound_host.user, le_buf,
                                              batch * 4U, AC_RATE, AC_CHANNELS)) {
            break;
        }
    }
}

static void ac_pull_bound_capture(aerovm_audio_channel_t *ch, size_t need_canon) {
    if (!ch || !ch->has_bound_host || !ch->bound_host.read_capture_le) return;
    if (ch->cap.count >= need_canon || ch->cap.cap == 0U) return;
    size_t free_cap = ch->cap.cap - ch->cap.count;
    size_t missing = need_canon - ch->cap.count;
    if (missing > free_cap) missing = free_cap;
    if (missing == 0U) return;
    uint8_t *raw = (uint8_t *)malloc(missing * 4U);
    if (!raw) return;
    size_t got_bytes = ch->bound_host.read_capture_le(ch->bound_host.user, raw,
                                                      missing * 4U, AC_RATE, AC_CHANNELS);
    size_t got_frames = got_bytes / 4U;
    if (got_frames > missing) got_frames = missing;
    for (size_t i = 0U; i < got_frames; ++i) {
        int16_t l = (int16_t)((uint16_t)raw[i * 4U + 0U] | ((uint16_t)raw[i * 4U + 1U] << 8));
        int16_t r = (int16_t)((uint16_t)raw[i * 4U + 2U] | ((uint16_t)raw[i * 4U + 3U] << 8));
        ac_ring_push(&ch->cap, l, r);
    }
    free(raw);
}

void aerovm_audio_channel_set_stream_active(aerovm_audio_channel_t *ch, bool playback, bool capture) {
    if (!ch) return;
    if (!playback) { ch->pb_active = false; ac_ring_reset(&ch->pb); }
    else ch->pb_active = true;
    if (!capture) { ch->cap_active = false; ac_ring_reset(&ch->cap); }
    else ch->cap_active = true;
    if (ch->has_bound_host && ch->bound_host.set_stream_active) {
        ch->bound_host.set_stream_active(ch->bound_host.user, playback, capture);
    }
}
bool aerovm_audio_channel_is_playback_active(const aerovm_audio_channel_t *ch) { return ch && ch->pb_active; }
bool aerovm_audio_channel_is_capture_active(const aerovm_audio_channel_t *ch) { return ch && ch->cap_active; }
void aerovm_audio_channel_close(aerovm_audio_channel_t *ch) {
    if (!ch) return;
    ch->closed = true; ch->pb_active = false; ch->cap_active = false;
    ac_ring_reset(&ch->pb); ac_ring_reset(&ch->cap);
    if (ch->has_bound_host && ch->bound_host.set_stream_active) {
        ch->bound_host.set_stream_active(ch->bound_host.user, false, false);
    }
}
bool aerovm_audio_channel_is_closed(const aerovm_audio_channel_t *ch) {
    if (!ch || ch->closed) return true;
    if (ch->has_bound_host && ch->bound_host.is_closed) {
        return ch->bound_host.is_closed(ch->bound_host.user);
    }
    return false;
}
void aerovm_audio_channel_reset(aerovm_audio_channel_t *ch) {
    if (!ch) return;
    ac_ring_reset(&ch->pb); ac_ring_reset(&ch->cap);
}
int aerovm_audio_channel_write_playback_frames(aerovm_audio_channel_t *ch, const int16_t *pcm, size_t frames,
                                                 uint32_t sample_rate, uint32_t channels) {
    if (!ch || aerovm_audio_channel_is_closed(ch) || !pcm || frames == 0 ||
        (channels != 1 && channels != 2) || sample_rate == 0) return 0;
    if (!ch->pb_active) {
        ch->pb_active = true;
        if (ch->has_bound_host && ch->bound_host.set_stream_active) {
            ch->bound_host.set_stream_active(ch->bound_host.user, true, ch->cap_active);
        }
    }
    if (sample_rate == AC_RATE) {
        for (size_t i = 0; i < frames; ++i) {
            int16_t l = pcm[i * channels];
            int16_t r = channels == 2 ? pcm[i * channels + 1] : l;
            ac_ring_push(&ch->pb, l, r);
        }
        ac_flush_bound_playback(ch);
        return (int)frames;
    }
    /* Note: for resampled streams, advance pos across all `frames` (end = frames - 1 on single chunk,
     * preserving fractional phase seamlessly across consecutive DMA period callbacks!). */
    double step = (double)sample_rate / (double)AC_RATE;
    double pos = ch->pb.phase_valid ? ch->pb.phase : 0.0;
    if (!ch->pb.phase_valid) { ch->pb.phase_valid = true; pos = 0.0; }
    double limit = (double)frames;
    while (pos < limit) {
        size_t i0 = (size_t)floor(pos);
        size_t i1 = i0 + 1U < frames ? i0 + 1U : i0;
        double frac = pos - (double)i0;
        int16_t l0 = pcm[i0 * channels], l1 = pcm[i1 * channels];
        int16_t r0 = channels == 2 ? pcm[i0 * channels + 1] : l0;
        int16_t r1 = channels == 2 ? pcm[i1 * channels + 1] : l1;
        int16_t l = (int16_t)lround((double)l0 + ((double)l1 - (double)l0) * frac);
        int16_t r = (int16_t)lround((double)r0 + ((double)r1 - (double)r0) * frac);
        ac_ring_push(&ch->pb, l, r);
        pos += step;
    }
    ch->pb.phase = pos - limit;
    ac_flush_bound_playback(ch);
    return (int)frames;
}
int aerovm_audio_channel_write_playback_le(aerovm_audio_channel_t *ch, const void *pcm, size_t bytes,
                                            uint32_t sample_rate, uint32_t channels) {
    if (!ch || !pcm) return 0;
    size_t bps = 2U, bpf = bps * channels;
    if (channels == 0 || bytes < bpf) return 0;
    size_t frames = bytes / bpf;
    int16_t *tmp = (int16_t *)malloc(frames * channels * sizeof(int16_t));
    if (!tmp) return 0;
    const uint8_t *src = (const uint8_t *)pcm;
    for (size_t i = 0; i < frames * channels; ++i) tmp[i] = (int16_t)((uint16_t)src[i*2] | ((uint16_t)src[i*2+1] << 8));
    int r = aerovm_audio_channel_write_playback_frames(ch, tmp, frames, sample_rate, channels);
    free(tmp); return r;
}
size_t aerovm_audio_channel_read_playback_frames(aerovm_audio_channel_t *ch, int16_t *dst_stereo, size_t max_frames) {
    if (!ch || !dst_stereo) return 0;
    size_t n = 0;
    while (n < max_frames) {
        int16_t l, r;
        if (!ac_ring_pop(&ch->pb, &l, &r)) break;
        dst_stereo[n * 2U] = l; dst_stereo[n * 2U + 1U] = r; n++;
    }
    return n;
}
size_t aerovm_audio_channel_available_playback_frames(const aerovm_audio_channel_t *ch) { return ch ? ch->pb.count : 0U; }
int aerovm_audio_channel_push_capture_frames(aerovm_audio_channel_t *ch, const int16_t *pcm, size_t frames, uint32_t channels) {
    if (!ch || ch->closed || !pcm || frames == 0 || (channels != 1 && channels != 2)) return 0;
    ch->cap_active = true;
    for (size_t i = 0; i < frames; ++i) {
        int16_t l = pcm[i * channels];
        int16_t r = channels == 2 ? pcm[i * channels + 1] : l;
        ac_ring_push(&ch->cap, l, r);
    }
    return (int)frames;
}
size_t aerovm_audio_channel_read_capture_frames(aerovm_audio_channel_t *ch, int16_t *dst, size_t frames,
                                                 uint32_t sample_rate, uint32_t channels) {
    if (!ch || !dst || frames == 0 || (channels != 1 && channels != 2) || sample_rate == 0) return 0;
    memset(dst, 0, frames * channels * sizeof(int16_t));
    if (aerovm_audio_channel_is_closed(ch)) return 0;
    if (sample_rate == AC_RATE) {
        ac_pull_bound_capture(ch, frames);
        size_t n = 0;
        for (; n < frames; ++n) {
            int16_t l, r;
            if (!ac_ring_pop(&ch->cap, &l, &r)) break;
            if (channels == 2) { dst[n*2U] = l; dst[n*2U+1U] = r; }
            else dst[n] = (int16_t)(((int32_t)l + (int32_t)r) / 2);
        }
        return n;
    }
    size_t need_canon = (size_t)ceil((double)frames * (double)AC_RATE / (double)sample_rate) + 1U;
    ac_pull_bound_capture(ch, need_canon);
    int16_t *tmp = (int16_t *)malloc(need_canon * 2U * sizeof(int16_t));
    if (!tmp) return 0;
    size_t got = 0;
    while (got < need_canon) {
        int16_t l, r;
        if (!ac_ring_pop(&ch->cap, &l, &r)) break;
        tmp[got*2U] = l; tmp[got*2U+1U] = r; got++;
    }
    if (got == 0) { free(tmp); return 0; }
    for (size_t n = 0; n < frames; ++n) {
        double src_pos = (double)n * (double)AC_RATE / (double)sample_rate;
        size_t i0 = (size_t)floor(src_pos);
        if (i0 >= got) break;
        size_t i1 = i0 + 1 < got ? i0 + 1 : i0;
        double frac = src_pos - (double)i0;
        int16_t l = (int16_t)lround((double)tmp[i0*2U] + ((double)tmp[i1*2U] - (double)tmp[i0*2U]) * frac);
        int16_t r = (int16_t)lround((double)tmp[i0*2U+1U] + ((double)tmp[i1*2U+1U] - (double)tmp[i0*2U+1U]) * frac);
        if (channels == 2) { dst[n*2U] = l; dst[n*2U+1U] = r; }
        else dst[n] = (int16_t)(((int32_t)l + (int32_t)r) / 2);
    }
    free(tmp); return frames;
}
size_t aerovm_audio_channel_read_capture_bytes_le(aerovm_audio_channel_t *ch, void *dst, size_t bytes,
                                                   uint32_t sample_rate, uint32_t channels) {
    if (!ch || !dst || channels == 0) return 0;
    size_t frames = bytes / (2U * channels);
    int16_t *tmp = (int16_t *)malloc(frames * channels * sizeof(int16_t));
    if (!tmp) return 0;
    size_t got = aerovm_audio_channel_read_capture_frames(ch, tmp, frames, sample_rate, channels);
    uint8_t *out = (uint8_t *)dst;
    for (size_t i = 0; i < got * channels; ++i) { out[i*2U] = (uint8_t)tmp[i]; out[i*2U+1U] = (uint8_t)((uint16_t)tmp[i] >> 8); }
    free(tmp); return got * 2U * channels;
}
size_t aerovm_audio_channel_available_capture_frames(const aerovm_audio_channel_t *ch) { return ch ? ch->cap.count : 0U; }
static bool ach_is_closed(void *u) { return aerovm_audio_channel_is_closed((const aerovm_audio_channel_t *)u); }
static bool ach_write(void *u, const void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    return aerovm_audio_channel_write_playback_le((aerovm_audio_channel_t *)u, pcm, bytes, rate, ch) > 0;
}
static size_t ach_read(void *u, void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    return aerovm_audio_channel_read_capture_bytes_le((aerovm_audio_channel_t *)u, pcm, bytes, rate, ch);
}
static void ach_stream(void *u, bool pb, bool cap) { aerovm_audio_channel_set_stream_active((aerovm_audio_channel_t *)u, pb, cap); }
bool aerovm_audio_channel_make_host(aerovm_audio_channel_t *ch, aerovm_audio_host_t *out_host) {
    if (!ch || !out_host) return false;
    memset(out_host, 0, sizeof(*out_host));
    out_host->user = ch; out_host->is_closed = ach_is_closed; out_host->write_playback_le = ach_write;
    out_host->read_capture_le = ach_read; out_host->set_stream_active = ach_stream;
    return true;
}
void aerovm_audio_channel_host_bind(aerovm_audio_channel_t *ch, aerovm_audio_host_t *host) {
    if (!ch) return;
    if (!host || host->user == ch) {
        ch->has_bound_host = false;
        memset(&ch->bound_host, 0, sizeof(ch->bound_host));
        return;
    }
    ch->bound_host = *host;
    ch->has_bound_host = true;
    if ((ch->pb_active || ch->cap_active) && ch->bound_host.set_stream_active) {
        ch->bound_host.set_stream_active(ch->bound_host.user, ch->pb_active, ch->cap_active);
    }
    if (ch->pb.count > 0U) {
        ac_flush_bound_playback(ch);
    }
}

/* ---------------- IMA-ADPCM ---------------- */
static const int k_ima_index[16] = { -1,-1,-1,-1,2,4,6,8,-1,-1,-1,-1,2,4,6,8 };
static const int k_ima_step[89] = {
    7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767
};
int aerovm_ima_adpcm_encoded_size(int samples_per_ch, int channels) {
    if (samples_per_ch <= 0 || (channels != 1 && channels != 2)) return -1;
    int payload = ((samples_per_ch - 1) + 1) / 2;
    return channels * (4 + payload);
}
static int ima_estimate_step(const int16_t *pcm, int offset, int samples, int channels, int ch) {
    if (samples < 2) return 0;
    int look = samples - 1 < 8 ? samples - 1 : 8;
    int maxdiff = 0, prev = pcm[offset + ch];
    for (int i = 1; i <= look; ++i) {
        int cur = pcm[offset + i * channels + ch];
        int d = cur > prev ? cur - prev : prev - cur;
        if (d > maxdiff) maxdiff = d;
        prev = cur;
    }
    int target = maxdiff / 2, lo = 0, hi = 88;
    while (lo < hi) { int mid = (lo + hi) / 2; if (k_ima_step[mid] < target) lo = mid + 1; else hi = mid; }
    return lo;
}
int aerovm_ima_adpcm_encode_frame(const int16_t *pcm, int pcm_offset, int frame_samples_per_ch, int channels,
                                   uint8_t *out, int out_cap) {
    int total = aerovm_ima_adpcm_encoded_size(frame_samples_per_ch, channels);
    if (!pcm || !out || pcm_offset < 0 || total < 0 || out_cap < total) return -1;
    int delta = frame_samples_per_ch - 1, payload_per_ch = (delta + 1) / 2;
    int payload_base = channels * 4;
    for (int ch = 0; ch < channels; ++ch) {
        int predictor = pcm[pcm_offset + ch];
        int step_index = ima_estimate_step(pcm, pcm_offset, frame_samples_per_ch, channels, ch);
        int hp = ch * 4;
        out[hp] = (uint8_t)predictor; out[hp+1] = (uint8_t)((uint16_t)predictor >> 8);
        out[hp+2] = (uint8_t)step_index; out[hp+3] = 0;
        int out_pos = payload_base + ch * payload_per_ch, nibble = 0, packed = 0;
        for (int i = 1; i < frame_samples_per_ch; ++i) {
            int sample = pcm[pcm_offset + i * channels + ch];
            int step = k_ima_step[step_index];
            int diff = sample - predictor, code = 0;
            if (diff < 0) { code = 8; diff = -diff; }
            int vpdiff = step >> 3;
            if (diff >= step) { code |= 4; diff -= step; vpdiff += step; }
            int half = step >> 1; if (diff >= half) { code |= 2; diff -= half; vpdiff += half; }
            int quarter = step >> 2; if (diff >= quarter) { code |= 1; vpdiff += quarter; }
            predictor += (code & 8) ? -vpdiff : vpdiff;
            if (predictor > 32767) predictor = 32767; else if (predictor < -32768) predictor = -32768;
            step_index += k_ima_index[code];
            if (step_index < 0) step_index = 0; else if (step_index > 88) step_index = 88;
            if ((nibble & 1) == 0) packed = code & 0x0F;
            else { out[out_pos++] = (uint8_t)(packed | ((code & 0x0F) << 4)); }
            nibble++;
        }
        if (nibble & 1) out[out_pos] = (uint8_t)packed;
    }
    return total;
}
int aerovm_ima_adpcm_decode_frame(const uint8_t *in, int in_len, int frame_samples_per_ch, int channels,
                                   int16_t *pcm_out, int pcm_capacity) {
    int expected = aerovm_ima_adpcm_encoded_size(frame_samples_per_ch, channels);
    if (!in || !pcm_out || expected < 0 || in_len < expected || pcm_capacity < frame_samples_per_ch * channels) return -1;
    int delta = frame_samples_per_ch - 1, payload_per_ch = (delta + 1) / 2;
    int payload_base = channels * 4;
    for (int ch = 0; ch < channels; ++ch) {
        int hp = ch * 4;
        int predictor = (int16_t)((uint16_t)in[hp] | ((uint16_t)in[hp+1] << 8));
        int step_index = in[hp+2]; if (step_index > 88) step_index = 88;
        pcm_out[ch] = (int16_t)predictor;
        int in_pos = payload_base + ch * payload_per_ch, nibble = 0, cur_byte = 0;
        for (int i = 1; i < frame_samples_per_ch; ++i) {
            int code;
            if ((nibble & 1) == 0) { cur_byte = in[in_pos++]; code = cur_byte & 0x0F; }
            else code = (cur_byte >> 4) & 0x0F;
            nibble++;
            int step = k_ima_step[step_index], vpdiff = step >> 3;
            if (code & 4) vpdiff += step;
            if (code & 2) vpdiff += step >> 1;
            if (code & 1) vpdiff += step >> 2;
            predictor += (code & 8) ? -vpdiff : vpdiff;
            if (predictor > 32767) predictor = 32767; else if (predictor < -32768) predictor = -32768;
            step_index += k_ima_index[code];
            if (step_index < 0) step_index = 0; else if (step_index > 88) step_index = 88;
            pcm_out[i * channels + ch] = (int16_t)predictor;
        }
    }
    return frame_samples_per_ch;
}
int aerovm_ima_adpcm_decode_silence(int16_t *pcm_out, int frame_samples_per_ch, int channels) {
    if (!pcm_out || frame_samples_per_ch <= 0 || (channels != 1 && channels != 2)) return -1;
    memset(pcm_out, 0, (size_t)frame_samples_per_ch * (size_t)channels * sizeof(int16_t));
    return frame_samples_per_ch;
}

/* Pure-C Sound Blaster 16 DSP 4.05 controller (ISA I/O + MMIO bridge + DMA). */
#include "ocriscv_platform_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SB_MIX_ADDR 0x04
#define SB_MIX_DATA 0x05
#define SB_DSP_RESET 0x06
#define SB_DSP_READ 0x0A
#define SB_DSP_WRITE 0x0C
#define SB_DSP_READ_STATUS 0x0E
#define SB_DSP_ACK_16 0x0F
#define SB_MMIO_TX_LO 0x100
#define SB_MMIO_TX_HI 0x104
#define SB_MMIO_TX_LEN 0x108
#define SB_MMIO_TX_POS 0x10C
#define SB_MMIO_RX_LO 0x110
#define SB_MMIO_RX_HI 0x114
#define SB_MMIO_RX_LEN 0x118
#define SB_MMIO_RX_POS 0x11C
#define SB_MMIO_FIFO 0x120
#define SB_MMIO_STATUS 0x124
#define SB_CMD_DAC8 0x10
#define SB_CMD_TIMECONST 0x40
#define SB_CMD_OUT_RATE 0x41
#define SB_CMD_IN_RATE 0x42
#define SB_CMD_HALT8 0xD0
#define SB_CMD_SPK_ON 0xD1
#define SB_CMD_SPK_OFF 0xD3
#define SB_CMD_CONT8 0xD4
#define SB_CMD_HALT16 0xD5
#define SB_CMD_CONT16 0xD6
#define SB_CMD_SPK_STATUS 0xD8
#define SB_CMD_EXIT_AUTO16 0xD9
#define SB_CMD_EXIT_AUTO8 0xDA
#define SB_CMD_DSP_ID 0xE0
#define SB_CMD_DSP_VERSION 0xE1
#define SB_CMD_FORCE_IRQ8 0xF2
#define SB_CMD_FORCE_IRQ16 0xF3
#define SB_MODE_SIGNED 0x10
#define SB_MODE_STEREO 0x20
#define SB_READ_FIFO_CAP 32
#define SB_MAX_POLL_ELAPSED 100000000ULL
#define SB_MIN_RATE 5000
#define SB_MAX_RATE 48000

typedef struct sb_dma {
    bool active, paused, auto_init, is16, signed_pcm;
    int channels, block_samples, remaining_samples;
    uint64_t dma_addr;
    int dma_len;
    uint32_t dma_pos;
    uint64_t last_poll_ns, frac_ns;
} sb_dma_t;
struct ocriscv_sb16 {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    ocriscv_audio_host_t *host;
    ocriscv_audio_clock_fn clock_fn;
    void *clock_user;
    uint8_t mixer[256];
    int mixer_index;
    bool in_reset, speaker_enabled;
    int output_rate, input_rate;
    bool irq8_pending, irq16_pending;
    uint8_t read_fifo[SB_READ_FIFO_CAP];
    int read_head, read_count;
    uint8_t last_read;
    int pending_cmd, pending_need, pending_count;
    uint8_t pending_params[4];
    sb_dma_t tx, rx;
    uint64_t playback_frames, capture_frames;
    bool closed;
};
static int sb_clamp_rate(int r) { if (r < SB_MIN_RATE) return SB_MIN_RATE; if (r > SB_MAX_RATE) return SB_MAX_RATE; return r; }
static uint64_t sb_now(const ocriscv_sb16_t *sb) { return sb->clock_fn ? sb->clock_fn(sb->clock_user) : ocriscv_host_monotonic_ns(); }
static void sb_update_irq(ocriscv_sb16_t *sb) {
    if (sb->plic) ocriscv_plic_set_irq_level(sb->plic, OCRISCV_SB16_IRQ, !sb->closed && (sb->irq8_pending || sb->irq16_pending));
}
static void sb_sync_streams(ocriscv_sb16_t *sb) {
    if (!sb->host || !sb->host->set_stream_active) return;
    bool pb = !sb->closed && sb->tx.active && !sb->tx.paused;
    bool cap = !sb->closed && sb->rx.active && !sb->rx.paused;
    sb->host->set_stream_active(sb->host->user, pb, cap);
}
static void sb_reset_mixer(ocriscv_sb16_t *sb) {
    memset(sb->mixer, 0, sizeof(sb->mixer));
    sb->mixer[0x30] = 0xF8; sb->mixer[0x31] = 0xF8; sb->mixer[0x32] = 0xF8; sb->mixer[0x33] = 0xF8; sb->mixer[0x3A] = 0xF8;
    sb->mixer[0x80] = 0x02; sb->mixer[0x81] = 0x22;
}
static void sb_dma_reset(sb_dma_t *d, bool clear_regs) {
    memset(d, 0, sizeof(*d));
    d->is16 = true; d->signed_pcm = true; d->channels = 1;
    if (!clear_regs) { d->dma_addr = 0; d->dma_len = 0; }
}
static void sb_reset_dsp(ocriscv_sb16_t *sb, bool clear_dma) {
    sb->speaker_enabled = true; sb->output_rate = sb->input_rate = 48000;
    sb->irq8_pending = sb->irq16_pending = false;
    sb->read_head = sb->read_count = 0; sb->pending_cmd = -1; sb->pending_need = sb->pending_count = 0;
    sb_dma_reset(&sb->tx, clear_dma); sb_dma_reset(&sb->rx, clear_dma);
    sb_sync_streams(sb); sb_update_irq(sb);
}
static void sb_push_read(ocriscv_sb16_t *sb, uint8_t b) {
    if (sb->read_count >= SB_READ_FIFO_CAP) return;
    int tail = (sb->read_head + sb->read_count) % SB_READ_FIFO_CAP;
    sb->read_fifo[tail] = b; sb->read_count++;
}
static uint8_t sb_pop_read(ocriscv_sb16_t *sb) {
    if (sb->read_count <= 0) return sb->last_read;
    uint8_t b = sb->read_fifo[sb->read_head];
    sb->read_head = (sb->read_head + 1) % SB_READ_FIFO_CAP; sb->read_count--;
    sb->last_read = b; return b;
}
static double sb_gain_l(const ocriscv_sb16_t *sb) { return (((sb->mixer[0x30] & 0xF8) >> 3) / 31.0) * (((sb->mixer[0x32] & 0xF8) >> 3) / 31.0); }
static double sb_gain_r(const ocriscv_sb16_t *sb) { return (((sb->mixer[0x31] & 0xF8) >> 3) / 31.0) * (((sb->mixer[0x33] & 0xF8) >> 3) / 31.0); }
static double sb_mic_gain(const ocriscv_sb16_t *sb) { return ((sb->mixer[0x3A] & 0xF8) >> 3) / 31.0; }
static int16_t sb_scale(int16_t s, double g) {
    if (g == 1.0) return s;
    if (g <= 0.0) return 0;
    long v = lround((double)s * g);
    if (v > 32767) v = 32767; if (v < -32768) v = -32768;
    return (int16_t)v;
}
static bool sb_host_open(const ocriscv_sb16_t *sb) { return sb->host && (!sb->host->is_closed || !sb->host->is_closed(sb->host->user)); }
static bool sb_dma_start(ocriscv_sb16_t *sb, int cmd, int mode, int len_minus1) {
    bool is16 = (cmd & 0xF0) == 0xB0;
    bool capture = (cmd & 0x08) != 0;
    bool auto_init = (cmd & 0x04) != 0;
    int channels = (mode & SB_MODE_STEREO) ? 2 : 1;
    bool signed_pcm = (mode & SB_MODE_SIGNED) != 0;
    int total = len_minus1 + 1;
    sb_dma_t *d = capture ? &sb->rx : &sb->tx;
    d->is16 = is16; d->auto_init = auto_init; d->signed_pcm = signed_pcm; d->channels = channels;
    d->block_samples = total; d->remaining_samples = total; d->paused = false; d->active = true;
    d->last_poll_ns = sb_now(sb); d->frac_ns = 0;
    sb_sync_streams(sb);
    return false;
}
static bool sb_handle_cmd_params(ocriscv_sb16_t *sb, int cmd, const uint8_t *p) {
    if (cmd == SB_CMD_DSP_ID) { sb_push_read(sb, (uint8_t)(~p[0])); return false; }
    if (cmd == SB_CMD_OUT_RATE) { sb->output_rate = sb_clamp_rate(((int)p[0] << 8) | p[1]); return false; }
    if (cmd == SB_CMD_IN_RATE) { sb->input_rate = sb_clamp_rate(((int)p[0] << 8) | p[1]); return false; }
    if (cmd == SB_CMD_TIMECONST) {
        int denom = 256 - (int)p[0]; if (denom < 1) denom = 1;
        int rate = sb_clamp_rate(1000000 / denom);
        sb->output_rate = sb->input_rate = rate; return false;
    }
    if (cmd == SB_CMD_DAC8) {
        if (sb_host_open(sb) && sb->host->write_playback_le) {
            int16_t raw = (int16_t)(((int)p[0] - 128) << 8);
            double gl = sb->speaker_enabled ? sb_gain_l(sb) : 0.0, gr = sb->speaker_enabled ? sb_gain_r(sb) : 0.0;
            int16_t frame[2] = { sb_scale(raw, gl), sb_scale(raw, gr) };
            uint8_t bytes[4] = { (uint8_t)frame[0], (uint8_t)((uint16_t)frame[0] >> 8), (uint8_t)frame[1], (uint8_t)((uint16_t)frame[1] >> 8) };
            sb->host->write_playback_le(sb->host->user, bytes, 4, (uint32_t)sb->output_rate, 2);
            sb->playback_frames++;
        }
        return false;
    }
    if (cmd >= 0xB0 && cmd <= 0xCF) return sb_dma_start(sb, cmd, p[0], (int)p[1] | ((int)p[2] << 8));
    return false;
}
static bool sb_write_dsp(ocriscv_sb16_t *sb, uint8_t b) {
    if (sb->pending_cmd >= 0) {
        if (sb->pending_count < 4) sb->pending_params[sb->pending_count++] = b;
        if (sb->pending_count < sb->pending_need) return false;
        int cmd = sb->pending_cmd; int need = sb->pending_need; int cnt = sb->pending_count;
        sb->pending_cmd = -1; sb->pending_need = sb->pending_count = 0;
        if (cnt < need) return false;
        return sb_handle_cmd_params(sb, cmd, sb->pending_params);
    }
    int cmd = b;
    if (cmd == SB_CMD_DAC8 || cmd == SB_CMD_TIMECONST || cmd == SB_CMD_DSP_ID) { sb->pending_cmd = cmd; sb->pending_need = 1; sb->pending_count = 0; return false; }
    if (cmd == SB_CMD_OUT_RATE || cmd == SB_CMD_IN_RATE) { sb->pending_cmd = cmd; sb->pending_need = 2; sb->pending_count = 0; return false; }
    if (cmd >= 0xB0 && cmd <= 0xCF) { sb->pending_cmd = cmd; sb->pending_need = 3; sb->pending_count = 0; return false; }
    switch (cmd) {
    case SB_CMD_DSP_VERSION: sb_push_read(sb, 4); sb_push_read(sb, 5); return false;
    case SB_CMD_SPK_ON: sb->speaker_enabled = true; return false;
    case SB_CMD_SPK_OFF: sb->speaker_enabled = false; return false;
    case SB_CMD_SPK_STATUS: sb_push_read(sb, sb->speaker_enabled ? 0xFF : 0x00); return false;
    case SB_CMD_HALT8:
        if (sb->tx.active && !sb->tx.is16) sb->tx.paused = true;
        if (sb->rx.active && !sb->rx.is16) sb->rx.paused = true;
        sb_sync_streams(sb); return false;
    case SB_CMD_CONT8:
        if (sb->tx.active && !sb->tx.is16) { sb->tx.paused = false; sb->tx.last_poll_ns = sb_now(sb); }
        if (sb->rx.active && !sb->rx.is16) { sb->rx.paused = false; sb->rx.last_poll_ns = sb_now(sb); }
        sb_sync_streams(sb); return false;
    case SB_CMD_HALT16:
        if (sb->tx.active && sb->tx.is16) sb->tx.paused = true;
        if (sb->rx.active && sb->rx.is16) sb->rx.paused = true;
        sb_sync_streams(sb); return false;
    case SB_CMD_CONT16:
        if (sb->tx.active && sb->tx.is16) { sb->tx.paused = false; sb->tx.last_poll_ns = sb_now(sb); }
        if (sb->rx.active && sb->rx.is16) { sb->rx.paused = false; sb->rx.last_poll_ns = sb_now(sb); }
        sb_sync_streams(sb); return false;
    case SB_CMD_EXIT_AUTO16: if (sb->tx.is16) sb->tx.auto_init = false; if (sb->rx.is16) sb->rx.auto_init = false; return false;
    case SB_CMD_EXIT_AUTO8: if (!sb->tx.is16) sb->tx.auto_init = false; if (!sb->rx.is16) sb->rx.auto_init = false; return false;
    case SB_CMD_FORCE_IRQ8: sb->irq8_pending = true; return true;
    case SB_CMD_FORCE_IRQ16: sb->irq16_pending = true; return true;
    default: return false;
    }
}
static uint8_t sb_read_mixer(const ocriscv_sb16_t *sb, int idx) {
    if ((idx & 0xFF) == 0x82) return (uint8_t)(0x20 | (sb->irq8_pending ? 1 : 0) | (sb->irq16_pending ? 2 : 0));
    return sb->mixer[idx & 0xFF];
}
static void sb_write_mixer(ocriscv_sb16_t *sb, int idx, uint8_t v) {
    int r = idx & 0xFF;
    if (r == 0) { sb_reset_mixer(sb); return; }
    if (r == 0x82) return;
    sb->mixer[r] = v;
}
static bool sb_read_ring(ocriscv_sb16_t *sb, sb_dma_t *d, uint8_t *dst, size_t len) {
    if (len == 0) return true;
    if (d->dma_len <= 0) {
        uint64_t addr = d->dma_addr + d->dma_pos;
        if (!ocriscv_ram_read(sb->machine, addr, dst, len)) return false;
        d->dma_pos += (uint32_t)len; return true;
    }
    uint32_t ring = (uint32_t)d->dma_len;
    uint32_t pos = d->dma_pos % ring;
    size_t unique = len < ring ? len : ring;
    size_t first = unique < ring - pos ? unique : ring - pos;
    if (!ocriscv_ram_read(sb->machine, d->dma_addr + pos, dst, first)) return false;
    if (unique > first && !ocriscv_ram_read(sb->machine, d->dma_addr, dst + first, unique - first)) return false;
    size_t filled = unique;
    while (filled < len) { size_t cp = filled < len - filled ? filled : len - filled; memcpy(dst + filled, dst, cp); filled += cp; }
    d->dma_pos = (uint32_t)(((uint64_t)pos + len) % ring);
    return true;
}
static bool sb_write_ring(ocriscv_sb16_t *sb, sb_dma_t *d, const uint8_t *src, size_t len) {
    if (len == 0) return true;
    if (d->dma_len <= 0) {
        uint64_t addr = d->dma_addr + d->dma_pos;
        if (!ocriscv_ram_write(sb->machine, addr, src, len)) return false;
        d->dma_pos += (uint32_t)len; return true;
    }
    uint32_t ring = (uint32_t)d->dma_len;
    uint32_t pos = d->dma_pos % ring;
    size_t in_off = 0, wlen = len;
    uint32_t start = pos;
    if (len > ring) { size_t skipped = len - ring; in_off = skipped; wlen = ring; start = (uint32_t)(((uint64_t)pos + skipped) % ring); }
    size_t first = wlen < ring - start ? wlen : ring - start;
    if (!ocriscv_ram_write(sb->machine, d->dma_addr + start, src + in_off, first)) return false;
    if (wlen > first && !ocriscv_ram_write(sb->machine, d->dma_addr, src + in_off + first, wlen - first)) return false;
    d->dma_pos = (uint32_t)(((uint64_t)pos + len) % ring);
    return true;
}
static bool sb_poll_dma(ocriscv_sb16_t *sb, sb_dma_t *d, bool playback, uint64_t now) {
    if (!d->active || d->paused) return false;
    if (d->last_poll_ns == 0) { d->last_poll_ns = now; return false; }
    int64_t elapsed = (int64_t)(now - d->last_poll_ns);
    if (elapsed <= 0) return false;
    if ((uint64_t)elapsed > SB_MAX_POLL_ELAPSED) elapsed = (int64_t)SB_MAX_POLL_ELAPSED;
    d->last_poll_ns = now;
    int rate = playback ? sb->output_rate : sb->input_rate;
    uint64_t scaled = (uint64_t)elapsed * (uint64_t)rate + d->frac_ns;
    int due = (int)(scaled / 1000000000ULL);
    d->frac_ns = scaled % 1000000000ULL;
    if (due <= 0) return false;
    int bytes_per_sample = d->is16 ? 2 : 1;
    bool dirty = false; int guard = 0;
    while (due > 0 && d->active && !d->paused && guard++ < 16) {
        int rem_frames = d->remaining_samples / d->channels; if (rem_frames < 1) rem_frames = 1;
        int chunk_frames = due < rem_frames ? due : rem_frames;
        int chunk_samples = chunk_frames * d->channels;
        if (chunk_samples > d->remaining_samples) chunk_samples = d->remaining_samples;
        if (chunk_samples <= 0) break;
        int actual_frames = chunk_samples / d->channels; if (actual_frames < 1) actual_frames = 1;
        int actual_samples = actual_frames * d->channels;
        size_t actual_bytes = (size_t)actual_samples * (size_t)bytes_per_sample;
        uint8_t *raw = (uint8_t *)malloc(actual_bytes ? actual_bytes : 1U);
        if (!raw) break;
        if (d->dma_addr != 0) {
            if (playback) {
                if (!sb_read_ring(sb, d, raw, actual_bytes)) { d->active = false; free(raw); sb_sync_streams(sb); break; }
                double gl = sb->speaker_enabled ? sb_gain_l(sb) : 0.0, gr = sb->speaker_enabled ? sb_gain_r(sb) : 0.0;
                uint8_t *out = (uint8_t *)malloc((size_t)actual_frames * (size_t)d->channels * 2U + 1U);
                if (out) {
                    size_t p = 0, o = 0;
                    for (int f = 0; f < actual_frames; ++f) {
                        for (int c = 0; c < d->channels; ++c) {
                            int16_t s;
                            if (d->is16) {
                                int rawv = raw[p] | (raw[p+1] << 8); p += 2;
                                s = d->signed_pcm ? (int16_t)rawv : (int16_t)(rawv - 32768);
                            } else {
                                int rv = raw[p++];
                                s = d->signed_pcm ? (int16_t)((int8_t)rv * 256) : (int16_t)((rv - 128) * 256);
                            }
                            s = sb_scale(s, c == 0 ? gl : gr);
                            out[o++] = (uint8_t)s; out[o++] = (uint8_t)((uint16_t)s >> 8);
                        }
                    }
                    if (sb_host_open(sb) && sb->host->write_playback_le)
                        sb->host->write_playback_le(sb->host->user, out, o, (uint32_t)rate, (uint32_t)d->channels);
                    sb->playback_frames += (uint64_t)actual_frames;
                    free(out);
                }
            } else {
                size_t cap = (size_t)actual_frames * (size_t)d->channels * 2U;
                uint8_t *capbuf = (uint8_t *)malloc(cap + 1U);
                if (capbuf) {
                    if (sb_host_open(sb) && sb->host->read_capture_le)
                        sb->host->read_capture_le(sb->host->user, capbuf, cap, (uint32_t)rate, (uint32_t)d->channels);
                    else memset(capbuf, 0, cap);
                    double g = sb_mic_gain(sb);
                    size_t p = 0, o = 0;
                    for (int f = 0; f < actual_frames; ++f) {
                        for (int c = 0; c < d->channels; ++c) {
                            int16_t s = (int16_t)(capbuf[p] | (capbuf[p+1] << 8)); p += 2;
                            s = sb_scale(s, g);
                            if (d->is16) {
                                int outv = d->signed_pcm ? (uint16_t)s : (uint16_t)(s + 32768);
                                raw[o++] = (uint8_t)outv; raw[o++] = (uint8_t)(outv >> 8);
                            } else {
                                int outv = d->signed_pcm ? ((s >> 8) & 0xFF) : (((s >> 8) + 128) & 0xFF);
                                raw[o++] = (uint8_t)outv;
                            }
                        }
                    }
                    if (!sb_write_ring(sb, d, raw, actual_bytes)) { free(capbuf); d->active = false; free(raw); sb_sync_streams(sb); break; }
                    sb->capture_frames += (uint64_t)actual_frames;
                    free(capbuf);
                }
            }
        }
        free(raw);
        d->remaining_samples -= actual_samples; if (d->remaining_samples < 0) d->remaining_samples = 0;
        due -= actual_frames;
        if (d->remaining_samples == 0) {
            if (d->is16) sb->irq16_pending = true; else sb->irq8_pending = true;
            dirty = true;
            if (d->auto_init && d->block_samples > 0) d->remaining_samples = d->block_samples;
            else { d->active = false; sb_sync_streams(sb); break; }
        }
    }
    return dirty;
}
static void sb_direct_fifo_write(ocriscv_sb16_t *sb, uint32_t width, uint64_t value) {
    if (!sb_host_open(sb) || !sb->host->write_playback_le) return;
    double gl = sb->speaker_enabled ? sb_gain_l(sb) : 0.0, gr = sb->speaker_enabled ? sb_gain_r(sb) : 0.0;
    int16_t l, r;
    if (width >= 4) {
        int16_t sl = (int16_t)(value & 0xFFFFULL), sr = (int16_t)((value >> 16) & 0xFFFFULL);
        l = sb_scale(sl, gl); r = sb_scale(sr, gr);
    } else if (width == 2) {
        int16_t s = (int16_t)(value & 0xFFFFULL);
        l = sb_scale(s, gl); r = sb_scale(s, gr);
    } else {
        int16_t s = (int16_t)(((int)(value & 0xFFU) - 128) << 8);
        l = sb_scale(s, gl); r = sb_scale(s, gr);
    }
    uint8_t bytes[4] = { (uint8_t)l, (uint8_t)((uint16_t)l >> 8), (uint8_t)r, (uint8_t)((uint16_t)r >> 8) };
    sb->host->write_playback_le(sb->host->user, bytes, 4, (uint32_t)sb->output_rate, 2);
    sb->playback_frames++;
}
static uint64_t sb_direct_fifo_read(ocriscv_sb16_t *sb, uint32_t width) {
    if (!sb_host_open(sb) || !sb->host->read_capture_le) return 0;
    double g = sb_mic_gain(sb);
    uint8_t buf[4]; memset(buf, 0, sizeof(buf));
    size_t cap = width >= 4 ? 4U : 2U;
    sb->host->read_capture_le(sb->host->user, buf, cap, (uint32_t)sb->input_rate, width >= 4 ? 2U : 1U);
    int16_t l = (int16_t)(buf[0] | (buf[1] << 8));
    if (width >= 4) {
        int16_t r = (int16_t)(buf[2] | (buf[3] << 8));
        l = sb_scale(l, g); r = sb_scale(r, g);
        sb->capture_frames++;
        return (uint64_t)(uint16_t)l | ((uint64_t)(uint16_t)r << 16);
    }
    l = sb_scale(l, g); sb->capture_frames++;
    if (width == 1) return (uint64_t)(((l >> 8) + 128) & 0xFF);
    return (uint64_t)(uint16_t)l;
}
static uint32_t sb_mmio_read(ocriscv_sb16_t *sb, int off, uint32_t width) {
    (void)width;
    switch (off) {
    case SB_MIX_ADDR: return (uint32_t)(sb->mixer_index & 0xFF);
    case SB_MIX_DATA: return sb_read_mixer(sb, sb->mixer_index);
    case SB_DSP_READ: return sb_pop_read(sb);
    case SB_DSP_WRITE: return 0;
    case SB_DSP_READ_STATUS: {
        if (sb->irq8_pending) { sb->irq8_pending = false; sb_update_irq(sb); }
        return sb->read_count > 0 ? 0x80U : 0U;
    }
    case SB_DSP_ACK_16: {
        if (sb->irq16_pending) { sb->irq16_pending = false; sb_update_irq(sb); }
        return 0xFF;
    }
    case SB_MMIO_TX_LO: return (uint32_t)sb->tx.dma_addr;
    case SB_MMIO_TX_HI: return (uint32_t)(sb->tx.dma_addr >> 32);
    case SB_MMIO_TX_LEN: return (uint32_t)sb->tx.dma_len;
    case SB_MMIO_TX_POS: return sb->tx.dma_pos;
    case SB_MMIO_RX_LO: return (uint32_t)sb->rx.dma_addr;
    case SB_MMIO_RX_HI: return (uint32_t)(sb->rx.dma_addr >> 32);
    case SB_MMIO_RX_LEN: return (uint32_t)sb->rx.dma_len;
    case SB_MMIO_RX_POS: return sb->rx.dma_pos;
    case SB_MMIO_FIFO: return (uint32_t)sb_direct_fifo_read(sb, width);
    case SB_MMIO_STATUS: {
        uint32_t st = (uint32_t)(((4 << 8) | 5) << 16);
        if (sb->tx.active && !sb->tx.paused) st |= 1;
        if (sb->rx.active && !sb->rx.paused) st |= 2;
        if (sb->irq8_pending) st |= 4;
        if (sb->irq16_pending) st |= 8;
        if (sb->speaker_enabled) st |= 16;
        return st;
    }
    default: return 0xFF;
    }
}
static void sb_mmio_write(ocriscv_sb16_t *sb, int off, uint32_t width, uint32_t value) {
    if (off >= 0 && off < (int)OCRISCV_SB16_ISA_IO_SIZE) {
        uint8_t b = (uint8_t)value;
        switch (off) {
        case SB_MIX_ADDR: sb->mixer_index = b; break;
        case SB_MIX_DATA: sb_write_mixer(sb, sb->mixer_index, b); break;
        case SB_DSP_RESET:
            if (b & 1U) sb->in_reset = true;
            else if (sb->in_reset) { sb->in_reset = false; sb_reset_dsp(sb, false); sb_push_read(sb, 0xAA); sb_update_irq(sb); }
            break;
        case SB_DSP_WRITE: if (sb_write_dsp(sb, b)) sb_update_irq(sb); break;
        default: break;
        }
        return;
    }
    switch (off) {
    case SB_MMIO_TX_LO: sb->tx.dma_addr = (sb->tx.dma_addr & 0xFFFFFFFF00000000ULL) | value; sb->tx.dma_pos = 0; break;
    case SB_MMIO_TX_HI: sb->tx.dma_addr = (sb->tx.dma_addr & 0xFFFFFFFFULL) | ((uint64_t)value << 32); break;
    case SB_MMIO_TX_LEN: sb->tx.dma_len = (int)value; sb->tx.dma_pos = 0; break;
    case SB_MMIO_RX_LO: sb->rx.dma_addr = (sb->rx.dma_addr & 0xFFFFFFFF00000000ULL) | value; sb->rx.dma_pos = 0; break;
    case SB_MMIO_RX_HI: sb->rx.dma_addr = (sb->rx.dma_addr & 0xFFFFFFFFULL) | ((uint64_t)value << 32); break;
    case SB_MMIO_RX_LEN: sb->rx.dma_len = (int)value; sb->rx.dma_pos = 0; break;
    case SB_MMIO_FIFO: sb_direct_fifo_write(sb, width, value); break;
    default: break;
    }
}
static uint64_t sb_read_op(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_sb16_t *sb = (ocriscv_sb16_t *)ctx;
    if (width == 4U) return sb_mmio_read(sb, (int)off, 4);
    if (width == 8U) return (sb_read_op(ctx, off, 4) & 0xFFFFFFFFULL) | ((sb_read_op(ctx, off + 4, 4) & 0xFFFFFFFFULL) << 32);
    return sb_mmio_read(sb, (int)off, width) & ((1ULL << (width * 8U)) - 1ULL);
}
static void sb_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_sb16_t *sb = (ocriscv_sb16_t *)ctx;
    if (width == 8U) { sb_mmio_write(sb, (int)off, 4, (uint32_t)value); sb_mmio_write(sb, (int)off + 4, 4, (uint32_t)(value >> 32)); return; }
    sb_mmio_write(sb, (int)off, width, (uint32_t)value);
}
static void sb_reset_op(void *ctx) {
    ocriscv_sb16_t *sb = (ocriscv_sb16_t *)ctx;
    sb->in_reset = false; sb->mixer_index = 0; sb_reset_mixer(sb); sb_reset_dsp(sb, true);
    sb->playback_frames = sb->capture_frames = 0; sb_update_irq(sb);
}
static void sb_tick_op(void *ctx, uint64_t now) { (void)now; ocriscv_sb16_poll((ocriscv_sb16_t *)ctx); }
static const ocriscv_device_ops_t k_sb_ops = { .read = sb_read_op, .write = sb_write_op, .reset = sb_reset_op, .tick = sb_tick_op };
static uint64_t sb_legacy_read(void *user, int off, uint32_t width) { return sb_read_op(user, (uint64_t)off, width); }
static void sb_legacy_write(void *user, int off, uint32_t width, uint64_t val) { sb_write_op(user, (uint64_t)off, width, val); }
ocriscv_sb16_t *ocriscv_sb16_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic, ocriscv_audio_host_t *host) {
    ocriscv_sb16_t *sb = (ocriscv_sb16_t *)calloc(1, sizeof(*sb));
    if (!sb) return NULL;
    sb->machine = machine; sb->plic = plic; sb->host = host; sb->pending_cmd = -1;
    sb->dev.ops = &k_sb_ops; sb->dev.ctx = sb; sb->dev.base = OCRISCV_SB16_BASE_ADDR;
    sb->dev.size = 0x1000ULL; sb->dev.name = "sb16";
    sb_reset_mixer(sb); sb_reset_dsp(sb, true);
    return sb;
}
void ocriscv_sb16_destroy(ocriscv_sb16_t *sb) {
    if (!sb) return;
    sb->closed = true; sb_update_irq(sb); free(sb);
}
ocriscv_device_t *ocriscv_sb16_device(ocriscv_sb16_t *sb) { return sb ? &sb->dev : NULL; }
bool ocriscv_sb16_register_legacy_io(ocriscv_sb16_t *sb, ocriscv_pci_bus_t *bus) {
    if (!sb || !bus) return false;
    ocriscv_legacy_io_ops_t ops = { .user = sb, .base_port = OCRISCV_SB16_ISA_IO_BASE, .size = OCRISCV_SB16_ISA_IO_SIZE,
                                   .read = sb_legacy_read, .write = sb_legacy_write };
    return ocriscv_pci_bus_add_legacy_io(bus, &ops);
}
void ocriscv_sb16_set_host(ocriscv_sb16_t *sb, ocriscv_audio_host_t *host) { if (sb) { sb->host = host; sb_sync_streams(sb); } }
void ocriscv_sb16_set_clock(ocriscv_sb16_t *sb, ocriscv_audio_clock_fn fn, void *user) { if (sb) { sb->clock_fn = fn; sb->clock_user = user; } }
void ocriscv_sb16_poll(ocriscv_sb16_t *sb) {
    if (!sb || sb->closed) return;
    uint64_t now = sb_now(sb);
    bool dirty = false;
    if (sb_poll_dma(sb, &sb->tx, true, now)) dirty = true;
    if (sb_poll_dma(sb, &sb->rx, false, now)) dirty = true;
    if (dirty) sb_update_irq(sb);
}
int ocriscv_sb16_output_sample_rate(const ocriscv_sb16_t *sb) { return sb ? sb->output_rate : 0; }
int ocriscv_sb16_input_sample_rate(const ocriscv_sb16_t *sb) { return sb ? sb->input_rate : 0; }
bool ocriscv_sb16_is_speaker_enabled(const ocriscv_sb16_t *sb) { return sb && sb->speaker_enabled; }
bool ocriscv_sb16_is_irq8_pending(const ocriscv_sb16_t *sb) { return sb && sb->irq8_pending; }
bool ocriscv_sb16_is_irq16_pending(const ocriscv_sb16_t *sb) { return sb && sb->irq16_pending; }
uint64_t ocriscv_sb16_playback_frames_processed(const ocriscv_sb16_t *sb) { return sb ? sb->playback_frames : 0; }
uint64_t ocriscv_sb16_capture_frames_processed(const ocriscv_sb16_t *sb) { return sb ? sb->capture_frames : 0; }
bool ocriscv_sb16_has_active_streams(const ocriscv_sb16_t *sb) {
    return sb && !sb->closed && ((sb->tx.active && !sb->tx.paused) || (sb->rx.active && !sb->rx.paused));
}

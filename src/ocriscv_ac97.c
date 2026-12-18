/* Pure-C Intel 82801AA AC'97 PCI audio controller with BDL bus-master DMA. */
#include "ocriscv_platform_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define AC97_MIX_RESET 0x00
#define AC97_MIX_MASTER 0x02
#define AC97_MIX_HEADPHONE 0x04
#define AC97_MIX_MONO 0x06
#define AC97_MIX_PCM_OUT 0x18
#define AC97_MIX_RECORD_SEL 0x1A
#define AC97_MIX_RECORD_GAIN 0x1C
#define AC97_MIX_POWERDOWN 0x26
#define AC97_MIX_EXT_ID 0x28
#define AC97_MIX_EXT_CTRL 0x2A
#define AC97_MIX_DAC_RATE 0x2C
#define AC97_MIX_ADC_RATE 0x32
#define AC97_MIX_VENDOR1 0x7C
#define AC97_MIX_VENDOR2 0x7E
#define AC97_MIX_POWER_READY 0x000F
#define AC97_MIX_EXT_VRA 0x0001
#define AC97_BM_BDBAR 0x00
#define AC97_BM_CIV 0x04
#define AC97_BM_LVI 0x05
#define AC97_BM_SR 0x06
#define AC97_BM_PICB 0x08
#define AC97_BM_PIV 0x0A
#define AC97_BM_CR 0x0B
#define AC97_GLOB_CNT 0x2C
#define AC97_GLOB_STA 0x30
#define AC97_CAS 0x34
#define AC97_SR_DCH 0x0001
#define AC97_SR_CELV 0x0002
#define AC97_SR_LVBCI 0x0004
#define AC97_SR_BCIS 0x0008
#define AC97_SR_FIFOE 0x0010
#define AC97_CR_RPBM 0x01
#define AC97_CR_RR 0x02
#define AC97_CR_LVBIE 0x04
#define AC97_CR_FEIE 0x08
#define AC97_CR_IOCE 0x10
#define AC97_GLOB_CNT_COLD_RESET 0x02
#define AC97_GLOB_STA_PIINT (1U << 5)
#define AC97_GLOB_STA_POINT (1U << 6)
#define AC97_GLOB_STA_MCINT (1U << 7)
#define AC97_GLOB_STA_PCR (1U << 8)
#define AC97_BDL_FLAG_IOC 0x80000000U
#define AC97_BDL_ENTRIES 32
#define AC97_MAX_ELAPSED_NS 100000000ULL
#define AC97_MIN_RATE 8000
#define AC97_MAX_RATE 48000

typedef struct ac97_engine {
    int index;
    int channels;
    bool playback;
    uint64_t bdbar;
    int civ, lvi, sr, picb, piv, cr;
    uint64_t cur_buf_addr;
    int cur_buf_total_samples;
    uint32_t cur_buf_flags;
    int cur_sample_offset;
    bool descriptor_loaded;
    uint64_t last_poll_ns;
    uint64_t frac_ns_acc;
} ac97_engine_t;
struct ocriscv_pci_ac97 {
    ocriscv_pci_device_t *pci;
    ocriscv_pci_bus_t *bus;
    int slot;
    ocriscv_machine_t *machine;
    ocriscv_audio_host_t *host;
    ocriscv_audio_clock_fn clock_fn;
    void *clock_user;
    uint16_t mixer[64];
    ac97_engine_t engines[3];
    uint32_t glob_cnt;
    uint32_t glob_sta;
    uint64_t playback_frames;
    uint64_t capture_frames;
    bool closed;
};
static uint64_t ac97_now(const ocriscv_pci_ac97_t *d) {
    return d->clock_fn ? d->clock_fn(d->clock_user) : ocriscv_host_monotonic_ns();
}
static int ac97_clamp_rate(int r) { if (r < AC97_MIN_RATE) return AC97_MIN_RATE; if (r > AC97_MAX_RATE) return AC97_MAX_RATE; return r; }
static int ac97_playback_rate(const ocriscv_pci_ac97_t *d) { return ac97_clamp_rate(d->mixer[AC97_MIX_DAC_RATE >> 1]); }
static int ac97_capture_rate(const ocriscv_pci_ac97_t *d) { return ac97_clamp_rate(d->mixer[AC97_MIX_ADC_RATE >> 1]); }
static void ac97_reset_mixer(ocriscv_pci_ac97_t *d) {
    memset(d->mixer, 0, sizeof(d->mixer));
    d->mixer[AC97_MIX_MASTER >> 1] = 0;
    d->mixer[AC97_MIX_PCM_OUT >> 1] = 0;
    d->mixer[AC97_MIX_POWERDOWN >> 1] = AC97_MIX_POWER_READY;
    d->mixer[AC97_MIX_EXT_ID >> 1] = AC97_MIX_EXT_VRA;
    d->mixer[AC97_MIX_EXT_CTRL >> 1] = AC97_MIX_EXT_VRA;
    d->mixer[AC97_MIX_DAC_RATE >> 1] = 48000;
    d->mixer[AC97_MIX_ADC_RATE >> 1] = 48000;
    d->mixer[AC97_MIX_VENDOR1 >> 1] = 0x8384;
    d->mixer[AC97_MIX_VENDOR2 >> 1] = 0x7600;
}
static uint16_t ac97_read_mixer_word(const ocriscv_pci_ac97_t *d, int reg) {
    int idx = (reg >> 1) & 0x3F;
    if (reg == AC97_MIX_POWERDOWN) return (uint16_t)((d->mixer[idx] & 0xFF00) | AC97_MIX_POWER_READY);
    if (reg == AC97_MIX_EXT_ID) return AC97_MIX_EXT_VRA;
    if (reg == AC97_MIX_VENDOR1) return 0x8384;
    if (reg == AC97_MIX_VENDOR2) return 0x7600;
    return d->mixer[idx];
}
static void ac97_write_mixer_word(ocriscv_pci_ac97_t *d, int reg, uint16_t v) {
    int idx = (reg >> 1) & 0x3F;
    if (reg == AC97_MIX_RESET) { ac97_reset_mixer(d); return; }
    if (reg == AC97_MIX_EXT_ID || reg == AC97_MIX_VENDOR1 || reg == AC97_MIX_VENDOR2) return;
    if (reg == AC97_MIX_POWERDOWN) { d->mixer[idx] = (uint16_t)((v & 0xFF00) | AC97_MIX_POWER_READY); return; }
    if (reg == AC97_MIX_EXT_CTRL) {
        bool was = (d->mixer[idx] & AC97_MIX_EXT_VRA) != 0;
        bool now = (v & AC97_MIX_EXT_VRA) != 0;
        d->mixer[idx] = v & AC97_MIX_EXT_VRA;
        if (was && !now) { d->mixer[AC97_MIX_DAC_RATE >> 1] = 48000; d->mixer[AC97_MIX_ADC_RATE >> 1] = 48000; }
        return;
    }
    if (reg == AC97_MIX_DAC_RATE || reg == AC97_MIX_ADC_RATE) { d->mixer[idx] = (uint16_t)ac97_clamp_rate(v); return; }
    d->mixer[idx] = v;
}
static bool ac97_stream_active(const ac97_engine_t *e) {
    if ((e->cr & AC97_CR_RPBM) == 0 || (e->sr & AC97_SR_FIFOE) != 0 || e->bdbar == 0) return false;
    return (e->sr & AC97_SR_DCH) == 0 || (e->sr & AC97_SR_CELV) != 0;
}
static bool ac97_has_active_irq(const ac97_engine_t *e) {
    return ((e->sr & AC97_SR_BCIS) && (e->cr & AC97_CR_IOCE)) ||
           ((e->sr & AC97_SR_LVBCI) && (e->cr & AC97_CR_LVBIE)) ||
           ((e->sr & AC97_SR_FIFOE) && (e->cr & AC97_CR_FEIE));
}
static void ac97_sync_streams(ocriscv_pci_ac97_t *d) {
    if (!d->host || !d->host->set_stream_active) return;
    bool pb = !d->closed && ac97_stream_active(&d->engines[1]);
    bool cap = !d->closed && (ac97_stream_active(&d->engines[0]) || ac97_stream_active(&d->engines[2]));
    d->host->set_stream_active(d->host->user, pb, cap);
}
static void ac97_refresh_intx(ocriscv_pci_ac97_t *d) {
    bool irq = !d->closed && (ac97_has_active_irq(&d->engines[0]) || ac97_has_active_irq(&d->engines[1]) || ac97_has_active_irq(&d->engines[2]));
    ocriscv_pci_device_set_intx(d->pci, irq);
}
static uint32_t ac97_glob_sta(const ocriscv_pci_ac97_t *d) {
    uint32_t sta = (d->glob_sta & ~(AC97_GLOB_STA_PIINT | AC97_GLOB_STA_POINT | AC97_GLOB_STA_MCINT)) | AC97_GLOB_STA_PCR;
    if (ac97_has_active_irq(&d->engines[0])) sta |= AC97_GLOB_STA_PIINT;
    if (ac97_has_active_irq(&d->engines[1])) sta |= AC97_GLOB_STA_POINT;
    if (ac97_has_active_irq(&d->engines[2])) sta |= AC97_GLOB_STA_MCINT;
    return sta;
}
static void ac97_engine_reset(ac97_engine_t *e, bool clear_bdbar) {
    if (clear_bdbar) e->bdbar = 0;
    e->civ = e->lvi = e->picb = e->piv = e->cr = 0; e->sr = AC97_SR_DCH;
    e->cur_buf_addr = 0; e->cur_buf_total_samples = 0; e->cur_buf_flags = 0; e->cur_sample_offset = 0;
    e->descriptor_loaded = false; e->last_poll_ns = 0; e->frac_ns_acc = 0;
}
static void ac97_load_bdl(ocriscv_pci_ac97_t *d, ac97_engine_t *e) {
    if (e->bdbar == 0) { e->sr |= AC97_SR_DCH; e->descriptor_loaded = false; ac97_sync_streams(d); return; }
    uint64_t addr = e->bdbar + (uint64_t)(e->civ & 0x1F) * 8U;
    uint8_t raw[8];
    if (!ocriscv_ram_read(d->machine, addr, raw, 8)) { e->sr |= AC97_SR_FIFOE | AC97_SR_DCH; e->descriptor_loaded = false; ac97_sync_streams(d); return; }
    uint32_t buf_addr = (uint32_t)raw[0] | ((uint32_t)raw[1]<<8) | ((uint32_t)raw[2]<<16) | ((uint32_t)raw[3]<<24);
    uint32_t ctl = (uint32_t)raw[4] | ((uint32_t)raw[5]<<8) | ((uint32_t)raw[6]<<16) | ((uint32_t)raw[7]<<24);
    int samples = (int)(ctl & 0xFFFFU);
    e->cur_buf_addr = buf_addr; e->cur_buf_total_samples = samples; e->cur_buf_flags = ctl;
    e->cur_sample_offset = 0; e->picb = samples; e->piv = (e->civ + 1) & 0x1F; e->descriptor_loaded = true;
}
static double ac97_playback_gain(const ocriscv_pci_ac97_t *d, bool right) {
    uint16_t master = d->mixer[AC97_MIX_MASTER >> 1];
    uint16_t pcm = d->mixer[AC97_MIX_PCM_OUT >> 1];
    if ((master & 0x8000) || (pcm & 0x8000)) return 0.0;
    int steps = right ? ((master & 0x1F) + (pcm & 0x1F)) : (((master >> 8) & 0x1F) + ((pcm >> 8) & 0x1F));
    if (steps <= 0) return 1.0;
    return pow(10.0, (-1.5 * (double)steps) / 20.0);
}
static double ac97_record_gain(const ocriscv_pci_ac97_t *d, bool right) {
    uint16_t rec = d->mixer[AC97_MIX_RECORD_GAIN >> 1];
    if (rec & 0x8000) return 0.0;
    int steps = right ? (rec & 0x0F) : ((rec >> 8) & 0x0F);
    if (steps <= 0) return 1.0;
    return pow(10.0, (1.5 * (double)steps) / 20.0);
}
static int16_t ac97_scale(int16_t s, double gain) {
    if (gain == 1.0) return s;
    if (gain <= 0.0) return 0;
    long v = lround((double)s * gain);
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    return (int16_t)v;
}
static bool ac97_finish_bdl(ocriscv_pci_ac97_t *d, ac97_engine_t *e) {
    (void)d;
    bool dirty = false;
    if (e->cur_buf_flags & AC97_BDL_FLAG_IOC) { e->sr |= AC97_SR_BCIS; dirty = true; }
    if (e->civ == e->lvi) {
        e->sr |= AC97_SR_LVBCI | AC97_SR_CELV | AC97_SR_DCH;
        e->descriptor_loaded = false;
        dirty = true;
    } else {
        e->civ = (e->civ + 1) & 0x1F; e->piv = (e->civ + 1) & 0x1F;
        e->descriptor_loaded = false;
        ac97_load_bdl(d, e);
    }
    return dirty;
}
static bool ac97_poll_engine(ocriscv_pci_ac97_t *d, ac97_engine_t *e) {
    if ((e->cr & AC97_CR_RPBM) == 0 || (e->sr & AC97_SR_DCH) != 0) return false;
    uint64_t now = ac97_now(d);
    if (e->last_poll_ns == 0) { e->last_poll_ns = now; return false; }
    int64_t elapsed = (int64_t)(now - e->last_poll_ns);
    if (elapsed <= 0) return false;
    if ((uint64_t)elapsed > AC97_MAX_ELAPSED_NS) elapsed = (int64_t)AC97_MAX_ELAPSED_NS;
    e->last_poll_ns = now;
    int rate = e->playback ? ac97_playback_rate(d) : ac97_capture_rate(d);
    uint64_t scaled = (uint64_t)elapsed * (uint64_t)rate + e->frac_ns_acc;
    int due = (int)(scaled / 1000000000ULL);
    e->frac_ns_acc = scaled % 1000000000ULL;
    if (due <= 0) return false;
    bool dirty = false;
    int guard = 0;
    while (due > 0 && (e->cr & AC97_CR_RPBM) && (e->sr & AC97_SR_DCH) == 0 && guard++ < AC97_BDL_ENTRIES + 4) {
        if (!e->descriptor_loaded) {
            ac97_load_bdl(d, e);
            if (!e->descriptor_loaded) { dirty = true; break; }
        }
        if (e->picb <= 0) { if (ac97_finish_bdl(d, e)) dirty = true; continue; }
        int avail_frames = e->picb / e->channels; if (avail_frames < 1) avail_frames = 1;
        int chunk_frames = due < avail_frames ? due : avail_frames;
        int chunk_samples = chunk_frames * e->channels;
        if (chunk_samples > e->picb) chunk_samples = e->picb;
        if (chunk_samples <= 0) break;
        int actual_frames = chunk_samples / e->channels; if (actual_frames < 1) actual_frames = 1;
        int actual_samples = actual_frames * e->channels;
        int actual_bytes = actual_samples * 2;
        uint64_t phys = e->cur_buf_addr + (uint64_t)e->cur_sample_offset * 2ULL;
        uint8_t *buf = (uint8_t *)malloc((size_t)actual_bytes + 1U);
        if (!buf) break;
        if (e->playback) {
            if (!ocriscv_ram_read(d->machine, phys, buf, (size_t)actual_bytes)) {
                e->sr |= AC97_SR_FIFOE | AC97_SR_DCH; free(buf); ac97_sync_streams(d); dirty = true; break;
            }
            double gl = ac97_playback_gain(d, false), gr = ac97_playback_gain(d, true);
            if (e->channels == 2) {
                for (int f = 0; f < actual_frames; ++f) {
                    int off = f * 4;
                    int16_t l = (int16_t)((uint16_t)buf[off] | ((uint16_t)buf[off+1] << 8));
                    int16_t r = (int16_t)((uint16_t)buf[off+2] | ((uint16_t)buf[off+3] << 8));
                    l = ac97_scale(l, gl); r = ac97_scale(r, gr);
                    buf[off] = (uint8_t)l; buf[off+1] = (uint8_t)((uint16_t)l >> 8);
                    buf[off+2] = (uint8_t)r; buf[off+3] = (uint8_t)((uint16_t)r >> 8);
                }
            } else {
                double g = 0.5 * (gl + gr);
                for (int f = 0; f < actual_frames; ++f) {
                    int off = f * 2;
                    int16_t s = (int16_t)((uint16_t)buf[off] | ((uint16_t)buf[off+1] << 8));
                    s = ac97_scale(s, g);
                    buf[off] = (uint8_t)s; buf[off+1] = (uint8_t)((uint16_t)s >> 8);
                }
            }
            if (d->host && (!d->host->is_closed || !d->host->is_closed(d->host->user)) && d->host->write_playback_le)
                d->host->write_playback_le(d->host->user, buf, (size_t)actual_bytes, (uint32_t)rate, (uint32_t)e->channels);
            d->playback_frames += (uint64_t)actual_frames;
        } else {
            if (d->host && (!d->host->is_closed || !d->host->is_closed(d->host->user)) && d->host->read_capture_le)
                d->host->read_capture_le(d->host->user, buf, (size_t)actual_bytes, (uint32_t)rate, (uint32_t)e->channels);
            else memset(buf, 0, (size_t)actual_bytes);
            double gl = ac97_record_gain(d, false), gr = ac97_record_gain(d, true);
            if (e->channels == 2) {
                for (int f = 0; f < actual_frames; ++f) {
                    int off = f * 4;
                    int16_t l = (int16_t)((uint16_t)buf[off] | ((uint16_t)buf[off+1] << 8));
                    int16_t r = (int16_t)((uint16_t)buf[off+2] | ((uint16_t)buf[off+3] << 8));
                    l = ac97_scale(l, gl); r = ac97_scale(r, gr);
                    buf[off] = (uint8_t)l; buf[off+1] = (uint8_t)((uint16_t)l >> 8);
                    buf[off+2] = (uint8_t)r; buf[off+3] = (uint8_t)((uint16_t)r >> 8);
                }
            } else {
                double g = 0.5 * (gl + gr);
                for (int f = 0; f < actual_frames; ++f) {
                    int off = f * 2;
                    int16_t s = (int16_t)((uint16_t)buf[off] | ((uint16_t)buf[off+1] << 8));
                    s = ac97_scale(s, g);
                    buf[off] = (uint8_t)s; buf[off+1] = (uint8_t)((uint16_t)s >> 8);
                }
            }
            if (!ocriscv_ram_write(d->machine, phys, buf, (size_t)actual_bytes)) {
                e->sr |= AC97_SR_FIFOE | AC97_SR_DCH; free(buf); ac97_sync_streams(d); dirty = true; break;
            }
            d->capture_frames += (uint64_t)actual_frames;
        }
        free(buf);
        e->cur_sample_offset += actual_samples;
        e->picb -= actual_samples; if (e->picb < 0) e->picb = 0;
        due -= actual_frames;
        if (e->picb == 0) { if (ac97_finish_bdl(d, e)) dirty = true; }
    }
    return dirty;
}
static uint64_t ac97_read_engine(const ac97_engine_t *e, int reg, uint32_t width) {
    if (reg == AC97_BM_BDBAR && width == 4) return e->bdbar & 0xFFFFFFFFULL;
    uint64_t res = 0;
    for (uint32_t i = 0; i < width; ++i) {
        int r = reg + (int)i; int b = 0;
        if (r >= AC97_BM_BDBAR && r < AC97_BM_BDBAR + 4) b = (int)((e->bdbar >> ((r - AC97_BM_BDBAR) * 8)) & 0xFF);
        else if (r == AC97_BM_CIV) b = e->civ & 0x1F;
        else if (r == AC97_BM_LVI) b = e->lvi & 0x1F;
        else if (r == AC97_BM_SR) b = e->sr & 0xFF;
        else if (r == AC97_BM_SR + 1) b = (e->sr >> 8) & 0xFF;
        else if (r == AC97_BM_PICB) b = e->picb & 0xFF;
        else if (r == AC97_BM_PICB + 1) b = (e->picb >> 8) & 0xFF;
        else if (r == AC97_BM_PIV) b = e->piv & 0x1F;
        else if (r == AC97_BM_CR) b = e->cr & 0xFF;
        res |= (uint64_t)b << (i * 8U);
    }
    return res;
}
static bool ac97_write_engine(ocriscv_pci_ac97_t *d, ac97_engine_t *e, int reg, uint32_t width, uint64_t value) {
    bool irq = false;
    if (reg == AC97_BM_BDBAR && width == 4) { e->bdbar = value & 0xFFFFFFF8ULL; return false; }
    for (uint32_t i = 0; i < width; ++i) {
        int r = reg + (int)i;
        uint8_t b = (uint8_t)((value >> (i * 8U)) & 0xFFU);
        if (r >= AC97_BM_BDBAR && r < AC97_BM_BDBAR + 4) {
            int sh = (r - AC97_BM_BDBAR) * 8;
            uint64_t mask = 0xFFULL << sh;
            e->bdbar = ((e->bdbar & ~mask) | ((uint64_t)b << sh)) & 0xFFFFFFF8ULL;
        } else if (r == AC97_BM_LVI) {
            int nl = b & 0x1F;
            bool was_halted = (e->cr & AC97_CR_RPBM) && (e->sr & AC97_SR_DCH) && (e->sr & AC97_SR_CELV);
            e->lvi = nl;
            if (was_halted && nl != e->civ) {
                e->civ = (e->civ + 1) & 0x1F; e->piv = (e->civ + 1) & 0x1F;
                e->sr &= ~(AC97_SR_DCH | AC97_SR_CELV); e->descriptor_loaded = false;
                e->last_poll_ns = ac97_now(d); e->frac_ns_acc = 0;
                ac97_load_bdl(d, e); ac97_sync_streams(d); irq = true;
            }
        } else if (r == AC97_BM_SR) {
            e->sr &= ~(b & (AC97_SR_LVBCI | AC97_SR_BCIS | AC97_SR_FIFOE));
            irq = true;
        } else if (r == AC97_BM_CR) {
            if (b & AC97_CR_RR) {
                ac97_engine_reset(e, false); ac97_sync_streams(d); irq = true;
            } else {
                bool was_run = (e->cr & AC97_CR_RPBM) != 0;
                bool now_run = (b & AC97_CR_RPBM) != 0;
                e->cr = b & (AC97_CR_RPBM | AC97_CR_LVBIE | AC97_CR_FEIE | AC97_CR_IOCE);
                if (now_run && !was_run) {
                    if (e->bdbar != 0) {
                        e->sr &= ~(AC97_SR_DCH | AC97_SR_CELV);
                        e->piv = (e->civ + 1) & 0x1F;
                        e->last_poll_ns = ac97_now(d); e->frac_ns_acc = 0;
                        if (!e->descriptor_loaded || e->picb <= 0) ac97_load_bdl(d, e);
                    } else e->sr |= AC97_SR_DCH;
                    ac97_sync_streams(d);
                } else if (!now_run && was_run) { e->sr |= AC97_SR_DCH; ac97_sync_streams(d); }
                irq = true;
            }
        }
    }
    return irq;
}
static uint32_t ac97_nabm_read(ocriscv_pci_ac97_t *d, int offset, uint32_t width) {
    if (offset < 0 || offset + (int)width > (int)OCRISCV_PCI_AC97_BAR_NABM_SIZE) return 0xFFFFFFFFU;
    if (offset < 0x30) return (uint32_t)ac97_read_engine(&d->engines[offset >> 4], offset & 0xF, width);
    if (offset >= AC97_GLOB_CNT && offset < AC97_GLOB_CNT + 4) {
        uint32_t v = d->glob_cnt >> ((offset - AC97_GLOB_CNT) * 8);
        return width >= 4 ? v : v & ((1U << (width * 8U)) - 1U);
    }
    if (offset >= AC97_GLOB_STA && offset < AC97_GLOB_STA + 4) {
        uint32_t v = ac97_glob_sta(d) >> ((offset - AC97_GLOB_STA) * 8);
        return width >= 4 ? v : v & ((1U << (width * 8U)) - 1U);
    }
    return offset == AC97_CAS ? 0U : 0U;
}
static void ac97_nabm_write(ocriscv_pci_ac97_t *d, int offset, uint32_t width, uint64_t value) {
    if (offset < 0 || offset + (int)width > (int)OCRISCV_PCI_AC97_BAR_NABM_SIZE) return;
    bool dirty = false;
    if (offset < 0x30) dirty = ac97_write_engine(d, &d->engines[offset >> 4], offset & 0xF, width, value);
    else if (offset >= AC97_GLOB_CNT && offset < AC97_GLOB_CNT + 4) {
        int sh = (offset - AC97_GLOB_CNT) * 8;
        uint32_t mask = width >= 4 ? 0xFFFFFFFFU : ((1U << (width * 8U)) - 1U);
        uint32_t merged = (d->glob_cnt & ~(mask << sh)) | (((uint32_t)value & mask) << sh);
        if ((merged & AC97_GLOB_CNT_COLD_RESET) == 0) {
            ac97_reset_mixer(d);
            for (int i = 0; i < 3; ++i) ac97_engine_reset(&d->engines[i], true);
            ac97_sync_streams(d); dirty = true;
        }
        merged &= ~(1U << 2); /* warm reset self-clearing */
        d->glob_cnt = merged;
    } else if (offset >= AC97_GLOB_STA && offset < AC97_GLOB_STA + 4) {
        int sh = (offset - AC97_GLOB_STA) * 8;
        uint32_t w = (uint32_t)value << sh;
        d->glob_sta = (d->glob_sta & ~w) | AC97_GLOB_STA_PCR;
        dirty = true;
    }
    if (dirty) ac97_refresh_intx(d);
}
static uint64_t ac97_read_bar(void *ctx, int bar, uint64_t off, uint32_t width) {
    ocriscv_pci_ac97_t *d = (ocriscv_pci_ac97_t *)ctx;
    if (bar == OCRISCV_PCI_AC97_BAR_NAM) {
        int off7 = (int)off & 0x7F;
        if (width == 2 && (off7 & 1) == 0) return ac97_read_mixer_word(d, off7);
        if (width == 4 && (off7 & 1) == 0) {
            uint32_t lo = ac97_read_mixer_word(d, off7), hi = ac97_read_mixer_word(d, (off7 + 2) & 0x7F);
            return lo | (hi << 16);
        }
        uint64_t res = 0;
        for (uint32_t i = 0; i < width; ++i) {
            int bo = (off7 + (int)i) & 0x7F;
            uint16_t w = ac97_read_mixer_word(d, bo & ~1);
            int b = ((bo & 1) == 0) ? (w & 0xFF) : ((w >> 8) & 0xFF);
            res |= (uint64_t)b << (i * 8U);
        }
        return res;
    }
    if (bar == OCRISCV_PCI_AC97_BAR_NABM) return ac97_nabm_read(d, (int)off, width);
    return (1ULL << (width * 8U)) - 1ULL;
}
static void ac97_write_bar(void *ctx, int bar, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_pci_ac97_t *d = (ocriscv_pci_ac97_t *)ctx;
    if (bar == OCRISCV_PCI_AC97_BAR_NAM) {
        int off7 = (int)off & 0x7F;
        if (width == 2 && (off7 & 1) == 0) { ac97_write_mixer_word(d, off7, (uint16_t)value); return; }
        if (width == 4 && (off7 & 1) == 0) {
            ac97_write_mixer_word(d, off7, (uint16_t)value);
            ac97_write_mixer_word(d, (off7 + 2) & 0x7F, (uint16_t)(value >> 16));
            return;
        }
        for (uint32_t i = 0; i < width; ++i) {
            int bo = (off7 + (int)i) & 0x7F, ro = bo & ~1;
            uint16_t cur = ac97_read_mixer_word(d, ro);
            uint8_t b = (uint8_t)((value >> (i * 8U)) & 0xFFU);
            uint16_t next = ((bo & 1) == 0) ? (uint16_t)((cur & 0xFF00) | b) : (uint16_t)((cur & 0x00FF) | ((uint16_t)b << 8));
            ac97_write_mixer_word(d, ro, next);
        }
        return;
    }
    if (bar == OCRISCV_PCI_AC97_BAR_NABM) ac97_nabm_write(d, (int)off, width, value);
}
static void ac97_reset(void *ctx) {
    ocriscv_pci_ac97_t *d = (ocriscv_pci_ac97_t *)ctx;
    ac97_reset_mixer(d); d->glob_cnt = AC97_GLOB_CNT_COLD_RESET; d->glob_sta = AC97_GLOB_STA_PCR;
    for (int i = 0; i < 3; ++i) ac97_engine_reset(&d->engines[i], true);
    d->playback_frames = d->capture_frames = 0;
    ac97_sync_streams(d); ac97_refresh_intx(d);
}
static const ocriscv_pci_device_ops_t k_ac97_ops = { .read_bar = ac97_read_bar, .write_bar = ac97_write_bar, .reset = ac97_reset };
ocriscv_pci_ac97_t *ocriscv_pci_ac97_create(ocriscv_pci_bus_t *bus, int slot, ocriscv_machine_t *machine,
                                             ocriscv_audio_host_t *host) {
    if (!bus || !machine) return NULL;
    ocriscv_pci_ac97_t *d = (ocriscv_pci_ac97_t *)calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->bus = bus; d->slot = slot; d->machine = machine; d->host = host;
    d->pci = ocriscv_pci_device_create(0x8086, 0x2415, 0x01, 0x040100, 0x8086, 0x0000, 1, &k_ac97_ops, d);
    if (!d->pci) { free(d); return NULL; }
    ocriscv_pci_device_define_io_bar(d->pci, 0, 256);
    ocriscv_pci_device_define_io_bar(d->pci, 1, 64);
    if (!ocriscv_pci_bus_attach(bus, slot, d->pci)) { ocriscv_pci_device_destroy(d->pci); free(d); return NULL; }
    d->engines[0].index = 0; d->engines[0].channels = 2; d->engines[0].playback = false;
    d->engines[1].index = 1; d->engines[1].channels = 2; d->engines[1].playback = true;
    d->engines[2].index = 2; d->engines[2].channels = 1; d->engines[2].playback = false;
    ac97_reset(d);
    return d;
}
void ocriscv_pci_ac97_destroy(ocriscv_pci_ac97_t *dev) {
    if (!dev) return;
    dev->closed = true;
    if (dev->bus) ocriscv_pci_bus_detach(dev->bus, dev->slot);
    ocriscv_pci_device_destroy(dev->pci);
    free(dev);
}
ocriscv_pci_device_t *ocriscv_pci_ac97_pci_device(ocriscv_pci_ac97_t *dev) { return dev ? dev->pci : NULL; }
void ocriscv_pci_ac97_set_host(ocriscv_pci_ac97_t *dev, ocriscv_audio_host_t *host) { if (dev) { dev->host = host; ac97_sync_streams(dev); } }
void ocriscv_pci_ac97_set_clock(ocriscv_pci_ac97_t *dev, ocriscv_audio_clock_fn fn, void *user) { if (dev) { dev->clock_fn = fn; dev->clock_user = user; } }
void ocriscv_pci_ac97_poll(ocriscv_pci_ac97_t *dev) {
    if (!dev || dev->closed) return;
    bool dirty = false;
    for (int i = 0; i < 3; ++i) if (ac97_poll_engine(dev, &dev->engines[i])) dirty = true;
    if (dirty) ac97_refresh_intx(dev);
}
int ocriscv_pci_ac97_playback_sample_rate(const ocriscv_pci_ac97_t *dev) { return dev ? ac97_playback_rate(dev) : 0; }
int ocriscv_pci_ac97_capture_sample_rate(const ocriscv_pci_ac97_t *dev) { return dev ? ac97_capture_rate(dev) : 0; }
uint64_t ocriscv_pci_ac97_playback_frames_processed(const ocriscv_pci_ac97_t *dev) { return dev ? dev->playback_frames : 0; }
uint64_t ocriscv_pci_ac97_capture_frames_processed(const ocriscv_pci_ac97_t *dev) { return dev ? dev->capture_frames : 0; }
bool ocriscv_pci_ac97_has_active_streams(const ocriscv_pci_ac97_t *dev) {
    return dev && !dev->closed && (ac97_stream_active(&dev->engines[0]) || ac97_stream_active(&dev->engines[1]) || ac97_stream_active(&dev->engines[2]));
}

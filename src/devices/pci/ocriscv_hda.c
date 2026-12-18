/* Pure-C Intel High Definition Audio PCI controller with codec verbs and stream DMA. */
#include "ocriscv_platform_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define HDA_REG_GCAP 0x00
#define HDA_REG_VMIN 0x02
#define HDA_REG_VMAJ 0x03
#define HDA_REG_OUTPAY 0x04
#define HDA_REG_INPAY 0x06
#define HDA_REG_GCTL 0x08
#define HDA_REG_WAKEEN 0x0C
#define HDA_REG_STATESTS 0x0E
#define HDA_REG_GSTS 0x10
#define HDA_REG_INTCTL 0x20
#define HDA_REG_INTSTS 0x24
#define HDA_REG_WALCLK 0x30
#define HDA_REG_SSYNC 0x38
#define HDA_REG_CORBLBASE 0x40
#define HDA_REG_CORBUBASE 0x44
#define HDA_REG_CORBWP 0x48
#define HDA_REG_CORBRP 0x4A
#define HDA_REG_CORBCTL 0x4C
#define HDA_REG_CORBSTS 0x4D
#define HDA_REG_CORBSIZE 0x4E
#define HDA_REG_RIRBLBASE 0x50
#define HDA_REG_RIRBUBASE 0x54
#define HDA_REG_RIRBWP 0x58
#define HDA_REG_RINTCNT 0x5A
#define HDA_REG_RIRBCTL 0x5C
#define HDA_REG_RIRBSTS 0x5D
#define HDA_REG_RIRBSIZE 0x5E
#define HDA_REG_ICW 0x60
#define HDA_REG_IRR 0x64
#define HDA_REG_ICS 0x68
#define HDA_REG_DPLBASE 0x70
#define HDA_REG_DPUBASE 0x74
#define HDA_NUM_ISS 4
#define HDA_NUM_OSS 4
#define HDA_NUM_STREAMS 8
#define HDA_STREAM_BASE 0x80
#define HDA_STREAM_STRIDE 0x20
#define HDA_SD_CTL 0x00
#define HDA_SD_STS 0x03
#define HDA_SD_LPIB 0x04
#define HDA_SD_CBL 0x08
#define HDA_SD_LVI 0x0C
#define HDA_SD_FIFOS 0x10
#define HDA_SD_FMT 0x12
#define HDA_SD_BDPL 0x18
#define HDA_SD_BDPU 0x1C
#define HDA_GCTL_CRST 1U
#define HDA_GCTL_FCNTRL 2U
#define HDA_GCTL_UNSOL 0x100U
#define HDA_INTCTL_GIE 0x80000000U
#define HDA_INTCTL_CIE 0x40000000U
#define HDA_CORBRP_RST 0x8000U
#define HDA_CORBCTL_RUN 2U
#define HDA_RIRBWP_RST 0x8000U
#define HDA_RIRBCTL_INT 1U
#define HDA_RIRBCTL_DMA 2U
#define HDA_RIRBSTS_RINTFL 1U
#define HDA_RIRBSTS_RIRBOIS 4U
#define HDA_ICS_ICB 1U
#define HDA_ICS_IRV 2U
#define HDA_SD_CTL_SRST 1U
#define HDA_SD_CTL_RUN 2U
#define HDA_SD_CTL_IOCE 4U
#define HDA_SD_CTL_FEIE 8U
#define HDA_SD_CTL_DEIE 16U
#define HDA_SD_STS_BCIS 4U
#define HDA_SD_STS_FIFOE 8U
#define HDA_SD_STS_DESE 16U
#define HDA_SD_STS_FIFORDY 32U
#define HDA_SD_STS_W1C 28U
#define HDA_NID_ROOT 0
#define HDA_NID_AFG 1
#define HDA_NID_DAC 2
#define HDA_NID_SPEAKER 3
#define HDA_NID_ADC 4
#define HDA_NID_MIC 5
#define HDA_CODEC_VENDOR_ID 0x1AF40022U
#define HDA_CODEC_REVISION_ID 0x00100101U
#define HDA_AMP_MAX 0x7F
#define HDA_VERB_GET_PARAM 0xF00
#define HDA_VERB_GET_CONN_LIST 0xF02
#define HDA_VERB_GET_CONN_SEL 0xF01
#define HDA_VERB_SET_CONN_SEL 0x701
#define HDA_VERB_GET_POWER 0xF05
#define HDA_VERB_SET_POWER 0x705
#define HDA_VERB_GET_STREAMID 0xF06
#define HDA_VERB_SET_STREAMID 0x706
#define HDA_VERB_GET_PIN_CTRL 0xF07
#define HDA_VERB_SET_PIN_CTRL 0x707
#define HDA_VERB_GET_PIN_SENSE 0xF09
#define HDA_VERB_GET_CONFIG 0xF1C
#define HDA_VERB_FUNCTION_RESET 0x7FF
#define HDA_MAX_POLL_ELAPSED 100000000ULL
#define HDA_AMP_MAX_GAIN 127

typedef struct hda_stream {
    int index;
    bool output;
    uint32_t ctl;
    uint32_t sts;
    uint32_t lpib, cbl;
    uint32_t lvi;
    uint32_t fmt;
    uint64_t bdl_base;
    uint32_t cur_bdl_index;
    uint64_t cur_entry_addr;
    uint32_t cur_entry_len;
    bool cur_entry_ioc;
    uint32_t cur_entry_offset;
    bool entry_loaded;
    uint64_t last_poll_ns, frac_ns;
} hda_stream_t;
struct ocriscv_pci_hda {
    ocriscv_pci_device_t *pci;
    ocriscv_pci_bus_t *bus;
    int slot;
    ocriscv_machine_t *machine;
    ocriscv_audio_host_t *host;
    ocriscv_audio_clock_fn clock_fn;
    void *clock_user;
    uint32_t gctl, wakeen, statests, gsts, intctl, ssync;
    uint64_t corb_base, rirb_base, dp_base, walclk_origin;
    uint32_t corb_wp, corb_rp, corb_ctl, corb_sts, corb_size;
    uint32_t rirb_wp, rint_cnt, rirb_resp_count, rirb_ctl, rirb_sts, rirb_size;
    uint32_t icw, irr, ics;
    uint32_t afg_ps, dac_ps, adc_ps, dac_fmt, adc_fmt, dac_sid, adc_sid, dac_amp_l, dac_amp_r, adc_amp_l, adc_amp_r, spk_ctrl, mic_ctrl;
    hda_stream_t streams[HDA_NUM_STREAMS];
    uint64_t playback_frames, capture_frames;
    bool closed;
};
static uint64_t hda_now(const ocriscv_pci_hda_t *d) { return d->clock_fn ? d->clock_fn(d->clock_user) : ocriscv_host_monotonic_ns(); }
static int hda_ring_entries(uint32_t size_reg) { int sel = size_reg & 3; return sel == 0 ? 2 : (sel == 1 ? 16 : 256); }
static bool hda_host_open(const ocriscv_pci_hda_t *d) { return d->host && (!d->host->is_closed || !d->host->is_closed(d->host->user)); }
static int hda_format_rate(int fmt) {
    int base = (fmt & (1 << 14)) ? 44100 : 48000;
    int mult = ((fmt >> 11) & 7) + 1, div = ((fmt >> 8) & 7) + 1;
    int r = (base * mult) / div;
    if (r < 8000) r = 8000; if (r > 192000) r = 192000;
    return r;
}
static int hda_format_channels(int fmt) { int ch = (fmt & 0x0F) + 1; return ch <= 1 ? 1 : 2; }
static int hda_format_bytes(int fmt) { int code = (fmt >> 4) & 7; if (code == 0) return 1; if (code == 1) return 2; return 4; }
static bool hda_stream_running(const hda_stream_t *s) {
    return (s->ctl & HDA_SD_CTL_RUN) && !(s->ctl & HDA_SD_CTL_SRST) && s->bdl_base != 0 && s->cbl > 0;
}
static bool hda_stream_irq(const hda_stream_t *s) {
    return ((s->sts & HDA_SD_STS_BCIS) && (s->ctl & HDA_SD_CTL_IOCE)) ||
           ((s->sts & HDA_SD_STS_FIFOE) && (s->ctl & HDA_SD_CTL_FEIE)) ||
           ((s->sts & HDA_SD_STS_DESE) && (s->ctl & HDA_SD_CTL_DEIE));
}
static bool hda_has_active(const ocriscv_pci_hda_t *d) {
    if (d->closed) return false;
    for (int i = 0; i < HDA_NUM_STREAMS; ++i) if (hda_stream_running(&d->streams[i])) return true;
    return false;
}
static void hda_sync_streams(ocriscv_pci_hda_t *d) {
    if (!d->host || !d->host->set_stream_active) return;
    bool pb = false, cap = false;
    if (!d->closed) for (int i = 0; i < HDA_NUM_STREAMS; ++i) if (hda_stream_running(&d->streams[i])) { if (d->streams[i].output) pb = true; else cap = true; }
    d->host->set_stream_active(d->host->user, pb, cap);
}
static void hda_refresh_intx(ocriscv_pci_hda_t *d) {
    bool irq = false;
    if (!d->closed && (d->intctl & HDA_INTCTL_GIE)) {
        bool ctrl = (d->intctl & HDA_INTCTL_CIE) && ((((d->rirb_sts & HDA_RIRBSTS_RINTFL) && (d->rirb_ctl & HDA_RIRBCTL_INT))) ||
            ((d->rirb_sts & HDA_RIRBSTS_RIRBOIS) && (d->rirb_ctl & 4)) || ((d->statests & d->wakeen) != 0));
        bool strm = false;
        for (int i = 0; i < HDA_NUM_STREAMS; ++i) if ((d->intctl & (1U << i)) && hda_stream_irq(&d->streams[i])) strm = true;
        irq = ctrl || strm;
    }
    ocriscv_pci_device_set_intx(d->pci, irq);
}
static void hda_reset_codec(ocriscv_pci_hda_t *d) {
    d->afg_ps = d->dac_ps = d->adc_ps = 0;
    d->dac_fmt = d->adc_fmt = 0x0011;
    d->dac_sid = d->adc_sid = 0x10;
    d->dac_amp_l = d->dac_amp_r = d->adc_amp_l = d->adc_amp_r = HDA_AMP_MAX_GAIN;
    d->spk_ctrl = 0x40; d->mic_ctrl = 0x20;
}
static void hda_stream_reset(hda_stream_t *s) {
    int idx = s->index; bool out = s->output;
    memset(s, 0, sizeof(*s)); s->index = idx; s->output = out; s->fmt = 0x0011;
}
static void hda_reset_controller(ocriscv_pci_hda_t *d, bool clear_gctl) {
    if (clear_gctl) d->gctl = 0;
    d->wakeen = d->statests = d->gsts = d->intctl = d->ssync = 0;
    d->corb_base = d->rirb_base = d->dp_base = 0;
    d->corb_wp = d->corb_rp = d->corb_ctl = d->corb_sts = 0; d->corb_size = 0x42;
    d->rirb_wp = 0; d->rint_cnt = 1; d->rirb_resp_count = d->rirb_ctl = d->rirb_sts = 0; d->rirb_size = 0x42;
    d->icw = d->irr = d->ics = 0;
    hda_reset_codec(d);
    for (int i = 0; i < HDA_NUM_STREAMS; ++i) hda_stream_reset(&d->streams[i]);
    hda_sync_streams(d);
}
static uint32_t hda_exec_verb(const ocriscv_pci_hda_t *d, uint32_t cmd) {
    if (((cmd >> 28) & 0x0F) != 0) return 0;
    int nid = (int)((cmd >> 20) & 0xFF), top4 = (int)((cmd >> 16) & 0x0F);
    if (top4 == 0x2) { return 0; }
    if (top4 == 0xA) { return (nid == HDA_NID_DAC) ? (d->dac_fmt & 0xFFFF) : ((nid == HDA_NID_ADC) ? (d->adc_fmt & 0xFFFF) : 0); }
    if (top4 == 0x3) {
        int payload = (int)(cmd & 0xFFFF);
        bool sl = (payload & (1 << 13)) != 0, sr = (payload & (1 << 12)) != 0;
        int val = payload & 0xFF;
        if (nid == HDA_NID_DAC) { if (sl) ((ocriscv_pci_hda_t *)d)->dac_amp_l = (uint32_t)val; if (sr) ((ocriscv_pci_hda_t *)d)->dac_amp_r = (uint32_t)val; }
        else if (nid == HDA_NID_ADC) { if (sl) ((ocriscv_pci_hda_t *)d)->adc_amp_l = (uint32_t)val; if (sr) ((ocriscv_pci_hda_t *)d)->adc_amp_r = (uint32_t)val; }
        return 0;
    }
    if (top4 == 0xB) {
        int payload = (int)(cmd & 0xFFFF); bool left = (payload & (1 << 13)) != 0;
        if (nid == HDA_NID_DAC) return (left ? d->dac_amp_l : d->dac_amp_r) & 0xFF;
        if (nid == HDA_NID_ADC) return (left ? d->adc_amp_l : d->adc_amp_r) & 0xFF;
        return 0;
    }
    int verb = (int)((cmd >> 8) & 0xFFF), param = (int)(cmd & 0xFF);
    if (verb == HDA_VERB_GET_PARAM) {
        switch (nid) {
        case HDA_NID_ROOT:
            if (param == 0x00) return HDA_CODEC_VENDOR_ID;
            if (param == 0x02) return HDA_CODEC_REVISION_ID;
            if (param == 0x04) return ((uint32_t)HDA_NID_AFG << 16) | 1U;
            return 0;
        case HDA_NID_AFG:
            if (param == 0x04) return ((uint32_t)HDA_NID_DAC << 16) | 4U;
            if (param == 0x05) return 0x00000001U;
            if (param == 0x08) return 0x00010001U;
            if (param == 0x0A || param == 0x0B) return 0x0002007FU;
            if (param == 0x0C) return 0x00000001U;
            if (param == 0x0F) return 0x00000009U;
            if (param == 0x0D || param == 0x12) return 0x80037F7FU;
            return 0;
        case HDA_NID_DAC:
            if (param == 0x09) return 0x0000041DU;
            if (param == 0x0A) return 0x0002007FU;
            if (param == 0x0B) return 1U;
            if (param == 0x12) return 0x80037F7FU;
            return 0;
        case HDA_NID_SPEAKER:
            if (param == 0x09) return 0x00400101U;
            if (param == 0x0C) return 0x00000014U;
            if (param == 0x0E) return 1U;
            return 0;
        case HDA_NID_ADC:
            if (param == 0x09) return 0x0010051BU;
            if (param == 0x0A) return 0x0002007FU;
            if (param == 0x0B) return 1U;
            if (param == 0x0D) return 0x80037F7FU;
            if (param == 0x0E) return 1U;
            return 0;
        case HDA_NID_MIC:
            if (param == 0x09) return 0x00400001U;
            if (param == 0x0C) return 0x00000024U;
            return 0;
        default: return 0;
        }
    }
    if (verb == HDA_VERB_GET_CONN_LIST) {
        if (nid == HDA_NID_SPEAKER && param == 0) return HDA_NID_DAC;
        if (nid == HDA_NID_ADC && param == 0) return HDA_NID_MIC;
        return 0;
    }
    if (verb == HDA_VERB_GET_CONN_SEL || verb == HDA_VERB_SET_CONN_SEL) return 0;
    if (verb == HDA_VERB_GET_POWER) { int ps = nid == HDA_NID_DAC ? (int)d->dac_ps : (nid == HDA_NID_ADC ? (int)d->adc_ps : (int)d->afg_ps); return (ps & 0x0F) | ((ps & 0x0F) << 4); }
    if (verb == HDA_VERB_SET_POWER) {
        uint32_t ps = (uint32_t)param & 0x0F;
        if (nid == HDA_NID_AFG) ((ocriscv_pci_hda_t *)d)->afg_ps = ps;
        else if (nid == HDA_NID_DAC) ((ocriscv_pci_hda_t *)d)->dac_ps = ps;
        else if (nid == HDA_NID_ADC) ((ocriscv_pci_hda_t *)d)->adc_ps = ps;
        return 0;
    }
    if (verb == HDA_VERB_GET_STREAMID) return nid == HDA_NID_DAC ? (d->dac_sid & 0xFF) : (nid == HDA_NID_ADC ? (d->adc_sid & 0xFF) : 0);
    if (verb == HDA_VERB_SET_STREAMID) {
        if (nid == HDA_NID_DAC) ((ocriscv_pci_hda_t *)d)->dac_sid = (uint32_t)param & 0xFF;
        else if (nid == HDA_NID_ADC) ((ocriscv_pci_hda_t *)d)->adc_sid = (uint32_t)param & 0xFF;
        return 0;
    }
    if (verb == HDA_VERB_GET_PIN_CTRL) return nid == HDA_NID_SPEAKER ? (d->spk_ctrl & 0xFF) : (nid == HDA_NID_MIC ? (d->mic_ctrl & 0xFF) : 0);
    if (verb == HDA_VERB_SET_PIN_CTRL) {
        if (nid == HDA_NID_SPEAKER) ((ocriscv_pci_hda_t *)d)->spk_ctrl = (uint32_t)param & 0xFF;
        else if (nid == HDA_NID_MIC) ((ocriscv_pci_hda_t *)d)->mic_ctrl = (uint32_t)param & 0xFF;
        return 0;
    }
    if (verb == HDA_VERB_GET_PIN_SENSE) return (nid == HDA_NID_SPEAKER || nid == HDA_NID_MIC) ? 0x80000000U : 0;
    if (verb == HDA_VERB_GET_CONFIG) return nid == HDA_NID_SPEAKER ? 0x01014010U : (nid == HDA_NID_MIC ? 0x01A19020U : 0);
    if (verb == HDA_VERB_FUNCTION_RESET) { hda_reset_codec((ocriscv_pci_hda_t *)d); return 0; }
    return 0;
}
static bool hda_push_rirb(ocriscv_pci_hda_t *d, uint32_t response) {
    if ((d->rirb_ctl & HDA_RIRBCTL_DMA) == 0 || d->rirb_base == 0) return false;
    int entries = hda_ring_entries(d->rirb_size);
    d->rirb_wp = (d->rirb_wp + 1U) % (uint32_t)entries;
    uint64_t addr = d->rirb_base + (uint64_t)d->rirb_wp * 8U;
    uint8_t raw[8]; memset(raw, 0, sizeof(raw));
    for (int i = 0; i < 4; ++i) raw[i] = (uint8_t)(response >> (i * 8));
    if (!ocriscv_ram_write(d->machine, addr, raw, 8)) { d->rirb_sts |= HDA_RIRBSTS_RIRBOIS; return true; }
    d->rirb_resp_count++;
    uint32_t threshold = d->rint_cnt == 0 ? 256U : d->rint_cnt;
    if (d->rirb_resp_count >= threshold) { d->rirb_resp_count = 0; d->rirb_sts |= HDA_RIRBSTS_RINTFL; return true; }
    return false;
}
static bool hda_drain_corb(ocriscv_pci_hda_t *d) {
    if (d->corb_base == 0 || (d->corb_rp & HDA_CORBRP_RST)) return false;
    int entries = hda_ring_entries(d->corb_size);
    int rp = (int)(d->corb_rp & 0xFF) % entries, wp = (int)(d->corb_wp & 0xFF) % entries;
    bool dirty = false; int guard = 0;
    while (rp != wp && guard++ < entries) {
        rp = (rp + 1) % entries;
        uint64_t addr = d->corb_base + (uint64_t)rp * 4U;
        uint8_t raw[4];
        if (!ocriscv_ram_read(d->machine, addr, raw, 4)) { d->corb_sts |= 1; dirty = true; break; }
        uint32_t verb = (uint32_t)raw[0] | ((uint32_t)raw[1]<<8) | ((uint32_t)raw[2]<<16) | ((uint32_t)raw[3]<<24);
        if (((verb >> 28) & 0x0F) == 0U) {
            uint32_t resp = hda_exec_verb(d, verb);
            if (hda_push_rirb(d, resp)) dirty = true;
        }
    }
    d->corb_rp = (uint32_t)rp; return dirty;
}
static void hda_load_bdl(ocriscv_pci_hda_t *d, hda_stream_t *s) {
    if (s->bdl_base == 0) { s->entry_loaded = false; return; }
    uint64_t addr = s->bdl_base + (uint64_t)s->cur_bdl_index * 16U;
    uint8_t raw[16];
    if (!ocriscv_ram_read(d->machine, addr, raw, 16)) { s->sts |= HDA_SD_STS_DESE; s->ctl &= ~HDA_SD_CTL_RUN; s->entry_loaded = false; hda_sync_streams(d); return; }
    s->cur_entry_addr = (uint64_t)raw[0] | ((uint64_t)raw[1]<<8) | ((uint64_t)raw[2]<<16) | ((uint64_t)raw[3]<<24) |
                        ((uint64_t)raw[4]<<32) | ((uint64_t)raw[5]<<40) | ((uint64_t)raw[6]<<48) | ((uint64_t)raw[7]<<56);
    s->cur_entry_len = (uint32_t)raw[8] | ((uint32_t)raw[9]<<8) | ((uint32_t)raw[10]<<16) | ((uint32_t)raw[11]<<24);
    uint32_t ioc = (uint32_t)raw[12] | ((uint32_t)raw[13]<<8) | ((uint32_t)raw[14]<<16) | ((uint32_t)raw[15]<<24);
    s->cur_entry_ioc = (ioc & 1U) != 0U; s->cur_entry_offset = 0; s->entry_loaded = true;
}
static bool hda_advance_bdl(ocriscv_pci_hda_t *d, hda_stream_t *s) {
    bool dirty = false;
    if (s->cur_entry_ioc) { s->sts |= HDA_SD_STS_BCIS; dirty = true; }
    int entries = (int)(s->lvi & 0xFF) + 1; if (entries < 1) entries = 1;
    s->cur_bdl_index = (s->cur_bdl_index + 1U) % (uint32_t)entries;
    s->entry_loaded = false; hda_load_bdl(d, s);
    return dirty;
}
static double hda_amp_gain(uint32_t amp) {
    if (amp & 0x80U) return 0.0;
    int step = (int)(amp & 0x7F);
    if (step >= HDA_AMP_MAX_GAIN) return 1.0;
    return pow(10.0, (-0.5 * (double)(HDA_AMP_MAX_GAIN - step)) / 20.0);
}
static int16_t hda_scale(int16_t s, double g) {
    if (g == 1.0) return s;
    if (g <= 0.0) return 0;
    long v = lround((double)s * g);
    if (v > 32767) v = 32767; if (v < -32768) v = -32768;
    return (int16_t)v;
}
static void hda_write_dma_pos(ocriscv_pci_hda_t *d, const hda_stream_t *s) {
    if ((d->dp_base & 1ULL) == 0ULL) return;
    uint64_t base = d->dp_base & ~0x7FULL;
    if (base == 0) return;
    uint8_t raw[4] = { (uint8_t)s->lpib, (uint8_t)(s->lpib>>8), (uint8_t)(s->lpib>>16), (uint8_t)(s->lpib>>24) };
    ocriscv_ram_write(d->machine, base + (uint64_t)s->index * 8U, raw, 4);
}
static bool hda_poll_stream(ocriscv_pci_hda_t *d, hda_stream_t *s, uint64_t now) {
    if (!hda_stream_running(s)) return false;
    if (d->ssync & (1U << s->index)) { s->last_poll_ns = now; return false; }
    if (s->last_poll_ns == 0) { s->last_poll_ns = now; return false; }
    int64_t elapsed = (int64_t)(now - s->last_poll_ns);
    if (elapsed <= 0) return false;
    if ((uint64_t)elapsed > HDA_MAX_POLL_ELAPSED) elapsed = (int64_t)HDA_MAX_POLL_ELAPSED;
    s->last_poll_ns = now;
    int rate = hda_format_rate((int)s->fmt), channels = hda_format_channels((int)s->fmt), bps = hda_format_bytes((int)s->fmt);
    int bpf = channels * bps; if (bpf <= 0) return false;
    uint64_t scaled = (uint64_t)elapsed * (uint64_t)rate + s->frac_ns;
    int due = (int)(scaled / 1000000000ULL);
    s->frac_ns = scaled % 1000000000ULL;
    if (due <= 0) return false;
    bool dirty = false; int guard = 0;
    while (due > 0 && hda_stream_running(s) && guard++ < 64) {
        if (!s->entry_loaded) { hda_load_bdl(d, s); if (!s->entry_loaded) { dirty = true; break; } }
        int rem = (int)(s->cur_entry_len - s->cur_entry_offset);
        if (rem < bpf) { if (hda_advance_bdl(d, s)) dirty = true; continue; }
        int avail_frames = rem / bpf;
        int chunk_frames = due < avail_frames ? due : avail_frames;
        int chunk_bytes = chunk_frames * bpf, chunk_samples = chunk_frames * channels;
        uint64_t phys = s->cur_entry_addr + (uint64_t)s->cur_entry_offset;
        uint8_t *raw = (uint8_t *)malloc((size_t)chunk_bytes ? (size_t)chunk_bytes : 1U);
        if (!raw) break;
        if (s->output) {
            if (!ocriscv_ram_read(d->machine, phys, raw, (size_t)chunk_bytes)) {
                s->sts |= HDA_SD_STS_FIFOE; s->ctl &= ~HDA_SD_CTL_RUN; free(raw); hda_sync_streams(d); dirty = true; break;
            }
            double gl = hda_amp_gain(d->dac_amp_l), gr = hda_amp_gain(d->dac_amp_r);
            if ((d->spk_ctrl & 0x40) == 0) gl = gr = 0.0;
            uint8_t *out = (uint8_t *)malloc((size_t)chunk_frames * (size_t)channels * 2U + 1U);
            if (out) {
                size_t o = 0;
                for (int f = 0; f < chunk_frames; ++f) for (int c = 0; c < channels; ++c) {
                    size_t p = (size_t)f * (size_t)bpf + (size_t)c * (size_t)bps;
                    int16_t sm;
                    if (bps == 2) sm = (int16_t)((uint16_t)raw[p] | ((uint16_t)raw[p+1] << 8));
                    else if (bps == 1) sm = (int16_t)(((int)raw[p] - 128) * 256);
                    else { uint32_t u = (uint32_t)raw[p] | ((uint32_t)raw[p+1]<<8) | ((uint32_t)raw[p+2]<<16) | ((uint32_t)raw[p+3]<<24); sm = (int16_t)(u >> 16); }
                    sm = hda_scale(sm, c == 0 ? gl : gr);
                    out[o++] = (uint8_t)sm; out[o++] = (uint8_t)((uint16_t)sm >> 8);
                }
                if (hda_host_open(d) && d->host->write_playback_le) d->host->write_playback_le(d->host->user, out, o, (uint32_t)rate, (uint32_t)channels);
                d->playback_frames += (uint64_t)chunk_frames;
                free(out);
            }
        } else {
            size_t cap = (size_t)chunk_samples * 2U;
            uint8_t *capbuf = (uint8_t *)malloc(cap + 1U);
            if (capbuf) {
                if (hda_host_open(d) && d->host->read_capture_le) d->host->read_capture_le(d->host->user, capbuf, cap, (uint32_t)rate, (uint32_t)channels);
                else memset(capbuf, 0, cap);
                double gl = hda_amp_gain(d->adc_amp_l), gr = hda_amp_gain(d->adc_amp_r);
                if ((d->mic_ctrl & 0x20) == 0) gl = gr = 0.0;
                size_t o = 0;
                for (int f = 0; f < chunk_frames; ++f) for (int c = 0; c < channels; ++c) {
                    size_t p = ((size_t)f * (size_t)channels + (size_t)c) * 2U;
                    int16_t sm = (int16_t)((uint16_t)capbuf[p] | ((uint16_t)capbuf[p+1] << 8));
                    sm = hda_scale(sm, c == 0 ? gl : gr);
                    if (bps == 2) { raw[o++] = (uint8_t)sm; raw[o++] = (uint8_t)((uint16_t)sm >> 8); }
                    else if (bps == 1) raw[o++] = (uint8_t)(((sm >> 8) + 128) & 0xFF);
                    else { int32_t v32 = (int32_t)sm << 16; raw[o++]=(uint8_t)v32; raw[o++]=(uint8_t)(v32>>8); raw[o++]=(uint8_t)(v32>>16); raw[o++]=(uint8_t)((uint32_t)v32>>24); }
                }
                if (!ocriscv_ram_write(d->machine, phys, raw, (size_t)chunk_bytes)) {
                    s->sts |= HDA_SD_STS_FIFOE; s->ctl &= ~HDA_SD_CTL_RUN; free(capbuf); free(raw); hda_sync_streams(d); dirty = true; break;
                }
                d->capture_frames += (uint64_t)chunk_frames;
                free(capbuf);
            }
        }
        free(raw);
        s->cur_entry_offset += (uint32_t)chunk_bytes;
        if (s->cbl > 0) s->lpib = (uint32_t)(((uint64_t)s->lpib + (uint32_t)chunk_bytes) % s->cbl); else s->lpib += (uint32_t)chunk_bytes;
        hda_write_dma_pos(d, s);
        due -= chunk_frames;
        if (s->cur_entry_offset >= s->cur_entry_len) { if (hda_advance_bdl(d, s)) dirty = true; }
    }
    return dirty;
}
static uint32_t hda_read_controller_byte(ocriscv_pci_hda_t *d, int off) {
    switch (off) {
    case HDA_REG_GCAP: return 0x01; case HDA_REG_GCAP+1: return 0x44;
    case HDA_REG_VMIN: return 0; case HDA_REG_VMAJ: return 1;
    case HDA_REG_OUTPAY: return 0x3C; case HDA_REG_OUTPAY+1: return 0;
    case HDA_REG_INPAY: return 0x1D; case HDA_REG_INPAY+1: return 0;
    default: break;
    }
    if (off >= HDA_REG_GCTL && off < HDA_REG_GCTL + 4) return (d->gctl >> ((off - HDA_REG_GCTL) * 8)) & 0xFF;
    if (off >= HDA_REG_WAKEEN && off < HDA_REG_WAKEEN + 2) return (d->wakeen >> ((off - HDA_REG_WAKEEN) * 8)) & 0xFF;
    if (off >= HDA_REG_STATESTS && off < HDA_REG_STATESTS + 2) return (d->statests >> ((off - HDA_REG_STATESTS) * 8)) & 0xFF;
    if (off >= HDA_REG_GSTS && off < HDA_REG_GSTS + 2) return (d->gsts >> ((off - HDA_REG_GSTS) * 8)) & 0xFF;
    if (off >= HDA_REG_INTCTL && off < HDA_REG_INTCTL + 4) return (d->intctl >> ((off - HDA_REG_INTCTL) * 8)) & 0xFF;
    if (off >= HDA_REG_INTSTS && off < HDA_REG_INTSTS + 4) {
        uint32_t sis = 0; for (int i = 0; i < HDA_NUM_STREAMS; ++i) if (d->streams[i].sts & HDA_SD_STS_W1C) sis |= (1U << i);
        bool cis = ((d->rirb_sts & (HDA_RIRBSTS_RINTFL | HDA_RIRBSTS_RIRBOIS)) != 0) || ((d->statests & d->wakeen) != 0) || (d->corb_sts & 1);
        uint32_t sts = sis | (cis ? HDA_INTCTL_CIE : 0U); if (sis || cis) sts |= HDA_INTCTL_GIE;
        return (sts >> ((off - HDA_REG_INTSTS) * 8)) & 0xFF;
    }
    if (off >= HDA_REG_WALCLK && off < HDA_REG_WALCLK + 4) {
        uint64_t now = hda_now(d), elapsed = now >= d->walclk_origin ? now - d->walclk_origin : 0;
        uint32_t ticks = (uint32_t)((elapsed * 24ULL) / 1000ULL);
        return (ticks >> ((off - HDA_REG_WALCLK) * 8)) & 0xFF;
    }
    if (off >= HDA_REG_SSYNC && off < HDA_REG_SSYNC + 4) return (d->ssync >> ((off - HDA_REG_SSYNC) * 8)) & 0xFF;
    if (off >= HDA_REG_CORBLBASE && off < HDA_REG_CORBLBASE + 4) return (uint8_t)(d->corb_base >> ((off - HDA_REG_CORBLBASE) * 8));
    if (off >= HDA_REG_CORBUBASE && off < HDA_REG_CORBUBASE + 4) return (uint8_t)(d->corb_base >> (32 + (off - HDA_REG_CORBUBASE) * 8));
    if (off == HDA_REG_CORBWP) return (uint8_t)(d->corb_wp & 0xFF); if (off == HDA_REG_CORBWP+1) return (uint8_t)((d->corb_wp >> 8) & 0xFF);
    if (off == HDA_REG_CORBRP) return (uint8_t)(d->corb_rp & 0xFF); if (off == HDA_REG_CORBRP+1) return (uint8_t)((d->corb_rp >> 8) & 0xFF);
    if (off == HDA_REG_CORBCTL) return (uint8_t)d->corb_ctl; if (off == HDA_REG_CORBSTS) return (uint8_t)d->corb_sts; if (off == HDA_REG_CORBSIZE) return (uint8_t)d->corb_size;
    if (off >= HDA_REG_RIRBLBASE && off < HDA_REG_RIRBLBASE + 4) return (uint8_t)(d->rirb_base >> ((off - HDA_REG_RIRBLBASE) * 8));
    if (off >= HDA_REG_RIRBUBASE && off < HDA_REG_RIRBUBASE + 4) return (uint8_t)(d->rirb_base >> (32 + (off - HDA_REG_RIRBUBASE) * 8));
    if (off == HDA_REG_RIRBWP) return (uint8_t)(d->rirb_wp & 0xFF); if (off == HDA_REG_RIRBWP+1) return (uint8_t)((d->rirb_wp >> 8) & 0xFF);
    if (off == HDA_REG_RINTCNT) return (uint8_t)(d->rint_cnt & 0xFF); if (off == HDA_REG_RINTCNT+1) return (uint8_t)((d->rint_cnt >> 8) & 0xFF);
    if (off == HDA_REG_RIRBCTL) return (uint8_t)d->rirb_ctl; if (off == HDA_REG_RIRBSTS) return (uint8_t)d->rirb_sts; if (off == HDA_REG_RIRBSIZE) return (uint8_t)d->rirb_size;
    if (off >= HDA_REG_ICW && off < HDA_REG_ICW + 4) return (uint8_t)(d->icw >> ((off - HDA_REG_ICW) * 8));
    if (off >= HDA_REG_IRR && off < HDA_REG_IRR + 4) return (uint8_t)(d->irr >> ((off - HDA_REG_IRR) * 8));
    if (off == HDA_REG_ICS) return (uint8_t)(d->ics & 0xFF); if (off == HDA_REG_ICS+1) return (uint8_t)((d->ics >> 8) & 0xFF);
    if (off >= HDA_REG_DPLBASE && off < HDA_REG_DPLBASE + 4) return (uint8_t)(d->dp_base >> ((off - HDA_REG_DPLBASE) * 8));
    if (off >= HDA_REG_DPUBASE && off < HDA_REG_DPUBASE + 4) return (uint8_t)(d->dp_base >> (32 + (off - HDA_REG_DPUBASE) * 8));
    return 0;
}
static bool hda_write_controller(ocriscv_pci_hda_t *d, int off, uint32_t width, uint64_t value) {
    bool dirty = false;
    if (off == HDA_REG_GCTL && width == 4) {
        uint32_t ng = (uint32_t)value;
        bool was_reset = (d->gctl & HDA_GCTL_CRST) == 0, now_reset = (ng & HDA_GCTL_CRST) == 0;
        d->gctl = ng & (HDA_GCTL_CRST | HDA_GCTL_FCNTRL | HDA_GCTL_UNSOL);
        if (now_reset) { hda_reset_controller(d, false); dirty = true; }
        else if (was_reset) { d->statests = 1; d->walclk_origin = hda_now(d); dirty = true; }
        if (ng & HDA_GCTL_FCNTRL) { d->gsts |= 2; d->gctl &= ~HDA_GCTL_FCNTRL; }
        return dirty;
    }
    if (off == HDA_REG_WAKEEN && width <= 2) { d->wakeen = (uint32_t)value & 0xFFFF; return true; }
    if (off == HDA_REG_STATESTS && width <= 2) { d->statests &= ~((uint32_t)value & 0xFFFF); return true; }
    if (off == HDA_REG_GSTS && width <= 2) { d->gsts &= ~((uint32_t)value & 0xFFFF); return false; }
    if (off == HDA_REG_INTCTL && width == 4) { d->intctl = (uint32_t)value; return true; }
    if (off == HDA_REG_SSYNC && width == 4) { d->ssync = (uint32_t)value & 0xFF; return false; }
    if (off == HDA_REG_CORBLBASE && width == 4) { d->corb_base = (d->corb_base & 0xFFFFFFFF00000000ULL) | ((uint32_t)value & 0xFFFFFF80U); return false; }
    if (off == HDA_REG_CORBUBASE && width == 4) { d->corb_base = (d->corb_base & 0xFFFFFFFFULL) | ((uint64_t)value << 32); return false; }
    if (off == HDA_REG_CORBWP && width <= 2) {
        d->corb_wp = (uint32_t)value & 0xFF;
        if ((d->corb_ctl & HDA_CORBCTL_RUN) && hda_drain_corb(d)) dirty = true;
        return dirty;
    }
    if (off == HDA_REG_CORBRP && width <= 2) { uint32_t v = (uint32_t)value & 0xFFFF; d->corb_rp = (v & HDA_CORBRP_RST) ? HDA_CORBRP_RST : 0; return false; }
    if (off == HDA_REG_CORBCTL && width == 1) { d->corb_ctl = (uint32_t)value & 3; if ((d->corb_ctl & HDA_CORBCTL_RUN) && hda_drain_corb(d)) dirty = true; return dirty; }
    if (off == HDA_REG_CORBSTS && width == 1) { d->corb_sts &= ~((uint32_t)value & 1); return true; }
    if (off == HDA_REG_CORBSIZE && width == 1) { uint32_t sel = (uint32_t)value & 3; if (sel <= 2) d->corb_size = 0x40 | sel; return false; }
    if (off == HDA_REG_RIRBLBASE && width == 4) { d->rirb_base = (d->rirb_base & 0xFFFFFFFF00000000ULL) | ((uint32_t)value & 0xFFFFFF80U); return false; }
    if (off == HDA_REG_RIRBUBASE && width == 4) { d->rirb_base = (d->rirb_base & 0xFFFFFFFFULL) | ((uint64_t)value << 32); return false; }
    if (off == HDA_REG_RIRBWP && width <= 2) { if (value & HDA_RIRBWP_RST) { d->rirb_wp = 0; d->rirb_resp_count = 0; } return false; }
    if (off == HDA_REG_RINTCNT && width <= 2) { d->rint_cnt = (uint32_t)value & 0xFF; return false; }
    if (off == HDA_REG_RIRBCTL && width <= 1) { d->rirb_ctl = (uint32_t)value & 7; return true; }
    if (off == HDA_REG_RIRBSTS && width == 1) { d->rirb_sts &= ~((uint32_t)value & (HDA_RIRBSTS_RINTFL | HDA_RIRBSTS_RIRBOIS)); return true; }
    if (off == HDA_REG_RIRBSIZE && width == 1) { uint32_t sel = (uint32_t)value & 3; if (sel <= 2) d->rirb_size = 0x40 | sel; return false; }
    if (off == HDA_REG_ICW && width == 4) { d->icw = (uint32_t)value; return false; }
    if (off == HDA_REG_ICS && width <= 2) {
        uint32_t v = (uint32_t)value & 0xFFFF;
        if (v & HDA_ICS_IRV) d->ics &= ~HDA_ICS_IRV;
        if (v & HDA_ICS_ICB) { d->irr = hda_exec_verb(d, d->icw); d->ics = HDA_ICS_IRV; }
        return false;
    }
    if (off == HDA_REG_DPLBASE && width == 4) { d->dp_base = (d->dp_base & 0xFFFFFFFF00000000ULL) | ((uint32_t)value & 0xFFFFFF81U); return false; }
    if (off == HDA_REG_DPUBASE && width == 4) { d->dp_base = (d->dp_base & 0xFFFFFFFFULL) | ((uint64_t)value << 32); return false; }
    if (width == 2 && (off == HDA_REG_CORBCTL || off == HDA_REG_RIRBCTL)) {
        dirty |= hda_write_controller(d, off, 1, value & 0xFF); dirty |= hda_write_controller(d, off + 1, 1, (value >> 8) & 0xFF); return dirty;
    }
    if (width == 4 && off == HDA_REG_CORBWP) { dirty |= hda_write_controller(d, HDA_REG_CORBWP, 2, value & 0xFFFF); dirty |= hda_write_controller(d, HDA_REG_CORBRP, 2, (value >> 16) & 0xFFFF); return dirty; }
    if (width == 4 && off == HDA_REG_RIRBWP) { dirty |= hda_write_controller(d, HDA_REG_RIRBWP, 2, value & 0xFFFF); dirty |= hda_write_controller(d, HDA_REG_RINTCNT, 2, (value >> 16) & 0xFFFF); return dirty; }
    if (width == 4 && off == HDA_REG_WAKEEN) { dirty |= hda_write_controller(d, HDA_REG_WAKEEN, 2, value & 0xFFFF); dirty |= hda_write_controller(d, HDA_REG_STATESTS, 2, (value >> 16) & 0xFFFF); return dirty; }
    return false;
}
static uint64_t hda_read_stream(hda_stream_t *s, int reg, uint32_t width) {
    uint64_t res = 0;
    for (uint32_t i = 0; i < width; ++i) {
        int r = reg + (int)i; int b = 0;
        if (r >= HDA_SD_CTL && r < HDA_SD_CTL + 3) b = (s->ctl >> ((r - HDA_SD_CTL) * 8)) & 0xFF;
        else if (r == HDA_SD_STS) { uint32_t st = s->sts & 0xDF; if ((s->ctl & HDA_SD_CTL_RUN) && !(s->ctl & HDA_SD_CTL_SRST)) st |= HDA_SD_STS_FIFORDY; b = st & 0xFF; }
        else if (r >= HDA_SD_LPIB && r < HDA_SD_LPIB + 4) b = (s->lpib >> ((r - HDA_SD_LPIB) * 8)) & 0xFF;
        else if (r >= HDA_SD_CBL && r < HDA_SD_CBL + 4) b = (s->cbl >> ((r - HDA_SD_CBL) * 8)) & 0xFF;
        else if (r == HDA_SD_LVI) b = s->lvi & 0xFF; else if (r == HDA_SD_LVI + 1) b = (s->lvi >> 8) & 0xFF;
        else if (r == HDA_SD_FIFOS) b = 0x80; else if (r == HDA_SD_FIFOS + 1) b = 0;
        else if (r == HDA_SD_FMT) b = s->fmt & 0xFF; else if (r == HDA_SD_FMT + 1) b = (s->fmt >> 8) & 0xFF;
        else if (r >= HDA_SD_BDPL && r < HDA_SD_BDPL + 4) b = (uint8_t)(s->bdl_base >> ((r - HDA_SD_BDPL) * 8));
        else if (r >= HDA_SD_BDPU && r < HDA_SD_BDPU + 4) b = (uint8_t)(s->bdl_base >> (32 + (r - HDA_SD_BDPU) * 8));
        res |= (uint64_t)b << (i * 8U);
    }
    return res;
}
static bool hda_write_stream(ocriscv_pci_hda_t *d, hda_stream_t *s, int reg, uint32_t width, uint64_t value) {
    bool dirty = false; bool was_running = hda_stream_running(s);
    for (uint32_t i = 0; i < width; ++i) {
        int r = reg + (int)i; uint8_t b = (uint8_t)((value >> (i * 8U)) & 0xFF);
        if (r >= HDA_SD_CTL && r < HDA_SD_CTL + 3) {
            int sh = (r - HDA_SD_CTL) * 8; uint32_t mask = 0xFFU << sh;
            s->ctl = (s->ctl & ~mask) | ((uint32_t)b << sh);
            if (r == HDA_SD_CTL && (b & HDA_SD_CTL_SRST)) {
                s->sts = 0; s->lpib = 0; s->cur_bdl_index = 0; s->cur_entry_offset = 0; s->entry_loaded = false;
                s->last_poll_ns = 0; s->frac_ns = 0; s->ctl &= ~HDA_SD_CTL_RUN;
            }
            dirty = true;
        } else if (r == HDA_SD_STS) { s->sts &= ~((uint32_t)b & HDA_SD_STS_W1C); dirty = true; }
        else if (r >= HDA_SD_CBL && r < HDA_SD_CBL + 4) { int sh = (r - HDA_SD_CBL) * 8; s->cbl = (s->cbl & ~(0xFFU << sh)) | ((uint32_t)b << sh); }
        else if (r == HDA_SD_LVI) s->lvi = b;
        else if (r == HDA_SD_FMT) s->fmt = (s->fmt & 0xFF00) | b;
        else if (r == HDA_SD_FMT + 1) s->fmt = (s->fmt & 0x00FF) | ((uint32_t)b << 8);
        else if (r >= HDA_SD_BDPL && r < HDA_SD_BDPL + 4) { int sh = (r - HDA_SD_BDPL) * 8; s->bdl_base = ((s->bdl_base & ~(0xFFULL << sh)) | ((uint64_t)b << sh)) & ~0x7FULL; }
        else if (r >= HDA_SD_BDPU && r < HDA_SD_BDPU + 4) { int sh = 32 + (r - HDA_SD_BDPU) * 8; s->bdl_base = (s->bdl_base & ~(0xFFULL << sh)) | ((uint64_t)b << sh); }
    }
    bool running = hda_stream_running(s);
    if (running && !was_running) {
        s->cur_bdl_index = 0; s->cur_entry_offset = 0; s->lpib = 0; s->entry_loaded = false;
        s->last_poll_ns = hda_now(d); s->frac_ns = 0; hda_load_bdl(d, s); hda_sync_streams(d);
    } else if (!running && was_running) hda_sync_streams(d);
    return dirty;
}
static uint64_t hda_read_bar(void *ctx, int bar, uint64_t off, uint32_t width) {
    ocriscv_pci_hda_t *d = (ocriscv_pci_hda_t *)ctx;
    if (bar != OCRISCV_PCI_HDA_BAR_MMIO || off + width > OCRISCV_PCI_HDA_BAR_MMIO_SIZE) return (1ULL << (width * 8U)) - 1ULL;
    if (off >= HDA_STREAM_BASE && off < HDA_STREAM_BASE + HDA_NUM_STREAMS * HDA_STREAM_STRIDE) {
        int idx = (int)((off - HDA_STREAM_BASE) / HDA_STREAM_STRIDE);
        int reg = (int)((off - HDA_STREAM_BASE) % HDA_STREAM_STRIDE);
        return hda_read_stream(&d->streams[idx], reg, width);
    }
    uint64_t res = 0;
    for (uint32_t i = 0; i < width; ++i) res |= (uint64_t)hda_read_controller_byte(d, (int)off + (int)i) << (i * 8U);
    return res;
}
static void hda_write_bar(void *ctx, int bar, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_pci_hda_t *d = (ocriscv_pci_hda_t *)ctx;
    if (bar != OCRISCV_PCI_HDA_BAR_MMIO || off + width > OCRISCV_PCI_HDA_BAR_MMIO_SIZE) return;
    bool dirty = false;
    if (off >= HDA_STREAM_BASE && off < HDA_STREAM_BASE + HDA_NUM_STREAMS * HDA_STREAM_STRIDE) {
        int idx = (int)((off - HDA_STREAM_BASE) / HDA_STREAM_STRIDE);
        int reg = (int)((off - HDA_STREAM_BASE) % HDA_STREAM_STRIDE);
        dirty = hda_write_stream(d, &d->streams[idx], reg, width, value);
    } else dirty = hda_write_controller(d, (int)off, width, value);
    if (dirty) hda_refresh_intx(d);
}
static void hda_reset_op(void *ctx) {
    ocriscv_pci_hda_t *d = (ocriscv_pci_hda_t *)ctx;
    hda_reset_controller(d, true); d->walclk_origin = hda_now(d);
    d->playback_frames = d->capture_frames = 0; ocriscv_pci_device_set_intx(d->pci, false);
}
static const ocriscv_pci_device_ops_t k_hda_ops = { .read_bar = hda_read_bar, .write_bar = hda_write_bar, .reset = hda_reset_op };
ocriscv_pci_hda_t *ocriscv_pci_hda_create(ocriscv_pci_bus_t *bus, int slot, ocriscv_machine_t *machine, ocriscv_audio_host_t *host) {
    if (!bus || !machine) return NULL;
    ocriscv_pci_hda_t *d = (ocriscv_pci_hda_t *)calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->bus = bus; d->slot = slot; d->machine = machine; d->host = host;
    for (int i = 0; i < HDA_NUM_STREAMS; ++i) { d->streams[i].index = i; d->streams[i].output = i >= HDA_NUM_ISS; }
    d->pci = ocriscv_pci_device_create(0x8086, 0x2668, 0x01, 0x040300, 0x1AF4, 0x1100, 1, &k_hda_ops, d);
    if (!d->pci) { free(d); return NULL; }
    ocriscv_pci_device_define_memory_bar(d->pci, 0, OCRISCV_PCI_HDA_BAR_MMIO_SIZE);
    if (!ocriscv_pci_bus_attach(bus, slot, d->pci)) { ocriscv_pci_device_destroy(d->pci); free(d); return NULL; }
    hda_reset_controller(d, true); d->walclk_origin = hda_now(d);
    return d;
}
void ocriscv_pci_hda_destroy(ocriscv_pci_hda_t *dev) {
    if (!dev) return;
    dev->closed = true; hda_sync_streams(dev);
    if (dev->bus) ocriscv_pci_bus_detach(dev->bus, dev->slot);
    ocriscv_pci_device_destroy(dev->pci); free(dev);
}
ocriscv_pci_device_t *ocriscv_pci_hda_pci_device(ocriscv_pci_hda_t *dev) { return dev ? dev->pci : NULL; }
void ocriscv_pci_hda_set_host(ocriscv_pci_hda_t *dev, ocriscv_audio_host_t *host) { if (dev) { dev->host = host; hda_sync_streams(dev); } }
void ocriscv_pci_hda_set_clock(ocriscv_pci_hda_t *dev, ocriscv_audio_clock_fn fn, void *user) { if (dev) { dev->clock_fn = fn; dev->clock_user = user; } }
void ocriscv_pci_hda_poll(ocriscv_pci_hda_t *dev) {
    if (!dev || dev->closed || (dev->gctl & HDA_GCTL_CRST) == 0) return;
    uint64_t now = hda_now(dev); bool dirty = false;
    for (int i = 0; i < HDA_NUM_STREAMS; ++i) if (hda_stream_running(&dev->streams[i]) && hda_poll_stream(dev, &dev->streams[i], now)) dirty = true;
    if (dirty) hda_refresh_intx(dev);
}
static int hda_playback_rate(const ocriscv_pci_hda_t *d) {
    for (int i = HDA_NUM_ISS; i < HDA_NUM_STREAMS; ++i) if (hda_stream_running(&d->streams[i])) return hda_format_rate((int)d->streams[i].fmt);
    return hda_format_rate((int)d->dac_fmt);
}
static int hda_capture_rate(const ocriscv_pci_hda_t *d) {
    for (int i = 0; i < HDA_NUM_ISS; ++i) if (hda_stream_running(&d->streams[i])) return hda_format_rate((int)d->streams[i].fmt);
    return hda_format_rate((int)d->adc_fmt);
}
int ocriscv_pci_hda_playback_sample_rate(const ocriscv_pci_hda_t *dev) { return dev ? hda_playback_rate(dev) : 0; }
int ocriscv_pci_hda_capture_sample_rate(const ocriscv_pci_hda_t *dev) { return dev ? hda_capture_rate(dev) : 0; }
uint64_t ocriscv_pci_hda_playback_frames_processed(const ocriscv_pci_hda_t *dev) { return dev ? dev->playback_frames : 0; }
uint64_t ocriscv_pci_hda_capture_frames_processed(const ocriscv_pci_hda_t *dev) { return dev ? dev->capture_frames : 0; }
bool ocriscv_pci_hda_has_active_streams(const ocriscv_pci_hda_t *dev) { return dev && hda_has_active(dev); }
int ocriscv_pci_hda_decode_format_sample_rate(int fmt) { return hda_format_rate(fmt); }
int ocriscv_pci_hda_decode_format_channels(int fmt) { return hda_format_channels(fmt); }
int ocriscv_pci_hda_decode_format_bytes_per_sample(int fmt) { return hda_format_bytes(fmt); }

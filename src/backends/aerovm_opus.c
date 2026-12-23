#include "aerovm_opus.h"

#include <limits.h>
#include <math.h>

/* glibc 2.43 introduced a new default atan2f symbol. Keep bundled
 * Linux arm64 binaries loadable with the original AArch64 ABI. */
#if defined(__aarch64__) && defined(__GLIBC__)
__asm__(".symver atan2f,atan2f@GLIBC_2.17");
#endif
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>


#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


#include "opus/opus_dsp_ec_inl.h"
#include "opus/opus_pvq_bands_inl.h"

/* ============================================================================
 * Encoder & Decoder Structs and Core Frame Processing
 * ============================================================================ */

struct aerovm_opus_encoder {
    int sample_rate;
    int channels;
    int bitrate_bps;
    float preemph_mem[2];
    float overlap_in[2][CELT_OVERLAP];
    float oldEBands[2][CELT_NB_EBANDS];
    uint32_t rng;
    int prev_coded_bands;
    int frame_count;
};

struct aerovm_opus_decoder {
    int sample_rate;
    int channels;
    float deemph_mem[2];
    float overlap_out[2][CELT_OVERLAP];
    float decode_mem[2][CELT_DECODE_MEM_SIZE];
    float oldEBands[2][CELT_NB_EBANDS];
    float prev1logE[2][CELT_NB_EBANDS];
    float prev2logE[2][CELT_NB_EBANDS];
    int postfilter_period;
    int postfilter_period_old;
    float postfilter_gain;
    float postfilter_gain_old;
    int postfilter_tapset;
    int postfilter_tapset_old;
    uint32_t rng;
    int last_frame_size;
    int loss_count;
    int plc_pitch;
};

int aerovm_opus_get_version(void) {
    return AEROVM_OPUS_VERSION;
}

aerovm_opus_encoder_t *aerovm_opus_encoder_create(int sample_rate, int channels, int bitrate_bps) {
    if (sample_rate != AEROVM_OPUS_SAMPLE_RATE ||
        channels < AEROVM_OPUS_MIN_CHANNELS || channels > AEROVM_OPUS_MAX_CHANNELS) {
        return NULL;
    }
    init_celt_tables();
    aerovm_opus_encoder_t *enc = (aerovm_opus_encoder_t *)calloc(1, sizeof(*enc));
    if (!enc) return NULL;
    enc->sample_rate = sample_rate;
    enc->channels = channels;
    if (bitrate_bps <= 0) bitrate_bps = AEROVM_OPUS_DEFAULT_BITRATE;
    enc->bitrate_bps = celt_clamp(bitrate_bps, AEROVM_OPUS_MIN_BITRATE_BPS, AEROVM_OPUS_MAX_BITRATE_BPS);
    aerovm_opus_encoder_reset(enc);
    return enc;
}

void aerovm_opus_encoder_destroy(aerovm_opus_encoder_t *enc) {
    free(enc);
}

void aerovm_opus_encoder_reset(aerovm_opus_encoder_t *enc) {
    if (!enc) return;
    memset(enc->preemph_mem, 0, sizeof(enc->preemph_mem));
    memset(enc->overlap_in, 0, sizeof(enc->overlap_in));
    memset(enc->oldEBands, 0, sizeof(enc->oldEBands));
    enc->rng = 22222U;
    enc->prev_coded_bands = CELT_NB_EBANDS;
    enc->frame_count = 0;
}

int aerovm_opus_encoder_set_bitrate(aerovm_opus_encoder_t *enc, int bitrate_bps) {
    if (!enc || bitrate_bps < AEROVM_OPUS_MIN_BITRATE_BPS || bitrate_bps > AEROVM_OPUS_MAX_BITRATE_BPS) {
        return AEROVM_OPUS_ERR_INVALID_ARG;
    }
    enc->bitrate_bps = bitrate_bps;
    return AEROVM_OPUS_OK;
}

int aerovm_opus_encoder_encode(
    aerovm_opus_encoder_t *enc,
    const int16_t *pcm_in,
    int frame_samples_per_ch,
    uint8_t *out_buf,
    int out_max_len
) {
    if (!enc || !pcm_in || !out_buf || frame_samples_per_ch != AEROVM_OPUS_FRAME_SAMPLES) {
        return AEROVM_OPUS_ERR_INVALID_ARG;
    }
    int C = enc->channels;
    int LM = CELT_MAX_LM; /* 3 -> 20 ms, 960 samples */
    int N = AEROVM_OPUS_FRAME_SAMPLES;
    int start = 0;
    int end = CELT_NB_EBANDS;

    /* Target packet bytes = bitrate / (8 * 50), clamped cleanly */
    int target_bytes = (enc->bitrate_bps + 200) / 400;
    if (target_bytes < 16) target_bytes = 16;
    if (target_bytes > AEROVM_OPUS_MAX_PACKET_BYTES) target_bytes = AEROVM_OPUS_MAX_PACKET_BYTES;
    if (target_bytes > out_max_len) {
        return AEROVM_OPUS_ERR_BUF_SMALL;
    }

    /* Byte 0: RFC 6716 TOC byte (config=31 CELT FB 20 ms, s=(C==2), c=0) */
    out_buf[0] = (uint8_t)(0xF8U | (C == 2 ? 0x04U : 0x00U));
    int payload_bytes = target_bytes - 1;

    /* 1. Pre-emphasis (0.85) + lapped input buffer [overlap(120) + frame(960)] */
    float in_lapped[2][CELT_MAX_FRAME_SIZE + CELT_OVERLAP];
    float max_abs = 0.0f;
    for (int c = 0; c < C; c++) {
        memcpy(in_lapped[c], enc->overlap_in[c], sizeof(float) * CELT_OVERLAP);
        float mem = enc->preemph_mem[c];
        for (int i = 0; i < N; i++) {
            float s = (float)pcm_in[i * C + c];
            float a = fabsf(s);
            if (a > max_abs) max_abs = a;
            in_lapped[c][CELT_OVERLAP + i] = s - CELT_PREEMPH_COEF * mem;
            mem = s;
        }
        enc->preemph_mem[c] = mem;
        memcpy(enc->overlap_in[c], in_lapped[c] + N, sizeof(float) * CELT_OVERLAP);
    }

    /* 2. Silence check */
    int silence = (max_abs < 0.5f) ? 1 : 0;
    if (silence && enc->frame_count > 2) {
        /* Check overlap too so trailing fade-out finishes cleanly */
        float ov_abs = 0.0f;
        for (int c = 0; c < C; c++) {
            for (int i = 0; i < CELT_OVERLAP; i++) {
                float a = fabsf(in_lapped[c][i]);
                if (a > ov_abs) ov_abs = a;
            }
        }
        if (ov_abs > 1.0f) silence = 0;
    }

    celt_ec_t ec;
    ec_enc_init(&ec, out_buf + 1, (uint32_t)payload_bytes);
    int total_bits = payload_bytes * 8;

    ec_enc_bit_logp(&ec, silence, 15);
    if (silence) {
        for (int c = 0; c < C; c++) {
            for (int i = 0; i < CELT_NB_EBANDS; i++) enc->oldEBands[c][i] = -28.0f;
        }
        ec_enc_done(&ec);
        enc->frame_count++;
        return target_bytes;
    }

    /* 3. Postfilter disabled (1 bit = 0) */
    if (ec_tell(&ec) + 16 <= total_bits) {
        ec_enc_bit_logp(&ec, 0, 1);
    }

    /* 4. Transient detection (long blocks = 0 for clean high-SNR frequency resolution) */
    int isTransient = 0;
    if (LM > 0 && ec_tell(&ec) + 3 <= total_bits) {
        ec_enc_bit_logp(&ec, isTransient, 3);
    }

    /* 5. Forward MDCT-960 + band energies */
    float freq[2 * CELT_MAX_FRAME_SIZE];
    float X[2 * CELT_MAX_FRAME_SIZE];
    for (int c = 0; c < C; c++) {
        celt_mdct_forward(LM, in_lapped[c], freq + c * CELT_MAX_FRAME_SIZE, 1);
    }

    float bandE[2][CELT_NB_EBANDS];
    float bandLogE[2][CELT_NB_EBANDS];
    compute_band_energies(freq, bandE, C, LM, end);
    normalise_bands(freq, X, bandE, C, LM, end);

    for (int c = 0; c < C; c++) {
        for (int i = 0; i < end; i++) {
            float lg = log2f(bandE[c][i] + 1e-27f) - (float)CELT_EMEANS[i] * 0.0625f;
            if (lg < -28.0f) lg = -28.0f;
            bandLogE[c][i] = lg;
        }
    }

    /* 6. Intra flag: use intra on first frame or large energy jump */
    int intra = (enc->frame_count == 0) ? 1 : 0;
    if (!intra) {
        float diff = 0.0f;
        for (int c = 0; c < C; c++) {
            for (int i = 0; i < 13; i++) {
                float d = bandLogE[c][i] - enc->oldEBands[c][i];
                if (d > 0.0f) diff += d;
            }
        }
        if (diff > 35.0f * (float)C) intra = 1;
    }
    if (ec_tell(&ec) + 3 <= total_bits) {
        ec_enc_bit_logp(&ec, intra, 3);
    } else {
        intra = 0;
    }

    /* 7. Coarse energy quantization */
    float error[2][CELT_NB_EBANDS];
    memset(error, 0, sizeof(error));
    quant_coarse_energy(start, end, bandLogE, enc->oldEBands, total_bits, error, &ec, C, LM, intra);

    /* 8. TF resolution coding (keep uniform long-block resolution: all 0) */
    int tf_res[CELT_NB_EBANDS];
    memset(tf_res, 0, sizeof(tf_res));
    tf_encode(start, end, isTransient, tf_res, LM, 0, &ec);

    /* 9. Adaptive spread decision (spectral tonality -> LIGHT/NONE for tonal signals, NORMAL for broadband) */
    float peak_sum = 0.0f, energy_sum = 1e-12f;
    for (int c = 0; c < C; c++) {
        const float *Xc = X + c * CELT_MAX_FRAME_SIZE;
        for (int i = 0; i < 16; i++) {
            int b0 = CELT_EBAND5MS[i] << LM;
            int b1 = CELT_EBAND5MS[i + 1] << LM;
            float bmax = 0.0f;
            for (int k = b0; k < b1; k++) {
                float a = fabsf(Xc[k]);
                if (a > bmax) bmax = a;
            }
            float w = bandE[c][i];
            peak_sum += bmax * w;
            energy_sum += w;
        }
    }
    float tonality = peak_sum / energy_sum; /* ~0.8-1.0 for pure tones/harmonics, ~0.2-0.4 for noise */
    int spread = (tonality > 0.65f) ? CELT_SPREAD_NONE
               : (tonality > 0.45f) ? CELT_SPREAD_LIGHT
               : CELT_SPREAD_NORMAL;
    if (ec_tell(&ec) + 4 <= total_bits) {
        ec_enc_icdf(&ec, spread, CELT_SPREAD_ICDF, 5);
    }

    /* 10. Perceptual dynalloc boost & effective signal bandwidth */
    int cap[CELT_NB_EBANDS];
    int offsets[CELT_NB_EBANDS];
    float band_abs_logE[CELT_NB_EBANDS];
    float peak_logE = -30.0f;
    for (int i = 0; i < CELT_NB_EBANDS; i++) {
        int Nb = (CELT_EBAND5MS[i + 1] - CELT_EBAND5MS[i]) << LM;
        cap[i] = ((int)g_celt_tables.cache_caps[CELT_NB_EBANDS * (2 * LM + C - 1) + i] + 64) * C * Nb >> 2;
        offsets[i] = 0;
        float e_max = bandLogE[0][i] + (float)CELT_EMEANS[i] * 0.0625f;
        if (C == 2) {
            float e1 = bandLogE[1][i] + (float)CELT_EMEANS[i] * 0.0625f;
            if (e1 > e_max) e_max = e1;
        }
        band_abs_logE[i] = e_max;
        if (e_max > peak_logE) peak_logE = e_max;
    }

    int signal_bw = 2;
    for (int i = end - 1; i >= 2; i--) {
        if (band_abs_logE[i] > peak_logE - 6.5f) {
            signal_bw = i;
            break;
        }
    }

    /* Compute per-band perceptual dynalloc boost steps for dominant tonal/formant bands */
    int target_steps[CELT_NB_EBANDS];
    memset(target_steps, 0, sizeof(target_steps));
    float avg_logE = 0.0f;
    for (int i = 0; i <= signal_bw; i++) avg_logE += band_abs_logE[i];
    avg_logE /= (float)(signal_bw + 1);
    for (int i = start; i <= signal_bw; i++) {
        float excess = band_abs_logE[i] - avg_logE;
        if (excess > 0.5f) {
            int steps = (int)floorf(excess * 0.9f);
            if (steps > 6) steps = 6;
            target_steps[i] = steps;
        }
    }

    int total_bits_q3 = total_bits << CELT_BITRES;
    int tell_q3 = (int)ec_tell_frac(&ec);
    int max_total_boost = (total_bits_q3 - tell_q3) * 3 / 5;
    int dynalloc_logp = 6;
    int total_boost = 0;
    for (int i = start; i < end; i++) {
        int width = C * (CELT_EBAND5MS[i + 1] - CELT_EBAND5MS[i]) << LM;
        int quanta = celt_min(width << CELT_BITRES, celt_max(6 << CELT_BITRES, width));
        int dynalloc_loop_logp = dynalloc_logp;
        int boost = 0;
        int j;
        for (j = 0; tell_q3 + (dynalloc_loop_logp << CELT_BITRES) < total_bits_q3 - total_boost && boost < cap[i]; j++) {
            int flag = (j < target_steps[i] && total_boost + quanta <= max_total_boost && boost + quanta <= cap[i]) ? 1 : 0;
            ec_enc_bit_logp(&ec, flag, (unsigned)dynalloc_loop_logp);
            tell_q3 = (int)ec_tell_frac(&ec);
            if (!flag) break;
            boost += quanta;
            total_boost += quanta;
            dynalloc_loop_logp = 1;
        }
        if (j) dynalloc_logp = celt_max(2, dynalloc_logp - 1);
        offsets[i] = boost;
    }

    /* 11. Adaptive alloc_trim based on low-vs-high energy tilt */
    float low_e = 0.0f, high_e = 0.0f;
    for (int i = 0; i < 8; i++) low_e += band_abs_logE[i];
    for (int i = 10; i < 18; i++) high_e += band_abs_logE[i];
    float tilt = (low_e - high_e) * 0.125f;
    int alloc_trim = 5;
    if (tilt > 4.0f) alloc_trim = 7;
    else if (tilt > 2.0f) alloc_trim = 6;
    else if (tilt < -2.0f) alloc_trim = 4;
    if (tell_q3 + (6 << CELT_BITRES) <= total_bits_q3) {
        ec_enc_icdf(&ec, alloc_trim, CELT_TRIM_ICDF, 7);
    }

    /* 12. Bit allocation */
    int bits_avail = total_bits_q3 - (int)ec_tell_frac(&ec) - 1;
    int anti_collapse_rsv = (isTransient && LM >= 2 && bits_avail >= ((LM + 2) << CELT_BITRES))
        ? (1 << CELT_BITRES) : 0;
    bits_avail -= anti_collapse_rsv;

    /* Adaptive high-band intensity stereo cutoff by bitrate so lower/mid-bitrate wide-stereo
     * music does not starve Side to sbits==0 noise-fill in bands 17..20. */
    int intensity = end;
    if (C == 2) {
        if (enc->bitrate_bps <= 64000) {
            intensity = 17;
        } else if (enc->bitrate_bps <= 112000) {
            intensity = 19;
        } else {
            intensity = end;
        }
        if (intensity > end) {
            intensity = end;
        }
    }
    int dual_stereo = 0;
    int balance = 0;
    int pulses[CELT_NB_EBANDS];
    int fine_quant[CELT_NB_EBANDS];
    int fine_priority[CELT_NB_EBANDS];
    memset(pulses, 0, sizeof(pulses));
    memset(fine_quant, 0, sizeof(fine_quant));
    memset(fine_priority, 0, sizeof(fine_priority));

    int codedBands = compute_allocation(
        start, end, offsets, cap, alloc_trim, &intensity, &dual_stereo,
        bits_avail, &balance, pulses, fine_quant, fine_priority,
        C, LM, &ec, 1, enc->prev_coded_bands, signal_bw);
    enc->prev_coded_bands = codedBands;

    /* 13. Fine energy quantization */
    quant_fine_energy(start, end, enc->oldEBands, error, fine_quant, &ec, C);

    /* 14. PVQ & Stereo band quantization */
    uint8_t collapse_masks[2 * CELT_NB_EBANDS];
    memset(collapse_masks, 0, sizeof(collapse_masks));
    uint32_t seed = ec.rng;
    quant_all_bands(
        1, start, end,
        X, C == 2 ? (X + CELT_MAX_FRAME_SIZE) : NULL,
        collapse_masks, pulses, isTransient ? (1 << LM) : 0, spread,
        dual_stereo, intensity, tf_res,
        total_bits_q3 - anti_collapse_rsv, balance, &ec, LM, codedBands, &seed);

    if (anti_collapse_rsv > 0) {
        ec_enc_bits(&ec, 0, 1);
    }

    /* 15. Finalise remaining bits into extra fine energy precision */
    int bits_left = total_bits - ec_tell(&ec);
    if (bits_left > 0) {
        quant_energy_finalise(start, end, enc->oldEBands, error, fine_quant, fine_priority, bits_left, &ec, C);
    }

    ec_enc_done(&ec);
    if (ec.error) {
        return AEROVM_OPUS_ERR_BITSTREAM;
    }
    enc->frame_count++;
    return target_bytes;
}

/* ============================================================================
 * Decoder Lifecycle, Packet Framing (RFC 6716 Sec 3), CELT Decode & PLC
 * ============================================================================ */

aerovm_opus_decoder_t *aerovm_opus_decoder_create(int sample_rate, int channels) {
    if (sample_rate != AEROVM_OPUS_SAMPLE_RATE ||
        channels < AEROVM_OPUS_MIN_CHANNELS || channels > AEROVM_OPUS_MAX_CHANNELS) {
        return NULL;
    }
    init_celt_tables();
    aerovm_opus_decoder_t *dec = (aerovm_opus_decoder_t *)calloc(1, sizeof(*dec));
    if (!dec) return NULL;
    dec->sample_rate = sample_rate;
    dec->channels = channels;
    aerovm_opus_decoder_reset(dec);
    return dec;
}

void aerovm_opus_decoder_destroy(aerovm_opus_decoder_t *dec) {
    free(dec);
}

void aerovm_opus_decoder_reset(aerovm_opus_decoder_t *dec) {
    if (!dec) return;
    memset(dec->deemph_mem, 0, sizeof(dec->deemph_mem));
    memset(dec->overlap_out, 0, sizeof(dec->overlap_out));
    memset(dec->decode_mem, 0, sizeof(dec->decode_mem));
    memset(dec->oldEBands, 0, sizeof(dec->oldEBands));
    memset(dec->prev1logE, 0, sizeof(dec->prev1logE));
    memset(dec->prev2logE, 0, sizeof(dec->prev2logE));
    dec->postfilter_period = 0;
    dec->postfilter_period_old = 0;
    dec->postfilter_gain = 0.0f;
    dec->postfilter_gain_old = 0.0f;
    dec->postfilter_tapset = 0;
    dec->postfilter_tapset_old = 0;
    dec->rng = 22222U;
    dec->last_frame_size = AEROVM_OPUS_FRAME_SAMPLES;
    dec->loss_count = 0;
    dec->plc_pitch = 120;
}

/* Smooth pitch-synchronous PLC on packet loss (in_buf == NULL || in_len == 0). */
static int celt_decode_plc(aerovm_opus_decoder_t *dec, int16_t *pcm_out, int max_samples_per_ch) {
    int N = dec->last_frame_size;
    if (N <= 0 || N > AEROVM_OPUS_FRAME_SAMPLES) N = AEROVM_OPUS_FRAME_SAMPLES;
    if (N > max_samples_per_ch) return AEROVM_OPUS_ERR_BUF_SMALL;

    int C = dec->channels;
    dec->loss_count++;

    /* Estimate pitch period from recent decode_mem on first lost frame via autocorrelation */
    if (dec->loss_count == 1) {
        const float *hist = dec->decode_mem[0] + CELT_DECODE_MEM_SIZE;
        int best_p = 120;
        float best_corr = -1e30f;
        int win = 240;
        for (int p = 32; p <= 480; p += 2) {
            double xy = 0.0, xx = 1e-6, yy = 1e-6;
            for (int i = 0; i < win; i++) {
                double a = (double)hist[-1 - i];
                double b = (double)hist[-1 - i - p];
                xy += a * b;
                xx += a * a;
                yy += b * b;
            }
            float score = (float)(xy / sqrt(xx * yy));
            if (score > best_corr) {
                best_corr = score;
                best_p = p;
            }
        }
        dec->plc_pitch = celt_clamp(best_p, 32, 480);
    }

    /* Smooth decay per consecutive lost frame so sustained loss fades naturally to silence */
    float decay_frame = (dec->loss_count == 1) ? 0.85f : powf(0.75f, (float)(dec->loss_count - 1));
    if (dec->loss_count > 12) decay_frame = 0.0f;
    int T = dec->plc_pitch;

    float out_ch[2][CELT_MAX_FRAME_SIZE];
    for (int c = 0; c < C; c++) {
        float *buf = dec->decode_mem[c];
        float tmp[CELT_MAX_FRAME_SIZE];
        for (int i = 0; i < N; i++) {
            float fade = 1.0f - (1.0f - decay_frame) * ((float)i / (float)N);
            float src = (i < T)
                ? buf[CELT_DECODE_MEM_SIZE - T + i]
                : tmp[i - T];
            tmp[i] = src * fade;
        }
        /* Crossfade first 120 samples with pending IMDCT overlap tail on first loss */
        if (dec->loss_count == 1) {
            for (int i = 0; i < CELT_OVERLAP && i < N; i++) {
                float w = g_celt_tables.win120[i] * g_celt_tables.win120[i];
                tmp[i] = dec->overlap_out[c][i] * (1.0f - w) + tmp[i] * w;
            }
        }
        /* Shift decode_mem history and apply de-emphasis */
        memmove(buf, buf + N, sizeof(float) * (size_t)(CELT_DECODE_MEM_SIZE - N));
        memcpy(buf + CELT_DECODE_MEM_SIZE - N, tmp, sizeof(float) * (size_t)N);
        memset(dec->overlap_out[c], 0, sizeof(dec->overlap_out[c]));

        float mem = dec->deemph_mem[c];
        for (int i = 0; i < N; i++) {
            float y = tmp[i] + CELT_PREEMPH_COEF * mem;
            mem = y;
            out_ch[c][i] = y;
        }
        dec->deemph_mem[c] = mem;

        /* Decay stored band energies so recovery after PLC tracks smoothly */
        for (int b = 0; b < CELT_NB_EBANDS; b++) {
            dec->oldEBands[c][b] -= 1.0f;
            if (dec->oldEBands[c][b] < -28.0f) dec->oldEBands[c][b] = -28.0f;
        }
    }

    for (int i = 0; i < N; i++) {
        for (int c = 0; c < C; c++) {
            pcm_out[i * C + c] = celt_float_to_s16(out_ch[c][i]);
        }
    }
    return N;
}

static int celt_decode_single_frame(
    aerovm_opus_decoder_t *dec,
    const uint8_t *payload, int len,
    int LM, int end_band, int pkt_channels,
    int16_t *pcm_out
) {
    int N = CELT_SHORT_MDCT_SIZE << LM;
    int C = pkt_channels;
    int out_C = dec->channels;
    int start = 0;
    int end = end_band;

    celt_ec_t ec;
    ec_dec_init(&ec, payload, (uint32_t)len);
    int total_bits = len * 8;

    int silence = 0;
    if (len == 0) {
        silence = 1;
    } else {
        silence = ec_dec_bit_logp(&ec, 15);
    }

    int postfilter_pitch = 0;
    float postfilter_gain = 0.0f;
    int postfilter_tapset = 0;
    if (!silence && start == 0 && ec_tell(&ec) + 16 <= total_bits) {
        if (ec_dec_bit_logp(&ec, 1)) {
            int octave = (int)ec_dec_uint(&ec, 6);
            postfilter_pitch = (16 << octave) + (int)ec_dec_bits(&ec, (unsigned)(4 + octave)) - 1;
            int qgain = (int)ec_dec_bits(&ec, 3);
            postfilter_gain = 0.09375f * (float)(qgain + 1);
            if (ec_tell(&ec) + 2 <= total_bits) {
                postfilter_tapset = ec_dec_icdf(&ec, CELT_TAPSET_ICDF, 2);
            }
        }
    }

    int isTransient = 0;
    if (!silence && LM > 0 && ec_tell(&ec) + 3 <= total_bits) {
        isTransient = ec_dec_bit_logp(&ec, 3);
    }
    int shortBlocks = isTransient ? (1 << LM) : 0;

    int intra = 0;
    if (!silence && ec_tell(&ec) + 3 <= total_bits) {
        intra = ec_dec_bit_logp(&ec, 3);
    }

    float X[2 * CELT_MAX_FRAME_SIZE];
    float freq[2 * CELT_MAX_FRAME_SIZE];
    memset(X, 0, sizeof(X));
    memset(freq, 0, sizeof(freq));

    if (silence) {
        for (int c = 0; c < 2; c++) {
            for (int i = 0; i < CELT_NB_EBANDS; i++) {
                dec->prev2logE[c][i] = dec->prev1logE[c][i];
                dec->prev1logE[c][i] = dec->oldEBands[c][i];
                dec->oldEBands[c][i] = -28.0f;
            }
        }
    } else {
        /* Save previous energy history for anti-collapse */
        for (int c = 0; c < 2; c++) {
            for (int i = 0; i < CELT_NB_EBANDS; i++) {
                dec->prev2logE[c][i] = dec->prev1logE[c][i];
                dec->prev1logE[c][i] = dec->oldEBands[c][i];
            }
        }

        unquant_coarse_energy(start, end, dec->oldEBands, intra, &ec, C, LM, total_bits);

        int tf_res[CELT_NB_EBANDS];
        memset(tf_res, 0, sizeof(tf_res));
        tf_decode(start, end, isTransient, tf_res, LM, &ec);

        int spread = (ec_tell(&ec) + 4 <= total_bits)
            ? ec_dec_icdf(&ec, CELT_SPREAD_ICDF, 5)
            : CELT_SPREAD_NORMAL;

        int cap[CELT_NB_EBANDS];
        int offsets[CELT_NB_EBANDS];
        for (int i = 0; i < CELT_NB_EBANDS; i++) {
            int Nb = (CELT_EBAND5MS[i + 1] - CELT_EBAND5MS[i]) << LM;
            cap[i] = ((int)g_celt_tables.cache_caps[CELT_NB_EBANDS * (2 * LM + C - 1) + i] + 64) * C * Nb >> 2;
            offsets[i] = 0;
        }

        int total_bits_q3 = total_bits << CELT_BITRES;
        int tell_q3 = (int)ec_tell_frac(&ec);
        int dynalloc_logp = 6;
        int total_boost = 0;
        for (int i = start; i < end; i++) {
            int width = C * (CELT_EBAND5MS[i + 1] - CELT_EBAND5MS[i]) << LM;
            int quanta = celt_min(width << CELT_BITRES, celt_max(6 << CELT_BITRES, width));
            int dynalloc_loop_logp = dynalloc_logp;
            int boost = 0;
            int j;
            for (j = 0; tell_q3 + (dynalloc_loop_logp << CELT_BITRES) < total_bits_q3 - total_boost && boost < cap[i]; j++) {
                int flag = ec_dec_bit_logp(&ec, (unsigned)dynalloc_loop_logp);
                tell_q3 = (int)ec_tell_frac(&ec);
                if (!flag) break;
                boost += quanta;
                total_boost += quanta;
                dynalloc_loop_logp = 1;
            }
            if (j) dynalloc_logp = celt_max(2, dynalloc_logp - 1);
            offsets[i] = boost;
        }

        int alloc_trim = (tell_q3 + (6 << CELT_BITRES) <= total_bits_q3)
            ? ec_dec_icdf(&ec, CELT_TRIM_ICDF, 7)
            : 5;

        int bits_avail = total_bits_q3 - (int)ec_tell_frac(&ec) - 1;
        int anti_collapse_rsv = (isTransient && LM >= 2 && bits_avail >= ((LM + 2) << CELT_BITRES))
            ? (1 << CELT_BITRES) : 0;
        bits_avail -= anti_collapse_rsv;

        int intensity = 0;
        int dual_stereo = 0;
        int balance = 0;
        int pulses[CELT_NB_EBANDS];
        int fine_quant[CELT_NB_EBANDS];
        int fine_priority[CELT_NB_EBANDS];
        memset(pulses, 0, sizeof(pulses));
        memset(fine_quant, 0, sizeof(fine_quant));
        memset(fine_priority, 0, sizeof(fine_priority));

        int codedBands = compute_allocation(
            start, end, offsets, cap, alloc_trim, &intensity, &dual_stereo,
            bits_avail, &balance, pulses, fine_quant, fine_priority,
            C, LM, &ec, 0, 0, 0);

        unquant_fine_energy(start, end, dec->oldEBands, fine_quant, &ec, C);

        uint8_t collapse_masks[2 * CELT_NB_EBANDS];
        memset(collapse_masks, 0, sizeof(collapse_masks));
        uint32_t seed = ec.rng;
        quant_all_bands(
            0, start, end,
            X, C == 2 ? (X + CELT_MAX_FRAME_SIZE) : NULL,
            collapse_masks, pulses, shortBlocks, spread,
            dual_stereo, intensity, tf_res,
            total_bits_q3 - anti_collapse_rsv, balance, &ec, LM, codedBands, &seed);

        int anti_collapse_on = 0;
        if (anti_collapse_rsv > 0) {
            anti_collapse_on = (int)ec_dec_bits(&ec, 1);
        }

        int bits_left = total_bits - ec_tell(&ec);
        if (bits_left > 0) {
            unquant_energy_finalise(start, end, dec->oldEBands, fine_quant, fine_priority, bits_left, &ec, C);
        }

        if (anti_collapse_on) {
            anti_collapse(X, collapse_masks, LM, C, start, end, dec->oldEBands, dec->prev1logE, dec->prev2logE, pulses, ec.rng);
        }

        /* Sync mono state into channel 1 if switching mono/stereo */
        if (C == 1) {
            for (int i = 0; i < CELT_NB_EBANDS; i++) {
                dec->oldEBands[1][i] = dec->oldEBands[0][i];
            }
        }

        denormalise_bands(X, freq, dec->oldEBands, C, LM, start, end);
    }

    /* IMDCT + Overlap-Add + Comb Postfilter + De-emphasis */
    float syn[2][CELT_MAX_FRAME_SIZE];
    for (int c = 0; c < C; c++) {
        float out_buf[CELT_MAX_FRAME_SIZE + CELT_OVERLAP];
        memset(out_buf, 0, sizeof(float) * (size_t)(N + CELT_OVERLAP));
        memcpy(out_buf, dec->overlap_out[c], sizeof(float) * CELT_OVERLAP);

        if (!silence) {
            if (!isTransient) {
                celt_mdct_backward(LM, freq + c * CELT_MAX_FRAME_SIZE, 1, out_buf);
            } else {
                int M = 1 << LM;
                int short_sz = CELT_SHORT_MDCT_SIZE;
                for (int b = 0; b < M; b++) {
                    celt_mdct_backward(0, freq + c * CELT_MAX_FRAME_SIZE + b, M, out_buf + b * short_sz);
                }
            }
        }
        memcpy(dec->overlap_out[c], out_buf + N, sizeof(float) * CELT_OVERLAP);

        /* Append out_buf[0..N-1] onto decode_mem history for comb filter */
        float work[CELT_DECODE_MEM_SIZE + CELT_MAX_FRAME_SIZE];
        memcpy(work, dec->decode_mem[c], sizeof(float) * CELT_DECODE_MEM_SIZE);
        memcpy(work + CELT_DECODE_MEM_SIZE, out_buf, sizeof(float) * (size_t)N);

        /* RFC 6716 Section 4.3.6: Two-stage causal IIR comb postfilter (120-sample overlap delay):
         *   [0 .. shortMdctSize-1] transitions (old -> prev),
         *   [shortMdctSize .. N-1] transitions (prev -> cur) when LM > 0. */
        float *work_cur = work + CELT_DECODE_MEM_SIZE;
        celt_comb_filter(
            work_cur, work_cur,
            dec->postfilter_period_old, dec->postfilter_period, CELT_SHORT_MDCT_SIZE,
            dec->postfilter_gain_old, dec->postfilter_gain,
            dec->postfilter_tapset_old, dec->postfilter_tapset);
        if (LM != 0) {
            celt_comb_filter(
                work_cur + CELT_SHORT_MDCT_SIZE, work_cur + CELT_SHORT_MDCT_SIZE,
                dec->postfilter_period, postfilter_pitch, N - CELT_SHORT_MDCT_SIZE,
                dec->postfilter_gain, postfilter_gain,
                dec->postfilter_tapset, postfilter_tapset);
        }

        /* Update decode_mem with postfiltered pre-emphasis-domain signal */
        memmove(dec->decode_mem[c], dec->decode_mem[c] + N, sizeof(float) * (size_t)(CELT_DECODE_MEM_SIZE - N));
        memcpy(dec->decode_mem[c] + CELT_DECODE_MEM_SIZE - N, work_cur, sizeof(float) * (size_t)N);

        /* De-emphasis filter: y[n] = x[n] + 0.85 * y[n-1] */
        float mem = dec->deemph_mem[c];
        for (int i = 0; i < N; i++) {
            float y = work_cur[i] + CELT_PREEMPH_COEF * mem;
            mem = y;
            syn[c][i] = y;
        }
        dec->deemph_mem[c] = mem;
    }

    if (LM != 0) {
        dec->postfilter_period_old = postfilter_pitch;
        dec->postfilter_gain_old = postfilter_gain;
        dec->postfilter_tapset_old = postfilter_tapset;
    } else {
        dec->postfilter_period_old = dec->postfilter_period;
        dec->postfilter_gain_old = dec->postfilter_gain;
        dec->postfilter_tapset_old = dec->postfilter_tapset;
    }
    dec->postfilter_period = postfilter_pitch;
    dec->postfilter_gain = postfilter_gain;
    dec->postfilter_tapset = postfilter_tapset;

    /* Channel mapping (mono->stereo duplicate or stereo->mono downmix if decoder channels differ) */
    if (out_C == C) {
        for (int i = 0; i < N; i++) {
            for (int c = 0; c < out_C; c++) {
                pcm_out[i * out_C + c] = celt_float_to_s16(syn[c][i]);
            }
        }
    } else if (out_C == 2 && C == 1) {
        for (int i = 0; i < N; i++) {
            int16_t s = celt_float_to_s16(syn[0][i]);
            pcm_out[i * 2 + 0] = s;
            pcm_out[i * 2 + 1] = s;
        }
    } else {
        for (int i = 0; i < N; i++) {
            pcm_out[i] = celt_float_to_s16(0.5f * (syn[0][i] + syn[1][i]));
        }
    }

    dec->last_frame_size = N;
    dec->loss_count = 0;
    return N;
}

/* Parse RFC 6716 Section 3.2 frame length coding (1 or 2 bytes). */
static int opus_parse_size(const uint8_t *data, int len, int *size) {
    if (len < 1) return -1;
    if (data[0] < 252) {
        *size = data[0];
        return 1;
    }
    if (len < 2) return -1;
    *size = 4 * (int)data[1] + (int)data[0];
    return 2;
}

int aerovm_opus_decoder_decode(
    aerovm_opus_decoder_t *dec,
    const uint8_t *in_buf,
    int in_len,
    int16_t *pcm_out,
    int max_samples_per_ch
) {
    if (!dec || !pcm_out || max_samples_per_ch <= 0) {
        return AEROVM_OPUS_ERR_INVALID_ARG;
    }
    /* Packet Loss Concealment on NULL buffer or 0 length */
    if (!in_buf || in_len == 0) {
        return celt_decode_plc(dec, pcm_out, max_samples_per_ch);
    }
    if (in_len < 0) {
        return AEROVM_OPUS_ERR_INVALID_ARG;
    }

    /* Parse RFC 6716 Section 3.1 TOC byte */
    uint8_t toc = in_buf[0];
    int config = (toc >> 3) & 0x1F;
    int pkt_channels = (toc & 0x04) ? 2 : 1;
    int code = toc & 0x03;

    /* CELT-only configs are 16..31 (NB 16..19, WB 20..23, SWB 24..27, FB 28..31) */
    if (config < 16) {
        return AEROVM_OPUS_ERR_UNSUPPORTED;
    }
    int LM = (config - 16) & 3;
    int bw = (config - 16) >> 2;
    static const int BW_END_BAND[4] = { 13, 17, 19, 21 };
    int end_band = BW_END_BAND[bw];
    int frame_samples = CELT_SHORT_MDCT_SIZE << LM;

    /* Parse RFC 6716 Section 3.2 frame count & payload slices (up to 48 frames max, 120 ms) */
    const uint8_t *frames[48];
    int frame_lens[48];
    int count = 0;

    const uint8_t *p = in_buf + 1;
    int rem = in_len - 1;

    if (code == 0) {
        count = 1;
        frames[0] = p;
        frame_lens[0] = rem;
    } else if (code == 1) {
        if ((rem & 1) != 0) return AEROVM_OPUS_ERR_BITSTREAM;
        count = 2;
        frame_lens[0] = rem >> 1;
        frame_lens[1] = rem >> 1;
        frames[0] = p;
        frames[1] = p + frame_lens[0];
    } else if (code == 2) {
        int sz = 0;
        int nbytes = opus_parse_size(p, rem, &sz);
        if (nbytes < 0 || sz > rem - nbytes) return AEROVM_OPUS_ERR_BITSTREAM;
        p += nbytes;
        rem -= nbytes;
        count = 2;
        frames[0] = p;
        frame_lens[0] = sz;
        frames[1] = p + sz;
        frame_lens[1] = rem - sz;
    } else {
        /* Code 3: arbitrary frame count M (1..48), optional VBR, optional padding */
        if (rem < 1) return AEROVM_OPUS_ERR_BITSTREAM;
        uint8_t ch = *p++;
        rem--;
        int vbr = (ch & 0x80) != 0;
        int has_pad = (ch & 0x40) != 0;
        count = ch & 0x3F;
        if (count <= 0 || count > 48 || count * frame_samples > 5760) {
            return AEROVM_OPUS_ERR_BITSTREAM;
        }
        int pad = 0;
        if (has_pad) {
            int pad_byte;
            do {
                if (rem <= 0) return AEROVM_OPUS_ERR_BITSTREAM;
                pad_byte = *p++;
                rem--;
                int add = (pad_byte == 255) ? 254 : pad_byte;
                if (add > rem - pad) return AEROVM_OPUS_ERR_BITSTREAM;
                pad += add;
            } while (pad_byte == 255);
            rem -= pad;
        }
        if (vbr) {
            int total_sz = 0;
            for (int i = 0; i < count - 1; i++) {
                int sz = 0;
                int nbytes = opus_parse_size(p, rem, &sz);
                if (nbytes < 0 || sz < 0 || sz > AEROVM_OPUS_MAX_PACKET_BYTES) {
                    return AEROVM_OPUS_ERR_BITSTREAM;
                }
                p += nbytes;
                rem -= nbytes;
                frame_lens[i] = sz;
                total_sz += sz;
                if (total_sz > rem) return AEROVM_OPUS_ERR_BITSTREAM;
            }
            frame_lens[count - 1] = rem - total_sz;
            if (frame_lens[count - 1] < 0 || frame_lens[count - 1] > AEROVM_OPUS_MAX_PACKET_BYTES) {
                return AEROVM_OPUS_ERR_BITSTREAM;
            }
            const uint8_t *fp = p;
            for (int i = 0; i < count; i++) {
                frames[i] = fp;
                fp += frame_lens[i];
            }
        } else {
            if (rem % count != 0) return AEROVM_OPUS_ERR_BITSTREAM;
            int sz = rem / count;
            if (sz > AEROVM_OPUS_MAX_PACKET_BYTES) return AEROVM_OPUS_ERR_BITSTREAM;
            for (int i = 0; i < count; i++) {
                frames[i] = p + i * sz;
                frame_lens[i] = sz;
            }
        }
    }

    int total_samples = count * frame_samples;
    if (total_samples > max_samples_per_ch) {
        return AEROVM_OPUS_ERR_BUF_SMALL;
    }

    for (int f = 0; f < count; f++) {
        if (frame_lens[f] < 0 || frame_lens[f] > AEROVM_OPUS_MAX_PACKET_BYTES) {
            return AEROVM_OPUS_ERR_BITSTREAM;
        }
        int rc = celt_decode_single_frame(
            dec, frames[f], frame_lens[f], LM, end_band, pkt_channels,
            pcm_out + f * frame_samples * dec->channels);
        if (rc < 0) return rc;
    }
    return total_samples;
}

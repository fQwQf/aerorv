#ifndef OCRISCV_OPUS_H
#define OCRISCV_OPUS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Canonical RFC 6716 Opus CELT Fullband 48 kHz 20 ms codec parameters. */
#define OCRISCV_OPUS_SAMPLE_RATE       48000
#define OCRISCV_OPUS_FRAME_SAMPLES     960
#define OCRISCV_OPUS_MIN_CHANNELS      1
#define OCRISCV_OPUS_MAX_CHANNELS      2
#define OCRISCV_OPUS_MIN_BITRATE_BPS   16000
#define OCRISCV_OPUS_MAX_BITRATE_BPS   510000
#define OCRISCV_OPUS_DEFAULT_BITRATE   64000
#define OCRISCV_OPUS_MAX_PACKET_BYTES  1275
#define OCRISCV_OPUS_VERSION           1

/* Return status codes for C API (negative values indicate error). */
#define OCRISCV_OPUS_OK                0
#define OCRISCV_OPUS_ERR_INVALID_ARG  -1
#define OCRISCV_OPUS_ERR_NOMEM        -2
#define OCRISCV_OPUS_ERR_BUF_SMALL    -3
#define OCRISCV_OPUS_ERR_BITSTREAM    -4
#define OCRISCV_OPUS_ERR_UNSUPPORTED  -5

typedef struct ocriscv_opus_encoder ocriscv_opus_encoder_t;
typedef struct ocriscv_opus_decoder ocriscv_opus_decoder_t;

/* Returns codec version (1 when Opus CELT native support is compiled in). */
int ocriscv_opus_get_version(void);

/*
 * Encoder lifecycle & frame encoding.
 * Produces standard RFC 6716 Opus CELT Fullband 48 kHz 20 ms packets
 * (config=31, TOC 0xF8 mono / 0xFC stereo, N=960, overlap=120).
 */
ocriscv_opus_encoder_t *ocriscv_opus_encoder_create(
    int sample_rate,
    int channels,
    int bitrate_bps);

void ocriscv_opus_encoder_destroy(ocriscv_opus_encoder_t *enc);

void ocriscv_opus_encoder_reset(ocriscv_opus_encoder_t *enc);

int ocriscv_opus_encoder_set_bitrate(ocriscv_opus_encoder_t *enc, int bitrate_bps);

/*
 * Encodes one interleaved S16 PCM frame (frame_samples_per_ch == 960) into out_buf[0..out_max_len-1].
 * Returns encoded packet byte length (> 0) on success, or negative OCRISCV_OPUS_ERR_* on error.
 */
int ocriscv_opus_encoder_encode(
    ocriscv_opus_encoder_t *enc,
    const int16_t *pcm_in,
    int frame_samples_per_ch,
    uint8_t *out_buf,
    int out_max_len);

/*
 * Decoder lifecycle & frame decoding.
 * Strict bounds-validated RFC 6716 Opus CELT 48 kHz decoder with smooth PLC on loss
 * (when in_buf == NULL or in_len == 0).
 */
ocriscv_opus_decoder_t *ocriscv_opus_decoder_create(int sample_rate, int channels);

void ocriscv_opus_decoder_destroy(ocriscv_opus_decoder_t *dec);

void ocriscv_opus_decoder_reset(ocriscv_opus_decoder_t *dec);

/*
 * Decodes one RFC 6716 Opus CELT packet into interleaved S16 PCM pcm_out.
 * When in_buf == NULL or in_len == 0, performs Packet Loss Concealment (PLC) and outputs
 * 960 samples per channel (or last decoded frame size).
 * Returns decoded samples per channel (> 0) on success, or negative OCRISCV_OPUS_ERR_* on error.
 */
int ocriscv_opus_decoder_decode(
    ocriscv_opus_decoder_t *dec,
    const uint8_t *in_buf,
    int in_len,
    int16_t *pcm_out,
    int max_samples_per_ch);

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_OPUS_H */

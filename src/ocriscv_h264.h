#ifndef OCRISCV_H264_H
#define OCRISCV_H264_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Maximum supported frame dimensions (up to 4K UHD 3840x2160). */
#define OCRISCV_H264_MIN_WIDTH  16
#define OCRISCV_H264_MIN_HEIGHT 16
#define OCRISCV_H264_MAX_WIDTH  3840
#define OCRISCV_H264_MAX_HEIGHT 2160
#define OCRISCV_H264_MAX_MBS    ((OCRISCV_H264_MAX_WIDTH / 16) * (OCRISCV_H264_MAX_HEIGHT / 16))

/* QP bounds (standard H.264 8-bit 0..51; recommended range 10..42). */
#define OCRISCV_H264_MIN_QP     0
#define OCRISCV_H264_MAX_QP     51
#define OCRISCV_H264_DEFAULT_QP 26

/* Return status codes for C API. */
#define OCRISCV_H264_OK               0
#define OCRISCV_H264_ERR_INVALID_ARG -1
#define OCRISCV_H264_ERR_NOMEM       -2
#define OCRISCV_H264_ERR_BUF_SMALL   -3
#define OCRISCV_H264_ERR_BITSTREAM   -4
#define OCRISCV_H264_ERR_UNSUPPORTED -5

typedef struct ocriscv_h264_encoder ocriscv_h264_encoder_t;
typedef struct ocriscv_h264_decoder ocriscv_h264_decoder_t;

/*
 * Fast SSE2 XRGB (0xFFRRGGBB / little-endian BGRX) -> RGBA8 (little-endian 0xFFBBGGRR,
 * memory bytes [R, G, B, 0xFF]) pixel band packer.
 */
void ocriscv_pack_xrgb_to_rgba_sse2(
    const uint32_t *src_xrgb,
    int width,
    int height,
    int src_stride,
    uint8_t *dst_rgba);

/*
 * Encoder lifecycle & frame encoding.
 * Outputs standard ITU-T H.264 Constrained Baseline (profile_idc=66, constraint_set1_flag=1)
 * Annex-B (00 00 00 01) bitstream (SPS+PPS+IDR on keyframes, non-IDR P-slice otherwise).
 */
ocriscv_h264_encoder_t *ocriscv_h264_encoder_create(int width, int height, int qp);
void ocriscv_h264_encoder_destroy(ocriscv_h264_encoder_t *enc);

/*
 * Encodes one XRGB (0xFFRRGGBB) frame into out_annexb[0..out_cap-1].
 * Returns number of bytes written (> 0) on success, or negative OCRISCV_H264_ERR_* on failure.
 */
int ocriscv_h264_encoder_encode_xrgb(
    ocriscv_h264_encoder_t *enc,
    const uint32_t *src_xrgb,
    int width,
    int height,
    int force_idr,
    int qp,
    uint8_t *out_annexb,
    int out_cap);

/*
 * Decoder lifecycle & frame decoding.
 * Strict bounds-validated ITU-T H.264 Constrained Baseline Annex-B decoder.
 */
ocriscv_h264_decoder_t *ocriscv_h264_decoder_create(void);
void ocriscv_h264_decoder_destroy(ocriscv_h264_decoder_t *dec);
void ocriscv_h264_decoder_reset(ocriscv_h264_decoder_t *dec);

/*
 * Decodes Annex-B NAL units (SPS, PPS, IDR, non-IDR P-slice) into internal YUV420p planes.
 * Returns:
 *   1 if a video frame was decoded (dimensions written to out_width/out_height if non-NULL),
 *   0 if valid non-VCL NALs (e.g. SPS/PPS only) were processed without a frame,
 *  <0 (OCRISCV_H264_ERR_*) on invalid/corrupt bitstream.
 */
int ocriscv_h264_decoder_decode_nal_stream(
    ocriscv_h264_decoder_t *dec,
    const uint8_t *annexb,
    int annexb_len,
    int *out_width,
    int *out_height);

/*
 * Converts the most recently decoded YUV420p frame to packed RGBA8 ([R,G,B,0xFF]) using SSE2.
 * dst_cap_bytes must be >= width * height * 4.
 * Returns OCRISCV_H264_OK on success or negative error code.
 */
int ocriscv_h264_decoder_to_rgba(
    const ocriscv_h264_decoder_t *dec,
    uint8_t *dst_rgba,
    int dst_cap_bytes);

/*
 * Converts the most recently decoded YUV420p frame to XRGB (0xFFRRGGBB) uint32_t array using SSE2.
 * dst_cap_pixels must be >= width * height.
 * Returns OCRISCV_H264_OK on success or negative error code.
 */
int ocriscv_h264_decoder_to_xrgb(
    const ocriscv_h264_decoder_t *dec,
    uint32_t *dst_xrgb,
    int dst_cap_pixels);

/*
 * Direct read-only access to the decoder's current reconstructed YUV420p planes (for verification
 * and PSNR/bit-exactness testing). Returns OCRISCV_H264_OK if a valid frame is available.
 */
int ocriscv_h264_decoder_get_yuv(
    const ocriscv_h264_decoder_t *dec,
    const uint8_t **out_y,
    int *out_y_stride,
    const uint8_t **out_cb,
    const uint8_t **out_cr,
    int *out_c_stride,
    int *out_width,
    int *out_height);

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_H264_H */

#include "aerovm_h264.h"

#if defined(__aarch64__)
#include "h264_neon.h"
#else
#include <emmintrin.h>
#endif
#include <limits.h>
#include <stdlib.h>
#include <string.h>



#include "h264/h264_common_inl.h"
#include "h264/h264_pred_cavlc_inl.h"
#include "h264/h264_enc_inl.h"

/* ============================================================================
 * Decoder Implementation (Strict Bounds-Validated Constrained Baseline)
 * ============================================================================ */

typedef struct {
    int valid;
    int profile_idc;
    int log2_max_frame_num_minus4;
    int pic_order_cnt_type;
    int log2_max_pic_order_cnt_lsb_minus4;
    int max_num_ref_frames;
    int mb_w;
    int mb_h;
    int crop_left;
    int crop_right;
    int crop_top;
    int crop_bottom;
    int disp_w;
    int disp_h;
} h264_sps_t;

typedef struct {
    int valid;
    int pic_init_qp;
    int chroma_qp_offset;
    int deblocking_control_present;
    int redundant_pic_cnt_present;
    int weighted_pred_flag;
    int num_ref_idx_l0_default_active_minus1;
    int bottom_field_pic_order_present;
} h264_pps_t;

struct aerovm_h264_decoder {
    h264_sps_t       sps;
    h264_pps_t       pps;
    int              has_frame;
    int              has_ref;
    int              last_in_ref;
    int              alloc_mb_w;
    int              alloc_mb_h;
    h264_yuv_frame_t cur_yuv;
    h264_yuv_frame_t ref_yuv;
    h264_mb_info_t  *mbs;
    uint8_t         *rbsp_buf;
    int              rbsp_cap;
};

aerovm_h264_decoder_t *aerovm_h264_decoder_create(void) {
    return (aerovm_h264_decoder_t *)calloc(1, sizeof(aerovm_h264_decoder_t));
}

void aerovm_h264_decoder_destroy(aerovm_h264_decoder_t *dec) {
    if (!dec) {
        return;
    }
    h264_yuv_free(&dec->cur_yuv);
    h264_yuv_free(&dec->ref_yuv);
    free(dec->mbs);
    free(dec->rbsp_buf);
    free(dec);
}

void aerovm_h264_decoder_reset(aerovm_h264_decoder_t *dec) {
    if (!dec) {
        return;
    }
    dec->has_frame = 0;
    dec->has_ref = 0;
    dec->last_in_ref = 0;
}

static int decoder_ensure_buffers(aerovm_h264_decoder_t *dec, int mb_w, int mb_h) {
    if (dec->alloc_mb_w == mb_w && dec->alloc_mb_h == mb_h && dec->mbs != NULL) {
        return AEROVM_H264_OK;
    }
    h264_yuv_free(&dec->cur_yuv);
    h264_yuv_free(&dec->ref_yuv);
    free(dec->mbs);
    dec->mbs = NULL;
    dec->alloc_mb_w = 0;
    dec->alloc_mb_h = 0;
    dec->has_frame = 0;
    dec->has_ref = 0;
    dec->last_in_ref = 0;
    dec->sps.valid = 0;

    int coded_w = mb_w << 4;
    int coded_h = mb_h << 4;
    int total_mbs = mb_w * mb_h;
    if (coded_w <= 0 || coded_w > AEROVM_H264_MAX_WIDTH ||
        coded_h <= 0 || coded_h > AEROVM_H264_MAX_HEIGHT ||
        total_mbs <= 0 || total_mbs > AEROVM_H264_MAX_MBS) {
        return AEROVM_H264_ERR_UNSUPPORTED;
    }

    dec->mbs = (h264_mb_info_t *)calloc((size_t)total_mbs, sizeof(h264_mb_info_t));
    if (!dec->mbs ||
        h264_yuv_alloc(&dec->cur_yuv, coded_w, coded_h) != AEROVM_H264_OK ||
        h264_yuv_alloc(&dec->ref_yuv, coded_w, coded_h) != AEROVM_H264_OK) {
        h264_yuv_free(&dec->cur_yuv);
        h264_yuv_free(&dec->ref_yuv);
        free(dec->mbs);
        dec->mbs = NULL;
        return AEROVM_H264_ERR_NOMEM;
    }
    dec->alloc_mb_w = mb_w;
    dec->alloc_mb_h = mb_h;
    return AEROVM_H264_OK;
}

static int parse_sps(aerovm_h264_decoder_t *dec, const uint8_t *rbsp, int rbsp_len) {
    h264_bs_r_t r;
    bsr_init(&r, rbsp, rbsp_len);

    h264_sps_t sps;
    memset(&sps, 0, sizeof(sps));

    sps.profile_idc = (int)bsr_read_bits(&r, 8);
    (void)bsr_read_bits(&r, 8); /* constraint flags */
    (void)bsr_read_bits(&r, 8); /* level_idc */
    uint32_t sps_id = bsr_read_ue(&r);
    if (r.error || sps_id > 31u) {
        return AEROVM_H264_ERR_BITSTREAM;
    }
    if (sps.profile_idc != 66 && sps.profile_idc != 77 && sps.profile_idc != 88) {
        /* Only Baseline / Main / Extended without high-profile chroma_format_idc syntax */
        return AEROVM_H264_ERR_UNSUPPORTED;
    }

    uint32_t l2_fn = bsr_read_ue(&r);
    if (r.error || l2_fn > 12u) {
        return AEROVM_H264_ERR_BITSTREAM;
    }
    sps.log2_max_frame_num_minus4 = (int)l2_fn;

    uint32_t poc_type = bsr_read_ue(&r);
    if (r.error || poc_type > 2u) {
        return AEROVM_H264_ERR_BITSTREAM;
    }
    sps.pic_order_cnt_type = (int)poc_type;
    if (poc_type == 0u) {
        uint32_t l2_poc = bsr_read_ue(&r);
        if (r.error || l2_poc > 12u) {
            return AEROVM_H264_ERR_BITSTREAM;
        }
        sps.log2_max_pic_order_cnt_lsb_minus4 = (int)l2_poc;
    } else if (poc_type == 1u) {
        (void)bsr_read_1(&r);
        (void)bsr_read_se(&r);
        (void)bsr_read_se(&r);
        uint32_t n_cycle = bsr_read_ue(&r);
        if (r.error || n_cycle > 255u) {
            return AEROVM_H264_ERR_BITSTREAM;
        }
        for (uint32_t i = 0; i < n_cycle; i++) {
            (void)bsr_read_se(&r);
        }
    }

    uint32_t max_ref = bsr_read_ue(&r);
    if (r.error || max_ref > 16u) {
        return AEROVM_H264_ERR_BITSTREAM;
    }
    sps.max_num_ref_frames = (int)max_ref;
    (void)bsr_read_1(&r); /* gaps_in_frame_num_value_allowed_flag */

    uint32_t w_m1 = bsr_read_ue(&r);
    uint32_t h_m1 = bsr_read_ue(&r);
    if (r.error || w_m1 >= (uint32_t)(AEROVM_H264_MAX_WIDTH / 16) ||
        h_m1 >= (uint32_t)(AEROVM_H264_MAX_HEIGHT / 16)) {
        return AEROVM_H264_ERR_UNSUPPORTED;
    }
    sps.mb_w = (int)w_m1 + 1;
    sps.mb_h = (int)h_m1 + 1;

    uint32_t frame_mbs_only = bsr_read_1(&r);
    if (r.error || frame_mbs_only != 1u) {
        return AEROVM_H264_ERR_UNSUPPORTED;
    }
    (void)bsr_read_1(&r); /* direct_8x8_inference_flag */

    uint32_t crop_flag = bsr_read_1(&r);
    if (crop_flag) {
        uint32_t cl = bsr_read_ue(&r);
        uint32_t cr = bsr_read_ue(&r);
        uint32_t ct = bsr_read_ue(&r);
        uint32_t cb = bsr_read_ue(&r);
        if (r.error || cl > 1024u || cr > 1024u || ct > 1024u || cb > 1024u) {
            return AEROVM_H264_ERR_BITSTREAM;
        }
        sps.crop_left = (int)cl * 2;
        sps.crop_right = (int)cr * 2;
        sps.crop_top = (int)ct * 2;
        sps.crop_bottom = (int)cb * 2;
    }

    int coded_w = sps.mb_w << 4;
    int coded_h = sps.mb_h << 4;
    sps.disp_w = coded_w - sps.crop_left - sps.crop_right;
    sps.disp_h = coded_h - sps.crop_top - sps.crop_bottom;
    if (r.error || sps.disp_w < AEROVM_H264_MIN_WIDTH || sps.disp_w > AEROVM_H264_MAX_WIDTH ||
        sps.disp_h < AEROVM_H264_MIN_HEIGHT || sps.disp_h > AEROVM_H264_MAX_HEIGHT ||
        sps.crop_left != 0 || sps.crop_top != 0) {
        return AEROVM_H264_ERR_BITSTREAM;
    }

    int alloc_rc = decoder_ensure_buffers(dec, sps.mb_w, sps.mb_h);
    if (alloc_rc != AEROVM_H264_OK) {
        return alloc_rc;
    }
    sps.valid = 1;
    dec->sps = sps;
    return AEROVM_H264_OK;
}

static int parse_pps(aerovm_h264_decoder_t *dec, const uint8_t *rbsp, int rbsp_len) {
    h264_bs_r_t r;
    bsr_init(&r, rbsp, rbsp_len);

    h264_pps_t pps;
    memset(&pps, 0, sizeof(pps));

    uint32_t pps_id = bsr_read_ue(&r);
    uint32_t sps_id = bsr_read_ue(&r);
    uint32_t entropy = bsr_read_1(&r);
    if (r.error || pps_id > 255u || sps_id > 31u || entropy != 0u) {
        return AEROVM_H264_ERR_UNSUPPORTED;
    }
    pps.bottom_field_pic_order_present = (int)bsr_read_1(&r);
    uint32_t num_sg_m1 = bsr_read_ue(&r);
    if (r.error || num_sg_m1 != 0u) {
        return AEROVM_H264_ERR_UNSUPPORTED;
    }
    uint32_t ref_l0 = bsr_read_ue(&r);
    uint32_t ref_l1 = bsr_read_ue(&r);
    if (r.error || ref_l0 > 31u || ref_l1 > 31u) {
        return AEROVM_H264_ERR_BITSTREAM;
    }
    pps.num_ref_idx_l0_default_active_minus1 = (int)ref_l0;
    pps.weighted_pred_flag = (int)bsr_read_1(&r);
    uint32_t wbipred = bsr_read_bits(&r, 2);
    if (r.error || pps.weighted_pred_flag != 0 || wbipred != 0u) {
        return AEROVM_H264_ERR_UNSUPPORTED;
    }
    int init_qp_m26 = bsr_read_se(&r);
    (void)bsr_read_se(&r); /* pic_init_qs_minus26 */
    int chroma_off = bsr_read_se(&r);
    if (r.error || init_qp_m26 < -26 || init_qp_m26 > 25 || chroma_off < -12 || chroma_off > 12) {
        return AEROVM_H264_ERR_BITSTREAM;
    }
    pps.pic_init_qp = 26 + init_qp_m26;
    pps.chroma_qp_offset = chroma_off;
    pps.deblocking_control_present = (int)bsr_read_1(&r);
    (void)bsr_read_1(&r); /* constrained_intra_pred_flag */
    pps.redundant_pic_cnt_present = (int)bsr_read_1(&r);
    if (r.error) {
        return AEROVM_H264_ERR_BITSTREAM;
    }
    pps.valid = 1;
    dec->pps = pps;
    return AEROVM_H264_OK;
}

static int decode_chroma_residual_and_add(
    h264_bs_r_t *r,
    aerovm_h264_decoder_t *dec,
    int mb_x,
    int mb_y,
    int cbp_chroma,
    int qpc,
    const uint8_t pred_cb[64],
    const uint8_t pred_cr[64]) {
    int mb_w = dec->sps.mb_w;
    int cx = mb_x << 3, cy = mb_y << 3;
    uint8_t *dst_cb = dec->cur_yuv.cb + (size_t)cy * (size_t)dec->cur_yuv.c_stride + cx;
    uint8_t *dst_cr = dec->cur_yuv.cr + (size_t)cy * (size_t)dec->cur_yuv.c_stride + cx;
    h264_mb_info_t *mi = &dec->mbs[mb_y * mb_w + mb_x];

    memset(mi->nz_cb, 0, 4);
    memset(mi->nz_cr, 0, 4);

    if (cbp_chroma == 0) {
        for (int row = 0; row < 8; row++) {
            memcpy(dst_cb + row * dec->cur_yuv.c_stride, pred_cb + row * 8, 8);
            memcpy(dst_cr + row * dec->cur_yuv.c_stride, pred_cr + row * 8, 8);
        }
        return 0;
    }

    int16_t dc_lvl[2][4];
    int16_t dc_rec[2][4];
    for (int p = 0; p < 2; p++) {
        if (cavlc_decode_block(r, dc_lvl[p], 4, -1) < 0) {
            return -1;
        }
        hadamard2x2_inv_dequant(dc_lvl[p], qpc, dc_rec[p]);
    }

    for (int p = 0; p < 2; p++) {
        uint8_t *dst_p = (p == 0) ? dst_cb : dst_cr;
        const uint8_t *pred_p = (p == 0) ? pred_cb : pred_cr;
        uint8_t *nz_arr = (p == 0) ? mi->nz_cb : mi->nz_cr;
        for (int b = 0; b < 4; b++) {
            int bx = (b & 1) * 4;
            int by = (b >> 1) * 4;
            int16_t deq[16];
            if (cbp_chroma == 2) {
                int16_t ac_lvl[16];
                ac_lvl[0] = 0;
                int nc = calc_nc_chroma(dec->mbs, mb_x, mb_y, mb_w, p, b & 1, b >> 1);
                int nz = cavlc_decode_block(r, ac_lvl + 1, 15, nc);
                if (nz < 0) {
                    return -1;
                }
                nz_arr[b] = (uint8_t)nz;
                dequant4x4_zz(ac_lvl, qpc, 1, deq);
            } else {
                memset(deq, 0, sizeof(deq));
            }
            deq[0] = dc_rec[p][b];
            idct4x4_add(deq, pred_p + by * 8 + bx, 8, dst_p + by * dec->cur_yuv.c_stride + bx, dec->cur_yuv.c_stride);
        }
    }
    return 0;
}

static int decode_slice(aerovm_h264_decoder_t *dec, uint8_t nal_ref_idc, uint8_t nal_type, const uint8_t *rbsp, int rbsp_len) {
    if (!dec->sps.valid || !dec->pps.valid || !dec->mbs) {
        return AEROVM_H264_ERR_BITSTREAM;
    }

    h264_bs_r_t r;
    bsr_init(&r, rbsp, rbsp_len);

    uint32_t first_mb = bsr_read_ue(&r);
    uint32_t slice_type_raw = bsr_read_ue(&r);
    uint32_t pps_id = bsr_read_ue(&r);
    if (r.error || first_mb != 0u || pps_id > 255u) {
        return AEROVM_H264_ERR_BITSTREAM;
    }

    int slice_type = (int)(slice_type_raw % 5u);
    if (slice_type != 0 && slice_type != 2) {
        return AEROVM_H264_ERR_UNSUPPORTED; /* Only I (2) and P (0) slices */
    }
    int is_p_slice = (slice_type == 0);
    if (is_p_slice && !dec->has_ref) {
        return AEROVM_H264_ERR_BITSTREAM;
    }

    int fn_bits = dec->sps.log2_max_frame_num_minus4 + 4;
    (void)bsr_read_bits(&r, fn_bits); /* frame_num */
    if (nal_type == 5) {
        (void)bsr_read_ue(&r); /* idr_pic_id */
    }
    if (dec->sps.pic_order_cnt_type == 0) {
        (void)bsr_read_bits(&r, dec->sps.log2_max_pic_order_cnt_lsb_minus4 + 4);
        if (dec->pps.bottom_field_pic_order_present) {
            (void)bsr_read_se(&r);
        }
    }
    if (dec->pps.redundant_pic_cnt_present) {
        (void)bsr_read_ue(&r);
    }

    int num_ref_l0_m1 = dec->pps.num_ref_idx_l0_default_active_minus1;
    if (is_p_slice) {
        uint32_t override_flag = bsr_read_1(&r);
        if (override_flag) {
            uint32_t nr = bsr_read_ue(&r);
            if (r.error || nr > 31u) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
            num_ref_l0_m1 = (int)nr;
        }
        /* ref_pic_list_modification */
        uint32_t mod_l0 = bsr_read_1(&r);
        if (mod_l0) {
            int guard = 0;
            int terminated = 0;
            while (!r.error && guard++ < 32) {
                uint32_t idc = bsr_read_ue(&r);
                if (idc == 3u) {
                    terminated = 1;
                    break;
                }
                if (idc <= 2u) {
                    (void)bsr_read_ue(&r);
                } else {
                    return AEROVM_H264_ERR_BITSTREAM;
                }
            }
            if (!terminated || r.error) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
        }
    }
    if (nal_ref_idc != 0) {
        if (nal_type == 5) {
            (void)bsr_read_1(&r); /* no_output_of_prior_pics_flag */
            (void)bsr_read_1(&r); /* long_term_reference_flag */
        } else {
            uint32_t mmco_flag = bsr_read_1(&r);
            if (mmco_flag) {
                int guard = 0;
                int terminated = 0;
                while (!r.error && guard++ < 32) {
                    uint32_t op = bsr_read_ue(&r);
                    if (op == 0u) {
                        terminated = 1;
                        break;
                    }
                    if (op > 6u) {
                        return AEROVM_H264_ERR_BITSTREAM;
                    }
                    if (op == 1u || op == 3u) (void)bsr_read_ue(&r);
                    if (op == 2u) (void)bsr_read_ue(&r);
                    if (op == 3u || op == 6u) (void)bsr_read_ue(&r);
                    if (op == 4u) (void)bsr_read_ue(&r);
                }
                if (!terminated || r.error) {
                    return AEROVM_H264_ERR_BITSTREAM;
                }
            }
        }
    }

    int qp_delta = bsr_read_se(&r);
    int cur_qp = dec->pps.pic_init_qp + qp_delta;
    if (r.error || cur_qp < 0 || cur_qp > 51) {
        return AEROVM_H264_ERR_BITSTREAM;
    }

    if (dec->pps.deblocking_control_present) {
        uint32_t deblock_idc = bsr_read_ue(&r);
        if (r.error || deblock_idc > 2u) {
            return AEROVM_H264_ERR_BITSTREAM;
        }
        if (deblock_idc != 1u) {
            (void)bsr_read_se(&r); /* alpha */
            (void)bsr_read_se(&r); /* beta */
        }
    }
    if (r.error) {
        return AEROVM_H264_ERR_BITSTREAM;
    }

    int mb_w = dec->sps.mb_w;
    int mb_h = dec->sps.mb_h;
    int total_mbs = mb_w * mb_h;
    int coded_w = mb_w << 4;
    int coded_h = mb_h << 4;
    int mb_idx = 0;

    while (mb_idx < total_mbs) {
        if (is_p_slice) {
            uint32_t skip_run = bsr_read_ue(&r);
            if (r.error || skip_run > (uint32_t)(total_mbs - mb_idx)) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
            for (uint32_t s = 0; s < skip_run; s++, mb_idx++) {
                int mb_x = mb_idx % mb_w;
                int mb_y = mb_idx / mb_w;
                int sx = 0, sy = 0;
                derive_mv_skip(dec->mbs, mb_x, mb_y, mb_w, &sx, &sy);
                int px = mb_x << 4, py = mb_y << 4;
                int cx = mb_x << 3, cy = mb_y << 3;
                mc_luma_rect(dec->ref_yuv.y, dec->ref_yuv.y_stride, coded_w, coded_h,
                             px, py, 16, 16, sx, sy,
                             dec->cur_yuv.y + (size_t)py * (size_t)dec->cur_yuv.y_stride + px, dec->cur_yuv.y_stride);
                mc_chroma_rect(dec->ref_yuv.cb, dec->ref_yuv.c_stride, coded_w >> 1, coded_h >> 1,
                               cx, cy, 8, 8, sx, sy,
                               dec->cur_yuv.cb + (size_t)cy * (size_t)dec->cur_yuv.c_stride + cx, dec->cur_yuv.c_stride);
                mc_chroma_rect(dec->ref_yuv.cr, dec->ref_yuv.c_stride, coded_w >> 1, coded_h >> 1,
                               cx, cy, 8, 8, sx, sy,
                               dec->cur_yuv.cr + (size_t)cy * (size_t)dec->cur_yuv.c_stride + cx, dec->cur_yuv.c_stride);

                h264_mb_info_t *mi = &dec->mbs[mb_idx];
                mi->mb_class = 0;
                mi->mvx = (int16_t)sx;
                mi->mvy = (int16_t)sy;
                memset(mi->nz_y, 0, 16);
                memset(mi->nz_cb, 0, 4);
                memset(mi->nz_cr, 0, 4);
                memset(mi->i4_mode, 2, 16);
            }
            if (mb_idx >= total_mbs) {
                break;
            }
        }

        int mb_x = mb_idx % mb_w;
        int mb_y = mb_idx / mb_w;
        int px = mb_x << 4, py = mb_y << 4;
        int cx = mb_x << 3, cy = mb_y << 3;
        uint8_t *dst_y = dec->cur_yuv.y + (size_t)py * (size_t)dec->cur_yuv.y_stride + px;
        uint8_t *dst_cb = dec->cur_yuv.cb + (size_t)cy * (size_t)dec->cur_yuv.c_stride + cx;
        uint8_t *dst_cr = dec->cur_yuv.cr + (size_t)cy * (size_t)dec->cur_yuv.c_stride + cx;
        h264_mb_info_t *mi = &dec->mbs[mb_idx];

        uint32_t raw_mb_type = bsr_read_ue(&r);
        if (r.error) {
            return AEROVM_H264_ERR_BITSTREAM;
        }

        int is_intra_mb = !is_p_slice || (raw_mb_type >= 5u);
        if (is_intra_mb) {
            uint32_t itype = is_p_slice ? (raw_mb_type - 5u) : raw_mb_type;
            if (itype > 25u) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
            if (itype == 25u) {
                /* I_PCM */
                bsr_align_byte(&r);
                if (bsr_bits_left(&r) < (256 + 64 + 64) * 8) {
                    return AEROVM_H264_ERR_BITSTREAM;
                }
                for (int row = 0; row < 16; row++) {
                    for (int col = 0; col < 16; col++) {
                        dst_y[row * dec->cur_yuv.y_stride + col] = (uint8_t)bsr_read_bits(&r, 8);
                    }
                }
                for (int row = 0; row < 8; row++) {
                    for (int col = 0; col < 8; col++) {
                        dst_cb[row * dec->cur_yuv.c_stride + col] = (uint8_t)bsr_read_bits(&r, 8);
                    }
                }
                for (int row = 0; row < 8; row++) {
                    for (int col = 0; col < 8; col++) {
                        dst_cr[row * dec->cur_yuv.c_stride + col] = (uint8_t)bsr_read_bits(&r, 8);
                    }
                }
                mi->mb_class = 3;
                mi->mvx = 0;
                mi->mvy = 0;
                memset(mi->nz_y, 16, 16);
                memset(mi->nz_cb, 16, 4);
                memset(mi->nz_cr, 16, 4);
                memset(mi->i4_mode, 2, 16);
                mb_idx++;
                continue;
            }

            if (itype == 0u) {
                /* I_4x4 */
                mi->mb_class = 1;
                mi->mvx = 0;
                mi->mvy = 0;
                memset(mi->nz_y, 0, 16);

                int modes[16];
                for (int zi = 0; zi < 16; zi++) {
                    int bx = BLOCK_4X4_X[zi];
                    int by = BLOCK_4X4_Y[zi];
                    int mpm = calc_i4x4_mpm(dec->mbs, mb_x, mb_y, mb_w, bx, by);
                    uint32_t prev_flag = bsr_read_1(&r);
                    int m;
                    if (prev_flag) {
                        m = mpm;
                    } else {
                        int rem = (int)bsr_read_bits(&r, 3);
                        m = (rem < mpm) ? rem : (rem + 1);
                    }
                    if (r.error || m < 0 || m > 8) {
                        return AEROVM_H264_ERR_BITSTREAM;
                    }
                    modes[zi] = m;
                    mi->i4_mode[by * 4 + bx] = (uint8_t)m;
                }
                uint32_t cmode = bsr_read_ue(&r);
                uint32_t cbp_code = bsr_read_ue(&r);
                if (r.error || cmode > 3u || cbp_code >= 48u) {
                    return AEROVM_H264_ERR_BITSTREAM;
                }
                int cbp = CBP_INTRA_DECODE[cbp_code];
                int cbp_luma = cbp & 15;
                int cbp_chroma = cbp >> 4;
                if (cbp != 0) {
                    int dqp = bsr_read_se(&r);
                    if (r.error || dqp < -26 || dqp > 25) {
                        return AEROVM_H264_ERR_BITSTREAM;
                    }
                    cur_qp = ((cur_qp + dqp) % 52 + 52) % 52;
                }
                int qpc = QPC_TABLE[h264_clip_i(cur_qp + dec->pps.chroma_qp_offset, 0, 51)];

                for (int zi = 0; zi < 16; zi++) {
                    int bx = BLOCK_4X4_X[zi];
                    int by = BLOCK_4X4_Y[zi];
                    int avail_top = (by > 0) || (mb_y > 0);
                    int avail_left = (bx > 0) || (mb_x > 0);
                    int avail_tr = i4x4_avail_tr(zi, mb_x, mb_y, mb_w);
                    uint8_t *blk = dst_y + (by * 4) * dec->cur_yuv.y_stride + bx * 4;
                    uint8_t pred[16];
                    pred_i4x4(modes[zi], blk, dec->cur_yuv.y_stride, avail_top, avail_left, avail_tr, pred);

                    if ((cbp_luma & (1 << (zi >> 2))) != 0) {
                        int16_t lvl[16], deq[16];
                        int nc = calc_nc_luma(dec->mbs, mb_x, mb_y, mb_w, bx, by);
                        int nz = cavlc_decode_block(&r, lvl, 16, nc);
                        if (nz < 0) {
                            return AEROVM_H264_ERR_BITSTREAM;
                        }
                        mi->nz_y[by * 4 + bx] = (uint8_t)nz;
                        if (nz > 0) {
                            dequant4x4_zz(lvl, cur_qp, 0, deq);
                            idct4x4_add(deq, pred, 4, blk, dec->cur_yuv.y_stride);
                        } else {
                            for (int row = 0; row < 4; row++) {
                                memcpy(blk + row * dec->cur_yuv.y_stride, pred + row * 4, 4);
                            }
                        }
                    } else {
                        for (int row = 0; row < 4; row++) {
                            memcpy(blk + row * dec->cur_yuv.y_stride, pred + row * 4, 4);
                        }
                    }
                }

                uint8_t pred_cb[64], pred_cr[64];
                pred_chroma8x8((int)cmode, dst_cb, dec->cur_yuv.c_stride, mb_y > 0, mb_x > 0, pred_cb);
                pred_chroma8x8((int)cmode, dst_cr, dec->cur_yuv.c_stride, mb_y > 0, mb_x > 0, pred_cr);
                if (decode_chroma_residual_and_add(&r, dec, mb_x, mb_y, cbp_chroma, qpc, pred_cb, pred_cr) < 0) {
                    return AEROVM_H264_ERR_BITSTREAM;
                }
                mb_idx++;
                continue;
            }

            /* I_16x16 (itype 1..24) */
            int t = (int)itype - 1;
            int pred_mode = t & 3;
            int cbp_chroma = (t / 4) % 3;
            int cbp_luma = (t >= 12) ? 15 : 0;

            uint32_t cmode = bsr_read_ue(&r);
            int dqp = bsr_read_se(&r);
            if (r.error || cmode > 3u || dqp < -26 || dqp > 25) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
            cur_qp = ((cur_qp + dqp) % 52 + 52) % 52;
            int qpc = QPC_TABLE[h264_clip_i(cur_qp + dec->pps.chroma_qp_offset, 0, 51)];

            mi->mb_class = 2;
            mi->mvx = 0;
            mi->mvy = 0;
            memset(mi->nz_y, 0, 16);
            memset(mi->i4_mode, 2, 16);

            uint8_t pred_y[256];
            pred_i16x16(pred_mode, dst_y, dec->cur_yuv.y_stride, mb_y > 0, mb_x > 0, pred_y);

            int16_t dc_lvl[16], dc_rec[16];
            int nc_dc = calc_nc_luma(dec->mbs, mb_x, mb_y, mb_w, 0, 0);
            if (cavlc_decode_block(&r, dc_lvl, 16, nc_dc) < 0) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
            hadamard4x4_inv_dequant(dc_lvl, cur_qp, dc_rec);

            for (int zi = 0; zi < 16; zi++) {
                int bx = BLOCK_4X4_X[zi];
                int by = BLOCK_4X4_Y[zi];
                int16_t deq[16];
                if (cbp_luma != 0) {
                    int16_t ac_lvl[16];
                    ac_lvl[0] = 0;
                    int nc = calc_nc_luma(dec->mbs, mb_x, mb_y, mb_w, bx, by);
                    int nz = cavlc_decode_block(&r, ac_lvl + 1, 15, nc);
                    if (nz < 0) {
                        return AEROVM_H264_ERR_BITSTREAM;
                    }
                    mi->nz_y[by * 4 + bx] = (uint8_t)nz;
                    dequant4x4_zz(ac_lvl, cur_qp, 1, deq);
                } else {
                    memset(deq, 0, sizeof(deq));
                }
                deq[0] = dc_rec[by * 4 + bx];
                idct4x4_add(deq, pred_y + (by * 4) * 16 + bx * 4, 16,
                            dst_y + (by * 4) * dec->cur_yuv.y_stride + bx * 4, dec->cur_yuv.y_stride);
            }

            uint8_t pred_cb[64], pred_cr[64];
            pred_chroma8x8((int)cmode, dst_cb, dec->cur_yuv.c_stride, mb_y > 0, mb_x > 0, pred_cb);
            pred_chroma8x8((int)cmode, dst_cr, dec->cur_yuv.c_stride, mb_y > 0, mb_x > 0, pred_cr);
            if (decode_chroma_residual_and_add(&r, dec, mb_x, mb_y, cbp_chroma, qpc, pred_cb, pred_cr) < 0) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
            mb_idx++;
            continue;
        }

        /* Inter MB in P-slice: support P_L0_16x16 (mb_type == 0) */
        if (raw_mb_type != 0u) {
            return AEROVM_H264_ERR_UNSUPPORTED;
        }
        if (num_ref_l0_m1 > 0) {
            uint32_t ridx = (num_ref_l0_m1 == 1) ? (1u - bsr_read_1(&r)) : bsr_read_ue(&r);
            if (r.error || ridx != 0u) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
        }

        int mvpx_q = 0, mvpy_q = 0;
        derive_mvp_16x16(dec->mbs, mb_x, mb_y, mb_w, &mvpx_q, &mvpy_q);
        int mvdx = bsr_read_se(&r);
        int mvdy = bsr_read_se(&r);
        uint32_t cbp_code = bsr_read_ue(&r);
        if (r.error || cbp_code >= 48u) {
            return AEROVM_H264_ERR_BITSTREAM;
        }
        int mvx_q = h264_clip_i(mvpx_q + mvdx, -8192, 8192);
        int mvy_q = h264_clip_i(mvpy_q + mvdy, -8192, 8192);

        int cbp = CBP_INTER_DECODE[cbp_code];
        int cbp_luma = cbp & 15;
        int cbp_chroma = cbp >> 4;
        if (cbp != 0) {
            int dqp = bsr_read_se(&r);
            if (r.error || dqp < -26 || dqp > 25) {
                return AEROVM_H264_ERR_BITSTREAM;
            }
            cur_qp = ((cur_qp + dqp) % 52 + 52) % 52;
        }
        int qpc = QPC_TABLE[h264_clip_i(cur_qp + dec->pps.chroma_qp_offset, 0, 51)];

        mi->mb_class = 0;
        mi->mvx = (int16_t)mvx_q;
        mi->mvy = (int16_t)mvy_q;
        memset(mi->nz_y, 0, 16);
        memset(mi->i4_mode, 2, 16);

        uint8_t pred_y[256], pred_cb[64], pred_cr[64];
        mc_luma_rect(dec->ref_yuv.y, dec->ref_yuv.y_stride, coded_w, coded_h, px, py, 16, 16, mvx_q, mvy_q, pred_y, 16);
        mc_chroma_rect(dec->ref_yuv.cb, dec->ref_yuv.c_stride, coded_w >> 1, coded_h >> 1, cx, cy, 8, 8, mvx_q, mvy_q, pred_cb, 8);
        mc_chroma_rect(dec->ref_yuv.cr, dec->ref_yuv.c_stride, coded_w >> 1, coded_h >> 1, cx, cy, 8, 8, mvx_q, mvy_q, pred_cr, 8);

        for (int zi = 0; zi < 16; zi++) {
            int bx = BLOCK_4X4_X[zi];
            int by = BLOCK_4X4_Y[zi];
            const uint8_t *pblk = pred_y + (by * 4) * 16 + bx * 4;
            uint8_t *dblk = dst_y + (by * 4) * dec->cur_yuv.y_stride + bx * 4;
            if ((cbp_luma & (1 << (zi >> 2))) != 0) {
                int16_t lvl[16], deq[16];
                int nc = calc_nc_luma(dec->mbs, mb_x, mb_y, mb_w, bx, by);
                int nz = cavlc_decode_block(&r, lvl, 16, nc);
                if (nz < 0) {
                    return AEROVM_H264_ERR_BITSTREAM;
                }
                mi->nz_y[by * 4 + bx] = (uint8_t)nz;
                if (nz > 0) {
                    dequant4x4_zz(lvl, cur_qp, 0, deq);
                    idct4x4_add(deq, pblk, 16, dblk, dec->cur_yuv.y_stride);
                } else {
                    for (int row = 0; row < 4; row++) {
                        memcpy(dblk + row * dec->cur_yuv.y_stride, pblk + row * 16, 4);
                    }
                }
            } else {
                for (int row = 0; row < 4; row++) {
                    memcpy(dblk + row * dec->cur_yuv.y_stride, pblk + row * 16, 4);
                }
            }
        }

        if (decode_chroma_residual_and_add(&r, dec, mb_x, mb_y, cbp_chroma, qpc, pred_cb, pred_cr) < 0) {
            return AEROVM_H264_ERR_BITSTREAM;
        }
        mb_idx++;
    }

    if (r.error) {
        return AEROVM_H264_ERR_BITSTREAM;
    }

    /* Pad reconstructed frame and promote to reference frame (matching encoder bit-for-bit!). */
    h264_yuv_pad(&dec->cur_yuv);
    if (nal_ref_idc != 0) {
        h264_yuv_frame_t tmp_f = dec->ref_yuv;
        dec->ref_yuv = dec->cur_yuv;
        dec->cur_yuv = tmp_f;
        dec->has_ref = 1;
        dec->last_in_ref = 1;
    } else {
        dec->last_in_ref = 0;
    }
    dec->has_frame = 1;
    return 1;
}

static int find_start_code(const uint8_t *data, int len, int start, int *sc_len) {
    for (int i = start; i + 2 < len; i++) {
        if (data[i] == 0x00 && data[i + 1] == 0x00) {
            if (data[i + 2] == 0x01) {
                *sc_len = 3;
                return i;
            }
            if (i + 3 < len && data[i + 2] == 0x00 && data[i + 3] == 0x01) {
                *sc_len = 4;
                return i;
            }
        }
    }
    return -1;
}

static int ebsp_to_rbsp(const uint8_t *src, int src_len, uint8_t *dst) {
    int out = 0;
    int zeros = 0;
    for (int i = 0; i < src_len; i++) {
        uint8_t b = src[i];
        if (zeros == 2 && b == 0x03) {
            zeros = 0;
            continue;
        }
        dst[out++] = b;
        if (b == 0x00) {
            zeros++;
        } else {
            zeros = 0;
        }
    }
    return out;
}

int aerovm_h264_decoder_decode_nal_stream(
    aerovm_h264_decoder_t *dec,
    const uint8_t *annexb,
    int annexb_len,
    int *out_width,
    int *out_height) {
    if (!dec || !annexb || annexb_len < 4 || annexb_len > 16 * 1024 * 1024) {
        return AEROVM_H264_ERR_INVALID_ARG;
    }

    if (dec->rbsp_cap < annexb_len) {
        int new_cap = annexb_len + 1024;
        uint8_t *nb = (uint8_t *)realloc(dec->rbsp_buf, (size_t)new_cap);
        if (!nb) {
            return AEROVM_H264_ERR_NOMEM;
        }
        dec->rbsp_buf = nb;
        dec->rbsp_cap = new_cap;
    }

    int sc_len = 0;
    int pos = find_start_code(annexb, annexb_len, 0, &sc_len);
    if (pos < 0) {
        return AEROVM_H264_ERR_BITSTREAM;
    }

    int decoded_frame = 0;
    while (pos >= 0) {
        int nal_start = pos + sc_len;
        int next_sc_len = 0;
        int next_pos = find_start_code(annexb, annexb_len, nal_start, &next_sc_len);
        int nal_end = (next_pos >= 0) ? next_pos : annexb_len;

        /* Trim trailing zero bytes before next start code */
        while (nal_end > nal_start && annexb[nal_end - 1] == 0x00) {
            nal_end--;
        }

        if (nal_end > nal_start) {
            uint8_t hdr = annexb[nal_start];
            if ((hdr & 0x80) != 0) {
                return AEROVM_H264_ERR_BITSTREAM; /* forbidden_zero_bit must be 0 */
            }
            uint8_t nal_ref_idc = (uint8_t)((hdr >> 5) & 3u);
            uint8_t nal_type = (uint8_t)(hdr & 0x1Fu);
            int rbsp_len = ebsp_to_rbsp(annexb + nal_start + 1, nal_end - nal_start - 1, dec->rbsp_buf);

            int rc = AEROVM_H264_OK;
            if (nal_type == 7) {
                rc = parse_sps(dec, dec->rbsp_buf, rbsp_len);
            } else if (nal_type == 8) {
                rc = parse_pps(dec, dec->rbsp_buf, rbsp_len);
            } else if (nal_type == 5 || nal_type == 1) {
                rc = decode_slice(dec, nal_ref_idc, nal_type, dec->rbsp_buf, rbsp_len);
                if (rc == 1) {
                    decoded_frame = 1;
                }
            }
            if (rc < 0) {
                return rc;
            }
        }

        pos = next_pos;
        sc_len = next_sc_len;
    }

    if (decoded_frame) {
        if (out_width) *out_width = dec->sps.disp_w;
        if (out_height) *out_height = dec->sps.disp_h;
        return 1;
    }
    return 0;
}

static const h264_yuv_frame_t *decoder_active_frame(const aerovm_h264_decoder_t *dec) {
    if (!dec || !dec->has_frame || !dec->sps.valid) {
        return NULL;
    }
    return dec->last_in_ref ? &dec->ref_yuv : &dec->cur_yuv;
}

int aerovm_h264_decoder_to_rgba(const aerovm_h264_decoder_t *dec, uint8_t *dst_rgba, int dst_cap_bytes) {
    const h264_yuv_frame_t *f = decoder_active_frame(dec);
    if (!f || !dst_rgba) {
        return AEROVM_H264_ERR_INVALID_ARG;
    }
    int w = dec->sps.disp_w;
    int h = dec->sps.disp_h;
    int64_t need = (int64_t)w * (int64_t)h * 4;
    if (need <= 0 || need > (int64_t)dst_cap_bytes) {
        return AEROVM_H264_ERR_BUF_SMALL;
    }
    yuv420_to_rgb32_sse2(f->y, f->y_stride, f->cb, f->cr, f->c_stride, w, h, dst_rgba, 1);
    return AEROVM_H264_OK;
}

int aerovm_h264_decoder_to_xrgb(const aerovm_h264_decoder_t *dec, uint32_t *dst_xrgb, int dst_cap_pixels) {
    const h264_yuv_frame_t *f = decoder_active_frame(dec);
    if (!f || !dst_xrgb) {
        return AEROVM_H264_ERR_INVALID_ARG;
    }
    int w = dec->sps.disp_w;
    int h = dec->sps.disp_h;
    int64_t need = (int64_t)w * (int64_t)h;
    if (need <= 0 || need > (int64_t)dst_cap_pixels) {
        return AEROVM_H264_ERR_BUF_SMALL;
    }
    yuv420_to_rgb32_sse2(f->y, f->y_stride, f->cb, f->cr, f->c_stride, w, h, (uint8_t *)dst_xrgb, 0);
    return AEROVM_H264_OK;
}

int aerovm_h264_decoder_get_yuv(
    const aerovm_h264_decoder_t *dec,
    const uint8_t **out_y,
    int *out_y_stride,
    const uint8_t **out_cb,
    const uint8_t **out_cr,
    int *out_c_stride,
    int *out_width,
    int *out_height) {
    const h264_yuv_frame_t *f = decoder_active_frame(dec);
    if (!f) {
        return AEROVM_H264_ERR_INVALID_ARG;
    }
    if (out_y) *out_y = f->y;
    if (out_y_stride) *out_y_stride = f->y_stride;
    if (out_cb) *out_cb = f->cb;
    if (out_cr) *out_cr = f->cr;
    if (out_c_stride) *out_c_stride = f->c_stride;
    if (out_width) *out_width = dec->sps.disp_w;
    if (out_height) *out_height = dec->sps.disp_h;
    return AEROVM_H264_OK;
}

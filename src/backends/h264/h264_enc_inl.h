/* H.264 Constrained Baseline I/P-slice encoder implementation. */
/* ============================================================================
 * Encoder Implementation
 * ============================================================================ */

struct aerovm_h264_encoder {
    int              width;
    int              height;
    int              mb_w;
    int              mb_h;
    int              coded_w;
    int              coded_h;
    int              default_qp;
    int              has_ref;
    int              frame_num;
    int              idr_pic_id;
    h264_yuv_frame_t src_yuv;
    h264_yuv_frame_t rec_yuv;
    h264_yuv_frame_t ref_yuv;
    h264_mb_info_t  *mbs;
    uint8_t         *rbsp_buf;
    int              rbsp_cap;
};

aerovm_h264_encoder_t *aerovm_h264_encoder_create(int width, int height, int qp) {
    if (width < AEROVM_H264_MIN_WIDTH || width > AEROVM_H264_MAX_WIDTH ||
        height < AEROVM_H264_MIN_HEIGHT || height > AEROVM_H264_MAX_HEIGHT) {
        return NULL;
    }
    aerovm_h264_encoder_t *enc = (aerovm_h264_encoder_t *)calloc(1, sizeof(*enc));
    if (!enc) {
        return NULL;
    }
    enc->width = width;
    enc->height = height;
    enc->mb_w = (width + 15) >> 4;
    enc->mb_h = (height + 15) >> 4;
    enc->coded_w = enc->mb_w << 4;
    enc->coded_h = enc->mb_h << 4;
    enc->default_qp = h264_clip_i(qp, AEROVM_H264_MIN_QP, AEROVM_H264_MAX_QP);

    int total_mbs = enc->mb_w * enc->mb_h;
    enc->mbs = (h264_mb_info_t *)calloc((size_t)total_mbs, sizeof(h264_mb_info_t));
    enc->rbsp_cap = total_mbs * 512 + 4096;
    enc->rbsp_buf = (uint8_t *)malloc((size_t)enc->rbsp_cap);

    if (!enc->mbs || !enc->rbsp_buf ||
        h264_yuv_alloc(&enc->src_yuv, enc->coded_w, enc->coded_h) != AEROVM_H264_OK ||
        h264_yuv_alloc(&enc->rec_yuv, enc->coded_w, enc->coded_h) != AEROVM_H264_OK ||
        h264_yuv_alloc(&enc->ref_yuv, enc->coded_w, enc->coded_h) != AEROVM_H264_OK) {
        aerovm_h264_encoder_destroy(enc);
        return NULL;
    }
    return enc;
}

void aerovm_h264_encoder_destroy(aerovm_h264_encoder_t *enc) {
    if (!enc) {
        return;
    }
    h264_yuv_free(&enc->src_yuv);
    h264_yuv_free(&enc->rec_yuv);
    h264_yuv_free(&enc->ref_yuv);
    free(enc->mbs);
    free(enc->rbsp_buf);
    free(enc);
}

static int encode_sps_rbsp(const aerovm_h264_encoder_t *enc, uint8_t *rbsp, int cap) {
    h264_bs_w_t w;
    bsw_init(&w, rbsp, cap);

    int total_mbs = enc->mb_w * enc->mb_h;
    uint32_t level_idc = (total_mbs <= 8704) ? 42u : ((total_mbs <= 22080) ? 50u : 51u);

    bsw_put_bits(&w, 66u, 8);       /* profile_idc = 66 (Baseline) */
    bsw_put_1(&w, 1);               /* constraint_set0_flag = 1 */
    bsw_put_1(&w, 1);               /* constraint_set1_flag = 1 (Constrained Baseline) */
    bsw_put_1(&w, 0);               /* constraint_set2_flag */
    bsw_put_1(&w, 0);               /* constraint_set3_flag */
    bsw_put_1(&w, 0);               /* constraint_set4_flag */
    bsw_put_1(&w, 0);               /* constraint_set5_flag */
    bsw_put_bits(&w, 0u, 2);        /* reserved_zero_2bits */
    bsw_put_bits(&w, level_idc, 8); /* level_idc (4.2 / 5.0 / 5.1) */
    bsw_put_ue(&w, 0u);             /* seq_parameter_set_id = 0 */
    bsw_put_ue(&w, 0u);             /* log2_max_frame_num_minus4 = 0 (frame_num 4 bits) */
    bsw_put_ue(&w, 2u);             /* pic_order_cnt_type = 2 (no B-frames, zero POC slice overhead) */
    bsw_put_ue(&w, 1u);             /* max_num_ref_frames = 1 */
    bsw_put_1(&w, 0);               /* gaps_in_frame_num_value_allowed_flag = 0 */
    bsw_put_ue(&w, (uint32_t)(enc->mb_w - 1));
    bsw_put_ue(&w, (uint32_t)(enc->mb_h - 1));
    bsw_put_1(&w, 1);               /* frame_mbs_only_flag = 1 */
    bsw_put_1(&w, 1);               /* direct_8x8_inference_flag = 1 */

    int disp_w = (enc->width + 1) & ~1;
    int disp_h = (enc->height + 1) & ~1;
    int crop_r = (enc->coded_w - disp_w) >> 1;
    int crop_b = (enc->coded_h - disp_h) >> 1;
    if (crop_r > 0 || crop_b > 0) {
        bsw_put_1(&w, 1);           /* frame_cropping_flag = 1 */
        bsw_put_ue(&w, 0u);         /* left */
        bsw_put_ue(&w, (uint32_t)crop_r);
        bsw_put_ue(&w, 0u);         /* top */
        bsw_put_ue(&w, (uint32_t)crop_b);
    } else {
        bsw_put_1(&w, 0);           /* frame_cropping_flag = 0 */
    }

    /* VUI: signal full-range BT.601 so FFmpeg and players match exact PC RGB colors */
    bsw_put_1(&w, 1);               /* vui_parameters_present_flag = 1 */
    bsw_put_1(&w, 0);               /* aspect_ratio_info_present_flag */
    bsw_put_1(&w, 0);               /* overscan_info_present_flag */
    bsw_put_1(&w, 1);               /* video_signal_type_present_flag */
    bsw_put_bits(&w, 5u, 3);        /* video_format = 5 (unspecified) */
    bsw_put_1(&w, 1);               /* video_full_range_flag = 1 (0..255) */
    bsw_put_1(&w, 1);               /* colour_description_present_flag */
    bsw_put_bits(&w, 1u, 8);        /* colour_primaries = 1 (BT.709/sRGB) */
    bsw_put_bits(&w, 1u, 8);        /* transfer_characteristics = 1 */
    bsw_put_bits(&w, 6u, 8);        /* matrix_coefficients = 6 (BT.601) */
    bsw_put_1(&w, 0);               /* chroma_loc_info_present_flag */
    bsw_put_1(&w, 0);               /* timing_info_present_flag */
    bsw_put_1(&w, 0);               /* nal_hrd_parameters_present_flag */
    bsw_put_1(&w, 0);               /* vcl_hrd_parameters_present_flag */
    bsw_put_1(&w, 0);               /* pic_struct_present_flag */
    bsw_put_1(&w, 0);               /* bitstream_restriction_flag */

    bsw_rbsp_trailing_bits(&w);
    return w.overflow ? AEROVM_H264_ERR_BUF_SMALL : bsw_len_bytes(&w);
}

static int encode_pps_rbsp(uint8_t *rbsp, int cap) {
    h264_bs_w_t w;
    bsw_init(&w, rbsp, cap);

    bsw_put_ue(&w, 0u);  /* pic_parameter_set_id = 0 */
    bsw_put_ue(&w, 0u);  /* seq_parameter_set_id = 0 */
    bsw_put_1(&w, 0);    /* entropy_coding_mode_flag = 0 (CAVLC) */
    bsw_put_1(&w, 0);    /* bottom_field_pic_order_in_frame_present_flag = 0 */
    bsw_put_ue(&w, 0u);  /* num_slice_groups_minus1 = 0 */
    bsw_put_ue(&w, 0u);  /* num_ref_idx_l0_default_active_minus1 = 0 */
    bsw_put_ue(&w, 0u);  /* num_ref_idx_l1_default_active_minus1 = 0 */
    bsw_put_1(&w, 0);    /* weighted_pred_flag = 0 */
    bsw_put_bits(&w, 0u, 2); /* weighted_bipred_idc = 0 */
    bsw_put_se(&w, 0);   /* pic_init_qp_minus26 = 0 */
    bsw_put_se(&w, 0);   /* pic_init_qs_minus26 = 0 */
    bsw_put_se(&w, 0);   /* chroma_qp_index_offset = 0 */
    bsw_put_1(&w, 1);    /* deblocking_filter_control_present_flag = 1 */
    bsw_put_1(&w, 0);    /* constrained_intra_pred_flag = 0 */
    bsw_put_1(&w, 0);    /* redundant_pic_cnt_present_flag = 0 */

    bsw_rbsp_trailing_bits(&w);
    return w.overflow ? AEROVM_H264_ERR_BUF_SMALL : bsw_len_bytes(&w);
}

/* Helper: choose best intra chroma 8x8 mode & quantize/reconstruct chroma residual. */
static void encode_chroma_intra_or_inter(
    const uint8_t *src_cb,
    const uint8_t *src_cr,
    int src_c_stride,
    uint8_t *rec_cb,
    uint8_t *rec_cr,
    int rec_c_stride,
    const uint8_t pred_cb_in[64],
    const uint8_t pred_cr_in[64],
    int is_intra,
    int avail_top,
    int avail_left,
    int qpc,
    int *out_chroma_mode,
    int *out_cbp_chroma,
    int16_t out_dc_cb[4],
    int16_t out_dc_cr[4],
    int16_t out_ac_cb[4][16],
    int16_t out_ac_cr[4][16],
    uint8_t out_nz_cb[4],
    uint8_t out_nz_cr[4]) {
    uint8_t pred_cb[64], pred_cr[64];

    if (is_intra) {
        int best_mode = 0;
        int best_sad = INT_MAX;
        uint8_t tmp_cb[64], tmp_cr[64];
        for (int m = 0; m < 4; m++) {
            if (m == 1 && !avail_left) continue;
            if (m == 2 && !avail_top) continue;
            if (m == 3 && (!avail_top || !avail_left)) continue;
            pred_chroma8x8(m, rec_cb, rec_c_stride, avail_top, avail_left, tmp_cb);
            pred_chroma8x8(m, rec_cr, rec_c_stride, avail_top, avail_left, tmp_cr);
            int s = sad_8x8_sse2(src_cb, src_c_stride, tmp_cb, 8)
                  + sad_8x8_sse2(src_cr, src_c_stride, tmp_cr, 8)
                  + (m == 0 ? 0 : 8);
            if (s < best_sad) {
                best_sad = s;
                best_mode = m;
                memcpy(pred_cb, tmp_cb, 64);
                memcpy(pred_cr, tmp_cr, 64);
            }
        }
        *out_chroma_mode = best_mode;
    } else {
        memcpy(pred_cb, pred_cb_in, 64);
        memcpy(pred_cr, pred_cr_in, 64);
        *out_chroma_mode = 0;
    }

    int has_dc = 0;
    int has_ac = 0;
    for (int plane = 0; plane < 2; plane++) {
        const uint8_t *src_p = plane == 0 ? src_cb : src_cr;
        uint8_t *rec_p = plane == 0 ? rec_cb : rec_cr;
        const uint8_t *pred_p = plane == 0 ? pred_cb : pred_cr;
        int16_t *dc_lvl = plane == 0 ? out_dc_cb : out_dc_cr;
        int16_t (*ac_lvl)[16] = plane == 0 ? out_ac_cb : out_ac_cr;
        uint8_t *nz_arr = plane == 0 ? out_nz_cb : out_nz_cr;

        int16_t dc_raw[4];
        int16_t deq_ac[4][16];
        for (int b = 0; b < 4; b++) {
            int cx = (b & 1) * 4;
            int cy = (b >> 1) * 4;
            int16_t dct[16];
            dct4x4_fwd(src_p + cy * src_c_stride + cx, src_c_stride, pred_p + cy * 8 + cx, 8, dct);
            dc_raw[b] = dct[0];
            int nz = quant4x4_block(dct, qpc, is_intra, 1, ac_lvl[b], deq_ac[b]);
            nz_arr[b] = (uint8_t)nz;
            if (nz > 0) {
                has_ac = 1;
            }
        }
        int nz_dc = quant2x2_chroma_dc(dc_raw, qpc, is_intra, dc_lvl);
        if (nz_dc > 0) {
            has_dc = 1;
        }
        int16_t dc_rec[4];
        hadamard2x2_inv_dequant(dc_lvl, qpc, dc_rec);
        for (int b = 0; b < 4; b++) {
            int cx = (b & 1) * 4;
            int cy = (b >> 1) * 4;
            deq_ac[b][0] = dc_rec[b];
            idct4x4_add(deq_ac[b], pred_p + cy * 8 + cx, 8, rec_p + cy * rec_c_stride + cx, rec_c_stride);
        }
    }

    *out_cbp_chroma = has_ac ? 2 : (has_dc ? 1 : 0);
}

static void write_chroma_residual(
    h264_bs_w_t *w,
    const h264_mb_info_t *mbs,
    int mb_x,
    int mb_y,
    int mb_w,
    int cbp_chroma,
    const int16_t dc_cb[4],
    const int16_t dc_cr[4],
    const int16_t ac_cb[4][16],
    const int16_t ac_cr[4][16]) {
    if (cbp_chroma == 0) {
        return;
    }
    cavlc_encode_block(w, dc_cb, 4, -1);
    cavlc_encode_block(w, dc_cr, 4, -1);
    if (cbp_chroma == 2) {
        for (int b = 0; b < 4; b++) {
            int nc = calc_nc_chroma(mbs, mb_x, mb_y, mb_w, 0, b & 1, b >> 1);
            cavlc_encode_block(w, ac_cb[b] + 1, 15, nc);
        }
        for (int b = 0; b < 4; b++) {
            int nc = calc_nc_chroma(mbs, mb_x, mb_y, mb_w, 1, b & 1, b >> 1);
            cavlc_encode_block(w, ac_cr[b] + 1, 15, nc);
        }
    }
}

/* Encode one MB as I_16x16. */
static void encode_mb_i16x16(
    aerovm_h264_encoder_t *enc,
    h264_bs_w_t *w,
    int mb_x,
    int mb_y,
    int is_p_slice,
    int qp,
    int qpc,
    int best_mode,
    const uint8_t pred_y[256]) {
    int mb_w = enc->mb_w;
    int px = mb_x << 4, py = mb_y << 4;
    int cx = mb_x << 3, cy = mb_y << 3;
    const uint8_t *src_y = enc->src_yuv.y + (size_t)py * (size_t)enc->src_yuv.y_stride + px;
    uint8_t *rec_y = enc->rec_yuv.y + (size_t)py * (size_t)enc->rec_yuv.y_stride + px;
    const uint8_t *src_cb = enc->src_yuv.cb + (size_t)cy * (size_t)enc->src_yuv.c_stride + cx;
    const uint8_t *src_cr = enc->src_yuv.cr + (size_t)cy * (size_t)enc->src_yuv.c_stride + cx;
    uint8_t *rec_cb = enc->rec_yuv.cb + (size_t)cy * (size_t)enc->rec_yuv.c_stride + cx;
    uint8_t *rec_cr = enc->rec_yuv.cr + (size_t)cy * (size_t)enc->rec_yuv.c_stride + cx;

    int16_t dc_raw[16];
    int16_t ac_lvl[16][16];
    int16_t deq_ac[16][16];
    uint8_t nz_y[16];
    int cbp_luma = 0;

    for (int zi = 0; zi < 16; zi++) {
        int bx = BLOCK_4X4_X[zi];
        int by = BLOCK_4X4_Y[zi];
        int16_t dct[16];
        dct4x4_fwd(src_y + (by * 4) * enc->src_yuv.y_stride + bx * 4, enc->src_yuv.y_stride,
                   pred_y + (by * 4) * 16 + bx * 4, 16, dct);
        dc_raw[by * 4 + bx] = dct[0];
        int nz = quant4x4_block(dct, qp, 1, 1, ac_lvl[zi], deq_ac[zi]);
        nz_y[by * 4 + bx] = (uint8_t)nz;
        if (nz > 0) {
            cbp_luma = 15;
        }
    }

    int16_t dc_lvl[16];
    int16_t dc_rec[16];
    quant4x4_dc_block(dc_raw, qp, dc_lvl);
    hadamard4x4_inv_dequant(dc_lvl, qp, dc_rec);

    for (int zi = 0; zi < 16; zi++) {
        int bx = BLOCK_4X4_X[zi];
        int by = BLOCK_4X4_Y[zi];
        deq_ac[zi][0] = dc_rec[by * 4 + bx];
        idct4x4_add(deq_ac[zi], pred_y + (by * 4) * 16 + bx * 4, 16,
                    rec_y + (by * 4) * enc->rec_yuv.y_stride + bx * 4, enc->rec_yuv.y_stride);
    }

    int chroma_mode = 0, cbp_chroma = 0;
    int16_t dc_cb[4], dc_cr[4], ac_cb[4][16], ac_cr[4][16];
    uint8_t nz_cb[4], nz_cr[4];
    encode_chroma_intra_or_inter(
        src_cb, src_cr, enc->src_yuv.c_stride,
        rec_cb, rec_cr, enc->rec_yuv.c_stride,
        NULL, NULL, 1, mb_y > 0, mb_x > 0, qpc,
        &chroma_mode, &cbp_chroma, dc_cb, dc_cr, ac_cb, ac_cr, nz_cb, nz_cr);

    h264_mb_info_t *mi = &enc->mbs[mb_y * mb_w + mb_x];
    mi->mb_class = 2;
    mi->mvx = 0;
    mi->mvy = 0;
    memset(mi->i4_mode, 2, 16);
    if (cbp_luma != 0) {
        memcpy(mi->nz_y, nz_y, 16);
    } else {
        memset(mi->nz_y, 0, 16);
    }
    if (cbp_chroma == 2) {
        memcpy(mi->nz_cb, nz_cb, 4);
        memcpy(mi->nz_cr, nz_cr, 4);
    } else {
        memset(mi->nz_cb, 0, 4);
        memset(mi->nz_cr, 0, 4);
    }

    int mb_type = 1 + best_mode + 4 * cbp_chroma + (cbp_luma ? 12 : 0);
    if (is_p_slice) {
        mb_type += 5;
    }
    bsw_put_ue(w, (uint32_t)mb_type);
    bsw_put_ue(w, (uint32_t)chroma_mode);
    bsw_put_se(w, 0); /* mb_qp_delta = 0 */

    /* Luma DC */
    int nc_dc = calc_nc_luma(enc->mbs, mb_x, mb_y, mb_w, 0, 0);
    cavlc_encode_block(w, dc_lvl, 16, nc_dc);

    /* Luma AC (16 blocks in Z-order) */
    if (cbp_luma != 0) {
        for (int zi = 0; zi < 16; zi++) {
            int bx = BLOCK_4X4_X[zi];
            int by = BLOCK_4X4_Y[zi];
            int nc = calc_nc_luma(enc->mbs, mb_x, mb_y, mb_w, bx, by);
            cavlc_encode_block(w, ac_lvl[zi] + 1, 15, nc);
        }
    }

    write_chroma_residual(w, enc->mbs, mb_x, mb_y, mb_w, cbp_chroma, dc_cb, dc_cr, ac_cb, ac_cr);
}

/* Encode one MB as I_4x4 (sharp 8x16 TTY glyphs & crisp UI edges!). */
static void encode_mb_i4x4(
    aerovm_h264_encoder_t *enc,
    h264_bs_w_t *w,
    int mb_x,
    int mb_y,
    int is_p_slice,
    int qp,
    int qpc) {
    int mb_w = enc->mb_w;
    int px = mb_x << 4, py = mb_y << 4;
    int cx = mb_x << 3, cy = mb_y << 3;
    const uint8_t *src_y = enc->src_yuv.y + (size_t)py * (size_t)enc->src_yuv.y_stride + px;
    uint8_t *rec_y = enc->rec_yuv.y + (size_t)py * (size_t)enc->rec_yuv.y_stride + px;
    const uint8_t *src_cb = enc->src_yuv.cb + (size_t)cy * (size_t)enc->src_yuv.c_stride + cx;
    const uint8_t *src_cr = enc->src_yuv.cr + (size_t)cy * (size_t)enc->src_yuv.c_stride + cx;
    uint8_t *rec_cb = enc->rec_yuv.cb + (size_t)cy * (size_t)enc->rec_yuv.c_stride + cx;
    uint8_t *rec_cr = enc->rec_yuv.cr + (size_t)cy * (size_t)enc->rec_yuv.c_stride + cx;

    h264_mb_info_t *mi = &enc->mbs[mb_y * mb_w + mb_x];
    mi->mb_class = 1;
    mi->mvx = 0;
    mi->mvy = 0;

    int modes[16];
    int mpms[16];
    int16_t lvl_y[16][16];
    int cbp_luma = 0;
    int mode_lambda = h264_max(4, (qp - 6) >> 1);

    for (int zi = 0; zi < 16; zi++) {
        int bx = BLOCK_4X4_X[zi];
        int by = BLOCK_4X4_Y[zi];
        int avail_top = (by > 0) || (mb_y > 0);
        int avail_left = (bx > 0) || (mb_x > 0);
        int avail_tr = i4x4_avail_tr(zi, mb_x, mb_y, mb_w);
        int mpm = calc_i4x4_mpm(enc->mbs, mb_x, mb_y, mb_w, bx, by);
        mpms[zi] = mpm;

        const uint8_t *sblk = src_y + (by * 4) * enc->src_yuv.y_stride + bx * 4;
        uint8_t *rblk = rec_y + (by * 4) * enc->rec_yuv.y_stride + bx * 4;

        int best_m = 2;
        int best_cost = INT_MAX;
        uint8_t best_pred[16];
        uint8_t tmp_pred[16];

        for (int m = 0; m < 9; m++) {
            if ((m == 0 || m == 3 || m == 7) && !avail_top) continue;
            if ((m == 1 || m == 8) && !avail_left) continue;
            if ((m == 4 || m == 5 || m == 6) && (!avail_top || !avail_left)) continue;
            pred_i4x4(m, rblk, enc->rec_yuv.y_stride, avail_top, avail_left, avail_tr, tmp_pred);
            int cost = sad_4x4(sblk, enc->src_yuv.y_stride, tmp_pred, 4) + (m == mpm ? 0 : 3 * mode_lambda);
            if (cost < best_cost) {
                best_cost = cost;
                best_m = m;
                memcpy(best_pred, tmp_pred, 16);
            }
        }

        modes[zi] = best_m;
        mi->i4_mode[by * 4 + bx] = (uint8_t)best_m;

        int16_t dct[16], deq[16];
        dct4x4_fwd(sblk, enc->src_yuv.y_stride, best_pred, 4, dct);
        int nz = quant4x4_block(dct, qp, 1, 0, lvl_y[zi], deq);
        mi->nz_y[by * 4 + bx] = (uint8_t)nz;
        if (nz > 0) {
            cbp_luma |= (1 << (zi >> 2));
            idct4x4_add(deq, best_pred, 4, rblk, enc->rec_yuv.y_stride);
        } else {
            for (int r = 0; r < 4; r++) {
                memcpy(rblk + r * enc->rec_yuv.y_stride, best_pred + r * 4, 4);
            }
        }
    }

    int chroma_mode = 0, cbp_chroma = 0;
    int16_t dc_cb[4], dc_cr[4], ac_cb[4][16], ac_cr[4][16];
    uint8_t nz_cb[4], nz_cr[4];
    encode_chroma_intra_or_inter(
        src_cb, src_cr, enc->src_yuv.c_stride,
        rec_cb, rec_cr, enc->rec_yuv.c_stride,
        NULL, NULL, 1, mb_y > 0, mb_x > 0, qpc,
        &chroma_mode, &cbp_chroma, dc_cb, dc_cr, ac_cb, ac_cr, nz_cb, nz_cr);

    if (cbp_chroma == 2) {
        memcpy(mi->nz_cb, nz_cb, 4);
        memcpy(mi->nz_cr, nz_cr, 4);
    } else {
        memset(mi->nz_cb, 0, 4);
        memset(mi->nz_cr, 0, 4);
    }

    bsw_put_ue(w, is_p_slice ? 5u : 0u); /* I_4x4 */
    for (int zi = 0; zi < 16; zi++) {
        int m = modes[zi];
        int mpm = mpms[zi];
        if (m == mpm) {
            bsw_put_1(w, 1);
        } else {
            bsw_put_1(w, 0);
            int rem = (m < mpm) ? m : (m - 1);
            bsw_put_bits(w, (uint32_t)rem, 3);
        }
    }
    bsw_put_ue(w, (uint32_t)chroma_mode);

    int cbp = cbp_luma | (cbp_chroma << 4);
    bsw_put_ue(w, (uint32_t)CBP_INTRA_ENCODE[cbp]);
    if (cbp != 0) {
        bsw_put_se(w, 0); /* mb_qp_delta = 0 */
        for (int q = 0; q < 4; q++) {
            if ((cbp_luma & (1 << q)) == 0) {
                continue;
            }
            for (int sb = 0; sb < 4; sb++) {
                int zi = q * 4 + sb;
                int bx = BLOCK_4X4_X[zi];
                int by = BLOCK_4X4_Y[zi];
                int nc = calc_nc_luma(enc->mbs, mb_x, mb_y, mb_w, bx, by);
                cavlc_encode_block(w, lvl_y[zi], 16, nc);
            }
        }
        write_chroma_residual(w, enc->mbs, mb_x, mb_y, mb_w, cbp_chroma, dc_cb, dc_cr, ac_cb, ac_cr);
    }
}

/* Fallback I_PCM macroblock encoder (exact raw YUV420p samples). */
static void encode_mb_ipcm(aerovm_h264_encoder_t *enc, h264_bs_w_t *w, int mb_x, int mb_y, int is_p_slice) {
    int mb_w = enc->mb_w;
    int px = mb_x << 4, py = mb_y << 4;
    int cx = mb_x << 3, cy = mb_y << 3;
    const uint8_t *src_y = enc->src_yuv.y + (size_t)py * (size_t)enc->src_yuv.y_stride + px;
    uint8_t *rec_y = enc->rec_yuv.y + (size_t)py * (size_t)enc->rec_yuv.y_stride + px;
    const uint8_t *src_cb = enc->src_yuv.cb + (size_t)cy * (size_t)enc->src_yuv.c_stride + cx;
    const uint8_t *src_cr = enc->src_yuv.cr + (size_t)cy * (size_t)enc->src_yuv.c_stride + cx;
    uint8_t *rec_cb = enc->rec_yuv.cb + (size_t)cy * (size_t)enc->rec_yuv.c_stride + cx;
    uint8_t *rec_cr = enc->rec_yuv.cr + (size_t)cy * (size_t)enc->rec_yuv.c_stride + cx;

    bsw_put_ue(w, is_p_slice ? 30u : 25u);
    bsw_align_zero(w);
    for (int r = 0; r < 16; r++) {
        memcpy(rec_y + r * enc->rec_yuv.y_stride, src_y + r * enc->src_yuv.y_stride, 16);
        for (int c = 0; c < 16; c++) {
            bsw_put_bits(w, src_y[r * enc->src_yuv.y_stride + c], 8);
        }
    }
    for (int r = 0; r < 8; r++) {
        memcpy(rec_cb + r * enc->rec_yuv.c_stride, src_cb + r * enc->src_yuv.c_stride, 8);
        for (int c = 0; c < 8; c++) {
            bsw_put_bits(w, src_cb[r * enc->src_yuv.c_stride + c], 8);
        }
    }
    for (int r = 0; r < 8; r++) {
        memcpy(rec_cr + r * enc->rec_yuv.c_stride, src_cr + r * enc->src_yuv.c_stride, 8);
        for (int c = 0; c < 8; c++) {
            bsw_put_bits(w, src_cr[r * enc->src_yuv.c_stride + c], 8);
        }
    }

    h264_mb_info_t *mi = &enc->mbs[mb_y * mb_w + mb_x];
    mi->mb_class = 3;
    mi->mvx = 0;
    mi->mvy = 0;
    memset(mi->nz_y, 16, 16);
    memset(mi->nz_cb, 16, 4);
    memset(mi->nz_cr, 16, 4);
    memset(mi->i4_mode, 2, 16);
}

/* Estimate best I_16x16 mode + SAD for fast IDR/inter-vs-intra decision. */
static int find_best_i16x16(
    const uint8_t *src_y,
    int src_stride,
    const uint8_t *rec_y,
    int rec_stride,
    int avail_top,
    int avail_left,
    int *out_mode,
    uint8_t out_pred[256]) {
    int best_mode = 2;
    int best_sad = INT_MAX;
    uint8_t tmp[256];
    for (int m = 0; m < 4; m++) {
        if (m == 0 && !avail_top) continue;
        if (m == 1 && !avail_left) continue;
        if (m == 3 && (!avail_top || !avail_left)) continue;
        pred_i16x16(m, rec_y, rec_stride, avail_top, avail_left, tmp);
        int s = sad_16x16_sse2(src_y, src_stride, tmp, 16) + (m == 3 ? 24 : 0);
        if (s < best_sad) {
            best_sad = s;
            best_mode = m;
            memcpy(out_pred, tmp, 256);
        }
    }
    *out_mode = best_mode;
    return best_sad;
}

/* Fast global vertical scroll detector (samples interior MBs across common TTY scroll offsets). */
static int detect_global_scroll_dy(const aerovm_h264_encoder_t *enc) {
    static const int SCROLL_CANDS[7] = { 0, 16, -16, 8, -8, 32, -32 };
    int mb_w = enc->mb_w;
    int mb_h = enc->mb_h;
    if (mb_h < 5) {
        return 0;
    }
    int step_x = h264_max(1, mb_w / 8);
    int step_y = h264_max(1, (mb_h - 4) / 6);
    int best_dy = 0;
    int best_sad = INT_MAX;
    int zero_sad = 0;

    for (int ci = 0; ci < 7; ci++) {
        int dy = SCROLL_CANDS[ci];
        int total = 0;
        for (int my = 2; my < mb_h - 2; my += step_y) {
            int py = my << 4;
            int ry = py + dy;
            if (ry < 0 || ry + 16 > enc->coded_h) {
                continue;
            }
            for (int mx = 0; mx < mb_w; mx += step_x) {
                int px = mx << 4;
                const uint8_t *s = enc->src_yuv.y + (size_t)py * (size_t)enc->src_yuv.y_stride + px;
                const uint8_t *r = enc->ref_yuv.y + (size_t)ry * (size_t)enc->ref_yuv.y_stride + px;
                total += sad_16x16_sse2(s, enc->src_yuv.y_stride, r, enc->ref_yuv.y_stride);
            }
        }
        if (ci == 0) {
            zero_sad = total;
        }
        if (total < best_sad) {
            best_sad = total;
            best_dy = dy;
        }
    }
    /* Only report scroll if strictly better than zero-MV by at least 20%. */
    if (best_dy != 0 && best_sad < (zero_sad * 4) / 5) {
        return best_dy;
    }
    return 0;
}

static inline int mv_cost_est(int dx, int dy, int mvpx_q, int mvpy_q, int lambda) {
    int diff_x = h264_iabs((dx << 2) - mvpx_q);
    int diff_y = h264_iabs((dy << 2) - mvpy_q);
    int bits = 2;
    while (diff_x > 0) {
        bits += 2;
        diff_x >>= 1;
    }
    while (diff_y > 0) {
        bits += 2;
        diff_y >>= 1;
    }
    return bits * lambda;
}

/* Fast Integer-Pel Motion Estimation: Zero + MVP + Global Scroll + TTY Scroll MVs + Diamond Search. */
static int motion_search_16x16(
    const aerovm_h264_encoder_t *enc,
    int mb_x,
    int mb_y,
    int mvpx_q,
    int mvpy_q,
    int global_dy,
    int mv_lambda,
    int *out_dx,
    int *out_dy) {
    int px = mb_x << 4;
    int py = mb_y << 4;
    const uint8_t *src_y = enc->src_yuv.y + (size_t)py * (size_t)enc->src_yuv.y_stride + px;
    int s_stride = enc->src_yuv.y_stride;
    int r_stride = enc->ref_yuv.y_stride;
    int min_dx = h264_max(-H264_MAX_MV_PEL, -px - 16);
    int max_dx = h264_min(H264_MAX_MV_PEL, enc->coded_w - px);
    int min_dy = h264_max(-H264_MAX_MV_PEL, -py - 16);
    int max_dy = h264_min(H264_MAX_MV_PEL, enc->coded_h - py);

    int best_dx = 0, best_dy = 0;
    int best_cost = INT_MAX;

    int cand_x[12];
    int cand_y[12];
    int nc = 0;

    cand_x[nc] = 0; cand_y[nc++] = 0;
    cand_x[nc] = h264_clip_i(h264_asr(mvpx_q + 2, 2), min_dx, max_dx);
    cand_y[nc++] = h264_clip_i(h264_asr(mvpy_q + 2, 2), min_dy, max_dy);
    if (global_dy != 0) {
        cand_x[nc] = 0; cand_y[nc++] = h264_clip_i(global_dy, min_dy, max_dy);
    }
    static const int SCROLL_Y[6] = { 16, -16, 8, -8, 32, -32 };
    for (int i = 0; i < 6; i++) {
        cand_x[nc] = 0;
        cand_y[nc++] = h264_clip_i(SCROLL_Y[i], min_dy, max_dy);
    }
    if (mb_x > 0 && enc->mbs[mb_y * enc->mb_w + mb_x - 1].mb_class == 0) {
        cand_x[nc] = h264_clip_i(h264_asr(enc->mbs[mb_y * enc->mb_w + mb_x - 1].mvx, 2), min_dx, max_dx);
        cand_y[nc++] = h264_clip_i(h264_asr(enc->mbs[mb_y * enc->mb_w + mb_x - 1].mvy, 2), min_dy, max_dy);
    }
    if (mb_y > 0 && enc->mbs[(mb_y - 1) * enc->mb_w + mb_x].mb_class == 0) {
        cand_x[nc] = h264_clip_i(h264_asr(enc->mbs[(mb_y - 1) * enc->mb_w + mb_x].mvx, 2), min_dx, max_dx);
        cand_y[nc++] = h264_clip_i(h264_asr(enc->mbs[(mb_y - 1) * enc->mb_w + mb_x].mvy, 2), min_dy, max_dy);
    }

    for (int i = 0; i < nc; i++) {
        int dx = cand_x[i];
        int dy = cand_y[i];
        int dup = 0;
        for (int j = 0; j < i; j++) {
            if (cand_x[j] == dx && cand_y[j] == dy) {
                dup = 1;
                break;
            }
        }
        if (dup) continue;
        const uint8_t *ref = enc->ref_yuv.y + (ptrdiff_t)(py + dy) * (ptrdiff_t)r_stride + (px + dx);
        int sad = sad_16x16_sse2(src_y, s_stride, ref, r_stride);
        int cost = sad + mv_cost_est(dx, dy, mvpx_q, mvpy_q, mv_lambda);
        if (cost < best_cost) {
            best_cost = cost;
            best_dx = dx;
            best_dy = dy;
            if (sad == 0) {
                *out_dx = best_dx;
                *out_dy = best_dy;
                return best_cost;
            }
        }
    }

    /* Fast coarse + fine diamond search around best candidate (radius 4, 2, 1). */
    static const int DSTEP[3] = { 4, 2, 1 };
    static const int DX_OFF[4] = { -1, 1, 0, 0 };
    static const int DY_OFF[4] = { 0, 0, -1, 1 };
    for (int si = 0; si < 3; si++) {
        int step = DSTEP[si];
        for (int iter = 0; iter < 3; iter++) {
            int improved = 0;
            int cx = best_dx, cy = best_dy;
            for (int d = 0; d < 4; d++) {
                int nx = cx + DX_OFF[d] * step;
                int ny = cy + DY_OFF[d] * step;
                if (nx < min_dx || nx > max_dx || ny < min_dy || ny > max_dy) {
                    continue;
                }
                const uint8_t *ref = enc->ref_yuv.y + (ptrdiff_t)(py + ny) * (ptrdiff_t)r_stride + (px + nx);
                int sad = sad_16x16_sse2(src_y, s_stride, ref, r_stride);
                int cost = sad + mv_cost_est(nx, ny, mvpx_q, mvpy_q, mv_lambda);
                if (cost < best_cost) {
                    best_cost = cost;
                    best_dx = nx;
                    best_dy = ny;
                    improved = 1;
                }
            }
            if (!improved) {
                break;
            }
        }
    }

    *out_dx = best_dx;
    *out_dy = best_dy;
    return best_cost;
}

int aerovm_h264_encoder_encode_xrgb(
    aerovm_h264_encoder_t *enc,
    const uint32_t *src_xrgb,
    int width,
    int height,
    int force_idr,
    int qp_in,
    uint8_t *out_annexb,
    int out_cap) {
    if (!enc || !src_xrgb || !out_annexb || out_cap < 64) {
        return AEROVM_H264_ERR_INVALID_ARG;
    }
    if (width != enc->width || height != enc->height) {
        return AEROVM_H264_ERR_INVALID_ARG;
    }

    int qp = (qp_in >= AEROVM_H264_MIN_QP && qp_in <= AEROVM_H264_MAX_QP) ? qp_in : enc->default_qp;
    int qpc = QPC_TABLE[qp];
    int is_idr = (force_idr || !enc->has_ref) ? 1 : 0;

    /* 1. Fast SSE2 XRGB -> YUV420p */
    xrgb_to_yuv420_sse2(
        src_xrgb, width, height, enc->coded_w, enc->coded_h,
        enc->src_yuv.y, enc->src_yuv.y_stride,
        enc->src_yuv.cb, enc->src_yuv.cr, enc->src_yuv.c_stride);

    int out_pos = 0;

    /* 2. Emit SPS + PPS before every IDR keyframe (self-contained stream!) */
    if (is_idr) {
        uint8_t param_rbsp[64];
        int sps_len = encode_sps_rbsp(enc, param_rbsp, (int)sizeof(param_rbsp));
        if (sps_len < 0) {
            return sps_len;
        }
        out_pos = write_annexb_nal(out_annexb, out_cap, out_pos, 0x67, param_rbsp, sps_len);
        if (out_pos < 0) {
            return out_pos;
        }
        int pps_len = encode_pps_rbsp(param_rbsp, (int)sizeof(param_rbsp));
        if (pps_len < 0) {
            return pps_len;
        }
        out_pos = write_annexb_nal(out_annexb, out_cap, out_pos, 0x68, param_rbsp, pps_len);
        if (out_pos < 0) {
            return out_pos;
        }
        enc->frame_num = 0;
    }

    /* 3. Slice header */
    h264_bs_w_t w;
    bsw_init(&w, enc->rbsp_buf, enc->rbsp_cap);
    bsw_put_ue(&w, 0u);                              /* first_mb_in_slice = 0 */
    bsw_put_ue(&w, is_idr ? 2u : 0u);                /* slice_type: 2=I, 0=P */
    bsw_put_ue(&w, 0u);                              /* pic_parameter_set_id = 0 */
    bsw_put_bits(&w, (uint32_t)(enc->frame_num & 15), 4); /* frame_num (4 bits) */
    if (is_idr) {
        bsw_put_ue(&w, (uint32_t)(enc->idr_pic_id & 0xFFFF)); /* idr_pic_id */
        enc->idr_pic_id++;
    } else {
        bsw_put_1(&w, 0);                            /* num_ref_idx_active_override_flag = 0 */
        bsw_put_1(&w, 0);                            /* ref_pic_list_modification_flag_l0 = 0 */
    }
    if (is_idr) {
        bsw_put_1(&w, 0);                            /* no_output_of_prior_pics_flag = 0 */
        bsw_put_1(&w, 0);                            /* long_term_reference_flag = 0 */
    } else {
        bsw_put_1(&w, 0);                            /* adaptive_ref_pic_marking_mode_flag = 0 */
    }
    bsw_put_se(&w, qp - 26);                         /* slice_qp_delta */
    bsw_put_ue(&w, 1u);                              /* disable_deblocking_filter_idc = 1 (razor-sharp!) */

    int mb_w = enc->mb_w;
    int mb_h = enc->mb_h;
    int i4_thresh = h264_max(128, 220 + (qp - 26) * 16);
    int mv_lambda = h264_max(4, (qp - 8) >> 1);
    int skip_maxdiff_thresh = (qp <= 16) ? 1 : (qp <= 28 ? 4 : 8);
    int skip_luma_sad_thresh = (qp <= 16) ? 16 : (qp * 2);
    int skip_chroma_sad_thresh = (qp <= 16) ? 8 : qp;
    int global_dy = is_idr ? 0 : detect_global_scroll_dy(enc);
    uint32_t skip_run = 0;

    /* 4. Encode macroblocks in raster order */
    for (int mb_y = 0; mb_y < mb_h; mb_y++) {
        for (int mb_x = 0; mb_x < mb_w; mb_x++) {
            int px = mb_x << 4, py = mb_y << 4;
            int cx = mb_x << 3, cy = mb_y << 3;
            const uint8_t *src_y = enc->src_yuv.y + (size_t)py * (size_t)enc->src_yuv.y_stride + px;
            uint8_t *rec_y = enc->rec_yuv.y + (size_t)py * (size_t)enc->rec_yuv.y_stride + px;
            const uint8_t *src_cb = enc->src_yuv.cb + (size_t)cy * (size_t)enc->src_yuv.c_stride + cx;
            const uint8_t *src_cr = enc->src_yuv.cr + (size_t)cy * (size_t)enc->src_yuv.c_stride + cx;
            uint8_t *rec_cb = enc->rec_yuv.cb + (size_t)cy * (size_t)enc->rec_yuv.c_stride + cx;
            uint8_t *rec_cr = enc->rec_yuv.cr + (size_t)cy * (size_t)enc->rec_yuv.c_stride + cx;

            /* Safety fallback to I_PCM only if RBSP somehow nears capacity */
            if (w.byte_pos + 1024 > w.cap) {
                if (!is_idr) {
                    bsw_put_ue(&w, skip_run);
                    skip_run = 0;
                }
                encode_mb_ipcm(enc, &w, mb_x, mb_y, !is_idr);
                continue;
            }

            if (is_idr) {
                int best_i16_mode = 2;
                uint8_t pred_i16[256];
                int i16_sad = find_best_i16x16(
                    src_y, enc->src_yuv.y_stride,
                    rec_y, enc->rec_yuv.y_stride,
                    mb_y > 0, mb_x > 0,
                    &best_i16_mode, pred_i16);
                if (i16_sad <= i4_thresh) {
                    encode_mb_i16x16(enc, &w, mb_x, mb_y, 0, qp, qpc, best_i16_mode, pred_i16);
                } else {
                    encode_mb_i4x4(enc, &w, mb_x, mb_y, 0, qp, qpc);
                }
                continue;
            }

            /* --- P-slice MB --- */
            int skip_mvx_q = 0, skip_mvy_q = 0;
            derive_mv_skip(enc->mbs, mb_x, mb_y, mb_w, &skip_mvx_q, &skip_mvy_q);

            /* Fast P_Skip check (integer-pel fast path when skip MV is multiple of 4) */
            uint8_t skip_pred_y[256];
            uint8_t skip_pred_cb[64];
            uint8_t skip_pred_cr[64];
            int skip_maxd = 255;
            int skip_ysad;
            if ((skip_mvx_q & 3) == 0 && (skip_mvy_q & 3) == 0) {
                int rx = h264_clip_i(px + h264_asr(skip_mvx_q, 2), -18, enc->coded_w + 2);
                int ry = h264_clip_i(py + h264_asr(skip_mvy_q, 2), -18, enc->coded_h + 2);
                const uint8_t *ry_ptr = enc->ref_yuv.y + (ptrdiff_t)ry * (ptrdiff_t)enc->ref_yuv.y_stride + rx;
                skip_ysad = sad_16x16_and_maxdiff_sse2(src_y, enc->src_yuv.y_stride, ry_ptr, enc->ref_yuv.y_stride, &skip_maxd);
                if (skip_ysad <= skip_luma_sad_thresh && skip_maxd <= skip_maxdiff_thresh) {
                    mc_chroma_rect(enc->ref_yuv.cb, enc->ref_yuv.c_stride, enc->coded_w >> 1, enc->coded_h >> 1,
                                   cx, cy, 8, 8, skip_mvx_q, skip_mvy_q, skip_pred_cb, 8);
                    mc_chroma_rect(enc->ref_yuv.cr, enc->ref_yuv.c_stride, enc->coded_w >> 1, enc->coded_h >> 1,
                                   cx, cy, 8, 8, skip_mvx_q, skip_mvy_q, skip_pred_cr, 8);
                    int skip_csad = sad_8x8_sse2(src_cb, enc->src_yuv.c_stride, skip_pred_cb, 8)
                                  + sad_8x8_sse2(src_cr, enc->src_yuv.c_stride, skip_pred_cr, 8);
                    if (skip_csad <= skip_chroma_sad_thresh) {
                        for (int r = 0; r < 16; r++) {
                            memcpy(rec_y + r * enc->rec_yuv.y_stride, ry_ptr + r * enc->ref_yuv.y_stride, 16);
                        }
                        for (int r = 0; r < 8; r++) {
                            memcpy(rec_cb + r * enc->rec_yuv.c_stride, skip_pred_cb + r * 8, 8);
                            memcpy(rec_cr + r * enc->rec_yuv.c_stride, skip_pred_cr + r * 8, 8);
                        }
                        h264_mb_info_t *mi = &enc->mbs[mb_y * mb_w + mb_x];
                        mi->mb_class = 0;
                        mi->mvx = (int16_t)skip_mvx_q;
                        mi->mvy = (int16_t)skip_mvy_q;
                        memset(mi->nz_y, 0, 16);
                        memset(mi->nz_cb, 0, 4);
                        memset(mi->nz_cr, 0, 4);
                        memset(mi->i4_mode, 2, 16);
                        skip_run++;
                        continue;
                    }
                }
            } else {
                mc_luma_rect(enc->ref_yuv.y, enc->ref_yuv.y_stride, enc->coded_w, enc->coded_h,
                             px, py, 16, 16, skip_mvx_q, skip_mvy_q, skip_pred_y, 16);
                skip_ysad = sad_16x16_and_maxdiff_sse2(src_y, enc->src_yuv.y_stride, skip_pred_y, 16, &skip_maxd);
                if (skip_ysad <= skip_luma_sad_thresh && skip_maxd <= skip_maxdiff_thresh) {
                    mc_chroma_rect(enc->ref_yuv.cb, enc->ref_yuv.c_stride, enc->coded_w >> 1, enc->coded_h >> 1,
                                   cx, cy, 8, 8, skip_mvx_q, skip_mvy_q, skip_pred_cb, 8);
                    mc_chroma_rect(enc->ref_yuv.cr, enc->ref_yuv.c_stride, enc->coded_w >> 1, enc->coded_h >> 1,
                                   cx, cy, 8, 8, skip_mvx_q, skip_mvy_q, skip_pred_cr, 8);
                    int skip_csad = sad_8x8_sse2(src_cb, enc->src_yuv.c_stride, skip_pred_cb, 8)
                                  + sad_8x8_sse2(src_cr, enc->src_yuv.c_stride, skip_pred_cr, 8);
                    if (skip_csad <= skip_chroma_sad_thresh) {
                        for (int r = 0; r < 16; r++) {
                            memcpy(rec_y + r * enc->rec_yuv.y_stride, skip_pred_y + r * 16, 16);
                        }
                        for (int r = 0; r < 8; r++) {
                            memcpy(rec_cb + r * enc->rec_yuv.c_stride, skip_pred_cb + r * 8, 8);
                            memcpy(rec_cr + r * enc->rec_yuv.c_stride, skip_pred_cr + r * 8, 8);
                        }
                        h264_mb_info_t *mi = &enc->mbs[mb_y * mb_w + mb_x];
                        mi->mb_class = 0;
                        mi->mvx = (int16_t)skip_mvx_q;
                        mi->mvy = (int16_t)skip_mvy_q;
                        memset(mi->nz_y, 0, 16);
                        memset(mi->nz_cb, 0, 4);
                        memset(mi->nz_cr, 0, 4);
                        memset(mi->i4_mode, 2, 16);
                        skip_run++;
                        continue;
                    }
                }
            }

            /* Motion search for P_L0_16x16 */
            int mvpx_q = 0, mvpy_q = 0;
            derive_mvp_16x16(enc->mbs, mb_x, mb_y, mb_w, &mvpx_q, &mvpy_q);
            int best_dx = 0, best_dy = 0;
            int inter_cost = motion_search_16x16(enc, mb_x, mb_y, mvpx_q, mvpy_q, global_dy, mv_lambda, &best_dx, &best_dy);

            /* Compare with Intra when inter SAD is high (e.g., new text line scrolled in, scene change) */
            int choose_intra = 0;
            int best_i16_mode = 2;
            uint8_t pred_i16[256];
            int i16_sad = INT_MAX;
            if (inter_cost > 384) {
                i16_sad = find_best_i16x16(
                    src_y, enc->src_yuv.y_stride,
                    rec_y, enc->rec_yuv.y_stride,
                    mb_y > 0, mb_x > 0,
                    &best_i16_mode, pred_i16);
                if (i16_sad + 160 < inter_cost) {
                    choose_intra = 1;
                }
            }

            if (choose_intra) {
                bsw_put_ue(&w, skip_run);
                skip_run = 0;
                if (i16_sad <= i4_thresh) {
                    encode_mb_i16x16(enc, &w, mb_x, mb_y, 1, qp, qpc, best_i16_mode, pred_i16);
                } else {
                    encode_mb_i4x4(enc, &w, mb_x, mb_y, 1, qp, qpc);
                }
                continue;
            }

            /* Encode P_L0_16x16 */
            int mvx_q = best_dx << 2;
            int mvy_q = best_dy << 2;
            uint8_t pred_y[256], pred_cb[64], pred_cr[64];
            mc_luma_rect(enc->ref_yuv.y, enc->ref_yuv.y_stride, enc->coded_w, enc->coded_h,
                         px, py, 16, 16, mvx_q, mvy_q, pred_y, 16);
            mc_chroma_rect(enc->ref_yuv.cb, enc->ref_yuv.c_stride, enc->coded_w >> 1, enc->coded_h >> 1,
                           cx, cy, 8, 8, mvx_q, mvy_q, pred_cb, 8);
            mc_chroma_rect(enc->ref_yuv.cr, enc->ref_yuv.c_stride, enc->coded_w >> 1, enc->coded_h >> 1,
                           cx, cy, 8, 8, mvx_q, mvy_q, pred_cr, 8);

            int16_t lvl_y[16][16];
            uint8_t nz_y[16];
            int cbp_luma = 0;
            for (int zi = 0; zi < 16; zi++) {
                int bx = BLOCK_4X4_X[zi];
                int by = BLOCK_4X4_Y[zi];
                const uint8_t *sblk = src_y + (by * 4) * enc->src_yuv.y_stride + bx * 4;
                const uint8_t *pblk = pred_y + (by * 4) * 16 + bx * 4;
                uint8_t *rblk = rec_y + (by * 4) * enc->rec_yuv.y_stride + bx * 4;
                int16_t dct[16], deq[16];
                dct4x4_fwd(sblk, enc->src_yuv.y_stride, pblk, 16, dct);
                int nz = quant4x4_block(dct, qp, 0, 0, lvl_y[zi], deq);
                nz_y[by * 4 + bx] = (uint8_t)nz;
                if (nz > 0) {
                    cbp_luma |= (1 << (zi >> 2));
                    idct4x4_add(deq, pblk, 16, rblk, enc->rec_yuv.y_stride);
                } else {
                    for (int r = 0; r < 4; r++) {
                        memcpy(rblk + r * enc->rec_yuv.y_stride, pblk + r * 16, 4);
                    }
                }
            }

            int dummy_cmode = 0, cbp_chroma = 0;
            int16_t dc_cb[4], dc_cr[4], ac_cb[4][16], ac_cr[4][16];
            uint8_t nz_cb[4], nz_cr[4];
            encode_chroma_intra_or_inter(
                src_cb, src_cr, enc->src_yuv.c_stride,
                rec_cb, rec_cr, enc->rec_yuv.c_stride,
                pred_cb, pred_cr, 0, 0, 0, qpc,
                &dummy_cmode, &cbp_chroma, dc_cb, dc_cr, ac_cb, ac_cr, nz_cb, nz_cr);

            int cbp = cbp_luma | (cbp_chroma << 4);
            h264_mb_info_t *mi = &enc->mbs[mb_y * mb_w + mb_x];
            mi->mb_class = 0;
            mi->mvx = (int16_t)mvx_q;
            mi->mvy = (int16_t)mvy_q;
            memset(mi->i4_mode, 2, 16);

            /* Upgrade to zero-bit P_Skip if residual quantized to zero AND MV matches mvSkip! */
            if (cbp == 0 && mvx_q == skip_mvx_q && mvy_q == skip_mvy_q) {
                memset(mi->nz_y, 0, 16);
                memset(mi->nz_cb, 0, 4);
                memset(mi->nz_cr, 0, 4);
                skip_run++;
                continue;
            }

            memcpy(mi->nz_y, nz_y, 16);
            if (cbp_chroma == 2) {
                memcpy(mi->nz_cb, nz_cb, 4);
                memcpy(mi->nz_cr, nz_cr, 4);
            } else {
                memset(mi->nz_cb, 0, 4);
                memset(mi->nz_cr, 0, 4);
            }

            bsw_put_ue(&w, skip_run);
            skip_run = 0;
            bsw_put_ue(&w, 0u); /* P_L0_16x16 */
            bsw_put_se(&w, mvx_q - mvpx_q);
            bsw_put_se(&w, mvy_q - mvpy_q);
            bsw_put_ue(&w, (uint32_t)CBP_INTER_ENCODE[cbp]);
            if (cbp != 0) {
                bsw_put_se(&w, 0); /* mb_qp_delta = 0 */
                for (int q = 0; q < 4; q++) {
                    if ((cbp_luma & (1 << q)) == 0) {
                        continue;
                    }
                    for (int sb = 0; sb < 4; sb++) {
                        int zi = q * 4 + sb;
                        int bx = BLOCK_4X4_X[zi];
                        int by = BLOCK_4X4_Y[zi];
                        int nc = calc_nc_luma(enc->mbs, mb_x, mb_y, mb_w, bx, by);
                        cavlc_encode_block(&w, lvl_y[zi], 16, nc);
                    }
                }
                write_chroma_residual(&w, enc->mbs, mb_x, mb_y, mb_w, cbp_chroma, dc_cb, dc_cr, ac_cb, ac_cr);
            }
        }
    }

    if (!is_idr && skip_run > 0) {
        bsw_put_ue(&w, skip_run);
    }

    bsw_rbsp_trailing_bits(&w);
    if (w.overflow) {
        return AEROVM_H264_ERR_BUF_SMALL;
    }

    uint8_t nal_hdr = is_idr ? 0x65 : 0x41;
    out_pos = write_annexb_nal(out_annexb, out_cap, out_pos, nal_hdr, enc->rbsp_buf, bsw_len_bytes(&w));
    if (out_pos < 0) {
        return out_pos;
    }

    /* Swap reconstructed frame -> reference frame and pad borders for next P-slice (exact zero drift!). */
    h264_yuv_pad(&enc->rec_yuv);
    h264_yuv_frame_t tmp_f = enc->ref_yuv;
    enc->ref_yuv = enc->rec_yuv;
    enc->rec_yuv = tmp_f;
    enc->has_ref = 1;
    enc->frame_num = (enc->frame_num + 1) & 15;

    return out_pos;
}


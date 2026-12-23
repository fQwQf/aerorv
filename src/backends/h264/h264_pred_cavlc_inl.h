/* H.264 CAVLC entropy coding, Intra prediction, Motion Compensation & YUV420 buffers. */
/* ============================================================================
 * CAVLC Entropy Encoder & Decoder (ITU-T H.264 Section 9.2)
 * ============================================================================ */

static void cavlc_encode_block(h264_bs_w_t *w, const int16_t *coeffs, int max_coeff, int nc) {
    int total_coeff = 0;
    int trailing_ones = 0;
    int total_zeros = 0;
    int last_nz = -1;
    int16_t nz_levels[16];
    int nz_runs[16];

    for (int i = max_coeff - 1; i >= 0; i--) {
        if (coeffs[i] != 0) {
            last_nz = i;
            break;
        }
    }

    if (last_nz >= 0) {
        int run = 0;
        for (int i = last_nz; i >= 0; i--) {
            int16_t c = coeffs[i];
            if (c != 0) {
                nz_levels[total_coeff] = c;
                if (total_coeff > 0) {
                    nz_runs[total_coeff - 1] = run;
                }
                run = 0;
                total_coeff++;
            } else {
                run++;
                total_zeros++;
            }
        }
        nz_runs[total_coeff - 1] = run;

        while (trailing_ones < 3 && trailing_ones < total_coeff) {
            int16_t c = nz_levels[trailing_ones];
            if (c == 1 || c == -1) {
                trailing_ones++;
            } else {
                break;
            }
        }
    }

    /* 1. coeff_token */
    if (nc == -1) {
        h264_vlc_t v = COEFF_TOKEN_CHROMA_DC[total_coeff][trailing_ones];
        bsw_put_bits(w, v.code, v.len);
    } else if (nc >= 8) {
        if (total_coeff == 0) {
            bsw_put_bits(w, 3u, 6);
        } else {
            uint32_t code = (uint32_t)(((total_coeff - 1) << 2) | trailing_ones);
            bsw_put_bits(w, code, 6);
        }
    } else {
        int tbl = (nc < 2) ? 0 : (nc < 4 ? 1 : 2);
        h264_vlc_t v = COEFF_TOKEN_LUMA[tbl][total_coeff][trailing_ones];
        bsw_put_bits(w, v.code, v.len);
    }

    if (total_coeff == 0) {
        return;
    }

    /* 2. Trailing ones signs */
    for (int i = 0; i < trailing_ones; i++) {
        bsw_put_1(w, nz_levels[i] < 0 ? 1 : 0);
    }

    /* 3. Remaining non-zero levels */
    int suffix_len = (total_coeff > 10 && trailing_ones < 3) ? 1 : 0;
    for (int i = trailing_ones; i < total_coeff; i++) {
        int lvl = (int)nz_levels[i];
        int level_code = (lvl > 0) ? (2 * lvl - 2) : (-2 * lvl - 1);
        if (i == trailing_ones && trailing_ones < 3) {
            level_code -= 2;
        }
        int prefix;
        int suffix = 0;
        int suf_bits = suffix_len;

        if (suffix_len == 0) {
            if (level_code < 14) {
                prefix = level_code;
                suf_bits = 0;
            } else if (level_code < 30) {
                prefix = 14;
                suffix = level_code - 14;
                suf_bits = 4;
            } else {
                prefix = 15;
                suffix = level_code - 30;
                suf_bits = 12;
            }
        } else {
            int p = level_code >> suffix_len;
            if (p < 15) {
                prefix = p;
                suffix = level_code & ((1 << suffix_len) - 1);
                suf_bits = suffix_len;
            } else {
                prefix = 15;
                suffix = level_code - (15 << suffix_len);
                suf_bits = 12;
            }
        }

        /* Write level_prefix zeros followed by a 1 */
        if (prefix > 0) {
            bsw_put_bits(w, 0u, prefix);
        }
        bsw_put_1(w, 1);
        if (suf_bits > 0) {
            bsw_put_bits(w, (uint32_t)suffix, suf_bits);
        }

        if (suffix_len == 0) {
            suffix_len = 1;
        }
        if (h264_iabs(lvl) > (3 << (suffix_len - 1)) && suffix_len < 6) {
            suffix_len++;
        }
    }

    /* 4. total_zeros */
    if (total_coeff < max_coeff) {
        h264_vlc_t tz_vlc;
        if (max_coeff == 4) {
            tz_vlc = TOTAL_ZEROS_CHROMA_DC[total_coeff - 1][total_zeros];
        } else {
            tz_vlc = TOTAL_ZEROS_4X4[total_coeff - 1][total_zeros];
        }
        bsw_put_bits(w, tz_vlc.code, tz_vlc.len);
    }

    /* 5. run_before */
    int zeros_left = total_zeros;
    for (int i = 0; i < total_coeff - 1 && zeros_left > 0; i++) {
        int zl_idx = (zeros_left > 7 ? 7 : zeros_left) - 1;
        int run = nz_runs[i];
        h264_vlc_t rv = RUN_BEFORE_VLC[zl_idx][run];
        bsw_put_bits(w, rv.code, rv.len);
        zeros_left -= run;
    }
}

/* Fast generic VLC decoder against small static table (100% bounds-safe). */
static int cavlc_decode_coeff_token(h264_bs_r_t *r, int nc, int *out_tc, int *out_t1) {
    if (nc >= 8) {
        if (bsr_bits_left(r) < 6) {
            r->error = 1;
            return -1;
        }
        uint32_t code = bsr_read_bits(r, 6);
        if (code == 3u) {
            *out_tc = 0;
            *out_t1 = 0;
        } else {
            int tc = (int)(code >> 2) + 1;
            int t1 = (int)(code & 3u);
            if (tc > 16 || t1 > tc) {
                r->error = 1;
                return -1;
            }
            *out_tc = tc;
            *out_t1 = t1;
        }
        return 0;
    }

    int left = bsr_bits_left(r);
    if (left <= 0) {
        r->error = 1;
        return -1;
    }
    int peek_n = left < 16 ? left : 16;
    uint32_t bits = bsr_peek_bits(r, peek_n);
    if (peek_n < 16) {
        bits <<= (16 - peek_n);
    }

    if (nc == -1) {
        for (int tc = 0; tc <= 4; tc++) {
            int max_t1 = tc < 3 ? tc : 3;
            for (int t1 = 0; t1 <= max_t1; t1++) {
                h264_vlc_t v = COEFF_TOKEN_CHROMA_DC[tc][t1];
                if (v.len > 0 && v.len <= left && (bits >> (16 - v.len)) == v.code) {
                    bsr_skip_bits(r, v.len);
                    *out_tc = tc;
                    *out_t1 = t1;
                    return 0;
                }
            }
        }
    } else {
        int tbl = (nc < 2) ? 0 : (nc < 4 ? 1 : 2);
        for (int tc = 0; tc <= 16; tc++) {
            int max_t1 = tc < 3 ? tc : 3;
            for (int t1 = 0; t1 <= max_t1; t1++) {
                h264_vlc_t v = COEFF_TOKEN_LUMA[tbl][tc][t1];
                if (v.len > 0 && v.len <= left && (bits >> (16 - v.len)) == v.code) {
                    bsr_skip_bits(r, v.len);
                    *out_tc = tc;
                    *out_t1 = t1;
                    return 0;
                }
            }
        }
    }
    r->error = 1;
    return -1;
}

static int cavlc_decode_block(h264_bs_r_t *r, int16_t *out_coeffs, int max_coeff, int nc) {
    memset(out_coeffs, 0, sizeof(int16_t) * (size_t)max_coeff);

    int total_coeff = 0;
    int trailing_ones = 0;
    if (cavlc_decode_coeff_token(r, nc, &total_coeff, &trailing_ones) != 0) {
        return -1;
    }
    if (total_coeff > max_coeff || trailing_ones > total_coeff || trailing_ones > 3) {
        r->error = 1;
        return -1;
    }
    if (total_coeff == 0) {
        return 0;
    }

    int16_t levels[16];
    for (int i = 0; i < trailing_ones; i++) {
        uint32_t sgn = bsr_read_1(r);
        levels[i] = sgn ? -1 : 1;
    }
    if (r->error) {
        return -1;
    }

    int suffix_len = (total_coeff > 10 && trailing_ones < 3) ? 1 : 0;
    for (int i = trailing_ones; i < total_coeff; i++) {
        int prefix = 0;
        while (prefix < 28) {
            if (bsr_bits_left(r) <= 0) {
                r->error = 1;
                return -1;
            }
            if (bsr_read_1(r) != 0) {
                break;
            }
            prefix++;
        }
        if (prefix >= 28) {
            r->error = 1;
            return -1;
        }

        int suf_size = suffix_len;
        if (prefix == 14 && suffix_len == 0) {
            suf_size = 4;
        } else if (prefix >= 15) {
            suf_size = (prefix == 15) ? 12 : (prefix - 3);
        }
        if (suf_size > 24 || bsr_bits_left(r) < suf_size) {
            r->error = 1;
            return -1;
        }
        int suffix = (suf_size > 0) ? (int)bsr_read_bits(r, suf_size) : 0;
        int level_code = (h264_min(15, prefix) << suffix_len) + suffix;
        if (prefix >= 15 && suffix_len == 0) {
            level_code += 15;
        }
        if (prefix >= 16) {
            level_code += (1 << (prefix - 3)) - 4096;
        }
        if (i == trailing_ones && trailing_ones < 3) {
            level_code += 2;
        }
        int lvl;
        if ((level_code & 1) == 0) {
            lvl = (level_code + 2) >> 1;
        } else {
            lvl = -((level_code + 1) >> 1);
        }
        levels[i] = (int16_t)h264_clip_i(lvl, -32767, 32767);

        if (suffix_len == 0) {
            suffix_len = 1;
        }
        if (h264_iabs(lvl) > (3 << (suffix_len - 1)) && suffix_len < 6) {
            suffix_len++;
        }
    }

    int total_zeros = 0;
    if (total_coeff < max_coeff) {
        int left = bsr_bits_left(r);
        if (left <= 0) {
            r->error = 1;
            return -1;
        }
        int peek_n = left < 16 ? left : 16;
        uint32_t bits = bsr_peek_bits(r, peek_n);
        if (peek_n < 16) {
            bits <<= (16 - peek_n);
        }
        int max_tz = max_coeff - total_coeff;
        int found = 0;
        for (int tz = 0; tz <= max_tz; tz++) {
            h264_vlc_t v = (max_coeff == 4)
                ? TOTAL_ZEROS_CHROMA_DC[total_coeff - 1][tz]
                : TOTAL_ZEROS_4X4[total_coeff - 1][tz];
            if (v.len > 0 && v.len <= left && (bits >> (16 - v.len)) == v.code) {
                bsr_skip_bits(r, v.len);
                total_zeros = tz;
                found = 1;
                break;
            }
        }
        if (!found) {
            r->error = 1;
            return -1;
        }
    }

    int runs[16];
    int zeros_left = total_zeros;
    for (int i = 0; i < total_coeff - 1; i++) {
        if (zeros_left <= 0) {
            runs[i] = 0;
            continue;
        }
        int left = bsr_bits_left(r);
        if (left <= 0) {
            r->error = 1;
            return -1;
        }
        int peek_n = left < 16 ? left : 16;
        uint32_t bits = bsr_peek_bits(r, peek_n);
        if (peek_n < 16) {
            bits <<= (16 - peek_n);
        }
        int zl_idx = (zeros_left > 7 ? 7 : zeros_left) - 1;
        int max_run = zeros_left < 14 ? zeros_left : 14;
        int found = 0;
        for (int rn = 0; rn <= max_run; rn++) {
            h264_vlc_t v = RUN_BEFORE_VLC[zl_idx][rn];
            if (v.len > 0 && v.len <= left && (bits >> (16 - v.len)) == v.code) {
                bsr_skip_bits(r, v.len);
                runs[i] = rn;
                zeros_left -= rn;
                found = 1;
                break;
            }
        }
        if (!found || zeros_left < 0) {
            r->error = 1;
            return -1;
        }
    }
    runs[total_coeff - 1] = zeros_left;

    int coeff_idx = total_coeff + total_zeros - 1;
    if (coeff_idx >= max_coeff) {
        r->error = 1;
        return -1;
    }
    for (int i = 0; i < total_coeff; i++) {
        if (coeff_idx < 0 || coeff_idx >= max_coeff) {
            r->error = 1;
            return -1;
        }
        out_coeffs[coeff_idx] = levels[i];
        coeff_idx -= (runs[i] + 1);
    }
    return total_coeff;
}

/* ============================================================================
 * Intra Prediction (Shared 100% Identically Between Encoder & Decoder)
 * ============================================================================ */

static void pred_i16x16(
    int mode,
    const uint8_t *dst_origin,
    int stride,
    int avail_top,
    int avail_left,
    uint8_t pred[16 * 16]) {
    const uint8_t *top = avail_top ? (dst_origin - stride) : NULL;

    if (mode == 0 && avail_top) {
        /* Vertical */
        for (int y = 0; y < 16; y++) {
            memcpy(pred + y * 16, top, 16);
        }
        return;
    }
    if (mode == 1 && avail_left) {
        /* Horizontal */
        for (int y = 0; y < 16; y++) {
            memset(pred + y * 16, dst_origin[y * stride - 1], 16);
        }
        return;
    }
    if (mode == 3 && avail_top && avail_left) {
        /* Plane (ITU-T H.264 8.3.3.4) */
        int H = 0, V = 0;
        for (int i = 0; i < 8; i++) {
            int top_l = (i == 7) ? (int)dst_origin[-stride - 1] : (int)top[6 - i];
            int left_t = (i == 7) ? (int)dst_origin[-stride - 1] : (int)dst_origin[(6 - i) * stride - 1];
            H += (i + 1) * ((int)top[8 + i] - top_l);
            V += (i + 1) * ((int)dst_origin[(8 + i) * stride - 1] - left_t);
        }
        int a = 16 * ((int)dst_origin[15 * stride - 1] + (int)top[15]);
        int b = h264_asr(5 * H + 32, 6);
        int c = h264_asr(5 * V + 32, 6);
        for (int y = 0; y < 16; y++) {
            int row_base = a + c * (y - 7) + 16;
            for (int x = 0; x < 16; x++) {
                pred[y * 16 + x] = h264_clip_u8(h264_asr(row_base + b * (x - 7), 5));
            }
        }
        return;
    }

    /* Mode 2 (DC) or fallback */
    int dc = 128;
    if (avail_top && avail_left) {
        int sum = 16;
        for (int i = 0; i < 16; i++) {
            sum += (int)top[i] + (int)dst_origin[i * stride - 1];
        }
        dc = sum >> 5;
    } else if (avail_top) {
        int sum = 8;
        for (int i = 0; i < 16; i++) {
            sum += (int)top[i];
        }
        dc = sum >> 4;
    } else if (avail_left) {
        int sum = 8;
        for (int i = 0; i < 16; i++) {
            sum += (int)dst_origin[i * stride - 1];
        }
        dc = sum >> 4;
    }
    memset(pred, (uint8_t)dc, 256);
}

static void pred_chroma8x8(
    int mode,
    const uint8_t *dst_origin,
    int stride,
    int avail_top,
    int avail_left,
    uint8_t pred[8 * 8]) {
    const uint8_t *top = avail_top ? (dst_origin - stride) : NULL;

    if (mode == 1 && avail_left) {
        /* Horizontal */
        for (int y = 0; y < 8; y++) {
            memset(pred + y * 8, dst_origin[y * stride - 1], 8);
        }
        return;
    }
    if (mode == 2 && avail_top) {
        /* Vertical */
        for (int y = 0; y < 8; y++) {
            memcpy(pred + y * 8, top, 8);
        }
        return;
    }
    if (mode == 3 && avail_top && avail_left) {
        /* Plane (ITU-T H.264 8.3.4.4) */
        int H = 0, V = 0;
        for (int i = 0; i < 4; i++) {
            int top_l = (i == 3) ? (int)dst_origin[-stride - 1] : (int)top[2 - i];
            int left_t = (i == 3) ? (int)dst_origin[-stride - 1] : (int)dst_origin[(2 - i) * stride - 1];
            H += (i + 1) * ((int)top[4 + i] - top_l);
            V += (i + 1) * ((int)dst_origin[(4 + i) * stride - 1] - left_t);
        }
        int a = 16 * ((int)dst_origin[7 * stride - 1] + (int)top[7]);
        int b = h264_asr(17 * H + 16, 5);
        int c = h264_asr(17 * V + 16, 5);
        for (int y = 0; y < 8; y++) {
            int row_base = a + c * (y - 3) + 16;
            for (int x = 0; x < 8; x++) {
                pred[y * 8 + x] = h264_clip_u8(h264_asr(row_base + b * (x - 3), 5));
            }
        }
        return;
    }

    /* Mode 0 (DC): per 4x4 sub-block (ITU-T H.264 8.3.4.1) */
    int s_t0 = 0, s_t1 = 0, s_l0 = 0, s_l1 = 0;
    if (avail_top) {
        for (int i = 0; i < 4; i++) {
            s_t0 += (int)top[i];
            s_t1 += (int)top[4 + i];
        }
    }
    if (avail_left) {
        for (int i = 0; i < 4; i++) {
            s_l0 += (int)dst_origin[i * stride - 1];
            s_l1 += (int)dst_origin[(4 + i) * stride - 1];
        }
    }
    int dc00, dc10, dc01, dc11;
    if (avail_top && avail_left) {
        dc00 = (s_t0 + s_l0 + 4) >> 3;
        dc10 = (s_t1 + 2) >> 2;
        dc01 = (s_l1 + 2) >> 2;
        dc11 = (s_t1 + s_l1 + 4) >> 3;
    } else if (avail_top) {
        dc00 = (s_t0 + 2) >> 2;
        dc10 = (s_t1 + 2) >> 2;
        dc01 = dc00;
        dc11 = dc10;
    } else if (avail_left) {
        dc00 = (s_l0 + 2) >> 2;
        dc10 = dc00;
        dc01 = (s_l1 + 2) >> 2;
        dc11 = dc01;
    } else {
        dc00 = dc10 = dc01 = dc11 = 128;
    }
    for (int y = 0; y < 4; y++) {
        memset(pred + y * 8 + 0, (uint8_t)dc00, 4);
        memset(pred + y * 8 + 4, (uint8_t)dc10, 4);
        memset(pred + (y + 4) * 8 + 0, (uint8_t)dc01, 4);
        memset(pred + (y + 4) * 8 + 4, (uint8_t)dc11, 4);
    }
}

/* Top-right availability table for each of the 16 4x4 blocks inside a macroblock (Z-order). */
static inline int i4x4_avail_tr(int z_idx, int mb_x, int mb_y, int mb_w) {
    int bx = BLOCK_4X4_X[z_idx];
    int by = BLOCK_4X4_Y[z_idx];
    if (by == 0) {
        if (mb_y == 0) {
            return 0;
        }
        return (bx < 3) ? 1 : (mb_x + 1 < mb_w);
    }
    if (bx == 3) {
        return 0;
    }
    if (bx == 1 && (by == 1 || by == 3)) {
        return 0;
    }
    return 1;
}

static void pred_i4x4(
    int mode,
    const uint8_t *blk_origin,
    int stride,
    int avail_top,
    int avail_left,
    int avail_tr,
    uint8_t pred[16]) {
    int t[8];
    int l[4];
    int tl = 128;

    if (avail_top) {
        const uint8_t *tr = blk_origin - stride;
        t[0] = tr[0];
        t[1] = tr[1];
        t[2] = tr[2];
        t[3] = tr[3];
        if (avail_tr) {
            t[4] = tr[4];
            t[5] = tr[5];
            t[6] = tr[6];
            t[7] = tr[7];
        } else {
            t[4] = t[5] = t[6] = t[7] = t[3];
        }
    } else {
        for (int i = 0; i < 8; i++) {
            t[i] = 128;
        }
    }
    if (avail_left) {
        l[0] = blk_origin[0 * stride - 1];
        l[1] = blk_origin[1 * stride - 1];
        l[2] = blk_origin[2 * stride - 1];
        l[3] = blk_origin[3 * stride - 1];
    } else {
        l[0] = l[1] = l[2] = l[3] = 128;
    }
    if (avail_top && avail_left) {
        tl = blk_origin[-stride - 1];
    }

    switch (mode) {
    case 0: /* Vertical */
        for (int y = 0; y < 4; y++) {
            pred[y * 4 + 0] = (uint8_t)t[0];
            pred[y * 4 + 1] = (uint8_t)t[1];
            pred[y * 4 + 2] = (uint8_t)t[2];
            pred[y * 4 + 3] = (uint8_t)t[3];
        }
        break;
    case 1: /* Horizontal */
        for (int y = 0; y < 4; y++) {
            pred[y * 4 + 0] = pred[y * 4 + 1] = pred[y * 4 + 2] = pred[y * 4 + 3] = (uint8_t)l[y];
        }
        break;
    case 2: { /* DC */
        int dc = 128;
        if (avail_top && avail_left) {
            dc = (t[0] + t[1] + t[2] + t[3] + l[0] + l[1] + l[2] + l[3] + 4) >> 3;
        } else if (avail_top) {
            dc = (t[0] + t[1] + t[2] + t[3] + 2) >> 2;
        } else if (avail_left) {
            dc = (l[0] + l[1] + l[2] + l[3] + 2) >> 2;
        }
        memset(pred, (uint8_t)dc, 16);
        break;
    }
    case 3: /* Diagonal Down-Left */
        pred[0] = (uint8_t)((t[0] + 2 * t[1] + t[2] + 2) >> 2);
        pred[1] = pred[4] = (uint8_t)((t[1] + 2 * t[2] + t[3] + 2) >> 2);
        pred[2] = pred[5] = pred[8] = (uint8_t)((t[2] + 2 * t[3] + t[4] + 2) >> 2);
        pred[3] = pred[6] = pred[9] = pred[12] = (uint8_t)((t[3] + 2 * t[4] + t[5] + 2) >> 2);
        pred[7] = pred[10] = pred[13] = (uint8_t)((t[4] + 2 * t[5] + t[6] + 2) >> 2);
        pred[11] = pred[14] = (uint8_t)((t[5] + 2 * t[6] + t[7] + 2) >> 2);
        pred[15] = (uint8_t)((t[6] + 3 * t[7] + 2) >> 2);
        break;
    case 4: /* Diagonal Down-Right */
        pred[12] = (uint8_t)((l[3] + 2 * l[2] + l[1] + 2) >> 2);
        pred[8] = pred[13] = (uint8_t)((l[2] + 2 * l[1] + l[0] + 2) >> 2);
        pred[4] = pred[9] = pred[14] = (uint8_t)((l[1] + 2 * l[0] + tl + 2) >> 2);
        pred[0] = pred[5] = pred[10] = pred[15] = (uint8_t)((l[0] + 2 * tl + t[0] + 2) >> 2);
        pred[1] = pred[6] = pred[11] = (uint8_t)((tl + 2 * t[0] + t[1] + 2) >> 2);
        pred[2] = pred[7] = (uint8_t)((t[0] + 2 * t[1] + t[2] + 2) >> 2);
        pred[3] = (uint8_t)((t[1] + 2 * t[2] + t[3] + 2) >> 2);
        break;
    case 5: /* Vertical-Right */
        pred[0] = pred[9] = (uint8_t)((tl + t[0] + 1) >> 1);
        pred[1] = pred[10] = (uint8_t)((t[0] + t[1] + 1) >> 1);
        pred[2] = pred[11] = (uint8_t)((t[1] + t[2] + 1) >> 1);
        pred[3] = (uint8_t)((t[2] + t[3] + 1) >> 1);
        pred[4] = pred[13] = (uint8_t)((l[0] + 2 * tl + t[0] + 2) >> 2);
        pred[5] = pred[14] = (uint8_t)((tl + 2 * t[0] + t[1] + 2) >> 2);
        pred[6] = pred[15] = (uint8_t)((t[0] + 2 * t[1] + t[2] + 2) >> 2);
        pred[7] = (uint8_t)((t[1] + 2 * t[2] + t[3] + 2) >> 2);
        pred[8] = (uint8_t)((tl + 2 * l[0] + l[1] + 2) >> 2);
        pred[12] = (uint8_t)((l[0] + 2 * l[1] + l[2] + 2) >> 2);
        break;
    case 6: /* Horizontal-Down */
        pred[0] = pred[6] = (uint8_t)((tl + l[0] + 1) >> 1);
        pred[1] = pred[7] = (uint8_t)((l[0] + 2 * tl + t[0] + 2) >> 2);
        pred[2] = (uint8_t)((tl + 2 * t[0] + t[1] + 2) >> 2);
        pred[3] = (uint8_t)((t[0] + 2 * t[1] + t[2] + 2) >> 2);
        pred[4] = pred[10] = (uint8_t)((l[0] + l[1] + 1) >> 1);
        pred[5] = pred[11] = (uint8_t)((tl + 2 * l[0] + l[1] + 2) >> 2);
        pred[8] = pred[14] = (uint8_t)((l[1] + l[2] + 1) >> 1);
        pred[9] = pred[15] = (uint8_t)((l[0] + 2 * l[1] + l[2] + 2) >> 2);
        pred[12] = (uint8_t)((l[2] + l[3] + 1) >> 1);
        pred[13] = (uint8_t)((l[1] + 2 * l[2] + l[3] + 2) >> 2);
        break;
    case 7: /* Vertical-Left */
        pred[0] = (uint8_t)((t[0] + t[1] + 1) >> 1);
        pred[1] = pred[8] = (uint8_t)((t[1] + t[2] + 1) >> 1);
        pred[2] = pred[9] = (uint8_t)((t[2] + t[3] + 1) >> 1);
        pred[3] = pred[10] = (uint8_t)((t[3] + t[4] + 1) >> 1);
        pred[11] = (uint8_t)((t[4] + t[5] + 1) >> 1);
        pred[4] = (uint8_t)((t[0] + 2 * t[1] + t[2] + 2) >> 2);
        pred[5] = pred[12] = (uint8_t)((t[1] + 2 * t[2] + t[3] + 2) >> 2);
        pred[6] = pred[13] = (uint8_t)((t[2] + 2 * t[3] + t[4] + 2) >> 2);
        pred[7] = pred[14] = (uint8_t)((t[3] + 2 * t[4] + t[5] + 2) >> 2);
        pred[15] = (uint8_t)((t[4] + 2 * t[5] + t[6] + 2) >> 2);
        break;
    case 8: /* Horizontal-Up */
        pred[0] = (uint8_t)((l[0] + l[1] + 1) >> 1);
        pred[1] = (uint8_t)((l[0] + 2 * l[1] + l[2] + 2) >> 2);
        pred[2] = pred[4] = (uint8_t)((l[1] + l[2] + 1) >> 1);
        pred[3] = pred[5] = (uint8_t)((l[1] + 2 * l[2] + l[3] + 2) >> 2);
        pred[6] = pred[8] = (uint8_t)((l[2] + l[3] + 1) >> 1);
        pred[7] = pred[9] = (uint8_t)((l[2] + 3 * l[3] + 2) >> 2);
        pred[10] = pred[11] = pred[12] = pred[13] = pred[14] = pred[15] = (uint8_t)l[3];
        break;
    default:
        memset(pred, 128, 16);
        break;
    }
}

/* ============================================================================
 * Motion Vector Prediction & Motion Compensation (ITU-T H.264 8.4)
 * ============================================================================ */

typedef struct {
    uint8_t mb_class;        /* 0=inter, 1=I_4x4, 2=I_16x16, 3=I_PCM */
    int16_t mvx;             /* quarter-pel MV x (for 16x16 inter) */
    int16_t mvy;             /* quarter-pel MV y (for 16x16 inter) */
    uint8_t nz_y[16];        /* raster 4x4 non-zero counts (by*4 + bx) */
    uint8_t nz_cb[4];        /* raster 2x2 chroma AC non-zero counts */
    uint8_t nz_cr[4];
    uint8_t i4_mode[16];     /* raster 4x4 intra pred modes (by*4 + bx) */
} h264_mb_info_t;

static void derive_mvp_16x16(
    const h264_mb_info_t *mbs,
    int mb_x,
    int mb_y,
    int mb_w,
    int *out_mvpx,
    int *out_mvpy) {
    int ref_a = -1, ref_b = -1, ref_c = -1;
    int ax = 0, ay = 0, bx = 0, by = 0, cx = 0, cy = 0;

    if (mb_x > 0) {
        const h264_mb_info_t *ma = &mbs[mb_y * mb_w + (mb_x - 1)];
        if (ma->mb_class == 0) {
            ref_a = 0;
            ax = ma->mvx;
            ay = ma->mvy;
        }
    }
    if (mb_y > 0) {
        const h264_mb_info_t *mb = &mbs[(mb_y - 1) * mb_w + mb_x];
        if (mb->mb_class == 0) {
            ref_b = 0;
            bx = mb->mvx;
            by = mb->mvy;
        }
        if (mb_x + 1 < mb_w) {
            const h264_mb_info_t *mc = &mbs[(mb_y - 1) * mb_w + (mb_x + 1)];
            if (mc->mb_class == 0) {
                ref_c = 0;
                cx = mc->mvx;
                cy = mc->mvy;
            }
        } else if (mb_x > 0) {
            const h264_mb_info_t *md = &mbs[(mb_y - 1) * mb_w + (mb_x - 1)];
            if (md->mb_class == 0) {
                ref_c = 0;
                cx = md->mvx;
                cy = md->mvy;
            }
        }
    }

    int count0 = (ref_a == 0) + (ref_b == 0) + (ref_c == 0);
    if (count0 == 1) {
        if (ref_a == 0) {
            *out_mvpx = ax;
            *out_mvpy = ay;
        } else if (ref_b == 0) {
            *out_mvpx = bx;
            *out_mvpy = by;
        } else {
            *out_mvpx = cx;
            *out_mvpy = cy;
        }
        return;
    }
    *out_mvpx = h264_median3(ax, bx, cx);
    *out_mvpy = h264_median3(ay, by, cy);
}

static void derive_mv_skip(
    const h264_mb_info_t *mbs,
    int mb_x,
    int mb_y,
    int mb_w,
    int *out_sx,
    int *out_sy) {
    if (mb_x == 0 || mb_y == 0) {
        *out_sx = 0;
        *out_sy = 0;
        return;
    }
    const h264_mb_info_t *ma = &mbs[mb_y * mb_w + (mb_x - 1)];
    const h264_mb_info_t *mb = &mbs[(mb_y - 1) * mb_w + mb_x];
    if ((ma->mb_class == 0 && ma->mvx == 0 && ma->mvy == 0) ||
        (mb->mb_class == 0 && mb->mvx == 0 && mb->mvy == 0)) {
        *out_sx = 0;
        *out_sy = 0;
        return;
    }
    derive_mvp_16x16(mbs, mb_x, mb_y, mb_w, out_sx, out_sy);
}

/* H.264 6-tap FIR half-pel + quarter-pel luma MC (with fast integer-pel path!). */
static void mc_luma_rect(
    const uint8_t *ref_y,
    int y_stride,
    int coded_w,
    int coded_h,
    int base_x,
    int base_y,
    int w,
    int h,
    int mvx_qpel,
    int mvy_qpel,
    uint8_t *dst,
    int dst_stride) {
    int dx = h264_asr(mvx_qpel, 2);
    int dy = h264_asr(mvy_qpel, 2);
    int fx = mvx_qpel & 3;
    int fy = mvy_qpel & 3;

    /* Clamp integer source block safely within padded reference frame (padding = H264_PAD_Y = 24). */
    int rx = h264_clip_i(base_x + dx, -18, coded_w + 2);
    int ry = h264_clip_i(base_y + dy, -18, coded_h + 2);

    if (fx == 0 && fy == 0) {
        const uint8_t *src = ref_y + (ptrdiff_t)ry * (ptrdiff_t)y_stride + rx;
        for (int y = 0; y < h; y++) {
            memcpy(dst + y * dst_stride, src + y * y_stride, (size_t)w);
        }
        return;
    }

    /* Full ITU-T H.264 8.4.2.2.1 6-tap FIR luma interpolation (only needed for fractional MVs). */
    uint8_t h_full[21 * 16];
    int16_t h_raw[21 * 16];
    uint8_t v_half[16 * 16];
    uint8_t hv_half[16 * 16];

    const uint8_t *src = ref_y + (ptrdiff_t)ry * (ptrdiff_t)y_stride + rx;

    if (fx != 0) {
        int y_start = (fy != 0) ? -2 : 0;
        int y_end = (fy != 0) ? (h + 3) : h;
        for (int y = y_start; y < y_end; y++) {
            const uint8_t *r = src + (ptrdiff_t)y * (ptrdiff_t)y_stride;
            int row_i = y - y_start;
            for (int x = 0; x < w; x++) {
                int v = (int)r[x - 2] - 5 * (int)r[x - 1] + 20 * (int)r[x]
                      + 20 * (int)r[x + 1] - 5 * (int)r[x + 2] + (int)r[x + 3];
                h_raw[row_i * 16 + x] = (int16_t)v;
                h_full[row_i * 16 + x] = h264_clip_u8((v + 16) >> 5);
            }
        }
    }
    if (fy != 0) {
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int v = (int)src[(y - 2) * y_stride + x] - 5 * (int)src[(y - 1) * y_stride + x]
                      + 20 * (int)src[y * y_stride + x] + 20 * (int)src[(y + 1) * y_stride + x]
                      - 5 * (int)src[(y + 2) * y_stride + x] + (int)src[(y + 3) * y_stride + x];
                v_half[y * 16 + x] = h264_clip_u8((v + 16) >> 5);
            }
        }
    }
    if (fx != 0 && fy != 0) {
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int v = (int)h_raw[(y + 0) * 16 + x] - 5 * (int)h_raw[(y + 1) * 16 + x]
                      + 20 * (int)h_raw[(y + 2) * 16 + x] + 20 * (int)h_raw[(y + 3) * 16 + x]
                      - 5 * (int)h_raw[(y + 4) * 16 + x] + (int)h_raw[(y + 5) * 16 + x];
                hv_half[y * 16 + x] = h264_clip_u8((v + 512) >> 10);
            }
        }
    }

    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int val;
            if (fy == 0) {
                int b = h_full[y * 16 + x];
                if (fx == 2) {
                    val = b;
                } else {
                    int g = src[y * y_stride + x + (fx == 3 ? 1 : 0)];
                    val = (g + b + 1) >> 1;
                }
            } else if (fx == 0) {
                int hh = v_half[y * 16 + x];
                if (fy == 2) {
                    val = hh;
                } else {
                    int g = src[(y + (fy == 3 ? 1 : 0)) * y_stride + x];
                    val = (g + hh + 1) >> 1;
                }
            } else {
                int j = hv_half[y * 16 + x];
                if (fx == 2 && fy == 2) {
                    val = j;
                } else if (fx == 2) {
                    int b = h_full[(y + 2 + (fy == 3 ? 1 : 0)) * 16 + x];
                    val = (j + b + 1) >> 1;
                } else if (fy == 2) {
                    int hh;
                    /* Note: for fx==3, v_half at x+1 needs one extra col; compute directly */
                    if (fx == 3) {
                        int sx = x + 1;
                        int tv = (int)src[(y - 2) * y_stride + sx] - 5 * (int)src[(y - 1) * y_stride + sx]
                               + 20 * (int)src[y * y_stride + sx] + 20 * (int)src[(y + 1) * y_stride + sx]
                               - 5 * (int)src[(y + 2) * y_stride + sx] + (int)src[(y + 3) * y_stride + sx];
                        hh = h264_clip_u8((tv + 16) >> 5);
                    } else {
                        hh = v_half[y * 16 + x];
                    }
                    val = (j + hh + 1) >> 1;
                } else {
                    /* Diagonal quarter-pel (e, g, p, r): average horizontal half-pel & vertical half-pel */
                    int b = h_full[(y + 2 + (fy == 3 ? 1 : 0)) * 16 + x];
                    int hh = v_half[y * 16 + x];
                    if (fx == 3) {
                        int sx = x + 1;
                        int tv = (int)src[(y - 2) * y_stride + sx] - 5 * (int)src[(y - 1) * y_stride + sx]
                               + 20 * (int)src[y * y_stride + sx] + 20 * (int)src[(y + 1) * y_stride + sx]
                               - 5 * (int)src[(y + 2) * y_stride + sx] + (int)src[(y + 3) * y_stride + sx];
                        hh = h264_clip_u8((tv + 16) >> 5);
                    }
                    val = (b + hh + 1) >> 1;
                }
            }
            dst[y * dst_stride + x] = (uint8_t)val;
        }
    }
}

/* H.264 1/8-pel bilinear chroma MC (ITU-T H.264 8.4.2.2.2). */
static void mc_chroma_rect(
    const uint8_t *ref_c,
    int c_stride,
    int coded_cw,
    int coded_ch,
    int base_cx,
    int base_cy,
    int w,
    int h,
    int mvx_qpel,
    int mvy_qpel,
    uint8_t *dst,
    int dst_stride) {
    int dx = h264_asr(mvx_qpel, 3);
    int dy = h264_asr(mvy_qpel, 3);
    int fx = mvx_qpel & 7;
    int fy = mvy_qpel & 7;

    int rx = h264_clip_i(base_cx + dx, -10, coded_cw + 1);
    int ry = h264_clip_i(base_cy + dy, -10, coded_ch + 1);
    const uint8_t *src = ref_c + (ptrdiff_t)ry * (ptrdiff_t)c_stride + rx;

    if (fx == 0 && fy == 0) {
        for (int y = 0; y < h; y++) {
            memcpy(dst + y * dst_stride, src + y * c_stride, (size_t)w);
        }
        return;
    }

    int w00 = (8 - fx) * (8 - fy);
    int w01 = fx * (8 - fy);
    int w10 = (8 - fx) * fy;
    int w11 = fx * fy;
    for (int y = 0; y < h; y++) {
        const uint8_t *r0 = src + y * c_stride;
        const uint8_t *r1 = r0 + c_stride;
        uint8_t *d = dst + y * dst_stride;
        for (int x = 0; x < w; x++) {
            int val = w00 * (int)r0[x] + w01 * (int)r0[x + 1] + w10 * (int)r1[x] + w11 * (int)r1[x + 1];
            d[x] = (uint8_t)((val + 32) >> 6);
        }
    }
}

/* ============================================================================
 * Shared CAVLC nC & I_4x4 MPM Derivation Helpers
 * ============================================================================ */

static int calc_nc_luma(const h264_mb_info_t *mbs, int mb_x, int mb_y, int mb_w, int bx, int by) {
    int avail_a = (bx > 0) || (mb_x > 0);
    int avail_b = (by > 0) || (mb_y > 0);
    int na = 0, nb = 0;
    if (avail_a) {
        if (bx > 0) {
            na = mbs[mb_y * mb_w + mb_x].nz_y[by * 4 + (bx - 1)];
        } else {
            na = mbs[mb_y * mb_w + (mb_x - 1)].nz_y[by * 4 + 3];
        }
    }
    if (avail_b) {
        if (by > 0) {
            nb = mbs[mb_y * mb_w + mb_x].nz_y[(by - 1) * 4 + bx];
        } else {
            nb = mbs[(mb_y - 1) * mb_w + mb_x].nz_y[3 * 4 + bx];
        }
    }
    if (avail_a && avail_b) {
        return (na + nb + 1) >> 1;
    }
    if (avail_a) {
        return na;
    }
    if (avail_b) {
        return nb;
    }
    return 0;
}

static int calc_nc_chroma(const h264_mb_info_t *mbs, int mb_x, int mb_y, int mb_w, int is_cr, int cx, int cy) {
    int avail_a = (cx > 0) || (mb_x > 0);
    int avail_b = (cy > 0) || (mb_y > 0);
    int na = 0, nb = 0;
    if (avail_a) {
        const h264_mb_info_t *m = (cx > 0) ? &mbs[mb_y * mb_w + mb_x] : &mbs[mb_y * mb_w + (mb_x - 1)];
        const uint8_t *nz = is_cr ? m->nz_cr : m->nz_cb;
        na = nz[cy * 2 + (cx > 0 ? cx - 1 : 1)];
    }
    if (avail_b) {
        const h264_mb_info_t *m = (cy > 0) ? &mbs[mb_y * mb_w + mb_x] : &mbs[(mb_y - 1) * mb_w + mb_x];
        const uint8_t *nz = is_cr ? m->nz_cr : m->nz_cb;
        nb = nz[(cy > 0 ? cy - 1 : 1) * 2 + cx];
    }
    if (avail_a && avail_b) {
        return (na + nb + 1) >> 1;
    }
    if (avail_a) {
        return na;
    }
    if (avail_b) {
        return nb;
    }
    return 0;
}

static int calc_i4x4_mpm(const h264_mb_info_t *mbs, int mb_x, int mb_y, int mb_w, int bx, int by) {
    int avail_a = (bx > 0) || (mb_x > 0);
    int avail_b = (by > 0) || (mb_y > 0);
    if (!avail_a || !avail_b) {
        return 2; /* DC */
    }
    int mode_a, mode_b;
    if (bx > 0) {
        mode_a = mbs[mb_y * mb_w + mb_x].i4_mode[by * 4 + (bx - 1)];
    } else {
        const h264_mb_info_t *ma = &mbs[mb_y * mb_w + (mb_x - 1)];
        mode_a = (ma->mb_class == 1) ? (int)ma->i4_mode[by * 4 + 3] : 2;
    }
    if (by > 0) {
        mode_b = mbs[mb_y * mb_w + mb_x].i4_mode[(by - 1) * 4 + bx];
    } else {
        const h264_mb_info_t *mb = &mbs[(mb_y - 1) * mb_w + mb_x];
        mode_b = (mb->mb_class == 1) ? (int)mb->i4_mode[3 * 4 + bx] : 2;
    }
    return mode_a < mode_b ? mode_a : mode_b;
}

/* ============================================================================
 * Padded YUV420p Frame Buffer Allocation
 * ============================================================================ */

typedef struct {
    uint8_t *y_buf;
    uint8_t *cb_buf;
    uint8_t *cr_buf;
    uint8_t *y;
    uint8_t *cb;
    uint8_t *cr;
    int      y_stride;
    int      c_stride;
    int      coded_w;
    int      coded_h;
} h264_yuv_frame_t;

static int h264_yuv_alloc(h264_yuv_frame_t *f, int coded_w, int coded_h) {
    memset(f, 0, sizeof(*f));
    int y_stride = ((coded_w + 2 * H264_PAD_Y + 15) & ~15);
    int c_stride = (((coded_w >> 1) + 2 * H264_PAD_C + 15) & ~15);
    int y_rows = coded_h + 2 * H264_PAD_Y;
    int c_rows = (coded_h >> 1) + 2 * H264_PAD_C;

    f->y_buf = (uint8_t *)calloc((size_t)y_stride * (size_t)y_rows, 1);
    f->cb_buf = (uint8_t *)calloc((size_t)c_stride * (size_t)c_rows, 1);
    f->cr_buf = (uint8_t *)calloc((size_t)c_stride * (size_t)c_rows, 1);
    if (!f->y_buf || !f->cb_buf || !f->cr_buf) {
        free(f->y_buf);
        free(f->cb_buf);
        free(f->cr_buf);
        memset(f, 0, sizeof(*f));
        return AEROVM_H264_ERR_NOMEM;
    }
    f->y_stride = y_stride;
    f->c_stride = c_stride;
    f->coded_w = coded_w;
    f->coded_h = coded_h;
    f->y = f->y_buf + (size_t)H264_PAD_Y * (size_t)y_stride + H264_PAD_Y;
    f->cb = f->cb_buf + (size_t)H264_PAD_C * (size_t)c_stride + H264_PAD_C;
    f->cr = f->cr_buf + (size_t)H264_PAD_C * (size_t)c_stride + H264_PAD_C;
    return AEROVM_H264_OK;
}

static void h264_yuv_free(h264_yuv_frame_t *f) {
    free(f->y_buf);
    free(f->cb_buf);
    free(f->cr_buf);
    memset(f, 0, sizeof(*f));
}

static void h264_yuv_pad(h264_yuv_frame_t *f) {
    pad_plane(f->y, f->coded_w, f->coded_h, f->y_stride, H264_PAD_Y);
    pad_plane(f->cb, f->coded_w >> 1, f->coded_h >> 1, f->c_stride, H264_PAD_C);
    pad_plane(f->cr, f->coded_w >> 1, f->coded_h >> 1, f->c_stride, H264_PAD_C);
}


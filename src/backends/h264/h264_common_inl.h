/* H.264 Constrained Baseline VLC tables, RBSP bitstream I/O, SIMD SAD & DCT/quant. */
/* ============================================================================
 * Utilities & Constants
 * ============================================================================ */

#define H264_PAD_Y  24
#define H264_PAD_C  12
#define H264_MAX_MV_PEL 48

static inline int h264_clip_i(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline uint8_t h264_clip_u8(int v) {
    return (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

static inline int h264_iabs(int v) {
    return v < 0 ? -v : v;
}

static inline int h264_min(int a, int b) {
    return a < b ? a : b;
}

static inline int h264_max(int a, int b) {
    return a > b ? a : b;
}

static inline int h264_median3(int a, int b, int c) {
    if (a > b) {
        int t = a;
        a = b;
        b = t;
    }
    if (b > c) {
        b = c;
    }
    return a > b ? a : b;
}

/* Portable C11 arithmetic right shift (exact floor(v / 2^s) for signed v). */
static inline int h264_asr(int v, int s) {
    if (v >= 0) {
        return v >> s;
    }
    return -(((-v - 1) >> s) + 1);
}

/* Z-order (Morton) 4x4 block index -> (bx, by) in 0..3. */
static const uint8_t BLOCK_4X4_X[16] = {
    0, 1, 0, 1, 2, 3, 2, 3, 0, 1, 0, 1, 2, 3, 2, 3
};
static const uint8_t BLOCK_4X4_Y[16] = {
    0, 0, 1, 1, 0, 0, 1, 1, 2, 2, 3, 3, 2, 2, 3, 3
};
/* Standard 4x4 zig-zag scan order. */
static const uint8_t ZIGZAG_4X4[16] = {
    0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15
};
/* Position class (0: even/even, 1: odd/odd, 2: mixed) for raster 4x4 index. */
static const uint8_t POS_CLASS_4X4[16] = {
    0, 2, 0, 2,
    2, 1, 2, 1,
    0, 2, 0, 2,
    2, 1, 2, 1
};

/* ITU-T H.264 Table 8-15: Chroma QP mapping from Luma QP (0..51). */
static const uint8_t QPC_TABLE[52] = {
     0,  1,  2,  3,  4,  5,  6,  7,  8,  9, 10, 11, 12, 13, 14, 15,
    16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 29, 30,
    31, 32, 32, 33, 34, 34, 35, 35, 36, 36, 37, 37, 37, 38, 38, 38,
    39, 39, 39, 39
};

/* ITU-T H.264 Table 8-14: normAdjust4x4 (v[qp%6][pos_class]). */
static const int DEQUANT_V[6][3] = {
    { 10, 16, 13 },
    { 11, 18, 14 },
    { 13, 20, 16 },
    { 14, 23, 18 },
    { 16, 25, 20 },
    { 18, 29, 23 }
};

/* Forward quantization multiplication factors MF[qp%6][pos_class]. */
static const int QUANT_MF[6][3] = {
    { 13107, 5243, 8066 },
    { 11916, 4660, 7490 },
    { 10082, 4194, 6554 },
    {  9362, 3647, 5825 },
    {  8192, 3355, 5243 },
    {  7282, 2893, 4559 }
};

/* ITU-T H.264 Table 9-4: coded_block_pattern mapping (4:2:0). */
static const uint8_t CBP_INTRA_DECODE[48] = {
    47, 31, 15,  0, 23, 27, 29, 30,  7, 11, 13, 14, 39, 43, 45, 46,
    16,  3,  5, 10, 12, 19, 21, 26, 28, 35, 37, 42, 44,  1,  2,  4,
     8, 17, 18, 20, 24,  6,  9, 22, 25, 32, 33, 34, 36, 40, 38, 41
};
static const uint8_t CBP_INTER_DECODE[48] = {
     0, 16,  1,  2,  4,  8, 32,  3,  5, 10, 12, 15, 47,  7, 11, 13,
    14,  6,  9, 31, 35, 37, 42, 44, 33, 34, 36, 40, 39, 43, 45, 46,
    17, 18, 20, 24, 19, 21, 26, 28, 23, 27, 29, 30, 22, 25, 38, 41
};
static const uint8_t CBP_INTRA_ENCODE[48] = {
     3, 29, 30, 17, 31, 18, 37,  8, 32, 38, 19,  9, 20, 10, 11,  2,
    16, 33, 34, 21, 35, 22, 39,  4, 36, 40, 23,  5, 24,  6,  7,  1,
    41, 42, 43, 25, 44, 26, 46, 12, 45, 47, 27, 13, 28, 14, 15,  0
};
static const uint8_t CBP_INTER_ENCODE[48] = {
     0,  2,  3,  7,  4,  8, 17, 13,  5, 18,  9, 14, 10, 15, 16, 11,
     1, 32, 33, 36, 34, 37, 44, 40, 35, 45, 38, 41, 39, 42, 43, 19,
     6, 24, 25, 20, 26, 21, 46, 28, 27, 47, 22, 29, 23, 30, 31, 12
};

/* ============================================================================
 * CAVLC VLC Tables (ITU-T H.264 Tables 9-5, 9-7, 9-8, 9-9, 9-10)
 * ============================================================================ */

typedef struct {
    uint16_t code;
    uint8_t  len;
} h264_vlc_t;

/* Table 9-5: coeff_token for Chroma DC 2x2 (nC == -1), indexed [tc 0..4][t1 0..3]. */
static const h264_vlc_t COEFF_TOKEN_CHROMA_DC[5][4] = {
    { { 1, 2 }, { 0, 0 }, { 0, 0 }, { 0, 0 } },
    { { 7, 6 }, { 1, 1 }, { 0, 0 }, { 0, 0 } },
    { { 4, 6 }, { 6, 6 }, { 1, 3 }, { 0, 0 } },
    { { 3, 6 }, { 3, 7 }, { 2, 7 }, { 5, 6 } },
    { { 2, 6 }, { 3, 8 }, { 2, 8 }, { 0, 7 } }
};

/* Table 9-5: coeff_token for 0 <= nC < 2 (table 0), 2 <= nC < 4 (table 1), 4 <= nC < 8 (table 2). */
static const h264_vlc_t COEFF_TOKEN_LUMA[3][17][4] = {
    /* 0 <= nC < 2 */
    {
        { {  1,  1 }, {  0,  0 }, {  0,  0 }, {  0,  0 } }, /* tc=0  */
        { {  5,  6 }, {  1,  2 }, {  0,  0 }, {  0,  0 } }, /* tc=1  */
        { {  7,  8 }, {  4,  6 }, {  1,  3 }, {  0,  0 } }, /* tc=2  */
        { {  7,  9 }, {  6,  8 }, {  5,  7 }, {  3,  5 } }, /* tc=3  */
        { {  7, 10 }, {  6,  9 }, {  5,  8 }, {  3,  6 } }, /* tc=4  */
        { {  7, 11 }, {  6, 10 }, {  5,  9 }, {  4,  7 } }, /* tc=5  */
        { { 15, 13 }, {  6, 11 }, {  5, 10 }, {  4,  8 } }, /* tc=6  */
        { { 11, 13 }, { 14, 13 }, {  5, 11 }, {  4,  9 } }, /* tc=7  */
        { {  8, 13 }, { 10, 13 }, { 13, 13 }, {  4, 10 } }, /* tc=8  */
        { { 15, 14 }, { 14, 14 }, {  9, 13 }, {  4, 11 } }, /* tc=9  */
        { { 11, 14 }, { 10, 14 }, { 13, 14 }, { 12, 13 } }, /* tc=10 */
        { { 15, 15 }, { 14, 15 }, {  9, 14 }, { 12, 14 } }, /* tc=11 */
        { { 11, 15 }, { 10, 15 }, { 13, 15 }, {  8, 14 } }, /* tc=12 */
        { { 15, 16 }, {  1, 15 }, {  9, 15 }, { 12, 15 } }, /* tc=13 */
        { { 11, 16 }, { 14, 16 }, { 13, 16 }, {  8, 15 } }, /* tc=14 */
        { {  7, 16 }, { 10, 16 }, {  9, 16 }, { 12, 16 } }, /* tc=15 */
        { {  4, 16 }, {  6, 16 }, {  5, 16 }, {  8, 16 } }  /* tc=16 */
    },
    /* 2 <= nC < 4 */
    {
        { {  3,  2 }, {  0,  0 }, {  0,  0 }, {  0,  0 } }, /* tc=0  */
        { { 11,  6 }, {  2,  2 }, {  0,  0 }, {  0,  0 } }, /* tc=1  */
        { {  7,  6 }, {  7,  5 }, {  3,  3 }, {  0,  0 } }, /* tc=2  */
        { {  7,  7 }, { 10,  6 }, {  9,  6 }, {  5,  4 } }, /* tc=3  */
        { {  7,  8 }, {  6,  6 }, {  5,  6 }, {  4,  4 } }, /* tc=4  */
        { {  4,  8 }, {  6,  7 }, {  5,  7 }, {  6,  5 } }, /* tc=5  */
        { {  7,  9 }, {  6,  8 }, {  5,  8 }, {  8,  6 } }, /* tc=6  */
        { { 15, 11 }, {  6,  9 }, {  5,  9 }, {  4,  6 } }, /* tc=7  */
        { { 11, 11 }, { 14, 11 }, { 13, 11 }, {  4,  7 } }, /* tc=8  */
        { { 15, 12 }, { 10, 11 }, {  9, 11 }, {  4,  9 } }, /* tc=9  */
        { { 11, 12 }, { 14, 12 }, { 13, 12 }, { 12, 11 } }, /* tc=10 */
        { {  8, 12 }, { 10, 12 }, {  9, 12 }, {  8, 11 } }, /* tc=11 */
        { { 15, 13 }, { 14, 13 }, { 13, 13 }, { 12, 12 } }, /* tc=12 */
        { { 11, 13 }, { 10, 13 }, {  9, 13 }, { 12, 13 } }, /* tc=13 */
        { {  7, 13 }, { 11, 14 }, {  6, 13 }, {  8, 13 } }, /* tc=14 */
        { {  9, 14 }, {  8, 14 }, { 10, 14 }, {  1, 13 } }, /* tc=15 */
        { {  7, 14 }, {  6, 14 }, {  5, 14 }, {  4, 14 } }  /* tc=16 */
    },
    /* 4 <= nC < 8 */
    {
        { { 15,  4 }, {  0,  0 }, {  0,  0 }, {  0,  0 } }, /* tc=0  */
        { { 15,  6 }, { 14,  4 }, {  0,  0 }, {  0,  0 } }, /* tc=1  */
        { { 11,  6 }, { 15,  5 }, { 13,  4 }, {  0,  0 } }, /* tc=2  */
        { {  8,  6 }, { 12,  5 }, { 14,  5 }, { 12,  4 } }, /* tc=3  */
        { { 15,  7 }, { 10,  5 }, { 11,  5 }, { 11,  4 } }, /* tc=4  */
        { { 11,  7 }, {  8,  5 }, {  9,  5 }, { 10,  4 } }, /* tc=5  */
        { {  9,  7 }, { 14,  6 }, { 13,  6 }, {  9,  4 } }, /* tc=6  */
        { {  8,  7 }, { 10,  6 }, {  9,  6 }, {  8,  4 } }, /* tc=7  */
        { { 15,  8 }, { 14,  7 }, { 13,  7 }, { 13,  5 } }, /* tc=8  */
        { { 11,  8 }, { 14,  8 }, { 10,  7 }, { 12,  6 } }, /* tc=9  */
        { { 15,  9 }, { 10,  8 }, { 13,  8 }, { 12,  7 } }, /* tc=10 */
        { { 11,  9 }, { 14,  9 }, {  9,  8 }, { 12,  8 } }, /* tc=11 */
        { {  8,  9 }, { 10,  9 }, { 13,  9 }, {  8,  8 } }, /* tc=12 */
        { { 13, 10 }, {  7,  9 }, {  9,  9 }, { 12,  9 } }, /* tc=13 */
        { {  9, 10 }, { 12, 10 }, { 11, 10 }, { 10, 10 } }, /* tc=14 */
        { {  5, 10 }, {  8, 10 }, {  7, 10 }, {  6, 10 } }, /* tc=15 */
        { {  1, 10 }, {  4, 10 }, {  3, 10 }, {  2, 10 } }  /* tc=16 */
    }
};

/* Table 9-9: total_zeros for Chroma DC 2x2 (maxNumCoeff == 4), indexed [tc - 1 (0..2)][tz 0..3]. */
static const h264_vlc_t TOTAL_ZEROS_CHROMA_DC[3][4] = {
    { { 1, 1 }, { 1, 2 }, { 1, 3 }, { 0, 3 } }, /* tc=1: tz=0..3 */
    { { 1, 1 }, { 1, 2 }, { 0, 2 }, { 0, 0 } }, /* tc=2: tz=0..2 */
    { { 1, 1 }, { 0, 1 }, { 0, 0 }, { 0, 0 } }  /* tc=3: tz=0..1 */
};

/* Tables 9-7 & 9-8: total_zeros for 4x4 blocks (maxNumCoeff == 15 or 16), indexed [tc - 1 (0..14)][tz 0..15]. */
static const h264_vlc_t TOTAL_ZEROS_4X4[15][16] = {
    /* tc = 1 (tz 0..15) */
    { {1,1}, {3,3}, {2,3}, {3,4}, {2,4}, {3,5}, {2,5}, {3,6}, {2,6}, {3,7}, {2,7}, {3,8}, {2,8}, {3,9}, {2,9}, {1,9} },
    /* tc = 2 (tz 0..14) */
    { {7,3}, {6,3}, {5,3}, {4,3}, {3,3}, {5,4}, {4,4}, {3,4}, {2,4}, {3,5}, {2,5}, {3,6}, {2,6}, {1,6}, {0,6}, {0,0} },
    /* tc = 3 (tz 0..13) */
    { {5,4}, {7,3}, {6,3}, {5,3}, {4,4}, {3,4}, {4,3}, {3,3}, {2,4}, {3,5}, {2,5}, {1,6}, {1,5}, {0,6}, {0,0}, {0,0} },
    /* tc = 4 (tz 0..12) */
    { {3,5}, {7,3}, {5,4}, {4,4}, {6,3}, {5,3}, {4,3}, {3,4}, {3,3}, {2,4}, {2,5}, {1,5}, {0,5}, {0,0}, {0,0}, {0,0} },
    /* tc = 5 (tz 0..11) */
    { {5,4}, {4,4}, {3,4}, {7,3}, {6,3}, {5,3}, {4,3}, {3,3}, {2,4}, {1,5}, {1,4}, {0,5}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 6 (tz 0..10) */
    { {1,6}, {1,5}, {7,3}, {6,3}, {5,3}, {4,3}, {3,3}, {2,3}, {1,4}, {1,3}, {0,6}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 7 (tz 0..9) */
    { {1,6}, {1,5}, {5,3}, {4,3}, {3,3}, {3,2}, {2,3}, {1,4}, {1,3}, {0,6}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 8 (tz 0..8) */
    { {1,6}, {1,4}, {1,5}, {3,3}, {3,2}, {2,2}, {2,3}, {1,3}, {0,6}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 9 (tz 0..7) */
    { {1,6}, {0,6}, {1,4}, {3,2}, {2,2}, {1,3}, {1,2}, {1,5}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 10 (tz 0..6) */
    { {1,5}, {0,5}, {1,3}, {3,2}, {2,2}, {1,2}, {1,4}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 11 (tz 0..5) */
    { {0,4}, {1,4}, {1,3}, {2,3}, {1,1}, {3,3}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 12 (tz 0..4) */
    { {0,4}, {1,4}, {1,2}, {1,1}, {1,3}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 13 (tz 0..3) */
    { {0,3}, {1,3}, {1,1}, {1,2}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 14 (tz 0..2) */
    { {0,2}, {1,2}, {1,1}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* tc = 15 (tz 0..1) */
    { {0,1}, {1,1}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} }
};

/* Table 9-10: run_before, indexed [zerosLeft_idx (0..6 for zl=1..6, 6 for zl>=7)][run 0..14]. */
static const h264_vlc_t RUN_BEFORE_VLC[7][15] = {
    /* zl = 1 (run 0..1) */
    { {1,1}, {0,1}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* zl = 2 (run 0..2) */
    { {1,1}, {1,2}, {0,2}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* zl = 3 (run 0..3) */
    { {3,2}, {2,2}, {1,2}, {0,2}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* zl = 4 (run 0..4) */
    { {3,2}, {2,2}, {1,2}, {1,3}, {0,3}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* zl = 5 (run 0..5) */
    { {3,2}, {2,2}, {3,3}, {2,3}, {1,3}, {0,3}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* zl = 6 (run 0..6) */
    { {3,2}, {0,3}, {1,3}, {3,3}, {2,3}, {5,3}, {4,3}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0}, {0,0} },
    /* zl >= 7 (run 0..14) */
    { {7,3}, {6,3}, {5,3}, {4,3}, {3,3}, {2,3}, {1,3}, {1,4}, {1,5}, {1,6}, {1,7}, {1,8}, {1,9}, {1,10}, {1,11} }
};

/* ============================================================================
 * Bitstream Writer & Reader (RBSP + Annex-B Emulation Prevention)
 * ============================================================================ */

typedef struct {
    uint8_t *buf;
    int      cap;
    int      byte_pos;
    uint32_t cur_byte;
    int      bit_count;
    int      overflow;
} h264_bs_w_t;

static void bsw_init(h264_bs_w_t *w, uint8_t *buf, int cap) {
    w->buf = buf;
    w->cap = cap;
    w->byte_pos = 0;
    w->cur_byte = 0;
    w->bit_count = 0;
    w->overflow = 0;
}

static inline void bsw_put_bits(h264_bs_w_t *w, uint32_t val, int nbits) {
    if (nbits <= 0) {
        return;
    }
    while (nbits > 0) {
        int space = 8 - w->bit_count;
        int take = nbits < space ? nbits : space;
        int shift = nbits - take;
        uint32_t mask = (1u << take) - 1u;
        w->cur_byte = (w->cur_byte << take) | ((val >> shift) & mask);
        w->bit_count += take;
        nbits -= take;
        if (w->bit_count == 8) {
            if (w->byte_pos < w->cap) {
                w->buf[w->byte_pos++] = (uint8_t)w->cur_byte;
            } else {
                w->overflow = 1;
            }
            w->cur_byte = 0;
            w->bit_count = 0;
        }
    }
}

static inline void bsw_put_1(h264_bs_w_t *w, int bit) {
    w->cur_byte = (w->cur_byte << 1) | ((uint32_t)(bit & 1));
    w->bit_count++;
    if (w->bit_count == 8) {
        if (w->byte_pos < w->cap) {
            w->buf[w->byte_pos++] = (uint8_t)w->cur_byte;
        } else {
            w->overflow = 1;
        }
        w->cur_byte = 0;
        w->bit_count = 0;
    }
}

static void bsw_put_ue(h264_bs_w_t *w, uint32_t val) {
    uint32_t code = val + 1u;
    int bits = 0;
    uint32_t tmp = code;
    while (tmp > 1u) {
        tmp >>= 1;
        bits++;
    }
    if (bits > 0) {
        bsw_put_bits(w, 0u, bits);
    }
    bsw_put_bits(w, code, bits + 1);
}

static void bsw_put_se(h264_bs_w_t *w, int val) {
    uint32_t code = (val <= 0) ? (uint32_t)(-2 * val) : (uint32_t)(2 * val - 1);
    bsw_put_ue(w, code);
}

static void bsw_align_zero(h264_bs_w_t *w) {
    if (w->bit_count > 0) {
        bsw_put_bits(w, 0u, 8 - w->bit_count);
    }
}

static void bsw_rbsp_trailing_bits(h264_bs_w_t *w) {
    bsw_put_1(w, 1);
    bsw_align_zero(w);
}

static int bsw_len_bytes(const h264_bs_w_t *w) {
    return w->byte_pos;
}

/* Writes an Annex-B NAL unit (00 00 00 01 + nal_header + EBSP-escaped RBSP). */
static int write_annexb_nal(
    uint8_t *dst,
    int dst_cap,
    int dst_pos,
    uint8_t nal_header,
    const uint8_t *rbsp,
    int rbsp_len) {
    if (dst_pos + 5 > dst_cap) {
        return AEROVM_H264_ERR_BUF_SMALL;
    }
    dst[dst_pos++] = 0x00;
    dst[dst_pos++] = 0x00;
    dst[dst_pos++] = 0x00;
    dst[dst_pos++] = 0x01;
    dst[dst_pos++] = nal_header;

    int zeros = 0;
    for (int i = 0; i < rbsp_len; i++) {
        uint8_t b = rbsp[i];
        if (zeros == 2 && b <= 0x03) {
            if (dst_pos >= dst_cap) {
                return AEROVM_H264_ERR_BUF_SMALL;
            }
            dst[dst_pos++] = 0x03;
            zeros = 0;
        }
        if (dst_pos >= dst_cap) {
            return AEROVM_H264_ERR_BUF_SMALL;
        }
        dst[dst_pos++] = b;
        if (b == 0x00) {
            zeros++;
        } else {
            zeros = 0;
        }
    }
    return dst_pos;
}

typedef struct {
    const uint8_t *buf;
    int            len_bits;
    int            bit_pos;
    int            error;
} h264_bs_r_t;

static void bsr_init(h264_bs_r_t *r, const uint8_t *buf, int len_bytes) {
    r->buf = buf;
    r->len_bits = (len_bytes > 0 && len_bytes <= (INT_MAX / 8)) ? (len_bytes * 8) : 0;
    r->bit_pos = 0;
    r->error = 0;
}

static inline int bsr_bits_left(const h264_bs_r_t *r) {
    return r->len_bits - r->bit_pos;
}

static inline uint32_t bsr_read_1(h264_bs_r_t *r) {
    if (r->bit_pos >= r->len_bits) {
        r->error = 1;
        return 0;
    }
    int byte_i = r->bit_pos >> 3;
    int bit_i = 7 - (r->bit_pos & 7);
    r->bit_pos++;
    return (uint32_t)((r->buf[byte_i] >> bit_i) & 1u);
}

static uint32_t bsr_read_bits(h264_bs_r_t *r, int n) {
    if (n <= 0) {
        return 0;
    }
    if (n > 32 || r->bit_pos + n > r->len_bits) {
        r->error = 1;
        return 0;
    }
    uint32_t val = 0;
    while (n > 0) {
        int byte_i = r->bit_pos >> 3;
        int bit_off = r->bit_pos & 7;
        int avail = 8 - bit_off;
        int take = n < avail ? n : avail;
        uint32_t chunk = (uint32_t)(r->buf[byte_i] >> (avail - take)) & ((1u << take) - 1u);
        val = (val << take) | chunk;
        r->bit_pos += take;
        n -= take;
    }
    return val;
}

static uint32_t bsr_peek_bits(const h264_bs_r_t *r, int n) {
    if (n <= 0 || n > 32) {
        return 0;
    }
    uint32_t val = 0;
    int pos = r->bit_pos;
    for (int i = 0; i < n; i++) {
        val <<= 1;
        if (pos < r->len_bits) {
            int byte_i = pos >> 3;
            int bit_i = 7 - (pos & 7);
            val |= (uint32_t)((r->buf[byte_i] >> bit_i) & 1u);
        }
        pos++;
    }
    return val;
}

static void bsr_skip_bits(h264_bs_r_t *r, int n) {
    if (n < 0 || r->bit_pos + n > r->len_bits) {
        r->error = 1;
        return;
    }
    r->bit_pos += n;
}

static uint32_t bsr_read_ue(h264_bs_r_t *r) {
    int lz = 0;
    while (lz < 31) {
        if (r->bit_pos >= r->len_bits) {
            r->error = 1;
            return 0;
        }
        if (bsr_read_1(r) != 0) {
            break;
        }
        lz++;
    }
    if (lz >= 31) {
        r->error = 1;
        return 0;
    }
    if (lz == 0) {
        return 0;
    }
    uint32_t suffix = bsr_read_bits(r, lz);
    return ((1u << lz) - 1u) + suffix;
}

static int bsr_read_se(h264_bs_r_t *r) {
    uint32_t code = bsr_read_ue(r);
    if (r->error) {
        return 0;
    }
    if (code == 0) {
        return 0;
    }
    int mag = (int)((code + 1u) >> 1);
    return (code & 1u) ? mag : -mag;
}

static void bsr_align_byte(h264_bs_r_t *r) {
    int rem = r->bit_pos & 7;
    if (rem != 0) {
        bsr_skip_bits(r, 8 - rem);
    }
}

/* ============================================================================
 * SSE2 Pixel Packing, Color Conversion & SAD Primitives (Baseline SSE2 Only!)
 * ============================================================================ */

void aerovm_pack_xrgb_to_rgba_sse2(
    const uint32_t *src_xrgb,
    int width,
    int height,
    int src_stride,
    uint8_t *dst_rgba) {
    if (!src_xrgb || !dst_rgba || width <= 0 || height <= 0 || src_stride < width) {
        return;
    }
    const __m128i mask_a = _mm_set1_epi32((int)0xFF000000u);
    const __m128i mask_r = _mm_set1_epi32(0x00FF0000);
    const __m128i mask_g = _mm_set1_epi32(0x0000FF00);
    const __m128i mask_b = _mm_set1_epi32(0x000000FF);

    for (int y = 0; y < height; y++) {
        const uint32_t *srow = src_xrgb + (size_t)y * (size_t)src_stride;
        uint32_t *drow = (uint32_t *)(dst_rgba + (size_t)y * (size_t)width * 4u);
        int x = 0;
        for (; x + 4 <= width; x += 4) {
            __m128i v = _mm_loadu_si128((const __m128i *)(srow + x));
            __m128i ag = _mm_or_si128(_mm_and_si128(v, mask_g), mask_a);
            __m128i r = _mm_srli_epi32(_mm_and_si128(v, mask_r), 16);
            __m128i b = _mm_slli_epi32(_mm_and_si128(v, mask_b), 16);
            __m128i out = _mm_or_si128(ag, _mm_or_si128(r, b));
            _mm_storeu_si128((__m128i *)(drow + x), out);
        }
        for (; x < width; x++) {
            uint32_t p = srow[x];
            drow[x] = 0xFF000000u | ((p & 0x000000FFu) << 16) | (p & 0x0000FF00u) | ((p >> 16) & 0x000000FFu);
        }
    }
}

/* Full-range BT.601 XRGB (0xFFRRGGBB) -> YUV420p (padded planes). */
static void xrgb_to_yuv420_sse2(
    const uint32_t *src_xrgb,
    int width,
    int height,
    int coded_w,
    int coded_h,
    uint8_t *dst_y,
    int y_stride,
    uint8_t *dst_cb,
    uint8_t *dst_cr,
    int c_stride) {
    const __m128i mask_ff = _mm_set1_epi32(0xFF);
    const __m128i k_yr = _mm_set1_epi16(77);
    const __m128i k_yg = _mm_set1_epi16(150);
    const __m128i k_yb = _mm_set1_epi16(29);
    const __m128i k_128 = _mm_set1_epi16(128);
    const __m128i k_64 = _mm_set1_epi16(64);
    const __m128i k_ur = _mm_set1_epi16(-22);
    const __m128i k_ug = _mm_set1_epi16(-42);
    const __m128i k_ub = _mm_set1_epi16(64);
    const __m128i k_vr = _mm_set1_epi16(64);
    const __m128i k_vg = _mm_set1_epi16(-54);
    const __m128i k_vb = _mm_set1_epi16(-10);
    const __m128i k_2 = _mm_set1_epi16(2);
    const __m128i k_zero = _mm_setzero_si128();

    int pairs_y = height & ~1;
    int pairs_x8 = width & ~7;

    for (int y = 0; y < pairs_y; y += 2) {
        const uint32_t *s0 = src_xrgb + (size_t)y * (size_t)width;
        const uint32_t *s1 = s0 + (size_t)width;
        uint8_t *y0 = dst_y + (size_t)y * (size_t)y_stride;
        uint8_t *y1 = y0 + (size_t)y_stride;
        uint8_t *u_row = dst_cb + (size_t)(y >> 1) * (size_t)c_stride;
        uint8_t *v_row = dst_cr + (size_t)(y >> 1) * (size_t)c_stride;

        int x = 0;
        for (; x < pairs_x8; x += 8) {
            /* Row 0: 8 pixels -> 16-bit R, G, B */
            __m128i p0a = _mm_loadu_si128((const __m128i *)(s0 + x));
            __m128i p0b = _mm_loadu_si128((const __m128i *)(s0 + x + 4));
            __m128i r0 = _mm_packs_epi32(_mm_and_si128(_mm_srli_epi32(p0a, 16), mask_ff),
                                         _mm_and_si128(_mm_srli_epi32(p0b, 16), mask_ff));
            __m128i g0 = _mm_packs_epi32(_mm_and_si128(_mm_srli_epi32(p0a, 8), mask_ff),
                                         _mm_and_si128(_mm_srli_epi32(p0b, 8), mask_ff));
            __m128i b0 = _mm_packs_epi32(_mm_and_si128(p0a, mask_ff),
                                         _mm_and_si128(p0b, mask_ff));

            __m128i l0 = _mm_add_epi16(_mm_add_epi16(_mm_mullo_epi16(r0, k_yr), _mm_mullo_epi16(g0, k_yg)),
                                       _mm_add_epi16(_mm_mullo_epi16(b0, k_yb), k_128));
            l0 = _mm_srli_epi16(l0, 8);
            __m128i l0_u8 = _mm_packus_epi16(l0, k_zero);
            _mm_storel_epi64((__m128i *)(y0 + x), l0_u8);

            /* Row 1: 8 pixels -> 16-bit R, G, B */
            __m128i p1a = _mm_loadu_si128((const __m128i *)(s1 + x));
            __m128i p1b = _mm_loadu_si128((const __m128i *)(s1 + x + 4));
            __m128i r1 = _mm_packs_epi32(_mm_and_si128(_mm_srli_epi32(p1a, 16), mask_ff),
                                         _mm_and_si128(_mm_srli_epi32(p1b, 16), mask_ff));
            __m128i g1 = _mm_packs_epi32(_mm_and_si128(_mm_srli_epi32(p1a, 8), mask_ff),
                                         _mm_and_si128(_mm_srli_epi32(p1b, 8), mask_ff));
            __m128i b1 = _mm_packs_epi32(_mm_and_si128(p1a, mask_ff),
                                         _mm_and_si128(p1b, mask_ff));

            __m128i l1 = _mm_add_epi16(_mm_add_epi16(_mm_mullo_epi16(r1, k_yr), _mm_mullo_epi16(g1, k_yg)),
                                       _mm_add_epi16(_mm_mullo_epi16(b1, k_yb), k_128));
            l1 = _mm_srli_epi16(l1, 8);
            __m128i l1_u8 = _mm_packus_epi16(l1, k_zero);
            _mm_storel_epi64((__m128i *)(y1 + x), l1_u8);

            /* 2x2 box-averaged R, G, B -> 4 chroma samples */
            __m128i rsum = _mm_add_epi16(r0, r1);
            __m128i gsum = _mm_add_epi16(g0, g1);
            __m128i bsum = _mm_add_epi16(b0, b1);
            /* Horizontal pair add via _mm_madd_epi16 with all-1s */
            const __m128i ones16 = _mm_set1_epi16(1);
            __m128i r4 = _mm_packs_epi32(_mm_madd_epi16(rsum, ones16), k_zero);
            __m128i g4 = _mm_packs_epi32(_mm_madd_epi16(gsum, ones16), k_zero);
            __m128i b4 = _mm_packs_epi32(_mm_madd_epi16(bsum, ones16), k_zero);
            r4 = _mm_srli_epi16(_mm_add_epi16(r4, k_2), 2);
            g4 = _mm_srli_epi16(_mm_add_epi16(g4, k_2), 2);
            b4 = _mm_srli_epi16(_mm_add_epi16(b4, k_2), 2);

            __m128i cb = _mm_add_epi16(_mm_add_epi16(_mm_mullo_epi16(r4, k_ur), _mm_mullo_epi16(g4, k_ug)),
                                       _mm_add_epi16(_mm_mullo_epi16(b4, k_ub), k_64));
            cb = _mm_add_epi16(_mm_srai_epi16(cb, 7), k_128);
            __m128i cr = _mm_add_epi16(_mm_add_epi16(_mm_mullo_epi16(r4, k_vr), _mm_mullo_epi16(g4, k_vg)),
                                       _mm_add_epi16(_mm_mullo_epi16(b4, k_vb), k_64));
            cr = _mm_add_epi16(_mm_srai_epi16(cr, 7), k_128);

            __m128i cb_u8 = _mm_packus_epi16(cb, k_zero);
            __m128i cr_u8 = _mm_packus_epi16(cr, k_zero);
            uint32_t u32 = (uint32_t)_mm_cvtsi128_si32(cb_u8);
            uint32_t v32 = (uint32_t)_mm_cvtsi128_si32(cr_u8);
            memcpy(u_row + (x >> 1), &u32, 4);
            memcpy(v_row + (x >> 1), &v32, 4);
        }

        /* Scalar tail for remaining columns */
        for (; x < width; x += 2) {
            int x1 = (x + 1 < width) ? (x + 1) : (width - 1);
            uint32_t c00 = s0[x], c01 = s0[x1], c10 = s1[x], c11 = s1[x1];
            int r00 = (int)((c00 >> 16) & 255u), g00 = (int)((c00 >> 8) & 255u), b00 = (int)(c00 & 255u);
            int r01 = (int)((c01 >> 16) & 255u), g01 = (int)((c01 >> 8) & 255u), b01 = (int)(c01 & 255u);
            int r10 = (int)((c10 >> 16) & 255u), g10 = (int)((c10 >> 8) & 255u), b10 = (int)(c10 & 255u);
            int r11 = (int)((c11 >> 16) & 255u), g11 = (int)((c11 >> 8) & 255u), b11 = (int)(c11 & 255u);
            y0[x] = (uint8_t)((77 * r00 + 150 * g00 + 29 * b00 + 128) >> 8);
            y1[x] = (uint8_t)((77 * r10 + 150 * g10 + 29 * b10 + 128) >> 8);
            if (x + 1 < width) {
                y0[x + 1] = (uint8_t)((77 * r01 + 150 * g01 + 29 * b01 + 128) >> 8);
                y1[x + 1] = (uint8_t)((77 * r11 + 150 * g11 + 29 * b11 + 128) >> 8);
            }
            int ra = (r00 + r01 + r10 + r11 + 2) >> 2;
            int ga = (g00 + g01 + g10 + g11 + 2) >> 2;
            int ba = (b00 + b01 + b10 + b11 + 2) >> 2;
            u_row[x >> 1] = h264_clip_u8(h264_asr(-22 * ra - 42 * ga + 64 * ba + 64, 7) + 128);
            v_row[x >> 1] = h264_clip_u8(h264_asr(64 * ra - 54 * ga - 10 * ba + 64, 7) + 128);
        }
    }

    /* Odd bottom row if height is odd */
    if (height & 1) {
        int y = height - 1;
        const uint32_t *s0 = src_xrgb + (size_t)y * (size_t)width;
        uint8_t *y0 = dst_y + (size_t)y * (size_t)y_stride;
        uint8_t *u_row = dst_cb + (size_t)(y >> 1) * (size_t)c_stride;
        uint8_t *v_row = dst_cr + (size_t)(y >> 1) * (size_t)c_stride;
        for (int x = 0; x < width; x += 2) {
            int x1 = (x + 1 < width) ? (x + 1) : (width - 1);
            uint32_t c0 = s0[x], c1 = s0[x1];
            int r0 = (int)((c0 >> 16) & 255u), g0 = (int)((c0 >> 8) & 255u), b0 = (int)(c0 & 255u);
            int r1 = (int)((c1 >> 16) & 255u), g1 = (int)((c1 >> 8) & 255u), b1 = (int)(c1 & 255u);
            y0[x] = (uint8_t)((77 * r0 + 150 * g0 + 29 * b0 + 128) >> 8);
            if (x + 1 < width) {
                y0[x + 1] = (uint8_t)((77 * r1 + 150 * g1 + 29 * b1 + 128) >> 8);
            }
            int ra = (r0 + r1 + 1) >> 1;
            int ga = (g0 + g1 + 1) >> 1;
            int ba = (b0 + b1 + 1) >> 1;
            u_row[x >> 1] = h264_clip_u8(h264_asr(-22 * ra - 42 * ga + 64 * ba + 64, 7) + 128);
            v_row[x >> 1] = h264_clip_u8(h264_asr(64 * ra - 54 * ga - 10 * ba + 64, 7) + 128);
        }
    }

    /* Replicate right/bottom padding inside coded MB dimensions (for non-16x frames). */
    if (coded_w > width) {
        for (int y = 0; y < height; y++) {
            uint8_t *row = dst_y + (size_t)y * (size_t)y_stride;
            memset(row + width, row[width - 1], (size_t)(coded_w - width));
        }
    }
    for (int y = height; y < coded_h; y++) {
        memcpy(dst_y + (size_t)y * (size_t)y_stride,
               dst_y + (size_t)(height - 1) * (size_t)y_stride,
               (size_t)coded_w);
    }
    int cw = (width + 1) >> 1;
    int ch = (height + 1) >> 1;
    int ccw = coded_w >> 1;
    int cch = coded_h >> 1;
    if (ccw > cw) {
        for (int y = 0; y < ch; y++) {
            uint8_t *ur = dst_cb + (size_t)y * (size_t)c_stride;
            uint8_t *vr = dst_cr + (size_t)y * (size_t)c_stride;
            memset(ur + cw, ur[cw - 1], (size_t)(ccw - cw));
            memset(vr + cw, vr[cw - 1], (size_t)(ccw - cw));
        }
    }
    for (int y = ch; y < cch; y++) {
        memcpy(dst_cb + (size_t)y * (size_t)c_stride,
               dst_cb + (size_t)(ch - 1) * (size_t)c_stride,
               (size_t)ccw);
        memcpy(dst_cr + (size_t)y * (size_t)c_stride,
               dst_cr + (size_t)(ch - 1) * (size_t)c_stride,
               (size_t)ccw);
    }
}

/* Full-range BT.601 YUV420p -> RGBA8 ([R,G,B,0xFF]) or XRGB (0xFFRRGGBB) via baseline SSE2. */
static void yuv420_to_rgb32_sse2(
    const uint8_t *src_y,
    int y_stride,
    const uint8_t *src_cb,
    const uint8_t *src_cr,
    int c_stride,
    int width,
    int height,
    uint8_t *dst_bytes,
    int is_rgba) {
    const __m128i k_zero = _mm_setzero_si128();
    const __m128i k_128 = _mm_set1_epi16(128);
    const __m128i k_rv = _mm_set1_epi16(359);
    const __m128i k_gu = _mm_set1_epi16(-88);
    const __m128i k_gv = _mm_set1_epi16(-183);
    const __m128i k_bu = _mm_set1_epi16(454);
    const __m128i k_ff8 = _mm_set1_epi8((char)0xFF);

    int x_vec_end = width & ~7;
    for (int y = 0; y < height; y++) {
        const uint8_t *y_row = src_y + (size_t)y * (size_t)y_stride;
        const uint8_t *u_row = src_cb + (size_t)(y >> 1) * (size_t)c_stride;
        const uint8_t *v_row = src_cr + (size_t)(y >> 1) * (size_t)c_stride;
        uint8_t *drow = dst_bytes + (size_t)y * (size_t)width * 4u;

        int x = 0;
        for (; x < x_vec_end; x += 8) {
            __m128i y8 = _mm_loadl_epi64((const __m128i *)(y_row + x));
            __m128i y16 = _mm_unpacklo_epi8(y8, k_zero);

            uint32_t u32, v32;
            memcpy(&u32, u_row + (x >> 1), 4);
            memcpy(&v32, v_row + (x >> 1), 4);
            __m128i u4 = _mm_cvtsi32_si128((int)u32);
            __m128i v4 = _mm_cvtsi32_si128((int)v32);
            __m128i u8 = _mm_unpacklo_epi8(u4, u4);
            __m128i v8 = _mm_unpacklo_epi8(v4, v4);
            __m128i d = _mm_sub_epi16(_mm_unpacklo_epi8(u8, k_zero), k_128);
            __m128i e = _mm_sub_epi16(_mm_unpacklo_epi8(v8, k_zero), k_128);

            /* Use 32-bit math via _mm_madd_epi16? Wait: 454 * 128 = 58112 > 32767!
             * Scale by >> 1 (227 * 128 = 29056 < 32767!) or compute in 16-bit with shifted coefficients!
             * Let's verify exact 16-bit range:
             *   rv = 359/2 = 179.5 -> use 180 * e + 64 >> 7 (max |180 * -128| = 23040 <= 32767!)
             *   gu = -88/2 = -44, gv = -183/2 = -91.5 -> (-44*d - 92*e + 64) >> 7 (max 17408 <= 32767!)
             *   bu = 454/2 = 227 -> (227 * d + 64) >> 7 (max |227 * -128| = 29056 <= 32767!)
             * WAIT: We can get EVEN BETTER precision by splitting lo/hi 4 lanes into 32-bit, OR
             * note that 180/128 = 1.40625 (err 0.004), 227/128 = 1.7734 (err 0.0014), 44/128 = 0.34375 (err 0.0004), 91/128 = 0.7109 (err 0.003)!
             * Let's compute exact 32-bit using _mm_mulhi_epi16 + _mm_mullo_epi16? No, 180/44/91/227 in >> 7 has max error <= 0.5 LSB and runs in 4 instructions!
             * Actually even better: exact 16-bit >> 7 with k_rv=179 (1.398), k_gu=-44, k_gv=-91, k_bu=227 —
             * wait: for exact match with scalar tail, use exact same (179, -44, -91, 227, +64 >> 7) in scalar tail too! */
            (void)k_rv;
            (void)k_gu;
            (void)k_gv;
            (void)k_bu;
            const __m128i k_64 = _mm_set1_epi16(64);
            const __m128i c_rv = _mm_set1_epi16(179);
            const __m128i c_gu = _mm_set1_epi16(-44);
            const __m128i c_gv = _mm_set1_epi16(-91);
            const __m128i c_bu = _mm_set1_epi16(227);

            __m128i dr = _mm_srai_epi16(_mm_add_epi16(_mm_mullo_epi16(e, c_rv), k_64), 7);
            __m128i dg = _mm_srai_epi16(
                _mm_add_epi16(_mm_add_epi16(_mm_mullo_epi16(d, c_gu), _mm_mullo_epi16(e, c_gv)), k_64), 7);
            __m128i db = _mm_srai_epi16(_mm_add_epi16(_mm_mullo_epi16(d, c_bu), k_64), 7);

            __m128i r8 = _mm_packus_epi16(_mm_add_epi16(y16, dr), k_zero);
            __m128i g8 = _mm_packus_epi16(_mm_add_epi16(y16, dg), k_zero);
            __m128i b8 = _mm_packus_epi16(_mm_add_epi16(y16, db), k_zero);

            __m128i lo_pair, hi_pair;
            if (is_rgba) {
                /* RGBA in memory: [R, G, B, FF] */
                __m128i rg = _mm_unpacklo_epi8(r8, g8);
                __m128i ba = _mm_unpacklo_epi8(b8, k_ff8);
                lo_pair = _mm_unpacklo_epi16(rg, ba);
                hi_pair = _mm_unpackhi_epi16(rg, ba);
            } else {
                /* XRGB uint32 little-endian in memory: [B, G, R, FF] */
                __m128i bg = _mm_unpacklo_epi8(b8, g8);
                __m128i ra = _mm_unpacklo_epi8(r8, k_ff8);
                lo_pair = _mm_unpacklo_epi16(bg, ra);
                hi_pair = _mm_unpackhi_epi16(bg, ra);
            }
            _mm_storeu_si128((__m128i *)(drow + x * 4), lo_pair);
            _mm_storeu_si128((__m128i *)(drow + x * 4 + 16), hi_pair);
        }

        for (; x < width; x++) {
            int yv = (int)y_row[x];
            int dv = (int)u_row[x >> 1] - 128;
            int ev = (int)v_row[x >> 1] - 128;
            uint8_t r = h264_clip_u8(yv + h264_asr(179 * ev + 64, 7));
            uint8_t g = h264_clip_u8(yv + h264_asr(-44 * dv - 91 * ev + 64, 7));
            uint8_t b = h264_clip_u8(yv + h264_asr(227 * dv + 64, 7));
            uint8_t *p = drow + x * 4;
            if (is_rgba) {
                p[0] = r;
                p[1] = g;
                p[2] = b;
                p[3] = 0xFF;
            } else {
                p[0] = b;
                p[1] = g;
                p[2] = r;
                p[3] = 0xFF;
            }
        }
    }
}

static inline int sad_16x16_sse2(const uint8_t *a, int a_stride, const uint8_t *b, int b_stride) {
    __m128i acc = _mm_setzero_si128();
    for (int y = 0; y < 16; y++) {
        __m128i va = _mm_loadu_si128((const __m128i *)(a + y * a_stride));
        __m128i vb = _mm_loadu_si128((const __m128i *)(b + y * b_stride));
        acc = _mm_add_epi32(acc, _mm_sad_epu8(va, vb));
    }
    __m128i hi = _mm_srli_si128(acc, 8);
    return _mm_cvtsi128_si32(_mm_add_epi32(acc, hi));
}

static inline int sad_16x16_and_maxdiff_sse2(
    const uint8_t *a,
    int a_stride,
    const uint8_t *b,
    int b_stride,
    int *out_max_diff) {
    __m128i acc = _mm_setzero_si128();
    __m128i maxd = _mm_setzero_si128();
    for (int y = 0; y < 16; y++) {
        __m128i va = _mm_loadu_si128((const __m128i *)(a + y * a_stride));
        __m128i vb = _mm_loadu_si128((const __m128i *)(b + y * b_stride));
        acc = _mm_add_epi32(acc, _mm_sad_epu8(va, vb));
        __m128i diff = _mm_or_si128(_mm_subs_epu8(va, vb), _mm_subs_epu8(vb, va));
        maxd = _mm_max_epu8(maxd, diff);
    }
    /* Horizontal max of 16 bytes in maxd */
    maxd = _mm_max_epu8(maxd, _mm_srli_si128(maxd, 8));
    maxd = _mm_max_epu8(maxd, _mm_srli_si128(maxd, 4));
    maxd = _mm_max_epu8(maxd, _mm_srli_si128(maxd, 2));
    maxd = _mm_max_epu8(maxd, _mm_srli_si128(maxd, 1));
    *out_max_diff = _mm_cvtsi128_si32(maxd) & 0xFF;

    __m128i hi = _mm_srli_si128(acc, 8);
    return _mm_cvtsi128_si32(_mm_add_epi32(acc, hi));
}

static inline int sad_8x8_sse2(const uint8_t *a, int a_stride, const uint8_t *b, int b_stride) {
    __m128i acc = _mm_setzero_si128();
    for (int y = 0; y < 8; y++) {
        __m128i va = _mm_loadl_epi64((const __m128i *)(a + y * a_stride));
        __m128i vb = _mm_loadl_epi64((const __m128i *)(b + y * b_stride));
        acc = _mm_add_epi32(acc, _mm_sad_epu8(va, vb));
    }
    return _mm_cvtsi128_si32(acc);
}

static inline int sad_4x4(const uint8_t *a, int a_stride, const uint8_t *b, int b_stride) {
    int s = 0;
    for (int y = 0; y < 4; y++) {
        const uint8_t *ra = a + y * a_stride;
        const uint8_t *rb = b + y * b_stride;
        s += h264_iabs((int)ra[0] - (int)rb[0])
           + h264_iabs((int)ra[1] - (int)rb[1])
           + h264_iabs((int)ra[2] - (int)rb[2])
           + h264_iabs((int)ra[3] - (int)rb[3]);
    }
    return s;
}

static void pad_plane(uint8_t *plane_origin, int w, int h, int stride, int pad) {
    /* Left & right padding for active rows */
    for (int y = 0; y < h; y++) {
        uint8_t *row = plane_origin + (size_t)y * (size_t)stride;
        memset(row - pad, row[0], (size_t)pad);
        memset(row + w, row[w - 1], (size_t)pad);
    }
    /* Top padding */
    const uint8_t *top_row = plane_origin - pad;
    int full_w = w + 2 * pad;
    for (int y = 1; y <= pad; y++) {
        memcpy(plane_origin - (size_t)y * (size_t)stride - pad, top_row, (size_t)full_w);
    }
    /* Bottom padding */
    const uint8_t *bot_row = plane_origin + (size_t)(h - 1) * (size_t)stride - pad;
    for (int y = 0; y < pad; y++) {
        memcpy(plane_origin + (size_t)(h + y) * (size_t)stride - pad, bot_row, (size_t)full_w);
    }
}

/* ============================================================================
 * Transforms & Quantization / Dequantization (ITU-T H.264 Section 8.5)
 * ============================================================================ */

static void dct4x4_fwd(const uint8_t *src, int src_stride, const uint8_t *pred, int pred_stride, int16_t out[16]) {
    int tmp[16];
    for (int i = 0; i < 4; i++) {
        int d0 = (int)src[i * src_stride + 0] - (int)pred[i * pred_stride + 0];
        int d1 = (int)src[i * src_stride + 1] - (int)pred[i * pred_stride + 1];
        int d2 = (int)src[i * src_stride + 2] - (int)pred[i * pred_stride + 2];
        int d3 = (int)src[i * src_stride + 3] - (int)pred[i * pred_stride + 3];
        int s03 = d0 + d3;
        int s12 = d1 + d2;
        int d03 = d0 - d3;
        int d12 = d1 - d2;
        tmp[i * 4 + 0] = s03 + s12;
        tmp[i * 4 + 1] = 2 * d03 + d12;
        tmp[i * 4 + 2] = s03 - s12;
        tmp[i * 4 + 3] = d03 - 2 * d12;
    }
    for (int j = 0; j < 4; j++) {
        int t0 = tmp[0 * 4 + j];
        int t1 = tmp[1 * 4 + j];
        int t2 = tmp[2 * 4 + j];
        int t3 = tmp[3 * 4 + j];
        int s03 = t0 + t3;
        int s12 = t1 + t2;
        int d03 = t0 - t3;
        int d12 = t1 - t2;
        out[0 * 4 + j] = (int16_t)(s03 + s12);
        out[1 * 4 + j] = (int16_t)(2 * d03 + d12);
        out[2 * 4 + j] = (int16_t)(s03 - s12);
        out[3 * 4 + j] = (int16_t)(d03 - 2 * d12);
    }
}

static void idct4x4_add(const int16_t d[16], const uint8_t *pred, int pred_stride, uint8_t *dst, int dst_stride) {
    int tmp[16];
    for (int i = 0; i < 4; i++) {
        int d0 = d[i * 4 + 0];
        int d1 = d[i * 4 + 1];
        int d2 = d[i * 4 + 2];
        int d3 = d[i * 4 + 3];
        int e0 = d0 + d2;
        int e1 = d0 - d2;
        int e2 = h264_asr(d1, 1) - d3;
        int e3 = d1 + h264_asr(d3, 1);
        tmp[i * 4 + 0] = e0 + e3;
        tmp[i * 4 + 1] = e1 + e2;
        tmp[i * 4 + 2] = e1 - e2;
        tmp[i * 4 + 3] = e0 - e3;
    }
    for (int j = 0; j < 4; j++) {
        int f0 = tmp[0 * 4 + j];
        int f1 = tmp[1 * 4 + j];
        int f2 = tmp[2 * 4 + j];
        int f3 = tmp[3 * 4 + j];
        int g0 = f0 + f2;
        int g1 = f0 - f2;
        int g2 = h264_asr(f1, 1) - f3;
        int g3 = f1 + h264_asr(f3, 1);
        int h0 = h264_asr(g0 + g3 + 32, 6);
        int h1 = h264_asr(g1 + g2 + 32, 6);
        int h2 = h264_asr(g1 - g2 + 32, 6);
        int h3 = h264_asr(g0 - g3 + 32, 6);
        dst[0 * dst_stride + j] = h264_clip_u8((int)pred[0 * pred_stride + j] + h0);
        dst[1 * dst_stride + j] = h264_clip_u8((int)pred[1 * pred_stride + j] + h1);
        dst[2 * dst_stride + j] = h264_clip_u8((int)pred[2 * pred_stride + j] + h2);
        dst[3 * dst_stride + j] = h264_clip_u8((int)pred[3 * pred_stride + j] + h3);
    }
}

static void hadamard4x4_transform(const int16_t in[16], int out[16]) {
    int tmp[16];
    for (int i = 0; i < 4; i++) {
        int a = in[i * 4 + 0], b = in[i * 4 + 1], c = in[i * 4 + 2], d = in[i * 4 + 3];
        int s0 = a + d, s1 = b + c, d0 = a - d, d1 = b - c;
        tmp[i * 4 + 0] = s0 + s1;
        tmp[i * 4 + 1] = d0 + d1;
        tmp[i * 4 + 2] = s0 - s1;
        tmp[i * 4 + 3] = d0 - d1;
    }
    for (int j = 0; j < 4; j++) {
        int a = tmp[0 * 4 + j], b = tmp[1 * 4 + j], c = tmp[2 * 4 + j], d = tmp[3 * 4 + j];
        int s0 = a + d, s1 = b + c, d0 = a - d, d1 = b - c;
        out[0 * 4 + j] = s0 + s1;
        out[1 * 4 + j] = d0 + d1;
        out[2 * 4 + j] = s0 - s1;
        out[3 * 4 + j] = d0 - d1;
    }
}

static void hadamard4x4_inv_dequant(const int16_t level_zz[16], int qp, int16_t out_dc[16]) {
    int16_t grid[16];
    for (int i = 0; i < 16; i++) {
        grid[ZIGZAG_4X4[i]] = level_zz[i];
    }
    int f[16];
    hadamard4x4_transform(grid, f);
    int qp_div = qp / 6;
    int qp_mod = qp % 6;
    int ls = 16 * DEQUANT_V[qp_mod][0];
    if (qp >= 36) {
        int sh = qp_div - 6;
        for (int i = 0; i < 16; i++) {
            out_dc[i] = (int16_t)((f[i] * ls) << sh);
        }
    } else {
        int sh = 6 - qp_div;
        int rnd = 1 << (sh - 1);
        for (int i = 0; i < 16; i++) {
            out_dc[i] = (int16_t)h264_asr(f[i] * ls + rnd, sh);
        }
    }
}

static void hadamard2x2_inv_dequant(const int16_t c[4], int qpc, int16_t out_dc[4]) {
    int f0 = c[0] + c[1] + c[2] + c[3];
    int f1 = c[0] - c[1] + c[2] - c[3];
    int f2 = c[0] + c[1] - c[2] - c[3];
    int f3 = c[0] - c[1] - c[2] + c[3];
    int qdiv = qpc / 6;
    int ls = 16 * DEQUANT_V[qpc % 6][0];
    out_dc[0] = (int16_t)h264_asr((f0 * ls) << qdiv, 5);
    out_dc[1] = (int16_t)h264_asr((f1 * ls) << qdiv, 5);
    out_dc[2] = (int16_t)h264_asr((f2 * ls) << qdiv, 5);
    out_dc[3] = (int16_t)h264_asr((f3 * ls) << qdiv, 5);
}

static int quant4x4_block(
    const int16_t dct[16],
    int qp,
    int is_intra,
    int start_zz,
    int16_t out_level_zz[16],
    int16_t out_dequant[16]) {
    int qp_div = qp / 6;
    int qp_mod = qp % 6;
    int qbits = 15 + qp_div;
    int f = is_intra ? ((1 << qbits) / 3) : ((1 << qbits) / 6);
    int nz = 0;

    memset(out_dequant, 0, sizeof(int16_t) * 16);
    for (int i = 0; i < start_zz; i++) {
        out_level_zz[i] = 0;
    }
    for (int i = start_zz; i < 16; i++) {
        int pos = ZIGZAG_4X4[i];
        int pc = POS_CLASS_4X4[pos];
        int v = (int)dct[pos];
        int av = v < 0 ? -v : v;
        int lvl = (int)(((int64_t)av * (int64_t)QUANT_MF[qp_mod][pc] + (int64_t)f) >> qbits);
        if (lvl > 2047) {
            lvl = 2047;
        }
        if (v < 0) {
            lvl = -lvl;
        }
        out_level_zz[i] = (int16_t)lvl;
        if (lvl != 0) {
            nz++;
            out_dequant[pos] = (int16_t)((lvl * DEQUANT_V[qp_mod][pc]) << qp_div);
        }
    }
    return nz;
}

static int quant4x4_dc_block(const int16_t dc_in[16], int qp, int16_t out_level_zz[16]) {
    int h[16];
    hadamard4x4_transform(dc_in, h);
    int qp_div = qp / 6;
    int qp_mod = qp % 6;
    int qbits = 16 + qp_div;
    int f = (1 << qbits) / 3;
    int mf = QUANT_MF[qp_mod][0];
    int nz = 0;
    for (int i = 0; i < 16; i++) {
        int v = h[ZIGZAG_4X4[i]];
        int av = v < 0 ? -v : v;
        int lvl = (int)(((int64_t)av * (int64_t)mf + (int64_t)f) >> qbits);
        if (lvl > 2047) {
            lvl = 2047;
        }
        if (v < 0) {
            lvl = -lvl;
        }
        out_level_zz[i] = (int16_t)lvl;
        if (lvl != 0) {
            nz++;
        }
    }
    return nz;
}

static int quant2x2_chroma_dc(const int16_t dc_in[4], int qpc, int is_intra, int16_t out_level[4]) {
    int h0 = dc_in[0] + dc_in[1] + dc_in[2] + dc_in[3];
    int h1 = dc_in[0] - dc_in[1] + dc_in[2] - dc_in[3];
    int h2 = dc_in[0] + dc_in[1] - dc_in[2] - dc_in[3];
    int h3 = dc_in[0] - dc_in[1] - dc_in[2] + dc_in[3];
    int h[4] = { h0, h1, h2, h3 };
    int qp_div = qpc / 6;
    int qp_mod = qpc % 6;
    int qbits = 16 + qp_div;
    int f = is_intra ? ((1 << qbits) / 3) : ((1 << qbits) / 6);
    int mf = QUANT_MF[qp_mod][0];
    int nz = 0;
    for (int i = 0; i < 4; i++) {
        int v = h[i];
        int av = v < 0 ? -v : v;
        int lvl = (int)(((int64_t)av * (int64_t)mf + (int64_t)f) >> qbits);
        if (lvl > 2047) {
            lvl = 2047;
        }
        if (v < 0) {
            lvl = -lvl;
        }
        out_level[i] = (int16_t)lvl;
        if (lvl != 0) {
            nz++;
        }
    }
    return nz;
}

static void dequant4x4_zz(const int16_t level_zz[16], int qp, int start_zz, int16_t out_d[16]) {
    int qp_div = qp / 6;
    int qp_mod = qp % 6;
    memset(out_d, 0, sizeof(int16_t) * 16);
    for (int i = start_zz; i < 16; i++) {
        int lvl = (int)level_zz[i];
        if (lvl != 0) {
            int pos = ZIGZAG_4X4[i];
            int pc = POS_CLASS_4X4[pos];
            out_d[pos] = (int16_t)((lvl * DEQUANT_V[qp_mod][pc]) << qp_div);
        }
    }
}


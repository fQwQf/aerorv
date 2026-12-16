#include "ocriscv_h264.h"

#if defined(__aarch64__)
#include "h264_neon.h"
#else
#include <emmintrin.h>
#endif
#include <limits.h>
#include <stdlib.h>
#include <string.h>

#ifndef OCRISCV_H264_NO_JNI
#include <jni.h>
#endif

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
        return OCRISCV_H264_ERR_BUF_SMALL;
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
                return OCRISCV_H264_ERR_BUF_SMALL;
            }
            dst[dst_pos++] = 0x03;
            zeros = 0;
        }
        if (dst_pos >= dst_cap) {
            return OCRISCV_H264_ERR_BUF_SMALL;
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

void ocriscv_pack_xrgb_to_rgba_sse2(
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
        return OCRISCV_H264_ERR_NOMEM;
    }
    f->y_stride = y_stride;
    f->c_stride = c_stride;
    f->coded_w = coded_w;
    f->coded_h = coded_h;
    f->y = f->y_buf + (size_t)H264_PAD_Y * (size_t)y_stride + H264_PAD_Y;
    f->cb = f->cb_buf + (size_t)H264_PAD_C * (size_t)c_stride + H264_PAD_C;
    f->cr = f->cr_buf + (size_t)H264_PAD_C * (size_t)c_stride + H264_PAD_C;
    return OCRISCV_H264_OK;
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

/* ============================================================================
 * Encoder Implementation
 * ============================================================================ */

struct ocriscv_h264_encoder {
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

ocriscv_h264_encoder_t *ocriscv_h264_encoder_create(int width, int height, int qp) {
    if (width < OCRISCV_H264_MIN_WIDTH || width > OCRISCV_H264_MAX_WIDTH ||
        height < OCRISCV_H264_MIN_HEIGHT || height > OCRISCV_H264_MAX_HEIGHT) {
        return NULL;
    }
    ocriscv_h264_encoder_t *enc = (ocriscv_h264_encoder_t *)calloc(1, sizeof(*enc));
    if (!enc) {
        return NULL;
    }
    enc->width = width;
    enc->height = height;
    enc->mb_w = (width + 15) >> 4;
    enc->mb_h = (height + 15) >> 4;
    enc->coded_w = enc->mb_w << 4;
    enc->coded_h = enc->mb_h << 4;
    enc->default_qp = h264_clip_i(qp, OCRISCV_H264_MIN_QP, OCRISCV_H264_MAX_QP);

    int total_mbs = enc->mb_w * enc->mb_h;
    enc->mbs = (h264_mb_info_t *)calloc((size_t)total_mbs, sizeof(h264_mb_info_t));
    enc->rbsp_cap = total_mbs * 512 + 4096;
    enc->rbsp_buf = (uint8_t *)malloc((size_t)enc->rbsp_cap);

    if (!enc->mbs || !enc->rbsp_buf ||
        h264_yuv_alloc(&enc->src_yuv, enc->coded_w, enc->coded_h) != OCRISCV_H264_OK ||
        h264_yuv_alloc(&enc->rec_yuv, enc->coded_w, enc->coded_h) != OCRISCV_H264_OK ||
        h264_yuv_alloc(&enc->ref_yuv, enc->coded_w, enc->coded_h) != OCRISCV_H264_OK) {
        ocriscv_h264_encoder_destroy(enc);
        return NULL;
    }
    return enc;
}

void ocriscv_h264_encoder_destroy(ocriscv_h264_encoder_t *enc) {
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

static int encode_sps_rbsp(const ocriscv_h264_encoder_t *enc, uint8_t *rbsp, int cap) {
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
    return w.overflow ? OCRISCV_H264_ERR_BUF_SMALL : bsw_len_bytes(&w);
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
    return w.overflow ? OCRISCV_H264_ERR_BUF_SMALL : bsw_len_bytes(&w);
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
    ocriscv_h264_encoder_t *enc,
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
    ocriscv_h264_encoder_t *enc,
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
static void encode_mb_ipcm(ocriscv_h264_encoder_t *enc, h264_bs_w_t *w, int mb_x, int mb_y, int is_p_slice) {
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
static int detect_global_scroll_dy(const ocriscv_h264_encoder_t *enc) {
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
    const ocriscv_h264_encoder_t *enc,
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

int ocriscv_h264_encoder_encode_xrgb(
    ocriscv_h264_encoder_t *enc,
    const uint32_t *src_xrgb,
    int width,
    int height,
    int force_idr,
    int qp_in,
    uint8_t *out_annexb,
    int out_cap) {
    if (!enc || !src_xrgb || !out_annexb || out_cap < 64) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    if (width != enc->width || height != enc->height) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }

    int qp = (qp_in >= OCRISCV_H264_MIN_QP && qp_in <= OCRISCV_H264_MAX_QP) ? qp_in : enc->default_qp;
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
        return OCRISCV_H264_ERR_BUF_SMALL;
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

struct ocriscv_h264_decoder {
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

ocriscv_h264_decoder_t *ocriscv_h264_decoder_create(void) {
    return (ocriscv_h264_decoder_t *)calloc(1, sizeof(ocriscv_h264_decoder_t));
}

void ocriscv_h264_decoder_destroy(ocriscv_h264_decoder_t *dec) {
    if (!dec) {
        return;
    }
    h264_yuv_free(&dec->cur_yuv);
    h264_yuv_free(&dec->ref_yuv);
    free(dec->mbs);
    free(dec->rbsp_buf);
    free(dec);
}

void ocriscv_h264_decoder_reset(ocriscv_h264_decoder_t *dec) {
    if (!dec) {
        return;
    }
    dec->has_frame = 0;
    dec->has_ref = 0;
    dec->last_in_ref = 0;
}

static int decoder_ensure_buffers(ocriscv_h264_decoder_t *dec, int mb_w, int mb_h) {
    if (dec->alloc_mb_w == mb_w && dec->alloc_mb_h == mb_h && dec->mbs != NULL) {
        return OCRISCV_H264_OK;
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
    if (coded_w <= 0 || coded_w > OCRISCV_H264_MAX_WIDTH ||
        coded_h <= 0 || coded_h > OCRISCV_H264_MAX_HEIGHT ||
        total_mbs <= 0 || total_mbs > OCRISCV_H264_MAX_MBS) {
        return OCRISCV_H264_ERR_UNSUPPORTED;
    }

    dec->mbs = (h264_mb_info_t *)calloc((size_t)total_mbs, sizeof(h264_mb_info_t));
    if (!dec->mbs ||
        h264_yuv_alloc(&dec->cur_yuv, coded_w, coded_h) != OCRISCV_H264_OK ||
        h264_yuv_alloc(&dec->ref_yuv, coded_w, coded_h) != OCRISCV_H264_OK) {
        h264_yuv_free(&dec->cur_yuv);
        h264_yuv_free(&dec->ref_yuv);
        free(dec->mbs);
        dec->mbs = NULL;
        return OCRISCV_H264_ERR_NOMEM;
    }
    dec->alloc_mb_w = mb_w;
    dec->alloc_mb_h = mb_h;
    return OCRISCV_H264_OK;
}

static int parse_sps(ocriscv_h264_decoder_t *dec, const uint8_t *rbsp, int rbsp_len) {
    h264_bs_r_t r;
    bsr_init(&r, rbsp, rbsp_len);

    h264_sps_t sps;
    memset(&sps, 0, sizeof(sps));

    sps.profile_idc = (int)bsr_read_bits(&r, 8);
    (void)bsr_read_bits(&r, 8); /* constraint flags */
    (void)bsr_read_bits(&r, 8); /* level_idc */
    uint32_t sps_id = bsr_read_ue(&r);
    if (r.error || sps_id > 31u) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }
    if (sps.profile_idc != 66 && sps.profile_idc != 77 && sps.profile_idc != 88) {
        /* Only Baseline / Main / Extended without high-profile chroma_format_idc syntax */
        return OCRISCV_H264_ERR_UNSUPPORTED;
    }

    uint32_t l2_fn = bsr_read_ue(&r);
    if (r.error || l2_fn > 12u) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }
    sps.log2_max_frame_num_minus4 = (int)l2_fn;

    uint32_t poc_type = bsr_read_ue(&r);
    if (r.error || poc_type > 2u) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }
    sps.pic_order_cnt_type = (int)poc_type;
    if (poc_type == 0u) {
        uint32_t l2_poc = bsr_read_ue(&r);
        if (r.error || l2_poc > 12u) {
            return OCRISCV_H264_ERR_BITSTREAM;
        }
        sps.log2_max_pic_order_cnt_lsb_minus4 = (int)l2_poc;
    } else if (poc_type == 1u) {
        (void)bsr_read_1(&r);
        (void)bsr_read_se(&r);
        (void)bsr_read_se(&r);
        uint32_t n_cycle = bsr_read_ue(&r);
        if (r.error || n_cycle > 255u) {
            return OCRISCV_H264_ERR_BITSTREAM;
        }
        for (uint32_t i = 0; i < n_cycle; i++) {
            (void)bsr_read_se(&r);
        }
    }

    uint32_t max_ref = bsr_read_ue(&r);
    if (r.error || max_ref > 16u) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }
    sps.max_num_ref_frames = (int)max_ref;
    (void)bsr_read_1(&r); /* gaps_in_frame_num_value_allowed_flag */

    uint32_t w_m1 = bsr_read_ue(&r);
    uint32_t h_m1 = bsr_read_ue(&r);
    if (r.error || w_m1 >= (uint32_t)(OCRISCV_H264_MAX_WIDTH / 16) ||
        h_m1 >= (uint32_t)(OCRISCV_H264_MAX_HEIGHT / 16)) {
        return OCRISCV_H264_ERR_UNSUPPORTED;
    }
    sps.mb_w = (int)w_m1 + 1;
    sps.mb_h = (int)h_m1 + 1;

    uint32_t frame_mbs_only = bsr_read_1(&r);
    if (r.error || frame_mbs_only != 1u) {
        return OCRISCV_H264_ERR_UNSUPPORTED;
    }
    (void)bsr_read_1(&r); /* direct_8x8_inference_flag */

    uint32_t crop_flag = bsr_read_1(&r);
    if (crop_flag) {
        uint32_t cl = bsr_read_ue(&r);
        uint32_t cr = bsr_read_ue(&r);
        uint32_t ct = bsr_read_ue(&r);
        uint32_t cb = bsr_read_ue(&r);
        if (r.error || cl > 1024u || cr > 1024u || ct > 1024u || cb > 1024u) {
            return OCRISCV_H264_ERR_BITSTREAM;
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
    if (r.error || sps.disp_w < OCRISCV_H264_MIN_WIDTH || sps.disp_w > OCRISCV_H264_MAX_WIDTH ||
        sps.disp_h < OCRISCV_H264_MIN_HEIGHT || sps.disp_h > OCRISCV_H264_MAX_HEIGHT ||
        sps.crop_left != 0 || sps.crop_top != 0) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }

    int alloc_rc = decoder_ensure_buffers(dec, sps.mb_w, sps.mb_h);
    if (alloc_rc != OCRISCV_H264_OK) {
        return alloc_rc;
    }
    sps.valid = 1;
    dec->sps = sps;
    return OCRISCV_H264_OK;
}

static int parse_pps(ocriscv_h264_decoder_t *dec, const uint8_t *rbsp, int rbsp_len) {
    h264_bs_r_t r;
    bsr_init(&r, rbsp, rbsp_len);

    h264_pps_t pps;
    memset(&pps, 0, sizeof(pps));

    uint32_t pps_id = bsr_read_ue(&r);
    uint32_t sps_id = bsr_read_ue(&r);
    uint32_t entropy = bsr_read_1(&r);
    if (r.error || pps_id > 255u || sps_id > 31u || entropy != 0u) {
        return OCRISCV_H264_ERR_UNSUPPORTED;
    }
    pps.bottom_field_pic_order_present = (int)bsr_read_1(&r);
    uint32_t num_sg_m1 = bsr_read_ue(&r);
    if (r.error || num_sg_m1 != 0u) {
        return OCRISCV_H264_ERR_UNSUPPORTED;
    }
    uint32_t ref_l0 = bsr_read_ue(&r);
    uint32_t ref_l1 = bsr_read_ue(&r);
    if (r.error || ref_l0 > 31u || ref_l1 > 31u) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }
    pps.num_ref_idx_l0_default_active_minus1 = (int)ref_l0;
    pps.weighted_pred_flag = (int)bsr_read_1(&r);
    uint32_t wbipred = bsr_read_bits(&r, 2);
    if (r.error || pps.weighted_pred_flag != 0 || wbipred != 0u) {
        return OCRISCV_H264_ERR_UNSUPPORTED;
    }
    int init_qp_m26 = bsr_read_se(&r);
    (void)bsr_read_se(&r); /* pic_init_qs_minus26 */
    int chroma_off = bsr_read_se(&r);
    if (r.error || init_qp_m26 < -26 || init_qp_m26 > 25 || chroma_off < -12 || chroma_off > 12) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }
    pps.pic_init_qp = 26 + init_qp_m26;
    pps.chroma_qp_offset = chroma_off;
    pps.deblocking_control_present = (int)bsr_read_1(&r);
    (void)bsr_read_1(&r); /* constrained_intra_pred_flag */
    pps.redundant_pic_cnt_present = (int)bsr_read_1(&r);
    if (r.error) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }
    pps.valid = 1;
    dec->pps = pps;
    return OCRISCV_H264_OK;
}

static int decode_chroma_residual_and_add(
    h264_bs_r_t *r,
    ocriscv_h264_decoder_t *dec,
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

static int decode_slice(ocriscv_h264_decoder_t *dec, uint8_t nal_ref_idc, uint8_t nal_type, const uint8_t *rbsp, int rbsp_len) {
    if (!dec->sps.valid || !dec->pps.valid || !dec->mbs) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }

    h264_bs_r_t r;
    bsr_init(&r, rbsp, rbsp_len);

    uint32_t first_mb = bsr_read_ue(&r);
    uint32_t slice_type_raw = bsr_read_ue(&r);
    uint32_t pps_id = bsr_read_ue(&r);
    if (r.error || first_mb != 0u || pps_id > 255u) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }

    int slice_type = (int)(slice_type_raw % 5u);
    if (slice_type != 0 && slice_type != 2) {
        return OCRISCV_H264_ERR_UNSUPPORTED; /* Only I (2) and P (0) slices */
    }
    int is_p_slice = (slice_type == 0);
    if (is_p_slice && !dec->has_ref) {
        return OCRISCV_H264_ERR_BITSTREAM;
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
                return OCRISCV_H264_ERR_BITSTREAM;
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
                    return OCRISCV_H264_ERR_BITSTREAM;
                }
            }
            if (!terminated || r.error) {
                return OCRISCV_H264_ERR_BITSTREAM;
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
                        return OCRISCV_H264_ERR_BITSTREAM;
                    }
                    if (op == 1u || op == 3u) (void)bsr_read_ue(&r);
                    if (op == 2u) (void)bsr_read_ue(&r);
                    if (op == 3u || op == 6u) (void)bsr_read_ue(&r);
                    if (op == 4u) (void)bsr_read_ue(&r);
                }
                if (!terminated || r.error) {
                    return OCRISCV_H264_ERR_BITSTREAM;
                }
            }
        }
    }

    int qp_delta = bsr_read_se(&r);
    int cur_qp = dec->pps.pic_init_qp + qp_delta;
    if (r.error || cur_qp < 0 || cur_qp > 51) {
        return OCRISCV_H264_ERR_BITSTREAM;
    }

    if (dec->pps.deblocking_control_present) {
        uint32_t deblock_idc = bsr_read_ue(&r);
        if (r.error || deblock_idc > 2u) {
            return OCRISCV_H264_ERR_BITSTREAM;
        }
        if (deblock_idc != 1u) {
            (void)bsr_read_se(&r); /* alpha */
            (void)bsr_read_se(&r); /* beta */
        }
    }
    if (r.error) {
        return OCRISCV_H264_ERR_BITSTREAM;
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
                return OCRISCV_H264_ERR_BITSTREAM;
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
            return OCRISCV_H264_ERR_BITSTREAM;
        }

        int is_intra_mb = !is_p_slice || (raw_mb_type >= 5u);
        if (is_intra_mb) {
            uint32_t itype = is_p_slice ? (raw_mb_type - 5u) : raw_mb_type;
            if (itype > 25u) {
                return OCRISCV_H264_ERR_BITSTREAM;
            }
            if (itype == 25u) {
                /* I_PCM */
                bsr_align_byte(&r);
                if (bsr_bits_left(&r) < (256 + 64 + 64) * 8) {
                    return OCRISCV_H264_ERR_BITSTREAM;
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
                        return OCRISCV_H264_ERR_BITSTREAM;
                    }
                    modes[zi] = m;
                    mi->i4_mode[by * 4 + bx] = (uint8_t)m;
                }
                uint32_t cmode = bsr_read_ue(&r);
                uint32_t cbp_code = bsr_read_ue(&r);
                if (r.error || cmode > 3u || cbp_code >= 48u) {
                    return OCRISCV_H264_ERR_BITSTREAM;
                }
                int cbp = CBP_INTRA_DECODE[cbp_code];
                int cbp_luma = cbp & 15;
                int cbp_chroma = cbp >> 4;
                if (cbp != 0) {
                    int dqp = bsr_read_se(&r);
                    if (r.error || dqp < -26 || dqp > 25) {
                        return OCRISCV_H264_ERR_BITSTREAM;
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
                            return OCRISCV_H264_ERR_BITSTREAM;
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
                    return OCRISCV_H264_ERR_BITSTREAM;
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
                return OCRISCV_H264_ERR_BITSTREAM;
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
                return OCRISCV_H264_ERR_BITSTREAM;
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
                        return OCRISCV_H264_ERR_BITSTREAM;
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
                return OCRISCV_H264_ERR_BITSTREAM;
            }
            mb_idx++;
            continue;
        }

        /* Inter MB in P-slice: support P_L0_16x16 (mb_type == 0) */
        if (raw_mb_type != 0u) {
            return OCRISCV_H264_ERR_UNSUPPORTED;
        }
        if (num_ref_l0_m1 > 0) {
            uint32_t ridx = (num_ref_l0_m1 == 1) ? (1u - bsr_read_1(&r)) : bsr_read_ue(&r);
            if (r.error || ridx != 0u) {
                return OCRISCV_H264_ERR_BITSTREAM;
            }
        }

        int mvpx_q = 0, mvpy_q = 0;
        derive_mvp_16x16(dec->mbs, mb_x, mb_y, mb_w, &mvpx_q, &mvpy_q);
        int mvdx = bsr_read_se(&r);
        int mvdy = bsr_read_se(&r);
        uint32_t cbp_code = bsr_read_ue(&r);
        if (r.error || cbp_code >= 48u) {
            return OCRISCV_H264_ERR_BITSTREAM;
        }
        int mvx_q = h264_clip_i(mvpx_q + mvdx, -8192, 8192);
        int mvy_q = h264_clip_i(mvpy_q + mvdy, -8192, 8192);

        int cbp = CBP_INTER_DECODE[cbp_code];
        int cbp_luma = cbp & 15;
        int cbp_chroma = cbp >> 4;
        if (cbp != 0) {
            int dqp = bsr_read_se(&r);
            if (r.error || dqp < -26 || dqp > 25) {
                return OCRISCV_H264_ERR_BITSTREAM;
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
                    return OCRISCV_H264_ERR_BITSTREAM;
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
            return OCRISCV_H264_ERR_BITSTREAM;
        }
        mb_idx++;
    }

    if (r.error) {
        return OCRISCV_H264_ERR_BITSTREAM;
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

int ocriscv_h264_decoder_decode_nal_stream(
    ocriscv_h264_decoder_t *dec,
    const uint8_t *annexb,
    int annexb_len,
    int *out_width,
    int *out_height) {
    if (!dec || !annexb || annexb_len < 4 || annexb_len > 16 * 1024 * 1024) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }

    if (dec->rbsp_cap < annexb_len) {
        int new_cap = annexb_len + 1024;
        uint8_t *nb = (uint8_t *)realloc(dec->rbsp_buf, (size_t)new_cap);
        if (!nb) {
            return OCRISCV_H264_ERR_NOMEM;
        }
        dec->rbsp_buf = nb;
        dec->rbsp_cap = new_cap;
    }

    int sc_len = 0;
    int pos = find_start_code(annexb, annexb_len, 0, &sc_len);
    if (pos < 0) {
        return OCRISCV_H264_ERR_BITSTREAM;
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
                return OCRISCV_H264_ERR_BITSTREAM; /* forbidden_zero_bit must be 0 */
            }
            uint8_t nal_ref_idc = (uint8_t)((hdr >> 5) & 3u);
            uint8_t nal_type = (uint8_t)(hdr & 0x1Fu);
            int rbsp_len = ebsp_to_rbsp(annexb + nal_start + 1, nal_end - nal_start - 1, dec->rbsp_buf);

            int rc = OCRISCV_H264_OK;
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

static const h264_yuv_frame_t *decoder_active_frame(const ocriscv_h264_decoder_t *dec) {
    if (!dec || !dec->has_frame || !dec->sps.valid) {
        return NULL;
    }
    return dec->last_in_ref ? &dec->ref_yuv : &dec->cur_yuv;
}

int ocriscv_h264_decoder_to_rgba(const ocriscv_h264_decoder_t *dec, uint8_t *dst_rgba, int dst_cap_bytes) {
    const h264_yuv_frame_t *f = decoder_active_frame(dec);
    if (!f || !dst_rgba) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    int w = dec->sps.disp_w;
    int h = dec->sps.disp_h;
    int64_t need = (int64_t)w * (int64_t)h * 4;
    if (need <= 0 || need > (int64_t)dst_cap_bytes) {
        return OCRISCV_H264_ERR_BUF_SMALL;
    }
    yuv420_to_rgb32_sse2(f->y, f->y_stride, f->cb, f->cr, f->c_stride, w, h, dst_rgba, 1);
    return OCRISCV_H264_OK;
}

int ocriscv_h264_decoder_to_xrgb(const ocriscv_h264_decoder_t *dec, uint32_t *dst_xrgb, int dst_cap_pixels) {
    const h264_yuv_frame_t *f = decoder_active_frame(dec);
    if (!f || !dst_xrgb) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    int w = dec->sps.disp_w;
    int h = dec->sps.disp_h;
    int64_t need = (int64_t)w * (int64_t)h;
    if (need <= 0 || need > (int64_t)dst_cap_pixels) {
        return OCRISCV_H264_ERR_BUF_SMALL;
    }
    yuv420_to_rgb32_sse2(f->y, f->y_stride, f->cb, f->cr, f->c_stride, w, h, (uint8_t *)dst_xrgb, 0);
    return OCRISCV_H264_OK;
}

int ocriscv_h264_decoder_get_yuv(
    const ocriscv_h264_decoder_t *dec,
    const uint8_t **out_y,
    int *out_y_stride,
    const uint8_t **out_cb,
    const uint8_t **out_cr,
    int *out_c_stride,
    int *out_width,
    int *out_height) {
    const h264_yuv_frame_t *f = decoder_active_frame(dec);
    if (!f) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    if (out_y) *out_y = f->y;
    if (out_y_stride) *out_y_stride = f->y_stride;
    if (out_cb) *out_cb = f->cb;
    if (out_cr) *out_cr = f->cr;
    if (out_c_stride) *out_c_stride = f->c_stride;
    if (out_width) *out_width = dec->sps.disp_w;
    if (out_height) *out_height = dec->sps.disp_h;
    return OCRISCV_H264_OK;
}

/* ============================================================================
 * JNI Entrypoints (com.ocriscv.display.NativeVideoBridge)
 * ============================================================================ */

#ifndef OCRISCV_H264_NO_JNI

JNIEXPORT jboolean JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativeIsH264Supported(JNIEnv *env, jclass cls) {
    (void)env;
    (void)cls;
    return JNI_TRUE;
}

JNIEXPORT jboolean JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativePackXrgbToRgbaDirect(
    JNIEnv *env,
    jclass cls,
    jintArray srcXrgb,
    jint srcOffset,
    jint width,
    jint height,
    jint srcStride,
    jobject dstRgbaDirect) {
    (void)cls;
    if (!srcXrgb || !dstRgbaDirect || width <= 0 || height <= 0 || srcOffset < 0 || srcStride < width) {
        return JNI_FALSE;
    }
    uint8_t *dst = (uint8_t *)(*env)->GetDirectBufferAddress(env, dstRgbaDirect);
    jlong dst_cap = (*env)->GetDirectBufferCapacity(env, dstRgbaDirect);
    if (!dst || dst_cap < (jlong)width * (jlong)height * 4) {
        return JNI_FALSE;
    }
    jsize src_len = (*env)->GetArrayLength(env, srcXrgb);
    jlong needed_src = (jlong)srcOffset + (jlong)(height - 1) * (jlong)srcStride + (jlong)width;
    if (needed_src > (jlong)src_len) {
        return JNI_FALSE;
    }
    jint *src = (jint *)(*env)->GetPrimitiveArrayCritical(env, srcXrgb, NULL);
    if (!src) {
        return JNI_FALSE;
    }
    ocriscv_pack_xrgb_to_rgba_sse2((const uint32_t *)(src + srcOffset), (int)width, (int)height, (int)srcStride, dst);
    (*env)->ReleasePrimitiveArrayCritical(env, srcXrgb, src, JNI_ABORT);
    return JNI_TRUE;
}

JNIEXPORT jlong JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativeCreateH264Encoder(
    JNIEnv *env,
    jclass cls,
    jint width,
    jint height,
    jint qp) {
    (void)env;
    (void)cls;
    ocriscv_h264_encoder_t *enc = ocriscv_h264_encoder_create((int)width, (int)height, (int)qp);
    return (jlong)(uintptr_t)enc;
}

JNIEXPORT void JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativeDestroyH264Encoder(JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    ocriscv_h264_encoder_destroy((ocriscv_h264_encoder_t *)(uintptr_t)handle);
}

JNIEXPORT jint JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativeEncodeH264Frame(
    JNIEnv *env,
    jclass cls,
    jlong handle,
    jintArray xrgbPixels,
    jint width,
    jint height,
    jboolean forceIdr,
    jint qp,
    jbyteArray outAnnexB) {
    (void)cls;
    ocriscv_h264_encoder_t *enc = (ocriscv_h264_encoder_t *)(uintptr_t)handle;
    if (!enc || !xrgbPixels || !outAnnexB || width <= 0 || height <= 0) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    jsize px_len = (*env)->GetArrayLength(env, xrgbPixels);
    jsize out_cap = (*env)->GetArrayLength(env, outAnnexB);
    if ((jlong)px_len < (jlong)width * (jlong)height || out_cap <= 0) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    jint *px = (*env)->GetIntArrayElements(env, xrgbPixels, NULL);
    if (!px) {
        return OCRISCV_H264_ERR_NOMEM;
    }
    jbyte *out = (*env)->GetByteArrayElements(env, outAnnexB, NULL);
    if (!out) {
        (*env)->ReleaseIntArrayElements(env, xrgbPixels, px, JNI_ABORT);
        return OCRISCV_H264_ERR_NOMEM;
    }
    int rc = ocriscv_h264_encoder_encode_xrgb(
        enc, (const uint32_t *)px, (int)width, (int)height,
        forceIdr ? 1 : 0, (int)qp, (uint8_t *)out, (int)out_cap);
    (*env)->ReleaseIntArrayElements(env, xrgbPixels, px, JNI_ABORT);
    (*env)->ReleaseByteArrayElements(env, outAnnexB, out, rc > 0 ? 0 : JNI_ABORT);
    return (jint)rc;
}

JNIEXPORT jlong JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativeCreateH264Decoder(JNIEnv *env, jclass cls) {
    (void)env;
    (void)cls;
    ocriscv_h264_decoder_t *dec = ocriscv_h264_decoder_create();
    return (jlong)(uintptr_t)dec;
}

JNIEXPORT void JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativeDestroyH264Decoder(JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    ocriscv_h264_decoder_destroy((ocriscv_h264_decoder_t *)(uintptr_t)handle);
}

JNIEXPORT jint JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativeDecodeH264ToRgbaDirect(
    JNIEnv *env,
    jclass cls,
    jlong handle,
    jbyteArray annexB,
    jint offset,
    jint length,
    jobject dstRgbaDirect,
    jintArray outDims2) {
    (void)cls;
    ocriscv_h264_decoder_t *dec = (ocriscv_h264_decoder_t *)(uintptr_t)handle;
    if (!dec || !annexB || !dstRgbaDirect || offset < 0 || length <= 0) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    jsize arr_len = (*env)->GetArrayLength(env, annexB);
    if ((jlong)offset + (jlong)length > (jlong)arr_len) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    uint8_t *dst = (uint8_t *)(*env)->GetDirectBufferAddress(env, dstRgbaDirect);
    jlong dst_cap = (*env)->GetDirectBufferCapacity(env, dstRgbaDirect);
    if (!dst || dst_cap <= 0 || dst_cap > (jlong)INT_MAX) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    jbyte *src = (*env)->GetByteArrayElements(env, annexB, NULL);
    if (!src) {
        return OCRISCV_H264_ERR_NOMEM;
    }
    int w = 0, h = 0;
    int rc = ocriscv_h264_decoder_decode_nal_stream(dec, (const uint8_t *)(src + offset), (int)length, &w, &h);
    (*env)->ReleaseByteArrayElements(env, annexB, src, JNI_ABORT);
    if (rc == 1) {
        int conv_rc = ocriscv_h264_decoder_to_rgba(dec, dst, (int)dst_cap);
        if (conv_rc != OCRISCV_H264_OK) {
            return (jint)conv_rc;
        }
        if (outDims2 && (*env)->GetArrayLength(env, outDims2) >= 2) {
            jint dims[2] = { (jint)w, (jint)h };
            (*env)->SetIntArrayRegion(env, outDims2, 0, 2, dims);
        }
    }
    return (jint)rc;
}

JNIEXPORT jint JNICALL
Java_com_ocriscv_display_NativeVideoBridge_nativeDecodeH264ToXrgb(
    JNIEnv *env,
    jclass cls,
    jlong handle,
    jbyteArray annexB,
    jint offset,
    jint length,
    jintArray dstXrgb,
    jintArray outDims2) {
    (void)cls;
    ocriscv_h264_decoder_t *dec = (ocriscv_h264_decoder_t *)(uintptr_t)handle;
    if (!dec || !annexB || !dstXrgb || offset < 0 || length <= 0) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    jsize arr_len = (*env)->GetArrayLength(env, annexB);
    if ((jlong)offset + (jlong)length > (jlong)arr_len) {
        return OCRISCV_H264_ERR_INVALID_ARG;
    }
    jsize dst_cap = (*env)->GetArrayLength(env, dstXrgb);
    jbyte *src = (*env)->GetByteArrayElements(env, annexB, NULL);
    if (!src) {
        return OCRISCV_H264_ERR_NOMEM;
    }
    int w = 0, h = 0;
    int rc = ocriscv_h264_decoder_decode_nal_stream(dec, (const uint8_t *)(src + offset), (int)length, &w, &h);
    (*env)->ReleaseByteArrayElements(env, annexB, src, JNI_ABORT);
    if (rc == 1) {
        jint *dst = (*env)->GetIntArrayElements(env, dstXrgb, NULL);
        if (!dst) {
            return OCRISCV_H264_ERR_NOMEM;
        }
        int conv_rc = ocriscv_h264_decoder_to_xrgb(dec, (uint32_t *)dst, (int)dst_cap);
        (*env)->ReleaseIntArrayElements(env, dstXrgb, dst, conv_rc == OCRISCV_H264_OK ? 0 : JNI_ABORT);
        if (conv_rc != OCRISCV_H264_OK) {
            return (jint)conv_rc;
        }
        if (outDims2 && (*env)->GetArrayLength(env, outDims2) >= 2) {
            jint dims[2] = { (jint)w, (jint)h };
            (*env)->SetIntArrayRegion(env, outDims2, 0, 2, dims);
        }
    }
    return (jint)rc;
}

#endif /* OCRISCV_H264_NO_JNI */

#include "ocriscv_opus.h"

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

#ifndef OCRISCV_OPUS_NO_JNI
#include <jni.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ============================================================================
 * RFC 6716 Opus CELT Fullband 48 kHz Constants & Normative Tables
 * ============================================================================ */

#define CELT_FS                  48000
#define CELT_SHORT_MDCT_SIZE     120
#define CELT_OVERLAP             120
#define CELT_MAX_FRAME_SIZE      960
#define CELT_MAX_LM              3
#define CELT_NB_EBANDS           21
#define CELT_BITRES              3
#define CELT_ALLOC_STEPS         6
#define CELT_BITALLOC_SIZE       11
#define CELT_MAX_PSEUDO          40
#define CELT_LOG_MAX_PSEUDO      6
#define CELT_MAX_FINE_BITS       8
#define CELT_FINE_OFFSET         21
#define CELT_QTHETA_OFFSET       4
#define CELT_QTHETA_OFFSET_2P    16
#define CELT_COMBFILTER_MINPERIOD 15
#define CELT_COMBFILTER_MAXPERIOD 1024
#define CELT_DECODE_MEM_SIZE     (CELT_COMBFILTER_MAXPERIOD + CELT_OVERLAP)
#define CELT_PREEMPH_COEF        0.85f
#define CELT_SIG_SCALE           32768.0f

#define CELT_SPREAD_NONE         0
#define CELT_SPREAD_LIGHT        1
#define CELT_SPREAD_NORMAL       2
#define CELT_SPREAD_AGGRESSIVE   3

#define EC_WINDOW_SIZE           32
#define EC_SYM_BITS              8
#define EC_CODE_BITS             32
#define EC_SYM_MAX               0xFFU
#define EC_CODE_TOP              0x80000000U
#define EC_CODE_BOT              (EC_CODE_TOP >> EC_SYM_BITS)
#define EC_CODE_SHIFT            (EC_CODE_BITS - EC_SYM_BITS - 1)
#define EC_CODE_EXTRA            ((EC_CODE_BITS - 2) % EC_SYM_BITS + 1)
#define EC_UINT_BITS             8

#define LAPLACE_LOG_MINP         0
#define LAPLACE_MINP             (1U << LAPLACE_LOG_MINP)
#define LAPLACE_NMIN             16

static inline int celt_min(int a, int b) { return a < b ? a : b; }
static inline int celt_max(int a, int b) { return a > b ? a : b; }
static inline int celt_clamp(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static inline int32_t celt_asr32(int32_t v, int s) {
    if (v >= 0) return v >> s;
    return -(int32_t)((((uint32_t)(-(v + 1))) >> s) + 1U);
}
static inline int32_t celt_frac_mul16(int32_t a, int32_t b) {
    int64_t p = (int64_t)a * (int64_t)b + 16384;
    if (p >= 0) return (int32_t)(p >> 15);
    return -(int32_t)(((-p - 1) >> 15) + 1);
}
static inline int16_t celt_float_to_s16(float x) {
    if (!(x == x)) return 0; /* NaN guard */
    if (x >= 32767.0f) return 32767;
    if (x <= -32768.0f) return -32768;
    return (int16_t)lrintf(x);
}

/* RFC 6716 Table 53: 21 Bark critical frequency band boundaries (2.5 ms bin units). */
static const uint8_t CELT_EBAND5MS[CELT_NB_EBANDS + 1] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 20, 24, 28, 34, 40, 48, 60, 78, 100
};

/* Q3 log2_frac of band width at LM=0 (2.5 ms). */
static const int16_t CELT_LOGN[CELT_NB_EBANDS] = {
    0, 0, 0, 0, 0, 0, 0, 0, 8, 8, 8, 8, 16, 16, 16, 21, 21, 24, 29, 34, 36
};

/* RFC 6716 Section 4.3.2.1: Band mean log2 energies (in Q4: value / 16.0). */
static const int8_t CELT_EMEANS[CELT_NB_EBANDS] = {
    103, 100, 92, 85, 81, 77, 72, 70, 78, 75, 73, 71, 78, 74, 69,
    72, 70, 74, 76, 71, 60
};

/* RFC 6716 Section 4.3.2.1: Inter-frame time/frequency prediction coefficients. */
static const float CELT_PRED_COEF[4] = {
    29440.0f / 32768.0f,
    26112.0f / 32768.0f,
    21248.0f / 32768.0f,
    16384.0f / 32768.0f
};
static const float CELT_BETA_COEF[4] = {
    30147.0f / 32768.0f,
    22282.0f / 32768.0f,
    12124.0f / 32768.0f,
    6554.0f  / 32768.0f
};
static const float CELT_BETA_INTRA = 4915.0f / 32768.0f;

/* RFC 6716 Section 4.3.2.1: Laplace probability model [LM][intra][2*band + {p0, decay}]. */
static const uint8_t CELT_E_PROB_MODEL[4][2][42] = {
    { /* LM = 0 (2.5 ms) */
        { /* inter */
             72,127,  65,129,  66,128,  65,128,  64,128,  62,128,  64,128,
             64,128,  92, 78,  92, 79,  92, 78,  90, 79, 116, 41, 115, 40,
            114, 40, 132, 26, 132, 26, 145, 17, 161, 12, 176, 10, 177, 11
        },
        { /* intra */
             24,179,  48,138,  54,135,  54,132,  53,134,  56,133,  55,132,
             55,132,  61,114,  70, 96,  74, 88,  75, 88,  87, 74,  89, 66,
             91, 67, 100, 59, 108, 50, 120, 40, 122, 37,  97, 43,  78, 50
        }
    },
    { /* LM = 1 (5 ms) */
        { /* inter */
             83, 78,  84, 81,  88, 75,  86, 74,  87, 71,  90, 73,  93, 74,
             93, 74, 109, 40, 114, 36, 117, 34, 117, 34, 143, 17, 145, 18,
            146, 19, 162, 12, 165, 10, 178,  7, 189,  6, 190,  8, 177,  9
        },
        { /* intra */
             23,178,  54,115,  63,102,  66, 98,  69, 99,  74, 89,  71, 91,
             73, 91,  78, 89,  86, 80,  92, 66,  93, 64, 102, 59, 103, 60,
            104, 60, 117, 52, 123, 44, 138, 35, 133, 31,  97, 38,  77, 45
        }
    },
    { /* LM = 2 (10 ms) */
        { /* inter */
             61, 90,  93, 60, 105, 42, 107, 41, 110, 45, 116, 38, 113, 38,
            112, 38, 124, 26, 132, 27, 136, 19, 140, 20, 155, 14, 159, 16,
            158, 18, 170, 13, 177, 10, 187,  8, 192,  6, 175,  9, 159, 10
        },
        { /* intra */
             21,178,  59,110,  71, 86,  75, 85,  84, 83,  91, 66,  88, 73,
             87, 72,  92, 75,  98, 72, 105, 58, 107, 54, 115, 52, 114, 55,
            112, 56, 129, 51, 132, 40, 150, 33, 140, 29,  98, 35,  77, 42
        }
    },
    { /* LM = 3 (20 ms) */
        { /* inter */
             42,121,  96, 66, 108, 43, 111, 40, 117, 44, 123, 32, 120, 36,
            119, 33, 127, 33, 134, 34, 139, 21, 147, 23, 152, 20, 158, 25,
            154, 26, 166, 21, 173, 16, 184, 13, 184, 10, 150, 13, 139, 15
        },
        { /* intra */
             22,178,  63,114,  74, 82,  84, 83,  92, 82, 103, 62,  96, 72,
             96, 67, 101, 73, 107, 72, 113, 55, 118, 52, 125, 52, 118, 52,
            117, 55, 135, 49, 137, 39, 157, 32, 145, 29,  97, 33,  77, 40
        }
    }
};

/* RFC 6716 Section 4.3.3: Static bit-allocation templates [11][21] (1/32 bit per bin). */
static const uint8_t CELT_BAND_ALLOCATION[CELT_BITALLOC_SIZE][CELT_NB_EBANDS] = {
    {   0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0 },
    {  90, 80, 75, 69, 63, 56, 49, 40, 34, 29, 20, 18, 10,  0,  0,  0,  0,  0,  0,  0,  0 },
    { 110,100, 90, 84, 78, 71, 65, 58, 51, 45, 39, 32, 26, 20, 12,  0,  0,  0,  0,  0,  0 },
    { 118,110,103, 93, 86, 80, 75, 70, 65, 59, 53, 47, 40, 31, 23, 15,  4,  0,  0,  0,  0 },
    { 126,119,112,104, 95, 89, 83, 78, 72, 66, 60, 54, 47, 39, 32, 25, 17, 12,  1,  0,  0 },
    { 134,127,120,114,103, 97, 91, 85, 78, 72, 66, 60, 54, 47, 41, 35, 29, 23, 16, 10,  1 },
    { 144,137,130,124,113,107,101, 95, 88, 82, 76, 70, 64, 57, 51, 45, 39, 33, 26, 15,  1 },
    { 152,145,138,132,123,117,111,105, 98, 92, 86, 80, 74, 67, 61, 55, 49, 43, 36, 20,  1 },
    { 162,155,148,142,133,127,121,115,108,102, 96, 90, 84, 77, 71, 65, 59, 53, 46, 30,  1 },
    { 172,165,158,152,143,137,131,125,118,112,106,100, 94, 87, 81, 75, 69, 63, 56, 45, 20 },
    { 200,200,200,200,200,200,200,200,198,193,188,183,178,173,168,163,158,153,148,129,104 }
};

/* RFC 6716 Table 55: Time-Frequency resolution selection table. */
static const int8_t CELT_TF_SELECT_TABLE[4][8] = {
    { 0, -1, 0, -1,  0, -1, 0, -1 },
    { 0, -1, 0, -2,  1,  0, 1, -1 },
    { 0, -2, 0, -3,  2,  0, 1, -1 },
    { 0, -2, 0, -3,  3,  0, 1, -1 }
};

/* RFC 6716 Section 4.3 iCDF tables. */
static const uint8_t CELT_TAPSET_ICDF[3]       = { 2, 1, 0 };
static const uint8_t CELT_SPREAD_ICDF[4]       = { 25, 23, 2, 0 };
static const uint8_t CELT_TRIM_ICDF[11]        = { 126, 124, 119, 109, 87, 41, 19, 9, 4, 2, 0 };
static const uint8_t CELT_SMALL_ENERGY_ICDF[3] = { 2, 1, 0 };

/* log2_frac(n + 1, 3) for n = 0..23 (used for intensity stereo bit reservation). */
static const uint8_t CELT_LOG2_FRAC_TABLE[24] = {
    0, 8, 13, 16, 19, 21, 23, 24, 26, 27, 28, 29, 30, 31, 32, 32, 33, 34, 34, 35, 36, 36, 37, 37
};

/* floor(16384 * 2^(k/8)) for k = 0..7 (used in compute_qn). */
static const int16_t CELT_EXP2_TABLE8[8] = {
    16384, 17866, 19483, 21247, 23170, 25267, 27554, 30048
};

/* RFC 6716 Section 4.3.6: Comb postfilter tapsets. */
static const float CELT_COMB_GAINS[3][3] = {
    { 0.3066406250f, 0.2170410156f, 0.1296386719f },
    { 0.4638671875f, 0.2680664062f, 0.0000000000f },
    { 0.7998046875f, 0.1000976562f, 0.0000000000f }
};

/* ============================================================================
 * RFC 6716 Range Coder (Section 4.1) & Laplace Coder
 * ============================================================================ */

typedef struct {
    uint8_t *buf;
    uint32_t storage;
    uint32_t end_offs;
    uint32_t end_window;
    int nend_bits;
    int nbits_total;
    uint32_t offs;
    uint32_t rng;
    uint32_t val;
    uint32_t ext;
    int rem;
    int error;
} celt_ec_t;

static inline int ec_ilog(uint32_t v) {
    int r = 0;
    if (v >= 0x10000U) { v >>= 16; r += 16; }
    if (v >= 0x100U)   { v >>= 8;  r += 8;  }
    if (v >= 0x10U)    { v >>= 4;  r += 4;  }
    if (v >= 0x4U)     { v >>= 2;  r += 2;  }
    if (v >= 0x2U)     { v >>= 1;  r += 1;  }
    return r + (int)v;
}

static uint32_t celt_isqrt32(uint32_t val) {
    uint32_t g = 0;
    int bshift = (ec_ilog(val) - 1) >> 1;
    uint32_t b = 1U << bshift;
    do {
        uint32_t t = (((g << 1) + b) << bshift);
        if (t <= val) {
            g += b;
            val -= t;
        }
        b >>= 1;
        bshift--;
    } while (bshift >= 0);
    return g;
}

static int ec_tell(const celt_ec_t *ec) {
    return ec->nbits_total - ec_ilog(ec->rng);
}

static uint32_t ec_tell_frac(const celt_ec_t *ec) {
    uint32_t nbits = (uint32_t)ec->nbits_total << CELT_BITRES;
    int l = ec_ilog(ec->rng);
    uint32_t r = ec->rng >> (l - 16);
    for (int i = 0; i < 3; i++) {
        r = (r * r) >> 15;
        int b = (int)(r >> 16);
        l = (l << 1) | b;
        r >>= b;
    }
    return nbits - (uint32_t)l;
}

static int log2_frac(uint32_t val, int frac) {
    int l = ec_ilog(val);
    if (val & (val - 1U)) {
        if (l > 16) {
            val = ((val - 1U) >> (l - 16)) + 1U;
        } else {
            val <<= (16 - l);
        }
        l = (l - 1) << frac;
        do {
            val = (val * val) >> 15;
            int b = (int)(val >> 16);
            l += b << (frac - 1);
            val = (val + (uint32_t)b) >> b;
        } while (--frac > 0);
        return l + (val > 32768U ? 1 : 0);
    }
    return (l - 1) << frac;
}

/* --- Encoder --- */

static void ec_enc_init(celt_ec_t *enc, uint8_t *buf, uint32_t size) {
    memset(enc, 0, sizeof(*enc));
    enc->buf = buf;
    enc->storage = size;
    enc->nbits_total = EC_CODE_BITS + 1;
    enc->rng = EC_CODE_TOP;
    enc->rem = -1;
}

static int ec_write_byte(celt_ec_t *enc, uint32_t val) {
    if (enc->offs + enc->end_offs >= enc->storage) return -1;
    enc->buf[enc->offs++] = (uint8_t)val;
    return 0;
}

static int ec_write_byte_at_end(celt_ec_t *enc, uint32_t val) {
    if (enc->offs + enc->end_offs >= enc->storage) return -1;
    enc->buf[enc->storage - ++enc->end_offs] = (uint8_t)val;
    return 0;
}

static void ec_enc_carry_out(celt_ec_t *enc, int c) {
    if (c != (int)EC_SYM_MAX) {
        int carry = c >> EC_SYM_BITS;
        if (enc->rem >= 0) {
            enc->error |= ec_write_byte(enc, (uint32_t)(enc->rem + carry));
        }
        if (enc->ext > 0) {
            uint32_t sym = (EC_SYM_MAX + (uint32_t)carry) & EC_SYM_MAX;
            do {
                enc->error |= ec_write_byte(enc, sym);
            } while (--enc->ext > 0);
        }
        enc->rem = c & (int)EC_SYM_MAX;
    } else {
        enc->ext++;
    }
}

static void ec_enc_normalize(celt_ec_t *enc) {
    while (enc->rng <= EC_CODE_BOT) {
        ec_enc_carry_out(enc, (int)(enc->val >> EC_CODE_SHIFT));
        enc->val = (enc->val << EC_SYM_BITS) & (EC_CODE_TOP - 1U);
        enc->rng <<= EC_SYM_BITS;
        enc->nbits_total += EC_SYM_BITS;
    }
}

static void ec_encode(celt_ec_t *enc, uint32_t fl, uint32_t fh, uint32_t ft) {
    uint32_t r = enc->rng / ft;
    if (fl > 0) {
        enc->val += enc->rng - r * (ft - fl);
        enc->rng = r * (fh - fl);
    } else {
        enc->rng -= r * (ft - fh);
    }
    ec_enc_normalize(enc);
}

static void ec_encode_bin(celt_ec_t *enc, uint32_t fl, uint32_t fh, unsigned bits) {
    uint32_t r = enc->rng >> bits;
    if (fl > 0) {
        enc->val += enc->rng - r * ((1U << bits) - fl);
        enc->rng = r * (fh - fl);
    } else {
        enc->rng -= r * ((1U << bits) - fh);
    }
    ec_enc_normalize(enc);
}

static void ec_enc_bit_logp(celt_ec_t *enc, int val, unsigned logp) {
    uint32_t r = enc->rng;
    uint32_t l = enc->val;
    uint32_t s = r >> logp;
    r -= s;
    if (val) {
        l += r;
        r = s;
    }
    enc->val = l;
    enc->rng = r;
    ec_enc_normalize(enc);
}

static void ec_enc_icdf(celt_ec_t *enc, int s, const uint8_t *icdf, unsigned ftb) {
    uint32_t r = enc->rng >> ftb;
    if (s > 0) {
        enc->val += enc->rng - r * icdf[s - 1];
        enc->rng = r * (uint32_t)(icdf[s - 1] - icdf[s]);
    } else {
        enc->rng -= r * icdf[0];
    }
    ec_enc_normalize(enc);
}

static void ec_enc_bits(celt_ec_t *enc, uint32_t fl, unsigned bits) {
    if (bits == 0) return;
    if (enc->nend_bits + (int)bits > EC_WINDOW_SIZE) {
        do {
            enc->error |= ec_write_byte_at_end(enc, enc->end_window & EC_SYM_MAX);
            enc->end_window >>= EC_SYM_BITS;
            enc->nend_bits -= EC_SYM_BITS;
        } while (enc->nend_bits >= EC_SYM_BITS);
    }
    enc->end_window |= (fl & ((1U << bits) - 1U)) << enc->nend_bits;
    enc->nend_bits += (int)bits;
    enc->nbits_total += (int)bits;
}

static void ec_enc_uint(celt_ec_t *enc, uint32_t fl, uint32_t ft) {
    if (ft <= 1U) return;
    ft--;
    int ftb = ec_ilog(ft);
    if (ftb > EC_UINT_BITS) {
        ftb -= EC_UINT_BITS;
        uint32_t ft1 = (ft >> ftb) + 1U;
        uint32_t fl1 = fl >> ftb;
        ec_encode(enc, fl1, fl1 + 1U, ft1);
        ec_enc_bits(enc, fl & ((1U << ftb) - 1U), (unsigned)ftb);
    } else {
        ec_encode(enc, fl, fl + 1U, ft + 1U);
    }
}

static void ec_enc_done(celt_ec_t *enc) {
    int l = EC_CODE_BITS - ec_ilog(enc->rng);
    uint32_t msk = (EC_CODE_TOP - 1U) >> l;
    uint32_t end = (enc->val + msk) & ~msk;
    if ((end | msk) >= enc->val + enc->rng) {
        l++;
        msk >>= 1;
        end = (enc->val + msk) & ~msk;
    }
    while (l > 0) {
        ec_enc_carry_out(enc, (int)(end >> EC_CODE_SHIFT));
        end = (end << EC_SYM_BITS) & (EC_CODE_TOP - 1U);
        l -= EC_SYM_BITS;
    }
    if (enc->rem >= 0 || enc->ext > 0) {
        ec_enc_carry_out(enc, 0);
    }
    while (enc->nend_bits >= EC_SYM_BITS) {
        enc->error |= ec_write_byte_at_end(enc, enc->end_window & EC_SYM_MAX);
        enc->end_window >>= EC_SYM_BITS;
        enc->nend_bits -= EC_SYM_BITS;
    }
    if (!enc->error) {
        if (enc->storage > enc->offs + enc->end_offs) {
            memset(enc->buf + enc->offs, 0, enc->storage - enc->offs - enc->end_offs);
        }
        if (enc->nend_bits > 0 && enc->storage > enc->end_offs) {
            enc->buf[enc->storage - enc->end_offs - 1U] |= (uint8_t)enc->end_window;
        }
    }
}

/* --- Decoder --- */

static uint32_t ec_read_byte(celt_ec_t *dec) {
    return dec->offs < dec->storage ? (uint32_t)dec->buf[dec->offs++] : 0U;
}

static uint32_t ec_read_byte_from_end(celt_ec_t *dec) {
    return dec->end_offs < dec->storage ? (uint32_t)dec->buf[dec->storage - ++dec->end_offs] : 0U;
}

static void ec_dec_normalize(celt_ec_t *dec) {
    while (dec->rng <= EC_CODE_BOT) {
        dec->nbits_total += EC_SYM_BITS;
        dec->rng <<= EC_SYM_BITS;
        int sym = dec->rem;
        dec->rem = (int)ec_read_byte(dec);
        sym = ((sym << EC_SYM_BITS) | dec->rem) >> (EC_SYM_BITS - EC_CODE_EXTRA);
        dec->val = ((dec->val << EC_SYM_BITS) + (EC_SYM_MAX & ~(uint32_t)sym)) & (EC_CODE_TOP - 1U);
    }
}

static void ec_dec_init(celt_ec_t *dec, const uint8_t *buf, uint32_t size) {
    memset(dec, 0, sizeof(*dec));
    dec->buf = (uint8_t *)(uintptr_t)buf;
    dec->storage = size;
    dec->nbits_total = EC_CODE_BITS + 1 - ((EC_CODE_BITS - EC_CODE_EXTRA) / EC_SYM_BITS) * EC_SYM_BITS;
    dec->rng = 1U << EC_CODE_EXTRA;
    dec->rem = (int)ec_read_byte(dec);
    dec->val = dec->rng - 1U - ((uint32_t)dec->rem >> (EC_SYM_BITS - EC_CODE_EXTRA));
    ec_dec_normalize(dec);
}

static uint32_t ec_decode(celt_ec_t *dec, uint32_t ft) {
    dec->ext = dec->rng / ft;
    uint32_t s = dec->val / dec->ext;
    return ft - (s + 1U < ft ? s + 1U : ft);
}

static uint32_t ec_decode_bin(celt_ec_t *dec, unsigned bits) {
    dec->ext = dec->rng >> bits;
    uint32_t s = dec->val / dec->ext;
    uint32_t ft = 1U << bits;
    return ft - (s + 1U < ft ? s + 1U : ft);
}

static void ec_dec_update(celt_ec_t *dec, uint32_t fl, uint32_t fh, uint32_t ft) {
    uint32_t s = dec->ext * (ft - fh);
    dec->val -= s;
    dec->rng = fl > 0 ? dec->ext * (fh - fl) : dec->rng - s;
    ec_dec_normalize(dec);
}

static int ec_dec_bit_logp(celt_ec_t *dec, unsigned logp) {
    uint32_t r = dec->rng;
    uint32_t d = dec->val;
    uint32_t s = r >> logp;
    int ret = d < s;
    if (!ret) {
        dec->val = d - s;
        dec->rng = r - s;
    } else {
        dec->rng = s;
    }
    ec_dec_normalize(dec);
    return ret;
}

static int ec_dec_icdf(celt_ec_t *dec, const uint8_t *icdf, unsigned ftb) {
    uint32_t s = dec->rng;
    uint32_t d = dec->val;
    uint32_t r = s >> ftb;
    int ret = -1;
    uint32_t t;
    do {
        t = s;
        s = r * icdf[++ret];
    } while (d < s);
    dec->val = d - s;
    dec->rng = t - s;
    ec_dec_normalize(dec);
    return ret;
}

static uint32_t ec_dec_bits(celt_ec_t *dec, unsigned bits) {
    if (bits == 0) return 0U;
    uint32_t window = dec->end_window;
    int available = dec->nend_bits;
    if (available < (int)bits) {
        do {
            window |= ec_read_byte_from_end(dec) << available;
            available += EC_SYM_BITS;
        } while (available <= EC_WINDOW_SIZE - EC_SYM_BITS);
    }
    uint32_t ret = window & ((1U << bits) - 1U);
    window >>= bits;
    available -= (int)bits;
    dec->end_window = window;
    dec->nend_bits = available;
    dec->nbits_total += (int)bits;
    return ret;
}

static uint32_t ec_dec_uint(celt_ec_t *dec, uint32_t ft) {
    if (ft <= 1U) return 0U;
    ft--;
    int ftb = ec_ilog(ft);
    if (ftb > EC_UINT_BITS) {
        ftb -= EC_UINT_BITS;
        uint32_t ft1 = (ft >> ftb) + 1U;
        uint32_t s = ec_decode(dec, ft1);
        ec_dec_update(dec, s, s + 1U, ft1);
        uint32_t t = (s << ftb) | ec_dec_bits(dec, (unsigned)ftb);
        if (t <= ft) return t;
        dec->error = 1;
        return ft;
    } else {
        ft++;
        uint32_t s = ec_decode(dec, ft);
        ec_dec_update(dec, s, s + 1U, ft);
        return s;
    }
}

/* --- Laplace Coder (RFC 6716 Section 4.3.2.1) --- */

static uint32_t ec_laplace_get_freq1(uint32_t fs0, int decay) {
    uint32_t ft = 32768U - LAPLACE_MINP * (2U * LAPLACE_NMIN) - fs0;
    return (ft * (uint32_t)(16384 - decay)) >> 15;
}

static void ec_laplace_encode(celt_ec_t *enc, int *value, uint32_t fs, int decay) {
    uint32_t fl = 0;
    int val = *value;
    if (val != 0) {
        int s = -(val < 0);
        val = (val + s) ^ s;
        fl = fs;
        fs = ec_laplace_get_freq1(fs, decay);
        int i;
        for (i = 1; fs > 0 && i < val; i++) {
            fs *= 2U;
            fl += fs + 2U * LAPLACE_MINP;
            fs = (fs * (uint32_t)decay) >> 15;
        }
        if (fs == 0) {
            int ndi_max = (int)(32768U - fl + LAPLACE_MINP - 1U) >> LAPLACE_LOG_MINP;
            ndi_max = (ndi_max - s) >> 1;
            int di = celt_min(val - i, ndi_max - 1);
            fl += (uint32_t)(2 * di + 1 + s) * LAPLACE_MINP;
            fs = 32768U - fl;
            if (fs > LAPLACE_MINP) fs = LAPLACE_MINP;
            *value = ((i + di) + s) ^ s;
        } else {
            fs += LAPLACE_MINP;
            fl += fs & (uint32_t)~s;
        }
    }
    ec_encode_bin(enc, fl, fl + fs < 32768U ? fl + fs : 32768U, 15);
}

static int ec_laplace_decode(celt_ec_t *dec, uint32_t fs, int decay) {
    int val = 0;
    uint32_t fl = 0;
    uint32_t fm = ec_decode_bin(dec, 15);
    if (fm >= fs) {
        val++;
        fl = fs;
        fs = ec_laplace_get_freq1(fs, decay) + LAPLACE_MINP;
        while (fs > LAPLACE_MINP && fm >= fl + 2U * fs) {
            fs *= 2U;
            fl += fs;
            fs = (((fs - 2U * LAPLACE_MINP) * (uint32_t)decay) >> 15) + LAPLACE_MINP;
            val++;
        }
        if (fs <= LAPLACE_MINP) {
            int di = (int)(fm - fl) >> (LAPLACE_LOG_MINP + 1);
            val += di;
            fl += (uint32_t)(2 * di) * LAPLACE_MINP;
        }
        if (fm < fl + fs) {
            val = -val;
        } else {
            fl += fs;
        }
    }
    ec_dec_update(dec, fl, fl + fs < 32768U ? fl + fs : 32768U, 32768U);
    return val;
}

/* ============================================================================
 * Fast Mixed-Radix FFT (2^k * 3 * 5) & Exact RFC 6716 MDCT / IMDCT
 * ============================================================================ */

typedef struct {
    float re;
    float im;
} cpx_t;

typedef struct {
    float win120[CELT_OVERLAP];
    /* Precomputed twiddle tables for DCT-IV sizes N = 120, 240, 480, 960 (M = N/2 = 60,120,240,480) */
    cpx_t dct_pre[4][480];
    cpx_t dct_post[4][480];
    /* Complex FFT twiddles for M = 60, 120, 240, 480 */
    cpx_t fft_w[4][480];
    /* Pulse cache tables (built deterministically from V(N,K)) */
    int16_t cache_index[(CELT_MAX_LM + 2) * CELT_NB_EBANDS];
    uint8_t cache_bits[4096];
    int cache_bits_len;
    uint8_t cache_caps[(CELT_MAX_LM + 1) * 2 * CELT_NB_EBANDS];
    int initialized;
} celt_tables_t;

static celt_tables_t g_celt_tables;
static atomic_int g_celt_tables_state = 0; /* 0=uninit, 1=initing, 2=ready */

/* Exact CWRS U(n, k) row computation and V(n, k) = U(n, k) + U(n, k+1). */
static uint32_t ncwrs_urow(int n, int k, uint32_t *u) {
    u[0] = 0U;
    u[1] = 1U;
    for (int j = 2; j <= k + 1; j++) {
        u[j] = 1U;
    }
    /* Now u holds U(1, 0..k+1). Step up to U(n, 0..k+1). */
    for (int m = 2; m <= n; m++) {
        uint32_t u_prev_row_prev_k = 0U;
        uint32_t u_cur_row_prev_k = 0U;
        for (int j = 1; j <= k + 1; j++) {
            uint32_t u_prev_row_cur_k = u[j];
            uint32_t val = u_prev_row_cur_k + u_cur_row_prev_k + u_prev_row_prev_k;
            u[j] = val;
            u_prev_row_prev_k = u_prev_row_cur_k;
            u_cur_row_prev_k = val;
        }
    }
    return u[k] + u[k + 1];
}

/* Safe 64-bit V(n, k) to detect overflow past 32-bit unsigned during pulse cache construction. */
static uint64_t ncwrs_v64(int n, int k) {
    if (k == 0) return 1ULL;
    if (n <= 0) return 0ULL;
    if (n == 1) return 2ULL;
    uint64_t u[132];
    if (k > 128) return UINT64_MAX;
    u[0] = 0ULL;
    for (int j = 1; j <= k + 1; j++) u[j] = 1ULL;
    for (int m = 2; m <= n; m++) {
        uint64_t pp = 0ULL, cp = 0ULL;
        for (int j = 1; j <= k + 1; j++) {
            uint64_t pc = u[j];
            if (pc > (UINT64_MAX >> 2) || cp > (UINT64_MAX >> 2)) return UINT64_MAX;
            uint64_t v = pc + cp + pp;
            u[j] = v;
            pp = pc;
            cp = v;
        }
    }
    if (u[k] > UINT64_MAX - u[k + 1]) return UINT64_MAX;
    return u[k] + u[k + 1];
}

static inline int celt_get_pulses(int i) {
    return i < 8 ? i : (8 + (i & 7)) << ((i >> 3) - 1);
}

static void init_pulse_cache(celt_tables_t *t) {
    /* First map each (LM = -1..3, band = 0..20) to its unique N = (eBand[b+1]-eBand[b]) << LM. */
    int unique_n[128];
    int unique_off[128];
    int n_unique = 0;
    t->cache_bits_len = 0;

    for (int lm = -1; lm <= CELT_MAX_LM; lm++) {
        for (int b = 0; b < CELT_NB_EBANDS; b++) {
            int w = CELT_EBAND5MS[b + 1] - CELT_EBAND5MS[b];
            int N = (lm < 0) ? (w >> 1) : (w << lm);
            int idx = (lm + 1) * CELT_NB_EBANDS + b;
            if (N <= 1) {
                t->cache_index[idx] = -1;
                continue;
            }
            int found = -1;
            for (int u = 0; u < n_unique; u++) {
                if (unique_n[u] == N) { found = u; break; }
            }
            if (found >= 0) {
                t->cache_index[idx] = (int16_t)unique_off[found];
                continue;
            }
            int off = t->cache_bits_len;
            t->cache_index[idx] = (int16_t)off;
            unique_n[n_unique] = N;
            unique_off[n_unique] = off;
            n_unique++;

            int max_p = 0;
            uint8_t tmp_bits[CELT_MAX_PSEUDO + 1];
            for (int j = 1; j <= CELT_MAX_PSEUDO; j++) {
                int K = celt_get_pulses(j);
                uint64_t V = ncwrs_v64(N, K);
                if (V == UINT64_MAX || V > 0xFFFFFFFFULL) break;
                int b_req = log2_frac((uint32_t)V, CELT_BITRES);
                if (b_req > 256) break;
                tmp_bits[j] = (uint8_t)(b_req > 0 ? b_req - 1 : 0);
                max_p = j;
            }
            t->cache_bits[t->cache_bits_len++] = (uint8_t)max_p;
            for (int j = 1; j <= max_p; j++) {
                t->cache_bits[t->cache_bits_len++] = tmp_bits[j];
            }
        }
    }

    /* RFC 6716 Section 4.3.3 normative cache_caps50 table for 48 kHz 21-band CELT (LM=0..3, C=1..2).
     * Encodes per-band maximum bit allocation ceiling: cap[b] = ((cache_caps[b] + 64) * C * N) >> 2. */
    static const uint8_t RFC6716_CACHE_CAPS50[8][CELT_NB_EBANDS] = {
        /* LM=0 (2.5ms) C=1 */
        { 224, 224, 224, 224, 224, 224, 224, 224, 160, 160, 160, 160, 185, 185, 185, 185, 185, 193, 185,  60,  37 },
        /* LM=0 (2.5ms) C=2 */
        { 224, 224, 224, 224, 224, 224, 224, 224, 207, 207, 207, 207, 207, 207, 207, 196, 196, 204, 190,  66,  40 },
        /* LM=1 (5.0ms) C=1 */
        { 160, 160, 160, 160, 160, 160, 160, 160, 185, 185, 185, 185, 193, 193, 193, 185, 185, 195, 141,  64,  38 },
        /* LM=1 (5.0ms) C=2 */
        { 207, 207, 207, 207, 207, 207, 207, 207, 207, 207, 207, 207, 204, 204, 204, 190, 190, 201, 144,  66,  40 },
        /* LM=2 (10ms)  C=1 */
        { 185, 185, 185, 185, 185, 185, 185, 185, 193, 193, 193, 193, 195, 195, 195, 185, 185, 173, 139,  65,  39 },
        /* LM=2 (10ms)  C=2 */
        { 207, 207, 207, 207, 207, 207, 207, 207, 204, 204, 204, 204, 201, 201, 201, 187, 187, 175, 141,  66,  40 },
        /* LM=3 (20ms)  C=1 */
        { 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 185, 185, 173, 139,  65,  39 },
        /* LM=3 (20ms)  C=2 */
        { 204, 204, 204, 204, 204, 204, 204, 204, 201, 201, 201, 201, 198, 198, 198, 187, 187, 175, 140,  66,  40 }
    };
    memcpy(t->cache_caps, RFC6716_CACHE_CAPS50, sizeof(RFC6716_CACHE_CAPS50));
}

static void init_celt_tables(void) {
    if (atomic_load_explicit(&g_celt_tables_state, memory_order_acquire) == 2) {
        return;
    }
    int expected = 0;
    if (atomic_compare_exchange_strong_explicit(
            &g_celt_tables_state, &expected, 1,
            memory_order_acq_rel, memory_order_acquire)) {
        celt_tables_t *t = &g_celt_tables;

        /* RFC 6716 Section 4.3.6 Vorbis power-sine overlap window (length 120). */
        for (int i = 0; i < CELT_OVERLAP; i++) {
            double s = sin(0.5 * M_PI * (i + 0.5) / (double)CELT_OVERLAP);
            t->win120[i] = (float)sin(0.5 * M_PI * s * s);
        }

        /* Precompute DCT-IV pre/post twiddles and FFT twiddles for LM = 0..3 (M = 60, 120, 240, 480). */
        for (int lm = 0; lm <= CELT_MAX_LM; lm++) {
            int N = CELT_SHORT_MDCT_SIZE << lm;
            int M = N >> 1;
            for (int j = 0; j < M; j++) {
                double ang_pre = -M_PI / (double)(2 * M) * ((double)j + 0.25);
                t->dct_pre[lm][j].re = (float)cos(ang_pre);
                t->dct_pre[lm][j].im = (float)sin(ang_pre);

                double ang_post = -M_PI / (double)(2 * M) * (double)j;
                t->dct_post[lm][j].re = (float)cos(ang_post);
                t->dct_post[lm][j].im = (float)sin(ang_post);

                double ang_fft = -2.0 * M_PI * (double)j / (double)M;
                t->fft_w[lm][j].re = (float)cos(ang_fft);
                t->fft_w[lm][j].im = (float)sin(ang_fft);
            }
        }

        init_pulse_cache(t);
        t->initialized = 1;
        atomic_store_explicit(&g_celt_tables_state, 2, memory_order_release);
    } else {
        while (atomic_load_explicit(&g_celt_tables_state, memory_order_acquire) != 2) {
            /* Spin briefly until the initializing thread completes one-time table setup. */
        }
    }
}

/* Fast radix-2 FFT in-place on power-of-2 length P (P = 4, 8, 16, 32). */
static void fft_pow2(cpx_t *x, int P, const cpx_t *w_full, int w_stride) {
    /* Bit-reversal permutation */
    int j = 0;
    for (int i = 1; i < P; i++) {
        int bit = P >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            cpx_t tmp = x[i];
            x[i] = x[j];
            x[j] = tmp;
        }
    }
    for (int len = 2; len <= P; len <<= 1) {
        int half = len >> 1;
        int step = (P / len) * w_stride;
        for (int i = 0; i < P; i += len) {
            for (int k = 0; k < half; k++) {
                cpx_t w = w_full[k * step];
                cpx_t u = x[i + k];
                cpx_t v = x[i + k + half];
                cpx_t t;
                t.re = v.re * w.re - v.im * w.im;
                t.im = v.re * w.im + v.im * w.re;
                x[i + k].re        = u.re + t.re;
                x[i + k].im        = u.im + t.im;
                x[i + k + half].re = u.re - t.re;
                x[i + k + half].im = u.im - t.im;
            }
        }
    }
}

/* Exact forward complex FFT of size M = 15 * P (M = 60, 120, 240, 480; P = 4, 8, 16, 32).
 * Uses Cooley-Tukey factorization M = P * 3 * 5 with zero dynamic allocation! */
static void celt_fft_forward(int lm, const cpx_t *in, cpx_t *out) {
    const int M = (CELT_SHORT_MDCT_SIZE << lm) >> 1; /* 60, 120, 240, 480 */
    const int P = M / 15;                            /* 4, 8, 16, 32 */
    const cpx_t *W = g_celt_tables.fft_w[lm];
    cpx_t stage1[480];
    cpx_t stage2[480];

    /* Constants for radix-3 and radix-5 DFTs (exp(-i*2*pi*k/r)). */
    const float c3 = -0.5f;
    const float s3 = -0.86602540378443865f; /* -sin(2*pi/3) */
    const float c5_1 =  0.30901699437494742f; /* cos(2*pi/5) */
    const float s5_1 = -0.95105651629515357f; /* -sin(2*pi/5) */
    const float c5_2 = -0.80901699437494742f; /* cos(4*pi/5) */
    const float s5_2 = -0.58778525229247313f; /* -sin(4*pi/5) */

    /* Step 1: 15 independent size-P FFTs on strided inputs in[r + 15*q] */
    for (int r = 0; r < 15; r++) {
        cpx_t *buf = stage1 + r * P;
        for (int q = 0; q < P; q++) {
            buf[q] = in[r + 15 * q];
        }
        fft_pow2(buf, P, W, 15);
    }

    /* Step 2: Combine by radix-3 (5 groups of 3 size-P sub-DFTs -> 5 size-(3*P) DFTs)
       Input index r = 5*a + b (a in 0..2, b in 0..4), stride in M is 5. */
    const int P3 = 3 * P;
    for (int b = 0; b < 5; b++) {
        for (int k = 0; k < P; k++) {
            cpx_t x0 = stage1[(b + 0) * P + k];
            cpx_t x1 = stage1[(b + 5) * P + k];
            cpx_t x2 = stage1[(b + 10) * P + k];
            /* Multiply x1 by W^{5*k}, x2 by W^{10*k} */
            cpx_t w1 = W[(5 * k) % M];
            cpx_t w2 = W[(10 * k) % M];
            cpx_t t1 = { x1.re * w1.re - x1.im * w1.im, x1.re * w1.im + x1.im * w1.re };
            cpx_t t2 = { x2.re * w2.re - x2.im * w2.im, x2.re * w2.im + x2.im * w2.re };

            cpx_t sum12 = { t1.re + t2.re, t1.im + t2.im };
            cpx_t dif12 = { t1.re - t2.re, t1.im - t2.im };

            stage2[b * P3 + k].re = x0.re + sum12.re;
            stage2[b * P3 + k].im = x0.im + sum12.im;

            float m_re = x0.re + c3 * sum12.re;
            float m_im = x0.im + c3 * sum12.im;
            float d_re = -s3 * dif12.im; /* Re(i * s3 * dif12) = -s3 * dif12.im */
            float d_im =  s3 * dif12.re; /* Im(i * s3 * dif12) = +s3 * dif12.re */

            stage2[b * P3 + k + P].re     = m_re + d_re;
            stage2[b * P3 + k + P].im     = m_im + d_im;
            stage2[b * P3 + k + 2 * P].re = m_re - d_re;
            stage2[b * P3 + k + 2 * P].im = m_im - d_im;
        }
    }

    /* Step 3: Combine 5 size-(3*P) DFTs via radix-5 into size-M output! */
    for (int k = 0; k < P3; k++) {
        cpx_t z[5];
        z[0] = stage2[k];
        for (int b = 1; b < 5; b++) {
            cpx_t x = stage2[b * P3 + k];
            cpx_t w = W[(b * k) % M];
            z[b].re = x.re * w.re - x.im * w.im;
            z[b].im = x.re * w.im + x.im * w.re;
        }
        cpx_t t1 = { z[1].re + z[4].re, z[1].im + z[4].im };
        cpx_t t2 = { z[2].re + z[3].re, z[2].im + z[3].im };
        cpx_t t3 = { z[1].re - z[4].re, z[1].im - z[4].im };
        cpx_t t4 = { z[2].re - z[3].re, z[2].im - z[3].im };

        out[k].re = z[0].re + t1.re + t2.re;
        out[k].im = z[0].im + t1.im + t2.im;

        float m1_re = z[0].re + c5_1 * t1.re + c5_2 * t2.re;
        float m1_im = z[0].im + c5_1 * t1.im + c5_2 * t2.im;
        float n1_re = -(s5_1 * t3.im + s5_2 * t4.im);
        float n1_im =  (s5_1 * t3.re + s5_2 * t4.re);

        out[k + P3].re     = m1_re + n1_re;
        out[k + P3].im     = m1_im + n1_im;
        out[k + 4 * P3].re = m1_re - n1_re;
        out[k + 4 * P3].im = m1_im - n1_im;

        float m2_re = z[0].re + c5_2 * t1.re + c5_1 * t2.re;
        float m2_im = z[0].im + c5_2 * t1.im + c5_1 * t2.im;
        float n2_re = -(s5_2 * t3.im - s5_1 * t4.im);
        float n2_im =  (s5_2 * t3.re - s5_1 * t4.re);

        out[k + 2 * P3].re = m2_re + n2_re;
        out[k + 2 * P3].im = m2_im + n2_im;
        out[k + 3 * P3].re = m2_re - n2_re;
        out[k + 3 * P3].im = m2_im - n2_im;
    }
}

/* Exact N-point DCT-IV via M = N/2 complex FFT (N = 120, 240, 480, 960). */
static void celt_dct4(int lm, const float *v, float *out) {
    const int N = CELT_SHORT_MDCT_SIZE << lm;
    const int M = N >> 1;
    const cpx_t *pre = g_celt_tables.dct_pre[lm];
    const cpx_t *post = g_celt_tables.dct_post[lm];
    cpx_t fin[480], fout[480];

    for (int j = 0; j < M; j++) {
        float a = v[2 * j];
        float b = v[N - 1 - 2 * j];
        fin[j].re = a * pre[j].re - b * pre[j].im;
        fin[j].im = a * pre[j].im + b * pre[j].re;
    }
    celt_fft_forward(lm, fin, fout);
    for (int p = 0; p < M; p++) {
        float re = fout[p].re * post[p].re - fout[p].im * post[p].im;
        float im = fout[p].re * post[p].im + fout[p].im * post[p].re;
        out[2 * p]         =  re;
        out[N - 1 - 2 * p] = -im;
    }
}

/* Exact RFC 6716 forward MDCT: in[0 .. N + 120 - 1] -> out[0 .. N - 1] (stride). */
static void celt_mdct_forward(int lm, const float *in, float *out, int stride) {
    const int N = CELT_SHORT_MDCT_SIZE << lm;
    const int N2 = N >> 1;
    const int pad = (N - CELT_OVERLAP) >> 1;
    float y[CELT_MAX_FRAME_SIZE * 2];
    float v[CELT_MAX_FRAME_SIZE];
    float X[CELT_MAX_FRAME_SIZE];

    memset(y, 0, sizeof(float) * (size_t)(2 * N));
    for (int i = 0; i < CELT_OVERLAP; i++) {
        y[pad + i] = in[i] * g_celt_tables.win120[i];
    }
    for (int i = CELT_OVERLAP; i < N; i++) {
        y[pad + i] = in[i];
    }
    for (int i = 0; i < CELT_OVERLAP; i++) {
        y[pad + N + i] = in[N + i] * g_celt_tables.win120[CELT_OVERLAP - 1 - i];
    }

    for (int j = 0; j < N2; j++) {
        v[j]         = -y[3 * N2 - 1 - j] - y[3 * N2 + j];
        v[N - 1 - j] =  y[N2 - 1 - j]     - y[N2 + j];
    }

    celt_dct4(lm, v, X);
    float scale = 2.0f / (float)N;
    for (int k = 0; k < N; k++) {
        out[k * stride] = X[k] * scale;
    }
}

/* Exact RFC 6716 inverse MDCT + window + overlap-add into out[0 .. N + 120 - 1].
 * Caller provides prev overlap already in out[0 .. 119] and zeros in out[120 .. N + 119]. */
static void celt_mdct_backward(int lm, const float *in, int stride, float *out) {
    const int N = CELT_SHORT_MDCT_SIZE << lm;
    const int N2 = N >> 1;
    const int pad = (N - CELT_OVERLAP) >> 1;
    float X[CELT_MAX_FRAME_SIZE];
    float v[CELT_MAX_FRAME_SIZE];
    float y[CELT_MAX_FRAME_SIZE * 2];

    for (int k = 0; k < N; k++) {
        X[k] = in[k * stride];
    }
    celt_dct4(lm, X, v);

    for (int j = 0; j < N2; j++) {
        y[3 * N2 - 1 - j] = -v[j];
        y[3 * N2 + j]     = -v[j];
        y[N2 - 1 - j]     =  v[N - 1 - j];
        y[N2 + j]         = -v[N - 1 - j];
    }

    for (int i = 0; i < CELT_OVERLAP; i++) {
        out[i] += y[pad + i] * g_celt_tables.win120[i];
    }
    for (int i = CELT_OVERLAP; i < N; i++) {
        out[i] = y[pad + i];
    }
    for (int i = 0; i < CELT_OVERLAP; i++) {
        out[N + i] = y[pad + N + i] * g_celt_tables.win120[CELT_OVERLAP - 1 - i];
    }
}

/* ============================================================================
 * RFC 6716 Comb Postfilter (Section 4.3.6)
 * ============================================================================ */

static void celt_comb_filter(
    float *y, const float *x, int T0, int T1, int N,
    float g0, float g1, int tapset0, int tapset1
) {
    if (g0 == 0.0f && g1 == 0.0f) {
        if (x != y) memmove(y, x, sizeof(float) * (size_t)N);
        return;
    }
    T0 = celt_clamp(T0, CELT_COMBFILTER_MINPERIOD, CELT_COMBFILTER_MAXPERIOD);
    T1 = celt_clamp(T1, CELT_COMBFILTER_MINPERIOD, CELT_COMBFILTER_MAXPERIOD);
    float g00 = g0 * CELT_COMB_GAINS[tapset0][0];
    float g01 = g0 * CELT_COMB_GAINS[tapset0][1];
    float g02 = g0 * CELT_COMB_GAINS[tapset0][2];
    float g10 = g1 * CELT_COMB_GAINS[tapset1][0];
    float g11 = g1 * CELT_COMB_GAINS[tapset1][1];
    float g12 = g1 * CELT_COMB_GAINS[tapset1][2];

    int overlap = CELT_OVERLAP;
    if (overlap > N) overlap = N;
    if (g0 == g1 && T0 == T1 && tapset0 == tapset1) overlap = 0;

    for (int i = 0; i < overlap; i++) {
        float f = g_celt_tables.win120[i] * g_celt_tables.win120[i];
        float omf = 1.0f - f;
        y[i] = x[i]
            + omf * (g00 * x[i - T0]
                   + g01 * (x[i - T0 + 1] + x[i - T0 - 1])
                   + g02 * (x[i - T0 + 2] + x[i - T0 - 2]))
            + f   * (g10 * x[i - T1]
                   + g11 * (x[i - T1 + 1] + x[i - T1 - 1])
                   + g12 * (x[i - T1 + 2] + x[i - T1 - 2]));
    }
    if (g1 == 0.0f) {
        if (x != y && N > overlap) {
            memmove(y + overlap, x + overlap, sizeof(float) * (size_t)(N - overlap));
        }
        return;
    }
    for (int i = overlap; i < N; i++) {
        y[i] = x[i]
            + g10 * x[i - T1]
            + g11 * (x[i - T1 + 1] + x[i - T1 - 1])
            + g12 * (x[i - T1 + 2] + x[i - T1 - 2]);
    }
}

/* ============================================================================
 * RFC 6716 CWRS & PVQ (Section 4.3.4.2)
 * ============================================================================ */

static void cwrs_uprev(uint32_t *u, int k) {
    /* Steps u from U(n, 0..k+1) down to U(n-1, 0..k+1) in-place.
       Recurrence: U(n, j) = U(n-1, j) + U(n, j-1) + U(n-1, j-1)
       => U(n-1, j) = U(n, j) - U(n, j-1) - U(n-1, j-1). */
    uint32_t prev_cur = 0U; /* U(n, j-1) */
    uint32_t prev_sub = 0U; /* U(n-1, j-1) */
    u[0] = 0U;
    for (int j = 1; j <= k + 1; j++) {
        uint32_t cur = u[j];
        uint32_t sub = cur - prev_cur - prev_sub;
        u[j] = sub;
        prev_cur = cur;
        prev_sub = sub;
    }
}

static void cwrsi(int n, int k, uint32_t i, int *y, uint32_t *u) {
    /* RFC 6716 Section 4.3.4.2: Decode index i in [0, V(n, k)) to pulse vector y[0..n-1].
       u starts holding U(n, 0..k+1). */
    int j = 0;
    while (j < n - 1) {
        uint32_t p = u[k + 1]; /* U(n-j, k+1) = count of y[j] >= 0 */
        int s = -(int)(i >= p);
        i -= p & (uint32_t)s;
        int k0 = k;
        p = u[k];
        while (p > i) {
            p = u[--k];
        }
        i -= p;
        int mag = k0 - k;
        y[j] = (mag + s) ^ s;
        cwrs_uprev(u, k);
        j++;
    }
    /* Last coordinate n-1: absorbs all remaining pulses k. */
    if (k == 0) {
        y[n - 1] = 0;
    } else {
        int s = -(int)i; /* i is 0 (+k) or 1 (-k) */
        y[n - 1] = (k + s) ^ s;
    }
}

static uint32_t icwrs(int n, const int *y, uint32_t *nc) {
    /* RFC 6716 Section 4.3.4.2: Encode pulse vector y[0..n-1] to index in [0, V(n, K)). */
    int k_total = 0;
    for (int j = 0; j < n; j++) k_total += (y[j] < 0 ? -y[j] : y[j]);
    uint32_t u[132];
    /* Start at dimension 1 (coordinate n-1): U(1, 0)=0, U(1, j>=1)=1. */
    u[0] = 0U;
    for (int j = 1; j <= k_total + 1; j++) u[j] = 1U;

    uint32_t idx = (y[n - 1] < 0) ? 1U : 0U;
    int k = (y[n - 1] < 0) ? -y[n - 1] : y[n - 1];

    for (int j = n - 2; j >= 0; j--) {
        /* Step u up from U(m-1, .) to U(m, .) where m = n - j. */
        uint32_t pp = 0U, cp = 0U;
        for (int t = 1; t <= k_total + 1; t++) {
            uint32_t pc = u[t];
            uint32_t val = pc + cp + pp;
            u[t] = val;
            pp = pc;
            cp = val;
        }
        int yj = y[j];
        int mag = yj < 0 ? -yj : yj;
        idx += u[k];
        k += mag;
        if (yj < 0) {
            idx += u[k + 1];
        }
    }
    *nc = u[k] + u[k + 1];
    return idx;
}

static void encode_pulses(const int *y, int N, int K, celt_ec_t *enc) {
    (void)K;
    uint32_t nc = 0U;
    uint32_t idx = icwrs(N, y, &nc);
    ec_enc_uint(enc, idx, nc);
}

static void decode_pulses(int *y, int N, int K, celt_ec_t *dec) {
    uint32_t u[132];
    uint32_t nc = ncwrs_urow(N, K, u);
    uint32_t idx = ec_dec_uint(dec, nc);
    cwrsi(N, K, idx, y, u);
}

/* ============================================================================
 * Spreading (exp_rotation), Haar TF Transform, & PVQ alg_quant / alg_unquant
 * ============================================================================ */

static void exp_rotation1(float *X, int len, int stride, float c, float s) {
    float ms = -s;
    float *Xptr = X;
    for (int i = 0; i < len - stride; i++) {
        float x1 = Xptr[0];
        float x2 = Xptr[stride];
        Xptr[stride] = c * x2 + s * x1;
        *Xptr++      = c * x1 + ms * x2;
    }
    Xptr = &X[len - 2 * stride - 1];
    for (int i = len - 2 * stride - 1; i >= 0; i--) {
        float x1 = Xptr[0];
        float x2 = Xptr[stride];
        Xptr[stride] = c * x2 + s * x1;
        *Xptr--      = c * x1 + ms * x2;
    }
}

static void exp_rotation(float *X, int len, int dir, int stride, int K, int spread) {
    static const int SPREAD_FACTOR[3] = { 15, 10, 5 };
    if (2 * K >= len || spread == CELT_SPREAD_NONE || spread < 1 || spread > 3) return;
    int factor = SPREAD_FACTOR[spread - 1];
    float gain = (float)len / (float)(len + factor * K);
    float theta = 0.5f * gain * gain;
    float c = cosf(0.5f * (float)M_PI * theta);
    float s = sinf(0.5f * (float)M_PI * theta);
    int stride2 = 0;
    if (len >= 8 * stride) {
        stride2 = 1;
        while ((stride2 * stride2 + stride2) * stride + (stride >> 2) < len) {
            stride2++;
        }
    }
    len /= stride;
    for (int i = 0; i < stride; i++) {
        if (dir < 0) {
            if (stride2) exp_rotation1(X + i * len, len, stride2, s, c);
            exp_rotation1(X + i * len, len, 1, c, s);
        } else {
            exp_rotation1(X + i * len, len, 1, c, -s);
            if (stride2) exp_rotation1(X + i * len, len, stride2, s, -c);
        }
    }
}

static void haar1(float *X, int N0, int stride) {
    N0 >>= 1;
    for (int i = 0; i < stride; i++) {
        for (int j = 0; j < N0; j++) {
            float tmp1 = 0.70710678118654752f * X[stride * (2 * j) + i];
            float tmp2 = 0.70710678118654752f * X[stride * (2 * j + 1) + i];
            X[stride * (2 * j) + i]     = tmp1 + tmp2;
            X[stride * (2 * j + 1) + i] = tmp1 - tmp2;
        }
    }
}

static uint32_t extract_collapse_mask(const int *iy, int N, int B) {
    if (B <= 1) return 1U;
    int N0 = N / B;
    uint32_t mask = 0U;
    for (int i = 0; i < B; i++) {
        int tmp = 0;
        for (int j = 0; j < N0; j++) {
            tmp |= iy[i * N0 + j];
        }
        if (tmp != 0) mask |= (1U << i);
    }
    return mask;
}

static void normalise_residual(const int *iy, float *X, int N, float Ryy, float gain) {
    float g = gain / sqrtf(Ryy + 1e-30f);
    for (int i = 0; i < N; i++) {
        X[i] = g * (float)iy[i];
    }
}

static uint32_t alg_quant(float *X, int N, int K, int spread, int B, celt_ec_t *enc, float gain) {
    int iy[256];
    float y[256];
    if (N > 256) N = 256;

    exp_rotation(X, N, 1, B, K, spread);

    /* Initial L1-projected pulse estimate */
    float sum = 0.0f;
    for (int j = 0; j < N; j++) sum += fabsf(X[j]);
    int pulses_left = K;
    float yy = 0.0f, xy = 0.0f;

    if (sum > 1e-12f && K > 3) {
        float rcp = (float)(K - 3) / sum;
        for (int j = 0; j < N; j++) {
            int q = (int)floorf(fabsf(X[j]) * rcp);
            iy[j] = X[j] < 0.0f ? -q : q;
            y[j] = (float)iy[j];
            yy += y[j] * y[j];
            xy += X[j] * y[j];
            pulses_left -= q;
        }
    } else {
        for (int j = 0; j < N; j++) { iy[j] = 0; y[j] = 0.0f; }
    }

    /* Greedy PVQ pulse search maximizing (X . y)^2 / (y . y) */
    while (pulses_left > 0) {
        int best_id = 0;
        float best_num = -1.0f;
        float best_den = 1.0f;
        for (int j = 0; j < N; j++) {
            float sign = X[j] < 0.0f ? -1.0f : 1.0f;
            float rxy = xy + fabsf(X[j]);
            float ryy = yy + 2.0f * fabsf(y[j]) + 1.0f;
            float num = rxy * rxy;
            if (num * best_den > best_num * ryy) {
                best_num = num;
                best_den = ryy;
                best_id = j;
            }
            (void)sign;
        }
        int s = X[best_id] < 0.0f ? -1 : 1;
        iy[best_id] += s;
        xy += fabsf(X[best_id]);
        yy += 2.0f * fabsf(y[best_id]) + 1.0f;
        y[best_id] = (float)iy[best_id];
        pulses_left--;
    }

    encode_pulses(iy, N, K, enc);
    normalise_residual(iy, X, N, yy, gain);
    exp_rotation(X, N, -1, B, K, spread);
    return extract_collapse_mask(iy, N, B);
}

static uint32_t alg_unquant(float *X, int N, int K, int spread, int B, celt_ec_t *dec, float gain) {
    int iy[256];
    if (N > 256) N = 256;
    decode_pulses(iy, N, K, dec);
    float yy = 0.0f;
    for (int i = 0; i < N; i++) yy += (float)iy[i] * (float)iy[i];
    normalise_residual(iy, X, N, yy, gain);
    exp_rotation(X, N, -1, B, K, spread);
    return extract_collapse_mask(iy, N, B);
}

/* ============================================================================
 * RFC 6716 Pulse Lookup, Bit Allocation & Dynamic Allocation (Section 4.3.3)
 * ============================================================================ */

static int bits2pulses(int band, int LM, int bits) {
    int cidx = (LM + 1) * CELT_NB_EBANDS + band;
    if (cidx < 0 || g_celt_tables.cache_index[cidx] < 0) return 0;
    const uint8_t *cache = g_celt_tables.cache_bits + g_celt_tables.cache_index[cidx];
    int lo = 0;
    int hi = (int)cache[0];
    bits--;
    for (int i = 0; i < CELT_LOG_MAX_PSEUDO; i++) {
        int mid = (lo + hi + 1) >> 1;
        if ((int)cache[mid] >= bits) hi = mid;
        else lo = mid;
    }
    if (bits - (lo == 0 ? -1 : (int)cache[lo]) <= (int)cache[hi] - bits)
        return lo;
    else
        return hi;
}

static int pulses2bits(int band, int LM, int pulses) {
    if (pulses == 0) return 0;
    int cidx = (LM + 1) * CELT_NB_EBANDS + band;
    if (cidx < 0 || g_celt_tables.cache_index[cidx] < 0) return 0;
    const uint8_t *cache = g_celt_tables.cache_bits + g_celt_tables.cache_index[cidx];
    return (int)cache[pulses] + 1;
}

static int interp_bits2pulses(
    int start, int end, int skip_start,
    const int *bits1, const int *bits2, const int *thresh, const int *cap,
    int total, int *_balance, int skip_rsv,
    int *intensity, int intensity_rsv,
    int *dual_stereo, int dual_stereo_rsv,
    int *bits, int *ebits, int *fine_priority,
    int C, int LM, celt_ec_t *ec, int encode, int prev, int signalBandwidth
) {
    int stereo = (C == 2) ? 1 : 0;
    int alloc_floor = C << CELT_BITRES;

    int lo = 0;
    int hi = 1 << CELT_ALLOC_STEPS;
    for (int i = 0; i < CELT_ALLOC_STEPS; i++) {
        int mid = (lo + hi) >> 1;
        int psum = 0;
        int done = 0;
        for (int j = end; j-- > start;) {
            int tmp = bits1[j] + ((mid * bits2[j]) >> CELT_ALLOC_STEPS);
            if (tmp >= thresh[j] || done) {
                done = 1;
                psum += celt_min(tmp, cap[j]);
            } else {
                if (tmp >= alloc_floor) psum += alloc_floor;
            }
        }
        if (psum > total) hi = mid;
        else lo = mid;
    }

    int psum = 0;
    int done = 0;
    for (int j = end; j-- > start;) {
        int tmp = bits1[j] + ((lo * bits2[j]) >> CELT_ALLOC_STEPS);
        if (tmp < thresh[j] && !done) {
            if (tmp >= alloc_floor) tmp = alloc_floor;
            else tmp = 0;
        } else {
            done = 1;
        }
        tmp = celt_min(tmp, cap[j]);
        bits[j] = tmp;
        psum += tmp;
    }

    int codedBands;
    for (codedBands = end; ; codedBands--) {
        int j = codedBands - 1;
        if (j <= skip_start) {
            total += skip_rsv;
            break;
        }
        int left = total - psum;
        int span = CELT_EBAND5MS[codedBands] - CELT_EBAND5MS[start];
        int percoeff = span > 0 ? left / span : 0;
        left -= span * percoeff;
        int rem = celt_max(left - (CELT_EBAND5MS[j] - CELT_EBAND5MS[start]), 0);
        int band_width = CELT_EBAND5MS[codedBands] - CELT_EBAND5MS[j];
        int band_bits = bits[j] + percoeff * band_width + rem;

        if (band_bits >= celt_max(thresh[j], alloc_floor + (1 << CELT_BITRES))) {
            if (encode) {
                int stop_cond = (codedBands <= start + 2) ||
                    (band_bits > (((j < prev ? 7 : 9) * band_width << LM << CELT_BITRES) >> 4)
                     && j <= signalBandwidth);
                if (stop_cond) {
                    ec_enc_bit_logp(ec, 1, 1);
                    break;
                }
                ec_enc_bit_logp(ec, 0, 1);
            } else if (ec_dec_bit_logp(ec, 1)) {
                break;
            }
            psum += 1 << CELT_BITRES;
            band_bits -= 1 << CELT_BITRES;
        }
        psum -= bits[j] + intensity_rsv;
        if (intensity_rsv > 0) intensity_rsv = CELT_LOG2_FRAC_TABLE[j - start];
        psum += intensity_rsv;
        if (band_bits >= alloc_floor) {
            psum += alloc_floor;
            bits[j] = alloc_floor;
        } else {
            bits[j] = 0;
        }
    }

    if (intensity_rsv > 0) {
        if (encode) {
            *intensity = celt_min(*intensity, codedBands);
            ec_enc_uint(ec, (uint32_t)(*intensity - start), (uint32_t)(codedBands + 1 - start));
        } else {
            *intensity = start + (int)ec_dec_uint(ec, (uint32_t)(codedBands + 1 - start));
        }
    } else {
        *intensity = 0;
    }

    if (*intensity <= start) {
        total += dual_stereo_rsv;
        dual_stereo_rsv = 0;
    }
    if (dual_stereo_rsv > 0) {
        if (encode) ec_enc_bit_logp(ec, *dual_stereo, 1);
        else *dual_stereo = ec_dec_bit_logp(ec, 1);
    } else {
        *dual_stereo = 0;
    }

    int left = total - psum;
    int span = CELT_EBAND5MS[codedBands] - CELT_EBAND5MS[start];
    int percoeff = span > 0 ? left / span : 0;
    left -= span * percoeff;
    for (int j = start; j < codedBands; j++) {
        bits[j] += percoeff * (CELT_EBAND5MS[j + 1] - CELT_EBAND5MS[j]);
    }
    for (int j = start; j < codedBands; j++) {
        int tmp = celt_min(left, CELT_EBAND5MS[j + 1] - CELT_EBAND5MS[j]);
        bits[j] += tmp;
        left -= tmp;
    }

    int balance = 0;
    int j;
    for (j = start; j < codedBands; j++) {
        int N0 = CELT_EBAND5MS[j + 1] - CELT_EBAND5MS[j];
        int N = N0 << LM;
        int bit = bits[j] + balance;
        int excess;

        if (N > 1) {
            excess = celt_max(bit - cap[j], 0);
            bits[j] = bit - excess;

            int den = C * N + ((C == 2 && N > 2 && !*dual_stereo && j < *intensity) ? 1 : 0);
            int NClogN = den * (CELT_LOGN[j] + (LM << CELT_BITRES));
            int offset = (NClogN >> 1) - den * CELT_FINE_OFFSET;
            if (N == 2) offset += (den << CELT_BITRES) >> 2;

            if (bits[j] + offset < (den * 2 << CELT_BITRES))
                offset += NClogN >> 2;
            else if (bits[j] + offset < (den * 3 << CELT_BITRES))
                offset += NClogN >> 3;

            ebits[j] = celt_max(0, bits[j] + offset + (den << (CELT_BITRES - 1)));
            ebits[j] = (ebits[j] / den) >> CELT_BITRES;

            if (C * ebits[j] > (bits[j] >> CELT_BITRES))
                ebits[j] = bits[j] >> stereo >> CELT_BITRES;

            ebits[j] = celt_min(ebits[j], CELT_MAX_FINE_BITS);
            fine_priority[j] = (ebits[j] * (den << CELT_BITRES) >= bits[j] + offset) ? 1 : 0;
            bits[j] -= C * ebits[j] << CELT_BITRES;
        } else {
            excess = celt_max(0, bit - (C << CELT_BITRES));
            bits[j] = bit - excess;
            ebits[j] = 0;
            fine_priority[j] = 1;
        }

        if (excess > 0) {
            int extra_fine = celt_min(excess >> (stereo + CELT_BITRES), CELT_MAX_FINE_BITS - ebits[j]);
            ebits[j] += extra_fine;
            int extra_bits = extra_fine * C << CELT_BITRES;
            fine_priority[j] = (extra_bits >= excess - balance) ? 1 : 0;
            excess -= extra_bits;
        }
        balance = excess;
    }
    *_balance = balance;
    for (; j < end; j++) {
        ebits[j] = bits[j] >> stereo >> CELT_BITRES;
        bits[j] = 0;
        fine_priority[j] = (ebits[j] < 1) ? 1 : 0;
    }
    return codedBands;
}

static int compute_allocation(
    int start, int end, const int *offsets, const int *cap, int alloc_trim,
    int *intensity, int *dual_stereo, int total, int *balance,
    int *pulses, int *ebits, int *fine_priority,
    int C, int LM, celt_ec_t *ec, int encode, int prev, int signalBandwidth
) {
    total = celt_max(total, 0);
    int skip_start = start;
    int skip_rsv = (total >= (1 << CELT_BITRES)) ? (1 << CELT_BITRES) : 0;
    total -= skip_rsv;

    int intensity_rsv = 0;
    int dual_stereo_rsv = 0;
    if (C == 2) {
        intensity_rsv = CELT_LOG2_FRAC_TABLE[end - start];
        if (intensity_rsv > total) {
            intensity_rsv = 0;
        } else {
            total -= intensity_rsv;
            dual_stereo_rsv = (total >= (1 << CELT_BITRES)) ? (1 << CELT_BITRES) : 0;
            total -= dual_stereo_rsv;
        }
    }

    int thresh[CELT_NB_EBANDS];
    int trim_offset[CELT_NB_EBANDS];
    for (int j = start; j < end; j++) {
        int N = CELT_EBAND5MS[j + 1] - CELT_EBAND5MS[j];
        thresh[j] = celt_max(C << CELT_BITRES, (3 * (N << LM) << CELT_BITRES) >> 4);
        int toff = C * N * (alloc_trim - 5 - LM) * (end - j - 1) * (1 << (LM + CELT_BITRES));
        trim_offset[j] = celt_asr32(toff, 6);
        if ((N << LM) == 1) trim_offset[j] -= C << CELT_BITRES;
    }

    int lo = 1;
    int hi = CELT_BITALLOC_SIZE - 1;
    do {
        int done = 0;
        int psum = 0;
        int mid = (lo + hi) >> 1;
        for (int j = end; j-- > start;) {
            int N = CELT_EBAND5MS[j + 1] - CELT_EBAND5MS[j];
            int bitsj = (C * N * (int)CELT_BAND_ALLOCATION[mid][j] << LM) >> 2;
            if (bitsj > 0) bitsj = celt_max(0, bitsj + trim_offset[j]);
            bitsj += offsets[j];
            if (bitsj >= thresh[j] || done) {
                done = 1;
                psum += celt_min(bitsj, cap[j]);
            } else if (bitsj >= (C << CELT_BITRES)) {
                psum += C << CELT_BITRES;
            }
        }
        if (psum > total) hi = mid - 1;
        else lo = mid + 1;
    } while (lo <= hi);
    hi = lo--;

    int bits1[CELT_NB_EBANDS];
    int bits2[CELT_NB_EBANDS];
    for (int j = start; j < end; j++) {
        int N = CELT_EBAND5MS[j + 1] - CELT_EBAND5MS[j];
        int bits1j = (C * N * (int)CELT_BAND_ALLOCATION[lo][j] << LM) >> 2;
        int bits2j = (hi >= CELT_BITALLOC_SIZE)
            ? cap[j]
            : ((C * N * (int)CELT_BAND_ALLOCATION[hi][j] << LM) >> 2);
        if (bits1j > 0) bits1j = celt_max(0, bits1j + trim_offset[j]);
        if (bits2j > 0) bits2j = celt_max(0, bits2j + trim_offset[j]);
        if (lo > 0) bits1j += offsets[j];
        bits2j += offsets[j];
        if (offsets[j] > 0) skip_start = j;
        bits2j = celt_max(0, bits2j - bits1j);
        bits1[j] = bits1j;
        bits2[j] = bits2j;
    }

    return interp_bits2pulses(
        start, end, skip_start, bits1, bits2, thresh, cap,
        total, balance, skip_rsv, intensity, intensity_rsv,
        dual_stereo, dual_stereo_rsv, pulses, ebits, fine_priority,
        C, LM, ec, encode, prev, signalBandwidth);
}

/* ============================================================================
 * Energy Quantization & Band Normalization (Section 4.3.2)
 * ============================================================================ */

static void compute_band_energies(const float *X, float bandE[2][CELT_NB_EBANDS], int C, int LM, int end) {
    for (int c = 0; c < C; c++) {
        const float *Xc = X + c * CELT_MAX_FRAME_SIZE;
        for (int i = 0; i < end; i++) {
            int b0 = CELT_EBAND5MS[i] << LM;
            int b1 = CELT_EBAND5MS[i + 1] << LM;
            float sum = 1e-27f;
            for (int k = b0; k < b1; k++) {
                sum += Xc[k] * Xc[k];
            }
            bandE[c][i] = sqrtf(sum);
        }
    }
}

static void normalise_bands(const float *freq, float *X, float bandE[2][CELT_NB_EBANDS], int C, int LM, int end) {
    for (int c = 0; c < C; c++) {
        const float *fc = freq + c * CELT_MAX_FRAME_SIZE;
        float *Xc = X + c * CELT_MAX_FRAME_SIZE;
        for (int i = 0; i < end; i++) {
            int b0 = CELT_EBAND5MS[i] << LM;
            int b1 = CELT_EBAND5MS[i + 1] << LM;
            float g = 1.0f / (bandE[c][i] + 1e-27f);
            for (int k = b0; k < b1; k++) {
                Xc[k] = fc[k] * g;
            }
        }
    }
}

static void denormalise_bands(const float *X, float *freq, float oldEBands[2][CELT_NB_EBANDS], int C, int LM, int start, int end) {
    int N = CELT_SHORT_MDCT_SIZE << LM;
    for (int c = 0; c < C; c++) {
        const float *Xc = X + c * CELT_MAX_FRAME_SIZE;
        float *fc = freq + c * CELT_MAX_FRAME_SIZE;
        int bound_start = CELT_EBAND5MS[start] << LM;
        for (int k = 0; k < bound_start; k++) fc[k] = 0.0f;
        for (int i = start; i < end; i++) {
            int b0 = CELT_EBAND5MS[i] << LM;
            int b1 = CELT_EBAND5MS[i + 1] << LM;
            float lg = oldEBands[c][i] + (float)CELT_EMEANS[i] * 0.0625f;
            if (!(lg == lg)) lg = -28.0f; /* NaN guard */
            if (lg > 32.0f) lg = 32.0f; /* RFC 8251 anti-overflow clamp */
            if (lg < -32.0f) lg = -32.0f;
            float g = exp2f(lg);
            for (int k = b0; k < b1; k++) {
                fc[k] = Xc[k] * g;
            }
        }
        int bound_end = CELT_EBAND5MS[end] << LM;
        for (int k = bound_end; k < N; k++) fc[k] = 0.0f;
    }
}

static void quant_coarse_energy(
    int start, int end, float bandLogE[2][CELT_NB_EBANDS],
    float oldEBands[2][CELT_NB_EBANDS], int budget,
    float error[2][CELT_NB_EBANDS], celt_ec_t *enc, int C, int LM, int intra
) {
    float coef = intra ? 0.0f : CELT_PRED_COEF[LM];
    float beta = intra ? CELT_BETA_INTRA : CELT_BETA_COEF[LM];
    const uint8_t *prob_model = CELT_E_PROB_MODEL[LM][intra];
    float prev[2] = { 0.0f, 0.0f };

    for (int i = start; i < end; i++) {
        for (int c = 0; c < C; c++) {
            float x = bandLogE[c][i];
            float oldE = oldEBands[c][i] < -9.0f ? -9.0f : oldEBands[c][i];
            float f = x - coef * oldE - prev[c];
            int qi = (int)floorf(f + 0.5f);
            if (qi < 0 && x < oldE - 1.0f) {
                /* Gentle clamp when dropping rapidly */
            }
            int tell = ec_tell(enc);
            if (budget - tell >= 15) {
                ec_laplace_encode(enc, &qi, (uint32_t)prob_model[2 * i] << 7, (int)prob_model[2 * i + 1] << 6);
            } else if (budget - tell >= 2) {
                qi = celt_clamp(qi, -1, 1);
                int sym = (qi == 0) ? 0 : (qi == -1 ? 1 : 2);
                ec_enc_icdf(enc, sym, CELT_SMALL_ENERGY_ICDF, 2);
            } else if (budget - tell >= 1) {
                qi = celt_clamp(qi, -1, 0);
                ec_enc_bit_logp(enc, -qi, 1);
            } else {
                qi = -1;
            }
            error[c][i] = f - (float)qi;
            if (error[c][i] < -0.5f) error[c][i] = -0.5f;
            if (error[c][i] >  0.5f) error[c][i] =  0.5f;
            float q = (float)qi;
            float tmp = coef * oldE + prev[c] + q;
            if (tmp < -28.0f) tmp = -28.0f;
            oldEBands[c][i] = tmp;
            prev[c] = prev[c] + q - beta * q;
        }
    }
}

static void unquant_coarse_energy(
    int start, int end, float oldEBands[2][CELT_NB_EBANDS],
    int intra, celt_ec_t *dec, int C, int LM, int budget
) {
    float coef = intra ? 0.0f : CELT_PRED_COEF[LM];
    float beta = intra ? CELT_BETA_INTRA : CELT_BETA_COEF[LM];
    const uint8_t *prob_model = CELT_E_PROB_MODEL[LM][intra];
    float prev[2] = { 0.0f, 0.0f };

    for (int i = start; i < end; i++) {
        for (int c = 0; c < C; c++) {
            int qi;
            int tell = ec_tell(dec);
            if (budget - tell >= 15) {
                qi = ec_laplace_decode(dec, (uint32_t)prob_model[2 * i] << 7, (int)prob_model[2 * i + 1] << 6);
            } else if (budget - tell >= 2) {
                int sym = ec_dec_icdf(dec, CELT_SMALL_ENERGY_ICDF, 2);
                qi = (sym == 0) ? 0 : (sym == 1 ? -1 : 1);
            } else if (budget - tell >= 1) {
                qi = -ec_dec_bit_logp(dec, 1);
            } else {
                qi = -1;
            }
            float q = (float)qi;
            float oldE = oldEBands[c][i] < -9.0f ? -9.0f : oldEBands[c][i];
            float tmp = coef * oldE + prev[c] + q;
            if (tmp < -28.0f) tmp = -28.0f;
            oldEBands[c][i] = tmp;
            prev[c] = prev[c] + q - beta * q;
        }
    }
}

static void quant_fine_energy(
    int start, int end, float oldEBands[2][CELT_NB_EBANDS],
    float error[2][CELT_NB_EBANDS], const int *fine_quant, celt_ec_t *enc, int C
) {
    for (int i = start; i < end; i++) {
        if (fine_quant[i] <= 0) continue;
        int frac = 1 << fine_quant[i];
        for (int c = 0; c < C; c++) {
            int q2 = (int)floorf((error[c][i] + 0.5f) * (float)frac);
            q2 = celt_clamp(q2, 0, frac - 1);
            ec_enc_bits(enc, (uint32_t)q2, (unsigned)fine_quant[i]);
            float offset = ((float)q2 + 0.5f) / (float)frac - 0.5f;
            oldEBands[c][i] += offset;
            error[c][i] -= offset;
        }
    }
}

static void unquant_fine_energy(
    int start, int end, float oldEBands[2][CELT_NB_EBANDS],
    const int *fine_quant, celt_ec_t *dec, int C
) {
    for (int i = start; i < end; i++) {
        if (fine_quant[i] <= 0) continue;
        int frac = 1 << fine_quant[i];
        for (int c = 0; c < C; c++) {
            int q2 = (int)ec_dec_bits(dec, (unsigned)fine_quant[i]);
            float offset = ((float)q2 + 0.5f) / (float)frac - 0.5f;
            oldEBands[c][i] += offset;
        }
    }
}

static void quant_energy_finalise(
    int start, int end, float oldEBands[2][CELT_NB_EBANDS],
    float error[2][CELT_NB_EBANDS], const int *fine_quant,
    const int *fine_priority, int bits_left, celt_ec_t *enc, int C
) {
    for (int prio = 0; prio < 2; prio++) {
        for (int i = start; i < end && bits_left >= C; i++) {
            if (fine_quant[i] >= CELT_MAX_FINE_BITS || fine_priority[i] != prio) continue;
            for (int c = 0; c < C; c++) {
                int q2 = error[c][i] < 0.0f ? 0 : 1;
                ec_enc_bits(enc, (uint32_t)q2, 1);
                float offset = ((float)q2 - 0.5f) / (float)(1 << (fine_quant[i] + 1));
                oldEBands[c][i] += offset;
                error[c][i] -= offset;
                bits_left--;
            }
        }
    }
}

static void unquant_energy_finalise(
    int start, int end, float oldEBands[2][CELT_NB_EBANDS],
    const int *fine_quant, const int *fine_priority, int bits_left, celt_ec_t *dec, int C
) {
    for (int prio = 0; prio < 2; prio++) {
        for (int i = start; i < end && bits_left >= C; i++) {
            if (fine_quant[i] >= CELT_MAX_FINE_BITS || fine_priority[i] != prio) continue;
            for (int c = 0; c < C; c++) {
                int q2 = (int)ec_dec_bits(dec, 1);
                float offset = ((float)q2 - 0.5f) / (float)(1 << (fine_quant[i] + 1));
                oldEBands[c][i] += offset;
                bits_left--;
            }
        }
    }
}

/* ============================================================================
 * Band Quantization, Recursive Splitting, Stereo itheta & Folding (Sec 4.3.4)
 * ============================================================================ */

typedef struct {
    int encode;
    int i;
    int intensity;
    int spread;
    int tf_change;
    celt_ec_t *ec;
    int remaining_bits;
    int bandE_valid;
    uint32_t seed;
    int theta_round;
    int disable_inv;
    int avoid_split_noise;
} band_ctx_t;

static inline uint32_t celt_lcg_rand(uint32_t seed) {
    return 1664525U * seed + 1013904223U;
}

static int32_t bitexact_cos(int32_t x) {
    int32_t tmp = (4096 + x * x) >> 13;
    int32_t x2 = tmp;
    x2 = (32767 - x2) + celt_frac_mul16(x2, -7651 + celt_frac_mul16(x2, 8277 + celt_frac_mul16(-626, x2)));
    return 1 + x2;
}

static int32_t bitexact_log2tan(int32_t isin, int32_t icos) {
    int32_t lc = celt_clamp(ec_ilog((uint32_t)icos), 1, 15);
    int32_t ls = celt_clamp(ec_ilog((uint32_t)isin), 1, 15);
    icos <<= (15 - lc);
    isin <<= (15 - ls);
    return (ls - lc) * (1 << 11)
        + celt_frac_mul16(isin, celt_frac_mul16(isin, -2597) + 7932)
        - celt_frac_mul16(icos, celt_frac_mul16(icos, -2597) + 7932);
}

static int compute_qn(int N, int b, int offset, int pulse_cap, int stereo) {
    int N2 = 2 * N - 1;
    if (stereo && N == 2) N2--;
    int qb = (b + N2 * offset) / N2;
    qb = celt_min(b - pulse_cap - (4 << CELT_BITRES), qb);
    qb = celt_min(8 << CELT_BITRES, qb);
    if (qb < (1 << (CELT_BITRES - 1))) {
        return 1;
    }
    int qn = CELT_EXP2_TABLE8[qb & 7] >> (14 - (qb >> 3));
    qn = ((qn + 1) >> 1) << 1;
    return qn;
}

static void renormalise_vector(float *X, int N, float gain) {
    float E = 1e-15f;
    for (int i = 0; i < N; i++) E += X[i] * X[i];
    float g = gain / sqrtf(E);
    for (int i = 0; i < N; i++) X[i] *= g;
}

static int stereo_itheta(const float *X, const float *Y, int stereo, int N) {
    float emid = 1e-15f;
    float eside = 1e-15f;
    if (stereo) {
        for (int i = 0; i < N; i++) {
            float m = X[i] + Y[i];
            float s = X[i] - Y[i];
            emid += m * m;
            eside += s * s;
        }
    } else {
        for (int i = 0; i < N; i++) {
            emid += X[i] * X[i];
            eside += Y[i] * Y[i];
        }
    }
    float mid = sqrtf(emid);
    float side = sqrtf(eside);
    int itheta = (int)floorf(0.5f + 16384.0f * (2.0f / (float)M_PI) * atan2f(side, mid));
    return celt_clamp(itheta, 0, 16384);
}

static void stereo_split(float *X, float *Y, int N) {
    for (int j = 0; j < N; j++) {
        float r = 0.70710678118654752f * X[j];
        float l = 0.70710678118654752f * Y[j];
        X[j] = l + r;
        Y[j] = l - r;
    }
}

static void stereo_merge(float *X, float *Y, float mid, int N) {
    float xp = 0.0f, side = 0.0f;
    for (int j = 0; j < N; j++) {
        xp += X[j] * Y[j];
        side += Y[j] * Y[j];
    }
    xp *= mid;
    float mid2 = mid * mid;
    float El = mid2 + side - 2.0f * xp;
    float Er = mid2 + side + 2.0f * xp;
    if (Er < 6e-4f || El < 6e-4f) {
        memcpy(Y, X, sizeof(float) * (size_t)N);
        return;
    }
    float lgain = 1.0f / sqrtf(El);
    float rgain = 1.0f / sqrtf(Er);
    for (int j = 0; j < N; j++) {
        float l = mid * X[j];
        float r = Y[j];
        X[j] = lgain * (l - r);
        Y[j] = rgain * (l + r);
    }
}

typedef struct {
    int itheta;
    int qalloc;
    int delta;
    int inv;
    int imid;
    int iside;
} split_ctx_t;

static void compute_theta(
    band_ctx_t *ctx, split_ctx_t *sctx, float *X, float *Y,
    int N, int *b, int B, int B0, int LM, int stereo, int *fill
) {
    int encode = ctx->encode;
    celt_ec_t *ec = ctx->ec;
    int i = ctx->i;
    int pulse_cap = CELT_LOGN[i] + LM * (1 << CELT_BITRES);
    int offset = (pulse_cap >> 1) - (stereo && N == 2 ? CELT_QTHETA_OFFSET_2P : CELT_QTHETA_OFFSET);
    int qn = compute_qn(N, *b, offset, pulse_cap, stereo);
    int tell = (int)ec_tell_frac(ec);

    int itheta = 0;
    if (encode) {
        itheta = stereo_itheta(X, Y, stereo, N);
    }

    int inv = 0;
    if (qn != 1) {
        if (encode) {
            itheta = (itheta * qn + 8192) >> 14;
            if (!stereo && ctx->avoid_split_noise && itheta > 0 && itheta < qn) {
                /* Keep split clean */
            }
        }
        /* RFC 6716 Section 4.3.4.1: Step PDF (p0=3) when stereo && N > 2, uniform when B0 > 1 or stereo, triangular otherwise. */
        if (stereo && N > 2) {
            int p0 = 3;
            int x = itheta;
            int x0 = qn / 2;
            int ft = p0 * (x0 + 1) + x0;
            if (encode) {
                ec_encode(ec,
                    (uint32_t)(x <= x0 ? p0 * x : (x - 1 - x0) + (x0 + 1) * p0),
                    (uint32_t)(x <= x0 ? p0 * (x + 1) : (x - x0) + (x0 + 1) * p0),
                    (uint32_t)ft);
            } else {
                int fs = (int)ec_decode(ec, (uint32_t)ft);
                if (fs < (x0 + 1) * p0) x = fs / p0;
                else x = x0 + 1 + (fs - (x0 + 1) * p0);
                ec_dec_update(ec,
                    (uint32_t)(x <= x0 ? p0 * x : (x - 1 - x0) + (x0 + 1) * p0),
                    (uint32_t)(x <= x0 ? p0 * (x + 1) : (x - x0) + (x0 + 1) * p0),
                    (uint32_t)ft);
                itheta = x;
            }
        } else if (B0 > 1 || stereo) {
            if (encode) ec_enc_uint(ec, (uint32_t)itheta, (uint32_t)(qn + 1));
            else itheta = (int)ec_dec_uint(ec, (uint32_t)(qn + 1));
        } else {
            int fs = 1, fl = 0;
            int ft = ((qn >> 1) + 1) * ((qn >> 1) + 1);
            if (encode) {
                if (itheta <= (qn >> 1)) {
                    fs = itheta + 1;
                    fl = (itheta * (itheta + 1)) >> 1;
                } else {
                    fs = qn + 1 - itheta;
                    fl = ft - (((qn + 1 - itheta) * (qn + 2 - itheta)) >> 1);
                }
                ec_encode(ec, (uint32_t)fl, (uint32_t)(fl + fs), (uint32_t)ft);
            } else {
                int fm = (int)ec_decode(ec, (uint32_t)ft);
                if (fm < (((qn >> 1) * ((qn >> 1) + 1)) >> 1)) {
                    itheta = ((int)celt_isqrt32((uint32_t)(8 * fm + 1)) - 1) >> 1;
                    fs = itheta + 1;
                    fl = (itheta * (itheta + 1)) >> 1;
                } else {
                    itheta = (2 * (qn + 1) - (int)celt_isqrt32((uint32_t)(8 * (ft - 1 - fm) + 1))) >> 1;
                    fs = qn + 1 - itheta;
                    fl = ft - (((qn + 1 - itheta) * (qn + 2 - itheta)) >> 1);
                }
                ec_dec_update(ec, (uint32_t)fl, (uint32_t)(fl + fs), (uint32_t)ft);
            }
        }
        itheta = (itheta * 16384) / qn;
        if (encode && stereo) {
            if (itheta == 0) {
                /* Intensity stereo for this band: convert to Mid only */
                for (int j = 0; j < N; j++) {
                    X[j] = 0.70710678118654752f * (X[j] + Y[j]);
                }
                renormalise_vector(X, N, 1.0f);
            } else {
                stereo_split(X, Y, N);
            }
        }
    } else if (stereo) {
        if (encode) {
            inv = (itheta > 8192 && !ctx->disable_inv) ? 1 : 0;
            if (inv) {
                for (int j = 0; j < N; j++) Y[j] = -Y[j];
            }
            for (int j = 0; j < N; j++) {
                X[j] = 0.70710678118654752f * (X[j] + Y[j]);
            }
            renormalise_vector(X, N, 1.0f);
        }
        if (*b > (2 << CELT_BITRES) && ctx->remaining_bits > (2 << CELT_BITRES)) {
            if (encode) ec_enc_bit_logp(ec, inv, 2);
            else inv = ec_dec_bit_logp(ec, 2);
        } else {
            inv = 0;
        }
        itheta = 0;
    }

    int qalloc = (int)ec_tell_frac(ec) - tell;
    *b -= qalloc;

    int imid, iside, delta;
    if (itheta == 0) {
        imid = 32767;
        iside = 0;
        *fill &= (1 << B) - 1;
        delta = -16384;
    } else if (itheta == 16384) {
        imid = 0;
        iside = 32767;
        *fill &= ((1 << B) - 1) << B;
        delta = 16384;
    } else {
        imid = bitexact_cos(itheta);
        iside = bitexact_cos(16384 - itheta);
        delta = celt_frac_mul16((N - 1) << 7, bitexact_log2tan(iside, imid));
    }

    sctx->inv = inv;
    sctx->imid = imid;
    sctx->iside = iside;
    sctx->delta = delta;
    sctx->itheta = itheta;
    sctx->qalloc = qalloc;
}

static uint32_t quant_band_n1(band_ctx_t *ctx, float *X, float *Y, int b, float *lowband_out) {
    int stereo = (Y != NULL);
    float *x = X;
    for (int c = 0; c < (stereo ? 2 : 1); c++) {
        int sign = 0;
        if (ctx->remaining_bits >= (1 << CELT_BITRES)) {
            if (ctx->encode) {
                sign = x[0] < 0.0f ? 1 : 0;
                ec_enc_bits(ctx->ec, (uint32_t)sign, 1);
            } else {
                sign = (int)ec_dec_bits(ctx->ec, 1);
            }
            ctx->remaining_bits -= 1 << CELT_BITRES;
            b -= 1 << CELT_BITRES;
        }
        x[0] = sign ? -1.0f : 1.0f;
        x = Y;
    }
    if (lowband_out) lowband_out[0] = X[0];
    (void)b;
    return 1U;
}

static uint32_t quant_partition(
    band_ctx_t *ctx, float *X, int N, int b, int B,
    float *lowband, int LM, float gain, int fill
);

static void deinterleave_hadamard(float *X, int N0, int stride, int hadamard) {
    static const int ordery_table[30] = {
        1, 0,
        3, 0, 2, 1,
        7, 0, 4, 3, 6, 1, 5, 2,
        15, 0, 8, 7, 12, 3, 11, 4, 14, 1, 9, 6, 13, 2, 10, 5
    };
    float tmp[256];
    int N = N0 * stride;
    if (hadamard && stride >= 2 && stride <= 16) {
        const int *ordery = ordery_table + stride - 2;
        for (int i = 0; i < stride; i++) {
            for (int j = 0; j < N0; j++) {
                tmp[ordery[i] * N0 + j] = X[j * stride + i];
            }
        }
    } else {
        for (int i = 0; i < stride; i++) {
            for (int j = 0; j < N0; j++) {
                tmp[i * N0 + j] = X[j * stride + i];
            }
        }
    }
    memcpy(X, tmp, sizeof(float) * (size_t)N);
}

static void interleave_hadamard(float *X, int N0, int stride, int hadamard) {
    static const int ordery_table[30] = {
        1, 0,
        3, 0, 2, 1,
        7, 0, 4, 3, 6, 1, 5, 2,
        15, 0, 8, 7, 12, 3, 11, 4, 14, 1, 9, 6, 13, 2, 10, 5
    };
    float tmp[256];
    int N = N0 * stride;
    if (hadamard && stride >= 2 && stride <= 16) {
        const int *ordery = ordery_table + stride - 2;
        for (int i = 0; i < stride; i++) {
            for (int j = 0; j < N0; j++) {
                tmp[j * stride + i] = X[ordery[i] * N0 + j];
            }
        }
    } else {
        for (int i = 0; i < stride; i++) {
            for (int j = 0; j < N0; j++) {
                tmp[j * stride + i] = X[i * N0 + j];
            }
        }
    }
    memcpy(X, tmp, sizeof(float) * (size_t)N);
}

static uint32_t quant_band(
    band_ctx_t *ctx, float *X, int N, int b, int B,
    float *lowband, int LM, float *lowband_out, float gain,
    float *lowband_scratch, int fill
) {
    int N0 = N;
    int N_B = N / B;
    int B0 = B;
    int time_divide = 0;
    int recombine = 0;
    int longBlocks = (B0 == 1);
    int tf_change = ctx->tf_change;
    uint32_t cm = 0U;

    if (N == 1) {
        return quant_band_n1(ctx, X, NULL, b, lowband_out);
    }

    if (tf_change > 0) recombine = tf_change;

    /* Scratch copy if folding from lowband and TF transforms will mutate it */
    if (lowband_scratch && lowband && (recombine || ((N_B & 1) == 0 && tf_change < 0) || B0 > 1)) {
        memcpy(lowband_scratch, lowband, sizeof(float) * (size_t)N);
        lowband = lowband_scratch;
    }

    for (int k = 0; k < recombine; k++) {
        static const uint8_t bit_interleave[16] = {
            0, 1, 1, 1, 2, 3, 3, 3, 2, 3, 3, 3, 2, 3, 3, 3
        };
        if (ctx->encode) haar1(X, N >> k, 1 << k);
        if (lowband) haar1(lowband, N >> k, 1 << k);
        fill = bit_interleave[fill & 0xF] | (bit_interleave[(fill >> 4) & 0xF] << 2);
    }
    B >>= recombine;
    N_B <<= recombine;

    while ((N_B & 1) == 0 && tf_change < 0) {
        if (ctx->encode) haar1(X, N_B, B);
        if (lowband) haar1(lowband, N_B, B);
        fill |= fill << B;
        B <<= 1;
        N_B >>= 1;
        time_divide++;
        tf_change++;
    }
    B0 = B;
    int N_B0 = N_B;
    int B_dh = B0 << recombine;
    int N_dh = N_B0 >> recombine;

    if (B0 > 1) {
        if (ctx->encode) deinterleave_hadamard(X, N_dh, B_dh, longBlocks);
        if (lowband) deinterleave_hadamard(lowband, N_dh, B_dh, longBlocks);
    }

    cm = quant_partition(ctx, X, N, b, B, lowband, LM, gain, fill);

    if (B0 > 1) {
        interleave_hadamard(X, N_dh, B_dh, longBlocks);
    }

    /* Undo TF transforms on reconstructed output */
    B = B0;
    N_B = N_B0;
    for (int k = 0; k < time_divide; k++) {
        B >>= 1;
        N_B <<= 1;
        cm |= cm >> B;
        haar1(X, N_B, B);
    }
    for (int k = recombine - 1; k >= 0; k--) {
        static const uint8_t bit_deinterleave[16] = {
            0x00, 0x03, 0x0C, 0x0F, 0x30, 0x33, 0x3C, 0x3F,
            0xC0, 0xC3, 0xCC, 0xCF, 0xF0, 0xF3, 0xFC, 0xFF
        };
        cm = bit_deinterleave[cm & 0xF];
        haar1(X, N0 >> k, 1 << k);
    }
    B <<= recombine;

    if (lowband_out) {
        float sc = sqrtf((float)N0);
        for (int j = 0; j < N0; j++) lowband_out[j] = sc * X[j];
    }
    cm &= (1U << B) - 1U;
    return cm;
}

static uint32_t quant_partition(
    band_ctx_t *ctx, float *X, int N, int b, int B,
    float *lowband, int LM, float gain, int fill
) {
    int cidx = (LM + 1) * CELT_NB_EBANDS + ctx->i;
    const uint8_t *cache = (cidx >= 0 && g_celt_tables.cache_index[cidx] >= 0)
        ? (g_celt_tables.cache_bits + g_celt_tables.cache_index[cidx])
        : NULL;
    int max_cache_bits = cache ? (int)cache[cache[0]] : 0;

    /* Split if LM != -1, N > 2, and bit budget exceeds single-vector PVQ capacity + 12/8 bits */
    if (LM != -1 && b > max_cache_bits + 12 && N > 2 && !(N & 1)) {
        N >>= 1;
        LM--;
        if (B == 1) fill = (fill & 1) | (fill << 1);
        int B0 = B;
        B = (B + 1) >> 1;

        split_ctx_t sctx;
        compute_theta(ctx, &sctx, X, X + N, N, &b, B, B0, LM, 0, &fill);

        float mid = (float)sctx.imid / 32768.0f;
        float side = (float)sctx.iside / 32768.0f;
        int delta = sctx.delta;
        /* RFC 6716 Section 4.3.4.1: Pre-echo & forward-masking delta adjustment for multi-block splits */
        if (B0 > 1 && (sctx.itheta & 0x3FFF)) {
            if (sctx.itheta > 8192) {
                delta -= delta >> (4 - LM);
            } else {
                delta = celt_min(0, delta + ((N << CELT_BITRES) >> (5 - LM)));
            }
        }
        int mbits = celt_clamp((b - delta) / 2, 0, b);
        int sbits = b - mbits;
        ctx->remaining_bits -= sctx.qalloc;

        int rebalance = ctx->remaining_bits;
        float *Y = X + N;
        float *next_lowband2 = lowband ? (lowband + N) : NULL;
        uint32_t cm = 0U;

        /* RFC 6716 Section 4.3.4.1 quant_partition: code larger-budget half first (mbits >= sbits -> X first, else Y first) */
        if (mbits >= sbits) {
            cm = quant_partition(ctx, X, N, mbits, B, lowband, LM, gain * mid, fill);
            rebalance = mbits - (rebalance - ctx->remaining_bits);
            if (rebalance > (3 << CELT_BITRES) && sctx.itheta != 0) sbits += rebalance - (3 << CELT_BITRES);
            cm |= quant_partition(ctx, Y, N, sbits, B, next_lowband2, LM, gain * side, fill >> B) << (B0 >> 1);
        } else {
            cm = quant_partition(ctx, Y, N, sbits, B, next_lowband2, LM, gain * side, fill >> B) << (B0 >> 1);
            rebalance = sbits - (rebalance - ctx->remaining_bits);
            if (rebalance > (3 << CELT_BITRES) && sctx.itheta != 16384) mbits += rebalance - (3 << CELT_BITRES);
            cm |= quant_partition(ctx, X, N, mbits, B, lowband, LM, gain * mid, fill);
        }
        return cm;
    }

    int q = bits2pulses(ctx->i, LM, b);
    int curr_bits = pulses2bits(ctx->i, LM, q);
    ctx->remaining_bits -= curr_bits;
    while (ctx->remaining_bits < 0 && q > 0) {
        ctx->remaining_bits += curr_bits;
        q--;
        curr_bits = pulses2bits(ctx->i, LM, q);
        ctx->remaining_bits -= curr_bits;
    }

    if (q != 0) {
        int K = celt_get_pulses(q);
        if (ctx->encode) {
            return alg_quant(X, N, K, ctx->spread, B, ctx->ec, gain);
        } else {
            return alg_unquant(X, N, K, ctx->spread, B, ctx->ec, gain);
        }
    }

    /* Zero pulses: spectral band folding from lowband, or pseudo-random noise fill */
    int cm_mask = (1 << B) - 1;
    if (!lowband || (fill & cm_mask) == 0) {
        /* Pseudo-random noise fill */
        uint32_t seed = ctx->seed;
        for (int j = 0; j < N; j++) {
            seed = celt_lcg_rand(seed);
            X[j] = (float)celt_asr32((int32_t)seed, 20);
        }
        ctx->seed = seed;
        renormalise_vector(X, N, gain);
        return 0U;
    }

    /* Fold from lowband, filling any collapsed sub-blocks cleanly */
    int N_B = N / B;
    float E = 1e-15f;
    uint32_t cm = 0U;
    for (int k = 0; k < B; k++) {
        if (fill & (1 << k)) {
            for (int j = 0; j < N_B; j++) {
                X[k * N_B + j] = lowband[k * N_B + j];
                E += X[k * N_B + j] * X[k * N_B + j];
            }
            cm |= (1U << k);
        } else {
            uint32_t seed = ctx->seed;
            for (int j = 0; j < N_B; j++) {
                seed = celt_lcg_rand(seed);
                X[k * N_B + j] = (float)celt_asr32((int32_t)seed, 20) * 1e-4f;
                E += X[k * N_B + j] * X[k * N_B + j];
            }
            ctx->seed = seed;
        }
    }
    float g = gain / sqrtf(E);
    for (int j = 0; j < N; j++) X[j] *= g;
    return cm;
}

static uint32_t quant_band_stereo(
    band_ctx_t *ctx, float *X, float *Y, int N, int b, int B,
    float *lowband, int LM, float *lowband_out, float *lowband_scratch, int fill
) {
    if (N == 1) {
        return quant_band_n1(ctx, X, Y, b, lowband_out);
    }

    int orig_fill = fill;
    split_ctx_t sctx;
    compute_theta(ctx, &sctx, X, Y, N, &b, B, B, LM, 1, &fill);

    float mid = (float)sctx.imid / 32768.0f;
    float side = (float)sctx.iside / 32768.0f;
    ctx->remaining_bits -= sctx.qalloc;

    /* Special two-phase stereo for N == 2 */
    if (N == 2) {
        int mbits = b;
        int sbits = 0;
        if (sctx.itheta != 0 && sctx.itheta != 16384) sbits = 1 << CELT_BITRES;
        mbits -= sbits;
        int c = (sctx.itheta > 8192) ? 1 : 0;
        ctx->remaining_bits -= sbits;

        float *x2 = c ? Y : X;
        float *y2 = c ? X : Y;
        int sign = 0;
        if (sbits) {
            if (ctx->encode) {
                sign = (x2[0] * y2[1] - x2[1] * y2[0] < 0.0f) ? 1 : 0;
                ec_enc_bits(ctx->ec, (uint32_t)sign, 1);
            } else {
                sign = (int)ec_dec_bits(ctx->ec, 1);
            }
        }
        sign = 1 - 2 * sign;
        uint32_t cm = quant_band(ctx, x2, N, mbits, B, lowband, LM, lowband_out, 1.0f, lowband_scratch, orig_fill);
        y2[0] = -(float)sign * x2[1];
        y2[1] =  (float)sign * x2[0];
        if (c == 0) {
            for (int j = 0; j < 2; j++) {
                float l = mid * X[j];
                float r = side * Y[j];
                X[j] = l - r;
                Y[j] = l + r;
            }
        } else {
            for (int j = 0; j < 2; j++) {
                float l = mid * X[j];
                float r = side * Y[j];
                X[j] = l - r;
                Y[j] = l + r;
            }
        }
        if (sctx.inv) {
            for (int j = 0; j < N; j++) Y[j] = -Y[j];
        }
        return cm;
    }

    int mbits = celt_clamp((b - sctx.delta) / 2, 0, b);
    int sbits = b - mbits;
    int rebalance = ctx->remaining_bits;
    uint32_t cm;

    if (sctx.itheta == 0) {
        /* Intensity / Mid-only */
        cm = quant_band(ctx, X, N, b, B, lowband, LM, lowband_out, 1.0f, lowband_scratch, orig_fill);
        memcpy(Y, X, sizeof(float) * (size_t)N);
        if (sctx.inv) {
            for (int j = 0; j < N; j++) Y[j] = -Y[j];
        }
        return cm;
    }

    /* RFC 6716 Section 4.3.4.3 quant_band_stereo: code larger-budget component first (mbits >= sbits -> X first, else Y first). */
    if (sctx.itheta == 16384) {
        cm = quant_band(ctx, Y, N, b, B, lowband, LM, lowband_out, 1.0f, lowband_scratch, orig_fill);
        for (int j = 0; j < N; j++) {
            float s = Y[j];
            X[j] = -s;
            Y[j] =  s;
        }
        if (sctx.inv) {
            for (int j = 0; j < N; j++) Y[j] = -Y[j];
        }
        return cm;
    }

    if (mbits >= sbits) {
        cm = quant_band(ctx, X, N, mbits, B, lowband, LM, lowband_out, 1.0f, lowband_scratch, orig_fill);
        rebalance = mbits - (rebalance - ctx->remaining_bits);
        if (rebalance > (3 << CELT_BITRES) && sctx.itheta != 0) sbits += rebalance - (3 << CELT_BITRES);
        cm |= quant_band(ctx, Y, N, sbits, B, NULL, LM, NULL, side, NULL, orig_fill);
    } else {
        cm = quant_band(ctx, Y, N, sbits, B, NULL, LM, NULL, side, NULL, orig_fill);
        rebalance = sbits - (rebalance - ctx->remaining_bits);
        if (rebalance > (3 << CELT_BITRES) && sctx.itheta != 16384) mbits += rebalance - (3 << CELT_BITRES);
        cm |= quant_band(ctx, X, N, mbits, B, lowband, LM, lowband_out, 1.0f, lowband_scratch, orig_fill);
    }

    stereo_merge(X, Y, mid, N);
    if (sctx.inv) {
        for (int j = 0; j < N; j++) Y[j] = -Y[j];
    }
    return cm;
}

static void quant_all_bands(
    int encode, int start, int end,
    float *X, float *Y, uint8_t *collapse_masks,
    const int *pulses, int shortBlocks, int spread,
    int dual_stereo, int intensity, const int *tf_res,
    int total_bits, int balance, celt_ec_t *ec, int LM, int codedBands,
    uint32_t *seed
) {
    int M = 1 << LM;
    int B = shortBlocks ? M : 1;
    float norm[2 * CELT_MAX_FRAME_SIZE];
    float lowband_scratch[256];
    memset(norm, 0, sizeof(norm));

    int norm_offset = CELT_EBAND5MS[start] << LM;
    int lowband_offset = 0;
    int update_lowband = 1;
    int C = Y ? 2 : 1;

    band_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.encode = encode;
    ctx.intensity = intensity;
    ctx.spread = spread;
    ctx.ec = ec;
    ctx.seed = *seed;

    for (int i = start; i < end; i++) {
        int b0 = CELT_EBAND5MS[i] << LM;
        int N = (CELT_EBAND5MS[i + 1] - CELT_EBAND5MS[i]) << LM;
        int tell = (int)ec_tell_frac(ec);

        if (i != start) {
            balance -= tell;
        }
        int remaining_bits = total_bits - tell - 1;
        ctx.remaining_bits = remaining_bits;
        ctx.i = i;
        ctx.tf_change = tf_res[i];

        int b;
        if (i <= codedBands - 1) {
            int curr_balance = balance / celt_min(3, codedBands - i);
            b = celt_clamp(pulses[i] + curr_balance, 0, celt_min(16383, remaining_bits + 1));
        } else {
            b = 0;
        }

        int effective_lowband = -1;
        if (b0 - norm_offset >= N && (update_lowband || lowband_offset == 0)) {
            lowband_offset = i;
        }
        if (lowband_offset != 0 && (spread != CELT_SPREAD_AGGRESSIVE || B <= 1 || ctx.tf_change < 0)) {
            effective_lowband = celt_max(0, (CELT_EBAND5MS[lowband_offset] << LM) - norm_offset - N);
        }

        /* Compute fold collapse mask */
        int x_cm = (1 << B) - 1;
        int y_cm = (1 << B) - 1;
        if (effective_lowband >= 0) {
            int fold_start = lowband_offset;
            while (fold_start > start && (CELT_EBAND5MS[fold_start - 1] << LM) > (CELT_EBAND5MS[lowband_offset] << LM) - N) {
                fold_start--;
            }
            int fold_end = lowband_offset;
            while (fold_end < i && (CELT_EBAND5MS[fold_end] << LM) < (CELT_EBAND5MS[fold_start] << LM) + N) {
                fold_end++;
            }
            x_cm = 0;
            y_cm = 0;
            for (int f = fold_start; f < fold_end; f++) {
                x_cm |= collapse_masks[f * C + 0];
                if (C == 2) y_cm |= collapse_masks[f * C + 1];
            }
        }

        int last = (i == end - 1);
        float *x_band = X + b0;
        float *y_band = Y ? (Y + b0) : NULL;
        float *lowband = (effective_lowband >= 0) ? (norm + effective_lowband) : NULL;
        float *lowband_out = last ? NULL : (norm + b0 - norm_offset);
        float *y_lowband = (C == 2 && effective_lowband >= 0) ? (norm + CELT_MAX_FRAME_SIZE + effective_lowband) : NULL;
        float *y_lowband_out = (C == 2 && !last) ? (norm + CELT_MAX_FRAME_SIZE + b0 - norm_offset) : NULL;

        if (dual_stereo && i == intensity) {
            dual_stereo = 0;
            if (!last) {
                for (int j = 0; j < b0 - norm_offset; j++) {
                    norm[j] = 0.5f * (norm[j] + norm[CELT_MAX_FRAME_SIZE + j]);
                }
            }
        }

        if (dual_stereo) {
            uint32_t cm1 = quant_band(&ctx, x_band, N, b / 2, B, lowband, LM, lowband_out, 1.0f, lowband_scratch, x_cm);
            uint32_t cm2 = quant_band(&ctx, y_band, N, b / 2, B, y_lowband, LM, y_lowband_out, 1.0f, lowband_scratch, y_cm);
            collapse_masks[i * C + 0] = (uint8_t)cm1;
            collapse_masks[i * C + 1] = (uint8_t)cm2;
        } else {
            uint32_t cm;
            if (C == 1) {
                cm = quant_band(&ctx, x_band, N, b, B, lowband, LM, lowband_out, 1.0f, lowband_scratch, x_cm);
                collapse_masks[i] = (uint8_t)cm;
            } else {
                if (i >= intensity) {
                    /* Intensity stereo above cutoff */
                    int inv = 0;
                    if (encode) {
                        float dot = 0.0f;
                        for (int j = 0; j < N; j++) dot += x_band[j] * y_band[j];
                        inv = (dot < 0.0f) ? 1 : 0;
                        if (inv) {
                            for (int j = 0; j < N; j++) y_band[j] = -y_band[j];
                        }
                        for (int j = 0; j < N; j++) x_band[j] = 0.70710678118654752f * (x_band[j] + y_band[j]);
                        renormalise_vector(x_band, N, 1.0f);
                    }
                    if (b > (2 << CELT_BITRES) && ctx.remaining_bits > (2 << CELT_BITRES)) {
                        int tell_inv = (int)ec_tell_frac(ec);
                        if (encode) ec_enc_bit_logp(ec, inv, 2);
                        else inv = ec_dec_bit_logp(ec, 2);
                        int inv_cost = (int)ec_tell_frac(ec) - tell_inv;
                        b -= inv_cost;
                        ctx.remaining_bits -= inv_cost;
                    } else {
                        inv = 0;
                    }
                    cm = quant_band(&ctx, x_band, N, b, B, lowband, LM, lowband_out, 1.0f, lowband_scratch, x_cm | y_cm);
                    for (int j = 0; j < N; j++) y_band[j] = inv ? -x_band[j] : x_band[j];
                } else {
                    cm = quant_band_stereo(&ctx, x_band, y_band, N, b, B, lowband, LM, lowband_out, lowband_scratch, x_cm | y_cm);
                }
                collapse_masks[i * 2 + 0] = (uint8_t)cm;
                collapse_masks[i * 2 + 1] = (uint8_t)cm;
            }
        }

        balance += pulses[i] + tell;
        update_lowband = (b > (N << CELT_BITRES)) ? 1 : 0;
    }
    *seed = ctx.seed;
}

static void anti_collapse(
    float *X, const uint8_t *collapse_masks, int LM, int C, int start, int end,
    float logE[2][CELT_NB_EBANDS], float prev1logE[2][CELT_NB_EBANDS],
    float prev2logE[2][CELT_NB_EBANDS], const int *pulses, uint32_t seed
) {
    int M = 1 << LM;
    for (int i = start; i < end; i++) {
        int N0 = CELT_EBAND5MS[i + 1] - CELT_EBAND5MS[i];
        int depth = (1 + pulses[i]) / (N0 << LM);
        float thresh = 0.5f * exp2f(-0.125f * (float)depth);
        float sqrt_1 = 1.0f / sqrtf((float)(N0 << LM));
        for (int c = 0; c < C; c++) {
            float *Xc = X + c * CELT_MAX_FRAME_SIZE + (CELT_EBAND5MS[i] << LM);
            float prev1 = prev1logE[c][i];
            float prev2 = prev2logE[c][i];
            if (C == 1) {
                /* Single channel */
            }
            float Ediff = logE[c][i] - (prev1 < prev2 ? prev1 : prev2);
            if (Ediff < 0.0f) Ediff = 0.0f;
            float r = 2.0f * exp2f(-Ediff);
            if (LM == 3) r *= 1.41421356f;
            if (r > thresh) r = thresh;
            r *= sqrt_1;
            int renormalize = 0;
            for (int k = 0; k < M; k++) {
                if (!(collapse_masks[i * C + c] & (1U << k))) {
                    for (int j = 0; j < N0; j++) {
                        seed = celt_lcg_rand(seed);
                        Xc[(j << LM) + k] = (seed & 0x8000U) ? r : -r;
                    }
                    renormalize = 1;
                }
            }
            if (renormalize) {
                renormalise_vector(Xc, N0 << LM, 1.0f);
            }
        }
    }
}

/* ============================================================================
 * TF Coding & Decoding (RFC 6716 Section 4.3.2.2)
 * ============================================================================ */

static void tf_encode(int start, int end, int isTransient, int *tf_res, int LM, int tf_select, celt_ec_t *enc) {
    int curr = 0;
    int tf_changed = 0;
    int budget = (int)enc->storage * 8;
    int tell = ec_tell(enc);
    int tf_select_rsv = (LM > 0 && tell + 1 <= budget) ? 1 : 0;
    budget -= tf_select_rsv;

    for (int i = start; i < end; i++) {
        int logp = (i == start) ? (isTransient ? 2 : 4) : (isTransient ? 4 : 5);
        if (ec_tell(enc) + logp <= budget) {
            ec_enc_bit_logp(enc, tf_res[i] ^ curr, (unsigned)logp);
            curr = tf_res[i];
            tf_changed |= curr;
        } else {
            tf_res[i] = curr;
        }
    }
    if (tf_select_rsv &&
        CELT_TF_SELECT_TABLE[LM][4 * isTransient + 0 + tf_changed] !=
        CELT_TF_SELECT_TABLE[LM][4 * isTransient + 2 + tf_changed]) {
        ec_enc_bit_logp(enc, tf_select, 1);
    } else {
        tf_select = 0;
    }
    for (int i = start; i < end; i++) {
        tf_res[i] = CELT_TF_SELECT_TABLE[LM][4 * isTransient + 2 * tf_select + tf_res[i]];
    }
}

static void tf_decode(int start, int end, int isTransient, int *tf_res, int LM, celt_ec_t *dec) {
    int curr = 0;
    int tf_changed = 0;
    int budget = (int)dec->storage * 8;
    int tell = ec_tell(dec);
    int tf_select_rsv = (LM > 0 && tell + 1 <= budget) ? 1 : 0;
    budget -= tf_select_rsv;

    for (int i = start; i < end; i++) {
        int logp = (i == start) ? (isTransient ? 2 : 4) : (isTransient ? 4 : 5);
        if (ec_tell(dec) + logp <= budget) {
            curr ^= ec_dec_bit_logp(dec, (unsigned)logp);
            tf_changed |= curr;
        }
        tf_res[i] = curr;
    }
    int tf_select = 0;
    if (tf_select_rsv &&
        CELT_TF_SELECT_TABLE[LM][4 * isTransient + 0 + tf_changed] !=
        CELT_TF_SELECT_TABLE[LM][4 * isTransient + 2 + tf_changed]) {
        tf_select = ec_dec_bit_logp(dec, 1);
    }
    for (int i = start; i < end; i++) {
        tf_res[i] = CELT_TF_SELECT_TABLE[LM][4 * isTransient + 2 * tf_select + tf_res[i]];
    }
}

/* ============================================================================
 * Encoder & Decoder Structs and Core Frame Processing
 * ============================================================================ */

struct ocriscv_opus_encoder {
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

struct ocriscv_opus_decoder {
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

int ocriscv_opus_get_version(void) {
    return OCRISCV_OPUS_VERSION;
}

ocriscv_opus_encoder_t *ocriscv_opus_encoder_create(int sample_rate, int channels, int bitrate_bps) {
    if (sample_rate != OCRISCV_OPUS_SAMPLE_RATE ||
        channels < OCRISCV_OPUS_MIN_CHANNELS || channels > OCRISCV_OPUS_MAX_CHANNELS) {
        return NULL;
    }
    init_celt_tables();
    ocriscv_opus_encoder_t *enc = (ocriscv_opus_encoder_t *)calloc(1, sizeof(*enc));
    if (!enc) return NULL;
    enc->sample_rate = sample_rate;
    enc->channels = channels;
    if (bitrate_bps <= 0) bitrate_bps = OCRISCV_OPUS_DEFAULT_BITRATE;
    enc->bitrate_bps = celt_clamp(bitrate_bps, OCRISCV_OPUS_MIN_BITRATE_BPS, OCRISCV_OPUS_MAX_BITRATE_BPS);
    ocriscv_opus_encoder_reset(enc);
    return enc;
}

void ocriscv_opus_encoder_destroy(ocriscv_opus_encoder_t *enc) {
    free(enc);
}

void ocriscv_opus_encoder_reset(ocriscv_opus_encoder_t *enc) {
    if (!enc) return;
    memset(enc->preemph_mem, 0, sizeof(enc->preemph_mem));
    memset(enc->overlap_in, 0, sizeof(enc->overlap_in));
    memset(enc->oldEBands, 0, sizeof(enc->oldEBands));
    enc->rng = 22222U;
    enc->prev_coded_bands = CELT_NB_EBANDS;
    enc->frame_count = 0;
}

int ocriscv_opus_encoder_set_bitrate(ocriscv_opus_encoder_t *enc, int bitrate_bps) {
    if (!enc || bitrate_bps < OCRISCV_OPUS_MIN_BITRATE_BPS || bitrate_bps > OCRISCV_OPUS_MAX_BITRATE_BPS) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }
    enc->bitrate_bps = bitrate_bps;
    return OCRISCV_OPUS_OK;
}

int ocriscv_opus_encoder_encode(
    ocriscv_opus_encoder_t *enc,
    const int16_t *pcm_in,
    int frame_samples_per_ch,
    uint8_t *out_buf,
    int out_max_len
) {
    if (!enc || !pcm_in || !out_buf || frame_samples_per_ch != OCRISCV_OPUS_FRAME_SAMPLES) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }
    int C = enc->channels;
    int LM = CELT_MAX_LM; /* 3 -> 20 ms, 960 samples */
    int N = OCRISCV_OPUS_FRAME_SAMPLES;
    int start = 0;
    int end = CELT_NB_EBANDS;

    /* Target packet bytes = bitrate / (8 * 50), clamped cleanly */
    int target_bytes = (enc->bitrate_bps + 200) / 400;
    if (target_bytes < 16) target_bytes = 16;
    if (target_bytes > OCRISCV_OPUS_MAX_PACKET_BYTES) target_bytes = OCRISCV_OPUS_MAX_PACKET_BYTES;
    if (target_bytes > out_max_len) {
        return OCRISCV_OPUS_ERR_BUF_SMALL;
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
        return OCRISCV_OPUS_ERR_BITSTREAM;
    }
    enc->frame_count++;
    return target_bytes;
}

/* ============================================================================
 * Decoder Lifecycle, Packet Framing (RFC 6716 Sec 3), CELT Decode & PLC
 * ============================================================================ */

ocriscv_opus_decoder_t *ocriscv_opus_decoder_create(int sample_rate, int channels) {
    if (sample_rate != OCRISCV_OPUS_SAMPLE_RATE ||
        channels < OCRISCV_OPUS_MIN_CHANNELS || channels > OCRISCV_OPUS_MAX_CHANNELS) {
        return NULL;
    }
    init_celt_tables();
    ocriscv_opus_decoder_t *dec = (ocriscv_opus_decoder_t *)calloc(1, sizeof(*dec));
    if (!dec) return NULL;
    dec->sample_rate = sample_rate;
    dec->channels = channels;
    ocriscv_opus_decoder_reset(dec);
    return dec;
}

void ocriscv_opus_decoder_destroy(ocriscv_opus_decoder_t *dec) {
    free(dec);
}

void ocriscv_opus_decoder_reset(ocriscv_opus_decoder_t *dec) {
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
    dec->last_frame_size = OCRISCV_OPUS_FRAME_SAMPLES;
    dec->loss_count = 0;
    dec->plc_pitch = 120;
}

/* Smooth pitch-synchronous PLC on packet loss (in_buf == NULL || in_len == 0). */
static int celt_decode_plc(ocriscv_opus_decoder_t *dec, int16_t *pcm_out, int max_samples_per_ch) {
    int N = dec->last_frame_size;
    if (N <= 0 || N > OCRISCV_OPUS_FRAME_SAMPLES) N = OCRISCV_OPUS_FRAME_SAMPLES;
    if (N > max_samples_per_ch) return OCRISCV_OPUS_ERR_BUF_SMALL;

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
    ocriscv_opus_decoder_t *dec,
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

int ocriscv_opus_decoder_decode(
    ocriscv_opus_decoder_t *dec,
    const uint8_t *in_buf,
    int in_len,
    int16_t *pcm_out,
    int max_samples_per_ch
) {
    if (!dec || !pcm_out || max_samples_per_ch <= 0) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }
    /* Packet Loss Concealment on NULL buffer or 0 length */
    if (!in_buf || in_len == 0) {
        return celt_decode_plc(dec, pcm_out, max_samples_per_ch);
    }
    if (in_len < 0) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }

    /* Parse RFC 6716 Section 3.1 TOC byte */
    uint8_t toc = in_buf[0];
    int config = (toc >> 3) & 0x1F;
    int pkt_channels = (toc & 0x04) ? 2 : 1;
    int code = toc & 0x03;

    /* CELT-only configs are 16..31 (NB 16..19, WB 20..23, SWB 24..27, FB 28..31) */
    if (config < 16) {
        return OCRISCV_OPUS_ERR_UNSUPPORTED;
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
        if ((rem & 1) != 0) return OCRISCV_OPUS_ERR_BITSTREAM;
        count = 2;
        frame_lens[0] = rem >> 1;
        frame_lens[1] = rem >> 1;
        frames[0] = p;
        frames[1] = p + frame_lens[0];
    } else if (code == 2) {
        int sz = 0;
        int nbytes = opus_parse_size(p, rem, &sz);
        if (nbytes < 0 || sz > rem - nbytes) return OCRISCV_OPUS_ERR_BITSTREAM;
        p += nbytes;
        rem -= nbytes;
        count = 2;
        frames[0] = p;
        frame_lens[0] = sz;
        frames[1] = p + sz;
        frame_lens[1] = rem - sz;
    } else {
        /* Code 3: arbitrary frame count M (1..48), optional VBR, optional padding */
        if (rem < 1) return OCRISCV_OPUS_ERR_BITSTREAM;
        uint8_t ch = *p++;
        rem--;
        int vbr = (ch & 0x80) != 0;
        int has_pad = (ch & 0x40) != 0;
        count = ch & 0x3F;
        if (count <= 0 || count > 48 || count * frame_samples > 5760) {
            return OCRISCV_OPUS_ERR_BITSTREAM;
        }
        int pad = 0;
        if (has_pad) {
            int pad_byte;
            do {
                if (rem <= 0) return OCRISCV_OPUS_ERR_BITSTREAM;
                pad_byte = *p++;
                rem--;
                int add = (pad_byte == 255) ? 254 : pad_byte;
                if (add > rem - pad) return OCRISCV_OPUS_ERR_BITSTREAM;
                pad += add;
            } while (pad_byte == 255);
            rem -= pad;
        }
        if (vbr) {
            int total_sz = 0;
            for (int i = 0; i < count - 1; i++) {
                int sz = 0;
                int nbytes = opus_parse_size(p, rem, &sz);
                if (nbytes < 0 || sz < 0 || sz > OCRISCV_OPUS_MAX_PACKET_BYTES) {
                    return OCRISCV_OPUS_ERR_BITSTREAM;
                }
                p += nbytes;
                rem -= nbytes;
                frame_lens[i] = sz;
                total_sz += sz;
                if (total_sz > rem) return OCRISCV_OPUS_ERR_BITSTREAM;
            }
            frame_lens[count - 1] = rem - total_sz;
            if (frame_lens[count - 1] < 0 || frame_lens[count - 1] > OCRISCV_OPUS_MAX_PACKET_BYTES) {
                return OCRISCV_OPUS_ERR_BITSTREAM;
            }
            const uint8_t *fp = p;
            for (int i = 0; i < count; i++) {
                frames[i] = fp;
                fp += frame_lens[i];
            }
        } else {
            if (rem % count != 0) return OCRISCV_OPUS_ERR_BITSTREAM;
            int sz = rem / count;
            if (sz > OCRISCV_OPUS_MAX_PACKET_BYTES) return OCRISCV_OPUS_ERR_BITSTREAM;
            for (int i = 0; i < count; i++) {
                frames[i] = p + i * sz;
                frame_lens[i] = sz;
            }
        }
    }

    int total_samples = count * frame_samples;
    if (total_samples > max_samples_per_ch) {
        return OCRISCV_OPUS_ERR_BUF_SMALL;
    }

    for (int f = 0; f < count; f++) {
        if (frame_lens[f] < 0 || frame_lens[f] > OCRISCV_OPUS_MAX_PACKET_BYTES) {
            return OCRISCV_OPUS_ERR_BITSTREAM;
        }
        int rc = celt_decode_single_frame(
            dec, frames[f], frame_lens[f], LM, end_band, pkt_channels,
            pcm_out + f * frame_samples * dec->channels);
        if (rc < 0) return rc;
    }
    return total_samples;
}

/* ============================================================================
 * JNI Entrypoints (com.ocriscv.audio.NativeAudioBridge)
 * ============================================================================ */

#ifndef OCRISCV_OPUS_NO_JNI

JNIEXPORT jint JNICALL
Java_com_ocriscv_audio_NativeAudioBridge_nativeGetVersion(JNIEnv *env, jclass cls) {
    (void)env;
    (void)cls;
    return (jint)ocriscv_opus_get_version();
}

JNIEXPORT jlong JNICALL
Java_com_ocriscv_audio_NativeAudioBridge_nativeCreateEncoder(
    JNIEnv *env, jclass cls, jint sampleRate, jint channels, jint bitrateBps
) {
    (void)env;
    (void)cls;
    ocriscv_opus_encoder_t *enc = ocriscv_opus_encoder_create((int)sampleRate, (int)channels, (int)bitrateBps);
    return (jlong)(uintptr_t)enc;
}

JNIEXPORT void JNICALL
Java_com_ocriscv_audio_NativeAudioBridge_nativeDestroyEncoder(JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    ocriscv_opus_encoder_destroy((ocriscv_opus_encoder_t *)(uintptr_t)handle);
}

JNIEXPORT jint JNICALL
Java_com_ocriscv_audio_NativeAudioBridge_nativeEncodeFrame(
    JNIEnv *env, jclass cls, jlong handle,
    jshortArray pcmIn, jint pcmOffset, jint frameSamplesPerCh,
    jbyteArray outBuf, jint outOffset, jint outMaxLen
) {
    (void)cls;
    ocriscv_opus_encoder_t *enc = (ocriscv_opus_encoder_t *)(uintptr_t)handle;
    if (!enc || !pcmIn || !outBuf || pcmOffset < 0 || frameSamplesPerCh <= 0 ||
        outOffset < 0 || outMaxLen <= 0) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }
    jsize pcm_arr_len = (*env)->GetArrayLength(env, pcmIn);
    jsize out_arr_len = (*env)->GetArrayLength(env, outBuf);
    int64_t pcm_needed = (int64_t)pcmOffset + (int64_t)frameSamplesPerCh * (int64_t)enc->channels;
    int64_t out_needed = (int64_t)outOffset + (int64_t)outMaxLen;
    if (pcm_needed > (int64_t)pcm_arr_len || out_needed > (int64_t)out_arr_len) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }

    jshort *pcm_ptr = (*env)->GetShortArrayElements(env, pcmIn, NULL);
    if (!pcm_ptr) return OCRISCV_OPUS_ERR_NOMEM;
    jbyte *out_ptr = (*env)->GetByteArrayElements(env, outBuf, NULL);
    if (!out_ptr) {
        (*env)->ReleaseShortArrayElements(env, pcmIn, pcm_ptr, JNI_ABORT);
        return OCRISCV_OPUS_ERR_NOMEM;
    }

    int rc = ocriscv_opus_encoder_encode(
        enc,
        (const int16_t *)(pcm_ptr + pcmOffset),
        (int)frameSamplesPerCh,
        (uint8_t *)(out_ptr + outOffset),
        (int)outMaxLen);

    (*env)->ReleaseShortArrayElements(env, pcmIn, pcm_ptr, JNI_ABORT);
    (*env)->ReleaseByteArrayElements(env, outBuf, out_ptr, rc > 0 ? 0 : JNI_ABORT);
    return (jint)rc;
}

JNIEXPORT jlong JNICALL
Java_com_ocriscv_audio_NativeAudioBridge_nativeCreateDecoder(
    JNIEnv *env, jclass cls, jint sampleRate, jint channels
) {
    (void)env;
    (void)cls;
    ocriscv_opus_decoder_t *dec = ocriscv_opus_decoder_create((int)sampleRate, (int)channels);
    return (jlong)(uintptr_t)dec;
}

JNIEXPORT void JNICALL
Java_com_ocriscv_audio_NativeAudioBridge_nativeDestroyDecoder(JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    ocriscv_opus_decoder_destroy((ocriscv_opus_decoder_t *)(uintptr_t)handle);
}

JNIEXPORT jint JNICALL
Java_com_ocriscv_audio_NativeAudioBridge_nativeDecodeFrame(
    JNIEnv *env, jclass cls, jlong handle,
    jbyteArray inBuf, jint inOffset, jint inLen,
    jshortArray pcmOut, jint pcmOffset, jint maxSamplesPerCh
) {
    (void)cls;
    ocriscv_opus_decoder_t *dec = (ocriscv_opus_decoder_t *)(uintptr_t)handle;
    if (!dec || !pcmOut || pcmOffset < 0 || maxSamplesPerCh <= 0) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }
    jsize pcm_arr_len = (*env)->GetArrayLength(env, pcmOut);
    int64_t pcm_needed = (int64_t)pcmOffset + (int64_t)maxSamplesPerCh * (int64_t)dec->channels;
    if (pcm_needed > (int64_t)pcm_arr_len) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }

    jbyte *in_ptr = NULL;
    const uint8_t *in_slice = NULL;
    int eff_len = 0;
    if (inBuf != NULL && inLen > 0) {
        if (inOffset < 0) return OCRISCV_OPUS_ERR_INVALID_ARG;
        jsize in_arr_len = (*env)->GetArrayLength(env, inBuf);
        if ((int64_t)inOffset + (int64_t)inLen > (int64_t)in_arr_len) {
            return OCRISCV_OPUS_ERR_INVALID_ARG;
        }
        in_ptr = (*env)->GetByteArrayElements(env, inBuf, NULL);
        if (!in_ptr) return OCRISCV_OPUS_ERR_NOMEM;
        in_slice = (const uint8_t *)(in_ptr + inOffset);
        eff_len = (int)inLen;
    } else if (inLen < 0) {
        return OCRISCV_OPUS_ERR_INVALID_ARG;
    }

    jshort *pcm_ptr = (*env)->GetShortArrayElements(env, pcmOut, NULL);
    if (!pcm_ptr) {
        if (in_ptr) (*env)->ReleaseByteArrayElements(env, inBuf, in_ptr, JNI_ABORT);
        return OCRISCV_OPUS_ERR_NOMEM;
    }

    int rc = ocriscv_opus_decoder_decode(
        dec, in_slice, eff_len, (int16_t *)(pcm_ptr + pcmOffset), (int)maxSamplesPerCh);

    if (in_ptr) {
        (*env)->ReleaseByteArrayElements(env, inBuf, in_ptr, JNI_ABORT);
    }
    (*env)->ReleaseShortArrayElements(env, pcmOut, pcm_ptr, rc > 0 ? 0 : JNI_ABORT);
    return (jint)rc;
}

#endif /* OCRISCV_OPUS_NO_JNI */

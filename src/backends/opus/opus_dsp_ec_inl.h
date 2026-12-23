/* RFC 6716 Opus CELT normative tables, range/Laplace coder, FFT/MDCT & postfilter. */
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


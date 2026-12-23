/* RFC 6716 Opus CWRS/PVQ, bit allocation, energy quantization & recursive band coding. */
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


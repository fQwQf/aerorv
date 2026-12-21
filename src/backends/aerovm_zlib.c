/* Pure-C zlib/DEFLATE helper: stored and fixed-Huffman LZ77 compressors plus full RFC1951 inflater (stored/fixed/dynamic). */
#include "aerovm_core.h"
#include <stdlib.h>
#include <string.h>

uint32_t aerovm_crc32(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
    }
    return ~crc;
}
static uint32_t zl_adler32(const uint8_t *p, size_t len) {
    uint32_t a = 1, b = 0;
    for (size_t i = 0; i < len; ++i) { a = (a + p[i]) % 65521U; b = (b + a) % 65521U; }
    return (b << 16) | a;
}
uint8_t *aerovm_zlib_compress_stored(const void *src, size_t len, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (!src && len) return NULL;
    size_t blocks = len ? (len + 65534U) / 65535U : 1U;
    size_t cap = 2U + blocks * 5U + len + 4U;
    uint8_t *out = (uint8_t *)malloc(cap);
    if (!out) return NULL;
    size_t pos = 0; out[pos++] = 0x78; out[pos++] = 0x01;
    const uint8_t *in = (const uint8_t *)src;
    size_t off = 0;
    if (len == 0) { out[pos++] = 1; out[pos++] = 0; out[pos++] = 0; out[pos++] = 0xFF; out[pos++] = 0xFF; }
    while (off < len) {
        size_t step = len - off; if (step > 65535U) step = 65535U;
        bool final = off + step >= len;
        out[pos++] = final ? 1U : 0U;
        out[pos++] = (uint8_t)(step & 0xFFU); out[pos++] = (uint8_t)(step >> 8);
        uint16_t nlen = (uint16_t)~step;
        out[pos++] = (uint8_t)(nlen & 0xFFU); out[pos++] = (uint8_t)(nlen >> 8);
        memcpy(out + pos, in + off, step); pos += step; off += step;
    }
    uint32_t ad = zl_adler32(in, len);
    out[pos++] = (uint8_t)(ad >> 24); out[pos++] = (uint8_t)(ad >> 16); out[pos++] = (uint8_t)(ad >> 8); out[pos++] = (uint8_t)ad;
    if (out_len) *out_len = pos;
    return out;
}
/* ---------------- Fixed-Huffman LZ77 DEFLATE compressor ---------------- */
typedef struct zl_bw {
    uint8_t *buf;
    size_t len, cap;
    uint32_t bits;
    int nbits;
    bool err;
} zl_bw_t;

static bool zl_bw_reserve(zl_bw_t *b, size_t add) {
    if (add > SIZE_MAX - b->len) return false;
    size_t need = b->len + add;
    if (need <= b->cap) return true;
    size_t nc = b->cap ? b->cap : 256U;
    while (nc < need) {
        if (nc > SIZE_MAX / 2U) { nc = need; break; }
        nc *= 2U;
    }
    uint8_t *nb = (uint8_t *)realloc(b->buf, nc);
    if (!nb) { b->err = true; return false; }
    b->buf = nb; b->cap = nc;
    return true;
}
static void zl_bw_flush_byte(zl_bw_t *b) {
    if (!zl_bw_reserve(b, 1)) return;
    b->buf[b->len++] = (uint8_t)(b->bits & 0xFFU);
    b->bits = 0; b->nbits = 0;
}
static void zl_bw_put(zl_bw_t *b, uint32_t v, int n) {
    for (int i = 0; i < n && !b->err; ++i) {
        b->bits |= ((v >> i) & 1U) << b->nbits;
        b->nbits++;
        if (b->nbits == 8) zl_bw_flush_byte(b);
    }
}
/* Huffman codes are emitted MSB-first within the code, while the byte stream is LSB-first. */
static void zl_bw_code(zl_bw_t *b, uint32_t code, int n) {
    for (int i = n - 1; i >= 0 && !b->err; --i) {
        b->bits |= ((code >> i) & 1U) << b->nbits;
        b->nbits++;
        if (b->nbits == 8) zl_bw_flush_byte(b);
    }
}
static void zl_bw_finish(zl_bw_t *b) {
    if (b->nbits > 0) zl_bw_flush_byte(b);
}
static void zl_put_lit(zl_bw_t *b, int sym) {
    if (sym <= 143) zl_bw_code(b, 0x30U + (uint32_t)sym, 8);
    else if (sym <= 255) zl_bw_code(b, 0x190U + (uint32_t)(sym - 144), 9);
    else if (sym <= 279) zl_bw_code(b, (uint32_t)(sym - 256), 7);
    else zl_bw_code(b, 0xC0U + (uint32_t)(sym - 280), 8);
}
static const uint16_t zl_lbase[29] = {3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258};
static const uint8_t zl_lext[29] = {0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
static const uint16_t zl_dbase[30] = {1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
static const uint8_t zl_dext[30] = {0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};
static int zl_len_code(size_t len) {
    if (len == 258U) return 28;
    for (int i = 0; i < 28; ++i) if (len < zl_lbase[i + 1]) return i;
    return 28;
}
static int zl_dist_code(uint32_t dist) {
    for (int i = 0; i < 29; ++i) if (dist < zl_dbase[i + 1]) return i;
    return 29;
}
static void zl_emit_match(zl_bw_t *b, size_t len, uint32_t dist) {
    int li = zl_len_code(len);
    zl_put_lit(b, 257 + li);
    if (zl_lext[li]) zl_bw_put(b, (uint32_t)(len - zl_lbase[li]), zl_lext[li]);
    int di = zl_dist_code(dist);
    zl_bw_code(b, (uint32_t)di, 5);
    if (zl_dext[di]) zl_bw_put(b, dist - zl_dbase[di], zl_dext[di]);
}
#define ZL_HASH_BITS 15U
#define ZL_HASH_SIZE (1U << ZL_HASH_BITS)
#define ZL_HASH_MASK (ZL_HASH_SIZE - 1U)
#define ZL_WINDOW_SIZE 32768U
#define ZL_WINDOW_MASK (ZL_WINDOW_SIZE - 1U)
#define ZL_MAX_MATCH 258U
static inline uint32_t zl_hash3(const uint8_t *p) {
    uint32_t v = ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | (uint32_t)p[2];
    return (v * 2654435761U) >> (32U - ZL_HASH_BITS);
}
uint8_t *aerovm_zlib_compress(const void *src, size_t len, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (!src && len) return NULL;
    const uint8_t *in = (const uint8_t *)src;
    zl_bw_t bw;
    memset(&bw, 0, sizeof(bw));
    int32_t *head = (int32_t *)malloc(ZL_HASH_SIZE * sizeof(int32_t));
    int32_t *prev = (int32_t *)malloc(ZL_WINDOW_SIZE * sizeof(int32_t));
    if (!head || !prev) { free(head); free(prev); return NULL; }
    for (uint32_t i = 0; i < ZL_HASH_SIZE; ++i) head[i] = -1;
    /* zlib header: deflate, 32K window, default/FLEVEL bits; FCHECK makes 0x7801 valid. */
    zl_bw_reserve(&bw, 2);
    if (bw.err) { free(head); free(prev); return NULL; }
    bw.buf[bw.len++] = 0x78; bw.buf[bw.len++] = 0x01;
    /* One final fixed-Huffman block. */
    zl_bw_put(&bw, 1U, 1);   /* BFINAL = 1 */
    zl_bw_put(&bw, 1U, 2);   /* BTYPE = 01 (fixed Huffman), LSB-first */
    size_t pos = 0;
    while (pos < len && !bw.err) {
        size_t best_len = 0;
        uint32_t best_dist = 0;
        if (pos + 3U <= len) {
            uint32_t h = zl_hash3(in + pos);
            int32_t cand = head[h];
            int32_t limit = (int32_t)pos - (int32_t)ZL_WINDOW_SIZE;
            int chain_left = 48;
            size_t max_len = len - pos;
            if (max_len > ZL_MAX_MATCH) max_len = ZL_MAX_MATCH;
            while (cand >= 0 && cand >= limit && chain_left-- > 0) {
                if (cand < (int32_t)pos) {
                    /* Quick tail-byte filter before full compare. */
                    if (best_len == 0 || in[(size_t)cand + best_len] == in[pos + best_len]) {
                        size_t l = 0;
                        while (l < max_len && in[(size_t)cand + l] == in[pos + l]) ++l;
                        if (l > best_len) {
                            best_len = l; best_dist = (uint32_t)(pos - (size_t)cand);
                            if (best_len >= max_len) break;
                        }
                    }
                }
                cand = prev[(uint32_t)cand & ZL_WINDOW_MASK];
            }
        }
        if (best_len >= 3U) {
            zl_emit_match(&bw, best_len, best_dist);
            for (size_t k = 0; k < best_len; ++k) {
                size_t p = pos + k;
                if (p + 3U <= len) {
                    uint32_t h = zl_hash3(in + p);
                    prev[p & ZL_WINDOW_MASK] = head[h];
                    head[h] = (int32_t)p;
                }
            }
            pos += best_len;
        } else {
            zl_put_lit(&bw, (int)in[pos]);
            if (pos + 3U <= len) {
                uint32_t h = zl_hash3(in + pos);
                prev[pos & ZL_WINDOW_MASK] = head[h];
                head[h] = (int32_t)pos;
            }
            pos++;
        }
    }
    zl_put_lit(&bw, 256); /* end-of-block */
    zl_bw_finish(&bw);
    free(head); free(prev);
    if (bw.err) { free(bw.buf); return NULL; }
    uint32_t ad = zl_adler32(in, len);
    if (!zl_bw_reserve(&bw, 4)) { free(bw.buf); return NULL; }
    bw.buf[bw.len++] = (uint8_t)(ad >> 24);
    bw.buf[bw.len++] = (uint8_t)(ad >> 16);
    bw.buf[bw.len++] = (uint8_t)(ad >> 8);
    bw.buf[bw.len++] = (uint8_t)ad;
    /* If fixed-Huffman did not beat stored blocks on this payload, use stored (never expands much). */
    size_t blocks = len ? (len + 65534U) / 65535U : 1U;
    size_t stored_len = 2U + blocks * 5U + len + 4U;
    if (bw.len > stored_len) {
        free(bw.buf);
        return aerovm_zlib_compress_stored(src, len, out_len);
    }
    if (out_len) *out_len = bw.len;
    return bw.buf;
}
typedef struct zl_br { const uint8_t *src; size_t len, pos; uint32_t bits; int nbits; bool err; } zl_br_t;
static uint32_t zl_bits(zl_br_t *b, int n) {
    while (b->nbits < n) { if (b->pos >= b->len) { b->err = true; return 0; } b->bits |= (uint32_t)b->src[b->pos++] << b->nbits; b->nbits += 8; }
    uint32_t v = b->bits & ((1U << n) - 1U); b->bits >>= n; b->nbits -= n; return v;
}
static void zl_align(zl_br_t *b) { b->bits = 0; b->nbits = 0; }
typedef struct zl_huff { uint16_t count[16]; uint16_t symbol[288]; } zl_huff_t;
static bool zl_hbuild(zl_huff_t *h, const uint8_t *lens, int n) {
    memset(h, 0, sizeof(*h));
    for (int i = 0; i < n; ++i) { if (lens[i] > 15) return false; h->count[lens[i]]++; }
    int offs[16], sum = 0; h->count[0] = 0;
    for (int l = 1; l <= 15; ++l) { offs[l] = sum; sum += h->count[l]; }
    for (int i = 0; i < n; ++i) if (lens[i]) h->symbol[offs[lens[i]]++] = (uint16_t)i;
    return true;
}
static int zl_hdec(zl_br_t *b, const zl_huff_t *h) {
    int code = 0, first = 0, index = 0;
    for (int l = 1; l <= 15; ++l) {
        code |= (int)zl_bits(b, 1);
        int cnt = h->count[l];
        if (code - cnt < first) return h->symbol[index + (code - first)];
        index += cnt; first += cnt; first <<= 1; code <<= 1;
        if (b->err) return -1;
    }
    return -1;
}
static bool zl_inflate_raw(const uint8_t *src, size_t len, uint8_t **out, size_t *out_len, size_t max_out) {
    static const uint16_t lbase[29]={3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258};
    static const uint8_t lext[29]={0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
    static const uint16_t dbase[30]={1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
    static const uint8_t dext[30]={0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};
    static const uint8_t clord[19]={16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};
    uint8_t *dst = NULL; size_t dlen = 0, dcap = 0;
    zl_br_t br = { src, len, 0, 0, 0, false };
    int final = 0;
    while (!final && !br.err) {
        final = (int)zl_bits(&br, 1); int type = (int)zl_bits(&br, 2);
        if (br.err) { free(dst); return false; }
        if (type == 0) {
            zl_align(&br);
            if (br.pos + 4 > len) { free(dst); return false; }
            uint16_t blen = (uint16_t)(src[br.pos] | ((uint16_t)src[br.pos+1] << 8));
            uint16_t nlen = (uint16_t)(src[br.pos+2] | ((uint16_t)src[br.pos+3] << 8));
            br.pos += 4;
            if (((uint32_t)blen + (uint32_t)nlen) != 0xFFFFU || br.pos + blen > len || blen > max_out - dlen) { free(dst); return false; }
            if (dlen + blen > dcap) {
                size_t nc = dcap ? dcap : 256; while (nc < dlen + blen) nc *= 2;
                uint8_t *nb = (uint8_t *)realloc(dst, nc); if (!nb) { free(dst); return false; } dst = nb; dcap = nc;
            }
            memcpy(dst + dlen, src + br.pos, blen); dlen += blen; br.pos += blen; continue;
        }
        zl_huff_t lit, dist;
        if (type == 1) {
            uint8_t ll[288], dl[32];
            for (int i=0;i<=143;++i) ll[i]=8;
            for (int i=144;i<=255;++i) ll[i]=9;
            for (int i=256;i<=279;++i) ll[i]=7;
            for (int i=280;i<=287;++i) ll[i]=8;
            for (int i=0;i<32;++i) dl[i]=5;
            zl_hbuild(&lit,ll,288); zl_hbuild(&dist,dl,32);
        } else if (type == 2) {
            int hlit=(int)zl_bits(&br,5)+257, hdist=(int)zl_bits(&br,5)+1, hclen=(int)zl_bits(&br,4)+4;
            if (hlit>286||hdist>30) { free(dst); return false; }
            uint8_t cl[19]; memset(cl,0,sizeof(cl));
            for (int i=0;i<hclen;++i) cl[clord[i]]=(uint8_t)zl_bits(&br,3);
            zl_huff_t ch; if (!zl_hbuild(&ch,cl,19)) { free(dst); return false; }
            uint8_t lens[320]; int n=0;
            while (n<hlit+hdist && !br.err) {
                int s=zl_hdec(&br,&ch); if (s<0) { free(dst); return false; }
                if (s<16) lens[n++]=(uint8_t)s;
                else { int rep=0; uint8_t v=0;
                    if (s==16) { if (n==0) { free(dst); return false; } v=lens[n-1]; rep=3+(int)zl_bits(&br,2); }
                    else if (s==17) rep=3+(int)zl_bits(&br,3); else rep=11+(int)zl_bits(&br,7);
                    if (n+rep>hlit+hdist) { free(dst); return false; }
                    while (rep--) lens[n++]=v;
                }
            }
            if (br.err || !zl_hbuild(&lit,lens,hlit) || !zl_hbuild(&dist,lens+hlit,hdist)) { free(dst); return false; }
        } else { free(dst); return false; }
        for (;;) {
            int sym = zl_hdec(&br, &lit); if (sym < 0) { free(dst); return false; }
            if (sym < 256) {
                if (dlen + 1 > max_out) { free(dst); return false; }
                if (dlen + 1 > dcap) { size_t nc = dcap ? dcap * 2 : 256; uint8_t *nb=(uint8_t*)realloc(dst,nc); if(!nb){free(dst);return false;} dst=nb; dcap=nc; }
                dst[dlen++] = (uint8_t)sym;
            } else if (sym == 256) break;
            else {
                int li = sym - 257; if (li >= 29) { free(dst); return false; }
                size_t ml = lbase[li] + zl_bits(&br, lext[li]);
                int ds = zl_hdec(&br, &dist); if (ds < 0 || ds >= 30) { free(dst); return false; }
                size_t md = dbase[ds] + zl_bits(&br, dext[ds]);
                if (md > dlen || ml > max_out - dlen) { free(dst); return false; }
                if (dlen + ml > dcap) { size_t nc=dcap?dcap:256; while(nc<dlen+ml) nc*=2; uint8_t *nb=(uint8_t*)realloc(dst,nc); if(!nb){free(dst);return false;} dst=nb; dcap=nc; }
                for (size_t k=0;k<ml;++k) dst[dlen+k]=dst[dlen-md+k];
                dlen += ml;
            }
            if (br.err) { free(dst); return false; }
        }
    }
    if (br.err) { free(dst); return false; }
    if (!dst) { dst = (uint8_t *)calloc(1,1); if (!dst) return false; }
    *out = dst; *out_len = dlen; return true;
}
uint8_t *aerovm_zlib_decompress(const void *data, size_t len, size_t *out_len, size_t max_out) {
    if (out_len) *out_len = 0;
    if (!data || len < 6) return NULL;
    const uint8_t *p = (const uint8_t *)data;
    uint8_t cmf = p[0], flg = p[1];
    if ((cmf & 0x0F) != 8 || (((uint32_t)cmf << 8) | flg) % 31 != 0) return NULL;
    size_t hdr = 2; if (flg & 0x20) hdr += 4;
    if (hdr + 4 > len) return NULL;
    uint8_t *out = NULL; size_t olen = 0;
    if (!zl_inflate_raw(p + hdr, len - hdr, &out, &olen, max_out)) return NULL;
    if (out_len) *out_len = olen;
    return out;
}

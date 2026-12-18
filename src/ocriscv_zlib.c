/* Pure-C zlib/DEFLATE helper: stored-block compressor and full RFC1951 inflater (stored/fixed/dynamic). */
#include "ocriscv_native.h"
#include <stdlib.h>
#include <string.h>

uint32_t ocriscv_crc32(const void *data, size_t len) {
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
uint8_t *ocriscv_zlib_compress_stored(const void *src, size_t len, size_t *out_len) {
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
            if ((uint16_t)(blen ^ 0xFFFFU) != nlen || br.pos + blen > len || blen > max_out - dlen) { free(dst); return false; }
            if (dlen + blen > dcap) {
                size_t nc = dcap ? dcap : 256; while (nc < dlen + blen) nc *= 2;
                uint8_t *nb = (uint8_t *)realloc(dst, nc); if (!nb) { free(dst); return false; } dst = nb; dcap = nc;
            }
            memcpy(dst + dlen, src + br.pos, blen); dlen += blen; br.pos += blen; continue;
        }
        zl_huff_t lit, dist;
        if (type == 1) {
            uint8_t ll[288], dl[32];
            for (int i=0;i<=143;++i) ll[i]=8; for (int i=144;i<=255;++i) ll[i]=9;
            for (int i=256;i<=279;++i) ll[i]=7; for (int i=280;i<=287;++i) ll[i]=8;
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
uint8_t *ocriscv_zlib_decompress(const void *data, size_t len, size_t *out_len, size_t max_out) {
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

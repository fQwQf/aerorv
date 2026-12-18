/* Pure-C virtual disk image probe/open backends: raw, gzip, svhd, qcow2, vhd, vhdx, vmdk, vdi.
 * Read-only container readers share the same ocriscv_block_backend_t interface as raw/svhd. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#ifndef _FILE_OFFSET_BITS
#define _FILE_OFFSET_BITS 64
#endif
#include "ocriscv_block_internal.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DI_MAX_VIRTUAL (256ULL * 1024ULL * 1024ULL * 1024ULL)
#define DI_MAX_GZIP_MEM (512U * 1024U * 1024U)

static uint16_t di_le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t di_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static uint64_t di_le64(const uint8_t *p) { return (uint64_t)di_le32(p) | ((uint64_t)di_le32(p + 4) << 32); }
static uint32_t di_be32(const uint8_t *p) { return ((uint32_t)p[0]<<24) | ((uint32_t)p[1]<<16) | ((uint32_t)p[2]<<8) | p[3]; }
static uint64_t di_be64(const uint8_t *p) { return ((uint64_t)di_be32(p) << 32) | di_be32(p + 4); }
static bool di_pow2(uint64_t v) { return v != 0 && (v & (v - 1)) == 0; }
static bool di_rd(FILE *f, uint64_t file_len, uint64_t off, void *dst, size_t len) {
    if (off > file_len || len > file_len - off) return false;
    return fseeko(f, (off_t)off, SEEK_SET) == 0 && fread(dst, 1, len, f) == len;
}
static bool di_rd_pad(FILE *f, uint64_t file_len, uint64_t off, void *dst, size_t len) {
    memset(dst, 0, len);
    if (off >= file_len) return true;
    size_t avail = (size_t)((file_len - off) < len ? (file_len - off) : len);
    return avail == 0 || di_rd(f, file_len, off, dst, avail);
}

/* ---------------- Compact RFC1951 DEFLATE/gzip/zlib inflate ---------------- */
typedef struct { const uint8_t *src; size_t len, pos; uint32_t bits; int nbits; bool err; } di_br_t;
static uint32_t di_bits(di_br_t *b, int n) {
    while (b->nbits < n) {
        if (b->pos >= b->len) { b->err = true; return 0; }
        b->bits |= (uint32_t)b->src[b->pos++] << b->nbits;
        b->nbits += 8;
    }
    uint32_t v = b->bits & ((1U << n) - 1U);
    b->bits >>= n; b->nbits -= n;
    return v;
}
static void di_align(di_br_t *b) { b->bits = 0; b->nbits = 0; }
typedef struct { uint16_t count[16]; uint16_t symbol[288]; } di_huff_t;
static bool di_huff_build(di_huff_t *h, const uint8_t *lens, int n) {
    memset(h, 0, sizeof(*h));
    for (int i = 0; i < n; ++i) { if (lens[i] > 15) return false; h->count[lens[i]]++; }
    int offs[16]; int sum = 0;
    h->count[0] = 0;
    for (int len = 1; len <= 15; ++len) { offs[len] = sum; sum += h->count[len]; }
    if (sum > n) return false;
    for (int i = 0; i < n; ++i) if (lens[i]) h->symbol[offs[lens[i]]++] = (uint16_t)i;
    return true;
}
static int di_huff_dec(di_br_t *b, const di_huff_t *h) {
    int code = 0, first = 0, index = 0;
    for (int len = 1; len <= 15; ++len) {
        code |= (int)di_bits(b, 1);
        int count = h->count[len];
        if (code - count < first) return h->symbol[index + (code - first)];
        index += count; first += count; first <<= 1; code <<= 1;
        if (b->err) return -1;
    }
    return -1;
}
static bool di_inflate_raw(const uint8_t *src, size_t len, uint8_t **out, size_t *out_len, size_t max_out) {
    static const uint16_t lbase[29] = {3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258};
    static const uint8_t lextra[29] = {0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
    static const uint16_t dbase[30] = {1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
    static const uint8_t dextra[30] = {0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};
    static const uint8_t clorder[19] = {16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};
    uint8_t *dst = NULL; size_t dlen = 0, dcap = 0;
    di_br_t br = { src, len, 0, 0, 0, false };
    int final = 0;
    while (!final && !br.err) {
        final = (int)di_bits(&br, 1);
        int type = (int)di_bits(&br, 2);
        if (br.err) { free(dst); return false; }
        if (type == 0) {
            di_align(&br);
            if (br.pos + 4 > len) { free(dst); return false; }
            uint16_t blen = di_le16(src + br.pos), nlen = di_le16(src + br.pos + 2);
            br.pos += 4;
            if ((uint16_t)(blen ^ 0xFFFFU) != nlen || br.pos + blen > len) { free(dst); return false; }
            if (blen > max_out - dlen) { free(dst); return false; }
            if (dlen + blen > dcap) {
                size_t nc = dcap ? dcap : 256; while (nc < dlen + blen) nc *= 2;
                uint8_t *nb = (uint8_t *)realloc(dst, nc); if (!nb) { free(dst); return false; }
                dst = nb; dcap = nc;
            }
            memcpy(dst + dlen, src + br.pos, blen); dlen += blen; br.pos += blen;
            continue;
        }
        di_huff_t lit, dist;
        if (type == 1) {
            uint8_t ll[288], dl[32];
            for (int i = 0; i <= 143; ++i) ll[i] = 8;
            for (int i = 144; i <= 255; ++i) ll[i] = 9;
            for (int i = 256; i <= 279; ++i) ll[i] = 7;
            for (int i = 280; i <= 287; ++i) ll[i] = 8;
            for (int i = 0; i < 32; ++i) dl[i] = 5;
            di_huff_build(&lit, ll, 288); di_huff_build(&dist, dl, 32);
        } else if (type == 2) {
            int hlit = (int)di_bits(&br, 5) + 257;
            int hdist = (int)di_bits(&br, 5) + 1;
            int hclen = (int)di_bits(&br, 4) + 4;
            if (hlit > 286 || hdist > 30) { free(dst); return false; }
            uint8_t cl[19]; memset(cl, 0, sizeof(cl));
            for (int i = 0; i < hclen; ++i) cl[clorder[i]] = (uint8_t)di_bits(&br, 3);
            di_huff_t ch; if (!di_huff_build(&ch, cl, 19)) { free(dst); return false; }
            uint8_t lens[320]; int n = 0;
            while (n < hlit + hdist && !br.err) {
                int s = di_huff_dec(&br, &ch);
                if (s < 0) { free(dst); return false; }
                if (s < 16) lens[n++] = (uint8_t)s;
                else {
                    int rep = 0; uint8_t v = 0;
                    if (s == 16) { if (n == 0) { free(dst); return false; } v = lens[n-1]; rep = 3 + (int)di_bits(&br, 2); }
                    else if (s == 17) rep = 3 + (int)di_bits(&br, 3);
                    else rep = 11 + (int)di_bits(&br, 7);
                    if (n + rep > hlit + hdist) { free(dst); return false; }
                    while (rep--) lens[n++] = v;
                }
            }
            if (br.err || !di_huff_build(&lit, lens, hlit) || !di_huff_build(&dist, lens + hlit, hdist)) { free(dst); return false; }
        } else { free(dst); return false; }
        for (;;) {
            int sym = di_huff_dec(&br, &lit);
            if (sym < 0) { free(dst); return false; }
            if (sym < 256) {
                if (dlen + 1 > max_out) { free(dst); return false; }
                if (dlen + 1 > dcap) {
                    size_t nc = dcap ? dcap * 2 : 256; while (nc < dlen + 1) nc *= 2;
                    uint8_t *nb = (uint8_t *)realloc(dst, nc); if (!nb) { free(dst); return false; }
                    dst = nb; dcap = nc;
                }
                dst[dlen++] = (uint8_t)sym;
            } else if (sym == 256) break;
            else {
                int li = sym - 257; if (li >= 29) { free(dst); return false; }
                size_t mlen = lbase[li] + di_bits(&br, lextra[li]);
                int ds = di_huff_dec(&br, &dist); if (ds < 0 || ds >= 30) { free(dst); return false; }
                size_t mdist = dbase[ds] + di_bits(&br, dextra[ds]);
                if (mdist > dlen || mlen > max_out - dlen) { free(dst); return false; }
                if (dlen + mlen > dcap) {
                    size_t nc = dcap ? dcap : 256; while (nc < dlen + mlen) nc *= 2;
                    uint8_t *nb = (uint8_t *)realloc(dst, nc); if (!nb) { free(dst); return false; }
                    dst = nb; dcap = nc;
                }
                for (size_t k = 0; k < mlen; ++k) dst[dlen + k] = dst[dlen - mdist + k];
                dlen += mlen;
            }
            if (br.err) { free(dst); return false; }
        }
    }
    if (br.err) { free(dst); return false; }
    *out = dst ? dst : (uint8_t *)calloc(1, 1); *out_len = dlen;
    return *out != NULL;
}
static bool di_inflate_zlib(const uint8_t *src, size_t len, uint8_t **out, size_t *out_len, size_t max_out) {
    if (len < 2) return false;
    uint8_t cmf = src[0], flg = src[1];
    if ((cmf & 0x0F) != 8 || (((uint32_t)cmf << 8) | flg) % 31 != 0) return false;
    size_t hdr = 2;
    if (flg & 0x20) hdr += 4;
    if (hdr > len) return false;
    return di_inflate_raw(src + hdr, len - hdr, out, out_len, max_out);
}
static bool di_inflate_gzip(const uint8_t *src, size_t len, uint8_t **out, size_t *out_len) {
    if (len < 18 || src[0] != 0x1F || src[1] != 0x8B || src[2] != 0x08) return false;
    size_t p = 10; uint8_t flg = src[3];
    if (flg & 4) { if (p + 2 > len) return false; uint16_t x = di_le16(src + p); p += 2 + x; }
    if (flg & 8) { while (p < len && src[p]) p++; p++; }
    if (flg & 16) { while (p < len && src[p]) p++; p++; }
    if (flg & 2) p += 2;
    if (p + 8 > len) return false;
    return di_inflate_raw(src + p, len - p - 8, out, out_len, DI_MAX_GZIP_MEM);
}

/* ---------------- Image backend context ---------------- */
typedef struct disk_img {
    FILE *f;
    uint64_t file_len, virtual_size;
    int format;
    uint8_t *mem; size_t mem_len; /* gzip */
    /* qcow2 */
    uint32_t qc_cluster_bits; uint64_t qc_l1_off; uint32_t qc_l1_size; uint64_t *qc_l1;
    /* vhd */
    int vhd_type; uint64_t vhd_table_off; uint32_t vhd_max_entries, vhd_block_size, vhd_bitmap_padded;
    /* vhdx */
    uint32_t vhdx_block_size, vhdx_sector; uint64_t vhdx_bat_off, vhdx_bat_len;
    /* vmdk */
    bool vmdk_compressed; uint64_t vmdk_grain_sectors, vmdk_gd_off; uint32_t vmdk_gtes_per_gt;
    /* vdi */
    uint64_t vdi_off_blocks, vdi_off_data; uint32_t vdi_block_size, vdi_block_extra, vdi_blocks;
} disk_img_t;

static bool di_qcow_read_cluster(disk_img_t *d, uint64_t cluster, uint8_t *cluster_buf) {
    uint32_t cs = 1U << d->qc_cluster_bits;
    uint64_t l2_entries = cs / 8U;
    uint64_t l1i = cluster / l2_entries, l2i = cluster % l2_entries; (void)l2i;
    if (l1i >= d->qc_l1_size) { memset(cluster_buf, 0, cs); return true; }
    uint64_t l1e = d->qc_l1[l1i];
    uint8_t raw[8];
    if (l1e == 0 || !di_rd(d->f, d->file_len, (l1e & 0x00FFFFFFFFFFFE00ULL) + (cluster % l2_entries) * 8U, raw, 8)) { memset(cluster_buf, 0, cs); return l1e == 0; }
    uint64_t l2e = di_be64(raw);
    if (l2e == 0 || (l2e & 1ULL)) { memset(cluster_buf, 0, cs); return true; }
    if (l2e & (1ULL << 62)) {
        uint32_t csize_bits = d->qc_cluster_bits - 8U;
        uint64_t coff_mask = (1ULL << (62U - csize_bits)) - 1ULL;
        uint64_t coff = l2e & coff_mask;
        uint64_t nb_sectors = ((l2e >> (62U - csize_bits)) & ((1ULL << csize_bits) - 1ULL)) + 1ULL;
        uint64_t csize = nb_sectors * 512ULL - (coff & 511ULL);
        if (csize == 0 || csize > d->file_len || coff > d->file_len - csize) return false;
        uint8_t *comp = (uint8_t *)malloc((size_t)csize);
        if (!comp) return false;
        bool ok = di_rd(d->f, d->file_len, coff, comp, (size_t)csize);
        uint8_t *dec = NULL; size_t dlen = 0;
        if (ok) ok = di_inflate_raw(comp, (size_t)csize, &dec, &dlen, cs);
        free(comp);
        if (!ok) { free(dec); return false; }
        memset(cluster_buf, 0, cs);
        if (dlen > cs) dlen = cs;
        if (dlen) memcpy(cluster_buf, dec, dlen);
        free(dec);
        return true;
    }
    uint64_t off = l2e & 0x00FFFFFFFFFFFE00ULL;
    return di_rd_pad(d->f, d->file_len, off, cluster_buf, cs);
}
static bool di_qcow_read(disk_img_t *d, uint64_t off, uint8_t *dst, size_t len) {
    uint32_t cs = 1U << d->qc_cluster_bits;
    uint8_t *cluster_buf = (uint8_t *)malloc(cs);
    if (!cluster_buf) return false;
    uint64_t cached = UINT64_MAX;
    size_t done = 0;
    while (done < len) {
        uint64_t v = off + done;
        uint64_t cluster = v / cs, in = v % cs;
        size_t take = (size_t)((cs - in) < (len - done) ? (cs - in) : (len - done));
        if (cluster != cached) {
            if (!di_qcow_read_cluster(d, cluster, cluster_buf)) { free(cluster_buf); return false; }
            cached = cluster;
        }
        memcpy(dst + done, cluster_buf + in, take);
        done += take;
    }
    free(cluster_buf);
    return true;
}
static bool di_vhd_read(disk_img_t *d, uint64_t off, uint8_t *dst, size_t len) {
    if (d->vhd_type == 2) {
        if (off + len > d->virtual_size) return false;
        return di_rd_pad(d->f, d->file_len, off, dst, len);
    }
    if (d->vhd_type != 3) return false;
    size_t done = 0;
    while (done < len) {
        uint64_t v = off + done;
        uint64_t block = v / d->vhd_block_size, in = v % d->vhd_block_size;
        size_t take = (size_t)((d->vhd_block_size - in) < (len - done) ? (d->vhd_block_size - in) : (len - done));
        if (block >= d->vhd_max_entries) { memset(dst + done, 0, take); done += take; continue; }
        uint8_t e[4];
        if (!di_rd(d->f, d->file_len, d->vhd_table_off + block * 4U, e, 4)) return false;
        uint32_t bat = di_be32(e);
        if (bat == 0xFFFFFFFFU) { memset(dst + done, 0, take); done += take; continue; }
        uint64_t block_off = (uint64_t)bat * 512ULL;
        uint8_t *bitmap = (uint8_t *)malloc(d->vhd_bitmap_padded);
        if (!bitmap) return false;
        if (!di_rd(d->f, d->file_len, block_off, bitmap, ((d->vhd_block_size / 512U + 7U) / 8U + 511U) & ~511U)) { free(bitmap); return false; }
        uint64_t data_off = block_off + d->vhd_bitmap_padded;
        memset(dst + done, 0, take);
        for (size_t s = 0; s < take; s += 512) {
            uint64_t sec = in / 512U + s / 512U;
            if (sec < d->vhd_block_size / 512U && (bitmap[sec >> 3] & (0x80U >> (sec & 7U)))) {
                size_t n = take - s < 512 ? take - s : 512;
                if (!di_rd_pad(d->f, d->file_len, data_off + sec * 512ULL, dst + done + s, n)) { free(bitmap); return false; }
            }
        }
        free(bitmap); done += take;
    }
    return true;
}
static bool di_vhdx_read(disk_img_t *d, uint64_t off, uint8_t *dst, size_t len) {
    uint64_t chunk_ratio = ((1ULL << 23) * d->vhdx_sector) / d->vhdx_block_size;
    if (chunk_ratio == 0) return false;
    size_t done = 0;
    while (done < len) {
        uint64_t v = off + done;
        uint64_t pidx = v / d->vhdx_block_size, in = v % d->vhdx_block_size;
        size_t take = (size_t)((d->vhdx_block_size - in) < (len - done) ? (d->vhdx_block_size - in) : (len - done));
        uint64_t bidx = pidx + pidx / chunk_ratio;
        uint8_t e[8];
        if (!di_rd(d->f, d->file_len, d->vhdx_bat_off + bidx * 8U, e, 8)) return false;
        uint64_t ent = di_le64(e); uint32_t state = (uint32_t)(ent & 7ULL);
        memset(dst + done, 0, take);
        if (state == 6) {
            uint64_t phys = (ent >> 20) << 20;
            if (!di_rd_pad(d->f, d->file_len, phys + in, dst + done, take)) return false;
        } else if (state > 3) return false;
        done += take;
    }
    return true;
}
static bool di_vmdk_read(disk_img_t *d, uint64_t off, uint8_t *dst, size_t len) {
    uint64_t grain_bytes = d->vmdk_grain_sectors * 512ULL;
    size_t done = 0;
    uint8_t *gbuf = NULL; uint64_t cached = UINT64_MAX;
    if (d->vmdk_compressed) { gbuf = (uint8_t *)malloc((size_t)grain_bytes); if (!gbuf) return false; }
    while (done < len) {
        uint64_t v = off + done;
        uint64_t grain = v / grain_bytes, in = v % grain_bytes;
        size_t take = (size_t)((grain_bytes - in) < (len - done) ? (grain_bytes - in) : (len - done));
        uint64_t gde = grain / d->vmdk_gtes_per_gt, gte = grain % d->vmdk_gtes_per_gt;
        uint8_t b4[4]; uint64_t gt_sector = 0;
        if (!di_rd(d->f, d->file_len, d->vmdk_gd_off * 512ULL + gde * 4U, b4, 4)) { free(gbuf); return false; }
        gt_sector = di_le32(b4);
        uint64_t grain_sector = 0;
        if (gt_sector != 0 && di_rd(d->f, d->file_len, gt_sector * 512ULL + gte * 4U, b4, 4)) grain_sector = di_le32(b4);
        if (grain_sector == 0 || grain_sector == 1) { memset(dst + done, 0, take); done += take; continue; }
        uint64_t foff = grain_sector * 512ULL;
        if (d->vmdk_compressed) {
            if (cached != grain) {
                uint8_t marker[12];
                if (!di_rd(d->f, d->file_len, foff, marker, 12)) { free(gbuf); return false; }
                uint32_t csize = di_le32(marker + 8);
                if (csize == 0 || csize > grain_bytes + 65536U) { free(gbuf); return false; }
                uint8_t *comp = (uint8_t *)malloc(csize);
                if (!comp) { free(gbuf); return false; }
                bool ok = di_rd(d->f, d->file_len, foff + 12, comp, csize);
                uint8_t *dec = NULL; size_t dlen = 0;
                if (ok) ok = di_inflate_zlib(comp, csize, &dec, &dlen, (size_t)grain_bytes);
                free(comp);
                if (!ok) { free(dec); free(gbuf); return false; }
                memset(gbuf, 0, (size_t)grain_bytes);
                if (dlen > grain_bytes) dlen = (size_t)grain_bytes;
                if (dlen) memcpy(gbuf, dec, dlen);
                free(dec); cached = grain;
            }
            memcpy(dst + done, gbuf + in, take);
        } else {
            if (!di_rd_pad(d->f, d->file_len, foff + in, dst + done, take)) { free(gbuf); return false; }
        }
        done += take;
    }
    free(gbuf);
    return true;
}
static bool di_vdi_read(disk_img_t *d, uint64_t off, uint8_t *dst, size_t len) {
    uint64_t stride = (uint64_t)d->vdi_block_size + d->vdi_block_extra;
    size_t done = 0;
    while (done < len) {
        uint64_t v = off + done;
        uint64_t block = v / d->vdi_block_size, in = v % d->vdi_block_size;
        size_t take = (size_t)((d->vdi_block_size - in) < (len - done) ? (d->vdi_block_size - in) : (len - done));
        uint8_t e[4];
        if (block >= d->vdi_blocks || !di_rd(d->f, d->file_len, d->vdi_off_blocks + block * 4U, e, 4)) return false;
        uint32_t ent = di_le32(e);
        if (ent == 0xFFFFFFFFU || ent == 0xFFFFFFFEU) { memset(dst + done, 0, take); done += take; continue; }
        uint64_t poff = d->vdi_off_data + (uint64_t)ent * stride + d->vdi_block_extra + in;
        if (!di_rd_pad(d->f, d->file_len, poff, dst + done, take)) return false;
        done += take;
    }
    return true;
}
static bool di_read(void *user, uint64_t off, void *dst, size_t len) {
    disk_img_t *d = (disk_img_t *)user;
    if (!d || off > d->virtual_size || len > d->virtual_size - off) return false;
    if (!len) return true;
    if (d->format == OCRISCV_DISK_IMG_GZIP) {
        if (off + len > d->mem_len) return false;
        memcpy(dst, d->mem + off, len); return true;
    }
    if (d->format == OCRISCV_DISK_IMG_RAW) return di_rd_pad(d->f, d->file_len, off, dst, len);
    if (d->format == OCRISCV_DISK_IMG_QCOW2) return di_qcow_read(d, off, (uint8_t *)dst, len);
    if (d->format == OCRISCV_DISK_IMG_VHD) return di_vhd_read(d, off, (uint8_t *)dst, len);
    if (d->format == OCRISCV_DISK_IMG_VHDX) return di_vhdx_read(d, off, (uint8_t *)dst, len);
    if (d->format == OCRISCV_DISK_IMG_VMDK) return di_vmdk_read(d, off, (uint8_t *)dst, len);
    if (d->format == OCRISCV_DISK_IMG_VDI) return di_vdi_read(d, off, (uint8_t *)dst, len);
    return false;
}
static bool di_write(void *user, uint64_t off, const void *src, size_t len) {
    disk_img_t *d = (disk_img_t *)user;
    if (!d || d->format != OCRISCV_DISK_IMG_RAW || off > d->virtual_size || len > d->virtual_size - off) return false;
    return fseeko(d->f, (off_t)off, SEEK_SET) == 0 && fwrite(src, 1, len, d->f) == len;
}
static bool di_flush(void *user) { disk_img_t *d = (disk_img_t *)user; return d && d->f ? fflush(d->f) == 0 : false; }
static void di_destroy(void *user) {
    disk_img_t *d = (disk_img_t *)user; if (!d) return;
    if (d->f) fclose(d->f);
    free(d->mem); free(d->qc_l1); free(d);
}

/* ---------------- Format detection & probing ---------------- */
static bool di_magic(const uint8_t *p, size_t n, const char *s, size_t sl) { return n >= sl && memcmp(p, s, sl) == 0; }
static bool di_contains(const uint8_t *p, size_t n, const char *needle);
static int di_detect(FILE *f, uint64_t flen, uint8_t *hdr, size_t *hn, bool *vhd_footer, uint8_t footer[512]) {
    *hn = flen < 128 ? (size_t)flen : 128;
    memset(hdr, 0, 128);
    if (*hn && !di_rd(f, flen, 0, hdr, *hn)) return OCRISCV_DISK_IMG_UNKNOWN;
    *vhd_footer = false;
    if (flen >= 512 && di_rd(f, flen, flen - 512, footer, 512) && memcmp(footer, "conectix", 8) == 0) *vhd_footer = true;
    if (di_magic(hdr, *hn, "OCSVHD1\0", 8)) return OCRISCV_DISK_IMG_SVHD;
    if (*hn >= 4 && di_be32(hdr) == 0x514649FB) return OCRISCV_DISK_IMG_QCOW2;
    if (di_magic(hdr, *hn, "vhdxfile", 8)) return OCRISCV_DISK_IMG_VHDX;
    if (*hn >= 4 && di_le32(hdr) == 0x564D444BU) return OCRISCV_DISK_IMG_VMDK;
    if (*hn >= 0x44 && di_le32(hdr + 0x40) == 0xBEDA107FU) return OCRISCV_DISK_IMG_VDI;
    if (*vhd_footer) return OCRISCV_DISK_IMG_VHD;
    if (*hn >= 3 && hdr[0] == 0x1F && hdr[1] == 0x8B && hdr[2] == 0x08) return OCRISCV_DISK_IMG_GZIP;
    if (flen <= 65536 && (di_contains(hdr, *hn, "# Disk DescriptorFile") || di_contains(hdr, *hn, "createType=")))
        return OCRISCV_DISK_IMG_UNKNOWN;
    return OCRISCV_DISK_IMG_RAW;
}
static const uint8_t k_guid_bat[16] = {0x66,0x77,0xc2,0x2d,0x23,0xf6,0x00,0x42,0x9d,0x64,0x11,0x5e,0x9b,0xfd,0x4a,0x08};
static const uint8_t k_guid_meta[16] = {0x06,0xa2,0x7c,0x8b,0x90,0x47,0x9a,0x4b,0xb8,0xfe,0x57,0x5f,0x05,0x0f,0x88,0x6e};
static const uint8_t k_guid_fp[16] = {0x37,0x67,0xa1,0xca,0x36,0xfa,0x43,0x4d,0xb3,0xb6,0x33,0xf0,0xaa,0x44,0xe7,0x6b};
static const uint8_t k_guid_vsize[16] = {0x24,0x42,0xa5,0x2f,0x1b,0xcd,0x76,0x48,0xb2,0x11,0x5d,0xbe,0xd8,0x3b,0xf4,0xb8};
static const uint8_t k_guid_lss[16] = {0x1d,0xbf,0x41,0x81,0x6f,0xa9,0x09,0x47,0xba,0x47,0xf2,0x33,0xa8,0xfa,0xab,0x5f};
static const uint8_t k_guid_parent[16] = {0x2d,0x5f,0xd3,0xa8,0x0b,0xb3,0x4d,0x45,0xab,0xf7,0xd3,0xd8,0x48,0x34,0xab,0x0c};
static uint32_t di_crc32c(const uint8_t *p, size_t len, uint32_t crc) {
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0x82F63B78U & (0U - (crc & 1U)));
    }
    return ~crc;
}
static bool di_contains(const uint8_t *p, size_t n, const char *needle) {
    size_t m = strlen(needle); if (m > n) return false;
    for (size_t i = 0; i + m <= n; ++i) if (memcmp(p + i, needle, m) == 0) return true;
    return false;
}
static bool di_parse_vhdx(FILE *f, uint64_t flen, disk_img_t *d) {
    if (flen < 0x50000ULL) return false;
    /* Choose latest valid VHDX header (CRC32C-protected). */
    int64_t best_seq = 0; bool have_hdr = false;
    static const uint64_t hoff[2] = {0x10000ULL, 0x20000ULL};
    for (int hi = 0; hi < 2; ++hi) {
        if (hoff[hi] + 4096ULL > flen) continue;
        uint8_t hb[4096];
        if (!di_rd(f, flen, hoff[hi], hb, sizeof(hb)) || memcmp(hb, "head", 4) != 0) continue;
        uint32_t stored = di_le32(hb + 4);
        uint8_t saved[4]; memcpy(saved, hb + 4, 4); memset(hb + 4, 0, 4);
        uint32_t calc = di_crc32c(hb, sizeof(hb), 0);
        memcpy(hb + 4, saved, 4);
        if (calc != stored || di_le16(hb + 64) != 0 || di_le16(hb + 66) != 1) continue;
        for (int gi = 48; gi < 64; ++gi) if (hb[gi]) return false; /* active log */
        int64_t seq = (int64_t)di_le64(hb + 8);
        if (!have_hdr || seq > best_seq) { best_seq = seq; have_hdr = true; }
    }
    if (!have_hdr) return false;
    uint8_t *rt = (uint8_t *)malloc(65536);
    if (!rt) return false;
    bool rt_ok = false;
    static const uint64_t roff[2] = {0x30000ULL, 0x40000ULL};
    for (int ri = 0; ri < 2 && !rt_ok; ++ri) {
        if (roff[ri] + 65536ULL > flen || !di_rd(f, flen, roff[ri], rt, 65536)) continue;
        if (memcmp(rt, "regi", 4) != 0) continue;
        uint32_t stored = di_le32(rt + 4);
        uint8_t saved[4]; memcpy(saved, rt + 4, 4); memset(rt + 4, 0, 4);
        uint32_t calc = di_crc32c(rt, 65536, 0);
        memcpy(rt + 4, saved, 4);
        if (calc == stored) rt_ok = true;
    }
    if (!rt_ok) { free(rt); return false; }
    uint32_t n = di_le32(rt + 8); if (n > 2047) { free(rt); return false; }
    uint64_t bat_off = 0, bat_len = 0, meta_off = 0, meta_len = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const uint8_t *e = rt + 16 + i * 32;
        uint64_t off = di_le64(e + 16); uint32_t len = di_le32(e + 24); uint32_t req = di_le32(e + 28);
        if (memcmp(e, k_guid_bat, 16) == 0) { bat_off = off; bat_len = len; }
        else if (memcmp(e, k_guid_meta, 16) == 0) { meta_off = off; meta_len = len; }
        else if (req & 1U) { free(rt); return false; }
    }
    free(rt);
    if (bat_off < 0x100000ULL || bat_len == 0 || bat_off > flen - bat_len) return false;
    if (meta_off < 0x100000ULL || meta_len < 65536 || meta_len > 1048576 || meta_off > flen - meta_len) return false;
    uint8_t *meta = (uint8_t *)malloc((size_t)meta_len);
    if (!meta || !di_rd(f, flen, meta_off, meta, (size_t)meta_len) || memcmp(meta, "metadata", 8) != 0) { free(meta); return false; }
    uint16_t mn = di_le16(meta + 10);
    uint32_t block_size = 0, sector = 0; uint64_t vsize = 0; bool has_fp = false, has_vs = false, has_ls = false;
    for (uint16_t i = 0; i < mn; ++i) {
        const uint8_t *e = meta + 32 + (size_t)i * 32;
        uint32_t ioff = di_le32(e + 16), ilen = di_le32(e + 20), flags = di_le32(e + 24);
        uint64_t end = (uint64_t)ioff + ilen;
        if (end > meta_len) { free(meta); return false; }
        if (memcmp(e, k_guid_parent, 16) == 0) { free(meta); return false; }
        if (memcmp(e, k_guid_fp, 16) == 0) {
            if (ilen < 8) { free(meta); return false; }
            block_size = di_le32(meta + ioff); uint32_t fpf = di_le32(meta + ioff + 4);
            if (fpf & 2U) { free(meta); return false; }
            has_fp = true;
        } else if (memcmp(e, k_guid_vsize, 16) == 0) {
            if (ilen < 8) { free(meta); return false; }
            vsize = di_le64(meta + ioff); has_vs = true;
        } else if (memcmp(e, k_guid_lss, 16) == 0) {
            if (ilen < 4) { free(meta); return false; }
            sector = di_le32(meta + ioff); has_ls = true;
        } else if ((flags & 4U) != 0U) { free(meta); return false; }
    }
    free(meta);
    if (!has_fp || !has_vs || !has_ls || block_size < 1048576U || block_size > 256U*1024U*1024U || !di_pow2(block_size) ||
        (sector != 512 && sector != 4096) || vsize == 0 || vsize > DI_MAX_VIRTUAL) return false;
    d->virtual_size = vsize; d->vhdx_block_size = block_size; d->vhdx_sector = sector;
    d->vhdx_bat_off = bat_off; d->vhdx_bat_len = bat_len;
    return true;
}
static bool di_open_container(FILE *f, uint64_t flen, int fmt, disk_img_t *d) {
    uint8_t hdr[128];
    if (fmt == OCRISCV_DISK_IMG_RAW) {
        if (flen == 0 || flen > DI_MAX_VIRTUAL) return false;
        d->virtual_size = flen; return true;
    }
    if (fmt == OCRISCV_DISK_IMG_GZIP) {
        if (flen < 18 || flen > (1ULL << 31)) return false;
        uint8_t *comp = (uint8_t *)malloc((size_t)flen);
        if (!comp || !di_rd(f, flen, 0, comp, (size_t)flen)) { free(comp); return false; }
        uint8_t *mem = NULL; size_t mlen = 0;
        bool ok = di_inflate_gzip(comp, (size_t)flen, &mem, &mlen);
        free(comp);
        if (!ok || mlen == 0 || mlen > DI_MAX_VIRTUAL) { free(mem); return false; }
        d->mem = mem; d->mem_len = mlen; d->virtual_size = mlen; return true;
    }
    if (fmt == OCRISCV_DISK_IMG_QCOW2) {
        uint8_t h[104]; memset(h, 0, sizeof(h));
        if (!di_rd(f, flen, 0, h, flen < sizeof(h) ? (size_t)flen : sizeof(h)) || di_be32(h) != 0x514649FB) return false;
        uint32_t ver = di_be32(h + 4);
        if (ver != 2 && ver != 3) return false;
        if (ver == 3 && flen < 104) return false;
        if (di_be64(h + 8) != 0 || di_be32(h + 16) != 0) return false; /* no backing file */
        uint32_t cbits = di_be32(h + 20);
        if (cbits < 9 || cbits > 21) return false;
        uint64_t vsize = di_be64(h + 24);
        if (di_be32(h + 32) != 0) return false; /* encryption */
        uint32_t l1size = di_be32(h + 36);
        uint64_t l1off = di_be64(h + 40);
        if (vsize == 0 || vsize > DI_MAX_VIRTUAL || l1size == 0 || l1size > 1048576U) return false;
        if (ver == 3) { uint64_t inc = di_be64(h + 72); if (inc & 0x1EU) return false; }
        uint64_t l2bytes = (uint64_t)l1size * 8ULL;
        if (l1off > flen || l2bytes > flen - l1off) return false;
        uint8_t *raw = (uint8_t *)malloc((size_t)l2bytes);
        if (!raw || !di_rd(f, flen, l1off, raw, (size_t)l2bytes)) { free(raw); return false; }
        d->qc_l1 = (uint64_t *)malloc((size_t)l1size * sizeof(uint64_t));
        if (!d->qc_l1) { free(raw); return false; }
        for (uint32_t i = 0; i < l1size; ++i) d->qc_l1[i] = di_be64(raw + (size_t)i * 8);
        free(raw);
        d->qc_cluster_bits = cbits; d->qc_l1_off = l1off; d->qc_l1_size = l1size; d->virtual_size = vsize;
        return true;
    }
    if (fmt == OCRISCV_DISK_IMG_VHD) {
        uint8_t foot[512];
        if (!di_rd(f, flen, flen - 512, foot, 512) || memcmp(foot, "conectix", 8) != 0) return false;
        int type = (int)di_be32(foot + 60);
        uint64_t vsize = di_be64(foot + 48);
        if (vsize == 0 || vsize > DI_MAX_VIRTUAL || (type != 2 && type != 3)) return false;
        d->virtual_size = vsize; d->vhd_type = type;
        if (type == 3) {
            uint64_t doff = di_be64(foot + 16);
            uint8_t dyn[1024];
            if (doff > flen || !di_rd(f, flen, doff, dyn, sizeof(dyn)) || memcmp(dyn, "cxsparse", 8) != 0) return false;
            uint64_t table = di_be64(dyn + 16);
            uint32_t maxe = di_be32(dyn + 28), bs = di_be32(dyn + 32);
            if (bs < 512 || bs > 64U*1024U*1024U || !di_pow2(bs) || maxe == 0 || maxe > 4194304U) return false;
            if (table > flen || (uint64_t)maxe * 4ULL > flen - table) return false;
            d->vhd_table_off = table; d->vhd_max_entries = maxe; d->vhd_block_size = bs;
            uint64_t bm_raw = (bs / 512ULL + 7ULL) / 8ULL;
            d->vhd_bitmap_padded = (uint32_t)((bm_raw + 511ULL) & ~511ULL);
        }
        return true;
    }
    if (fmt == OCRISCV_DISK_IMG_VHDX) return di_parse_vhdx(f, flen, d);
    if (fmt == OCRISCV_DISK_IMG_VMDK) {
        uint8_t h[512];
        if (!di_rd(f, flen, 0, h, 512) || di_le32(h) != 0x564D444BU) return false;
        int ver = (int)di_le32(h + 4);
        if (ver < 1 || ver > 3) return false;
        uint32_t flags = di_le32(h + 8);
        uint64_t cap_sec = di_le64(h + 12), grain = di_le64(h + 20);
        uint32_t gtes = di_le32(h + 44);
        int64_t gd_off = (int64_t)di_le64(h + 56);
        if (gd_off == -1) {
            if (flen < 1024 || !di_rd(f, flen, flen - 1024, h, 512) || di_le32(h) != 0x564D444BU) return false;
            flags = di_le32(h + 8); cap_sec = di_le64(h + 12); grain = di_le64(h + 20); gtes = di_le32(h + 44); gd_off = (int64_t)di_le64(h + 56);
        }
        if (cap_sec == 0 || cap_sec > DI_MAX_VIRTUAL / 512ULL || grain == 0 || grain > 32768 || !di_pow2(grain) || gtes != 512 || gd_off <= 0) return false;
        bool comp = (flags & 0x10000U) != 0;
        uint16_t alg = di_le16(h + 77);
        if (comp && alg != 1) return false;
        if (!comp && alg != 0 && alg != 1) return false;
        uint64_t ng = (cap_sec + grain - 1) / grain, ngd = (ng + gtes - 1) / gtes;
        if (ngd > 4194304ULL || (uint64_t)gd_off > flen / 512ULL || (uint64_t)gd_off * 512ULL > flen || ngd * 4ULL > flen - (uint64_t)gd_off * 512ULL) return false;
        d->virtual_size = cap_sec * 512ULL; d->vmdk_compressed = comp; d->vmdk_grain_sectors = grain;
        d->vmdk_gtes_per_gt = gtes; d->vmdk_gd_off = (uint64_t)gd_off;
        return true;
    }
    if (fmt == OCRISCV_DISK_IMG_VDI) {
        uint8_t h[0x200];
        if (!di_rd(f, flen, 0, h, sizeof(h)) || di_le32(h + 0x40) != 0xBEDA107FU || di_le32(h + 0x44) != 0x00010001U) return false;
        uint32_t cb_hdr = di_le32(h + 0x48), img = di_le32(h + 0x4C);
        if (cb_hdr < 0x180 || (img != 1 && img != 2)) return false;
        for (int i = 0x1A8; i < 0x1C8; ++i) if (h[i]) return false;
        uint64_t off_blocks = di_le32(h + 0x154), off_data = di_le32(h + 0x158);
        uint64_t disk = di_le64(h + 0x170);
        uint32_t bs = di_le32(h + 0x178), extra = di_le32(h + 0x17C), blocks = di_le32(h + 0x180);
        if (disk == 0 || disk > DI_MAX_VIRTUAL || bs < 4096 || bs > 64U*1024U*1024U || !di_pow2(bs) || extra > 65536 || blocks == 0 || blocks > 4194304U) return false;
        uint64_t mapbytes = (uint64_t)blocks * 4ULL;
        if (off_blocks < 0x190 || off_blocks > flen || mapbytes > flen - off_blocks) return false;
        if (off_data < off_blocks + mapbytes || off_data > flen) return false;
        d->virtual_size = disk; d->vdi_off_blocks = off_blocks; d->vdi_off_data = off_data;
        d->vdi_block_size = bs; d->vdi_block_extra = extra; d->vdi_blocks = blocks;
        return true;
    }
    (void)hdr;
    return false;
}
bool ocriscv_disk_image_probe(const char *path, ocriscv_disk_image_info_t *out) {
    if (!path || !*path || !out) return false;
    memset(out, 0, sizeof(*out));
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    if (fseeko(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    off_t end = ftello(f);
    if (end <= 0) { fclose(f); return false; }
    uint64_t flen = (uint64_t)end;
    uint8_t hdr[128], foot[512]; size_t hn = 0; bool vhdf = false;
    int fmt = di_detect(f, flen, hdr, &hn, &vhdf, foot);
    out->format = (ocriscv_disk_image_format_t)fmt;
    bool ok = false;
    if (fmt == OCRISCV_DISK_IMG_SVHD) {
        uint8_t sh[64];
        if (di_rd(f, flen, 0, sh, 64) && memcmp(sh, "OCSVHD1\0", 8) == 0 && di_le32(sh + 8) == 1) {
            uint64_t cap = di_le64(sh + 16);
            if (cap > 0 && cap <= DI_MAX_VIRTUAL) { out->virtual_size_bytes = cap; ok = true; }
        }
    } else if (fmt == OCRISCV_DISK_IMG_RAW) {
        if (flen <= DI_MAX_VIRTUAL) { out->virtual_size_bytes = flen; ok = true; }
    } else if (fmt == OCRISCV_DISK_IMG_GZIP && hn >= 3) {
        uint8_t tr[4];
        if (flen >= 18 && di_rd(f, flen, flen - 4, tr, 4)) { out->virtual_size_bytes = di_le32(tr); ok = out->virtual_size_bytes > 0; }
    } else {
        disk_img_t *d = (disk_img_t *)calloc(1, sizeof(*d));
        if (d) {
            d->f = f; d->file_len = flen; d->format = fmt;
            ok = di_open_container(f, flen, fmt, d);
            if (ok) { out->virtual_size_bytes = d->virtual_size; free(d->qc_l1); free(d->mem); free(d); }
        }
    }
    fclose(f);
    out->exact_size = ok && fmt != OCRISCV_DISK_IMG_GZIP;
    out->read_only = fmt != OCRISCV_DISK_IMG_RAW && fmt != OCRISCV_DISK_IMG_SVHD;
    return ok;
}
ocriscv_block_backend_t *ocriscv_block_backend_open_image(const char *path, bool read_only,
                                                          ocriscv_disk_image_format_t *out_format) {
    if (!path || !*path) return NULL;
    if (out_format) *out_format = OCRISCV_DISK_IMG_UNKNOWN;
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    if (fseeko(f, 0, SEEK_END) != 0) { fclose(f); return NULL; }
    off_t end = ftello(f);
    if (end <= 0) { fclose(f); return NULL; }
    uint64_t flen = (uint64_t)end;
    uint8_t hdr[128], foot[512]; size_t hn = 0; bool vhdf = false;
    int fmt = di_detect(f, flen, hdr, &hn, &vhdf, foot);
    if (fmt == OCRISCV_DISK_IMG_SVHD) {
        fclose(f);
        ocriscv_block_backend_t *b = ocriscv_block_backend_svhd_create(path, 0, read_only);
        if (b && out_format) *out_format = OCRISCV_DISK_IMG_SVHD;
        return b;
    }
    if (fmt == OCRISCV_DISK_IMG_RAW) {
        fclose(f);
        ocriscv_block_backend_t *b = ocriscv_block_backend_file_create(path, read_only, -1);
        if (b && out_format) *out_format = OCRISCV_DISK_IMG_RAW;
        return b;
    }
    disk_img_t *d = (disk_img_t *)calloc(1, sizeof(*d));
    if (!d) { fclose(f); return NULL; }
    d->f = f; d->file_len = flen; d->format = fmt;
    if (!di_open_container(f, flen, fmt, d)) { di_destroy(d); return NULL; }
    ocriscv_block_backend_t *b = (ocriscv_block_backend_t *)calloc(1, sizeof(*b));
    if (!b) { di_destroy(d); return NULL; }
    b->user = d; b->size_bytes = d->virtual_size; b->read_only = true;
    b->read = di_read; b->write = read_only ? NULL : (fmt == OCRISCV_DISK_IMG_RAW ? di_write : NULL);
    b->flush = di_flush; b->destroy = di_destroy;
    if (out_format) *out_format = (ocriscv_disk_image_format_t)fmt;
    return b;
}
const char *ocriscv_disk_image_format_name(ocriscv_disk_image_format_t format) {
    switch (format) {
    case OCRISCV_DISK_IMG_RAW: return "raw";
    case OCRISCV_DISK_IMG_GZIP: return "gzip";
    case OCRISCV_DISK_IMG_SVHD: return "svhd";
    case OCRISCV_DISK_IMG_QCOW2: return "qcow2";
    case OCRISCV_DISK_IMG_VHD: return "vhd";
    case OCRISCV_DISK_IMG_VHDX: return "vhdx";
    case OCRISCV_DISK_IMG_VMDK: return "vmdk";
    case OCRISCV_DISK_IMG_VDI: return "vdi";
    default: return "unknown";
    }
}

uint8_t *ocriscv_gzip_decompress(const void *data, size_t len, size_t *out_len) {
    if (out_len != NULL) *out_len = 0U;
    if (data == NULL || len == 0U) return NULL;
    uint8_t *out = NULL;
    size_t ol = 0U;
    if (!di_inflate_gzip((const uint8_t *)data, len, &out, &ol)) return NULL;
    if (out_len != NULL) *out_len = ol;
    return out;
}

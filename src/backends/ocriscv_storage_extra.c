/* Pure-C sparse SVHD block backend and ISO9660 directory listing service. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "ocriscv_block_internal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define SVHD_MAGIC "OCSVHD1\0"
#define SVHD_VERSION 1U
#define SVHD_CHUNK_SIZE (64U * 1024U)
#define SVHD_L2_ENTRIES 512U
#define SVHD_HEADER_SIZE 64U
#define SVHD_MAX_CAPACITY (256ULL * 1024ULL * 1024ULL * 1024ULL)

typedef struct svhd_backend {
    FILE *f;
    uint64_t capacity;
    uint32_t total_chunks;
    uint32_t l1_entries;
    uint64_t l1_offset;
    uint64_t data_offset;
    uint64_t file_end;
    uint64_t *l1;
    uint64_t **l2;
    uint64_t allocated_chunks;
    bool read_only;
} svhd_backend_t;
static uint32_t svhd_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static uint64_t svhd_le64(const uint8_t *p) { return (uint64_t)svhd_le32(p) | ((uint64_t)svhd_le32(p + 4) << 32); }
static void svhd_wr32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void svhd_wr64(uint8_t *p, uint64_t v) { svhd_wr32(p, (uint32_t)v); svhd_wr32(p + 4, (uint32_t)(v >> 32)); }
static uint64_t svhd_align_up(uint64_t v, uint64_t a) { return (v + a - 1ULL) & ~(a - 1ULL); }
static bool svhd_seek(FILE *f, uint64_t off) { return fseeko(f, (off_t)off, SEEK_SET) == 0; }
static bool svhd_read_l2(svhd_backend_t *s, uint32_t l1_idx) {
    if (s->l2[l1_idx] != NULL) return true;
    if (s->l1[l1_idx] == 0) return true;
    uint64_t *l2 = (uint64_t *)calloc(SVHD_L2_ENTRIES, sizeof(uint64_t));
    if (!l2) return false;
    if (!svhd_seek(s->f, s->l1[l1_idx])) { free(l2); return false; }
    uint8_t buf[SVHD_L2_ENTRIES * 8];
    if (fread(buf, 1, sizeof(buf), s->f) != sizeof(buf)) { free(l2); return false; }
    for (uint32_t i = 0; i < SVHD_L2_ENTRIES; ++i) l2[i] = svhd_le64(buf + i * 8);
    s->l2[l1_idx] = l2;
    return true;
}
static uint64_t svhd_chunk_offset(svhd_backend_t *s, uint32_t chunk_idx, bool allocate) {
    uint32_t l1i = chunk_idx / SVHD_L2_ENTRIES, l2i = chunk_idx % SVHD_L2_ENTRIES;
    if (s->l1[l1i] == 0) {
        if (!allocate || s->read_only) return 0;
        uint64_t off = svhd_align_up(s->file_end, 4096);
        if (!svhd_seek(s->f, off)) return 0;
        uint8_t zero[SVHD_L2_ENTRIES * 8]; memset(zero, 0, sizeof(zero));
        if (fwrite(zero, 1, sizeof(zero), s->f) != sizeof(zero)) return 0;
        s->l1[l1i] = off;
        if (!svhd_seek(s->f, s->l1_offset + (uint64_t)l1i * 8ULL)) return 0;
        uint8_t raw[8]; svhd_wr64(raw, off);
        if (fwrite(raw, 1, 8, s->f) != 8) return 0;
        s->file_end = off + sizeof(zero);
    }
    if (!svhd_read_l2(s, l1i)) return 0;
    uint64_t *l2 = s->l2[l1i];
    if (l2[l2i] == 0 && allocate && !s->read_only) {
        uint64_t off = svhd_align_up(s->file_end, 4096);
        if (!svhd_seek(s->f, off)) return 0;
        uint8_t zero[SVHD_CHUNK_SIZE]; memset(zero, 0, sizeof(zero));
        if (fwrite(zero, 1, sizeof(zero), s->f) != sizeof(zero)) return 0;
        s->file_end = off + SVHD_CHUNK_SIZE;
        l2[l2i] = off;
        s->allocated_chunks++;
        if (!svhd_seek(s->f, s->l1[l1i] + (uint64_t)l2i * 8ULL)) return 0;
        uint8_t raw[8]; svhd_wr64(raw, off);
        if (fwrite(raw, 1, 8, s->f) != 8) return 0;
    }
    return l2[l2i];
}
static bool svhd_read(void *user, uint64_t offset, void *dst, size_t len) {
    svhd_backend_t *s = (svhd_backend_t *)user;
    if (!s || offset > s->capacity || (uint64_t)len > s->capacity - offset) return false;
    uint8_t *out = (uint8_t *)dst;
    size_t done = 0;
    while (done < len) {
        uint64_t cur = offset + done;
        uint32_t ci = (uint32_t)(cur / SVHD_CHUNK_SIZE);
        uint32_t in_chunk = (uint32_t)(cur % SVHD_CHUNK_SIZE);
        size_t step = SVHD_CHUNK_SIZE - in_chunk;
        if (step > len - done) step = len - done;
        uint64_t coff = svhd_chunk_offset(s, ci, false);
        if (coff == 0) { memset(out + done, 0, step); done += step; continue; }
        if (!svhd_seek(s->f, coff + in_chunk)) return false;
        size_t got = fread(out + done, 1, step, s->f);
        if (got < step) memset(out + done + got, 0, step - got);
        done += step;
    }
    return true;
}
static bool svhd_write(void *user, uint64_t offset, const void *src, size_t len) {
    svhd_backend_t *s = (svhd_backend_t *)user;
    if (!s || s->read_only || offset > s->capacity || (uint64_t)len > s->capacity - offset) return false;
    const uint8_t *in = (const uint8_t *)src;
    size_t done = 0;
    while (done < len) {
        uint64_t cur = offset + done;
        uint32_t ci = (uint32_t)(cur / SVHD_CHUNK_SIZE);
        uint32_t in_chunk = (uint32_t)(cur % SVHD_CHUNK_SIZE);
        size_t step = SVHD_CHUNK_SIZE - in_chunk;
        if (step > len - done) step = len - done;
        uint64_t coff = svhd_chunk_offset(s, ci, true);
        if (coff == 0 || !svhd_seek(s->f, coff + in_chunk)) return false;
        if (fwrite(in + done, 1, step, s->f) != step) return false;
        done += step;
    }
    return true;
}
static bool svhd_flush(void *user) {
    svhd_backend_t *s = (svhd_backend_t *)user;
    return s && (s->read_only || fflush(s->f) == 0);
}
static void svhd_destroy(void *user) {
    svhd_backend_t *s = (svhd_backend_t *)user;
    if (!s) return;
    if (s->f) fclose(s->f);
    if (s->l2) {
        for (uint32_t i = 0; i < s->l1_entries; ++i) free(s->l2[i]);
        free(s->l2);
    }
    free(s->l1); free(s);
}
ocriscv_block_backend_t *ocriscv_block_backend_svhd_create(const char *path, uint64_t capacity_bytes, bool read_only) {
    if (!path || !*path) return NULL;
    svhd_backend_t *s = (svhd_backend_t *)calloc(1, sizeof(*s));
    if (!s) return NULL;
    s->read_only = read_only;
    FILE *f = fopen(path, read_only ? "rb" : "r+b");
    bool created = false;
    if (!f && !read_only) { f = fopen(path, "w+b"); created = f != NULL; }
    if (!f) { free(s); return NULL; }
    s->f = f;
    if (created || (fseek(f, 0, SEEK_END) == 0 && ftell(f) == 0L)) {
        if (read_only || capacity_bytes == 0 || capacity_bytes > SVHD_MAX_CAPACITY) { fclose(f); free(s); return NULL; }
        s->capacity = capacity_bytes;
        s->total_chunks = (uint32_t)((capacity_bytes + SVHD_CHUNK_SIZE - 1) / SVHD_CHUNK_SIZE);
        s->l1_entries = (s->total_chunks + SVHD_L2_ENTRIES - 1) / SVHD_L2_ENTRIES;
        s->l1_offset = SVHD_HEADER_SIZE;
        s->data_offset = svhd_align_up(s->l1_offset + (uint64_t)s->l1_entries * 8ULL, 4096);
        s->file_end = s->data_offset;
        s->l1 = (uint64_t *)calloc(s->l1_entries, sizeof(uint64_t));
        s->l2 = (uint64_t **)calloc(s->l1_entries, sizeof(uint64_t *));
        if (!s->l1 || !s->l2) { fclose(f); free(s->l1); free(s->l2); free(s); return NULL; }
        uint8_t hdr[SVHD_HEADER_SIZE]; memset(hdr, 0, sizeof(hdr));
        memcpy(hdr, SVHD_MAGIC, 8); svhd_wr32(hdr + 8, SVHD_VERSION); svhd_wr32(hdr + 12, SVHD_CHUNK_SIZE);
        svhd_wr64(hdr + 16, capacity_bytes); svhd_wr32(hdr + 24, s->l1_entries); svhd_wr32(hdr + 28, SVHD_L2_ENTRIES);
        svhd_wr64(hdr + 32, s->l1_offset); svhd_wr64(hdr + 40, s->data_offset);
        if (fseeko(f, 0, SEEK_SET) != 0 || fwrite(hdr, 1, sizeof(hdr), f) != sizeof(hdr) ||
            (s->l1_entries > 0 && (fseeko(f, (off_t)s->data_offset - 1, SEEK_SET) != 0 || fputc(0, f) == EOF))) {
            fclose(f); free(s->l1); free(s->l2); free(s); return NULL;
        }
        fflush(f);
    } else {
        uint8_t hdr[SVHD_HEADER_SIZE];
        if (fseeko(f, 0, SEEK_SET) != 0 || fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr) ||
            memcmp(hdr, SVHD_MAGIC, 8) != 0 || svhd_le32(hdr + 8) != SVHD_VERSION) {
            fclose(f); free(s); return NULL;
        }
        uint32_t chunk_size = svhd_le32(hdr + 12);
        uint64_t capacity = svhd_le64(hdr + 16);
        uint32_t l1_entries = svhd_le32(hdr + 24), l2_entries = svhd_le32(hdr + 28);
        uint64_t l1_off = svhd_le64(hdr + 32), data_off = svhd_le64(hdr + 40);
        if (chunk_size != SVHD_CHUNK_SIZE || l2_entries != SVHD_L2_ENTRIES || capacity == 0 || capacity > SVHD_MAX_CAPACITY ||
            l1_entries != (uint32_t)(((capacity + SVHD_CHUNK_SIZE - 1) / SVHD_CHUNK_SIZE + SVHD_L2_ENTRIES - 1) / SVHD_L2_ENTRIES) ||
            l1_off < SVHD_HEADER_SIZE || data_off < l1_off + (uint64_t)l1_entries * 8ULL) {
            fclose(f); free(s); return NULL;
        }
        s->capacity = capacity; s->total_chunks = (uint32_t)((capacity + SVHD_CHUNK_SIZE - 1) / SVHD_CHUNK_SIZE);
        s->l1_entries = l1_entries; s->l1_offset = l1_off; s->data_offset = data_off;
        s->l1 = (uint64_t *)calloc(l1_entries, sizeof(uint64_t));
        s->l2 = (uint64_t **)calloc(l1_entries, sizeof(uint64_t *));
        if (!s->l1 || !s->l2) { fclose(f); free(s->l1); free(s->l2); free(s); return NULL; }
        if (!svhd_seek(f, l1_off)) { fclose(f); free(s->l1); free(s->l2); free(s); return NULL; }
        uint64_t max_end = data_off;
        for (uint32_t i = 0; i < l1_entries; ++i) {
            uint8_t raw[8];
            if (fread(raw, 1, 8, f) != 8) { fclose(f); free(s->l1); free(s->l2); free(s); return NULL; }
            s->l1[i] = svhd_le64(raw);
            if (s->l1[i] != 0) {
                if (!svhd_read_l2(s, i)) { fclose(f); free(s->l1); free(s->l2); free(s); return NULL; }
                for (uint32_t j = 0; j < SVHD_L2_ENTRIES; ++j) {
                    if (s->l2[i][j]) {
                        s->allocated_chunks++;
                        uint64_t end = s->l2[i][j] + SVHD_CHUNK_SIZE;
                        if (end > max_end) max_end = end;
                    }
                }
            }
        }
        if (!read_only) {
            fseeko(f, 0, SEEK_END);
            off_t end = ftello(f);
            if (end > 0 && (uint64_t)end > max_end) max_end = (uint64_t)end;
        }
        s->file_end = svhd_align_up(max_end, 4096);
    }
    ocriscv_block_backend_t *b = (ocriscv_block_backend_t *)calloc(1, sizeof(*b));
    if (!b) { svhd_destroy(s); return NULL; }
    b->user = s; b->size_bytes = s->capacity; b->read_only = read_only;
    b->read = svhd_read; b->write = svhd_write; b->flush = svhd_flush; b->destroy = svhd_destroy;
    return b;
}
uint64_t ocriscv_block_backend_svhd_allocated_chunks(const ocriscv_block_backend_t *backend) {
    if (!backend || backend->destroy != svhd_destroy) return 0;
    return ((const svhd_backend_t *)backend->user)->allocated_chunks;
}

/* ---------------- ISO9660 listing ---------------- */
static uint32_t iso_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static bool iso_read_at(FILE *f, uint64_t off, void *dst, size_t len) {
    return fseeko(f, (off_t)off, SEEK_SET) == 0 && fread(dst, 1, len, f) == len;
}
static bool iso_find_entry(FILE *f, uint32_t dir_lba, uint32_t dir_size, const char *name,
                           uint32_t *out_lba, uint32_t *out_size, bool *out_dir) {
    uint8_t *buf = (uint8_t *)malloc(dir_size ? dir_size : 2048U);
    if (!buf) return false;
    if (!iso_read_at(f, (uint64_t)dir_lba * 2048ULL, buf, dir_size ? dir_size : 2048U)) { free(buf); return false; }
    size_t pos = 0; bool found = false;
    while (pos < dir_size) {
        uint8_t rl = buf[pos];
        if (rl == 0) { pos = ((pos / 2048U) + 1U) * 2048U; continue; }
        if (pos + rl > dir_size) break;
        const uint8_t *r = buf + pos;
        uint32_t lba = iso_le32(r + 2), size = iso_le32(r + 10);
        uint8_t flags = r[25], nl = r[32];
        if (nl > 0 && pos + 33U + nl <= dir_size) {
            const uint8_t *nm = r + 33;
            if (!(nl == 1 && (nm[0] == 0 || nm[0] == 1))) {
                char tmp[256]; size_t len = nl < sizeof(tmp) - 1 ? nl : sizeof(tmp) - 1;
                for (size_t i = 0; i < len; ++i) tmp[i] = (char)nm[i];
                tmp[len] = 0;
                char *semi = strchr(tmp, ';'); if (semi) *semi = 0;
                while (len > 0 && (tmp[len-1] == '.' || tmp[len-1] == ' ')) tmp[--len] = 0;
                if (strcasecmp(tmp, name) == 0) {
                    *out_lba = lba; *out_size = size; *out_dir = (flags & 2U) != 0U; found = true; break;
                }
            }
        }
        pos += rl;
    }
    free(buf); return found;
}
int ocriscv_iso9660_list(const char *iso_path, const char *dir_path, ocriscv_iso_entry_t *out, size_t max_entries) {
    if (!iso_path) return -1;
    FILE *f = fopen(iso_path, "rb");
    if (!f) return -1;
    uint8_t pvd[2048];
    if (!iso_read_at(f, 16ULL * 2048ULL, pvd, sizeof(pvd)) || memcmp(pvd + 1, "CD001", 5) != 0) { fclose(f); return -1; }
    const uint8_t *root = pvd + 156;
    uint32_t dir_lba = iso_le32(root + 2), dir_size = iso_le32(root + 10);
    const char *p = dir_path ? dir_path : "";
    while (*p == '/') p++;
    while (*p) {
        char comp[256]; size_t n = 0;
        while (*p && *p != '/' && n + 1 < sizeof(comp)) comp[n++] = *p++;
        comp[n] = 0; while (*p == '/') p++;
        uint32_t nl = 0, ns = 0; bool nd = false;
        if (!iso_find_entry(f, dir_lba, dir_size, comp, &nl, &ns, &nd) || !nd) { fclose(f); return -1; }
        dir_lba = nl; dir_size = ns;
    }
    uint8_t *buf = (uint8_t *)malloc(dir_size ? dir_size : 2048U);
    if (!buf) { fclose(f); return -1; }
    if (!iso_read_at(f, (uint64_t)dir_lba * 2048ULL, buf, dir_size ? dir_size : 2048U)) { free(buf); fclose(f); return -1; }
    int count = 0; size_t pos = 0;
    while (pos < dir_size) {
        uint8_t rl = buf[pos];
        if (rl == 0) { pos = ((pos / 2048U) + 1U) * 2048U; continue; }
        if (pos + rl > dir_size) break;
        const uint8_t *r = buf + pos; pos += rl;
        uint8_t nl = r[32];
        if (nl == 1) continue;
        if (nl > 0 && (size_t)rl >= 33U + nl) {
            ocriscv_iso_entry_t e; memset(&e, 0, sizeof(e));
            size_t cp = nl < sizeof(e.name) - 1 ? nl : sizeof(e.name) - 1;
            for (size_t i = 0; i < cp; ++i) e.name[i] = (char)r[33 + i];
            e.name[cp] = 0; char *semi = strchr(e.name, ';'); if (semi) *semi = 0;
            size_t len = strlen(e.name); while (len > 0 && (e.name[len-1] == '.' || e.name[len-1] == ' ')) e.name[--len] = 0;
            e.is_dir = (r[25] & 2U) != 0U; e.lba = iso_le32(r + 2); e.size = iso_le32(r + 10);
            if (out && (size_t)count < max_entries) out[count] = e;
            count++;
        }
    }
    free(buf); fclose(f);
    return count;
}

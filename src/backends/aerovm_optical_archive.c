/* Pure-C optical disc archive core (OCDA v1 wire format compatible with Java).
 * Stores normalized directories/files, supports burn/append/mkdir/delete/list/read, and
 * zlib-compressed encode/decode using the pure-C stored-block compressor/inflater. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "aerovm_platform_internal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define OA_MAX_PATH 1024
#define OA_MAX_FILE_BYTES (16U * 1024U * 1024U)
#define OA_MAX_ENTRIES 65536
#define OA_MAGIC 0x4F434441U

typedef struct oa_file { char *path; uint8_t *data; size_t len; uint64_t mtime; } oa_file_t;
typedef struct oa_dir { char *path; uint64_t mtime; } oa_dir_t;
struct aerovm_optical_archive {
    oa_file_t *files; int file_count, file_cap;
    oa_dir_t *dirs; int dir_count, dir_cap;
    uint64_t used_bytes;
};
static char *oa_strdup(const char *s) {
    size_t n = strlen(s) + 1U; char *p = (char *)malloc(n);
    if (p) memcpy(p, s, n);
    return p;
}
static bool oa_normalize(const char *raw, char *out, size_t cap) {
    if (!raw || !out) return false;
    for (const char *p = raw; *p; ++p) if (*p == '\0') return false;
    char tmp[OA_MAX_PATH]; size_t tl = 0;
    const char *p = raw;
    while (*p) {
        while (*p == '/' || *p == '\\') p++;
        if (!*p) break;
        const char *s = p; while (*p && *p != '/' && *p != '\\') p++;
        size_t l = (size_t)(p - s);
        if (l == 1 && s[0] == '.') continue;
        if (l == 2 && s[0] == '.' && s[1] == '.') {
            if (tl == 0) return false;
            while (tl > 0 && tmp[tl - 1] != '/') tl--;
            if (tl > 0) tl--;
            continue;
        }
        if (tl + (tl ? 1 : 0) + l >= sizeof(tmp)) return false;
        if (tl) tmp[tl++] = '/';
        memcpy(tmp + tl, s, l); tl += l;
    }
    if (tl >= cap) return false;
    memcpy(out, tmp, tl); out[tl] = 0;
    return true;
}
static bool oa_has_dir(const aerovm_optical_archive_t *a, const char *path) {
    for (int i = 0; i < a->dir_count; ++i) if (strcmp(a->dirs[i].path, path) == 0) return true;
    return false;
}
static int oa_find_file(const aerovm_optical_archive_t *a, const char *path) {
    for (int i = 0; i < a->file_count; ++i) if (strcmp(a->files[i].path, path) == 0) return i;
    return -1;
}
static int oa_find_dir(const aerovm_optical_archive_t *a, const char *path) {
    for (int i = 0; i < a->dir_count; ++i) if (strcmp(a->dirs[i].path, path) == 0) return i;
    return -1;
}
static bool oa_ensure_parents(aerovm_optical_archive_t *a, const char *path, uint64_t mtime) {
    char tmp[OA_MAX_PATH]; size_t l = strlen(path); if (l >= sizeof(tmp)) return false;
    memcpy(tmp, path, l + 1);
    for (size_t i = 0; tmp[i]; ++i) {
        if (tmp[i] == '/') {
            tmp[i] = 0;
            if (tmp[0] && !oa_has_dir(a, tmp)) {
                if (!aerovm_optical_archive_mkdir(a, tmp, mtime)) return false;
            }
            tmp[i] = '/';
        }
    }
    return true;
}
static bool oa_add_dir(aerovm_optical_archive_t *a, const char *path, uint64_t mtime) {
    if (!path[0] || oa_has_dir(a, path)) return true;
    if (oa_find_file(a, path) >= 0) return false;
    if (a->dir_count >= OA_MAX_ENTRIES) return false;
    if (a->dir_count == a->dir_cap) {
        int nc = a->dir_cap ? a->dir_cap * 2 : 16;
        oa_dir_t *nd = (oa_dir_t *)realloc(a->dirs, (size_t)nc * sizeof(oa_dir_t));
        if (!nd) return false;
        a->dirs = nd;
        a->dir_cap = nc;
    }
    char *copy = oa_strdup(path); if (!copy) return false;
    a->dirs[a->dir_count].path = copy; a->dirs[a->dir_count].mtime = mtime; a->dir_count++;
    return true;
}
aerovm_optical_archive_t *aerovm_optical_archive_create(void) { return (aerovm_optical_archive_t *)calloc(1, sizeof(aerovm_optical_archive_t)); }
void aerovm_optical_archive_destroy(aerovm_optical_archive_t *a) {
    if (!a) return;
    for (int i = 0; i < a->file_count; ++i) { free(a->files[i].path); free(a->files[i].data); }
    for (int i = 0; i < a->dir_count; ++i) free(a->dirs[i].path);
    free(a->files); free(a->dirs); free(a);
}
void aerovm_optical_archive_erase(aerovm_optical_archive_t *a) {
    if (!a) return;
    for (int i = 0; i < a->file_count; ++i) { free(a->files[i].path); free(a->files[i].data); }
    for (int i = 0; i < a->dir_count; ++i) free(a->dirs[i].path);
    a->file_count = 0; a->dir_count = 0; a->used_bytes = 0;
}
bool aerovm_optical_archive_mkdir(aerovm_optical_archive_t *a, const char *raw_path, uint64_t mtime) {
    if (!a || !raw_path) return false;
    char norm[OA_MAX_PATH]; if (!oa_normalize(raw_path, norm, sizeof(norm))) return false;
    if (!norm[0]) return true;
    if (oa_find_file(a, norm) >= 0) return false;
    if (!oa_ensure_parents(a, norm, mtime)) return false;
    return oa_add_dir(a, norm, mtime);
}
bool aerovm_optical_archive_burn_file(aerovm_optical_archive_t *a, const char *raw_path, const void *data,
                                       size_t len, uint64_t mtime) {
    if (!a || !raw_path || len > OA_MAX_FILE_BYTES || (!data && len)) return false;
    char norm[OA_MAX_PATH]; if (!oa_normalize(raw_path, norm, sizeof(norm)) || !norm[0]) return false;
    if (oa_has_dir(a, norm)) return false;
    if (!oa_ensure_parents(a, norm, mtime)) return false;
    int idx = oa_find_file(a, norm);
    uint8_t *copy = (uint8_t *)malloc(len ? len : 1U);
    if (!copy) return false;
    if (len) memcpy(copy, data, len);
    if (idx >= 0) {
        a->used_bytes -= a->files[idx].len;
        free(a->files[idx].data); a->files[idx].data = copy; a->files[idx].len = len; a->files[idx].mtime = mtime;
        a->used_bytes += len; return true;
    }
    if (a->file_count >= OA_MAX_ENTRIES) { free(copy); return false; }
    if (a->file_count == a->file_cap) {
        int nc = a->file_cap ? a->file_cap * 2 : 16;
        oa_file_t *nf = (oa_file_t *)realloc(a->files, (size_t)nc * sizeof(oa_file_t));
        if (!nf) { free(copy); return false; } a->files = nf; a->file_cap = nc;
    }
    char *pcopy = oa_strdup(norm); if (!pcopy) { free(copy); return false; }
    a->files[a->file_count].path = pcopy; a->files[a->file_count].data = copy;
    a->files[a->file_count].len = len; a->files[a->file_count].mtime = mtime; a->file_count++;
    a->used_bytes += len;
    return true;
}
bool aerovm_optical_archive_append_file(aerovm_optical_archive_t *a, const char *raw_path, const void *data,
                                         size_t len, uint64_t mtime) {
    if (!a || !raw_path || (!data && len)) return false;
    char norm[OA_MAX_PATH]; if (!oa_normalize(raw_path, norm, sizeof(norm)) || !norm[0]) return false;
    if (oa_has_dir(a, norm)) return false;
    int idx = oa_find_file(a, norm);
    if (idx < 0) return aerovm_optical_archive_burn_file(a, norm, data, len, mtime);
    size_t old = a->files[idx].len;
    if (len > OA_MAX_FILE_BYTES - old) return false;
    uint8_t *nb = (uint8_t *)realloc(a->files[idx].data, old + len ? old + len : 1U);
    if (!nb) return false;
    if (len) memcpy(nb + old, data, len);
    a->files[idx].data = nb; a->files[idx].len = old + len; a->files[idx].mtime = mtime;
    a->used_bytes += len;
    return true;
}
static bool oa_path_is_prefix(const char *path, const char *prefix) {
    size_t l = strlen(prefix); return strncmp(path, prefix, l) == 0 && (path[l] == 0 || path[l] == '/');
}
bool aerovm_optical_archive_delete(aerovm_optical_archive_t *a, const char *raw_path) {
    if (!a || !raw_path) return false;
    char norm[OA_MAX_PATH]; if (!oa_normalize(raw_path, norm, sizeof(norm))) return false;
    if (!norm[0]) return false;
    int idx = oa_find_file(a, norm);
    if (idx >= 0) {
        a->used_bytes -= a->files[idx].len;
        free(a->files[idx].path); free(a->files[idx].data);
        memmove(&a->files[idx], &a->files[idx + 1], (size_t)(a->file_count - idx - 1) * sizeof(oa_file_t));
        a->file_count--; return true;
    }
    idx = oa_find_dir(a, norm);
    if (idx >= 0) {
        for (int i = a->file_count - 1; i >= 0; --i) if (oa_path_is_prefix(a->files[i].path, norm)) {
            a->used_bytes -= a->files[i].len; free(a->files[i].path); free(a->files[i].data);
            memmove(&a->files[i], &a->files[i + 1], (size_t)(a->file_count - i - 1) * sizeof(oa_file_t)); a->file_count--;
        }
        for (int i = a->dir_count - 1; i >= 0; --i) if (oa_path_is_prefix(a->dirs[i].path, norm)) {
            free(a->dirs[i].path);
            memmove(&a->dirs[i], &a->dirs[i + 1], (size_t)(a->dir_count - i - 1) * sizeof(oa_dir_t)); a->dir_count--;
        }
        return true;
    }
    return false;
}
uint64_t aerovm_optical_archive_used_bytes(const aerovm_optical_archive_t *a) { return a ? a->used_bytes : 0; }
int aerovm_optical_archive_file_count(const aerovm_optical_archive_t *a) { return a ? a->file_count : 0; }
int aerovm_optical_archive_dir_count(const aerovm_optical_archive_t *a) { return a ? a->dir_count : 0; }
bool aerovm_optical_archive_exists(aerovm_optical_archive_t *a, const char *raw_path) {
    if (!a || !raw_path) return false;
    char norm[OA_MAX_PATH]; if (!oa_normalize(raw_path, norm, sizeof(norm))) return false;
    if (!norm[0]) return true;
    return oa_has_dir(a, norm) || oa_find_file(a, norm) >= 0;
}
bool aerovm_optical_archive_is_dir(aerovm_optical_archive_t *a, const char *raw_path) {
    if (!a || !raw_path) return false;
    char norm[OA_MAX_PATH]; if (!oa_normalize(raw_path, norm, sizeof(norm))) return false;
    return !norm[0] || oa_has_dir(a, norm);
}
int aerovm_optical_archive_list(aerovm_optical_archive_t *a, const char *raw_dir,
                                 aerovm_optical_archive_entry_t *out, int max) {
    if (!a || !out || max <= 0) return -1;
    char norm[OA_MAX_PATH]; if (!oa_normalize(raw_dir ? raw_dir : "/", norm, sizeof(norm))) return -1;
    size_t plen = strlen(norm); int n = 0;
    for (int i = 0; i < a->dir_count; ++i) {
        const char *p = a->dirs[i].path;
        if (plen && (strncmp(p, norm, plen) != 0 || p[plen] != '/')) continue;
        const char *rest = plen ? p + plen + 1 : p;
        if (!*rest || strchr(rest, '/')) continue;
        if (n < max) { memset(&out[n], 0, sizeof(out[n])); snprintf(out[n].name, sizeof(out[n].name), "%s", rest);
            out[n].is_dir = true; out[n].size = 0; out[n].mtime = a->dirs[i].mtime; }
        n++;
    }
    for (int i = 0; i < a->file_count; ++i) {
        const char *p = a->files[i].path;
        if (plen && (strncmp(p, norm, plen) != 0 || p[plen] != '/')) continue;
        const char *rest = plen ? p + plen + 1 : p;
        if (!*rest || strchr(rest, '/')) continue;
        if (n < max) { memset(&out[n], 0, sizeof(out[n])); snprintf(out[n].name, sizeof(out[n].name), "%s", rest);
            out[n].is_dir = false; out[n].size = a->files[i].len; out[n].mtime = a->files[i].mtime; }
        n++;
    }
    return n;
}
uint8_t *aerovm_optical_archive_read_file(aerovm_optical_archive_t *a, const char *raw_path, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (!a || !raw_path) return NULL;
    char norm[OA_MAX_PATH]; if (!oa_normalize(raw_path, norm, sizeof(norm))) return NULL;
    int idx = oa_find_file(a, norm); if (idx < 0) return NULL;
    size_t len = a->files[idx].len;
    uint8_t *buf = (uint8_t *)malloc(len ? len : 1U); if (!buf) return NULL;
    if (len) memcpy(buf, a->files[idx].data, len);
    if (out_len) *out_len = len;
    return buf;
}
static bool oa_wr32(uint8_t **p, size_t *rem, uint32_t v) {
    if (*rem < 4) return false;
    (*p)[0]=(uint8_t)(v>>24); (*p)[1]=(uint8_t)(v>>16); (*p)[2]=(uint8_t)(v>>8); (*p)[3]=(uint8_t)v;
    *p+=4; *rem-=4;
    return true;
}
static bool oa_wr16(uint8_t **p, size_t *rem, uint16_t v) {
    if (*rem < 2) return false;
    (*p)[0]=(uint8_t)(v>>8); (*p)[1]=(uint8_t)v;
    *p+=2; *rem-=2;
    return true;
}
static bool oa_wr64(uint8_t **p, size_t *rem, uint64_t v) {
    return oa_wr32(p, rem, (uint32_t)(v >> 32)) && oa_wr32(p, rem, (uint32_t)v);
}
static bool oa_wrutf(uint8_t **p, size_t *rem, const char *s) {
    size_t l = strlen(s);
    if (l > 65535) return false;
    if (!oa_wr16(p, rem, (uint16_t)l)) return false;
    if (*rem < l) return false;
    memcpy(*p, s, l);
    *p += l; *rem -= l;
    return true;
}
uint8_t *aerovm_optical_archive_encode(const aerovm_optical_archive_t *a, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (!a) return NULL;
    size_t cap = 16;
    for (int i = 0; i < a->dir_count; ++i) cap += 2 + strlen(a->dirs[i].path) + 8;
    for (int i = 0; i < a->file_count; ++i) cap += 2 + strlen(a->files[i].path) + 8 + 4 + a->files[i].len;
    uint8_t *raw = (uint8_t *)malloc(cap); if (!raw) return NULL;
    uint8_t *p = raw; size_t rem = cap;
    bool ok = oa_wr32(&p,&rem,OA_MAGIC) && oa_wr16(&p,&rem,1) && oa_wr32(&p,&rem,(uint32_t)a->dir_count);
    for (int i = 0; ok && i < a->dir_count; ++i) ok = oa_wrutf(&p,&rem,a->dirs[i].path) && oa_wr64(&p,&rem,a->dirs[i].mtime);
    if (ok) ok = oa_wr32(&p,&rem,(uint32_t)a->file_count);
    for (int i = 0; ok && i < a->file_count; ++i) {
        ok = oa_wrutf(&p,&rem,a->files[i].path) && oa_wr64(&p,&rem,a->files[i].mtime) && oa_wr32(&p,&rem,(uint32_t)a->files[i].len);
        if (ok) { if (rem < a->files[i].len) { ok = false; break; } if (a->files[i].len) memcpy(p, a->files[i].data, a->files[i].len); p += a->files[i].len; rem -= a->files[i].len; }
    }
    if (!ok) { free(raw); return NULL; }
    size_t rawlen = (size_t)(p - raw);
    size_t clen = 0; uint8_t *comp = aerovm_zlib_compress_stored(raw, rawlen, &clen); free(raw);
    if (comp && out_len) *out_len = clen;
    return comp;
}
static bool oa_rd32(const uint8_t **p, size_t *rem, uint32_t *out) {
    if (*rem < 4) return false;
    *out = ((uint32_t)(*p)[0]<<24)|((uint32_t)(*p)[1]<<16)|((uint32_t)(*p)[2]<<8)|(*p)[3];
    *p+=4; *rem-=4;
    return true;
}
static bool oa_rd16(const uint8_t **p, size_t *rem, uint16_t *out) {
    if (*rem < 2) return false;
    *out = (uint16_t)(((*p)[0]<<8)|(*p)[1]);
    *p+=2; *rem-=2;
    return true;
}
static bool oa_rd64(const uint8_t **p, size_t *rem, uint64_t *out) {
    uint32_t hi, lo; if (!oa_rd32(p,rem,&hi)||!oa_rd32(p,rem,&lo)) return false; *out=((uint64_t)hi<<32)|lo; return true;
}
static bool oa_rdutf(const uint8_t **p, size_t *rem, char *out, size_t cap) {
    uint16_t l; if (!oa_rd16(p,rem,&l) || *rem < l || l >= cap) return false;
    memcpy(out, *p, l); out[l] = 0; *p += l; *rem -= l; return true;
}
bool aerovm_optical_archive_decode(aerovm_optical_archive_t *a, const uint8_t *data, size_t len) {
    if (!a || !data || len < 6) return false;
    size_t rawlen = 0;
    uint8_t *raw = aerovm_zlib_decompress(data, len, &rawlen, 128U * 1024U * 1024U);
    if (!raw) return false;
    const uint8_t *p = raw; size_t rem = rawlen;
    uint32_t magic = 0, dc = 0, fc = 0; uint16_t ver = 0;
    if (!oa_rd32(&p,&rem,&magic)||!oa_rd16(&p,&rem,&ver)||magic!=OA_MAGIC||ver!=1||!oa_rd32(&p,&rem,&dc)||dc>OA_MAX_ENTRIES) { free(raw); return false; }
    aerovm_optical_archive_t *tmp = aerovm_optical_archive_create();
    if (!tmp) { free(raw); return false; }
    bool ok = true;
    for (uint32_t i = 0; ok && i < dc; ++i) {
        char path[OA_MAX_PATH]; uint64_t mt = 0;
        ok = oa_rdutf(&p,&rem,path,sizeof(path)) && oa_rd64(&p,&rem,&mt);
        if (ok) { char norm[OA_MAX_PATH]; if (!oa_normalize(path,norm,sizeof(norm))) ok=false; else if (norm[0]) ok = oa_ensure_parents(tmp,norm,mt) && oa_add_dir(tmp,norm,mt); }
    }
    if (ok) ok = oa_rd32(&p,&rem,&fc) && fc <= OA_MAX_ENTRIES;
    for (uint32_t i = 0; ok && i < fc; ++i) {
        char path[OA_MAX_PATH]; uint64_t mt = 0; uint32_t flen = 0;
        ok = oa_rdutf(&p,&rem,path,sizeof(path)) && oa_rd64(&p,&rem,&mt) && oa_rd32(&p,&rem,&flen) && flen <= OA_MAX_FILE_BYTES && rem >= flen;
        if (ok) { char norm[OA_MAX_PATH]; if (!oa_normalize(path,norm,sizeof(norm)) || !norm[0]) ok=false; else ok = aerovm_optical_archive_burn_file(tmp,norm,p,flen,mt); p += flen; rem -= flen; }
    }
    free(raw);
    if (!ok) { aerovm_optical_archive_destroy(tmp); return false; }
    /* Commit decoded archive. */
    aerovm_optical_archive_erase(a);
    a->files = tmp->files; a->file_count = tmp->file_count; a->file_cap = tmp->file_cap;
    a->dirs = tmp->dirs; a->dir_count = tmp->dir_count; a->dir_cap = tmp->dir_cap; a->used_bytes = tmp->used_bytes;
    free(tmp);
    return true;
}
bool aerovm_optical_archive_save_file(const aerovm_optical_archive_t *a, const char *path) {
    if (!a || !path) return false;
    size_t len = 0; uint8_t *blob = aerovm_optical_archive_encode(a, &len);
    if (!blob) return false;
    FILE *f = fopen(path, "wb"); bool ok = f && fwrite(blob, 1, len, f) == len;
    if (f && fclose(f) != 0) ok = false;
    free(blob); return ok;
}
bool aerovm_optical_archive_load_file(aerovm_optical_archive_t *a, const char *path) {
    if (!a || !path) return false;
    FILE *f = fopen(path, "rb"); if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    long end = ftell(f); if (end <= 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return false; }
    uint8_t *buf = (uint8_t *)malloc((size_t)end); if (!buf) { fclose(f); return false; }
    bool ok = fread(buf, 1, (size_t)end, f) == (size_t)end; fclose(f);
    if (ok) ok = aerovm_optical_archive_decode(a, buf, (size_t)end);
    free(buf); return ok;
}

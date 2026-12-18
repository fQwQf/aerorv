/* Pure-C ISO9660 read-only list/read over ocriscv_block_backend_t (optical/SCSI media). */
#include "ocriscv_platform_internal.h"
#include <stdlib.h>
#include <string.h>
#include <strings.h>

static uint32_t ib_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static bool ib_read(ocriscv_block_backend_t *be, uint64_t off, void *dst, size_t len) {
    return ocriscv_block_backend_read(be, off, dst, len);
}
static bool ib_name_eq(const uint8_t *name, uint8_t nlen, const char *target) {
    char tmp[256]; if (nlen >= sizeof(tmp)) return false;
    memcpy(tmp, name, nlen); tmp[nlen] = 0;
    char *semi = strchr(tmp, ';'); if (semi) *semi = 0;
    size_t len = strlen(tmp); while (len > 0 && (tmp[len-1] == '.' || tmp[len-1] == ' ')) tmp[--len] = 0;
    return strcasecmp(tmp, target) == 0;
}
static bool ib_find_entry(ocriscv_block_backend_t *be, uint32_t dir_lba, uint32_t dir_size, const char *name,
                          uint32_t *out_lba, uint32_t *out_size, bool *out_dir) {
    if (dir_size == 0) return false;
    uint8_t *buf = (uint8_t *)malloc(dir_size); if (!buf) return false;
    if (!ib_read(be, (uint64_t)dir_lba * 2048ULL, buf, dir_size)) { free(buf); return false; }
    size_t pos = 0; bool found = false;
    while (pos < dir_size) {
        uint8_t rl = buf[pos];
        if (rl == 0) { pos = ((pos / 2048U) + 1U) * 2048U; continue; }
        if (pos + rl > dir_size) break;
        const uint8_t *r = buf + pos;
        uint8_t nl = r[32];
        if (nl > 0 && pos + 33U + nl <= dir_size) {
            if (!(nl == 1 && (r[33] == 0 || r[33] == 1)) && ib_name_eq(r + 33, nl, name)) {
                *out_lba = ib_le32(r + 2); *out_size = ib_le32(r + 10); *out_dir = (r[25] & 2U) != 0;
                found = true; break;
            }
        }
        pos += rl;
    }
    free(buf); return found;
}
static bool ib_resolve(ocriscv_block_backend_t *be, const char *path, uint32_t *dir_lba, uint32_t *dir_size, bool *is_dir) {
    uint8_t pvd[2048];
    if (!ib_read(be, 16ULL * 2048ULL, pvd, sizeof(pvd)) || memcmp(pvd + 1, "CD001", 5) != 0) return false;
    const uint8_t *root = pvd + 156;
    uint32_t lba = ib_le32(root + 2), size = ib_le32(root + 10); bool dir = true;
    const char *p = path ? path : ""; while (*p == '/') p++;
    while (*p) {
        char comp[256]; size_t n = 0; while (*p && *p != '/' && n + 1 < sizeof(comp)) comp[n++] = *p++;
        comp[n] = 0; while (*p == '/') p++;
        if (!comp[0]) continue;
        uint32_t nl = 0, ns = 0; bool nd = false;
        if (!ib_find_entry(be, lba, size, comp, &nl, &ns, &nd)) return false;
        lba = nl; size = ns; dir = nd;
        if (*p && !nd) return false;
    }
    *dir_lba = lba; *dir_size = size; *is_dir = dir; return true;
}
int ocriscv_iso9660_list_backend(ocriscv_block_backend_t *be, const char *dir_path,
                                 ocriscv_iso_entry_t *out, size_t max_entries) {
    if (!be) return -1;
    uint32_t dir_lba = 0, dir_size = 0; bool is_dir = false;
    if (!ib_resolve(be, dir_path, &dir_lba, &dir_size, &is_dir) || !is_dir) return -1;
    uint8_t *buf = (uint8_t *)malloc(dir_size ? dir_size : 2048U);
    if (!buf) return -1;
    if (!ib_read(be, (uint64_t)dir_lba * 2048ULL, buf, dir_size)) { free(buf); return -1; }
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
            memcpy(e.name, r + 33, cp); e.name[cp] = 0;
            char *semi = strchr(e.name, ';'); if (semi) *semi = 0;
            size_t len = strlen(e.name); while (len > 0 && (e.name[len-1] == '.' || e.name[len-1] == ' ')) e.name[--len] = 0;
            e.is_dir = (r[25] & 2U) != 0; e.lba = ib_le32(r + 2); e.size = ib_le32(r + 10);
            if (out && (size_t)count < max_entries) out[count] = e;
            count++;
        }
    }
    free(buf); return count;
}
uint8_t *ocriscv_iso9660_read_file_backend(ocriscv_block_backend_t *be, const char *iso_file, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (!be || !iso_file) return NULL;
    uint32_t lba = 0, size = 0; bool is_dir = false;
    if (!ib_resolve(be, iso_file, &lba, &size, &is_dir) || is_dir || size == 0) return NULL;
    uint8_t *buf = (uint8_t *)malloc(size); if (!buf) return NULL;
    if (!ib_read(be, (uint64_t)lba * 2048ULL, buf, size)) { free(buf); return NULL; }
    if (out_len) *out_len = size;
    return buf;
}

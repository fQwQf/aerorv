/* Pure-C UEFI firmware helpers: RISC-V PE32+ inspection/loader with base relocations,
 * read-only FAT12/16/32 ESP reader with VFAT LFN, GPT/MBR/El Torito firmware media scanner. */
#include "ocriscv_platform_internal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

static uint16_t u16le(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t u32le(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static uint64_t u64le(const uint8_t *p) { return (uint64_t)u32le(p) | ((uint64_t)u32le(p + 4) << 32); }
static void u32le_w(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void u64le_w(uint8_t *p, uint64_t v) { u32le_w(p,(uint32_t)v); u32le_w(p+4,(uint32_t)(v>>32)); }
static bool ascii_at(const uint8_t *p, size_t len, size_t off, const char *s) {
    size_t sl = strlen(s); return off + sl <= len && memcmp(p + off, s, sl) == 0;
}
static bool all_zero(const uint8_t *p, size_t n) { for (size_t i=0;i<n;++i) if (p[i]) return false; return true; }

/* ---------------- PE32+ RISC-V loader ---------------- */
bool ocriscv_pe32plus_inspect(const uint8_t *data, size_t len, ocriscv_pe32plus_info_t *out) {
    if (!data || !out || len < 0x80) return false;
    memset(out, 0, sizeof(*out));
    if (data[0] != 'M' || data[1] != 'Z') return false;
    uint32_t pe = u32le(data + 0x3C);
    if (pe > len || len - pe < 24 || data[pe] != 'P' || data[pe+1] != 'E' || data[pe+2] || data[pe+3]) return false;
    if (u16le(data + pe + 4) != 0x5064U) return false;
    uint16_t nsec = u16le(data + pe + 6), optsz = u16le(data + pe + 20);
    size_t optoff = (size_t)pe + 24;
    if (optsz < 112 || optoff + optsz > len) return false;
    if (u16le(data + optoff) != 0x020BU) return false;
    out->entry_rva = u32le(data + optoff + 16);
    out->image_base = u64le(data + optoff + 24);
    out->section_alignment = u32le(data + optoff + 32);
    out->size_of_image = u32le(data + optoff + 56);
    out->size_of_headers = u32le(data + optoff + 60);
    out->subsystem = u16le(data + optoff + 68);
    uint32_t nrva = u32le(data + optoff + 108);
    size_t dd = optoff + 112;
    if (nrva > 5 && dd + 6 * 8 <= optoff + optsz && dd + 6 * 8 <= len) {
        out->reloc_rva = u32le(data + dd + 5 * 8);
        out->reloc_size = u32le(data + dd + 5 * 8 + 4);
    }
    if (out->size_of_image == 0 || out->size_of_headers > out->size_of_image || out->entry_rva >= out->size_of_image) return false;
    size_t st = optoff + optsz;
    if (st + (size_t)nsec * 40 > len) return false;
    out->section_count = nsec > OCRISCV_PE_MAX_SECTIONS ? OCRISCV_PE_MAX_SECTIONS : nsec;
    for (uint32_t i = 0; i < out->section_count; ++i) {
        const uint8_t *s = data + st + (size_t)i * 40;
        out->sections[i].virtual_size = u32le(s + 8);
        out->sections[i].virtual_address = u32le(s + 12);
        out->sections[i].raw_size = u32le(s + 16);
        out->sections[i].raw_ptr = u32le(s + 20);
    }
    return true;
}
bool ocriscv_pe32plus_is_riscv64(const uint8_t *data, size_t len) {
    ocriscv_pe32plus_info_t info; return ocriscv_pe32plus_inspect(data, len, &info);
}
bool ocriscv_pe32plus_load(ocriscv_machine_t *machine, const uint8_t *data, size_t len, uint64_t load_addr,
                           ocriscv_pe_load_result_t *out) {
    ocriscv_pe32plus_info_t info;
    if (!machine || !data || !out || !ocriscv_pe32plus_inspect(data, len, &info)) return false;
    uint64_t rbase = ocriscv_ram_base(machine), rsize = ocriscv_ram_size(machine);
    if (load_addr < rbase || load_addr > rbase + rsize || info.size_of_image > rbase + rsize - load_addr) return false;
    if (!ocriscv_ram_zero(machine, load_addr, info.size_of_image)) return false;
    size_t hdr_copy = info.size_of_headers < len ? info.size_of_headers : len;
    if (hdr_copy && !ocriscv_ram_write(machine, load_addr, data, hdr_copy)) return false;
    size_t optsz = u16le(data + u32le(data + 0x3C) + 20);
    size_t st = (size_t)u32le(data + 0x3C) + 24 + optsz;
    for (uint32_t i = 0; i < info.section_count; ++i) {
        const ocriscv_pe_section_t *sec = &info.sections[i];
        if (!sec->raw_size || sec->raw_ptr >= len) continue;
        if (sec->virtual_address >= info.size_of_image) return false;
        size_t max_dst = info.size_of_image - sec->virtual_address;
        size_t max_src = len - sec->raw_ptr;
        size_t copy = sec->raw_size;
        if (copy > max_dst) copy = max_dst;
        if (copy > max_src) copy = max_src;
        if (copy && !ocriscv_ram_write(machine, load_addr + sec->virtual_address, data + sec->raw_ptr, copy)) return false;
    }
    (void)st;
    int64_t delta = (int64_t)(load_addr - info.image_base);
    if (delta != 0 && info.reloc_rva > 0 && info.reloc_size >= 8) {
        if ((uint64_t)info.reloc_rva + info.reloc_size > info.size_of_image) return false;
        uint64_t pos = load_addr + info.reloc_rva, end = pos + info.reloc_size;
        while (pos + 8 <= end) {
            uint8_t h[8];
            if (!ocriscv_ram_read(machine, pos, h, 8)) return false;
            uint32_t page = u32le(h), bsz = u32le(h + 4);
            if (bsz < 8 || pos + bsz > end) break;
            uint32_t count = (bsz - 8) / 2;
            for (uint32_t i = 0; i < count; ++i) {
                uint8_t e[2]; if (!ocriscv_ram_read(machine, pos + 8 + i * 2, e, 2)) return false;
                uint16_t ent = u16le(e); uint32_t type = ent >> 12, off = ent & 0xFFF;
                if (type == 0) continue;
                uint64_t rva = (uint64_t)page + off;
                if (rva + 4 > info.size_of_image) return false;
                uint64_t target = load_addr + rva;
                if (type == 10) { /* DIR64 */
                    if (rva + 8 > info.size_of_image) return false;
                    uint8_t v[8]; ocriscv_ram_read(machine, target, v, 8);
                    u64le_w(v, u64le(v) + (uint64_t)delta); ocriscv_ram_write(machine, target, v, 8);
                } else if (type == 3) { /* HIGHLOW */
                    uint8_t v[4]; ocriscv_ram_read(machine, target, v, 4);
                    u32le_w(v, u32le(v) + (uint32_t)delta); ocriscv_ram_write(machine, target, v, 4);
                } else if (type == 5) { /* RISCV_HIGH20 */
                    uint8_t v[4]; ocriscv_ram_read(machine, target, v, 4); uint32_t insn = u32le(v);
                    uint32_t hi = insn & 0xFFFFF000U;
                    uint32_t nhi = (hi + (uint32_t)((delta + 0x800) & ~0xFFFLL)) & 0xFFFFF000U;
                    u32le_w(v, (insn & 0xFFFU) | nhi); ocriscv_ram_write(machine, target, v, 4);
                } else if (type == 7) { /* LOW12I */
                    uint8_t v[4]; ocriscv_ram_read(machine, target, v, 4); uint32_t insn = u32le(v);
                    uint32_t ni = ((insn >> 20) + (uint32_t)delta) & 0xFFFU;
                    u32le_w(v, (insn & 0x000FFFFFU) | (ni << 20)); ocriscv_ram_write(machine, target, v, 4);
                } else if (type == 8) { /* LOW12S */
                    uint8_t v[4]; ocriscv_ram_read(machine, target, v, 4); uint32_t insn = u32le(v);
                    int32_t imm = (int32_t)(((insn >> 25) << 5) | ((insn >> 7) & 0x1FU));
                    if (imm & 0x800) imm |= ~0xFFF;
                    uint32_t ni = (uint32_t)(imm + (int32_t)delta) & 0xFFFU;
                    u32le_w(v, (insn & 0x01FFF07FU) | ((ni & 0x1F) << 7) | (((ni >> 5) & 0x7F) << 25));
                    ocriscv_ram_write(machine, target, v, 4);
                }
            }
            pos += bsz;
        }
    }
    out->load_address = load_addr; out->image_size = info.size_of_image;
    out->entry_pc = load_addr + info.entry_rva; out->subsystem = info.subsystem;
    return true;
}

/* ---------------- FAT12/16/32 read-only ESP reader ---------------- */
struct ocriscv_fat_fs {
    ocriscv_block_backend_t *be;
    uint64_t base_offset, slice_size;
    int type;
    uint32_t bytes_per_sector, sectors_per_cluster, cluster_size;
    uint64_t fat_offset, fat_size, root_offset, data_offset;
    uint32_t root_size, root_cluster, total_clusters;
    uint32_t dir_limit;
};
static bool fat_rd(ocriscv_fat_fs_t *fs, uint64_t off, void *dst, size_t len) {
    if (off > fs->slice_size || len > fs->slice_size - off) return false;
    return ocriscv_block_backend_read(fs->be, fs->base_offset + off, dst, len);
}
ocriscv_fat_fs_t *ocriscv_fat_open_range(ocriscv_block_backend_t *be, uint64_t base_offset, uint64_t slice_size) {
    if (!be || slice_size < 512 || base_offset > ocriscv_block_backend_size(be) ||
        slice_size > ocriscv_block_backend_size(be) - base_offset) return NULL;
    uint8_t bpb[512];
    if (!ocriscv_block_backend_read(be, base_offset, bpb, 512)) return NULL;
    uint32_t bps = u16le(bpb + 11), spc = bpb[13], reserved = u16le(bpb + 14), nfats = bpb[16], root_entries = u16le(bpb + 17);
    uint32_t tot16 = u16le(bpb + 19), spf16 = u16le(bpb + 22), tot32 = u32le(bpb + 32), spf32 = u32le(bpb + 36);
    uint32_t root_cluster = u32le(bpb + 44) & 0x0FFFFFFFU;
    if (bps < 512 || bps > 4096 || (bps & (bps - 1))) return NULL;
    if (!spc || spc > 128 || (spc & (spc - 1))) return NULL;
    if (!reserved || !nfats || nfats > 4) return NULL;
    uint64_t total = tot16 ? tot16 : tot32, spf = spf16 ? spf16 : spf32;
    if (!total || !spf) return NULL;
    uint64_t root_dir_sectors = ((uint64_t)root_entries * 32 + bps - 1) / bps;
    uint64_t first_data = reserved + (uint64_t)nfats * spf + root_dir_sectors;
    if (first_data >= total) return NULL;
    uint64_t data_sectors = total - first_data;
    uint64_t clusters = data_sectors / spc;
    if (!clusters || clusters > 0x0FFFFFF0ULL) return NULL;
    int type = clusters < 4085 ? 12 : (clusters < 65525 ? 16 : 32);
    if (type == 32 && root_cluster < 2) return NULL;
    uint64_t fat_off = (uint64_t)reserved * bps, fat_sz = spf * bps;
    uint64_t root_off = ((uint64_t)reserved + (uint64_t)nfats * spf) * bps;
    uint64_t root_sz = root_dir_sectors * bps; if (root_sz > 4U*1024U*1024U) root_sz = 4U*1024U*1024U;
    uint64_t data_off = first_data * bps;
    if (fat_off + fat_sz > slice_size || data_off > slice_size) return NULL;
    ocriscv_fat_fs_t *fs = (ocriscv_fat_fs_t *)calloc(1, sizeof(*fs));
    if (!fs) return NULL;
    fs->be = be; fs->base_offset = base_offset; fs->slice_size = slice_size; fs->type = type;
    fs->bytes_per_sector = bps; fs->sectors_per_cluster = spc; fs->cluster_size = bps * spc;
    fs->fat_offset = fat_off; fs->fat_size = fat_sz; fs->root_offset = root_off; fs->root_size = (uint32_t)root_sz;
    fs->root_cluster = root_cluster; fs->data_offset = data_off; fs->total_clusters = (uint32_t)clusters;
    return fs;
}
ocriscv_fat_fs_t *ocriscv_fat_open_backend(ocriscv_block_backend_t *be) {
    if (!be) return NULL;
    uint64_t sz = ocriscv_block_backend_size(be);
    return ocriscv_fat_open_range(be, 0, sz);
}
void ocriscv_fat_close(ocriscv_fat_fs_t *fs) { free(fs); }
int ocriscv_fat_type(const ocriscv_fat_fs_t *fs) { return fs ? fs->type : -1; }
static bool fat_cluster_offset(ocriscv_fat_fs_t *fs, uint32_t cluster, uint64_t *out) {
    if (cluster < 2 || cluster >= fs->total_clusters + 2) return false;
    *out = fs->data_offset + (uint64_t)(cluster - 2) * fs->cluster_size;
    return *out <= fs->slice_size && fs->cluster_size <= fs->slice_size - *out;
}
static uint32_t fat_next(ocriscv_fat_fs_t *fs, uint32_t cluster) {
    uint8_t b[4];
    if (fs->type == 12) {
        uint64_t off = fs->fat_offset + cluster + cluster / 2U;
        if (!fat_rd(fs, off, b, 2)) return 0xFFFFFFFFU;
        uint32_t v = u16le(b);
        return (cluster & 1U) ? (v >> 4) : (v & 0xFFFU);
    }
    if (fs->type == 16) {
        if (!fat_rd(fs, fs->fat_offset + (uint64_t)cluster * 2U, b, 2)) return 0xFFFFFFFFU;
        return u16le(b);
    }
    if (!fat_rd(fs, fs->fat_offset + (uint64_t)cluster * 4U, b, 4)) return 0xFFFFFFFFU;
    return u32le(b) & 0x0FFFFFFFU;
}
static bool fat_is_eoc(const ocriscv_fat_fs_t *fs, uint32_t c) {
    if (fs->type == 12) return c >= 0xFF8U;
    if (fs->type == 16) return c >= 0xFFF8U;
    return c >= 0x0FFFFFF8U;
}
static uint8_t *fat_read_chain(ocriscv_fat_fs_t *fs, uint32_t start, uint32_t max_bytes, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (start < 2 || start >= fs->total_clusters + 2) return NULL;
    uint32_t limit = fs->total_clusters + 2;
    uint64_t total = 0; uint32_t c = start;
    while (c >= 2 && !fat_is_eoc(fs, c) && limit--) {
        uint64_t off; if (!fat_cluster_offset(fs, c, &off)) break;
        total += fs->cluster_size;
        if (total >= 0x40000000ULL) break;
        c = fat_next(fs, c);
    }
    if (total == 0) return NULL;
    if (total > max_bytes) total = max_bytes;
    if (total == 0) total = max_bytes;
    uint8_t *buf = (uint8_t *)malloc((size_t)total);
    if (!buf) return NULL;
    size_t got = 0; c = start;
    while (got < total && c >= 2 && !fat_is_eoc(fs, c)) {
        uint64_t off; if (!fat_cluster_offset(fs, c, &off)) break;
        size_t take = total - got < fs->cluster_size ? total - got : fs->cluster_size;
        if (!fat_rd(fs, off, buf + got, take)) { free(buf); return NULL; }
        got += take;
        if (got >= total) break;
        c = fat_next(fs, c);
    }
    if (out_len) *out_len = got;
    return buf;
}
static uint8_t *fat_read_dir_bytes(ocriscv_fat_fs_t *fs, uint32_t start_cluster, size_t *out_len) {
    if (fs->type != 32 && start_cluster == 0) {
        uint8_t *buf = (uint8_t *)malloc(fs->root_size ? fs->root_size : 1);
        if (!buf) return NULL;
        if (fs->root_size && !fat_rd(fs, fs->root_offset, buf, fs->root_size)) { free(buf); return NULL; }
        *out_len = fs->root_size; return buf;
    }
    return fat_read_chain(fs, start_cluster, 4U * 1024U * 1024U, out_len);
}
static void fat_short_name(const uint8_t *e, char *out, size_t cap) {
    char base[9], ext[4]; int bl = 0, el = 0;
    for (int i = 0; i < 8; ++i) { uint8_t c = e[i]; if (c == ' ') break; base[bl++] = (char)(c >= 'a' && c <= 'z' ? c - 32 : c); }
    for (int i = 0; i < 3; ++i) { uint8_t c = e[8 + i]; if (c == ' ') break; ext[el++] = (char)(c >= 'a' && c <= 'z' ? c - 32 : c); }
    base[bl] = 0; ext[el] = 0;
    if (el) snprintf(out, cap, "%s.%s", base, ext); else snprintf(out, cap, "%s", base);
}
static int fat_list_raw(ocriscv_fat_fs_t *fs, uint32_t start_cluster, bool root, ocriscv_fat_entry_t *out, int max) {
    size_t len = 0; uint8_t *buf = fat_read_dir_bytes(fs, root ? 0 : start_cluster, &len);
    if (!buf) return -1;
    int count = 0; char lfn[260]; lfn[0] = 0;
    for (size_t off = 0; off + 32 <= len; off += 32) {
        const uint8_t *e = buf + off; uint8_t attr = e[11];
        if (e[0] == 0x00) break;
        if (e[0] == 0xE5) { lfn[0] = 0; continue; }
        if (attr == 0x0F) {
            uint8_t ord = e[0] & 0x1F; if (!ord || ord > 20) { lfn[0] = 0; continue; }
            size_t pos = (size_t)(ord - 1) * 13;
            static const uint8_t offs[13] = {1,3,5,7,9,14,16,18,20,22,24,28,30};
            if (pos + 13 >= sizeof(lfn)) continue;
            for (int k = 0; k < 13; ++k) {
                uint16_t c = u16le(e + offs[k]);
                if (c == 0x0000 || c == 0xFFFF) { lfn[pos + k] = 0; break; }
                lfn[pos + k] = (char)(c < 128 ? c : '?');
            }
            continue;
        }
        if (attr & 0x08) { lfn[0] = 0; continue; }
        char name[300];
        if (lfn[0]) { memcpy(name, lfn, sizeof(lfn)); name[sizeof(name)-1] = 0; }
        else { char sn[20]; fat_short_name(e, sn, sizeof(sn)); if (strcmp(sn, ".") == 0 || strcmp(sn, "..") == 0) { lfn[0] = 0; continue; } snprintf(name, sizeof(name), "%s", sn); }
        lfn[0] = 0;
        uint32_t cl = u16le(e + 26) | ((uint32_t)u16le(e + 20) << 16);
        if (out && count < max) {
            memset(&out[count], 0, sizeof(out[count]));
            snprintf(out[count].name, sizeof(out[count].name), "%s", name);
            out[count].directory = (attr & 0x10) != 0;
            out[count].first_cluster = cl;
            out[count].size = u32le(e + 28);
            out[count].modified_time = u16le(e + 22) | ((uint32_t)u16le(e + 24) << 16);
        }
        count++;
    }
    free(buf);
    return count;
}
static int fat_resolve(ocriscv_fat_fs_t *fs, const char *path, ocriscv_fat_entry_t *out) {
    if (!fs || !path || !out) return -1;
    while (*path == '/') path++;
    if (!*path) { memset(out, 0, sizeof(*out)); out->directory = true; return 0; }
    bool root = true; uint32_t start = 0;
    ocriscv_fat_entry_t entries[256];
    for (;;) {
        const char *slash = strchr(path, '/');
        size_t clen = slash ? (size_t)(slash - path) : strlen(path);
        char comp[256]; if (clen >= sizeof(comp)) return -1; memcpy(comp, path, clen); comp[clen] = 0;
        if (clen == 0) { if (!slash) break; path = slash + 1; continue; }
        int n = fat_list_raw(fs, start, root, entries, 256);
        if (n < 0) return -1;
        bool found = false;
        for (int i = 0; i < n && i < 256; ++i) {
            if (strcasecmp(entries[i].name, comp) == 0) { *out = entries[i]; found = true; break; }
        }
        if (!found) return -1;
        if (!slash) return 0;
        if (!out->directory) return -1;
        start = out->first_cluster; root = false; path = slash + 1;
        while (*path == '/') path++;
        if (!*path) return 0;
    }
    return 0;
}
bool ocriscv_fat_exists(ocriscv_fat_fs_t *fs, const char *path) {
    ocriscv_fat_entry_t e; return fat_resolve(fs, path, &e) == 0;
}
int ocriscv_fat_list(ocriscv_fat_fs_t *fs, const char *path, ocriscv_fat_entry_t *out, int max) {
    if (!fs || !out || max <= 0) return -1;
    uint32_t start = 0; bool root = true;
    if (path && *path) {
        while (*path == '/') path++;
        if (*path) {
            ocriscv_fat_entry_t e;
            if (fat_resolve(fs, path, &e) != 0 || !e.directory) return -1;
            start = e.first_cluster; root = false;
        }
    }
    int n = fat_list_raw(fs, start, root, out, max);
    if (n > max) n = max;
    return n;
}
uint8_t *ocriscv_fat_read_file(ocriscv_fat_fs_t *fs, const char *path, uint64_t max_bytes, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (!fs || !path) return NULL;
    ocriscv_fat_entry_t e;
    if (fat_resolve(fs, path, &e) != 0 || e.directory) return NULL;
    uint32_t cap = max_bytes > 0x7FFFFFFFU ? 0x7FFFFFFFU : (uint32_t)max_bytes;
    if (e.size < cap) cap = e.size;
    size_t len = 0; uint8_t *buf = fat_read_chain(fs, e.first_cluster, cap ? cap : 1U, &len);
    if (!buf) { if (e.size == 0) { buf = (uint8_t *)calloc(1, 1); if (buf && out_len) *out_len = 0; } return buf; }
    if (len > e.size) len = e.size;
    if (out_len) *out_len = len;
    return buf;
}

/* ---------------- Firmware media scanner (GPT/MBR/El Torito) ---------------- */
static bool scan_partition_add(ocriscv_firmware_scan_t *r, ocriscv_firmware_partition_t *p) {
    if (r->partition_count >= OCRISCV_FIRMWARE_MAX_PARTITIONS) return false;
    r->partitions[r->partition_count] = *p;
    if (p->esp) {
        if (p->scheme == OCRISCV_PART_EL_TORITO && r->eltorito_esp < 0) r->eltorito_esp = (int)r->partition_count;
        if (p->scheme == OCRISCV_PART_GPT && r->gpt_esp < 0) r->gpt_esp = (int)r->partition_count;
        if (p->scheme == OCRISCV_PART_MBR && r->mbr_esp < 0) r->mbr_esp = (int)r->partition_count;
    }
    r->partition_count++;
    return true;
}
static uint64_t scan_probe_fat_size(ocriscv_block_backend_t *be, uint64_t off, uint64_t total) {
    uint8_t b[512];
    if (off + 512 > total || !ocriscv_block_backend_read(be, off, b, 512)) return 0;
    uint32_t bps = u16le(b + 11), spc = b[13], tot16 = u16le(b + 19), tot32 = u32le(b + 32);
    if (bps < 512 || bps > 4096 || (bps & (bps - 1)) || !spc || spc > 128) return 0;
    uint64_t secs = tot16 ? tot16 : tot32;
    if (!secs) return 0;
    return secs * bps;
}
static void scan_eltorito(ocriscv_block_backend_t *be, uint64_t total, ocriscv_firmware_scan_t *r) {
    if (total < 18ULL * 2048ULL) return;
    uint8_t sec[2048];
    if (!ocriscv_block_backend_read(be, 16ULL * 2048ULL, sec, 2048) || !ascii_at(sec, 2048, 1, "CD001")) return;
    r->has_iso9660 = true;
    uint32_t catalog = 0;
    for (uint64_t s = 17; s < 32 && (s + 1) * 2048ULL <= total; ++s) {
        if (!ocriscv_block_backend_read(be, s * 2048ULL, sec, 2048) || !ascii_at(sec, 2048, 1, "CD001")) break;
        if (sec[0] == 0xFF) break;
        if (sec[0] == 0x00 && ascii_at(sec, 2048, 7, "EL TORITO SPECIFICATION")) { catalog = u32le(sec + 71); break; }
    }
    if (!catalog || ((uint64_t)catalog + 1) * 2048ULL > total) return;
    uint8_t cat[2048];
    if (!ocriscv_block_backend_read(be, (uint64_t)catalog * 2048ULL, cat, 2048)) return;
    if (cat[0] != 1 || cat[30] != 0x55 || cat[31] != 0xAA) return;
    uint8_t platform = cat[1];
    for (int off = 32; off + 32 <= 2048; off += 32) {
        uint8_t tag = cat[off];
        if (tag == 0 && all_zero(cat + off, 32)) break;
        if (tag == 0x90 || tag == 0x91) { platform = cat[off + 1]; continue; }
        if (tag != 0x88) continue;
        if (platform != 0xEF) continue;
        uint32_t lba = u32le(cat + off + 8); if (!lba) continue;
        uint64_t boff = (uint64_t)lba * 2048ULL; if (boff >= total) continue;
        uint64_t blen = (uint64_t)u16le(cat + off + 6) * 512ULL;
        if (blen <= 512) {
            uint64_t probed = scan_probe_fat_size(be, boff, total);
            if (probed) blen = probed;
            else { blen = total - boff; if (blen > 64ULL * 1024ULL * 1024ULL) blen = 64ULL * 1024ULL * 1024ULL; }
        }
        if (blen > total - boff) blen = total - boff;
        ocriscv_firmware_partition_t p; memset(&p, 0, sizeof(p));
        p.number = 1; p.scheme = OCRISCV_PART_EL_TORITO; p.start_lba = lba; p.lba_count = (blen + 2047) / 2048;
        p.lba_size = 2048; p.byte_offset = boff; p.byte_length = blen; p.esp = true;
        scan_partition_add(r, &p);
        return;
    }
}
bool ocriscv_firmware_scan_backend(ocriscv_block_backend_t *be, ocriscv_firmware_scan_t *out) {
    if (!be || !out) return false;
    memset(out, 0, sizeof(*out)); out->eltorito_esp = -1; out->gpt_esp = -1; out->mbr_esp = -1;
    uint64_t total = ocriscv_block_backend_size(be);
    static const uint8_t esp_guid[16] = {0x28,0x73,0x2A,0xC1,0x1F,0xF8,0xD2,0x11,0xBA,0x4B,0x00,0xA0,0xC9,0x3E,0xC9,0x3B};
    if (total >= 1024) {
        uint8_t hdr[512];
        if (ocriscv_block_backend_read(be, 512, hdr, 512) && ascii_at(hdr, 512, 0, "EFI PART")) {
            out->has_gpt = true;
            uint64_t table_lba = u64le(hdr + 72); uint32_t nent = u32le(hdr + 80), esz = u32le(hdr + 84);
            if (nent > 256) nent = 256;
            if (esz >= 128 && esz <= 1024 && nent && table_lba && table_lba <= total / 512 &&
                (uint64_t)nent * esz <= total && table_lba * 512 <= total - (uint64_t)nent * esz) {
                uint8_t *tab = (uint8_t *)malloc((size_t)nent * esz);
                if (tab && ocriscv_block_backend_read(be, table_lba * 512, tab, (size_t)nent * esz)) {
                    for (uint32_t i = 0; i < nent; ++i) {
                        const uint8_t *e = tab + (size_t)i * esz;
                        if (all_zero(e, 16)) continue;
                        uint64_t first = u64le(e + 32), last = u64le(e + 40);
                        if (last < first || last >= total / 512) continue;
                        uint64_t boff = first * 512, blen = (last - first + 1) * 512;
                        if (boff > total || blen > total - boff) continue;
                        ocriscv_firmware_partition_t p; memset(&p, 0, sizeof(p));
                        p.number = i + 1; p.scheme = OCRISCV_PART_GPT; p.start_lba = first; p.lba_count = last - first + 1;
                        p.lba_size = 512; p.byte_offset = boff; p.byte_length = blen; p.esp = memcmp(e, esp_guid, 16) == 0;
                        memcpy(p.unique_guid, e + 16, 16); scan_partition_add(out, &p);
                    }
                }
                free(tab);
            }
        }
    }
    if (!out->has_gpt && total >= 512) {
        uint8_t mbr[512];
        if (ocriscv_block_backend_read(be, 0, mbr, 512) && mbr[510] == 0x55 && mbr[511] == 0xAA) {
            uint32_t sig = u32le(mbr + 440);
            bool any = false;
            for (int i = 0; i < 4; ++i) {
                const uint8_t *e = mbr + 446 + i * 16; uint8_t type = e[4];
                uint32_t first = u32le(e + 8), cnt = u32le(e + 12);
                if (!type || type == 0xEE || !cnt) continue;
                uint64_t boff = (uint64_t)first * 512, blen = (uint64_t)cnt * 512;
                if (boff > total || blen > total - boff) continue;
                any = true;
                ocriscv_firmware_partition_t p; memset(&p, 0, sizeof(p));
                p.number = i + 1; p.scheme = OCRISCV_PART_MBR; p.start_lba = first; p.lba_count = cnt;
                p.lba_size = 512; p.byte_offset = boff; p.byte_length = blen; p.esp = type == 0xEF; p.mbr_signature = (int)sig;
                scan_partition_add(out, &p);
            }
            out->has_mbr = any;
        }
    }
    scan_eltorito(be, total, out);
    out->preferred_esp = out->eltorito_esp >= 0 ? out->eltorito_esp : (out->gpt_esp >= 0 ? out->gpt_esp : out->mbr_esp);
    return true;
}
bool ocriscv_uefi_load_from_disk(ocriscv_machine_t *machine, ocriscv_block_backend_t *disk, uint64_t load_addr,
                                 const char *efi_path, ocriscv_uefi_boot_result_t *out) {
    if (!machine || !disk || !out) return false;
    memset(out, 0, sizeof(*out));
    ocriscv_firmware_scan_t scan;
    if (!ocriscv_firmware_scan_backend(disk, &scan) || scan.preferred_esp < 0) return false;
    const ocriscv_firmware_partition_t *p = &scan.partitions[scan.preferred_esp];
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_range(disk, p->byte_offset, p->byte_length);
    if (!fs) return false;
    const char *path = (efi_path && *efi_path) ? efi_path : "EFI/BOOT/BOOTRISCV64.EFI";
    size_t plen = 0;
    uint8_t *pe = ocriscv_fat_read_file(fs, path, 64ULL * 1024ULL * 1024ULL, &plen);
    if (!pe) { ocriscv_fat_close(fs); return false; }
    ocriscv_pe_load_result_t lr;
    bool ok = ocriscv_pe32plus_load(machine, pe, plen, load_addr, &lr);
    free(pe); ocriscv_fat_close(fs);
    if (!ok) return false;
    out->loaded = true; out->entry_pc = lr.entry_pc; out->load_address = lr.load_address;
    out->image_size = lr.image_size; out->subsystem = lr.subsystem;
    out->partition_scheme = (int)p->scheme;
    return true;
}

/* ---------------- UEFI NVRAM sparse tri-state snapshot codec ---------------- */
#define NV_MAGIC "OCRVVARS"
#define NV_VERSION 1U
#define NV_SENTINEL 0x56415253U
#define NV_TRAILER_MAGIC 0x56415253454E4421ULL
static bool nv_all_byte(const uint8_t *p, size_t n, uint8_t b) {
    for (size_t i = 0; i < n; ++i) if (p[i] != b) return false;
    return true;
}
static void nv_w_be32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)(v>>24); p[1]=(uint8_t)(v>>16); p[2]=(uint8_t)(v>>8); p[3]=(uint8_t)v; }
static void nv_w_be64(uint8_t *p, uint64_t v) { nv_w_be32(p,(uint32_t)(v>>32)); nv_w_be32(p+4,(uint32_t)v); }
static uint32_t nv_r_be32(const uint8_t *p) { return ((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3]; }
static uint64_t nv_r_be64(const uint8_t *p) { return ((uint64_t)nv_r_be32(p)<<32)|nv_r_be32(p+4); }
uint8_t *ocriscv_uefi_nvram_encode(const ocriscv_pflash_t *pf, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (!pf) return NULL;
    uint32_t size = ocriscv_pflash_size(pf);
    if (size == 0 || size > 64U * 1024U * 1024U || (size % 4096U) != 0) return NULL;
    uint32_t pages = size / 4096U, tag_bytes = (pages + 3U) / 4U;
    uint8_t *payload = (uint8_t *)malloc((size_t)tag_bytes + size + 4U);
    uint8_t *page = (uint8_t *)malloc(4096U);
    if (!payload || !page) { free(payload); free(page); return NULL; }
    memset(payload, 0, tag_bytes);
    size_t pos = tag_bytes;
    for (uint32_t p = 0; p < pages; ++p) {
        if (!ocriscv_pflash_get_page(pf, p, page, NULL, NULL)) { free(payload); free(page); return NULL; }
        uint8_t tag;
        if (nv_all_byte(page, 4096U, 0x00)) tag = 0;
        else if (nv_all_byte(page, 4096U, 0xFF)) tag = 1;
        else { tag = 2; memcpy(payload + pos, page, 4096U); pos += 4096U; }
        payload[p >> 2] |= (uint8_t)(tag << ((p & 3U) * 2U));
    }
    free(page);
    nv_w_be32(payload + pos, NV_SENTINEL); pos += 4;
    size_t clen = 0;
    uint8_t *comp = ocriscv_zlib_compress_stored(payload, pos, &clen);
    free(payload);
    if (!comp) return NULL;
    size_t hdr_len = 8 + 12;
    uint8_t *out = (uint8_t *)malloc(hdr_len + clen + 16);
    if (!out) { free(comp); return NULL; }
    memcpy(out, NV_MAGIC, 8);
    nv_w_be32(out + 8, NV_VERSION); nv_w_be32(out + 12, size); nv_w_be32(out + 16, 4096U);
    memcpy(out + hdr_len, comp, clen);
    free(comp);
    size_t checked = hdr_len + clen;
    uint32_t crc = ocriscv_crc32(out, checked);
    nv_w_be64(out + checked, crc);
    nv_w_be64(out + checked + 8, NV_TRAILER_MAGIC);
    if (out_len) *out_len = checked + 16;
    return out;
}
bool ocriscv_uefi_nvram_decode(const uint8_t *data, size_t len, ocriscv_pflash_t *pf, bool require_fvh) {
    if (!data || !pf || ocriscv_pflash_is_read_only(pf)) return false;
    if (len < 8 + 12 + 16 + 6) return false;
    uint64_t magic = nv_r_be64(data + len - 8);
    if (magic != NV_TRAILER_MAGIC) return false;
    size_t checked = len - 16;
    uint64_t expected = nv_r_be64(data + checked);
    if ((uint64_t)ocriscv_crc32(data, checked) != expected) return false;
    if (memcmp(data, NV_MAGIC, 8) != 0 || nv_r_be32(data + 8) != NV_VERSION) return false;
    uint32_t size = nv_r_be32(data + 12), page_size = nv_r_be32(data + 16);
    if (page_size != 4096U || size == 0 || size != ocriscv_pflash_size(pf) || (size % 4096U) != 0 || size > 64U * 1024U * 1024U) return false;
    uint32_t pages = size / 4096U, tag_bytes = (pages + 3U) / 4U;
    size_t dlen = 0;
    size_t max_raw = (size_t)tag_bytes + (size_t)pages * 4096U + 4U;
    uint8_t *raw = ocriscv_zlib_decompress(data + 20, checked - 20, &dlen, max_raw);
    if (!raw) return false;
    if (dlen < tag_bytes + 4) { free(raw); return false; }
    const uint8_t *tags = raw; size_t pos = tag_bytes;
    uint8_t *page = (uint8_t *)malloc(4096U);
    if (!page) { free(raw); return false; }
    bool fvh = false;
    for (uint32_t p = 0; p < pages; ++p) {
        uint8_t tag = (uint8_t)((tags[p >> 2] >> ((p & 3U) * 2U)) & 3U);
        if (tag == 0) memset(page, 0, 4096U);
        else if (tag == 1) memset(page, 0xFF, 4096U);
        else if (tag == 2) {
            if (pos + 4096U > dlen) { free(page); free(raw); return false; }
            memcpy(page, raw + pos, 4096U); pos += 4096U;
        } else { free(page); free(raw); return false; }
        if (p == 0) fvh = memcmp(page + 0x28, "_FVH", 4) == 0;
    }
    if (pos + 4 != dlen || nv_r_be32(raw + pos) != NV_SENTINEL) { free(page); free(raw); return false; }
    if (require_fvh && !fvh) { free(page); free(raw); return false; }
    /* Validate all pages before mutating the flash (atomic load). */
    size_t ppos = tag_bytes;
    for (uint32_t p = 0; p < pages; ++p) {
        uint8_t tag = (uint8_t)((tags[p >> 2] >> ((p & 3U) * 2U)) & 3U);
        if (tag == 0) memset(page, 0, 4096U);
        else if (tag == 1) memset(page, 0xFF, 4096U);
        else { memcpy(page, raw + ppos, 4096U); ppos += 4096U; }
        if (!ocriscv_pflash_load_page(pf, p, page)) { free(page); free(raw); return false; }
    }
    free(page); free(raw);
    return true;
}
bool ocriscv_uefi_nvram_save_file(const char *path, const ocriscv_pflash_t *pf) {
    if (!path || !pf) return false;
    size_t len = 0; uint8_t *blob = ocriscv_uefi_nvram_encode(pf, &len);
    if (!blob) return false;
    FILE *f = fopen(path, "wb");
    bool ok = f && fwrite(blob, 1, len, f) == len;
    if (f && fclose(f) != 0) ok = false;
    free(blob);
    return ok;
}
bool ocriscv_uefi_nvram_load_file(const char *path, ocriscv_pflash_t *pf, bool require_fvh) {
    if (!path || !pf) return false;
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    long end = ftell(f);
    if (end <= 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return false; }
    uint8_t *buf = (uint8_t *)malloc((size_t)end);
    if (!buf) { fclose(f); return false; }
    bool ok = fread(buf, 1, (size_t)end, f) == (size_t)end;
    fclose(f);
    if (ok) ok = ocriscv_uefi_nvram_decode(buf, (size_t)end, pf, require_fvh);
    free(buf);
    return ok;
}

/* Pure-C GPT repair/relocation after image download (port of Java GptImageRepair core). */
#include "ocriscv_platform_internal.h"
#include <stdlib.h>
#include <string.h>

#define GPT_SECTOR 512U
#define GPT_MAX_ENTRIES 16384U
typedef struct gpt_parsed {
    uint8_t hdr[GPT_SECTOR];
    uint32_t hdr_size, num_entries, entry_size;
    uint64_t my_lba, alt_lba, first_usable, last_usable, entry_lba, entry_sectors, max_end;
    uint8_t *entries;
    size_t entries_bytes;
} gpt_parsed_t;
static uint32_t g_rd32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static uint64_t g_rd64(const uint8_t *p) { return (uint64_t)g_rd32(p)|((uint64_t)g_rd32(p+4)<<32); }
static void g_wr32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void g_wr64(uint8_t *p, uint64_t v) { g_wr32(p,(uint32_t)v); g_wr32(p+4,(uint32_t)(v>>32)); }
static bool g_allzero(const uint8_t *p, size_t n) { for (size_t i=0;i<n;++i) if (p[i]) return false; return true; }
static uint32_t g_hdr_crc(const uint8_t *hdr, uint32_t hdr_size) {
    uint8_t tmp[GPT_SECTOR]; memcpy(tmp, hdr, hdr_size); memset(tmp + 16, 0, 4);
    return ocriscv_crc32(tmp, hdr_size);
}
static bool g_parse(ocriscv_block_backend_t *be, uint64_t expected_my, const uint8_t *hdr, uint64_t disk_last, bool primary, gpt_parsed_t *out) {
    memset(out, 0, sizeof(*out));
    if (memcmp(hdr, "EFI PART", 8) != 0 || g_rd32(hdr + 8) != 0x00010000U) return false;
    uint32_t hs = g_rd32(hdr + 12); if (hs < 92 || hs > GPT_SECTOR) return false;
    if (g_rd32(hdr + 16) != g_hdr_crc(hdr, hs)) return false;
    uint64_t my = g_rd64(hdr + 24), alt = g_rd64(hdr + 32), first = g_rd64(hdr + 40), last = g_rd64(hdr + 48);
    uint64_t entry_lba = g_rd64(hdr + 72); uint32_t num = g_rd32(hdr + 80), esz = g_rd32(hdr + 84);
    if (my != expected_my || alt < 1 || expected_my < 1 || expected_my > disk_last) return false;
    if (!primary && alt != 1) return false;
    if (first < 2 || first > disk_last || last < first) return false;
    if (num == 0 || num > GPT_MAX_ENTRIES || esz < 128 || esz > 1024 || (esz & (esz - 1))) return false;
    uint64_t table_bytes = (uint64_t)num * esz, entry_sectors = (table_bytes + GPT_SECTOR - 1) / GPT_SECTOR;
    if (entry_sectors == 0 || entry_sectors > disk_last + 1 || entry_lba < 2 ||
        entry_lba > disk_last - entry_sectors + 1) return false;
    if (primary) { if (first < entry_lba + entry_sectors) return false; }
    else { if (entry_lba + entry_sectors - 1 >= expected_my || first < 2 + entry_sectors) return false; }
    uint8_t *entries = (uint8_t *)malloc((size_t)table_bytes);
    if (!entries) return false;
    if (!ocriscv_block_backend_read(be, entry_lba * GPT_SECTOR, entries, (size_t)table_bytes) ||
        ocriscv_crc32(entries, (size_t)table_bytes) != g_rd32(hdr + 88)) { free(entries); return false; }
    uint64_t max_end = 0;
    for (uint32_t i = 0; i < num; ++i) {
        const uint8_t *e = entries + (size_t)i * esz;
        if (g_allzero(e, 16)) continue;
        uint64_t start = g_rd64(e + 32), end = g_rd64(e + 40);
        if (start < first || end < start || end > disk_last) { free(entries); return false; }
        if (end > max_end) max_end = end;
    }
    memcpy(out->hdr, hdr, GPT_SECTOR); out->hdr_size = hs; out->my_lba = my; out->alt_lba = alt;
    out->first_usable = first; out->last_usable = last; out->entry_lba = entry_lba;
    out->num_entries = num; out->entry_size = esz; out->entry_sectors = entry_sectors;
    out->entries = entries; out->entries_bytes = (size_t)table_bytes; out->max_end = max_end;
    return true;
}
static void g_free(gpt_parsed_t *g) { if (g) { free(g->entries); g->entries = NULL; } }
static bool g_backup_valid(ocriscv_block_backend_t *be, uint64_t disk_last, const gpt_parsed_t *src,
                           uint64_t expected_entry_lba, uint64_t expected_last_usable) {
    uint8_t hdr[GPT_SECTOR];
    if (!ocriscv_block_backend_read(be, disk_last * GPT_SECTOR, hdr, GPT_SECTOR)) return false;
    gpt_parsed_t b;
    if (!g_parse(be, disk_last, hdr, disk_last, false, &b)) return false;
    bool ok = b.alt_lba == 1 && b.entry_lba == expected_entry_lba &&
              b.last_usable <= expected_last_usable &&
              (b.last_usable == expected_last_usable || b.last_usable == src->last_usable) &&
              b.num_entries == src->num_entries && b.entry_size == src->entry_size &&
              b.entries_bytes == src->entries_bytes && memcmp(b.entries, src->entries, src->entries_bytes) == 0;
    g_free(&b);
    return ok;
}
static void g_build_header(const gpt_parsed_t *src, uint8_t out[GPT_SECTOR], uint64_t my, uint64_t alt,
                           uint64_t last_usable, uint64_t entry_lba) {
    memset(out, 0, GPT_SECTOR); memcpy(out, src->hdr, src->hdr_size ? src->hdr_size : 92);
    g_wr64(out + 24, my); g_wr64(out + 32, alt); g_wr64(out + 40, src->first_usable);
    g_wr64(out + 48, last_usable); g_wr64(out + 72, entry_lba);
    g_wr32(out + 80, src->num_entries); g_wr32(out + 84, src->entry_size);
    g_wr32(out + 88, ocriscv_crc32(src->entries, src->entries_bytes));
    g_wr32(out + 16, 0); g_wr32(out + 16, g_hdr_crc(out, src->hdr_size));
}
static bool g_write_entries_padded(ocriscv_block_backend_t *be, uint64_t lba, const gpt_parsed_t *src) {
    size_t padded = (size_t)(src->entry_sectors * GPT_SECTOR);
    uint8_t *buf = (uint8_t *)calloc(1, padded); if (!buf) return false;
    memcpy(buf, src->entries, src->entries_bytes);
    bool ok = ocriscv_block_backend_write(be, lba * GPT_SECTOR, buf, padded);
    free(buf); return ok;
}
static bool g_pmbr_update(ocriscv_block_backend_t *be, uint8_t mbr[GPT_SECTOR], uint64_t disk_last, bool *updated) {
    *updated = false;
    if (mbr[510] != 0x55 || mbr[511] != 0xAA) return true;
    uint32_t expect = disk_last > 0xFFFFFFFFULL ? 0xFFFFFFFFU : (uint32_t)disk_last;
    bool need = false;
    for (int p = 0; p < 4; ++p) {
        uint8_t *e = mbr + 446 + p * 16;
        if (e[4] == 0xEE && g_rd32(e + 8) == 1 && g_rd32(e + 12) != expect) { g_wr32(e + 12, expect); need = true; }
    }
    if (need) *updated = ocriscv_block_backend_write(be, 0, mbr, GPT_SECTOR);
    return !need || *updated;
}
bool ocriscv_gpt_repair_after_download(ocriscv_block_backend_t *be, uint64_t source_virtual_size_bytes,
                                       ocriscv_gpt_repair_result_t *out) {
    if (!be || !out) return false;
    memset(out, 0, sizeof(*out));
    if (ocriscv_block_backend_is_read_only(be)) return true;
    uint64_t disk_bytes = ocriscv_block_backend_size(be);
    if (disk_bytes < 34ULL * GPT_SECTOR) return true;
    uint64_t disk_last = disk_bytes / GPT_SECTOR - 1;
    uint8_t mbr[GPT_SECTOR], lba1[GPT_SECTOR], hdr[GPT_SECTOR];
    if (!ocriscv_block_backend_read(be, 0, mbr, GPT_SECTOR) || !ocriscv_block_backend_read(be, GPT_SECTOR, lba1, GPT_SECTOR)) return false;
    uint64_t src_last = source_virtual_size_bytes >= 34ULL * GPT_SECTOR ? source_virtual_size_bytes / GPT_SECTOR - 1 : 0;
    gpt_parsed_t primary; bool have_primary = g_parse(be, 1, lba1, disk_last, true, &primary);
    gpt_parsed_t src; memset(&src, 0, sizeof(src)); bool recovered = false, have_src = false;
    if (have_primary) { src = primary; primary.entries = NULL; have_src = true; }
    else {
        uint64_t cands[3]; int nc = 0;
        if (src_last >= 33 && src_last <= disk_last) cands[nc++] = src_last;
        if (memcmp(lba1, "EFI PART", 8) == 0) { uint64_t a = g_rd64(lba1 + 32); if (a >= 33 && a <= disk_last) { bool dup=false; for(int i=0;i<nc;++i) if(cands[i]==a) dup=true; if(!dup) cands[nc++]=a; } }
        if (disk_last >= 33) { bool dup=false; for(int i=0;i<nc;++i) if(cands[i]==disk_last) dup=true; if(!dup) cands[nc++]=disk_last; }
        for (int i = 0; i < nc; ++i) {
            if (!ocriscv_block_backend_read(be, cands[i] * GPT_SECTOR, hdr, GPT_SECTOR)) continue;
            gpt_parsed_t b;
            if (g_parse(be, cands[i], hdr, disk_last, false, &b)) { src = b; recovered = true; have_src = true; break; }
        }
    }
    if (!have_src) return true;
    uint64_t new_backup_tbl = disk_last - src.entry_sectors;
    uint64_t new_last_usable = new_backup_tbl - 1;
    uint64_t primary_entry_lba = recovered ? 2 : src.entry_lba;
    if (new_backup_tbl <= primary_entry_lba + src.entry_sectors - 1 || src.first_usable < primary_entry_lba + src.entry_sectors ||
        new_last_usable < src.first_usable || (src.max_end > 0 && new_last_usable < src.max_end)) { g_free(&src); return true; }
    bool needs_gpt = recovered || src.alt_lba != disk_last || src.last_usable < new_last_usable ||
                     (src.max_end > 0 && src.last_usable < src.max_end) ||
                     !g_backup_valid(be, disk_last, &src, new_backup_tbl, new_last_usable);
    bool mbr_sig = mbr[510] == 0x55 && mbr[511] == 0xAA;
    bool mbr_allzero = g_allzero(mbr, GPT_SECTOR);
    if (!needs_gpt && !mbr_sig) { /* no GPT write; still synthesize protective MBR only if empty */ }
    bool needs_mbr_update = mbr_sig;
    bool mbr_has_prot = false; bool mbr_size_wrong = false;
    if (mbr_sig) {
        uint32_t expect = disk_last > 0xFFFFFFFFULL ? 0xFFFFFFFFU : (uint32_t)disk_last;
        for (int p = 0; p < 4; ++p) { const uint8_t *e = mbr + 446 + p * 16; if (e[4] == 0xEE && g_rd32(e + 8) == 1) { mbr_has_prot = true; if (g_rd32(e + 12) != expect) mbr_size_wrong = true; } }
    }
    needs_mbr_update = mbr_size_wrong;
    if (!needs_gpt && !needs_mbr_update && !mbr_allzero) { g_free(&src); return true; }
    out->repaired = true; out->recovered_primary_from_backup = recovered;
    out->old_alternate_lba = recovered ? src.my_lba : src.alt_lba;
    out->new_alternate_lba = disk_last; out->new_last_usable_lba = new_last_usable;
    out->partition_entries = (int)src.num_entries;
    if (needs_gpt) {
        uint8_t bh[GPT_SECTOR], ph[GPT_SECTOR];
        if (!g_write_entries_padded(be, new_backup_tbl, &src)) { g_free(&src); return false; }
        g_build_header(&src, bh, disk_last, 1, new_last_usable, new_backup_tbl);
        if (!ocriscv_block_backend_write(be, disk_last * GPT_SECTOR, bh, GPT_SECTOR)) { g_free(&src); return false; }
        if (recovered && !g_write_entries_padded(be, primary_entry_lba, &src)) { g_free(&src); return false; }
        g_build_header(&src, ph, 1, disk_last, new_last_usable, primary_entry_lba);
        if (!ocriscv_block_backend_write(be, GPT_SECTOR, ph, GPT_SECTOR)) { g_free(&src); return false; }
        out->updated_tables = true;
    }
    if (needs_mbr_update) {
        bool upd = false;
        if (!g_pmbr_update(be, mbr, disk_last, &upd) || !upd) { g_free(&src); return false; }
        out->updated_protective_mbr = true;
    } else if (mbr_allzero) {
        uint8_t synth[GPT_SECTOR]; memset(synth, 0, sizeof(synth));
        uint8_t *e = synth + 446; e[2] = 0x02; e[4] = 0xEE; e[5] = e[6] = e[7] = 0xFF;
        g_wr32(e + 8, 1); g_wr32(e + 12, disk_last > 0xFFFFFFFFULL ? 0xFFFFFFFFU : (uint32_t)disk_last);
        synth[510] = 0x55; synth[511] = 0xAA;
        if (!ocriscv_block_backend_write(be, 0, synth, GPT_SECTOR)) { g_free(&src); return false; }
        out->synthesized_protective_mbr = true;
    }
    (void)needs_mbr_update;
    g_free(&src);
    return true;
}

/* ---------------- Mode B: non-destructive auto-heal on open ---------------- */
static bool g_starts_gpt(const uint8_t *p) { return memcmp(p, "EFI PART", 8) == 0; }
static bool g_has_mbr_sig(const uint8_t mbr[GPT_SECTOR]) { return mbr[510] == 0x55 && mbr[511] == 0xAA; }
static bool g_has_any_prot(const uint8_t mbr[GPT_SECTOR]) {
    if (!g_has_mbr_sig(mbr)) return false;
    for (int p = 0; p < 4; ++p) {
        const uint8_t *e = mbr + 446 + p * 16;
        if (e[4] == 0xEE && g_rd32(e + 8) == 1U) return true;
    }
    return false;
}
static bool g_healthy_pmbr(const uint8_t mbr[GPT_SECTOR], uint64_t disk_last) {
    if (!g_has_mbr_sig(mbr)) return false;
    uint32_t expect = disk_last > 0xFFFFFFFFULL ? 0xFFFFFFFFU : (uint32_t)disk_last;
    for (int p = 0; p < 4; ++p) {
        const uint8_t *e = mbr + 446 + p * 16;
        if (e[4] == 0xEE && g_rd32(e + 8) == 1U) return g_rd32(e + 12) == expect;
    }
    return false;
}
static bool g_pmbr_needs_update(const uint8_t mbr[GPT_SECTOR], uint64_t disk_last) {
    if (!g_has_mbr_sig(mbr)) return false;
    uint32_t expect = disk_last > 0xFFFFFFFFULL ? 0xFFFFFFFFU : (uint32_t)disk_last;
    for (int p = 0; p < 4; ++p) {
        const uint8_t *e = mbr + 446 + p * 16;
        if (e[4] == 0xEE && g_rd32(e + 8) == 1U && g_rd32(e + 12) != expect) return true;
    }
    return false;
}
static bool g_primary_quick_healthy(const uint8_t hdr[GPT_SECTOR], uint64_t disk_last) {
    if (!g_starts_gpt(hdr) || g_rd32(hdr + 8) != 0x00010000U) return false;
    uint32_t hs = g_rd32(hdr + 12);
    if (hs < 92U || hs > GPT_SECTOR) return false;
    if (g_rd32(hdr + 16) != g_hdr_crc(hdr, hs)) return false;
    uint64_t my = g_rd64(hdr + 24), alt = g_rd64(hdr + 32);
    uint64_t first = g_rd64(hdr + 40), last = g_rd64(hdr + 48);
    uint64_t entry_lba = g_rd64(hdr + 72);
    uint32_t num = g_rd32(hdr + 80), esz = g_rd32(hdr + 84);
    if (my != 1ULL || alt != disk_last) return false;
    if (num == 0U || num > GPT_MAX_ENTRIES || esz < 128U || esz > 1024U || (esz & (esz - 1U))) return false;
    uint64_t tb = (uint64_t)num * esz, esec = (tb + GPT_SECTOR - 1U) / GPT_SECTOR;
    if (esec == 0 || esec > disk_last + 1U) return false;
    uint64_t expected_last = disk_last - esec - 1U;
    return entry_lba >= 2ULL && entry_lba <= disk_last - esec + 1U &&
           first >= entry_lba + esec && last >= first && last <= expected_last;
}
static bool g_range_all_zero(ocriscv_block_backend_t *be, uint64_t start_lba, uint64_t end_lba) {
    if (start_lba > end_lba) return true;
    uint8_t *buf = (uint8_t *)malloc(64U * 1024U);
    if (!buf) return false;
    bool zero = true;
    uint64_t cur = start_lba;
    while (cur <= end_lba && zero) {
        uint64_t left = end_lba - cur + 1U;
        uint32_t batch = left > 128U ? 128U : (uint32_t)left;
        size_t bytes = (size_t)batch * GPT_SECTOR;
        if (!ocriscv_block_backend_read(be, cur * GPT_SECTOR, buf, bytes) || !g_allzero(buf, bytes)) zero = false;
        cur += batch;
    }
    free(buf);
    return zero;
}
static int g_append_unique(uint64_t *buf, int count, uint64_t value) {
    for (int i = 0; i < count; ++i) if (buf[i] == value) return count;
    buf[count] = value; return count + 1;
}
static int g_mode_b_candidates(const uint8_t lba1[GPT_SECTOR], uint64_t disk_last, uint64_t *out) {
    static const uint64_t probes[] = {
        16ULL << 20, 32ULL << 20, 64ULL << 20, 128ULL << 20, 256ULL << 20, 512ULL << 20,
        1ULL << 30, 2ULL << 30, 4ULL << 30, 8ULL << 30, 16ULL << 30, 32ULL << 30, 64ULL << 30
    };
    int count = 0;
    if (g_starts_gpt(lba1)) {
        uint64_t alt = g_rd64(lba1 + 32);
        if (alt >= 33ULL && alt <= disk_last) count = g_append_unique(out, count, alt);
    }
    for (size_t i = 0; i < sizeof(probes) / sizeof(probes[0]); ++i) {
        uint64_t cand = probes[i] / GPT_SECTOR - 1ULL;
        if (cand >= 33ULL && cand < disk_last) count = g_append_unique(out, count, cand);
    }
    count = g_append_unique(out, count, disk_last);
    return count;
}
bool ocriscv_gpt_auto_heal_on_open(ocriscv_block_backend_t *be, ocriscv_gpt_repair_result_t *out) {
    if (!be || !out) return false;
    memset(out, 0, sizeof(*out));
    if (ocriscv_block_backend_is_read_only(be)) return true;
    uint64_t disk_bytes = ocriscv_block_backend_size(be);
    if (disk_bytes < 34ULL * GPT_SECTOR) return true;
    uint64_t disk_last = disk_bytes / GPT_SECTOR - 1ULL;
    if (disk_last < 34ULL) return true;
    uint8_t mbr[GPT_SECTOR], lba1[GPT_SECTOR], eof[GPT_SECTOR];
    if (!ocriscv_block_backend_read(be, 0, mbr, GPT_SECTOR) ||
        !ocriscv_block_backend_read(be, GPT_SECTOR, lba1, GPT_SECTOR)) return false;
    /* O(1) healthy fast path. */
    if (g_primary_quick_healthy(lba1, disk_last) && g_healthy_pmbr(mbr, disk_last) &&
        ocriscv_block_backend_read(be, disk_last * GPT_SECTOR, eof, GPT_SECTOR) && g_starts_gpt(eof)) {
        return true;
    }
    gpt_parsed_t primary;
    gpt_parsed_t src; memset(&src, 0, sizeof(src));
    bool recovered = false, have_src = false;
    uint64_t found_backup = 0;
    if (g_parse(be, 1ULL, lba1, disk_last, true, &primary)) {
        src = primary; primary.entries = NULL; have_src = true;
    } else if (g_starts_gpt(lba1) || g_has_any_prot(mbr)) {
        uint64_t cands[16];
        int nc = g_mode_b_candidates(lba1, disk_last, cands);
        for (int i = 0; i < nc; ++i) {
            uint64_t cand = cands[i];
            if (cand < 33ULL || cand > disk_last) continue;
            uint8_t hdr[GPT_SECTOR];
            if (!ocriscv_block_backend_read(be, cand * GPT_SECTOR, hdr, GPT_SECTOR)) continue;
            gpt_parsed_t b;
            if (g_parse(be, cand, hdr, disk_last, false, &b)) {
                src = b; recovered = true; have_src = true; found_backup = cand; break;
            }
        }
    }
    if (!have_src) return true;
    if (src.entry_sectors > disk_last) { g_free(&src); return true; }
    uint64_t new_backup_tbl = disk_last - src.entry_sectors;
    uint64_t new_last_usable = new_backup_tbl - 1ULL;
    uint64_t primary_entry = recovered ? 2ULL : src.entry_lba;
    if (new_backup_tbl <= primary_entry + src.entry_sectors - 1ULL ||
        src.first_usable < primary_entry + src.entry_sectors ||
        new_last_usable < src.first_usable ||
        (src.max_end > 0 && new_last_usable < src.max_end)) {
        g_free(&src); return true;
    }
    bool needs_relocate, needs_write_primary;
    if (recovered) {
        needs_write_primary = true;
        needs_relocate = (found_backup != disk_last) ||
                         !g_backup_valid(be, disk_last, &src, new_backup_tbl, new_last_usable);
    } else {
        if (src.alt_lba > disk_last) { g_free(&src); return true; }
        bool backup_valid = g_backup_valid(be, disk_last, &src, new_backup_tbl, new_last_usable);
        needs_relocate = (src.alt_lba < disk_last) || !backup_valid;
        needs_write_primary = needs_relocate || (src.max_end > 0 && src.last_usable < src.max_end);
    }
    bool needs_pmbr_update = g_pmbr_needs_update(mbr, disk_last);
    bool needs_pmbr_synth = g_allzero(mbr, GPT_SECTOR);
    if (!needs_relocate && !needs_write_primary && !needs_pmbr_update && !needs_pmbr_synth) {
        g_free(&src); return true;
    }
    if (needs_relocate && !g_range_all_zero(be, new_backup_tbl, disk_last)) {
        g_free(&src); return true;
    }
    uint64_t old_alt = recovered ? src.my_lba : src.alt_lba;
    uint64_t effective_last = new_last_usable;
    if (needs_relocate) {
        if (!g_write_entries_padded(be, new_backup_tbl, &src)) { g_free(&src); return false; }
        uint8_t bh[GPT_SECTOR];
        g_build_header(&src, bh, disk_last, 1ULL, new_last_usable, new_backup_tbl);
        if (!ocriscv_block_backend_write(be, disk_last * GPT_SECTOR, bh, GPT_SECTOR)) { g_free(&src); return false; }
        if (recovered && !g_write_entries_padded(be, primary_entry, &src)) { g_free(&src); return false; }
        uint8_t ph[GPT_SECTOR];
        g_build_header(&src, ph, 1ULL, disk_last, new_last_usable, primary_entry);
        if (!ocriscv_block_backend_write(be, GPT_SECTOR, ph, GPT_SECTOR)) { g_free(&src); return false; }
    } else if (needs_write_primary) {
        if (src.last_usable < new_last_usable && src.last_usable >= src.max_end) effective_last = src.last_usable;
        if (recovered && !g_write_entries_padded(be, primary_entry, &src)) { g_free(&src); return false; }
        uint8_t ph[GPT_SECTOR];
        g_build_header(&src, ph, 1ULL, disk_last, effective_last, primary_entry);
        if (!ocriscv_block_backend_write(be, GPT_SECTOR, ph, GPT_SECTOR)) { g_free(&src); return false; }
    }
    bool updated_pmbr = false, synth_pmbr = false;
    if (needs_pmbr_update) {
        bool upd = false;
        if (!g_pmbr_update(be, mbr, disk_last, &upd) || !upd) { g_free(&src); return false; }
        updated_pmbr = true;
    } else if (needs_pmbr_synth) {
        uint8_t synth[GPT_SECTOR]; memset(synth, 0, sizeof(synth));
        uint8_t *e = synth + 446; e[2] = 0x02; e[4] = 0xEE; e[5] = e[6] = e[7] = 0xFF;
        g_wr32(e + 8, 1); g_wr32(e + 12, disk_last > 0xFFFFFFFFULL ? 0xFFFFFFFFU : (uint32_t)disk_last);
        synth[510] = 0x55; synth[511] = 0xAA;
        if (!ocriscv_block_backend_write(be, 0, synth, GPT_SECTOR)) { g_free(&src); return false; }
        synth_pmbr = true;
    }
    out->repaired = true;
    out->recovered_primary_from_backup = recovered;
    out->updated_tables = needs_relocate || needs_write_primary;
    out->updated_protective_mbr = updated_pmbr;
    out->synthesized_protective_mbr = synth_pmbr;
    out->old_alternate_lba = old_alt;
    out->new_alternate_lba = disk_last;
    out->new_last_usable_lba = effective_last;
    out->partition_entries = (int)src.num_entries;
    g_free(&src);
    return true;
}

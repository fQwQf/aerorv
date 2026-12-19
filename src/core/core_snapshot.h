#ifndef OCRISCV_CORE_SNAPSHOT_H
#define OCRISCV_CORE_SNAPSHOT_H

/* ============================================================================
 * Pure-C VM snapshot export/import (OCRSNAP1 binary container)
 * ========================================================================== */
typedef struct snap_buf { uint8_t *data; size_t len, cap; bool fail; } snap_buf_t;
static void snap_put(snap_buf_t *b, const void *src, size_t n) {
    if (b->fail) return;
    if (n > SIZE_MAX - b->len) { b->fail = true; return; }
    size_t need = b->len + n;
    if (need > b->cap) {
        size_t nc = b->cap ? b->cap : 4096U;
        while (nc < need) { if (nc > SIZE_MAX / 2U) { nc = need; break; } nc *= 2U; }
        uint8_t *nd = (uint8_t *)realloc(b->data, nc);
        if (!nd) { b->fail = true; return; }
        b->data = nd; b->cap = nc;
    }
    if (n > 0) memcpy(b->data + b->len, src, n);
    b->len += n;
}
static void snap_put_u8(snap_buf_t *b, uint8_t v) { snap_put(b, &v, 1); }
static void snap_put_u32(snap_buf_t *b, uint32_t v) { uint8_t x[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)}; snap_put(b,x,4); }
static void snap_put_u64(snap_buf_t *b, uint64_t v) { uint8_t x[8]; for(int i=0;i<8;i++) x[i]=(uint8_t)(v>>(i*8)); snap_put(b,x,8); }
typedef struct snap_rd { const uint8_t *data; size_t len, pos; bool fail; } snap_rd_t;
static void snap_get(snap_rd_t *r, void *dst, size_t n) {
    if (r->fail || r->pos > r->len || n > r->len - r->pos) { r->fail = true; return; }
    if (n > 0) memcpy(dst, r->data + r->pos, n);
    r->pos += n;
}
static uint8_t snap_get_u8(snap_rd_t *r) { uint8_t v=0; snap_get(r,&v,1); return v; }
static uint32_t snap_get_u32(snap_rd_t *r) { uint8_t x[4]={0}; snap_get(r,x,4); return (uint32_t)x[0]|((uint32_t)x[1]<<8)|((uint32_t)x[2]<<16)|((uint32_t)x[3]<<24); }
static uint64_t snap_get_u64(snap_rd_t *r) { uint8_t x[8]={0}; snap_get(r,x,8); uint64_t v=0; for(int i=7;i>=0;i--) v=(v<<8)|x[i]; return v; }

bool ocriscv_snapshot_register(ocriscv_machine_t *machine, const char *name, void *user,
                               ocriscv_snapshot_save_fn save, ocriscv_snapshot_load_fn load) {
    if (machine == NULL || name == NULL || name[0] == '\0' || save == NULL || load == NULL) return false;
    for (ocriscv_snap_codec_t *c = machine->snap_codecs; c != NULL; c = c->next) {
        if (strcmp(c->name, name) == 0) {
            c->user = user; c->save = save; c->load = load;
            return true;
        }
    }
    ocriscv_snap_codec_t *c = (ocriscv_snap_codec_t *)calloc(1U, sizeof(*c));
    if (c == NULL) return false;
    size_t nl = strlen(name) + 1U;
    c->name = (char *)malloc(nl);
    if (c->name == NULL) { free(c); return false; }
    memcpy(c->name, name, nl);
    c->user = user; c->save = save; c->load = load;
    c->next = NULL;
    ocriscv_snap_codec_t **pp = &machine->snap_codecs;
    while (*pp != NULL) pp = &(*pp)->next;
    *pp = c;
    return true;
}

bool ocriscv_snapshot_unregister(ocriscv_machine_t *machine, const char *name) {
    if (machine == NULL || name == NULL || name[0] == '\0') return false;
    ocriscv_snap_codec_t **pp = &machine->snap_codecs;
    while (*pp != NULL) {
        ocriscv_snap_codec_t *cur = *pp;
        if (strcmp(cur->name, name) == 0) {
            *pp = cur->next;
            free(cur->name);
            free(cur);
            return true;
        }
        pp = &cur->next;
    }
    return false;
}

static void snap_put_hart_states(snap_buf_t *b, rv64_machine_t *m) {
    for (uint32_t h = 0; h < m->num_harts; ++h) {
        rv64_cpu_t *c = m->harts[h];
        if (c == NULL) { snap_put_u8(b, 0); continue; }
        snap_put_u8(b, 1);
        snap_put_u64(b, c->pc);
        snap_put(b, c->regs, sizeof(c->regs));
        snap_put(b, c->fregs, sizeof(c->fregs));
        snap_put_u32(b, (uint32_t)c->privilege);
        snap_put_u32(b, (uint32_t)c->host_sbi_enabled);
        snap_put_u32(b, (uint32_t)c->res_valid);
        snap_put_u32(b, (uint32_t)c->pending_ecall_len);
        snap_put_u32(b, c->hart_state);
        snap_put_u64(b, c->res_addr);
        snap_put_u64(b, c->lr_res_val);
        snap_put_u64(b, c->mstatus);
        snap_put_u64(b, c->misa);
        snap_put_u64(b, c->medeleg);
        snap_put_u64(b, c->mideleg);
        snap_put_u64(b, c->mie);
        snap_put_u64(b, c->mtvec);
        snap_put_u64(b, c->mcounteren);
        snap_put_u64(b, c->mscratch);
        snap_put_u64(b, c->mepc);
        snap_put_u64(b, c->mcause);
        snap_put_u64(b, c->mtval);
        snap_put_u64(b, c->mip);
        snap_put_u64(b, c->mcycle);
        snap_put_u64(b, c->minstret);
        snap_put_u64(b, c->stvec);
        snap_put_u64(b, c->scounteren);
        snap_put_u64(b, c->sscratch);
        snap_put_u64(b, c->sepc);
        snap_put_u64(b, c->scause);
        snap_put_u64(b, c->stval);
        snap_put_u64(b, c->satp);
        snap_put_u32(b, c->fcsr);
        snap_put(b, c->vregs, sizeof(c->vregs));
        snap_put_u64(b, c->vstart);
        snap_put_u64(b, c->vl);
        snap_put_u64(b, c->vtype);
        snap_put_u32(b, c->vcsr);
    }
}
static bool snap_get_hart_states(snap_rd_t *r, rv64_machine_t *m) {
    for (uint32_t h = 0; h < m->num_harts; ++h) {
        uint8_t present = snap_get_u8(r);
        if (r->fail) return false;
        rv64_cpu_t *c = m->harts[h];
        if (!present) continue;
        if (!c) return false;
        c->pc = snap_get_u64(r);
        snap_get(r, c->regs, sizeof(c->regs));
        snap_get(r, c->fregs, sizeof(c->fregs));
        c->privilege = (int32_t)snap_get_u32(r);
        c->host_sbi_enabled = (int32_t)snap_get_u32(r);
        c->res_valid = (int32_t)snap_get_u32(r);
        c->pending_ecall_len = (int32_t)snap_get_u32(r);
        c->hart_state = snap_get_u32(r);
        c->res_addr = snap_get_u64(r);
        c->lr_res_val = snap_get_u64(r);
        c->mstatus = snap_get_u64(r);
        c->misa = snap_get_u64(r);
        c->medeleg = snap_get_u64(r);
        c->mideleg = snap_get_u64(r);
        c->mie = snap_get_u64(r);
        c->mtvec = snap_get_u64(r);
        c->mcounteren = snap_get_u64(r);
        c->mscratch = snap_get_u64(r);
        c->mepc = snap_get_u64(r);
        c->mcause = snap_get_u64(r);
        c->mtval = snap_get_u64(r);
        c->mip = snap_get_u64(r);
        c->mcycle = snap_get_u64(r);
        c->minstret = snap_get_u64(r);
        c->stvec = snap_get_u64(r);
        c->scounteren = snap_get_u64(r);
        c->sscratch = snap_get_u64(r);
        c->sepc = snap_get_u64(r);
        c->scause = snap_get_u64(r);
        c->stval = snap_get_u64(r);
        c->satp = snap_get_u64(r);
        c->fcsr = snap_get_u32(r);
        snap_get(r, c->vregs, sizeof(c->vregs));
        c->vstart = snap_get_u64(r);
        c->vl = snap_get_u64(r);
        c->vtype = snap_get_u64(r);
        c->vcsr = snap_get_u32(r);
        if (r->fail) return false;
    }
    return !r->fail;
}
static bool snap_put_sections(snap_buf_t *b, ocriscv_machine_t *machine) {
    uint32_t codec_count = 0U;
    for (ocriscv_snap_codec_t *sc = machine->snap_codecs; sc != NULL; sc = sc->next) codec_count++;
    snap_put_u32(b, codec_count);
    for (ocriscv_snap_codec_t *sc = machine->snap_codecs; sc != NULL; sc = sc->next) {
        uint8_t *blob = NULL;
        size_t blen = 0U;
        if (!sc->save(sc->user, &blob, &blen) || (blen > 0U && blob == NULL)) {
            free(blob);
            b->fail = true;
            return false;
        }
        size_t nlen = strlen(sc->name);
        snap_put_u32(b, (uint32_t)nlen);
        snap_put(b, sc->name, nlen);
        snap_put_u32(b, (uint32_t)blen);
        snap_put(b, blob, blen);
        free(blob);
        if (b->fail) return false;
    }
    return !b->fail;
}
static bool snap_get_sections(snap_rd_t *r, ocriscv_machine_t *machine) {
    uint32_t section_count = snap_get_u32(r);
    if (r->fail || section_count > 1024U) return false;
    for (uint32_t si = 0; si < section_count; ++si) {
        uint32_t name_len = snap_get_u32(r);
        if (r->fail || name_len == 0U || name_len > 256U || name_len > r->len - r->pos) {
            r->fail = true;
            return false;
        }
        char name[257];
        snap_get(r, name, name_len);
        name[name_len] = '\0';
        uint32_t data_len = snap_get_u32(r);
        if (r->fail || data_len > r->len - r->pos) {
            r->fail = true;
            return false;
        }
        const uint8_t *payload = r->data + r->pos;
        r->pos += data_len;
        ocriscv_snap_codec_t *codec = NULL;
        for (ocriscv_snap_codec_t *sc = machine->snap_codecs; sc != NULL; sc = sc->next) {
            if (strcmp(sc->name, name) == 0) { codec = sc; break; }
        }
        if (codec != NULL && !codec->load(codec->user, payload, (size_t)data_len)) {
            return false;
        }
    }
    return !r->fail;
}
static void snap_flush_restored(rv64_machine_t *m) {
    for (uint32_t h = 0; h < m->num_harts; ++h) {
        if (!m->harts[h]) continue;
        tlb_flush(m->harts[h]);
        rv64_softmmu_sync_active(m->harts[h]);
        if (m->harts[h]->jit) rv64_jit_flush(m->harts[h]);
    }
}

uint8_t *ocriscv_snapshot_export(ocriscv_machine_t *machine, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (machine == NULL || machine->m == NULL) return NULL;
    rv64_machine_t *m = machine->m;
    snap_buf_t b; memset(&b, 0, sizeof(b));
    snap_put(&b, "OCRSNAP1", 8);
    snap_put_u32(&b, 2U);
    snap_put_u64(&b, m->ram_base);
    snap_put_u64(&b, m->ram_size);
    snap_put_u32(&b, m->num_harts);
    uint32_t saved_pages = 0;
    for (uint32_t i = 0; i < m->page_count; ++i) if (m->pages && m->pages[i] != NULL) saved_pages++;
    snap_put_u32(&b, saved_pages);
    if (m->pages) {
        for (uint32_t i = 0; i < m->page_count; ++i) {
            if (m->pages[i] == NULL) continue;
            uint32_t plen = ram_page_length_m(m, i);
            snap_put_u32(&b, i);
            snap_put_u32(&b, plen);
            snap_put(&b, m->pages[i], plen);
        }
    }
    snap_put_hart_states(&b, m);
    (void)snap_put_sections(&b, machine);
    if (b.fail) { free(b.data); return NULL; }
    if (out_len) *out_len = b.len;
    return b.data;
}
bool ocriscv_snapshot_import(ocriscv_machine_t *machine, const uint8_t *data, size_t len) {
    if (machine == NULL || machine->m == NULL || data == NULL) return false;
    rv64_machine_t *m = machine->m;
    snap_rd_t r; memset(&r, 0, sizeof(r)); r.data = data; r.len = len;
    char magic[8]; snap_get(&r, magic, 8);
    if (r.fail || memcmp(magic, "OCRSNAP1", 8) != 0) return false;
    uint32_t version = snap_get_u32(&r);
    uint64_t ram_base = snap_get_u64(&r), ram_size = snap_get_u64(&r);
    uint32_t num_harts = snap_get_u32(&r);
    if (r.fail || (version != 1U && version != 2U) ||
        ram_base != m->ram_base || ram_size != m->ram_size || num_harts != m->num_harts) return false;
    uint32_t saved_pages = snap_get_u32(&r);
    if (r.fail || saved_pages > m->page_count) return false;
    ram_clear_m(m);
    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    for (uint32_t k = 0; k < saved_pages; ++k) {
        uint32_t idx = snap_get_u32(&r), plen = snap_get_u32(&r);
        if (r.fail || idx >= m->page_count || plen > RV_RAM_PAGE_SIZE || plen > r.len - r.pos) { ram_clear_m(m); return false; }
        uint8_t *pg = ram_get_or_alloc_page_m(m, single_ctx, idx);
        if (!pg) { ram_clear_m(m); return false; }
        uint32_t expected = ram_page_length_m(m, idx);
        uint32_t copy_len = plen < expected ? plen : expected;
        if (copy_len > 0) memcpy(pg, r.data + r.pos, copy_len);
        r.pos += plen;
    }
    if (!snap_get_hart_states(&r, m)) { ram_clear_m(m); return false; }
    if (version >= 2U && !snap_get_sections(&r, machine)) return false;
    snap_flush_restored(m);
    return true;
}

#define SNAP_FILE_HDR_SIZE 4096U
#define SNAP_FILE_VERSION  3U
static uint32_t snap_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t snap_le64(const uint8_t *p) {
    uint64_t v = 0ULL;
    for (int i = 7; i >= 0; --i) v = (v << 8) | (uint64_t)p[i];
    return v;
}
static void snap_store_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void snap_store_le64(uint8_t *p, uint64_t v) {
    for (int i = 0; i < 8; ++i) { p[i] = (uint8_t)v; v >>= 8; }
}
static bool snap_align_up_4k(uint64_t v, uint64_t *out) {
    if (v > UINT64_MAX - (SNAP_FILE_HDR_SIZE - 1U)) return false;
    *out = (v + (SNAP_FILE_HDR_SIZE - 1U)) & ~((uint64_t)SNAP_FILE_HDR_SIZE - 1ULL);
    return true;
}
static void snap_build_v3_header(uint8_t hdr[SNAP_FILE_HDR_SIZE], uint64_t ram_base,
                                 uint64_t ram_size, uint32_t num_harts, uint64_t meta_len,
                                 uint64_t ram_offset, uint64_t ram_image_len, uint32_t page_count) {
    memset(hdr, 0, SNAP_FILE_HDR_SIZE);
    memcpy(hdr, "OCRSNAP1", 8);
    snap_store_le32(hdr + 8, SNAP_FILE_VERSION);
    snap_store_le32(hdr + 12, SNAP_FILE_HDR_SIZE);
    snap_store_le64(hdr + 16, ram_base);
    snap_store_le64(hdr + 24, ram_size);
    snap_store_le32(hdr + 32, num_harts);
    snap_store_le32(hdr + 36, 1U); /* bit0: sparse file-backed RAM image */
    snap_store_le64(hdr + 40, SNAP_FILE_HDR_SIZE);
    snap_store_le64(hdr + 48, meta_len);
    snap_store_le64(hdr + 56, ram_offset);
    snap_store_le64(hdr + 64, ram_image_len);
    snap_store_le32(hdr + 72, page_count);
}
static bool snap_parse_v3_header(const uint8_t hdr[SNAP_FILE_HDR_SIZE], rv64_machine_t *m,
                                 uint64_t *out_meta_len, uint64_t *out_ram_offset,
                                 uint64_t *out_ram_image_len) {
    if (memcmp(hdr, "OCRSNAP1", 8) != 0 || snap_le32(hdr + 8) != SNAP_FILE_VERSION ||
        snap_le32(hdr + 12) != SNAP_FILE_HDR_SIZE) return false;
    uint64_t ram_base = snap_le64(hdr + 16), ram_size = snap_le64(hdr + 24);
    uint32_t num_harts = snap_le32(hdr + 32);
    uint64_t meta_offset = snap_le64(hdr + 40), meta_len = snap_le64(hdr + 48);
    uint64_t ram_offset = snap_le64(hdr + 56), ram_image_len = snap_le64(hdr + 64);
    uint32_t page_count = snap_le32(hdr + 72);
    if (ram_base != m->ram_base || ram_size != m->ram_size || num_harts != m->num_harts ||
        page_count != m->page_count || meta_offset != SNAP_FILE_HDR_SIZE) return false;
    uint64_t expected_ram_len = 0ULL;
    if (!snap_align_up_4k(ram_size, &expected_ram_len) || ram_image_len != expected_ram_len) return false;
    if ((ram_offset & (SNAP_FILE_HDR_SIZE - 1ULL)) != 0ULL) return false;
    uint64_t meta_end = 0ULL;
    if (meta_len > UINT64_MAX - meta_offset) return false;
    meta_end = meta_offset + meta_len;
    if (ram_offset < meta_end) return false;
    if (ram_offset > UINT64_MAX - ram_image_len) return false;
    *out_meta_len = meta_len;
    *out_ram_offset = ram_offset;
    *out_ram_image_len = ram_image_len;
    return true;
}

#if !defined(_WIN32)
static bool snap_fd_write_all(int fd, const void *data, size_t len, uint64_t off) {
    const uint8_t *p = (const uint8_t *)data;
    while (len > 0U) {
        size_t chunk = len > (size_t)(1U << 30) ? (size_t)(1U << 30) : len;
        ssize_t n = pwrite(fd, p, chunk, (off_t)off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p += (size_t)n;
        len -= (size_t)n;
        off += (uint64_t)n;
    }
    return true;
}
static bool snap_fd_read_all(int fd, void *data, size_t len, uint64_t off) {
    uint8_t *p = (uint8_t *)data;
    while (len > 0U) {
        size_t chunk = len > (size_t)(1U << 30) ? (size_t)(1U << 30) : len;
        ssize_t n = pread(fd, p, chunk, (off_t)off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p += (size_t)n;
        len -= (size_t)n;
        off += (uint64_t)n;
    }
    return true;
}
static bool snap_page_is_zero(const uint8_t *p, uint32_t len) {
#if defined(OCRISCV_MINIMAL)
    uint32_t i = 0U;
    if ((((uintptr_t)p) & 7U) == 0U) {
        const uint64_t *w = (const uint64_t *)(const void *)p;
        uint32_t n64 = len >> 3U;
        for (uint32_t k = 0U; k < n64; ++k) {
            if (w[k] != 0ULL) return false;
        }
        i = n64 << 3U;
    }
    for (; i < len; ++i) {
        if (p[i] != 0U) return false;
    }
    return true;
#else
    static const uint8_t zeros[RV_RAM_PAGE_SIZE];
    return memcmp(p, zeros, len) == 0;
#endif
}
static bool snap_save_v3_file(ocriscv_machine_t *machine, const char *path) {
    if (machine == NULL || machine->m == NULL || path == NULL) return false;
    rv64_machine_t *m = machine->m;
    snap_buf_t meta; memset(&meta, 0, sizeof(meta));
    uint32_t saved_pages = 0U;
    if (m->pages != NULL) {
        for (uint32_t i = 0; i < m->page_count; ++i) {
            if (__atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE) != NULL) saved_pages++;
        }
    }
    snap_put_u32(&meta, saved_pages);
    if (saved_pages > 0U) {
        if (m->pages == NULL) { free(meta.data); return false; }
        for (uint32_t i = 0; i < m->page_count; ++i) {
            if (__atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE) == NULL) continue;
            snap_put_u32(&meta, i);
            snap_put_u32(&meta, ram_page_length_m(m, i));
        }
    }
    snap_put_hart_states(&meta, m);
    if (!snap_put_sections(&meta, machine) || meta.fail) {
        free(meta.data);
        return false;
    }
    uint64_t meta_len = (uint64_t)meta.len;
    uint64_t meta_end = SNAP_FILE_HDR_SIZE + meta_len;
    uint64_t ram_offset = 0ULL, ram_image_len = 0ULL;
    if (!snap_align_up_4k(meta_end, &ram_offset) ||
        !snap_align_up_4k(m->ram_size, &ram_image_len) ||
        ram_offset > UINT64_MAX - ram_image_len) {
        free(meta.data);
        return false;
    }
    uint64_t file_size = ram_offset + ram_image_len;
    if ((uint64_t)(off_t)ram_offset != ram_offset || (uint64_t)(off_t)file_size != file_size) {
        free(meta.data);
        return false;
    }
    uint8_t hdr[SNAP_FILE_HDR_SIZE];
    snap_build_v3_header(hdr, m->ram_base, m->ram_size, m->num_harts,
                         meta_len, ram_offset, ram_image_len, m->page_count);
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) { free(meta.data); return false; }
    bool ok = ftruncate(fd, (off_t)file_size) == 0 &&
              snap_fd_write_all(fd, hdr, SNAP_FILE_HDR_SIZE, 0ULL) &&
              snap_fd_write_all(fd, meta.data, meta.len, SNAP_FILE_HDR_SIZE);
    free(meta.data);
    if (ok && saved_pages > 0U && m->pages != NULL) {
        for (uint32_t i = 0; i < m->page_count; ++i) {
            const uint8_t *page = __atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE);
            if (page == NULL) continue;
            uint32_t plen = ram_page_length_m(m, i);
            if (plen == 0U || snap_page_is_zero(page, plen)) continue;
            uint64_t off = ram_offset + (uint64_t)i * (uint64_t)RV_RAM_PAGE_SIZE;
            if (!snap_fd_write_all(fd, page, plen, off)) { ok = false; break; }
        }
    }
    if (close(fd) != 0) ok = false;
    if (!ok) unlink(path);
    return ok;
}
static bool snap_load_v3_file(ocriscv_machine_t *machine, const char *path) {
    if (machine == NULL || machine->m == NULL || path == NULL) return false;
    rv64_machine_t *m = machine->m;
    int fd = open(path, O_RDONLY);
    if (fd < 0) return false;
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size < (off_t)SNAP_FILE_HDR_SIZE) { close(fd); return false; }
    uint64_t file_size = (uint64_t)st.st_size;
    uint8_t hdr[SNAP_FILE_HDR_SIZE];
    if (!snap_fd_read_all(fd, hdr, SNAP_FILE_HDR_SIZE, 0ULL)) { close(fd); return false; }
    uint64_t meta_len = 0ULL, ram_offset = 0ULL, ram_image_len = 0ULL;
    if (!snap_parse_v3_header(hdr, m, &meta_len, &ram_offset, &ram_image_len)) { close(fd); return false; }
    if (meta_len > (uint64_t)SIZE_MAX || meta_len > UINT64_MAX - SNAP_FILE_HDR_SIZE ||
        SNAP_FILE_HDR_SIZE + meta_len > file_size ||
        ram_image_len > (uint64_t)SIZE_MAX ||
        ram_offset > file_size || ram_image_len > file_size - ram_offset) {
        close(fd);
        return false;
    }
    uint8_t *meta = (uint8_t *)malloc((size_t)(meta_len > 0U ? meta_len : 1U));
    if (meta == NULL) { close(fd); return false; }
    if (meta_len > 0U && !snap_fd_read_all(fd, meta, (size_t)meta_len, SNAP_FILE_HDR_SIZE)) {
        free(meta); close(fd); return false;
    }
    void *map = NULL;
    if (ram_image_len > 0U) {
        map = mmap(NULL, (size_t)ram_image_len, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd, (off_t)ram_offset);
        if (map == MAP_FAILED) { map = NULL; free(meta); close(fd); return false; }
    }
    close(fd);
    fd = -1;
    bool success = false, committed = false;
    uint32_t *idxs = NULL;
    snap_rd_t r; memset(&r, 0, sizeof(r));
    r.data = meta; r.len = (size_t)meta_len;
    uint32_t saved_pages = snap_get_u32(&r);
    if (r.fail || saved_pages > m->page_count || (saved_pages > 0U && m->pages == NULL)) goto done;
    if (saved_pages > 0U) {
        idxs = (uint32_t *)malloc((size_t)saved_pages * sizeof(*idxs));
        if (idxs == NULL) goto done;
    }
    for (uint32_t k = 0; k < saved_pages; ++k) {
        uint32_t idx = snap_get_u32(&r), plen = snap_get_u32(&r);
        if (r.fail || idx >= m->page_count || plen != ram_page_length_m(m, idx)) goto done;
        idxs[k] = idx;
    }
    ram_clear_m(m);
    committed = true;
    if (map != NULL) {
        m->ram_cow_base = (uint8_t *)map;
        m->ram_cow_len = (size_t)ram_image_len;
        for (uint32_t k = 0; k < saved_pages; ++k) {
            uint32_t idx = idxs[k];
            __atomic_store_n(&m->pages[idx], m->ram_cow_base + (size_t)idx * (size_t)RV_RAM_PAGE_SIZE,
                             __ATOMIC_RELEASE);
        }
    }
    if (snap_get_hart_states(&r, m) && snap_get_sections(&r, machine)) {
        snap_flush_restored(m);
        success = true;
    }
done:
    if (!success) {
        if (committed) {
            ram_clear_m(m);
        } else if (map != NULL) {
            munmap(map, (size_t)ram_image_len);
        }
    }
    if (fd >= 0) close(fd);
    free(idxs);
    free(meta);
    return success;
}
#endif /* !_WIN32 */

bool ocriscv_snapshot_save_file(ocriscv_machine_t *machine, const char *path) {
    if (!path) return false;
#if !defined(_WIN32)
    return snap_save_v3_file(machine, path);
#else
    size_t len = 0;
    uint8_t *blob = ocriscv_snapshot_export(machine, &len);
    if (!blob) return false;
    FILE *f = fopen(path, "wb");
    if (!f) { free(blob); return false; }
    bool wrote = (fwrite(blob, 1, len, f) == len);
    bool closed = (fclose(f) == 0);
    bool ok = wrote && closed;
    free(blob);
    return ok;
#endif
}
bool ocriscv_snapshot_load_file(ocriscv_machine_t *machine, const char *path) {
    if (!path) return false;
#if !defined(_WIN32)
    {
        int fd = open(path, O_RDONLY);
        if (fd < 0) return false;
        uint8_t peek[12];
        bool is_v3 = false;
        if (snap_fd_read_all(fd, peek, sizeof(peek), 0ULL) &&
            memcmp(peek, "OCRSNAP1", 8) == 0 && snap_le32(peek + 8) == SNAP_FILE_VERSION) {
            is_v3 = true;
        }
        close(fd);
        if (is_v3) return snap_load_v3_file(machine, path);
    }
#endif
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    long end = ftell(f);
    if (end <= 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return false; }
    uint8_t *buf = (uint8_t *)malloc((size_t)end);
    if (!buf) { fclose(f); return false; }
    bool ok = fread(buf, 1, (size_t)end, f) == (size_t)end;
    fclose(f);
    if (ok) ok = ocriscv_snapshot_import(machine, buf, (size_t)end);
    free(buf);
    return ok;
}

#endif /* OCRISCV_CORE_SNAPSHOT_H */

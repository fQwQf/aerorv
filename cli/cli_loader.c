/* ELF64, gzipped kernel/PFlash image loaders, FDT exporter, and PPM dump helpers. */
#include "cli_internal.h"

static uint16_t rd16_le(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t rd32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64_le(const uint8_t *p) { return (uint64_t)rd32_le(p) | ((uint64_t)rd32_le(p + 4) << 32); }

uint8_t *cli_read_file(const char *path, size_t *out_len) {
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        fprintf(stderr, "aerovm: cannot open %s: %s\n", path, strerror(errno));
        return NULL;
    }
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return NULL; }
    long end = ftell(f);
    if (end < 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return NULL; }
    size_t len = (size_t)end;
    uint8_t *buf = (uint8_t *)malloc(len > 0U ? len : 1U);
    if (buf == NULL) { fclose(f); return NULL; }
    if (len > 0U && fread(buf, 1U, len, f) != len) {
        fprintf(stderr, "aerovm: short read on %s\n", path);
        free(buf); fclose(f); return NULL;
    }
    fclose(f);
    *out_len = len;
    return buf;
}


bool cli_parse_elf64(const uint8_t *buf, size_t len, uint64_t *entry,
                        cli_elf_seg_t *segs, uint32_t *seg_count,
                        uint64_t *min_addr, uint64_t *max_addr,
                        aerovm_arch_t *out_elf_arch) {
    if (len < 64U || buf[0] != 0x7f || buf[1] != 'E' || buf[2] != 'L' || buf[3] != 'F') {
        fprintf(stderr, "aerovm: not an ELF file\n");
        return false;
    }
    if (buf[4] != 2U || buf[5] != 1U) {
        fprintf(stderr, "aerovm: expected ELF64 little-endian\n");
        return false;
    }
    uint16_t em = rd16_le(buf + 18);
    if (em == 243U) {
        if (out_elf_arch) *out_elf_arch = AEROVM_ARCH_RISCV64;
    } else if (em == 258U) {
        if (out_elf_arch) *out_elf_arch = AEROVM_ARCH_LOONGARCH64;
    } else {
        fprintf(stderr, "aerovm: expected ELF machine RISC-V (243) or LoongArch (258), got %u\n", (unsigned)em);
        return false;
    }
    *entry = rd64_le(buf + 24);
    uint64_t phoff = rd64_le(buf + 32);
    uint16_t phentsize = rd16_le(buf + 54);
    uint16_t phnum = rd16_le(buf + 56);
    if (phentsize < 56U || phnum > CLI_MAX_ELF_PHDRS) {
        fprintf(stderr, "aerovm: unsupported ELF program header table\n");
        return false;
    }
    if (phoff > len || (uint64_t)phnum * (uint64_t)phentsize > len - phoff) {
        fprintf(stderr, "aerovm: truncated ELF program headers\n");
        return false;
    }
    uint32_t n = 0U;
    uint64_t lo = UINT64_MAX, hi = 0ULL;
    for (uint16_t i = 0U; i < phnum; ++i) {
        const uint8_t *ph = buf + phoff + (uint64_t)i * (uint64_t)phentsize;
        uint32_t type = rd32_le(ph);
        if (type != 1U) continue;
        uint64_t off = rd64_le(ph + 8);
        uint64_t vaddr = rd64_le(ph + 16);
        uint64_t paddr = rd64_le(ph + 24);
        uint64_t filesz = rd64_le(ph + 32);
        uint64_t memsz = rd64_le(ph + 40);
        if (memsz < filesz || off > len || filesz > len - off) {
            fprintf(stderr, "aerovm: invalid ELF PT_LOAD segment %u\n", (unsigned)i);
            return false;
        }
        if (n >= CLI_MAX_ELF_PHDRS) return false;
        segs[n].offset = off; segs[n].vaddr = vaddr; segs[n].paddr = paddr;
        segs[n].filesz = filesz; segs[n].memsz = memsz;
        ++n;
        uint64_t load = paddr != 0ULL ? paddr : vaddr;
        if (load < lo) lo = load;
        uint64_t end = load + memsz;
        if (end < load) return false;
        if (end > hi) hi = end;
    }
    if (n == 0U) {
        fprintf(stderr, "aerovm: ELF has no PT_LOAD segments\n");
        return false;
    }
    *seg_count = n; *min_addr = lo; *max_addr = hi;
    return true;
}

uint32_t cli_effective_fdt_flags(const cli_opts_t *o) {
    uint32_t f = o->fdt_flags;
    if (o->pci_enabled) f |= AEROVM_FDT_PCI_ECAM;
    if (o->virtio_net) f |= AEROVM_FDT_VIRTIO_NET;
    if (o->virtio_console) f |= AEROVM_FDT_VIRTIO_CONSOLE;
    if (o->virtio_gpu) f |= AEROVM_FDT_VIRTIO_GPU;
    if (o->virtio_input) f |= AEROVM_FDT_VIRTIO_INPUT;
    if (o->virtio_sound) f |= AEROVM_FDT_VIRTIO_SOUND;
    if (o->virtio_scsi || o->scsi_count > 0) f |= AEROVM_FDT_VIRTIO_SCSI;
    if (o->virtio_ipc) f |= AEROVM_FDT_IPC_BRIDGE;
    if (o->virtio_gfx) f |= AEROVM_FDT_GFX_ACCEL;
    if (o->sb16) f |= AEROVM_FDT_ISA_SB16;
    if (o->with_rtc) f |= AEROVM_FDT_GOLDFISH_RTC;
    if (o->with_fwcfg) f |= AEROVM_FDT_FW_CFG;
    if (o->pflash_path != NULL) f |= AEROVM_FDT_PFLASH;
    if (o->edk2_mode) f |= AEROVM_FDT_EDK2;
    return f;
}

bool cli_write_dtb_file(const cli_opts_t *opts) {
    aerovm_fdt_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.ram_base = opts->base;
    cfg.ram_size = opts->ram_size;
    cfg.bootargs = opts->bootargs;
    cfg.virtio_blk_count = opts->virtio_blk_count >= 0 ? opts->virtio_blk_count : opts->drive_count;
    cfg.flags = cli_effective_fdt_flags(opts);
    cfg.num_harts = opts->num_harts;
    if (opts->fb_enabled) {
        cfg.framebuffer_base = opts->fb_base;
        cfg.framebuffer_width = (uint32_t)opts->fb_width;
        cfg.framebuffer_height = (uint32_t)opts->fb_height;
    }
    size_t len = 0U;
    uint8_t *blob = NULL;
    if (opts->arch != AEROVM_ARCH_RISCV64 || opts->has_dtb_board || opts->machine_name != NULL || opts->cpu_profile != NULL ||
        opts->dma_enabled || opts->vfs_count > 0 || opts->p9_count > 0 ||
        opts->aux_mem_count > 0 || aerovm_plugin_count() > 0U) {
        aerovm_machine_t *tm = aerovm_create_arch(opts->arch, opts->base, 4ULL * 1024ULL * 1024ULL, opts->num_harts);
        aerovm_soc_dma_t *tdma = NULL;
        if (tm != NULL) {
            const aerovm_board_desc_t *bd = NULL;
            if (opts->has_dtb_board) {
                if (!aerovm_machine_apply_dtb_topology(tm, &opts->dtb_board, opts->cpu_profile)) {
                    fprintf(stderr, "aerovm: invalid --board-dtb/--cpu configuration for --dtb\n");
                    aerovm_destroy(tm);
                    return false;
                }
            } else {
                bd = aerovm_board_find(opts->machine_name ? opts->machine_name : "virt");
                if (bd == NULL || !aerovm_board_apply_machine(bd, tm, opts->cpu_profile)) {
                    fprintf(stderr, "aerovm: invalid --machine/--cpu configuration for --dtb\n");
                    aerovm_destroy(tm);
                    return false;
                }
            }
            (void)aerovm_notify_machine_init(tm, NULL);
            if (opts->has_dtb_board) {
                (void)aerovm_machine_apply_dtb_devices(tm, NULL, opts->board_dtb_blob, opts->board_dtb_len, NULL);
            } else if (bd != NULL) {
                (void)aerovm_board_apply_devices(bd, tm, NULL);
            }
            for (int i = 0; i < opts->aux_mem_count; ++i) {
                if (!aerovm_machine_add_memory_region(tm, opts->aux_mem_base[i], opts->aux_mem_size[i],
                                                       opts->aux_mem_ro[i], opts->aux_mem_ro[i] ? "rom" : "sram")) {
                    fprintf(stderr, "aerovm: invalid auxiliary memory region for --dtb\n");
                    aerovm_destroy(tm);
                    return false;
                }
            }
            aerovm_virtio_fs_t *tvfs[CLI_MAX_FS_SHARES] = {0};
            aerovm_virtio_9p_t *tp9[CLI_MAX_FS_SHARES] = {0};
            if (opts->dma_enabled) {
                tdma = aerovm_soc_dma_create(tm, NULL, AEROVM_SOC_DMA_DEFAULT_IRQ, AEROVM_SOC_DMA_BASE_ADDR);
                if (tdma != NULL) aerovm_machine_add_device(tm, aerovm_soc_dma_device(tdma));
            }
            for (int i = 0; i < opts->vfs_count; ++i) {
                tvfs[i] = aerovm_virtio_fs_create(tm, NULL, AEROVM_VIRTIO_FS_BASE_IRQ + i,
                    AEROVM_VIRTIO_FS_BASE_ADDR + (uint64_t)i * AEROVM_VIRTIO_FS_STRIDE,
                    opts->vfs_dirs[i], opts->vfs_tags[i], opts->vfs_ro[i]);
                if (tvfs[i] != NULL) aerovm_machine_add_device(tm, aerovm_virtio_fs_device(tvfs[i]));
            }
            for (int i = 0; i < opts->p9_count; ++i) {
                tp9[i] = aerovm_virtio_9p_create(tm, NULL, AEROVM_VIRTIO_9P_BASE_IRQ + i,
                    AEROVM_VIRTIO_9P_BASE_ADDR + (uint64_t)i * AEROVM_VIRTIO_9P_STRIDE,
                    opts->p9_dirs[i], opts->p9_tags[i], opts->p9_ro[i]);
                if (tp9[i] != NULL) aerovm_machine_add_device(tm, aerovm_virtio_9p_device(tp9[i]));
            }
            blob = aerovm_fdt_build_for_machine(tm, &cfg, &len);
            for (int i = 0; i < opts->p9_count; ++i) if (tp9[i]) aerovm_virtio_9p_destroy(tp9[i]);
            for (int i = 0; i < opts->vfs_count; ++i) if (tvfs[i]) aerovm_virtio_fs_destroy(tvfs[i]);
            if (tdma != NULL) aerovm_soc_dma_destroy(tdma);
            aerovm_destroy(tm);
        }
    } else {
        blob = aerovm_fdt_build(&cfg, &len);
    }
    if (blob == NULL) { fprintf(stderr, "aerovm: failed to build FDT\n"); return false; }
    FILE *f = fopen(opts->dtb_path, "wb");
    if (f == NULL) {
        fprintf(stderr, "aerovm: cannot write %s: %s\n", opts->dtb_path, strerror(errno));
        free(blob); return false;
    }
    bool ok = (len == 0U || fwrite(blob, 1U, len, f) == len);
    if (fclose(f) != 0) ok = false;
    free(blob);
    if (!ok) { fprintf(stderr, "aerovm: failed writing FDT to %s\n", opts->dtb_path); return false; }
    return true;
}

#if !defined(AEROVM_MINIMAL)
bool cli_write_fb_ppm(const char *path, aerovm_framebuffer_t *fb) {
    if (path == NULL || fb == NULL) return true;
    int w = aerovm_framebuffer_width(fb);
    int h = aerovm_framebuffer_height(fb);
    const uint32_t *px = aerovm_framebuffer_pixels(fb);
    if (px == NULL || w <= 0 || h <= 0) return false;
    FILE *f = fopen(path, "wb");
    if (f == NULL) { fprintf(stderr, "aerovm: cannot write %s: %s\n", path, strerror(errno)); return false; }
    fprintf(f, "P6\n%d %d\n255\n", w, h);
    for (int i = 0; i < w * h; ++i) {
        uint32_t v = px[i];
        uint8_t rgb[3] = { (uint8_t)((v >> 16) & 0xFFU), (uint8_t)((v >> 8) & 0xFFU), (uint8_t)(v & 0xFFU) };
        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
    return true;
}


#endif
bool cli_path_ends(const char *path, const char *suffix) {
    if (!path || !suffix) return false;
    size_t pl = strlen(path), sl = strlen(suffix);
    return pl >= sl && strcasecmp(path + pl - sl, suffix) == 0;
}

bool cli_read_image_maybe_gzip(const char *path, uint8_t **out_data, size_t *out_len, bool *out_was_gz) {
    if (out_data != NULL) *out_data = NULL;
    if (out_len != NULL) *out_len = 0U;
    if (out_was_gz != NULL) *out_was_gz = false;
    if (path == NULL) return false;
    size_t raw_len = 0U;
    uint8_t *raw = cli_read_file(path, &raw_len);
    if (raw == NULL) return false;
    if (raw_len >= 2U && raw[0] == 0x1FU && raw[1] == 0x8BU) {
        size_t dec_len = 0U;
        uint8_t *dec = aerovm_gzip_decompress(raw, raw_len, &dec_len);
        free(raw);
        if (dec == NULL) {
            fprintf(stderr, "aerovm: failed to decompress gzip image %s\n", path);
            return false;
        }
        if (out_was_gz != NULL) *out_was_gz = true;
        if (out_data != NULL) *out_data = dec; else free(dec);
        if (out_len != NULL) *out_len = dec_len;
        return true;
    }
    if (out_data != NULL) *out_data = raw; else free(raw);
    if (out_len != NULL) *out_len = raw_len;
    return true;
}

/* Install a sparse 32 MiB PFlash image.  Stripped firmware assets are padded with 0xFF up to
 * ff_region_end and 0x00 for the rest of the flash, matching the bundled TianoCore layout. */
static bool cli_pflash_install_sparse(aerovm_pflash_t *pf, const uint8_t *data, size_t len,
                                      uint32_t ff_region_end) {
    if (pf == NULL || data == NULL) return false;
    uint32_t flash_size = aerovm_pflash_size(pf);
    if (flash_size == 0U || (flash_size % AEROVM_PFLASH_PAGE_SIZE) != 0U || len > flash_size) return false;
    uint32_t page_count = flash_size / AEROVM_PFLASH_PAGE_SIZE;
    uint32_t ff_pages = ff_region_end / AEROVM_PFLASH_PAGE_SIZE;
    if (ff_pages > page_count) ff_pages = page_count;
    const uint8_t **pages = (const uint8_t **)calloc(page_count, sizeof(*pages));
    uint8_t *fills = (uint8_t *)malloc(page_count);
    if (pages == NULL || fills == NULL) { free(pages); free(fills); return false; }
    for (uint32_t p = 0U; p < page_count; ++p) fills[p] = (p < ff_pages) ? 0xFFU : 0x00U;
    uint32_t full_pages = (uint32_t)(len / AEROVM_PFLASH_PAGE_SIZE);
    uint32_t rem = (uint32_t)(len % AEROVM_PFLASH_PAGE_SIZE);
    if (full_pages > page_count) full_pages = page_count;
    for (uint32_t p = 0U; p < full_pages; ++p) pages[p] = data + (size_t)p * AEROVM_PFLASH_PAGE_SIZE;
    uint8_t *tail = NULL;
    if (rem > 0U && full_pages < page_count) {
        tail = (uint8_t *)malloc(AEROVM_PFLASH_PAGE_SIZE);
        if (tail == NULL) { free(pages); free(fills); return false; }
        memset(tail, 0xFF, AEROVM_PFLASH_PAGE_SIZE);
        memcpy(tail, data + (size_t)full_pages * AEROVM_PFLASH_PAGE_SIZE, rem);
        pages[full_pages] = tail;
    }
    bool ok = aerovm_pflash_import_sparse(pf, page_count, pages, fills, true, true);
    free(tail);
    free(pages);
    free(fills);
    return ok;
}

bool cli_pflash_load_file(aerovm_pflash_t *pf, const char *path, uint32_t ff_region_end) {
    bool was_gz = false;
    size_t len = 0U;
    uint8_t *data = NULL;
    if (!cli_read_image_maybe_gzip(path, &data, &len, &was_gz)) return false;
    (void)was_gz;
    bool ok = cli_pflash_install_sparse(pf, data, len, ff_region_end);
    free(data);
    if (!ok) fprintf(stderr, "aerovm: failed to load PFlash image %s\n", path);
    return ok;
}

bool cli_pflash_save_file(const aerovm_pflash_t *pf, const char *path) {
    if (pf == NULL || path == NULL) return false;
    uint32_t sz = aerovm_pflash_size(pf);
    uint8_t *buf = (uint8_t *)malloc(sz ? sz : 1U);
    if (buf == NULL) return false;
    if (!aerovm_pflash_read_raw(pf, 0ULL, buf, sz)) { free(buf); return false; }
    FILE *f = fopen(path, "wb");
    if (f == NULL) { free(buf); return false; }
    bool ok = (sz == 0U || fwrite(buf, 1U, sz, f) == sz);
    if (fclose(f) != 0) ok = false;
    free(buf);
    return ok;
}

uint32_t cli_edk2_fdt_flags(const cli_opts_t *o) {
    uint32_t f = o->fdt_flags | AEROVM_FDT_EDK2;
    if (o->pci_enabled) f |= AEROVM_FDT_PCI_ECAM;
    if (o->virtio_net) f |= AEROVM_FDT_VIRTIO_NET;
    if (o->virtio_console) f |= AEROVM_FDT_VIRTIO_CONSOLE;
    if (o->virtio_gpu) f |= AEROVM_FDT_VIRTIO_GPU;
    if (o->virtio_input) f |= AEROVM_FDT_VIRTIO_INPUT;
    if (o->virtio_sound) f |= AEROVM_FDT_VIRTIO_SOUND;
    if (o->virtio_scsi || o->scsi_count > 0) f |= AEROVM_FDT_VIRTIO_SCSI;
    if (o->virtio_ipc) f |= AEROVM_FDT_IPC_BRIDGE;
    if (o->virtio_gfx) f |= AEROVM_FDT_GFX_ACCEL;
    if (o->sb16) f |= AEROVM_FDT_ISA_SB16;
    return f;
}


bool cli_apply_extra_loads(aerovm_machine_t *m, const cli_opts_t *opts) {
    if (m == NULL || opts == NULL) return false;
    for (int i = 0; i < opts->extra_load_count; ++i) {
        const char *spec = opts->extra_load_specs[i];
        if (spec == NULL || *spec == '\0') return false;
        const char *at = strrchr(spec, '@');
        bool has_addr = false;
        uint64_t load_addr = 0ULL;
        char path_buf[512];
        const char *fpath = spec;
        if (at != NULL && at != spec) {
            errno = 0;
            char *end = NULL;
            unsigned long long av = strtoull(at + 1, &end, 0);
            if (errno == 0 && end != (at + 1) && *end == '\0') {
                size_t plen = (size_t)(at - spec);
                if (plen >= sizeof(path_buf)) return false;
                memcpy(path_buf, spec, plen);
                path_buf[plen] = '\0';
                fpath = path_buf;
                load_addr = (uint64_t)av;
                has_addr = true;
            }
        }
        uint8_t *data = NULL;
        size_t len = 0U;
        if (!cli_read_image_maybe_gzip(fpath, &data, &len, NULL) || data == NULL) {
            return false;
        }
        if (has_addr) {
            if (len > 0U && !aerovm_ram_write(m, load_addr, data, len) &&
                !aerovm_debug_mem_write(m, 0U, load_addr, data, len)) {
                fprintf(stderr, "aerovm: --load %s failed to write %zu bytes at 0x%" PRIx64 "\n",
                        fpath, len, load_addr);
                free(data);
                return false;
            }
        } else {
            cli_elf_seg_t segs[CLI_MAX_ELF_PHDRS];
            uint32_t sc = 0U;
            uint64_t e = 0ULL, lo = 0ULL, hi = 0ULL;
            if (!cli_parse_elf64(data, len, &e, segs, &sc, &lo, &hi, NULL)) {
                fprintf(stderr, "aerovm: --load '%s' without @ADDR requires an ELF64 file\n", fpath);
                free(data);
                return false;
            }
            for (uint32_t s = 0U; s < sc; ++s) {
                uint64_t dst = segs[s].paddr != 0ULL ? segs[s].paddr : segs[s].vaddr;
                if (segs[s].filesz > 0ULL &&
                    !aerovm_ram_write(m, dst, data + segs[s].offset, (size_t)segs[s].filesz)) {
                    fprintf(stderr, "aerovm: --load ELF segment %u out of RAM bounds\n", s);
                    free(data);
                    return false;
                }
                if (segs[s].memsz > segs[s].filesz &&
                    !aerovm_ram_zero(m, dst + segs[s].filesz, (size_t)(segs[s].memsz - segs[s].filesz))) {
                    free(data);
                    return false;
                }
            }
        }
        free(data);
    }
    return true;
}

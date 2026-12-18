/* Pure-C Linux kernel/initrd/FDT boot loader and ISO9660 file helper. */
#include "ocriscv_platform_internal.h"

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define PAGE_SIZE 4096ULL
static uint64_t align_up(uint64_t v, uint64_t a) { return (v + a - 1ULL) & ~(a - 1ULL); }
static uint64_t align_down(uint64_t v, uint64_t a) { return v & ~(a - 1ULL); }

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64(const uint8_t *p) { return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32); }

bool ocriscv_boot_linux_image(ocriscv_machine_t *machine, uint32_t hart,
                              const ocriscv_linux_boot_config_t *cfg,
                              ocriscv_linux_boot_result_t *out) {
    if (out) memset(out, 0, sizeof(*out));
    if (machine == NULL || cfg == NULL || cfg->kernel == NULL || cfg->kernel_len == 0) return false;
    uint64_t ram_base = ocriscv_ram_base(machine);
    uint64_t ram_size = ocriscv_ram_size(machine);
    uint64_t ram_end = ram_base + ram_size;
    if (ram_size == 0) return false;
    if (cfg->clear_ram) ocriscv_ram_clear(machine);
    const uint8_t *kernel = (const uint8_t *)cfg->kernel;
    uint64_t entry_pc = 0, kernel_end = 0;
    bool is_elf = (cfg->kernel_len >= 64 &&
                   kernel[0] == 0x7f && kernel[1] == 'E' && kernel[2] == 'L' && kernel[3] == 'F');
    if (is_elf) {
        if (kernel[4] != 2 || kernel[5] != 1 || rd16(kernel + 18) != 243U) return false;
        uint64_t e_entry = rd64(kernel + 24);
        uint64_t phoff = rd64(kernel + 32);
        uint16_t phentsize = rd16(kernel + 54);
        uint16_t phnum = rd16(kernel + 56);
        if (phentsize < 56 || phnum == 0) return false;
        entry_pc = e_entry;
        kernel_end = ram_base;
        bool loaded_any = false;
        for (uint16_t i = 0; i < phnum; ++i) {
            uint64_t pos = phoff + (uint64_t)i * phentsize;
            if (pos > cfg->kernel_len || cfg->kernel_len - pos < 56) return false;
            const uint8_t *ph = kernel + pos;
            if (rd32(ph) != 1) continue; /* PT_LOAD */
            uint64_t off = rd64(ph + 8);
            uint64_t vaddr = rd64(ph + 16);
            uint64_t paddr = rd64(ph + 24);
            uint64_t filesz = rd64(ph + 32);
            uint64_t memsz = rd64(ph + 40);
            if (memsz < filesz || off > cfg->kernel_len || filesz > cfg->kernel_len - off) return false;
            uint64_t target = paddr != 0 ? paddr : vaddr;
            if (target < ram_base || target > ram_end || memsz > ram_end - target) return false;
            if (filesz > 0 && !ocriscv_ram_write(machine, target, kernel + off, (size_t)filesz)) return false;
            if (memsz > filesz && !ocriscv_ram_zero(machine, target + filesz, (size_t)(memsz - filesz))) return false;
            if (target + memsz > kernel_end) kernel_end = target + memsz;
            if (paddr != 0 && e_entry >= vaddr && memsz > 0 && e_entry - vaddr < memsz) {
                entry_pc = paddr + (e_entry - vaddr);
            }
            loaded_any = true;
        }
        if (!loaded_any) return false;
        if (entry_pc < ram_base || entry_pc >= ram_end) {
            uint64_t masked = ram_base + (e_entry & 0x3FFFFFFFULL);
            entry_pc = (masked >= ram_base && masked < ram_end) ? masked : e_entry;
        }
    } else {
        bool magic1 = cfg->kernel_len >= 64 &&
            memcmp(kernel + 0x30, "RISCV\0\0\0", 8) == 0;
        bool magic2 = cfg->kernel_len >= 0x3C &&
            memcmp(kernel + 0x38, "RSC\x05", 4) == 0;
        if (!magic1 && !magic2) return false;
        uint64_t text_offset = rd64(kernel + 0x08);
        if (text_offset == 0) text_offset = 0x200000ULL;
        if (text_offset >= ram_size) return false;
        uint64_t image_size = rd64(kernel + 0x10);
        uint64_t footprint = image_size > cfg->kernel_len ? image_size : cfg->kernel_len;
        uint64_t load_addr = ram_base + text_offset;
        if (footprint > ram_end - load_addr) return false;
        if (!ocriscv_ram_write(machine, load_addr, kernel, (size_t)cfg->kernel_len)) return false;
        if (footprint > cfg->kernel_len &&
            !ocriscv_ram_zero(machine, load_addr + cfg->kernel_len, (size_t)(footprint - cfg->kernel_len))) return false;
        entry_pc = load_addr;
        kernel_end = load_addr + footprint;
    }
    uint32_t num_harts = cfg->num_harts ? cfg->num_harts : ocriscv_num_harts(machine);
    if (num_harts < 1) num_harts = 1;
    if (num_harts > 8) num_harts = 8;
    bool has_initrd = (cfg->initrd != NULL && cfg->initrd_len > 0);
    ocriscv_fdt_config_t fdt;
    memset(&fdt, 0, sizeof(fdt));
    fdt.ram_base = ram_base;
    fdt.ram_size = ram_size;
    fdt.initrd_start = has_initrd ? ram_base : 0ULL;
    fdt.initrd_end = has_initrd ? ram_base + 1ULL : 0ULL;
    fdt.bootargs = cfg->bootargs;
    fdt.virtio_blk_count = cfg->virtio_blk_count;
    fdt.flags = cfg->fdt_flags;
    fdt.framebuffer_base = cfg->framebuffer_base;
    fdt.framebuffer_width = cfg->framebuffer_width;
    fdt.framebuffer_height = cfg->framebuffer_height;
    fdt.num_harts = num_harts;
    fdt.rng_seed = cfg->rng_seed;
    size_t probe_len = 0;
    uint8_t *probe = ocriscv_fdt_build_for_machine(machine, &fdt, &probe_len);
    if (probe == NULL) return false;
    uint64_t dtb_reserve = align_up(probe_len, PAGE_SIZE);
    uint64_t dtb_addr = align_down(ram_end - dtb_reserve, PAGE_SIZE);
    free(probe);
    uint64_t initrd_start = 0, initrd_end = 0;
    if (has_initrd) {
        uint64_t len = (uint64_t)cfg->initrd_len;
        if (len > dtb_addr - ram_base) return false;
        initrd_start = align_down(dtb_addr - len, PAGE_SIZE);
        initrd_end = initrd_start + len;
        if (initrd_start < kernel_end) return false;
        fdt.initrd_start = initrd_start;
        fdt.initrd_end = initrd_end;
    } else if (dtb_addr < kernel_end) return false;
    size_t dtb_len = 0;
    uint8_t *dtb = ocriscv_fdt_build_for_machine(machine, &fdt, &dtb_len);
    if (dtb == NULL) return false;
    if ((uint64_t)dtb_len > ram_end - dtb_addr) { free(dtb); return false; }
    if (has_initrd && !ocriscv_ram_write(machine, initrd_start, cfg->initrd, cfg->initrd_len)) { free(dtb); return false; }
    if (!ocriscv_ram_write(machine, dtb_addr, dtb, dtb_len)) { free(dtb); return false; }
    free(dtb);
    ocriscv_boot_supervisor(machine, hart, entry_pc, dtb_addr);
    if (out) {
        out->entry_pc = entry_pc;
        out->dtb_addr = dtb_addr;
        out->initrd_start = initrd_start;
        out->initrd_end = initrd_end;
        out->kernel_end = kernel_end;
    }
    return true;
}

/* Minimal ISO9660 file reader (used by the standalone client to locate /boot/Image). */
typedef struct iso_ctx {
    FILE *f;
    uint64_t size;
} iso_ctx_t;

static bool iso_read_at(iso_ctx_t *c, uint64_t off, void *buf, size_t len) {
    if (c == NULL || off > c->size || (uint64_t)len > c->size - off) return false;
    if (fseek(c->f, (long)off, SEEK_SET) != 0) return false;
    return fread(buf, 1, len, c->f) == len;
}
static bool iso_name_eq(const uint8_t *name, uint8_t nlen, const char *target) {
    char tmp[128];
    size_t len = nlen;
    if (len >= sizeof(tmp)) return false;
    for (size_t i = 0; i < len; ++i) tmp[i] = (char)name[i];
    tmp[len] = '\0';
    char *semi = strchr(tmp, ';');
    if (semi) *semi = '\0';
    /* strip trailing dot/space */
    while (len > 0 && (tmp[len - 1] == '.' || tmp[len - 1] == ' ')) tmp[--len] = '\0';
    return strcasecmp(tmp, target) == 0;
}
static bool iso_read_dir_records(iso_ctx_t *c, uint32_t dir_lba, uint32_t dir_size,
                                 const char *want, uint32_t *out_lba, uint32_t *out_size, bool *is_dir) {
    uint8_t *buf = (uint8_t *)malloc(dir_size ? dir_size : 2048U);
    if (buf == NULL) return false;
    if (!iso_read_at(c, (uint64_t)dir_lba * 2048ULL, buf, dir_size)) { free(buf); return false; }
    size_t pos = 0;
    bool found = false;
    while (pos < dir_size) {
        uint8_t rl = buf[pos];
        if (rl == 0U) {
            pos = ((pos / 2048U) + 1U) * 2048U;
            continue;
        }
        if (pos + rl > dir_size) break;
        const uint8_t *rec = buf + pos;
        uint32_t lba = rd32(rec + 2);
        uint32_t size = rd32(rec + 10);
        uint8_t flags = rec[25];
        uint8_t nlen = rec[32];
        if (pos + 33U + nlen <= dir_size && nlen > 0) {
            const uint8_t *name = rec + 33;
            if (!(nlen == 1 && (name[0] == 0 || name[0] == 1))) {
                if (iso_name_eq(name, nlen, want)) {
                    *out_lba = lba;
                    *out_size = size;
                    *is_dir = (flags & 2U) != 0U;
                    found = true;
                    break;
                }
            }
        }
        pos += rl;
    }
    free(buf);
    return found;
}

uint8_t *ocriscv_iso9660_read_file(const char *iso_path, const char *iso_file, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (iso_path == NULL || iso_file == NULL) return NULL;
    iso_ctx_t c;
    memset(&c, 0, sizeof(c));
    c.f = fopen(iso_path, "rb");
    if (c.f == NULL) return NULL;
    fseek(c.f, 0, SEEK_END);
    long end = ftell(c.f);
    c.size = end > 0 ? (uint64_t)end : 0ULL;
    uint8_t pvd[2048];
    if (!iso_read_at(&c, 16ULL * 2048ULL, pvd, sizeof(pvd)) || memcmp(pvd + 1, "CD001", 5) != 0) {
        fclose(c.f);
        return NULL;
    }
    const uint8_t *root = pvd + 156;
    uint32_t dir_lba = rd32(root + 2);
    uint32_t dir_size = rd32(root + 10);
    /* Walk path components. */
    char path[512];
    strncpy(path, iso_file, sizeof(path) - 1);
    path[sizeof(path) - 1] = '\0';
    char *p = path;
    while (*p == '/') p++;
    uint32_t file_lba = 0, file_size = 0;
    bool found_dir = false;
    while (p != NULL && *p != '\0') {
        char *slash = strchr(p, '/');
        if (slash) *slash = '\0';
        uint32_t nl = 0, ns = 0;
        bool ndir = false;
        if (!iso_read_dir_records(&c, dir_lba, dir_size, p, &nl, &ns, &ndir)) {
            fclose(c.f);
            return NULL;
        }
        if (slash == NULL) {
            file_lba = nl;
            file_size = ns;
            found_dir = ndir;
            break;
        }
        if (!ndir) { fclose(c.f); return NULL; }
        dir_lba = nl;
        dir_size = ns;
        p = slash + 1;
    }
    if (file_lba == 0 || found_dir) { fclose(c.f); return NULL; }
    uint8_t *out = (uint8_t *)malloc(file_size ? file_size : 1U);
    if (out == NULL) { fclose(c.f); return NULL; }
    if (file_size > 0 && !iso_read_at(&c, (uint64_t)file_lba * 2048ULL, out, file_size)) {
        free(out);
        fclose(c.f);
        return NULL;
    }
    fclose(c.f);
    if (out_len) *out_len = file_size;
    return out;
}

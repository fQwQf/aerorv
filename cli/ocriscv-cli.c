/*
 * Standalone pure-C RV64GCV machine client backed by libocriscv.
 *
 * Supports flat binaries, ELF64 programs, and direct Linux/A20OS ISO or Image
 * boot with the pure-C platform devices (PLIC, CLINT, UART16550, Syscon,
 * Goldfish RTC, fw_cfg, framebuffer, VirtIO block) and Host SBI. Also emits
 * FDT v17 blobs with --dtb. No JVM or Minecraft dependency.
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "ocriscv.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CLI_DEFAULT_BASE 0x80000000ULL
#define CLI_DEFAULT_RAM  (64ULL * 1024ULL * 1024ULL)
#define CLI_LINUX_RAM    (256ULL * 1024ULL * 1024ULL)
#define CLI_DEFAULT_UART 0x10000000ULL
#define CLI_DEFAULT_PLIC OCRISCV_PLIC_BASE_ADDR
#define CLI_MAX_ELF_PHDRS 256U
#define CLI_MAX_DRIVES 8

typedef struct {
    uint64_t base;
    uint64_t ram_size;
    uint64_t entry;
    uint64_t uart_base;
    int64_t max_steps;
    int64_t clint_ticks;
    bool raw;
    bool jit;
    bool trace;
    bool base_explicit;
    bool ram_explicit;
    bool entry_explicit;
    bool max_steps_explicit;
    bool wfi_wait;
    bool wfi_wait_set;
    const char *path;
    const char *dtb_path;
    const char *bootargs;
    uint32_t num_harts;
    uint32_t fdt_flags;
    int32_t virtio_blk_count;
    const char *iso_path;
    const char *kernel_path;
    const char *initrd_path;
    bool linux_mode;
    const char *drive_paths[CLI_MAX_DRIVES];
    bool drive_ro[CLI_MAX_DRIVES];
    int drive_count;
    bool fb_enabled;
    int fb_width;
    int fb_height;
    uint64_t fb_base;
    const char *fb_out;
    bool with_rtc;
    bool with_fwcfg;
} cli_opts_t;

static void usage(FILE *out, const char *prog) {
    fprintf(out,
        "Usage: %s [options] <elf-or-bin>\n"
        "       %s --iso A20OS.iso --drive root.img [options]\n"
        "Options:\n"
        "  --raw             load flat binary at --base instead of ELF64\n"
        "  --base ADDR       guest RAM base / raw load address (default 0x80000000)\n"
        "  --entry ADDR      override entry PC (default ELF e_entry or --base)\n"
        "  --ram SIZE        guest sparse RAM size in bytes (default 64 MiB; Linux 256 MiB)\n"
        "  --max-steps N     maximum retired steps (default 100M; Linux 2G)\n"
        "  --uart ADDR       UART16550 base address, 0 to disable (default 0x10000000)\n"
        "  --harts N         hart count 1..8 (default 1)\n"
        "  --no-jit          disable the JIT and use the C interpreter\n"
        "  --trace           print slice/MMIO/trap diagnostics to stderr\n"
        "  --dtb PATH        write a libocriscv-built FDT v17 blob (may run without input)\n"
        "  --bootargs S      bootargs string for --dtb / Linux boot\n"
        "  --virtio-blk N    number of VirtIO block slots (default: drive count)\n"
        "  --fdt-flags HEX   OCRISCV_FDT_* feature bitmask for --dtb\n"
        "Linux boot:\n"
        "  --iso PATH        boot kernel image extracted from ISO9660 (/boot/Image)\n"
        "  --kernel PATH     boot a raw RISC-V Linux Image/vmlinux ELF64\n"
        "  --linux           enable Linux boot mode (auto with --iso/--kernel)\n"
        "  --initrd PATH     optional initrd/initramfs image\n"
        "  --drive PATH      attach a VirtIO block drive; append ',ro' for read-only\n"
        "  --clint-ticks N   CLINT ticks per 256 instructions (default 128 Linux, 256 other)\n"
        "  --wfi-wait        WFI waits/advances for timer/IRQ instead of exiting\n"
        "Devices:\n"
        "  --fb WxH          attach linear framebuffer (0x50000000) and advertise in FDT\n"
        "  --fb-base ADDR    framebuffer physical base (default 0x50000000)\n"
        "  --fb-out PATH     write final framebuffer as binary PPM\n"
        "  --rtc             attach Goldfish RTC at 0x101000\n"
        "  --fwcfg           attach QEMU fw_cfg MMIO at 0x10100000\n",
        prog, prog);
}

static bool parse_u64(const char *s, uint64_t *out) {
    if (s == NULL || *s == '\0') return false;
    errno = 0;
    char *end = NULL;
    unsigned long long v = strtoull(s, &end, 0);
    if (errno != 0 || end == s || *end != '\0') return false;
    *out = (uint64_t)v;
    return true;
}
static bool parse_i64(const char *s, int64_t *out) {
    if (s == NULL || *s == '\0') return false;
    errno = 0;
    char *end = NULL;
    long long v = strtoll(s, &end, 0);
    if (errno != 0 || end == s || *end != '\0' || v < 0) return false;
    *out = (int64_t)v;
    return true;
}
static uint16_t rd16_le(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t rd32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64_le(const uint8_t *p) { return (uint64_t)rd32_le(p) | ((uint64_t)rd32_le(p + 4) << 32); }

static uint8_t *read_file(const char *path, size_t *out_len) {
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        fprintf(stderr, "ocriscv-cli: cannot open %s: %s\n", path, strerror(errno));
        return NULL;
    }
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return NULL; }
    long end = ftell(f);
    if (end < 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return NULL; }
    size_t len = (size_t)end;
    uint8_t *buf = (uint8_t *)malloc(len > 0U ? len : 1U);
    if (buf == NULL) { fclose(f); return NULL; }
    if (len > 0U && fread(buf, 1U, len, f) != len) {
        fprintf(stderr, "ocriscv-cli: short read on %s\n", path);
        free(buf); fclose(f); return NULL;
    }
    fclose(f);
    *out_len = len;
    return buf;
}

typedef struct {
    uint64_t offset, paddr, vaddr, filesz, memsz;
} cli_elf_seg_t;

static bool parse_elf64(const uint8_t *buf, size_t len, uint64_t *entry,
                        cli_elf_seg_t *segs, uint32_t *seg_count,
                        uint64_t *min_addr, uint64_t *max_addr) {
    if (len < 64U || buf[0] != 0x7f || buf[1] != 'E' || buf[2] != 'L' || buf[3] != 'F') {
        fprintf(stderr, "ocriscv-cli: not an ELF file\n");
        return false;
    }
    if (buf[4] != 2U || buf[5] != 1U) {
        fprintf(stderr, "ocriscv-cli: expected ELF64 little-endian\n");
        return false;
    }
    if (rd16_le(buf + 18) != 243U) {
        fprintf(stderr, "ocriscv-cli: expected ELF machine RISC-V (243)\n");
        return false;
    }
    *entry = rd64_le(buf + 24);
    uint64_t phoff = rd64_le(buf + 32);
    uint16_t phentsize = rd16_le(buf + 54);
    uint16_t phnum = rd16_le(buf + 56);
    if (phentsize < 56U || phnum > CLI_MAX_ELF_PHDRS) {
        fprintf(stderr, "ocriscv-cli: unsupported ELF program header table\n");
        return false;
    }
    if (phoff > len || (uint64_t)phnum * (uint64_t)phentsize > len - phoff) {
        fprintf(stderr, "ocriscv-cli: truncated ELF program headers\n");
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
            fprintf(stderr, "ocriscv-cli: invalid ELF PT_LOAD segment %u\n", (unsigned)i);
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
        fprintf(stderr, "ocriscv-cli: ELF has no PT_LOAD segments\n");
        return false;
    }
    *seg_count = n; *min_addr = lo; *max_addr = hi;
    return true;
}

static bool parse_args(int argc, char **argv, cli_opts_t *o) {
    memset(o, 0, sizeof(*o));
    o->base = CLI_DEFAULT_BASE;
    o->ram_size = CLI_DEFAULT_RAM;
    o->uart_base = CLI_DEFAULT_UART;
    o->max_steps = 100000000LL;
    o->jit = true;
    o->num_harts = 1U;
    o->virtio_blk_count = -1;
    o->clint_ticks = 256;
    o->fb_base = OCRISCV_FB_BASE_ADDR;
    for (int i = 1; i < argc; ++i) {
        const char *a = argv[i];
        if (strcmp(a, "--raw") == 0) o->raw = true;
        else if (strcmp(a, "--no-jit") == 0) o->jit = false;
        else if (strcmp(a, "--trace") == 0) o->trace = true;
        else if (strcmp(a, "--linux") == 0) o->linux_mode = true;
        else if (strcmp(a, "--wfi-wait") == 0) { o->wfi_wait = true; o->wfi_wait_set = true; }
        else if (strcmp(a, "--no-wfi-wait") == 0) { o->wfi_wait = false; o->wfi_wait_set = true; }
        else if (strcmp(a, "--rtc") == 0) o->with_rtc = true;
        else if (strcmp(a, "--fwcfg") == 0) o->with_fwcfg = true;
        else if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0) { usage(stdout, argv[0]); exit(0); }
        else if (strcmp(a, "--base") == 0 || strcmp(a, "--entry") == 0 ||
                 strcmp(a, "--ram") == 0 || strcmp(a, "--max-steps") == 0 ||
                 strcmp(a, "--uart") == 0 || strcmp(a, "--dtb") == 0 ||
                 strcmp(a, "--bootargs") == 0 || strcmp(a, "--harts") == 0 ||
                 strcmp(a, "--virtio-blk") == 0 || strcmp(a, "--fdt-flags") == 0 ||
                 strcmp(a, "--iso") == 0 || strcmp(a, "--kernel") == 0 ||
                 strcmp(a, "--initrd") == 0 || strcmp(a, "--drive") == 0 ||
                 strcmp(a, "--clint-ticks") == 0 || strcmp(a, "--fb") == 0 ||
                 strcmp(a, "--fb-base") == 0 || strcmp(a, "--fb-out") == 0) {
            if (i + 1 >= argc) { fprintf(stderr, "ocriscv-cli: missing value for %s\n", a); return false; }
            const char *v = argv[++i];
            if (strcmp(a, "--base") == 0) { if (!parse_u64(v, &o->base)) return false; o->base_explicit = true; }
            else if (strcmp(a, "--entry") == 0) { if (!parse_u64(v, &o->entry)) return false; o->entry_explicit = true; }
            else if (strcmp(a, "--ram") == 0) { if (!parse_u64(v, &o->ram_size)) return false; o->ram_explicit = true; }
            else if (strcmp(a, "--max-steps") == 0) {
                if (!parse_i64(v, &o->max_steps)) return false;
                o->max_steps_explicit = true;
            } else if (strcmp(a, "--uart") == 0) { if (!parse_u64(v, &o->uart_base)) return false; }
            else if (strcmp(a, "--dtb") == 0) o->dtb_path = v;
            else if (strcmp(a, "--bootargs") == 0) o->bootargs = v;
            else if (strcmp(a, "--harts") == 0) {
                uint64_t hv = 0; if (!parse_u64(v, &hv) || hv < 1ULL || hv > 8ULL) return false;
                o->num_harts = (uint32_t)hv;
            } else if (strcmp(a, "--virtio-blk") == 0) {
                uint64_t bv = 0; if (!parse_u64(v, &bv) || bv > 16ULL) return false;
                o->virtio_blk_count = (int32_t)bv;
            } else if (strcmp(a, "--fdt-flags") == 0) {
                uint64_t fv = 0; if (!parse_u64(v, &fv) || fv > 0xFFFFFFFFULL) return false;
                o->fdt_flags = (uint32_t)fv;
            } else if (strcmp(a, "--iso") == 0) { o->iso_path = v; o->linux_mode = true; }
            else if (strcmp(a, "--kernel") == 0) { o->kernel_path = v; o->linux_mode = true; }
            else if (strcmp(a, "--initrd") == 0) o->initrd_path = v;
            else if (strcmp(a, "--clint-ticks") == 0) {
                if (!parse_i64(v, &o->clint_ticks)) return false;
            } else if (strcmp(a, "--drive") == 0) {
                if (o->drive_count >= CLI_MAX_DRIVES) { fprintf(stderr, "ocriscv-cli: too many --drive\n"); return false; }
                char *dup = strdup(v);
                if (dup == NULL) return false;
                bool ro = false;
                size_t dl = strlen(dup);
                if (dl > 3 && strcmp(dup + dl - 3, ",ro") == 0) { dup[dl - 3] = '\0'; ro = true; }
                else if (dl > 3 && strcmp(dup + dl - 3, ":ro") == 0) { dup[dl - 3] = '\0'; ro = true; }
                o->drive_paths[o->drive_count] = dup;
                o->drive_ro[o->drive_count] = ro;
                o->drive_count++;
            } else if (strcmp(a, "--fb") == 0) {
                int w = 0, h = 0;
                if (sscanf(v, "%dx%d", &w, &h) != 2 && sscanf(v, "%d*%d", &w, &h) != 2) {
                    fprintf(stderr, "ocriscv-cli: --fb expects WxH\n");
                    return false;
                }
                o->fb_enabled = true; o->fb_width = w; o->fb_height = h;
            } else if (strcmp(a, "--fb-base") == 0) {
                if (!parse_u64(v, &o->fb_base)) return false;
            } else if (strcmp(a, "--fb-out") == 0) o->fb_out = v;
        } else if (a[0] == '-' && a[1] != '\0') {
            fprintf(stderr, "ocriscv-cli: unknown option %s\n", a);
            return false;
        } else if (o->path == NULL) {
            o->path = a;
        } else {
            fprintf(stderr, "ocriscv-cli: unexpected argument %s\n", a);
            return false;
        }
    }
    if (o->linux_mode) {
        if (!o->ram_explicit) o->ram_size = CLI_LINUX_RAM;
        if (!o->max_steps_explicit) o->max_steps = 2000000000LL;
        if (!o->wfi_wait_set) o->wfi_wait = true;
        if (o->clint_ticks == 256) o->clint_ticks = 128;
    } else if (!o->wfi_wait_set) {
        o->wfi_wait = false;
    }
    if (o->path == NULL && o->dtb_path == NULL && !o->linux_mode) {
        fprintf(stderr, "ocriscv-cli: missing input file\n");
        return false;
    }
    if (o->linux_mode && o->iso_path == NULL && o->kernel_path == NULL) {
        fprintf(stderr, "ocriscv-cli: Linux boot requires --iso or --kernel\n");
        return false;
    }
    return true;
}

static void print_regs(const ocriscv_machine_t *m) {
    for (unsigned i = 0; i < 32U; ++i) {
        fprintf(stderr, "x%-2u=%016" PRIx64 "%c", i, ocriscv_get_reg(m, 0, i),
                (i % 4U == 3U || i == 31U) ? '\n' : ' ');
    }
    fprintf(stderr, "pc =%016" PRIx64 "\n", ocriscv_get_pc(m, 0));
}

static bool write_dtb_file(const cli_opts_t *opts) {
    ocriscv_fdt_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.ram_base = opts->base;
    cfg.ram_size = opts->ram_size;
    cfg.bootargs = opts->bootargs;
    cfg.virtio_blk_count = opts->virtio_blk_count >= 0 ? opts->virtio_blk_count : opts->drive_count;
    cfg.flags = opts->fdt_flags;
    cfg.num_harts = opts->num_harts;
    if (opts->fb_enabled) {
        cfg.framebuffer_base = opts->fb_base;
        cfg.framebuffer_width = (uint32_t)opts->fb_width;
        cfg.framebuffer_height = (uint32_t)opts->fb_height;
    }
    size_t len = 0U;
    uint8_t *blob = ocriscv_fdt_build(&cfg, &len);
    if (blob == NULL) { fprintf(stderr, "ocriscv-cli: failed to build FDT\n"); return false; }
    FILE *f = fopen(opts->dtb_path, "wb");
    if (f == NULL) {
        fprintf(stderr, "ocriscv-cli: cannot write %s: %s\n", opts->dtb_path, strerror(errno));
        free(blob); return false;
    }
    bool ok = (len == 0U || fwrite(blob, 1U, len, f) == len);
    if (fclose(f) != 0) ok = false;
    free(blob);
    if (!ok) { fprintf(stderr, "ocriscv-cli: failed writing FDT to %s\n", opts->dtb_path); return false; }
    return true;
}

static void cli_uart_tx(void *user, uint8_t ch) {
    (void)user;
    fputc((int)ch, stdout);
    if (ch == '\n' || ch == '\r') fflush(stdout);
}

static bool write_fb_ppm(const char *path, ocriscv_framebuffer_t *fb) {
    if (path == NULL || fb == NULL) return true;
    int w = ocriscv_framebuffer_width(fb);
    int h = ocriscv_framebuffer_height(fb);
    const uint32_t *px = ocriscv_framebuffer_pixels(fb);
    if (px == NULL || w <= 0 || h <= 0) return false;
    FILE *f = fopen(path, "wb");
    if (f == NULL) { fprintf(stderr, "ocriscv-cli: cannot write %s: %s\n", path, strerror(errno)); return false; }
    fprintf(f, "P6\n%d %d\n255\n", w, h);
    for (int i = 0; i < w * h; ++i) {
        uint32_t v = px[i];
        uint8_t rgb[3] = { (uint8_t)((v >> 16) & 0xFFU), (uint8_t)((v >> 8) & 0xFFU), (uint8_t)(v & 0xFFU) };
        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
    return true;
}

int main(int argc, char **argv) {
    cli_opts_t opts;
    if (!parse_args(argc, argv, &opts)) { usage(stderr, argv[0]); return 2; }
    if (opts.dtb_path != NULL && !write_dtb_file(&opts)) return 2;
    if (opts.path == NULL && !opts.linux_mode) return 0;

    uint8_t *kernel = NULL, *initrd = NULL;
    size_t kernel_len = 0, initrd_len = 0;
    uint8_t *file = NULL;
    size_t file_len = 0;
    cli_elf_seg_t segs[CLI_MAX_ELF_PHDRS];
    uint32_t seg_count = 0;
    uint64_t elf_entry = 0, min_addr = 0, max_addr = 0;
    bool use_elf = false;

    if (opts.linux_mode) {
        if (opts.kernel_path != NULL) {
            kernel = read_file(opts.kernel_path, &kernel_len);
        } else {
            kernel = ocriscv_iso9660_read_file(opts.iso_path, "/boot/Image", &kernel_len);
            if (kernel == NULL) {
                kernel = ocriscv_iso9660_read_file(opts.iso_path, "/boot/Image.gz", &kernel_len);
            }
            if (kernel == NULL) {
                fprintf(stderr, "ocriscv-cli: could not extract /boot/Image from %s\n", opts.iso_path);
            }
        }
        if (kernel == NULL) return 2;
        if (opts.initrd_path != NULL) {
            initrd = read_file(opts.initrd_path, &initrd_len);
            if (initrd == NULL) { free(kernel); return 2; }
        }
    } else {
        file = read_file(opts.path, &file_len);
        if (file == NULL) return 2;
        bool is_elf = file_len >= 4U && file[0] == 0x7f && file[1] == 'E' &&
                      file[2] == 'L' && file[3] == 'F';
        use_elf = !opts.raw && is_elf;
        if (use_elf) {
            if (!parse_elf64(file, file_len, &elf_entry, segs, &seg_count, &min_addr, &max_addr)) {
                free(file); return 2;
            }
            if (!opts.base_explicit) {
                uint64_t aligned = (min_addr == 0ULL) ? CLI_DEFAULT_BASE : (min_addr & ~0xFFFULL);
                opts.base = aligned;
            }
            if (!opts.entry_explicit) opts.entry = elf_entry;
            if (!opts.ram_explicit) {
                uint64_t needed = (max_addr > opts.base) ? (max_addr - opts.base) : 0ULL;
                needed = (needed + 0xFFFULL) & ~0xFFFULL;
                if (needed < CLI_DEFAULT_RAM) needed = CLI_DEFAULT_RAM;
                opts.ram_size = needed;
            }
        } else {
            if (!opts.entry_explicit) opts.entry = opts.base;
            if (opts.ram_size < file_len) {
                uint64_t needed = ((uint64_t)file_len + 0xFFFULL) & ~0xFFFULL;
                opts.ram_size = needed;
            }
        }
    }

    ocriscv_machine_t *m = ocriscv_create(opts.base, opts.ram_size, opts.num_harts);
    if (m == NULL) {
        fprintf(stderr, "ocriscv-cli: failed to allocate guest RAM (base=%016" PRIx64 " size=%" PRIu64 ")\n",
                opts.base, opts.ram_size);
        free(file); free(kernel); free(initrd);
        return 2;
    }
    ocriscv_set_jit_enabled(m, opts.jit);

    if (!opts.linux_mode) {
        bool load_ok = true;
        if (use_elf) {
            for (uint32_t i = 0U; i < seg_count && load_ok; ++i) {
                uint64_t target = segs[i].paddr != 0ULL ? segs[i].paddr : segs[i].vaddr;
                if (segs[i].filesz > 0U &&
                    !ocriscv_ram_write(m, target, file + segs[i].offset, (size_t)segs[i].filesz)) {
                    fprintf(stderr, "ocriscv-cli: PT_LOAD segment %u lies outside guest RAM\n", i);
                    load_ok = false; break;
                }
                if (segs[i].memsz > segs[i].filesz) {
                    uint64_t bss_addr = target + segs[i].filesz;
                    uint64_t bss_len = segs[i].memsz - segs[i].filesz;
                    if (bss_len > SIZE_MAX || !ocriscv_ram_zero(m, bss_addr, (size_t)bss_len)) {
                        fprintf(stderr, "ocriscv-cli: BSS for segment %u lies outside guest RAM\n", i);
                        load_ok = false; break;
                    }
                }
            }
        } else if (file_len > 0U && !ocriscv_ram_write(m, opts.base, file, file_len)) {
            fprintf(stderr, "ocriscv-cli: binary does not fit in guest RAM\n");
            load_ok = false;
        }
        free(file);
        if (!load_ok) { ocriscv_destroy(m); return 2; }
    }

    /* Build pure-C platform devices. */
    ocriscv_plic_t *plic = ocriscv_plic_create((int)opts.num_harts);
    ocriscv_uart_t *uart = ocriscv_uart_create(plic, OCRISCV_UART_IRQ, opts.uart_base);
    ocriscv_clint_dev_t *clint = ocriscv_clint_dev_create(opts.num_harts);
    ocriscv_syscon_t *syscon = ocriscv_syscon_create();
    ocriscv_rtc_t *rtc = NULL;
    ocriscv_fwcfg_t *fwcfg = NULL;
    ocriscv_framebuffer_t *fb = NULL;
    ocriscv_virtio_block_t *blocks[CLI_MAX_DRIVES];
    ocriscv_block_backend_t *backends[CLI_MAX_DRIVES];
    memset(blocks, 0, sizeof(blocks));
    memset(backends, 0, sizeof(backends));
    if (plic == NULL || uart == NULL || clint == NULL || syscon == NULL) {
        fprintf(stderr, "ocriscv-cli: failed to create platform devices\n");
        return 2;
    }
    ocriscv_uart_set_tx_callback(uart, cli_uart_tx, NULL);
    ocriscv_machine_add_device(m, ocriscv_uart_device(uart));
    ocriscv_machine_add_device(m, ocriscv_clint_dev_device(clint));
    ocriscv_machine_add_device(m, ocriscv_syscon_device(syscon));
    if (opts.fb_enabled) {
        fb = ocriscv_framebuffer_create(m, opts.fb_base, opts.fb_width, opts.fb_height, 0);
        if (fb == NULL) {
            fprintf(stderr, "ocriscv-cli: failed to create framebuffer\n");
            return 2;
        }
        ocriscv_machine_add_device(m, ocriscv_framebuffer_device(fb));
    }
    if (opts.with_rtc) {
        rtc = ocriscv_rtc_create(plic, OCRISCV_RTC_IRQ, NULL, NULL);
        if (rtc != NULL) ocriscv_machine_add_device(m, ocriscv_rtc_device(rtc));
    }
    if (opts.with_fwcfg) {
        fwcfg = ocriscv_fwcfg_create(m, 3000, !opts.fb_enabled, opts.num_harts);
        if (fwcfg != NULL) ocriscv_machine_add_device(m, ocriscv_fwcfg_device(fwcfg));
    }
    for (int i = 0; i < opts.drive_count; ++i) {
        backends[i] = ocriscv_block_backend_file_create(opts.drive_paths[i], opts.drive_ro[i], -1);
        if (backends[i] == NULL) {
            fprintf(stderr, "ocriscv-cli: cannot open block backend %s\n", opts.drive_paths[i]);
            return 2;
        }
        blocks[i] = ocriscv_virtio_block_create(m, plic, i,
            OCRISCV_VIRTIO_BLK_BASE_ADDR + (uint64_t)i * OCRISCV_VIRTIO_BLK_STRIDE,
            OCRISCV_VIRTIO_BLK_BASE_IRQ + i, backends[i]);
        if (blocks[i] == NULL) {
            fprintf(stderr, "ocriscv-cli: failed to create virtio-blk %d\n", i);
            return 2;
        }
        ocriscv_machine_add_device(m, ocriscv_virtio_block_device(blocks[i]));
    }
    ocriscv_clint_t *clint_params = ocriscv_clint_dev_hart_params(clint, 0);

    ocriscv_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.uart_base = opts.uart_base;
    copts.plic_base = CLI_DEFAULT_PLIC;
    copts.external_plic = plic;
    copts.max_steps = opts.max_steps;
    copts.chunk_steps = OCRISCV_CONTROL_DEFAULT_CHUNK;
    copts.enable_uart = false;
    copts.enable_plic = true;
    copts.external_clint = clint_params;
    copts.external_uart = uart;
    copts.external_syscon = syscon;
    copts.wfi_wait = opts.wfi_wait;
    copts.uart_tx = cli_uart_tx;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &copts);
    if (ctl == NULL) {
        fprintf(stderr, "ocriscv-cli: failed to initialize control loop\n");
        return 2;
    }
    ocriscv_control_reset(ctl, opts.entry);
    if (clint_params != NULL) clint_params->ticks_per_256_insns = opts.clint_ticks;

    if (opts.linux_mode) {
        ocriscv_linux_boot_config_t bcfg;
        memset(&bcfg, 0, sizeof(bcfg));
        bcfg.kernel = kernel;
        bcfg.kernel_len = kernel_len;
        bcfg.initrd = initrd;
        bcfg.initrd_len = initrd_len;
        bcfg.bootargs = opts.bootargs != NULL ? opts.bootargs : "console=ttyS0,115200";
        bcfg.virtio_blk_count = opts.virtio_blk_count >= 0 ? opts.virtio_blk_count : opts.drive_count;
        bcfg.fdt_flags = opts.fdt_flags;
        bcfg.framebuffer_base = opts.fb_enabled ? opts.fb_base : 0ULL;
        bcfg.framebuffer_width = opts.fb_enabled ? (uint32_t)opts.fb_width : 0U;
        bcfg.framebuffer_height = opts.fb_enabled ? (uint32_t)opts.fb_height : 0U;
        bcfg.num_harts = opts.num_harts;
        bcfg.clear_ram = true;
        ocriscv_linux_boot_result_t bres;
        if (!ocriscv_boot_linux_image(m, 0U, &bcfg, &bres)) {
            fprintf(stderr, "ocriscv-cli: failed to load kernel/initrd/FDT\n");
            return 2;
        }
        if (clint_params != NULL) clint_params->ticks_per_256_insns = opts.clint_ticks;
        if (opts.trace) {
            fprintf(stderr, "ocriscv-cli: linux entry=%016" PRIx64 " dtb=%016" PRIx64
                    " initrd=[%016" PRIx64 ",%016" PRIx64 ") kernel_end=%016" PRIx64 "\n",
                    bres.entry_pc, bres.dtb_addr, bres.initrd_start, bres.initrd_end, bres.kernel_end);
        }
    }
    free(kernel); free(initrd);

    ocriscv_control_result_t result;
    int exit_status = ocriscv_control_run(ctl, &result);
    if (result.max_steps_reached && opts.trace) {
        fprintf(stderr, "ocriscv-cli: max-steps reached (%" PRId64 ")\n", result.steps_executed);
    }
    if (result.unhandled_mmio) {
        fprintf(stderr, "ocriscv-cli: unhandled MMIO access addr=%016" PRIx64 "\n", result.trap_tval);
        exit_status = 3;
    } else if (result.unhandled_trap) {
        fprintf(stderr, "ocriscv-cli: unhandled trap cause=%" PRIu64 " tval=%016" PRIx64
                " pc=%016" PRIx64 " steps=%" PRId64 "\n",
                result.trap_cause, result.trap_tval, result.trap_pc, result.steps_executed);
        if (opts.trace) print_regs(m);
        exit_status = 3;
    } else if (opts.trace) {
        fprintf(stderr, "ocriscv-cli: exit code=%d steps=%" PRId64 " wfi=%d reboot=%d\n",
                exit_status, result.steps_executed, result.wfi ? 1 : 0, result.reboot ? 1 : 0);
    }
    if (opts.fb_out != NULL && fb != NULL) {
        (void)write_fb_ppm(opts.fb_out, fb);
    }
    fflush(stdout);
    ocriscv_control_destroy(ctl);
    if (fb) ocriscv_framebuffer_destroy(fb);
    if (fwcfg) ocriscv_fwcfg_destroy(fwcfg);
    if (rtc) ocriscv_rtc_destroy(rtc);
    for (int i = 0; i < opts.drive_count; ++i) {
        if (blocks[i]) ocriscv_virtio_block_destroy(blocks[i]);
        if (backends[i]) ocriscv_block_backend_destroy(backends[i]);
    }
    ocriscv_syscon_destroy(syscon);
    ocriscv_clint_dev_destroy(clint);
    ocriscv_uart_destroy(uart);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return exit_status;
}

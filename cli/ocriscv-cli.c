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
#include <strings.h>

#define CLI_DEFAULT_BASE 0x80000000ULL
#define CLI_DEFAULT_RAM  (64ULL * 1024ULL * 1024ULL)
#define CLI_LINUX_RAM    (256ULL * 1024ULL * 1024ULL)
#define CLI_DEFAULT_UART 0x10000000ULL
#define CLI_DEFAULT_PLIC OCRISCV_PLIC_BASE_ADDR
#define CLI_MAX_ELF_PHDRS 256U
#define CLI_MAX_DRIVES 8
#define CLI_MAX_SCSI_DRIVES 4
#define CLI_MAX_PCI_BLKS 4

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
    const char *pflash_path;
    const char *audio_out_path;
    const char *audio_in_path;
    const char *snapshot_save_path;
    const char *snapshot_load_path;
    const char *disk_info_path;
    const char *iso_list_path;
    const char *scsi_paths[CLI_MAX_SCSI_DRIVES];
    const char *pci_blk_paths[CLI_MAX_PCI_BLKS];
    int scsi_count;
    int pci_blk_count;
    bool virtio_console;
    bool virtio_net;
    bool virtio_gpu;
    bool virtio_input;
    bool virtio_sound;
    bool virtio_scsi;
    bool virtio_oc;
    bool virtio_gfx;
    bool pci_enabled;
    bool bochs_display;
    bool xhci;
    bool ac97;
    bool hda;
    bool sb16;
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
        "  --fwcfg           attach QEMU fw_cfg MMIO at 0x10100000\n"
        "  --pflash PATH     load a flash image into PFlash slot 0 (0x20000000)\n"
        "  --virtio-console  attach VirtIO multiport console (0x1000B000, IRQ 12)\n"
        "  --virtio-net      attach VirtIO net (0x10009000, IRQ 9)\n"
        "  --virtio-gpu      attach VirtIO GPU (0x1000C000, IRQ 13)\n"
        "  --virtio-input    attach VirtIO keyboard + tablet (IRQ 11/18)\n"
        "  --virtio-sound    attach VirtIO sound (0x10012000, IRQ 20)\n"
        "  --virtio-scsi     attach VirtIO SCSI (0x10010000, IRQ 17)\n"
        "  --scsi-drive PATH attach a SCSI disk/ISO target (up to 4)\n"
        "  --oc-bridge       attach VirtIO OC bridge (0x1000D000, IRQ 14)\n"
        "  --gfx             attach GfxAccel + OCG1 channel (0x1000E000/0x1000F000)\n"
        "  --pci             attach PCIe ECAM/MMIO/IO host bridge\n"
        "  --virtio-pci-blk PATH  attach VirtIO-PCI modern block device (up to 4)\n"
        "  --bochs-display   attach Bochs VGA/VBE PCI display\n"
        "  --xhci            attach xHCI USB PCI host controller (slot 10)\n"
        "  --ac97            attach Intel AC97 PCI audio (slot 11)\n"
        "  --hda             attach Intel HDA PCI audio (slot 12)\n"
        "  --sb16            attach ISA Sound Blaster 16 (0x10013000/PLIC 21)\n"
        "  --audio-out PATH  write host playback PCM (48 kHz stereo S16LE) to file\n"
        "  --audio-in PATH   feed host capture PCM from file (S16LE 48 kHz stereo)\n"
        "  --snapshot-save PATH  save RAM/CPU snapshot after run\n"
        "  --snapshot-load PATH  restore RAM/CPU snapshot before run\n"
        "  --disk-info PATH  probe a disk image and print its format/size\n"
        "  --iso-list PATH   list files in an ISO9660 image root directory\n",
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
        else if (strcmp(a, "--virtio-console") == 0) o->virtio_console = true;
        else if (strcmp(a, "--virtio-net") == 0) o->virtio_net = true;
        else if (strcmp(a, "--virtio-gpu") == 0) o->virtio_gpu = true;
        else if (strcmp(a, "--virtio-input") == 0) o->virtio_input = true;
        else if (strcmp(a, "--virtio-sound") == 0) o->virtio_sound = true;
        else if (strcmp(a, "--virtio-scsi") == 0) o->virtio_scsi = true;
        else if (strcmp(a, "--oc-bridge") == 0) o->virtio_oc = true;
        else if (strcmp(a, "--gfx") == 0) o->virtio_gfx = true;
        else if (strcmp(a, "--pci") == 0) o->pci_enabled = true;
        else if (strcmp(a, "--bochs-display") == 0) { o->bochs_display = true; o->pci_enabled = true; }
        else if (strcmp(a, "--xhci") == 0) { o->xhci = true; o->pci_enabled = true; }
        else if (strcmp(a, "--ac97") == 0) { o->ac97 = true; o->pci_enabled = true; }
        else if (strcmp(a, "--hda") == 0) { o->hda = true; o->pci_enabled = true; }
        else if (strcmp(a, "--sb16") == 0) o->sb16 = true;
        else if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0) { usage(stdout, argv[0]); exit(0); }
        else if (strcmp(a, "--base") == 0 || strcmp(a, "--entry") == 0 ||
                 strcmp(a, "--ram") == 0 || strcmp(a, "--max-steps") == 0 ||
                 strcmp(a, "--uart") == 0 || strcmp(a, "--dtb") == 0 ||
                 strcmp(a, "--bootargs") == 0 || strcmp(a, "--harts") == 0 ||
                 strcmp(a, "--virtio-blk") == 0 || strcmp(a, "--fdt-flags") == 0 ||
                 strcmp(a, "--iso") == 0 || strcmp(a, "--kernel") == 0 ||
                 strcmp(a, "--initrd") == 0 || strcmp(a, "--drive") == 0 ||
                 strcmp(a, "--clint-ticks") == 0 || strcmp(a, "--fb") == 0 ||
                 strcmp(a, "--fb-base") == 0 || strcmp(a, "--fb-out") == 0 ||
                 strcmp(a, "--pflash") == 0 || strcmp(a, "--scsi-drive") == 0 ||
                 strcmp(a, "--virtio-pci-blk") == 0 || strcmp(a, "--audio-out") == 0 ||
                 strcmp(a, "--audio-in") == 0 || strcmp(a, "--snapshot-save") == 0 ||
                 strcmp(a, "--snapshot-load") == 0 || strcmp(a, "--disk-info") == 0 ||
                 strcmp(a, "--iso-list") == 0) {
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
            } else if (strcmp(a, "--pflash") == 0) o->pflash_path = v;
            else if (strcmp(a, "--audio-out") == 0) o->audio_out_path = v;
            else if (strcmp(a, "--audio-in") == 0) o->audio_in_path = v;
            else if (strcmp(a, "--snapshot-save") == 0) o->snapshot_save_path = v;
            else if (strcmp(a, "--snapshot-load") == 0) o->snapshot_load_path = v;
            else if (strcmp(a, "--disk-info") == 0) o->disk_info_path = v;
            else if (strcmp(a, "--iso-list") == 0) o->iso_list_path = v;
            else if (strcmp(a, "--scsi-drive") == 0) {
                if (o->scsi_count >= CLI_MAX_SCSI_DRIVES) { fprintf(stderr, "ocriscv-cli: too many --scsi-drive\n"); return false; }
                o->scsi_paths[o->scsi_count++] = v;
            } else if (strcmp(a, "--virtio-pci-blk") == 0) {
                if (o->pci_blk_count >= CLI_MAX_PCI_BLKS) { fprintf(stderr, "ocriscv-cli: too many --virtio-pci-blk\n"); return false; }
                o->pci_blk_paths[o->pci_blk_count++] = v;
                o->pci_enabled = true;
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
    if (o->path == NULL && o->dtb_path == NULL && !o->linux_mode &&
        o->disk_info_path == NULL && o->iso_list_path == NULL && o->snapshot_load_path == NULL) {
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


typedef struct cli_audio_state {
    FILE *out;
    uint8_t *in_buf;
    size_t in_len, in_pos;
} cli_audio_state_t;
static bool cli_audio_closed(void *u) { (void)u; return false; }
static bool cli_audio_write(void *u, const void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    cli_audio_state_t *a = (cli_audio_state_t *)u; (void)rate; (void)ch;
    if (a->out && bytes > 0) fwrite(pcm, 1, bytes, a->out);
    return true;
}
static size_t cli_audio_read(void *u, void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    cli_audio_state_t *a = (cli_audio_state_t *)u; (void)rate; (void)ch;
    memset(pcm, 0, bytes);
    if (!a->in_buf || a->in_pos >= a->in_len) return bytes;
    size_t avail = a->in_len - a->in_pos;
    size_t n = avail < bytes ? avail : bytes;
    memcpy(pcm, a->in_buf + a->in_pos, n);
    a->in_pos += n;
    return bytes;
}
static void cli_audio_active(void *u, bool pb, bool cap) { (void)u; (void)pb; (void)cap; }
static void cli_console_tx(void *user, const uint8_t *data, size_t len) { (void)user; if (data && len) fwrite(data, 1, len, stdout); }
static bool cli_path_ends(const char *path, const char *suffix) {
    if (!path || !suffix) return false;
    size_t pl = strlen(path), sl = strlen(suffix);
    return pl >= sl && strcasecmp(path + pl - sl, suffix) == 0;
}

int main(int argc, char **argv) {
    cli_opts_t opts;
    if (!parse_args(argc, argv, &opts)) { usage(stderr, argv[0]); return 2; }
    if (opts.disk_info_path != NULL) {
        ocriscv_disk_image_info_t info;
        if (!ocriscv_disk_image_probe(opts.disk_info_path, &info)) {
            fprintf(stderr, "ocriscv-cli: unsupported disk image %s\n", opts.disk_info_path);
            return 2;
        }
        printf("format=%s size=%" PRIu64 " exact=%d read_only=%d\n",
               ocriscv_disk_image_format_name(info.format), info.virtual_size_bytes,
               info.exact_size ? 1 : 0, info.read_only ? 1 : 0);
        return 0;
    }
    if (opts.iso_list_path != NULL) {
        ocriscv_iso_entry_t entries[256];
        int n = ocriscv_iso9660_list(opts.iso_list_path, "/", entries, 256);
        if (n < 0) { fprintf(stderr, "ocriscv-cli: cannot list ISO %s\n", opts.iso_list_path); return 2; }
        for (int i = 0; i < n; ++i) {
            printf("%c %s %u\n", entries[i].is_dir ? 'd' : '-', entries[i].name, entries[i].size);
        }
        return 0;
    }
    if (opts.dtb_path != NULL && !write_dtb_file(&opts)) return 2;
    if (opts.path == NULL && !opts.linux_mode && opts.snapshot_load_path == NULL) return 0;

    uint8_t *kernel = NULL, *initrd = NULL;
    size_t kernel_len = 0, initrd_len = 0;
    uint8_t *file = NULL;
    size_t file_len = 0;
    cli_elf_seg_t segs[CLI_MAX_ELF_PHDRS];
    uint32_t seg_count = 0;
    uint64_t elf_entry = 0, min_addr = 0, max_addr = 0;
    bool use_elf = false;

    if (opts.snapshot_load_path == NULL) {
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
    }

    ocriscv_machine_t *m = ocriscv_create(opts.base, opts.ram_size, opts.num_harts);
    if (m == NULL) {
        fprintf(stderr, "ocriscv-cli: failed to allocate guest RAM (base=%016" PRIx64 " size=%" PRIu64 ")\n",
                opts.base, opts.ram_size);
        free(file); free(kernel); free(initrd);
        return 2;
    }
    ocriscv_set_jit_enabled(m, opts.jit);

    if (!opts.linux_mode && opts.snapshot_load_path == NULL) {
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
    ocriscv_pflash_t *pflash = NULL;
    ocriscv_virtio_console_t *vcon = NULL;
    ocriscv_virtio_net_t *vnet = NULL;
    ocriscv_net_stack_t *net_stack = NULL;
    ocriscv_virtio_gpu_t *vgpu = NULL;
    ocriscv_virtio_input_t *vinput_kbd = NULL, *vinput_ptr = NULL;
    ocriscv_virtio_sound_t *vsnd = NULL;
    ocriscv_virtio_scsi_t *vscsi = NULL;
    ocriscv_block_backend_t *scsi_backends[CLI_MAX_SCSI_DRIVES];
    ocriscv_oc_bridge_t *ocb = NULL;
    ocriscv_gfx_accel_t *gfx_accel = NULL;
    ocriscv_gfx_channel_t *gfx_ch = NULL;
    ocriscv_pci_bus_t *pci = NULL;
    ocriscv_virtio_pci_block_t *pci_blks[CLI_MAX_PCI_BLKS];
    ocriscv_block_backend_t *pci_backends[CLI_MAX_PCI_BLKS];
    ocriscv_bochs_display_t *bochs = NULL;
    ocriscv_xhci_usb_t *xhci_dev = NULL;
    ocriscv_pci_ac97_t *ac97_dev = NULL;
    ocriscv_pci_hda_t *hda_dev = NULL;
    ocriscv_sb16_t *sb16_dev = NULL;
    memset(blocks, 0, sizeof(blocks));
    memset(backends, 0, sizeof(backends));
    memset(scsi_backends, 0, sizeof(scsi_backends));
    memset(pci_blks, 0, sizeof(pci_blks));
    memset(pci_backends, 0, sizeof(pci_backends));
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
        ocriscv_disk_image_format_t dfmt = OCRISCV_DISK_IMG_UNKNOWN;
        backends[i] = ocriscv_block_backend_open_image(opts.drive_paths[i], opts.drive_ro[i], &dfmt);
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

    cli_audio_state_t astate;
    memset(&astate, 0, sizeof(astate));
    if (opts.audio_out_path != NULL) {
        astate.out = fopen(opts.audio_out_path, "wb");
        if (astate.out == NULL) { fprintf(stderr, "ocriscv-cli: cannot open %s\n", opts.audio_out_path); return 2; }
    }
    if (opts.audio_in_path != NULL) {
        astate.in_buf = read_file(opts.audio_in_path, &astate.in_len);
        if (astate.in_buf == NULL) return 2;
    }
    ocriscv_audio_host_t ahost;
    memset(&ahost, 0, sizeof(ahost));
    ahost.user = &astate;
    ahost.is_closed = cli_audio_closed;
    ahost.write_playback_le = cli_audio_write;
    ahost.read_capture_le = cli_audio_read;
    ahost.set_stream_active = cli_audio_active;

    if (opts.pflash_path != NULL) {
        size_t plen = 0;
        uint8_t *pdata = read_file(opts.pflash_path, &plen);
        if (pdata == NULL) return 2;
        pflash = ocriscv_pflash_create(m, 0, OCRISCV_PFLASH0_BASE_ADDR, OCRISCV_PFLASH_DEFAULT_SIZE, false, 0xFF);
        if (pflash == NULL || plen > ocriscv_pflash_size(pflash) ||
            (plen > 0 && !ocriscv_pflash_write_raw(pflash, 0, pdata, plen))) {
            fprintf(stderr, "ocriscv-cli: failed to load PFlash image %s\n", opts.pflash_path);
            free(pdata); return 2;
        }
        free(pdata);
        ocriscv_machine_add_device(m, ocriscv_pflash_device(pflash));
    }
    if (opts.virtio_console) {
        vcon = ocriscv_virtio_console_create(m, plic, OCRISCV_VIRTIO_CONSOLE_IRQ, OCRISCV_VIRTIO_CONSOLE_BASE_ADDR, 80, 24);
        if (vcon == NULL) { fprintf(stderr, "ocriscv-cli: failed to create virtio-console\n"); return 2; }
        ocriscv_virtio_console_set_tx_callback(vcon, cli_console_tx, NULL);
        ocriscv_machine_add_device(m, ocriscv_virtio_console_device(vcon));
    }
    if (opts.virtio_net) {
        static const uint8_t mac[6] = {0x52, 0x54, 0x00, 0x12, 0x34, 0x56};
        net_stack = ocriscv_net_stack_create(NULL, NULL);
        if (net_stack == NULL) { fprintf(stderr, "ocriscv-cli: failed to create user-mode network stack\n"); return 2; }
        ocriscv_net_stack_config(net_stack, 0x0A00020FU, 0x0A000202U, 0xFFFFFF00U, 0x0A000202U);
        (void)ocriscv_net_stack_attach_host_network(net_stack);
        vnet = ocriscv_virtio_net_create(m, plic, OCRISCV_VIRTIO_NET_IRQ, OCRISCV_VIRTIO_NET_BASE_ADDR,
                                         ocriscv_net_stack_backend(net_stack), mac);
        if (vnet == NULL) { fprintf(stderr, "ocriscv-cli: failed to create virtio-net\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_virtio_net_device(vnet));
    }
    if (opts.virtio_gpu) {
        uint32_t gw = opts.fb_width > 0 ? (uint32_t)opts.fb_width : 1024U;
        uint32_t gh = opts.fb_height > 0 ? (uint32_t)opts.fb_height : 768U;
        vgpu = ocriscv_virtio_gpu_create(m, plic, OCRISCV_VIRTIO_GPU_IRQ, OCRISCV_VIRTIO_GPU_BASE_ADDR, gw, gh);
        if (vgpu == NULL) { fprintf(stderr, "ocriscv-cli: failed to create virtio-gpu\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_virtio_gpu_device(vgpu));
    }
    if (opts.virtio_input) {
        vinput_kbd = ocriscv_virtio_input_create(m, plic, OCRISCV_VIRTIO_INPUT_KEYBOARD_IRQ,
                                                 OCRISCV_VIRTIO_INPUT_KEYBOARD_BASE_ADDR, OCRISCV_INPUT_KEYBOARD);
        vinput_ptr = ocriscv_virtio_input_create(m, plic, OCRISCV_VIRTIO_INPUT_POINTER_IRQ,
                                                 OCRISCV_VIRTIO_INPUT_POINTER_BASE_ADDR, OCRISCV_INPUT_POINTER_TABLET);
        if (vinput_kbd == NULL || vinput_ptr == NULL) { fprintf(stderr, "ocriscv-cli: failed to create virtio-input\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_virtio_input_device(vinput_kbd));
        ocriscv_machine_add_device(m, ocriscv_virtio_input_device(vinput_ptr));
    }
    if (opts.virtio_sound) {
        vsnd = ocriscv_virtio_sound_create(m, plic, OCRISCV_VIRTIO_SOUND_IRQ, OCRISCV_VIRTIO_SOUND_BASE_ADDR, &ahost);
        if (vsnd == NULL) { fprintf(stderr, "ocriscv-cli: failed to create virtio-sound\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_virtio_sound_device(vsnd));
    }
    if (opts.virtio_scsi || opts.scsi_count > 0) {
        vscsi = ocriscv_virtio_scsi_create(m, plic, OCRISCV_VIRTIO_SCSI_IRQ, OCRISCV_VIRTIO_SCSI_BASE_ADDR);
        if (vscsi == NULL) { fprintf(stderr, "ocriscv-cli: failed to create virtio-scsi\n"); return 2; }
        for (int i = 0; i < opts.scsi_count; ++i) {
            ocriscv_disk_image_format_t sf = OCRISCV_DISK_IMG_UNKNOWN;
            bool optical = cli_path_ends(opts.scsi_paths[i], ".iso");
            scsi_backends[i] = ocriscv_block_backend_open_image(opts.scsi_paths[i], optical, &sf);
            if (scsi_backends[i] == NULL) {
                fprintf(stderr, "ocriscv-cli: cannot open SCSI image %s\n", opts.scsi_paths[i]);
                return 2;
            }
            ocriscv_scsi_target_kind_t kind = optical ? OCRISCV_SCSI_TARGET_OPTICAL : OCRISCV_SCSI_TARGET_HDD;
            if (!ocriscv_virtio_scsi_attach_target(vscsi, i, kind, scsi_backends[i],
                    optical ? "OC-RISCV DVD-ROM" : "OC-RISCV HDD", opts.scsi_paths[i], false, false)) {
                fprintf(stderr, "ocriscv-cli: failed to attach SCSI target %d\n", i);
                return 2;
            }
        }
        ocriscv_machine_add_device(m, ocriscv_virtio_scsi_device(vscsi));
    }
    if (opts.virtio_oc) {
        ocb = ocriscv_oc_bridge_create(m, plic, OCRISCV_OC_BRIDGE_IRQ, OCRISCV_OC_BRIDGE_BASE_ADDR, NULL);
        if (ocb == NULL) { fprintf(stderr, "ocriscv-cli: failed to create OC bridge\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_oc_bridge_device(ocb));
    }
    if (opts.virtio_gfx) {
        int gw = opts.fb_width > 0 ? opts.fb_width : 1024;
        int gh = opts.fb_height > 0 ? opts.fb_height : 768;
        gfx_accel = ocriscv_gfx_accel_create(m, plic, OCRISCV_GFX_ACCEL_IRQ, OCRISCV_GFX_ACCEL_BASE_ADDR, gw, gh);
        if (gfx_accel == NULL) { fprintf(stderr, "ocriscv-cli: failed to create GfxAccel\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_gfx_accel_device(gfx_accel));
        gfx_ch = ocriscv_gfx_channel_create(m, plic, OCRISCV_GFX_CHANNEL_IRQ, OCRISCV_GFX_CHANNEL_BASE_ADDR, gfx_accel);
        if (gfx_ch == NULL) { fprintf(stderr, "ocriscv-cli: failed to create Gfx channel\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_gfx_channel_device(gfx_ch));
    }
    if (opts.pci_enabled) {
        pci = ocriscv_pci_bus_create(m, plic);
        if (pci == NULL) { fprintf(stderr, "ocriscv-cli: failed to create PCI bus\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_pci_bus_ecam_device(pci));
        ocriscv_machine_add_device(m, ocriscv_pci_bus_mmio_device(pci));
        ocriscv_machine_add_device(m, ocriscv_pci_bus_io_device(pci));
        if (opts.bochs_display) {
            if (fb == NULL) {
                int bw = opts.fb_width > 0 ? opts.fb_width : 1024;
                int bh = opts.fb_height > 0 ? opts.fb_height : 768;
                fb = ocriscv_framebuffer_create(m, opts.fb_base, bw, bh, 0);
                if (fb == NULL) { fprintf(stderr, "ocriscv-cli: failed to create framebuffer for Bochs display\n"); return 2; }
                ocriscv_machine_add_device(m, ocriscv_framebuffer_device(fb));
            }
            bochs = ocriscv_bochs_display_create(pci, 2, fb, ocriscv_framebuffer_width(fb), ocriscv_framebuffer_height(fb));
            if (bochs == NULL) { fprintf(stderr, "ocriscv-cli: failed to create Bochs display\n"); return 2; }
        }
        for (int i = 0; i < opts.pci_blk_count; ++i) {
            ocriscv_disk_image_format_t pf = OCRISCV_DISK_IMG_UNKNOWN;
            pci_backends[i] = ocriscv_block_backend_open_image(opts.pci_blk_paths[i], false, &pf);
            if (pci_backends[i] == NULL) {
                fprintf(stderr, "ocriscv-cli: cannot open PCI block image %s\n", opts.pci_blk_paths[i]);
                return 2;
            }
            pci_blks[i] = ocriscv_virtio_pci_block_create(m, pci, 1 + i, pci_backends[i]);
            if (pci_blks[i] == NULL) { fprintf(stderr, "ocriscv-cli: failed to create virtio-pci-blk %d\n", i); return 2; }
        }
        if (opts.xhci) {
            xhci_dev = ocriscv_xhci_usb_create(pci, 10, m);
            if (xhci_dev == NULL) { fprintf(stderr, "ocriscv-cli: failed to create xHCI\n"); return 2; }
        }
        if (opts.ac97) {
            ac97_dev = ocriscv_pci_ac97_create(pci, 11, m, &ahost);
            if (ac97_dev == NULL) { fprintf(stderr, "ocriscv-cli: failed to create AC97\n"); return 2; }
        }
        if (opts.hda) {
            hda_dev = ocriscv_pci_hda_create(pci, 12, m, &ahost);
            if (hda_dev == NULL) { fprintf(stderr, "ocriscv-cli: failed to create HDA\n"); return 2; }
        }
    }
    if (opts.sb16) {
        sb16_dev = ocriscv_sb16_create(m, plic, &ahost);
        if (sb16_dev == NULL) { fprintf(stderr, "ocriscv-cli: failed to create SB16\n"); return 2; }
        ocriscv_machine_add_device(m, ocriscv_sb16_device(sb16_dev));
        if (pci != NULL) (void)ocriscv_sb16_register_legacy_io(sb16_dev, pci);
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
    copts.external_clint_dev = clint;
    copts.external_uart = uart;
    copts.external_syscon = syscon;
    copts.wfi_wait = opts.wfi_wait;
    copts.uart_tx = cli_uart_tx;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &copts);
    if (ctl == NULL) {
        fprintf(stderr, "ocriscv-cli: failed to initialize control loop\n");
        return 2;
    }
    if (opts.snapshot_load_path != NULL) {
        if (!ocriscv_snapshot_load_file(m, opts.snapshot_load_path)) {
            fprintf(stderr, "ocriscv-cli: failed to load snapshot %s\n", opts.snapshot_load_path);
            return 2;
        }
    } else {
        ocriscv_control_reset(ctl, opts.entry);
    }
    if (clint_params != NULL) clint_params->ticks_per_256_insns = opts.clint_ticks;
    for (uint32_t hh = 0; hh < opts.num_harts; ++hh) {
        ocriscv_clint_t *cp = ocriscv_clint_dev_hart_params(clint, hh);
        if (cp != NULL) cp->ticks_per_256_insns = opts.clint_ticks;
    }

    if (opts.linux_mode && opts.snapshot_load_path == NULL) {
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
    if (opts.snapshot_save_path != NULL) {
        if (!ocriscv_snapshot_save_file(m, opts.snapshot_save_path)) {
            fprintf(stderr, "ocriscv-cli: failed to save snapshot %s\n", opts.snapshot_save_path);
            exit_status = 2;
        }
    }
    if (opts.fb_out != NULL && fb != NULL) {
        (void)write_fb_ppm(opts.fb_out, fb);
    }
    fflush(stdout);
    ocriscv_control_destroy(ctl);
    if (sb16_dev) ocriscv_sb16_destroy(sb16_dev);
    if (xhci_dev) ocriscv_xhci_usb_destroy(xhci_dev);
    if (bochs) ocriscv_bochs_display_destroy(bochs);
    if (ac97_dev) ocriscv_pci_ac97_destroy(ac97_dev);
    if (hda_dev) ocriscv_pci_hda_destroy(hda_dev);
    for (int i = 0; i < opts.pci_blk_count; ++i) {
        if (pci_blks[i]) ocriscv_virtio_pci_block_destroy(pci_blks[i]);
        if (pci_backends[i]) ocriscv_block_backend_destroy(pci_backends[i]);
    }
    if (pci) ocriscv_pci_bus_destroy(pci);
    if (gfx_ch) ocriscv_gfx_channel_destroy(gfx_ch);
    if (gfx_accel) ocriscv_gfx_accel_destroy(gfx_accel);
    if (ocb) ocriscv_oc_bridge_destroy(ocb);
    if (vscsi) ocriscv_virtio_scsi_destroy(vscsi);
    for (int i = 0; i < opts.scsi_count; ++i) if (scsi_backends[i]) ocriscv_block_backend_destroy(scsi_backends[i]);
    if (vsnd) ocriscv_virtio_sound_destroy(vsnd);
    if (vinput_kbd) ocriscv_virtio_input_destroy(vinput_kbd);
    if (vinput_ptr) ocriscv_virtio_input_destroy(vinput_ptr);
    if (vgpu) ocriscv_virtio_gpu_destroy(vgpu);
    if (vnet) ocriscv_virtio_net_destroy(vnet);
    if (net_stack) ocriscv_net_stack_destroy(net_stack);
    if (vcon) ocriscv_virtio_console_destroy(vcon);
    if (pflash) ocriscv_pflash_destroy(pflash);
    if (astate.out) fclose(astate.out);
    free(astate.in_buf);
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

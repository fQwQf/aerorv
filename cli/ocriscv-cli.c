/*
 * Standalone pure-C RV64GC emulator CLI backed by libocriscv.
 *
 * Loads a flat binary or ELF64 RISC-V executable into sparse guest RAM and runs
 * it through the libocriscv platform control loop (UART16550, PLIC dispatch,
 * CLINT time, SBI console, ECALL exit). Also builds FDT v17 blobs via libocriscv.
 */
#include "ocriscv.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CLI_DEFAULT_BASE 0x80000000ULL
#define CLI_DEFAULT_RAM  (64ULL * 1024ULL * 1024ULL)
#define CLI_DEFAULT_UART 0x10000000ULL
#define CLI_MAX_ELF_PHDRS 256U

typedef struct {
    uint64_t base;
    uint64_t ram_size;
    uint64_t entry;
    uint64_t uart_base;
    int64_t max_steps;
    bool raw;
    bool jit;
    bool trace;
    bool base_explicit;
    bool ram_explicit;
    bool entry_explicit;
    const char *path;
    const char *dtb_path;
    const char *bootargs;
    uint32_t num_harts;
    uint32_t fdt_flags;
    int32_t virtio_blk_count;
} cli_opts_t;

static void usage(FILE *out, const char *prog) {
    fprintf(out,
        "Usage: %s [options] <elf-or-bin>\n"
        "Options:\n"
        "  --raw           load flat binary at --base instead of ELF64\n"
        "  --base ADDR     guest RAM base / raw load address (default 0x80000000)\n"
        "  --entry ADDR    override entry PC (default ELF e_entry or --base)\n"
        "  --ram SIZE      guest sparse RAM size in bytes (default 64 MiB, expanded for ELF)\n"
        "  --max-steps N   maximum retired steps (default 100000000)\n"
        "  --uart ADDR     UART16550 base address, 0 to disable (default 0x10000000)\n"
        "  --no-jit        disable the JIT and use the C interpreter\n"
        "  --trace         print slice/MMIO/trap diagnostics to stderr\n"
        "  --dtb PATH      write a libocriscv-built FDT v17 blob (may run without input)\n"
        "  --bootargs S    bootargs string for --dtb\n"
        "  --harts N       hart count 1..8 (default 1)\n"
        "  --virtio-blk N  number of VirtIO block nodes for --dtb\n"
        "  --fdt-flags HEX OCRISCV_FDT_* feature bitmask for --dtb\n",
        prog);
}

static bool parse_u64(const char *s, uint64_t *out) {
    if (s == NULL || *s == '\0') {
        return false;
    }
    errno = 0;
    char *end = NULL;
    unsigned long long v = strtoull(s, &end, 0);
    if (errno != 0 || end == s || *end != '\0') {
        return false;
    }
    *out = (uint64_t)v;
    return true;
}

static bool parse_i64(const char *s, int64_t *out) {
    if (s == NULL || *s == '\0') {
        return false;
    }
    errno = 0;
    char *end = NULL;
    long long v = strtoll(s, &end, 0);
    if (errno != 0 || end == s || *end != '\0' || v < 0) {
        return false;
    }
    *out = (int64_t)v;
    return true;
}

static uint16_t rd16_le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static uint32_t rd32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64_le(const uint8_t *p) {
    return (uint64_t)rd32_le(p) | ((uint64_t)rd32_le(p + 4) << 32);
}

static uint8_t *read_file(const char *path, size_t *out_len) {
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        fprintf(stderr, "ocriscv-cli: cannot open %s: %s\n", path, strerror(errno));
        return NULL;
    }
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return NULL;
    }
    long end = ftell(f);
    if (end < 0 || fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return NULL;
    }
    size_t len = (size_t)end;
    uint8_t *buf = (uint8_t *)malloc(len > 0U ? len : 1U);
    if (buf == NULL) {
        fclose(f);
        return NULL;
    }
    if (len > 0U && fread(buf, 1U, len, f) != len) {
        fprintf(stderr, "ocriscv-cli: short read on %s\n", path);
        free(buf);
        fclose(f);
        return NULL;
    }
    fclose(f);
    *out_len = len;
    return buf;
}

typedef struct {
    uint64_t offset;
    uint64_t paddr;
    uint64_t vaddr;
    uint64_t filesz;
    uint64_t memsz;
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
    uint64_t lo = UINT64_MAX;
    uint64_t hi = 0ULL;
    for (uint16_t i = 0U; i < phnum; ++i) {
        const uint8_t *ph = buf + phoff + (uint64_t)i * (uint64_t)phentsize;
        uint32_t type = rd32_le(ph + 0);
        if (type != 1U) { /* PT_LOAD */
            continue;
        }
        uint64_t off = rd64_le(ph + 8);
        uint64_t vaddr = rd64_le(ph + 16);
        uint64_t paddr = rd64_le(ph + 24);
        uint64_t filesz = rd64_le(ph + 32);
        uint64_t memsz = rd64_le(ph + 40);
        if (memsz < filesz || off > len || filesz > len - off) {
            fprintf(stderr, "ocriscv-cli: invalid ELF PT_LOAD segment %u\n", (unsigned)i);
            return false;
        }
        if (n >= CLI_MAX_ELF_PHDRS) {
            fprintf(stderr, "ocriscv-cli: too many PT_LOAD segments\n");
            return false;
        }
        segs[n].offset = off;
        segs[n].vaddr = vaddr;
        segs[n].paddr = paddr;
        segs[n].filesz = filesz;
        segs[n].memsz = memsz;
        ++n;
        uint64_t load = (paddr != 0ULL) ? paddr : vaddr;
        if (load < lo) lo = load;
        uint64_t end = load + memsz;
        if (end < load) {
            fprintf(stderr, "ocriscv-cli: ELF segment address overflow\n");
            return false;
        }
        if (end > hi) hi = end;
    }
    if (n == 0U) {
        fprintf(stderr, "ocriscv-cli: ELF has no PT_LOAD segments\n");
        return false;
    }
    *seg_count = n;
    *min_addr = lo;
    *max_addr = hi;
    return true;
}

static bool parse_args(int argc, char **argv, cli_opts_t *o) {
    *o = (cli_opts_t){
        .base = CLI_DEFAULT_BASE,
        .ram_size = CLI_DEFAULT_RAM,
        .entry = 0ULL,
        .uart_base = CLI_DEFAULT_UART,
        .max_steps = 100000000LL,
        .raw = false,
        .jit = true,
        .trace = false,
        .base_explicit = false,
        .ram_explicit = false,
        .entry_explicit = false,
        .path = NULL,
        .dtb_path = NULL,
        .bootargs = "",
        .num_harts = 1U,
        .fdt_flags = 0U,
        .virtio_blk_count = 0,
    };
    for (int i = 1; i < argc; ++i) {
        const char *a = argv[i];
        if (strcmp(a, "--raw") == 0) {
            o->raw = true;
        } else if (strcmp(a, "--no-jit") == 0) {
            o->jit = false;
        } else if (strcmp(a, "--trace") == 0) {
            o->trace = true;
        } else if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0) {
            usage(stdout, argv[0]);
            exit(0);
        } else if (strcmp(a, "--base") == 0 || strcmp(a, "--entry") == 0 ||
                   strcmp(a, "--ram") == 0 || strcmp(a, "--max-steps") == 0 ||
                   strcmp(a, "--uart") == 0 || strcmp(a, "--dtb") == 0 ||
                   strcmp(a, "--bootargs") == 0 || strcmp(a, "--harts") == 0 ||
                   strcmp(a, "--virtio-blk") == 0 || strcmp(a, "--fdt-flags") == 0) {
            if (i + 1 >= argc) {
                fprintf(stderr, "ocriscv-cli: missing value for %s\n", a);
                return false;
            }
            const char *v = argv[++i];
            if (strcmp(a, "--base") == 0) {
                if (!parse_u64(v, &o->base)) return false;
                o->base_explicit = true;
            } else if (strcmp(a, "--entry") == 0) {
                if (!parse_u64(v, &o->entry)) return false;
                o->entry_explicit = true;
            } else if (strcmp(a, "--ram") == 0) {
                if (!parse_u64(v, &o->ram_size)) return false;
                o->ram_explicit = true;
            } else if (strcmp(a, "--max-steps") == 0) {
                if (!parse_i64(v, &o->max_steps)) return false;
            } else if (strcmp(a, "--uart") == 0) {
                if (!parse_u64(v, &o->uart_base)) return false;
            } else if (strcmp(a, "--dtb") == 0) {
                o->dtb_path = v;
            } else if (strcmp(a, "--bootargs") == 0) {
                o->bootargs = v;
            } else if (strcmp(a, "--harts") == 0) {
                uint64_t hv = 0;
                if (!parse_u64(v, &hv) || hv < 1ULL || hv > 8ULL) return false;
                o->num_harts = (uint32_t)hv;
            } else if (strcmp(a, "--virtio-blk") == 0) {
                uint64_t bv = 0;
                if (!parse_u64(v, &bv) || bv > 16ULL) return false;
                o->virtio_blk_count = (int32_t)bv;
            } else if (strcmp(a, "--fdt-flags") == 0) {
                uint64_t fv = 0;
                if (!parse_u64(v, &fv) || fv > 0xFFFFFFFFULL) return false;
                o->fdt_flags = (uint32_t)fv;
            }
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
    if (o->path == NULL && o->dtb_path == NULL) {
        fprintf(stderr, "ocriscv-cli: missing input file\n");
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

static void cli_uart_tx(void *user, uint8_t ch) {
    (void)user;
    fputc((int)ch, stdout);
    if (ch == '\n' || ch == '\r') {
        fflush(stdout);
    }
}

static bool write_dtb_file(const cli_opts_t *opts) {
    ocriscv_fdt_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.ram_base = opts->base;
    cfg.ram_size = opts->ram_size;
    cfg.bootargs = opts->bootargs;
    cfg.virtio_blk_count = opts->virtio_blk_count;
    cfg.flags = opts->fdt_flags;
    cfg.num_harts = opts->num_harts;
    size_t len = 0U;
    uint8_t *blob = ocriscv_fdt_build(&cfg, &len);
    if (blob == NULL) {
        fprintf(stderr, "ocriscv-cli: failed to build FDT\n");
        return false;
    }
    FILE *f = fopen(opts->dtb_path, "wb");
    if (f == NULL) {
        fprintf(stderr, "ocriscv-cli: cannot write %s: %s\n", opts->dtb_path, strerror(errno));
        free(blob);
        return false;
    }
    bool ok = (len == 0U || fwrite(blob, 1U, len, f) == len);
    if (fclose(f) != 0) ok = false;
    free(blob);
    if (!ok) {
        fprintf(stderr, "ocriscv-cli: failed writing FDT to %s\n", opts->dtb_path);
        return false;
    }
    return true;
}

int main(int argc, char **argv) {
    cli_opts_t opts;
    if (!parse_args(argc, argv, &opts)) {
        usage(stderr, argv[0]);
        return 2;
    }
    if (opts.dtb_path != NULL && !write_dtb_file(&opts)) {
        return 2;
    }
    if (opts.path == NULL) {
        return 0;
    }
    size_t file_len = 0U;
    uint8_t *file = read_file(opts.path, &file_len);
    if (file == NULL) {
        return 2;
    }

    cli_elf_seg_t segs[CLI_MAX_ELF_PHDRS];
    uint32_t seg_count = 0U;
    uint64_t elf_entry = 0ULL, min_addr = 0ULL, max_addr = 0ULL;
    bool is_elf = file_len >= 4U && file[0] == 0x7f && file[1] == 'E' &&
                  file[2] == 'L' && file[3] == 'F';
    bool use_elf = !opts.raw && is_elf;
    if (use_elf) {
        if (!parse_elf64(file, file_len, &elf_entry, segs, &seg_count, &min_addr, &max_addr)) {
            free(file);
            return 2;
        }
        if (!opts.base_explicit) {
            uint64_t aligned = (min_addr == 0ULL) ? CLI_DEFAULT_BASE : (min_addr & ~0xFFFULL);
            opts.base = aligned;
        }
        if (!opts.entry_explicit) {
            opts.entry = elf_entry;
        }
        if (!opts.ram_explicit) {
            uint64_t needed = (max_addr > opts.base) ? (max_addr - opts.base) : 0ULL;
            needed = (needed + 0xFFFULL) & ~0xFFFULL;
            if (needed < CLI_DEFAULT_RAM) needed = CLI_DEFAULT_RAM;
            opts.ram_size = needed;
        }
    } else {
        if (!opts.entry_explicit) {
            opts.entry = opts.base;
        }
        if (opts.ram_size < file_len) {
            uint64_t needed = ((uint64_t)file_len + 0xFFFULL) & ~0xFFFULL;
            opts.ram_size = needed;
        }
    }

    ocriscv_machine_t *m = ocriscv_create(opts.base, opts.ram_size, opts.num_harts);
    if (m == NULL) {
        fprintf(stderr, "ocriscv-cli: failed to allocate guest RAM (base=%016" PRIx64 " size=%" PRIu64 ")\n",
                opts.base, opts.ram_size);
        free(file);
        return 2;
    }
    ocriscv_set_jit_enabled(m, opts.jit);

    bool load_ok = true;
    if (use_elf) {
        for (uint32_t i = 0U; i < seg_count && load_ok; ++i) {
            uint64_t target = (segs[i].paddr != 0ULL) ? segs[i].paddr : segs[i].vaddr;
            if (segs[i].filesz > 0U &&
                !ocriscv_ram_write(m, target, file + segs[i].offset, (size_t)segs[i].filesz)) {
                fprintf(stderr, "ocriscv-cli: PT_LOAD segment %u lies outside guest RAM "
                        "(addr=%016" PRIx64 " filesz=%" PRIu64 ")\n",
                        i, target, segs[i].filesz);
                load_ok = false;
                break;
            }
            if (segs[i].memsz > segs[i].filesz) {
                uint64_t bss_addr = target + segs[i].filesz;
                uint64_t bss_len = segs[i].memsz - segs[i].filesz;
                if (bss_len > SIZE_MAX ||
                    !ocriscv_ram_zero(m, bss_addr, (size_t)bss_len)) {
                    fprintf(stderr, "ocriscv-cli: BSS for segment %u lies outside guest RAM\n", i);
                    load_ok = false;
                    break;
                }
            }
        }
    } else {
        if (file_len > 0U && !ocriscv_ram_write(m, opts.base, file, file_len)) {
            fprintf(stderr, "ocriscv-cli: binary does not fit in guest RAM\n");
            load_ok = false;
        }
    }
    free(file);
    if (!load_ok) {
        ocriscv_destroy(m);
        return 2;
    }

    ocriscv_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.uart_base = opts.uart_base;
    copts.plic_base = OCRISCV_PLIC_BASE_ADDR;
    copts.max_steps = opts.max_steps;
    copts.chunk_steps = OCRISCV_CONTROL_DEFAULT_CHUNK;
    copts.enable_uart = (opts.uart_base != 0ULL);
    copts.enable_plic = true;
    copts.uart_tx = cli_uart_tx;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &copts);
    if (ctl == NULL) {
        fprintf(stderr, "ocriscv-cli: failed to initialize control loop\n");
        ocriscv_destroy(m);
        return 2;
    }
    ocriscv_control_reset(ctl, opts.entry);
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
        if (opts.trace) {
            print_regs(m);
        }
        exit_status = 3;
    } else if (opts.trace) {
        fprintf(stderr, "ocriscv-cli: exit code=%d steps=%" PRId64 " wfi=%d\n",
                exit_status, result.steps_executed, result.wfi ? 1 : 0);
    }
    ocriscv_control_destroy(ctl);
    fflush(stdout);
    ocriscv_destroy(m);
    return exit_status;
}

/*
 * Standalone pure-C RV64GCV machine client backed by libaerovm.
 *
 * Supports flat binaries, ELF64 programs, and direct Linux/A20OS ISO or Image
 * boot with the pure-C platform devices (PLIC, CLINT, UART16550, Syscon,
 * Goldfish RTC, fw_cfg, framebuffer, VirtIO block) and Host SBI. Also emits
 * FDT v17 blobs with --dtb. No JVM or Minecraft dependency.
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "aerovm.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#if !defined(_WIN32)
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <termios.h>
#include <unistd.h>
#endif

#define CLI_DEFAULT_BASE 0x80000000ULL
#define CLI_DEFAULT_RAM  (64ULL * 1024ULL * 1024ULL)
#define CLI_LINUX_RAM    (256ULL * 1024ULL * 1024ULL)
#define CLI_DEFAULT_UART 0x10000000ULL
#define CLI_DEFAULT_PLIC AEROVM_PLIC_BASE_ADDR
#define CLI_MAX_ELF_PHDRS 256U
#define CLI_MAX_DRIVES 8
#define CLI_MAX_SCSI_DRIVES 4
#define CLI_MAX_PCI_BLKS 4
#define CLI_MAX_AUX_MEM 4
#define CLI_MAX_FS_SHARES 4
#define CLI_MAX_HOSTFWD 16

typedef struct {
    uint64_t base;
    uint64_t ram_size;
    uint64_t entry;
    uint64_t uart_base;
    int64_t max_steps;
    int64_t clint_ticks;
    bool raw;
    bool jit;
    bool jit_stats;
    bool sbi_id_set;
    bool supervisor_mode;
    uint64_t sbi_impl_id;
    bool trace;
    bool base_explicit;
    bool ram_explicit;
    bool entry_explicit;
    bool max_steps_explicit;
    bool wfi_wait;
    bool wfi_wait_set;
    bool wallclock;
    bool wallclock_set;
    bool clint_ticks_explicit;
    bool interactive;
    bool interactive_set;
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
    const char *pflash0_path;
    const char *pflash1_path;
    bool edk2_mode;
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
    bool virtio_ipc;
    bool virtio_gfx;
    bool pci_enabled;
    bool bochs_display;
    bool xhci;
    bool ac97;
    bool hda;
    bool sb16;
    bool dma_enabled;
    bool harts_explicit;
    bool uart_explicit;
    const char *machine_name;
    const char *board_dtb_path;
    uint8_t *board_dtb_blob;
    size_t board_dtb_len;
    bool has_dtb_board;
    aerovm_dtb_board_info_t dtb_board;
    const char *cpu_profile;
    int aux_mem_count;
    uint64_t aux_mem_base[CLI_MAX_AUX_MEM];
    uint64_t aux_mem_size[CLI_MAX_AUX_MEM];
    bool aux_mem_ro[CLI_MAX_AUX_MEM];
    int hostfwd_count;
    const char *hostfwd_specs[CLI_MAX_HOSTFWD];
    const char *net_tap_ifname;
    int vfs_count;
    char *vfs_dirs[CLI_MAX_FS_SHARES];
    char *vfs_tags[CLI_MAX_FS_SHARES];
    bool vfs_ro[CLI_MAX_FS_SHARES];
    int p9_count;
    char *p9_dirs[CLI_MAX_FS_SHARES];
    char *p9_tags[CLI_MAX_FS_SHARES];
    bool p9_ro[CLI_MAX_FS_SHARES];
    bool gdb_enabled;
    char gdb_host[64];
    uint16_t gdb_port;
    bool gdb_freeze;
    const char *vnc_spec;
    bool sdl_display;
    aerovm_arch_t arch;
    bool arch_explicit;
} cli_opts_t;

static void usage(FILE *out, const char *prog) {
    fprintf(out,
        "AeroVM " AEROVM_VERSION_STRING " — Featherweight Multi-ISA Pure-C11 JIT VMM (RISC-V & LoongArch64)\n"
        "Usage: %s [options] <elf-or-bin>\n"
        "       %s --iso A20OS.iso --drive root.img [options]\n"
        "Options:\n"
        "  --raw             load flat binary at --base instead of ELF64\n"
        "  --base ADDR       guest RAM base / raw load address (default 0x80000000)\n"
        "  --entry ADDR      override entry PC (default ELF e_entry or --base)\n"
        "  --ram SIZE        guest sparse RAM size in bytes (default 64 MiB; Linux 256 MiB)\n"
        "  --max-steps N     maximum retired steps (default 100M; Linux 2G)\n"
        "  --uart ADDR       UART16550 base address, 0 to disable (default 0x10000000)\n"
        "  --arch ARCH       guest ISA architecture: riscv64 (rv64) or loongarch64 (la64)\n"
        "  -M, --machine M   board preset, external .board file, or .dtb file (use 'help' to list)\n"
        "  --board-file PATH load external declarative .board manifest file\n"
        "  --board-dtb PATH  instantiate machine topology, CPUs, memory & devices directly from FDT .dtb\n"
        "  --plugin SO[:ARG] load external dynamic shared-library plugin (.so/.dylib/.dll)\n"
        "  --plugin-dir DIR  load all dynamic shared-library plugins from directory\n"
        "  --list-machines   list built-in + external/plugin board topologies and exit\n"
        "  --cpu PROF|ISA    CPU core profile or ISA string (e.g. max, sifive-u74, thead-c910, rv64imac; 'help')\n"
        "  --list-cpus       list built-in + plugin CPU core profiles and exit\n"
        "  --sram BASE:SIZE  attach auxiliary 4K-aligned SRAM region (up to 4)\n"
        "  --rom BASE:SIZE   attach auxiliary 4K-aligned read-only BootROM region\n"
        "  --dma             attach SoC scatter/CRC32 DMA engine (0x10014000, IRQ 22)\n"
        "  --harts N         hart count 1..64 (default 1)\n"
        "  --no-jit          disable the JIT and use the C interpreter\n"
        "  --jit-list-passes     list built-in + plugin Pass-1.5 JIT optimization passes\n"
        "  --jit-disable-pass P  disable comma-separated optimization pass(es) (or 'all')\n"
        "  --jit-enable-pass P   enable comma-separated optimization pass(es) (or 'all')\n"
        "  --jit-only-passes P   enable ONLY comma-separated optimization pass(es) (or 'none')\n"
        "  --jit-list-idioms     list built-in + plugin TB loop/macro-idiom accelerators\n"
        "  --jit-disable-idiom I disable comma-separated idiom accelerator(s) (or 'all')\n"
        "  --jit-enable-idiom I  enable comma-separated idiom accelerator(s) (or 'all')\n"
        "  --jit-list-backends   list built-in + plugin host JIT codegen backends\n"
        "  --jit-backend B       select JIT backend by name or external .so/.dll plugin path\n"
        "  --jit-stats           print JIT backend, pass & idiom hit telemetry on exit\n"
        "  -i, --interactive use host stdin raw console and event-driven WFI sleeps\n"
        "  --no-interactive  disable automatic interactive console on a TTY\n"
        "  --trace           print slice/MMIO/trap diagnostics to stderr\n"
        "  --dtb PATH        write a libaerovm-built FDT v17 blob (may run without input)\n"
        "  --bootargs S      bootargs string for --dtb / Linux boot\n"
        "  --virtio-blk N    number of VirtIO block slots (default: drive count)\n"
        "  --fdt-flags HEX   AEROVM_FDT_* feature bitmask for --dtb\n"
        "Linux boot:\n"
        "  --iso PATH        boot kernel image extracted from ISO9660 (/boot/Image)\n"
        "  --kernel PATH     boot a raw RISC-V Linux Image/vmlinux ELF64\n"
        "  --linux           enable Linux boot mode (auto with --iso/--kernel)\n"
        "  --initrd PATH     optional initrd/initramfs image\n"
        "  --drive PATH      attach a VirtIO block drive; append ',ro' for read-only\n"
        "  --clint-ticks N   CLINT ticks per 256 instructions (default 128 Linux, 256 other)\n"
        "  --wallclock       drive mtimer from host 10 MHz wall clock (default with --harts > 1)\n"
        "  --no-wallclock    force deterministic instruction-driven mtimer instead\n"
        "  --wfi-wait        WFI waits/advances for timer/IRQ instead of exiting\n"
        "Devices:\n"
        "  --fb WxH          attach linear framebuffer (0x50000000) and advertise in FDT\n"
        "  --fb-base ADDR    framebuffer physical base (default 0x50000000)\n"
        "  --fb-out PATH     write final framebuffer as binary PPM\n"
        "  --rtc             attach Goldfish RTC at 0x101000\n"
        "  --fwcfg           attach QEMU fw_cfg MMIO at 0x10100000\n"
        "  --pflash PATH     load a flash image into PFlash slot 0 (0x20000000)\n"
        "UEFI EDK II boot:\n"
        "  --edk2            boot TianoCore EDK II from PFlash0 (0x20000000)\n"
        "  --pflash0 PATH    PFlash0 CODE firmware image, read-only (0x20000000; .fd/.fd.gz)\n"
        "  --pflash1 PATH    PFlash1 VARS NVRAM image, writable (0x22000000; 32 MiB)\n"
        "  --reset-vector A  firmware reset PC (default 0x20000000 in EDK II mode)\n"
        "  --iso PATH        with --edk2, attach ISO as a read-only boot drive\n"
        "  --virtio-console  attach VirtIO multiport console (0x1000B000, IRQ 12)\n"
        "  --virtio-net      attach VirtIO net (0x10009000, IRQ 9)\n"
        "  --hostfwd SPEC    inbound TCP/UDP port forward (e.g. tcp::2222-:22 or 2222:22)\n"
        "  --net-tap IFNAME  attach Linux /dev/net/tun L2 TAP interface to VirtIO net\n"
        "  --virtio-fs D[:T] share host directory via in-process VirtIO-FS (mount -t virtiofs T /mnt)\n"
        "  --9p DIR[:TAG]    share host directory via VirtIO-9P 9P2000.L (append ,ro for read-only)\n"
        "  -s, --gdb [H:]P   start GDB RSP server (default :1234 for -s)\n"
        "  -S, --freeze      freeze CPU at startup waiting for GDB continue\n"
        "  --vnc [H]:DISP    start built-in RFB 3.8 / VNC display+input server (e.g. :0 -> 5900)\n"
        "  --display sdl     open native SDL2 desktop window + keyboard/mouse + 48 kHz audio\n"
        "  --virtio-gpu      attach VirtIO GPU (0x1000C000, IRQ 13)\n"
        "  --virtio-input    attach VirtIO keyboard + tablet (IRQ 11/18)\n"
        "  --virtio-sound    attach VirtIO sound (0x10012000, IRQ 20)\n"
        "  --virtio-scsi     attach VirtIO SCSI (0x10010000, IRQ 17)\n"
        "  --scsi-drive PATH attach a SCSI disk/ISO target (up to 4)\n"
        "  --ipc-bridge       attach VirtIO OC bridge (0x1000D000, IRQ 14)\n"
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

typedef struct {
    uint64_t offset, paddr, vaddr, filesz, memsz;
} cli_elf_seg_t;

static bool parse_elf64(const uint8_t *buf, size_t len, uint64_t *entry,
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

static void cli_print_cpus(FILE *out) {
    char isa_buf[256];
    fprintf(out, "Available CPU profiles (%zu):\n", aerovm_cpu_profile_count());
    for (size_t i = 0U; i < aerovm_cpu_profile_count(); ++i) {
        const aerovm_cpu_profile_t *p = aerovm_cpu_profile_at(i);
        aerovm_format_isa_string(&p->isa, isa_buf, sizeof(isa_buf));
        fprintf(out, "  %-12s  %-12s  %s\n                ISA: %s\n",
                p->name, aerovm_format_mmu_type(p->isa.mmu_modes), p->description, isa_buf);
    }
}


static void cli_print_jit_passes(FILE *out) {
    size_t n = aerovm_jit_opt_pass_count();
    fprintf(out, "Available JIT Pass-1.5 optimization passes (%zu):\n", n);
    for (size_t i = 0U; i < n; ++i) {
        const aerovm_jit_opt_pass_t *p = aerovm_jit_opt_pass_at(i);
        bool en = aerovm_jit_opt_pass_is_enabled(i);
        fprintf(out, "  [%s] phase=%-3u %-22s traits=0x%03" PRIx64 " caps=0x%02" PRIx64 "  %s\n",
                en ? "on " : "off", p->phase_order, p->name,
                p->req_tb_traits, p->req_target_caps,
                p->description != NULL ? p->description : "");
    }
}

static void cli_print_jit_idioms(FILE *out) {
    size_t n = aerovm_jit_idiom_count();
    fprintf(out, "Available JIT TB loop & macro-idiom accelerators (%zu):\n", n);
    for (size_t i = 0U; i < n; ++i) {
        const aerovm_jit_idiom_t *id = aerovm_jit_idiom_at(i);
        bool en = aerovm_jit_idiom_is_enabled(i);
        fprintf(out, "  [%s] %-22s %-8s caps=0x%02" PRIx64 "  %s\n",
                en ? "on " : "off", id->name,
                id->loop_only ? "loop" : "non-loop",
                id->req_host_caps,
                id->description != NULL ? id->description : "");
    }
}

static void cli_print_jit_backends(FILE *out) {
    size_t n = aerovm_jit_backend_count();
    const aerovm_jit_backend_t *act = aerovm_jit_active_backend();
    fprintf(out, "Available host JIT codegen backends (%zu):\n", n);
    for (size_t i = 0U; i < n; ++i) {
        const aerovm_jit_backend_t *b = aerovm_jit_backend_at(i);
        bool is_act = (act != NULL && act->name != NULL && strcmp(act->name, b->name) == 0);
        fprintf(out, "  %-9s %-16s arch=%-8s max_insns=%-3u tier0=%s  %s\n",
                is_act ? "[active]" : "",
                b->name, b->host_arch != NULL ? b->host_arch : "custom",
                (unsigned)b->max_tb_insns, b->supports_tier0 ? "yes" : "no ",
                b->description != NULL ? b->description : "");
    }
}

static void cli_print_jit_stats(FILE *out, const aerovm_machine_t *m) {
    const aerovm_jit_backend_t *act = aerovm_jit_active_backend();
    int64_t total_tbs = 0;
    uint64_t total_steps = 0ULL;
    if (m != NULL) {
        uint32_t nh_s = aerovm_num_harts(m);
        for (uint32_t h = 0U; h < nh_s; ++h) {
            total_tbs += (int64_t)aerovm_jit_compiled_blocks(m, h);
            total_steps += aerovm_jit_exec_steps(m, h);
        }
    }
    fprintf(out, "=== JIT Pipeline Telemetry (backend=%s, compiled_tbs=%" PRId64 ", jit_steps=%" PRIu64 ") ===\n",
            (act != NULL && act->name != NULL) ? act->name : "none",
            total_tbs, total_steps);
    size_t np = aerovm_jit_opt_pass_count();
    for (size_t i = 0U; i < np; ++i) {
        const aerovm_jit_opt_pass_t *p = aerovm_jit_opt_pass_at(i);
        uint64_t inv = 0ULL, hits = 0ULL;
        aerovm_jit_opt_pass_stats(i, &inv, &hits);
        fprintf(out, "  pass  [%s] %-22s invocations=%-8" PRIu64 " hits=%" PRIu64 "\n",
                aerovm_jit_opt_pass_is_enabled(i) ? "on " : "off",
                p->name, inv, hits);
    }
    size_t ni = aerovm_jit_idiom_count();
    for (size_t i = 0U; i < ni; ++i) {
        const aerovm_jit_idiom_t *id = aerovm_jit_idiom_at(i);
        fprintf(out, "  idiom [%s] %-22s matches=%" PRIu64 "\n",
                aerovm_jit_idiom_is_enabled(i) ? "on " : "off",
                id->name, aerovm_jit_idiom_matches(i));
    }
    if (m != NULL) {
        uint64_t sbi_fast = 0ULL, sbi_slow = 0ULL;
        uint32_t nh = aerovm_num_harts(m);
        for (uint32_t h = 0U; h < nh; ++h) {
            uint64_t hf = 0ULL, hs = 0ULL;
            aerovm_sbi_stats(m, h, &hf, &hs);
            sbi_fast += hf; sbi_slow += hs;
        }
        fprintf(out, "  sbi   [v3.0] impl_id=0x%" PRIx64 " tier1_zero_exit=%" PRIu64 " tier2_platform=%" PRIu64 "\n",
                aerovm_get_sbi_impl_id(m), sbi_fast, sbi_slow);
    }
}

static void cli_print_machines(FILE *out) {
    fprintf(out, "Available board topologies (%zu):\n", aerovm_board_count());
    for (size_t i = 0U; i < aerovm_board_count(); ++i) {
        const aerovm_board_desc_t *b = aerovm_board_at(i);
        fprintf(out, "  %-13s harts=%u cpu=%-11s ram=0x%" PRIx64 "  %s\n",
                b->name, b->default_harts, b->default_cpu_profile, b->ram_base, b->description);
    }
}

static bool cli_parse_mem_pair(const char *spec, uint64_t *out_base, uint64_t *out_size) {
    if (spec == NULL) return false;
    const char *sep = strchr(spec, ':');
    if (sep == NULL) sep = strchr(spec, ',');
    if (sep == NULL || sep == spec || sep[1] == '\0') return false;
    char lhs[64];
    size_t ll = (size_t)(sep - spec);
    if (ll >= sizeof(lhs)) return false;
    memcpy(lhs, spec, ll);
    lhs[ll] = '\0';
    return parse_u64(lhs, out_base) && parse_u64(sep + 1, out_size);
}

static bool cli_parse_share_spec(const char *spec, const char *def_tag_prefix, int idx,
                                  char **out_dir, char **out_tag, bool *out_ro) {
    if (!spec || !*spec) return false;
    char *dup = strdup(spec);
    if (!dup) return false;
    bool ro = false;
    size_t dl = strlen(dup);
    if (dl > 3U && (strcmp(dup + dl - 3U, ",ro") == 0 || strcmp(dup + dl - 3U, ":ro") == 0)) {
        dup[dl - 3U] = '\0';
        ro = true;
    }
    char *colon = strchr((dup[0] != '\0' && dup[1] == ':') ? (dup + 2) : dup, ':');
    char tag_buf[64];
    if (colon != NULL) {
        *colon = '\0';
        snprintf(tag_buf, sizeof(tag_buf), "%s", colon + 1);
    } else if (idx == 0) {
        snprintf(tag_buf, sizeof(tag_buf), "%s", def_tag_prefix);
    } else {
        snprintf(tag_buf, sizeof(tag_buf), "%s%d", def_tag_prefix, idx);
    }
    if (dup[0] == '\0' || tag_buf[0] == '\0') { free(dup); return false; }
    *out_dir = dup;
    *out_tag = strdup(tag_buf);
    if (!*out_tag) { free(dup); *out_dir = NULL; return false; }
    *out_ro = ro;
    return true;
}

static bool cli_parse_gdb_spec(const char *spec, char *out_host, size_t host_cap, uint16_t *out_port) {
    if (!spec || !*spec) return false;
    snprintf(out_host, host_cap, "127.0.0.1");
    const char *colon = strrchr(spec, ':');
    const char *pstr = spec;
    if (colon != NULL) {
        size_t hl = (size_t)(colon - spec);
        if (hl > 0U) {
            if (hl >= host_cap) return false;
            memcpy(out_host, spec, hl);
            out_host[hl] = '\0';
        }
        pstr = colon + 1;
    }
    uint64_t pv = 0ULL;
    if (!parse_u64(pstr, &pv) || pv > 65535ULL) return false;
    *out_port = (uint16_t)pv;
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
    o->fb_base = AEROVM_FB_BASE_ADDR;
    {
        const char *env_plug = getenv("AEROVM_PLUGIN_PATH");
        if (env_plug != NULL && env_plug[0] != '\0') {
            char *pdup = strdup(env_plug);
            if (pdup != NULL) {
#if defined(_WIN32)
                const char psep = ';';
#else
                const char psep = ':';
#endif
                char * cur = pdup;
                while (*cur != '\0') {
                    char *nxt = strchr(cur, psep);
                    if (nxt != NULL) *nxt = '\0';
                    if (*cur != '\0') (void)aerovm_plugin_load_dir(cur);
                    if (nxt == NULL) break;
                    cur = nxt + 1;
                }
                free(pdup);
            }
        }
    }
    for (int i = 1; i < argc; ++i) {
        const char *raw_a = argv[i];
        char opt_buf[64];
        const char *a = raw_a;
        const char *inline_v = NULL;
        if (raw_a[0] == '-' && raw_a[1] == '-') {
            const char *eq = strchr(raw_a, '=');
            if (eq != NULL && (size_t)(eq - raw_a) < sizeof(opt_buf)) {
                size_t kl = (size_t)(eq - raw_a);
                memcpy(opt_buf, raw_a, kl);
                opt_buf[kl] = '\0';
                a = opt_buf;
                inline_v = eq + 1;
            }
        }
        if (strcmp(a, "--raw") == 0) o->raw = true;
        else if (strcmp(a, "--no-jit") == 0) o->jit = false;
        else if (strcmp(a, "--trace") == 0) o->trace = true;
        else if (strcmp(a, "--linux") == 0) o->linux_mode = true;
        else if (strcmp(a, "--wfi-wait") == 0) { o->wfi_wait = true; o->wfi_wait_set = true; }
        else if (strcmp(a, "--no-wfi-wait") == 0) { o->wfi_wait = false; o->wfi_wait_set = true; }
        else if (strcmp(a, "--wallclock") == 0) { o->wallclock = true; o->wallclock_set = true; }
        else if (strcmp(a, "--no-wallclock") == 0) { o->wallclock = false; o->wallclock_set = true; }
        else if (strcmp(a, "--rtc") == 0) o->with_rtc = true;
        else if (strcmp(a, "--fwcfg") == 0) o->with_fwcfg = true;
        else if (strcmp(a, "--virtio-console") == 0) o->virtio_console = true;
        else if (strcmp(a, "--virtio-net") == 0) o->virtio_net = true;
        else if (strcmp(a, "--virtio-gpu") == 0) o->virtio_gpu = true;
        else if (strcmp(a, "--virtio-input") == 0) o->virtio_input = true;
        else if (strcmp(a, "--virtio-sound") == 0) o->virtio_sound = true;
        else if (strcmp(a, "--virtio-scsi") == 0) o->virtio_scsi = true;
        else if (strcmp(a, "--ipc-bridge") == 0) o->virtio_ipc = true;
        else if (strcmp(a, "--gfx") == 0) o->virtio_gfx = true;
        else if (strcmp(a, "--pci") == 0) o->pci_enabled = true;
        else if (strcmp(a, "--bochs-display") == 0) { o->bochs_display = true; o->pci_enabled = true; }
        else if (strcmp(a, "--xhci") == 0) { o->xhci = true; o->pci_enabled = true; }
        else if (strcmp(a, "--ac97") == 0) { o->ac97 = true; o->pci_enabled = true; }
        else if (strcmp(a, "--hda") == 0) { o->hda = true; o->pci_enabled = true; }
        else if (strcmp(a, "--sb16") == 0) o->sb16 = true;
        else if (strcmp(a, "--edk2") == 0) { o->edk2_mode = true; }
        else if (strcmp(a, "-i") == 0 || strcmp(a, "--interactive") == 0) { o->interactive = true; o->interactive_set = true; }
        else if (strcmp(a, "--no-interactive") == 0) { o->interactive = false; o->interactive_set = true; }
        else if (strcmp(a, "--dma") == 0) o->dma_enabled = true;
        else if (strcmp(a, "--list-cpus") == 0) { cli_print_cpus(stdout); exit(0); }
        else if (strcmp(a, "--list-machines") == 0) { cli_print_machines(stdout); exit(0); }
        else if (strcmp(a, "--jit-list-passes") == 0) { cli_print_jit_passes(stdout); exit(0); }
        else if (strcmp(a, "--jit-list-idioms") == 0) { cli_print_jit_idioms(stdout); exit(0); }
        else if (strcmp(a, "--jit-list-backends") == 0) { cli_print_jit_backends(stdout); exit(0); }
        else if (strcmp(a, "--jit-stats") == 0) { o->jit_stats = true; }
        else if (strcmp(a, "--supervisor") == 0) { o->supervisor_mode = true; }
        else if (strcmp(a, "-s") == 0) { o->gdb_enabled = true; snprintf(o->gdb_host, sizeof(o->gdb_host), "127.0.0.1"); o->gdb_port = 1234U; }
        else if (strcmp(a, "-S") == 0 || strcmp(a, "--freeze") == 0) { o->gdb_freeze = true; }
        else if (strcmp(a, "-v") == 0 || strcmp(a, "-V") == 0 || strcmp(a, "--version") == 0) {
            printf("AeroVM %s (RV64GCV+Svadu Cross-Arch JIT VMM, RISC-V SBI v3.0)\n", AEROVM_VERSION_STRING);
            exit(0);
        }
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
                 strcmp(a, "--pflash") == 0 || strcmp(a, "--pflash0") == 0 ||
                 strcmp(a, "--pflash-code") == 0 || strcmp(a, "--pflash1") == 0 ||
                 strcmp(a, "--pflash-vars") == 0 || strcmp(a, "--reset-vector") == 0 ||
                 strcmp(a, "--scsi-drive") == 0 ||
                 strcmp(a, "--virtio-pci-blk") == 0 || strcmp(a, "--audio-out") == 0 ||
                 strcmp(a, "--audio-in") == 0 || strcmp(a, "--snapshot-save") == 0 ||
                 strcmp(a, "--snapshot-load") == 0 || strcmp(a, "--disk-info") == 0 ||
                 strcmp(a, "--iso-list") == 0 || strcmp(a, "--machine") == 0 || strcmp(a, "-M") == 0 || strcmp(a, "--arch") == 0 || strcmp(a, "--cpu") == 0 || strcmp(a, "--sram") == 0 || strcmp(a, "--rom") == 0 || strcmp(a, "--plugin") == 0 || strcmp(a, "--plugin-dir") == 0 || strcmp(a, "--board-file") == 0 || strcmp(a, "--board-dtb") == 0 || strcmp(a, "--jit-disable-pass") == 0 || strcmp(a, "--jit-enable-pass") == 0 || strcmp(a, "--jit-only-passes") == 0 || strcmp(a, "--jit-disable-idiom") == 0 || strcmp(a, "--jit-enable-idiom") == 0 || strcmp(a, "--jit-backend") == 0 || strcmp(a, "--sbi-impl-id") == 0 || strcmp(a, "--hostfwd") == 0 || strcmp(a, "--net-fwd") == 0 ||
                 strcmp(a, "--net-tap") == 0 || strcmp(a, "--virtio-fs") == 0 || strcmp(a, "--share") == 0 ||
                 strcmp(a, "--9p") == 0 || strcmp(a, "--fsdev") == 0 || strcmp(a, "--gdb") == 0 ||
                 strcmp(a, "--vnc") == 0 || strcmp(a, "--display") == 0) {
            const char *v = NULL;
            if (inline_v != NULL) {
                v = inline_v;
            } else {
                if (i + 1 >= argc) { fprintf(stderr, "aerovm: missing value for %s\n", a); return false; }
                v = argv[++i];
            }
            if (strcmp(a, "--base") == 0) { if (!parse_u64(v, &o->base)) return false; o->base_explicit = true; }
            else if (strcmp(a, "--entry") == 0) { if (!parse_u64(v, &o->entry)) return false; o->entry_explicit = true; }
            else if (strcmp(a, "--ram") == 0) { if (!parse_u64(v, &o->ram_size)) return false; o->ram_explicit = true; }
            else if (strcmp(a, "--max-steps") == 0) {
                if (!parse_i64(v, &o->max_steps)) return false;
                o->max_steps_explicit = true;
            } else if (strcmp(a, "--uart") == 0) { if (!parse_u64(v, &o->uart_base)) return false; o->uart_explicit = true; }
            else if (strcmp(a, "--dtb") == 0) o->dtb_path = v;
            else if (strcmp(a, "--bootargs") == 0) o->bootargs = v;
            else if (strcmp(a, "--harts") == 0) {
                uint64_t hv = 0; if (!parse_u64(v, &hv) || hv < 1ULL || hv > 64ULL) return false;
                o->num_harts = (uint32_t)hv; o->harts_explicit = true;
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
                if (o->drive_count >= CLI_MAX_DRIVES) { fprintf(stderr, "aerovm: too many --drive\n"); return false; }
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
            else if (strcmp(a, "--pflash0") == 0 || strcmp(a, "--pflash-code") == 0) {
                o->pflash0_path = v;
                o->edk2_mode = true;
            } else if (strcmp(a, "--pflash1") == 0 || strcmp(a, "--pflash-vars") == 0) {
                o->pflash1_path = v;
                o->edk2_mode = true;
            } else if (strcmp(a, "--reset-vector") == 0) {
                if (!parse_u64(v, &o->entry)) return false;
                o->entry_explicit = true;
            } else if (strcmp(a, "--audio-out") == 0) o->audio_out_path = v;
            else if (strcmp(a, "--audio-in") == 0) o->audio_in_path = v;
            else if (strcmp(a, "--snapshot-save") == 0) o->snapshot_save_path = v;
            else if (strcmp(a, "--snapshot-load") == 0) o->snapshot_load_path = v;
            else if (strcmp(a, "--disk-info") == 0) o->disk_info_path = v;
            else if (strcmp(a, "--iso-list") == 0) o->iso_list_path = v;
            else if (strcmp(a, "--scsi-drive") == 0) {
                if (o->scsi_count >= CLI_MAX_SCSI_DRIVES) { fprintf(stderr, "aerovm: too many --scsi-drive\n"); return false; }
                o->scsi_paths[o->scsi_count++] = v;
            } else if (strcmp(a, "--virtio-pci-blk") == 0) {
                if (o->pci_blk_count >= CLI_MAX_PCI_BLKS) { fprintf(stderr, "aerovm: too many --virtio-pci-blk\n"); return false; }
                o->pci_blk_paths[o->pci_blk_count++] = v;
                o->pci_enabled = true;
            } else if (strcmp(a, "--fb") == 0) {
                int w = 0, h = 0;
                if (sscanf(v, "%dx%d", &w, &h) != 2 && sscanf(v, "%d*%d", &w, &h) != 2) {
                    fprintf(stderr, "aerovm: --fb expects WxH\n");
                    return false;
                }
                o->fb_enabled = true; o->fb_width = w; o->fb_height = h;
            } else if (strcmp(a, "--fb-base") == 0) {
                if (!parse_u64(v, &o->fb_base)) return false;
            } else if (strcmp(a, "--fb-out") == 0) o->fb_out = v;
            else if (strcmp(a, "--plugin") == 0) {
                /* Split optional PATH:ARGS (on Win32, skip drive letter C:\) */
                const char *colon = strchr((v[0] != '\0' && v[1] == ':') ? (v + 2) : v, ':');
                bool pok = false;
                if (colon != NULL) {
                    size_t pl = (size_t)(colon - v);
                    char *pp = (char *)malloc(pl + 1U);
                    if (pp == NULL) return false;
                    memcpy(pp, v, pl);
                    pp[pl] = '\0';
                    pok = aerovm_plugin_load(pp, colon + 1);
                    free(pp);
                } else {
                    pok = aerovm_plugin_load(v, "");
                }
                if (!pok) {
                    fprintf(stderr, "aerovm: failed to load plugin '%s'\n", v);
                    return false;
                }
            } else if (strcmp(a, "--plugin-dir") == 0) {
                (void)aerovm_plugin_load_dir(v);
            } else if (strcmp(a, "--jit-disable-pass") == 0) {
                if (!aerovm_jit_opt_pass_set_enabled(v, false)) {
                    fprintf(stderr, "aerovm: unknown JIT pass in '%s'\n", v);
                    return false;
                }
            } else if (strcmp(a, "--jit-enable-pass") == 0) {
                if (!aerovm_jit_opt_pass_set_enabled(v, true)) {
                    fprintf(stderr, "aerovm: unknown JIT pass in '%s'\n", v);
                    return false;
                }
            } else if (strcmp(a, "--jit-only-passes") == 0) {
                if (!aerovm_jit_opt_pass_set_only_csv(v)) {
                    fprintf(stderr, "aerovm: unknown JIT pass in '%s'\n", v);
                    return false;
                }
            } else if (strcmp(a, "--jit-disable-idiom") == 0) {
                if (!aerovm_jit_idiom_set_enabled(v, false)) {
                    fprintf(stderr, "aerovm: unknown JIT idiom in '%s'\n", v);
                    return false;
                }
            } else if (strcmp(a, "--jit-enable-idiom") == 0) {
                if (!aerovm_jit_idiom_set_enabled(v, true)) {
                    fprintf(stderr, "aerovm: unknown JIT idiom in '%s'\n", v);
                    return false;
                }
            } else if (strcmp(a, "--jit-backend") == 0) {
                if (strcmp(v, "help") == 0 || strcmp(v, "list") == 0) {
                    cli_print_jit_backends(stdout);
                    exit(0);
                }
                if (!aerovm_select_jit_backend(v)) {
                    fprintf(stderr, "aerovm: unknown or failed JIT backend '%s'\n", v);
                    return false;
                }
            } else if (strcmp(a, "--board-file") == 0) {
                const char *bname = NULL;
                if (!aerovm_load_board_file(v, &bname) || bname == NULL) {
                    fprintf(stderr, "aerovm: failed to load board manifest '%s'\n", v);
                    return false;
                }
                if (o->machine_name == NULL) o->machine_name = bname;
            } else if (strcmp(a, "--board-dtb") == 0) {
                o->board_dtb_path = v;
            } else if (strcmp(a, "--sbi-impl-id") == 0) {
                if (!parse_u64(v, &o->sbi_impl_id)) return false;
                o->sbi_id_set = true;
            } else if (strcmp(a, "--machine") == 0 || strcmp(a, "-M") == 0) {
                if (strcmp(v, "help") == 0 || strcmp(v, "?") == 0) { cli_print_machines(stdout); exit(0); }
                size_t vl = strlen(v);
                if (vl >= 4U && strcasecmp(v + vl - 4U, ".dtb") == 0) {
                    o->board_dtb_path = v;
                } else {
                    o->machine_name = v;
                }
            } else if (strcmp(a, "--arch") == 0) {
                if (!aerovm_parse_arch(v, &o->arch)) {
                    fprintf(stderr, "aerovm: unknown --arch '%s' (expected riscv64 or loongarch64)\n", v);
                    return false;
                }
                o->arch_explicit = true;
            } else if (strcmp(a, "--cpu") == 0) {
                if (strcmp(v, "help") == 0 || strcmp(v, "?") == 0) { cli_print_cpus(stdout); exit(0); }
                o->cpu_profile = v;
            } else if (strcmp(a, "--sram") == 0 || strcmp(a, "--rom") == 0) {
                if (o->aux_mem_count >= CLI_MAX_AUX_MEM) {
                    fprintf(stderr, "aerovm: too many --sram/--rom regions\n");
                    return false;
                }
                uint64_t mb = 0ULL, ms = 0ULL;
                if (!cli_parse_mem_pair(v, &mb, &ms)) {
                    fprintf(stderr, "aerovm: %s expects BASE:SIZE (4K-aligned)\n", a);
                    return false;
                }
                o->aux_mem_base[o->aux_mem_count] = mb;
                o->aux_mem_size[o->aux_mem_count] = ms;
                o->aux_mem_ro[o->aux_mem_count] = (strcmp(a, "--rom") == 0);
                o->aux_mem_count++;
            } else if (strcmp(a, "--hostfwd") == 0 || strcmp(a, "--net-fwd") == 0) {
                if (o->hostfwd_count >= CLI_MAX_HOSTFWD) { fprintf(stderr, "aerovm: too many --hostfwd\n"); return false; }
                o->hostfwd_specs[o->hostfwd_count++] = v;
                o->virtio_net = true;
            } else if (strcmp(a, "--net-tap") == 0) {
                o->net_tap_ifname = v;
                o->virtio_net = true;
            } else if (strcmp(a, "--virtio-fs") == 0 || strcmp(a, "--share") == 0) {
                if (o->vfs_count >= CLI_MAX_FS_SHARES) { fprintf(stderr, "aerovm: too many --virtio-fs\n"); return false; }
                if (!cli_parse_share_spec(v, "hostshare", o->vfs_count,
                                          &o->vfs_dirs[o->vfs_count], &o->vfs_tags[o->vfs_count], &o->vfs_ro[o->vfs_count])) {
                    fprintf(stderr, "aerovm: invalid --virtio-fs '%s' (expected DIR[:TAG][,ro])\n", v);
                    return false;
                }
                o->vfs_count++;
            } else if (strcmp(a, "--9p") == 0 || strcmp(a, "--fsdev") == 0) {
                if (o->p9_count >= CLI_MAX_FS_SHARES) { fprintf(stderr, "aerovm: too many --9p\n"); return false; }
                if (!cli_parse_share_spec(v, "host9p", o->p9_count,
                                          &o->p9_dirs[o->p9_count], &o->p9_tags[o->p9_count], &o->p9_ro[o->p9_count])) {
                    fprintf(stderr, "aerovm: invalid --9p '%s' (expected DIR[:TAG][,ro])\n", v);
                    return false;
                }
                o->p9_count++;
            } else if (strcmp(a, "--gdb") == 0) {
                if (!cli_parse_gdb_spec(v, o->gdb_host, sizeof(o->gdb_host), &o->gdb_port)) {
                    fprintf(stderr, "aerovm: invalid --gdb '%s' (expected [HOST:]PORT)\n", v);
                    return false;
                }
                o->gdb_enabled = true;
            } else if (strcmp(a, "--vnc") == 0) {
                o->vnc_spec = v;
            } else if (strcmp(a, "--display") == 0) {
                if (strcmp(v, "sdl") == 0 || strcmp(v, "sdl2") == 0) o->sdl_display = true;
                else if (strcmp(v, "none") == 0 || strcmp(v, "headless") == 0) o->sdl_display = false;
                else { fprintf(stderr, "aerovm: unknown --display '%s' (expected sdl or none)\n", v); return false; }
            }
        } else if (a[0] == '-' && a[1] != '\0') {
            fprintf(stderr, "aerovm: unknown option %s\n", a);
            return false;
        } else if (o->path == NULL) {
            o->path = a;
        } else {
            fprintf(stderr, "aerovm: unexpected argument %s\n", a);
            return false;
        }
    }
    if (o->board_dtb_path != NULL) {
        o->board_dtb_blob = read_file(o->board_dtb_path, &o->board_dtb_len);
        if (o->board_dtb_blob == NULL ||
            !aerovm_fdt_inspect_dtb(o->board_dtb_blob, o->board_dtb_len, &o->dtb_board)) {
            fprintf(stderr, "aerovm: failed to inspect FDT board '%s'\n", o->board_dtb_path);
            return false;
        }
        o->has_dtb_board = true;
        if (!o->base_explicit) o->base = o->dtb_board.ram_base;
        if (!o->ram_explicit) o->ram_size = o->dtb_board.ram_size;
        if (!o->harts_explicit) o->num_harts = o->dtb_board.num_harts;
        if (!o->uart_explicit && o->dtb_board.uart_base != 0ULL) o->uart_base = o->dtb_board.uart_base;
        if (o->bootargs == NULL && o->dtb_board.bootargs[0] != '\0') o->bootargs = o->dtb_board.bootargs;
        if (!o->entry_explicit && o->dtb_board.reset_vector != o->dtb_board.ram_base &&
            !o->linux_mode && !o->edk2_mode) {
            o->entry = o->dtb_board.reset_vector;
        }
        if ((o->dtb_board.features & AEROVM_BOARD_FEAT_RTC) != 0U) o->with_rtc = true;
        if ((o->dtb_board.features & AEROVM_BOARD_FEAT_FWCFG) != 0U) o->with_fwcfg = true;
        if ((o->dtb_board.features & AEROVM_BOARD_FEAT_DMA) != 0U) o->dma_enabled = true;
        if ((o->dtb_board.features & AEROVM_BOARD_FEAT_PCI) != 0U) o->pci_enabled = true;
    } else if (o->machine_name != NULL) {
        const aerovm_board_desc_t *bd = aerovm_board_find(o->machine_name);
        if (bd == NULL) {
            fprintf(stderr, "aerovm: unknown board '%s' (use --list-machines)\n", o->machine_name);
            return false;
        }
        if (!o->arch_explicit) o->arch = bd->arch;
        if (!o->base_explicit) o->base = bd->ram_base;
        if (!o->ram_explicit) o->ram_size = bd->default_ram_size;
        if (!o->harts_explicit) o->num_harts = bd->default_harts;
        if (!o->uart_explicit) o->uart_base = bd->uart_base;
        if (!o->entry_explicit && bd->reset_vector != bd->ram_base && !o->linux_mode && !o->edk2_mode) {
            o->entry = bd->reset_vector;
        }
        if ((bd->features & AEROVM_BOARD_FEAT_RTC) != 0U) o->with_rtc = true;
        if ((bd->features & AEROVM_BOARD_FEAT_FWCFG) != 0U) o->with_fwcfg = true;
        if ((bd->features & AEROVM_BOARD_FEAT_DMA) != 0U) o->dma_enabled = true;
        if ((bd->features & AEROVM_BOARD_FEAT_PCI) != 0U) o->pci_enabled = true;
    }
    if (o->edk2_mode) {
        o->linux_mode = false;
        if (!o->ram_explicit) o->ram_size = CLI_LINUX_RAM;
        if (!o->max_steps_explicit) o->max_steps = 2000000000LL;
        if (!o->wfi_wait_set) o->wfi_wait = true;
        if (!o->entry_explicit) o->entry = AEROVM_PFLASH0_BASE_ADDR;
        if (!o->with_rtc) o->with_rtc = true;
        if (!o->with_fwcfg) o->with_fwcfg = true;
        if (o->pflash_path != NULL) {
            fprintf(stderr, "aerovm: --pflash cannot be combined with EDK II dual-slot options\n");
            return false;
        }
        if (o->pflash0_path == NULL) {
            fprintf(stderr, "aerovm: EDK II boot requires --pflash0 PATH\n");
            return false;
        }
        if (o->ram_size < (64ULL * 1024ULL * 1024ULL)) {
            fprintf(stderr, "aerovm: EDK II boot requires at least 64 MiB RAM\n");
            return false;
        }
        if (o->iso_path != NULL) {
            if (o->drive_count >= CLI_MAX_DRIVES) {
                fprintf(stderr, "aerovm: too many boot drives\n");
                return false;
            }
            o->drive_paths[o->drive_count] = o->iso_path;
            o->drive_ro[o->drive_count] = true;
            o->drive_count++;
            o->iso_path = NULL;
        }
    } else if (o->linux_mode) {
        if (!o->ram_explicit) o->ram_size = CLI_LINUX_RAM;
        if (!o->max_steps_explicit) o->max_steps = 2000000000LL;
        if (!o->wfi_wait_set) o->wfi_wait = true;
        if (o->clint_ticks == 256 && !o->clint_ticks_explicit) o->clint_ticks = 128;
    } else if (!o->wfi_wait_set) {
        o->wfi_wait = false;
    }
    if (!o->interactive_set) {
#if !defined(_WIN32)
        o->interactive = isatty(STDIN_FILENO) && isatty(STDOUT_FILENO) &&
                         (o->linux_mode || o->edk2_mode);
#else
        o->interactive = false;
#endif
    }
    if (o->interactive) {
        if (!o->wfi_wait_set) o->wfi_wait = true;
        if (!o->wallclock_set && !o->clint_ticks_explicit) o->wallclock = true;
    }
    if (o->clint_ticks_explicit) o->wallclock = false;
    else if (!o->wallclock_set) o->wallclock = o->edk2_mode || o->interactive || (o->num_harts > 1U);
    if (o->path == NULL && o->dtb_path == NULL && !o->linux_mode && !o->edk2_mode &&
        o->disk_info_path == NULL && o->iso_list_path == NULL && o->snapshot_load_path == NULL) {
        fprintf(stderr, "aerovm: missing input file\n");
        return false;
    }
    if (o->linux_mode && o->iso_path == NULL && o->kernel_path == NULL) {
        fprintf(stderr, "aerovm: Linux boot requires --iso or --kernel\n");
        return false;
    }
#if !defined(AEROVM_MINIMAL)
    if (o->vnc_spec != NULL || o->sdl_display) {
        if (!o->fb_enabled && !o->virtio_gpu) {
            o->fb_enabled = true;
            o->fb_width = 1024;
            o->fb_height = 768;
            o->virtio_gpu = true;
        }
        o->virtio_input = true;
        if (o->sdl_display) o->virtio_sound = true;
        if (!o->wfi_wait_set && (o->linux_mode || o->edk2_mode)) o->wfi_wait = true;
        if (!o->wallclock_set && !o->clint_ticks_explicit && (o->linux_mode || o->edk2_mode)) o->wallclock = true;
    }
#endif
    if ((o->hostfwd_count > 0 || o->net_tap_ifname != NULL) && (o->linux_mode || o->edk2_mode)) {
        if (!o->wfi_wait_set) o->wfi_wait = true;
        if (!o->wallclock_set && !o->clint_ticks_explicit) o->wallclock = true;
    }
#if defined(AEROVM_MINIMAL)
    if (o->fb_enabled || o->fb_out != NULL || o->virtio_gpu || o->virtio_input ||
        o->virtio_sound || o->virtio_scsi || o->scsi_count > 0 || o->virtio_ipc ||
        o->virtio_gfx || o->pci_enabled || o->pci_blk_count > 0 || o->bochs_display ||
        o->xhci || o->ac97 || o->hda || o->sb16 || o->vnc_spec != NULL || o->sdl_display ||
        o->audio_out_path != NULL || o->audio_in_path != NULL) {
        fprintf(stderr,
                "aerovm: GUI/audio/PCI/OC peripheral option is disabled in this "
                "headless server VMM build (-DAEROVM_MINIMAL); use the full aerovm binary.\n");
        return false;
    }
#endif
    return true;
}

static void print_regs(const aerovm_machine_t *m) {
    for (unsigned i = 0; i < 32U; ++i) {
        fprintf(stderr, "x%-2u=%016" PRIx64 "%c", i, aerovm_get_reg(m, 0, i),
                (i % 4U == 3U || i == 31U) ? '\n' : ' ');
    }
    fprintf(stderr, "pc =%016" PRIx64 "\n", aerovm_get_pc(m, 0));
}

static uint32_t cli_effective_fdt_flags(const cli_opts_t *o) {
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

static bool write_dtb_file(const cli_opts_t *opts) {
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

static void cli_uart_tx(void *user, uint8_t ch) {
    (void)user;
    fputc((int)ch, stdout);
    if (ch == '\n' || ch == '\r') fflush(stdout);
}

#if !defined(AEROVM_MINIMAL)
static bool write_fb_ppm(const char *path, aerovm_framebuffer_t *fb) {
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


typedef struct cli_audio_state {
    FILE *out;
    uint8_t *in_buf;
    size_t in_len, in_pos;
    aerovm_sdl_frontend_t *sdl;
} cli_audio_state_t;
static bool cli_audio_closed(void *u) { (void)u; return false; }
static bool cli_audio_write(void *u, const void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    cli_audio_state_t *a = (cli_audio_state_t *)u; (void)rate; (void)ch;
    if (a->out && bytes > 0) fwrite(pcm, 1, bytes, a->out);
    if (a->sdl && bytes > 0) (void)aerovm_sdl_frontend_write_audio(a->sdl, pcm, bytes);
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
#endif /* !AEROVM_MINIMAL */
static void cli_console_tx(void *user, const uint8_t *data, size_t len) { (void)user; if (data && len) fwrite(data, 1, len, stdout); }
static bool cli_path_ends(const char *path, const char *suffix) {
    if (!path || !suffix) return false;
    size_t pl = strlen(path), sl = strlen(suffix);
    return pl >= sl && strcasecmp(path + pl - sl, suffix) == 0;
}

static bool cli_read_image_maybe_gzip(const char *path, uint8_t **out_data, size_t *out_len, bool *out_was_gz) {
    if (out_data != NULL) *out_data = NULL;
    if (out_len != NULL) *out_len = 0U;
    if (out_was_gz != NULL) *out_was_gz = false;
    if (path == NULL) return false;
    size_t raw_len = 0U;
    uint8_t *raw = read_file(path, &raw_len);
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

static bool cli_pflash_load_file(aerovm_pflash_t *pf, const char *path, uint32_t ff_region_end) {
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

static bool cli_pflash_save_file(const aerovm_pflash_t *pf, const char *path) {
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

static uint32_t cli_edk2_fdt_flags(const cli_opts_t *o) {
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

#if !defined(_WIN32)
static volatile sig_atomic_t g_cli_signal_stop = 0;
static volatile sig_atomic_t g_cli_termios_active = 0;
static struct termios g_cli_saved_termios;

static void cli_signal_handler(int sig) {
    (void)sig;
    g_cli_signal_stop = 1;
}

static void cli_restore_terminal_atexit(void) {
    if (g_cli_termios_active) {
        (void)tcsetattr(STDIN_FILENO, TCSANOW, &g_cli_saved_termios);
        g_cli_termios_active = 0;
    }
}

typedef struct cli_console_io {
    aerovm_control_t *ctl;
    pthread_t thread;
    int wake_pipe[2];
    volatile int stop;
    bool started;
    bool termios_saved;
} cli_console_io_t;

static void cli_io_inject_all(cli_console_io_t *io, const uint8_t *data, size_t len) {
    size_t off = 0U;
    while (off < len && __atomic_load_n(&io->stop, __ATOMIC_RELAXED) == 0) {
        size_t n = aerovm_control_inject_input(io->ctl, data + off, len - off);
        if (n == 0U) {
            struct timespec ts = {0, 1000000L};
            (void)nanosleep(&ts, NULL);
            continue;
        }
        off += n;
    }
}

static void *cli_console_io_main(void *arg) {
    cli_console_io_t *io = (cli_console_io_t *)arg;
    struct pollfd pfds[2];
    pfds[0].fd = STDIN_FILENO;
    pfds[0].events = POLLIN;
    pfds[0].revents = 0;
    if (io->wake_pipe[0] < 0) return NULL;
    pfds[1].fd = io->wake_pipe[0];
    pfds[1].events = POLLIN;
    pfds[1].revents = 0;
    uint8_t buf[512];
    while (__atomic_load_n(&io->stop, __ATOMIC_ACQUIRE) == 0) {
        if (g_cli_signal_stop) {
            aerovm_control_request_stop(io->ctl);
            __atomic_store_n(&io->stop, 1, __ATOMIC_RELEASE);
            break;
        }
        pfds[0].revents = 0;
        pfds[1].revents = 0;
        int pr = poll(pfds, 2, -1);
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (pfds[1].revents != 0) break;
        if (pfds[0].fd >= 0 && (pfds[0].revents & (POLLIN | POLLHUP)) != 0) {
            ssize_t n = read(pfds[0].fd, buf, sizeof(buf));
            if (n > 0) {
                size_t start = 0U;
                bool quit = false;
                for (ssize_t i = 0; i < n; ++i) {
                    if (buf[i] == 0x1DU) { /* Ctrl-] exits interactive console */
                        if ((size_t)i > start) cli_io_inject_all(io, buf + start, (size_t)i - start);
                        quit = true;
                        break;
                    }
                }
                if (quit) {
                    aerovm_control_request_stop(io->ctl);
                    __atomic_store_n(&io->stop, 1, __ATOMIC_RELEASE);
                    break;
                }
                if (!quit) cli_io_inject_all(io, buf, (size_t)n);
            } else if (n == 0) {
                pfds[0].fd = -1; /* stdin EOF: keep VM running until guest exits or host stops */
            } else if (errno != EINTR && errno != EAGAIN) {
                pfds[0].fd = -1;
            }
        } else if (pfds[0].fd >= 0 && (pfds[0].revents & (POLLERR | POLLNVAL)) != 0) {
            pfds[0].fd = -1;
        }
    }
    return NULL;
}

static bool cli_console_io_start(cli_console_io_t *io, aerovm_control_t *ctl) {
    memset(io, 0, sizeof(*io));
    io->ctl = ctl;
    io->wake_pipe[0] = -1;
    io->wake_pipe[1] = -1;
    io->stop = 0;
    if (pipe(io->wake_pipe) != 0) {
        io->wake_pipe[0] = -1;
        io->wake_pipe[1] = -1;
        return false;
    }
    if (isatty(STDIN_FILENO)) {
        if (tcgetattr(STDIN_FILENO, &g_cli_saved_termios) == 0) {
            struct termios raw = g_cli_saved_termios;
            raw.c_iflag &= (tcflag_t)~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
            raw.c_oflag &= (tcflag_t)~OPOST;
            raw.c_lflag &= (tcflag_t)~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
            raw.c_cflag &= (tcflag_t)~(CSIZE | PARENB);
            raw.c_cflag |= CS8;
            raw.c_cc[VMIN] = 1;
            raw.c_cc[VTIME] = 0;
            if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
                g_cli_termios_active = 1;
                io->termios_saved = true;
                atexit(cli_restore_terminal_atexit);
            }
        }
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = cli_signal_handler;
    sigemptyset(&sa.sa_mask);
    (void)sigaction(SIGINT, &sa, NULL);
    (void)sigaction(SIGTERM, &sa, NULL);
    (void)sigaction(SIGHUP, &sa, NULL);
    if (pthread_create(&io->thread, NULL, cli_console_io_main, io) != 0) {
        if (io->termios_saved) cli_restore_terminal_atexit();
        close(io->wake_pipe[0]);
        close(io->wake_pipe[1]);
        io->wake_pipe[0] = -1;
        io->wake_pipe[1] = -1;
        return false;
    }
    io->started = true;
    return true;
}

static void cli_console_io_stop(cli_console_io_t *io) {
    if (io == NULL) return;
    __atomic_store_n(&io->stop, 1, __ATOMIC_RELEASE);
    if (io->wake_pipe[1] >= 0) {
        uint8_t b = 1U;
        ssize_t wr = write(io->wake_pipe[1], &b, 1U);
        (void)wr;
    }
    if (io->started) {
        (void)pthread_join(io->thread, NULL);
        io->started = false;
    }
    if (io->wake_pipe[0] >= 0) { close(io->wake_pipe[0]); io->wake_pipe[0] = -1; }
    if (io->wake_pipe[1] >= 0) { close(io->wake_pipe[1]); io->wake_pipe[1] = -1; }
    if (io->termios_saved || g_cli_termios_active) cli_restore_terminal_atexit();
}
#endif

typedef struct cli_host_poll_ctx {
#if !defined(AEROVM_MINIMAL)
    aerovm_vnc_server_t *vnc;
    aerovm_sdl_frontend_t *sdl;
#endif
    int dummy;
} cli_host_poll_ctx_t;

static void cli_host_poll_cb(void *user) {
    cli_host_poll_ctx_t *hp = (cli_host_poll_ctx_t *)user;
    if (!hp) return;
#if !defined(AEROVM_MINIMAL)
    if (hp->vnc) aerovm_vnc_server_poll(hp->vnc);
    if (hp->sdl) aerovm_sdl_frontend_poll(hp->sdl);
#endif
}

int main(int argc, char **argv) {
    cli_opts_t opts;
    if (!parse_args(argc, argv, &opts)) { usage(stderr, argv[0]); return 2; }
    if (opts.disk_info_path != NULL) {
        aerovm_disk_image_info_t info;
        if (!aerovm_disk_image_probe(opts.disk_info_path, &info)) {
            fprintf(stderr, "aerovm: unsupported disk image %s\n", opts.disk_info_path);
            return 2;
        }
        printf("format=%s size=%" PRIu64 " exact=%d read_only=%d\n",
               aerovm_disk_image_format_name(info.format), info.virtual_size_bytes,
               info.exact_size ? 1 : 0, info.read_only ? 1 : 0);
        return 0;
    }
    if (opts.iso_list_path != NULL) {
        aerovm_iso_entry_t entries[256];
        int n = aerovm_iso9660_list(opts.iso_list_path, "/", entries, 256);
        if (n < 0) { fprintf(stderr, "aerovm: cannot list ISO %s\n", opts.iso_list_path); return 2; }
        for (int i = 0; i < n; ++i) {
            printf("%c %s %u\n", entries[i].is_dir ? 'd' : '-', entries[i].name, entries[i].size);
        }
        return 0;
    }
    if (opts.dtb_path != NULL && !write_dtb_file(&opts)) return 2;
    if (opts.path == NULL && !opts.linux_mode && !opts.edk2_mode && opts.snapshot_load_path == NULL) return 0;

    uint8_t *kernel = NULL, *initrd = NULL;
    size_t kernel_len = 0, initrd_len = 0;
    uint8_t *file = NULL;
    size_t file_len = 0;
    cli_elf_seg_t segs[CLI_MAX_ELF_PHDRS];
    uint32_t seg_count = 0;
    uint64_t elf_entry = 0, min_addr = 0, max_addr = 0;
    bool use_elf = false;

    if (opts.snapshot_load_path == NULL && !opts.edk2_mode) {
    if (opts.linux_mode) {
        if (opts.kernel_path != NULL) {
            kernel = read_file(opts.kernel_path, &kernel_len);
        } else {
            kernel = aerovm_iso9660_read_file(opts.iso_path, "/boot/Image", &kernel_len);
            if (kernel == NULL) {
                kernel = aerovm_iso9660_read_file(opts.iso_path, "/boot/Image.gz", &kernel_len);
            }
            if (kernel == NULL) {
                fprintf(stderr, "aerovm: could not extract /boot/Image from %s\n", opts.iso_path);
            }
        }
        if (kernel == NULL) return 2;
        if (kernel_len >= 0x28U && kernel[0] == 'M' && kernel[1] == 'Z' &&
            memcmp(kernel + 4, "zimg", 4) == 0 && memcmp(kernel + 0x18, "gzip", 4) == 0) {
            uint32_t pay_off = (uint32_t)kernel[8] | ((uint32_t)kernel[9] << 8) |
                               ((uint32_t)kernel[10] << 16) | ((uint32_t)kernel[11] << 24);
            uint32_t pay_len = (uint32_t)kernel[12] | ((uint32_t)kernel[13] << 8) |
                               ((uint32_t)kernel[14] << 16) | ((uint32_t)kernel[15] << 24);
            if (pay_off < kernel_len && pay_len > 0U && pay_len <= kernel_len - pay_off) {
                size_t dec_len = 0U;
                uint8_t *dec = aerovm_gzip_decompress(kernel + pay_off, pay_len, &dec_len);
                if (dec != NULL && dec_len >= 64U) {
                    free(kernel);
                    kernel = dec;
                    kernel_len = dec_len;
                } else {
                    free(dec);
                }
            }
        }
        bool is_la64_k = false;
        if (kernel_len >= 64U && kernel[0] == 0x7fU && kernel[1] == 'E' && kernel[2] == 'L' && kernel[3] == 'F') {
            uint16_t em = (uint16_t)kernel[18] | ((uint16_t)kernel[19] << 8);
            if (em == 258U) is_la64_k = true;
        } else if (kernel_len >= 0x48U && kernel[0] == 'M' && kernel[1] == 'Z') {
            uint32_t pe_off = (uint32_t)kernel[0x3C] | ((uint32_t)kernel[0x3D] << 8) |
                              ((uint32_t)kernel[0x3E] << 16) | ((uint32_t)kernel[0x3F] << 24);
            if (pe_off <= kernel_len - 8U && memcmp(kernel + pe_off, "PE\0\0", 4) == 0) {
                uint16_t mach = (uint16_t)kernel[pe_off + 4U] | ((uint16_t)kernel[pe_off + 5U] << 8);
                if (mach == 0x6264U) is_la64_k = true;
            }
        }
        if (is_la64_k) {
            if (!opts.arch_explicit) opts.arch = AEROVM_ARCH_LOONGARCH64;
            if (opts.machine_name == NULL && !opts.has_dtb_board) {
                opts.machine_name = "loongarch-virt";
                if (!opts.base_explicit) opts.base = 0x00000000ULL;
            }
        }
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
            aerovm_arch_t elf_arch = AEROVM_ARCH_RISCV64;
            if (!parse_elf64(file, file_len, &elf_entry, segs, &seg_count, &min_addr, &max_addr, &elf_arch)) {
                free(file); return 2;
            }
            if (!opts.arch_explicit) {
                opts.arch = elf_arch;
                if (elf_arch == AEROVM_ARCH_LOONGARCH64 && opts.machine_name == NULL) {
                    opts.machine_name = "loongarch-virt";
                }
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
            const aerovm_board_desc_t *rbd = opts.machine_name ? aerovm_board_find(opts.machine_name) : NULL;
            uint64_t rst_vec = opts.has_dtb_board ? opts.dtb_board.reset_vector
                                                  : (rbd != NULL ? rbd->reset_vector : opts.base);
            uint64_t rbase_vec = opts.has_dtb_board ? opts.dtb_board.ram_base
                                                    : (rbd != NULL ? rbd->ram_base : opts.base);
            uint64_t raw_load = (!opts.base_explicit && rst_vec != rbase_vec) ? rst_vec : opts.base;
            if (!opts.entry_explicit) opts.entry = raw_load;
            if (raw_load == opts.base && opts.ram_size < file_len) {
                uint64_t needed = ((uint64_t)file_len + 0xFFFULL) & ~0xFFFULL;
                opts.ram_size = needed;
            }
        }
    }
    }

    uint64_t primary_ram_size = opts.ram_size;
    if (opts.arch == AEROVM_ARCH_LOONGARCH64 && opts.base < 0x10000000ULL &&
        opts.base + opts.ram_size > 0x10000000ULL) {
        /* Cap low-base LA64 primary DDR below the 0x10000000 SoC/VirtIO MMIO aperture */
        primary_ram_size = 0x10000000ULL - opts.base;
    }
    aerovm_machine_t *m = aerovm_create_arch(opts.arch, opts.base, primary_ram_size, opts.num_harts);
    if (m == NULL) {
        fprintf(stderr, "aerovm: failed to allocate guest RAM (base=%016" PRIx64 " size=%" PRIu64 ")\n",
                opts.base, opts.ram_size);
        free(file); free(kernel); free(initrd);
        return 2;
    }
    if (opts.sbi_id_set) { aerovm_set_sbi_identity(m, opts.sbi_impl_id, 0ULL); }
    aerovm_set_jit_enabled(m, opts.jit);
    const aerovm_board_desc_t *active_board = aerovm_board_find(opts.machine_name ? opts.machine_name : "virt");
    uint32_t board_features = active_board ? active_board->features : (AEROVM_BOARD_FEAT_PLIC | AEROVM_BOARD_FEAT_CLINT | AEROVM_BOARD_FEAT_UART | AEROVM_BOARD_FEAT_SYSCON);
    uint64_t board_reset_vec = active_board ? active_board->reset_vector : opts.base;
    uint64_t board_ram_base = active_board ? active_board->ram_base : opts.base;
    if (opts.has_dtb_board) {
        board_features = opts.dtb_board.features;
        board_reset_vec = opts.dtb_board.reset_vector;
        board_ram_base = opts.dtb_board.ram_base;
        if (!aerovm_machine_apply_dtb_topology(m, &opts.dtb_board, opts.cpu_profile)) {
            fprintf(stderr, "aerovm: failed to apply FDT board/CPU configuration\n");
            free(file); free(kernel); free(initrd);
            aerovm_destroy(m);
            return 2;
        }
    } else if (active_board == NULL || !aerovm_board_apply_machine(active_board, m, opts.cpu_profile)) {
        fprintf(stderr, "aerovm: failed to apply board/CPU configuration\n");
        free(file); free(kernel); free(initrd);
        aerovm_destroy(m);
        return 2;
    }
    for (int i = 0; i < opts.aux_mem_count; ++i) {
        if (!aerovm_machine_add_memory_region(m, opts.aux_mem_base[i], opts.aux_mem_size[i],
                                               opts.aux_mem_ro[i], opts.aux_mem_ro[i] ? "cli-rom" : "cli-sram")) {
            fprintf(stderr, "aerovm: failed to add auxiliary memory region 0x%" PRIx64 ":0x%" PRIx64 "\n",
                    opts.aux_mem_base[i], opts.aux_mem_size[i]);
            free(file); free(kernel); free(initrd);
            aerovm_destroy(m);
            return 2;
        }
    }

    if (!opts.linux_mode && !opts.edk2_mode && opts.snapshot_load_path == NULL) {
        bool load_ok = true;
        if (use_elf) {
            for (uint32_t i = 0U; i < seg_count && load_ok; ++i) {
                uint64_t target = segs[i].paddr != 0ULL ? segs[i].paddr : segs[i].vaddr;
                if (segs[i].filesz > 0U &&
                    !aerovm_ram_write(m, target, file + segs[i].offset, (size_t)segs[i].filesz)) {
                    fprintf(stderr, "aerovm: PT_LOAD segment %u lies outside guest RAM\n", i);
                    load_ok = false; break;
                }
                if (segs[i].memsz > segs[i].filesz) {
                    uint64_t bss_addr = target + segs[i].filesz;
                    uint64_t bss_len = segs[i].memsz - segs[i].filesz;
                    if (bss_len > SIZE_MAX || !aerovm_ram_zero(m, bss_addr, (size_t)bss_len)) {
                        fprintf(stderr, "aerovm: BSS for segment %u lies outside guest RAM\n", i);
                        load_ok = false; break;
                    }
                }
            }
        } else if (file_len > 0U && !aerovm_ram_write(m, (!opts.base_explicit && board_reset_vec != board_ram_base) ? board_reset_vec : opts.base, file, file_len)) {
            fprintf(stderr, "aerovm: binary does not fit in guest RAM\n");
            load_ok = false;
        }
        free(file);
        if (!load_ok) { aerovm_destroy(m); return 2; }
    }

    /* Build pure-C platform devices. */
    bool la64_low_ram = (aerovm_get_arch(m) == AEROVM_ARCH_LOONGARCH64) && (opts.base < 0x10000000ULL);
    aerovm_plic_t *plic = aerovm_plic_create((int)opts.num_harts);
    aerovm_liointc_t *liointc = la64_low_ram ? aerovm_liointc_create(plic, AEROVM_LIOINTC_BASE_ADDR) : NULL;
    aerovm_uart_t *uart = aerovm_uart_create(plic, AEROVM_UART_IRQ, opts.uart_base);
    aerovm_clint_dev_t *clint = aerovm_clint_dev_create(opts.num_harts);
    aerovm_syscon_t *syscon = aerovm_syscon_create();
    aerovm_rtc_t *rtc = NULL;
    aerovm_fwcfg_t *fwcfg = NULL;
    aerovm_framebuffer_t *fb = NULL;
    aerovm_virtio_block_t *blocks[CLI_MAX_DRIVES];
    aerovm_block_backend_t *backends[CLI_MAX_DRIVES];
    aerovm_pflash_t *pflash = NULL;
    aerovm_pflash_t *pflash0 = NULL;
    aerovm_pflash_t *pflash1 = NULL;
    aerovm_virtio_console_t *vcon = NULL;
    aerovm_virtio_net_t *vnet = NULL;
    aerovm_net_stack_t *net_stack = NULL;
    aerovm_net_backend_t *tap_backend = NULL;
    aerovm_virtio_fs_t *vfs_devs[CLI_MAX_FS_SHARES] = {0};
    aerovm_virtio_9p_t *p9_devs[CLI_MAX_FS_SHARES] = {0};
    aerovm_gdb_t *gdb_srv = NULL;
    aerovm_bochs_display_t *bochs = NULL;
    aerovm_soc_dma_t *dma_dev = NULL;
#if !defined(AEROVM_MINIMAL)
    aerovm_virtio_gpu_t *vgpu = NULL;
    aerovm_virtio_input_t *vinput_kbd = NULL, *vinput_ptr = NULL;
    aerovm_virtio_sound_t *vsnd = NULL;
    aerovm_virtio_scsi_t *vscsi = NULL;
    aerovm_block_backend_t *scsi_backends[CLI_MAX_SCSI_DRIVES];
    aerovm_ipc_bridge_t *ocb = NULL;
    aerovm_gfx_accel_t *gfx_accel = NULL;
    aerovm_gfx_channel_t *gfx_ch = NULL;
    aerovm_pci_bus_t *pci = NULL;
    aerovm_virtio_pci_block_t *pci_blks[CLI_MAX_PCI_BLKS];
    aerovm_block_backend_t *pci_backends[CLI_MAX_PCI_BLKS];
    aerovm_xhci_usb_t *xhci_dev = NULL;
    aerovm_pci_ac97_t *ac97_dev = NULL;
    aerovm_pci_hda_t *hda_dev = NULL;
    aerovm_sb16_t *sb16_dev = NULL;
    memset(scsi_backends, 0, sizeof(scsi_backends));
    memset(pci_blks, 0, sizeof(pci_blks));
    memset(pci_backends, 0, sizeof(pci_backends));
#endif
    memset(blocks, 0, sizeof(blocks));
    memset(backends, 0, sizeof(backends));
    if (plic == NULL || uart == NULL || clint == NULL || syscon == NULL) {
        fprintf(stderr, "aerovm: failed to create platform devices\n");
        return 2;
    }
    if (la64_low_ram) {
        aerovm_syscon_device(syscon)->base = AEROVM_LA64_SYSCON_BASE_ADDR;
    }
    aerovm_uart_set_tx_callback(uart, cli_uart_tx, NULL);
    aerovm_machine_add_device(m, aerovm_uart_device(uart));
    if (liointc != NULL) {
        aerovm_machine_add_device(m, aerovm_liointc_device(liointc));
    }
    if (!la64_low_ram) {
        aerovm_machine_add_device(m, aerovm_clint_dev_device(clint));
    }
    aerovm_machine_add_device(m, aerovm_syscon_device(syscon));
#if !defined(AEROVM_MINIMAL)
    if (opts.fb_enabled) {
        fb = aerovm_framebuffer_create(m, opts.fb_base, opts.fb_width, opts.fb_height, 0);
        if (fb == NULL) {
            fprintf(stderr, "aerovm: failed to create framebuffer\n");
            return 2;
        }
        aerovm_machine_add_device(m, aerovm_framebuffer_device(fb));
    }
#endif
    if (opts.with_rtc) {
        rtc = aerovm_rtc_create(plic, AEROVM_RTC_IRQ, NULL, NULL);
        if (rtc != NULL) {
            if (la64_low_ram) aerovm_rtc_device(rtc)->base = AEROVM_LA64_RTC_BASE_ADDR;
            aerovm_machine_add_device(m, aerovm_rtc_device(rtc));
        }
    }
    if (opts.with_fwcfg) {
        fwcfg = aerovm_fwcfg_create(m, 3000, !opts.fb_enabled, opts.num_harts);
        if (fwcfg != NULL) aerovm_machine_add_device(m, aerovm_fwcfg_device(fwcfg));
    }
    for (int i = 0; i < opts.drive_count; ++i) {
        aerovm_disk_image_format_t dfmt = AEROVM_DISK_IMG_UNKNOWN;
        backends[i] = aerovm_block_backend_open_image(opts.drive_paths[i], opts.drive_ro[i], &dfmt);
        if (backends[i] == NULL) {
            fprintf(stderr, "aerovm: cannot open block backend %s\n", opts.drive_paths[i]);
            return 2;
        }
        blocks[i] = aerovm_virtio_block_create(m, plic, i,
            AEROVM_VIRTIO_BLK_BASE_ADDR + (uint64_t)i * AEROVM_VIRTIO_BLK_STRIDE,
            AEROVM_VIRTIO_BLK_BASE_IRQ + i, backends[i]);
        if (blocks[i] == NULL) {
            fprintf(stderr, "aerovm: failed to create virtio-blk %d\n", i);
            return 2;
        }
        aerovm_machine_add_device(m, aerovm_virtio_block_device(blocks[i]));
    }

#if !defined(AEROVM_MINIMAL)
    cli_audio_state_t astate;
    memset(&astate, 0, sizeof(astate));
    if (opts.audio_out_path != NULL) {
        astate.out = fopen(opts.audio_out_path, "wb");
        if (astate.out == NULL) { fprintf(stderr, "aerovm: cannot open %s\n", opts.audio_out_path); return 2; }
    }
    if (opts.audio_in_path != NULL) {
        astate.in_buf = read_file(opts.audio_in_path, &astate.in_len);
        if (astate.in_buf == NULL) return 2;
    }
    aerovm_audio_host_t ahost;
    memset(&ahost, 0, sizeof(ahost));
    ahost.user = &astate;
    ahost.is_closed = cli_audio_closed;
    ahost.write_playback_le = cli_audio_write;
    ahost.read_capture_le = cli_audio_read;
    ahost.set_stream_active = cli_audio_active;
#endif

    if (opts.pflash_path != NULL) {
        bool was_gz = false;
        size_t plen = 0;
        uint8_t *pdata = NULL;
        if (!cli_read_image_maybe_gzip(opts.pflash_path, &pdata, &plen, &was_gz)) return 2;
        pflash = aerovm_pflash_create(m, 0, AEROVM_PFLASH0_BASE_ADDR, AEROVM_PFLASH_DEFAULT_SIZE, false, 0xFF);
        if (pflash == NULL || plen > aerovm_pflash_size(pflash) ||
            (plen > 0 && !aerovm_pflash_write_raw(pflash, 0, pdata, plen))) {
            fprintf(stderr, "aerovm: failed to load PFlash image %s\n", opts.pflash_path);
            free(pdata); return 2;
        }
        free(pdata);
        aerovm_pflash_clear_dirty(pflash);
        aerovm_machine_add_device(m, aerovm_pflash_device(pflash));
    }
    if (opts.edk2_mode) {
        if (opts.pflash0_path == NULL) {
            fprintf(stderr, "aerovm: EDK II mode requires --pflash0 PATH\n");
            return 2;
        }
        pflash0 = aerovm_pflash_create(m, 0, AEROVM_PFLASH0_BASE_ADDR, AEROVM_PFLASH_DEFAULT_SIZE, true, 0xFF);
        if (pflash0 == NULL || !cli_pflash_load_file(pflash0, opts.pflash0_path, 0x00800000U)) {
            fprintf(stderr, "aerovm: failed to load PFlash0 CODE %s\n", opts.pflash0_path);
            return 2;
        }
        pflash1 = aerovm_pflash_create(m, 1, AEROVM_PFLASH1_BASE_ADDR, AEROVM_PFLASH_DEFAULT_SIZE, false, 0xFF);
        if (pflash1 == NULL) {
            fprintf(stderr, "aerovm: failed to create PFlash1 VARS\n");
            return 2;
        }
        if (opts.pflash1_path != NULL &&
            !cli_pflash_load_file(pflash1, opts.pflash1_path, 0x000C0000U)) {
            fprintf(stderr, "aerovm: failed to load PFlash1 VARS %s\n", opts.pflash1_path);
            return 2;
        }
        aerovm_machine_add_device(m, aerovm_pflash_device(pflash0));
        aerovm_machine_add_device(m, aerovm_pflash_device(pflash1));
    }
    if (opts.virtio_console) {
        vcon = aerovm_virtio_console_create(m, plic, AEROVM_VIRTIO_CONSOLE_IRQ, AEROVM_VIRTIO_CONSOLE_BASE_ADDR, 80, 24);
        if (vcon == NULL) { fprintf(stderr, "aerovm: failed to create virtio-console\n"); return 2; }
        aerovm_virtio_console_set_tx_callback(vcon, cli_console_tx, NULL);
        aerovm_machine_add_device(m, aerovm_virtio_console_device(vcon));
    }
    if (opts.virtio_net) {
        static const uint8_t mac[6] = {0x52, 0x54, 0x00, 0x12, 0x34, 0x56};
        aerovm_net_backend_t *nbe = NULL;
        if (opts.net_tap_ifname != NULL) {
            char bound_if[32] = {0};
            tap_backend = aerovm_net_tap_create(opts.net_tap_ifname, bound_if, sizeof(bound_if));
            if (tap_backend == NULL) {
                fprintf(stderr, "aerovm: failed to open Linux TAP interface '%s' (/dev/net/tun)\n", opts.net_tap_ifname);
                return 2;
            }
            nbe = tap_backend;
        } else {
            net_stack = aerovm_net_stack_create(NULL, NULL);
            if (net_stack == NULL) { fprintf(stderr, "aerovm: failed to create user-mode network stack\n"); return 2; }
            aerovm_net_stack_config(net_stack, 0x0A00020FU, 0x0A000202U, 0xFFFFFF00U, 0x0A000202U);
            aerovm_net_stack_set_macs(net_stack, mac, NULL);
            (void)aerovm_net_stack_attach_host_network(net_stack);
            for (int i = 0; i < opts.hostfwd_count; ++i) {
                uint16_t bport = 0U;
                if (!aerovm_net_stack_parse_hostfwd(net_stack, opts.hostfwd_specs[i], &bport)) {
                    fprintf(stderr, "aerovm: failed to bind --hostfwd '%s'\n", opts.hostfwd_specs[i]);
                    return 2;
                }
            }
            nbe = aerovm_net_stack_backend(net_stack);
        }
        vnet = aerovm_virtio_net_create(m, plic, AEROVM_VIRTIO_NET_IRQ, AEROVM_VIRTIO_NET_BASE_ADDR, nbe, mac);
        if (vnet == NULL) { fprintf(stderr, "aerovm: failed to create virtio-net\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_virtio_net_device(vnet));
    }
    for (int i = 0; i < opts.vfs_count; ++i) {
        vfs_devs[i] = aerovm_virtio_fs_create(m, plic, AEROVM_VIRTIO_FS_BASE_IRQ + i,
            AEROVM_VIRTIO_FS_BASE_ADDR + (uint64_t)i * AEROVM_VIRTIO_FS_STRIDE,
            opts.vfs_dirs[i], opts.vfs_tags[i], opts.vfs_ro[i]);
        if (vfs_devs[i] == NULL) {
            fprintf(stderr, "aerovm: failed to share VirtIO-FS directory '%s'\n", opts.vfs_dirs[i]);
            return 2;
        }
        aerovm_machine_add_device(m, aerovm_virtio_fs_device(vfs_devs[i]));
    }
    for (int i = 0; i < opts.p9_count; ++i) {
        p9_devs[i] = aerovm_virtio_9p_create(m, plic, AEROVM_VIRTIO_9P_BASE_IRQ + i,
            AEROVM_VIRTIO_9P_BASE_ADDR + (uint64_t)i * AEROVM_VIRTIO_9P_STRIDE,
            opts.p9_dirs[i], opts.p9_tags[i], opts.p9_ro[i]);
        if (p9_devs[i] == NULL) {
            fprintf(stderr, "aerovm: failed to share VirtIO-9P directory '%s'\n", opts.p9_dirs[i]);
            return 2;
        }
        aerovm_machine_add_device(m, aerovm_virtio_9p_device(p9_devs[i]));
    }
#if !defined(AEROVM_MINIMAL)
    if (opts.virtio_gpu) {
        uint32_t gw = opts.fb_width > 0 ? (uint32_t)opts.fb_width : 1024U;
        uint32_t gh = opts.fb_height > 0 ? (uint32_t)opts.fb_height : 768U;
        vgpu = aerovm_virtio_gpu_create(m, plic, AEROVM_VIRTIO_GPU_IRQ, AEROVM_VIRTIO_GPU_BASE_ADDR, gw, gh);
        if (vgpu == NULL) { fprintf(stderr, "aerovm: failed to create virtio-gpu\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_virtio_gpu_device(vgpu));
    }
    if (opts.virtio_input) {
        vinput_kbd = aerovm_virtio_input_create(m, plic, AEROVM_VIRTIO_INPUT_KEYBOARD_IRQ,
                                                 AEROVM_VIRTIO_INPUT_KEYBOARD_BASE_ADDR, AEROVM_INPUT_KEYBOARD);
        vinput_ptr = aerovm_virtio_input_create(m, plic, AEROVM_VIRTIO_INPUT_POINTER_IRQ,
                                                 AEROVM_VIRTIO_INPUT_POINTER_BASE_ADDR, AEROVM_INPUT_POINTER_TABLET);
        if (vinput_kbd == NULL || vinput_ptr == NULL) { fprintf(stderr, "aerovm: failed to create virtio-input\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_virtio_input_device(vinput_kbd));
        aerovm_machine_add_device(m, aerovm_virtio_input_device(vinput_ptr));
    }
    if (opts.virtio_sound) {
        vsnd = aerovm_virtio_sound_create(m, plic, AEROVM_VIRTIO_SOUND_IRQ, AEROVM_VIRTIO_SOUND_BASE_ADDR, &ahost);
        if (vsnd == NULL) { fprintf(stderr, "aerovm: failed to create virtio-sound\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_virtio_sound_device(vsnd));
    }
    if (opts.virtio_scsi || opts.scsi_count > 0) {
        vscsi = aerovm_virtio_scsi_create(m, plic, AEROVM_VIRTIO_SCSI_IRQ, AEROVM_VIRTIO_SCSI_BASE_ADDR);
        if (vscsi == NULL) { fprintf(stderr, "aerovm: failed to create virtio-scsi\n"); return 2; }
        for (int i = 0; i < opts.scsi_count; ++i) {
            aerovm_disk_image_format_t sf = AEROVM_DISK_IMG_UNKNOWN;
            bool optical = cli_path_ends(opts.scsi_paths[i], ".iso");
            scsi_backends[i] = aerovm_block_backend_open_image(opts.scsi_paths[i], optical, &sf);
            if (scsi_backends[i] == NULL) {
                fprintf(stderr, "aerovm: cannot open SCSI image %s\n", opts.scsi_paths[i]);
                return 2;
            }
            aerovm_scsi_target_kind_t kind = optical ? AEROVM_SCSI_TARGET_OPTICAL : AEROVM_SCSI_TARGET_HDD;
            if (!aerovm_virtio_scsi_attach_target(vscsi, i, kind, scsi_backends[i],
                    optical ? "AeroVM DVD-ROM" : "AeroVM HDD", opts.scsi_paths[i], false, false)) {
                fprintf(stderr, "aerovm: failed to attach SCSI target %d\n", i);
                return 2;
            }
        }
        aerovm_machine_add_device(m, aerovm_virtio_scsi_device(vscsi));
    }
    if (opts.virtio_ipc) {
        ocb = aerovm_ipc_bridge_create(m, plic, AEROVM_IPC_BRIDGE_IRQ, AEROVM_IPC_BRIDGE_BASE_ADDR, NULL);
        if (ocb == NULL) { fprintf(stderr, "aerovm: failed to create OC bridge\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_ipc_bridge_device(ocb));
    }
    if (opts.virtio_gfx) {
        int gw = opts.fb_width > 0 ? opts.fb_width : 1024;
        int gh = opts.fb_height > 0 ? opts.fb_height : 768;
        gfx_accel = aerovm_gfx_accel_create(m, plic, AEROVM_GFX_ACCEL_IRQ, AEROVM_GFX_ACCEL_BASE_ADDR, gw, gh);
        if (gfx_accel == NULL) { fprintf(stderr, "aerovm: failed to create GfxAccel\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_gfx_accel_device(gfx_accel));
        gfx_ch = aerovm_gfx_channel_create(m, plic, AEROVM_GFX_CHANNEL_IRQ, AEROVM_GFX_CHANNEL_BASE_ADDR, gfx_accel);
        if (gfx_ch == NULL) { fprintf(stderr, "aerovm: failed to create Gfx channel\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_gfx_channel_device(gfx_ch));
    }
    if (opts.pci_enabled) {
        pci = aerovm_pci_bus_create(m, plic);
        if (pci == NULL) { fprintf(stderr, "aerovm: failed to create PCI bus\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_pci_bus_ecam_device(pci));
        aerovm_machine_add_device(m, aerovm_pci_bus_mmio_device(pci));
        aerovm_machine_add_device(m, aerovm_pci_bus_io_device(pci));
        if (opts.bochs_display) {
            if (fb == NULL) {
                int bw = opts.fb_width > 0 ? opts.fb_width : 1024;
                int bh = opts.fb_height > 0 ? opts.fb_height : 768;
                fb = aerovm_framebuffer_create(m, opts.fb_base, bw, bh, 0);
                if (fb == NULL) { fprintf(stderr, "aerovm: failed to create framebuffer for Bochs display\n"); return 2; }
                aerovm_machine_add_device(m, aerovm_framebuffer_device(fb));
            }
            bochs = aerovm_bochs_display_create(pci, 2, fb, aerovm_framebuffer_width(fb), aerovm_framebuffer_height(fb));
            if (bochs == NULL) { fprintf(stderr, "aerovm: failed to create Bochs display\n"); return 2; }
        }
        for (int i = 0; i < opts.pci_blk_count; ++i) {
            aerovm_disk_image_format_t pf = AEROVM_DISK_IMG_UNKNOWN;
            pci_backends[i] = aerovm_block_backend_open_image(opts.pci_blk_paths[i], false, &pf);
            if (pci_backends[i] == NULL) {
                fprintf(stderr, "aerovm: cannot open PCI block image %s\n", opts.pci_blk_paths[i]);
                return 2;
            }
            pci_blks[i] = aerovm_virtio_pci_block_create(m, pci, 1 + i, pci_backends[i]);
            if (pci_blks[i] == NULL) { fprintf(stderr, "aerovm: failed to create virtio-pci-blk %d\n", i); return 2; }
        }
        if (opts.xhci) {
            xhci_dev = aerovm_xhci_usb_create(pci, 10, m);
            if (xhci_dev == NULL) { fprintf(stderr, "aerovm: failed to create xHCI\n"); return 2; }
        }
        if (opts.ac97) {
            ac97_dev = aerovm_pci_ac97_create(pci, 11, m, &ahost);
            if (ac97_dev == NULL) { fprintf(stderr, "aerovm: failed to create AC97\n"); return 2; }
        }
        if (opts.hda) {
            hda_dev = aerovm_pci_hda_create(pci, 12, m, &ahost);
            if (hda_dev == NULL) { fprintf(stderr, "aerovm: failed to create HDA\n"); return 2; }
        }
    }
    if (opts.sb16) {
        sb16_dev = aerovm_sb16_create(m, plic, &ahost);
        if (sb16_dev == NULL) { fprintf(stderr, "aerovm: failed to create SB16\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_sb16_device(sb16_dev));
        if (pci != NULL) (void)aerovm_sb16_register_legacy_io(sb16_dev, pci);
    }
#endif /* !AEROVM_MINIMAL */
    if (opts.dma_enabled) {
        dma_dev = aerovm_soc_dma_create(m, plic, AEROVM_SOC_DMA_DEFAULT_IRQ, AEROVM_SOC_DMA_BASE_ADDR);
        if (dma_dev == NULL) { fprintf(stderr, "aerovm: failed to create SoC DMA\n"); return 2; }
        aerovm_machine_add_device(m, aerovm_soc_dma_device(dma_dev));
    }
    if (!aerovm_notify_machine_init(m, plic)) {
        fprintf(stderr, "aerovm: plugin machine initialization failed\n");
        return 2;
    }
    if (opts.has_dtb_board) {
        if (!aerovm_machine_apply_dtb_devices(m, plic, opts.board_dtb_blob, opts.board_dtb_len, NULL)) {
            fprintf(stderr, "aerovm: failed to instantiate devices from FDT board\n");
            return 2;
        }
    } else if (active_board != NULL) {
        if (!aerovm_board_apply_devices(active_board, m, plic)) {
            fprintf(stderr, "aerovm: failed to instantiate board manifest devices\n");
            return 2;
        }
    }
    (void)aerovm_snapshot_register_platform_devices(m, plic, uart, clint, rtc, bochs, fb);
    aerovm_clint_t *clint_params = aerovm_clint_dev_hart_params(clint, 0);

    aerovm_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.uart_base = opts.uart_base;
    copts.plic_base = CLI_DEFAULT_PLIC;
    copts.external_plic = plic;
    copts.max_steps = opts.max_steps;
    copts.chunk_steps = AEROVM_CONTROL_DEFAULT_CHUNK;
    copts.enable_uart = false;
    copts.enable_plic = !la64_low_ram && ((board_features & AEROVM_BOARD_FEAT_PLIC) != 0U);
    copts.external_clint = clint_params;
    copts.external_clint_dev = clint;
    copts.external_uart = uart;
    copts.external_syscon = syscon;
    copts.wfi_wait = opts.wfi_wait;
    copts.live_wallclock = opts.wallclock;
    copts.interactive_wait = opts.interactive;
    copts.uart_tx = cli_uart_tx;
    aerovm_control_t *ctl = aerovm_control_create(m, &copts);
    if (ctl == NULL) {
        fprintf(stderr, "aerovm: failed to initialize control loop\n");
        return 2;
    }
#if !defined(_WIN32)
    cli_console_io_t console_io;
    memset(&console_io, 0, sizeof(console_io));
    bool console_io_started = false;
    if (opts.interactive) {
        aerovm_control_set_console(ctl, uart, vcon);
        if (!cli_console_io_start(&console_io, ctl)) {
            fprintf(stderr, "aerovm: failed to start interactive console\n");
            aerovm_control_destroy(ctl);
            return 2;
        }
        console_io_started = true;
        fprintf(stderr, "aerovm: interactive console (Ctrl-] to quit)\r\n");
    }
#endif
    if (opts.snapshot_load_path != NULL) {
        if (!aerovm_snapshot_load_file(m, opts.snapshot_load_path)) {
            fprintf(stderr, "aerovm: failed to load snapshot %s\n", opts.snapshot_load_path);
            return 2;
        }
    } else {
        aerovm_control_reset(ctl, opts.entry);
        if (opts.supervisor_mode && !opts.linux_mode && !opts.edk2_mode) {
            aerovm_boot_supervisor(m, 0U, opts.entry, 0ULL);
            aerovm_set_hart_state(m, 0U, 2);
            for (uint32_t hh = 1U; hh < opts.num_harts; ++hh) {
                aerovm_set_hart_state(m, hh, 1);
            }
        } else if (!opts.linux_mode && !opts.edk2_mode && opts.num_harts > 1U) {
            for (uint32_t hh = 0; hh < opts.num_harts; ++hh) {
                aerovm_set_reg(m, hh, 10U, (uint64_t)hh);
                aerovm_set_pc(m, hh, opts.entry);
                aerovm_set_hart_state(m, hh, 2);
            }
        }
    }
    int32_t clint_ticks_val = opts.wallclock ? -1 : (int32_t)opts.clint_ticks;
    if (clint_params != NULL) clint_params->ticks_per_256_insns = clint_ticks_val;
    for (uint32_t hh = 0; hh < opts.num_harts; ++hh) {
        aerovm_clint_t *cp = aerovm_clint_dev_hart_params(clint, hh);
        if (cp != NULL) cp->ticks_per_256_insns = clint_ticks_val;
    }

    if (opts.linux_mode && opts.snapshot_load_path == NULL) {
        aerovm_linux_boot_config_t bcfg;
        memset(&bcfg, 0, sizeof(bcfg));
        bcfg.kernel = kernel;
        bcfg.kernel_len = kernel_len;
        bcfg.initrd = initrd;
        bcfg.initrd_len = initrd_len;
        bcfg.bootargs = opts.bootargs != NULL ? opts.bootargs : "console=ttyS0,115200";
        bcfg.virtio_blk_count = opts.virtio_blk_count >= 0 ? opts.virtio_blk_count : opts.drive_count;
        bcfg.fdt_flags = cli_effective_fdt_flags(&opts);
        bcfg.framebuffer_base = opts.fb_enabled ? opts.fb_base : 0ULL;
        bcfg.framebuffer_width = opts.fb_enabled ? (uint32_t)opts.fb_width : 0U;
        bcfg.framebuffer_height = opts.fb_enabled ? (uint32_t)opts.fb_height : 0U;
        bcfg.num_harts = opts.num_harts;
        bcfg.clear_ram = true;
        aerovm_linux_boot_result_t bres;
        if (!aerovm_boot_linux_image(m, 0U, &bcfg, &bres)) {
            fprintf(stderr, "aerovm: failed to load kernel/initrd/FDT\n");
            return 2;
        }
        if (clint_params != NULL) clint_params->ticks_per_256_insns = clint_ticks_val;
        for (uint32_t hh = 0; hh < opts.num_harts; ++hh) {
            aerovm_clint_t *cp = aerovm_clint_dev_hart_params(clint, hh);
            if (cp != NULL) cp->ticks_per_256_insns = clint_ticks_val;
        }
        if (opts.trace) {
            fprintf(stderr, "aerovm: linux entry=%016" PRIx64 " dtb=%016" PRIx64
                    " initrd=[%016" PRIx64 ",%016" PRIx64 ") kernel_end=%016" PRIx64 "\n",
                    bres.entry_pc, bres.dtb_addr, bres.initrd_start, bres.initrd_end, bres.kernel_end);
        }
    }
    if (opts.edk2_mode && opts.snapshot_load_path == NULL) {
        uint64_t dtb_addr = opts.base + opts.ram_size - 0x200000ULL;
        if (opts.ram_size <= 0x200000ULL || dtb_addr < opts.base) {
            fprintf(stderr, "aerovm: guest RAM too small for EDK II DTB placement\n");
            return 2;
        }
        aerovm_fdt_config_t fcfg;
        memset(&fcfg, 0, sizeof(fcfg));
        fcfg.ram_base = opts.base;
        fcfg.ram_size = opts.ram_size;
        fcfg.virtio_blk_count = opts.virtio_blk_count >= 0 ? opts.virtio_blk_count : opts.drive_count;
        fcfg.flags = cli_edk2_fdt_flags(&opts);
        fcfg.framebuffer_base = opts.fb_enabled ? opts.fb_base : 0ULL;
        fcfg.framebuffer_width = opts.fb_enabled ? (uint32_t)opts.fb_width : 0U;
        fcfg.framebuffer_height = opts.fb_enabled ? (uint32_t)opts.fb_height : 0U;
        fcfg.num_harts = opts.num_harts;
        size_t dtb_len = 0U;
        uint8_t *dtb = aerovm_fdt_build_for_machine(m, &fcfg, &dtb_len);
        if (dtb == NULL || dtb_len == 0U || dtb_len > opts.ram_size - 0x200000ULL) {
            free(dtb);
            fprintf(stderr, "aerovm: failed to build EDK II FDT\n");
            return 2;
        }
        aerovm_ram_clear(m);
        if (!aerovm_ram_write(m, dtb_addr, dtb, dtb_len)) {
            free(dtb);
            fprintf(stderr, "aerovm: failed to write EDK II FDT at 0x%llx\n",
                    (unsigned long long)dtb_addr);
            return 2;
        }
        free(dtb);
        uint64_t entry = opts.entry_explicit ? opts.entry : AEROVM_PFLASH0_BASE_ADDR;
        aerovm_boot_supervisor(m, 0U, entry, dtb_addr);
        if (clint_params != NULL) clint_params->ticks_per_256_insns = clint_ticks_val;
        for (uint32_t hh = 0; hh < opts.num_harts; ++hh) {
            aerovm_clint_t *cp = aerovm_clint_dev_hart_params(clint, hh);
            if (cp != NULL) cp->ticks_per_256_insns = clint_ticks_val;
        }
        if (opts.trace) {
            fprintf(stderr, "aerovm: edk2 entry=%016" PRIx64 " dtb=%016" PRIx64
                    " flags=%08x\n", entry, dtb_addr, fcfg.flags);
        }
    }
    free(kernel); free(initrd);

    cli_host_poll_ctx_t host_poll_ctx;
    memset(&host_poll_ctx, 0, sizeof(host_poll_ctx));
    bool need_host_poll = false;
#if !defined(AEROVM_MINIMAL)
    if (opts.vnc_spec != NULL) {
        char vhost[64];
        uint16_t vport = 5900U;
        if (!aerovm_vnc_parse_spec(opts.vnc_spec, vhost, sizeof(vhost), &vport)) {
            fprintf(stderr, "aerovm: invalid --vnc '%s'\n", opts.vnc_spec);
            return 2;
        }
        host_poll_ctx.vnc = aerovm_vnc_server_create(vhost, vport, fb, vgpu, vinput_kbd, vinput_ptr);
        if (host_poll_ctx.vnc == NULL) {
            fprintf(stderr, "aerovm: failed to bind VNC server on %s:%u\n", vhost, (unsigned)vport);
            return 2;
        }
        fprintf(stderr, "aerovm: VNC server listening on %s:%u\n",
                vhost, (unsigned)aerovm_vnc_server_port(host_poll_ctx.vnc));
        need_host_poll = true;
    }
    if (opts.sdl_display) {
        host_poll_ctx.sdl = aerovm_sdl_frontend_create(ctl, fb, vgpu, vinput_kbd, vinput_ptr, "AeroVM VM");
        if (host_poll_ctx.sdl == NULL) {
            fprintf(stderr, "aerovm: failed to open SDL2 frontend (is libSDL2-2.0.so.0 installed and DISPLAY set?)\n");
            return 2;
        }
        astate.sdl = host_poll_ctx.sdl;
        need_host_poll = true;
    }
#endif
    if (opts.hostfwd_count > 0 || opts.net_tap_ifname != NULL) {
        need_host_poll = true;
    }
    if (need_host_poll) {
        aerovm_control_set_host_poll(ctl, cli_host_poll_cb, &host_poll_ctx);
    }
    if (opts.gdb_enabled) {
        gdb_srv = aerovm_gdb_create(m, ctl, opts.gdb_host, opts.gdb_port, opts.gdb_freeze);
        if (gdb_srv == NULL) {
            fprintf(stderr, "aerovm: failed to bind GDB server on %s:%u\n", opts.gdb_host, (unsigned)opts.gdb_port);
            return 2;
        }
        aerovm_control_set_gdb(ctl, gdb_srv);
        fprintf(stderr, "aerovm: GDB RSP stub listening on %s:%u%s\n",
                opts.gdb_host, (unsigned)aerovm_gdb_port(gdb_srv),
                opts.gdb_freeze ? " (CPU frozen, waiting for GDB)" : "");
    }

    aerovm_control_result_t result;
    int exit_status = aerovm_control_run(ctl, &result);
#if !defined(_WIN32)
    if (console_io_started) {
        cli_console_io_stop(&console_io);
        console_io_started = false;
    }
#endif
    if (result.max_steps_reached && opts.trace) {
        fprintf(stderr, "aerovm: max-steps reached (%" PRId64 ")\n", result.steps_executed);
    }
    if (result.unhandled_mmio) {
        fprintf(stderr, "aerovm: unhandled MMIO access addr=%016" PRIx64 "\n", result.trap_tval);
        exit_status = 3;
    } else if (result.unhandled_trap) {
        fprintf(stderr, "aerovm: unhandled trap cause=%" PRIu64 " tval=%016" PRIx64
                " pc=%016" PRIx64 " steps=%" PRId64 "\n",
                result.trap_cause, result.trap_tval, result.trap_pc, result.steps_executed);
        if (opts.trace) print_regs(m);
        exit_status = 3;
    } else if (opts.trace) {
        fprintf(stderr, "aerovm: exit code=%d steps=%" PRId64 " wfi=%d reboot=%d\n",
                exit_status, result.steps_executed, result.wfi ? 1 : 0, result.reboot ? 1 : 0);
    }
    if (opts.edk2_mode && pflash1 != NULL && opts.pflash1_path != NULL &&
        !cli_path_ends(opts.pflash1_path, ".gz") && aerovm_pflash_is_dirty(pflash1)) {
        if (!cli_pflash_save_file(pflash1, opts.pflash1_path)) {
            fprintf(stderr, "aerovm: failed to save PFlash1 VARS %s\n", opts.pflash1_path);
            if (exit_status == 0) exit_status = 2;
        }
    }
    if (opts.snapshot_save_path != NULL) {
        if (!aerovm_snapshot_save_file(m, opts.snapshot_save_path)) {
            fprintf(stderr, "aerovm: failed to save snapshot %s\n", opts.snapshot_save_path);
            exit_status = 2;
        }
    }
#if !defined(AEROVM_MINIMAL)
    if (opts.fb_out != NULL && fb != NULL) {
        (void)write_fb_ppm(opts.fb_out, fb);
    }
#endif
    fflush(stdout);
    if (opts.jit_stats) {
        cli_print_jit_stats(stderr, m);
    }
    if (gdb_srv) aerovm_gdb_destroy(gdb_srv);
#if !defined(AEROVM_MINIMAL)
    astate.sdl = NULL;
    if (host_poll_ctx.sdl) aerovm_sdl_frontend_destroy(host_poll_ctx.sdl);
    if (host_poll_ctx.vnc) aerovm_vnc_server_destroy(host_poll_ctx.vnc);
#endif
    aerovm_control_destroy(ctl);
    for (int i = 0; i < opts.p9_count; ++i) {
        if (p9_devs[i]) aerovm_virtio_9p_destroy(p9_devs[i]);
        free(opts.p9_dirs[i]); free(opts.p9_tags[i]);
    }
    for (int i = 0; i < opts.vfs_count; ++i) {
        if (vfs_devs[i]) aerovm_virtio_fs_destroy(vfs_devs[i]);
        free(opts.vfs_dirs[i]); free(opts.vfs_tags[i]);
    }
    if (dma_dev) aerovm_soc_dma_destroy(dma_dev);
#if !defined(AEROVM_MINIMAL)
    if (sb16_dev) aerovm_sb16_destroy(sb16_dev);
    if (xhci_dev) aerovm_xhci_usb_destroy(xhci_dev);
    if (bochs) aerovm_bochs_display_destroy(bochs);
    if (ac97_dev) aerovm_pci_ac97_destroy(ac97_dev);
    if (hda_dev) aerovm_pci_hda_destroy(hda_dev);
    for (int i = 0; i < opts.pci_blk_count; ++i) {
        if (pci_blks[i]) aerovm_virtio_pci_block_destroy(pci_blks[i]);
        if (pci_backends[i]) aerovm_block_backend_destroy(pci_backends[i]);
    }
    if (pci) aerovm_pci_bus_destroy(pci);
    if (gfx_ch) aerovm_gfx_channel_destroy(gfx_ch);
    if (gfx_accel) aerovm_gfx_accel_destroy(gfx_accel);
    if (ocb) aerovm_ipc_bridge_destroy(ocb);
    if (vscsi) aerovm_virtio_scsi_destroy(vscsi);
    for (int i = 0; i < opts.scsi_count; ++i) if (scsi_backends[i]) aerovm_block_backend_destroy(scsi_backends[i]);
    if (vsnd) aerovm_virtio_sound_destroy(vsnd);
    if (vinput_kbd) aerovm_virtio_input_destroy(vinput_kbd);
    if (vinput_ptr) aerovm_virtio_input_destroy(vinput_ptr);
    if (vgpu) aerovm_virtio_gpu_destroy(vgpu);
#endif
    if (vnet) aerovm_virtio_net_destroy(vnet);
    if (tap_backend) aerovm_net_tap_destroy(tap_backend);
    if (net_stack) aerovm_net_stack_destroy(net_stack);
    if (vcon) aerovm_virtio_console_destroy(vcon);
    if (pflash) aerovm_pflash_destroy(pflash);
    if (pflash1) aerovm_pflash_destroy(pflash1);
    if (pflash0) aerovm_pflash_destroy(pflash0);
#if !defined(AEROVM_MINIMAL)
    if (astate.out) fclose(astate.out);
    free(astate.in_buf);
    if (fb) aerovm_framebuffer_destroy(fb);
#endif
    if (fwcfg) aerovm_fwcfg_destroy(fwcfg);
    if (rtc) aerovm_rtc_destroy(rtc);
    for (int i = 0; i < opts.drive_count; ++i) {
        if (blocks[i]) aerovm_virtio_block_destroy(blocks[i]);
        if (backends[i]) aerovm_block_backend_destroy(backends[i]);
    }
    aerovm_syscon_destroy(syscon);
    aerovm_clint_dev_destroy(clint);
    aerovm_uart_destroy(uart);
    aerovm_liointc_destroy(liointc);
    aerovm_plic_destroy(plic);
    aerovm_destroy(m);
    return exit_status;
}

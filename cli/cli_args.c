/* CLI option parsing, help text, and board/CPU/JIT introspection printers. */
#include "cli_internal.h"

void cli_usage(FILE *out, const char *prog) {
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
        "Firmware & Linux boot:\n"
        "  --bios PATH       boot M-mode firmware (RustSBI/OpenSBI fw_jump/fw_dynamic, 'default', or 'none')\n"
        "  --kernel-offset N offset from RAM base for flat --kernel with --bios (default 0x200000)\n"
        "  --load FILE[@ADR] load auxiliary ELF64 or raw/gzip blob at physical ADDR\n"
        "  --semihosting     enable zero-overhead trap-time RISC-V Semihosting on EBREAK\n"
        "  --no-reboot       exit cleanly when guest requests system reboot\n"
        "  --qemu-compat     accept QEMU single-dash CLI flags (-bios, -m, -smp, -nographic, ...)\n"
        "  --iso PATH        boot kernel image extracted from ISO9660 (/boot/Image)\n"
        "  --kernel PATH     boot a raw Linux Image/vmlinux ELF64 (or S-mode payload with --bios)\n"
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

void cli_print_jit_stats(FILE *out, const aerovm_machine_t *m) {
    const aerovm_jit_backend_t *act = aerovm_jit_active_backend();
    int64_t resident_tbs = 0;
    uint64_t cumulative_tbs = 0ULL;
    uint64_t cache_flushes = 0ULL;
    uint64_t total_steps = 0ULL;
    if (m != NULL) {
        uint32_t nh_s = aerovm_num_harts(m);
        for (uint32_t h = 0U; h < nh_s; ++h) {
            resident_tbs += (int64_t)aerovm_jit_compiled_blocks(m, h);
            cumulative_tbs += aerovm_jit_total_compiled_blocks(m, h);
            cache_flushes += aerovm_jit_cache_flushes(m, h);
            total_steps += aerovm_jit_exec_steps(m, h);
        }
    }
    if (cache_flushes > 0ULL) {
        fprintf(out, "=== JIT Pipeline Telemetry (backend=%s, compiled_tbs=%" PRIu64 ", resident_tbs=%" PRId64 ", flushes=%" PRIu64 ", jit_steps=%" PRIu64 ") ===\n",
                (act != NULL && act->name != NULL) ? act->name : "none",
                cumulative_tbs, resident_tbs, cache_flushes, total_steps);
    } else {
        fprintf(out, "=== JIT Pipeline Telemetry (backend=%s, compiled_tbs=%" PRIu64 ", jit_steps=%" PRIu64 ") ===\n",
                (act != NULL && act->name != NULL) ? act->name : "none",
                cumulative_tbs > 0ULL ? cumulative_tbs : (uint64_t)resident_tbs, total_steps);
    }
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
    bool win_drive = (((dup[0] >= 'A' && dup[0] <= 'Z') || (dup[0] >= 'a' && dup[0] <= 'z')) && dup[1] == ':' && (dup[2] == '/' || dup[2] == '\\'));
    char *colon = strchr(win_drive ? (dup + 2) : dup, ':');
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

bool cli_parse_args(int argc, char **argv, cli_opts_t *o) {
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
        else if (strcmp(a, "--no-reboot") == 0) { o->no_reboot = true; }
        else if (strcmp(a, "--semihosting") == 0) { o->semihosting = true; }
        else if (strcmp(a, "--qemu-compat") == 0) { /* handled by cli_qemu_translate_argv */ }
        else if (strcmp(a, "-s") == 0) { o->gdb_enabled = true; snprintf(o->gdb_host, sizeof(o->gdb_host), "127.0.0.1"); o->gdb_port = 1234U; }
        else if (strcmp(a, "-S") == 0 || strcmp(a, "--freeze") == 0) { o->gdb_freeze = true; }
        else if (strcmp(a, "-v") == 0 || strcmp(a, "-V") == 0 || strcmp(a, "--version") == 0) {
            printf("AeroVM %s (RV64GCV+Svadu Cross-Arch JIT VMM, RISC-V SBI v3.0)\n", AEROVM_VERSION_STRING);
            exit(0);
        }
        else if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0) { cli_usage(stdout, argv[0]); exit(0); }
        else if (strcmp(a, "--base") == 0 || strcmp(a, "--entry") == 0 ||
                 strcmp(a, "--ram") == 0 || strcmp(a, "--max-steps") == 0 ||
                 strcmp(a, "--uart") == 0 || strcmp(a, "--dtb") == 0 ||
                 strcmp(a, "--bootargs") == 0 || strcmp(a, "--harts") == 0 ||
                 strcmp(a, "--virtio-blk") == 0 || strcmp(a, "--fdt-flags") == 0 ||
                 strcmp(a, "--bios") == 0 || strcmp(a, "--kernel-offset") == 0 ||
                 strcmp(a, "--load") == 0 || strcmp(a, "--semihosting-cmdline") == 0 ||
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
            } else if (strcmp(a, "--bios") == 0) {
                if (strcmp(v, "default") == 0 || strcmp(v, "builtin") == 0) {
                    o->bios_path = NULL;
                    o->bios_mode = false;
                    o->bios_none = false;
                } else if (strcmp(v, "none") == 0) {
                    o->bios_path = NULL;
                    o->bios_mode = false;
                    o->bios_none = true;
                } else {
                    o->bios_path = v;
                    o->bios_mode = true;
                    o->bios_none = false;
                }
            } else if (strcmp(a, "--kernel-offset") == 0) {
                if (!parse_u64(v, &o->kernel_offset)) return false;
            } else if (strcmp(a, "--load") == 0) {
                if (o->extra_load_count >= CLI_MAX_EXTRA_LOADS) {
                    fprintf(stderr, "aerovm: too many --load options\n");
                    return false;
                }
                o->extra_load_specs[o->extra_load_count++] = v;
            } else if (strcmp(a, "--semihosting-cmdline") == 0) {
                o->semihosting = true;
                o->semihosting_cmdline = v;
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
        o->board_dtb_blob = cli_read_file(o->board_dtb_path, &o->board_dtb_len);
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
        if (o->arch_explicit && o->arch == AEROVM_ARCH_LOONGARCH64 && strcmp(o->machine_name, "virt") == 0) {
            o->machine_name = "loongarch-virt";
        }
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
    } else if (o->bios_none && o->kernel_path != NULL && o->path == NULL) {
        /* QEMU `-bios none -kernel fw.elf`: boot `-kernel` directly in M-mode with Host SBI disabled */
        o->path = o->kernel_path;
        o->kernel_path = NULL;
        o->linux_mode = false;
        if (!o->wfi_wait_set) o->wfi_wait = false;
    } else if (o->bios_mode) {
        o->linux_mode = false;
        if (!o->ram_explicit) o->ram_size = CLI_LINUX_RAM;
        if (!o->max_steps_explicit) o->max_steps = 2000000000LL;
        if (!o->wfi_wait_set) o->wfi_wait = true;
        if (o->clint_ticks == 256 && !o->clint_ticks_explicit) o->clint_ticks = 128;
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
                         (o->linux_mode || o->bios_mode || o->edk2_mode);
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
    if (o->path == NULL && o->dtb_path == NULL && !o->linux_mode && !o->bios_mode && !o->edk2_mode &&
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

void cli_print_regs(const aerovm_machine_t *m) {
    for (unsigned i = 0; i < 32U; ++i) {
        fprintf(stderr, "x%-2u=%016" PRIx64 "%c", i, aerovm_get_reg(m, 0, i),
                (i % 4U == 3U || i == 31U) ? '\n' : ' ');
    }
    fprintf(stderr, "pc =%016" PRIx64 "\n", aerovm_get_pc(m, 0));
}


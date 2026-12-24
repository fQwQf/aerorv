/* Standalone AeroVM CLI entry point, board/device assembly, and VM lifecycle runner. */
#include "cli_internal.h"

int main(int argc, char **argv) {
    int eff_argc = argc;
    char **eff_argv = argv;
    if (!cli_qemu_translate_argv(argc, argv, &eff_argc, &eff_argv)) return 2;
    cli_opts_t opts;
    if (!cli_parse_args(eff_argc, eff_argv, &opts)) { cli_usage(stderr, argv[0]); return 2; }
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
    if (opts.dtb_path != NULL && !cli_write_dtb_file(&opts)) return 2;
    if (opts.path == NULL && !opts.linux_mode && !opts.bios_mode && !opts.edk2_mode && opts.snapshot_load_path == NULL) return 0;

    uint8_t *bios_img = NULL;
    size_t bios_len = 0;
    uint8_t *kernel = NULL, *initrd = NULL;
    size_t kernel_len = 0, initrd_len = 0;
    uint8_t *file = NULL;
    size_t file_len = 0;
    cli_elf_seg_t segs[CLI_MAX_ELF_PHDRS];
    uint32_t seg_count = 0;
    uint64_t elf_entry = 0, min_addr = 0, max_addr = 0;
    bool use_elf = false;

    if (opts.snapshot_load_path == NULL && !opts.edk2_mode) {
    if (opts.bios_mode) {
        if (!cli_read_image_maybe_gzip(opts.bios_path, &bios_img, &bios_len, NULL) || bios_img == NULL) {
            return 2;
        }
        if (opts.kernel_path != NULL) {
            if (!cli_read_image_maybe_gzip(opts.kernel_path, &kernel, &kernel_len, NULL) || kernel == NULL) {
                free(bios_img);
                return 2;
            }
        } else if (opts.iso_path != NULL) {
            kernel = aerovm_iso9660_read_file(opts.iso_path, "/boot/Image", &kernel_len);
            if (kernel == NULL) kernel = aerovm_iso9660_read_file(opts.iso_path, "/boot/Image.gz", &kernel_len);
            if (kernel == NULL) {
                fprintf(stderr, "aerovm: could not extract /boot/Image from %s\n", opts.iso_path);
                free(bios_img);
                return 2;
            }
        }
        if (opts.initrd_path != NULL) {
            if (!cli_read_image_maybe_gzip(opts.initrd_path, &initrd, &initrd_len, NULL) || initrd == NULL) {
                free(bios_img);
                free(kernel);
                return 2;
            }
        }
    } else if (opts.linux_mode) {
        if (opts.kernel_path != NULL) {
            if (!cli_read_image_maybe_gzip(opts.kernel_path, &kernel, &kernel_len, NULL)) kernel = NULL;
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
            initrd = cli_read_file(opts.initrd_path, &initrd_len);
            if (initrd == NULL) { free(kernel); return 2; }
        }
    } else {
        file = cli_read_file(opts.path, &file_len);
        if (file == NULL) return 2;
        bool is_elf = file_len >= 4U && file[0] == 0x7f && file[1] == 'E' &&
                      file[2] == 'L' && file[3] == 'F';
        use_elf = !opts.raw && is_elf;
        if (use_elf) {
            aerovm_arch_t elf_arch = AEROVM_ARCH_RISCV64;
            if (!cli_parse_elf64(file, file_len, &elf_entry, segs, &seg_count, &min_addr, &max_addr, &elf_arch)) {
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

    /* LoongArch64 Virt split RAM (> 256 MiB) seamlessly maps [base, 0x10000000) to low DDR
     * and [0x90000000, 0x90000000 + high_sz) to high DDR across SoftMMU, DMA, EFI & FDT! */
    aerovm_machine_t *m = aerovm_create_arch(opts.arch, opts.base, opts.ram_size, opts.num_harts);
    if (m == NULL) {
        fprintf(stderr, "aerovm: failed to allocate guest RAM (base=%016" PRIx64 " size=%" PRIu64 ")\n",
                opts.base, opts.ram_size);
        free(bios_img); free(file); free(kernel); free(initrd);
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

    if (!opts.linux_mode && !opts.bios_mode && !opts.edk2_mode && opts.snapshot_load_path == NULL) {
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
        if (!load_ok) { free(file); aerovm_destroy(m); return 2; }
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
        astate.in_buf = cli_read_file(opts.audio_in_path, &astate.in_len);
        if (astate.in_buf == NULL) return 2;
    }
    aerovm_audio_host_t raw_ahost;
    memset(&raw_ahost, 0, sizeof(raw_ahost));
    raw_ahost.user = &astate;
    raw_ahost.is_closed = cli_audio_closed;
    raw_ahost.write_playback_le = cli_audio_write;
    raw_ahost.read_capture_le = cli_audio_read;
    raw_ahost.set_stream_active = cli_audio_active;
    aerovm_audio_channel_t *audio_ch = aerovm_audio_channel_create(48000U);
    aerovm_audio_host_t ahost;
    if (audio_ch != NULL) {
        aerovm_audio_channel_host_bind(audio_ch, &raw_ahost);
        (void)aerovm_audio_channel_make_host(audio_ch, &ahost);
    } else {
        ahost = raw_ahost;
    }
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
        fprintf(stderr, "aerovm: interactive console (Ctrl-A x or Ctrl-] to quit, Ctrl-A h for help)\r\n");
    }
#endif
    int32_t clint_ticks_val = opts.wallclock ? -1 : (int32_t)opts.clint_ticks;
    bool boot_from_snapshot = (opts.snapshot_load_path != NULL);

    cli_install_signal_handlers();
    cli_host_poll_ctx_t host_poll_ctx;
    memset(&host_poll_ctx, 0, sizeof(host_poll_ctx));
    host_poll_ctx.ctl = ctl;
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
        host_poll_ctx.sdl = aerovm_sdl_frontend_create(ctl, fb, vgpu, vinput_kbd, vinput_ptr, "AeroVM (Ctrl+Alt+Q or Close Window to Quit)");
        if (host_poll_ctx.sdl == NULL) {
            fprintf(stderr, "aerovm: failed to open SDL2 frontend (is libSDL2-2.0.so.0 installed and DISPLAY set?)\n");
            return 2;
        }
        astate.sdl = host_poll_ctx.sdl;
        need_host_poll = true;
    }
#endif
    if (opts.virtio_net || opts.hostfwd_count > 0 || opts.net_tap_ifname != NULL) {
        need_host_poll = true;
    }
    if (need_host_poll) {
        aerovm_control_set_host_poll(ctl, cli_host_poll_cb, &host_poll_ctx);
    }
    aerovm_semihost_t *semihost = NULL;
    if (opts.semihosting) {
        const char *sh_cmd = opts.semihosting_cmdline != NULL ? opts.semihosting_cmdline
                           : (opts.bootargs != NULL ? opts.bootargs : opts.path);
        semihost = aerovm_semihost_create(m, ctl, sh_cmd, true);
        if (semihost == NULL) {
            fprintf(stderr, "aerovm: failed to initialize RISC-V Semihosting\n");
            return 2;
        }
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
    memset(&result, 0, sizeof(result));
    int exit_status = 0;
    uint32_t boot_cycle = 0U;

    for (;; ++boot_cycle) {
        aerovm_syscon_clear_action(syscon);
        if (semihost != NULL) aerovm_semihost_reset_exit(semihost);
        if (boot_cycle == 0U && boot_from_snapshot) {
            if (!aerovm_snapshot_load_file(m, opts.snapshot_load_path)) {
                fprintf(stderr, "aerovm: failed to load snapshot %s\n", opts.snapshot_load_path);
                free(file); free(kernel); free(initrd);
                return 2;
            }
        } else {
            aerovm_control_reset(ctl, opts.entry);
            if (boot_cycle > 0U && !opts.linux_mode && !opts.bios_mode && !opts.edk2_mode) {
                aerovm_ram_clear(m);
                bool load_ok = true;
                if (use_elf) {
                    for (uint32_t i = 0U; i < seg_count && load_ok; ++i) {
                        uint64_t target = segs[i].paddr != 0ULL ? segs[i].paddr : segs[i].vaddr;
                        if (segs[i].filesz > 0U &&
                            !aerovm_ram_write(m, target, file + segs[i].offset, (size_t)segs[i].filesz)) {
                            load_ok = false; break;
                        }
                        if (segs[i].memsz > segs[i].filesz) {
                            uint64_t bss_addr = target + segs[i].filesz;
                            uint64_t bss_len = segs[i].memsz - segs[i].filesz;
                            if (bss_len > SIZE_MAX || !aerovm_ram_zero(m, bss_addr, (size_t)bss_len)) {
                                load_ok = false; break;
                            }
                        }
                    }
                } else if (file != NULL && file_len > 0U) {
                    uint64_t raw_target = (!opts.base_explicit && board_reset_vec != board_ram_base)
                                              ? board_reset_vec
                                              : opts.base;
                    if (!aerovm_ram_write(m, raw_target, file, file_len)) load_ok = false;
                }
                if (!load_ok) {
                    fprintf(stderr, "aerovm: failed to reload guest binary on reboot\n");
                    exit_status = 2;
                    break;
                }
            }
            if (opts.supervisor_mode && !opts.linux_mode && !opts.bios_mode && !opts.edk2_mode) {
                aerovm_boot_supervisor(m, 0U, opts.entry, 0ULL);
                aerovm_set_hart_state(m, 0U, 2);
                for (uint32_t hh = 1U; hh < opts.num_harts; ++hh) {
                    aerovm_set_hart_state(m, hh, 1);
                }
            } else if (!opts.linux_mode && !opts.bios_mode && !opts.edk2_mode && opts.num_harts > 1U) {
                for (uint32_t hh = 0; hh < opts.num_harts; ++hh) {
                    aerovm_set_reg(m, hh, 10U, (uint64_t)hh);
                    aerovm_set_pc(m, hh, opts.entry);
                    aerovm_set_hart_state(m, hh, 2);
                }
            }
        }
        if (clint_params != NULL) clint_params->ticks_per_256_insns = clint_ticks_val;
        for (uint32_t hh = 0; hh < opts.num_harts; ++hh) {
            aerovm_clint_t *cp = aerovm_clint_dev_hart_params(clint, hh);
            if (cp != NULL) cp->ticks_per_256_insns = clint_ticks_val;
        }
        if (opts.bios_mode && !(boot_cycle == 0U && boot_from_snapshot)) {
            aerovm_firmware_boot_config_t fbc;
            memset(&fbc, 0, sizeof(fbc));
            fbc.bios = bios_img;
            fbc.bios_len = bios_len;
            fbc.kernel = kernel;
            fbc.kernel_len = kernel_len;
            fbc.kernel_load_offset = opts.kernel_offset;
            fbc.initrd = initrd;
            fbc.initrd_len = initrd_len;
            fbc.bootargs = opts.bootargs != NULL ? opts.bootargs : "console=ttyS0,115200";
            fbc.virtio_blk_count = opts.virtio_blk_count >= 0 ? opts.virtio_blk_count : opts.drive_count;
            fbc.fdt_flags = cli_effective_fdt_flags(&opts);
            fbc.framebuffer_base = opts.fb_enabled ? opts.fb_base : 0ULL;
            fbc.framebuffer_width = opts.fb_enabled ? (uint32_t)opts.fb_width : 0U;
            fbc.framebuffer_height = opts.fb_enabled ? (uint32_t)opts.fb_height : 0U;
            fbc.num_harts = opts.num_harts;
            fbc.clear_ram = true;
            aerovm_firmware_boot_result_t fbr;
            if (!aerovm_boot_firmware_chain(m, 0U, &fbc, &fbr)) {
                fprintf(stderr, "aerovm: failed to load --bios firmware chain\n");
                exit_status = 2;
                break;
            }
            if (opts.entry_explicit) {
                for (uint32_t hh = 0U; hh < opts.num_harts; ++hh) aerovm_set_pc(m, hh, opts.entry);
            }
            if (clint_params != NULL) clint_params->ticks_per_256_insns = clint_ticks_val;
            for (uint32_t hh = 0; hh < opts.num_harts; ++hh) {
                aerovm_clint_t *cp = aerovm_clint_dev_hart_params(clint, hh);
                if (cp != NULL) cp->ticks_per_256_insns = clint_ticks_val;
            }
            if (opts.trace) {
                fprintf(stderr, "aerovm: bios entry=%016" PRIx64 " next=%016" PRIx64
                        " dtb=%016" PRIx64 " fw_dyn=%016" PRIx64 "\n",
                        fbr.bios_entry_pc, fbr.kernel_entry_pc, fbr.dtb_addr, fbr.fw_dynamic_addr);
            }
        }
        if (opts.linux_mode && !(boot_cycle == 0U && boot_from_snapshot)) {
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
                exit_status = 2;
                break;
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
        if (opts.edk2_mode && !(boot_cycle == 0U && boot_from_snapshot)) {
            uint64_t dtb_addr = opts.base + opts.ram_size - 0x200000ULL;
            if (opts.ram_size <= 0x200000ULL || dtb_addr < opts.base) {
                fprintf(stderr, "aerovm: guest RAM too small for EDK II DTB placement\n");
                exit_status = 2;
                break;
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
                exit_status = 2;
                break;
            }
            aerovm_ram_clear(m);
            if (!aerovm_ram_write(m, dtb_addr, dtb, dtb_len)) {
                free(dtb);
                fprintf(stderr, "aerovm: failed to write EDK II FDT at 0x%llx\n",
                        (unsigned long long)dtb_addr);
                exit_status = 2;
                break;
            }
            free(dtb);
            uint64_t entry = opts.entry_explicit ? opts.entry : AEROVM_PFLASH0_BASE_ADDR;
            aerovm_boot_supervisor(m, 0U, entry, dtb_addr);
            aerovm_set_hart_state(m, 0U, 2);
            for (uint32_t hh = 1U; hh < opts.num_harts; ++hh) {
                aerovm_set_hart_state(m, hh, 1);
            }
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

        if (opts.extra_load_count > 0 && !(boot_cycle == 0U && boot_from_snapshot)) {
            if (!cli_apply_extra_loads(m, &opts)) {
                exit_status = 2;
                break;
            }
        }

        memset(&result, 0, sizeof(result));
        exit_status = aerovm_control_run(ctl, &result);
        fflush(stdout);

        bool do_reboot = result.reboot;
        if (semihost != NULL && aerovm_semihost_has_exited(semihost)) {
            exit_status = aerovm_semihost_exit_code(semihost);
            do_reboot = false;
        }
#if !defined(_WIN32)
        if (console_io_started &&
            __atomic_exchange_n(&console_io.reboot_requested, 0, __ATOMIC_ACQ_REL) != 0) {
            do_reboot = true;
        }
#endif
        bool host_quit = cli_signal_stop_requested();
#if !defined(_WIN32)
        if (console_io_started && __atomic_load_n(&console_io.stop, __ATOMIC_ACQUIRE) != 0) {
            host_quit = true;
        }
#endif
        if (!do_reboot || host_quit || opts.no_reboot) {
            break;
        }
        if (boot_from_snapshot && !opts.linux_mode && !opts.bios_mode && !opts.edk2_mode && file == NULL) {
            if (opts.trace || opts.interactive) {
                fprintf(stderr, "\r\naerovm: snapshot-only boot has no kernel/image to reload on reboot; exiting\r\n");
            }
            break;
        }
        /* Flush writable storage backends & UEFI NVRAM across guest reboot */
        for (int i = 0; i < opts.drive_count; ++i) {
            if (backends[i] != NULL) (void)aerovm_block_backend_flush(backends[i]);
        }
#if !defined(AEROVM_MINIMAL)
        for (int i = 0; i < opts.pci_blk_count; ++i) {
            if (pci_backends[i] != NULL) (void)aerovm_block_backend_flush(pci_backends[i]);
        }
        for (int i = 0; i < opts.scsi_count; ++i) {
            if (scsi_backends[i] != NULL) (void)aerovm_block_backend_flush(scsi_backends[i]);
        }
#endif
        if (opts.edk2_mode && pflash1 != NULL && opts.pflash1_path != NULL &&
            !cli_path_ends(opts.pflash1_path, ".gz") && aerovm_pflash_is_dirty(pflash1)) {
            (void)cli_pflash_save_file(pflash1, opts.pflash1_path);
        }
        if (opts.interactive || opts.trace) {
            fprintf(stderr, "\r\naerovm: guest requested system reboot; resetting VM (cycle #%u)...\r\n",
                    boot_cycle + 1U);
        }
    }

    free(bios_img);
    free(file);
    free(kernel);
    free(initrd);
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
        if (opts.trace) cli_print_regs(m);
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
        (void)cli_write_fb_ppm(opts.fb_out, fb);
    }
#endif
    fflush(stdout);
    if (opts.jit_stats) {
        cli_print_jit_stats(stderr, m);
    }
    if (semihost) aerovm_semihost_destroy(semihost);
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
    if (audio_ch) aerovm_audio_channel_destroy(audio_ch);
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

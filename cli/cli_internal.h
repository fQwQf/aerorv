/*
 * Internal shared options, loader structures, and console/UI host callbacks
 * for the standalone AeroVM command-line monitor (`cli/`).
 */
#ifndef AEROVM_CLI_INTERNAL_H
#define AEROVM_CLI_INTERNAL_H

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
#include <time.h>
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
#define CLI_MAX_EXTRA_LOADS 8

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
    const char *bios_path;
    const char *iso_path;
    const char *kernel_path;
    const char *initrd_path;
    uint64_t kernel_offset;
    bool bios_mode;
    bool bios_none;
    bool linux_mode;
    bool no_reboot;
    bool semihosting;
    const char *semihosting_cmdline;
    int extra_load_count;
    const char *extra_load_specs[CLI_MAX_EXTRA_LOADS];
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


typedef struct {
    uint64_t offset, paddr, vaddr, filesz, memsz;
} cli_elf_seg_t;

#if !defined(AEROVM_MINIMAL)
typedef struct cli_audio_state {
    FILE *out;
    uint8_t *in_buf;
    size_t in_len, in_pos;
    aerovm_sdl_frontend_t *sdl;
} cli_audio_state_t;
#endif

#if !defined(_WIN32)
typedef struct cli_console_io {
    aerovm_control_t *ctl;
    pthread_t thread;
    int wake_pipe[2];
    volatile int stop;
    volatile int reboot_requested;
    bool started;
    bool termios_saved;
} cli_console_io_t;
#endif

typedef struct cli_host_poll_ctx {
    aerovm_control_t *ctl;
#if !defined(AEROVM_MINIMAL)
    aerovm_vnc_server_t *vnc;
    aerovm_sdl_frontend_t *sdl;
#endif
} cli_host_poll_ctx_t;

/* cli_qemu_shim.c */
bool cli_qemu_translate_argv(int argc, char **argv, int *out_argc, char ***out_argv);
void cli_qemu_free_argv(void);

/* cli_args.c */
void cli_usage(FILE *out, const char *prog);
bool cli_parse_args(int argc, char **argv, cli_opts_t *o);
void cli_print_jit_stats(FILE *out, const aerovm_machine_t *m);
void cli_print_regs(const aerovm_machine_t *m);

/* cli_loader.c */
uint8_t *cli_read_file(const char *path, size_t *out_len);
bool cli_path_ends(const char *path, const char *suffix);
bool cli_read_image_maybe_gzip(const char *path, uint8_t **out_data, size_t *out_len, bool *out_was_gz);
bool cli_parse_elf64(const uint8_t *buf, size_t len, uint64_t *entry,
                     cli_elf_seg_t *segs, uint32_t *seg_count,
                     uint64_t *min_addr, uint64_t *max_addr,
                     aerovm_arch_t *out_elf_arch);
uint32_t cli_effective_fdt_flags(const cli_opts_t *o);
uint32_t cli_edk2_fdt_flags(const cli_opts_t *o);
bool cli_write_dtb_file(const cli_opts_t *opts);
bool cli_pflash_load_file(aerovm_pflash_t *pf, const char *path, uint32_t ff_region_end);
bool cli_pflash_save_file(const aerovm_pflash_t *pf, const char *path);
bool cli_apply_extra_loads(aerovm_machine_t *m, const cli_opts_t *opts);
#if !defined(AEROVM_MINIMAL)
bool cli_write_fb_ppm(const char *path, aerovm_framebuffer_t *fb);
#endif

/* cli_console.c */
void cli_install_signal_handlers(void);
bool cli_signal_stop_requested(void);
void cli_uart_tx(void *user, uint8_t ch);
void cli_console_tx(void *user, const uint8_t *data, size_t len);
void cli_host_poll_cb(void *user);
#if !defined(_WIN32)
bool cli_console_io_start(cli_console_io_t *io, aerovm_control_t *ctl);
void cli_console_io_stop(cli_console_io_t *io);
#endif
#if !defined(AEROVM_MINIMAL)
bool cli_audio_closed(void *u);
bool cli_audio_write(void *u, const void *pcm, size_t bytes, uint32_t rate, uint32_t ch);
size_t cli_audio_read(void *u, void *pcm, size_t bytes, uint32_t rate, uint32_t ch);
void cli_audio_active(void *u, bool pb, bool cap);
#endif

#endif /* AEROVM_CLI_INTERNAL_H */

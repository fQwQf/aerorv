#ifndef AEROVM_BOARD_H
#define AEROVM_BOARD_H

#include "aerovm/devices.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct aerovm_fdt_config {
    uint64_t ram_base;
    uint64_t ram_size;
    uint64_t initrd_start;
    uint64_t initrd_end;
    const char *bootargs;       /* UTF-8, may be NULL */
    int32_t virtio_blk_count;
    uint32_t flags;             /* AEROVM_FDT_* */
    uint64_t framebuffer_base;
    uint32_t framebuffer_width;
    uint32_t framebuffer_height;
    uint32_t num_harts;         /* clamped to 1..16 */
    const uint8_t *rng_seed;    /* 64 bytes, or NULL for built-in seed */
} aerovm_fdt_config_t;

typedef struct aerovm_machine aerovm_machine_t;
typedef struct aerovm_fdt_writer aerovm_fdt_writer_t;

/* Public FDT v17 node/property writer helpers for self-describing device plugins. */
void aerovm_fdt_begin_node(aerovm_fdt_writer_t *w, const char *name);
void aerovm_fdt_end_node(aerovm_fdt_writer_t *w);
void aerovm_fdt_prop_empty(aerovm_fdt_writer_t *w, const char *name);
void aerovm_fdt_prop_u32(aerovm_fdt_writer_t *w, const char *name, uint32_t value);
void aerovm_fdt_prop_u64(aerovm_fdt_writer_t *w, const char *name, uint64_t value);
void aerovm_fdt_prop_u32_array(aerovm_fdt_writer_t *w, const char *name, const uint32_t *vals, size_t count);
void aerovm_fdt_prop_u64_array(aerovm_fdt_writer_t *w, const char *name, const uint64_t *vals, size_t count);
void aerovm_fdt_prop_reg(aerovm_fdt_writer_t *w, uint64_t base, uint64_t size);
void aerovm_fdt_prop_plic_irq(aerovm_fdt_writer_t *w, uint32_t irq);
void aerovm_fdt_prop_string(aerovm_fdt_writer_t *w, const char *name, const char *value);
void aerovm_fdt_prop_string_list(aerovm_fdt_writer_t *w, const char *name, const char *const *vals, size_t count);

/* Build an FDT v17 blob. Returns a malloc'd buffer (caller frees) or NULL.
 * aerovm_fdt_build_for_machine additionally emits per-hart ISA/MMU traits and
 * invokes emit_fdt() on every attached plugin peripheral. */
uint8_t *aerovm_fdt_build(const aerovm_fdt_config_t *config, size_t *out_len);
uint8_t *aerovm_fdt_build_for_machine(const aerovm_machine_t *machine,
                                       const aerovm_fdt_config_t *config, size_t *out_len);

/* Pure-C SiFive PLIC core (QEMU virt: 63 sources, 2 contexts per hart). */
#define AEROVM_PLIC_NUM_SOURCES 64
#define AEROVM_PLIC_MAX_HARTS   64
#define AEROVM_PLIC_BASE_ADDR   0x0C000000ULL
#define AEROVM_PLIC_SIZE        0x04000000ULL
#define AEROVM_MIP_SEIP         (1ULL << 9)
#define AEROVM_MIP_MEIP         (1ULL << 11)


/* Pure-C platform control loop (UART16550, PLIC dispatch, CLINT time, SBI/ECALL). */
#define AEROVM_CONTROL_DEFAULT_UART 0x10000000ULL
#define AEROVM_CONTROL_DEFAULT_CHUNK 1048576

typedef void (*aerovm_uart_tx_fn)(void *user, uint8_t ch);

typedef struct aerovm_control_options {
    uint64_t uart_base;          /* UART16550 base; ignored when enable_uart is false */
    uint64_t plic_base;          /* PLIC base; ignored when enable_plic is false */
    aerovm_plic_t *external_plic; /* optional caller-owned PLIC */
    int64_t max_steps;
    int32_t chunk_steps;         /* <=0 selects AEROVM_CONTROL_DEFAULT_CHUNK */
    bool enable_uart;
    bool enable_plic;
    aerovm_uart_tx_fn uart_tx;
    void *uart_user;
    /* Optional device-backed platform hooks (NULL keeps the standalone fallback). */
    aerovm_clint_t *external_clint;
    aerovm_clint_dev_t *external_clint_dev; /* multi-hart CLINT device (optional) */
    aerovm_uart_t *external_uart;
    aerovm_syscon_t *external_syscon;
    bool wfi_wait;               /* true: WFI waits/advances for timer/IRQ instead of returning */
    bool live_wallclock;         /* true: drive mtimer from shared host 10 MHz wall clock */
    bool interactive_wait;       /* true: WFI with no pending timer sleeps until host event/IRQ */
} aerovm_control_options_t;

typedef struct aerovm_control_result {
    int exit_code;               /* guest-visible exit status (ecall a0 & 0xff, etc.) */
    int64_t steps_executed;
    uint64_t exit_value;         /* raw a0 / ecall value */
    uint64_t trap_cause;
    uint64_t trap_tval;
    uint64_t trap_pc;
    bool max_steps_reached;
    bool unhandled_mmio;
    bool unhandled_trap;
    bool wfi;
    bool reboot;
} aerovm_control_result_t;

typedef struct aerovm_control aerovm_control_t;

aerovm_control_t *aerovm_control_create(aerovm_machine_t *machine,
                                          const aerovm_control_options_t *options);
void aerovm_control_destroy(aerovm_control_t *control);
aerovm_plic_t *aerovm_control_plic(const aerovm_control_t *control);
aerovm_clint_t *aerovm_control_clint(aerovm_control_t *control);
void aerovm_control_reset(aerovm_control_t *control, uint64_t entry_pc);
int aerovm_control_run(aerovm_control_t *control, aerovm_control_result_t *out);
/* Host-side asynchronous console/control hooks (thread-safe with a running control_run). */
void aerovm_control_request_stop(aerovm_control_t *control);
void aerovm_control_set_console(aerovm_control_t *control, aerovm_uart_t *uart,
                                 aerovm_virtio_console_t *vcon);
size_t aerovm_control_inject_input(aerovm_control_t *control, const void *data, size_t len);
size_t aerovm_control_pending_input(const aerovm_control_t *control);

/* GDB Remote Serial Protocol (RSP) Stub & Host Display/Network Frontends */
typedef struct aerovm_gdb aerovm_gdb_t;
typedef void (*aerovm_host_poll_fn)(void *user);
void aerovm_control_set_gdb(aerovm_control_t *control, aerovm_gdb_t *gdb);
void aerovm_control_set_host_poll(aerovm_control_t *control, aerovm_host_poll_fn fn, void *user);

aerovm_gdb_t *aerovm_gdb_create(aerovm_machine_t *machine, aerovm_control_t *control,
                                  const char *bind_host, uint16_t port, bool freeze_on_start);
void aerovm_gdb_destroy(aerovm_gdb_t *g);
uint16_t aerovm_gdb_port(const aerovm_gdb_t *g);
bool aerovm_gdb_needs_step_hook(const aerovm_gdb_t *g);
int32_t aerovm_gdb_adjust_slice_budget(aerovm_gdb_t *g, uint32_t hart, int32_t chunk);
void aerovm_gdb_after_slice(aerovm_gdb_t *g, uint32_t hart, int64_t steps_executed);

/* Pure-C11 RFB 3.8 / VNC Server & Zero-Build-Dep Dynamic dlopen SDL2 Frontend */
typedef struct aerovm_vnc_server aerovm_vnc_server_t;
typedef struct aerovm_sdl_frontend aerovm_sdl_frontend_t;
bool aerovm_vnc_parse_spec(const char *spec, char *out_host, size_t host_cap, uint16_t *out_port);
aerovm_vnc_server_t *aerovm_vnc_server_create(const char *bind_host, uint16_t port,
                                                aerovm_framebuffer_t *fb,
                                                aerovm_virtio_gpu_t *vgpu,
                                                aerovm_virtio_input_t *kbd,
                                                aerovm_virtio_input_t *ptr);
void aerovm_vnc_server_destroy(aerovm_vnc_server_t *s);
uint16_t aerovm_vnc_server_port(const aerovm_vnc_server_t *s);
void aerovm_vnc_server_poll(aerovm_vnc_server_t *s);

aerovm_sdl_frontend_t *aerovm_sdl_frontend_create(aerovm_control_t *control,
                                                    aerovm_framebuffer_t *fb,
                                                    aerovm_virtio_gpu_t *vgpu,
                                                    aerovm_virtio_input_t *kbd,
                                                    aerovm_virtio_input_t *ptr,
                                                    const char *title);
void aerovm_sdl_frontend_destroy(aerovm_sdl_frontend_t *ui);
void aerovm_sdl_frontend_poll(aerovm_sdl_frontend_t *ui);
bool aerovm_sdl_frontend_write_audio(aerovm_sdl_frontend_t *ui, const void *pcm_s16le, size_t bytes);
void aerovm_sdl_frontend_set_audio_active(aerovm_sdl_frontend_t *ui, bool active);

/* Modular Zero-Overhead Trap-Time RISC-V Semihosting (pruned by --gc-sections when unused) */
typedef struct aerovm_semihost aerovm_semihost_t;
typedef void (*aerovm_semihost_write_fn)(void *user, const uint8_t *data, size_t len, bool is_stderr);

aerovm_semihost_t *aerovm_semihost_create(aerovm_machine_t *machine,
                                           aerovm_control_t *control,
                                           const char *cmdline,
                                           bool allow_host_fs);
void aerovm_semihost_destroy(aerovm_semihost_t *sh);
void aerovm_semihost_set_write_cb(aerovm_semihost_t *sh,
                                   aerovm_semihost_write_fn fn,
                                   void *user);
void aerovm_semihost_reset_exit(aerovm_semihost_t *sh);
bool aerovm_semihost_has_exited(const aerovm_semihost_t *sh);
int aerovm_semihost_exit_code(const aerovm_semihost_t *sh);


#ifdef __cplusplus
}
#endif

#endif /* AEROVM_BOARD_H */

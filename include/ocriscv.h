#ifndef OCRISCV_H
#define OCRISCV_H

/* Pure C core API for the OC-RISC-V RV64GC emulator (no JVM/JNI dependency).
 * Link with libocriscv.a or libocriscv.so and optionally enable the built-in
 * optimizing JIT (enabled by default for each created hart). */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ocriscv_machine ocriscv_machine_t;

typedef struct ocriscv_clint {
    uint64_t mtime;
    uint64_t mtimecmp;
    uint64_t stimecmp;
    int sbi_timer_armed;
    int msip;
    int64_t ticks_per_256_insns; /* < 0 selects live 10 MHz wall-clock time */
} ocriscv_clint_t;

typedef struct ocriscv_slice_result {
    int exit_code;
    int64_t steps_executed;
    uint64_t trap_cause;
    uint64_t trap_tval;
    uint64_t mmio_phys_addr;
    uint32_t mmio_width;
    uint64_t mmio_write_val;
    uint64_t new_mtime;
    uint64_t mip;
    uint64_t stimecmp;
    int timer_valid;
    int sbi_timer_armed;
    int fast_uart_tx;
    uint64_t state_dirty;
} ocriscv_slice_result_t;

/* Exit codes returned by ocriscv_run_slice(). */
#define OCRISCV_EXIT_BUDGET         0
#define OCRISCV_EXIT_ECALL          1
#define OCRISCV_EXIT_SBI_ECALL      2
#define OCRISCV_EXIT_WFI            3
#define OCRISCV_EXIT_UNHANDLED_TRAP 4
#define OCRISCV_EXIT_MMIO_READ      5
#define OCRISCV_EXIT_MMIO_WRITE     6

/* Pure-C FDT v17 builder configuration for the QEMU-virt-compatible platform. */
#define OCRISCV_FDT_VIRTIO_NET       (1U << 0)
#define OCRISCV_FDT_VIRTIO_CONSOLE   (1U << 1)
#define OCRISCV_FDT_VIRTIO_INPUT     (1U << 2)
#define OCRISCV_FDT_VIRTIO_GPU       (1U << 3)
#define OCRISCV_FDT_GFX_ACCEL        (1U << 4)
#define OCRISCV_FDT_OC_BRIDGE        (1U << 5)
#define OCRISCV_FDT_VIRTIO_SCSI      (1U << 6)
#define OCRISCV_FDT_VIRTIO_SOUND     (1U << 7)
#define OCRISCV_FDT_ISA_SB16         (1U << 8)
#define OCRISCV_FDT_EDK2             (1U << 9)
#define OCRISCV_FDT_PFLASH           (1U << 10)
#define OCRISCV_FDT_FW_CFG           (1U << 11)
#define OCRISCV_FDT_GOLDFISH_RTC     (1U << 12)
#define OCRISCV_FDT_PCI_ECAM         (1U << 13)

typedef struct ocriscv_fdt_config {
    uint64_t ram_base;
    uint64_t ram_size;
    uint64_t initrd_start;
    uint64_t initrd_end;
    const char *bootargs;       /* UTF-8, may be NULL */
    int32_t virtio_blk_count;
    uint32_t flags;             /* OCRISCV_FDT_* */
    uint64_t framebuffer_base;
    uint32_t framebuffer_width;
    uint32_t framebuffer_height;
    uint32_t num_harts;         /* clamped to 1..8 */
    const uint8_t *rng_seed;    /* 64 bytes, or NULL for built-in seed */
} ocriscv_fdt_config_t;

/* Build an FDT v17 blob. Returns a malloc'd buffer (caller frees) or NULL. */
uint8_t *ocriscv_fdt_build(const ocriscv_fdt_config_t *config, size_t *out_len);

/* Pure-C SiFive PLIC core (QEMU virt: 63 sources, 2 contexts per hart). */
#define OCRISCV_PLIC_NUM_SOURCES 64
#define OCRISCV_PLIC_MAX_HARTS   8
#define OCRISCV_PLIC_BASE_ADDR   0x0C000000ULL
#define OCRISCV_PLIC_SIZE        0x04000000ULL
#define OCRISCV_MIP_SEIP         (1ULL << 9)
#define OCRISCV_MIP_MEIP         (1ULL << 11)

typedef struct ocriscv_plic ocriscv_plic_t;

ocriscv_plic_t *ocriscv_plic_create(int num_harts);
void ocriscv_plic_destroy(ocriscv_plic_t *plic);
int ocriscv_plic_num_harts(const ocriscv_plic_t *plic);
int ocriscv_plic_num_contexts(const ocriscv_plic_t *plic);
uint64_t ocriscv_plic_state_version(const ocriscv_plic_t *plic);
void ocriscv_plic_note_attach(ocriscv_plic_t *plic);
void ocriscv_plic_set_irq_level(ocriscv_plic_t *plic, int irq, bool high);
bool ocriscv_plic_is_irq_pending(const ocriscv_plic_t *plic, int irq);
bool ocriscv_plic_irq_level(const ocriscv_plic_t *plic, int irq);
bool ocriscv_plic_has_pending_for_context(const ocriscv_plic_t *plic, int ctx);
uint64_t ocriscv_plic_pending_mip_bits(const ocriscv_plic_t *plic, int hart);
uint64_t ocriscv_plic_last_mip_bits(const ocriscv_plic_t *plic, int hart);
void ocriscv_plic_set_last_mip_bits(ocriscv_plic_t *plic, int hart, uint64_t bits);
uint32_t ocriscv_plic_read8(ocriscv_plic_t *plic, uint64_t offset);
uint32_t ocriscv_plic_read16(ocriscv_plic_t *plic, uint64_t offset);
uint32_t ocriscv_plic_read32(ocriscv_plic_t *plic, uint64_t offset);
uint64_t ocriscv_plic_read64(ocriscv_plic_t *plic, uint64_t offset);
void ocriscv_plic_write8(ocriscv_plic_t *plic, uint64_t offset, uint32_t value);
void ocriscv_plic_write16(ocriscv_plic_t *plic, uint64_t offset, uint32_t value);
void ocriscv_plic_write32(ocriscv_plic_t *plic, uint64_t offset, uint32_t value);
void ocriscv_plic_write64(ocriscv_plic_t *plic, uint64_t offset, uint64_t value);
void ocriscv_plic_reset(ocriscv_plic_t *plic);
void ocriscv_plic_export_state(const ocriscv_plic_t *plic, uint32_t priorities[64],
                               uint64_t enables[16], uint32_t thresholds[16],
                               uint64_t *levels, uint64_t *pending, uint64_t *claimed);
void ocriscv_plic_import_state(ocriscv_plic_t *plic, const uint32_t priorities[64],
                               const uint64_t enables[16], const uint32_t thresholds[16],
                               uint64_t levels, uint64_t pending, uint64_t claimed);

/* Pure-C platform control loop (UART16550, PLIC dispatch, CLINT time, SBI/ECALL). */
#define OCRISCV_CONTROL_DEFAULT_UART 0x10000000ULL
#define OCRISCV_CONTROL_DEFAULT_CHUNK 1048576

typedef void (*ocriscv_uart_tx_fn)(void *user, uint8_t ch);

typedef struct ocriscv_control_options {
    uint64_t uart_base;          /* UART16550 base; ignored when enable_uart is false */
    uint64_t plic_base;          /* PLIC base; ignored when enable_plic is false */
    ocriscv_plic_t *external_plic; /* optional caller-owned PLIC */
    int64_t max_steps;
    int32_t chunk_steps;         /* <=0 selects OCRISCV_CONTROL_DEFAULT_CHUNK */
    bool enable_uart;
    bool enable_plic;
    ocriscv_uart_tx_fn uart_tx;
    void *uart_user;
} ocriscv_control_options_t;

typedef struct ocriscv_control_result {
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
} ocriscv_control_result_t;

typedef struct ocriscv_control ocriscv_control_t;

ocriscv_control_t *ocriscv_control_create(ocriscv_machine_t *machine,
                                          const ocriscv_control_options_t *options);
void ocriscv_control_destroy(ocriscv_control_t *control);
ocriscv_plic_t *ocriscv_control_plic(const ocriscv_control_t *control);
ocriscv_clint_t *ocriscv_control_clint(ocriscv_control_t *control);
void ocriscv_control_reset(ocriscv_control_t *control, uint64_t entry_pc);
int ocriscv_control_run(ocriscv_control_t *control, ocriscv_control_result_t *out);

/* Lifecycle */
ocriscv_machine_t *ocriscv_create(uint64_t ram_base, uint64_t ram_size, uint32_t num_harts);
void ocriscv_destroy(ocriscv_machine_t *machine);
uint32_t ocriscv_num_harts(const ocriscv_machine_t *machine);
void ocriscv_reset(ocriscv_machine_t *machine, uint32_t hart, uint64_t entry_pc);

/* Sparse physical RAM access */
bool ocriscv_ram_read(const ocriscv_machine_t *machine, uint64_t phys_addr, void *dst, size_t len);
bool ocriscv_ram_write(ocriscv_machine_t *machine, uint64_t phys_addr, const void *src, size_t len);
bool ocriscv_ram_zero(ocriscv_machine_t *machine, uint64_t phys_addr, size_t len);

/* Per-hart architectural state helpers */
uint64_t ocriscv_get_reg(const ocriscv_machine_t *machine, uint32_t hart, uint32_t index);
void ocriscv_set_reg(ocriscv_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value);
uint64_t ocriscv_get_pc(const ocriscv_machine_t *machine, uint32_t hart);
void ocriscv_set_pc(ocriscv_machine_t *machine, uint32_t hart, uint64_t pc);
void ocriscv_set_privilege(ocriscv_machine_t *machine, uint32_t hart, int privilege);

/* JIT control */
void ocriscv_set_jit_enabled(ocriscv_machine_t *machine, bool enabled);
bool ocriscv_is_jit_active(const ocriscv_machine_t *machine, uint32_t hart);

/* Execution and MMIO handoff */
int ocriscv_run_slice(ocriscv_machine_t *machine, uint32_t hart, int32_t max_steps,
                      const ocriscv_clint_t *clint, ocriscv_slice_result_t *out);
/* Complete a pending MMIO exit; returns true only if a fault became an unhandled trap. */
bool ocriscv_complete_mmio(ocriscv_machine_t *machine, uint32_t hart, uint64_t read_value,
                           bool fault, uint64_t fault_cause, uint64_t fault_tval);
void ocriscv_advance_pc_after_ecall(ocriscv_machine_t *machine, uint32_t hart);
void ocriscv_set_mip(ocriscv_machine_t *machine, uint32_t hart, uint64_t mip);
void ocriscv_update_mip_bits(ocriscv_machine_t *machine, uint32_t hart,
                             uint64_t set_bits, uint64_t clear_bits);
uint64_t ocriscv_get_mip(const ocriscv_machine_t *machine, uint32_t hart);

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_H */

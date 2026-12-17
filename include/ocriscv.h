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
uint64_t ocriscv_get_mip(const ocriscv_machine_t *machine, uint32_t hart);

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_H */

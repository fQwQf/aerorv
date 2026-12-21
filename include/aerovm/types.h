#ifndef AEROVM_TYPES_H
#define AEROVM_TYPES_H

#define AEROVM_VERSION_MAJOR 0
#define AEROVM_VERSION_MINOR 4
#define AEROVM_VERSION_PATCH 0
#define AEROVM_VERSION_STRING "0.4.0"

#ifndef AEROVM_ARCH_TYPES_DEFINED
#define AEROVM_ARCH_TYPES_DEFINED
typedef enum aerovm_arch {
    AEROVM_ARCH_RISCV64     = 0,
    AEROVM_ARCH_LOONGARCH64 = 1
} aerovm_arch_t;
#endif /* AEROVM_ARCH_TYPES_DEFINED */

/* Pure C core API for the AeroVM Multi-ISA (RISC-V & LoongArch64) VMM.
 * Link with libaerovm.a or libaerovm.so and optionally enable the built-in
 * optimizing JIT (enabled by default for each created hart). */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "aerovm_h264.h"
#include "aerovm_opus.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct aerovm_machine aerovm_machine_t;

typedef struct aerovm_clint {
    uint64_t mtime;
    uint64_t mtimecmp;
    uint64_t stimecmp;
    int sbi_timer_armed;
    int msip;
    int64_t ticks_per_256_insns; /* < 0 selects live 10 MHz wall-clock time */
} aerovm_clint_t;

typedef struct aerovm_slice_result {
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
} aerovm_slice_result_t;

/* Exit codes returned by aerovm_run_slice(). */
#define AEROVM_EXIT_BUDGET         0
#define AEROVM_EXIT_ECALL          1
#define AEROVM_EXIT_SBI_ECALL      2
#define AEROVM_EXIT_WFI            3
#define AEROVM_EXIT_UNHANDLED_TRAP 4
#define AEROVM_EXIT_MMIO_READ      5
#define AEROVM_EXIT_MMIO_WRITE     6

/* Cross-hart remote fence request bits for aerovm_enqueue_rfence(). */
#define AEROVM_RFENCE_FENCE_I         (1U << 0)
#define AEROVM_RFENCE_SFENCE_VMA_ALL  (1U << 1)
#define AEROVM_RFENCE_SFENCE_VMA_VA   (1U << 2)

/* Pure-C FDT v17 builder configuration for the QEMU-virt-compatible platform. */
#define AEROVM_FDT_VIRTIO_NET       (1U << 0)
#define AEROVM_FDT_VIRTIO_CONSOLE   (1U << 1)
#define AEROVM_FDT_VIRTIO_INPUT     (1U << 2)
#define AEROVM_FDT_VIRTIO_GPU       (1U << 3)
#define AEROVM_FDT_GFX_ACCEL        (1U << 4)
#define AEROVM_FDT_IPC_BRIDGE        (1U << 5)
#define AEROVM_FDT_VIRTIO_SCSI      (1U << 6)
#define AEROVM_FDT_VIRTIO_SOUND     (1U << 7)
#define AEROVM_FDT_ISA_SB16         (1U << 8)
#define AEROVM_FDT_EDK2             (1U << 9)
#define AEROVM_FDT_PFLASH           (1U << 10)
#define AEROVM_FDT_FW_CFG           (1U << 11)
#define AEROVM_FDT_GOLDFISH_RTC     (1U << 12)
#define AEROVM_FDT_PCI_ECAM         (1U << 13)


#ifdef __cplusplus
}
#endif

#endif /* AEROVM_TYPES_H */

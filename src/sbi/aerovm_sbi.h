/*
 * AeroVM Modular SBI v3.0 Platform Dispatcher & Pluggable Extension Registry
 *
 * Separates SBI protocol state machines and parameter/memory conformance logic
 * away from board scheduling (`aerovm_control.c`) and exposes a zero-recompile
 * dynamic SBI extension registration API for external SoC plugins.
 */
#ifndef AEROVM_SBI_DISPATCH_H
#define AEROVM_SBI_DISPATCH_H

#include "../../include/aerovm.h"
#include "sbi_spec.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Outcome returned by Tier-2 platform SBI dispatch */
typedef enum aerovm_sbi_outcome {
    AEROVM_SBI_OUTCOME_CONTINUE = 0,
    AEROVM_SBI_OUTCOME_HART_STOP = 1,
    AEROVM_SBI_OUTCOME_SHUTDOWN = 2,
    AEROVM_SBI_OUTCOME_REBOOT = 3
} aerovm_sbi_outcome_t;

/* Platform callbacks provided by the host board controller (aerovm_control_t) */
typedef struct aerovm_sbi_platform_ops {
    void *platform_user;
    aerovm_clint_t *(*get_hart_clint)(void *platform_user, uint32_t hart);
    void (*console_putc)(void *platform_user, uint8_t ch);
    int  (*console_getc)(void *platform_user);
    void (*apply_rfence)(void *platform_user, uint32_t calling_hart,
                         uint32_t selected_hart_mask, uint32_t rfence_flags,
                         uint64_t start_addr, uint64_t size);
    void (*on_hart_started)(void *platform_user, uint32_t target_hart);
    void (*on_hart_stopped)(void *platform_user, uint32_t stopped_hart);
} aerovm_sbi_platform_ops_t;

/* Validate SBI hart_mask / hart_mask_base according to SBI v3.0 Chapter 3.3:
 *   - hart_mask_base == ~0ULL: selects all harts [0 .. num_harts - 1]
 *   - hart_mask == 0ULL: selects 0 harts (hart_mask_base need not be valid)
 *   - Otherwise every set bit b in hart_mask must satisfy (hart_mask_base + b) < num_harts,
 *     else returns AEROVM_SBI_ERR_INVALID_PARAM (-3). */
int64_t aerovm_sbi_resolve_hart_mask(uint64_t hart_mask, uint64_t hart_mask_base,
                                      uint32_t num_harts, uint32_t *out_selected_mask);

/* Probe whether `eid` is supported by built-in SBI v3.0 or any registered custom SBI extension.
 * Returns 0 if unsupported, or a non-zero probe value (1 for standard extensions). */
uint64_t aerovm_sbi_probe_extension(const aerovm_machine_t *machine, uint64_t eid);

/* Execute a Tier-2 SBI ECALL on `hart` (writes a0/a1, advances or overrides PC, and returns outcome). */
aerovm_sbi_outcome_t aerovm_sbi_dispatch(aerovm_machine_t *machine, uint32_t hart,
                                           const aerovm_sbi_platform_ops_t *ops,
                                           uint64_t *out_exit_value);

#ifdef __cplusplus
}
#endif

#endif /* AEROVM_SBI_DISPATCH_H */

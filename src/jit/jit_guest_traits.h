/*
 * AeroVM JIT Static Guest-ISA Architectural Traits Table
 *
 * Centralizes cold/compile-time guest architectural invariants (exception cause
 * codes, direct-mapped physical address masks, ASID sentinels) so `aerovm_jit.c`
 * operates generically without scattered `ctx->arch == AEROVM_ARCH_*` ternaries.
 */
#ifndef AEROVM_JIT_GUEST_TRAITS_H
#define AEROVM_JIT_GUEST_TRAITS_H

#include "../aerovm_core.h"
#include "../guest/loongarch64/la64_defs.h"

typedef struct aerovm_guest_traits {
    uint64_t cause_fetch_access;
    uint64_t cause_illegal_insn;
    uint64_t cause_fetch_misaligned;
    uint64_t direct_phys_mask;
    bool     mmu_fault_reports_va;
} aerovm_guest_traits_t;

static const aerovm_guest_traits_t k_aerovm_guest_traits[2] = {
    /* [AEROVM_ARCH_RISCV64 = 0] */
    {
        .cause_fetch_access     = RV_CAUSE_INSN_ACCESS_FAULT,
        .cause_illegal_insn     = RV_CAUSE_ILLEGAL_INSN,
        .cause_fetch_misaligned = RV_CAUSE_INSN_MISALIGNED,
        .direct_phys_mask       = ~0ULL,
        .mmu_fault_reports_va   = false,
    },
    /* [AEROVM_ARCH_LOONGARCH64 = 1] */
    {
        .cause_fetch_access     = LA64_CAUSE_ADEF,
        .cause_illegal_insn     = LA64_EXCCODE_INE,
        .cause_fetch_misaligned = LA64_CAUSE_ADEF,
        .direct_phys_mask       = LA64_PHYS_MASK,
        .mmu_fault_reports_va   = true,
    },
};

static inline const aerovm_guest_traits_t *jit_guest_traits(const aerovm_cpu_t *ctx) {
    return &k_aerovm_guest_traits[(ctx->arch == AEROVM_ARCH_LOONGARCH64) ? 1U : 0U];
}

#endif /* AEROVM_JIT_GUEST_TRAITS_H */

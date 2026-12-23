/*
 * Pass 310 (`coalesce-store-burst`): Same-Base Contiguous Store SoftMMU Coalescing
 *
 * Thin specialization over shared `jit_pass_coalesce_mem_burst` (`jit_pass_helpers.h`)
 * covering RISC-V 64 (`SB..SD`) and LoongArch64 (`ST.{B..D}`, `STPTR.{W,D}`).
 */
#ifndef AEROVM_JIT_PASS_STORE_BURST_H
#define AEROVM_JIT_PASS_STORE_BURST_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_store_burst(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    return jit_pass_coalesce_mem_burst(ctx, true, 16U);
}

#endif /* AEROVM_JIT_PASS_STORE_BURST_H */

/*
 * Pass 300 (`coalesce-load-burst`): Same-Base Contiguous Load SoftMMU Coalescing
 *
 * Thin specialization over shared `jit_pass_coalesce_mem_burst` (`jit_pass_helpers.h`)
 * covering RISC-V 64 (`LB..LD/LWU`) and LoongArch64 (`LD.{B..WU}`, `LDPTR.{W,D}`).
 */
#ifndef AEROVM_JIT_PASS_LOAD_BURST_H
#define AEROVM_JIT_PASS_LOAD_BURST_H

#include "jit_pass_helpers.h"

static inline uint32_t jit_pass_run_load_burst(aerovm_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    return jit_pass_coalesce_mem_burst(ctx, false, 12U);
}

#endif /* AEROVM_JIT_PASS_LOAD_BURST_H */

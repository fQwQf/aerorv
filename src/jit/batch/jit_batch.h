/*
 * OC-RISC-V Unified JIT Batch-Loop Descriptors & Metadata Packing
 *
 * Shared across frontend loop matchers (jit_batch_match.h), architecture
 * backends (x86_64 & AArch64), and runtime execution kernels (jit_batch_exec.h).
 */
#ifndef OCRISCV_JIT_BATCH_H
#define OCRISCV_JIT_BATCH_H

#include <stdbool.h>
#include <stdint.h>

/* Guest memset (kind=1) / memcpy (kind=2) self-loop descriptor. */
typedef struct {
    uint8_t  kind;       /* 1 = memset, 2 = memcpy */
    uint8_t  shift;      /* element width = 1 << shift (0..3) */
    uint8_t  dst_reg;    /* destination / advancing pointer GPR */
    uint8_t  src_reg;    /* source pointer GPR for memcpy, 0 for memset */
    uint8_t  val_reg;    /* memset value GPR or memcpy temporary GPR */
    uint8_t  count_reg;  /* down-counter GPR */
    uint8_t  _pad[2];
    uint64_t exit_pc;    /* fallthrough PC when counter reaches zero */
} jit_mem_loop_t;

static inline uint64_t jit_mem_loop_meta(const jit_mem_loop_t *ml, uint32_t tb_count) {
    return (uint64_t)(tb_count & 0xFFFFU) |
           ((uint64_t)ml->kind << 16) |
           ((uint64_t)ml->shift << 24) |
           ((uint64_t)ml->dst_reg << 32) |
           ((uint64_t)ml->src_reg << 40) |
           ((uint64_t)ml->val_reg << 48) |
           ((uint64_t)ml->count_reg << 56);
}

/* Guest strlen / memchr tight byte-scan self-loop descriptor.
 * Matches both post-increment (`lb/lbu tmp, imm(ptr); addi ptr, ptr, 1; bne tmp, needle, loop`)
 * and pre-increment (`addi ptr, ptr, 1; lb/lbu tmp, imm(ptr); bne tmp, needle, loop`).
 * On iteration t >= 0: loads byte at `(ptr_0 + load_bias) + t`, sets `ptr = ptr_0 + t + 1`,
 * sets `tmp = sign_or_zero_ext(byte)`, and exits to `exit_pc` when `tmp == regs[needle_reg]`.
 */
typedef struct {
    uint8_t  ptr_reg;
    uint8_t  tmp_reg;
    uint8_t  needle_reg; /* 0 for strlen (`bnez tmp`), or 1..31 for byte search */
    uint8_t  is_signed;  /* 1 = lb, 0 = lbu */
    int32_t  load_bias;  /* effective byte offset from initial ptr_0 on iteration 0 */
    uint64_t exit_pc;
} jit_scan_loop_t;

static inline uint64_t jit_scan_loop_meta(const jit_scan_loop_t *sl, uint32_t tb_count) {
    uint32_t bias_u32 = (uint32_t)sl->load_bias;
    return (uint64_t)(tb_count & 0xFFFFU) |
           ((uint64_t)(sl->ptr_reg & 31U) << 16) |
           ((uint64_t)(sl->tmp_reg & 31U) << 21) |
           ((uint64_t)(sl->needle_reg & 31U) << 26) |
           ((uint64_t)(sl->is_signed & 1U) << 31) |
           ((uint64_t)bias_u32 << 32);
}

#endif /* OCRISCV_JIT_BATCH_H */

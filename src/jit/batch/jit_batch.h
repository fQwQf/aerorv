/*
 * AeroVM Unified JIT Batch-Loop Descriptors & Metadata Packing
 *
 * Shared across frontend loop matchers (jit_batch_match.h), architecture
 * backends (x86_64 & AArch64), and runtime execution kernels (jit_batch_exec.h).
 */
#ifndef AEROVM_JIT_BATCH_H
#define AEROVM_JIT_BATCH_H

#include <stdbool.h>
#include <stdint.h>

/* Guest memset / memcpy / causal-LZ77 delta-copy self-loop descriptor:
 *   kind 1   : down-counted memset
 *   kind 2/3 : down-counted memcpy (2 = zero-ext last_val, 3 = sign-ext last_val)
 *   kind 4/5 : pointer-limit single/unrolled memset (4 = bne, 5 = bltu)
 *   kind 6/7 : single-pointer invariant-delta byte copy (`dst[t] = (ptr+delta)[t]`; 6 = bne, 7 = bltu)
 */
typedef struct {
    uint8_t  kind;
    uint8_t  shift;      /* element width = 1 << shift (0..3) */
    uint8_t  dst_reg;    /* destination / advancing pointer GPR */
    uint8_t  src_reg;    /* source pointer GPR, stride_shift (kind 4/5), or delta_reg (kind 6/7) */
    uint8_t  val_reg;    /* memset value GPR or memcpy temporary GPR */
    uint8_t  count_reg;  /* down-counter GPR or pointer limit end_reg */
    uint8_t  atmp_reg;   /* optional distinct address temp GPR for RV64 kind 6/7 (0 if same as val_reg) */
    uint8_t  flags;      /* kind 6/7: bit0 = is_signed_lb, bit1 = add_after_inc */
    int8_t   ld_bias;    /* kind 6/7: initial load byte offset (-32..+31) */
    int8_t   st_bias;    /* kind 6/7: initial store byte offset (-32..+31) */
    uint64_t exit_pc;    /* fallthrough PC when loop terminates */
} jit_mem_loop_t;

static inline uint64_t jit_mem_loop_meta(const jit_mem_loop_t *ml, uint32_t tb_count) {
    if (ml->kind == 6U || ml->kind == 7U) {
        uint64_t ldb = (uint64_t)((uint32_t)(int32_t)ml->ld_bias & 0x3FU);
        uint64_t stb = (uint64_t)((uint32_t)(int32_t)ml->st_bias & 0x3FU);
        return (uint64_t)(tb_count & 0xFFFFU) |
               ((uint64_t)ml->kind << 16) |
               ((uint64_t)(ml->atmp_reg & 31U) << 24) |
               ((uint64_t)(ml->flags & 3U) << 29) |
               ((uint64_t)(ml->dst_reg & 31U) << 32) |
               ((uint64_t)(ml->src_reg & 31U) << 37) |
               ((uint64_t)(ml->val_reg & 31U) << 42) |
               ((uint64_t)(ml->count_reg & 31U) << 47) |
               (ldb << 52) |
               (stb << 58);
    }
    return (uint64_t)(tb_count & 0xFFFFU) |
           ((uint64_t)ml->kind << 16) |
           ((uint64_t)ml->shift << 24) |
           ((uint64_t)ml->dst_reg << 32) |
           ((uint64_t)ml->src_reg << 40) |
           ((uint64_t)ml->val_reg << 48) |
           ((uint64_t)ml->count_reg << 56);
}

/* Guest strlen / memchr tight byte-scan self-loop descriptor. */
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

/* N-way unrolled contiguous memcpy self-loop descriptor (`N in {2, 4, 8}`, e.g. musl & Linux kernel). */
typedef struct {
    uint8_t  unroll_log2; /* 1 -> N=2, 2 -> N=4, 3 -> N=8 */
    uint8_t  shift;       /* elem_width = 1 << shift (0..3) */
    uint8_t  is_signed;   /* 1 = lb/lh/lw sign-ext scratch GPRs, 0 = zero-ext/64b */
    uint8_t  cmp_is_dst;  /* 0 = branch compares src_reg, 1 = branch compares dst_reg */
    uint8_t  is_bltu;     /* 0 = bne, 1 = bltu */
    uint8_t  partial_tail;/* 1 when >4 live scratch GPRs (N=8): run total_iters-1 & finish 1 iter natively */
    uint8_t  src_reg;
    uint8_t  dst_reg;
    uint8_t  end_reg;
    uint8_t  tmp_regs[4]; /* for N<=4: final GPR holding slot s (0 if overwritten by higher slot) */
    int8_t   ld_bias;
    int8_t   st_bias;
    uint64_t exit_pc;
} jit_unrolled_memcpy_t;

static inline uint64_t jit_unrolled_memcpy_meta(const jit_unrolled_memcpy_t *um) {
    return (uint64_t)(um->src_reg & 31U) |
           ((uint64_t)(um->dst_reg & 31U) << 5) |
           ((uint64_t)(um->end_reg & 31U) << 10) |
           ((uint64_t)(um->tmp_regs[0] & 31U) << 15) |
           ((uint64_t)(um->tmp_regs[1] & 31U) << 20) |
           ((uint64_t)(um->tmp_regs[2] & 31U) << 25) |
           ((uint64_t)(um->tmp_regs[3] & 31U) << 30) |
           ((uint64_t)(um->unroll_log2 & 3U) << 35) |
           ((uint64_t)(um->shift & 3U) << 37) |
           ((uint64_t)(um->is_signed & 1U) << 39) |
           ((uint64_t)(um->cmp_is_dst & 1U) << 40) |
           ((uint64_t)(um->is_bltu & 1U) << 41) |
           ((uint64_t)(um->partial_tail & 1U) << 42) |
           ((uint64_t)(uint8_t)um->ld_bias << 48) |
           ((uint64_t)(uint8_t)um->st_bias << 56);
}

/* Dual-pointer & bounded-indexed SIMD byte-equality prefix-match loop descriptor (`batch-prefix-cmp`):
 *   form 1 : 5-insn dual-pointer `lb/lbu c1, off1(p1); lb/lbu c2, off2(p2); addi p1,1; addi p2,1; beq c1,c2,loop`
 *   form 2 : 6-insn bounded 32b-zext indexed `++len; beq len,lim,exit_lim; zext32(len); ldx c1; ldx c2; beq c1,c2,loop` (Bt4)
 *   form 3 : 5-insn bounded 64b indexed `ldx c1; ldx c2; addi idx,1; bne c1,c2,exit_mis; bne idx,lim,loop` (memcmp)
 */
typedef struct {
    uint8_t  form;         /* 1, 2, or 3 */
    uint8_t  is_signed;    /* 1 = lb, 0 = lbu */
    uint8_t  is_32bit_inc; /* form 2: 1 = addiw, 0 = addi */
    uint8_t  r_a;          /* p1 (form 1) or base1 (form 2/3) */
    uint8_t  r_b;          /* p2 (form 1) or base2 (form 2/3) */
    uint8_t  c1_r;
    uint8_t  c2_r;
    uint8_t  len_r;        /* form 2/3 index/len counter GPR */
    uint8_t  lim_r;        /* form 2/3 limit GPR */
    uint8_t  idx_r;        /* form 2 distinct zext GPR (0 if clobbered by c2_r) */
    int8_t   bias1;        /* form 1 */
    int8_t   bias2;        /* form 1 */
    uint64_t exit_pc;
} jit_prefix_cmp_t;

static inline uint64_t jit_prefix_cmp_meta(const jit_prefix_cmp_t *pc, uint32_t tb_count) {
    return (uint64_t)(pc->form & 7U) |
           ((uint64_t)(pc->is_signed & 1U) << 3) |
           ((uint64_t)(pc->is_32bit_inc & 1U) << 4) |
           ((uint64_t)(pc->r_a & 31U) << 5) |
           ((uint64_t)(pc->r_b & 31U) << 10) |
           ((uint64_t)(pc->c1_r & 31U) << 15) |
           ((uint64_t)(pc->c2_r & 31U) << 20) |
           ((uint64_t)(pc->len_r & 31U) << 25) |
           ((uint64_t)(pc->lim_r & 31U) << 30) |
           ((uint64_t)(pc->idx_r & 31U) << 35) |
           ((uint64_t)(uint8_t)pc->bias1 << 40) |
           ((uint64_t)(uint8_t)pc->bias2 << 48) |
           ((uint64_t)(tb_count & 0xFFU) << 56);
}

#endif /* AEROVM_JIT_BATCH_H */

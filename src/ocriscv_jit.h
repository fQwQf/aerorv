#ifndef OCRISCV_JIT_H
#define OCRISCV_JIT_H

#include "ocriscv_native.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__x86_64__) || defined(_M_X64)
#define RV_JIT_SUPPORTED 1
#else
#define RV_JIT_SUPPORTED 0
#endif

/* Executable code buffer size (64 MiB — lazy-paged on Linux, holds full Linux kernel + userspace) */
#define RV_JIT_CODE_CAP      (64U * 1024U * 1024U)
#define RV_JIT_MAX_TB_BYTES  24576U

/* Physical-PC Translation Block pool & chained hash table (131,072 TBs) */
#define RV_JIT_MAX_TBS       131072U
#define RV_JIT_PHYS_HT_SIZE  131072U
#define RV_JIT_PHYS_HT_MASK  (RV_JIT_PHYS_HT_SIZE - 1U)

/* O(1) L1 Virtual-PC Jump Cache (16,384 * 32B = 512 KiB, generation-tagged) */
#define RV_JIT_L1_SIZE       16384U
#define RV_JIT_L1_MASK       (RV_JIT_L1_SIZE - 1U)

/* Compact VA code-page filter for selective SFENCE.VMA L1 preservation */
#define RV_JIT_L1_FILTER_SIZE 4096U
#define RV_JIT_L1_FILTER_MASK (RV_JIT_L1_FILTER_SIZE - 1U)

/* Sentinel indicating a TB lies completely within a single 4 KiB physical page */
#define RV_JIT_NO_PAGE2      UINT32_MAX

/* Maximum RV64 instructions translated per Translation Block (<= 127 for imm8 budget cmp) */
#define RV_JIT_MAX_TB_INSNS  96U

/*
 * 32-byte L1 Virtual-PC Jump Cache entry (exact power-of-2 size for fast inline x86_64 shift-5 lookup).
 * Invalidated in O(1) by incrementing ctx->jit_l1_gen (no memset, no full JIT flush!).
 */
typedef struct rv64_l1_entry {
    uint64_t va_pc;       /* offset 0  */
    uint8_t *code;        /* offset 8  */
    uint64_t gen;         /* offset 16 (must equal ctx->jit_l1_gen) */
    uint32_t flags;       /* offset 24 */
    uint16_t insn_count;  /* offset 28 */
    uint16_t _pad;        /* offset 30 */
} rv64_l1_entry_t;

/*
 * Physical-PC Translation Block descriptor (survives SATP switches & SFENCE.VMA!).
 */
typedef struct rv64_tb {
    uint64_t pa_pc;        /* Physical start PC (ram_base + offset) */
    uint64_t va_pc;        /* Virtual start PC (needed for AUIPC/JAL/exception PCs) */
    uint8_t *code;         /* Native x86_64 code entry pointer */
    uint32_t flags;        /* Execution mode flags (priv, Sv39, SUM, MXR, FP, FRM, TSR, TVM, TIME_OK) */
    uint32_t pa_page1;     /* Primary 4 KiB physical RAM page index */
    uint32_t pa_page2;     /* Second 4 KiB physical RAM page index for 0xFFE cross-page TB, else RV_JIT_NO_PAGE2 */
    uint16_t insn_count;   /* Number of RV64 instructions in TB */
    uint8_t  valid;        /* 1 if live, 0 if invalidated by single-page SMC */
    uint8_t  _pad;
    int32_t  next_in_ht;    /* Next TB index in phys_ht bucket, or -1 */
    int32_t  next_on_page1; /* Next TB index on physical page pa_page1, or -1 */
    int32_t  next_on_page2; /* Next TB index on physical page pa_page2, or -1 */
} rv64_tb_t;

typedef int64_t (*rv64_jit_enter_fn)(rv64_cpu_t *ctx, int64_t budget, void *tb_entry);

typedef struct rv64_jit_state {
    uint8_t *code_buf;
    uint32_t code_cap;
    uint32_t code_used;
    uint32_t trampoline_end;
    uint32_t exit_epilogue_off;
    uint32_t tlb_refill_off;
    uint32_t l1_lookup_off;
    rv64_jit_enter_fn enter_fn;

    /* Physical-PC TB pool & hash table */
    rv64_tb_t *tb_pool;
    int32_t   *phys_ht_head;
    uint32_t   tb_alloc_used;

    /* O(1) L1 Virtual-PC Jump Cache & active VA-page filter */
    rv64_l1_entry_t *l1_cache;
    uint8_t l1_va_page_filter[RV_JIT_L1_FILTER_SIZE];

    /* Per-4KiB physical RAM page SMC bitmap & per-page TB lists */
    uint8_t  *code_page_4k;
    int32_t  *page_tb_head;
    uint32_t  code_page_4k_len;

    int32_t  compiled_blocks;
    uint64_t flush_gen;
    uint64_t smc_gen;

    /* Host CPUID feature flags (detected once at JIT init) */
    bool has_bmi2;
    bool has_avx;
    bool has_fma3;
} rv64_jit_state_t;

/* Lifecycle & management */
bool rv64_jit_ensure_init(rv64_cpu_t *ctx);
void rv64_jit_destroy(rv64_cpu_t *ctx);
void rv64_jit_flush(rv64_cpu_t *ctx);
void rv64_jit_invalidate_va_cache(rv64_cpu_t *ctx);
void rv64_jit_invalidate_va_page(rv64_cpu_t *ctx, uint64_t va);
void rv64_jit_invalidate_phys_page(rv64_cpu_t *ctx, uint32_t ram_page_4k);
void rv64_jit_on_ram_resize(rv64_cpu_t *ctx);

/* Execution & introspection */
int64_t rv64_jit_run(rv64_cpu_t *ctx, int64_t budget);
bool rv64_jit_is_active(rv64_cpu_t *ctx);
int32_t rv64_jit_compiled_blocks(const rv64_cpu_t *ctx);

/* Inline targeted SMC check helper for C RAM writers (4 KiB granularity — NEVER wipes unrelated pages!) */
static inline void rv64_jit_smc_write_range(rv64_cpu_t *ctx, uint32_t ram_off, uint32_t len) {
    uint8_t *map = ctx->jit_code_page_4k;
    if (map == NULL || len == 0U || ctx->jit_code_page_4k_len == 0U) {
        return;
    }
    uint32_t p_start = ram_off >> 12;
    if (p_start >= ctx->jit_code_page_4k_len) {
        return;
    }
    uint32_t p_end = (ram_off + len - 1U) >> 12;
    if (p_end >= ctx->jit_code_page_4k_len) {
        p_end = ctx->jit_code_page_4k_len - 1U;
    }
    for (uint32_t p = p_start; p <= p_end; p++) {
        if (map[p] != 0U) {
            rv64_jit_invalidate_phys_page(ctx, p);
        }
    }
}

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_JIT_H */

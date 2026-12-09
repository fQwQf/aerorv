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

/* Executable code buffer size (8 MiB) */
#define RV_JIT_CODE_CAP      (8U * 1024U * 1024U)
#define RV_JIT_MAX_TB_BYTES  24576U

/* Direct-mapped Translation Block cache (power of 2: 16384 * 32B = 512 KiB) */
#define RV_JIT_TB_CACHE_SIZE 16384U
#define RV_JIT_TB_CACHE_MASK (RV_JIT_TB_CACHE_SIZE - 1U)

/* Maximum RV64 instructions translated per Translation Block (<= 127 for imm8 budget cmp) */
#define RV_JIT_MAX_TB_INSNS  96U

/*
 * 32-byte Translation Block descriptor (power-of-2 size for fast inline JALR lookup).
 */
typedef struct rv64_tb {
    uint64_t pc;          /* offset 0  */
    uint64_t satp;        /* offset 8  */
    uint8_t *code;        /* offset 16 */
    uint32_t flags;       /* offset 24 */
    uint16_t insn_count;  /* offset 28 */
    uint8_t  valid;       /* offset 30 */
    uint8_t  _pad;        /* offset 31 */
} rv64_tb_t;

typedef int64_t (*rv64_jit_enter_fn)(rv64_cpu_t *ctx, int64_t budget, void *tb_entry);

typedef struct rv64_jit_state {
    uint8_t *code_buf;
    uint32_t code_cap;
    uint32_t code_used;
    uint32_t trampoline_end;
    uint32_t exit_epilogue_off;
    rv64_jit_enter_fn enter_fn;

    rv64_tb_t *tb_cache;
    uint8_t *code_page_4k;
    uint32_t code_page_4k_len;

    int32_t compiled_blocks;
    uint64_t flush_gen;

    /* Host CPUID feature flags (detected once at JIT init) */
    bool has_bmi2;
    bool has_avx;
    bool has_fma3;
} rv64_jit_state_t;

/* Lifecycle & management */
bool rv64_jit_ensure_init(rv64_cpu_t *ctx);
void rv64_jit_destroy(rv64_cpu_t *ctx);
void rv64_jit_flush(rv64_cpu_t *ctx);
void rv64_jit_on_ram_resize(rv64_cpu_t *ctx);

/* Execution & introspection */
int64_t rv64_jit_run(rv64_cpu_t *ctx, int64_t budget);
bool rv64_jit_is_active(rv64_cpu_t *ctx);
int32_t rv64_jit_compiled_blocks(const rv64_cpu_t *ctx);

/* Inline SMC check helper for C RAM writers (4 KiB granularity) */
static inline void rv64_jit_smc_write_range(rv64_cpu_t *ctx, uint32_t ram_off, uint32_t len) {
    uint8_t *map = ctx->jit_code_page_4k;
    if (map == NULL || len == 0U) {
        return;
    }
    uint32_t p_start = ram_off >> 12;
    uint32_t p_end = (ram_off + len - 1U) >> 12;
    if (p_end >= ctx->jit_code_page_4k_len) {
        p_end = ctx->jit_code_page_4k_len - 1U;
    }
    for (uint32_t p = p_start; p <= p_end; p++) {
        if (map[p] != 0U) {
            rv64_jit_flush(ctx);
            return;
        }
    }
}

#ifdef __cplusplus
}
#endif

#endif /* OCRISCV_JIT_H */

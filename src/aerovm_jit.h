#ifndef AEROVM_JIT_H
#define AEROVM_JIT_H

#include "aerovm_core.h"
#include "aerovm_plugin.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__aarch64__) && (defined(__linux__) || defined(__APPLE__)) && !defined(__AARCH64EB__)
#define RV_JIT_A64 1
/* x18 is the platform-reserved register on Android/macOS and other non-Linux
 * AArch64 ABIs; only reclaim it on standard Linux. */
#if defined(__linux__) && !defined(__ANDROID__)
#define RV_JIT_A64_X18_PIN 1
#else
#define RV_JIT_A64_X18_PIN 0
#endif
#else
#define RV_JIT_A64 0
#define RV_JIT_A64_X18_PIN 0
#endif

#if defined(__x86_64__) || defined(_M_X64)
#define RV_JIT_X64 1
#else
#define RV_JIT_X64 0
#endif

#if RV_JIT_X64 || RV_JIT_A64 || defined(_WIN32) || defined(__linux__) || defined(__APPLE__)
#define RV_JIT_SUPPORTED 1
#else
#define RV_JIT_SUPPORTED 0
#endif

/* Executable code buffer sizes (lazy demand-paged on Linux & Windows; 0 extra RAM when secondary hart unused) */
#if RV_JIT_A64
#define RV_JIT_CODE_CAP           (128U * 1024U * 1024U)
#else
#define RV_JIT_CODE_CAP           (256U * 1024U * 1024U)
#endif
#define RV_JIT_SECONDARY_CODE_CAP (128U * 1024U * 1024U)
#if RV_JIT_A64
/* Allow 255 instructions, including worst-case atomic/vector slow exits. */
#define RV_JIT_MAX_TB_BYTES       262144U
#else
#define RV_JIT_MAX_TB_BYTES       24576U
#endif

/* Dedicated budget-tail TB sub-cache for BUDGET_LT_TB (inside code_buf tail; zero main-cache pollution!).
 * Tail TBs may cover up to RV_JIT_TAIL_MAX_INSNS instructions when the remaining slice budget is
 * smaller than the next full TB, instead of dispatching one 1-insn TB per remaining instruction. */
#define RV_JIT_SS_CODE_CAP     (8U * 1024U * 1024U)
#define RV_JIT_SS_MAX_TB_BYTES 32768U
#define RV_JIT_SS_SIZE         16384U
#define RV_JIT_SS_MASK         (RV_JIT_SS_SIZE - 1U)
#define RV_JIT_TAIL_MAX_INSNS  128U

/* AArch64 Tier-0 cold compilation window and upgrade threshold. */
#define RV_JIT_TIER0_MAX_INSNS 48U
#define RV_JIT_TIER0_HOT       8U
/* Bound traced fall-through TBs so cold code does not bloat compile time. */
#define RV_JIT_TRACE_MAX_INSNS     32U
#define RV_JIT_A64_TRACE_MAX_INSNS RV_JIT_TRACE_MAX_INSNS

/* Per-call-site monomorphic indirect-jump caches (AArch64 jalr inline cache) */
#define RV_JIT_IC_SIZE  32768U

/* Physical-PC Translation Block pool & chained hash table (131,072 TBs) */
#define RV_JIT_MAX_TBS       262144U
#define RV_JIT_PHYS_HT_SIZE  262144U
#define RV_JIT_PHYS_HT_MASK  (RV_JIT_PHYS_HT_SIZE - 1U)

/* O(1) L1 Virtual-PC Jump Cache (32,768 * 32B = 1 MiB, generation-tagged, bit-mixed hash) */
#define RV_JIT_L1_SIZE       32768U
#define RV_JIT_L1_MASK       (RV_JIT_L1_SIZE - 1U)

/* 4-way set-associative bit-mixed 64-bit VPN code-page filter (2048 sets x 4 ways = 8192 slots) */
#define RV_JIT_L1_FILTER_SETS 2048U
#define RV_JIT_L1_FILTER_MASK (RV_JIT_L1_FILTER_SETS - 1U)
#define RV_JIT_L1_FILTER_WAYS 4U

/* Sentinel indicating a TB lies completely within a single 4 KiB physical page */
#define RV_JIT_NO_PAGE2      UINT32_MAX

/* Bit 31 tags a 4 KiB physical page index as belonging to a PFlash ROM/NVRAM slot:
 *   bit 31      = RV_JIT_ROM_PAGE_FLAG
 *   bits 30..28 = PFlash slot index (0..RV_MAX_PFLASH_SLOTS-1)
 *   bits 27..0  = 4 KiB page index within that PFlash slot
 */
#define RV_JIT_ROM_PAGE_FLAG 0x80000000U

/* Cross-page direct chain tracking capacity (grows dynamically up to MAX_CAP) & SATP-to-ID cache */
#define RV_JIT_MAX_CROSS_CHAINS     32768U
#define RV_JIT_MAX_CROSS_CHAINS_CAP 262144U
#define RV_JIT_SATP_CACHE_SETS      64U
#define RV_JIT_SATP_CACHE_MASK      (RV_JIT_SATP_CACHE_SETS - 1U)
#define RV_JIT_SATP_CACHE_SIZE      (RV_JIT_SATP_CACHE_SETS * 4U)

/* Sentinel indicating a physical page has been observed at >1 VA in the same SATP */
#define RV_VA_PAGE_ALIASED          0xFFFFFFFFFFFFFFFEULL

/* Loop SoftMMU site-cache invalid tag (bit 11 set: never equals va & (-4096 | (width - 1))) */
#define RV_JIT_MEM_CACHE_INVALID_TAG 0x800ULL

/* Maximum RV64 instructions translated per built-in Translation Block */
#if RV_JIT_A64
#define RV_JIT_MAX_TB_INSNS  255U
#else
#define RV_JIT_MAX_TB_INSNS  96U
#endif

/*
 * 32-byte L1 Virtual-PC Jump Cache entry (exact power-of-2 size for fast inline x86_64 shift-5 lookup).
 * Tagged with composite 64-bit `(va_gen << 32) | satp_id` so CSRW satp NEVER wipes L1!
 */
typedef struct rv64_l1_entry {
    uint64_t va_pc;       /* offset 0  */
    uint8_t *code;        /* offset 8  */
    uint64_t tag;         /* offset 16 (must equal ctx->jit_l1_tag) */
    uint32_t flags;       /* offset 24 */
    uint16_t insn_count;  /* offset 28; bit 15 marks a cross-page TB */
    uint16_t _pad;        /* offset 30 */
} rv64_l1_entry_t;

/*
 * VA-Independent Physical-PC Translation Block descriptor (survives ASLR, SATP & SFENCE.VMA!).
 */
typedef struct rv64_tb {
    uint64_t pa_pc;        /* Physical start PC (ram_base + offset) */
    uint8_t *code;         /* Native code entry pointer */
    uint32_t flags;        /* Execution mode flags */
    uint32_t pa_page1;     /* Primary 4 KiB physical RAM page index */
    uint32_t pa_page2;     /* Second 4 KiB physical RAM page index for 0xFFE cross-page TB, else RV_JIT_NO_PAGE2 */
    uint16_t insn_count;   /* Number of RV64 instructions in TB */
    uint8_t  valid;        /* 1 if live, 0 if invalidated by single-page SMC */
    uint8_t  tier;         /* 0 = Tier-0 cold compile, 1 = Tier-1 full compile */
    uint16_t hot_hits;     /* Tier-0 execution counter (upgrade trigger) */
    uint16_t l1_slot_meta; /* 0=none, (0x8000|l1_idx)=single L1 slot, 1=multi-slot */
    int32_t  next_in_ht;    /* Next TB index in phys_ht bucket, or -1 */
    int32_t  next_on_page1; /* Next TB index on physical page pa_page1, or -1 */
    int32_t  next_on_page2; /* Next TB index on physical page pa_page2, or -1 */
} rv64_tb_t;

typedef struct rv64_page_va {
    uint64_t tag;     /* Active Sv39/paged jit_l1_tag observing this 4 KiB physical page */
    uint64_t va_page; /* Canonical VA page under tag, or RV_VA_PAGE_ALIASED */
} rv64_page_va_t;

typedef struct rv64_cross_chain {
    uint32_t patch_off;
    uint32_t target_code_off;
    uint64_t source_va_page;
    uint64_t target_va_page;
} rv64_cross_chain_t;

typedef struct rv64_satp_id_entry {
    uint64_t satp;
    uint32_t id;
    uint16_t used;
    uint8_t  shares_kernel_upper; /* 0 = unknown, 1 = matches kernel_pgd_upper, 2 = distinct */
    uint8_t  _pad;
} rv64_satp_id_entry_t;

typedef struct rv64_ss_tb {
    uint64_t pa_pc;
    uint8_t *code;
    uint32_t flags;
    uint32_t pa_page1;
    uint32_t pa_page2;
    uint16_t insn_count;
    uint16_t limit;
    uint64_t smc_gen;
    uint8_t  valid;
    uint8_t  _pad[7];
} rv64_ss_tb_t;

typedef int64_t (*rv64_jit_enter_fn)(aerovm_cpu_t *ctx, int64_t budget, void *tb_entry);

typedef struct rv64_jit_state {
    uint8_t *code_buf;
    uint8_t *writable;
    uint32_t flush_lo[64];
    uint32_t flush_hi[64];
    uint32_t flush_cnt;
    bool     flush_pending;
    uint32_t code_alloc_size;
    uint32_t code_cap;
    uint32_t code_used;
    uint32_t trampoline_end;
    uint32_t exit_epilogue_off;
    uint32_t entry_budget_exit_off;
    uint32_t softmmu_refill_r_off;
    uint32_t softmmu_refill_w_off;
    uint32_t softmmu_refill_w_sc_off;
    uint32_t slow_exit_common_off;
    uint32_t chain_exit_same_off;
    uint32_t chain_exit_cross_off;
    uint32_t chain_l1_cross_off;
    uint32_t l1_lookup_off;
    uint32_t ic_miss_off;
    uint32_t helper_call_off;
    uint32_t helper_call_fast_off;
    uint32_t slow_mem_exit_off;
    rv64_jit_enter_fn enter_fn;

    /* Pluggable host JIT backend binding (zero hot-path indirection in rv64_jit_run) */
    aerovm_jit_code_arena_t     arena;
    const aerovm_jit_backend_t *backend;
    void                        *backend_priv;
    bool                         backend_is_builtin;
    uint64_t                     host_caps;
    uint16_t                     max_tb_insns;
    uint16_t                     retry_insns;
    uint32_t                     max_tb_bytes;
    bool                         supports_tier0;
    bool                         allow_tail_self_loop;
    uint8_t                      tier0_entry_patch_disp;

    /* Dedicated partial-tail TB sub-cache (for 0 < budget < tb->insn_count) */
    uint32_t ss_code_base;
    uint32_t ss_code_used;
    uint8_t  force_tier1;
    rv64_ss_tb_t *ss_table;

    /* Physical-PC TB pool & hash table */
    rv64_tb_t *tb_pool;
    int32_t   *phys_ht_head;
    uint32_t   tb_alloc_used;

    /* O(1) SATP-tagged L1 Virtual-PC Jump Cache & active VA-page filter */
    rv64_l1_entry_t *l1_cache;
    rv64_l1_entry_t *icache;
    uint32_t ic_used;
    uint64_t l1_va_page_filter[RV_JIT_L1_FILTER_SETS][RV_JIT_L1_FILTER_WAYS];
    uint8_t  l1_filter_overflow[RV_JIT_L1_FILTER_SETS];
    uint8_t  ic_page_dirty[2048];
    uint8_t *cross_repatch_cnt;
    uint32_t cross_repatch_len;
    uint64_t cross_chain_vpn_bloom[256];
    bool     has_ic_page_dirty;
    uint32_t l1_super_cnt;
    uint8_t  l1_has_non_2m_super;
    uint8_t  kernel_pgd_valid;
    uint16_t _l1_super_pad;
    uint32_t kernel_satp_id;
    uint64_t high_chain_domain;
    uint64_t l1_super_base[RV_TLB_MAX_SUPER];
    uint64_t l1_super_mask[RV_TLB_MAX_SUPER];
    uint64_t l1_super_bloom[64];
    uint64_t kernel_pgd_upper[256];
    uint64_t va_gen;
    uint32_t next_satp_id;
    uint32_t compile_gpr_mask;
    uint32_t compile_fpr_d_mask;
    bool     compile_has_fp_op;
    rv64_satp_id_entry_t satp_cache[RV_JIT_SATP_CACHE_SIZE];

    /* Cross-page direct jmp rel32 unlink tracker */
    rv64_cross_chain_t *cross_chains;
    uint32_t cross_chain_cnt;
    uint32_t cross_chain_cap;

    /* Per-4KiB physical RAM page local TB lists & per-page VA alias tracker */
    int32_t         *page_tb_head;
    rv64_page_va_t  *page_va;
    uint32_t         page_tb_head_len;

    int32_t  compiled_blocks;
    uint64_t flush_gen;
    uint64_t smc_gen;

    /* Host CPUID feature flags & SMP mode flag (detected once at JIT init) */
    bool is_smp;
    bool is_shared_smp;
    uint8_t ple_poll_window;
    struct rv64_jit_state *shared_owner;
    bool has_bmi2;
    bool has_avx;
    bool has_fma3;
    bool has_sha2;
    bool has_popcnt;
    bool has_lzcnt;
    bool has_tzcnt;

    /* Per-hart L1-hot reusable Pass-1.5 Micro-IR plan buffer (zero 6.7 KB stack probing) */
    aerovm_jit_opt_plan_t scratch_plan;
    uint64_t total_compiled_blocks;
    uint64_t cache_flush_count;
} rv64_jit_state_t;

/* Lifecycle & management */
bool rv64_jit_ensure_init(aerovm_cpu_t *ctx);
void rv64_jit_destroy(aerovm_cpu_t *ctx);
void rv64_jit_destroy_shared(aerovm_vm_core_t *m);
void rv64_jit_flush(aerovm_cpu_t *ctx);
void rv64_jit_invalidate_va_cache(aerovm_cpu_t *ctx);
void rv64_jit_invalidate_va_asid(aerovm_cpu_t *ctx, uint64_t asid);
void rv64_jit_invalidate_va_page(aerovm_cpu_t *ctx, uint64_t va);
void rv64_jit_record_superpage(aerovm_cpu_t *ctx, uint64_t vpn, uint8_t level);
void rv64_jit_record_superpage_mask(aerovm_cpu_t *ctx, uint64_t sbase, uint64_t smask);
void rv64_jit_invalidate_phys_page(aerovm_cpu_t *ctx, uint32_t ram_page_4k);
void rv64_jit_invalidate_shared_phys_page(aerovm_vm_core_t *m, uint32_t ram_page_4k);
void rv64_jit_on_satp_change(aerovm_cpu_t *ctx);
void rv64_jit_on_ram_resize(aerovm_cpu_t *ctx);

/* Execution & introspection */
int64_t rv64_jit_run(aerovm_cpu_t *ctx, int64_t budget, rv64_clint_live_t *clint_live);
bool rv64_jit_is_active(aerovm_cpu_t *ctx);
#if RV_JIT_X64
bool rv64_jit_rel32_alignment_selftest(void);
#endif
int32_t rv64_jit_compiled_blocks(const aerovm_cpu_t *ctx);
uint64_t rv64_jit_total_compiled_blocks(const aerovm_cpu_t *ctx);
uint64_t rv64_jit_cache_flushes(const aerovm_cpu_t *ctx);

/* Optional hook set by boards/aerovm_ext_loader.c so `--jit-backend path/to/plugin.so`
 * can transparently dlopen/LoadLibrary an external JIT backend plugin without
 * adding <dlfcn.h> dependencies to freestanding `aerovm_jit.c` builds. */
typedef bool (*rv64_jit_plugin_load_hook_fn)(const char *path, const char *args);
void rv64_jit_set_plugin_load_hook(rv64_jit_plugin_load_hook_fn hook);

/* Inline targeted SMC check helpers for C RAM writers (4 KiB granularity — cross-hart bitmask aware!) */
static inline void rv64_jit_smc_write_range_machine(aerovm_vm_core_t *m, uint64_t ram_off, uint32_t len) {
    if (m == NULL || len == 0U) {
        return;
    }
    uint64_t *map = m->smc_code_page_4k;
    uint32_t map_len = m->smc_code_page_4k_len;
    if (map == NULL || map_len == 0U) {
        return;
    }
    uint64_t p_start64 = ram_off >> 12;
    if (p_start64 >= (uint64_t)map_len) {
        return;
    }
    uint32_t p_start = (uint32_t)p_start64;
    uint64_t p_end64 = (ram_off + (uint64_t)len - 1ULL) >> 12;
    uint32_t p_end = (p_end64 >= (uint64_t)map_len) ? (map_len - 1U) : (uint32_t)p_end64;
    for (uint32_t p = p_start; p <= p_end; p++) {
        if (__atomic_load_n(&map[p], __ATOMIC_ACQUIRE) != 0U) {
            rv64_smc_notify_write_page(NULL, m, p);
        }
    }
}

static inline void rv64_jit_smc_write_range(aerovm_cpu_t *ctx, uint64_t ram_off, uint32_t len) {
    if (ctx == NULL || ctx->machine == NULL || len == 0U) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t *map = m->smc_code_page_4k;
    uint32_t map_len = m->smc_code_page_4k_len;
    if (map == NULL || map_len == 0U) {
        return;
    }
    uint64_t p_start64 = ram_off >> 12;
    if (p_start64 >= (uint64_t)map_len) {
        return;
    }
    uint32_t p_start = (uint32_t)p_start64;
    uint64_t p_end64 = (ram_off + (uint64_t)len - 1ULL) >> 12;
    uint32_t p_end = (p_end64 >= (uint64_t)map_len) ? (map_len - 1U) : (uint32_t)p_end64;
    for (uint32_t p = p_start; p <= p_end; p++) {
        if (__atomic_load_n(&map[p], __ATOMIC_ACQUIRE) != 0U) {
            rv64_smc_notify_write_page(ctx, m, p);
        }
    }
}

#ifdef __cplusplus
}
#endif

#endif /* AEROVM_JIT_H */

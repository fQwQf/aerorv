/*
 * AeroVM QEMU TCG-Style x86_64 / AArch64 Optimizing Dynamic Binary Translator (JIT v2).
 *
 * AArch64 Linux uses AAPCS64 and separate RW/RX mappings (jit_a64_*.h).
 * x86 targets Linux x86_64 (System V AMD64 ABI, mmap)
 * and Windows x86_64 (Microsoft x64 ABI, VirtualAlloc).
 *
 * Cutting-edge optimizing JIT techniques while maintaining 100% bit-for-bit
 * architectural parity with Pure-Java & JNI C-Interpreter:
 *   1. Two-pass TB compiler (up to 96 insns/TB) with per-TB Dynamic Register
 *      Allocator (5 GPR slots: r9, r10, r11, rsi, rdi + 3 FP slots: xmm3..xmm5)
 *      and Self-Loop Pre-Header Pinning (zero loads/spills/MXCSR inside loops,
 *      pre-decremented budget single-branch back-edge).
 *   2. Intra-TB Constant Propagation & Macro-Op Fusion:
 *      - LUI+ADDI / AUIPC+ADDI / constant ALU / constant load-store address /
 *        constant JALR folding into direct chainable exits
 *      - Compare-and-Branch ZF flag reuse (skipping redundant cmp/test)
 *      - Scaled-Index Address Fusion (SLLI 1/2/3 + ADD -> single x86 LEA)
 *      - Same-page unconditional JAL trace-inlining (incl. leaf calls)
 *   3. Runtime CPUID Specialization (BMI2 shlx/shrx/sarx, AVX/FMA3 vfmadd213*)
 *      + Native SSE2/FMA3 RV64F/D FP translation (exact NaN-boxing, canonical
 *      QNaN, MXCSR IE/ZE -> fcsr.NV/DZ & mstatus.FS dirty parity).
 *   4. Inline RV64A Atomics (LR/SC/AMO.W/D) + 1024-entry Sv39 Software TLB +
 *      16384-entry TB cache + Inline non-trapping hot CSR reads/swaps.
 */

#if defined(__aarch64__) && defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE
#endif
#if defined(__linux__) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE
#endif

#include "host/host_platform.h"
#include "aerovm_jit.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>



#if defined(__GNUC__) || defined(__clang__)
#define JIT_LIKELY(x)   __builtin_expect(!!(x), 1)
#define JIT_UNLIKELY(x) __builtin_expect(!!(x), 0)
#else
#define JIT_LIKELY(x)   (x)
#define JIT_UNLIKELY(x) (x)
#endif

/* Compile-time layout assertions for x86_64 codegen offsets */
_Static_assert(sizeof(rv64_l1_entry_t) == 32, "rv64_l1_entry_t must be 32 bytes for shift-5 indexing");
_Static_assert(offsetof(rv64_l1_entry_t, va_pc) == 0, "rv64_l1_entry_t.va_pc offset");
_Static_assert(offsetof(rv64_l1_entry_t, code) == 8, "rv64_l1_entry_t.code offset");
_Static_assert(offsetof(rv64_l1_entry_t, tag) == 16, "rv64_l1_entry_t.tag offset");
_Static_assert(offsetof(rv64_l1_entry_t, flags) == 24, "rv64_l1_entry_t.flags offset");
_Static_assert(offsetof(rv64_l1_entry_t, insn_count) == 28, "rv64_l1_entry_t.insn_count offset");
_Static_assert(offsetof(aerovm_cpu_t, regs) == 0, "aerovm_cpu_t.regs must be at offset 0");
_Static_assert(sizeof(rv64_softmmu_entry_t) == 16, "rv64_softmmu_entry_t must be 16 bytes");
_Static_assert(offsetof(rv64_softmmu_entry_t, tag) == 0, "rv64_softmmu_entry_t.tag offset");
_Static_assert(offsetof(rv64_softmmu_entry_t, addend) == 8, "rv64_softmmu_entry_t.addend offset");
_Static_assert(RV_JIT_A64 || RV_JIT_MAX_TB_INSNS <= 127U, "RV_JIT_MAX_TB_INSNS must fit in signed int8");

static rv64_jit_plugin_load_hook_fn g_jit_plugin_load_hook = NULL;
void rv64_jit_set_plugin_load_hook(rv64_jit_plugin_load_hook_fn hook) {
    g_jit_plugin_load_hook = hook;
}

uint64_t *aerovm_jit_cpu_regs(void *cpu_ctx) {
    if (cpu_ctx == NULL) return NULL;
    return ((aerovm_cpu_t *)cpu_ctx)->regs;
}

uint8_t *aerovm_jit_cpu_translate_ram(void *cpu_ctx, uint64_t guest_va,
                                       bool is_write, uint32_t *out_page_rem) {
    return rv64_jit_translate_ram((aerovm_cpu_t *)cpu_ctx, guest_va, is_write, out_page_rem);
}

#if RV_JIT_SUPPORTED
#include "jit/jit_os_mem.h"
#include "jit/jit_ir.h"
#include "guest/loongarch64/la64_jit_frontend.h"

#if RV_JIT_A64
#include "jit/host/aarch64/jit_a64_emit.h"
#elif RV_JIT_X64
#include "jit/host/x86_64/x64_emit_inl.h"
#include "jit/host/x86_64/x64_tramp.h"
#else
enum { JIT_MAX_SLOW_STUBS = 256 };
static inline void jit_detect_cpu_features(rv64_jit_state_t *jit) {
    jit->has_sha2 = rv64_host_has_sha2();
    jit->host_caps = jit->has_sha2 ? AEROVM_HOST_CAP_SHA2 : 0ULL;
}
static inline void jit_set_chain(rv64_jit_state_t *jit, uint32_t off, uint32_t target) {
    (void)jit; (void)off; (void)target;
}
#endif

static inline void jit_dispatch_set_chain(rv64_jit_state_t *jit, uint32_t off, uint32_t target) {
    if (JIT_LIKELY(jit->backend_is_builtin)) {
        jit_set_chain(jit, off, target);
    } else if (jit->backend != NULL && jit->backend->patch_chain != NULL) {
        jit->backend->patch_chain(&jit->arena, jit->backend_priv, off, target,
                                  jit->backend->backend_user);
    }
}

/* ============================================================================
 * Lifecycle, Allocation, SATP-Tagging, Cross-Chain Unlinking & Flush
 * ========================================================================== */

static uint32_t calc_code_page_4k_len(uint64_t ram_size) {
    if (ram_size == 0ULL) {
        return 1U;
    }
    uint64_t pages = (ram_size + 4095ULL) >> 12;
    if (pages > 0xFFFFFFFFULL) {
        pages = 0xFFFFFFFFULL;
    }
    return (uint32_t)pages;
}

static inline uint32_t jit_cc_bloom_b1(uint64_t va_page) {
    uint64_t v = va_page >> 12;
    return (uint32_t)(((v * 0x9E3779B97F4A7C15ULL) >> 50) & 16383ULL);
}

static inline uint32_t jit_cc_bloom_b2(uint64_t va_page) {
    uint64_t v = va_page >> 12;
    return (uint32_t)(((v * 0xBF58476D1CE4E5B9ULL) >> 50) & 16383ULL);
}

static inline void jit_cc_bloom_add(rv64_jit_state_t *jit, uint64_t va_page) {
    if (va_page != UINT64_MAX) {
        uint32_t b1 = jit_cc_bloom_b1(va_page);
        uint32_t b2 = jit_cc_bloom_b2(va_page);
        jit->cross_chain_vpn_bloom[b1 >> 6] |= (1ULL << (b1 & 63U));
        jit->cross_chain_vpn_bloom[b2 >> 6] |= (1ULL << (b2 & 63U));
    }
}

static inline bool jit_cc_bloom_may_contain(const rv64_jit_state_t *jit, uint64_t va_page) {
    uint32_t b1 = jit_cc_bloom_b1(va_page);
    uint32_t b2 = jit_cc_bloom_b2(va_page);
    return ((jit->cross_chain_vpn_bloom[b1 >> 6] & (1ULL << (b1 & 63U))) != 0ULL) &&
           ((jit->cross_chain_vpn_bloom[b2 >> 6] & (1ULL << (b2 & 63U))) != 0ULL);
}

static void jit_unlink_cross_chains(rv64_jit_state_t *jit) {
    if (jit == NULL) {
        return;
    }
    if (jit->cross_chain_cnt != 0U) {
        for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
            jit_dispatch_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
        }
        jit->cross_chain_cnt = 0U;
    }
    memset(jit->cross_chain_vpn_bloom, 0, sizeof(jit->cross_chain_vpn_bloom));
}

static void jit_unlink_cross_chains_user_only(rv64_jit_state_t *jit) {
    if (jit == NULL || jit->cross_chain_cnt == 0U) {
        return;
    }
    memset(jit->cross_chain_vpn_bloom, 0, sizeof(jit->cross_chain_vpn_bloom));
    uint32_t out = 0U;
    for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
        uint64_t src_vp = jit->cross_chains[i].source_va_page;
        uint64_t dst_vp = jit->cross_chains[i].target_va_page;
        /* Keep strictly high-half -> high-half kernel chains (both source & target known & >> 63 == 1) */
        bool is_high_kernel = (src_vp != UINT64_MAX) &&
                              ((src_vp >> 63) != 0ULL) &&
                              ((dst_vp >> 63) != 0ULL);
        if (!is_high_kernel) {
            jit_dispatch_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
        } else {
            if (out != i) {
                jit->cross_chains[out] = jit->cross_chains[i];
            }
            jit_cc_bloom_add(jit, src_vp);
            jit_cc_bloom_add(jit, dst_vp);
            out++;
        }
    }
    jit->cross_chain_cnt = out;
}

static void jit_unlink_cross_chains_va_page(rv64_jit_state_t *jit, uint64_t va_page) {
    if (jit == NULL || jit->cross_chain_cnt == 0U) {
        return;
    }
    if (!jit_cc_bloom_may_contain(jit, va_page)) {
        return;
    }
    uint32_t out = 0U;
    for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
        if (jit->cross_chains[i].target_va_page == va_page ||
            jit->cross_chains[i].source_va_page == va_page) {
            jit_dispatch_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
        } else {
            if (out != i) {
                jit->cross_chains[out] = jit->cross_chains[i];
            }
            out++;
        }
    }
    jit->cross_chain_cnt = out;
}

static uint32_t jit_alloc_fresh_satp_id(rv64_jit_state_t *jit) {
    uint32_t new_id = ++jit->next_satp_id;
    if (JIT_UNLIKELY(new_id == 0U)) {
        jit->va_gen++;
        if (jit->va_gen == 0ULL) {
            memset(jit->l1_cache, 0, RV_JIT_L1_SIZE * sizeof(rv64_l1_entry_t));
            if (jit->icache != NULL) {
                memset(jit->icache, 0, RV_JIT_IC_SIZE * sizeof(rv64_l1_entry_t));
            }
            jit->va_gen = 1ULL;
        }
        memset(jit->satp_cache, 0, sizeof(jit->satp_cache));
        jit->kernel_pgd_valid = 0U;
        jit->kernel_satp_id = 0U;
        jit->high_chain_domain = 0ULL;
        new_id = ++jit->next_satp_id;
    }
    return new_id;
}

static rv64_satp_id_entry_t *jit_lookup_or_insert_satp(rv64_jit_state_t *jit, uint64_t satp) {
    if (!rv64_satp_mode_is_paged((uint32_t)((satp >> 60) & 0xFULL))) {
        return NULL;
    }
    /* 64 sets x 4 ways set-associative SATP-to-ID cache */
    uint32_t set_base = (uint32_t)(((satp ^ (satp >> 12) ^ (satp >> 24) ^ (satp >> 44)) &
                                    (uint64_t)RV_JIT_SATP_CACHE_MASK) << 2);
    for (uint32_t w = 0U; w < 4U; w++) {
        rv64_satp_id_entry_t *e = &jit->satp_cache[set_base + w];
        if (e->used && e->satp == satp) {
            return e;
        }
    }
    uint32_t new_id = jit_alloc_fresh_satp_id(jit);
    uint32_t victim = set_base + (new_id & 3U);
    for (uint32_t w = 0U; w < 4U; w++) {
        if (!jit->satp_cache[set_base + w].used) {
            victim = set_base + w;
            break;
        }
    }
    rv64_satp_id_entry_t *ve = &jit->satp_cache[victim];
    ve->satp = satp;
    ve->id = new_id;
    ve->used = 1U;
    ve->shares_kernel_upper = 0U;
    return ve;
}

static uint32_t jit_get_satp_id(rv64_jit_state_t *jit, uint64_t satp) {
    rv64_satp_id_entry_t *e = jit_lookup_or_insert_satp(jit, satp);
    return (e != NULL) ? e->id : 0U;
}

static bool jit_rv64_satp_shares_kernel_upper(const aerovm_cpu_t *ctx, rv64_jit_state_t *jit,
                                              uint64_t satp, rv64_satp_id_entry_t *ent) {
    if (ctx->has_nonglobal_high_exec != 0U ||
        ((satp >> 60) & 0xFULL) != (uint64_t)RV_SATP_MODE_SV39 || ent == NULL) {
        return false;
    }
    if (!jit->kernel_pgd_valid) {
        if (ctx->privilege != RV_PRIV_S || (ctx->pc >> 63) == 0ULL) {
            return false;
        }
        uint64_t root_pa = (satp & RV_PPN_MASK) << 12;
        const uint8_t *hp = rv64_ram_host_page_ro(ctx, root_pa);
        if (hp == NULL) {
            return false;
        }
        memcpy(jit->kernel_pgd_upper, hp + 2048U, 2048U);
        if (jit->kernel_satp_id == 0U) {
            jit->kernel_satp_id = jit_alloc_fresh_satp_id(jit);
        }
        jit->kernel_pgd_valid = 1U;
        ent->shares_kernel_upper = 1U;
        return true;
    }
    if (ent->shares_kernel_upper == 0U) {
        uint64_t root_pa = (satp & RV_PPN_MASK) << 12;
        const uint8_t *hp = rv64_ram_host_page_ro(ctx, root_pa);
        if (hp != NULL && memcmp(hp + 2048U, jit->kernel_pgd_upper, 2048U) == 0) {
            ent->shares_kernel_upper = 1U;
        } else {
            ent->shares_kernel_upper = 2U;
        }
    }
    return ent->shares_kernel_upper == 1U;
}

static inline void jit_update_l1_tag(aerovm_cpu_t *ctx) {
    rv64_jit_state_t *jit = ctx->jit;
    if (jit == NULL) {
        return;
    }
    uint32_t low_id = 0U;
    uint32_t high_id = 0U;
    uint64_t domain = 0ULL;

    if (JIT_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        low_id = jit_get_satp_id(jit, aerovm_la64_mmu_context_key(ctx));
        high_id = low_id;
        uint64_t kkey = aerovm_la64_kernel_mmu_key(ctx);
        if (kkey != 0ULL) {
            uint32_t kid = jit_get_satp_id(jit, kkey);
            domain = (jit->va_gen << 32) | (uint64_t)kid;
            if ((ctx->la64.crmd & LA64_CRMD_PLV_MASK) == LA64_PLV0) {
                high_id = kid;
            }
        }
    } else if (ctx->privilege != RV_PRIV_M) {
        rv64_satp_id_entry_t *ent = jit_lookup_or_insert_satp(jit, ctx->satp);
        low_id = (ent != NULL) ? ent->id : 0U;
        high_id = low_id;
        if (jit_rv64_satp_shares_kernel_upper(ctx, jit, ctx->satp, ent)) {
            domain = (jit->va_gen << 32) | (uint64_t)jit->kernel_satp_id;
            if (ctx->privilege == RV_PRIV_S) {
                high_id = jit->kernel_satp_id;
            }
        }
    }

    jit->high_chain_domain = domain;
    ctx->jit_l1_tag_low  = (jit->va_gen << 32) | (uint64_t)low_id;
    ctx->jit_l1_tag_high = (jit->va_gen << 32) | (uint64_t)high_id;
    ctx->jit_l1_tag      = ((ctx->pc >> 63) != 0ULL) ? ctx->jit_l1_tag_high : ctx->jit_l1_tag_low;
}

static const aerovm_jit_backend_t *jit_resolve_active_backend_internal(bool *out_is_builtin);
static const aerovm_jit_core_abi_t *jit_get_core_abi_internal(void);

static inline void smp_jit_lock_acquire(aerovm_cpu_t *ctx, aerovm_vm_core_t *m) {
    if (m == NULL) return;
    uint32_t spins = 0U;
    while (__atomic_exchange_n(&m->smp_jit_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        if (ctx != NULL) rv64_jit_qsbr_enter(ctx);
        rv_cpu_relax();
        if (++spins >= 256U) {
            rv_thread_yield();
            spins = 0U;
        }
    }
}

static inline void smp_jit_lock_release(aerovm_vm_core_t *m) {
    if (m == NULL) return;
    __atomic_store_n(&m->smp_jit_lock, 0U, __ATOMIC_RELEASE);
}

static __attribute__((unused)) rv64_jit_state_t *rv64_jit_get_or_create_shared(aerovm_cpu_t *ctx, aerovm_vm_core_t *m,
                                                       const aerovm_jit_backend_t *be) {
    rv64_jit_state_t *existing = __atomic_load_n(&m->smp_shared_jit, __ATOMIC_ACQUIRE);
    if (JIT_LIKELY(existing != NULL)) {
        return existing;
    }
    smp_jit_lock_acquire(ctx, m);
    existing = m->smp_shared_jit;
    if (existing != NULL) {
        smp_jit_lock_release(m);
        return existing;
    }
    rv64_jit_state_t *sh = (rv64_jit_state_t *)calloc(1U, sizeof(rv64_jit_state_t));
    if (sh == NULL) {
        smp_jit_lock_release(m);
        return NULL;
    }
    uint32_t code_alloc = RV_JIT_CODE_CAP;
    sh->code_alloc_size = code_alloc;
    if (!rv64_jit_os_alloc(sh, code_alloc)) {
        free(sh);
        smp_jit_lock_release(m);
        return NULL;
    }
    uint32_t pages_4k = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
    sh->tb_pool = (rv64_tb_t *)calloc(RV_JIT_MAX_TBS, sizeof(rv64_tb_t));
    sh->phys_ht_head = (int32_t *)malloc(RV_JIT_PHYS_HT_SIZE * sizeof(int32_t));
    sh->ss_table = (rv64_ss_tb_t *)calloc(RV_JIT_SS_SIZE, sizeof(rv64_ss_tb_t));
    sh->page_tb_head = (int32_t *)malloc(pages_4k * sizeof(int32_t));
    if (sh->tb_pool == NULL || sh->phys_ht_head == NULL || sh->ss_table == NULL || sh->page_tb_head == NULL) {
        free(sh->tb_pool);
        free(sh->phys_ht_head);
        free(sh->ss_table);
        free(sh->page_tb_head);
        rv64_jit_os_free(sh);
        free(sh);
        smp_jit_lock_release(m);
        return NULL;
    }
    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) sh->phys_ht_head[i] = -1;
    for (uint32_t i = 0U; i < pages_4k; i++) sh->page_tb_head[i] = -1;
    sh->code_cap = code_alloc - RV_JIT_SS_CODE_CAP;
    sh->ss_code_base = code_alloc - RV_JIT_SS_CODE_CAP;
    sh->ss_code_used = 0U;
    sh->page_tb_head_len = pages_4k;
    sh->tb_alloc_used = 0U;
    sh->compiled_blocks = 0;
    sh->va_gen = 1ULL;
    sh->flush_gen = 1ULL;
    sh->smc_gen = 1ULL;
    sh->is_smp = true;
    sh->is_shared_smp = true;
    sh->ple_poll_window = (m->num_harts >= 8U) ? 16U : 128U;
    jit_detect_cpu_features(sh);
    sh->backend = be;
    sh->backend_is_builtin = true;
    sh->max_tb_insns = (be->max_tb_insns > 0U && be->max_tb_insns <= AEROVM_JIT_IR_MAX_INSNS)
        ? be->max_tb_insns : (uint16_t)RV_JIT_MAX_TB_INSNS;
    sh->retry_insns = (be->retry_insns > 0U && be->retry_insns <= sh->max_tb_insns)
        ? be->retry_insns : 1U;
    sh->max_tb_bytes = (be->max_tb_bytes >= 4096U) ? be->max_tb_bytes : RV_JIT_MAX_TB_BYTES;
    sh->supports_tier0 = false;
    sh->allow_tail_self_loop = be->allow_tail_self_loop;
    sh->tier0_entry_patch_disp = be->tier0_entry_patch_disp;
    sh->arena.jit_handle = sh;
    sh->arena.exec_base  = sh->code_buf;
    sh->arena.write_base = sh->writable;
    sh->arena.alloc_size = code_alloc;
    sh->arena.main_cap   = sh->code_cap;
    sh->arena.is_smp     = true;
    sh->arena.host_caps  = sh->host_caps;
    uint32_t tramp_end = 0U;
    aerovm_jit_enter_fn enter_fn = NULL;
    void *hart_priv = NULL;
    if (!be->init_hart(&sh->arena, jit_get_core_abi_internal(), be->backend_user,
                       &tramp_end, &enter_fn, &hart_priv) ||
        enter_fn == NULL || tramp_end > sh->code_cap) {
        free(sh->tb_pool);
        free(sh->phys_ht_head);
        free(sh->ss_table);
        free(sh->page_tb_head);
        rv64_jit_os_free(sh);
        free(sh);
        smp_jit_lock_release(m);
        return NULL;
    }
    sh->trampoline_end = tramp_end;
    sh->code_used = tramp_end;
    sh->backend_priv = hart_priv;
    memcpy(&sh->enter_fn, &enter_fn, sizeof(sh->enter_fn));
    __atomic_store_n(&m->smp_shared_jit, sh, __ATOMIC_RELEASE);
    smp_jit_lock_release(m);
    return sh;
}

bool rv64_jit_ensure_init(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->jit_enabled == 0 || ctx->jit_failed != 0) {
        return false;
    }
    if (ctx->jit != NULL) {
        return true;
    }

    aerovm_vm_core_t *m = ctx->machine;
    rv64_jit_state_t *jit = (rv64_jit_state_t *)calloc(1U, sizeof(rv64_jit_state_t));
    if (jit == NULL) {
        ctx->jit_failed = 1;
        return false;
    }

    bool is_builtin_be = false;
    const aerovm_jit_backend_t *be = jit_resolve_active_backend_internal(&is_builtin_be);
    if (be == NULL || be->init_hart == NULL || be->compile_tb == NULL) {
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }

#if RV_JIT_X64
    if (m->num_harts > 1U && is_builtin_be) {
        rv64_jit_state_t *sh = rv64_jit_get_or_create_shared(ctx, m, be);
        if (sh == NULL) {
            free(jit);
            ctx->jit_failed = 1;
            return false;
        }
        rv64_l1_entry_t *l1 = (rv64_l1_entry_t *)calloc(RV_JIT_L1_SIZE, sizeof(rv64_l1_entry_t));
        rv64_l1_entry_t *ic = (rv64_l1_entry_t *)calloc(RV_JIT_IC_SIZE, sizeof(rv64_l1_entry_t));
        if (l1 == NULL || ic == NULL) {
            free(l1);
            free(ic);
            free(jit);
            ctx->jit_failed = 1;
            return false;
        }
        /* Copy read-only trampoline pointers, offsets, caps & shared table pointers from sh */
        *jit = *sh;
        jit->shared_owner = sh;
        jit->is_smp = true;
        jit->is_shared_smp = true;
        jit->l1_cache = l1;
        jit->icache = ic;
        jit->compiled_blocks = 0;
        jit->va_gen = 1ULL;
        jit->next_satp_id = 0U;
        jit->kernel_pgd_valid = 0U;
        jit->high_chain_domain = 0ULL;
        memset(jit->l1_va_page_filter, 0, sizeof(jit->l1_va_page_filter));
        memset(jit->l1_filter_overflow, 0, sizeof(jit->l1_filter_overflow));
        memset(jit->ic_page_dirty, 0, sizeof(jit->ic_page_dirty));
        memset(jit->l1_super_bloom, 0, sizeof(jit->l1_super_bloom));
        memset(jit->satp_cache, 0, sizeof(jit->satp_cache));
        ctx->jit = jit;
        ctx->jit_l1_cache = jit->l1_cache;
        ctx->jit_icache = jit->icache;
        ctx->jit_ic_page_dirty = jit->ic_page_dirty;
        jit_update_l1_tag(ctx);
        return true;
    }
#endif

    uint32_t code_alloc = (ctx->hart_id == 0U) ? RV_JIT_CODE_CAP : RV_JIT_SECONDARY_CODE_CAP;
    jit->code_alloc_size = code_alloc;
    if (!rv64_jit_os_alloc(jit, code_alloc)) {
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }

    jit->tb_pool = (rv64_tb_t *)calloc(RV_JIT_MAX_TBS, sizeof(rv64_tb_t));
    jit->phys_ht_head = (int32_t *)malloc(RV_JIT_PHYS_HT_SIZE * sizeof(int32_t));
    jit->l1_cache = (rv64_l1_entry_t *)calloc(RV_JIT_L1_SIZE, sizeof(rv64_l1_entry_t));
    jit->icache = (rv64_l1_entry_t *)calloc(RV_JIT_IC_SIZE, sizeof(rv64_l1_entry_t));
    jit->cross_chains = (rv64_cross_chain_t *)malloc(RV_JIT_MAX_CROSS_CHAINS * sizeof(rv64_cross_chain_t));
    jit->ss_table = (rv64_ss_tb_t *)calloc(RV_JIT_SS_SIZE, sizeof(rv64_ss_tb_t));
    uint32_t pages_4k = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
    jit->page_tb_head = (int32_t *)malloc(pages_4k * sizeof(int32_t));
    jit->page_va = (rv64_page_va_t *)calloc(pages_4k, sizeof(rv64_page_va_t));
    if (jit->tb_pool == NULL || jit->phys_ht_head == NULL || jit->l1_cache == NULL ||
        jit->icache == NULL || jit->page_va == NULL ||
        jit->cross_chains == NULL || jit->ss_table == NULL || jit->page_tb_head == NULL) {
        free(jit->tb_pool);
        free(jit->phys_ht_head);
        free(jit->l1_cache);
        free(jit->icache);
        free(jit->cross_chains);
    free(jit->cross_repatch_cnt);
        free(jit->ss_table);
        free(jit->page_tb_head);
        free(jit->page_va);
        rv64_jit_os_free(jit);
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }

    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) {
        jit->phys_ht_head[i] = -1;
    }
    for (uint32_t i = 0U; i < pages_4k; i++) {
        jit->page_tb_head[i] = -1;
    }
    memset(jit->l1_va_page_filter, 0, sizeof(jit->l1_va_page_filter));
    memset(jit->satp_cache, 0, sizeof(jit->satp_cache));

    jit->code_cap = code_alloc - RV_JIT_SS_CODE_CAP;
    jit->cross_repatch_len = jit->code_cap >> 4;
    jit->cross_repatch_cnt = (uint8_t *)calloc(jit->cross_repatch_len, sizeof(uint8_t));
    jit->ss_code_base = code_alloc - RV_JIT_SS_CODE_CAP;
    jit->ss_code_used = 0U;
    jit->page_tb_head_len = pages_4k;
    jit->tb_alloc_used = 0U;
    jit->cross_chain_cnt = 0U;
    jit->cross_chain_cap = RV_JIT_MAX_CROSS_CHAINS;
    jit->compiled_blocks = 0;
    jit->va_gen = 1ULL;
    jit->next_satp_id = 0U;
    jit->flush_gen = 1ULL;
    jit->smc_gen = 1ULL;
    jit->is_smp = (ctx->num_harts > 1U);
    jit->ple_poll_window = (ctx->num_harts >= 8U) ? 16U : 128U;
    jit->flush_cnt = 0U;
    jit->flush_pending = false;

    jit_detect_cpu_features(jit);

    jit->backend = be;
    jit->backend_is_builtin = is_builtin_be;
    jit->max_tb_insns = (be->max_tb_insns > 0U && be->max_tb_insns <= AEROVM_JIT_IR_MAX_INSNS)
        ? be->max_tb_insns : (uint16_t)RV_JIT_MAX_TB_INSNS;
    jit->retry_insns = (be->retry_insns > 0U && be->retry_insns <= jit->max_tb_insns)
        ? be->retry_insns : 1U;
    jit->max_tb_bytes = (be->max_tb_bytes >= 4096U) ? be->max_tb_bytes : RV_JIT_MAX_TB_BYTES;
    jit->supports_tier0 = be->supports_tier0;
    jit->allow_tail_self_loop = be->allow_tail_self_loop;
    jit->tier0_entry_patch_disp = be->tier0_entry_patch_disp;

    jit->arena.jit_handle = jit;
    jit->arena.exec_base  = jit->code_buf;
    jit->arena.write_base = jit->writable;
    jit->arena.alloc_size = code_alloc;
    jit->arena.main_cap   = jit->code_cap;
    jit->arena.is_smp     = jit->is_smp;
    jit->arena.host_caps  = jit->host_caps;

    uint32_t tramp_end = 0U;
    aerovm_jit_enter_fn enter_fn = NULL;
    void *hart_priv = NULL;
    if (!be->init_hart(&jit->arena, jit_get_core_abi_internal(), be->backend_user,
                       &tramp_end, &enter_fn, &hart_priv) ||
        enter_fn == NULL || tramp_end > jit->code_cap) {
        free(jit->tb_pool);
        free(jit->phys_ht_head);
        free(jit->l1_cache);
        free(jit->icache);
        free(jit->cross_chains);
    free(jit->cross_repatch_cnt);
        free(jit->ss_table);
        free(jit->page_tb_head);
        free(jit->page_va);
        rv64_jit_os_free(jit);
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }
    jit->trampoline_end = tramp_end;
    jit->code_used = tramp_end;
    jit->backend_priv = hart_priv;
    memcpy(&jit->enter_fn, &enter_fn, sizeof(jit->enter_fn));

    ctx->jit = jit;
    ctx->jit_l1_cache = jit->l1_cache;
    ctx->jit_icache = jit->icache;
    ctx->jit_ic_page_dirty = jit->ic_page_dirty;
    jit_update_l1_tag(ctx);
    return true;
}

void rv64_jit_destroy(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (ctx->machine != NULL && ctx->machine->smc_code_page_4k != NULL) {
        uint64_t my_bit = 1ULL << ctx->hart_id;
        uint64_t clear_mask = ~my_bit;
        uint32_t n = ctx->machine->smc_code_page_4k_len;
        uint64_t *smc_map = ctx->machine->smc_code_page_4k;
        for (uint32_t i = 0U; i < n; i++) {
            if ((__atomic_load_n(&smc_map[i], __ATOMIC_RELAXED) & my_bit) != 0U) {
                __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
            }
        }
    }
    if (jit->shared_owner != NULL) {
        free(jit->l1_cache);
        free(jit->icache);
        free(jit);
    } else {
        if (jit->backend != NULL && jit->backend->destroy_hart != NULL) {
            jit->backend->destroy_hart(jit->backend_priv, jit->backend->backend_user);
        }
        rv64_jit_os_free(jit);
        free(jit->tb_pool);
        free(jit->phys_ht_head);
        free(jit->l1_cache);
        free(jit->icache);
        free(jit->cross_chains);
        free(jit->cross_repatch_cnt);
        free(jit->ss_table);
        free(jit->page_tb_head);
        free(jit->page_va);
        free(jit);
    }
    ctx->jit = NULL;
    ctx->jit_l1_cache = NULL;
    ctx->jit_icache = NULL;
    ctx->jit_ic_page_dirty = NULL;
    ctx->jit_l1_tag = 0ULL;
    ctx->jit_l1_tag_low = 0ULL;
    ctx->jit_l1_tag_high = 0ULL;
}

void rv64_jit_destroy_shared(aerovm_vm_core_t *m) {
    if (m == NULL || m->smp_shared_jit == NULL) {
        return;
    }
    rv64_jit_state_t *sh = m->smp_shared_jit;
    m->smp_shared_jit = NULL;
    if (sh->backend != NULL && sh->backend->destroy_hart != NULL) {
        sh->backend->destroy_hart(sh->backend_priv, sh->backend->backend_user);
    }
    rv64_jit_os_free(sh);
    free(sh->tb_pool);
    free(sh->phys_ht_head);
    free(sh->ss_table);
    free(sh->page_tb_head);
    free(sh);
}

void rv64_jit_invalidate_va_cache(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    jit_unlink_cross_chains(jit);
    jit->va_gen++;
    if (JIT_UNLIKELY(jit->va_gen == 0ULL)) {
        memset(jit->l1_cache, 0, RV_JIT_L1_SIZE * sizeof(rv64_l1_entry_t));
        if (jit->icache != NULL) {
            memset(jit->icache, 0, RV_JIT_IC_SIZE * sizeof(rv64_l1_entry_t));
        }
        jit->va_gen = 1ULL;
    }
    memset(jit->l1_va_page_filter, 0, sizeof(jit->l1_va_page_filter));
    memset(jit->l1_filter_overflow, 0, sizeof(jit->l1_filter_overflow));
    memset(jit->ic_page_dirty, 0, sizeof(jit->ic_page_dirty));
    memset(jit->l1_super_bloom, 0, sizeof(jit->l1_super_bloom));
    jit->l1_super_cnt = 0U;
    jit->l1_has_non_2m_super = 0U;
    if (jit->kernel_pgd_valid != 0U) {
        jit->kernel_pgd_valid = 0U;
        for (uint32_t i = 0U; i < RV_JIT_SATP_CACHE_SIZE; i++) {
            jit->satp_cache[i].shares_kernel_upper = 0U;
        }
    }
    jit->high_chain_domain = 0ULL;
    jit_update_l1_tag(ctx);
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_on_satp_change(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    uint64_t prev_domain = jit->high_chain_domain;
    jit_update_l1_tag(ctx);
    if (prev_domain != 0ULL && jit->high_chain_domain == prev_domain) {
        jit_unlink_cross_chains_user_only(jit);
    } else {
        jit_unlink_cross_chains(jit);
    }
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_record_superpage_mask(aerovm_cpu_t *ctx, uint64_t sbase, uint64_t smask) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    uint32_t scnt = jit->l1_super_cnt;
    if (scnt > RV_TLB_MAX_SUPER) {
        return;
    }
    bool is_2m = (smask == RV_SUPER_2M_MASK);
    uint32_t bidx = 0U;
    uint64_t bbit = 0ULL;
    if (is_2m) {
        bidx = rv64_super_2m_bloom_idx(sbase);
        bbit = 1ULL << (bidx & 63U);
        if ((jit->l1_super_bloom[bidx >> 6] & bbit) != 0ULL) {
            for (uint32_t si = 0U; si < scnt; si++) {
                if (jit->l1_super_base[si] == sbase && jit->l1_super_mask[si] == smask) {
                    return;
                }
            }
        }
    } else {
        for (uint32_t si = 0U; si < scnt; si++) {
            if (jit->l1_super_base[si] == sbase && jit->l1_super_mask[si] == smask) {
                return;
            }
        }
    }
    if (scnt < RV_TLB_MAX_SUPER) {
        jit->l1_super_base[scnt] = sbase;
        jit->l1_super_mask[scnt] = smask;
        jit->l1_super_cnt = scnt + 1U;
        if (is_2m) {
            jit->l1_super_bloom[bidx >> 6] |= bbit;
        } else {
            jit->l1_has_non_2m_super = 1U;
        }
    } else {
        jit->l1_super_cnt = RV_TLB_MAX_SUPER + 1U;
    }
}

void rv64_jit_record_superpage(aerovm_cpu_t *ctx, uint64_t vpn, uint8_t level) {
    if (ctx == NULL || ctx->jit == NULL || level == 0U) {
        return;
    }
    uint64_t smask = (level == 1U) ? ~0x1FFULL : ~0x3FFFFULL;
    rv64_jit_record_superpage_mask(ctx, vpn & smask, smask);
}

/*
 * Compact 64-bit L1 VA-Page Filter Word:
 *   [36:0]  : 37-bit folded canonical VPN (((va >> 12) & 0xFFFFFFFFF) | (((va >> 63) & 1) << 36))
 *   [40:37] : 4-bit L1 2048-entry block index (l1_idx >> 11)
 *   [56:41] : 16-bit sub-block bitmap (1 << ((l1_idx >> 7) & 15)) — 128 L1 slots per bit
 *   [58:57] : 2-bit L1 index parity mask (1 << (l1_idx & 1)) — halves scan to 64 slots on 4B-aligned code
 *   [59]    : STRADDLE (page holds second half of a 2-page straddling TB at va_page - 4096)
 *   [60]    : MULTI_HI4 (>1 2048-entry block touched across >2048 address spaces)
 *   [63]    : VALID
 */
#define JIT_L1_FILT_FVPN_MASK  0x0000003FFFFFFFFFULL
#define JIT_L1_FILT_HI4_SHIFT  38U
#define JIT_L1_FILT_SUB_SHIFT  42U
#define JIT_L1_FILT_PAR_SHIFT  58U
#define JIT_L1_FILT_STRADDLE   (1ULL << 60)
#define JIT_L1_FILT_MULTI_HI4  (1ULL << 61)
#define JIT_L1_FILT_VALID      (1ULL << 63)

static inline uint32_t jit_l1_filter_set(uint64_t vpn) {
    return (uint32_t)((vpn ^ (vpn >> 11) ^ (vpn >> 22) ^ (vpn >> 33)) &
                      (uint64_t)RV_JIT_L1_FILTER_MASK);
}

static inline uint32_t jit_ic_page_hash(uint64_t vpn) {
    return (uint32_t)((vpn ^ (vpn >> 11)) & 2047ULL);
}

static inline bool jit_va_to_fvpn(uint64_t va, uint64_t *out_fvpn) {
    uint64_t hi16 = va >> 48;
    uint64_t seg;
    if (hi16 == 0x0000ULL)      seg = 0ULL;
    else if (hi16 == 0xFFFFULL) seg = 1ULL;
    else if (hi16 == 0x9000ULL) seg = 2ULL; /* LA64 DMW1 cached kernel window */
    else if (hi16 == 0x8000ULL) seg = 3ULL; /* LA64 DMW0 uncached window */
    else                        return false;
    *out_fvpn = ((va >> 12) & 0x0FFFFFFFFFULL) | (seg << 36);
    return true;
}

static inline void jit_l1_filter_record_va(rv64_jit_state_t *jit, uint64_t va_page,
                                           uint32_t l1_idx, bool is_straddle_page2) {
    uint64_t vpn = va_page >> 12;
    uint32_t set = jit_l1_filter_set(vpn);
    uint64_t fvpn = 0ULL;
    if (JIT_UNLIKELY(!jit_va_to_fvpn(va_page, &fvpn))) {
        jit->l1_filter_overflow[set] = 1U;
        return;
    }
    uint64_t hi4 = (uint64_t)((l1_idx >> 11) & 0xFU);
    uint64_t sub_bit = 1ULL << (((l1_idx >> 7) & 0xFU) + JIT_L1_FILT_SUB_SHIFT);
    uint64_t par_bit = 1ULL << ((l1_idx & 1U) + JIT_L1_FILT_PAR_SHIFT);
    uint64_t strad_bit = is_straddle_page2 ? JIT_L1_FILT_STRADDLE : 0ULL;
    uint64_t *ways = jit->l1_va_page_filter[set];
    uint32_t empty_w = RV_JIT_L1_FILTER_WAYS;
    for (uint32_t w = 0U; w < RV_JIT_L1_FILTER_WAYS; w++) {
        uint64_t cur = ways[w];
        if (cur == 0ULL) {
            if (empty_w == RV_JIT_L1_FILTER_WAYS) {
                empty_w = w;
            }
            continue;
        }
        if ((cur & JIT_L1_FILT_FVPN_MASK) == fvpn) {
            uint64_t cur_hi4 = (cur >> JIT_L1_FILT_HI4_SHIFT) & 0xFULL;
            if (cur_hi4 != hi4) {
                cur |= JIT_L1_FILT_MULTI_HI4;
            }
            ways[w] = cur | sub_bit | par_bit | strad_bit;
            return;
        }
    }
    if (empty_w < RV_JIT_L1_FILTER_WAYS) {
        ways[empty_w] = JIT_L1_FILT_VALID | strad_bit | sub_bit | par_bit |
                        (hi4 << JIT_L1_FILT_HI4_SHIFT) | fvpn;
    } else {
        jit->l1_filter_overflow[set] = 1U;
    }
}

void rv64_jit_invalidate_va_asid(aerovm_cpu_t *ctx, uint64_t asid) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    uint64_t a = asid & 0xFFFFULL;
    rv64_jit_state_t *jit = ctx->jit;
    if (ctx->arch == AEROVM_ARCH_LOONGARCH64 && a == 0xFFFFULL) {
        /* 10-bit LA64 ASIDs are 0..0x3FF; never match sentinel 0xFFFF kernel key */
        return;
    }
    for (uint32_t i = 0U; i < RV_JIT_SATP_CACHE_SIZE; i++) {
        if (jit->satp_cache[i].used && ((jit->satp_cache[i].satp >> 44) & 0xFFFFULL) == a) {
            jit->satp_cache[i].used = 0U;
        }
    }
    bool active_match;
    if (JIT_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        uint64_t key = aerovm_la64_mmu_context_key(ctx);
        active_match = (key != 0ULL) && (((key >> 44) & 0xFFFFULL) == a);
    } else {
        active_match = (ctx->privilege != RV_PRIV_M) && (((ctx->satp >> 44) & 0xFFFFULL) == a);
    }
    if (active_match) {
        uint64_t prev_domain = jit->high_chain_domain;
        jit_update_l1_tag(ctx);
        if (prev_domain != 0ULL && jit->high_chain_domain == prev_domain) {
            jit_unlink_cross_chains_user_only(jit);
        } else {
            jit_unlink_cross_chains(jit);
        }
    }
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_invalidate_va_page(aerovm_cpu_t *ctx, uint64_t va) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    uint64_t vpn = va >> 12;
    uint32_t scnt = jit->l1_super_cnt;
    if (scnt != 0U) {
        if (JIT_UNLIKELY(scnt > RV_TLB_MAX_SUPER)) {
            rv64_jit_invalidate_va_cache(ctx);
            return;
        }
        uint32_t bidx = rv64_super_2m_bloom_idx(vpn);
        if (jit->l1_has_non_2m_super != 0U ||
            ((jit->l1_super_bloom[bidx >> 6] >> (bidx & 63U)) & 1ULL) != 0ULL) {
            for (uint32_t i = 0U; i < scnt; i++) {
                if ((vpn & jit->l1_super_mask[i]) == jit->l1_super_base[i]) {
                    rv64_jit_invalidate_va_cache(ctx);
                    return;
                }
            }
        }
    }
    uint64_t va_page = va & ~0xFFFULL;
    jit_unlink_cross_chains_va_page(jit, va_page);

    uint32_t set = jit_l1_filter_set(vpn);
    uint64_t fvpn = 0ULL;
    if (JIT_UNLIKELY(jit->l1_filter_overflow[set] != 0U || !jit_va_to_fvpn(va_page, &fvpn))) {
        rv64_jit_invalidate_va_cache(ctx);
        return;
    }
    uint64_t *ways = jit->l1_va_page_filter[set];
    for (uint32_t w = 0U; w < RV_JIT_L1_FILTER_WAYS; w++) {
        uint64_t cur = ways[w];
        if ((cur & JIT_L1_FILT_VALID) != 0ULL && (cur & JIT_L1_FILT_FVPN_MASK) == fvpn) {
            ways[w] = 0ULL;
            bool has_strad = (cur & JIT_L1_FILT_STRADDLE) != 0ULL;
            uint64_t prev_page = va_page - 0x1000ULL;
            if (has_strad) {
                jit_unlink_cross_chains_va_page(jit, prev_page);
            }
            uint32_t sub_mask = (uint32_t)((cur >> JIT_L1_FILT_SUB_SHIFT) & 0xFFFFU);
            uint32_t par_mask = (uint32_t)((cur >> JIT_L1_FILT_PAR_SHIFT) & 0x3U);
            uint32_t step = (par_mask == 1U || par_mask == 2U) ? 2U : 1U;
            uint32_t p_off = (par_mask == 2U) ? 1U : 0U;
            uint32_t hi4_start = (uint32_t)((cur >> JIT_L1_FILT_HI4_SHIFT) & 0xFULL);
            uint32_t hi4_end = ((cur & JIT_L1_FILT_MULTI_HI4) != 0ULL) ? 15U : hi4_start;
            if ((cur & JIT_L1_FILT_MULTI_HI4) != 0ULL) {
                hi4_start = 0U;
            }
            rv64_l1_entry_t *l1 = jit->l1_cache;
            for (uint32_t h4 = hi4_start; h4 <= hi4_end; h4++) {
                uint32_t blk_base = h4 << 11;
                uint32_t sm = sub_mask;
                while (sm != 0U) {
                    uint32_t sb = (uint32_t)__builtin_ctz(sm);
                    sm &= sm - 1U;
                    uint32_t start = blk_base + (sb << 7) + p_off;
                    uint32_t end = blk_base + (sb << 7) + 128U;
                    for (uint32_t i = start; i < end; i += step) {
                        uint64_t vp = l1[i].va_pc & ~0xFFFULL;
                        if (vp == va_page || (has_strad && vp == prev_page)) {
                            l1[i].tag = 0ULL;
                        }
                    }
                }
            }
            if (jit->icache != NULL && jit->ic_used != 0U) {
                uint32_t ich = jit_ic_page_hash(vpn);
                uint32_t ich_prev = jit_ic_page_hash(prev_page >> 12);
                bool need_ic = !jit->has_ic_page_dirty ||
                               (jit->ic_page_dirty[ich] != 0U) ||
                               (has_strad && jit->ic_page_dirty[ich_prev] != 0U);
                if (need_ic) {
                    uint32_t ic_n = jit->ic_used;
                    rv64_l1_entry_t *ic = jit->icache;
                    bool keep_ich = false;
                    for (uint32_t i = 0U; i < ic_n; i++) {
                        if (ic[i].tag == 0ULL) {
                            continue;
                        }
                        uint64_t vp = ic[i].va_pc & ~0xFFFULL;
                        if (vp == va_page || (has_strad && vp == prev_page)) {
                            ic[i].tag = 0ULL;
                        } else if (jit->has_ic_page_dirty && jit_ic_page_hash(vp >> 12) == ich) {
                            keep_ich = true;
                        }
                    }
                    if (jit->has_ic_page_dirty && !keep_ich) {
                        jit->ic_page_dirty[ich] = 0U;
                    }
                }
            }
            ctx->jit_last_patch_off = 0U;
            return;
        }
    }
}

void rv64_jit_invalidate_shared_phys_page(aerovm_vm_core_t *m, uint32_t ram_page_4k) {
    if (m == NULL || m->smp_shared_jit == NULL || (ram_page_4k & RV_JIT_ROM_PAGE_FLAG) != 0U) {
        return;
    }
    rv64_jit_state_t *sh = m->smp_shared_jit;
    if (ram_page_4k >= sh->page_tb_head_len) {
        return;
    }
    if (__atomic_load_n(&sh->page_tb_head[ram_page_4k], __ATOMIC_ACQUIRE) >= 0) {
        smp_jit_lock_acquire(NULL, m);
        int32_t tid_s = sh->page_tb_head[ram_page_4k];
        if (tid_s >= 0) {
            while (tid_s >= 0) {
                rv64_tb_t *tb_s = &sh->tb_pool[tid_s];
                int32_t next_s = (tb_s->pa_page1 == ram_page_4k) ? tb_s->next_on_page1 : tb_s->next_on_page2;
                if (__atomic_load_n(&tb_s->valid, __ATOMIC_RELAXED) != 0U) {
                    __atomic_store_n(&tb_s->valid, 0U, __ATOMIC_RELEASE);
                    if (sh->compiled_blocks > 0) sh->compiled_blocks--;
                }
                tid_s = next_s;
            }
            __atomic_store_n(&sh->page_tb_head[ram_page_4k], -1, __ATOMIC_RELEASE);
            (void)__atomic_add_fetch(&sh->smc_gen, 1ULL, __ATOMIC_RELEASE);
        }
        smp_jit_lock_release(m);
    }
}

void rv64_jit_invalidate_phys_page(aerovm_cpu_t *ctx, uint32_t ram_page_4k) {
    if (ctx == NULL || ctx->machine == NULL || (ram_page_4k & RV_JIT_ROM_PAGE_FLAG) != 0U) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    if (m->smp_shared_jit != NULL && (ctx->jit == NULL || ctx->jit->shared_owner != NULL)) {
        rv64_jit_state_t *sh = m->smp_shared_jit;
        if (ram_page_4k >= sh->page_tb_head_len) {
            return;
        }
        uint64_t my_bit_s = 1ULL << ctx->hart_id;
        if (m->smc_code_page_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
            (void)__atomic_fetch_and(&m->smc_code_page_4k[ram_page_4k], ~my_bit_s, __ATOMIC_SEQ_CST);
        }
        if (__atomic_load_n(&sh->page_tb_head[ram_page_4k], __ATOMIC_ACQUIRE) >= 0) {
            smp_jit_lock_acquire(ctx, m);
            int32_t tid_s = sh->page_tb_head[ram_page_4k];
            if (tid_s >= 0) {
                while (tid_s >= 0) {
                    rv64_tb_t *tb_s = &sh->tb_pool[tid_s];
                    int32_t next_s = (tb_s->pa_page1 == ram_page_4k) ? tb_s->next_on_page1 : tb_s->next_on_page2;
                    if (__atomic_load_n(&tb_s->valid, __ATOMIC_RELAXED) != 0U) {
                        __atomic_store_n(&tb_s->valid, 0U, __ATOMIC_RELEASE);
                        if (sh->compiled_blocks > 0) sh->compiled_blocks--;
                    }
                    tid_s = next_s;
                }
                __atomic_store_n(&sh->page_tb_head[ram_page_4k], -1, __ATOMIC_RELEASE);
                (void)__atomic_add_fetch(&sh->smc_gen, 1ULL, __ATOMIC_RELEASE);
            }
            smp_jit_lock_release(m);
        }
        if (ctx->jit != NULL) {
            rv64_jit_invalidate_va_cache(ctx);
        }
        return;
    }
    if (ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (ram_page_4k >= jit->page_tb_head_len) {
        return;
    }
    uint64_t my_bit = 1ULL << ctx->hart_id;
    uint64_t prev = 0ULL;
    if (m->smc_code_page_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
        prev = __atomic_fetch_and(&m->smc_code_page_4k[ram_page_4k], ~my_bit, __ATOMIC_SEQ_CST);
    }
    int32_t tid = jit->page_tb_head[ram_page_4k];
    if (tid < 0 && (prev & my_bit) == 0U) {
        return;
    }
    uint32_t dead_offs[32];
    uint16_t dead_l1[32];
    uint32_t dead_cnt = 0U;
    uint32_t min_off = UINT32_MAX;
    uint32_t max_off = 0U;
    bool need_full_flush = !jit->backend_is_builtin;

    while (tid >= 0) {
        rv64_tb_t *tb = &jit->tb_pool[tid];
        int32_t next_tid = (tb->pa_page1 == ram_page_4k) ? tb->next_on_page1 : tb->next_on_page2;
        if (tb->valid) {
            tb->valid = 0U;
            if (jit->compiled_blocks > 0) {
                jit->compiled_blocks--;
            }
            if (tb->pa_page2 != RV_JIT_NO_PAGE2 || tb->l1_slot_meta == 1U || dead_cnt >= 32U) {
                need_full_flush = true;
            } else {
                uint32_t coff = (uint32_t)(tb->code - jit->code_buf);
                dead_offs[dead_cnt] = coff;
                dead_l1[dead_cnt] = tb->l1_slot_meta;
                if (coff < min_off) min_off = coff;
                if (coff > max_off) max_off = coff;
                dead_cnt++;
            }
        }
        tid = next_tid;
    }
    jit->page_tb_head[ram_page_4k] = -1;
    if (jit->page_va != NULL) {
        jit->page_va[ram_page_4k].tag = 0ULL;
        jit->page_va[ram_page_4k].va_page = UINT64_MAX;
    }
    jit->smc_gen++;

    if (JIT_UNLIKELY(need_full_flush)) {
        rv64_jit_invalidate_va_cache(ctx);
        return;
    }
    if (dead_cnt == 0U) {
        ctx->jit_last_patch_off = 0U;
        return;
    }

    for (uint32_t d = 0U; d < dead_cnt; d++) {
        uint16_t meta = dead_l1[d];
        if ((meta & 0x8000U) != 0U) {
            uint32_t idx = (uint32_t)(meta & 0x7FFFU);
            if (jit->l1_cache[idx].code == jit->code_buf + dead_offs[d]) {
                jit->l1_cache[idx].tag = 0ULL;
            }
        }
    }
    if (jit->cross_chain_cnt != 0U) {
        uint32_t out = 0U;
        for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
            uint32_t toff = jit->cross_chains[i].target_code_off;
            bool hit = false;
            if (toff >= min_off && toff <= max_off) {
                for (uint32_t d = 0U; d < dead_cnt; d++) {
                    if (toff == dead_offs[d]) {
                        hit = true;
                        break;
                    }
                }
            }
            if (hit) {
                jit_dispatch_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
            } else {
                if (out != i) {
                    jit->cross_chains[out] = jit->cross_chains[i];
                }
                out++;
            }
        }
        jit->cross_chain_cnt = out;
    }
    if (jit->icache != NULL && jit->ic_used != 0U) {
        const uint8_t *min_ptr = jit->code_buf + min_off;
        const uint8_t *max_ptr = jit->code_buf + max_off;
        uint32_t ic_n = jit->ic_used;
        rv64_l1_entry_t *ic = jit->icache;
        for (uint32_t i = 0U; i < ic_n; i++) {
            const uint8_t *c = ic[i].code;
            if (c >= min_ptr && c <= max_ptr) {
                for (uint32_t d = 0U; d < dead_cnt; d++) {
                    if (c == jit->code_buf + dead_offs[d]) {
                        ic[i].tag = 0ULL;
                        break;
                    }
                }
            }
        }
    }
    ctx->jit_last_patch_off = 0U;
}

static void rv64_jit_flush_body(aerovm_cpu_t *ctx);

static void rv64_jit_flush_shared_locked(aerovm_cpu_t *ctx) {
    aerovm_vm_core_t *m = ctx->machine;
    rv64_jit_state_t *sh = m->smp_shared_jit;
    if (sh == NULL) return;
    rv64_jit_qsbr_begin(ctx);
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        __atomic_store_n(&m->pflash[s].has_jit_tb, 0ULL, __ATOMIC_SEQ_CST);
    }
    for (uint32_t s = 0U; s < m->aux_mem_count; s++) {
        __atomic_store_n(&m->aux_mem[s].has_jit_tb, 0ULL, __ATOMIC_SEQ_CST);
    }
    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) {
        __atomic_store_n(&sh->phys_ht_head[i], -1, __ATOMIC_RELAXED);
    }
    if (sh->page_tb_head != NULL && sh->page_tb_head_len > 0U) {
        for (uint32_t i = 0U; i < sh->page_tb_head_len; i++) sh->page_tb_head[i] = -1;
    }
    if (m->smc_code_page_4k != NULL && m->smc_code_page_4k_len > 0U) {
        memset(m->smc_code_page_4k, 0, (size_t)m->smc_code_page_4k_len * sizeof(uint64_t));
    }
    sh->tb_alloc_used = 0U;
    sh->code_used = sh->trampoline_end;
    sh->ss_code_used = 0U;
    if (sh->ss_table != NULL) {
        memset(sh->ss_table, 0, RV_JIT_SS_SIZE * sizeof(rv64_ss_tb_t));
    }
    sh->compiled_blocks = 0;
    sh->ic_used = 0U;
    __atomic_add_fetch(&sh->flush_gen, 1ULL, __ATOMIC_RELEASE);
    __atomic_add_fetch(&sh->smc_gen, 1ULL, __ATOMIC_RELEASE);
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        if (m->harts[h] != NULL && m->harts[h]->jit != NULL &&
            m->harts[h]->jit->shared_owner == sh) {
            rv64_jit_state_t *hj = m->harts[h]->jit;
            hj->compiled_blocks = 0;
            hj->tb_alloc_used = 0U;
            hj->code_used = sh->trampoline_end;
            hj->ss_code_used = 0U;
            hj->flush_gen = sh->flush_gen;
            hj->smc_gen = sh->smc_gen;
            rv64_jit_invalidate_va_cache(m->harts[h]);
        }
    }
    rv64_jit_qsbr_end(ctx);
}

void rv64_jit_flush(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL) {
        return;
    }
    if (ctx->jit != NULL && ctx->jit->shared_owner != NULL) {
        smp_jit_lock_acquire(ctx, ctx->machine);
        rv64_jit_flush_shared_locked(ctx);
        smp_jit_lock_release(ctx->machine);
        return;
    }
    /* QSBR: reset/reuse of this hart's JIT code buffer and TB pool waits for all
     * other harts to reach a quiescent slice/TB boundary. */
    rv64_jit_qsbr_begin(ctx);
    rv64_jit_flush_body(ctx);
    rv64_jit_qsbr_end(ctx);
}

static void rv64_jit_flush_body(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL) {
        return;
    }
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t clear_mask = ~(1ULL << ctx->hart_id);
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        __atomic_fetch_and(&m->pflash[s].has_jit_tb, clear_mask, __ATOMIC_SEQ_CST);
    }
    for (uint32_t s = 0U; s < m->aux_mem_count; s++) {
        __atomic_fetch_and(&m->aux_mem[s].has_jit_tb, clear_mask, __ATOMIC_SEQ_CST);
    }
    if (ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (jit->compiled_blocks == 0 && jit->tb_alloc_used == 0U &&
        jit->code_used == jit->trampoline_end && jit->ss_code_used == 0U) {
        rv64_jit_invalidate_va_cache(ctx);
        return;
    }
    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) {
        jit->phys_ht_head[i] = -1;
    }
    if (jit->page_tb_head != NULL && jit->page_tb_head_len > 0U) {
        uint64_t *smc_map = m->smc_code_page_4k;
        uint32_t smc_len = m->smc_code_page_4k_len;
        for (uint32_t i = 0U; i < jit->page_tb_head_len; i++) {
            if (jit->page_tb_head[i] >= 0) {
                jit->page_tb_head[i] = -1;
                if (smc_map != NULL && i < smc_len) {
                    __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
                }
            }
        }
        if (m->num_harts == 1U && smc_map != NULL && smc_len > 0U) {
            memset(smc_map, 0, (size_t)smc_len * sizeof(uint64_t));
        } else if (smc_map != NULL && smc_len > 0U) {
            /* Also clear any single-step TB bits owned by this hart */
            for (uint32_t i = 0U; i < smc_len; i++) {
                if ((__atomic_load_n(&smc_map[i], __ATOMIC_RELAXED) & (1ULL << ctx->hart_id)) != 0U) {
                    __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
                }
            }
        }
    }
#if RV_JIT_A64 && defined(__linux__)
    if (jit->code_used > jit->trampoline_end || jit->ss_code_used > 0U) {
        size_t flen = (size_t)jit->code_alloc_size;
        (void)mprotect(jit->code_buf, flen, PROT_READ);
        (void)mprotect(jit->code_buf, flen, PROT_READ | PROT_EXEC);
    }
#endif
    jit->tb_alloc_used = 0U;
    jit->cross_chain_cnt = 0U;
    jit->code_used = jit->trampoline_end;
    jit->ss_code_used = 0U;
    if (jit->ss_table != NULL) {
        memset(jit->ss_table, 0, RV_JIT_SS_SIZE * sizeof(rv64_ss_tb_t));
    }
    if (jit->page_va != NULL && jit->page_tb_head_len > 0U) {
        memset(jit->page_va, 0, (size_t)jit->page_tb_head_len * sizeof(rv64_page_va_t));
    }
    if (jit->cross_repatch_cnt != NULL) {
        memset(jit->cross_repatch_cnt, 0, jit->cross_repatch_len);
    }
    jit->compiled_blocks = 0;
    jit->ic_used = 0U;
    jit->flush_gen++;
    jit->smc_gen++;
    rv64_jit_invalidate_va_cache(ctx);
}

void rv64_jit_on_ram_resize(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL || ctx->machine == NULL) {
        return;
    }
    if (ctx->jit->shared_owner != NULL) {
        rv64_jit_state_t *sh = ctx->jit->shared_owner;
        aerovm_vm_core_t *m = ctx->machine;
        rv64_jit_flush(ctx);
        smp_jit_lock_acquire(ctx, m);
        uint32_t new_len = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
        if (new_len != sh->page_tb_head_len) {
            int32_t *new_heads = (int32_t *)malloc(new_len * sizeof(int32_t));
            if (new_heads != NULL) {
                for (uint32_t i = 0U; i < new_len; i++) new_heads[i] = -1;
                free(sh->page_tb_head);
                sh->page_tb_head = new_heads;
                sh->page_tb_head_len = new_len;
                for (uint32_t h = 0U; h < m->num_harts; ++h) {
                    if (m->harts[h] != NULL && m->harts[h]->jit != NULL &&
                        m->harts[h]->jit->shared_owner == sh) {
                        m->harts[h]->jit->page_tb_head = new_heads;
                        m->harts[h]->jit->page_tb_head_len = new_len;
                    }
                }
            }
        }
        smp_jit_lock_release(m);
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    aerovm_vm_core_t *m = ctx->machine;
    rv64_jit_flush(ctx);
    uint32_t new_len = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
    if (new_len != jit->page_tb_head_len) {
        int32_t *new_heads = (int32_t *)malloc(new_len * sizeof(int32_t));
        rv64_page_va_t *new_va = (rv64_page_va_t *)calloc(new_len, sizeof(rv64_page_va_t));
        if (new_heads != NULL && new_va != NULL) {
            for (uint32_t i = 0U; i < new_len; i++) {
                new_heads[i] = -1;
            }
            free(jit->page_tb_head);
            free(jit->page_va);
            jit->page_tb_head = new_heads;
            jit->page_va = new_va;
            jit->page_tb_head_len = new_len;
        } else {
            free(new_heads);
            free(new_va);
        }
    }
}

bool rv64_jit_is_active(aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit_enabled == 0 || ctx->jit_failed != 0) {
        return false;
    }
    if (ctx->jit == NULL) {
        rv64_jit_ensure_init(ctx);
    }
    return (ctx->jit != NULL && ctx->jit->code_buf != NULL);
}

int32_t rv64_jit_compiled_blocks(const aerovm_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return 0;
    }
    return ctx->jit->compiled_blocks;
}


/* ============================================================================
 * Pass 1: Instruction Classification, Decode, Trace-Inlining & Usage Analysis
 * ========================================================================== */

static uint8_t jit_classify_system(const aerovm_cpu_t *ctx, uint32_t insn, uint32_t flags,
                                   bool *out_is_term, bool *out_uses_slow,
                                   bool *out_is_status_csr) {
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t f7  = (insn >> 25) & 0x7FU;
    int priv     = (int)(flags & 3U);

    *out_is_status_csr = false;

    if (f3 == 0U) {
        if (insn == 0x00000073U) { /* ECALL */
            *out_is_term = true;
            if ((flags & TB_FLAG_ECALL_U_DELEG) != 0U) {
                return IKIND_INLINE;
            }
            return IKIND_SYS_HELPER;
        }
        if (insn == 0x00100073U) { /* EBREAK */
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        }
        if (insn == 0x10200073U) { /* SRET */
            *out_is_term = true;
            if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U || priv < RV_PRIV_S || (priv == RV_PRIV_S && (flags & TB_FLAG_TSR) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        if (insn == 0x30200073U) { /* MRET */
            *out_is_term = true;
            if (priv != RV_PRIV_M) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        if (insn == 0x10500073U) { /* WFI */
            *out_is_term = true;
            if (priv == RV_PRIV_U || (priv == RV_PRIV_S && (flags & TB_FLAG_TW) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_SYS_HELPER;
        }
        if (f7 == 0x09U && rd == 0U) { /* SFENCE.VMA */
            *out_is_term = true;
            if ((ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U || priv < RV_PRIV_S || (priv == RV_PRIV_S && (flags & TB_FLAG_TVM) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        *out_is_term = true;
        return IKIND_ILLEGAL;
    }

    if (f3 == 4U || (ctx->isa.ext_mask & AEROVM_EXT_ZICSR) == 0ULL) {
        *out_is_term = true;
        return IKIND_ILLEGAL;
    }

    uint32_t csr = (insn >> 20) & 0xFFFU;
    if ((((csr >> 8) & 0x3U) == (uint32_t)RV_PRIV_S) && (ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U) {
        *out_is_term = true;
        return IKIND_SYS_HELPER;
    }
    if (csr == RV_CSR_MSTATUS || csr == RV_CSR_SSTATUS ||
        csr == RV_CSR_FFLAGS || csr == RV_CSR_FRM || csr == RV_CSR_FCSR ||
        csr == RV_CSR_VSTART || csr == RV_CSR_VXSAT || csr == RV_CSR_VXRM ||
        csr == RV_CSR_VCSR || csr == RV_CSR_VL || csr == RV_CSR_VTYPE || csr == RV_CSR_VLENB) {
        *out_is_status_csr = true;
    }

    int req_priv = (int)((csr >> 8) & 0x3U);
    if (priv < req_priv) {
        *out_is_term = true;
        return IKIND_SYS_HELPER; /* execute_csr sets exact tval = insn! */
    }

    bool is_pure_read = (f3 == 2U || f3 == 3U || f3 == 6U || f3 == 7U) && (rs1 == 0U);
    bool is_read_only = (((csr >> 10) & 0x3U) == 0x3U);
    if (!is_pure_read && is_read_only) {
        *out_is_term = true;
        return IKIND_SYS_HELPER; /* execute_csr sets exact tval = insn! */
    }

    switch (csr) {
        /* FP CSRs: fflags, frm, fcsr (inline when FP_ON, trapping via helper_csr when FS=OFF!) */
        case RV_CSR_FFLAGS:
            if ((flags & TB_FLAG_FP_ON) == 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            return IKIND_INLINE;
        case RV_CSR_FRM:
        case RV_CSR_FCSR:
            if ((flags & TB_FLAG_FP_ON) == 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            if (!is_pure_read) {
                *out_is_term = true; /* FRM may change TB_FLAG_FRM */
            }
            return IKIND_INLINE;

        /* SATP: pure read inline; write inline inside rv64_jit_run (trapping TVM -> helper_csr) */
        case RV_CSR_SATP:
            if (priv == RV_PRIV_S && (flags & TB_FLAG_TVM) != 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            if (!is_pure_read) {
                *out_is_term = true;
                if (ctx->isa.mmu_modes != (AEROVM_MMU_BARE | AEROVM_MMU_SV39)) {
                    return IKIND_SYS_HELPER;
                }
            }
            return IKIND_INLINE;

        /* Pure read-only CSRs */
        case RV_CSR_MHARTID:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_TIME:
            /* Pure read of time stays inline mid-TB on both backends via the
             * CLINT-flushing rdtime_at helper (no TB exit). */
            if (is_pure_read && ((flags & TB_FLAG_TIME_OK) != 0U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_MCYCLE:
        case RV_CSR_MINSTRET:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_CYCLE:
        case RV_CSR_INSTRET:
            if (is_pure_read && priv == RV_PRIV_M) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_SIP:
            if (is_pure_read && ((flags & TB_FLAG_CLINT_TICK) == 0U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_MSTATUS:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;

        /* Simple non-side-effect S/M CSRs: full R/W/RS/RC/RWI/RSI/RCI inline! */
        case RV_CSR_SSCRATCH:
        case RV_CSR_MSCRATCH:
        case RV_CSR_SEPC:
        case RV_CSR_SCAUSE:
        case RV_CSR_STVAL:
        case RV_CSR_STVEC:
            return IKIND_INLINE;

        /* SSTATUS: pure reads + CSRRCI inline; CSRRSI inline with cold IRQ check; register writes terminate TB */
        case RV_CSR_SSTATUS:
            if (is_pure_read || f3 == 7U) {
                return IKIND_INLINE;
            }
            if (f3 == 6U) {
                if ((rs1 & 2U) != 0U) {
                    *out_uses_slow = true; /* cold conditional IRQ exit stub */
                }
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_INLINE;

        /* SIE: pure reads inline; writes terminate TB to recheck pending IRQs */
        case RV_CSR_SIE:
            if (!is_pure_read) {
                *out_is_term = true;
            }
            return IKIND_INLINE;

        default:
            /* ALL other CSRs (mcycle, minstret, cycle, instret, misa, medeleg, mideleg, mie,
             * mtvec, mcounteren, scounteren, mip, pmp*, mvendorid, unknown CSRs, etc.)!
             */
            *out_is_term = true;
            return IKIND_SYS_HELPER;
    }
}


static uint8_t jit_classify_insn(const aerovm_cpu_t *ctx, const rv64_jit_state_t *jit, uint32_t insn, uint32_t flags,
                                 bool *out_is_term, bool *out_uses_slow,
                                 bool *out_uses_fp_flags, bool *out_writes_fp,
                                 bool *out_is_fp_op, bool *out_is_vec_op, bool *out_is_status_csr) {
    uint32_t op  = insn & 0x7FU;
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t f7  = (insn >> 25) & 0x7FU;
    uint64_t ext = ctx->isa.ext_mask;
    bool has_f   = (ext & AEROVM_EXT_F) != 0ULL;
    bool has_d   = (ext & AEROVM_EXT_D) != 0ULL;
    bool fp_on   = has_f && ((flags & TB_FLAG_FP_ON) != 0U);
    bool vs_on   = ((ext & AEROVM_EXT_V) != 0ULL) && ((flags & TB_FLAG_VS_ON) != 0U);

    *out_is_term = false;
    *out_uses_slow = false;
    *out_uses_fp_flags = false;
    *out_writes_fp = false;
    *out_is_fp_op = false;
    *out_is_vec_op = false;
    *out_is_status_csr = false;

    switch (op) {
        case 0x37U: /* LUI */
        case 0x17U: /* AUIPC */
            return IKIND_INLINE;

        case 0x13U: { /* OP-IMM (+ Zbb + Zbs) */
            if (f3 == 0U || f3 == 2U || f3 == 3U || f3 == 4U || f3 == 6U || f3 == 7U) return IKIND_INLINE;
            uint32_t top6 = insn >> 26;
            uint32_t imm12 = (insn >> 20) & 0xFFFU;
            if (f3 == 1U) {
                if (top6 == 0x00U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBS) && (top6 == 0x0AU || top6 == 0x12U || top6 == 0x1AU)) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBB) && (imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U ||
                                                imm12 == 0x604U || imm12 == 0x605U)) return IKIND_INLINE;
            } else if (f3 == 5U) {
                if (top6 == 0x00U || top6 == 0x10U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBS) && top6 == 0x12U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBB) && (top6 == 0x18U || imm12 == 0x287U || imm12 == 0x6B8U)) return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x1BU: { /* OP-IMM-32 (+ Zba SLLI.UW + Zbb CLZW/CTZW/CPOPW/RORIW) */
            if (f3 == 0U) return IKIND_INLINE;
            uint32_t top6 = insn >> 26;
            uint32_t imm12 = (insn >> 20) & 0xFFFU;
            if (f3 == 1U) {
                if (f7 == 0x00U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBA) && top6 == 0x02U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBB) && (imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U)) return IKIND_INLINE;
            } else if (f3 == 5U) {
                if (f7 == 0x00U || f7 == 0x20U) return IKIND_INLINE;
                if ((ext & AEROVM_EXT_ZBB) && f7 == 0x30U) return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x33U: /* OP (+ RV64M + Zba/Zbb/Zbs + Zicond) */
            if (f7 == 0x00U) return IKIND_INLINE;
            if (f7 == 0x01U && (ext & AEROVM_EXT_M)) return IKIND_INLINE;
            if (f7 == 0x20U && (f3 == 0U || f3 == 5U)) return IKIND_INLINE;
            if (f7 == 0x20U && (ext & AEROVM_EXT_ZBB) && (f3 == 4U || f3 == 6U || f3 == 7U)) return IKIND_INLINE;
            if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA) && (f3 == 2U || f3 == 4U || f3 == 6U)) return IKIND_INLINE;
            if (f7 == 0x05U && (ext & AEROVM_EXT_ZBB) && f3 >= 4U) return IKIND_INLINE;
            if (f7 == 0x07U && (ext & AEROVM_EXT_ZICOND) && (f3 == 5U || f3 == 7U)) return IKIND_INLINE;
            if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB) && (f3 == 1U || f3 == 5U)) return IKIND_INLINE;
            if ((ext & AEROVM_EXT_ZBS) && (f7 == 0x14U || f7 == 0x24U || f7 == 0x34U) && f3 == 1U) return IKIND_INLINE;
            if ((ext & AEROVM_EXT_ZBS) && f7 == 0x24U && f3 == 5U) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x3BU: /* OP-32 (+ RV64M + Zba *.UW + Zbb ZEXT.H/ROLW/RORW) */
            if (f7 == 0x01U && (ext & AEROVM_EXT_M) && (f3 == 0U || f3 >= 4U)) return IKIND_INLINE;
            if (f7 == 0x04U && f3 == 0U && (ext & AEROVM_EXT_ZBA)) return IKIND_INLINE;
            if (f7 == 0x10U && (ext & AEROVM_EXT_ZBA) && (f3 == 2U || f3 == 4U || f3 == 6U)) return IKIND_INLINE;
            if (f7 == 0x04U && f3 == 4U && rs2 == 0U && (ext & AEROVM_EXT_ZBB)) return IKIND_INLINE;
            if ((f3 == 0U || f3 == 5U) && (f7 == 0x00U || f7 == 0x20U)) return IKIND_INLINE;
            if (f3 == 1U && f7 == 0x00U) return IKIND_INLINE;
            if (f7 == 0x30U && (ext & AEROVM_EXT_ZBB) && (f3 == 1U || f3 == 5U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x03U: /* LOAD */
            if (f3 != 7U) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x23U: /* STORE */
            if (f3 <= 3U) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x07U: /* LOAD-FP (FLW, FLD) + Vector Load (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!fp_on || (f3 == 3U && !has_d)) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_uses_slow = true;
                *out_writes_fp = true;
                *out_is_fp_op = true;
                return IKIND_INLINE;
            }
            if (!vs_on || (f3 != 0U && f3 != 5U && f3 != 6U && f3 != 7U)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_vec_op = true;
            *out_uses_slow = true;
            {
                bool vm = ((insn >> 25) & 0x1U) != 0U;
                uint32_t mop = (insn >> 26) & 0x3U;
                uint32_t mew = (insn >> 28) & 0x1U;
                uint32_t nf  = (insn >> 29) & 0x7U;
                if (mop == 0U && mew == 0U && vm) {
                    if (rs2 == 0x00U && nf == 0U) {
                        return IKIND_INLINE;
                    }
                    if (rs2 == 0x08U) {
                        uint32_t nreg = nf + 1U;
                        if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                            jit_vec_aligned_group(rd, nreg)) {
                            return IKIND_INLINE;
                        }
                    }
                }
            }
            return IKIND_VEC_MID;

        case 0x27U: /* STORE-FP (FSW, FSD) + Vector Store (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!fp_on || (f3 == 3U && !has_d)) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_uses_slow = true;
                *out_is_fp_op = true;
                return IKIND_INLINE;
            }
            if (!vs_on || (f3 != 0U && f3 != 5U && f3 != 6U && f3 != 7U)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_vec_op = true;
            *out_uses_slow = true;
            {
                bool vm = ((insn >> 25) & 0x1U) != 0U;
                uint32_t mop = (insn >> 26) & 0x3U;
                uint32_t mew = (insn >> 28) & 0x1U;
                uint32_t nf  = (insn >> 29) & 0x7U;
                if (mop == 0U && mew == 0U && vm) {
                    if (rs2 == 0x00U && nf == 0U) {
                        return IKIND_INLINE;
                    }
                    if (rs2 == 0x08U && f3 == 0U) {
                        uint32_t nreg = nf + 1U;
                        if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                            jit_vec_aligned_group(rd, nreg)) {
                            return IKIND_INLINE;
                        }
                    }
                }
            }
            return IKIND_VEC_MID;

        case 0x2FU: { /* RV64A Atomics */
            if ((ext & AEROVM_EXT_A) == 0ULL || (f3 != 2U && f3 != 3U)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            uint32_t f5 = (insn >> 27) & 0x1FU;
            if (f5 == 0x02U) {
                if (rs2 != 0U) { *out_is_term = true; return IKIND_ILLEGAL; }
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            if (f5 == 0x03U || f5 == 0x01U || f5 == 0x00U || f5 == 0x04U ||
                f5 == 0x0CU || f5 == 0x08U || f5 == 0x10U || f5 == 0x14U ||
                f5 == 0x18U || f5 == 0x1CU) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x43U:
        case 0x47U:
        case 0x4BU:
        case 0x4FU: { /* FMADD / FMSUB / FNMSUB / FNMADD */
            uint32_t fmt = (insn >> 25) & 0x3U;
            uint32_t eff_rm = jit_eff_rm(f3, flags);
            if (!fp_on || (fmt != 0U && fmt != 1U) || (fmt == 1U && !has_d) || eff_rm > 4U) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_fp_op = true;
            if (jit->has_fma3 && eff_rm != 2U) {
                *out_uses_fp_flags = true;
                *out_writes_fp = true;
                return IKIND_INLINE;
            }
            return IKIND_FP_MID;
        }

        case 0x53U: { /* OP-FP */
            if (!fp_on || (((f7 & 1U) != 0U || f7 == 0x20U) && !has_d)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            switch (f7) {
                case 0x00U: case 0x01U: /* FADD.S/D */
                case 0x04U: case 0x05U: { /* FSUB.S/D */
                    uint32_t eff_rm = jit_eff_rm(f3, flags);
                    if (eff_rm > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    if (eff_rm != 2U) {
                        *out_uses_fp_flags = true;
                        *out_writes_fp = true;
                        return IKIND_INLINE;
                    }
                    return IKIND_FP_MID;
                }
                case 0x08U: case 0x09U: /* FMUL.S/D */
                case 0x0CU: case 0x0DU: { /* FDIV.S/D */
                    if (jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                }
                case 0x2CU: case 0x2DU: { /* FSQRT.S/D */
                    if (rs2 != 0U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                }
                case 0x10U: case 0x11U: /* FSGNJ/N/X.S/D */
                    if (f3 > 2U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x14U: case 0x15U: /* FMIN/FMAX.S/D (inline fast path + NaN/±0.0 cold fallback!) */
                    if (f3 > 1U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x20U: /* FCVT.S.D */
                    if (rs2 != 1U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x21U: /* FCVT.D.S */
                    if (rs2 != 0U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x50U: case 0x51U: /* FLE/FLT/FEQ.S/D */
                    if (f3 > 2U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    return IKIND_INLINE;
                case 0x60U: case 0x61U: { /* FCVT.{W,WU,L,LU}.{S,D} (inline SSE2 for RNE/RTZ + exact NaN/ovf/NX!) */
                    uint32_t eff_rm = jit_eff_rm(f3, flags);
                    if (rs2 > 3U || eff_rm > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    if (eff_rm == 0U || eff_rm == 1U) {
                        *out_uses_fp_flags = true;
                        return IKIND_INLINE;
                    }
                    return IKIND_FP_MID;
                }
                case 0x68U: case 0x69U: /* FCVT.{S,D}.{W,WU,L,LU} */
                    if (rs2 > 3U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x70U: case 0x71U: /* FMV.X.{W,D} / FCLASS.{S,D} */
                    if (rs2 != 0U || (f3 != 0U && f3 != 1U)) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    return (f3 == 0U) ? IKIND_INLINE : IKIND_FP_MID;
                case 0x78U: case 0x79U: /* FMV.{W,D}.X */
                    if (rs2 != 0U || f3 != 0U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                default:
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
            }
        }

        case 0x57U: { /* OP-V (RVV 1.0 — mid-TB + inline SSE2, never terminates TB when vs_on!) */
            if (!vs_on) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            if (f3 == 1U || f3 == 5U) {
                if (!fp_on) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_is_fp_op = true;
            }
            *out_is_vec_op = true;
            if (f3 == 7U) {
                bool is_vsetvli  = (insn & 0x80000000U) == 0U;
                bool is_vsetivli = (insn & 0xC0000000U) == 0xC0000000U;
                if ((is_vsetvli && !(rs1 == 0U && rd == 0U)) || is_vsetivli) {
                    uint64_t zimm = is_vsetivli ? (uint64_t)((insn >> 20) & 0x3FFU)
                                                : (uint64_t)((insn >> 20) & 0x7FFU);
                    uint32_t ss = 0U, vm_max = 0U, nr = 0U;
                    int32_t lm = 0;
                    if (jit_vec_decode_vtype(zimm, &ss, &lm, &vm_max, &nr)) {
                        return IKIND_INLINE;
                    }
                }
                *out_uses_slow = true;
                return IKIND_VEC_MID;
            }
            bool vm = ((insn >> 25) & 0x1U) != 0U;
            uint32_t f6 = (insn >> 26) & 0x3FU;
            if (f3 == 3U && f6 == 0x27U && vm) {
                uint32_t nreg = rs1 + 1U;
                if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                    jit_vec_aligned_group(rd, nreg) && jit_vec_aligned_group(rs2, nreg)) {
                    return IKIND_INLINE;
                }
            }
            *out_uses_slow = true;
            if (f6 == 0x18U || f6 == 0x19U) {
                if (f3 == 0U || f3 == 3U || f3 == 4U) return IKIND_INLINE;
            }
            if (f3 == 2U && f6 == 0x10U && (rs1 == 0x10U || rs1 == 0x11U)) return IKIND_INLINE;
            if (f3 == 2U && f6 == 0x12U && vm && rs1 >= 2U && rs1 <= 7U) return IKIND_INLINE;
            if ((f3 == 2U || f3 == 6U) && f6 == 0x25U && vm) return IKIND_INLINE;
            if (vm && (f3 == 0U || f3 == 3U || f3 == 4U)) {
                if ((f6 == 0x17U && rs2 == 0U) ||
                    f6 == 0x00U ||
                    (f6 == 0x02U && f3 != 3U) ||
                    (f6 == 0x03U && f3 != 0U) ||
                    f6 == 0x09U || f6 == 0x0AU || f6 == 0x0BU) {
                    return IKIND_INLINE;
                }
            }
            return IKIND_VEC_MID;
        }

        case 0x63U: /* BRANCH */
            *out_is_term = true;
            if (f3 == 2U || f3 == 3U) return IKIND_ILLEGAL;
            return IKIND_INLINE;

        case 0x6FU: /* JAL */
            *out_is_term = true;
            return IKIND_INLINE;

        case 0x67U: /* JALR */
            *out_is_term = true;
            if (f3 != 0U) return IKIND_ILLEGAL;
            return IKIND_INLINE;

        case 0x0FU: /* FENCE, FENCE.I, Zicboz cbo.zero */
            if (f3 == 0U) return IKIND_INLINE;
            if (f3 == 1U && (ext & AEROVM_EXT_ZIFENCEI)) {
                if (jit != NULL && jit->is_smp) {
                    *out_is_term = true;
                }
                return IKIND_INLINE;
            }
            if (f3 == 2U && (ext & AEROVM_EXT_ZICBOZ) && (insn & 0xFFF07F80U) == 0x00402000U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x73U: /* SYSTEM / CSRs */
            return jit_classify_system(ctx, insn, flags, out_is_term, out_uses_slow, out_is_status_csr);

        case 0x0BU:
        case 0x2BU:
        case 0x5BU:
        case 0x7BU: {
            uint32_t slot = (op == 0x0BU) ? 0U : (op == 0x2BU) ? 1U : (op == 0x5BU) ? 2U : 3U;
            *out_is_term = true;
            if (ctx->machine != NULL && ((ctx->machine->custom_insn_mask >> slot) & 1U) != 0U) {
                return IKIND_SYS_HELPER;
            }
            return IKIND_ILLEGAL;
        }

        default:
            *out_is_term = true;
            return IKIND_ILLEGAL;
    }
}

#include "jit/jit_idiom_registry.h"
#include "jit/jit_opt_common.h"

#if RV_JIT_A64
#include "jit/host/aarch64/jit_a64_translate.h"
#elif RV_JIT_X64
#include "jit/host/x86_64/x64_compile_inl.h"
#endif

/* ============================================================================
 * Pluggable JIT Core Services ABI, Pass/Idiom Introspection & Backend Registry
 * ========================================================================== */

static void jit_core_os_publish_code(void *jit_handle, uint32_t from_off, uint32_t to_off) {
    if (jit_handle == NULL) return;
    rv64_jit_os_publish_range((rv64_jit_state_t *)jit_handle, from_off, to_off);
}

static int jit_core_step_guest_insn(void *cpu_ctx, uint32_t insn, uint64_t pc, uint8_t len) {
    return rv64_jit_step_guest_insn((aerovm_cpu_t *)cpu_ctx, insn, pc, len);
}

static const aerovm_jit_core_abi_t k_aerovm_jit_core_abi = {
    .abi_version                 = AEROVM_PLUGIN_ABI_VERSION,
    .sizeof_cpu                  = (uint32_t)sizeof(aerovm_cpu_t),
    .off_regs                    = (uint32_t)offsetof(aerovm_cpu_t, regs),
    .off_fregs                   = (uint32_t)offsetof(aerovm_cpu_t, fregs),
    .off_vregs                   = (uint32_t)offsetof(aerovm_cpu_t, vregs),
    .off_pc                      = (uint32_t)offsetof(aerovm_cpu_t, pc),
    .off_cur_va_page             = (uint32_t)offsetof(aerovm_cpu_t, cur_va_page),
    .off_privilege               = (uint32_t)offsetof(aerovm_cpu_t, privilege),
    .off_mstatus                 = (uint32_t)offsetof(aerovm_cpu_t, mstatus),
    .off_satp                    = (uint32_t)offsetof(aerovm_cpu_t, satp),
    .off_async_exit_flags        = (uint32_t)offsetof(aerovm_cpu_t, async_exit_flags),
    .off_softmmu_r_active        = (uint32_t)offsetof(aerovm_cpu_t, softmmu_r_active),
    .off_softmmu_w_fast          = (uint32_t)offsetof(aerovm_cpu_t, softmmu_w_fast),
    .off_jit_l1_cache            = (uint32_t)offsetof(aerovm_cpu_t, jit_l1_cache),
    .off_jit_l1_tag              = (uint32_t)offsetof(aerovm_cpu_t, jit_l1_tag),
    .off_jit_icache              = (uint32_t)offsetof(aerovm_cpu_t, jit_icache),
    .off_jit_exit_code           = (uint32_t)offsetof(aerovm_cpu_t, jit_exit_code),
    .off_jit_need_interp         = (uint32_t)offsetof(aerovm_cpu_t, jit_need_interp),
    .off_jit_last_patch_off      = (uint32_t)offsetof(aerovm_cpu_t, jit_last_patch_off),
    .off_jit_last_patch_flags    = (uint32_t)offsetof(aerovm_cpu_t, jit_last_patch_flags),
    .off_jit_last_patch_pa_page  = (uint32_t)offsetof(aerovm_cpu_t, jit_last_patch_pa_page),
    .off_jit_last_patch_is_cross = (uint32_t)offsetof(aerovm_cpu_t, jit_last_patch_is_cross),
    .run_opt_passes              = jit_run_opt_pipeline,
    .match_idiom                 = jit_match_registered_idiom,
    .os_publish_code             = jit_core_os_publish_code,
    .step_guest_insn             = jit_core_step_guest_insn,
};

static const aerovm_jit_core_abi_t *jit_get_core_abi_internal(void) {
    return &k_aerovm_jit_core_abi;
}

#define AEROVM_MAX_JIT_BACKENDS 16U

typedef struct {
    aerovm_jit_backend_t desc;
    char                 *owned_name;
    char                 *owned_arch;
    char                 *owned_desc;
    bool                  is_builtin;
} jit_backend_slot_t;

static jit_backend_slot_t g_jit_backends[AEROVM_MAX_JIT_BACKENDS];
static uint32_t           g_jit_backend_count = 0U;
static int32_t            g_active_backend_idx = -1;
static bool               g_jit_backends_initialized = false;

static void jit_ensure_builtin_backends(void) {
    if (JIT_LIKELY(g_jit_backends_initialized)) return;
    g_jit_backends_initialized = true;
#if RV_JIT_A64
    g_jit_backends[0].desc = k_aerovm_jit_backend_aarch64;
    g_jit_backends[0].is_builtin = true;
    g_jit_backend_count = 1U;
    g_active_backend_idx = 0;
#elif RV_JIT_X64
    g_jit_backends[0].desc = k_aerovm_jit_backend_x86_64;
    g_jit_backends[0].is_builtin = true;
    g_jit_backend_count = 1U;
    g_active_backend_idx = 0;
#endif
}

static const aerovm_jit_backend_t *jit_resolve_active_backend_internal(bool *out_is_builtin) {
    jit_ensure_builtin_backends();
    if (g_active_backend_idx < 0 || (uint32_t)g_active_backend_idx >= g_jit_backend_count) {
        if (out_is_builtin != NULL) *out_is_builtin = false;
        return NULL;
    }
    if (out_is_builtin != NULL) {
        *out_is_builtin = g_jit_backends[g_active_backend_idx].is_builtin;
    }
    return &g_jit_backends[g_active_backend_idx].desc;
}

bool aerovm_register_jit_backend(const aerovm_jit_backend_t *backend) {
    if (backend == NULL || backend->name == NULL || backend->name[0] == '\0' ||
        backend->init_hart == NULL || backend->compile_tb == NULL) {
        return false;
    }
    jit_ensure_builtin_backends();
    for (uint32_t i = 0U; i < g_jit_backend_count; ++i) {
        if (jit_streq_ci(g_jit_backends[i].desc.name, backend->name)) {
            if (g_jit_backends[i].is_builtin) return false;
            free(g_jit_backends[i].owned_arch);
            free(g_jit_backends[i].owned_desc);
            char *keep_name = g_jit_backends[i].owned_name;
            g_jit_backends[i].desc = *backend;
            g_jit_backends[i].owned_name = keep_name;
            g_jit_backends[i].owned_arch = jit_strdup_local(backend->host_arch != NULL ? backend->host_arch : "custom");
            g_jit_backends[i].owned_desc = jit_strdup_local(backend->description != NULL ? backend->description : "");
            g_jit_backends[i].desc.name = g_jit_backends[i].owned_name;
            g_jit_backends[i].desc.host_arch = g_jit_backends[i].owned_arch;
            g_jit_backends[i].desc.description = g_jit_backends[i].owned_desc;
            return true;
        }
    }
    if (g_jit_backend_count >= AEROVM_MAX_JIT_BACKENDS) return false;
    jit_backend_slot_t *slot = &g_jit_backends[g_jit_backend_count];
    memset(slot, 0, sizeof(*slot));
    slot->desc = *backend;
    slot->owned_name = jit_strdup_local(backend->name);
    slot->owned_arch = jit_strdup_local(backend->host_arch != NULL ? backend->host_arch : "custom");
    slot->owned_desc = jit_strdup_local(backend->description != NULL ? backend->description : "");
    slot->desc.name = slot->owned_name;
    slot->desc.host_arch = slot->owned_arch;
    slot->desc.description = slot->owned_desc;
    slot->is_builtin = false;
    if (g_active_backend_idx < 0) {
        g_active_backend_idx = (int32_t)g_jit_backend_count;
    }
    g_jit_backend_count++;
    return true;
}

size_t aerovm_jit_backend_count(void) {
    jit_ensure_builtin_backends();
    return (size_t)g_jit_backend_count;
}

const aerovm_jit_backend_t *aerovm_jit_backend_at(size_t index) {
    jit_ensure_builtin_backends();
    if (index >= (size_t)g_jit_backend_count) return NULL;
    return &g_jit_backends[index].desc;
}

const aerovm_jit_backend_t *aerovm_jit_active_backend(void) {
    return jit_resolve_active_backend_internal(NULL);
}

static bool jit_looks_like_plugin_path(const char *s) {
    if (s == NULL) return false;
    if (strchr(s, '/') != NULL || strchr(s, '\\') != NULL) return true;
    size_t n = strlen(s);
    if (n > 3U && jit_streq_ci(s + n - 3U, ".so")) return true;
    if (n > 4U && jit_streq_ci(s + n - 4U, ".dll")) return true;
    if (n > 6U && jit_streq_ci(s + n - 6U, ".dylib")) return true;
    return false;
}

bool aerovm_select_jit_backend(const char *name_or_plugin_path) {
    if (name_or_plugin_path == NULL || name_or_plugin_path[0] == '\0') return false;
    jit_ensure_builtin_backends();
    if (jit_streq_ci(name_or_plugin_path, "auto") || jit_streq_ci(name_or_plugin_path, "default")) {
        if (g_jit_backend_count == 0U) return false;
        g_active_backend_idx = 0;
        return true;
    }
    for (uint32_t i = 0U; i < g_jit_backend_count; ++i) {
        if (jit_streq_ci(g_jit_backends[i].desc.name, name_or_plugin_path)) {
            g_active_backend_idx = (int32_t)i;
            return true;
        }
    }
    if (g_jit_plugin_load_hook != NULL) {
        const char *scan = (name_or_plugin_path[0] != '\0' && name_or_plugin_path[1] == ':')
            ? (name_or_plugin_path + 2) : name_or_plugin_path;
        const char *colon = strchr(scan, ':');
        char *path_part = NULL;
        const char *arg_part = "";
        if (colon != NULL) {
            size_t pl = (size_t)(colon - name_or_plugin_path);
            path_part = (char *)malloc(pl + 1U);
            if (path_part == NULL) return false;
            memcpy(path_part, name_or_plugin_path, pl);
            path_part[pl] = '\0';
            arg_part = colon + 1;
        }
        const char *use_path = (path_part != NULL) ? path_part : name_or_plugin_path;
        bool ok = false;
        if (jit_looks_like_plugin_path(use_path)) {
            uint32_t before = g_jit_backend_count;
            if (g_jit_plugin_load_hook(use_path, arg_part)) {
                if (arg_part[0] != '\0') {
                    for (uint32_t i = 0U; i < g_jit_backend_count; ++i) {
                        if (jit_streq_ci(g_jit_backends[i].desc.name, arg_part)) {
                            g_active_backend_idx = (int32_t)i;
                            ok = true;
                            break;
                        }
                    }
                }
                if (!ok && g_jit_backend_count > before) {
                    g_active_backend_idx = (int32_t)(g_jit_backend_count - 1U);
                    ok = true;
                }
            }
        }
        free(path_part);
        if (ok) return true;
    }
    return false;
}

bool aerovm_register_jit_opt_pass(const aerovm_jit_opt_pass_t *pass) {
    if (pass == NULL || pass->name == NULL || pass->name[0] == '\0' || pass->run == NULL) {
        return false;
    }
    jit_ensure_builtin_passes();
    uint32_t before = g_jit_pass_count;
    bool existed = false;
    for (uint32_t i = 0U; i < before; ++i) {
        if (jit_streq_ci(g_jit_pass_slots[i].desc.name, pass->name)) {
            existed = true;
            break;
        }
    }
    if (!existed && before >= AEROVM_MAX_JIT_OPT_PASSES) return false;
    jit_insert_pass_internal(pass, true);
    jit_rebuild_active_passes();
    return true;
}

size_t aerovm_jit_opt_pass_count(void) {
    jit_ensure_builtin_passes();
    return (size_t)g_jit_pass_count;
}

const aerovm_jit_opt_pass_t *aerovm_jit_opt_pass_at(size_t index) {
    jit_ensure_builtin_passes();
    if (index >= (size_t)g_jit_pass_count) return NULL;
    return &g_jit_pass_slots[index].desc;
}

bool aerovm_jit_opt_pass_is_enabled(size_t index) {
    jit_ensure_builtin_passes();
    if (index >= (size_t)g_jit_pass_count) return false;
    return g_jit_pass_slots[index].enabled;
}

static bool jit_set_one_pass_token(const char *tok, size_t len, bool enabled) {
    while (len > 0U && (tok[0] == ' ' || tok[0] == '\t')) { tok++; len--; }
    while (len > 0U && (tok[len - 1U] == ' ' || tok[len - 1U] == '\t')) { len--; }
    if (len == 0U) return true;
    if (jit_strneq_ci(tok, len, "all")) {
        for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
            g_jit_pass_slots[i].enabled = enabled;
        }
        return true;
    }
    if (jit_strneq_ci(tok, len, "none")) {
        if (enabled) {
            for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
                g_jit_pass_slots[i].enabled = false;
            }
        }
        return true;
    }
    for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
        if (jit_strneq_ci(tok, len, g_jit_pass_slots[i].desc.name)) {
            g_jit_pass_slots[i].enabled = enabled;
            return true;
        }
    }
    return false;
}

bool aerovm_jit_opt_pass_set_enabled(const char *csv_names, bool enabled) {
    if (csv_names == NULL || csv_names[0] == '\0') return false;
    jit_ensure_builtin_passes();
    const char *p = csv_names;
    bool all_ok = true;
    while (*p != '\0') {
        const char *comma = strchr(p, ',');
        size_t len = (comma != NULL) ? (size_t)(comma - p) : strlen(p);
        if (!jit_set_one_pass_token(p, len, enabled)) all_ok = false;
        if (comma == NULL) break;
        p = comma + 1;
    }
    jit_rebuild_active_passes();
    return all_ok;
}

bool aerovm_jit_opt_pass_set_only_csv(const char *csv_names) {
    if (csv_names == NULL) return false;
    jit_ensure_builtin_passes();
    for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
        g_jit_pass_slots[i].enabled = false;
    }
    if (csv_names[0] == '\0' || jit_streq_ci(csv_names, "none")) {
        jit_rebuild_active_passes();
        return true;
    }
    return aerovm_jit_opt_pass_set_enabled(csv_names, true);
}

void aerovm_jit_opt_pass_stats(size_t index, uint64_t *out_invocations, uint64_t *out_hits) {
    jit_ensure_builtin_passes();
    if (index >= (size_t)g_jit_pass_count) {
        if (out_invocations != NULL) *out_invocations = 0ULL;
        if (out_hits != NULL) *out_hits = 0ULL;
        return;
    }
    if (out_invocations != NULL) *out_invocations = g_jit_pass_slots[index].invocations;
    if (out_hits != NULL) *out_hits = g_jit_pass_slots[index].hits;
}

void aerovm_jit_opt_pass_reset_stats(void) {
    jit_ensure_builtin_passes();
    for (uint32_t i = 0U; i < g_jit_pass_count; ++i) {
        g_jit_pass_slots[i].invocations = 0ULL;
        g_jit_pass_slots[i].hits = 0ULL;
    }
}

bool aerovm_register_jit_idiom(const aerovm_jit_idiom_t *idiom) {
    if (idiom == NULL || idiom->name == NULL || idiom->name[0] == '\0' || idiom->match == NULL ||
        (idiom->exec == NULL && idiom->raw_fn_addr == 0U)) {
        return false;
    }
    jit_ensure_builtin_idioms();
    uint32_t before = g_jit_idiom_count;
    bool existed = false;
    for (uint32_t i = 0U; i < before; ++i) {
        if (jit_streq_ci(g_jit_idiom_slots[i].desc.name, idiom->name)) {
            existed = true;
            break;
        }
    }
    if (!existed && before >= AEROVM_MAX_JIT_IDIOMS) return false;
    jit_insert_idiom_internal(idiom, true);
    jit_rebuild_active_idioms();
    return true;
}

size_t aerovm_jit_idiom_count(void) {
    jit_ensure_builtin_idioms();
    return (size_t)g_jit_idiom_count;
}

const aerovm_jit_idiom_t *aerovm_jit_idiom_at(size_t index) {
    jit_ensure_builtin_idioms();
    if (index >= (size_t)g_jit_idiom_count) return NULL;
    return &g_jit_idiom_slots[index].desc;
}

bool aerovm_jit_idiom_is_enabled(size_t index) {
    jit_ensure_builtin_idioms();
    if (index >= (size_t)g_jit_idiom_count) return false;
    return g_jit_idiom_slots[index].enabled;
}

static bool jit_set_one_idiom_token(const char *tok, size_t len, bool enabled) {
    while (len > 0U && (tok[0] == ' ' || tok[0] == '\t')) { tok++; len--; }
    while (len > 0U && (tok[len - 1U] == ' ' || tok[len - 1U] == '\t')) { len--; }
    if (len == 0U) return true;
    if (jit_strneq_ci(tok, len, "all")) {
        for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
            g_jit_idiom_slots[i].enabled = enabled;
        }
        return true;
    }
    if (jit_strneq_ci(tok, len, "none")) {
        if (enabled) {
            for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
                g_jit_idiom_slots[i].enabled = false;
            }
        }
        return true;
    }
    for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
        if (jit_strneq_ci(tok, len, g_jit_idiom_slots[i].desc.name)) {
            g_jit_idiom_slots[i].enabled = enabled;
            return true;
        }
    }
    return false;
}

bool aerovm_jit_idiom_set_enabled(const char *csv_names, bool enabled) {
    if (csv_names == NULL || csv_names[0] == '\0') return false;
    jit_ensure_builtin_idioms();
    const char *p = csv_names;
    bool all_ok = true;
    while (*p != '\0') {
        const char *comma = strchr(p, ',');
        size_t len = (comma != NULL) ? (size_t)(comma - p) : strlen(p);
        if (!jit_set_one_idiom_token(p, len, enabled)) all_ok = false;
        if (comma == NULL) break;
        p = comma + 1;
    }
    jit_rebuild_active_idioms();
    return all_ok;
}

uint64_t aerovm_jit_idiom_matches(size_t index) {
    jit_ensure_builtin_idioms();
    if (index >= (size_t)g_jit_idiom_count) return 0ULL;
    return g_jit_idiom_slots[index].matches;
}

void aerovm_jit_idiom_reset_stats(void) {
    jit_ensure_builtin_idioms();
    for (uint32_t i = 0U; i < g_jit_idiom_count; ++i) {
        g_jit_idiom_slots[i].matches = 0ULL;
    }
}

static inline uint32_t jit_phys_hash(uint64_t pa_pc, uint32_t flags) {
    uint64_t x = (pa_pc >> 1) ^ (pa_pc >> 17) ^ ((uint64_t)flags * 2654435761ULL);
    return (uint32_t)(x & RV_JIT_PHYS_HT_MASK);
}

/* Resolve 4 KiB physical host page for instruction fetch at `va`.
 * Returns true on success with exact physical PC `out_pa`, host 4 KiB page base `out_host_page`,
 * 4 KiB physical RAM page index `out_ram_page_4k`, and readable byte limit `out_limit_4k`.
 * When `out_is_zero_page != NULL`, an unallocated sparse RAM page succeeds with `*out_is_zero_page = true`
 * and `*out_host_page = NULL` (used for 0xFFE cross-page high16 fetch where 0x0000 high16 can be valid!).
 * On failure, populates exact `*out_trap_cause` and `*out_trap_tval` matching `fetch_insn()`.
 */
static bool jit_resolve_fetch_page(aerovm_cpu_t *ctx, uint64_t va, uint32_t flags,
                                   uint64_t *out_pa, const uint8_t **out_host_page,
                                   uint32_t *out_ram_page_4k, uint32_t *out_limit_4k,
                                   bool *out_is_zero_page,
                                   uint64_t *out_trap_cause, uint64_t *out_trap_tval) {
    if (out_is_zero_page != NULL) {
        *out_is_zero_page = false;
    }
    aerovm_vm_core_t *m = ctx->machine;
    bool fetch_sv39 = ((flags & 3U) != RV_PRIV_M) && ((flags & TB_FLAG_SV39) != 0U);
    if (fetch_sv39) {
        uint64_t pa = 0ULL;
        uint8_t *hp = NULL;
        if (JIT_UNLIKELY(!rv64_mmu_translate_fetch_ex(ctx, va, &pa, &hp, out_trap_cause, out_trap_tval))) {
            return false;
        }
        uint64_t ram_off = 0ULL;
        bool in_ram = (m->ram_size >= 2ULL) && (
            (JIT_LIKELY(m->la64_split_ram == 0U))
                ? ((pa - m->ram_base) <= m->ram_size - 2ULL && (ram_off = pa - m->ram_base, true))
                : ((pa >= m->ram_base && pa <= 0x10000000ULL - 2ULL && (ram_off = pa - m->ram_base, true)) ||
                   (pa >= 0x90000000ULL && (pa - 0x90000000ULL) <= (m->ram_size - (0x10000000ULL - m->ram_base)) - 2ULL &&
                    (ram_off = (0x10000000ULL - m->ram_base) + (pa - 0x90000000ULL), true))));
        if (JIT_UNLIKELY(!in_ram)) {
            uint32_t pf_slot = 0U;
            uint32_t pf_p4k = 0U;
            const uint8_t *pf_hp = rv64_pflash_resolve_read_page(ctx, pa & ~0xFFFULL, &pf_slot, &pf_p4k);
            if (pf_hp != NULL) {
                *out_pa = pa;
                *out_host_page = pf_hp;
                *out_ram_page_4k = RV_JIT_ROM_PAGE_FLAG | (pf_slot << 28) | pf_p4k;
                *out_limit_4k = 4096U;
                return true;
            }
            const uint8_t *aux_hp = rv64_aux_mem_resolve_exec_page(ctx, pa & ~0xFFFULL, &pf_slot, &pf_p4k);
            if (aux_hp != NULL) {
                *out_pa = pa;
                *out_host_page = aux_hp;
                *out_ram_page_4k = RV_JIT_ROM_PAGE_FLAG | ((2U + pf_slot) << 26) | (pf_p4k & 0x03FFFFFFU);
                *out_limit_4k = 4096U;
                return true;
            }
            *out_trap_cause = (ctx->arch == AEROVM_ARCH_LOONGARCH64) ? LA64_CAUSE_ADEF : RV_CAUSE_INSN_ACCESS_FAULT;
            *out_trap_tval = (ctx->arch == AEROVM_ARCH_LOONGARCH64) ? va : pa;
            return false;
        }
        /* ram_off resolved above */
        uint32_t p4k = (uint32_t)(ram_off >> 12);
        if (JIT_UNLIKELY(p4k >= ctx->jit->page_tb_head_len)) {
            *out_trap_cause = RV_CAUSE_INSN_ACCESS_FAULT;
            *out_trap_tval = pa;
            return false;
        }
        uint32_t lim = 4096U;
        uint64_t avail = m->ram_size - (ram_off & ~0xFFFULL);
        if (avail < 4096ULL) {
            lim = (uint32_t)avail;
        }
        if (JIT_UNLIKELY(hp == NULL)) {
            const uint8_t *page64 = __atomic_load_n(&m->pages[(uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
            if (page64 == NULL) {
                if (out_is_zero_page != NULL) {
                    *out_is_zero_page = true;
                    *out_pa = pa;
                    *out_host_page = NULL;
                    *out_ram_page_4k = p4k;
                    *out_limit_4k = lim;
                    return true;
                }
                /* Primary fetch on unallocated sparse zero page: 0x00000000 -> illegal insn */
                *out_trap_cause = (ctx->arch == AEROVM_ARCH_LOONGARCH64) ? LA64_EXCCODE_INE : RV_CAUSE_ILLEGAL_INSN;
                *out_trap_tval = 0ULL;
                return false;
            }
            hp = (uint8_t *)(uintptr_t)(page64 + (ram_off & 0xF000ULL));
        }
        *out_pa = pa;
        *out_host_page = hp;
        *out_ram_page_4k = p4k;
        *out_limit_4k = lim;
        return true;
    }

    uint64_t dpa = (ctx->arch == AEROVM_ARCH_LOONGARCH64) ? (va & LA64_PHYS_MASK) : va;
    uint64_t ram_off = 0ULL;
    bool in_ram = (m->ram_size >= 2ULL) && (
        (JIT_LIKELY(m->la64_split_ram == 0U))
            ? ((dpa - m->ram_base) <= m->ram_size - 2ULL && (ram_off = dpa - m->ram_base, true))
            : ((dpa >= m->ram_base && dpa <= 0x10000000ULL - 2ULL && (ram_off = dpa - m->ram_base, true)) ||
               (dpa >= 0x90000000ULL && (dpa - 0x90000000ULL) <= (m->ram_size - (0x10000000ULL - m->ram_base)) - 2ULL &&
                (ram_off = (0x10000000ULL - m->ram_base) + (dpa - 0x90000000ULL), true))));
    if (JIT_UNLIKELY(!in_ram)) {
        uint32_t pf_slot = 0U;
        uint32_t pf_p4k = 0U;
        const uint8_t *pf_hp = rv64_pflash_resolve_read_page(ctx, dpa & ~0xFFFULL, &pf_slot, &pf_p4k);
        if (pf_hp != NULL) {
            *out_pa = dpa;
            *out_host_page = pf_hp;
            *out_ram_page_4k = RV_JIT_ROM_PAGE_FLAG | (pf_slot << 28) | pf_p4k;
            *out_limit_4k = 4096U;
            return true;
        }
        const uint8_t *aux_hp = rv64_aux_mem_resolve_exec_page(ctx, dpa & ~0xFFFULL, &pf_slot, &pf_p4k);
        if (aux_hp != NULL) {
            *out_pa = dpa;
            *out_host_page = aux_hp;
            *out_ram_page_4k = RV_JIT_ROM_PAGE_FLAG | ((2U + pf_slot) << 26) | (pf_p4k & 0x03FFFFFFU);
            *out_limit_4k = 4096U;
            return true;
        }
        *out_trap_cause = (ctx->arch == AEROVM_ARCH_LOONGARCH64) ? LA64_CAUSE_ADEF : RV_CAUSE_INSN_ACCESS_FAULT;
        *out_trap_tval = va;
        return false;
    }
    /* ram_off resolved above */
    uint32_t p4k = (uint32_t)(ram_off >> 12);
    if (JIT_UNLIKELY(p4k >= ctx->jit->page_tb_head_len)) {
        *out_trap_cause = RV_CAUSE_INSN_ACCESS_FAULT;
        *out_trap_tval = va;
        return false;
    }
    uint32_t lim = 4096U;
    uint64_t page_start_off = ram_off & ~0xFFFULL;
    uint64_t avail = m->ram_size - page_start_off;
    if (avail < 4096ULL) {
        lim = (uint32_t)avail;
    }
    uint32_t page64_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
    const uint8_t *page64 = __atomic_load_n(&m->pages[page64_idx], __ATOMIC_ACQUIRE);
    if (JIT_UNLIKELY(page64 == NULL)) {
        if (out_is_zero_page != NULL) {
            *out_is_zero_page = true;
            *out_pa = dpa;
            *out_host_page = NULL;
            *out_ram_page_4k = p4k;
            *out_limit_4k = lim;
            return true;
        }
        *out_trap_cause = (ctx->arch == AEROVM_ARCH_LOONGARCH64) ? LA64_EXCCODE_INE : RV_CAUSE_ILLEGAL_INSN;
        *out_trap_tval = 0ULL;
        return false;
    }
    *out_pa = dpa;
    *out_host_page = page64 + (ram_off & 0xF000ULL);
    *out_ram_page_4k = p4k;
    *out_limit_4k = lim;
    return true;
}


static inline uint32_t jit_ss_index(uint64_t start_pa, uint32_t flags, uint16_t limit) {
    uint64_t h = (start_pa >> 1) ^ (start_pa >> 13) ^
                 ((uint64_t)flags * 2654435761ULL) ^
                 ((uint64_t)limit * 2246822519ULL);
    return (uint32_t)(h & RV_JIT_SS_MASK);
}

static bool jit_compile_tb_core(aerovm_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                const uint8_t *host_page, uint32_t ram_page_4k,
                                uint32_t limit_4k, uint32_t flags, uint16_t max_insns,
                                bool is_single_step,
                                rv64_tb_t **out_tb, uint8_t **out_ss_code,
                                uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_jit_state_t *hart_jit = ctx->jit;
    rv64_jit_state_t *jit = (hart_jit->shared_owner != NULL) ? hart_jit->shared_owner : hart_jit;

    if (out_tb != NULL) *out_tb = NULL;
    if (out_ss_code != NULL) *out_ss_code = NULL;
    if (out_fetch_cause != NULL) *out_fetch_cause = 0ULL;
    if (out_fetch_tval != NULL) *out_fetch_tval = 0ULL;

    if (max_insns > jit->max_tb_insns) {
        max_insns = jit->max_tb_insns;
    }
    if (!is_single_step) {
        uint32_t next_off = (jit->code_used + 15U) & ~15U;
        if (jit->code_used + jit->max_tb_bytes > jit->code_cap ||
            next_off + jit->max_tb_bytes > jit->code_cap ||
            jit->tb_alloc_used >= RV_JIT_MAX_TBS ||
            (hart_jit != jit && hart_jit->tb_alloc_used >= RV_JIT_MAX_TBS)) {
            if (jit->is_shared_smp) rv64_jit_flush_shared_locked(ctx);
            else rv64_jit_flush(ctx);
        }
    }
    bool tb_tier0 = false;
    rv64_tb_t *hot_tb = NULL;
    bool allow_tier0 = jit->supports_tier0 && !is_single_step && (jit->force_tier1 == 0U) &&
                       (max_insns > RV_JIT_TIER0_MAX_INSNS);
    if (allow_tier0) {
        max_insns = RV_JIT_TIER0_MAX_INSNS;
    }
    {
        aerovm_vm_core_t *m_pre = ctx->machine;
        uint64_t my_bit_pre = (1ULL << ctx->hart_id);
        if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U &&
            m_pre != NULL && m_pre->smc_code_page_4k != NULL &&
            ram_page_4k < m_pre->smc_code_page_4k_len) {
            uint64_t prev = __atomic_fetch_or(&m_pre->smc_code_page_4k[ram_page_4k], my_bit_pre, __ATOMIC_SEQ_CST);
            if (prev == 0ULL) {
                rv64_softmmu_mark_code_page(ctx, ram_page_4k);
                if (m_pre->num_harts > 1U) {
                    rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k);
                }
            }
        }
    }

    /* ========================================================================
     * PASS 1: Decode, Trace-Inline Unconditional JAL, Analyze Reg & FP Usage
     * ====================================================================== */
    jit_insn_t insns[AEROVM_JIT_IR_MAX_INSNS];
    uint16_t count = 0U;
    uint64_t cur_pc = start_pc;
    uint64_t page_base_va = start_pc & ~0xFFFULL;
    uint32_t page_off = (uint32_t)(start_pc & 0xFFFULL);
    bool ended_with_term = false;
    bool is_cross_page_tb = false;
    uint32_t ram_page_4k_2 = RV_JIT_NO_PAGE2;
    int inline_jal_budget = is_single_step ? 0 : 4;

    bool tb_uses_fp_flags = false;
    bool tb_writes_fp = false;
    bool tb_has_fp_op = false;
    bool tb_has_vec_op = false;
    bool has_slow_before_first_fp_write = false;
    bool seen_slow_op = false;
    bool seen_status_csr_op = false;
    int slow_op_count = 0;
    const bool is_la64 = JIT_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64);

    if (is_la64) {
        while (count < max_insns && page_off + 4U <= limit_4k) {
            uint32_t insn;
            memcpy(&insn, host_page + page_off, 4U);
            bool is_term = false, uses_slow = false, writes_fp = false, is_fp_op = false;
            jit_insn_t cand;
            la64_jit_decode_insn(insn, cur_pc, page_base_va, flags, &cand,
                                 &is_term, &uses_slow, &writes_fp, &is_fp_op);
            if (uses_slow && slow_op_count >= (JIT_MAX_SLOW_STUBS - 4)) {
                break;
            }
            insns[count] = cand;
            jit_insn_t *in = &insns[count];
            if (uses_slow) {
                seen_slow_op = true;
                slow_op_count += (in->opcode == 0x73U && in->f3 == 5U) ? 2 : 1;
            }
            if (writes_fp && !tb_writes_fp) {
                if (seen_slow_op) has_slow_before_first_fp_write = true;
                tb_writes_fp = true;
            }
            if (is_fp_op) tb_has_fp_op = true;
            count++;
            if (in->ikind == IKIND_INLINE && in->opcode == 0x6FU) {
                uint64_t target_pc = cur_pc + (uint64_t)jit_jal_imm_in(in);
                bool already_visited = (target_pc == start_pc);
                if (!already_visited) {
                    for (uint16_t k = 0U; k < count; k++) {
                        if (insns[k].pc == target_pc) { already_visited = true; break; }
                    }
                }
                if (!already_visited && inline_jal_budget > 0 && count + 1U < max_insns &&
                    (target_pc & 3ULL) == 0ULL && (target_pc & ~0xFFFULL) == page_base_va &&
                    (uint32_t)(target_pc & 0xFFFULL) + 4U <= limit_4k) {
                    in->is_inlined_jal = true;
                    in->jal_link_off = (uint16_t)((cur_pc + 4ULL) - page_base_va);
                    inline_jal_budget--;
                    cur_pc = target_pc;
                    page_off = (uint32_t)(target_pc & 0xFFFULL);
                    continue;
                }
                ended_with_term = true;
                break;
            }
            if (is_term) {
                bool trace_fallthrough =
                    !is_single_step &&
                    (in->ikind == IKIND_INLINE && in->opcode == 0x63U &&
                     jit_br_imm_in(in) > 0 && count < max_insns &&
                     count < RV_JIT_TRACE_MAX_INSNS);
                if (!trace_fallthrough) {
                    ended_with_term = true;
                    break;
                }
                seen_slow_op = true;
            }
            cur_pc += 4ULL;
            page_off += 4U;
        }
    } else while (count < max_insns && page_off + 2U <= limit_4k) {
        uint16_t low16;
        memcpy(&low16, host_page + page_off, 2U);
        uint32_t insn = 0U;
        uint32_t insn_len;
        bool compressed_illegal = false;

        if ((low16 & 0x3U) != 0x3U) {
            insn_len = 2U;
            if ((ctx->isa.ext_mask & AEROVM_EXT_C) == 0ULL || !rv64_expand_compressed(low16, &insn)) {
                insn = (uint32_t)low16;
                compressed_illegal = true;
            }
        } else {
            if (page_off + 4U > limit_4k) {
                if (count > 0U) {
                    /* Stop current TB cleanly before 0xFFE / tail; next TB handles straddling insn! */
                    break;
                }
                /* Non-4K RAM tail straddle: pc + 2 is out of RAM -> INSN_ACCESS_FAULT! */
                if (page_off != 0xFFEU || limit_4k != 4096U) {
                    if (out_fetch_cause != NULL) *out_fetch_cause = RV_CAUSE_INSN_ACCESS_FAULT;
                    if (out_fetch_tval != NULL)  *out_fetch_tval = start_pa + 2ULL;
                    return false;
                }
                /* Cross-4KiB-page 4-byte instruction at 0xFFE: fetch high16 from next VA page! */
                uint64_t next_va = page_base_va + 0x1000ULL;
                uint64_t pa2 = 0ULL;
                const uint8_t *hp2 = NULL;
                uint32_t p4k2 = 0U;
                uint32_t lim2 = 0U;
                bool is_zero2 = false;
                uint64_t tc2 = 0ULL, tv2 = 0ULL;
                if (!jit_resolve_fetch_page(ctx, next_va, flags, &pa2, &hp2, &p4k2, &lim2, &is_zero2, &tc2, &tv2) ||
                    lim2 < 2U) {
                    if (out_fetch_cause != NULL) *out_fetch_cause = (tc2 != 0ULL) ? tc2 : RV_CAUSE_INSN_ACCESS_FAULT;
                    if (out_fetch_tval != NULL)  *out_fetch_tval = (tc2 != 0ULL) ? tv2 : pa2;
                    return false;
                }
                if ((p4k2 & RV_JIT_ROM_PAGE_FLAG) == 0U &&
                    ctx->machine != NULL && ctx->machine->smc_code_page_4k != NULL &&
                    p4k2 < ctx->machine->smc_code_page_4k_len) {
                    uint64_t my_bit2 = (1ULL << ctx->hart_id);
                    uint64_t prev2 = __atomic_fetch_or(&ctx->machine->smc_code_page_4k[p4k2], my_bit2, __ATOMIC_SEQ_CST);
                    if (prev2 == 0ULL) {
                        rv64_softmmu_mark_code_page(ctx, p4k2);
                        if (ctx->machine->num_harts > 1U) {
                            rv64_smc_notify_code_page_cross_hart(ctx, p4k2);
                        }
                    }
                }
                uint16_t high16 = 0U;
                if (!is_zero2 && hp2 != NULL) {
                    memcpy(&high16, hp2, 2U);
                }
                insn_len = 4U;
                insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
                is_cross_page_tb = true;
                ram_page_4k_2 = p4k2;
            } else {
                uint16_t high16;
                memcpy(&high16, host_page + page_off + 2U, 2U);
                insn_len = 4U;
                insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
            }
        }

        bool is_term = false, uses_slow = false, uses_fp_flags = false;
        bool writes_fp = false, is_fp_op = false, is_vec_op = false, is_status_csr_op = false;
        uint8_t ikind;
        if (compressed_illegal) {
            ikind = IKIND_ILLEGAL;
            is_term = true;
        } else {
            ikind = jit_classify_insn(ctx, jit, insn, flags, &is_term, &uses_slow,
                                      &uses_fp_flags, &writes_fp, &is_fp_op, &is_vec_op, &is_status_csr_op);
        }

        /* Never mix MSTATUS/SSTATUS/FCSR CSR ops with FP or Vector ops in the same TB! */
        if (is_status_csr_op && (tb_has_fp_op || tb_has_vec_op)) {
            break;
        }
        if ((is_fp_op || is_vec_op) && seen_status_csr_op) {
            break;
        }
        if (uses_slow && slow_op_count >= (JIT_MAX_SLOW_STUBS - 3)) {
            break;
        }

        jit_insn_t *in = &insns[count];
        in->pc = cur_pc;
        in->insn = insn;
        in->page_off = (uint16_t)(cur_pc - page_base_va);
        in->jal_link_off = 0U;
        in->len = (uint8_t)insn_len;
        in->opcode = (uint8_t)(insn & 0x7FU);
        in->rd  = (uint8_t)((insn >> 7) & 0x1FU);
        in->f3  = (uint8_t)((insn >> 12) & 0x7U);
        in->rs1 = (uint8_t)((insn >> 15) & 0x1FU);
        in->rs2 = (uint8_t)((insn >> 20) & 0x1FU);
        in->f7  = (uint8_t)((insn >> 25) & 0x7FU);
        in->rs3 = (uint8_t)((insn >> 27) & 0x1FU);
        in->ikind = ikind;
        in->is_inlined_jal = false;

        if (uses_slow) {
            seen_slow_op = true;
            slow_op_count += (is_vec_op && in->opcode == 0x27U) ? 2 : 1;
        }
        if (writes_fp && !tb_writes_fp) {
            if (seen_slow_op) {
                has_slow_before_first_fp_write = true;
            }
            tb_writes_fp = true;
        }
        if (uses_fp_flags) {
            tb_uses_fp_flags = true;
        }
        if (is_fp_op) {
            tb_has_fp_op = true;
        }
        if (is_vec_op) {
            tb_has_vec_op = true;
        }
        if (is_status_csr_op) {
            seen_status_csr_op = true;
        }

        count++;

        /* Cross-page straddling 0xFFE instruction always executes as a clean 1-insn TB */
        if (is_cross_page_tb) {
            cur_pc += (uint64_t)insn_len;
            ended_with_term = is_term;
            break;
        }

        /* Trace-inlining for same-page unconditional JAL (non-self-loop, non-single-step) */
        if (ikind == IKIND_INLINE && in->opcode == 0x6FU) {
            uint64_t target_pc = cur_pc + (uint64_t)jit_imm_j(insn);
            bool already_visited = (target_pc == start_pc);
            if (!already_visited) {
                for (uint16_t k = 0U; k < count; k++) {
                    if (insns[k].pc == target_pc) {
                        already_visited = true;
                        break;
                    }
                }
            }
            if (!already_visited && inline_jal_budget > 0 && count + 1U < max_insns &&
                (target_pc & 1ULL) == 0ULL && (target_pc & ~0xFFFULL) == page_base_va &&
                (uint32_t)(target_pc & 0xFFFULL) + 2U <= limit_4k) {
                in->is_inlined_jal = true;
                in->jal_link_off = (uint16_t)((cur_pc + (uint64_t)insn_len) - page_base_va);
                inline_jal_budget--;
                cur_pc = target_pc;
                page_off = (uint32_t)(target_pc & 0xFFFULL);
                continue;
            }
            ended_with_term = true;
            break;
        }

        if (is_term) {
            /* Unified Superblock Tracing: keep decoding the fall-through path
             * of a forward conditional branch in this TB on both x86-64 and
             * AArch64. Taken exits are emitted out-of-line, eliminating TB
             * boundaries across hot fall-through guards and multi-exit loops. */
            const uint16_t trace_cap = RV_JIT_TRACE_MAX_INSNS;
            bool trace_fallthrough =
                !is_single_step &&
                (ikind == IKIND_INLINE && in->opcode == 0x63U &&
                 jit_imm_b(insn) > 0 && count < max_insns &&
                 count < trace_cap);
            if (!trace_fallthrough) {
                ended_with_term = true;
                break;
            }
            /* A mid-TB taken branch can exit before a later FP write on iter 0! */
            seen_slow_op = true;
        }

        cur_pc += (uint64_t)insn_len;
        page_off += insn_len;
    }

    if (count == 0U) {
        return false;
    }
    if (allow_tier0) {
        tb_tier0 = (count == RV_JIT_TIER0_MAX_INSNS) && !ended_with_term;
        if (tb_tier0 && jit->tb_alloc_used < RV_JIT_MAX_TBS) {
            hot_tb = &jit->tb_pool[jit->tb_alloc_used];
        } else {
            tb_tier0 = false;
        }
    }

    /* Detect Self-Loop TB (never for cross-page 0xFFE; backends with allow_tail_self_loop
     * may loop in partial-tail TBs to consume remaining budget in one dispatch). */
    bool is_self_loop = false;
    if (!is_cross_page_tb && (jit->allow_tail_self_loop || !is_single_step)) {
        const jit_insn_t *last = &insns[count - 1U];
        if (last->ikind == IKIND_INLINE && last->opcode == 0x63U) {
            uint64_t taken_pc = last->pc + (uint64_t)jit_br_imm_in(last);
            if (taken_pc == start_pc) {
                is_self_loop = true;
            }
        } else if (last->ikind == IKIND_INLINE && last->opcode == 0x6FU && !last->is_inlined_jal) {
            uint64_t target_pc = last->pc + (uint64_t)jit_jal_imm_in(last);
            if (target_pc == start_pc) {
                is_self_loop = true;
            }
        }
    }

    /* Rank guest GPR usage (x1..x31) and Double-FP usage (f0..f31) */
    uint16_t gpr_score[32];
    bool     gpr_written[32];
    uint16_t fpr_d_score[32];
    bool     fpr_d_written[32];
    bool     fpr_used_s[32];
    memset(gpr_score, 0, sizeof(gpr_score));
    memset(gpr_written, 0, sizeof(gpr_written));
    if (tb_has_fp_op || !jit->backend_is_builtin) {
        memset(fpr_d_score, 0, sizeof(fpr_d_score));
        memset(fpr_d_written, 0, sizeof(fpr_d_written));
        memset(fpr_used_s, 0, sizeof(fpr_used_s));
    }

    uint64_t tb_traits = 0ULL;
    uint32_t load_clobber_mask = 0U;
    uint32_t trait_imm_shifts = 0U;
    uint32_t trait_loads = 0U;
    uint32_t trait_stores = 0U;
    uint32_t trait_alu_imm = 0U;
    if (is_self_loop) tb_traits |= AEROVM_JIT_TRAIT_SELF_LOOP;
    if (count >= 2U)  tb_traits |= AEROVM_JIT_TRAIT_LEN_GE_2;
    if (count >= 3U)  tb_traits |= AEROVM_JIT_TRAIT_LEN_GE_3;

    for (uint16_t i = 0U; i < count; i++) {
        const jit_insn_t *in = &insns[i];
        if (in->ikind == IKIND_ILLEGAL || in->ikind == IKIND_SYS_HELPER) {
            if (in->opcode == 0x0BU || in->opcode == 0x2BU ||
                in->opcode == 0x5BU || in->opcode == 0x7BU) {
                tb_traits |= AEROVM_JIT_TRAIT_CUSTOM_OP;
            }
            continue;
        }
        uint32_t op = in->opcode;
        switch (op) {
            case 0x37U:
                tb_traits |= AEROVM_JIT_TRAIT_WORD_PROD;
                if (in->rd) { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x17U:
                if (in->rd) { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x13U:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                if (in->f3 == 1U || in->f3 == 5U) {
                    trait_imm_shifts++;
                } else {
                    if (in->f3 == 0U || in->f3 == 4U || in->f3 == 6U || in->f3 == 7U) {
                        trait_alu_imm++;
                    }
                    if (in->f3 == 4U && in->jal_link_off == 0U && (in->insn >> 20) == 0xFFFU) {
                        tb_traits |= AEROVM_JIT_TRAIT_NOT_IMM;
                    }
                }
                break;
            case 0x1BU:
                tb_traits |= AEROVM_JIT_TRAIT_WORD_PROD;
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                if (in->f3 == 1U || in->f3 == 5U) {
                    trait_imm_shifts++;
                } else if (in->f3 == 0U) {
                    trait_alu_imm++;
                }
                break;
            case 0x33U:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                if (in->f7 == 0x01U && in->f3 == 0U) tb_traits |= AEROVM_JIT_TRAIT_MUL;
                break;
            case 0x3BU:
                tb_traits |= AEROVM_JIT_TRAIT_WORD_PROD;
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                if (in->f7 == 0x01U && in->f3 == 0U) tb_traits |= AEROVM_JIT_TRAIT_MUL;
                break;
            case 0x03U:
                trait_loads++;
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->jal_link_off == 2U && in->rs3) gpr_score[in->rs3] += 2U;
                if (in->rd)  {
                    gpr_score[in->rd] += 2U;
                    gpr_written[in->rd] = true;
                    load_clobber_mask |= (1U << in->rd);
                }
                break;
            case 0x23U:
                trait_stores++;
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->jal_link_off == 2U && in->rs3) gpr_score[in->rs3] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                break;
            case 0x2FU:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                break;
            case 0x63U:
                if (in->rs1) gpr_score[in->rs1] += 3U;
                if (in->rs2) gpr_score[in->rs2] += 3U;
                break;
            case 0x6FU:
                if (in->rd)  { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x67U:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rd)  { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x07U:
                if (in->f3 == 2U || in->f3 == 3U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                    if (in->jal_link_off == 2U && in->rs3) gpr_score[in->rs3] += 2U;
                    if (in->f3 == 2U) fpr_used_s[in->rd] = true;
                    else { fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true; }
                } else {
                    if (in->rs1) gpr_score[in->rs1] += 3U;
                    if (((in->insn >> 26) & 3U) == 2U && in->rs2) gpr_score[in->rs2] += 2U;
                }
                break;
            case 0x27U:
                if (in->f3 == 2U || in->f3 == 3U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                    if (in->jal_link_off == 2U && in->rs3) gpr_score[in->rs3] += 2U;
                    if (in->f3 == 2U) fpr_used_s[in->rs2] = true;
                    else fpr_d_score[in->rs2] += 2U;
                } else {
                    if (in->rs1) gpr_score[in->rs1] += 3U;
                    if (((in->insn >> 26) & 3U) == 2U && in->rs2) gpr_score[in->rs2] += 2U;
                }
                break;
            case 0x57U:
                if (in->f3 == 7U) {
                    if ((in->insn & 0xC0000000U) != 0xC0000000U && in->rs1) gpr_score[in->rs1] += 3U;
                    if ((in->insn >> 25) == 0x40U && in->rs2) gpr_score[in->rs2] += 2U;
                    if (in->rd) { gpr_score[in->rd] += 3U; gpr_written[in->rd] = true; }
                } else if (in->f3 == 4U || in->f3 == 6U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                } else if (in->f3 == 2U && ((in->insn >> 26) & 0x3FU) == 0x10U) {
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (in->f3 == 1U && ((in->insn >> 26) & 0x3FU) == 0x10U) {
                    fpr_used_s[in->rd] = true;
                } else if (in->f3 == 5U) {
                    fpr_used_s[in->rs1] = true;
                }
                break;
            case 0x43U: case 0x47U: case 0x4BU: case 0x4FU: {
                uint32_t fmt = (in->insn >> 25) & 0x3U;
                if (fmt == 0U) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rs2] = true;
                    fpr_used_s[in->rs3] = true; fpr_used_s[in->rd]  = true;
                } else {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rs2] += 2U;
                    fpr_d_score[in->rs3] += 2U; fpr_d_score[in->rd]  += 2U;
                    fpr_d_written[in->rd] = true;
                }
                break;
            }
            case 0x53U: {
                uint32_t f7 = in->f7;
                if (f7 == 0x00U || f7 == 0x04U || f7 == 0x08U || f7 == 0x0CU || f7 == 0x10U || f7 == 0x14U) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rs2] = true; fpr_used_s[in->rd] = true;
                } else if (f7 == 0x2CU) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rd] = true;
                } else if (f7 == 0x20U) { /* FCVT.S.D */
                    fpr_d_score[in->rs1] += 2U; fpr_used_s[in->rd] = true;
                } else if (f7 == 0x21U) { /* FCVT.D.S */
                    fpr_used_s[in->rs1] = true;
                    fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true;
                } else if (f7 == 0x50U) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rs2] = true;
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (f7 == 0x60U || f7 == 0x70U) {
                    fpr_used_s[in->rs1] = true;
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (f7 == 0x68U || f7 == 0x78U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                    fpr_used_s[in->rd] = true;
                } else if (f7 == 0x01U || f7 == 0x05U || f7 == 0x09U || f7 == 0x0DU || f7 == 0x11U || f7 == 0x15U) {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rs2] += 2U;
                    fpr_d_score[in->rd]  += 2U; fpr_d_written[in->rd] = true;
                } else if (f7 == 0x2DU) {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rd] += 2U;
                    fpr_d_written[in->rd] = true;
                } else if (f7 == 0x51U) {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rs2] += 2U;
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (f7 == 0x52U) {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rs2] += 2U;
                } else if (f7 == 0x54U) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rs2] = true;
                } else if (f7 == 0x56U) {
                    uint32_t sub = in->rs3;
                    if (sub == 0U)      { fpr_used_s[in->rs1] = true; fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true; }
                    else if (sub == 1U || sub == 3U || sub == 9U || sub == 11U || sub == 29U || sub == 31U) {
                        fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true;
                    } else if (sub == 2U || sub == 5U) {
                        fpr_d_score[in->rs1] += 2U; fpr_used_s[in->rd] = true;
                    } else if (sub == 7U) {
                        fpr_used_s[in->rs1] = true; fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true;
                    } else if (sub >= 12U && sub <= 27U) {
                        uint32_t k = sub - 12U;
                        if ((k & 1U) != 0U) fpr_d_score[in->rs1] += 2U;
                        else                fpr_used_s[in->rs1] = true;
                        if ((k & 2U) != 0U) { fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true; }
                        else                fpr_used_s[in->rd] = true;
                    } else {
                        fpr_used_s[in->rs1] = true; fpr_used_s[in->rd] = true;
                    }
                } else if (f7 == 0x61U || f7 == 0x71U) {
                    fpr_d_score[in->rs1] += 2U;
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (f7 == 0x69U || f7 == 0x79U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                    fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true;
                }
                break;
            }
            case 0x73U:
                if (in->f3 == 0U) {
                    if (in->f7 == 0x09U && in->rs1 != 0U) {
                        gpr_score[in->rs1] += 2U;
                    }
                } else {
                    if ((in->f3 == 1U || in->f3 == 2U || in->f3 == 3U || in->f3 == 5U ||
                         (in->jal_link_off != 0U && (in->f3 == 6U || in->f3 == 7U))) && in->rs1 != 0U) {
                        gpr_score[in->rs1] += 2U;
                    }
                    if (in->jal_link_off != 0U && (in->f3 == 3U || in->f3 == 5U || in->f3 == 7U) && in->rs2 != 0U) {
                        gpr_score[in->rs2] += 2U;
                    }
                    if (in->f3 == 4U && in->rs1 != 0U) {
                        gpr_score[in->rs1] += 2U;
                        gpr_written[in->rs1] = true;
                    }
                    if (in->rd != 0U) {
                        gpr_score[in->rd] += 2U;
                        gpr_written[in->rd] = true;
                    }
                }
                break;
            default:
                break;
        }
    }

    uint32_t tb_start_off;
    uint32_t tb_buf_cap;
    if (is_single_step) {
        if (jit->ss_code_used + RV_JIT_SS_MAX_TB_BYTES > RV_JIT_SS_CODE_CAP) {
            if (jit->is_shared_smp) rv64_jit_qsbr_begin(ctx);
            jit->ss_code_used = 0U;
            memset(jit->ss_table, 0, RV_JIT_SS_SIZE * sizeof(rv64_ss_tb_t));
            if (jit->is_shared_smp) rv64_jit_qsbr_end(ctx);
        }
        tb_start_off = jit->ss_code_base + ((jit->ss_code_used + 15U) & ~15U);
        tb_buf_cap = jit->ss_code_base + RV_JIT_SS_CODE_CAP;
    } else {
        if (jit->code_used + jit->max_tb_bytes > jit->code_cap || jit->tb_alloc_used >= RV_JIT_MAX_TBS) {
            if (jit->is_shared_smp) rv64_jit_flush_shared_locked(ctx);
            else rv64_jit_flush(ctx);
        }
        tb_start_off = (jit->code_used + 15U) & ~15U;
        if (tb_start_off + jit->max_tb_bytes > jit->code_cap) {
            if (jit->is_shared_smp) rv64_jit_flush_shared_locked(ctx);
            else rv64_jit_flush(ctx);
            tb_start_off = (jit->code_used + 15U) & ~15U;
        }
        tb_buf_cap = jit->code_cap;
    }

    if (trait_imm_shifts >= 1U) tb_traits |= AEROVM_JIT_TRAIT_IMM_SHIFT1;
    if (trait_imm_shifts >= 2U) tb_traits |= AEROVM_JIT_TRAIT_IMM_SHIFT2;
    if (trait_loads >= 2U)      tb_traits |= AEROVM_JIT_TRAIT_MULTI_LOAD;
    if (trait_stores >= 2U)     tb_traits |= AEROVM_JIT_TRAIT_MULTI_STORE;
    if (trait_alu_imm >= 2U)    tb_traits |= AEROVM_JIT_TRAIT_ALU_IMM2;

    {
        uint32_t gmask = 0U;
        uint16_t gfloor = is_self_loop ? 1U : 3U;
        for (uint32_t g = 1U; g < 32U; g++) {
            if (gpr_score[g] >= gfloor) gmask |= (1U << g);
        }
        jit->compile_gpr_mask = gmask;
        jit->compile_has_fp_op = tb_has_fp_op;
        uint32_t fmask = 0U;
        if (tb_has_fp_op) {
            uint16_t ffloor = is_self_loop ? 1U : 4U;
            for (uint32_t f = 0U; f < 32U; f++) {
                if (!fpr_used_s[f] && fpr_d_score[f] >= ffloor) fmask |= (1U << f);
            }
        }
        jit->compile_fpr_d_mask = fmask;
    }

    jit_tb_front_t front;
    front.insns = insns;
    front.count = count;
    front.start_pc = start_pc;
    front.cur_pc = cur_pc;
    front.page_base_va = page_base_va;
    front.ram_page_4k = ram_page_4k;
    front.flags = flags;
    front.load_clobber_mask = load_clobber_mask;
    front.tb_traits = tb_traits;
    front.compile_vtype_hint = ctx->vtype;
    front.tb_traits_valid = true;
    front.ended_with_term = ended_with_term;
    front.is_cross_page_tb = is_cross_page_tb;
    front.is_self_loop = is_self_loop;
    front.is_single_step = is_single_step;
    front.tb_uses_fp_flags = tb_uses_fp_flags;
    front.tb_writes_fp = tb_writes_fp;
    front.has_slow_before_first_fp_write = has_slow_before_first_fp_write;
    front.gpr_score = gpr_score;
    front.gpr_written = gpr_written;
    front.fpr_d_score = fpr_d_score;
    front.fpr_d_written = fpr_d_written;
    front.fpr_used_s = fpr_used_s;
    front.hot_tb_ptr = hot_tb;

    uint32_t tb_end_off;
#if RV_JIT_A64
    if (JIT_LIKELY(jit->backend_is_builtin)) {
        tb_end_off = a64_compile(jit, ctx, &front, tb_start_off, tb_buf_cap, tb_tier0);
    } else
#elif RV_JIT_X64
    if (JIT_LIKELY(jit->backend_is_builtin)) {
        tb_end_off = x64_compile(jit, ctx, &front, tb_start_off, tb_buf_cap);
    } else
#endif
    {
        tb_end_off = jit->backend->compile_tb(&jit->arena, jit->backend_priv, ctx,
                                               &front, tb_start_off, tb_buf_cap,
                                               tb_tier0, jit->backend->backend_user);
    }
    if (!tb_end_off) return false;
    /* Mark shared physical code page hart-bitmask for cross-hart SMC invalidation! */
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t my_hart_bit = (1ULL << ctx->hart_id);
    if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U) {
        if (m->smc_code_page_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
            uint64_t prev = __atomic_fetch_or(&m->smc_code_page_4k[ram_page_4k], my_hart_bit, __ATOMIC_SEQ_CST);
            if (prev == 0ULL) {
                rv64_softmmu_mark_code_page(ctx, ram_page_4k);
                if (m->num_harts > 1U) {
                    rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k);
                }
            }
        }
    } else {
        uint32_t pf_slot = (ram_page_4k >> 28) & 0x7U;
        if (pf_slot < RV_MAX_PFLASH_SLOTS) {
            __atomic_fetch_or(&m->pflash[pf_slot].has_jit_tb, my_hart_bit, __ATOMIC_SEQ_CST);
        }
    }
    if (is_cross_page_tb && ram_page_4k_2 != ram_page_4k) {
        if ((ram_page_4k_2 & RV_JIT_ROM_PAGE_FLAG) == 0U) {
            if (m->smc_code_page_4k != NULL && ram_page_4k_2 < m->smc_code_page_4k_len) {
                uint64_t prev2 = __atomic_fetch_or(&m->smc_code_page_4k[ram_page_4k_2], my_hart_bit, __ATOMIC_SEQ_CST);
                if (prev2 == 0ULL) {
                    rv64_softmmu_mark_code_page(ctx, ram_page_4k_2);
                    if (m->num_harts > 1U) {
                        rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k_2);
                    }
                }
            }
        } else {
            uint32_t pf_slot2 = (ram_page_4k_2 >> 28) & 0x7U;
            if (pf_slot2 < RV_MAX_PFLASH_SLOTS) {
                __atomic_fetch_or(&m->pflash[pf_slot2].has_jit_tb, my_hart_bit, __ATOMIC_SEQ_CST);
            }
        }
    }

    if (is_single_step) {
        jit->ss_code_used = tb_end_off - jit->ss_code_base;
        uint32_t ss_idx = jit_ss_index(start_pa, flags, max_insns);
        rv64_ss_tb_t *ss = &jit->ss_table[ss_idx];
        ss->pa_pc = start_pa;
        ss->code = jit->code_buf + tb_start_off;
        ss->flags = flags;
        ss->pa_page1 = ram_page_4k;
        ss->pa_page2 = is_cross_page_tb ? ram_page_4k_2 : RV_JIT_NO_PAGE2;
        ss->insn_count = count;
        ss->limit = max_insns;
        ss->smc_gen = jit->smc_gen;
        ss->valid = 1U;
        if (hart_jit != jit) {
            hart_jit->ss_code_used = jit->ss_code_used;
        }
        if (out_ss_code != NULL) {
            *out_ss_code = ss->code;
        }
        return true;
    }

    /* Commit compiled VA-independent TB into Physical-PC pool, hash table & per-page lists */
    jit->code_used = tb_end_off;
    int32_t tid = (int32_t)(jit->tb_alloc_used++);
    rv64_tb_t *tb = &jit->tb_pool[tid];
    tb->pa_pc = start_pa;
    tb->code = jit->code_buf + tb_start_off;
    tb->flags = flags;
    tb->pa_page1 = ram_page_4k;
    tb->pa_page2 = is_cross_page_tb ? ram_page_4k_2 : RV_JIT_NO_PAGE2;
    tb->insn_count = count;
    tb->tier = tb_tier0 ? 0U : 1U;
    tb->hot_hits = 0U;
    tb->l1_slot_meta = jit->is_shared_smp ? 1U : 0U;

    if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U) {
        tb->next_on_page1 = jit->page_tb_head[ram_page_4k];
        jit->page_tb_head[ram_page_4k] = tid;
    } else {
        tb->next_on_page1 = -1;
    }
    tb->next_on_page2 = -1;

    if (is_cross_page_tb && ram_page_4k_2 != ram_page_4k) {
        if ((ram_page_4k_2 & RV_JIT_ROM_PAGE_FLAG) == 0U) {
            tb->next_on_page2 = jit->page_tb_head[ram_page_4k_2];
            jit->page_tb_head[ram_page_4k_2] = tid;
        }
    }

    uint32_t h = jit_phys_hash(start_pa, flags);
    tb->next_in_ht = __atomic_load_n(&jit->phys_ht_head[h], __ATOMIC_RELAXED);
    __atomic_store_n(&tb->valid, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&jit->phys_ht_head[h], tid, __ATOMIC_RELEASE);

    jit->compiled_blocks++;
    if (hart_jit != jit) {
        hart_jit->compiled_blocks++;
        hart_jit->tb_alloc_used = jit->tb_alloc_used;
        hart_jit->code_used = jit->code_used;
        hart_jit->flush_gen = __atomic_load_n(&jit->flush_gen, __ATOMIC_RELAXED);
        hart_jit->smc_gen = __atomic_load_n(&jit->smc_gen, __ATOMIC_RELAXED);
    }
    if (out_tb != NULL) {
        *out_tb = tb;
    }
    return true;
}

static rv64_tb_t *jit_compile_tb(aerovm_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                 const uint8_t *host_page, uint32_t ram_page_4k,
                                 uint32_t limit_4k, uint32_t flags,
                                 uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_jit_state_t *jit = ctx->jit;
    rv64_tb_t *tb = NULL;
    if (jit->shared_owner != NULL) {
        rv64_jit_state_t *sh = jit->shared_owner;
        aerovm_vm_core_t *m = ctx->machine;
        smp_jit_lock_acquire(ctx, m);
        /* Double-checked physical hash table lookup: avoid duplicate compilation if
         * another hart just compiled (start_pa, flags) while we waited! */
        uint32_t h = jit_phys_hash(start_pa, flags);
        for (int32_t tid = __atomic_load_n(&sh->phys_ht_head[h], __ATOMIC_ACQUIRE);
             tid >= 0; tid = sh->tb_pool[tid].next_in_ht) {
            rv64_tb_t *cand = &sh->tb_pool[tid];
            if (!__atomic_load_n(&cand->valid, __ATOMIC_ACQUIRE) ||
                cand->pa_pc != start_pa || cand->flags != flags) {
                continue;
            }
            if (JIT_UNLIKELY(cand->pa_page2 != RV_JIT_NO_PAGE2)) {
                uint64_t next_va = (start_pc & ~0xFFFULL) + 0x1000ULL;
                uint64_t pa2 = 0ULL, tc2 = 0ULL, tv2 = 0ULL;
                const uint8_t *hp2 = NULL;
                uint32_t p4k2 = 0U, lim2 = 0U;
                bool is_zero2 = false;
                if (!jit_resolve_fetch_page(ctx, next_va, flags, &pa2, &hp2, &p4k2, &lim2, &is_zero2, &tc2, &tv2) ||
                    lim2 < 2U || p4k2 != cand->pa_page2) {
                    continue;
                }
            }
            jit->tb_alloc_used = sh->tb_alloc_used;
            jit->code_used = sh->code_used;
            smp_jit_lock_release(m);
            return cand;
        }
        if (jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                                sh->max_tb_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval)) {
            smp_jit_lock_release(m);
            return tb;
        }
        if (out_fetch_cause != NULL && *out_fetch_cause != 0ULL) {
            smp_jit_lock_release(m);
            return NULL;
        }
        (void)jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                                  sh->retry_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval);
        smp_jit_lock_release(m);
        return tb;
    }
    if (jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                            jit->max_tb_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval)) {
        return tb;
    }
    if (out_fetch_cause != NULL && *out_fetch_cause != 0ULL) {
        return NULL;
    }
    (void)jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                              jit->retry_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval);
    return tb;
}

/* Promote a hot Tier-0 physical TB to a full Tier-1 TB. */
static void jit_tier_upgrade(aerovm_cpu_t *ctx, uint64_t va) {
    rv64_jit_state_t *jit = ctx->jit;
    if (JIT_UNLIKELY(jit == NULL || va == 0ULL)) return;
    uint32_t flags = jit_compute_flags(ctx);
    uint64_t pa = 0ULL, tc = 0ULL, tv = 0ULL;
    const uint8_t *hp = NULL;
    uint32_t p4k = 0U, lim = 0U;
    bool zero = false;
    if (!jit_resolve_fetch_page(ctx, va, flags, &pa, &hp, &p4k, &lim, &zero, &tc, &tv)) return;
    rv64_tb_t *old_tb = NULL;
    uint32_t h = jit_phys_hash(pa, flags);
    for (int32_t tid = jit->phys_ht_head[h]; tid >= 0; tid = jit->tb_pool[tid].next_in_ht) {
        rv64_tb_t *cand = &jit->tb_pool[tid];
        if (cand->valid && cand->pa_pc == pa && cand->flags == flags && cand->tier == 0U) {
            old_tb = cand;
            break;
        }
    }
    if (old_tb == NULL) return;
    uint64_t old_flush_gen = jit->flush_gen;
    jit->force_tier1 = 1U;
    rv64_tb_t *new_tb = NULL;
    bool ok = jit_compile_tb_core(ctx, va, pa, hp, p4k, lim, flags, jit->max_tb_insns,
                                  false, &new_tb, NULL, &tc, &tv);
    jit->force_tier1 = 0U;
    if (!ok || new_tb == NULL) return;
    if (jit->flush_gen != old_flush_gen) return;
    uint32_t old_off = (uint32_t)(old_tb->code - jit->code_buf);
    uint32_t new_off = (uint32_t)(new_tb->code - jit->code_buf);
    jit_dispatch_set_chain(jit, old_off + (uint32_t)jit->tier0_entry_patch_disp, new_off);
}

static uint8_t *jit_get_or_compile_ss_tb(aerovm_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                         const uint8_t *host_page, uint32_t ram_page_4k,
                                         uint32_t limit_4k, uint32_t base_flags,
                                         int64_t budget_limit,
                                         uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_jit_state_t *hart_jit = ctx->jit;
    rv64_jit_state_t *jit = (hart_jit->shared_owner != NULL) ? hart_jit->shared_owner : hart_jit;
    bool locked_ss = (hart_jit->shared_owner != NULL);
    if (locked_ss) smp_jit_lock_acquire(ctx, ctx->machine);
    uint32_t ss_flags = base_flags;
    uint32_t want = (budget_limit > 0) ? (uint32_t)budget_limit : 1U;
    if (want > jit->max_tb_insns) {
        want = jit->max_tb_insns;
    }
    if (want > RV_JIT_TAIL_MAX_INSNS) {
        want = RV_JIT_TAIL_MAX_INSNS;
    }
    for (;;) {
        uint32_t ss_idx = jit_ss_index(start_pa, ss_flags, (uint16_t)want);
        rv64_ss_tb_t *ss = &jit->ss_table[ss_idx];
        if (ss->valid && ss->smc_gen == jit->smc_gen && ss->pa_pc == start_pa &&
            ss->flags == ss_flags && ss->limit == (uint16_t)want) {
            bool ok = true;
            if (JIT_UNLIKELY(ss->pa_page2 != RV_JIT_NO_PAGE2)) {
                uint64_t next_va = (start_pc & ~0xFFFULL) + 0x1000ULL;
                uint64_t pa2 = 0ULL;
                const uint8_t *hp2 = NULL;
                uint32_t p4k2 = 0U, lim2 = 0U;
                bool is_zero2 = false;
                uint64_t tc2 = 0ULL, tv2 = 0ULL;
                if (!jit_resolve_fetch_page(ctx, next_va, base_flags, &pa2, &hp2, &p4k2, &lim2, &is_zero2, &tc2, &tv2) ||
                    lim2 < 2U || p4k2 != ss->pa_page2) {
                    ok = false;
                }
            }
            if (ok) {
                uint8_t *res_code = ss->code;
                if (locked_ss) smp_jit_lock_release(ctx->machine);
                return res_code;
            }
        }
        uint8_t *code = NULL;
        if (jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, ss_flags,
                                (uint16_t)want, true, NULL, &code, out_fetch_cause, out_fetch_tval)) {
            if (locked_ss) smp_jit_lock_release(ctx->machine);
            return code;
        }
        if ((out_fetch_cause != NULL && *out_fetch_cause != 0ULL) || want == 1U) {
            if (locked_ss) smp_jit_lock_release(ctx->machine);
            return NULL;
        }
        want = 1U;
    }
}

static inline bool jit_deliver_fetch_trap(aerovm_cpu_t *ctx, uint64_t cause, uint64_t tval, int64_t *budget_io) {
    int tres = rv64_jit_handle_trap_raw(ctx, cause, tval);
    if (tres == RV_EXIT_UNHANDLED_TRAP) {
        ctx->jit_exit_code = RV_EXIT_UNHANDLED_TRAP;
        return false;
    }
    ctx->mcycle--;
    ctx->minstret--;
    (*budget_io)--;
    ctx->jit_flags_dirty = 1U;
    return true;
}

/* Also used on budget exhaustion: never carry a fence into the next slice.
 * A64 spills rs2 before exit. x64 uses the all-ASID encodings (1 and 2). */
static inline void jit_apply_sfence(aerovm_cpu_t *ctx) {
    uint8_t pending = ctx->jit_sfence_pending;
    ctx->jit_sfence_pending = 0U;
    unsigned rs2 = pending >> 2;
    uint64_t asid = ctx->regs[rs2] & 0xffffU;
    if ((pending & 3U) == 1U) {
        if (rs2) {
            rv64_tlb_flush_asid(ctx, asid);
            rv64_jit_invalidate_va_asid(ctx, asid);
            return;
        }
        rv64_tlb_flush_all(ctx);
    } else {
        uint64_t va = ctx->jit_sfence_va;
        bool all = rs2 ? rv64_tlb_flush_va_asid(ctx, va, asid) : rv64_tlb_flush_va(ctx, va);
        if (!all) {
            rv64_jit_invalidate_va_page(ctx, va);
            return;
        }
    }
    rv64_jit_invalidate_va_cache(ctx);
}

static inline void jit_observe_sv39_page_va(aerovm_cpu_t *ctx, rv64_jit_state_t *jit,
                                            uint32_t pa_page, uint64_t cur_vp,
                                            uint32_t *pending_patch_off_io) {
    if ((pa_page & RV_JIT_ROM_PAGE_FLAG) != 0U || pa_page >= jit->page_tb_head_len ||
        jit->page_va == NULL) {
        return;
    }
    rv64_page_va_t *pva = &jit->page_va[pa_page];
    if (pva->tag != ctx->jit_l1_tag) {
        pva->tag = ctx->jit_l1_tag;
        pva->va_page = cur_vp;
    } else if (pva->va_page != cur_vp) {
        if (pva->va_page != RV_VA_PAGE_ALIASED) {
            pva->va_page = RV_VA_PAGE_ALIASED;
            jit_unlink_cross_chains(jit);
            if (pending_patch_off_io != NULL) {
                *pending_patch_off_io = 0U;
            }
        }
    }
}

static void jit_try_patch_chain(aerovm_cpu_t *ctx, rv64_jit_state_t *jit,
                                uint32_t pending_patch_off, uint32_t pending_patch_flags,
                                uint32_t pending_patch_pa_page, uint8_t pending_patch_is_cross,
                                uint64_t pending_flush_gen, uint64_t pending_smc_gen,
                                uint64_t target_pc, uint32_t flags,
                                const uint8_t *target_code, uint32_t target_pa_page1,
                                bool target_has_pa_page1, bool target_is_single_page) {
    if (pending_patch_off == 0U ||
        pending_flush_gen != jit->flush_gen ||
        pending_smc_gen != jit->smc_gen ||
        pending_patch_flags != flags) {
        return;
    }
    if (pending_patch_is_cross == 0U) {
        if (target_is_single_page && (!target_has_pa_page1 || target_pa_page1 == pending_patch_pa_page)) {
            uint32_t target_off = (uint32_t)(target_code - jit->code_buf);
            jit_dispatch_set_chain(jit, pending_patch_off, target_off);
        }
        return;
    }
    bool fetch_sv39 = ((flags & 3U) != RV_PRIV_M) && ((flags & TB_FLAG_SV39) != 0U);
    bool can_cross = target_is_single_page;
    uint64_t src_vp = UINT64_MAX;
    if (can_cross && fetch_sv39) {
        if ((pending_patch_pa_page & RV_JIT_ROM_PAGE_FLAG) != 0U ||
            pending_patch_pa_page >= jit->page_tb_head_len ||
            jit->page_va == NULL) {
            can_cross = false;
        } else {
            const rv64_page_va_t *pva = &jit->page_va[pending_patch_pa_page];
            if (pva->tag == ctx->jit_l1_tag && pva->va_page != RV_VA_PAGE_ALIASED &&
                ((pva->va_page >> 63) == (target_pc >> 63))) {
                src_vp = pva->va_page;
            } else {
                can_cross = false;
            }
        }
    }
    if (can_cross) {
        if (JIT_UNLIKELY(jit->cross_chain_cnt >= jit->cross_chain_cap &&
                         jit->cross_chain_cap < RV_JIT_MAX_CROSS_CHAINS_CAP)) {
            uint32_t new_cap = jit->cross_chain_cap * 2U;
            if (new_cap > RV_JIT_MAX_CROSS_CHAINS_CAP) {
                new_cap = RV_JIT_MAX_CROSS_CHAINS_CAP;
            }
            rv64_cross_chain_t *grown = (rv64_cross_chain_t *)realloc(
                jit->cross_chains, (size_t)new_cap * sizeof(rv64_cross_chain_t));
            if (grown != NULL) {
                jit->cross_chains = grown;
                jit->cross_chain_cap = new_cap;
            }
        }
        if (fetch_sv39 && (target_pc >> 63) == 0ULL &&
            jit->backend != NULL && jit->backend->patch_cross_l1_fallback != NULL) {
            uint32_t rslot = pending_patch_off >> 4;
            if (jit->cross_repatch_cnt != NULL && rslot < jit->cross_repatch_len) {
                uint8_t rc = jit->cross_repatch_cnt[rslot];
                if (rc >= 24U) {
                    jit->backend->patch_cross_l1_fallback(&jit->arena, jit->backend_priv,
                                                          pending_patch_off, jit->backend->backend_user);
                    return;
                }
                jit->cross_repatch_cnt[rslot] = (uint8_t)(rc + 1U);
            }
        }
        if (jit->cross_chain_cnt < jit->cross_chain_cap) {
            uint32_t target_off = (uint32_t)(target_code - jit->code_buf);
            uint64_t dst_vp = target_pc & ~0xFFFULL;
            jit_dispatch_set_chain(jit, pending_patch_off, target_off);
            jit->cross_chains[jit->cross_chain_cnt].patch_off = pending_patch_off;
            jit->cross_chains[jit->cross_chain_cnt].target_code_off = target_off;
            jit->cross_chains[jit->cross_chain_cnt].source_va_page = src_vp;
            jit->cross_chains[jit->cross_chain_cnt].target_va_page = dst_vp;
            jit_cc_bloom_add(jit, src_vp);
            jit_cc_bloom_add(jit, dst_vp);
            jit->cross_chain_cnt++;
            return;
        }
    }
    if (jit->backend != NULL && jit->backend->patch_cross_l1_fallback != NULL) {
        jit->backend->patch_cross_l1_fallback(&jit->arena, jit->backend_priv,
                                              pending_patch_off, jit->backend->backend_user);
    }
}

/* ============================================================================
 * Main JIT Execution Dispatcher (Zero Interpreter Fallback — 100.00% TCG!)
 * ========================================================================== */

int64_t rv64_jit_run(aerovm_cpu_t *ctx, int64_t budget, rv64_clint_live_t *clint_live) {
    if (JIT_UNLIKELY(budget <= 0)) {
        return budget;
    }
    if (JIT_UNLIKELY(ctx->jit == NULL)) {
        if (!rv64_jit_ensure_init(ctx)) {
            return budget;
        }
    }
    ctx->qsbr_reclaimed = 0U;
    __atomic_store_n(&ctx->jit_in_run, 1U, __ATOMIC_RELEASE);
    rv64_jit_qsbr_enter(ctx);
    ctx->qsbr_reclaimed = 0U;

    rv64_jit_state_t *jit = ctx->jit;
    rv64_jit_state_t *sh = (jit->shared_owner != NULL) ? jit->shared_owner : jit;
    ctx->jit_clint_live = clint_live;
    ctx->softmmu_fault_pending = 0U;
    rv64_softmmu_sync_active(ctx);
    jit_update_l1_tag(ctx);
    uint32_t flags = jit_compute_flags(ctx);
    uint32_t pending_patch_off = 0U;
    uint32_t pending_patch_flags = 0U;
    uint32_t pending_patch_pa_page = 0U;
    uint8_t  pending_patch_is_cross = 0U;
    uint64_t pending_flush_gen = __atomic_load_n(&sh->flush_gen, __ATOMIC_ACQUIRE);
    uint64_t pending_smc_gen = __atomic_load_n(&sh->smc_gen, __ATOMIC_ACQUIRE);
    int64_t start_budget = budget;

    while (budget > 0) {
        /* 0. Process cross-hart async exit flags (SMC, RFENCE, VRAM flush, IRQ, PAUSE, STOP) */
        rv64_jit_qsbr_enter(ctx);
        if (JIT_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U ||
                         ctx->qsbr_reclaimed != 0U)) {
            if (rv64_process_async_flags(ctx)) {
                ctx->jit_need_interp = 0U;
                break;
            }
            pending_patch_off = 0U;
            flags = jit_compute_flags(ctx);
        }

        /* 1. Handle inline CSRW satp (O(1) lazy SoftMMU + SATP-tagged L1 — ZERO flush!) */
        if (JIT_UNLIKELY(ctx->jit_satp_changed != 0U)) {
            ctx->jit_satp_changed = 0U;
            pending_patch_off = 0U;
            rv64_softmmu_on_satp_change(ctx);
            rv64_jit_on_satp_change(ctx);
        }

        /* 2. Handle deferred SFENCE.VMA without flushing the JIT code cache! */
        if (JIT_UNLIKELY(ctx->jit_sfence_pending != 0U)) {
            pending_patch_off = 0U;
            jit_apply_sfence(ctx);
        }

        /* 3. Deliver pending interrupts immediately after SRET/MRET/ERTN/status/CSR writes */
        if (JIT_UNLIKELY(ctx->jit_check_irq != 0U)) {
            uint8_t irq_mode = ctx->jit_check_irq;
            ctx->jit_check_irq = 0U;
            bool has_irq;
            if (JIT_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
                has_irq = (irq_mode >= 3U) || aerovm_la64_jit_irq_ready(ctx, irq_mode);
            } else {
                has_irq = (irq_mode >= 3U) ||
                          (rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL ||
                          (irq_mode >= 2U && ctx->jit_clint_ticking != 0U);
            }
            if (has_irq) {
                ctx->jit_need_interp = 0U;
                break;
            }
        }

        /* 4. Recompute execution flags & sync SoftMMU bank after traps/SRET/MRET/sstatus/satp/frm */
        if (JIT_UNLIKELY(ctx->jit_flags_dirty != 0U)) {
            ctx->jit_flags_dirty = 0U;
            pending_patch_off = 0U;
            rv64_softmmu_sync_active(ctx);
            jit_update_l1_tag(ctx);
            flags = jit_compute_flags(ctx);
        }
        if (jit->supports_tier0 && JIT_UNLIKELY(ctx->jit_tier_va != 0ULL)) {
            uint64_t tier_va = ctx->jit_tier_va;
            ctx->jit_tier_va = 0ULL;
            pending_patch_off = 0U;
            jit_tier_upgrade(ctx, tier_va);
            continue;
        }

        uint64_t pc = ctx->pc;
        ctx->jit_l1_tag = ((pc >> 63) != 0ULL) ? ctx->jit_l1_tag_high : ctx->jit_l1_tag_low;
        if (JIT_UNLIKELY((pc & (((ctx->isa.ext_mask & AEROVM_EXT_C) != 0ULL) ? 1ULL : 3ULL)) != 0ULL)) {
            pending_patch_off = 0U;
            uint64_t align_cause = (ctx->arch == AEROVM_ARCH_LOONGARCH64) ? LA64_CAUSE_ADEF : RV_CAUSE_INSN_MISALIGNED;
            if (!jit_deliver_fetch_trap(ctx, align_cause, pc, &budget)) {
                break;
            }
            continue;
        }
        if (JIT_UNLIKELY(ctx->arch == AEROVM_ARCH_RISCV64 && ctx->privilege != RV_PRIV_M)) {
            uint32_t sm = (uint32_t)((ctx->satp >> 60) & 0xFULL);
            if (JIT_UNLIKELY(sm != RV_SATP_MODE_BARE && !rv64_satp_mode_is_paged(sm))) {
                pending_patch_off = 0U;
                if (!jit_deliver_fetch_trap(ctx, RV_CAUSE_INSN_PAGE_FAULT, pc, &budget)) {
                    break;
                }
                continue;
            }
        }

        uint32_t l1_idx = (uint32_t)(((pc >> 1) ^ (pc >> 15) ^ (pc >> 29) ^ (uint32_t)ctx->jit_l1_tag) & RV_JIT_L1_MASK);
        rv64_l1_entry_t *l1 = &jit->l1_cache[l1_idx];
        uint8_t *entry_code = NULL;
        uint16_t entry_insns = 0U;

        bool l1_match = (l1->tag == ctx->jit_l1_tag && l1->va_pc == pc && l1->flags == flags);
        if (JIT_LIKELY(pending_patch_off == 0U && l1_match)) {
            entry_code = l1->code;
            entry_insns = (uint16_t)(l1->insn_count & 0x7FFFU);
        } else if (pending_patch_off != 0U && l1_match) {
            /* Direct branch target (same-page OR cross-page after SATP switch) is already
             * in the SATP-tagged L1 VA cache: patch/redirect in O(1) without re-walking
             * fetch translation or the physical TB hash table! */
            jit_try_patch_chain(ctx, sh,
                                pending_patch_off, pending_patch_flags,
                                pending_patch_pa_page, pending_patch_is_cross,
                                pending_flush_gen, pending_smc_gen,
                                pc, flags, l1->code, 0U, false,
                                (l1->insn_count & 0x8000U) == 0U);
            pending_patch_off = 0U;
            entry_code = l1->code;
            entry_insns = (uint16_t)(l1->insn_count & 0x7FFFU);
        } else {
            /* Resolve physical PC & probe VA-Independent Physical-PC TB cache! */
            uint64_t pa_pc = 0ULL;
            const uint8_t *host_page = NULL;
            uint32_t ram_page_4k = 0U;
            uint32_t limit_4k = 0U;
            uint64_t ftc = 0ULL, ftv = 0ULL;
            if (JIT_UNLIKELY(!jit_resolve_fetch_page(ctx, pc, flags, &pa_pc, &host_page, &ram_page_4k, &limit_4k, NULL, &ftc, &ftv))) {
                pending_patch_off = 0U;
                if (!jit_deliver_fetch_trap(ctx, ftc, ftv, &budget)) {
                    break;
                }
                continue;
            }

            rv64_tb_t *tb = NULL;
            uint32_t h = jit_phys_hash(pa_pc, flags);
            for (int32_t tid = __atomic_load_n(&sh->phys_ht_head[h], __ATOMIC_ACQUIRE);
                 tid >= 0; tid = sh->tb_pool[tid].next_in_ht) {
                rv64_tb_t *cand = &sh->tb_pool[tid];
                /* VA-Independent match: (pa_pc, flags) ONLY — ZERO ASLR rejections! */
                if (!__atomic_load_n(&cand->valid, __ATOMIC_ACQUIRE) ||
                    cand->pa_pc != pa_pc || cand->flags != flags) {
                    continue;
                }
                if (JIT_UNLIKELY(cand->pa_page2 != RV_JIT_NO_PAGE2)) {
                    uint64_t next_va = (pc & ~0xFFFULL) + 0x1000ULL;
                    uint64_t pa2 = 0ULL;
                    const uint8_t *hp2 = NULL;
                    uint32_t p4k2 = 0U, lim2 = 0U;
                    bool is_zero2 = false;
                    uint64_t tc2 = 0ULL, tv2 = 0ULL;
                    if (!jit_resolve_fetch_page(ctx, next_va, flags, &pa2, &hp2, &p4k2, &lim2, &is_zero2, &tc2, &tv2) ||
                        lim2 < 2U || p4k2 != cand->pa_page2) {
                        continue;
                    }
                }
                tb = cand;
                break;
            }

            if (tb == NULL) {
                tb = jit_compile_tb(ctx, pc, pa_pc, host_page, ram_page_4k, limit_4k, flags, &ftc, &ftv);
                if (tb == NULL) {
                    pending_patch_off = 0U;
                    if (ftc != 0ULL) {
                        if (!jit_deliver_fetch_trap(ctx, ftc, ftv, &budget)) {
                            break;
                        }
                        continue;
                    }
                    break;
                }
            }

            if (jit->is_shared_smp) {
                jit->tb_alloc_used = sh->tb_alloc_used;
                jit->code_used = sh->code_used;
                /* Record this hart's L1 residency bit in smc_code_page_4k when reusing a TB
                 * compiled by another hart, so cross-hart SMC invalidates our private L1! */
                aerovm_vm_core_t *m_sh = ctx->machine;
                uint64_t my_bit_l1 = 1ULL << ctx->hart_id;
                if (m_sh != NULL && m_sh->smc_code_page_4k != NULL) {
                    uint32_t p1 = tb->pa_page1;
                    if ((p1 & RV_JIT_ROM_PAGE_FLAG) == 0U && p1 < m_sh->smc_code_page_4k_len &&
                        (__atomic_load_n(&m_sh->smc_code_page_4k[p1], __ATOMIC_RELAXED) & my_bit_l1) == 0ULL) {
                        uint64_t pv1 = __atomic_fetch_or(&m_sh->smc_code_page_4k[p1], my_bit_l1, __ATOMIC_SEQ_CST);
                        if (pv1 == 0ULL) {
                            rv64_softmmu_mark_code_page(ctx, p1);
                            if (m_sh->num_harts > 1U) rv64_smc_notify_code_page_cross_hart(ctx, p1);
                        }
                    }
                    uint32_t p2 = tb->pa_page2;
                    if (JIT_UNLIKELY(p2 != RV_JIT_NO_PAGE2) &&
                        (p2 & RV_JIT_ROM_PAGE_FLAG) == 0U && p2 < m_sh->smc_code_page_4k_len &&
                        (__atomic_load_n(&m_sh->smc_code_page_4k[p2], __ATOMIC_RELAXED) & my_bit_l1) == 0ULL) {
                        uint64_t pv2 = __atomic_fetch_or(&m_sh->smc_code_page_4k[p2], my_bit_l1, __ATOMIC_SEQ_CST);
                        if (pv2 == 0ULL) {
                            rv64_softmmu_mark_code_page(ctx, p2);
                            if (m_sh->num_harts > 1U) rv64_smc_notify_code_page_cross_hart(ctx, p2);
                        }
                    }
                }
            } else {
                bool fetch_sv39 = ((flags & 3U) != RV_PRIV_M) && ((flags & TB_FLAG_SV39) != 0U);
                if (fetch_sv39) {
                    uint64_t cur_vp = pc & ~0xFFFULL;
                    jit_observe_sv39_page_va(ctx, jit, tb->pa_page1, cur_vp, &pending_patch_off);
                    if (JIT_UNLIKELY(tb->pa_page2 != RV_JIT_NO_PAGE2)) {
                        jit_observe_sv39_page_va(ctx, jit, tb->pa_page2, cur_vp + 0x1000ULL,
                                                 &pending_patch_off);
                    }
                }
            }

            /* Populate O(1) SATP-tagged L1 VA jump cache, TB single-slot tracker & sub-page filter */
            l1->va_pc = pc;
            l1->code = tb->code;
            l1->tag = ctx->jit_l1_tag;
            l1->flags = flags;
            l1->insn_count = (uint16_t)(tb->insn_count |
                ((tb->pa_page2 != RV_JIT_NO_PAGE2) ? 0x8000U : 0U));
            if (!jit->is_shared_smp) {
                uint16_t want_meta = (uint16_t)(0x8000U | (l1_idx & 0x7FFFU));
                if (tb->l1_slot_meta == 0U) {
                    tb->l1_slot_meta = want_meta;
                } else if (tb->l1_slot_meta != 1U && tb->l1_slot_meta != want_meta) {
                    uint32_t prev_idx = (uint32_t)(tb->l1_slot_meta & 0x7FFFU);
                    const rv64_l1_entry_t *pl1 = &jit->l1_cache[prev_idx];
                    if (pl1->code != tb->code || pl1->tag == 0ULL || (pl1->tag >> 32) != jit->va_gen) {
                        tb->l1_slot_meta = want_meta;
                    } else {
                        tb->l1_slot_meta = 1U;
                    }
                }
            }
            jit_l1_filter_record_va(jit, pc & ~0xFFFULL, l1_idx, false);
            if (JIT_UNLIKELY(tb->pa_page2 != RV_JIT_NO_PAGE2)) {
                jit_l1_filter_record_va(jit, (pc & ~0xFFFULL) + 0x1000ULL, l1_idx, true);
            }

            /* Apply direct TB-to-TB chaining (same-page in shared SMP; same-page + cross-page in 1-hart!) */
            if (pending_patch_off != 0U) {
                jit_try_patch_chain(ctx, sh,
                                    pending_patch_off, pending_patch_flags,
                                    pending_patch_pa_page, pending_patch_is_cross,
                                    pending_flush_gen, pending_smc_gen,
                                    pc, flags, tb->code, tb->pa_page1, true,
                                    tb->pa_page2 == RV_JIT_NO_PAGE2);
                pending_patch_off = 0U;
            }

            entry_code = tb->code;
            entry_insns = tb->insn_count;
        }

        if (JIT_UNLIKELY(budget < (int64_t)entry_insns)) {
            /* BUDGET_LT_TB: execute via dedicated cached 1-insn TB (0% main-TB overhead, 0 fallback!) */
            uint64_t pa_pc = 0ULL;
            const uint8_t *host_page = NULL;
            uint32_t ram_page_4k = 0U;
            uint32_t limit_4k = 0U;
            uint64_t ftc = 0ULL, ftv = 0ULL;
            if (JIT_UNLIKELY(!jit_resolve_fetch_page(ctx, pc, flags, &pa_pc, &host_page, &ram_page_4k, &limit_4k, NULL, &ftc, &ftv))) {
                pending_patch_off = 0U;
                if (!jit_deliver_fetch_trap(ctx, ftc, ftv, &budget)) {
                    break;
                }
                continue;
            }
            uint8_t *ss_code = jit_get_or_compile_ss_tb(ctx, pc, pa_pc, host_page, ram_page_4k, limit_4k, flags, budget, &ftc, &ftv);
            if (JIT_UNLIKELY(ss_code == NULL)) {
                pending_patch_off = 0U;
                if (ftc != 0ULL) {
                    if (!jit_deliver_fetch_trap(ctx, ftc, ftv, &budget)) {
                        break;
                    }
                    continue;
                }
                break;
            }
            pending_patch_off = 0U;
            entry_code = ss_code;
            entry_insns = 1U;
        }

        ctx->cur_va_page = pc & ~0xFFFULL;
        ctx->jit_last_patch_off = 0U;
        ctx->jit_need_interp = 0U;
        pending_flush_gen = __atomic_load_n(&sh->flush_gen, __ATOMIC_ACQUIRE);
        pending_smc_gen = __atomic_load_n(&sh->smc_gen, __ATOMIC_ACQUIRE);
        rv64_jit_os_flush_icache(jit);
        rv64_jit_os_write_protect(true);
        int64_t next_budget = jit->enter_fn(ctx, budget, entry_code);
        rv64_jit_os_write_protect(false);
        int64_t executed = budget - next_budget;
        budget = next_budget;

        if (JIT_UNLIKELY(ctx->jit_exit_code != 0U)) {
            break;
        }
        if (JIT_UNLIKELY(ctx->ple_yield_hint != 0U)) {
            break;
        }
        if (JIT_UNLIKELY(ctx->jit_need_interp != 0U)) {
            break;
        }
        if (JIT_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U ||
                         ctx->qsbr_reclaimed != 0U)) {
            if (rv64_process_async_flags(ctx)) {
                break;
            }
            pending_patch_off = 0U;
            flags = jit_compute_flags(ctx);
            continue;
        }
        if (JIT_UNLIKELY(executed == 0)) {
            /* Chained into another TB whose entry budget check exited with budget < tb2->insn_count */
            pending_patch_off = 0U;
            if (jit->supports_tier0 && budget > 0) {
                uint64_t p = ctx->pc;
                uint32_t idx = (uint32_t)(((p >> 1) ^ (p >> 15) ^ (p >> 29) ^
                                           (uint32_t)ctx->jit_l1_tag) & RV_JIT_L1_MASK);
                rv64_l1_entry_t *e = &jit->l1_cache[idx];
                if (e->tag == ctx->jit_l1_tag && e->va_pc == p && e->flags == flags) {
                    e->tag = 0ULL;
                }
            }
            continue;
        }

        pending_patch_off = ctx->jit_last_patch_off;
        pending_patch_flags = ctx->jit_last_patch_flags;
        pending_patch_pa_page = ctx->jit_last_patch_pa_page;
        pending_patch_is_cross = ctx->jit_last_patch_is_cross;
    }

    /* Ensure any deferred SATP/SFENCE.VMA from the very last TB before exit is applied! */
    if (JIT_UNLIKELY(ctx->jit_satp_changed != 0U)) {
        ctx->jit_satp_changed = 0U;
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
    if (JIT_UNLIKELY(ctx->jit_sfence_pending != 0U)) {
        jit_apply_sfence(ctx);
    }
    ctx->jit_flags_dirty = 0U;
    ctx->jit_check_irq = 0U;
    ctx->softmmu_fault_pending = 0U;

    /* Flush all remaining un-flushed executed steps to mcycle/minstret/CLINT exactly once! */
    rv64_clint_flush_steps(ctx, budget);
    ctx->jit_clint_live = NULL;

    if (start_budget > budget) {
        ctx->jit_exec_steps += (uint64_t)(start_budget - budget);
    }

    __atomic_store_n(&ctx->jit_in_run, 0U, __ATOMIC_RELEASE);
    return budget;
}

#else /* !RV_JIT_SUPPORTED */

bool rv64_jit_ensure_init(aerovm_cpu_t *ctx) {
    if (ctx != NULL) {
        ctx->jit_failed = 1;
    }
    return false;
}

void rv64_jit_destroy(aerovm_cpu_t *ctx) { (void)ctx; }
void rv64_jit_destroy_shared(aerovm_vm_core_t *m) { (void)m; }
void rv64_jit_flush(aerovm_cpu_t *ctx) {
    if (ctx != NULL && ctx->machine != NULL) {
        uint64_t clear_mask = ~(1ULL << ctx->hart_id);
        for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
            __atomic_fetch_and(&ctx->machine->pflash[s].has_jit_tb, clear_mask, __ATOMIC_SEQ_CST);
        }
    }
}
void rv64_jit_invalidate_va_cache(aerovm_cpu_t *ctx) { (void)ctx; }
void rv64_jit_invalidate_va_asid(aerovm_cpu_t *ctx, uint64_t asid) { (void)ctx; (void)asid; }
void rv64_jit_invalidate_va_page(aerovm_cpu_t *ctx, uint64_t va) { (void)ctx; (void)va; }
void rv64_jit_record_superpage(aerovm_cpu_t *ctx, uint64_t vpn, uint8_t level) { (void)ctx; (void)vpn; (void)level; }
void rv64_jit_record_superpage_mask(aerovm_cpu_t *ctx, uint64_t sbase, uint64_t smask) { (void)ctx; (void)sbase; (void)smask; }
void rv64_jit_invalidate_phys_page(aerovm_cpu_t *ctx, uint32_t ram_page_4k) { (void)ctx; (void)ram_page_4k; }
void rv64_jit_on_satp_change(aerovm_cpu_t *ctx) { (void)ctx; }
void rv64_jit_on_ram_resize(aerovm_cpu_t *ctx) { (void)ctx; }
int64_t rv64_jit_run(aerovm_cpu_t *ctx, int64_t budget, rv64_clint_live_t *clint_live) {
    (void)ctx; (void)clint_live; return budget;
}
bool rv64_jit_is_active(aerovm_cpu_t *ctx) { (void)ctx; return false; }
int32_t rv64_jit_compiled_blocks(const aerovm_cpu_t *ctx) { (void)ctx; return 0; }
bool aerovm_register_jit_opt_pass(const aerovm_jit_opt_pass_t *p) { (void)p; return false; }
size_t aerovm_jit_opt_pass_count(void) { return 0U; }
const aerovm_jit_opt_pass_t *aerovm_jit_opt_pass_at(size_t i) { (void)i; return NULL; }
bool aerovm_jit_opt_pass_is_enabled(size_t i) { (void)i; return false; }
bool aerovm_jit_opt_pass_set_enabled(const char *n, bool e) { (void)n; (void)e; return false; }
bool aerovm_jit_opt_pass_set_only_csv(const char *c) { (void)c; return false; }
void aerovm_jit_opt_pass_stats(size_t i, uint64_t *inv, uint64_t *hits) {
    (void)i; if (inv) *inv = 0ULL; if (hits) *hits = 0ULL;
}
void aerovm_jit_opt_pass_reset_stats(void) {}
bool aerovm_register_jit_idiom(const aerovm_jit_idiom_t *id) { (void)id; return false; }
size_t aerovm_jit_idiom_count(void) { return 0U; }
const aerovm_jit_idiom_t *aerovm_jit_idiom_at(size_t i) { (void)i; return NULL; }
bool aerovm_jit_idiom_is_enabled(size_t i) { (void)i; return false; }
bool aerovm_jit_idiom_set_enabled(const char *n, bool e) { (void)n; (void)e; return false; }
uint64_t aerovm_jit_idiom_matches(size_t i) { (void)i; return 0ULL; }
void aerovm_jit_idiom_reset_stats(void) {}
bool aerovm_register_jit_backend(const aerovm_jit_backend_t *b) { (void)b; return false; }
size_t aerovm_jit_backend_count(void) { return 0U; }
const aerovm_jit_backend_t *aerovm_jit_backend_at(size_t i) { (void)i; return NULL; }
const aerovm_jit_backend_t *aerovm_jit_active_backend(void) { return NULL; }
bool aerovm_select_jit_backend(const char *n) { (void)n; return false; }

#endif /* RV_JIT_SUPPORTED */

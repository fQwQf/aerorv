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
#include "jit/jit_guest_traits.h"
#include "jit/jit_regalloc_plan.h"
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


#include "jit/jit_cache_inl.h"
#include "jit/jit_rv64_frontend_inl.h"

#include "jit/jit_idiom_registry.h"
#include "jit/jit_opt_common.h"

#if RV_JIT_A64
#include "jit/host/aarch64/jit_a64_translate.h"
#elif RV_JIT_X64
#include "jit/host/x86_64/x64_compile_inl.h"
#endif


#include "jit/jit_registry_inl.h"
#include "jit/jit_compile_driver_inl.h"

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
                          (irq_mode >= 2U && (ctx->jit_clint_ticking != 0U ||
                                             (ctx->mtime_live_wallclock != 0U && clint_live != NULL &&
                                              clint_live->has_clint && clint_live->sbi_timer_armed)));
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
            uint64_t align_cause = jit_guest_traits(ctx)->cause_fetch_misaligned;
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

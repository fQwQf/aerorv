#ifndef AEROVM_CORE_JIT_HELPERS_H
#define AEROVM_CORE_JIT_HELPERS_H

/* ============================================================================
 * Instruction Fetch (Fast Bare & Fast Sv39 TLB Paths + Exact Slow Path)
 * ========================================================================== */

RV_INLINE bool fetch16_phys(const aerovm_cpu_t *ctx, uint64_t pa, uint16_t *out_half,
                            uint64_t *trap_cause, uint64_t *trap_tval) {
    uint64_t f16_off = 0ULL;
    if (RV_LIKELY(ram_gpa_to_offset_m(ctx->machine, pa, 2ULL, &f16_off))) {
        *out_half = ram_read_u16_off(ctx, f16_off);
        return true;
    }
    if ((pa & 1ULL) == 0ULL) {
        const uint8_t *pf_page = pflash_resolve_read_page(ctx, pa & ~0xFFFULL);
        if (pf_page == NULL) {
            pf_page = aux_mem_resolve_page_m(ctx->machine, pa & ~0xFFFULL, false);
        }
        if (pf_page != NULL) {
            *out_half = read_le16(pf_page + (pa & 0xFFFULL));
            return true;
        }
    }
    *trap_cause = RV_CAUSE_INSN_ACCESS_FAULT;
    *trap_tval = pa;
    return false;
}

RV_INLINE bool fetch_insn(aerovm_cpu_t *ctx, uint32_t *out_insn, int *out_len,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    uint64_t pc = ctx->pc;
    bool has_c = (ctx->isa.ext_mask & AEROVM_EXT_C) != 0ULL;
    if (RV_UNLIKELY((pc & (has_c ? 1ULL : 3ULL)) != 0ULL)) {
        *trap_cause = RV_CAUSE_INSN_MISALIGNED;
        *trap_tval = pc;
        return false;
    }

    uint16_t low16;
    if (ctx->privilege == RV_PRIV_M || ctx->satp == 0ULL) {
        /* Ultra-fast M-mode / Bare RAM fetch path */
        const aerovm_vm_core_t *m = ctx->machine;
        uint64_t off = 0ULL;
        if (RV_LIKELY(ram_gpa_to_offset_m(m, pc, 4ULL, &off) &&
                      (off & RV_RAM_PAGE_MASK) <= RV_RAM_PAGE_SIZE - 4U)) {
            const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
            uint32_t poff = (uint32_t)(off & RV_RAM_PAGE_MASK);
            low16 = page ? read_le16(page + poff) : 0U;
            if ((low16 & 0x3U) != 0x3U) {
                *out_len = 2;
                if (RV_UNLIKELY((!has_c || !rv64_expand_compressed(low16, out_insn)))) {
                    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                    *trap_tval = (uint64_t)low16;
                    return false;
                }
                return true;
            }
            uint16_t high16 = page ? read_le16(page + poff + 2U) : 0U;
            *out_len = 4;
            *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
            return true;
        }

        /* Fast M-mode / Bare PFlash XIP fetch path (same 4 KiB page) */
        {
            const uint8_t *pf_page = pflash_resolve_read_page(ctx, pc & ~0xFFFULL);
            if (pf_page == NULL) {
                pf_page = aux_mem_resolve_page_m(ctx->machine, pc & ~0xFFFULL, false);
            }
            if (pf_page != NULL) {
                uint32_t poff = (uint32_t)(pc & 0xFFFULL);
                low16 = read_le16(pf_page + poff);
                if ((low16 & 0x3U) != 0x3U) {
                    *out_len = 2;
                    if (RV_UNLIKELY((!has_c || !rv64_expand_compressed(low16, out_insn)))) {
                        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                        *trap_tval = (uint64_t)low16;
                        return false;
                    }
                    return true;
                }
                if (RV_LIKELY(poff != 0xFFEU)) {
                    uint16_t high16 = read_le16(pf_page + poff + 2U);
                    *out_len = 4;
                    *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
                    return true;
                }
                uint16_t high16;
                if (!fetch16_phys(ctx, pc + 2ULL, &high16, trap_cause, trap_tval)) {
                    return false;
                }
                *out_len = 4;
                *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
                return true;
            }
        }

        if (!fetch16_phys(ctx, pc, &low16, trap_cause, trap_tval)) {
            return false;
        }
        if ((low16 & 0x3U) != 0x3U) {
            *out_len = 2;
            if ((!has_c || !rv64_expand_compressed(low16, out_insn))) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)low16;
                return false;
            }
            return true;
        }
        uint16_t high16;
        if (!fetch16_phys(ctx, pc + 2ULL, &high16, trap_cause, trap_tval)) {
            return false;
        }
        *out_len = 4;
        *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
        return true;
    }

    /* Sv39 translated fetch */
    uint64_t pa_low;
    uint8_t *hp_low = NULL;
    if (RV_UNLIKELY(!mmu_translate(ctx, pc, RV_ACC_FETCH, &pa_low, &hp_low, trap_cause, trap_tval))) {
        return false;
    }

    uint32_t page_off = (uint32_t)(pc & 0xFFFULL);
    if (RV_LIKELY(hp_low != NULL)) {
        low16 = read_le16(hp_low + page_off);
        if ((low16 & 0x3U) != 0x3U) {
            *out_len = 2;
            if (RV_UNLIKELY((!has_c || !rv64_expand_compressed(low16, out_insn)))) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)low16;
                return false;
            }
            return true;
        }
        if (RV_LIKELY(page_off != 0xFFEU)) {
            uint16_t high16 = read_le16(hp_low + page_off + 2U);
            *out_len = 4;
            *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
            return true;
        }
    } else {
        if (!fetch16_phys(ctx, pa_low, &low16, trap_cause, trap_tval)) {
            return false;
        }
        if ((low16 & 0x3U) != 0x3U) {
            *out_len = 2;
            if ((!has_c || !rv64_expand_compressed(low16, out_insn))) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)low16;
                return false;
            }
            return true;
        }
    }

    uint64_t pa_high;
    if (page_off != 0xFFEU) {
        pa_high = pa_low + 2ULL;
    } else {
        if (!mmu_translate(ctx, pc + 2ULL, RV_ACC_FETCH, &pa_high, NULL, trap_cause, trap_tval)) {
            return false;
        }
    }
    uint16_t high16;
    if (!fetch16_phys(ctx, pa_high, &high16, trap_cause, trap_tval)) {
        return false;
    }
    *out_len = 4;
    *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
    return true;
}

/* ============================================================================
 * CLINT Sync Helper
 * ========================================================================== */

RV_INLINE void clint_sync_to_cpu(aerovm_cpu_t *ctx, uint64_t mtime, uint64_t mtimecmp,
                                 uint64_t stimecmp, bool sbi_timer_armed, int msip) {
    ctx->time_value = mtime;
    uint64_t set_bits = 0ULL;
    uint64_t clr_bits = 0ULL;
    if (msip != 0) {
        set_bits |= RV_MIP_MSIP;
    } else {
        clr_bits |= RV_MIP_MSIP;
    }
    if (mtime >= mtimecmp) {
        set_bits |= RV_MIP_MTIP;
    } else {
        clr_bits |= RV_MIP_MTIP;
    }
    if (sbi_timer_armed) {
        if (mtime >= stimecmp) {
            set_bits |= RV_MIP_STIP;
        } else {
            clr_bits |= RV_MIP_STIP;
        }
    }
    rv64_mip_update_atomic(ctx, set_bits, clr_bits);
}

/* ============================================================================
 * TCG Zero-Fallback Typed C Runtime Helpers (100% Interpreter Parity!)
 * ========================================================================== */

static uint64_t rv64_clint_live_refresh_time(aerovm_cpu_t *ctx, rv64_clint_live_t *clint);

void rv64_clint_flush_steps(aerovm_cpu_t *ctx, int64_t current_r12) {
    rv64_clint_live_t *clint = ctx->jit_clint_live;
    if (clint == NULL) {
        return;
    }
    int64_t delta = clint->jit_budget_base - current_r12;
    bool synced = false;
    if (delta > 0) {
        clint->jit_budget_base = current_r12;
        ctx->mcycle += (uint64_t)delta;
        ctx->minstret += (uint64_t)delta;
        clint->clint_accum += (uint32_t)delta;
        if (clint->clint_accum >= 256U) {
            uint32_t batches = clint->clint_accum >> 8;
            clint->clint_accum &= 255U;
            if (clint->has_clint && clint->ticks_per_256 > 0ULL) {
                clint->mtime += (uint64_t)batches * clint->ticks_per_256;
                clint_sync_to_cpu(ctx, clint->mtime, clint->mtimecmp,
                                  clint->stimecmp, clint->sbi_timer_armed, clint->msip);
                synced = true;
            }
        }
    }
    if (clint->has_clint && ctx->mtime_live_wallclock != 0U) {
        uint64_t prev_mt = clint->mtime;
        uint64_t live_mt = rv64_clint_live_refresh_time(ctx, clint);
        if (!synced && (live_mt != prev_mt || ctx->time_value != live_mt)) {
            clint_sync_to_cpu(ctx, clint->mtime, clint->mtimecmp,
                              clint->stimecmp, clint->sbi_timer_armed, clint->msip);
        }
    }
}

int rv64_jit_handle_trap_raw(aerovm_cpu_t *ctx, uint64_t cause, uint64_t tval) {
    return handle_trap(ctx, cause, tval);
}

/* Native SHA-256 round-loop accelerator (AArch64 ARMv8 SHA2 / x86_64 SHA-NI). */
#if defined(__x86_64__) && defined(__linux__)
#include <cpuid.h>
bool rv64_host_has_sha2(void) {
    static int cached = -1;
    if (cached < 0) {
        unsigned int eax = 0U, ebx = 0U, ecx = 0U, edx = 0U;
        int ok = 0;
        if (__get_cpuid(1U, &eax, &ebx, &ecx, &edx) &&
            (ecx & (1U << 9)) != 0U &&          /* SSSE3 */
            (ecx & (1U << 19)) != 0U) {         /* SSE4.1 */
            eax = 0U; ebx = 0U; ecx = 0U; edx = 0U;
            if (__get_cpuid_count(7U, 0U, &eax, &ebx, &ecx, &edx) &&
                (ebx & (1U << 29)) != 0U) {     /* SHA-NI */
                ok = 1;
            }
        }
        cached = ok;
    }
    return cached != 0;
}
#elif defined(__aarch64__) && defined(__linux__)
bool rv64_host_has_sha2(void) {
    static int cached = -1;
    if (cached < 0) {
        unsigned long hwcap = getauxval(AT_HWCAP);
        cached = ((hwcap & (1UL << 6)) != 0UL) ? 1 : 0; /* HWCAP_SHA2 */
    }
    return cached != 0;
}
#elif defined(__aarch64__) && defined(__APPLE__)
bool rv64_host_has_sha2(void) {
    static int cached = -1;
    if (cached < 0) {
        int value = 0;
        size_t size = sizeof(value);
        cached = (sysctlbyname("hw.optional.armv8_2_sha2", &value, &size,
                               NULL, 0) == 0 && value != 0) ? 1 : 0;
    }
    return cached != 0;
}
#else
bool rv64_host_has_sha2(void) {
    return false;
}
#endif

#include "../jit/batch/jit_batch_exec.h"

static _Alignas(4096) uint8_t s_jit_plugin_zero_page[4096];

uint8_t *rv64_jit_translate_ram(aerovm_cpu_t *ctx, uint64_t guest_va, bool is_write, uint32_t *out_page_rem) {
    if (out_page_rem != NULL) *out_page_rem = 0U;
    if (ctx == NULL || ctx->machine == NULL) return NULL;
    aerovm_vm_core_t *m = ctx->machine;
    if (ctx->privilege == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL) return NULL;

    uint64_t pa = guest_va;
    if (needs_data_translation(ctx)) {
        uint8_t *hp_unused = NULL;
        uint64_t tc = 0ULL, tv = 0ULL;
        if (!mmu_translate(ctx, guest_va, is_write ? RV_ACC_STORE : RV_ACC_LOAD,
                           &pa, &hp_unused, &tc, &tv)) {
            return NULL;
        }
    }
    uint64_t page_ram_off = 0ULL;
    if (!ram_gpa_to_offset_m(m, pa & ~0xFFFULL, 4096ULL, &page_ram_off)) return NULL;
    uint64_t ram_off = page_ram_off | (pa & 0xFFFULL);
    if (is_write) {
        uint32_t p4k = (uint32_t)(ram_off >> 12);
        if (m->smc_code_page_4k != NULL && p4k < m->smc_code_page_4k_len &&
            __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_ACQUIRE) != 0U) {
            return NULL;
        }
        uint8_t *page64 = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT));
        if (page64 == NULL) return NULL;
        if (out_page_rem != NULL) *out_page_rem = (uint32_t)(4096ULL - (guest_va & 0xFFFULL));
        return page64 + (ram_off & RV_RAM_PAGE_MASK);
    } else {
        uint8_t *page64 = __atomic_load_n(&m->pages[(uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        if (out_page_rem != NULL) *out_page_rem = (uint32_t)(4096ULL - (guest_va & 0xFFFULL));
        if (page64 == NULL) return s_jit_plugin_zero_page + (guest_va & 0xFFFULL);
        return page64 + (ram_off & RV_RAM_PAGE_MASK);
    }
}

static int aerovm_la64_exec_insn(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *io_next_pc,
                                 uint64_t *trap_cause, uint64_t *trap_tval);
static int64_t aerovm_la64_jit_helper_sys(aerovm_cpu_t *ctx, uint32_t insn,
                                          uint64_t packed_len_ret, uint64_t r12_tb_start);
static int32_t aerovm_la64_run_slice(aerovm_cpu_t *ctx, int32_t maxSteps,
                                     const int64_t *cparams, int64_t out[14]);

int rv64_jit_step_guest_insn(aerovm_cpu_t *ctx, uint32_t insn, uint64_t pc, uint8_t len) {
    if (ctx != NULL && RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        ctx->pc = pc;
        uint64_t seq_next = pc + (uint64_t)len, next_pc = seq_next, tc = 0ULL, tv = 0ULL;
        int st = aerovm_la64_exec_insn(ctx, insn, &next_pc, &tc, &tv);
        ctx->regs[0] = 0ULL;
        if (st == STEP_OK) {
            ctx->pc = next_pc;
            if ((insn >> 26) == 0x01U) { ctx->jit_flags_dirty = 1U; ctx->jit_check_irq = 2U; return -1; }
            return (next_pc != seq_next) ? -1 : 1;
        }
        if (st == STEP_TRAP) {
            if (handle_trap(ctx, tc, tv) == RV_EXIT_UNHANDLED_TRAP) { ctx->jit_exit_code = RV_EXIT_UNHANDLED_TRAP; return 0; }
            ctx->mcycle--; ctx->minstret--; ctx->jit_flags_dirty = 1U; return -1;
        }
        if (st == STEP_WFI) { ctx->pc = next_pc; ctx->jit_exit_code = RV_EXIT_WFI; return -1; }
        if (st == STEP_MMIO_READ) { ctx->jit_exit_code = RV_EXIT_MMIO_READ; ctx->jit_vm_exit_steps++; return 0; }
        if (st == STEP_MMIO_WRITE) { ctx->jit_exit_code = RV_EXIT_MMIO_WRITE; ctx->jit_vm_exit_steps++; return 0; }
        return 0;
    }
    if (ctx == NULL) return 0;
    ctx->pc = pc;
    uint64_t seq_next = pc + (uint64_t)len;
    uint64_t next_pc = seq_next;
    uint64_t trap_cause = 0ULL;
    uint64_t trap_tval = 0ULL;
    uint64_t smc_before = (ctx->jit != NULL) ? ctx->jit->smc_gen : 0ULL;
    int st = execute_insn32(ctx, insn, (int)len, &next_pc, &trap_cause, &trap_tval);
    if (RV_LIKELY(st == STEP_OK)) {
        ctx->pc = next_pc;
        uint32_t op = insn & 0x7FU;
        if (op == 0x73U || op == 0x0FU) {
            ctx->jit_flags_dirty = 1U;
            if (op == 0x73U) ctx->jit_check_irq = 2U;
            return -1;
        }
        if (ctx->jit != NULL && ctx->jit->smc_gen != smc_before) {
            return -1;
        }
        if (next_pc != seq_next || op == 0x67U) {
            return -1;
        }
        return 1;
    }
    if (st == STEP_TRAP) {
        if (RV_UNLIKELY(trap_cause == RV_CAUSE_BREAKPOINT && ctx->machine != NULL)) {
            aerovm_ebreak_hook_fn fn = __atomic_load_n(&ctx->machine->ebreak_hook, __ATOMIC_ACQUIRE);
            if (fn != NULL) {
                int hr = fn(ctx->machine->public_handle, ctx->hart_id, ctx->pc, ctx->machine->ebreak_hook_user);
                if (hr != AEROVM_EBREAK_PASSTHROUGH) {
                    ctx->regs[0] = 0ULL;
                    ctx->jit_flags_dirty = 1U;
                    if (hr == AEROVM_EBREAK_HALT) {
                        __atomic_fetch_or(&ctx->async_exit_flags, RV_EXIT_FLAG_STOP, __ATOMIC_SEQ_CST);
                        return 0;
                    }
                    return -1;
                }
            }
        }
        int tres = handle_trap(ctx, trap_cause, trap_tval);
        if (tres == RV_EXIT_UNHANDLED_TRAP) {
            ctx->jit_exit_code = RV_EXIT_UNHANDLED_TRAP;
            return 0;
        }
        ctx->mcycle--;
        ctx->minstret--;
        ctx->jit_flags_dirty = 1U;
        return -1;
    }
    if (st == STEP_WFI) {
        ctx->pc = next_pc;
        if ((rv64_mip_load_atomic(ctx) & ctx->mie) == 0ULL) {
            ctx->jit_exit_code = RV_EXIT_WFI;
        }
        return -1;
    }
    if (st == STEP_ECALL) {
        ctx->jit_exit_code = RV_EXIT_ECALL;
        return 0;
    }
    if (st == STEP_SBI_ECALL) {
        ctx->jit_exit_code = RV_EXIT_SBI_ECALL;
        return 0;
    }
    if (st == STEP_MMIO_READ) {
        ctx->jit_exit_code = RV_EXIT_MMIO_READ;
        ctx->jit_vm_exit_steps++;
        return 0;
    }
    if (st == STEP_MMIO_WRITE) {
        ctx->jit_exit_code = RV_EXIT_MMIO_WRITE;
        ctx->jit_vm_exit_steps++;
        return 0;
    }
    return 0;
}

int64_t rv64_jit_helper_trap(aerovm_cpu_t *ctx, uint64_t cause, uint64_t tval, uint64_t retired_before) {
    if (RV_UNLIKELY(cause == RV_CAUSE_BREAKPOINT && ctx->arch == AEROVM_ARCH_RISCV64 && ctx->machine != NULL)) {
        aerovm_ebreak_hook_fn fn = __atomic_load_n(&ctx->machine->ebreak_hook, __ATOMIC_ACQUIRE);
        if (fn != NULL) {
            int hr = fn(ctx->machine->public_handle, ctx->hart_id, ctx->pc, ctx->machine->ebreak_hook_user);
            if (hr != AEROVM_EBREAK_PASSTHROUGH) {
                ctx->regs[0] = 0ULL;
                if (hr == AEROVM_EBREAK_HALT) {
                    __atomic_fetch_or(&ctx->async_exit_flags, RV_EXIT_FLAG_STOP, __ATOMIC_SEQ_CST);
                }
                ctx->jit_flags_dirty = 1U;
                return (int64_t)(retired_before + 1ULL);
            }
        }
    }
    int tres = handle_trap(ctx, cause, tval);
    if (tres == RV_EXIT_UNHANDLED_TRAP) {
        ctx->jit_exit_code = RV_EXIT_UNHANDLED_TRAP;
        return (int64_t)retired_before;
    }
    /* Exact STEP_TRAP parity: trap consumes 1 step & 1 clint_accum, NOT mcycle/minstret! */
    ctx->mcycle--;
    ctx->minstret--;
    ctx->jit_flags_dirty = 1U;
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_ld_slow(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->softmmu_fault_pending != 0U) {
        ctx->softmmu_fault_pending = 0U;
        return rv64_jit_helper_trap(ctx, ctx->softmmu_fault_cause, ctx->softmmu_fault_tval, retired_before);
    }

    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint32_t rd   = (insn >> 7) & 0x1FU;
    uint32_t f3   = (insn >> 12) & 0x7U;
    uint32_t rs1  = (insn >> 15) & 0x1FU;
    uint64_t addr = RV_UNLIKELY((op & 3U) != 3U)
                        ? (((op & 3U) == 1U)
                            ? (ctx->regs[rs1] + (uint64_t)(int64_t)(int16_t)(uint16_t)(((((op >> 4) & 3U) << 12) | (insn >> 20)) << 2))
                            : (ctx->regs[rs1] + ctx->regs[(insn >> 20) & 0x1FU]))
                        : (ctx->regs[rs1] + imm_i(insn));
    uint64_t next_pc = ctx->pc + insn_len;
    bool is_fp = ((op | 1U) == 0x07U);
    int width;
    bool is_signed;
    if (is_fp) {
        width = (f3 == 2U) ? 4 : 8;
        is_signed = false;
    } else {
        width = (f3 == 0U || f3 == 4U) ? 1 :
                (f3 == 1U || f3 == 5U) ? 2 :
                (f3 == 2U || f3 == 6U) ? 4 : 8;
        is_signed = (f3 <= 2U);
    }

    uint64_t raw = 0ULL;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    int st = guest_load(ctx, addr, width, is_signed, is_fp, rd, next_pc, &raw, &tc, &tv);
    if (st == STEP_OK) {
        if (is_fp) {
            if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
                ctx->fregs[rd] = (width == 4) ? (raw & 0xFFFFFFFFULL) : raw;
            } else {
                ctx->fregs[rd] = (width == 4) ? fp_box_f32_bits((uint32_t)raw) : raw;
                csr_mark_fp_dirty(ctx);
            }
            aerovm_note_state_dirty(ctx, RV_STATE_DIRTY_FP);
        } else if (rd != 0U) {
            uint64_t val;
            if (width == 1)      val = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
            else if (width == 2) val = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
            else if (width == 4) val = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
            else                 val = raw;
            ctx->regs[rd] = val;
        }
        ctx->pc = next_pc;
        return (int64_t)(retired_before + 1ULL);
    }
    if (st == STEP_TRAP) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    /* STEP_MMIO_READ: vm-exit directly to Java (0 interpreter steps!) */
    ctx->jit_exit_code = RV_EXIT_MMIO_READ;
    ctx->jit_vm_exit_steps++;
    return (int64_t)retired_before;
}

int64_t rv64_jit_helper_st_slow(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->softmmu_fault_pending != 0U) {
        ctx->softmmu_fault_pending = 0U;
        return rv64_jit_helper_trap(ctx, ctx->softmmu_fault_cause, ctx->softmmu_fault_tval, retired_before);
    }

    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint32_t f3   = (insn >> 12) & 0x7U;
    uint32_t rs1  = (insn >> 15) & 0x1FU;
    uint32_t rs2  = (insn >> 20) & 0x1FU;
    uint64_t addr = RV_UNLIKELY((op & 3U) != 3U)
                        ? (((op & 3U) == 1U)
                            ? (ctx->regs[rs1] + (uint64_t)(int64_t)(int16_t)(uint16_t)(((((op >> 4) & 3U) << 12) | (((insn >> 25) & 0x7FU) << 5) | ((insn >> 7) & 0x1FU)) << 2))
                            : (ctx->regs[rs1] + ctx->regs[((uint32_t)imm_s(insn)) & 0x1FU]))
                        : (ctx->regs[rs1] + imm_s(insn));
    uint64_t next_pc = ctx->pc + insn_len;
    bool is_fp = ((op | 1U) == 0x27U);
    int width = is_fp ? ((f3 == 2U) ? 4 : 8) :
                ((f3 == 0U) ? 1 : (f3 == 1U) ? 2 : (f3 == 2U) ? 4 : 8);
    uint64_t val = is_fp ? ctx->fregs[rs2] : ctx->regs[rs2];

    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    int st = guest_store(ctx, addr, width, val, next_pc, &tc, &tv);
    if (st == STEP_OK) {
        ctx->pc = next_pc;
        return (int64_t)(retired_before + 1ULL);
    }
    if (st == STEP_TRAP) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    /* STEP_MMIO_WRITE: vm-exit directly to Java (0 interpreter steps!) */
    ctx->jit_exit_code = RV_EXIT_MMIO_WRITE;
    ctx->jit_vm_exit_steps++;
    return (int64_t)retired_before;
}

int64_t rv64_jit_helper_amo_slow(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->softmmu_fault_pending != 0U) {
        ctx->softmmu_fault_pending = 0U;
        return rv64_jit_helper_trap(ctx, ctx->softmmu_fault_cause, ctx->softmmu_fault_tval, retired_before);
    }

    uint32_t insn = (uint32_t)insn64;
    uint32_t rd   = (insn >> 7) & 0x1FU;
    uint32_t f3   = (insn >> 12) & 0x7U;
    uint32_t rs1  = (insn >> 15) & 0x1FU;
    uint32_t rs2  = (insn >> 20) & 0x1FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    if (!execute_atomic(ctx, insn, rd, f3, rs1, rs2, &tc, &tv)) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    ctx->pc = ctx->pc + insn_len;
    return (int64_t)(retired_before + 1ULL);
}

static uint64_t rv64_clint_live_refresh_time(aerovm_cpu_t *ctx, rv64_clint_live_t *clint);

#include "../sbi/sbi_fastpath.h"

int64_t rv64_jit_helper_ecall(aerovm_cpu_t *ctx, uint64_t insn_len, uint64_t retired_before,
                             uint64_t r12_tb_start) {
    if (ctx->privilege == RV_PRIV_U) {
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ECALL_U, 0ULL, retired_before);
    }
    if (ctx->privilege == RV_PRIV_S) {
        if (ctx->host_sbi_enabled != 0) {
            int64_t r12_after = (int64_t)r12_tb_start - (int64_t)(retired_before + 1ULL);
            if (rv64_sbi_try_fast_ecall(ctx, insn_len, ctx->jit_clint_live, r12_after, true)) {
                return (int64_t)(retired_before + 1ULL);
            }
            ctx->pending_ecall_len = (int32_t)insn_len;
            ctx->jit_exit_code = RV_EXIT_SBI_ECALL;
            ctx->jit_vm_exit_steps++;
            return (int64_t)retired_before;
        }
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ECALL_S, 0ULL, retired_before);
    }
    ctx->pending_ecall_len = (int32_t)insn_len;
    ctx->jit_exit_code = RV_EXIT_ECALL;
    ctx->jit_vm_exit_steps++;
    return (int64_t)retired_before;
}

int64_t rv64_jit_helper_wfi(aerovm_cpu_t *ctx, uint64_t insn_len, uint64_t retired_before, uint64_t r12_tb_start) {
    if (ctx->privilege == RV_PRIV_U ||
        (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TW) != 0ULL)) {
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ILLEGAL_INSN, 0x10500073ULL, retired_before);
    }
    ctx->pc = ctx->pc + insn_len;
    int64_t r12_after = (int64_t)r12_tb_start - (int64_t)(retired_before + 1ULL);
    rv64_clint_flush_steps(ctx, r12_after);
    if ((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL) {
        ctx->jit_check_irq = 1U;
    } else {
        ctx->jit_exit_code = RV_EXIT_WFI;
        ctx->jit_vm_exit_steps++;
    }
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_csr(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t packed_len_ret, uint64_t r12_tb_start) {
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        return aerovm_la64_jit_helper_sys(ctx, (uint32_t)insn64, packed_len_ret, r12_tb_start);
    }
    uint32_t insn = (uint32_t)insn64;
    uint32_t insn_len = (uint32_t)(packed_len_ret & 0xFFULL);
    uint64_t retired_before = packed_len_ret >> 8;
    int64_t r12_at_insn = (int64_t)r12_tb_start - (int64_t)retired_before;

    /* Sync live mcycle, minstret, clint_accum, mtime & mip BEFORE executing CSR op! */
    rv64_clint_flush_steps(ctx, r12_at_insn);

    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    if (!execute_csr(ctx, insn, rd, f3, rs1, &tc, &tv)) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }

    ctx->pc = ctx->pc + (uint64_t)insn_len;
    bool is_pure_read = (f3 == 2U || f3 == 3U || f3 == 6U || f3 == 7U) && (rs1 == 0U);
    if (!is_pure_read) {
        ctx->jit_flags_dirty = 1U;
        ctx->jit_check_irq = 2U;
    }
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_cbo_zero(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t packed_len_ret,
                                 uint64_t r12_tb_start) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t insn_len = (uint32_t)(packed_len_ret & 0xFFULL);
    uint64_t retired_before = packed_len_ret >> 8;
    int64_t r12_at_insn = (int64_t)r12_tb_start - (int64_t)retired_before;
    rv64_clint_flush_steps(ctx, r12_at_insn);
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    int st = execute_cbo_zero(ctx, rs1, ctx->pc + insn_len, &tc, &tv);
    if (st != STEP_OK) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    ctx->pc += (uint64_t)insn_len;
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_custom_insn(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t packed_len_ret,
                                    uint64_t r12_tb_start) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t insn_len = (uint32_t)(packed_len_ret & 0xFFULL);
    uint64_t retired_before = packed_len_ret >> 8;
    int64_t r12_at_insn = (int64_t)r12_tb_start - (int64_t)retired_before;
    rv64_clint_flush_steps(ctx, r12_at_insn);
    uint32_t op = insn & 0x7FU;
    uint32_t slot = (op == 0x0BU) ? 0U : (op == 0x2BU) ? 1U : (op == 0x5BU) ? 2U : 3U;
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t next_pc = ctx->pc + (uint64_t)insn_len;
    if (m == NULL || m->custom_insn[slot] == NULL ||
        !m->custom_insn[slot](m->public_handle, ctx->hart_id, insn, m->custom_insn_user[slot], &next_pc)) {
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ILLEGAL_INSN, (uint64_t)insn, retired_before);
    }
    ctx->regs[0] = 0ULL;
    ctx->pc = next_pc;
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_fp_mid(aerovm_cpu_t *ctx, uint64_t insn64) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        uint32_t f7  = (insn >> 25) & 0x7FU;
        uint32_t rd  = (insn >> 7) & 0x1FU;
        uint32_t rs1 = (insn >> 15) & 0x1FU;
        uint32_t rs2 = (insn >> 20) & 0x1FU;
        uint32_t rs3 = (insn >> 27) & 0x1FU;
        if (op == 0x53U && (f7 == 0x52U || f7 == 0x54U)) {
            return aerovm_la64_jit_helper_fcmp_d(ctx, insn64);
        }
        if (op == 0x53U && f7 == 0x56U) {
            return aerovm_la64_jit_helper_fp_conv(ctx, insn64);
        }
        bool in_s = (op != 0x53U) ? (((insn >> 25) & 3U) == 0U)
                                  : (f7 == 0x00U || f7 == 0x04U || f7 == 0x08U || f7 == 0x0CU ||
                                     f7 == 0x10U || f7 == 0x14U || f7 == 0x2CU || f7 == 0x21U);
        bool out_s = (op != 0x53U) ? (((insn >> 25) & 3U) == 0U)
                                   : (f7 == 0x00U || f7 == 0x04U || f7 == 0x08U || f7 == 0x0CU ||
                                      f7 == 0x10U || f7 == 0x14U || f7 == 0x2CU || f7 == 0x20U ||
                                      f7 == 0x68U || f7 == 0x78U);
        uint64_t sv1 = ctx->fregs[rs1], sv2 = ctx->fregs[rs2], sv3 = ctx->fregs[rs3];
        if (in_s) {
            ctx->fregs[rs1] = fp_box_f32_bits((uint32_t)sv1);
            ctx->fregs[rs2] = fp_box_f32_bits((uint32_t)sv2);
            if (op != 0x53U) ctx->fregs[rs3] = fp_box_f32_bits((uint32_t)sv3);
        }
        uint64_t tc = 0ULL, tv = 0ULL;
        if (op == 0x53U) (void)execute_op_fp(ctx, insn, &tc, &tv);
        else             (void)execute_fma(ctx, op, insn, &tc, &tv);
        if (in_s) {
            if (rs1 != rd) ctx->fregs[rs1] = sv1;
            if (rs2 != rd) ctx->fregs[rs2] = sv2;
            if (op != 0x53U && rs3 != rd) ctx->fregs[rs3] = sv3;
        }
        if (out_s) {
            ctx->fregs[rd] &= 0xFFFFFFFFULL;
        }
        return 0;
    }
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    if (op == 0x53U) {
        (void)execute_op_fp(ctx, insn, &tc, &tv);
    } else {
        (void)execute_fma(ctx, op, insn, &tc, &tv);
    }
    return 0;
}

int64_t rv64_jit_helper_vec(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t packed_len_ret, uint64_t r12_tb_start) {
    (void)r12_tb_start;
    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint32_t insn_len = (uint32_t)(packed_len_ret & 0xFFULL);
    uint64_t retired_before = packed_len_ret >> 8;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    bool ok;
    if (op == 0x07U) {
        ok = execute_vector_load(ctx, insn, &tc, &tv);
    } else if (op == 0x27U) {
        ok = execute_vector_store(ctx, insn, &tc, &tv);
    } else {
        ok = execute_op_v(ctx, insn, &tc, &tv);
    }
    if (!ok) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    ctx->pc = ctx->pc + (uint64_t)insn_len;
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_vec_slow(aerovm_cpu_t *ctx, uint64_t insn64, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->softmmu_fault_pending != 0U) {
        ctx->softmmu_fault_pending = 0U;
        return rv64_jit_helper_trap(ctx, ctx->softmmu_fault_cause, ctx->softmmu_fault_tval, retired_before);
    }
    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    bool ok;
    if (op == 0x07U) {
        ok = execute_vector_load(ctx, insn, &tc, &tv);
    } else if (op == 0x27U) {
        ok = execute_vector_store(ctx, insn, &tc, &tv);
    } else {
        ok = execute_op_v(ctx, insn, &tc, &tv);
    }
    if (!ok) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    ctx->pc = ctx->pc + insn_len;
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_vec_mid(aerovm_cpu_t *ctx, uint64_t insn64) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    bool ok;
    if (op == 0x07U) {
        ok = execute_vector_load(ctx, insn, &tc, &tv);
    } else if (op == 0x27U) {
        uint64_t smc_before = (ctx->jit != NULL) ? ctx->jit->smc_gen : 0ULL;
        ok = execute_vector_store(ctx, insn, &tc, &tv);
        if (ok && ctx->jit != NULL && ctx->jit->smc_gen != smc_before) {
            return 2;
        }
    } else {
        ok = execute_op_v(ctx, insn, &tc, &tv);
    }
    if (RV_UNLIKELY(!ok)) {
        ctx->softmmu_fault_pending = 1U;
        ctx->softmmu_fault_cause = tc;
        ctx->softmmu_fault_tval = tv;
        return 1;
    }
    return 0;
}

static uint64_t rv64_clint_live_refresh_time(aerovm_cpu_t *ctx, rv64_clint_live_t *clint) {
    uint64_t live = 0ULL;
    if (clint != NULL && clint->has_clint) {
        if (RV_LIKELY(rv_read_machine_live_mtime(ctx->machine, &live))) {
            if (live > clint->mtime) clint->mtime = live;
            return clint->mtime;
        }
        if (RV_LIKELY(ctx->mtime_live_wallclock != 0U)) {
            uint64_t now_ns = rv_host_monotonic_ns();
            uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
            live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
            if (live > clint->mtime) clint->mtime = live;
        }
        return clint->mtime;
    }
    if (ctx->mtime_live_wallclock != 0U) {
        uint64_t now_ns = rv_host_monotonic_ns();
        uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
        live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
        if (live > ctx->time_value) return live;
    }
    return ctx->time_value;
}

uint64_t rv64_jit_helper_rdtime(aerovm_cpu_t *ctx) {
    rv64_clint_live_t *clint = ctx->jit_clint_live;
    if (RV_LIKELY(clint != NULL && clint->has_clint)) {
        uint64_t t = rv64_clint_live_refresh_time(ctx, clint);
        if (ctx->time_value != t) {
            clint_sync_to_cpu(ctx, t, clint->mtimecmp,
                              clint->stimecmp, clint->sbi_timer_armed, clint->msip);
        }
        return t;
    }
    return rv64_clint_live_refresh_time(ctx, clint);
}

uint64_t rv64_jit_helper_rdtime_at(aerovm_cpu_t *ctx, uint64_t r12_at_insn) {
    rv64_clint_flush_steps(ctx, (int64_t)r12_at_insn);
    return rv64_jit_helper_rdtime(ctx);
}

static void destroy_machine(aerovm_vm_core_t *m) {
    if (m == NULL) {
        return;
    }
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        aerovm_cpu_t *hart = m->harts[h];
        if (hart != NULL) {
            rv64_jit_destroy(hart);
            softmmu_destroy(hart);
            free(hart);
            m->harts[h] = NULL;
        }
    }
    rv64_jit_destroy_shared(m);
    vram_destroy_m(m);
    pflash_destroy_all_m(m);
    aux_mem_destroy_all_m(m);
    ram_clear_m(m);
    free(m->pages);
    m->pages = NULL;
    free(m->smc_code_page_4k);
    m->smc_code_page_4k = NULL;
    free(m->smp_res_page_4k);
    m->smp_res_page_4k = NULL;
    free(m->smp_w_slot_4k);
    m->smp_w_slot_4k = NULL;
    free(m->fast_uart_tx_ring);
    m->fast_uart_tx_ring = NULL;
    free(m);
}

static aerovm_vm_core_t *create_machine(uint64_t ramBase, uint64_t ramSize, uint32_t numHarts) {
    if (ramSize > RV_MAX_NATIVE_RAM_BYTES) {
        return NULL;
    }
    if (numHarts < 1U) {
        numHarts = 1U;
    }
    if (numHarts > RV_MAX_HARTS) {
        numHarts = RV_MAX_HARTS;
    }
    aerovm_vm_core_t *m = (aerovm_vm_core_t *)calloc(1U, sizeof(aerovm_vm_core_t));
    if (m == NULL) {
        return NULL;
    }
    m->num_harts = numHarts;
    m->ram_base = ramBase;
    m->ram_size = ramSize;
    m->extioi_ipmap[0] = 0x01010101U;
    m->extioi_ipmap[1] = 0x01010101U;
    for (uint32_t i = 0U; i < 8U; ++i) m->extioi_sw_ipmap[i] = 0U;
    m->extioi_virt_features = 0x0BU; /* HAS_VIRT_EXTENSION | HAS_ENABLE_OPTION | HAS_CPU_ENCODE */
    m->extioi_virt_config = 0U;
    m->page_count = ram_page_count_for_size(ramSize);
    if (m->page_count > 0U) {
        m->pages = (uint8_t **)calloc(m->page_count, sizeof(uint8_t *));
        if (m->pages == NULL) {
            destroy_machine(m);
            return NULL;
        }
    }
    m->smc_code_page_4k_len = smc_page_count_for_size(ramSize);
    m->smc_code_page_4k = (uint64_t *)calloc(m->smc_code_page_4k_len, sizeof(uint64_t));
    m->smp_res_page_4k  = (uint64_t *)calloc(m->smc_code_page_4k_len, sizeof(uint64_t));
    m->smp_w_slot_4k    = (uint64_t *)malloc((size_t)m->smc_code_page_4k_len * sizeof(uint64_t));
    if (m->smc_code_page_4k == NULL || m->smp_res_page_4k == NULL || m->smp_w_slot_4k == NULL) {
        destroy_machine(m);
        return NULL;
    }
    memset(m->smp_w_slot_4k, 0xFF, (size_t)m->smc_code_page_4k_len * sizeof(uint64_t));
    for (uint32_t h = 0U; h < numHarts; h++) {
        m->clint_mtimecmp[h] = UINT64_MAX;
        m->clint_stimecmp[h] = UINT64_MAX;
        aerovm_cpu_t *hart = (aerovm_cpu_t *)calloc(1U, sizeof(aerovm_cpu_t));
        if (hart == NULL) {
            destroy_machine(m);
            return NULL;
        }
        hart->hart_id = h;
        hart->num_harts = numHarts;
        hart->hart_state = (h == 0U) ? RV_HART_STATE_STARTED : RV_HART_STATE_STOPPED;
        hart->machine = m;
        if (!softmmu_init(hart)) {
            softmmu_destroy(hart);
            free(hart);
            destroy_machine(m);
            return NULL;
        }
        hart->isa = k_aerovm_cpu_profiles[0].isa;
        hart->isa_customized = 0U;
        hart->tlb_epoch = 1U;
        hart->time_value = 0ULL;
        hart->jit_enabled = 1;
        m->harts[h] = hart;
        cpu_reset(hart, ramBase);
    }
    return m;
}

static inline int64_t slice_state_dirty_out(const aerovm_cpu_t *ctx) {
#if RV_JIT_A64
    return (int64_t)(ctx->state_dirty | RV_STATE_DIRTY_VALID);
#else
    (void)ctx;
    return 0;
#endif
}

static int32_t run_hart_slice_core_raw(
    aerovm_cpu_t *ctx, int32_t maxSteps, const int64_t *cparams, int64_t out[14]) {
    if (out == NULL) {
        return RV_EXIT_BUDGET;
    }
    for (int i = 0; i < 14; ++i) {
        out[i] = 0;
    }

    if (ctx == NULL) {
        return RV_EXIT_BUDGET;
    }
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        return aerovm_la64_run_slice(ctx, maxSteps, cparams, out);
    }

    aerovm_vm_core_t *m = ctx->machine;
    bool has_clint = (cparams != NULL);
    bool live_wallclock = false;
    uint64_t mtime = ctx->time_value;
    uint64_t mtimecmp = UINT64_MAX;
    uint64_t stimecmp = UINT64_MAX;
    bool sbi_timer_armed = false;
    int msip = 0;
    uint64_t ticks_per_256 = 0ULL;

    if (has_clint) {
        mtime           = (uint64_t)cparams[0];
        mtimecmp        = (uint64_t)cparams[1];
        stimecmp        = (uint64_t)cparams[2];
        sbi_timer_armed = (cparams[3] != 0);
        msip            = (int)(cparams[4] & 1LL);
        if (cparams[5] == -1LL) {
            live_wallclock = true;
            ticks_per_256 = 0ULL;
            uint64_t live = 0ULL;
            if (rv_read_machine_live_mtime(m, &live)) {
                if (live > mtime) {
                    mtime = live;
                }
                /* Keep ctx->mtime_live_wallclock = 1U so JIT CSR_TIME calls rv64_jit_helper_rdtime! */
                ctx->mtime_anchor_ns = rv_host_monotonic_ns();
                ctx->mtime_anchor_val = mtime;
                ctx->mtime_live_wallclock = 1U;
            } else {
                ctx->mtime_anchor_ns = rv_host_monotonic_ns();
                ctx->mtime_anchor_val = mtime;
                ctx->mtime_live_wallclock = 1U;
            }
        } else {
            ticks_per_256 = (cparams[5] > 0) ? (uint64_t)cparams[5] : 0ULL;
            ctx->mtime_live_wallclock = 0U;
        }
        if (ticks_per_256 != 0ULL && m != NULL &&
            __atomic_load_n(&m->io_time_hold, __ATOMIC_ACQUIRE) != 0U) {
            ticks_per_256 = 0ULL;
        }
        while (RV_UNLIKELY(ctx->clint_insn_accum >= 256U)) {
            ctx->clint_insn_accum -= 256U;
            mtime += ticks_per_256;
        }
        if (m != NULL) {
            m->clint_stimecmp[ctx->hart_id] = stimecmp;
            m->clint_sbi_timer_armed[ctx->hart_id] = sbi_timer_armed ? 1U : 0U;
        }
        clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
    } else {
        ctx->mtime_live_wallclock = 0U;
    }

    if (RV_UNLIKELY(ctx->unhandled_trap_pending != 0)) {
        ctx->unhandled_trap_pending = 0;
        ctx->mtime_live_wallclock = 0U;
        out[0] = RV_EXIT_UNHANDLED_TRAP;
        out[1] = 0;
        out[2] = (int64_t)ctx->last_trap_cause;
        out[3] = (int64_t)ctx->last_trap_tval;
        out[7] = (int64_t)mtime;
        out[8] = (int64_t)rv64_mip_load_atomic(ctx);
        out[12] = (m != NULL && __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
        out[13] = slice_state_dirty_out(ctx);
        return RV_EXIT_UNHANDLED_TRAP;
    }

    if (ctx->machine != NULL && ctx->machine->num_harts > 1U) {
        uint32_t qspins = 0U;
        while (__atomic_load_n(&ctx->machine->jit_qsbr_active, __ATOMIC_ACQUIRE) != 0U) {
            uint64_t ep = __atomic_load_n(&ctx->machine->jit_qsbr_epoch, __ATOMIC_ACQUIRE);
            __atomic_store_n(&ctx->machine->hart_sync[ctx->hart_id].jit_qs_epoch, ep, __ATOMIC_RELEASE);
            if (++qspins >= 64U) {
                rv_thread_yield();
                qspins = 0U;
            }
        }
    }
    __atomic_store_n(&ctx->in_slice, 1U, __ATOMIC_SEQ_CST);

    if (RV_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
        if (rv64_process_async_flags(ctx)) {
            __atomic_store_n(&ctx->in_slice, 0U, __ATOMIC_SEQ_CST);
            ctx->mtime_live_wallclock = 0U;
            out[0] = RV_EXIT_BUDGET;
            out[1] = 0;
            out[7] = (int64_t)(has_clint ? mtime : ctx->time_value);
            out[8] = (int64_t)rv64_mip_load_atomic(ctx);
            out[12] = (m != NULL && __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
            out[13] = slice_state_dirty_out(ctx);
            return RV_EXIT_BUDGET;
        }
    }

    int32_t steps = 0;
    uint32_t clint_accum = ctx->clint_insn_accum;
    int32_t exit_code = RV_EXIT_BUDGET;
    bool sbi_timer_dirty = false;
    ctx->jit_clint_ticking = (has_clint && ticks_per_256 > 0ULL) ? 1U : 0U;

    while (steps < maxSteps) {
        if (RV_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
            if (rv64_process_async_flags(ctx)) {
                break;
            }
        }
        if (live_wallclock) {
            uint64_t live = 0ULL;
            if (!rv_read_machine_live_mtime(m, &live)) {
                uint64_t now_ns = rv_host_monotonic_ns();
                uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
                live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
            }
            if (live > mtime) {
                mtime = live;
                clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
            }
        }
        /* 1. Pending interrupt check */
        if (RV_UNLIKELY((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL)) {
            int irq_res = check_pending_interrupt(ctx);
            if (irq_res != 0) {
                if (irq_res == 2) {
                    exit_code = RV_EXIT_UNHANDLED_TRAP;
                    out[2] = (int64_t)ctx->last_trap_cause;
                    out[3] = (int64_t)ctx->last_trap_tval;
                    break;
                }
                steps++;
                clint_accum++;
                if (RV_UNLIKELY(clint_accum >= 256U)) {
                    clint_accum -= 256U;
                    if (has_clint) {
                        mtime += ticks_per_256;
                        clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                    }
                }
                continue;
            }
        }

        /* 1.5 QEMU TCG-style x86_64 JIT fast path */
        if (RV_LIKELY(ctx->jit_enabled != 0 && ctx->jit_failed == 0)) {
            int64_t jit_budget = (int64_t)(maxSteps - steps);
            if (has_clint && ticks_per_256 > 0ULL) {
                uint64_t min_insns = (uint64_t)jit_budget;
                if ((ctx->mie & RV_MIP_MTIP) != 0ULL && mtime < mtimecmp) {
                    uint64_t delta = mtimecmp - mtime;
                    uint64_t batches = (delta - 1ULL) / ticks_per_256 + 1ULL;
                    if (batches < (UINT64_MAX >> 8)) {
                        uint64_t insns = (batches << 8) - (uint64_t)clint_accum;
                        if (insns < min_insns) {
                            min_insns = insns;
                        }
                    }
                }
                if (sbi_timer_armed && (ctx->mie & RV_MIP_STIP) != 0ULL && mtime < stimecmp) {
                    uint64_t delta = stimecmp - mtime;
                    uint64_t batches = (delta - 1ULL) / ticks_per_256 + 1ULL;
                    if (batches < (UINT64_MAX >> 8)) {
                        uint64_t insns = (batches << 8) - (uint64_t)clint_accum;
                        if (insns < min_insns) {
                            min_insns = insns;
                        }
                    }
                }
                jit_budget = (int64_t)min_insns;
            }

            if (jit_budget > 1) {
                rv64_clint_live_t clint_live;
                clint_live.has_clint = has_clint;
                clint_live.sbi_timer_armed = sbi_timer_armed;
                clint_live.msip = msip;
                clint_live.clint_accum = clint_accum;
                clint_live.mtime = mtime;
                clint_live.mtimecmp = mtimecmp;
                clint_live.stimecmp = stimecmp;
                clint_live.ticks_per_256 = ticks_per_256;
                clint_live.jit_budget_base = jit_budget;

                ctx->jit_exit_code = 0U;
                int64_t rem = rv64_jit_run(ctx, jit_budget, &clint_live);
                int64_t executed = jit_budget - rem;
                if (executed > 0) {
                    steps += (int32_t)executed;
                    clint_accum = clint_live.clint_accum;
                }
                if (clint_live.mtime > mtime) {
                    mtime = clint_live.mtime;
                }
                if (clint_live.stimecmp != stimecmp || clint_live.sbi_timer_armed != sbi_timer_armed) {
                    stimecmp = clint_live.stimecmp;
                    sbi_timer_armed = clint_live.sbi_timer_armed;
                    sbi_timer_dirty = true;
                    if (m != NULL) {
                        __atomic_store_n(&m->clint_stimecmp[ctx->hart_id], stimecmp, __ATOMIC_RELEASE);
                        __atomic_store_n(&m->clint_sbi_timer_armed[ctx->hart_id],
                                         sbi_timer_armed ? 1U : 0U, __ATOMIC_RELEASE);
                    }
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
                if (RV_UNLIKELY(ctx->jit_exit_code != 0U)) {
                    uint8_t je = ctx->jit_exit_code;
                    ctx->jit_exit_code = 0U;
                    exit_code = (int32_t)je;
                    if (je == RV_EXIT_UNHANDLED_TRAP) {
                        out[2] = (int64_t)ctx->last_trap_cause;
                        out[3] = (int64_t)ctx->last_trap_tval;
                    } else if (je == RV_EXIT_MMIO_READ) {
                        out[4] = (int64_t)ctx->mmio_phys_addr;
                        out[5] = (int64_t)ctx->mmio_width;
                        out[6] = 0;
                    } else if (je == RV_EXIT_MMIO_WRITE) {
                        out[4] = (int64_t)ctx->mmio_phys_addr;
                        out[5] = (int64_t)ctx->mmio_width;
                        out[6] = (int64_t)ctx->mmio_write_val;
                    }
                    break;
                }
                if (RV_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
                    if (rv64_process_async_flags(ctx)) {
                        break;
                    }
                }
                if (executed > 0) {
                    if (steps >= maxSteps) {
                        break;
                    }
                    if (ctx->jit_need_interp == 0U) {
                        continue;
                    }
                    ctx->jit_need_interp = 0U;
                    /* Re-check pending interrupts in case CLINT timer fired right before slow/complex insn */
                    if (RV_UNLIKELY((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL)) {
                        int irq_res = check_pending_interrupt(ctx);
                        if (irq_res != 0) {
                            if (irq_res == 2) {
                                exit_code = RV_EXIT_UNHANDLED_TRAP;
                                out[2] = (int64_t)ctx->last_trap_cause;
                                out[3] = (int64_t)ctx->last_trap_tval;
                                break;
                            }
                            steps++;
                            clint_accum++;
                            if (RV_UNLIKELY(clint_accum >= 256U)) {
                                clint_accum -= 256U;
                                if (has_clint) {
                                    mtime += ticks_per_256;
                                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                                }
                            }
                            continue;
                        }
                    }
                } else if (ctx->jit_need_interp == 0U) {
                    /* Clean pre-retire JIT exit (e.g. async IRQ/RFENCE/SMC check): re-enter loop for IRQ check. */
                    continue;
                } else {
                    ctx->jit_need_interp = 0U;
                }
            }
        }

        /* 2. Fetch instruction (C interpreter / TCG-JIT fallback path) */
        if (ctx->jit_enabled != 0) {
            ctx->jit_fallback_steps++;
        }
        uint32_t insn = 0U;
        int insn_len = 4;
        uint64_t trap_cause = 0ULL;
        uint64_t trap_tval = 0ULL;

        if (RV_UNLIKELY(!fetch_insn(ctx, &insn, &insn_len, &trap_cause, &trap_tval))) {
            int tres = handle_trap(ctx, trap_cause, trap_tval);
            if (tres == RV_EXIT_UNHANDLED_TRAP) {
                exit_code = RV_EXIT_UNHANDLED_TRAP;
                out[2] = (int64_t)ctx->last_trap_cause;
                out[3] = (int64_t)ctx->last_trap_tval;
                break;
            }
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) {
                clint_accum -= 256U;
                if (has_clint) {
                    mtime += ticks_per_256;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            continue;
        }

        /* 3. Execute instruction */
        uint64_t next_pc = ctx->pc + (uint64_t)(uint32_t)insn_len;
        int st = execute_insn32(ctx, insn, insn_len, &next_pc, &trap_cause, &trap_tval);

        if (RV_LIKELY(st == STEP_OK)) {
            if (RV_UNLIKELY((insn & 0x7FU) == 0x73U) && has_clint && m != NULL) {
                uint64_t m_st = __atomic_load_n(&m->clint_stimecmp[ctx->hart_id], __ATOMIC_ACQUIRE);
                bool m_arm = (__atomic_load_n(&m->clint_sbi_timer_armed[ctx->hart_id], __ATOMIC_ACQUIRE) != 0U);
                if (m_st != stimecmp || m_arm != sbi_timer_armed) {
                    stimecmp = m_st;
                    sbi_timer_armed = m_arm;
                    sbi_timer_dirty = true;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            ctx->pc = next_pc;
            ctx->mcycle++;
            ctx->minstret++;
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) {
                clint_accum -= 256U;
                if (has_clint) {
                    mtime += ticks_per_256;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            continue;
        }

        if (st == STEP_TRAP) {
            if (RV_UNLIKELY(trap_cause == RV_CAUSE_BREAKPOINT && ctx->machine != NULL)) {
                aerovm_ebreak_hook_fn fn = __atomic_load_n(&ctx->machine->ebreak_hook, __ATOMIC_ACQUIRE);
                if (fn != NULL) {
                    int hr = fn(ctx->machine->public_handle, ctx->hart_id, ctx->pc, ctx->machine->ebreak_hook_user);
                    if (hr != AEROVM_EBREAK_PASSTHROUGH) {
                        ctx->regs[0] = 0ULL;
                        ctx->mcycle++;
                        ctx->minstret++;
                        steps++;
                        clint_accum++;
                        if (RV_UNLIKELY(clint_accum >= 256U)) {
                            clint_accum -= 256U;
                            if (has_clint) {
                                mtime += ticks_per_256;
                                clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                            }
                        }
                        if (hr == AEROVM_EBREAK_HALT) {
                            break;
                        }
                        continue;
                    }
                }
            }
            int tres = handle_trap(ctx, trap_cause, trap_tval);
            if (tres == RV_EXIT_UNHANDLED_TRAP) {
                exit_code = RV_EXIT_UNHANDLED_TRAP;
                out[2] = (int64_t)ctx->last_trap_cause;
                out[3] = (int64_t)ctx->last_trap_tval;
                break;
            }
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) {
                clint_accum -= 256U;
                if (has_clint) {
                    mtime += ticks_per_256;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            continue;
        }

        if (st == STEP_WFI) {
            ctx->pc = next_pc;
            ctx->mcycle++;
            ctx->minstret++;
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) {
                clint_accum -= 256U;
                if (has_clint) {
                    mtime += ticks_per_256;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            if (live_wallclock && has_clint) {
                uint64_t live = 0ULL;
                if (!rv_read_machine_live_mtime(m, &live)) {
                    uint64_t now_ns = rv_host_monotonic_ns();
                    uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
                    live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
                }
                if (live > mtime) mtime = live;
                clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
            }
            if ((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL) {
                continue;
            }
            exit_code = RV_EXIT_WFI;
            break;
        }

        if (st == STEP_ECALL) {
            exit_code = RV_EXIT_ECALL;
            break;
        }
        if (st == STEP_SBI_ECALL) {
            rv64_clint_live_t icl;
            icl.has_clint = has_clint;
            icl.sbi_timer_armed = sbi_timer_armed;
            icl.msip = msip;
            icl.clint_accum = clint_accum;
            icl.mtime = mtime;
            icl.mtimecmp = mtimecmp;
            icl.stimecmp = stimecmp;
            icl.ticks_per_256 = ticks_per_256;
            icl.jit_budget_base = 0;
            ctx->jit_clint_live = &icl;
            ctx->time_value = mtime;
            bool fast_ok = rv64_sbi_try_fast_ecall(
                ctx, (uint64_t)(uint32_t)ctx->pending_ecall_len, &icl, 0, false);
            ctx->jit_clint_live = NULL;
            if (fast_ok) {
                steps++;
                ctx->mcycle++;
                ctx->minstret++;
                clint_accum++;
                mtime = icl.mtime;
                if (icl.stimecmp != stimecmp || icl.sbi_timer_armed != sbi_timer_armed) {
                    stimecmp = icl.stimecmp;
                    sbi_timer_armed = icl.sbi_timer_armed;
                    sbi_timer_dirty = true;
                }
                if (RV_UNLIKELY(clint_accum >= 256U)) {
                    clint_accum -= 256U;
                    if (has_clint) mtime += ticks_per_256;
                }
                if (has_clint) clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                continue;
            }
            exit_code = RV_EXIT_SBI_ECALL;
            break;
        }
        if (st == STEP_MMIO_READ) {
            exit_code = RV_EXIT_MMIO_READ;
            out[4] = (int64_t)ctx->mmio_phys_addr;
            out[5] = (int64_t)ctx->mmio_width;
            out[6] = 0;
            break;
        }
        if (st == STEP_MMIO_WRITE) {
            exit_code = RV_EXIT_MMIO_WRITE;
            out[4] = (int64_t)ctx->mmio_phys_addr;
            out[5] = (int64_t)ctx->mmio_width;
            out[6] = (int64_t)ctx->mmio_write_val;
            break;
        }
    }

    __atomic_store_n(&ctx->in_slice, 0U, __ATOMIC_SEQ_CST);

    if (live_wallclock && has_clint) {
        uint64_t live = 0ULL;
        if (!rv_read_machine_live_mtime(m, &live)) {
            uint64_t now_ns = rv_host_monotonic_ns();
            uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
            live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
        }
        if (live > mtime) {
            mtime = live;
            clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
        }
    }
    ctx->mtime_live_wallclock = 0U;
    ctx->clint_insn_accum = clint_accum;

    out[0] = (int64_t)exit_code;
    out[1] = (int64_t)steps;
    out[7] = (int64_t)(has_clint ? mtime : ctx->time_value);
    out[8] = (int64_t)rv64_mip_load_atomic(ctx);
    out[9] = (has_clint && sbi_timer_dirty) ? 1 : 0;
    out[10] = (int64_t)stimecmp;
    out[11] = (int64_t)(sbi_timer_armed ? 1 : 0);
    out[12] = (m != NULL && __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
    out[13] = slice_state_dirty_out(ctx);
    return (int32_t)exit_code;
}

static bool complete_mmio_core(aerovm_cpu_t *ctx, uint64_t readValue, bool fault,
                               uint64_t faultCause, uint64_t faultTval, bool clearUnhandledFlag) {
    if (ctx == NULL || ctx->mmio_pending == 0) {
        return false;
    }
    ctx->mmio_pending = 0;

    if (fault) {
        int tres = handle_trap(ctx, faultCause, faultTval);
        if (tres == RV_EXIT_UNHANDLED_TRAP) {
            ctx->unhandled_trap_pending = clearUnhandledFlag ? 0 : 1;
            return true;
        }
        ctx->clint_insn_accum++;
        return false;
    }

    if (ctx->mmio_is_write == 0) {
        uint64_t raw = readValue;
        if (ctx->mmio_is_fp != 0) {
            if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
                ctx->fregs[ctx->mmio_rd] = (ctx->mmio_width == 4) ? (raw & 0xFFFFFFFFULL) : raw;
            } else {
                ctx->fregs[ctx->mmio_rd] = (ctx->mmio_width == 4) ? fp_box_f32_bits((uint32_t)raw) : raw;
                csr_mark_fp_dirty(ctx);
            }
            aerovm_note_state_dirty(ctx, RV_STATE_DIRTY_FP);
        } else if (ctx->mmio_rd != 0) {
            uint64_t val;
            switch (ctx->mmio_width) {
                case 1:
                    val = ctx->mmio_is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                    break;
                case 2:
                    val = ctx->mmio_is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                    break;
                case 4:
                    val = ctx->mmio_is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                    break;
                default:
                    val = raw;
                    break;
            }
            ctx->regs[ctx->mmio_rd] = val;
        }
    }

    ctx->pc = ctx->mmio_next_pc;
    ctx->mcycle++;
    ctx->minstret++;
    ctx->clint_insn_accum++;
    return false;
}

#endif /* AEROVM_CORE_JIT_HELPERS_H */

#ifndef AEROVM_LA64_CPU_H
#define AEROVM_LA64_CPU_H

#include "guest/loongarch64/la64_priv.h"
#include "guest/loongarch64/la64_exec.h"

static bool la64_fetch_insn32(aerovm_cpu_t *ctx, uint32_t *out_insn,
                              uint64_t *trap_cause, uint64_t *trap_tval) {
    uint64_t pc = ctx->pc;
    if (RV_UNLIKELY((pc & 3ULL) != 0ULL)) {
        *trap_cause = LA64_CAUSE_ADEF;
        *trap_tval = pc;
        return false;
    }
    uint64_t pa = 0ULL;
    uint8_t *hp = NULL;
    if (RV_UNLIKELY(!aerovm_la64_mmu_translate(ctx, pc, RV_ACC_FETCH, &pa, &hp, trap_cause, trap_tval))) {
        return false;
    }
    if (RV_LIKELY(hp != NULL)) {
        *out_insn = read_le32(hp + (pc & 0xFFFULL));
        return true;
    }
    uint64_t f_off = 0ULL;
    if (ram_gpa_to_offset_m(ctx->machine, pa, 4ULL, &f_off)) {
        *out_insn = ram_read_u32_off(ctx, f_off);
        return true;
    }
    const uint8_t *pf_page = pflash_resolve_read_page(ctx, pa & ~0xFFFULL);
    if (pf_page == NULL) pf_page = aux_mem_resolve_page_m(ctx->machine, pa & ~0xFFFULL, false);
    if (pf_page != NULL) {
        *out_insn = read_le32(pf_page + (pa & 0xFFFULL));
        return true;
    }
    *trap_cause = LA64_CAUSE_ADEF;
    *trap_tval = pc;
    return false;
}

int64_t aerovm_la64_jit_helper_fp_conv(aerovm_cpu_t *ctx, uint64_t insn64) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t rd   = (insn >> 7) & 0x1FU;
    uint32_t rj   = (insn >> 15) & 0x1FU;
    uint32_t sub  = (insn >> 27) & 0x1FU;
    uint64_t out_b = 0ULL;
    switch (sub) {
        case 0U: ctx->fregs[rd] = f64_to_bits((double)(int32_t)ctx->fregs[rj]); break; /* FFINT.D.W */
        case 1U: ctx->fregs[rd] = f64_to_bits((double)(int64_t)ctx->fregs[rj]); break; /* FFINT.D.L */
        case 2U: (void)la64_ftint_exec(ctx, bits_to_f64(ctx->fregs[rj]), 1U, false, &out_b); ctx->fregs[rd] = out_b; break; /* FTINTRZ.W.D */
        case 3U: (void)la64_ftint_exec(ctx, bits_to_f64(ctx->fregs[rj]), 1U, true,  &out_b); ctx->fregs[rd] = out_b; break; /* FTINTRZ.L.D */
        case 4U: ctx->fregs[rd] = (uint64_t)f32_to_bits((float)(int32_t)ctx->fregs[rj]); break; /* FFINT.S.W */
        case 5U: ctx->fregs[rd] = (uint64_t)f32_to_bits((float)(int64_t)ctx->fregs[rj]); break; /* FFINT.S.L */
        case 6U: (void)la64_ftint_exec(ctx, (double)bits_to_f32((uint32_t)ctx->fregs[rj]), 1U, false, &out_b); ctx->fregs[rd] = out_b; break; /* FTINTRZ.W.S */
        case 7U: (void)la64_ftint_exec(ctx, (double)bits_to_f32((uint32_t)ctx->fregs[rj]), 1U, true,  &out_b); ctx->fregs[rd] = out_b; break; /* FTINTRZ.L.S */
        case 8U: /* FRECIP.S / FRECIPE.S */
            ctx->fregs[rd] = (uint64_t)f32_to_bits(1.0f / bits_to_f32((uint32_t)ctx->fregs[rj]));
            break;
        case 9U: /* FRECIP.D / FRECIPE.D */
            ctx->fregs[rd] = f64_to_bits(1.0 / bits_to_f64(ctx->fregs[rj]));
            break;
        case 10U: { /* FRSQRT.S / FRSQRTE.S */
            float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
            ctx->fregs[rd] = (a < 0.0f) ? RV_CANONICAL_NAN_F : (uint64_t)f32_to_bits(1.0f / (float)__builtin_sqrt((double)a));
            break;
        }
        case 11U: { /* FRSQRT.D / FRSQRTE.D */
            double a = bits_to_f64(ctx->fregs[rj]);
            ctx->fregs[rd] = (a < 0.0) ? RV_CANONICAL_NAN_D : f64_to_bits(1.0 / __builtin_sqrt(a));
            break;
        }
        case 12U: case 13U: case 14U: case 15U: /* FTINTRM.{W.S, W.D, L.S, L.D} */
        case 16U: case 17U: case 18U: case 19U: /* FTINTRP.{W.S, W.D, L.S, L.D} */
        case 20U: case 21U: case 22U: case 23U: /* FTINTRNE.{W.S, W.D, L.S, L.D} */
        case 24U: case 25U: case 26U: case 27U: { /* FTINT.{W.S, W.D, L.S, L.D} */
            uint32_t k = sub - 12U;
            uint32_t grp = k >> 2; /* 0=RM, 1=RP, 2=RNE, 3=FCSR0.RM */
            uint32_t rm = (grp == 0U) ? 3U : (grp == 1U) ? 2U : (grp == 2U) ? 0U : ((ctx->la64.fcsr0 >> 8) & 3U);
            bool is_d_in  = ((k & 1U) != 0U);
            bool is_l_out = ((k & 2U) != 0U);
            double dv = is_d_in ? bits_to_f64(ctx->fregs[rj]) : (double)bits_to_f32((uint32_t)ctx->fregs[rj]);
            (void)la64_ftint_exec(ctx, dv, rm, is_l_out, &out_b);
            ctx->fregs[rd] = out_b;
            break;
        }
        case 28U: case 29U: /* FRINT.S / FRINT.D */
            (void)la64_frint_exec(ctx, sub == 28U, ctx->fregs[rj], &out_b);
            ctx->fregs[rd] = out_b;
            break;
        case 30U: case 31U: /* FLOGB.S / FLOGB.D */
            (void)la64_flogb_exec(ctx, sub == 30U, ctx->fregs[rj], &out_b);
            ctx->fregs[rd] = out_b;
            break;
        default: break;
    }
    return 0;
}

int64_t aerovm_la64_jit_helper_fcmp_d(aerovm_cpu_t *ctx, uint64_t insn64) {
    uint32_t insn  = (uint32_t)insn64;
    uint32_t cd    = (insn >> 7) & 7U;
    uint32_t f3    = (insn >> 12) & 7U;
    uint32_t rj    = (insn >> 15) & 0x1FU;
    uint32_t rk    = (insn >> 20) & 0x1FU;
    uint32_t ccode = (insn >> 27) & 0x1FU;
    bool un, eq, lt;
    if (f3 == 1U) { /* Single-precision FCMP.cond.S */
        float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
        float b = bits_to_f32((uint32_t)ctx->fregs[rk]);
        un = __builtin_isnan(a) || __builtin_isnan(b);
        eq = !un && (a == b);
        lt = !un && (a < b);
    } else {
        double a = bits_to_f64(ctx->fregs[rj]);
        double b = bits_to_f64(ctx->fregs[rk]);
        un = __builtin_isnan(a) || __builtin_isnan(b);
        eq = !un && (a == b);
        lt = !un && (a < b);
    }
    bool res = false;
    switch (ccode) {
        case 0x0U: res = false; break;
        case 0x1U: res = lt; break;
        case 0x2U: res = eq; break;
        case 0x3U: res = lt || eq; break;
        case 0x4U: res = un; break;
        case 0x5U: res = un || lt; break;
        case 0x6U: res = un || eq; break;
        case 0x7U: res = un || lt || eq; break;
        case 0x8U: res = !un && !eq; break;
        case 0xAU: res = !un; break;
        case 0xCU: res = un || !eq; break;
        default: break;
    }
    if (res) ctx->la64.fcc |= (uint8_t)(1U << cd);
    else     ctx->la64.fcc &= (uint8_t)~(1U << cd);
    return 0;
}

/* C Helper invoked from Native Host JIT (`IKIND_SYS_HELPER`) for non-lowered LA64 ops */
static int64_t aerovm_la64_jit_helper_sys(aerovm_cpu_t *ctx, uint32_t insn,
                                          uint64_t packed_len_ret, uint64_t r12_tb_start) {
    uint64_t retired_before = packed_len_ret >> 8;
    int64_t r12_at_insn = (int64_t)r12_tb_start - (int64_t)retired_before;
    rv64_clint_flush_steps(ctx, r12_at_insn);
    la64_timer_tick(ctx, rv64_jit_helper_rdtime(ctx));

    uint64_t prev_crmd_mode = ctx->la64.crmd & (LA64_CRMD_PLV_MASK | LA64_CRMD_DA | LA64_CRMD_PG);
    uint64_t next_pc = ctx->pc + 4ULL;
    uint64_t tc = 0ULL, tv = 0ULL;
    int st = aerovm_la64_exec_insn(ctx, insn, &next_pc, &tc, &tv);
    ctx->regs[0] = 0ULL;

    if (RV_LIKELY(st == STEP_OK)) {
        ctx->pc = next_pc;
        la64_sync_ext_irq_from_mip(ctx);
        bool irq_ready = ((ctx->la64.crmd & LA64_CRMD_IE) != 0ULL) && (la64_pending_irqs(ctx) != 0ULL);
        if ((insn >> 26) == 0x01U) {
            bool is_csr_op = ((insn >> 24) == 0x04U);
            bool is_pure_read = (is_csr_op && (((insn >> 5) & 0x1FU) == 0U)) ||
                                ((insn >> 22) == 0x018U) ||
                                ((insn >> 18) == 0x0190U) ||
                                ((insn >> 18) == 0x0191U) ||
                                (((insn >> 10) >= 0x19200U) && ((insn >> 10) <= 0x19203U));
            if (!is_pure_read) {
                if (is_csr_op) {
                    uint32_t csr_id = (insn >> 10) & 0x3FFFU;
                    bool dirty_csr =
                        (csr_id == LA64_CSR_CRMD &&
                         (ctx->la64.crmd & (LA64_CRMD_PLV_MASK | LA64_CRMD_DA | LA64_CRMD_PG)) != prev_crmd_mode) ||
                        csr_id == LA64_CSR_EUEN || csr_id == LA64_CSR_ASID ||
                        csr_id == LA64_CSR_PGDL || csr_id == LA64_CSR_PGDH ||
                        csr_id == LA64_CSR_PWCL || csr_id == LA64_CSR_PWCH ||
                        csr_id == LA64_CSR_STLBPS || csr_id == LA64_CSR_TLBRENTRY ||
                        (csr_id >= LA64_CSR_DMW0 && csr_id <= LA64_CSR_DMW3);
                    if (dirty_csr) ctx->jit_flags_dirty = 1U;
                } else if ((insn >> 15) != 0x00C93U && ((insn >> 10) < 0x19204U || (insn >> 10) > 0x19207U)) {
                    ctx->jit_flags_dirty = 1U;
                }
            }
            bool wrote_tcfg = is_csr_op && (((insn >> 5) & 0x1FU) != 0U) &&
                              (((insn >> 10) & 0x3FFFU) == LA64_CSR_TCFG);
            if (irq_ready || wrote_tcfg) {
                ctx->jit_check_irq = 3U;
            }
        } else if ((insn >> 10) == 0x04530U) { /* MOVGR2FCSR may update rounding mode */
            ctx->jit_flags_dirty = 1U;
            if (RV_UNLIKELY(irq_ready)) ctx->jit_check_irq = 3U;
        } else if (RV_UNLIKELY(irq_ready)) {
            ctx->jit_check_irq = 3U;
        }
        return (int64_t)(retired_before + 1ULL);
    }
    if (st == STEP_TRAP) {
        int tres = aerovm_la64_handle_trap(ctx, tc, tv);
        if (tres == RV_EXIT_UNHANDLED_TRAP) {
            ctx->jit_exit_code = RV_EXIT_UNHANDLED_TRAP;
            return (int64_t)retired_before;
        }
        ctx->mcycle--;
        ctx->minstret--;
        ctx->jit_flags_dirty = 1U;
        return (int64_t)(retired_before + 1ULL);
    }
    if (st == STEP_WFI) {
        ctx->pc = next_pc;
        la64_sync_ext_irq_from_mip(ctx);
        if (la64_pending_irqs(ctx) != 0ULL) {
            ctx->jit_check_irq = 3U;
        } else {
            ctx->jit_exit_code = RV_EXIT_WFI;
            ctx->jit_vm_exit_steps++;
        }
        return (int64_t)(retired_before + 1ULL);
    }
    if (st == STEP_MMIO_READ) {
        ctx->jit_exit_code = RV_EXIT_MMIO_READ;
        ctx->jit_vm_exit_steps++;
        return (int64_t)retired_before;
    }
    if (st == STEP_MMIO_WRITE) {
        ctx->jit_exit_code = RV_EXIT_MMIO_WRITE;
        ctx->jit_vm_exit_steps++;
        return (int64_t)retired_before;
    }
    return (int64_t)retired_before;
}

/* Main LoongArch64 Hart Execution Slice (Native JIT + Interpreter Parity) */
static int32_t aerovm_la64_run_slice(aerovm_cpu_t *ctx, int32_t maxSteps,
                                     const int64_t *cparams, int64_t out[14]) {
    aerovm_vm_core_t *m = ctx->machine;
    bool has_clint = (cparams != NULL);
    bool live_wallclock = false;
    uint64_t mtime = ctx->time_value;
    uint64_t ticks_per_256 = 0ULL;

    if (has_clint) {
        mtime = (uint64_t)cparams[0];
        if (cparams[5] == -1LL) {
            live_wallclock = true;
            uint64_t live = 0ULL;
            if (rv_read_machine_live_mtime(m, &live) && live > mtime) mtime = live;
            ctx->mtime_anchor_ns = rv_host_monotonic_ns();
            ctx->mtime_anchor_val = mtime;
            ctx->mtime_live_wallclock = 1U;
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
    } else {
        ctx->mtime_live_wallclock = 0U;
    }
    la64_timer_tick(ctx, mtime);
    la64_sync_ext_irq_from_mip(ctx);

    if (RV_UNLIKELY(ctx->unhandled_trap_pending != 0)) {
        ctx->unhandled_trap_pending = 0;
        ctx->mtime_live_wallclock = 0U;
        out[0] = RV_EXIT_UNHANDLED_TRAP;
        out[2] = (int64_t)ctx->last_trap_cause;
        out[3] = (int64_t)ctx->last_trap_tval;
        out[7] = (int64_t)mtime;
        out[8] = (int64_t)rv64_mip_load_atomic(ctx);
        out[12] = (m != NULL && __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
        return RV_EXIT_UNHANDLED_TRAP;
    }

    if (m != NULL && m->num_harts > 1U) {
        uint32_t qspins = 0U;
        while (__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) != 0U) {
            uint64_t ep = __atomic_load_n(&m->jit_qsbr_epoch, __ATOMIC_ACQUIRE);
            __atomic_store_n(&m->hart_sync[ctx->hart_id].jit_qs_epoch, ep, __ATOMIC_RELEASE);
            if (++qspins >= 64U) {
                rv_thread_yield();
                qspins = 0U;
            }
        }
    }
    __atomic_store_n(&ctx->in_slice, 1U, __ATOMIC_SEQ_CST);
    int32_t steps = 0;
    uint32_t clint_accum = ctx->clint_insn_accum;
    int32_t exit_code = RV_EXIT_BUDGET;
    ctx->jit_clint_ticking = (has_clint && ticks_per_256 > 0ULL) ? 1U : 0U;

    while (steps < maxSteps) {
        if (RV_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
            if (rv64_process_async_flags(ctx)) break;
        }
        if (live_wallclock) {
            uint64_t live = 0ULL;
            if (!rv_read_machine_live_mtime(m, &live)) {
                uint64_t now_ns = rv_host_monotonic_ns();
                uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
                live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
            }
            if (live > mtime) mtime = live;
        }
        la64_timer_tick(ctx, mtime);

        /* 1. Pending LoongArch64 interrupt check (CRMD.IE & ESTAT.IS & ECFG.LIE) */
        int irq_res = la64_check_pending_interrupt(ctx);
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
                if (has_clint) mtime += ticks_per_256;
            }
            continue;
        }

        /* 2. Native Host JIT Fast Path (x86-64 / AArch64) */
        if (RV_LIKELY(ctx->jit_enabled != 0 && ctx->jit_failed == 0)) {
            int64_t jit_budget = (int64_t)(maxSteps - steps);
            if (live_wallclock && jit_budget > 262144) {
                jit_budget = 262144;
            }
            if (ctx->la64.timer_active && ticks_per_256 > 0ULL && mtime < ctx->la64.timer_deadline) {
                uint64_t delta = ctx->la64.timer_deadline - mtime;
                uint64_t batches = (delta - 1ULL) / ticks_per_256 + 1ULL;
                if (batches < (UINT64_MAX >> 8)) {
                    uint64_t insns = (batches << 8) - (uint64_t)clint_accum;
                    if (insns < (uint64_t)jit_budget) jit_budget = (int64_t)insns;
                }
            }
            if (jit_budget > 1) {
                rv64_clint_live_t clint_live;
                clint_live.has_clint = has_clint;
                clint_live.sbi_timer_armed = false;
                clint_live.msip = 0;
                clint_live.clint_accum = clint_accum;
                clint_live.mtime = mtime;
                clint_live.mtimecmp = UINT64_MAX;
                clint_live.stimecmp = UINT64_MAX;
                clint_live.ticks_per_256 = ticks_per_256;
                clint_live.jit_budget_base = jit_budget;

                ctx->jit_exit_code = 0U;
                int64_t rem = rv64_jit_run(ctx, jit_budget, &clint_live);
                int64_t executed = jit_budget - rem;
                if (executed > 0) {
                    steps += (int32_t)executed;
                    clint_accum = clint_live.clint_accum;
                    mtime = clint_live.mtime;
                    if (live_wallclock) {
                        uint64_t live = rv64_jit_helper_rdtime(ctx);
                        if (live > mtime) mtime = live;
                    }
                    la64_timer_tick(ctx, mtime);
                }
                if (RV_UNLIKELY(ctx->jit_exit_code != 0U)) {
                    exit_code = (int32_t)ctx->jit_exit_code;
                    if (exit_code == RV_EXIT_UNHANDLED_TRAP) {
                        out[2] = (int64_t)ctx->last_trap_cause;
                        out[3] = (int64_t)ctx->last_trap_tval;
                    } else if (exit_code == RV_EXIT_MMIO_READ || exit_code == RV_EXIT_MMIO_WRITE) {
                        out[4] = (int64_t)ctx->mmio_phys_addr;
                        out[5] = (int64_t)ctx->mmio_width;
                        out[6] = (int64_t)ctx->mmio_write_val;
                    }
                    break;
                }
                if (executed > 0 && ctx->jit_need_interp == 0U) continue;
                ctx->jit_need_interp = 0U;
            }
        }

        /* 3. Interpreter Step */
        uint32_t insn = 0U;
        uint64_t tc = 0ULL, tv = 0ULL;
        if (!la64_fetch_insn32(ctx, &insn, &tc, &tv)) {
            int tres = aerovm_la64_handle_trap(ctx, tc, tv);
            if (tres == RV_EXIT_UNHANDLED_TRAP) {
                exit_code = RV_EXIT_UNHANDLED_TRAP;
                out[2] = (int64_t)ctx->last_trap_cause;
                out[3] = (int64_t)ctx->last_trap_tval;
                break;
            }
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) { clint_accum -= 256U; if (has_clint) mtime += ticks_per_256; }
            continue;
        }

        uint64_t next_pc = ctx->pc + 4ULL;
        int st = aerovm_la64_exec_insn(ctx, insn, &next_pc, &tc, &tv);
        ctx->regs[0] = 0ULL;

        if (RV_LIKELY(st == STEP_OK)) {
            ctx->pc = next_pc;
            ctx->mcycle++;
            ctx->minstret++;
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) { clint_accum -= 256U; if (has_clint) mtime += ticks_per_256; }
            continue;
        }
        if (st == STEP_TRAP) {
            int tres = aerovm_la64_handle_trap(ctx, tc, tv);
            if (tres == RV_EXIT_UNHANDLED_TRAP) {
                exit_code = RV_EXIT_UNHANDLED_TRAP;
                out[2] = (int64_t)ctx->last_trap_cause;
                out[3] = (int64_t)ctx->last_trap_tval;
                break;
            }
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) { clint_accum -= 256U; if (has_clint) mtime += ticks_per_256; }
            continue;
        }
        if (st == STEP_WFI) {
            ctx->pc = next_pc;
            ctx->mcycle++;
            ctx->minstret++;
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) { clint_accum -= 256U; if (has_clint) mtime += ticks_per_256; }
            la64_sync_ext_irq_from_mip(ctx);
            if (la64_pending_irqs(ctx) == 0ULL) {
                exit_code = RV_EXIT_WFI;
                break;
            }
            continue;
        }
        if (st == STEP_MMIO_READ || st == STEP_MMIO_WRITE) {
            exit_code = (st == STEP_MMIO_READ) ? RV_EXIT_MMIO_READ : RV_EXIT_MMIO_WRITE;
            out[4] = (int64_t)ctx->mmio_phys_addr;
            out[5] = (int64_t)ctx->mmio_width;
            out[6] = (int64_t)ctx->mmio_write_val;
            break;
        }
    }

    ctx->clint_insn_accum = clint_accum;
    ctx->time_value = mtime;
    ctx->mtime_live_wallclock = 0U;
    __atomic_store_n(&ctx->in_slice, 0U, __ATOMIC_SEQ_CST);

    out[0] = exit_code;
    out[1] = steps;
    out[7] = (int64_t)mtime;
    /* Expose non-zero pending IRQ indicator in out[8] and LA64 timer deadline in out[9..11] */
    out[8] = (int64_t)(rv64_mip_load_atomic(ctx) | (la64_pending_irqs(ctx) ? RV_MIP_MEIP : 0ULL));
    out[9] = 1;
    out[10] = ctx->la64.timer_active ? (int64_t)ctx->la64.timer_deadline : (int64_t)UINT64_MAX;
    out[11] = ctx->la64.timer_active ? 1 : 0;
    out[12] = (m != NULL && __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
    out[13] = slice_state_dirty_out(ctx);
    return exit_code;
}


#endif

/* LoongArch64 v1.10 reset, EXTIOI/timer interrupts, traps, CSRs & IOCSR SMP routing. */
#ifndef AEROVM_LA64_PRIV_H
#define AEROVM_LA64_PRIV_H

/*
 * AeroVM — LoongArch64 (LA64 v1.10) CPU Core, CSRs, Timer, Atomics, FPU & Slice Runner
 */
static inline void la64_sync_priv_mirror(aerovm_cpu_t *ctx) {
    ctx->privilege = (int32_t)(ctx->la64.crmd & LA64_CRMD_PLV_MASK);
}

static uint32_t la64_cpucfg_read(uint32_t idx);

static void aerovm_la64_reset(aerovm_cpu_t *ctx, uint64_t entry_pc) {
    memset(ctx->regs, 0, sizeof(ctx->regs));
    memset(ctx->fregs, 0, sizeof(ctx->fregs));
    memset(&ctx->la64, 0, sizeof(ctx->la64));

    ctx->pc = entry_pc;
    ctx->cur_va_page = entry_pc & ~0xFFFULL;
    ctx->res_valid = 0;
    ctx->res_page_4k = UINT32_MAX;
    ctx->res_addr = 0ULL;
    ctx->lr_res_val = 0ULL;
    ctx->pending_ecall_len = 0;
    ctx->mmio_pending = 0;
    ctx->unhandled_trap_pending = 0;
    ctx->last_trap_cause = 0ULL;
    ctx->last_trap_tval = 0ULL;
    ctx->mcycle = 0ULL;
    ctx->minstret = 0ULL;
    ctx->time_value = 0ULL;
    ctx->clint_insn_accum = 0U;

    /* LA64 v1.10 architectural reset state: PLV0, IE=0, DA=1, PG=0 */
    ctx->la64.crmd = LA64_CRMD_DA;
    ctx->la64.asid = (10ULL << 16); /* ASIDBITS = 10 */
    ctx->la64.stlbps = 0x0CULL;     /* 4 KiB default STLB page size */
    ctx->la64.tlbidx = (0x0CULL << LA64_TLBIDX_PS_SHIFT) | LA64_TLBIDX_NE;
    ctx->la64.cpuid = (uint64_t)ctx->hart_id;
    ctx->la64.tid = (uint64_t)ctx->hart_id;
    /* PRCFG1: SAVE_NUM=8, TIMER_BITS=48 (47), VSMAX=7 */
    ctx->la64.prcfg1 = 8ULL | (47ULL << 4) | (7ULL << 12);
    /* PRCFG2: supported page sizes 4K, 16K, 2M, 1G */
    ctx->la64.prcfg2 = (1ULL << 12) | (1ULL << 14) | (1ULL << 21) | (1ULL << 24) | (1ULL << 25) | (1ULL << 30);
    /* PRCFG3: STLB + MTLB (type 2), MTLB=64 (63), STLB=8 ways (7) x 2^8 sets (8) = 2048 entries */
    ctx->la64.prcfg3 = 2ULL | ((uint64_t)(LA64_MTLB_ENTRIES - 1U) << 4) |
                       ((uint64_t)(LA64_STLB_WAYS - 1U) << 12) | (8ULL << 20);
    for (uint32_t i = 0U; i < 0x14U; ++i) {
        ctx->la64.cpucfg[i] = la64_cpucfg_read(i);
    }
    /* Disable compressed RV64C check in shared fetch alignment guard (all LA64 insns are 32-bit) */
    ctx->isa.ext_mask &= ~AEROVM_EXT_C;
    __atomic_store_n(&ctx->hart_state,
                     (ctx->hart_id == 0U) ? RV_HART_STATE_STARTED : RV_HART_STATE_STOPPED,
                     __ATOMIC_RELEASE);

    la64_sync_priv_mirror(ctx);
    rv64_softmmu_flush_all(ctx);
    rv64_jit_invalidate_va_cache(ctx);
}

static inline void la64_extioi_lock(aerovm_vm_core_t *m) {
    while (__atomic_exchange_n(&m->extioi_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
}
static inline void la64_extioi_unlock(aerovm_vm_core_t *m) {
    __atomic_store_n(&m->extioi_lock, 0U, __ATOMIC_RELEASE);
}

static inline void la64_extioi_refresh_sw_ipmap_locked(aerovm_vm_core_t *m) {
    for (uint32_t g = 0U; g < 8U; ++g) {
        uint8_t val = (uint8_t)((m->extioi_ipmap[g >> 2] >> ((g & 3U) * 8U)) & 0xFFU);
        /* EXTIOI_IPMAP byte bits[3:0] select HWI0..HWI3 (or bits[7:0] HWI0..HWI7); default HWI0 */
        m->extioi_sw_ipmap[g] = (val != 0U) ? (uint8_t)__builtin_ctz((uint32_t)val) : 0U;
    }
}

static inline uint32_t la64_extioi_decode_cpu_locked(const aerovm_vm_core_t *m, uint8_t val) {
    if ((m->extioi_virt_config & (1U << 2)) != 0U) { /* EXTIOI_ENABLE_CPU_ENCODE (0..63+) */
        return (uint32_t)val;
    }
    uint32_t core = (uint32_t)(val & 0x0FU);
    uint32_t node = (uint32_t)((val >> 4) & 0x0FU);
    uint32_t cid  = (core != 0U) ? (uint32_t)__builtin_ctz(core) : 0U;
    uint32_t nid  = (node != 0U) ? (uint32_t)__builtin_ctz(node) : 0U;
    return nid * 4U + cid;
}

static inline void la64_extioi_recompute_hwi_locked(aerovm_vm_core_t *m, aerovm_cpu_t *caller_ctx) {
    if (m == NULL) return;
    la64_extioi_refresh_sw_ipmap_locked(m);
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        aerovm_cpu_t *dst = m->harts[h];
        if (dst == NULL) continue;
        uint8_t mask = 0U;
        for (uint32_t g = 0U; g < 8U; ++g) {
            if ((m->extioi_coreisr[h][g] & m->extioi_en[g]) != 0U) {
                mask |= (uint8_t)(1U << (m->extioi_sw_ipmap[g] & 7U));
            }
        }
        uint8_t prev = __atomic_exchange_n(&dst->la64.extioi_hwi_mask, mask, __ATOMIC_SEQ_CST);
        if (mask != prev) {
            if (dst == caller_ctx) {
                uint64_t hwi_bits = ((uint64_t)mask) << 2;
                uint64_t mip = rv64_mip_load_atomic(dst);
                if ((mip & (RV_MIP_MEIP | RV_MIP_SEIP)) != 0ULL) hwi_bits |= LA64_ESTAT_IS_HWI0;
                dst->la64.estat = (dst->la64.estat & ~(0xFFULL << 2)) | hwi_bits;
            } else {
                __atomic_fetch_or(&dst->async_exit_flags, RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
                if (caller_ctx != NULL && (mask & ~prev) != 0U && m->on_hart_wake != NULL) {
                    m->on_hart_wake(m->on_hart_wake_user, h);
                }
            }
        }
    }
}

static void la64_extioi_set_irq_internal(aerovm_vm_core_t *m, uint32_t irq, bool high) {
    if (m == NULL || irq >= 256U) return;
    uint32_t w = irq >> 5;
    uint32_t bit = 1U << (irq & 31U);
    la64_extioi_lock(m);
    uint32_t old_lvl = m->extioi_irq_levels[w];
    if (high) {
        m->extioi_irq_levels[w] |= bit;
        uint32_t cpu = m->extioi_sw_coremap[irq];
        if (cpu >= m->num_harts) cpu = 0U;
        m->extioi_isr[w] |= bit;
        m->extioi_coreisr[cpu][w] |= bit;
    } else {
        m->extioi_irq_levels[w] &= ~bit;
    }
    if (m->extioi_irq_levels[w] != old_lvl || high) {
        la64_extioi_recompute_hwi_locked(m, NULL);
    }
    la64_extioi_unlock(m);
}

static inline void la64_sync_ext_irq_from_mip(aerovm_cpu_t *ctx) {
    uint64_t hwi_bits = ((uint64_t)__atomic_load_n(&ctx->la64.extioi_hwi_mask, __ATOMIC_ACQUIRE)) << 2;
    uint64_t mip = rv64_mip_load_atomic(ctx);
    if ((mip & (RV_MIP_MEIP | RV_MIP_SEIP)) != 0ULL) {
        hwi_bits |= LA64_ESTAT_IS_HWI0;
    }
    ctx->la64.estat = (ctx->la64.estat & ~(0xFFULL << 2)) | hwi_bits;
    uint32_t ipi_st = __atomic_load_n(&ctx->la64.ipi_status, __ATOMIC_ACQUIRE);
    if ((ipi_st & ctx->la64.ipi_enable) != 0U) {
        ctx->la64.estat |= LA64_ESTAT_IS_IPI;
    } else {
        ctx->la64.estat &= ~LA64_ESTAT_IS_IPI;
    }
}

static inline void la64_timer_tick(aerovm_cpu_t *ctx, uint64_t now_ticks) {
    ctx->time_value = now_ticks;
    if (!ctx->la64.timer_active) return;
    if (now_ticks >= ctx->la64.timer_deadline) {
        ctx->la64.estat |= LA64_ESTAT_IS_TI;
        if ((ctx->la64.tcfg & LA64_TCFG_PERIODIC) != 0ULL && ctx->la64.timer_period > 0ULL) {
            uint64_t behind = now_ticks - ctx->la64.timer_deadline;
            uint64_t skips = behind / ctx->la64.timer_period + 1ULL;
            ctx->la64.timer_deadline += skips * ctx->la64.timer_period;
        } else {
            ctx->la64.timer_active = 0U;
        }
    }
}

static inline uint64_t la64_pending_irqs(const aerovm_cpu_t *ctx) {
    return (ctx->la64.estat & LA64_ESTAT_IS_MASK) & (ctx->la64.ecfg & LA64_ECFG_LIE_MASK);
}

static int aerovm_la64_handle_trap(aerovm_cpu_t *ctx, uint64_t packed_cause, uint64_t tval) {
    set_reservation_valid(ctx, 0);
    uint32_t ecode = (uint32_t)(packed_cause & 0xFFU);
    uint32_t esub  = (uint32_t)((packed_cause >> 8) & 0x1FFU);

    if (ecode == LA64_EXCCODE_TLBR) {
        if (ctx->la64.tlbrentry == 0ULL) {
            ctx->last_trap_cause = packed_cause;
            ctx->last_trap_tval = tval;
            return RV_EXIT_UNHANDLED_TRAP;
        }
        uint64_t crmd = ctx->la64.crmd;
        ctx->la64.tlbrprmd = (crmd & LA64_CRMD_PLV_MASK) |
                             ((crmd & LA64_CRMD_IE) ? LA64_PRMD_PIE : 0ULL) |
                             ((crmd & LA64_CRMD_WE) ? LA64_PRMD_PWE : 0ULL);
        uint8_t stlb_ps = (uint8_t)(ctx->la64.stlbps & 0x3FULL);
        if (stlb_ps < 12U) stlb_ps = 12U;
        uint64_t vppn_mask = ~((1ULL << (stlb_ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
        ctx->la64.tlbrera = ctx->pc & ~3ULL;
        ctx->la64.tlbrbadv = tval;
        ctx->la64.tlbrehi = (tval & vppn_mask) | (uint64_t)stlb_ps;
        ctx->la64.in_tlbr = 1U;
        ctx->la64.crmd = (crmd & ~(LA64_CRMD_PLV_MASK | LA64_CRMD_IE | LA64_CRMD_PG | LA64_CRMD_WE)) |
                         LA64_CRMD_DA;
        la64_sync_priv_mirror(ctx);
        ctx->pc = ctx->la64.tlbrentry & ~3ULL;
        rv64_softmmu_sync_active(ctx);
        return RV_EXIT_BUDGET;
    }

    uint64_t eentry = ctx->la64.eentry & ~3ULL;
    if (eentry == 0ULL) {
        ctx->last_trap_cause = packed_cause;
        ctx->last_trap_tval = tval;
        return RV_EXIT_UNHANDLED_TRAP;
    }

    uint64_t crmd = ctx->la64.crmd;
    if (ctx->la64.in_tlbr != 0U) {
        /* Nested exception during TLB refill */
        ctx->la64.era = ctx->pc & ~3ULL;
    } else {
        ctx->la64.prmd = (crmd & LA64_CRMD_PLV_MASK) |
                         ((crmd & LA64_CRMD_IE) ? LA64_PRMD_PIE : 0ULL) |
                         ((crmd & LA64_CRMD_WE) ? LA64_PRMD_PWE : 0ULL);
        ctx->la64.era = ctx->pc & ~3ULL;
    }
    ctx->la64.estat = (ctx->la64.estat & LA64_ESTAT_IS_MASK) |
                      ((uint64_t)(ecode & 0x3FU) << LA64_ESTAT_ECODE_SHIFT) |
                      ((uint64_t)(esub & 0x1FFU) << LA64_ESTAT_ESUB_SHIFT);

    if (ecode == LA64_EXCCODE_PIL || ecode == LA64_EXCCODE_PIS ||
        ecode == LA64_EXCCODE_PIF || ecode == LA64_EXCCODE_PME ||
        ecode == LA64_EXCCODE_PNR || ecode == LA64_EXCCODE_PNX ||
        ecode == LA64_EXCCODE_PPI || ecode == LA64_EXCCODE_ADE ||
        ecode == LA64_EXCCODE_ALE) {
        ctx->la64.badv = tval;
        if (ecode != LA64_EXCCODE_ADE && ecode != LA64_EXCCODE_ALE) {
            uint8_t stlb_ps = (uint8_t)(ctx->la64.stlbps & 0x3FULL);
            if (stlb_ps < 12U) stlb_ps = 12U;
            uint64_t vppn_mask = ~((1ULL << (stlb_ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
            ctx->la64.tlbehi = tval & vppn_mask;
        }
    } else if (ecode == LA64_EXCCODE_INE || ecode == LA64_EXCCODE_IPE ||
               ecode == LA64_EXCCODE_FPD || ecode == LA64_EXCCODE_SYS ||
               ecode == LA64_EXCCODE_BRK) {
        ctx->la64.badi = (uint32_t)tval;
    }

    ctx->la64.crmd = crmd & ~(LA64_CRMD_PLV_MASK | LA64_CRMD_IE | LA64_CRMD_WE);
    la64_sync_priv_mirror(ctx);

    uint32_t vs = (uint32_t)((ctx->la64.ecfg & LA64_ECFG_VS_MASK) >> LA64_ECFG_VS_SHIFT);
    if (vs == 0U) {
        ctx->pc = eentry;
    } else if (ecode == LA64_EXCCODE_INT) {
        uint64_t pend = la64_pending_irqs(ctx);
        uint32_t irq_num = (pend != 0ULL) ? (63U - (uint32_t)__builtin_clzll(pend)) : 0U;
        ctx->pc = eentry + (((uint64_t)(64U + irq_num)) << (vs + 2U));
    } else {
        ctx->pc = eentry + (((uint64_t)ecode) << (vs + 2U));
    }
    rv64_softmmu_sync_active(ctx);
    return RV_EXIT_BUDGET;
}

bool aerovm_la64_jit_irq_ready(aerovm_cpu_t *ctx, uint8_t irq_mode) {
    if ((ctx->la64.crmd & LA64_CRMD_IE) == 0ULL) return false;
    la64_sync_ext_irq_from_mip(ctx);
    return la64_pending_irqs(ctx) != 0ULL ||
           (irq_mode >= 2U && ctx->jit_clint_ticking != 0U && ctx->la64.timer_active != 0U);
}

static int la64_check_pending_interrupt(aerovm_cpu_t *ctx) {
    if ((ctx->la64.crmd & LA64_CRMD_IE) == 0ULL) return 0;
    la64_sync_ext_irq_from_mip(ctx);
    if (RV_LIKELY(la64_pending_irqs(ctx) == 0ULL)) return 0;
    int res = aerovm_la64_handle_trap(ctx, LA64_EXCCODE_INT, 0ULL);
    return (res == RV_EXIT_UNHANDLED_TRAP) ? 2 : 1;
}

static uint64_t aerovm_la64_csr_read(aerovm_cpu_t *ctx, uint32_t csr) {
    const aerovm_la64_state_t *s = &ctx->la64;
    switch (csr) {
        case LA64_CSR_CRMD:      return s->crmd;
        case LA64_CSR_PRMD:      return s->prmd;
        case LA64_CSR_EUEN:      return s->euen;
        case LA64_CSR_MISC:      return s->misc;
        case LA64_CSR_ECFG:      return s->ecfg;
        case LA64_CSR_ESTAT:     la64_sync_ext_irq_from_mip(ctx); return ctx->la64.estat;
        case LA64_CSR_ERA:       return s->era;
        case LA64_CSR_BADV:      return s->badv;
        case LA64_CSR_BADI:      return s->badi;
        case LA64_CSR_EENTRY:    return s->eentry;
        case LA64_CSR_TLBIDX:    return s->tlbidx;
        case LA64_CSR_TLBEHI:    return s->tlbehi;
        case LA64_CSR_TLBELO0:   return s->tlbelo0;
        case LA64_CSR_TLBELO1:   return s->tlbelo1;
        case LA64_CSR_ASID:      return s->asid;
        case LA64_CSR_PGDL:      return s->pgdl;
        case LA64_CSR_PGDH:      return s->pgdh;
        case LA64_CSR_PGD: {
            uint64_t bv = (s->in_tlbr != 0U) ? s->tlbrbadv : s->badv;
            return ((bv >> 63) != 0ULL) ? s->pgdh : s->pgdl;
        }
        case LA64_CSR_PWCL:      return s->pwcl;
        case LA64_CSR_PWCH:      return s->pwch;
        case LA64_CSR_STLBPS:    return s->stlbps;
        case LA64_CSR_RVACFG:    return s->rvacfg;
        case LA64_CSR_CPUID:     return (uint64_t)ctx->hart_id;
        case LA64_CSR_PRCFG1:    return s->prcfg1;
        case LA64_CSR_PRCFG2:    return s->prcfg2;
        case LA64_CSR_PRCFG3:    return s->prcfg3;
        case LA64_CSR_SAVE0: case LA64_CSR_SAVE1: case LA64_CSR_SAVE2: case LA64_CSR_SAVE3:
        case LA64_CSR_SAVE4: case LA64_CSR_SAVE5: case LA64_CSR_SAVE6: case LA64_CSR_SAVE7:
            return s->save[csr - LA64_CSR_SAVE0];
        case LA64_CSR_TID:       return s->tid;
        case LA64_CSR_TCFG:      return s->tcfg;
        case LA64_CSR_TVAL: {
            if (!s->timer_active) return 0ULL;
            uint64_t now = rv64_jit_helper_rdtime(ctx);
            return (s->timer_deadline > now) ? (s->timer_deadline - now) : 0ULL;
        }
        case LA64_CSR_CNTC:      return s->cntc;
        case LA64_CSR_TICLR:     return 0ULL;
        case LA64_CSR_LLBCTL:    return (s->llbctl & 4ULL) | (ctx->res_valid ? 1ULL : 0ULL);
        case LA64_CSR_IMPCTL1:   return s->impctl1;
        case LA64_CSR_IMPCTL2:   return s->impctl2;
        case LA64_CSR_TLBRENTRY: return s->tlbrentry;
        case LA64_CSR_TLBRBADV:  return s->tlbrbadv;
        case LA64_CSR_TLBRERA:   return s->tlbrera | (s->in_tlbr ? 1ULL : 0ULL);
        case LA64_CSR_TLBRSAVE:  return s->tlbrsave;
        case LA64_CSR_TLBRELO0:  return s->tlbrelo0;
        case LA64_CSR_TLBRELO1:  return s->tlbrelo1;
        case LA64_CSR_TLBREHI:   return s->tlbrehi;
        case LA64_CSR_TLBRPRMD:  return s->tlbrprmd;
        case LA64_CSR_MERRCTL:   return s->merrctl;
        case LA64_CSR_MERRINFO1: return s->merrinfo1;
        case LA64_CSR_MERRINFO2: return s->merrinfo2;
        case LA64_CSR_MERRBADV:  return s->merrbadv;
        case LA64_CSR_MERRERA:   return s->merrera;
        case LA64_CSR_MERRSAVE:  return s->merrsave;
        case LA64_CSR_CTAG:      return s->ctag;
        case LA64_CSR_DMW0: case LA64_CSR_DMW1: case LA64_CSR_DMW2: case LA64_CSR_DMW3:
            return s->dmw[csr - LA64_CSR_DMW0];
        case LA64_CSR_PERFCTRL0: case LA64_CSR_PERFCTRL1: case LA64_CSR_PERFCTRL2: case LA64_CSR_PERFCTRL3:
            return s->perfctrl[(csr - LA64_CSR_PERFCTRL0) >> 1];
        case LA64_CSR_PERFCNTR0: case LA64_CSR_PERFCNTR1: case LA64_CSR_PERFCNTR2: case LA64_CSR_PERFCNTR3:
            return ctx->mcycle;
        default:
            return 0ULL;
    }
}

static void aerovm_la64_csr_write(aerovm_cpu_t *ctx, uint32_t csr, uint64_t val) {
    aerovm_la64_state_t *s = &ctx->la64;
    bool flush_mmu = false;
    switch (csr) {
        case LA64_CSR_CRMD: {
            uint64_t prev_mode = s->crmd & (LA64_CRMD_PLV_MASK | LA64_CRMD_DA | LA64_CRMD_PG);
            s->crmd = val & LA64_CRMD_WRITE_MASK;
            uint64_t next_mode = s->crmd & (LA64_CRMD_PLV_MASK | LA64_CRMD_DA | LA64_CRMD_PG);
            if (prev_mode != next_mode) {
                la64_sync_priv_mirror(ctx);
                flush_mmu = true;
            }
            break;
        }
        case LA64_CSR_PRMD:      s->prmd = val & 0xFULL; break;
        case LA64_CSR_EUEN: {
            uint64_t next_eu = val & 0xFULL;
            bool fpe_chg = (((s->euen ^ next_eu) & LA64_EUEN_FPE) != 0ULL);
            s->euen = next_eu;
            if (fpe_chg) {
                ctx->jit_flags_dirty = 1U;
            }
            break;
        }
        case LA64_CSR_MISC:      s->misc = val; break;
        case LA64_CSR_ECFG:      s->ecfg = val & (LA64_ECFG_LIE_MASK | LA64_ECFG_VS_MASK); break;
        case LA64_CSR_ESTAT:
            /* Only SWI0..SWI1 (bits 1:0) are software-writable in ESTAT */
            s->estat = (s->estat & ~LA64_ESTAT_IS_SWI_MASK) | (val & LA64_ESTAT_IS_SWI_MASK);
            break;
        case LA64_CSR_ERA:       s->era = val; break;
        case LA64_CSR_BADV:      s->badv = val; break;
        case LA64_CSR_BADI:      s->badi = val & 0xFFFFFFFFULL; break;
        case LA64_CSR_EENTRY:    s->eentry = val & ~0x3FULL; break;
        case LA64_CSR_TLBIDX:    s->tlbidx = val & (LA64_TLBIDX_IDX_MASK | LA64_TLBIDX_PS_MASK | LA64_TLBIDX_NE); break;
        case LA64_CSR_TLBEHI:    s->tlbehi = val & ~0x1FFFULL & LA64_PHYS_MASK; break;
        case LA64_CSR_TLBELO0:   s->tlbelo0 = val; break;
        case LA64_CSR_TLBELO1:   s->tlbelo1 = val; break;
        case LA64_CSR_ASID: {
            uint64_t next_asid = (10ULL << 16) | (val & 0x3FFULL);
            if (s->asid != next_asid) { s->asid = next_asid; flush_mmu = true; }
            break;
        }
        case LA64_CSR_PGDL: {
            uint64_t next_pgdl = val & ~0xFFFULL;
            if (s->pgdl != next_pgdl) { s->pgdl = next_pgdl; flush_mmu = true; }
            break;
        }
        case LA64_CSR_PGDH: {
            uint64_t next_pgdh = val & ~0xFFFULL;
            if (s->pgdh != next_pgdh) { s->pgdh = next_pgdh; flush_mmu = true; }
            break;
        }
        case LA64_CSR_PWCL:      if (s->pwcl != val) { s->pwcl = val; flush_mmu = true; } break;
        case LA64_CSR_PWCH:      if (s->pwch != val) { s->pwch = val; flush_mmu = true; } break;
        case LA64_CSR_STLBPS: {
            uint64_t next_ps = val & 0x3FULL;
            if (s->stlbps != next_ps) {
                s->stlbps = next_ps;
                /* Recompute non-canonical STLB count if STLBPS changed while entries exist */
                uint32_t nc = 0U;
                for (uint32_t word = 0U; word < 4U; ++word) {
                    uint64_t sm = s->stlb_set_valid[word];
                    while (sm != 0ULL) {
                        uint32_t b = (uint32_t)__builtin_ctzll(sm);
                        sm &= sm - 1ULL;
                        uint32_t base = ((word << 6) | b) << 3;
                        for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                            if (la64_stlb_slot_is_noncanon(ctx, base + w, &s->tlb[base + w])) nc++;
                        }
                    }
                }
                s->stlb_noncanon_count = nc;
                flush_mmu = true;
            }
            break;
        }
        case LA64_CSR_RVACFG:    s->rvacfg = val & 0xFULL; break;
        case LA64_CSR_SAVE0: case LA64_CSR_SAVE1: case LA64_CSR_SAVE2: case LA64_CSR_SAVE3:
        case LA64_CSR_SAVE4: case LA64_CSR_SAVE5: case LA64_CSR_SAVE6: case LA64_CSR_SAVE7:
            s->save[csr - LA64_CSR_SAVE0] = val;
            break;
        case LA64_CSR_TID:       s->tid = val; break;
        case LA64_CSR_TCFG: {
            s->tcfg = val;
            if ((val & LA64_TCFG_EN) != 0ULL) {
                uint64_t ticks = val & LA64_TCFG_INITVAL_MASK;
                if (ticks == 0ULL) ticks = 4ULL;
                uint64_t now = rv64_jit_helper_rdtime(ctx);
                s->timer_period = ticks;
                s->timer_deadline = now + ticks;
                s->timer_active = 1U;
            } else {
                s->timer_active = 0U;
            }
            break;
        }
        case LA64_CSR_CNTC:
            s->cntc = val;
            break;
        case LA64_CSR_TICLR:
            if ((val & 1ULL) != 0ULL) {
                s->estat &= ~LA64_ESTAT_IS_TI;
            }
            break;
        case LA64_CSR_LLBCTL:
            if ((val & 2ULL) != 0ULL) set_reservation_valid(ctx, 0);
            s->llbctl = val & 4ULL;
            break;
        case LA64_CSR_IMPCTL1:   s->impctl1 = val; break;
        case LA64_CSR_IMPCTL2:   s->impctl2 = val; break;
        case LA64_CSR_TLBRENTRY: {
            uint64_t next_tr = val & ~0x3FULL;
            if (s->tlbrentry != next_tr) { s->tlbrentry = next_tr; flush_mmu = true; }
            break;
        }
        case LA64_CSR_TLBRBADV:  s->tlbrbadv = val; break;
        case LA64_CSR_TLBRERA:
            s->tlbrera = val & ~3ULL;
            s->in_tlbr = (uint8_t)(val & 1ULL);
            break;
        case LA64_CSR_TLBRSAVE:  s->tlbrsave = val; break;
        case LA64_CSR_TLBRELO0:  s->tlbrelo0 = val; break;
        case LA64_CSR_TLBRELO1:  s->tlbrelo1 = val; break;
        case LA64_CSR_TLBREHI:   s->tlbrehi = val; break;
        case LA64_CSR_TLBRPRMD:  s->tlbrprmd = val & 0xFULL; break;
        case LA64_CSR_DMW0: case LA64_CSR_DMW1: case LA64_CSR_DMW2: case LA64_CSR_DMW3:
            if (s->dmw[csr - LA64_CSR_DMW0] != val) {
                s->dmw[csr - LA64_CSR_DMW0] = val;
                flush_mmu = true;
            }
            break;
        case LA64_CSR_PERFCTRL0: case LA64_CSR_PERFCTRL1: case LA64_CSR_PERFCTRL2: case LA64_CSR_PERFCTRL3:
            s->perfctrl[(csr - LA64_CSR_PERFCTRL0) >> 1] = val;
            break;
        default:
            break;
    }
    if (flush_mmu) {
        rv64_softmmu_sync_active(ctx);
        rv64_jit_on_satp_change(ctx);
    }
}

static uint32_t la64_cpucfg_read(uint32_t idx) {
    switch (idx) {
        case 0x00U: return 0x0014C010U; /* Loongson-3A5000 / LA464 PRID */
        case 0x01U: /* LA64(2) | PGMMU | IOCSR | PALEN=47 | VALEN=47 | UAL | RI | EP | RPLV | HP | CRC32 */
            return 2U | (1U << 2) | (1U << 3) | (47U << 4) | (47U << 12) |
                   (1U << 20) | (1U << 21) | (1U << 22) | (1U << 23) | (1U << 24) | (1U << 25);
        case 0x02U: /* FP | FP_SP | FP_DP | FP_VER=1 | LLFTP | LAM | PTW | FRECIPE | LAM_BH | LAMCAS | LLACQ_SCREL | SCQ */
            return (1U << 0) | (1U << 1) | (1U << 2) | (1U << 3) |
                   (1U << 14) | (1U << 15) | (1U << 22) | (1U << 24) |
                   (1U << 25) | (1U << 27) | (1U << 28) | (1U << 29) | (1U << 30);
        case 0x03U: /* SFB | UCACC | LLEXC | SCDLY | LLDBAR | ITLBHMC | ICHMC | SPW_LVL=4 | SPW_HP_HF */
            return (1U << 1) | (1U << 2) | (1U << 3) | (1U << 4) | (1U << 5) |
                   (1U << 6) | (1U << 7) | (4U << 17) | (1U << 20);
        case 0x04U: return 10000000U;   /* 10 MHz Stable Counter crystal frequency */
        case 0x05U: return 0x00010001U; /* CCMUL = 1, CCDIV = 1 */
        case 0x10U: return (1U << 0) | (1U << 2) | (1U << 10); /* L1 I+D + L2 unified present */
        case 0x11U: return (3U << 0) | (8U << 16) | (6U << 24); /* L1I: 4-way, 256 sets, 64B line */
        case 0x12U: return (3U << 0) | (8U << 16) | (6U << 24); /* L1D: 4-way, 256 sets, 64B line */
        case 0x13U: return (15U << 0) | (10U << 16) | (6U << 24); /* L2U: 16-way, 1024 sets, 64B line */
        default:    return 0U;
    }
}

static inline uint32_t la64_iocsr_wmask32(uint32_t wmask_dis) {
    uint32_t m = 0U;
    for (uint32_t b = 0U; b < 4U; ++b) {
        if ((wmask_dis & (1U << b)) == 0U) {
            m |= (0xFFU << (b * 8U));
        }
    }
    return m;
}

static inline void la64_mailbuf_update_atomic(uint64_t *slot_ptr, uint64_t mask64, uint64_t val64) {
    uint64_t cur = __atomic_load_n(slot_ptr, __ATOMIC_RELAXED);
    for (;;) {
        uint64_t next = (cur & ~mask64) | (val64 & mask64);
        if (__atomic_compare_exchange_n(slot_ptr, &cur, next, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
            return;
        }
    }
}

static uint64_t la64_iocsr_read(aerovm_cpu_t *ctx, uint32_t addr, int width) {
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t v = 0ULL;
    uint32_t base = addr & ~7U;
    if (m != NULL && base >= 0x14A0U && base < 0x1D00U) {
        la64_extioi_lock(m);
        if (base >= 0x14A0U && base < 0x14C0U) {
            memcpy(&v, &m->extioi_nodetype[(base - 0x14A0U) >> 2], 8U);
        } else if (base == 0x14C0U) {
            memcpy(&v, &m->extioi_ipmap[0], 8U);
        } else if (base >= 0x1600U && base < 0x1620U) {
            memcpy(&v, &m->extioi_en[(base - 0x1600U) >> 2], 8U);
        } else if (base >= 0x1680U && base < 0x16A0U) {
            memcpy(&v, &m->extioi_bounce[(base - 0x1680U) >> 2], 8U);
        } else if (base >= 0x1700U && base < 0x1720U) {
            memcpy(&v, &m->extioi_isr[(base - 0x1700U) >> 2], 8U);
        } else if (base >= 0x1800U && base < 0x1C00U) {
            uint32_t rel = base - 0x1800U;
            uint32_t cpu = ((rel & 0xFFU) < 0x20U) ? ((rel >> 8) ? (rel >> 8) : ctx->hart_id) : RV_MAX_HARTS;
            if ((rel >> 8) > 0U) cpu = rel >> 8;
            else cpu = ctx->hart_id;
            if (cpu < RV_MAX_HARTS && (rel & 0xFFU) < 0x20U) {
                memcpy(&v, &m->extioi_coreisr[cpu][(rel & 0x1FU) >> 2], 8U);
            }
        } else if (base >= 0x1C00U && base < 0x1D00U) {
            memcpy(&v, &m->extioi_coremap[base - 0x1C00U], 8U);
        }
        la64_extioi_unlock(m);
    } else if (m != NULL && base == 0x40000000U) {
        la64_extioi_lock(m);
        v = (uint64_t)m->extioi_virt_features | ((uint64_t)m->extioi_virt_config << 32);
        la64_extioi_unlock(m);
    } else {
        switch (base) {
            case 0x0000U: v = (1ULL << 1) | (1ULL << 2) | (1ULL << 3) | (1ULL << 7) | (1ULL << 9) | (1ULL << 11); break;
            case 0x0008U: v = 0x0014C010ULL; break;
            case 0x0010U: memcpy(&v, "Loongson", 8); break;
            case 0x0020U: memcpy(&v, "3A5000\0\0", 8); break;
            case 0x0048U: v = __atomic_load_n(&ctx->la64.iocsr_misc_func, __ATOMIC_ACQUIRE); break;
            case 0x0420U: v = 0ULL; break;
            case 0x1000U: {
                uint32_t st = __atomic_load_n(&ctx->la64.ipi_status, __ATOMIC_ACQUIRE);
                v = (uint64_t)st | ((uint64_t)ctx->la64.ipi_enable << 32);
                break;
            }
            case 0x1020U: case 0x1028U: case 0x1030U: case 0x1038U:
                v = __atomic_load_n(&ctx->la64.mailbuf[(base - 0x1020U) >> 3], __ATOMIC_ACQUIRE);
                break;
            default: v = 0ULL; break;
        }
    }
    uint32_t sh = (addr & 7U) * 8U;
    v >>= sh;
    if (width == 1) return (uint64_t)(int64_t)(int8_t)(v & 0xFFULL);
    if (width == 2) return (uint64_t)(int64_t)(int16_t)(v & 0xFFFFULL);
    if (width == 4) return sext32_to_64((uint32_t)v);
    return v;
}

static void la64_iocsr_write_target(aerovm_cpu_t *ctx, aerovm_cpu_t *caller_ctx,
                                    uint32_t addr, uint64_t val, int width) {
    aerovm_vm_core_t *m = ctx->machine;
    if (m != NULL && addr >= 0x14A0U && addr < 0x1D00U) {
        la64_extioi_lock(m);
        if (addr >= 0x14A0U && addr < 0x14C0U) {
            uint32_t off = addr - 0x14A0U;
            int n = (width <= (int)(0x20U - off)) ? width : (int)(0x20U - off);
            memcpy((uint8_t *)m->extioi_nodetype + off, &val, (size_t)n);
        } else if (addr >= 0x14C0U && addr < 0x14C8U) {
            uint32_t off = addr - 0x14C0U;
            int n = (width <= (int)(8U - off)) ? width : (int)(8U - off);
            memcpy((uint8_t *)m->extioi_ipmap + off, &val, (size_t)n);
            la64_extioi_recompute_hwi_locked(m, caller_ctx);
        } else if (addr >= 0x1600U && addr < 0x1620U) {
            uint32_t off = addr - 0x1600U;
            int n = (width <= (int)(0x20U - off)) ? width : (int)(0x20U - off);
            memcpy((uint8_t *)m->extioi_en + off, &val, (size_t)n);
            la64_extioi_recompute_hwi_locked(m, caller_ctx);
        } else if (addr >= 0x1680U && addr < 0x16A0U) {
            uint32_t off = addr - 0x1680U;
            int n = (width <= (int)(0x20U - off)) ? width : (int)(0x20U - off);
            memcpy((uint8_t *)m->extioi_bounce + off, &val, (size_t)n);
        } else if (addr >= 0x1800U && addr < 0x1C00U) {
            uint32_t rel = addr - 0x1800U;
            uint32_t cpu = ((rel >> 8) > 0U) ? (rel >> 8) : ctx->hart_id;
            uint32_t idx = (rel & 0xFFU) >> 2;
            if (cpu < m->num_harts && (rel & 0xFFU) < 0x20U && idx < 8U) {
                uint32_t clr0 = (uint32_t)val;
                m->extioi_coreisr[cpu][idx] &= ~clr0;
                m->extioi_isr[idx] &= ~clr0;
                uint32_t reassert0 = m->extioi_irq_levels[idx] & clr0;
                if (reassert0 != 0U) {
                    /* Re-latch still-high level-sensitive sources on their mapped core */
                    uint32_t rm = reassert0;
                    while (rm != 0U) {
                        uint32_t b = (uint32_t)__builtin_ctz(rm);
                        rm &= rm - 1U;
                        uint32_t irq_id = (idx << 5) | b;
                        uint32_t dst_c = m->extioi_sw_coremap[irq_id];
                        if (dst_c >= m->num_harts) dst_c = 0U;
                        m->extioi_isr[idx] |= (1U << b);
                        m->extioi_coreisr[dst_c][idx] |= (1U << b);
                    }
                }
                if (width == 8 && idx + 1U < 8U) {
                    uint32_t clr1 = (uint32_t)(val >> 32);
                    m->extioi_coreisr[cpu][idx + 1U] &= ~clr1;
                    m->extioi_isr[idx + 1U] &= ~clr1;
                    uint32_t reassert1 = m->extioi_irq_levels[idx + 1U] & clr1;
                    if (reassert1 != 0U) {
                        uint32_t rm = reassert1;
                        while (rm != 0U) {
                            uint32_t b = (uint32_t)__builtin_ctz(rm);
                            rm &= rm - 1U;
                            uint32_t irq_id = ((idx + 1U) << 5) | b;
                            uint32_t dst_c = m->extioi_sw_coremap[irq_id];
                            if (dst_c >= m->num_harts) dst_c = 0U;
                            m->extioi_isr[idx + 1U] |= (1U << b);
                            m->extioi_coreisr[dst_c][idx + 1U] |= (1U << b);
                        }
                    }
                }
                la64_extioi_recompute_hwi_locked(m, caller_ctx);
            }
        } else if (addr >= 0x1C00U && addr < 0x1D00U) {
            uint32_t off = addr - 0x1C00U;
            int n = (width <= (int)(0x100U - off)) ? width : (int)(0x100U - off);
            for (int k = 0; k < n; ++k) {
                uint32_t irq = off + (uint32_t)k;
                uint8_t byte_v = (uint8_t)((val >> (k * 8)) & 0xFFULL);
                m->extioi_coremap[irq] = byte_v;
                uint32_t old_cpu = m->extioi_sw_coremap[irq];
                uint32_t new_cpu = la64_extioi_decode_cpu_locked(m, byte_v);
                if (new_cpu >= m->num_harts) new_cpu = 0U;
                m->extioi_sw_coremap[irq] = (uint8_t)new_cpu;
                if (old_cpu != new_cpu && old_cpu < RV_MAX_HARTS) {
                    uint32_t w = irq >> 5;
                    uint32_t bit = 1U << (irq & 31U);
                    if ((m->extioi_coreisr[old_cpu][w] & bit) != 0U) {
                        m->extioi_coreisr[old_cpu][w] &= ~bit;
                        m->extioi_coreisr[new_cpu][w] |= bit;
                    }
                }
            }
            la64_extioi_recompute_hwi_locked(m, caller_ctx);
        }
        la64_extioi_unlock(m);
        return;
    }
    if (m != NULL && (addr == 0x40000004U || (addr == 0x40000000U && width == 8))) {
        uint32_t cfg_w = (addr == 0x40000004U) ? (uint32_t)val : (uint32_t)(val >> 32);
        la64_extioi_lock(m);
        /* Once ENABLED (bit 1) or CPU_ENCODE (bit 2) is set, update sw_coremap decoding */
        m->extioi_virt_config |= (cfg_w & 0x06U);
        for (uint32_t irq = 0U; irq < 256U; ++irq) {
            uint32_t old_cpu = m->extioi_sw_coremap[irq];
            uint32_t new_cpu = la64_extioi_decode_cpu_locked(m, m->extioi_coremap[irq]);
            if (new_cpu >= m->num_harts) new_cpu = 0U;
            m->extioi_sw_coremap[irq] = (uint8_t)new_cpu;
            if (old_cpu != new_cpu && old_cpu < RV_MAX_HARTS) {
                uint32_t w = irq >> 5;
                uint32_t bit = 1U << (irq & 31U);
                if ((m->extioi_coreisr[old_cpu][w] & bit) != 0U) {
                    m->extioi_coreisr[old_cpu][w] &= ~bit;
                    m->extioi_coreisr[new_cpu][w] |= bit;
                }
            }
        }
        la64_extioi_recompute_hwi_locked(m, caller_ctx);
        la64_extioi_unlock(m);
        return;
    }
    switch (addr) {
        case 0x0048U:
            __atomic_store_n(&ctx->la64.iocsr_misc_func, val, __ATOMIC_RELEASE);
            break;
        case 0x1004U:
            ctx->la64.ipi_enable = (uint32_t)val;
            if (ctx == caller_ctx) la64_sync_ext_irq_from_mip(ctx);
            break;
        case 0x1008U:
            __atomic_fetch_or(&ctx->la64.ipi_status, (uint32_t)val, __ATOMIC_SEQ_CST);
            if (ctx == caller_ctx) la64_sync_ext_irq_from_mip(ctx);
            else __atomic_fetch_or(&ctx->async_exit_flags, RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
            break;
        case 0x100CU:
            __atomic_fetch_and(&ctx->la64.ipi_status, ~(uint32_t)val, __ATOMIC_SEQ_CST);
            if (ctx == caller_ctx) la64_sync_ext_irq_from_mip(ctx);
            break;
        case 0x1040U: { /* IOCSR_IPI_SEND: [25:16] target CPU, [4:0] vector */
            uint32_t target = (uint32_t)((val >> 16) & 0x3FFULL);
            uint32_t vec = (uint32_t)(val & 0x1FULL);
            if (m != NULL && target < m->num_harts && m->harts[target] != NULL) {
                aerovm_cpu_t *dst = m->harts[target];
                uint32_t expected_stopped = RV_HART_STATE_STOPPED;
                uint64_t boot_pc = __atomic_load_n(&dst->la64.mailbuf[0], __ATOMIC_ACQUIRE);
                if (boot_pc != 0ULL &&
                    __atomic_load_n(&dst->hart_state, __ATOMIC_ACQUIRE) == RV_HART_STATE_STOPPED &&
                    __atomic_compare_exchange_n(&dst->hart_state, &expected_stopped,
                                                RV_HART_STATE_START_PENDING, false,
                                                __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
                    /* Emulate Loongson SMP BIOS slave boot stub: clear boot IPI, configure
                     * DA or DMW matching entry segment, jump to mailbuf[0], and wake vCPU! */
                    __atomic_store_n(&dst->la64.ipi_status, 0U, __ATOMIC_RELEASE);
                    dst->pc = boot_pc;
                    dst->cur_va_page = boot_pc & ~0xFFFULL;
                    if ((boot_pc >> 60) >= 8ULL && caller_ctx != NULL) {
                        for (int w = 0; w < 4; ++w) dst->la64.dmw[w] = caller_ctx->la64.dmw[w];
                        dst->la64.crmd = LA64_CRMD_PG | (1ULL << 5) | (1ULL << 7);
                    } else {
                        dst->la64.crmd = LA64_CRMD_DA | (1ULL << 5) | (1ULL << 7);
                    }
                    la64_sync_priv_mirror(dst);
                    rv64_softmmu_sync_active(dst);
                    __atomic_store_n(&dst->hart_state, RV_HART_STATE_STARTED, __ATOMIC_SEQ_CST);
                    if (m->on_hart_wake != NULL) {
                        m->on_hart_wake(m->on_hart_wake_user, target);
                    }
                } else {
                    __atomic_fetch_or(&dst->la64.ipi_status, (1U << vec), __ATOMIC_SEQ_CST);
                    __atomic_fetch_or(&dst->async_exit_flags, RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
                    if (dst == caller_ctx) {
                        la64_sync_ext_irq_from_mip(dst);
                    } else if (m->on_hart_wake != NULL) {
                        m->on_hart_wake(m->on_hart_wake_user, target);
                    }
                }
            }
            break;
        }
        case 0x1048U: { /* IOCSR_MBUF_SEND: [63:32] data32, [30:27] wmask_dis, [25:16] cpu, [4:2] box(0..7) */
            uint32_t target = (uint32_t)((val >> 16) & 0x3FFULL);
            uint32_t box = (uint32_t)((val >> 2) & 0x7ULL);
            uint32_t wmask_dis = (uint32_t)((val >> 27) & 0xFULL);
            uint32_t data32 = (uint32_t)(val >> 32);
            if (m != NULL && target < m->num_harts && m->harts[target] != NULL) {
                aerovm_cpu_t *dst = m->harts[target];
                uint32_t slot = box >> 1;
                uint32_t bmask = la64_iocsr_wmask32(wmask_dis);
                uint64_t mask64 = ((box & 1U) != 0U) ? ((uint64_t)bmask << 32) : (uint64_t)bmask;
                uint64_t val64  = ((box & 1U) != 0U) ? ((uint64_t)data32 << 32) : (uint64_t)data32;
                la64_mailbuf_update_atomic(&dst->la64.mailbuf[slot], mask64, val64);
            }
            break;
        }
        case 0x1158U: { /* IOCSR_ANY_SEND: [63:32] data32, [30:27] wmask_dis, [25:16] cpu, [15:0] reg */
            uint32_t target = (uint32_t)((val >> 16) & 0x3FFULL);
            uint32_t reg = (uint32_t)(val & 0xFFFFULL);
            uint32_t wmask_dis = (uint32_t)((val >> 27) & 0xFULL);
            uint32_t data32 = (uint32_t)(val >> 32);
            if (m != NULL && target < m->num_harts && m->harts[target] != NULL && reg != 0x1158U) {
                aerovm_cpu_t *dst = m->harts[target];
                uint32_t bmask = la64_iocsr_wmask32(wmask_dis);
                uint32_t merged = data32;
                if (bmask != 0xFFFFFFFFU) {
                    uint32_t old32 = (uint32_t)la64_iocsr_read(dst, reg, 4);
                    merged = (old32 & ~bmask) | (data32 & bmask);
                }
                la64_iocsr_write_target(dst, caller_ctx, reg, (uint64_t)merged, 4);
            }
            break;
        }
        case 0x1020U: case 0x1024U: case 0x1028U: case 0x102CU:
        case 0x1030U: case 0x1034U: case 0x1038U: case 0x103CU: {
            uint32_t slot = (addr - 0x1020U) >> 3;
            if ((addr & 4U) != 0U) {
                la64_mailbuf_update_atomic(&ctx->la64.mailbuf[slot], 0xFFFFFFFF00000000ULL,
                                           (val & 0xFFFFFFFFULL) << 32);
            } else if (width == 8) {
                __atomic_store_n(&ctx->la64.mailbuf[slot], val, __ATOMIC_SEQ_CST);
            } else {
                la64_mailbuf_update_atomic(&ctx->la64.mailbuf[slot], 0x00000000FFFFFFFFULL,
                                           val & 0xFFFFFFFFULL);
            }
            break;
        }
        default:
            break;
    }
}

static void la64_iocsr_write(aerovm_cpu_t *ctx, uint32_t addr, uint64_t val, int width) {
    la64_iocsr_write_target(ctx, ctx, addr, val, width);
}

static uint32_t la64_crc32_step(uint32_t crc, uint64_t data, int bytes, uint32_t poly) {
    for (int b = 0; b < bytes; ++b) {
        crc ^= (uint32_t)((data >> (b * 8)) & 0xFFULL);
        for (int k = 0; k < 8; ++k) {
            crc = (crc & 1U) ? ((crc >> 1) ^ poly) : (crc >> 1);
        }
    }
    return crc;
}

static uint8_t la64_bitrev8(uint8_t x) {
    x = (uint8_t)(((x & 0xF0U) >> 4) | ((x & 0x0FU) << 4));
    x = (uint8_t)(((x & 0xCCU) >> 2) | ((x & 0x33U) << 2));
    x = (uint8_t)(((x & 0xAAU) >> 1) | ((x & 0x55U) << 1));
    return x;
}

static inline double la64_trunc_f64(double x) {
    uint64_t u = f64_to_bits(x);
    int exp = (int)((u >> 52) & 0x7FFULL) - 1023;
    if (exp >= 52) return x;
    if (exp < 0)   return bits_to_f64(u & 0x8000000000000000ULL);
    return bits_to_f64(u & ~((1ULL << (52 - exp)) - 1ULL));
}

/* Pure IEEE-754 rounding by LA64 FCSR0.RM encoding: 0=RNE, 1=RZ, 2=RP, 3=RM */
static inline double la64_round_f64_rm(double x, uint32_t rm) {
    uint64_t u = f64_to_bits(x);
    if (((u >> 52) & 0x7FFULL) == 0x7FFULL) return x;
    double t = la64_trunc_f64(x);
    if (t == x) return x;
    double r;
    if (rm == 1U) {
        r = t;
    } else if (rm == 3U) {
        r = (x < t) ? (t - 1.0) : t;
    } else if (rm == 2U) {
        r = (x > t) ? (t + 1.0) : t;
    } else {
        double d = (x >= 0.0) ? (x - t) : (t - x);
        double step = (x >= 0.0) ? 1.0 : -1.0;
        if (d > 0.5) {
            r = t + step;
        } else if (d < 0.5) {
            r = t;
        } else {
            double h = t * 0.5;
            r = (la64_trunc_f64(h) == h) ? t : (t + step);
        }
    }
    if (r == 0.0 && (u >> 63) != 0ULL) {
        return bits_to_f64(0x8000000000000000ULL);
    }
    return r;
}

static inline double la64_scalbn_f64(double x, int64_t n64) {
    int n = (n64 > 0x1000LL) ? 0x1000 : ((n64 < -0x1000LL) ? -0x1000 : (int)n64);
    while (n > 1023)  { x *= bits_to_f64(0x7FE0000000000000ULL); n -= 1023; }
    while (n < -1022) { x *= bits_to_f64(0x0010000000000000ULL); n += 1022; }
    return x * bits_to_f64((uint64_t)(n + 1023) << 52);
}


#endif /* AEROVM_LA64_PRIV_H */

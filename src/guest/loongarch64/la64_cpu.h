/*
 * AeroVM — LoongArch64 (LA64 v1.10) CPU Core, CSRs, Timer, Atomics, FPU & Slice Runner
 */
#ifndef AEROVM_LA64_CPU_H
#define AEROVM_LA64_CPU_H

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

/* Update LA64 FCSR0 Cause[28:24] & Flags[20:16] (1=I, 2=U, 4=O, 8=Z, 16=V).
 * Returns true iff an enabled FPE trap must be raised synchronously. */
static inline bool la64_update_fcsr0_exc(aerovm_cpu_t *ctx, uint32_t exc) {
    exc &= 0x1FU;
    ctx->la64.fcsr0 = (ctx->la64.fcsr0 & ~(0x1FU << 24)) | (exc << 24);
    if (exc == 0U) return false;
    if ((ctx->la64.fcsr0 & 0x1FU & exc) != 0U) return true;
    ctx->la64.fcsr0 |= (exc << 16);
    return false;
}

static inline bool la64_ftint_exec(aerovm_cpu_t *ctx, double v, uint32_t rm,
                                   bool is_64, uint64_t *out_bits) {
    uint32_t exc = 0U;
    if (__builtin_isnan(v)) {
        *out_bits = 0ULL;
        exc = 16U; /* FP_INVALID (LA64 v1.10 returns 0 on NaN!) */
    } else {
        double r = la64_round_f64_rm(v, rm);
        if (!is_64) {
            if (r >= 2147483648.0) {
                *out_bits = (uint32_t)INT32_MAX;
                exc = 16U;
            } else if (r < -2147483648.0) {
                *out_bits = (uint32_t)INT32_MIN;
                exc = 16U;
            } else {
                *out_bits = (uint32_t)(int32_t)r;
                if (r != v) exc = 1U; /* FP_INEXACT */
            }
        } else {
            if (r >= 9223372036854775808.0) {
                *out_bits = (uint64_t)INT64_MAX;
                exc = 16U;
            } else if (r < -9223372036854775808.0) {
                *out_bits = (uint64_t)INT64_MIN;
                exc = 16U;
            } else {
                *out_bits = (uint64_t)(int64_t)r;
                if (r != v) exc = 1U; /* FP_INEXACT */
            }
        }
    }
    return la64_update_fcsr0_exc(ctx, exc);
}

static inline bool la64_frint_exec(aerovm_cpu_t *ctx, bool is_s, uint64_t in_bits, uint64_t *out_bits) {
    uint32_t rm = (ctx->la64.fcsr0 >> 8) & 3U;
    uint32_t exc = 0U;
    if (is_s) {
        uint32_t u = (uint32_t)in_bits;
        float fv = bits_to_f32(u);
        if (__builtin_isnan(fv)) {
            if ((u & 0x00400000U) == 0U) exc = 16U;
            *out_bits = RV_CANONICAL_NAN_F;
        } else {
            double r = la64_round_f64_rm((double)fv, rm);
            if (r != (double)fv) exc = 1U;
            *out_bits = (uint64_t)f32_to_bits((float)r);
        }
    } else {
        double dv = bits_to_f64(in_bits);
        if (__builtin_isnan(dv)) {
            if ((in_bits & 0x0008000000000000ULL) == 0ULL) exc = 16U;
            *out_bits = RV_CANONICAL_NAN_D;
        } else {
            double r = la64_round_f64_rm(dv, rm);
            if (r != dv) exc = 1U;
            *out_bits = f64_to_bits(r);
        }
    }
    return la64_update_fcsr0_exc(ctx, exc);
}

static inline bool la64_flogb_exec(aerovm_cpu_t *ctx, bool is_s, uint64_t in_bits, uint64_t *out_bits) {
    uint32_t exc = 0U;
    if (is_s) {
        uint32_t u = (uint32_t)in_bits;
        uint32_t exp = (u >> 23) & 0xFFU;
        uint32_t frac = u & 0x7FFFFFU;
        if (exp == 0xFFU && frac != 0U) {
            if ((u & 0x00400000U) == 0U) exc = 16U;
            *out_bits = RV_CANONICAL_NAN_F;
        } else if ((u & 0x7FFFFFFFU) == 0U) {
            exc = 8U; /* FP_DIV0 */
            *out_bits = 0xFF800000ULL;
        } else if ((u >> 31) != 0U) {
            exc = 16U; /* FP_INVALID for negative input */
            *out_bits = RV_CANONICAL_NAN_F;
        } else if (exp == 0xFFU) {
            *out_bits = 0x7F800000ULL;
        } else if (exp == 0U) {
            int lz = __builtin_clz(frac) - 8;
            *out_bits = (uint64_t)f32_to_bits((float)(-126 - lz));
        } else {
            *out_bits = (uint64_t)f32_to_bits((float)((int)exp - 127));
        }
    } else {
        uint32_t exp = (uint32_t)((in_bits >> 52) & 0x7FFULL);
        uint64_t frac = in_bits & 0x000FFFFFFFFFFFFFULL;
        if (exp == 0x7FFU && frac != 0ULL) {
            if ((in_bits & 0x0008000000000000ULL) == 0ULL) exc = 16U;
            *out_bits = RV_CANONICAL_NAN_D;
        } else if ((in_bits & 0x7FFFFFFFFFFFFFFFULL) == 0ULL) {
            exc = 8U; /* FP_DIV0 */
            *out_bits = 0xFFF0000000000000ULL;
        } else if ((in_bits >> 63) != 0ULL) {
            exc = 16U; /* FP_INVALID for negative input */
            *out_bits = RV_CANONICAL_NAN_D;
        } else if (exp == 0x7FFU) {
            *out_bits = 0x7FF0000000000000ULL;
        } else if (exp == 0U) {
            int lz = __builtin_clzll(frac) - 11;
            *out_bits = f64_to_bits((double)(-1022 - lz));
        } else {
            *out_bits = f64_to_bits((double)((int)exp - 1023));
        }
    }
    return la64_update_fcsr0_exc(ctx, exc);
}

static uint32_t la64_fclass_f32(uint32_t bits) {
    uint32_t sign = bits >> 31;
    uint32_t exp  = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp == 0xFFU && frac != 0U) return ((frac & 0x400000U) != 0U) ? (1U << 1) : (1U << 0); /* qNaN / sNaN */
    if (exp == 0xFFU) return sign ? (1U << 2) : (1U << 6); /* -inf / +inf */
    if (exp == 0U && frac == 0U) return sign ? (1U << 5) : (1U << 9); /* -0 / +0 */
    if (exp == 0U) return sign ? (1U << 4) : (1U << 8); /* -subnorm / +subnorm */
    return sign ? (1U << 3) : (1U << 7); /* -norm / +norm */
}

static uint64_t la64_fclass_f64(uint64_t bits) {
    uint32_t sign = (uint32_t)(bits >> 63);
    uint32_t exp  = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp == 0x7FFU && frac != 0ULL) return ((frac & 0x0008000000000000ULL) != 0ULL) ? (1ULL << 1) : (1ULL << 0);
    if (exp == 0x7FFU) return sign ? (1ULL << 2) : (1ULL << 6);
    if (exp == 0U && frac == 0ULL) return sign ? (1ULL << 5) : (1ULL << 9);
    if (exp == 0U) return sign ? (1ULL << 4) : (1ULL << 8);
    return sign ? (1ULL << 3) : (1ULL << 7);
}

/* Execute one 32-bit LoongArch64 instruction.
 * Returns STEP_OK, STEP_TRAP, STEP_WFI, STEP_MMIO_READ, or STEP_MMIO_WRITE. */
static int aerovm_la64_exec_insn(aerovm_cpu_t *ctx, uint32_t insn, uint64_t *io_next_pc,
                                 uint64_t *trap_cause, uint64_t *trap_tval) {
    const uint64_t pc = ctx->pc;
    const uint64_t seq_pc = pc + 4ULL;
    *io_next_pc = seq_pc;

    const uint32_t rd  = insn & 0x1FU;
    const uint32_t rj  = (insn >> 5) & 0x1FU;
    const uint32_t rk  = (insn >> 10) & 0x1FU;
    const uint32_t op6 = insn >> 26;

    /* 1. Major Branch & Jump Group (0x10..0x1B: BEQZ..BGEU) */
    if (op6 >= 0x10U && op6 <= 0x1BU) {
        if (op6 == 0x10U || op6 == 0x11U) { /* BEQZ / BNEZ */
            uint32_t raw21 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x1FU) << 16);
            int64_t offs = (int64_t)sign_extend32(raw21, 21) << 2;
            bool cond = (op6 == 0x10U) ? (ctx->regs[rj] == 0ULL) : (ctx->regs[rj] != 0ULL);
            if (cond) *io_next_pc = pc + (uint64_t)offs;
            return STEP_OK;
        }
        if (op6 == 0x12U) { /* BCEQZ / BCNEZ */
            if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
                *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
            }
            uint32_t sub = (insn >> 8) & 3U;
            if (sub > 1U) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint32_t cj = (insn >> 5) & 7U;
            uint32_t raw21 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x1FU) << 16);
            int64_t offs = (int64_t)sign_extend32(raw21, 21) << 2;
            bool bit = ((ctx->la64.fcc >> cj) & 1U) != 0U;
            if ((sub == 0U) ? !bit : bit) *io_next_pc = pc + (uint64_t)offs;
            return STEP_OK;
        }
        if (op6 == 0x13U) { /* JIRL */
            int64_t offs = (int64_t)sign_extend32((insn >> 10) & 0xFFFFU, 16) << 2;
            uint64_t target = ctx->regs[rj] + (uint64_t)offs;
            if (rd != 0U) ctx->regs[rd] = seq_pc;
            *io_next_pc = target;
            return STEP_OK;
        }
        if (op6 == 0x14U || op6 == 0x15U) { /* B / BL */
            uint32_t raw26 = ((insn >> 10) & 0xFFFFU) | ((insn & 0x3FFU) << 16);
            int64_t offs = (int64_t)sign_extend32(raw26, 26) << 2;
            if (op6 == 0x15U) ctx->regs[1] = seq_pc;
            *io_next_pc = pc + (uint64_t)offs;
            return STEP_OK;
        }
        /* 0x16..0x1B: BEQ, BNE, BLT, BGE, BLTU, BGEU (compare rj vs rd!) */
        int64_t offs = (int64_t)sign_extend32((insn >> 10) & 0xFFFFU, 16) << 2;
        uint64_t a = ctx->regs[rj], b = ctx->regs[rd];
        bool taken = false;
        switch (op6) {
            case 0x16U: taken = (a == b); break;
            case 0x17U: taken = (a != b); break;
            case 0x18U: taken = ((int64_t)a < (int64_t)b); break;
            case 0x19U: taken = ((int64_t)a >= (int64_t)b); break;
            case 0x1AU: taken = (a < b); break;
            case 0x1BU: taken = (a >= b); break;
            default: break;
        }
        if (taken) *io_next_pc = pc + (uint64_t)offs;
        return STEP_OK;
    }

    /* 2. 16-bit & 20-bit Immediate Group (0x10000000..0x1FFFFFFF) */
    if (op6 == 0x04U) { /* ADDU16I.D */
        int64_t imm = (int64_t)(int32_t)(((insn >> 10) & 0xFFFFU) << 16);
        if (rd != 0U) ctx->regs[rd] = ctx->regs[rj] + (uint64_t)imm;
        return STEP_OK;
    }
    if ((insn >> 25) >= 0x0AU && (insn >> 25) <= 0x0FU) {
        uint32_t si20 = (insn >> 5) & 0xFFFFFU;
        uint64_t res = 0ULL;
        switch (insn >> 25) {
            case 0x0AU: /* LU12I.W */
                res = sext32_to_64(si20 << 12);
                break;
            case 0x0BU: /* LU32I.D */
                res = (ctx->regs[rd] & 0xFFFFFFFFULL) | ((uint64_t)(uint32_t)sign_extend32(si20, 20) << 32);
                break;
            case 0x0CU: /* PCADDI */
                res = pc + (uint64_t)((int64_t)sign_extend32(si20, 20) << 2);
                break;
            case 0x0DU: /* PCALAU12I */
                res = (pc + sext32_to_64(si20 << 12)) & ~0xFFFULL;
                break;
            case 0x0EU: /* PCADDU12I */
                res = pc + sext32_to_64(si20 << 12);
                break;
            case 0x0FU: /* PCADDU18I */
                res = pc + (uint64_t)((int64_t)sign_extend32(si20, 20) << 18);
                break;
            default: break;
        }
        if (rd != 0U) ctx->regs[rd] = res;
        return STEP_OK;
    }

    /* 3. Standard 12-bit Offset Loads & Stores (0x28000000..0x2BFFFFFF) */
    uint32_t op10 = insn >> 22;
    if (op10 >= 0x0A0U && op10 <= 0x0AFU) {
        int64_t si12 = (int64_t)sign_extend32((insn >> 10) & 0xFFFU, 12);
        uint64_t addr = ctx->regs[rj] + (uint64_t)si12;
        if (op10 == 0x0ABU) return STEP_OK; /* PRELD */
        if (op10 >= 0x0ACU) { /* FLD.S, FST.S, FLD.D, FST.D */
            if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
                *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
            }
            bool is_store = (op10 == 0x0ADU || op10 == 0x0AFU);
            int width = (op10 <= 0x0ADU) ? 4 : 8;
            if (!is_store) {
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, false, true, rd, seq_pc, &raw, trap_cause, trap_tval);
                if (st == STEP_OK) ctx->fregs[rd] = (width == 4) ? (raw & 0xFFFFFFFFULL) : raw;
                return st;
            } else {
                uint64_t val = (width == 4) ? (ctx->fregs[rd] & 0xFFFFFFFFULL) : ctx->fregs[rd];
                return guest_store(ctx, addr, width, val, seq_pc, trap_cause, trap_tval);
            }
        }
        bool is_store = (op10 >= 0x0A4U && op10 <= 0x0A7U);
        if (!is_store) {
            bool is_signed = (op10 <= 0x0A3U);
            uint32_t sz_idx = is_signed ? (op10 - 0x0A0U) : (op10 - 0x0A8U);
            int width = 1 << sz_idx;
            uint64_t raw = 0ULL;
            int st = guest_load(ctx, addr, width, is_signed, false, rd, seq_pc, &raw, trap_cause, trap_tval);
            if (st == STEP_OK && rd != 0U) {
                if (width == 1)      ctx->regs[rd] = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                else if (width == 2) ctx->regs[rd] = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                else if (width == 4) ctx->regs[rd] = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                else                 ctx->regs[rd] = raw;
            }
            return st;
        } else {
            int width = 1 << (op10 - 0x0A4U);
            return guest_store(ctx, addr, width, ctx->regs[rd], seq_pc, trap_cause, trap_tval);
        }
    }

    /* 4. LL/SC & LDPTR/STPTR (0x20000000..0x27FFFFFF) */
    uint32_t op8 = insn >> 24;
    if (op8 >= 0x20U && op8 <= 0x27U) {
        int64_t offs = (int64_t)sign_extend32((insn >> 10) & 0x3FFFU, 14) << 2;
        uint64_t addr = ctx->regs[rj] + (uint64_t)offs;
        int width = ((op8 & 2U) != 0U) ? 8 : 4;
        if ((addr & ((uint64_t)width - 1ULL)) != 0ULL) {
            *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
        }
        if (op8 >= 0x24U) { /* LDPTR.W, STPTR.W, LDPTR.D, STPTR.D */
            if ((op8 & 1U) == 0U) {
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, true, false, rd, seq_pc, &raw, trap_cause, trap_tval);
                if (st == STEP_OK && rd != 0U) {
                    ctx->regs[rd] = (width == 4) ? sext32_to_64((uint32_t)raw) : raw;
                }
                return st;
            } else {
                return guest_store(ctx, addr, width, ctx->regs[rd], seq_pc, trap_cause, trap_tval);
            }
        }
        /* LL.W (0x20), SC.W (0x21), LL.D (0x22), SC.D (0x23) */
        uint64_t pa = 0ULL;
        if (!aerovm_la64_mmu_translate(ctx, addr, (op8 & 1U) ? RV_ACC_STORE : RV_ACC_LOAD, &pa, NULL, trap_cause, trap_tval)) {
            return STEP_TRAP;
        }
        uint64_t off = 0ULL;
        if (!ram_gpa_to_offset_m(ctx->machine, pa, (uint64_t)width, &off)) {
            *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP;
        }
        if ((op8 & 1U) == 0U) { /* LL.W / LL.D */
            uint64_t val = (width == 4) ? sext32_to_64(ram_read_u32_off(ctx, off)) : ram_read_u64_off(ctx, off);
            arm_reservation_ex(ctx, pa, val, width == 8);
            if (rd != 0U) ctx->regs[rd] = val;
            return STEP_OK;
        } else { /* SC.W / SC.D (LA64 writes 1 on success, 0 on failure into rd!) */
            bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
            set_reservation_valid(ctx, 0);
            uint64_t store_val = ctx->regs[rd];
            if (ok) {
                if (ctx->machine->num_harts > 1U) {
                    uint8_t *page = ram_get_or_alloc_page_m(ctx->machine, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                    if (page == NULL) { ok = false; }
                    else if (width == 4) {
                        uint32_t exp32 = (uint32_t)ctx->lr_res_val;
                        ok = __atomic_compare_exchange_n((uint32_t *)(page + (off & RV_RAM_PAGE_MASK)), &exp32,
                                                         (uint32_t)store_val, false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    } else {
                        uint64_t exp64 = ctx->lr_res_val;
                        ok = __atomic_compare_exchange_n((uint64_t *)(page + (off & RV_RAM_PAGE_MASK)), &exp64,
                                                         store_val, false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    }
                    if (ok) {
                        invalidate_reservation(ctx, pa, (uint64_t)width);
                        rv64_jit_smc_write_range(ctx, off, (uint32_t)width);
                    }
                } else {
                    if (width == 4) ram_write_u32_off(ctx, off, (uint32_t)store_val);
                    else            ram_write_u64_off(ctx, off, store_val);
                }
            }
            if (rd != 0U) ctx->regs[rd] = ok ? 1ULL : 0ULL;
            return STEP_OK;
        }
    }

    /* 5. Indexed Loads/Stores, Atomics (AM* / AMCAS*) & Barriers (0x38000000..0x387FFFFF) */
    if (op6 == 0x0EU) {
        uint32_t hi17 = insn >> 15;
        if (hi17 == 0x70E4U || hi17 == 0x70E5U) { /* DBAR / IBAR */
            return STEP_OK;
        }
        /* Indexed LDX / STX / FLDX / FSTX (0x38000000..0x383FFFFF, step 0x40000 -> hi17 & ~7) */
        if ((insn & 0xFFC00000U) == 0x38000000U && (hi17 & 7U) == 0U) {
            uint32_t idx_op = (insn >> 18) & 0xFU;
            uint64_t addr = ctx->regs[rj] + ctx->regs[rk];
            if (idx_op == 0xBU) return STEP_OK; /* PRELDX */
            if (idx_op >= 0xCU) { /* FLDX.S, FLDX.D, FSTX.S, FSTX.D */
                if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
                    *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
                }
                bool is_st = (idx_op >= 0xEU);
                int width = ((idx_op & 1U) != 0U) ? 8 : 4;
                if (!is_st) {
                    uint64_t raw = 0ULL;
                    int st = guest_load(ctx, addr, width, false, true, rd, seq_pc, &raw, trap_cause, trap_tval);
                    if (st == STEP_OK) ctx->fregs[rd] = (width == 4) ? (raw & 0xFFFFFFFFULL) : raw;
                    return st;
                } else {
                    uint64_t val = (width == 4) ? (ctx->fregs[rd] & 0xFFFFFFFFULL) : ctx->fregs[rd];
                    return guest_store(ctx, addr, width, val, seq_pc, trap_cause, trap_tval);
                }
            }
            bool is_st = (idx_op >= 4U && idx_op <= 7U);
            if (!is_st) {
                bool is_signed = (idx_op <= 3U);
                int width = 1 << (is_signed ? idx_op : (idx_op - 8U));
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, is_signed, false, rd, seq_pc, &raw, trap_cause, trap_tval);
                if (st == STEP_OK && rd != 0U) {
                    if (width == 1)      ctx->regs[rd] = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                    else if (width == 2) ctx->regs[rd] = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                    else if (width == 4) ctx->regs[rd] = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                    else                 ctx->regs[rd] = raw;
                }
                return st;
            } else {
                int width = 1 << (idx_op - 4U);
                return guest_store(ctx, addr, width, ctx->regs[rd], seq_pc, trap_cause, trap_tval);
            }
        }
        /* LA64 v1.10 LLACQ.{W,D} & SCREL.{W,D} (op22 = 0x0E15E0..0x0E15E3) */
        uint32_t op22_at = insn >> 10;
        if (op22_at >= 0x0E15E0U && op22_at <= 0x0E15E3U) {
            int width = ((op22_at & 2U) != 0U) ? 8 : 4;
            bool is_sc_op = ((op22_at & 1U) != 0U);
            uint64_t addr = ctx->regs[rj];
            if ((addr & ((uint64_t)width - 1ULL)) != 0ULL) {
                *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t pa = 0ULL;
            if (!aerovm_la64_mmu_translate(ctx, addr, is_sc_op ? RV_ACC_STORE : RV_ACC_LOAD, &pa, NULL, trap_cause, trap_tval)) {
                return STEP_TRAP;
            }
            uint64_t off = 0ULL;
            if (!ram_gpa_to_offset_m(ctx->machine, pa, (uint64_t)width, &off)) {
                *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP;
            }
            if (!is_sc_op) { /* LLACQ.W / LLACQ.D */
                __atomic_thread_fence(__ATOMIC_ACQUIRE);
                uint64_t val = (width == 4) ? sext32_to_64(ram_read_u32_off(ctx, off)) : ram_read_u64_off(ctx, off);
                arm_reservation_ex(ctx, pa, val, width == 8);
                if (rd != 0U) ctx->regs[rd] = val;
                return STEP_OK;
            } else { /* SCREL.W / SCREL.D */
                __atomic_thread_fence(__ATOMIC_RELEASE);
                bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
                set_reservation_valid(ctx, 0);
                uint64_t store_val = ctx->regs[rd];
                if (ok) {
                    if (ctx->machine->num_harts > 1U) {
                        uint8_t *page = ram_get_or_alloc_page_m(ctx->machine, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                        if (page == NULL) { ok = false; }
                        else if (width == 4) {
                            uint32_t exp32 = (uint32_t)ctx->lr_res_val;
                            ok = __atomic_compare_exchange_n((uint32_t *)(page + (off & RV_RAM_PAGE_MASK)), &exp32,
                                                             (uint32_t)store_val, false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                        } else {
                            uint64_t exp64 = ctx->lr_res_val;
                            ok = __atomic_compare_exchange_n((uint64_t *)(page + (off & RV_RAM_PAGE_MASK)), &exp64,
                                                             store_val, false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                        }
                        if (ok) {
                            invalidate_reservation(ctx, pa, (uint64_t)width);
                            rv64_jit_smc_write_range(ctx, off, (uint32_t)width);
                        }
                    } else {
                        if (width == 4) ram_write_u32_off(ctx, off, (uint32_t)store_val);
                        else            ram_write_u64_off(ctx, off, store_val);
                    }
                }
                if (rd != 0U) ctx->regs[rd] = ok ? 1ULL : 0ULL;
                return STEP_OK;
            }
        }
        /* LA64 v1.10 SC.Q rd, rk, rj (hi17 = 0x70AE: 16-byte atomic quadword store-conditional) */
        if (hi17 == 0x70AEU) {
            uint64_t addr = ctx->regs[rj];
            if ((addr & 0xFULL) != 0ULL) {
                *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t pa = 0ULL;
            if (!aerovm_la64_mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
                return STEP_TRAP;
            }
            uint64_t off = 0ULL;
            if (!ram_gpa_to_offset_m(ctx->machine, pa, 16ULL, &off)) {
                *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t val_lo = ctx->regs[rd];
            uint64_t val_hi = ctx->regs[rk];
            uint64_t exp_lo = ctx->lr_res_val;
            uint64_t exp_hi = ctx->la64.scq_val_hi;
            bool ok = (ctx->res_valid != 0) && (ctx->la64.scq_valid != 0U) && (ctx->res_addr == pa);
            set_reservation_valid(ctx, 0);
            if (ok) {
                aerovm_vm_core_t *m = ctx->machine;
                uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                if (page == NULL) {
                    ok = false;
                } else {
                    while (__atomic_exchange_n(&m->smp_res_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
                    uint64_t *p64 = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
                    uint64_t cur_lo = __atomic_load_n(&p64[0], __ATOMIC_SEQ_CST);
                    uint64_t cur_hi = __atomic_load_n(&p64[1], __ATOMIC_SEQ_CST);
                    if (cur_lo == exp_lo && cur_hi == exp_hi) {
                        __atomic_store_n(&p64[0], val_lo, __ATOMIC_SEQ_CST);
                        __atomic_store_n(&p64[1], val_hi, __ATOMIC_SEQ_CST);
                    } else {
                        ok = false;
                    }
                    __atomic_store_n(&m->smp_res_lock, 0U, __ATOMIC_RELEASE);
                    if (ok) {
                        invalidate_reservation(ctx, pa, 16ULL);
                        rv64_jit_smc_write_range(ctx, off, 16U);
                    }
                }
            }
            if (rd != 0U) ctx->regs[rd] = ok ? 1ULL : 0ULL;
            return STEP_OK;
        }
        /* AMCAS[_DB].{B,H,W,D} (hi17 = 0x70B0..0x70B7) */
        if (hi17 >= 0x70B0U && hi17 <= 0x70B7U) {
            int width = 1 << (hi17 & 3U);
            uint64_t addr = ctx->regs[rj];
            if ((addr & ((uint64_t)width - 1ULL)) != 0ULL) {
                *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t pa = 0ULL;
            if (!aerovm_la64_mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) return STEP_TRAP;
            uint64_t off = 0ULL;
            if (!ram_gpa_to_offset_m(ctx->machine, pa, (uint64_t)width, &off)) { *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP; }
            uint8_t *page = ram_get_or_alloc_page_m(ctx->machine, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
            if (page == NULL) { *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP; }
            uint8_t *ptr = page + (off & RV_RAM_PAGE_MASK);
            uint64_t old_val = 0ULL, cmp_val = ctx->regs[rd], new_val = ctx->regs[rk];
            if (width == 1) {
                uint8_t e = (uint8_t)cmp_val;
                __atomic_compare_exchange_n(ptr, &e, (uint8_t)new_val, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                old_val = (uint64_t)(int64_t)(int8_t)e;
            } else if (width == 2) {
                uint16_t e = (uint16_t)cmp_val;
                __atomic_compare_exchange_n((uint16_t *)ptr, &e, (uint16_t)new_val, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                old_val = (uint64_t)(int64_t)(int16_t)e;
            } else if (width == 4) {
                uint32_t e = (uint32_t)cmp_val;
                __atomic_compare_exchange_n((uint32_t *)ptr, &e, (uint32_t)new_val, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                old_val = sext32_to_64(e);
            } else {
                uint64_t e = cmp_val;
                __atomic_compare_exchange_n((uint64_t *)ptr, &e, new_val, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
                old_val = e;
            }
            invalidate_reservation(ctx, pa, (uint64_t)width);
            rv64_jit_smc_write_range(ctx, off, (uint32_t)width);
            if (rd != 0U) ctx->regs[rd] = old_val;
            return STEP_OK;
        }
        /* AMSWAP..AMMIN[_DB].{W,D,WU,DU} (hi17 = 0x70C0..0x70E3) */
        if (hi17 >= 0x70C0U && hi17 <= 0x70E3U) {
            if (rd != 0U && (rd == rj || rd == rk)) {
                *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
            }
            uint32_t kind = hi17 - 0x70C0U;
            if (kind >= 18U) kind -= 18U;
            bool is_d = (kind & 1U) != 0U;
            uint32_t fn = kind >> 1; /* 0=swap,1=add,2=and,3=or,4=xor,5=max,6=min,7=maxu,8=minu */
            int width = is_d ? 8 : 4;
            uint64_t addr = ctx->regs[rj];
            if ((addr & ((uint64_t)width - 1ULL)) != 0ULL) {
                *trap_cause = LA64_EXCCODE_ALE; *trap_tval = addr; return STEP_TRAP;
            }
            uint64_t pa = 0ULL;
            if (!aerovm_la64_mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) return STEP_TRAP;
            uint64_t off = 0ULL;
            if (!ram_gpa_to_offset_m(ctx->machine, pa, (uint64_t)width, &off)) { *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP; }
            uint8_t *page = ram_get_or_alloc_page_m(ctx->machine, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
            if (page == NULL) { *trap_cause = LA64_CAUSE_ADEM; *trap_tval = addr; return STEP_TRAP; }
            uint64_t src = ctx->regs[rk];
            uint64_t old_out = 0ULL;
            if (!is_d) {
                uint32_t *ptr = (uint32_t *)(page + (off & RV_RAM_PAGE_MASK));
                uint32_t s32 = (uint32_t)src, old32 = __atomic_load_n(ptr, __ATOMIC_RELAXED);
                for (;;) {
                    uint32_t nw = old32;
                    switch (fn) {
                        case 0U: nw = s32; break;
                        case 1U: nw = old32 + s32; break;
                        case 2U: nw = old32 & s32; break;
                        case 3U: nw = old32 | s32; break;
                        case 4U: nw = old32 ^ s32; break;
                        case 5U: nw = ((int32_t)old32 > (int32_t)s32) ? old32 : s32; break;
                        case 6U: nw = ((int32_t)old32 < (int32_t)s32) ? old32 : s32; break;
                        case 7U: nw = (old32 > s32) ? old32 : s32; break;
                        case 8U: nw = (old32 < s32) ? old32 : s32; break;
                        default: break;
                    }
                    if (__atomic_compare_exchange_n(ptr, &old32, nw, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) break;
                }
                old_out = sext32_to_64(old32);
            } else {
                uint64_t *ptr = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
                uint64_t old64 = __atomic_load_n(ptr, __ATOMIC_RELAXED);
                for (;;) {
                    uint64_t nw = old64;
                    switch (fn) {
                        case 0U: nw = src; break;
                        case 1U: nw = old64 + src; break;
                        case 2U: nw = old64 & src; break;
                        case 3U: nw = old64 | src; break;
                        case 4U: nw = old64 ^ src; break;
                        case 5U: nw = ((int64_t)old64 > (int64_t)src) ? old64 : src; break;
                        case 6U: nw = ((int64_t)old64 < (int64_t)src) ? old64 : src; break;
                        case 7U: nw = (old64 > src) ? old64 : src; break;
                        case 8U: nw = (old64 < src) ? old64 : src; break;
                        default: break;
                    }
                    if (__atomic_compare_exchange_n(ptr, &old64, nw, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) break;
                }
                old_out = old64;
            }
            invalidate_reservation(ctx, pa, (uint64_t)width);
            rv64_jit_smc_write_range(ctx, off, (uint32_t)width);
            if (rd != 0U) ctx->regs[rd] = old_out;
            return STEP_OK;
        }
    }

    /* 6. 12-bit Immediate ALU Group (0x02000000..0x03FFFFFF) */
    if (op10 >= 0x008U && op10 <= 0x00FU) {
        uint32_t raw12 = (insn >> 10) & 0xFFFU;
        int64_t si12 = (int64_t)sign_extend32(raw12, 12);
        uint64_t src = ctx->regs[rj], res = 0ULL;
        switch (op10) {
            case 0x008U: res = ((int64_t)src < si12) ? 1ULL : 0ULL; break;          /* SLTI */
            case 0x009U: res = (src < (uint64_t)si12) ? 1ULL : 0ULL; break;         /* SLTUI */
            case 0x00AU: res = sext32_to_64((uint32_t)src + (uint32_t)si12); break; /* ADDI.W */
            case 0x00BU: res = src + (uint64_t)si12; break;                         /* ADDI.D */
            case 0x00CU: res = (src & 0x000FFFFFFFFFFFFFULL) | ((uint64_t)raw12 << 52); break; /* LU52I.D */
            case 0x00DU: res = src & (uint64_t)raw12; break;                        /* ANDI (zero-ext!) */
            case 0x00EU: res = src | (uint64_t)raw12; break;                        /* ORI  (zero-ext!) */
            case 0x00FU: res = src ^ (uint64_t)raw12; break;                        /* XORI (zero-ext!) */
            default: break;
        }
        if (rd != 0U) ctx->regs[rd] = res;
        return STEP_OK;
    }

    /* 7. Privileged CSR / IOCSR / TLB / ERTN / IDLE Group (0x04000000..0x064FFFFF) */
    if (op6 == 0x01U) {
        if (la64_cur_plv(ctx) != LA64_PLV0) {
            /* CACOP hit-invalidate (code[4:3]==2) is permitted in PLV3 */
            if (op10 == 0x018U && ((rd >> 3) & 3U) == 2U) return STEP_OK;
            *trap_cause = LA64_EXCCODE_IPE; *trap_tval = insn; return STEP_TRAP;
        }
        if (op8 == 0x04U) { /* CSRRD / CSRWR / CSRXCHG */
            uint32_t csr = (insn >> 10) & 0x3FFFU;
            uint64_t old_val = aerovm_la64_csr_read(ctx, csr);
            if (rj == 1U) { /* CSRWR */
                aerovm_la64_csr_write(ctx, csr, ctx->regs[rd]);
            } else if (rj >= 2U) { /* CSRXCHG */
                uint64_t mask = ctx->regs[rj];
                uint64_t nw = (old_val & ~mask) | (ctx->regs[rd] & mask);
                aerovm_la64_csr_write(ctx, csr, nw);
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            return STEP_OK;
        }
        if (op10 == 0x018U) return STEP_OK; /* CACOP */
        if ((insn >> 18) == 0x0190U) { /* LDDIR rd, rj, level */
            uint32_t level = (insn >> 10) & 0xFFU;
            uint64_t base = ctx->regs[rj];
            if ((base & LA64_TLBELO_HUGE) != 0ULL || level > 4U) {
                if (rd != 0U) ctx->regs[rd] = base;
                return STEP_OK;
            }
            uint64_t badv = ctx->la64.in_tlbr ? ctx->la64.tlbrbadv : ctx->la64.badv;
            uint64_t pwcl = ctx->la64.pwcl, pwch = ctx->la64.pwch;
            uint32_t db = 0U, dw = 0U;
            if (level == 1U)      { db = (uint32_t)((pwcl >> 10) & 0x1FU); dw = (uint32_t)((pwcl >> 15) & 0x1FU); }
            else if (level == 2U) { db = (uint32_t)((pwcl >> 20) & 0x1FU); dw = (uint32_t)((pwcl >> 25) & 0x1FU); }
            else if (level == 3U) { db = (uint32_t)(pwch & 0x3FU);         dw = (uint32_t)((pwch >> 6) & 0x3FU); }
            else if (level == 4U) { db = (uint32_t)((pwch >> 12) & 0x3FU); dw = (uint32_t)((pwch >> 18) & 0x3FU); }
            if (dw == 0U && (level == 1U || level == 2U)) { db = (level == 1U) ? 21U : 30U; dw = 9U; }
            uint64_t idx = (dw > 0U) ? ((badv >> db) & ((1ULL << dw) - 1ULL)) : 0ULL;
            uint64_t val = 0ULL;
            (void)la64_read_phys_u64(ctx, (base & ~0xFFFULL) + (idx << 3), &val);
            if ((val & LA64_TLBELO_HUGE) != 0ULL && db >= 13U && ctx->la64.in_tlbr != 0U) {
                uint8_t hps = (uint8_t)(db - 1U);
                uint64_t pair_mask = ~((1ULL << db) - 1ULL) & LA64_PHYS_MASK;
                ctx->la64.tlbrehi = (badv & pair_mask) | (uint64_t)hps;
            }
            if (rd != 0U) ctx->regs[rd] = val;
            return STEP_OK;
        }
        if ((insn >> 18) == 0x0191U) { /* LDPTE rj, seq */
            uint32_t seq = (insn >> 10) & 0xFFU;
            uint64_t base = ctx->regs[rj];
            uint64_t badv = ctx->la64.in_tlbr ? ctx->la64.tlbrbadv : ctx->la64.badv;
            if ((base & LA64_TLBELO_HUGE) != 0ULL) {
                uint8_t hps = ctx->la64.in_tlbr
                    ? (uint8_t)(ctx->la64.tlbrehi & 0x3FULL)
                    : (uint8_t)((ctx->la64.tlbidx >> LA64_TLBIDX_PS_SHIFT) & 0x3FULL);
                if (hps < 12U) hps = 20U;
                uint64_t lo = base & ~(LA64_TLBELO_HUGE | LA64_TLBELO_HGLOBAL);
                if ((base & LA64_TLBELO_HGLOBAL) != 0ULL) lo |= LA64_TLBELO_G;
                uint64_t pair_ppn_mask = ~((1ULL << (hps + 1U)) - 1ULL) & LA64_TLBELO_PPN_MASK;
                lo = (lo & ~LA64_TLBELO_PPN_MASK) | (lo & pair_ppn_mask);
                if ((seq & 1U) != 0U) lo += (1ULL << hps);
                if (seq == 0U) ctx->la64.tlbrelo0 = lo;
                else           ctx->la64.tlbrelo1 = lo;
            } else {
                uint32_t ptbase = (uint32_t)(ctx->la64.pwcl & 0x1FU);
                uint32_t ptwidth = (uint32_t)((ctx->la64.pwcl >> 5) & 0x1FU);
                if (ptwidth == 0U) { ptbase = 12U; ptwidth = 9U; }
                uint64_t idx = ((badv >> ptbase) & ((1ULL << ptwidth) - 1ULL) & ~1ULL) | (seq & 1ULL);
                uint64_t pte = 0ULL;
                (void)la64_read_phys_u64(ctx, (base & ~0xFFFULL) + (idx << 3), &pte);
                if (seq == 0U) ctx->la64.tlbrelo0 = pte;
                else           ctx->la64.tlbrelo1 = pte;
            }
            return STEP_OK;
        }
        uint32_t op22 = insn >> 10;
        if (op22 >= 0x19200U && op22 <= 0x19203U) { /* IOCSRRD.{B,H,W,D} */
            int w = 1 << (op22 - 0x19200U);
            uint64_t v = la64_iocsr_read(ctx, (uint32_t)ctx->regs[rj], w);
            if (rd != 0U) ctx->regs[rd] = v;
            return STEP_OK;
        }
        if (op22 >= 0x19204U && op22 <= 0x19207U) { /* IOCSRWR.{B,H,W,D} */
            int w = 1 << (op22 - 0x19204U);
            la64_iocsr_write(ctx, (uint32_t)ctx->regs[rj], ctx->regs[rd], w);
            return STEP_OK;
        }
        if (insn == 0x06482000U || insn == 0x06482400U) { /* TLBCLR / TLBFLUSH */
            uint16_t cur_asid = (uint16_t)(ctx->la64.asid & 0x3FFU);
            uint32_t arch_idx = (uint32_t)(ctx->la64.tlbidx & LA64_TLBIDX_IDX_MASK);
            if (insn == 0x06482000U && arch_idx < LA64_STLB_ENTRIES) {
                uint32_t set = arch_idx & (LA64_STLB_SETS - 1U);
                for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                    uint32_t sl = (set << 3) | w;
                    if (!ctx->la64.tlb[sl].g && ctx->la64.tlb[sl].asid == cur_asid) {
                        la64_tlb_clear_entry_slot(ctx, sl);
                    }
                }
            } else if (insn == 0x06482400U && arch_idx < LA64_STLB_ENTRIES) {
                uint32_t set = arch_idx & (LA64_STLB_SETS - 1U);
                for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                    la64_tlb_clear_entry_slot(ctx, (set << 3) | w);
                }
            } else {
                uint64_t mm = ctx->la64.mtlb_valid_mask;
                while (mm != 0ULL) {
                    uint32_t k = (uint32_t)__builtin_ctzll(mm);
                    mm &= mm - 1ULL;
                    uint32_t sl = LA64_STLB_ENTRIES + k;
                    if (insn == 0x06482400U || (!ctx->la64.tlb[sl].g && ctx->la64.tlb[sl].asid == cur_asid)) {
                        la64_tlb_clear_entry_slot(ctx, sl);
                    }
                }
            }
            tlb_flush(ctx);
            rv64_jit_invalidate_va_cache(ctx);
            return STEP_OK;
        }
        if (insn == 0x06482800U) { /* TLBSRCH */
            int hit_slot = la64_tlb_lookup_slot(ctx, ctx->la64.tlbehi, (uint16_t)(ctx->la64.asid & 0x3FFU));
            if (hit_slot >= 0) {
                uint32_t arch_idx = la64_tlb_slot_to_arch((uint32_t)hit_slot);
                ctx->la64.tlbidx = (ctx->la64.tlbidx & LA64_TLBIDX_PS_MASK) | (uint64_t)arch_idx;
            } else {
                ctx->la64.tlbidx |= LA64_TLBIDX_NE;
            }
            return STEP_OK;
        }
        if (insn == 0x06482C00U) { /* TLBRD */
            uint32_t arch_idx = (uint32_t)(ctx->la64.tlbidx & LA64_TLBIDX_IDX_MASK);
            if (arch_idx < LA64_TLB_ENTRIES) {
                const la64_tlb_entry_t *ent = &ctx->la64.tlb[la64_tlb_arch_to_slot(arch_idx)];
                if (ent->e) {
                    ctx->la64.tlbehi = ent->vppn;
                    ctx->la64.tlbelo0 = ent->lo[0] | (ent->g ? LA64_TLBELO_G : 0ULL);
                    ctx->la64.tlbelo1 = ent->lo[1] | (ent->g ? LA64_TLBELO_G : 0ULL);
                    ctx->la64.tlbidx = (uint64_t)arch_idx | ((uint64_t)ent->ps << LA64_TLBIDX_PS_SHIFT);
                    ctx->la64.asid = (ctx->la64.asid & ~0x3FFULL) | ent->asid;
                    return STEP_OK;
                }
            }
            ctx->la64.tlbidx = (uint64_t)arch_idx | LA64_TLBIDX_NE;
            ctx->la64.tlbehi = 0ULL;
            ctx->la64.tlbelo0 = 0ULL;
            ctx->la64.tlbelo1 = 0ULL;
            return STEP_OK;
        }
        if (insn == 0x06483000U || insn == 0x06483400U) { /* TLBWR / TLBFILL */
            bool in_refill = ctx->la64.in_tlbr != 0U;
            uint64_t ehi = in_refill ? (ctx->la64.tlbrehi & ~0x1FFFULL) : ctx->la64.tlbehi;
            uint8_t ps   = in_refill ? (uint8_t)(ctx->la64.tlbrehi & 0x3FULL)
                                     : (uint8_t)((ctx->la64.tlbidx >> LA64_TLBIDX_PS_SHIFT) & 0x3FULL);
            if (ps == 0U) ps = la64_eff_stlb_ps(ctx);
            uint16_t cur_asid = (uint16_t)(ctx->la64.asid & 0x3FFU);
            uint32_t arch_idx = (insn == 0x06483000U)
                ? (uint32_t)(ctx->la64.tlbidx & LA64_TLBIDX_IDX_MASK)
                : la64_tlb_choose_fill_arch_idx(ctx, ehi, ps);
            if (arch_idx >= LA64_TLB_ENTRIES) {
                arch_idx = LA64_STLB_ENTRIES + (arch_idx & (LA64_MTLB_ENTRIES - 1U));
            }
            uint32_t slot = la64_tlb_arch_to_slot(arch_idx);
            bool replaced_valid = (ctx->la64.tlb[slot].e != 0U) ||
                                  (la64_tlb_lookup_slot(ctx, ehi, cur_asid) >= 0);
            uint64_t lo0 = in_refill ? ctx->la64.tlbrelo0 : ctx->la64.tlbelo0;
            uint64_t lo1 = in_refill ? ctx->la64.tlbrelo1 : ctx->la64.tlbelo1;
            bool e = in_refill ? true : ((ctx->la64.tlbidx & LA64_TLBIDX_NE) == 0ULL);
            la64_tlb_install_entry(ctx, arch_idx, ehi, ps, cur_asid, lo0, lo1, e);
            if (replaced_valid) {
                tlb_flush(ctx);
                rv64_jit_invalidate_va_cache(ctx);
            }
            return STEP_OK;
        }
        if (insn == 0x06483800U) { /* ERTN */
            bool was_tlbr = (ctx->la64.in_tlbr != 0U);
            if (was_tlbr) {
                uint64_t p = ctx->la64.tlbrprmd;
                ctx->la64.crmd = (ctx->la64.crmd & ~(LA64_CRMD_PLV_MASK | LA64_CRMD_IE | LA64_CRMD_DA | LA64_CRMD_WE)) |
                                 (p & LA64_PRMD_PPLV_MASK) |
                                 ((p & LA64_PRMD_PIE) ? LA64_CRMD_IE : 0ULL) |
                                 ((p & LA64_PRMD_PWE) ? LA64_CRMD_WE : 0ULL) |
                                 LA64_CRMD_PG;
                ctx->la64.in_tlbr = 0U;
                *io_next_pc = ctx->la64.tlbrera & ~3ULL;
            } else {
                uint64_t p = ctx->la64.prmd;
                ctx->la64.crmd = (ctx->la64.crmd & ~(LA64_CRMD_PLV_MASK | LA64_CRMD_IE | LA64_CRMD_WE)) |
                                 (p & LA64_PRMD_PPLV_MASK) |
                                 ((p & LA64_PRMD_PIE) ? LA64_CRMD_IE : 0ULL) |
                                 ((p & LA64_PRMD_PWE) ? LA64_CRMD_WE : 0ULL);
                if ((ctx->la64.llbctl & 4ULL) != 0ULL) ctx->la64.llbctl &= ~4ULL;
                else set_reservation_valid(ctx, 0);
                *io_next_pc = ctx->la64.era & ~3ULL;
            }
            la64_sync_priv_mirror(ctx);
            rv64_softmmu_sync_active(ctx);
            if (was_tlbr) {
                rv64_jit_on_satp_change(ctx);
            }
            return STEP_OK;
        }
        if ((insn >> 15) == 0x00C91U) { /* IDLE */
            return STEP_WFI;
        }
        if ((insn >> 15) == 0x00C93U) { /* INVTLB op, rj(asid), rk(va) */
            uint32_t inv_op = rd;
            if (inv_op > 6U) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint16_t asid = (uint16_t)(ctx->regs[rj] & 0x3FFULL);
            uint64_t raw_va = ctx->regs[rk];
            uint64_t va = raw_va & LA64_PHYS_MASK;
            uint32_t max_killed_ps = la64_eff_stlb_ps(ctx);
            uint32_t ptbase = (uint32_t)(ctx->la64.pwcl & 0x1FU);
            if (ptbase > max_killed_ps) max_killed_ps = ptbase;
            if ((inv_op == 5U || inv_op == 6U) && RV_LIKELY(ctx->la64.stlb_noncanon_count == 0U)) {
                uint8_t stlb_ps = la64_eff_stlb_ps(ctx);
                uint32_t set = (uint32_t)((va >> (stlb_ps + 1U)) & (LA64_STLB_SETS - 1U));
                if (((ctx->la64.stlb_set_valid[set >> 6] >> (set & 63U)) & 1ULL) != 0ULL) {
                    uint32_t base = set << 3;
                    for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                        const la64_tlb_entry_t *ent = &ctx->la64.tlb[base + w];
                        if (!ent->e) continue;
                        uint64_t pm = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
                        bool match = ((va & pm) == ent->vppn);
                        bool kill = (inv_op == 5U) ? (ent->g == 0U && ent->asid == asid && match)
                                                   : ((ent->g != 0U || ent->asid == asid) && match);
                        if (kill) { if (ent->ps > max_killed_ps) max_killed_ps = ent->ps; la64_tlb_clear_entry_slot(ctx, base + w); }
                    }
                }
            } else {
                for (uint32_t word = 0U; word < 4U; ++word) {
                    uint64_t sm = ctx->la64.stlb_set_valid[word];
                    while (sm != 0ULL) {
                        uint32_t b = (uint32_t)__builtin_ctzll(sm);
                        sm &= sm - 1ULL;
                        uint32_t base = ((word << 6) | b) << 3;
                        for (uint32_t w = 0U; w < LA64_STLB_WAYS; ++w) {
                            const la64_tlb_entry_t *ent = &ctx->la64.tlb[base + w];
                            if (!ent->e) continue;
                            uint64_t pm = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
                            bool va_match = ((va & pm) == ent->vppn);
                            bool kill = false;
                            switch (inv_op) {
                                case 0U: case 1U: kill = true; break;
                                case 2U: kill = (ent->g != 0U); break;
                                case 3U: kill = (ent->g == 0U); break;
                                case 4U: kill = (ent->g == 0U && ent->asid == asid); break;
                                case 5U: kill = (ent->g == 0U && ent->asid == asid && va_match); break;
                                case 6U: kill = ((ent->g != 0U || ent->asid == asid) && va_match); break;
                                default: break;
                            }
                            if (kill) { if (ent->ps > max_killed_ps) max_killed_ps = ent->ps; la64_tlb_clear_entry_slot(ctx, base + w); }
                        }
                    }
                }
            }
            uint64_t mm = ctx->la64.mtlb_valid_mask;
            while (mm != 0ULL) {
                uint32_t k = (uint32_t)__builtin_ctzll(mm);
                mm &= mm - 1ULL;
                uint32_t sl = LA64_STLB_ENTRIES + k;
                const la64_tlb_entry_t *ent = &ctx->la64.tlb[sl];
                if (!ent->e) continue;
                uint64_t pm = ~((1ULL << (ent->ps + 1U)) - 1ULL) & LA64_PHYS_MASK;
                bool va_match = ((va & pm) == ent->vppn);
                bool kill = false;
                switch (inv_op) {
                    case 0U: case 1U: kill = true; break;
                    case 2U: kill = (ent->g != 0U); break;
                    case 3U: kill = (ent->g == 0U); break;
                    case 4U: kill = (ent->g == 0U && ent->asid == asid); break;
                    case 5U: kill = (ent->g == 0U && ent->asid == asid && va_match); break;
                    case 6U: kill = ((ent->g != 0U || ent->asid == asid) && va_match); break;
                    default: break;
                }
                if (kill) { if (ent->ps > max_killed_ps) max_killed_ps = ent->ps; la64_tlb_clear_entry_slot(ctx, sl); }
            }
            if (inv_op == 4U) {
                rv64_tlb_flush_asid(ctx, (uint64_t)asid);
                rv64_jit_invalidate_va_asid(ctx, (uint64_t)asid);
            } else if ((inv_op == 5U || inv_op == 6U) && max_killed_ps <= 14U) {
                uint64_t pair_bytes = 1ULL << (max_killed_ps + 1U);
                uint64_t canon_va = (uint64_t)(((int64_t)(va << 16)) >> 16);
                uint64_t base_va = canon_va & ~(pair_bytes - 1ULL);
                bool flushed_all = false;
                for (uint64_t off = 0ULL; off < pair_bytes; off += 0x1000ULL) {
                    bool all = (inv_op == 5U)
                        ? rv64_tlb_flush_va_asid(ctx, base_va + off, (uint64_t)asid)
                        : rv64_tlb_flush_va(ctx, base_va + off);
                    if (all) {
                        flushed_all = true;
                        break;
                    }
                    rv64_jit_invalidate_va_page(ctx, base_va + off);
                }
                if (flushed_all) {
                    rv64_jit_invalidate_va_cache(ctx);
                }
            } else {
                if (inv_op == 0U || inv_op == 1U || inv_op == 3U) {
                    ctx->la64.has_nonglobal_high_tlb = 0U;
                }
                tlb_flush(ctx);
                rv64_jit_invalidate_va_cache(ctx);
            }
            return STEP_OK;
        }
    }

    /* 8. Floating-Point 4R FMA, FCMP & FSEL Group (0x08000000..0x0DFFFFFF) */
    if (op6 == 0x02U || op6 == 0x03U) {
        if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
            *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
        }
        uint32_t fa = (insn >> 15) & 0x1FU;
        if (op6 == 0x02U) { /* FMADD / FMSUB / FNMADD / FNMSUB */
            uint32_t sub = (insn >> 20) & 0xFU;
            bool is_d = (sub == 2U || sub == 6U || sub == 0xAU || sub == 0xEU);
            bool is_s = (sub == 1U || sub == 5U || sub == 9U   || sub == 0xDU);
            if (!is_d && !is_s) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint32_t kind = sub >> 2; /* 0=madd, 1=msub, 2=nmadd, 3=nmsub */
            if (is_s) {
                float vj = bits_to_f32((uint32_t)ctx->fregs[rj]);
                float vk = bits_to_f32((uint32_t)ctx->fregs[rk]);
                float va = bits_to_f32((uint32_t)ctx->fregs[fa]);
                float r = (kind == 0U) ? __builtin_fmaf(vj, vk, va) :
                          (kind == 1U) ? __builtin_fmaf(vj, vk, -va) :
                          (kind == 2U) ? -__builtin_fmaf(vj, vk, va) : -__builtin_fmaf(vj, vk, -va);
                ctx->fregs[rd] = (uint64_t)f32_to_bits(r);
            } else {
                double vj = bits_to_f64(ctx->fregs[rj]);
                double vk = bits_to_f64(ctx->fregs[rk]);
                double va = bits_to_f64(ctx->fregs[fa]);
                double r = (kind == 0U) ? __builtin_fma(vj, vk, va) :
                           (kind == 1U) ? __builtin_fma(vj, vk, -va) :
                           (kind == 2U) ? -__builtin_fma(vj, vk, va) : -__builtin_fma(vj, vk, -va);
                ctx->fregs[rd] = f64_to_bits(r);
            }
            return STEP_OK;
        }
        if ((insn >> 18) == 0x0340U) { /* FSEL fd, fj, fk, ca */
            uint32_t ca = (insn >> 15) & 7U;
            ctx->fregs[rd] = (((ctx->la64.fcc >> ca) & 1U) != 0U) ? ctx->fregs[rk] : ctx->fregs[rj];
            return STEP_OK;
        }
        if (((insn >> 20) == 0x0C1U || (insn >> 20) == 0x0C2U) && ((insn >> 3) & 3U) == 0U) { /* FCMP.cond.{S,D} */
            bool is_d = ((insn >> 20) == 0x0C2U);
            uint32_t cond = (insn >> 15) & 0x1FU;
            uint32_t cd = insn & 7U;
            bool un, eq = false, lt = false;
            if (!is_d) {
                float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
                float b = bits_to_f32((uint32_t)ctx->fregs[rk]);
                un = __builtin_isnan(a) || __builtin_isnan(b);
                if (!un) { eq = (a == b); lt = (a < b); }
            } else {
                double a = bits_to_f64(ctx->fregs[rj]);
                double b = bits_to_f64(ctx->fregs[rk]);
                un = __builtin_isnan(a) || __builtin_isnan(b);
                if (!un) { eq = (a == b); lt = (a < b); }
            }
            uint32_t ccode = cond >> 1;
            bool res = false;
            switch (ccode) {
                case 0x0U: res = false; break;            /* AF */
                case 0x1U: res = lt; break;               /* LT */
                case 0x2U: res = eq; break;               /* EQ */
                case 0x3U: res = lt || eq; break;         /* LE */
                case 0x4U: res = un; break;               /* UN */
                case 0x5U: res = un || lt; break;         /* ULT */
                case 0x6U: res = un || eq; break;         /* UEQ */
                case 0x7U: res = un || lt || eq; break;   /* ULE */
                case 0x8U: res = !un && !eq; break;       /* NE */
                case 0xAU: res = !un; break;              /* OR */
                case 0xCU: res = un || !eq; break;        /* UNE */
                default: *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
            }
            if (res) ctx->la64.fcc |= (uint8_t)(1U << cd);
            else     ctx->la64.fcc &= (uint8_t)~(1U << cd);
            return STEP_OK;
        }
    }

    /* 9. Primary Opcode 0x00 Group (2R, 3R, Imm-Shift, Bitfield & FPU 2R/3R) */
    if (op6 == 0x00U) {
        /* 9a. Bitfield Insert / Pick (0x00600000..0x00FFFFFF) */
        if ((insn >> 22) == 0x002U || (insn >> 22) == 0x003U) { /* BSTRINS.D / BSTRPICK.D */
            uint32_t msbd = (insn >> 16) & 0x3FU;
            uint32_t lsbd = (insn >> 10) & 0x3FU;
            if (msbd < lsbd) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint32_t width = msbd - lsbd + 1U;
            uint64_t fmask = (width == 64U) ? UINT64_MAX : ((1ULL << width) - 1ULL);
            if ((insn >> 22) == 0x003U) { /* BSTRPICK.D */
                if (rd != 0U) ctx->regs[rd] = (ctx->regs[rj] >> lsbd) & fmask;
            } else { /* BSTRINS.D */
                uint64_t smask = fmask << lsbd;
                if (rd != 0U) ctx->regs[rd] = (ctx->regs[rd] & ~smask) | ((ctx->regs[rj] << lsbd) & smask);
            }
            return STEP_OK;
        }
        if ((insn >> 21) == 0x003U) { /* BSTRINS.W / BSTRPICK.W */
            uint32_t msbw = (insn >> 16) & 0x1FU;
            uint32_t lsbw = (insn >> 10) & 0x1FU;
            if (msbw < lsbw) { *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP; }
            uint32_t width = msbw - lsbw + 1U;
            uint32_t fmask = (width == 32U) ? 0xFFFFFFFFU : ((1U << width) - 1U);
            if (((insn >> 15) & 1U) != 0U) { /* BSTRPICK.W */
                uint32_t v = ((uint32_t)ctx->regs[rj] >> lsbw) & fmask;
                if (rd != 0U) ctx->regs[rd] = sext32_to_64(v);
            } else { /* BSTRINS.W */
                uint32_t smask = fmask << lsbw;
                uint32_t v = ((uint32_t)ctx->regs[rd] & ~smask) | (((uint32_t)ctx->regs[rj] << lsbw) & smask);
                if (rd != 0U) ctx->regs[rd] = sext32_to_64(v);
            }
            return STEP_OK;
        }

        /* 9b. Immediate Shifts & Rotates (0x00408000..0x004FFFFF) */
        uint32_t hi16 = insn >> 16;
        uint32_t hi17 = insn >> 15;
        if (hi17 == 0x0081U) { if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)ctx->regs[rj] << rk); return STEP_OK; }
        if (hi16 == 0x0041U) { if (rd) ctx->regs[rd] = ctx->regs[rj] << ((insn >> 10) & 0x3FU); return STEP_OK; }
        if (hi17 == 0x0089U) { if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)ctx->regs[rj] >> rk); return STEP_OK; }
        if (hi16 == 0x0045U) { if (rd) ctx->regs[rd] = ctx->regs[rj] >> ((insn >> 10) & 0x3FU); return STEP_OK; }
        if (hi17 == 0x0091U) { if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)((int32_t)ctx->regs[rj] >> rk)); return STEP_OK; }
        if (hi16 == 0x0049U) { if (rd) ctx->regs[rd] = (uint64_t)((int64_t)ctx->regs[rj] >> ((insn >> 10) & 0x3FU)); return STEP_OK; }
        if (hi17 == 0x0099U) { if (rd) ctx->regs[rd] = sext32_to_64(rv_ror32((uint32_t)ctx->regs[rj], rk)); return STEP_OK; }
        if (hi16 == 0x004DU) { if (rd) ctx->regs[rd] = rv_ror64(ctx->regs[rj], (insn >> 10) & 0x3FU); return STEP_OK; }

        /* 9c. FPU 2R & 3R Arithmetic / Conversion / Move (0x01000000..0x014BFFFF) */
        if (op8 == 0x01U) {
            if ((ctx->la64.euen & LA64_EUEN_FPE) == 0ULL) {
                *trap_cause = LA64_EXCCODE_FPD; *trap_tval = insn; return STEP_TRAP;
            }
            if (hi17 >= 0x0201U && hi17 <= 0x0226U) {
                bool is_d = ((hi17 & 1U) == 0U);
                if (!is_d) {
                    float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
                    float b = bits_to_f32((uint32_t)ctx->fregs[rk]);
                    float r = 0.0f;
                    switch (hi17) {
                        case 0x0201U: r = a + b; break;
                        case 0x0205U: r = a - b; break;
                        case 0x0209U: r = a * b; break;
                        case 0x020DU: r = a / b; break;
                        case 0x0211U: r = __builtin_isnan(a) ? b : (__builtin_isnan(b) ? a : (a > b ? a : b)); break;
                        case 0x0215U: r = __builtin_isnan(a) ? b : (__builtin_isnan(b) ? a : (a < b ? a : b)); break;
                        case 0x0219U: r = (__builtin_fabsf(a) >= __builtin_fabsf(b)) ? a : b; break;
                        case 0x021DU: r = (__builtin_fabsf(a) <= __builtin_fabsf(b)) ? a : b; break;
                        case 0x0221U: r = __builtin_isnan(a) ? bits_to_f32((uint32_t)RV_CANONICAL_NAN_F) : (float)la64_scalbn_f64((double)a, (int64_t)(int32_t)(uint32_t)ctx->fregs[rk]); break; /* FSCALEB.S */
                        case 0x0225U: ctx->fregs[rd] = ((uint32_t)ctx->fregs[rj] & 0x7FFFFFFFU) | ((uint32_t)ctx->fregs[rk] & 0x80000000U); return STEP_OK;
                        default: *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = (uint64_t)f32_to_bits(r);
                } else {
                    double a = bits_to_f64(ctx->fregs[rj]);
                    double b = bits_to_f64(ctx->fregs[rk]);
                    double r = 0.0;
                    switch (hi17) {
                        case 0x0202U: r = a + b; break;
                        case 0x0206U: r = a - b; break;
                        case 0x020AU: r = a * b; break;
                        case 0x020EU: r = a / b; break;
                        case 0x0212U: r = __builtin_isnan(a) ? b : (__builtin_isnan(b) ? a : (a > b ? a : b)); break;
                        case 0x0216U: r = __builtin_isnan(a) ? b : (__builtin_isnan(b) ? a : (a < b ? a : b)); break;
                        case 0x021AU: r = (__builtin_fabs(a) >= __builtin_fabs(b)) ? a : b; break;
                        case 0x021EU: r = (__builtin_fabs(a) <= __builtin_fabs(b)) ? a : b; break;
                        case 0x0222U: r = __builtin_isnan(a) ? bits_to_f64(RV_CANONICAL_NAN_D) : la64_scalbn_f64(a, (int64_t)ctx->fregs[rk]); break; /* FSCALEB.D */
                        case 0x0226U: ctx->fregs[rd] = (ctx->fregs[rj] & 0x7FFFFFFFFFFFFFFFULL) | (ctx->fregs[rk] & 0x8000000000000000ULL); return STEP_OK;
                        default: *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = f64_to_bits(r);
                }
                return STEP_OK;
            }
            uint32_t op22 = insn >> 10;
            switch (op22) {
                case 0x04501U: ctx->fregs[rd] = (uint32_t)ctx->fregs[rj] & 0x7FFFFFFFU; return STEP_OK; /* FABS.S */
                case 0x04502U: ctx->fregs[rd] = ctx->fregs[rj] & 0x7FFFFFFFFFFFFFFFULL; return STEP_OK; /* FABS.D */
                case 0x04505U: ctx->fregs[rd] = ((uint32_t)ctx->fregs[rj]) ^ 0x80000000U; return STEP_OK; /* FNEG.S */
                case 0x04506U: ctx->fregs[rd] = ctx->fregs[rj] ^ 0x8000000000000000ULL; return STEP_OK;   /* FNEG.D */
                case 0x0450DU: ctx->fregs[rd] = la64_fclass_f32((uint32_t)ctx->fregs[rj]); return STEP_OK;
                case 0x0450EU: ctx->fregs[rd] = la64_fclass_f64(ctx->fregs[rj]); return STEP_OK;
                case 0x04511U: {
                    float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
                    ctx->fregs[rd] = (a < 0.0f) ? RV_CANONICAL_NAN_F : f32_to_bits((float)__builtin_sqrt((double)a));
                    return STEP_OK;
                }
                case 0x04512U: {
                    double a = bits_to_f64(ctx->fregs[rj]);
                    ctx->fregs[rd] = (a < 0.0) ? RV_CANONICAL_NAN_D : f64_to_bits(__builtin_sqrt(a));
                    return STEP_OK;
                }
                case 0x04515U: /* FRECIP.S */
                case 0x0451DU: /* FRECIPE.S (LA64 v1.10) */
                    ctx->fregs[rd] = (uint64_t)f32_to_bits(1.0f / bits_to_f32((uint32_t)ctx->fregs[rj]));
                    return STEP_OK;
                case 0x04516U: /* FRECIP.D */
                case 0x0451EU: /* FRECIPE.D (LA64 v1.10) */
                    ctx->fregs[rd] = f64_to_bits(1.0 / bits_to_f64(ctx->fregs[rj]));
                    return STEP_OK;
                case 0x04519U: /* FRSQRT.S */
                case 0x04521U: { /* FRSQRTE.S (LA64 v1.10) */
                    float a = bits_to_f32((uint32_t)ctx->fregs[rj]);
                    ctx->fregs[rd] = (a < 0.0f) ? RV_CANONICAL_NAN_F : (uint64_t)f32_to_bits(1.0f / (float)__builtin_sqrt((double)a));
                    return STEP_OK;
                }
                case 0x0451AU: /* FRSQRT.D */
                case 0x04522U: { /* FRSQRTE.D (LA64 v1.10) */
                    double a = bits_to_f64(ctx->fregs[rj]);
                    ctx->fregs[rd] = (a < 0.0) ? RV_CANONICAL_NAN_D : f64_to_bits(1.0 / __builtin_sqrt(a));
                    return STEP_OK;
                }
                case 0x04525U: ctx->fregs[rd] = (uint32_t)ctx->fregs[rj]; return STEP_OK; /* FMOV.S */
                case 0x04526U: ctx->fregs[rd] = ctx->fregs[rj]; return STEP_OK;           /* FMOV.D */
                case 0x04529U: ctx->fregs[rd] = (uint32_t)ctx->regs[rj]; return STEP_OK;  /* MOVGR2FR.W */
                case 0x0452AU: ctx->fregs[rd] = ctx->regs[rj]; return STEP_OK;            /* MOVGR2FR.D */
                case 0x0452BU: ctx->fregs[rd] = (ctx->fregs[rd] & 0xFFFFFFFFULL) | ((ctx->regs[rj] & 0xFFFFFFFFULL) << 32); return STEP_OK;
                case 0x0452DU: if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)ctx->fregs[rj]); return STEP_OK; /* MOVFR2GR.S */
                case 0x0452EU: if (rd) ctx->regs[rd] = ctx->fregs[rj]; return STEP_OK;                         /* MOVFR2GR.D */
                case 0x0452FU: if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)(ctx->fregs[rj] >> 32)); return STEP_OK;
                case 0x04530U: { /* MOVGR2FCSR */
                    uint32_t fcs = rd & 3U, v = (uint32_t)ctx->regs[rj];
                    if (fcs == 0U)      ctx->la64.fcsr0 = v & 0x1F1F031FU;
                    else if (fcs == 1U) ctx->la64.fcsr0 = (ctx->la64.fcsr0 & ~0x1FU) | (v & 0x1FU);
                    else if (fcs == 2U) ctx->la64.fcsr0 = (ctx->la64.fcsr0 & ~0x1F1F0000U) | (v & 0x1F1F0000U);
                    else                ctx->la64.fcsr0 = (ctx->la64.fcsr0 & ~0x300U) | (v & 0x300U);
                    return STEP_OK;
                }
                case 0x04532U: { /* MOVFCSR2GR */
                    uint32_t fcs = rj & 3U, v = ctx->la64.fcsr0;
                    if (fcs == 1U)      v &= 0x1FU;
                    else if (fcs == 2U) v &= 0x1F1F0000U;
                    else if (fcs == 3U) v &= 0x300U;
                    if (rd) ctx->regs[rd] = (uint64_t)v;
                    return STEP_OK;
                }
                case 0x04534U: /* MOVFR2CF */
                    if (ctx->fregs[rj] & 1ULL) ctx->la64.fcc |= (uint8_t)(1U << (rd & 7U));
                    else                       ctx->la64.fcc &= (uint8_t)~(1U << (rd & 7U));
                    return STEP_OK;
                case 0x04535U: /* MOVCF2FR */
                    ctx->fregs[rd] = (uint64_t)((ctx->la64.fcc >> (rj & 7U)) & 1U);
                    return STEP_OK;
                case 0x04536U: /* MOVGR2CF */
                    if (ctx->regs[rj] & 1ULL) ctx->la64.fcc |= (uint8_t)(1U << (rd & 7U));
                    else                      ctx->la64.fcc &= (uint8_t)~(1U << (rd & 7U));
                    return STEP_OK;
                case 0x04537U: /* MOVCF2GR */
                    if (rd) ctx->regs[rd] = (uint64_t)((ctx->la64.fcc >> (rj & 7U)) & 1U);
                    return STEP_OK;
                case 0x04646U: ctx->fregs[rd] = f32_to_bits((float)bits_to_f64(ctx->fregs[rj])); return STEP_OK;  /* FCVT.S.D */
                case 0x04649U: ctx->fregs[rd] = f64_to_bits((double)bits_to_f32((uint32_t)ctx->fregs[rj])); return STEP_OK; /* FCVT.D.S */
                case 0x04744U: ctx->fregs[rd] = f32_to_bits((float)(int32_t)ctx->fregs[rj]); return STEP_OK;      /* FFINT.S.W */
                case 0x04746U: ctx->fregs[rd] = f32_to_bits((float)(int64_t)ctx->fregs[rj]); return STEP_OK;      /* FFINT.S.L */
                case 0x04748U: ctx->fregs[rd] = f64_to_bits((double)(int32_t)ctx->fregs[rj]); return STEP_OK;     /* FFINT.D.W */
                case 0x0474AU: ctx->fregs[rd] = f64_to_bits((double)(int64_t)ctx->fregs[rj]); return STEP_OK;     /* FFINT.D.L */
                case 0x04509U: case 0x0450AU: { /* FLOGB.S / FLOGB.D */
                    uint64_t out_b = 0ULL;
                    if (la64_flogb_exec(ctx, op22 == 0x04509U, ctx->fregs[rj], &out_b)) {
                        *trap_cause = LA64_EXCCODE_FPE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = out_b;
                    return STEP_OK;
                }
                case 0x04681U: case 0x04682U: case 0x04689U: case 0x0468AU: /* FTINTRM.{W,L}.{S,D} */
                case 0x04691U: case 0x04692U: case 0x04699U: case 0x0469AU: /* FTINTRP.{W,L}.{S,D} */
                case 0x046A1U: case 0x046A2U: case 0x046A9U: case 0x046AAU: /* FTINTRZ.{W,L}.{S,D} */
                case 0x046B1U: case 0x046B2U: case 0x046B9U: case 0x046BAU: /* FTINTRNE.{W,L}.{S,D} */
                case 0x046C1U: case 0x046C2U: case 0x046C9U: case 0x046CAU: { /* FTINT.{W,L}.{S,D} */
                    uint32_t grp = (op22 >> 4) & 0xFU; /* 8=RM, 9=RP, A=RZ, B=RNE, C=FCSR0.RM */
                    uint32_t rm = (grp == 0x8U) ? 3U :
                                  (grp == 0x9U) ? 2U :
                                  (grp == 0xAU) ? 1U :
                                  (grp == 0xBU) ? 0U : ((ctx->la64.fcsr0 >> 8) & 3U);
                    bool is_d_in  = ((op22 & 0x3U) == 2U);
                    bool is_l_out = ((op22 & 0x8U) != 0U);
                    double dv = is_d_in ? bits_to_f64(ctx->fregs[rj])
                                        : (double)bits_to_f32((uint32_t)ctx->fregs[rj]);
                    uint64_t out_b = 0ULL;
                    if (la64_ftint_exec(ctx, dv, rm, is_l_out, &out_b)) {
                        *trap_cause = LA64_EXCCODE_FPE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = out_b;
                    return STEP_OK;
                }
                case 0x04791U: case 0x04792U: { /* FRINT.S / FRINT.D */
                    uint64_t out_b = 0ULL;
                    if (la64_frint_exec(ctx, op22 == 0x04791U, ctx->fregs[rj], &out_b)) {
                        *trap_cause = LA64_EXCCODE_FPE; *trap_tval = insn; return STEP_TRAP;
                    }
                    ctx->fregs[rd] = out_b;
                    return STEP_OK;
                }
                default: break;
            }
        }

        /* 9d. 2R Integer / Bitwise / RDTIME / CPUCFG (0x00001000..0x00006FFF) */
        if ((insn >> 15) == 0U) {
            uint32_t op22 = insn >> 10;
            uint64_t vj = ctx->regs[rj], res = 0ULL;
            switch (op22) {
                case 0x04U: res = rv_clz32(~(uint32_t)vj); break; /* CLO.W */
                case 0x05U: res = rv_clz32((uint32_t)vj); break;  /* CLZ.W */
                case 0x06U: res = rv_ctz32(~(uint32_t)vj); break; /* CTO.W */
                case 0x07U: res = rv_ctz32((uint32_t)vj); break;  /* CTZ.W */
                case 0x08U: res = rv_clz64(~vj); break;           /* CLO.D */
                case 0x09U: res = rv_clz64(vj); break;            /* CLZ.D */
                case 0x0AU: res = rv_ctz64(~vj); break;           /* CTO.D */
                case 0x0BU: res = rv_ctz64(vj); break;            /* CTZ.D */
                case 0x0CU: { /* REVB.2H */
                    uint32_t w = (uint32_t)vj;
                    uint32_t r = ((w & 0x00FF00FFU) << 8) | ((w & 0xFF00FF00U) >> 8);
                    res = sext32_to_64(r);
                    break;
                }
                case 0x0DU: /* REVB.4H */
                    res = ((vj & 0x00FF00FF00FF00FFULL) << 8) | ((vj & 0xFF00FF00FF00FF00ULL) >> 8);
                    break;
                case 0x0EU: /* REVB.2W */
                    res = ((uint64_t)__builtin_bswap32((uint32_t)vj)) |
                          ((uint64_t)__builtin_bswap32((uint32_t)(vj >> 32)) << 32);
                    break;
                case 0x0FU: res = __builtin_bswap64(vj); break; /* REVB.D */
                case 0x10U: /* REVH.2W */
                    res = (((vj & 0x0000FFFF0000FFFFULL) << 16) | ((vj & 0xFFFF0000FFFF0000ULL) >> 16));
                    break;
                case 0x11U: /* REVH.D */
                    res = ((vj & 0xFFFFULL) << 48) | (((vj >> 16) & 0xFFFFULL) << 32) |
                          (((vj >> 32) & 0xFFFFULL) << 16) | ((vj >> 48) & 0xFFFFULL);
                    break;
                case 0x12U: { /* BITREV.4B */
                    uint32_t r = ((uint32_t)la64_bitrev8((uint8_t)vj)) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 8)) << 8) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 16)) << 16) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 24)) << 24);
                    res = sext32_to_64(r);
                    break;
                }
                case 0x13U: { /* BITREV.8B */
                    uint64_t r = 0ULL;
                    for (int b = 0; b < 8; ++b) r |= (uint64_t)la64_bitrev8((uint8_t)(vj >> (b * 8))) << (b * 8);
                    res = r;
                    break;
                }
                case 0x14U: { /* BITREV.W */
                    uint32_t r = ((uint32_t)la64_bitrev8((uint8_t)vj) << 24) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 8)) << 16) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 16)) << 8) |
                                 ((uint32_t)la64_bitrev8((uint8_t)(vj >> 24)));
                    res = sext32_to_64(r);
                    break;
                }
                case 0x15U: { /* BITREV.D */
                    uint64_t r = 0ULL;
                    for (int b = 0; b < 8; ++b) r |= (uint64_t)la64_bitrev8((uint8_t)(vj >> (b * 8))) << ((7 - b) * 8);
                    res = r;
                    break;
                }
                case 0x16U: res = (uint64_t)(int64_t)(int16_t)vj; break; /* EXT.W.H */
                case 0x17U: res = (uint64_t)(int64_t)(int8_t)vj; break;  /* EXT.W.B */
                case 0x18U: case 0x19U: case 0x1AU: { /* RDTIMEL.W / RDTIMEH.W / RDTIME.D */
                    uint64_t t = rv64_jit_helper_rdtime(ctx) + ctx->la64.cntc;
                    uint64_t v = (op22 == 0x18U) ? sext32_to_64((uint32_t)t) :
                                 (op22 == 0x19U) ? sext32_to_64((uint32_t)(t >> 32)) : t;
                    if (rd != 0U) ctx->regs[rd] = v;
                    if (rj != 0U && rj != rd) ctx->regs[rj] = ctx->la64.tid;
                    return STEP_OK;
                }
                case 0x1BU: /* CPUCFG */
                    res = (uint64_t)la64_cpucfg_read((uint32_t)vj);
                    break;
                default:
                    *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            return STEP_OK;
        }

        /* 9e. 3R Integer / Shift / Mul / Div / CRC / SYSCALL / BREAK */
        uint64_t a = ctx->regs[rj], b = ctx->regs[rk], res = 0ULL;
        if (hi17 == 0x0002U) { /* ASRTLE.D */
            if ((int64_t)a > (int64_t)b) { *trap_cause = LA64_EXCCODE_BCE; *trap_tval = 0ULL; return STEP_TRAP; }
            return STEP_OK;
        }
        if (hi17 == 0x0003U) { /* ASRTGT.D */
            if ((int64_t)a <= (int64_t)b) { *trap_cause = LA64_EXCCODE_BCE; *trap_tval = 0ULL; return STEP_TRAP; }
            return STEP_OK;
        }
        if ((hi17 >> 2) == 0x0002U) { /* ALSL.W */
            uint32_t sh = (hi17 & 3U) + 1U;
            if (rd) ctx->regs[rd] = sext32_to_64(((uint32_t)a << sh) + (uint32_t)b);
            return STEP_OK;
        }
        if ((hi17 >> 2) == 0x0003U) { /* ALSL.WU */
            uint32_t sh = (hi17 & 3U) + 1U;
            if (rd) ctx->regs[rd] = (uint64_t)(uint32_t)(((uint32_t)a << sh) + (uint32_t)b);
            return STEP_OK;
        }
        if ((hi17 >> 2) == 0x0004U) { /* BYTEPICK.W */
            uint32_t sa2 = hi17 & 3U;
            uint64_t cat = ((uint64_t)(uint32_t)b << 32) | (uint64_t)(uint32_t)a;
            if (rd) ctx->regs[rd] = sext32_to_64((uint32_t)(cat >> (sa2 * 8U)));
            return STEP_OK;
        }
        if ((hi17 >> 3) == 0x0003U) { /* BYTEPICK.D */
            uint32_t sa3 = hi17 & 7U;
            uint64_t v = (sa3 == 0U) ? a : ((a >> (sa3 * 8U)) | (b << (64U - sa3 * 8U)));
            if (rd) ctx->regs[rd] = v;
            return STEP_OK;
        }
        if ((hi17 >> 2) == 0x0016U) { /* ALSL.D */
            uint32_t sh = (hi17 & 3U) + 1U;
            if (rd) ctx->regs[rd] = (a << sh) + b;
            return STEP_OK;
        }
        if (hi17 >= 0x0048U && hi17 <= 0x004FU) { /* CRC.W.* / CRCC.W.* */
            int bytes = 1 << (hi17 & 3U);
            uint32_t poly = (hi17 >= 0x004CU) ? 0x82F63B78U : 0xEDB88320U;
            if (rd) ctx->regs[rd] = sext32_to_64(la64_crc32_step((uint32_t)b, a, bytes, poly));
            return STEP_OK;
        }
        if (hi17 == 0x0054U) { *trap_cause = LA64_EXCCODE_BRK; *trap_tval = insn; return STEP_TRAP; }
        if (hi17 == 0x0056U) { *trap_cause = LA64_EXCCODE_SYS; *trap_tval = insn; return STEP_TRAP; }

        switch (hi17) {
            case 0x0020U: res = sext32_to_64((uint32_t)a + (uint32_t)b); break;           /* ADD.W */
            case 0x0021U: res = a + b; break;                                             /* ADD.D */
            case 0x0022U: res = sext32_to_64((uint32_t)a - (uint32_t)b); break;           /* SUB.W */
            case 0x0023U: res = a - b; break;                                             /* SUB.D */
            case 0x0024U: res = ((int64_t)a < (int64_t)b) ? 1ULL : 0ULL; break;           /* SLT */
            case 0x0025U: res = (a < b) ? 1ULL : 0ULL; break;                             /* SLTU */
            case 0x0026U: res = (b == 0ULL) ? 0ULL : a; break;                            /* MASKEQZ */
            case 0x0027U: res = (b != 0ULL) ? 0ULL : a; break;                            /* MASKNEZ */
            case 0x0028U: res = ~(a | b); break;                                          /* NOR */
            case 0x0029U: res = a & b; break;                                             /* AND */
            case 0x002AU: res = a | b; break;                                             /* OR */
            case 0x002BU: res = a ^ b; break;                                             /* XOR */
            case 0x002CU: res = a | ~b; break;                                            /* ORN */
            case 0x002DU: res = a & ~b; break;                                            /* ANDN */
            case 0x002EU: res = sext32_to_64((uint32_t)a << (b & 31U)); break;            /* SLL.W */
            case 0x002FU: res = sext32_to_64((uint32_t)a >> (b & 31U)); break;            /* SRL.W */
            case 0x0030U: res = sext32_to_64((uint32_t)((int32_t)a >> (b & 31U))); break; /* SRA.W */
            case 0x0031U: res = a << (b & 63U); break;                                    /* SLL.D */
            case 0x0032U: res = a >> (b & 63U); break;                                    /* SRL.D */
            case 0x0033U: res = (uint64_t)((int64_t)a >> (b & 63U)); break;               /* SRA.D */
            case 0x0036U: res = sext32_to_64(rv_ror32((uint32_t)a, (uint32_t)b)); break;  /* ROTR.W */
            case 0x0037U: res = rv_ror64(a, (uint32_t)b); break;                          /* ROTR.D */
            case 0x0038U: res = sext32_to_64((uint32_t)((int32_t)a * (int32_t)b)); break; /* MUL.W */
            case 0x0039U: res = (uint64_t)(((int64_t)(int32_t)a * (int64_t)(int32_t)b) >> 32); break; /* MULH.W */
            case 0x003AU: res = sext32_to_64((uint32_t)(((uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b) >> 32)); break; /* MULH.WU */
            case 0x003BU: res = a * b; break;                                             /* MUL.D */
            case 0x003CU: {                                                               /* MULH.D */
#if defined(__SIZEOF_INT128__)
                res = (uint64_t)(((__int128)(int64_t)a * (__int128)(int64_t)b) >> 64);
#else
                res = mulh_signed64((int64_t)a, (int64_t)b);
#endif
                break;
            }
            case 0x003DU: {                                                               /* MULH.DU */
#if defined(__SIZEOF_INT128__)
                res = (uint64_t)(((unsigned __int128)a * (unsigned __int128)b) >> 64);
#else
                res = mulh_unsigned64(a, b);
#endif
                break;
            }
            case 0x003EU: res = (uint64_t)((int64_t)(int32_t)a * (int64_t)(int32_t)b); break;   /* MULW.D.W */
            case 0x003FU: res = (uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b; break;           /* MULW.D.WU */
            case 0x0040U: { /* DIV.W */
                int32_t sa = (int32_t)a, sb = (int32_t)b;
                res = (sb == 0) ? UINT64_MAX : ((sa == INT32_MIN && sb == -1) ? sext32_to_64((uint32_t)INT32_MIN) : sext32_to_64((uint32_t)(sa / sb)));
                break;
            }
            case 0x0041U: { /* MOD.W */
                int32_t sa = (int32_t)a, sb = (int32_t)b;
                res = (sb == 0) ? sext32_to_64((uint32_t)sa) : ((sa == INT32_MIN && sb == -1) ? 0ULL : sext32_to_64((uint32_t)(sa % sb)));
                break;
            }
            case 0x0042U: { /* DIV.WU */
                uint32_t ua = (uint32_t)a, ub = (uint32_t)b;
                res = (ub == 0U) ? UINT64_MAX : sext32_to_64(ua / ub);
                break;
            }
            case 0x0043U: { /* MOD.WU */
                uint32_t ua = (uint32_t)a, ub = (uint32_t)b;
                res = (ub == 0U) ? sext32_to_64(ua) : sext32_to_64(ua % ub);
                break;
            }
            case 0x0044U: { /* DIV.D */
                int64_t sa = (int64_t)a, sb = (int64_t)b;
                res = (sb == 0) ? UINT64_MAX : ((sa == INT64_MIN && sb == -1) ? (uint64_t)INT64_MIN : (uint64_t)(sa / sb));
                break;
            }
            case 0x0045U: { /* MOD.D */
                int64_t sa = (int64_t)a, sb = (int64_t)b;
                res = (sb == 0) ? (uint64_t)sa : ((sa == INT64_MIN && sb == -1) ? 0ULL : (uint64_t)(sa % sb));
                break;
            }
            case 0x0046U: res = (b == 0ULL) ? UINT64_MAX : (a / b); break;                /* DIV.DU */
            case 0x0047U: res = (b == 0ULL) ? a : (a % b); break;                         /* MOD.DU */
            default:
                *trap_cause = LA64_EXCCODE_INE; *trap_tval = insn; return STEP_TRAP;
        }
        if (rd != 0U) ctx->regs[rd] = res;
        return STEP_OK;
    }

    *trap_cause = LA64_EXCCODE_INE;
    *trap_tval = insn;
    return STEP_TRAP;
}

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

#endif /* AEROVM_LA64_CPU_H */

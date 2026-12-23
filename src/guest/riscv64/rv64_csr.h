#ifndef AEROVM_CORE_CSR_H
#define AEROVM_CORE_CSR_H

/* ============================================================================
 * CSR Subsystem (Exact CsrFile.java Parity)
 * ========================================================================== */

static void csr_set_mstatus(aerovm_cpu_t *ctx, uint64_t value);
static inline void rv64_sbi_hart_reset(aerovm_cpu_t *ctx, bool preserve_fwft);

static void csr_reset(aerovm_cpu_t *ctx) {
    if (ctx->isa.ext_mask == 0ULL) {
        ctx->isa = k_aerovm_cpu_profiles[0].isa;
    }
    ctx->misa = rv64_compute_misa(&ctx->isa);
    ctx->mstatus = 0ULL;
    csr_set_mstatus(ctx, RV_DEFAULT_MSTATUS);
    ctx->medeleg = 0ULL;
    ctx->mideleg = 0ULL;
    ctx->mie = 0ULL;
    ctx->mtvec = 0ULL;
    ctx->mcounteren = 0ULL;
    ctx->mscratch = 0ULL;
    ctx->mepc = 0ULL;
    ctx->mcause = 0ULL;
    ctx->mtval = 0ULL;
    ctx->mip = 0ULL;
    ctx->mcycle = 0ULL;
    ctx->minstret = 0ULL;
    ctx->stvec = 0ULL;
    ctx->scounteren = 0ULL;
    ctx->sscratch = 0ULL;
    ctx->sepc = 0ULL;
    ctx->scause = 0ULL;
    ctx->stval = 0ULL;
    ctx->satp = 0ULL;
    ctx->fcsr = 0U;
    ctx->vstart = 0ULL;
    ctx->vcsr = 0U;
    ctx->vl = 0ULL;
    ctx->vtype = RV_VTYPE_VILL;
}

static void aerovm_la64_reset(aerovm_cpu_t *ctx, uint64_t entry_pc);

static void cpu_reset(aerovm_cpu_t *ctx, uint64_t entry_pc) {
    if (RV_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64)) {
        ctx->jit_exec_steps = 0ULL;
        ctx->jit_fallback_steps = 0ULL;
        ctx->jit_vm_exit_steps = 0ULL;
        ctx->jit_exit_code = 0U;
        ctx->jit_in_run = 0U;
        ctx->jit_tier_va = 0ULL;
        ctx->softmmu_fault_pending = 0U;
        __atomic_store_n(&ctx->async_exit_flags, 0U, __ATOMIC_RELEASE);
        ctx->smc_inv_count = 0U;
        ctx->smc_flush_all = 0U;
        aerovm_la64_reset(ctx, entry_pc);
        rv64_jit_flush(ctx);
        return;
    }
    memset(ctx->regs, 0, sizeof(ctx->regs));
    memset(ctx->fregs, 0, sizeof(ctx->fregs));
    memset(ctx->vregs, 0, sizeof(ctx->vregs));
    aerovm_reset_state_dirty(ctx, RV_STATE_DIRTY_FP | RV_STATE_DIRTY_VEC);
    csr_reset(ctx);
    ctx->pc = entry_pc;
    ctx->privilege = RV_PRIV_M;
    ctx->host_sbi_enabled = 0;
    ctx->res_valid = 0;
    ctx->res_page_4k = UINT32_MAX;
    if (ctx->softmmu_initialized && ctx->softmmu_w_active != NULL) {
        ctx->softmmu_w_fast = ctx->softmmu_w_active;
    }
    ctx->res_addr = 0ULL;
    ctx->lr_res_val = 0ULL;
    ctx->pending_ecall_len = 4;
    ctx->mmio_pending = 0;
    ctx->unhandled_trap_pending = 0;
    ctx->last_trap_cause = 0ULL;
    ctx->last_trap_tval = 0ULL;
    ctx->clint_insn_accum = 0U;
    ctx->jit_exec_steps = 0ULL;
    ctx->jit_fallback_steps = 0ULL;
    ctx->jit_vm_exit_steps = 0ULL;
    ctx->jit_exit_code = 0U;
    ctx->jit_in_run = 0U;
    ctx->jit_tier_va = 0ULL;
    ctx->softmmu_fault_pending = 0U;
    __atomic_store_n(&ctx->async_exit_flags, 0U, __ATOMIC_RELEASE);
    ctx->smc_inv_count = 0U;
    ctx->smc_flush_all = 0U;
    ctx->rfence_mask = 0U;
    ctx->rfence_va = 0ULL;
    ctx->rfence_size = 0ULL;
    ctx->rfence_req_seq = 0ULL;
    ctx->rfence_ack_seq = 0ULL;
    ctx->vram_w_seen_gen = 0U;
    __atomic_store_n(&ctx->hart_state,
                     (ctx->hart_id == 0U) ? RV_HART_STATE_STARTED : RV_HART_STATE_STOPPED,
                     __ATOMIC_RELEASE);
    if (ctx->machine != NULL && ctx->hart_id < RV_MAX_HARTS) {
        __atomic_store_n(&ctx->machine->clint_mtimecmp[ctx->hart_id], UINT64_MAX, __ATOMIC_RELEASE);
        __atomic_store_n(&ctx->machine->clint_stimecmp[ctx->hart_id], UINT64_MAX, __ATOMIC_RELEASE);
        __atomic_store_n(&ctx->machine->clint_sbi_timer_armed[ctx->hart_id], 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&ctx->machine->clint_msip[ctx->hart_id], 0U, __ATOMIC_RELEASE);
    }
    rv64_sbi_hart_reset(ctx, false);
    tlb_flush(ctx);
    rv64_jit_flush(ctx);
}

RV_INLINE bool csr_is_fp_enabled(const aerovm_cpu_t *ctx) {
    return (ctx->isa.ext_mask & AEROVM_EXT_F) != 0ULL &&
           (ctx->mstatus & RV_MSTATUS_FS_MASK) != RV_MSTATUS_FS_OFF;
}

RV_INLINE void csr_mark_fp_dirty(aerovm_cpu_t *ctx) {
    ctx->mstatus = (ctx->mstatus & ~RV_MSTATUS_FS_MASK) | RV_MSTATUS_FS_DIRTY | RV_MSTATUS_SD;
}

RV_INLINE bool csr_is_vector_enabled(const aerovm_cpu_t *ctx) {
    return (ctx->isa.ext_mask & AEROVM_EXT_V) != 0ULL &&
           (ctx->mstatus & RV_MSTATUS_VS_MASK) != RV_MSTATUS_VS_OFF;
}

RV_INLINE void csr_mark_vector_dirty(aerovm_cpu_t *ctx) {
    ctx->mstatus = (ctx->mstatus & ~RV_MSTATUS_VS_MASK) | RV_MSTATUS_VS_DIRTY | RV_MSTATUS_SD;
}

RV_INLINE void csr_accrue_fflags(aerovm_cpu_t *ctx, uint32_t flags) {
    uint32_t masked = flags & 0x1FU;
    if (masked != 0U) {
        ctx->fcsr |= masked;
        csr_mark_fp_dirty(ctx);
    }
}

static void csr_set_mstatus(aerovm_cpu_t *ctx, uint64_t value) {
    uint64_t prev_mpp = ctx->mstatus & RV_MSTATUS_MPP_MASK;
    uint64_t next = value & RV_MSTATUS_WRITE_MASK;
    if ((ctx->isa.priv_mask & AEROVM_PRIV_U) != 0U) next |= RV_MSTATUS_UXL_64;
    if ((ctx->isa.priv_mask & AEROVM_PRIV_S) != 0U) next |= RV_MSTATUS_SXL_64;
    if ((ctx->isa.ext_mask & AEROVM_EXT_F) == 0ULL) {
        next &= ~RV_MSTATUS_FS_MASK;
    }
    if ((ctx->isa.ext_mask & AEROVM_EXT_V) == 0ULL) {
        next &= ~RV_MSTATUS_VS_MASK;
    }
    uint64_t mpp = (next & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT;
    if (mpp == 2ULL ||
        (mpp == 1ULL && (ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U) ||
        (mpp == 0ULL && (ctx->isa.priv_mask & AEROVM_PRIV_U) == 0U)) {
        next = (next & ~RV_MSTATUS_MPP_MASK) | prev_mpp;
    }
    if ((next & RV_MSTATUS_FS_MASK) == RV_MSTATUS_FS_DIRTY ||
        (next & RV_MSTATUS_VS_MASK) == RV_MSTATUS_VS_DIRTY) {
        next |= RV_MSTATUS_SD;
    }
    ctx->mstatus = next;
}

static bool rv64_mmu_mode_supported(const aerovm_cpu_t *ctx, uint32_t satp_mode) {
    uint32_t mm = ctx->isa.mmu_modes;
    if (satp_mode == RV_SATP_MODE_BARE) return (mm & AEROVM_MMU_BARE) != 0U;
    if (satp_mode == RV_SATP_MODE_SV39) return (mm & AEROVM_MMU_SV39) != 0U;
    if (satp_mode == RV_SATP_MODE_SV48) return (mm & AEROVM_MMU_SV48) != 0U;
    if (satp_mode == RV_SATP_MODE_SV57) return (mm & AEROVM_MMU_SV57) != 0U;
    return false;
}

static void csr_set_satp(aerovm_cpu_t *ctx, uint64_t value) {
    uint32_t mode = (uint32_t)((value >> 60) & 0xFULL);
    if (!rv64_mmu_mode_supported(ctx, mode)) {
        return; /* WARL: unsupported satp.MODE write is ignored */
    }
    if (mode == RV_SATP_MODE_BARE) {
        ctx->satp = value & RV_PPN_MASK;
    } else {
        ctx->satp = ((uint64_t)mode << 60) | (value & (RV_PPN_MASK | RV_SATP_ASID_MASK));
    }
}

static bool csr_check_counter_access(const aerovm_cpu_t *ctx, int bit, int csr, int priv,
                                     uint64_t *trap_cause, uint64_t *trap_tval) {
    uint64_t mask = 1ULL << bit;
    if (priv == RV_PRIV_S && (ctx->mcounteren & mask) == 0ULL) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)(uint32_t)csr;
        return false;
    }
    if (priv == RV_PRIV_U && ((ctx->mcounteren & mask) == 0ULL || (ctx->scounteren & mask) == 0ULL)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)(uint32_t)csr;
        return false;
    }
    return true;
}

static bool csr_read(const aerovm_cpu_t *ctx, int csr, int priv,
                     uint64_t *out_val, uint64_t *trap_cause, uint64_t *trap_tval) {
    int req_priv = (csr >> 8) & 0x3;
    if (priv < req_priv || (req_priv == RV_PRIV_S && (ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)(uint32_t)csr;
        return false;
    }

    if ((csr >= RV_CSR_PMPCFG0 && csr <= RV_CSR_PMPCFG3) ||
        (csr >= RV_CSR_PMPADDR0 && csr <= RV_CSR_PMPADDR15)) {
        *out_val = 0ULL;
        return true;
    }

    switch (csr) {
        case RV_CSR_FFLAGS:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->fcsr & 0x1FULL;
            return true;
        case RV_CSR_FRM:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = (ctx->fcsr >> 5) & 0x7ULL;
            return true;
        case RV_CSR_FCSR:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->fcsr & 0xFFULL;
            return true;

        case RV_CSR_VSTART:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vstart;
            return true;
        case RV_CSR_VXSAT:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vcsr & 0x1ULL;
            return true;
        case RV_CSR_VXRM:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = (ctx->vcsr >> 1) & 0x3ULL;
            return true;
        case RV_CSR_VCSR:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vcsr & 0x7ULL;
            return true;
        case RV_CSR_VL:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vl;
            return true;
        case RV_CSR_VTYPE:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vtype;
            return true;
        case RV_CSR_VLENB:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = (ctx->isa.vlen_bits >= 8U) ? (uint64_t)(ctx->isa.vlen_bits >> 3) : (uint64_t)RV_VLENB;
            return true;

        case RV_CSR_SSTATUS:
            *out_val = ctx->mstatus & RV_SSTATUS_READ_MASK;
            return true;
        case RV_CSR_SIE:
            *out_val = ctx->mie & ctx->mideleg;
            return true;
        case RV_CSR_STVEC:
            *out_val = ctx->stvec;
            return true;
        case RV_CSR_SCOUNTEREN:
            *out_val = ctx->scounteren;
            return true;
        case RV_CSR_SENVCFG:
            *out_val = 0ULL;
            return true;
        case RV_CSR_SSCRATCH:
            *out_val = ctx->sscratch;
            return true;
        case RV_CSR_SEPC:
            *out_val = ctx->sepc;
            return true;
        case RV_CSR_SCAUSE:
            *out_val = ctx->scause;
            return true;
        case RV_CSR_STVAL:
            *out_val = ctx->stval;
            return true;
        case RV_CSR_SIP:
            *out_val = rv64_mip_load_atomic(ctx) & ctx->mideleg;
            return true;
        case RV_CSR_SATP:
            if (priv == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TVM) != 0ULL) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->satp;
            return true;

        case RV_CSR_MVENDORID:
            *out_val = ctx->isa.mvendorid;
            return true;
        case RV_CSR_MARCHID:
            *out_val = ctx->isa.marchid;
            return true;
        case RV_CSR_MIMPID:
            *out_val = ctx->isa.mimpid;
            return true;
        case RV_CSR_MHARTID:
            *out_val = (uint64_t)ctx->hart_id;
            return true;
        case RV_CSR_MCONFIGPTR:
            *out_val = 0ULL;
            return true;
        case RV_CSR_MSTATUS:
            *out_val = ctx->mstatus;
            return true;
        case RV_CSR_MISA:
            *out_val = ctx->misa;
            return true;
        case RV_CSR_MEDELEG:
            *out_val = ctx->medeleg;
            return true;
        case RV_CSR_MIDELEG:
            *out_val = ctx->mideleg;
            return true;
        case RV_CSR_MIE:
            *out_val = ctx->mie;
            return true;
        case RV_CSR_MTVEC:
            *out_val = ctx->mtvec;
            return true;
        case RV_CSR_MCOUNTEREN:
            *out_val = ctx->mcounteren;
            return true;
        case RV_CSR_MENVCFG:
            *out_val = ((ctx->isa.ext_mask & AEROVM_EXT_SSTC) != 0ULL ? (1ULL << 63) : 0ULL) |
                       ((ctx->isa.ext_mask & AEROVM_EXT_ZICBOZ) != 0ULL ? (1ULL << 6) : 0ULL);
            return true;
        case RV_CSR_MCOUNTINHIBIT:
            *out_val = 0ULL;
            return true;
        case RV_CSR_STIMECMP:
            if ((ctx->isa.ext_mask & AEROVM_EXT_SSTC) == 0ULL) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = (ctx->machine != NULL) ? ctx->machine->clint_stimecmp[ctx->hart_id] : UINT64_MAX;
            return true;
        case RV_CSR_MSCRATCH:
            *out_val = ctx->mscratch;
            return true;
        case RV_CSR_MEPC:
            *out_val = ctx->mepc;
            return true;
        case RV_CSR_MCAUSE:
            *out_val = ctx->mcause;
            return true;
        case RV_CSR_MTVAL:
            *out_val = ctx->mtval;
            return true;
        case RV_CSR_MIP:
            *out_val = rv64_mip_load_atomic(ctx);
            return true;
        case RV_CSR_MCYCLE:
            *out_val = ctx->mcycle;
            return true;
        case RV_CSR_MINSTRET:
            *out_val = ctx->minstret;
            return true;
        case RV_CSR_CYCLE:
            if (!csr_check_counter_access(ctx, 0, csr, priv, trap_cause, trap_tval)) {
                return false;
            }
            *out_val = ctx->mcycle;
            return true;
        case RV_CSR_TIME: {
            if (!csr_check_counter_access(ctx, 1, csr, priv, trap_cause, trap_tval)) {
                return false;
            }
            uint64_t live_m = 0ULL;
            if (rv_read_machine_live_mtime(ctx->machine, &live_m)) {
                *out_val = (live_m > ctx->time_value) ? live_m : ctx->time_value;
            } else if (RV_UNLIKELY(ctx->mtime_live_wallclock != 0U)) {
                uint64_t now_ns = rv_host_monotonic_ns();
                uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
                uint64_t live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
                *out_val = (live > ctx->time_value) ? live : ctx->time_value;
            } else {
                *out_val = ctx->time_value;
            }
            return true;
        }
        case RV_CSR_INSTRET:
            if (!csr_check_counter_access(ctx, 2, csr, priv, trap_cause, trap_tval)) {
                return false;
            }
            *out_val = ctx->minstret;
            return true;
        default:
            if ((ctx->isa.ext_mask & AEROVM_EXT_XTHEAD) != 0ULL) {
                switch (csr) {
                    case 0x7C0: *out_val = ctx->thead_mxstatus | (1ULL << 22); return true;
                    case 0x7C1: *out_val = ctx->thead_mhcr; return true;
                    case 0x7C2: *out_val = ctx->thead_mcor; return true;
                    case 0x7C3: *out_val = ctx->thead_mhpmcr; return true;
                    case 0x7C5: *out_val = ctx->thead_mhint; return true;
                    case 0x5C0: *out_val = ctx->thead_sxstatus | (1ULL << 22); return true;
                    case 0x5C1: *out_val = ctx->thead_shcr; return true;
                    case 0x5C2: *out_val = ctx->thead_scer; return true;
                    default: break;
                }
            }
            if (ctx->machine != NULL && ctx->machine->custom_csr_read != NULL &&
                ctx->machine->custom_csr_read(ctx->machine->public_handle, ctx->hart_id,
                                              (uint32_t)csr, priv,
                                              ctx->machine->custom_csr_user, out_val)) {
                return true;
            }
            *trap_cause = RV_CAUSE_ILLEGAL_INSN;
            *trap_tval = (uint64_t)(uint32_t)csr;
            return false;
    }
}

static bool csr_write(aerovm_cpu_t *ctx, int csr, uint64_t value, int priv,
                      uint64_t *trap_cause, uint64_t *trap_tval) {
    int req_priv = (csr >> 8) & 0x3;
    if (priv < req_priv || (((csr >> 10) & 0x3) == 0x3) ||
        (req_priv == RV_PRIV_S && (ctx->isa.priv_mask & AEROVM_PRIV_S) == 0U)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)(uint32_t)csr;
        return false;
    }

    if ((csr >= RV_CSR_PMPCFG0 && csr <= RV_CSR_PMPCFG3) ||
        (csr >= RV_CSR_PMPADDR0 && csr <= RV_CSR_PMPADDR15)) {
        return true;
    }

    switch (csr) {
        case RV_CSR_FFLAGS:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->fcsr = (ctx->fcsr & ~0x1FU) | ((uint32_t)value & 0x1FU);
            csr_mark_fp_dirty(ctx);
            return true;
        case RV_CSR_FRM:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->fcsr = (ctx->fcsr & 0x1FU) | (((uint32_t)value & 0x7U) << 5);
            csr_mark_fp_dirty(ctx);
            return true;
        case RV_CSR_FCSR:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->fcsr = (uint32_t)value & 0xFFU;
            csr_mark_fp_dirty(ctx);
            return true;

        case RV_CSR_VSTART:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->vstart = value & 0xFFFFULL;
            csr_mark_vector_dirty(ctx);
            return true;
        case RV_CSR_VXSAT:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->vcsr = (ctx->vcsr & ~0x1U) | ((uint32_t)value & 0x1U);
            csr_mark_vector_dirty(ctx);
            return true;
        case RV_CSR_VXRM:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->vcsr = (ctx->vcsr & 0x1U) | (((uint32_t)value & 0x3U) << 1);
            csr_mark_vector_dirty(ctx);
            return true;
        case RV_CSR_VCSR:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->vcsr = (uint32_t)value & 0x7U;
            csr_mark_vector_dirty(ctx);
            return true;

        case RV_CSR_SSTATUS:
            csr_set_mstatus(ctx, (ctx->mstatus & ~RV_SSTATUS_WRITE_MASK) | (value & RV_SSTATUS_WRITE_MASK));
            return true;
        case RV_CSR_SIE:
            ctx->mie = (ctx->mie & ~ctx->mideleg) | (value & ctx->mideleg);
            return true;
        case RV_CSR_STVEC:
            ctx->stvec = value & ~2ULL;
            return true;
        case RV_CSR_SCOUNTEREN:
            ctx->scounteren = value & 0x7ULL;
            return true;
        case RV_CSR_SENVCFG:
            return true;
        case RV_CSR_SSCRATCH:
            ctx->sscratch = value;
            return true;
        case RV_CSR_SEPC:
            ctx->sepc = value & ~1ULL;
            return true;
        case RV_CSR_SCAUSE:
            ctx->scause = value;
            return true;
        case RV_CSR_STVAL:
            ctx->stval = value;
            return true;
        case RV_CSR_SIP: {
            uint64_t writable = ctx->mideleg & RV_MIP_SSIP;
            rv64_mip_update_atomic(ctx, value & writable, writable & ~value);
            return true;
        }
        case RV_CSR_SATP:
            if (priv == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TVM) != 0ULL) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            csr_set_satp(ctx, value);
            return true;

        case RV_CSR_MSTATUS:
            csr_set_mstatus(ctx, value);
            return true;
        case RV_CSR_MISA:
            return true;
        case RV_CSR_MEDELEG:
            ctx->medeleg = value & ~(1ULL << RV_CAUSE_ECALL_M);
            return true;
        case RV_CSR_MIDELEG:
            ctx->mideleg = value & RV_MIP_S_MASK;
            return true;
        case RV_CSR_MIE:
            ctx->mie = value & RV_MIP_ALL_MASK;
            return true;
        case RV_CSR_MTVEC:
            ctx->mtvec = value & ~2ULL;
            return true;
        case RV_CSR_MCOUNTEREN:
            ctx->mcounteren = value & 0x7ULL;
            return true;
        case RV_CSR_MENVCFG:
        case RV_CSR_MCOUNTINHIBIT:
            return true;
        case RV_CSR_MSCRATCH:
            ctx->mscratch = value;
            return true;
        case RV_CSR_MEPC:
            ctx->mepc = value & ~1ULL;
            return true;
        case RV_CSR_MCAUSE:
            ctx->mcause = value;
            return true;
        case RV_CSR_MTVAL:
            ctx->mtval = value;
            return true;
        case RV_CSR_MIP: {
            uint64_t masked = value & RV_MIP_ALL_MASK;
            rv64_mip_update_atomic(ctx, masked, RV_MIP_ALL_MASK & ~masked);
            return true;
        }
        case RV_CSR_MCYCLE:
            ctx->mcycle = value;
            return true;
        case RV_CSR_MINSTRET:
            ctx->minstret = value;
            return true;
        case RV_CSR_STIMECMP: {
            if ((ctx->isa.ext_mask & AEROVM_EXT_SSTC) == 0ULL) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            if (ctx->machine != NULL) {
                __atomic_store_n(&ctx->machine->clint_stimecmp[ctx->hart_id], value, __ATOMIC_RELEASE);
                __atomic_store_n(&ctx->machine->clint_sbi_timer_armed[ctx->hart_id], 1U, __ATOMIC_RELEASE);
            }
            uint64_t now_time = ctx->time_value;
            if (ctx->mtime_live_wallclock != 0U) {
                uint64_t live = 0ULL;
                if (rv_read_machine_live_mtime(ctx->machine, &live)) {
                    if (live > now_time) now_time = live;
                } else {
                    uint64_t now_ns = rv_host_monotonic_ns();
                    uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
                    live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
                    if (live > now_time) now_time = live;
                }
                ctx->time_value = now_time;
            }
            if (ctx->jit_clint_live != NULL) {
                if (now_time > ctx->jit_clint_live->mtime) ctx->jit_clint_live->mtime = now_time;
                else now_time = ctx->jit_clint_live->mtime;
                ctx->jit_clint_live->stimecmp = value;
                ctx->jit_clint_live->sbi_timer_armed = true;
            }
            if (now_time >= value) rv64_mip_update_atomic(ctx, RV_MIP_STIP, 0ULL);
            else rv64_mip_update_atomic(ctx, 0ULL, RV_MIP_STIP);
            return true;
        }
        default:
            if ((ctx->isa.ext_mask & AEROVM_EXT_XTHEAD) != 0ULL) {
                switch (csr) {
                    case 0x7C0: ctx->thead_mxstatus = value; return true;
                    case 0x7C1: ctx->thead_mhcr = value; return true;
                    case 0x7C2: ctx->thead_mcor = value; return true;
                    case 0x7C3: ctx->thead_mhpmcr = value; return true;
                    case 0x7C5: ctx->thead_mhint = value; return true;
                    case 0x5C0: ctx->thead_sxstatus = value; return true;
                    case 0x5C1: ctx->thead_shcr = value; return true;
                    case 0x5C2: ctx->thead_scer = value; return true;
                    default: break;
                }
            }
            if (ctx->machine != NULL && ctx->machine->custom_csr_write != NULL &&
                ctx->machine->custom_csr_write(ctx->machine->public_handle, ctx->hart_id,
                                               (uint32_t)csr, priv, value,
                                               ctx->machine->custom_csr_user)) {
                return true;
            }
            *trap_cause = RV_CAUSE_ILLEGAL_INSN;
            *trap_tval = (uint64_t)(uint32_t)csr;
            return false;
    }
}

#endif /* AEROVM_CORE_CSR_H */

/*
 * AeroVM Layer 3 (x86-64 Host Backend) — Compiler Context, Dynamic Slot Allocator & Lazy Constants
 */
#ifndef AEROVM_JIT_X64_REGALLOC_INL_H
#define AEROVM_JIT_X64_REGALLOC_INL_H


#define JIT_MAX_SLOW_PATCHES   256
#define JIT_MAX_REFILL_STUBS   96
#define JIT_MAX_REFILL_PATCHES 256
#define JIT_MAX_FLUSH_EXITS    32

enum {
    CONST_NONE  = 0,
    CONST_ABS   = 1,
    CONST_PCREL = 2 /* value = ctx->cur_va_page + (int64_t)(int32_t)const_val[g] */
};

enum {
    REFILL_READ     = 0,
    REFILL_WRITE    = 1,
    REFILL_WRITE_SC = 2
};


typedef struct {
    uint32_t insn;
    uint16_t insn_off; /* offset from cur_va_page (0..0x1002) */
    uint16_t retired_before;
    uint8_t  insn_len;
    uint8_t  slow_kind; /* SLOW_KIND_IRQ_CHECK / LD / ST / AMO */
    uint8_t  dirty_gpr_mask;
    uint8_t  dirty_fpr_mask;
    bool     fp_dirty_before;
    bool     fp_flags_before;
    bool     need_interp; /* always false in zero-fallback mode! */
    bool     check_irq;
    bool     has_direct_patch; /* true if jumped to directly (not only via refill stub) */
} jit_slow_stub_t;

typedef struct {
    uint32_t patch_off;
    uint16_t stub_idx;
} jit_slow_patch_t;

typedef struct {
    uint32_t resume_off;
    uint16_t slow_stub_idx;
    uint8_t  kind; /* REFILL_READ / REFILL_WRITE / REFILL_WRITE_SC */
} jit_refill_stub_t;

typedef struct {
    uint32_t patch_off;
    uint16_t refill_idx;
} jit_refill_patch_t;

typedef struct {
    uint32_t code_off;
    uint8_t  dirty_gpr_mask;
    uint8_t  dirty_fpr_mask;
    bool     fp_dirty_before;
    bool     fp_flags_before;
    bool     is_mem_slow;
} jit_flush_exit_t;

#define X64_MAX_LOAD_CACHE_SLOTS 6
#define X64_MAX_LOAD_CACHE_JOBS  24
#define X64_MAX_MID_BR_STUBS     32
#define X64_MAX_BURST_STUBS      48
#define X64_CACHE_STACK_BASE     16 /* [rsp + 16 + 16*s] = tag, [rsp + 24 + 16*s] = addend */

typedef struct {
    uint32_t miss_patch1;
    uint32_t resume_off;
    uint16_t slow_stub_idx;
    uint8_t  slot;
    uint8_t  width;
    bool     is_store;
} x64_load_cache_job_t;

typedef struct {
    uint32_t patch_off;
    int64_t  taken_delta;
    uint16_t retired;
    uint8_t  dirty_gpr_mask;
    uint8_t  dirty_fpr_mask;
    bool     fp_dirty_before;
    bool     fp_flags_before;
} x64_mid_br_stub_t;

typedef struct {
    uint32_t miss_patch_off;
    uint32_t done_off;
    uint16_t head_idx;
    uint8_t  len;
    bool     is_store;
    bool     fp_dirty_so_far;
    bool     fp_flags_so_far;
    bool     slot_loaded[JIT_NUM_GPR_SLOTS];
    bool     slot_dirty[JIT_NUM_GPR_SLOTS];
    uint32_t const_pending_mask;
    uint8_t  const_kind[32];
    uint64_t const_val[32];
} x64_burst_stub_t;

typedef struct {
    jit_buf_t b;
    rv64_jit_state_t *jit;
    uint64_t tb_start_pc;
    uint64_t tb_page_base;
    uint16_t tb_start_page_off;
    uint32_t tb_flags;
    uint32_t tb_body_off;
    uint32_t pa_page1;
    uint16_t tb_count;
    bool is_cross_page_tb;
    bool mprv_active;
    int priv;
    bool sum;
    bool mxr;
    bool fp_on;
    bool vs_on;
    bool is_self_loop;
    bool is_single_step;
    bool is_smp;
    bool is_shared_smp;
    bool is_overcommit;
    bool is_poll_spin_loop;
    uint8_t fused_lr_sc[AEROVM_JIT_IR_MAX_INSNS]; /* 1=fused LR/LL, 2=fused SC */

    /* Dynamic GPR allocator state (7 slots) */
    int8_t  gpr_to_slot[32];
    uint8_t slot_to_gpr[JIT_NUM_GPR_SLOTS];
    bool    slot_loaded[JIT_NUM_GPR_SLOTS];
    bool    slot_dirty[JIT_NUM_GPR_SLOTS];
    bool    slot_ever_written[JIT_NUM_GPR_SLOTS];
    int     num_gpr_slots;

    /* Dynamic Double-FP allocator state (3 slots) */
    int8_t  fpr_to_slot[32];
    uint8_t slot_to_fpr[JIT_NUM_FPR_SLOTS];
    bool    fpr_loaded[JIT_NUM_FPR_SLOTS];
    bool    fpr_dirty[JIT_NUM_FPR_SLOTS];
    bool    fpr_ever_written[JIT_NUM_FPR_SLOTS];
    int     num_fpr_slots;

    /* Constant & PC-relative propagation state */
    uint32_t const_pending_mask;
    uint8_t  const_kind[32];
    uint64_t const_val[32];

    /* Compare-and-branch ZF fusion state */
    int zf_reg; /* 1..31 if EFLAGS.ZF currently reflects guest reg, else -1 */

    /* FP state tracking for exact fcsr & mstatus.FS parity */
    bool tb_uses_fp_flags;
    bool tb_writes_fp;
    bool fp_dirty_inline; /* true if mstatus.FS is marked dirty inline at first FP write */
    bool fp_dirty_so_far;
    bool fp_flags_so_far;

    /* RVV 1.0 flow-sensitive compile-time vector state inside current TB */
    bool     known_vtype_valid;
    bool     known_vstart_zero;
    bool     known_vl_is_vlmax;
    bool     vs_dirty_emitted;
    uint64_t known_vtype;
    uint32_t known_sew_shift;
    int32_t  known_lmul_s;
    uint32_t known_vlmax;
    uint32_t known_nreg;
    uint64_t compile_vtype_hint; /* ctx->vtype observed when compiling TB */

    /* Active stub/job counts & loop load-cache metadata (zeroed on entry) */
    uint16_t num_slow_stubs;
    uint16_t num_slow_patches;
    uint16_t num_refill_stubs;
    uint16_t num_refill_patches;
    uint32_t entry_budget_jl_off;
    uint32_t entry_async_jne_off;
    uint8_t  num_load_cache_slots;
    int8_t   cache_tag_reg[X64_MAX_LOAD_CACHE_SLOTS];
    int8_t   cache_add_reg[X64_MAX_LOAD_CACHE_SLOTS];
    uint16_t num_load_cache_jobs;
    uint16_t num_mid_br_stubs;
    uint16_t num_burst_stubs;

    /* Uninitialized variable-length output buffers (indexed strictly below num_*) */
    jit_slow_stub_t      slow_stubs[JIT_MAX_SLOW_STUBS];
    jit_slow_patch_t     slow_patches[JIT_MAX_SLOW_PATCHES];
    jit_refill_stub_t    refill_stubs[JIT_MAX_REFILL_STUBS];
    jit_refill_patch_t   refill_patches[JIT_MAX_REFILL_PATCHES];
    x64_load_cache_job_t load_cache_jobs[X64_MAX_LOAD_CACHE_JOBS];
    x64_mid_br_stub_t    mid_br_stubs[X64_MAX_MID_BR_STUBS];
    x64_burst_stub_t     burst_stubs[X64_MAX_BURST_STUBS];
} jit_ctx_t;

/* ============================================================================
 * Dynamic Register Cache & Constant / PC-Relative Propagation Helpers
 * ========================================================================== */

static inline bool fit_i32(uint64_t v) {
    return (int64_t)v >= INT32_MIN && (int64_t)v <= INT32_MAX;
}

static inline bool jit_is_abs_const(const jit_ctx_t *jc, uint32_t g) {
    return jc->const_kind[g] == CONST_ABS;
}

static inline bool jit_is_pcrel(const jit_ctx_t *jc, uint32_t g) {
    return jc->const_kind[g] == CONST_PCREL;
}

static inline void jit_inval_zf(jit_ctx_t *jc) {
    jc->zf_reg = -1;
}

/* Materialize a single const_pending guest reg into its slot or ctx->regs[].
 * Does NOT touch EFLAGS and does NOT clear const_kind[]!
 */
static void jit_materialize_const_one(jit_ctx_t *jc, uint32_t g) {
    uint32_t bit = 1U << g;
    if (g == 0U || (jc->const_pending_mask & bit) == 0U) {
        return;
    }
    int slot = jc->gpr_to_slot[g];
    if (jc->const_kind[g] == CONST_PCREL) {
        int32_t off = (int32_t)(int64_t)jc->const_val[g];
        if (slot >= 0) {
            int hr = k_gpr_slot_regs[slot];
            emit_mov_r64_m64(&jc->b, hr, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
            if (off != 0) {
                emit_lea_disp(&jc->b, hr, hr, off);
            }
            jc->slot_loaded[slot] = true;
            jc->slot_dirty[slot] = true;
        } else {
            emit_mov_r64_m64(&jc->b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
            if (off != 0) {
                emit_lea_disp(&jc->b, X64_RAX, X64_RAX, off);
            }
            emit_mov_m64_r64(&jc->b, X64_RBX, rv_reg_off(g), X64_RAX);
        }
        jc->const_pending_mask &= ~bit;
        return;
    }

    uint64_t val = jc->const_val[g];
    if (slot >= 0) {
        emit_mov_r64_imm64(&jc->b, k_gpr_slot_regs[slot], val);
        jc->slot_loaded[slot] = true;
        jc->slot_dirty[slot] = true;
    } else if (fit_i32(val)) {
        emit_mov_m64_imm32(&jc->b, X64_RBX, rv_reg_off(g), (int32_t)(int64_t)val);
    } else {
        emit_mov_r64_imm64(&jc->b, X64_RAX, val);
        emit_mov_m64_r64(&jc->b, X64_RBX, rv_reg_off(g), X64_RAX);
    }
    jc->const_pending_mask &= ~bit;
}

/* Flush all pending constants (does NOT touch EFLAGS, keeps const_kind valid!). */
static inline void jit_flush_const_pending(jit_ctx_t *jc) {
    uint32_t m = jc->const_pending_mask;
    while (m != 0U) {
        uint32_t g = (uint32_t)__builtin_ctz(m);
        m &= m - 1U;
        jit_materialize_const_one(jc, g);
    }
}

/* Materialize and drop PC-relative symbolic tag before non-folded arithmetic/branch uses. */
static void jit_ensure_not_pcrel(jit_ctx_t *jc, uint32_t g) {
    if (g != 0U && jc->const_kind[g] == CONST_PCREL) {
        if ((jc->const_pending_mask & (1U << g)) != 0U) {
            jit_materialize_const_one(jc, g);
        }
        jc->const_kind[g] = CONST_NONE;
    }
}

/* Set guest register `rd` to a compile-time absolute constant (lazy materialization). */
static void jit_set_gpr_const(jit_ctx_t *jc, uint32_t rd, uint64_t val) {
    if (rd == 0U) return;
    if (jc->zf_reg == (int)rd) jc->zf_reg = -1;
    jc->const_kind[rd] = CONST_ABS;
    jc->const_val[rd] = val;
    jc->const_pending_mask |= (1U << rd);
}

/* Set guest register `rd` to a VA-independent PC-relative value `cur_va_page + off`. */
static void jit_set_gpr_pcrel(jit_ctx_t *jc, uint32_t rd, int32_t off) {
    if (rd == 0U) return;
    if (jc->zf_reg == (int)rd) jc->zf_reg = -1;
    jc->const_kind[rd] = CONST_PCREL;
    jc->const_val[rd] = (uint64_t)(int64_t)off;
    jc->const_pending_mask |= (1U << rd);
}

/* Ensure guest GPR `g` (if allocated to a host slot) is loaded into its slot reg.
 * Returns the host reg (>= 0) if allocated, or -1 if unpinned.
 * Does NOT clobber EFLAGS!
 */
static int jit_get_gpr_hreg_read(jit_ctx_t *jc, uint32_t g) {
    if (g == 0U) return -1;
    int slot = jc->gpr_to_slot[g];
    if (slot < 0) return -1;
    if ((jc->const_pending_mask & (1U << g)) != 0U) {
        jit_materialize_const_one(jc, g);
    } else if (!jc->slot_loaded[slot]) {
        emit_mov_r64_m64(&jc->b, k_gpr_slot_regs[slot], X64_RBX, rv_reg_off(g));
        jc->slot_loaded[slot] = true;
    }
    return k_gpr_slot_regs[slot];
}

/* Prepare guest GPR `rd` for overwrite if allocated to a host slot. */
static int jit_get_gpr_hreg_write(jit_ctx_t *jc, uint32_t rd) {
    if (rd == 0U) return -1;
    if (jc->zf_reg == (int)rd) jc->zf_reg = -1;
    jc->const_kind[rd] = CONST_NONE;
    jc->const_pending_mask &= ~(1U << rd);
    int slot = jc->gpr_to_slot[rd];
    if (slot < 0) return -1;
    jc->slot_loaded[slot] = true;
    jc->slot_dirty[slot] = true;
    return k_gpr_slot_regs[slot];
}

/* Load guest GPR `rs` (64-bit) into host register `dst`. */
static void jit_load_gpr64(jit_ctx_t *jc, int dst, uint32_t rs) {
    if (rs == 0U) {
        emit_xor_r32_r32(&jc->b, dst, dst);
        jit_inval_zf(jc);
        return;
    }
    if (jc->const_kind[rs] == CONST_ABS) {
        emit_mov_r64_imm64(&jc->b, dst, jc->const_val[rs]);
        return;
    }
    if (jc->const_kind[rs] == CONST_PCREL) {
        emit_mov_r64_m64(&jc->b, dst, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
        int32_t off = (int32_t)(int64_t)jc->const_val[rs];
        if (off != 0) {
            emit_lea_disp(&jc->b, dst, dst, off);
        }
        return;
    }
    int hr = jit_get_gpr_hreg_read(jc, rs);
    if (hr >= 0) {
        emit_mov_r64_r64(&jc->b, dst, hr);
    } else {
        emit_mov_r64_m64(&jc->b, dst, X64_RBX, rv_reg_off(rs));
    }
}

/* Load guest GPR `rs` (low 32 bits, zero-extended) into host register `dst`. */
static void jit_load_gpr32(jit_ctx_t *jc, int dst, uint32_t rs) {
    if (rs == 0U) {
        emit_xor_r32_r32(&jc->b, dst, dst);
        jit_inval_zf(jc);
        return;
    }
    if (jc->const_kind[rs] == CONST_ABS) {
        emit_mov_r32_imm32(&jc->b, dst, (uint32_t)jc->const_val[rs]);
        return;
    }
    if (jc->const_kind[rs] == CONST_PCREL) {
        emit_mov_r64_m64(&jc->b, dst, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
        int32_t off = (int32_t)(int64_t)jc->const_val[rs];
        if (off != 0) {
            emit_lea_disp(&jc->b, dst, dst, off);
        }
        emit_mov_r32_r32(&jc->b, dst, dst);
        return;
    }
    int hr = jit_get_gpr_hreg_read(jc, rs);
    if (hr >= 0) {
        emit_mov_r32_r32(&jc->b, dst, hr);
    } else {
        emit_mov_r32_m32(&jc->b, dst, X64_RBX, rv_reg_off(rs));
    }
}

/* Store host register `src` into guest GPR `rd` (does NOT touch EFLAGS!). */
static void jit_store_gpr64(jit_ctx_t *jc, uint32_t rd, int src) {
    if (rd == 0U) return;
    int hr = jit_get_gpr_hreg_write(jc, rd);
    if (hr >= 0) {
        emit_mov_r64_r64(&jc->b, hr, src);
    } else {
        emit_mov_m64_r64(&jc->b, X64_RBX, rv_reg_off(rd), src);
    }
}

/* Double-FP slot helpers */
static int jit_get_fpr_xmm_read(jit_ctx_t *jc, uint32_t f) {
    int slot = jc->fpr_to_slot[f];
    if (slot < 0) return -1;
    if (!jc->fpr_loaded[slot]) {
        emit_movq_xmm_m64(&jc->b, k_fpr_slot_xmms[slot], X64_RBX, rv_freg_off(f));
        jc->fpr_loaded[slot] = true;
    }
    return k_fpr_slot_xmms[slot];
}

static int jit_get_fpr_xmm_write(jit_ctx_t *jc, uint32_t f) {
    int slot = jc->fpr_to_slot[f];
    if (slot < 0) return -1;
    jc->fpr_loaded[slot] = true;
    jc->fpr_dirty[slot] = true;
    return k_fpr_slot_xmms[slot];
}

/* ============================================================================
 * FP Dirty Bit & MXCSR Harvest Helpers
 * ========================================================================== */

static void jit_emit_mark_fp_dirty(jit_buf_t *b) {
    /* ctx->mstatus |= (RV_MSTATUS_FS_DIRTY | RV_MSTATUS_SD) = 0x8000000000006000ULL */
    emit_mov_r64_imm64(b, X64_RCX, RV_MSTATUS_FS_DIRTY | RV_MSTATUS_SD);
    emit_alu_m64_r64(b, 0x09U, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), X64_RCX);
}

static void jit_emit_mark_vs_dirty(jit_buf_t *b) {
    /* ctx->mstatus |= (RV_MSTATUS_VS_DIRTY | RV_MSTATUS_SD) = 0x8000000000000600ULL */
    emit_mov_r64_imm64(b, X64_RCX, RV_MSTATUS_VS_DIRTY | RV_MSTATUS_SD);
    emit_alu_m64_r64(b, 0x09U, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), X64_RCX);
}

/* Harvest MXCSR sticky bits IE (bit 0 -> NV 0x10) and ZE (bit 2 -> DZ 0x08) into ctx->fcsr.
 * Clobbers RAX, RCX, RDX and EFLAGS (preserves R8!).
 */
static void jit_emit_harvest_mxcsr(jit_buf_t *b, bool also_mark_fs_dirty_if_flags) {
    emit_stmxcsr(b, X64_RSP, 8);
    emit_mov_r32_m32(b, X64_RAX, X64_RSP, 8);
    emit_test_r32_imm32(b, X64_RAX, 5U); /* bit 0 (IE) | bit 2 (ZE) */
    uint32_t jz_skip = emit_jcc_rel32_placeholder(b, X64_CC_E);

    emit_mov_r32_r32(b, X64_RDX, X64_RAX);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, 1);
    emit_shift_r32_imm(b, SH_EXT_SHL, X64_RDX, 4U); /* IE -> NV (0x10) */
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 4);
    emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, 1U); /* ZE -> DZ (0x08) */
    emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RDX);   /* or eax, edx */
    emit_alu_m32_r32(b, 0x09U, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fcsr), X64_RAX);
    if (also_mark_fs_dirty_if_flags) {
        jit_emit_mark_fp_dirty(b);
    }

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_skip, b->pos);
    }
}

static uint8_t jit_current_dirty_gpr_mask(const jit_ctx_t *jc) {
    uint8_t m = 0U;
    for (int s = 0; s < jc->num_gpr_slots; s++) {
        if (jc->is_self_loop ? jc->slot_ever_written[s] : jc->slot_dirty[s]) {
            m |= (uint8_t)(1U << s);
        }
    }
    return m;
}

static uint8_t jit_current_dirty_fpr_mask(const jit_ctx_t *jc) {
    uint8_t m = 0U;
    for (int s = 0; s < jc->num_fpr_slots; s++) {
        if (jc->is_self_loop ? jc->fpr_ever_written[s] : jc->fpr_dirty[s]) {
            m |= (uint8_t)(1U << s);
        }
    }
    return m;
}

/* Flush slots selected by bitmasks back to ctx->regs[] / ctx->fregs[].
 * Does NOT touch RAX/RCX/RDX/R8 or EFLAGS!
 */
static void jit_emit_flush_slots(jit_ctx_t *jc, uint8_t gpr_mask, uint8_t fpr_mask) {
    for (int s = 0; s < jc->num_gpr_slots; s++) {
        if ((gpr_mask & (1U << s)) != 0U) {
            emit_mov_m64_r64(&jc->b, X64_RBX, rv_reg_off(jc->slot_to_gpr[s]), k_gpr_slot_regs[s]);
        }
    }
    for (int s = 0; s < jc->num_fpr_slots; s++) {
        if ((fpr_mask & (1U << s)) != 0U) {
            emit_movq_m64_xmm(&jc->b, X64_RBX, rv_freg_off(jc->slot_to_fpr[s]), k_fpr_slot_xmms[s]);
        }
    }
}

/* Full architectural commit on TB exit (flushes constants, dirty slots, MXCSR, mstatus.FS).
 * Clobbers RAX, RCX, RDX and EFLAGS.
 */
static void jit_emit_full_exit_commit(jit_ctx_t *jc) {
    jit_flush_const_pending(jc);
    jit_emit_flush_slots(jc, jit_current_dirty_gpr_mask(jc), jit_current_dirty_fpr_mask(jc));
    bool need_fs_dirty = jc->fp_dirty_so_far && !jc->fp_dirty_inline;
    if (jc->fp_flags_so_far) {
        jit_emit_harvest_mxcsr(&jc->b, !need_fs_dirty);
    }
    if (need_fs_dirty) {
        jit_emit_mark_fp_dirty(&jc->b);
    }
}


#endif /* AEROVM_JIT_X64_REGALLOC_INL_H */

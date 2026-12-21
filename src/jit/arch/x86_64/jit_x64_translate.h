/*
 * AeroVM x86-64 Pass-2 Optimizing Code Generator
 */
#ifndef AEROVM_JIT_X64_TRANSLATE_H
#define AEROVM_JIT_X64_TRANSLATE_H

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
#define X64_MAX_BURST_STUBS      24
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

/* ============================================================================
 * Slow-Path Patching & VA-Independent Chainable Exits (Same-Page & Cross-Page!)
 * ========================================================================== */

static inline uint32_t jit_pack_slow_meta(const jit_slow_stub_t *st) {
    return ((uint32_t)(st->insn_off & 0x1FFFU)) |
           (((uint32_t)(st->retired_before & 0xFFU)) << 13) |
           (st->need_interp ? (1U << 21) : 0U) |
           (st->check_irq ? (1U << 22) : 0U);
}

static inline uint64_t jit_pack_mem_slow_meta(const jit_slow_stub_t *st) {
    return ((uint64_t)st->insn) |
           (((uint64_t)(st->insn_off & 0x1FFFU)) << 32) |
           (((uint64_t)(st->retired_before & 0x7FU)) << 45) |
           (((st->insn_len == 4U) ? 1ULL : 0ULL) << 52) |
           (((uint64_t)(st->slow_kind & 7U)) << 53);
}

static uint16_t jit_alloc_slow_stub_ex(jit_ctx_t *jc, uint16_t insn_off, uint16_t retired_before,
                                       bool need_interp, bool check_irq) {
    uint16_t idx = jc->num_slow_stubs++;
    jit_slow_stub_t *st = &jc->slow_stubs[idx];
    st->insn = 0U;
    st->insn_off = insn_off;
    st->retired_before = retired_before;
    st->insn_len = 4U;
    st->slow_kind = SLOW_KIND_IRQ_CHECK;
    st->dirty_gpr_mask = jit_current_dirty_gpr_mask(jc);
    st->dirty_fpr_mask = jit_current_dirty_fpr_mask(jc);
    st->fp_dirty_before = jc->fp_dirty_so_far && !jc->fp_dirty_inline;
    st->fp_flags_before = jc->fp_flags_so_far;
    st->need_interp = need_interp;
    st->check_irq = check_irq;
    st->has_direct_patch = false;
    return idx;
}

static uint16_t jit_alloc_mem_slow_stub(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                                        uint8_t slow_kind, uint16_t insn_off, uint16_t retired_before) {
    uint16_t idx = jc->num_slow_stubs++;
    jit_slow_stub_t *st = &jc->slow_stubs[idx];
    st->insn = insn;
    st->insn_off = insn_off;
    st->retired_before = retired_before;
    st->insn_len = insn_len;
    st->slow_kind = slow_kind;
    st->dirty_gpr_mask = jit_current_dirty_gpr_mask(jc);
    st->dirty_fpr_mask = jit_current_dirty_fpr_mask(jc);
    st->fp_dirty_before = jc->fp_dirty_so_far && !jc->fp_dirty_inline;
    st->fp_flags_before = jc->fp_flags_so_far;
    st->need_interp = false;
    st->check_irq = false;
    st->has_direct_patch = false;
    return idx;
}

/* Invalidate all active per-load-site SoftMMU tags (`tag = 1`).
 * Preserves RAX, RCX, RDX, R8 and EFLAGS! */
static void jit_emit_load_cache_inval_all(jit_ctx_t *jc) {
    for (uint8_t s = 0U; s < jc->num_load_cache_slots; s++) {
        if (jc->cache_tag_reg[s] >= 0) {
            emit_mov_r32_imm32(&jc->b, jc->cache_tag_reg[s], (uint32_t)RV_JIT_MEM_CACHE_INVALID_TAG);
        } else {
            emit_mov_m64_imm32(&jc->b, X64_RSP, X64_CACHE_STACK_BASE + (int32_t)s * 16,
                               (int32_t)RV_JIT_MEM_CACHE_INVALID_TAG);
        }
    }
}

static void jit_emit_call_c_helper(jit_ctx_t *jc, uint64_t fn_addr) {
    emit_mov_r64_imm64(&jc->b, X64_R8, fn_addr);
    emit_call_to(&jc->b, jc->jit->helper_call_off);
    jit_emit_load_cache_inval_all(jc);
}

static void jit_emit_call_c_helper_fast(jit_ctx_t *jc, uint64_t fn_addr) {
    emit_mov_r64_imm64(&jc->b, X64_R8, fn_addr);
    emit_call_to(&jc->b, jc->jit->helper_call_fast_off);
    jit_emit_load_cache_inval_all(jc);
}

static void jit_add_slow_patch(jit_ctx_t *jc, uint32_t patch_off, uint16_t stub_idx) {
    if (jc->num_slow_patches < JIT_MAX_SLOW_PATCHES) {
        jc->slow_patches[jc->num_slow_patches].patch_off = patch_off;
        jc->slow_patches[jc->num_slow_patches].stub_idx = stub_idx;
        jc->num_slow_patches++;
        jc->slow_stubs[stub_idx].has_direct_patch = true;
    } else {
        jc->b.overflow = true;
    }
}

static void jit_emit_jcc_slow(jit_ctx_t *jc, uint8_t cc, uint16_t stub_idx) {
    uint32_t poff = emit_jcc_rel32_placeholder(&jc->b, cc);
    jit_add_slow_patch(jc, poff, stub_idx);
}

static uint16_t jit_alloc_refill_stub(jit_ctx_t *jc, uint16_t slow_stub_idx, uint8_t kind) {
    uint16_t idx = jc->num_refill_stubs++;
    jit_refill_stub_t *rf = &jc->refill_stubs[idx];
    rf->resume_off = 0U;
    rf->slow_stub_idx = slow_stub_idx;
    rf->kind = kind;
    return idx;
}

static void jit_emit_jcc_refill(jit_ctx_t *jc, uint8_t cc, uint16_t refill_idx) {
    uint32_t poff = emit_jcc_rel32_placeholder(&jc->b, cc);
    if (jc->num_refill_patches < JIT_MAX_REFILL_PATCHES) {
        jc->refill_patches[jc->num_refill_patches].patch_off = poff;
        jc->refill_patches[jc->num_refill_patches].refill_idx = refill_idx;
        jc->num_refill_patches++;
    } else {
        jc->b.overflow = true;
    }
}

/* Emit a VA-independent self-loop back-edge (assumes r12 was pre-decremented by tb_count in pre-header). */
static void jit_emit_self_loop_backedge(jit_ctx_t *jc) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    /* Budget decrement & unconditional async exit check (1-hart & SMP) so STOP/PAUSE/IRQ exit in <10 us! */
    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)jc->tb_count);
    uint32_t jl_exit = emit_jcc_rel32_placeholder(b, X64_CC_L);
    emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, async_exit_flags), 0);
    emit_jcc_to(b, X64_CC_E, jc->tb_body_off);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jl_exit, b->pos);
    }

    /* Budget exhausted or async exit pending: restore exact remaining r12 & commit */
    emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)jc->tb_count);
    jit_emit_flush_slots(jc, jit_current_dirty_gpr_mask(jc), jit_current_dirty_fpr_mask(jc));
    bool need_fs_dirty = jc->fp_dirty_so_far && !jc->fp_dirty_inline;
    if (jc->fp_flags_so_far) {
        jit_emit_harvest_mxcsr(b, !need_fs_dirty);
    }
    if (need_fs_dirty) {
        jit_emit_mark_fp_dirty(b);
    }
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    if (jc->tb_start_page_off != 0U) {
        emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)jc->tb_start_page_off);
    }
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_jmp_to(b, jc->jit->exit_epilogue_off);
}

/* Emit a VA-independent chainable exit for `target = cur_va_page + target_delta`:
 * - Same-page targets (on non-cross-page TBs): permanent direct `jmp rel32` patching!
 * - Bare / M-mode cross-page targets (VA == PA strictly; delta fits int32):
 *   updates `cur_va_page` + unlinkable direct `jmp rel32` patching!
 * - Sv39 cross-page targets (and >2GiB relative jumps): inline SATP-tagged L1 lookup
 *   (100% sound under aliased VAs in the same or different SATPs, and stays inside x86_64
 *   across SATP context switches without re-patching C exits!).
 */
static void jit_emit_chainable_exit_delta(jit_ctx_t *jc, int64_t target_delta, bool sub_budget) {
    jit_buf_t *b = &jc->b;
    if (sub_budget && jc->tb_count > 0U) {
        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)jc->tb_count);
    }

    if (jc->is_single_step) {
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
        if (fit_i32((uint64_t)target_delta)) {
            if (target_delta != 0LL) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)target_delta);
            }
        } else {
            emit_mov_r64_imm64(b, X64_RCX, (uint64_t)target_delta);
            emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
        }
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
        emit_jmp_to(b, jc->jit->exit_epilogue_off);
        return;
    }

    bool same_page = !jc->is_cross_page_tb && (target_delta >= 0LL && target_delta < 4096LL);
    if (same_page) {
        (void)emit_jmp_rel32_placeholder(b); /* patch_off is at (ret_addr - code_buf - 19)! */
        uint32_t packed = (jc->tb_flags << 12) | (uint32_t)(target_delta & 0xFFFLL);
        emit_mov_r32_imm32(b, X64_RAX, packed);       /* 5B */
        emit_mov_r32_imm32(b, X64_RCX, jc->pa_page1); /* 5B */
        emit_call_to(b, jc->jit->chain_exit_same_off);/* 5B -> total 20B! */
        return;
    }

    bool fetch_sv39 = (jc->priv != RV_PRIV_M) && ((jc->tb_flags & TB_FLAG_SV39) != 0U);
    int64_t page_delta = target_delta & ~0xFFFLL;
    uint32_t page_off = (uint32_t)(target_delta & 0xFFFLL);
    bool allow_cross_chain = (!fetch_sv39 || (jc->pa_page1 & RV_JIT_ROM_PAGE_FLAG) == 0U) &&
                             fit_i32((uint64_t)page_delta);
    if (allow_cross_chain) {
        if (page_delta != 0LL) {
            emit_alu_m64_imm(b, ALU_EXT_ADD, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page), (int32_t)page_delta);
        }
        /* Keep the entire 20B cross-page exit sequence inside one 64B cache line so
         * both JMP rel32 (patch_off) and CALL rel32 (patch_off + 15) patch atomically. */
        uint32_t rem64 = 64U - (b->pos & 63U);
        if (JIT_UNLIKELY(rem64 < 20U)) {
            for (uint32_t pad = 0U; pad < rem64; ++pad) emit_u8(b, 0x90U);
        }
        (void)emit_jmp_rel32_placeholder(b); /* patch_off is at (ret_addr - code_buf - 19)! */
        uint32_t packed = (jc->tb_flags << 12) | page_off;
        emit_mov_r32_imm32(b, X64_RAX, packed);         /* 5B */
        emit_mov_r32_imm32(b, X64_RCX, jc->pa_page1);   /* 5B */
        emit_call_to(b, jc->jit->chain_exit_cross_off); /* 5B -> total 20B + add! */
        return;
    }

    /* Sv39 cross-page targets & >2GiB relative jumps: inline SATP-tagged L1 lookup */
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    if (fit_i32((uint64_t)target_delta)) {
        if (target_delta != 0LL) {
            emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)target_delta);
        }
    } else {
        emit_mov_r64_imm64(b, X64_RCX, (uint64_t)target_delta);
        emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
    }
    emit_mov_r32_imm32(b, X64_R8, jc->tb_flags);
    emit_jmp_to(b, jc->jit->l1_lookup_off);
}

/* Emit an exit to a compile-time absolute VA (e.g. LUI+ADDI+JALR): SATP-tagged L1 lookup. */
static void jit_emit_abs_exit(jit_ctx_t *jc, uint64_t target_va, bool sub_budget) {
    jit_buf_t *b = &jc->b;
    if (sub_budget && jc->tb_count > 0U) {
        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)jc->tb_count);
    }
    emit_mov_r64_imm64(b, X64_RAX, target_va);
    if (jc->is_single_step) {
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
        emit_jmp_to(b, jc->jit->exit_epilogue_off);
        return;
    }
    emit_mov_r32_imm32(b, X64_R8, jc->tb_flags);
    emit_jmp_to(b, jc->jit->l1_lookup_off);
}

/* Emit an inline SATP-tagged L1 VA jump-cache lookup for dynamic JALR/RET.
 * Input: RAX = target_va (aligned & ~1), R8D = expected tb_flags, RBX = ctx.
 * ic_slot >= 0 enables a per-site monomorphic call-site cache in ctx->jit_icache
 * (misses fill it from the shared L1 lookup). Clobbers only RAX, RCX, RDX, R8.
 * On L1 miss it stores pc and exits to the dispatcher exactly like the shared
 * l1_lookup_off trampoline. */
static inline uint32_t emit_jcc_rel8_placeholder(jit_buf_t *b, uint8_t cc) {
    emit_u8(b, (uint8_t)(0x70U | (cc & 0x0FU)));
    uint32_t patch_off = b->pos;
    emit_u8(b, 0U);
    return patch_off;
}

static inline void patch_rel8(uint8_t *buf, uint32_t patch_off, uint32_t target_off) {
    buf[patch_off] = (uint8_t)(int8_t)((int32_t)target_off - (int32_t)(patch_off + 1U));
}

static void jit_emit_l1_lookup_inline(jit_ctx_t *jc, int ic_slot) {
    jit_buf_t *b = &jc->b;
    if (ic_slot >= 0) {
        /* Compact per-site IC check with 2-byte rel8 JNEs (-12B/site) and va_pc-first
         * comparison order: hit -> direct TB jump; miss -> fast early reject into
         * shared trampoline L1 lookup + IC fill. */
        emit_mov_r64_m64(b, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_icache));
        int32_t off = (int32_t)((uint32_t)ic_slot * (uint32_t)sizeof(rv64_l1_entry_t));
        if (off != 0) {
            emit_lea_disp(b, X64_RDX, X64_RDX, off);
        }
        emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
        uint32_t m_va = emit_jcc_rel8_placeholder(b, X64_CC_NE);
        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_tag));
        emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
        uint32_t m_tag = emit_jcc_rel8_placeholder(b, X64_CC_NE);
        emit_alu_r32_m32(b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
        uint32_t m_flg = emit_jcc_rel8_placeholder(b, X64_CC_NE);
        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4096);
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page), X64_RAX);
        emit_jmp_m64(b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel8(b->buf, m_va,  b->pos);
            patch_rel8(b->buf, m_tag, b->pos);
            patch_rel8(b->buf, m_flg, b->pos);
        }
        emit_jmp_to(b, jc->jit->ic_miss_off);
        return;
    }
    uint32_t ic_dummy[1]; (void)ic_dummy;
    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 1U);
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 15U);
    emit_alu_r32_r32(b, 0x33U, X64_RDX, X64_RCX);
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 29U);
    emit_alu_r32_r32(b, 0x33U, X64_RDX, X64_RCX);
    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_tag));
    emit_alu_r32_r32(b, 0x33U, X64_RDX, X64_RCX);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_L1_MASK);
    emit_shift_r64_imm(b, SH_EXT_SHL, X64_RDX, 5U);
    emit_alu_r64_m64(b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_cache));
    emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
    uint32_t lm1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
    uint32_t lm2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r32_m32(b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
    uint32_t lm3 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4096);
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page), X64_RAX);
    emit_jmp_m64(b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, lm1, b->pos);
        patch_rel32(b->buf, lm2, b->pos);
        patch_rel32(b->buf, lm3, b->pos);
    }
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_jmp_to(b, jc->jit->exit_epilogue_off);
}

/* ============================================================================
 * Inline SoftMMU Load & Store Codegen (~8 x86_64 insns, Unified Bare & Sv39!)
 * ========================================================================== */

static void jit_emit_va_compute(jit_ctx_t *jc, uint32_t rs1, int32_t imm) {
    jit_buf_t *b = &jc->b;
    if (rs1 == 0U) {
        emit_mov_r64_imm64(b, X64_RAX, (uint64_t)(int64_t)imm);
        return;
    }
    if (jc->const_kind[rs1] == CONST_ABS) {
        uint64_t addr = jc->const_val[rs1] + (uint64_t)(int64_t)imm;
        emit_mov_r64_imm64(b, X64_RAX, addr);
        return;
    }
    if (jc->const_kind[rs1] == CONST_PCREL) {
        int64_t total = (int64_t)(int32_t)jc->const_val[rs1] + (int64_t)imm;
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
        if (fit_i32((uint64_t)total)) {
            if (total != 0LL) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)total);
            }
        } else {
            emit_mov_r64_imm64(b, X64_RCX, (uint64_t)total);
            emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
        }
        return;
    }
    int hr = jit_get_gpr_hreg_read(jc, rs1);
    if (hr >= 0) {
        if (imm != 0) {
            emit_lea_disp(b, X64_RAX, hr, imm);
        } else {
            emit_mov_r64_r64(b, X64_RAX, hr);
        }
    } else {
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
        if (imm != 0) {
            emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, imm);
        }
    }
}

/* Emit single-compare SoftMMU lookup (unified Bare & Sv39, zero extra SMC/LR-SC checks!).
 * Input:  RAX = va, tlb_base_reg = R13 (tlb_r) or R14 (tlb_w) or R8 (SC real tlb_w)
 * Output: RAX = host_ptr (and if save_va_to_r8: R8 = va, RCX = ((va >> 8) & 0xFFF0))
 */
static void jit_emit_softmmu_translate(jit_ctx_t *jc, int tlb_base_reg, int width,
                                       uint16_t stub_idx, uint8_t refill_kind,
                                       bool save_va_to_r8) {
    jit_buf_t *b = &jc->b;
    uint16_t refill_idx = jit_alloc_refill_stub(jc, stub_idx, refill_kind);

    /* idx*16 = (va >> 8) & 0xFFF0 */
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF0);

    /* expected_tag = (va + (width - 1)) & ~0xFFFULL (catches cross-page, wrap, invalid, bit-0 slow!) */
    if (width > 1) {
        emit_lea_disp(b, X64_RDX, X64_RAX, width - 1);
    } else {
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    }
    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RDX, -4096);

    /* Single compare against tlb_base[idx].tag */
    emit_alu_r64_sib(b, 0x3BU, X64_RDX, tlb_base_reg, X64_RCX, 0, 0);
    jit_emit_jcc_refill(jc, X64_CC_NE, refill_idx);

    if (save_va_to_r8) {
        if (tlb_base_reg == X64_R8) {
            /* tlb_base is in R8: preserve va via RDX before overwriting R8 */
            emit_mov_r64_r64(b, X64_RDX, X64_RAX);
            emit_alu_r64_sib(b, 0x03U, X64_RAX, X64_R8, X64_RCX, 0, 8);
            emit_mov_r64_r64(b, X64_R8, X64_RDX);
        } else {
            emit_mov_r64_r64(b, X64_R8, X64_RAX);
            emit_alu_r64_sib(b, 0x03U, X64_RAX, tlb_base_reg, X64_RCX, 0, 8);
        }
    } else {
        /* RAX = va + tlb_base[idx].addend -> host_ptr! */
        emit_alu_r64_sib(b, 0x03U, X64_RAX, tlb_base_reg, X64_RCX, 0, 8);
    }

    jc->refill_stubs[refill_idx].resume_off = b->pos;
}

static void jit_emit_load_ex(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                             uint32_t rd, uint32_t rs1, int32_t imm, uint32_t idx_g,
                             int width, bool is_signed, bool is_fp,
                             uint16_t insn_off, uint16_t retired_before,
                             int cache_slot) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);

    uint32_t slow_insn = JIT_UNLIKELY(idx_g != 0U) ? (insn & ~1U) : insn;
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, slow_insn, insn_len, SLOW_KIND_LD, insn_off, retired_before);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    if (JIT_UNLIKELY(idx_g != 0U)) {
        int hb = (rs1 != 0U && jc->const_kind[rs1] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, rs1) : -1;
        int hi = (jc->const_kind[idx_g] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, idx_g) : -1;
        if (hb >= 0 && hi >= 0) {
            emit_lea_sib(b, X64_RAX, hb, hi, 0, 0);
        } else {
            jit_emit_va_compute(jc, rs1, 0);
            if (hi >= 0) {
                emit_alu_r64_r64(b, 0x03U, X64_RAX, hi);
            } else {
                jit_load_gpr64(jc, X64_RCX, idx_g);
                emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
            }
        }
    } else {
        jit_emit_va_compute(jc, rs1, imm);
    }

    if (cache_slot >= 0 && cache_slot < (int)jc->num_load_cache_slots &&
        jc->num_load_cache_jobs < X64_MAX_LOAD_CACHE_JOBS) {
        int r_tag = jc->cache_tag_reg[cache_slot];
        int r_add = jc->cache_add_reg[cache_slot];
        int32_t off_tag = X64_CACHE_STACK_BASE + cache_slot * 16;
        int32_t off_add = off_tag + 8;

        /* Single-branch aligned page check: (va & (-4096 | (width - 1))) == cached_tag.
         * Bit 11 is 0 for all 64-bit VAs (never matches INVALID_TAG = 0x800), and matching
         * a 4 KiB-aligned page P proves both same-page start and natural alignment! */
        int32_t align_page_mask = -4096 | (width - 1);
        emit_mov_r64_r64(b, X64_RCX, X64_RAX);
        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, align_page_mask);
        if (r_tag >= 0) emit_alu_r64_r64(b, 0x3BU, X64_RCX, r_tag);
        else            emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RSP, off_tag);
        uint32_t miss1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        int idx_reg = r_add;
        if (r_add < 0) {
            emit_mov_r64_m64(b, X64_RDX, X64_RSP, off_add);
            idx_reg = X64_RDX;
        }
        uint32_t resume_off = b->pos;
        x64_load_cache_job_t *cj = &jc->load_cache_jobs[jc->num_load_cache_jobs++];
        cj->miss_patch1 = miss1;
        cj->resume_off = resume_off;
        cj->slow_stub_idx = stub_idx;
        cj->slot = (uint8_t)cache_slot;
        cj->width = (uint8_t)width;
        cj->is_store = false;

        if (!is_fp) {
            if (rd != 0U) {
                int hr = jit_get_gpr_hreg_write(jc, rd);
                int dst = (hr >= 0) ? hr : X64_RAX;
                emit_load_gpr_sib(b, width, is_signed, dst, X64_RAX, idx_reg, 0);
                if (hr < 0) {
                    emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                }
            }
            return;
        }
        /* For FLW/FLD: form host_ptr = RAX + idx_reg and share NaN-box/XMM tail below */
        emit_alu_r64_r64(b, 0x03U, X64_RAX, idx_reg);
    } else {
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
        jit_emit_softmmu_translate(jc, X64_R8, width, stub_idx, REFILL_READ, false);
    }

    if (is_fp) {
        if (width == 4) {
            emit_mov_r32_m32(b, X64_RAX, X64_RAX, 0);
            if (JIT_LIKELY((jc->tb_flags & TB_FLAG_LA64) == 0U)) {
                emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
            }
            emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
        } else {
            int hx = jit_get_fpr_xmm_write(jc, rd);
            if (hx >= 0) {
                emit_movq_xmm_m64(b, hx, X64_RAX, 0);
            } else {
                emit_mov_r64_m64(b, X64_RAX, X64_RAX, 0);
                emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
            }
        }
        jc->fp_dirty_so_far = true;
        if (jc->fp_dirty_inline) {
            jit_emit_mark_fp_dirty(b);
        }
    } else if (rd != 0U) {
        int hr = jit_get_gpr_hreg_write(jc, rd);
        int dst = (hr >= 0) ? hr : X64_RAX;
        if (width == 1) {
            if (is_signed) emit_movsx_r64_m8(b, dst, X64_RAX, 0);
            else           emit_movzx_r32_m8(b, dst, X64_RAX, 0);
        } else if (width == 2) {
            if (is_signed) emit_movsx_r64_m16(b, dst, X64_RAX, 0);
            else           emit_movzx_r32_m16(b, dst, X64_RAX, 0);
        } else if (width == 4) {
            if (is_signed) emit_movsxd_r64_m32(b, dst, X64_RAX, 0);
            else           emit_mov_r32_m32(b, dst, X64_RAX, 0);
        } else {
            emit_mov_r64_m64(b, dst, X64_RAX, 0);
        }
        if (hr < 0) {
            emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
        }
    }
}

static void jit_emit_load(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                          uint32_t rd, uint32_t rs1, int32_t imm,
                          int width, bool is_signed, bool is_fp,
                          uint16_t insn_off, uint16_t retired_before) {
    jit_emit_load_ex(jc, insn, insn_len, rd, rs1, imm, 0U, width, is_signed, is_fp,
                     insn_off, retired_before, -1);
}

/* Emit coalesced same-base multi-load burst:
 * 1 SoftMMU range check for `[base + min_off .. base + min_off + span - 1]`
 * followed by `len` single-instruction `[rax + rel_disp]` loads! */
static bool jit_emit_load_burst(jit_ctx_t *jc, const jit_insn_t *insns, uint16_t i,
                                const jit_load_burst_t *bl) {
    if (jc->mprv_active || jc->num_burst_stubs >= X64_MAX_BURST_STUBS ||
        (!jc->is_self_loop && bl->len < 3U)) {
        return false;
    }
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    if (jc->gpr_to_slot[bl->base] >= 0) {
        (void)jit_get_gpr_hreg_read(jc, bl->base);
    }

    /* Snapshot exact pre-burst allocator/const state for out-of-line cold fallback */
    x64_burst_stub_t *bs = &jc->burst_stubs[jc->num_burst_stubs++];
    bs->head_idx = i;
    bs->len = bl->len;
    bs->fp_dirty_so_far = jc->fp_dirty_so_far;
    bs->fp_flags_so_far = jc->fp_flags_so_far;
    memcpy(bs->slot_loaded, jc->slot_loaded, sizeof(bs->slot_loaded));
    memcpy(bs->slot_dirty, jc->slot_dirty, sizeof(bs->slot_dirty));
    bs->const_pending_mask = jc->const_pending_mask;
    memcpy(bs->const_kind, jc->const_kind, sizeof(bs->const_kind));
    memcpy(bs->const_val, jc->const_val, sizeof(bs->const_val));

    /* Compute RAX = va_min = base + min_off */
    jit_emit_va_compute(jc, bl->base, (int32_t)bl->min_off);
    emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));

    /* idx*16 = (va_min >> 8) & 0xFFF0 */
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF0);

    /* expected_tag = (va_min + span - 1) & ~0xFFFULL: single compare proves the
     * ENTIRE `[va_min .. va_min + span - 1]` range lies on one valid 4 KiB page! */
    if (bl->span > 1U) {
        emit_lea_disp(b, X64_RDX, X64_RAX, (int32_t)bl->span - 1);
    } else {
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    }
    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RDX, -4096);
    emit_alu_r64_sib(b, 0x3BU, X64_RDX, X64_R8, X64_RCX, 0, 0);
    bs->miss_patch_off = emit_jcc_rel32_placeholder(b, X64_CC_NE);

    /* RAX = host_min = va_min + tlb[idx].addend */
    emit_alu_r64_sib(b, 0x03U, X64_RAX, X64_R8, X64_RCX, 0, 8);

    for (uint8_t m = 0U; m < bl->len; m++) {
        const jit_insn_t *ld = &insns[i + m];
        if (ld->rd == 0U) continue;
        int32_t rel = jit_imm_i(ld->insn) - (int32_t)bl->min_off;
        uint32_t f3 = ld->f3;
        int width = (f3 == 0U || f3 == 4U) ? 1 :
                    (f3 == 1U || f3 == 5U) ? 2 :
                    (f3 == 2U || f3 == 6U) ? 4 : 8;
        bool is_signed = (f3 <= 2U);
        int hr = jit_get_gpr_hreg_write(jc, ld->rd);
        int dst = (hr >= 0) ? hr : X64_RCX; /* keep RAX = host_min intact! */
        if (width == 1) {
            if (is_signed) emit_movsx_r64_m8(b, dst, X64_RAX, rel);
            else           emit_movzx_r32_m8(b, dst, X64_RAX, rel);
        } else if (width == 2) {
            if (is_signed) emit_movsx_r64_m16(b, dst, X64_RAX, rel);
            else           emit_movzx_r32_m16(b, dst, X64_RAX, rel);
        } else if (width == 4) {
            if (is_signed) emit_movsxd_r64_m32(b, dst, X64_RAX, rel);
            else           emit_mov_r32_m32(b, dst, X64_RAX, rel);
        } else {
            emit_mov_r64_m64(b, dst, X64_RAX, rel);
        }
        if (hr < 0) {
            emit_mov_m64_r64(b, X64_RBX, rv_reg_off(ld->rd), X64_RCX);
        }
    }
    bs->done_off = b->pos;
    return true;
}

static void jit_emit_store_ex(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                              uint32_t rs1, uint32_t rs2, int32_t imm, uint32_t idx_g,
                              int width, bool is_fp,
                              uint16_t insn_off, uint16_t retired_before,
                              int cache_slot) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);

    uint32_t slow_insn = JIT_UNLIKELY(idx_g != 0U) ? (insn & ~1U) : insn;
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, slow_insn, insn_len, SLOW_KIND_ST, insn_off, retired_before);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    if (JIT_UNLIKELY(idx_g != 0U)) {
        int hb = (rs1 != 0U && jc->const_kind[rs1] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, rs1) : -1;
        int hi = (jc->const_kind[idx_g] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, idx_g) : -1;
        if (hb >= 0 && hi >= 0) {
            emit_lea_sib(b, X64_RAX, hb, hi, 0, 0);
        } else {
            jit_emit_va_compute(jc, rs1, 0);
            if (hi >= 0) {
                emit_alu_r64_r64(b, 0x03U, X64_RAX, hi);
            } else {
                jit_load_gpr64(jc, X64_RCX, idx_g);
                emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
            }
        }
    } else {
        jit_emit_va_compute(jc, rs1, imm);
    }

    if (cache_slot >= 0 && cache_slot < (int)jc->num_load_cache_slots &&
        jc->num_load_cache_jobs < X64_MAX_LOAD_CACHE_JOBS) {
        int r_tag = jc->cache_tag_reg[cache_slot];
        int r_add = jc->cache_add_reg[cache_slot];
        int32_t off_tag = X64_CACHE_STACK_BASE + cache_slot * 16;
        int32_t off_add = off_tag + 8;

        int32_t align_page_mask = -4096 | (width - 1);
        emit_mov_r64_r64(b, X64_RCX, X64_RAX);
        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, align_page_mask);
        if (r_tag >= 0) emit_alu_r64_r64(b, 0x3BU, X64_RCX, r_tag);
        else            emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RSP, off_tag);
        uint32_t miss1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        int idx_reg = r_add;
        if (r_add < 0) {
            emit_mov_r64_m64(b, X64_RDX, X64_RSP, off_add);
            idx_reg = X64_RDX;
        }
        uint32_t resume_off = b->pos;
        x64_load_cache_job_t *cj = &jc->load_cache_jobs[jc->num_load_cache_jobs++];
        cj->miss_patch1 = miss1;
        cj->resume_off = resume_off;
        cj->slow_stub_idx = stub_idx;
        cj->slot = (uint8_t)cache_slot;
        cj->width = (uint8_t)width;
        cj->is_store = true;

        if (!is_fp) {
            int val_reg = X64_RCX;
            int hr2 = (rs2 != 0U && jc->const_kind[rs2] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, rs2) : -1;
            if (hr2 >= 0) {
                val_reg = hr2;
            } else {
                jit_load_gpr64(jc, X64_RCX, rs2);
            }
            emit_store_gpr_sib(b, width, val_reg, X64_RAX, idx_reg, 0);
            return;
        }
        emit_alu_r64_r64(b, 0x03U, X64_RAX, idx_reg);
    } else {
        jit_emit_softmmu_translate(jc, X64_R14, width, stub_idx, REFILL_WRITE, false);
    }

    int val_reg = X64_RCX;
    if (is_fp) {
        if (width == 8) {
            int hx = jit_get_fpr_xmm_read(jc, rs2);
            if (hx >= 0) {
                emit_movq_r64_xmm(b, X64_RCX, hx);
            } else {
                emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_freg_off(rs2));
            }
        } else {
            emit_mov_r32_m32(b, X64_RCX, X64_RBX, rv_freg_off(rs2));
        }
    } else {
        int hr2 = (rs2 != 0U && jc->const_kind[rs2] == CONST_NONE) ? jit_get_gpr_hreg_read(jc, rs2) : -1;
        if (hr2 >= 0) {
            val_reg = hr2;
        } else {
            jit_load_gpr64(jc, X64_RCX, rs2);
        }
    }

    if (width == 1)      emit_mov_m8_r8(b, X64_RAX, 0, val_reg);
    else if (width == 2) emit_mov_m16_r16(b, X64_RAX, 0, val_reg);
    else if (width == 4) emit_mov_m32_r32(b, X64_RAX, 0, val_reg);
    else                 emit_mov_m64_r64(b, X64_RAX, 0, val_reg);
}

/* ============================================================================
 * Inline RV64A Atomics (LR.W/D, SC.W/D, AMO*.W/D — Unified SoftMMU!)
 * ========================================================================== */

static void jit_emit_atomic(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                            uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2,
                            uint32_t f5, uint16_t insn_off, uint16_t retired_before) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    jit_emit_load_cache_inval_all(jc);

    int width = (f3 == 2U) ? 4 : 8;
    bool is_lr = (f5 == 0x02U);
    bool is_sc = (f5 == 0x03U);

    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, insn_len, SLOW_KIND_AMO, insn_off, retired_before);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }
    if (jc->is_smp && (is_lr || is_sc)) {
        /* SMP LR/SC: precise C helper keeps cross-hart reservations and ABA coherent. */
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    /* RAX = virtual address (ctx->regs[rs1]) */
    jit_load_gpr64(jc, X64_RAX, rs1);

    /* Natural alignment check (required by RV64A; misaligned traps via interpreter) */
    emit_test_r8_imm8(b, X64_RAX, (uint8_t)(width - 1));
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

    if (is_lr) {
        /* LR.W / LR.D: SoftMMU read lookup (aligned -> width=1 check sufficient!) */
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
        jit_emit_softmmu_translate(jc, X64_R8, 1, stub_idx, REFILL_READ, true);
        /* On x86-64 TSO, LR.*.rl / LR.*.aqrl requires MFENCE before load so prior stores do not reorder past LR. */
        if (jc->is_smp && ((insn >> 25) & 1U) != 0U) {
            emit_mfence(b);
        }
        /* Arrives with RAX = host_ptr, R8 = va, RCX = ((va >> 8) & 0xFFF0) */
        if (width == 4) {
            emit_movsxd_r64_m32(b, X64_RDX, X64_RAX, 0);
        } else {
            emit_mov_r64_m64(b, X64_RDX, X64_RAX, 0);
        }
        emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 1U); /* idx * 8 */
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_pa_active));
        emit_mov_r64_sib(b, X64_RAX, X64_RAX, X64_RCX, 0, 0); /* pa_page */
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0xFFF);      /* va & 0xFFF */
        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RAX);          /* R8 = exact pa */
        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 1U);
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_addr), X64_R8);
        if (jc->is_smp) {
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, lr_res_val), X64_RDX);
        }
        /* Redirect R14 -> softmmu_empty so normal stores catch reservation with 0 inline checks! */
        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_empty));
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
        jit_store_gpr64(jc, rd, X64_RDX);
        return;
    }

    if (is_sc) {
        /* SC.W / SC.D: probe real softmmu_w_active (via R8) without disturbing R14 until translation succeeds! */
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
        jit_emit_softmmu_translate(jc, X64_R8, 1, stub_idx, REFILL_WRITE_SC, true);
        /* Arrives with RAX = host_ptr, R8 = va, RCX = ((va >> 8) & 0xFFF0) */
        emit_mov_r64_r64(b, X64_RDX, X64_RAX); /* RDX = host_ptr */
        emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 1U); /* idx * 8 */
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_pa_active));
        emit_mov_r64_sib(b, X64_RAX, X64_RAX, X64_RCX, 0, 0); /* pa_page */
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0xFFF);
        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RAX); /* R8 = exact pa */

        /* Load rs2 unconditionally BEFORE branching so lazy slot_loaded state is always valid! */
        jit_load_gpr64(jc, X64_RCX, rs2);
        /* Translation succeeded -> SC always clears res_valid, so restore R14 = softmmu_w_active! */
        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
        emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0);
        uint32_t je_fail1 = emit_jcc_rel32_placeholder(b, X64_CC_E);
        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
        emit_alu_r64_m64(b, 0x3BU, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_addr));
        uint32_t jne_fail2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        /* Reservation succeeded: write rs2 (in RCX), rd = 0 (or host-atomic CAS in SMP!) */
        if (jc->is_smp) {
            if (width == 4) {
                emit_mov_r32_m32(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, lr_res_val));
                emit_lock_cmpxchg_m32_r32(b, X64_RDX, X64_RCX);
            } else {
                emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, lr_res_val));
                emit_lock_cmpxchg_m64_r64(b, X64_RDX, X64_RCX);
            }
            emit_setcc_r8(b, 0x95U, X64_RAX); /* setne al: 0 on CAS success (ZF=1), 1 on failure */
            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
        } else {
            if (width == 4) emit_mov_m32_r32(b, X64_RDX, 0, X64_RCX);
            else            emit_mov_m64_r64(b, X64_RDX, 0, X64_RCX);
            emit_xor_r32_r32(b, X64_RAX, X64_RAX);
        }
        uint32_t jmp_sc_done = emit_jmp_rel32_placeholder(b);

        /* Reservation failed: rd = 1 */
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, je_fail1, b->pos);
            patch_rel32(b->buf, jne_fail2, b->pos);
        }
        emit_mov_r32_imm32(b, X64_RAX, 1U);

        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jmp_sc_done, b->pos);
        }
        if (JIT_UNLIKELY((jc->tb_flags & TB_FLAG_LA64) != 0U)) {
            emit_alu_r32_imm(b, ALU_EXT_XOR, X64_RAX, 1);
        }
        jit_store_gpr64(jc, rd, X64_RAX);
        return;
    }

    /* AMO*: SoftMMU write via R14 (reservation-empty view forces the slow path). */
    jit_emit_softmmu_translate(jc, X64_R14, 1, stub_idx, REFILL_WRITE, false);
    emit_mov_r64_r64(b, X64_RDX, X64_RAX); /* RDX = host_ptr */

    /* Load src = rs2 into R8 BEFORE loading/writing rd */
    if (width == 4) {
        jit_load_gpr32(jc, X64_R8, rs2);
        if (jc->is_smp) {
            if (f5 == 0x01U) { /* AMOSWAP.W -> LOCK XCHG */
                emit_mov_r32_r32(b, X64_RAX, X64_R8);
                emit_lock_xchg_m32_r32(b, X64_RDX, X64_RAX);
            } else if (f5 == 0x00U) { /* AMOADD.W -> LOCK XADD */
                emit_mov_r32_r32(b, X64_RAX, X64_R8);
                emit_lock_xadd_m32_r32(b, X64_RDX, X64_RAX);
            } else { /* AMO{XOR,AND,OR,MIN,MAX,MINU,MAXU}.W -> LOCK CMPXCHG retry loop */
                emit_mov_r32_m32(b, X64_RAX, X64_RDX, 0);
                uint32_t retry_off = b->pos;
                emit_mov_r32_r32(b, X64_RCX, X64_RAX);
                switch (f5) {
                    case 0x04U: emit_alu_r32_r32(b, 0x33U, X64_RCX, X64_R8); break;
                    case 0x0CU: emit_alu_r32_r32(b, 0x23U, X64_RCX, X64_R8); break;
                    case 0x08U: emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_R8); break;
                    case 0x10U:
                        emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r32_r32(b, X64_CC_L, X64_RCX, X64_R8);
                        break;
                    case 0x14U:
                        emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r32_r32(b, X64_CC_G, X64_RCX, X64_R8);
                        break;
                    case 0x18U:
                        emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r32_r32(b, X64_CC_B, X64_RCX, X64_R8);
                        break;
                    default:
                        emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r32_r32(b, X64_CC_A, X64_RCX, X64_R8);
                        break;
                }
                emit_lock_cmpxchg_m32_r32(b, X64_RDX, X64_RCX);
                emit_jcc_to(b, X64_CC_NE, retry_off);
            }
        } else {
            emit_mov_r32_m32(b, X64_RAX, X64_RDX, 0); /* EAX = old_u */
            emit_mov_r32_r32(b, X64_RCX, X64_RAX);    /* ECX = new_u */
            switch (f5) {
                case 0x01U: emit_mov_r32_r32(b, X64_RCX, X64_R8); break; /* AMOSWAP */
                case 0x00U: emit_alu_r32_r32(b, 0x03U, X64_RCX, X64_R8); break; /* AMOADD */
                case 0x04U: emit_alu_r32_r32(b, 0x33U, X64_RCX, X64_R8); break; /* AMOXOR */
                case 0x0CU: emit_alu_r32_r32(b, 0x23U, X64_RCX, X64_R8); break; /* AMOAND */
                case 0x08U: emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_R8); break; /* AMOOR */
                case 0x10U: /* AMOMIN */
                    emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r32_r32(b, X64_CC_L, X64_RCX, X64_R8);
                    break;
                case 0x14U: /* AMOMAX */
                    emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r32_r32(b, X64_CC_G, X64_RCX, X64_R8);
                    break;
                case 0x18U: /* AMOMINU */
                    emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r32_r32(b, X64_CC_B, X64_RCX, X64_R8);
                    break;
                default: /* 0x1CU AMOMAXU */
                    emit_alu_r32_r32(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r32_r32(b, X64_CC_A, X64_RCX, X64_R8);
                    break;
            }
            emit_mov_m32_r32(b, X64_RDX, 0, X64_RCX);
        }
        if (rd != 0U) {
            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
            jit_store_gpr64(jc, rd, X64_RAX);
        }
    } else {
        jit_load_gpr64(jc, X64_R8, rs2);
        if (jc->is_smp) {
            if (f5 == 0x01U) { /* AMOSWAP.D -> LOCK XCHG */
                emit_mov_r64_r64(b, X64_RAX, X64_R8);
                emit_lock_xchg_m64_r64(b, X64_RDX, X64_RAX);
            } else if (f5 == 0x00U) { /* AMOADD.D -> LOCK XADD */
                emit_mov_r64_r64(b, X64_RAX, X64_R8);
                emit_lock_xadd_m64_r64(b, X64_RDX, X64_RAX);
            } else { /* AMO{XOR,AND,OR,MIN,MAX,MINU,MAXU}.D -> LOCK CMPXCHG retry loop */
                emit_mov_r64_m64(b, X64_RAX, X64_RDX, 0);
                uint32_t retry_off = b->pos;
                emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                switch (f5) {
                    case 0x04U: emit_alu_r64_r64(b, 0x33U, X64_RCX, X64_R8); break;
                    case 0x0CU: emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_R8); break;
                    case 0x08U: emit_alu_r64_r64(b, 0x0BU, X64_RCX, X64_R8); break;
                    case 0x10U:
                        emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r64_r64(b, X64_CC_L, X64_RCX, X64_R8);
                        break;
                    case 0x14U:
                        emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r64_r64(b, X64_CC_G, X64_RCX, X64_R8);
                        break;
                    case 0x18U:
                        emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r64_r64(b, X64_CC_B, X64_RCX, X64_R8);
                        break;
                    default:
                        emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                        emit_cmovcc_r64_r64(b, X64_CC_A, X64_RCX, X64_R8);
                        break;
                }
                emit_lock_cmpxchg_m64_r64(b, X64_RDX, X64_RCX);
                emit_jcc_to(b, X64_CC_NE, retry_off);
            }
        } else {
            emit_mov_r64_m64(b, X64_RAX, X64_RDX, 0); /* RAX = old_u */
            emit_mov_r64_r64(b, X64_RCX, X64_RAX);    /* RCX = new_u */
            switch (f5) {
                case 0x01U: emit_mov_r64_r64(b, X64_RCX, X64_R8); break;
                case 0x00U: emit_alu_r64_r64(b, 0x03U, X64_RCX, X64_R8); break;
                case 0x04U: emit_alu_r64_r64(b, 0x33U, X64_RCX, X64_R8); break;
                case 0x0CU: emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_R8); break;
                case 0x08U: emit_alu_r64_r64(b, 0x0BU, X64_RCX, X64_R8); break;
                case 0x10U:
                    emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r64_r64(b, X64_CC_L, X64_RCX, X64_R8);
                    break;
                case 0x14U:
                    emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r64_r64(b, X64_CC_G, X64_RCX, X64_R8);
                    break;
                case 0x18U:
                    emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r64_r64(b, X64_CC_B, X64_RCX, X64_R8);
                    break;
                default:
                    emit_alu_r64_r64(b, 0x3BU, X64_R8, X64_RCX);
                    emit_cmovcc_r64_r64(b, X64_CC_A, X64_RCX, X64_R8);
                    break;
            }
            emit_mov_m64_r64(b, X64_RDX, 0, X64_RCX);
        }
        if (rd != 0U) {
            jit_store_gpr64(jc, rd, X64_RAX);
        }
    }
}

/* ============================================================================
 * RV64F / RV64D Inline SSE2 / FMA3 Codegen Helpers
 * ========================================================================== */

/* Unbox RV64F single-precision value from ctx->fregs[f] into `dst_gpr` (low 32 bits).
 * Clobbers RDX and EFLAGS.
 */
static void jit_unbox_f32_to_gpr_ex(jit_buf_t *b, int dst_gpr, uint32_t f, bool is_la64) {
    if (JIT_UNLIKELY(is_la64)) {
        emit_mov_r32_m32(b, dst_gpr, X64_RBX, rv_freg_off(f));
        return;
    }
    emit_mov_r64_m64(b, dst_gpr, X64_RBX, rv_freg_off(f));
    emit_mov_r64_r64(b, X64_RDX, dst_gpr);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 32U);
    emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RDX, -1);
    uint32_t je_ok = emit_jcc_rel32_placeholder(b, X64_CC_E);
    emit_mov_r32_imm32(b, dst_gpr, RV_CANONICAL_NAN_F);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, je_ok, b->pos);
    }
}

static void jit_unbox_f32_to_xmm_ex(jit_buf_t *b, int dst_xmm, uint32_t f, bool is_la64) {
    if (JIT_UNLIKELY(is_la64)) {
        emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_freg_off(f));
        emit_movd_xmm_r32(b, dst_xmm, X64_RAX);
        return;
    }
    jit_unbox_f32_to_gpr_ex(b, X64_RAX, f, false);
    emit_movd_xmm_r32(b, dst_xmm, X64_RAX);
}
#define jit_unbox_f32_to_gpr(buf_p, dg, fr) jit_unbox_f32_to_gpr_ex((buf_p), (dg), (fr), (jc.tb_flags & TB_FLAG_LA64) != 0U)
#define jit_unbox_f32_to_xmm(buf_p, dx, fr) jit_unbox_f32_to_xmm_ex((buf_p), (dx), (fr), (jc.tb_flags & TB_FLAG_LA64) != 0U)

/* Canonicalize NaN in `xmm` (double) to RV_CANONICAL_NAN_D (0x7FF8000000000000). */
static void jit_canon_nan_d(jit_buf_t *b, int xmm) {
    emit_ucomisd(b, xmm, xmm);
    uint32_t jnp_ok = emit_jcc_rel32_placeholder(b, X64_CC_NP);
    emit_mov_r64_imm64(b, X64_RAX, RV_CANONICAL_NAN_D);
    emit_movq_xmm_r64(b, xmm, X64_RAX);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jnp_ok, b->pos);
    }
}

/* Canonicalize NaN in `xmm` (float) and NaN-box store to ctx->fregs[rd]. */
static void jit_canon_box_store_f32_ex(jit_buf_t *b, uint32_t rd, int xmm, bool is_la64) {
    emit_ucomiss(b, xmm, xmm);
    uint32_t jnp_ok = emit_jcc_rel32_placeholder(b, X64_CC_NP);
    if (JIT_UNLIKELY(is_la64)) {
        emit_mov_r32_imm32(b, X64_RAX, RV_CANONICAL_NAN_F);
    } else {
        emit_mov_r64_imm64(b, X64_RAX, RV_NAN_BOX_MASK | (uint64_t)RV_CANONICAL_NAN_F);
    }
    uint32_t jmp_store = emit_jmp_rel32_placeholder(b);

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jnp_ok, b->pos);
    }
    emit_movd_r32_xmm(b, X64_RAX, xmm); /* zero-extends eax -> rax */
    if (JIT_LIKELY(!is_la64)) {
        emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
    }

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jmp_store, b->pos);
    }
    emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
}
#define jit_canon_box_store_f32(buf_p, rd_v, xm) jit_canon_box_store_f32_ex((buf_p), (rd_v), (xm), (jc.tb_flags & TB_FLAG_LA64) != 0U)

static void jit_note_fp_write(jit_ctx_t *jc) {
    jc->fp_dirty_so_far = true;
    if (jc->fp_dirty_inline) {
        jit_emit_mark_fp_dirty(&jc->b);
    }
}

/* ============================================================================
 * RV64M Inline Division / Remainder (Exact RISC-V Edge Cases)
 * ========================================================================== */

static void jit_emit_divrem64(jit_ctx_t *jc, uint32_t rd, uint32_t rs1, uint32_t rs2,
                              bool is_signed, bool is_rem) {
    if (rd == 0U) return;
    jit_buf_t *b = &jc->b;
    jit_inval_zf(jc);

    jit_load_gpr64(jc, X64_RAX, rs1);
    jit_load_gpr64(jc, X64_RCX, rs2);

    emit_test_r64_r64(b, X64_RCX, X64_RCX);
    uint32_t jz_zero = emit_jcc_rel32_placeholder(b, X64_CC_E);

    uint32_t jmp_ovf_done = 0U;
    if (is_signed) {
        emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RCX, -1);
        uint32_t jne_div1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        emit_mov_r64_imm64(b, X64_R8, 0x8000000000000000ULL);
        emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_R8);
        uint32_t jne_div2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        if (is_rem) {
            emit_xor_r32_r32(b, X64_RDX, X64_RDX);
        }
        jmp_ovf_done = emit_jmp_rel32_placeholder(b);

        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jne_div1, b->pos);
            patch_rel32(b->buf, jne_div2, b->pos);
        }
        emit_cqo(b);
        emit_idiv_r64(b, X64_RCX);
    } else {
        emit_xor_r32_r32(b, X64_RDX, X64_RDX);
        emit_div_r64(b, X64_RCX);
    }
    uint32_t jmp_normal_done = emit_jmp_rel32_placeholder(b);

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_zero, b->pos);
    }
    if (is_rem) {
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    } else {
        emit_mov_r64_imm64(b, X64_RAX, UINT64_MAX);
    }

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jmp_normal_done, b->pos);
        if (is_signed) {
            patch_rel32(b->buf, jmp_ovf_done, b->pos);
        }
    }
    jit_store_gpr64(jc, rd, is_rem ? X64_RDX : X64_RAX);
}

static void jit_emit_divrem32(jit_ctx_t *jc, uint32_t rd, uint32_t rs1, uint32_t rs2,
                              bool is_signed, bool is_rem) {
    if (rd == 0U) return;
    jit_buf_t *b = &jc->b;
    jit_inval_zf(jc);

    jit_load_gpr32(jc, X64_RAX, rs1);
    jit_load_gpr32(jc, X64_RCX, rs2);

    emit_test_r32_r32(b, X64_RCX, X64_RCX);
    uint32_t jz_zero = emit_jcc_rel32_placeholder(b, X64_CC_E);

    uint32_t jmp_ovf_done = 0U;
    if (is_signed) {
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, -1);
        uint32_t jne_div1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)0x80000000U);
        uint32_t jne_div2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        if (is_rem) {
            emit_xor_r32_r32(b, X64_RDX, X64_RDX);
        }
        jmp_ovf_done = emit_jmp_rel32_placeholder(b);

        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jne_div1, b->pos);
            patch_rel32(b->buf, jne_div2, b->pos);
        }
        emit_cdq(b);
        emit_idiv_r32(b, X64_RCX);
    } else {
        emit_xor_r32_r32(b, X64_RDX, X64_RDX);
        emit_div_r32(b, X64_RCX);
    }
    uint32_t jmp_normal_done = emit_jmp_rel32_placeholder(b);

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_zero, b->pos);
    }
    if (is_rem) {
        emit_mov_r32_r32(b, X64_RDX, X64_RAX);
    } else {
        emit_mov_r32_imm32(b, X64_RAX, UINT32_MAX);
    }

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jmp_normal_done, b->pos);
        if (is_signed) {
            patch_rel32(b->buf, jmp_ovf_done, b->pos);
        }
    }
    emit_movsxd_r64_r32(b, X64_RAX, is_rem ? X64_RDX : X64_RAX);
    jit_store_gpr64(jc, rd, X64_RAX);
}

/* ============================================================================
 * RVV 1.0 Mid-TB Helper & Baseline x86-64 SSE2 Inline Vector Codegen
 * ========================================================================== */

static void jit_emit_vec_mid(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i) {
    jit_buf_t *b = &jc->b;
    uint32_t insn = in->insn;
    uint32_t op   = in->opcode;
    uint32_t rd   = in->rd;
    uint32_t f3   = in->f3;

    jit_flush_const_pending(jc);
    jit_inval_zf(jc);

    /* Flush dirty GPR and FPR slots so C helper sees exact guest architectural state */
    uint8_t dirty_gpr = jit_current_dirty_gpr_mask(jc);
    uint8_t dirty_fpr = jit_current_dirty_fpr_mask(jc);
    if (dirty_gpr != 0U || dirty_fpr != 0U) {
        jit_emit_flush_slots(jc, dirty_gpr, dirty_fpr);
        if (!jc->is_self_loop) {
            for (int s = 0; s < jc->num_gpr_slots; s++) {
                jc->slot_dirty[s] = false;
            }
            for (int s = 0; s < jc->num_fpr_slots; s++) {
                jc->fpr_dirty[s] = false;
            }
        }
    }

    uint16_t trap_stub = jit_alloc_mem_slow_stub(jc, insn, in->len, SLOW_KIND_VEC, in->page_off, i);

    emit_mov_r32_imm32(b, X64_RAX, insn);
    uint64_t fn_vm = 0ULL;
    int64_t (*p_vm)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_vec_mid;
    memcpy(&fn_vm, &p_vm, sizeof(fn_vm));
    jit_emit_call_c_helper(jc, fn_vm);

    emit_test_r32_r32(b, X64_RAX, X64_RAX);
    if (op == 0x27U) {
        uint32_t jz_ok = emit_jcc_rel32_placeholder(b, X64_CC_E);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, 1);
        jit_emit_jcc_slow(jc, X64_CC_E, trap_stub);
        uint16_t smc_stub = jit_alloc_slow_stub_ex(jc, (uint16_t)(in->page_off + in->len),
                                                   (uint16_t)(i + 1U), false, false);
        uint32_t jmp_smc = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, jmp_smc, smc_stub);
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jz_ok, b->pos);
        }
    } else {
        jit_emit_jcc_slow(jc, X64_CC_NE, trap_stub);
    }

    bool writes_gpr = (op == 0x57U) &&
                      (f3 == 7U || (f3 == 2U && ((insn >> 26) & 0x3FU) == 0x10U));
    if (writes_gpr && rd != 0U) {
        jc->const_kind[rd] = CONST_NONE;
        jc->const_pending_mask &= ~(1U << rd);
        int hs = jc->gpr_to_slot[rd];
        if (hs >= 0) {
            emit_mov_r64_m64(b, k_gpr_slot_regs[hs], X64_RBX, rv_reg_off(rd));
            jc->slot_loaded[hs] = true;
            if (!jc->is_self_loop) {
                jc->slot_dirty[hs] = false;
            }
        }
    }

    bool writes_fpr = (op == 0x57U) &&
                      (f3 == 1U && ((insn >> 26) & 0x3FU) == 0x10U);
    if (writes_fpr) {
        int fs = jc->fpr_to_slot[rd];
        if (fs >= 0) {
            emit_movq_xmm_m64(b, k_fpr_slot_xmms[fs], X64_RBX, rv_freg_off(rd));
            jc->fpr_loaded[fs] = true;
            if (!jc->is_self_loop) {
                jc->fpr_dirty[fs] = false;
            }
        }
    }

    jc->known_vtype_valid = false;
    jc->known_vl_is_vlmax = false;
    jc->known_vstart_zero = true;
    jc->vs_dirty_emitted = true;
}

static void jit_emit_vec_mem(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i, bool is_store) {
    jit_buf_t *b = &jc->b;
    uint32_t insn = in->insn;
    uint32_t vreg = in->rd;   /* vd (load) or vs3 (store) */
    uint32_t rs1  = in->rs1;
    uint32_t rs2  = in->rs2;
    uint32_t nf   = (insn >> 29) & 0x7U;
    int eew_shift_i = jit_vec_width_to_eew_shift(in->f3);
    if (eew_shift_i < 0) {
        jit_emit_vec_mid(jc, in, i);
        return;
    }

    /* Whole-register load/store (vl{1,2,4,8}r / vs{1,2,4,8}r) — ignores vtype & vl! */
    if (rs2 == 0x08U) {
        uint32_t nreg = nf + 1U;
        uint32_t full_bytes = nreg * RV_VLENB;
        jit_flush_const_pending(jc);
        jit_inval_zf(jc);
        uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, in->len, SLOW_KIND_VEC, in->page_off, i);
        if (jc->mprv_active) {
            uint32_t poff = emit_jmp_rel32_placeholder(b);
            jit_add_slow_patch(jc, poff, stub_idx);
            return;
        }
        if (!jc->known_vstart_zero) {
            emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
        }
        jit_load_gpr64(jc, X64_RAX, rs1);
        if (!is_store) {
            emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
        }
        jit_emit_softmmu_translate(jc, is_store ? X64_R14 : X64_R8, (int)full_bytes,
                                   stub_idx, is_store ? REFILL_WRITE : REFILL_READ, false);
        for (uint32_t k = 0U; k < nreg; k++) {
            if (is_store) {
                emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vreg + k));
                emit_movdqu_m128_xmm(b, X64_RAX, (int32_t)(k * 16U), 0);
            } else {
                emit_movdqu_xmm_m128(b, 0, X64_RAX, (int32_t)(k * 16U));
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vreg + k), 0);
            }
        }
        if (!jc->vs_dirty_emitted) {
            jit_emit_mark_vs_dirty(b);
            jc->vs_dirty_emitted = true;
        }
        jc->known_vstart_zero = true;
        return;
    }

    /* Unit-stride unmasked vle{8,16,32,64}.v / vse{8,16,32,64}.v */
    uint32_t sew_s = jc->known_sew_shift;
    int32_t  lmul_s = jc->known_lmul_s;
    uint32_t vlmax = jc->known_vlmax;
    uint32_t nreg_v = jc->known_nreg;
    uint64_t spec_vtype = jc->known_vtype;
    bool need_vtype_guard = false;

    if (!jc->known_vtype_valid) {
        spec_vtype = jc->compile_vtype_hint;
        if (!jit_vec_decode_vtype(spec_vtype, &sew_s, &lmul_s, &vlmax, &nreg_v)) {
            jit_emit_vec_mid(jc, in, i);
            return;
        }
        need_vtype_guard = true;
    }

    int32_t emul_s = lmul_s + eew_shift_i - (int32_t)sew_s;
    if (emul_s < 0 || emul_s > 3) {
        jit_emit_vec_mid(jc, in, i);
        return;
    }
    uint32_t nreg_f = 1U << (uint32_t)emul_s;
    if (!jit_vec_aligned_group(vreg, nreg_f)) {
        jit_emit_vec_mid(jc, in, i);
        return;
    }

    uint32_t full_bytes = nreg_f * RV_VLENB;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, in->len, SLOW_KIND_VEC, in->page_off, i);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    if (need_vtype_guard) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)vlmax);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }

    jit_load_gpr64(jc, X64_RAX, rs1);
    if (!is_store) {
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
    }
    jit_emit_softmmu_translate(jc, is_store ? X64_R14 : X64_R8, (int)full_bytes,
                               stub_idx, is_store ? REFILL_WRITE : REFILL_READ, false);
    for (uint32_t k = 0U; k < nreg_f; k++) {
        if (is_store) {
            emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vreg + k));
            emit_movdqu_m128_xmm(b, X64_RAX, (int32_t)(k * 16U), 0);
        } else {
            emit_movdqu_xmm_m128(b, 0, X64_RAX, (int32_t)(k * 16U));
            emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vreg + k), 0);
        }
    }
    if (!jc->vs_dirty_emitted) {
        jit_emit_mark_vs_dirty(b);
        jc->vs_dirty_emitted = true;
    }
    jc->known_vtype_valid = true;
    jc->known_vtype = spec_vtype & 0xFFULL;
    jc->known_sew_shift = sew_s;
    jc->known_lmul_s = lmul_s;
    jc->known_vlmax = vlmax;
    jc->known_nreg = nreg_v;
    jc->known_vstart_zero = true;
    jc->known_vl_is_vlmax = true;
}

static uint16_t x86_vec_common_guards(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i,
                                      uint64_t spec_vtype, bool need_vtype_guard) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, in->insn, in->len, SLOW_KIND_VEC,
                                                 in->page_off, i);
    if (need_vtype_guard) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype),
                         (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        uint32_t vlmax = 0U, nreg = 0U;
        int32_t lmul = 0;
        uint32_t sew_s = 0U;
        if (jit_vec_decode_vtype(spec_vtype, &sew_s, &lmul, &vlmax, &nreg)) {
            emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl),
                             (int32_t)vlmax);
            jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
        }
    }
    return stub_idx;
}
static void x86_vec_finish(jit_ctx_t *jc, uint64_t spec_vtype, uint32_t sew_s, int32_t lmul_s,
                           uint32_t vlmax, uint32_t nreg) {
    jit_buf_t *b = &jc->b;
    if (!jc->vs_dirty_emitted) {
        jit_emit_mark_vs_dirty(b);
        jc->vs_dirty_emitted = true;
    }
    jc->known_vtype_valid = true;
    jc->known_vtype = spec_vtype & 0xFFULL;
    jc->known_sew_shift = sew_s;
    jc->known_lmul_s = lmul_s;
    jc->known_vlmax = vlmax;
    jc->known_nreg = nreg;
    jc->known_vstart_zero = true;
    jc->known_vl_is_vlmax = true;
}
static void x86_emit_vec_mask_cmp(jit_ctx_t *jc, const jit_insn_t *in, uint32_t sew, uint32_t lmax,
                                  uint32_t nreg) {
    jit_buf_t *b = &jc->b;
    bool vv = (in->f3 == 0U);
    bool vm = ((in->insn >> 25) & 1U) != 0U;
    bool vmsne = (((in->insn >> 26) & 0x3FU) == 0x19U);
    emit_sse2_p_rr(b, 0xEFU, 2, 2); /* pxor xmm2,xmm2 (computed mask accumulator) */
    if (!vv) {
        if (in->f3 == 3U) emit_mov_r64_imm64(b, X64_RAX, (uint64_t)(int64_t)jit_sign_extend32(in->rs1, 5));
        else jit_load_gpr64(jc, X64_RAX, in->rs1);
        emit_sse2_splat_rax(b, 1, sew);
    }
    uint32_t elems = 16U >> sew;
    for (uint32_t k = 0U; k < nreg; ++k) {
        if (vv) {
            emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rs2 + k));
            emit_movdqu_xmm_m128(b, 1, X64_RBX, rv_vreg_off(in->rs1 + k));
        } else {
            emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rs2 + k));
        }
        emit_sse2_p_rr(b, (sew == 0U) ? 0x74U : (sew == 1U) ? 0x75U : 0x76U, 0, 1);
        if (sew == 1U) {
            emit_sse2_p_rr(b, 0x63U, 0, 0); /* packsswb xmm0,xmm0 */
            emit_pmovmskb_r32_xmm(b, X64_RAX, 0);
            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0xFF);
        } else if (sew == 2U) {
            emit_sse2_p_rr(b, 0x6BU, 0, 0); /* packssdw */
            emit_sse2_p_rr(b, 0x63U, 0, 0); /* packsswb */
            emit_pmovmskb_r32_xmm(b, X64_RAX, 0);
            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x0F);
        } else {
            emit_pmovmskb_r32_xmm(b, X64_RAX, 0);
        }
        uint32_t bitoff = k * elems;
        emit_movq_xmm_r64(b, 0, X64_RAX);
        if (bitoff < 64U) {
            if (bitoff != 0U) emit_psllq_imm(b, 0, (uint8_t)bitoff);
        } else {
            uint32_t sh = bitoff - 64U;
            if (sh != 0U) emit_psllq_imm(b, 0, (uint8_t)sh);
            emit_pslldq_imm(b, 0, 8U);
        }
        emit_sse2_p_rr(b, 0xEBU, 2, 0); /* por xmm2,xmm0 */
    }
    uint64_t rlo = (lmax >= 64U) ? ~0ULL : (lmax == 0U ? 0ULL : ((1ULL << lmax) - 1ULL));
    uint64_t rhi = (lmax <= 64U) ? 0ULL : (lmax >= 128U ? ~0ULL : ((1ULL << (lmax - 64U)) - 1ULL));
    emit_mov_r64_imm64(b, X64_RAX, rlo);
    emit_movq_xmm_r64(b, 1, X64_RAX);
    emit_mov_r64_imm64(b, X64_RAX, rhi);
    emit_movq_xmm_r64(b, 0, X64_RAX);
    emit_sse2_p_rr(b, 0x6CU, 1, 0); /* punpcklqdq xmm1,xmm0: range mask */
    if (vmsne) {
        emit_sse2_p_rr(b, 0x76U, 0, 0); /* pcmpeqd xmm0,xmm0: all ones */
        emit_sse2_p_rr(b, 0xEFU, 2, 0); /* pxor xmm2,xmm0: invert */
    }
    emit_sse2_p_rr(b, 0xDBU, 2, 1); /* pand xmm2, range */
    if (!vm) {
        emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(0U));
        emit_sse2_p_rr(b, 0xDBU, 0, 1); /* active = v0 & range */
        emit_movdqu_xmm_m128(b, 1, X64_RBX, rv_vreg_off(in->rd));
        emit_sse2_p_rr(b, 0xDBU, 2, 0); /* comp & active */
        emit_sse2_p_rr(b, 0xDFU, 0, 1); /* pandn: (~active)&old */
        emit_sse2_p_rr(b, 0xEBU, 0, 2);
        emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(in->rd), 0);
    } else {
        emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rd));
        emit_sse2_p_rr(b, 0xDBU, 2, 1);
        emit_sse2_p_rr(b, 0xDFU, 1, 0); /* (~range)&old */
        emit_sse2_p_rr(b, 0xEBU, 1, 2);
        emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(in->rd), 1);
    }
}
static void x86_emit_vec_mask_reduce(jit_ctx_t *jc, const jit_insn_t *in, uint32_t lmax,
                                     bool is_vcpop) {
    jit_buf_t *b = &jc->b;
    bool vm = ((in->insn >> 25) & 1U) != 0U;
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_vreg_off(in->rs2));
    emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_vreg_off(in->rs2) + 8);
    if (!vm) {
        emit_mov_r64_m64(b, X64_RDX, X64_RBX, rv_vreg_off(0U));
        emit_mov_r64_m64(b, X64_R8, X64_RBX, rv_vreg_off(0U) + 8);
        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
        emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_R8);
    }
    if (lmax < 64U) {
        uint64_t mask = (lmax == 0U) ? 0ULL : ((1ULL << lmax) - 1ULL);
        emit_mov_r64_imm64(b, X64_R8, mask);
        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_R8);
        emit_xor_r32_r32(b, X64_RCX, X64_RCX);
    } else if (lmax == 64U) {
        emit_xor_r32_r32(b, X64_RCX, X64_RCX);
    } else if (lmax < 128U) {
        uint64_t mask = (1ULL << (lmax - 64U)) - 1ULL;
        emit_mov_r64_imm64(b, X64_R8, mask);
        emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_R8);
    }
    if (is_vcpop) {
        emit_popcnt_r64_r64(b, X64_RAX, X64_RAX);
        emit_popcnt_r64_r64(b, X64_RCX, X64_RCX);
        emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
        jit_store_gpr64(jc, in->rd, X64_RAX);
    } else {
        emit_test_r64_r64(b, X64_RAX, X64_RAX);
        uint32_t jz_low = emit_jcc_rel32_placeholder(b, X64_CC_E);
        if (jc->jit->has_tzcnt) emit_tzcnt_r64_r64(b, X64_RAX, X64_RAX);
        else emit_bsf_r64_r64(b, X64_RAX, X64_RAX);
        uint32_t jmp_done1 = emit_jmp_rel32_placeholder(b);
        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_low, b->pos);
        emit_test_r64_r64(b, X64_RCX, X64_RCX);
        uint32_t jz_none = emit_jcc_rel32_placeholder(b, X64_CC_E);
        if (jc->jit->has_tzcnt) emit_tzcnt_r64_r64(b, X64_RCX, X64_RCX);
        else emit_bsf_r64_r64(b, X64_RCX, X64_RCX);
        emit_lea_disp(b, X64_RAX, X64_RCX, 64);
        uint32_t jmp_done2 = emit_jmp_rel32_placeholder(b);
        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_none, b->pos);
        emit_mov_r64_imm64(b, X64_RAX, ~0ULL);
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jmp_done1, b->pos);
            patch_rel32(b->buf, jmp_done2, b->pos);
        }
        jit_store_gpr64(jc, in->rd, X64_RAX);
    }
}
static void x86_emit_vec_mul(jit_ctx_t *jc, const jit_insn_t *in, uint32_t sew, uint32_t nreg) {
    jit_buf_t *b = &jc->b;
    bool vv = (in->f3 == 2U);
    for (uint32_t k = 0U; k < nreg; ++k) {
        if (!vv) {
            jit_load_gpr64(jc, X64_RAX, in->rs1);
            emit_sse2_splat_rax(b, 1, sew);
        }
        emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rs2 + k));
        if (vv) emit_movdqu_xmm_m128(b, 1, X64_RBX, rv_vreg_off(in->rs1 + k));
        if (sew == 1U) {
            emit_sse2_p_rr(b, 0xD5U, 0, 1); /* pmullw xmm0,xmm1 */
        } else {
            emit_movdqa_xmm_xmm(b, 2, 0);
            emit_sse2_p_rr(b, 0xF4U, 0, 1); /* pmuludq xmm0,xmm1 */
            emit_psrlq_imm(b, 2, 32U);
            emit_psrlq_imm(b, 1, 32U);
            emit_sse2_p_rr(b, 0xF4U, 2, 1);
            emit_shufps(b, 0, 2, 0x88U);
            emit_pshufd(b, 0, 0, 0xD8U);
        }
        emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(in->rd + k), 0);
    }
}
static void x86_emit_vec_ext(jit_ctx_t *jc, const jit_insn_t *in, uint32_t sew, uint32_t nreg,
                             uint32_t delta, bool is_signed) {
    jit_buf_t *b = &jc->b;
    uint32_t src_sew = sew - delta;
    emit_sse2_p_rr(b, 0xEFU, 2, 2); /* xmm2 = zero */
    for (uint32_t k = 0U; k < nreg; ++k) {
        uint32_t src_base = (k * 16U) >> delta;
        uint32_t src_reg = src_base >> 4;
        uint32_t intra = src_base & 15U;
        emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(in->rs2 + src_reg));
        if (intra != 0U) emit_psrldq_imm(b, 0, (uint8_t)intra);
        for (uint32_t step = src_sew; step < sew; ++step) {
            if (step == 0U) {
                emit_sse2_p_rr(b, 0x60U, 0, 2); /* punpcklbw xmm0,xmm2 */
                if (is_signed) {
                    emit_psllw_imm(b, 0, 8U);
                    emit_psraw_imm(b, 0, 8U);
                }
            } else if (step == 1U) {
                if (is_signed) {
                    emit_movdqa_xmm_xmm(b, 1, 0);
                    emit_psraw_imm(b, 1, 15U);
                    emit_sse2_p_rr(b, 0x61U, 0, 1);
                } else {
                    emit_sse2_p_rr(b, 0x61U, 0, 2);
                }
            } else {
                if (is_signed) {
                    emit_movdqa_xmm_xmm(b, 1, 0);
                    emit_psrad_imm(b, 1, 31U);
                    emit_sse2_p_rr(b, 0x62U, 0, 1);
                } else {
                    emit_sse2_p_rr(b, 0x62U, 0, 2);
                }
            }
        }
        emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(in->rd + k), 0);
    }
}
static bool jit_emit_x86_vec_special(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i) {
    uint32_t f3 = in->f3;
    uint32_t f6 = (in->insn >> 26) & 0x3FU;
    bool vm = ((in->insn >> 25) & 1U) != 0U;
    bool is_mask_cmp = (f3 == 0U || f3 == 3U || f3 == 4U) && (f6 == 0x18U || f6 == 0x19U);
    bool is_mask_red = f3 == 2U && f6 == 0x10U && (in->rs1 == 0x10U || in->rs1 == 0x11U);
    bool is_vext = f3 == 2U && f6 == 0x12U && in->rs1 >= 2U && in->rs1 <= 7U;
    bool is_vmul = (f3 == 2U || f3 == 6U) && f6 == 0x25U;
    if (!is_mask_cmp && !is_mask_red && !is_vext && !is_vmul) return false;
    uint64_t spec_vtype = jc->known_vtype_valid ? jc->known_vtype : jc->compile_vtype_hint;
    uint32_t sew = 0U, vlmax = 0U, nreg = 0U;
    int32_t lmul = 0;
    if (!jit_vec_decode_vtype(spec_vtype, &sew, &lmul, &vlmax, &nreg)) {
        jit_emit_vec_mid(jc, in, i);
        return true;
    }
    bool need_vtype_guard = !jc->known_vtype_valid;
    uint32_t vext_delta = 0U;
    bool vext_signed = false;
    bool ok = true;
    if (is_mask_cmp) {
        ok = (lmul >= 0) && (sew <= 2U) && jit_vec_aligned_group(in->rs2, nreg) &&
             (f3 != 0U || jit_vec_aligned_group(in->rs1, nreg));
    } else if (is_mask_red) {
        ok = (in->rs1 != 0x10U) || jc->jit->has_popcnt;
    } else if (is_vext) {
        if (in->rs1 == 2U || in->rs1 == 3U) { vext_delta = 3U; vext_signed = (in->rs1 == 3U); }
        else if (in->rs1 == 4U || in->rs1 == 5U) { vext_delta = 2U; vext_signed = (in->rs1 == 5U); }
        else { vext_delta = 1U; vext_signed = (in->rs1 == 7U); }
        int32_t src_lmul = lmul - (int32_t)vext_delta;
        uint32_t src_nreg = (src_lmul > 0) ? (1U << (uint32_t)src_lmul) : 1U;
        if (lmul < 0 || sew < vext_delta || src_lmul < -3 ||
            !jit_vec_aligned_group(in->rd, nreg) ||
            !jit_vec_aligned_group(in->rs2, src_nreg)) ok = false;
        if (ok) {
            uint32_t last_base = (((nreg - 1U) * 16U) >> vext_delta);
            if ((uint32_t)in->rs2 + (last_base >> 4) >= 32U) ok = false;
        }
    } else if (is_vmul) {
        ok = (lmul >= 0) && vm && (sew == 1U || sew == 2U) &&
             jit_vec_aligned_group(in->rd, nreg) &&
             jit_vec_aligned_group(in->rs2, nreg) &&
             (f3 != 2U || jit_vec_aligned_group(in->rs1, nreg));
    }
    if (!ok) {
        jit_emit_vec_mid(jc, in, i);
        return true;
    }
    (void)x86_vec_common_guards(jc, in, i, spec_vtype, need_vtype_guard);
    if (is_mask_cmp) x86_emit_vec_mask_cmp(jc, in, sew, vlmax, nreg);
    else if (is_mask_red) x86_emit_vec_mask_reduce(jc, in, vlmax, in->rs1 == 0x10U);
    else if (is_vext) x86_emit_vec_ext(jc, in, sew, nreg, vext_delta, vext_signed);
    else x86_emit_vec_mul(jc, in, sew, nreg);
    x86_vec_finish(jc, spec_vtype, sew, lmul, vlmax, nreg);
    return true;
}

static void jit_emit_op_v(jit_ctx_t *jc, const jit_insn_t *in, uint16_t i) {
    jit_buf_t *b = &jc->b;
    uint32_t insn = in->insn;
    uint32_t f3   = in->f3;
    uint32_t vd   = in->rd;
    uint32_t rs1  = in->rs1;
    uint32_t vs2  = in->rs2;
    uint32_t f6   = (insn >> 26) & 0x3FU;

    /* 1. Inline vsetvli / vsetivli (ZERO C helper calls, NEVER traps when vs_on!) */
    if (f3 == 7U) {
        bool is_imm_avl = (insn & 0xC0000000U) == 0xC0000000U;
        uint64_t new_vtype = is_imm_avl ? (uint64_t)((insn >> 20) & 0x3FFU)
                                        : (uint64_t)((insn >> 20) & 0x7FFU);
        uint32_t sew_s = 0U, vlmax = 0U, nreg = 0U;
        int32_t lmul_s = 0;
        if (!jit_vec_decode_vtype(new_vtype, &sew_s, &lmul_s, &vlmax, &nreg)) {
            jit_emit_vec_mid(jc, in, i);
            return;
        }
        uint64_t stored_vtype = new_vtype & 0xFFULL;
        bool vl_is_full = false;
        if (is_imm_avl) {
            uint64_t new_vl = ((uint64_t)rs1 <= (uint64_t)vlmax) ? (uint64_t)rs1 : (uint64_t)vlmax;
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)new_vl);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            if (vd != 0U) {
                jit_set_gpr_const(jc, vd, new_vl);
            }
            vl_is_full = (new_vl == (uint64_t)vlmax);
        } else if (rs1 == 0U && vd != 0U) {
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)vlmax);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            jit_set_gpr_const(jc, vd, (uint64_t)vlmax);
            vl_is_full = true;
        } else if (jit_is_abs_const(jc, rs1)) {
            uint64_t avl = jc->const_val[rs1];
            uint64_t new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)new_vl);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            if (vd != 0U) {
                jit_set_gpr_const(jc, vd, new_vl);
            }
            vl_is_full = (new_vl == (uint64_t)vlmax);
        } else {
            jit_inval_zf(jc);
            jit_load_gpr64(jc, X64_RAX, rs1);
            emit_mov_r32_imm32(b, X64_RCX, vlmax);
            emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)vlmax);
            emit_cmovcc_r64_r64(b, X64_CC_A, X64_RAX, X64_RCX);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), X64_RAX);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            if (vd != 0U) {
                jit_store_gpr64(jc, vd, X64_RAX);
            }
        }
        if (!jc->vs_dirty_emitted) {
            jit_emit_mark_vs_dirty(b);
            jc->vs_dirty_emitted = true;
        }
        jc->known_vtype_valid = true;
        jc->known_vtype = stored_vtype;
        jc->known_sew_shift = sew_s;
        jc->known_lmul_s = lmul_s;
        jc->known_vlmax = vlmax;
        jc->known_nreg = nreg;
        jc->known_vstart_zero = true;
        jc->known_vl_is_vlmax = vl_is_full;
        return;
    }

    /* 2. Inline whole-register move vmv{1,2,4,8}r.v (ignores vill & vl!) */
    if (f3 == 3U && f6 == 0x27U) {
        uint32_t nreg = rs1 + 1U;
        if (vd != vs2) {
            for (uint32_t k = 0U; k < nreg; k++) {
                emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vs2 + k));
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
            }
        }
        if (!jc->known_vstart_zero) {
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
            jc->known_vstart_zero = true;
        }
        if (!jc->vs_dirty_emitted) {
            jit_emit_mark_vs_dirty(b);
            jc->vs_dirty_emitted = true;
        }
        return;
    }

    if (jit_emit_x86_vec_special(jc, in, i)) return;

    /* 3. Hot unmasked integer vector ALU ops via baseline x86-64 SSE2 */
    uint32_t sew_s = jc->known_sew_shift;
    int32_t  lmul_s = jc->known_lmul_s;
    uint32_t vlmax = jc->known_vlmax;
    uint32_t nreg = jc->known_nreg;
    uint64_t spec_vtype = jc->known_vtype;
    bool need_vtype_guard = false;

    if (!jc->known_vtype_valid) {
        spec_vtype = jc->compile_vtype_hint;
        if (!jit_vec_decode_vtype(spec_vtype, &sew_s, &lmul_s, &vlmax, &nreg)) {
            jit_emit_vec_mid(jc, in, i);
            return;
        }
        need_vtype_guard = true;
    }

    if (lmul_s < 0 || !jit_vec_aligned_group(vd, nreg) ||
        (f6 != 0x17U && !jit_vec_aligned_group(vs2, nreg)) ||
        (f3 == 0U && !jit_vec_aligned_group(rs1, nreg))) {
        jit_emit_vec_mid(jc, in, i);
        return;
    }

    jit_flush_const_pending(jc);
    jit_inval_zf(jc);
    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, in->len, SLOW_KIND_VEC, in->page_off, i);

    if (need_vtype_guard) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vtype), (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, vl), (int32_t)vlmax);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }

    if (f3 != 0U) {
        if (f3 == 3U) {
            uint64_t simm5 = (uint64_t)(int64_t)jit_sign_extend32(rs1, 5);
            emit_mov_r64_imm64(b, X64_RAX, simm5);
        } else {
            jit_load_gpr64(jc, X64_RAX, rs1);
        }
        emit_sse2_splat_rax(b, 1, sew_s);
    }

    if (f6 == 0x17U) { /* vmv.v.v / vmv.v.i / vmv.v.x */
        if (f3 == 0U) {
            if (vd != rs1) {
                for (uint32_t k = 0U; k < nreg; k++) {
                    emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(rs1 + k));
                    emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
                }
            }
        } else {
            for (uint32_t k = 0U; k < nreg; k++) {
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 1);
            }
        }
    } else {
        static const uint8_t k_padd[4] = { 0xFCU, 0xFDU, 0xFEU, 0xD4U };
        static const uint8_t k_psub[4] = { 0xF8U, 0xF9U, 0xFAU, 0xFBU };
        uint8_t sse_op = (f6 == 0x00U) ? k_padd[sew_s] :
                         (f6 == 0x02U || f6 == 0x03U) ? k_psub[sew_s] :
                         (f6 == 0x09U) ? 0xDBU :
                         (f6 == 0x0AU) ? 0xEBU : 0xEFU;
        for (uint32_t k = 0U; k < nreg; k++) {
            if (f6 == 0x03U) { /* vrsub.vi / vrsub.vx: scalar - vs2 */
                emit_movdqa_xmm_xmm(b, 0, 1);
                emit_movdqu_xmm_m128(b, 2, X64_RBX, rv_vreg_off(vs2 + k));
                emit_sse2_p_rr(b, sse_op, 0, 2);
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
            } else if (f3 == 0U) {
                emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vs2 + k));
                emit_movdqu_xmm_m128(b, 1, X64_RBX, rv_vreg_off(rs1 + k));
                emit_sse2_p_rr(b, sse_op, 0, 1);
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
            } else {
                emit_movdqu_xmm_m128(b, 0, X64_RBX, rv_vreg_off(vs2 + k));
                emit_sse2_p_rr(b, sse_op, 0, 1);
                emit_movdqu_m128_xmm(b, X64_RBX, rv_vreg_off(vd + k), 0);
            }
        }
    }

    if (!jc->vs_dirty_emitted) {
        jit_emit_mark_vs_dirty(b);
        jc->vs_dirty_emitted = true;
    }
    jc->known_vtype_valid = true;
    jc->known_vtype = spec_vtype & 0xFFULL;
    jc->known_sew_shift = sew_s;
    jc->known_lmul_s = lmul_s;
    jc->known_vlmax = vlmax;
    jc->known_nreg = nreg;
    jc->known_vstart_zero = true;
    jc->known_vl_is_vlmax = true;
}

/* ============================================================================
 * Pass 2: Optimizing Codegen
 * ========================================================================== */

static uint8_t branch_cc_from_f3(uint32_t f3, bool invert) {
    uint8_t cc;
    switch (f3) {
        case 0U: case 2U: cc = X64_CC_E;  break;
        case 1U: case 3U: cc = X64_CC_NE; break;
        case 4U: cc = X64_CC_L;  break;
        case 5U: cc = X64_CC_GE; break;
        case 6U: cc = X64_CC_B;  break;
        default: cc = X64_CC_AE; break;
    }
    return invert ? (uint8_t)(cc ^ 1U) : cc;
}

static bool eval_branch_const(uint32_t f3, uint64_t a, uint64_t b) {
    switch (f3) {
        case 0U: return a == b;
        case 1U: return a != b;
        case 4U: return (int64_t)a < (int64_t)b;
        case 5U: return (int64_t)a >= (int64_t)b;
        case 6U: return a < b;
        default: return a >= b;
    }
}

static bool next_insn_is_bz_on_reg(const jit_insn_t *insns, uint16_t count, uint16_t idx, uint32_t reg) {
    if (reg == 0U || idx + 1U >= count) return false;
    const jit_insn_t *nxt = &insns[idx + 1U];
    if (nxt->opcode != 0x63U) return false;
    if (nxt->f3 != 0U && nxt->f3 != 1U) return false;
    return (nxt->rs1 == reg && nxt->rs2 == 0U) || (nxt->rs2 == reg && nxt->rs1 == 0U);
}


/* ============================================================================
 * x86_64 SHA-256 guest-loop recognition and helper emission
 * ========================================================================== */
/* Emit a prologue helper call for SHA-256 acceleration. The helper runs before
 * any pinned-register slots are loaded/synced (guest state lives in ctx->regs).
 * Positive return: budget -= steps and chain-exit to exit_pc.
 * Negative (loop partial): budget += rc (subtract executed steps) and exit with
 * PC at loop start so the dispatcher resumes the remaining budget cleanly.
 * Zero: fall through to the normal translated body. */
static void x64_emit_idiom_helper(jit_ctx_t *jc, const aerovm_jit_idiom_match_t *im,
                                  uint64_t tb_pc) {
    jit_buf_t *b = &jc->b;
    emit_mov_r64_r64(b, X64_RAX, X64_R12);
    if (im->meta <= 0xFFFFFFFFULL) {
        emit_mov_r32_imm32(b, X64_RCX, (uint32_t)im->meta);
    } else {
        emit_mov_r64_imm64(b, X64_RCX, im->meta);
    }
    if (im->is_4arg_pc) {
        emit_mov_r64_imm64(b, X64_RDX, tb_pc);
    }
    emit_mov_r64_imm64(b, X64_R8, (uint64_t)im->fn_addr);
    emit_call_to(b, jc->jit->helper_call_fast_off);
    emit_test_r64_r64(b, X64_RAX, X64_RAX);
    uint32_t jz_fail = emit_jcc_rel32_placeholder(b, X64_CC_E);
    uint32_t js_partial = 0U;
    if (!im->is_4arg_pc) {
        js_partial = emit_jcc_rel32_placeholder(b, X64_CC_S);
    }
    emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX); /* sub r12, steps */
    int64_t exit_delta = (int64_t)(im->exit_pc - (tb_pc & ~0xFFFULL));
    jit_emit_chainable_exit_delta(jc, exit_delta, false);
    if (!im->is_4arg_pc) {
        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, js_partial, b->pos);
        emit_alu_r64_r64(b, 0x03U, X64_R12, X64_RAX); /* add r12, negative rc */
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
        uint32_t start_off = (uint32_t)(tb_pc & 0xFFFULL);
        if (start_off != 0U) emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)start_off);
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
        emit_jmp_to(b, jc->jit->exit_epilogue_off);
    }
    if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_fail, b->pos);
}

static inline jit_target_caps_t x64_target_caps(void) {
    jit_target_caps_t caps;
    caps.cap_mask = AEROVM_JIT_CAP_ROR |
                    AEROVM_JIT_CAP_NOT_COMBINE |
                    AEROVM_JIT_CAP_ADDR_ZEXT |
                    AEROVM_JIT_CAP_BITFIELD_EXT |
                    AEROVM_JIT_CAP_WIDTH_EXT |
                    AEROVM_JIT_CAP_LOAD_BURST |
                    AEROVM_JIT_CAP_ALU_IMM32;
    /* 1-insn zero-extract for all widths 1..32 (MOVZX r8/r16, MOV r32, or AND r32, mask) */
    caps.ext_zero_mask = 0x00000001FFFFFFFEULL;
    /* 1-insn sign-extract for widths 8, 16, 32 (MOVSX r8/r16, MOVSXD r32) */
    caps.ext_sign_mask = (1ULL << 8) | (1ULL << 16) | (1ULL << 32);
    /* Fold NOT temp + AND/OR/XOR (using BMI1 3-op ANDN when available) */
    caps.not_combine_mask = (uint8_t)((1U << 4) | (1U << 6) | (1U << 7));
    /* LEA [base + zext32(idx) * (1 << k)] supports k in 0..3 */
    caps.max_addr_zext_shift = 3U;
    return caps;
}

static bool x64_emit_superop(jit_ctx_t *jc, uint16_t i,
                             const jit_opt_plan_t *plan) {
    if (!plan->has_state || plan->state[i] != AEROVM_JIT_IR_SUPEROP_HEAD) {
        return false;
    }
    const jit_superop_t *s = &plan->sop[i];
    jit_buf_t *eb = &jc->b;

    switch (s->kind) {
    case AEROVM_JIT_SOP_ROR: {
        uint8_t src = s->src0, dst = s->dst, sh = s->imm0;
        bool is_w = (s->flags & 1U) != 0U;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, src);
        if (jit_is_abs_const(jc, src)) {
            uint64_t res = is_w
                ? (uint64_t)(int64_t)(int32_t)jit_ror32((uint32_t)jc->const_val[src], sh)
                : jit_ror64(jc->const_val[src], sh);
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        int hs = jit_get_gpr_hreg_read(jc, src);
        int hd = jit_get_gpr_hreg_write(jc, dst);
        int work = (hd >= 0) ? hd : X64_RAX;
        if (is_w) {
            if (hs >= 0) {
                if (work != hs) emit_mov_r32_r32(eb, work, hs);
            } else {
                emit_mov_r32_m32(eb, work, X64_RBX, rv_reg_off(src));
            }
            jit_inval_zf(jc);
            emit_shift_r32_imm(eb, SH_EXT_ROR, work, sh);
            if (!(plan->has_omit_ext && plan->omit_ext[i])) emit_movsxd_r64_r32(eb, work, work);
        } else {
            if (hs >= 0) emit_mov_r64_r64(eb, work, hs);
            else         emit_mov_r64_m64(eb, work, X64_RBX, rv_reg_off(src));
            jit_inval_zf(jc);
            emit_shift_r64_imm(eb, SH_EXT_ROR, work, sh);
        }
        if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_NOT_LOGIC: {
        uint8_t src = s->src0, other = s->src1, dst = s->dst, op = s->imm0;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, src);
        jit_ensure_not_pcrel(jc, other);
        if (jit_is_abs_const(jc, other) && jit_is_abs_const(jc, src)) {
            uint64_t a = jc->const_val[other];
            uint64_t v = jc->const_val[src];
            uint64_t res = (op == 7U) ? (a & ~v) :
                           (op == 6U) ? (a | ~v) : ~(a ^ v);
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        jit_inval_zf(jc);
        if (op == 7U && jc->jit->has_tzcnt) {
            int hs = (src != 0U && jc->const_kind[src] == CONST_NONE)
                ? jit_get_gpr_hreg_read(jc, src) : -1;
            int ho = (other != 0U && jc->const_kind[other] == CONST_NONE)
                ? jit_get_gpr_hreg_read(jc, other) : -1;
            if (hs < 0) { jit_load_gpr64(jc, X64_RCX, src); hs = X64_RCX; }
            if (ho < 0) { jit_load_gpr64(jc, X64_RAX, other); ho = X64_RAX; }
            int hd = jit_get_gpr_hreg_write(jc, dst);
            int dreg = (hd >= 0) ? hd : X64_RAX;
            emit_bmi1_andn(eb, true, dreg, hs, ho);
            if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
            return true;
        }
        jit_load_gpr64(jc, X64_RAX, other);
        jit_load_gpr64(jc, X64_RCX, src);
        if (op == 4U) {
            emit_alu_r64_r64(eb, 0x33U, X64_RAX, X64_RCX);
            emit_not_r64(eb, X64_RAX);
        } else {
            emit_not_r64(eb, X64_RCX);
            emit_alu_r64_r64(eb, (op == 6U) ? 0x0BU : 0x23U, X64_RAX, X64_RCX);
        }
        jit_store_gpr64(jc, dst, X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_SCALED_ADDR_UW: {
        uint8_t base = s->src0, idx = s->src1, dst = s->dst, shift = s->imm0;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, idx);
        if (jit_is_abs_const(jc, base) && jit_is_abs_const(jc, idx)) {
            uint64_t res = jc->const_val[base] +
                           (((uint64_t)(uint32_t)jc->const_val[idx]) << shift);
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        jit_load_gpr32(jc, X64_RAX, idx); /* RAX = zext32(idx) */
        if (base == 0U) {
            if (shift != 0U) {
                jit_inval_zf(jc);
                emit_shift_r64_imm(eb, SH_EXT_SHL, X64_RAX, shift);
            }
            jit_store_gpr64(jc, dst, X64_RAX);
            return true;
        }
        int hb = (jc->const_kind[base] == CONST_NONE)
            ? jit_get_gpr_hreg_read(jc, base) : -1;
        if (hb < 0) {
            jit_load_gpr64(jc, X64_RCX, base);
            hb = X64_RCX;
        }
        int hd = jit_get_gpr_hreg_write(jc, dst);
        int dreg = (hd >= 0) ? hd : X64_RAX;
        emit_lea_sib(eb, dreg, hb, X64_RAX, (int)shift, 0);
        if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_BITFIELD_EXT: {
        uint8_t src = s->src0, dst = s->dst, shift = s->imm0, width = s->imm1;
        bool is_w = (s->flags & 1U) != 0U;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, src);
        uint32_t mask = (1U << width) - 1U;
        if (jit_is_abs_const(jc, src)) {
            uint64_t v = is_w ? (uint64_t)(uint32_t)jc->const_val[src]
                              : jc->const_val[src];
            jit_set_gpr_const(jc, dst, (v >> shift) & (uint64_t)mask);
            return true;
        }
        int hs = jit_get_gpr_hreg_read(jc, src);
        int hd = jit_get_gpr_hreg_write(jc, dst);
        int work = (hd >= 0) ? hd : X64_RAX;
        if (is_w) {
            if (hs >= 0) {
                if (work != hs) emit_mov_r32_r32(eb, work, hs);
            } else {
                emit_mov_r32_m32(eb, work, X64_RBX, rv_reg_off(src));
            }
            jit_inval_zf(jc);
            emit_shift_r32_imm(eb, SH_EXT_SHR, work, shift);
        } else {
            if (hs >= 0) emit_mov_r64_r64(eb, work, hs);
            else         emit_mov_r64_m64(eb, work, X64_RBX, rv_reg_off(src));
            jit_inval_zf(jc);
            emit_shift_r64_imm(eb, SH_EXT_SHR, work, shift);
        }
        emit_alu_r32_imm(eb, ALU_EXT_AND, work, (int32_t)mask);
        if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_WIDTH_EXT: {
        uint8_t src = s->src0, dst = s->dst, width = s->imm0;
        bool arith = (s->flags & 1U) != 0U;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, src);
        if (jit_is_abs_const(jc, src)) {
            uint64_t v = jc->const_val[src];
            unsigned sh = 64U - (unsigned)width;
            uint64_t res = arith
                ? (uint64_t)((int64_t)(v << sh) >> sh)
                : ((v << sh) >> sh);
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        jit_load_gpr32(jc, X64_RAX, src);
        if (arith) {
            if (width == 8U)       emit_movsx_r64_r8(eb, X64_RAX, X64_RAX);
            else if (width == 16U) emit_movsx_r64_r16(eb, X64_RAX, X64_RAX);
            else                   emit_movsxd_r64_r32(eb, X64_RAX, X64_RAX);
        } else {
            if (width == 8U)       emit_movzx_r32_r8(eb, X64_RAX, X64_RAX);
            else if (width == 16U) emit_movzx_r32_r16(eb, X64_RAX, X64_RAX);
            else if (width < 32U) {
                jit_inval_zf(jc);
                emit_alu_r32_imm(eb, ALU_EXT_AND, X64_RAX, (int32_t)((1U << width) - 1U));
            }
        }
        jit_store_gpr64(jc, dst, X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_INT_MADD: {
        uint8_t a = s->src0, b_reg = s->src1, acc = s->src2, dst = s->dst;
        bool is_w = (s->flags & 1U) != 0U;
        if (dst == 0U) return true;
        jit_ensure_not_pcrel(jc, a);
        jit_ensure_not_pcrel(jc, b_reg);
        jit_ensure_not_pcrel(jc, acc);
        jit_inval_zf(jc);
        if (is_w) {
            jit_load_gpr32(jc, X64_RAX, a);
            jit_load_gpr32(jc, X64_RCX, b_reg);
            emit_imul_r32_r32(eb, X64_RAX, X64_RCX);
            jit_load_gpr32(jc, X64_RCX, acc);
            emit_alu_r32_r32(eb, 0x03U, X64_RAX, X64_RCX);
            if (!(plan->has_omit_ext && plan->omit_ext[i])) emit_movsxd_r64_r32(eb, X64_RAX, X64_RAX);
        } else {
            jit_load_gpr64(jc, X64_RAX, a);
            jit_load_gpr64(jc, X64_RCX, b_reg);
            emit_imul_r64_r64(eb, X64_RAX, X64_RCX);
            jit_load_gpr64(jc, X64_RCX, acc);
            emit_alu_r64_r64(eb, 0x03U, X64_RAX, X64_RCX);
        }
        jit_store_gpr64(jc, dst, X64_RAX);
        return true;
    }

    case AEROVM_JIT_SOP_ALU_IMM32: {
        uint8_t src = s->src0, dst = s->dst, f3 = s->imm0;
        bool is_w = (s->flags & 1U) != 0U;
        int32_t simm = s->simm32;
        if (dst == 0U) return true;
        if (f3 == 0U && !is_w && jit_is_pcrel(jc, src)) {
            int64_t total = (int64_t)(int32_t)jc->const_val[src] + (int64_t)simm;
            if (fit_i32((uint64_t)total)) {
                jit_set_gpr_pcrel(jc, dst, (int32_t)total);
                return true;
            }
        }
        jit_ensure_not_pcrel(jc, src);
        if (jit_is_abs_const(jc, src)) {
            uint64_t av = jc->const_val[src];
            uint64_t im = (uint64_t)(int64_t)simm;
            uint64_t res = (f3 == 0U) ? (av + im) :
                           (f3 == 4U) ? (av ^ im) :
                           (f3 == 6U) ? (av | im) : (av & im);
            if (is_w) res = (uint64_t)(int64_t)(int32_t)res;
            jit_set_gpr_const(jc, dst, res);
            return true;
        }
        uint8_t alu_ext = (f3 == 0U) ? ALU_EXT_ADD :
                          (f3 == 4U) ? ALU_EXT_XOR :
                          (f3 == 6U) ? ALU_EXT_OR  : ALU_EXT_AND;
        int hs = (src != 0U && jc->const_kind[src] == CONST_NONE)
            ? jit_get_gpr_hreg_read(jc, src) : -1;
        int hd = jit_get_gpr_hreg_write(jc, dst);
        int work = (hd >= 0) ? hd : X64_RAX;
        if (is_w) {
            if (hs >= 0) {
                if (work != hs) emit_mov_r32_r32(eb, work, hs);
            } else {
                jit_load_gpr32(jc, work, src);
            }
            if (simm != 0 || f3 == 7U) {
                jit_inval_zf(jc);
                emit_alu_r32_imm(eb, alu_ext, work, simm);
            }
            if (!(plan->has_omit_ext && plan->omit_ext[i])) emit_movsxd_r64_r32(eb, work, work);
        } else if (f3 == 0U && hs >= 0 && simm != 0) {
            /* 3-operand 64-bit LEA dst, [src + simm32] (no MOV, no flag clobber!) */
            emit_lea_disp(eb, work, hs, simm);
        } else {
            if (hs >= 0) {
                if (work != hs) emit_mov_r64_r64(eb, work, hs);
            } else {
                jit_load_gpr64(jc, work, src);
            }
            if (simm != 0 || f3 == 7U) {
                jit_inval_zf(jc);
                emit_alu_r64_imm(eb, alu_ext, work, simm);
            }
        }
        if (hd < 0) emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(dst), work);
        return true;
    }

    default:
        return false;
    }
}

static uint32_t x64_compile(rv64_jit_state_t *jit, aerovm_cpu_t *ctx,
                            const jit_tb_front_t *front,
                            uint32_t tb_start_off, uint32_t tb_buf_cap) {
    const jit_insn_t *insns = front->insns;
    uint16_t count = front->count;
    uint64_t start_pc = front->start_pc;
    uint64_t cur_pc = front->cur_pc;
    uint64_t page_base_va = front->page_base_va;
    uint32_t ram_page_4k = front->ram_page_4k;
    uint32_t flags = front->flags;
    bool ended_with_term = front->ended_with_term;
    bool is_cross_page_tb = front->is_cross_page_tb;
    bool is_self_loop = front->is_self_loop;
    bool is_single_step = front->is_single_step;
    bool tb_uses_fp_flags = front->tb_uses_fp_flags;
    bool tb_writes_fp = front->tb_writes_fp;
    bool has_slow_before_first_fp_write = front->has_slow_before_first_fp_write;
    const uint16_t *gpr_score = front->gpr_score;
    const bool *gpr_written = front->gpr_written;
    const uint16_t *fpr_d_score = front->fpr_d_score;
    const bool *fpr_d_written = front->fpr_d_written;
    const bool *fpr_used_s = front->fpr_used_s;
    jit_ctx_t jc;
    memset(&jc, 0, offsetof(jit_ctx_t, slow_stubs));
    jc.b.buf = jit->code_buf;
    jc.b.pos = tb_start_off;
    jc.b.cap = tb_buf_cap;
    jc.jit = jit;
    jc.tb_start_pc = start_pc;
    jc.tb_page_base = page_base_va;
    jc.tb_start_page_off = (uint16_t)(start_pc & 0xFFFULL);
    jc.tb_flags = flags;
    jc.pa_page1 = ram_page_4k;
    jc.is_cross_page_tb = is_cross_page_tb;
    jc.tb_count = count;
    jc.priv = (int)(flags & 3U);
    jc.mprv_active = (jc.priv == RV_PRIV_M) && ((flags & TB_FLAG_MPRV) != 0U);
    jc.sum = (flags & TB_FLAG_SUM) != 0U;
    jc.mxr = (flags & TB_FLAG_MXR) != 0U;
    jc.fp_on = (flags & TB_FLAG_FP_ON) != 0U;
    jc.vs_on = (flags & TB_FLAG_VS_ON) != 0U;
    jc.is_self_loop = is_self_loop;
    jc.is_single_step = is_single_step;
    jc.is_smp = (ctx->num_harts > 1U);
    jc.tb_uses_fp_flags = tb_uses_fp_flags;
    jc.tb_writes_fp = tb_writes_fp;
    jc.fp_dirty_inline = has_slow_before_first_fp_write;
    jc.compile_vtype_hint = ctx->vtype;
    jc.zf_reg = -1;
    jc.const_kind[0] = CONST_ABS;
    jc.const_val[0] = 0ULL;

    (void)fpr_used_s;
    memset(jc.gpr_to_slot, -1, sizeof(jc.gpr_to_slot));
    if (jit->compile_has_fp_op) {
        memset(jc.fpr_to_slot, -1, sizeof(jc.fpr_to_slot));
    }

    aerovm_jit_idiom_match_t idiom_match = {0};
    bool has_idiom = jit_match_registered_idiom(ctx, insns, count, is_self_loop, flags,
                                                start_pc, jit->host_caps, jit->is_smp,
                                                &idiom_match);

    /* Bitmask-driven top-K GPR slot selection (visits ONLY active candidates!) */
    uint32_t g_cand = jit->compile_gpr_mask;
    for (int s = 0; s < JIT_NUM_GPR_SLOTS && g_cand != 0U; s++) {
        uint32_t m = g_cand;
        int best_g = -1;
        uint16_t best_sc = 0U;
        while (m != 0U) {
            int g = __builtin_ctz(m);
            m &= m - 1U;
            if (gpr_score[g] > best_sc) {
                best_sc = gpr_score[g];
                best_g = g;
            }
        }
        if (best_g < 0) break;
        g_cand &= ~(1U << best_g);
        jc.gpr_to_slot[best_g] = (int8_t)s;
        jc.slot_to_gpr[s] = (uint8_t)best_g;
        jc.slot_ever_written[s] = gpr_written[best_g];
        jc.num_gpr_slots++;
    }

    /* Bitmask-driven top-M Double-FP slot selection (skipped completely on integer TBs!) */
    uint32_t f_cand = jit->compile_fpr_d_mask;
    for (int s = 0; s < JIT_NUM_FPR_SLOTS && f_cand != 0U; s++) {
        uint32_t m = f_cand;
        int best_f = -1;
        uint16_t best_sc = 0U;
        while (m != 0U) {
            int f = __builtin_ctz(m);
            m &= m - 1U;
            if (fpr_d_score[f] > best_sc) {
                best_sc = fpr_d_score[f];
                best_f = f;
            }
        }
        if (best_f < 0) break;
        f_cand &= ~(1U << best_f);
        jc.fpr_to_slot[best_f] = (int8_t)s;
        jc.slot_to_fpr[s] = (uint8_t)best_f;
        jc.fpr_ever_written[s] = fpr_d_written[best_f];
        jc.num_fpr_slots++;
    }

    /* ========================================================================
     * TB Prologue & Pre-Header
     * ====================================================================== */
    /* Entry budget check: cmp r12, count; jl entry_budget_exit */
    emit_alu_r64_imm(&jc.b, ALU_EXT_CMP, X64_R12, (int32_t)count);
    jc.entry_budget_jl_off = emit_jcc_rel32_placeholder(&jc.b, X64_CC_L);
    /* Low-overhead unconditional async exit check (STOP/PAUSE/IRQ/RFENCE/SMC on both 1-hart and SMP) */
    emit_cmp_m32_imm(&jc.b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, async_exit_flags), 0);
    jc.entry_async_jne_off = emit_jcc_rel32_placeholder(&jc.b, X64_CC_NE);

    if (has_idiom) {
        x64_emit_idiom_helper(&jc, &idiom_match, start_pc);
    }

    if (tb_uses_fp_flags) {
        /* Clear MXCSR sticky bits once in pre-header (ZERO times inside self-loop!) */
        emit_ldmxcsr(&jc.b, X64_RSP, 4);
    }

    jit_target_caps_t caps = x64_target_caps();
    jit_opt_plan_t *plan_ptr = &jit->scratch_plan;
    jit_run_opt_pipeline(insns, count, &caps, false, is_single_step,
                         front->tb_traits, front->load_clobber_mask,
                         front->tb_traits_valid, plan_ptr);
    const uint8_t *omit_ext = plan_ptr->has_omit_ext ? plan_ptr->omit_ext : k_jit_zero_u8;
    const uint8_t *state_arr = plan_ptr->has_state ? plan_ptr->state : k_jit_zero_u8;
    const jit_load_burst_t *burst_arr = plan_ptr->has_burst ? plan_ptr->burst : k_jit_zero_burst;

    if (jc.is_self_loop) {
        /* Pre-decrement r12 by count for iteration 0; back-edge becomes single `sub+jge`! */
        emit_alu_r64_imm(&jc.b, ALU_EXT_SUB, X64_R12, (int32_t)count);
        /* Pre-header: load all loop-live cached GPRs & FPRs ONCE before loop body */
        for (int s = 0; s < jc.num_gpr_slots; s++) {
            emit_mov_r64_m64(&jc.b, k_gpr_slot_regs[s], X64_RBX, rv_reg_off(jc.slot_to_gpr[s]));
            jc.slot_loaded[s] = true;
            jc.slot_dirty[s] = jc.slot_ever_written[s];
        }
        for (int s = 0; s < jc.num_fpr_slots; s++) {
            emit_movq_xmm_m64(&jc.b, k_fpr_slot_xmms[s], X64_RBX, rv_freg_off(jc.slot_to_fpr[s]));
            jc.fpr_loaded[s] = true;
            jc.fpr_dirty[s] = jc.fpr_ever_written[s];
        }
        if (tb_uses_fp_flags) {
            jc.fp_flags_so_far = true;
        }
        if (tb_writes_fp && !jc.fp_dirty_inline) {
            jc.fp_dirty_so_far = true;
        }
        /* Allocate up to 6 per-site SoftMMU (tag, addend) slots for non-burst
         * loop loads AND loop scalar stores (free GPR pairs first, then L1 stack). */
        if (!jc.is_smp && !jc.mprv_active && !is_single_step) {
            uint8_t want_slots = 0U;
            for (uint16_t li = 0U; li < count && want_slots < X64_MAX_LOAD_CACHE_SLOTS; li++) {
                if (state_arr[li] == AEROVM_JIT_IR_DEAD_SKIP || burst_arr[li].len >= 2U || burst_arr[li].member != 0U) {
                    continue;
                }
                const jit_insn_t *lin = &insns[li];
                bool is_eligible_ld = (lin->ikind == IKIND_INLINE) &&
                    ((lin->opcode == 0x03U) ||
                     (lin->opcode == 0x07U && (lin->f3 == 2U || lin->f3 == 3U)));
                bool is_eligible_st = (lin->ikind == IKIND_INLINE) &&
                    ((lin->opcode == 0x23U) ||
                     (lin->opcode == 0x27U && (lin->f3 == 2U || lin->f3 == 3U)));
                if (is_eligible_ld && lin->rs1 != 0U &&
                    ((plan_ptr->load_clobber_mask & (1U << lin->rs1)) == 0U)) {
                    want_slots++;
                } else if (is_eligible_st && lin->rs1 != 0U) {
                    want_slots++;
                }
            }
            int free_reg_idx = jc.num_gpr_slots;
            for (uint8_t s = 0U; s < want_slots; s++) {
                if (free_reg_idx + 1 < JIT_NUM_GPR_SLOTS) {
                    jc.cache_tag_reg[s] = (int8_t)k_gpr_slot_regs[free_reg_idx];
                    jc.cache_add_reg[s] = (int8_t)k_gpr_slot_regs[free_reg_idx + 1];
                    free_reg_idx += 2;
                } else {
                    jc.cache_tag_reg[s] = -1;
                    jc.cache_add_reg[s] = -1;
                }
            }
            jc.num_load_cache_slots = want_slots;
            jit_emit_load_cache_inval_all(&jc);
        }
    }

    jc.tb_body_off = jc.b.pos;
    uint8_t next_load_cache_slot = 0U;

    /* ========================================================================
     * PASS 2: Emit Optimized x86_64 Machine Code
     * ====================================================================== */
    for (uint16_t i = 0U; i < count; i++) {
        if (state_arr[i] == AEROVM_JIT_IR_DEAD_SKIP) continue;
        if (x64_emit_superop(&jc, i, plan_ptr)) continue;
        const jit_insn_t *in = &insns[i];
        uint32_t insn = in->insn;
        uint32_t op   = in->opcode;
        uint32_t rd   = in->rd;
        uint32_t f3   = in->f3;
        uint32_t rs1  = in->rs1;
        uint32_t rs2  = in->rs2;
        uint32_t f7   = in->f7;
        jit_buf_t *b  = &jc.b;

        if (in->ikind == IKIND_ILLEGAL) {
            jit_emit_full_exit_commit(&jc);
            if (jc.is_self_loop) {
                emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)count);
            }
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
            if (in->page_off != 0U) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
            }
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
            emit_mov_r64_imm64(b, X64_RAX, RV_CAUSE_ILLEGAL_INSN);
            emit_mov_r64_imm64(b, X64_RCX, (uint64_t)insn);
            emit_mov_r32_imm32(b, X64_RDX, (uint32_t)i);
            uint64_t fn_trap = 0ULL;
            int64_t (*p_trap)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_trap;
            memcpy(&fn_trap, &p_trap, sizeof(fn_trap));
            jit_emit_call_c_helper(&jc, fn_trap);
            emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX);
            emit_jmp_to(b, jit->exit_epilogue_off);
            continue;
        }

        if (in->ikind == IKIND_SYS_HELPER) {
            jit_emit_full_exit_commit(&jc);
            if (jc.is_self_loop) {
                emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)count);
            }
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
            if (in->page_off != 0U) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
            }
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);

            if (op == 0x57U || op == 0x07U || op == 0x27U) { /* RVV 1.0 vector instruction */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_vec = 0ULL;
                int64_t (*p_vec)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_vec;
                memcpy(&fn_vec, &p_vec, sizeof(fn_vec));
                jit_emit_call_c_helper(&jc, fn_vec);
            } else if (f3 == 0U && insn == 0x00000073U) { /* Non-delegated ECALL */
                emit_mov_r32_imm32(b, X64_RAX, (uint32_t)in->len);
                emit_mov_r32_imm32(b, X64_RCX, (uint32_t)i);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_ec = 0ULL;
                int64_t (*p_ec)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_ecall;
                memcpy(&fn_ec, &p_ec, sizeof(fn_ec));
                jit_emit_call_c_helper(&jc, fn_ec);
            } else if (f3 == 0U && insn == 0x00100073U) { /* EBREAK */
                emit_mov_r64_r64(b, X64_RCX, X64_RAX); /* tval = pc */
                emit_mov_r64_imm64(b, X64_RAX, RV_CAUSE_BREAKPOINT);
                emit_mov_r32_imm32(b, X64_RDX, (uint32_t)i);
                uint64_t fn_trap = 0ULL;
                int64_t (*p_trap)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_trap;
                memcpy(&fn_trap, &p_trap, sizeof(fn_trap));
                jit_emit_call_c_helper(&jc, fn_trap);
            } else if (f3 == 0U && insn == 0x10500073U) { /* WFI */
                emit_mov_r32_imm32(b, X64_RAX, (uint32_t)in->len);
                emit_mov_r32_imm32(b, X64_RCX, (uint32_t)i);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_wfi = 0ULL;
                int64_t (*p_wfi)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_wfi;
                memcpy(&fn_wfi, &p_wfi, sizeof(fn_wfi));
                jit_emit_call_c_helper(&jc, fn_wfi);
            } else if (op == 0x0FU && f3 == 2U) { /* Zicboz cbo.zero */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_cbo = 0ULL;
                int64_t (*p_cbo)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_cbo_zero;
                memcpy(&fn_cbo, &p_cbo, sizeof(fn_cbo));
                jit_emit_call_c_helper(&jc, fn_cbo);
            } else if (op == 0x0BU || op == 0x2BU || op == 0x5BU || op == 0x7BU) { /* Custom-0..3 */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_cust = 0ULL;
                int64_t (*p_cust)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_custom_insn;
                memcpy(&fn_cust, &p_cust, sizeof(fn_cust));
                jit_emit_call_c_helper(&jc, fn_cust);
            } else { /* Generic & trapping CSRs via execute_csr() with live counter/CLINT sync! */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_csr = 0ULL;
                int64_t (*p_csr)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_csr;
                memcpy(&fn_csr, &p_csr, sizeof(fn_csr));
                jit_emit_call_c_helper(&jc, fn_csr);
            }
            emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX);
            emit_jmp_to(b, jit->exit_epilogue_off);
            continue;
        }

        if (in->ikind == IKIND_VEC_MID) {
            jit_emit_vec_mid(&jc, in, i);
            continue;
        }

        if (in->ikind == IKIND_FP_MID) {
            jit_flush_const_pending(&jc);
            jit_inval_zf(&jc);
            for (int s = 0; s < jc.num_fpr_slots; s++) {
                if (jc.is_self_loop ? jc.fpr_ever_written[s] : jc.fpr_dirty[s]) {
                    emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(jc.slot_to_fpr[s]), k_fpr_slot_xmms[s]);
                    if (!jc.is_self_loop) {
                        jc.fpr_dirty[s] = false;
                    }
                }
            }
            emit_mov_r32_imm32(b, X64_RAX, insn);
            uint64_t fn_fp = 0ULL;
            int64_t (*p_fp)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
            memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
            jit_emit_call_c_helper(&jc, fn_fp);
            bool writes_gpr = (op == 0x53U && (f7 == 0x60U || f7 == 0x61U || f7 == 0x70U || f7 == 0x71U));
            if (writes_gpr) {
                if (rd != 0U) {
                    jc.const_kind[rd] = CONST_NONE;
                    jc.const_pending_mask &= ~(1U << rd);
                    int hs = jc.gpr_to_slot[rd];
                    if (hs >= 0) {
                        emit_mov_r64_m64(b, k_gpr_slot_regs[hs], X64_RBX, rv_reg_off(rd));
                        jc.slot_loaded[hs] = true;
                        if (!jc.is_self_loop) {
                            jc.slot_dirty[hs] = false;
                        }
                    }
                }
            } else {
                int fs = jc.fpr_to_slot[rd];
                if (fs >= 0) {
                    emit_movq_xmm_m64(b, k_fpr_slot_xmms[fs], X64_RBX, rv_freg_off(rd));
                    jc.fpr_loaded[fs] = true;
                    if (!jc.is_self_loop) {
                        jc.fpr_dirty[fs] = false;
                    }
                }
            }
            continue;
        }

        switch (op) {
            case 0x37U: { /* LUI */
                if (rd != 0U) {
                    uint64_t val = (uint64_t)(int64_t)(int32_t)(insn & 0xFFFFF000U);
                    jit_set_gpr_const(&jc, rd, val);
                }
                break;
            }

            case 0x17U: { /* AUIPC / LA64 PCALAU12I & PCADDI (100% VA-independent PC-relative!) */
                if (rd != 0U) {
                    int64_t imm_pc = JIT_UNLIKELY(in->jal_link_off == 8U)
                        ? (int64_t)(int32_t)insn
                        : (int64_t)(int32_t)(insn & 0xFFFFF000U);
                    int64_t page_adj = JIT_UNLIKELY(in->jal_link_off == 5U) ? 0LL : (int64_t)in->page_off;
                    jit_set_gpr_pcrel(&jc, rd, (int32_t)(imm_pc + page_adj));
                }
                break;
            }

            case 0x13U: { /* OP-IMM (64-bit) */
                if (rd == 0U) break;
                if (JIT_UNLIKELY(in->jal_link_off >= 3U)) {
                    uint32_t src_r = (in->jal_link_off == 3U) ? rd : rs1;
                    jit_ensure_not_pcrel(&jc, src_r);
                    if (in->jal_link_off == 3U) { /* LA64 LU32I.D */
                        uint64_t hi = (uint64_t)(uint32_t)((int32_t)insn >> 12) << 32;
                        if (jit_is_abs_const(&jc, rd)) {
                            jit_set_gpr_const(&jc, rd, (jc.const_val[rd] & 0xFFFFFFFFULL) | hi);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr32(&jc, X64_RAX, rd); /* zero-extends low 32 bits -> RAX */
                            if (hi != 0ULL) {
                                emit_mov_r64_imm64(b, X64_RCX, hi);
                                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            }
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else if (in->jal_link_off == 4U) { /* LA64 LU52I.D */
                        uint64_t hi = ((uint64_t)((insn >> 20) & 0xFFFU)) << 52;
                        if (jit_is_abs_const(&jc, rs1)) {
                            jit_set_gpr_const(&jc, rd, (jc.const_val[rs1] & 0x000FFFFFFFFFFFFFULL) | hi);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            emit_mov_r64_imm64(b, X64_RCX, 0x000FFFFFFFFFFFFFULL);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            if (hi != 0ULL) {
                                emit_mov_r64_imm64(b, X64_RCX, hi);
                                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            }
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else if (in->jal_link_off == 6U) { /* LA64 BSTRPICK.D / BSTRPICK.W(width<32) */
                        uint32_t imm12 = (insn >> 20) & 0xFFFU;
                        uint32_t msb = (imm12 >> 6) & 0x3FU;
                        uint32_t lsb = imm12 & 0x3FU;
                        uint32_t width = msb - lsb + 1U;
                        uint64_t fmask = (width >= 64U) ? UINT64_MAX : ((1ULL << width) - 1ULL);
                        if (jit_is_abs_const(&jc, rs1)) {
                            jit_set_gpr_const(&jc, rd, (jc.const_val[rs1] >> lsb) & fmask);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            if (lsb != 0U) emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, (uint8_t)lsb);
                            if (width < 32U) {
                                emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, (int32_t)(uint32_t)fmask);
                            } else if (width == 32U) {
                                emit_mov_r32_r32(b, X64_RAX, X64_RAX);
                            } else if (lsb + width < 64U) {
                                emit_mov_r64_imm64(b, X64_RCX, fmask);
                                emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            }
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else if (in->jal_link_off == 9U) { /* LA64 ADDU16I.D rd, rj, si16 */
                        int32_t simm32 = (int32_t)(insn & 0xFFFF0000U);
                        if (jit_is_abs_const(&jc, rs1)) {
                            jit_set_gpr_const(&jc, rd, jc.const_val[rs1] + (uint64_t)(int64_t)simm32);
                        } else {
                            jit_inval_zf(&jc);
                            int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                            int hd = jit_get_gpr_hreg_write(&jc, rd);
                            int dst = (hd >= 0) ? hd : X64_RAX;
                            if (h1 >= 0 && simm32 != 0) {
                                emit_lea_disp(b, dst, h1, simm32);
                            } else {
                                if (h1 >= 0) { if (dst != h1) emit_mov_r64_r64(b, dst, h1); }
                                else         emit_mov_r64_m64(b, dst, X64_RBX, rv_reg_off(rs1));
                                if (simm32 != 0) emit_alu_r64_imm(b, ALU_EXT_ADD, dst, simm32);
                            }
                            if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                        }
                    } else if (in->jal_link_off == 11U) { /* LA64 CPUCFG rd, rj */
                        if (jit_is_abs_const(&jc, rs1)) {
                            uint32_t idx = (uint32_t)jc.const_val[rs1];
                            uint64_t val = (idx < 0x14U) ? (uint64_t)ctx->la64.cpucfg[idx] : 0ULL;
                            jit_set_gpr_const(&jc, rd, val);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            emit_xor_r32_r32(b, X64_RCX, X64_RCX);
                            emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, 0x14);
                            uint32_t jae_oor = emit_jcc_rel32_placeholder(b, X64_CC_AE);
                            emit_mov_r32_sib(b, X64_RCX, X64_RBX, X64_RAX, 2,
                                             (int32_t)offsetof(aerovm_cpu_t, la64.cpucfg));
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, jae_oor, b->pos);
                            }
                            jit_store_gpr64(&jc, rd, X64_RCX);
                        }
                    } else { /* jal_link_off == 10U: LA64 REVB.4H (0) / REVB.2W (1) / REVH.2W (2) / REVH.D (3) */
                        uint32_t kind = (insn >> 20) & 3U;
                        if (jit_is_abs_const(&jc, rs1)) {
                            uint64_t vj = jc.const_val[rs1];
                            uint64_t res;
                            if (kind == 0U) {
                                res = ((vj & 0x00FF00FF00FF00FFULL) << 8) | ((vj & 0xFF00FF00FF00FF00ULL) >> 8);
                            } else if (kind == 1U) {
                                res = ((uint64_t)__builtin_bswap32((uint32_t)vj)) |
                                      ((uint64_t)__builtin_bswap32((uint32_t)(vj >> 32)) << 32);
                            } else if (kind == 2U) {
                                res = ((vj & 0x0000FFFF0000FFFFULL) << 16) | ((vj & 0xFFFF0000FFFF0000ULL) >> 16);
                            } else {
                                res = ((vj & 0xFFFFULL) << 48) | (((vj >> 16) & 0xFFFFULL) << 32) |
                                      (((vj >> 32) & 0xFFFFULL) << 16) | ((vj >> 48) & 0xFFFFULL);
                            }
                            jit_set_gpr_const(&jc, rd, res);
                        } else {
                            jit_inval_zf(&jc);
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            if (kind == 1U) { /* REVB.2W: bswap64 + ror64 32 */
                                emit_bswap_r64(b, X64_RAX);
                                emit_shift_r64_imm(b, SH_EXT_ROR, X64_RAX, 32U);
                            } else if (kind == 2U) { /* REVH.2W */
                                emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                                emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 16U);
                                emit_mov_r64_imm64(b, X64_RDX, 0x0000FFFF0000FFFFULL);
                                emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                                emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
                                emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, 16U);
                                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            } else { /* REVB.4H (kind == 0) or REVH.D (kind == 3: bswap64 + REVB.4H) */
                                if (kind == 3U) emit_bswap_r64(b, X64_RAX);
                                emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                                emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
                                emit_mov_r64_imm64(b, X64_RDX, 0x00FF00FF00FF00FFULL);
                                emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                                emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
                                emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, 8U);
                                emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            }
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    }
                    break;
                }
                int32_t imm = JIT_UNLIKELY(in->jal_link_off != 0U)
                                  ? (int32_t)((insn >> 20) & 0xFFFU)
                                  : jit_imm_i(insn);

                /* VA-independent AUIPC + ADDI (and LA64 PCALAU12I + ORI ui12!) folding! */
                if (jit_is_pcrel(&jc, rs1) &&
                    (f3 == 0U || (f3 == 6U && imm >= 0 && imm <= 0xFFF &&
                                  ((uint32_t)jc.const_val[rs1] & 0xFFFU) == 0U))) {
                    int64_t total = (int64_t)(int32_t)jc.const_val[rs1] + (int64_t)imm;
                    if (fit_i32((uint64_t)total)) {
                        jit_set_gpr_pcrel(&jc, rd, (int32_t)total);
                        break;
                    }
                }
                jit_ensure_not_pcrel(&jc, rs1);

                /* Zbb / Zbs OP-IMM instructions */
                if ((f3 == 1U && (insn >> 26) != 0x00U) ||
                    (f3 == 5U && (insn >> 26) != 0x00U && (insn >> 26) != 0x10U)) {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    uint8_t shamt = (uint8_t)(imm12 & 0x3FU);
                    if (jit_is_abs_const(&jc, rs1)) {
                        uint64_t a = jc.const_val[rs1];
                        uint64_t res;
                        if (f3 == 1U) {
                            if (top6 == 0x0AU)      res = a | (1ULL << shamt);
                            else if (top6 == 0x12U) res = a & ~(1ULL << shamt);
                            else if (top6 == 0x1AU) res = a ^ (1ULL << shamt);
                            else if (imm12 == 0x600U) res = jit_clz64(a);
                            else if (imm12 == 0x601U) res = jit_ctz64(a);
                            else if (imm12 == 0x602U) res = jit_cpop64(a);
                            else if (imm12 == 0x604U) res = (uint64_t)(int64_t)(int8_t)a;
                            else                      res = (uint64_t)(int64_t)(int16_t)a;
                        } else {
                            if (top6 == 0x18U)        res = jit_ror64(a, shamt);
                            else if (top6 == 0x12U)   res = (a >> shamt) & 1ULL;
                            else if (imm12 == 0x287U) res = jit_orc_b(a);
                            else                      res = __builtin_bswap64(a);
                        }
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    if (f3 == 1U) {
                        if (top6 == 0x0AU)        emit_bt_r64_imm8(b, 5, X64_RAX, shamt); /* BSETI */
                        else if (top6 == 0x12U)   emit_bt_r64_imm8(b, 6, X64_RAX, shamt); /* BCLRI */
                        else if (top6 == 0x1AU)   emit_bt_r64_imm8(b, 7, X64_RAX, shamt); /* BINVI */
                        else if (imm12 == 0x600U) jit_emit_clz64(jit, b);                 /* CLZ */
                        else if (imm12 == 0x601U) jit_emit_ctz64(jit, b);                 /* CTZ */
                        else if (imm12 == 0x602U) jit_emit_cpop64(jit, b);                /* CPOP */
                        else if (imm12 == 0x604U) emit_movsx_r64_r8(b, X64_RAX, X64_RAX); /* SEXT.B */
                        else                      emit_movsx_r64_r16(b, X64_RAX, X64_RAX);/* SEXT.H */
                    } else {
                        if (top6 == 0x18U) { /* RORI */
                            if (shamt != 0U) emit_shift_r64_imm(b, SH_EXT_ROR, X64_RAX, shamt);
                        } else if (top6 == 0x12U) { /* BEXTI */
                            emit_bt_r64_imm8(b, 4, X64_RAX, shamt);
                            emit_setcc_r8(b, 0x92U, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        } else if (imm12 == 0x287U) { /* ORC.B */
                            jit_emit_orc_b(b);
                        } else { /* REV8 */
                            emit_bswap_r64(b, X64_RAX);
                        }
                    }
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Scaled-Index Address Fusion: SLLI tmp, idx, 1/2/3 + ADD dst, base, tmp -> LEA! */
                if (f3 == 1U && (insn >> 26) == 0x00U && i + 1U < count &&
                    !jit_opt_insn_has_superop(plan_ptr, i) &&
                    !jit_opt_insn_has_superop(plan_ptr, (unsigned)i + 1U)) {
                    uint8_t shamt = (uint8_t)((insn >> 20) & 0x3FU);
                    const jit_insn_t *nxt = &insns[i + 1U];
                    if (shamt >= 1U && shamt <= 3U && !jit_is_abs_const(&jc, rs1) &&
                        nxt->opcode == 0x33U && nxt->f3 == 0U && nxt->f7 == 0x00U && nxt->rd != 0U) {
                        uint32_t base_g = 0U;
                        if (nxt->rs2 == rd && nxt->rs1 != 0U) base_g = nxt->rs1;
                        else if (nxt->rs1 == rd && nxt->rs2 != 0U) base_g = nxt->rs2;
                        if (base_g != 0U && base_g != rd &&
                            (nxt->rd == rd || jit_ir_reg_dead_after(insns, plan_ptr, count, (unsigned)i + 2U, rd))) {
                            int h_idx = jit_get_gpr_hreg_read(&jc, rs1);
                            if (h_idx < 0) { jit_load_gpr64(&jc, X64_RAX, rs1); h_idx = X64_RAX; }
                            int h_base = (jc.const_kind[base_g] != CONST_NONE) ? -1 : jit_get_gpr_hreg_read(&jc, base_g);
                            if (h_base < 0) { jit_load_gpr64(&jc, X64_RCX, base_g); h_base = X64_RCX; }
                            int h_dst = jit_get_gpr_hreg_write(&jc, nxt->rd);
                            int dst_r = (h_dst >= 0) ? h_dst : X64_RDX;
                            emit_lea_sib(b, dst_r, h_base, h_idx, (int)shamt, 0);
                            if (h_dst < 0) {
                                emit_mov_m64_r64(b, X64_RBX, rv_reg_off(nxt->rd), dst_r);
                            }
                            if (nxt->rd != rd) {
                                jc.const_kind[rd] = CONST_NONE;
                                jc.const_pending_mask &= ~(1U << rd);
                            }
                            if (jc.zf_reg == (int)rd || jc.zf_reg == (int)nxt->rd) jit_inval_zf(&jc);
                            i++; /* consumed nxt! */
                            break;
                        }
                    }
                }

                /* Compile-time constant folding when rs1 is known absolute constant */
                if (jit_is_abs_const(&jc, rs1)) {
                    uint64_t a = jc.const_val[rs1];
                    uint64_t im = (uint64_t)(int64_t)imm;
                    uint64_t res;
                    if (f3 == 0U)      res = a + im;
                    else if (f3 == 2U) res = ((int64_t)a < (int64_t)im) ? 1ULL : 0ULL;
                    else if (f3 == 3U) res = (a < im) ? 1ULL : 0ULL;
                    else if (f3 == 4U) res = a ^ im;
                    else if (f3 == 6U) res = a | im;
                    else if (f3 == 7U) res = a & im;
                    else if (f3 == 1U) res = a << ((insn >> 20) & 0x3FU);
                    else {
                        uint32_t sh = (insn >> 20) & 0x3FU;
                        res = ((insn >> 26) == 0x00U) ? (a >> sh) : (uint64_t)((int64_t)a >> sh);
                    }
                    jit_set_gpr_const(&jc, rd, res);
                    break;
                }

                if (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U) {
                    int ext = (f3 == 0U) ? ALU_EXT_ADD :
                              (f3 == 4U) ? ALU_EXT_XOR :
                              (f3 == 6U) ? ALU_EXT_OR  : ALU_EXT_AND;
                    int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);

                    if (f3 == 0U && imm != 0 && h1 >= 0 && hd >= 0 && hd != h1 &&
                        !next_insn_is_bz_on_reg(insns, count, i, rd)) {
                        /* Non-destructive 3-op ADDI via LEA (1 insn, doesn't clobber flags) */
                        emit_lea_disp(b, hd, h1, imm);
                        if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    } else if (hd >= 0) {
                        if (h1 >= 0) {
                            emit_mov_r64_r64(b, hd, h1);
                        } else {
                            emit_mov_r64_m64(b, hd, X64_RBX, rv_reg_off(rs1));
                        }
                        if (f3 == 7U || imm != 0) {
                            emit_alu_r64_imm(b, ext, hd, imm);
                            jc.zf_reg = (int)rd;
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                    } else if (rd == rs1 && h1 < 0) {
                        if (f3 == 7U || imm != 0) {
                            emit_alu_m64_imm(b, ext, X64_RBX, rv_reg_off(rd), imm);
                            jc.zf_reg = (int)rd;
                        }
                    } else {
                        if (h1 >= 0) emit_mov_r64_r64(b, X64_RAX, h1);
                        else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                        if (f3 == 7U || imm != 0) {
                            emit_alu_r64_imm(b, ext, X64_RAX, imm);
                            jc.zf_reg = (int)rd;
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                } else if (f3 == 2U || f3 == 3U) { /* SLTI / SLTIU */
                    int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                    if (h1 >= 0) {
                        emit_alu_r64_imm(b, ALU_EXT_CMP, h1, imm);
                    } else {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                        emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, imm);
                    }
                    jit_inval_zf(&jc);
                    emit_setcc_r8(b, (f3 == 2U) ? 0x9CU : 0x92U, X64_RAX);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    if (hd >= 0) {
                        emit_movzx_r32_r8(b, hd, X64_RAX);
                    } else {
                        emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                } else { /* SLLI / SRLI / SRAI */
                    uint8_t shamt = (uint8_t)((insn >> 20) & 0x3FU);
                    int ext = (f3 == 1U) ? SH_EXT_SHL :
                              ((insn >> 26) == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                    int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    if (f3 == 1U && shamt == 1U && h1 >= 0 && hd >= 0 && hd != h1) {
                        /* SLLI dst, src, 1 -> single LEA dst, [src + src]! */
                        emit_lea_sib(b, hd, h1, h1, 0, 0);
                        if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    } else if (hd >= 0) {
                        if (h1 >= 0) emit_mov_r64_r64(b, hd, h1);
                        else         emit_mov_r64_m64(b, hd, X64_RBX, rv_reg_off(rs1));
                        if (shamt != 0U) {
                            emit_shift_r64_imm(b, ext, hd, shamt);
                            jit_inval_zf(&jc);
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                    } else if (rd == rs1 && h1 < 0) {
                        if (shamt != 0U) {
                            emit_shift_m64_imm(b, ext, X64_RBX, rv_reg_off(rd), shamt);
                            jit_inval_zf(&jc);
                        }
                    } else {
                        if (h1 >= 0) emit_mov_r64_r64(b, X64_RAX, h1);
                        else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                        if (shamt != 0U) {
                            emit_shift_r64_imm(b, ext, X64_RAX, shamt);
                            jit_inval_zf(&jc);
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                }
                break;
            }

            case 0x1BU: { /* OP-IMM-32 (ADDIW, SLLIW, SRLIW, SRAIW + Zba SLLI.UW + Zbb CLZW/CTZW/CPOPW/RORIW) */
                if (rd == 0U) break;
                jit_ensure_not_pcrel(&jc, rs1);
                {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    if (f3 == 1U && top6 == 0x02U) { /* SLLI.UW (Zba: full 64-bit) */
                        uint8_t shamt = (uint8_t)(imm12 & 0x3FU);
                        if (jit_is_abs_const(&jc, rs1)) {
                            jit_set_gpr_const(&jc, rd, ((uint64_t)(uint32_t)jc.const_val[rs1]) << shamt);
                            break;
                        }
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        if (shamt != 0U) {
                            emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, shamt);
                            jit_inval_zf(&jc);
                        } else if (jc.zf_reg == (int)rd) {
                            jit_inval_zf(&jc);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (f3 == 1U && (imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U)) {
                        if (jit_is_abs_const(&jc, rs1)) {
                            uint32_t a = (uint32_t)jc.const_val[rs1];
                            uint32_t res = (imm12 == 0x600U) ? jit_clz32(a) :
                                           (imm12 == 0x601U) ? jit_ctz32(a) : jit_cpop32(a);
                            jit_set_gpr_const(&jc, rd, (uint64_t)res);
                            break;
                        }
                        jit_inval_zf(&jc);
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        if (imm12 == 0x600U)      jit_emit_clz32(jit, b);
                        else if (imm12 == 0x601U) jit_emit_ctz32(jit, b);
                        else                      jit_emit_cpop32(jit, b);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (f3 == 5U && f7 == 0x30U) { /* RORIW (Zbb) */
                        uint8_t shamt = (uint8_t)(rs2 & 0x1FU);
                        if (jit_is_abs_const(&jc, rs1)) {
                            uint32_t res = jit_ror32((uint32_t)jc.const_val[rs1], shamt);
                            jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                            break;
                        }
                        jit_inval_zf(&jc);
                        int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int work = (hd >= 0) ? hd : X64_RAX;
                        if (shamt == 0U) {
                            if (!omit_ext[i]) {
                                if (h1 >= 0) emit_movsxd_r64_r32(b, work, h1);
                                else         emit_movsxd_r64_m32(b, work, X64_RBX, rv_reg_off(rs1));
                            } else if (h1 >= 0) {
                                if (work != h1) emit_mov_r32_r32(b, work, h1);
                            } else {
                                emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                            }
                        } else {
                            if (h1 >= 0) {
                                if (work != h1) emit_mov_r32_r32(b, work, h1);
                            } else {
                                emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                            }
                            emit_shift_r32_imm(b, SH_EXT_ROR, work, shamt);
                            if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                        }
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                        break;
                    }
                }
                if (jit_is_abs_const(&jc, rs1)) {
                    uint32_t a = (uint32_t)jc.const_val[rs1];
                    uint32_t res;
                    if (f3 == 0U)      res = a + (uint32_t)jit_imm_i(insn);
                    else if (f3 == 1U) res = a << (rs2 & 0x1FU);
                    else               res = (f7 == 0x00U) ? (a >> (rs2 & 0x1FU))
                                                           : (uint32_t)((int32_t)a >> (rs2 & 0x1FU));
                    jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                    break;
                }
                jit_inval_zf(&jc);
                int32_t imm32 = (f3 == 0U) ? jit_imm_i(insn) : 0;
                uint8_t shamt = (uint8_t)(rs2 & 0x1FU);
                bool is_nop32 = (f3 == 0U) ? (imm32 == 0) : (shamt == 0U);
                int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                int hd = jit_get_gpr_hreg_write(&jc, rd);
                int work = (hd >= 0) ? hd : X64_RAX;
                if (is_nop32) {
                    /* SEXT.W (addiw rd, rs1, 0 / slliw rd, rs1, 0): 1-insn in-place! */
                    if (!omit_ext[i]) {
                        if (h1 >= 0) emit_movsxd_r64_r32(b, work, h1);
                        else         emit_movsxd_r64_m32(b, work, X64_RBX, rv_reg_off(rs1));
                    } else if (h1 >= 0) {
                        if (work != h1) emit_mov_r32_r32(b, work, h1);
                    } else {
                        emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                    }
                } else {
                    if (h1 >= 0) {
                        if (work != h1) emit_mov_r32_r32(b, work, h1);
                    } else {
                        emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                    }
                    if (f3 == 0U) {
                        emit_alu_r32_imm(b, ALU_EXT_ADD, work, imm32);
                    } else {
                        int ext = (f3 == 1U) ? SH_EXT_SHL : (f7 == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                        emit_shift_r32_imm(b, ext, work, shamt);
                    }
                    if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                }
                if (hd < 0) {
                    emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                }
                break;
            }

            case 0x33U: { /* OP (64-bit R-type + RV64M + LA64 32x32->64 / ALSL4 / NOR) */
                if (rd == 0U) break;
                jit_ensure_not_pcrel(&jc, rs1);
                jit_ensure_not_pcrel(&jc, rs2);
                if (JIT_UNLIKELY(f7 == 0x02U || f7 == 0x03U)) {
                    jit_inval_zf(&jc);
                    if (f7 == 0x03U && f3 == 1U) { /* LA64 BYTEPICK.D rd, rj(rs1), rk(rs2), sh */
                        uint8_t sh = (uint8_t)(in->jal_link_off & 63U);
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        jit_load_gpr64(&jc, X64_RCX, rs2);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, sh);
                        emit_shift_r64_imm(b, SH_EXT_SHL, X64_RCX, (uint8_t)(64U - sh));
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (f7 == 0x03U) { /* LA64 BSTRINS.D rd(rs1), rj(rs2), msbd, lsbd */
                        uint32_t msb = (in->jal_link_off >> 6) & 0x3FU;
                        uint32_t lsb = in->jal_link_off & 0x3FU;
                        uint32_t width = msb - lsb + 1U;
                        uint64_t fmask = (width >= 64U) ? UINT64_MAX : ((1ULL << width) - 1ULL);
                        uint64_t smask = fmask << lsb;
                        if (width >= 64U) {
                            jit_load_gpr64(&jc, X64_RAX, rs2);
                        } else {
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            jit_load_gpr64(&jc, X64_RCX, rs2);
                            if (lsb != 0U) emit_shift_r64_imm(b, SH_EXT_SHL, X64_RCX, (uint8_t)lsb);
                            emit_mov_r64_imm64(b, X64_RDX, smask);
                            emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                            emit_not_r64(b, X64_RDX);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (f3 == 0U) { /* LA64 MULW.D.W */
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_movsxd_r64_r32(b, X64_RCX, X64_RCX);
                        emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 1U) { /* LA64 MULW.D.WU */
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 2U) { /* LA64 ALSL.D sa2=3: (rs1 << 4) + rs2 */
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, 4U);
                        jit_load_gpr64(&jc, X64_RCX, rs2);
                        emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 3U) { /* LA64 NOR: ~(rs1 | rs2) */
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        jit_load_gpr64(&jc, X64_RCX, rs2);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        emit_not_r64(b, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else { /* f3 = 4..7: LA64 ALSL.WU (sh = f3 - 3, zero-extended 32->64) */
                        uint8_t sh = (uint8_t)(f3 - 3U);
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, sh);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_alu_r32_r32(b, 0x03U, X64_RAX, X64_RCX); /* 32-bit ADD auto-zero-extends EAX -> RAX! */
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }
                if (f7 == 0x01U) {
                    /* RV64M */
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2) && f3 == 0U) {
                        jit_set_gpr_const(&jc, rd, jc.const_val[rs1] * jc.const_val[rs2]);
                        break;
                    }
                    jit_inval_zf(&jc);
                    switch (f3) {
                        case 0U: { /* MUL */
                            int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                            int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                            if (h1 >= 0 && h2 >= 0) {
                                int hd = jit_get_gpr_hreg_write(&jc, rd);
                                if (hd >= 0 && hd != h2) {
                                    emit_mov_r64_r64(b, hd, h1);
                                    emit_imul_r64_r64(b, hd, h2);
                                } else {
                                    emit_mov_r64_r64(b, X64_RAX, h1);
                                    emit_imul_r64_r64(b, X64_RAX, h2);
                                    if (hd >= 0) emit_mov_r64_r64(b, hd, X64_RAX);
                                    else         emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                                }
                            } else {
                                jit_load_gpr64(&jc, X64_RAX, rs1);
                                if (h2 >= 0) {
                                    emit_imul_r64_r64(b, X64_RAX, h2);
                                } else if (!jit_is_abs_const(&jc, rs2)) {
                                    emit_imul_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs2));
                                } else {
                                    jit_load_gpr64(&jc, X64_RCX, rs2);
                                    emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                                }
                                jit_store_gpr64(&jc, rd, X64_RAX);
                            }
                            break;
                        }
                        case 1U: /* MULH */
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            jit_load_gpr64(&jc, X64_RCX, rs2);
                            emit_imul1_r64(b, X64_RCX);
                            jit_store_gpr64(&jc, rd, X64_RDX);
                            break;
                        case 2U: /* MULHSU */
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            jit_load_gpr64(&jc, X64_RCX, rs2);
                            emit_mov_r64_r64(b, X64_R8, X64_RAX);
                            emit_mul_r64(b, X64_RCX);
                            emit_shift_r64_imm(b, SH_EXT_SAR, X64_R8, 63U);
                            emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX);
                            emit_alu_r64_r64(b, 0x2BU, X64_RDX, X64_R8);
                            jit_store_gpr64(&jc, rd, X64_RDX);
                            break;
                        case 3U: /* MULHU */
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            jit_load_gpr64(&jc, X64_RCX, rs2);
                            emit_mul_r64(b, X64_RCX);
                            jit_store_gpr64(&jc, rd, X64_RDX);
                            break;
                        case 4U: jit_emit_divrem64(&jc, rd, rs1, rs2, true,  false); break;
                        case 5U: jit_emit_divrem64(&jc, rd, rs1, rs2, false, false); break;
                        case 6U: jit_emit_divrem64(&jc, rd, rs1, rs2, true,  true);  break;
                        default: jit_emit_divrem64(&jc, rd, rs1, rs2, false, true);  break;
                    }
                    break;
                }

                /* Zba: SH1ADD / SH2ADD / SH3ADD -> single x86 LEA! */
                if (f7 == 0x10U) {
                    int scale = (int)(f3 >> 1);
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        jit_set_gpr_const(&jc, rd, (jc.const_val[rs1] << scale) + jc.const_val[rs2]);
                        break;
                    }
                    int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    if (h1 < 0) { jit_load_gpr64(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                    if (h2 < 0) { jit_load_gpr64(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    int dst = (hd >= 0) ? hd : X64_RDX;
                    emit_lea_sib(b, dst, h2, h1, scale, 0);
                    if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                    if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    break;
                }

                /* Zbb: MIN / MINU / MAX / MAXU */
                if (f7 == 0x05U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t a = jc.const_val[rs1];
                        uint64_t v = jc.const_val[rs2];
                        uint64_t res;
                        if (f3 == 4U)      res = ((int64_t)a < (int64_t)v) ? a : v;
                        else if (f3 == 5U) res = (a < v) ? a : v;
                        else if (f3 == 6U) res = ((int64_t)a > (int64_t)v) ? a : v;
                        else               res = (a > v) ? a : v;
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr64(&jc, X64_RCX, rs2);
                    emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_RCX);
                    uint8_t cc = (f3 == 4U) ? X64_CC_G :
                                 (f3 == 5U) ? X64_CC_A :
                                 (f3 == 6U) ? X64_CC_L : X64_CC_B;
                    emit_cmovcc_r64_r64(b, cc, X64_RAX, X64_RCX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Zbb: XNOR / ORN / ANDN */
                if (f7 == 0x20U && (f3 == 4U || f3 == 6U || f3 == 7U)) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t a = jc.const_val[rs1];
                        uint64_t v = jc.const_val[rs2];
                        uint64_t res = (f3 == 4U) ? ~(a ^ v) :
                                       (f3 == 6U) ? (a | ~v) : (a & ~v);
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    if (f3 == 7U && jit->has_tzcnt) {
                        int h2 = (rs2 != 0U && jc.const_kind[rs2] == CONST_NONE)
                            ? jit_get_gpr_hreg_read(&jc, rs2) : -1;
                        int h1 = (rs1 != 0U && jc.const_kind[rs1] == CONST_NONE)
                            ? jit_get_gpr_hreg_read(&jc, rs1) : -1;
                        if (h2 < 0) { jit_load_gpr64(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                        if (h1 < 0) { jit_load_gpr64(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int dst = (hd >= 0) ? hd : X64_RAX;
                        emit_bmi1_andn(b, true, dst, h2, h1);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                        break;
                    }
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr64(&jc, X64_RCX, rs2);
                    if (f3 == 4U) {
                        emit_alu_r64_r64(b, 0x33U, X64_RAX, X64_RCX);
                        emit_not_r64(b, X64_RAX);
                    } else {
                        emit_not_r64(b, X64_RCX);
                        emit_alu_r64_r64(b, (f3 == 6U) ? 0x0BU : 0x23U, X64_RAX, X64_RCX);
                    }
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Zbb: ROL / ROR */
                if (f7 == 0x30U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t res = (f3 == 1U)
                            ? jit_rol64(jc.const_val[rs1], (uint32_t)jc.const_val[rs2])
                            : jit_ror64(jc.const_val[rs1], (uint32_t)jc.const_val[rs2]);
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr32(&jc, X64_RCX, rs2);
                    emit_shift_r64_cl(b, (f3 == 1U) ? SH_EXT_ROL : SH_EXT_ROR, X64_RAX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Zicond: CZERO.EQZ (f3=5) / CZERO.NEZ (f3=7) */
                if (f7 == 0x07U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t a = jc.const_val[rs1];
                        uint64_t c = jc.const_val[rs2];
                        uint64_t res = (f3 == 5U) ? ((c == 0ULL) ? 0ULL : a)
                                                  : ((c != 0ULL) ? 0ULL : a);
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    if (rs1 == 0U || (f3 == 5U && rs2 == 0U)) {
                        jit_set_gpr_const(&jc, rd, 0ULL);
                        break;
                    }
                    if (f3 == 7U && rs2 == 0U) {
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr64(&jc, X64_RCX, rs2);
                    emit_xor_r32_r32(b, X64_RDX, X64_RDX);
                    emit_test_r64_r64(b, X64_RCX, X64_RCX);
                    emit_cmovcc_r64_r64(b, (f3 == 5U) ? X64_CC_E : X64_CC_NE, X64_RAX, X64_RDX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Zbs: BSET / BCLR / BINV / BEXT */
                if (f7 == 0x14U || f7 == 0x24U || f7 == 0x34U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t a = jc.const_val[rs1];
                        uint32_t bit = (uint32_t)(jc.const_val[rs2] & 0x3FU);
                        uint64_t res;
                        if (f3 == 5U)           res = (a >> bit) & 1ULL;
                        else if (f7 == 0x14U)   res = a | (1ULL << bit);
                        else if (f7 == 0x24U)   res = a & ~(1ULL << bit);
                        else                    res = a ^ (1ULL << bit);
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr64(&jc, X64_RAX, rs1);
                    jit_load_gpr64(&jc, X64_RCX, rs2);
                    if (f3 == 5U) { /* BEXT */
                        emit_bt_r64_r64(b, 0xA3U, X64_RAX, X64_RCX);
                        emit_setcc_r8(b, 0x92U, X64_RAX);
                        emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                    } else {
                        uint8_t op2 = (f7 == 0x14U) ? 0xABU : (f7 == 0x24U ? 0xB3U : 0xBBU);
                        emit_bt_r64_r64(b, op2, X64_RAX, X64_RCX);
                    }
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                /* Both operands constant -> fold! */
                if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                    uint64_t a = jc.const_val[rs1];
                    uint64_t v = jc.const_val[rs2];
                    uint64_t res;
                    switch (f3) {
                        case 0U: res = (f7 == 0x00U) ? (a + v) : (a - v); break;
                        case 1U: res = a << (v & 0x3FU); break;
                        case 2U: res = ((int64_t)a < (int64_t)v) ? 1ULL : 0ULL; break;
                        case 3U: res = (a < v) ? 1ULL : 0ULL; break;
                        case 4U: res = a ^ v; break;
                        case 5U: res = (f7 == 0x00U) ? (a >> (v & 0x3FU))
                                                     : (uint64_t)((int64_t)a >> (v & 0x3FU)); break;
                        case 6U: res = a | v; break;
                        default: res = a & v; break;
                    }
                    jit_set_gpr_const(&jc, rd, res);
                    break;
                }

                if (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U) {
                    uint8_t op_rm = (f3 == 0U) ? ((f7 == 0x00U) ? 0x03U : 0x2BU) :
                                    (f3 == 4U) ? 0x33U :
                                    (f3 == 6U) ? 0x0BU : 0x23U;
                    int alu_ext = (f3 == 0U) ? ((f7 == 0x00U) ? ALU_EXT_ADD : ALU_EXT_SUB) :
                                  (f3 == 4U) ? ALU_EXT_XOR :
                                  (f3 == 6U) ? ALU_EXT_OR : ALU_EXT_AND;

                    /* Constant RHS folded as imm32 */
                    if (jit_is_abs_const(&jc, rs2) && fit_i32(jc.const_val[rs2])) {
                        int32_t imm = (int32_t)(int64_t)jc.const_val[rs2];
                        int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        if (hd >= 0) {
                            if (h1 >= 0) emit_mov_r64_r64(b, hd, h1);
                            else         emit_mov_r64_m64(b, hd, X64_RBX, rv_reg_off(rs1));
                            if (f3 == 7U || imm != 0) {
                                emit_alu_r64_imm(b, alu_ext, hd, imm);
                                jc.zf_reg = (int)rd;
                            } else if (jc.zf_reg == (int)rd) {
                                jit_inval_zf(&jc);
                            }
                        } else {
                            if (h1 >= 0) emit_mov_r64_r64(b, X64_RAX, h1);
                            else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            if (f3 == 7U || imm != 0) {
                                emit_alu_r64_imm(b, alu_ext, X64_RAX, imm);
                                jc.zf_reg = (int)rd;
                            } else if (jc.zf_reg == (int)rd) {
                                jit_inval_zf(&jc);
                            }
                            emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                        }
                        break;
                    }

                    /* Register-to-register fast path!
                     * Snapshot rs1/rs2 constant state BEFORE jit_get_gpr_hreg_write(rd)
                     * so rd == rs1 and rd == rs2 never observe cleared is_const[].
                     */
                    bool rs1_const = jit_is_abs_const(&jc, rs1);
                    uint64_t rs1_cval = jc.const_val[rs1];
                    bool rs2_const = jit_is_abs_const(&jc, rs2);
                    uint64_t rs2_cval = jc.const_val[rs2];
                    int h1 = rs1_const ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = rs2_const ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    int hd_slot = jc.gpr_to_slot[rd];

                    /* Non-destructive 3-op ADD via LEA when dst != src1 && dst != src2 */
                    if (f3 == 0U && f7 == 0x00U && h1 >= 0 && h2 >= 0 && hd_slot >= 0 &&
                        rd != rs1 && rd != rs2 && !next_insn_is_bz_on_reg(insns, count, i, rd)) {
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        emit_lea_sib(b, hd, h1, h2, 0, 0);
                        break;
                    }

                    /* In-place in pinned destination register (safe whenever rd != rs2, or commutative & rd == rs2!) */
                    if (hd_slot >= 0 && (rd != rs2 || (f3 != 0U || f7 == 0x00U))) {
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        if (rd == rs2 && rd != rs1) {
                            /* Commutative op with rd == rs2: dst = dst op rs1 */
                            if (rs2_const) {
                                emit_mov_r64_imm64(b, hd, rs2_cval);
                            }
                            if (h1 >= 0) {
                                emit_alu_r64_r64(b, op_rm, hd, h1);
                            } else if (!rs1_const) {
                                emit_alu_r64_m64(b, op_rm, hd, X64_RBX, rv_reg_off(rs1));
                            } else {
                                emit_mov_r64_imm64(b, X64_RAX, rs1_cval);
                                emit_alu_r64_r64(b, op_rm, hd, X64_RAX);
                            }
                        } else {
                            if (h1 >= 0) emit_mov_r64_r64(b, hd, h1);
                            else if (rs1_const) emit_mov_r64_imm64(b, hd, rs1_cval);
                            else emit_mov_r64_m64(b, hd, X64_RBX, rv_reg_off(rs1));

                            if (h2 >= 0) {
                                emit_alu_r64_r64(b, op_rm, hd, h2);
                            } else if (!rs2_const) {
                                emit_alu_r64_m64(b, op_rm, hd, X64_RBX, rv_reg_off(rs2));
                            } else {
                                emit_mov_r64_imm64(b, X64_RAX, rs2_cval);
                                emit_alu_r64_r64(b, op_rm, hd, X64_RAX);
                            }
                        }
                        jc.zf_reg = (int)rd;
                    } else {
                        /* General path via RAX (handles SUB with rd == rs2 and unpinned rd) */
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        if (h2 >= 0) {
                            emit_alu_r64_r64(b, op_rm, X64_RAX, h2);
                        } else if (!rs2_const) {
                            emit_alu_r64_m64(b, op_rm, X64_RAX, X64_RBX, rv_reg_off(rs2));
                        } else {
                            emit_mov_r64_imm64(b, X64_RCX, rs2_cval);
                            emit_alu_r64_r64(b, op_rm, X64_RAX, X64_RCX);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        jc.zf_reg = (int)rd;
                    }
                } else if (f3 == 1U || f3 == 5U) { /* SLL / SRL / SRA */
                    int sh_ext = (f3 == 1U) ? SH_EXT_SHL : (f7 == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                    if (jit_is_abs_const(&jc, rs2)) {
                        uint8_t shamt = (uint8_t)(jc.const_val[rs2] & 0x3FU);
                        int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int dst = (hd >= 0) ? hd : X64_RAX;
                        if (h1 >= 0) emit_mov_r64_r64(b, dst, h1);
                        else         emit_mov_r64_m64(b, dst, X64_RBX, rv_reg_off(rs1));
                        if (shamt != 0U) {
                            emit_shift_r64_imm(b, sh_ext, dst, shamt);
                            jit_inval_zf(&jc);
                        }
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                        break;
                    }
                    if (jit->has_bmi2) {
                        /* BMI2 shlx / shrx / sarx: zero RCX contention, 3-operand, preserves flags! */
                        int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                        int h2 = jit_get_gpr_hreg_read(&jc, rs2);
                        if (h1 < 0) { jit_load_gpr64(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                        if (h2 < 0) { jit_load_gpr64(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int dst = (hd >= 0) ? hd : X64_RDX;
                        emit_bmi2_shift(b, true, sh_ext, dst, h1, h2);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                        if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    } else {
                        jit_inval_zf(&jc);
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_shift_r64_cl(b, sh_ext, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                } else { /* SLT / SLTU */
                    jit_inval_zf(&jc);
                    int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    int lhs = (h1 >= 0) ? h1 : X64_RAX;
                    if (h1 < 0) jit_load_gpr64(&jc, X64_RAX, rs1);
                    if (jit_is_abs_const(&jc, rs2) && fit_i32(jc.const_val[rs2])) {
                        emit_alu_r64_imm(b, ALU_EXT_CMP, lhs, (int32_t)(int64_t)jc.const_val[rs2]);
                    } else if (h2 >= 0) {
                        emit_alu_r64_r64(b, 0x3BU, lhs, h2);
                    } else if (!jit_is_abs_const(&jc, rs2)) {
                        emit_alu_r64_m64(b, 0x3BU, lhs, X64_RBX, rv_reg_off(rs2));
                    } else {
                        emit_mov_r64_imm64(b, X64_RCX, jc.const_val[rs2]);
                        emit_alu_r64_r64(b, 0x3BU, lhs, X64_RCX);
                    }
                    emit_setcc_r8(b, (f3 == 2U) ? 0x9CU : 0x92U, X64_RAX);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    if (hd >= 0) {
                        emit_movzx_r32_r8(b, hd, X64_RAX);
                    } else {
                        emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                }
                break;
            }

            case 0x3BU: { /* OP-32 (RV64I/M 32-bit word R-type + LA64 ALSL.W / REVB.2H / BSTRINS.W) */
                if (rd == 0U) break;
                jit_ensure_not_pcrel(&jc, rs1);
                jit_ensure_not_pcrel(&jc, rs2);
                if (JIT_UNLIKELY(f7 == 0x02U || f7 == 0x03U)) {
                    jit_inval_zf(&jc);
                    if (f7 == 0x03U) { /* LA64 BSTRINS.W */
                        uint32_t msb = (in->jal_link_off >> 5) & 0x1FU;
                        uint32_t lsb = in->jal_link_off & 0x1FU;
                        uint32_t width = msb - lsb + 1U;
                        uint32_t fmask = (width >= 32U) ? 0xFFFFFFFFU : ((1U << width) - 1U);
                        uint32_t smask = fmask << lsb;
                        if (width >= 32U) {
                            jit_load_gpr32(&jc, X64_RAX, rs2);
                        } else {
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            jit_load_gpr32(&jc, X64_RCX, rs2);
                            if (lsb != 0U) emit_shift_r32_imm(b, SH_EXT_SHL, X64_RCX, (uint8_t)lsb);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)smask);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, (int32_t)(~smask));
                            emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RCX);
                        }
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 4U) { /* LA64 REVB.2H: bswap64 + shr32 + ror32 16 + movsxd */
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_bswap_r64(b, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 32U);
                        emit_shift_r32_imm(b, SH_EXT_ROR, X64_RAX, 16U);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 5U || f3 == 6U) { /* LA64 MULH.W (f3=5) / MULH.WU (f3=6) */
                        if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                            uint64_t res = (f3 == 5U)
                                ? (uint64_t)(((int64_t)(int32_t)jc.const_val[rs1] * (int64_t)(int32_t)jc.const_val[rs2]) >> 32)
                                : (uint64_t)(int64_t)(int32_t)(uint32_t)(((uint64_t)(uint32_t)jc.const_val[rs1] * (uint64_t)(uint32_t)jc.const_val[rs2]) >> 32);
                            jit_set_gpr_const(&jc, rd, res);
                        } else if (f3 == 5U) {
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            jit_load_gpr32(&jc, X64_RCX, rs2);
                            emit_movsxd_r64_r32(b, X64_RCX, X64_RCX);
                            emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                            emit_shift_r64_imm(b, SH_EXT_SAR, X64_RAX, 32U);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        } else {
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            jit_load_gpr32(&jc, X64_RCX, rs2);
                            emit_imul_r64_r64(b, X64_RAX, X64_RCX);
                            emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 32U);
                            if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else { /* f3 = 0..3: LA64 ALSL.W (sh = f3 + 1, sign-extended 32->64) */
                        uint8_t sh = (uint8_t)(f3 + 1U);
                        int h1 = (rs1 != 0U && jc.const_kind[rs1] == CONST_NONE) ? jit_get_gpr_hreg_read(&jc, rs1) : -1;
                        int h2 = (rs2 != 0U && jc.const_kind[rs2] == CONST_NONE) ? jit_get_gpr_hreg_read(&jc, rs2) : -1;
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int work = (hd >= 0) ? hd : X64_RAX;
                        if (sh <= 3U && h1 >= 0 && h2 >= 0) {
                            emit_lea_sib(b, work, h2, h1, (int)sh, 0);
                            if (omit_ext[i]) emit_mov_r32_r32(b, work, work);
                        } else {
                            if (h1 >= 0) emit_mov_r32_r32(b, X64_RAX, h1);
                            else         jit_load_gpr32(&jc, X64_RAX, rs1);
                            emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, sh);
                            if (h2 >= 0) {
                                emit_alu_r32_r32(b, 0x03U, X64_RAX, h2);
                            } else {
                                jit_load_gpr32(&jc, X64_RCX, rs2);
                                emit_alu_r32_r32(b, 0x03U, X64_RAX, X64_RCX);
                            }
                            if (work != X64_RAX) emit_mov_r32_r32(b, work, X64_RAX);
                        }
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), work);
                    }
                    break;
                }
                if (f7 == 0x01U) {
                    jit_inval_zf(&jc);
                    switch (f3) {
                        case 0U: { /* MULW (in-place on pinned GPRs, zero EAX bounce!) */
                            if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                                uint32_t res = (uint32_t)jc.const_val[rs1] * (uint32_t)jc.const_val[rs2];
                                jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                                break;
                            }
                            bool rs1_const = jit_is_abs_const(&jc, rs1);
                            uint32_t rs1_cval = (uint32_t)jc.const_val[rs1];
                            bool rs2_const = jit_is_abs_const(&jc, rs2);
                            uint32_t rs2_cval = (uint32_t)jc.const_val[rs2];
                            int h1 = rs1_const ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                            int h2 = rs2_const ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                            int hd = jit_get_gpr_hreg_write(&jc, rd);
                            int work = (hd >= 0) ? hd : X64_RAX;
                            if (hd >= 0 && rd == rs2 && rd != rs1) {
                                if (rs2_const) emit_mov_r32_imm32(b, work, rs2_cval);
                                if (h1 >= 0) {
                                    emit_imul_r32_r32(b, work, h1);
                                } else if (!rs1_const) {
                                    emit_imul_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                                } else {
                                    emit_mov_r32_imm32(b, X64_RCX, rs1_cval);
                                    emit_imul_r32_r32(b, work, X64_RCX);
                                }
                            } else {
                                if (h1 >= 0) {
                                    if (work != h1) emit_mov_r32_r32(b, work, h1);
                                } else if (rs1_const) {
                                    emit_mov_r32_imm32(b, work, rs1_cval);
                                } else {
                                    emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs1));
                                }
                                if (h2 >= 0) {
                                    emit_imul_r32_r32(b, work, h2);
                                } else if (!rs2_const) {
                                    emit_imul_r32_m32(b, work, X64_RBX, rv_reg_off(rs2));
                                } else {
                                    emit_mov_r32_imm32(b, X64_RCX, rs2_cval);
                                    emit_imul_r32_r32(b, work, X64_RCX);
                                }
                            }
                            if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                            if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                            break;
                        }
                        case 4U: jit_emit_divrem32(&jc, rd, rs1, rs2, true,  false); break;
                        case 5U: jit_emit_divrem32(&jc, rd, rs1, rs2, false, false); break;
                        case 6U: jit_emit_divrem32(&jc, rd, rs1, rs2, true,  true);  break;
                        default: jit_emit_divrem32(&jc, rd, rs1, rs2, false, true);  break;
                    }
                    break;
                }

                /* Zba: ADD.UW / SH1ADD.UW / SH2ADD.UW / SH3ADD.UW (full 64-bit result) */
                if ((f7 == 0x04U && f3 == 0U) || f7 == 0x10U) {
                    int scale = (f7 == 0x04U) ? 0 : (int)(f3 >> 1);
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint64_t res = (((uint64_t)(uint32_t)jc.const_val[rs1]) << scale) + jc.const_val[rs2];
                        jit_set_gpr_const(&jc, rd, res);
                        break;
                    }
                    jit_load_gpr32(&jc, X64_RAX, rs1); /* zero-extends low 32 bits into RAX */
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    if (h2 < 0) { jit_load_gpr64(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    int dst = (hd >= 0) ? hd : X64_RDX;
                    emit_lea_sib(b, dst, h2, X64_RAX, scale, 0);
                    if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), dst);
                    if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    break;
                }

                /* Zbb: ZEXT.H (RV64: full 64-bit zero-extended low 16 bits) */
                if (f7 == 0x04U && f3 == 4U && rs2 == 0U) {
                    if (jit_is_abs_const(&jc, rs1)) {
                        jit_set_gpr_const(&jc, rd, (uint64_t)(uint16_t)jc.const_val[rs1]);
                        break;
                    }
                    int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                    int hd = jit_get_gpr_hreg_write(&jc, rd);
                    if (h1 >= 0 && hd >= 0) {
                        emit_movzx_r32_r16(b, hd, h1);
                    } else {
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_movzx_r32_r16(b, X64_RAX, X64_RAX);
                        if (hd >= 0) emit_mov_r64_r64(b, hd, X64_RAX);
                        else         emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    if (jc.zf_reg == (int)rd) jit_inval_zf(&jc);
                    break;
                }

                /* Zbb: ROLW / RORW (32-bit rotate, sign-extended to 64-bit) */
                if (f7 == 0x30U) {
                    if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        uint32_t res = (f3 == 1U)
                            ? jit_rol32((uint32_t)jc.const_val[rs1], (uint32_t)jc.const_val[rs2])
                            : jit_ror32((uint32_t)jc.const_val[rs1], (uint32_t)jc.const_val[rs2]);
                        jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                        break;
                    }
                    jit_inval_zf(&jc);
                    jit_load_gpr32(&jc, X64_RAX, rs1);
                    jit_load_gpr32(&jc, X64_RCX, rs2);
                    emit_shift_r32_cl(b, (f3 == 1U) ? SH_EXT_ROL : SH_EXT_ROR, X64_RAX);
                    if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                    break;
                }

                if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                    uint32_t a = (uint32_t)jc.const_val[rs1];
                    uint32_t v = (uint32_t)jc.const_val[rs2];
                    uint32_t res;
                    if (f3 == 0U)      res = (f7 == 0x00U) ? (a + v) : (a - v);
                    else if (f3 == 1U) res = a << (v & 0x1FU);
                    else               res = (f7 == 0x00U) ? (a >> (v & 0x1FU))
                                                           : (uint32_t)((int32_t)a >> (v & 0x1FU));
                    jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                    break;
                }

                jit_inval_zf(&jc);
                if (f3 == 0U) {
                    if (f7 == 0x20U && rs1 == 0U) {
                        /* NEGW (subw rd, x0, rs2): 1-insn NEG r32 directly in pinned reg! */
                        int h2 = jit_get_gpr_hreg_read(&jc, rs2);
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int work = (hd >= 0) ? hd : X64_RAX;
                        if (h2 >= 0) {
                            if (work != h2) emit_mov_r32_r32(b, work, h2);
                        } else {
                            emit_mov_r32_m32(b, work, X64_RBX, rv_reg_off(rs2));
                        }
                        emit_neg_r32(b, work);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, work, work);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                        break;
                    }
                    bool rs1_const = jit_is_abs_const(&jc, rs1);
                    uint32_t rs1_cval = (uint32_t)jc.const_val[rs1];
                    bool rs2_const = jit_is_abs_const(&jc, rs2);
                    uint32_t rs2_cval = (uint32_t)jc.const_val[rs2];
                    int h1 = rs1_const ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = rs2_const ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    int hd_slot = jc.gpr_to_slot[rd];
                    uint8_t op32 = (f7 == 0x00U) ? 0x03U : 0x2BU;
                    int alu_ext = (f7 == 0x00U) ? ALU_EXT_ADD : ALU_EXT_SUB;

                    if (hd_slot >= 0 && (rd != rs2 || f7 == 0x00U)) {
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        if (rd == rs2 && rd != rs1) {
                            if (rs2_const) emit_mov_r32_imm32(b, hd, rs2_cval);
                            if (h1 >= 0) {
                                emit_alu_r32_r32(b, 0x03U, hd, h1);
                            } else if (!rs1_const) {
                                emit_alu_r32_m32(b, 0x03U, hd, X64_RBX, rv_reg_off(rs1));
                            } else if (rs1_cval != 0U) {
                                emit_alu_r32_imm(b, ALU_EXT_ADD, hd, (int32_t)rs1_cval);
                            } else if (omit_ext[i]) {
                                emit_mov_r32_r32(b, hd, hd);
                            }
                        } else {
                            if (h1 >= 0) {
                                if (hd != h1) emit_mov_r32_r32(b, hd, h1);
                            } else if (rs1_const) {
                                emit_mov_r32_imm32(b, hd, rs1_cval);
                            } else {
                                emit_mov_r32_m32(b, hd, X64_RBX, rv_reg_off(rs1));
                            }
                            if (h2 >= 0) {
                                emit_alu_r32_r32(b, op32, hd, h2);
                            } else if (!rs2_const) {
                                emit_alu_r32_m32(b, op32, hd, X64_RBX, rv_reg_off(rs2));
                            } else if (rs2_cval != 0U) {
                                emit_alu_r32_imm(b, alu_ext, hd, (int32_t)rs2_cval);
                            } else if (hd == h1 && omit_ext[i]) {
                                emit_mov_r32_r32(b, hd, hd);
                            }
                        }
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, hd, hd);
                    } else {
                        if (h1 >= 0) emit_mov_r32_r32(b, X64_RAX, h1);
                        else if (rs1_const) emit_mov_r32_imm32(b, X64_RAX, rs1_cval);
                        else emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                        if (h2 >= 0) {
                            emit_alu_r32_r32(b, op32, X64_RAX, h2);
                        } else if (!rs2_const) {
                            emit_alu_r32_m32(b, op32, X64_RAX, X64_RBX, rv_reg_off(rs2));
                        } else if (rs2_cval != 0U) {
                            emit_alu_r32_imm(b, alu_ext, X64_RAX, (int32_t)rs2_cval);
                        }
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                } else {
                    int sh_ext = (f3 == 1U) ? SH_EXT_SHL : (f7 == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                    if (jit->has_bmi2 && !jit_is_abs_const(&jc, rs2)) {
                        int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                        int h2 = jit_get_gpr_hreg_read(&jc, rs2);
                        if (h1 < 0) { jit_load_gpr32(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                        if (h2 < 0) { jit_load_gpr32(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                        int hd = jit_get_gpr_hreg_write(&jc, rd);
                        int dst = (hd >= 0) ? hd : X64_RAX;
                        emit_bmi2_shift(b, false, sh_ext, dst, h1, h2);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, dst, dst);
                        if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    } else {
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_shift_r32_cl(b, sh_ext, X64_RAX);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                }
                break;
            }

            case 0x03U: { /* LOAD (with Same-Base Burst Coalescing & Hot-Loop Page Cache) */
                if (burst_arr[i].len >= 2U && jit_emit_load_burst(&jc, insns, i, &burst_arr[i])) {
                    i += (uint16_t)(burst_arr[i].len - 1U);
                    break;
                }
                int width = (f3 == 0U || f3 == 4U) ? 1 :
                            (f3 == 1U || f3 == 5U) ? 2 :
                            (f3 == 2U || f3 == 6U) ? 4 : 8;
                bool is_signed = (f3 <= 2U);
                uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                int cslot = -1;
                if (next_load_cache_slot < jc.num_load_cache_slots &&
                    rs1 != 0U && ((plan_ptr->load_clobber_mask & (1U << rs1)) == 0U) &&
                    burst_arr[i].member == 0U) {
                    cslot = (int)(next_load_cache_slot++);
                }
                jit_emit_load_ex(&jc, insn, in->len, rd, rs1, jit_ld_imm_in(in), idx_g,
                                 width, is_signed, false, in->page_off, i, cslot);
                break;
            }

            case 0x23U: { /* STORE (with Hot-Loop SoftMMU Page Cache) */
                int width = (f3 == 0U) ? 1 : (f3 == 1U) ? 2 : (f3 == 2U) ? 4 : 8;
                uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                int cslot = -1;
                if (next_load_cache_slot < jc.num_load_cache_slots && rs1 != 0U) {
                    cslot = (int)(next_load_cache_slot++);
                }
                jit_emit_store_ex(&jc, insn, in->len, rs1, rs2, jit_st_imm_in(in), idx_g,
                                  width, false, in->page_off, i, cslot);
                break;
            }

            case 0x07U: { /* LOAD-FP (FLW, FLD) or RVV 1.0 Inline Vector Load */
                if (f3 == 2U || f3 == 3U) {
                    int width = (f3 == 2U) ? 4 : 8;
                    uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                    int cslot = -1;
                    if (next_load_cache_slot < jc.num_load_cache_slots &&
                        rs1 != 0U && ((plan_ptr->load_clobber_mask & (1U << rs1)) == 0U)) {
                        cslot = (int)(next_load_cache_slot++);
                    }
                    jit_emit_load_ex(&jc, insn, in->len, rd, rs1, jit_imm_i(insn), idx_g,
                                     width, false, true, in->page_off, i, cslot);
                } else {
                    jit_emit_vec_mem(&jc, in, i, false);
                }
                break;
            }

            case 0x27U: { /* STORE-FP (FSW, FSD) or RVV 1.0 Inline Vector Store */
                if (f3 == 2U || f3 == 3U) {
                    int width = (f3 == 2U) ? 4 : 8;
                    uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                    int cslot = -1;
                    if (next_load_cache_slot < jc.num_load_cache_slots && rs1 != 0U) {
                        cslot = (int)(next_load_cache_slot++);
                    }
                    jit_emit_store_ex(&jc, insn, in->len, rs1, rs2, jit_imm_s(insn), idx_g,
                                      width, true, in->page_off, i, cslot);
                } else {
                    jit_emit_vec_mem(&jc, in, i, true);
                }
                break;
            }

            case 0x57U: { /* RVV 1.0 Inline Vector Config / Move / SSE2 ALU */
                jit_emit_op_v(&jc, in, i);
                break;
            }

            case 0x2FU: { /* RV64A Atomics */
                uint32_t f5 = (insn >> 27) & 0x1FU;
                jit_emit_atomic(&jc, insn, in->len, rd, f3, rs1, rs2, f5, in->page_off, i);
                break;
            }

            case 0x43U:
            case 0x47U:
            case 0x4BU:
            case 0x4FU: { /* FMADD / FMSUB / FNMSUB / FNMADD (FMA3 hardware!) */
                jit_inval_zf(&jc);
                uint32_t fmt = (insn >> 25) & 0x3U;
                uint32_t rs3 = in->rs3;
                /* RISC-V -> x86 FMA3 opcode mapping:
                 *   0x43 FMADD  +(a*b)+c -> 0xA9 VFMADD213
                 *   0x47 FMSUB  +(a*b)-c -> 0xAB VFMSUB213
                 *   0x4B FNMSUB -(a*b)+c -> 0xAD VFNMADD213
                 *   0x4F FNMADD -(a*b)-c -> 0xAF VFNMSUB213
                 */
                uint8_t fma_op = (op == 0x43U) ? 0xA9U :
                                 (op == 0x47U) ? 0xABU :
                                 (op == 0x4BU) ? 0xADU : 0xAFU;
                if (fmt == 1U) {
                    /* Double-precision FMA3 directly on pinned XMM3..XMM5 when possible! */
                    int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                    int x2 = jit_get_fpr_xmm_read(&jc, rs2);
                    int x3 = jit_get_fpr_xmm_read(&jc, rs3);
                    int xd = jit_get_fpr_xmm_write(&jc, rd);

                    if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                    if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }
                    if (x3 < 0) { emit_movq_xmm_m64(b, 2, X64_RBX, rv_freg_off(rs3)); x3 = 2; }

                    int dst_xmm;
                    if (xd >= 0 && xd != x2 && xd != x3) {
                        if (xd != x1) emit_movsd_xmm_xmm(b, xd, x1);
                        dst_xmm = xd;
                    } else {
                        emit_movsd_xmm_xmm(b, 0, x1);
                        dst_xmm = 0;
                    }
                    emit_fma3_213(b, true, fma_op, dst_xmm, x2, x3);
                    jit_canon_nan_d(b, dst_xmm);
                    if (xd >= 0) {
                        if (dst_xmm != xd) emit_movsd_xmm_xmm(b, xd, dst_xmm);
                    } else {
                        emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                    }
                } else {
                    /* Single-precision FMA3 with exact NaN-unboxing & NaN-boxing */
                    jit_unbox_f32_to_xmm(b, 0, rs1);
                    jit_unbox_f32_to_xmm(b, 1, rs2);
                    jit_unbox_f32_to_xmm(b, 2, rs3);
                    emit_fma3_213(b, false, fma_op, 0, 1, 2);
                    jit_canon_box_store_f32(b, rd, 0);
                }
                jc.fp_flags_so_far = true;
                jit_note_fp_write(&jc);
                break;
            }

            case 0x53U: { /* OP-FP (SSE2) */
                jit_inval_zf(&jc);
                switch (f7) {
                    case 0x01U: case 0x05U: case 0x09U: case 0x0DU: { /* FADD/FSUB/FMUL/FDIV.D */
                        uint8_t sse_op = (f7 == 0x01U) ? 0x58U :
                                         (f7 == 0x05U) ? 0x5CU :
                                         (f7 == 0x09U) ? 0x59U : 0x5EU;
                        int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                        int x2 = jit_get_fpr_xmm_read(&jc, rs2);
                        int xd = jit_get_fpr_xmm_write(&jc, rd);

                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }

                        int dst_xmm;
                        if (xd >= 0 && xd != x2) {
                            if (xd != x1) emit_movsd_xmm_xmm(b, xd, x1);
                            dst_xmm = xd;
                        } else {
                            emit_movsd_xmm_xmm(b, 0, x1);
                            dst_xmm = 0;
                        }
                        emit_sse_sd(b, sse_op, dst_xmm, x2);
                        jit_canon_nan_d(b, dst_xmm);
                        if (xd >= 0) {
                            if (dst_xmm != xd) emit_movsd_xmm_xmm(b, xd, dst_xmm);
                        } else {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jc.fp_flags_so_far = true;
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x2DU: { /* FSQRT.D */
                        int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                        int xd = jit_get_fpr_xmm_write(&jc, rd);
                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        int dst_xmm = (xd >= 0) ? xd : 0;
                        emit_sse_sd(b, 0x51U, dst_xmm, x1);
                        jit_canon_nan_d(b, dst_xmm);
                        if (xd < 0) {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jc.fp_flags_so_far = true;
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x00U: case 0x04U: case 0x08U: case 0x0CU: { /* FADD/FSUB/FMUL/FDIV.S */
                        uint8_t sse_op = (f7 == 0x00U) ? 0x58U :
                                         (f7 == 0x04U) ? 0x5CU :
                                         (f7 == 0x08U) ? 0x59U : 0x5EU;
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        jit_unbox_f32_to_xmm(b, 1, rs2);
                        emit_sse_ss(b, sse_op, 0, 1);
                        jit_canon_box_store_f32(b, rd, 0);
                        jc.fp_flags_so_far = true;
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x2CU: { /* FSQRT.S */
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        emit_sse_ss(b, 0x51U, 0, 0);
                        jit_canon_box_store_f32(b, rd, 0);
                        jc.fp_flags_so_far = true;
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x10U: { /* FSGNJ / FSGNJN / FSGNJX .S */
                        jit_unbox_f32_to_gpr(b, X64_RAX, rs1);
                        jit_unbox_f32_to_gpr(b, X64_RCX, rs2);
                        if (f3 == 0U) {
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x7FFFFFFF);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)0x80000000U);
                            emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RCX);
                        } else if (f3 == 1U) {
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x7FFFFFFF);
                            emit_not_r32(b, X64_RCX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)0x80000000U);
                            emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RCX);
                        } else {
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)0x80000000U);
                            emit_alu_r32_r32(b, 0x33U, X64_RAX, X64_RCX);
                        }
                        if (JIT_LIKELY((jc.tb_flags & TB_FLAG_LA64) == 0U)) {
                            emit_mov_r64_imm64(b, X64_RDX, RV_NAN_BOX_MASK);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
                        }
                        emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x11U: { /* FSGNJ / FSGNJN / FSGNJX .D */
                        int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                        int x2 = jit_get_fpr_xmm_read(&jc, rs2);
                        if (x1 >= 0) emit_movq_r64_xmm(b, X64_RAX, x1);
                        else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                        if (x2 >= 0) emit_movq_r64_xmm(b, X64_RCX, x2);
                        else         emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_freg_off(rs2));
                        emit_mov_r64_imm64(b, X64_RDX, RV_SIGN_MASK_D);
                        if (f3 == 0U) {
                            emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX); /* rcx &= SIGN */
                            emit_not_r64(b, X64_RDX);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX); /* rax &= ~SIGN */
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        } else if (f3 == 1U) {
                            emit_not_r64(b, X64_RCX);
                            emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                            emit_not_r64(b, X64_RDX);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        } else {
                            emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
                            emit_alu_r64_r64(b, 0x33U, X64_RAX, X64_RCX);
                        }
                        int xd = jit_get_fpr_xmm_write(&jc, rd);
                        if (xd >= 0) emit_movq_xmm_r64(b, xd, X64_RAX);
                        else         emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x14U: { /* FMIN.S / FMAX.S (inline ordered-unequal fast path + exact NaN/±0 cold fallback!) */
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        jit_unbox_f32_to_xmm(b, 1, rs2);
                        emit_ucomiss(b, 0, 1);
                        uint32_t je_cold = emit_jcc_rel32_placeholder(b, X64_CC_E); /* NaN (ZF=1,PF=1) OR equal (ZF=1, incl ±0.0) */
                        uint32_t jpick1 = emit_jcc_rel32_placeholder(b, (f3 == 0U) ? X64_CC_B : X64_CC_AE);
                        emit_movd_r32_xmm(b, X64_RAX, 1);
                        uint32_t jmp_box = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jpick1, b->pos);
                        }
                        emit_movd_r32_xmm(b, X64_RAX, 0);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_box, b->pos);
                        }
                        emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(&jc);
                        uint32_t jmp_done = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, je_cold, b->pos);
                        }
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        uint64_t fn_fp = 0ULL;
                        int64_t (*p_fp)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
                        memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
                        jit_emit_call_c_helper(&jc, fn_fp);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_done, b->pos);
                        }
                        jc.fp_flags_so_far = true;
                        break;
                    }
                    case 0x15U: { /* FMIN.D / FMAX.D (inline ordered-unequal fast path + exact NaN/±0 cold fallback!) */
                        int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                        int x2 = jit_get_fpr_xmm_read(&jc, rs2);
                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }
                        emit_ucomisd(b, x1, x2);
                        uint32_t je_cold = emit_jcc_rel32_placeholder(b, X64_CC_E); /* NaN OR equal (incl ±0.0) */
                        int slot_d = jc.fpr_to_slot[rd];
                        int dst_xmm = (slot_d >= 0) ? k_fpr_slot_xmms[slot_d] : 0;
                        uint32_t jpick1 = emit_jcc_rel32_placeholder(b, (f3 == 0U) ? X64_CC_B : X64_CC_AE);
                        emit_movsd_xmm_xmm(b, dst_xmm, x2);
                        uint32_t jmp_picked = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jpick1, b->pos);
                        }
                        emit_movsd_xmm_xmm(b, dst_xmm, x1);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_picked, b->pos);
                        }
                        if (slot_d < 0) {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jit_note_fp_write(&jc);
                        uint32_t jmp_done = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, je_cold, b->pos);
                        }
                        uint8_t dirty_fpr = jit_current_dirty_fpr_mask(&jc);
                        if (dirty_fpr != 0U) {
                            jit_emit_flush_slots(&jc, 0U, dirty_fpr);
                        }
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        uint64_t fn_fp = 0ULL;
                        int64_t (*p_fp)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
                        memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
                        jit_emit_call_c_helper(&jc, fn_fp);
                        if (slot_d >= 0) {
                            emit_movq_xmm_m64(b, k_fpr_slot_xmms[slot_d], X64_RBX, rv_freg_off(rd));
                        }
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_done, b->pos);
                        }
                        if (slot_d >= 0) {
                            jc.fpr_loaded[slot_d] = true;
                            jc.fpr_dirty[slot_d] = true;
                            jc.fpr_ever_written[slot_d] = true;
                        }
                        jc.fp_flags_so_far = true;
                        break;
                    }
                    case 0x60U:
                    case 0x61U: { /* FCVT.{W,WU,L,LU}.{S,D} (inline SSE2 RNE/RTZ + exact NaN/ovf/NX parity!) */
                        bool is_d = (f7 == 0x61U);
                        bool trunc = (jit_eff_rm(f3, flags) == 1U);
                        int src_xmm;
                        if (is_d) {
                            src_xmm = jit_get_fpr_xmm_read(&jc, rs1);
                            if (src_xmm < 0) {
                                emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1));
                                src_xmm = 0;
                            }
                        } else {
                            jit_unbox_f32_to_xmm(b, 0, rs1);
                            src_xmm = 0;
                        }

                        uint32_t jcold_lu = 0U;
                        uint32_t jcold_main = 0U;
                        if (rs2 == 3U) {
                            /* LU: pre-check bits < +2^63 BEFORE cvts*2si so [2^63, 2^64) NEVER sets MXCSR.IE! */
                            if (is_d) {
                                emit_movq_r64_xmm(b, X64_RCX, src_xmm);
                                emit_mov_r64_imm64(b, X64_RDX, 0x43E0000000000000ULL);
                                emit_alu_r64_r64(b, 0x3BU, X64_RCX, X64_RDX);
                                jcold_lu = emit_jcc_rel32_placeholder(b, X64_CC_AE);
                                emit_cvtsd2si_r64(b, X64_RAX, src_xmm, trunc);
                            } else {
                                emit_movd_r32_xmm(b, X64_RCX, src_xmm);
                                emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, (int32_t)0x5F000000U);
                                jcold_lu = emit_jcc_rel32_placeholder(b, X64_CC_AE);
                                emit_cvtss2si_r64(b, X64_RAX, src_xmm, trunc);
                            }
                            /* Exact NX check: convert RAX back & compare against src_xmm */
                            if (is_d) {
                                emit_cvtsi2sd_r64(b, 2, X64_RAX);
                                emit_ucomisd(b, 2, src_xmm);
                            } else {
                                emit_cvtsi2ss_r64(b, 2, X64_RAX);
                                emit_ucomiss(b, 2, src_xmm);
                            }
                        } else if (rs2 == 0U) { /* W: signed 32-bit, sign-extended to 64 */
                            if (is_d) emit_cvtsd2si_r32(b, X64_RAX, src_xmm, trunc);
                            else      emit_cvtss2si_r32(b, X64_RAX, src_xmm, trunc);
                            emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)0x80000000U);
                            jcold_main = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            if (is_d) {
                                emit_cvtsi2sd_r32(b, 2, X64_RAX);
                                emit_ucomisd(b, 2, src_xmm);
                            } else {
                                emit_cvtsi2ss_r32(b, 2, X64_RAX);
                                emit_ucomiss(b, 2, src_xmm);
                            }
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        } else if (rs2 == 1U) { /* WU: unsigned 32-bit, sign-extended from bit 31 to 64 */
                            if (is_d) emit_cvtsd2si_r64(b, X64_RAX, src_xmm, trunc);
                            else      emit_cvtss2si_r64(b, X64_RAX, src_xmm, trunc);
                            emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                            emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 32U);
                            emit_test_r64_r64(b, X64_RCX, X64_RCX);
                            jcold_main = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                            if (is_d) {
                                emit_cvtsi2sd_r64(b, 2, X64_RAX);
                                emit_ucomisd(b, 2, src_xmm);
                            } else {
                                emit_cvtsi2ss_r64(b, 2, X64_RAX);
                                emit_ucomiss(b, 2, src_xmm);
                            }
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        } else { /* L: signed 64-bit */
                            if (is_d) emit_cvtsd2si_r64(b, X64_RAX, src_xmm, trunc);
                            else      emit_cvtss2si_r64(b, X64_RAX, src_xmm, trunc);
                            emit_mov_r64_imm64(b, X64_RCX, 0x8000000000000000ULL);
                            emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_RCX);
                            jcold_main = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            if (is_d) {
                                emit_cvtsi2sd_r64(b, 2, X64_RAX);
                                emit_ucomisd(b, 2, src_xmm);
                            } else {
                                emit_cvtsi2ss_r64(b, 2, X64_RAX);
                                emit_ucomiss(b, 2, src_xmm);
                            }
                        }
                        /* Note: movsxd does NOT modify EFLAGS! ZF from ucomis{d,s} is still live! */
                        uint32_t je_exact = emit_jcc_rel32_placeholder(b, X64_CC_E);
                        emit_or_m32_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fcsr), (int8_t)RV_FP_FLAG_NX);
                        jit_emit_mark_fp_dirty(b);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, je_exact, b->pos);
                        }
                        uint32_t jmp_done = emit_jmp_rel32_placeholder(b);

                        /* Cold fallback: NaN, overflow, INT_MIN, or LU >= 2^63 */
                        if (JIT_LIKELY(!b->overflow)) {
                            if (rs2 == 3U) patch_rel32(b->buf, jcold_lu, b->pos);
                            else           patch_rel32(b->buf, jcold_main, b->pos);
                        }
                        uint8_t dirty_fpr = jit_current_dirty_fpr_mask(&jc);
                        if (dirty_fpr != 0U) {
                            jit_emit_flush_slots(&jc, 0U, dirty_fpr);
                        }
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        uint64_t fn_fp = 0ULL;
                        int64_t (*p_fp)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
                        memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
                        jit_emit_call_c_helper(&jc, fn_fp);
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rd));
                        }
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, jmp_done, b->pos);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        jc.fp_flags_so_far = true;
                        break;
                    }
                    case 0x50U: { /* FLE.S / FLT.S / FEQ.S */
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        jit_unbox_f32_to_xmm(b, 1, rs2);
                        if (f3 == 2U) { /* FEQ.S */
                            emit_ucomiss(b, 0, 1);
                            emit_setcc_r8(b, 0x94U, X64_RAX); /* sete al */
                            emit_setcc_r8(b, 0x9BU, X64_RDX); /* setnp dl */
                            emit_alu_r32_r32(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        } else if (f3 == 1U) { /* FLT.S: b > a */
                            emit_comiss(b, 1, 0);
                            emit_setcc_r8(b, 0x97U, X64_RAX); /* seta al */
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        } else { /* FLE.S: b >= a */
                            emit_comiss(b, 1, 0);
                            emit_setcc_r8(b, 0x93U, X64_RAX); /* setae al */
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        jc.fp_flags_so_far = true;
                        break;
                    }
                    case 0x51U: { /* FLE.D / FLT.D / FEQ.D */
                        int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                        int x2 = jit_get_fpr_xmm_read(&jc, rs2);
                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }
                        if (f3 == 2U) { /* FEQ.D */
                            emit_ucomisd(b, x1, x2);
                            emit_setcc_r8(b, 0x94U, X64_RAX);
                            emit_setcc_r8(b, 0x9BU, X64_RDX);
                            emit_alu_r32_r32(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        } else if (f3 == 1U) { /* FLT.D: b > a */
                            emit_comisd(b, x2, x1);
                            emit_setcc_r8(b, 0x97U, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        } else { /* FLE.D: b >= a */
                            emit_comisd(b, x2, x1);
                            emit_setcc_r8(b, 0x93U, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        jc.fp_flags_so_far = true;
                        break;
                    }
                    case 0x52U:
                    case 0x54U: { /* LA64 FCMP.cond.{D,S} $fcc[cd], fj, fk */
                        const bool is_s_cmp = (f7 == 0x54U);
                        uint32_t cd = rd & 7U;
                        uint32_t ccode = in->rs3;
                        int x1, x2;
                        if (is_s_cmp) {
                            jit_unbox_f32_to_xmm(b, 0, rs1);
                            jit_unbox_f32_to_xmm(b, 1, rs2);
                            x1 = 0; x2 = 1;
                        } else {
                            x1 = jit_get_fpr_xmm_read(&jc, rs1);
                            x2 = jit_get_fpr_xmm_read(&jc, rs2);
                            if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                            if (x2 < 0) { emit_movq_xmm_m64(b, 1, X64_RBX, rv_freg_off(rs2)); x2 = 1; }
                        }
                        if (ccode == 0x0U) {
                            emit_xor_r32_r32(b, X64_RAX, X64_RAX);
                        } else if (ccode == 0x1U || ccode == 0x3U) {
                            if (is_s_cmp) emit_ucomiss(b, x2, x1);
                            else          emit_ucomisd(b, x2, x1);
                            emit_setcc_r8(b, (ccode == 0x1U) ? 0x97U : 0x93U, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        } else if (ccode == 0x2U) {
                            if (is_s_cmp) emit_ucomiss(b, x1, x2);
                            else          emit_ucomisd(b, x1, x2);
                            emit_setcc_r8(b, 0x94U, X64_RAX);
                            emit_setcc_r8(b, 0x9BU, X64_RDX);
                            emit_alu_r32_r32(b, 0x23U, X64_RAX, X64_RDX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        } else if (ccode == 0xCU) {
                            if (is_s_cmp) emit_ucomiss(b, x1, x2);
                            else          emit_ucomisd(b, x1, x2);
                            emit_setcc_r8(b, 0x95U, X64_RAX);
                            emit_setcc_r8(b, 0x9AU, X64_RDX);
                            emit_alu_r32_r32(b, 0x0BU, X64_RAX, X64_RDX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        } else {
                            uint8_t sop = (ccode == 0x4U) ? 0x9AU :
                                          (ccode == 0x5U) ? 0x92U :
                                          (ccode == 0x6U) ? 0x94U :
                                          (ccode == 0x7U) ? 0x96U :
                                          (ccode == 0x8U) ? 0x95U : 0x9BU;
                            if (is_s_cmp) emit_ucomiss(b, x1, x2);
                            else          emit_ucomisd(b, x1, x2);
                            emit_setcc_r8(b, sop, X64_RAX);
                            emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        }
                        emit_movzx_r32_m8(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)(~(1U << cd) & 0xFFU));
                        if (cd != 0U) emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, (uint8_t)cd);
                        emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_RAX);
                        emit_mov_m8_r8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc), X64_RCX);
                        break;
                    }
                    case 0x56U: { /* LA64 FFINT.{D,S}.{W,L} & FTINTRZ.{W,L}.{D,S} */
                        uint32_t sub = in->rs3;
                        if (sub == 0U || sub == 1U) { /* FFINT.D.W / FFINT.D.L (100% branch-free SSE2!) */
                            if (sub == 0U) {
                                emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                            } else {
                                int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                                if (x1 >= 0) emit_movq_r64_xmm(b, X64_RAX, x1);
                                else         emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                            }
                            int xd = jit_get_fpr_xmm_write(&jc, rd);
                            int dst_xmm = (xd >= 0) ? xd : 0;
                            if (sub == 0U) emit_cvtsi2sd_r32(b, dst_xmm, X64_RAX);
                            else           emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                            if (xd < 0) emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                            jit_note_fp_write(&jc);
                            break;
                        }
                        if (sub == 2U || sub == 3U) { /* FTINTRZ.W.D / FTINTRZ.L.D (inline SSE2 + overflow cold guard) */
                            int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                            if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                            uint32_t jcold;
                            if (sub == 2U) {
                                emit_cvtsd2si_r32(b, X64_RAX, x1, true);
                                emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RAX, (int32_t)0x80000000U);
                                jcold = emit_jcc_rel32_placeholder(b, X64_CC_E);
                                emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                            } else {
                                emit_cvtsd2si_r64(b, X64_RAX, x1, true);
                                emit_mov_r64_imm64(b, X64_RCX, 0x8000000000000000ULL);
                                emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_RCX);
                                jcold = emit_jcc_rel32_placeholder(b, X64_CC_E);
                                int xd = jit_get_fpr_xmm_write(&jc, rd);
                                if (xd >= 0) emit_movq_xmm_r64(b, xd, X64_RAX);
                                else         emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                            }
                            uint32_t jdone = emit_jmp_rel32_placeholder(b);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jcold, b->pos);
                            uint8_t dirty_fpr = jit_current_dirty_fpr_mask(&jc);
                            if (dirty_fpr != 0U) jit_emit_flush_slots(&jc, 0U, dirty_fpr);
                            emit_mov_r32_imm32(b, X64_RAX, insn);
                            uint64_t fn_fc = 0ULL;
                            int64_t (*p_fc)(aerovm_cpu_t *, uint64_t) = aerovm_la64_jit_helper_fp_conv;
                            memcpy(&fn_fc, &p_fc, sizeof(fn_fc));
                            jit_emit_call_c_helper(&jc, fn_fc);
                            if (sub == 3U && jc.fpr_to_slot[rd] >= 0) {
                                emit_movq_xmm_m64(b, k_fpr_slot_xmms[jc.fpr_to_slot[rd]], X64_RBX, rv_freg_off(rd));
                            }
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jdone, b->pos);
                            jit_note_fp_write(&jc);
                            break;
                        }
                        /* Sub-ops 4..7 (FFINT.S.* / FTINTRZ.*.S): inline helper without ending TB */
                        uint8_t dirty_fpr = jit_current_dirty_fpr_mask(&jc);
                        if (dirty_fpr != 0U) jit_emit_flush_slots(&jc, 0U, dirty_fpr);
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        uint64_t fn_fc = 0ULL;
                        int64_t (*p_fc)(aerovm_cpu_t *, uint64_t) = aerovm_la64_jit_helper_fp_conv;
                        memcpy(&fn_fc, &p_fc, sizeof(fn_fc));
                        jit_emit_call_c_helper(&jc, fn_fc);
                        if (sub == 7U) {
                            int xd = jit_get_fpr_xmm_write(&jc, rd);
                            if (xd >= 0) emit_movq_xmm_m64(b, xd, X64_RBX, rv_freg_off(rd));
                        }
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x20U: { /* FCVT.S.D */
                        int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                        if (x1 < 0) { emit_movq_xmm_m64(b, 0, X64_RBX, rv_freg_off(rs1)); x1 = 0; }
                        emit_cvtsd2ss(b, 0, x1);
                        jit_canon_box_store_f32(b, rd, 0);
                        jc.fp_flags_so_far = true;
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x21U: { /* FCVT.D.S */
                        jit_unbox_f32_to_xmm(b, 0, rs1);
                        int xd = jit_get_fpr_xmm_write(&jc, rd);
                        int dst_xmm = (xd >= 0) ? xd : 0;
                        emit_cvtss2sd(b, dst_xmm, 0);
                        jit_canon_nan_d(b, dst_xmm);
                        if (xd < 0) {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jc.fp_flags_so_far = true;
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x68U: { /* FCVT.S.{W,WU,L,LU} */
                        if (rs2 == 0U) {
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            emit_cvtsi2ss_r32(b, 0, X64_RAX);
                        } else if (rs2 == 1U) {
                            jit_load_gpr32(&jc, X64_RAX, rs1); /* zero-extended 32->64 in RAX */
                            emit_cvtsi2ss_r64(b, 0, X64_RAX);
                        } else if (rs2 == 2U) {
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            emit_cvtsi2ss_r64(b, 0, X64_RAX);
                        } else { /* LU: unsigned 64-bit -> float (exact IEEE-754 RNE) */
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            emit_test_r64_r64(b, X64_RAX, X64_RAX);
                            uint32_t js_big = emit_jcc_rel32_placeholder(b, X64_CC_S);
                            emit_cvtsi2ss_r64(b, 0, X64_RAX);
                            uint32_t jmp_done = emit_jmp_rel32_placeholder(b);
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, js_big, b->pos);
                            }
                            emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                            emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 1U);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 1);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            emit_cvtsi2ss_r64(b, 0, X64_RAX);
                            emit_sse_ss(b, 0x58U, 0, 0); /* addss xmm0, xmm0 */
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, jmp_done, b->pos);
                            }
                        }
                        emit_movd_r32_xmm(b, X64_RAX, 0);
                        emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x69U: { /* FCVT.D.{W,WU,L,LU} */
                        int xd = jit_get_fpr_xmm_write(&jc, rd);
                        int dst_xmm = (xd >= 0) ? xd : 0;
                        if (rs2 == 0U) {
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            emit_cvtsi2sd_r32(b, dst_xmm, X64_RAX);
                        } else if (rs2 == 1U) {
                            jit_load_gpr32(&jc, X64_RAX, rs1); /* zero-extended 32->64 in RAX */
                            emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                        } else if (rs2 == 2U) {
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                        } else { /* LU: unsigned 64-bit -> double (exact IEEE-754 RNE) */
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            emit_test_r64_r64(b, X64_RAX, X64_RAX);
                            uint32_t js_big = emit_jcc_rel32_placeholder(b, X64_CC_S);
                            emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                            uint32_t jmp_done = emit_jmp_rel32_placeholder(b);
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, js_big, b->pos);
                            }
                            emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                            emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 1U);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 1);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                            emit_cvtsi2sd_r64(b, dst_xmm, X64_RAX);
                            emit_sse_sd(b, 0x58U, dst_xmm, dst_xmm); /* addsd dst, dst */
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, jmp_done, b->pos);
                            }
                        }
                        if (xd < 0) {
                            emit_movq_m64_xmm(b, X64_RBX, rv_freg_off(rd), dst_xmm);
                        }
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x70U: { /* FMV.X.W (sign-extend low 32 bits) */
                        if (rd != 0U) {
                            int hd = jit_get_gpr_hreg_write(&jc, rd);
                            if (hd >= 0) {
                                emit_movsxd_r64_m32(b, hd, X64_RBX, rv_freg_off(rs1));
                            } else {
                                emit_movsxd_r64_m32(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                                emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                            }
                        }
                        break;
                    }
                    case 0x71U: { /* FMV.X.D */
                        if (rd != 0U) {
                            int x1 = jit_get_fpr_xmm_read(&jc, rs1);
                            int hd = jit_get_gpr_hreg_write(&jc, rd);
                            if (x1 >= 0 && hd >= 0) {
                                emit_movq_r64_xmm(b, hd, x1);
                            } else if (x1 >= 0) {
                                emit_movq_m64_xmm(b, X64_RBX, rv_reg_off(rd), x1);
                            } else if (hd >= 0) {
                                emit_mov_r64_m64(b, hd, X64_RBX, rv_freg_off(rs1));
                            } else {
                                emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_freg_off(rs1));
                                emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                            }
                        }
                        break;
                    }
                    case 0x78U: { /* FMV.W.X / LA64 MOVGR2FR.W */
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        if (JIT_LIKELY((jc.tb_flags & TB_FLAG_LA64) == 0U)) {
                            emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        }
                        emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        jit_note_fp_write(&jc);
                        break;
                    }
                    case 0x79U: { /* FMV.D.X */
                        int h1 = (jc.const_kind[rs1] != CONST_NONE) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                        int xd = jit_get_fpr_xmm_write(&jc, rd);
                        if (h1 >= 0 && xd >= 0) {
                            emit_movq_xmm_r64(b, xd, h1);
                        } else if (h1 >= 0) {
                            emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), h1);
                        } else {
                            jit_load_gpr64(&jc, X64_RAX, rs1);
                            if (xd >= 0) emit_movq_xmm_r64(b, xd, X64_RAX);
                            else         emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
                        }
                        jit_note_fp_write(&jc);
                        break;
                    }
                    default:
                        break;
                }
                break;
            }

            case 0x73U: { /* Inline CSRs, SFENCE.VMA, SRET, U-mode ECALL, and LA64 PLV0 direct CSRs */
                if (JIT_UNLIKELY(in->jal_link_off >= 0x8000U)) {
                    if (in->jal_link_off == 0x8000U) { /* LA64 PLV0 CSRRD rd, ESTAT (inline HWI0 + IPI sync!) */
                        jit_inval_zf(&jc);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat));
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, ~(int32_t)LA64_ESTAT_IS_HWI0);
                        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                        emit_test_r32_imm32(b, X64_RCX, (uint32_t)(RV_MIP_MEIP | RV_MIP_SEIP));
                        uint32_t jz_hwi = emit_jcc_rel32_placeholder(b, X64_CC_E);
                        emit_alu_r64_imm(b, ALU_EXT_OR, X64_RAX, (int32_t)LA64_ESTAT_IS_HWI0);
                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_hwi, b->pos);
                        emit_mov_r32_m32(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.ipi_status));
                        emit_alu_r32_m32(b, 0x85U, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.ipi_enable));
                        uint32_t jz_ipi = emit_jcc_rel32_placeholder(b, X64_CC_E);
                        emit_alu_r64_imm(b, ALU_EXT_OR, X64_RAX, (int32_t)LA64_ESTAT_IS_IPI);
                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_ipi, b->pos);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat), X64_RAX);
                        if (rd != 0U) jit_store_gpr64(&jc, rd, X64_RAX);
                        break;
                    }
                    if (in->jal_link_off == 0x8003U) { /* LA64 MOVCF2GR rd, fcc[rs3] */
                        if (rd != 0U) {
                            jit_inval_zf(&jc);
                            emit_movzx_r32_m8(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                            if (in->rs3 != 0U) {
                                emit_shift_r32_imm(b, SH_EXT_SHR, X64_RAX, in->rs3);
                            }
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    if (in->jal_link_off == 0x8004U) { /* LA64 MOVGR2CF fcc[rs3], rs1 (branchless!) */
                        jit_inval_zf(&jc);
                        uint8_t cd = in->rs3 & 7U;
                        uint8_t clr_mask = (uint8_t)~(1U << cd);
                        jit_load_gpr64(&jc, X64_RAX, rs1);
                        emit_movzx_r32_m8(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)(uint32_t)clr_mask);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                        if (cd != 0U) {
                            emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, cd);
                        }
                        emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_RAX);
                        emit_mov_m8_r8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc), X64_RCX);
                        break;
                    }
                    if (in->jal_link_off == 0x8005U) { /* LA64 MOVFCSR2GR rd, fcsr[rs3] */
                        if (rd != 0U) {
                            jit_inval_zf(&jc);
                            emit_mov_r32_m32(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcsr0));
                            if (in->rs3 == 1U)      emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x1F);
                            else if (in->rs3 == 2U) emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x1F1F0000);
                            else if (in->rs3 == 3U) emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x300);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    if (in->jal_link_off == 0x8006U || in->jal_link_off == 0x8007U) { /* LA64 PLV0 CSRWR/CSRXCHG TICLR */
                        jit_inval_zf(&jc);
                        if (in->jal_link_off == 0x8006U) {
                            if (rd != 0U) {
                                jit_load_gpr64(&jc, X64_RAX, rd);
                                emit_test_r8_imm8(b, X64_RAX, 1U);
                                uint32_t jz_ti = emit_jcc_rel32_placeholder(b, X64_CC_E);
                                emit_alu_m64_imm(b, ALU_EXT_AND, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat), ~(int32_t)LA64_ESTAT_IS_TI);
                                if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_ti, b->pos);
                                jit_set_gpr_const(&jc, rd, 0ULL);
                            }
                        } else {
                            jit_load_gpr64(&jc, X64_RAX, in->rs2);
                            jit_load_gpr64(&jc, X64_RCX, rs1);
                            emit_alu_r32_r32(b, 0x23U, X64_RAX, X64_RCX);
                            emit_test_r8_imm8(b, X64_RAX, 1U);
                            uint32_t jz_ti = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            emit_alu_m64_imm(b, ALU_EXT_AND, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat), ~(int32_t)LA64_ESTAT_IS_TI);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_ti, b->pos);
                            if (rd != 0U) jit_set_gpr_const(&jc, rd, 0ULL);
                        }
                        break;
                    }
                    if (in->jal_link_off == 0x8001U) { /* LA64 SYSCALL -> inline PLV0 exception entry! */
                        jit_emit_full_exit_commit(&jc);
                        uint32_t j_sys_slow1 = 0U, j_sys_slow2 = 0U;
                        if (!jc.is_smp) {
                            emit_cmp_m8_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.in_tlbr), 0U);
                            j_sys_slow1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                            emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.eentry));
                            emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, -4);
                            j_sys_slow2 = emit_jcc_rel32_placeholder(b, X64_CC_E);

                            emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                            emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                            emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);

                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                            if (in->page_off != 0U) emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
                            emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4);
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.era), X64_RAX);
                            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.badi), (int32_t)insn);

                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.crmd));
                            emit_mov_r32_r32(b, X64_RDX, X64_RAX);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, 7);
                            emit_mov_r32_r32(b, X64_R8, X64_RAX);
                            emit_shift_r32_imm(b, SH_EXT_SHR, X64_R8, 6U);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 8);
                            emit_alu_r32_r32(b, 0x0BU, X64_RDX, X64_R8);
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.prmd), X64_RDX);
                            emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, ~0x207);
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.crmd), X64_RAX);
                            emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, privilege), 0U);

                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat));
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x1FFF);
                            emit_alu_r32_imm(b, ALU_EXT_OR, X64_RAX, (int32_t)(0x0BU << 16));
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat), X64_RAX);

                            /* Compute eentry + ((vs == 0) ? 0 : (0x0B << (vs + 2))) (note RCX holds eentry & ~3!) */
                            emit_mov_r64_r64(b, X64_R8, X64_RCX);
                            emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.ecfg));
                            emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 16U);
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 7);
                            uint32_t jz_vs0 = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            emit_alu_r32_imm(b, ALU_EXT_ADD, X64_RCX, 2);
                            emit_mov_r32_imm32(b, X64_RAX, 0x0BU);
                            emit_shift_r64_cl(b, SH_EXT_SHL, X64_RAX);
                            emit_alu_r64_r64(b, 0x03U, X64_R8, X64_RAX);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_vs0, b->pos);

                            emit_dec_m64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mcycle));
                            emit_dec_m64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, minstret));
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_R8);
                            emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                            emit_jmp_to(b, jit->exit_epilogue_off);

                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, j_sys_slow1, b->pos);
                                patch_rel32(b->buf, j_sys_slow2, b->pos);
                            }
                        }
                        if (jc.is_self_loop) emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)count);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        if (in->page_off != 0U) emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | 4U);
                        emit_mov_r64_r64(b, X64_RDX, X64_R12);
                        uint64_t fn_csr = 0ULL;
                        int64_t (*p_csr)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_csr;
                        memcpy(&fn_csr, &p_csr, sizeof(fn_csr));
                        jit_emit_call_c_helper(&jc, fn_csr);
                        emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                        break;
                    }
                    /* in->jal_link_off == 0x8002U: LA64 PLV0 ERTN -> inline non-TLBR exception return! */
                    jit_emit_full_exit_commit(&jc);
                    uint32_t j_ertn_tlbr = 0U;
                    if (!jc.is_smp) {
                        emit_cmp_m8_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.in_tlbr), 0U);
                        j_ertn_tlbr = emit_jcc_rel32_placeholder(b, X64_CC_NE);

                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_r64_m64(b, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.prmd));
                        emit_mov_r32_r32(b, X64_RCX, X64_RDX);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 3);
                        emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, privilege), X64_RCX);

                        emit_mov_r32_r32(b, X64_RCX, X64_RDX);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 7);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, 8);
                        emit_shift_r32_imm(b, SH_EXT_SHL, X64_RDX, 6U);
                        emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_RDX);

                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.crmd));
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, ~0x207);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.crmd), X64_RAX);

                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.llbctl));
                        emit_test_r8_imm8(b, X64_RAX, 4U);
                        uint32_t jz_klo = emit_jcc_rel32_placeholder(b, X64_CC_E);
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, ~4);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.llbctl), X64_RAX);
                        uint32_t jmp_res_done = emit_jmp_rel32_placeholder(b);
                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_klo, b->pos);
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jmp_res_done, b->pos);

                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.era));
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_check_irq), 1U);
                        emit_jmp_to(b, jit->exit_epilogue_off);

                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, j_ertn_tlbr, b->pos);
                    }
                    if (jc.is_self_loop) emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                    if (in->page_off != 0U) emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                    emit_mov_r32_imm32(b, X64_RAX, insn);
                    emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | 4U);
                    emit_mov_r64_r64(b, X64_RDX, X64_R12);
                    {
                        uint64_t fn_csr = 0ULL;
                        int64_t (*p_csr)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_csr;
                        memcpy(&fn_csr, &p_csr, sizeof(fn_csr));
                        jit_emit_call_c_helper(&jc, fn_csr);
                    }
                    emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }
                if (JIT_UNLIKELY(in->jal_link_off != 0U)) {
                    int32_t coff = (int32_t)offsetof(aerovm_cpu_t, la64) + (int32_t)(in->jal_link_off - 1U);
                    if (f3 == 2U) { /* LA64 PLV0 CSRRD */
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, coff);
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                    } else if (f3 == 1U || f3 == 6U) { /* LA64 PLV0 scratch / PRMD CSRWR */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, coff);
                        jit_load_gpr64(&jc, X64_RCX, rs1);
                        if (f3 == 6U) emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xF);
                        emit_mov_m64_r64(b, X64_RBX, coff, X64_RCX);
                        jit_inval_zf(&jc);
                        if (rd != 0U) jit_store_gpr64(&jc, rd, X64_RAX);
                    } else if (f3 == 5U) { /* LA64 PLV0 CSRXCHG CRMD (inline local_irq_save/restore!) */
                        jit_flush_const_pending(&jc);
                        jit_inval_zf(&jc);
                        jit_load_gpr64(&jc, X64_RCX, rs1);
                        jit_load_gpr64(&jc, X64_RDX, rs2);
                        uint16_t mode_stub = jit_alloc_slow_stub_ex(&jc, in->page_off, (uint16_t)i, true, false);
                        emit_mov_r64_r64(b, X64_R8, X64_RCX);
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_R8, -5); /* ~LA64_CRMD_IE (~4) */
                        jit_emit_jcc_slow(&jc, X64_CC_NE, mode_stub);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, coff);
                        emit_alu_r32_r32(b, 0x23U, X64_RDX, X64_RCX);
                        emit_not_r64(b, X64_RCX);
                        emit_mov_r64_r64(b, X64_R8, X64_RAX);
                        emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX);
                        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RDX);
                        emit_mov_m64_r64(b, X64_RBX, coff, X64_R8);
                        if (rd != 0U) jit_store_gpr64(&jc, rd, X64_RAX);
                        emit_test_r8_imm8(b, X64_R8, 4U);
                        uint32_t jz_no_ie = emit_jcc_rel32_placeholder(b, X64_CC_E);
                        uint16_t irq_stub = jit_alloc_slow_stub_ex(&jc, (uint16_t)(in->page_off + in->len),
                                                                   (uint16_t)(i + 1U), false, true);
                        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat));
                        emit_alu_r64_m64(b, 0x23U, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.ecfg));
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0x1FFF);
                        emit_alu_r64_m64(b, 0x0BU, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                        jit_emit_jcc_slow(&jc, X64_CC_NE, irq_stub);
                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_no_ie, b->pos);
                    } else { /* LA64 PLV0 scratch / PRMD CSRXCHG (rs1=mask, rs2=val) */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, coff);
                        jit_load_gpr64(&jc, X64_RCX, rs1);
                        jit_load_gpr64(&jc, X64_RDX, rs2);
                        emit_alu_r64_r64(b, 0x23U, X64_RDX, X64_RCX);
                        emit_not_r64(b, X64_RCX);
                        emit_mov_r64_r64(b, X64_R8, X64_RAX);
                        emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX);
                        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RDX);
                        if (f3 == 7U) emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0xF);
                        emit_mov_m64_r64(b, X64_RBX, coff, X64_R8);
                        jit_inval_zf(&jc);
                        if (rd != 0U) jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }
                if (f3 == 0U) {
                    if (insn == 0x00000073U) { /* Delegated U-mode ECALL (terminates TB; ZERO C fallback!) */
                        jit_emit_full_exit_commit(&jc);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                        /* sepc = cur_va_page + in->page_off */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        if (in->page_off != 0U) {
                            emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
                        }
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, sepc), X64_RAX);
                        emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, scause), (int32_t)RV_CAUSE_ECALL_U);
                        emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, stval), 0);
                        /* mstatus: SPIE = SIE, SIE = 0, SPP = 0 (since old priv == U) */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, (int32_t)RV_MSTATUS_SIE);
                        emit_shift_r32_imm(b, SH_EXT_SHL, X64_RDX, 4U); /* SIE (bit 1) -> SPIE (bit 5) */
                        emit_mov_r64_imm64(b, X64_RCX, ~(RV_MSTATUS_SIE | RV_MSTATUS_SPIE | RV_MSTATUS_SPP));
                        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), X64_RAX);
                        /* privilege = S (1) */
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, privilege), (uint32_t)RV_PRIV_S);
                        /* Exact STEP_TRAP parity: trap step counts toward steps/clint, NOT mcycle/minstret! */
                        emit_dec_m64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mcycle));
                        emit_dec_m64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, minstret));
                        /* pc = stvec & ~3ULL */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, stvec));
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                        break;
                    }
                    if (insn == 0x10200073U) { /* SRET (terminates TB) */
                        jit_emit_full_exit_commit(&jc);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                        emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 1); /* spp: 0=U, 1=S */
                        emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, privilege), X64_RCX);

                        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 4U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, 2); /* spie -> SIE bit 1 */

                        emit_mov_r64_imm64(b, X64_R8, ~(RV_MSTATUS_SIE | RV_MSTATUS_SPP | RV_MSTATUS_MPRV));
                        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_R8);
                        emit_alu_r64_imm(b, ALU_EXT_OR, X64_RAX, (int32_t)RV_MSTATUS_SPIE);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), X64_RAX);

                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, sepc));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_check_irq), 1U);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                        break;
                    }
                    if (insn == 0x30200073U) { /* MRET (terminates TB; inline!) */
                        jit_emit_full_exit_commit(&jc);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                        emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 11U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 3); /* mpp: 0=U, 1=S, 3=M */
                        emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, privilege), X64_RCX);

                        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 4U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, 8); /* mpie (bit 7) -> MIE (bit 3) */

                        emit_mov_r64_imm64(b, X64_R8, ~(RV_MSTATUS_MIE | RV_MSTATUS_MPP_MASK));
                        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_R8);
                        emit_alu_r64_imm(b, ALU_EXT_OR, X64_RAX, (int32_t)RV_MSTATUS_MPIE);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
                        /* if (mpp != RV_PRIV_M) next_mstatus &= ~RV_MSTATUS_MPRV */
                        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, RV_PRIV_M);
                        uint32_t je_keep_mprv = emit_jcc_rel32_placeholder(b, X64_CC_E);
                        emit_mov_r64_imm64(b, X64_R8, ~RV_MSTATUS_MPRV);
                        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_R8);
                        if (JIT_LIKELY(!b->overflow)) {
                            patch_rel32(b->buf, je_keep_mprv, b->pos);
                        }
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), X64_RAX);

                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mepc));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_check_irq), 1U);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                        break;
                    }
                    /* SFENCE.VMA rs1, rs2 (terminates TB; ZERO JIT cache flush!) */
                    int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                    jit_emit_full_exit_commit(&jc);
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    {
                        uint8_t sf_pending = (uint8_t)(((rs2 & 0x1FU) << 2) | (rs1 == 0U ? 1U : 2U));
                        if (rs1 != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_sfence_va), X64_RAX);
                        }
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_sfence_pending), sf_pending);
                    }
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                uint32_t csr = (insn >> 20) & 0xFFFU;
                bool is_pure_read = (f3 == 2U || f3 == 3U || f3 == 6U || f3 == 7U) && (rs1 == 0U);

                if (csr == RV_CSR_MHARTID) {
                    if (rd != 0U) jit_set_gpr_const(&jc, rd, (uint64_t)ctx->hart_id);
                    break;
                }
                if (csr == RV_CSR_TIME) {
                    if (rd != 0U) {
                        /* Flush pending step/CLINT accounting up to this instruction
                         * and read the live time without leaving the TB. */
                        int32_t r12_bias = jc.is_self_loop
                            ? ((int32_t)i - (int32_t)count) : (int32_t)i;
                        emit_mov_r64_r64(b, X64_RAX, X64_R12);
                        if (r12_bias != 0) {
                            emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, -r12_bias);
                        }
                        uint64_t fn_rdt = 0ULL;
                        uint64_t (*p_rdt)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_rdtime_at;
                        memcpy(&fn_rdt, &p_rdt, sizeof(fn_rdt));
                        if (jc.num_fpr_slots == 0 && !jc.fp_flags_so_far) {
                            jit_emit_call_c_helper_fast(&jc, fn_rdt);
                        } else {
                            jit_emit_call_c_helper(&jc, fn_rdt);
                        }
                        jit_inval_zf(&jc);
                        if (JIT_UNLIKELY((jc.tb_flags & TB_FLAG_LA64) != 0U)) {
                            emit_alu_r64_m64(b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.cntc));
                        }
                        jit_store_gpr64(&jc, rd, X64_RAX);
                        if (JIT_UNLIKELY(f3 == 4U && rs1 != 0U)) {
                            emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.tid));
                            jit_store_gpr64(&jc, rs1, X64_RCX);
                        }
                    }
                    break;
                }
                if (csr == RV_CSR_MCYCLE || csr == RV_CSR_MINSTRET || csr == RV_CSR_CYCLE || csr == RV_CSR_INSTRET) {
                    if (rd != 0U) {
                        int32_t ctr_off = (csr == RV_CSR_MCYCLE || csr == RV_CSR_CYCLE)
                            ? (int32_t)offsetof(aerovm_cpu_t, mcycle)
                            : (int32_t)offsetof(aerovm_cpu_t, minstret);
                        int32_t r12_bias = jc.is_self_loop ? ((int32_t)i - (int32_t)count) : (int32_t)i;
                        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_clint_live));
                        emit_mov_r64_m64(b, X64_RAX, X64_RCX, (int32_t)offsetof(rv64_clint_live_t, jit_budget_base));
                        emit_alu_r64_r64(b, 0x2BU, X64_RAX, X64_R12);
                        if (r12_bias != 0) {
                            emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, r12_bias);
                        }
                        emit_alu_r64_m64(b, 0x03U, X64_RAX, X64_RBX, ctr_off);
                        jit_inval_zf(&jc);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }
                if (csr == RV_CSR_SIP) {
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                        emit_alu_r64_m64(b, 0x23U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mideleg));
                        jit_inval_zf(&jc);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }
                if (csr == RV_CSR_MSTATUS) {
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }

                /* FP CSRs: fflags (0x001), frm (0x002), fcsr (0x003) */
                if (csr == RV_CSR_FFLAGS || csr == RV_CSR_FRM || csr == RV_CSR_FCSR) {
                    if (is_pure_read) {
                        if (rd != 0U) {
                            emit_mov_r32_m32(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fcsr));
                            if (csr == RV_CSR_FFLAGS) {
                                emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x1F);
                            } else if (csr == RV_CSR_FRM) {
                                emit_shift_r32_imm(b, SH_EXT_SHR, X64_RAX, 5U);
                                emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x7);
                            } else {
                                emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0xFF);
                            }
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    if (csr == RV_CSR_FFLAGS) {
                        /* FFLAGS write: inline without terminating TB! */
                        if (f3 >= 5U) emit_mov_r32_imm32(b, X64_RCX, rs1);
                        else          jit_load_gpr32(&jc, X64_RCX, rs1);
                        emit_mov_r32_m32(b, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fcsr));
                        emit_mov_r32_r32(b, X64_RAX, X64_RDX);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x1F); /* RAX = old fflags */
                        if (f3 == 2U || f3 == 6U) {
                            emit_alu_r32_r32(b, 0x0BU, X64_RCX, X64_RAX);
                        } else if (f3 == 3U || f3 == 7U) {
                            emit_not_r32(b, X64_RCX);
                            emit_alu_r32_r32(b, 0x23U, X64_RCX, X64_RAX);
                        }
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0x1F);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, ~0x1F);
                        emit_alu_r32_r32(b, 0x0BU, X64_RDX, X64_RCX);
                        emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fcsr), X64_RDX);
                        jit_emit_mark_fp_dirty(b);
                        jit_inval_zf(&jc);
                        if (rd != 0U) {
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    /* FRM / FCSR write (terminates TB to refresh TB_FLAG_FRM_RNE) */
                    int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                    jit_emit_full_exit_commit(&jc);
                    if (f3 >= 5U)      emit_mov_r32_imm32(b, X64_R8, rs1);
                    else if (rs1 == 0U) emit_xor_r32_r32(b, X64_R8, X64_R8);
                    else               emit_mov_r32_m32(b, X64_R8, X64_RBX, rv_reg_off(rs1));
                    emit_mov_r32_m32(b, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fcsr));
                    emit_mov_r32_r32(b, X64_RAX, X64_RDX);
                    if (csr == RV_CSR_FRM) {
                        emit_shift_r32_imm(b, SH_EXT_SHR, X64_RAX, 5U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x7); /* RAX = old frm */
                        if (f3 == 2U || f3 == 6U) {
                            emit_alu_r32_r32(b, 0x0BU, X64_R8, X64_RAX);
                        } else if (f3 == 3U || f3 == 7U) {
                            emit_not_r32(b, X64_R8);
                            emit_alu_r32_r32(b, 0x23U, X64_R8, X64_RAX);
                        }
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0x7);
                        emit_shift_r32_imm(b, SH_EXT_SHL, X64_R8, 5U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, 0x1F);
                        emit_alu_r32_r32(b, 0x0BU, X64_RDX, X64_R8);
                    } else {
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0xFF); /* RAX = old fcsr */
                        if (f3 == 2U || f3 == 6U) {
                            emit_alu_r32_r32(b, 0x0BU, X64_R8, X64_RAX);
                        } else if (f3 == 3U || f3 == 7U) {
                            emit_not_r32(b, X64_R8);
                            emit_alu_r32_r32(b, 0x23U, X64_R8, X64_RAX);
                        }
                        emit_mov_r32_r32(b, X64_RDX, X64_R8);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, 0xFF);
                    }
                    emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, fcsr), X64_RDX);
                    jit_emit_mark_fp_dirty(b);
                    if (rd != 0U) {
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                /* SATP (0x180): inline pure read & inline write (ZERO C fallback, ZERO JIT/L1 flush!) */
                if (csr == RV_CSR_SATP) {
                    if (is_pure_read) {
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, satp));
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                    jit_emit_full_exit_commit(&jc);
                    if (f3 >= 5U)       emit_mov_r32_imm32(b, X64_R8, rs1);
                    else if (rs1 == 0U) emit_xor_r32_r32(b, X64_R8, X64_R8);
                    else                emit_mov_r64_m64(b, X64_R8, X64_RBX, rv_reg_off(rs1));
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, satp)); /* old satp */
                    if (f3 == 2U || f3 == 6U) {
                        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RAX);
                    } else if (f3 == 3U || f3 == 7U) {
                        emit_not_r64(b, X64_R8);
                        emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RAX);
                    }
                    /* Exact csr_set_satp: accept mode 0 (BARE) or 8 (SV39, preserving
                     * the 16-bit ASID field), ignore unsupported modes. */
                    emit_mov_r64_r64(b, X64_RCX, X64_R8);
                    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 60U);
                    emit_test_r32_r32(b, X64_RCX, X64_RCX);
                    uint32_t jz_bare = emit_jcc_rel32_placeholder(b, X64_CC_E);
                    emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, RV_SATP_MODE_SV39);
                    uint32_t jne_keep = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                    emit_mov_r64_imm64(b, X64_RDX, RV_PPN_MASK | RV_SATP_ASID_MASK);
                    emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RDX);
                    emit_mov_r64_imm64(b, X64_RCX, ((uint64_t)RV_SATP_MODE_SV39) << 60);
                    emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RCX);
                    uint32_t jmp_store = emit_jmp_rel32_placeholder(b);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jz_bare, b->pos);
                    }
                    emit_mov_r64_imm64(b, X64_RDX, RV_PPN_MASK);
                    emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RDX);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jmp_store, b->pos);
                    }
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, satp), X64_R8);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jne_keep, b->pos);
                    }
                    if (rd != 0U) {
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_satp_changed), 1U);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                if (csr == RV_CSR_SIE) {
                    if (is_pure_read) {
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mie));
                            emit_alu_r64_m64(b, 0x23U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mideleg));
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    /* SIE write (terminates TB to recheck pending IRQs & re-clamp CLINT) */
                    int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                    jit_emit_full_exit_commit(&jc);
                    if (f3 >= 5U) {
                        emit_mov_r32_imm32(b, X64_R8, rs1);
                    } else if (rs1 == 0U) {
                        emit_xor_r32_r32(b, X64_R8, X64_R8);
                    } else {
                        emit_mov_r64_m64(b, X64_R8, X64_RBX, rv_reg_off(rs1));
                    }
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mie));
                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mideleg));
                    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
                    emit_alu_r64_r64(b, 0x23U, X64_RDX, X64_RCX); /* RDX = old_sie */
                    if (f3 == 2U || f3 == 6U) {
                        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RDX);
                    } else if (f3 == 3U || f3 == 7U) {
                        emit_not_r64(b, X64_R8);
                        emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RDX);
                    }
                    emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX); /* new_sie & deleg */
                    emit_not_r64(b, X64_RCX);
                    emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX); /* old_mie & ~deleg */
                    emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_R8);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mie), X64_RAX);
                    if (rd != 0U) {
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RDX);
                    }
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_check_irq), 2U);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                if (csr == RV_CSR_SSTATUS) {
                    if (is_pure_read) {
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                            emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    if (f3 == 7U) { /* CSRRCI sstatus, zimm (clears SIE inline — never ends TB!) */
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                            emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        if ((rs1 & 2U) != 0U) {
                            emit_alu_m64_imm(b, ALU_EXT_AND, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), -3);
                            jit_inval_zf(&jc);
                        }
                        break;
                    }
                    if (f3 == 6U) { /* CSRRSI sstatus, zimm (sets SIE inline + cold IRQ check!) */
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                            emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        if ((rs1 & 2U) != 0U) {
                            emit_alu_m64_imm(b, ALU_EXT_OR, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), 2);
                            jit_flush_const_pending(&jc);
                            jit_inval_zf(&jc);
                            uint16_t irq_stub = jit_alloc_slow_stub_ex(&jc, (uint16_t)(in->page_off + in->len),
                                                                       (uint16_t)(i + 1U), false, true);
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                            emit_alu_r64_m64(b, 0x85U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mie));
                            jit_emit_jcc_slow(&jc, X64_CC_NE, irq_stub);
                        }
                        break;
                    }
                    /* CSRRW / CSRRS (rs1!=0) / CSRRC (rs1!=0) / CSRRWI on sstatus (terminates TB) */
                    int64_t next_delta = (int64_t)in->page_off + (int64_t)in->len;
                    jit_emit_full_exit_commit(&jc);
                    if (f3 == 5U) {
                        emit_mov_r32_imm32(b, X64_R8, rs1);
                    } else if (rs1 == 0U) {
                        emit_xor_r32_r32(b, X64_R8, X64_R8);
                    } else {
                        emit_mov_r64_m64(b, X64_R8, X64_RBX, rv_reg_off(rs1));
                    }
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                    emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
                    emit_alu_r64_r64(b, 0x23U, X64_RDX, X64_RCX); /* RDX = old_sstatus */
                    if (f3 == 2U) {
                        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RDX);
                    } else if (f3 == 3U) {
                        emit_not_r64(b, X64_R8);
                        emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RDX);
                    }
                    emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_WRITE_MASK);
                    emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX);
                    emit_mov_r64_imm64(b, X64_RCX, ~(RV_SSTATUS_WRITE_MASK | RV_MSTATUS_SD));
                    emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                    emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_R8);
                    /* Exact SD parity: set SD iff FS == DIRTY (0x6000) || VS == DIRTY (0x600) */
                    emit_mov_r32_r32(b, X64_RCX, X64_RAX);
                    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)RV_MSTATUS_FS_MASK);
                    emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, (int32_t)RV_MSTATUS_FS_DIRTY);
                    uint32_t je_set_sd = emit_jcc_rel32_placeholder(b, X64_CC_E);
                    emit_mov_r32_r32(b, X64_RCX, X64_RAX);
                    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)RV_MSTATUS_VS_MASK);
                    emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, (int32_t)RV_MSTATUS_VS_DIRTY);
                    uint32_t jne_no_sd = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, je_set_sd, b->pos);
                    }
                    emit_mov_r64_imm64(b, X64_RCX, RV_MSTATUS_SD);
                    emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jne_no_sd, b->pos);
                    }
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), X64_RAX);
                    if (rd != 0U) {
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RDX);
                    }
                    /* Fast path: if SUM/MXR/FP_ON/VS_ON unchanged and no pending IRQ, stay inside x86_64! */
                    uint32_t exp_sum_mxr = (jc.sum ? (uint32_t)RV_MSTATUS_SUM : 0U) |
                                           (jc.mxr ? (uint32_t)RV_MSTATUS_MXR : 0U);
                    emit_mov_r32_r32(b, X64_RCX, X64_RAX);
                    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)(RV_MSTATUS_SUM | RV_MSTATUS_MXR));
                    emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, (int32_t)exp_sum_mxr);
                    uint32_t ss_slow1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                    emit_test_r32_imm32(b, X64_RAX, (uint32_t)RV_MSTATUS_FS_MASK);
                    uint32_t ss_slow2 = emit_jcc_rel32_placeholder(b, jc.fp_on ? X64_CC_E : X64_CC_NE);
                    emit_test_r32_imm32(b, X64_RAX, (uint32_t)RV_MSTATUS_VS_MASK);
                    uint32_t ss_slow2b = emit_jcc_rel32_placeholder(b, jc.vs_on ? X64_CC_E : X64_CC_NE);
                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                    emit_alu_r64_m64(b, 0x85U, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mie));
                    uint32_t ss_slow3 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

                    jit_emit_chainable_exit_delta(&jc, next_delta, true);

                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, ss_slow1, b->pos);
                        patch_rel32(b->buf, ss_slow2, b->pos);
                        patch_rel32(b->buf, ss_slow2b, b->pos);
                        patch_rel32(b->buf, ss_slow3, b->pos);
                    }
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)next_delta);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_check_irq), 1U);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                /* Simple inline CSRs: sscratch, mscratch, sepc, scause, stval, stvec */
                int32_t off = -1;
                int32_t write_and_mask = 0; /* 0 = no mask, -2 = ~1ULL (sepc), -3 = ~2ULL (stvec) */
                if (csr == RV_CSR_SSCRATCH)      { off = (int32_t)offsetof(aerovm_cpu_t, sscratch); }
                else if (csr == RV_CSR_MSCRATCH) { off = (int32_t)offsetof(aerovm_cpu_t, mscratch); }
                else if (csr == RV_CSR_SEPC)     { off = (int32_t)offsetof(aerovm_cpu_t, sepc);   write_and_mask = -2; }
                else if (csr == RV_CSR_SCAUSE)   { off = (int32_t)offsetof(aerovm_cpu_t, scause); }
                else if (csr == RV_CSR_STVAL)    { off = (int32_t)offsetof(aerovm_cpu_t, stval); }
                else if (csr == RV_CSR_STVEC)    { off = (int32_t)offsetof(aerovm_cpu_t, stvec);  write_and_mask = -3; }

                if (is_pure_read) {
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, off);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }

                if (f3 >= 5U) {
                    emit_mov_r32_imm32(b, X64_RCX, rs1);
                } else {
                    jit_load_gpr64(&jc, X64_RCX, rs1);
                }
                if (rd != 0U || f3 == 2U || f3 == 3U || f3 == 6U || f3 == 7U) {
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, off);
                }
                if (f3 == 2U || f3 == 6U) {
                    emit_alu_r64_r64(b, 0x0BU, X64_RCX, X64_RAX);
                    jit_inval_zf(&jc);
                } else if (f3 == 3U || f3 == 7U) {
                    emit_not_r64(b, X64_RCX);
                    emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RAX);
                    jit_inval_zf(&jc);
                }
                if (write_and_mask != 0) {
                    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, write_and_mask);
                    jit_inval_zf(&jc);
                }
                emit_mov_m64_r64(b, X64_RBX, off, X64_RCX);
                if (rd != 0U) {
                    jit_store_gpr64(&jc, rd, X64_RAX);
                }
                break;
            }

            case 0x6FU: { /* JAL (either trace-inlined or TB terminator; 100% VA-independent!) */
                if (in->is_inlined_jal) {
                    if (rd != 0U) {
                        jit_set_gpr_pcrel(&jc, rd, (int32_t)in->jal_link_off);
                    }
                    break;
                }
                int64_t target_delta = (int64_t)in->page_off + jit_jal_imm_in(in);
                int32_t link_off     = (int32_t)in->page_off + (int32_t)in->len;
                if (rd != 0U) {
                    jit_set_gpr_pcrel(&jc, rd, link_off);
                }
                if (jc.is_self_loop && target_delta == (int64_t)jc.tb_start_page_off) {
                    jit_emit_self_loop_backedge(&jc);
                } else {
                    jit_emit_full_exit_commit(&jc);
                    jit_emit_chainable_exit_delta(&jc, target_delta, !jc.is_self_loop);
                }
                break;
            }

            case 0x63U: { /* BRANCH (mid-TB traced fall-through OR terminal TB exit!) */
                int64_t taken_delta = (int64_t)in->page_off + jit_br_imm_in(in);
                int64_t fall_delta  = (int64_t)in->page_off + (int64_t)in->len;
                bool is_fcc_br = JIT_UNLIKELY(f3 == 2U || f3 == 3U);

                if (!is_fcc_br) {
                    jit_ensure_not_pcrel(&jc, rs1);
                    jit_ensure_not_pcrel(&jc, rs2);
                }

                if (i + 1U < count) {
                    /* Mid-TB forward conditional branch: flush pending consts (preserves ZF!),
                     * emit out-of-line cold taken exit, and fall straight through to insns[i+1]! */
                    jit_flush_const_pending(&jc);
                    if (!is_fcc_br && jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                        if (!eval_branch_const(f3, jc.const_val[rs1], jc.const_val[rs2])) {
                            break; /* provably not-taken: 0 instructions! */
                        }
                        if (jc.num_mid_br_stubs >= X64_MAX_MID_BR_STUBS) {
                            b->overflow = true;
                            break;
                        }
                        x64_mid_br_stub_t *mbr = &jc.mid_br_stubs[jc.num_mid_br_stubs++];
                        mbr->patch_off = emit_jmp_rel32_placeholder(b);
                        mbr->taken_delta = taken_delta;
                        mbr->retired = (uint16_t)(i + 1U);
                        mbr->dirty_gpr_mask = jit_current_dirty_gpr_mask(&jc);
                        mbr->dirty_fpr_mask = jit_current_dirty_fpr_mask(&jc);
                        mbr->fp_dirty_before = jc.fp_dirty_so_far && !jc.fp_dirty_inline;
                        mbr->fp_flags_before = jc.fp_flags_so_far;
                        break;
                    }
                    bool zf_ok = (!is_fcc_br && (f3 == 0U || f3 == 1U) && jc.zf_reg > 0 &&
                                  ((rs1 == (uint32_t)jc.zf_reg && rs2 == 0U) ||
                                   (rs2 == (uint32_t)jc.zf_reg && rs1 == 0U)));
                    if (is_fcc_br) {
                        emit_movzx_r32_m8(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                        emit_test_r8_imm8(b, X64_RAX, (uint8_t)(1U << (in->rs3 & 7U)));
                        jit_inval_zf(&jc);
                    } else if (!zf_ok) {
                        int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                        int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                        if (jit_is_abs_const(&jc, rs2) && fit_i32(jc.const_val[rs2])) {
                            int32_t imm = (int32_t)(int64_t)jc.const_val[rs2];
                            if (h1 >= 0) {
                                if (imm == 0) emit_test_r64_r64(b, h1, h1);
                                else          emit_alu_r64_imm(b, ALU_EXT_CMP, h1, imm);
                            } else {
                                emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, rv_reg_off(rs1), imm);
                            }
                        } else if (h1 >= 0 && h2 >= 0) {
                            emit_alu_r64_r64(b, 0x3BU, h1, h2);
                        } else {
                            int lhs = (h1 >= 0) ? h1 : X64_RAX;
                            if (h1 < 0) jit_load_gpr64(&jc, X64_RAX, rs1);
                            if (h2 >= 0) {
                                emit_alu_r64_r64(b, 0x3BU, lhs, h2);
                            } else if (!jit_is_abs_const(&jc, rs2)) {
                                emit_alu_r64_m64(b, 0x3BU, lhs, X64_RBX, rv_reg_off(rs2));
                            } else {
                                emit_mov_r64_imm64(b, X64_RCX, jc.const_val[rs2]);
                                emit_alu_r64_r64(b, 0x3BU, lhs, X64_RCX);
                            }
                        }
                        jit_inval_zf(&jc);
                    }
                    if (jc.num_mid_br_stubs >= X64_MAX_MID_BR_STUBS) {
                        b->overflow = true;
                        break;
                    }
                    x64_mid_br_stub_t *mbr = &jc.mid_br_stubs[jc.num_mid_br_stubs++];
                    mbr->patch_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, false));
                    mbr->taken_delta = taken_delta;
                    mbr->retired = (uint16_t)(i + 1U);
                    mbr->dirty_gpr_mask = jit_current_dirty_gpr_mask(&jc);
                    mbr->dirty_fpr_mask = jit_current_dirty_fpr_mask(&jc);
                    mbr->fp_dirty_before = jc.fp_dirty_so_far && !jc.fp_dirty_inline;
                    mbr->fp_flags_before = jc.fp_flags_so_far;
                    break;
                }

                /* Compile-time constant branch folding */
                if (!is_fcc_br && jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                    bool taken = eval_branch_const(f3, jc.const_val[rs1], jc.const_val[rs2]);
                    int64_t dst_delta = taken ? taken_delta : fall_delta;
                    if (jc.is_self_loop && dst_delta == (int64_t)jc.tb_start_page_off) {
                        jit_emit_self_loop_backedge(&jc);
                    } else {
                        jit_emit_full_exit_commit(&jc);
                        jit_emit_chainable_exit_delta(&jc, dst_delta, !jc.is_self_loop);
                    }
                    break;
                }

                /* Degenerate self-loop where both targets == start_pc */
                if (jc.is_self_loop &&
                    taken_delta == (int64_t)jc.tb_start_page_off &&
                    fall_delta == (int64_t)jc.tb_start_page_off) {
                    jit_emit_self_loop_backedge(&jc);
                    break;
                }

                /* Compare-and-Branch Macro-Fusion: reuse live ZF if testing zf_reg against x0! */
                bool is_hot_self_loop_br = (jc.is_self_loop && taken_delta == (int64_t)jc.tb_start_page_off);
                bool need_fs_dirty = jc.fp_dirty_so_far && !jc.fp_dirty_inline;
                bool need_fp_commit = !is_hot_self_loop_br && (jc.fp_flags_so_far || need_fs_dirty);

                bool zf_fused = (!is_fcc_br && !need_fp_commit && (f3 == 0U || f3 == 1U) && jc.zf_reg > 0 &&
                                 ((rs1 == (uint32_t)jc.zf_reg && rs2 == 0U) ||
                                  (rs2 == (uint32_t)jc.zf_reg && rs1 == 0U)));

                if (need_fp_commit) {
                    /* Hoist FP harvest/dirty ONCE before branch compare (never duplicated on both arms!) */
                    if (jc.fp_flags_so_far) {
                        jit_emit_harvest_mxcsr(b, !need_fs_dirty);
                    }
                    if (need_fs_dirty) {
                        jit_emit_mark_fp_dirty(b);
                    }
                }

                if (is_fcc_br) {
                    emit_movzx_r32_m8(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                    emit_test_r8_imm8(b, X64_RAX, (uint8_t)(1U << (in->rs3 & 7U)));
                    jit_inval_zf(&jc);
                } else if (!zf_fused) {
                    int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    if (jit_is_abs_const(&jc, rs2) && fit_i32(jc.const_val[rs2])) {
                        int32_t imm = (int32_t)(int64_t)jc.const_val[rs2];
                        if (h1 >= 0) {
                            if (imm == 0) emit_test_r64_r64(b, h1, h1);
                            else          emit_alu_r64_imm(b, ALU_EXT_CMP, h1, imm);
                        } else {
                            emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, rv_reg_off(rs1), imm);
                        }
                    } else if (h1 >= 0 && h2 >= 0) {
                        emit_alu_r64_r64(b, 0x3BU, h1, h2);
                    } else {
                        int lhs = (h1 >= 0) ? h1 : X64_RAX;
                        if (h1 < 0) jit_load_gpr64(&jc, X64_RAX, rs1);
                        if (h2 >= 0) {
                            emit_alu_r64_r64(b, 0x3BU, lhs, h2);
                        } else if (!jit_is_abs_const(&jc, rs2)) {
                            emit_alu_r64_m64(b, 0x3BU, lhs, X64_RBX, rv_reg_off(rs2));
                        } else {
                            emit_mov_r64_imm64(b, X64_RCX, jc.const_val[rs2]);
                            emit_alu_r64_r64(b, 0x3BU, lhs, X64_RCX);
                        }
                    }
                }

                if (is_hot_self_loop_br) {
                    /* Hot self-loop: branch NOT-taken jumps out; taken falls straight into back-edge! */
                    uint32_t saved_const_pending_mask = jc.const_pending_mask;
                    uint32_t jcc_exit_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, true));
                    jit_emit_self_loop_backedge(&jc);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jcc_exit_off, b->pos);
                    }
                    jc.const_pending_mask = saved_const_pending_mask;
                    jit_emit_full_exit_commit(&jc);
                    jit_emit_chainable_exit_delta(&jc, fall_delta, false /* r12 already decremented! */);
                } else {
                    /* Hoist ALL shared exit commits (consts + dirty slots + lea r12) ONCE — ZERO EFLAGS touched! */
                    jit_flush_const_pending(&jc);
                    jit_emit_flush_slots(&jc, jit_current_dirty_gpr_mask(&jc), jit_current_dirty_fpr_mask(&jc));
                    if (!jc.is_self_loop && jc.tb_count > 0U) {
                        emit_lea_disp(b, X64_R12, X64_R12, -(int32_t)jc.tb_count);
                    }
                    uint32_t jcc_taken_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, false));
                    jit_emit_chainable_exit_delta(&jc, fall_delta, false);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jcc_taken_off, b->pos);
                    }
                    jit_emit_chainable_exit_delta(&jc, taken_delta, false);
                }
                break;
            }

            case 0x67U: { /* JALR (PC-rel folded -> direct chainable!, abs const/dynamic -> SATP-tagged L1!) */
                int32_t imm = jit_jalr_imm_in(in);
                int32_t link_off = (int32_t)in->page_off + (int32_t)in->len;

                /* Commit all dirty regs + MXCSR + mstatus.FS BEFORE computing target (zero reg clashes!) */
                jit_flush_const_pending(&jc);
                jit_emit_flush_slots(&jc, jit_current_dirty_gpr_mask(&jc), jit_current_dirty_fpr_mask(&jc));
                bool need_fs_dirty = jc.fp_dirty_so_far && !jc.fp_dirty_inline;
                if (jc.fp_flags_so_far) {
                    jit_emit_harvest_mxcsr(b, !need_fs_dirty);
                }
                if (need_fs_dirty) {
                    jit_emit_mark_fp_dirty(b);
                }

                if (jit_is_pcrel(&jc, rs1)) {
                    /* VA-independent AUIPC+JALR or inlined leaf RET! Direct same-page/cross-page chainable! */
                    int64_t target_delta = ((int64_t)(int32_t)jc.const_val[rs1] + (int64_t)imm) & ~1LL;
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        emit_lea_disp(b, X64_RAX, X64_RAX, link_off);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    jit_emit_chainable_exit_delta(&jc, target_delta, true);
                    break;
                }

                if (jit_is_abs_const(&jc, rs1)) {
                    uint64_t target_pc = (jc.const_val[rs1] + (uint64_t)(int64_t)imm) & ~1ULL;
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        emit_lea_disp(b, X64_RAX, X64_RAX, link_off);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    jit_emit_abs_exit(&jc, target_pc, true);
                    break;
                }

                /* Compute dynamic target into RAX BEFORE writing rd (handles rd == rs1!) */
                int h1 = jit_get_gpr_hreg_read(&jc, rs1);
                if (h1 >= 0) {
                    if (imm != 0) emit_lea_disp(b, X64_RAX, h1, imm);
                    else          emit_mov_r64_r64(b, X64_RAX, h1);
                } else {
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                    if (imm != 0) emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, imm);
                }
                emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -2);

                if (rd != 0U) {
                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RCX, X64_RCX, link_off);
                    emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RCX);
                }

                emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);

                if (is_single_step) {
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                /* Inline SATP-tagged L1 VA Jump Cache lookup: RET sites inline the L1
                 * probe (independent host PC per return site for ITTAGE), call-like JALR
                 * sites add a monomorphic per-site Ic entry; indirect jumps keep the
                 * compact shared dispatcher. */
                emit_mov_r32_imm32(b, X64_R8, flags);
                bool is_ret = (rd == 0U && rs1 == 1U && imm == 0);
                if (is_ret) {
                    jit_emit_l1_lookup_inline(&jc, -1);
                } else if (jit->ic_used < RV_JIT_IC_SIZE) {
                    int slot = (int)jit->ic_used++;
                    jit_emit_l1_lookup_inline(&jc, slot);
                } else if (rd == 0U) {
                    jit_emit_l1_lookup_inline(&jc, -1);
                } else {
                    emit_jmp_to(b, jit->l1_lookup_off);
                }
                break;
            }

            case 0x0FU: /* FENCE / FENCE.I */
                if (jc.is_smp) {
                    if (f3 == 0U) {
                        /* On x86-64 TSO, any StoreLoad ({W,O} -> {R,I}) ordering requires MFENCE! */
                        uint32_t pred = (insn >> 24) & 0xFU;
                        uint32_t succ = (insn >> 20) & 0xFU;
                        if ((pred & 5U) != 0U && (succ & 10U) != 0U) {
                            emit_mfence(b);
                        }
                    } else if (f3 == 1U) {
                        /* SMP FENCE.I: exit TB so rv64_jit_run drains any pending cross-hart SMC! */
                        int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                        jit_emit_full_exit_commit(&jc);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                    }
                }
                break;

            default:
                break;
        }
    }

    /* Fallthrough exit (100% VA-independent; ZERO stop_for_interp!) */
    if (!ended_with_term) {
        int64_t fall_delta = (int64_t)(cur_pc - page_base_va);
        jit_emit_full_exit_commit(&jc);
        jit_emit_chainable_exit_delta(&jc, fall_delta, true);
    }

    /* Cold fallbacks for coalesced same-base multi-load bursts (handles TLB refill,
     * cross-page straddling structs, MMIO, and exact per-load fault retirement). */
    for (uint16_t bi = 0U; bi < jc.num_burst_stubs; bi++) {
        const x64_burst_stub_t *bs = &jc.burst_stubs[bi];
        if (JIT_LIKELY(!jc.b.overflow)) {
            patch_rel32(jc.b.buf, bs->miss_patch_off, jc.b.pos);
        }
        bool saved_fp_dirty = jc.fp_dirty_so_far;
        bool saved_fp_flags = jc.fp_flags_so_far;
        jc.fp_dirty_so_far = bs->fp_dirty_so_far;
        jc.fp_flags_so_far = bs->fp_flags_so_far;
        memcpy(jc.slot_loaded, bs->slot_loaded, sizeof(jc.slot_loaded));
        memcpy(jc.slot_dirty, bs->slot_dirty, sizeof(jc.slot_dirty));
        jc.const_pending_mask = bs->const_pending_mask;
        memcpy(jc.const_kind, bs->const_kind, sizeof(jc.const_kind));
        memcpy(jc.const_val, bs->const_val, sizeof(jc.const_val));
        jit_inval_zf(&jc);
        for (uint8_t m = 0U; m < bs->len; m++) {
            uint16_t idx = (uint16_t)(bs->head_idx + m);
            const jit_insn_t *ld = &insns[idx];
            uint32_t lf3 = ld->f3;
            int lw = (lf3 == 0U || lf3 == 4U) ? 1 :
                     (lf3 == 1U || lf3 == 5U) ? 2 :
                     (lf3 == 2U || lf3 == 6U) ? 4 : 8;
            jit_emit_load(&jc, ld->insn, ld->len, ld->rd, ld->rs1, jit_imm_i(ld->insn),
                          lw, lf3 <= 2U, false, ld->page_off, idx);
        }
        jc.fp_dirty_so_far = saved_fp_dirty;
        jc.fp_flags_so_far = saved_fp_flags;
        emit_jmp_to(&jc.b, bs->done_off);
    }

    /* Cold per-site SoftMMU page-cache fill stubs for loop loads & stores
     * (probes softmmu_r_active or pinned R14 = softmmu_w_fast inline first;
     * on SoftMMU miss delegates to shared refill_stub). */
    for (uint16_t ci = 0U; ci < jc.num_load_cache_jobs; ci++) {
        const x64_load_cache_job_t *cj = &jc.load_cache_jobs[ci];
        uint32_t stub_pos = jc.b.pos;
        if (JIT_LIKELY(!jc.b.overflow)) {
            patch_rel32(jc.b.buf, cj->miss_patch1, stub_pos);
        }
        int r_tag = jc.cache_tag_reg[cj->slot];
        int r_add = jc.cache_add_reg[cj->slot];
        int32_t off_tag = X64_CACHE_STACK_BASE + (int32_t)cj->slot * 16;
        int32_t off_add = off_tag + 8;

        uint16_t refill_idx = jit_alloc_refill_stub(&jc, cj->slow_stub_idx,
                                                    cj->is_store ? REFILL_WRITE : REFILL_READ);
        int tlb_reg = X64_R14;
        if (!cj->is_store) {
            emit_mov_r64_m64(&jc.b, X64_R8, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_r_active));
            tlb_reg = X64_R8;
        }
        emit_mov_r64_r64(&jc.b, X64_RCX, X64_RAX);
        emit_shift_r64_imm(&jc.b, SH_EXT_SHR, X64_RCX, 8U);
        emit_alu_r32_imm(&jc.b, ALU_EXT_AND, X64_RCX, 0xFFF0);
        if (cj->width > 1U) {
            emit_lea_disp(&jc.b, X64_RDX, X64_RAX, (int32_t)cj->width - 1);
        } else {
            emit_mov_r64_r64(&jc.b, X64_RDX, X64_RAX);
        }
        emit_alu_r64_imm(&jc.b, ALU_EXT_AND, X64_RDX, -4096);
        emit_alu_r64_sib(&jc.b, 0x3BU, X64_RDX, tlb_reg, X64_RCX, 0, 0);
        jit_emit_jcc_refill(&jc, X64_CC_NE, refill_idx);

        /* SoftMMU active table HIT: populate cache slot and resume! */
        if (r_tag >= 0) {
            emit_mov_r64_r64(&jc.b, r_tag, X64_RDX);
            emit_mov_r64_sib(&jc.b, r_add, tlb_reg, X64_RCX, 0, 8);
        } else {
            emit_mov_m64_r64(&jc.b, X64_RSP, off_tag, X64_RDX);
            emit_mov_r64_sib(&jc.b, X64_RDX, tlb_reg, X64_RCX, 0, 8);
            emit_mov_m64_r64(&jc.b, X64_RSP, off_add, X64_RDX);
        }
        emit_jmp_to(&jc.b, cj->resume_off);

        /* Return point after non-NULL rv64_softmmu_fill_r (RAX = host_ptr, R8 = va) */
        jc.refill_stubs[refill_idx].resume_off = jc.b.pos;
        emit_alu_r64_r64(&jc.b, 0x2BU, X64_RAX, X64_R8); /* RAX = host_ptr - va = addend */
        emit_mov_r64_r64(&jc.b, X64_RDX, X64_R8);
        emit_alu_r64_imm(&jc.b, ALU_EXT_AND, X64_RDX, -4096); /* RDX = va_page = tag */
        if (r_tag >= 0) {
            emit_mov_r64_r64(&jc.b, r_tag, X64_RDX);
            emit_mov_r64_r64(&jc.b, r_add, X64_RAX);
        } else {
            emit_mov_m64_r64(&jc.b, X64_RSP, off_tag, X64_RDX);
            emit_mov_m64_r64(&jc.b, X64_RSP, off_add, X64_RAX);
            emit_mov_r64_r64(&jc.b, X64_RDX, X64_RAX);
        }
        emit_mov_r64_r64(&jc.b, X64_RAX, X64_R8);
        emit_jmp_to(&jc.b, cj->resume_off);
    }

    /* Out-of-line cold exits for mid-TB forward conditional branches */
    for (uint16_t mi = 0U; mi < jc.num_mid_br_stubs; mi++) {
        const x64_mid_br_stub_t *mbr = &jc.mid_br_stubs[mi];
        if (JIT_LIKELY(!jc.b.overflow)) {
            patch_rel32(jc.b.buf, mbr->patch_off, jc.b.pos);
        }
        if (jc.is_self_loop) {
            int32_t refund = (int32_t)count - (int32_t)mbr->retired;
            if (refund != 0) {
                emit_alu_r64_imm(&jc.b, ALU_EXT_ADD, X64_R12, refund);
            }
        } else if (mbr->retired > 0U) {
            emit_alu_r64_imm(&jc.b, ALU_EXT_SUB, X64_R12, (int32_t)mbr->retired);
        }
        jit_emit_flush_slots(&jc, mbr->dirty_gpr_mask, mbr->dirty_fpr_mask);
        if (mbr->fp_flags_before) {
            jit_emit_harvest_mxcsr(&jc.b, !mbr->fp_dirty_before);
        }
        if (mbr->fp_dirty_before) {
            jit_emit_mark_fp_dirty(&jc.b);
        }
        jit_emit_chainable_exit_delta(&jc, mbr->taken_delta, false);
    }

    /* Ultra-compact cold entry budget exit stub (r12 < count at TB entry: 7..10 bytes!) */
    uint32_t entry_budget_exit_off = jc.b.pos;
    if (jc.tb_start_page_off == 0U) {
        emit_xor_r32_r32(&jc.b, X64_RAX, X64_RAX);
    } else {
        emit_mov_r32_imm32(&jc.b, X64_RAX, (uint32_t)jc.tb_start_page_off);
    }
    emit_jmp_to(&jc.b, jit->entry_budget_exit_off);
    if (JIT_LIKELY(!jc.b.overflow)) {
        patch_rel32(jc.b.buf, jc.entry_budget_jl_off, entry_budget_exit_off);
        if (jc.entry_async_jne_off != 0U) {
            patch_rel32(jc.b.buf, jc.entry_async_jne_off, entry_budget_exit_off);
        }
    }

    /* Deduplicate per-TB slow-exit flush epilogues (usually only 0..2 per TB!) */
    jit_flush_exit_t flush_exits[JIT_MAX_FLUSH_EXITS];
    uint16_t num_flush_exits = 0U;
    uint32_t stub_flush_target[JIT_MAX_SLOW_STUBS];

    for (uint16_t s = 0U; s < jc.num_slow_stubs; s++) {
        const jit_slow_stub_t *st = &jc.slow_stubs[s];
        bool is_mem_slow = (st->slow_kind != SLOW_KIND_IRQ_CHECK);
        uint32_t common_target = is_mem_slow ? jit->slow_mem_exit_off : jit->slow_exit_common_off;
        if (!jc.is_self_loop &&
            st->dirty_gpr_mask == 0U && st->dirty_fpr_mask == 0U &&
            !st->fp_dirty_before && !st->fp_flags_before) {
            stub_flush_target[s] = common_target;
            continue;
        }
        int found = -1;
        for (uint16_t k = 0U; k < num_flush_exits; k++) {
            if (flush_exits[k].dirty_gpr_mask == st->dirty_gpr_mask &&
                flush_exits[k].dirty_fpr_mask == st->dirty_fpr_mask &&
                flush_exits[k].fp_dirty_before == st->fp_dirty_before &&
                flush_exits[k].fp_flags_before == st->fp_flags_before &&
                flush_exits[k].is_mem_slow == is_mem_slow) {
                found = (int)k;
                break;
            }
        }
        if (found < 0 && num_flush_exits < JIT_MAX_FLUSH_EXITS) {
            found = (int)num_flush_exits++;
            jit_flush_exit_t *fe = &flush_exits[found];
            fe->dirty_gpr_mask = st->dirty_gpr_mask;
            fe->dirty_fpr_mask = st->dirty_fpr_mask;
            fe->fp_dirty_before = st->fp_dirty_before;
            fe->fp_flags_before = st->fp_flags_before;
            fe->is_mem_slow = is_mem_slow;
            fe->code_off = jc.b.pos;
            if (jc.is_self_loop) {
                emit_alu_r64_imm(&jc.b, ALU_EXT_ADD, X64_R12, (int32_t)count);
            }
            jit_emit_flush_slots(&jc, fe->dirty_gpr_mask, fe->dirty_fpr_mask);
            if (fe->fp_flags_before) {
                jit_emit_harvest_mxcsr(&jc.b, !fe->fp_dirty_before);
            }
            if (fe->fp_dirty_before) {
                jit_emit_mark_fp_dirty(&jc.b);
            }
            emit_jmp_to(&jc.b, common_target);
        }
        if (found >= 0) {
            stub_flush_target[s] = flush_exits[found].code_off;
        } else {
            jc.b.overflow = true;
            stub_flush_target[s] = common_target;
        }
    }

    /* Ultra-compact Cold SoftMMU Refill Stubs (jump directly to shared slow-mem C helper on NULL!) */
    for (uint16_t r = 0U; r < jc.num_refill_stubs; r++) {
        uint32_t r_off = jc.b.pos;
        for (uint16_t p = 0U; p < jc.num_refill_patches; p++) {
            if (jc.refill_patches[p].refill_idx == r && JIT_LIKELY(!jc.b.overflow)) {
                patch_rel32(jc.b.buf, jc.refill_patches[p].patch_off, r_off);
            }
        }
        const jit_refill_stub_t *rf = &jc.refill_stubs[r];
        uint32_t tramp = (rf->kind == REFILL_READ)     ? jit->softmmu_refill_r_off :
                         (rf->kind == REFILL_WRITE)    ? jit->softmmu_refill_w_off :
                                                         jit->softmmu_refill_w_sc_off;
        jit_emit_load_cache_inval_all(&jc);
        emit_call_to(&jc.b, tramp);
        emit_test_r64_r64(&jc.b, X64_RAX, X64_RAX);
        emit_jcc_to(&jc.b, X64_CC_NE, rf->resume_off);
        const jit_slow_stub_t *st = &jc.slow_stubs[rf->slow_stub_idx];
        emit_mov_r64_imm64(&jc.b, X64_R8, jit_pack_mem_slow_meta(st));
        emit_jmp_to(&jc.b, stub_flush_target[rf->slow_stub_idx]);
    }

    /* Ultra-compact Direct Cold Slow Stubs (atomics alignment / MPRV / CSRRSI IRQ) */
    for (uint16_t s = 0U; s < jc.num_slow_stubs; s++) {
        const jit_slow_stub_t *st = &jc.slow_stubs[s];
        if (!st->has_direct_patch) {
            continue;
        }
        uint32_t stub_off = jc.b.pos;
        for (uint16_t p = 0U; p < jc.num_slow_patches; p++) {
            if (jc.slow_patches[p].stub_idx == s && JIT_LIKELY(!jc.b.overflow)) {
                patch_rel32(jc.b.buf, jc.slow_patches[p].patch_off, stub_off);
            }
        }
        if (st->slow_kind != SLOW_KIND_IRQ_CHECK) {
            emit_mov_r64_imm64(&jc.b, X64_R8, jit_pack_mem_slow_meta(st));
        } else {
            emit_mov_r32_imm32(&jc.b, X64_R8, jit_pack_slow_meta(st));
        }
        emit_jmp_to(&jc.b, stub_flush_target[s]);
    }

    if (JIT_UNLIKELY(jc.b.overflow || (!is_single_step && jit->tb_alloc_used >= RV_JIT_MAX_TBS))) {
        return 0U;
    }

    return jc.b.pos;
}


static bool x64_backend_init_hart(const aerovm_jit_code_arena_t *arena,
                                  const aerovm_jit_core_abi_t *core_abi,
                                  void *backend_user,
                                  uint32_t *out_trampoline_end,
                                  aerovm_jit_enter_fn *out_enter_fn,
                                  void **out_hart_priv) {
    (void)core_abi;
    (void)backend_user;
    rv64_jit_state_t *jit = (rv64_jit_state_t *)arena->jit_handle;
    jit_emit_trampoline(jit);
    *out_trampoline_end = jit->trampoline_end;
    memcpy(out_enter_fn, &jit->enter_fn, sizeof(*out_enter_fn));
    *out_hart_priv = jit;
    return true;
}

static uint32_t x64_backend_compile_tb(const aerovm_jit_code_arena_t *arena,
                                       void *hart_priv,
                                       void *cpu_ctx,
                                       const aerovm_jit_tb_front_t *front,
                                       uint32_t tb_start_off,
                                       uint32_t tb_buf_cap,
                                       bool is_tier0,
                                       void *backend_user) {
    (void)arena;
    (void)is_tier0;
    (void)backend_user;
    return x64_compile((rv64_jit_state_t *)hart_priv, (aerovm_cpu_t *)cpu_ctx,
                       front, tb_start_off, tb_buf_cap);
}

static void x64_backend_patch_chain(const aerovm_jit_code_arena_t *arena,
                                    void *hart_priv,
                                    uint32_t patch_off,
                                    uint32_t target_off,
                                    void *backend_user) {
    (void)arena;
    (void)backend_user;
    jit_set_chain((rv64_jit_state_t *)hart_priv, patch_off, target_off);
}

static void x64_backend_patch_cross_l1_fallback(const aerovm_jit_code_arena_t *arena,
                                                void *hart_priv,
                                                uint32_t pending_patch_off,
                                                void *backend_user) {
    (void)arena;
    (void)backend_user;
    rv64_jit_state_t *jit = (rv64_jit_state_t *)hart_priv;
    if (jit->chain_l1_cross_off != 0U) {
        jit_set_chain(jit, pending_patch_off + 15U, jit->chain_l1_cross_off);
    }
}

static const aerovm_jit_backend_t k_aerovm_jit_backend_x86_64 = {
    .name                     = "x86_64",
    .host_arch                = "x86_64",
    .description              = "Built-in x86-64 two-pass optimizing DBT (BMI1/BMI2 + AVX/FMA3 + SHA-NI + SoftMMU L1)",
    .max_tb_insns             = 96U,
    .retry_insns              = 1U,
    .max_tb_bytes             = 24576U,
    .supports_tier0           = false,
    .allow_tail_self_loop     = false,
    .tier0_entry_patch_disp   = 0U,
    .init_hart                = x64_backend_init_hart,
    .destroy_hart             = NULL,
    .compile_tb               = x64_backend_compile_tb,
    .patch_chain              = x64_backend_patch_chain,
    .patch_cross_l1_fallback  = x64_backend_patch_cross_l1_fallback,
    .backend_user             = NULL,
};

#endif /* AEROVM_JIT_X64_TRANSLATE_H */

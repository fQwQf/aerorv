/*
 * AeroVM Layer 3 (x86-64 Host Backend) — Pass-2 Optimizing Compiler Driver & Backend Vtable
 */
#ifndef AEROVM_JIT_X64_COMPILE_INL_H
#define AEROVM_JIT_X64_COMPILE_INL_H

#include "jit/host/x86_64/x64_regalloc_inl.h"
#include "jit/host/x86_64/x64_softmmu_atomic_inl.h"
#include "jit/host/x86_64/x64_fp_vec_inl.h"
#include "jit/host/x86_64/x64_system_inl.h"


#include "jit/host/x86_64/x64_superops_inl.h"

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
    jc.is_shared_smp = jit->is_shared_smp;
    jc.is_overcommit = (ctx->machine != NULL && ctx->machine->is_overcommit != 0U);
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

    /* Shared bitmask-driven top-K GPR & top-M FPR slot selection (`jit_regalloc_plan.h`) */
    jc.num_gpr_slots = (int)jit_select_top_k_regs(gpr_score, jit->compile_gpr_mask, 1U,
                                                  JIT_NUM_GPR_SLOTS, true, jc.slot_to_gpr);
    for (int s = 0; s < jc.num_gpr_slots; s++) {
        uint8_t bg = jc.slot_to_gpr[s];
        jc.gpr_to_slot[bg] = (int8_t)s;
        jc.slot_ever_written[s] = gpr_written[bg];
    }

    jc.num_fpr_slots = (int)jit_select_top_k_regs(fpr_d_score, jit->compile_fpr_d_mask, 1U,
                                                  JIT_NUM_FPR_SLOTS, false, jc.slot_to_fpr);
    for (int s = 0; s < jc.num_fpr_slots; s++) {
        uint8_t bf = jc.slot_to_fpr[s];
        jc.fpr_to_slot[bf] = (int8_t)s;
        jc.fpr_ever_written[s] = fpr_d_written[bf];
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

    if (jc.is_self_loop && jc.is_overcommit && !is_single_step &&
        jit_analyze_pure_poll_spin_loop(insns, count, tb_writes_fp)) {
        jc.is_poll_spin_loop = true;
        uint8_t ple_win = (jit->ple_poll_window != 0U) ? jit->ple_poll_window : 16U;
        emit_mov_m8_imm8(&jc.b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, ple_spin_cnt), ple_win);
    }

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
         * loop loads (1-hart & SMP: back-edge async_exit_flags check catches RFENCE!)
         * and 1-hart loop scalar stores. */
        if (!jc.mprv_active && !is_single_step) {
            uint8_t want_slots = 0U;
            for (uint16_t li = 0U; li < count && want_slots < X64_MAX_LOAD_CACHE_SLOTS; li++) {
                if (state_arr[li] == AEROVM_JIT_IR_DEAD_SKIP || burst_arr[li].len >= 2U || burst_arr[li].member != 0U) {
                    continue;
                }
                const jit_insn_t *lin = &insns[li];
                bool is_eligible_ld = (lin->ikind == IKIND_INLINE) &&
                    ((lin->opcode == 0x03U) ||
                     (lin->opcode == 0x07U && (lin->f3 == 2U || lin->f3 == 3U)));
                bool is_eligible_st = !jc.is_smp && (lin->ikind == IKIND_INLINE) &&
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

    /* Detect same-TB LR/LL .. [forward-exit-branch / pure-ALU / superop] .. SC pairs (atomic_op & cmpxchg)
     * for zero-global-state inline LOCK CMPXCHG fusion! */
    if (jc.is_smp && !is_single_step && !jc.mprv_active) {
        for (uint16_t li = 0U; li + 1U < count; li++) {
            const jit_insn_t *lr_in = &insns[li];
            if (state_arr[li] == AEROVM_JIT_IR_DEAD_SKIP ||
                state_arr[li] == AEROVM_JIT_IR_SUPEROP_HEAD ||
                lr_in->is_inlined_jal) continue;
            if (lr_in->ikind != IKIND_INLINE || lr_in->opcode != 0x2FU || (lr_in->f7 >> 2) != 0x02U) continue;
            uint32_t addr_reg = lr_in->rs1;
            if (lr_in->rd != 0U && lr_in->rd == addr_reg) continue;
            uint16_t lim = (uint16_t)((li + 10U < count) ? (li + 10U) : (count - 1U));
            int64_t min_br_target_off = INT64_MAX;
            for (uint16_t ki = (uint16_t)(li + 1U); ki <= lim; ki++) {
                if (state_arr[ki] == AEROVM_JIT_IR_DEAD_SKIP) continue;
                if (state_arr[ki] == AEROVM_JIT_IR_SUPEROP_HEAD) {
                    if (plan_ptr->sop[ki].dst != 0U && plan_ptr->sop[ki].dst == addr_reg) break;
                    continue;
                }
                const jit_insn_t *kin = &insns[ki];
                if (kin->ikind != IKIND_INLINE || kin->is_inlined_jal) break;
                if (kin->opcode == 0x2FU && (kin->f7 >> 2) == 0x03U) {
                    int64_t after_sc_off = (int64_t)kin->page_off + (int64_t)kin->len;
                    if (kin->f3 == lr_in->f3 && kin->rs1 == addr_reg &&
                        min_br_target_off >= after_sc_off) {
                        jc.fused_lr_sc[li] = 1U;
                        jc.fused_lr_sc[ki] = 2U;
                        li = ki;
                    }
                    break;
                }
                uint32_t mop = kin->opcode;
                if (mop == 0x63U && ki + 1U < count && jit_br_imm_in(kin) > 0) {
                    int64_t tgt_off = (int64_t)kin->page_off + jit_br_imm_in(kin);
                    if (tgt_off < min_br_target_off) min_br_target_off = tgt_off;
                    continue;
                }
                bool pure_alu = (mop == 0x13U || mop == 0x1BU || mop == 0x33U || mop == 0x3BU || mop == 0x37U);
                if (!pure_alu || (kin->rd != 0U && kin->rd == addr_reg)) {
                    break;
                }
            }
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
#include "jit/host/x86_64/x64_cases_imm_inl.h"
#include "jit/host/x86_64/x64_cases_reg_inl.h"
#include "jit/host/x86_64/x64_cases_mem_ctrl_inl.h"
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
            const jit_insn_t *mi = &insns[idx];
            if (bs->is_store) {
                int sw = 1 << mi->f3;
                jit_emit_store_ex(&jc, mi->insn, mi->len, mi->rs1, mi->rs2, jit_st_imm_in(mi),
                                  0U, sw, false, mi->page_off, idx, -1);
            } else {
                uint32_t lf3 = mi->f3;
                int lw = (lf3 == 0U || lf3 == 4U) ? 1 :
                         (lf3 == 1U || lf3 == 5U) ? 2 :
                         (lf3 == 2U || lf3 == 6U) ? 4 : 8;
                jit_emit_load(&jc, mi->insn, mi->len, mi->rd, mi->rs1, jit_ld_imm_in(mi),
                              lw, lf3 <= 2U, false, mi->page_off, idx);
            }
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


#endif /* AEROVM_JIT_X64_COMPILE_INL_H */

/* x86-64 Pass-2 lowering cases: SoftMMU Load/Store/Burst, FP/RVV/Atomics & Control-Flow. */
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
                    burst_arr[i].len < 2U && burst_arr[i].member == 0U) {
                    cslot = (int)(next_load_cache_slot++);
                }
                jit_emit_load_ex(&jc, insn, in->len, rd, rs1, jit_ld_imm_in(in), idx_g,
                                 width, is_signed, false, in->page_off, i, cslot);
                break;
            }

            case 0x23U: { /* STORE (with Same-Base Store-Burst + SSE2 Zero-Merge & Hot-Loop Cache) */
                if (burst_arr[i].len >= 2U && jit_emit_store_burst(&jc, insns, i, &burst_arr[i])) {
                    i += (uint16_t)(burst_arr[i].len - 1U);
                    break;
                }
                int width = (f3 == 0U) ? 1 : (f3 == 1U) ? 2 : (f3 == 2U) ? 4 : 8;
                uint32_t idx_g = JIT_UNLIKELY(in->jal_link_off == 2U) ? in->rs3 : 0U;
                int cslot = -1;
                if (!jc.is_smp && next_load_cache_slot < jc.num_load_cache_slots && rs1 != 0U &&
                    burst_arr[i].len < 2U && burst_arr[i].member == 0U) {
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
                    if (!jc.is_smp && next_load_cache_slot < jc.num_load_cache_slots && rs1 != 0U) {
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
            case 0x4FU:
            case 0x53U:
                x64_emit_op_fp_fma(&jc, in, insn, op, rd, f3, rs1, rs2, f7, flags);
                break;

            case 0x73U:
                x64_emit_op_system(&jc, jit, ctx, in, insn, rd, f3, rs1, rs2, i, count);
                break;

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

            case 0x0FU: /* FENCE / FENCE.I / PAUSE */
                if (jc.is_smp) {
                    if (f3 == 0U) {
                        bool is_pause_hint = (insn == 0x0100000FU);
                        if (is_pause_hint) {
                            emit_u8(b, 0xF3U);
                            emit_u8(b, 0x90U); /* x86 PAUSE */
                        } else {
                            /* On x86-64 TSO, any StoreLoad ({W,O} -> {R,I}) ordering requires MFENCE! */
                            uint32_t pred = (insn >> 24) & 0xFU;
                            uint32_t succ = (insn >> 20) & 0xFU;
                            if ((pred & 5U) != 0U && (succ & 10U) != 0U) {
                                emit_mfence(b);
                            }
                        }
                        if (jc.is_overcommit && (is_pause_hint || in->jal_link_off == JIT_SYS_INLINE_IDLE_HINT)) {
                            /* Optimistically spin 64 PAUSE/DBAR hints (~150 ns), then atomically raise
                             * RV_EXIT_FLAG_PLE so the current self-loop or next chained TB header exits
                             * cleanly with 100% intact slot/const state and bit-exact R12! */
                            emit_u8(b, 0x80U);
                            emit_u8(b, 0xABU);
                            emit_u32(b, (uint32_t)offsetof(aerovm_cpu_t, ple_spin_cnt));
                            emit_u8(b, (jit->ple_poll_window == 16U) ? 16U : 4U);
                            uint32_t jae_skip_ple = emit_jcc_rel32_placeholder(b, X64_CC_AE);
                            /* lock or dword ptr [rbx + async_exit_flags], RV_EXIT_FLAG_PLE (F0 81 8B disp32 imm32) */
                            emit_u8(b, 0xF0U);
                            emit_u8(b, 0x81U);
                            emit_u8(b, 0x8BU);
                            emit_u32(b, (uint32_t)offsetof(aerovm_cpu_t, async_exit_flags));
                            emit_u32(b, (uint32_t)RV_EXIT_FLAG_PLE);
                            if (JIT_LIKELY(!b->overflow)) {
                                patch_rel32(b->buf, jae_skip_ple, b->pos);
                            }
                            jit_inval_zf(&jc);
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

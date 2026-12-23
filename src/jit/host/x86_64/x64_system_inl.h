/*
 * AeroVM Layer 3 (x86-64 Host Backend) — Inline RV64 & LoongArch64 System/CSR/Privilege Codegen
 */
#ifndef AEROVM_JIT_X64_SYSTEM_INL_H
#define AEROVM_JIT_X64_SYSTEM_INL_H

static inline void x64_emit_op_system(jit_ctx_t *jc_ptr, rv64_jit_state_t *jit,
                                      aerovm_cpu_t *ctx, const jit_insn_t *in,
                                      uint32_t insn, uint32_t rd, uint32_t f3,
                                      uint32_t rs1, uint32_t rs2,
                                      uint16_t i, uint16_t count) {
    jit_buf_t *b = &jc_ptr->b;
    (void)rs2;
    do {
                if (JIT_UNLIKELY(in->jal_link_off >= JIT_SYS_INLINE_ESTAT_SYNC)) {
                    if (in->jal_link_off == JIT_SYS_INLINE_ESTAT_SYNC) { /* LA64 PLV0 CSRRD rd, ESTAT (inline HWI0 + IPI sync!) */
                        jit_inval_zf(jc_ptr);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat));
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, ~(int32_t)(LA64_ESTAT_IS_HWI0 | LA64_ESTAT_IS_IPI));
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
                        if (rd != 0U) jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        break;
                    }
                    if (in->jal_link_off == JIT_SYS_INLINE_MOVCF2GR) { /* LA64 MOVCF2GR rd, fcc[rs3] */
                        if (rd != 0U) {
                            jit_inval_zf(jc_ptr);
                            emit_movzx_r32_m8(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcc));
                            if (in->rs3 != 0U) {
                                emit_shift_r32_imm(b, SH_EXT_SHR, X64_RAX, in->rs3);
                            }
                            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 1);
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        break;
                    }
                    if (in->jal_link_off == JIT_SYS_INLINE_MOVGR2CF) { /* LA64 MOVGR2CF fcc[rs3], rs1 (branchless!) */
                        jit_inval_zf(jc_ptr);
                        uint8_t cd = in->rs3 & 7U;
                        uint8_t clr_mask = (uint8_t)~(1U << cd);
                        jit_load_gpr64(jc_ptr, X64_RAX, rs1);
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
                    if (in->jal_link_off == JIT_SYS_INLINE_MOVFCSR2GR) { /* LA64 MOVFCSR2GR rd, fcsr[rs3] */
                        if (rd != 0U) {
                            jit_inval_zf(jc_ptr);
                            emit_mov_r32_m32(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.fcsr0));
                            if (in->rs3 == 1U)      emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x1F);
                            else if (in->rs3 == 2U) emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x1F1F0000);
                            else if (in->rs3 == 3U) emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x300);
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        break;
                    }
                    if (in->jal_link_off == JIT_SYS_INLINE_TICLR_WR || in->jal_link_off == JIT_SYS_INLINE_TICLR_XCHG) { /* LA64 PLV0 CSRWR/CSRXCHG TICLR */
                        jit_inval_zf(jc_ptr);
                        if (in->jal_link_off == JIT_SYS_INLINE_TICLR_WR) {
                            if (rd != 0U) {
                                jit_load_gpr64(jc_ptr, X64_RAX, rd);
                                emit_test_r8_imm8(b, X64_RAX, 1U);
                                uint32_t jz_ti = emit_jcc_rel32_placeholder(b, X64_CC_E);
                                emit_alu_m64_imm(b, ALU_EXT_AND, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat), ~(int32_t)LA64_ESTAT_IS_TI);
                                if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_ti, b->pos);
                                jit_set_gpr_const(jc_ptr, rd, 0ULL);
                            }
                        } else {
                            jit_load_gpr64(jc_ptr, X64_RAX, in->rs2);
                            jit_load_gpr64(jc_ptr, X64_RCX, rs1);
                            emit_alu_r32_r32(b, 0x23U, X64_RAX, X64_RCX);
                            emit_test_r8_imm8(b, X64_RAX, 1U);
                            uint32_t jz_ti = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            emit_alu_m64_imm(b, ALU_EXT_AND, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat), ~(int32_t)LA64_ESTAT_IS_TI);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_ti, b->pos);
                            if (rd != 0U) jit_set_gpr_const(jc_ptr, rd, 0ULL);
                        }
                        break;
                    }
                    if (in->jal_link_off == JIT_SYS_INLINE_SYSCALL) { /* LA64 SYSCALL -> inline PLV0 exception entry (1-hart & SMP)! */
                        jit_emit_full_exit_commit(jc_ptr);
                        uint32_t j_sys_slow1 = 0U, j_sys_slow2 = 0U;
                        {
                            emit_cmp_m8_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.in_tlbr), 0U);
                            j_sys_slow1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                            emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.eentry));
                            emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, -4);
                            j_sys_slow2 = emit_jcc_rel32_placeholder(b, X64_CC_E);

                            emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                            if (jc_ptr->is_smp) {
                                emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0);
                                uint32_t je_no_res = emit_jcc_rel32_placeholder(b, X64_CC_E);
                                uint64_t fn_clr = 0ULL;
                                void (*p_clr)(aerovm_cpu_t *) = rv64_jit_helper_smp_clear_res;
                                memcpy(&fn_clr, &p_clr, sizeof(fn_clr));
                                jit_emit_call_c_helper_auto(jc_ptr, fn_clr);
                                emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.eentry));
                                emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, -4);
                                if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, je_no_res, b->pos);
                            } else {
                                emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                                emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                                emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                            }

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
                        if (jc_ptr->is_self_loop) emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)count);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
                        if (in->page_off != 0U) emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_mov_r32_imm32(b, X64_RAX, insn);
                        emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | 4U);
                        emit_mov_r64_r64(b, X64_RDX, X64_R12);
                        uint64_t fn_csr = 0ULL;
                        int64_t (*p_csr)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_csr;
                        memcpy(&fn_csr, &p_csr, sizeof(fn_csr));
                        jit_emit_call_c_helper(jc_ptr, fn_csr);
                        emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                        break;
                    }
                    /* in->jal_link_off == 0x8002U: LA64 PLV0 ERTN -> inline non-TLBR exception return (1-hart & SMP)! */
                    jit_emit_full_exit_commit(jc_ptr);
                    uint32_t j_ertn_tlbr = 0U;
                    {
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
                        if (jc_ptr->is_smp) {
                            emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0);
                            uint32_t je_er_res = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            uint64_t fn_clr = 0ULL;
                            void (*p_clr)(aerovm_cpu_t *) = rv64_jit_helper_smp_clear_res;
                            memcpy(&fn_clr, &p_clr, sizeof(fn_clr));
                            jit_emit_call_c_helper_auto(jc_ptr, fn_clr);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, je_er_res, b->pos);
                        } else {
                            emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                            emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                        }
                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jmp_res_done, b->pos);

                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.era));
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_flags_dirty), 1U);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_check_irq), 1U);
                        emit_jmp_to(b, jit->exit_epilogue_off);

                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, j_ertn_tlbr, b->pos);
                    }
                    if (jc_ptr->is_self_loop) emit_alu_r64_imm(b, ALU_EXT_ADD, X64_R12, (int32_t)count);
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
                        jit_emit_call_c_helper(jc_ptr, fn_csr);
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
                            jit_inval_zf(jc_ptr);
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                    } else if (f3 == 1U || f3 == 6U) { /* LA64 PLV0 scratch / PRMD CSRWR */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, coff);
                        jit_load_gpr64(jc_ptr, X64_RCX, rs1);
                        if (f3 == 6U) emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xF);
                        emit_mov_m64_r64(b, X64_RBX, coff, X64_RCX);
                        jit_inval_zf(jc_ptr);
                        if (rd != 0U) jit_store_gpr64(jc_ptr, rd, X64_RAX);
                    } else if (f3 == 5U) { /* LA64 PLV0 CSRXCHG CRMD (inline local_irq_save/restore!) */
                        jit_flush_const_pending(jc_ptr);
                        jit_inval_zf(jc_ptr);
                        jit_load_gpr64(jc_ptr, X64_RCX, rs1);
                        jit_load_gpr64(jc_ptr, X64_RDX, rs2);
                        uint16_t mode_stub = jit_alloc_slow_stub_ex(jc_ptr, in->page_off, (uint16_t)i, true, false);
                        emit_mov_r64_r64(b, X64_R8, X64_RCX);
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_R8, -5); /* ~LA64_CRMD_IE (~4) */
                        jit_emit_jcc_slow(jc_ptr, X64_CC_NE, mode_stub);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, coff);
                        emit_alu_r32_r32(b, 0x23U, X64_RDX, X64_RCX);
                        emit_not_r64(b, X64_RCX);
                        emit_mov_r64_r64(b, X64_R8, X64_RAX);
                        emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX);
                        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RDX);
                        emit_mov_m64_r64(b, X64_RBX, coff, X64_R8);
                        if (rd != 0U) jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        emit_test_r8_imm8(b, X64_R8, 4U);
                        uint32_t jz_no_ie = emit_jcc_rel32_placeholder(b, X64_CC_E);
                        uint16_t irq_stub = jit_alloc_slow_stub_ex(jc_ptr, (uint16_t)(in->page_off + in->len),
                                                                   (uint16_t)(i + 1U), false, true);
                        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.estat));
                        emit_alu_r64_m64(b, 0x23U, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.ecfg));
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0x1FFF);
                        emit_alu_r64_m64(b, 0x0BU, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                        jit_emit_jcc_slow(jc_ptr, X64_CC_NE, irq_stub);
                        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_no_ie, b->pos);
                    } else { /* LA64 PLV0 scratch / PRMD CSRXCHG (rs1=mask, rs2=val) */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, coff);
                        jit_load_gpr64(jc_ptr, X64_RCX, rs1);
                        jit_load_gpr64(jc_ptr, X64_RDX, rs2);
                        emit_alu_r64_r64(b, 0x23U, X64_RDX, X64_RCX);
                        emit_not_r64(b, X64_RCX);
                        emit_mov_r64_r64(b, X64_R8, X64_RAX);
                        emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX);
                        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RDX);
                        if (f3 == 7U) emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0xF);
                        emit_mov_m64_r64(b, X64_RBX, coff, X64_R8);
                        jit_inval_zf(jc_ptr);
                        if (rd != 0U) jit_store_gpr64(jc_ptr, rd, X64_RAX);
                    }
                    break;
                }
                if (f3 == 0U) {
                    if (insn == 0x00000073U) { /* Delegated U-mode ECALL (terminates TB; ZERO C fallback!) */
                        jit_emit_full_exit_commit(jc_ptr);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        if (jc_ptr->is_smp) {
                            emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0);
                            uint32_t je_ec_res = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            uint64_t fn_clr = 0ULL;
                            void (*p_clr)(aerovm_cpu_t *) = rv64_jit_helper_smp_clear_res;
                            memcpy(&fn_clr, &p_clr, sizeof(fn_clr));
                            jit_emit_call_c_helper_auto(jc_ptr, fn_clr);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, je_ec_res, b->pos);
                        } else {
                            emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                            emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                        }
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
                        jit_emit_full_exit_commit(jc_ptr);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        if (jc_ptr->is_smp) {
                            emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0);
                            uint32_t je_sr_res = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            uint64_t fn_clr = 0ULL;
                            void (*p_clr)(aerovm_cpu_t *) = rv64_jit_helper_smp_clear_res;
                            memcpy(&fn_clr, &p_clr, sizeof(fn_clr));
                            jit_emit_call_c_helper_auto(jc_ptr, fn_clr);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, je_sr_res, b->pos);
                        } else {
                            emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                            emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                        }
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
                        jit_emit_full_exit_commit(jc_ptr);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        if (jc_ptr->is_smp) {
                            emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0);
                            uint32_t je_mr_res = emit_jcc_rel32_placeholder(b, X64_CC_E);
                            uint64_t fn_clr = 0ULL;
                            void (*p_clr)(aerovm_cpu_t *) = rv64_jit_helper_smp_clear_res;
                            memcpy(&fn_clr, &p_clr, sizeof(fn_clr));
                            jit_emit_call_c_helper_auto(jc_ptr, fn_clr);
                            if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, je_mr_res, b->pos);
                        } else {
                            emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, res_valid), 0U);
                            emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_active));
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast), X64_R14);
                        }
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
                    jit_emit_full_exit_commit(jc_ptr);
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
                    if (rd != 0U) jit_set_gpr_const(jc_ptr, rd, (uint64_t)ctx->hart_id);
                    break;
                }
                if (csr == RV_CSR_TIME) {
                    if (rd != 0U) {
                        /* Flush pending step/CLINT accounting up to this instruction
                         * and read the live time without leaving the TB. */
                        int32_t r12_bias = jc_ptr->is_self_loop
                            ? ((int32_t)i - (int32_t)count) : (int32_t)i;
                        emit_mov_r64_r64(b, X64_RAX, X64_R12);
                        if (r12_bias != 0) {
                            emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, -r12_bias);
                        }
                        uint64_t fn_rdt = 0ULL;
                        uint64_t (*p_rdt)(aerovm_cpu_t *, uint64_t) = rv64_jit_helper_rdtime_at;
                        memcpy(&fn_rdt, &p_rdt, sizeof(fn_rdt));
                        if (jc_ptr->num_fpr_slots == 0 && !jc_ptr->fp_flags_so_far) {
                            jit_emit_call_c_helper_fast(jc_ptr, fn_rdt);
                        } else {
                            jit_emit_call_c_helper(jc_ptr, fn_rdt);
                        }
                        jit_inval_zf(jc_ptr);
                        if (JIT_UNLIKELY(jit_tb_rdtime_adds_cntc(jc_ptr->tb_flags))) {
                            emit_alu_r64_m64(b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.cntc));
                        }
                        jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        if (JIT_UNLIKELY(f3 == 4U && rs1 != 0U)) {
                            emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, la64.tid));
                            jit_store_gpr64(jc_ptr, rs1, X64_RCX);
                        }
                    }
                    break;
                }
                if (csr == RV_CSR_MCYCLE || csr == RV_CSR_MINSTRET || csr == RV_CSR_CYCLE || csr == RV_CSR_INSTRET) {
                    if (rd != 0U) {
                        int32_t ctr_off = (csr == RV_CSR_MCYCLE || csr == RV_CSR_CYCLE)
                            ? (int32_t)offsetof(aerovm_cpu_t, mcycle)
                            : (int32_t)offsetof(aerovm_cpu_t, minstret);
                        int32_t r12_bias = jc_ptr->is_self_loop ? ((int32_t)i - (int32_t)count) : (int32_t)i;
                        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_clint_live));
                        emit_mov_r64_m64(b, X64_RAX, X64_RCX, (int32_t)offsetof(rv64_clint_live_t, jit_budget_base));
                        emit_alu_r64_r64(b, 0x2BU, X64_RAX, X64_R12);
                        if (r12_bias != 0) {
                            emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, r12_bias);
                        }
                        emit_alu_r64_m64(b, 0x03U, X64_RAX, X64_RBX, ctr_off);
                        jit_inval_zf(jc_ptr);
                        jit_store_gpr64(jc_ptr, rd, X64_RAX);
                    }
                    break;
                }
                if (csr == RV_CSR_SIP) {
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                        emit_alu_r64_m64(b, 0x23U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mideleg));
                        jit_inval_zf(jc_ptr);
                        jit_store_gpr64(jc_ptr, rd, X64_RAX);
                    }
                    break;
                }
                if (csr == RV_CSR_MSTATUS) {
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                        jit_store_gpr64(jc_ptr, rd, X64_RAX);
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
                            jit_inval_zf(jc_ptr);
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        break;
                    }
                    if (csr == RV_CSR_FFLAGS) {
                        /* FFLAGS write: inline without terminating TB! */
                        if (f3 >= 5U) emit_mov_r32_imm32(b, X64_RCX, rs1);
                        else          jit_load_gpr32(jc_ptr, X64_RCX, rs1);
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
                        jit_inval_zf(jc_ptr);
                        if (rd != 0U) {
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        break;
                    }
                    /* FRM / FCSR write (terminates TB to refresh TB_FLAG_FRM_RNE) */
                    int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                    jit_emit_full_exit_commit(jc_ptr);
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
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        break;
                    }
                    int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                    jit_emit_full_exit_commit(jc_ptr);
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
                            jit_inval_zf(jc_ptr);
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        break;
                    }
                    /* SIE write (terminates TB to recheck pending IRQs & re-clamp CLINT) */
                    int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                    jit_emit_full_exit_commit(jc_ptr);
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
                            jit_inval_zf(jc_ptr);
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        break;
                    }
                    if (f3 == 7U) { /* CSRRCI sstatus, zimm (clears SIE inline — never ends TB!) */
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                            emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            jit_inval_zf(jc_ptr);
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        if ((rs1 & 2U) != 0U) {
                            emit_alu_m64_imm(b, ALU_EXT_AND, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), -3);
                            jit_inval_zf(jc_ptr);
                        }
                        break;
                    }
                    if (f3 == 6U) { /* CSRRSI sstatus, zimm (sets SIE inline + cold IRQ check!) */
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus));
                            emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            jit_inval_zf(jc_ptr);
                            jit_store_gpr64(jc_ptr, rd, X64_RAX);
                        }
                        if ((rs1 & 2U) != 0U) {
                            emit_alu_m64_imm(b, ALU_EXT_OR, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mstatus), 2);
                            jit_flush_const_pending(jc_ptr);
                            jit_inval_zf(jc_ptr);
                            uint16_t irq_stub = jit_alloc_slow_stub_ex(jc_ptr, (uint16_t)(in->page_off + in->len),
                                                                       (uint16_t)(i + 1U), false, true);
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                            emit_alu_r64_m64(b, 0x85U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mie));
                            jit_emit_jcc_slow(jc_ptr, X64_CC_NE, irq_stub);
                        }
                        break;
                    }
                    /* CSRRW / CSRRS (rs1!=0) / CSRRC (rs1!=0) / CSRRWI on sstatus (terminates TB) */
                    int64_t next_delta = (int64_t)in->page_off + (int64_t)in->len;
                    jit_emit_full_exit_commit(jc_ptr);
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
                    uint32_t exp_sum_mxr = (jc_ptr->sum ? (uint32_t)RV_MSTATUS_SUM : 0U) |
                                           (jc_ptr->mxr ? (uint32_t)RV_MSTATUS_MXR : 0U);
                    emit_mov_r32_r32(b, X64_RCX, X64_RAX);
                    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, (int32_t)(RV_MSTATUS_SUM | RV_MSTATUS_MXR));
                    emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, (int32_t)exp_sum_mxr);
                    uint32_t ss_slow1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                    emit_test_r32_imm32(b, X64_RAX, (uint32_t)RV_MSTATUS_FS_MASK);
                    uint32_t ss_slow2 = emit_jcc_rel32_placeholder(b, jc_ptr->fp_on ? X64_CC_E : X64_CC_NE);
                    emit_test_r32_imm32(b, X64_RAX, (uint32_t)RV_MSTATUS_VS_MASK);
                    uint32_t ss_slow2b = emit_jcc_rel32_placeholder(b, jc_ptr->vs_on ? X64_CC_E : X64_CC_NE);
                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mip));
                    emit_alu_r64_m64(b, 0x85U, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, mie));
                    uint32_t ss_slow3 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

                    jit_emit_chainable_exit_delta(jc_ptr, next_delta, true);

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
                        jit_store_gpr64(jc_ptr, rd, X64_RAX);
                    }
                    break;
                }

                if (f3 >= 5U) {
                    emit_mov_r32_imm32(b, X64_RCX, rs1);
                } else {
                    jit_load_gpr64(jc_ptr, X64_RCX, rs1);
                }
                if (rd != 0U || f3 == 2U || f3 == 3U || f3 == 6U || f3 == 7U) {
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, off);
                }
                if (f3 == 2U || f3 == 6U) {
                    emit_alu_r64_r64(b, 0x0BU, X64_RCX, X64_RAX);
                    jit_inval_zf(jc_ptr);
                } else if (f3 == 3U || f3 == 7U) {
                    emit_not_r64(b, X64_RCX);
                    emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RAX);
                    jit_inval_zf(jc_ptr);
                }
                if (write_and_mask != 0) {
                    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RCX, write_and_mask);
                    jit_inval_zf(jc_ptr);
                }
                emit_mov_m64_r64(b, X64_RBX, off, X64_RCX);
                if (rd != 0U) {
                    jit_store_gpr64(jc_ptr, rd, X64_RAX);
                }

    } while (0);

}

#endif /* AEROVM_JIT_X64_SYSTEM_INL_H */

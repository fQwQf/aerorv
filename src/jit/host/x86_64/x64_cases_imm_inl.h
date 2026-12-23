/* x86-64 Pass-2 lowering cases: LUI, AUIPC/PCALAU12I, OP-IMM (64-bit) & OP-IMM-32. */
            case 0x37U: { /* LUI */
                if (rd != 0U) {
                    uint64_t val = (uint64_t)(int64_t)(int32_t)(insn & 0xFFFFF000U);
                    jit_set_gpr_const(&jc, rd, val);
                }
                break;
            }

            case 0x17U: { /* AUIPC / PCALAU12I & PCADDI (VA-independent PC-relative!) */
                if (rd != 0U) {
                    jit_set_gpr_pcrel(&jc, rd, jit_ir_pcrel_page_off(in));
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


/* x86-64 Pass-2 lowering cases: 64-bit & 32-bit R-type ALU, Mul/Div, Zba/Zbb/Zbs & LA64 ops. */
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
                        if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
                            uint32_t res = (((uint32_t)jc.const_val[rs1]) << sh) + (uint32_t)jc.const_val[rs2];
                            jit_set_gpr_const(&jc, rd, (uint64_t)(int64_t)(int32_t)res);
                        } else {
                            /* Materialize/read rs1 & rs2 BEFORE jit_get_gpr_hreg_write(rd) so rd == rs1
                             * or rd == rs2 never wipes a pending CONST_ABS before jit_load_gpr32()! */
                            int h1 = (rs1 != 0U && jc.const_kind[rs1] == CONST_NONE) ? jit_get_gpr_hreg_read(&jc, rs1) : -1;
                            int h2 = (rs2 != 0U && jc.const_kind[rs2] == CONST_NONE) ? jit_get_gpr_hreg_read(&jc, rs2) : -1;
                            if (sh <= 3U && h1 >= 0 && h2 >= 0) {
                                int hd = jit_get_gpr_hreg_write(&jc, rd);
                                int work = (hd >= 0) ? hd : X64_RAX;
                                emit_lea_sib(b, work, h2, h1, (int)sh, 0);
                                if (omit_ext[i]) emit_mov_r32_r32(b, work, work);
                                else             emit_movsxd_r64_r32(b, work, work);
                                if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), work);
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
                                int hd = jit_get_gpr_hreg_write(&jc, rd);
                                int work = (hd >= 0) ? hd : X64_RAX;
                                if (!omit_ext[i]) {
                                    emit_movsxd_r64_r32(b, work, X64_RAX);
                                } else if (work != X64_RAX) {
                                    emit_mov_r32_r32(b, work, X64_RAX);
                                }
                                if (hd < 0) emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), work);
                            }
                        }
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


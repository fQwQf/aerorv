/* Multi-ISA Pass-1 trace builder, Pass-1.5 IR optimizer & TB tiering/chaining driver. */
static inline uint32_t jit_phys_hash(uint64_t pa_pc, uint32_t flags) {
    uint64_t x = (pa_pc >> 1) ^ (pa_pc >> 17) ^ ((uint64_t)flags * 2654435761ULL);
    return (uint32_t)(x & RV_JIT_PHYS_HT_MASK);
}

/* Resolve 4 KiB physical host page for instruction fetch at `va`.
 * Returns true on success with exact physical PC `out_pa`, host 4 KiB page base `out_host_page`,
 * 4 KiB physical RAM page index `out_ram_page_4k`, and readable byte limit `out_limit_4k`.
 * When `out_is_zero_page != NULL`, an unallocated sparse RAM page succeeds with `*out_is_zero_page = true`
 * and `*out_host_page = NULL` (used for 0xFFE cross-page high16 fetch where 0x0000 high16 can be valid!).
 * On failure, populates exact `*out_trap_cause` and `*out_trap_tval` matching `fetch_insn()`.
 */
static bool jit_resolve_fetch_page(aerovm_cpu_t *ctx, uint64_t va, uint32_t flags,
                                   uint64_t *out_pa, const uint8_t **out_host_page,
                                   uint32_t *out_ram_page_4k, uint32_t *out_limit_4k,
                                   bool *out_is_zero_page,
                                   uint64_t *out_trap_cause, uint64_t *out_trap_tval) {
    if (out_is_zero_page != NULL) {
        *out_is_zero_page = false;
    }
    aerovm_vm_core_t *m = ctx->machine;
    bool fetch_sv39 = ((flags & 3U) != RV_PRIV_M) && ((flags & TB_FLAG_SV39) != 0U);
    const aerovm_guest_traits_t *gt = jit_guest_traits(ctx);
    uint64_t pa = 0ULL;
    uint8_t *hp = NULL;
    uint64_t fault_addr = va;

    if (fetch_sv39) {
        if (JIT_UNLIKELY(!rv64_mmu_translate_fetch_ex(ctx, va, &pa, &hp, out_trap_cause, out_trap_tval))) {
            return false;
        }
        fault_addr = gt->mmu_fault_reports_va ? va : pa;
    } else {
        pa = va & gt->direct_phys_mask;
        fault_addr = va;
    }

    uint64_t ram_off = 0ULL;
    bool in_ram = (m->ram_size >= 2ULL) && (
        (JIT_LIKELY(m->la64_split_ram == 0U))
            ? ((pa - m->ram_base) <= m->ram_size - 2ULL && (ram_off = pa - m->ram_base, true))
            : ((pa >= m->ram_base && pa <= 0x10000000ULL - 2ULL && (ram_off = pa - m->ram_base, true)) ||
               (pa >= 0x90000000ULL && (pa - 0x90000000ULL) <= (m->ram_size - (0x10000000ULL - m->ram_base)) - 2ULL &&
                (ram_off = (0x10000000ULL - m->ram_base) + (pa - 0x90000000ULL), true))));
    if (JIT_UNLIKELY(!in_ram)) {
        uint32_t pf_slot = 0U, pf_p4k = 0U;
        const uint8_t *pf_hp = rv64_pflash_resolve_read_page(ctx, pa & ~0xFFFULL, &pf_slot, &pf_p4k);
        if (pf_hp != NULL) {
            *out_pa = pa;
            *out_host_page = pf_hp;
            *out_ram_page_4k = RV_JIT_ROM_PAGE_FLAG | (pf_slot << 28) | pf_p4k;
            *out_limit_4k = 4096U;
            return true;
        }
        const uint8_t *aux_hp = rv64_aux_mem_resolve_exec_page(ctx, pa & ~0xFFFULL, &pf_slot, &pf_p4k);
        if (aux_hp != NULL) {
            *out_pa = pa;
            *out_host_page = aux_hp;
            *out_ram_page_4k = RV_JIT_ROM_PAGE_FLAG | ((2U + pf_slot) << 26) | (pf_p4k & 0x03FFFFFFU);
            *out_limit_4k = 4096U;
            return true;
        }
        *out_trap_cause = gt->cause_fetch_access;
        *out_trap_tval = fault_addr;
        return false;
    }

    uint32_t p4k = (uint32_t)(ram_off >> 12);
    if (JIT_UNLIKELY(p4k >= ctx->jit->page_tb_head_len)) {
        *out_trap_cause = gt->cause_fetch_access;
        *out_trap_tval = fault_addr;
        return false;
    }
    uint32_t lim = 4096U;
    uint64_t avail = m->ram_size - (ram_off & ~0xFFFULL);
    if (avail < 4096ULL) {
        lim = (uint32_t)avail;
    }
    if (hp == NULL) {
        const uint8_t *page64 = __atomic_load_n(&m->pages[(uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        if (JIT_UNLIKELY(page64 == NULL)) {
            if (out_is_zero_page != NULL) {
                *out_is_zero_page = true;
                *out_pa = pa;
                *out_host_page = NULL;
                *out_ram_page_4k = p4k;
                *out_limit_4k = lim;
                return true;
            }
            *out_trap_cause = gt->cause_illegal_insn;
            *out_trap_tval = 0ULL;
            return false;
        }
        hp = (uint8_t *)(uintptr_t)(page64 + (ram_off & 0xF000ULL));
    }
    *out_pa = pa;
    *out_host_page = hp;
    *out_ram_page_4k = p4k;
    *out_limit_4k = lim;
    return true;
}


static inline uint32_t jit_ss_index(uint64_t start_pa, uint32_t flags, uint16_t limit) {
    uint64_t h = (start_pa >> 1) ^ (start_pa >> 13) ^
                 ((uint64_t)flags * 2654435761ULL) ^
                 ((uint64_t)limit * 2246822519ULL);
    return (uint32_t)(h & RV_JIT_SS_MASK);
}

static bool jit_compile_tb_core(aerovm_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                const uint8_t *host_page, uint32_t ram_page_4k,
                                uint32_t limit_4k, uint32_t flags, uint16_t max_insns,
                                bool is_single_step,
                                rv64_tb_t **out_tb, uint8_t **out_ss_code,
                                uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_jit_state_t *hart_jit = ctx->jit;
    rv64_jit_state_t *jit = (hart_jit->shared_owner != NULL) ? hart_jit->shared_owner : hart_jit;

    if (out_tb != NULL) *out_tb = NULL;
    if (out_ss_code != NULL) *out_ss_code = NULL;
    if (out_fetch_cause != NULL) *out_fetch_cause = 0ULL;
    if (out_fetch_tval != NULL) *out_fetch_tval = 0ULL;

    if (max_insns > jit->max_tb_insns) {
        max_insns = jit->max_tb_insns;
    }
    if (!is_single_step) {
        uint32_t next_off = (jit->code_used + 15U) & ~15U;
        if (jit->code_used + jit->max_tb_bytes > jit->code_cap ||
            next_off + jit->max_tb_bytes > jit->code_cap ||
            jit->tb_alloc_used >= RV_JIT_MAX_TBS ||
            (hart_jit != jit && hart_jit->tb_alloc_used >= RV_JIT_MAX_TBS)) {
            if (jit->is_shared_smp) rv64_jit_flush_shared_locked(ctx);
            else rv64_jit_flush(ctx);
        }
    }
    bool tb_tier0 = false;
    rv64_tb_t *hot_tb = NULL;
    bool allow_tier0 = jit->supports_tier0 && !is_single_step && (jit->force_tier1 == 0U) &&
                       (max_insns > RV_JIT_TIER0_MAX_INSNS);
    if (allow_tier0) {
        max_insns = RV_JIT_TIER0_MAX_INSNS;
    }
    {
        aerovm_vm_core_t *m_pre = ctx->machine;
        uint64_t my_bit_pre = (1ULL << ctx->hart_id);
        if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U &&
            m_pre != NULL && m_pre->smc_code_page_4k != NULL &&
            ram_page_4k < m_pre->smc_code_page_4k_len) {
            uint64_t prev = __atomic_fetch_or(&m_pre->smc_code_page_4k[ram_page_4k], my_bit_pre, __ATOMIC_SEQ_CST);
            if (prev == 0ULL) {
                rv64_softmmu_mark_code_page(ctx, ram_page_4k);
                if (m_pre->num_harts > 1U) {
                    rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k);
                }
            }
        }
    }

    /* ========================================================================
     * PASS 1: Decode, Trace-Inline Unconditional JAL, Analyze Reg & FP Usage
     * ====================================================================== */
    jit_insn_t insns[AEROVM_JIT_IR_MAX_INSNS];
    uint16_t count = 0U;
    uint64_t cur_pc = start_pc;
    uint64_t page_base_va = start_pc & ~0xFFFULL;
    uint32_t page_off = (uint32_t)(start_pc & 0xFFFULL);
    bool ended_with_term = false;
    bool is_cross_page_tb = false;
    uint32_t ram_page_4k_2 = RV_JIT_NO_PAGE2;
    int inline_jal_budget = is_single_step ? 0 : 4;

    bool tb_uses_fp_flags = false;
    bool tb_writes_fp = false;
    bool tb_has_fp_op = false;
    bool tb_has_vec_op = false;
    bool has_slow_before_first_fp_write = false;
    bool seen_slow_op = false;
    bool seen_status_csr_op = false;
    int slow_op_count = 0;
    const bool is_la64 = JIT_UNLIKELY(ctx->arch == AEROVM_ARCH_LOONGARCH64);

    if (is_la64) {
        while (count < max_insns && page_off + 4U <= limit_4k) {
            uint32_t insn;
            memcpy(&insn, host_page + page_off, 4U);
            bool is_term = false, uses_slow = false, writes_fp = false, is_fp_op = false;
            jit_insn_t cand;
            la64_jit_decode_insn(insn, cur_pc, page_base_va, flags, &cand,
                                 &is_term, &uses_slow, &writes_fp, &is_fp_op);
            if (uses_slow && slow_op_count >= (JIT_MAX_SLOW_STUBS - 4)) {
                break;
            }
            insns[count] = cand;
            jit_insn_t *in = &insns[count];
            if (uses_slow) {
                seen_slow_op = true;
                slow_op_count += (in->opcode == 0x73U && in->f3 == 5U) ? 2 : 1;
            }
            if (writes_fp && !tb_writes_fp) {
                if (seen_slow_op) has_slow_before_first_fp_write = true;
                tb_writes_fp = true;
            }
            if (is_fp_op) tb_has_fp_op = true;
            count++;
            if (in->ikind == IKIND_INLINE && in->opcode == 0x6FU) {
                uint64_t target_pc = cur_pc + (uint64_t)jit_jal_imm_in(in);
                bool already_visited = (target_pc == start_pc);
                if (!already_visited) {
                    for (uint16_t k = 0U; k < count; k++) {
                        if (insns[k].pc == target_pc) { already_visited = true; break; }
                    }
                }
                if (!already_visited && inline_jal_budget > 0 && count + 1U < max_insns &&
                    (target_pc & 3ULL) == 0ULL && (target_pc & ~0xFFFULL) == page_base_va &&
                    (uint32_t)(target_pc & 0xFFFULL) + 4U <= limit_4k) {
                    in->is_inlined_jal = true;
                    in->jal_link_off = (uint16_t)((cur_pc + 4ULL) - page_base_va);
                    inline_jal_budget--;
                    cur_pc = target_pc;
                    page_off = (uint32_t)(target_pc & 0xFFFULL);
                    continue;
                }
                ended_with_term = true;
                break;
            }
            if (is_term) {
                bool trace_fallthrough =
                    !is_single_step &&
                    (in->ikind == IKIND_INLINE && in->opcode == 0x63U &&
                     jit_br_imm_in(in) > 0 && count < max_insns &&
                     count < RV_JIT_TRACE_MAX_INSNS);
                if (!trace_fallthrough) {
                    ended_with_term = true;
                    break;
                }
                seen_slow_op = true;
            }
            cur_pc += 4ULL;
            page_off += 4U;
        }
    } else while (count < max_insns && page_off + 2U <= limit_4k) {
        uint16_t low16;
        memcpy(&low16, host_page + page_off, 2U);
        uint32_t insn = 0U;
        uint32_t insn_len;
        bool compressed_illegal = false;

        if ((low16 & 0x3U) != 0x3U) {
            insn_len = 2U;
            if ((ctx->isa.ext_mask & AEROVM_EXT_C) == 0ULL || !rv64_expand_compressed(low16, &insn)) {
                insn = (uint32_t)low16;
                compressed_illegal = true;
            }
        } else {
            if (page_off + 4U > limit_4k) {
                if (count > 0U) {
                    /* Stop current TB cleanly before 0xFFE / tail; next TB handles straddling insn! */
                    break;
                }
                /* Non-4K RAM tail straddle: pc + 2 is out of RAM -> INSN_ACCESS_FAULT! */
                if (page_off != 0xFFEU || limit_4k != 4096U) {
                    if (out_fetch_cause != NULL) *out_fetch_cause = RV_CAUSE_INSN_ACCESS_FAULT;
                    if (out_fetch_tval != NULL)  *out_fetch_tval = start_pa + 2ULL;
                    return false;
                }
                /* Cross-4KiB-page 4-byte instruction at 0xFFE: fetch high16 from next VA page! */
                uint64_t next_va = page_base_va + 0x1000ULL;
                uint64_t pa2 = 0ULL;
                const uint8_t *hp2 = NULL;
                uint32_t p4k2 = 0U;
                uint32_t lim2 = 0U;
                bool is_zero2 = false;
                uint64_t tc2 = 0ULL, tv2 = 0ULL;
                if (!jit_resolve_fetch_page(ctx, next_va, flags, &pa2, &hp2, &p4k2, &lim2, &is_zero2, &tc2, &tv2) ||
                    lim2 < 2U) {
                    if (out_fetch_cause != NULL) *out_fetch_cause = (tc2 != 0ULL) ? tc2 : RV_CAUSE_INSN_ACCESS_FAULT;
                    if (out_fetch_tval != NULL)  *out_fetch_tval = (tc2 != 0ULL) ? tv2 : pa2;
                    return false;
                }
                if ((p4k2 & RV_JIT_ROM_PAGE_FLAG) == 0U &&
                    ctx->machine != NULL && ctx->machine->smc_code_page_4k != NULL &&
                    p4k2 < ctx->machine->smc_code_page_4k_len) {
                    uint64_t my_bit2 = (1ULL << ctx->hart_id);
                    uint64_t prev2 = __atomic_fetch_or(&ctx->machine->smc_code_page_4k[p4k2], my_bit2, __ATOMIC_SEQ_CST);
                    if (prev2 == 0ULL) {
                        rv64_softmmu_mark_code_page(ctx, p4k2);
                        if (ctx->machine->num_harts > 1U) {
                            rv64_smc_notify_code_page_cross_hart(ctx, p4k2);
                        }
                    }
                }
                uint16_t high16 = 0U;
                if (!is_zero2 && hp2 != NULL) {
                    memcpy(&high16, hp2, 2U);
                }
                insn_len = 4U;
                insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
                is_cross_page_tb = true;
                ram_page_4k_2 = p4k2;
            } else {
                uint16_t high16;
                memcpy(&high16, host_page + page_off + 2U, 2U);
                insn_len = 4U;
                insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
            }
        }

        bool is_term = false, uses_slow = false, uses_fp_flags = false;
        bool writes_fp = false, is_fp_op = false, is_vec_op = false, is_status_csr_op = false;
        uint8_t ikind;
        if (compressed_illegal) {
            ikind = IKIND_ILLEGAL;
            is_term = true;
        } else {
            ikind = jit_classify_insn(ctx, jit, insn, flags, &is_term, &uses_slow,
                                      &uses_fp_flags, &writes_fp, &is_fp_op, &is_vec_op, &is_status_csr_op);
        }

        /* Never mix MSTATUS/SSTATUS/FCSR CSR ops with FP or Vector ops in the same TB! */
        if (is_status_csr_op && (tb_has_fp_op || tb_has_vec_op)) {
            break;
        }
        if ((is_fp_op || is_vec_op) && seen_status_csr_op) {
            break;
        }
        if (uses_slow && slow_op_count >= (JIT_MAX_SLOW_STUBS - 3)) {
            break;
        }

        jit_insn_t *in = &insns[count];
        in->pc = cur_pc;
        in->insn = insn;
        in->page_off = (uint16_t)(cur_pc - page_base_va);
        in->jal_link_off = 0U;
        in->len = (uint8_t)insn_len;
        in->opcode = (uint8_t)(insn & 0x7FU);
        in->rd  = (uint8_t)((insn >> 7) & 0x1FU);
        in->f3  = (uint8_t)((insn >> 12) & 0x7U);
        in->rs1 = (uint8_t)((insn >> 15) & 0x1FU);
        in->rs2 = (uint8_t)((insn >> 20) & 0x1FU);
        in->f7  = (uint8_t)((insn >> 25) & 0x7FU);
        in->rs3 = (uint8_t)((insn >> 27) & 0x1FU);
        in->ikind = ikind;
        in->is_inlined_jal = false;

        if (uses_slow) {
            seen_slow_op = true;
            slow_op_count += (is_vec_op && in->opcode == 0x27U) ? 2 : 1;
        }
        if (writes_fp && !tb_writes_fp) {
            if (seen_slow_op) {
                has_slow_before_first_fp_write = true;
            }
            tb_writes_fp = true;
        }
        if (uses_fp_flags) {
            tb_uses_fp_flags = true;
        }
        if (is_fp_op) {
            tb_has_fp_op = true;
        }
        if (is_vec_op) {
            tb_has_vec_op = true;
        }
        if (is_status_csr_op) {
            seen_status_csr_op = true;
        }

        count++;

        /* Cross-page straddling 0xFFE instruction always executes as a clean 1-insn TB */
        if (is_cross_page_tb) {
            cur_pc += (uint64_t)insn_len;
            ended_with_term = is_term;
            break;
        }

        /* Trace-inlining for same-page unconditional JAL (non-self-loop, non-single-step) */
        if (ikind == IKIND_INLINE && in->opcode == 0x6FU) {
            uint64_t target_pc = cur_pc + (uint64_t)jit_imm_j(insn);
            bool already_visited = (target_pc == start_pc);
            if (!already_visited) {
                for (uint16_t k = 0U; k < count; k++) {
                    if (insns[k].pc == target_pc) {
                        already_visited = true;
                        break;
                    }
                }
            }
            if (!already_visited && inline_jal_budget > 0 && count + 1U < max_insns &&
                (target_pc & 1ULL) == 0ULL && (target_pc & ~0xFFFULL) == page_base_va &&
                (uint32_t)(target_pc & 0xFFFULL) + 2U <= limit_4k) {
                in->is_inlined_jal = true;
                in->jal_link_off = (uint16_t)((cur_pc + (uint64_t)insn_len) - page_base_va);
                inline_jal_budget--;
                cur_pc = target_pc;
                page_off = (uint32_t)(target_pc & 0xFFFULL);
                continue;
            }
            ended_with_term = true;
            break;
        }

        if (is_term) {
            /* Unified Superblock Tracing: keep decoding the fall-through path
             * of a forward conditional branch in this TB on both x86-64 and
             * AArch64. Taken exits are emitted out-of-line, eliminating TB
             * boundaries across hot fall-through guards and multi-exit loops. */
            const uint16_t trace_cap = RV_JIT_TRACE_MAX_INSNS;
            bool trace_fallthrough =
                !is_single_step &&
                (ikind == IKIND_INLINE && in->opcode == 0x63U &&
                 jit_imm_b(insn) > 0 && count < max_insns &&
                 count < trace_cap);
            if (!trace_fallthrough) {
                ended_with_term = true;
                break;
            }
            /* A mid-TB taken branch can exit before a later FP write on iter 0! */
            seen_slow_op = true;
        }

        cur_pc += (uint64_t)insn_len;
        page_off += insn_len;
    }

    if (count == 0U) {
        return false;
    }
    if (allow_tier0) {
        tb_tier0 = (count == RV_JIT_TIER0_MAX_INSNS) && !ended_with_term;
        if (tb_tier0 && jit->tb_alloc_used < RV_JIT_MAX_TBS) {
            hot_tb = &jit->tb_pool[jit->tb_alloc_used];
        } else {
            tb_tier0 = false;
        }
    }

    /* Detect Self-Loop TB (never for cross-page 0xFFE; backends with allow_tail_self_loop
     * may loop in partial-tail TBs to consume remaining budget in one dispatch). */
    bool is_self_loop = false;
    if (!is_cross_page_tb && (jit->allow_tail_self_loop || !is_single_step)) {
        const jit_insn_t *last = &insns[count - 1U];
        if (last->ikind == IKIND_INLINE && last->opcode == 0x63U) {
            uint64_t taken_pc = last->pc + (uint64_t)jit_br_imm_in(last);
            if (taken_pc == start_pc) {
                is_self_loop = true;
            }
        } else if (last->ikind == IKIND_INLINE && last->opcode == 0x6FU && !last->is_inlined_jal) {
            uint64_t target_pc = last->pc + (uint64_t)jit_jal_imm_in(last);
            if (target_pc == start_pc) {
                is_self_loop = true;
            }
        }
    }

    /* Rank guest GPR usage (x1..x31) and Double-FP usage (f0..f31) */
    uint16_t gpr_score[32];
    bool     gpr_written[32];
    uint16_t fpr_d_score[32];
    bool     fpr_d_written[32];
    bool     fpr_used_s[32];
    memset(gpr_score, 0, sizeof(gpr_score));
    memset(gpr_written, 0, sizeof(gpr_written));
    if (tb_has_fp_op || !jit->backend_is_builtin) {
        memset(fpr_d_score, 0, sizeof(fpr_d_score));
        memset(fpr_d_written, 0, sizeof(fpr_d_written));
        memset(fpr_used_s, 0, sizeof(fpr_used_s));
    }

    uint64_t tb_traits = 0ULL;
    uint32_t load_clobber_mask = 0U;
    uint32_t trait_imm_shifts = 0U;
    uint32_t trait_loads = 0U;
    uint32_t trait_stores = 0U;
    uint32_t trait_alu_imm = 0U;
    bool trait_has_zext_w = false;
    if (is_self_loop) tb_traits |= AEROVM_JIT_TRAIT_SELF_LOOP;
    if (count >= 2U)  tb_traits |= AEROVM_JIT_TRAIT_LEN_GE_2;
    if (count >= 3U)  tb_traits |= AEROVM_JIT_TRAIT_LEN_GE_3;

    for (uint16_t i = 0U; i < count; i++) {
        const jit_insn_t *in = &insns[i];
        if (in->ikind == IKIND_ILLEGAL || in->ikind == IKIND_SYS_HELPER) {
            if (in->opcode == 0x0BU || in->opcode == 0x2BU ||
                in->opcode == 0x5BU || in->opcode == 0x7BU) {
                tb_traits |= AEROVM_JIT_TRAIT_CUSTOM_OP;
            }
            continue;
        }
        uint32_t op = in->opcode;
        switch (op) {
            case 0x37U:
                tb_traits |= AEROVM_JIT_TRAIT_WORD_PROD;
                if (in->rd) { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x17U:
                if (in->rd) { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x13U:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                if (in->f3 == 1U || in->f3 == 5U) {
                    trait_imm_shifts++;
                } else {
                    if (in->f3 == 0U || in->f3 == 4U || in->f3 == 6U || in->f3 == 7U) {
                        trait_alu_imm++;
                    }
                    if (in->f3 == 4U && in->jal_link_off == 0U && (in->insn >> 20) == 0xFFFU) {
                        tb_traits |= AEROVM_JIT_TRAIT_NOT_IMM;
                    }
                }
                break;
            case 0x1BU:
                tb_traits |= AEROVM_JIT_TRAIT_WORD_PROD;
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                if (in->f3 == 1U || in->f3 == 5U) {
                    trait_imm_shifts++;
                } else if (in->f3 == 0U) {
                    trait_alu_imm++;
                }
                break;
            case 0x33U:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                if (in->f7 == 0x01U && in->f3 == 0U) tb_traits |= AEROVM_JIT_TRAIT_MUL;
                break;
            case 0x3BU:
                tb_traits |= AEROVM_JIT_TRAIT_WORD_PROD;
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                if (in->f7 == 0x01U && in->f3 == 0U) tb_traits |= AEROVM_JIT_TRAIT_MUL;
                else if (in->f7 == 0x04U && in->f3 == 0U && in->rs2 == 0U && in->jal_link_off == 0U) trait_has_zext_w = true;
                break;
            case 0x03U:
                trait_loads++;
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->jal_link_off == 2U && in->rs3) gpr_score[in->rs3] += 2U;
                if (in->rd)  {
                    gpr_score[in->rd] += 2U;
                    gpr_written[in->rd] = true;
                    load_clobber_mask |= (1U << in->rd);
                }
                break;
            case 0x23U:
                trait_stores++;
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->jal_link_off == 2U && in->rs3) gpr_score[in->rs3] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                break;
            case 0x2FU:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                break;
            case 0x63U:
                if (in->rs1) gpr_score[in->rs1] += 3U;
                if (in->rs2) gpr_score[in->rs2] += 3U;
                break;
            case 0x6FU:
                if (in->rd)  { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x67U:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rd)  { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x07U:
                if (in->f3 == 2U || in->f3 == 3U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                    if (in->jal_link_off == 2U && in->rs3) gpr_score[in->rs3] += 2U;
                    if (in->f3 == 2U) fpr_used_s[in->rd] = true;
                    else { fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true; }
                } else {
                    if (in->rs1) gpr_score[in->rs1] += 3U;
                    if (((in->insn >> 26) & 3U) == 2U && in->rs2) gpr_score[in->rs2] += 2U;
                }
                break;
            case 0x27U:
                if (in->f3 == 2U || in->f3 == 3U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                    if (in->jal_link_off == 2U && in->rs3) gpr_score[in->rs3] += 2U;
                    if (in->f3 == 2U) fpr_used_s[in->rs2] = true;
                    else fpr_d_score[in->rs2] += 2U;
                } else {
                    if (in->rs1) gpr_score[in->rs1] += 3U;
                    if (((in->insn >> 26) & 3U) == 2U && in->rs2) gpr_score[in->rs2] += 2U;
                }
                break;
            case 0x57U:
                if (in->f3 == 7U) {
                    if ((in->insn & 0xC0000000U) != 0xC0000000U && in->rs1) gpr_score[in->rs1] += 3U;
                    if ((in->insn >> 25) == 0x40U && in->rs2) gpr_score[in->rs2] += 2U;
                    if (in->rd) { gpr_score[in->rd] += 3U; gpr_written[in->rd] = true; }
                } else if (in->f3 == 4U || in->f3 == 6U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                } else if (in->f3 == 2U && ((in->insn >> 26) & 0x3FU) == 0x10U) {
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (in->f3 == 1U && ((in->insn >> 26) & 0x3FU) == 0x10U) {
                    fpr_used_s[in->rd] = true;
                } else if (in->f3 == 5U) {
                    fpr_used_s[in->rs1] = true;
                }
                break;
            case 0x43U: case 0x47U: case 0x4BU: case 0x4FU: {
                uint32_t fmt = (in->insn >> 25) & 0x3U;
                if (fmt == 0U) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rs2] = true;
                    fpr_used_s[in->rs3] = true; fpr_used_s[in->rd]  = true;
                } else {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rs2] += 2U;
                    fpr_d_score[in->rs3] += 2U; fpr_d_score[in->rd]  += 2U;
                    fpr_d_written[in->rd] = true;
                }
                break;
            }
            case 0x53U: {
                uint32_t f7 = in->f7;
                if (f7 == 0x00U || f7 == 0x04U || f7 == 0x08U || f7 == 0x0CU || f7 == 0x10U || f7 == 0x14U) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rs2] = true; fpr_used_s[in->rd] = true;
                } else if (f7 == 0x2CU) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rd] = true;
                } else if (f7 == 0x20U) { /* FCVT.S.D */
                    fpr_d_score[in->rs1] += 2U; fpr_used_s[in->rd] = true;
                } else if (f7 == 0x21U) { /* FCVT.D.S */
                    fpr_used_s[in->rs1] = true;
                    fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true;
                } else if (f7 == 0x50U) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rs2] = true;
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (f7 == 0x60U || f7 == 0x70U) {
                    fpr_used_s[in->rs1] = true;
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (f7 == 0x68U || f7 == 0x78U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                    fpr_used_s[in->rd] = true;
                } else if (f7 == 0x01U || f7 == 0x05U || f7 == 0x09U || f7 == 0x0DU || f7 == 0x11U || f7 == 0x15U) {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rs2] += 2U;
                    fpr_d_score[in->rd]  += 2U; fpr_d_written[in->rd] = true;
                } else if (f7 == 0x2DU) {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rd] += 2U;
                    fpr_d_written[in->rd] = true;
                } else if (f7 == 0x51U) {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rs2] += 2U;
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (f7 == 0x52U) {
                    fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rs2] += 2U;
                } else if (f7 == 0x54U) {
                    fpr_used_s[in->rs1] = true; fpr_used_s[in->rs2] = true;
                } else if (f7 == 0x56U) {
                    uint32_t sub = in->rs3;
                    if (sub == 0U)      { fpr_used_s[in->rs1] = true; fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true; }
                    else if (sub == 1U || sub == 3U || sub == 9U || sub == 11U || sub == 29U || sub == 31U) {
                        fpr_d_score[in->rs1] += 2U; fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true;
                    } else if (sub == 2U || sub == 5U) {
                        fpr_d_score[in->rs1] += 2U; fpr_used_s[in->rd] = true;
                    } else if (sub == 7U) {
                        fpr_used_s[in->rs1] = true; fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true;
                    } else if (sub >= 12U && sub <= 27U) {
                        uint32_t k = sub - 12U;
                        if ((k & 1U) != 0U) fpr_d_score[in->rs1] += 2U;
                        else                fpr_used_s[in->rs1] = true;
                        if ((k & 2U) != 0U) { fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true; }
                        else                fpr_used_s[in->rd] = true;
                    } else {
                        fpr_used_s[in->rs1] = true; fpr_used_s[in->rd] = true;
                    }
                } else if (f7 == 0x61U || f7 == 0x71U) {
                    fpr_d_score[in->rs1] += 2U;
                    if (in->rd) { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                } else if (f7 == 0x69U || f7 == 0x79U) {
                    if (in->rs1) gpr_score[in->rs1] += 2U;
                    fpr_d_score[in->rd] += 2U; fpr_d_written[in->rd] = true;
                }
                break;
            }
            case 0x73U:
                if (in->f3 == 0U) {
                    if (in->f7 == 0x09U && in->rs1 != 0U) {
                        gpr_score[in->rs1] += 2U;
                    }
                } else {
                    if ((in->f3 == 1U || in->f3 == 2U || in->f3 == 3U || in->f3 == 5U ||
                         (in->jal_link_off != 0U && (in->f3 == 6U || in->f3 == 7U))) && in->rs1 != 0U) {
                        gpr_score[in->rs1] += 2U;
                    }
                    if (in->jal_link_off != 0U && (in->f3 == 3U || in->f3 == 5U || in->f3 == 7U) && in->rs2 != 0U) {
                        gpr_score[in->rs2] += 2U;
                    }
                    if (in->f3 == 4U && in->rs1 != 0U) {
                        gpr_score[in->rs1] += 2U;
                        gpr_written[in->rs1] = true;
                    }
                    if (in->rd != 0U) {
                        gpr_score[in->rd] += 2U;
                        gpr_written[in->rd] = true;
                    }
                }
                break;
            default:
                break;
        }
    }

    uint32_t tb_start_off;
    uint32_t tb_buf_cap;
    if (is_single_step) {
        if (jit->ss_code_used + RV_JIT_SS_MAX_TB_BYTES > RV_JIT_SS_CODE_CAP) {
            if (jit->is_shared_smp) rv64_jit_qsbr_begin(ctx);
            jit->ss_code_used = 0U;
            memset(jit->ss_table, 0, RV_JIT_SS_SIZE * sizeof(rv64_ss_tb_t));
            if (jit->is_shared_smp) rv64_jit_qsbr_end(ctx);
        }
        tb_start_off = jit->ss_code_base + ((jit->ss_code_used + 15U) & ~15U);
        tb_buf_cap = jit->ss_code_base + RV_JIT_SS_CODE_CAP;
    } else {
        if (jit->code_used + jit->max_tb_bytes > jit->code_cap || jit->tb_alloc_used >= RV_JIT_MAX_TBS) {
            if (jit->is_shared_smp) rv64_jit_flush_shared_locked(ctx);
            else rv64_jit_flush(ctx);
        }
        tb_start_off = (jit->code_used + 15U) & ~15U;
        if (tb_start_off + jit->max_tb_bytes > jit->code_cap) {
            if (jit->is_shared_smp) rv64_jit_flush_shared_locked(ctx);
            else rv64_jit_flush(ctx);
            tb_start_off = (jit->code_used + 15U) & ~15U;
        }
        tb_buf_cap = jit->code_cap;
    }

    if (trait_imm_shifts >= 1U) tb_traits |= AEROVM_JIT_TRAIT_IMM_SHIFT1;
    if (trait_imm_shifts >= 2U) tb_traits |= AEROVM_JIT_TRAIT_IMM_SHIFT2;
    if ((trait_imm_shifts >= 2U && count >= 3U) || (trait_has_zext_w && count >= 2U)) tb_traits |= AEROVM_JIT_TRAIT_SCALED_ADDR;
    if (trait_loads >= 2U)      tb_traits |= AEROVM_JIT_TRAIT_MULTI_LOAD;
    if (trait_stores >= 2U)     tb_traits |= AEROVM_JIT_TRAIT_MULTI_STORE;
    if (trait_alu_imm >= 2U)    tb_traits |= AEROVM_JIT_TRAIT_ALU_IMM2;

    {
        uint32_t gmask = 0U;
        uint16_t gfloor = is_self_loop ? 1U : 3U;
        for (uint32_t g = 1U; g < 32U; g++) {
            if (gpr_score[g] >= gfloor) gmask |= (1U << g);
        }
        jit->compile_gpr_mask = gmask;
        jit->compile_has_fp_op = tb_has_fp_op;
        uint32_t fmask = 0U;
        if (tb_has_fp_op) {
            uint16_t ffloor = is_self_loop ? 1U : 4U;
            for (uint32_t f = 0U; f < 32U; f++) {
                if (!fpr_used_s[f] && fpr_d_score[f] >= ffloor) fmask |= (1U << f);
            }
        }
        jit->compile_fpr_d_mask = fmask;
    }

    jit_tb_front_t front;
    front.insns = insns;
    front.count = count;
    front.start_pc = start_pc;
    front.cur_pc = cur_pc;
    front.page_base_va = page_base_va;
    front.ram_page_4k = ram_page_4k;
    front.flags = flags;
    front.load_clobber_mask = load_clobber_mask;
    front.tb_traits = tb_traits;
    front.compile_vtype_hint = ctx->vtype;
    front.tb_traits_valid = true;
    front.ended_with_term = ended_with_term;
    front.is_cross_page_tb = is_cross_page_tb;
    front.is_self_loop = is_self_loop;
    front.is_single_step = is_single_step;
    front.tb_uses_fp_flags = tb_uses_fp_flags;
    front.tb_writes_fp = tb_writes_fp;
    front.has_slow_before_first_fp_write = has_slow_before_first_fp_write;
    front.gpr_score = gpr_score;
    front.gpr_written = gpr_written;
    front.fpr_d_score = fpr_d_score;
    front.fpr_d_written = fpr_d_written;
    front.fpr_used_s = fpr_used_s;
    front.hot_tb_ptr = hot_tb;

    uint32_t tb_end_off;
#if RV_JIT_A64
    if (JIT_LIKELY(jit->backend_is_builtin)) {
        tb_end_off = a64_compile(jit, ctx, &front, tb_start_off, tb_buf_cap, tb_tier0);
    } else
#elif RV_JIT_X64
    if (JIT_LIKELY(jit->backend_is_builtin)) {
        tb_end_off = x64_compile(jit, ctx, &front, tb_start_off, tb_buf_cap);
    } else
#endif
    {
        tb_end_off = jit->backend->compile_tb(&jit->arena, jit->backend_priv, ctx,
                                               &front, tb_start_off, tb_buf_cap,
                                               tb_tier0, jit->backend->backend_user);
    }
    if (!tb_end_off) return false;
    /* Mark shared physical code page hart-bitmask for cross-hart SMC invalidation! */
    aerovm_vm_core_t *m = ctx->machine;
    uint64_t my_hart_bit = (1ULL << ctx->hart_id);
    if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U) {
        if (m->smc_code_page_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
            uint64_t prev = __atomic_fetch_or(&m->smc_code_page_4k[ram_page_4k], my_hart_bit, __ATOMIC_SEQ_CST);
            if (prev == 0ULL) {
                rv64_softmmu_mark_code_page(ctx, ram_page_4k);
                if (m->num_harts > 1U) {
                    rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k);
                }
            }
        }
    } else {
        uint32_t pf_slot = (ram_page_4k >> 28) & 0x7U;
        if (pf_slot < RV_MAX_PFLASH_SLOTS) {
            __atomic_fetch_or(&m->pflash[pf_slot].has_jit_tb, my_hart_bit, __ATOMIC_SEQ_CST);
        }
    }
    if (is_cross_page_tb && ram_page_4k_2 != ram_page_4k) {
        if ((ram_page_4k_2 & RV_JIT_ROM_PAGE_FLAG) == 0U) {
            if (m->smc_code_page_4k != NULL && ram_page_4k_2 < m->smc_code_page_4k_len) {
                uint64_t prev2 = __atomic_fetch_or(&m->smc_code_page_4k[ram_page_4k_2], my_hart_bit, __ATOMIC_SEQ_CST);
                if (prev2 == 0ULL) {
                    rv64_softmmu_mark_code_page(ctx, ram_page_4k_2);
                    if (m->num_harts > 1U) {
                        rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k_2);
                    }
                }
            }
        } else {
            uint32_t pf_slot2 = (ram_page_4k_2 >> 28) & 0x7U;
            if (pf_slot2 < RV_MAX_PFLASH_SLOTS) {
                __atomic_fetch_or(&m->pflash[pf_slot2].has_jit_tb, my_hart_bit, __ATOMIC_SEQ_CST);
            }
        }
    }

    if (is_single_step) {
        jit->ss_code_used = tb_end_off - jit->ss_code_base;
        uint32_t ss_idx = jit_ss_index(start_pa, flags, max_insns);
        rv64_ss_tb_t *ss = &jit->ss_table[ss_idx];
        ss->pa_pc = start_pa;
        ss->code = jit->code_buf + tb_start_off;
        ss->flags = flags;
        ss->pa_page1 = ram_page_4k;
        ss->pa_page2 = is_cross_page_tb ? ram_page_4k_2 : RV_JIT_NO_PAGE2;
        ss->insn_count = count;
        ss->limit = max_insns;
        ss->smc_gen = jit->smc_gen;
        ss->valid = 1U;
        if (hart_jit != jit) {
            hart_jit->ss_code_used = jit->ss_code_used;
        }
        if (out_ss_code != NULL) {
            *out_ss_code = ss->code;
        }
        return true;
    }

    /* Commit compiled VA-independent TB into Physical-PC pool, hash table & per-page lists */
    jit->code_used = tb_end_off;
    int32_t tid = (int32_t)(jit->tb_alloc_used++);
    rv64_tb_t *tb = &jit->tb_pool[tid];
    tb->pa_pc = start_pa;
    tb->code = jit->code_buf + tb_start_off;
    tb->flags = flags;
    tb->pa_page1 = ram_page_4k;
    tb->pa_page2 = is_cross_page_tb ? ram_page_4k_2 : RV_JIT_NO_PAGE2;
    tb->insn_count = count;
    tb->tier = tb_tier0 ? 0U : 1U;
    tb->hot_hits = 0U;
    tb->l1_slot_meta = jit->is_shared_smp ? 1U : 0U;

    if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U) {
        tb->next_on_page1 = jit->page_tb_head[ram_page_4k];
        jit->page_tb_head[ram_page_4k] = tid;
    } else {
        tb->next_on_page1 = -1;
    }
    tb->next_on_page2 = -1;

    if (is_cross_page_tb && ram_page_4k_2 != ram_page_4k) {
        if ((ram_page_4k_2 & RV_JIT_ROM_PAGE_FLAG) == 0U) {
            tb->next_on_page2 = jit->page_tb_head[ram_page_4k_2];
            jit->page_tb_head[ram_page_4k_2] = tid;
        }
    }

    uint32_t h = jit_phys_hash(start_pa, flags);
    tb->next_in_ht = __atomic_load_n(&jit->phys_ht_head[h], __ATOMIC_RELAXED);
    __atomic_store_n(&tb->valid, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&jit->phys_ht_head[h], tid, __ATOMIC_RELEASE);

    jit->compiled_blocks++;
    jit->total_compiled_blocks++;
    if (hart_jit != jit) {
        hart_jit->compiled_blocks++;
        hart_jit->total_compiled_blocks++;
        hart_jit->tb_alloc_used = jit->tb_alloc_used;
        hart_jit->code_used = jit->code_used;
        hart_jit->flush_gen = __atomic_load_n(&jit->flush_gen, __ATOMIC_RELAXED);
        hart_jit->smc_gen = __atomic_load_n(&jit->smc_gen, __ATOMIC_RELAXED);
    }
    if (out_tb != NULL) {
        *out_tb = tb;
    }
    return true;
}

static rv64_tb_t *jit_compile_tb(aerovm_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                 const uint8_t *host_page, uint32_t ram_page_4k,
                                 uint32_t limit_4k, uint32_t flags,
                                 uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_jit_state_t *jit = ctx->jit;
    rv64_tb_t *tb = NULL;
    if (jit->shared_owner != NULL) {
        rv64_jit_state_t *sh = jit->shared_owner;
        aerovm_vm_core_t *m = ctx->machine;
        smp_jit_lock_acquire(ctx, m);
        /* Double-checked physical hash table lookup: avoid duplicate compilation if
         * another hart just compiled (start_pa, flags) while we waited! */
        uint32_t h = jit_phys_hash(start_pa, flags);
        for (int32_t tid = __atomic_load_n(&sh->phys_ht_head[h], __ATOMIC_ACQUIRE);
             tid >= 0; tid = sh->tb_pool[tid].next_in_ht) {
            rv64_tb_t *cand = &sh->tb_pool[tid];
            if (!__atomic_load_n(&cand->valid, __ATOMIC_ACQUIRE) ||
                cand->pa_pc != start_pa || cand->flags != flags) {
                continue;
            }
            if (JIT_UNLIKELY(cand->pa_page2 != RV_JIT_NO_PAGE2)) {
                uint64_t next_va = (start_pc & ~0xFFFULL) + 0x1000ULL;
                uint64_t pa2 = 0ULL, tc2 = 0ULL, tv2 = 0ULL;
                const uint8_t *hp2 = NULL;
                uint32_t p4k2 = 0U, lim2 = 0U;
                bool is_zero2 = false;
                if (!jit_resolve_fetch_page(ctx, next_va, flags, &pa2, &hp2, &p4k2, &lim2, &is_zero2, &tc2, &tv2) ||
                    lim2 < 2U || p4k2 != cand->pa_page2) {
                    continue;
                }
            }
            jit->tb_alloc_used = sh->tb_alloc_used;
            jit->code_used = sh->code_used;
            smp_jit_lock_release(m);
            return cand;
        }
        if (jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                                sh->max_tb_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval)) {
            smp_jit_lock_release(m);
            return tb;
        }
        if (out_fetch_cause != NULL && *out_fetch_cause != 0ULL) {
            smp_jit_lock_release(m);
            return NULL;
        }
        (void)jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                                  sh->retry_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval);
        smp_jit_lock_release(m);
        return tb;
    }
    if (jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                            jit->max_tb_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval)) {
        return tb;
    }
    if (out_fetch_cause != NULL && *out_fetch_cause != 0ULL) {
        return NULL;
    }
    (void)jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                              jit->retry_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval);
    return tb;
}

/* Promote a hot Tier-0 physical TB to a full Tier-1 TB. */
static void jit_tier_upgrade(aerovm_cpu_t *ctx, uint64_t va) {
    rv64_jit_state_t *jit = ctx->jit;
    if (JIT_UNLIKELY(jit == NULL || va == 0ULL)) return;
    uint32_t flags = jit_compute_flags(ctx);
    uint64_t pa = 0ULL, tc = 0ULL, tv = 0ULL;
    const uint8_t *hp = NULL;
    uint32_t p4k = 0U, lim = 0U;
    bool zero = false;
    if (!jit_resolve_fetch_page(ctx, va, flags, &pa, &hp, &p4k, &lim, &zero, &tc, &tv)) return;
    rv64_tb_t *old_tb = NULL;
    uint32_t h = jit_phys_hash(pa, flags);
    for (int32_t tid = jit->phys_ht_head[h]; tid >= 0; tid = jit->tb_pool[tid].next_in_ht) {
        rv64_tb_t *cand = &jit->tb_pool[tid];
        if (cand->valid && cand->pa_pc == pa && cand->flags == flags && cand->tier == 0U) {
            old_tb = cand;
            break;
        }
    }
    if (old_tb == NULL) return;
    uint64_t old_flush_gen = jit->flush_gen;
    jit->force_tier1 = 1U;
    rv64_tb_t *new_tb = NULL;
    bool ok = jit_compile_tb_core(ctx, va, pa, hp, p4k, lim, flags, jit->max_tb_insns,
                                  false, &new_tb, NULL, &tc, &tv);
    jit->force_tier1 = 0U;
    if (!ok || new_tb == NULL) return;
    if (jit->flush_gen != old_flush_gen) return;
    uint32_t old_off = (uint32_t)(old_tb->code - jit->code_buf);
    uint32_t new_off = (uint32_t)(new_tb->code - jit->code_buf);
    jit_dispatch_set_chain(jit, old_off + (uint32_t)jit->tier0_entry_patch_disp, new_off);
}

static uint8_t *jit_get_or_compile_ss_tb(aerovm_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                         const uint8_t *host_page, uint32_t ram_page_4k,
                                         uint32_t limit_4k, uint32_t base_flags,
                                         int64_t budget_limit,
                                         uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_jit_state_t *hart_jit = ctx->jit;
    rv64_jit_state_t *jit = (hart_jit->shared_owner != NULL) ? hart_jit->shared_owner : hart_jit;
    bool locked_ss = (hart_jit->shared_owner != NULL);
    if (locked_ss) smp_jit_lock_acquire(ctx, ctx->machine);
    uint32_t ss_flags = base_flags;
    uint32_t want = (budget_limit > 0) ? (uint32_t)budget_limit : 1U;
    if (want > jit->max_tb_insns) {
        want = jit->max_tb_insns;
    }
    if (want > RV_JIT_TAIL_MAX_INSNS) {
        want = RV_JIT_TAIL_MAX_INSNS;
    }
    for (;;) {
        uint32_t ss_idx = jit_ss_index(start_pa, ss_flags, (uint16_t)want);
        rv64_ss_tb_t *ss = &jit->ss_table[ss_idx];
        if (ss->valid && ss->smc_gen == jit->smc_gen && ss->pa_pc == start_pa &&
            ss->flags == ss_flags && ss->limit == (uint16_t)want) {
            bool ok = true;
            if (JIT_UNLIKELY(ss->pa_page2 != RV_JIT_NO_PAGE2)) {
                uint64_t next_va = (start_pc & ~0xFFFULL) + 0x1000ULL;
                uint64_t pa2 = 0ULL;
                const uint8_t *hp2 = NULL;
                uint32_t p4k2 = 0U, lim2 = 0U;
                bool is_zero2 = false;
                uint64_t tc2 = 0ULL, tv2 = 0ULL;
                if (!jit_resolve_fetch_page(ctx, next_va, base_flags, &pa2, &hp2, &p4k2, &lim2, &is_zero2, &tc2, &tv2) ||
                    lim2 < 2U || p4k2 != ss->pa_page2) {
                    ok = false;
                }
            }
            if (ok) {
                uint8_t *res_code = ss->code;
                if (locked_ss) smp_jit_lock_release(ctx->machine);
                return res_code;
            }
        }
        uint8_t *code = NULL;
        if (jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, ss_flags,
                                (uint16_t)want, true, NULL, &code, out_fetch_cause, out_fetch_tval)) {
            if (locked_ss) smp_jit_lock_release(ctx->machine);
            return code;
        }
        if ((out_fetch_cause != NULL && *out_fetch_cause != 0ULL) || want == 1U) {
            if (locked_ss) smp_jit_lock_release(ctx->machine);
            return NULL;
        }
        want = 1U;
    }
}

static inline bool jit_deliver_fetch_trap(aerovm_cpu_t *ctx, uint64_t cause, uint64_t tval, int64_t *budget_io) {
    int tres = rv64_jit_handle_trap_raw(ctx, cause, tval);
    if (tres == RV_EXIT_UNHANDLED_TRAP) {
        ctx->jit_exit_code = RV_EXIT_UNHANDLED_TRAP;
        return false;
    }
    ctx->mcycle--;
    ctx->minstret--;
    (*budget_io)--;
    ctx->jit_flags_dirty = 1U;
    return true;
}

/* Also used on budget exhaustion: never carry a fence into the next slice.
 * A64 spills rs2 before exit. x64 uses the all-ASID encodings (1 and 2). */
static inline void jit_apply_sfence(aerovm_cpu_t *ctx) {
    uint8_t pending = ctx->jit_sfence_pending;
    ctx->jit_sfence_pending = 0U;
    unsigned rs2 = pending >> 2;
    uint64_t asid = ctx->regs[rs2] & 0xffffU;
    if ((pending & 3U) == 1U) {
        if (rs2) {
            rv64_tlb_flush_asid(ctx, asid);
            rv64_jit_invalidate_va_asid(ctx, asid);
            return;
        }
        rv64_tlb_flush_all(ctx);
    } else {
        uint64_t va = ctx->jit_sfence_va;
        bool all = rs2 ? rv64_tlb_flush_va_asid(ctx, va, asid) : rv64_tlb_flush_va(ctx, va);
        if (!all) {
            rv64_jit_invalidate_va_page(ctx, va);
            return;
        }
    }
    rv64_jit_invalidate_va_cache(ctx);
}

static inline void jit_observe_sv39_page_va(aerovm_cpu_t *ctx, rv64_jit_state_t *jit,
                                            uint32_t pa_page, uint64_t cur_vp,
                                            uint32_t *pending_patch_off_io) {
    if ((pa_page & RV_JIT_ROM_PAGE_FLAG) != 0U || pa_page >= jit->page_tb_head_len ||
        jit->page_va == NULL) {
        return;
    }
    rv64_page_va_t *pva = &jit->page_va[pa_page];
    if (pva->tag != ctx->jit_l1_tag) {
        pva->tag = ctx->jit_l1_tag;
        pva->va_page = cur_vp;
    } else if (pva->va_page != cur_vp) {
        if (pva->va_page != RV_VA_PAGE_ALIASED) {
            pva->va_page = RV_VA_PAGE_ALIASED;
            jit_unlink_cross_chains(jit);
            if (pending_patch_off_io != NULL) {
                *pending_patch_off_io = 0U;
            }
        }
    }
}

static void jit_try_patch_chain(aerovm_cpu_t *ctx, rv64_jit_state_t *jit,
                                uint32_t pending_patch_off, uint32_t pending_patch_flags,
                                uint32_t pending_patch_pa_page, uint8_t pending_patch_is_cross,
                                uint64_t pending_flush_gen, uint64_t pending_smc_gen,
                                uint64_t target_pc, uint32_t flags,
                                const uint8_t *target_code, uint32_t target_pa_page1,
                                bool target_has_pa_page1, bool target_is_single_page) {
    if (pending_patch_off == 0U ||
        pending_flush_gen != jit->flush_gen ||
        pending_smc_gen != jit->smc_gen ||
        pending_patch_flags != flags) {
        return;
    }
    if (pending_patch_is_cross == 0U) {
        if (target_is_single_page && (!target_has_pa_page1 || target_pa_page1 == pending_patch_pa_page)) {
            uint32_t target_off = (uint32_t)(target_code - jit->code_buf);
            jit_dispatch_set_chain(jit, pending_patch_off, target_off);
        }
        return;
    }
    bool fetch_sv39 = ((flags & 3U) != RV_PRIV_M) && ((flags & TB_FLAG_SV39) != 0U);
    bool can_cross = target_is_single_page;
    uint64_t src_vp = UINT64_MAX;
    if (can_cross && fetch_sv39) {
        if ((pending_patch_pa_page & RV_JIT_ROM_PAGE_FLAG) != 0U ||
            pending_patch_pa_page >= jit->page_tb_head_len ||
            jit->page_va == NULL) {
            can_cross = false;
        } else {
            const rv64_page_va_t *pva = &jit->page_va[pending_patch_pa_page];
            if (pva->tag == ctx->jit_l1_tag && pva->va_page != RV_VA_PAGE_ALIASED &&
                ((pva->va_page >> 63) == (target_pc >> 63))) {
                src_vp = pva->va_page;
            } else {
                can_cross = false;
            }
        }
    }
    if (can_cross) {
        if (JIT_UNLIKELY(jit->cross_chain_cnt >= jit->cross_chain_cap &&
                         jit->cross_chain_cap < RV_JIT_MAX_CROSS_CHAINS_CAP)) {
            uint32_t new_cap = jit->cross_chain_cap * 2U;
            if (new_cap > RV_JIT_MAX_CROSS_CHAINS_CAP) {
                new_cap = RV_JIT_MAX_CROSS_CHAINS_CAP;
            }
            rv64_cross_chain_t *grown = (rv64_cross_chain_t *)realloc(
                jit->cross_chains, (size_t)new_cap * sizeof(rv64_cross_chain_t));
            if (grown != NULL) {
                jit->cross_chains = grown;
                jit->cross_chain_cap = new_cap;
            }
        }
        if (fetch_sv39 && (target_pc >> 63) == 0ULL &&
            jit->backend != NULL && jit->backend->patch_cross_l1_fallback != NULL) {
            uint32_t rslot = pending_patch_off >> 4;
            if (jit->cross_repatch_cnt != NULL && rslot < jit->cross_repatch_len) {
                uint8_t rc = jit->cross_repatch_cnt[rslot];
                if (rc >= 24U) {
                    jit->backend->patch_cross_l1_fallback(&jit->arena, jit->backend_priv,
                                                          pending_patch_off, jit->backend->backend_user);
                    return;
                }
                jit->cross_repatch_cnt[rslot] = (uint8_t)(rc + 1U);
            }
        }
        if (jit->cross_chain_cnt < jit->cross_chain_cap) {
            uint32_t target_off = (uint32_t)(target_code - jit->code_buf);
            uint64_t dst_vp = target_pc & ~0xFFFULL;
            jit_dispatch_set_chain(jit, pending_patch_off, target_off);
            jit->cross_chains[jit->cross_chain_cnt].patch_off = pending_patch_off;
            jit->cross_chains[jit->cross_chain_cnt].target_code_off = target_off;
            jit->cross_chains[jit->cross_chain_cnt].source_va_page = src_vp;
            jit->cross_chains[jit->cross_chain_cnt].target_va_page = dst_vp;
            jit_cc_bloom_add(jit, src_vp);
            jit_cc_bloom_add(jit, dst_vp);
            jit->cross_chain_cnt++;
            return;
        }
    }
    if (jit->backend != NULL && jit->backend->patch_cross_l1_fallback != NULL) {
        jit->backend->patch_cross_l1_fallback(&jit->arena, jit->backend_priv,
                                              pending_patch_off, jit->backend->backend_user);
    }
}


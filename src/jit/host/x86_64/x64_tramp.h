/*
 * AeroVM x86-64 Trampolines (SysV AMD64 & Win64 ABI) & Chain Patching
 */
#ifndef AEROVM_JIT_X64_TRAMP_H
#define AEROVM_JIT_X64_TRAMP_H

/* ============================================================================
 * Trampoline Generation (Both Linux SysV AMD64 & Windows Win64 ABI)
 * ========================================================================== */

static void jit_emit_softmmu_refill_body(jit_buf_t *b, uint64_t fn_addr) {
    /* Entry after call: RSP%16==8; 6 pushes (48B) -> RSP%16==8; sub 104 -> RSP%16==0!
     * Preserves R9, R10, R11, RSI, RDI, XMM3..XMM5, MXCSR (RBP & R15 are callee-saved on BOTH ABIs!).
     * Input:  RAX = va, RDX = expected_tag(|flags), RBX = ctx
     * Output: RAX = host_ptr (or NULL), R8 = va, RCX = ((va >> 8) & 0xFFF0)
     */
    emit_push(b, X64_RAX);
    emit_push(b, X64_R9);
    emit_push(b, X64_R10);
    emit_push(b, X64_R11);
    emit_push(b, X64_RSI);
    emit_push(b, X64_RDI);
    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_RSP, 120);
    emit_stmxcsr(b, X64_RSP, 96);
    for (int xi = 0; xi < JIT_NUM_FPR_SLOTS; xi++) {
        emit_movq_m64_xmm(b, X64_RSP, 32 + xi * 8, k_fpr_slot_xmms[xi]);
    }

#if defined(_WIN32)
    /* Win64 ABI: rcx=ctx, rdx=va, r8=expected_tag (shadow space at [rsp+0..31]) */
    emit_mov_r64_r64(b, X64_R8, X64_RDX);
    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    emit_mov_r64_r64(b, X64_RCX, X64_RBX);
#else
    /* SysV AMD64 ABI: rdi=ctx, rsi=va, rdx=expected_tag (rdx already holds expected_tag!) */
    emit_mov_r64_r64(b, X64_RSI, X64_RAX);
    emit_mov_r64_r64(b, X64_RDI, X64_RBX);
#endif
    emit_mov_r64_imm64(b, X64_R10, fn_addr);
    emit_call_r64(b, X64_R10);

    for (int xi = JIT_NUM_FPR_SLOTS - 1; xi >= 0; xi--) {
        emit_movq_xmm_m64(b, k_fpr_slot_xmms[xi], X64_RSP, 32 + xi * 8);
    }
    emit_ldmxcsr(b, X64_RSP, 96);
    emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RSP, 120);
    emit_pop(b, X64_RDI);
    emit_pop(b, X64_RSI);
    emit_pop(b, X64_R11);
    emit_pop(b, X64_R10);
    emit_pop(b, X64_R9);
    emit_pop(b, X64_R8); /* pops saved va into R8! */

    /* Compute RCX = ((va >> 8) & 0xFFF0) for LR/SC pa resolution */
    emit_mov_r64_r64(b, X64_RCX, X64_R8);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF0);
    emit_ret(b);
}

static void jit_emit_trampoline(rv64_jit_state_t *jit) {
    jit_buf_t b;
    b.buf = jit->code_buf;
    b.pos = 0U;
    b.cap = jit->code_cap;
    b.overflow = false;

    /* Entry: int64_t enter_fn(aerovm_cpu_t *ctx, int64_t budget, void *tb_entry) */
#if defined(_WIN32)
    /* Win64 ABI: rcx=ctx, rdx=budget, r8=tb_entry
     * Callee-saved GPRs: rbx, rbp, rdi, rsi, r12..r15 (8 pushes = 64B)
     * + ret addr (8B) + sub rsp, 56 = 128B (16-byte aligned).
     */
    emit_push(&b, X64_RBX);
    emit_push(&b, X64_RBP);
    emit_push(&b, X64_RDI);
    emit_push(&b, X64_RSI);
    emit_push(&b, X64_R12);
    emit_push(&b, X64_R13);
    emit_push(&b, X64_R14);
    emit_push(&b, X64_R15);
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 120);

    emit_stmxcsr(&b, X64_RSP, 0);
    emit_mov_m32_imm32(&b, X64_RSP, 4, 0x00001F80U);

    emit_mov_r64_r64(&b, X64_RBX, X64_RCX); /* ctx */
    emit_mov_r64_r64(&b, X64_R12, X64_RDX); /* budget */
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast));
    /* jmp r8 */
    emit_rex_opt(&b, 0, 0, X64_R8);
    emit_u8(&b, 0xFFU);
    emit_modrm_reg(&b, 4, X64_R8);

    /* Shared exit epilogue */
    jit->exit_epilogue_off = b.pos;
    emit_ldmxcsr(&b, X64_RSP, 0);
    emit_mov_r64_r64(&b, X64_RAX, X64_R12);
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 120);
    emit_pop(&b, X64_R15);
    emit_pop(&b, X64_R14);
    emit_pop(&b, X64_R13);
    emit_pop(&b, X64_R12);
    emit_pop(&b, X64_RSI);
    emit_pop(&b, X64_RDI);
    emit_pop(&b, X64_RBP);
    emit_pop(&b, X64_RBX);
    emit_ret(&b);
#else
    /* SysV AMD64 ABI: rdi=ctx, rsi=budget, rdx=tb_entry
     * Callee-saved GPRs: rbx, rbp, r12..r15 (6 pushes = 48B)
     * + ret addr (8B) + sub rsp, 120 = 176B (16-byte aligned, up to 6 loop cache slots).
     */
    emit_push(&b, X64_RBX);
    emit_push(&b, X64_RBP);
    emit_push(&b, X64_R12);
    emit_push(&b, X64_R13);
    emit_push(&b, X64_R14);
    emit_push(&b, X64_R15);
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 120);

    emit_stmxcsr(&b, X64_RSP, 0);
    emit_mov_m32_imm32(&b, X64_RSP, 4, 0x00001F80U);

    emit_mov_r64_r64(&b, X64_RBX, X64_RDI); /* ctx */
    emit_mov_r64_r64(&b, X64_R12, X64_RSI); /* budget */
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast));
    /* jmp rdx */
    emit_u8(&b, 0xFFU);
    emit_modrm_reg(&b, 4, X64_RDX);

    /* Shared exit epilogue */
    jit->exit_epilogue_off = b.pos;
    emit_ldmxcsr(&b, X64_RSP, 0);
    emit_mov_r64_r64(&b, X64_RAX, X64_R12);
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 120);
    emit_pop(&b, X64_R15);
    emit_pop(&b, X64_R14);
    emit_pop(&b, X64_R13);
    emit_pop(&b, X64_R12);
    emit_pop(&b, X64_RBP);
    emit_pop(&b, X64_RBX);
    emit_ret(&b);
#endif

    /* Shared SoftMMU Read Refill Trampoline */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->softmmu_refill_r_off = b.pos;
    {
        uint64_t fn_addr = 0ULL;
        uint8_t *(*fn_ptr)(aerovm_cpu_t *, uint64_t, uint64_t) = rv64_softmmu_fill_r;
        memcpy(&fn_addr, &fn_ptr, sizeof(fn_addr));
        jit_emit_softmmu_refill_body(&b, fn_addr);
    }

    /* Shared SoftMMU Write Refill Trampoline (+ SC entry prefix setting bit 0 on RDX) */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->softmmu_refill_w_sc_off = b.pos;
    emit_alu_r64_imm(&b, ALU_EXT_OR, X64_RDX, 1);
    jit->softmmu_refill_w_off = b.pos;
    {
        uint64_t fn_addr = 0ULL;
        uint8_t *(*fn_ptr)(aerovm_cpu_t *, uint64_t, uint64_t) = rv64_softmmu_fill_w;
        memcpy(&fn_addr, &fn_ptr, sizeof(fn_addr));
        jit_emit_softmmu_refill_body(&b, fn_addr);
    }

    /* Shared Cold Slow-Exit Common Trampoline (eliminates duplicate slow-exit epilogues per TB!).
     * Input: R8D = (check_irq << 22) | (need_interp << 21) | (retired_before << 13) | insn_off
     *        RBX = ctx, R12 = budget (already adjusted by +tb_count if self-loop!)
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->slow_exit_common_off = b.pos;
    emit_mov_r32_r32(&b, X64_RAX, X64_R8);
    emit_mov_r32_r32(&b, X64_RCX, X64_RAX);
    emit_shift_r32_imm(&b, SH_EXT_SHR, X64_RCX, 13U);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RCX, 0xFF);
    emit_alu_r64_r64(&b, 0x2BU, X64_R12, X64_RCX); /* sub r12, rcx */
    emit_test_r32_imm32(&b, X64_RAX, (1U << 21));
    {
        uint32_t jz_ni = emit_jcc_rel32_placeholder(&b, X64_CC_E);
        emit_mov_m8_imm8(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_need_interp), 1U);
        if (JIT_LIKELY(!b.overflow)) {
            patch_rel32(b.buf, jz_ni, b.pos);
        }
    }
    emit_test_r32_imm32(&b, X64_RAX, (1U << 22));
    {
        uint32_t jz_irq = emit_jcc_rel32_placeholder(&b, X64_CC_E);
        emit_mov_m8_imm8(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_check_irq), 1U);
        if (JIT_LIKELY(!b.overflow)) {
            patch_rel32(b.buf, jz_irq, b.pos);
        }
    }
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RAX, 0x1FFF);
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared Entry Budget Exit Trampoline.
     * Input: EAX = tb_start_page_off (0..0xFFE)
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->entry_budget_exit_off = b.pos;
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared Same-Page Unpatched Chain Exit Trampoline (invoked via CALL!).
     * Input: [rsp] = code_buf + patch_off + 19, EAX = (flags << 12) | target_page_off, ECX = pa_page1
     * Fast path: probes ctx->jit_l1_cache in assembly; if the target TB is already warm in L1
     * and single-page ((insn_count & 0x8000) == 0), patches JMP rel32 at [R9 - 19] inline and
     * jumps directly to l1->code with ZERO exit to C!
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->chain_exit_same_off = b.pos;
    emit_pop(&b, X64_R9);
    emit_mov_r32_r32(&b, X64_R10, X64_RCX);
    emit_mov_r32_r32(&b, X64_R8, X64_RAX);
    emit_shift_r32_imm(&b, SH_EXT_SHR, X64_R8, 12U);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RAX, 0xFFF);
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    emit_mov_r64_r64(&b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RDX, 1U);
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 15U);
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX);
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 29U);
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX);
    emit_mov_r64_m64(&b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_tag));
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_L1_MASK);
    emit_shift_r64_imm(&b, SH_EXT_SHL, X64_RDX, 5U);
    emit_alu_r64_m64(&b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_cache));
    emit_alu_r64_m64(&b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
    uint32_t cs_m1 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r64_m64(&b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
    uint32_t cs_m2 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r32_m32(&b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
    uint32_t cs_m3 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_movzx_r32_m16(&b, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, insn_count));
    emit_test_r32_imm32(&b, X64_RCX, 0x8000U);
    uint32_t cs_m4 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_mov_r64_m64(&b, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    emit_lea_disp(&b, X64_RAX, X64_RCX, 15);
    emit_alu_r64_r64(&b, 0x2BU, X64_RAX, X64_R9);
    emit_mov_m32_r32(&b, X64_R9, -19, X64_RAX);
    emit_u8(&b, 0xFFU);
    emit_modrm_reg(&b, 4, X64_RCX);
    if (JIT_LIKELY(!b.overflow)) {
        patch_rel32(b.buf, cs_m1, b.pos);
        patch_rel32(b.buf, cs_m2, b.pos);
        patch_rel32(b.buf, cs_m3, b.pos);
        patch_rel32(b.buf, cs_m4, b.pos);
    }
    emit_mov_r64_imm64(&b, X64_RCX, (uint64_t)(uintptr_t)(jit->code_buf + 19U));
    emit_alu_r64_r64(&b, 0x2BU, X64_R9, X64_RCX);
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_last_patch_off), X64_R9);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_last_patch_flags), X64_R8);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_last_patch_pa_page), X64_R10);
    emit_mov_m8_imm8(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_last_patch_is_cross), 0U);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared Cross-Page Unpatched Chain Exit Trampoline (invoked via CALL; cur_va_page ALREADY updated!).
     * Input: [rsp] = code_buf + patch_off + 19, EAX = (flags << 12) | target_page_off, ECX = pa_page1
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->chain_exit_cross_off = b.pos;
    emit_pop(&b, X64_RDX);
    emit_mov_r64_imm64(&b, X64_R8, (uint64_t)(uintptr_t)(jit->code_buf + 19U));
    emit_alu_r64_r64(&b, 0x2BU, X64_RDX, X64_R8); /* edx = exact patch_off */
    emit_mov_r32_r32(&b, X64_R8, X64_RAX);
    emit_shift_r32_imm(&b, SH_EXT_SHR, X64_R8, 12U);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RAX, 0xFFF);
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_last_patch_off), X64_RDX);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_last_patch_flags), X64_R8);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_last_patch_pa_page), X64_RCX);
    emit_mov_m8_imm8(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_last_patch_is_cross), 1U);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared Alias-Safe Cross-Page L1 Trampoline (redirected from CALL chain_exit_cross_off
     * whenever a cross-page source page is shared/aliased across VAs or SATPs so future
     * executions dispatch via L1 in assembly with ZERO exits to rv64_jit_run!). */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    uint32_t chain_l1_jmp_patch = 0U;
    jit->chain_l1_cross_off = b.pos;
    emit_pop(&b, X64_RDX);
    emit_mov_r32_r32(&b, X64_R8, X64_RAX);
    emit_shift_r32_imm(&b, SH_EXT_SHR, X64_R8, 12U);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RAX, 0xFFF);
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    chain_l1_jmp_patch = emit_jmp_rel32_placeholder(&b);

    /* Shared O(1) SATP-Tagged L1 Virtual-PC Jump Cache dispatcher (updates cur_va_page on hit!).
     * Hash: ((pc >> 1) ^ (pc >> 15) ^ (pc >> 29) ^ satp_id) & RV_JIT_L1_MASK (zero 32 KiB aliasing!)
     * Input: RAX = target_va (already aligned & ~1), R8D = expected tb_flags, RBX = ctx, R12 = budget
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->l1_lookup_off = b.pos;
    if (JIT_LIKELY(!b.overflow)) {
        patch_rel32(b.buf, chain_l1_jmp_patch, jit->l1_lookup_off);
    }
    emit_mov_r64_r64(&b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RDX, 1U);
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 15U);
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX); /* xor edx, ecx (mix bits [29:15]) */
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 29U);
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX); /* xor edx, ecx (mix bits [43:29]) */
    emit_mov_r64_m64(&b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_tag));
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX); /* xor edx, ecx (mix satp_id) */
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_L1_MASK);
    emit_shift_r64_imm(&b, SH_EXT_SHL, X64_RDX, 5U);
    emit_alu_r64_m64(&b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_cache));
    emit_alu_r64_m64(&b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
    uint32_t lm1 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r64_m64(&b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
    uint32_t lm2 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r32_m32(&b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
    uint32_t lm3 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r64_imm(&b, ALU_EXT_AND, X64_RAX, -4096);
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page), X64_RAX);
    emit_jmp_m64(&b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    if (JIT_LIKELY(!b.overflow)) {
        patch_rel32(b.buf, lm1, b.pos);
        patch_rel32(b.buf, lm2, b.pos);
        patch_rel32(b.buf, lm3, b.pos);
    }
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared call-site IC miss/fill trampoline (inline JALR call sites jump here with
     * RDX = ctx->jit_icache slot pointer, RAX = target VA, R8D = expected flags).
     * Performs the SATP-tagged L1 lookup, populates the per-site IC entry on hit,
     * and tails directly to the resolved TB. R9 is scratch at TB boundaries. */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->ic_miss_off = b.pos;
    emit_mov_r64_r64(&b, X64_R9, X64_RDX);
    emit_mov_r64_r64(&b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RDX, 1U);
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 15U);
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX);
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 29U);
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX);
    emit_mov_r64_m64(&b, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_tag));
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_L1_MASK);
    emit_shift_r64_imm(&b, SH_EXT_SHL, X64_RDX, 5U);
    emit_alu_r64_m64(&b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_l1_cache));
    emit_alu_r64_m64(&b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
    uint32_t lic1 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r64_m64(&b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
    uint32_t lic2 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r32_m32(&b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
    uint32_t lic3 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_mov_m64_r64(&b, X64_R9, (int32_t)offsetof(rv64_l1_entry_t, va_pc), X64_RAX);
    emit_mov_r64_m64(&b, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    emit_mov_m64_r64(&b, X64_R9, (int32_t)offsetof(rv64_l1_entry_t, code), X64_RCX);
    emit_mov_r64_m64(&b, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
    emit_mov_m64_r64(&b, X64_R9, (int32_t)offsetof(rv64_l1_entry_t, tag), X64_RCX);
    emit_mov_r32_m32(&b, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
    emit_mov_m32_r32(&b, X64_R9, (int32_t)offsetof(rv64_l1_entry_t, flags), X64_RCX);
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 12U);
    emit_mov_r64_r64(&b, X64_R9, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_R9, 23U);
    emit_alu_r32_r32(&b, 0x33U, X64_RCX, X64_R9);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RCX, 2047);
    emit_alu_r64_m64(&b, 0x03U, X64_RCX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, jit_ic_page_dirty));
    emit_mov_m8_imm8(&b, X64_RCX, 0, 1U);
    jit->has_ic_page_dirty = true;
    emit_alu_r64_imm(&b, ALU_EXT_AND, X64_RAX, -4096);
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page), X64_RAX);
    emit_jmp_m64(&b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    if (JIT_LIKELY(!b.overflow)) {
        patch_rel32(b.buf, lic1, b.pos);
        patch_rel32(b.buf, lic2, b.pos);
        patch_rel32(b.buf, lic3, b.pos);
    }
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared SysV AMD64 + Win64 ABI-Safe Typed C-Helper Trampoline (<= 4 scalar integer args!).
     * Entry after CALL: RSP%16==8; 5 pushes (40B) -> RSP%16==0; sub rsp, 96 -> RSP%16==0!
     * Preserves R9, R10, R11, RSI, RDI, XMM3..XMM5, MXCSR (loads canonical 0x1F80 for C call),
     * and reloads R13/R14 from ctx->softmmu_r_active / ctx->softmmu_w_fast.
     * Input:  RBX = ctx (arg0), RAX = arg1, RCX = arg2, RDX = arg3, R8 = fn_addr
     * Output: RAX = C helper return value
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->helper_call_off = b.pos;
    emit_push(&b, X64_R9);
    emit_push(&b, X64_R10);
    emit_push(&b, X64_R11);
    emit_push(&b, X64_RSI);
    emit_push(&b, X64_RDI);
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 112);
    for (int xi = 0; xi < JIT_NUM_FPR_SLOTS; xi++) {
        emit_movq_m64_xmm(&b, X64_RSP, 32 + xi * 8, k_fpr_slot_xmms[xi]);
    }
    emit_stmxcsr(&b, X64_RSP, 96);
    emit_mov_m32_imm32(&b, X64_RSP, 100, 0x00001F80U);
    emit_ldmxcsr(&b, X64_RSP, 100);

#if defined(_WIN32)
    /* Win64 ABI: rcx=ctx, rdx=arg1, r8=arg2, r9=arg3 (shadow space at [rsp+0..31]) */
    emit_mov_r64_r64(&b, X64_R10, X64_R8);
    emit_mov_r64_r64(&b, X64_R9, X64_RDX);
    emit_mov_r64_r64(&b, X64_R8, X64_RCX);
    emit_mov_r64_r64(&b, X64_RDX, X64_RAX);
    emit_mov_r64_r64(&b, X64_RCX, X64_RBX);
#else
    /* SysV AMD64 ABI: rdi=ctx, rsi=arg1, rdx=arg2, rcx=arg3 */
    emit_mov_r64_r64(&b, X64_R10, X64_R8);
    emit_mov_r64_r64(&b, X64_R11, X64_RCX);
    emit_mov_r64_r64(&b, X64_RCX, X64_RDX);
    emit_mov_r64_r64(&b, X64_RDX, X64_R11);
    emit_mov_r64_r64(&b, X64_RSI, X64_RAX);
    emit_mov_r64_r64(&b, X64_RDI, X64_RBX);
#endif
    emit_call_r64(&b, X64_R10);

    emit_ldmxcsr(&b, X64_RSP, 96);
    for (int xi = JIT_NUM_FPR_SLOTS - 1; xi >= 0; xi--) {
        emit_movq_xmm_m64(&b, k_fpr_slot_xmms[xi], X64_RSP, 32 + xi * 8);
    }
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 112);
    emit_pop(&b, X64_RDI);
    emit_pop(&b, X64_RSI);
    emit_pop(&b, X64_R11);
    emit_pop(&b, X64_R10);
    emit_pop(&b, X64_R9);
    /* Reload SoftMMU active banks preserving RAX. */
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast));
    emit_ret(&b);

    /* Fast FP-Free C-Helper Trampoline for TB-Prologue Idioms & Pure-Integer Helpers!
     * Zero serializing stmxcsr/ldmxcsr, zero XMM slot spills (safe whenever no guest FPR
     * slots are live in XMM3..5 and SSE sticky flags are not active).
     * Entry after CALL: RSP%16==8; 5 pushes (40B) -> RSP%16==0; sub rsp, 32 -> RSP%16==0!
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->helper_call_fast_off = b.pos;
    emit_push(&b, X64_R9);
    emit_push(&b, X64_R10);
    emit_push(&b, X64_R11);
    emit_push(&b, X64_RSI);
    emit_push(&b, X64_RDI);
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 32);
#if defined(_WIN32)
    emit_mov_r64_r64(&b, X64_R10, X64_R8);
    emit_mov_r64_r64(&b, X64_R9, X64_RDX);
    emit_mov_r64_r64(&b, X64_R8, X64_RCX);
    emit_mov_r64_r64(&b, X64_RDX, X64_RAX);
    emit_mov_r64_r64(&b, X64_RCX, X64_RBX);
#else
    emit_mov_r64_r64(&b, X64_R10, X64_R8);
    emit_mov_r64_r64(&b, X64_R11, X64_RCX);
    emit_mov_r64_r64(&b, X64_RCX, X64_RDX);
    emit_mov_r64_r64(&b, X64_RDX, X64_R11);
    emit_mov_r64_r64(&b, X64_RSI, X64_RAX);
    emit_mov_r64_r64(&b, X64_RDI, X64_RBX);
#endif
    emit_call_r64(&b, X64_R10);
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 32);
    emit_pop(&b, X64_RDI);
    emit_pop(&b, X64_RSI);
    emit_pop(&b, X64_R11);
    emit_pop(&b, X64_R10);
    emit_pop(&b, X64_R9);
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, softmmu_w_fast));
    emit_ret(&b);

    /* Shared Cold Slow-Memory Exit Trampoline (Zero Interpreter Fallback!).
     * Input: R8 = (slow_kind << 53) | (is_len4 << 52) | (retired_before << 45) | (insn_off << 32) | insn
     *        RBX = ctx, R12 = budget (already adjusted by +tb_count if self-loop!)
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->slow_mem_exit_off = b.pos;
    emit_mov_r64_r64(&b, X64_RAX, X64_R8);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RAX, 32U);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RAX, 0x1FFF);
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(aerovm_cpu_t, pc), X64_RAX);

    emit_mov_r32_r32(&b, X64_RAX, X64_R8); /* arg1 = insn (zero-ext 32->64) */
    emit_mov_r64_r64(&b, X64_RCX, X64_R8);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 51U);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RCX, 2);
    emit_alu_r32_imm(&b, ALU_EXT_ADD, X64_RCX, 2); /* arg2 = insn_len (2 or 4) */
    emit_mov_r64_r64(&b, X64_RDX, X64_R8);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RDX, 45U);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RDX, 0x7F); /* arg3 = retired_before */

    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_R8, 53U);
    emit_alu_r32_imm(&b, ALU_EXT_CMP, X64_R8, 2);
    {
        uint32_t je_st   = emit_jcc_rel32_placeholder(&b, X64_CC_E);
        uint32_t ja_amo4 = emit_jcc_rel32_placeholder(&b, X64_CC_A);
        uint64_t fn_ld = 0ULL, fn_st = 0ULL, fn_amo = 0ULL, fn_vec = 0ULL;
        int64_t (*p_ld)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_ld_slow;
        int64_t (*p_st)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_st_slow;
        int64_t (*p_amo)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_amo_slow;
        int64_t (*p_vec)(aerovm_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_vec_slow;
        memcpy(&fn_ld, &p_ld, sizeof(fn_ld));
        memcpy(&fn_st, &p_st, sizeof(fn_st));
        memcpy(&fn_amo, &p_amo, sizeof(fn_amo));
        memcpy(&fn_vec, &p_vec, sizeof(fn_vec));

        emit_mov_r64_imm64(&b, X64_R8, fn_ld);
        uint32_t jmp_call1 = emit_jmp_rel32_placeholder(&b);
        if (JIT_LIKELY(!b.overflow)) {
            patch_rel32(b.buf, je_st, b.pos);
        }
        emit_mov_r64_imm64(&b, X64_R8, fn_st);
        uint32_t jmp_call2 = emit_jmp_rel32_placeholder(&b);
        if (JIT_LIKELY(!b.overflow)) {
            patch_rel32(b.buf, ja_amo4, b.pos);
        }
        emit_alu_r32_imm(&b, ALU_EXT_CMP, X64_R8, 3);
        uint32_t ja_vec = emit_jcc_rel32_placeholder(&b, X64_CC_A);
        emit_mov_r64_imm64(&b, X64_R8, fn_amo);
        uint32_t jmp_call3 = emit_jmp_rel32_placeholder(&b);
        if (JIT_LIKELY(!b.overflow)) {
            patch_rel32(b.buf, ja_vec, b.pos);
        }
        emit_mov_r64_imm64(&b, X64_R8, fn_vec);
        if (JIT_LIKELY(!b.overflow)) {
            patch_rel32(b.buf, jmp_call1, b.pos);
            patch_rel32(b.buf, jmp_call2, b.pos);
            patch_rel32(b.buf, jmp_call3, b.pos);
        }
    }
    emit_call_to(&b, jit->helper_call_off);
    emit_alu_r64_r64(&b, 0x2BU, X64_R12, X64_RAX); /* sub r12, rax (returned retire count) */
    emit_jmp_to(&b, jit->exit_epilogue_off);

    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->trampoline_end = b.pos;
    jit->code_used = b.pos;
    memcpy(&jit->enter_fn, &jit->code_buf, sizeof(jit->enter_fn));
}

static void jit_set_chain(rv64_jit_state_t *jit, uint32_t off, uint32_t target) {
    if (JIT_UNLIKELY((off & 63U) > 60U)) {
        return;
    }
    uint8_t *wbuf = (jit->writable != NULL) ? jit->writable : jit->code_buf;
    int32_t rel = target ? (int32_t)((int64_t)target - (int64_t)(off + 4U)) : 0;
    if (((uintptr_t)(wbuf + off) & 3U) == 0U) {
        __atomic_store_n((int32_t *)(void *)(wbuf + off), rel, __ATOMIC_RELEASE);
    } else {
        memcpy(wbuf + off, &rel, 4U);
    }
}

bool rv64_jit_rel32_alignment_selftest(void) {
    uint8_t buf[512];
    jit_buf_t b;
    for (uint32_t fill = 0U; fill < 64U; ++fill) {
        b.buf = buf; b.pos = 0U; b.cap = sizeof(buf); b.overflow = false;
        for (uint32_t i = 0U; i < fill; ++i) emit_u8(&b, 0x90U);
        uint32_t off = emit_jmp_rel32_placeholder(&b);
        if (((off & 63U) + 4U) > 64U || off < 1U || buf[off - 1U] != 0xE9U) return false;
        b.pos = 0U;
        for (uint32_t i = 0U; i < fill; ++i) emit_u8(&b, 0x90U);
        off = emit_jcc_rel32_placeholder(&b, 0x84U);
        if (((off & 63U) + 4U) > 64U || off < 2U || buf[off - 2U] != 0x0FU || buf[off - 1U] != 0x84U) return false;
    }
    return true;
}

#endif /* AEROVM_JIT_X64_TRAMP_H */

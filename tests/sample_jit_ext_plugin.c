/*
 * Standalone Zero-Link Dynamic JIT Extension Plugin (`sample_jit_ext_plugin.c`)
 *
 * Compiled with ONLY `-Iinclude` (`ocriscv_plugin.h`) and ZERO link dependency
 * on `libocriscv`. Exercises all three pluggable JIT extension mechanisms:
 *   1. Pass-1.5 Optimization Pass (`ext-fold-alu-imm`, phase 205):
 *      Folds chained associative immediate ALU ops (ADDI/ADDIW/XORI/ORI/ANDI)
 *      into a single 32-bit immediate Super-Op (`OCRISCV_JIT_SOP_ALU_IMM32`).
 *   2. TB Loop Idiom Accelerator (`ext-xor32-reduce-loop`):
 *      Page-batched native C/64-bit XOR-reduction accelerator for 32-bit word
 *      arrays across Bare and Sv39/Sv48/Sv57 virtual memory.
 *   3. Dynamic Host Native-Codegen JIT Backend (`mini-native-jit`):
 *      Self-contained native machine-code JIT backend (System V x86-64 and
 *      AAPCS64 AArch64) with Pass-1.5 Super-Op lowering, direct TB-to-TB branch
 *      chaining, W^X dual-mapping I-cache publication, and helper fallback.
 */
#include "ocriscv_plugin.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static const ocriscv_host_api_t *g_host = NULL;

/* ============================================================================
 * 1. Pluggable Pass-1.5 Optimization Pass: `ext-fold-alu-imm` (phase 205)
 * ========================================================================== */

static inline int32_t ext_imm_i(uint32_t insn) {
    uint32_t raw = insn >> 20;
    uint32_t mask = 1U << 11;
    return (int32_t)((raw ^ mask) - mask);
}

static inline bool ext_reads_gpr(const ocriscv_jit_insn_t *insns,
                                 const ocriscv_jit_opt_plan_t *plan,
                                 uint32_t idx, uint8_t g) {
    if (g == 0U) return false;
    if (plan->has_state) {
        uint8_t st = plan->state[idx];
        if (st == OCRISCV_JIT_IR_DEAD_SKIP) return false;
        if (st == OCRISCV_JIT_IR_SUPEROP_HEAD) {
            const ocriscv_jit_superop_t *s = &plan->sop[idx];
            return s->src0 == g || s->src1 == g || s->src2 == g;
        }
    }
    const ocriscv_jit_insn_t *in = &insns[idx];
    switch (in->opcode) {
    case 0x13U: case 0x1BU: case 0x03U: case 0x67U:
        return in->rs1 == g;
    case 0x33U: case 0x3BU: case 0x23U: case 0x2FU: case 0x63U:
        return in->rs1 == g || in->rs2 == g;
    case 0x37U: case 0x17U: case 0x6FU:
        return false;
    default:
        return true;
    }
}

static inline bool ext_writes_gpr(const ocriscv_jit_insn_t *insns,
                                  const ocriscv_jit_opt_plan_t *plan,
                                  uint32_t idx, uint8_t g) {
    if (g == 0U) return false;
    if (plan->has_state) {
        uint8_t st = plan->state[idx];
        if (st == OCRISCV_JIT_IR_DEAD_SKIP) return false;
        if (st == OCRISCV_JIT_IR_SUPEROP_HEAD) {
            return plan->sop[idx].dst == g;
        }
    }
    const ocriscv_jit_insn_t *in = &insns[idx];
    switch (in->opcode) {
    case 0x37U: case 0x17U: case 0x6FU:
    case 0x13U: case 0x1BU: case 0x33U: case 0x3BU:
        return in->rd == g;
    default:
        return false;
    }
}

static bool ext_reg_dead_after(const ocriscv_jit_insn_t *insns,
                               const ocriscv_jit_opt_plan_t *plan,
                               uint32_t count, uint32_t start, uint8_t g) {
    if (g == 0U) return true;
    for (uint32_t k = start; k < count; ++k) {
        if (plan->has_state && plan->state[k] == OCRISCV_JIT_IR_DEAD_SKIP) continue;
        const ocriscv_jit_insn_t *in = &insns[k];
        if (in->ikind != OCRISCV_IKIND_INLINE) return false;
        if (ext_reads_gpr(insns, plan, k, g)) return false;
        switch (in->opcode) {
        case 0x03U: case 0x23U: case 0x2FU: case 0x07U: case 0x27U:
        case 0x53U: case 0x57U: case 0x43U: case 0x47U: case 0x4BU: case 0x4FU:
        case 0x73U: case 0x63U: case 0x67U:
            return false;
        case 0x6FU:
            if (!in->is_inlined_jal) return false;
            break;
        default:
            break;
        }
        if (ext_writes_gpr(insns, plan, k, g)) return true;
    }
    return false;
}

static bool ext_is_foldable_alu_imm(const ocriscv_jit_insn_t *in, bool *out_w, uint8_t *out_f3) {
    if (in->ikind != OCRISCV_IKIND_INLINE || in->rd == 0U) return false;
    if (in->opcode == 0x13U) {
        if (in->f3 == 0U || in->f3 == 4U || in->f3 == 6U || in->f3 == 7U) {
            *out_w = false;
            *out_f3 = in->f3;
            return true;
        }
    } else if (in->opcode == 0x1BU && in->f3 == 0U) {
        *out_w = true;
        *out_f3 = 0U;
        return true;
    }
    return false;
}

static uint32_t ext_pass_fold_alu_imm(ocriscv_jit_opt_ctx_t *ctx, void *user) {
    (void)user;
    const ocriscv_jit_insn_t *insns = ctx->insns;
    uint32_t count = ctx->count;
    ocriscv_jit_opt_plan_t *plan = ctx->plan;
    if (count < 2U) return 0U;

    uint32_t hits = 0U;
    for (uint32_t i = 0U; i + 1U < count; ++i) {
        if (plan->has_state && plan->state[i] != OCRISCV_JIT_IR_NORMAL) continue;
        if (plan->has_state && plan->state[i + 1U] != OCRISCV_JIT_IR_NORMAL) continue;

        bool w1 = false, w2 = false;
        uint8_t f1 = 0U, f2 = 0U;
        const ocriscv_jit_insn_t *i1 = &insns[i];
        const ocriscv_jit_insn_t *i2 = &insns[i + 1U];
        if (!ext_is_foldable_alu_imm(i1, &w1, &f1)) continue;
        if (!ext_is_foldable_alu_imm(i2, &w2, &f2)) continue;
        if (w1 != w2 || f1 != f2) continue;
        if (i2->rs1 != i1->rd) continue;

        /* Preserve ANDI + BEQ/BNE zero-test flag fusion if i+2 is BEQ/BNE against x0 */
        if (f2 == 7U && i + 2U < count && insns[i + 2U].opcode == 0x63U) continue;

        if (i2->rd != i1->rd && !ext_reg_dead_after(insns, plan, count, i + 2U, i1->rd)) {
            continue;
        }

        int64_t imm1 = (int64_t)ext_imm_i(i1->insn);
        int64_t imm2 = (int64_t)ext_imm_i(i2->insn);
        int64_t comb = 0;
        if (f1 == 0U) {
            comb = imm1 + imm2;
            if (w1) comb = (int64_t)(int32_t)(uint32_t)comb;
        } else if (f1 == 4U) {
            comb = imm1 ^ imm2;
        } else if (f1 == 6U) {
            comb = imm1 | imm2;
        } else {
            comb = imm1 & imm2;
        }
        if (comb < INT32_MIN || comb > INT32_MAX) continue;

        if (!plan->has_state) {
            memset(plan->state, 0, count);
            plan->has_state = true;
        }
        plan->state[i] = OCRISCV_JIT_IR_DEAD_SKIP;
        plan->state[i + 1U] = OCRISCV_JIT_IR_SUPEROP_HEAD;
        ocriscv_jit_superop_t *s = &plan->sop[i + 1U];
        s->kind   = OCRISCV_JIT_SOP_ALU_IMM32;
        s->dst    = i2->rd;
        s->src0   = i1->rs1;
        s->src1   = 0U;
        s->src2   = 0U;
        s->imm0   = f1;
        s->imm1   = 0U;
        s->flags  = w1 ? 1U : 0U;
        s->simm32 = (int32_t)comb;
        plan->has_any_superop = true;
        hits++;
    }
    return hits;
}

/* ============================================================================
 * 2. Pluggable TB Loop Idiom Accelerator: `ext-xor32-reduce-loop`
 *
 * Matches 4-insn RV64 32-bit word XOR-reduction self-loop:
 *   0: lw   r_tmp, 0(r_ptr)
 *   1: xor  r_acc, r_acc, r_tmp
 *   2: addi r_ptr, r_ptr, 4
 *   3: bne  r_ptr, r_end, loop_start
 * ========================================================================== */

static bool ext_match_xor32_loop(void *cpu_ctx, const ocriscv_jit_insn_t *insns,
                                 uint32_t count, bool is_self_loop, uint32_t tb_flags,
                                 uint64_t start_pc, void *user,
                                 uint64_t *out_exit_pc, uint64_t *out_meta) {
    (void)cpu_ctx; (void)tb_flags; (void)user;
    if (!is_self_loop || count != 4U) return false;
    const ocriscv_jit_insn_t *ld  = &insns[0];
    const ocriscv_jit_insn_t *xr  = &insns[1];
    const ocriscv_jit_insn_t *add = &insns[2];
    const ocriscv_jit_insn_t *br  = &insns[3];

    /* 0: lw/lwu r_tmp, 0(r_ptr) */
    if (ld->ikind != OCRISCV_IKIND_INLINE || ld->opcode != 0x03U ||
        (ld->f3 != 2U && ld->f3 != 6U) || ext_imm_i(ld->insn) != 0) return false;
    bool is_signed_lw = (ld->f3 == 2U);
    uint8_t r_tmp = ld->rd;
    uint8_t r_ptr = ld->rs1;
    if (r_tmp == 0U || r_ptr == 0U || r_tmp == r_ptr) return false;

    /* 1: xor r_acc, r_acc, r_tmp */
    if (xr->ikind != OCRISCV_IKIND_INLINE || xr->opcode != 0x33U ||
        xr->f3 != 4U || xr->f7 != 0U) return false;
    uint8_t r_acc = xr->rd;
    if (r_acc == 0U || r_acc == r_tmp || r_acc == r_ptr) return false;
    if (!((xr->rs1 == r_acc && xr->rs2 == r_tmp) ||
          (xr->rs2 == r_acc && xr->rs1 == r_tmp))) return false;

    /* 2: addi r_ptr, r_ptr, 4 */
    if (add->ikind != OCRISCV_IKIND_INLINE || add->opcode != 0x13U ||
        add->f3 != 0U || add->rd != r_ptr || add->rs1 != r_ptr ||
        ext_imm_i(add->insn) != 4) return false;

    /* 3: bne r_ptr, r_end, start_pc */
    if (br->ikind != OCRISCV_IKIND_INLINE || br->opcode != 0x63U || br->f3 != 1U) return false;
    uint8_t r_end = 0U;
    if (br->rs1 == r_ptr) r_end = br->rs2;
    else if (br->rs2 == r_ptr) r_end = br->rs1;
    else return false;
    if (r_end == 0U || r_end == r_ptr || r_end == r_tmp || r_end == r_acc) return false;

    /* Verify backward target is start_pc */
    uint32_t raw_b = (((br->insn >> 31) & 1U) << 12) | (((br->insn >> 7) & 1U) << 11) |
                     (((br->insn >> 25) & 0x3FU) << 5) | (((br->insn >> 8) & 0xFU) << 1);
    int64_t b_off = (int64_t)((int32_t)((raw_b ^ (1U << 12)) - (1U << 12)));
    if (br->pc + (uint64_t)b_off != start_pc) return false;

    *out_exit_pc = br->pc + (uint64_t)br->len;
    *out_meta = ((uint64_t)r_ptr) |
                ((uint64_t)r_end << 8) |
                ((uint64_t)r_acc << 16) |
                ((uint64_t)r_tmp << 24) |
                ((uint64_t)(is_signed_lw ? 1U : 0U) << 32);
    return true;
}

static int64_t ext_exec_xor32_loop(void *cpu_ctx, uint64_t budget, uint64_t meta) {
    if (g_host == NULL || g_host->jit_cpu_regs == NULL ||
        g_host->jit_cpu_translate_ram == NULL) {
        return 0;
    }
    uint64_t *regs = g_host->jit_cpu_regs(cpu_ctx);
    if (regs == NULL) return 0;

    uint8_t r_ptr = (uint8_t)(meta & 0x1FU);
    uint8_t r_end = (uint8_t)((meta >> 8) & 0x1FU);
    uint8_t r_acc = (uint8_t)((meta >> 16) & 0x1FU);
    uint8_t r_tmp = (uint8_t)((meta >> 24) & 0x1FU);
    bool is_signed = ((meta >> 32) & 1ULL) != 0ULL;

    uint64_t ptr = regs[r_ptr];
    uint64_t end = regs[r_end];
    if ((ptr & 3ULL) != 0ULL || end <= ptr || ((end - ptr) & 3ULL) != 0ULL) {
        return 0;
    }
    uint64_t total_iters = (end - ptr) >> 2;
    uint64_t max_iters = budget / 4ULL;
    if (total_iters < 4ULL || max_iters == 0ULL) return 0;

    uint64_t want_iters = (total_iters < max_iters) ? total_iters : max_iters;
    uint64_t acc = regs[r_acc];
    uint64_t last_val = regs[r_tmp];
    uint64_t done_iters = 0ULL;

    while (done_iters < want_iters) {
        uint32_t page_rem = 0U;
        const uint8_t *hp = g_host->jit_cpu_translate_ram(cpu_ctx, ptr, false, &page_rem);
        if (hp == NULL || page_rem < 4U) break;
        uint64_t chunk_iters = page_rem >> 2;
        if (chunk_iters > (want_iters - done_iters)) {
            chunk_iters = want_iters - done_iters;
        }
        uint32_t xor32 = 0U;
        uint64_t k = 0ULL;
        /* Unrolled 64-bit 2-word batch XOR */
        for (; k + 2ULL <= chunk_iters; k += 2ULL) {
            uint64_t pair = 0ULL;
            memcpy(&pair, hp + (k << 2), 8U);
            xor32 ^= (uint32_t)pair ^ (uint32_t)(pair >> 32);
        }
        for (; k < chunk_iters; ++k) {
            uint32_t w = 0U;
            memcpy(&w, hp + (k << 2), 4U);
            xor32 ^= w;
        }
        uint32_t tail_w = 0U;
        memcpy(&tail_w, hp + ((chunk_iters - 1ULL) << 2), 4U);
        last_val = is_signed ? (uint64_t)(int64_t)(int32_t)tail_w : (uint64_t)tail_w;
        acc ^= is_signed ? (uint64_t)(int64_t)(int32_t)xor32 : (uint64_t)xor32;
        ptr += (chunk_iters << 2);
        done_iters += chunk_iters;
    }

    if (done_iters == 0ULL) return 0;
    regs[r_ptr] = ptr;
    regs[r_acc] = acc;
    regs[r_tmp] = last_val;
    int64_t steps = (int64_t)(done_iters * 4ULL);
    return (ptr == end) ? steps : -steps;
}

/* ============================================================================
 * 3. External Dynamic Native-Codegen JIT Backend (`mini-native-jit`)
 *
 * Emits real host machine code (System V AMD64 on x86-64; AAPCS64 on AArch64)
 * into `arena->write_base`, invokes `core_abi->run_opt_passes` to lower
 * Pass-1.5 Super-Ops natively, natively translates hot integer RV64 ops
 * (`LUI`, `ADDI`, `ADDIW`, `ADD`, `SUB`, `XOR`, `OR`, `AND`, `SOP_ALU_IMM32`),
 * chains direct branches via `patch_chain`, and delegates complex instructions
 * inline to `core_abi->step_guest_insn`.
 * ========================================================================== */

typedef struct {
    const ocriscv_jit_core_abi_t *abi;
    uint32_t                      exit_epilogue_off;
} mini_jit_hart_t;

static inline ocriscv_jit_target_caps_t mini_target_caps(void) {
    ocriscv_jit_target_caps_t caps;
    memset(&caps, 0, sizeof(caps));
    caps.cap_mask = OCRISCV_JIT_CAP_ALU_IMM32;
    return caps;
}

#if defined(__x86_64__) && !defined(_WIN32)

typedef struct {
    uint8_t *wbuf;
    uint32_t pos;
    uint32_t cap;
    bool     ovf;
} mini_x64_buf_t;

static inline void mx_u8(mini_x64_buf_t *b, uint8_t v) {
    if (b->pos + 1U > b->cap) { b->ovf = true; return; }
    b->wbuf[b->pos++] = v;
}
static inline void mx_u32(mini_x64_buf_t *b, uint32_t v) {
    if (b->pos + 4U > b->cap) { b->ovf = true; return; }
    memcpy(b->wbuf + b->pos, &v, 4U);
    b->pos += 4U;
}
static inline void mx_u64(mini_x64_buf_t *b, uint64_t v) {
    if (b->pos + 8U > b->cap) { b->ovf = true; return; }
    memcpy(b->wbuf + b->pos, &v, 8U);
    b->pos += 8U;
}
static inline void mx_patch_rel32(uint8_t *wbuf, uint32_t disp_off, uint32_t target_off) {
    int32_t rel = (int32_t)(target_off - (disp_off + 4U));
    memcpy(wbuf + disp_off, &rel, 4U);
}
/* rbx = cpu_ctx, r12 = budget */
static inline void mx_load_gpr64_rax(mini_x64_buf_t *b, uint32_t off_regs, uint8_t g) {
    if (g == 0U) { mx_u8(b, 0x31U); mx_u8(b, 0xC0U); return; } /* xor eax, eax */
    int32_t d = (int32_t)(off_regs + (uint32_t)g * 8U);
    mx_u8(b, 0x48U); mx_u8(b, 0x8BU); mx_u8(b, 0x83U); mx_u32(b, (uint32_t)d); /* mov rax, [rbx+d] */
}
static inline void mx_load_gpr64_rcx(mini_x64_buf_t *b, uint32_t off_regs, uint8_t g) {
    if (g == 0U) { mx_u8(b, 0x31U); mx_u8(b, 0xC9U); return; } /* xor ecx, ecx */
    int32_t d = (int32_t)(off_regs + (uint32_t)g * 8U);
    mx_u8(b, 0x48U); mx_u8(b, 0x8BU); mx_u8(b, 0x8BU); mx_u32(b, (uint32_t)d); /* mov rcx, [rbx+d] */
}
static inline void mx_store_gpr64_rax(mini_x64_buf_t *b, uint32_t off_regs, uint8_t g) {
    if (g == 0U) return;
    int32_t d = (int32_t)(off_regs + (uint32_t)g * 8U);
    mx_u8(b, 0x48U); mx_u8(b, 0x89U); mx_u8(b, 0x83U); mx_u32(b, (uint32_t)d); /* mov [rbx+d], rax */
}
static inline void mx_mov_rax_imm64(mini_x64_buf_t *b, uint64_t v) {
    mx_u8(b, 0x48U); mx_u8(b, 0xB8U); mx_u64(b, v);
}
static inline void mx_jmp_to(mini_x64_buf_t *b, uint32_t target_off) {
    mx_u8(b, 0xE9U);
    int32_t rel = (int32_t)(target_off - (b->pos + 4U));
    mx_u32(b, (uint32_t)rel);
}
static inline uint32_t mx_aligned_jmp_placeholder(mini_x64_buf_t *b) {
    while (((b->pos + 1U) & 63U) > 60U) mx_u8(b, 0x90U);
    mx_u8(b, 0xE9U);
    uint32_t off = b->pos;
    mx_u32(b, 0U);
    return off;
}

static bool mini_x64_init_hart(const ocriscv_jit_code_arena_t *arena,
                               const ocriscv_jit_core_abi_t *core_abi,
                               void *backend_user,
                               uint32_t *out_trampoline_end,
                               ocriscv_jit_enter_fn *out_enter_fn,
                               void **out_hart_priv) {
    (void)backend_user;
    mini_jit_hart_t *st = (mini_jit_hart_t *)calloc(1U, sizeof(*st));
    if (st == NULL) return false;
    st->abi = core_abi;

    mini_x64_buf_t b = { arena->write_base, 0U, arena->main_cap, false };
    /* Prologue: push rbx; push r12; sub rsp, 8 (16B stack alignment for SysV C calls!)
     * rdi = ctx, rsi = budget, rdx = tb_entry */
    mx_u8(&b, 0x53U);                                     /* push rbx */
    mx_u8(&b, 0x41U); mx_u8(&b, 0x54U);                   /* push r12 */
    mx_u8(&b, 0x48U); mx_u8(&b, 0x83U); mx_u8(&b, 0xECU); mx_u8(&b, 0x08U); /* sub rsp, 8 */
    mx_u8(&b, 0x48U); mx_u8(&b, 0x89U); mx_u8(&b, 0xFBU); /* mov rbx, rdi */
    mx_u8(&b, 0x49U); mx_u8(&b, 0x89U); mx_u8(&b, 0xF4U); /* mov r12, rsi */
    mx_u8(&b, 0xFFU); mx_u8(&b, 0xE2U);                   /* jmp rdx */

    st->exit_epilogue_off = b.pos;
    mx_u8(&b, 0x4CU); mx_u8(&b, 0x89U); mx_u8(&b, 0xE0U); /* mov rax, r12 */
    mx_u8(&b, 0x48U); mx_u8(&b, 0x83U); mx_u8(&b, 0xC4U); mx_u8(&b, 0x08U); /* add rsp, 8 */
    mx_u8(&b, 0x41U); mx_u8(&b, 0x5CU);                   /* pop r12 */
    mx_u8(&b, 0x5BU);                                     /* pop rbx */
    mx_u8(&b, 0xC3U);                                     /* ret */
    while ((b.pos & 15U) != 0U) mx_u8(&b, 0x90U);

    if (b.ovf) { free(st); return false; }
    core_abi->os_publish_code(arena->jit_handle, 0U, b.pos);
    *out_trampoline_end = b.pos;
    memcpy(out_enter_fn, &arena->exec_base, sizeof(*out_enter_fn));
    *out_hart_priv = st;
    return true;
}

static void mini_x64_emit_chain_exit(mini_x64_buf_t *b, const mini_jit_hart_t *st,
                                     uint64_t next_pc, uint64_t page_base_va,
                                     uint32_t flags, uint32_t pa_page, bool allow_chain) {
    const ocriscv_jit_core_abi_t *abi = st->abi;
    mx_mov_rax_imm64(b, next_pc);
    mx_u8(b, 0x48U); mx_u8(b, 0x89U); mx_u8(b, 0x83U); mx_u32(b, abi->off_pc); /* mov [rbx+off_pc], rax */
    bool same_page = ((next_pc & ~0xFFFULL) == page_base_va);
    if (allow_chain && same_page) {
        uint32_t patch_off = mx_aligned_jmp_placeholder(b);
        /* Record pending chain patch metadata for the core dispatcher */
        mx_u8(b, 0xC7U); mx_u8(b, 0x83U); mx_u32(b, abi->off_jit_last_patch_off); mx_u32(b, patch_off);
        mx_u8(b, 0xC7U); mx_u8(b, 0x83U); mx_u32(b, abi->off_jit_last_patch_flags); mx_u32(b, flags);
        mx_u8(b, 0xC7U); mx_u8(b, 0x83U); mx_u32(b, abi->off_jit_last_patch_pa_page); mx_u32(b, pa_page);
        mx_u8(b, 0xC6U); mx_u8(b, 0x83U); mx_u32(b, abi->off_jit_last_patch_is_cross); mx_u8(b, 0U);
    }
    mx_jmp_to(b, st->exit_epilogue_off);
}

static uint32_t mini_x64_compile_tb(const ocriscv_jit_code_arena_t *arena,
                                    void *hart_priv, void *cpu_ctx,
                                    const ocriscv_jit_tb_front_t *front,
                                    uint32_t tb_start_off, uint32_t tb_buf_cap,
                                    bool is_tier0, void *backend_user) {
    (void)cpu_ctx; (void)is_tier0; (void)backend_user;
    const mini_jit_hart_t *st = (const mini_jit_hart_t *)hart_priv;
    const ocriscv_jit_core_abi_t *abi = st->abi;
    const ocriscv_jit_insn_t *insns = front->insns;
    uint16_t count = front->count;

    ocriscv_jit_target_caps_t caps = mini_target_caps();
    ocriscv_jit_opt_plan_t plan;
    abi->run_opt_passes(insns, count, &caps, false, front->is_single_step,
                        front->tb_traits, front->load_clobber_mask,
                        front->tb_traits_valid, &plan);

    mini_x64_buf_t b = { arena->write_base, tb_start_off, tb_buf_cap, false };

    /* Entry guard: cmp r12, count; jl guard_exit; cmp dword [rbx+async_exit_flags], 0; jne guard_exit */
    mx_u8(&b, 0x49U); mx_u8(&b, 0x81U); mx_u8(&b, 0xFCU); mx_u32(&b, (uint32_t)count);
    mx_u8(&b, 0x0FU); mx_u8(&b, 0x8CU); uint32_t jl_off = b.pos; mx_u32(&b, 0U);
    mx_u8(&b, 0x83U); mx_u8(&b, 0xBBU); mx_u32(&b, abi->off_async_exit_flags); mx_u8(&b, 0U);
    mx_u8(&b, 0x0FU); mx_u8(&b, 0x85U); uint32_t jne_off = b.pos; mx_u32(&b, 0U);

    uintptr_t step_fn_addr = 0U;
    memcpy(&step_fn_addr, &abi->step_guest_insn, sizeof(step_fn_addr));

    for (uint16_t i = 0U; i < count; ++i) {
        const ocriscv_jit_insn_t *in = &insns[i];
        uint8_t state = plan.has_state ? plan.state[i] : OCRISCV_JIT_IR_NORMAL;

        if (state == OCRISCV_JIT_IR_DEAD_SKIP) {
            /* Decrement budget by 1 for the fused instruction */
            mx_u8(&b, 0x49U); mx_u8(&b, 0xFFU); mx_u8(&b, 0xCCU); /* dec r12 */
            continue;
        }

        bool handled_native = false;
        if (state == OCRISCV_JIT_IR_SUPEROP_HEAD && plan.sop[i].kind == OCRISCV_JIT_SOP_ALU_IMM32) {
            const ocriscv_jit_superop_t *s = &plan.sop[i];
            if (s->dst != 0U) {
                mx_load_gpr64_rax(&b, abi->off_regs, s->src0);
                uint8_t subop = (s->imm0 == 0U) ? 0xC0U : (s->imm0 == 4U) ? 0xF0U :
                                (s->imm0 == 6U) ? 0xC8U : 0xE0U;
                if (s->flags & 1U) {
                    mx_u8(&b, 0x81U); mx_u8(&b, subop); mx_u32(&b, (uint32_t)s->simm32);
                    mx_u8(&b, 0x48U); mx_u8(&b, 0x63U); mx_u8(&b, 0xC0U); /* movsxd rax, eax */
                } else {
                    mx_u8(&b, 0x48U); mx_u8(&b, 0x81U); mx_u8(&b, subop); mx_u32(&b, (uint32_t)s->simm32);
                }
                mx_store_gpr64_rax(&b, abi->off_regs, s->dst);
            }
            mx_u8(&b, 0x49U); mx_u8(&b, 0xFFU); mx_u8(&b, 0xCCU); /* dec r12 */
            handled_native = true;
        } else if (in->ikind == OCRISCV_IKIND_INLINE) {
            if (in->opcode == 0x37U) { /* LUI */
                if (in->rd != 0U) {
                    uint64_t val = (uint64_t)(int64_t)(int32_t)(in->insn & 0xFFFFF000U);
                    mx_mov_rax_imm64(&b, val);
                    mx_store_gpr64_rax(&b, abi->off_regs, in->rd);
                }
                mx_u8(&b, 0x49U); mx_u8(&b, 0xFFU); mx_u8(&b, 0xCCU);
                handled_native = true;
            } else if ((in->opcode == 0x13U || in->opcode == 0x1BU) &&
                       (in->f3 == 0U || (in->opcode == 0x13U && (in->f3 == 4U || in->f3 == 6U || in->f3 == 7U)))) {
                if (in->rd != 0U) {
                    int32_t imm = ext_imm_i(in->insn);
                    mx_load_gpr64_rax(&b, abi->off_regs, in->rs1);
                    uint8_t subop = (in->f3 == 0U) ? 0xC0U : (in->f3 == 4U) ? 0xF0U :
                                    (in->f3 == 6U) ? 0xC8U : 0xE0U;
                    if (in->opcode == 0x1BU) {
                        mx_u8(&b, 0x81U); mx_u8(&b, subop); mx_u32(&b, (uint32_t)imm);
                        mx_u8(&b, 0x48U); mx_u8(&b, 0x63U); mx_u8(&b, 0xC0U);
                    } else {
                        mx_u8(&b, 0x48U); mx_u8(&b, 0x81U); mx_u8(&b, subop); mx_u32(&b, (uint32_t)imm);
                    }
                    mx_store_gpr64_rax(&b, abi->off_regs, in->rd);
                }
                mx_u8(&b, 0x49U); mx_u8(&b, 0xFFU); mx_u8(&b, 0xCCU);
                handled_native = true;
            } else if (in->opcode == 0x33U && (in->f7 == 0U || (in->f7 == 0x20U && in->f3 == 0U)) &&
                       (in->f3 == 0U || in->f3 == 4U || in->f3 == 6U || in->f3 == 7U)) {
                if (in->rd != 0U) {
                    mx_load_gpr64_rax(&b, abi->off_regs, in->rs1);
                    mx_load_gpr64_rcx(&b, abi->off_regs, in->rs2);
                    uint8_t opb = (in->f3 == 0U) ? ((in->f7 == 0x20U) ? 0x29U : 0x01U) :
                                  (in->f3 == 4U) ? 0x31U : (in->f3 == 6U) ? 0x09U : 0x21U;
                    mx_u8(&b, 0x48U); mx_u8(&b, opb); mx_u8(&b, 0xC8U); /* op rax, rcx */
                    mx_store_gpr64_rax(&b, abi->off_regs, in->rd);
                }
                mx_u8(&b, 0x49U); mx_u8(&b, 0xFFU); mx_u8(&b, 0xCCU);
                handled_native = true;
            }
        }

        if (!handled_native) {
            /* Call core_abi->step_guest_insn(rbx, insn, pc, len):
             *   +1 -> dec r12, continue
             *   -1 -> dec r12, jmp exit_epilogue
             *    0 -> jmp exit_epilogue */
            mx_u8(&b, 0x48U); mx_u8(&b, 0x89U); mx_u8(&b, 0xDFU);          /* mov rdi, rbx */
            mx_u8(&b, 0xBEU); mx_u32(&b, in->insn);                        /* mov esi, insn */
            mx_u8(&b, 0x48U); mx_u8(&b, 0xBAU); mx_u64(&b, in->pc);        /* mov rdx, pc */
            mx_u8(&b, 0xB9U); mx_u32(&b, (uint32_t)in->len);               /* mov ecx, len */
            mx_mov_rax_imm64(&b, (uint64_t)step_fn_addr);
            mx_u8(&b, 0xFFU); mx_u8(&b, 0xD0U);                            /* call rax */
            mx_u8(&b, 0x85U); mx_u8(&b, 0xC0U);                            /* test eax, eax */
            mx_u8(&b, 0x0FU); mx_u8(&b, 0x84U);
            mx_u32(&b, st->exit_epilogue_off - (b.pos + 4U));              /* jz exit_epilogue (0 retired) */
            mx_u8(&b, 0x49U); mx_u8(&b, 0xFFU); mx_u8(&b, 0xCCU);          /* dec r12 (1 retired) */
            mx_u8(&b, 0x85U); mx_u8(&b, 0xC0U);                            /* test eax, eax */
            mx_u8(&b, 0x0FU); mx_u8(&b, 0x88U);
            mx_u32(&b, st->exit_epilogue_off - (b.pos + 4U));              /* js exit_epilogue (-1 exit) */
        }

        if (i + 1U == count) {
            uint64_t fall_pc = in->pc + (uint64_t)in->len;
            mini_x64_emit_chain_exit(&b, st, fall_pc, front->page_base_va,
                                     front->flags, front->ram_page_4k,
                                     !front->is_single_step && !front->is_cross_page_tb);
        }
    }

    uint32_t guard_off = b.pos;
    if (!b.ovf) {
        mx_patch_rel32(b.wbuf, jl_off, guard_off);
        mx_patch_rel32(b.wbuf, jne_off, guard_off);
    }
    mx_mov_rax_imm64(&b, front->start_pc);
    mx_u8(&b, 0x48U); mx_u8(&b, 0x89U); mx_u8(&b, 0x83U); mx_u32(&b, abi->off_pc);
    mx_jmp_to(&b, st->exit_epilogue_off);

    if (b.ovf) return 0U;
    abi->os_publish_code(arena->jit_handle, tb_start_off, b.pos);
    return b.pos;
}

static void mini_x64_patch_chain(const ocriscv_jit_code_arena_t *arena,
                                 void *hart_priv, uint32_t patch_off,
                                 uint32_t target_off, void *backend_user) {
    (void)backend_user;
    const mini_jit_hart_t *st = (const mini_jit_hart_t *)hart_priv;
    if ((patch_off & 63U) > 60U) return;
    if (target_off != 0U) {
        mx_patch_rel32(arena->write_base, patch_off, target_off);
    } else {
        memset(arena->write_base + patch_off, 0, 4U);
    }
    st->abi->os_publish_code(arena->jit_handle, patch_off, patch_off + 4U);
}

static void mini_destroy_hart(void *hart_priv, void *backend_user) {
    (void)backend_user;
    free(hart_priv);
}

#define MINI_BACKEND_SUPPORTED 1
#define MINI_HOST_ARCH_STR     "x86_64"
#define MINI_INIT_FN           mini_x64_init_hart
#define MINI_COMPILE_FN        mini_x64_compile_tb
#define MINI_PATCH_FN          mini_x64_patch_chain

#elif defined(__aarch64__)

typedef struct {
    uint8_t *wbuf;
    uint32_t pos;
    uint32_t cap;
    bool     ovf;
} mini_a64_buf_t;

static inline void ma_w(mini_a64_buf_t *b, uint32_t w) {
    if (b->pos + 4U > b->cap) { b->ovf = true; return; }
    memcpy(b->wbuf + b->pos, &w, 4U);
    b->pos += 4U;
}
static inline void ma_imm64(mini_a64_buf_t *b, uint32_t rd, uint64_t v) {
    ma_w(b, 0xD2800000U | (((uint32_t)(v & 0xFFFFULL)) << 5) | rd);
    if ((v >> 16) != 0ULL) {
        if ((v >> 16) & 0xFFFFULL)
            ma_w(b, 0xF2A00000U | (((uint32_t)((v >> 16) & 0xFFFFULL)) << 5) | rd);
        if ((v >> 32) & 0xFFFFULL)
            ma_w(b, 0xF2C00000U | (((uint32_t)((v >> 32) & 0xFFFFULL)) << 5) | rd);
        if ((v >> 48) & 0xFFFFULL)
            ma_w(b, 0xF2E00000U | (((uint32_t)((v >> 48) & 0xFFFFULL)) << 5) | rd);
    }
}
static inline void ma_ldr64_x19(mini_a64_buf_t *b, uint32_t rt, uint32_t byte_off) {
    ma_w(b, 0xF9400000U | ((byte_off >> 3) << 10) | (19U << 5) | rt);
}
static inline void ma_str64_x19(mini_a64_buf_t *b, uint32_t rt, uint32_t byte_off) {
    ma_w(b, 0xF9000000U | ((byte_off >> 3) << 10) | (19U << 5) | rt);
}
static inline void ma_str32_x19(mini_a64_buf_t *b, uint32_t rt, uint32_t byte_off) {
    ma_w(b, 0xB9000000U | ((byte_off >> 2) << 10) | (19U << 5) | rt);
}
static inline void ma_str8_x19(mini_a64_buf_t *b, uint32_t rt, uint32_t byte_off) {
    ma_w(b, 0x39000000U | (byte_off << 10) | (19U << 5) | rt);
}
static inline void ma_b_to(mini_a64_buf_t *b, uint32_t target_off) {
    uint32_t imm26 = ((target_off - b->pos) >> 2) & 0x03FFFFFFU;
    ma_w(b, 0x14000000U | imm26);
}

static bool mini_a64_init_hart(const ocriscv_jit_code_arena_t *arena,
                               const ocriscv_jit_core_abi_t *core_abi,
                               void *backend_user,
                               uint32_t *out_trampoline_end,
                               ocriscv_jit_enter_fn *out_enter_fn,
                               void **out_hart_priv) {
    (void)backend_user;
    mini_jit_hart_t *st = (mini_jit_hart_t *)calloc(1U, sizeof(*st));
    if (st == NULL) return false;
    st->abi = core_abi;

    mini_a64_buf_t b = { arena->write_base, 0U, arena->main_cap, false };
    /* x19 = cpu_ctx, x20 = budget; save x19,x20 and x29,x30 */
    ma_w(&b, 0xD503245FU); /* bti c */
    ma_w(&b, 0xA9BF7BFDU); /* stp x29, x30, [sp, #-16]! */
    ma_w(&b, 0xA9BF53F3U); /* stp x19, x20, [sp, #-16]! */
    ma_w(&b, 0xAA0003F3U); /* mov x19, x0 */
    ma_w(&b, 0xAA0103F4U); /* mov x20, x1 */
    ma_w(&b, 0xD61F0040U); /* br x2 */

    st->exit_epilogue_off = b.pos;
    ma_w(&b, 0xAA1403E0U); /* mov x0, x20 */
    ma_w(&b, 0xA8C153F3U); /* ldp x19, x20, [sp], #16 */
    ma_w(&b, 0xA8C17BFDU); /* ldp x29, x30, [sp], #16 */
    ma_w(&b, 0xD65F03C0U); /* ret */

    if (b.ovf) { free(st); return false; }
    core_abi->os_publish_code(arena->jit_handle, 0U, b.pos);
    *out_trampoline_end = b.pos;
    memcpy(out_enter_fn, &arena->exec_base, sizeof(*out_enter_fn));
    *out_hart_priv = st;
    return true;
}

static uint32_t mini_a64_compile_tb(const ocriscv_jit_code_arena_t *arena,
                                    void *hart_priv, void *cpu_ctx,
                                    const ocriscv_jit_tb_front_t *front,
                                    uint32_t tb_start_off, uint32_t tb_buf_cap,
                                    bool is_tier0, void *backend_user) {
    (void)cpu_ctx; (void)is_tier0; (void)backend_user;
    const mini_jit_hart_t *st = (const mini_jit_hart_t *)hart_priv;
    const ocriscv_jit_core_abi_t *abi = st->abi;
    const ocriscv_jit_insn_t *insns = front->insns;
    uint16_t count = front->count;

    ocriscv_jit_target_caps_t caps = mini_target_caps();
    ocriscv_jit_opt_plan_t plan;
    abi->run_opt_passes(insns, count, &caps, false, front->is_single_step,
                        front->tb_traits, front->load_clobber_mask,
                        front->tb_traits_valid, &plan);

    mini_a64_buf_t b = { arena->write_base, tb_start_off, tb_buf_cap, false };
    ma_w(&b, 0xD503249FU); /* bti j */

    /* Entry guard: cmp x20, count; b.lt guard; ldr w9, [x19, async_exit_flags]; cbnz w9, guard */
    ma_imm64(&b, 9U, (uint64_t)count);
    ma_w(&b, 0xEB09029FU); /* cmp x20, x9 */
    uint32_t blt_off = b.pos; ma_w(&b, 0x5400000BU); /* b.lt */
    ma_w(&b, 0xB9400000U | ((abi->off_async_exit_flags >> 2) << 10) | (19U << 5) | 9U);
    uint32_t cbnz_off = b.pos; ma_w(&b, 0x35000009U); /* cbnz w9 */

    uintptr_t step_fn_addr = 0U;
    memcpy(&step_fn_addr, &abi->step_guest_insn, sizeof(step_fn_addr));

    for (uint16_t i = 0U; i < count; ++i) {
        const ocriscv_jit_insn_t *in = &insns[i];
        uint8_t state = plan.has_state ? plan.state[i] : OCRISCV_JIT_IR_NORMAL;
        if (state == OCRISCV_JIT_IR_DEAD_SKIP) {
            ma_w(&b, 0xD1000694U); /* sub x20, x20, #1 */
            continue;
        }
        bool handled_native = false;
        if (state == OCRISCV_JIT_IR_SUPEROP_HEAD && plan.sop[i].kind == OCRISCV_JIT_SOP_ALU_IMM32) {
            const ocriscv_jit_superop_t *s = &plan.sop[i];
            if (s->dst != 0U) {
                if (s->src0 == 0U) ma_imm64(&b, 9U, 0ULL);
                else ma_ldr64_x19(&b, 9U, abi->off_regs + (uint32_t)s->src0 * 8U);
                bool is_w = (s->flags & 1U) != 0U;
                ma_imm64(&b, 10U, is_w ? (uint64_t)(uint32_t)s->simm32 : (uint64_t)(int64_t)s->simm32);
                uint32_t sf = is_w ? 0U : 0x80000000U;
                uint32_t base = (s->imm0 == 0U) ? 0x0B000000U :
                                (s->imm0 == 4U) ? 0x4A000000U :
                                (s->imm0 == 6U) ? 0x2A000000U : 0x0A000000U;
                ma_w(&b, sf | base | (10U << 16) | (9U << 5) | 9U);
                if (is_w) ma_w(&b, 0x93407D29U); /* sxtw x9, w9 */
                ma_str64_x19(&b, 9U, abi->off_regs + (uint32_t)s->dst * 8U);
            }
            ma_w(&b, 0xD1000694U); /* sub x20, x20, #1 */
            handled_native = true;
        } else if (in->ikind == OCRISCV_IKIND_INLINE && in->opcode == 0x37U) {
            if (in->rd != 0U) {
                uint64_t val = (uint64_t)(int64_t)(int32_t)(in->insn & 0xFFFFF000U);
                ma_imm64(&b, 9U, val);
                ma_str64_x19(&b, 9U, abi->off_regs + (uint32_t)in->rd * 8U);
            }
            ma_w(&b, 0xD1000694U);
            handled_native = true;
        }

        if (!handled_native) {
            ma_w(&b, 0xAA1303E0U); /* mov x0, x19 */
            ma_imm64(&b, 1U, (uint64_t)in->insn);
            ma_imm64(&b, 2U, in->pc);
            ma_imm64(&b, 3U, (uint64_t)in->len);
            ma_imm64(&b, 16U, (uint64_t)step_fn_addr);
            ma_w(&b, 0xD63F0200U); /* blr x16 */
            /* if w0 == 0 -> exit_epilogue */
            uint32_t d0 = ((st->exit_epilogue_off - b.pos) >> 2) & 0x7FFFFU;
            ma_w(&b, 0x34000000U | (d0 << 5) | 0U); /* cbz w0, exit_epilogue */
            ma_w(&b, 0xD1000694U); /* sub x20, x20, #1 */
            /* if bit 31 of w0 set (< 0) -> exit_epilogue */
            uint32_t d1 = ((st->exit_epilogue_off - b.pos) >> 2) & 0x3FFFU;
            ma_w(&b, 0x37F80000U | (d1 << 5) | 0U); /* tbnz w0, #31, exit_epilogue */
        }

        if (i + 1U == count) {
            uint64_t fall_pc = in->pc + (uint64_t)in->len;
            ma_imm64(&b, 9U, fall_pc);
            ma_str64_x19(&b, 9U, abi->off_pc);
            bool same_page = ((fall_pc & ~0xFFFULL) == front->page_base_va);
            if (!front->is_single_step && !front->is_cross_page_tb && same_page) {
                uint32_t patch_off = b.pos;
                ma_w(&b, 0xD503201FU); /* nop patch slot */
                ma_imm64(&b, 9U, (uint64_t)patch_off);
                ma_str32_x19(&b, 9U, abi->off_jit_last_patch_off);
                ma_imm64(&b, 9U, (uint64_t)front->flags);
                ma_str32_x19(&b, 9U, abi->off_jit_last_patch_flags);
                ma_imm64(&b, 9U, (uint64_t)front->ram_page_4k);
                ma_str32_x19(&b, 9U, abi->off_jit_last_patch_pa_page);
                ma_str8_x19(&b, 31U, abi->off_jit_last_patch_is_cross);
            }
            ma_b_to(&b, st->exit_epilogue_off);
        }
    }

    uint32_t guard_off = b.pos;
    if (!b.ovf) {
        uint32_t imm19_0 = ((guard_off - blt_off) >> 2) & 0x7FFFFU;
        uint32_t w0 = 0x5400000BU | (imm19_0 << 5);
        memcpy(b.wbuf + blt_off, &w0, 4U);
        uint32_t imm19_1 = ((guard_off - cbnz_off) >> 2) & 0x7FFFFU;
        uint32_t w1 = 0x35000009U | (imm19_1 << 5);
        memcpy(b.wbuf + cbnz_off, &w1, 4U);
    }
    ma_imm64(&b, 9U, front->start_pc);
    ma_str64_x19(&b, 9U, abi->off_pc);
    ma_b_to(&b, st->exit_epilogue_off);

    if (b.ovf) return 0U;
    abi->os_publish_code(arena->jit_handle, tb_start_off, b.pos);
    return b.pos;
}

static void mini_a64_patch_chain(const ocriscv_jit_code_arena_t *arena,
                                 void *hart_priv, uint32_t patch_off,
                                 uint32_t target_off, void *backend_user) {
    (void)backend_user;
    const mini_jit_hart_t *st = (const mini_jit_hart_t *)hart_priv;
    uint32_t word = (target_off != 0U)
        ? (0x14000000U | (((target_off - patch_off) >> 2) & 0x03FFFFFFU))
        : 0xD503201FU;
    __atomic_store_n((uint32_t *)(arena->write_base + patch_off), word, __ATOMIC_RELEASE);
    st->abi->os_publish_code(arena->jit_handle, patch_off, patch_off + 4U);
}

static void mini_destroy_hart(void *hart_priv, void *backend_user) {
    (void)backend_user;
    free(hart_priv);
}

#define MINI_BACKEND_SUPPORTED 1
#define MINI_HOST_ARCH_STR     "aarch64"
#define MINI_INIT_FN           mini_a64_init_hart
#define MINI_COMPILE_FN        mini_a64_compile_tb
#define MINI_PATCH_FN          mini_a64_patch_chain

#else
#define MINI_BACKEND_SUPPORTED 0
#endif


/* ============================================================================
 * 4. Pluggable Custom Firmware SBI v3.0 Extension: `ext-sbi-fw-calc` (0x0A000042)
 * ========================================================================== */

static uint64_t ext_sbi_fw_probe(ocriscv_machine_t *machine, uint32_t eid, void *user) {
    (void)machine; (void)user;
    return (eid == 0x0A000042U) ? 0x30042ULL : 0ULL;
}

static int64_t ext_sbi_fw_handle(ocriscv_machine_t *machine, uint32_t hart,
                                 uint32_t eid, uint32_t fid,
                                 const uint64_t args[6], uint64_t *out_value,
                                 void *user) {
    (void)machine; (void)eid; (void)user;
    if (fid == 0U) {
        *out_value = args[0] * args[1] + args[2];
        return 0LL; /* SBI_SUCCESS */
    }
    if (fid == 1U) {
        *out_value = ((uint64_t)hart << 32) | (args[0] ^ 0x5B1300ULL);
        return 0LL;
    }
    return -2LL; /* SBI_ERR_NOT_SUPPORTED */
}

/* ============================================================================
 * Plugin Entry Point (`ocriscv_plugin_init`)
 * ========================================================================== */

OCRISCV_PLUGIN_EXPORT bool ocriscv_plugin_init(const ocriscv_host_api_t *host,
                                               const char *plugin_args) {
    (void)plugin_args;
    if (host == NULL || host->abi_version != OCRISCV_PLUGIN_ABI_VERSION) {
        return false;
    }
    if (host->struct_size < offsetof(ocriscv_host_api_t, jit_cpu_translate_ram) + sizeof(void *)) {
        return false;
    }
    g_host = host;

    /* 1. Register external Super-Op optimization pass */
    ocriscv_jit_opt_pass_t pass;
    memset(&pass, 0, sizeof(pass));
    pass.name            = "ext-fold-alu-imm";
    pass.description     = "External plugin pass folding chained ADDI/ADDIW/XORI/ORI/ANDI -> SOP_ALU_IMM32";
    pass.phase_order     = 205U;
    pass.req_tb_traits   = OCRISCV_JIT_TRAIT_ALU_IMM2 | OCRISCV_JIT_TRAIT_LEN_GE_2;
    pass.req_target_caps = OCRISCV_JIT_CAP_ALU_IMM32;
    pass.run             = ext_pass_fold_alu_imm;
    if (!host->register_jit_opt_pass(&pass)) {
        return false;
    }

    /* 2. Register external TB loop idiom accelerator */
    ocriscv_jit_idiom_t idiom;
    memset(&idiom, 0, sizeof(idiom));
    idiom.name          = "ext-xor32-reduce-loop";
    idiom.description   = "External plugin page-batched 32-bit word XOR-reduction loop accelerator";
    idiom.req_host_caps = 0ULL;
    idiom.loop_only     = true;
    idiom.forbid_smp    = true;
    idiom.is_4arg_pc    = false;
    idiom.match         = ext_match_xor32_loop;
    idiom.exec          = ext_exec_xor32_loop;
    if (!host->register_jit_idiom(&idiom)) {
        return false;
    }

#if MINI_BACKEND_SUPPORTED
    /* 3. Register external native-codegen host JIT backend */
    ocriscv_jit_backend_t be;
    memset(&be, 0, sizeof(be));
    be.name            = "mini-native-jit";
    be.host_arch       = MINI_HOST_ARCH_STR;
    be.description     = "External .so native-codegen JIT backend with Pass-1.5 SOP_ALU_IMM32 & TB chaining";
    be.max_tb_insns    = 64U;
    be.retry_insns     = 1U;
    be.max_tb_bytes    = 16384U;
    be.supports_tier0  = false;
    be.init_hart       = MINI_INIT_FN;
    be.destroy_hart    = mini_destroy_hart;
    be.compile_tb      = MINI_COMPILE_FN;
    be.patch_chain     = MINI_PATCH_FN;
    if (!host->register_jit_backend(&be)) {
        return false;
    }
#endif

    /* 4. Register external custom Firmware SBI v3.0 extension (0x0A000042) */
    if (host->struct_size >= offsetof(ocriscv_host_api_t, register_sbi_extension) + sizeof(void *) &&
        host->register_sbi_extension != NULL) {
        ocriscv_sbi_ext_t sbi_ext;
        memset(&sbi_ext, 0, sizeof(sbi_ext));
        sbi_ext.name      = "ext-sbi-fw-calc";
        sbi_ext.eid_start = 0x0A000042U;
        sbi_ext.eid_end   = 0x0A000042U;
        sbi_ext.probe     = ext_sbi_fw_probe;
        sbi_ext.handle    = ext_sbi_fw_handle;
        if (!host->register_sbi_extension(&sbi_ext)) {
            return false;
        }
    }

    return true;
}

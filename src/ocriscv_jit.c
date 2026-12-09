/*
 * OC-RISC-V QEMU TCG-Style x86_64 Dynamic Binary Translator (JIT).
 *
 * Portable C11 targeting both Linux x86_64 (System V AMD64 ABI, mmap)
 * and Windows x86_64 (Microsoft x64 ABI, VirtualAlloc).
 *
 * Maintains 100% bit-for-bit architectural parity with the C interpreter:
 *   - Exact retired instruction accounting (zero budget overshoot)
 *   - Exact Sv39 256-entry Software TLB permission & canonical checks
 *   - Exact physical 4 KiB page Self-Modifying Code (SMC) invalidation
 *   - Direct Translation Block (TB) chaining, self-loop fast paths,
 *     and inline JALR TB hash-table dispatch.
 */

#if defined(__linux__) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE
#endif

#include "ocriscv_jit.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#if RV_JIT_SUPPORTED
#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#elif defined(__linux__)
#include <sys/mman.h>
#endif
#endif

#if defined(__GNUC__) || defined(__clang__)
#define JIT_LIKELY(x)   __builtin_expect(!!(x), 1)
#define JIT_UNLIKELY(x) __builtin_expect(!!(x), 0)
#else
#define JIT_LIKELY(x)   (x)
#define JIT_UNLIKELY(x) (x)
#endif

/* Compile-time layout assertions for x86_64 codegen offsets */
_Static_assert(sizeof(rv64_tb_t) == 32, "rv64_tb_t must be 32 bytes for shift-5 indexing");
_Static_assert(offsetof(rv64_tb_t, pc) == 0, "rv64_tb_t.pc offset");
_Static_assert(offsetof(rv64_tb_t, satp) == 8, "rv64_tb_t.satp offset");
_Static_assert(offsetof(rv64_tb_t, code) == 16, "rv64_tb_t.code offset");
_Static_assert(offsetof(rv64_tb_t, flags) == 24, "rv64_tb_t.flags offset");
_Static_assert(offsetof(rv64_tb_t, insn_count) == 28, "rv64_tb_t.insn_count offset");
_Static_assert(offsetof(rv64_tb_t, valid) == 30, "rv64_tb_t.valid offset");
_Static_assert(offsetof(rv64_cpu_t, regs) == 0, "rv64_cpu_t.regs must be at offset 0");
_Static_assert(sizeof(rv64_tlb_entry_t) == 40, "rv64_tlb_entry_t must be 40 bytes");

#if RV_JIT_SUPPORTED

/* ============================================================================
 * x86_64 Register Numbers & Condition Codes
 * ========================================================================== */

enum {
    X64_RAX = 0,
    X64_RCX = 1,
    X64_RDX = 2,
    X64_RBX = 3,
    X64_RSP = 4,
    X64_RBP = 5,
    X64_RSI = 6,
    X64_RDI = 7,
    X64_R8  = 8,
    X64_R9  = 9,
    X64_R10 = 10,
    X64_R11 = 11,
    X64_R12 = 12,
    X64_R13 = 13,
    X64_R14 = 14,
    X64_R15 = 15
};

/* Pinned host registers across all TBs:
 *   RBX = rv64_cpu_t *ctx
 *   RBP = uint8_t *code_page_4k (SMC bitmap, 1 byte per 4 KiB physical RAM page)
 *   R12 = int64_t budget (remaining instructions)
 *   R13 = uint8_t **pages (ctx->pages)
 *   R14 = uint64_t ram_base (ctx->ram_base)
 *   R15 = uint64_t ram_size ((uint64_t)(uint32_t)ctx->ram_size)
 */

enum {
    X64_CC_B  = 0x82, /* JB  / JC  (unsigned <)  */
    X64_CC_AE = 0x83, /* JAE / JNC (unsigned >=) */
    X64_CC_E  = 0x84, /* JE  / JZ  (==)          */
    X64_CC_NE = 0x85, /* JNE / JNZ (!=)          */
    X64_CC_BE = 0x86, /* JBE       (unsigned <=) */
    X64_CC_A  = 0x87, /* JA        (unsigned >)  */
    X64_CC_L  = 0x8C, /* JL        (signed <)    */
    X64_CC_GE = 0x8D, /* JGE       (signed >=)   */
    X64_CC_LE = 0x8E, /* JLE       (signed <=)   */
    X64_CC_G  = 0x8F  /* JG        (signed >)    */
};

/* ALU opcode extensions for 0x81 / 0x83 */
enum {
    ALU_EXT_ADD = 0,
    ALU_EXT_OR  = 1,
    ALU_EXT_AND = 4,
    ALU_EXT_SUB = 5,
    ALU_EXT_XOR = 6,
    ALU_EXT_CMP = 7
};

/* Shift opcode extensions for 0xC1 / 0xD3 */
enum {
    SH_EXT_SHL = 4,
    SH_EXT_SHR = 5,
    SH_EXT_SAR = 7
};

/* ============================================================================
 * Code Buffer & x86_64 Micro-Assembler
 * ========================================================================== */

typedef struct {
    uint8_t *buf;
    uint32_t pos;
    uint32_t cap;
    bool overflow;
} jit_buf_t;

static inline void emit_u8(jit_buf_t *b, uint8_t v) {
    if (JIT_LIKELY(b->pos < b->cap)) {
        b->buf[b->pos++] = v;
    } else {
        b->overflow = true;
    }
}

static inline void emit_u32(jit_buf_t *b, uint32_t v) {
    if (JIT_LIKELY(b->pos + 4U <= b->cap)) {
        memcpy(b->buf + b->pos, &v, 4U);
        b->pos += 4U;
    } else {
        b->overflow = true;
    }
}

static inline void emit_i32(jit_buf_t *b, int32_t v) {
    emit_u32(b, (uint32_t)v);
}

static inline void emit_u64(jit_buf_t *b, uint64_t v) {
    if (JIT_LIKELY(b->pos + 8U <= b->cap)) {
        memcpy(b->buf + b->pos, &v, 8U);
        b->pos += 8U;
    } else {
        b->overflow = true;
    }
}

static inline void patch_rel32(uint8_t *buf, uint32_t patch_off, uint32_t target_off) {
    int32_t rel = (int32_t)((int64_t)target_off - (int64_t)(patch_off + 4U));
    memcpy(buf + patch_off, &rel, 4U);
}

static inline void emit_rex_w(jit_buf_t *b, int r, int x, int rm) {
    uint8_t rex = 0x48U | ((r >= 8) ? 4U : 0U) | ((x >= 8) ? 2U : 0U) | ((rm >= 8) ? 1U : 0U);
    emit_u8(b, rex);
}

static inline void emit_rex_opt(jit_buf_t *b, int r, int x, int rm) {
    uint8_t rex = 0x40U | ((r >= 8) ? 4U : 0U) | ((x >= 8) ? 2U : 0U) | ((rm >= 8) ? 1U : 0U);
    if (rex != 0x40U) {
        emit_u8(b, rex);
    }
}

static inline void emit_rex_byte(jit_buf_t *b, int r, int x, int rm, bool r_is_byte_reg, bool rm_is_byte_reg) {
    uint8_t rex = 0x40U | ((r >= 8) ? 4U : 0U) | ((x >= 8) ? 2U : 0U) | ((rm >= 8) ? 1U : 0U);
    if (rex != 0x40U || (r_is_byte_reg && r >= 4) || (rm_is_byte_reg && rm >= 4)) {
        emit_u8(b, rex);
    }
}

static inline void emit_modrm_reg(jit_buf_t *b, int reg, int rm) {
    emit_u8(b, (uint8_t)(0xC0U | ((reg & 7) << 3) | (rm & 7)));
}

static void emit_modrm_disp(jit_buf_t *b, int reg, int base, int32_t disp) {
    uint8_t r3 = (uint8_t)(reg & 7);
    uint8_t b3 = (uint8_t)(base & 7);
    uint8_t mod;
    if (disp == 0 && b3 != 5U) {
        mod = 0x00U;
    } else if (disp >= -128 && disp <= 127) {
        mod = 0x40U;
    } else {
        mod = 0x80U;
    }
    emit_u8(b, (uint8_t)(mod | (r3 << 3) | b3));
    if (b3 == 4U) {
        emit_u8(b, 0x24U); /* SIB for RSP/R12 base with no index */
    }
    if (mod == 0x40U) {
        emit_u8(b, (uint8_t)(int8_t)disp);
    } else if (mod == 0x80U) {
        emit_i32(b, disp);
    }
}

static void emit_modrm_sib_disp(jit_buf_t *b, int reg, int base, int idx, int scale, int32_t disp) {
    uint8_t r3 = (uint8_t)(reg & 7);
    uint8_t b3 = (uint8_t)(base & 7);
    uint8_t i3 = (uint8_t)(idx & 7);
    uint8_t mod;
    if (disp == 0 && b3 != 5U) {
        mod = 0x00U;
    } else if (disp >= -128 && disp <= 127) {
        mod = 0x40U;
    } else {
        mod = 0x80U;
    }
    emit_u8(b, (uint8_t)(mod | (r3 << 3) | 4U));
    emit_u8(b, (uint8_t)(((scale & 3) << 6) | (i3 << 3) | b3));
    if (mod == 0x40U) {
        emit_u8(b, (uint8_t)(int8_t)disp);
    } else if (mod == 0x80U) {
        emit_i32(b, disp);
    }
}

/* Basic instructions */
static void emit_push(jit_buf_t *b, int r) {
    if (r >= 8) emit_u8(b, 0x41U);
    emit_u8(b, (uint8_t)(0x50U + (r & 7)));
}

static void emit_pop(jit_buf_t *b, int r) {
    if (r >= 8) emit_u8(b, 0x41U);
    emit_u8(b, (uint8_t)(0x58U + (r & 7)));
}

static void emit_ret(jit_buf_t *b) {
    emit_u8(b, 0xC3U);
}

static void emit_xor_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_opt(b, src, 0, dst);
    emit_u8(b, 0x31U);
    emit_modrm_reg(b, src, dst);
}

static void emit_mov_r64_r64(jit_buf_t *b, int dst, int src) {
    if (dst == src) return;
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x8BU);
    emit_modrm_reg(b, dst, src);
}

static void emit_mov_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x8BU);
    emit_modrm_reg(b, dst, src);
}

/* Note: does NOT touch flags (safe even if flags are live) */
static void emit_mov_r64_imm64(jit_buf_t *b, int dst, uint64_t imm) {
    if (imm <= UINT32_MAX) {
        emit_rex_opt(b, 0, 0, dst);
        emit_u8(b, (uint8_t)(0xB8U + (dst & 7)));
        emit_u32(b, (uint32_t)imm);
    } else if ((int64_t)imm >= INT32_MIN && (int64_t)imm <= INT32_MAX) {
        emit_rex_w(b, 0, 0, dst);
        emit_u8(b, 0xC7U);
        emit_modrm_reg(b, 0, dst);
        emit_i32(b, (int32_t)(int64_t)imm);
    } else {
        emit_rex_w(b, 0, 0, dst);
        emit_u8(b, (uint8_t)(0xB8U + (dst & 7)));
        emit_u64(b, imm);
    }
}

static void emit_mov_r32_imm32(jit_buf_t *b, int dst, uint32_t imm) {
    emit_rex_opt(b, 0, 0, dst);
    emit_u8(b, (uint8_t)(0xB8U + (dst & 7)));
    emit_u32(b, imm);
}

static void emit_mov_r64_m64(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_w(b, dst, 0, base);
    emit_u8(b, 0x8BU);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_mov_r32_m32(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_opt(b, dst, 0, base);
    emit_u8(b, 0x8BU);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_mov_m64_r64(jit_buf_t *b, int base, int32_t disp, int src) {
    emit_rex_w(b, src, 0, base);
    emit_u8(b, 0x89U);
    emit_modrm_disp(b, src, base, disp);
}

static void emit_mov_m64_imm32(jit_buf_t *b, int base, int32_t disp, int32_t imm) {
    emit_rex_w(b, 0, 0, base);
    emit_u8(b, 0xC7U);
    emit_modrm_disp(b, 0, base, disp);
    emit_i32(b, imm);
}

static void emit_mov_m32_imm32(jit_buf_t *b, int base, int32_t disp, uint32_t imm) {
    emit_rex_opt(b, 0, 0, base);
    emit_u8(b, 0xC7U);
    emit_modrm_disp(b, 0, base, disp);
    emit_u32(b, imm);
}

static void emit_mov_m8_imm8(jit_buf_t *b, int base, int32_t disp, uint8_t imm) {
    emit_rex_opt(b, 0, 0, base);
    emit_u8(b, 0xC6U);
    emit_modrm_disp(b, 0, base, disp);
    emit_u8(b, imm);
}

static void emit_movzx_r32_m8(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_opt(b, dst, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB6U);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_movzx_r32_r8(jit_buf_t *b, int dst, int src) {
    emit_rex_byte(b, dst, 0, src, false, true);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB6U);
    emit_modrm_reg(b, dst, src);
}

static void emit_movsxd_r64_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x63U);
    emit_modrm_reg(b, dst, src);
}

/* Indexed memory loads/stores: [base + idx*scale + disp] */
static void emit_mov_r64_sib(jit_buf_t *b, int dst, int base, int idx, int scale, int32_t disp) {
    emit_rex_w(b, dst, idx, base);
    emit_u8(b, 0x8BU);
    emit_modrm_sib_disp(b, dst, base, idx, scale, disp);
}

static void emit_mov_r32_sib(jit_buf_t *b, int dst, int base, int idx, int scale, int32_t disp) {
    emit_rex_opt(b, dst, idx, base);
    emit_u8(b, 0x8BU);
    emit_modrm_sib_disp(b, dst, base, idx, scale, disp);
}

static void emit_movsxd_r64_sib(jit_buf_t *b, int dst, int base, int idx, int scale, int32_t disp) {
    emit_rex_w(b, dst, idx, base);
    emit_u8(b, 0x63U);
    emit_modrm_sib_disp(b, dst, base, idx, scale, disp);
}

static void emit_movsx_r64_m8_sib(jit_buf_t *b, int dst, int base, int idx) {
    emit_rex_w(b, dst, idx, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBEU);
    emit_modrm_sib_disp(b, dst, base, idx, 0, 0);
}

static void emit_movsx_r64_m16_sib(jit_buf_t *b, int dst, int base, int idx) {
    emit_rex_w(b, dst, idx, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBFU);
    emit_modrm_sib_disp(b, dst, base, idx, 0, 0);
}

static void emit_movzx_r32_m8_sib(jit_buf_t *b, int dst, int base, int idx) {
    emit_rex_opt(b, dst, idx, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB6U);
    emit_modrm_sib_disp(b, dst, base, idx, 0, 0);
}

static void emit_movzx_r32_m16_sib(jit_buf_t *b, int dst, int base, int idx) {
    emit_rex_opt(b, dst, idx, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB7U);
    emit_modrm_sib_disp(b, dst, base, idx, 0, 0);
}

static void emit_mov_sib_r8(jit_buf_t *b, int base, int idx, int src) {
    emit_rex_byte(b, src, idx, base, true, false);
    emit_u8(b, 0x88U);
    emit_modrm_sib_disp(b, src, base, idx, 0, 0);
}

static void emit_mov_sib_r16(jit_buf_t *b, int base, int idx, int src) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, src, idx, base);
    emit_u8(b, 0x89U);
    emit_modrm_sib_disp(b, src, base, idx, 0, 0);
}

static void emit_mov_sib_r32(jit_buf_t *b, int base, int idx, int src) {
    emit_rex_opt(b, src, idx, base);
    emit_u8(b, 0x89U);
    emit_modrm_sib_disp(b, src, base, idx, 0, 0);
}

static void emit_mov_sib_r64(jit_buf_t *b, int base, int idx, int src) {
    emit_rex_w(b, src, idx, base);
    emit_u8(b, 0x89U);
    emit_modrm_sib_disp(b, src, base, idx, 0, 0);
}

static void emit_lea_disp(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_w(b, dst, 0, base);
    emit_u8(b, 0x8DU);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_lea_sib(jit_buf_t *b, int dst, int base, int idx, int scale, int32_t disp) {
    emit_rex_w(b, dst, idx, base);
    emit_u8(b, 0x8DU);
    emit_modrm_sib_disp(b, dst, base, idx, scale, disp);
}

/* ALU immediate / reg / mem */
static void emit_alu_r64_imm(jit_buf_t *b, int ext, int dst, int32_t imm) {
    emit_rex_w(b, 0, 0, dst);
    if (imm >= -128 && imm <= 127) {
        emit_u8(b, 0x83U);
        emit_modrm_reg(b, ext, dst);
        emit_u8(b, (uint8_t)(int8_t)imm);
    } else {
        emit_u8(b, 0x81U);
        emit_modrm_reg(b, ext, dst);
        emit_i32(b, imm);
    }
}

static void emit_alu_r32_imm(jit_buf_t *b, int ext, int dst, int32_t imm) {
    emit_rex_opt(b, 0, 0, dst);
    if (imm >= -128 && imm <= 127) {
        emit_u8(b, 0x83U);
        emit_modrm_reg(b, ext, dst);
        emit_u8(b, (uint8_t)(int8_t)imm);
    } else {
        emit_u8(b, 0x81U);
        emit_modrm_reg(b, ext, dst);
        emit_i32(b, imm);
    }
}

static void emit_alu_m64_imm(jit_buf_t *b, int ext, int base, int32_t disp, int32_t imm) {
    emit_rex_w(b, 0, 0, base);
    if (imm >= -128 && imm <= 127) {
        emit_u8(b, 0x83U);
        emit_modrm_disp(b, ext, base, disp);
        emit_u8(b, (uint8_t)(int8_t)imm);
    } else {
        emit_u8(b, 0x81U);
        emit_modrm_disp(b, ext, base, disp);
        emit_i32(b, imm);
    }
}

static void emit_alu_r64_r64(jit_buf_t *b, uint8_t opcode, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, opcode);
    emit_modrm_reg(b, dst, src);
}

static void emit_alu_r64_m64(jit_buf_t *b, uint8_t opcode, int dst, int base, int32_t disp) {
    emit_rex_w(b, dst, 0, base);
    emit_u8(b, opcode);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_alu_m64_r64(jit_buf_t *b, uint8_t opcode, int base, int32_t disp, int src) {
    emit_rex_w(b, src, 0, base);
    emit_u8(b, opcode);
    emit_modrm_disp(b, src, base, disp);
}

static void emit_alu_r32_m32(jit_buf_t *b, uint8_t opcode, int dst, int base, int32_t disp) {
    emit_rex_opt(b, dst, 0, base);
    emit_u8(b, opcode);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_cmp_m8_imm8(jit_buf_t *b, int base, int32_t disp, uint8_t imm) {
    emit_rex_opt(b, 0, 0, base);
    emit_u8(b, 0x80U);
    emit_modrm_disp(b, 7, base, disp);
    emit_u8(b, imm);
}

static void emit_cmp_m8_sib_imm8(jit_buf_t *b, int base, int idx, uint8_t imm) {
    emit_rex_opt(b, 0, idx, base);
    emit_u8(b, 0x80U);
    emit_modrm_sib_disp(b, 7, base, idx, 0, 0);
    emit_u8(b, imm);
}

static void emit_cmp_m32_imm(jit_buf_t *b, int base, int32_t disp, int32_t imm) {
    emit_rex_opt(b, 0, 0, base);
    if (imm >= -128 && imm <= 127) {
        emit_u8(b, 0x83U);
        emit_modrm_disp(b, 7, base, disp);
        emit_u8(b, (uint8_t)(int8_t)imm);
    } else {
        emit_u8(b, 0x81U);
        emit_modrm_disp(b, 7, base, disp);
        emit_i32(b, imm);
    }
}

static void emit_test_r64_r64(jit_buf_t *b, int r1, int r2) {
    emit_rex_w(b, r2, 0, r1);
    emit_u8(b, 0x85U);
    emit_modrm_reg(b, r2, r1);
}

static void emit_test_r32_r32(jit_buf_t *b, int r1, int r2) {
    emit_rex_opt(b, r2, 0, r1);
    emit_u8(b, 0x85U);
    emit_modrm_reg(b, r2, r1);
}

static void emit_test_r8_imm8(jit_buf_t *b, int r, uint8_t imm) {
    emit_rex_byte(b, 0, 0, r, false, true);
    emit_u8(b, 0xF6U);
    emit_modrm_reg(b, 0, r);
    emit_u8(b, imm);
}

/* Shifts */
static void emit_shift_r64_imm(jit_buf_t *b, int ext, int dst, uint8_t shamt) {
    emit_rex_w(b, 0, 0, dst);
    emit_u8(b, 0xC1U);
    emit_modrm_reg(b, ext, dst);
    emit_u8(b, shamt);
}

static void emit_shift_r32_imm(jit_buf_t *b, int ext, int dst, uint8_t shamt) {
    emit_rex_opt(b, 0, 0, dst);
    emit_u8(b, 0xC1U);
    emit_modrm_reg(b, ext, dst);
    emit_u8(b, shamt);
}

static void emit_shift_m64_imm(jit_buf_t *b, int ext, int base, int32_t disp, uint8_t shamt) {
    emit_rex_w(b, 0, 0, base);
    emit_u8(b, 0xC1U);
    emit_modrm_disp(b, ext, base, disp);
    emit_u8(b, shamt);
}

static void emit_shift_r64_cl(jit_buf_t *b, int ext, int dst) {
    emit_rex_w(b, 0, 0, dst);
    emit_u8(b, 0xD3U);
    emit_modrm_reg(b, ext, dst);
}

static void emit_shift_r32_cl(jit_buf_t *b, int ext, int dst) {
    emit_rex_opt(b, 0, 0, dst);
    emit_u8(b, 0xD3U);
    emit_modrm_reg(b, ext, dst);
}

/* Multiply / Divide */
static void emit_imul_r64_m64(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_w(b, dst, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xAFU);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_imul_r32_m32(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_opt(b, dst, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xAFU);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_mul_r64(jit_buf_t *b, int src) {
    emit_rex_w(b, 0, 0, src);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 4, src);
}

static void emit_imul1_r64(jit_buf_t *b, int src) {
    emit_rex_w(b, 0, 0, src);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 5, src);
}

static void emit_cqo(jit_buf_t *b) {
    emit_u8(b, 0x48U);
    emit_u8(b, 0x99U);
}

static void emit_cdq(jit_buf_t *b) {
    emit_u8(b, 0x99U);
}

static void emit_div_r64(jit_buf_t *b, int src) {
    emit_rex_w(b, 0, 0, src);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 6, src);
}

static void emit_idiv_r64(jit_buf_t *b, int src) {
    emit_rex_w(b, 0, 0, src);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 7, src);
}

static void emit_div_r32(jit_buf_t *b, int src) {
    emit_rex_opt(b, 0, 0, src);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 6, src);
}

static void emit_idiv_r32(jit_buf_t *b, int src) {
    emit_rex_opt(b, 0, 0, src);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 7, src);
}

/* Conditional set & jumps */
static void emit_setcc_al(jit_buf_t *b, uint8_t setcc_op) {
    emit_u8(b, 0x0FU);
    emit_u8(b, setcc_op);
    emit_u8(b, 0xC0U); /* al */
}

static uint32_t emit_jmp_rel32_placeholder(jit_buf_t *b) {
    emit_u8(b, 0xE9U);
    uint32_t patch_off = b->pos;
    emit_i32(b, 0);
    return patch_off;
}

static void emit_jmp_to(jit_buf_t *b, uint32_t target_off) {
    emit_u8(b, 0xE9U);
    uint32_t patch_off = b->pos;
    emit_i32(b, 0);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, patch_off, target_off);
    }
}

static uint32_t emit_jcc_rel32_placeholder(jit_buf_t *b, uint8_t cc) {
    emit_u8(b, 0x0FU);
    emit_u8(b, cc);
    uint32_t patch_off = b->pos;
    emit_i32(b, 0);
    return patch_off;
}

static void emit_jcc_to(jit_buf_t *b, uint8_t cc, uint32_t target_off) {
    emit_u8(b, 0x0FU);
    emit_u8(b, cc);
    uint32_t patch_off = b->pos;
    emit_i32(b, 0);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, patch_off, target_off);
    }
}

static void emit_jmp_m64(jit_buf_t *b, int base, int32_t disp) {
    emit_rex_opt(b, 0, 0, base);
    emit_u8(b, 0xFFU);
    emit_modrm_disp(b, 4, base, disp);
}

/* ============================================================================
 * RISC-V Helpers & Guest Register Load/Store Shortcuts
 * ========================================================================== */

static inline int32_t jit_sign_extend32(uint32_t val, int bits) {
    uint32_t mask = 1U << (bits - 1);
    return (int32_t)((val ^ mask) - mask);
}

static inline int32_t jit_imm_i(uint32_t insn) {
    return jit_sign_extend32(insn >> 20, 12);
}

static inline int32_t jit_imm_s(uint32_t insn) {
    uint32_t raw = ((insn >> 7) & 0x1FU) | (((insn >> 25) & 0x7FU) << 5);
    return jit_sign_extend32(raw, 12);
}

static inline int64_t jit_imm_b(uint32_t insn) {
    uint32_t raw = (((insn >> 31) & 1U) << 12) | (((insn >> 7) & 1U) << 11) |
                   (((insn >> 25) & 0x3FU) << 5) | (((insn >> 8) & 0xFU) << 1);
    return (int64_t)jit_sign_extend32(raw, 13);
}

static inline int64_t jit_imm_j(uint32_t insn) {
    uint32_t raw = (((insn >> 31) & 1U) << 20) | (((insn >> 12) & 0xFFU) << 12) |
                   (((insn >> 20) & 1U) << 11) | (((insn >> 21) & 0x3FFU) << 1);
    return (int64_t)jit_sign_extend32(raw, 21);
}

static inline int32_t rv_reg_off(uint32_t reg) {
    return (int32_t)(reg * 8U);
}

static void emit_load_rv64(jit_buf_t *b, int dst, uint32_t rs) {
    if (rs == 0U) {
        emit_xor_r32_r32(b, dst, dst);
    } else {
        emit_mov_r64_m64(b, dst, X64_RBX, rv_reg_off(rs));
    }
}

static void emit_load_rv32(jit_buf_t *b, int dst, uint32_t rs) {
    if (rs == 0U) {
        emit_xor_r32_r32(b, dst, dst);
    } else {
        emit_mov_r32_m32(b, dst, X64_RBX, rv_reg_off(rs));
    }
}

static void emit_store_rv64(jit_buf_t *b, uint32_t rd, int src) {
    if (rd != 0U) {
        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), src);
    }
}

/* ============================================================================
 * Trampoline Generation (Both Linux SysV AMD64 & Windows Win64 ABI)
 * ========================================================================== */

static void jit_emit_trampoline(rv64_jit_state_t *jit) {
    jit_buf_t b;
    b.buf = jit->code_buf;
    b.pos = 0U;
    b.cap = jit->code_cap;
    b.overflow = false;

    /* Entry point: int64_t enter_fn(rv64_cpu_t *ctx, int64_t budget, void *tb_entry) */
#if defined(_WIN32)
    /* Microsoft x64 ABI:
     *   rcx = ctx, rdx = budget, r8 = tb_entry
     *   Callee-saved GPRs: rbx, rbp, rdi, rsi, r12, r13, r14, r15 (8 pushes = 64B)
     *   + call return address (8B) + sub rsp, 40 (8B align + 32B shadow space) = 112B (16B aligned!)
     */
    emit_push(&b, X64_RBX);
    emit_push(&b, X64_RBP);
    emit_push(&b, X64_RDI);
    emit_push(&b, X64_RSI);
    emit_push(&b, X64_R12);
    emit_push(&b, X64_R13);
    emit_push(&b, X64_R14);
    emit_push(&b, X64_R15);
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 40);

    emit_mov_r64_r64(&b, X64_RBX, X64_RCX); /* ctx */
    emit_mov_r64_r64(&b, X64_R12, X64_RDX); /* budget */
    emit_mov_r64_m64(&b, X64_R13, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pages));
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, ram_base));
    emit_mov_r32_m32(&b, X64_R15, X64_RBX, (int32_t)offsetof(rv64_cpu_t, ram_size));
    emit_mov_r64_m64(&b, X64_RBP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_code_page_4k));
    /* jmp r8 */
    emit_rex_opt(&b, 0, 0, X64_R8);
    emit_u8(&b, 0xFFU);
    emit_modrm_reg(&b, 4, X64_R8);

    /* Shared exit epilogue */
    jit->exit_epilogue_off = b.pos;
    emit_mov_r64_r64(&b, X64_RAX, X64_R12); /* return remaining budget */
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 40);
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
    /* System V AMD64 ABI:
     *   rdi = ctx, rsi = budget, rdx = tb_entry
     *   Callee-saved GPRs: rbx, rbp, r12, r13, r14, r15 (6 pushes = 48B)
     *   + call return address (8B) + sub rsp, 8 = 64B (16B aligned!)
     */
    emit_push(&b, X64_RBX);
    emit_push(&b, X64_RBP);
    emit_push(&b, X64_R12);
    emit_push(&b, X64_R13);
    emit_push(&b, X64_R14);
    emit_push(&b, X64_R15);
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 8);

    emit_mov_r64_r64(&b, X64_RBX, X64_RDI); /* ctx */
    emit_mov_r64_r64(&b, X64_R12, X64_RSI); /* budget */
    emit_mov_r64_m64(&b, X64_R13, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pages));
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, ram_base));
    emit_mov_r32_m32(&b, X64_R15, X64_RBX, (int32_t)offsetof(rv64_cpu_t, ram_size));
    emit_mov_r64_m64(&b, X64_RBP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_code_page_4k));
    /* jmp rdx */
    emit_u8(&b, 0xFFU);
    emit_modrm_reg(&b, 4, X64_RDX);

    /* Shared exit epilogue */
    jit->exit_epilogue_off = b.pos;
    emit_mov_r64_r64(&b, X64_RAX, X64_R12); /* return remaining budget */
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 8);
    emit_pop(&b, X64_R15);
    emit_pop(&b, X64_R14);
    emit_pop(&b, X64_R13);
    emit_pop(&b, X64_R12);
    emit_pop(&b, X64_RBP);
    emit_pop(&b, X64_RBX);
    emit_ret(&b);
#endif

    /* Align first TB to 16-byte boundary */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->trampoline_end = b.pos;
    jit->code_used = b.pos;

    /* Convert code_buf pointer to function pointer without ISO C pedantic warnings */
    memcpy(&jit->enter_fn, &jit->code_buf, sizeof(jit->enter_fn));
}

/* ============================================================================
 * Lifecycle, Allocation & Flush
 * ========================================================================== */

static uint32_t calc_code_page_4k_len(int32_t ram_size) {
    if (ram_size <= 0) {
        return 1U;
    }
    return (uint32_t)(((uint64_t)(uint32_t)ram_size + 4095ULL) >> 12);
}

bool rv64_jit_ensure_init(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit_enabled == 0 || ctx->jit_failed != 0) {
        return false;
    }
    if (ctx->jit != NULL) {
        return true;
    }

    rv64_jit_state_t *jit = (rv64_jit_state_t *)calloc(1U, sizeof(rv64_jit_state_t));
    if (jit == NULL) {
        ctx->jit_failed = 1;
        return false;
    }

#if defined(_WIN32)
    void *mem = VirtualAlloc(NULL, RV_JIT_CODE_CAP, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (mem == NULL) {
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }
#elif defined(__linux__)
    void *mem = mmap(NULL, RV_JIT_CODE_CAP, PROT_READ | PROT_WRITE | PROT_EXEC,
                     MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (mem == MAP_FAILED) {
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }
#else
    free(jit);
    ctx->jit_failed = 1;
    return false;
#endif

    jit->tb_cache = (rv64_tb_t *)calloc(RV_JIT_TB_CACHE_SIZE, sizeof(rv64_tb_t));
    uint32_t pages_4k = calc_code_page_4k_len(ctx->ram_size);
    jit->code_page_4k = (uint8_t *)calloc(pages_4k, 1U);
    if (jit->tb_cache == NULL || jit->code_page_4k == NULL) {
        free(jit->tb_cache);
        free(jit->code_page_4k);
#if defined(_WIN32)
        VirtualFree(mem, 0, MEM_RELEASE);
#elif defined(__linux__)
        munmap(mem, RV_JIT_CODE_CAP);
#endif
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }

    jit->code_buf = (uint8_t *)mem;
    jit->code_cap = RV_JIT_CODE_CAP;
    jit->code_page_4k_len = pages_4k;
    jit->compiled_blocks = 0;
    jit->flush_gen = 1ULL;

    jit_emit_trampoline(jit);

    ctx->jit = jit;
    ctx->jit_code_page_4k = jit->code_page_4k;
    ctx->jit_code_page_4k_len = jit->code_page_4k_len;
    ctx->jit_tb_cache = jit->tb_cache;
    return true;
}

void rv64_jit_destroy(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (jit->code_buf != NULL) {
#if defined(_WIN32)
        VirtualFree(jit->code_buf, 0, MEM_RELEASE);
#elif defined(__linux__)
        munmap(jit->code_buf, jit->code_cap);
#endif
    }
    free(jit->tb_cache);
    free(jit->code_page_4k);
    free(jit);
    ctx->jit = NULL;
    ctx->jit_code_page_4k = NULL;
    ctx->jit_code_page_4k_len = 0U;
    ctx->jit_tb_cache = NULL;
}

void rv64_jit_flush(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (jit->compiled_blocks == 0 && jit->code_used == jit->trampoline_end) {
        return;
    }
    memset(jit->tb_cache, 0, RV_JIT_TB_CACHE_SIZE * sizeof(rv64_tb_t));
    if (jit->code_page_4k != NULL && jit->code_page_4k_len > 0U) {
        memset(jit->code_page_4k, 0, jit->code_page_4k_len);
    }
    jit->code_used = jit->trampoline_end;
    jit->compiled_blocks = 0;
    jit->flush_gen++;
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_on_ram_resize(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    rv64_jit_flush(ctx);
    uint32_t new_len = calc_code_page_4k_len(ctx->ram_size);
    if (new_len != jit->code_page_4k_len) {
        uint8_t *new_map = (uint8_t *)calloc(new_len, 1U);
        if (new_map != NULL) {
            free(jit->code_page_4k);
            jit->code_page_4k = new_map;
            jit->code_page_4k_len = new_len;
            ctx->jit_code_page_4k = new_map;
            ctx->jit_code_page_4k_len = new_len;
        }
    }
}

bool rv64_jit_is_active(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit_enabled == 0 || ctx->jit_failed != 0) {
        return false;
    }
    if (ctx->jit == NULL) {
        rv64_jit_ensure_init(ctx);
    }
    return (ctx->jit != NULL && ctx->jit->code_buf != NULL);
}

int32_t rv64_jit_compiled_blocks(const rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return 0;
    }
    return ctx->jit->compiled_blocks;
}

/* ============================================================================
 * Translation Block (TB) Flags & Slow-Path Stub Tracking
 * ========================================================================== */

/* TB flag bit layout:
 *   bits 0..1 : ctx->privilege (0=U, 1=S, 3=M)
 *   bit  2    : mstatus.MPRV
 *   bit  3    : mstatus.SUM
 *   bit  4    : mstatus.MXR
 *   bits 5..6 : mstatus.MPP (0..3)
 *   bit  7    : Sv39 enabled in satp ((satp >> 60) == 8)
 */
static inline uint32_t jit_compute_flags(const rv64_cpu_t *ctx) {
    uint32_t f = (uint32_t)(ctx->privilege & 3);
    uint64_t ms = ctx->mstatus;
    if (ms & RV_MSTATUS_MPRV) f |= (1U << 2);
    if (ms & RV_MSTATUS_SUM)  f |= (1U << 3);
    if (ms & RV_MSTATUS_MXR)  f |= (1U << 4);
    f |= (uint32_t)(((ms & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT) << 5);
    if (((ctx->satp >> 60) & 0xFULL) == RV_SATP_MODE_SV39) {
        f |= (1U << 7);
    }
    return f;
}

static inline int jit_eff_data_priv(uint32_t flags) {
    int priv = (int)(flags & 3U);
    if (priv == RV_PRIV_M && (flags & (1U << 2)) != 0U) {
        return (int)((flags >> 5) & 3U);
    }
    return priv;
}

static inline bool jit_data_is_sv39(uint32_t flags) {
    return ((flags & (1U << 7)) != 0U) && (jit_eff_data_priv(flags) != RV_PRIV_M);
}

#define JIT_MAX_SLOW_STUBS   64
#define JIT_MAX_SLOW_PATCHES 512

typedef struct {
    uint64_t insn_pc;
    uint16_t retired_before;
} jit_slow_stub_t;

typedef struct {
    uint32_t patch_off;
    uint16_t stub_idx;
} jit_slow_patch_t;

typedef struct {
    jit_buf_t b;
    rv64_jit_state_t *jit;
    uint64_t tb_start_pc;
    uint32_t tb_flags;
    uint32_t tb_body_off;
    bool data_sv39;
    int eff_data_priv;
    bool sum;
    bool mxr;
    int32_t ram_size;

    jit_slow_stub_t slow_stubs[JIT_MAX_SLOW_STUBS];
    uint16_t num_slow_stubs;
    jit_slow_patch_t slow_patches[JIT_MAX_SLOW_PATCHES];
    uint16_t num_slow_patches;

    /* Deferred patches to tb_budget_exit (entry jl + optional self-loop jmp) */
    uint32_t budget_exit_patches[4];
    uint16_t num_budget_exit_patches;
} jit_ctx_t;

static void jit_add_slow_patch(jit_ctx_t *jc, uint32_t patch_off, uint16_t stub_idx) {
    if (jc->num_slow_patches < JIT_MAX_SLOW_PATCHES) {
        jc->slow_patches[jc->num_slow_patches].patch_off = patch_off;
        jc->slow_patches[jc->num_slow_patches].stub_idx = stub_idx;
        jc->num_slow_patches++;
    } else {
        jc->b.overflow = true;
    }
}

static void jit_emit_jcc_slow(jit_ctx_t *jc, uint8_t cc, uint16_t stub_idx) {
    uint32_t poff = emit_jcc_rel32_placeholder(&jc->b, cc);
    jit_add_slow_patch(jc, poff, stub_idx);
}

static void jit_emit_chainable_exit(jit_ctx_t *jc, uint64_t target_pc, uint16_t count) {
    jit_buf_t *b = &jc->b;
    if (count > 0U) {
        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
    }
    if (target_pc == jc->tb_start_pc && count > 0U) {
        /* Direct self-loop fast path: re-enter tb_body if budget >= count */
        emit_alu_r64_imm(b, ALU_EXT_CMP, X64_R12, (int32_t)count);
        emit_jcc_to(b, X64_CC_GE, jc->tb_body_off);
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        if (jc->num_budget_exit_patches < 4U) {
            jc->budget_exit_patches[jc->num_budget_exit_patches++] = poff;
        }
        return;
    }
    /* Patchable direct jump (initially falls through to unchained exit stub) */
    uint32_t jmp_patch_off = emit_jmp_rel32_placeholder(b);
    emit_mov_r64_imm64(b, X64_RAX, target_pc);
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
    emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_off), jmp_patch_off);
    emit_jmp_to(b, jc->jit->exit_epilogue_off);
}

/* ============================================================================
 * Inline Load & Store Codegen (Bare RAM + Sv39 256-Entry TLB)
 * ========================================================================== */

static void jit_emit_load(jit_ctx_t *jc, uint32_t rd, uint32_t rs1, int32_t imm,
                          int width, bool is_signed, uint64_t insn_pc, uint16_t retired_before) {
    jit_buf_t *b = &jc->b;
    uint16_t stub_idx = jc->num_slow_stubs++;
    jc->slow_stubs[stub_idx].insn_pc = insn_pc;
    jc->slow_stubs[stub_idx].retired_before = retired_before;

    /* Compute virtual address in RAX */
    emit_load_rv64(b, X64_RAX, rs1);
    if (imm != 0) {
        emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, imm);
    }

    if (!jc->data_sv39) {
        /* Bare mode fast path */
        if (jc->ram_size < width) {
            uint32_t poff = emit_jmp_rel32_placeholder(b);
            jit_add_slow_patch(jc, poff, stub_idx);
            return;
        }
        /* off = va - ram_base */
        emit_alu_r64_r64(b, 0x2BU, X64_RAX, X64_R14); /* sub rax, r14 */
        /* Bounds check: off > ram_size - width -> slow_exit (MMIO or fault) */
        emit_lea_disp(b, X64_RCX, X64_R15, -width);
        emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_RCX); /* cmp rax, rcx */
        jit_emit_jcc_slow(jc, X64_CC_A, stub_idx);

        /* 64 KiB page-cross check for width > 1 */
        if (width > 1) {
            emit_mov_r32_r32(b, X64_RCX, X64_RAX);
            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFFF);
            emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, (int32_t)(RV_RAM_PAGE_SIZE - (uint32_t)width));
            jit_emit_jcc_slow(jc, X64_CC_A, stub_idx);
        }

        /* page_ptr = pages[off >> 16] */
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 16U);
        emit_mov_r64_sib(b, X64_RDX, X64_R13, X64_RDX, 3, 0);
        emit_test_r64_r64(b, X64_RDX, X64_RDX);
        uint32_t jz_null_off = emit_jcc_rel32_placeholder(b, X64_CC_E);

        /* Allocated page: read [rdx + (off & 0xFFFF)] */
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0xFFFF);
        if (rd != 0U) {
            if (width == 1) {
                if (is_signed) emit_movsx_r64_m8_sib(b, X64_RAX, X64_RDX, X64_RAX);
                else           emit_movzx_r32_m8_sib(b, X64_RAX, X64_RDX, X64_RAX);
            } else if (width == 2) {
                if (is_signed) emit_movsx_r64_m16_sib(b, X64_RAX, X64_RDX, X64_RAX);
                else           emit_movzx_r32_m16_sib(b, X64_RAX, X64_RDX, X64_RAX);
            } else if (width == 4) {
                if (is_signed) emit_movsxd_r64_sib(b, X64_RAX, X64_RDX, X64_RAX, 0, 0);
                else           emit_mov_r32_sib(b, X64_RAX, X64_RDX, X64_RAX, 0, 0);
            } else {
                emit_mov_r64_sib(b, X64_RAX, X64_RDX, X64_RAX, 0, 0);
            }
            emit_store_rv64(b, rd, X64_RAX);
        }
        uint32_t jmp_done_off = emit_jmp_rel32_placeholder(b);

        /* Unallocated sparse RAM page reads as 0 */
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jz_null_off, b->pos);
        }
        if (rd != 0U) {
            emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
        }
        if (JIT_LIKELY(!b->overflow)) {
            patch_rel32(b->buf, jmp_done_off, b->pos);
        }
        return;
    }

    /* Sv39 256-entry Software TLB fast path */
    /* 1. Canonical Sv39 check: (va << 25) >> 25 == va */
    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHL, X64_RDX, 25U);
    emit_shift_r64_imm(b, SH_EXT_SAR, X64_RDX, 25U);
    emit_alu_r64_r64(b, 0x3BU, X64_RDX, X64_RAX); /* cmp rdx, rax */
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

    /* 2. 4 KiB page-cross check */
    if (width > 1) {
        emit_mov_r32_r32(b, X64_RCX, X64_RAX);
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, 4096 - width);
        jit_emit_jcc_slow(jc, X64_CC_A, stub_idx);
    }

    /* 3. TLB lookup: rdx = va >> 12, rcx = &ctx->tlb[rdx & 0xFF] (40 bytes/entry) */
    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 12U);
    emit_movzx_r32_r8(b, X64_RCX, X64_RDX);
    emit_lea_sib(b, X64_RCX, X64_RCX, X64_RCX, 2, 0); /* * 5 */
    emit_lea_sib(b, X64_RCX, X64_RBX, X64_RCX, 3, (int32_t)offsetof(rv64_cpu_t, tlb)); /* * 8 + tlb */

    /* 4. Validate valid, vpn, satp */
    emit_cmp_m8_imm8(b, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, valid), 0U);
    jit_emit_jcc_slow(jc, X64_CC_E, stub_idx);
    emit_alu_r64_m64(b, 0x3BU, X64_RDX, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, vpn));
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(rv64_cpu_t, satp));
    emit_alu_r64_m64(b, 0x3BU, X64_R8, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, satp));
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

    /* 5. Exact mmu_check_perms for LOAD */
    emit_movzx_r32_m8(b, X64_RDX, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, flags));
    if (!jc->mxr) {
        uint8_t mask = (uint8_t)(RV_PTE_A | RV_PTE_R);
        uint8_t want = (uint8_t)(RV_PTE_A | RV_PTE_R);
        if (jc->eff_data_priv == RV_PRIV_U) {
            mask |= (uint8_t)RV_PTE_U;
            want |= (uint8_t)RV_PTE_U;
        } else if (!jc->sum) {
            mask |= (uint8_t)RV_PTE_U;
        }
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, (int32_t)mask);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RDX, (int32_t)want);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    } else {
        /* MXR=1: R or X permitted, still enforce A and U/SUM */
        emit_mov_r32_r32(b, X64_R8, X64_RDX);
        uint8_t mask = (uint8_t)RV_PTE_A;
        uint8_t want = (uint8_t)RV_PTE_A;
        if (jc->eff_data_priv == RV_PRIV_U) {
            mask |= (uint8_t)RV_PTE_U;
            want |= (uint8_t)RV_PTE_U;
        } else if (!jc->sum) {
            mask |= (uint8_t)RV_PTE_U;
        }
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, (int32_t)mask);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_R8, (int32_t)want);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
        emit_test_r8_imm8(b, X64_RDX, (uint8_t)(RV_PTE_R | RV_PTE_X));
        jit_emit_jcc_slow(jc, X64_CC_E, stub_idx);
    }

    /* 6. host_page != NULL -> direct load */
    emit_mov_r64_m64(b, X64_RDX, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, host_page));
    emit_test_r64_r64(b, X64_RDX, X64_RDX);
    jit_emit_jcc_slow(jc, X64_CC_E, stub_idx);

    if (rd != 0U) {
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0xFFF);
        if (width == 1) {
            if (is_signed) emit_movsx_r64_m8_sib(b, X64_RAX, X64_RDX, X64_RAX);
            else           emit_movzx_r32_m8_sib(b, X64_RAX, X64_RDX, X64_RAX);
        } else if (width == 2) {
            if (is_signed) emit_movsx_r64_m16_sib(b, X64_RAX, X64_RDX, X64_RAX);
            else           emit_movzx_r32_m16_sib(b, X64_RAX, X64_RDX, X64_RAX);
        } else if (width == 4) {
            if (is_signed) emit_movsxd_r64_sib(b, X64_RAX, X64_RDX, X64_RAX, 0, 0);
            else           emit_mov_r32_sib(b, X64_RAX, X64_RDX, X64_RAX, 0, 0);
        } else {
            emit_mov_r64_sib(b, X64_RAX, X64_RDX, X64_RAX, 0, 0);
        }
        emit_store_rv64(b, rd, X64_RAX);
    }
}

static void jit_emit_store(jit_ctx_t *jc, uint32_t rs1, uint32_t rs2, int32_t imm,
                           int width, uint64_t insn_pc, uint16_t retired_before) {
    jit_buf_t *b = &jc->b;
    uint16_t stub_idx = jc->num_slow_stubs++;
    jc->slow_stubs[stub_idx].insn_pc = insn_pc;
    jc->slow_stubs[stub_idx].retired_before = retired_before;

    /* Compute virtual address in RAX */
    emit_load_rv64(b, X64_RAX, rs1);
    if (imm != 0) {
        emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, imm);
    }

    if (!jc->data_sv39) {
        /* Bare mode store fast path */
        if (jc->ram_size < width) {
            uint32_t poff = emit_jmp_rel32_placeholder(b);
            jit_add_slow_patch(jc, poff, stub_idx);
            return;
        }
        /* off = va - ram_base */
        emit_alu_r64_r64(b, 0x2BU, X64_RAX, X64_R14);
        /* Bounds check */
        emit_lea_disp(b, X64_RCX, X64_R15, -width);
        emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_RCX);
        jit_emit_jcc_slow(jc, X64_CC_A, stub_idx);

        /* 4 KiB page-cross check (guarantees neither 4 KiB SMC page nor 64 KiB RAM page crossed) */
        if (width > 1) {
            emit_mov_r32_r32(b, X64_RCX, X64_RAX);
            emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF);
            emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, 4096 - width);
            jit_emit_jcc_slow(jc, X64_CC_A, stub_idx);
        }

        /* LR/SC reservation check */
        emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_valid), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

        /* SMC 4 KiB code-page check: code_page_4k[off >> 12] == 0 */
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 12U);
        emit_cmp_m8_sib_imm8(b, X64_RBP, X64_RDX, 0U);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

        /* Backing 64 KiB page pointer: if NULL, slow_exit allocates page */
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 16U);
        emit_mov_r64_sib(b, X64_RDX, X64_R13, X64_RDX, 3, 0);
        emit_test_r64_r64(b, X64_RDX, X64_RDX);
        jit_emit_jcc_slow(jc, X64_CC_E, stub_idx);

        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0xFFFF);
        emit_load_rv64(b, X64_RCX, rs2);
        if (width == 1)      emit_mov_sib_r8(b, X64_RDX, X64_RAX, X64_RCX);
        else if (width == 2) emit_mov_sib_r16(b, X64_RDX, X64_RAX, X64_RCX);
        else if (width == 4) emit_mov_sib_r32(b, X64_RDX, X64_RAX, X64_RCX);
        else                 emit_mov_sib_r64(b, X64_RDX, X64_RAX, X64_RCX);
        return;
    }

    /* Sv39 256-entry Software TLB store fast path */
    /* 1. Canonical Sv39 check */
    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHL, X64_RDX, 25U);
    emit_shift_r64_imm(b, SH_EXT_SAR, X64_RDX, 25U);
    emit_alu_r64_r64(b, 0x3BU, X64_RDX, X64_RAX);
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

    /* 2. 4 KiB page-cross check */
    if (width > 1) {
        emit_mov_r32_r32(b, X64_RCX, X64_RAX);
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0xFFF);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RCX, 4096 - width);
        jit_emit_jcc_slow(jc, X64_CC_A, stub_idx);
    }

    /* 3. TLB lookup */
    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 12U);
    emit_movzx_r32_r8(b, X64_RCX, X64_RDX);
    emit_lea_sib(b, X64_RCX, X64_RCX, X64_RCX, 2, 0);
    emit_lea_sib(b, X64_RCX, X64_RBX, X64_RCX, 3, (int32_t)offsetof(rv64_cpu_t, tlb));

    /* 4. Validate valid, vpn, satp */
    emit_cmp_m8_imm8(b, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, valid), 0U);
    jit_emit_jcc_slow(jc, X64_CC_E, stub_idx);
    emit_alu_r64_m64(b, 0x3BU, X64_RDX, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, vpn));
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(rv64_cpu_t, satp));
    emit_alu_r64_m64(b, 0x3BU, X64_R8, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, satp));
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

    /* 5. Exact mmu_check_perms for STORE (A + D + W + U/SUM) */
    emit_movzx_r32_m8(b, X64_RDX, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, flags));
    {
        uint8_t mask = (uint8_t)(RV_PTE_A | RV_PTE_D | RV_PTE_W);
        uint8_t want = (uint8_t)(RV_PTE_A | RV_PTE_D | RV_PTE_W);
        if (jc->eff_data_priv == RV_PRIV_U) {
            mask |= (uint8_t)RV_PTE_U;
            want |= (uint8_t)RV_PTE_U;
        } else if (!jc->sum) {
            mask |= (uint8_t)RV_PTE_U;
        }
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, (int32_t)mask);
        emit_alu_r32_imm(b, ALU_EXT_CMP, X64_RDX, (int32_t)want);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }

    /* 6. host_page != NULL */
    emit_mov_r64_m64(b, X64_RDX, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, host_page));
    emit_test_r64_r64(b, X64_RDX, X64_RDX);
    jit_emit_jcc_slow(jc, X64_CC_E, stub_idx);

    /* 7. LR/SC reservation check */
    emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_valid), 0);
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

    /* 8. SMC physical 4 KiB page check via ent->ram_page_4k */
    emit_mov_r32_m32(b, X64_R8, X64_RCX, (int32_t)offsetof(rv64_tlb_entry_t, ram_page_4k));
    emit_cmp_m8_sib_imm8(b, X64_RBP, X64_R8, 0U);
    jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);

    /* 9. Direct native store into [host_page + (va & 0xFFF)] */
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0xFFF);
    emit_load_rv64(b, X64_RCX, rs2);
    if (width == 1)      emit_mov_sib_r8(b, X64_RDX, X64_RAX, X64_RCX);
    else if (width == 2) emit_mov_sib_r16(b, X64_RDX, X64_RAX, X64_RCX);
    else if (width == 4) emit_mov_sib_r32(b, X64_RDX, X64_RAX, X64_RCX);
    else                 emit_mov_sib_r64(b, X64_RDX, X64_RAX, X64_RCX);
}

/* ============================================================================
 * RV64M Inline Division / Remainder (Exact RISC-V Edge Cases)
 * ========================================================================== */

static void jit_emit_divrem64(jit_buf_t *b, uint32_t rd, uint32_t rs1, uint32_t rs2,
                              bool is_signed, bool is_rem) {
    if (rd == 0U) {
        return;
    }
    emit_load_rv64(b, X64_RAX, rs1);
    emit_load_rv64(b, X64_RCX, rs2);

    emit_test_r64_r64(b, X64_RCX, X64_RCX);
    uint32_t jz_zero = emit_jcc_rel32_placeholder(b, X64_CC_E);

    uint32_t jmp_ovf_done = 0U;
    if (is_signed) {
        emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RCX, -1);
        uint32_t jne_div1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        emit_mov_r64_imm64(b, X64_R8, 0x8000000000000000ULL);
        emit_alu_r64_r64(b, 0x3BU, X64_RAX, X64_R8);
        uint32_t jne_div2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        /* Overflow: INT64_MIN / -1 -> INT64_MIN (already in RAX), REM -> 0 */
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

    /* Divide by zero */
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_zero, b->pos);
    }
    if (is_rem) {
        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    } else {
        emit_mov_r64_imm64(b, X64_RAX, UINT64_MAX);
    }

    /* Done */
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jmp_normal_done, b->pos);
        if (is_signed) {
            patch_rel32(b->buf, jmp_ovf_done, b->pos);
        }
    }
    emit_store_rv64(b, rd, is_rem ? X64_RDX : X64_RAX);
}

static void jit_emit_divrem32(jit_buf_t *b, uint32_t rd, uint32_t rs1, uint32_t rs2,
                              bool is_signed, bool is_rem) {
    if (rd == 0U) {
        return;
    }
    emit_load_rv32(b, X64_RAX, rs1);
    emit_load_rv32(b, X64_RCX, rs2);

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

    /* Divide by zero */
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
    emit_store_rv64(b, rd, X64_RAX);
}

/* ============================================================================
 * Translation Block Compiler
 * ========================================================================== */

static uint8_t branch_cc_from_f3(uint32_t f3, bool invert) {
    uint8_t cc;
    switch (f3) {
        case 0U: cc = X64_CC_E;  break;
        case 1U: cc = X64_CC_NE; break;
        case 4U: cc = X64_CC_L;  break;
        case 5U: cc = X64_CC_GE; break;
        case 6U: cc = X64_CC_B;  break;
        default: cc = X64_CC_AE; break; /* f3 == 7 */
    }
    return invert ? (uint8_t)(cc ^ 1U) : cc;
}

static rv64_tb_t *jit_compile_tb(rv64_cpu_t *ctx, uint64_t start_pc, uint32_t flags) {
    rv64_jit_state_t *jit = ctx->jit;

    if ((start_pc & 1ULL) != 0ULL) {
        return NULL;
    }

    /* Resolve backing 4 KiB physical host page for instruction fetch */
    const uint8_t *host_page = NULL;
    uint32_t ram_page_4k = 0U;
    uint32_t limit_4k = 4096U;
    bool fetch_sv39 = ((flags & 3U) != RV_PRIV_M) && ((flags & (1U << 7)) != 0U);

    if (fetch_sv39) {
        uint64_t pa = 0ULL;
        uint8_t *hp = NULL;
        if (!rv64_mmu_translate_fetch(ctx, start_pc, &pa, &hp) || hp == NULL) {
            return NULL;
        }
        uint64_t ram_off = pa - ctx->ram_base;
        if (ctx->ram_size < 4096 || ram_off >= (uint64_t)(uint32_t)ctx->ram_size) {
            return NULL;
        }
        host_page = hp;
        ram_page_4k = (uint32_t)(ram_off >> 12);
    } else {
        if (ctx->ram_size < 2) {
            return NULL;
        }
        uint64_t ram_off = start_pc - ctx->ram_base;
        if (ram_off > (uint64_t)(uint32_t)ctx->ram_size - 2ULL) {
            return NULL;
        }
        uint32_t page64_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
        const uint8_t *page64 = ctx->pages[page64_idx];
        if (page64 == NULL) {
            /* Unallocated zero page -> 0x0000 illegal instruction; let interpreter trap */
            return NULL;
        }
        host_page = page64 + (ram_off & 0xF000ULL);
        ram_page_4k = (uint32_t)(ram_off >> 12);
        uint64_t page_start_off = ram_off & ~0xFFFULL;
        uint64_t avail = (uint64_t)(uint32_t)ctx->ram_size - page_start_off;
        if (avail < 4096ULL) {
            limit_4k = (uint32_t)avail;
        }
    }

    if (ram_page_4k >= jit->code_page_4k_len) {
        return NULL;
    }

    /* Flush code cache cleanly if running low on executable space */
    if (jit->code_used + RV_JIT_MAX_TB_BYTES > jit->code_cap) {
        rv64_jit_flush(ctx);
    }

    /* Align TB entry to 16 bytes for optimal front-end fetch */
    uint32_t tb_start_off = (jit->code_used + 15U) & ~15U;
    if (tb_start_off + RV_JIT_MAX_TB_BYTES > jit->code_cap) {
        rv64_jit_flush(ctx);
        tb_start_off = (jit->code_used + 15U) & ~15U;
    }

    jit_ctx_t jc;
    memset(&jc, 0, sizeof(jc));
    jc.b.buf = jit->code_buf;
    jc.b.pos = tb_start_off;
    jc.b.cap = jit->code_cap;
    jc.b.overflow = false;
    jc.jit = jit;
    jc.tb_start_pc = start_pc;
    jc.tb_flags = flags;
    jc.data_sv39 = jit_data_is_sv39(flags);
    jc.eff_data_priv = jit_eff_data_priv(flags);
    jc.sum = (flags & (1U << 3)) != 0U;
    jc.mxr = (flags & (1U << 4)) != 0U;
    jc.ram_size = ctx->ram_size;

    /* TB Entry budget check: cmp r12, imm8(N); jl tb_budget_exit
     * Guarantees zero overshoot of maxSteps or CLINT timer thresholds!
     */
    emit_rex_w(&jc.b, 0, 0, X64_R12);
    emit_u8(&jc.b, 0x83U);
    emit_modrm_reg(&jc.b, ALU_EXT_CMP, X64_R12);
    uint32_t entry_cmp_imm_off = jc.b.pos;
    emit_u8(&jc.b, 0U); /* patched with insn_count at end */

    uint32_t entry_jl_off = emit_jcc_rel32_placeholder(&jc.b, X64_CC_L);
    jc.budget_exit_patches[jc.num_budget_exit_patches++] = entry_jl_off;
    jc.tb_body_off = jc.b.pos;

    uint64_t cur_pc = start_pc;
    uint32_t page_off = (uint32_t)(start_pc & 0xFFFULL);
    uint16_t count = 0U;
    bool ended_with_terminator = false;
    bool stop_for_interp = false;

    while (count < RV_JIT_MAX_TB_INSNS && page_off + 2U <= limit_4k) {
        /* Leave ample room for slow stubs + exit stubs inside buffer */
        if (jc.b.pos - tb_start_off > (RV_JIT_MAX_TB_BYTES - 4096U)) {
            break;
        }

        uint16_t low16;
        memcpy(&low16, host_page + page_off, 2U);
        uint32_t insn = 0U;
        uint32_t insn_len;

        if ((low16 & 0x3U) != 0x3U) {
            insn_len = 2U;
            if (!rv64_expand_compressed(low16, &insn)) {
                stop_for_interp = true;
                break;
            }
        } else {
            if (page_off + 4U > limit_4k) {
                /* 32-bit instruction crosses 4 KiB page boundary -> let interpreter handle */
                stop_for_interp = true;
                break;
            }
            uint16_t high16;
            memcpy(&high16, host_page + page_off + 2U, 2U);
            insn_len = 4U;
            insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
        }

        uint32_t opcode = insn & 0x7FU;
        uint32_t rd     = (insn >> 7) & 0x1FU;
        uint32_t f3     = (insn >> 12) & 0x7U;
        uint32_t rs1    = (insn >> 15) & 0x1FU;
        uint32_t rs2    = (insn >> 20) & 0x1FU;
        uint32_t f7     = (insn >> 25) & 0x7FU;
        jit_buf_t *b    = &jc.b;

        switch (opcode) {
            case 0x37U: { /* LUI */
                if (rd != 0U) {
                    emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), (int32_t)(insn & 0xFFFFF000U));
                }
                break;
            }

            case 0x17U: { /* AUIPC */
                if (rd != 0U) {
                    uint64_t val = cur_pc + (uint64_t)(int64_t)(int32_t)(insn & 0xFFFFF000U);
                    if ((int64_t)val >= INT32_MIN && (int64_t)val <= INT32_MAX) {
                        emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), (int32_t)(int64_t)val);
                    } else {
                        emit_mov_r64_imm64(b, X64_RAX, val);
                        emit_store_rv64(b, rd, X64_RAX);
                    }
                }
                break;
            }

            case 0x13U: { /* OP-IMM (64-bit) */
                int32_t imm = jit_imm_i(insn);
                if (f3 == 0U || f3 == 4U || f3 == 6U || f3 == 7U) {
                    int ext = (f3 == 0U) ? ALU_EXT_ADD :
                              (f3 == 4U) ? ALU_EXT_XOR :
                              (f3 == 6U) ? ALU_EXT_OR  : ALU_EXT_AND;
                    if (rd != 0U) {
                        if (rs1 == 0U) {
                            int32_t res = (f3 == 7U) ? 0 : imm;
                            emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), res);
                        } else if (rd == rs1) {
                            if (f3 == 7U || imm != 0) {
                                emit_alu_m64_imm(b, ext, X64_RBX, rv_reg_off(rd), imm);
                            }
                        } else {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            if (f3 == 7U || imm != 0) {
                                emit_alu_r64_imm(b, ext, X64_RAX, imm);
                            }
                            emit_store_rv64(b, rd, X64_RAX);
                        }
                    }
                } else if (f3 == 2U || f3 == 3U) { /* SLTI / SLTIU */
                    if (rd != 0U) {
                        emit_load_rv64(b, X64_RAX, rs1);
                        emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, imm);
                        emit_setcc_al(b, (f3 == 2U) ? 0x9CU : 0x92U);
                        emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                        emit_store_rv64(b, rd, X64_RAX);
                    }
                } else if (f3 == 1U) { /* SLLI */
                    if ((insn >> 26) != 0x00U) {
                        stop_for_interp = true;
                        goto end_tb_loop;
                    }
                    uint8_t shamt = (uint8_t)((insn >> 20) & 0x3FU);
                    if (rd != 0U) {
                        if (rs1 == 0U) {
                            emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                        } else if (rd == rs1) {
                            if (shamt != 0U) emit_shift_m64_imm(b, SH_EXT_SHL, X64_RBX, rv_reg_off(rd), shamt);
                        } else {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            if (shamt != 0U) emit_shift_r64_imm(b, SH_EXT_SHL, X64_RAX, shamt);
                            emit_store_rv64(b, rd, X64_RAX);
                        }
                    }
                } else if (f3 == 5U) { /* SRLI / SRAI */
                    uint32_t top6 = insn >> 26;
                    if (top6 != 0x00U && top6 != 0x10U) {
                        stop_for_interp = true;
                        goto end_tb_loop;
                    }
                    int ext = (top6 == 0x00U) ? SH_EXT_SHR : SH_EXT_SAR;
                    uint8_t shamt = (uint8_t)((insn >> 20) & 0x3FU);
                    if (rd != 0U) {
                        if (rs1 == 0U) {
                            emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                        } else if (rd == rs1) {
                            if (shamt != 0U) emit_shift_m64_imm(b, ext, X64_RBX, rv_reg_off(rd), shamt);
                        } else {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            if (shamt != 0U) emit_shift_r64_imm(b, ext, X64_RAX, shamt);
                            emit_store_rv64(b, rd, X64_RAX);
                        }
                    }
                } else {
                    stop_for_interp = true;
                    goto end_tb_loop;
                }
                break;
            }

            case 0x1BU: { /* OP-IMM-32 (ADDIW, SLLIW, SRLIW, SRAIW) */
                if (f3 == 0U) {
                    int32_t imm = jit_imm_i(insn);
                    if (rd != 0U) {
                        if (rs1 == 0U) {
                            emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), imm);
                        } else {
                            emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            if (imm != 0) emit_alu_r32_imm(b, ALU_EXT_ADD, X64_RAX, imm);
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            emit_store_rv64(b, rd, X64_RAX);
                        }
                    }
                } else if (f3 == 1U) {
                    if (f7 != 0x00U) { stop_for_interp = true; goto end_tb_loop; }
                    if (rd != 0U) {
                        if (rs1 == 0U) {
                            emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                        } else {
                            uint8_t shamt = (uint8_t)(rs2 & 0x1FU);
                            emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            if (shamt != 0U) emit_shift_r32_imm(b, SH_EXT_SHL, X64_RAX, shamt);
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            emit_store_rv64(b, rd, X64_RAX);
                        }
                    }
                } else if (f3 == 5U) {
                    if (f7 != 0x00U && f7 != 0x20U) { stop_for_interp = true; goto end_tb_loop; }
                    if (rd != 0U) {
                        if (rs1 == 0U) {
                            emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                        } else {
                            uint8_t shamt = (uint8_t)(rs2 & 0x1FU);
                            int ext = (f7 == 0x00U) ? SH_EXT_SHR : SH_EXT_SAR;
                            emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                            if (shamt != 0U) emit_shift_r32_imm(b, ext, X64_RAX, shamt);
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            emit_store_rv64(b, rd, X64_RAX);
                        }
                    }
                } else {
                    stop_for_interp = true;
                    goto end_tb_loop;
                }
                break;
            }

            case 0x33U: { /* OP (RV64I + RV64M 64-bit R-type) */
                if (f7 == 0x01U) {
                    switch (f3) {
                        case 0U: /* MUL */
                            if (rd != 0U) {
                                if (rs1 == 0U || rs2 == 0U) {
                                    emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                                } else {
                                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                                    emit_imul_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs2));
                                    emit_store_rv64(b, rd, X64_RAX);
                                }
                            }
                            break;
                        case 1U: /* MULH */
                            if (rd != 0U) {
                                if (rs1 == 0U || rs2 == 0U) {
                                    emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                                } else {
                                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_reg_off(rs2));
                                    emit_imul1_r64(b, X64_RCX);
                                    emit_store_rv64(b, rd, X64_RDX);
                                }
                            }
                            break;
                        case 2U: /* MULHSU: MULHU(a, b) - ((a < 0) ? b : 0) */
                            if (rd != 0U) {
                                if (rs1 == 0U || rs2 == 0U) {
                                    emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                                } else {
                                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_reg_off(rs2));
                                    emit_mov_r64_r64(b, X64_R8, X64_RAX);
                                    emit_mul_r64(b, X64_RCX);
                                    emit_shift_r64_imm(b, SH_EXT_SAR, X64_R8, 63U);
                                    emit_alu_r64_r64(b, 0x23U, X64_R8, X64_RCX); /* and r8, rcx */
                                    emit_alu_r64_r64(b, 0x2BU, X64_RDX, X64_R8); /* sub rdx, r8 */
                                    emit_store_rv64(b, rd, X64_RDX);
                                }
                            }
                            break;
                        case 3U: /* MULHU */
                            if (rd != 0U) {
                                if (rs1 == 0U || rs2 == 0U) {
                                    emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                                } else {
                                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, rv_reg_off(rs2));
                                    emit_mul_r64(b, X64_RCX);
                                    emit_store_rv64(b, rd, X64_RDX);
                                }
                            }
                            break;
                        case 4U: jit_emit_divrem64(b, rd, rs1, rs2, true,  false); break;
                        case 5U: jit_emit_divrem64(b, rd, rs1, rs2, false, false); break;
                        case 6U: jit_emit_divrem64(b, rd, rs1, rs2, true,  true);  break;
                        case 7U: jit_emit_divrem64(b, rd, rs1, rs2, false, true);  break;
                        default: stop_for_interp = true; goto end_tb_loop;
                    }
                } else {
                    switch (f3) {
                        case 0U: /* ADD / SUB */
                        case 4U: /* XOR */
                        case 6U: /* OR */
                        case 7U: /* AND */ {
                            uint8_t op_rm, op_mr;
                            if (f3 == 0U) {
                                if (f7 == 0x00U) { op_rm = 0x03U; op_mr = 0x01U; }
                                else if (f7 == 0x20U) { op_rm = 0x2BU; op_mr = 0x29U; }
                                else { stop_for_interp = true; goto end_tb_loop; }
                            } else {
                                if (f7 != 0x00U) { stop_for_interp = true; goto end_tb_loop; }
                                if (f3 == 4U)      { op_rm = 0x33U; op_mr = 0x31U; }
                                else if (f3 == 6U) { op_rm = 0x0BU; op_mr = 0x09U; }
                                else               { op_rm = 0x23U; op_mr = 0x21U; }
                            }
                            if (rd != 0U) {
                                if (rs2 == 0U) {
                                    if (f3 == 7U || rs1 == 0U) {
                                        emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                                    } else if (rd != rs1) {
                                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                                        emit_store_rv64(b, rd, X64_RAX);
                                    }
                                } else if (rd == rs1) {
                                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs2));
                                    emit_alu_m64_r64(b, op_mr, X64_RBX, rv_reg_off(rd), X64_RAX);
                                } else {
                                    emit_load_rv64(b, X64_RAX, rs1);
                                    emit_alu_r64_m64(b, op_rm, X64_RAX, X64_RBX, rv_reg_off(rs2));
                                    emit_store_rv64(b, rd, X64_RAX);
                                }
                            }
                            break;
                        }
                        case 1U: /* SLL */
                        case 5U: /* SRL / SRA */ {
                            int sh_ext;
                            if (f3 == 1U) {
                                if (f7 != 0x00U) { stop_for_interp = true; goto end_tb_loop; }
                                sh_ext = SH_EXT_SHL;
                            } else {
                                if (f7 == 0x00U) sh_ext = SH_EXT_SHR;
                                else if (f7 == 0x20U) sh_ext = SH_EXT_SAR;
                                else { stop_for_interp = true; goto end_tb_loop; }
                            }
                            if (rd != 0U) {
                                if (rs1 == 0U) {
                                    emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                                } else {
                                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                                    if (rs2 != 0U) {
                                        emit_mov_r32_m32(b, X64_RCX, X64_RBX, rv_reg_off(rs2));
                                        emit_shift_r64_cl(b, sh_ext, X64_RAX);
                                    }
                                    emit_store_rv64(b, rd, X64_RAX);
                                }
                            }
                            break;
                        }
                        case 2U: /* SLT */
                        case 3U: /* SLTU */ {
                            if (f7 != 0x00U) { stop_for_interp = true; goto end_tb_loop; }
                            if (rd != 0U) {
                                emit_load_rv64(b, X64_RAX, rs1);
                                if (rs2 == 0U) {
                                    emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, 0);
                                } else {
                                    emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RBX, rv_reg_off(rs2));
                                }
                                emit_setcc_al(b, (f3 == 2U) ? 0x9CU : 0x92U);
                                emit_movzx_r32_r8(b, X64_RAX, X64_RAX);
                                emit_store_rv64(b, rd, X64_RAX);
                            }
                            break;
                        }
                        default:
                            stop_for_interp = true;
                            goto end_tb_loop;
                    }
                }
                break;
            }

            case 0x3BU: { /* OP-32 (RV64I/M 32-bit word R-type) */
                if (f7 == 0x01U) {
                    switch (f3) {
                        case 0U: /* MULW */
                            if (rd != 0U) {
                                if (rs1 == 0U || rs2 == 0U) {
                                    emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                                } else {
                                    emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                                    emit_imul_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs2));
                                    emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                                    emit_store_rv64(b, rd, X64_RAX);
                                }
                            }
                            break;
                        case 4U: jit_emit_divrem32(b, rd, rs1, rs2, true,  false); break;
                        case 5U: jit_emit_divrem32(b, rd, rs1, rs2, false, false); break;
                        case 6U: jit_emit_divrem32(b, rd, rs1, rs2, true,  true);  break;
                        case 7U: jit_emit_divrem32(b, rd, rs1, rs2, false, true);  break;
                        default: stop_for_interp = true; goto end_tb_loop;
                    }
                } else {
                    if (f3 == 0U) {
                        if (f7 != 0x00U && f7 != 0x20U) { stop_for_interp = true; goto end_tb_loop; }
                        if (rd != 0U) {
                            emit_load_rv32(b, X64_RAX, rs1);
                            if (rs2 != 0U) {
                                emit_alu_r32_m32(b, (f7 == 0x00U) ? 0x03U : 0x2BU, X64_RAX, X64_RBX, rv_reg_off(rs2));
                            }
                            emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            emit_store_rv64(b, rd, X64_RAX);
                        }
                    } else if (f3 == 1U || f3 == 5U) {
                        int sh_ext;
                        if (f3 == 1U) {
                            if (f7 != 0x00U) { stop_for_interp = true; goto end_tb_loop; }
                            sh_ext = SH_EXT_SHL;
                        } else {
                            if (f7 == 0x00U) sh_ext = SH_EXT_SHR;
                            else if (f7 == 0x20U) sh_ext = SH_EXT_SAR;
                            else { stop_for_interp = true; goto end_tb_loop; }
                        }
                        if (rd != 0U) {
                            if (rs1 == 0U) {
                                emit_mov_m64_imm32(b, X64_RBX, rv_reg_off(rd), 0);
                            } else {
                                emit_mov_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs1));
                                if (rs2 != 0U) {
                                    emit_mov_r32_m32(b, X64_RCX, X64_RBX, rv_reg_off(rs2));
                                    emit_shift_r32_cl(b, sh_ext, X64_RAX);
                                }
                                emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                                emit_store_rv64(b, rd, X64_RAX);
                            }
                        }
                    } else {
                        stop_for_interp = true;
                        goto end_tb_loop;
                    }
                }
                break;
            }

            case 0x03U: { /* LOAD */
                int width;
                bool is_signed;
                switch (f3) {
                    case 0U: width = 1; is_signed = true;  break;
                    case 1U: width = 2; is_signed = true;  break;
                    case 2U: width = 4; is_signed = true;  break;
                    case 3U: width = 8; is_signed = false; break;
                    case 4U: width = 1; is_signed = false; break;
                    case 5U: width = 2; is_signed = false; break;
                    case 6U: width = 4; is_signed = false; break;
                    default: stop_for_interp = true; goto end_tb_loop;
                }
                if (jc.num_slow_stubs >= JIT_MAX_SLOW_STUBS ||
                    jc.num_slow_patches + 12U > JIT_MAX_SLOW_PATCHES) {
                    goto end_tb_loop;
                }
                jit_emit_load(&jc, rd, rs1, jit_imm_i(insn), width, is_signed, cur_pc, count);
                break;
            }

            case 0x23U: { /* STORE */
                int width;
                switch (f3) {
                    case 0U: width = 1; break;
                    case 1U: width = 2; break;
                    case 2U: width = 4; break;
                    case 3U: width = 8; break;
                    default: stop_for_interp = true; goto end_tb_loop;
                }
                if (jc.num_slow_stubs >= JIT_MAX_SLOW_STUBS ||
                    jc.num_slow_patches + 12U > JIT_MAX_SLOW_PATCHES) {
                    goto end_tb_loop;
                }
                jit_emit_store(&jc, rs1, rs2, jit_imm_s(insn), width, cur_pc, count);
                break;
            }

            case 0x63U: { /* BRANCH (terminates TB) */
                if (f3 == 2U || f3 == 3U) {
                    stop_for_interp = true;
                    goto end_tb_loop;
                }
                uint64_t taken_pc = cur_pc + (uint64_t)jit_imm_b(insn);
                uint64_t fall_pc  = cur_pc + (uint64_t)insn_len;
                count++;

                /* Emit compare */
                if (rs2 == 0U && rs1 != 0U) {
                    emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, rv_reg_off(rs1), 0);
                } else {
                    emit_load_rv64(b, X64_RAX, rs1);
                    if (rs2 == 0U) {
                        emit_alu_r64_imm(b, ALU_EXT_CMP, X64_RAX, 0);
                    } else {
                        emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RBX, rv_reg_off(rs2));
                    }
                }

                if (taken_pc == start_pc) {
                    /* Hot self-loop: invert condition so taken falls through straight to loop back-edge */
                    uint32_t jcc_exit_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, true));
                    jit_emit_chainable_exit(&jc, taken_pc, count);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jcc_exit_off, b->pos);
                    }
                    jit_emit_chainable_exit(&jc, fall_pc, count);
                } else {
                    uint32_t jcc_taken_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, false));
                    jit_emit_chainable_exit(&jc, fall_pc, count);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jcc_taken_off, b->pos);
                    }
                    jit_emit_chainable_exit(&jc, taken_pc, count);
                }
                ended_with_terminator = true;
                goto end_tb_loop;
            }

            case 0x6FU: { /* JAL (terminates TB) */
                uint64_t target_pc = cur_pc + (uint64_t)jit_imm_j(insn);
                uint64_t link_pc   = cur_pc + (uint64_t)insn_len;
                count++;
                if (rd != 0U) {
                    emit_mov_r64_imm64(b, X64_RAX, link_pc);
                    emit_store_rv64(b, rd, X64_RAX);
                }
                jit_emit_chainable_exit(&jc, target_pc, count);
                ended_with_terminator = true;
                goto end_tb_loop;
            }

            case 0x67U: { /* JALR (terminates TB with inline TB cache lookup!) */
                if (f3 != 0U) {
                    stop_for_interp = true;
                    goto end_tb_loop;
                }
                int32_t imm = jit_imm_i(insn);
                uint64_t link_pc = cur_pc + (uint64_t)insn_len;
                count++;

                /* Compute target BEFORE writing rd (handles rd == rs1!) */
                emit_load_rv64(b, X64_RAX, rs1);
                if (imm != 0) {
                    emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RAX, imm);
                }
                emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -2);

                if (rd != 0U) {
                    emit_mov_r64_imm64(b, X64_RCX, link_pc);
                    emit_store_rv64(b, rd, X64_RCX);
                }

                emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);

                /* Inline TB cache lookup: rdx = &tb_cache[(target >> 1) & MASK] (32B entries) */
                emit_mov_r64_r64(b, X64_RDX, X64_RAX);
                emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 1U);
                emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_TB_CACHE_MASK);
                emit_shift_r64_imm(b, SH_EXT_SHL, X64_RDX, 5U);
                emit_alu_r64_m64(b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_tb_cache));

                emit_cmp_m8_imm8(b, X64_RDX, (int32_t)offsetof(rv64_tb_t, valid), 0U);
                uint32_t m1 = emit_jcc_rel32_placeholder(b, X64_CC_E);
                emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_tb_t, pc));
                uint32_t m2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                emit_cmp_m32_imm(b, X64_RDX, (int32_t)offsetof(rv64_tb_t, flags), (int32_t)flags);
                uint32_t m3 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
                emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, satp));
                emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_tb_t, satp));
                uint32_t m4 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

                /* Cache hit: direct jump to tb->code! (target TB entry checks r12 >= N) */
                emit_jmp_m64(b, X64_RDX, (int32_t)offsetof(rv64_tb_t, code));

                /* Cache miss: write ctx->pc = target and return to dispatcher */
                if (JIT_LIKELY(!b->overflow)) {
                    patch_rel32(b->buf, m1, b->pos);
                    patch_rel32(b->buf, m2, b->pos);
                    patch_rel32(b->buf, m3, b->pos);
                    patch_rel32(b->buf, m4, b->pos);
                }
                emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
                emit_jmp_to(b, jit->exit_epilogue_off);

                ended_with_terminator = true;
                goto end_tb_loop;
            }

            case 0x0FU: { /* MISC-MEM: FENCE (f3==0) is a NOP; FENCE.I (f3==1) exits to interpreter */
                if (f3 == 0U) {
                    break;
                }
                stop_for_interp = true;
                goto end_tb_loop;
            }

            default:
                /* Complex / SYSTEM / CSR / AMO / FP -> terminate TB before this instruction */
                stop_for_interp = true;
                goto end_tb_loop;
        }

        cur_pc += (uint64_t)insn_len;
        page_off += insn_len;
        count++;
    }

end_tb_loop:
    if (count == 0U) {
        return NULL;
    }

    if (!ended_with_terminator) {
        if (stop_for_interp) {
            /* Stopped right before a complex/illegal/system instruction: go straight to interpreter */
            emit_alu_r64_imm(&jc.b, ALU_EXT_SUB, X64_R12, (int32_t)count);
            emit_mov_r64_imm64(&jc.b, X64_RAX, cur_pc);
            emit_mov_m64_r64(&jc.b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
            emit_mov_m8_imm8(&jc.b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_need_interp), 1U);
            emit_jmp_to(&jc.b, jit->exit_epilogue_off);
        } else {
            /* Normal fallthrough (max TB insns or 4 KiB page boundary): chainable exit */
            jit_emit_chainable_exit(&jc, cur_pc, count);
        }
    }

    /* Cold tb_budget_exit stub (when entry/self-loop sees r12 < insn_count) */
    uint32_t budget_exit_off = jc.b.pos;
    emit_mov_r64_imm64(&jc.b, X64_RAX, start_pc);
    emit_mov_m64_r64(&jc.b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
    emit_jmp_to(&jc.b, jit->exit_epilogue_off);

    /* Cold slow-path stubs for loads & stores (TLB miss, MMIO, fault, SMC, unallocated store) */
    for (uint16_t s = 0U; s < jc.num_slow_stubs; s++) {
        uint32_t stub_off = jc.b.pos;
        for (uint16_t p = 0U; p < jc.num_slow_patches; p++) {
            if (jc.slow_patches[p].stub_idx == s && JIT_LIKELY(!jc.b.overflow)) {
                patch_rel32(jc.b.buf, jc.slow_patches[p].patch_off, stub_off);
            }
        }
        if (jc.slow_stubs[s].retired_before > 0U) {
            emit_alu_r64_imm(&jc.b, ALU_EXT_SUB, X64_R12, (int32_t)jc.slow_stubs[s].retired_before);
        }
        emit_mov_r64_imm64(&jc.b, X64_RAX, jc.slow_stubs[s].insn_pc);
        emit_mov_m64_r64(&jc.b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
        emit_mov_m8_imm8(&jc.b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_need_interp), 1U);
        emit_jmp_to(&jc.b, jit->exit_epilogue_off);
    }

    if (JIT_UNLIKELY(jc.b.overflow)) {
        return NULL;
    }

    /* Patch entry cmp imm8 and all budget_exit branches */
    jc.b.buf[entry_cmp_imm_off] = (uint8_t)count;
    for (uint16_t i = 0U; i < jc.num_budget_exit_patches; i++) {
        patch_rel32(jc.b.buf, jc.budget_exit_patches[i], budget_exit_off);
    }

    /* Commit compiled TB */
    jit->code_used = jc.b.pos;
    jit->code_page_4k[ram_page_4k] = 1U;

    uint32_t idx = (uint32_t)((start_pc >> 1) & RV_JIT_TB_CACHE_MASK);
    rv64_tb_t *tb = &jit->tb_cache[idx];
    tb->pc = start_pc;
    tb->satp = ctx->satp;
    tb->code = jit->code_buf + tb_start_off;
    tb->flags = flags;
    tb->insn_count = count;
    tb->valid = 1U;
    jit->compiled_blocks++;

    return tb;
}

/* ============================================================================
 * Main JIT Execution Dispatcher (Direct Block Chaining Loop)
 * ========================================================================== */

int64_t rv64_jit_run(rv64_cpu_t *ctx, int64_t budget) {
    if (JIT_UNLIKELY(budget <= 0)) {
        return budget;
    }
    if (JIT_UNLIKELY(ctx->jit == NULL)) {
        if (!rv64_jit_ensure_init(ctx)) {
            return budget;
        }
    }

    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    if (JIT_UNLIKELY(satp_mode != RV_SATP_MODE_BARE && satp_mode != RV_SATP_MODE_SV39)) {
        return budget;
    }
    if (JIT_UNLIKELY((ctx->pc & 1ULL) != 0ULL)) {
        return budget;
    }

    rv64_jit_state_t *jit = ctx->jit;
    uint32_t flags = jit_compute_flags(ctx);
    uint32_t pending_patch_off = 0U;
    uint64_t pending_flush_gen = jit->flush_gen;

    while (budget > 0) {
        uint64_t pc = ctx->pc;
        uint32_t idx = (uint32_t)((pc >> 1) & RV_JIT_TB_CACHE_MASK);
        rv64_tb_t *tb = &jit->tb_cache[idx];

        if (JIT_UNLIKELY(!tb->valid || tb->pc != pc || tb->flags != flags || tb->satp != ctx->satp)) {
            tb = jit_compile_tb(ctx, pc, flags);
            if (tb == NULL) {
                break;
            }
        }

        /* Patch previous TB's unchained direct exit straight to this TB */
        if (JIT_UNLIKELY(pending_patch_off != 0U)) {
            if (pending_flush_gen == jit->flush_gen) {
                uint32_t target_off = (uint32_t)(tb->code - jit->code_buf);
                patch_rel32(jit->code_buf, pending_patch_off, target_off);
            }
            pending_patch_off = 0U;
        }

        /* Avoid overshoot: let C interpreter finish final < insn_count instructions */
        if (JIT_UNLIKELY(budget < (int64_t)tb->insn_count)) {
            break;
        }

        ctx->jit_last_patch_off = 0U;
        ctx->jit_need_interp = 0U;
        pending_flush_gen = jit->flush_gen;

        int64_t next_budget = jit->enter_fn(ctx, budget, tb->code);
        int64_t executed = budget - next_budget;
        budget = next_budget;

        if (ctx->jit_need_interp != 0U) {
            break;
        }
        if (executed == 0) {
            /* Chained into a TB whose insn_count > remaining budget */
            break;
        }

        pending_patch_off = ctx->jit_last_patch_off;
    }

    return budget;
}

#else /* !RV_JIT_SUPPORTED (non-x86_64 fallback) */

bool rv64_jit_ensure_init(rv64_cpu_t *ctx) {
    if (ctx != NULL) {
        ctx->jit_failed = 1;
    }
    return false;
}

void rv64_jit_destroy(rv64_cpu_t *ctx) { (void)ctx; }
void rv64_jit_flush(rv64_cpu_t *ctx) { (void)ctx; }
void rv64_jit_on_ram_resize(rv64_cpu_t *ctx) { (void)ctx; }
int64_t rv64_jit_run(rv64_cpu_t *ctx, int64_t budget) { (void)ctx; return budget; }
bool rv64_jit_is_active(rv64_cpu_t *ctx) { (void)ctx; return false; }
int32_t rv64_jit_compiled_blocks(const rv64_cpu_t *ctx) { (void)ctx; return 0; }

#endif /* RV_JIT_SUPPORTED */

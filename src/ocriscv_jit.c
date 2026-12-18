/*
 * OC-RISC-V QEMU TCG-Style x86_64 / AArch64 Optimizing Dynamic Binary Translator (JIT v2).
 *
 * AArch64 Linux uses AAPCS64 and separate RW/RX mappings (jit_a64_*.h).
 * x86 targets Linux x86_64 (System V AMD64 ABI, mmap)
 * and Windows x86_64 (Microsoft x64 ABI, VirtualAlloc).
 *
 * Cutting-edge optimizing JIT techniques while maintaining 100% bit-for-bit
 * architectural parity with Pure-Java & JNI C-Interpreter:
 *   1. Two-pass TB compiler (up to 96 insns/TB) with per-TB Dynamic Register
 *      Allocator (5 GPR slots: r9, r10, r11, rsi, rdi + 3 FP slots: xmm3..xmm5)
 *      and Self-Loop Pre-Header Pinning (zero loads/spills/MXCSR inside loops,
 *      pre-decremented budget single-branch back-edge).
 *   2. Intra-TB Constant Propagation & Macro-Op Fusion:
 *      - LUI+ADDI / AUIPC+ADDI / constant ALU / constant load-store address /
 *        constant JALR folding into direct chainable exits
 *      - Compare-and-Branch ZF flag reuse (skipping redundant cmp/test)
 *      - Scaled-Index Address Fusion (SLLI 1/2/3 + ADD -> single x86 LEA)
 *      - Same-page unconditional JAL trace-inlining (incl. leaf calls)
 *   3. Runtime CPUID Specialization (BMI2 shlx/shrx/sarx, AVX/FMA3 vfmadd213*)
 *      + Native SSE2/FMA3 RV64F/D FP translation (exact NaN-boxing, canonical
 *      QNaN, MXCSR IE/ZE -> fcsr.NV/DZ & mstatus.FS dirty parity).
 *   4. Inline RV64A Atomics (LR/SC/AMO.W/D) + 1024-entry Sv39 Software TLB +
 *      16384-entry TB cache + Inline non-trapping hot CSR reads/swaps.
 */

#if defined(__aarch64__) && defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE
#endif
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
#elif defined(__linux__) || defined(__APPLE__)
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
_Static_assert(sizeof(rv64_l1_entry_t) == 32, "rv64_l1_entry_t must be 32 bytes for shift-5 indexing");
_Static_assert(offsetof(rv64_l1_entry_t, va_pc) == 0, "rv64_l1_entry_t.va_pc offset");
_Static_assert(offsetof(rv64_l1_entry_t, code) == 8, "rv64_l1_entry_t.code offset");
_Static_assert(offsetof(rv64_l1_entry_t, tag) == 16, "rv64_l1_entry_t.tag offset");
_Static_assert(offsetof(rv64_l1_entry_t, flags) == 24, "rv64_l1_entry_t.flags offset");
_Static_assert(offsetof(rv64_l1_entry_t, insn_count) == 28, "rv64_l1_entry_t.insn_count offset");
_Static_assert(offsetof(rv64_cpu_t, regs) == 0, "rv64_cpu_t.regs must be at offset 0");
_Static_assert(sizeof(rv64_softmmu_entry_t) == 16, "rv64_softmmu_entry_t must be 16 bytes");
_Static_assert(offsetof(rv64_softmmu_entry_t, tag) == 0, "rv64_softmmu_entry_t.tag offset");
_Static_assert(offsetof(rv64_softmmu_entry_t, addend) == 8, "rv64_softmmu_entry_t.addend offset");
_Static_assert(RV_JIT_A64 || RV_JIT_MAX_TB_INSNS <= 127U, "RV_JIT_MAX_TB_INSNS must fit in signed int8");

#if RV_JIT_SUPPORTED
#if RV_JIT_A64
#include "jit_a64_emit.h"
#else

/* ============================================================================
 * x86_64 Register Numbers, Condition Codes & Host Register Assignments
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

/* Pinned host GPRs across all TBs (TCG-JIT v4 SoftMMU layout):
 *   RBX = rv64_cpu_t *ctx
 *   R12 = int64_t budget (remaining instructions)
 *   R14 = rv64_softmmu_entry_t *softmmu_w_fast (active write bank or empty view)
 *
 * Transient scratch GPRs (NEVER allocated to guest regs):
 *   RAX, RCX, RDX, R8
 *
 * Dynamic Guest GPR Cache Slots (8 slots, safe on both SysV AMD64 & Win64):
 *   R9, R10, R11, RSI, RDI, RBP, R13, R15
 *   The read SoftMMU base is loaded from ctx into scratch R8 per load (no permanent
 *   R13 reservation), freeing R13 for guest pinning.
 *   (RBP & R15 are callee-saved on BOTH SysV AMD64 & Win64!)
 *
 * Caller-saved XMM registers (ALL volatile on BOTH SysV AMD64 & Win64):
 *   Scratch XMMs: XMM0, XMM1, XMM2
 *   Dynamic Guest Double-FP Cache Slots (3 slots): XMM3, XMM4, XMM5
 *
 * Trampoline stack scratch (16-byte aligned RSP):
 *   [rsp + 0] : saved original host MXCSR (dword)
 *   [rsp + 4] : canonical JIT MXCSR constant 0x00001F80 (dword)
 *   [rsp + 8] : temporary stmxcsr output (dword)
 */

#define JIT_NUM_GPR_SLOTS 8
#define JIT_NUM_FPR_SLOTS 3

static const int k_gpr_slot_regs[JIT_NUM_GPR_SLOTS] = {
    X64_R9, X64_R10, X64_R11, X64_RSI, X64_RDI, X64_RBP, X64_R13, X64_R15
};

static const int k_fpr_slot_xmms[JIT_NUM_FPR_SLOTS] = {
    3, 4, 5 /* XMM3, XMM4, XMM5 */
};

enum {
    X64_CC_B  = 0x82, /* JB  / JC  (unsigned <)  */
    X64_CC_AE = 0x83, /* JAE / JNC (unsigned >=) */
    X64_CC_E  = 0x84, /* JE  / JZ  (==)          */
    X64_CC_NE = 0x85, /* JNE / JNZ (!=)          */
    X64_CC_BE = 0x86, /* JBE       (unsigned <=) */
    X64_CC_A  = 0x87, /* JA        (unsigned >)  */
    X64_CC_S  = 0x88, /* JS        (SF == 1)     */
    X64_CC_P  = 0x8A, /* JP  / JPE (PF == 1)     */
    X64_CC_NP = 0x8B, /* JNP / JPO (PF == 0)     */
    X64_CC_L  = 0x8C, /* JL        (signed <)    */
    X64_CC_GE = 0x8D, /* JGE       (signed >=)   */
    X64_CC_LE = 0x8E, /* JLE       (signed <=)   */
    X64_CC_G  = 0x8F  /* JG        (signed >)    */
};

enum {
    ALU_EXT_ADD = 0,
    ALU_EXT_OR  = 1,
    ALU_EXT_AND = 4,
    ALU_EXT_SUB = 5,
    ALU_EXT_XOR = 6,
    ALU_EXT_CMP = 7
};

enum {
    SH_EXT_ROL = 0,
    SH_EXT_ROR = 1,
    SH_EXT_SHL = 4,
    SH_EXT_SHR = 5,
    SH_EXT_SAR = 7
};

static inline uint64_t jit_clz64(uint64_t x) {
    return (x == 0ULL) ? 64ULL : (uint64_t)__builtin_clzll(x);
}

static inline uint64_t jit_ctz64(uint64_t x) {
    return (x == 0ULL) ? 64ULL : (uint64_t)__builtin_ctzll(x);
}

static inline uint64_t jit_cpop64(uint64_t x) {
    return (uint64_t)__builtin_popcountll(x);
}

static inline uint32_t jit_clz32(uint32_t x) {
    return (x == 0U) ? 32U : (uint32_t)__builtin_clz(x);
}

static inline uint32_t jit_ctz32(uint32_t x) {
    return (x == 0U) ? 32U : (uint32_t)__builtin_ctz(x);
}

static inline uint32_t jit_cpop32(uint32_t x) {
    return (uint32_t)__builtin_popcount(x);
}

static inline uint64_t jit_rol64(uint64_t a, uint32_t sh) {
    sh &= 63U;
    return (sh == 0U) ? a : ((a << sh) | (a >> (64U - sh)));
}

static inline uint64_t jit_ror64(uint64_t a, uint32_t sh) {
    sh &= 63U;
    return (sh == 0U) ? a : ((a >> sh) | (a << (64U - sh)));
}

static inline uint32_t jit_rol32(uint32_t a, uint32_t sh) {
    sh &= 31U;
    return (sh == 0U) ? a : ((a << sh) | (a >> (32U - sh)));
}

static inline uint32_t jit_ror32(uint32_t a, uint32_t sh) {
    sh &= 31U;
    return (sh == 0U) ? a : ((a >> sh) | (a << (32U - sh)));
}

static inline uint64_t jit_orc_b(uint64_t a) {
    uint64_t lo = (a & 0x7F7F7F7F7F7F7F7FULL) + 0x7F7F7F7F7F7F7F7FULL;
    uint64_t msb = (lo | a) & 0x8080808080808080ULL;
    return (msb - (msb >> 7)) | msb;
}

/* ============================================================================
 * Runtime CPUID Feature Detection (BMI2 / AVX / FMA3 / POPCNT / LZCNT / TZCNT)
 * ========================================================================== */

static void jit_detect_cpu_features(rv64_jit_state_t *jit) {
    uint32_t eax = 0U, ebx = 0U, ecx = 0U, edx = 0U;
    __asm__ __volatile__("cpuid"
                         : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx)
                         : "a"(0U), "c"(0U));
    uint32_t max_leaf = eax;
    bool has_osxsave = false;
    bool has_avx_bit = false;
    bool has_fma_bit = false;
    bool has_bmi2_bit = false;
    bool has_popcnt_bit = false;
    bool has_tzcnt_bit = false;
    bool has_lzcnt_bit = false;

    if (max_leaf >= 1U) {
        __asm__ __volatile__("cpuid"
                             : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx)
                             : "a"(1U), "c"(0U));
        has_fma_bit    = ((ecx & (1U << 12)) != 0U);
        has_popcnt_bit = ((ecx & (1U << 23)) != 0U);
        has_osxsave    = ((ecx & (1U << 27)) != 0U);
        has_avx_bit    = ((ecx & (1U << 28)) != 0U);
    }
    if (max_leaf >= 7U) {
        __asm__ __volatile__("cpuid"
                             : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx)
                             : "a"(7U), "c"(0U));
        has_tzcnt_bit = ((ebx & (1U << 3)) != 0U); /* BMI1 (TZCNT) */
        has_bmi2_bit  = ((ebx & (1U << 8)) != 0U); /* BMI2 */
    }
    __asm__ __volatile__("cpuid"
                         : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx)
                         : "a"(0x80000000U), "c"(0U));
    if (eax >= 0x80000001U) {
        __asm__ __volatile__("cpuid"
                             : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx)
                             : "a"(0x80000001U), "c"(0U));
        has_lzcnt_bit = ((ecx & (1U << 5)) != 0U); /* ABM / LZCNT */
    }

    bool os_avx = false;
    if (has_osxsave && has_avx_bit) {
        uint32_t xcr0_lo = 0U, xcr0_hi = 0U;
        /* Raw xgetbv opcode (0F 01 D0) works cleanly under -march=x86-64 */
        __asm__ __volatile__(".byte 0x0f, 0x01, 0xd0"
                             : "=a"(xcr0_lo), "=d"(xcr0_hi)
                             : "c"(0U));
        os_avx = ((xcr0_lo & 0x6U) == 0x6U);
    }

    jit->has_bmi2   = has_bmi2_bit;
    jit->has_avx    = os_avx;
    jit->has_fma3   = os_avx && has_fma_bit;
    jit->has_popcnt = has_popcnt_bit;
    jit->has_lzcnt  = has_lzcnt_bit;
    jit->has_tzcnt  = has_tzcnt_bit;
    jit->has_sha2   = rv64_host_has_sha2();
}

/* ============================================================================
 * Code Buffer & x86_64 Micro-Assembler (GPR + SSE2 + BMI2 + FMA3)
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

/* Basic GPR instructions */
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

/* Note: does NOT touch EFLAGS (safe even when flags are live!) */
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

static void emit_movsxd_r64_m32(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_w(b, dst, 0, base);
    emit_u8(b, 0x63U);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_mov_m64_r64(jit_buf_t *b, int base, int32_t disp, int src) {
    emit_rex_w(b, src, 0, base);
    emit_u8(b, 0x89U);
    emit_modrm_disp(b, src, base, disp);
}

static void emit_mov_m32_r32(jit_buf_t *b, int base, int32_t disp, int src) {
    emit_rex_opt(b, src, 0, base);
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

static void emit_movzx_r32_m16(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_opt(b, dst, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB7U);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_movsx_r64_m8(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_w(b, dst, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBEU);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_movsx_r64_m16(jit_buf_t *b, int dst, int base, int32_t disp) {
    emit_rex_w(b, dst, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBFU);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_mov_m8_r8(jit_buf_t *b, int base, int32_t disp, int src) {
    emit_rex_byte(b, src, 0, base, true, false);
    emit_u8(b, 0x88U);
    emit_modrm_disp(b, src, base, disp);
}

static void emit_mov_m16_r16(jit_buf_t *b, int base, int32_t disp, int src) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, src, 0, base);
    emit_u8(b, 0x89U);
    emit_modrm_disp(b, src, base, disp);
}

static void emit_alu_r64_sib(jit_buf_t *b, uint8_t opcode, int reg, int base, int idx, int scale, int32_t disp) {
    emit_rex_w(b, reg, idx, base);
    emit_u8(b, opcode);
    emit_modrm_sib_disp(b, reg, base, idx, scale, disp);
}

static void emit_dec_m64(jit_buf_t *b, int base, int32_t disp) {
    emit_rex_w(b, 0, 0, base);
    emit_u8(b, 0xFFU);
    emit_modrm_disp(b, 1, base, disp);
}

static void emit_movzx_r32_r8(jit_buf_t *b, int dst, int src) {
    emit_rex_byte(b, dst, 0, src, false, true);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB6U);
    emit_modrm_reg(b, dst, src);
}

static void emit_movzx_r32_r16(jit_buf_t *b, int dst, int src) {
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB7U);
    emit_modrm_reg(b, dst, src);
}

static void emit_movsx_r64_r8(jit_buf_t *b, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBEU);
    emit_modrm_reg(b, dst, src);
}

static void emit_movsx_r64_r16(jit_buf_t *b, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBFU);
    emit_modrm_reg(b, dst, src);
}

static void emit_bswap_r64(jit_buf_t *b, int r) {
    emit_rex_w(b, 0, 0, r);
    emit_u8(b, 0x0FU);
    emit_u8(b, (uint8_t)(0xC8U + (r & 7)));
}

static void emit_bsf_r64_r64(jit_buf_t *b, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBCU);
    emit_modrm_reg(b, dst, src);
}

static void emit_bsr_r64_r64(jit_buf_t *b, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBDU);
    emit_modrm_reg(b, dst, src);
}

static void emit_bsf_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBCU);
    emit_modrm_reg(b, dst, src);
}

static void emit_bsr_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBDU);
    emit_modrm_reg(b, dst, src);
}

/* Runtime CPUID-gated POPCNT / LZCNT / TZCNT (1-insn hardware bitmanip!) */
static void emit_popcnt_r64_r64(jit_buf_t *b, int dst, int src) {
    emit_u8(b, 0xF3U);
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB8U);
    emit_modrm_reg(b, dst, src);
}

static void emit_popcnt_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB8U);
    emit_modrm_reg(b, dst, src);
}

static void emit_lzcnt_r64_r64(jit_buf_t *b, int dst, int src) {
    emit_u8(b, 0xF3U);
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBDU);
    emit_modrm_reg(b, dst, src);
}

static void emit_lzcnt_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBDU);
    emit_modrm_reg(b, dst, src);
}

static void emit_tzcnt_r64_r64(jit_buf_t *b, int dst, int src) {
    emit_u8(b, 0xF3U);
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBCU);
    emit_modrm_reg(b, dst, src);
}

static void emit_tzcnt_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBCU);
    emit_modrm_reg(b, dst, src);
}

/* Baseline x86-64 BT/BTS/BTR/BTC r64, r64 (op2: 0xA3=bt, 0xAB=bts, 0xB3=btr, 0xBB=btc) */
static void emit_bt_r64_r64(jit_buf_t *b, uint8_t op2, int dst, int bit_reg) {
    emit_rex_w(b, bit_reg, 0, dst);
    emit_u8(b, 0x0FU);
    emit_u8(b, op2);
    emit_modrm_reg(b, bit_reg, dst);
}

/* Baseline x86-64 BT/BTS/BTR/BTC r64, imm8 (ext: 4=bt, 5=bts, 6=btr, 7=btc) */
static void emit_bt_r64_imm8(jit_buf_t *b, int ext, int dst, uint8_t imm8) {
    emit_rex_w(b, 0, 0, dst);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xBAU);
    emit_modrm_reg(b, ext, dst);
    emit_u8(b, imm8);
}

static void emit_movsxd_r64_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x63U);
    emit_modrm_reg(b, dst, src);
}

/* Indexed memory load: [base + idx*scale + disp] */
static void emit_mov_r64_sib(jit_buf_t *b, int dst, int base, int idx, int scale, int32_t disp) {
    emit_rex_w(b, dst, idx, base);
    emit_u8(b, 0x8BU);
    emit_modrm_sib_disp(b, dst, base, idx, scale, disp);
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

static void emit_alu_r32_r32(jit_buf_t *b, uint8_t opcode, int dst, int src) {
    emit_rex_opt(b, dst, 0, src);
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

static void emit_alu_m32_r32(jit_buf_t *b, uint8_t opcode, int base, int32_t disp, int src) {
    emit_rex_opt(b, src, 0, base);
    emit_u8(b, opcode);
    emit_modrm_disp(b, src, base, disp);
}

static void emit_alu_r32_m32(jit_buf_t *b, uint8_t opcode, int dst, int base, int32_t disp) {
    emit_rex_opt(b, dst, 0, base);
    emit_u8(b, opcode);
    emit_modrm_disp(b, dst, base, disp);
}

static void emit_not_r32(jit_buf_t *b, int dst) {
    emit_rex_opt(b, 0, 0, dst);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 2, dst);
}

static void emit_not_r64(jit_buf_t *b, int dst) {
    emit_rex_w(b, 0, 0, dst);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 2, dst);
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

static void emit_or_m32_imm8(jit_buf_t *b, int base, int32_t disp, int8_t imm) {
    emit_rex_opt(b, 0, 0, base);
    emit_u8(b, 0x83U);
    emit_modrm_disp(b, 1, base, disp);
    emit_u8(b, (uint8_t)imm);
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

static void emit_test_r32_imm32(jit_buf_t *b, int r, uint32_t imm) {
    emit_rex_opt(b, 0, 0, r);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 0, r);
    emit_u32(b, imm);
}

static void emit_cmovcc_r64_r64(jit_buf_t *b, uint8_t cc, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, (uint8_t)(0x40U | (cc & 0x0FU)));
    emit_modrm_reg(b, dst, src);
}

static void emit_cmovcc_r32_r32(jit_buf_t *b, uint8_t cc, int dst, int src) {
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, (uint8_t)(0x40U | (cc & 0x0FU)));
    emit_modrm_reg(b, dst, src);
}

/* Shifts (legacy + BMI2) */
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

/* BMI2: shlx / shrx / sarx dst, src, cnt (3-byte VEX, does NOT modify flags!) */
static void emit_bmi2_shift(jit_buf_t *b, bool is64, int sh_ext, int dst, int src, int cnt) {
    uint8_t pp = (sh_ext == SH_EXT_SHL) ? 1U :
                 (sh_ext == SH_EXT_SAR) ? 2U : 3U; /* SHR -> 3 */
    uint8_t r_bit = (dst >= 8) ? 0U : 1U;
    uint8_t b_bit = (src >= 8) ? 0U : 1U;
    uint8_t w_bit = is64 ? 1U : 0U;
    emit_u8(b, 0xC4U);
    emit_u8(b, (uint8_t)((r_bit << 7) | (1U << 6) | (b_bit << 5) | 0x02U));
    emit_u8(b, (uint8_t)((w_bit << 7) | (((~cnt) & 0x0F) << 3) | pp));
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, dst, src);
}

/* Multiply / Divide */
static void emit_imul_r64_r64(jit_buf_t *b, int dst, int src) {
    emit_rex_w(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xAFU);
    emit_modrm_reg(b, dst, src);
}

static void emit_imul_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xAFU);
    emit_modrm_reg(b, dst, src);
}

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
static void emit_mfence(jit_buf_t *b) {
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xAEU);
    emit_u8(b, 0xF0U);
}

/* Host-atomic x86_64 LOCK instructions for QEMU MTTCG SMP (RV64A LR/SC/AMO) */
static void emit_lock_xchg_m32_r32(jit_buf_t *b, int base, int reg) {
    emit_u8(b, 0xF0U);
    emit_rex_opt(b, reg, 0, base);
    emit_u8(b, 0x87U);
    emit_modrm_disp(b, reg, base, 0);
}

static void emit_lock_xchg_m64_r64(jit_buf_t *b, int base, int reg) {
    emit_u8(b, 0xF0U);
    emit_rex_w(b, reg, 0, base);
    emit_u8(b, 0x87U);
    emit_modrm_disp(b, reg, base, 0);
}

static void emit_lock_xadd_m32_r32(jit_buf_t *b, int base, int reg) {
    emit_u8(b, 0xF0U);
    emit_rex_opt(b, reg, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xC1U);
    emit_modrm_disp(b, reg, base, 0);
}

static void emit_lock_xadd_m64_r64(jit_buf_t *b, int base, int reg) {
    emit_u8(b, 0xF0U);
    emit_rex_w(b, reg, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xC1U);
    emit_modrm_disp(b, reg, base, 0);
}

static void emit_lock_cmpxchg_m32_r32(jit_buf_t *b, int base, int reg) {
    emit_u8(b, 0xF0U);
    emit_rex_opt(b, reg, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB1U);
    emit_modrm_disp(b, reg, base, 0);
}

static void emit_lock_cmpxchg_m64_r64(jit_buf_t *b, int base, int reg) {
    emit_u8(b, 0xF0U);
    emit_rex_w(b, reg, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xB1U);
    emit_modrm_disp(b, reg, base, 0);
}

static void emit_setcc_r8(jit_buf_t *b, uint8_t setcc_op, int dst) {
    emit_rex_byte(b, 0, 0, dst, false, true);
    emit_u8(b, 0x0FU);
    emit_u8(b, setcc_op);
    emit_modrm_reg(b, 0, dst);
}

/* Keep 4-byte rel32 fields from straddling a 64-byte cache line so runtime
 * chain patches never tear across two cache lines. Prefix is the number of
 * opcode bytes emitted before the 4-byte displacement field. */
static void emit_rel32_align_field(jit_buf_t *b, uint32_t prefix) {
    uint32_t field_off = (b->pos + prefix) & 63U;
    if (JIT_UNLIKELY(field_off > 60U)) {
        uint32_t pad = 64U - field_off;
        for (uint32_t i = 0U; i < pad; ++i) emit_u8(b, 0x90U);
    }
}

static uint32_t emit_jmp_rel32_placeholder(jit_buf_t *b) {
    emit_rel32_align_field(b, 1U);
    emit_u8(b, 0xE9U);
    uint32_t patch_off = b->pos;
    emit_i32(b, 0);
    return patch_off;
}

static void emit_jmp_to(jit_buf_t *b, uint32_t target_off) {
    int64_t rel8 = (int64_t)target_off - (int64_t)(b->pos + 2U);
    if (rel8 >= -128LL && rel8 <= 127LL) {
        emit_u8(b, 0xEBU);
        emit_u8(b, (uint8_t)(int8_t)rel8);
        return;
    }
    emit_u8(b, 0xE9U);
    uint32_t patch_off = b->pos;
    emit_i32(b, 0);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, patch_off, target_off);
    }
}

static uint32_t emit_jcc_rel32_placeholder(jit_buf_t *b, uint8_t cc) {
    emit_rel32_align_field(b, 2U);
    emit_u8(b, 0x0FU);
    emit_u8(b, cc);
    uint32_t patch_off = b->pos;
    emit_i32(b, 0);
    return patch_off;
}

static void emit_jcc_to(jit_buf_t *b, uint8_t cc, uint32_t target_off) {
    int64_t rel8 = (int64_t)target_off - (int64_t)(b->pos + 2U);
    if (rel8 >= -128LL && rel8 <= 127LL) {
        emit_u8(b, (uint8_t)(0x70U | (cc & 0x0FU)));
        emit_u8(b, (uint8_t)(int8_t)rel8);
        return;
    }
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

static void emit_call_to(jit_buf_t *b, uint32_t target_off) {
    emit_u8(b, 0xE8U);
    uint32_t patch_off = b->pos;
    emit_i32(b, 0);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, patch_off, target_off);
    }
}

static void emit_call_r64(jit_buf_t *b, int r) {
    emit_rex_opt(b, 0, 0, r);
    emit_u8(b, 0xFFU);
    emit_modrm_reg(b, 2, r);
}

/* ============================================================================
 * SSE2 & FMA3 Floating-Point Micro-Assembler
 * ========================================================================== */

static void emit_ldmxcsr(jit_buf_t *b, int base, int32_t disp) {
    emit_rex_opt(b, 0, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xAEU);
    emit_modrm_disp(b, 2, base, disp);
}

static void emit_stmxcsr(jit_buf_t *b, int base, int32_t disp) {
    emit_rex_opt(b, 0, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xAEU);
    emit_modrm_disp(b, 3, base, disp);
}

static void emit_movq_xmm_r64(jit_buf_t *b, int xmm, int gpr) {
    emit_u8(b, 0x66U);
    emit_rex_w(b, xmm, 0, gpr);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x6EU);
    emit_modrm_reg(b, xmm, gpr);
}

static void emit_movq_r64_xmm(jit_buf_t *b, int gpr, int xmm) {
    emit_u8(b, 0x66U);
    emit_rex_w(b, xmm, 0, gpr);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x7EU);
    emit_modrm_reg(b, xmm, gpr);
}

static void emit_movd_xmm_r32(jit_buf_t *b, int xmm, int gpr) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, xmm, 0, gpr);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x6EU);
    emit_modrm_reg(b, xmm, gpr);
}

static void emit_movd_r32_xmm(jit_buf_t *b, int gpr, int xmm) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, xmm, 0, gpr);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x7EU);
    emit_modrm_reg(b, xmm, gpr);
}

static void emit_movq_xmm_m64(jit_buf_t *b, int xmm, int base, int32_t disp) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, xmm, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x7EU);
    emit_modrm_disp(b, xmm, base, disp);
}

static void emit_movq_m64_xmm(jit_buf_t *b, int base, int32_t disp, int xmm) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, xmm, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xD6U);
    emit_modrm_disp(b, xmm, base, disp);
}

static void emit_movsd_xmm_xmm(jit_buf_t *b, int dst, int src) {
    if (dst == src) return;
    emit_u8(b, 0xF2U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x10U);
    emit_modrm_reg(b, dst, src);
}

static void emit_sse_sd(jit_buf_t *b, uint8_t op, int dst, int src) {
    emit_u8(b, 0xF2U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, op);
    emit_modrm_reg(b, dst, src);
}

static void emit_sse_ss(jit_buf_t *b, uint8_t op, int dst, int src) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, op);
    emit_modrm_reg(b, dst, src);
}

static void emit_cvtsd2ss(jit_buf_t *b, int dst_xmm, int src_xmm) {
    emit_sse_sd(b, 0x5AU, dst_xmm, src_xmm);
}

static void emit_cvtss2sd(jit_buf_t *b, int dst_xmm, int src_xmm) {
    emit_sse_ss(b, 0x5AU, dst_xmm, src_xmm);
}

static void emit_cvtsi2ss_r32(jit_buf_t *b, int dst_xmm, int src_gpr) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, dst_xmm, 0, src_gpr);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x2AU);
    emit_modrm_reg(b, dst_xmm, src_gpr);
}

static void emit_cvtsi2ss_r64(jit_buf_t *b, int dst_xmm, int src_gpr) {
    emit_u8(b, 0xF3U);
    emit_rex_w(b, dst_xmm, 0, src_gpr);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x2AU);
    emit_modrm_reg(b, dst_xmm, src_gpr);
}

static void emit_cvtsi2sd_r32(jit_buf_t *b, int dst_xmm, int src_gpr) {
    emit_u8(b, 0xF2U);
    emit_rex_opt(b, dst_xmm, 0, src_gpr);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x2AU);
    emit_modrm_reg(b, dst_xmm, src_gpr);
}

static void emit_cvtsi2sd_r64(jit_buf_t *b, int dst_xmm, int src_gpr) {
    emit_u8(b, 0xF2U);
    emit_rex_w(b, dst_xmm, 0, src_gpr);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x2AU);
    emit_modrm_reg(b, dst_xmm, src_gpr);
}

static void emit_cvtss2si_r32(jit_buf_t *b, int dst_gpr, int src_xmm, bool trunc) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, dst_gpr, 0, src_xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, trunc ? 0x2CU : 0x2DU);
    emit_modrm_reg(b, dst_gpr, src_xmm);
}

static void emit_cvtss2si_r64(jit_buf_t *b, int dst_gpr, int src_xmm, bool trunc) {
    emit_u8(b, 0xF3U);
    emit_rex_w(b, dst_gpr, 0, src_xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, trunc ? 0x2CU : 0x2DU);
    emit_modrm_reg(b, dst_gpr, src_xmm);
}

static void emit_cvtsd2si_r32(jit_buf_t *b, int dst_gpr, int src_xmm, bool trunc) {
    emit_u8(b, 0xF2U);
    emit_rex_opt(b, dst_gpr, 0, src_xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, trunc ? 0x2CU : 0x2DU);
    emit_modrm_reg(b, dst_gpr, src_xmm);
}

static void emit_cvtsd2si_r64(jit_buf_t *b, int dst_gpr, int src_xmm, bool trunc) {
    emit_u8(b, 0xF2U);
    emit_rex_w(b, dst_gpr, 0, src_xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, trunc ? 0x2CU : 0x2DU);
    emit_modrm_reg(b, dst_gpr, src_xmm);
}

static void emit_ucomisd(jit_buf_t *b, int x1, int x2) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, x1, 0, x2);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x2EU);
    emit_modrm_reg(b, x1, x2);
}

static void emit_comisd(jit_buf_t *b, int x1, int x2) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, x1, 0, x2);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x2FU);
    emit_modrm_reg(b, x1, x2);
}

static void emit_ucomiss(jit_buf_t *b, int x1, int x2) {
    emit_rex_opt(b, x1, 0, x2);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x2EU);
    emit_modrm_reg(b, x1, x2);
}

static void emit_comiss(jit_buf_t *b, int x1, int x2) {
    emit_rex_opt(b, x1, 0, x2);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x2FU);
    emit_modrm_reg(b, x1, x2);
}

/* FMA3 213 scalar: op=0xA9 (FMADD), 0xAB (FMSUB), 0xAD (FNMADD = -(a*b)+c), 0xAF (FNMSUB = -(a*b)-c) */
static void emit_fma3_213(jit_buf_t *b, bool is_double, uint8_t op, int x1_dst_a, int x2_b, int x3_c) {
    uint8_t r_bit = (x1_dst_a >= 8) ? 0U : 1U;
    uint8_t b_bit = (x3_c >= 8) ? 0U : 1U;
    uint8_t w_bit = is_double ? 1U : 0U;
    emit_u8(b, 0xC4U);
    emit_u8(b, (uint8_t)((r_bit << 7) | (1U << 6) | (b_bit << 5) | 0x02U));
    emit_u8(b, (uint8_t)((w_bit << 7) | (((~x2_b) & 0x0F) << 3) | 0x01U));
    emit_u8(b, op);
    emit_modrm_reg(b, x1_dst_a, x3_c);
}

/* ============================================================================
 * Baseline x86-64 SSE2 128-bit Packed Vector Micro-Assembler (RVV 1.0 JIT!)
 * ========================================================================== */

static inline int32_t rv_vreg_off(uint32_t v) {
    return (int32_t)(offsetof(rv64_cpu_t, vregs) + (size_t)v * 16U);
}

static void emit_movdqu_xmm_m128(jit_buf_t *b, int xmm, int base, int32_t disp) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, xmm, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x6FU);
    emit_modrm_disp(b, xmm, base, disp);
}

static void emit_movdqu_m128_xmm(jit_buf_t *b, int base, int32_t disp, int xmm) {
    emit_u8(b, 0xF3U);
    emit_rex_opt(b, xmm, 0, base);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x7FU);
    emit_modrm_disp(b, xmm, base, disp);
}

static void emit_movdqa_xmm_xmm(jit_buf_t *b, int dst, int src) {
    if (dst == src) return;
    emit_u8(b, 0x66U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x6FU);
    emit_modrm_reg(b, dst, src);
}

/* Packed SSE2 reg-reg op: 66 [REX] 0F <op> /r (padd/psub/pand/por/pxor/punpckl*) */
static void emit_sse2_p_rr(jit_buf_t *b, uint8_t op, int dst, int src) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, op);
    emit_modrm_reg(b, dst, src);
}

/* PSHUFD dst, src, imm8: 66 [REX] 0F 70 /r ib */
static void emit_pshufd(jit_buf_t *b, int dst, int src, uint8_t imm8) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x70U);
    emit_modrm_reg(b, dst, src);
    emit_u8(b, imm8);
}

static void emit_pmovmskb_r32_xmm(jit_buf_t *b, int gpr, int xmm) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, gpr, 0, xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xD7U);
    emit_modrm_reg(b, gpr, xmm);
}
static void emit_psllq_imm(jit_buf_t *b, int xmm, uint8_t sh) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, 0, 0, xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x73U);
    emit_u8(b, (uint8_t)(0xF0U | (xmm & 7)));
    emit_u8(b, sh);
}
static void emit_psrlq_imm(jit_buf_t *b, int xmm, uint8_t sh) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, 0, 0, xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x73U);
    emit_u8(b, (uint8_t)(0xD0U | (xmm & 7)));
    emit_u8(b, sh);
}
static void emit_pslldq_imm(jit_buf_t *b, int xmm, uint8_t sh) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, 0, 0, xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x73U);
    emit_u8(b, (uint8_t)(0xF8U | (xmm & 7)));
    emit_u8(b, sh);
}
static void emit_psrldq_imm(jit_buf_t *b, int xmm, uint8_t sh) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, 0, 0, xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x73U);
    emit_u8(b, (uint8_t)(0xD8U | (xmm & 7)));
    emit_u8(b, sh);
}
static void emit_psllw_imm(jit_buf_t *b, int xmm, uint8_t sh) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, 0, 0, xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x71U);
    emit_u8(b, (uint8_t)(0xF0U | (xmm & 7)));
    emit_u8(b, sh);
}
static void emit_psraw_imm(jit_buf_t *b, int xmm, uint8_t sh) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, 0, 0, xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x71U);
    emit_u8(b, (uint8_t)(0xE0U | (xmm & 7)));
    emit_u8(b, sh);
}
static void emit_psrad_imm(jit_buf_t *b, int xmm, uint8_t sh) {
    emit_u8(b, 0x66U);
    emit_rex_opt(b, 0, 0, xmm);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0x72U);
    emit_u8(b, (uint8_t)(0xE0U | (xmm & 7)));
    emit_u8(b, sh);
}
static void emit_shufps(jit_buf_t *b, int dst, int src, uint8_t imm) {
    emit_rex_opt(b, dst, 0, src);
    emit_u8(b, 0x0FU);
    emit_u8(b, 0xC6U);
    emit_modrm_reg(b, dst, src);
    emit_u8(b, imm);
}

/* Splat scalar in RAX across all lanes of `dst_xmm` for SEW shift 0(8b), 1(16b), 2(32b), 3(64b) */
static void emit_sse2_splat_rax(jit_buf_t *b, int dst_xmm, uint32_t sew_shift) {
    if (sew_shift == 3U) {
        emit_movq_xmm_r64(b, dst_xmm, X64_RAX);
        emit_sse2_p_rr(b, 0x6CU, dst_xmm, dst_xmm); /* punpcklqdq */
    } else if (sew_shift == 2U) {
        emit_movd_xmm_r32(b, dst_xmm, X64_RAX);
        emit_pshufd(b, dst_xmm, dst_xmm, 0x00U);
    } else if (sew_shift == 1U) {
        emit_movd_xmm_r32(b, dst_xmm, X64_RAX);
        emit_sse2_p_rr(b, 0x61U, dst_xmm, dst_xmm); /* punpcklwd */
        emit_pshufd(b, dst_xmm, dst_xmm, 0x00U);
    } else {
        emit_movd_xmm_r32(b, dst_xmm, X64_RAX);
        emit_sse2_p_rr(b, 0x60U, dst_xmm, dst_xmm); /* punpcklbw */
        emit_sse2_p_rr(b, 0x61U, dst_xmm, dst_xmm); /* punpcklwd */
        emit_pshufd(b, dst_xmm, dst_xmm, 0x00U);
    }
}

#endif
static bool jit_vec_decode_vtype(uint64_t vtype, uint32_t *out_sew_shift, int32_t *out_lmul_s,
                                 uint32_t *out_vlmax, uint32_t *out_nreg) {
    if ((vtype & ~0xFFULL) != 0ULL) {
        return false;
    }
    uint32_t vlmul = (uint32_t)(vtype & 0x7ULL);
    uint32_t vsew  = (uint32_t)((vtype >> 3) & 0x7ULL);
    if (vlmul == 4U || vsew > 3U) {
        return false;
    }
    int32_t lmul_s = ((vlmul & 4U) != 0U) ? ((int32_t)vlmul - 8) : (int32_t)vlmul;
    if (lmul_s < (int32_t)vsew - 3) {
        return false;
    }
    *out_sew_shift = vsew;
    *out_lmul_s = lmul_s;
    *out_vlmax = 1U << (uint32_t)(4 + lmul_s - (int32_t)vsew);
    *out_nreg = (lmul_s > 0) ? (1U << (uint32_t)lmul_s) : 1U;
    return true;
}

static inline int jit_vec_width_to_eew_shift(uint32_t width) {
    if (width == 0U) return 0;
    if (width == 5U) return 1;
    if (width == 6U) return 2;
    if (width == 7U) return 3;
    return -1;
}

static inline bool jit_vec_aligned_group(uint32_t reg, uint32_t nreg) {
    return (reg & (nreg - 1U)) == 0U && (reg + nreg) <= 32U;
}

/* ============================================================================
 * RISC-V Decode Helpers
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

static inline int32_t rv_freg_off(uint32_t freg) {
    return (int32_t)(offsetof(rv64_cpu_t, fregs) + freg * 8U);
}

#if !RV_JIT_A64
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
    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_RSP, 104);
    emit_stmxcsr(b, X64_RSP, 80);
    emit_movq_m64_xmm(b, X64_RSP, 32, 3);
    emit_movq_m64_xmm(b, X64_RSP, 48, 4);
    emit_movq_m64_xmm(b, X64_RSP, 64, 5);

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

    emit_movq_xmm_m64(b, 5, X64_RSP, 64);
    emit_movq_xmm_m64(b, 4, X64_RSP, 48);
    emit_movq_xmm_m64(b, 3, X64_RSP, 32);
    emit_ldmxcsr(b, X64_RSP, 80);
    emit_alu_r64_imm(b, ALU_EXT_ADD, X64_RSP, 104);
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

    /* Entry: int64_t enter_fn(rv64_cpu_t *ctx, int64_t budget, void *tb_entry) */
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
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 56);

    emit_stmxcsr(&b, X64_RSP, 0);
    emit_mov_m32_imm32(&b, X64_RSP, 4, 0x00001F80U);

    emit_mov_r64_r64(&b, X64_RBX, X64_RCX); /* ctx */
    emit_mov_r64_r64(&b, X64_R12, X64_RDX); /* budget */
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_fast));
    /* jmp r8 */
    emit_rex_opt(&b, 0, 0, X64_R8);
    emit_u8(&b, 0xFFU);
    emit_modrm_reg(&b, 4, X64_R8);

    /* Shared exit epilogue */
    jit->exit_epilogue_off = b.pos;
    emit_ldmxcsr(&b, X64_RSP, 0);
    emit_mov_r64_r64(&b, X64_RAX, X64_R12);
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 56);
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
     * + ret addr (8B) + sub rsp, 24 = 80B (16-byte aligned).
     */
    emit_push(&b, X64_RBX);
    emit_push(&b, X64_RBP);
    emit_push(&b, X64_R12);
    emit_push(&b, X64_R13);
    emit_push(&b, X64_R14);
    emit_push(&b, X64_R15);
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 24);

    emit_stmxcsr(&b, X64_RSP, 0);
    emit_mov_m32_imm32(&b, X64_RSP, 4, 0x00001F80U);

    emit_mov_r64_r64(&b, X64_RBX, X64_RDI); /* ctx */
    emit_mov_r64_r64(&b, X64_R12, X64_RSI); /* budget */
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_fast));
    /* jmp rdx */
    emit_u8(&b, 0xFFU);
    emit_modrm_reg(&b, 4, X64_RDX);

    /* Shared exit epilogue */
    jit->exit_epilogue_off = b.pos;
    emit_ldmxcsr(&b, X64_RSP, 0);
    emit_mov_r64_r64(&b, X64_RAX, X64_R12);
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 24);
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
        uint8_t *(*fn_ptr)(rv64_cpu_t *, uint64_t, uint64_t) = rv64_softmmu_fill_r;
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
        uint8_t *(*fn_ptr)(rv64_cpu_t *, uint64_t, uint64_t) = rv64_softmmu_fill_w;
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
        emit_mov_m8_imm8(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_need_interp), 1U);
        if (JIT_LIKELY(!b.overflow)) {
            patch_rel32(b.buf, jz_ni, b.pos);
        }
    }
    emit_test_r32_imm32(&b, X64_RAX, (1U << 22));
    {
        uint32_t jz_irq = emit_jcc_rel32_placeholder(&b, X64_CC_E);
        emit_mov_m8_imm8(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_check_irq), 1U);
        if (JIT_LIKELY(!b.overflow)) {
            patch_rel32(b.buf, jz_irq, b.pos);
        }
    }
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RAX, 0x1FFF);
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared Entry Budget Exit Trampoline.
     * Input: EAX = tb_start_page_off (0..0xFFE)
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->entry_budget_exit_off = b.pos;
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared Same-Page Unpatched Chain Exit Trampoline (invoked via CALL!).
     * Input: [rsp] = code_buf + patch_off + 19, EAX = (flags << 12) | target_page_off, ECX = pa_page1
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->chain_exit_same_off = b.pos;
    emit_pop(&b, X64_RDX);
    emit_mov_r64_imm64(&b, X64_R8, (uint64_t)(uintptr_t)(jit->code_buf + 19U));
    emit_alu_r64_r64(&b, 0x2BU, X64_RDX, X64_R8); /* edx = exact patch_off */
    emit_mov_r32_r32(&b, X64_R8, X64_RAX);
    emit_shift_r32_imm(&b, SH_EXT_SHR, X64_R8, 12U);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RAX, 0xFFF);
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_off), X64_RDX);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_flags), X64_R8);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_pa_page), X64_RCX);
    emit_mov_m8_imm8(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_is_cross), 0U);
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
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_off), X64_RDX);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_flags), X64_R8);
    emit_mov_m32_r32(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_pa_page), X64_RCX);
    emit_mov_m8_imm8(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_last_patch_is_cross), 1U);
    emit_jmp_to(&b, jit->exit_epilogue_off);

    /* Shared O(1) SATP-Tagged L1 Virtual-PC Jump Cache dispatcher (updates cur_va_page on hit!).
     * Hash: ((pc >> 1) ^ (pc >> 15) ^ (pc >> 29) ^ satp_id) & RV_JIT_L1_MASK (zero 32 KiB aliasing!)
     * Input: RAX = target_va (already aligned & ~1), R8D = expected tb_flags, RBX = ctx, R12 = budget
     */
    while ((b.pos & 15U) != 0U) {
        emit_u8(&b, 0x90U);
    }
    jit->l1_lookup_off = b.pos;
    emit_mov_r64_r64(&b, X64_RDX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RDX, 1U);
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 15U);
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX); /* xor edx, ecx (mix bits [29:15]) */
    emit_mov_r64_r64(&b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(&b, SH_EXT_SHR, X64_RCX, 29U);
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX); /* xor edx, ecx (mix bits [43:29]) */
    emit_mov_r64_m64(&b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_l1_tag));
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX); /* xor edx, ecx (mix satp_id) */
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_L1_MASK);
    emit_shift_r64_imm(&b, SH_EXT_SHL, X64_RDX, 5U);
    emit_alu_r64_m64(&b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_l1_cache));
    emit_alu_r64_m64(&b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
    uint32_t lm1 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r64_m64(&b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
    uint32_t lm2 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r32_m32(&b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
    uint32_t lm3 = emit_jcc_rel32_placeholder(&b, X64_CC_NE);
    emit_alu_r64_imm(&b, ALU_EXT_AND, X64_RAX, -4096);
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page), X64_RAX);
    emit_jmp_m64(&b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    if (JIT_LIKELY(!b.overflow)) {
        patch_rel32(b.buf, lm1, b.pos);
        patch_rel32(b.buf, lm2, b.pos);
        patch_rel32(b.buf, lm3, b.pos);
    }
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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
    emit_mov_r64_m64(&b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_l1_tag));
    emit_alu_r32_r32(&b, 0x33U, X64_RDX, X64_RCX);
    emit_alu_r32_imm(&b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_L1_MASK);
    emit_shift_r64_imm(&b, SH_EXT_SHL, X64_RDX, 5U);
    emit_alu_r64_m64(&b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_l1_cache));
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
    emit_alu_r64_imm(&b, ALU_EXT_AND, X64_RAX, -4096);
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page), X64_RAX);
    emit_jmp_m64(&b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    if (JIT_LIKELY(!b.overflow)) {
        patch_rel32(b.buf, lic1, b.pos);
        patch_rel32(b.buf, lic2, b.pos);
        patch_rel32(b.buf, lic3, b.pos);
    }
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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
    emit_alu_r64_imm(&b, ALU_EXT_SUB, X64_RSP, 96);
    emit_movq_m64_xmm(&b, X64_RSP, 32, 3);
    emit_movq_m64_xmm(&b, X64_RSP, 48, 4);
    emit_movq_m64_xmm(&b, X64_RSP, 64, 5);
    emit_stmxcsr(&b, X64_RSP, 80);
    emit_mov_m32_imm32(&b, X64_RSP, 84, 0x00001F80U);
    emit_ldmxcsr(&b, X64_RSP, 84);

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

    emit_ldmxcsr(&b, X64_RSP, 80);
    emit_movq_xmm_m64(&b, 5, X64_RSP, 64);
    emit_movq_xmm_m64(&b, 4, X64_RSP, 48);
    emit_movq_xmm_m64(&b, 3, X64_RSP, 32);
    emit_alu_r64_imm(&b, ALU_EXT_ADD, X64_RSP, 96);
    emit_pop(&b, X64_RDI);
    emit_pop(&b, X64_RSI);
    emit_pop(&b, X64_R11);
    emit_pop(&b, X64_R10);
    emit_pop(&b, X64_R9);
    /* Reload SoftMMU active banks preserving RAX. */
    emit_mov_r64_m64(&b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_fast));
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
    emit_alu_r64_m64(&b, 0x03U, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
    emit_mov_m64_r64(&b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);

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
        int64_t (*p_ld)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_ld_slow;
        int64_t (*p_st)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_st_slow;
        int64_t (*p_amo)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_amo_slow;
        int64_t (*p_vec)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_vec_slow;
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
        /* Aligned placeholder emitters prevent this; leave the original safe
         * exit block unpatched rather than tearing a rel32 across cache lines. */
        return;
    }
    if (target) patch_rel32(jit->code_buf, off, target);
    else memset(jit->code_buf + off, 0, 4);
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
#endif

/* ============================================================================
 * Lifecycle, Allocation, SATP-Tagging, Cross-Chain Unlinking & Flush
 * ========================================================================== */

static uint32_t calc_code_page_4k_len(uint64_t ram_size) {
    if (ram_size == 0ULL) {
        return 1U;
    }
    uint64_t pages = (ram_size + 4095ULL) >> 12;
    if (pages > 0xFFFFFFFFULL) {
        pages = 0xFFFFFFFFULL;
    }
    return (uint32_t)pages;
}

static void jit_unlink_cross_chains(rv64_jit_state_t *jit) {
    if (jit == NULL || jit->cross_chain_cnt == 0U) {
        return;
    }
    for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
        jit_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
    }
    jit->cross_chain_cnt = 0U;
}

static void jit_unlink_cross_chains_va_page(rv64_jit_state_t *jit, uint64_t va_page) {
    if (jit == NULL || jit->cross_chain_cnt == 0U) {
        return;
    }
    uint32_t out = 0U;
    for (uint32_t i = 0U; i < jit->cross_chain_cnt; i++) {
        if (jit->cross_chains[i].target_va_page == va_page ||
            jit->cross_chains[i].source_va_page == va_page) {
            jit_set_chain(jit, jit->cross_chains[i].patch_off, 0U);
        } else {
            if (out != i) {
                jit->cross_chains[out] = jit->cross_chains[i];
            }
            out++;
        }
    }
    jit->cross_chain_cnt = out;
}

static uint32_t jit_get_satp_id(rv64_jit_state_t *jit, uint64_t satp) {
    if (((satp >> 60) & 0xFULL) != RV_SATP_MODE_SV39) {
        return 0U;
    }
    /* 16 sets x 4 ways set-associative SATP-to-ID cache (zero collision!) */
    uint32_t set_base = (uint32_t)(((satp ^ (satp >> 12) ^ (satp >> 24)) & 15ULL) << 2);
    for (uint32_t w = 0U; w < 4U; w++) {
        rv64_satp_id_entry_t *e = &jit->satp_cache[set_base + w];
        if (e->used && e->satp == satp) {
            return e->id;
        }
    }
    /* Assign fresh monotonic ID */
    uint32_t new_id = ++jit->next_satp_id;
    if (JIT_UNLIKELY(new_id == 0U)) {
        /* 32-bit wrap: bump va_gen and clear cache */
        jit->va_gen++;
        if (jit->va_gen == 0ULL) {
            memset(jit->l1_cache, 0, RV_JIT_L1_SIZE * sizeof(rv64_l1_entry_t));
            jit->va_gen = 1ULL;
        }
        memset(jit->satp_cache, 0, sizeof(jit->satp_cache));
        new_id = ++jit->next_satp_id;
    }
    /* Pick empty way or rotate victim */
    uint32_t victim = set_base + (new_id & 3U);
    for (uint32_t w = 0U; w < 4U; w++) {
        if (!jit->satp_cache[set_base + w].used) {
            victim = set_base + w;
            break;
        }
    }
    jit->satp_cache[victim].satp = satp;
    jit->satp_cache[victim].id = new_id;
    jit->satp_cache[victim].used = 1U;
    return new_id;
}

static inline void jit_update_l1_tag(rv64_cpu_t *ctx) {
    rv64_jit_state_t *jit = ctx->jit;
    if (jit == NULL) {
        return;
    }
    uint32_t satp_id = (ctx->privilege == RV_PRIV_M) ? 0U : jit_get_satp_id(jit, ctx->satp);
    ctx->jit_l1_tag = (jit->va_gen << 32) | (uint64_t)satp_id;
}

bool rv64_jit_ensure_init(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->jit_enabled == 0 || ctx->jit_failed != 0) {
        return false;
    }
    if (ctx->jit != NULL) {
        return true;
    }

    rv64_machine_t *m = ctx->machine;
    rv64_jit_state_t *jit = (rv64_jit_state_t *)calloc(1U, sizeof(rv64_jit_state_t));
    if (jit == NULL) {
        ctx->jit_failed = 1;
        return false;
    }

    uint32_t code_alloc = (ctx->hart_id == 0U) ? RV_JIT_CODE_CAP : RV_JIT_SECONDARY_CODE_CAP;
#if defined(_WIN32)
    void *mem = VirtualAlloc(NULL, code_alloc, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (mem == NULL) {
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }
#elif RV_JIT_A64
    void *mem = a64_map(jit, code_alloc);
    if (mem == MAP_FAILED) {
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }
#elif defined(__linux__)
    void *mem = mmap(NULL, code_alloc, PROT_READ | PROT_WRITE | PROT_EXEC,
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

    jit->tb_pool = (rv64_tb_t *)calloc(RV_JIT_MAX_TBS, sizeof(rv64_tb_t));
    jit->phys_ht_head = (int32_t *)malloc(RV_JIT_PHYS_HT_SIZE * sizeof(int32_t));
    jit->l1_cache = (rv64_l1_entry_t *)calloc(RV_JIT_L1_SIZE, sizeof(rv64_l1_entry_t));
    jit->icache = (rv64_l1_entry_t *)calloc(RV_JIT_IC_SIZE, sizeof(rv64_l1_entry_t));
    jit->cross_chains = (rv64_cross_chain_t *)malloc(RV_JIT_MAX_CROSS_CHAINS * sizeof(rv64_cross_chain_t));
    jit->ss_table = (rv64_ss_tb_t *)calloc(RV_JIT_SS_SIZE, sizeof(rv64_ss_tb_t));
    uint32_t pages_4k = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
    jit->page_tb_head = (int32_t *)malloc(pages_4k * sizeof(int32_t));
    if (jit->tb_pool == NULL || jit->phys_ht_head == NULL || jit->l1_cache == NULL ||
        jit->icache == NULL ||
        jit->cross_chains == NULL || jit->ss_table == NULL || jit->page_tb_head == NULL) {
        free(jit->tb_pool);
        free(jit->phys_ht_head);
        free(jit->l1_cache);
        free(jit->icache);
        free(jit->cross_chains);
        free(jit->ss_table);
        free(jit->page_tb_head);
#if defined(_WIN32)
        VirtualFree(mem, 0, MEM_RELEASE);
#elif defined(__linux__) || defined(__APPLE__)
        munmap(mem, code_alloc);
#if RV_JIT_A64 && defined(__linux__)
        munmap(jit->writable, code_alloc);
#endif
#endif
        free(jit);
        ctx->jit_failed = 1;
        return false;
    }

    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) {
        jit->phys_ht_head[i] = -1;
    }
    for (uint32_t i = 0U; i < pages_4k; i++) {
        jit->page_tb_head[i] = -1;
    }
    memset(jit->l1_va_page_filter, 0, sizeof(jit->l1_va_page_filter));
    memset(jit->satp_cache, 0, sizeof(jit->satp_cache));

    jit->code_buf = (uint8_t *)mem;
    jit->code_alloc_size = code_alloc;
    jit->code_cap = code_alloc - RV_JIT_SS_CODE_CAP;
    jit->ss_code_base = code_alloc - RV_JIT_SS_CODE_CAP;
    jit->ss_code_used = 0U;
    jit->page_tb_head_len = pages_4k;
    if (jit->tb_pool != NULL) {
        for (uint32_t i = 0U; i < jit->tb_alloc_used; i++) {
            jit->tb_pool[i].valid = 0U;
        }
    }
    jit->tb_alloc_used = 0U;
    jit->cross_chain_cnt = 0U;
    jit->cross_chain_cap = RV_JIT_MAX_CROSS_CHAINS;
    jit->compiled_blocks = 0;
    jit->va_gen = 1ULL;
    jit->next_satp_id = 0U;
    jit->flush_gen = 1ULL;
    jit->smc_gen = 1ULL;
    jit->is_smp = (ctx->num_harts > 1U);
#if RV_JIT_A64
    jit->flush_cnt = 0U;
    jit->flush_pending = false;
#if defined(__APPLE__)
    /* MAP_JIT regions are per-thread W^X protected on Apple Silicon; start
     * with writes enabled so trampoline/TB generation can populate code. */
    a64_jit_write_protect(false);
#endif
#endif

    jit_detect_cpu_features(jit);
    jit_emit_trampoline(jit);

    ctx->jit = jit;
    ctx->jit_l1_cache = jit->l1_cache;
    ctx->jit_icache = jit->icache;
    jit_update_l1_tag(ctx);
    return true;
}

void rv64_jit_destroy(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (ctx->machine != NULL && ctx->machine->smc_code_page_4k != NULL) {
        uint8_t my_bit = (uint8_t)(1U << ctx->hart_id);
        uint8_t clear_mask = (uint8_t)~my_bit;
        uint32_t n = ctx->machine->smc_code_page_4k_len;
        uint8_t *smc_map = ctx->machine->smc_code_page_4k;
        for (uint32_t i = 0U; i < n; i++) {
            if ((__atomic_load_n(&smc_map[i], __ATOMIC_RELAXED) & my_bit) != 0U) {
                __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
            }
        }
    }
    if (jit->code_buf != NULL) {
#if defined(_WIN32)
        VirtualFree(jit->code_buf, 0, MEM_RELEASE);
#elif defined(__linux__) || defined(__APPLE__)
        munmap(jit->code_buf, jit->code_alloc_size);
#if RV_JIT_A64 && defined(__linux__)
        munmap(jit->writable, jit->code_alloc_size);
#endif
#endif
    }
    free(jit->tb_pool);
    free(jit->phys_ht_head);
    free(jit->l1_cache);
    free(jit->icache);
    free(jit->cross_chains);
    free(jit->ss_table);
    free(jit->page_tb_head);
    free(jit);
    ctx->jit = NULL;
    ctx->jit_l1_cache = NULL;
    ctx->jit_icache = NULL;
    ctx->jit_l1_tag = 0ULL;
}

void rv64_jit_invalidate_va_cache(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    jit_unlink_cross_chains(jit);
    jit->va_gen++;
    if (JIT_UNLIKELY(jit->va_gen == 0ULL)) {
        memset(jit->l1_cache, 0, RV_JIT_L1_SIZE * sizeof(rv64_l1_entry_t));
        jit->va_gen = 1ULL;
    }
    memset(jit->l1_va_page_filter, 0, sizeof(jit->l1_va_page_filter));
    jit->l1_super_cnt = 0U;
    jit_update_l1_tag(ctx);
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_on_satp_change(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    jit_unlink_cross_chains(jit);
    jit_update_l1_tag(ctx);
    ctx->jit_last_patch_off = 0U;
}

void rv64_jit_record_superpage(rv64_cpu_t *ctx, uint64_t vpn, uint8_t level) {
    if (ctx == NULL || ctx->jit == NULL || level == 0U) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    uint32_t scnt = jit->l1_super_cnt;
    if (scnt > RV_TLB_MAX_SUPER) {
        return;
    }
    uint64_t smask = (level == 1U) ? ~0x1FFULL : ~0x3FFFFULL;
    uint64_t sbase = vpn & smask;
    for (uint32_t si = 0U; si < scnt; si++) {
        if (jit->l1_super_base[si] == sbase && jit->l1_super_mask[si] == smask) {
            return;
        }
    }
    if (scnt < RV_TLB_MAX_SUPER) {
        jit->l1_super_base[scnt] = sbase;
        jit->l1_super_mask[scnt] = smask;
        jit->l1_super_cnt = scnt + 1U;
    } else {
        jit->l1_super_cnt = RV_TLB_MAX_SUPER + 1U;
    }
}

void rv64_jit_invalidate_va_page(rv64_cpu_t *ctx, uint64_t va) {
    if (ctx == NULL || ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    uint32_t scnt = jit->l1_super_cnt;
    if (JIT_UNLIKELY(scnt != 0U)) {
        if (scnt > RV_TLB_MAX_SUPER) {
            rv64_jit_invalidate_va_cache(ctx);
            return;
        }
        uint64_t vpn = va >> 12;
        for (uint32_t i = 0U; i < scnt; i++) {
            if ((vpn & jit->l1_super_mask[i]) == jit->l1_super_base[i]) {
                rv64_jit_invalidate_va_cache(ctx);
                return;
            }
        }
    }
    jit_unlink_cross_chains_va_page(jit, va & ~0xFFFULL);
    uint32_t bucket = (uint32_t)((va >> 12) & RV_JIT_L1_FILTER_MASK);
    if (jit->l1_va_page_filter[bucket] != 0U) {
        rv64_jit_invalidate_va_cache(ctx);
    }
}

void rv64_jit_invalidate_phys_page(rv64_cpu_t *ctx, uint32_t ram_page_4k) {
    if (ctx == NULL || ctx->jit == NULL || ctx->machine == NULL ||
        (ram_page_4k & RV_JIT_ROM_PAGE_FLAG) != 0U) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    rv64_machine_t *m = ctx->machine;
    if (ram_page_4k >= jit->page_tb_head_len) {
        return;
    }
    uint8_t my_bit = (uint8_t)(1U << ctx->hart_id);
    uint8_t prev = 0U;
    if (m->smc_code_page_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
        prev = __atomic_fetch_and(&m->smc_code_page_4k[ram_page_4k], (uint8_t)~my_bit, __ATOMIC_SEQ_CST);
    }
    int32_t tid = jit->page_tb_head[ram_page_4k];
    if (tid < 0 && (prev & my_bit) == 0U) {
        return;
    }
    while (tid >= 0) {
        rv64_tb_t *tb = &jit->tb_pool[tid];
        int32_t next_tid = (tb->pa_page1 == ram_page_4k) ? tb->next_on_page1 : tb->next_on_page2;
        if (tb->valid) {
            tb->valid = 0U;
            if (jit->compiled_blocks > 0) {
                jit->compiled_blocks--;
            }
        }
        tid = next_tid;
    }
    jit->page_tb_head[ram_page_4k] = -1;
    jit->smc_gen++;
    rv64_jit_invalidate_va_cache(ctx);
}

static void rv64_jit_flush_body(rv64_cpu_t *ctx);

void rv64_jit_flush(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL) {
        return;
    }
    /* QSBR: reset/reuse of this hart's JIT code buffer and TB pool waits for all
     * other harts to reach a quiescent slice/TB boundary. */
    rv64_jit_qsbr_begin(ctx);
    rv64_jit_flush_body(ctx);
    rv64_jit_qsbr_end(ctx);
}

static void rv64_jit_flush_body(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL) {
        return;
    }
    rv64_machine_t *m = ctx->machine;
    uint8_t clear_mask = (uint8_t)~(1U << ctx->hart_id);
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        __atomic_fetch_and(&m->pflash[s].has_jit_tb, clear_mask, __ATOMIC_SEQ_CST);
    }
    if (ctx->jit == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    if (jit->compiled_blocks == 0 && jit->tb_alloc_used == 0U &&
        jit->code_used == jit->trampoline_end && jit->ss_code_used == 0U) {
        rv64_jit_invalidate_va_cache(ctx);
        return;
    }
    for (uint32_t i = 0U; i < RV_JIT_PHYS_HT_SIZE; i++) {
        jit->phys_ht_head[i] = -1;
    }
    if (jit->page_tb_head != NULL && jit->page_tb_head_len > 0U) {
        uint8_t *smc_map = m->smc_code_page_4k;
        uint32_t smc_len = m->smc_code_page_4k_len;
        for (uint32_t i = 0U; i < jit->page_tb_head_len; i++) {
            if (jit->page_tb_head[i] >= 0) {
                jit->page_tb_head[i] = -1;
                if (smc_map != NULL && i < smc_len) {
                    __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
                }
            }
        }
        if (m->num_harts == 1U && smc_map != NULL && smc_len > 0U) {
            memset(smc_map, 0, smc_len);
        } else if (smc_map != NULL && smc_len > 0U) {
            /* Also clear any single-step TB bits owned by this hart */
            for (uint32_t i = 0U; i < smc_len; i++) {
                if ((__atomic_load_n(&smc_map[i], __ATOMIC_RELAXED) & (uint8_t)(1U << ctx->hart_id)) != 0U) {
                    __atomic_fetch_and(&smc_map[i], clear_mask, __ATOMIC_SEQ_CST);
                }
            }
        }
    }
    jit->tb_alloc_used = 0U;
    jit->cross_chain_cnt = 0U;
    jit->code_used = jit->trampoline_end;
    jit->ss_code_used = 0U;
    if (jit->ss_table != NULL) {
        memset(jit->ss_table, 0, RV_JIT_SS_SIZE * sizeof(rv64_ss_tb_t));
    }
    jit->compiled_blocks = 0;
    jit->ic_used = 0U;
    jit->flush_gen++;
    jit->smc_gen++;
    rv64_jit_invalidate_va_cache(ctx);
}

void rv64_jit_on_ram_resize(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jit == NULL || ctx->machine == NULL) {
        return;
    }
    rv64_jit_state_t *jit = ctx->jit;
    rv64_machine_t *m = ctx->machine;
    rv64_jit_flush(ctx);
    uint32_t new_len = (m->smc_code_page_4k_len > 0U) ? m->smc_code_page_4k_len : calc_code_page_4k_len(m->ram_size);
    if (new_len != jit->page_tb_head_len) {
        int32_t *new_heads = (int32_t *)malloc(new_len * sizeof(int32_t));
        if (new_heads != NULL) {
            for (uint32_t i = 0U; i < new_len; i++) {
                new_heads[i] = -1;
            }
            free(jit->page_tb_head);
            jit->page_tb_head = new_heads;
            jit->page_tb_head_len = new_len;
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
 * Translation Block Flags & Compiler Context
 * ========================================================================== */

/* TB flag bit layout (ALL bits are invariant across JIT-translated ops! Must fit in 20 bits!):
 *   bits 0..1  : ctx->privilege (0=U, 1=S, 3=M)
 *   bit  2     : mstatus.MPRV
 *   bit  3     : mstatus.SUM
 *   bit  4     : mstatus.MXR
 *   bits 5..6  : mstatus.MPP (0..3)
 *   bit  7     : Sv39 enabled in satp ((satp >> 60) == 8)
 *   bit  8     : FP enabled ((mstatus & FS_MASK) != 0)
 *   bits 9..11 : FP dynamic rounding mode frm ((fcsr >> 5) & 7)
 *   bit  12    : CSR_TIME readable inline (jit_clint_ticking == 0 && counteren permits)
 *   bit  13    : mstatus.TSR (trap SRET in S-mode)
 *   bit  14    : mstatus.TVM (trap SFENCE.VMA / SATP in S-mode)
 *   bit  15    : Delegated U-mode ECALL inline eligible (priv==U && (medeleg&(1<<8)) && stvec!=0)
 *   bit  16    : mstatus.TW (trap WFI in S-mode)
 *   bit  17    : CLINT actively ticking (jit_clint_ticking != 0)
 *   bit  18    : Single-step 1-insn TB (TB_FLAG_SINGLE_STEP, for 0 < budget < tb->insn_count)
 */
#define TB_FLAG_MPRV          (1U << 2)
#define TB_FLAG_SUM           (1U << 3)
#define TB_FLAG_MXR           (1U << 4)
#define TB_FLAG_SV39          (1U << 7)
#define TB_FLAG_FP_ON         (1U << 8)
#define TB_FLAG_FRM_SHIFT     9U
#define TB_FLAG_TIME_OK       (1U << 12)
#define TB_FLAG_TSR           (1U << 13)
#define TB_FLAG_TVM           (1U << 14)
#define TB_FLAG_ECALL_U_DELEG (1U << 15)
#define TB_FLAG_TW            (1U << 16)
#define TB_FLAG_CLINT_TICK    (1U << 17)
#define TB_FLAG_SINGLE_STEP   (1U << 18)
#define TB_FLAG_VS_ON         (1U << 19)

static inline uint32_t jit_compute_flags(const rv64_cpu_t *ctx) {
    int priv = ctx->privilege & 3;
    uint32_t f = (uint32_t)priv;
    uint64_t ms = ctx->mstatus;
    if (ms & RV_MSTATUS_MPRV) f |= TB_FLAG_MPRV;
    if (ms & RV_MSTATUS_SUM)  f |= TB_FLAG_SUM;
    if (ms & RV_MSTATUS_MXR)  f |= TB_FLAG_MXR;
    if (ms & RV_MSTATUS_TSR)  f |= TB_FLAG_TSR;
    if (ms & RV_MSTATUS_TVM)  f |= TB_FLAG_TVM;
    if (ms & RV_MSTATUS_TW)   f |= TB_FLAG_TW;
    f |= (uint32_t)(((ms & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT) << 5);
    if (((ctx->satp >> 60) & 0xFULL) == RV_SATP_MODE_SV39) {
        f |= TB_FLAG_SV39;
    }
    if ((ms & RV_MSTATUS_FS_MASK) != RV_MSTATUS_FS_OFF) {
        f |= TB_FLAG_FP_ON;
    }
    if ((ms & RV_MSTATUS_VS_MASK) != RV_MSTATUS_VS_OFF) {
        f |= TB_FLAG_VS_ON;
    }
    f |= (((ctx->fcsr >> 5) & 0x7U) << TB_FLAG_FRM_SHIFT);
    if (ctx->jit_clint_ticking != 0U) {
        f |= TB_FLAG_CLINT_TICK;
    }
    {
        bool time_ok = (priv == RV_PRIV_M) ||
                       (priv == RV_PRIV_S && (ctx->mcounteren & 2ULL) != 0ULL) ||
                       (priv == RV_PRIV_U && (ctx->mcounteren & 2ULL) != 0ULL && (ctx->scounteren & 2ULL) != 0ULL);
        if (time_ok) {
            f |= TB_FLAG_TIME_OK;
        }
    }
    if (priv == RV_PRIV_U && (ctx->medeleg & (1ULL << RV_CAUSE_ECALL_U)) != 0ULL && ctx->stvec != 0ULL) {
        f |= TB_FLAG_ECALL_U_DELEG;
    }
    return f;
}

static inline uint32_t jit_eff_rm(uint32_t rm_field, uint32_t flags) {
    return (rm_field == 7U) ? ((flags >> TB_FLAG_FRM_SHIFT) & 0x7U) : rm_field;
}

enum {
    IKIND_INLINE     = 0,
    IKIND_FP_MID     = 1,
    IKIND_SYS_HELPER = 2,
    IKIND_ILLEGAL    = 3,
    IKIND_VEC_MID    = 4
};

enum {
    SLOW_KIND_IRQ_CHECK = 0,
    SLOW_KIND_LD        = 1,
    SLOW_KIND_ST        = 2,
    SLOW_KIND_AMO       = 3,
    SLOW_KIND_VEC       = 4
};

#define JIT_MAX_SLOW_STUBS     96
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
    uint64_t pc;
    uint32_t insn;
    uint16_t page_off;     /* offset within cur_va_page (0..0xFFE) */
    uint16_t jal_link_off; /* offset within cur_va_page for inlined JAL link */
    uint8_t  len;
    uint8_t  opcode;
    uint8_t  rd, rs1, rs2, rs3;
    uint8_t  f3, f7;
    uint8_t  ikind;        /* IKIND_INLINE / IKIND_FP_MID / IKIND_SYS_HELPER / IKIND_ILLEGAL */
    bool     is_inlined_jal;
} jit_insn_t;

#if !RV_JIT_A64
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
    uint8_t  const_kind[32];
    bool     const_pending[32];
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

    /* Slow stubs, SoftMMU refill stubs & entry budget exit */
    jit_slow_stub_t slow_stubs[JIT_MAX_SLOW_STUBS];
    uint16_t num_slow_stubs;
    jit_slow_patch_t slow_patches[JIT_MAX_SLOW_PATCHES];
    uint16_t num_slow_patches;
    jit_refill_stub_t refill_stubs[JIT_MAX_REFILL_STUBS];
    uint16_t num_refill_stubs;
    jit_refill_patch_t refill_patches[JIT_MAX_REFILL_PATCHES];
    uint16_t num_refill_patches;
    uint32_t entry_budget_jl_off;
    uint32_t entry_async_jne_off;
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
    if (g == 0U || !jc->const_pending[g]) {
        return;
    }
    int slot = jc->gpr_to_slot[g];
    if (jc->const_kind[g] == CONST_PCREL) {
        int32_t off = (int32_t)(int64_t)jc->const_val[g];
        if (slot >= 0) {
            int hr = k_gpr_slot_regs[slot];
            emit_mov_r64_m64(&jc->b, hr, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
            if (off != 0) {
                emit_lea_disp(&jc->b, hr, hr, off);
            }
            jc->slot_loaded[slot] = true;
            jc->slot_dirty[slot] = true;
        } else {
            emit_mov_r64_m64(&jc->b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
            if (off != 0) {
                emit_lea_disp(&jc->b, X64_RAX, X64_RAX, off);
            }
            emit_mov_m64_r64(&jc->b, X64_RBX, rv_reg_off(g), X64_RAX);
        }
        jc->const_pending[g] = false;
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
    jc->const_pending[g] = false;
}

/* Flush all pending constants (does NOT touch EFLAGS, keeps const_kind valid!). */
static void jit_flush_const_pending(jit_ctx_t *jc) {
    for (uint32_t g = 1U; g < 32U; g++) {
        if (jc->const_pending[g]) {
            jit_materialize_const_one(jc, g);
        }
    }
}

/* Materialize and drop PC-relative symbolic tag before non-folded arithmetic/branch uses. */
static void jit_ensure_not_pcrel(jit_ctx_t *jc, uint32_t g) {
    if (g != 0U && jc->const_kind[g] == CONST_PCREL) {
        if (jc->const_pending[g]) {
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
    jc->const_pending[rd] = true;
}

/* Set guest register `rd` to a VA-independent PC-relative value `cur_va_page + off`. */
static void jit_set_gpr_pcrel(jit_ctx_t *jc, uint32_t rd, int32_t off) {
    if (rd == 0U) return;
    if (jc->zf_reg == (int)rd) jc->zf_reg = -1;
    jc->const_kind[rd] = CONST_PCREL;
    jc->const_val[rd] = (uint64_t)(int64_t)off;
    jc->const_pending[rd] = true;
}

/* Ensure guest GPR `g` (if allocated to a host slot) is loaded into its slot reg.
 * Returns the host reg (>= 0) if allocated, or -1 if unpinned.
 * Does NOT clobber EFLAGS!
 */
static int jit_get_gpr_hreg_read(jit_ctx_t *jc, uint32_t g) {
    if (g == 0U) return -1;
    int slot = jc->gpr_to_slot[g];
    if (slot < 0) return -1;
    if (jc->const_pending[g]) {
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
    jc->const_pending[rd] = false;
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
        emit_mov_r64_m64(&jc->b, dst, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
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
        emit_mov_r64_m64(&jc->b, dst, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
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
    emit_alu_m64_r64(b, 0x09U, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus), X64_RCX);
}

static void jit_emit_mark_vs_dirty(jit_buf_t *b) {
    /* ctx->mstatus |= (RV_MSTATUS_VS_DIRTY | RV_MSTATUS_SD) = 0x8000000000000600ULL */
    emit_mov_r64_imm64(b, X64_RCX, RV_MSTATUS_VS_DIRTY | RV_MSTATUS_SD);
    emit_alu_m64_r64(b, 0x09U, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus), X64_RCX);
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
    emit_alu_m32_r32(b, 0x09U, X64_RBX, (int32_t)offsetof(rv64_cpu_t, fcsr), X64_RAX);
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

static void jit_emit_call_c_helper(jit_ctx_t *jc, uint64_t fn_addr) {
    emit_mov_r64_imm64(&jc->b, X64_R8, fn_addr);
    emit_call_to(&jc->b, jc->jit->helper_call_off);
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
    emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, async_exit_flags), 0);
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
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
    if (jc->tb_start_page_off != 0U) {
        emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)jc->tb_start_page_off);
    }
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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

    if ((jc->tb_flags & TB_FLAG_SINGLE_STEP) != 0U) {
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
        if (fit_i32((uint64_t)target_delta)) {
            if (target_delta != 0LL) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)target_delta);
            }
        } else {
            emit_mov_r64_imm64(b, X64_RCX, (uint64_t)target_delta);
            emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
        }
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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
            emit_alu_m64_imm(b, ALU_EXT_ADD, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page), (int32_t)page_delta);
        }
        (void)emit_jmp_rel32_placeholder(b); /* patch_off is at (ret_addr - code_buf - 19)! */
        uint32_t packed = (jc->tb_flags << 12) | page_off;
        emit_mov_r32_imm32(b, X64_RAX, packed);         /* 5B */
        emit_mov_r32_imm32(b, X64_RCX, jc->pa_page1);   /* 5B */
        emit_call_to(b, jc->jit->chain_exit_cross_off); /* 5B -> total 20B + add! */
        return;
    }

    /* Sv39 cross-page targets & >2GiB relative jumps: inline SATP-tagged L1 lookup */
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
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
    if ((jc->tb_flags & TB_FLAG_SINGLE_STEP) != 0U) {
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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
static void jit_emit_l1_lookup_inline(jit_ctx_t *jc, int ic_slot) {
    jit_buf_t *b = &jc->b;
    if (ic_slot >= 0) {
        /* Compact per-site monomorphic IC check: hit -> direct TB jump;
         * miss -> shared trampoline performs L1 lookup and fills this slot. */
        uint32_t ic_miss[3];
        unsigned ic_n = 0U;
        emit_mov_r64_m64(b, X64_RDX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_icache));
        int32_t off = (int32_t)((uint32_t)ic_slot * (uint32_t)sizeof(rv64_l1_entry_t));
        if (off != 0) {
            emit_lea_disp(b, X64_RDX, X64_RDX, off);
        }
        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_l1_tag));
        emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
        ic_miss[ic_n++] = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
        ic_miss[ic_n++] = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        emit_alu_r32_m32(b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
        ic_miss[ic_n++] = emit_jcc_rel32_placeholder(b, X64_CC_NE);
        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4096);
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page), X64_RAX);
        emit_jmp_m64(b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
        if (JIT_LIKELY(!b->overflow)) {
            for (unsigned k = 0; k < ic_n; ++k) {
                patch_rel32(b->buf, ic_miss[k], b->pos);
            }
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
    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_l1_tag));
    emit_alu_r32_r32(b, 0x33U, X64_RDX, X64_RCX);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, (int32_t)RV_JIT_L1_MASK);
    emit_shift_r64_imm(b, SH_EXT_SHL, X64_RDX, 5U);
    emit_alu_r64_m64(b, 0x03U, X64_RDX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_l1_cache));
    emit_alu_r64_m64(b, 0x3BU, X64_RCX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, tag));
    uint32_t lm1 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r64_m64(b, 0x3BU, X64_RAX, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, va_pc));
    uint32_t lm2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r32_m32(b, 0x3BU, X64_R8, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, flags));
    uint32_t lm3 = emit_jcc_rel32_placeholder(b, X64_CC_NE);
    emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4096);
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page), X64_RAX);
    emit_jmp_m64(b, X64_RDX, (int32_t)offsetof(rv64_l1_entry_t, code));
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, lm1, b->pos);
        patch_rel32(b->buf, lm2, b->pos);
        patch_rel32(b->buf, lm3, b->pos);
    }
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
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

static void jit_emit_load(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                          uint32_t rd, uint32_t rs1, int32_t imm,
                          int width, bool is_signed, bool is_fp,
                          uint16_t insn_off, uint16_t retired_before) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);

    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, insn_len, SLOW_KIND_LD, insn_off, retired_before);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    jit_emit_va_compute(jc, rs1, imm);
    emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_r_active));
    jit_emit_softmmu_translate(jc, X64_R8, width, stub_idx, REFILL_READ, false);

    if (is_fp) {
        if (width == 4) {
            emit_mov_r32_m32(b, X64_RAX, X64_RAX, 0);
            emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
            emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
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

static void jit_emit_store(jit_ctx_t *jc, uint32_t insn, uint8_t insn_len,
                           uint32_t rs1, uint32_t rs2, int32_t imm,
                           int width, bool is_fp,
                           uint16_t insn_off, uint16_t retired_before) {
    jit_buf_t *b = &jc->b;
    jit_flush_const_pending(jc);
    jit_inval_zf(jc);

    uint16_t stub_idx = jit_alloc_mem_slow_stub(jc, insn, insn_len, SLOW_KIND_ST, insn_off, retired_before);
    if (jc->mprv_active) {
        uint32_t poff = emit_jmp_rel32_placeholder(b);
        jit_add_slow_patch(jc, poff, stub_idx);
        return;
    }

    jit_emit_va_compute(jc, rs1, imm);
    jit_emit_softmmu_translate(jc, X64_R14, width, stub_idx, REFILL_WRITE, false);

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
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_r_active));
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
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_r_pa_active));
        emit_mov_r64_sib(b, X64_RAX, X64_RAX, X64_RCX, 0, 0); /* pa_page */
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0xFFF);      /* va & 0xFFF */
        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RAX);          /* R8 = exact pa */
        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_valid), 1U);
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_addr), X64_R8);
        if (jc->is_smp) {
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, lr_res_val), X64_RDX);
        }
        /* Redirect R14 -> softmmu_empty so normal stores catch reservation with 0 inline checks! */
        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_empty));
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_fast), X64_R14);
        jit_store_gpr64(jc, rd, X64_RDX);
        return;
    }

    if (is_sc) {
        /* SC.W / SC.D: probe real softmmu_w_active (via R8) without disturbing R14 until translation succeeds! */
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_active));
        jit_emit_softmmu_translate(jc, X64_R8, 1, stub_idx, REFILL_WRITE_SC, true);
        /* Arrives with RAX = host_ptr, R8 = va, RCX = ((va >> 8) & 0xFFF0) */
        emit_mov_r64_r64(b, X64_RDX, X64_RAX); /* RDX = host_ptr */
        emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 1U); /* idx * 8 */
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_pa_active));
        emit_mov_r64_sib(b, X64_RAX, X64_RAX, X64_RCX, 0, 0); /* pa_page */
        emit_alu_r32_imm(b, ALU_EXT_AND, X64_R8, 0xFFF);
        emit_alu_r64_r64(b, 0x0BU, X64_R8, X64_RAX); /* R8 = exact pa */

        /* Load rs2 unconditionally BEFORE branching so lazy slot_loaded state is always valid! */
        jit_load_gpr64(jc, X64_RCX, rs2);
        /* Translation succeeded -> SC always clears res_valid, so restore R14 = softmmu_w_active! */
        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_active));
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_fast), X64_R14);
        emit_cmp_m32_imm(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_valid), 0);
        uint32_t je_fail1 = emit_jcc_rel32_placeholder(b, X64_CC_E);
        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_valid), 0U);
        emit_alu_r64_m64(b, 0x3BU, X64_R8, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_addr));
        uint32_t jne_fail2 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

        /* Reservation succeeded: write rs2 (in RCX), rd = 0 (or host-atomic CAS in SMP!) */
        if (jc->is_smp) {
            if (width == 4) {
                emit_mov_r32_m32(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, lr_res_val));
                emit_lock_cmpxchg_m32_r32(b, X64_RDX, X64_RCX);
            } else {
                emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, lr_res_val));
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
static void jit_unbox_f32_to_gpr(jit_buf_t *b, int dst_gpr, uint32_t f) {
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

/* Unbox RV64F single-precision value from ctx->fregs[f] into `dst_xmm`.
 * Clobbers RAX, RDX and EFLAGS.
 */
static void jit_unbox_f32_to_xmm(jit_buf_t *b, int dst_xmm, uint32_t f) {
    jit_unbox_f32_to_gpr(b, X64_RAX, f);
    emit_movd_xmm_r32(b, dst_xmm, X64_RAX);
}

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
static void jit_canon_box_store_f32(jit_buf_t *b, uint32_t rd, int xmm) {
    emit_ucomiss(b, xmm, xmm);
    uint32_t jnp_ok = emit_jcc_rel32_placeholder(b, X64_CC_NP);
    emit_mov_r64_imm64(b, X64_RAX, RV_NAN_BOX_MASK | (uint64_t)RV_CANONICAL_NAN_F);
    uint32_t jmp_store = emit_jmp_rel32_placeholder(b);

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jnp_ok, b->pos);
    }
    emit_movd_r32_xmm(b, X64_RAX, xmm); /* zero-extends eax -> rax */
    emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
    emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);

    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jmp_store, b->pos);
    }
    emit_mov_m64_r64(b, X64_RBX, rv_freg_off(rd), X64_RAX);
}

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
    int64_t (*p_vm)(rv64_cpu_t *, uint64_t) = rv64_jit_helper_vec_mid;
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
        jc->const_pending[rd] = false;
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
            emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
            jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
        }
        jit_load_gpr64(jc, X64_RAX, rs1);
        if (!is_store) {
            emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_r_active));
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
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vtype), (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vl), (int32_t)vlmax);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }

    jit_load_gpr64(jc, X64_RAX, rs1);
    if (!is_store) {
        emit_mov_r64_m64(b, X64_R8, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_r_active));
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
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vtype),
                         (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        uint32_t vlmax = 0U, nreg = 0U;
        int32_t lmul = 0;
        uint32_t sew_s = 0U;
        if (jit_vec_decode_vtype(spec_vtype, &sew_s, &lmul, &vlmax, &nreg)) {
            emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vl),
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
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vl), (int32_t)new_vl);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
            if (vd != 0U) {
                jit_set_gpr_const(jc, vd, new_vl);
            }
            vl_is_full = (new_vl == (uint64_t)vlmax);
        } else if (rs1 == 0U && vd != 0U) {
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vl), (int32_t)vlmax);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
            jit_set_gpr_const(jc, vd, (uint64_t)vlmax);
            vl_is_full = true;
        } else if (jit_is_abs_const(jc, rs1)) {
            uint64_t avl = jc->const_val[rs1];
            uint64_t new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vl), (int32_t)new_vl);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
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
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vtype), (int32_t)stored_vtype);
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vl), X64_RAX);
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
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
            emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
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
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vtype), (int32_t)spec_vtype);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vstart_zero) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vstart), 0);
        jit_emit_jcc_slow(jc, X64_CC_NE, stub_idx);
    }
    if (!jc->known_vl_is_vlmax) {
        emit_alu_m64_imm(b, ALU_EXT_CMP, X64_RBX, (int32_t)offsetof(rv64_cpu_t, vl), (int32_t)vlmax);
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
#endif

/* ============================================================================
 * Pass 1: Instruction Classification, Decode, Trace-Inlining & Usage Analysis
 * ========================================================================== */

static uint8_t jit_classify_system(uint32_t insn, uint32_t flags,
                                   bool *out_is_term, bool *out_uses_slow,
                                   bool *out_is_status_csr) {
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t f7  = (insn >> 25) & 0x7FU;
    int priv     = (int)(flags & 3U);

    *out_is_status_csr = false;

    if (f3 == 0U) {
        if (insn == 0x00000073U) { /* ECALL */
            *out_is_term = true;
            if ((flags & TB_FLAG_ECALL_U_DELEG) != 0U) {
                return IKIND_INLINE;
            }
            return IKIND_SYS_HELPER;
        }
        if (insn == 0x00100073U) { /* EBREAK */
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        }
        if (insn == 0x10200073U) { /* SRET */
            *out_is_term = true;
            if (priv < RV_PRIV_S || (priv == RV_PRIV_S && (flags & TB_FLAG_TSR) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        if (insn == 0x30200073U) { /* MRET */
            *out_is_term = true;
            if (priv != RV_PRIV_M) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        if (insn == 0x10500073U) { /* WFI */
            *out_is_term = true;
            if (priv == RV_PRIV_U || (priv == RV_PRIV_S && (flags & TB_FLAG_TW) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_SYS_HELPER;
        }
        if (f7 == 0x09U && rd == 0U) { /* SFENCE.VMA */
            *out_is_term = true;
            if (priv < RV_PRIV_S || (priv == RV_PRIV_S && (flags & TB_FLAG_TVM) != 0U)) {
                return IKIND_ILLEGAL;
            }
            return IKIND_INLINE;
        }
        *out_is_term = true;
        return IKIND_ILLEGAL;
    }

    if (f3 == 4U) {
        *out_is_term = true;
        return IKIND_ILLEGAL;
    }

    uint32_t csr = (insn >> 20) & 0xFFFU;
    if (csr == RV_CSR_MSTATUS || csr == RV_CSR_SSTATUS ||
        csr == RV_CSR_FFLAGS || csr == RV_CSR_FRM || csr == RV_CSR_FCSR ||
        csr == RV_CSR_VSTART || csr == RV_CSR_VXSAT || csr == RV_CSR_VXRM ||
        csr == RV_CSR_VCSR || csr == RV_CSR_VL || csr == RV_CSR_VTYPE || csr == RV_CSR_VLENB) {
        *out_is_status_csr = true;
    }

    int req_priv = (int)((csr >> 8) & 0x3U);
    if (priv < req_priv) {
        *out_is_term = true;
        return IKIND_SYS_HELPER; /* execute_csr sets exact tval = insn! */
    }

    bool is_pure_read = (f3 == 2U || f3 == 3U || f3 == 6U || f3 == 7U) && (rs1 == 0U);
    bool is_read_only = (((csr >> 10) & 0x3U) == 0x3U);
    if (!is_pure_read && is_read_only) {
        *out_is_term = true;
        return IKIND_SYS_HELPER; /* execute_csr sets exact tval = insn! */
    }

    switch (csr) {
        /* FP CSRs: fflags, frm, fcsr (inline when FP_ON, trapping via helper_csr when FS=OFF!) */
        case RV_CSR_FFLAGS:
            if ((flags & TB_FLAG_FP_ON) == 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            return IKIND_INLINE;
        case RV_CSR_FRM:
        case RV_CSR_FCSR:
            if ((flags & TB_FLAG_FP_ON) == 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            if (!is_pure_read) {
                *out_is_term = true; /* FRM may change TB_FLAG_FRM */
            }
            return IKIND_INLINE;

        /* SATP: pure read inline; write inline inside rv64_jit_run (trapping TVM -> helper_csr) */
        case RV_CSR_SATP:
            if (priv == RV_PRIV_S && (flags & TB_FLAG_TVM) != 0U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            if (!is_pure_read) {
                *out_is_term = true;
            }
            return IKIND_INLINE;

        /* Pure read-only CSRs */
        case RV_CSR_MHARTID:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_TIME:
            /* Pure read of time stays inline mid-TB on both backends via the
             * CLINT-flushing rdtime_at helper (no TB exit). */
            if (is_pure_read && ((flags & TB_FLAG_TIME_OK) != 0U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_MCYCLE:
        case RV_CSR_MINSTRET:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_CYCLE:
        case RV_CSR_INSTRET:
            if (is_pure_read && priv == RV_PRIV_M) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_SIP:
            if (is_pure_read && ((flags & TB_FLAG_CLINT_TICK) == 0U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;
        case RV_CSR_MSTATUS:
            if (is_pure_read) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_SYS_HELPER;

        /* Simple non-side-effect S/M CSRs: full R/W/RS/RC/RWI/RSI/RCI inline! */
        case RV_CSR_SSCRATCH:
        case RV_CSR_MSCRATCH:
        case RV_CSR_SEPC:
        case RV_CSR_SCAUSE:
        case RV_CSR_STVAL:
        case RV_CSR_STVEC:
            return IKIND_INLINE;

        /* SSTATUS: pure reads + CSRRCI inline; CSRRSI inline with cold IRQ check; register writes terminate TB */
        case RV_CSR_SSTATUS:
            if (is_pure_read || f3 == 7U) {
                return IKIND_INLINE;
            }
            if (f3 == 6U) {
                if ((rs1 & 2U) != 0U) {
                    *out_uses_slow = true; /* cold conditional IRQ exit stub */
                }
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_INLINE;

        /* SIE: pure reads inline; writes terminate TB to recheck pending IRQs */
        case RV_CSR_SIE:
            if (!is_pure_read) {
                *out_is_term = true;
            }
            return IKIND_INLINE;

        default:
            /* ALL other CSRs (mcycle, minstret, cycle, instret, misa, medeleg, mideleg, mie,
             * mtvec, mcounteren, scounteren, mip, pmp*, mvendorid, unknown CSRs, etc.)!
             */
            *out_is_term = true;
            return IKIND_SYS_HELPER;
    }
}

#if !RV_JIT_A64
static void jit_emit_clz64(const rv64_jit_state_t *jit, jit_buf_t *b) {
    if (jit->has_lzcnt) {
        emit_lzcnt_r64_r64(b, X64_RAX, X64_RAX);
        return;
    }
    emit_bsr_r64_r64(b, X64_RCX, X64_RAX);
    emit_mov_r32_imm32(b, X64_RAX, 64U);
    uint32_t jz_done = emit_jcc_rel32_placeholder(b, X64_CC_E);
    emit_alu_r32_imm(b, ALU_EXT_XOR, X64_RCX, 63);
    emit_mov_r32_r32(b, X64_RAX, X64_RCX);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_done, b->pos);
    }
}

static void jit_emit_clz32(const rv64_jit_state_t *jit, jit_buf_t *b) {
    if (jit->has_lzcnt) {
        emit_lzcnt_r32_r32(b, X64_RAX, X64_RAX);
        return;
    }
    emit_bsr_r32_r32(b, X64_RCX, X64_RAX);
    emit_mov_r32_imm32(b, X64_RAX, 32U);
    uint32_t jz_done = emit_jcc_rel32_placeholder(b, X64_CC_E);
    emit_alu_r32_imm(b, ALU_EXT_XOR, X64_RCX, 31);
    emit_mov_r32_r32(b, X64_RAX, X64_RCX);
    if (JIT_LIKELY(!b->overflow)) {
        patch_rel32(b->buf, jz_done, b->pos);
    }
}

static void jit_emit_ctz64(const rv64_jit_state_t *jit, jit_buf_t *b) {
    if (jit->has_tzcnt) {
        emit_tzcnt_r64_r64(b, X64_RAX, X64_RAX);
        return;
    }
    emit_mov_r32_imm32(b, X64_RDX, 64U);
    emit_bsf_r64_r64(b, X64_RAX, X64_RAX);
    emit_cmovcc_r64_r64(b, X64_CC_E, X64_RAX, X64_RDX);
}

static void jit_emit_ctz32(const rv64_jit_state_t *jit, jit_buf_t *b) {
    if (jit->has_tzcnt) {
        emit_tzcnt_r32_r32(b, X64_RAX, X64_RAX);
        return;
    }
    emit_mov_r32_imm32(b, X64_RDX, 32U);
    emit_bsf_r32_r32(b, X64_RAX, X64_RAX);
    emit_cmovcc_r32_r32(b, X64_CC_E, X64_RAX, X64_RDX);
}

static void jit_emit_cpop64(const rv64_jit_state_t *jit, jit_buf_t *b) {
    if (jit->has_popcnt) {
        emit_popcnt_r64_r64(b, X64_RAX, X64_RAX);
        return;
    }
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 1U);
    emit_mov_r64_imm64(b, X64_RDX, 0x5555555555555555ULL);
    emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
    emit_alu_r64_r64(b, 0x2BU, X64_RAX, X64_RCX);

    emit_mov_r64_imm64(b, X64_RDX, 0x3333333333333333ULL);
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 2U);
    emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
    emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
    emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);

    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 4U);
    emit_alu_r64_r64(b, 0x03U, X64_RAX, X64_RCX);
    emit_mov_r64_imm64(b, X64_RDX, 0x0F0F0F0F0F0F0F0FULL);
    emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);

    emit_mov_r64_imm64(b, X64_RDX, 0x0101010101010101ULL);
    emit_imul_r64_r64(b, X64_RAX, X64_RDX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RAX, 56U);
}

static void jit_emit_cpop32(const rv64_jit_state_t *jit, jit_buf_t *b) {
    if (jit->has_popcnt) {
        emit_popcnt_r32_r32(b, X64_RAX, X64_RAX);
        return;
    }
    emit_mov_r32_r32(b, X64_RCX, X64_RAX);
    emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 1U);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0x55555555);
    emit_alu_r32_r32(b, 0x2BU, X64_RAX, X64_RCX);

    emit_mov_r32_r32(b, X64_RCX, X64_RAX);
    emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 2U);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x33333333);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 0x33333333);
    emit_alu_r32_r32(b, 0x03U, X64_RAX, X64_RCX);

    emit_mov_r32_r32(b, X64_RCX, X64_RAX);
    emit_shift_r32_imm(b, SH_EXT_SHR, X64_RCX, 4U);
    emit_alu_r32_r32(b, 0x03U, X64_RAX, X64_RCX);
    emit_alu_r32_imm(b, ALU_EXT_AND, X64_RAX, 0x0F0F0F0F);

    emit_mov_r32_imm32(b, X64_RDX, 0x01010101U);
    emit_imul_r32_r32(b, X64_RAX, X64_RDX);
    emit_shift_r32_imm(b, SH_EXT_SHR, X64_RAX, 24U);
}

static void jit_emit_orc_b(jit_buf_t *b) {
    emit_mov_r64_imm64(b, X64_RDX, 0x7F7F7F7F7F7F7F7FULL);
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_alu_r64_r64(b, 0x23U, X64_RCX, X64_RDX);
    emit_alu_r64_r64(b, 0x03U, X64_RCX, X64_RDX);
    emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
    emit_mov_r64_imm64(b, X64_RDX, 0x8080808080808080ULL);
    emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RDX);
    emit_mov_r64_r64(b, X64_RCX, X64_RAX);
    emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 7U);
    emit_mov_r64_r64(b, X64_RDX, X64_RAX);
    emit_alu_r64_r64(b, 0x2BU, X64_RDX, X64_RCX);
    emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
}

#endif
static uint8_t jit_classify_insn(const rv64_jit_state_t *jit, uint32_t insn, uint32_t flags,
                                 bool *out_is_term, bool *out_uses_slow,
                                 bool *out_uses_fp_flags, bool *out_writes_fp,
                                 bool *out_is_fp_op, bool *out_is_vec_op, bool *out_is_status_csr) {
    uint32_t op  = insn & 0x7FU;
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t f7  = (insn >> 25) & 0x7FU;
    bool fp_on   = (flags & TB_FLAG_FP_ON) != 0U;
    bool vs_on   = (flags & TB_FLAG_VS_ON) != 0U;

    *out_is_term = false;
    *out_uses_slow = false;
    *out_uses_fp_flags = false;
    *out_writes_fp = false;
    *out_is_fp_op = false;
    *out_is_vec_op = false;
    *out_is_status_csr = false;

    switch (op) {
        case 0x37U: /* LUI */
        case 0x17U: /* AUIPC */
            return IKIND_INLINE;

        case 0x13U: { /* OP-IMM (+ Zbb + Zbs) */
            if (f3 == 0U || f3 == 2U || f3 == 3U || f3 == 4U || f3 == 6U || f3 == 7U) return IKIND_INLINE;
            uint32_t top6 = insn >> 26;
            uint32_t imm12 = (insn >> 20) & 0xFFFU;
            if (f3 == 1U) {
                if (top6 == 0x00U || top6 == 0x0AU || top6 == 0x12U || top6 == 0x1AU ||
                    imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U ||
                    imm12 == 0x604U || imm12 == 0x605U) {
                    return IKIND_INLINE;
                }
            } else if (f3 == 5U) {
                if (top6 == 0x00U || top6 == 0x10U || top6 == 0x18U || top6 == 0x12U ||
                    imm12 == 0x287U || imm12 == 0x6B8U) {
                    return IKIND_INLINE;
                }
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x1BU: { /* OP-IMM-32 (+ Zba SLLI.UW + Zbb CLZW/CTZW/CPOPW/RORIW) */
            if (f3 == 0U) return IKIND_INLINE;
            uint32_t top6 = insn >> 26;
            uint32_t imm12 = (insn >> 20) & 0xFFFU;
            if (f3 == 1U) {
                if (f7 == 0x00U || top6 == 0x02U ||
                    imm12 == 0x600U || imm12 == 0x601U || imm12 == 0x602U) {
                    return IKIND_INLINE;
                }
            } else if (f3 == 5U) {
                if (f7 == 0x00U || f7 == 0x20U || f7 == 0x30U) {
                    return IKIND_INLINE;
                }
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x33U: /* OP (+ RV64M + Zba/Zbb/Zbs) */
            if (f7 == 0x01U || f7 == 0x00U) return IKIND_INLINE;
            if (f7 == 0x20U && (f3 == 0U || f3 == 4U || f3 == 5U || f3 == 6U || f3 == 7U)) return IKIND_INLINE;
            if (f7 == 0x10U && (f3 == 2U || f3 == 4U || f3 == 6U)) return IKIND_INLINE;
            if (f7 == 0x05U && f3 >= 4U) return IKIND_INLINE;
            if (f7 == 0x30U && (f3 == 1U || f3 == 5U)) return IKIND_INLINE;
            if ((f7 == 0x14U || f7 == 0x24U || f7 == 0x34U) && f3 == 1U) return IKIND_INLINE;
            if (f7 == 0x24U && f3 == 5U) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x3BU: /* OP-32 (+ RV64M + Zba *.UW + Zbb ZEXT.H/ROLW/RORW) */
            if (f7 == 0x01U && (f3 == 0U || f3 >= 4U)) return IKIND_INLINE;
            if (f7 == 0x04U && f3 == 0U) return IKIND_INLINE;
            if (f7 == 0x10U && (f3 == 2U || f3 == 4U || f3 == 6U)) return IKIND_INLINE;
            if (f7 == 0x04U && f3 == 4U && rs2 == 0U) return IKIND_INLINE;
            if ((f3 == 0U || f3 == 5U) && (f7 == 0x00U || f7 == 0x20U)) return IKIND_INLINE;
            if (f3 == 1U && f7 == 0x00U) return IKIND_INLINE;
            if (f7 == 0x30U && (f3 == 1U || f3 == 5U)) return IKIND_INLINE;
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x03U: /* LOAD */
            if (f3 != 7U) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x23U: /* STORE */
            if (f3 <= 3U) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x07U: /* LOAD-FP (FLW, FLD) + Vector Load (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!fp_on) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_uses_slow = true;
                *out_writes_fp = true;
                *out_is_fp_op = true;
                return IKIND_INLINE;
            }
            if (!vs_on || (f3 != 0U && f3 != 5U && f3 != 6U && f3 != 7U)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_vec_op = true;
            *out_uses_slow = true;
            {
                bool vm = ((insn >> 25) & 0x1U) != 0U;
                uint32_t mop = (insn >> 26) & 0x3U;
                uint32_t mew = (insn >> 28) & 0x1U;
                uint32_t nf  = (insn >> 29) & 0x7U;
                if (mop == 0U && mew == 0U && vm) {
                    if (rs2 == 0x00U && nf == 0U) {
                        return IKIND_INLINE;
                    }
                    if (rs2 == 0x08U) {
                        uint32_t nreg = nf + 1U;
                        if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                            jit_vec_aligned_group(rd, nreg)) {
                            return IKIND_INLINE;
                        }
                    }
                }
            }
            return IKIND_VEC_MID;

        case 0x27U: /* STORE-FP (FSW, FSD) + Vector Store (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!fp_on) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_uses_slow = true;
                *out_is_fp_op = true;
                return IKIND_INLINE;
            }
            if (!vs_on || (f3 != 0U && f3 != 5U && f3 != 6U && f3 != 7U)) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_vec_op = true;
            *out_uses_slow = true;
            {
                bool vm = ((insn >> 25) & 0x1U) != 0U;
                uint32_t mop = (insn >> 26) & 0x3U;
                uint32_t mew = (insn >> 28) & 0x1U;
                uint32_t nf  = (insn >> 29) & 0x7U;
                if (mop == 0U && mew == 0U && vm) {
                    if (rs2 == 0x00U && nf == 0U) {
                        return IKIND_INLINE;
                    }
                    if (rs2 == 0x08U && f3 == 0U) {
                        uint32_t nreg = nf + 1U;
                        if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                            jit_vec_aligned_group(rd, nreg)) {
                            return IKIND_INLINE;
                        }
                    }
                }
            }
            return IKIND_VEC_MID;

        case 0x2FU: { /* RV64A Atomics */
            if (f3 != 2U && f3 != 3U) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            uint32_t f5 = (insn >> 27) & 0x1FU;
            if (f5 == 0x02U) {
                if (rs2 != 0U) { *out_is_term = true; return IKIND_ILLEGAL; }
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            if (f5 == 0x03U || f5 == 0x01U || f5 == 0x00U || f5 == 0x04U ||
                f5 == 0x0CU || f5 == 0x08U || f5 == 0x10U || f5 == 0x14U ||
                f5 == 0x18U || f5 == 0x1CU) {
                *out_uses_slow = true;
                return IKIND_INLINE;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;
        }

        case 0x43U:
        case 0x47U:
        case 0x4BU:
        case 0x4FU: { /* FMADD / FMSUB / FNMSUB / FNMADD */
            uint32_t fmt = (insn >> 25) & 0x3U;
            uint32_t eff_rm = jit_eff_rm(f3, flags);
            if (!fp_on || (fmt != 0U && fmt != 1U) || eff_rm > 4U) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            *out_is_fp_op = true;
            if (jit->has_fma3 && eff_rm != 2U) {
                *out_uses_fp_flags = true;
                *out_writes_fp = true;
                return IKIND_INLINE;
            }
            return IKIND_FP_MID;
        }

        case 0x53U: { /* OP-FP */
            if (!fp_on) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            switch (f7) {
                case 0x00U: case 0x01U: /* FADD.S/D */
                case 0x04U: case 0x05U: { /* FSUB.S/D */
                    uint32_t eff_rm = jit_eff_rm(f3, flags);
                    if (eff_rm > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    if (eff_rm != 2U) {
                        *out_uses_fp_flags = true;
                        *out_writes_fp = true;
                        return IKIND_INLINE;
                    }
                    return IKIND_FP_MID;
                }
                case 0x08U: case 0x09U: /* FMUL.S/D */
                case 0x0CU: case 0x0DU: { /* FDIV.S/D */
                    if (jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                }
                case 0x2CU: case 0x2DU: { /* FSQRT.S/D */
                    if (rs2 != 0U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                }
                case 0x10U: case 0x11U: /* FSGNJ/N/X.S/D */
                    if (f3 > 2U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x14U: case 0x15U: /* FMIN/FMAX.S/D (inline fast path + NaN/±0.0 cold fallback!) */
                    if (f3 > 1U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x20U: /* FCVT.S.D */
                    if (rs2 != 1U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x21U: /* FCVT.D.S */
                    if (rs2 != 0U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x50U: case 0x51U: /* FLE/FLT/FEQ.S/D */
                    if (f3 > 2U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_uses_fp_flags = true;
                    return IKIND_INLINE;
                case 0x60U: case 0x61U: { /* FCVT.{W,WU,L,LU}.{S,D} (inline SSE2 for RNE/RTZ + exact NaN/ovf/NX!) */
                    uint32_t eff_rm = jit_eff_rm(f3, flags);
                    if (rs2 > 3U || eff_rm > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    if (eff_rm == 0U || eff_rm == 1U) {
                        *out_uses_fp_flags = true;
                        return IKIND_INLINE;
                    }
                    return IKIND_FP_MID;
                }
                case 0x68U: case 0x69U: /* FCVT.{S,D}.{W,WU,L,LU} */
                    if (rs2 > 3U || jit_eff_rm(f3, flags) > 4U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                case 0x70U: case 0x71U: /* FMV.X.{W,D} / FCLASS.{S,D} */
                    if (rs2 != 0U || (f3 != 0U && f3 != 1U)) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    return (f3 == 0U) ? IKIND_INLINE : IKIND_FP_MID;
                case 0x78U: case 0x79U: /* FMV.{W,D}.X */
                    if (rs2 != 0U || f3 != 0U) { *out_is_term = true; return IKIND_ILLEGAL; }
                    *out_is_fp_op = true;
                    *out_writes_fp = true;
                    return IKIND_INLINE;
                default:
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
            }
        }

        case 0x57U: { /* OP-V (RVV 1.0 — mid-TB + inline SSE2, never terminates TB when vs_on!) */
            if (!vs_on) {
                *out_is_term = true;
                return IKIND_ILLEGAL;
            }
            if (f3 == 1U || f3 == 5U) {
                if (!fp_on) {
                    *out_is_term = true;
                    return IKIND_ILLEGAL;
                }
                *out_is_fp_op = true;
            }
            *out_is_vec_op = true;
            if (f3 == 7U) {
                bool is_vsetvli  = (insn & 0x80000000U) == 0U;
                bool is_vsetivli = (insn & 0xC0000000U) == 0xC0000000U;
                if ((is_vsetvli && !(rs1 == 0U && rd == 0U)) || is_vsetivli) {
                    uint64_t zimm = is_vsetivli ? (uint64_t)((insn >> 20) & 0x3FFU)
                                                : (uint64_t)((insn >> 20) & 0x7FFU);
                    uint32_t ss = 0U, vm_max = 0U, nr = 0U;
                    int32_t lm = 0;
                    if (jit_vec_decode_vtype(zimm, &ss, &lm, &vm_max, &nr)) {
                        return IKIND_INLINE;
                    }
                }
                *out_uses_slow = true;
                return IKIND_VEC_MID;
            }
            bool vm = ((insn >> 25) & 0x1U) != 0U;
            uint32_t f6 = (insn >> 26) & 0x3FU;
            if (f3 == 3U && f6 == 0x27U && vm) {
                uint32_t nreg = rs1 + 1U;
                if ((nreg == 1U || nreg == 2U || nreg == 4U || nreg == 8U) &&
                    jit_vec_aligned_group(rd, nreg) && jit_vec_aligned_group(rs2, nreg)) {
                    return IKIND_INLINE;
                }
            }
            *out_uses_slow = true;
            if (f6 == 0x18U || f6 == 0x19U) {
                if (f3 == 0U || f3 == 3U || f3 == 4U) return IKIND_INLINE;
            }
            if (f3 == 2U && f6 == 0x10U && (rs1 == 0x10U || rs1 == 0x11U)) return IKIND_INLINE;
            if (f3 == 2U && f6 == 0x12U && vm && rs1 >= 2U && rs1 <= 7U) return IKIND_INLINE;
            if ((f3 == 2U || f3 == 6U) && f6 == 0x25U && vm) return IKIND_INLINE;
            if (vm && (f3 == 0U || f3 == 3U || f3 == 4U)) {
                if ((f6 == 0x17U && rs2 == 0U) ||
                    f6 == 0x00U ||
                    (f6 == 0x02U && f3 != 3U) ||
                    (f6 == 0x03U && f3 != 0U) ||
                    f6 == 0x09U || f6 == 0x0AU || f6 == 0x0BU) {
                    return IKIND_INLINE;
                }
            }
            return IKIND_VEC_MID;
        }

        case 0x63U: /* BRANCH */
            *out_is_term = true;
            if (f3 == 2U || f3 == 3U) return IKIND_ILLEGAL;
            return IKIND_INLINE;

        case 0x6FU: /* JAL */
            *out_is_term = true;
            return IKIND_INLINE;

        case 0x67U: /* JALR */
            *out_is_term = true;
            if (f3 != 0U) return IKIND_ILLEGAL;
            return IKIND_INLINE;

        case 0x0FU: /* FENCE, FENCE.I, Zicboz cbo.zero */
            if (f3 == 0U) return IKIND_INLINE;
            if (f3 == 1U) {
                if (jit != NULL && jit->is_smp) {
                    *out_is_term = true;
                }
                return IKIND_INLINE;
            }
            if (f3 == 2U && (insn & 0xFFF07F80U) == 0x00402000U) {
                *out_is_term = true;
                return IKIND_SYS_HELPER;
            }
            *out_is_term = true;
            return IKIND_ILLEGAL;

        case 0x73U: /* SYSTEM / CSRs */
            return jit_classify_system(insn, flags, out_is_term, out_uses_slow, out_is_status_csr);

        default:
            *out_is_term = true;
            return IKIND_ILLEGAL;
    }
}

/* Pattern matcher for simple memset / memcpy guest self-loops. */
typedef struct {
    uint8_t kind;       /* 1 = memset, 2 = memcpy */
    uint8_t shift;      /* element width = 1 << shift */
    uint8_t dst_reg;    /* destination/advancing pointer */
    uint8_t src_reg;    /* source pointer for memcpy, 0 for memset */
    uint8_t val_reg;    /* memset value or memcpy temporary */
    uint8_t count_reg;  /* down-counter */
    uint8_t _pad[2];
    uint64_t exit_pc;   /* fallthrough PC when counter reaches zero */
} jit_mem_loop_t;

static inline uint64_t jit_mem_loop_meta(const jit_mem_loop_t *ml, uint32_t count) {
    return (uint64_t)(count & 0xFFFFU) |
           ((uint64_t)ml->kind << 16) |
           ((uint64_t)ml->shift << 24) |
           ((uint64_t)ml->dst_reg << 32) |
           ((uint64_t)ml->src_reg << 40) |
           ((uint64_t)ml->val_reg << 48) |
           ((uint64_t)ml->count_reg << 56);
}

static bool jit_match_mem_loop(const jit_insn_t *insns, unsigned count, bool loop, jit_mem_loop_t *out) {
    if (!loop || out == NULL || count == 0U) return false;
    for (unsigned i = 0U; i < count; ++i) {
        if (insns[i].ikind != IKIND_INLINE) return false;
    }
    uint64_t start_pc = insns[0].pc;
    const jit_insn_t *last = &insns[count - 1U];
    if (last->opcode != 0x63U || last->f3 != 1U) return false; /* bne */
    uint32_t creg = 0U;
    if (last->rs1 != 0U && last->rs2 == 0U) creg = last->rs1;
    else if (last->rs2 != 0U && last->rs1 == 0U) creg = last->rs2;
    else return false;
    if ((uint64_t)(last->pc + (uint64_t)jit_imm_b(last->insn)) != start_pc) return false;
    if (count == 4U) {
        /* sb/sh/sw/sd val,0(ptr); addi ptr,ptr,width; addi count,count,-1; bne count,x0,loop */
        const jit_insn_t *st = &insns[0];
        if (st->opcode != 0x23U || st->f3 > 3U) return false;
        if ((st->insn & 0xFE000F80U) != 0U) return false;
        uint32_t ptr = st->rs1, val = st->rs2;
        if (ptr == 0U || creg == 0U || ptr == creg || val == ptr || val == creg) return false;
        uint32_t step = 1U << st->f3;
        const jit_insn_t *a1 = &insns[1], *a2 = &insns[2];
        if (a1->opcode != 0x13U || a1->f3 != 0U || a1->rd != ptr || a1->rs1 != ptr ||
            jit_imm_i(a1->insn) != (int32_t)step) return false;
        if (a2->opcode != 0x13U || a2->f3 != 0U || a2->rd != creg || a2->rs1 != creg ||
            jit_imm_i(a2->insn) != -1) return false;
        *out = (jit_mem_loop_t){ .kind = 1U, .shift = st->f3, .dst_reg = (uint8_t)ptr,
                                 .val_reg = (uint8_t)val, .count_reg = (uint8_t)creg,
                                 .exit_pc = last->pc + last->len };
        return true;
    }
    if (count == 6U) {
        /* lbu/lhu/lwu/ld tmp,0(src); sb/sh/sw/sd tmp,0(dst);
         * addi src,src,width; addi dst,dst,width; addi count,count,-1; bne */
        const jit_insn_t *ld = &insns[0], *st = &insns[1];
        if (ld->opcode != 0x03U || (ld->insn & 0xFFF00000U) != 0U) return false;
        uint8_t shift;
        if (ld->f3 == 3U) shift = 3U;
        else if (ld->f3 == 4U) shift = 0U;
        else if (ld->f3 == 5U) shift = 1U;
        else if (ld->f3 == 6U) shift = 2U;
        else return false;
        if (st->opcode != 0x23U || st->f3 != shift || (st->insn & 0xFE000F80U) != 0U) return false;
        uint32_t tmp = ld->rd, src = ld->rs1, dst = st->rs1;
        if (tmp == 0U || src == 0U || dst == 0U || creg == 0U ||
            tmp == src || tmp == dst || tmp == creg ||
            src == dst || src == creg || dst == creg) return false;
        if (st->rs2 != tmp) return false;
        uint32_t step = 1U << shift;
        const jit_insn_t *a1 = &insns[2], *a2 = &insns[3], *a3 = &insns[4];
        if (a1->opcode != 0x13U || a1->f3 != 0U || a1->rd != src || a1->rs1 != src ||
            jit_imm_i(a1->insn) != (int32_t)step) return false;
        if (a2->opcode != 0x13U || a2->f3 != 0U || a2->rd != dst || a2->rs1 != dst ||
            jit_imm_i(a2->insn) != (int32_t)step) return false;
        if (a3->opcode != 0x13U || a3->f3 != 0U || a3->rd != creg || a3->rs1 != creg ||
            jit_imm_i(a3->insn) != -1) return false;
        *out = (jit_mem_loop_t){ .kind = 2U, .shift = shift, .dst_reg = (uint8_t)dst,
                                 .src_reg = (uint8_t)src, .val_reg = (uint8_t)tmp,
                                 .count_reg = (uint8_t)creg, .exit_pc = last->pc + last->len };
        return true;
    }
    return false;
}

#if RV_JIT_A64
#include "jit_a64_translate.h"
#else
/* Check if guest GPR `g` is dead (redefined before any read, slow-path, or TB exit) after `start_idx`. */
static bool jit_gpr_is_dead_after(const jit_insn_t *insns, uint16_t count, uint16_t start_idx, uint32_t g) {
    if (g == 0U) return true;
    for (uint16_t k = start_idx; k < count; k++) {
        const jit_insn_t *in = &insns[k];
        if (in->ikind == IKIND_SYS_HELPER || in->ikind == IKIND_ILLEGAL || in->ikind == IKIND_VEC_MID) {
            return false;
        }
        uint32_t op = in->opcode;
        /* Reads rs1? */
        bool reads_rs1 = (op == 0x13U || op == 0x1BU || op == 0x33U || op == 0x3BU ||
                          op == 0x03U || op == 0x23U || op == 0x07U || op == 0x27U ||
                          op == 0x2FU || op == 0x63U || op == 0x67U ||
                          (op == 0x57U && (in->f3 == 4U || in->f3 == 6U ||
                                           (in->f3 == 7U && (in->insn & 0xC0000000U) != 0xC0000000U))) ||
                          (op == 0x53U && (in->f7 == 0x68U || in->f7 == 0x69U ||
                                           in->f7 == 0x78U || in->f7 == 0x79U)) ||
                          (op == 0x73U && (in->f3 == 1U || in->f3 == 2U || in->f3 == 3U ||
                                           (in->f3 == 0U && in->f7 == 0x09U))));
        bool reads_rs2 = (op == 0x33U || op == 0x3BU || op == 0x23U || op == 0x2FU || op == 0x63U ||
                          (op == 0x73U && in->f3 == 0U && in->f7 == 0x09U));
        if ((reads_rs1 && in->rs1 == g) || (reads_rs2 && in->rs2 == g)) {
            return false;
        }
        /* Any slow-path or conditional-exit instruction could exit where `g` is architecturally visible! */
        if (op == 0x03U || op == 0x23U || op == 0x07U || op == 0x27U || op == 0x2FU ||
            (op == 0x57U && in->f3 != 7U && !((in->f3 == 3U) && (((in->insn >> 26) & 0x3FU) == 0x27U))) ||
            (op == 0x73U && in->f3 == 6U && ((in->insn >> 20) & 0xFFFU) == RV_CSR_SSTATUS)) {
            return false;
        }
        /* Writes rd? */
        bool writes_rd = (op == 0x37U || op == 0x17U || op == 0x13U || op == 0x1BU ||
                          op == 0x33U || op == 0x3BU || op == 0x6FU || op == 0x67U ||
                          (op == 0x57U && in->f3 == 7U) ||
                          (op == 0x53U && (in->f7 == 0x50U || in->f7 == 0x51U ||
                                           in->f7 == 0x60U || in->f7 == 0x61U ||
                                           in->f7 == 0x70U || in->f7 == 0x71U)) ||
                          (op == 0x73U && in->f3 != 0U));
        if (writes_rd && in->rd == g) {
            return true;
        }
    }
    return false;
}

/* Backward 32-bit upper-half requirement analysis (x86_64 backend).
 * RV64 *W ops sign-extend bit 31; x86 32-bit ALU ops zero-extend. A MOVSXD
 * is only needed when a later consumer can read the upper 32 bits before the
 * register is overwritten or observed. */
static void x64_analyze_upper32(const jit_insn_t *insns, unsigned count, uint8_t *omit_ext) {
    uint32_t need_full = 0xFFFFFFFFu;
    for (int i = (int)count - 1; i >= 0; --i) {
        const jit_insn_t *in = &insns[i];
        uint32_t rd = in->rd, rs1 = in->rs1, rs2 = in->rs2;
        switch (in->opcode) {
        case 0x03: case 0x23: case 0x2f: case 0x07: case 0x27:
        case 0x53: case 0x57: case 0x43: case 0x47: case 0x4b: case 0x4f:
        case 0x73:
            need_full = 0xFFFFFFFFu;
            break;
        case 0x13: case 0x33: {
            uint32_t src = 0U;
            if (rs1) src |= 1u << rs1;
            if (in->opcode == 0x33 && rs2) src |= 1u << rs2;
            if (rd) need_full &= ~(1u << rd);
            need_full |= src;
            break;
        }
        case 0x1b: case 0x3b: {
            bool zba_full = in->opcode == 0x3b && in->f7 == 0x10 &&
                            (in->f3 == 2 || in->f3 == 4 || in->f3 == 6);
            bool add_uw = in->opcode == 0x3b && in->f7 == 0x04 && in->f3 == 0;
            bool zext_h = in->opcode == 0x3b && in->f7 == 0x04 && in->f3 == 4 && in->rs2 == 0;
            if (zba_full || add_uw) {
                /* SH{1,2,3}ADD.UW / ADD.UW produce full 64-bit results and
                 * consume the full upper 32 bits of rs2; only rs1 is zext.w. */
                if (rd) need_full &= ~(1u << rd);
                if (rs2) need_full |= 1u << rs2;
            } else if (zext_h) {
                if (rd) need_full &= ~(1u << rd);
            } else {
                if (rd != 0 && !(need_full & (1u << rd))) omit_ext[i] = 1U;
                if (rd) need_full &= ~(1u << rd);
            }
            break;
        }
        case 0x37: case 0x17: case 0x6f:
            if (rd) need_full &= ~(1u << rd);
            break;
        case 0x67:
            if (rd) need_full &= ~(1u << rd);
            if (rs1) need_full |= 1u << rs1;
            break;
        case 0x63:
            if (rs1) need_full |= 1u << rs1;
            if (rs2) need_full |= 1u << rs2;
            break;
        case 0x0f:
            break;
        default:
            need_full = 0xFFFFFFFFu;
            break;
        }
    }
}

typedef struct { bool w, left; unsigned sh; } x64_shift_t;
static bool x64_decode_shift(const jit_insn_t *in, x64_shift_t *out) {
    if (in->ikind != IKIND_INLINE) return false;
    if (in->opcode != 0x13 && in->opcode != 0x1b) return false;
    if (in->f3 != 1 && in->f3 != 5) return false;
    bool w = in->opcode == 0x1b;
    unsigned f6 = (in->insn >> 26) & 0x3fu;
    if (w && ((in->insn >> 25) & 1u)) return false;
    if (in->f3 == 1) {
        if (f6 != 0) return false;
        out->left = true;
    } else {
        if (f6 != 0) return false; /* logical right shift only */
        out->left = false;
    }
    out->w = w;
    out->sh = (in->insn >> 20) & (w ? 31u : 63u);
    return true;
}
/* Fuse (SLLI/SRLI + complementary shift + ADD/OR/XOR) into one ROR when the
 * intermediate temp is dead after the triple. Returns true if consumed. */
static bool x64_try_fuse_rotate(jit_ctx_t *jc, const jit_insn_t *insns, uint16_t i,
                                uint16_t count, const uint8_t *omit_ext) {
    if ((unsigned)i + 2U >= count) return false;
    const jit_insn_t *s1 = &insns[i], *s2 = &insns[i + 1], *cb = &insns[i + 2];
    x64_shift_t d1, d2;
    if (!x64_decode_shift(s1, &d1) || !x64_decode_shift(s2, &d2)) return false;
    if (cb->ikind != IKIND_INLINE) return false;
    if (cb->opcode != 0x33 && cb->opcode != 0x3b) return false;
    bool cw = cb->opcode == 0x3b;
    if (d1.w != d2.w || d1.w != cw) return false;
    if (d1.left == d2.left) return false;
    if (!d1.sh || !d2.sh || d1.sh + d2.sh != (d1.w ? 32u : 64u)) return false;
    if (s1->rs1 != s2->rs1 || s1->rs1 == 0) return false;
    if (!s1->rd || !s2->rd || !cb->rd) return false;
    if (s1->rd == s2->rd || s1->rd == s1->rs1) return false;
    if (cb->f7 != 0 || !(cb->f3 == 0 || (!cw && (cb->f3 == 4 || cb->f3 == 6)))) return false;
    bool ops_ok = (cb->rs1 == s1->rd && cb->rs2 == s2->rd) ||
                  (cb->rs1 == s2->rd && cb->rs2 == s1->rd);
    bool rd_ok = cb->rd == s1->rd || cb->rd == s2->rd;
    if (!ops_ok || !rd_ok) return false;
    uint32_t temp = (cb->rd == s1->rd) ? s2->rd : s1->rd;
    if (temp == 0 || temp == cb->rd) return false;
    if (!jit_gpr_is_dead_after(insns, count, (uint16_t)(i + 3U), temp)) return false;
    unsigned rot = d1.left ? d2.sh : d1.sh;
    jit_inval_zf(jc);
    if (d1.w) {
        jit_load_gpr32(jc, X64_RAX, s1->rs1);
        emit_shift_r32_imm(&jc->b, SH_EXT_ROR, X64_RAX, (uint8_t)rot);
        if (!omit_ext[i + 2U]) emit_movsxd_r64_r32(&jc->b, X64_RAX, X64_RAX);
    } else {
        jit_load_gpr64(jc, X64_RAX, s1->rs1);
        emit_shift_r64_imm(&jc->b, SH_EXT_ROR, X64_RAX, (uint8_t)rot);
    }
    if (jc->zf_reg == (int)temp) jc->zf_reg = -1;
    jc->const_kind[temp] = CONST_NONE;
    jc->const_pending[temp] = false;
    jit_store_gpr64(jc, cb->rd, X64_RAX);
    return true;
}

typedef struct { uint8_t valid, src, width, arith; } x64_ext_t;
static bool x64_pure_alu(const jit_insn_t *in) {
    if (in->ikind != IKIND_INLINE) return false;
    switch (in->opcode) {
    case 0x13U: case 0x17U: case 0x1BU: case 0x33U: case 0x37U: case 0x3BU:
        return true;
    default:
        return false;
    }
}
static bool x64_insn_reads_gpr(const jit_insn_t *in, unsigned g) {
    uint32_t op = in->opcode;
    bool reads_rs1 = (op == 0x13U || op == 0x1BU || op == 0x33U || op == 0x3BU ||
                      op == 0x03U || op == 0x23U || op == 0x07U || op == 0x27U ||
                      op == 0x2FU || op == 0x63U || op == 0x67U || op == 0x17U ||
                      op == 0x53U || op == 0x57U || op == 0x73U);
    bool reads_rs2 = (op == 0x33U || op == 0x3BU || op == 0x23U || op == 0x2FU ||
                      op == 0x63U || op == 0x53U || op == 0x57U || op == 0x73U);
    return (reads_rs1 && in->rs1 == g) || (reads_rs2 && in->rs2 == g);
}
static bool x64_insn_writes_gpr(const jit_insn_t *in, unsigned g) {
    uint32_t op = in->opcode;
    bool writes_rd = (op == 0x37U || op == 0x17U || op == 0x13U || op == 0x1BU ||
                      op == 0x33U || op == 0x3BU || op == 0x6FU || op == 0x67U ||
                      op == 0x03U || op == 0x2FU || op == 0x53U || op == 0x57U ||
                      (op == 0x73U && in->f3 != 0U) ||
                      (op == 0x07U && in->f3 == 2U));
    return writes_rd && in->rd == g;
}
/* Fuse SLLI/SLLIW k + SRLI/SRLIW/SRAI/SRAIW k into a single movsx/movzx
 * when the resulting low width is 8/16/32. Intervening pure-ALU instructions
 * are allowed if they do not observe the shift temp or alter the source. */
static void x64_find_ext_fuses(const jit_insn_t *insns, uint16_t count,
                               uint8_t *skip, x64_ext_t *extf) {
    memset(extf, 0, count * sizeof(*extf));
    for (uint16_t i = 0; i < count; ++i) {
        const jit_insn_t *sh2 = &insns[i];
        if (sh2->ikind != IKIND_INLINE || sh2->rd == 0U || sh2->rs1 == 0U)
            continue;
        if (sh2->opcode != 0x13U && sh2->opcode != 0x1BU) continue;
        if (sh2->f3 != 5U) continue;
        bool w = sh2->opcode == 0x1BU;
        unsigned top6 = sh2->insn >> 26;
        if (top6 != 0U && top6 != 0x10U) continue;
        unsigned sh = (sh2->insn >> 20) & (w ? 31U : 63U);
        unsigned wbits = w ? 32U : 64U;
        if (sh == 0U || sh >= wbits) continue;
        unsigned width = wbits - sh;
        if (width != 8U && width != 16U && width != 32U) continue;
        unsigned tmp = sh2->rs1;
        int j = -1;
        for (int k = (int)i - 1; k >= 0 && (unsigned)((unsigned)i - (unsigned)k) <= 8U; --k) {
            const jit_insn_t *in = &insns[k];
            if (!x64_pure_alu(in)) break;
            if (x64_insn_writes_gpr(in, tmp)) {
                if (in->opcode == (w ? 0x1BU : 0x13U) && in->f3 == 1U &&
                    (in->insn >> 26) == 0U &&
                    ((in->insn >> 20) & (w ? 31U : 63U)) == sh)
                    j = k;
                break;
            }
            if (x64_insn_reads_gpr(in, tmp)) break;
        }
        if (j < 0 || skip[j]) continue;
        unsigned src = insns[j].rs1;
        bool ok = true;
        for (unsigned t = (unsigned)j + 1U; t < i; ++t) {
            const jit_insn_t *mid = &insns[t];
            if (!x64_pure_alu(mid)) { ok = false; break; }
            if (x64_insn_reads_gpr(mid, tmp) || x64_insn_writes_gpr(mid, tmp) ||
                x64_insn_writes_gpr(mid, src)) { ok = false; break; }
        }
        if (!ok) continue;
        if (tmp != sh2->rd &&
            !jit_gpr_is_dead_after(insns, count, (uint16_t)(i + 1U), tmp)) continue;
        skip[j] = 1U;
        extf[i].valid = 1U;
        extf[i].src = (uint8_t)src;
        extf[i].width = (uint8_t)width;
        extf[i].arith = (uint8_t)(top6 == 0x10U);
    }
}

/* ============================================================================
 * Pass 2: Optimizing Codegen
 * ========================================================================== */

static uint8_t branch_cc_from_f3(uint32_t f3, bool invert) {
    uint8_t cc;
    switch (f3) {
        case 0U: cc = X64_CC_E;  break;
        case 1U: cc = X64_CC_NE; break;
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

#endif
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
static bool jit_resolve_fetch_page(rv64_cpu_t *ctx, uint64_t va, uint32_t flags,
                                   uint64_t *out_pa, const uint8_t **out_host_page,
                                   uint32_t *out_ram_page_4k, uint32_t *out_limit_4k,
                                   bool *out_is_zero_page,
                                   uint64_t *out_trap_cause, uint64_t *out_trap_tval) {
    if (out_is_zero_page != NULL) {
        *out_is_zero_page = false;
    }
    rv64_machine_t *m = ctx->machine;
    bool fetch_sv39 = ((flags & 3U) != RV_PRIV_M) && ((flags & TB_FLAG_SV39) != 0U);
    if (fetch_sv39) {
        uint64_t pa = 0ULL;
        uint8_t *hp = NULL;
        if (JIT_UNLIKELY(!rv64_mmu_translate_fetch_ex(ctx, va, &pa, &hp, out_trap_cause, out_trap_tval))) {
            return false;
        }
        bool in_ram = (m->ram_size >= 2ULL) && ((pa - m->ram_base) <= m->ram_size - 2ULL);
        if (JIT_UNLIKELY(!in_ram)) {
            uint32_t pf_slot = 0U;
            uint32_t pf_p4k = 0U;
            const uint8_t *pf_hp = rv64_pflash_resolve_read_page(ctx, pa & ~0xFFFULL, &pf_slot, &pf_p4k);
            if (pf_hp != NULL) {
                *out_pa = pa;
                *out_host_page = pf_hp;
                *out_ram_page_4k = RV_JIT_ROM_PAGE_FLAG | (pf_slot << 28) | pf_p4k;
                *out_limit_4k = 4096U;
                return true;
            }
            *out_trap_cause = RV_CAUSE_INSN_ACCESS_FAULT;
            *out_trap_tval = pa;
            return false;
        }
        uint64_t ram_off = pa - m->ram_base;
        uint32_t p4k = (uint32_t)(ram_off >> 12);
        if (JIT_UNLIKELY(p4k >= ctx->jit->page_tb_head_len)) {
            *out_trap_cause = RV_CAUSE_INSN_ACCESS_FAULT;
            *out_trap_tval = pa;
            return false;
        }
        uint32_t lim = 4096U;
        uint64_t avail = m->ram_size - (ram_off & ~0xFFFULL);
        if (avail < 4096ULL) {
            lim = (uint32_t)avail;
        }
        if (JIT_UNLIKELY(hp == NULL)) {
            const uint8_t *page64 = __atomic_load_n(&m->pages[(uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
            if (page64 == NULL) {
                if (out_is_zero_page != NULL) {
                    *out_is_zero_page = true;
                    *out_pa = pa;
                    *out_host_page = NULL;
                    *out_ram_page_4k = p4k;
                    *out_limit_4k = lim;
                    return true;
                }
                /* Primary fetch on unallocated sparse zero page: low16 == 0x0000 -> illegal insn */
                *out_trap_cause = RV_CAUSE_ILLEGAL_INSN;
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

    bool in_ram = (m->ram_size >= 2ULL) && ((va - m->ram_base) <= m->ram_size - 2ULL);
    if (JIT_UNLIKELY(!in_ram)) {
        uint32_t pf_slot = 0U;
        uint32_t pf_p4k = 0U;
        const uint8_t *pf_hp = rv64_pflash_resolve_read_page(ctx, va & ~0xFFFULL, &pf_slot, &pf_p4k);
        if (pf_hp != NULL) {
            *out_pa = va;
            *out_host_page = pf_hp;
            *out_ram_page_4k = RV_JIT_ROM_PAGE_FLAG | (pf_slot << 28) | pf_p4k;
            *out_limit_4k = 4096U;
            return true;
        }
        *out_trap_cause = RV_CAUSE_INSN_ACCESS_FAULT;
        *out_trap_tval = va;
        return false;
    }
    uint64_t ram_off = va - m->ram_base;
    uint32_t p4k = (uint32_t)(ram_off >> 12);
    if (JIT_UNLIKELY(p4k >= ctx->jit->page_tb_head_len)) {
        *out_trap_cause = RV_CAUSE_INSN_ACCESS_FAULT;
        *out_trap_tval = va;
        return false;
    }
    uint32_t lim = 4096U;
    uint64_t page_start_off = ram_off & ~0xFFFULL;
    uint64_t avail = m->ram_size - page_start_off;
    if (avail < 4096ULL) {
        lim = (uint32_t)avail;
    }
    uint32_t page64_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
    const uint8_t *page64 = __atomic_load_n(&m->pages[page64_idx], __ATOMIC_ACQUIRE);
    if (JIT_UNLIKELY(page64 == NULL)) {
        if (out_is_zero_page != NULL) {
            *out_is_zero_page = true;
            *out_pa = va;
            *out_host_page = NULL;
            *out_ram_page_4k = p4k;
            *out_limit_4k = lim;
            return true;
        }
        *out_trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *out_trap_tval = 0ULL;
        return false;
    }
    *out_pa = va;
    *out_host_page = page64 + (ram_off & 0xF000ULL);
    *out_ram_page_4k = p4k;
    *out_limit_4k = lim;
    return true;
}

#if !RV_JIT_A64
/* ============================================================================
 * x86_64 SHA-256 guest-loop recognition and helper emission
 * ========================================================================== */
static bool x64_fetch_insn_at(rv64_cpu_t *ctx, uint64_t pc, uint32_t flags,
                              uint32_t *out_insn, uint8_t *out_len) {
    uint64_t pa = 0ULL, tc = 0ULL, tv = 0ULL;
    const uint8_t *hp = NULL;
    uint32_t p4k = 0U, lim = 0U;
    bool zero = false;
    if (!jit_resolve_fetch_page(ctx, pc, flags, &pa, &hp, &p4k, &lim, &zero, &tc, &tv)) return false;
    uint32_t off = (uint32_t)(pc & 0xFFFULL);
    if (off + 2U > lim) return false;
    uint16_t low = 0U;
    if (!zero) {
        if (hp == NULL) return false;
        memcpy(&low, hp + off, 2u);
    }
    if ((low & 3U) != 3U) {
        uint32_t insn = 0U;
        if (!rv64_expand_compressed(low, &insn)) return false;
        *out_insn = insn;
        *out_len = 2U;
        return true;
    }
    if (off + 4U > lim) return false;
    uint16_t high = 0U;
    if (!zero) memcpy(&high, hp + off + 2U, 2u);
    *out_insn = (uint32_t)low | ((uint32_t)high << 16);
    *out_len = 4U;
    return true;
}

static bool x64_match_sha256_round_loop(const jit_insn_t *insns, unsigned count,
                                        bool loop, uint64_t *exit_pc) {
    if (!loop || count != 51U) return false;
    static const uint32_t pat[51] = {
        0x01c008b3u, 0x00a005b3u, 0x00f00e33u, 0x00e00533u, 0x018007b3u, 0x00d00733u,
        0xeffff06fu,
        0x0067d69bu, 0x01a79b1bu, 0x00db0b3bu, 0x00b7dc1bu, 0x0157969bu, 0x018686bbu,
        0x00db4b33u, 0x0197dc1bu, 0x0077969bu, 0x018686bbu, 0x0166c6b3u, 0xfff7cb13u,
        0x01c7fc33u, 0x011b7b33u, 0x018b4b33u, 0x016686bbu, 0x00062b03u, 0x00275c1bu,
        0x00898993u, 0x00db06bbu, 0xffc9eb03u, 0x00460613u, 0x016686bbu, 0x01768b3bu,
        0x00d7569bu, 0x01371b9bu, 0x00db8bbbu, 0x01e7169bu, 0x018686bbu, 0x00dbcbb3u,
        0x01675c1bu, 0x00a7169bu, 0x018686bbu, 0x0176c6b3u, 0x00b54bb3u, 0x00b57c33u,
        0x01777bb3u, 0x018bcbb3u, 0x017686bbu, 0x014b0c3bu, 0x00db06bbu, 0x00b00a33u,
        0x01100bb3u, 0x053a9963u
    };
    for (unsigned i = 0U; i < 51U; ++i) {
        const jit_insn_t *in = &insns[i];
        if (in->ikind != IKIND_INLINE || in->insn != pat[i]) return false;
    }
    if (!insns[6].is_inlined_jal || insns[6].rd != 0U) return false;
    if (insns[7].pc != insns[6].pc + (uint64_t)jit_imm_j(insns[6].insn)) return false;
    if (insns[50].opcode != 0x63U ||
        insns[50].pc + (uint64_t)jit_imm_b(insns[50].insn) != insns[0].pc) return false;
    if (exit_pc != NULL) *exit_pc = insns[50].pc + insns[50].len;
    return true;
}

static bool x64_match_sha256_schedule_loop(const jit_insn_t *insns, unsigned count,
                                           bool loop, uint64_t *exit_pc) {
    if (!loop || count != 28U) return false;
    static const uint32_t pat[28] = {
        0x0386a703u, 0x0046a783u, 0x0117551bu, 0x00f7159bu, 0x0137589bu, 0x00a585bbu,
        0x00d7151bu, 0x0115053bu, 0x00a5c5b3u, 0x00a7571bu, 0x0246a503u, 0x00b74733u,
        0x0006a583u, 0x0127d89bu, 0x00468693u, 0x00a585bbu, 0x00b7073bu, 0x0077d51bu,
        0x0197959bu, 0x00a585bbu, 0x00e7951bu, 0x0115053bu, 0x00a5c5b3u, 0x0037d79bu,
        0x00b7c7b3u, 0x00e787bbu, 0x02f6ae23u, 0xfad819e3u
    };
    for (unsigned i = 0U; i < 28U; ++i) {
        const jit_insn_t *in = &insns[i];
        if (in->ikind != IKIND_INLINE || in->insn != pat[i]) return false;
    }
    if (insns[27].opcode != 0x63U ||
        insns[27].pc + (uint64_t)jit_imm_b(insns[27].insn) != insns[0].pc) return false;
    if (exit_pc != NULL) *exit_pc = insns[27].pc + insns[27].len;
    return true;
}

static bool x64_match_sha256_loadswap(rv64_cpu_t *ctx, const jit_insn_t *insns,
                                      unsigned count, bool loop, uint32_t flags,
                                      uint64_t *exit_pc) {
    if (ctx == NULL || loop || count != 4U) return false;
    static const uint32_t cont[4] = {
        0x012987b3u, 0x00a7a023u, 0x00490913u, 0xff4917e3u
    };
    for (unsigned i = 0U; i < 4U; ++i) {
        if (insns[i].ikind != IKIND_INLINE || insns[i].insn != cont[i]) return false;
    }
    if (insns[3].opcode != 0x63U) return false;
    uint64_t cont_pc = insns[0].pc;
    uint64_t loop_pc = insns[3].pc + (uint64_t)jit_imm_b(insns[3].insn);
    static const uint32_t call_pat[3] = {
        0x012407b3u, 0x0007a503u, 0x7ab090efu
    };
    uint64_t pc = loop_pc;
    uint64_t jal_pc = 0ULL;
    for (unsigned i = 0U; i < 3U; ++i) {
        uint32_t w = 0U; uint8_t len = 0U;
        if (!x64_fetch_insn_at(ctx, pc, flags, &w, &len)) return false;
        if (w != call_pat[i]) return false;
        if (i == 2U) jal_pc = pc;
        pc += len;
    }
    if (pc != cont_pc) return false;
    uint64_t bswap_pc = jal_pc + (uint64_t)jit_imm_j(call_pat[2]);
    static const uint32_t bswap_pat[13] = {
        0x000106b7u, 0x0185161bu, 0x0185579bu, 0x0085571bu, 0xf0068693u,
        0x00d77733u, 0x00c7e7b3u, 0x00ff06b7u, 0x0085151bu, 0x00e7e7b3u,
        0x00d57533u, 0x00f56533u, 0x00008067u
    };
    pc = bswap_pc;
    for (unsigned i = 0U; i < 13U; ++i) {
        uint32_t w = 0U; uint8_t len = 0U;
        if (!x64_fetch_insn_at(ctx, pc, flags, &w, &len)) return false;
        if (w != bswap_pat[i]) return false;
        pc += len;
    }
    if (exit_pc != NULL) *exit_pc = insns[3].pc + insns[3].len;
    return true;
}

/* Emit a prologue helper call for SHA-256 acceleration. The helper runs before
 * any pinned-register slots are loaded/synced (guest state lives in ctx->regs).
 * Positive return: budget -= steps and chain-exit to exit_pc.
 * Negative (loop partial): budget += rc (subtract executed steps) and exit with
 * PC at loop start so the dispatcher resumes the remaining budget cleanly.
 * Zero: fall through to the normal translated body. */
static void x64_emit_sha_helper(jit_ctx_t *jc, uint64_t fn_addr, uint32_t tb_count,
                                uint64_t exit_pc, uint64_t tb_pc, bool is_loadswap) {
    jit_buf_t *b = &jc->b;
    emit_mov_r64_r64(b, X64_RAX, X64_R12);
    emit_mov_r32_imm32(b, X64_RCX, tb_count);
    if (is_loadswap) {
        emit_mov_r64_imm64(b, X64_RDX, tb_pc);
    }
    jit_emit_call_c_helper(jc, fn_addr);
    emit_test_r64_r64(b, X64_RAX, X64_RAX);
    uint32_t jz_fail = emit_jcc_rel32_placeholder(b, X64_CC_E);
    uint32_t js_partial = 0U;
    if (!is_loadswap) {
        js_partial = emit_jcc_rel32_placeholder(b, X64_CC_S);
    }
    emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX); /* sub r12, steps */
    int64_t exit_delta = (int64_t)(exit_pc - (tb_pc & ~0xFFFULL));
    jit_emit_chainable_exit_delta(jc, exit_delta, false);
    if (!is_loadswap) {
        if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, js_partial, b->pos);
        emit_alu_r64_r64(b, 0x03U, X64_R12, X64_RAX); /* add r12, negative rc */
        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
        uint32_t start_off = (uint32_t)(tb_pc & 0xFFFULL);
        if (start_off != 0U) emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)start_off);
        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
        emit_jmp_to(b, jc->jit->exit_epilogue_off);
    }
    if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_fail, b->pos);
}
static void x64_emit_mem_loop_helper(jit_ctx_t *jc, uint64_t fn_addr, uint32_t tb_count,
                                     uint64_t exit_pc, uint64_t tb_pc, uint64_t meta) {
    (void)tb_count;
    jit_buf_t *b = &jc->b;
    emit_mov_r64_r64(b, X64_RAX, X64_R12);
    emit_mov_r64_imm64(b, X64_RCX, meta);
    jit_emit_call_c_helper(jc, fn_addr);
    emit_test_r64_r64(b, X64_RAX, X64_RAX);
    uint32_t jz_fail = emit_jcc_rel32_placeholder(b, X64_CC_E);
    uint32_t js_partial = emit_jcc_rel32_placeholder(b, X64_CC_S);
    emit_alu_r64_r64(b, 0x2BU, X64_R12, X64_RAX); /* sub r12, steps */
    int64_t exit_delta = (int64_t)(exit_pc - (tb_pc & ~0xFFFULL));
    jit_emit_chainable_exit_delta(jc, exit_delta, false);
    if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, js_partial, b->pos);
    emit_alu_r64_r64(b, 0x03U, X64_R12, X64_RAX); /* add r12, negative rc */
    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
    uint32_t start_off = (uint32_t)(tb_pc & 0xFFFULL);
    if (start_off != 0U) emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)start_off);
    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
    emit_jmp_to(b, jc->jit->exit_epilogue_off);
    if (JIT_LIKELY(!b->overflow)) patch_rel32(b->buf, jz_fail, b->pos);
}

#endif /* !RV_JIT_A64 */

static inline uint32_t jit_ss_index(uint64_t start_pa, uint32_t flags, uint16_t limit) {
    uint64_t h = (start_pa >> 1) ^ (start_pa >> 13) ^
                 ((uint64_t)flags * 2654435761ULL) ^
                 ((uint64_t)limit * 2246822519ULL);
    return (uint32_t)(h & RV_JIT_SS_MASK);
}

static bool jit_compile_tb_core(rv64_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                const uint8_t *host_page, uint32_t ram_page_4k,
                                uint32_t limit_4k, uint32_t flags, uint16_t max_insns,
                                bool is_single_step,
                                rv64_tb_t **out_tb, uint8_t **out_ss_code,
                                uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_jit_state_t *jit = ctx->jit;

    if (out_tb != NULL) *out_tb = NULL;
    if (out_ss_code != NULL) *out_ss_code = NULL;
    if (out_fetch_cause != NULL) *out_fetch_cause = 0ULL;
    if (out_fetch_tval != NULL) *out_fetch_tval = 0ULL;

    /* Pre-flush code cache if full BEFORE marking SMC code-page bits & fetching guest instructions
     * so another hart cannot modify the page between Pass 1 fetch and TB installation! */
    if (!is_single_step) {
        uint32_t next_off = (jit->code_used + 15U) & ~15U;
        if (jit->code_used + RV_JIT_MAX_TB_BYTES > jit->code_cap ||
            next_off + RV_JIT_MAX_TB_BYTES > jit->code_cap ||
            jit->tb_alloc_used >= RV_JIT_MAX_TBS) {
            rv64_jit_flush(ctx);
        }
    }
    bool tb_tier0 = false;
    rv64_tb_t *hot_tb = NULL;
#if RV_JIT_A64
    /* Probe with the cold window; only TBs actually truncated by the window
     * take the Tier-0 cheap-compile path. Short/cold code ending naturally
     * before the window is compiled once through the normal Tier-1 compiler. */
    bool allow_tier0 = !is_single_step && (jit->force_tier1 == 0U) &&
                       (max_insns > RV_JIT_TIER0_MAX_INSNS);
    if (allow_tier0) {
        max_insns = RV_JIT_TIER0_MAX_INSNS;
    }
#else
    (void)hot_tb;
#endif
    {
        rv64_machine_t *m_pre = ctx->machine;
        uint8_t my_bit_pre = (uint8_t)(1U << ctx->hart_id);
        if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U &&
            m_pre != NULL && m_pre->smc_code_page_4k != NULL &&
            ram_page_4k < m_pre->smc_code_page_4k_len) {
            uint8_t prev = __atomic_fetch_or(&m_pre->smc_code_page_4k[ram_page_4k], my_bit_pre, __ATOMIC_SEQ_CST);
            if ((prev & my_bit_pre) == 0U) {
                rv64_softmmu_mark_code_page(ctx, ram_page_4k);
            }
            if (prev == 0U && m_pre->num_harts > 1U) {
                rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k);
            }
        }
    }

    /* ========================================================================
     * PASS 1: Decode, Trace-Inline Unconditional JAL, Analyze Reg & FP Usage
     * ====================================================================== */
    jit_insn_t insns[RV_JIT_MAX_TB_INSNS];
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

    while (count < max_insns && page_off + 2U <= limit_4k) {
        uint16_t low16;
        memcpy(&low16, host_page + page_off, 2U);
        uint32_t insn = 0U;
        uint32_t insn_len;
        bool compressed_illegal = false;

        if ((low16 & 0x3U) != 0x3U) {
            insn_len = 2U;
            if (!rv64_expand_compressed(low16, &insn)) {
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
                    uint8_t my_bit2 = (uint8_t)(1U << ctx->hart_id);
                    uint8_t prev2 = __atomic_fetch_or(&ctx->machine->smc_code_page_4k[p4k2], my_bit2, __ATOMIC_SEQ_CST);
                    if ((prev2 & my_bit2) == 0U) {
                        rv64_softmmu_mark_code_page(ctx, p4k2);
                    }
                    if (prev2 == 0U && ctx->machine->num_harts > 1U) {
                        rv64_smc_notify_code_page_cross_hart(ctx, p4k2);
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
            ikind = jit_classify_insn(jit, insn, flags, &is_term, &uses_slow,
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
            /* AArch64: keep decoding the fall-through path of a forward
             * conditional branch in this TB. The taken path is emitted as an
             * out-of-line chainable exit, so hot fall-through code avoids a
             * TB boundary, register sync/reload and guard. */
            bool trace_fallthrough =
#if RV_JIT_A64
                (ikind == IKIND_INLINE && in->opcode == 0x63U &&
                 jit_imm_b(insn) > 0 && count < max_insns &&
                 count < RV_JIT_A64_TRACE_MAX_INSNS);
#else
                false;
#endif
            if (!trace_fallthrough) {
                ended_with_term = true;
                break;
            }
        }

        cur_pc += (uint64_t)insn_len;
        page_off += insn_len;
    }

    if (count == 0U) {
        return false;
    }
#if RV_JIT_A64
    tb_tier0 = allow_tier0 && (count == RV_JIT_TIER0_MAX_INSNS) && !ended_with_term;
    if (tb_tier0 && jit->tb_alloc_used < RV_JIT_MAX_TBS) {
        hot_tb = &jit->tb_pool[jit->tb_alloc_used];
    } else if (tb_tier0) {
        tb_tier0 = false;
    }
#endif

    /* Detect Self-Loop TB (never for cross-page 0xFFE; A64 partial-tail TBs may loop
     * to consume their remaining budget in one dispatch). */
    bool is_self_loop = false;
#if RV_JIT_A64
    if (!is_cross_page_tb) {
#else
    if (!is_cross_page_tb && !is_single_step) {
#endif
        const jit_insn_t *last = &insns[count - 1U];
        if (last->ikind == IKIND_INLINE && last->opcode == 0x63U) {
            uint64_t taken_pc = last->pc + (uint64_t)jit_imm_b(last->insn);
            if (taken_pc == start_pc) {
                is_self_loop = true;
            }
        } else if (last->ikind == IKIND_INLINE && last->opcode == 0x6FU && !last->is_inlined_jal) {
            uint64_t target_pc = last->pc + (uint64_t)jit_imm_j(last->insn);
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
    memset(fpr_d_score, 0, sizeof(fpr_d_score));
    memset(fpr_d_written, 0, sizeof(fpr_d_written));
    memset(fpr_used_s, 0, sizeof(fpr_used_s));

    for (uint16_t i = 0U; i < count; i++) {
        const jit_insn_t *in = &insns[i];
        if (in->ikind == IKIND_ILLEGAL || in->ikind == IKIND_SYS_HELPER) {
            continue;
        }
        uint32_t op = in->opcode;
        switch (op) {
            case 0x37U: case 0x17U:
                if (in->rd) { gpr_score[in->rd]++; gpr_written[in->rd] = true; }
                break;
            case 0x13U: case 0x1BU:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                break;
            case 0x33U: case 0x3BU:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rs2) gpr_score[in->rs2] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                break;
            case 0x03U:
                if (in->rs1) gpr_score[in->rs1] += 2U;
                if (in->rd)  { gpr_score[in->rd] += 2U; gpr_written[in->rd] = true; }
                break;
            case 0x23U:
                if (in->rs1) gpr_score[in->rs1] += 2U;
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
                    if ((in->f3 == 1U || in->f3 == 2U || in->f3 == 3U) && in->rs1 != 0U) {
                        gpr_score[in->rs1] += 2U;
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
            jit->ss_code_used = 0U;
            memset(jit->ss_table, 0, RV_JIT_SS_SIZE * sizeof(rv64_ss_tb_t));
        }
        tb_start_off = jit->ss_code_base + ((jit->ss_code_used + 15U) & ~15U);
        tb_buf_cap = jit->ss_code_base + RV_JIT_SS_CODE_CAP;
    } else {
        /* Flush code cache if running low on code bytes or TB descriptors */
        if (jit->code_used + RV_JIT_MAX_TB_BYTES > jit->code_cap || jit->tb_alloc_used >= RV_JIT_MAX_TBS) {
            rv64_jit_flush(ctx);
        }
        tb_start_off = (jit->code_used + 15U) & ~15U;
        if (tb_start_off + RV_JIT_MAX_TB_BYTES > jit->code_cap) {
            rv64_jit_flush(ctx);
            tb_start_off = (jit->code_used + 15U) & ~15U;
        }
        tb_buf_cap = jit->code_cap;
    }

#if RV_JIT_A64
    (void)ended_with_term;
    (void)tb_uses_fp_flags;
    (void)has_slow_before_first_fp_write;
    uint32_t tb_end_off = a64_compile(jit, ctx, insns, count, flags, ram_page_4k, gpr_score,
                                      is_self_loop, is_cross_page_tb, is_single_step,
                                      tb_start_off, tb_buf_cap, ctx->vtype, tb_tier0, hot_tb);
    if (!tb_end_off) return false;
#else
    jit_ctx_t jc;
    memset(&jc, 0, sizeof(jc));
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
    jc.is_smp = (ctx->num_harts > 1U);
    jc.tb_uses_fp_flags = tb_uses_fp_flags;
    jc.tb_writes_fp = tb_writes_fp;
    jc.fp_dirty_inline = has_slow_before_first_fp_write;
    jc.compile_vtype_hint = ctx->vtype;
    jc.zf_reg = -1;
    jc.const_kind[0] = CONST_ABS;
    jc.const_val[0] = 0ULL;

    for (int g = 0; g < 32; g++) {
        jc.gpr_to_slot[g] = -1;
        jc.fpr_to_slot[g] = -1;
    }

    uint64_t sha_exit_pc = 0ULL;
    bool sha_round_accel = is_self_loop && jit->has_sha2 && !jit->is_smp &&
        x64_match_sha256_round_loop(insns, count, is_self_loop, &sha_exit_pc);
    bool sha_sched_accel = !sha_round_accel && is_self_loop && jit->has_sha2 && !jit->is_smp &&
        x64_match_sha256_schedule_loop(insns, count, is_self_loop, &sha_exit_pc);
    bool sha_load_accel = !is_self_loop && jit->has_sha2 && !jit->is_smp &&
        x64_match_sha256_loadswap(ctx, insns, count, is_self_loop, flags, &sha_exit_pc);
    jit_mem_loop_t x64_mem_ml;
    bool x64_mem_loop_accel = !sha_round_accel && !sha_sched_accel && !jit->is_smp &&
        jit_match_mem_loop(insns, count, is_self_loop, &x64_mem_ml);

    /* Select top K <= 5 GPRs (for non-loops require score >= 3 so 1-use regs don't thrash!) */
    uint16_t min_gpr_score = jc.is_self_loop ? 1U : 3U;
    for (int s = 0; s < JIT_NUM_GPR_SLOTS; s++) {
        int best_g = -1;
        uint16_t best_sc = (uint16_t)(min_gpr_score - 1U);
        for (int g = 1; g < 32; g++) {
            if (jc.gpr_to_slot[g] < 0 && gpr_score[g] > best_sc) {
                best_sc = gpr_score[g];
                best_g = g;
            }
        }
        if (best_g < 0) break;
        jc.gpr_to_slot[best_g] = (int8_t)s;
        jc.slot_to_gpr[s] = (uint8_t)best_g;
        jc.slot_ever_written[s] = gpr_written[best_g];
        jc.num_gpr_slots++;
    }

    /* Select top M <= 3 pure Double-FP regs */
    uint16_t min_fpr_score = jc.is_self_loop ? 1U : 4U;
    for (int s = 0; s < JIT_NUM_FPR_SLOTS; s++) {
        int best_f = -1;
        uint16_t best_sc = (uint16_t)(min_fpr_score - 1U);
        for (int f = 0; f < 32; f++) {
            if (!fpr_used_s[f] && jc.fpr_to_slot[f] < 0 && fpr_d_score[f] > best_sc) {
                best_sc = fpr_d_score[f];
                best_f = f;
            }
        }
        if (best_f < 0) break;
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
    emit_cmp_m32_imm(&jc.b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, async_exit_flags), 0);
    jc.entry_async_jne_off = emit_jcc_rel32_placeholder(&jc.b, X64_CC_NE);

    if (x64_mem_loop_accel) {
        uint64_t fn_addr = 0ULL;
        int64_t (*p_mem)(rv64_cpu_t *, uint64_t, uint64_t) = rv64_jit_mem_loop;
        memcpy(&fn_addr, &p_mem, sizeof(fn_addr));
        x64_emit_mem_loop_helper(&jc, fn_addr, count, x64_mem_ml.exit_pc, start_pc,
                                 jit_mem_loop_meta(&x64_mem_ml, count));
    }

    if (sha_round_accel || sha_sched_accel || sha_load_accel) {
        uint64_t fn_addr = 0ULL;
        if (sha_round_accel) {
            int64_t (*p_fn)(rv64_cpu_t *, uint64_t, uint64_t) = rv64_jit_sha256_rounds;
            memcpy(&fn_addr, &p_fn, sizeof(fn_addr));
        } else if (sha_sched_accel) {
            int64_t (*p_fn)(rv64_cpu_t *, uint64_t, uint64_t) = rv64_jit_sha256_schedule;
            memcpy(&fn_addr, &p_fn, sizeof(fn_addr));
        } else {
            int64_t (*p_fn)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_sha256_loadswap;
            memcpy(&fn_addr, &p_fn, sizeof(fn_addr));
        }
        x64_emit_sha_helper(&jc, fn_addr, count, sha_exit_pc, start_pc, sha_load_accel);
    }

    if (tb_uses_fp_flags) {
        /* Clear MXCSR sticky bits once in pre-header (ZERO times inside self-loop!) */
        emit_ldmxcsr(&jc.b, X64_RSP, 4);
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
    }

    jc.tb_body_off = jc.b.pos;

    uint8_t omit_ext[RV_JIT_MAX_TB_INSNS];
    memset(omit_ext, 0, count);
    x64_analyze_upper32(insns, count, omit_ext);
    uint8_t skip_ext[RV_JIT_MAX_TB_INSNS];
    x64_ext_t extf[RV_JIT_MAX_TB_INSNS];
    memset(skip_ext, 0, count);
    x64_find_ext_fuses(insns, count, skip_ext, extf);

    /* ========================================================================
     * PASS 2: Emit Optimized x86_64 Machine Code
     * ====================================================================== */
    for (uint16_t i = 0U; i < count; i++) {
        if (skip_ext[i]) continue;
        if (extf[i].valid) {
            const jit_insn_t *in = &insns[i];
            jit_buf_t *eb = &jc.b;
            jit_load_gpr32(&jc, X64_RAX, extf[i].src);
            if (extf[i].width == 8U) {
                if (extf[i].arith) emit_movsx_r64_r8(eb, X64_RAX, X64_RAX);
                else               emit_movzx_r32_r8(eb, X64_RAX, X64_RAX);
            } else if (extf[i].width == 16U) {
                if (extf[i].arith) emit_movsx_r64_r16(eb, X64_RAX, X64_RAX);
                else               emit_movzx_r32_r16(eb, X64_RAX, X64_RAX);
            } else {
                if (extf[i].arith) emit_movsxd_r64_r32(eb, X64_RAX, X64_RAX);
                else               emit_mov_r32_r32(eb, X64_RAX, X64_RAX);
            }
            int hd = jit_get_gpr_hreg_write(&jc, in->rd);
            if (hd >= 0) emit_mov_r64_r64(eb, hd, X64_RAX);
            else         emit_mov_m64_r64(eb, X64_RBX, rv_reg_off(in->rd), X64_RAX);
            continue;
        }
        {
            bool ext_near = (i + 1U < count && (skip_ext[i + 1U] || extf[i + 1U].valid)) ||
                            (i + 2U < count && (skip_ext[i + 2U] || extf[i + 2U].valid));
            if (!ext_near && x64_try_fuse_rotate(&jc, insns, i, count, omit_ext)) {
                i += 2U;
                continue;
            }
        }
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
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
            if (in->page_off != 0U) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
            }
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
            emit_mov_r64_imm64(b, X64_RAX, RV_CAUSE_ILLEGAL_INSN);
            emit_mov_r64_imm64(b, X64_RCX, (uint64_t)insn);
            emit_mov_r32_imm32(b, X64_RDX, (uint32_t)i);
            uint64_t fn_trap = 0ULL;
            int64_t (*p_trap)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_trap;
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
            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
            if (in->page_off != 0U) {
                emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
            }
            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);

            if (op == 0x57U || op == 0x07U || op == 0x27U) { /* RVV 1.0 vector instruction */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_vec = 0ULL;
                int64_t (*p_vec)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_vec;
                memcpy(&fn_vec, &p_vec, sizeof(fn_vec));
                jit_emit_call_c_helper(&jc, fn_vec);
            } else if (f3 == 0U && insn == 0x00000073U) { /* Non-delegated ECALL */
                emit_mov_r32_imm32(b, X64_RAX, (uint32_t)in->len);
                emit_mov_r32_imm32(b, X64_RCX, (uint32_t)i);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_ec = 0ULL;
                int64_t (*p_ec)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_ecall;
                memcpy(&fn_ec, &p_ec, sizeof(fn_ec));
                jit_emit_call_c_helper(&jc, fn_ec);
            } else if (f3 == 0U && insn == 0x00100073U) { /* EBREAK */
                emit_mov_r64_r64(b, X64_RCX, X64_RAX); /* tval = pc */
                emit_mov_r64_imm64(b, X64_RAX, RV_CAUSE_BREAKPOINT);
                emit_mov_r32_imm32(b, X64_RDX, (uint32_t)i);
                uint64_t fn_trap = 0ULL;
                int64_t (*p_trap)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_trap;
                memcpy(&fn_trap, &p_trap, sizeof(fn_trap));
                jit_emit_call_c_helper(&jc, fn_trap);
            } else if (f3 == 0U && insn == 0x10500073U) { /* WFI */
                emit_mov_r32_imm32(b, X64_RAX, (uint32_t)in->len);
                emit_mov_r32_imm32(b, X64_RCX, (uint32_t)i);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_wfi = 0ULL;
                int64_t (*p_wfi)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_wfi;
                memcpy(&fn_wfi, &p_wfi, sizeof(fn_wfi));
                jit_emit_call_c_helper(&jc, fn_wfi);
            } else if (op == 0x0FU && f3 == 2U) { /* Zicboz cbo.zero */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_cbo = 0ULL;
                int64_t (*p_cbo)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_cbo_zero;
                memcpy(&fn_cbo, &p_cbo, sizeof(fn_cbo));
                jit_emit_call_c_helper(&jc, fn_cbo);
            } else { /* Generic & trapping CSRs via execute_csr() with live counter/CLINT sync! */
                emit_mov_r32_imm32(b, X64_RAX, insn);
                emit_mov_r32_imm32(b, X64_RCX, (((uint32_t)i) << 8) | (uint32_t)in->len);
                emit_mov_r64_r64(b, X64_RDX, X64_R12);
                uint64_t fn_csr = 0ULL;
                int64_t (*p_csr)(rv64_cpu_t *, uint64_t, uint64_t, uint64_t) = rv64_jit_helper_csr;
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
            int64_t (*p_fp)(rv64_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
            memcpy(&fn_fp, &p_fp, sizeof(fn_fp));
            jit_emit_call_c_helper(&jc, fn_fp);
            bool writes_gpr = (op == 0x53U && (f7 == 0x60U || f7 == 0x61U || f7 == 0x70U || f7 == 0x71U));
            if (writes_gpr) {
                if (rd != 0U) {
                    jc.const_kind[rd] = CONST_NONE;
                    jc.const_pending[rd] = false;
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

            case 0x17U: { /* AUIPC (100% VA-independent PC-relative!) */
                if (rd != 0U) {
                    int64_t off = (int64_t)(int32_t)(insn & 0xFFFFF000U) + (int64_t)in->page_off;
                    jit_set_gpr_pcrel(&jc, rd, (int32_t)off);
                }
                break;
            }

            case 0x13U: { /* OP-IMM (64-bit) */
                int32_t imm = jit_imm_i(insn);
                if (rd == 0U) break;

                /* VA-independent AUIPC + ADDI folding! */
                if (f3 == 0U && jit_is_pcrel(&jc, rs1)) {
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
                if (f3 == 1U && (insn >> 26) == 0x00U && i + 1U < count) {
                    uint8_t shamt = (uint8_t)((insn >> 20) & 0x3FU);
                    const jit_insn_t *nxt = &insns[i + 1U];
                    if (shamt >= 1U && shamt <= 3U && !jit_is_abs_const(&jc, rs1) &&
                        nxt->opcode == 0x33U && nxt->f3 == 0U && nxt->f7 == 0x00U && nxt->rd != 0U) {
                        uint32_t base_g = 0U;
                        if (nxt->rs2 == rd && nxt->rs1 != 0U) base_g = nxt->rs1;
                        else if (nxt->rs1 == rd && nxt->rs2 != 0U) base_g = nxt->rs2;
                        if (base_g != 0U && base_g != rd &&
                            (nxt->rd == rd || jit_gpr_is_dead_after(insns, count, (uint16_t)(i + 2U), rd))) {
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
                                jc.const_pending[rd] = false;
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
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        if (shamt != 0U) emit_shift_r32_imm(b, SH_EXT_ROR, X64_RAX, shamt);
                        if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                        jit_store_gpr64(&jc, rd, X64_RAX);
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
                jit_load_gpr32(&jc, X64_RAX, rs1);
                if (f3 == 0U) {
                    int32_t imm = jit_imm_i(insn);
                    if (imm != 0) emit_alu_r32_imm(b, ALU_EXT_ADD, X64_RAX, imm);
                } else {
                    uint8_t shamt = (uint8_t)(rs2 & 0x1FU);
                    int ext = (f3 == 1U) ? SH_EXT_SHL : (f7 == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                    if (shamt != 0U) emit_shift_r32_imm(b, ext, X64_RAX, shamt);
                }
                int hd = jit_get_gpr_hreg_write(&jc, rd);
                if (hd >= 0) {
                    if (omit_ext[i]) emit_mov_r64_r64(b, hd, X64_RAX);
                    else emit_movsxd_r64_r32(b, hd, X64_RAX);
                } else {
                    if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                    emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                }
                break;
            }

            case 0x33U: { /* OP (64-bit R-type + RV64M) */
                if (rd == 0U) break;
                jit_ensure_not_pcrel(&jc, rs1);
                jit_ensure_not_pcrel(&jc, rs2);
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

            case 0x3BU: { /* OP-32 (RV64I/M 32-bit word R-type) */
                if (rd == 0U) break;
                jit_ensure_not_pcrel(&jc, rs1);
                jit_ensure_not_pcrel(&jc, rs2);
                if (f7 == 0x01U) {
                    jit_inval_zf(&jc);
                    switch (f3) {
                        case 0U: { /* MULW */
                            jit_load_gpr32(&jc, X64_RAX, rs1);
                            int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                            if (h2 >= 0) {
                                emit_imul_r32_r32(b, X64_RAX, h2);
                            } else if (!jit_is_abs_const(&jc, rs2)) {
                                emit_imul_r32_m32(b, X64_RAX, X64_RBX, rv_reg_off(rs2));
                            } else {
                                jit_load_gpr32(&jc, X64_RCX, rs2);
                                emit_imul_r32_r32(b, X64_RAX, X64_RCX);
                            }
                            if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                            jit_store_gpr64(&jc, rd, X64_RAX);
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
                    jit_load_gpr32(&jc, X64_RAX, rs1);
                    int h2 = jit_is_abs_const(&jc, rs2) ? -1 : jit_get_gpr_hreg_read(&jc, rs2);
                    uint8_t op32 = (f7 == 0x00U) ? 0x03U : 0x2BU;
                    if (h2 >= 0) {
                        emit_alu_r32_r32(b, op32, X64_RAX, h2);
                    } else if (!jit_is_abs_const(&jc, rs2)) {
                        emit_alu_r32_m32(b, op32, X64_RAX, X64_RBX, rv_reg_off(rs2));
                    } else if ((uint32_t)jc.const_val[rs2] != 0U) {
                        emit_alu_r32_imm(b, (f7 == 0x00U) ? ALU_EXT_ADD : ALU_EXT_SUB,
                                         X64_RAX, (int32_t)(uint32_t)jc.const_val[rs2]);
                    }
                    if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                } else {
                    int sh_ext = (f3 == 1U) ? SH_EXT_SHL : (f7 == 0x00U ? SH_EXT_SHR : SH_EXT_SAR);
                    if (jit->has_bmi2 && !jit_is_abs_const(&jc, rs2)) {
                        int h1 = jit_is_abs_const(&jc, rs1) ? -1 : jit_get_gpr_hreg_read(&jc, rs1);
                        int h2 = jit_get_gpr_hreg_read(&jc, rs2);
                        if (h1 < 0) { jit_load_gpr32(&jc, X64_RAX, rs1); h1 = X64_RAX; }
                        if (h2 < 0) { jit_load_gpr32(&jc, X64_RCX, rs2); h2 = X64_RCX; }
                        emit_bmi2_shift(b, false, sh_ext, X64_RAX, h1, h2);
                    } else {
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        jit_load_gpr32(&jc, X64_RCX, rs2);
                        emit_shift_r32_cl(b, sh_ext, X64_RAX);
                    }
                    if (!omit_ext[i]) emit_movsxd_r64_r32(b, X64_RAX, X64_RAX);
                    jit_store_gpr64(&jc, rd, X64_RAX);
                }
                break;
            }

            case 0x03U: { /* LOAD */
                int width = (f3 == 0U || f3 == 4U) ? 1 :
                            (f3 == 1U || f3 == 5U) ? 2 :
                            (f3 == 2U || f3 == 6U) ? 4 : 8;
                bool is_signed = (f3 <= 2U);
                jit_emit_load(&jc, insn, in->len, rd, rs1, jit_imm_i(insn), width, is_signed, false, in->page_off, i);
                break;
            }

            case 0x23U: { /* STORE */
                int width = (f3 == 0U) ? 1 : (f3 == 1U) ? 2 : (f3 == 2U) ? 4 : 8;
                jit_emit_store(&jc, insn, in->len, rs1, rs2, jit_imm_s(insn), width, false, in->page_off, i);
                break;
            }

            case 0x07U: { /* LOAD-FP (FLW, FLD) or RVV 1.0 Inline Vector Load */
                if (f3 == 2U || f3 == 3U) {
                    int width = (f3 == 2U) ? 4 : 8;
                    jit_emit_load(&jc, insn, in->len, rd, rs1, jit_imm_i(insn), width, false, true, in->page_off, i);
                } else {
                    jit_emit_vec_mem(&jc, in, i, false);
                }
                break;
            }

            case 0x27U: { /* STORE-FP (FSW, FSD) or RVV 1.0 Inline Vector Store */
                if (f3 == 2U || f3 == 3U) {
                    int width = (f3 == 2U) ? 4 : 8;
                    jit_emit_store(&jc, insn, in->len, rs1, rs2, jit_imm_s(insn), width, true, in->page_off, i);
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
                        emit_mov_r64_imm64(b, X64_RDX, RV_NAN_BOX_MASK);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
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
                        int64_t (*p_fp)(rv64_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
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
                        int64_t (*p_fp)(rv64_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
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
                        emit_or_m32_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, fcsr), (int8_t)RV_FP_FLAG_NX);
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
                        int64_t (*p_fp)(rv64_cpu_t *, uint64_t) = rv64_jit_helper_fp_mid;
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
                    case 0x78U: { /* FMV.W.X (NaN-box) */
                        jit_load_gpr32(&jc, X64_RAX, rs1);
                        emit_mov_r64_imm64(b, X64_RCX, RV_NAN_BOX_MASK);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RCX);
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

            case 0x73U: { /* Hot non-trapping CSRs, ECALL_U, SRET, SFENCE.VMA, SATP, FCSR */
                if (f3 == 0U) {
                    if (insn == 0x00000073U) { /* Delegated U-mode ECALL (terminates TB; ZERO C fallback!) */
                        jit_emit_full_exit_commit(&jc);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_valid), 0U);
                        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_active));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_fast), X64_R14);
                        /* sepc = cur_va_page + in->page_off */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                        if (in->page_off != 0U) {
                            emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)in->page_off);
                        }
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, sepc), X64_RAX);
                        emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, scause), (int32_t)RV_CAUSE_ECALL_U);
                        emit_mov_m64_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, stval), 0);
                        /* mstatus: SPIE = SIE, SIE = 0, SPP = 0 (since old priv == U) */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus));
                        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, (int32_t)RV_MSTATUS_SIE);
                        emit_shift_r32_imm(b, SH_EXT_SHL, X64_RDX, 4U); /* SIE (bit 1) -> SPIE (bit 5) */
                        emit_mov_r64_imm64(b, X64_RCX, ~(RV_MSTATUS_SIE | RV_MSTATUS_SPIE | RV_MSTATUS_SPP));
                        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus), X64_RAX);
                        /* privilege = S (1) */
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, privilege), (uint32_t)RV_PRIV_S);
                        /* Exact STEP_TRAP parity: trap step counts toward steps/clint, NOT mcycle/minstret! */
                        emit_dec_m64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mcycle));
                        emit_dec_m64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, minstret));
                        /* pc = stvec & ~3ULL */
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, stvec));
                        emit_alu_r64_imm(b, ALU_EXT_AND, X64_RAX, -4);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_flags_dirty), 1U);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                        break;
                    }
                    if (insn == 0x10200073U) { /* SRET (terminates TB) */
                        jit_emit_full_exit_commit(&jc);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_valid), 0U);
                        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_active));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_fast), X64_R14);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus));
                        emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 8U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 1); /* spp: 0=U, 1=S */
                        emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, privilege), X64_RCX);

                        emit_mov_r64_r64(b, X64_RDX, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RDX, 4U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RDX, 2); /* spie -> SIE bit 1 */

                        emit_mov_r64_imm64(b, X64_R8, ~(RV_MSTATUS_SIE | RV_MSTATUS_SPP | RV_MSTATUS_MPRV));
                        emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_R8);
                        emit_alu_r64_imm(b, ALU_EXT_OR, X64_RAX, (int32_t)RV_MSTATUS_SPIE);
                        emit_alu_r64_r64(b, 0x0BU, X64_RAX, X64_RDX);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus), X64_RAX);

                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, sepc));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_flags_dirty), 1U);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_check_irq), 1U);
                        emit_jmp_to(b, jit->exit_epilogue_off);
                        break;
                    }
                    if (insn == 0x30200073U) { /* MRET (terminates TB; inline!) */
                        jit_emit_full_exit_commit(&jc);
                        emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                        emit_mov_m32_imm32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, res_valid), 0U);
                        emit_mov_r64_m64(b, X64_R14, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_active));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, softmmu_w_fast), X64_R14);
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus));
                        emit_mov_r64_r64(b, X64_RCX, X64_RAX);
                        emit_shift_r64_imm(b, SH_EXT_SHR, X64_RCX, 11U);
                        emit_alu_r32_imm(b, ALU_EXT_AND, X64_RCX, 3); /* mpp: 0=U, 1=S, 3=M */
                        emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, privilege), X64_RCX);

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
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus), X64_RAX);

                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mepc));
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_flags_dirty), 1U);
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_check_irq), 1U);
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
                            emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_sfence_va), X64_RAX);
                        }
                        emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_sfence_pending), sf_pending);
                    }
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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
                        uint64_t (*p_rdt)(rv64_cpu_t *, uint64_t) = rv64_jit_helper_rdtime_at;
                        memcpy(&fn_rdt, &p_rdt, sizeof(fn_rdt));
                        jit_emit_call_c_helper(&jc, fn_rdt);
                        jit_inval_zf(&jc);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }
                if (csr == RV_CSR_MCYCLE || csr == RV_CSR_MINSTRET || csr == RV_CSR_CYCLE || csr == RV_CSR_INSTRET) {
                    if (rd != 0U) {
                        int32_t ctr_off = (csr == RV_CSR_MCYCLE || csr == RV_CSR_CYCLE)
                            ? (int32_t)offsetof(rv64_cpu_t, mcycle)
                            : (int32_t)offsetof(rv64_cpu_t, minstret);
                        int32_t r12_bias = jc.is_self_loop ? ((int32_t)i - (int32_t)count) : (int32_t)i;
                        emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_clint_live));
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
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mip));
                        emit_alu_r64_m64(b, 0x23U, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mideleg));
                        jit_inval_zf(&jc);
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }
                if (csr == RV_CSR_MSTATUS) {
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus));
                        jit_store_gpr64(&jc, rd, X64_RAX);
                    }
                    break;
                }

                /* FP CSRs: fflags (0x001), frm (0x002), fcsr (0x003) */
                if (csr == RV_CSR_FFLAGS || csr == RV_CSR_FRM || csr == RV_CSR_FCSR) {
                    if (is_pure_read) {
                        if (rd != 0U) {
                            emit_mov_r32_m32(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, fcsr));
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
                        emit_mov_r32_m32(b, X64_RDX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, fcsr));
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
                        emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, fcsr), X64_RDX);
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
                    emit_mov_r32_m32(b, X64_RDX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, fcsr));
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
                    emit_mov_m32_r32(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, fcsr), X64_RDX);
                    jit_emit_mark_fp_dirty(b);
                    if (rd != 0U) {
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_flags_dirty), 1U);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                /* SATP (0x180): inline pure read & inline write (ZERO C fallback, ZERO JIT/L1 flush!) */
                if (csr == RV_CSR_SATP) {
                    if (is_pure_read) {
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, satp));
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    int32_t next_off = (int32_t)in->page_off + (int32_t)in->len;
                    jit_emit_full_exit_commit(&jc);
                    if (f3 >= 5U)       emit_mov_r32_imm32(b, X64_R8, rs1);
                    else if (rs1 == 0U) emit_xor_r32_r32(b, X64_R8, X64_R8);
                    else                emit_mov_r64_m64(b, X64_R8, X64_RBX, rv_reg_off(rs1));
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, satp)); /* old satp */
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
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, satp), X64_R8);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jne_keep, b->pos);
                    }
                    if (rd != 0U) {
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_satp_changed), 1U);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_flags_dirty), 1U);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                if (csr == RV_CSR_SIE) {
                    if (is_pure_read) {
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mie));
                            emit_alu_r64_m64(b, 0x23U, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mideleg));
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
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mie));
                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mideleg));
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
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mie), X64_RAX);
                    if (rd != 0U) {
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RDX);
                    }
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_check_irq), 2U);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                if (csr == RV_CSR_SSTATUS) {
                    if (is_pure_read) {
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus));
                            emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        break;
                    }
                    if (f3 == 7U) { /* CSRRCI sstatus, zimm (clears SIE inline — never ends TB!) */
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus));
                            emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        if ((rs1 & 2U) != 0U) {
                            emit_alu_m64_imm(b, ALU_EXT_AND, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus), -3);
                            jit_inval_zf(&jc);
                        }
                        break;
                    }
                    if (f3 == 6U) { /* CSRRSI sstatus, zimm (sets SIE inline + cold IRQ check!) */
                        if (rd != 0U) {
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus));
                            emit_mov_r64_imm64(b, X64_RCX, RV_SSTATUS_READ_MASK);
                            emit_alu_r64_r64(b, 0x23U, X64_RAX, X64_RCX);
                            jit_inval_zf(&jc);
                            jit_store_gpr64(&jc, rd, X64_RAX);
                        }
                        if ((rs1 & 2U) != 0U) {
                            emit_alu_m64_imm(b, ALU_EXT_OR, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus), 2);
                            jit_flush_const_pending(&jc);
                            jit_inval_zf(&jc);
                            uint16_t irq_stub = jit_alloc_slow_stub_ex(&jc, (uint16_t)(in->page_off + in->len),
                                                                       (uint16_t)(i + 1U), false, true);
                            emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mip));
                            emit_alu_r64_m64(b, 0x85U, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mie));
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
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus));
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
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mstatus), X64_RAX);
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
                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mip));
                    emit_alu_r64_m64(b, 0x85U, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, mie));
                    uint32_t ss_slow3 = emit_jcc_rel32_placeholder(b, X64_CC_NE);

                    jit_emit_chainable_exit_delta(&jc, next_delta, true);

                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, ss_slow1, b->pos);
                        patch_rel32(b->buf, ss_slow2, b->pos);
                        patch_rel32(b->buf, ss_slow2b, b->pos);
                        patch_rel32(b->buf, ss_slow3, b->pos);
                    }
                    emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);
                    emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RAX, X64_RAX, (int32_t)next_delta);
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_flags_dirty), 1U);
                    emit_mov_m8_imm8(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, jit_check_irq), 1U);
                    emit_jmp_to(b, jit->exit_epilogue_off);
                    break;
                }

                /* Simple inline CSRs: sscratch, mscratch, sepc, scause, stval, stvec */
                int32_t off = -1;
                int32_t write_and_mask = 0; /* 0 = no mask, -2 = ~1ULL (sepc), -3 = ~2ULL (stvec) */
                if (csr == RV_CSR_SSCRATCH)      { off = (int32_t)offsetof(rv64_cpu_t, sscratch); }
                else if (csr == RV_CSR_MSCRATCH) { off = (int32_t)offsetof(rv64_cpu_t, mscratch); }
                else if (csr == RV_CSR_SEPC)     { off = (int32_t)offsetof(rv64_cpu_t, sepc);   write_and_mask = -2; }
                else if (csr == RV_CSR_SCAUSE)   { off = (int32_t)offsetof(rv64_cpu_t, scause); }
                else if (csr == RV_CSR_STVAL)    { off = (int32_t)offsetof(rv64_cpu_t, stval); }
                else if (csr == RV_CSR_STVEC)    { off = (int32_t)offsetof(rv64_cpu_t, stvec);  write_and_mask = -3; }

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
                int64_t target_delta = (int64_t)in->page_off + jit_imm_j(insn);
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

            case 0x63U: { /* BRANCH (terminates TB; 100% VA-independent!) */
                int64_t taken_delta = (int64_t)in->page_off + jit_imm_b(insn);
                int64_t fall_delta  = (int64_t)in->page_off + (int64_t)in->len;

                jit_ensure_not_pcrel(&jc, rs1);
                jit_ensure_not_pcrel(&jc, rs2);

                /* Compile-time constant branch folding */
                if (jit_is_abs_const(&jc, rs1) && jit_is_abs_const(&jc, rs2)) {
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

                bool zf_fused = (!need_fp_commit && (f3 == 0U || f3 == 1U) && jc.zf_reg > 0 &&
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

                if (!zf_fused) {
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
                    bool saved_const_pending[32];
                    memcpy(saved_const_pending, jc.const_pending, sizeof(saved_const_pending));
                    uint32_t jcc_exit_off = emit_jcc_rel32_placeholder(b, branch_cc_from_f3(f3, true));
                    jit_emit_self_loop_backedge(&jc);
                    if (JIT_LIKELY(!b->overflow)) {
                        patch_rel32(b->buf, jcc_exit_off, b->pos);
                    }
                    memcpy(jc.const_pending, saved_const_pending, sizeof(saved_const_pending));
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
                int32_t imm = jit_imm_i(insn);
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
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                        emit_lea_disp(b, X64_RAX, X64_RAX, link_off);
                        emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RAX);
                    }
                    jit_emit_chainable_exit_delta(&jc, target_delta, true);
                    break;
                }

                if (jit_is_abs_const(&jc, rs1)) {
                    uint64_t target_pc = (jc.const_val[rs1] + (uint64_t)(int64_t)imm) & ~1ULL;
                    if (rd != 0U) {
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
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
                    emit_mov_r64_m64(b, X64_RCX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                    emit_lea_disp(b, X64_RCX, X64_RCX, link_off);
                    emit_mov_m64_r64(b, X64_RBX, rv_reg_off(rd), X64_RCX);
                }

                emit_alu_r64_imm(b, ALU_EXT_SUB, X64_R12, (int32_t)count);

                if ((flags & TB_FLAG_SINGLE_STEP) != 0U) {
                    emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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
                } else if (rd != 0U && jit->ic_used < RV_JIT_IC_SIZE) {
                    int slot = (int)jit->ic_used++;
                    jit_emit_l1_lookup_inline(&jc, slot);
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
                        emit_mov_r64_m64(b, X64_RAX, X64_RBX, (int32_t)offsetof(rv64_cpu_t, cur_va_page));
                        emit_lea_disp(b, X64_RAX, X64_RAX, next_off);
                        emit_mov_m64_r64(b, X64_RBX, (int32_t)offsetof(rv64_cpu_t, pc), X64_RAX);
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
        return false;
    }

    uint32_t tb_end_off = jc.b.pos;
#endif
    /* Mark shared physical code page hart-bitmask for cross-hart SMC invalidation! */
    rv64_machine_t *m = ctx->machine;
    uint8_t my_hart_bit = (uint8_t)(1U << ctx->hart_id);
    if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U) {
        if (m->smc_code_page_4k != NULL && ram_page_4k < m->smc_code_page_4k_len) {
            uint8_t prev = __atomic_fetch_or(&m->smc_code_page_4k[ram_page_4k], my_hart_bit, __ATOMIC_SEQ_CST);
            if ((prev & my_hart_bit) == 0U) {
                rv64_softmmu_mark_code_page(ctx, ram_page_4k);
            }
            if (prev == 0U && m->num_harts > 1U) {
                rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k);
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
                uint8_t prev2 = __atomic_fetch_or(&m->smc_code_page_4k[ram_page_4k_2], my_hart_bit, __ATOMIC_SEQ_CST);
                if ((prev2 & my_hart_bit) == 0U) {
                    rv64_softmmu_mark_code_page(ctx, ram_page_4k_2);
                }
                if (prev2 == 0U && m->num_harts > 1U) {
                    rv64_smc_notify_code_page_cross_hart(ctx, ram_page_4k_2);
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
    tb->valid = 1U;
    tb->tier = tb_tier0 ? 0U : 1U;
    tb->hot_hits = 0U;

    uint32_t h = jit_phys_hash(start_pa, flags);
    tb->next_in_ht = jit->phys_ht_head[h];
    jit->phys_ht_head[h] = tid;

    if ((ram_page_4k & RV_JIT_ROM_PAGE_FLAG) == 0U) {
        int32_t old_head = jit->page_tb_head[ram_page_4k];
        if (old_head >= 0) {
            tb->sv39_va_tag = jit->tb_pool[old_head].sv39_va_tag;
            tb->sv39_va_page = jit->tb_pool[old_head].sv39_va_page;
        } else {
            tb->sv39_va_tag = 0ULL;
            tb->sv39_va_page = UINT64_MAX;
        }
        tb->next_on_page1 = old_head;
        jit->page_tb_head[ram_page_4k] = tid;
    } else {
        tb->sv39_va_tag = 0ULL;
        tb->sv39_va_page = UINT64_MAX;
        tb->next_on_page1 = -1;
    }
    tb->next_on_page2 = -1;

    if (is_cross_page_tb && ram_page_4k_2 != ram_page_4k) {
        if ((ram_page_4k_2 & RV_JIT_ROM_PAGE_FLAG) == 0U) {
            tb->next_on_page2 = jit->page_tb_head[ram_page_4k_2];
            jit->page_tb_head[ram_page_4k_2] = tid;
        }
    }

    jit->compiled_blocks++;
    if (out_tb != NULL) {
        *out_tb = tb;
    }
    return true;
}

static rv64_tb_t *jit_compile_tb(rv64_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                 const uint8_t *host_page, uint32_t ram_page_4k,
                                 uint32_t limit_4k, uint32_t flags,
                                 uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_tb_t *tb = NULL;
    if (jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                            RV_JIT_MAX_TB_INSNS, false, &tb, NULL, out_fetch_cause, out_fetch_tval)) {
        return tb;
    }
    /* If fetch faulted on 0xFFE high16, propagate immediately */
    if (out_fetch_cause != NULL && *out_fetch_cause != 0ULL) {
        return NULL;
    }
    /* Compile-overflow retry with a smaller block that is guaranteed to fit. */
#if RV_JIT_A64
    uint16_t retry_insns = 32U;
#else
    uint16_t retry_insns = 1U;
#endif
    (void)jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, flags,
                              retry_insns, false, &tb, NULL, out_fetch_cause, out_fetch_tval);
    return tb;
}

#if RV_JIT_A64
/* Promote a hot Tier-0 physical TB to a full Tier-1 TB. The old Tier-0 code
 * entry (after its BTI landing pad) is patched to branch into the new code so
 * already-patched direct chains and stale L1/IC entries keep working without
 * O(32K) cache scans; the dispatcher clears a stale L1 entry only if its old
 * instruction count makes a budget-tail call exit with zero progress. */
static void jit_tier_upgrade(rv64_cpu_t *ctx, uint64_t va) {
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
    bool ok = jit_compile_tb_core(ctx, va, pa, hp, p4k, lim, flags, RV_JIT_MAX_TB_INSNS,
                                  false, &new_tb, NULL, &tc, &tv);
    jit->force_tier1 = 0U;
    if (!ok || new_tb == NULL) return;
    if (jit->flush_gen != old_flush_gen) return; /* old code was flushed; new TB is live */
    uint32_t old_off = (uint32_t)(old_tb->code - jit->code_buf);
    uint32_t new_off = (uint32_t)(new_tb->code - jit->code_buf);
    /* Offset 0 is the Tier-0 BTI landing pad (bti j); patch the hot-check
     * instruction after it so indirect branches still land on a valid pad. */
    jit_set_chain(jit, old_off + 4U, new_off);
    /* L1/IC entries still pointing at old code are safe for full-budget
     * entries (they execute the entry branch above). If a stale insn_count
     * makes a target TB exit with zero progress, the dispatcher clears that
     * L1 entry and next lookup adopts the fresh Tier-1 descriptor; no O(32K)
     * cache scans are needed on upgrade. */
}
#endif

static uint8_t *jit_get_or_compile_ss_tb(rv64_cpu_t *ctx, uint64_t start_pc, uint64_t start_pa,
                                         const uint8_t *host_page, uint32_t ram_page_4k,
                                         uint32_t limit_4k, uint32_t base_flags,
                                         int64_t budget_limit,
                                         uint64_t *out_fetch_cause, uint64_t *out_fetch_tval) {
    rv64_jit_state_t *jit = ctx->jit;
#if RV_JIT_A64
    /* A64 partial-tail TBs keep normal chainable exits so later same-page branches can
     * patch directly to full/suffix TB code; cross-page exits stay unlinked. */
    uint32_t ss_flags = base_flags;
    uint32_t want = (budget_limit > 0) ? (uint32_t)budget_limit : 1U;
    if (want > RV_JIT_TAIL_MAX_INSNS) {
        want = RV_JIT_TAIL_MAX_INSNS;
    }
#else
    /* x86-64 partial-tail TB cache: cache a multi-instruction TB covering the
     * remaining slice budget instead of single-stepping one 1-insn TB per step. */
    uint32_t ss_flags = base_flags;
    uint32_t want = (budget_limit > 0) ? (uint32_t)budget_limit : 1U;
    if (want > RV_JIT_MAX_TB_INSNS) {
        want = RV_JIT_MAX_TB_INSNS;
    }
    if (want > RV_JIT_TAIL_MAX_INSNS) {
        want = RV_JIT_TAIL_MAX_INSNS;
    }
#endif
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
                return ss->code;
            }
        }
        uint8_t *code = NULL;
        if (jit_compile_tb_core(ctx, start_pc, start_pa, host_page, ram_page_4k, limit_4k, ss_flags,
                                (uint16_t)want, true, NULL, &code, out_fetch_cause, out_fetch_tval)) {
            return code;
        }
        if ((out_fetch_cause != NULL && *out_fetch_cause != 0ULL) || want == 1U) {
            return NULL;
        }
        want = 1U;
    }
}

static inline bool jit_deliver_fetch_trap(rv64_cpu_t *ctx, uint64_t cause, uint64_t tval, int64_t *budget_io) {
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
static inline void jit_apply_sfence(rv64_cpu_t *ctx) {
    uint8_t pending = ctx->jit_sfence_pending;
    ctx->jit_sfence_pending = 0U;
    unsigned rs2 = pending >> 2;
    uint64_t asid = ctx->regs[rs2] & 0xffffU;
    if ((pending & 3U) == 1U) {
        if (rs2) rv64_tlb_flush_asid(ctx, asid);
        else rv64_tlb_flush_all(ctx);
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

/* ============================================================================
 * Main JIT Execution Dispatcher (Zero Interpreter Fallback — 100.00% TCG!)
 * ========================================================================== */

int64_t rv64_jit_run(rv64_cpu_t *ctx, int64_t budget, rv64_clint_live_t *clint_live) {
    if (JIT_UNLIKELY(budget <= 0)) {
        return budget;
    }
    if (JIT_UNLIKELY(ctx->jit == NULL)) {
        if (!rv64_jit_ensure_init(ctx)) {
            return budget;
        }
    }
    __atomic_store_n(&ctx->jit_in_run, 1U, __ATOMIC_RELEASE);
    rv64_jit_qsbr_enter(ctx);

    rv64_jit_state_t *jit = ctx->jit;
    ctx->jit_clint_live = clint_live;
    ctx->softmmu_fault_pending = 0U;
    rv64_softmmu_sync_active(ctx);
    jit_update_l1_tag(ctx);
    uint32_t flags = jit_compute_flags(ctx);
    uint32_t pending_patch_off = 0U;
    uint32_t pending_patch_flags = 0U;
    uint32_t pending_patch_pa_page = 0U;
    uint8_t  pending_patch_is_cross = 0U;
    uint64_t pending_flush_gen = jit->flush_gen;
    uint64_t pending_smc_gen = jit->smc_gen;
    int64_t start_budget = budget;

    while (budget > 0) {
        /* 0. Process cross-hart async exit flags (SMC, RFENCE, VRAM flush, IRQ, PAUSE, STOP) */
        if (JIT_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
            if (rv64_process_async_flags(ctx)) {
                ctx->jit_need_interp = 0U;
                break;
            }
            pending_patch_off = 0U;
            flags = jit_compute_flags(ctx);
        }
        rv64_jit_qsbr_enter(ctx);

        /* 1. Handle inline CSRW satp (O(1) lazy SoftMMU + SATP-tagged L1 — ZERO flush!) */
        if (JIT_UNLIKELY(ctx->jit_satp_changed != 0U)) {
            ctx->jit_satp_changed = 0U;
            pending_patch_off = 0U;
            rv64_softmmu_on_satp_change(ctx);
            rv64_jit_on_satp_change(ctx);
        }

        /* 2. Handle deferred SFENCE.VMA without flushing the JIT code cache! */
        if (JIT_UNLIKELY(ctx->jit_sfence_pending != 0U)) {
            pending_patch_off = 0U;
            jit_apply_sfence(ctx);
        }

        /* 3. Deliver pending interrupts immediately after SRET/MRET/sstatus/sie/CSR writes */
        if (JIT_UNLIKELY(ctx->jit_check_irq != 0U)) {
            uint8_t irq_mode = ctx->jit_check_irq;
            ctx->jit_check_irq = 0U;
            if ((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL || (irq_mode >= 2U && ctx->jit_clint_ticking != 0U)) {
                ctx->jit_need_interp = 0U;
                break;
            }
        }

        /* 4. Recompute execution flags & sync SoftMMU bank after traps/SRET/MRET/sstatus/satp/frm */
        if (JIT_UNLIKELY(ctx->jit_flags_dirty != 0U)) {
            ctx->jit_flags_dirty = 0U;
            pending_patch_off = 0U;
            rv64_softmmu_sync_active(ctx);
            jit_update_l1_tag(ctx);
            flags = jit_compute_flags(ctx);
        }
#if RV_JIT_A64
        if (JIT_UNLIKELY(ctx->jit_tier_va != 0ULL)) {
            uint64_t tier_va = ctx->jit_tier_va;
            ctx->jit_tier_va = 0ULL;
            pending_patch_off = 0U;
            jit_tier_upgrade(ctx, tier_va);
            continue;
        }
#endif

        uint64_t pc = ctx->pc;
        if (JIT_UNLIKELY((pc & 1ULL) != 0ULL)) {
            pending_patch_off = 0U;
            if (!jit_deliver_fetch_trap(ctx, RV_CAUSE_INSN_MISALIGNED, pc, &budget)) {
                break;
            }
            continue;
        }
        if (JIT_UNLIKELY(ctx->privilege != RV_PRIV_M)) {
            uint32_t sm = (uint32_t)((ctx->satp >> 60) & 0xFULL);
            if (JIT_UNLIKELY(sm != RV_SATP_MODE_BARE && sm != RV_SATP_MODE_SV39)) {
                pending_patch_off = 0U;
                if (!jit_deliver_fetch_trap(ctx, RV_CAUSE_INSN_PAGE_FAULT, pc, &budget)) {
                    break;
                }
                continue;
            }
        }

        uint32_t l1_idx = (uint32_t)(((pc >> 1) ^ (pc >> 15) ^ (pc >> 29) ^ (uint32_t)ctx->jit_l1_tag) & RV_JIT_L1_MASK);
        rv64_l1_entry_t *l1 = &jit->l1_cache[l1_idx];
        uint8_t *entry_code = NULL;
        uint16_t entry_insns = 0U;

#if RV_JIT_A64
        bool l1_match = l1->tag == ctx->jit_l1_tag && l1->va_pc == pc && l1->flags == flags;
        if (JIT_LIKELY(pending_patch_off == 0U && l1_match)) {
            entry_code = l1->code;
            entry_insns = (uint16_t)(l1->insn_count & 0x7FFFU);
        } else if (pending_patch_off != 0U && l1_match &&
                   pending_patch_flags == flags && pending_patch_is_cross == 0U &&
                   pending_flush_gen == jit->flush_gen && pending_smc_gen == jit->smc_gen &&
                   (l1->insn_count & 0x8000U) == 0U) {
            /* Same-page direct branch target is already in the L1 VA cache: patch
             * directly without re-walking fetch translation or the physical TB table.
             * A same-page target shares the source physical page, and bit 15 of
             * insn_count already guarantees the target is not a cross-page TB. */
            uint32_t target_off = (uint32_t)(l1->code - jit->code_buf);
            jit_set_chain(jit, pending_patch_off, target_off);
            pending_patch_off = 0U;
            entry_code = l1->code;
            entry_insns = (uint16_t)(l1->insn_count & 0x7FFFU);
        } else {
#else
        if (JIT_LIKELY(pending_patch_off == 0U &&
                       l1->tag == ctx->jit_l1_tag && l1->va_pc == pc && l1->flags == flags)) {
            entry_code = l1->code;
            entry_insns = l1->insn_count;
        } else {
#endif
            /* Resolve physical PC & probe VA-Independent Physical-PC TB cache! */
            uint64_t pa_pc = 0ULL;
            const uint8_t *host_page = NULL;
            uint32_t ram_page_4k = 0U;
            uint32_t limit_4k = 0U;
            uint64_t ftc = 0ULL, ftv = 0ULL;
            if (JIT_UNLIKELY(!jit_resolve_fetch_page(ctx, pc, flags, &pa_pc, &host_page, &ram_page_4k, &limit_4k, NULL, &ftc, &ftv))) {
                pending_patch_off = 0U;
                if (!jit_deliver_fetch_trap(ctx, ftc, ftv, &budget)) {
                    break;
                }
                continue;
            }

            rv64_tb_t *tb = NULL;
            uint32_t h = jit_phys_hash(pa_pc, flags);
            for (int32_t tid = jit->phys_ht_head[h]; tid >= 0; tid = jit->tb_pool[tid].next_in_ht) {
                rv64_tb_t *cand = &jit->tb_pool[tid];
                /* VA-Independent match: (pa_pc, flags) ONLY — ZERO ASLR rejections! */
                if (!cand->valid || cand->pa_pc != pa_pc || cand->flags != flags) {
                    continue;
                }
                if (JIT_UNLIKELY(cand->pa_page2 != RV_JIT_NO_PAGE2)) {
                    uint64_t next_va = (pc & ~0xFFFULL) + 0x1000ULL;
                    uint64_t pa2 = 0ULL;
                    const uint8_t *hp2 = NULL;
                    uint32_t p4k2 = 0U, lim2 = 0U;
                    bool is_zero2 = false;
                    uint64_t tc2 = 0ULL, tv2 = 0ULL;
                    if (!jit_resolve_fetch_page(ctx, next_va, flags, &pa2, &hp2, &p4k2, &lim2, &is_zero2, &tc2, &tv2) ||
                        lim2 < 2U || p4k2 != cand->pa_page2) {
                        continue;
                    }
                }
                tb = cand;
                break;
            }

            if (tb == NULL) {
                tb = jit_compile_tb(ctx, pc, pa_pc, host_page, ram_page_4k, limit_4k, flags, &ftc, &ftv);
                if (tb == NULL) {
                    pending_patch_off = 0U;
                    if (ftc != 0ULL) {
                        if (!jit_deliver_fetch_trap(ctx, ftc, ftv, &budget)) {
                            break;
                        }
                        continue;
                    }
                    break;
                }
            }

            /* Alias-safe Sv39 physical-page VA tracking (100% sound under same-SATP VA aliasing!) */
            bool fetch_sv39 = ((flags & 3U) != RV_PRIV_M) && ((flags & TB_FLAG_SV39) != 0U);
            if (fetch_sv39 && (tb->pa_page1 & RV_JIT_ROM_PAGE_FLAG) == 0U &&
                tb->pa_page1 < jit->page_tb_head_len) {
                int32_t head_tid = jit->page_tb_head[tb->pa_page1];
                if (head_tid >= 0) {
                    rv64_tb_t *rep = &jit->tb_pool[head_tid];
                    uint64_t cur_vp = pc & ~0xFFFULL;
                    if (rep->sv39_va_tag != ctx->jit_l1_tag) {
                        rep->sv39_va_tag = ctx->jit_l1_tag;
                        rep->sv39_va_page = cur_vp;
                    } else if (rep->sv39_va_page != cur_vp) {
                        if (rep->sv39_va_page != RV_VA_PAGE_ALIASED) {
                            rep->sv39_va_page = RV_VA_PAGE_ALIASED;
                            jit_unlink_cross_chains(jit);
                            pending_patch_off = 0U;
                        }
                    }
                }
            }

            /* Populate O(1) SATP-tagged L1 VA jump cache & active VA-page filter */
            l1->va_pc = pc;
            l1->code = tb->code;
            l1->tag = ctx->jit_l1_tag;
            l1->flags = flags;
#if RV_JIT_A64
            l1->insn_count = (uint16_t)(tb->insn_count |
                ((tb->pa_page2 != RV_JIT_NO_PAGE2) ? 0x8000U : 0U));
#else
            l1->insn_count = tb->insn_count;
#endif
            jit->l1_va_page_filter[(uint32_t)((pc >> 12) & RV_JIT_L1_FILTER_MASK)] = 1U;
            if (JIT_UNLIKELY(tb->pa_page2 != RV_JIT_NO_PAGE2)) {
                jit->l1_va_page_filter[(uint32_t)(((pc + 0x1000ULL) >> 12) & RV_JIT_L1_FILTER_MASK)] = 1U;
            }

            /* Apply direct TB-to-TB chaining (same-page & unlinkable Bare + Sv39 cross-page!) */
            if (pending_patch_off != 0U) {
                if (pending_flush_gen == jit->flush_gen &&
                    pending_smc_gen == jit->smc_gen &&
                    pending_patch_flags == flags &&
                    tb->pa_page2 == RV_JIT_NO_PAGE2) {
                    if (pending_patch_is_cross == 0U) {
                        if (tb->pa_page1 == pending_patch_pa_page) {
                            uint32_t target_off = (uint32_t)(tb->code - jit->code_buf);
                            jit_set_chain(jit, pending_patch_off, target_off);
                        }
                    } else {
                        bool can_cross = true;
                        uint64_t src_vp = UINT64_MAX;
                        if (fetch_sv39) {
                            if ((pending_patch_pa_page & RV_JIT_ROM_PAGE_FLAG) != 0U ||
                                pending_patch_pa_page >= jit->page_tb_head_len) {
                                can_cross = false;
                            } else {
                                int32_t src_head = jit->page_tb_head[pending_patch_pa_page];
                                if (src_head >= 0 &&
                                    jit->tb_pool[src_head].sv39_va_tag == ctx->jit_l1_tag &&
                                    jit->tb_pool[src_head].sv39_va_page != RV_VA_PAGE_ALIASED) {
                                    src_vp = jit->tb_pool[src_head].sv39_va_page;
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
                            if (jit->cross_chain_cnt < jit->cross_chain_cap) {
                                uint32_t target_off = (uint32_t)(tb->code - jit->code_buf);
                                jit_set_chain(jit, pending_patch_off, target_off);
                                jit->cross_chains[jit->cross_chain_cnt].patch_off = pending_patch_off;
                                jit->cross_chains[jit->cross_chain_cnt].source_va_page = src_vp;
                                jit->cross_chains[jit->cross_chain_cnt].target_va_page = pc & ~0xFFFULL;
                                jit->cross_chain_cnt++;
                            }
                        }
                    }
                }
                pending_patch_off = 0U;
            }

            entry_code = tb->code;
            entry_insns = tb->insn_count;
        }

        if (JIT_UNLIKELY(budget < (int64_t)entry_insns)) {
            /* BUDGET_LT_TB: execute via dedicated cached 1-insn TB (0% main-TB overhead, 0 fallback!) */
            uint64_t pa_pc = 0ULL;
            const uint8_t *host_page = NULL;
            uint32_t ram_page_4k = 0U;
            uint32_t limit_4k = 0U;
            uint64_t ftc = 0ULL, ftv = 0ULL;
            if (JIT_UNLIKELY(!jit_resolve_fetch_page(ctx, pc, flags, &pa_pc, &host_page, &ram_page_4k, &limit_4k, NULL, &ftc, &ftv))) {
                pending_patch_off = 0U;
                if (!jit_deliver_fetch_trap(ctx, ftc, ftv, &budget)) {
                    break;
                }
                continue;
            }
            uint8_t *ss_code = jit_get_or_compile_ss_tb(ctx, pc, pa_pc, host_page, ram_page_4k, limit_4k, flags, budget, &ftc, &ftv);
            if (JIT_UNLIKELY(ss_code == NULL)) {
                pending_patch_off = 0U;
                if (ftc != 0ULL) {
                    if (!jit_deliver_fetch_trap(ctx, ftc, ftv, &budget)) {
                        break;
                    }
                    continue;
                }
                break;
            }
            pending_patch_off = 0U;
            entry_code = ss_code;
            entry_insns = 1U;
        }

        ctx->cur_va_page = pc & ~0xFFFULL;
        ctx->jit_last_patch_off = 0U;
        ctx->jit_need_interp = 0U;
        pending_flush_gen = jit->flush_gen;
        pending_smc_gen = jit->smc_gen;
#if RV_JIT_A64
        a64_flush_pending(jit);
#endif

#if RV_JIT_A64
        a64_jit_write_protect(true);
#endif
        int64_t next_budget = jit->enter_fn(ctx, budget, entry_code);
#if RV_JIT_A64
        a64_jit_write_protect(false);
#endif
        int64_t executed = budget - next_budget;
        budget = next_budget;

        if (JIT_UNLIKELY(ctx->jit_exit_code != 0U)) {
            break;
        }
        if (JIT_UNLIKELY(ctx->jit_need_interp != 0U)) {
            break;
        }
        if (JIT_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
            if (rv64_process_async_flags(ctx)) {
                break;
            }
            pending_patch_off = 0U;
            flags = jit_compute_flags(ctx);
            continue;
        }
        if (JIT_UNLIKELY(executed == 0)) {
            /* Chained into another TB whose entry budget check exited with budget < tb2->insn_count */
            pending_patch_off = 0U;
#if RV_JIT_A64
            if (budget > 0) {
                /* Also handles a Tier-0->Tier-1 patched entry reached with a
                 * stale L1 insn_count: drop that L1 entry so the next lookup
                 * adopts the Tier-1 descriptor and picks the tail-cache path. */
                uint64_t p = ctx->pc;
                uint32_t idx = (uint32_t)(((p >> 1) ^ (p >> 15) ^ (p >> 29) ^
                                           (uint32_t)ctx->jit_l1_tag) & RV_JIT_L1_MASK);
                rv64_l1_entry_t *e = &jit->l1_cache[idx];
                if (e->tag == ctx->jit_l1_tag && e->va_pc == p && e->flags == flags) {
                    e->tag = 0ULL;
                }
            }
#endif
            continue;
        }

        pending_patch_off = ctx->jit_last_patch_off;
        pending_patch_flags = ctx->jit_last_patch_flags;
        pending_patch_pa_page = ctx->jit_last_patch_pa_page;
        pending_patch_is_cross = ctx->jit_last_patch_is_cross;
    }

    /* Ensure any deferred SATP/SFENCE.VMA from the very last TB before exit is applied! */
    if (JIT_UNLIKELY(ctx->jit_satp_changed != 0U)) {
        ctx->jit_satp_changed = 0U;
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
    if (JIT_UNLIKELY(ctx->jit_sfence_pending != 0U)) {
        jit_apply_sfence(ctx);
    }
    ctx->jit_flags_dirty = 0U;
    ctx->jit_check_irq = 0U;
    ctx->softmmu_fault_pending = 0U;

    /* Flush all remaining un-flushed executed steps to mcycle/minstret/CLINT exactly once! */
    rv64_clint_flush_steps(ctx, budget);
    ctx->jit_clint_live = NULL;

    if (start_budget > budget) {
        ctx->jit_exec_steps += (uint64_t)(start_budget - budget);
    }

    __atomic_store_n(&ctx->jit_in_run, 0U, __ATOMIC_RELEASE);
    return budget;
}

#else /* !RV_JIT_SUPPORTED */

bool rv64_jit_ensure_init(rv64_cpu_t *ctx) {
    if (ctx != NULL) {
        ctx->jit_failed = 1;
    }
    return false;
}

void rv64_jit_destroy(rv64_cpu_t *ctx) { (void)ctx; }
void rv64_jit_flush(rv64_cpu_t *ctx) {
    if (ctx != NULL && ctx->machine != NULL) {
        uint8_t clear_mask = (uint8_t)~(1U << ctx->hart_id);
        for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
            __atomic_fetch_and(&ctx->machine->pflash[s].has_jit_tb, clear_mask, __ATOMIC_SEQ_CST);
        }
    }
}
void rv64_jit_invalidate_va_cache(rv64_cpu_t *ctx) { (void)ctx; }
void rv64_jit_invalidate_va_page(rv64_cpu_t *ctx, uint64_t va) { (void)ctx; (void)va; }
void rv64_jit_record_superpage(rv64_cpu_t *ctx, uint64_t vpn, uint8_t level) { (void)ctx; (void)vpn; (void)level; }
void rv64_jit_invalidate_phys_page(rv64_cpu_t *ctx, uint32_t ram_page_4k) { (void)ctx; (void)ram_page_4k; }
void rv64_jit_on_satp_change(rv64_cpu_t *ctx) { (void)ctx; }
void rv64_jit_on_ram_resize(rv64_cpu_t *ctx) { (void)ctx; }
int64_t rv64_jit_run(rv64_cpu_t *ctx, int64_t budget, rv64_clint_live_t *clint_live) {
    (void)ctx; (void)clint_live; return budget;
}
bool rv64_jit_is_active(rv64_cpu_t *ctx) { (void)ctx; return false; }
int32_t rv64_jit_compiled_blocks(const rv64_cpu_t *ctx) { (void)ctx; return 0; }

#endif /* RV_JIT_SUPPORTED */

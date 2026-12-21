/*
 * AeroVM x86-64 Host Register Layout, CPUID Detection & Micro-Assembler
 */
#ifndef AEROVM_JIT_X64_EMIT_H
#define AEROVM_JIT_X64_EMIT_H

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
 *   RBX = aerovm_cpu_t *ctx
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
#if defined(_WIN32)
#define JIT_NUM_FPR_SLOTS 3
#else
#define JIT_NUM_FPR_SLOTS 8
#endif

static const int k_gpr_slot_regs[JIT_NUM_GPR_SLOTS] = {
    X64_R9, X64_R10, X64_R11, X64_RSI, X64_RDI, X64_RBP, X64_R13, X64_R15
};

static const int k_fpr_slot_xmms[JIT_NUM_FPR_SLOTS] = {
#if defined(_WIN32)
    3, 4, 5 /* XMM3..XMM5 (volatile on Win64) */
#else
    3, 4, 5, 6, 7, 8, 9, 10 /* XMM3..XMM10 (all volatile on SysV AMD64!) */
#endif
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
    jit->host_caps  = AEROVM_HOST_CAP_SIMD128 |
                      (jit->has_bmi2   ? AEROVM_HOST_CAP_BMI2   : 0ULL) |
                      (jit->has_avx    ? AEROVM_HOST_CAP_AVX    : 0ULL) |
                      (jit->has_fma3   ? AEROVM_HOST_CAP_FMA3   : 0ULL) |
                      (jit->has_sha2   ? AEROVM_HOST_CAP_SHA2   : 0ULL) |
                      (jit->has_popcnt ? AEROVM_HOST_CAP_POPCNT : 0ULL) |
                      (jit->has_lzcnt  ? AEROVM_HOST_CAP_LZCNT  : 0ULL) |
                      (jit->has_tzcnt  ? AEROVM_HOST_CAP_TZCNT  : 0ULL);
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

static inline void emit_bytes2(jit_buf_t *b, uint8_t b0, uint8_t b1) {
    if (JIT_LIKELY(b->pos + 2U <= b->cap)) {
        uint16_t v = (uint16_t)b0 | ((uint16_t)b1 << 8);
        memcpy(b->buf + b->pos, &v, 2U);
        b->pos += 2U;
    } else {
        b->overflow = true;
    }
}

static inline void emit_bytes3(jit_buf_t *b, uint8_t b0, uint8_t b1, uint8_t b2) {
    if (JIT_LIKELY(b->pos + 3U <= b->cap)) {
        uint8_t *p = b->buf + b->pos;
        p[0] = b0;
        p[1] = b1;
        p[2] = b2;
        b->pos += 3U;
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

static inline void emit_modrm_disp(jit_buf_t *b, int reg, int base, int32_t disp) {
    uint8_t r3 = (uint8_t)(reg & 7);
    uint8_t b3 = (uint8_t)(base & 7);
    if (disp == 0 && b3 != 5U) {
        if (b3 == 4U) emit_bytes2(b, (uint8_t)((r3 << 3) | 4U), 0x24U);
        else          emit_u8(b, (uint8_t)((r3 << 3) | b3));
    } else if (disp >= -128 && disp <= 127) {
        if (b3 == 4U) emit_bytes3(b, (uint8_t)(0x40U | (r3 << 3) | 4U), 0x24U, (uint8_t)(int8_t)disp);
        else          emit_bytes2(b, (uint8_t)(0x40U | (r3 << 3) | b3), (uint8_t)(int8_t)disp);
    } else {
        if (b3 == 4U) emit_bytes2(b, (uint8_t)(0x80U | (r3 << 3) | 4U), 0x24U);
        else          emit_u8(b, (uint8_t)(0x80U | (r3 << 3) | b3));
        emit_i32(b, disp);
    }
}

static inline void emit_modrm_sib_disp(jit_buf_t *b, int reg, int base, int idx, int scale, int32_t disp) {
    uint8_t r3 = (uint8_t)(reg & 7);
    uint8_t b3 = (uint8_t)(base & 7);
    uint8_t i3 = (uint8_t)(idx & 7);
    uint8_t sib = (uint8_t)(((scale & 3) << 6) | (i3 << 3) | b3);
    if (disp == 0 && b3 != 5U) {
        emit_bytes2(b, (uint8_t)((r3 << 3) | 4U), sib);
    } else if (disp >= -128 && disp <= 127) {
        emit_bytes3(b, (uint8_t)(0x40U | (r3 << 3) | 4U), sib, (uint8_t)(int8_t)disp);
    } else {
        emit_bytes2(b, (uint8_t)(0x80U | (r3 << 3) | 4U), sib);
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

static inline void emit_xor_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_opt(b, src, 0, dst);
    emit_bytes2(b, 0x31U, (uint8_t)(0xC0U | ((src & 7) << 3) | (dst & 7)));
}

static inline void emit_mov_r64_r64(jit_buf_t *b, int dst, int src) {
    if (dst == src) return;
    uint8_t rex = 0x48U | ((dst >= 8) ? 4U : 0U) | ((src >= 8) ? 1U : 0U);
    emit_bytes3(b, rex, 0x8BU, (uint8_t)(0xC0U | ((dst & 7) << 3) | (src & 7)));
}

static inline void emit_mov_r32_r32(jit_buf_t *b, int dst, int src) {
    emit_rex_opt(b, dst, 0, src);
    emit_bytes2(b, 0x8BU, (uint8_t)(0xC0U | ((dst & 7) << 3) | (src & 7)));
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

static inline void emit_movsxd_r64_r32(jit_buf_t *b, int dst, int src) {
    uint8_t rex = 0x48U | ((dst >= 8) ? 4U : 0U) | ((src >= 8) ? 1U : 0U);
    emit_bytes3(b, rex, 0x63U, (uint8_t)(0xC0U | ((dst & 7) << 3) | (src & 7)));
}

/* Indexed memory load: [base + idx*scale + disp] */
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

static void emit_load_gpr_sib(jit_buf_t *b, int width, bool is_signed,
                              int dst, int base, int idx, int32_t disp) {
    if (width == 1) {
        if (is_signed) {
            emit_rex_w(b, dst, idx, base);
            emit_u8(b, 0x0FU);
            emit_u8(b, 0xBEU);
        } else {
            emit_rex_opt(b, dst, idx, base);
            emit_u8(b, 0x0FU);
            emit_u8(b, 0xB6U);
        }
        emit_modrm_sib_disp(b, dst, base, idx, 0, disp);
    } else if (width == 2) {
        if (is_signed) {
            emit_rex_w(b, dst, idx, base);
            emit_u8(b, 0x0FU);
            emit_u8(b, 0xBFU);
        } else {
            emit_rex_opt(b, dst, idx, base);
            emit_u8(b, 0x0FU);
            emit_u8(b, 0xB7U);
        }
        emit_modrm_sib_disp(b, dst, base, idx, 0, disp);
    } else if (width == 4) {
        if (is_signed) {
            emit_rex_w(b, dst, idx, base);
            emit_u8(b, 0x63U);
        } else {
            emit_rex_opt(b, dst, idx, base);
            emit_u8(b, 0x8BU);
        }
        emit_modrm_sib_disp(b, dst, base, idx, 0, disp);
    } else {
        emit_mov_r64_sib(b, dst, base, idx, 0, disp);
    }
}

static inline void emit_store_gpr_sib(jit_buf_t *b, int width,
                                      int src, int base, int idx, int32_t disp) {
    if (width == 1) {
        emit_rex_byte(b, src, idx, base, true, false);
        emit_u8(b, 0x88U);
        emit_modrm_sib_disp(b, src, base, idx, 0, disp);
    } else if (width == 2) {
        emit_u8(b, 0x66U);
        emit_rex_opt(b, src, idx, base);
        emit_u8(b, 0x89U);
        emit_modrm_sib_disp(b, src, base, idx, 0, disp);
    } else if (width == 4) {
        emit_rex_opt(b, src, idx, base);
        emit_u8(b, 0x89U);
        emit_modrm_sib_disp(b, src, base, idx, 0, disp);
    } else {
        emit_rex_w(b, src, idx, base);
        emit_u8(b, 0x89U);
        emit_modrm_sib_disp(b, src, base, idx, 0, disp);
    }
}

static inline void emit_lea_disp(jit_buf_t *b, int dst, int base, int32_t disp) {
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

static inline void emit_not_r32(jit_buf_t *b, int dst) {
    emit_rex_opt(b, 0, 0, dst);
    emit_bytes2(b, 0xF7U, (uint8_t)(0xC0U | (2U << 3) | (dst & 7)));
}

static inline void emit_neg_r32(jit_buf_t *b, int dst) {
    emit_rex_opt(b, 0, 0, dst);
    emit_bytes2(b, 0xF7U, (uint8_t)(0xC0U | (3U << 3) | (dst & 7)));
}

static void emit_not_r64(jit_buf_t *b, int dst) {
    emit_rex_w(b, 0, 0, dst);
    emit_u8(b, 0xF7U);
    emit_modrm_reg(b, 2, dst);
}

static void emit_cmp_m8_imm(jit_buf_t *b, int base, int32_t disp, uint8_t imm) {
    emit_rex_opt(b, 0, 0, base);
    emit_u8(b, 0x80U);
    emit_modrm_disp(b, 7, base, disp);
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


/* BMI1: andn dst, src1_not, src2 -> dst = (~src1_not) & src2 (3-byte VEX) */
static void emit_bmi1_andn(jit_buf_t *b, bool is64, int dst, int src1_not, int src2) {
    uint8_t r_bit = (dst >= 8) ? 0U : 1U;
    uint8_t b_bit = (src2 >= 8) ? 0U : 1U;
    uint8_t w_bit = is64 ? 1U : 0U;
    emit_u8(b, 0xC4U);
    emit_u8(b, (uint8_t)((r_bit << 7) | (1U << 6) | (b_bit << 5) | 0x02U));
    emit_u8(b, (uint8_t)((w_bit << 7) | (((~src1_not) & 0x0F) << 3)));
    emit_u8(b, 0xF2U);
    emit_modrm_reg(b, dst, src2);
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


#endif /* AEROVM_JIT_X64_EMIT_H */

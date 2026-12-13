/*
 * OC-RISC-V Native RV64GC (RV64IMAFDC + Zicsr + Zifencei) + Privileged M/S/U
 * + Sv39 MMU/TLB + Sparse 64 KiB Paged RAM JNI Execution Engine.
 *
 * Pure portable C11: compiles cleanly for Linux x86_64 (.so) and Windows x86_64 (.dll).
 */

#include "ocriscv_native.h"
#include "ocriscv_jit.h"

#include <jni.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define RV_LIKELY(x)   __builtin_expect(!!(x), 1)
#define RV_UNLIKELY(x) __builtin_expect(!!(x), 0)
#define RV_INLINE      static inline __attribute__((always_inline))
#else
#define RV_LIKELY(x)   (x)
#define RV_UNLIKELY(x) (x)
#define RV_INLINE      static inline
#endif

/* ============================================================================
 * Endianness & Bit Helpers (Strict-Aliasing Safe, UB-Free)
 * ========================================================================== */

RV_INLINE uint16_t read_le16(const uint8_t *p) {
    uint16_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

RV_INLINE uint32_t read_le32(const uint8_t *p) {
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

RV_INLINE uint64_t read_le64(const uint8_t *p) {
    uint64_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

RV_INLINE void write_le16(uint8_t *p, uint16_t v) {
    memcpy(p, &v, sizeof(v));
}

RV_INLINE void write_le32(uint8_t *p, uint32_t v) {
    memcpy(p, &v, sizeof(v));
}

RV_INLINE void write_le64(uint8_t *p, uint64_t v) {
    memcpy(p, &v, sizeof(v));
}

RV_INLINE uint32_t read_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

RV_INLINE void write_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xFFU);
}

RV_INLINE int32_t sign_extend32(uint32_t val, int bits) {
    uint32_t mask = 1U << (bits - 1);
    return (int32_t)((val ^ mask) - mask);
}

RV_INLINE uint64_t sext32_to_64(uint32_t val) {
    return (uint64_t)(int64_t)(int32_t)val;
}

RV_INLINE uint64_t rv_clz64(uint64_t x) {
    return (x == 0ULL) ? 64ULL : (uint64_t)__builtin_clzll(x);
}

RV_INLINE uint64_t rv_ctz64(uint64_t x) {
    return (x == 0ULL) ? 64ULL : (uint64_t)__builtin_ctzll(x);
}

RV_INLINE uint64_t rv_cpop64(uint64_t x) {
    return (uint64_t)__builtin_popcountll(x);
}

RV_INLINE uint32_t rv_clz32(uint32_t x) {
    return (x == 0U) ? 32U : (uint32_t)__builtin_clz(x);
}

RV_INLINE uint32_t rv_ctz32(uint32_t x) {
    return (x == 0U) ? 32U : (uint32_t)__builtin_ctz(x);
}

RV_INLINE uint32_t rv_cpop32(uint32_t x) {
    return (uint32_t)__builtin_popcount(x);
}

RV_INLINE uint64_t rv_rol64(uint64_t a, uint32_t sh) {
    sh &= 63U;
    return (sh == 0U) ? a : ((a << sh) | (a >> (64U - sh)));
}

RV_INLINE uint64_t rv_ror64(uint64_t a, uint32_t sh) {
    sh &= 63U;
    return (sh == 0U) ? a : ((a >> sh) | (a << (64U - sh)));
}

RV_INLINE uint32_t rv_rol32(uint32_t a, uint32_t sh) {
    sh &= 31U;
    return (sh == 0U) ? a : ((a << sh) | (a >> (32U - sh)));
}

RV_INLINE uint32_t rv_ror32(uint32_t a, uint32_t sh) {
    sh &= 31U;
    return (sh == 0U) ? a : ((a >> sh) | (a << (32U - sh)));
}

RV_INLINE uint64_t rv_orc_b(uint64_t a) {
    uint64_t lo = (a & 0x7F7F7F7F7F7F7F7FULL) + 0x7F7F7F7F7F7F7F7FULL;
    uint64_t msb = (lo | a) & 0x8080808080808080ULL;
    return (msb - (msb >> 7)) | msb;
}

RV_INLINE uint32_t f32_to_bits(float v) {
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return bits;
}

RV_INLINE float bits_to_f32(uint32_t bits) {
    float v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

RV_INLINE uint64_t f64_to_bits(double v) {
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return bits;
}

RV_INLINE double bits_to_f64(uint64_t bits) {
    double v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

/* ============================================================================
 * SoftMMU (3-Bank 16B Direct-Mapped TLB) & Epoch-Tagged Sv39 TLB Management
 * ========================================================================== */

static const uint8_t k_zero_page_4k[4096] = { 0 };

/* Immutable static 4 KiB uniform pages shared across all sparse PFlash read-array slots */
#define RV_PFLASH_FF_16  0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, \
                         0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU
#define RV_PFLASH_FF_64  RV_PFLASH_FF_16, RV_PFLASH_FF_16, RV_PFLASH_FF_16, RV_PFLASH_FF_16
#define RV_PFLASH_FF_256 RV_PFLASH_FF_64, RV_PFLASH_FF_64, RV_PFLASH_FF_64, RV_PFLASH_FF_64
#define RV_PFLASH_FF_1K  RV_PFLASH_FF_256, RV_PFLASH_FF_256, RV_PFLASH_FF_256, RV_PFLASH_FF_256
static const uint8_t k_pflash_ff_page[4096] = {
    RV_PFLASH_FF_1K, RV_PFLASH_FF_1K, RV_PFLASH_FF_1K, RV_PFLASH_FF_1K
};
static const uint8_t k_pflash_zero_page[4096] = { 0 };

static rv64_softmmu_entry_t k_softmmu_empty[RV_SOFTMMU_SIZE];
static volatile int k_softmmu_empty_state = 0;

static void ensure_softmmu_empty_init(void) {
    if (RV_LIKELY(__atomic_load_n(&k_softmmu_empty_state, __ATOMIC_ACQUIRE) == 2)) {
        return;
    }
    int expected = 0;
    if (__atomic_compare_exchange_n(&k_softmmu_empty_state, &expected, 1, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        for (uint32_t i = 0U; i < RV_SOFTMMU_SIZE; i++) {
            k_softmmu_empty[i].tag = RV_SOFTMMU_INVALID;
            k_softmmu_empty[i].addend = 0;
        }
        __atomic_store_n(&k_softmmu_empty_state, 2, __ATOMIC_RELEASE);
    } else {
        while (__atomic_load_n(&k_softmmu_empty_state, __ATOMIC_ACQUIRE) != 2) {
            /* brief spin during one-time init */
        }
    }
}

RV_INLINE int softmmu_bank_index(const rv64_cpu_t *ctx) {
    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    if (ctx->privilege == RV_PRIV_M || satp_mode != RV_SATP_MODE_SV39) {
        return 1; /* Bare / M-mode */
    }
    if (ctx->privilege == RV_PRIV_U) {
        return 0; /* U-mode Sv39 */
    }
    return ((ctx->mstatus & RV_MSTATUS_SUM) != 0ULL) ? 2 : 1; /* S-mode Sv39 */
}

static void softmmu_flush_bank_r(rv64_cpu_t *ctx, int b) {
    uint64_t mask = ctx->softmmu_r_dirty[b];
    if (mask == 0ULL) {
        ctx->softmmu_r_has_zero[b] = 0U;
        return;
    }
    rv64_softmmu_entry_t *tbl = ctx->softmmu_r[b];
    while (mask != 0ULL) {
        uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
        mask &= mask - 1ULL;
        uint32_t base = chunk << 6;
        for (uint32_t i = 0U; i < 64U; i++) {
            tbl[base + i].tag = RV_SOFTMMU_INVALID;
        }
    }
    ctx->softmmu_r_dirty[b] = 0ULL;
    ctx->softmmu_r_has_zero[b] = 0U;
}

static void softmmu_flush_bank_w(rv64_cpu_t *ctx, int b) {
    uint64_t mask = ctx->softmmu_w_dirty[b];
    if (mask == 0ULL) {
        return;
    }
    rv64_softmmu_entry_t *tbl = ctx->softmmu_w[b];
    while (mask != 0ULL) {
        uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
        mask &= mask - 1ULL;
        uint32_t base = chunk << 6;
        for (uint32_t i = 0U; i < 64U; i++) {
            tbl[base + i].tag = RV_SOFTMMU_INVALID;
        }
    }
    ctx->softmmu_w_dirty[b] = 0ULL;
}

static bool softmmu_init(rv64_cpu_t *ctx) {
    ensure_softmmu_empty_init();
    ctx->softmmu_empty = k_softmmu_empty;
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        ctx->softmmu_r[b] = (rv64_softmmu_entry_t *)malloc(RV_SOFTMMU_SIZE * sizeof(rv64_softmmu_entry_t));
        ctx->softmmu_w[b] = (rv64_softmmu_entry_t *)malloc(RV_SOFTMMU_SIZE * sizeof(rv64_softmmu_entry_t));
        ctx->softmmu_r_pa[b] = (uint64_t *)calloc(RV_SOFTMMU_SIZE, sizeof(uint64_t));
        ctx->softmmu_w_pa[b] = (uint64_t *)calloc(RV_SOFTMMU_SIZE, sizeof(uint64_t));
        if (ctx->softmmu_r[b] == NULL || ctx->softmmu_w[b] == NULL ||
            ctx->softmmu_r_pa[b] == NULL || ctx->softmmu_w_pa[b] == NULL) {
            return false;
        }
        for (uint32_t i = 0U; i < RV_SOFTMMU_SIZE; i++) {
            ctx->softmmu_r[b][i].tag = RV_SOFTMMU_INVALID;
            ctx->softmmu_r[b][i].addend = 0;
            ctx->softmmu_w[b][i].tag = RV_SOFTMMU_INVALID;
            ctx->softmmu_w[b][i].addend = 0;
        }
        ctx->softmmu_r_dirty[b] = 0ULL;
        ctx->softmmu_w_dirty[b] = 0ULL;
        ctx->softmmu_bank_satp[b] = UINT64_MAX;
        ctx->softmmu_bank_mxr[b] = 0xFFU;
        ctx->softmmu_bank_is_sv39[b] = 0xFFU;
        ctx->softmmu_r_has_zero[b] = 0U;
    }
    ctx->softmmu_initialized = 1U;
    ctx->softmmu_r_active = ctx->softmmu_r[1];
    ctx->softmmu_w_active = ctx->softmmu_w[1];
    ctx->softmmu_r_pa_active = ctx->softmmu_r_pa[1];
    ctx->softmmu_w_pa_active = ctx->softmmu_w_pa[1];
    return true;
}

static void softmmu_destroy(rv64_cpu_t *ctx) {
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        free(ctx->softmmu_r[b]);
        free(ctx->softmmu_w[b]);
        free(ctx->softmmu_r_pa[b]);
        free(ctx->softmmu_w_pa[b]);
        ctx->softmmu_r[b] = NULL;
        ctx->softmmu_w[b] = NULL;
        ctx->softmmu_r_pa[b] = NULL;
        ctx->softmmu_w_pa[b] = NULL;
    }
    ctx->softmmu_initialized = 0U;
    ctx->softmmu_r_active = NULL;
    ctx->softmmu_w_active = NULL;
    ctx->softmmu_r_pa_active = NULL;
    ctx->softmmu_w_pa_active = NULL;
}

void rv64_softmmu_flush_all(rv64_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        softmmu_flush_bank_r(ctx, (int)b);
        softmmu_flush_bank_w(ctx, (int)b);
        ctx->softmmu_bank_satp[b] = UINT64_MAX;
        ctx->softmmu_bank_mxr[b] = 0xFFU;
        ctx->softmmu_bank_is_sv39[b] = 0xFFU;
    }
}

static void tlb_flush_c_only(rv64_cpu_t *ctx) {
    ctx->tlb_epoch++;
    if (RV_UNLIKELY(ctx->tlb_epoch == 0U)) {
        for (int i = 0; i < RV_TLB_SIZE; i++) {
            ctx->tlb[i].epoch = 0U;
        }
        ctx->tlb_epoch = 1U;
    }
    ctx->tlb_super_cnt = 0U;
}

void rv64_softmmu_on_satp_change(rv64_cpu_t *ctx) {
    tlb_flush_c_only(ctx);
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        ctx->softmmu_bank_satp[b] = UINT64_MAX;
        ctx->softmmu_bank_is_sv39[b] = 0xFFU;
    }
}

static void softmmu_on_zero_page_alloc(rv64_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        if (ctx->softmmu_r_has_zero[b] != 0U) {
            softmmu_flush_bank_r(ctx, (int)b);
        }
    }
}

void rv64_softmmu_sync_active(rv64_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    int b = softmmu_bank_index(ctx);
    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    uint8_t is_sv39 = (ctx->privilege != RV_PRIV_M && satp_mode == RV_SATP_MODE_SV39) ? 1U : 0U;
    uint64_t want_satp = is_sv39 ? ctx->satp : 0ULL;
    uint8_t want_mxr = is_sv39 ? (uint8_t)((ctx->mstatus & RV_MSTATUS_MXR) != 0ULL) : 0U;

    if (RV_UNLIKELY(ctx->softmmu_bank_is_sv39[b] != is_sv39 ||
                    ctx->softmmu_bank_satp[b] != want_satp ||
                    ctx->softmmu_bank_mxr[b] != want_mxr)) {
        softmmu_flush_bank_r(ctx, b);
        softmmu_flush_bank_w(ctx, b);
        ctx->softmmu_bank_is_sv39[b] = is_sv39;
        ctx->softmmu_bank_satp[b] = want_satp;
        ctx->softmmu_bank_mxr[b] = want_mxr;
    }

    ctx->softmmu_r_active = ctx->softmmu_r[b];
    ctx->softmmu_w_active = ctx->softmmu_w[b];
    ctx->softmmu_r_pa_active = ctx->softmmu_r_pa[b];
    ctx->softmmu_w_pa_active = ctx->softmmu_w_pa[b];
}

void rv64_softmmu_mark_code_page(rv64_cpu_t *ctx, uint32_t ram_page_4k) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized || (ram_page_4k & RV_JIT_ROM_PAGE_FLAG) != 0U)) {
        return;
    }
    uint64_t target_pa_page = ctx->ram_base + ((uint64_t)ram_page_4k << 12);
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        uint64_t mask = ctx->softmmu_w_dirty[b];
        if (mask == 0ULL) {
            continue;
        }
        rv64_softmmu_entry_t *tbl = ctx->softmmu_w[b];
        const uint64_t *pa_tbl = ctx->softmmu_w_pa[b];
        while (mask != 0ULL) {
            uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
            mask &= mask - 1ULL;
            uint32_t base = chunk << 6;
            for (uint32_t i = 0U; i < 64U; i++) {
                uint32_t idx = base + i;
                if ((tbl[idx].tag & RV_SOFTMMU_SLOW_BIT) == 0ULL && pa_tbl[idx] == target_pa_page) {
                    tbl[idx].tag |= RV_SOFTMMU_SLOW_BIT;
                }
            }
        }
    }
}

static void tlb_flush(rv64_cpu_t *ctx) {
    tlb_flush_c_only(ctx);
    rv64_softmmu_flush_all(ctx);
}

void rv64_tlb_flush_all(rv64_cpu_t *ctx) {
    tlb_flush(ctx);
}

bool rv64_tlb_flush_va(rv64_cpu_t *ctx, uint64_t va) {
    uint64_t vpn = va >> 12;
    uint32_t scnt = ctx->tlb_super_cnt;
    if (scnt > RV_TLB_MAX_SUPER) {
        tlb_flush(ctx);
        return true;
    }
    for (uint32_t i = 0U; i < scnt; i++) {
        if ((vpn & ctx->tlb_super_mask[i]) == ctx->tlb_super_base[i]) {
            tlb_flush(ctx);
            return true;
        }
    }
    uint32_t idx = (uint32_t)(vpn & RV_TLB_MASK);
    rv64_tlb_entry_t *ent = &ctx->tlb[idx];
    if (ent->epoch == ctx->tlb_epoch && ent->vpn == vpn) {
        ent->epoch = 0U;
    }
    if (RV_LIKELY(ctx->softmmu_initialized)) {
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            ctx->softmmu_r[b][idx].tag = RV_SOFTMMU_INVALID;
            ctx->softmmu_w[b][idx].tag = RV_SOFTMMU_INVALID;
        }
    }
    return false;
}

#define RV_MAX_NATIVE_RAM_BYTES (64ULL * 1024ULL * 1024ULL * 1024ULL)

RV_INLINE uint32_t ram_page_count_for_size(uint64_t size_bytes) {
    if (size_bytes == 0ULL) {
        return 0U;
    }
    return (uint32_t)((size_bytes + RV_RAM_PAGE_SIZE - 1ULL) >> RV_RAM_PAGE_SHIFT);
}

RV_INLINE uint32_t ram_page_length(const rv64_cpu_t *ctx, uint32_t page_idx) {
    uint64_t page_base = ((uint64_t)page_idx) << RV_RAM_PAGE_SHIFT;
    if (page_base >= ctx->ram_size) {
        return 0U;
    }
    uint64_t remaining = ctx->ram_size - page_base;
    return remaining < (uint64_t)RV_RAM_PAGE_SIZE ? (uint32_t)remaining : RV_RAM_PAGE_SIZE;
}

RV_INLINE bool ram_in_bounds(const rv64_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    if (RV_UNLIKELY(ctx->ram_size == 0ULL || width > ctx->ram_size)) {
        return false;
    }
    uint64_t offset = phys_addr - ctx->ram_base;
    return offset <= ctx->ram_size - width;
}

/* ============================================================================
 * Native Linear 32bpp VRAM Aperture (Zero JNI VM-Exit, 32x32 Dirty Tiles)
 * ========================================================================== */

#define RV_VRAM_MAX_BYTES (16ULL * 1024ULL * 1024ULL)
#define RV_VRAM_MAX_TILES (64U * 64U)

RV_INLINE bool vram_in_bounds(const rv64_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    if (RV_UNLIKELY(ctx->vram_pixels == NULL || ctx->vram_size == 0ULL)) {
        return false;
    }
    if (RV_UNLIKELY(width > ctx->vram_size)) {
        return false;
    }
    uint64_t offset = phys_addr - ctx->vram_base;
    return offset <= ctx->vram_size - width;
}

RV_INLINE void vram_mark_pixel_dirty(rv64_cpu_t *ctx, uint32_t pixel_idx) {
    if (pixel_idx >= ctx->vram_scanout_pixels) {
        return;
    }
    uint32_t w = ctx->vram_w;
    uint32_t py = pixel_idx / w;
    uint32_t px = pixel_idx - py * w;
    uint32_t tile_idx = (py >> 5) * ctx->vram_tiles_x + (px >> 5);
    uint32_t word_idx = tile_idx >> 6;
    if (RV_LIKELY(word_idx < 64U)) {
        uint64_t mask = 1ULL << (tile_idx & 63U);
        __atomic_fetch_or(&ctx->vram_dirty_tiles[word_idx], mask, __ATOMIC_SEQ_CST);
    }
    if (RV_UNLIKELY(__atomic_load_n(&ctx->vram_has_writes, __ATOMIC_RELAXED) == 0U)) {
        __atomic_store_n(&ctx->vram_has_writes, 1U, __ATOMIC_RELEASE);
    }
}

RV_INLINE uint64_t vram_read(const rv64_cpu_t *ctx, uint64_t off, int width) {
    const uint8_t *base = ((const uint8_t *)ctx->vram_pixels) + off;
    switch (width) {
        case 1: return (uint64_t)base[0];
        case 2: return (uint64_t)read_le16(base);
        case 4: return (uint64_t)read_le32(base);
        default: return read_le64(base);
    }
}

RV_INLINE void vram_write(rv64_cpu_t *ctx, uint64_t off, int width, uint64_t val) {
    uint8_t first_write = (__atomic_load_n(&ctx->vram_has_writes, __ATOMIC_RELAXED) == 0U) ? 1U : 0U;
    uint32_t scanout = ctx->vram_scanout_pixels;
    if (width == 4 && (off & 3ULL) == 0ULL) {
        uint32_t idx = (uint32_t)(off >> 2);
        uint32_t nv = (uint32_t)val;
        uint32_t ov = ctx->vram_pixels[idx];
        ctx->vram_pixels[idx] = nv;
        if (idx < scanout && (nv != ov || first_write != 0U)) {
            vram_mark_pixel_dirty(ctx, idx);
        }
        return;
    }
    if (width == 8 && (off & 3ULL) == 0ULL) {
        uint32_t idx0 = (uint32_t)(off >> 2);
        uint32_t lo = (uint32_t)val;
        uint32_t hi = (uint32_t)(val >> 32);
        uint32_t o0 = ctx->vram_pixels[idx0];
        uint32_t o1 = ctx->vram_pixels[idx0 + 1U];
        ctx->vram_pixels[idx0] = lo;
        ctx->vram_pixels[idx0 + 1U] = hi;
        bool d0 = (idx0 < scanout) && (lo != o0 || first_write != 0U);
        bool d1 = (idx0 + 1U < scanout) && (hi != o1 || first_write != 0U);
        if (d0 || d1) {
            uint32_t w = ctx->vram_w;
            uint32_t py0 = idx0 / w;
            uint32_t px0 = idx0 - py0 * w;
            if (d0) {
                uint32_t t0 = (py0 >> 5) * ctx->vram_tiles_x + (px0 >> 5);
                uint32_t w0 = t0 >> 6;
                if (RV_LIKELY(w0 < 64U)) {
                    __atomic_fetch_or(&ctx->vram_dirty_tiles[w0], 1ULL << (t0 & 63U), __ATOMIC_SEQ_CST);
                }
            }
            if (d1) {
                uint32_t px1 = px0 + 1U;
                uint32_t py1 = py0;
                if (RV_UNLIKELY(px1 >= w)) {
                    px1 = 0U;
                    py1 = py0 + 1U;
                }
                if (!d0 || (px1 & 31U) == 0U) {
                    uint32_t t1 = (py1 >> 5) * ctx->vram_tiles_x + (px1 >> 5);
                    uint32_t w1 = t1 >> 6;
                    if (RV_LIKELY(w1 < 64U)) {
                        __atomic_fetch_or(&ctx->vram_dirty_tiles[w1], 1ULL << (t1 & 63U), __ATOMIC_SEQ_CST);
                    }
                }
            }
            if (RV_UNLIKELY(first_write != 0U)) {
                __atomic_store_n(&ctx->vram_has_writes, 1U, __ATOMIC_RELEASE);
            }
        }
        return;
    }

    /* 1-byte, 2-byte, or unaligned 4/8-byte store */
    uint32_t p_first = (uint32_t)(off >> 2);
    uint32_t p_last = (uint32_t)((off + (uint64_t)(width - 1)) >> 2);
    uint32_t saved[3];
    uint32_t p_count = p_last - p_first + 1U;
    for (uint32_t i = 0U; i < p_count; i++) {
        saved[i] = ctx->vram_pixels[p_first + i];
    }
    uint8_t *dst = ((uint8_t *)ctx->vram_pixels) + off;
    for (int i = 0; i < width; i++) {
        dst[i] = (uint8_t)((val >> (i * 8)) & 0xFFULL);
    }
    for (uint32_t i = 0U; i < p_count; i++) {
        uint32_t pi = p_first + i;
        if (pi < scanout && (ctx->vram_pixels[pi] != saved[i] || first_write != 0U)) {
            vram_mark_pixel_dirty(ctx, pi);
            first_write = 0U;
        }
    }
}

static void vram_destroy(rv64_cpu_t *ctx) {
    if (ctx == NULL) {
        return;
    }
    free(ctx->vram_pixels);
    ctx->vram_pixels = NULL;
    ctx->vram_base = 0ULL;
    ctx->vram_size = 0ULL;
    ctx->vram_w = 0U;
    ctx->vram_h = 0U;
    ctx->vram_scanout_pixels = 0U;
    ctx->vram_tiles_x = 0U;
    ctx->vram_tiles_y = 0U;
    memset(ctx->vram_dirty_tiles, 0, sizeof(ctx->vram_dirty_tiles));
    __atomic_store_n(&ctx->vram_has_writes, 0U, __ATOMIC_RELEASE);
}

/* ============================================================================
 * Sparse 64 KiB PFlash0/PFlash1 Read-Array Mirror (Zero VM-Exit Read & XIP)
 * ========================================================================== */

static void pflash_destroy_slot(rv64_cpu_t *ctx, uint32_t slot) {
    if (ctx == NULL || slot >= RV_MAX_PFLASH_SLOTS) {
        return;
    }
    rv64_pflash_slot_t *pf = &ctx->pflash[slot];
    bool had_mapping = (pf->size != 0ULL);
    bool had_jit_tb = (pf->has_jit_tb != 0U);
    if (pf->chunks_64k != NULL) {
        for (uint32_t i = 0U; i < pf->num_chunks; i++) {
            free(pf->chunks_64k[i]);
        }
        free(pf->chunks_64k);
        pf->chunks_64k = NULL;
    }
    free(pf->default_fill);
    pf->default_fill = NULL;
    pf->base = 0ULL;
    pf->size = 0ULL;
    pf->num_chunks = 0U;
    pf->array_mode = 0U;
    pf->has_jit_tb = 0U;
    if (had_mapping) {
        rv64_softmmu_flush_all(ctx);
    }
    if (had_jit_tb) {
        rv64_jit_flush(ctx);
    }
}

static void pflash_destroy_all(rv64_cpu_t *ctx) {
    if (ctx == NULL) {
        return;
    }
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        pflash_destroy_slot(ctx, s);
    }
}

const uint8_t *rv64_pflash_resolve_read_page(const rv64_cpu_t *ctx, uint64_t pa_page,
                                             uint32_t *out_slot, uint32_t *out_page_4k) {
    pa_page &= ~0xFFFULL;
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        const rv64_pflash_slot_t *pf = &ctx->pflash[s];
        if (pf->size < 4096ULL || pf->array_mode == 0U ||
            pf->chunks_64k == NULL || pf->default_fill == NULL) {
            continue;
        }
        uint64_t off = pa_page - pf->base;
        if (off > pf->size - 4096ULL) {
            continue;
        }
        uint32_t chunk_idx = (uint32_t)(off >> RV_PFLASH_CHUNK_SHIFT);
        if (RV_UNLIKELY(chunk_idx >= pf->num_chunks)) {
            continue;
        }
        if (out_slot != NULL) {
            *out_slot = s;
        }
        if (out_page_4k != NULL) {
            *out_page_4k = (uint32_t)(off >> 12);
        }
        const uint8_t *chunk = pf->chunks_64k[chunk_idx];
        if (chunk != NULL) {
            return chunk + (off & 0xF000ULL);
        }
        return (pf->default_fill[chunk_idx] == 0U) ? k_pflash_zero_page : k_pflash_ff_page;
    }
    return NULL;
}

RV_INLINE const uint8_t *pflash_resolve_read_page(const rv64_cpu_t *ctx, uint64_t pa_page) {
    return rv64_pflash_resolve_read_page(ctx, pa_page, NULL, NULL);
}

RV_INLINE bool pflash_read_phys(const rv64_cpu_t *ctx, uint64_t pa, int width, uint64_t *out_val) {
    uint64_t uwidth = (uint64_t)(uint32_t)width;
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        const rv64_pflash_slot_t *pf = &ctx->pflash[s];
        if (pf->size < uwidth || pf->array_mode == 0U ||
            pf->chunks_64k == NULL || pf->default_fill == NULL) {
            continue;
        }
        uint64_t off = pa - pf->base;
        if (off > pf->size - uwidth) {
            continue;
        }
        uint32_t page_off = (uint32_t)(off & 0xFFFULL);
        if (RV_LIKELY(page_off <= (uint32_t)(4096 - width))) {
            uint32_t chunk_idx = (uint32_t)(off >> RV_PFLASH_CHUNK_SHIFT);
            const uint8_t *chunk = pf->chunks_64k[chunk_idx];
            const uint8_t *pg = (chunk != NULL)
                ? (chunk + (off & 0xF000ULL))
                : ((pf->default_fill[chunk_idx] == 0U) ? k_pflash_zero_page : k_pflash_ff_page);
            switch (width) {
                case 1: *out_val = (uint64_t)pg[page_off]; break;
                case 2: *out_val = (uint64_t)read_le16(pg + page_off); break;
                case 4: *out_val = (uint64_t)read_le32(pg + page_off); break;
                default: *out_val = read_le64(pg + page_off); break;
            }
            return true;
        }
        uint64_t raw = 0ULL;
        for (int i = 0; i < width; i++) {
            uint64_t o = off + (uint64_t)i;
            uint32_t ci = (uint32_t)(o >> RV_PFLASH_CHUNK_SHIFT);
            const uint8_t *ch = pf->chunks_64k[ci];
            uint8_t b = (ch != NULL) ? ch[o & RV_PFLASH_CHUNK_MASK] : pf->default_fill[ci];
            raw |= ((uint64_t)b) << (i * 8);
        }
        *out_val = raw;
        return true;
    }
    return false;
}

RV_INLINE uint8_t *ram_get_or_alloc_page(rv64_cpu_t *ctx, uint32_t page_idx) {
    uint8_t *page = ctx->pages[page_idx];
    if (RV_UNLIKELY(page == NULL)) {
        page = (uint8_t *)calloc(1U, RV_RAM_PAGE_SIZE);
        ctx->pages[page_idx] = page;
        if (page != NULL) {
            softmmu_on_zero_page_alloc(ctx);
        }
    }
    return page;
}

RV_INLINE uint8_t ram_read_u8_off(const rv64_cpu_t *ctx, uint64_t off) {
    const uint8_t *page = ctx->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)];
    return page ? page[off & RV_RAM_PAGE_MASK] : 0U;
}

RV_INLINE void ram_write_u8_off(rv64_cpu_t *ctx, uint64_t off, uint8_t val) {
    uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
    if (RV_LIKELY(page != NULL)) {
        page[off & RV_RAM_PAGE_MASK] = val;
        rv64_jit_smc_write_range(ctx, off, 1U);
    }
}

RV_INLINE uint16_t ram_read_u16_off(const rv64_cpu_t *ctx, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 2U)) {
        const uint8_t *page = ctx->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)];
        return page ? read_le16(page + page_off) : 0U;
    }
    return (uint16_t)((uint16_t)ram_read_u8_off(ctx, off) |
                      ((uint16_t)ram_read_u8_off(ctx, off + 1ULL) << 8));
}

RV_INLINE uint32_t ram_read_u32_off(const rv64_cpu_t *ctx, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 4U)) {
        const uint8_t *page = ctx->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)];
        return page ? read_le32(page + page_off) : 0U;
    }
    return (uint32_t)ram_read_u8_off(ctx, off) |
           ((uint32_t)ram_read_u8_off(ctx, off + 1ULL) << 8) |
           ((uint32_t)ram_read_u8_off(ctx, off + 2ULL) << 16) |
           ((uint32_t)ram_read_u8_off(ctx, off + 3ULL) << 24);
}

RV_INLINE uint64_t ram_read_u64_off(const rv64_cpu_t *ctx, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 8U)) {
        const uint8_t *page = ctx->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)];
        return page ? read_le64(page + page_off) : 0ULL;
    }
    uint64_t r = 0ULL;
    for (uint32_t i = 0; i < 8U; i++) {
        r |= ((uint64_t)ram_read_u8_off(ctx, off + (uint64_t)i)) << (i * 8U);
    }
    return r;
}

RV_INLINE void ram_write_u16_off(rv64_cpu_t *ctx, uint64_t off, uint16_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 2U)) {
        uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le16(page + page_off, val);
            rv64_jit_smc_write_range(ctx, off, 2U);
        }
        return;
    }
    ram_write_u8_off(ctx, off, (uint8_t)(val & 0xFFU));
    ram_write_u8_off(ctx, off + 1ULL, (uint8_t)(val >> 8));
}

RV_INLINE void ram_write_u32_off(rv64_cpu_t *ctx, uint64_t off, uint32_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 4U)) {
        uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le32(page + page_off, val);
            rv64_jit_smc_write_range(ctx, off, 4U);
        }
        return;
    }
    ram_write_u8_off(ctx, off, (uint8_t)(val & 0xFFU));
    ram_write_u8_off(ctx, off + 1ULL, (uint8_t)((val >> 8) & 0xFFU));
    ram_write_u8_off(ctx, off + 2ULL, (uint8_t)((val >> 16) & 0xFFU));
    ram_write_u8_off(ctx, off + 3ULL, (uint8_t)((val >> 24) & 0xFFU));
}

RV_INLINE void ram_write_u64_off(rv64_cpu_t *ctx, uint64_t off, uint64_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 8U)) {
        uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le64(page + page_off, val);
            rv64_jit_smc_write_range(ctx, off, 8U);
        }
        return;
    }
    for (uint32_t i = 0; i < 8U; i++) {
        ram_write_u8_off(ctx, off + (uint64_t)i, (uint8_t)((val >> (i * 8U)) & 0xFFU));
    }
}

static void ram_clear(rv64_cpu_t *ctx) {
    if (ctx->pages != NULL) {
        for (uint32_t i = 0; i < ctx->page_count; i++) {
            if (ctx->pages[i] != NULL) {
                free(ctx->pages[i]);
                ctx->pages[i] = NULL;
            }
        }
    }
    tlb_flush(ctx);
    rv64_jit_flush(ctx);
}

static void ram_resize(rv64_cpu_t *ctx, uint64_t new_size) {
    if (new_size > RV_MAX_NATIVE_RAM_BYTES || new_size == ctx->ram_size) {
        return;
    }
    uint64_t old_size = ctx->ram_size;
    uint32_t old_count = ctx->page_count;
    uint32_t new_count = ram_page_count_for_size(new_size);

    /* Free pages beyond new_count if shrinking */
    if (new_count < old_count && ctx->pages != NULL) {
        for (uint32_t i = new_count; i < old_count; i++) {
            if (ctx->pages[i] != NULL) {
                free(ctx->pages[i]);
                ctx->pages[i] = NULL;
            }
        }
    }

    uint8_t **new_pages = NULL;
    if (new_count > 0U) {
        new_pages = (uint8_t **)calloc(new_count, sizeof(uint8_t *));
        if (new_pages == NULL) {
            return;
        }
        uint32_t copy_count = old_count < new_count ? old_count : new_count;
        if (copy_count > 0U && ctx->pages != NULL) {
            memcpy(new_pages, ctx->pages, copy_count * sizeof(uint8_t *));
        }
    }

    free(ctx->pages);
    ctx->pages = new_pages;
    ctx->page_count = new_count;
    ctx->ram_size = new_size;

    /* Zero trailing bytes in the last page if shrunk */
    if (new_size < old_size && new_size > 0ULL) {
        uint32_t last_idx = (uint32_t)((new_size - 1ULL) >> RV_RAM_PAGE_SHIFT);
        uint8_t *last_page = ctx->pages[last_idx];
        if (last_page != NULL) {
            uint32_t valid_len = ram_page_length(ctx, last_idx);
            if (valid_len < RV_RAM_PAGE_SIZE) {
                memset(last_page + valid_len, 0, RV_RAM_PAGE_SIZE - valid_len);
            }
        }
    }

    tlb_flush(ctx);
    rv64_jit_on_ram_resize(ctx);
}

/* ============================================================================
 * CSR Subsystem (Exact CsrFile.java Parity)
 * ========================================================================== */

static void csr_reset(rv64_cpu_t *ctx) {
    ctx->misa = RV_MISA_RV64IMAC;
    ctx->mstatus = RV_DEFAULT_MSTATUS;
    ctx->medeleg = 0ULL;
    ctx->mideleg = 0ULL;
    ctx->mie = 0ULL;
    ctx->mtvec = 0ULL;
    ctx->mcounteren = 0ULL;
    ctx->mscratch = 0ULL;
    ctx->mepc = 0ULL;
    ctx->mcause = 0ULL;
    ctx->mtval = 0ULL;
    ctx->mip = 0ULL;
    ctx->mcycle = 0ULL;
    ctx->minstret = 0ULL;
    ctx->stvec = 0ULL;
    ctx->scounteren = 0ULL;
    ctx->sscratch = 0ULL;
    ctx->sepc = 0ULL;
    ctx->scause = 0ULL;
    ctx->stval = 0ULL;
    ctx->satp = 0ULL;
    ctx->fcsr = 0U;
    ctx->vstart = 0ULL;
    ctx->vcsr = 0U;
    ctx->vl = 0ULL;
    ctx->vtype = RV_VTYPE_VILL;
}

static void cpu_reset(rv64_cpu_t *ctx, uint64_t entry_pc) {
    memset(ctx->regs, 0, sizeof(ctx->regs));
    memset(ctx->fregs, 0, sizeof(ctx->fregs));
    memset(ctx->vregs, 0, sizeof(ctx->vregs));
    csr_reset(ctx);
    ctx->pc = entry_pc;
    ctx->privilege = RV_PRIV_M;
    ctx->host_sbi_enabled = 0;
    ctx->res_valid = 0;
    ctx->res_addr = 0ULL;
    ctx->pending_ecall_len = 4;
    ctx->mmio_pending = 0;
    ctx->unhandled_trap_pending = 0;
    ctx->last_trap_cause = 0ULL;
    ctx->last_trap_tval = 0ULL;
    ctx->clint_insn_accum = 0U;
    ctx->jit_exec_steps = 0ULL;
    ctx->jit_fallback_steps = 0ULL;
    ctx->jit_vm_exit_steps = 0ULL;
    ctx->jit_exit_code = 0U;
    ctx->softmmu_fault_pending = 0U;
    tlb_flush(ctx);
    rv64_jit_flush(ctx);
}

RV_INLINE bool csr_is_fp_enabled(const rv64_cpu_t *ctx) {
    return (ctx->mstatus & RV_MSTATUS_FS_MASK) != RV_MSTATUS_FS_OFF;
}

RV_INLINE void csr_mark_fp_dirty(rv64_cpu_t *ctx) {
    ctx->mstatus = (ctx->mstatus & ~RV_MSTATUS_FS_MASK) | RV_MSTATUS_FS_DIRTY | RV_MSTATUS_SD;
}

RV_INLINE bool csr_is_vector_enabled(const rv64_cpu_t *ctx) {
    return (ctx->mstatus & RV_MSTATUS_VS_MASK) != RV_MSTATUS_VS_OFF;
}

RV_INLINE void csr_mark_vector_dirty(rv64_cpu_t *ctx) {
    ctx->mstatus = (ctx->mstatus & ~RV_MSTATUS_VS_MASK) | RV_MSTATUS_VS_DIRTY | RV_MSTATUS_SD;
}

RV_INLINE void csr_accrue_fflags(rv64_cpu_t *ctx, uint32_t flags) {
    uint32_t masked = flags & 0x1FU;
    if (masked != 0U) {
        ctx->fcsr |= masked;
        csr_mark_fp_dirty(ctx);
    }
}

static void csr_set_mstatus(rv64_cpu_t *ctx, uint64_t value) {
    uint64_t prev_mpp = ctx->mstatus & RV_MSTATUS_MPP_MASK;
    uint64_t next = (value & RV_MSTATUS_WRITE_MASK) | RV_MSTATUS_UXL_64 | RV_MSTATUS_SXL_64;
    if (((next & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT) == 2ULL) {
        next = (next & ~RV_MSTATUS_MPP_MASK) | prev_mpp;
    }
    if ((next & RV_MSTATUS_FS_MASK) == RV_MSTATUS_FS_DIRTY ||
        (next & RV_MSTATUS_VS_MASK) == RV_MSTATUS_VS_DIRTY) {
        next |= RV_MSTATUS_SD;
    }
    ctx->mstatus = next;
}

static void csr_set_satp(rv64_cpu_t *ctx, uint64_t value) {
    uint32_t mode = (uint32_t)((value >> 60) & 0xFULL);
    if (mode == RV_SATP_MODE_BARE) {
        ctx->satp = value & RV_PPN_MASK;
    } else if (mode == RV_SATP_MODE_SV39) {
        ctx->satp = ((uint64_t)mode << 60) | (value & RV_PPN_MASK);
    }
}

static bool csr_check_counter_access(const rv64_cpu_t *ctx, int bit, int csr, int priv,
                                     uint64_t *trap_cause, uint64_t *trap_tval) {
    uint64_t mask = 1ULL << bit;
    if (priv == RV_PRIV_S && (ctx->mcounteren & mask) == 0ULL) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)(uint32_t)csr;
        return false;
    }
    if (priv == RV_PRIV_U && ((ctx->mcounteren & mask) == 0ULL || (ctx->scounteren & mask) == 0ULL)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)(uint32_t)csr;
        return false;
    }
    return true;
}

static bool csr_read(const rv64_cpu_t *ctx, int csr, int priv,
                     uint64_t *out_val, uint64_t *trap_cause, uint64_t *trap_tval) {
    int req_priv = (csr >> 8) & 0x3;
    if (priv < req_priv) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)(uint32_t)csr;
        return false;
    }

    if ((csr >= RV_CSR_PMPCFG0 && csr <= RV_CSR_PMPCFG3) ||
        (csr >= RV_CSR_PMPADDR0 && csr <= RV_CSR_PMPADDR15)) {
        *out_val = 0ULL;
        return true;
    }

    switch (csr) {
        case RV_CSR_FFLAGS:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->fcsr & 0x1FULL;
            return true;
        case RV_CSR_FRM:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = (ctx->fcsr >> 5) & 0x7ULL;
            return true;
        case RV_CSR_FCSR:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->fcsr & 0xFFULL;
            return true;

        case RV_CSR_VSTART:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vstart;
            return true;
        case RV_CSR_VXSAT:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vcsr & 0x1ULL;
            return true;
        case RV_CSR_VXRM:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = (ctx->vcsr >> 1) & 0x3ULL;
            return true;
        case RV_CSR_VCSR:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vcsr & 0x7ULL;
            return true;
        case RV_CSR_VL:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vl;
            return true;
        case RV_CSR_VTYPE:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->vtype;
            return true;
        case RV_CSR_VLENB:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = (uint64_t)RV_VLENB;
            return true;

        case RV_CSR_SSTATUS:
            *out_val = ctx->mstatus & RV_SSTATUS_READ_MASK;
            return true;
        case RV_CSR_SIE:
            *out_val = ctx->mie & ctx->mideleg;
            return true;
        case RV_CSR_STVEC:
            *out_val = ctx->stvec;
            return true;
        case RV_CSR_SCOUNTEREN:
            *out_val = ctx->scounteren;
            return true;
        case RV_CSR_SENVCFG:
            *out_val = 0ULL;
            return true;
        case RV_CSR_SSCRATCH:
            *out_val = ctx->sscratch;
            return true;
        case RV_CSR_SEPC:
            *out_val = ctx->sepc;
            return true;
        case RV_CSR_SCAUSE:
            *out_val = ctx->scause;
            return true;
        case RV_CSR_STVAL:
            *out_val = ctx->stval;
            return true;
        case RV_CSR_SIP:
            *out_val = ctx->mip & ctx->mideleg;
            return true;
        case RV_CSR_SATP:
            if (priv == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TVM) != 0ULL) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            *out_val = ctx->satp;
            return true;

        case RV_CSR_MVENDORID:
            *out_val = 0ULL;
            return true;
        case RV_CSR_MARCHID:
            *out_val = 0x4F435256ULL;
            return true;
        case RV_CSR_MIMPID:
            *out_val = 0x00010000ULL;
            return true;
        case RV_CSR_MHARTID:
        case RV_CSR_MCONFIGPTR:
            *out_val = 0ULL;
            return true;
        case RV_CSR_MSTATUS:
            *out_val = ctx->mstatus;
            return true;
        case RV_CSR_MISA:
            *out_val = ctx->misa;
            return true;
        case RV_CSR_MEDELEG:
            *out_val = ctx->medeleg;
            return true;
        case RV_CSR_MIDELEG:
            *out_val = ctx->mideleg;
            return true;
        case RV_CSR_MIE:
            *out_val = ctx->mie;
            return true;
        case RV_CSR_MTVEC:
            *out_val = ctx->mtvec;
            return true;
        case RV_CSR_MCOUNTEREN:
            *out_val = ctx->mcounteren;
            return true;
        case RV_CSR_MENVCFG:
        case RV_CSR_MCOUNTINHIBIT:
            *out_val = 0ULL;
            return true;
        case RV_CSR_MSCRATCH:
            *out_val = ctx->mscratch;
            return true;
        case RV_CSR_MEPC:
            *out_val = ctx->mepc;
            return true;
        case RV_CSR_MCAUSE:
            *out_val = ctx->mcause;
            return true;
        case RV_CSR_MTVAL:
            *out_val = ctx->mtval;
            return true;
        case RV_CSR_MIP:
            *out_val = ctx->mip;
            return true;
        case RV_CSR_MCYCLE:
            *out_val = ctx->mcycle;
            return true;
        case RV_CSR_MINSTRET:
            *out_val = ctx->minstret;
            return true;
        case RV_CSR_CYCLE:
            if (!csr_check_counter_access(ctx, 0, csr, priv, trap_cause, trap_tval)) {
                return false;
            }
            *out_val = ctx->mcycle;
            return true;
        case RV_CSR_TIME:
            if (!csr_check_counter_access(ctx, 1, csr, priv, trap_cause, trap_tval)) {
                return false;
            }
            *out_val = ctx->time_value;
            return true;
        case RV_CSR_INSTRET:
            if (!csr_check_counter_access(ctx, 2, csr, priv, trap_cause, trap_tval)) {
                return false;
            }
            *out_val = ctx->minstret;
            return true;
        default:
            *trap_cause = RV_CAUSE_ILLEGAL_INSN;
            *trap_tval = (uint64_t)(uint32_t)csr;
            return false;
    }
}

static bool csr_write(rv64_cpu_t *ctx, int csr, uint64_t value, int priv,
                      uint64_t *trap_cause, uint64_t *trap_tval) {
    int req_priv = (csr >> 8) & 0x3;
    if (priv < req_priv || (((csr >> 10) & 0x3) == 0x3)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)(uint32_t)csr;
        return false;
    }

    if ((csr >= RV_CSR_PMPCFG0 && csr <= RV_CSR_PMPCFG3) ||
        (csr >= RV_CSR_PMPADDR0 && csr <= RV_CSR_PMPADDR15)) {
        return true;
    }

    switch (csr) {
        case RV_CSR_FFLAGS:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->fcsr = (ctx->fcsr & ~0x1FU) | ((uint32_t)value & 0x1FU);
            csr_mark_fp_dirty(ctx);
            return true;
        case RV_CSR_FRM:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->fcsr = (ctx->fcsr & 0x1FU) | (((uint32_t)value & 0x7U) << 5);
            csr_mark_fp_dirty(ctx);
            return true;
        case RV_CSR_FCSR:
            if (!csr_is_fp_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->fcsr = (uint32_t)value & 0xFFU;
            csr_mark_fp_dirty(ctx);
            return true;

        case RV_CSR_VSTART:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->vstart = value & 0xFFFFULL;
            csr_mark_vector_dirty(ctx);
            return true;
        case RV_CSR_VXSAT:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->vcsr = (ctx->vcsr & ~0x1U) | ((uint32_t)value & 0x1U);
            csr_mark_vector_dirty(ctx);
            return true;
        case RV_CSR_VXRM:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->vcsr = (ctx->vcsr & 0x1U) | (((uint32_t)value & 0x3U) << 1);
            csr_mark_vector_dirty(ctx);
            return true;
        case RV_CSR_VCSR:
            if (!csr_is_vector_enabled(ctx)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            ctx->vcsr = (uint32_t)value & 0x7U;
            csr_mark_vector_dirty(ctx);
            return true;

        case RV_CSR_SSTATUS:
            csr_set_mstatus(ctx, (ctx->mstatus & ~RV_SSTATUS_WRITE_MASK) | (value & RV_SSTATUS_WRITE_MASK));
            return true;
        case RV_CSR_SIE:
            ctx->mie = (ctx->mie & ~ctx->mideleg) | (value & ctx->mideleg);
            return true;
        case RV_CSR_STVEC:
            ctx->stvec = value & ~2ULL;
            return true;
        case RV_CSR_SCOUNTEREN:
            ctx->scounteren = value & 0x7ULL;
            return true;
        case RV_CSR_SENVCFG:
            return true;
        case RV_CSR_SSCRATCH:
            ctx->sscratch = value;
            return true;
        case RV_CSR_SEPC:
            ctx->sepc = value & ~1ULL;
            return true;
        case RV_CSR_SCAUSE:
            ctx->scause = value;
            return true;
        case RV_CSR_STVAL:
            ctx->stval = value;
            return true;
        case RV_CSR_SIP: {
            uint64_t writable = ctx->mideleg & RV_MIP_SSIP;
            ctx->mip = (ctx->mip & ~writable) | (value & writable);
            return true;
        }
        case RV_CSR_SATP:
            if (priv == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TVM) != 0ULL) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)(uint32_t)csr;
                return false;
            }
            csr_set_satp(ctx, value);
            return true;

        case RV_CSR_MSTATUS:
            csr_set_mstatus(ctx, value);
            return true;
        case RV_CSR_MISA:
            return true;
        case RV_CSR_MEDELEG:
            ctx->medeleg = value & ~(1ULL << RV_CAUSE_ECALL_M);
            return true;
        case RV_CSR_MIDELEG:
            ctx->mideleg = value & RV_MIP_S_MASK;
            return true;
        case RV_CSR_MIE:
            ctx->mie = value & RV_MIP_ALL_MASK;
            return true;
        case RV_CSR_MTVEC:
            ctx->mtvec = value & ~2ULL;
            return true;
        case RV_CSR_MCOUNTEREN:
            ctx->mcounteren = value & 0x7ULL;
            return true;
        case RV_CSR_MENVCFG:
        case RV_CSR_MCOUNTINHIBIT:
            return true;
        case RV_CSR_MSCRATCH:
            ctx->mscratch = value;
            return true;
        case RV_CSR_MEPC:
            ctx->mepc = value & ~1ULL;
            return true;
        case RV_CSR_MCAUSE:
            ctx->mcause = value;
            return true;
        case RV_CSR_MTVAL:
            ctx->mtval = value;
            return true;
        case RV_CSR_MIP:
            ctx->mip = value & RV_MIP_ALL_MASK;
            return true;
        case RV_CSR_MCYCLE:
            ctx->mcycle = value;
            return true;
        case RV_CSR_MINSTRET:
            ctx->minstret = value;
            return true;
        default:
            *trap_cause = RV_CAUSE_ILLEGAL_INSN;
            *trap_tval = (uint64_t)(uint32_t)csr;
            return false;
    }
}

/* ============================================================================
 * Sv39 MMU & 1024-Entry Direct-Mapped TLB (Exact Mmu.java Parity)
 * ========================================================================== */

enum {
    RV_ACC_FETCH = 0,
    RV_ACC_LOAD  = 1,
    RV_ACC_STORE = 2
};

RV_INLINE uint64_t mmu_page_fault_cause(int acc) {
    if (acc == RV_ACC_FETCH) return RV_CAUSE_INSN_PAGE_FAULT;
    if (acc == RV_ACC_LOAD)  return RV_CAUSE_LOAD_PAGE_FAULT;
    return RV_CAUSE_STORE_PAGE_FAULT;
}

RV_INLINE uint64_t mmu_access_fault_cause(int acc) {
    if (acc == RV_ACC_FETCH) return RV_CAUSE_INSN_ACCESS_FAULT;
    if (acc == RV_ACC_LOAD)  return RV_CAUSE_LOAD_ACCESS_FAULT;
    return RV_CAUSE_STORE_ACCESS_FAULT;
}

RV_INLINE bool mmu_check_perms(uint8_t flags, int acc, int eff_priv, uint64_t mstatus) {
    bool is_user = (flags & RV_PTE_U) != 0;
    if (eff_priv == RV_PRIV_U) {
        if (!is_user) {
            return false;
        }
    } else {
        if (is_user) {
            if (acc == RV_ACC_FETCH) {
                return false;
            }
            if ((mstatus & RV_MSTATUS_SUM) == 0ULL) {
                return false;
            }
        }
    }

    if ((flags & RV_PTE_A) == 0) {
        return false;
    }

    if (acc == RV_ACC_FETCH) {
        return (flags & RV_PTE_X) != 0;
    }
    if (acc == RV_ACC_LOAD) {
        return (flags & RV_PTE_R) != 0 ||
               ((mstatus & RV_MSTATUS_MXR) != 0ULL && (flags & RV_PTE_X) != 0);
    }
    return (flags & RV_PTE_W) != 0 && (flags & RV_PTE_D) != 0;
}

RV_INLINE uint8_t *mmu_resolve_host_page(rv64_cpu_t *ctx, uint64_t pa_page_base, bool alloc_on_write) {
    if (ctx->ram_size >= 4096ULL) {
        uint64_t ram_off = pa_page_base - ctx->ram_base;
        if (ram_off <= ctx->ram_size - 4096ULL) {
            uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
            uint8_t *backing = alloc_on_write ? ram_get_or_alloc_page(ctx, page_idx) : ctx->pages[page_idx];
            if (backing != NULL) {
                return backing + (ram_off & 0xF000ULL);
            }
        }
    }
    return NULL;
}

static bool mmu_walk_sv39(rv64_cpu_t *ctx, uint64_t va, uint64_t vpn, uint32_t tlb_idx,
                          uint64_t satp, int acc, int eff_priv, uint64_t mstatus,
                          uint64_t *out_pa, uint8_t **out_host_page,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    uint64_t table_base = (satp & RV_PPN_MASK) << 12;

    for (int level = 2; level >= 0; level--) {
        uint64_t vpn_part = (va >> (12 + level * 9)) & 0x1FFULL;
        uint64_t pte_addr = table_base + (vpn_part << 3);

        if (RV_UNLIKELY(!ram_in_bounds(ctx, pte_addr, 8ULL))) {
            *trap_cause = mmu_access_fault_cause(acc);
            *trap_tval = va;
            return false;
        }
        uint64_t pte = ram_read_u64_off(ctx, pte_addr - ctx->ram_base);

        if ((pte & RV_PTE_RESERVED_MASK) != 0ULL) {
            *trap_cause = mmu_page_fault_cause(acc);
            *trap_tval = va;
            return false;
        }
        if ((pte & RV_PTE_V) == 0ULL || ((pte & RV_PTE_R) == 0ULL && (pte & RV_PTE_W) != 0ULL)) {
            *trap_cause = mmu_page_fault_cause(acc);
            *trap_tval = va;
            return false;
        }

        bool is_leaf = (pte & (RV_PTE_R | RV_PTE_X)) != 0ULL;
        if (!is_leaf) {
            if (level == 0 || (pte & (RV_PTE_D | RV_PTE_A | RV_PTE_U)) != 0ULL) {
                *trap_cause = mmu_page_fault_cause(acc);
                *trap_tval = va;
                return false;
            }
            table_base = ((pte >> 10) & RV_PPN_MASK) << 12;
            continue;
        }

        /* Leaf PTE */
        uint64_t ppn = (pte >> 10) & RV_PPN_MASK;
        if (level > 0) {
            uint64_t align_mask = (1ULL << (level * 9)) - 1ULL;
            if ((ppn & align_mask) != 0ULL) {
                *trap_cause = mmu_page_fault_cause(acc);
                *trap_tval = va;
                return false;
            }
        }

        uint8_t flags = (uint8_t)(pte & 0xFFULL);
        if (!mmu_check_perms(flags, acc, eff_priv, mstatus)) {
            *trap_cause = mmu_page_fault_cause(acc);
            *trap_tval = va;
            return false;
        }

        uint64_t resolved_ppn;
        if (level == 0) {
            resolved_ppn = ppn;
        } else if (level == 1) {
            resolved_ppn = (ppn & ~0x1FFULL) | (vpn & 0x1FFULL);
        } else {
            resolved_ppn = (ppn & ~0x3FFFFULL) | (vpn & 0x3FFFFULL);
        }

        uint64_t pa_base = resolved_ppn << 12;
        uint8_t *host_page = mmu_resolve_host_page(ctx, pa_base, acc == RV_ACC_STORE);

        rv64_tlb_entry_t *ent = &ctx->tlb[tlb_idx];
        ent->satp = satp;
        ent->vpn = vpn;
        ent->ppn = resolved_ppn;
        ent->host_page = host_page;
        ent->ram_page_4k = (host_page != NULL) ? (uint32_t)((pa_base - ctx->ram_base) >> 12) : 0U;
        ent->epoch = ctx->tlb_epoch;
        ent->flags = flags;
        ent->level = (uint8_t)level;
        if (RV_UNLIKELY(level > 0)) {
            uint64_t smask = (level == 1) ? ~0x1FFULL : ~0x3FFFFULL;
            uint64_t sbase = vpn & smask;
            uint32_t scnt = ctx->tlb_super_cnt;
            if (scnt <= RV_TLB_MAX_SUPER) {
                bool found = false;
                for (uint32_t si = 0U; si < scnt; si++) {
                    if (ctx->tlb_super_base[si] == sbase && ctx->tlb_super_mask[si] == smask) {
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    if (scnt < RV_TLB_MAX_SUPER) {
                        ctx->tlb_super_base[scnt] = sbase;
                        ctx->tlb_super_mask[scnt] = smask;
                        ctx->tlb_super_cnt = scnt + 1U;
                    } else {
                        ctx->tlb_super_cnt = RV_TLB_MAX_SUPER + 1U;
                    }
                }
            }
        }

        *out_pa = pa_base | (va & 0xFFFULL);
        if (out_host_page != NULL) {
            *out_host_page = host_page;
        }
        return true;
    }

    *trap_cause = mmu_page_fault_cause(acc);
    *trap_tval = va;
    return false;
}

RV_INLINE bool mmu_translate(rv64_cpu_t *ctx, uint64_t va, int acc,
                             uint64_t *out_pa, uint8_t **out_host_page,
                             uint64_t *trap_cause, uint64_t *trap_tval) {
    int eff_priv = ctx->privilege;
    uint64_t mstatus = ctx->mstatus;
    if (eff_priv == RV_PRIV_M && acc != RV_ACC_FETCH && (mstatus & RV_MSTATUS_MPRV) != 0ULL) {
        eff_priv = (int)((mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
    }
    if (eff_priv == RV_PRIV_M) {
        *out_pa = va;
        if (out_host_page != NULL) {
            *out_host_page = NULL;
        }
        return true;
    }

    uint64_t satp = ctx->satp;
    uint32_t mode = (uint32_t)((satp >> 60) & 0xFULL);
    if (mode == RV_SATP_MODE_BARE) {
        *out_pa = va;
        if (out_host_page != NULL) {
            *out_host_page = NULL;
        }
        return true;
    }
    if (RV_UNLIKELY(mode != RV_SATP_MODE_SV39)) {
        *trap_cause = mmu_page_fault_cause(acc);
        *trap_tval = va;
        return false;
    }

    /* Canonical Sv39 check: bits [63:39] must equal bit 38 */
    uint64_t top = va >> 38;
    if (RV_UNLIKELY(top != 0ULL && top != 0x3FFFFFFULL)) {
        *trap_cause = mmu_page_fault_cause(acc);
        *trap_tval = va;
        return false;
    }

    uint64_t vpn = va >> 12;
    uint32_t idx = (uint32_t)(vpn & RV_TLB_MASK);
    rv64_tlb_entry_t *ent = &ctx->tlb[idx];
    if (RV_LIKELY(ent->epoch == ctx->tlb_epoch && ent->vpn == vpn && ent->satp == satp)) {
        if (RV_LIKELY(mmu_check_perms(ent->flags, acc, eff_priv, mstatus))) {
            uint64_t pa_base = ent->ppn << 12;
            uint8_t *hp = ent->host_page;
            if (hp == NULL) {
                hp = mmu_resolve_host_page(ctx, pa_base, acc == RV_ACC_STORE);
                if (hp != NULL) {
                    ent->host_page = hp;
                    ent->ram_page_4k = (uint32_t)((pa_base - ctx->ram_base) >> 12);
                }
            }
            *out_pa = pa_base | (va & 0xFFFULL);
            if (out_host_page != NULL) {
                *out_host_page = hp;
            }
            return true;
        }
        /* Fall through to walk on permission/D-bit mismatch so PTE upgrades in RAM are seen */
    }

    return mmu_walk_sv39(ctx, va, vpn, idx, satp, acc, eff_priv, mstatus,
                         out_pa, out_host_page, trap_cause, trap_tval);
}

bool rv64_mmu_translate_fetch(rv64_cpu_t *ctx, uint64_t va, uint64_t *out_pa, uint8_t **out_host_page) {
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    return mmu_translate(ctx, va, RV_ACC_FETCH, out_pa, out_host_page, &tc, &tv);
}

bool rv64_mmu_translate_fetch_ex(rv64_cpu_t *ctx, uint64_t va, uint64_t *out_pa,
                                 uint8_t **out_host_page, uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!mmu_translate(ctx, va, RV_ACC_FETCH, out_pa, out_host_page, trap_cause, trap_tval)) {
        return false;
    }
    if (ctx->privilege != RV_PRIV_M && ((ctx->satp >> 60) & 0xFULL) == RV_SATP_MODE_SV39) {
        uint64_t vpn = va >> 12;
        uint32_t idx = (uint32_t)(vpn & RV_TLB_MASK);
        uint8_t lvl = ctx->tlb[idx].level;
        if (RV_UNLIKELY(lvl > 0U)) {
            rv64_jit_record_superpage(ctx, vpn, lvl);
        }
    }
    return true;
}

uint8_t *rv64_softmmu_fill_r(rv64_cpu_t *ctx, uint64_t va, uint64_t expected_tag) {
    ctx->softmmu_fault_pending = 0U;
    uint64_t va_page = va & ~0xFFFULL;
    if (RV_UNLIKELY(va_page != expected_tag || !ctx->softmmu_initialized)) {
        return NULL;
    }
    if (RV_UNLIKELY(ctx->privilege == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL)) {
        return NULL;
    }

    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    bool sv39 = (ctx->privilege != RV_PRIV_M) && (satp_mode == RV_SATP_MODE_SV39);
    if (RV_UNLIKELY(ctx->privilege != RV_PRIV_M && satp_mode != RV_SATP_MODE_BARE && !sv39)) {
        return NULL;
    }

    int bank = softmmu_bank_index(ctx);
    uint64_t pa_page = va_page;
    uint8_t *hp = NULL;

    if (sv39) {
        uint64_t pa = 0ULL;
        uint64_t tc = 0ULL;
        uint64_t tv = 0ULL;
        if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv))) {
            ctx->softmmu_fault_pending = 1U;
            ctx->softmmu_fault_cause = tc;
            ctx->softmmu_fault_tval = tv;
            return NULL;
        }
        pa_page = pa & ~0xFFFULL;
        if (RV_UNLIKELY(hp == NULL)) {
            /* Allow unallocated sparse 4 KiB RAM page to map to shared zero page without allocating */
            if (ctx->ram_size >= 4096ULL &&
                (pa_page - ctx->ram_base) <= ctx->ram_size - 4096ULL) {
                uint64_t ram_off = pa_page - ctx->ram_base;
                uint8_t *backing = ctx->pages[(uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT)];
                if (backing != NULL) {
                    hp = backing + (ram_off & 0xF000ULL);
                } else {
                    hp = (uint8_t *)(uintptr_t)k_zero_page_4k;
                    ctx->softmmu_r_has_zero[bank] = 1U;
                }
            } else {
                const uint8_t *pf_hp = pflash_resolve_read_page(ctx, pa_page);
                if (pf_hp != NULL) {
                    hp = (uint8_t *)(uintptr_t)pf_hp;
                } else {
                    return NULL;
                }
            }
        }
    } else {
        if (RV_LIKELY(ctx->ram_size >= 4096ULL &&
                      (pa_page - ctx->ram_base) <= ctx->ram_size - 4096ULL)) {
            uint64_t ram_off = pa_page - ctx->ram_base;
            uint8_t *backing = ctx->pages[(uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT)];
            if (RV_LIKELY(backing != NULL)) {
                hp = backing + (ram_off & 0xF000ULL);
            } else {
                hp = (uint8_t *)(uintptr_t)k_zero_page_4k;
                ctx->softmmu_r_has_zero[bank] = 1U;
            }
        } else {
            const uint8_t *pf_hp = pflash_resolve_read_page(ctx, pa_page);
            if (pf_hp != NULL) {
                hp = (uint8_t *)(uintptr_t)pf_hp;
            } else {
                return NULL;
            }
        }
    }

    uint32_t idx = (uint32_t)((va_page >> 12) & RV_SOFTMMU_MASK);
    ctx->softmmu_r[bank][idx].tag = va_page;
    ctx->softmmu_r[bank][idx].addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    ctx->softmmu_r_pa[bank][idx] = pa_page;
    ctx->softmmu_r_dirty[bank] |= (1ULL << (idx >> 6));
    return hp + (va & 0xFFFULL);
}

uint8_t *rv64_softmmu_fill_w(rv64_cpu_t *ctx, uint64_t va, uint64_t expected_tag_and_flags) {
    ctx->softmmu_fault_pending = 0U;
    bool is_sc = (expected_tag_and_flags & 1ULL) != 0ULL;
    uint64_t expected_tag = expected_tag_and_flags & ~1ULL;
    uint64_t va_page = va & ~0xFFFULL;
    if (RV_UNLIKELY(va_page != expected_tag || !ctx->softmmu_initialized)) {
        return NULL;
    }
    if (RV_UNLIKELY(!is_sc && ctx->res_valid != 0)) {
        return NULL;
    }
    if (RV_UNLIKELY(ctx->privilege == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL)) {
        return NULL;
    }

    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    bool sv39 = (ctx->privilege != RV_PRIV_M) && (satp_mode == RV_SATP_MODE_SV39);
    if (RV_UNLIKELY(ctx->privilege != RV_PRIV_M && satp_mode != RV_SATP_MODE_BARE && !sv39)) {
        return NULL;
    }

    int bank = softmmu_bank_index(ctx);
    uint32_t idx = (uint32_t)((va_page >> 12) & RV_SOFTMMU_MASK);
    uint64_t pa_page = va_page;
    uint8_t *hp = NULL;

    if (sv39) {
        uint64_t pa = 0ULL;
        uint64_t tc = 0ULL;
        uint64_t tv = 0ULL;
        if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, &tc, &tv))) {
            ctx->softmmu_fault_pending = 1U;
            ctx->softmmu_fault_cause = tc;
            ctx->softmmu_fault_tval = tv;
            return NULL;
        }
        if (RV_UNLIKELY(hp == NULL)) {
            return NULL;
        }
        pa_page = pa & ~0xFFFULL;
        uint32_t p4k = (uint32_t)((pa_page - ctx->ram_base) >> 12);
        if (RV_UNLIKELY(ctx->jit_code_page_4k != NULL && p4k < ctx->jit_code_page_4k_len &&
                        ctx->jit_code_page_4k[p4k] != 0U)) {
            ctx->softmmu_w[bank][idx].tag = va_page | RV_SOFTMMU_SLOW_BIT;
            ctx->softmmu_w_pa[bank][idx] = pa_page;
            ctx->softmmu_w_dirty[bank] |= (1ULL << (idx >> 6));
            return NULL;
        }
    } else {
        if (RV_UNLIKELY(ctx->ram_size < 4096ULL ||
                        (pa_page - ctx->ram_base) > ctx->ram_size - 4096ULL)) {
            return NULL;
        }
        uint64_t ram_off = pa_page - ctx->ram_base;
        uint32_t p4k = (uint32_t)(ram_off >> 12);
        if (RV_UNLIKELY(ctx->jit_code_page_4k != NULL && p4k < ctx->jit_code_page_4k_len &&
                        ctx->jit_code_page_4k[p4k] != 0U)) {
            ctx->softmmu_w[bank][idx].tag = va_page | RV_SOFTMMU_SLOW_BIT;
            ctx->softmmu_w_pa[bank][idx] = pa_page;
            ctx->softmmu_w_dirty[bank] |= (1ULL << (idx >> 6));
            return NULL;
        }
        uint8_t *backing = ram_get_or_alloc_page(ctx, (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT));
        if (RV_UNLIKELY(backing == NULL)) {
            return NULL;
        }
        hp = backing + (ram_off & 0xF000ULL);
    }

    ctx->softmmu_w[bank][idx].tag = va_page;
    ctx->softmmu_w[bank][idx].addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    ctx->softmmu_w_pa[bank][idx] = pa_page;
    ctx->softmmu_w_dirty[bank] |= (1ULL << (idx >> 6));
    return hp + (va & 0xFFFULL);
}

RV_INLINE bool needs_data_translation(const rv64_cpu_t *ctx) {
    if (ctx->satp == 0ULL) {
        return false;
    }
    if (ctx->privilege != RV_PRIV_M) {
        return true;
    }
    uint64_t mstatus = ctx->mstatus;
    if ((mstatus & RV_MSTATUS_MPRV) == 0ULL) {
        return false;
    }
    int mpp = (int)((mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
    return mpp != RV_PRIV_M;
}

RV_INLINE void invalidate_reservation(rv64_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    if (RV_UNLIKELY(ctx->res_valid != 0 && width > 0ULL)) {
        uint64_t res_granule = ctx->res_addr & ~7ULL;
        uint64_t first_granule = phys_addr & ~7ULL;
        uint64_t last_granule = (phys_addr + width - 1ULL) & ~7ULL;
        if (res_granule == first_granule || res_granule == last_granule) {
            ctx->res_valid = 0;
        }
    }
}

/* ============================================================================
 * Trap & Interrupt Delivery (Exact RiscVCpu.java Parity)
 * ========================================================================== */

static int handle_trap(rv64_cpu_t *ctx, uint64_t cause, uint64_t tval) {
    ctx->res_valid = 0;
    bool is_interrupt = (cause & RV_INTERRUPT_BIT) != 0ULL;
    uint64_t cause_code = cause & ~RV_INTERRUPT_BIT;

    bool delegate_to_s = false;
    if (ctx->privilege <= RV_PRIV_S && cause_code < 64ULL) {
        uint64_t deleg = is_interrupt ? ctx->mideleg : ctx->medeleg;
        delegate_to_s = ((deleg >> cause_code) & 1ULL) != 0ULL;
    }

    if (delegate_to_s) {
        uint64_t stvec = ctx->stvec;
        if (stvec == 0ULL) {
            ctx->last_trap_cause = cause;
            ctx->last_trap_tval = tval;
            return RV_EXIT_UNHANDLED_TRAP;
        }

        ctx->sepc = ctx->pc & ~1ULL;
        ctx->scause = cause;
        ctx->stval = tval;

        uint64_t mstatus = ctx->mstatus;
        bool sie = (mstatus & RV_MSTATUS_SIE) != 0ULL;
        uint64_t next_mstatus = mstatus & ~(RV_MSTATUS_SIE | RV_MSTATUS_SPIE | RV_MSTATUS_SPP);
        if (sie) {
            next_mstatus |= RV_MSTATUS_SPIE;
        }
        if (ctx->privilege == RV_PRIV_S) {
            next_mstatus |= RV_MSTATUS_SPP;
        }
        csr_set_mstatus(ctx, next_mstatus);
        ctx->privilege = RV_PRIV_S;

        uint64_t base = stvec & ~3ULL;
        uint64_t mode = stvec & 3ULL;
        ctx->pc = (is_interrupt && mode == 1ULL) ? (base + (cause_code << 2)) : base;
        return RV_EXIT_BUDGET;
    }

    uint64_t mtvec = ctx->mtvec;
    if (mtvec == 0ULL) {
        ctx->last_trap_cause = cause;
        ctx->last_trap_tval = tval;
        return RV_EXIT_UNHANDLED_TRAP;
    }

    ctx->mepc = ctx->pc & ~1ULL;
    ctx->mcause = cause;
    ctx->mtval = tval;

    uint64_t mstatus = ctx->mstatus;
    bool mie = (mstatus & RV_MSTATUS_MIE) != 0ULL;
    uint64_t next_mstatus = mstatus & ~(RV_MSTATUS_MIE | RV_MSTATUS_MPIE | RV_MSTATUS_MPP_MASK);
    if (mie) {
        next_mstatus |= RV_MSTATUS_MPIE;
    }
    next_mstatus |= ((uint64_t)(uint32_t)ctx->privilege) << RV_MSTATUS_MPP_SHIFT;
    csr_set_mstatus(ctx, next_mstatus);
    ctx->privilege = RV_PRIV_M;

    uint64_t base = mtvec & ~3ULL;
    uint64_t mode = mtvec & 3ULL;
    ctx->pc = (is_interrupt && mode == 1ULL) ? (base + (cause_code << 2)) : base;
    return RV_EXIT_BUDGET;
}

RV_INLINE int64_t select_highest_priority_irq(uint64_t pending_mask) {
    if (pending_mask & RV_MIP_MEIP) return (int64_t)RV_IRQ_M_EXT;
    if (pending_mask & RV_MIP_MSIP) return (int64_t)RV_IRQ_M_SOFT;
    if (pending_mask & RV_MIP_MTIP) return (int64_t)RV_IRQ_M_TIMER;
    if (pending_mask & RV_MIP_SEIP) return (int64_t)RV_IRQ_S_EXT;
    if (pending_mask & RV_MIP_SSIP) return (int64_t)RV_IRQ_S_SOFT;
    if (pending_mask & RV_MIP_STIP) return (int64_t)RV_IRQ_S_TIMER;
    return -1;
}

/* Returns: 0 = no irq, 1 = irq handled (continue), 2 = unhandled trap */
static int check_pending_interrupt(rv64_cpu_t *ctx) {
    uint64_t pending = ctx->mip & ctx->mie;
    if (RV_LIKELY(pending == 0ULL)) {
        return 0;
    }

    uint64_t mideleg = ctx->mideleg;
    uint64_t mstatus = ctx->mstatus;

    /* Machine-mode interrupts */
    uint64_t m_pending = pending & ~mideleg;
    bool m_enabled = (ctx->privilege < RV_PRIV_M) || ((mstatus & RV_MSTATUS_MIE) != 0ULL);
    if (m_enabled && m_pending != 0ULL) {
        int64_t irq = select_highest_priority_irq(m_pending);
        if (irq >= 0) {
            int res = handle_trap(ctx, RV_INTERRUPT_BIT | (uint64_t)irq, 0ULL);
            return (res == RV_EXIT_UNHANDLED_TRAP) ? 2 : 1;
        }
    }

    /* Supervisor-mode interrupts */
    uint64_t s_pending = pending & mideleg;
    bool s_enabled = (ctx->privilege < RV_PRIV_S) ||
                     (ctx->privilege == RV_PRIV_S && (mstatus & RV_MSTATUS_SIE) != 0ULL);
    if (s_enabled && s_pending != 0ULL) {
        int64_t irq = select_highest_priority_irq(s_pending);
        if (irq >= 0) {
            int res = handle_trap(ctx, RV_INTERRUPT_BIT | (uint64_t)irq, 0ULL);
            return (res == RV_EXIT_UNHANDLED_TRAP) ? 2 : 1;
        }
    }

    return 0;
}

/* ============================================================================
 * RV64C Compressed Instruction Expander (Exact CompressedDecoder.java Parity)
 * ========================================================================== */

RV_INLINE uint32_t enc_r(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t f7) {
    return ((f7 & 0x7FU) << 25) | ((rs2 & 0x1FU) << 20) | ((rs1 & 0x1FU) << 15) |
           ((f3 & 0x7U) << 12) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_i(uint32_t op, uint32_t rd, uint32_t f3, uint32_t rs1, uint32_t imm12) {
    return ((imm12 & 0xFFFU) << 20) | ((rs1 & 0x1FU) << 15) |
           ((f3 & 0x7U) << 12) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_s(uint32_t op, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t imm12) {
    return (((imm12 >> 5) & 0x7FU) << 25) | ((rs2 & 0x1FU) << 20) |
           ((rs1 & 0x1FU) << 15) | ((f3 & 0x7U) << 12) | ((imm12 & 0x1FU) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_b(uint32_t op, uint32_t f3, uint32_t rs1, uint32_t rs2, uint32_t imm13) {
    return (((imm13 >> 12) & 0x1U) << 31) | (((imm13 >> 5) & 0x3FU) << 25) |
           ((rs2 & 0x1FU) << 20) | ((rs1 & 0x1FU) << 15) | ((f3 & 0x7U) << 12) |
           (((imm13 >> 1) & 0xFU) << 8) | (((imm13 >> 11) & 0x1U) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_u(uint32_t op, uint32_t rd, uint32_t imm32) {
    return (imm32 & 0xFFFFF000U) | ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

RV_INLINE uint32_t enc_j(uint32_t op, uint32_t rd, uint32_t imm21) {
    return (((imm21 >> 20) & 0x1U) << 31) | (((imm21 >> 1) & 0x3FFU) << 21) |
           (((imm21 >> 11) & 0x1U) << 20) | (((imm21 >> 12) & 0xFFU) << 12) |
           ((rd & 0x1FU) << 7) | (op & 0x7FU);
}

bool rv64_expand_compressed(uint32_t insn16, uint32_t *out_insn) {
    uint32_t insn = insn16 & 0xFFFFU;
    uint32_t quad = insn & 0x3U;
    uint32_t f3 = (insn >> 13) & 0x7U;

    if (quad == 0U) {
        uint32_t rdp = 8U + ((insn >> 2) & 0x7U);
        uint32_t rs1p = 8U + ((insn >> 7) & 0x7U);
        switch (f3) {
            case 0: {
                uint32_t nzuimm = (((insn >> 11) & 0x3U) << 4) | (((insn >> 7) & 0xFU) << 6) |
                                  (((insn >> 6) & 0x1U) << 2) | (((insn >> 5) & 0x1U) << 3);
                if (nzuimm == 0U) return false;
                *out_insn = enc_i(0x13U, rdp, 0U, 2U, nzuimm);
                return true;
            }
            case 1: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 5) & 0x3U) << 6);
                *out_insn = enc_i(0x07U, rdp, 3U, rs1p, uimm);
                return true;
            }
            case 2: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 6) & 0x1U) << 2) |
                                (((insn >> 5) & 0x1U) << 6);
                *out_insn = enc_i(0x03U, rdp, 2U, rs1p, uimm);
                return true;
            }
            case 3: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 5) & 0x3U) << 6);
                *out_insn = enc_i(0x03U, rdp, 3U, rs1p, uimm);
                return true;
            }
            case 5: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 5) & 0x3U) << 6);
                *out_insn = enc_s(0x27U, 3U, rs1p, rdp, uimm);
                return true;
            }
            case 6: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 6) & 0x1U) << 2) |
                                (((insn >> 5) & 0x1U) << 6);
                *out_insn = enc_s(0x23U, 2U, rs1p, rdp, uimm);
                return true;
            }
            case 7: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 5) & 0x3U) << 6);
                *out_insn = enc_s(0x23U, 3U, rs1p, rdp, uimm);
                return true;
            }
            default:
                return false;
        }
    }

    if (quad == 1U) {
        uint32_t rd = (insn >> 7) & 0x1FU;
        uint32_t bit12 = (insn >> 12) & 0x1U;
        switch (f3) {
            case 0: {
                uint32_t imm = (uint32_t)sign_extend32((bit12 << 5) | ((insn >> 2) & 0x1FU), 6);
                *out_insn = enc_i(0x13U, rd, 0U, rd, imm);
                return true;
            }
            case 1: {
                if (rd == 0U) return false;
                uint32_t imm = (uint32_t)sign_extend32((bit12 << 5) | ((insn >> 2) & 0x1FU), 6);
                *out_insn = enc_i(0x1BU, rd, 0U, rd, imm);
                return true;
            }
            case 2: {
                uint32_t imm = (uint32_t)sign_extend32((bit12 << 5) | ((insn >> 2) & 0x1FU), 6);
                *out_insn = enc_i(0x13U, rd, 0U, 0U, imm);
                return true;
            }
            case 3: {
                if (rd == 2U) {
                    uint32_t raw = (bit12 << 9) | (((insn >> 6) & 0x1U) << 4) |
                                   (((insn >> 5) & 0x1U) << 6) | (((insn >> 3) & 0x3U) << 7) |
                                   (((insn >> 2) & 0x1U) << 5);
                    int32_t nzimm = sign_extend32(raw, 10);
                    if (nzimm == 0) return false;
                    *out_insn = enc_i(0x13U, 2U, 0U, 2U, (uint32_t)nzimm);
                    return true;
                } else {
                    uint32_t raw = (bit12 << 5) | ((insn >> 2) & 0x1FU);
                    if (raw == 0U) return false;
                    uint32_t imm = ((uint32_t)sign_extend32(raw, 6)) << 12;
                    *out_insn = enc_u(0x37U, rd, imm);
                    return true;
                }
            }
            case 4: {
                uint32_t f2 = (insn >> 10) & 0x3U;
                uint32_t rdp = 8U + ((insn >> 7) & 0x7U);
                uint32_t shamt = (bit12 << 5) | ((insn >> 2) & 0x1FU);
                switch (f2) {
                    case 0:
                        *out_insn = enc_i(0x13U, rdp, 5U, rdp, shamt);
                        return true;
                    case 1:
                        *out_insn = enc_i(0x13U, rdp, 5U, rdp, 0x400U | shamt);
                        return true;
                    case 2: {
                        uint32_t imm = (uint32_t)sign_extend32(shamt, 6);
                        *out_insn = enc_i(0x13U, rdp, 7U, rdp, imm);
                        return true;
                    }
                    case 3: {
                        uint32_t op2 = (insn >> 5) & 0x3U;
                        uint32_t rs2p = 8U + ((insn >> 2) & 0x7U);
                        if (bit12 == 0U) {
                            switch (op2) {
                                case 0: *out_insn = enc_r(0x33U, rdp, 0U, rdp, rs2p, 0x20U); return true;
                                case 1: *out_insn = enc_r(0x33U, rdp, 4U, rdp, rs2p, 0x00U); return true;
                                case 2: *out_insn = enc_r(0x33U, rdp, 6U, rdp, rs2p, 0x00U); return true;
                                case 3: *out_insn = enc_r(0x33U, rdp, 7U, rdp, rs2p, 0x00U); return true;
                                default: return false;
                            }
                        } else {
                            switch (op2) {
                                case 0: *out_insn = enc_r(0x3BU, rdp, 0U, rdp, rs2p, 0x20U); return true;
                                case 1: *out_insn = enc_r(0x3BU, rdp, 0U, rdp, rs2p, 0x00U); return true;
                                default: return false;
                            }
                        }
                    }
                    default:
                        return false;
                }
            }
            case 5: {
                uint32_t raw = (bit12 << 11) | (((insn >> 11) & 0x1U) << 4) |
                               (((insn >> 9) & 0x3U) << 8) | (((insn >> 8) & 0x1U) << 10) |
                               (((insn >> 7) & 0x1U) << 6) | (((insn >> 6) & 0x1U) << 7) |
                               (((insn >> 3) & 0x7U) << 1) | (((insn >> 2) & 0x1U) << 5);
                uint32_t off = (uint32_t)sign_extend32(raw, 12);
                *out_insn = enc_j(0x6FU, 0U, off);
                return true;
            }
            case 6:
            case 7: {
                uint32_t rs1p = 8U + ((insn >> 7) & 0x7U);
                uint32_t raw = (bit12 << 8) | (((insn >> 10) & 0x3U) << 3) |
                               (((insn >> 5) & 0x3U) << 6) | (((insn >> 3) & 0x3U) << 1) |
                               (((insn >> 2) & 0x1U) << 5);
                uint32_t off = (uint32_t)sign_extend32(raw, 9);
                *out_insn = enc_b(0x63U, (f3 == 6U) ? 0U : 1U, rs1p, 0U, off);
                return true;
            }
            default:
                return false;
        }
    }

    if (quad == 2U) {
        uint32_t rd = (insn >> 7) & 0x1FU;
        uint32_t rs2 = (insn >> 2) & 0x1FU;
        uint32_t bit12 = (insn >> 12) & 0x1U;
        switch (f3) {
            case 0: {
                uint32_t shamt = (bit12 << 5) | rs2;
                *out_insn = enc_i(0x13U, rd, 1U, rd, shamt);
                return true;
            }
            case 1: {
                uint32_t uimm = (bit12 << 5) | (((insn >> 5) & 0x3U) << 3) |
                                (((insn >> 2) & 0x7U) << 6);
                *out_insn = enc_i(0x07U, rd, 3U, 2U, uimm);
                return true;
            }
            case 2: {
                if (rd == 0U) return false;
                uint32_t uimm = (bit12 << 5) | (((insn >> 4) & 0x7U) << 2) |
                                (((insn >> 2) & 0x3U) << 6);
                *out_insn = enc_i(0x03U, rd, 2U, 2U, uimm);
                return true;
            }
            case 3: {
                if (rd == 0U) return false;
                uint32_t uimm = (bit12 << 5) | (((insn >> 5) & 0x3U) << 3) |
                                (((insn >> 2) & 0x7U) << 6);
                *out_insn = enc_i(0x03U, rd, 3U, 2U, uimm);
                return true;
            }
            case 4: {
                if (bit12 == 0U) {
                    if (rs2 == 0U) {
                        if (rd == 0U) return false;
                        *out_insn = enc_i(0x67U, 0U, 0U, rd, 0U);
                        return true;
                    }
                    *out_insn = enc_r(0x33U, rd, 0U, 0U, rs2, 0x00U);
                    return true;
                } else {
                    if (rs2 == 0U) {
                        if (rd == 0U) {
                            *out_insn = 0x00100073U; /* EBREAK */
                            return true;
                        }
                        *out_insn = enc_i(0x67U, 1U, 0U, rd, 0U);
                        return true;
                    }
                    *out_insn = enc_r(0x33U, rd, 0U, rd, rs2, 0x00U);
                    return true;
                }
            }
            case 5: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 7) & 0x7U) << 6);
                *out_insn = enc_s(0x27U, 3U, 2U, rs2, uimm);
                return true;
            }
            case 6: {
                uint32_t uimm = (((insn >> 9) & 0xFU) << 2) | (((insn >> 7) & 0x3U) << 6);
                *out_insn = enc_s(0x23U, 2U, 2U, rs2, uimm);
                return true;
            }
            case 7: {
                uint32_t uimm = (((insn >> 10) & 0x7U) << 3) | (((insn >> 7) & 0x7U) << 6);
                *out_insn = enc_s(0x23U, 3U, 2U, rs2, uimm);
                return true;
            }
            default:
                return false;
        }
    }

    return false;
}

/* ============================================================================
 * RV64F / RV64D Floating-Point Unit (Exact FpUnit.java Parity)
 * ========================================================================== */

RV_INLINE uint64_t fp_box_f32_bits(uint32_t bits) {
    return RV_NAN_BOX_MASK | (uint64_t)bits;
}

RV_INLINE uint64_t fp_box_f32(float val) {
    if (isnan(val)) {
        return fp_box_f32_bits(RV_CANONICAL_NAN_F);
    }
    return fp_box_f32_bits(f32_to_bits(val));
}

RV_INLINE uint32_t fp_unbox_f32_bits(uint64_t reg) {
    if ((reg & RV_NAN_BOX_MASK) != RV_NAN_BOX_MASK) {
        return RV_CANONICAL_NAN_F;
    }
    return (uint32_t)reg;
}

RV_INLINE uint64_t fp_canon_f64(double val) {
    if (isnan(val)) {
        return RV_CANONICAL_NAN_D;
    }
    return f64_to_bits(val);
}

RV_INLINE bool fp_is_snan_f(uint32_t bits) {
    return (bits & 0x7F800000U) == 0x7F800000U &&
           (bits & 0x00400000U) == 0U &&
           (bits & 0x003FFFFFU) != 0U;
}

RV_INLINE bool fp_is_snan_d(uint64_t bits) {
    return (bits & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL &&
           (bits & 0x0008000000000000ULL) == 0ULL &&
           (bits & 0x0007FFFFFFFFFFFFULL) != 0ULL;
}

static bool fp_resolve_rm(const rv64_cpu_t *ctx, uint32_t rm, uint32_t insn,
                          uint32_t *out_rm, uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t eff = (rm == 7U) ? ((ctx->fcsr >> 5) & 0x7U) : rm;
    if (eff > 4U) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }
    *out_rm = eff;
    return true;
}

static float fp_add_f32(float a, float b, uint32_t rm) {
    if (a == 0.0f && b == 0.0f) {
        bool a_neg = (f32_to_bits(a) & RV_SIGN_MASK_F) != 0U;
        bool b_neg = (f32_to_bits(b) & RV_SIGN_MASK_F) != 0U;
        if (a_neg != b_neg) {
            return (rm == 2U) ? -0.0f : +0.0f;
        }
        return a;
    }
    float res = a + b;
    if (res == 0.0f && !isnan(a) && !isnan(b) && rm == 2U) {
        return -0.0f;
    }
    return res;
}

static double fp_add_f64(double a, double b, uint32_t rm) {
    if (a == 0.0 && b == 0.0) {
        bool a_neg = (f64_to_bits(a) & RV_SIGN_MASK_D) != 0ULL;
        bool b_neg = (f64_to_bits(b) & RV_SIGN_MASK_D) != 0ULL;
        if (a_neg != b_neg) {
            return (rm == 2U) ? -0.0 : +0.0;
        }
        return a;
    }
    double res = a + b;
    if (res == 0.0 && !isnan(a) && !isnan(b) && rm == 2U) {
        return -0.0;
    }
    return res;
}

static void fp_check_addsub_flags_f(rv64_cpu_t *ctx, uint32_t a_bits, uint32_t b_bits,
                                    float a, float b, bool is_sub) {
    if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return;
    }
    if (isinf(a) && isinf(b)) {
        bool same_sign = ((a_bits ^ b_bits) & RV_SIGN_MASK_F) == 0U;
        if (is_sub ? same_sign : !same_sign) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        }
    }
}

static void fp_check_addsub_flags_d(rv64_cpu_t *ctx, uint64_t a_bits, uint64_t b_bits,
                                    double a, double b, bool is_sub) {
    if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return;
    }
    if (isinf(a) && isinf(b)) {
        bool same_sign = ((a_bits ^ b_bits) & RV_SIGN_MASK_D) == 0ULL;
        if (is_sub ? same_sign : !same_sign) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        }
    }
}

static float fp_fma_f32(rv64_cpu_t *ctx, float a, float b, float c, uint32_t rm) {
    if (isnan(a) || isnan(b) || isnan(c)) {
        return bits_to_f32(RV_CANONICAL_NAN_F);
    }
    if ((isinf(a) && b == 0.0f) || (a == 0.0f && isinf(b))) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return bits_to_f32(RV_CANONICAL_NAN_F);
    }
    if (isinf(a) || isinf(b)) {
        float prod = a * b;
        if (isinf(c) && ((f32_to_bits(prod) ^ f32_to_bits(c)) & RV_SIGN_MASK_F) != 0U) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return bits_to_f32(RV_CANONICAL_NAN_F);
        }
        return prod;
    }
    if (isinf(c)) {
        return c;
    }
    if (a == 0.0f || b == 0.0f) {
        return fp_add_f32(a * b, c, rm);
    }
    float res = fmaf(a, b, c);
    if (res == 0.0f && ((double)a * (double)b + (double)c == 0.0)) {
        return (rm == 2U) ? -0.0f : +0.0f;
    }
    return res;
}

static double fp_fma_f64(rv64_cpu_t *ctx, double a, double b, double c, uint32_t rm) {
    if (isnan(a) || isnan(b) || isnan(c)) {
        return bits_to_f64(RV_CANONICAL_NAN_D);
    }
    if ((isinf(a) && b == 0.0) || (a == 0.0 && isinf(b))) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return bits_to_f64(RV_CANONICAL_NAN_D);
    }
    if (isinf(a) || isinf(b)) {
        double prod = a * b;
        if (isinf(c) && ((f64_to_bits(prod) ^ f64_to_bits(c)) & RV_SIGN_MASK_D) != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return bits_to_f64(RV_CANONICAL_NAN_D);
        }
        return prod;
    }
    if (isinf(c)) {
        return c;
    }
    if (a == 0.0 || b == 0.0) {
        return fp_add_f64(a * b, c, rm);
    }
    double res = fma(a, b, c);
    if (res == 0.0) {
        /* Distinguish exact cancellation from underflow to signed zero */
        if (a * b == -c) {
            return (rm == 2U) ? -0.0 : +0.0;
        }
    }
    return res;
}

static uint32_t fp_minmax_f32(rv64_cpu_t *ctx, uint32_t a_bits, uint32_t b_bits, bool is_max) {
    if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
    }
    float a = bits_to_f32(a_bits);
    float b = bits_to_f32(b_bits);
    bool a_nan = isnan(a);
    bool b_nan = isnan(b);
    if (a_nan && b_nan) return RV_CANONICAL_NAN_F;
    if (a_nan) return b_bits;
    if (b_nan) return a_bits;
    if (a == 0.0f && b == 0.0f) {
        if (is_max) {
            return ((a_bits & RV_SIGN_MASK_F) == 0U) ? a_bits : b_bits;
        }
        return ((a_bits & RV_SIGN_MASK_F) != 0U) ? a_bits : b_bits;
    }
    if (is_max) {
        return (a > b) ? a_bits : b_bits;
    }
    return (a < b) ? a_bits : b_bits;
}

static uint64_t fp_minmax_f64(rv64_cpu_t *ctx, uint64_t a_bits, uint64_t b_bits, bool is_max) {
    if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
    }
    double a = bits_to_f64(a_bits);
    double b = bits_to_f64(b_bits);
    bool a_nan = isnan(a);
    bool b_nan = isnan(b);
    if (a_nan && b_nan) return RV_CANONICAL_NAN_D;
    if (a_nan) return b_bits;
    if (b_nan) return a_bits;
    if (a == 0.0 && b == 0.0) {
        if (is_max) {
            return ((a_bits & RV_SIGN_MASK_D) == 0ULL) ? a_bits : b_bits;
        }
        return ((a_bits & RV_SIGN_MASK_D) != 0ULL) ? a_bits : b_bits;
    }
    if (is_max) {
        return (a > b) ? a_bits : b_bits;
    }
    return (a < b) ? a_bits : b_bits;
}

static double fp_round_to_integral(double v, uint32_t rm) {
    if (isinf(v) || isnan(v)) {
        return v;
    }
    /* All doubles with |v| >= 2^52 are already exact integers */
    if (fabs(v) >= 4503599627370496.0) {
        return v;
    }
    switch (rm) {
        case 0: { /* RNE (round to nearest, ties to even — independent of FPU rounding mode) */
            double fl = floor(v);
            double diff = v - fl;
            if (diff > 0.5) return fl + 1.0;
            if (diff < 0.5) return fl;
            return (((int64_t)fl & 1LL) == 0LL) ? fl : (fl + 1.0);
        }
        case 1: /* RTZ */
            return (v >= 0.0) ? floor(v) : ceil(v);
        case 2: /* RDN */
            return floor(v);
        case 3: /* RUP */
            return ceil(v);
        case 4: { /* RMM (round to nearest, ties away from zero) */
            if (v >= 0.0) {
                double fl = floor(v);
                return (v - fl >= 0.5) ? (fl + 1.0) : fl;
            }
            double ce = ceil(v);
            return (ce - v >= 0.5) ? (ce - 1.0) : ce;
        }
        default: {
            double fl = floor(v);
            double diff = v - fl;
            if (diff > 0.5) return fl + 1.0;
            if (diff < 0.5) return fl;
            return (((int64_t)fl & 1LL) == 0LL) ? fl : (fl + 1.0);
        }
    }
}

static bool fp_convert_to_int(rv64_cpu_t *ctx, double v, uint32_t rs2, uint32_t rm, uint32_t insn,
                              uint64_t *out_val, uint64_t *trap_cause, uint64_t *trap_tval) {
    switch (rs2) {
        case 0: { /* W: signed 32-bit, sign-extended to 64 */
            if (isnan(v)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)(int64_t)INT32_MAX;
                return true;
            }
            double r = fp_round_to_integral(v, rm);
            if (r >= 2147483648.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)(int64_t)INT32_MAX;
                return true;
            }
            if (r < -2147483648.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)(int64_t)INT32_MIN;
                return true;
            }
            if (r != v) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            }
            *out_val = (uint64_t)(int64_t)(int32_t)r;
            return true;
        }
        case 1: { /* WU: unsigned 32-bit, sign-extended from bit 31 to 64 */
            if (isnan(v)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = UINT64_MAX;
                return true;
            }
            double r = fp_round_to_integral(v, rm);
            if (r >= 4294967296.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = UINT64_MAX;
                return true;
            }
            if (r < 0.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = 0ULL;
                return true;
            }
            if (r != v) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            }
            *out_val = sext32_to_64((uint32_t)(uint64_t)r);
            return true;
        }
        case 2: { /* L: signed 64-bit */
            if (isnan(v)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)INT64_MAX;
                return true;
            }
            double r = fp_round_to_integral(v, rm);
            if (r >= 9223372036854775808.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)INT64_MAX;
                return true;
            }
            if (r < -9223372036854775808.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = (uint64_t)INT64_MIN;
                return true;
            }
            if (r != v) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            }
            *out_val = (uint64_t)(int64_t)r;
            return true;
        }
        case 3: { /* LU: unsigned 64-bit */
            if (isnan(v)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = UINT64_MAX;
                return true;
            }
            double r = fp_round_to_integral(v, rm);
            if (r >= 18446744073709551616.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = UINT64_MAX;
                return true;
            }
            if (r < 0.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                *out_val = 0ULL;
                return true;
            }
            if (r != v) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            }
            *out_val = (uint64_t)r;
            return true;
        }
        default:
            *trap_cause = RV_CAUSE_ILLEGAL_INSN;
            *trap_tval = (uint64_t)insn;
            return false;
    }
}

static uint64_t fp_classify_f32(uint32_t bits) {
    bool neg = (bits & RV_SIGN_MASK_F) != 0U;
    uint32_t exp = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;

    if (exp == 0xFFU) {
        if (frac == 0U) return neg ? (1ULL << 0) : (1ULL << 7);
        return ((frac & 0x400000U) != 0U) ? (1ULL << 9) : (1ULL << 8);
    }
    if (exp == 0U) {
        if (frac == 0U) return neg ? (1ULL << 3) : (1ULL << 4);
        return neg ? (1ULL << 2) : (1ULL << 5);
    }
    return neg ? (1ULL << 1) : (1ULL << 6);
}

static uint64_t fp_classify_f64(uint64_t bits) {
    bool neg = (bits & RV_SIGN_MASK_D) != 0ULL;
    uint32_t exp = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;

    if (exp == 0x7FFU) {
        if (frac == 0ULL) return neg ? (1ULL << 0) : (1ULL << 7);
        return ((frac & 0x0008000000000000ULL) != 0ULL) ? (1ULL << 9) : (1ULL << 8);
    }
    if (exp == 0U) {
        if (frac == 0ULL) return neg ? (1ULL << 3) : (1ULL << 4);
        return neg ? (1ULL << 2) : (1ULL << 5);
    }
    return neg ? (1ULL << 1) : (1ULL << 6);
}

static bool execute_fma(rv64_cpu_t *ctx, uint32_t opcode, uint32_t insn,
                        uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_fp_enabled(ctx)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }

    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t rm;
    if (!fp_resolve_rm(ctx, (insn >> 12) & 0x7U, insn, &rm, trap_cause, trap_tval)) {
        return false;
    }
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t fmt = (insn >> 25) & 0x3U;
    uint32_t rs3 = (insn >> 27) & 0x1FU;

    bool neg_prod = (opcode == 0x4BU || opcode == 0x4FU);
    bool neg_add = (opcode == 0x47U || opcode == 0x4FU);

    if (fmt == 0U) {
        uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
        uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
        uint32_t c_bits = fp_unbox_f32_bits(ctx->fregs[rs3]);
        if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits) || fp_is_snan_f(c_bits)) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        }
        float a = bits_to_f32(neg_prod ? (a_bits ^ RV_SIGN_MASK_F) : a_bits);
        float b = bits_to_f32(b_bits);
        float c = bits_to_f32(neg_add ? (c_bits ^ RV_SIGN_MASK_F) : c_bits);
        float res = fp_fma_f32(ctx, a, b, c, rm);
        ctx->fregs[rd] = fp_box_f32(res);
        csr_mark_fp_dirty(ctx);
        return true;
    } else if (fmt == 1U) {
        uint64_t a_bits = ctx->fregs[rs1];
        uint64_t b_bits = ctx->fregs[rs2];
        uint64_t c_bits = ctx->fregs[rs3];
        if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits) || fp_is_snan_d(c_bits)) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        }
        double a = bits_to_f64(neg_prod ? (a_bits ^ RV_SIGN_MASK_D) : a_bits);
        double b = bits_to_f64(b_bits);
        double c = bits_to_f64(neg_add ? (c_bits ^ RV_SIGN_MASK_D) : c_bits);
        double res = fp_fma_f64(ctx, a, b, c, rm);
        ctx->fregs[rd] = fp_canon_f64(res);
        csr_mark_fp_dirty(ctx);
        return true;
    }

    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_op_fp(rv64_cpu_t *ctx, uint32_t insn,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_fp_enabled(ctx)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }

    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t f3 = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t f7 = (insn >> 25) & 0x7FU;
    uint32_t rm;

    switch (f7) {
        case 0x00: { /* FADD.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            fp_check_addsub_flags_f(ctx, a_bits, b_bits, a, b, false);
            ctx->fregs[rd] = fp_box_f32(fp_add_f32(a, b, rm));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x01: { /* FADD.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            fp_check_addsub_flags_d(ctx, a_bits, b_bits, a, b, false);
            ctx->fregs[rd] = fp_canon_f64(fp_add_f64(a, b, rm));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x04: { /* FSUB.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            fp_check_addsub_flags_f(ctx, a_bits, b_bits, a, b, true);
            ctx->fregs[rd] = fp_box_f32(fp_add_f32(a, bits_to_f32(b_bits ^ RV_SIGN_MASK_F), rm));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x05: { /* FSUB.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            fp_check_addsub_flags_d(ctx, a_bits, b_bits, a, b, true);
            ctx->fregs[rd] = fp_canon_f64(fp_add_f64(a, bits_to_f64(b_bits ^ RV_SIGN_MASK_D), rm));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x08: { /* FMUL.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits) ||
                (isinf(a) && b == 0.0f) || (a == 0.0f && isinf(b))) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            ctx->fregs[rd] = fp_box_f32(a * b);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x09: { /* FMUL.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits) ||
                (isinf(a) && b == 0.0) || (a == 0.0 && isinf(b))) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            ctx->fregs[rd] = fp_canon_f64(a * b);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x0C: { /* FDIV.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits) ||
                (a == 0.0f && b == 0.0f) || (isinf(a) && isinf(b))) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            } else if (b == 0.0f && !isnan(a) && !isinf(a)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
            }
            ctx->fregs[rd] = fp_box_f32(a / b);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x0D: { /* FDIV.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits) ||
                (a == 0.0 && b == 0.0) || (isinf(a) && isinf(b))) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            } else if (b == 0.0 && !isnan(a) && !isinf(a)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
            }
            ctx->fregs[rd] = fp_canon_f64(a / b);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x2C: { /* FSQRT.S */
            if (rs2 != 0U) goto illegal;
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            float a = bits_to_f32(a_bits);
            if (fp_is_snan_f(a_bits) || a < 0.0f) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            float res = (a_bits == RV_SIGN_MASK_F) ? -0.0f : (float)sqrt((double)a);
            ctx->fregs[rd] = fp_box_f32(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x2D: { /* FSQRT.D */
            if (rs2 != 0U) goto illegal;
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            double a = bits_to_f64(a_bits);
            if (fp_is_snan_d(a_bits) || a < 0.0) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            double res = (a_bits == RV_SIGN_MASK_D) ? -0.0 : sqrt(a);
            ctx->fregs[rd] = fp_canon_f64(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x10: { /* FSGNJ.S / FSGNJN.S / FSGNJX.S */
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            uint32_t res;
            if (f3 == 0U) res = (a_bits & ~RV_SIGN_MASK_F) | (b_bits & RV_SIGN_MASK_F);
            else if (f3 == 1U) res = (a_bits & ~RV_SIGN_MASK_F) | ((~b_bits) & RV_SIGN_MASK_F);
            else if (f3 == 2U) res = a_bits ^ (b_bits & RV_SIGN_MASK_F);
            else goto illegal;
            ctx->fregs[rd] = fp_box_f32_bits(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x11: { /* FSGNJ.D / FSGNJN.D / FSGNJX.D */
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            uint64_t res;
            if (f3 == 0U) res = (a_bits & ~RV_SIGN_MASK_D) | (b_bits & RV_SIGN_MASK_D);
            else if (f3 == 1U) res = (a_bits & ~RV_SIGN_MASK_D) | ((~b_bits) & RV_SIGN_MASK_D);
            else if (f3 == 2U) res = a_bits ^ (b_bits & RV_SIGN_MASK_D);
            else goto illegal;
            ctx->fregs[rd] = res;
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x14: { /* FMIN.S / FMAX.S */
            if (f3 != 0U && f3 != 1U) goto illegal;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            ctx->fregs[rd] = fp_box_f32_bits(fp_minmax_f32(ctx, a_bits, b_bits, f3 == 1U));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x15: { /* FMIN.D / FMAX.D */
            if (f3 != 0U && f3 != 1U) goto illegal;
            ctx->fregs[rd] = fp_minmax_f64(ctx, ctx->fregs[rs1], ctx->fregs[rs2], f3 == 1U);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x20: { /* FCVT.S.D */
            if (rs2 != 1U) goto illegal;
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t a_bits = ctx->fregs[rs1];
            if (fp_is_snan_d(a_bits)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            ctx->fregs[rd] = fp_box_f32((float)bits_to_f64(a_bits));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x21: { /* FCVT.D.S */
            if (rs2 != 0U) goto illegal;
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            if (fp_is_snan_f(a_bits)) {
                csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            }
            ctx->fregs[rd] = fp_canon_f64((double)bits_to_f32(a_bits));
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x50: { /* FLE.S / FLT.S / FEQ.S */
            uint32_t a_bits = fp_unbox_f32_bits(ctx->fregs[rs1]);
            uint32_t b_bits = fp_unbox_f32_bits(ctx->fregs[rs2]);
            float a = bits_to_f32(a_bits);
            float b = bits_to_f32(b_bits);
            bool a_nan = isnan(a);
            bool b_nan = isnan(b);
            uint64_t res;
            if (f3 == 0U) {
                if (a_nan || b_nan) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); res = 0ULL; }
                else res = (a <= b) ? 1ULL : 0ULL;
            } else if (f3 == 1U) {
                if (a_nan || b_nan) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); res = 0ULL; }
                else res = (a < b) ? 1ULL : 0ULL;
            } else if (f3 == 2U) {
                if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                res = (!a_nan && !b_nan && a == b) ? 1ULL : 0ULL;
            } else {
                goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            return true;
        }
        case 0x51: { /* FLE.D / FLT.D / FEQ.D */
            uint64_t a_bits = ctx->fregs[rs1];
            uint64_t b_bits = ctx->fregs[rs2];
            double a = bits_to_f64(a_bits);
            double b = bits_to_f64(b_bits);
            bool a_nan = isnan(a);
            bool b_nan = isnan(b);
            uint64_t res;
            if (f3 == 0U) {
                if (a_nan || b_nan) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); res = 0ULL; }
                else res = (a <= b) ? 1ULL : 0ULL;
            } else if (f3 == 1U) {
                if (a_nan || b_nan) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); res = 0ULL; }
                else res = (a < b) ? 1ULL : 0ULL;
            } else if (f3 == 2U) {
                if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                res = (!a_nan && !b_nan && a == b) ? 1ULL : 0ULL;
            } else {
                goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            return true;
        }
        case 0x60: { /* FCVT.{W,WU,L,LU}.S */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            double v = (double)bits_to_f32(fp_unbox_f32_bits(ctx->fregs[rs1]));
            uint64_t res;
            if (!fp_convert_to_int(ctx, v, rs2, rm, insn, &res, trap_cause, trap_tval)) return false;
            if (rd != 0U) ctx->regs[rd] = res;
            return true;
        }
        case 0x61: { /* FCVT.{W,WU,L,LU}.D */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            double v = bits_to_f64(ctx->fregs[rs1]);
            uint64_t res;
            if (!fp_convert_to_int(ctx, v, rs2, rm, insn, &res, trap_cause, trap_tval)) return false;
            if (rd != 0U) ctx->regs[rd] = res;
            return true;
        }
        case 0x68: { /* FCVT.S.{W,WU,L,LU} */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t src = ctx->regs[rs1];
            float res;
            switch (rs2) {
                case 0: res = (float)(int32_t)src; break;
                case 1: res = (float)(uint32_t)src; break;
                case 2: res = (float)(int64_t)src; break;
                case 3: res = (float)(uint64_t)src; break;
                default: goto illegal;
            }
            ctx->fregs[rd] = fp_box_f32(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x69: { /* FCVT.D.{W,WU,L,LU} */
            if (!fp_resolve_rm(ctx, f3, insn, &rm, trap_cause, trap_tval)) return false;
            uint64_t src = ctx->regs[rs1];
            double res;
            switch (rs2) {
                case 0: res = (double)(int32_t)src; break;
                case 1: res = (double)(uint32_t)src; break;
                case 2: res = (double)(int64_t)src; break;
                case 3: res = (double)(uint64_t)src; break;
                default: goto illegal;
            }
            ctx->fregs[rd] = fp_canon_f64(res);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x70: { /* FMV.X.W / FCLASS.S */
            if (rs2 != 0U) goto illegal;
            if (f3 == 0U) {
                if (rd != 0U) ctx->regs[rd] = sext32_to_64((uint32_t)ctx->fregs[rs1]);
                return true;
            } else if (f3 == 1U) {
                if (rd != 0U) ctx->regs[rd] = fp_classify_f32(fp_unbox_f32_bits(ctx->fregs[rs1]));
                return true;
            }
            goto illegal;
        }
        case 0x71: { /* FMV.X.D / FCLASS.D */
            if (rs2 != 0U) goto illegal;
            if (f3 == 0U) {
                if (rd != 0U) ctx->regs[rd] = ctx->fregs[rs1];
                return true;
            } else if (f3 == 1U) {
                if (rd != 0U) ctx->regs[rd] = fp_classify_f64(ctx->fregs[rs1]);
                return true;
            }
            goto illegal;
        }
        case 0x78: { /* FMV.W.X */
            if (rs2 != 0U || f3 != 0U) goto illegal;
            ctx->fregs[rd] = fp_box_f32_bits((uint32_t)ctx->regs[rs1]);
            csr_mark_fp_dirty(ctx);
            return true;
        }
        case 0x79: { /* FMV.D.X */
            if (rs2 != 0U || f3 != 0U) goto illegal;
            ctx->fregs[rd] = ctx->regs[rs1];
            csr_mark_fp_dirty(ctx);
            return true;
        }
        default:
            goto illegal;
    }

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

/* ============================================================================
 * Instruction Immediates & Core RV64IMACFD Execution
 * ========================================================================== */

RV_INLINE uint64_t imm_i(uint32_t insn) {
    return (uint64_t)(int64_t)sign_extend32(insn >> 20, 12);
}

RV_INLINE uint64_t imm_s(uint32_t insn) {
    uint32_t raw = ((insn >> 7) & 0x1FU) | (((insn >> 25) & 0x7FU) << 5);
    return (uint64_t)(int64_t)sign_extend32(raw, 12);
}

RV_INLINE uint64_t imm_b(uint32_t insn) {
    uint32_t raw = (((insn >> 31) & 1U) << 12) | (((insn >> 7) & 1U) << 11) |
                   (((insn >> 25) & 0x3FU) << 5) | (((insn >> 8) & 0xFU) << 1);
    return (uint64_t)(int64_t)sign_extend32(raw, 13);
}

RV_INLINE uint64_t imm_j(uint32_t insn) {
    uint32_t raw = (((insn >> 31) & 1U) << 20) | (((insn >> 12) & 0xFFU) << 12) |
                   (((insn >> 20) & 1U) << 11) | (((insn >> 21) & 0x3FFU) << 1);
    return (uint64_t)(int64_t)sign_extend32(raw, 21);
}

enum {
    STEP_OK         = 0,
    STEP_TRAP       = 1,
    STEP_ECALL      = 2,
    STEP_SBI_ECALL  = 3,
    STEP_WFI        = 4,
    STEP_MMIO_READ  = 5,
    STEP_MMIO_WRITE = 6
};

/*
 * Performs a guest load of width 1/2/4/8 bytes at virtual address `va`.
 * Returns STEP_OK (storing value into *out_val), STEP_TRAP, or STEP_MMIO_READ.
 */
RV_INLINE int guest_load(rv64_cpu_t *ctx, uint64_t va, int width, bool is_signed, bool is_fp,
                         uint32_t rd, uint64_t next_pc, uint64_t *out_val,
                         uint64_t *trap_cause, uint64_t *trap_tval) {
    bool xlate = needs_data_translation(ctx);
    uint64_t pa = va;
    uint8_t *hp = NULL;

    if (xlate) {
        uint32_t page_off = (uint32_t)(va & 0xFFFULL);
        if (RV_LIKELY(page_off <= (uint32_t)(4096 - width))) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, trap_cause, trap_tval))) {
                return STEP_TRAP;
            }
            if (RV_LIKELY(hp != NULL)) {
                uint64_t raw;
                switch (width) {
                    case 1: raw = hp[page_off]; break;
                    case 2: raw = read_le16(hp + page_off); break;
                    case 4: raw = read_le32(hp + page_off); break;
                    default: raw = read_le64(hp + page_off); break;
                }
                *out_val = raw;
                return STEP_OK;
            }
        } else {
            /* Cross-4KiB-page virtual load */
            uint64_t pas[8];
            bool all_ram = true;
            bool all_vram = (ctx->vram_pixels != NULL);
            bool all_fast = true;
            for (int i = 0; i < width; i++) {
                if (RV_UNLIKELY(!mmu_translate(ctx, va + (uint64_t)i, RV_ACC_LOAD, &pas[i], NULL, trap_cause, trap_tval))) {
                    return STEP_TRAP;
                }
                bool in_ram = ram_in_bounds(ctx, pas[i], 1ULL);
                bool in_vram = vram_in_bounds(ctx, pas[i], 1ULL);
                if (!in_ram) {
                    all_ram = false;
                }
                if (all_vram && !in_vram) {
                    all_vram = false;
                }
                if (!in_ram && !in_vram && pflash_resolve_read_page(ctx, pas[i] & ~0xFFFULL) == NULL) {
                    all_fast = false;
                }
            }
            if (all_ram) {
                uint64_t raw = 0ULL;
                for (int i = 0; i < width; i++) {
                    raw |= ((uint64_t)ram_read_u8_off(ctx, pas[i] - ctx->ram_base)) << (i * 8);
                }
                *out_val = raw;
                return STEP_OK;
            }
            if (all_vram) {
                uint64_t raw = 0ULL;
                for (int i = 0; i < width; i++) {
                    raw |= vram_read(ctx, pas[i] - ctx->vram_base, 1) << (i * 8);
                }
                *out_val = raw;
                return STEP_OK;
            }
            if (all_fast) {
                uint64_t raw = 0ULL;
                for (int i = 0; i < width; i++) {
                    uint8_t b;
                    if (ram_in_bounds(ctx, pas[i], 1ULL)) {
                        b = ram_read_u8_off(ctx, pas[i] - ctx->ram_base);
                    } else if (vram_in_bounds(ctx, pas[i], 1ULL)) {
                        b = (uint8_t)vram_read(ctx, pas[i] - ctx->vram_base, 1);
                    } else {
                        const uint8_t *pf_pg = pflash_resolve_read_page(ctx, pas[i] & ~0xFFFULL);
                        b = pf_pg[pas[i] & 0xFFFULL];
                    }
                    raw |= ((uint64_t)b) << (i * 8);
                }
                *out_val = raw;
                return STEP_OK;
            }
            /* Check if contiguous MMIO */
            bool contiguous = true;
            for (int i = 1; i < width; i++) {
                if (pas[i] != pas[0] + (uint64_t)i) {
                    contiguous = false;
                    break;
                }
            }
            if (!contiguous) {
                *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
                *trap_tval = pas[0];
                return STEP_TRAP;
            }
            pa = pas[0];
            goto mmio_handoff;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        uint64_t off = pa - ctx->ram_base;
        switch (width) {
            case 1: *out_val = ram_read_u8_off(ctx, off); break;
            case 2: *out_val = ram_read_u16_off(ctx, off); break;
            case 4: *out_val = ram_read_u32_off(ctx, off); break;
            default: *out_val = ram_read_u64_off(ctx, off); break;
        }
        return STEP_OK;
    }

    if (vram_in_bounds(ctx, pa, (uint64_t)width)) {
        *out_val = vram_read(ctx, pa - ctx->vram_base, width);
        return STEP_OK;
    }

    {
        uint64_t pf_val = 0ULL;
        if (pflash_read_phys(ctx, pa, width, &pf_val)) {
            *out_val = pf_val;
            return STEP_OK;
        }
    }

mmio_handoff:
    ctx->mmio_pending = 1;
    ctx->mmio_is_write = 0;
    ctx->mmio_rd = (int32_t)rd;
    ctx->mmio_is_fp = is_fp ? 1 : 0;
    ctx->mmio_is_signed = is_signed ? 1 : 0;
    ctx->mmio_width = width;
    ctx->mmio_next_pc = next_pc;
    ctx->mmio_va = va;
    ctx->mmio_phys_addr = pa;
    ctx->mmio_write_val = 0ULL;
    return STEP_MMIO_READ;
}

/*
 * Performs a guest store of width 1/2/4/8 bytes at virtual address `va`.
 * Returns STEP_OK, STEP_TRAP, or STEP_MMIO_WRITE.
 */
RV_INLINE int guest_store(rv64_cpu_t *ctx, uint64_t va, int width, uint64_t val, uint64_t next_pc,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    bool xlate = needs_data_translation(ctx);
    uint64_t pa = va;
    uint8_t *hp = NULL;

    if (xlate) {
        uint32_t page_off = (uint32_t)(va & 0xFFFULL);
        if (RV_LIKELY(page_off <= (uint32_t)(4096 - width))) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, trap_cause, trap_tval))) {
                return STEP_TRAP;
            }
            if (RV_LIKELY(hp != NULL)) {
                invalidate_reservation(ctx, pa, (uint64_t)width);
                switch (width) {
                    case 1: hp[page_off] = (uint8_t)val; break;
                    case 2: write_le16(hp + page_off, (uint16_t)val); break;
                    case 4: write_le32(hp + page_off, (uint32_t)val); break;
                    default: write_le64(hp + page_off, val); break;
                }
                rv64_jit_smc_write_range(ctx, pa - ctx->ram_base, (uint32_t)width);
                return STEP_OK;
            }
        } else {
            /* Translate all byte addresses first so second-page fault leaves memory unmodified */
            uint64_t pas[8];
            bool all_ram = true;
            bool all_vram = (ctx->vram_pixels != NULL);
            for (int i = 0; i < width; i++) {
                if (RV_UNLIKELY(!mmu_translate(ctx, va + (uint64_t)i, RV_ACC_STORE, &pas[i], NULL, trap_cause, trap_tval))) {
                    return STEP_TRAP;
                }
                if (!ram_in_bounds(ctx, pas[i], 1ULL)) {
                    all_ram = false;
                }
                if (all_vram && !vram_in_bounds(ctx, pas[i], 1ULL)) {
                    all_vram = false;
                }
            }
            if (all_ram) {
                for (int i = 0; i < width; i++) {
                    invalidate_reservation(ctx, pas[i], 1ULL);
                    ram_write_u8_off(ctx, pas[i] - ctx->ram_base,
                                     (uint8_t)((val >> (i * 8)) & 0xFFULL));
                }
                return STEP_OK;
            }
            if (all_vram) {
                for (int i = 0; i < width; i++) {
                    invalidate_reservation(ctx, pas[i], 1ULL);
                    vram_write(ctx, pas[i] - ctx->vram_base, 1, (val >> (i * 8)) & 0xFFULL);
                }
                return STEP_OK;
            }
            bool contiguous = true;
            for (int i = 1; i < width; i++) {
                if (pas[i] != pas[0] + (uint64_t)i) {
                    contiguous = false;
                    break;
                }
            }
            if (!contiguous) {
                *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                *trap_tval = pas[0];
                return STEP_TRAP;
            }
            pa = pas[0];
            goto mmio_handoff;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        invalidate_reservation(ctx, pa, (uint64_t)width);
        uint64_t off = pa - ctx->ram_base;
        switch (width) {
            case 1: ram_write_u8_off(ctx, off, (uint8_t)val); break;
            case 2: ram_write_u16_off(ctx, off, (uint16_t)val); break;
            case 4: ram_write_u32_off(ctx, off, (uint32_t)val); break;
            default: ram_write_u64_off(ctx, off, val); break;
        }
        return STEP_OK;
    }

    if (vram_in_bounds(ctx, pa, (uint64_t)width)) {
        invalidate_reservation(ctx, pa, (uint64_t)width);
        vram_write(ctx, pa - ctx->vram_base, width, val);
        return STEP_OK;
    }

mmio_handoff:
    invalidate_reservation(ctx, pa, (uint64_t)width);
    ctx->mmio_pending = 1;
    ctx->mmio_is_write = 1;
    ctx->mmio_rd = 0;
    ctx->mmio_is_fp = 0;
    ctx->mmio_is_signed = 0;
    ctx->mmio_width = width;
    ctx->mmio_next_pc = next_pc;
    ctx->mmio_va = va;
    ctx->mmio_phys_addr = pa;
    ctx->mmio_write_val = val;
    return STEP_MMIO_WRITE;
}

static bool execute_atomic(rv64_cpu_t *ctx, uint32_t insn, uint32_t rd, uint32_t f3,
                           uint32_t rs1, uint32_t rs2,
                           uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t f5 = (insn >> 27) & 0x1FU;

    /* Validate RV64A encoding before alignment or translation (RISC-V Priv Spec trap priority). */
    if (f3 != 2U && f3 != 3U) {
        goto illegal;
    }
    bool is_lr = (f5 == 0x02U);
    bool is_sc = (f5 == 0x03U);
    if (is_lr) {
        if (rs2 != 0U) {
            goto illegal;
        }
    } else if (!is_sc &&
               f5 != 0x01U && f5 != 0x00U && f5 != 0x04U &&
               f5 != 0x0CU && f5 != 0x08U && f5 != 0x10U &&
               f5 != 0x14U && f5 != 0x18U && f5 != 0x1CU) {
        goto illegal;
    }

    uint64_t addr = ctx->regs[rs1];
    bool xlate = needs_data_translation(ctx);

    if (f3 == 2U) { /* 32-bit .W */
        if ((addr & 3ULL) != 0ULL) {
            *trap_cause = is_lr ? RV_CAUSE_LOAD_MISALIGNED : RV_CAUSE_STORE_MISALIGNED;
            *trap_tval = addr;
            return false;
        }
        if (is_lr) { /* LR.W */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_LOAD, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            if (!ram_in_bounds(ctx, pa, 4ULL)) {
                *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
                *trap_tval = pa;
                return false;
            }
            uint32_t val = ram_read_u32_off(ctx, pa - ctx->ram_base);
            ctx->res_valid = 1;
            ctx->res_addr = pa;
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(val);
            return true;
        }
        if (is_sc) { /* SC.W */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
            ctx->res_valid = 0;
            if (ok) {
                if (!ram_in_bounds(ctx, pa, 4ULL)) {
                    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                    *trap_tval = pa;
                    return false;
                }
                ram_write_u32_off(ctx, pa - ctx->ram_base, (uint32_t)ctx->regs[rs2]);
                if (rd != 0U) ctx->regs[rd] = 0ULL;
            } else {
                if (rd != 0U) ctx->regs[rd] = 1ULL;
            }
            return true;
        }
        uint64_t pa = addr;
        if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
            return false;
        }
        if (!ram_in_bounds(ctx, pa, 4ULL)) {
            *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
            *trap_tval = pa;
            return false;
        }
        uint64_t off = pa - ctx->ram_base;
        uint32_t old_u = ram_read_u32_off(ctx, off);
        uint32_t src_u = (uint32_t)ctx->regs[rs2];
        int32_t old_s = (int32_t)old_u;
        int32_t src_s = (int32_t)src_u;
        uint32_t new_u;
        switch (f5) {
            case 0x01: new_u = src_u; break;
            case 0x00: new_u = old_u + src_u; break;
            case 0x04: new_u = old_u ^ src_u; break;
            case 0x0C: new_u = old_u & src_u; break;
            case 0x08: new_u = old_u | src_u; break;
            case 0x10: new_u = (old_s < src_s) ? old_u : src_u; break;
            case 0x14: new_u = (old_s > src_s) ? old_u : src_u; break;
            case 0x18: new_u = (old_u < src_u) ? old_u : src_u; break;
            case 0x1C: new_u = (old_u > src_u) ? old_u : src_u; break;
            default: goto illegal;
        }
        invalidate_reservation(ctx, pa, 4ULL);
        ram_write_u32_off(ctx, off, new_u);
        if (rd != 0U) ctx->regs[rd] = sext32_to_64(old_u);
        return true;
    } else { /* 64-bit .D */
        if ((addr & 7ULL) != 0ULL) {
            *trap_cause = is_lr ? RV_CAUSE_LOAD_MISALIGNED : RV_CAUSE_STORE_MISALIGNED;
            *trap_tval = addr;
            return false;
        }
        if (is_lr) { /* LR.D */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_LOAD, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            if (!ram_in_bounds(ctx, pa, 8ULL)) {
                *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
                *trap_tval = pa;
                return false;
            }
            uint64_t val = ram_read_u64_off(ctx, pa - ctx->ram_base);
            ctx->res_valid = 1;
            ctx->res_addr = pa;
            if (rd != 0U) ctx->regs[rd] = val;
            return true;
        }
        if (is_sc) { /* SC.D */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
            ctx->res_valid = 0;
            if (ok) {
                if (!ram_in_bounds(ctx, pa, 8ULL)) {
                    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                    *trap_tval = pa;
                    return false;
                }
                ram_write_u64_off(ctx, pa - ctx->ram_base, ctx->regs[rs2]);
                if (rd != 0U) ctx->regs[rd] = 0ULL;
            } else {
                if (rd != 0U) ctx->regs[rd] = 1ULL;
            }
            return true;
        }
        uint64_t pa = addr;
        if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
            return false;
        }
        if (!ram_in_bounds(ctx, pa, 8ULL)) {
            *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
            *trap_tval = pa;
            return false;
        }
        uint64_t off = pa - ctx->ram_base;
        uint64_t old_u = ram_read_u64_off(ctx, off);
        uint64_t src_u = ctx->regs[rs2];
        int64_t old_s = (int64_t)old_u;
        int64_t src_s = (int64_t)src_u;
        uint64_t new_u;
        switch (f5) {
            case 0x01: new_u = src_u; break;
            case 0x00: new_u = old_u + src_u; break;
            case 0x04: new_u = old_u ^ src_u; break;
            case 0x0C: new_u = old_u & src_u; break;
            case 0x08: new_u = old_u | src_u; break;
            case 0x10: new_u = (old_s < src_s) ? old_u : src_u; break;
            case 0x14: new_u = (old_s > src_s) ? old_u : src_u; break;
            case 0x18: new_u = (old_u < src_u) ? old_u : src_u; break;
            case 0x1C: new_u = (old_u > src_u) ? old_u : src_u; break;
            default: goto illegal;
        }
        invalidate_reservation(ctx, pa, 8ULL);
        ram_write_u64_off(ctx, off, new_u);
        if (rd != 0U) ctx->regs[rd] = old_u;
        return true;
    }

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_csr(rv64_cpu_t *ctx, uint32_t insn, uint32_t rd, uint32_t f3, uint32_t rs1,
                        uint64_t *trap_cause, uint64_t *trap_tval) {
    int csr = (int)((insn >> 20) & 0xFFFU);
    bool wrote = false;
    uint64_t old_val = 0ULL;

    switch (f3) {
        case 1: { /* CSRRW */
            uint64_t src = ctx->regs[rs1];
            if (rd != 0U) {
                if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            }
            if (!csr_write(ctx, csr, src, ctx->privilege, trap_cause, trap_tval)) goto illegal;
            wrote = true;
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 2: { /* CSRRS */
            uint64_t src = ctx->regs[rs1];
            if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            if (rs1 != 0U) {
                if (!csr_write(ctx, csr, old_val | src, ctx->privilege, trap_cause, trap_tval)) goto illegal;
                wrote = true;
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 3: { /* CSRRC */
            uint64_t src = ctx->regs[rs1];
            if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            if (rs1 != 0U) {
                if (!csr_write(ctx, csr, old_val & ~src, ctx->privilege, trap_cause, trap_tval)) goto illegal;
                wrote = true;
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 5: { /* CSRRWI */
            uint64_t zimm = (uint64_t)(rs1 & 0x1FU);
            if (rd != 0U) {
                if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            }
            if (!csr_write(ctx, csr, zimm, ctx->privilege, trap_cause, trap_tval)) goto illegal;
            wrote = true;
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 6: { /* CSRRSI */
            uint64_t zimm = (uint64_t)(rs1 & 0x1FU);
            if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            if (zimm != 0ULL) {
                if (!csr_write(ctx, csr, old_val | zimm, ctx->privilege, trap_cause, trap_tval)) goto illegal;
                wrote = true;
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        case 7: { /* CSRRCI */
            uint64_t zimm = (uint64_t)(rs1 & 0x1FU);
            if (!csr_read(ctx, csr, ctx->privilege, &old_val, trap_cause, trap_tval)) goto illegal;
            if (zimm != 0ULL) {
                if (!csr_write(ctx, csr, old_val & ~zimm, ctx->privilege, trap_cause, trap_tval)) goto illegal;
                wrote = true;
            }
            if (rd != 0U) ctx->regs[rd] = old_val;
            break;
        }
        default:
            *trap_cause = RV_CAUSE_ILLEGAL_INSN;
            goto illegal;
    }

    if (wrote && csr == RV_CSR_SATP) {
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
    return true;

illegal:
    /* Privileged spec §3.1.16 / §4.1.9: mtval/stval holds the faulting instruction encoding
     * (required by Linux riscv_v_first_use_handler() on lazy VS=Off CSR accesses such as vlenb). */
    if (*trap_cause == RV_CAUSE_ILLEGAL_INSN) {
        *trap_tval = (uint64_t)insn;
    }
    return false;
}

/* ============================================================================
 * RVV 1.0 Vector Execution Unit (VLEN = 128, ELEN = 64 — Exact VectorUnit.java Parity)
 * ========================================================================== */

RV_INLINE uint8_t vec_read_byte(const rv64_cpu_t *ctx, uint32_t base_reg, uint32_t byte_off) {
    uint32_t reg = base_reg + (byte_off >> 4);
    uint32_t off = byte_off & 15U;
    uint64_t w = ctx->vregs[(reg << 1) + (off >> 3)];
    return (uint8_t)((w >> ((off & 7U) << 3)) & 0xFFULL);
}

RV_INLINE void vec_write_byte(rv64_cpu_t *ctx, uint32_t base_reg, uint32_t byte_off, uint8_t val) {
    uint32_t reg = base_reg + (byte_off >> 4);
    uint32_t off = byte_off & 15U;
    uint32_t idx = (reg << 1) + (off >> 3);
    uint32_t sh = (off & 7U) << 3;
    ctx->vregs[idx] = (ctx->vregs[idx] & ~(0xFFULL << sh)) | ((uint64_t)val << sh);
}

RV_INLINE uint64_t vec_get_elem_u(const rv64_cpu_t *ctx, uint32_t base_reg, uint32_t elem_idx, uint32_t sew_bytes) {
    uint32_t byte_off = elem_idx * sew_bytes;
    uint32_t reg = base_reg + (byte_off >> 4);
    uint32_t off = byte_off & 15U;
    uint64_t w = ctx->vregs[(reg << 1) + (off >> 3)];
    uint32_t sh = (off & 7U) << 3;
    if (sew_bytes == 1U) return (w >> sh) & 0xFFULL;
    if (sew_bytes == 2U) return (w >> sh) & 0xFFFFULL;
    if (sew_bytes == 4U) return (w >> sh) & 0xFFFFFFFFULL;
    return w;
}

RV_INLINE int64_t vec_sign_extend(uint64_t val, uint32_t sew_bytes) {
    if (sew_bytes == 1U) return (int64_t)(int8_t)val;
    if (sew_bytes == 2U) return (int64_t)(int16_t)val;
    if (sew_bytes == 4U) return (int64_t)(int32_t)val;
    return (int64_t)val;
}

RV_INLINE uint64_t vec_mask_sew(uint64_t val, uint32_t sew_bytes) {
    if (sew_bytes == 1U) return val & 0xFFULL;
    if (sew_bytes == 2U) return val & 0xFFFFULL;
    if (sew_bytes == 4U) return val & 0xFFFFFFFFULL;
    return val;
}

RV_INLINE int64_t vec_get_elem_s(const rv64_cpu_t *ctx, uint32_t base_reg, uint32_t elem_idx, uint32_t sew_bytes) {
    return vec_sign_extend(vec_get_elem_u(ctx, base_reg, elem_idx, sew_bytes), sew_bytes);
}

RV_INLINE void vec_set_elem(rv64_cpu_t *ctx, uint32_t base_reg, uint32_t elem_idx, uint32_t sew_bytes, uint64_t val) {
    uint32_t byte_off = elem_idx * sew_bytes;
    uint32_t reg = base_reg + (byte_off >> 4);
    uint32_t off = byte_off & 15U;
    uint32_t idx = (reg << 1) + (off >> 3);
    uint32_t sh = (off & 7U) << 3;
    if (sew_bytes == 1U) {
        ctx->vregs[idx] = (ctx->vregs[idx] & ~(0xFFULL << sh)) | ((val & 0xFFULL) << sh);
    } else if (sew_bytes == 2U) {
        ctx->vregs[idx] = (ctx->vregs[idx] & ~(0xFFFFULL << sh)) | ((val & 0xFFFFULL) << sh);
    } else if (sew_bytes == 4U) {
        ctx->vregs[idx] = (ctx->vregs[idx] & ~(0xFFFFFFFFULL << sh)) | ((val & 0xFFFFFFFFULL) << sh);
    } else {
        ctx->vregs[idx] = val;
    }
}

RV_INLINE void vec_buf_set_elem(uint64_t *buf, uint32_t elem_idx, uint32_t sew_bytes, uint64_t val) {
    uint32_t byte_off = elem_idx * sew_bytes;
    uint32_t idx = byte_off >> 3;
    uint32_t sh = (byte_off & 7U) << 3;
    if (sew_bytes == 1U) {
        buf[idx] = (buf[idx] & ~(0xFFULL << sh)) | ((val & 0xFFULL) << sh);
    } else if (sew_bytes == 2U) {
        buf[idx] = (buf[idx] & ~(0xFFFFULL << sh)) | ((val & 0xFFFFULL) << sh);
    } else if (sew_bytes == 4U) {
        buf[idx] = (buf[idx] & ~(0xFFFFFFFFULL << sh)) | ((val & 0xFFFFFFFFULL) << sh);
    } else {
        buf[idx] = val;
    }
}

RV_INLINE bool vec_get_mask_bit(const rv64_cpu_t *ctx, uint32_t mask_reg, uint32_t elem_idx) {
    uint64_t w = ctx->vregs[(mask_reg << 1) + (elem_idx >> 6)];
    return ((w >> (elem_idx & 63U)) & 1ULL) != 0ULL;
}

RV_INLINE void vec_set_mask_bit(uint64_t mask_buf[2], uint32_t elem_idx, bool bit) {
    uint32_t wi = elem_idx >> 6;
    uint64_t m = 1ULL << (elem_idx & 63U);
    if (bit) {
        mask_buf[wi] |= m;
    } else {
        mask_buf[wi] &= ~m;
    }
}

static bool vec_decode_vtype(uint64_t vtype, uint32_t *out_sew_shift, int32_t *out_lmul_s,
                             uint32_t *out_vlmax, uint32_t *out_nreg) {
    if ((vtype & ~0xFFULL) != 0ULL) {
        return false;
    }
    uint32_t vlmul = (uint32_t)(vtype & 0x7ULL);
    uint32_t vsew = (uint32_t)((vtype >> 3) & 0x7ULL);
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

RV_INLINE int vec_width_to_eew_shift(uint32_t width) {
    if (width == 0U) return 0;
    if (width == 5U) return 1;
    if (width == 6U) return 2;
    if (width == 7U) return 3;
    return -1;
}

RV_INLINE bool vec_aligned_group(uint32_t reg, uint32_t nreg) {
    return (reg & (nreg - 1U)) == 0U && (reg + nreg) <= 32U;
}

RV_INLINE bool vec_ranges_overlap(uint32_t a_start, uint32_t a_len, uint32_t b_start, uint32_t b_len) {
    return a_start < (b_start + b_len) && b_start < (a_start + a_len);
}

static bool vec_mem_read(rv64_cpu_t *ctx, uint64_t va, uint32_t width, uint64_t *out_val,
                         uint64_t *trap_cause, uint64_t *trap_tval) {
    bool xlate = needs_data_translation(ctx);
    uint64_t pa = va;
    uint8_t *hp = NULL;

    if (xlate) {
        uint32_t page_off = (uint32_t)(va & 0xFFFULL);
        if (RV_LIKELY(page_off <= (4096U - width))) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, trap_cause, trap_tval))) {
                return false;
            }
            if (RV_LIKELY(hp != NULL)) {
                if (width == 1U)      *out_val = hp[page_off];
                else if (width == 2U) *out_val = read_le16(hp + page_off);
                else if (width == 4U) *out_val = read_le32(hp + page_off);
                else                  *out_val = read_le64(hp + page_off);
                return true;
            }
        } else {
            uint64_t pas[8];
            for (uint32_t i = 0U; i < width; i++) {
                if (RV_UNLIKELY(!mmu_translate(ctx, va + (uint64_t)i, RV_ACC_LOAD, &pas[i], NULL, trap_cause, trap_tval))) {
                    return false;
                }
            }
            uint64_t raw = 0ULL;
            for (uint32_t i = 0U; i < width; i++) {
                uint8_t b;
                if (ram_in_bounds(ctx, pas[i], 1ULL)) {
                    b = ram_read_u8_off(ctx, pas[i] - ctx->ram_base);
                } else if (vram_in_bounds(ctx, pas[i], 1ULL)) {
                    b = (uint8_t)vram_read(ctx, pas[i] - ctx->vram_base, 1);
                } else {
                    const uint8_t *pf_pg = pflash_resolve_read_page(ctx, pas[i] & ~0xFFFULL);
                    if (pf_pg == NULL) {
                        *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
                        *trap_tval = pas[i];
                        return false;
                    }
                    b = pf_pg[pas[i] & 0xFFFULL];
                }
                raw |= ((uint64_t)b) << (i * 8U);
            }
            *out_val = raw;
            return true;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        uint64_t off = pa - ctx->ram_base;
        if (width == 1U)      *out_val = ram_read_u8_off(ctx, off);
        else if (width == 2U) *out_val = ram_read_u16_off(ctx, off);
        else if (width == 4U) *out_val = ram_read_u32_off(ctx, off);
        else                  *out_val = ram_read_u64_off(ctx, off);
        return true;
    }
    if (vram_in_bounds(ctx, pa, (uint64_t)width)) {
        *out_val = vram_read(ctx, pa - ctx->vram_base, (int)width);
        return true;
    }
    {
        uint64_t pf_val = 0ULL;
        if (pflash_read_phys(ctx, pa, (int)width, &pf_val)) {
            *out_val = pf_val;
            return true;
        }
    }
    *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
    *trap_tval = pa;
    return false;
}

static bool vec_mem_write(rv64_cpu_t *ctx, uint64_t va, uint32_t width, uint64_t val,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    bool xlate = needs_data_translation(ctx);
    uint64_t pa = va;
    uint8_t *hp = NULL;

    if (xlate) {
        uint32_t page_off = (uint32_t)(va & 0xFFFULL);
        if (RV_LIKELY(page_off <= (4096U - width))) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, trap_cause, trap_tval))) {
                return false;
            }
            if (RV_LIKELY(hp != NULL)) {
                invalidate_reservation(ctx, pa, (uint64_t)width);
                if (width == 1U)      hp[page_off] = (uint8_t)val;
                else if (width == 2U) write_le16(hp + page_off, (uint16_t)val);
                else if (width == 4U) write_le32(hp + page_off, (uint32_t)val);
                else                  write_le64(hp + page_off, val);
                rv64_jit_smc_write_range(ctx, pa - ctx->ram_base, width);
                return true;
            }
        } else {
            uint64_t pas[8];
            for (uint32_t i = 0U; i < width; i++) {
                if (RV_UNLIKELY(!mmu_translate(ctx, va + (uint64_t)i, RV_ACC_STORE, &pas[i], NULL, trap_cause, trap_tval))) {
                    return false;
                }
                if (!ram_in_bounds(ctx, pas[i], 1ULL) && !vram_in_bounds(ctx, pas[i], 1ULL)) {
                    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                    *trap_tval = pas[i];
                    return false;
                }
            }
            for (uint32_t i = 0U; i < width; i++) {
                invalidate_reservation(ctx, pas[i], 1ULL);
                uint8_t b = (uint8_t)((val >> (i * 8U)) & 0xFFULL);
                if (ram_in_bounds(ctx, pas[i], 1ULL)) {
                    ram_write_u8_off(ctx, pas[i] - ctx->ram_base, b);
                } else {
                    vram_write(ctx, pas[i] - ctx->vram_base, 1, (uint64_t)b);
                }
            }
            return true;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        invalidate_reservation(ctx, pa, (uint64_t)width);
        uint64_t off = pa - ctx->ram_base;
        if (width == 1U)      ram_write_u8_off(ctx, off, (uint8_t)val);
        else if (width == 2U) ram_write_u16_off(ctx, off, (uint16_t)val);
        else if (width == 4U) ram_write_u32_off(ctx, off, (uint32_t)val);
        else                  ram_write_u64_off(ctx, off, val);
        return true;
    }
    if (vram_in_bounds(ctx, pa, (uint64_t)width)) {
        invalidate_reservation(ctx, pa, (uint64_t)width);
        vram_write(ctx, pa - ctx->vram_base, (int)width, val);
        return true;
    }
    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
    *trap_tval = pa;
    return false;
}

static bool execute_vector_load(rv64_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_vector_enabled(ctx)) goto illegal;
    uint32_t width = (insn >> 12) & 0x7U;
    int eew_shift_i = vec_width_to_eew_shift(width);
    uint32_t mew = (insn >> 28) & 0x1U;
    if (eew_shift_i < 0 || mew != 0U) goto illegal;
    uint32_t eew_shift = (uint32_t)eew_shift_i;
    uint32_t eew_bytes = 1U << eew_shift;
    uint32_t vd = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    bool vm = ((insn >> 25) & 0x1U) != 0U;
    uint32_t mop = (insn >> 26) & 0x3U;
    uint32_t nf = (insn >> 29) & 0x7U;
    uint64_t base_addr = ctx->regs[rs1];

    /* Whole-register load (vl1r/vl2r/vl4r/vl8r) — ignores vill & vl! */
    if (mop == 0U && rs2 == 0x08U) {
        uint32_t nreg = nf + 1U;
        if (!vm || (nreg != 1U && nreg != 2U && nreg != 4U && nreg != 8U) || !vec_aligned_group(vd, nreg)) {
            goto illegal;
        }
        uint32_t total_elems = (nreg * RV_VLENB) / eew_bytes;
        uint32_t vstart = (uint32_t)ctx->vstart;
        for (uint32_t i = vstart; i < total_elems; i++) {
            uint64_t val = 0ULL;
            if (!vec_mem_read(ctx, base_addr + (uint64_t)i * (uint64_t)eew_bytes, eew_bytes, &val, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                if (i > vstart) csr_mark_vector_dirty(ctx);
                return false;
            }
            vec_set_elem(ctx, vd, i, eew_bytes, val);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    uint32_t sew_shift = 0U, vlmax = 0U, data_nreg = 0U;
    int32_t lmul_s = 0;
    if (!vec_decode_vtype(ctx->vtype, &sew_shift, &lmul_s, &vlmax, &data_nreg)) goto illegal;
    uint32_t sew_bytes = 1U << sew_shift;
    uint32_t vl = (ctx->vl > (uint64_t)vlmax) ? vlmax : (uint32_t)ctx->vl;
    uint32_t vstart = (uint32_t)ctx->vstart;

    /* Mask load (vlm.v) */
    if (mop == 0U && rs2 == 0x0BU) {
        if (!vm || nf != 0U || width != 0U) goto illegal;
        uint32_t evl = (vl + 7U) >> 3;
        for (uint32_t i = vstart; i < evl; i++) {
            uint64_t val = 0ULL;
            if (!vec_mem_read(ctx, base_addr + (uint64_t)i, 1U, &val, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                if (i > vstart) csr_mark_vector_dirty(ctx);
                return false;
            }
            vec_write_byte(ctx, vd, i, (uint8_t)val);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    if (mop == 0U || mop == 2U) {
        bool is_ff = false;
        if (mop == 0U) {
            if (rs2 == 0x10U) is_ff = true;
            else if (rs2 != 0x00U) goto illegal;
        }
        int32_t emul_s = lmul_s + (int32_t)eew_shift - (int32_t)sew_shift;
        if (emul_s < -3 || emul_s > 3) goto illegal;
        uint32_t nreg_f = (emul_s > 0) ? (1U << (uint32_t)emul_s) : 1U;
        uint32_t nfields = nf + 1U;
        if (nfields * nreg_f > 8U || !vec_aligned_group(vd, nreg_f) || (vd + nfields * nreg_f) > 32U) goto illegal;
        if (!vm && vd == 0U) goto illegal;
        int64_t stride = (mop == 2U) ? (int64_t)ctx->regs[rs2] : (int64_t)(nfields * eew_bytes);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t elem_base = base_addr + ((uint64_t)i * (uint64_t)stride);
            for (uint32_t f = 0U; f < nfields; f++) {
                uint64_t val = 0ULL;
                if (!vec_mem_read(ctx, elem_base + (uint64_t)(f * eew_bytes), eew_bytes, &val, trap_cause, trap_tval)) {
                    if (is_ff && i > vstart) {
                        ctx->vl = (uint64_t)i;
                        ctx->vstart = 0ULL;
                        csr_mark_vector_dirty(ctx);
                        return true;
                    }
                    ctx->vstart = (uint64_t)i;
                    if (i > vstart) csr_mark_vector_dirty(ctx);
                    return false;
                }
                vec_set_elem(ctx, vd + f * nreg_f, i, eew_bytes, val);
            }
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* Indexed load (mop == 1 or 3) */
    int32_t idx_emul_s = lmul_s + (int32_t)eew_shift - (int32_t)sew_shift;
    if (idx_emul_s < -3 || idx_emul_s > 3) goto illegal;
    uint32_t idx_nreg = (idx_emul_s > 0) ? (1U << (uint32_t)idx_emul_s) : 1U;
    uint32_t nfields = nf + 1U;
    if (nfields * data_nreg > 8U || !vec_aligned_group(vd, data_nreg) ||
        (vd + nfields * data_nreg) > 32U || !vec_aligned_group(rs2, idx_nreg)) goto illegal;
    if (!vm && vd == 0U) goto illegal;
    uint64_t indices[128];
    for (uint32_t i = vstart; i < vl; i++) {
        indices[i] = vec_get_elem_u(ctx, rs2, i, eew_bytes);
    }
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t elem_base = base_addr + indices[i];
        for (uint32_t f = 0U; f < nfields; f++) {
            uint64_t val = 0ULL;
            if (!vec_mem_read(ctx, elem_base + (uint64_t)(f * sew_bytes), sew_bytes, &val, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                if (i > vstart) csr_mark_vector_dirty(ctx);
                return false;
            }
            vec_set_elem(ctx, vd + f * data_nreg, i, sew_bytes, val);
        }
    }
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_vector_store(rv64_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_vector_enabled(ctx)) goto illegal;
    uint32_t width = (insn >> 12) & 0x7U;
    int eew_shift_i = vec_width_to_eew_shift(width);
    uint32_t mew = (insn >> 28) & 0x1U;
    if (eew_shift_i < 0 || mew != 0U) goto illegal;
    uint32_t eew_shift = (uint32_t)eew_shift_i;
    uint32_t eew_bytes = 1U << eew_shift;
    uint32_t vs3 = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    bool vm = ((insn >> 25) & 0x1U) != 0U;
    uint32_t mop = (insn >> 26) & 0x3U;
    uint32_t nf = (insn >> 29) & 0x7U;
    uint64_t base_addr = ctx->regs[rs1];

    /* Whole-register store (vs1r/vs2r/vs4r/vs8r) — ignores vill & vl! */
    if (mop == 0U && rs2 == 0x08U) {
        uint32_t nreg = nf + 1U;
        if (!vm || width != 0U || (nreg != 1U && nreg != 2U && nreg != 4U && nreg != 8U) ||
            !vec_aligned_group(vs3, nreg)) {
            goto illegal;
        }
        uint32_t total_bytes = nreg * RV_VLENB;
        uint32_t vstart = (uint32_t)ctx->vstart;
        for (uint32_t i = vstart; i < total_bytes; i++) {
            uint8_t b = vec_read_byte(ctx, vs3, i);
            if (!vec_mem_write(ctx, base_addr + (uint64_t)i, 1U, (uint64_t)b, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                return false;
            }
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    uint32_t sew_shift = 0U, vlmax = 0U, data_nreg = 0U;
    int32_t lmul_s = 0;
    if (!vec_decode_vtype(ctx->vtype, &sew_shift, &lmul_s, &vlmax, &data_nreg)) goto illegal;
    uint32_t sew_bytes = 1U << sew_shift;
    uint32_t vl = (ctx->vl > (uint64_t)vlmax) ? vlmax : (uint32_t)ctx->vl;
    uint32_t vstart = (uint32_t)ctx->vstart;

    /* Mask store (vsm.v) */
    if (mop == 0U && rs2 == 0x0BU) {
        if (!vm || nf != 0U || width != 0U) goto illegal;
        uint32_t evl = (vl + 7U) >> 3;
        for (uint32_t i = vstart; i < evl; i++) {
            uint8_t b = vec_read_byte(ctx, vs3, i);
            if (!vec_mem_write(ctx, base_addr + (uint64_t)i, 1U, (uint64_t)b, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                return false;
            }
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    if (mop == 0U || mop == 2U) {
        if (mop == 0U && rs2 != 0x00U) goto illegal;
        int32_t emul_s = lmul_s + (int32_t)eew_shift - (int32_t)sew_shift;
        if (emul_s < -3 || emul_s > 3) goto illegal;
        uint32_t nreg_f = (emul_s > 0) ? (1U << (uint32_t)emul_s) : 1U;
        uint32_t nfields = nf + 1U;
        if (nfields * nreg_f > 8U || !vec_aligned_group(vs3, nreg_f) || (vs3 + nfields * nreg_f) > 32U) goto illegal;
        int64_t stride = (mop == 2U) ? (int64_t)ctx->regs[rs2] : (int64_t)(nfields * eew_bytes);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t elem_base = base_addr + ((uint64_t)i * (uint64_t)stride);
            for (uint32_t f = 0U; f < nfields; f++) {
                uint64_t val = vec_get_elem_u(ctx, vs3 + f * nreg_f, i, eew_bytes);
                if (!vec_mem_write(ctx, elem_base + (uint64_t)(f * eew_bytes), eew_bytes, val, trap_cause, trap_tval)) {
                    ctx->vstart = (uint64_t)i;
                    return false;
                }
            }
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* Indexed store (mop == 1 or 3) */
    int32_t idx_emul_s = lmul_s + (int32_t)eew_shift - (int32_t)sew_shift;
    if (idx_emul_s < -3 || idx_emul_s > 3) goto illegal;
    uint32_t idx_nreg = (idx_emul_s > 0) ? (1U << (uint32_t)idx_emul_s) : 1U;
    uint32_t nfields = nf + 1U;
    if (nfields * data_nreg > 8U || !vec_aligned_group(vs3, data_nreg) ||
        (vs3 + nfields * data_nreg) > 32U || !vec_aligned_group(rs2, idx_nreg)) goto illegal;
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t elem_base = base_addr + vec_get_elem_u(ctx, rs2, i, eew_bytes);
        for (uint32_t f = 0U; f < nfields; f++) {
            uint64_t val = vec_get_elem_u(ctx, vs3 + f * data_nreg, i, sew_bytes);
            if (!vec_mem_write(ctx, elem_base + (uint64_t)(f * sew_bytes), sew_bytes, val, trap_cause, trap_tval)) {
                ctx->vstart = (uint64_t)i;
                return false;
            }
        }
    }
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool vec_add_carry(uint64_t a_u, uint64_t b_u, uint64_t carry, uint32_t sew_bytes) {
    if (sew_bytes < 8U) {
        return ((a_u + b_u + carry) >> (sew_bytes << 3)) != 0ULL;
    }
    uint64_t s1 = a_u + b_u;
    bool c1 = s1 < a_u;
    uint64_t s2 = s1 + carry;
    bool c2 = s2 < s1;
    return c1 || c2;
}

static bool vec_sub_borrow(uint64_t a_u, uint64_t b_u, uint64_t borrow) {
    bool b1 = a_u < b_u;
    uint64_t d = a_u - b_u;
    bool b2 = d < borrow;
    return b1 || b2;
}

static bool execute_vec_muldiv_macc(rv64_cpu_t *ctx, uint32_t insn, bool is_vx, uint32_t f6, bool vm,
                                    uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_bytes,
                                    uint32_t sew_bits, uint32_t nreg, uint32_t vl, uint32_t vstart,
                                    uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) ||
        (!is_vx && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        goto illegal;
    }
    if (f6 != 0x20U && f6 != 0x21U && f6 != 0x22U && f6 != 0x23U && f6 != 0x24U && f6 != 0x25U &&
        f6 != 0x26U && f6 != 0x27U && f6 != 0x29U && f6 != 0x2BU && f6 != 0x2DU && f6 != 0x2FU) {
        goto illegal;
    }
    uint64_t x_val = is_vx ? ctx->regs[rs1] : 0ULL;
    uint64_t min_signed = 0x8000000000000000ULL >> (64U - sew_bits);
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t vs2_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
        int64_t vs2_s = vec_sign_extend(vs2_u, sew_bytes);
        uint64_t op1_u = vec_mask_sew(is_vx ? x_val : vec_get_elem_u(ctx, rs1, i, sew_bytes), sew_bytes);
        int64_t op1_s = vec_sign_extend(op1_u, sew_bytes);
        uint64_t vd_u = vec_get_elem_u(ctx, vd, i, sew_bytes);
        uint64_t res = 0ULL;
        switch (f6) {
            case 0x20U: res = (op1_u == 0ULL) ? ~0ULL : (vs2_u / op1_u); break;
            case 0x21U:
                if (op1_s == 0) res = ~0ULL;
                else if (vs2_u == min_signed && op1_s == -1) res = min_signed;
                else res = (uint64_t)(vs2_s / op1_s);
                break;
            case 0x22U: res = (op1_u == 0ULL) ? vs2_u : (vs2_u % op1_u); break;
            case 0x23U:
                if (op1_s == 0) res = (uint64_t)vs2_s;
                else if (vs2_u == min_signed && op1_s == -1) res = 0ULL;
                else res = (uint64_t)(vs2_s % op1_s);
                break;
            case 0x24U:
                res = (sew_bytes == 8U)
                    ? (uint64_t)(((unsigned __int128)vs2_u * (unsigned __int128)op1_u) >> 64)
                    : ((vs2_u * op1_u) >> sew_bits);
                break;
            case 0x25U: res = vs2_u * op1_u; break;
            case 0x26U:
                res = (sew_bytes == 8U)
                    ? (uint64_t)((unsigned __int128)((__int128)vs2_s * (__int128)(uint64_t)op1_u) >> 64)
                    : ((uint64_t)((int64_t)((uint64_t)vs2_s * op1_u)) >> sew_bits);
                break;
            case 0x27U:
                res = (sew_bytes == 8U)
                    ? (uint64_t)((unsigned __int128)((__int128)vs2_s * (__int128)op1_s) >> 64)
                    : ((uint64_t)(vs2_s * op1_s) >> sew_bits);
                break;
            case 0x29U: res = (op1_u * vd_u) + vs2_u; break;
            case 0x2BU: res = vs2_u - (op1_u * vd_u); break;
            case 0x2DU: res = (op1_u * vs2_u) + vd_u; break;
            case 0x2FU: res = vd_u - (op1_u * vs2_u); break;
            default: goto illegal;
        }
        vec_buf_set_elem(out, i, sew_bytes, res);
    }
    memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;
illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_vec_widening(rv64_cpu_t *ctx, uint32_t insn, bool is_vx, uint32_t f6, bool vm,
                                 uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_shift,
                                 uint32_t sew_bytes, int32_t lmul_s, uint32_t nreg, uint32_t vl,
                                 uint32_t vstart, uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t wide_shift = sew_shift + 1U;
    int32_t wide_lmul = lmul_s + 1;
    if (wide_shift > 3U || wide_lmul > 3) goto illegal;
    uint32_t wide_bytes = 1U << wide_shift;
    uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
    bool vs2_wide = (f6 >= 0x34U && f6 <= 0x37U);
    uint32_t vs2_nreg = vs2_wide ? wide_nreg : nreg;
    if (!vec_aligned_group(vd, wide_nreg) || !vec_aligned_group(vs2, vs2_nreg) ||
        (!is_vx && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        goto illegal;
    }
    if ((f6 == 0x3EU && !is_vx) || f6 == 0x39U) goto illegal;
    uint64_t x_val = is_vx ? ctx->regs[rs1] : 0ULL;
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)wide_nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint32_t s2b = vs2_wide ? wide_bytes : sew_bytes;
        uint64_t vs2_u = vec_get_elem_u(ctx, vs2, i, s2b);
        int64_t vs2_s = vec_sign_extend(vs2_u, s2b);
        uint64_t op1_u = vec_mask_sew(is_vx ? x_val : vec_get_elem_u(ctx, rs1, i, sew_bytes), sew_bytes);
        int64_t op1_s = vec_sign_extend(op1_u, sew_bytes);
        uint64_t vd_u = vec_get_elem_u(ctx, vd, i, wide_bytes);
        uint64_t res = 0ULL;
        switch (f6) {
            case 0x30U: case 0x34U: res = vs2_u + op1_u; break;
            case 0x31U: case 0x35U: res = (uint64_t)vs2_s + (uint64_t)op1_s; break;
            case 0x32U: case 0x36U: res = vs2_u - op1_u; break;
            case 0x33U: case 0x37U: res = (uint64_t)vs2_s - (uint64_t)op1_s; break;
            case 0x38U: res = vs2_u * op1_u; break;
            case 0x3AU: res = (uint64_t)((int64_t)((uint64_t)vs2_s * op1_u)); break;
            case 0x3BU: res = (uint64_t)(vs2_s * op1_s); break;
            case 0x3CU: res = vd_u + (op1_u * vs2_u); break;
            case 0x3DU: res = vd_u + (uint64_t)(op1_s * vs2_s); break;
            case 0x3EU: res = vd_u + (op1_u * (uint64_t)vs2_s); break;
            case 0x3FU: res = vd_u + ((uint64_t)op1_s * vs2_u); break;
            default: goto illegal;
        }
        vec_buf_set_elem(out, i, wide_bytes, res);
    }
    memcpy(&ctx->vregs[vd << 1], out, (size_t)wide_nreg * 16U);
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;
illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

static bool execute_op_v(rv64_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_vector_enabled(ctx)) goto illegal;
    uint32_t f3 = (insn >> 12) & 0x7U;
    uint32_t vd = (insn >> 7) & 0x1FU;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t vs2 = (insn >> 20) & 0x1FU;

    /* Configuration: vsetvli / vsetivli / vsetvl */
    if (f3 == 7U) {
        bool is_imm_avl = false;
        uint64_t new_vtype = 0ULL;
        if ((insn & 0x80000000U) == 0U) {
            new_vtype = (uint64_t)((insn >> 20) & 0x7FFU);
        } else if ((insn & 0xC0000000U) == 0xC0000000U) {
            is_imm_avl = true;
            new_vtype = (uint64_t)((insn >> 20) & 0x3FFU);
        } else if ((insn >> 25) == 0x40U) {
            new_vtype = ctx->regs[vs2];
        } else {
            goto illegal;
        }
        uint32_t sew_s = 0U, vlmax = 0U, nreg = 0U;
        int32_t lmul_s = 0;
        if (!vec_decode_vtype(new_vtype, &sew_s, &lmul_s, &vlmax, &nreg)) {
            ctx->vtype = RV_VTYPE_VILL;
            ctx->vl = 0ULL;
            ctx->vstart = 0ULL;
            if (vd != 0U) ctx->regs[vd] = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        uint64_t new_vl;
        if (is_imm_avl) {
            uint64_t avl = (uint64_t)rs1;
            new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
        } else if (rs1 != 0U) {
            uint64_t avl = ctx->regs[rs1];
            new_vl = (avl <= (uint64_t)vlmax) ? avl : (uint64_t)vlmax;
        } else if (vd != 0U) {
            new_vl = (uint64_t)vlmax;
        } else {
            uint32_t old_sew = 0U, old_vlmax = 0U, old_nreg = 0U;
            int32_t old_lmul = 0;
            if (!vec_decode_vtype(ctx->vtype, &old_sew, &old_lmul, &old_vlmax, &old_nreg) || old_vlmax != vlmax) {
                ctx->vtype = RV_VTYPE_VILL;
                ctx->vl = 0ULL;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            new_vl = (ctx->vl > (uint64_t)vlmax) ? (uint64_t)vlmax : ctx->vl;
        }
        ctx->vtype = new_vtype & 0xFFULL;
        ctx->vl = new_vl;
        ctx->vstart = 0ULL;
        if (vd != 0U) ctx->regs[vd] = new_vl;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    bool vm = ((insn >> 25) & 0x1U) != 0U;
    uint32_t f6 = (insn >> 26) & 0x3FU;

    /* Whole-register move (vmv1r/2r/4r/8r.v) — ignores vill & vl! */
    if (f3 == 3U && f6 == 0x27U && vm) {
        uint32_t nreg = rs1 + 1U;
        if ((nreg != 1U && nreg != 2U && nreg != 4U && nreg != 8U) ||
            !vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg)) {
            goto illegal;
        }
        if (vd != vs2) {
            memmove(&ctx->vregs[vd << 1], &ctx->vregs[vs2 << 1], (size_t)nreg * 16U);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    uint32_t sew_shift = 0U, vlmax = 0U, nreg = 0U;
    int32_t lmul_s = 0;
    if (!vec_decode_vtype(ctx->vtype, &sew_shift, &lmul_s, &vlmax, &nreg)) goto illegal;
    uint32_t sew_bytes = 1U << sew_shift;
    uint32_t sew_bits = sew_bytes << 3;
    uint32_t vl = (ctx->vl > (uint64_t)vlmax) ? vlmax : (uint32_t)ctx->vl;
    uint32_t vstart = (uint32_t)ctx->vstart;

    /* OPIVV (0), OPIVI (3), OPIVX (4) */
    if (f3 == 0U || f3 == 3U || f3 == 4U) {
        bool is_vv = (f3 == 0U);
        bool is_vi = (f3 == 3U);
        bool is_vx = (f3 == 4U);
        uint64_t simm5 = (uint64_t)(int64_t)sign_extend32(rs1, 5);
        uint64_t uimm5 = (uint64_t)rs1;
        uint64_t scalar = is_vx ? ctx->regs[rs1] : simm5;
        uint64_t sh_scalar = is_vx ? ctx->regs[rs1] : uimm5;

        if (f6 == 0x2CU || f6 == 0x2DU) { /* vnsrl / vnsra */
            uint32_t wide_shift = sew_shift + 1U;
            int32_t wide_lmul = lmul_s + 1;
            if (wide_shift > 3U || wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            uint32_t wide_bytes = 1U << wide_shift;
            uint32_t wide_mask = (wide_bytes << 3) - 1U;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, wide_nreg) ||
                (is_vv && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & wide_mask);
                uint64_t res = (f6 == 0x2CU)
                    ? (vec_get_elem_u(ctx, vs2, i, wide_bytes) >> sh)
                    : (uint64_t)(vec_get_elem_s(ctx, vs2, i, wide_bytes) >> sh);
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if ((f6 >= 0x18U && f6 <= 0x1FU) || f6 == 0x11U || f6 == 0x13U) {
            if ((f6 == 0x1AU || f6 == 0x1BU || f6 == 0x13U) && is_vi) goto illegal;
            if ((f6 == 0x1EU || f6 == 0x1FU) && is_vv) goto illegal;
            if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
            uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
            for (uint32_t i = vstart; i < vl; i++) {
                if (f6 != 0x11U && f6 != 0x13U && !vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                int64_t a_s = vec_sign_extend(a_u, sew_bytes);
                uint64_t b_u = vec_mask_sew(is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar, sew_bytes);
                int64_t b_s = vec_sign_extend(b_u, sew_bytes);
                bool bit = false;
                switch (f6) {
                    case 0x11U: bit = vec_add_carry(a_u, b_u, vm ? 0ULL : (vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL), sew_bytes); break;
                    case 0x13U: bit = vec_sub_borrow(a_u, b_u, vm ? 0ULL : (vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL)); break;
                    case 0x18U: bit = (a_u == b_u); break;
                    case 0x19U: bit = (a_u != b_u); break;
                    case 0x1AU: bit = (a_u < b_u); break;
                    case 0x1BU: bit = (a_s < b_s); break;
                    case 0x1CU: bit = (a_u <= b_u); break;
                    case 0x1DU: bit = (a_s <= b_s); break;
                    case 0x1EU: bit = (a_u > b_u); break;
                    case 0x1FU: bit = (a_s > b_s); break;
                    default: goto illegal;
                }
                vec_set_mask_bit(dst_mask, i, bit);
            }
            ctx->vregs[vd << 1] = dst_mask[0];
            ctx->vregs[(vd << 1) + 1] = dst_mask[1];
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (!vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;

        if (f6 == 0x17U) { /* vmv.v.* / vmerge.* */
            uint64_t out[16];
            if (vm) {
                if (vs2 != 0U || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    uint64_t val = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else {
                if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    uint64_t val = vec_get_mask_bit(ctx, 0U, i)
                        ? (is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar)
                        : vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x10U || f6 == 0x12U) { /* vadc / vsbc */
            if (vm || (f6 == 0x12U && is_vi) || !vec_aligned_group(vs2, nreg) ||
                (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                uint64_t a = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                uint64_t b = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar;
                uint64_t c = vec_get_mask_bit(ctx, 0U, i) ? 1ULL : 0ULL;
                vec_buf_set_elem(out, i, sew_bytes, (f6 == 0x10U) ? (a + b + c) : (a - b - c));
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x0CU || f6 == 0x0EU || f6 == 0x0FU) { /* vrgather / vslideup / vslidedown */
            if (!vec_aligned_group(vs2, nreg)) goto illegal;
            uint64_t out[16];
            if (f6 == 0x0CU) {
                if (is_vv && !vec_aligned_group(rs1, nreg)) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t idx = is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar;
                    uint64_t val = (idx < (uint64_t)vlmax) ? vec_get_elem_u(ctx, vs2, (uint32_t)idx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else if (f6 == 0x0EU && is_vv) {
                int32_t idx_emul = lmul_s + 1 - (int32_t)sew_shift;
                if (idx_emul < -3 || idx_emul > 3) goto illegal;
                uint32_t idx_nreg = (idx_emul > 0) ? (1U << (uint32_t)idx_emul) : 1U;
                if (!vec_aligned_group(rs1, idx_nreg)) goto illegal;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t idx = vec_get_elem_u(ctx, rs1, i, 2U);
                    uint64_t val = (idx < (uint64_t)vlmax) ? vec_get_elem_u(ctx, vs2, (uint32_t)idx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            } else if (f6 == 0x0EU) { /* vslideup */
                uint64_t off = sh_scalar;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                uint32_t start = (off > (uint64_t)vstart) ? ((off < (uint64_t)vl) ? (uint32_t)off : vl) : vstart;
                for (uint32_t i = start; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, vec_get_elem_u(ctx, vs2, i - (uint32_t)off, sew_bytes));
                }
            } else { /* vslidedown */
                if (is_vv) goto illegal;
                uint64_t off = sh_scalar;
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t sidx = (uint64_t)i + off;
                    uint64_t val = (sidx < (uint64_t)vlmax && sidx >= (uint64_t)i)
                        ? vec_get_elem_u(ctx, vs2, (uint32_t)sidx, sew_bytes) : 0ULL;
                    vec_buf_set_elem(out, i, sew_bytes, val);
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (!vec_aligned_group(vs2, nreg) || (is_vv && !vec_aligned_group(rs1, nreg))) goto illegal;
        if ((f6 == 0x02U || f6 == 0x04U || f6 == 0x05U || f6 == 0x06U || f6 == 0x07U) && is_vi) goto illegal;
        if (f6 == 0x03U && is_vv) goto illegal;
        if (f6 != 0x00U && f6 != 0x02U && f6 != 0x03U && f6 != 0x04U && f6 != 0x05U && f6 != 0x06U &&
            f6 != 0x07U && f6 != 0x09U && f6 != 0x0AU && f6 != 0x0BU && f6 != 0x25U && f6 != 0x28U && f6 != 0x29U) {
            goto illegal;
        }
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        uint32_t sh_mask = sew_bits - 1U;
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
            int64_t a_s = vec_sign_extend(a_u, sew_bytes);
            uint64_t b_u = vec_mask_sew(is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : scalar, sew_bytes);
            int64_t b_s = vec_sign_extend(b_u, sew_bytes);
            uint64_t res = 0ULL;
            switch (f6) {
                case 0x00U: res = a_u + b_u; break;
                case 0x02U: res = a_u - b_u; break;
                case 0x03U: res = b_u - a_u; break;
                case 0x04U: res = (a_u < b_u) ? a_u : b_u; break;
                case 0x05U: res = (a_s < b_s) ? (uint64_t)a_s : (uint64_t)b_s; break;
                case 0x06U: res = (a_u > b_u) ? a_u : b_u; break;
                case 0x07U: res = (a_s > b_s) ? (uint64_t)a_s : (uint64_t)b_s; break;
                case 0x09U: res = a_u & b_u; break;
                case 0x0AU: res = a_u | b_u; break;
                case 0x0BU: res = a_u ^ b_u; break;
                case 0x25U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = a_u << sh;
                    break;
                }
                case 0x28U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = a_u >> sh;
                    break;
                }
                case 0x29U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (uint64_t)(a_s >> sh);
                    break;
                }
                default: goto illegal;
            }
            vec_buf_set_elem(out, i, sew_bytes, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* OPMVV (2) */
    if (f3 == 2U) {
        if (f6 >= 0x18U && f6 <= 0x1FU) { /* Mask logical */
            if (!vm) goto illegal;
            uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
            for (uint32_t i = vstart; i < vl; i++) {
                bool a = vec_get_mask_bit(ctx, vs2, i);
                bool b = vec_get_mask_bit(ctx, rs1, i);
                bool r = false;
                switch (f6) {
                    case 0x18U: r = a && !b; break;
                    case 0x19U: r = a && b; break;
                    case 0x1AU: r = a || b; break;
                    case 0x1BU: r = a ^ b; break;
                    case 0x1CU: r = a || !b; break;
                    case 0x1DU: r = !(a && b); break;
                    case 0x1EU: r = !(a || b); break;
                    default:    r = !(a ^ b); break;
                }
                vec_set_mask_bit(dst_mask, i, r);
            }
            ctx->vregs[vd << 1] = dst_mask[0];
            ctx->vregs[(vd << 1) + 1] = dst_mask[1];
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x10U) { /* vmv.x.s, vcpop.m, vfirst.m */
            if (rs1 == 0x00U) {
                if (!vm) goto illegal;
                if (vd != 0U) ctx->regs[vd] = (uint64_t)vec_get_elem_s(ctx, vs2, 0U, sew_bytes);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x10U) {
                if (vstart != 0U) goto illegal;
                uint64_t cnt = 0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if ((vm || vec_get_mask_bit(ctx, 0U, i)) && vec_get_mask_bit(ctx, vs2, i)) cnt++;
                }
                if (vd != 0U) ctx->regs[vd] = cnt;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x11U) {
                if (vstart != 0U) goto illegal;
                uint64_t first = ~0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if ((vm || vec_get_mask_bit(ctx, 0U, i)) && vec_get_mask_bit(ctx, vs2, i)) {
                        first = (uint64_t)i;
                        break;
                    }
                }
                if (vd != 0U) ctx->regs[vd] = first;
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            goto illegal;
        }

        if (f6 == 0x14U) { /* vmsbf.m, vmsof.m, vmsif.m, viota.m, vid.v */
            if (rs1 == 0x01U || rs1 == 0x02U || rs1 == 0x03U) {
                if (vstart != 0U || vd == vs2 || (!vm && vd == 0U)) goto illegal;
                uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
                bool seen = false;
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    bool sb = vec_get_mask_bit(ctx, vs2, i);
                    bool ob = false;
                    if (!seen) {
                        if (sb) {
                            seen = true;
                            ob = (rs1 == 0x02U || rs1 == 0x03U);
                        } else {
                            ob = (rs1 == 0x01U || rs1 == 0x03U);
                        }
                    }
                    vec_set_mask_bit(dst_mask, i, ob);
                }
                ctx->vregs[vd << 1] = dst_mask[0];
                ctx->vregs[(vd << 1) + 1] = dst_mask[1];
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x10U) { /* viota.m */
                if (vstart != 0U || !vec_aligned_group(vd, nreg) || (!vm && vd == 0U) ||
                    vec_ranges_overlap(vd, nreg, vs2, 1U)) goto illegal;
                uint64_t out[16];
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                uint64_t acc = 0ULL;
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, acc);
                    if (vec_get_mask_bit(ctx, vs2, i)) acc++;
                }
                memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            if (rs1 == 0x11U) { /* vid.v */
                if (vs2 != 0U || !vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;
                uint64_t out[16];
                memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
                for (uint32_t i = vstart; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    vec_buf_set_elem(out, i, sew_bytes, (uint64_t)i);
                }
                memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
            goto illegal;
        }

        if (f6 == 0x12U) { /* vzext / vsext */
            uint32_t delta = 0U;
            bool is_signed = false;
            if (rs1 == 0x02U)      { delta = 3U; is_signed = false; }
            else if (rs1 == 0x03U) { delta = 3U; is_signed = true; }
            else if (rs1 == 0x04U) { delta = 2U; is_signed = false; }
            else if (rs1 == 0x05U) { delta = 2U; is_signed = true; }
            else if (rs1 == 0x06U) { delta = 1U; is_signed = false; }
            else if (rs1 == 0x07U) { delta = 1U; is_signed = true; }
            else goto illegal;
            if (sew_shift < delta || (lmul_s - (int32_t)delta) < -3) goto illegal;
            uint32_t src_bytes = 1U << (sew_shift - delta);
            int32_t src_lmul = lmul_s - (int32_t)delta;
            uint32_t src_nreg = (src_lmul > 0) ? (1U << (uint32_t)src_lmul) : 1U;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, src_nreg) || (!vm && vd == 0U)) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t v = is_signed ? (uint64_t)vec_get_elem_s(ctx, vs2, i, src_bytes)
                                       : vec_get_elem_u(ctx, vs2, i, src_bytes);
                vec_buf_set_elem(out, i, sew_bytes, v);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x17U) { /* vcompress.vm */
            if (!vm || vstart != 0U || !vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg)) goto illegal;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            uint32_t di = 0U;
            for (uint32_t i = 0U; i < vl; i++) {
                if (vec_get_mask_bit(ctx, rs1, i)) {
                    vec_buf_set_elem(out, di++, sew_bytes, vec_get_elem_u(ctx, vs2, i, sew_bytes));
                }
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 <= 0x07U) { /* Single-width integer reductions */
            if (vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
            if (vl > 0U) {
                uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, sew_bytes);
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t elem = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    switch (f6) {
                        case 0x00U: acc = vec_mask_sew(acc + elem, sew_bytes); break;
                        case 0x01U: acc &= elem; break;
                        case 0x02U: acc |= elem; break;
                        case 0x03U: acc ^= elem; break;
                        case 0x04U: if (elem < acc) acc = elem; break;
                        case 0x05U: if (vec_sign_extend(elem, sew_bytes) < vec_sign_extend(acc, sew_bytes)) acc = elem; break;
                        case 0x06U: if (elem > acc) acc = elem; break;
                        case 0x07U: if (vec_sign_extend(elem, sew_bytes) > vec_sign_extend(acc, sew_bytes)) acc = elem; break;
                        default: goto illegal;
                    }
                }
                vec_set_elem(ctx, vd, 0U, sew_bytes, acc);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 >= 0x20U && f6 <= 0x2FU) {
            return execute_vec_muldiv_macc(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_bytes, sew_bits, nreg, vl, vstart, trap_cause, trap_tval);
        }
        if (f6 >= 0x30U && f6 <= 0x3FU) {
            return execute_vec_widening(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes, lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
        }
        goto illegal;
    }

    /* OPMVX (6) */
    if (f3 == 6U) {
        if (f6 == 0x10U) { /* vmv.s.x */
            if (!vm || vs2 != 0U) goto illegal;
            if (vl > 0U && vstart == 0U) {
                vec_set_elem(ctx, vd, 0U, sew_bytes, ctx->regs[rs1]);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (f6 == 0x0EU || f6 == 0x0FU) { /* vslide1up / vslide1down */
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint64_t x_val = ctx->regs[rs1];
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t v = (f6 == 0x0EU)
                    ? ((i == 0U) ? x_val : vec_get_elem_u(ctx, vs2, i - 1U, sew_bytes))
                    : ((i == vl - 1U) ? x_val : vec_get_elem_u(ctx, vs2, i + 1U, sew_bytes));
                vec_buf_set_elem(out, i, sew_bytes, v);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (f6 >= 0x20U && f6 <= 0x2FU) {
            return execute_vec_muldiv_macc(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_bytes, sew_bits, nreg, vl, vstart, trap_cause, trap_tval);
        }
        if (f6 >= 0x30U && f6 <= 0x3FU) {
            return execute_vec_widening(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes, lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
        }
        goto illegal;
    }

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return false;
}

RV_INLINE int execute_insn32(rv64_cpu_t *ctx, uint32_t insn, int insn_len,
                             uint64_t *out_next_pc, uint64_t *trap_cause, uint64_t *trap_tval) {
    uint32_t opcode = insn & 0x7FU;
    uint32_t rd = (insn >> 7) & 0x1FU;
    uint32_t f3 = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint32_t rs2 = (insn >> 20) & 0x1FU;
    uint32_t f7 = (insn >> 25) & 0x7FU;

    uint64_t next_pc = ctx->pc + (uint64_t)(uint32_t)insn_len;

    switch (opcode) {
        case 0x37: { /* LUI */
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(insn & 0xFFFFF000U);
            break;
        }
        case 0x17: { /* AUIPC */
            if (rd != 0U) ctx->regs[rd] = ctx->pc + sext32_to_64(insn & 0xFFFFF000U);
            break;
        }
        case 0x6F: { /* JAL */
            uint64_t target = ctx->pc + imm_j(insn);
            if (RV_UNLIKELY((target & 1ULL) != 0ULL)) {
                *trap_cause = RV_CAUSE_INSN_MISALIGNED;
                *trap_tval = target;
                return STEP_TRAP;
            }
            if (rd != 0U) ctx->regs[rd] = next_pc;
            next_pc = target;
            break;
        }
        case 0x67: { /* JALR */
            if (RV_UNLIKELY(f3 != 0U)) goto illegal;
            uint64_t target = (ctx->regs[rs1] + imm_i(insn)) & ~1ULL;
            if (rd != 0U) ctx->regs[rd] = next_pc;
            next_pc = target;
            break;
        }
        case 0x63: { /* BRANCH */
            uint64_t a = ctx->regs[rs1];
            uint64_t b = ctx->regs[rs2];
            bool taken;
            switch (f3) {
                case 0: taken = (a == b); break;
                case 1: taken = (a != b); break;
                case 4: taken = ((int64_t)a < (int64_t)b); break;
                case 5: taken = ((int64_t)a >= (int64_t)b); break;
                case 6: taken = (a < b); break;
                case 7: taken = (a >= b); break;
                default: goto illegal;
            }
            if (taken) {
                next_pc = ctx->pc + imm_b(insn);
            }
            break;
        }
        case 0x03: { /* LOAD */
            uint64_t addr = ctx->regs[rs1] + imm_i(insn);
            uint64_t raw = 0ULL;
            int width;
            bool is_signed;
            switch (f3) {
                case 0: width = 1; is_signed = true;  break; /* LB */
                case 1: width = 2; is_signed = true;  break; /* LH */
                case 2: width = 4; is_signed = true;  break; /* LW */
                case 3: width = 8; is_signed = false; break; /* LD */
                case 4: width = 1; is_signed = false; break; /* LBU */
                case 5: width = 2; is_signed = false; break; /* LHU */
                case 6: width = 4; is_signed = false; break; /* LWU */
                default: goto illegal;
            }
            int st = guest_load(ctx, addr, width, is_signed, false, rd, next_pc, &raw, trap_cause, trap_tval);
            if (RV_UNLIKELY(st != STEP_OK)) return st;
            if (rd != 0U) {
                uint64_t val;
                if (width == 1)      val = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                else if (width == 2) val = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                else if (width == 4) val = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                else                 val = raw;
                ctx->regs[rd] = val;
            }
            break;
        }
        case 0x07: { /* LOAD-FP (FLW, FLD) + Vector Load (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!csr_is_fp_enabled(ctx)) goto illegal;
                uint64_t addr = ctx->regs[rs1] + imm_i(insn);
                int width = (f3 == 2U) ? 4 : 8;
                uint64_t raw = 0ULL;
                int st = guest_load(ctx, addr, width, false, true, rd, next_pc, &raw, trap_cause, trap_tval);
                if (RV_UNLIKELY(st != STEP_OK)) return st;
                ctx->fregs[rd] = (width == 4) ? fp_box_f32_bits((uint32_t)raw) : raw;
                csr_mark_fp_dirty(ctx);
            } else {
                if (!execute_vector_load(ctx, insn, trap_cause, trap_tval)) return STEP_TRAP;
            }
            break;
        }
        case 0x23: { /* STORE */
            uint64_t addr = ctx->regs[rs1] + imm_s(insn);
            uint64_t val = ctx->regs[rs2];
            int width;
            switch (f3) {
                case 0: width = 1; break;
                case 1: width = 2; break;
                case 2: width = 4; break;
                case 3: width = 8; break;
                default: goto illegal;
            }
            int st = guest_store(ctx, addr, width, val, next_pc, trap_cause, trap_tval);
            if (RV_UNLIKELY(st != STEP_OK)) return st;
            break;
        }
        case 0x27: { /* STORE-FP (FSW, FSD) + Vector Store (RVV 1.0) */
            if (f3 == 2U || f3 == 3U) {
                if (!csr_is_fp_enabled(ctx)) goto illegal;
                uint64_t addr = ctx->regs[rs1] + imm_s(insn);
                int width = (f3 == 2U) ? 4 : 8;
                uint64_t val = ctx->fregs[rs2];
                int st = guest_store(ctx, addr, width, val, next_pc, trap_cause, trap_tval);
                if (RV_UNLIKELY(st != STEP_OK)) return st;
            } else {
                if (!execute_vector_store(ctx, insn, trap_cause, trap_tval)) return STEP_TRAP;
            }
            break;
        }
        case 0x43:
        case 0x47:
        case 0x4B:
        case 0x4F: { /* FMADD / FMSUB / FNMSUB / FNMADD */
            if (!execute_fma(ctx, opcode, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x53: { /* OP-FP */
            if (!execute_op_fp(ctx, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x57: { /* OP-V (RVV 1.0) */
            if (!execute_op_v(ctx, insn, trap_cause, trap_tval)) return STEP_TRAP;
            break;
        }
        case 0x13: { /* OP-IMM (64-bit) */
            uint64_t a = ctx->regs[rs1];
            uint64_t imm = imm_i(insn);
            uint64_t res;
            switch (f3) {
                case 0: res = a + imm; break;
                case 2: res = ((int64_t)a < (int64_t)imm) ? 1ULL : 0ULL; break;
                case 3: res = (a < imm) ? 1ULL : 0ULL; break;
                case 4: res = a ^ imm; break;
                case 6: res = a | imm; break;
                case 7: res = a & imm; break;
                case 1: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    uint32_t shamt = imm12 & 0x3FU;
                    if (top6 == 0x00U) {
                        res = a << shamt;
                    } else if (top6 == 0x0AU) { /* BSETI (Zbs) */
                        res = a | (1ULL << shamt);
                    } else if (top6 == 0x12U) { /* BCLRI (Zbs) */
                        res = a & ~(1ULL << shamt);
                    } else if (top6 == 0x1AU) { /* BINVI (Zbs) */
                        res = a ^ (1ULL << shamt);
                    } else if (imm12 == 0x600U) { /* CLZ (Zbb) */
                        res = rv_clz64(a);
                    } else if (imm12 == 0x601U) { /* CTZ (Zbb) */
                        res = rv_ctz64(a);
                    } else if (imm12 == 0x602U) { /* CPOP (Zbb) */
                        res = rv_cpop64(a);
                    } else if (imm12 == 0x604U) { /* SEXT.B (Zbb) */
                        res = (uint64_t)(int64_t)(int8_t)a;
                    } else if (imm12 == 0x605U) { /* SEXT.H (Zbb) */
                        res = (uint64_t)(int64_t)(int16_t)a;
                    } else {
                        goto illegal;
                    }
                    break;
                }
                case 5: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    uint32_t shamt = imm12 & 0x3FU;
                    if (top6 == 0x00U) {
                        res = a >> shamt;
                    } else if (top6 == 0x10U) {
                        res = (uint64_t)((int64_t)a >> shamt);
                    } else if (top6 == 0x18U) { /* RORI (Zbb) */
                        res = rv_ror64(a, shamt);
                    } else if (top6 == 0x12U) { /* BEXTI (Zbs) */
                        res = (a >> shamt) & 1ULL;
                    } else if (imm12 == 0x287U) { /* ORC.B (Zbb) */
                        res = rv_orc_b(a);
                    } else if (imm12 == 0x6B8U) { /* REV8 (Zbb RV64) */
                        res = __builtin_bswap64(a);
                    } else {
                        goto illegal;
                    }
                    break;
                }
                default: goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = res;
            break;
        }
        case 0x1B: { /* OP-IMM-32 (RV64I word ops + Zba SLLI.UW + Zbb CLZW/CTZW/CPOPW/RORIW) */
            uint32_t a = (uint32_t)ctx->regs[rs1];
            uint32_t res;
            switch (f3) {
                case 0: /* ADDIW */
                    res = a + (uint32_t)imm_i(insn);
                    break;
                case 1: {
                    uint32_t top6 = insn >> 26;
                    uint32_t imm12 = (insn >> 20) & 0xFFFU;
                    if (f7 == 0x00U) { /* SLLIW */
                        res = a << (rs2 & 0x1FU);
                    } else if (top6 == 0x02U) { /* SLLI.UW (Zba: full 64-bit) */
                        if (rd != 0U) ctx->regs[rd] = ((uint64_t)a) << (imm12 & 0x3FU);
                        goto op_imm_32_done;
                    } else if (imm12 == 0x600U) { /* CLZW (Zbb) */
                        res = rv_clz32(a);
                    } else if (imm12 == 0x601U) { /* CTZW (Zbb) */
                        res = rv_ctz32(a);
                    } else if (imm12 == 0x602U) { /* CPOPW (Zbb) */
                        res = rv_cpop32(a);
                    } else {
                        goto illegal;
                    }
                    break;
                }
                case 5: /* SRLIW / SRAIW / RORIW */
                    if (f7 == 0x00U) {
                        res = a >> (rs2 & 0x1FU);
                    } else if (f7 == 0x20U) {
                        res = (uint32_t)((int32_t)a >> (rs2 & 0x1FU));
                    } else if (f7 == 0x30U) { /* RORIW (Zbb) */
                        res = rv_ror32(a, rs2 & 0x1FU);
                    } else {
                        goto illegal;
                    }
                    break;
                default: goto illegal;
            }
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(res);
op_imm_32_done:
            break;
        }
        case 0x33: { /* OP (64-bit R-type + RV64M) */
            uint64_t a = ctx->regs[rs1];
            uint64_t b = ctx->regs[rs2];
            uint64_t res;
            if (f7 == 0x01U) {
                switch (f3) {
                    case 0: res = a * b; break;
                    case 1: /* MULH */
                        res = (uint64_t)((unsigned __int128)((__int128)(int64_t)a * (__int128)(int64_t)b) >> 64);
                        break;
                    case 2: /* MULHSU */
                        res = (uint64_t)((unsigned __int128)((__int128)(int64_t)a * (__int128)(uint64_t)b) >> 64);
                        break;
                    case 3: /* MULHU */
                        res = (uint64_t)(((unsigned __int128)a * (unsigned __int128)b) >> 64);
                        break;
                    case 4: /* DIV */
                        if (b == 0ULL) res = UINT64_MAX;
                        else if ((int64_t)a == INT64_MIN && (int64_t)b == -1LL) res = (uint64_t)INT64_MIN;
                        else res = (uint64_t)((int64_t)a / (int64_t)b);
                        break;
                    case 5: /* DIVU */
                        res = (b == 0ULL) ? UINT64_MAX : (a / b);
                        break;
                    case 6: /* REM */
                        if (b == 0ULL) res = a;
                        else if ((int64_t)a == INT64_MIN && (int64_t)b == -1LL) res = 0ULL;
                        else res = (uint64_t)((int64_t)a % (int64_t)b);
                        break;
                    case 7: /* REMU */
                        res = (b == 0ULL) ? a : (a % b);
                        break;
                    default: goto illegal;
                }
            } else {
                switch (f3) {
                    case 0:
                        if (f7 == 0x00U) res = a + b;
                        else if (f7 == 0x20U) res = a - b;
                        else goto illegal;
                        break;
                    case 1:
                        if (f7 == 0x00U) res = a << (b & 0x3FU);
                        else if (f7 == 0x14U) res = a | (1ULL << (b & 0x3FU)); /* BSET */
                        else if (f7 == 0x24U) res = a & ~(1ULL << (b & 0x3FU)); /* BCLR */
                        else if (f7 == 0x30U) res = rv_rol64(a, (uint32_t)b); /* ROL */
                        else if (f7 == 0x34U) res = a ^ (1ULL << (b & 0x3FU)); /* BINV */
                        else goto illegal;
                        break;
                    case 2:
                        if (f7 == 0x00U) res = ((int64_t)a < (int64_t)b) ? 1ULL : 0ULL;
                        else if (f7 == 0x10U) res = (a << 1) + b; /* SH1ADD */
                        else goto illegal;
                        break;
                    case 3:
                        if (f7 != 0x00U) goto illegal;
                        res = (a < b) ? 1ULL : 0ULL;
                        break;
                    case 4:
                        if (f7 == 0x00U) res = a ^ b;
                        else if (f7 == 0x05U) res = ((int64_t)a < (int64_t)b) ? a : b; /* MIN */
                        else if (f7 == 0x10U) res = (a << 2) + b; /* SH2ADD */
                        else if (f7 == 0x20U) res = ~(a ^ b); /* XNOR */
                        else goto illegal;
                        break;
                    case 5:
                        if (f7 == 0x00U) res = a >> (b & 0x3FU);
                        else if (f7 == 0x05U) res = (a < b) ? a : b; /* MINU */
                        else if (f7 == 0x20U) res = (uint64_t)((int64_t)a >> (b & 0x3FU));
                        else if (f7 == 0x24U) res = (a >> (b & 0x3FU)) & 1ULL; /* BEXT */
                        else if (f7 == 0x30U) res = rv_ror64(a, (uint32_t)b); /* ROR */
                        else goto illegal;
                        break;
                    case 6:
                        if (f7 == 0x00U) res = a | b;
                        else if (f7 == 0x05U) res = ((int64_t)a > (int64_t)b) ? a : b; /* MAX */
                        else if (f7 == 0x10U) res = (a << 3) + b; /* SH3ADD */
                        else if (f7 == 0x20U) res = a | ~b; /* ORN */
                        else goto illegal;
                        break;
                    case 7:
                        if (f7 == 0x00U) res = a & b;
                        else if (f7 == 0x05U) res = (a > b) ? a : b; /* MAXU */
                        else if (f7 == 0x20U) res = a & ~b; /* ANDN */
                        else goto illegal;
                        break;
                    default: goto illegal;
                }
            }
            if (rd != 0U) ctx->regs[rd] = res;
            break;
        }
        case 0x3B: { /* OP-32 (RV64I/M word R-type + Zba *.UW + Zbb ZEXT.H/ROLW/RORW) */
            if (f7 == 0x04U && f3 == 0U) { /* ADD.UW (Zba: full 64-bit) */
                if (rd != 0U) ctx->regs[rd] = ((uint64_t)(uint32_t)ctx->regs[rs1]) + ctx->regs[rs2];
                break;
            }
            if (f7 == 0x10U && (f3 == 2U || f3 == 4U || f3 == 6U)) { /* SH{1,2,3}ADD.UW (Zba: full 64-bit) */
                uint32_t sh = f3 >> 1;
                if (rd != 0U) ctx->regs[rd] = (((uint64_t)(uint32_t)ctx->regs[rs1]) << sh) + ctx->regs[rs2];
                break;
            }
            if (f7 == 0x04U && f3 == 4U && rs2 == 0U) { /* ZEXT.H (Zbb RV64) */
                if (rd != 0U) ctx->regs[rd] = (uint64_t)(uint16_t)ctx->regs[rs1];
                break;
            }
            uint32_t a = (uint32_t)ctx->regs[rs1];
            uint32_t b = (uint32_t)ctx->regs[rs2];
            uint32_t res;
            if (f7 == 0x01U) {
                switch (f3) {
                    case 0: res = a * b; break;
                    case 4: /* DIVW */
                        if (b == 0U) res = UINT32_MAX;
                        else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = (uint32_t)INT32_MIN;
                        else res = (uint32_t)((int32_t)a / (int32_t)b);
                        break;
                    case 5: /* DIVUW */
                        res = (b == 0U) ? UINT32_MAX : (a / b);
                        break;
                    case 6: /* REMW */
                        if (b == 0U) res = a;
                        else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = 0U;
                        else res = (uint32_t)((int32_t)a % (int32_t)b);
                        break;
                    case 7: /* REMUW */
                        res = (b == 0U) ? a : (a % b);
                        break;
                    default: goto illegal;
                }
            } else {
                switch (f3) {
                    case 0:
                        if (f7 == 0x00U) res = a + b;
                        else if (f7 == 0x20U) res = a - b;
                        else goto illegal;
                        break;
                    case 1:
                        if (f7 == 0x00U) res = a << (b & 0x1FU);
                        else if (f7 == 0x30U) res = rv_rol32(a, b); /* ROLW */
                        else goto illegal;
                        break;
                    case 5:
                        if (f7 == 0x00U) res = a >> (b & 0x1FU);
                        else if (f7 == 0x20U) res = (uint32_t)((int32_t)a >> (b & 0x1FU));
                        else if (f7 == 0x30U) res = rv_ror32(a, b); /* RORW */
                        else goto illegal;
                        break;
                    default: goto illegal;
                }
            }
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(res);
            break;
        }
        case 0x0F: { /* MISC-MEM (FENCE, FENCE.I — coherent via store-time SMC tracking) */
            if (f3 != 0U && f3 != 1U) {
                goto illegal;
            }
            break;
        }
        case 0x2F: { /* AMO (RV64A) */
            if (!execute_atomic(ctx, insn, rd, f3, rs1, rs2, trap_cause, trap_tval)) {
                return STEP_TRAP;
            }
            break;
        }
        case 0x73: { /* SYSTEM */
            if (f3 == 0U) {
                if (insn == 0x00000073U) { /* ECALL */
                    if (ctx->privilege == RV_PRIV_U) {
                        *trap_cause = RV_CAUSE_ECALL_U;
                        *trap_tval = 0ULL;
                        return STEP_TRAP;
                    } else if (ctx->privilege == RV_PRIV_S) {
                        if (ctx->host_sbi_enabled != 0) {
                            ctx->pending_ecall_len = insn_len;
                            return STEP_SBI_ECALL;
                        }
                        *trap_cause = RV_CAUSE_ECALL_S;
                        *trap_tval = 0ULL;
                        return STEP_TRAP;
                    } else {
                        ctx->pending_ecall_len = insn_len;
                        return STEP_ECALL;
                    }
                } else if (insn == 0x00100073U) { /* EBREAK */
                    *trap_cause = RV_CAUSE_BREAKPOINT;
                    *trap_tval = ctx->pc;
                    return STEP_TRAP;
                } else if (insn == 0x10200073U) { /* SRET */
                    if (ctx->privilege < RV_PRIV_S) goto illegal;
                    uint64_t mstatus = ctx->mstatus;
                    if (ctx->privilege == RV_PRIV_S && (mstatus & RV_MSTATUS_TSR) != 0ULL) goto illegal;
                    ctx->res_valid = 0;
                    int spp = ((mstatus & RV_MSTATUS_SPP) != 0ULL) ? RV_PRIV_S : RV_PRIV_U;
                    bool spie = (mstatus & RV_MSTATUS_SPIE) != 0ULL;
                    uint64_t next_mstatus = (mstatus & ~(RV_MSTATUS_SIE | RV_MSTATUS_SPP | RV_MSTATUS_MPRV)) |
                                            RV_MSTATUS_SPIE;
                    if (spie) next_mstatus |= RV_MSTATUS_SIE;
                    csr_set_mstatus(ctx, next_mstatus);
                    ctx->privilege = spp;
                    next_pc = ctx->sepc;
                } else if (insn == 0x30200073U) { /* MRET */
                    if (ctx->privilege != RV_PRIV_M) goto illegal;
                    ctx->res_valid = 0;
                    uint64_t mstatus = ctx->mstatus;
                    int mpp = (int)((mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
                    bool mpie = (mstatus & RV_MSTATUS_MPIE) != 0ULL;
                    uint64_t next_mstatus = (mstatus & ~(RV_MSTATUS_MIE | RV_MSTATUS_MPP_MASK)) |
                                            RV_MSTATUS_MPIE;
                    if (mpie) next_mstatus |= RV_MSTATUS_MIE;
                    if (mpp != RV_PRIV_M) next_mstatus &= ~RV_MSTATUS_MPRV;
                    csr_set_mstatus(ctx, next_mstatus);
                    ctx->privilege = mpp;
                    next_pc = ctx->mepc;
                } else if (insn == 0x10500073U) { /* WFI */
                    if (ctx->privilege == RV_PRIV_U ||
                        (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TW) != 0ULL)) {
                        goto illegal;
                    }
                    *out_next_pc = next_pc;
                    return STEP_WFI;
                } else if (f7 == 0x09U && rd == 0U) { /* SFENCE.VMA */
                    if (ctx->privilege < RV_PRIV_S) goto illegal;
                    if (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TVM) != 0ULL) goto illegal;
                    if (rs1 == 0U) {
                        tlb_flush(ctx);
                        rv64_jit_invalidate_va_cache(ctx);
                    } else {
                        uint64_t sf_va = ctx->regs[rs1];
                        if (rv64_tlb_flush_va(ctx, sf_va)) {
                            rv64_jit_invalidate_va_cache(ctx);
                        } else {
                            rv64_jit_invalidate_va_page(ctx, sf_va);
                        }
                    }
                } else {
                    goto illegal;
                }
            } else {
                if (!execute_csr(ctx, insn, rd, f3, rs1, trap_cause, trap_tval)) {
                    return STEP_TRAP;
                }
            }
            break;
        }
        default:
            goto illegal;
    }

    *out_next_pc = next_pc;
    return STEP_OK;

illegal:
    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
    *trap_tval = (uint64_t)insn;
    return STEP_TRAP;
}

/* ============================================================================
 * Instruction Fetch (Fast Bare & Fast Sv39 TLB Paths + Exact Slow Path)
 * ========================================================================== */

RV_INLINE bool fetch16_phys(const rv64_cpu_t *ctx, uint64_t pa, uint16_t *out_half,
                            uint64_t *trap_cause, uint64_t *trap_tval) {
    if (RV_LIKELY(ram_in_bounds(ctx, pa, 2ULL))) {
        *out_half = ram_read_u16_off(ctx, pa - ctx->ram_base);
        return true;
    }
    if ((pa & 1ULL) == 0ULL) {
        const uint8_t *pf_page = pflash_resolve_read_page(ctx, pa & ~0xFFFULL);
        if (pf_page != NULL) {
            *out_half = read_le16(pf_page + (pa & 0xFFFULL));
            return true;
        }
    }
    *trap_cause = RV_CAUSE_INSN_ACCESS_FAULT;
    *trap_tval = pa;
    return false;
}

RV_INLINE bool fetch_insn(rv64_cpu_t *ctx, uint32_t *out_insn, int *out_len,
                          uint64_t *trap_cause, uint64_t *trap_tval) {
    uint64_t pc = ctx->pc;
    if (RV_UNLIKELY((pc & 1ULL) != 0ULL)) {
        *trap_cause = RV_CAUSE_INSN_MISALIGNED;
        *trap_tval = pc;
        return false;
    }

    uint16_t low16;
    if (ctx->privilege == RV_PRIV_M || ctx->satp == 0ULL) {
        /* Ultra-fast M-mode / Bare RAM fetch path */
        uint64_t off = pc - ctx->ram_base;
        if (RV_LIKELY(ctx->ram_size >= 4ULL && off <= ctx->ram_size - 4ULL &&
                      (off & RV_RAM_PAGE_MASK) <= RV_RAM_PAGE_SIZE - 4U)) {
            const uint8_t *page = ctx->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)];
            uint32_t poff = (uint32_t)(off & RV_RAM_PAGE_MASK);
            low16 = page ? read_le16(page + poff) : 0U;
            if ((low16 & 0x3U) != 0x3U) {
                *out_len = 2;
                if (RV_UNLIKELY(!rv64_expand_compressed(low16, out_insn))) {
                    *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                    *trap_tval = (uint64_t)low16;
                    return false;
                }
                return true;
            }
            uint16_t high16 = page ? read_le16(page + poff + 2U) : 0U;
            *out_len = 4;
            *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
            return true;
        }

        /* Fast M-mode / Bare PFlash XIP fetch path (same 4 KiB page) */
        {
            const uint8_t *pf_page = pflash_resolve_read_page(ctx, pc & ~0xFFFULL);
            if (pf_page != NULL) {
                uint32_t poff = (uint32_t)(pc & 0xFFFULL);
                low16 = read_le16(pf_page + poff);
                if ((low16 & 0x3U) != 0x3U) {
                    *out_len = 2;
                    if (RV_UNLIKELY(!rv64_expand_compressed(low16, out_insn))) {
                        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                        *trap_tval = (uint64_t)low16;
                        return false;
                    }
                    return true;
                }
                if (RV_LIKELY(poff != 0xFFEU)) {
                    uint16_t high16 = read_le16(pf_page + poff + 2U);
                    *out_len = 4;
                    *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
                    return true;
                }
                uint16_t high16;
                if (!fetch16_phys(ctx, pc + 2ULL, &high16, trap_cause, trap_tval)) {
                    return false;
                }
                *out_len = 4;
                *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
                return true;
            }
        }

        if (!fetch16_phys(ctx, pc, &low16, trap_cause, trap_tval)) {
            return false;
        }
        if ((low16 & 0x3U) != 0x3U) {
            *out_len = 2;
            if (!rv64_expand_compressed(low16, out_insn)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)low16;
                return false;
            }
            return true;
        }
        uint16_t high16;
        if (!fetch16_phys(ctx, pc + 2ULL, &high16, trap_cause, trap_tval)) {
            return false;
        }
        *out_len = 4;
        *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
        return true;
    }

    /* Sv39 translated fetch */
    uint64_t pa_low;
    uint8_t *hp_low = NULL;
    if (RV_UNLIKELY(!mmu_translate(ctx, pc, RV_ACC_FETCH, &pa_low, &hp_low, trap_cause, trap_tval))) {
        return false;
    }

    uint32_t page_off = (uint32_t)(pc & 0xFFFULL);
    if (RV_LIKELY(hp_low != NULL)) {
        low16 = read_le16(hp_low + page_off);
        if ((low16 & 0x3U) != 0x3U) {
            *out_len = 2;
            if (RV_UNLIKELY(!rv64_expand_compressed(low16, out_insn))) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)low16;
                return false;
            }
            return true;
        }
        if (RV_LIKELY(page_off != 0xFFEU)) {
            uint16_t high16 = read_le16(hp_low + page_off + 2U);
            *out_len = 4;
            *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
            return true;
        }
    } else {
        if (!fetch16_phys(ctx, pa_low, &low16, trap_cause, trap_tval)) {
            return false;
        }
        if ((low16 & 0x3U) != 0x3U) {
            *out_len = 2;
            if (!rv64_expand_compressed(low16, out_insn)) {
                *trap_cause = RV_CAUSE_ILLEGAL_INSN;
                *trap_tval = (uint64_t)low16;
                return false;
            }
            return true;
        }
    }

    uint64_t pa_high;
    if (page_off != 0xFFEU) {
        pa_high = pa_low + 2ULL;
    } else {
        if (!mmu_translate(ctx, pc + 2ULL, RV_ACC_FETCH, &pa_high, NULL, trap_cause, trap_tval)) {
            return false;
        }
    }
    uint16_t high16;
    if (!fetch16_phys(ctx, pa_high, &high16, trap_cause, trap_tval)) {
        return false;
    }
    *out_len = 4;
    *out_insn = (uint32_t)low16 | ((uint32_t)high16 << 16);
    return true;
}

/* ============================================================================
 * CLINT Sync Helper
 * ========================================================================== */

RV_INLINE void clint_sync_to_cpu(rv64_cpu_t *ctx, uint64_t mtime, uint64_t mtimecmp,
                                 uint64_t stimecmp, bool sbi_timer_armed, int msip) {
    ctx->time_value = mtime;
    if (msip != 0) {
        ctx->mip |= RV_MIP_MSIP;
    } else {
        ctx->mip &= ~RV_MIP_MSIP;
    }
    if (mtime >= mtimecmp) {
        ctx->mip |= RV_MIP_MTIP;
    } else {
        ctx->mip &= ~RV_MIP_MTIP;
    }
    if (sbi_timer_armed) {
        if (mtime >= stimecmp) {
            ctx->mip |= RV_MIP_STIP;
        } else {
            ctx->mip &= ~RV_MIP_STIP;
        }
    }
}

/* ============================================================================
 * TCG Zero-Fallback Typed C Runtime Helpers (100% Interpreter Parity!)
 * ========================================================================== */

void rv64_clint_flush_steps(rv64_cpu_t *ctx, int64_t current_r12) {
    rv64_clint_live_t *clint = ctx->jit_clint_live;
    if (clint == NULL) {
        return;
    }
    int64_t delta = clint->jit_budget_base - current_r12;
    if (delta <= 0) {
        return;
    }
    clint->jit_budget_base = current_r12;
    ctx->mcycle += (uint64_t)delta;
    ctx->minstret += (uint64_t)delta;
    clint->clint_accum += (uint32_t)delta;
    if (clint->clint_accum >= 256U) {
        uint32_t batches = clint->clint_accum >> 8;
        clint->clint_accum &= 255U;
        if (clint->has_clint) {
            clint->mtime += (uint64_t)batches * clint->ticks_per_256;
            clint_sync_to_cpu(ctx, clint->mtime, clint->mtimecmp,
                              clint->stimecmp, clint->sbi_timer_armed, clint->msip);
        }
    }
}

int rv64_jit_handle_trap_raw(rv64_cpu_t *ctx, uint64_t cause, uint64_t tval) {
    return handle_trap(ctx, cause, tval);
}

int64_t rv64_jit_helper_trap(rv64_cpu_t *ctx, uint64_t cause, uint64_t tval, uint64_t retired_before) {
    int tres = handle_trap(ctx, cause, tval);
    if (tres == RV_EXIT_UNHANDLED_TRAP) {
        ctx->jit_exit_code = RV_EXIT_UNHANDLED_TRAP;
        return (int64_t)retired_before;
    }
    /* Exact STEP_TRAP parity: trap consumes 1 step & 1 clint_accum, NOT mcycle/minstret! */
    ctx->mcycle--;
    ctx->minstret--;
    ctx->jit_flags_dirty = 1U;
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_ld_slow(rv64_cpu_t *ctx, uint64_t insn64, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->softmmu_fault_pending != 0U) {
        ctx->softmmu_fault_pending = 0U;
        return rv64_jit_helper_trap(ctx, ctx->softmmu_fault_cause, ctx->softmmu_fault_tval, retired_before);
    }

    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint32_t rd   = (insn >> 7) & 0x1FU;
    uint32_t f3   = (insn >> 12) & 0x7U;
    uint32_t rs1  = (insn >> 15) & 0x1FU;
    uint64_t addr = ctx->regs[rs1] + imm_i(insn);
    uint64_t next_pc = ctx->pc + insn_len;
    bool is_fp = (op == 0x07U);
    int width;
    bool is_signed;
    if (is_fp) {
        width = (f3 == 2U) ? 4 : 8;
        is_signed = false;
    } else {
        width = (f3 == 0U || f3 == 4U) ? 1 :
                (f3 == 1U || f3 == 5U) ? 2 :
                (f3 == 2U || f3 == 6U) ? 4 : 8;
        is_signed = (f3 <= 2U);
    }

    uint64_t raw = 0ULL;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    int st = guest_load(ctx, addr, width, is_signed, is_fp, rd, next_pc, &raw, &tc, &tv);
    if (st == STEP_OK) {
        if (is_fp) {
            ctx->fregs[rd] = (width == 4) ? fp_box_f32_bits((uint32_t)raw) : raw;
            csr_mark_fp_dirty(ctx);
        } else if (rd != 0U) {
            uint64_t val;
            if (width == 1)      val = is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
            else if (width == 2) val = is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
            else if (width == 4) val = is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
            else                 val = raw;
            ctx->regs[rd] = val;
        }
        ctx->pc = next_pc;
        return (int64_t)(retired_before + 1ULL);
    }
    if (st == STEP_TRAP) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    /* STEP_MMIO_READ: vm-exit directly to Java (0 interpreter steps!) */
    ctx->jit_exit_code = RV_EXIT_MMIO_READ;
    ctx->jit_vm_exit_steps++;
    return (int64_t)retired_before;
}

int64_t rv64_jit_helper_st_slow(rv64_cpu_t *ctx, uint64_t insn64, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->softmmu_fault_pending != 0U) {
        ctx->softmmu_fault_pending = 0U;
        return rv64_jit_helper_trap(ctx, ctx->softmmu_fault_cause, ctx->softmmu_fault_tval, retired_before);
    }

    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint32_t f3   = (insn >> 12) & 0x7U;
    uint32_t rs1  = (insn >> 15) & 0x1FU;
    uint32_t rs2  = (insn >> 20) & 0x1FU;
    uint64_t addr = ctx->regs[rs1] + imm_s(insn);
    uint64_t next_pc = ctx->pc + insn_len;
    bool is_fp = (op == 0x27U);
    int width = is_fp ? ((f3 == 2U) ? 4 : 8) :
                ((f3 == 0U) ? 1 : (f3 == 1U) ? 2 : (f3 == 2U) ? 4 : 8);
    uint64_t val = is_fp ? ctx->fregs[rs2] : ctx->regs[rs2];

    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    int st = guest_store(ctx, addr, width, val, next_pc, &tc, &tv);
    if (st == STEP_OK) {
        ctx->pc = next_pc;
        return (int64_t)(retired_before + 1ULL);
    }
    if (st == STEP_TRAP) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    /* STEP_MMIO_WRITE: vm-exit directly to Java (0 interpreter steps!) */
    ctx->jit_exit_code = RV_EXIT_MMIO_WRITE;
    ctx->jit_vm_exit_steps++;
    return (int64_t)retired_before;
}

int64_t rv64_jit_helper_amo_slow(rv64_cpu_t *ctx, uint64_t insn64, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->softmmu_fault_pending != 0U) {
        ctx->softmmu_fault_pending = 0U;
        return rv64_jit_helper_trap(ctx, ctx->softmmu_fault_cause, ctx->softmmu_fault_tval, retired_before);
    }

    uint32_t insn = (uint32_t)insn64;
    uint32_t rd   = (insn >> 7) & 0x1FU;
    uint32_t f3   = (insn >> 12) & 0x7U;
    uint32_t rs1  = (insn >> 15) & 0x1FU;
    uint32_t rs2  = (insn >> 20) & 0x1FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    if (!execute_atomic(ctx, insn, rd, f3, rs1, rs2, &tc, &tv)) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    ctx->pc = ctx->pc + insn_len;
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_ecall(rv64_cpu_t *ctx, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->privilege == RV_PRIV_U) {
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ECALL_U, 0ULL, retired_before);
    }
    if (ctx->privilege == RV_PRIV_S) {
        if (ctx->host_sbi_enabled != 0) {
            ctx->pending_ecall_len = (int32_t)insn_len;
            ctx->jit_exit_code = RV_EXIT_SBI_ECALL;
            ctx->jit_vm_exit_steps++;
            return (int64_t)retired_before;
        }
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ECALL_S, 0ULL, retired_before);
    }
    ctx->pending_ecall_len = (int32_t)insn_len;
    ctx->jit_exit_code = RV_EXIT_ECALL;
    ctx->jit_vm_exit_steps++;
    return (int64_t)retired_before;
}

int64_t rv64_jit_helper_wfi(rv64_cpu_t *ctx, uint64_t insn_len, uint64_t retired_before, uint64_t r12_tb_start) {
    if (ctx->privilege == RV_PRIV_U ||
        (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TW) != 0ULL)) {
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ILLEGAL_INSN, 0x10500073ULL, retired_before);
    }
    ctx->pc = ctx->pc + insn_len;
    int64_t r12_after = (int64_t)r12_tb_start - (int64_t)(retired_before + 1ULL);
    rv64_clint_flush_steps(ctx, r12_after);
    if ((ctx->mip & ctx->mie) != 0ULL) {
        ctx->jit_check_irq = 1U;
    } else {
        ctx->jit_exit_code = RV_EXIT_WFI;
        ctx->jit_vm_exit_steps++;
    }
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_csr(rv64_cpu_t *ctx, uint64_t insn64, uint64_t packed_len_ret, uint64_t r12_tb_start) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t insn_len = (uint32_t)(packed_len_ret & 0xFFULL);
    uint64_t retired_before = packed_len_ret >> 8;
    int64_t r12_at_insn = (int64_t)r12_tb_start - (int64_t)retired_before;

    /* Sync live mcycle, minstret, clint_accum, mtime & mip BEFORE executing CSR op! */
    rv64_clint_flush_steps(ctx, r12_at_insn);

    uint32_t rd  = (insn >> 7) & 0x1FU;
    uint32_t f3  = (insn >> 12) & 0x7U;
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    if (!execute_csr(ctx, insn, rd, f3, rs1, &tc, &tv)) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }

    ctx->pc = ctx->pc + (uint64_t)insn_len;
    bool is_pure_read = (f3 == 2U || f3 == 3U || f3 == 6U || f3 == 7U) && (rs1 == 0U);
    if (!is_pure_read) {
        ctx->jit_flags_dirty = 1U;
        ctx->jit_check_irq = 2U;
    }
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_fp_mid(rv64_cpu_t *ctx, uint64_t insn64) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    if (op == 0x53U) {
        (void)execute_op_fp(ctx, insn, &tc, &tv);
    } else {
        (void)execute_fma(ctx, op, insn, &tc, &tv);
    }
    return 0;
}

int64_t rv64_jit_helper_vec(rv64_cpu_t *ctx, uint64_t insn64, uint64_t packed_len_ret, uint64_t r12_tb_start) {
    (void)r12_tb_start;
    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint32_t insn_len = (uint32_t)(packed_len_ret & 0xFFULL);
    uint64_t retired_before = packed_len_ret >> 8;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    bool ok;
    if (op == 0x07U) {
        ok = execute_vector_load(ctx, insn, &tc, &tv);
    } else if (op == 0x27U) {
        ok = execute_vector_store(ctx, insn, &tc, &tv);
    } else {
        ok = execute_op_v(ctx, insn, &tc, &tv);
    }
    if (!ok) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    ctx->pc = ctx->pc + (uint64_t)insn_len;
    return (int64_t)(retired_before + 1ULL);
}

/* ============================================================================
 * JNI Bridge Functions (com.ocriscv.cpu.NativeCpuBridge)
 * ========================================================================== */

RV_INLINE rv64_cpu_t *handle_to_ctx(jlong handle) {
    return (rv64_cpu_t *)(uintptr_t)handle;
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_create(
    JNIEnv *env, jclass cls, jlong ramBase, jlong ramSize) {
    (void)env;
    (void)cls;
    if (ramSize < 0 || (uint64_t)ramSize > RV_MAX_NATIVE_RAM_BYTES) {
        return 0;
    }
    rv64_cpu_t *ctx = (rv64_cpu_t *)calloc(1U, sizeof(rv64_cpu_t));
    if (ctx == NULL) {
        return 0;
    }
    ctx->ram_base = (uint64_t)ramBase;
    ctx->ram_size = (uint64_t)ramSize;
    ctx->page_count = ram_page_count_for_size(ctx->ram_size);
    if (ctx->page_count > 0U) {
        ctx->pages = (uint8_t **)calloc(ctx->page_count, sizeof(uint8_t *));
        if (ctx->pages == NULL) {
            free(ctx);
            return 0;
        }
    }
    if (!softmmu_init(ctx)) {
        softmmu_destroy(ctx);
        free(ctx->pages);
        free(ctx);
        return 0;
    }
    ctx->tlb_epoch = 1U;
    ctx->time_value = 0ULL;
    ctx->jit_enabled = 1;
    cpu_reset(ctx, ctx->ram_base);
    return (jlong)(uintptr_t)ctx;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_destroy(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    rv64_jit_destroy(ctx);
    vram_destroy(ctx);
    pflash_destroy_all(ctx);
    ram_clear(ctx);
    softmmu_destroy(ctx);
    free(ctx->pages);
    ctx->pages = NULL;
    free(ctx);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_reset(
    JNIEnv *env, jclass cls, jlong handle, jlong entryPc) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    cpu_reset(ctx, (uint64_t)entryPc);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_clearRam(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    ram_clear(ctx);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_resizeRam(
    JNIEnv *env, jclass cls, jlong handle, jlong newSize) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || newSize < 0) {
        return;
    }
    ram_resize(ctx, (uint64_t)newSize);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getAllocatedPageCount(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || ctx->pages == NULL) {
        return 0;
    }
    jint count = 0;
    for (uint32_t i = 0; i < ctx->page_count; i++) {
        if (ctx->pages[i] != NULL) {
            count++;
        }
    }
    return count;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_flushTlb(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    tlb_flush(ctx);
    rv64_jit_invalidate_va_cache(ctx);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_flushJitCache(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    rv64_jit_flush(ctx);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRamByte(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || !ram_in_bounds(ctx, (uint64_t)physAddr, 1ULL)) {
        return 0;
    }
    uint8_t v = ram_read_u8_off(ctx, (uint64_t)physAddr - ctx->ram_base);
    return (jint)(int8_t)v;
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRam16(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || !ram_in_bounds(ctx, (uint64_t)physAddr, 2ULL)) {
        return 0;
    }
    uint16_t v = ram_read_u16_off(ctx, (uint64_t)physAddr - ctx->ram_base);
    return (jint)(int16_t)v;
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRam32(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || !ram_in_bounds(ctx, (uint64_t)physAddr, 4ULL)) {
        return 0;
    }
    uint32_t v = ram_read_u32_off(ctx, (uint64_t)physAddr - ctx->ram_base);
    return (jint)(int32_t)v;
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRam64(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || !ram_in_bounds(ctx, (uint64_t)physAddr, 8ULL)) {
        return 0;
    }
    uint64_t v = ram_read_u64_off(ctx, (uint64_t)physAddr - ctx->ram_base);
    return (jlong)v;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRam8(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jint val) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || !ram_in_bounds(ctx, (uint64_t)physAddr, 1ULL)) {
        return;
    }
    ram_write_u8_off(ctx, (uint64_t)physAddr - ctx->ram_base, (uint8_t)val);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRam16(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jint val) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || !ram_in_bounds(ctx, (uint64_t)physAddr, 2ULL)) {
        return;
    }
    ram_write_u16_off(ctx, (uint64_t)physAddr - ctx->ram_base, (uint16_t)val);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRam32(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jint val) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || !ram_in_bounds(ctx, (uint64_t)physAddr, 4ULL)) {
        return;
    }
    ram_write_u32_off(ctx, (uint64_t)physAddr - ctx->ram_base, (uint32_t)val);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRam64(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jlong val) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || !ram_in_bounds(ctx, (uint64_t)physAddr, 8ULL)) {
        return;
    }
    ram_write_u64_off(ctx, (uint64_t)physAddr - ctx->ram_base, (uint64_t)val);
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRamBytes(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jbyteArray dst, jint dstOff, jint len) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || dst == NULL || dstOff < 0 || len < 0) {
        return JNI_FALSE;
    }
    jsize dst_len = (*env)->GetArrayLength(env, dst);
    if (dstOff > dst_len || len > dst_len - dstOff) {
        return JNI_FALSE;
    }
    if (len == 0) {
        return JNI_TRUE;
    }
    if (!ram_in_bounds(ctx, (uint64_t)physAddr, (uint64_t)(uint32_t)len)) {
        return JNI_FALSE;
    }

    static const jbyte zero_chunk[4096] = { 0 };
    uint64_t cur = (uint64_t)physAddr - ctx->ram_base;
    uint32_t remaining = (uint32_t)len;
    jint cur_dst = dstOff;

    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        uint32_t chunk = RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;

        const uint8_t *page = ctx->pages[page_idx];
        if (page != NULL) {
            (*env)->SetByteArrayRegion(env, dst, cur_dst, (jsize)chunk, (const jbyte *)(page + page_off));
        } else {
            uint32_t zrem = chunk;
            jint zpos = cur_dst;
            while (zrem > 0U) {
                uint32_t zc = zrem < 4096U ? zrem : 4096U;
                (*env)->SetByteArrayRegion(env, dst, zpos, (jsize)zc, zero_chunk);
                zpos += (jint)zc;
                zrem -= zc;
            }
        }
        cur += (uint64_t)chunk;
        cur_dst += (jint)chunk;
        remaining -= chunk;
    }
    return JNI_TRUE;
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRamBytes(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jbyteArray src, jint srcOff, jint len) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || src == NULL || srcOff < 0 || len < 0) {
        return JNI_FALSE;
    }
    jsize src_len = (*env)->GetArrayLength(env, src);
    if (srcOff > src_len || len > src_len - srcOff) {
        return JNI_FALSE;
    }
    if (len == 0) {
        return JNI_TRUE;
    }
    if (!ram_in_bounds(ctx, (uint64_t)physAddr, (uint64_t)(uint32_t)len)) {
        return JNI_FALSE;
    }

    uint64_t cur = (uint64_t)physAddr - ctx->ram_base;
    uint32_t remaining = (uint32_t)len;
    jint cur_src = srcOff;

    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        uint32_t chunk = RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;

        uint8_t *page = ram_get_or_alloc_page(ctx, page_idx);
        if (page == NULL) {
            return JNI_FALSE;
        }
        (*env)->GetByteArrayRegion(env, src, cur_src, (jsize)chunk, (jbyte *)(page + page_off));
        cur += (uint64_t)chunk;
        cur_src += (jint)chunk;
        remaining -= chunk;
    }
    rv64_jit_smc_write_range(ctx, (uint64_t)physAddr - ctx->ram_base, (uint32_t)len);
    return JNI_TRUE;
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_zeroRamBytes(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jint len) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || len < 0) {
        return JNI_FALSE;
    }
    if (len == 0) {
        return JNI_TRUE;
    }
    if (!ram_in_bounds(ctx, (uint64_t)physAddr, (uint64_t)(uint32_t)len)) {
        return JNI_FALSE;
    }

    uint64_t cur = (uint64_t)physAddr - ctx->ram_base;
    uint32_t remaining = (uint32_t)len;
    bool freed_any = false;

    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        uint32_t p_len = ram_page_length(ctx, page_idx);
        uint32_t chunk = p_len - page_off;
        if (chunk > remaining) chunk = remaining;

        uint8_t *page = ctx->pages[page_idx];
        if (page != NULL) {
            if (page_off == 0U && chunk == p_len) {
                free(page);
                ctx->pages[page_idx] = NULL;
                freed_any = true;
            } else {
                memset(page + page_off, 0, chunk);
            }
        }
        cur += (uint64_t)chunk;
        remaining -= chunk;
    }
    if (freed_any) {
        tlb_flush(ctx);
        rv64_jit_invalidate_va_cache(ctx);
    }
    rv64_jit_smc_write_range(ctx, (uint64_t)physAddr - ctx->ram_base, (uint32_t)len);
    return JNI_TRUE;
}

static void copy_cpu_regs_from_jni(
    JNIEnv *env, rv64_cpu_t *ctx, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    jlong rbuf[32];
    jlong fbuf[32];
    jlong cbuf[RV_CSR_ARRAY_LEN];

    (*env)->GetLongArrayRegion(env, regs, 0, 32, rbuf);
    (*env)->GetLongArrayRegion(env, fregs, 0, 32, fbuf);
    (*env)->GetLongArrayRegion(env, csrs, 0, RV_CSR_ARRAY_LEN, cbuf);

    ctx->regs[0] = 0ULL;
    for (int i = 1; i < 32; i++) {
        ctx->regs[i] = (uint64_t)rbuf[i];
    }
    for (int i = 0; i < 32; i++) {
        ctx->fregs[i] = (uint64_t)fbuf[i];
    }

    ctx->pc                = (uint64_t)cbuf[0];
    ctx->privilege         = (int32_t)cbuf[1];
    ctx->host_sbi_enabled  = (cbuf[2] != 0) ? 1 : 0;
    ctx->res_valid         = (cbuf[3] != 0) ? 1 : 0;
    ctx->res_addr          = (uint64_t)cbuf[4];
    ctx->pending_ecall_len = (cbuf[5] == 2) ? 2 : 4;
    ctx->mstatus           = (uint64_t)cbuf[6];
    ctx->misa              = (uint64_t)cbuf[7];
    ctx->medeleg           = (uint64_t)cbuf[8];
    ctx->mideleg           = (uint64_t)cbuf[9];
    ctx->mie               = (uint64_t)cbuf[10];
    ctx->mtvec             = (uint64_t)cbuf[11];
    ctx->mcounteren        = (uint64_t)cbuf[12];
    ctx->mscratch          = (uint64_t)cbuf[13];
    ctx->mepc              = (uint64_t)cbuf[14];
    ctx->mcause            = (uint64_t)cbuf[15];
    ctx->mtval             = (uint64_t)cbuf[16];
    ctx->mip               = (uint64_t)cbuf[17];
    ctx->mcycle            = (uint64_t)cbuf[18];
    ctx->minstret          = (uint64_t)cbuf[19];
    ctx->stvec             = (uint64_t)cbuf[20];
    ctx->scounteren        = (uint64_t)cbuf[21];
    ctx->sscratch          = (uint64_t)cbuf[22];
    ctx->sepc              = (uint64_t)cbuf[23];
    ctx->scause            = (uint64_t)cbuf[24];
    ctx->stval             = (uint64_t)cbuf[25];
    ctx->satp              = (uint64_t)cbuf[26];
    ctx->fcsr              = (uint32_t)(cbuf[27] & 0xFFLL);
    ctx->time_value        = (uint64_t)cbuf[28];
    ctx->vstart            = (uint64_t)cbuf[29] & 0xFFFFULL;
    ctx->vcsr              = (uint32_t)(cbuf[30] & 0x7LL);
    ctx->vl                = ((uint64_t)cbuf[31] > (uint64_t)RV_VLEN) ? (uint64_t)RV_VLEN : (uint64_t)cbuf[31];
    ctx->vtype             = (uint64_t)cbuf[32];
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncStateToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || regs == NULL || fregs == NULL || csrs == NULL) {
        return;
    }

    copy_cpu_regs_from_jni(env, ctx, regs, fregs, csrs);

    ctx->mmio_pending = 0;
    ctx->unhandled_trap_pending = 0;
    ctx->clint_insn_accum = 0U;
    ctx->jit_exec_steps = 0ULL;
    ctx->jit_fallback_steps = 0ULL;
    ctx->jit_vm_exit_steps = 0ULL;
    ctx->jit_exit_code = 0U;
    ctx->softmmu_fault_pending = 0U;
    tlb_flush(ctx);
    rv64_jit_flush(ctx);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncCpuRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || regs == NULL || fregs == NULL || csrs == NULL) {
        return;
    }

    uint64_t old_satp = ctx->satp;
    copy_cpu_regs_from_jni(env, ctx, regs, fregs, csrs);

    ctx->mmio_pending = 0;
    ctx->unhandled_trap_pending = 0;
    if (ctx->satp != old_satp) {
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncStateFromNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || regs == NULL || fregs == NULL || csrs == NULL) {
        return;
    }

    jlong rbuf[32];
    jlong fbuf[32];
    jlong cbuf[RV_CSR_ARRAY_LEN];

    rbuf[0] = 0;
    for (int i = 1; i < 32; i++) {
        rbuf[i] = (jlong)ctx->regs[i];
    }
    for (int i = 0; i < 32; i++) {
        fbuf[i] = (jlong)ctx->fregs[i];
    }

    cbuf[0]  = (jlong)ctx->pc;
    cbuf[1]  = (jlong)ctx->privilege;
    cbuf[2]  = (jlong)(ctx->host_sbi_enabled ? 1 : 0);
    cbuf[3]  = (jlong)(ctx->res_valid ? 1 : 0);
    cbuf[4]  = (jlong)ctx->res_addr;
    cbuf[5]  = (jlong)ctx->pending_ecall_len;
    cbuf[6]  = (jlong)ctx->mstatus;
    cbuf[7]  = (jlong)ctx->misa;
    cbuf[8]  = (jlong)ctx->medeleg;
    cbuf[9]  = (jlong)ctx->mideleg;
    cbuf[10] = (jlong)ctx->mie;
    cbuf[11] = (jlong)ctx->mtvec;
    cbuf[12] = (jlong)ctx->mcounteren;
    cbuf[13] = (jlong)ctx->mscratch;
    cbuf[14] = (jlong)ctx->mepc;
    cbuf[15] = (jlong)ctx->mcause;
    cbuf[16] = (jlong)ctx->mtval;
    cbuf[17] = (jlong)ctx->mip;
    cbuf[18] = (jlong)ctx->mcycle;
    cbuf[19] = (jlong)ctx->minstret;
    cbuf[20] = (jlong)ctx->stvec;
    cbuf[21] = (jlong)ctx->scounteren;
    cbuf[22] = (jlong)ctx->sscratch;
    cbuf[23] = (jlong)ctx->sepc;
    cbuf[24] = (jlong)ctx->scause;
    cbuf[25] = (jlong)ctx->stval;
    cbuf[26] = (jlong)ctx->satp;
    cbuf[27] = (jlong)(ctx->fcsr & 0xFFU);
    cbuf[28] = (jlong)ctx->time_value;
    cbuf[29] = (jlong)ctx->vstart;
    cbuf[30] = (jlong)(ctx->vcsr & 0x7U);
    cbuf[31] = (jlong)ctx->vl;
    cbuf[32] = (jlong)ctx->vtype;

    (*env)->SetLongArrayRegion(env, regs, 0, 32, rbuf);
    (*env)->SetLongArrayRegion(env, fregs, 0, 32, fbuf);
    (*env)->SetLongArrayRegion(env, csrs, 0, RV_CSR_ARRAY_LEN, cbuf);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncVectorRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray vregs) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || vregs == NULL) {
        return;
    }
    jlong vbuf[RV_VREG_LONGS];
    (*env)->GetLongArrayRegion(env, vregs, 0, RV_VREG_LONGS, vbuf);
    for (uint32_t i = 0U; i < RV_VREG_LONGS; i++) {
        ctx->vregs[i] = (uint64_t)vbuf[i];
    }
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncVectorRegsFromNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray vregs) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || vregs == NULL) {
        return;
    }
    jlong vbuf[RV_VREG_LONGS];
    for (uint32_t i = 0U; i < RV_VREG_LONGS; i++) {
        vbuf[i] = (jlong)ctx->vregs[i];
    }
    (*env)->SetLongArrayRegion(env, vregs, 0, RV_VREG_LONGS, vbuf);
}

JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_exportRamSparse(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return NULL;
    }

    uint32_t non_null = 0U;
    uint64_t total_bytes = 4ULL;
    if (ctx->pages != NULL) {
        for (uint32_t i = 0; i < ctx->page_count; i++) {
            if (ctx->pages[i] != NULL) {
                non_null++;
                total_bytes += 8ULL + (uint64_t)ram_page_length(ctx, i);
            }
        }
    }

    if (total_bytes > (uint64_t)INT32_MAX) {
        return NULL;
    }

    jbyteArray out = (*env)->NewByteArray(env, (jsize)total_bytes);
    if (out == NULL) {
        return NULL;
    }

    uint8_t hdr[8];
    write_be32(hdr, non_null);
    (*env)->SetByteArrayRegion(env, out, 0, 4, (const jbyte *)hdr);

    jsize pos = 4;
    if (ctx->pages != NULL) {
        for (uint32_t i = 0; i < ctx->page_count; i++) {
            if (ctx->pages[i] != NULL) {
                uint32_t plen = ram_page_length(ctx, i);
                write_be32(hdr, i);
                write_be32(hdr + 4, plen);
                (*env)->SetByteArrayRegion(env, out, pos, 8, (const jbyte *)hdr);
                pos += 8;
                (*env)->SetByteArrayRegion(env, out, pos, (jsize)plen, (const jbyte *)ctx->pages[i]);
                pos += (jsize)plen;
            }
        }
    }

    return out;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_importRamSparse(
    JNIEnv *env, jclass cls, jlong handle, jbyteArray blob) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || blob == NULL) {
        return;
    }

    jsize blob_len = (*env)->GetArrayLength(env, blob);
    if (blob_len < 4) {
        ram_clear(ctx);
        return;
    }

    ram_clear(ctx);

    uint8_t hdr[8];
    (*env)->GetByteArrayRegion(env, blob, 0, 4, (jbyte *)hdr);
    int32_t page_count = (int32_t)read_be32(hdr);
    if (page_count < 0 || (uint32_t)page_count > ctx->page_count) {
        return;
    }

    jsize pos = 4;
    for (int32_t k = 0; k < page_count; k++) {
        if (pos > blob_len - 8) {
            ram_clear(ctx);
            return;
        }
        (*env)->GetByteArrayRegion(env, blob, pos, 8, (jbyte *)hdr);
        pos += 8;
        int32_t page_idx = (int32_t)read_be32(hdr);
        int32_t page_len = (int32_t)read_be32(hdr + 4);
        if (page_idx < 0 || (uint32_t)page_idx >= ctx->page_count ||
            page_len < 0 || (uint32_t)page_len > RV_RAM_PAGE_SIZE ||
            pos > blob_len - page_len) {
            ram_clear(ctx);
            return;
        }
        uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)page_idx);
        if (page == NULL) {
            ram_clear(ctx);
            return;
        }
        uint32_t expected_len = ram_page_length(ctx, (uint32_t)page_idx);
        uint32_t copy_len = ((uint32_t)page_len < expected_len) ? (uint32_t)page_len : expected_len;
        if (copy_len > 0U) {
            (*env)->GetByteArrayRegion(env, blob, pos, (jsize)copy_len, (jbyte *)page);
        }
        pos += page_len;
    }
    tlb_flush(ctx);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runSlice(
    JNIEnv *env, jclass cls, jlong handle, jint maxSteps, jlongArray clintParams, jlongArray outMeta) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    jlong out[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };

    if (ctx == NULL) {
        if (outMeta != NULL) {
            (*env)->SetLongArrayRegion(env, outMeta, 0, 8, out);
        }
        return RV_EXIT_BUDGET;
    }

    bool has_clint = (clintParams != NULL);
    uint64_t mtime = ctx->time_value;
    uint64_t mtimecmp = UINT64_MAX;
    uint64_t stimecmp = UINT64_MAX;
    bool sbi_timer_armed = false;
    int msip = 0;
    uint64_t ticks_per_256 = 0ULL;

    if (has_clint) {
        jlong cparams[6];
        (*env)->GetLongArrayRegion(env, clintParams, 0, 6, cparams);
        mtime           = (uint64_t)cparams[0];
        mtimecmp        = (uint64_t)cparams[1];
        stimecmp        = (uint64_t)cparams[2];
        sbi_timer_armed = (cparams[3] != 0);
        msip            = (int)(cparams[4] & 1LL);
        ticks_per_256   = (cparams[5] > 0) ? (uint64_t)cparams[5] : 0ULL;
        while (RV_UNLIKELY(ctx->clint_insn_accum >= 256U)) {
            ctx->clint_insn_accum -= 256U;
            mtime += ticks_per_256;
        }
        clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
    }

    if (RV_UNLIKELY(ctx->unhandled_trap_pending != 0)) {
        ctx->unhandled_trap_pending = 0;
        out[0] = RV_EXIT_UNHANDLED_TRAP;
        out[1] = 0;
        out[2] = (jlong)ctx->last_trap_cause;
        out[3] = (jlong)ctx->last_trap_tval;
        out[7] = (jlong)mtime;
        if (outMeta != NULL) {
            (*env)->SetLongArrayRegion(env, outMeta, 0, 8, out);
        }
        return RV_EXIT_UNHANDLED_TRAP;
    }

    int32_t steps = 0;
    uint32_t clint_accum = ctx->clint_insn_accum;
    int32_t exit_code = RV_EXIT_BUDGET;
    ctx->jit_clint_ticking = (has_clint && ticks_per_256 > 0ULL) ? 1U : 0U;

    while (steps < maxSteps) {
        /* 1. Pending interrupt check */
        if (RV_UNLIKELY((ctx->mip & ctx->mie) != 0ULL)) {
            int irq_res = check_pending_interrupt(ctx);
            if (irq_res != 0) {
                if (irq_res == 2) {
                    exit_code = RV_EXIT_UNHANDLED_TRAP;
                    out[2] = (jlong)ctx->last_trap_cause;
                    out[3] = (jlong)ctx->last_trap_tval;
                    break;
                }
                steps++;
                clint_accum++;
                if (RV_UNLIKELY(clint_accum >= 256U)) {
                    clint_accum -= 256U;
                    if (has_clint) {
                        mtime += ticks_per_256;
                        clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                    }
                }
                continue;
            }
        }

        /* 1.5 QEMU TCG-style x86_64 JIT fast path */
        if (RV_LIKELY(ctx->jit_enabled != 0 && ctx->jit_failed == 0)) {
            int64_t jit_budget = (int64_t)(maxSteps - steps);
            if (has_clint && ticks_per_256 > 0ULL) {
                uint64_t min_insns = (uint64_t)jit_budget;
                if ((ctx->mie & RV_MIP_MTIP) != 0ULL && mtime < mtimecmp) {
                    uint64_t delta = mtimecmp - mtime;
                    uint64_t batches = (delta - 1ULL) / ticks_per_256 + 1ULL;
                    if (batches < (UINT64_MAX >> 8)) {
                        uint64_t insns = (batches << 8) - (uint64_t)clint_accum;
                        if (insns < min_insns) {
                            min_insns = insns;
                        }
                    }
                }
                if (sbi_timer_armed && (ctx->mie & RV_MIP_STIP) != 0ULL && mtime < stimecmp) {
                    uint64_t delta = stimecmp - mtime;
                    uint64_t batches = (delta - 1ULL) / ticks_per_256 + 1ULL;
                    if (batches < (UINT64_MAX >> 8)) {
                        uint64_t insns = (batches << 8) - (uint64_t)clint_accum;
                        if (insns < min_insns) {
                            min_insns = insns;
                        }
                    }
                }
                jit_budget = (int64_t)min_insns;
            }

            if (jit_budget > 0) {
                rv64_clint_live_t clint_live;
                clint_live.has_clint = has_clint;
                clint_live.sbi_timer_armed = sbi_timer_armed;
                clint_live.msip = msip;
                clint_live.clint_accum = clint_accum;
                clint_live.mtime = mtime;
                clint_live.mtimecmp = mtimecmp;
                clint_live.stimecmp = stimecmp;
                clint_live.ticks_per_256 = ticks_per_256;
                clint_live.jit_budget_base = jit_budget;

                ctx->jit_exit_code = 0U;
                int64_t rem = rv64_jit_run(ctx, jit_budget, &clint_live);
                int64_t executed = jit_budget - rem;
                if (executed > 0) {
                    steps += (int32_t)executed;
                    clint_accum = clint_live.clint_accum;
                    mtime = clint_live.mtime;
                }
                if (RV_UNLIKELY(ctx->jit_exit_code != 0U)) {
                    uint8_t je = ctx->jit_exit_code;
                    ctx->jit_exit_code = 0U;
                    exit_code = (int32_t)je;
                    if (je == RV_EXIT_UNHANDLED_TRAP) {
                        out[2] = (jlong)ctx->last_trap_cause;
                        out[3] = (jlong)ctx->last_trap_tval;
                    } else if (je == RV_EXIT_MMIO_READ) {
                        out[4] = (jlong)ctx->mmio_phys_addr;
                        out[5] = (jlong)ctx->mmio_width;
                        out[6] = 0;
                    } else if (je == RV_EXIT_MMIO_WRITE) {
                        out[4] = (jlong)ctx->mmio_phys_addr;
                        out[5] = (jlong)ctx->mmio_width;
                        out[6] = (jlong)ctx->mmio_write_val;
                    }
                    break;
                }
                if (executed > 0) {
                    if (steps >= maxSteps) {
                        break;
                    }
                    if (ctx->jit_need_interp == 0U) {
                        continue;
                    }
                    ctx->jit_need_interp = 0U;
                    /* Re-check pending interrupts in case CLINT timer fired right before slow/complex insn */
                    if (RV_UNLIKELY((ctx->mip & ctx->mie) != 0ULL)) {
                        int irq_res = check_pending_interrupt(ctx);
                        if (irq_res != 0) {
                            if (irq_res == 2) {
                                exit_code = RV_EXIT_UNHANDLED_TRAP;
                                out[2] = (jlong)ctx->last_trap_cause;
                                out[3] = (jlong)ctx->last_trap_tval;
                                break;
                            }
                            steps++;
                            clint_accum++;
                            if (RV_UNLIKELY(clint_accum >= 256U)) {
                                clint_accum -= 256U;
                                if (has_clint) {
                                    mtime += ticks_per_256;
                                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                                }
                            }
                            continue;
                        }
                    }
                } else {
                    ctx->jit_need_interp = 0U;
                }
            }
        }

        /* 2. Fetch instruction (C interpreter / TCG-JIT fallback path) */
        if (ctx->jit_enabled != 0) {
            ctx->jit_fallback_steps++;
        }
        uint32_t insn = 0U;
        int insn_len = 4;
        uint64_t trap_cause = 0ULL;
        uint64_t trap_tval = 0ULL;

        if (RV_UNLIKELY(!fetch_insn(ctx, &insn, &insn_len, &trap_cause, &trap_tval))) {
            int tres = handle_trap(ctx, trap_cause, trap_tval);
            if (tres == RV_EXIT_UNHANDLED_TRAP) {
                exit_code = RV_EXIT_UNHANDLED_TRAP;
                out[2] = (jlong)ctx->last_trap_cause;
                out[3] = (jlong)ctx->last_trap_tval;
                break;
            }
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) {
                clint_accum -= 256U;
                if (has_clint) {
                    mtime += ticks_per_256;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            continue;
        }

        /* 3. Execute instruction */
        uint64_t next_pc = ctx->pc + (uint64_t)(uint32_t)insn_len;
        int st = execute_insn32(ctx, insn, insn_len, &next_pc, &trap_cause, &trap_tval);

        if (RV_LIKELY(st == STEP_OK)) {
            ctx->pc = next_pc;
            ctx->mcycle++;
            ctx->minstret++;
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) {
                clint_accum -= 256U;
                if (has_clint) {
                    mtime += ticks_per_256;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            continue;
        }

        if (st == STEP_TRAP) {
            int tres = handle_trap(ctx, trap_cause, trap_tval);
            if (tres == RV_EXIT_UNHANDLED_TRAP) {
                exit_code = RV_EXIT_UNHANDLED_TRAP;
                out[2] = (jlong)ctx->last_trap_cause;
                out[3] = (jlong)ctx->last_trap_tval;
                break;
            }
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) {
                clint_accum -= 256U;
                if (has_clint) {
                    mtime += ticks_per_256;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            continue;
        }

        if (st == STEP_WFI) {
            ctx->pc = next_pc;
            ctx->mcycle++;
            ctx->minstret++;
            steps++;
            clint_accum++;
            if (RV_UNLIKELY(clint_accum >= 256U)) {
                clint_accum -= 256U;
                if (has_clint) {
                    mtime += ticks_per_256;
                    clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                }
            }
            if ((ctx->mip & ctx->mie) != 0ULL) {
                continue;
            }
            exit_code = RV_EXIT_WFI;
            break;
        }

        if (st == STEP_ECALL) {
            exit_code = RV_EXIT_ECALL;
            break;
        }
        if (st == STEP_SBI_ECALL) {
            exit_code = RV_EXIT_SBI_ECALL;
            break;
        }
        if (st == STEP_MMIO_READ) {
            exit_code = RV_EXIT_MMIO_READ;
            out[4] = (jlong)ctx->mmio_phys_addr;
            out[5] = (jlong)ctx->mmio_width;
            out[6] = 0;
            break;
        }
        if (st == STEP_MMIO_WRITE) {
            exit_code = RV_EXIT_MMIO_WRITE;
            out[4] = (jlong)ctx->mmio_phys_addr;
            out[5] = (jlong)ctx->mmio_width;
            out[6] = (jlong)ctx->mmio_write_val;
            break;
        }
    }

    ctx->clint_insn_accum = clint_accum;

    out[0] = (jlong)exit_code;
    out[1] = (jlong)steps;
    out[7] = (jlong)(has_clint ? mtime : ctx->time_value);

    if (outMeta != NULL) {
        (*env)->SetLongArrayRegion(env, outMeta, 0, 8, out);
    }
    return (jint)exit_code;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_completeMmio(
    JNIEnv *env, jclass cls, jlong handle, jlong readValue, jboolean fault,
    jlong faultCause, jlong faultTval) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || ctx->mmio_pending == 0) {
        return;
    }
    ctx->mmio_pending = 0;

    if (fault != JNI_FALSE) {
        int tres = handle_trap(ctx, (uint64_t)faultCause, (uint64_t)faultTval);
        if (tres == RV_EXIT_UNHANDLED_TRAP) {
            ctx->unhandled_trap_pending = 1;
        } else {
            ctx->clint_insn_accum++;
        }
        return;
    }

    if (ctx->mmio_is_write == 0) {
        uint64_t raw = (uint64_t)readValue;
        if (ctx->mmio_is_fp != 0) {
            if (ctx->mmio_width == 4) {
                ctx->fregs[ctx->mmio_rd] = fp_box_f32_bits((uint32_t)raw);
            } else {
                ctx->fregs[ctx->mmio_rd] = raw;
            }
            csr_mark_fp_dirty(ctx);
        } else if (ctx->mmio_rd != 0) {
            uint64_t val;
            switch (ctx->mmio_width) {
                case 1:
                    val = ctx->mmio_is_signed ? (uint64_t)(int64_t)(int8_t)raw : (raw & 0xFFULL);
                    break;
                case 2:
                    val = ctx->mmio_is_signed ? (uint64_t)(int64_t)(int16_t)raw : (raw & 0xFFFFULL);
                    break;
                case 4:
                    val = ctx->mmio_is_signed ? sext32_to_64((uint32_t)raw) : (raw & 0xFFFFFFFFULL);
                    break;
                default:
                    val = raw;
                    break;
            }
            ctx->regs[ctx->mmio_rd] = val;
        }
    }

    ctx->pc = ctx->mmio_next_pc;
    ctx->mcycle++;
    ctx->minstret++;
    ctx->clint_insn_accum++;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_advancePcAfterEcall(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    ctx->pc += (uint64_t)(uint32_t)ctx->pending_ecall_len;
    ctx->mcycle++;
    ctx->minstret++;
    ctx->clint_insn_accum++;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_setMip(
    JNIEnv *env, jclass cls, jlong handle, jlong mip) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    ctx->mip = (uint64_t)mip;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_setJitEnabled(
    JNIEnv *env, jclass cls, jlong handle, jboolean enabled) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    int32_t next = (enabled != JNI_FALSE) ? 1 : 0;
    if (ctx->jit_enabled != next) {
        ctx->jit_enabled = next;
        if (next == 0) {
            rv64_jit_flush(ctx);
        }
    }
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_isJitActive(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return JNI_FALSE;
    }
    return rv64_jit_is_active(ctx) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitCompiledBlocks(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return 0;
    }
    return (jint)rv64_jit_compiled_blocks(ctx);
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitFlushCount(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || ctx->jit == NULL || ctx->jit->flush_gen == 0ULL) {
        return 0;
    }
    return (jlong)(ctx->jit->flush_gen - 1ULL);
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitExecSteps(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return 0;
    }
    return (jlong)ctx->jit_exec_steps;
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitFallbackSteps(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return 0;
    }
    return (jlong)ctx->jit_fallback_steps;
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitVmExitSteps(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return 0;
    }
    return (jlong)ctx->jit_vm_exit_steps;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeConfigureVram(
    JNIEnv *env, jclass cls, jlong handle, jlong base, jint width, jint height, jint apertureBytes, jboolean clearMemory) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    if (base == 0 || width <= 0 || height <= 0) {
        vram_destroy(ctx);
        return;
    }
    uint32_t w = (uint32_t)width;
    uint32_t h = (uint32_t)height;
    uint64_t scanout_bytes = (uint64_t)w * (uint64_t)h * 4ULL;
    uint32_t tx = (w + 31U) >> 5;
    uint32_t ty = (h + 31U) >> 5;
    if (scanout_bytes == 0ULL || scanout_bytes > RV_VRAM_MAX_BYTES || (uint64_t)tx * (uint64_t)ty > RV_VRAM_MAX_TILES) {
        return;
    }
    uint64_t alloc_bytes = (apertureBytes > 0) ? ((uint64_t)(uint32_t)apertureBytes & ~3ULL) : scanout_bytes;
    if (alloc_bytes < scanout_bytes) {
        alloc_bytes = scanout_bytes;
    }
    if (alloc_bytes > RV_VRAM_MAX_BYTES) {
        alloc_bytes = RV_VRAM_MAX_BYTES;
    }
    if (ctx->vram_pixels != NULL && ctx->vram_size == alloc_bytes) {
        bool geom_changed = (ctx->vram_w != w || ctx->vram_h != h);
        ctx->vram_base = (uint64_t)base;
        ctx->vram_w = w;
        ctx->vram_h = h;
        ctx->vram_scanout_pixels = w * h;
        ctx->vram_tiles_x = tx;
        ctx->vram_tiles_y = ty;
        if (clearMemory != JNI_FALSE) {
            memset(ctx->vram_pixels, 0, (size_t)alloc_bytes);
            memset(ctx->vram_dirty_tiles, 0, sizeof(ctx->vram_dirty_tiles));
            __atomic_store_n(&ctx->vram_has_writes, 0U, __ATOMIC_RELEASE);
        } else if (geom_changed) {
            memset(ctx->vram_dirty_tiles, 0, sizeof(ctx->vram_dirty_tiles));
        }
        return;
    }
    uint32_t *new_buf = (uint32_t *)calloc((size_t)(alloc_bytes >> 2), sizeof(uint32_t));
    if (new_buf == NULL) {
        return;
    }
    if (clearMemory == JNI_FALSE && ctx->vram_pixels != NULL && ctx->vram_size > 0ULL) {
        uint64_t copy_bytes = (ctx->vram_size < alloc_bytes) ? ctx->vram_size : alloc_bytes;
        memcpy(new_buf, ctx->vram_pixels, (size_t)copy_bytes);
    }
    free(ctx->vram_pixels);
    ctx->vram_pixels = new_buf;
    ctx->vram_base = (uint64_t)base;
    ctx->vram_size = alloc_bytes;
    ctx->vram_w = w;
    ctx->vram_h = h;
    ctx->vram_scanout_pixels = w * h;
    ctx->vram_tiles_x = tx;
    ctx->vram_tiles_y = ty;
    memset(ctx->vram_dirty_tiles, 0, sizeof(ctx->vram_dirty_tiles));
    __atomic_store_n(&ctx->vram_has_writes, 0U, __ATOMIC_RELEASE);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeWriteVramPixels(
    JNIEnv *env, jclass cls, jlong handle, jintArray srcPixels, jboolean markDirty, jboolean hasWrites) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || ctx->vram_pixels == NULL || ctx->vram_w == 0U || ctx->vram_h == 0U) {
        return;
    }
    uint32_t total_pixels = ctx->vram_w * ctx->vram_h;
    uint32_t total_words = (uint32_t)(ctx->vram_size >> 2);
    if (total_words < total_pixels) {
        total_words = total_pixels;
    }
    if (srcPixels == NULL) {
        memset(ctx->vram_pixels, 0, (size_t)ctx->vram_size);
    } else {
        jsize arr_len = (*env)->GetArrayLength(env, srcPixels);
        if (arr_len > 0) {
            uint32_t copy_count = ((uint32_t)arr_len < total_words) ? (uint32_t)arr_len : total_words;
            jint *src = (jint *)(*env)->GetPrimitiveArrayCritical(env, srcPixels, NULL);
            if (src != NULL) {
                memcpy(ctx->vram_pixels, src, (size_t)copy_count * sizeof(uint32_t));
                (*env)->ReleasePrimitiveArrayCritical(env, srcPixels, src, JNI_ABORT);
            }
            if (copy_count < total_pixels) {
                memset(ctx->vram_pixels + copy_count, 0, (size_t)(total_pixels - copy_count) * sizeof(uint32_t));
            }
        }
    }

    uint32_t total_tiles = ctx->vram_tiles_x * ctx->vram_tiles_y;
    uint32_t words = (total_tiles + 63U) >> 6;
    if (words > 64U) {
        words = 64U;
    }
    if (markDirty != JNI_FALSE) {
        uint32_t full_words = total_tiles >> 6;
        if (full_words > 64U) {
            full_words = 64U;
        }
        for (uint32_t wi = 0U; wi < full_words; wi++) {
            __atomic_store_n(&ctx->vram_dirty_tiles[wi], ~0ULL, __ATOMIC_SEQ_CST);
        }
        uint32_t rem = total_tiles & 63U;
        if (rem > 0U && full_words < 64U) {
            __atomic_store_n(&ctx->vram_dirty_tiles[full_words], (1ULL << rem) - 1ULL, __ATOMIC_SEQ_CST);
        }
    } else {
        for (uint32_t wi = 0U; wi < words; wi++) {
            __atomic_store_n(&ctx->vram_dirty_tiles[wi], 0ULL, __ATOMIC_SEQ_CST);
        }
    }
    __atomic_store_n(&ctx->vram_has_writes, (hasWrites != JNI_FALSE) ? 1U : 0U, __ATOMIC_RELEASE);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeReadVramWords(
    JNIEnv *env, jclass cls, jlong handle, jint wordOffset, jintArray dst, jint count) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || ctx->vram_pixels == NULL || dst == NULL || wordOffset < 0 || count <= 0) {
        return 0;
    }
    uint64_t total_words = ctx->vram_size >> 2;
    uint64_t start = (uint64_t)(uint32_t)wordOffset;
    if (start >= total_words) {
        return 0;
    }
    jsize dst_len = (*env)->GetArrayLength(env, dst);
    uint64_t avail = total_words - start;
    uint64_t n = (uint64_t)(uint32_t)count;
    if (n > avail) n = avail;
    if (dst_len < 0) return 0;
    if (n > (uint64_t)(uint32_t)dst_len) n = (uint64_t)(uint32_t)dst_len;
    if (n == 0ULL) return 0;
    jint *out = (jint *)(*env)->GetPrimitiveArrayCritical(env, dst, NULL);
    if (out == NULL) {
        return 0;
    }
    memcpy(out, ctx->vram_pixels + start, (size_t)n * sizeof(uint32_t));
    (*env)->ReleasePrimitiveArrayCritical(env, dst, out, 0);
    return (jint)n;
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeDrainVramDirtyTiles(
    JNIEnv *env, jclass cls, jlong handle, jintArray dstPixels, jlongArray outDirtyBits) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || ctx->vram_pixels == NULL || ctx->vram_w == 0U || ctx->vram_h == 0U) {
        return JNI_FALSE;
    }
    uint32_t w = ctx->vram_w;
    uint32_t h = ctx->vram_h;
    uint32_t tx = ctx->vram_tiles_x;
    uint32_t ty = ctx->vram_tiles_y;
    uint32_t total_tiles = tx * ty;
    uint32_t words = (total_tiles + 63U) >> 6;
    if (words > 64U) {
        words = 64U;
    }

    uint64_t drained[64];
    bool any_dirty = false;
    for (uint32_t wi = 0U; wi < words; wi++) {
        uint64_t bits = __atomic_exchange_n(&ctx->vram_dirty_tiles[wi], 0ULL, __ATOMIC_SEQ_CST);
        drained[wi] = bits;
        if (bits != 0ULL) {
            any_dirty = true;
        }
    }
    uint8_t has_writes = __atomic_load_n(&ctx->vram_has_writes, __ATOMIC_ACQUIRE);

    if (outDirtyBits != NULL) {
        jsize out_len = (*env)->GetArrayLength(env, outDirtyBits);
        if (out_len > 0) {
            uint32_t copy_words = ((uint32_t)out_len < words) ? (uint32_t)out_len : words;
            jlong tmp[64];
            for (uint32_t wi = 0U; wi < copy_words; wi++) {
                tmp[wi] = (jlong)drained[wi];
            }
            (*env)->SetLongArrayRegion(env, outDirtyBits, 0, (jsize)copy_words, tmp);
        }
    }

    if (any_dirty && dstPixels != NULL) {
        jsize dst_len = (*env)->GetArrayLength(env, dstPixels);
        uint64_t needed = (uint64_t)w * (uint64_t)h;
        if (dst_len > 0 && (uint64_t)(uint32_t)dst_len >= needed) {
            jint *dst = (jint *)(*env)->GetPrimitiveArrayCritical(env, dstPixels, NULL);
            if (dst != NULL) {
                const uint32_t *src = ctx->vram_pixels;
                for (uint32_t wi = 0U; wi < words; wi++) {
                    uint64_t bits = drained[wi];
                    while (bits != 0ULL) {
                        uint32_t bit = (uint32_t)__builtin_ctzll(bits);
                        bits &= bits - 1ULL;
                        uint32_t tile_idx = (wi << 6) + bit;
                        if (tile_idx >= total_tiles) {
                            break;
                        }
                        uint32_t tile_y = tile_idx / tx;
                        uint32_t tile_x = tile_idx - tile_y * tx;
                        uint32_t px0 = tile_x << 5;
                        uint32_t py0 = tile_y << 5;
                        uint32_t tw = (px0 + 32U <= w) ? 32U : (w - px0);
                        uint32_t th = (py0 + 32U <= h) ? 32U : (h - py0);
                        size_t row_bytes = (size_t)tw * sizeof(uint32_t);
                        for (uint32_t r = 0U; r < th; r++) {
                            uint32_t row_off = (py0 + r) * w + px0;
                            memcpy(dst + row_off, src + row_off, row_bytes);
                        }
                    }
                }
                (*env)->ReleasePrimitiveArrayCritical(env, dstPixels, dst, 0);
            }
        }
    }

    return (has_writes != 0U || any_dirty) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeConfigurePFlash(
    JNIEnv *env, jclass cls, jlong handle, jint slot, jlong base, jlong size, jbyteArray defaultFillPer64k) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || slot < 0 || slot >= (jint)RV_MAX_PFLASH_SLOTS) {
        return;
    }
    uint32_t s = (uint32_t)slot;
    pflash_destroy_slot(ctx, s);

    if (size <= 0) {
        return;
    }
    uint64_t ubase = (uint64_t)base;
    uint64_t usize = (uint64_t)size;
    if (usize > RV_PFLASH_MAX_BYTES ||
        (usize & RV_PFLASH_CHUNK_MASK) != 0ULL ||
        (ubase & 0xFFFULL) != 0ULL ||
        ubase > UINT64_MAX - usize) {
        return;
    }

    uint32_t num_chunks = (uint32_t)(usize >> RV_PFLASH_CHUNK_SHIFT);
    if (num_chunks == 0U) {
        return;
    }

    uint8_t **chunks = (uint8_t **)calloc(num_chunks, sizeof(uint8_t *));
    uint8_t *fills = (uint8_t *)malloc(num_chunks);
    if (chunks == NULL || fills == NULL) {
        free(chunks);
        free(fills);
        return;
    }
    memset(fills, 0xFF, num_chunks);

    if (defaultFillPer64k != NULL) {
        jsize arr_len = (*env)->GetArrayLength(env, defaultFillPer64k);
        if (arr_len > 0) {
            uint32_t copy_n = ((uint32_t)arr_len < num_chunks) ? (uint32_t)arr_len : num_chunks;
            (*env)->GetByteArrayRegion(env, defaultFillPer64k, 0, (jsize)copy_n, (jbyte *)fills);
        }
    }

    for (uint32_t i = 0U; i < num_chunks; i++) {
        uint8_t fb = fills[i];
        if (fb != 0x00U && fb != 0xFFU) {
            uint8_t *ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
            if (ch == NULL) {
                for (uint32_t k = 0U; k < i; k++) {
                    free(chunks[k]);
                }
                free(chunks);
                free(fills);
                return;
            }
            memset(ch, fb, RV_PFLASH_CHUNK_SIZE);
            chunks[i] = ch;
        }
    }

    rv64_pflash_slot_t *pf = &ctx->pflash[s];
    pf->base = ubase;
    pf->size = usize;
    pf->chunks_64k = chunks;
    pf->default_fill = fills;
    pf->num_chunks = num_chunks;
    pf->array_mode = 1U;
    pf->has_jit_tb = 0U;
    rv64_softmmu_flush_all(ctx);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeSetPFlashArrayMode(
    JNIEnv *env, jclass cls, jlong handle, jint slot, jboolean arrayMode) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || slot < 0 || slot >= (jint)RV_MAX_PFLASH_SLOTS) {
        return;
    }
    rv64_pflash_slot_t *pf = &ctx->pflash[(uint32_t)slot];
    if (pf->size == 0ULL) {
        return;
    }
    uint8_t old_mode = pf->array_mode;
    uint8_t new_mode = (arrayMode != JNI_FALSE) ? 1U : 0U;
    pf->array_mode = new_mode;
    if (old_mode != 0U && new_mode == 0U) {
        rv64_softmmu_flush_all(ctx);
        if (pf->has_jit_tb != 0U) {
            rv64_jit_flush(ctx);
        }
    }
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativePatchPFlash(
    JNIEnv *env, jclass cls, jlong handle, jint slot, jint offset, jbyteArray data, jint dataOff, jint len) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || slot < 0 || slot >= (jint)RV_MAX_PFLASH_SLOTS ||
        data == NULL || offset < 0 || dataOff < 0 || len <= 0) {
        return;
    }
    rv64_pflash_slot_t *pf = &ctx->pflash[(uint32_t)slot];
    if (pf->size == 0ULL || pf->chunks_64k == NULL || pf->default_fill == NULL) {
        return;
    }
    uint64_t uoff = (uint64_t)(uint32_t)offset;
    uint64_t ulen = (uint64_t)(uint32_t)len;
    if (uoff > pf->size || ulen > pf->size - uoff) {
        return;
    }
    jsize arr_len = (*env)->GetArrayLength(env, data);
    if (dataOff > arr_len || len > arr_len - dataOff) {
        return;
    }

    bool allocated_new_chunk = false;
    uint64_t cur = uoff;
    uint64_t rem = ulen;
    jsize src_pos = dataOff;

    while (rem > 0ULL) {
        uint32_t c = (uint32_t)(cur >> RV_PFLASH_CHUNK_SHIFT);
        uint32_t in_chunk = (uint32_t)(cur & RV_PFLASH_CHUNK_MASK);
        uint32_t step = RV_PFLASH_CHUNK_SIZE - in_chunk;
        if ((uint64_t)step > rem) {
            step = (uint32_t)rem;
        }
        uint8_t *ch = pf->chunks_64k[c];
        if (ch == NULL) {
            ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
            if (ch == NULL) {
                break;
            }
            memset(ch, pf->default_fill[c], RV_PFLASH_CHUNK_SIZE);
            pf->chunks_64k[c] = ch;
            allocated_new_chunk = true;
        }
        (*env)->GetByteArrayRegion(env, data, src_pos, (jsize)step, (jbyte *)(ch + in_chunk));
        cur += (uint64_t)step;
        rem -= (uint64_t)step;
        src_pos += (jsize)step;
    }

    if (allocated_new_chunk) {
        rv64_softmmu_flush_all(ctx);
    }
    if (pf->has_jit_tb != 0U) {
        rv64_jit_flush(ctx);
    }
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeFillPFlash(
    JNIEnv *env, jclass cls, jlong handle, jint slot, jint offset, jint len, jbyte fillByte) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL || slot < 0 || slot >= (jint)RV_MAX_PFLASH_SLOTS || offset < 0 || len <= 0) {
        return;
    }
    rv64_pflash_slot_t *pf = &ctx->pflash[(uint32_t)slot];
    if (pf->size == 0ULL || pf->chunks_64k == NULL || pf->default_fill == NULL) {
        return;
    }
    uint64_t uoff = (uint64_t)(uint32_t)offset;
    uint64_t ulen = (uint64_t)(uint32_t)len;
    if (uoff > pf->size || ulen > pf->size - uoff) {
        return;
    }

    uint8_t fb = (uint8_t)fillByte;
    bool ptr_changed = false;
    uint64_t cur = uoff;
    uint64_t rem = ulen;

    while (rem > 0ULL) {
        uint32_t c = (uint32_t)(cur >> RV_PFLASH_CHUNK_SHIFT);
        uint32_t in_chunk = (uint32_t)(cur & RV_PFLASH_CHUNK_MASK);
        uint32_t step = RV_PFLASH_CHUNK_SIZE - in_chunk;
        if ((uint64_t)step > rem) {
            step = (uint32_t)rem;
        }
        if (in_chunk == 0U && step == RV_PFLASH_CHUNK_SIZE && (fb == 0x00U || fb == 0xFFU)) {
            if (pf->chunks_64k[c] != NULL) {
                free(pf->chunks_64k[c]);
                pf->chunks_64k[c] = NULL;
                ptr_changed = true;
            }
            if (pf->default_fill[c] != fb) {
                pf->default_fill[c] = fb;
                ptr_changed = true;
            }
        } else {
            uint8_t *ch = pf->chunks_64k[c];
            if (ch == NULL) {
                if (pf->default_fill[c] != fb) {
                    ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
                    if (ch == NULL) {
                        break;
                    }
                    memset(ch, pf->default_fill[c], RV_PFLASH_CHUNK_SIZE);
                    memset(ch + in_chunk, fb, step);
                    pf->chunks_64k[c] = ch;
                    ptr_changed = true;
                }
            } else {
                memset(ch + in_chunk, fb, step);
            }
        }
        cur += (uint64_t)step;
        rem -= (uint64_t)step;
    }

    if (ptr_changed) {
        rv64_softmmu_flush_all(ctx);
    }
    if (pf->has_jit_tb != 0U) {
        rv64_jit_flush(ctx);
    }
}

/*
 * OC-RISC-V Native RV64GC (RV64IMAFDC + Zicsr + Zifencei) + Privileged M/S/U
 * + Sv39 MMU/TLB + Sparse 64 KiB Paged RAM JNI Execution Engine.
 *
 * Pure portable C11: compiles cleanly for Linux x86_64 (.so) and Windows x86_64 (.dll).
 */

#if !defined(_WIN32) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE
#endif
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "ocriscv_native.h"
#include "ocriscv_jit.h"
#include "../include/ocriscv.h"
#include "ocriscv_block_internal.h"

static void jni_views_pack_csrs(rv64_cpu_t *ctx);
static void jni_views_apply_csrs(rv64_cpu_t *ctx);

#ifdef OCRISCV_NO_JNI
/* Pure C core build has no JVM dependency; these scalar aliases keep the shared
 * core helpers compilable while JNI bridge functions are compiled out below. */
typedef int64_t jlong;
typedef int32_t jint;
typedef int8_t jboolean;
typedef uint8_t jbyte;
typedef uint16_t jchar;
typedef int16_t jshort;
typedef float jfloat;
typedef double jdouble;
typedef int32_t jsize;
#ifndef JNI_FALSE
#define JNI_FALSE 0
#endif
#ifndef JNI_TRUE
#define JNI_TRUE 1
#endif
#else
#include <jni.h>
#endif
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if !defined(_WIN32)
#include <errno.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

typedef struct ocriscv_snap_codec {
    char *name;
    void *user;
    ocriscv_snapshot_save_fn save;
    ocriscv_snapshot_load_fn load;
    struct ocriscv_snap_codec *next;
} ocriscv_snap_codec_t;

struct ocriscv_machine {
    rv64_machine_t *m;
    ocriscv_snap_codec_t *snap_codecs;
};
#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <sched.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/uio.h>
#include <sys/stat.h>
#endif

#if defined(__aarch64__) && defined(__linux__)
#include <sys/auxv.h>
#elif defined(__aarch64__) && defined(__APPLE__)
#include <sys/sysctl.h>
#endif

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

static uint64_t rv_host_monotonic_ns(void) {
#if defined(_WIN32)
    static uint64_t cached_freq = 0ULL;
    uint64_t f = __atomic_load_n(&cached_freq, __ATOMIC_ACQUIRE);
    if (RV_UNLIKELY(f == 0ULL)) {
        LARGE_INTEGER freq;
        if (QueryPerformanceFrequency(&freq) && freq.QuadPart > 0) {
            f = (uint64_t)freq.QuadPart;
            __atomic_store_n(&cached_freq, f, __ATOMIC_RELEASE);
        } else {
            return 0ULL;
        }
    }
    LARGE_INTEGER cnt;
    QueryPerformanceCounter(&cnt);
    uint64_t q = (uint64_t)cnt.QuadPart;
    uint64_t secs = q / f;
    uint64_t rem  = q % f;
#if defined(__SIZEOF_INT128__)
    return secs * 1000000000ULL + (uint64_t)(((unsigned __int128)rem * 1000000000ULL) / f);
#else
    return secs * 1000000000ULL + (rem * 1000000000ULL) / f;
#endif
#else
    struct timespec ts;
    if (RV_UNLIKELY(clock_gettime(CLOCK_MONOTONIC, &ts) != 0)) {
        return 0ULL;
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#endif
}

static inline void rv_thread_yield(void) {
#if defined(_WIN32)
    SwitchToThread();
#else
    sched_yield();
#endif
}

/* Lock-free seqlock snapshot of machine-wide live monotonic 10 MHz mtime (zero torn reads!). */
static bool rv_read_machine_live_mtime(const rv64_machine_t *m, uint64_t *out_mtime) {
    if (m == NULL || __atomic_load_n(&m->mtime_live_wallclock, __ATOMIC_ACQUIRE) == 0U) {
        return false;
    }
    uint64_t anchor_ns;
    uint64_t anchor_val;
    for (;;) {
        uint32_t s1 = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_ACQUIRE);
        if (RV_UNLIKELY((s1 & 1U) != 0U)) {
            continue;
        }
        if (RV_UNLIKELY(__atomic_load_n(&m->mtime_live_wallclock, __ATOMIC_RELAXED) == 0U)) {
            return false;
        }
        anchor_ns = __atomic_load_n(&m->mtime_anchor_ns, __ATOMIC_RELAXED);
        anchor_val = __atomic_load_n(&m->mtime_anchor_val, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t s2 = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_RELAXED);
        if (RV_LIKELY(s1 == s2)) {
            break;
        }
    }
    uint64_t now_ns = rv_host_monotonic_ns();
    uint64_t delta_ns = (now_ns >= anchor_ns) ? (now_ns - anchor_ns) : 0ULL;
    *out_mtime = anchor_val + (delta_ns / 100ULL);
    return true;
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

static void softmmu_flush_bank_r(rv64_cpu_t *ctx, uint32_t c, int b) {
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    uint64_t mask = sc->r_dirty[b];
    if (mask == 0ULL) {
        sc->r_has_zero[b] = 0U;
        return;
    }
    rv64_softmmu_entry_t *tbl = sc->r[b];
    while (mask != 0ULL) {
        uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
        mask &= mask - 1ULL;
        uint32_t base = chunk << 6;
        for (uint32_t i = 0U; i < 64U; i++) {
            tbl[base + i].tag = RV_SOFTMMU_INVALID;
        }
    }
    sc->r_dirty[b] = 0ULL;
    sc->r_has_zero[b] = 0U;
}

static void softmmu_flush_bank_w(rv64_cpu_t *ctx, uint32_t c, int b) {
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    uint64_t mask = sc->w_dirty[b];
    if (mask == 0ULL) {
        return;
    }
    rv64_softmmu_entry_t *tbl = sc->w[b];
    while (mask != 0ULL) {
        uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
        mask &= mask - 1ULL;
        uint32_t base = chunk << 6;
        for (uint32_t i = 0U; i < 64U; i++) {
            tbl[base + i].tag = RV_SOFTMMU_INVALID;
        }
    }
    sc->w_dirty[b] = 0ULL;
}

static void softmmu_ctx_invalidate_meta(rv64_softmmu_ctx_t *sc) {
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        sc->bank_satp[b] = UINT64_MAX;
        sc->bank_mxr[b] = 0xFFU;
        sc->bank_is_sv39[b] = 0xFFU;
    }
}

static void softmmu_ctx_flush_all(rv64_cpu_t *ctx, uint32_t c) {
    for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
        softmmu_flush_bank_r(ctx, c, (int)b);
        softmmu_flush_bank_w(ctx, c, (int)b);
    }
    softmmu_ctx_invalidate_meta(&ctx->softmmu_ctx[c]);
}

static bool softmmu_init(rv64_cpu_t *ctx) {
    ensure_softmmu_empty_init();
    ctx->softmmu_empty = k_softmmu_empty;
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        sc->valid = 0U;
        sc->satp = UINT64_MAX;
        sc->lru = 0ULL;
        softmmu_ctx_invalidate_meta(sc);
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            sc->r[b] = (rv64_softmmu_entry_t *)malloc(RV_SOFTMMU_SIZE * sizeof(rv64_softmmu_entry_t));
            sc->w[b] = (rv64_softmmu_entry_t *)malloc(RV_SOFTMMU_SIZE * sizeof(rv64_softmmu_entry_t));
            sc->r_pa[b] = (uint64_t *)calloc(RV_SOFTMMU_SIZE, sizeof(uint64_t));
            sc->w_pa[b] = (uint64_t *)calloc(RV_SOFTMMU_SIZE, sizeof(uint64_t));
            if (sc->r[b] == NULL || sc->w[b] == NULL ||
                sc->r_pa[b] == NULL || sc->w_pa[b] == NULL) {
                return false;
            }
            for (uint32_t i = 0U; i < RV_SOFTMMU_SIZE; i++) {
                sc->r[b][i].tag = RV_SOFTMMU_INVALID;
                sc->r[b][i].addend = 0;
                sc->w[b][i].tag = RV_SOFTMMU_INVALID;
                sc->w[b][i].addend = 0;
            }
            sc->r_dirty[b] = 0ULL;
            sc->w_dirty[b] = 0ULL;
            sc->r_has_zero[b] = 0U;
        }
    }
    ctx->softmmu_ctx_cur = 0U;
    ctx->softmmu_ctx_lru = 0ULL;
    ctx->softmmu_initialized = 1U;
    ctx->softmmu_r_active = ctx->softmmu_ctx[0].r[1];
    ctx->softmmu_w_active = ctx->softmmu_ctx[0].w[1];
    ctx->softmmu_w_fast = ctx->softmmu_ctx[0].w[1];
    ctx->softmmu_r_pa_active = ctx->softmmu_ctx[0].r_pa[1];
    ctx->softmmu_w_pa_active = ctx->softmmu_ctx[0].w_pa[1];
    return true;
}

static void softmmu_destroy(rv64_cpu_t *ctx) {
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            free(sc->r[b]);
            free(sc->w[b]);
            free(sc->r_pa[b]);
            free(sc->w_pa[b]);
            sc->r[b] = NULL;
            sc->w[b] = NULL;
            sc->r_pa[b] = NULL;
            sc->w_pa[b] = NULL;
        }
        sc->valid = 0U;
    }
    ctx->softmmu_initialized = 0U;
    ctx->softmmu_r_active = NULL;
    ctx->softmmu_w_active = NULL;
    ctx->softmmu_w_fast = NULL;
    ctx->softmmu_r_pa_active = NULL;
    ctx->softmmu_w_pa_active = NULL;
}

void rv64_softmmu_flush_all(rv64_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        softmmu_ctx_flush_all(ctx, c);
        ctx->softmmu_ctx[c].valid = 0U;
        ctx->softmmu_ctx[c].satp = UINT64_MAX;
    }
    /* A JIT slice can refill immediately after SFENCE.VMA, before the next
     * entry sync. Keep the active bank valid so a later per-VA fence sees
     * those refills when the guest reuses the same VA for another page. */
    rv64_softmmu_sync_active(ctx);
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
    /* TLB entries and SoftMMU context tables are keyed by the full satp
     * (including ASID) and survive switches; SFENCE.VMA invalidates them
     * explicitly on page-table updates. This matches the Java Mmu and lets
     * guests with ASID support avoid refill storms on context switches. */
    (void)ctx;
}

static void softmmu_on_zero_page_alloc(rv64_cpu_t *ctx) {
    if (RV_UNLIKELY(!ctx->softmmu_initialized)) {
        return;
    }
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (!sc->valid) continue;
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            if (sc->r_has_zero[b] != 0U) {
                softmmu_flush_bank_r(ctx, c, (int)b);
            }
        }
    }
}

static uint32_t softmmu_select_context(rv64_cpu_t *ctx, uint64_t want_satp) {
    uint64_t seq = ++ctx->softmmu_ctx_lru;
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (sc->valid && sc->satp == want_satp) {
            sc->lru = seq;
            return c;
        }
    }
    uint32_t victim = 0U;
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (!sc->valid) {
            victim = c;
            break;
        }
        if (sc->lru < ctx->softmmu_ctx[victim].lru) {
            victim = c;
        }
    }
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[victim];
    if (sc->valid) {
        softmmu_ctx_flush_all(ctx, victim);
    }
    sc->valid = 1U;
    sc->satp = want_satp;
    sc->lru = seq;
    return victim;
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

    uint32_t c = softmmu_select_context(ctx, want_satp);
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    if (RV_UNLIKELY(sc->bank_is_sv39[b] != is_sv39 ||
                    sc->bank_satp[b] != want_satp ||
                    sc->bank_mxr[b] != want_mxr)) {
        softmmu_flush_bank_r(ctx, c, b);
        softmmu_flush_bank_w(ctx, c, b);
        sc->bank_is_sv39[b] = is_sv39;
        sc->bank_satp[b] = want_satp;
        sc->bank_mxr[b] = want_mxr;
    }
    ctx->softmmu_ctx_cur = c;
    ctx->softmmu_r_active = sc->r[b];
    ctx->softmmu_w_active = sc->w[b];
    bool smp_res = (ctx->machine != NULL && ctx->machine->num_harts > 1U &&
                    __atomic_load_n(&ctx->machine->smp_res_mask, __ATOMIC_ACQUIRE) != 0U);
    ctx->softmmu_w_fast = (ctx->res_valid || smp_res)
                              ? (rv64_softmmu_entry_t *)ctx->softmmu_empty
                              : sc->w[b];
    ctx->softmmu_r_pa_active = sc->r_pa[b];
    ctx->softmmu_w_pa_active = sc->w_pa[b];
}

static void tlb_flush(rv64_cpu_t *ctx);

static inline bool satp_asid_matches(uint64_t satp, uint64_t asid) {
    return ((satp & RV_SATP_ASID_MASK) >> 44) == (asid & 0xFFFFULL);
}
static inline uint32_t tlb_asid_index(uint64_t satp) {
    return (uint32_t)((satp >> 44) & 0xFFFFULL);
}
static inline bool tlb_entry_current(const rv64_cpu_t *ctx, const rv64_tlb_entry_t *ent,
                                     uint64_t vpn, uint64_t satp) {
    return ent->epoch == ctx->tlb_epoch && ent->vpn == vpn && ent->satp == satp &&
           ent->asid_gen == ctx->tlb_asid_gen[tlb_asid_index(satp)];
}
static inline bool tlb_super_asid_test_clear(rv64_cpu_t *ctx, uint32_t asid) {
    uint32_t byte = asid >> 3;
    uint8_t mask = (uint8_t)(1U << (asid & 7U));
    if ((ctx->tlb_super_asid_bits[byte] & mask) == 0U) return false;
    ctx->tlb_super_asid_bits[byte] &= (uint8_t)~mask;
    return true;
}

/* Invalidate translations for a single ASID (SFENCE.VMA zero, asid). */
void rv64_tlb_flush_asid(rv64_cpu_t *ctx, uint64_t asid) {
    uint32_t a = (uint32_t)(asid & 0xFFFFULL);
    if (RV_UNLIKELY(ctx->tlb_super_cnt > RV_TLB_MAX_SUPER)) {
        (void)tlb_super_asid_test_clear(ctx, a);
        tlb_flush(ctx);
        return;
    }
    if (RV_UNLIKELY(tlb_super_asid_test_clear(ctx, a))) {
        tlb_flush(ctx);
        return;
    }
    uint32_t g = ctx->tlb_asid_gen[a] + 1U;
    if (RV_UNLIKELY(g == 0U)) {
        /* Generation wrap: invalidate everything before reusing gen 1. */
        tlb_flush(ctx);
        g = 1U;
    }
    ctx->tlb_asid_gen[a] = g;
    if (RV_LIKELY(ctx->softmmu_initialized)) {
        for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
            rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
            if (sc->valid && satp_asid_matches(sc->satp, asid)) {
                softmmu_ctx_flush_all(ctx, c);
                sc->valid = 0U;
                sc->satp = UINT64_MAX;
            }
        }
        if (ctx->softmmu_initialized &&
            ctx->softmmu_ctx[ctx->softmmu_ctx_cur].valid == 0U) {
            /* Next run re-syncs active pointers; keep them coherent now. */
            rv64_softmmu_sync_active(ctx);
        }
    }
}

/* Invalidate one VA for a single ASID (SFENCE.VMA va, asid). */
bool rv64_tlb_flush_va_asid(rv64_cpu_t *ctx, uint64_t va, uint64_t asid) {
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
    if (ent->epoch == ctx->tlb_epoch && ent->vpn == vpn &&
        satp_asid_matches(ent->satp, asid)) {
        ent->epoch = 0U;
    }
    if (RV_LIKELY(ctx->softmmu_initialized)) {
        for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
            rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
            if (!sc->valid || !satp_asid_matches(sc->satp, asid)) continue;
            for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
                __atomic_store_n(&sc->r[b][idx].tag, RV_SOFTMMU_INVALID, __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w[b][idx].tag, RV_SOFTMMU_INVALID, __ATOMIC_RELEASE);
            }
        }
    }
    return false;
}

void rv64_softmmu_mark_code_page(rv64_cpu_t *ctx, uint32_t ram_page_4k) {
    if (RV_UNLIKELY(ctx == NULL || ctx->machine == NULL || !ctx->softmmu_initialized ||
                    (ram_page_4k & RV_JIT_ROM_PAGE_FLAG) != 0U)) {
        return;
    }
    uint64_t target_pa_page = ctx->machine->ram_base + ((uint64_t)ram_page_4k << 12);
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (!sc->valid) continue;
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            uint64_t mask = __atomic_load_n(&sc->w_dirty[b], __ATOMIC_ACQUIRE);
            if (mask == 0ULL) {
                continue;
            }
            rv64_softmmu_entry_t *tbl = sc->w[b];
            const uint64_t *pa_tbl = sc->w_pa[b];
            while (mask != 0ULL) {
                uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
                mask &= mask - 1ULL;
                uint32_t base = chunk << 6;
                for (uint32_t i = 0U; i < 64U; i++) {
                    uint32_t idx = base + i;
                    uint64_t cur_tag = __atomic_load_n(&tbl[idx].tag, __ATOMIC_ACQUIRE);
                    if ((cur_tag & RV_SOFTMMU_SLOW_BIT) == 0ULL &&
                        __atomic_load_n(&pa_tbl[idx], __ATOMIC_RELAXED) == target_pa_page) {
                        (void)__atomic_compare_exchange_n(&tbl[idx].tag, &cur_tag, cur_tag | RV_SOFTMMU_SLOW_BIT,
                                                          false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    }
                }
            }
        }
    }
}

/* ============================================================================
 * QEMU MTTCG Cross-Hart Atomic MIP, SMC Ring, RFENCE & Async Flag Engine
 * ========================================================================== */

uint64_t rv64_mip_load_atomic(const rv64_cpu_t *ctx) {
    return __atomic_load_n(&ctx->mip, __ATOMIC_ACQUIRE);
}

void rv64_mip_update_atomic(rv64_cpu_t *ctx, uint64_t set_bits, uint64_t clear_bits) {
    if (ctx == NULL || (set_bits == 0ULL && clear_bits == 0ULL)) {
        return;
    }
    uint64_t cur = __atomic_load_n(&ctx->mip, __ATOMIC_RELAXED);
    for (;;) {
        uint64_t next = (cur & ~clear_bits) | set_bits;
        if (next == cur) {
            return;
        }
        if (__atomic_compare_exchange_n(&ctx->mip, &cur, next, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
            return;
        }
    }
}

static void rv64_smc_enqueue_hart(rv64_cpu_t *target, uint32_t page_entry) {
    if (target == NULL) {
        return;
    }
    bool is_mark_code = (page_entry & RV_SMC_RING_MARK_CODE_BIT) != 0U;
    while (__atomic_exchange_n(&target->smc_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        /* Brief spin (~10 ns) */
    }
    /* smc_flush_all bitmask: bit 0 (1U) = full JIT + SoftMMU flush; bit 1 (2U) = SoftMMU-only flush. */
    if ((target->smc_flush_all & 1U) == 0U) {
        if (is_mark_code && (target->smc_flush_all & 2U) != 0U) {
            /* Already scheduled a full SoftMMU write-cache flush; no need to enqueue more MARK_CODE entries. */
        } else {
            bool dup = false;
            for (uint32_t i = 0U; i < target->smc_inv_count; i++) {
                if (target->smc_inv_ring[i] == page_entry) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                if (target->smc_inv_count < RV_SMC_RING_SIZE) {
                    target->smc_inv_ring[target->smc_inv_count++] = page_entry;
                } else if (is_mark_code) {
                    /* Evict existing MARK_CODE entries from ring and escalate ONLY SoftMMU-W flush (0 JIT flushes!). */
                    uint32_t kept = 0U;
                    for (uint32_t i = 0U; i < target->smc_inv_count; i++) {
                        if ((target->smc_inv_ring[i] & RV_SMC_RING_MARK_CODE_BIT) == 0U) {
                            target->smc_inv_ring[kept++] = target->smc_inv_ring[i];
                        }
                    }
                    target->smc_inv_count = kept;
                    target->smc_flush_all |= 2U;
                } else {
                    target->smc_flush_all |= 1U;
                    target->smc_inv_count = 0U;
                }
            }
        }
    }
    __atomic_store_n(&target->smc_lock, 0U, __ATOMIC_RELEASE);
    __atomic_fetch_or(&target->async_exit_flags, RV_EXIT_FLAG_SMC, __ATOMIC_SEQ_CST);
}

void rv64_smc_notify_write_page(rv64_cpu_t *writer_ctx, rv64_machine_t *m, uint32_t page_4k) {
    if (m == NULL || m->smc_code_page_4k == NULL || page_4k >= m->smc_code_page_4k_len) {
        return;
    }
    uint8_t mask = __atomic_load_n(&m->smc_code_page_4k[page_4k], __ATOMIC_ACQUIRE);
    if (mask == 0U) {
        return;
    }
    if (writer_ctx != NULL) {
        uint8_t my_bit = (uint8_t)(1U << writer_ctx->hart_id);
        if ((mask & my_bit) != 0U) {
            rv64_jit_invalidate_phys_page(writer_ctx, page_4k);
        }
        uint8_t others = (uint8_t)(mask & ~my_bit);
        if (others != 0U) {
            for (uint32_t h = 0U; h < m->num_harts; h++) {
                if ((others & (uint8_t)(1U << h)) != 0U && m->harts[h] != NULL) {
                    __atomic_fetch_and(&m->smc_code_page_4k[page_4k], (uint8_t)~(1U << h), __ATOMIC_SEQ_CST);
                    rv64_smc_enqueue_hart(m->harts[h], page_4k);
                }
            }
        }
    } else if (m->num_harts == 1U) {
        if (m->harts[0] != NULL) {
            rv64_jit_invalidate_phys_page(m->harts[0], page_4k);
        }
    } else {
        for (uint32_t h = 0U; h < m->num_harts; h++) {
            if ((mask & (uint8_t)(1U << h)) != 0U && m->harts[h] != NULL) {
                __atomic_fetch_and(&m->smc_code_page_4k[page_4k], (uint8_t)~(1U << h), __ATOMIC_SEQ_CST);
                rv64_smc_enqueue_hart(m->harts[h], page_4k);
            }
        }
    }
}

void rv64_smc_notify_code_page_cross_hart(rv64_cpu_t *compiler_ctx, uint32_t page_4k) {
    if (compiler_ctx == NULL || compiler_ctx->machine == NULL) {
        return;
    }
    rv64_machine_t *m = compiler_ctx->machine;
    if (m->num_harts <= 1U) {
        return;
    }
    uint32_t entry = page_4k | RV_SMC_RING_MARK_CODE_BIT;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (h != compiler_ctx->hart_id && m->harts[h] != NULL) {
            /* Synchronously CAS-set SLOW_BIT in target hart's softmmu_w so concurrent JIT stores
             * on that hart IMMEDIATELY route through the slow path (zero race before ring drain!). */
            rv64_softmmu_mark_code_page(m->harts[h], page_4k);
            if (__atomic_load_n(&m->harts[h]->hart_state, __ATOMIC_ACQUIRE) != RV_HART_STATE_STOPPED) {
                rv64_smc_enqueue_hart(m->harts[h], entry);
            }
        }
    }
}

static uint64_t rv64_enqueue_rfence_hart(rv64_cpu_t *target, uint32_t rmask, uint64_t va, uint64_t size) {
    if (target == NULL) {
        return 0ULL;
    }
    while (__atomic_exchange_n(&target->rfence_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        /* Brief spin */
    }
    if ((rmask & RV_RFENCE_SFENCE_VMA_VA) != 0U && (target->rfence_mask & RV_RFENCE_SFENCE_VMA_VA) != 0U) {
        /* Multiple VA ranges queued before target drained -> escalate cleanly to full SFENCE_VMA_ALL */
        target->rfence_mask |= RV_RFENCE_SFENCE_VMA_ALL;
    } else {
        target->rfence_mask |= rmask;
        if ((rmask & RV_RFENCE_SFENCE_VMA_VA) != 0U) {
            target->rfence_va = va;
            target->rfence_size = size;
        }
    }
    uint64_t seq = target->rfence_req_seq + 1ULL;
    __atomic_store_n(&target->rfence_req_seq, seq, __ATOMIC_RELEASE);
    __atomic_store_n(&target->rfence_lock, 0U, __ATOMIC_RELEASE);
    __atomic_fetch_or(&target->async_exit_flags, RV_EXIT_FLAG_RFENCE, __ATOMIC_SEQ_CST);
    return seq;
}

static void rv64_drain_smc_ring(rv64_cpu_t *ctx) {
    __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_SMC, __ATOMIC_SEQ_CST);
    uint32_t local_ring[RV_SMC_RING_SIZE];
    uint32_t local_cnt = 0U;
    uint8_t flush_all = 0U;
    uint64_t seen_req_seq = 0ULL;
    while (__atomic_exchange_n(&ctx->smc_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    flush_all = ctx->smc_flush_all;
    ctx->smc_flush_all = 0U;
    seen_req_seq = ctx->smc_req_seq;
    local_cnt = ctx->smc_inv_count;
    if (local_cnt > RV_SMC_RING_SIZE) {
        local_cnt = RV_SMC_RING_SIZE;
    }
    if (local_cnt > 0U) {
        memcpy(local_ring, ctx->smc_inv_ring, (size_t)local_cnt * sizeof(uint32_t));
        ctx->smc_inv_count = 0U;
    }
    __atomic_store_n(&ctx->smc_lock, 0U, __ATOMIC_RELEASE);

    if ((flush_all & 1U) != 0U) {
        rv64_jit_flush(ctx);
        rv64_softmmu_flush_all(ctx);
    } else {
        if ((flush_all & 2U) != 0U) {
            rv64_softmmu_flush_all(ctx);
        }
        for (uint32_t i = 0U; i < local_cnt; i++) {
            uint32_t e = local_ring[i];
            if ((e & RV_SMC_RING_MARK_CODE_BIT) != 0U) {
                if ((flush_all & 2U) == 0U) {
                    rv64_softmmu_mark_code_page(ctx, e & ~RV_SMC_RING_MARK_CODE_BIT);
                }
            } else {
                rv64_jit_invalidate_phys_page(ctx, e);
            }
        }
    }
    if (seen_req_seq > 0ULL) {
        __atomic_store_n(&ctx->smc_ack_seq, seen_req_seq, __ATOMIC_RELEASE);
    }
}

/* ============================================================================
 * Machine-wide QSBR reclamation barrier for JIT code buffers / TB pools.
 *
 * Readers report the current epoch whenever they are at a TB/slice safe point
 * (rv64_jit_qsbr_enter) and are forced out of compiled code/slices by
 * RV_EXIT_FLAG_JIT_QSBR. A reclaiming hart increments the epoch, waits until
 * every other hart is either outside a slice/JIT run or has reported the new
 * epoch, then may reset/reuse code buffers and TB descriptors. It clears the
 * flags/active gate afterwards so readers resume.
 * ========================================================================== */

static void rv64_jit_qsbr_report(rv64_cpu_t *ctx, uint64_t epoch) {
    rv64_machine_t *m = ctx->machine;
    if (m == NULL || ctx->hart_id >= RV_MAX_HARTS) {
        return;
    }
    __atomic_store_n(&m->jit_qs_epoch[ctx->hart_id], epoch, __ATOMIC_RELEASE);
}

void rv64_jit_qsbr_enter(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->machine->num_harts <= 1U) {
        return;
    }
    rv64_machine_t *m = ctx->machine;
    if (__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }
    uint32_t spins = 0U;
    for (;;) {
        uint64_t epoch = __atomic_load_n(&m->jit_qsbr_epoch, __ATOMIC_ACQUIRE);
        rv64_jit_qsbr_report(ctx, epoch);
        if (__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) == 0U) {
            return;
        }
        if (++spins >= 256U) {
            rv_thread_yield();
            spins = 0U;
        }
    }
}

void rv64_jit_qsbr_begin(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->machine->num_harts <= 1U) {
        return;
    }
    rv64_machine_t *m = ctx->machine;
    uint32_t spins = 0U;
    /* Wait for any concurrent reclaim (reporting our quiescent epoch if it is
     * waiting on a hart that happens to be at a dispatcher boundary). */
    for (;;) {
        if (__atomic_load_n(&m->jit_qsbr_active, __ATOMIC_ACQUIRE) != 0U) {
            uint64_t ep = __atomic_load_n(&m->jit_qsbr_epoch, __ATOMIC_ACQUIRE);
            rv64_jit_qsbr_report(ctx, ep);
            if (++spins >= 64U) {
                rv_thread_yield();
                spins = 0U;
            }
            continue;
        }
        if (__atomic_exchange_n(&m->jit_qsbr_lock, 1U, __ATOMIC_ACQUIRE) == 0U) {
            break;
        }
        if (++spins >= 64U) {
            rv_thread_yield();
            spins = 0U;
        }
    }
    uint64_t epoch = __atomic_load_n(&m->jit_qsbr_epoch, __ATOMIC_RELAXED) + 1ULL;
    __atomic_store_n(&m->jit_qsbr_epoch, epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&m->jit_qsbr_active, 1U, __ATOMIC_RELEASE);
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        rv64_cpu_t *hc = m->harts[h];
        if (hc == NULL || h == ctx->hart_id) {
            continue;
        }
        __atomic_fetch_or(&hc->async_exit_flags, RV_EXIT_FLAG_JIT_QSBR, __ATOMIC_SEQ_CST);
    }
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        rv64_cpu_t *hc = m->harts[h];
        if (hc == NULL || h == ctx->hart_id) {
            continue;
        }
        uint32_t wait_spins = 0U;
        for (;;) {
            uint64_t qs = __atomic_load_n(&m->jit_qs_epoch[h], __ATOMIC_ACQUIRE);
            uint32_t in_slice = __atomic_load_n(&hc->in_slice, __ATOMIC_ACQUIRE);
            uint32_t in_run = __atomic_load_n(&hc->jit_in_run, __ATOMIC_ACQUIRE);
            if (qs >= epoch || (in_slice == 0U && in_run == 0U)) {
                break;
            }
            if (++wait_spins >= 256U) {
                rv_thread_yield();
                wait_spins = 0U;
            }
        }
    }
}

void rv64_jit_qsbr_end(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->machine == NULL || ctx->machine->num_harts <= 1U) {
        return;
    }
    rv64_machine_t *m = ctx->machine;
    for (uint32_t h = 0U; h < m->num_harts; ++h) {
        rv64_cpu_t *hc = m->harts[h];
        if (hc != NULL) {
            __atomic_fetch_and(&hc->async_exit_flags, ~RV_EXIT_FLAG_JIT_QSBR, __ATOMIC_SEQ_CST);
        }
    }
    __atomic_store_n(&m->jit_qsbr_active, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->jit_qsbr_lock, 0U, __ATOMIC_RELEASE);
}

bool rv64_process_async_flags(rv64_cpu_t *ctx) {
    if (ctx == NULL) {
        return false;
    }
    uint32_t flags = __atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE);
    if (flags == 0U) {
        return false;
    }

    if ((flags & RV_EXIT_FLAG_SMC) != 0U) {
        rv64_drain_smc_ring(ctx);
    }

    if ((flags & RV_EXIT_FLAG_RFENCE) != 0U) {
        __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_RFENCE, __ATOMIC_SEQ_CST);
        uint32_t rmask = 0U;
        uint64_t rva = 0ULL;
        uint64_t rsize = 0ULL;
        uint64_t rseq = 0ULL;
        while (__atomic_exchange_n(&ctx->rfence_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
        rmask = ctx->rfence_mask;
        rva = ctx->rfence_va;
        rsize = ctx->rfence_size;
        rseq = ctx->rfence_req_seq;
        ctx->rfence_mask = 0U;
        __atomic_store_n(&ctx->rfence_lock, 0U, __ATOMIC_RELEASE);

        if ((rmask & RV_RFENCE_FENCE_I) != 0U) {
            /* All cross-hart code-page stores are already tracked in smc_inv_ring at 4 KiB page
             * granularity via m->smc_code_page_4k; draining smc_inv_ring guarantees exact I-cache
             * coherency with ZERO full 32-64 MiB JIT code-cache flushes! */
            rv64_drain_smc_ring(ctx);
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
        }
        if ((rmask & RV_RFENCE_SFENCE_VMA_ALL) != 0U) {
            rv64_tlb_flush_all(ctx);
            rv64_jit_invalidate_va_cache(ctx);
        } else if ((rmask & RV_RFENCE_SFENCE_VMA_VA) != 0U) {
            if (rsize == 0ULL || rsize == UINT64_MAX || rsize > (64ULL * 4096ULL)) {
                rv64_tlb_flush_all(ctx);
                rv64_jit_invalidate_va_cache(ctx);
            } else {
                uint64_t start_pg = rva & ~0xFFFULL;
                uint64_t end_pg = (rva + rsize - 1ULL) & ~0xFFFULL;
                bool flushed_all = false;
                for (uint64_t pg = start_pg; pg <= end_pg; pg += 4096ULL) {
                    if (rv64_tlb_flush_va(ctx, pg)) {
                        rv64_jit_invalidate_va_cache(ctx);
                        flushed_all = true;
                        break;
                    }
                    rv64_jit_invalidate_va_page(ctx, pg);
                    if (pg == UINT64_MAX - 4095ULL) {
                        break;
                    }
                }
                (void)flushed_all;
            }
        }
        if (rseq > __atomic_load_n(&ctx->rfence_ack_seq, __ATOMIC_RELAXED)) {
            __atomic_store_n(&ctx->rfence_ack_seq, rseq, __ATOMIC_RELEASE);
        }
    }

    if ((flags & RV_EXIT_FLAG_VRAM_FLUSH) != 0U) {
        __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_VRAM_FLUSH, __ATOMIC_SEQ_CST);
        rv64_softmmu_invalidate_vram_w(ctx);
        if (ctx->machine != NULL) {
            ctx->vram_w_seen_gen = __atomic_load_n(&ctx->machine->vram_w_flush_gen, __ATOMIC_ACQUIRE);
        }
    }

    if ((flags & RV_EXIT_FLAG_IRQ) != 0U) {
        __atomic_fetch_and(&ctx->async_exit_flags, ~RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
        ctx->jit_check_irq = 1U;
    }
    if ((flags & RV_EXIT_FLAG_JIT_QSBR) != 0U) {
        /* Leave bit set until the reclaiming hart finishes and clears it; returning true
         * makes rv64_jit_run / run_hart_slice_core break to a quiescent boundary. */
        return true;
    }
    return (flags & (RV_EXIT_FLAG_PAUSE | RV_EXIT_FLAG_STOP)) != 0U;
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
        for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
            rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
            if (!sc->valid) continue;
            for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
                __atomic_store_n(&sc->r[b][idx].tag, RV_SOFTMMU_INVALID, __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w[b][idx].tag, RV_SOFTMMU_INVALID, __ATOMIC_RELEASE);
            }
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

RV_INLINE uint32_t smc_page_count_for_size(uint64_t size_bytes) {
    uint64_t p = (size_bytes + 4095ULL) >> 12;
    if (p == 0ULL) {
        p = 1ULL;
    }
    return (uint32_t)p;
}

RV_INLINE uint32_t ram_page_length_m(const rv64_machine_t *m, uint32_t page_idx) {
    uint64_t page_base = ((uint64_t)page_idx) << RV_RAM_PAGE_SHIFT;
    if (page_base >= m->ram_size) {
        return 0U;
    }
    uint64_t remaining = m->ram_size - page_base;
    return remaining < (uint64_t)RV_RAM_PAGE_SIZE ? (uint32_t)remaining : RV_RAM_PAGE_SIZE;
}

RV_INLINE bool ram_in_bounds_m(const rv64_machine_t *m, uint64_t phys_addr, uint64_t width) {
    if (RV_UNLIKELY(m->ram_size == 0ULL || width > m->ram_size)) {
        return false;
    }
    uint64_t offset = phys_addr - m->ram_base;
    return offset <= m->ram_size - width;
}

RV_INLINE bool ram_in_bounds(const rv64_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    return ram_in_bounds_m(ctx->machine, phys_addr, width);
}

/* ============================================================================
 * Native Linear 32bpp VRAM Aperture (Zero JNI VM-Exit, 32x32 Dirty Tiles,
 * Direct SoftMMU Mapping + QEMU Dirty-Page Tracking + Dual Aperture Support)
 * ========================================================================== */

#define RV_VRAM_MAX_BYTES (16ULL * 1024ULL * 1024ULL)
#define RV_VRAM_MAX_TILES (64U * 64U)
#define RV_VRAM_MAX_PAGES (RV_VRAM_MAX_BYTES >> 12) /* 4,096 x 4 KiB pages */

RV_INLINE uint64_t vram_compute_recip(uint32_t w) {
    if (w == 0U) {
        return 0ULL;
    }
    /* Exact ceil(2^40 / w): for all 0 <= idx < 2^22 and 1 <= w <= 262144,
     * ((uint64_t)idx * recip) >> 40 == idx / w with zero overflow and zero division! */
    return ((1ULL << 40) + (uint64_t)w - 1ULL) / (uint64_t)w;
}

RV_INLINE uint32_t vram_div_w_m(const rv64_machine_t *m, uint32_t pixel_idx) {
    return (uint32_t)(((uint64_t)pixel_idx * m->vram_w_recip_mul) >> 40);
}

RV_INLINE bool vram_resolve_offset_m(const rv64_machine_t *m, uint64_t phys_addr, uint64_t width, uint64_t *out_off) {
    uint64_t vsz = __atomic_load_n(&m->vram_size, __ATOMIC_ACQUIRE);
    if (RV_UNLIKELY(vsz == 0ULL || width > vsz || m->vram_pixels == NULL)) {
        return false;
    }
    uint64_t max_off = vsz - width;
    if (m->vram_base != 0ULL) {
        uint64_t off = phys_addr - m->vram_base;
        if (off <= max_off) {
            *out_off = off;
            return true;
        }
    }
    if (m->vram_alias_base != 0ULL) {
        uint64_t off = phys_addr - m->vram_alias_base;
        if (off <= max_off) {
            *out_off = off;
            return true;
        }
    }
    return false;
}

RV_INLINE bool vram_resolve_offset(const rv64_cpu_t *ctx, uint64_t phys_addr, uint64_t width, uint64_t *out_off) {
    return vram_resolve_offset_m(ctx->machine, phys_addr, width, out_off);
}

RV_INLINE bool vram_in_bounds(const rv64_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    uint64_t off = 0ULL;
    return vram_resolve_offset_m(ctx->machine, phys_addr, width, &off);
}

RV_INLINE void vram_or_tile_bit_m(rv64_machine_t *m, uint32_t tile_idx) {
    uint32_t word_idx = tile_idx >> 6;
    if (RV_LIKELY(word_idx < 64U)) {
        uint64_t mask = 1ULL << (tile_idx & 63U);
        if ((__atomic_load_n(&m->vram_dirty_tiles[word_idx], __ATOMIC_RELAXED) & mask) == 0ULL) {
            __atomic_fetch_or(&m->vram_dirty_tiles[word_idx], mask, __ATOMIC_SEQ_CST);
        }
    }
}

RV_INLINE void vram_or_tile_range_m(rv64_machine_t *m, uint32_t tile_start, uint32_t tile_end_incl) {
    uint32_t w_lo = tile_start >> 6;
    uint32_t w_hi = tile_end_incl >> 6;
    if (w_hi >= 64U) {
        w_hi = 63U;
    }
    for (uint32_t wi = w_lo; wi <= w_hi; wi++) {
        uint32_t b_lo = (wi == w_lo) ? (tile_start & 63U) : 0U;
        uint32_t b_hi = (wi == w_hi) ? (tile_end_incl & 63U) : 63U;
        uint32_t cnt = b_hi - b_lo + 1U;
        uint64_t mask = (cnt >= 64U) ? ~0ULL : (((1ULL << cnt) - 1ULL) << b_lo);
        if ((__atomic_load_n(&m->vram_dirty_tiles[wi], __ATOMIC_RELAXED) & mask) != mask) {
            __atomic_fetch_or(&m->vram_dirty_tiles[wi], mask, __ATOMIC_SEQ_CST);
        }
    }
}

RV_INLINE void vram_mark_pixel_dirty(rv64_cpu_t *ctx, uint32_t pixel_idx) {
    rv64_machine_t *m = ctx->machine;
    if (pixel_idx >= m->vram_scanout_pixels) {
        return;
    }
    uint32_t w = m->vram_w;
    uint32_t py = vram_div_w_m(m, pixel_idx);
    uint32_t px = pixel_idx - py * w;
    uint32_t tile_idx = (py >> 5) * m->vram_tiles_x + (px >> 5);
    vram_or_tile_bit_m(m, tile_idx);
    if (RV_UNLIKELY(__atomic_load_n(&m->vram_has_writes, __ATOMIC_RELAXED) == 0U)) {
        __atomic_store_n(&m->vram_has_writes, 1U, __ATOMIC_RELEASE);
    }
}

/* Marks all 32x32 tiles intersecting a 4 KiB VRAM page (1,024 pixels = 1..2 scanlines) with
 * ZERO integer division and minimal (often 0!) atomic operations. */
static void vram_mark_page_dirty_tiles_m(rv64_machine_t *m, uint32_t vpage_4k) {
    uint32_t scanout = m->vram_scanout_pixels;
    uint32_t p_start = vpage_4k << 10;
    if (p_start >= scanout || m->vram_w == 0U || m->vram_tiles_x == 0U) {
        return;
    }
    uint32_t p_last = p_start + 1023U;
    if (p_last >= scanout) {
        p_last = scanout - 1U;
    }
    uint32_t w = m->vram_w;
    uint32_t tx = m->vram_tiles_x;
    uint32_t y0 = vram_div_w_m(m, p_start);
    uint32_t x0 = p_start - y0 * w;
    uint32_t y1 = vram_div_w_m(m, p_last);
    uint32_t x1 = p_last - y1 * w;
    uint32_t ty0 = y0 >> 5;
    uint32_t ty1 = y1 >> 5;

    for (uint32_t ty = ty0; ty <= ty1; ty++) {
        uint32_t row_base = ty * tx;
        uint32_t band_y0 = ty << 5;
        uint32_t band_y1 = band_y0 + 31U;
        uint32_t sy0 = (y0 > band_y0) ? y0 : band_y0;
        uint32_t sy1 = (y1 < band_y1) ? y1 : band_y1;
        if (sy0 == sy1) {
            uint32_t lx0 = (sy0 == y0) ? (x0 >> 5) : 0U;
            uint32_t lx1 = (sy1 == y1) ? (x1 >> 5) : (tx - 1U);
            vram_or_tile_range_m(m, row_base + lx0, row_base + lx1);
        } else if (sy1 == sy0 + 1U && sy0 == y0 && sy1 == y1) {
            uint32_t tx_hi_prev = x1 >> 5;
            uint32_t tx_lo_curr = x0 >> 5;
            if (tx_lo_curr <= tx_hi_prev + 1U) {
                vram_or_tile_range_m(m, row_base, row_base + tx - 1U);
            } else {
                vram_or_tile_range_m(m, row_base, row_base + tx_hi_prev);
                vram_or_tile_range_m(m, row_base + tx_lo_curr, row_base + tx - 1U);
            }
        } else {
            vram_or_tile_range_m(m, row_base, row_base + tx - 1U);
        }
    }

    if (RV_UNLIKELY(__atomic_load_n(&m->vram_has_writes, __ATOMIC_RELAXED) == 0U)) {
        __atomic_store_n(&m->vram_has_writes, 1U, __ATOMIC_RELEASE);
    }
}

/* Atomically invalidates only VRAM entries cached in softmmu_w across all 3 banks (< 2 us)
 * so the next frame's stores re-trigger QEMU dirty-page tracking cleanly without racing JIT! */
void rv64_softmmu_invalidate_vram_w(rv64_cpu_t *ctx) {
    if (RV_UNLIKELY(ctx == NULL || ctx->machine == NULL || !ctx->softmmu_initialized)) {
        return;
    }
    rv64_machine_t *m = ctx->machine;
    uint64_t vb1 = m->vram_base;
    uint64_t vb2 = m->vram_alias_base;
    uint64_t vsz = m->vram_size;
    if (vsz < 4096ULL || (vb1 == 0ULL && vb2 == 0ULL)) {
        return;
    }
    uint64_t max_off = vsz - 4096ULL;
    for (uint32_t c = 0U; c < RV_SOFTMMU_CONTEXTS; c++) {
        rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
        if (!sc->valid) continue;
        for (uint32_t b = 0U; b < RV_SOFTMMU_BANKS; b++) {
            uint64_t mask = __atomic_load_n(&sc->w_dirty[b], __ATOMIC_ACQUIRE);
            if (mask == 0ULL) {
                continue;
            }
            rv64_softmmu_entry_t *tbl = sc->w[b];
            const uint64_t *pa_tbl = sc->w_pa[b];
            while (mask != 0ULL) {
                uint32_t chunk = (uint32_t)__builtin_ctzll(mask);
                mask &= mask - 1ULL;
                uint32_t base = chunk << 6;
                for (uint32_t i = 0U; i < 64U; i++) {
                    uint32_t idx = base + i;
                    uint64_t cur_tag = __atomic_load_n(&tbl[idx].tag, __ATOMIC_ACQUIRE);
                    if ((cur_tag & RV_SOFTMMU_SLOW_BIT) != 0ULL) {
                        continue;
                    }
                    uint64_t pa = __atomic_load_n(&pa_tbl[idx], __ATOMIC_RELAXED);
                    bool is_vram = (vb1 != 0ULL && (pa - vb1) <= max_off) ||
                                   (vb2 != 0ULL && (pa - vb2) <= max_off);
                    if (is_vram) {
                        (void)__atomic_compare_exchange_n(&tbl[idx].tag, &cur_tag, RV_SOFTMMU_INVALID,
                                                          false, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    }
                }
            }
        }
    }
}

static void machine_invalidate_vram_w_all_harts(rv64_machine_t *m) {
    if (m == NULL) {
        return;
    }
    __atomic_fetch_add(&m->vram_w_flush_gen, 1U, __ATOMIC_SEQ_CST);
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        rv64_cpu_t *hart = m->harts[h];
        if (hart != NULL) {
            rv64_softmmu_invalidate_vram_w(hart);
            if (m->num_harts > 1U &&
                __atomic_load_n(&hart->hart_state, __ATOMIC_ACQUIRE) != RV_HART_STATE_STOPPED) {
                __atomic_fetch_or(&hart->async_exit_flags, RV_EXIT_FLAG_VRAM_FLUSH, __ATOMIC_SEQ_CST);
            }
        }
    }
}

static void machine_config_lock(rv64_machine_t *m) {
    while (__atomic_exchange_n(&m->config_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        rv_thread_yield();
    }
}

static void machine_config_unlock(rv64_machine_t *m) {
    __atomic_store_n(&m->config_lock, 0U, __ATOMIC_RELEASE);
}

/*
 * Thread-safe cross-hart SoftMMU (and optional JIT) flush barrier.
 * Never mutates another concurrently executing hart's SoftMMU/JIT tables directly: instead
 * enqueues smc_flush_all + RV_EXIT_FLAG_SMC and waits until every hart is either outside
 * run_hart_slice_core (in_slice == 0, guaranteeing flush on next entry) or has already drained
 * our target sequence number (smc_ack_seq >= target_seq).
 */
static void machine_sync_flush_all_harts(rv64_machine_t *m, bool flush_jit) {
    if (m == NULL) {
        return;
    }
    if (m->num_harts <= 1U) {
        rv64_cpu_t *h0 = m->harts[0];
        if (h0 != NULL && __atomic_load_n(&h0->in_slice, __ATOMIC_SEQ_CST) == 0U) {
            if (flush_jit) {
                rv64_jit_flush(h0);
            }
            rv64_softmmu_flush_all(h0);
            return;
        }
    }
    uint64_t target_seq[RV_MAX_HARTS];
    uint8_t flag_bit = flush_jit ? 1U : 2U;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        rv64_cpu_t *hart = m->harts[h];
        target_seq[h] = 0ULL;
        if (hart == NULL) {
            continue;
        }
        while (__atomic_exchange_n(&hart->smc_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
        hart->smc_flush_all |= flag_bit;
        if (flush_jit) {
            hart->smc_inv_count = 0U;
        }
        uint64_t seq = hart->smc_req_seq + 1ULL;
        hart->smc_req_seq = seq;
        target_seq[h] = seq;
        __atomic_store_n(&hart->smc_lock, 0U, __ATOMIC_RELEASE);
        __atomic_fetch_or(&hart->async_exit_flags, RV_EXIT_FLAG_SMC, __ATOMIC_SEQ_CST);
    }
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        rv64_cpu_t *hart = m->harts[h];
        if (hart == NULL || target_seq[h] == 0ULL) {
            continue;
        }
        uint32_t spins = 0U;
        while (__atomic_load_n(&hart->in_slice, __ATOMIC_SEQ_CST) != 0U &&
               __atomic_load_n(&hart->smc_ack_seq, __ATOMIC_ACQUIRE) < target_seq[h]) {
            if (++spins >= 256U) {
                rv_thread_yield();
            }
        }
    }
}

static void machine_flush_softmmu_all_harts(rv64_machine_t *m) {
    machine_sync_flush_all_harts(m, false);
}

RV_INLINE uint64_t vram_read(const rv64_cpu_t *ctx, uint64_t off, int width) {
    const uint8_t *base = ((const uint8_t *)ctx->machine->vram_pixels) + off;
    switch (width) {
        case 1: return (uint64_t)base[0];
        case 2: return (uint64_t)read_le16(base);
        case 4: return (uint64_t)read_le32(base);
        default: return read_le64(base);
    }
}

RV_INLINE void vram_write(rv64_cpu_t *ctx, uint64_t off, int width, uint64_t val) {
    rv64_machine_t *m = ctx->machine;
    uint8_t first_write = (__atomic_load_n(&m->vram_has_writes, __ATOMIC_RELAXED) == 0U) ? 1U : 0U;
    uint32_t scanout = m->vram_scanout_pixels;
    if (width == 4 && (off & 3ULL) == 0ULL) {
        uint32_t idx = (uint32_t)(off >> 2);
        uint32_t nv = (uint32_t)val;
        uint32_t ov = m->vram_pixels[idx];
        m->vram_pixels[idx] = nv;
        if (idx < scanout && (nv != ov || first_write != 0U)) {
            vram_mark_pixel_dirty(ctx, idx);
        }
        return;
    }
    if (width == 8 && (off & 3ULL) == 0ULL) {
        uint32_t idx0 = (uint32_t)(off >> 2);
        uint32_t lo = (uint32_t)val;
        uint32_t hi = (uint32_t)(val >> 32);
        uint32_t o0 = m->vram_pixels[idx0];
        uint32_t o1 = m->vram_pixels[idx0 + 1U];
        m->vram_pixels[idx0] = lo;
        m->vram_pixels[idx0 + 1U] = hi;
        bool d0 = (idx0 < scanout) && (lo != o0 || first_write != 0U);
        bool d1 = (idx0 + 1U < scanout) && (hi != o1 || first_write != 0U);
        if (d0 || d1) {
            uint32_t w = m->vram_w;
            uint32_t py0 = vram_div_w_m(m, idx0);
            uint32_t px0 = idx0 - py0 * w;
            if (d0) {
                vram_or_tile_bit_m(m, (py0 >> 5) * m->vram_tiles_x + (px0 >> 5));
            }
            if (d1) {
                uint32_t px1 = px0 + 1U;
                uint32_t py1 = py0;
                if (RV_UNLIKELY(px1 >= w)) {
                    px1 = 0U;
                    py1 = py0 + 1U;
                }
                if (!d0 || (px1 & 31U) == 0U) {
                    vram_or_tile_bit_m(m, (py1 >> 5) * m->vram_tiles_x + (px1 >> 5));
                }
            }
            if (RV_UNLIKELY(first_write != 0U)) {
                __atomic_store_n(&m->vram_has_writes, 1U, __ATOMIC_RELEASE);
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
        saved[i] = m->vram_pixels[p_first + i];
    }
    uint8_t *dst = ((uint8_t *)m->vram_pixels) + off;
    for (int i = 0; i < width; i++) {
        dst[i] = (uint8_t)((val >> (i * 8)) & 0xFFULL);
    }
    for (uint32_t i = 0U; i < p_count; i++) {
        uint32_t pi = p_first + i;
        if (pi < scanout && (m->vram_pixels[pi] != saved[i] || first_write != 0U)) {
            vram_mark_pixel_dirty(ctx, pi);
            first_write = 0U;
        }
    }
}

static void vram_destroy_m(rv64_machine_t *m) {
    if (m == NULL) {
        return;
    }
    bool had_vram = (m->vram_pixels != NULL || m->vram_size != 0ULL);
    __atomic_store_n(&m->vram_size, 0ULL, __ATOMIC_SEQ_CST);
    if (had_vram) {
        machine_flush_softmmu_all_harts(m);
    }
    free(m->vram_pixels);
    m->vram_pixels = NULL;
    m->vram_base = 0ULL;
    m->vram_alias_base = 0ULL;
    m->vram_w = 0U;
    m->vram_h = 0U;
    m->vram_scanout_pixels = 0U;
    m->vram_tiles_x = 0U;
    m->vram_tiles_y = 0U;
    m->vram_w_recip_mul = 0ULL;
    memset(m->vram_dirty_tiles, 0, sizeof(m->vram_dirty_tiles));
    memset(m->vram_dirty_pages, 0, sizeof(m->vram_dirty_pages));
    __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_has_writes, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_RELEASE);
}

/* ============================================================================
 * Sparse 64 KiB PFlash0/PFlash1 Read-Array Mirror (Zero VM-Exit Read & XIP)
 * ========================================================================== */

static void pflash_destroy_slot_m(rv64_machine_t *m, uint32_t slot) {
    if (m == NULL || slot >= RV_MAX_PFLASH_SLOTS) {
        return;
    }
    rv64_pflash_slot_t *pf = &m->pflash[slot];
    bool had_mapping = (pf->size != 0ULL);
    bool had_jit_tb = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
    __atomic_store_n(&pf->array_mode, 0U, __ATOMIC_SEQ_CST);
    pf->size = 0ULL;
    pf->base = 0ULL;
    if (had_mapping || had_jit_tb) {
        machine_sync_flush_all_harts(m, had_jit_tb);
    }
    if (pf->chunks_64k != NULL) {
        for (uint32_t i = 0U; i < pf->num_chunks; i++) {
            free(pf->chunks_64k[i]);
        }
        free(pf->chunks_64k);
        pf->chunks_64k = NULL;
    }
    free(pf->default_fill);
    pf->default_fill = NULL;
    pf->num_chunks = 0U;
    pf->has_jit_tb = 0U;
}

static void pflash_destroy_all_m(rv64_machine_t *m) {
    if (m == NULL) {
        return;
    }
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        pflash_destroy_slot_m(m, s);
    }
}

const uint8_t *rv64_pflash_resolve_read_page(const rv64_cpu_t *ctx, uint64_t pa_page,
                                             uint32_t *out_slot, uint32_t *out_page_4k) {
    const rv64_machine_t *m = ctx->machine;
    pa_page &= ~0xFFFULL;
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        const rv64_pflash_slot_t *pf = &m->pflash[s];
        if (pf->size < 4096ULL || __atomic_load_n(&pf->array_mode, __ATOMIC_ACQUIRE) == 0U ||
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
        const uint8_t *chunk = __atomic_load_n(&pf->chunks_64k[chunk_idx], __ATOMIC_ACQUIRE);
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
    const rv64_machine_t *m = ctx->machine;
    uint64_t uwidth = (uint64_t)(uint32_t)width;
    for (uint32_t s = 0U; s < RV_MAX_PFLASH_SLOTS; s++) {
        const rv64_pflash_slot_t *pf = &m->pflash[s];
        if (pf->size < uwidth || __atomic_load_n(&pf->array_mode, __ATOMIC_ACQUIRE) == 0U ||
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
            const uint8_t *chunk = __atomic_load_n(&pf->chunks_64k[chunk_idx], __ATOMIC_ACQUIRE);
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
            const uint8_t *ch = __atomic_load_n(&pf->chunks_64k[ci], __ATOMIC_ACQUIRE);
            uint8_t b = (ch != NULL) ? ch[o & RV_PFLASH_CHUNK_MASK] : pf->default_fill[ci];
            raw |= ((uint64_t)b) << (i * 8);
        }
        *out_val = raw;
        return true;
    }
    return false;
}

RV_INLINE uint8_t *ram_get_or_alloc_page_m(rv64_machine_t *m, rv64_cpu_t *ctx, uint32_t page_idx) {
    uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
    if (RV_UNLIKELY(page == NULL)) {
        uint8_t *fresh = (uint8_t *)calloc(1U, RV_RAM_PAGE_SIZE);
        if (fresh == NULL) {
            return NULL;
        }
        uint8_t *expected = NULL;
        if (__atomic_compare_exchange_n(&m->pages[page_idx], &expected, fresh, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            page = fresh;
            if (m->num_harts == 1U && ctx != NULL) {
                softmmu_on_zero_page_alloc(ctx);
            }
        } else {
            free(fresh);
            page = expected;
        }
    }
    return page;
}

RV_INLINE uint8_t *ram_get_or_alloc_page(rv64_cpu_t *ctx, uint32_t page_idx) {
    return ram_get_or_alloc_page_m(ctx->machine, ctx, page_idx);
}

RV_INLINE uint8_t ram_read_u8_off_m(const rv64_machine_t *m, uint64_t off) {
    const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
    return page ? page[off & RV_RAM_PAGE_MASK] : 0U;
}

RV_INLINE uint8_t ram_read_u8_off(const rv64_cpu_t *ctx, uint64_t off) {
    return ram_read_u8_off_m(ctx->machine, off);
}

RV_INLINE void ram_write_u8_off(rv64_cpu_t *ctx, uint64_t off, uint8_t val) {
    uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
    if (RV_LIKELY(page != NULL)) {
        page[off & RV_RAM_PAGE_MASK] = val;
        rv64_jit_smc_write_range(ctx, off, 1U);
    }
}

RV_INLINE uint16_t ram_read_u16_off_m(const rv64_machine_t *m, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 2U)) {
        const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        return page ? read_le16(page + page_off) : 0U;
    }
    return (uint16_t)((uint16_t)ram_read_u8_off_m(m, off) |
                      ((uint16_t)ram_read_u8_off_m(m, off + 1ULL) << 8));
}

RV_INLINE uint16_t ram_read_u16_off(const rv64_cpu_t *ctx, uint64_t off) {
    return ram_read_u16_off_m(ctx->machine, off);
}

RV_INLINE uint32_t ram_read_u32_off_m(const rv64_machine_t *m, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 4U)) {
        const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        return page ? read_le32(page + page_off) : 0U;
    }
    return (uint32_t)ram_read_u8_off_m(m, off) |
           ((uint32_t)ram_read_u8_off_m(m, off + 1ULL) << 8) |
           ((uint32_t)ram_read_u8_off_m(m, off + 2ULL) << 16) |
           ((uint32_t)ram_read_u8_off_m(m, off + 3ULL) << 24);
}

RV_INLINE uint32_t ram_read_u32_off(const rv64_cpu_t *ctx, uint64_t off) {
    return ram_read_u32_off_m(ctx->machine, off);
}

RV_INLINE uint64_t ram_read_u64_off_m(const rv64_machine_t *m, uint64_t off) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 8U)) {
        const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
        return page ? read_le64(page + page_off) : 0ULL;
    }
    uint64_t r = 0ULL;
    for (uint32_t i = 0; i < 8U; i++) {
        r |= ((uint64_t)ram_read_u8_off_m(m, off + (uint64_t)i)) << (i * 8U);
    }
    return r;
}

RV_INLINE uint64_t ram_read_u64_off(const rv64_cpu_t *ctx, uint64_t off) {
    return ram_read_u64_off_m(ctx->machine, off);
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

RV_INLINE void ram_write_u8_off_m(rv64_machine_t *m, uint64_t off, uint8_t val) {
    uint8_t *page = ram_get_or_alloc_page_m(m, (m->num_harts == 1U) ? m->harts[0] : NULL,
                                            (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
    if (RV_LIKELY(page != NULL)) {
        page[off & RV_RAM_PAGE_MASK] = val;
        rv64_jit_smc_write_range_machine(m, off, 1U);
    }
}

RV_INLINE void ram_write_u16_off_m(rv64_machine_t *m, uint64_t off, uint16_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 2U)) {
        uint8_t *page = ram_get_or_alloc_page_m(m, (m->num_harts == 1U) ? m->harts[0] : NULL,
                                                (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le16(page + page_off, val);
            rv64_jit_smc_write_range_machine(m, off, 2U);
        }
        return;
    }
    ram_write_u8_off_m(m, off, (uint8_t)(val & 0xFFU));
    ram_write_u8_off_m(m, off + 1ULL, (uint8_t)(val >> 8));
}

RV_INLINE void ram_write_u32_off_m(rv64_machine_t *m, uint64_t off, uint32_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 4U)) {
        uint8_t *page = ram_get_or_alloc_page_m(m, (m->num_harts == 1U) ? m->harts[0] : NULL,
                                                (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le32(page + page_off, val);
            rv64_jit_smc_write_range_machine(m, off, 4U);
        }
        return;
    }
    ram_write_u8_off_m(m, off, (uint8_t)(val & 0xFFU));
    ram_write_u8_off_m(m, off + 1ULL, (uint8_t)((val >> 8) & 0xFFU));
    ram_write_u8_off_m(m, off + 2ULL, (uint8_t)((val >> 16) & 0xFFU));
    ram_write_u8_off_m(m, off + 3ULL, (uint8_t)((val >> 24) & 0xFFU));
}

RV_INLINE void ram_write_u64_off_m(rv64_machine_t *m, uint64_t off, uint64_t val) {
    uint32_t page_off = (uint32_t)(off & RV_RAM_PAGE_MASK);
    if (RV_LIKELY(page_off <= RV_RAM_PAGE_SIZE - 8U)) {
        uint8_t *page = ram_get_or_alloc_page_m(m, (m->num_harts == 1U) ? m->harts[0] : NULL,
                                                (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (RV_LIKELY(page != NULL)) {
            write_le64(page + page_off, val);
            rv64_jit_smc_write_range_machine(m, off, 8U);
        }
        return;
    }
    for (uint32_t i = 0; i < 8U; i++) {
        ram_write_u8_off_m(m, off + (uint64_t)i, (uint8_t)((val >> (i * 8U)) & 0xFFU));
    }
}

RV_INLINE bool ram_page_in_cow_m(const rv64_machine_t *m, const uint8_t *page) {
    if (m == NULL || m->ram_cow_base == NULL || page == NULL) {
        return false;
    }
    uintptr_t p = (uintptr_t)page;
    uintptr_t base = (uintptr_t)m->ram_cow_base;
    return p >= base && p - base < (uintptr_t)m->ram_cow_len;
}

static void ram_cow_release_m(rv64_machine_t *m) {
#if !defined(_WIN32)
    if (m != NULL && m->ram_cow_base != NULL) {
        munmap(m->ram_cow_base, m->ram_cow_len);
    }
#endif
    if (m != NULL) {
        m->ram_cow_base = NULL;
        m->ram_cow_len = 0U;
    }
}

static bool ram_cow_detach_m(rv64_machine_t *m) {
    if (m == NULL || m->ram_cow_base == NULL) {
        return true;
    }
    uint8_t **copies = NULL;
    if (m->pages != NULL && m->page_count > 0U) {
        copies = (uint8_t **)calloc(m->page_count, sizeof(*copies));
        if (copies == NULL) {
            return false;
        }
        for (uint32_t i = 0; i < m->page_count; ++i) {
            uint8_t *page = __atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE);
            if (!ram_page_in_cow_m(m, page)) {
                continue;
            }
            uint8_t *copy = (uint8_t *)calloc(1U, RV_RAM_PAGE_SIZE);
            if (copy == NULL) {
                for (uint32_t j = 0; j < i; ++j) {
                    free(copies[j]);
                }
                free(copies);
                return false;
            }
            memcpy(copy, page, ram_page_length_m(m, i));
            copies[i] = copy;
        }
        for (uint32_t i = 0; i < m->page_count; ++i) {
            if (copies[i] != NULL) {
                __atomic_store_n(&m->pages[i], copies[i], __ATOMIC_RELEASE);
            }
        }
    }
    free(copies);
    ram_cow_release_m(m);
    return true;
}

static void ram_clear_m(rv64_machine_t *m) {
    if (m == NULL) {
        return;
    }
    if (m->pages != NULL) {
        for (uint32_t i = 0; i < m->page_count; i++) {
            uint8_t *page = __atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE);
            if (page != NULL) {
                if (!ram_page_in_cow_m(m, page)) {
                    free(page);
                }
                __atomic_store_n(&m->pages[i], NULL, __ATOMIC_RELEASE);
            }
        }
    }
    ram_cow_release_m(m);
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL) {
            tlb_flush(m->harts[h]);
            rv64_jit_flush(m->harts[h]);
        }
    }
    if (m->smc_code_page_4k != NULL && m->smc_code_page_4k_len > 0U) {
        memset(m->smc_code_page_4k, 0, m->smc_code_page_4k_len);
    }
}

static void ram_resize_m(rv64_machine_t *m, uint64_t new_size) {
    if (m == NULL || new_size > RV_MAX_NATIVE_RAM_BYTES || new_size == m->ram_size) {
        return;
    }
    if (!ram_cow_detach_m(m)) {
        return;
    }
    uint64_t old_size = m->ram_size;
    uint32_t old_count = m->page_count;
    uint32_t new_count = ram_page_count_for_size(new_size);

    /* Free pages beyond new_count if shrinking */
    if (new_count < old_count && m->pages != NULL) {
        for (uint32_t i = new_count; i < old_count; i++) {
            uint8_t *page = __atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE);
            if (page != NULL) {
                if (!ram_page_in_cow_m(m, page)) {
                    free(page);
                }
                __atomic_store_n(&m->pages[i], NULL, __ATOMIC_RELEASE);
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
        if (copy_count > 0U && m->pages != NULL) {
            memcpy(new_pages, m->pages, copy_count * sizeof(uint8_t *));
        }
    }

    uint32_t new_smc_len = smc_page_count_for_size(new_size);
    uint8_t *new_smc = (uint8_t *)calloc(new_smc_len, 1U);
    if (new_smc == NULL) {
        free(new_pages);
        return;
    }

    free(m->pages);
    m->pages = new_pages;
    m->page_count = new_count;
    m->ram_size = new_size;
    free(m->smc_code_page_4k);
    m->smc_code_page_4k = new_smc;
    m->smc_code_page_4k_len = new_smc_len;

    /* Zero trailing bytes in the last page if shrunk */
    if (new_size < old_size && new_size > 0ULL) {
        uint32_t last_idx = (uint32_t)((new_size - 1ULL) >> RV_RAM_PAGE_SHIFT);
        uint8_t *last_page = m->pages[last_idx];
        if (last_page != NULL) {
            uint32_t valid_len = ram_page_length_m(m, last_idx);
            if (valid_len < RV_RAM_PAGE_SIZE) {
                memset(last_page + valid_len, 0, RV_RAM_PAGE_SIZE - valid_len);
            }
        }
    }

    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL) {
            tlb_flush(m->harts[h]);
            rv64_jit_on_ram_resize(m->harts[h]);
        }
    }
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
#if RV_JIT_A64
    ctx->state_dirty = RV_STATE_DIRTY_FP | RV_STATE_DIRTY_VEC;
#endif
    csr_reset(ctx);
    ctx->pc = entry_pc;
    ctx->privilege = RV_PRIV_M;
    ctx->host_sbi_enabled = 0;
    ctx->res_valid = 0;
    if (ctx->softmmu_initialized && ctx->softmmu_w_active != NULL) {
        ctx->softmmu_w_fast = ctx->softmmu_w_active;
    }
    ctx->res_addr = 0ULL;
    ctx->lr_res_val = 0ULL;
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
    ctx->jit_in_run = 0U;
    ctx->jit_tier_va = 0ULL;
    ctx->softmmu_fault_pending = 0U;
    __atomic_store_n(&ctx->async_exit_flags, 0U, __ATOMIC_RELEASE);
    ctx->smc_inv_count = 0U;
    ctx->smc_flush_all = 0U;
    ctx->rfence_mask = 0U;
    ctx->rfence_va = 0ULL;
    ctx->rfence_size = 0ULL;
    ctx->rfence_req_seq = 0ULL;
    ctx->rfence_ack_seq = 0ULL;
    ctx->vram_w_seen_gen = 0U;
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
        /* Implement the full 16-bit ASID field so guests can avoid full
         * TLB flushes on address-space switches. */
        ctx->satp = ((uint64_t)mode << 60) | (value & (RV_PPN_MASK | RV_SATP_ASID_MASK));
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
            *out_val = rv64_mip_load_atomic(ctx) & ctx->mideleg;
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
            *out_val = (uint64_t)ctx->hart_id;
            return true;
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
            *out_val = rv64_mip_load_atomic(ctx);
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
        case RV_CSR_TIME: {
            if (!csr_check_counter_access(ctx, 1, csr, priv, trap_cause, trap_tval)) {
                return false;
            }
            uint64_t live_m = 0ULL;
            if (rv_read_machine_live_mtime(ctx->machine, &live_m)) {
                *out_val = (live_m > ctx->time_value) ? live_m : ctx->time_value;
            } else if (RV_UNLIKELY(ctx->mtime_live_wallclock != 0U)) {
                uint64_t now_ns = rv_host_monotonic_ns();
                uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
                uint64_t live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
                *out_val = (live > ctx->time_value) ? live : ctx->time_value;
            } else {
                *out_val = ctx->time_value;
            }
            return true;
        }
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
            rv64_mip_update_atomic(ctx, value & writable, writable & ~value);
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
        case RV_CSR_MIP: {
            uint64_t masked = value & RV_MIP_ALL_MASK;
            rv64_mip_update_atomic(ctx, masked, RV_MIP_ALL_MASK & ~masked);
            return true;
        }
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
    rv64_machine_t *m = ctx->machine;
    if (m->ram_size >= 4096ULL) {
        uint64_t ram_off = pa_page_base - m->ram_base;
        if (ram_off <= m->ram_size - 4096ULL) {
            uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
            uint8_t *backing = alloc_on_write
                ? ram_get_or_alloc_page_m(m, ctx, page_idx)
                : __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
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
        uint64_t pte = ram_read_u64_off(ctx, pte_addr - ctx->machine->ram_base);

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
        ent->ram_page_4k = (host_page != NULL) ? (uint32_t)((pa_base - ctx->machine->ram_base) >> 12) : 0U;
        ent->epoch = ctx->tlb_epoch;
        ent->flags = flags;
        ent->level = (uint8_t)level;
        ent->asid_gen = ctx->tlb_asid_gen[tlb_asid_index(satp)];
        if (RV_UNLIKELY(level > 0)) {
            uint32_t sa = tlb_asid_index(satp);
            ctx->tlb_super_asid_bits[sa >> 3] |= (uint8_t)(1U << (sa & 7U));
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
    if (RV_LIKELY(tlb_entry_current(ctx, ent, vpn, satp))) {
        if (RV_LIKELY(mmu_check_perms(ent->flags, acc, eff_priv, mstatus))) {
            uint64_t pa_base = ent->ppn << 12;
            uint8_t *hp = ent->host_page;
            if (hp == NULL) {
                hp = mmu_resolve_host_page(ctx, pa_base, acc == RV_ACC_STORE);
                if (hp != NULL) {
                    ent->host_page = hp;
                    ent->ram_page_4k = (uint32_t)((pa_base - ctx->machine->ram_base) >> 12);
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
        uint8_t lvl = tlb_entry_current(ctx, &ctx->tlb[idx], vpn, ctx->satp)
                          ? ctx->tlb[idx].level : 0U;
        if (RV_UNLIKELY(lvl > 0U)) {
            rv64_jit_record_superpage(ctx, vpn, lvl);
        }
    }
    return true;
}

/* Bounded 2 MiB superpage fast refill: when an S-mode level-1 leaf is walked,
 * install all 16 4 KiB SoftMMU entries backed by the active 64 KiB host RAM
 * slot. This avoids 15 subsequent Sv39 walks/C refills per sequential slot
 * without touching the 512-entry superpage prefill that thrashes the 4K table.
 * Write prefill is single-hart and marks executable pages SLOW_BIT. */
static void softmmu_sp_prefill_r(rv64_cpu_t *ctx, uint64_t va, uint64_t va_page,
                                 uint64_t pa_page, uint32_t c, int bank, intptr_t addend) {
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    rv64_machine_t *m = ctx->machine;
    if (RV_UNLIKELY(m == NULL || m->ram_size < (1ULL << 16) ||
                    (m->ram_base & 0xFFFFULL) != 0ULL || pa_page < m->ram_base ||
                    pa_page - m->ram_base >= m->ram_size ||
                    ctx->privilege != RV_PRIV_S)) {
        return;
    }
    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    if (satp_mode != RV_SATP_MODE_SV39) {
        return;
    }
    uint64_t vpn = va >> 12;
    rv64_tlb_entry_t *ent = &ctx->tlb[vpn & RV_TLB_MASK];
    if (!tlb_entry_current(ctx, ent, vpn, ctx->satp) || ent->level != 1U) {
        return;
    }
    uint64_t ram_off = pa_page - m->ram_base;
    if (ram_off > m->ram_size || m->ram_size - ram_off < (1ULL << 16)) {
        return;
    }
    uint32_t slot_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
    if (slot_idx >= m->page_count) {
        return;
    }
    uint8_t *backing = __atomic_load_n(&m->pages[slot_idx], __ATOMIC_ACQUIRE);
    if (backing == NULL) {
        return;
    }
    uint64_t va_slot = va_page & ~0xFFFFULL;
    if ((intptr_t)((uintptr_t)backing - (uintptr_t)va_slot) != addend) {
        return;
    }
    uint64_t pa_slot = pa_page - (va_page - va_slot);
    uint64_t dirty = sc->r_dirty[bank];
    for (uint32_t i = 0U; i < 16U; i++) {
        uint64_t vs = va_slot + ((uint64_t)i << 12);
        uint64_t ps = pa_slot + ((uint64_t)i << 12);
        uint32_t idx_i = (uint32_t)((vs >> 12) & RV_SOFTMMU_MASK);
        sc->r_pa[bank][idx_i] = ps;
        sc->r[bank][idx_i].addend = addend;
        __atomic_store_n(&sc->r[bank][idx_i].tag, vs, __ATOMIC_RELEASE);
        dirty |= 1ULL << (idx_i >> 6);
    }
    __atomic_store_n(&sc->r_dirty[bank], dirty, __ATOMIC_RELEASE);
}

static void softmmu_sp_prefill_w(rv64_cpu_t *ctx, uint64_t va, uint64_t va_page,
                                 uint64_t pa_page, uint32_t c, int bank, intptr_t addend) {
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    rv64_machine_t *m = ctx->machine;
    if (RV_UNLIKELY(m == NULL || m->num_harts > 1U || ctx->res_valid != 0 ||
                    m->ram_size < (1ULL << 16) || (m->ram_base & 0xFFFFULL) != 0ULL ||
                    pa_page < m->ram_base || pa_page - m->ram_base >= m->ram_size ||
                    ctx->privilege != RV_PRIV_S)) {
        return;
    }
    uint32_t satp_mode = (uint32_t)((ctx->satp >> 60) & 0xFULL);
    if (satp_mode != RV_SATP_MODE_SV39) {
        return;
    }
    uint64_t vpn = va >> 12;
    rv64_tlb_entry_t *ent = &ctx->tlb[vpn & RV_TLB_MASK];
    if (!tlb_entry_current(ctx, ent, vpn, ctx->satp) || ent->level != 1U) {
        return;
    }
    uint64_t ram_off = pa_page - m->ram_base;
    if (ram_off > m->ram_size || m->ram_size - ram_off < (1ULL << 16)) {
        return;
    }
    uint32_t slot_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
    if (slot_idx >= m->page_count) {
        return;
    }
    uint8_t *backing = __atomic_load_n(&m->pages[slot_idx], __ATOMIC_ACQUIRE);
    if (backing == NULL) {
        return;
    }
    uint64_t va_slot = va_page & ~0xFFFFULL;
    if ((intptr_t)((uintptr_t)backing - (uintptr_t)va_slot) != addend) {
        return;
    }
    uint64_t pa_slot = pa_page - (va_page - va_slot);
    uint8_t *smc = m->smc_code_page_4k;
    uint32_t smc_len = m->smc_code_page_4k_len;
    uint64_t dirty = sc->w_dirty[bank];
    for (uint32_t i = 0U; i < 16U; i++) {
        uint64_t vs = va_slot + ((uint64_t)i << 12);
        uint64_t ps = pa_slot + ((uint64_t)i << 12);
        uint32_t idx_i = (uint32_t)((vs >> 12) & RV_SOFTMMU_MASK);
        uint32_t pa4k = (uint32_t)((ps - m->ram_base) >> 12);
        bool code = (smc != NULL && pa4k < smc_len &&
                     __atomic_load_n(&smc[pa4k], __ATOMIC_ACQUIRE) != 0U);
        sc->w_pa[bank][idx_i] = ps;
        sc->w[bank][idx_i].addend = code ? 0 : addend;
        __atomic_store_n(&sc->w[bank][idx_i].tag,
                         code ? (vs | RV_SOFTMMU_SLOW_BIT) : vs, __ATOMIC_RELEASE);
        dirty |= 1ULL << (idx_i >> 6);
    }
    __atomic_store_n(&sc->w_dirty[bank], dirty, __ATOMIC_RELEASE);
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

    uint32_t c = ctx->softmmu_ctx_cur;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    int bank = softmmu_bank_index(ctx);
    uint32_t idx = (uint32_t)((va_page >> 12) & RV_SOFTMMU_MASK);
    uint64_t pa_page = va_page;
    uint8_t *hp = NULL;

    rv64_machine_t *m = ctx->machine;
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
            /* Single-hart: map unallocated sparse page to zero page.
             * Multi-hart SMP: allocate real backing page via lock-free CAS to guarantee release/acquire coherence! */
            if (m->ram_size >= 4096ULL &&
                (pa_page - m->ram_base) <= m->ram_size - 4096ULL) {
                uint64_t ram_off = pa_page - m->ram_base;
                uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
                uint8_t *backing = (m->num_harts > 1U)
                    ? ram_get_or_alloc_page_m(m, ctx, page_idx)
                    : __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
                if (backing != NULL) {
                    hp = backing + (ram_off & 0xF000ULL);
                } else {
                    hp = (uint8_t *)(uintptr_t)k_zero_page_4k;
                    sc->r_has_zero[bank] = 1U;
                }
            } else {
                uint64_t vram_off = 0ULL;
                if (vram_resolve_offset(ctx, pa_page, 4096ULL, &vram_off)) {
                    hp = ((uint8_t *)m->vram_pixels) + vram_off;
                } else {
                    const uint8_t *pf_hp = pflash_resolve_read_page(ctx, pa_page);
                    if (pf_hp != NULL) {
                        hp = (uint8_t *)(uintptr_t)pf_hp;
                    } else {
                        return NULL;
                    }
                }
            }
        }
    } else {
        if (RV_LIKELY(m->ram_size >= 4096ULL &&
                      (pa_page - m->ram_base) <= m->ram_size - 4096ULL)) {
            uint64_t ram_off = pa_page - m->ram_base;
            uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
            uint8_t *backing = (m->num_harts > 1U)
                ? ram_get_or_alloc_page_m(m, ctx, page_idx)
                : __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
            if (RV_LIKELY(backing != NULL)) {
                hp = backing + (ram_off & 0xF000ULL);
            } else {
                hp = (uint8_t *)(uintptr_t)k_zero_page_4k;
                sc->r_has_zero[bank] = 1U;
            }
        } else {
            uint64_t vram_off = 0ULL;
            if (vram_resolve_offset(ctx, pa_page, 4096ULL, &vram_off)) {
                hp = ((uint8_t *)m->vram_pixels) + vram_off;
            } else {
                const uint8_t *pf_hp = pflash_resolve_read_page(ctx, pa_page);
                if (pf_hp != NULL) {
                    hp = (uint8_t *)(uintptr_t)pf_hp;
                } else {
                    return NULL;
                }
            }
        }
    }

    intptr_t addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    sc->r_pa[bank][idx] = pa_page;
    sc->r[bank][idx].addend = addend;
    __atomic_store_n(&sc->r[bank][idx].tag, va_page, __ATOMIC_RELEASE);
    __atomic_store_n(&sc->r_dirty[bank], sc->r_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);
    if (RV_UNLIKELY(ctx->privilege == RV_PRIV_S)) {
        softmmu_sp_prefill_r(ctx, va, va_page, pa_page, c, bank, addend);
    }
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
    if (RV_UNLIKELY(!is_sc &&
                   (ctx->res_valid != 0 ||
                    (ctx->machine != NULL && ctx->machine->num_harts > 1U &&
                     __atomic_load_n(&ctx->machine->smp_res_mask, __ATOMIC_ACQUIRE) != 0U)))) {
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

    uint32_t c = ctx->softmmu_ctx_cur;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[c];
    int bank = softmmu_bank_index(ctx);
    uint32_t idx = (uint32_t)((va_page >> 12) & RV_SOFTMMU_MASK);
    uint64_t pa_page = va_page;
    uint8_t *hp = NULL;
    bool mapped_vram = false;

    rv64_machine_t *m = ctx->machine;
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
        pa_page = pa & ~0xFFFULL;
        if (RV_UNLIKELY(hp == NULL)) {
            uint64_t vram_off = 0ULL;
            if (!is_sc && vram_resolve_offset(ctx, pa_page, 4096ULL, &vram_off) && (vram_off & 0xFFFULL) == 0ULL) {
                uint32_t vpage = (uint32_t)(vram_off >> 12);
                if (RV_LIKELY(vpage < RV_VRAM_MAX_PAGES)) {
                    uint32_t pw = vpage >> 6;
                    uint64_t pbit = 1ULL << (vpage & 63U);
                    if ((__atomic_load_n(&m->vram_dirty_pages[pw], __ATOMIC_RELAXED) & pbit) == 0ULL) {
                        uint64_t prev = __atomic_fetch_or(&m->vram_dirty_pages[pw], pbit, __ATOMIC_SEQ_CST);
                        if ((prev & pbit) == 0ULL) {
                            __atomic_fetch_add(&m->vram_dirty_page_count, 1U, __ATOMIC_RELAXED);
                        }
                    }
                    vram_mark_page_dirty_tiles_m(m, vpage);
                    hp = ((uint8_t *)m->vram_pixels) + vram_off;
                    mapped_vram = true;
                }
            }
            if (hp == NULL) {
                return NULL;
            }
        } else {
            uint32_t p4k = (uint32_t)((pa_page - m->ram_base) >> 12);
            if (RV_UNLIKELY(m->smc_code_page_4k != NULL && p4k < m->smc_code_page_4k_len &&
                            __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_ACQUIRE) != 0U)) {
                sc->w_pa[bank][idx] = pa_page;
                __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);
                return NULL;
            }
        }
    } else {
        if (RV_LIKELY(m->ram_size >= 4096ULL &&
                      (pa_page - m->ram_base) <= m->ram_size - 4096ULL)) {
            uint64_t ram_off = pa_page - m->ram_base;
            uint32_t p4k = (uint32_t)(ram_off >> 12);
            if (RV_UNLIKELY(m->smc_code_page_4k != NULL && p4k < m->smc_code_page_4k_len &&
                            __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_ACQUIRE) != 0U)) {
                sc->w_pa[bank][idx] = pa_page;
                __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_RELEASE);
                __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_RELEASE);
                return NULL;
            }
            uint8_t *backing = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT));
            if (RV_UNLIKELY(backing == NULL)) {
                return NULL;
            }
            hp = backing + (ram_off & 0xF000ULL);
        } else {
            uint64_t vram_off = 0ULL;
            if (!is_sc && vram_resolve_offset(ctx, pa_page, 4096ULL, &vram_off) && (vram_off & 0xFFFULL) == 0ULL) {
                uint32_t vpage = (uint32_t)(vram_off >> 12);
                if (RV_LIKELY(vpage < RV_VRAM_MAX_PAGES)) {
                    uint32_t pw = vpage >> 6;
                    uint64_t pbit = 1ULL << (vpage & 63U);
                    if ((__atomic_load_n(&m->vram_dirty_pages[pw], __ATOMIC_RELAXED) & pbit) == 0ULL) {
                        uint64_t prev = __atomic_fetch_or(&m->vram_dirty_pages[pw], pbit, __ATOMIC_SEQ_CST);
                        if ((prev & pbit) == 0ULL) {
                            __atomic_fetch_add(&m->vram_dirty_page_count, 1U, __ATOMIC_RELAXED);
                        }
                    }
                    vram_mark_page_dirty_tiles_m(m, vpage);
                    hp = ((uint8_t *)m->vram_pixels) + vram_off;
                    mapped_vram = true;
                }
            }
            if (hp == NULL) {
                return NULL;
            }
        }
    }

    if (mapped_vram) {
        /* Set vram_softmmu_mapped_w BEFORE installing softmmu_w with SEQ_CST so concurrent
         * nativeDrainVramDirtyTiles cannot miss a freshly-mapped VRAM write entry! */
        ctx->vram_w_seen_gen = __atomic_load_n(&m->vram_w_flush_gen, __ATOMIC_ACQUIRE);
        __atomic_store_n(&m->vram_softmmu_mapped_w, 1U, __ATOMIC_SEQ_CST);
    }
    intptr_t addend = (intptr_t)((uintptr_t)hp - (uintptr_t)va_page);
    sc->w_pa[bank][idx] = pa_page;
    sc->w[bank][idx].addend = addend;
    __atomic_store_n(&sc->w[bank][idx].tag, va_page, __ATOMIC_SEQ_CST);
    __atomic_store_n(&sc->w_dirty[bank], sc->w_dirty[bank] | (1ULL << (idx >> 6)), __ATOMIC_SEQ_CST);
    /* Dekker re-check for SMP cross-hart SMC: if another hart just marked this RAM page as code
     * while we were installing softmmu_w, immediately mark SLOW_BIT so we never bypass SMC! */
    if (!mapped_vram && m->num_harts > 1U && m->smc_code_page_4k != NULL &&
        m->ram_size >= 4096ULL && (pa_page - m->ram_base) <= m->ram_size - 4096ULL) {
        uint32_t p4k_chk = (uint32_t)((pa_page - m->ram_base) >> 12);
        if (p4k_chk < m->smc_code_page_4k_len &&
            __atomic_load_n(&m->smc_code_page_4k[p4k_chk], __ATOMIC_SEQ_CST) != 0U) {
            __atomic_store_n(&sc->w[bank][idx].tag, va_page | RV_SOFTMMU_SLOW_BIT, __ATOMIC_SEQ_CST);
            return NULL;
        }
    }
    if (RV_UNLIKELY(ctx->privilege == RV_PRIV_S)) {
        if (!is_sc) {
            softmmu_sp_prefill_w(ctx, va, va_page, pa_page, c, bank, addend);
        }
    }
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

RV_INLINE void smp_res_lock(rv64_machine_t *m) {
    while (__atomic_exchange_n(&m->smp_res_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {
        /* short critical section: spin */
    }
}
RV_INLINE void smp_res_unlock(rv64_machine_t *m) {
    __atomic_store_n(&m->smp_res_lock, 0U, __ATOMIC_RELEASE);
}
static void smp_res_refresh_fast_views(rv64_machine_t *m) {
    uint32_t mask = __atomic_load_n(&m->smp_res_mask, __ATOMIC_ACQUIRE);
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        rv64_cpu_t *hc = m->harts[h];
        if (hc == NULL || !hc->softmmu_initialized || hc->softmmu_empty == NULL) {
            continue;
        }
        rv64_softmmu_entry_t *fast = (mask != 0U)
            ? (rv64_softmmu_entry_t *)hc->softmmu_empty
            : hc->softmmu_w_active;
        __atomic_store_n(&hc->softmmu_w_fast, fast, __ATOMIC_RELEASE);
    }
}

RV_INLINE void set_reservation_valid(rv64_cpu_t *ctx, int valid) {
    bool compute_fast = (ctx->softmmu_initialized && ctx->softmmu_w_active != NULL);
    if (ctx->machine != NULL && ctx->machine->num_harts > 1U) {
        rv64_machine_t *m = ctx->machine;
        uint32_t bit = 1U << (ctx->hart_id & 31U);
        smp_res_lock(m);
        ctx->res_valid = valid ? 1 : 0;
        uint32_t old_mask = __atomic_load_n(&m->smp_res_mask, __ATOMIC_RELAXED);
        uint32_t new_mask = valid ? (old_mask | bit) : (old_mask & ~bit);
        __atomic_store_n(&m->smp_res_mask, new_mask, __ATOMIC_RELEASE);
        smp_res_refresh_fast_views(m);
        smp_res_unlock(m);
        return;
    }
    ctx->res_valid = valid ? 1 : 0;
    if (compute_fast) {
        ctx->softmmu_w_fast = valid ? (rv64_softmmu_entry_t *)ctx->softmmu_empty
                                    : ctx->softmmu_w_active;
    }
}

RV_INLINE void invalidate_reservation(rv64_cpu_t *ctx, uint64_t phys_addr, uint64_t width) {
    if (RV_UNLIKELY(width == 0ULL)) {
        return;
    }
    uint64_t first_granule = phys_addr & ~7ULL;
    uint64_t last_granule = (phys_addr + width - 1ULL) & ~7ULL;
    if (ctx->machine != NULL && ctx->machine->num_harts > 1U) {
        rv64_machine_t *m = ctx->machine;
        smp_res_lock(m);
        uint32_t mask = __atomic_load_n(&m->smp_res_mask, __ATOMIC_RELAXED);
        bool changed = false;
        for (uint32_t h = 0U; h < m->num_harts; h++) {
            rv64_cpu_t *hc = m->harts[h];
            if (hc == NULL || hc->res_valid == 0) {
                continue;
            }
            uint64_t res_granule = hc->res_addr & ~7ULL;
            if (res_granule == first_granule || res_granule == last_granule) {
                hc->res_valid = 0;
                mask &= ~(1U << (h & 31U));
                changed = true;
            }
        }
        if (changed) {
            __atomic_store_n(&m->smp_res_mask, mask, __ATOMIC_RELEASE);
            smp_res_refresh_fast_views(m);
        }
        smp_res_unlock(m);
        return;
    }
    if (RV_UNLIKELY(ctx->res_valid != 0)) {
        uint64_t res_granule = ctx->res_addr & ~7ULL;
        if (res_granule == first_granule || res_granule == last_granule) {
            set_reservation_valid(ctx, 0);
        }
    }
}

/* ============================================================================
 * Trap & Interrupt Delivery (Exact RiscVCpu.java Parity)
 * ========================================================================== */

static int handle_trap(rv64_cpu_t *ctx, uint64_t cause, uint64_t tval) {
    set_reservation_valid(ctx, 0);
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
    uint64_t pending = rv64_mip_load_atomic(ctx) & ctx->mie;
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
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_FP;
#endif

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
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_FP;
#endif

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
RV_INLINE bool fast_uart_tx_append(rv64_machine_t *m, uint8_t ch) {
    if (RV_UNLIKELY(m == NULL || m->fast_uart_tx_ring == NULL)) {
        return false;
    }
    while (__atomic_exchange_n(&m->fast_uart_tx_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    uint32_t cap = m->fast_uart_tx_cap;
    uint32_t count = __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_RELAXED);
    uint32_t tail = m->fast_uart_tx_tail;
    if (RV_UNLIKELY(count >= cap)) {
        m->fast_uart_tx_head = (m->fast_uart_tx_head + 1U) % cap;
        count--;
    }
    m->fast_uart_tx_ring[tail] = ch;
    tail++;
    if (tail >= cap) tail = 0U;
    m->fast_uart_tx_tail = tail;
    __atomic_store_n(&m->fast_uart_tx_count, count + 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
    return true;
}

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
            rv64_machine_t *m = ctx->machine;
            bool all_ram = true;
            bool all_vram = (m->vram_pixels != NULL);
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
                    raw |= ((uint64_t)ram_read_u8_off(ctx, pas[i] - m->ram_base)) << (i * 8);
                }
                *out_val = raw;
                return STEP_OK;
            }
            if (all_vram) {
                uint64_t raw = 0ULL;
                for (int i = 0; i < width; i++) {
                    uint64_t voff = 0ULL;
                    (void)vram_resolve_offset(ctx, pas[i], 1ULL, &voff);
                    raw |= vram_read(ctx, voff, 1) << (i * 8);
                }
                *out_val = raw;
                return STEP_OK;
            }
            if (all_fast) {
                uint64_t raw = 0ULL;
                for (int i = 0; i < width; i++) {
                    uint8_t b;
                    uint64_t voff = 0ULL;
                    if (ram_in_bounds(ctx, pas[i], 1ULL)) {
                        b = ram_read_u8_off(ctx, pas[i] - m->ram_base);
                    } else if (vram_resolve_offset(ctx, pas[i], 1ULL, &voff)) {
                        b = (uint8_t)vram_read(ctx, voff, 1);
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
        uint64_t off = pa - ctx->machine->ram_base;
        switch (width) {
            case 1: *out_val = ram_read_u8_off(ctx, off); break;
            case 2: *out_val = ram_read_u16_off(ctx, off); break;
            case 4: *out_val = ram_read_u32_off(ctx, off); break;
            default: *out_val = ram_read_u64_off(ctx, off); break;
        }
        return STEP_OK;
    }

    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)width, &voff)) {
            *out_val = vram_read(ctx, voff, width);
            return STEP_OK;
        }
    }

    {
        uint64_t pf_val = 0ULL;
        if (pflash_read_phys(ctx, pa, width, &pf_val)) {
            *out_val = pf_val;
            return STEP_OK;
        }
    }

mmio_handoff:
    {
        rv64_machine_t *fam = ctx->machine;
        uint64_t fbase = (fam != NULL) ? __atomic_load_n(&fam->fast_uart_base, __ATOMIC_ACQUIRE) : 0ULL;
        if (RV_UNLIKELY(fbase != 0ULL) &&
            pa == fbase + 5ULL && width <= 4 && !is_fp &&
            __atomic_load_n(&fam->fast_uart_rx_pending, __ATOMIC_ACQUIRE) == 0U) {
            *out_val = 0x60ULL; /* LSR_THRE | LSR_TEMT */
            return STEP_OK;
        }
    }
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
                rv64_jit_smc_write_range(ctx, pa - ctx->machine->ram_base, (uint32_t)width);
                return STEP_OK;
            }
        } else {
            /* Translate all byte addresses first so second-page fault leaves memory unmodified */
            uint64_t pas[8];
            rv64_machine_t *m = ctx->machine;
            bool all_ram = true;
            bool all_vram = (m->vram_pixels != NULL);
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
                    ram_write_u8_off(ctx, pas[i] - m->ram_base,
                                     (uint8_t)((val >> (i * 8)) & 0xFFULL));
                }
                return STEP_OK;
            }
            if (all_vram) {
                for (int i = 0; i < width; i++) {
                    uint64_t voff = 0ULL;
                    (void)vram_resolve_offset(ctx, pas[i], 1ULL, &voff);
                    invalidate_reservation(ctx, pas[i], 1ULL);
                    vram_write(ctx, voff, 1, (val >> (i * 8)) & 0xFFULL);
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
        uint64_t off = pa - ctx->machine->ram_base;
        switch (width) {
            case 1: ram_write_u8_off(ctx, off, (uint8_t)val); break;
            case 2: ram_write_u16_off(ctx, off, (uint16_t)val); break;
            case 4: ram_write_u32_off(ctx, off, (uint32_t)val); break;
            default: ram_write_u64_off(ctx, off, val); break;
        }
        return STEP_OK;
    }

    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)width, &voff)) {
            invalidate_reservation(ctx, pa, (uint64_t)width);
            vram_write(ctx, voff, width, val);
            return STEP_OK;
        }
    }

mmio_handoff:
    {
        rv64_machine_t *fam = ctx->machine;
        uint64_t fbase = (fam != NULL) ? __atomic_load_n(&fam->fast_uart_base, __ATOMIC_ACQUIRE) : 0ULL;
        if (RV_UNLIKELY(fbase != 0ULL) &&
            pa == fbase &&
            __atomic_load_n(&fam->fast_uart_tx_enabled, __ATOMIC_ACQUIRE) != 0U) {
            invalidate_reservation(ctx, pa, (uint64_t)width);
            if (RV_LIKELY(fast_uart_tx_append(fam, (uint8_t)val))) {
                return STEP_OK;
            }
        }
    }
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

    rv64_machine_t *m = ctx->machine;
    bool smp = (ctx->num_harts > 1U);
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
            uint64_t off = pa - m->ram_base;
            uint32_t val;
            if (smp) {
                uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                if (RV_UNLIKELY(page == NULL)) {
                    *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
                    *trap_tval = pa;
                    return false;
                }
                uint32_t *ptr = (uint32_t *)(page + (off & RV_RAM_PAGE_MASK));
                val = __atomic_load_n(ptr, __ATOMIC_SEQ_CST);
            } else {
                val = ram_read_u32_off(ctx, off);
            }
            set_reservation_valid(ctx, 1);
            ctx->res_addr = pa;
            ctx->lr_res_val = (uint64_t)val;
            if (rd != 0U) ctx->regs[rd] = sext32_to_64(val);
            return true;
        }
        if (is_sc) { /* SC.W */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
            set_reservation_valid(ctx, 0);
            if (ok) {
                if (!ram_in_bounds(ctx, pa, 4ULL)) {
                    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                    *trap_tval = pa;
                    return false;
                }
                uint64_t off = pa - m->ram_base;
                if (smp) {
                    uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                    if (RV_UNLIKELY(page == NULL)) {
                        *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                        *trap_tval = pa;
                        return false;
                    }
                    uint32_t *ptr = (uint32_t *)(page + (off & RV_RAM_PAGE_MASK));
                    uint32_t expected = (uint32_t)ctx->lr_res_val;
                    uint32_t desired = (uint32_t)ctx->regs[rs2];
                    bool cas_ok = __atomic_compare_exchange_n(ptr, &expected, desired, false,
                                                              __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    if (cas_ok) {
                        rv64_jit_smc_write_range(ctx, off, 4U);
                    }
                    if (rd != 0U) ctx->regs[rd] = cas_ok ? 0ULL : 1ULL;
                } else {
                    ram_write_u32_off(ctx, off, (uint32_t)ctx->regs[rs2]);
                    if (rd != 0U) ctx->regs[rd] = 0ULL;
                }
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
        uint64_t off = pa - m->ram_base;
        uint32_t src_u = (uint32_t)ctx->regs[rs2];
        uint32_t old_u;
        if (smp) {
            uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
            if (RV_UNLIKELY(page == NULL)) {
                *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                *trap_tval = pa;
                return false;
            }
            uint32_t *ptr = (uint32_t *)(page + (off & RV_RAM_PAGE_MASK));
            switch (f5) {
                case 0x01: old_u = __atomic_exchange_n(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x00: old_u = __atomic_fetch_add(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x04: old_u = __atomic_fetch_xor(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x0C: old_u = __atomic_fetch_and(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x08: old_u = __atomic_fetch_or(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x10:
                case 0x14:
                case 0x18:
                case 0x1C: {
                    old_u = __atomic_load_n(ptr, __ATOMIC_RELAXED);
                    for (;;) {
                        uint32_t new_u;
                        if (f5 == 0x10U)      new_u = ((int32_t)old_u < (int32_t)src_u) ? old_u : src_u;
                        else if (f5 == 0x14U) new_u = ((int32_t)old_u > (int32_t)src_u) ? old_u : src_u;
                        else if (f5 == 0x18U) new_u = (old_u < src_u) ? old_u : src_u;
                        else                  new_u = (old_u > src_u) ? old_u : src_u;
                        if (__atomic_compare_exchange_n(ptr, &old_u, new_u, true,
                                                        __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
                            break;
                        }
                    }
                    break;
                }
                default: goto illegal;
            }
            invalidate_reservation(ctx, pa, 4ULL);
            rv64_jit_smc_write_range(ctx, off, 4U);
        } else {
            old_u = ram_read_u32_off(ctx, off);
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
        }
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
            uint64_t off = pa - m->ram_base;
            uint64_t val;
            if (smp) {
                uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                if (RV_UNLIKELY(page == NULL)) {
                    *trap_cause = RV_CAUSE_LOAD_ACCESS_FAULT;
                    *trap_tval = pa;
                    return false;
                }
                uint64_t *ptr = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
                val = __atomic_load_n(ptr, __ATOMIC_SEQ_CST);
            } else {
                val = ram_read_u64_off(ctx, off);
            }
            set_reservation_valid(ctx, 1);
            ctx->res_addr = pa;
            ctx->lr_res_val = val;
            if (rd != 0U) ctx->regs[rd] = val;
            return true;
        }
        if (is_sc) { /* SC.D */
            uint64_t pa = addr;
            if (xlate && !mmu_translate(ctx, addr, RV_ACC_STORE, &pa, NULL, trap_cause, trap_tval)) {
                return false;
            }
            bool ok = (ctx->res_valid != 0) && (ctx->res_addr == pa);
            set_reservation_valid(ctx, 0);
            if (ok) {
                if (!ram_in_bounds(ctx, pa, 8ULL)) {
                    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                    *trap_tval = pa;
                    return false;
                }
                uint64_t off = pa - m->ram_base;
                if (smp) {
                    uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
                    if (RV_UNLIKELY(page == NULL)) {
                        *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                        *trap_tval = pa;
                        return false;
                    }
                    uint64_t *ptr = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
                    uint64_t expected = ctx->lr_res_val;
                    uint64_t desired = ctx->regs[rs2];
                    bool cas_ok = __atomic_compare_exchange_n(ptr, &expected, desired, false,
                                                              __ATOMIC_SEQ_CST, __ATOMIC_RELAXED);
                    if (cas_ok) {
                        rv64_jit_smc_write_range(ctx, off, 8U);
                    }
                    if (rd != 0U) ctx->regs[rd] = cas_ok ? 0ULL : 1ULL;
                } else {
                    ram_write_u64_off(ctx, off, ctx->regs[rs2]);
                    if (rd != 0U) ctx->regs[rd] = 0ULL;
                }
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
        uint64_t off = pa - m->ram_base;
        uint64_t src_u = ctx->regs[rs2];
        uint64_t old_u;
        if (smp) {
            uint8_t *page = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
            if (RV_UNLIKELY(page == NULL)) {
                *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
                *trap_tval = pa;
                return false;
            }
            uint64_t *ptr = (uint64_t *)(page + (off & RV_RAM_PAGE_MASK));
            switch (f5) {
                case 0x01: old_u = __atomic_exchange_n(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x00: old_u = __atomic_fetch_add(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x04: old_u = __atomic_fetch_xor(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x0C: old_u = __atomic_fetch_and(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x08: old_u = __atomic_fetch_or(ptr, src_u, __ATOMIC_SEQ_CST); break;
                case 0x10:
                case 0x14:
                case 0x18:
                case 0x1C: {
                    old_u = __atomic_load_n(ptr, __ATOMIC_RELAXED);
                    for (;;) {
                        uint64_t new_u;
                        if (f5 == 0x10U)      new_u = ((int64_t)old_u < (int64_t)src_u) ? old_u : src_u;
                        else if (f5 == 0x14U) new_u = ((int64_t)old_u > (int64_t)src_u) ? old_u : src_u;
                        else if (f5 == 0x18U) new_u = (old_u < src_u) ? old_u : src_u;
                        else                  new_u = (old_u > src_u) ? old_u : src_u;
                        if (__atomic_compare_exchange_n(ptr, &old_u, new_u, true,
                                                        __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
                            break;
                        }
                    }
                    break;
                }
                default: goto illegal;
            }
            invalidate_reservation(ctx, pa, 8ULL);
            rv64_jit_smc_write_range(ctx, off, 8U);
        } else {
            old_u = ram_read_u64_off(ctx, off);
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
        }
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
                uint64_t voff = 0ULL;
                if (ram_in_bounds(ctx, pas[i], 1ULL)) {
                    b = ram_read_u8_off(ctx, pas[i] - ctx->machine->ram_base);
                } else if (vram_resolve_offset(ctx, pas[i], 1ULL, &voff)) {
                    b = (uint8_t)vram_read(ctx, voff, 1);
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
        uint64_t off = pa - ctx->machine->ram_base;
        if (width == 1U)      *out_val = ram_read_u8_off(ctx, off);
        else if (width == 2U) *out_val = ram_read_u16_off(ctx, off);
        else if (width == 4U) *out_val = ram_read_u32_off(ctx, off);
        else                  *out_val = ram_read_u64_off(ctx, off);
        return true;
    }
    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)width, &voff)) {
            *out_val = vram_read(ctx, voff, (int)width);
            return true;
        }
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
                rv64_jit_smc_write_range(ctx, pa - ctx->machine->ram_base, width);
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
                    ram_write_u8_off(ctx, pas[i] - ctx->machine->ram_base, b);
                } else {
                    uint64_t voff = 0ULL;
                    (void)vram_resolve_offset(ctx, pas[i], 1ULL, &voff);
                    vram_write(ctx, voff, 1, (uint64_t)b);
                }
            }
            return true;
        }
    }

    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)width))) {
        invalidate_reservation(ctx, pa, (uint64_t)width);
        uint64_t off = pa - ctx->machine->ram_base;
        if (width == 1U)      ram_write_u8_off(ctx, off, (uint8_t)val);
        else if (width == 2U) ram_write_u16_off(ctx, off, (uint16_t)val);
        else if (width == 4U) ram_write_u32_off(ctx, off, (uint32_t)val);
        else                  ram_write_u64_off(ctx, off, val);
        return true;
    }
    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)width, &voff)) {
            invalidate_reservation(ctx, pa, (uint64_t)width);
            vram_write(ctx, voff, (int)width, val);
            return true;
        }
    }
    *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
    *trap_tval = pa;
    return false;
}

static bool vec_try_bulk_read(rv64_cpu_t *ctx, uint64_t va, uint32_t total_bytes, uint8_t *dst) {
    if (total_bytes == 0U) {
        return true;
    }
    uint32_t page_off = (uint32_t)(va & 0xFFFULL);
    if (RV_UNLIKELY(page_off + total_bytes > 4096U)) {
        return false;
    }
    uint64_t pa = va;
    uint8_t *hp = NULL;
    if (needs_data_translation(ctx)) {
        uint64_t dtc = 0ULL;
        uint64_t dtv = 0ULL;
        if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &dtc, &dtv))) {
            return false;
        }
        if (RV_LIKELY(hp != NULL)) {
            memcpy(dst, hp + page_off, total_bytes);
            return true;
        }
    }
    rv64_machine_t *m = ctx->machine;
    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)total_bytes))) {
        uint64_t ram_off = pa - m->ram_base;
        if (RV_LIKELY((ram_off & RV_RAM_PAGE_MASK) + (uint64_t)total_bytes <= RV_RAM_PAGE_SIZE)) {
            const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
            if (RV_LIKELY(page != NULL)) {
                memcpy(dst, page + (ram_off & RV_RAM_PAGE_MASK), total_bytes);
            } else {
                memset(dst, 0, total_bytes);
            }
            return true;
        }
    }
    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)total_bytes, &voff)) {
            memcpy(dst, ((const uint8_t *)m->vram_pixels) + voff, total_bytes);
            return true;
        }
    }
    {
        const uint8_t *pf_pg = pflash_resolve_read_page(ctx, pa & ~0xFFFULL);
        if (pf_pg != NULL) {
            memcpy(dst, pf_pg + (pa & 0xFFFULL), total_bytes);
            return true;
        }
    }
    return false;
}

static bool vec_try_bulk_write(rv64_cpu_t *ctx, uint64_t va, uint32_t total_bytes, const uint8_t *src) {
    if (total_bytes == 0U) {
        return true;
    }
    uint32_t page_off = (uint32_t)(va & 0xFFFULL);
    if (RV_UNLIKELY(page_off + total_bytes > 4096U)) {
        return false;
    }
    uint64_t pa = va;
    uint8_t *hp = NULL;
    rv64_machine_t *m = ctx->machine;
    if (needs_data_translation(ctx)) {
        uint64_t dtc = 0ULL;
        uint64_t dtv = 0ULL;
        if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, &dtc, &dtv))) {
            return false;
        }
        if (RV_LIKELY(hp != NULL)) {
            invalidate_reservation(ctx, pa, (uint64_t)total_bytes);
            memcpy(hp + page_off, src, total_bytes);
            rv64_jit_smc_write_range(ctx, pa - m->ram_base, total_bytes);
            return true;
        }
    }
    if (RV_LIKELY(ram_in_bounds(ctx, pa, (uint64_t)total_bytes))) {
        uint64_t ram_off = pa - m->ram_base;
        if (RV_LIKELY((ram_off & RV_RAM_PAGE_MASK) + (uint64_t)total_bytes <= RV_RAM_PAGE_SIZE)) {
            uint8_t *page = ram_get_or_alloc_page(ctx, (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT));
            if (RV_LIKELY(page != NULL)) {
                invalidate_reservation(ctx, pa, (uint64_t)total_bytes);
                memcpy(page + (ram_off & RV_RAM_PAGE_MASK), src, total_bytes);
                rv64_jit_smc_write_range(ctx, ram_off, total_bytes);
                return true;
            }
        }
    }
    {
        uint64_t voff = 0ULL;
        if (vram_resolve_offset(ctx, pa, (uint64_t)total_bytes, &voff)) {
            invalidate_reservation(ctx, pa, (uint64_t)total_bytes);
            memcpy(((uint8_t *)m->vram_pixels) + voff, src, total_bytes);
            uint32_t p0 = (uint32_t)(voff >> 12);
            uint32_t p1 = (uint32_t)((voff + (uint64_t)total_bytes - 1ULL) >> 12);
            vram_mark_page_dirty_tiles_m(m, p0);
            if (p1 != p0) {
                vram_mark_page_dirty_tiles_m(m, p1);
            }
            return true;
        }
    }
    return false;
}

static bool execute_vector_load(rv64_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_VEC;
#endif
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
        if (RV_LIKELY(vstart == 0U)) {
            if (RV_LIKELY(vec_try_bulk_read(ctx, base_addr, nreg * RV_VLENB, (uint8_t *)&ctx->vregs[vd << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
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
        if (RV_LIKELY(vstart == 0U)) {
            if (RV_LIKELY(vec_try_bulk_read(ctx, base_addr, evl, (uint8_t *)&ctx->vregs[vd << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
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
        if (RV_LIKELY(mop == 0U && vm && nf == 0U && vstart == 0U)) {
            uint32_t total_bytes = vl * eew_bytes;
            if (RV_LIKELY(vec_try_bulk_read(ctx, base_addr, total_bytes, (uint8_t *)&ctx->vregs[vd << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
        int64_t stride = (mop == 2U) ? (int64_t)ctx->regs[rs2] : (int64_t)(nfields * eew_bytes);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t elem_base = base_addr + ((uint64_t)i * (uint64_t)stride);
            for (uint32_t f = 0U; f < nfields; f++) {
                uint64_t val = 0ULL;
                if (!vec_mem_read(ctx, elem_base + (uint64_t)(f * eew_bytes), eew_bytes, &val, trap_cause, trap_tval)) {
                    if (is_ff && i > 0U) {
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
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_VEC;
#endif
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
        if (RV_LIKELY(vstart == 0U)) {
            if (RV_LIKELY(vec_try_bulk_write(ctx, base_addr, total_bytes, (const uint8_t *)&ctx->vregs[vs3 << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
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
        if (RV_LIKELY(vstart == 0U)) {
            if (RV_LIKELY(vec_try_bulk_write(ctx, base_addr, evl, (const uint8_t *)&ctx->vregs[vs3 << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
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
        if (RV_LIKELY(mop == 0U && vm && nf == 0U && vstart == 0U)) {
            uint32_t total_bytes = vl * eew_bytes;
            if (RV_LIKELY(vec_try_bulk_write(ctx, base_addr, total_bytes, (const uint8_t *)&ctx->vregs[vs3 << 1]))) {
                ctx->vstart = 0ULL;
                csr_mark_vector_dirty(ctx);
                return true;
            }
        }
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

/* ============================================================================
 * RVV 1.0 Fixed-Point & Floating-Point Vector Helpers
 * ========================================================================== */

RV_INLINE uint64_t vec_vxrm_round_bits(uint64_t vd0, uint64_t vd1, bool sticky, uint32_t vxrm) {
    switch (vxrm) {
        case 0U: return vd1;                                                   /* rnu */
        case 1U: return vd1 & ((sticky || vd0 != 0ULL) ? 1ULL : 0ULL);         /* rne */
        case 2U: return 0ULL;                                                  /* rdn */
        default: return (vd0 == 0ULL && (vd1 != 0ULL || sticky)) ? 1ULL : 0ULL; /* rod */
    }
}

RV_INLINE uint64_t vec_vxrm_round_u64(uint64_t v, uint32_t d, uint32_t vxrm) {
    if (d == 0U) return 0ULL;
    uint64_t vd1 = (v >> (d - 1U)) & 1ULL;
    uint64_t vd0 = (d < 64U) ? ((v >> d) & 1ULL) : 0ULL;
    bool sticky = (d >= 2U) && ((v & ((1ULL << (d - 1U)) - 1ULL)) != 0ULL);
    return vec_vxrm_round_bits(vd0, vd1, sticky, vxrm);
}

static bool execute_vec_avg(rv64_cpu_t *ctx, uint32_t insn, bool is_vx, uint32_t f6, bool vm,
                            uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_bytes,
                            uint32_t nreg, uint32_t vl, uint32_t vstart,
                            uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) ||
        (!is_vx && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        *trap_cause = RV_CAUSE_ILLEGAL_INSN;
        *trap_tval = (uint64_t)insn;
        return false;
    }
    uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
    uint64_t x_val = is_vx ? ctx->regs[rs1] : 0ULL;
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t a_u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
        int64_t a_s = vec_sign_extend(a_u, sew_bytes);
        uint64_t b_u = vec_mask_sew(is_vx ? x_val : vec_get_elem_u(ctx, rs1, i, sew_bytes), sew_bytes);
        int64_t b_s = vec_sign_extend(b_u, sew_bytes);
        uint64_t res = 0ULL;
        switch (f6) {
            case 0x08U: { /* vaaddu */
                uint64_t sum = a_u + b_u;
                uint64_t carry = (sew_bytes == 8U && sum < a_u) ? 1ULL : 0ULL;
                uint64_t sh = (carry << 63) | (sum >> 1);
                res = sh + vec_vxrm_round_bits(sh & 1ULL, sum & 1ULL, false, vxrm);
                break;
            }
            case 0x09U: { /* vaadd */
                if (sew_bytes < 8U) {
                    int64_t sum = a_s + b_s;
                    int64_t sh = sum >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)sum & 1ULL, false, vxrm);
                } else {
                    int64_t sh = (a_s & b_s) + ((a_s ^ b_s) >> 1);
                    uint64_t v0 = (uint64_t)(a_s ^ b_s) & 1ULL;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, v0, false, vxrm);
                }
                break;
            }
            case 0x0AU: { /* vasubu */
                if (sew_bytes < 8U) {
                    int64_t d = (int64_t)a_u - (int64_t)b_u;
                    int64_t sh = d >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)d & 1ULL, false, vxrm);
                } else {
                    uint64_t diff = a_u - b_u;
                    uint64_t borrow = (a_u < b_u) ? 1ULL : 0ULL;
                    uint64_t sh = (borrow << 63) | (diff >> 1);
                    res = sh + vec_vxrm_round_bits(sh & 1ULL, diff & 1ULL, false, vxrm);
                }
                break;
            }
            default: { /* 0x0BU: vasub */
                if (sew_bytes < 8U) {
                    int64_t d = a_s - b_s;
                    int64_t sh = d >> 1;
                    res = (uint64_t)sh + vec_vxrm_round_bits((uint64_t)sh & 1ULL, (uint64_t)d & 1ULL, false, vxrm);
                } else {
                    uint64_t diff = (uint64_t)a_s - (uint64_t)b_s;
                    uint64_t sign64 = (a_s < b_s) ? 1ULL : 0ULL;
                    uint64_t sh = (sign64 << 63) | (diff >> 1);
                    res = sh + vec_vxrm_round_bits(sh & 1ULL, diff & 1ULL, false, vxrm);
                }
                break;
            }
        }
        vec_buf_set_elem(out, i, sew_bytes, res);
    }
    memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
    ctx->vstart = 0ULL;
    csr_mark_vector_dirty(ctx);
    return true;
}

static const uint8_t k_vfrsqrt7_table[128] = {
     52U,  51U,  50U,  48U,  47U,  46U,  44U,  43U,  42U,  41U,  40U,  39U,  38U,  36U,  35U,  34U,
     33U,  32U,  31U,  30U,  30U,  29U,  28U,  27U,  26U,  25U,  24U,  23U,  23U,  22U,  21U,  20U,
     19U,  19U,  18U,  17U,  16U,  16U,  15U,  14U,  14U,  13U,  12U,  12U,  11U,  10U,  10U,   9U,
      9U,   8U,   7U,   7U,   6U,   6U,   5U,   4U,   4U,   3U,   3U,   2U,   2U,   1U,   1U,   0U,
    127U, 125U, 123U, 121U, 119U, 118U, 116U, 114U, 113U, 111U, 109U, 108U, 106U, 105U, 103U, 102U,
    100U,  99U,  97U,  96U,  95U,  93U,  92U,  91U,  90U,  88U,  87U,  86U,  85U,  84U,  83U,  82U,
     80U,  79U,  78U,  77U,  76U,  75U,  74U,  73U,  72U,  71U,  70U,  70U,  69U,  68U,  67U,  66U,
     65U,  64U,  63U,  63U,  62U,  61U,  60U,  59U,  59U,  58U,  57U,  56U,  56U,  55U,  54U,  53U
};

static const uint8_t k_vfrec7_table[128] = {
    127U, 125U, 123U, 121U, 119U, 117U, 116U, 114U, 112U, 110U, 109U, 107U, 105U, 104U, 102U, 100U,
     99U,  97U,  96U,  94U,  93U,  91U,  90U,  88U,  87U,  85U,  84U,  83U,  81U,  80U,  79U,  77U,
     76U,  75U,  74U,  72U,  71U,  70U,  69U,  68U,  66U,  65U,  64U,  63U,  62U,  61U,  60U,  59U,
     58U,  57U,  56U,  55U,  54U,  53U,  52U,  51U,  50U,  49U,  48U,  47U,  46U,  45U,  44U,  43U,
     42U,  41U,  40U,  40U,  39U,  38U,  37U,  36U,  35U,  35U,  34U,  33U,  32U,  31U,  31U,  30U,
     29U,  28U,  28U,  27U,  26U,  25U,  25U,  24U,  23U,  23U,  22U,  21U,  21U,  20U,  19U,  19U,
     18U,  17U,  17U,  16U,  15U,  15U,  14U,  14U,  13U,  12U,  12U,  11U,  11U,  10U,   9U,   9U,
      8U,   8U,   7U,   7U,   6U,   5U,   5U,   4U,   4U,   3U,   3U,   2U,   2U,   1U,   1U,   0U
};

RV_INLINE uint32_t fp_canon_f32_bits(float val) {
    if (isnan(val)) return RV_CANONICAL_NAN_F;
    return f32_to_bits(val);
}

static uint32_t vec_fp_rsqrt7_f32(rv64_cpu_t *ctx, uint32_t bits) {
    uint32_t sign = bits >> 31;
    uint32_t exp_raw = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp_raw == 0xFFU) {
        if (frac != 0U) {
            if (fp_is_snan_f(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        if (sign != 0U) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return 0x00000000U; /* +Inf -> +0.0 */
    }
    if (exp_raw == 0U && frac == 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 31) | 0x7F800000U; /* +-0.0 -> +-Inf */
    }
    if (sign != 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return RV_CANONICAL_NAN_F;
    }
    int32_t exp = (int32_t)exp_raw;
    uint32_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x00800000U) == 0U) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x7FFFFFU;
    }
    uint32_t idx = (((uint32_t)exp & 1U) << 6) | (sig >> 17);
    uint32_t out_exp = (uint32_t)((3 * 127 - 1 - exp) >> 1);
    uint32_t out_sig = (uint32_t)k_vfrsqrt7_table[idx] << 16;
    return (out_exp << 23) | out_sig;
}

static uint64_t vec_fp_rsqrt7_f64(rv64_cpu_t *ctx, uint64_t bits) {
    uint64_t sign = bits >> 63;
    uint32_t exp_raw = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_raw == 0x7FFU) {
        if (frac != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        if (sign != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        return 0ULL; /* +Inf -> +0.0 */
    }
    if (exp_raw == 0U && frac == 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 63) | 0x7FF0000000000000ULL;
    }
    if (sign != 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
        return RV_CANONICAL_NAN_D;
    }
    int32_t exp = (int32_t)exp_raw;
    uint64_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x0010000000000000ULL) == 0ULL) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x000FFFFFFFFFFFFFULL;
    }
    uint32_t idx = (((uint32_t)exp & 1U) << 6) | (uint32_t)(sig >> 46);
    uint64_t out_exp = (uint64_t)((3 * 1023 - 1 - exp) >> 1);
    uint64_t out_sig = (uint64_t)k_vfrsqrt7_table[idx] << 45;
    return (out_exp << 52) | out_sig;
}

static uint32_t vec_fp_rec7_f32(rv64_cpu_t *ctx, uint32_t bits, uint32_t rm) {
    uint32_t sign = bits >> 31;
    uint32_t exp_raw = (bits >> 23) & 0xFFU;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp_raw == 0xFFU) {
        if (frac != 0U) {
            if (fp_is_snan_f(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return sign << 31; /* +-Inf -> +-0.0 */
    }
    if (exp_raw == 0U && frac == 0U) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 31) | 0x7F800000U;
    }
    int32_t exp = (int32_t)exp_raw;
    uint32_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x00800000U) == 0U) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x7FFFFFU;
    }
    int32_t out_exp = 2 * 127 - 1 - exp;
    if (out_exp >= 255) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        bool clamp_max = (rm == 1U) || (rm == 2U && sign == 0U) || (rm == 3U && sign != 0U);
        return (sign << 31) | (clamp_max ? 0x7F7FFFFFU : 0x7F800000U);
    }
    uint32_t t = (uint32_t)k_vfrec7_table[sig >> 16];
    if (out_exp <= 0) {
        uint32_t shift_sub = (out_exp == 0) ? 15U : 14U;
        return (sign << 31) | ((0x80U | t) << shift_sub);
    }
    return (sign << 31) | ((uint32_t)out_exp << 23) | (t << 16);
}

static uint64_t vec_fp_rec7_f64(rv64_cpu_t *ctx, uint64_t bits, uint32_t rm) {
    uint64_t sign = bits >> 63;
    uint32_t exp_raw = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_raw == 0x7FFU) {
        if (frac != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_D;
        }
        return sign << 63;
    }
    if (exp_raw == 0U && frac == 0ULL) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
        return (sign << 63) | 0x7FF0000000000000ULL;
    }
    int32_t exp = (int32_t)exp_raw;
    uint64_t sig = frac;
    if (exp_raw == 0U) {
        exp = 1;
        while ((sig & 0x0010000000000000ULL) == 0ULL) {
            sig <<= 1;
            exp--;
        }
        sig &= 0x000FFFFFFFFFFFFFULL;
    }
    int32_t out_exp = 2 * 1023 - 1 - exp;
    if (out_exp >= 2047) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        bool clamp_max = (rm == 1U) || (rm == 2U && sign == 0ULL) || (rm == 3U && sign != 0ULL);
        return (sign << 63) | (clamp_max ? 0x7FEFFFFFFFFFFFFFULL : 0x7FF0000000000000ULL);
    }
    uint64_t t = (uint64_t)k_vfrec7_table[sig >> 45];
    if (out_exp <= 0) {
        uint32_t shift_sub = (out_exp == 0) ? 44U : 43U;
        return (sign << 63) | ((0x80ULL | t) << shift_sub);
    }
    return (sign << 63) | ((uint64_t)out_exp << 52) | (t << 45);
}

static uint32_t vec_fp_cvt_rod_f64_to_f32(rv64_cpu_t *ctx, uint64_t bits) {
    uint32_t sign = (uint32_t)(bits >> 63);
    uint32_t exp_d = (uint32_t)((bits >> 52) & 0x7FFULL);
    uint64_t frac_d = bits & 0x000FFFFFFFFFFFFFULL;
    if (exp_d == 0x7FFU) {
        if (frac_d != 0ULL) {
            if (fp_is_snan_d(bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            return RV_CANONICAL_NAN_F;
        }
        return (sign << 31) | 0x7F800000U;
    }
    if (exp_d == 0U && frac_d == 0ULL) {
        return sign << 31;
    }
    if (exp_d == 0U) {
        /* All f64 subnormals strictly underflow f32 min subnormal -> +-min_subnormal (odd!) */
        csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
        return (sign << 31) | 1U;
    }
    int32_t e = (int32_t)exp_d - 1023;
    if (e >= 128) {
        csr_accrue_fflags(ctx, RV_FP_FLAG_OF | RV_FP_FLAG_NX);
        return (sign << 31) | 0x7F7FFFFFU;
    }
    if (e >= -126) {
        uint32_t out_exp = (uint32_t)(e + 127);
        uint32_t top23 = (uint32_t)(frac_d >> 29);
        if ((frac_d & 0x1FFFFFFFULL) != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            top23 |= 1U;
        }
        return (sign << 31) | (out_exp << 23) | top23;
    }
    if (e >= -149) {
        uint32_t shift = (uint32_t)(-126 - e) + 29U; /* 30..52 */
        uint64_t sig53 = 0x0010000000000000ULL | frac_d;
        uint32_t sub = (uint32_t)(sig53 >> shift);
        if ((sig53 & ((1ULL << shift) - 1ULL)) != 0ULL) {
            csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
            sub |= 1U;
        }
        return (sign << 31) | sub;
    }
    csr_accrue_fflags(ctx, RV_FP_FLAG_UF | RV_FP_FLAG_NX);
    return (sign << 31) | 1U;
}

static uint64_t vec_fp_cvt_to_int(rv64_cpu_t *ctx, double v, uint32_t dst_bytes, bool is_signed, uint32_t rm) {
    if (dst_bytes == 2U) {
        if (is_signed) {
            if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x7FFFULL; }
            double r = fp_round_to_integral(v, rm);
            if (r >= 32768.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x7FFFULL; }
            if (r < -32768.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0x8000ULL; }
            if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            return (uint64_t)(uint16_t)(int16_t)r;
        }
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFULL; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 65536.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFULL; }
        if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(uint16_t)(uint32_t)r;
    }
    if (dst_bytes == 4U) {
        if (is_signed) {
            if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MAX; }
            double r = fp_round_to_integral(v, rm);
            if (r >= 2147483648.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MAX; }
            if (r < -2147483648.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)(uint32_t)INT32_MIN; }
            if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
            return (uint64_t)(uint32_t)(int32_t)r;
        }
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFFFFFULL; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 4294967296.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0xFFFFFFFFULL; }
        if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(uint32_t)(uint64_t)r;
    }
    if (is_signed) {
        if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MAX; }
        double r = fp_round_to_integral(v, rm);
        if (r >= 9223372036854775808.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MAX; }
        if (r < -9223372036854775808.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return (uint64_t)INT64_MIN; }
        if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
        return (uint64_t)(int64_t)r;
    }
    if (isnan(v)) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return UINT64_MAX; }
    double r = fp_round_to_integral(v, rm);
    if (r >= 18446744073709551616.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return UINT64_MAX; }
    if (r < 0.0) { csr_accrue_fflags(ctx, RV_FP_FLAG_NV); return 0ULL; }
    if (r != v) csr_accrue_fflags(ctx, RV_FP_FLAG_NX);
    return (uint64_t)r;
}

static bool execute_op_f(rv64_cpu_t *ctx, uint32_t insn, bool is_vf, uint32_t f6, bool vm,
                         uint32_t vd, uint32_t rs1, uint32_t vs2, uint32_t sew_shift,
                         uint32_t sew_bytes, int32_t lmul_s, uint32_t nreg, uint32_t vl,
                         uint32_t vstart, uint64_t *trap_cause, uint64_t *trap_tval) {
    if (!csr_is_fp_enabled(ctx)) goto illegal;
    uint32_t frm = (ctx->fcsr >> 5) & 0x7U;

    /* 1. vfmv.f.s (OPFVV f6=0x10) & vfmv.s.f (OPFVF f6=0x10) */
    if (f6 == 0x10U) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!is_vf) {
            if (!vm || rs1 != 0U) goto illegal;
            if (sew_shift == 2U) {
                ctx->fregs[vd] = fp_box_f32_bits((uint32_t)vec_get_elem_u(ctx, vs2, 0U, 4U));
            } else {
                ctx->fregs[vd] = vec_get_elem_u(ctx, vs2, 0U, 8U);
            }
            ctx->vstart = 0ULL;
            csr_mark_fp_dirty(ctx);
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (!vm || vs2 != 0U) goto illegal;
        if (vl > 0U && vstart == 0U) {
            uint64_t val = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
            vec_set_elem(ctx, vd, 0U, sew_bytes, val);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 2. FP Reductions (OPFVV only): vfred{u,o}sum, vfred{min,max}, vfwred{u,o}sum */
    if (!is_vf && (f6 == 0x01U || f6 == 0x03U || f6 == 0x05U || f6 == 0x07U || f6 == 0x31U || f6 == 0x33U)) {
        bool is_wide = (f6 == 0x31U || f6 == 0x33U);
        bool uses_frm = (f6 == 0x01U || f6 == 0x03U || is_wide);
        if (uses_frm && frm > 4U) goto illegal;
        if (is_wide ? (sew_shift != 2U) : (sew_shift != 2U && sew_shift != 3U)) goto illegal;
        if (vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
        if (vl > 0U) {
            uint32_t dst_bytes = is_wide ? 8U : sew_bytes;
            uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, dst_bytes);
            for (uint32_t i = 0U; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                if (is_wide) {
                    uint32_t e_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (fp_is_snan_f(e_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    double e_d = (double)bits_to_f32(e_bits);
                    uint64_t e_d_bits = fp_canon_f64(e_d);
                    double a_d = bits_to_f64(acc);
                    fp_check_addsub_flags_d(ctx, acc, e_d_bits, a_d, bits_to_f64(e_d_bits), false);
                    acc = fp_canon_f64(fp_add_f64(a_d, bits_to_f64(e_d_bits), frm));
                } else if (sew_shift == 2U) {
                    uint32_t a_bits = (uint32_t)acc;
                    uint32_t b_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (f6 == 0x05U || f6 == 0x07U) {
                        acc = (uint64_t)fp_minmax_f32(ctx, a_bits, b_bits, f6 == 0x07U);
                    } else {
                        float a_f = bits_to_f32(a_bits);
                        float b_f = bits_to_f32(b_bits);
                        fp_check_addsub_flags_f(ctx, a_bits, b_bits, a_f, b_f, false);
                        acc = (uint64_t)fp_canon_f32_bits(fp_add_f32(a_f, b_f, frm));
                    }
                } else {
                    uint64_t b_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                    if (f6 == 0x05U || f6 == 0x07U) {
                        acc = fp_minmax_f64(ctx, acc, b_bits, f6 == 0x07U);
                    } else {
                        double a_d = bits_to_f64(acc);
                        double b_d = bits_to_f64(b_bits);
                        fp_check_addsub_flags_d(ctx, acc, b_bits, a_d, b_d, false);
                        acc = fp_canon_f64(fp_add_f64(a_d, b_d, frm));
                    }
                }
            }
            vec_set_elem(ctx, vd, 0U, dst_bytes, acc);
        }
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 3. VFUNARY0 (OPFVV f6=0x12): single-width, widening, narrowing FP/Int conversions */
    if (!is_vf && f6 == 0x12U) {
        if (rs1 <= 7U) { /* Single-width vfcvt */
            if (rs1 == 4U || rs1 == 5U) goto illegal;
            if (sew_shift != 2U && sew_shift != 3U) goto illegal;
            bool is_rtz = (rs1 == 6U || rs1 == 7U);
            if (!is_rtz && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = is_rtz ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (rs1 == 0U || rs1 == 1U || rs1 == 6U || rs1 == 7U) {
                    bool is_signed = (rs1 == 1U || rs1 == 7U);
                    double v = (sew_shift == 2U)
                        ? (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U))
                        : bits_to_f64(vec_get_elem_u(ctx, vs2, i, 8U));
                    res = vec_fp_cvt_to_int(ctx, v, sew_bytes, is_signed, rm);
                } else if (rs1 == 2U) { /* vfcvt.f.xu.v */
                    uint64_t u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 2U) ? (uint64_t)fp_canon_f32_bits((float)(uint32_t)u)
                                            : fp_canon_f64((double)u);
                } else { /* rs1 == 3U: vfcvt.f.x.v */
                    int64_t s = vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 2U) ? (uint64_t)fp_canon_f32_bits((float)(int32_t)s)
                                            : fp_canon_f64((double)s);
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (rs1 <= 15U) { /* Widening vfwcvt (rs1 = 8..12, 14, 15) */
            if (rs1 == 13U) goto illegal;
            bool int_to_fp = (rs1 == 10U || rs1 == 11U);
            if (int_to_fp) {
                if (sew_shift != 1U && sew_shift != 2U) goto illegal; /* SEW=16 (i16/u16->f32) or SEW=32 (i32/u32->f64) */
            } else {
                if (sew_shift != 2U) goto illegal; /* SEW=32 only (f32 -> i64/u64/f64) */
            }
            int32_t wide_lmul = lmul_s + 1;
            if (wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            uint32_t wide_bytes = sew_bytes << 1;
            bool uses_frm = (rs1 == 8U || rs1 == 9U);
            if (uses_frm && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, wide_nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = (rs1 == 14U || rs1 == 15U) ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)wide_nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (rs1 == 8U || rs1 == 9U || rs1 == 14U || rs1 == 15U) {
                    bool is_signed = (rs1 == 9U || rs1 == 15U);
                    double v = (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U));
                    res = vec_fp_cvt_to_int(ctx, v, 8U, is_signed, rm);
                } else if (rs1 == 10U) { /* vfwcvt.f.xu.v */
                    uint64_t u = vec_get_elem_u(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 1U) ? (uint64_t)fp_canon_f32_bits((float)(uint32_t)u)
                                            : fp_canon_f64((double)(uint32_t)u);
                } else if (rs1 == 11U) { /* vfwcvt.f.x.v */
                    int64_t s = vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    res = (sew_shift == 1U) ? (uint64_t)fp_canon_f32_bits((float)(int32_t)s)
                                            : fp_canon_f64((double)(int32_t)s);
                } else { /* rs1 == 12U: vfwcvt.f.f.v (f32 -> f64) */
                    uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                    if (fp_is_snan_f(a_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    res = fp_canon_f64((double)bits_to_f32(a_bits));
                }
                vec_buf_set_elem(out, i, wide_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)wide_nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        if (rs1 <= 23U) { /* Narrowing vfncvt (rs1 = 16..23) */
            bool fp_to_int = (rs1 == 16U || rs1 == 17U || rs1 == 22U || rs1 == 23U);
            if (fp_to_int) {
                if (sew_shift != 1U && sew_shift != 2U) goto illegal; /* SEW=16 (f32->i16/u16) or SEW=32 (f64->i32/u32) */
            } else {
                if (sew_shift != 2U) goto illegal; /* SEW=32 only (i64/u64/f64 -> f32) */
            }
            int32_t wide_lmul = lmul_s + 1;
            if (wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            bool uses_frm = (rs1 == 16U || rs1 == 17U || rs1 == 18U || rs1 == 19U || rs1 == 20U);
            if (uses_frm && frm > 4U) goto illegal;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, wide_nreg) || (!vm && vd == 0U)) goto illegal;
            uint32_t rm = (rs1 == 22U || rs1 == 23U) ? 1U : frm;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint64_t res = 0ULL;
                if (fp_to_int) {
                    bool is_signed = (rs1 == 17U || rs1 == 23U);
                    double v = (sew_shift == 1U)
                        ? (double)bits_to_f32((uint32_t)vec_get_elem_u(ctx, vs2, i, 4U))
                        : bits_to_f64(vec_get_elem_u(ctx, vs2, i, 8U));
                    res = vec_fp_cvt_to_int(ctx, v, sew_bytes, is_signed, rm);
                } else if (rs1 == 18U) { /* vfncvt.f.xu.w (u64 -> f32) */
                    res = (uint64_t)fp_canon_f32_bits((float)vec_get_elem_u(ctx, vs2, i, 8U));
                } else if (rs1 == 19U) { /* vfncvt.f.x.w (i64 -> f32) */
                    res = (uint64_t)fp_canon_f32_bits((float)vec_get_elem_s(ctx, vs2, i, 8U));
                } else if (rs1 == 20U) { /* vfncvt.f.f.w (f64 -> f32) */
                    uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                    if (fp_is_snan_d(a_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    res = (uint64_t)fp_canon_f32_bits((float)bits_to_f64(a_bits));
                } else { /* rs1 == 21U: vfncvt.rod.f.f.w */
                    res = (uint64_t)vec_fp_cvt_rod_f64_to_f32(ctx, vec_get_elem_u(ctx, vs2, i, 8U));
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }
        goto illegal;
    }

    /* 4. VFUNARY1 (OPFVV f6=0x13): vfsqrt.v (0), vfrsqrt7.v (4), vfrec7.v (5), vfclass.v (16) */
    if (!is_vf && f6 == 0x13U) {
        if (rs1 != 0U && rs1 != 4U && rs1 != 5U && rs1 != 16U) goto illegal;
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if ((rs1 == 0U || rs1 == 5U) && frm > 4U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t res = 0ULL;
            if (sew_shift == 2U) {
                uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                if (rs1 == 0U) {
                    float a = bits_to_f32(a_bits);
                    if (fp_is_snan_f(a_bits) || a < 0.0f) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    float r = (a_bits == RV_SIGN_MASK_F) ? -0.0f : sqrtf(a);
                    res = (uint64_t)fp_canon_f32_bits(r);
                } else if (rs1 == 4U) {
                    res = (uint64_t)vec_fp_rsqrt7_f32(ctx, a_bits);
                } else if (rs1 == 5U) {
                    res = (uint64_t)vec_fp_rec7_f32(ctx, a_bits, frm);
                } else {
                    res = fp_classify_f32(a_bits);
                }
            } else {
                uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                if (rs1 == 0U) {
                    double a = bits_to_f64(a_bits);
                    if (fp_is_snan_d(a_bits) || a < 0.0) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    double r = (a_bits == RV_SIGN_MASK_D) ? -0.0 : sqrt(a);
                    res = fp_canon_f64(r);
                } else if (rs1 == 4U) {
                    res = vec_fp_rsqrt7_f64(ctx, a_bits);
                } else if (rs1 == 5U) {
                    res = vec_fp_rec7_f64(ctx, a_bits, frm);
                } else {
                    res = fp_classify_f64(a_bits);
                }
            }
            vec_buf_set_elem(out, i, sew_bytes, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 5. FP Comparisons (mask-producing): vmfeq (0x18), vmfle (0x19), vmflt (0x1B), vmfne (0x1C), vmfgt (0x1D vf), vmfge (0x1F vf) */
    if (f6 == 0x18U || f6 == 0x19U || f6 == 0x1BU || f6 == 0x1CU || f6 == 0x1DU || f6 == 0x1FU) {
        if ((f6 == 0x1DU || f6 == 0x1FU) && !is_vf) goto illegal;
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vs2, nreg) || (!is_vf && !vec_aligned_group(rs1, nreg))) goto illegal;
        uint64_t f_scalar = is_vf
            ? ((sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1])
            : 0ULL;
        uint64_t dst_mask[2] = { ctx->vregs[vd << 1], ctx->vregs[(vd << 1) + 1] };
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            bool bit = false;
            if (sew_shift == 2U) {
                uint32_t a_bits = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                uint32_t b_bits = is_vf ? (uint32_t)f_scalar : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
                float a = bits_to_f32(a_bits);
                float b = bits_to_f32(b_bits);
                bool a_nan = isnan(a);
                bool b_nan = isnan(b);
                if (f6 == 0x18U || f6 == 0x1CU) {
                    if (fp_is_snan_f(a_bits) || fp_is_snan_f(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = (f6 == 0x18U) ? (!a_nan && !b_nan && a == b) : (a_nan || b_nan || a != b);
                } else if (a_nan || b_nan) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = false;
                } else {
                    if (f6 == 0x19U) bit = (a <= b);
                    else if (f6 == 0x1BU) bit = (a < b);
                    else if (f6 == 0x1DU) bit = (a > b);
                    else bit = (a >= b);
                }
            } else {
                uint64_t a_bits = vec_get_elem_u(ctx, vs2, i, 8U);
                uint64_t b_bits = is_vf ? f_scalar : vec_get_elem_u(ctx, rs1, i, 8U);
                double a = bits_to_f64(a_bits);
                double b = bits_to_f64(b_bits);
                bool a_nan = isnan(a);
                bool b_nan = isnan(b);
                if (f6 == 0x18U || f6 == 0x1CU) {
                    if (fp_is_snan_d(a_bits) || fp_is_snan_d(b_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = (f6 == 0x18U) ? (!a_nan && !b_nan && a == b) : (a_nan || b_nan || a != b);
                } else if (a_nan || b_nan) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    bit = false;
                } else {
                    if (f6 == 0x19U) bit = (a <= b);
                    else if (f6 == 0x1BU) bit = (a < b);
                    else if (f6 == 0x1DU) bit = (a > b);
                    else bit = (a >= b);
                }
            }
            vec_set_mask_bit(dst_mask, i, bit);
        }
        ctx->vregs[vd << 1] = dst_mask[0];
        ctx->vregs[(vd << 1) + 1] = dst_mask[1];
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 6. vfmerge.vfm (is_vf, f6=0x17, vm=0) & vfmv.v.f (is_vf, f6=0x17, vm=1, vs2=0) */
    if (is_vf && f6 == 0x17U) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t f_scalar = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
        uint64_t out[16];
        if (vm) {
            if (vs2 != 0U) goto illegal;
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                vec_buf_set_elem(out, i, sew_bytes, f_scalar);
            }
        } else {
            if (!vec_aligned_group(vs2, nreg)) goto illegal;
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                uint64_t val = vec_get_mask_bit(ctx, 0U, i) ? f_scalar : vec_get_elem_u(ctx, vs2, i, sew_bytes);
                vec_buf_set_elem(out, i, sew_bytes, val);
            }
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 7. vfslide1up.vf (0x0E) & vfslide1down.vf (0x0F) */
    if (is_vf && (f6 == 0x0EU || f6 == 0x0FU)) {
        if (sew_shift != 2U && sew_shift != 3U) goto illegal;
        if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) || (!vm && vd == 0U)) goto illegal;
        uint64_t f_scalar = (sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1];
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint64_t val = (f6 == 0x0EU)
                ? ((i == 0U) ? f_scalar : vec_get_elem_u(ctx, vs2, i - 1U, sew_bytes))
                : ((i == vl - 1U) ? f_scalar : vec_get_elem_u(ctx, vs2, i + 1U, sew_bytes));
            vec_buf_set_elem(out, i, sew_bytes, val);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 8. Widening FP Arithmetic & FMA: 0x30, 0x32, 0x34, 0x36, 0x38, 0x3C..0x3F */
    if (f6 == 0x30U || f6 == 0x32U || f6 == 0x34U || f6 == 0x36U || f6 == 0x38U ||
        (f6 >= 0x3CU && f6 <= 0x3FU)) {
        if (sew_shift != 2U) goto illegal; /* SEW=32 -> EEW=64 only */
        if (frm > 4U) goto illegal;
        int32_t wide_lmul = lmul_s + 1;
        if (wide_lmul > 3) goto illegal;
        uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
        bool vs2_wide = (f6 == 0x34U || f6 == 0x36U);
        uint32_t vs2_nreg = vs2_wide ? wide_nreg : nreg;
        if (!vec_aligned_group(vd, wide_nreg) || !vec_aligned_group(vs2, vs2_nreg) ||
            (!is_vf && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
            goto illegal;
        }
        uint32_t f_scalar_bits = is_vf ? fp_unbox_f32_bits(ctx->fregs[rs1]) : 0U;
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)wide_nreg * 16U);
        for (uint32_t i = vstart; i < vl; i++) {
            if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
            uint32_t op1_f32 = is_vf ? f_scalar_bits : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
            if (fp_is_snan_f(op1_f32)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
            double op1_d = (double)bits_to_f32(op1_f32);
            uint64_t op1_d_bits = fp_canon_f64(op1_d);

            uint64_t vs2_d_bits;
            if (vs2_wide) {
                vs2_d_bits = vec_get_elem_u(ctx, vs2, i, 8U);
            } else {
                uint32_t vs2_f32 = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
                if (fp_is_snan_f(vs2_f32)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                vs2_d_bits = fp_canon_f64((double)bits_to_f32(vs2_f32));
            }
            double vs2_d = bits_to_f64(vs2_d_bits);
            double op1_dc = bits_to_f64(op1_d_bits);
            uint64_t res = 0ULL;
            if (f6 == 0x30U || f6 == 0x34U) { /* vfwadd */
                fp_check_addsub_flags_d(ctx, vs2_d_bits, op1_d_bits, vs2_d, op1_dc, false);
                res = fp_canon_f64(fp_add_f64(vs2_d, op1_dc, frm));
            } else if (f6 == 0x32U || f6 == 0x36U) { /* vfwsub */
                fp_check_addsub_flags_d(ctx, vs2_d_bits, op1_d_bits, vs2_d, op1_dc, true);
                res = fp_canon_f64(fp_add_f64(vs2_d, bits_to_f64(op1_d_bits ^ RV_SIGN_MASK_D), frm));
            } else if (f6 == 0x38U) { /* vfwmul */
                if ((isinf(vs2_d) && op1_dc == 0.0) || (vs2_d == 0.0 && isinf(op1_dc))) {
                    csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                }
                res = fp_canon_f64(vs2_d * op1_dc);
            } else { /* 0x3C..0x3F: vfwmacc, vfwnmacc, vfwmsac, vfwnmsac */
                uint64_t vd_d_bits = vec_get_elem_u(ctx, vd, i, 8U);
                if (fp_is_snan_d(vd_d_bits)) csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                bool neg_prod = (f6 & 1U) != 0U;
                bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                double a_f = bits_to_f64(neg_prod ? (op1_d_bits ^ RV_SIGN_MASK_D) : op1_d_bits);
                double c_f = bits_to_f64(neg_add ? (vd_d_bits ^ RV_SIGN_MASK_D) : vd_d_bits);
                res = fp_canon_f64(fp_fma_f64(ctx, a_f, vs2_d, c_f, frm));
            }
            vec_buf_set_elem(out, i, 8U, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)wide_nreg * 16U);
        ctx->vstart = 0ULL;
        csr_mark_vector_dirty(ctx);
        return true;
    }

    /* 9. Single-width FP ALU, Min/Max, Sgnj, Div, Mul, FMA */
    if (sew_shift != 2U && sew_shift != 3U) goto illegal;
    if ((f6 == 0x21U || f6 == 0x27U) && !is_vf) goto illegal;
    bool valid_f6 = (f6 == 0x00U || f6 == 0x02U || f6 == 0x04U || f6 == 0x06U ||
                     f6 == 0x08U || f6 == 0x09U || f6 == 0x0AU ||
                     f6 == 0x20U || f6 == 0x21U || f6 == 0x24U || f6 == 0x27U ||
                     (f6 >= 0x28U && f6 <= 0x2FU));
    if (!valid_f6) goto illegal;
    bool uses_frm = (f6 == 0x00U || f6 == 0x02U || f6 == 0x20U || f6 == 0x21U ||
                     f6 == 0x24U || f6 == 0x27U || (f6 >= 0x28U && f6 <= 0x2FU));
    if (uses_frm && frm > 4U) goto illegal;
    if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, nreg) ||
        (!is_vf && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) {
        goto illegal;
    }
    uint64_t f_scalar = is_vf
        ? ((sew_shift == 2U) ? (uint64_t)fp_unbox_f32_bits(ctx->fregs[rs1]) : ctx->fregs[rs1])
        : 0ULL;
    uint64_t out[16];
    memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
    for (uint32_t i = vstart; i < vl; i++) {
        if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
        uint64_t res = 0ULL;
        if (sew_shift == 2U) {
            uint32_t vs2_b = (uint32_t)vec_get_elem_u(ctx, vs2, i, 4U);
            uint32_t op1_b = is_vf ? (uint32_t)f_scalar : (uint32_t)vec_get_elem_u(ctx, rs1, i, 4U);
            float vs2_f = bits_to_f32(vs2_b);
            float op1_f = bits_to_f32(op1_b);
            switch (f6) {
                case 0x00U: /* vfadd */
                    fp_check_addsub_flags_f(ctx, vs2_b, op1_b, vs2_f, op1_f, false);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(vs2_f, op1_f, frm));
                    break;
                case 0x02U: /* vfsub */
                    fp_check_addsub_flags_f(ctx, vs2_b, op1_b, vs2_f, op1_f, true);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(vs2_f, bits_to_f32(op1_b ^ RV_SIGN_MASK_F), frm));
                    break;
                case 0x27U: /* vfrsub: op1 - vs2 */
                    fp_check_addsub_flags_f(ctx, op1_b, vs2_b, op1_f, vs2_f, true);
                    res = (uint64_t)fp_canon_f32_bits(fp_add_f32(op1_f, bits_to_f32(vs2_b ^ RV_SIGN_MASK_F), frm));
                    break;
                case 0x04U: /* vfmin */
                    res = (uint64_t)fp_minmax_f32(ctx, vs2_b, op1_b, false);
                    break;
                case 0x06U: /* vfmax */
                    res = (uint64_t)fp_minmax_f32(ctx, vs2_b, op1_b, true);
                    break;
                case 0x08U: /* vfsgnj */
                    res = (uint64_t)((vs2_b & ~RV_SIGN_MASK_F) | (op1_b & RV_SIGN_MASK_F));
                    break;
                case 0x09U: /* vfsgnjn */
                    res = (uint64_t)((vs2_b & ~RV_SIGN_MASK_F) | ((~op1_b) & RV_SIGN_MASK_F));
                    break;
                case 0x0AU: /* vfsgnjx */
                    res = (uint64_t)(vs2_b ^ (op1_b & RV_SIGN_MASK_F));
                    break;
                case 0x24U: /* vfmul */
                    if (fp_is_snan_f(vs2_b) || fp_is_snan_f(op1_b) ||
                        (isinf(vs2_f) && op1_f == 0.0f) || (vs2_f == 0.0f && isinf(op1_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    res = (uint64_t)fp_canon_f32_bits(vs2_f * op1_f);
                    break;
                case 0x20U: /* vfdiv: vs2 / op1 */
                    if (fp_is_snan_f(vs2_b) || fp_is_snan_f(op1_b) ||
                        (vs2_f == 0.0f && op1_f == 0.0f) || (isinf(vs2_f) && isinf(op1_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (op1_f == 0.0f && !isnan(vs2_f) && !isinf(vs2_f)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = (uint64_t)fp_canon_f32_bits(vs2_f / op1_f);
                    break;
                case 0x21U: /* vfrdiv: op1 / vs2 */
                    if (fp_is_snan_f(op1_b) || fp_is_snan_f(vs2_b) ||
                        (op1_f == 0.0f && vs2_f == 0.0f) || (isinf(op1_f) && isinf(vs2_f))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (vs2_f == 0.0f && !isnan(op1_f) && !isinf(op1_f)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = (uint64_t)fp_canon_f32_bits(op1_f / vs2_f);
                    break;
                default: { /* 0x28..0x2F FMA */
                    uint32_t vd_b = (uint32_t)vec_get_elem_u(ctx, vd, i, 4U);
                    bool is_macc = (f6 & 4U) != 0U;
                    uint32_t m1_b = op1_b;
                    uint32_t m2_b = is_macc ? vs2_b : vd_b;
                    uint32_t add_b = is_macc ? vd_b : vs2_b;
                    if (fp_is_snan_f(m1_b) || fp_is_snan_f(m2_b) || fp_is_snan_f(add_b)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    bool neg_prod = (f6 & 1U) != 0U;
                    bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                    float a_f = bits_to_f32(neg_prod ? (m1_b ^ RV_SIGN_MASK_F) : m1_b);
                    float b_f = bits_to_f32(m2_b);
                    float c_f = bits_to_f32(neg_add ? (add_b ^ RV_SIGN_MASK_F) : add_b);
                    res = (uint64_t)fp_canon_f32_bits(fp_fma_f32(ctx, a_f, b_f, c_f, frm));
                    break;
                }
            }
        } else {
            uint64_t vs2_b = vec_get_elem_u(ctx, vs2, i, 8U);
            uint64_t op1_b = is_vf ? f_scalar : vec_get_elem_u(ctx, rs1, i, 8U);
            double vs2_d = bits_to_f64(vs2_b);
            double op1_d = bits_to_f64(op1_b);
            switch (f6) {
                case 0x00U:
                    fp_check_addsub_flags_d(ctx, vs2_b, op1_b, vs2_d, op1_d, false);
                    res = fp_canon_f64(fp_add_f64(vs2_d, op1_d, frm));
                    break;
                case 0x02U:
                    fp_check_addsub_flags_d(ctx, vs2_b, op1_b, vs2_d, op1_d, true);
                    res = fp_canon_f64(fp_add_f64(vs2_d, bits_to_f64(op1_b ^ RV_SIGN_MASK_D), frm));
                    break;
                case 0x27U:
                    fp_check_addsub_flags_d(ctx, op1_b, vs2_b, op1_d, vs2_d, true);
                    res = fp_canon_f64(fp_add_f64(op1_d, bits_to_f64(vs2_b ^ RV_SIGN_MASK_D), frm));
                    break;
                case 0x04U:
                    res = fp_minmax_f64(ctx, vs2_b, op1_b, false);
                    break;
                case 0x06U:
                    res = fp_minmax_f64(ctx, vs2_b, op1_b, true);
                    break;
                case 0x08U:
                    res = (vs2_b & ~RV_SIGN_MASK_D) | (op1_b & RV_SIGN_MASK_D);
                    break;
                case 0x09U:
                    res = (vs2_b & ~RV_SIGN_MASK_D) | ((~op1_b) & RV_SIGN_MASK_D);
                    break;
                case 0x0AU:
                    res = vs2_b ^ (op1_b & RV_SIGN_MASK_D);
                    break;
                case 0x24U:
                    if (fp_is_snan_d(vs2_b) || fp_is_snan_d(op1_b) ||
                        (isinf(vs2_d) && op1_d == 0.0) || (vs2_d == 0.0 && isinf(op1_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    res = fp_canon_f64(vs2_d * op1_d);
                    break;
                case 0x20U:
                    if (fp_is_snan_d(vs2_b) || fp_is_snan_d(op1_b) ||
                        (vs2_d == 0.0 && op1_d == 0.0) || (isinf(vs2_d) && isinf(op1_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (op1_d == 0.0 && !isnan(vs2_d) && !isinf(vs2_d)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = fp_canon_f64(vs2_d / op1_d);
                    break;
                case 0x21U:
                    if (fp_is_snan_d(op1_b) || fp_is_snan_d(vs2_b) ||
                        (op1_d == 0.0 && vs2_d == 0.0) || (isinf(op1_d) && isinf(vs2_d))) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    } else if (vs2_d == 0.0 && !isnan(op1_d) && !isinf(op1_d)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_DZ);
                    }
                    res = fp_canon_f64(op1_d / vs2_d);
                    break;
                default: { /* 0x28..0x2F FMA */
                    uint64_t vd_b = vec_get_elem_u(ctx, vd, i, 8U);
                    bool is_macc = (f6 & 4U) != 0U;
                    uint64_t m1_b = op1_b;
                    uint64_t m2_b = is_macc ? vs2_b : vd_b;
                    uint64_t add_b = is_macc ? vd_b : vs2_b;
                    if (fp_is_snan_d(m1_b) || fp_is_snan_d(m2_b) || fp_is_snan_d(add_b)) {
                        csr_accrue_fflags(ctx, RV_FP_FLAG_NV);
                    }
                    bool neg_prod = (f6 & 1U) != 0U;
                    bool neg_add  = (((f6 >> 1) & 1U) ^ (f6 & 1U)) != 0U;
                    double a_d = bits_to_f64(neg_prod ? (m1_b ^ RV_SIGN_MASK_D) : m1_b);
                    double b_d = bits_to_f64(m2_b);
                    double c_d = bits_to_f64(neg_add ? (add_b ^ RV_SIGN_MASK_D) : add_b);
                    res = fp_canon_f64(fp_fma_f64(ctx, a_d, b_d, c_d, frm));
                    break;
                }
            }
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

static bool execute_op_v(rv64_cpu_t *ctx, uint32_t insn, uint64_t *trap_cause, uint64_t *trap_tval) {
#if RV_JIT_A64
    ctx->state_dirty |= RV_STATE_DIRTY_VEC | RV_STATE_DIRTY_FP;
#endif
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

    /* OPFVV (1), OPFVF (5) */
    if (f3 == 1U || f3 == 5U) {
        return execute_op_f(ctx, insn, f3 == 5U, f6, vm, vd, rs1, vs2, sew_shift, sew_bytes,
                            lmul_s, nreg, vl, vstart, trap_cause, trap_tval);
    }

    /* OPIVV (0), OPIVI (3), OPIVX (4) */
    if (f3 == 0U || f3 == 3U || f3 == 4U) {
        bool is_vv = (f3 == 0U);
        bool is_vi = (f3 == 3U);
        bool is_vx = (f3 == 4U);
        uint64_t simm5 = (uint64_t)(int64_t)sign_extend32(rs1, 5);
        uint64_t uimm5 = (uint64_t)rs1;
        uint64_t scalar = is_vx ? ctx->regs[rs1] : simm5;
        uint64_t sh_scalar = is_vx ? ctx->regs[rs1] : uimm5;

        /* Widening integer reductions (OPIVV only): vwredsumu.vs (0x30), vwredsum.vs (0x31) */
        if (is_vv && (f6 == 0x30U || f6 == 0x31U)) {
            if (sew_shift > 2U || vstart != 0U || !vec_aligned_group(vs2, nreg)) goto illegal;
            if (vl > 0U) {
                uint32_t wide_bytes = sew_bytes << 1;
                uint64_t acc = vec_get_elem_u(ctx, rs1, 0U, wide_bytes);
                for (uint32_t i = 0U; i < vl; i++) {
                    if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                    uint64_t elem = (f6 == 0x30U)
                        ? vec_get_elem_u(ctx, vs2, i, sew_bytes)
                        : (uint64_t)vec_get_elem_s(ctx, vs2, i, sew_bytes);
                    acc = vec_mask_sew(acc + elem, wide_bytes);
                }
                vec_set_elem(ctx, vd, 0U, wide_bytes, acc);
            }
            ctx->vstart = 0ULL;
            csr_mark_vector_dirty(ctx);
            return true;
        }

        if (f6 == 0x2CU || f6 == 0x2DU || f6 == 0x2EU || f6 == 0x2FU) { /* vnsrl / vnsra / vnclipu / vnclip */
            uint32_t wide_shift = sew_shift + 1U;
            int32_t wide_lmul = lmul_s + 1;
            if (wide_shift > 3U || wide_lmul > 3) goto illegal;
            uint32_t wide_nreg = (wide_lmul > 0) ? (1U << (uint32_t)wide_lmul) : 1U;
            uint32_t wide_bytes = 1U << wide_shift;
            uint32_t wide_mask = (wide_bytes << 3) - 1U;
            if (!vec_aligned_group(vd, nreg) || !vec_aligned_group(vs2, wide_nreg) ||
                (is_vv && !vec_aligned_group(rs1, nreg)) || (!vm && vd == 0U)) goto illegal;
            uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
            uint64_t max_u = (1ULL << sew_bits) - 1ULL;
            int64_t min_s = -(1LL << (sew_bits - 1U));
            int64_t max_s = (1LL << (sew_bits - 1U)) - 1LL;
            bool sat = false;
            uint64_t out[16];
            memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
            for (uint32_t i = vstart; i < vl; i++) {
                if (!vm && !vec_get_mask_bit(ctx, 0U, i)) continue;
                uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & wide_mask);
                uint64_t res;
                if (f6 == 0x2CU) {
                    res = vec_get_elem_u(ctx, vs2, i, wide_bytes) >> sh;
                } else if (f6 == 0x2DU) {
                    res = (uint64_t)(vec_get_elem_s(ctx, vs2, i, wide_bytes) >> sh);
                } else if (f6 == 0x2EU) { /* vnclipu */
                    uint64_t a_u = vec_get_elem_u(ctx, vs2, i, wide_bytes);
                    uint64_t v = (sh == 0U) ? a_u : ((a_u >> sh) + vec_vxrm_round_u64(a_u, sh, vxrm));
                    if (v > max_u) { res = max_u; sat = true; }
                    else { res = v; }
                } else { /* 0x2FU: vnclip */
                    int64_t a_s = vec_get_elem_s(ctx, vs2, i, wide_bytes);
                    int64_t v = (sh == 0U) ? a_s : ((a_s >> sh) + (int64_t)vec_vxrm_round_u64((uint64_t)a_s, sh, vxrm));
                    if (v > max_s) { res = (uint64_t)max_s; sat = true; }
                    else if (v < min_s) { res = (uint64_t)min_s; sat = true; }
                    else { res = (uint64_t)v; }
                }
                vec_buf_set_elem(out, i, sew_bytes, res);
            }
            memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
            if (sat) ctx->vcsr |= 1U;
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
        if ((f6 == 0x02U || f6 == 0x04U || f6 == 0x05U || f6 == 0x06U || f6 == 0x07U ||
             f6 == 0x22U || f6 == 0x23U || f6 == 0x27U) && is_vi) goto illegal;
        if (f6 == 0x03U && is_vv) goto illegal;
        if (f6 != 0x00U && f6 != 0x02U && f6 != 0x03U && f6 != 0x04U && f6 != 0x05U && f6 != 0x06U &&
            f6 != 0x07U && f6 != 0x09U && f6 != 0x0AU && f6 != 0x0BU &&
            f6 != 0x20U && f6 != 0x21U && f6 != 0x22U && f6 != 0x23U && f6 != 0x25U &&
            f6 != 0x27U && f6 != 0x28U && f6 != 0x29U && f6 != 0x2AU && f6 != 0x2BU) {
            goto illegal;
        }
        uint64_t out[16];
        memcpy(out, &ctx->vregs[vd << 1], (size_t)nreg * 16U);
        uint32_t sh_mask = sew_bits - 1U;
        uint32_t vxrm = (ctx->vcsr >> 1) & 0x3U;
        uint64_t max_u = (sew_bits == 64U) ? UINT64_MAX : ((1ULL << sew_bits) - 1ULL);
        int64_t min_s = (sew_bits == 64U) ? INT64_MIN : -(1LL << (sew_bits - 1U));
        int64_t max_s = (sew_bits == 64U) ? INT64_MAX : ((1LL << (sew_bits - 1U)) - 1LL);
        bool sat = false;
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
                case 0x20U: { /* vsaddu */
                    if (a_u > max_u - b_u) { res = max_u; sat = true; }
                    else { res = a_u + b_u; }
                    break;
                }
                case 0x21U: { /* vsadd */
                    if (sew_bits < 64U) {
                        int64_t sum = a_s + b_s;
                        if (sum > max_s) { res = (uint64_t)max_s; sat = true; }
                        else if (sum < min_s) { res = (uint64_t)min_s; sat = true; }
                        else { res = (uint64_t)sum; }
                    } else {
                        int64_t sum = (int64_t)((uint64_t)a_s + (uint64_t)b_s);
                        if (((a_s ^ sum) & (b_s ^ sum)) < 0) {
                            res = (a_s < 0) ? (uint64_t)INT64_MIN : (uint64_t)INT64_MAX;
                            sat = true;
                        } else {
                            res = (uint64_t)sum;
                        }
                    }
                    break;
                }
                case 0x22U: { /* vssubu */
                    if (a_u < b_u) { res = 0ULL; sat = true; }
                    else { res = a_u - b_u; }
                    break;
                }
                case 0x23U: { /* vssub */
                    if (sew_bits < 64U) {
                        int64_t diff = a_s - b_s;
                        if (diff > max_s) { res = (uint64_t)max_s; sat = true; }
                        else if (diff < min_s) { res = (uint64_t)min_s; sat = true; }
                        else { res = (uint64_t)diff; }
                    } else {
                        int64_t diff = (int64_t)((uint64_t)a_s - (uint64_t)b_s);
                        if (((a_s ^ b_s) & (a_s ^ diff)) < 0) {
                            res = (a_s < 0) ? (uint64_t)INT64_MIN : (uint64_t)INT64_MAX;
                            sat = true;
                        } else {
                            res = (uint64_t)diff;
                        }
                    }
                    break;
                }
                case 0x25U: {
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = a_u << sh;
                    break;
                }
                case 0x27U: { /* vsmul */
                    if (a_s == min_s && b_s == min_s) {
                        res = (uint64_t)max_s;
                        sat = true;
                    } else if (sew_bits < 64U) {
                        int64_t p = a_s * b_s;
                        uint32_t d = sew_bits - 1U;
                        res = (uint64_t)(p >> d) + vec_vxrm_round_u64((uint64_t)p, d, vxrm);
                    } else {
                        __int128 p = (__int128)a_s * (__int128)b_s;
                        uint64_t lo = (uint64_t)p;
                        uint64_t q = (uint64_t)((unsigned __int128)p >> 63);
                        uint64_t vd1 = (lo >> 62) & 1ULL;
                        uint64_t vd0 = (lo >> 63) & 1ULL;
                        bool sticky = (lo & ((1ULL << 62) - 1ULL)) != 0ULL;
                        res = q + vec_vxrm_round_bits(vd0, vd1, sticky, vxrm);
                    }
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
                case 0x2AU: { /* vssrl */
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (sh == 0U) ? a_u : ((a_u >> sh) + vec_vxrm_round_u64(a_u, sh, vxrm));
                    break;
                }
                case 0x2BU: { /* vssra */
                    uint32_t sh = (uint32_t)((is_vv ? vec_get_elem_u(ctx, rs1, i, sew_bytes) : sh_scalar) & sh_mask);
                    res = (sh == 0U) ? (uint64_t)a_s : ((uint64_t)(a_s >> sh) + vec_vxrm_round_u64((uint64_t)a_s, sh, vxrm));
                    break;
                }
                default: goto illegal;
            }
            vec_buf_set_elem(out, i, sew_bytes, res);
        }
        memcpy(&ctx->vregs[vd << 1], out, (size_t)nreg * 16U);
        if (sat) ctx->vcsr |= 1U;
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

        if (f6 >= 0x08U && f6 <= 0x0BU) { /* vaaddu, vaadd, vasubu, vasub */
            return execute_vec_avg(ctx, insn, false, f6, vm, vd, rs1, vs2, sew_bytes, nreg, vl, vstart, trap_cause, trap_tval);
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
        if (f6 >= 0x08U && f6 <= 0x0BU) { /* vaaddu.vx, vaadd.vx, vasubu.vx, vasub.vx */
            return execute_vec_avg(ctx, insn, true, f6, vm, vd, rs1, vs2, sew_bytes, nreg, vl, vstart, trap_cause, trap_tval);
        }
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

/* Shared by the interpreter and translated privileged-instruction exits. */
static bool execute_privileged(rv64_cpu_t *ctx, uint32_t insn, uint64_t *next_pc) {
    uint32_t f7 = insn >> 25, rd = (insn >> 7) & 31, rs1 = (insn >> 15) & 31;
    uint32_t rs2 = (insn >> 20) & 31;
    if (insn == 0x10200073U) { /* SRET */
        if (ctx->privilege < RV_PRIV_S) return false;
        uint64_t mstatus = ctx->mstatus;
        if (ctx->privilege == RV_PRIV_S && (mstatus & RV_MSTATUS_TSR) != 0ULL) return false;
        set_reservation_valid(ctx, 0);
        int spp = ((mstatus & RV_MSTATUS_SPP) != 0ULL) ? RV_PRIV_S : RV_PRIV_U;
        bool spie = (mstatus & RV_MSTATUS_SPIE) != 0ULL;
        uint64_t next_mstatus = (mstatus & ~(RV_MSTATUS_SIE | RV_MSTATUS_SPP | RV_MSTATUS_MPRV)) |
                                RV_MSTATUS_SPIE;
        if (spie) next_mstatus |= RV_MSTATUS_SIE;
        csr_set_mstatus(ctx, next_mstatus);
        ctx->privilege = spp;
        *next_pc = ctx->sepc;
    } else if (insn == 0x30200073U) { /* MRET */
        if (ctx->privilege != RV_PRIV_M) return false;
        set_reservation_valid(ctx, 0);
        uint64_t mstatus = ctx->mstatus;
        int mpp = (int)((mstatus & RV_MSTATUS_MPP_MASK) >> RV_MSTATUS_MPP_SHIFT);
        bool mpie = (mstatus & RV_MSTATUS_MPIE) != 0ULL;
        uint64_t next_mstatus = (mstatus & ~(RV_MSTATUS_MIE | RV_MSTATUS_MPP_MASK)) |
                                RV_MSTATUS_MPIE;
        if (mpie) next_mstatus |= RV_MSTATUS_MIE;
        if (mpp != RV_PRIV_M) next_mstatus &= ~RV_MSTATUS_MPRV;
        csr_set_mstatus(ctx, next_mstatus);
        ctx->privilege = mpp;
        *next_pc = ctx->mepc;
    } else if (f7 == 0x09U && rd == 0U) { /* SFENCE.VMA */
        if (ctx->privilege < RV_PRIV_S) return false;
        if (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TVM) != 0ULL) return false;
        bool all_asid = (rs2 == 0U);
        uint64_t asid = all_asid ? 0ULL : (ctx->regs[rs2] & 0xFFFFULL);
        if (rs1 == 0U) {
            if (all_asid) {
                tlb_flush(ctx);
            } else {
                rv64_tlb_flush_asid(ctx, asid);
            }
            rv64_jit_invalidate_va_cache(ctx);
        } else {
            uint64_t sf_va = ctx->regs[rs1];
            bool flushed_all = all_asid ? rv64_tlb_flush_va(ctx, sf_va)
                                        : rv64_tlb_flush_va_asid(ctx, sf_va, asid);
            if (flushed_all) {
                rv64_jit_invalidate_va_cache(ctx);
            } else {
                rv64_jit_invalidate_va_page(ctx, sf_va);
            }
        }
    } else return false;
    return true;
}
#if RV_JIT_A64
int64_t rv64_jit_helper_priv(rv64_cpu_t *ctx, uint64_t insn, uint64_t len, uint64_t retired) {
    uint64_t pc = ctx->pc + len;
    if (!execute_privileged(ctx, (uint32_t)insn, &pc))
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ILLEGAL_INSN, insn, retired);
    ctx->pc = pc;
    ctx->jit_flags_dirty = 1;
    ctx->jit_check_irq = 2;
    return retired + 1;
}
#endif


/* Zicboz cbo.zero: zero the aligned 64-byte cache block containing rs1.
 * Uses architectural store permission/translation and SMC notification so
 * zeroed code pages are invalidated just like ordinary stores. Non-RAM
 * targets raise a store access fault (CMOs on device memory are unspecified). */
static int execute_cbo_zero(rv64_cpu_t *ctx, uint32_t rs1, uint64_t next_pc,
                            uint64_t *trap_cause, uint64_t *trap_tval) {
    (void)next_pc;
    uint64_t base_va = ctx->regs[rs1] & ~(uint64_t)(RV_ZICBOZ_BLOCK_SIZE - 1U);
    bool xlate = needs_data_translation(ctx);
    rv64_machine_t *m = ctx->machine;
    for (uint32_t off = 0U; off < RV_ZICBOZ_BLOCK_SIZE; off += 8U) {
        uint64_t va = base_va + off;
        uint64_t pa = va;
        uint8_t *hp = NULL;
        if (xlate) {
            if (RV_UNLIKELY(!mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, trap_cause, trap_tval))) {
                return STEP_TRAP;
            }
        }
        if (m == NULL || !ram_in_bounds(ctx, pa, 8ULL) || (xlate && hp == NULL)) {
            *trap_cause = RV_CAUSE_STORE_ACCESS_FAULT;
            *trap_tval = va;
            return STEP_TRAP;
        }
        invalidate_reservation(ctx, pa, 8ULL);
        if (xlate) {
            write_le64(hp + (pa & 0xFFFULL), 0ULL);
        } else {
            ram_write_u64_off(ctx, pa - m->ram_base, 0ULL);
        }
        rv64_jit_smc_write_range(ctx, pa - m->ram_base, 8U);
    }
    return STEP_OK;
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
#if RV_JIT_A64
                ctx->state_dirty |= RV_STATE_DIRTY_FP;
#endif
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
        case 0x0F: { /* MISC-MEM (FENCE, FENCE.I, Zicboz cbo.zero) */
            if (f3 == 2U) {
                /* cbo.zero: funct12=0x004, rd=0, any rs1 */
                if ((insn >> 20) != 0x004U || rd != 0U) {
                    goto illegal;
                }
                int st = execute_cbo_zero(ctx, rs1, next_pc, trap_cause, trap_tval);
                if (st != STEP_OK) {
                    return st;
                }
                break;
            }
            if (f3 != 0U && f3 != 1U) {
                goto illegal;
            }
            if (ctx->num_harts > 1U) {
                if (f3 == 0U) {
                    uint32_t pred = (insn >> 24) & 0xFU;
                    uint32_t succ = (insn >> 20) & 0xFU;
                    /* Weakly ordered hosts also need load/load and store/store barriers. */
#if defined(__aarch64__)
                    if (pred && succ) {
#else
                    if ((pred & 5U) != 0U && (succ & 10U) != 0U) {
#endif
                        __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    }
                } else {
                    __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    (void)rv64_process_async_flags(ctx);
                }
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
                } else if (insn == 0x10500073U) { /* WFI */
                    if (ctx->privilege == RV_PRIV_U ||
                        (ctx->privilege == RV_PRIV_S && (ctx->mstatus & RV_MSTATUS_TW) != 0ULL)) {
                        goto illegal;
                    }
                    *out_next_pc = next_pc;
                    return STEP_WFI;
                } else if (!execute_privileged(ctx, insn, &next_pc)) {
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
        *out_half = ram_read_u16_off(ctx, pa - ctx->machine->ram_base);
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
        const rv64_machine_t *m = ctx->machine;
        uint64_t off = pc - m->ram_base;
        if (RV_LIKELY(m->ram_size >= 4ULL && off <= m->ram_size - 4ULL &&
                      (off & RV_RAM_PAGE_MASK) <= RV_RAM_PAGE_SIZE - 4U)) {
            const uint8_t *page = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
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
    uint64_t set_bits = 0ULL;
    uint64_t clr_bits = 0ULL;
    if (msip != 0) {
        set_bits |= RV_MIP_MSIP;
    } else {
        clr_bits |= RV_MIP_MSIP;
    }
    if (mtime >= mtimecmp) {
        set_bits |= RV_MIP_MTIP;
    } else {
        clr_bits |= RV_MIP_MTIP;
    }
    if (sbi_timer_armed) {
        if (mtime >= stimecmp) {
            set_bits |= RV_MIP_STIP;
        } else {
            clr_bits |= RV_MIP_STIP;
        }
    }
    rv64_mip_update_atomic(ctx, set_bits, clr_bits);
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

/* Native SHA-256 round-loop accelerator (AArch64 ARMv8 SHA2 / x86_64 SHA-NI). */
#if defined(__x86_64__) && defined(__linux__)
#include <cpuid.h>
bool rv64_host_has_sha2(void) {
    static int cached = -1;
    if (cached < 0) {
        unsigned int eax = 0U, ebx = 0U, ecx = 0U, edx = 0U;
        int ok = 0;
        if (__get_cpuid(1U, &eax, &ebx, &ecx, &edx) &&
            (ecx & (1U << 9)) != 0U &&          /* SSSE3 */
            (ecx & (1U << 19)) != 0U) {         /* SSE4.1 */
            eax = 0U; ebx = 0U; ecx = 0U; edx = 0U;
            if (__get_cpuid_count(7U, 0U, &eax, &ebx, &ecx, &edx) &&
                (ebx & (1U << 29)) != 0U) {     /* SHA-NI */
                ok = 1;
            }
        }
        cached = ok;
    }
    return cached != 0;
}
#elif defined(__aarch64__) && defined(__linux__)
bool rv64_host_has_sha2(void) {
    static int cached = -1;
    if (cached < 0) {
        unsigned long hwcap = getauxval(AT_HWCAP);
        cached = ((hwcap & (1UL << 6)) != 0UL) ? 1 : 0; /* HWCAP_SHA2 */
    }
    return cached != 0;
}
#elif defined(__aarch64__) && defined(__APPLE__)
bool rv64_host_has_sha2(void) {
    static int cached = -1;
    if (cached < 0) {
        int value = 0;
        size_t size = sizeof(value);
        cached = (sysctlbyname("hw.optional.armv8_2_sha2", &value, &size,
                               NULL, 0) == 0 && value != 0) ? 1 : 0;
    }
    return cached != 0;
}
#else
bool rv64_host_has_sha2(void) {
    return false;
}
#endif

#if defined(__aarch64__) || (defined(__x86_64__) && defined(__linux__))
#if defined(__aarch64__)
#include <arm_neon.h>
#else
#include <immintrin.h>
#endif
static inline uint32_t rv64_sha_ror32(uint32_t x, unsigned n) {
    return (x >> n) | (x << (32u - n));
}
typedef struct {
    uint64_t page;
    uint8_t *host; /* host address of page start */
} rv64_sha_page_t;
static inline bool rv64_sha_sext32_ok(uint64_t v) {
    return (int64_t)v == (int64_t)(int32_t)(uint32_t)v;
}
static bool rv64_sha_resolve_page(rv64_cpu_t *ctx, uint64_t page, rv64_sha_page_t *out) {
    if (ctx == NULL || ctx->machine == NULL || !ctx->softmmu_initialized) return false;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[ctx->softmmu_ctx_cur];
    int bank = softmmu_bank_index(ctx);
    uint32_t idx = (uint32_t)((page >> 12) & RV_SOFTMMU_MASK);
    rv64_softmmu_entry_t *e = &sc->r[bank][idx];
    uint64_t tag = __atomic_load_n(&e->tag, __ATOMIC_ACQUIRE);
    if (tag != page) {
        uint8_t *hp = rv64_softmmu_fill_r(ctx, page, page);
        if (hp == NULL || ctx->softmmu_fault_pending) {
            ctx->softmmu_fault_pending = 0U;
            return false;
        }
        tag = __atomic_load_n(&e->tag, __ATOMIC_ACQUIRE);
        if (tag != page) {
            ctx->softmmu_fault_pending = 0U;
            return false;
        }
    }
    uint64_t pa = sc->r_pa[bank][idx];
    rv64_machine_t *m = ctx->machine;
    if (pa < m->ram_base || pa - m->ram_base >= m->ram_size) {
        return false;
    }
    out->page = page;
    out->host = (uint8_t *)((uintptr_t)page + e->addend);
    return true;
}
static inline uint32_t rv64_sha_load32(const rv64_sha_page_t *pm, unsigned npm, uint64_t va) {
    uint64_t pg = va & ~0xFFFULL;
    for (unsigned i = 0; i < npm; ++i) {
        if (pm[i].page == pg) {
            uint32_t v = 0;
            memcpy(&v, pm[i].host + (va & 0xFFFULL), 4u);
            return v;
        }
    }
    return 0U; /* unreachable after validation */
}
/* Fast path for the common case where the 64-bit word pointer and the
 * stride-8 K pointer each stay within one guest page. K is stored in
 * consecutive 8-byte slots (low word = constant, high word unused). */
#if defined(__aarch64__)
__attribute__((target("+crypto")))
static void rv64_sha256_crypto_paged(uint32_t *st, const uint8_t *wp,
                                     const uint8_t *kp, uint32_t vec_rounds) {
    uint32x4_t abcd = vld1q_u32(st);
    uint32x4_t efgh = vld1q_u32(st + 4);
    for (uint32_t r = 0U; r < vec_rounds; r += 4U) {
        uint32x4_t wv;
        uint32x4_t k0, k1;
        memcpy(&wv, wp + (uint64_t)r * 4U, sizeof(wv));
        memcpy(&k0, kp + (uint64_t)r * 8U, sizeof(k0));
        memcpy(&k1, kp + (uint64_t)r * 8U + 16U, sizeof(k1));
        uint32x4_t kv = vuzp1q_u32(k0, k1);
        uint32x4_t wk = vaddq_u32(wv, kv);
        uint32x4_t next_abcd = vsha256hq_u32(abcd, efgh, wk);
        uint32x4_t next_efgh = vsha256h2q_u32(efgh, abcd, wk);
        abcd = next_abcd;
        efgh = next_efgh;
    }
    vst1q_u32(st, abcd);
    vst1q_u32(st + 4, efgh);
}
__attribute__((target("+crypto")))
static void rv64_sha256_crypto_buf(uint32_t *st, const uint32_t *w, const uint32_t *k,
                                   uint32_t vec_rounds) {
    uint32x4_t abcd = vld1q_u32(st);
    uint32x4_t efgh = vld1q_u32(st + 4);
    for (uint32_t r = 0U; r < vec_rounds; r += 4U) {
        uint32x4_t wk = vaddq_u32(vld1q_u32(w + r), vld1q_u32(k + r));
        uint32x4_t next_abcd = vsha256hq_u32(abcd, efgh, wk);
        uint32x4_t next_efgh = vsha256h2q_u32(efgh, abcd, wk);
        abcd = next_abcd;
        efgh = next_efgh;
    }
    vst1q_u32(st, abcd);
    vst1q_u32(st + 4, efgh);
}
#else /* __x86_64__ SHA-NI */
__attribute__((target("sha,ssse3")))
static void rv64_sha256_crypto_buf(uint32_t *st, const uint32_t *w, const uint32_t *k,
                                   uint32_t vec_rounds) {
    __m128i s0 = _mm_set_epi32((int)st[0], (int)st[1], (int)st[4], (int)st[5]);
    __m128i s1 = _mm_set_epi32((int)st[2], (int)st[3], (int)st[6], (int)st[7]);
    for (uint32_t r = 0U; r < vec_rounds; r += 4U) {
        __m128i wv = _mm_loadu_si128((const __m128i *)(const void *)(w + r));
        __m128i kv = _mm_loadu_si128((const __m128i *)(const void *)(k + r));
        __m128i wk = _mm_add_epi32(wv, kv);
        s1 = _mm_sha256rnds2_epu32(s1, s0, wk);
        wk = _mm_shuffle_epi32(wk, 0x0E);
        s0 = _mm_sha256rnds2_epu32(s0, s1, wk);
    }
    uint32_t t[8] __attribute__((aligned(16)));
    _mm_storeu_si128((__m128i *)(void *)t, s0);
    _mm_storeu_si128((__m128i *)(void *)(t + 4), s1);
    st[0] = t[3]; st[1] = t[2]; st[2] = t[7]; st[3] = t[6];
    st[4] = t[1]; st[5] = t[0]; st[6] = t[5]; st[7] = t[4];
}
__attribute__((target("sha,ssse3")))
static void rv64_sha256_crypto_paged(uint32_t *st, const uint8_t *wp,
                                     const uint8_t *kp, uint32_t vec_rounds) {
    __m128i s0 = _mm_set_epi32((int)st[0], (int)st[1], (int)st[4], (int)st[5]);
    __m128i s1 = _mm_set_epi32((int)st[2], (int)st[3], (int)st[6], (int)st[7]);
    for (uint32_t r = 0U; r < vec_rounds; r += 4U) {
        __m128i wv = _mm_loadu_si128((const __m128i *)(const void *)(wp + (uint64_t)r * 4U));
        __m128i k0 = _mm_loadu_si128((const __m128i *)(const void *)(kp + (uint64_t)r * 8U));
        __m128i k1 = _mm_loadu_si128((const __m128i *)(const void *)(kp + (uint64_t)r * 8U + 16U));
        __m128i kv = _mm_castps_si128(_mm_shuffle_ps(_mm_castsi128_ps(k0),
                                                     _mm_castsi128_ps(k1),
                                                     _MM_SHUFFLE(2, 0, 2, 0)));
        __m128i wk = _mm_add_epi32(wv, kv);
        s1 = _mm_sha256rnds2_epu32(s1, s0, wk);
        wk = _mm_shuffle_epi32(wk, 0x0E);
        s0 = _mm_sha256rnds2_epu32(s0, s1, wk);
    }
    uint32_t t[8] __attribute__((aligned(16)));
    _mm_storeu_si128((__m128i *)(void *)t, s0);
    _mm_storeu_si128((__m128i *)(void *)(t + 4), s1);
    st[0] = t[3]; st[1] = t[2]; st[2] = t[7]; st[3] = t[6];
    st[4] = t[1]; st[5] = t[0]; st[6] = t[5]; st[7] = t[4];
}
#endif
int64_t rv64_jit_sha256_rounds(rv64_cpu_t *ctx, uint64_t budget, uint64_t tb_count) {
    if (ctx == NULL || ctx->machine == NULL || tb_count == 0U) return 0;
#if defined(__x86_64__)
    if (!rv64_host_has_sha2()) return 0;
#endif
    uint64_t wptr = ctx->regs[12];
    uint64_t kptr = ctx->regs[19];
    uint64_t endp = ctx->regs[21];
    if (!rv64_sha_sext32_ok(ctx->regs[13]) || !rv64_sha_sext32_ok(ctx->regs[14]) ||
        !rv64_sha_sext32_ok(ctx->regs[10]) || !rv64_sha_sext32_ok(ctx->regs[20]) ||
        !rv64_sha_sext32_ok(ctx->regs[24]) || !rv64_sha_sext32_ok(ctx->regs[15]) ||
        !rv64_sha_sext32_ok(ctx->regs[28]) || !rv64_sha_sext32_ok(ctx->regs[23])) {
        return 0;
    }
    if ((wptr & 3ULL) != 0ULL || ((kptr + 4ULL) & 3ULL) != 0ULL) return 0;
    if (endp <= kptr || ((endp - kptr) & 7ULL) != 0ULL) return 0;
    uint64_t rounds = (endp - kptr) >> 3;
    if (rounds == 0U || rounds > 64U) return 0;
    uint64_t max_rounds = budget / tb_count;
    bool partial = max_rounds < rounds;
    uint64_t k_rounds = partial ? max_rounds : rounds;
    if (k_rounds < 8U) return 0;
    if (rounds > (UINT64_MAX / tb_count)) return 0;
    uint64_t w_start = wptr;
    uint64_t w_end = w_start + k_rounds * 4ULL;
    uint64_t k_start = kptr + 4ULL;
    uint64_t k_end = kptr + k_rounds * 8ULL;
    if (w_end < w_start || k_end < k_start) return 0;
    rv64_sha_page_t wp[2], kp[2];
    unsigned nwp = 0U, nkp = 0U;
    uint64_t w_first = w_start & ~0xFFFULL;
    uint64_t w_last = (w_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = w_first;; pg += 0x1000ULL) {
        if (nwp >= 2U) return 0;
        if (!rv64_sha_resolve_page(ctx, pg, &wp[nwp++])) return 0;
        if (pg == w_last) break;
        if (pg > w_last) return 0;
    }
    uint64_t k_first = k_start & ~0xFFFULL;
    uint64_t k_last = (k_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = k_first;; pg += 0x1000ULL) {
        if (nkp >= 2U) return 0;
        if (!rv64_sha_resolve_page(ctx, pg, &kp[nkp++])) return 0;
        if (pg == k_last) break;
        if (pg > k_last) return 0;
    }
    uint32_t wbuf[64] __attribute__((aligned(16)));
    uint32_t kbuf[64] __attribute__((aligned(16)));
    bool fast_page = (nwp == 1U && nkp == 1U);
    const uint8_t *wh = NULL, *kh = NULL;
    if (fast_page) {
        wh = wp[0].host + (w_start & 0xFFFULL);
        kh = kp[0].host + (k_start & 0xFFFULL);
    } else {
        for (uint32_t i = 0U; i < (uint32_t)k_rounds; ++i) {
            wbuf[i] = rv64_sha_load32(wp, nwp, w_start + (uint64_t)i * 4ULL);
            kbuf[i] = rv64_sha_load32(kp, nkp, k_start + (uint64_t)i * 8ULL);
        }
    }
    uint32_t st[8] __attribute__((aligned(16))) = {
        (uint32_t)ctx->regs[13], (uint32_t)ctx->regs[14],
        (uint32_t)ctx->regs[10], (uint32_t)ctx->regs[20],
        (uint32_t)ctx->regs[24], (uint32_t)ctx->regs[15],
        (uint32_t)ctx->regs[28], (uint32_t)ctx->regs[23]
    };
    uint32_t vec_rounds = ((uint32_t)k_rounds - 1U) & ~3U;
    if (vec_rounds != 0U) {
        if (fast_page) rv64_sha256_crypto_paged(st, wh, kh, vec_rounds);
        else rv64_sha256_crypto_buf(st, wbuf, kbuf, vec_rounds);
    }
    uint32_t a = st[0], b = st[1], c = st[2], d = st[3];
    uint32_t e = st[4], f = st[5], g = st[6], h = st[7];
    uint32_t t1_last = 0U;
    for (uint32_t i = vec_rounds; i < (uint32_t)k_rounds; ++i) {
        uint32_t wv, kv;
        if (fast_page) {
            memcpy(&wv, wh + (uint64_t)i * 4ULL, 4u);
            memcpy(&kv, kh + (uint64_t)i * 8ULL, 4u);
        } else {
            wv = wbuf[i];
            kv = kbuf[i];
        }
        uint32_t s1 = rv64_sha_ror32(e, 6) ^ rv64_sha_ror32(e, 11) ^ rv64_sha_ror32(e, 25);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + s1 + ch + kv + wv;
        uint32_t s0 = rv64_sha_ror32(a, 2) ^ rv64_sha_ror32(a, 13) ^ rv64_sha_ror32(a, 22);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = s0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
        t1_last = t1;
    }
    #define RV_SHA_OUT(r, v) do { ctx->regs[(r)] = (uint64_t)(int64_t)(int32_t)(uint32_t)(v); } while (0)
    RV_SHA_OUT(13, a);
    RV_SHA_OUT(14, b);
    RV_SHA_OUT(10, c);
    RV_SHA_OUT(11, d);
    RV_SHA_OUT(20, d);
    ctx->regs[12] = w_start + k_rounds * 4ULL;
    RV_SHA_OUT(15, f);
    RV_SHA_OUT(17, h);
    ctx->regs[19] = kptr + k_rounds * 8ULL;
    RV_SHA_OUT(22, t1_last);
    RV_SHA_OUT(23, h);
    RV_SHA_OUT(24, e);
    RV_SHA_OUT(28, g);
    #undef RV_SHA_OUT
    int64_t steps = (int64_t)(k_rounds * tb_count);
    return partial ? -steps : steps;
}
static bool rv64_sha_resolve_page_w(rv64_cpu_t *ctx, uint64_t page, rv64_sha_page_t *out) {
    if (ctx == NULL || ctx->machine == NULL || !ctx->softmmu_initialized || ctx->res_valid != 0) return false;
    rv64_softmmu_ctx_t *sc = &ctx->softmmu_ctx[ctx->softmmu_ctx_cur];
    int bank = softmmu_bank_index(ctx);
    uint32_t idx = (uint32_t)((page >> 12) & RV_SOFTMMU_MASK);
    rv64_softmmu_entry_t *e = &sc->w[bank][idx];
    uint64_t tag = __atomic_load_n(&e->tag, __ATOMIC_ACQUIRE);
    if (tag != page) {
        uint8_t *hp = rv64_softmmu_fill_w(ctx, page, page);
        if (hp == NULL || ctx->softmmu_fault_pending) {
            ctx->softmmu_fault_pending = 0U;
            return false;
        }
        tag = __atomic_load_n(&e->tag, __ATOMIC_ACQUIRE);
        if (tag != page) {
            ctx->softmmu_fault_pending = 0U;
            return false;
        }
    }
    uint64_t pa = sc->w_pa[bank][idx];
    rv64_machine_t *m = ctx->machine;
    if (pa < m->ram_base || pa - m->ram_base >= m->ram_size) return false;
    out->page = page;
    out->host = (uint8_t *)((uintptr_t)page + e->addend);
    return true;
}
static inline void rv64_sha_store32(const rv64_sha_page_t *pm, unsigned npm, uint64_t va, uint32_t v) {
    uint64_t pg = va & ~0xFFFULL;
    for (unsigned i = 0; i < npm; ++i) {
        if (pm[i].page == pg) {
            memcpy(pm[i].host + (va & 0xFFFULL), &v, 4u);
            return;
        }
    }
}
#if defined(__aarch64__)
__attribute__((target("+crypto")))
static void rv64_sha256_schedule_vector4(uint32_t *W, uint32_t chunks) {
    uint32x4_t w0 = vld1q_u32(W + 0);
    uint32x4_t w1 = vld1q_u32(W + 4);
    uint32x4_t w2 = vld1q_u32(W + 8);
    uint32x4_t w3 = vld1q_u32(W + 12);
    uint32_t off = 16U;
    for (uint32_t c = 0U; c < chunks; ++c) {
        uint32x4_t t0 = vsha256su0q_u32(w0, w1);
        w0 = vsha256su1q_u32(t0, w2, w3);
        vst1q_u32(W + off, w0);
        uint32x4_t t1 = vsha256su0q_u32(w1, w2);
        w1 = vsha256su1q_u32(t1, w3, w0);
        vst1q_u32(W + off + 4U, w1);
        uint32x4_t t2 = vsha256su0q_u32(w2, w3);
        w2 = vsha256su1q_u32(t2, w0, w1);
        vst1q_u32(W + off + 8U, w2);
        uint32x4_t t3 = vsha256su0q_u32(w3, w0);
        w3 = vsha256su1q_u32(t3, w1, w2);
        vst1q_u32(W + off + 12U, w3);
        off += 16U;
    }
}
#else /* __x86_64__ SHA-NI */
__attribute__((target("sha,ssse3")))
static void rv64_sha256_schedule_vector4(uint32_t *W, uint32_t chunks) {
    __m128i w0 = _mm_loadu_si128((const __m128i *)(const void *)(W + 0));
    __m128i w1 = _mm_loadu_si128((const __m128i *)(const void *)(W + 4));
    __m128i w2 = _mm_loadu_si128((const __m128i *)(const void *)(W + 8));
    __m128i w3 = _mm_loadu_si128((const __m128i *)(const void *)(W + 12));
    uint32_t off = 16U;
    for (uint32_t g = 0U; g < chunks; ++g) {
        for (int k = 0; k < 4; ++k) {
            __m128i n = _mm_sha256msg1_epu32(w0, w1);
            __m128i tmp = _mm_alignr_epi8(w3, w2, 4);
            n = _mm_add_epi32(n, tmp);
            n = _mm_sha256msg2_epu32(n, w3);
            _mm_storeu_si128((__m128i *)(void *)(W + off), n);
            off += 4U;
            w0 = w1; w1 = w2; w2 = w3; w3 = n;
        }
    }
}
#endif
int64_t rv64_jit_sha256_schedule(rv64_cpu_t *ctx, uint64_t budget, uint64_t tb_count) {
    if (ctx == NULL || ctx->machine == NULL || tb_count == 0U) return 0;
#if defined(__x86_64__)
    if (!rv64_host_has_sha2()) return 0;
#endif
    uint64_t p = ctx->regs[13];
    uint64_t endp = ctx->regs[16];
    if ((p & 3ULL) != 0ULL || endp <= p || ((endp - p) & 3ULL) != 0ULL) return 0;
    uint64_t rounds = (endp - p) >> 2;
    if (rounds == 0U || rounds > 48U) return 0;
    uint64_t max_rounds = budget / tb_count;
    bool partial = max_rounds < rounds;
    uint64_t k_rounds = partial ? max_rounds : rounds;
    if (k_rounds < 8U) return 0;
    if (rounds > (UINT64_MAX / tb_count)) return 0;
    uint64_t rd_len_words = (k_rounds + 14ULL > 16ULL) ? (k_rounds + 14ULL) : 16ULL;
    uint64_t rd_start = p;
    uint64_t rd_end = p + rd_len_words * 4ULL;
    uint64_t wr_start = p + 64ULL;
    uint64_t wr_end = p + (k_rounds + 16ULL) * 4ULL;
    if (rd_end < rd_start || wr_end < wr_start) return 0;
    rv64_sha_page_t rp[2], wp[2];
    unsigned nrp = 0U, nwp = 0U;
    uint64_t rfirst = rd_start & ~0xFFFULL;
    uint64_t rlast = (rd_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = rfirst;; pg += 0x1000ULL) {
        if (nrp >= 2U) return 0;
        if (!rv64_sha_resolve_page(ctx, pg, &rp[nrp++])) return 0;
        if (pg == rlast) break;
        if (pg > rlast) return 0;
    }
    uint64_t wfirst = wr_start & ~0xFFFULL;
    uint64_t wlast = (wr_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = wfirst;; pg += 0x1000ULL) {
        if (nwp >= 2U) return 0;
        if (!rv64_sha_resolve_page_w(ctx, pg, &wp[nwp++])) return 0;
        if (pg == wlast) break;
        if (pg > wlast) return 0;
    }
    uint32_t W[64] __attribute__((aligned(16)));
    memset(W, 0, sizeof(W));
    uint64_t rpage0 = p & ~0xFFFULL;
    bool r_single = ((p + 63ULL) & ~0xFFFULL) == rpage0;
    if (r_single) {
        for (unsigned i = 0; i < nrp; ++i) {
            if (rp[i].page == rpage0) {
                memcpy(W, rp[i].host + (p & 0xFFFULL), 64u);
                break;
            }
        }
    } else {
        for (uint32_t i = 0U; i < 16U; ++i)
            W[i] = rv64_sha_load32(rp, nrp, p + (uint64_t)i * 4ULL);
    }
    uint32_t full_groups = ((uint32_t)k_rounds / 4U) & ~3U;
    if (full_groups != 0U) rv64_sha256_schedule_vector4(W, full_groups / 4U);
    uint32_t done = full_groups * 4U;
    for (uint32_t i = done; i < (uint32_t)k_rounds; ++i) {
        uint32_t x = W[i + 14U];
        uint32_t y = W[i + 1U];
        uint32_t s1 = rv64_sha_ror32(x, 17) ^ rv64_sha_ror32(x, 19) ^ (x >> 10);
        uint32_t s0 = rv64_sha_ror32(y, 7) ^ rv64_sha_ror32(y, 18) ^ (y >> 3);
        W[i + 16U] = s1 + W[i + 9U] + s0 + W[i];
    }
    if (nwp == 1U) {
        uint8_t *dst = wp[0].host + (wr_start & 0xFFFULL);
        memcpy(dst, &W[16], (size_t)k_rounds * 4U);
    } else {
        for (uint32_t i = 0U; i < (uint32_t)k_rounds; ++i)
            rv64_sha_store32(wp, nwp, wr_start + (uint64_t)i * 4ULL, W[16U + i]);
    }
    /* Reproduce exact final guest temporary registers after the last loop body. */
    uint32_t last = (uint32_t)k_rounds - 1U;
    uint32_t a4 = W[last + 14U];
    uint32_t a5 = W[last + 1U];
    uint32_t s1a = a4 >> 17;
    uint32_t s1b = a4 << 15;
    uint32_t s1c = a4 >> 19;
    s1b += s1a;
    uint32_t s1d = a4 << 13;
    s1d += s1c;
    uint32_t sigma1 = (s1b ^ s1d) ^ (a4 >> 10);
    uint32_t x14 = sigma1 + (W[last] + W[last + 9U]);
    uint32_t t17 = a5 >> 18;
    uint32_t t10 = (a5 << 14) + t17;
    uint32_t t11 = ((a5 << 25) + (a5 >> 7)) ^ t10;
    uint32_t sum0 = (a5 >> 3) ^ t11;
    uint32_t x15 = sum0 + x14;
    #define RV_SHA_OUT(r, v) do { ctx->regs[(r)] = (uint64_t)(int64_t)(int32_t)(uint32_t)(v); } while (0)
    RV_SHA_OUT(10, t10);
    RV_SHA_OUT(11, t11);
    ctx->regs[13] = p + k_rounds * 4ULL;
    RV_SHA_OUT(14, x14);
    RV_SHA_OUT(15, x15);
    RV_SHA_OUT(17, t17);
    #undef RV_SHA_OUT
    int64_t sched_steps = (int64_t)(k_rounds * tb_count);
    return partial ? -sched_steps : sched_steps;
}
int64_t rv64_jit_sha256_loadswap(rv64_cpu_t *ctx, uint64_t budget, uint64_t tb_count, uint64_t tb_pc) {
    if (ctx == NULL || ctx->machine == NULL || tb_count != 4U) return 0;
    uint64_t s0 = ctx->regs[8];
    uint64_t s3 = ctx->regs[19];
    uint64_t s2 = ctx->regs[18];
    uint64_t s4 = ctx->regs[20];
    if ((s0 & 3ULL) != 0ULL || (s3 & 3ULL) != 0ULL) return 0;
    if ((s2 & 3ULL) != 0ULL || (s4 & 3ULL) != 0ULL || s4 <= s2) return 0;
    uint64_t words = (s4 - s2) >> 2;
    if (words == 0U || words > 64U) return 0;
    uint64_t steps = 4ULL + 20ULL * (words - 1ULL);
    if (steps > budget) return 0;
    uint64_t wr_start = s3 + s2;
    uint64_t wr_end = s3 + s4;
    if (wr_end < wr_start) return 0;
    uint64_t rd_start = 0ULL, rd_end = 0ULL;
    if (words > 1U) {
        rd_start = s0 + s2 + 4ULL;
        rd_end = s0 + s4;
        if (rd_end < rd_start) return 0;
    }
    rv64_sha_page_t rp[2], wp[2];
    unsigned nrp = 0U, nwp = 0U;
    uint64_t wfirst = wr_start & ~0xFFFULL;
    uint64_t wlast = (wr_end - 1ULL) & ~0xFFFULL;
    for (uint64_t pg = wfirst;; pg += 0x1000ULL) {
        if (nwp >= 2U) return 0;
        if (!rv64_sha_resolve_page_w(ctx, pg, &wp[nwp++])) return 0;
        if (pg == wlast) break;
        if (pg > wlast) return 0;
    }
    if (words > 1U) {
        uint64_t rfirst = rd_start & ~0xFFFULL;
        uint64_t rlast = (rd_end - 1ULL) & ~0xFFFULL;
        for (uint64_t pg = rfirst;; pg += 0x1000ULL) {
            if (nrp >= 2U) return 0;
            if (!rv64_sha_resolve_page(ctx, pg, &rp[nrp++])) return 0;
            if (pg == rlast) break;
            if (pg > rlast) return 0;
        }
    }
    uint8_t *wh = (nwp == 1U) ? (wp[0].host + (wr_start & 0xFFFULL)) : NULL;
    const uint8_t *rh = (words > 1U && nrp == 1U) ? (rp[0].host + (rd_start & 0xFFFULL)) : NULL;
    uint32_t first_val = (uint32_t)ctx->regs[10];
    uint32_t raw = first_val;
    uint32_t last_val = first_val;
    if (wh != NULL) {
        memcpy(wh, &first_val, 4u);
    } else {
        rv64_sha_store32(wp, nwp, wr_start, first_val);
    }
    for (uint64_t j = 1U; j < words; ++j) {
        if (rh != NULL) {
            memcpy(&raw, rh + (j - 1ULL) * 4ULL, 4u);
        } else {
            raw = rv64_sha_load32(rp, nrp, s0 + s2 + j * 4ULL);
        }
        uint32_t val = __builtin_bswap32(raw);
        last_val = val;
        if (wh != NULL) {
            memcpy(wh + j * 4ULL, &val, 4u);
        } else {
            rv64_sha_store32(wp, nwp, s3 + s2 + j * 4ULL, val);
        }
    }
    ctx->regs[18] = s4;
    ctx->regs[15] = s3 + s4 - 4ULL;
    if (words > 1U) {
        ctx->regs[1] = tb_pc;
        ctx->regs[10] = (uint64_t)(int64_t)(int32_t)last_val;
        ctx->regs[12] = (uint64_t)(int64_t)(int32_t)(raw << 24);
        ctx->regs[13] = 0x00ff0000ULL;
        ctx->regs[14] = (uint64_t)(((uint32_t)raw >> 8) & 0xff00U);
    }
    return (int64_t)steps;
}
#else
int64_t rv64_jit_sha256_rounds(rv64_cpu_t *ctx, uint64_t budget, uint64_t tb_count) {
    (void)ctx; (void)budget; (void)tb_count;
    return 0;
}
int64_t rv64_jit_sha256_schedule(rv64_cpu_t *ctx, uint64_t budget, uint64_t tb_count) {
    (void)ctx; (void)budget; (void)tb_count;
    return 0;
}
int64_t rv64_jit_sha256_loadswap(rv64_cpu_t *ctx, uint64_t budget, uint64_t tb_count, uint64_t tb_pc) {
    (void)ctx; (void)budget; (void)tb_count; (void)tb_pc;
    return 0;
}
#endif

/* Pattern-recognized guest memcpy/memset loop accelerator (single-hart RAM).
 * Metadata packing matches jit_mem_loop_meta(): tb_count | kind<<16 |
 * width_shift<<24 | dst<<32 | src<<40 | val_or_tmp<<48 | count<<56.
 * Returns positive retired steps on full completion, negative steps on a
 * budget-limited partial batch, or 0 to reject and let scalar code run. */
static const uint8_t rv64_memloop_zero_page[4096] = { 0 };
#define RV_MEMLOOP_MAX_ITERS 4096ULL
#define RV_MEMLOOP_MAX_PAGES 16U

int64_t rv64_jit_mem_loop(rv64_cpu_t *ctx, uint64_t budget, uint64_t meta) {
    if (ctx == NULL || ctx->machine == NULL) return 0;
    rv64_machine_t *m = ctx->machine;
    if (m->num_harts != 1U || ctx->res_valid != 0) return 0;
    if (!ctx->softmmu_initialized) return 0;
    if (ctx->privilege == RV_PRIV_M && (ctx->mstatus & RV_MSTATUS_MPRV) != 0ULL) return 0;
    uint32_t tb_count = (uint32_t)(meta & 0xFFFFULL);
    uint32_t kind = (uint32_t)((meta >> 16) & 0xFFULL);
    uint32_t shift = (uint32_t)((meta >> 24) & 0xFFULL);
    uint32_t dst_reg = (uint32_t)((meta >> 32) & 31ULL);
    uint32_t src_reg = (uint32_t)((meta >> 40) & 31ULL);
    uint32_t val_reg = (uint32_t)((meta >> 48) & 31ULL);
    uint32_t count_reg = (uint32_t)((meta >> 56) & 31ULL);
    if (tb_count == 0U || (kind != 1U && kind != 2U) || shift > 3U ||
        dst_reg == 0U || count_reg == 0U) {
        return 0;
    }
    uint64_t step = 1ULL << shift;
    uint64_t count = ctx->regs[count_reg];
    if ((int64_t)count <= 0) return 0;
    uint64_t max_iters = budget / tb_count;
    if (max_iters == 0ULL) return 0;
    uint64_t iters = count;
    if (iters > max_iters) iters = max_iters;
    if (iters > RV_MEMLOOP_MAX_ITERS) iters = RV_MEMLOOP_MAX_ITERS;
    if (iters < 4ULL) return 0;
    uint64_t dst_va = ctx->regs[dst_reg];
    uint64_t src_va = (kind == 2U) ? ctx->regs[src_reg] : 0ULL;
    if ((dst_va & (step - 1ULL)) != 0ULL || (kind == 2U && (src_va & (step - 1ULL)) != 0ULL)) {
        return 0;
    }
    uint64_t bytes = iters * step;
    if (bytes < iters || bytes > RV_MEMLOOP_MAX_ITERS * 8ULL) return 0;
    if (kind == 2U && dst_va < src_va + bytes && src_va < dst_va + bytes) {
        return 0; /* overlapping ranges fall back to exact forward scalar loop */
    }
    bool xlate = needs_data_translation(ctx);
    uint64_t dst_pa_page[RV_MEMLOOP_MAX_PAGES];
    uint64_t src_pa_page[RV_MEMLOOP_MAX_PAGES];
    uint8_t *dst_host[RV_MEMLOOP_MAX_PAGES];
    const uint8_t *src_host[RV_MEMLOOP_MAX_PAGES];
    uint64_t dst_start_page = dst_va & ~0xFFFULL;
    uint64_t dst_end_page = (dst_va + bytes - 1ULL) & ~0xFFFULL;
    uint32_t dst_pages = (uint32_t)(((dst_end_page - dst_start_page) >> 12) + 1ULL);
    uint64_t src_start_page = 0ULL;
    uint32_t src_pages = 0U;
    if (src_va != 0ULL) {
        src_start_page = src_va & ~0xFFFULL;
        uint64_t src_end_page = (src_va + bytes - 1ULL) & ~0xFFFULL;
        src_pages = (uint32_t)(((src_end_page - src_start_page) >> 12) + 1ULL);
    }
    if (dst_pages > RV_MEMLOOP_MAX_PAGES || src_pages > RV_MEMLOOP_MAX_PAGES) return 0;

    /* Pass 1: validate every page translation, RAM backing, and absence of JIT code. */
    for (uint32_t i = 0U; i < dst_pages; ++i) {
        uint64_t va = dst_start_page + ((uint64_t)i << 12);
        uint64_t pa = va;
        uint8_t *hp = NULL;
        uint64_t tc = 0ULL, tv = 0ULL;
        if (xlate && !mmu_translate(ctx, va, RV_ACC_STORE, &pa, &hp, &tc, &tv)) return 0;
        if (!ram_in_bounds(ctx, pa & ~0xFFFULL, 1ULL)) return 0;
        uint64_t off = (pa & ~0xFFFULL) - m->ram_base;
        uint32_t p4k = (uint32_t)(off >> 12);
        if (m->smc_code_page_4k != NULL && p4k < m->smc_code_page_4k_len &&
            __atomic_load_n(&m->smc_code_page_4k[p4k], __ATOMIC_ACQUIRE) != 0U) {
            return 0;
        }
        dst_pa_page[i] = pa & ~0xFFFULL;
    }
    if (kind == 2U) {
        for (uint32_t i = 0U; i < src_pages; ++i) {
            uint64_t va = src_start_page + ((uint64_t)i << 12);
            uint64_t pa = va;
            uint8_t *hp = NULL;
            uint64_t tc = 0ULL, tv = 0ULL;
            if (xlate && !mmu_translate(ctx, va, RV_ACC_LOAD, &pa, &hp, &tc, &tv)) return 0;
            if (!ram_in_bounds(ctx, pa & ~0xFFFULL, 1ULL)) return 0;
            src_pa_page[i] = pa & ~0xFFFULL;
        }
    }

    /* Pass 2: acquire host page pointers (allocating write pages; read pages may be zero). */
    for (uint32_t i = 0U; i < dst_pages; ++i) {
        uint64_t off = dst_pa_page[i] - m->ram_base;
        uint8_t *page64 = ram_get_or_alloc_page_m(m, ctx, (uint32_t)(off >> RV_RAM_PAGE_SHIFT));
        if (page64 == NULL) return 0;
        dst_host[i] = page64 + (off & RV_RAM_PAGE_MASK);
    }
    if (kind == 2U) {
        for (uint32_t i = 0U; i < src_pages; ++i) {
            uint64_t off = src_pa_page[i] - m->ram_base;
            uint8_t *page64 = __atomic_load_n(&m->pages[(uint32_t)(off >> RV_RAM_PAGE_SHIFT)], __ATOMIC_ACQUIRE);
            src_host[i] = (page64 != NULL) ? (page64 + (off & RV_RAM_PAGE_MASK))
                                           : rv64_memloop_zero_page;
        }
    }

    if (kind == 1U) {
        uint64_t v = ctx->regs[val_reg];
        uint8_t pat[8];
        uint32_t width = 1U << shift;
        for (uint32_t b = 0U; b < width; ++b) pat[b] = (uint8_t)(v >> (b * 8U));
        uint64_t cur = dst_va;
        uint64_t remaining = bytes;
        while (remaining > 0ULL) {
            uint32_t page_i = (uint32_t)(((cur & ~0xFFFULL) - dst_start_page) >> 12);
            uint32_t off = (uint32_t)(cur & 0xFFFULL);
            uint64_t chunk = 4096ULL - (uint64_t)off;
            if (chunk > remaining) chunk = remaining;
            uint8_t *dst = dst_host[page_i] + off;
            for (uint64_t k = 0ULL; k < chunk; k += width) {
                memcpy(dst + k, pat, width);
            }
            cur += chunk;
            remaining -= chunk;
        }
    } else {
        uint64_t src_cur = src_va;
        uint64_t dst_cur = dst_va;
        uint64_t remaining = bytes;
        while (remaining > 0ULL) {
            uint32_t si = (uint32_t)(((src_cur & ~0xFFFULL) - src_start_page) >> 12);
            uint32_t di = (uint32_t)(((dst_cur & ~0xFFFULL) - dst_start_page) >> 12);
            uint32_t so = (uint32_t)(src_cur & 0xFFFULL);
            uint32_t doff = (uint32_t)(dst_cur & 0xFFFULL);
            uint64_t chunk = 4096ULL - (uint64_t)so;
            uint64_t dchunk = 4096ULL - (uint64_t)doff;
            if (dchunk < chunk) chunk = dchunk;
            if (chunk > remaining) chunk = remaining;
            memcpy(dst_host[di] + doff, src_host[si] + so, (size_t)chunk);
            src_cur += chunk;
            dst_cur += chunk;
            remaining -= chunk;
        }
        uint64_t last_src = src_va + bytes - (1ULL << shift);
        uint32_t li = (uint32_t)(((last_src & ~0xFFFULL) - src_start_page) >> 12);
        uint32_t lo = (uint32_t)(last_src & 0xFFFULL);
        uint32_t width = 1U << shift;
        uint64_t last_val = 0ULL;
        for (uint32_t b = 0U; b < width; ++b) {
            last_val |= ((uint64_t)src_host[li][lo + b]) << (b * 8U);
        }
        if (val_reg != 0U) ctx->regs[val_reg] = last_val;
        ctx->regs[src_reg] = src_va + bytes;
    }
    ctx->regs[dst_reg] = dst_va + bytes;
    ctx->regs[count_reg] = count - iters;
    int64_t steps = (int64_t)(iters * (uint64_t)tb_count);
    return (iters == count) ? steps : -steps;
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
#if RV_JIT_A64
            ctx->state_dirty |= RV_STATE_DIRTY_FP;
#endif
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

static uint64_t rv64_clint_live_refresh_time(rv64_cpu_t *ctx, rv64_clint_live_t *clint);

int64_t rv64_jit_helper_ecall(rv64_cpu_t *ctx, uint64_t insn_len, uint64_t retired_before,
                             uint64_t r12_tb_start) {
    if (ctx->privilege == RV_PRIV_U) {
        return rv64_jit_helper_trap(ctx, RV_CAUSE_ECALL_U, 0ULL, retired_before);
    }
    if (ctx->privilege == RV_PRIV_S) {
        if (ctx->host_sbi_enabled != 0) {
            /* C-level bypass for high-frequency SBI queries and timer programming. */
            uint64_t eid = ctx->regs[17];
            uint64_t fid = ctx->regs[16];
            if (eid == 0x10ULL && fid <= 3ULL) {
                uint64_t value = 0ULL;
                if (fid == 0ULL) value = 0x02000000ULL;      /* SBI_SPEC_VERSION 2.0 */
                else if (fid == 1ULL) value = 0x4F435256ULL; /* "OCRV" */
                else if (fid == 2ULL) value = 0x00010000ULL; /* 1.0 */
                else {
                    uint64_t a0 = ctx->regs[10];
                    bool ok = (a0 <= 0x08ULL) ||
                              a0 == 0x10ULL || a0 == 0x54494D45ULL || a0 == 0x00735049ULL ||
                              a0 == 0x52464E43ULL || a0 == 0x0048534DULL ||
                              a0 == 0x53525354ULL || a0 == 0x4442434EULL ||
                              a0 == 0x00504D55ULL || a0 == 0x53555350ULL;
                    value = ok ? 1ULL : 0ULL;
                }
                ctx->regs[10] = 0ULL; /* SBI_SUCCESS */
                ctx->regs[11] = value;
                ctx->pc += insn_len;
                return (int64_t)(retired_before + 1ULL);
            }
            if (eid == 0x00ULL || (eid == 0x54494D45ULL && fid == 0ULL)) {
                rv64_clint_live_t *clint = ctx->jit_clint_live;
                if (clint != NULL && clint->has_clint) {
                    uint64_t target = ctx->regs[10];
                    int64_t r12_after = (int64_t)r12_tb_start - (int64_t)(retired_before + 1ULL);
                    rv64_clint_flush_steps(ctx, r12_after);
                    if (eid == 0x54494D45ULL) {
                        ctx->regs[10] = 0ULL;
                        ctx->regs[11] = 0ULL;
                    } else {
                        ctx->regs[10] = 0ULL;
                    }
                    ctx->pc += insn_len;
                    (void)rv64_clint_live_refresh_time(ctx, clint);
                    clint->stimecmp = target;
                    clint->sbi_timer_armed = true;
                    clint_sync_to_cpu(ctx, clint->mtime, clint->mtimecmp,
                                      clint->stimecmp, clint->sbi_timer_armed, clint->msip);
                    if ((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL) {
                        ctx->jit_check_irq = 1U;
                    }
                    return (int64_t)(retired_before + 1ULL);
                }
            }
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
    if ((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL) {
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

int64_t rv64_jit_helper_cbo_zero(rv64_cpu_t *ctx, uint64_t insn64, uint64_t packed_len_ret,
                                 uint64_t r12_tb_start) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t insn_len = (uint32_t)(packed_len_ret & 0xFFULL);
    uint64_t retired_before = packed_len_ret >> 8;
    int64_t r12_at_insn = (int64_t)r12_tb_start - (int64_t)retired_before;
    rv64_clint_flush_steps(ctx, r12_at_insn);
    uint32_t rs1 = (insn >> 15) & 0x1FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    int st = execute_cbo_zero(ctx, rs1, ctx->pc + insn_len, &tc, &tv);
    if (st != STEP_OK) {
        return rv64_jit_helper_trap(ctx, tc, tv, retired_before);
    }
    ctx->pc += (uint64_t)insn_len;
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

int64_t rv64_jit_helper_vec_slow(rv64_cpu_t *ctx, uint64_t insn64, uint64_t insn_len, uint64_t retired_before) {
    if (ctx->softmmu_fault_pending != 0U) {
        ctx->softmmu_fault_pending = 0U;
        return rv64_jit_helper_trap(ctx, ctx->softmmu_fault_cause, ctx->softmmu_fault_tval, retired_before);
    }
    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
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
    ctx->pc = ctx->pc + insn_len;
    return (int64_t)(retired_before + 1ULL);
}

int64_t rv64_jit_helper_vec_mid(rv64_cpu_t *ctx, uint64_t insn64) {
    uint32_t insn = (uint32_t)insn64;
    uint32_t op   = insn & 0x7FU;
    uint64_t tc = 0ULL;
    uint64_t tv = 0ULL;
    bool ok;
    if (op == 0x07U) {
        ok = execute_vector_load(ctx, insn, &tc, &tv);
    } else if (op == 0x27U) {
        uint64_t smc_before = (ctx->jit != NULL) ? ctx->jit->smc_gen : 0ULL;
        ok = execute_vector_store(ctx, insn, &tc, &tv);
        if (ok && ctx->jit != NULL && ctx->jit->smc_gen != smc_before) {
            return 2;
        }
    } else {
        ok = execute_op_v(ctx, insn, &tc, &tv);
    }
    if (RV_UNLIKELY(!ok)) {
        ctx->softmmu_fault_pending = 1U;
        ctx->softmmu_fault_cause = tc;
        ctx->softmmu_fault_tval = tv;
        return 1;
    }
    return 0;
}

static uint64_t rv64_clint_live_refresh_time(rv64_cpu_t *ctx, rv64_clint_live_t *clint) {
    uint64_t live = 0ULL;
    if (clint != NULL && clint->has_clint) {
        if (RV_LIKELY(rv_read_machine_live_mtime(ctx->machine, &live))) {
            if (live > clint->mtime) clint->mtime = live;
            return clint->mtime;
        }
        if (RV_LIKELY(ctx->mtime_live_wallclock != 0U)) {
            uint64_t now_ns = rv_host_monotonic_ns();
            uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
            live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
            if (live > clint->mtime) clint->mtime = live;
        }
        return clint->mtime;
    }
    if (ctx->mtime_live_wallclock != 0U) {
        uint64_t now_ns = rv_host_monotonic_ns();
        uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
        live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
        if (live > ctx->time_value) return live;
    }
    return ctx->time_value;
}

uint64_t rv64_jit_helper_rdtime(rv64_cpu_t *ctx) {
    rv64_clint_live_t *clint = ctx->jit_clint_live;
    if (RV_LIKELY(clint != NULL && clint->has_clint)) {
        uint64_t t = rv64_clint_live_refresh_time(ctx, clint);
        if (ctx->time_value != t) {
            clint_sync_to_cpu(ctx, t, clint->mtimecmp,
                              clint->stimecmp, clint->sbi_timer_armed, clint->msip);
        }
        return t;
    }
    return rv64_clint_live_refresh_time(ctx, clint);
}

uint64_t rv64_jit_helper_rdtime_at(rv64_cpu_t *ctx, uint64_t r12_at_insn) {
    rv64_clint_flush_steps(ctx, (int64_t)r12_at_insn);
    return rv64_jit_helper_rdtime(ctx);
}

RV_INLINE rv64_machine_t *handle_to_machine(jlong handle) {
    ocriscv_machine_t *wrapper = (ocriscv_machine_t *)(uintptr_t)handle;
    return wrapper != NULL ? wrapper->m : NULL;
}

/* ============================================================================
 * Direct file <-> guest RAM VirtIO fast path (preadv/pwritev iovec, no copy)
 * ========================================================================== */
#define RV_VIRTIO_FD_SLOTS 16
#define RV_VIRTIO_PATH_MAX 1024
#if !defined(_WIN32)
typedef struct {
    char path[RV_VIRTIO_PATH_MAX];
    int fd;
    uint8_t in_use;
    uint8_t read_only;
} rv_virtio_fd_entry_t;
static rv_virtio_fd_entry_t rv_virtio_fds[RV_VIRTIO_FD_SLOTS];
static volatile int rv_virtio_fd_lock = 0;
static const uint8_t rv_virtio_zero_page[65536];

static int rv_virtio_fd_acquire(const char *path, bool read_only) {
    if (path == NULL) return -1;
    size_t plen = strlen(path);
    if (plen == 0 || plen >= RV_VIRTIO_PATH_MAX) return -1;
    while (__atomic_exchange_n(&rv_virtio_fd_lock, 1, __ATOMIC_ACQUIRE) != 0) {}
    int slot = -1;
    for (int i = 0; i < (int)RV_VIRTIO_FD_SLOTS; i++) {
        if (rv_virtio_fds[i].in_use && rv_virtio_fds[i].read_only == (uint8_t)read_only &&
            strcmp(rv_virtio_fds[i].path, path) == 0) {
            slot = i;
            break;
        }
    }
    if (slot >= 0) {
        int fd = rv_virtio_fds[slot].fd;
        __atomic_store_n(&rv_virtio_fd_lock, 0, __ATOMIC_RELEASE);
        return fd;
    }
    for (int i = 0; i < (int)RV_VIRTIO_FD_SLOTS; i++) {
        if (!rv_virtio_fds[i].in_use) { slot = i; break; }
    }
    if (slot < 0) {
        slot = 0;
        if (rv_virtio_fds[slot].fd >= 0) close(rv_virtio_fds[slot].fd);
        rv_virtio_fds[slot].in_use = 0;
    }
    int fd = open(path, read_only ? O_RDONLY : O_RDWR);
    if (fd < 0) {
        rv_virtio_fds[slot].fd = -1;
        rv_virtio_fds[slot].in_use = 0;
        __atomic_store_n(&rv_virtio_fd_lock, 0, __ATOMIC_RELEASE);
        return -1;
    }
    memcpy(rv_virtio_fds[slot].path, path, plen);
    rv_virtio_fds[slot].path[plen] = '\0';
    rv_virtio_fds[slot].fd = fd;
    rv_virtio_fds[slot].read_only = (uint8_t)read_only;
    rv_virtio_fds[slot].in_use = 1;
    __atomic_store_n(&rv_virtio_fd_lock, 0, __ATOMIC_RELEASE);
    return fd;
}

static void rv_virtio_fd_release_path(const char *path) {
    if (path == NULL) return;
    while (__atomic_exchange_n(&rv_virtio_fd_lock, 1, __ATOMIC_ACQUIRE) != 0) {}
    for (int i = 0; i < (int)RV_VIRTIO_FD_SLOTS; i++) {
        if (rv_virtio_fds[i].in_use && strcmp(rv_virtio_fds[i].path, path) == 0) {
            if (rv_virtio_fds[i].fd >= 0) close(rv_virtio_fds[i].fd);
            rv_virtio_fds[i].fd = -1;
            rv_virtio_fds[i].in_use = 0;
        }
    }
    __atomic_store_n(&rv_virtio_fd_lock, 0, __ATOMIC_RELEASE);
}
#endif

#ifndef OCRISCV_NO_JNI
static jint rv_virtio_direct_flush(JNIEnv *env, jstring path) {
#if defined(_WIN32)
    (void)env; (void)path;
    return -2;
#else
    if (env == NULL || path == NULL) return -2;
    const char *cpath = (*env)->GetStringUTFChars(env, path, NULL);
    if (cpath == NULL) return -1;
    /* Open a private descriptor: async flushes run off-thread and must not race the
     * cached descriptor table used by pwritev/preadv or a concurrent backend close. */
    int fd = open(cpath, O_RDWR);
    (*env)->ReleaseStringUTFChars(env, path, cpath);
    if (fd < 0) return -2;
    int rc;
    do { rc = fdatasync(fd); } while (rc < 0 && errno == EINTR);
    int saved_errno = errno;
    close(fd);
    errno = saved_errno;
    return (rc == 0) ? 0 : -1;
#endif
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
static jint rv_virtio_direct_io(JNIEnv *env, jlong handle, jlong guest_addr, jint len,
                                jlong file_off, jstring path, jboolean read_only,
                                bool to_guest) {
#if defined(_WIN32)
    (void)env; (void)handle; (void)guest_addr; (void)len; (void)file_off;
    (void)path; (void)read_only; (void)to_guest;
    return -2;
#else
    if (env == NULL || path == NULL || len < 0) return -1;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) return -2;
    if ((uint64_t)guest_addr < m->ram_base ||
        (uint64_t)len > m->ram_size - ((uint64_t)guest_addr - m->ram_base)) {
        return -1;
    }
    const char *cpath = (*env)->GetStringUTFChars(env, path, NULL);
    if (cpath == NULL) return -1;
    int fd = rv_virtio_fd_acquire(cpath, read_only != 0);
    (*env)->ReleaseStringUTFChars(env, path, cpath);
    if (fd < 0) return -2;
    if (len == 0) return 0;

    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    uint64_t cur = (uint64_t)guest_addr;
    uint32_t remaining = (uint32_t)len;
    off_t off = (off_t)file_off;
    struct iovec group[64];
    while (remaining > 0U) {
        int cnt = 0;
        int group_bytes = 0;
        while (remaining > 0U && cnt < 64) {
            uint64_t ram_off = cur - m->ram_base;
            uint32_t page_idx = (uint32_t)(ram_off >> RV_RAM_PAGE_SHIFT);
            uint32_t page_off = (uint32_t)(ram_off & RV_RAM_PAGE_MASK);
            uint32_t chunk = RV_RAM_PAGE_SIZE - page_off;
            if (chunk > remaining) chunk = remaining;
            uint8_t *ptr;
            if (to_guest) {
                uint8_t *page = ram_get_or_alloc_page_m(m, single_ctx, page_idx);
                if (page == NULL) return -1;
                ptr = page + page_off;
            } else {
                uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
                ptr = (page != NULL) ? (page + page_off)
                                     : (uint8_t *)(uintptr_t)(rv_virtio_zero_page + page_off);
            }
            group[cnt].iov_base = ptr;
            group[cnt].iov_len = chunk;
            cnt++;
            group_bytes += (int)chunk;
            cur += chunk;
            remaining -= chunk;
        }
        int idx = 0;
        (void)group_bytes;
        while (idx < cnt) {
            ssize_t n;
            do {
                n = to_guest ? preadv(fd, group + idx, cnt - idx, off)
                             : pwritev(fd, group + idx, cnt - idx, off);
            } while (n < 0 && errno == EINTR);
            if (n < 0) return -1;
            if (n == 0) {
                if (!to_guest) return -1;
                for (int j = idx; j < cnt; j++) {
                    memset(group[j].iov_base, 0, group[j].iov_len);
                }
                idx = cnt;
                break;
            }
            off += (off_t)n;
            size_t adv = (size_t)n;
            while (idx < cnt && adv >= group[idx].iov_len) {
                adv -= group[idx].iov_len;
                idx++;
            }
            if (idx < cnt) {
                group[idx].iov_base = (uint8_t *)group[idx].iov_base + adv;
                group[idx].iov_len -= adv;
            }
        }
    }
    if (to_guest) {
        rv64_jit_smc_write_range_machine(m, (uint64_t)guest_addr - m->ram_base, (uint32_t)len);
    }
    return (jint)len;
#endif
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_virtioBlockRead(
    JNIEnv *env, jclass cls, jlong handle, jlong guestAddr, jint len,
    jlong fileOffset, jstring path, jboolean readOnly) {
    (void)cls;
    return rv_virtio_direct_io(env, handle, guestAddr, len, fileOffset, path, readOnly, true);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_virtioBlockWrite(
    JNIEnv *env, jclass cls, jlong handle, jlong guestAddr, jint len,
    jlong fileOffset, jstring path, jboolean readOnly) {
    (void)cls;
    return rv_virtio_direct_io(env, handle, guestAddr, len, fileOffset, path, readOnly, false);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_virtioBlockFlush(
    JNIEnv *env, jclass cls, jstring path) {
    (void)cls;
    return rv_virtio_direct_flush(env, path);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_virtioBlockClose(
    JNIEnv *env, jclass cls, jstring path) {
    (void)cls;
#if !defined(_WIN32)
    if (env == NULL || path == NULL) return;
    const char *cpath = (*env)->GetStringUTFChars(env, path, NULL);
    if (cpath != NULL) {
        rv_virtio_fd_release_path(cpath);
        (*env)->ReleaseStringUTFChars(env, path, cpath);
    }
#else
    (void)env; (void)path;
#endif
}
#endif /* OCRISCV_NO_JNI */

/* ============================================================================
 * JNI Bridge Functions (com.ocriscv.cpu.NativeCpuBridge)
 * ========================================================================== */

RV_INLINE rv64_cpu_t *handle_to_hart(jlong handle, jint hartId) {
    rv64_machine_t *m = handle_to_machine(handle);
    if (RV_UNLIKELY(m == NULL || hartId < 0 || (uint32_t)hartId >= m->num_harts)) {
        return NULL;
    }
    return m->harts[(uint32_t)hartId];
}

RV_INLINE rv64_cpu_t *handle_to_ctx(jlong handle) {
    rv64_machine_t *m = handle_to_machine(handle);
    return (m != NULL && m->num_harts > 0U) ? m->harts[0] : NULL;
}

static void destroy_machine(rv64_machine_t *m) {
    if (m == NULL) {
        return;
    }
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        rv64_cpu_t *hart = m->harts[h];
        if (hart != NULL) {
            rv64_jit_destroy(hart);
            softmmu_destroy(hart);
            free(hart);
            m->harts[h] = NULL;
        }
    }
    vram_destroy_m(m);
    pflash_destroy_all_m(m);
    ram_clear_m(m);
    free(m->pages);
    m->pages = NULL;
    free(m->smc_code_page_4k);
    m->smc_code_page_4k = NULL;
    free(m->fast_uart_tx_ring);
    m->fast_uart_tx_ring = NULL;
    free(m);
}

static rv64_machine_t *create_machine(uint64_t ramBase, uint64_t ramSize, uint32_t numHarts) {
    if (ramSize > RV_MAX_NATIVE_RAM_BYTES) {
        return NULL;
    }
    if (numHarts < 1U) {
        numHarts = 1U;
    }
    if (numHarts > RV_MAX_HARTS) {
        numHarts = RV_MAX_HARTS;
    }
    rv64_machine_t *m = (rv64_machine_t *)calloc(1U, sizeof(rv64_machine_t));
    if (m == NULL) {
        return NULL;
    }
    m->num_harts = numHarts;
    m->ram_base = ramBase;
    m->ram_size = ramSize;
    m->page_count = ram_page_count_for_size(ramSize);
    if (m->page_count > 0U) {
        m->pages = (uint8_t **)calloc(m->page_count, sizeof(uint8_t *));
        if (m->pages == NULL) {
            destroy_machine(m);
            return NULL;
        }
    }
    m->smc_code_page_4k_len = smc_page_count_for_size(ramSize);
    m->smc_code_page_4k = (uint8_t *)calloc(m->smc_code_page_4k_len, 1U);
    if (m->smc_code_page_4k == NULL) {
        destroy_machine(m);
        return NULL;
    }
    for (uint32_t h = 0U; h < numHarts; h++) {
        m->clint_mtimecmp[h] = UINT64_MAX;
        m->clint_stimecmp[h] = UINT64_MAX;
        rv64_cpu_t *hart = (rv64_cpu_t *)calloc(1U, sizeof(rv64_cpu_t));
        if (hart == NULL) {
            destroy_machine(m);
            return NULL;
        }
        hart->hart_id = h;
        hart->num_harts = numHarts;
        hart->hart_state = (h == 0U) ? RV_HART_STATE_STARTED : RV_HART_STATE_STOPPED;
        hart->machine = m;
        if (!softmmu_init(hart)) {
            softmmu_destroy(hart);
            free(hart);
            destroy_machine(m);
            return NULL;
        }
        hart->tlb_epoch = 1U;
        hart->time_value = 0ULL;
        hart->jit_enabled = 1;
        m->harts[h] = hart;
        cpu_reset(hart, ramBase);
    }
    return m;
}

static ocriscv_machine_t *wrap_ocriscv_machine(rv64_machine_t *m) {
    if (m == NULL) return NULL;
    ocriscv_machine_t *w = (ocriscv_machine_t *)calloc(1U, sizeof(*w));
    if (w == NULL) {
        destroy_machine(m);
        return NULL;
    }
    w->m = m;
    return w;
}

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_create(
    JNIEnv *env, jclass cls, jlong ramBase, jlong ramSize) {
    (void)env;
    (void)cls;
    if (ramSize < 0) {
        return 0;
    }
    return (jlong)(uintptr_t)wrap_ocriscv_machine(create_machine((uint64_t)ramBase, (uint64_t)ramSize, 1U));
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_createMachine(
    JNIEnv *env, jclass cls, jlong ramBase, jlong ramSize, jint numHarts) {
    (void)env;
    (void)cls;
    if (ramSize < 0 || numHarts < 1 || numHarts > (jint)RV_MAX_HARTS) {
        return 0;
    }
    return (jlong)(uintptr_t)wrap_ocriscv_machine(create_machine((uint64_t)ramBase, (uint64_t)ramSize, (uint32_t)numHarts));
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getNumHarts(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    return (m != NULL) ? (jint)m->num_harts : 0;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_destroy(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    ocriscv_destroy((ocriscv_machine_t *)(uintptr_t)handle);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_reset(
    JNIEnv *env, jclass cls, jlong handle, jlong entryPc) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    cpu_reset(ctx, (uint64_t)entryPc);
    jni_views_pack_csrs(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_resetHart(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlong entryPc) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return;
    }
    cpu_reset(ctx, (uint64_t)entryPc);
    jni_views_pack_csrs(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_clearRam(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return;
    }
    ram_clear_m(m);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_resizeRam(
    JNIEnv *env, jclass cls, jlong handle, jlong newSize) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || newSize < 0) {
        return;
    }
    ram_resize_m(m, (uint64_t)newSize);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getAllocatedPageCount(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || m->pages == NULL) {
        return 0;
    }
    jint count = 0;
    for (uint32_t i = 0; i < m->page_count; i++) {
        if (__atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE) != NULL) {
            count++;
        }
    }
    return count;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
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
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_flushHartTlb(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return;
    }
    tlb_flush(ctx);
    rv64_jit_invalidate_va_cache(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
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
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_flushHartJitCache(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return;
    }
    rv64_jit_flush(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRamByte(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || !ram_in_bounds_m(m, (uint64_t)physAddr, 1ULL)) {
        return 0;
    }
    uint8_t v = ram_read_u8_off_m(m, (uint64_t)physAddr - m->ram_base);
    return (jint)(int8_t)v;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRam16(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || !ram_in_bounds_m(m, (uint64_t)physAddr, 2ULL)) {
        return 0;
    }
    uint16_t v = ram_read_u16_off_m(m, (uint64_t)physAddr - m->ram_base);
    return (jint)(int16_t)v;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRam32(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || !ram_in_bounds_m(m, (uint64_t)physAddr, 4ULL)) {
        return 0;
    }
    uint32_t v = ram_read_u32_off_m(m, (uint64_t)physAddr - m->ram_base);
    return (jint)(int32_t)v;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRam64(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || !ram_in_bounds_m(m, (uint64_t)physAddr, 8ULL)) {
        return 0;
    }
    uint64_t v = ram_read_u64_off_m(m, (uint64_t)physAddr - m->ram_base);
    return (jlong)v;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRam8(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jint val) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || !ram_in_bounds_m(m, (uint64_t)physAddr, 1ULL)) {
        return;
    }
    ram_write_u8_off_m(m, (uint64_t)physAddr - m->ram_base, (uint8_t)val);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRam16(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jint val) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || !ram_in_bounds_m(m, (uint64_t)physAddr, 2ULL)) {
        return;
    }
    ram_write_u16_off_m(m, (uint64_t)physAddr - m->ram_base, (uint16_t)val);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRam32(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jint val) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || !ram_in_bounds_m(m, (uint64_t)physAddr, 4ULL)) {
        return;
    }
    ram_write_u32_off_m(m, (uint64_t)physAddr - m->ram_base, (uint32_t)val);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRam64(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jlong val) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || !ram_in_bounds_m(m, (uint64_t)physAddr, 8ULL)) {
        return;
    }
    ram_write_u64_off_m(m, (uint64_t)physAddr - m->ram_base, (uint64_t)val);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_readRamBytes(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jbyteArray dst, jint dstOff, jint len) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || dst == NULL || dstOff < 0 || len < 0) {
        return JNI_FALSE;
    }
    jsize dst_len = (*env)->GetArrayLength(env, dst);
    if (dstOff > dst_len || len > dst_len - dstOff) {
        return JNI_FALSE;
    }
    if (len == 0) {
        return JNI_TRUE;
    }
    if (!ram_in_bounds_m(m, (uint64_t)physAddr, (uint64_t)(uint32_t)len)) {
        return JNI_FALSE;
    }

    static const jbyte zero_chunk[4096] = { 0 };
    uint64_t cur = (uint64_t)physAddr - m->ram_base;
    uint32_t remaining = (uint32_t)len;
    jint cur_dst = dstOff;

    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        uint32_t chunk = RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;

        const uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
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
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_writeRamBytes(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jbyteArray src, jint srcOff, jint len) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || src == NULL || srcOff < 0 || len < 0) {
        return JNI_FALSE;
    }
    jsize src_len = (*env)->GetArrayLength(env, src);
    if (srcOff > src_len || len > src_len - srcOff) {
        return JNI_FALSE;
    }
    if (len == 0) {
        return JNI_TRUE;
    }
    if (!ram_in_bounds_m(m, (uint64_t)physAddr, (uint64_t)(uint32_t)len)) {
        return JNI_FALSE;
    }

    uint64_t cur = (uint64_t)physAddr - m->ram_base;
    uint32_t remaining = (uint32_t)len;
    jint cur_src = srcOff;
    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;

    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        uint32_t chunk = RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;

        uint8_t *page = ram_get_or_alloc_page_m(m, single_ctx, page_idx);
        if (page == NULL) {
            return JNI_FALSE;
        }
        (*env)->GetByteArrayRegion(env, src, cur_src, (jsize)chunk, (jbyte *)(page + page_off));
        cur += (uint64_t)chunk;
        cur_src += (jint)chunk;
        remaining -= chunk;
    }
    rv64_jit_smc_write_range_machine(m, (uint64_t)physAddr - m->ram_base, (uint32_t)len);
    return JNI_TRUE;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_zeroRamBytes(
    JNIEnv *env, jclass cls, jlong handle, jlong physAddr, jint len) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || len < 0) {
        return JNI_FALSE;
    }
    if (len == 0) {
        return JNI_TRUE;
    }
    if (!ram_in_bounds_m(m, (uint64_t)physAddr, (uint64_t)(uint32_t)len)) {
        return JNI_FALSE;
    }

    uint64_t cur = (uint64_t)physAddr - m->ram_base;
    uint32_t remaining = (uint32_t)len;
    bool freed_any = false;
    bool allow_free = (m->num_harts == 1U);

    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        uint32_t p_len = ram_page_length_m(m, page_idx);
        uint32_t chunk = p_len - page_off;
        if (chunk > remaining) chunk = remaining;

        uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
        if (page != NULL) {
            if (allow_free && page_off == 0U && chunk == p_len) {
                if (!ram_page_in_cow_m(m, page)) {
                    free(page);
                }
                m->pages[page_idx] = NULL;
                freed_any = true;
            } else {
                memset(page + page_off, 0, chunk);
            }
        }
        cur += (uint64_t)chunk;
        remaining -= chunk;
    }
    if (freed_any && m->harts[0] != NULL) {
        tlb_flush(m->harts[0]);
        rv64_jit_invalidate_va_cache(m->harts[0]);
    }
    rv64_jit_smc_write_range_machine(m, (uint64_t)physAddr - m->ram_base, (uint32_t)len);
    return JNI_TRUE;
}
#endif /* OCRISCV_NO_JNI */

static void apply_csrs_to_ctx(rv64_cpu_t *ctx, const jlong *cbuf, bool sync_mip) {
    ctx->pc                = (uint64_t)cbuf[0];
    ctx->privilege         = (int32_t)cbuf[1];
    ctx->host_sbi_enabled  = (cbuf[2] != 0) ? 1 : 0;
    set_reservation_valid(ctx, cbuf[3] != 0);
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
    if (sync_mip) {
        __atomic_store_n(&ctx->mip, (uint64_t)cbuf[17], __ATOMIC_RELEASE);
    }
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

static void pack_csrs_from_ctx(const rv64_cpu_t *ctx, jlong *cbuf) {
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
    cbuf[17] = (jlong)rv64_mip_load_atomic(ctx);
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
}

static void jni_views_pack_csrs(rv64_cpu_t *ctx) {
    if (ctx != NULL && ctx->jni_state_views_active != 0U) {
        pack_csrs_from_ctx(ctx, (jlong *)(void *)ctx->jni_csrs);
    }
}

static void jni_views_apply_csrs(rv64_cpu_t *ctx) {
    if (ctx == NULL || ctx->jni_state_views_active == 0U) {
        return;
    }
    uint64_t old_satp = ctx->satp;
    apply_csrs_to_ctx(ctx, (const jlong *)(const void *)ctx->jni_csrs,
                      ctx->num_harts <= 1U);
    if (ctx->satp != old_satp) {
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
}

#ifndef OCRISCV_NO_JNI
static void copy_cpu_regs_from_jni(
    JNIEnv *env, rv64_cpu_t *ctx, jlongArray regs, jlongArray fregs, jlongArray csrs, bool sync_mip) {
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
#if RV_JIT_A64
    ctx->state_dirty &= ~RV_STATE_DIRTY_FP;
#endif
    apply_csrs_to_ctx(ctx, cbuf, sync_mip);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
static void sync_state_to_native_core(
    JNIEnv *env, rv64_cpu_t *ctx, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    if (ctx == NULL || regs == NULL || fregs == NULL || csrs == NULL) {
        return;
    }

    copy_cpu_regs_from_jni(env, ctx, regs, fregs, csrs, true);
    /* In SMP mode, SC uses host CAS against lr_res_val which is not serialized across snapshots;
     * clearing res_valid on full state restore prevents false SC matches (RISC-V permits SC fail). */
    if (ctx->machine != NULL && ctx->machine->num_harts > 1U) {
        set_reservation_valid(ctx, 0);
        ctx->lr_res_val = 0ULL;
    }

    ctx->mmio_pending = 0;
    ctx->unhandled_trap_pending = 0;
    ctx->clint_insn_accum = 0U;
    ctx->jit_exec_steps = 0ULL;
    ctx->jit_fallback_steps = 0ULL;
    ctx->jit_vm_exit_steps = 0ULL;
    ctx->jit_exit_code = 0U;
    ctx->jit_tier_va = 0ULL;
    ctx->softmmu_fault_pending = 0U;
    tlb_flush(ctx);
    rv64_jit_flush(ctx);
    jni_views_pack_csrs(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncStateToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_state_to_native_core(env, handle_to_ctx(handle), regs, fregs, csrs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartStateToNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_state_to_native_core(env, handle_to_hart(handle, hartId), regs, fregs, csrs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
static void sync_cpu_regs_to_native_core(
    JNIEnv *env, rv64_cpu_t *ctx, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    if (ctx == NULL || regs == NULL || fregs == NULL || csrs == NULL) {
        return;
    }

    uint64_t old_satp = ctx->satp;
    copy_cpu_regs_from_jni(env, ctx, regs, fregs, csrs, ctx->num_harts <= 1U);

    ctx->mmio_pending = 0;
    ctx->unhandled_trap_pending = 0;
    if (ctx->satp != old_satp) {
        rv64_softmmu_on_satp_change(ctx);
        rv64_jit_on_satp_change(ctx);
    }
    jni_views_pack_csrs(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncCpuRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_cpu_regs_to_native_core(env, handle_to_ctx(handle), regs, fregs, csrs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartCpuRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_cpu_regs_to_native_core(env, handle_to_hart(handle, hartId), regs, fregs, csrs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
static void sync_state_from_native_core(
    JNIEnv *env, rv64_cpu_t *ctx, jlongArray regs, jlongArray fregs, jlongArray csrs) {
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
#if RV_JIT_A64
    bool copy_fp = (ctx->state_dirty & RV_STATE_DIRTY_FP) != 0U;
    if (copy_fp) {
        for (int i = 0; i < 32; i++) {
            fbuf[i] = (jlong)ctx->fregs[i];
        }
        ctx->state_dirty &= ~RV_STATE_DIRTY_FP;
    }
#else
    bool copy_fp = true;
    for (int i = 0; i < 32; i++) {
        fbuf[i] = (jlong)ctx->fregs[i];
    }
#endif

    pack_csrs_from_ctx(ctx, cbuf);

    (*env)->SetLongArrayRegion(env, regs, 0, 32, rbuf);
    if (copy_fp) {
        (*env)->SetLongArrayRegion(env, fregs, 0, 32, fbuf);
    }
    (*env)->SetLongArrayRegion(env, csrs, 0, RV_CSR_ARRAY_LEN, cbuf);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncStateFromNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_state_from_native_core(env, handle_to_ctx(handle), regs, fregs, csrs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartStateFromNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_state_from_native_core(env, handle_to_hart(handle, hartId), regs, fregs, csrs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
static void sync_vregs_to_native_core(JNIEnv *env, rv64_cpu_t *ctx, jlongArray vregs) {
    if (ctx == NULL || vregs == NULL) {
        return;
    }
    jlong vbuf[RV_VREG_LONGS];
    (*env)->GetLongArrayRegion(env, vregs, 0, RV_VREG_LONGS, vbuf);
    for (uint32_t i = 0U; i < RV_VREG_LONGS; i++) {
        ctx->vregs[i] = (uint64_t)vbuf[i];
    }
#if RV_JIT_A64
    ctx->state_dirty &= ~RV_STATE_DIRTY_VEC;
#endif
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncVectorRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray vregs) {
    (void)cls;
    sync_vregs_to_native_core(env, handle_to_ctx(handle), vregs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartVectorRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray vregs) {
    (void)cls;
    sync_vregs_to_native_core(env, handle_to_hart(handle, hartId), vregs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
static void sync_vregs_from_native_core(JNIEnv *env, rv64_cpu_t *ctx, jlongArray vregs) {
    if (ctx == NULL || vregs == NULL) {
        return;
    }
#if RV_JIT_A64
    if ((ctx->state_dirty & RV_STATE_DIRTY_VEC) == 0U) {
        return;
    }
    ctx->state_dirty &= ~RV_STATE_DIRTY_VEC;
#endif
    jlong vbuf[RV_VREG_LONGS];
    for (uint32_t i = 0U; i < RV_VREG_LONGS; i++) {
        vbuf[i] = (jlong)ctx->vregs[i];
    }
    (*env)->SetLongArrayRegion(env, vregs, 0, RV_VREG_LONGS, vbuf);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncVectorRegsFromNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray vregs) {
    (void)cls;
    sync_vregs_from_native_core(env, handle_to_ctx(handle), vregs);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartVectorRegsFromNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray vregs) {
    (void)cls;
    sync_vregs_from_native_core(env, handle_to_hart(handle, hartId), vregs);
}
#endif /* OCRISCV_NO_JNI */

/* ============================================================================
 * Zero-copy DirectByteBuffer state views (native rv64_cpu_t is single source).
 * Java writes/reads native register arrays and the contiguous CSR mirror in
 * place; only tiny status/CRC-style projector calls cross JNI.
 * ========================================================================== */

#ifndef OCRISCV_NO_JNI
static jobject make_state_view(JNIEnv *env, const void *ptr, jlong bytes) {
    if (env == NULL || ptr == NULL || bytes <= 0) {
        return NULL;
    }
    return (*env)->NewDirectByteBuffer(env, (void *)(uintptr_t)ptr, bytes);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jobject JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartRegsView(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    return make_state_view(env, ctx ? (const void *)ctx->regs : NULL,
                           (jlong)(sizeof(ctx->regs)));
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jobject JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartFregsView(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    return make_state_view(env, ctx ? (const void *)ctx->fregs : NULL,
                           (jlong)(sizeof(ctx->fregs)));
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jobject JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartVregsView(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    return make_state_view(env, ctx ? (const void *)ctx->vregs : NULL,
                           (jlong)(sizeof(ctx->vregs)));
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jobject JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartCsrsView(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx != NULL) {
        pack_csrs_from_ctx(ctx, (jlong *)(void *)ctx->jni_csrs);
        ctx->jni_state_views_active = 1U;
    }
    return make_state_view(env, ctx ? (const void *)ctx->jni_csrs : NULL,
                           (jlong)(sizeof(ctx->jni_csrs)));
}
#endif /* OCRISCV_NO_JNI */

static void sync_direct_state_to_native_core(rv64_cpu_t *ctx, bool full) {
    if (ctx == NULL) {
        return;
    }
    uint64_t old_satp = ctx->satp;
    ctx->regs[0] = 0ULL;
#if RV_JIT_A64
    ctx->state_dirty &= ~(RV_STATE_DIRTY_FP | RV_STATE_DIRTY_VEC);
#endif
    apply_csrs_to_ctx(ctx, (const jlong *)(const void *)ctx->jni_csrs,
                      full || ctx->num_harts <= 1U);
    if (full) {
        /* In SMP mode, SC uses host CAS against lr_res_val which is not serialized across
         * snapshots; clear it on full restore (RISC-V permits SC fail). */
        if (ctx->machine != NULL && ctx->machine->num_harts > 1U) {
            set_reservation_valid(ctx, 0);
            ctx->lr_res_val = 0ULL;
        }
        ctx->mmio_pending = 0;
        ctx->unhandled_trap_pending = 0;
        ctx->clint_insn_accum = 0U;
        ctx->jit_exec_steps = 0ULL;
        ctx->jit_fallback_steps = 0ULL;
        ctx->jit_vm_exit_steps = 0ULL;
        ctx->jit_exit_code = 0U;
        ctx->jit_tier_va = 0ULL;
        ctx->softmmu_fault_pending = 0U;
        tlb_flush(ctx);
        rv64_jit_flush(ctx);
    } else {
        ctx->mmio_pending = 0;
        ctx->unhandled_trap_pending = 0;
        if (ctx->satp != old_satp) {
            rv64_softmmu_on_satp_change(ctx);
            rv64_jit_on_satp_change(ctx);
        }
    }
    jni_views_pack_csrs(ctx);
}

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartStateToNativeDirect(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jboolean full) {
    (void)env;
    (void)cls;
    sync_direct_state_to_native_core(handle_to_hart(handle, hartId), full != JNI_FALSE);
}
#endif /* OCRISCV_NO_JNI */

static jlong sync_direct_state_from_native_core(rv64_cpu_t *ctx, bool pull_fp, bool pull_vec) {
    if (ctx == NULL) {
        return 0;
    }
    pack_csrs_from_ctx(ctx, (jlong *)(void *)ctx->jni_csrs);
    uint32_t dirty = ctx->state_dirty;
#if RV_JIT_A64
    if ((dirty & RV_STATE_DIRTY_FP) != 0U && pull_fp) {
        ctx->state_dirty &= ~RV_STATE_DIRTY_FP;
    }
    if ((dirty & RV_STATE_DIRTY_VEC) != 0U && pull_vec) {
        ctx->state_dirty &= ~RV_STATE_DIRTY_VEC;
    }
#else
    (void)pull_fp;
    (void)pull_vec;
#endif
    return (jlong)dirty;
}

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartStateFromNativeDirect(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jboolean pullFp, jboolean pullVec) {
    (void)env;
    (void)cls;
    return sync_direct_state_from_native_core(handle_to_hart(handle, hartId),
                                              pullFp != JNI_FALSE, pullVec != JNI_FALSE);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_exportRamSparse(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return NULL;
    }

    uint32_t non_null = 0U;
    uint64_t total_bytes = 4ULL;
    if (m->pages != NULL) {
        for (uint32_t i = 0; i < m->page_count; i++) {
            if (m->pages[i] != NULL) {
                non_null++;
                total_bytes += 8ULL + (uint64_t)ram_page_length_m(m, i);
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
    if (m->pages != NULL) {
        for (uint32_t i = 0; i < m->page_count; i++) {
            if (m->pages[i] != NULL) {
                uint32_t plen = ram_page_length_m(m, i);
                write_be32(hdr, i);
                write_be32(hdr + 4, plen);
                (*env)->SetByteArrayRegion(env, out, pos, 8, (const jbyte *)hdr);
                pos += 8;
                (*env)->SetByteArrayRegion(env, out, pos, (jsize)plen, (const jbyte *)m->pages[i]);
                pos += (jsize)plen;
            }
        }
    }

    return out;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_importRamSparse(
    JNIEnv *env, jclass cls, jlong handle, jbyteArray blob) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || blob == NULL) {
        return;
    }

    jsize blob_len = (*env)->GetArrayLength(env, blob);
    if (blob_len < 4) {
        ram_clear_m(m);
        return;
    }

    ram_clear_m(m);

    uint8_t hdr[8];
    (*env)->GetByteArrayRegion(env, blob, 0, 4, (jbyte *)hdr);
    int32_t page_count = (int32_t)read_be32(hdr);
    if (page_count < 0 || (uint32_t)page_count > m->page_count) {
        return;
    }

    jsize pos = 4;
    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    for (int32_t k = 0; k < page_count; k++) {
        if (pos > blob_len - 8) {
            ram_clear_m(m);
            return;
        }
        (*env)->GetByteArrayRegion(env, blob, pos, 8, (jbyte *)hdr);
        pos += 8;
        int32_t page_idx = (int32_t)read_be32(hdr);
        int32_t page_len = (int32_t)read_be32(hdr + 4);
        if (page_idx < 0 || (uint32_t)page_idx >= m->page_count ||
            page_len < 0 || (uint32_t)page_len > RV_RAM_PAGE_SIZE ||
            pos > blob_len - page_len) {
            ram_clear_m(m);
            return;
        }
        uint8_t *page = ram_get_or_alloc_page_m(m, single_ctx, (uint32_t)page_idx);
        if (page == NULL) {
            ram_clear_m(m);
            return;
        }
        uint32_t expected_len = ram_page_length_m(m, (uint32_t)page_idx);
        uint32_t copy_len = ((uint32_t)page_len < expected_len) ? (uint32_t)page_len : expected_len;
        if (copy_len > 0U) {
            (*env)->GetByteArrayRegion(env, blob, pos, (jsize)copy_len, (jbyte *)page);
        }
        pos += page_len;
    }
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL) {
            tlb_flush(m->harts[h]);
        }
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
static void run_slice_write_out_meta(JNIEnv *env, jlongArray outMeta, const jlong out[14]) {
    if (outMeta == NULL) {
        return;
    }
    jsize len = (*env)->GetArrayLength(env, outMeta);
    if (len <= 0) {
        return;
    }
    jsize n = (len < 14) ? len : 14;
    (*env)->SetLongArrayRegion(env, outMeta, 0, n, out);
}
#endif /* OCRISCV_NO_JNI */

static inline jlong slice_state_dirty_out(const rv64_cpu_t *ctx) {
#if RV_JIT_A64
    return (jlong)(ctx->state_dirty | RV_STATE_DIRTY_VALID);
#else
    (void)ctx;
    return 0;
#endif
}

static jint run_hart_slice_core_raw(
    rv64_cpu_t *ctx, jint maxSteps, const jlong *cparams, jlong out[14]) {
    if (out == NULL) {
        return RV_EXIT_BUDGET;
    }
    for (int i = 0; i < 14; ++i) {
        out[i] = 0;
    }

    if (ctx == NULL) {
        return RV_EXIT_BUDGET;
    }

    rv64_machine_t *m = ctx->machine;
    bool has_clint = (cparams != NULL);
    bool live_wallclock = false;
    uint64_t mtime = ctx->time_value;
    uint64_t mtimecmp = UINT64_MAX;
    uint64_t stimecmp = UINT64_MAX;
    bool sbi_timer_armed = false;
    int msip = 0;
    uint64_t ticks_per_256 = 0ULL;

    if (has_clint) {
        mtime           = (uint64_t)cparams[0];
        mtimecmp        = (uint64_t)cparams[1];
        stimecmp        = (uint64_t)cparams[2];
        sbi_timer_armed = (cparams[3] != 0);
        msip            = (int)(cparams[4] & 1LL);
        if (cparams[5] == -1LL) {
            live_wallclock = true;
            ticks_per_256 = 0ULL;
            uint64_t live = 0ULL;
            if (rv_read_machine_live_mtime(m, &live)) {
                if (live > mtime) {
                    mtime = live;
                }
                /* Keep ctx->mtime_live_wallclock = 1U so JIT CSR_TIME calls rv64_jit_helper_rdtime! */
                ctx->mtime_anchor_ns = rv_host_monotonic_ns();
                ctx->mtime_anchor_val = mtime;
                ctx->mtime_live_wallclock = 1U;
            } else {
                ctx->mtime_anchor_ns = rv_host_monotonic_ns();
                ctx->mtime_anchor_val = mtime;
                ctx->mtime_live_wallclock = 1U;
            }
        } else {
            ticks_per_256 = (cparams[5] > 0) ? (uint64_t)cparams[5] : 0ULL;
            ctx->mtime_live_wallclock = 0U;
        }
        if (ticks_per_256 != 0ULL && m != NULL &&
            __atomic_load_n(&m->io_time_hold, __ATOMIC_ACQUIRE) != 0U) {
            ticks_per_256 = 0ULL;
        }
        while (RV_UNLIKELY(ctx->clint_insn_accum >= 256U)) {
            ctx->clint_insn_accum -= 256U;
            mtime += ticks_per_256;
        }
        clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
    } else {
        ctx->mtime_live_wallclock = 0U;
    }

    if (RV_UNLIKELY(ctx->unhandled_trap_pending != 0)) {
        ctx->unhandled_trap_pending = 0;
        ctx->mtime_live_wallclock = 0U;
        out[0] = RV_EXIT_UNHANDLED_TRAP;
        out[1] = 0;
        out[2] = (jlong)ctx->last_trap_cause;
        out[3] = (jlong)ctx->last_trap_tval;
        out[7] = (jlong)mtime;
        out[8] = (jlong)rv64_mip_load_atomic(ctx);
        out[12] = (m != NULL && __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
        out[13] = slice_state_dirty_out(ctx);
        return RV_EXIT_UNHANDLED_TRAP;
    }

    if (ctx->machine != NULL && ctx->machine->num_harts > 1U) {
        uint32_t qspins = 0U;
        while (__atomic_load_n(&ctx->machine->jit_qsbr_active, __ATOMIC_ACQUIRE) != 0U) {
            uint64_t ep = __atomic_load_n(&ctx->machine->jit_qsbr_epoch, __ATOMIC_ACQUIRE);
            __atomic_store_n(&ctx->machine->jit_qs_epoch[ctx->hart_id], ep, __ATOMIC_RELEASE);
            if (++qspins >= 64U) {
                rv_thread_yield();
                qspins = 0U;
            }
        }
    }
    __atomic_store_n(&ctx->in_slice, 1U, __ATOMIC_SEQ_CST);

    if (RV_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
        if (rv64_process_async_flags(ctx)) {
            __atomic_store_n(&ctx->in_slice, 0U, __ATOMIC_SEQ_CST);
            ctx->mtime_live_wallclock = 0U;
            out[0] = RV_EXIT_BUDGET;
            out[1] = 0;
            out[7] = (jlong)(has_clint ? mtime : ctx->time_value);
            out[8] = (jlong)rv64_mip_load_atomic(ctx);
            out[12] = (m != NULL && __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
            out[13] = slice_state_dirty_out(ctx);
            return RV_EXIT_BUDGET;
        }
    }

    int32_t steps = 0;
    uint32_t clint_accum = ctx->clint_insn_accum;
    int32_t exit_code = RV_EXIT_BUDGET;
    bool sbi_timer_dirty = false;
    ctx->jit_clint_ticking = (has_clint && ticks_per_256 > 0ULL) ? 1U : 0U;

    while (steps < maxSteps) {
        if (RV_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
            if (rv64_process_async_flags(ctx)) {
                break;
            }
        }
        if (live_wallclock) {
            uint64_t live = 0ULL;
            if (!rv_read_machine_live_mtime(m, &live)) {
                uint64_t now_ns = rv_host_monotonic_ns();
                uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
                live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
            }
            if (live > mtime) {
                mtime = live;
                clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
            }
        }
        /* 1. Pending interrupt check */
        if (RV_UNLIKELY((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL)) {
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
                    if (clint_live.stimecmp != stimecmp || clint_live.sbi_timer_armed != sbi_timer_armed) {
                        stimecmp = clint_live.stimecmp;
                        sbi_timer_armed = clint_live.sbi_timer_armed;
                        sbi_timer_dirty = true;
                        clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
                    }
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
                if (RV_UNLIKELY(__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE) != 0U)) {
                    if (rv64_process_async_flags(ctx)) {
                        break;
                    }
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
                    if (RV_UNLIKELY((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL)) {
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
                } else if (ctx->jit_need_interp == 0U) {
                    /* Clean pre-retire JIT exit (e.g. async IRQ/RFENCE/SMC check): re-enter loop for IRQ check. */
                    continue;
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
            if ((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL) {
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

    __atomic_store_n(&ctx->in_slice, 0U, __ATOMIC_SEQ_CST);

    if (live_wallclock && has_clint) {
        uint64_t live = 0ULL;
        if (!rv_read_machine_live_mtime(m, &live)) {
            uint64_t now_ns = rv_host_monotonic_ns();
            uint64_t delta_ns = (now_ns >= ctx->mtime_anchor_ns) ? (now_ns - ctx->mtime_anchor_ns) : 0ULL;
            live = ctx->mtime_anchor_val + (delta_ns / 100ULL);
        }
        if (live > mtime) {
            mtime = live;
            clint_sync_to_cpu(ctx, mtime, mtimecmp, stimecmp, sbi_timer_armed, msip);
        }
    }
    ctx->mtime_live_wallclock = 0U;
    ctx->clint_insn_accum = clint_accum;

    out[0] = (jlong)exit_code;
    out[1] = (jlong)steps;
    out[7] = (jlong)(has_clint ? mtime : ctx->time_value);
    out[8] = (jlong)rv64_mip_load_atomic(ctx);
    out[9] = (has_clint && sbi_timer_dirty) ? 1 : 0;
    out[10] = (jlong)stimecmp;
    out[11] = (jlong)(sbi_timer_armed ? 1 : 0);
    out[12] = (m != NULL && __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
    out[13] = slice_state_dirty_out(ctx);
    return (jint)exit_code;
}

#ifndef OCRISCV_NO_JNI
static jint run_hart_slice_core(
    JNIEnv *env, rv64_cpu_t *ctx, jint maxSteps, jlongArray clintParams, jlongArray outMeta) {
    jlong cparams[6];
    const jlong *cp = NULL;
    if (clintParams != NULL) {
        (*env)->GetLongArrayRegion(env, clintParams, 0, 6, cparams);
        cp = cparams;
    }
    jlong out[14];
    jint rc = run_hart_slice_core_raw(ctx, maxSteps, cp, out);
    jni_views_pack_csrs(ctx);
    run_slice_write_out_meta(env, outMeta, out);
    return rc;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
static jint run_hart_slice_direct(
    JNIEnv *env, rv64_cpu_t *ctx, jint maxSteps, jobject clintParams, jobject outMeta) {
    const jlong *cp = NULL;
    if (clintParams != NULL) {
        if ((*env)->GetDirectBufferCapacity(env, clintParams) < 6) {
            return RV_EXIT_BUDGET;
        }
        cp = (const jlong *)(*env)->GetDirectBufferAddress(env, clintParams);
        if (cp == NULL) {
            return RV_EXIT_BUDGET;
        }
    }
    jlong local_out[14];
    jlong *out = local_out;
    if (outMeta != NULL) {
        if ((*env)->GetDirectBufferCapacity(env, outMeta) < 14) {
            return RV_EXIT_BUDGET;
        }
        void *p = (*env)->GetDirectBufferAddress(env, outMeta);
        if (p == NULL) {
            return RV_EXIT_BUDGET;
        }
        out = (jlong *)p;
    }
    jni_views_apply_csrs(ctx);
    jint rc = run_hart_slice_core_raw(ctx, maxSteps, cp, out);
    jni_views_pack_csrs(ctx);
    return rc;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runSlice(
    JNIEnv *env, jclass cls, jlong handle, jint maxSteps, jlongArray clintParams, jlongArray outMeta) {
    (void)cls;
    return run_hart_slice_core(env, handle_to_ctx(handle), maxSteps, clintParams, outMeta);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runHartSlice(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jint maxSteps, jlongArray clintParams, jlongArray outMeta) {
    (void)cls;
    return run_hart_slice_core(env, handle_to_hart(handle, hartId), maxSteps, clintParams, outMeta);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runSliceDirect(
    JNIEnv *env, jclass cls, jlong handle, jint maxSteps, jobject clintParams, jobject outMeta) {
    (void)cls;
    return run_hart_slice_direct(env, handle_to_ctx(handle), maxSteps, clintParams, outMeta);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runHartSliceDirect(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jint maxSteps, jobject clintParams, jobject outMeta) {
    (void)cls;
    return run_hart_slice_direct(env, handle_to_hart(handle, hartId), maxSteps, clintParams, outMeta);
}
#endif /* OCRISCV_NO_JNI */

static bool complete_mmio_core(rv64_cpu_t *ctx, jlong readValue, jboolean fault,
                               jlong faultCause, jlong faultTval, bool clearUnhandledFlag) {
    if (ctx == NULL || ctx->mmio_pending == 0) {
        return false;
    }
    ctx->mmio_pending = 0;

    if (fault != JNI_FALSE) {
        int tres = handle_trap(ctx, (uint64_t)faultCause, (uint64_t)faultTval);
        if (tres == RV_EXIT_UNHANDLED_TRAP) {
            ctx->unhandled_trap_pending = clearUnhandledFlag ? 0 : 1;
            jni_views_pack_csrs(ctx);
            return true;
        }
        ctx->clint_insn_accum++;
        jni_views_pack_csrs(ctx);
        return false;
    }

    if (ctx->mmio_is_write == 0) {
        uint64_t raw = (uint64_t)readValue;
        if (ctx->mmio_is_fp != 0) {
            if (ctx->mmio_width == 4) {
                ctx->fregs[ctx->mmio_rd] = fp_box_f32_bits((uint32_t)raw);
            } else {
                ctx->fregs[ctx->mmio_rd] = raw;
            }
#if RV_JIT_A64
            ctx->state_dirty |= RV_STATE_DIRTY_FP;
#endif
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
    jni_views_pack_csrs(ctx);
    return false;
}

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_completeMmio(
    JNIEnv *env, jclass cls, jlong handle, jlong readValue, jboolean fault,
    jlong faultCause, jlong faultTval) {
    (void)env;
    (void)cls;
    (void)complete_mmio_core(handle_to_ctx(handle), readValue, fault, faultCause, faultTval, false);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_completeHartMmio(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlong readValue, jboolean fault,
    jlong faultCause, jlong faultTval) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return JNI_FALSE;
    }
    bool unhandled = complete_mmio_core(ctx, readValue, fault, faultCause, faultTval, true);
    return unhandled ? JNI_TRUE : JNI_FALSE;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_completeMmioWithMip(
    JNIEnv *env, jclass cls, jlong handle, jlong mip, jlong readValue, jboolean fault,
    jlong faultCause, jlong faultTval) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return JNI_FALSE;
    }
    __atomic_store_n(&ctx->mip, (uint64_t)mip, __ATOMIC_RELEASE);
    jni_views_pack_csrs(ctx);
    bool unhandled = complete_mmio_core(ctx, readValue, fault, faultCause, faultTval, true);
    return unhandled ? JNI_TRUE : JNI_FALSE;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_completeHartMmioWithMip(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlong mip, jlong readValue, jboolean fault,
    jlong faultCause, jlong faultTval) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return JNI_FALSE;
    }
    __atomic_store_n(&ctx->mip, (uint64_t)mip, __ATOMIC_RELEASE);
    jni_views_pack_csrs(ctx);
    bool unhandled = complete_mmio_core(ctx, readValue, fault, faultCause, faultTval, true);
    return unhandled ? JNI_TRUE : JNI_FALSE;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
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
    jni_views_pack_csrs(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_advanceHartPcAfterEcall(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return;
    }
    ctx->pc += (uint64_t)(uint32_t)ctx->pending_ecall_len;
    ctx->mcycle++;
    ctx->minstret++;
    ctx->clint_insn_accum++;
    jni_views_pack_csrs(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_setMip(
    JNIEnv *env, jclass cls, jlong handle, jlong mip) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_ctx(handle);
    if (ctx == NULL) {
        return;
    }
    __atomic_store_n(&ctx->mip, (uint64_t)mip, __ATOMIC_RELEASE);
    jni_views_pack_csrs(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_setHartMip(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlong mip) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return;
    }
    __atomic_store_n(&ctx->mip, (uint64_t)mip, __ATOMIC_RELEASE);
    jni_views_pack_csrs(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_updateHartMipBits(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlong setBits, jlong clearBits) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return;
    }
    rv64_mip_update_atomic(ctx, (uint64_t)setBits, (uint64_t)clearBits);
    jni_views_pack_csrs(ctx);
    if (setBits != 0 && ctx->num_harts > 1U) {
        __atomic_fetch_or(&ctx->async_exit_flags, RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartMip(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return 0;
    }
    return (jlong)rv64_mip_load_atomic(ctx);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_setHartState(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jint state) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return;
    }
    __atomic_store_n(&ctx->hart_state, (uint32_t)state, __ATOMIC_RELEASE);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartState(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return RV_HART_STATE_STOPPED;
    }
    return (jint)__atomic_load_n(&ctx->hart_state, __ATOMIC_ACQUIRE);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_setHartAsyncFlags(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jint flags) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL || flags == 0) {
        return;
    }
    __atomic_fetch_or(&ctx->async_exit_flags, (uint32_t)flags, __ATOMIC_SEQ_CST);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_clearHartAsyncFlags(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jint flags) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL || flags == 0) {
        return;
    }
    __atomic_fetch_and(&ctx->async_exit_flags, ~(uint32_t)flags, __ATOMIC_SEQ_CST);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartAsyncFlags(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return 0;
    }
    return (jint)__atomic_load_n(&ctx->async_exit_flags, __ATOMIC_ACQUIRE);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_pollHartAsyncSelf(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return JNI_FALSE;
    }
    return rv64_process_async_flags(ctx) ? JNI_TRUE : JNI_FALSE;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_hasHartPendingWakeupIrq(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return JNI_FALSE;
    }
    return ((rv64_mip_load_atomic(ctx) & ctx->mie) != 0ULL) ? JNI_TRUE : JNI_FALSE;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_enqueueHartRfence(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jint mask, jlong va, jlong size) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return 0;
    }
    return (jlong)rv64_enqueue_rfence_hart(ctx, (uint32_t)mask, (uint64_t)va, (uint64_t)size);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartRfenceAckSeq(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return 0;
    }
    return (jlong)__atomic_load_n(&ctx->rfence_ack_seq, __ATOMIC_ACQUIRE);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncMachineClintAnchor(
    JNIEnv *env, jclass cls, jlong handle, jlong anchorMtime, jboolean liveWallclock) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return;
    }
    if (liveWallclock != JNI_FALSE) {
        uint32_t seq = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_RELAXED);
        __atomic_store_n(&m->mtime_anchor_seq, (seq + 1U) | 1U, __ATOMIC_RELEASE);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        __atomic_store_n(&m->mtime_anchor_ns, rv_host_monotonic_ns(), __ATOMIC_RELAXED);
        __atomic_store_n(&m->mtime_anchor_val, (uint64_t)anchorMtime, __ATOMIC_RELAXED);
        __atomic_store_n(&m->mtime_live_wallclock, 1U, __ATOMIC_RELEASE);
        __atomic_store_n(&m->mtime_anchor_seq, ((seq + 1U) | 1U) + 1U, __ATOMIC_RELEASE);
    } else {
        uint32_t seq = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_RELAXED);
        __atomic_store_n(&m->mtime_anchor_seq, (seq + 1U) | 1U, __ATOMIC_RELEASE);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        __atomic_store_n(&m->mtime_live_wallclock, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&m->mtime_anchor_val, (uint64_t)anchorMtime, __ATOMIC_RELAXED);
        __atomic_store_n(&m->mtime_anchor_seq, ((seq + 1U) | 1U) + 1U, __ATOMIC_RELEASE);
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_beginAsyncIoTimeHold(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m != NULL) {
        __atomic_add_fetch(&m->io_time_hold, 1U, __ATOMIC_ACQ_REL);
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_endAsyncIoTimeHold(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m != NULL) {
        uint32_t cur = __atomic_load_n(&m->io_time_hold, __ATOMIC_ACQUIRE);
        while (cur != 0U && !__atomic_compare_exchange_n(&m->io_time_hold, &cur, cur - 1U, false,
                                                         __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        }
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_configureFastUart(
    JNIEnv *env, jclass cls, jlong handle, jlong baseAddr, jboolean txSafe, jboolean rxPending) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return;
    }
    if (baseAddr <= 0) {
        __atomic_store_n(&m->fast_uart_base, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&m->fast_uart_tx_enabled, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&m->fast_uart_rx_pending, 0U, __ATOMIC_RELEASE);
        return;
    }
    if (m->fast_uart_tx_ring == NULL) {
        while (__atomic_exchange_n(&m->fast_uart_tx_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
        if (m->fast_uart_tx_ring == NULL) {
            uint8_t *ring = (uint8_t *)calloc((size_t)RV_FAST_UART_RING_SIZE, 1U);
            if (ring != NULL) {
                m->fast_uart_tx_ring = ring;
                m->fast_uart_tx_cap = RV_FAST_UART_RING_SIZE;
                m->fast_uart_tx_head = 0U;
                m->fast_uart_tx_tail = 0U;
                __atomic_store_n(&m->fast_uart_tx_count, 0U, __ATOMIC_RELEASE);
            }
        }
        __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
        if (m->fast_uart_tx_ring == NULL) {
            return;
        }
    }
    __atomic_store_n(&m->fast_uart_tx_enabled, (txSafe != JNI_FALSE) ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_rx_pending, (rxPending != JNI_FALSE) ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_base, (uint64_t)baseAddr, __ATOMIC_RELEASE);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_drainFastUart(
    JNIEnv *env, jclass cls, jlong handle, jbyteArray out) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || out == NULL || m->fast_uart_tx_ring == NULL || m->fast_uart_tx_cap == 0U) {
        return 0;
    }
    jsize len = (*env)->GetArrayLength(env, out);
    if (len <= 0) {
        return 0;
    }
    if (len > 4096) {
        len = 4096;
    }
    uint8_t tmp[4096];
    while (__atomic_exchange_n(&m->fast_uart_tx_lock, 1U, __ATOMIC_ACQUIRE) != 0U) {}
    uint32_t cap = m->fast_uart_tx_cap;
    uint32_t head = m->fast_uart_tx_head;
    uint32_t count = __atomic_load_n(&m->fast_uart_tx_count, __ATOMIC_RELAXED);
    uint32_t n = (count < (uint32_t)len) ? count : (uint32_t)len;
    for (uint32_t i = 0U; i < n; i++) {
        tmp[i] = m->fast_uart_tx_ring[head];
        head++;
        if (head >= cap) head = 0U;
    }
    m->fast_uart_tx_head = head;
    __atomic_store_n(&m->fast_uart_tx_count, count - n, __ATOMIC_RELEASE);
    __atomic_store_n(&m->fast_uart_tx_lock, 0U, __ATOMIC_RELEASE);
    if (n > 0U) {
        (*env)->SetByteArrayRegion(env, out, 0, (jsize)n, (const jbyte *)tmp);
    }
    return (jint)n;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getMachineLiveMtime(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    uint64_t live = 0ULL;
    if (!rv_read_machine_live_mtime(m, &live)) {
        return -1;
    }
    return (jlong)live;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_setJitEnabled(
    JNIEnv *env, jclass cls, jlong handle, jboolean enabled) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return;
    }
    int32_t next = (enabled != JNI_FALSE) ? 1 : 0;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        rv64_cpu_t *ctx = m->harts[h];
        if (ctx != NULL && ctx->jit_enabled != next) {
            ctx->jit_enabled = next;
            if (next == 0) {
                rv64_jit_flush(ctx);
            }
        }
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_setHartJitEnabled(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jboolean enabled) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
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
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_isJitActive(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return JNI_FALSE;
    }
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL && rv64_jit_is_active(m->harts[h])) {
            return JNI_TRUE;
        }
    }
    return JNI_FALSE;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitCompiledBlocks(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return 0;
    }
    uint32_t sum = 0U;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL) {
            sum += rv64_jit_compiled_blocks(m->harts[h]);
        }
    }
    return (jint)sum;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitFlushCount(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return 0;
    }
    uint64_t sum = 0ULL;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        rv64_cpu_t *ctx = m->harts[h];
        if (ctx != NULL && ctx->jit != NULL && ctx->jit->flush_gen > 0ULL) {
            sum += ctx->jit->flush_gen - 1ULL;
        }
    }
    return (jlong)sum;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitExecSteps(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return 0;
    }
    uint64_t sum = 0ULL;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL) {
            sum += m->harts[h]->jit_exec_steps;
        }
    }
    return (jlong)sum;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitFallbackSteps(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return 0;
    }
    uint64_t sum = 0ULL;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL) {
            sum += m->harts[h]->jit_fallback_steps;
        }
    }
    return (jlong)sum;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getJitVmExitSteps(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return 0;
    }
    uint64_t sum = 0ULL;
    for (uint32_t h = 0U; h < m->num_harts; h++) {
        if (m->harts[h] != NULL) {
            sum += m->harts[h]->jit_vm_exit_steps;
        }
    }
    return (jlong)sum;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeConfigureVram(
    JNIEnv *env, jclass cls, jlong handle, jlong base, jint width, jint height, jint apertureBytes, jboolean clearMemory) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return;
    }
    if (base == 0 || width <= 0 || height <= 0) {
        machine_config_lock(m);
        vram_destroy_m(m);
        machine_config_unlock(m);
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
    machine_config_lock(m);
    if (m->vram_pixels != NULL && m->vram_size == alloc_bytes) {
        bool geom_changed = (m->vram_w != w || m->vram_h != h);
        bool base_changed = (m->vram_base != (uint64_t)base);
        m->vram_base = (uint64_t)base;
        m->vram_w = w;
        m->vram_h = h;
        m->vram_scanout_pixels = w * h;
        m->vram_tiles_x = tx;
        m->vram_tiles_y = ty;
        m->vram_w_recip_mul = vram_compute_recip(w);
        if (base_changed) {
            machine_flush_softmmu_all_harts(m);
        }
        if (clearMemory != JNI_FALSE) {
            if (__atomic_exchange_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_SEQ_CST) != 0U) {
                machine_invalidate_vram_w_all_harts(m);
            }
            memset(m->vram_pixels, 0, (size_t)alloc_bytes);
            memset(m->vram_dirty_tiles, 0, sizeof(m->vram_dirty_tiles));
            memset(m->vram_dirty_pages, 0, sizeof(m->vram_dirty_pages));
            __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_RELEASE);
            __atomic_store_n(&m->vram_has_writes, 0U, __ATOMIC_RELEASE);
        } else if (geom_changed) {
            if (__atomic_exchange_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_SEQ_CST) != 0U) {
                machine_invalidate_vram_w_all_harts(m);
            }
            memset(m->vram_dirty_tiles, 0, sizeof(m->vram_dirty_tiles));
            memset(m->vram_dirty_pages, 0, sizeof(m->vram_dirty_pages));
            __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_RELEASE);
        }
        machine_config_unlock(m);
        return;
    }
    uint32_t *new_buf = (uint32_t *)calloc((size_t)(alloc_bytes >> 2), sizeof(uint32_t));
    if (new_buf == NULL) {
        machine_config_unlock(m);
        return;
    }
    uint32_t *old_buf = m->vram_pixels;
    uint64_t old_size = m->vram_size;
    /* Quiesce all harts from VRAM before swapping buffer pointers and freeing old_buf! */
    __atomic_store_n(&m->vram_size, 0ULL, __ATOMIC_SEQ_CST);
    machine_flush_softmmu_all_harts(m);
    if (clearMemory == JNI_FALSE && old_buf != NULL && old_size > 0ULL) {
        uint64_t copy_bytes = (old_size < alloc_bytes) ? old_size : alloc_bytes;
        memcpy(new_buf, old_buf, (size_t)copy_bytes);
    }
    m->vram_pixels = new_buf;
    m->vram_base = (uint64_t)base;
    m->vram_w = w;
    m->vram_h = h;
    m->vram_scanout_pixels = w * h;
    m->vram_tiles_x = tx;
    m->vram_tiles_y = ty;
    m->vram_w_recip_mul = vram_compute_recip(w);
    memset(m->vram_dirty_tiles, 0, sizeof(m->vram_dirty_tiles));
    memset(m->vram_dirty_pages, 0, sizeof(m->vram_dirty_pages));
    __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_has_writes, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->vram_size, alloc_bytes, __ATOMIC_RELEASE);
    machine_config_unlock(m);
    free(old_buf);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeConfigureVramAlias(
    JNIEnv *env, jclass cls, jlong handle, jlong aliasBase) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL) {
        return;
    }
    machine_config_lock(m);
    uint64_t next_alias = (uint64_t)aliasBase;
    if (next_alias == m->vram_base) {
        next_alias = 0ULL;
    }
    if (m->vram_alias_base != next_alias) {
        m->vram_alias_base = next_alias;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        machine_flush_softmmu_all_harts(m);
    }
    machine_config_unlock(m);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeWriteVramPixels(
    JNIEnv *env, jclass cls, jlong handle, jintArray srcPixels, jboolean markDirty, jboolean hasWrites) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || m->vram_pixels == NULL || m->vram_w == 0U || m->vram_h == 0U) {
        return;
    }
    if (__atomic_exchange_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_SEQ_CST) != 0U) {
        machine_invalidate_vram_w_all_harts(m);
    }
    memset(m->vram_dirty_pages, 0, sizeof(m->vram_dirty_pages));
    __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_RELEASE);
    uint32_t total_pixels = m->vram_w * m->vram_h;
    uint32_t total_words = (uint32_t)(m->vram_size >> 2);
    if (total_words < total_pixels) {
        total_words = total_pixels;
    }
    if (srcPixels == NULL) {
        memset(m->vram_pixels, 0, (size_t)m->vram_size);
    } else {
        jsize arr_len = (*env)->GetArrayLength(env, srcPixels);
        if (arr_len > 0) {
            uint32_t copy_count = ((uint32_t)arr_len < total_words) ? (uint32_t)arr_len : total_words;
            jint *src = (jint *)(*env)->GetPrimitiveArrayCritical(env, srcPixels, NULL);
            if (src != NULL) {
                memcpy(m->vram_pixels, src, (size_t)copy_count * sizeof(uint32_t));
                (*env)->ReleasePrimitiveArrayCritical(env, srcPixels, src, JNI_ABORT);
            }
            if (copy_count < total_pixels) {
                memset(m->vram_pixels + copy_count, 0, (size_t)(total_pixels - copy_count) * sizeof(uint32_t));
            }
        }
    }

    uint32_t total_tiles = m->vram_tiles_x * m->vram_tiles_y;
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
            __atomic_store_n(&m->vram_dirty_tiles[wi], ~0ULL, __ATOMIC_SEQ_CST);
        }
        uint32_t rem = total_tiles & 63U;
        if (rem > 0U && full_words < 64U) {
            __atomic_store_n(&m->vram_dirty_tiles[full_words], (1ULL << rem) - 1ULL, __ATOMIC_SEQ_CST);
        }
    } else {
        for (uint32_t wi = 0U; wi < words; wi++) {
            __atomic_store_n(&m->vram_dirty_tiles[wi], 0ULL, __ATOMIC_SEQ_CST);
        }
    }
    __atomic_store_n(&m->vram_has_writes, (hasWrites != JNI_FALSE) ? 1U : 0U, __ATOMIC_RELEASE);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeReadVramWords(
    JNIEnv *env, jclass cls, jlong handle, jint wordOffset, jintArray dst, jint count) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || m->vram_pixels == NULL || dst == NULL || wordOffset < 0 || count <= 0) {
        return 0;
    }
    uint64_t total_words = m->vram_size >> 2;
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
    memcpy(out, m->vram_pixels + start, (size_t)n * sizeof(uint32_t));
    (*env)->ReleasePrimitiveArrayCritical(env, dst, out, 0);
    return (jint)n;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeDrainVramDirtyTiles(
    JNIEnv *env, jclass cls, jlong handle, jintArray dstPixels, jlongArray outDirtyBits) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || m->vram_pixels == NULL || m->vram_w == 0U || m->vram_h == 0U) {
        return JNI_FALSE;
    }
    uint32_t w = m->vram_w;
    uint32_t h = m->vram_h;
    uint32_t tx = m->vram_tiles_x;
    uint32_t ty = m->vram_tiles_y;
    uint32_t total_tiles = tx * ty;
    uint32_t words = (total_tiles + 63U) >> 6;
    if (words > 64U) {
        words = 64U;
    }

    /* 1. QEMU VGA dirty-page tracking: invalidate cached softmmu_w VRAM entries across ALL harts first so
     * any subsequent frame's JIT stores re-trigger dirty page capture, then fold any dirty
     * pages into vram_dirty_tiles[]. */
    if (__atomic_exchange_n(&m->vram_softmmu_mapped_w, 0U, __ATOMIC_SEQ_CST) != 0U) {
        machine_invalidate_vram_w_all_harts(m);
    }
    if (__atomic_load_n(&m->vram_dirty_page_count, __ATOMIC_ACQUIRE) != 0U) {
        __atomic_store_n(&m->vram_dirty_page_count, 0U, __ATOMIC_SEQ_CST);
        for (uint32_t pw = 0U; pw < 64U; pw++) {
            if (__atomic_load_n(&m->vram_dirty_pages[pw], __ATOMIC_ACQUIRE) != 0ULL) {
                uint64_t pbits = __atomic_exchange_n(&m->vram_dirty_pages[pw], 0ULL, __ATOMIC_SEQ_CST);
                while (pbits != 0ULL) {
                    uint32_t b = (uint32_t)__builtin_ctzll(pbits);
                    pbits &= pbits - 1ULL;
                    vram_mark_page_dirty_tiles_m(m, (pw << 6) + b);
                }
            }
        }
    }

    uint64_t drained[64];
    bool any_dirty = false;
    for (uint32_t wi = 0U; wi < words; wi++) {
        uint64_t bits = 0ULL;
        if (__atomic_load_n(&m->vram_dirty_tiles[wi], __ATOMIC_ACQUIRE) != 0ULL) {
            bits = __atomic_exchange_n(&m->vram_dirty_tiles[wi], 0ULL, __ATOMIC_SEQ_CST);
        }
        drained[wi] = bits;
        if (bits != 0ULL) {
            any_dirty = true;
        }
    }
    uint8_t has_writes = __atomic_load_n(&m->vram_has_writes, __ATOMIC_ACQUIRE);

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
                const uint32_t *src = m->vram_pixels;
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
#endif /* OCRISCV_NO_JNI */

/* Single-JNI VirtIO-GPU 2D scatter-gather rectangle read + fast BGRA/BGRX/RGBA/RGBX/ARGB/XRGB/ABGR/XBGR swizzle! */
static bool sg_read_ram_bytes_m(const rv64_machine_t *m, uint64_t phys_addr, uint8_t *dst, uint32_t len) {
    if (RV_UNLIKELY(!ram_in_bounds_m(m, phys_addr, (uint64_t)len))) {
        return false;
    }
    uint64_t cur = phys_addr - m->ram_base;
    uint32_t rem = len;
    uint32_t pos = 0U;
    while (rem > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        uint32_t chunk = RV_RAM_PAGE_SIZE - page_off;
        if (chunk > rem) {
            chunk = rem;
        }
        const uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
        if (RV_LIKELY(page != NULL)) {
            memcpy(dst + pos, page + page_off, chunk);
        } else {
            memset(dst + pos, 0, chunk);
        }
        cur += (uint64_t)chunk;
        pos += chunk;
        rem -= chunk;
    }
    return true;
}

static void sg_swizzle_row(const uint8_t *src, uint32_t *dst, uint32_t count, jint format) {
    const uint32_t *s32 = (const uint32_t *)src;
    switch (format) {
        case 1: /* VIRTIO_GPU_FORMAT_B8G8R8A8_UNORM: LE [B,G,R,A] == 0xAARRGGBB */
            memcpy(dst, s32, (size_t)count * sizeof(uint32_t));
            return;
        case 2: /* VIRTIO_GPU_FORMAT_B8G8R8X8_UNORM: LE [B,G,R,X] -> 0xFFRRGGBB */
            for (uint32_t i = 0U; i < count; i++) {
                dst[i] = s32[i] | 0xFF000000U;
            }
            return;
        case 3: /* VIRTIO_GPU_FORMAT_A8R8G8B8_UNORM: [A,R,G,B] -> bswap32 */
            for (uint32_t i = 0U; i < count; i++) {
                dst[i] = __builtin_bswap32(s32[i]);
            }
            return;
        case 4: /* VIRTIO_GPU_FORMAT_X8R8G8B8_UNORM: [X,R,G,B] -> bswap32 | 0xFF000000 */
            for (uint32_t i = 0U; i < count; i++) {
                dst[i] = __builtin_bswap32(s32[i]) | 0xFF000000U;
            }
            return;
        case 67: /* VIRTIO_GPU_FORMAT_R8G8B8A8_UNORM: [R,G,B,A] -> 0xAARRGGBB */
            for (uint32_t i = 0U; i < count; i++) {
                uint32_t p = s32[i];
                dst[i] = (p & 0xFF00FF00U) | ((p & 0x000000FFU) << 16) | ((p >> 16) & 0x000000FFU);
            }
            return;
        case 134: /* VIRTIO_GPU_FORMAT_R8G8B8X8_UNORM: [R,G,B,X] -> 0xFFRRGGBB */
            for (uint32_t i = 0U; i < count; i++) {
                uint32_t p = s32[i];
                dst[i] = 0xFF000000U | (p & 0x0000FF00U) | ((p & 0x000000FFU) << 16) | ((p >> 16) & 0x000000FFU);
            }
            return;
        case 68: /* VIRTIO_GPU_FORMAT_X8B8G8R8_UNORM: [X,B,G,R] -> 0xFFRRGGBB */
            for (uint32_t i = 0U; i < count; i++) {
                dst[i] = 0xFF000000U | (s32[i] >> 8);
            }
            return;
        case 121: /* VIRTIO_GPU_FORMAT_A8B8G8R8_UNORM: [A,B,G,R] -> 0xAARRGGBB */
            for (uint32_t i = 0U; i < count; i++) {
                uint32_t p = s32[i];
                dst[i] = (p << 24) | (p >> 8);
            }
            return;
        default: /* Fallback matches Java: BGRX */
            for (uint32_t i = 0U; i < count; i++) {
                dst[i] = s32[i] | 0xFF000000U;
            }
            return;
    }
}

#ifndef OCRISCV_NO_JNI
JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeReadScatterGatherRect(
    JNIEnv *env, jclass cls, jlong handle, jlongArray segAddrs, jintArray segLens, jint segCount,
    jint srcOffsetBytes, jint rowStrideBytes, jint widthPx, jint heightPx, jint format,
    jintArray dstPixels, jint dstOffset, jint dstStride) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || segAddrs == NULL || segLens == NULL || dstPixels == NULL ||
        segCount <= 0 || segCount > 8192 || srcOffsetBytes < 0 || rowStrideBytes < 0 ||
        widthPx <= 0 || widthPx > 4096 || heightPx <= 0 || heightPx > 4096 ||
        dstOffset < 0 || dstStride < widthPx) {
        return JNI_FALSE;
    }
    jsize addrs_len = (*env)->GetArrayLength(env, segAddrs);
    jsize lens_len = (*env)->GetArrayLength(env, segLens);
    jsize dst_len = (*env)->GetArrayLength(env, dstPixels);
    if (segCount > addrs_len || segCount > lens_len || dst_len <= 0) {
        return JNI_FALSE;
    }
    uint64_t max_dst_idx = (uint64_t)(uint32_t)dstOffset +
                           (uint64_t)(uint32_t)(heightPx - 1) * (uint64_t)(uint32_t)dstStride +
                           (uint64_t)(uint32_t)widthPx;
    if (max_dst_idx > (uint64_t)(uint32_t)dst_len) {
        return JNI_FALSE;
    }

    jlong stack_addrs[1024];
    jint stack_lens[1024];
    jlong *addrs = stack_addrs;
    jint *lens = stack_lens;
    bool heap_segs = (segCount > 1024);
    if (heap_segs) {
        addrs = (jlong *)malloc((size_t)segCount * sizeof(jlong));
        lens = (jint *)malloc((size_t)segCount * sizeof(jint));
        if (addrs == NULL || lens == NULL) {
            free(addrs);
            free(lens);
            return JNI_FALSE;
        }
    }
    (*env)->GetLongArrayRegion(env, segAddrs, 0, segCount, addrs);
    (*env)->GetIntArrayRegion(env, segLens, 0, segCount, lens);

    uint32_t row_bytes = (uint32_t)widthPx * 4U;
    uint32_t row_buf_u32[4096]; /* 16 KiB, 4-byte aligned, fits max 4096 px/row on stack! */
    uint8_t *row_buf = (uint8_t *)row_buf_u32;

    jint *dst = (jint *)(*env)->GetPrimitiveArrayCritical(env, dstPixels, NULL);
    if (dst == NULL) {
        if (heap_segs) {
            free(addrs);
            free(lens);
        }
        return JNI_FALSE;
    }

    int32_t seg_idx = 0;
    uint64_t seg_start = 0ULL;
    for (int32_t row = 0; row < heightPx; row++) {
        uint64_t row_off = (uint64_t)(uint32_t)srcOffsetBytes +
                           (uint64_t)(uint32_t)row * (uint64_t)(uint32_t)rowStrideBytes;
        while (seg_idx < segCount) {
            uint32_t slen = (lens[seg_idx] > 0) ? (uint32_t)lens[seg_idx] : 0U;
            if (seg_start + (uint64_t)slen > row_off) {
                break;
            }
            seg_start += (uint64_t)slen;
            seg_idx++;
        }
        if (seg_idx >= segCount) {
            break;
        }

        int32_t cur_idx = seg_idx;
        uint64_t cur_start = seg_start;
        uint32_t dst_pos = 0U;
        bool row_ok = true;
        while (dst_pos < row_bytes && cur_idx < segCount) {
            uint32_t elen = (lens[cur_idx] > 0) ? (uint32_t)lens[cur_idx] : 0U;
            uint64_t local_off = (row_off + (uint64_t)dst_pos) - cur_start;
            if (local_off < (uint64_t)elen) {
                uint64_t avail64 = (uint64_t)elen - local_off;
                uint32_t need = row_bytes - dst_pos;
                uint32_t take = (avail64 < (uint64_t)need) ? (uint32_t)avail64 : need;
                uint64_t base_pa = (uint64_t)addrs[cur_idx];
                uint64_t pa = base_pa + local_off;
                if (RV_UNLIKELY(pa < base_pa || !sg_read_ram_bytes_m(m, pa, row_buf + dst_pos, take))) {
                    row_ok = false;
                    break;
                }
                dst_pos += take;
            }
            cur_start += (uint64_t)elen;
            cur_idx++;
        }
        if (!row_ok || dst_pos == 0U) {
            continue;
        }
        if (RV_UNLIKELY(dst_pos < row_bytes)) {
            memset(row_buf + dst_pos, 0, row_bytes - dst_pos);
        }
        uint32_t *dst_row = (uint32_t *)(dst + (size_t)(uint32_t)dstOffset + (size_t)(uint32_t)row * (size_t)(uint32_t)dstStride);
        sg_swizzle_row(row_buf, dst_row, (uint32_t)widthPx, format);
    }

    (*env)->ReleasePrimitiveArrayCritical(env, dstPixels, dst, 0);
    if (heap_segs) {
        free(addrs);
        free(lens);
    }
    return JNI_TRUE;
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeConfigurePFlash(
    JNIEnv *env, jclass cls, jlong handle, jint slot, jlong base, jlong size, jbyteArray defaultFillPer64k) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || slot < 0 || slot >= (jint)RV_MAX_PFLASH_SLOTS) {
        return;
    }
    uint32_t s = (uint32_t)slot;
    pflash_destroy_slot_m(m, s);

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

    rv64_pflash_slot_t *pf = &m->pflash[s];
    pf->base = ubase;
    pf->size = usize;
    pf->chunks_64k = chunks;
    pf->default_fill = fills;
    pf->num_chunks = num_chunks;
    pf->array_mode = 1U;
    pf->has_jit_tb = 0U;
    machine_flush_softmmu_all_harts(m);
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeSetPFlashArrayMode(
    JNIEnv *env, jclass cls, jlong handle, jint slot, jboolean arrayMode) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || slot < 0 || slot >= (jint)RV_MAX_PFLASH_SLOTS) {
        return;
    }
    rv64_pflash_slot_t *pf = &m->pflash[(uint32_t)slot];
    if (pf->size == 0ULL) {
        return;
    }
    uint8_t old_mode = pf->array_mode;
    uint8_t new_mode = (arrayMode != JNI_FALSE) ? 1U : 0U;
    __atomic_store_n(&pf->array_mode, new_mode, __ATOMIC_RELEASE);
    if (old_mode != 0U && new_mode == 0U) {
        bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
        machine_sync_flush_all_harts(m, need_jit);
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativePatchPFlash(
    JNIEnv *env, jclass cls, jlong handle, jint slot, jint offset, jbyteArray data, jint dataOff, jint len) {
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || slot < 0 || slot >= (jint)RV_MAX_PFLASH_SLOTS ||
        data == NULL || offset < 0 || dataOff < 0 || len <= 0) {
        return;
    }
    rv64_pflash_slot_t *pf = &m->pflash[(uint32_t)slot];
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
        uint8_t *ch = __atomic_load_n(&pf->chunks_64k[c], __ATOMIC_ACQUIRE);
        if (ch == NULL) {
            ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
            if (ch == NULL) {
                break;
            }
            memset(ch, pf->default_fill[c], RV_PFLASH_CHUNK_SIZE);
            __atomic_store_n(&pf->chunks_64k[c], ch, __ATOMIC_RELEASE);
            allocated_new_chunk = true;
        }
        (*env)->GetByteArrayRegion(env, data, src_pos, (jsize)step, (jbyte *)(ch + in_chunk));
        cur += (uint64_t)step;
        rem -= (uint64_t)step;
        src_pos += (jsize)step;
    }

    bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
    if (allocated_new_chunk || need_jit) {
        machine_sync_flush_all_harts(m, need_jit);
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_nativeFillPFlash(
    JNIEnv *env, jclass cls, jlong handle, jint slot, jint offset, jint len, jbyte fillByte) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m == NULL || slot < 0 || slot >= (jint)RV_MAX_PFLASH_SLOTS || offset < 0 || len <= 0) {
        return;
    }
    rv64_pflash_slot_t *pf = &m->pflash[(uint32_t)slot];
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
    bool allow_free = (m->num_harts == 1U);

    while (rem > 0ULL) {
        uint32_t c = (uint32_t)(cur >> RV_PFLASH_CHUNK_SHIFT);
        uint32_t in_chunk = (uint32_t)(cur & RV_PFLASH_CHUNK_MASK);
        uint32_t step = RV_PFLASH_CHUNK_SIZE - in_chunk;
        if ((uint64_t)step > rem) {
            step = (uint32_t)rem;
        }
        if (allow_free && in_chunk == 0U && step == RV_PFLASH_CHUNK_SIZE && (fb == 0x00U || fb == 0xFFU)) {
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
            uint8_t *ch = __atomic_load_n(&pf->chunks_64k[c], __ATOMIC_ACQUIRE);
            if (ch == NULL) {
                if (pf->default_fill[c] != fb) {
                    ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
                    if (ch == NULL) {
                        break;
                    }
                    memset(ch, pf->default_fill[c], RV_PFLASH_CHUNK_SIZE);
                    memset(ch + in_chunk, fb, step);
                    __atomic_store_n(&pf->chunks_64k[c], ch, __ATOMIC_RELEASE);
                    ptr_changed = true;
                }
            } else {
                memset(ch + in_chunk, fb, step);
            }
        }
        cur += (uint64_t)step;
        rem -= (uint64_t)step;
    }

    bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
    if (ptr_changed || need_jit) {
        machine_sync_flush_all_harts(m, need_jit);
    }
}
#endif /* OCRISCV_NO_JNI */

#ifndef OCRISCV_NO_JNI
/* Thin JNI bindings onto the pure-C FDT builder and PLIC core. */
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_buildFdt(
    JNIEnv *env, jclass cls, jlong ramBase, jlong ramSize, jlong initrdStart, jlong initrdEnd,
    jstring bootargs, jint virtioBlkCount, jint flags, jlong framebufferBase,
    jint framebufferWidth, jint framebufferHeight, jint numHarts, jbyteArray rngSeed) {
    (void)cls;
    ocriscv_fdt_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.ram_base = (uint64_t)ramBase;
    cfg.ram_size = (uint64_t)ramSize;
    cfg.initrd_start = (uint64_t)initrdStart;
    cfg.initrd_end = (uint64_t)initrdEnd;
    cfg.virtio_blk_count = (int32_t)virtioBlkCount;
    cfg.flags = (uint32_t)flags;
    cfg.framebuffer_base = (uint64_t)framebufferBase;
    cfg.framebuffer_width = (uint32_t)framebufferWidth;
    cfg.framebuffer_height = (uint32_t)framebufferHeight;
    cfg.num_harts = (uint32_t)numHarts;
    const char *ba = NULL;
    if (bootargs != NULL) {
        ba = (*env)->GetStringUTFChars(env, bootargs, NULL);
        if (ba == NULL) return NULL;
        cfg.bootargs = ba;
    }
    uint8_t seed[64];
    if (rngSeed != NULL && (*env)->GetArrayLength(env, rngSeed) >= 64) {
        (*env)->GetByteArrayRegion(env, rngSeed, 0, 64, (jbyte *)seed);
        cfg.rng_seed = seed;
    }
    size_t len = 0U;
    uint8_t *blob = ocriscv_fdt_build(&cfg, &len);
    if (ba != NULL) (*env)->ReleaseStringUTFChars(env, bootargs, ba);
    if (blob == NULL || len == 0U || len > (size_t)INT32_MAX) {
        free(blob);
        return NULL;
    }
    jbyteArray out = (*env)->NewByteArray(env, (jsize)len);
    if (out != NULL) {
        (*env)->SetByteArrayRegion(env, out, 0, (jsize)len, (const jbyte *)blob);
    }
    free(blob);
    return out;
}

static ocriscv_plic_t *handle_to_plic(jlong handle) {
    return (ocriscv_plic_t *)(uintptr_t)handle;
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicCreate(
    JNIEnv *env, jclass cls, jint numHarts) {
    (void)env; (void)cls;
    return (jlong)(uintptr_t)ocriscv_plic_create((int)numHarts);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicDestroy(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_plic_destroy(handle_to_plic(handle));
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicNumHarts(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_num_harts(handle_to_plic(handle));
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicNumContexts(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_num_contexts(handle_to_plic(handle));
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicStateVersion(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)ocriscv_plic_state_version(handle_to_plic(handle));
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicNoteAttach(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_plic_note_attach(handle_to_plic(handle));
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicSetIrqLevel(
    JNIEnv *env, jclass cls, jlong handle, jint irq, jboolean high) {
    (void)env; (void)cls;
    ocriscv_plic_set_irq_level(handle_to_plic(handle), (int)irq, high != JNI_FALSE);
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicIsIrqPending(
    JNIEnv *env, jclass cls, jlong handle, jint irq) {
    (void)env; (void)cls;
    return ocriscv_plic_is_irq_pending(handle_to_plic(handle), (int)irq) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicIsIrqLevel(
    JNIEnv *env, jclass cls, jlong handle, jint irq) {
    (void)env; (void)cls;
    return ocriscv_plic_irq_level(handle_to_plic(handle), (int)irq) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicHasPendingForContext(
    JNIEnv *env, jclass cls, jlong handle, jint ctx) {
    (void)env; (void)cls;
    return ocriscv_plic_has_pending_for_context(handle_to_plic(handle), (int)ctx) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicPendingMipBits(
    JNIEnv *env, jclass cls, jlong handle, jint hart) {
    (void)env; (void)cls;
    return (jlong)ocriscv_plic_pending_mip_bits(handle_to_plic(handle), (int)hart);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicRead8(
    JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_read8(handle_to_plic(handle), (uint64_t)offset);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicRead16(
    JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_read16(handle_to_plic(handle), (uint64_t)offset);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicRead32(
    JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls;
    return (jint)ocriscv_plic_read32(handle_to_plic(handle), (uint64_t)offset);
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicRead64(
    JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls;
    return (jlong)ocriscv_plic_read64(handle_to_plic(handle), (uint64_t)offset);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicWrite8(
    JNIEnv *env, jclass cls, jlong handle, jlong offset, jint value) {
    (void)env; (void)cls;
    ocriscv_plic_write8(handle_to_plic(handle), (uint64_t)offset, (uint32_t)value);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicWrite16(
    JNIEnv *env, jclass cls, jlong handle, jlong offset, jint value) {
    (void)env; (void)cls;
    ocriscv_plic_write16(handle_to_plic(handle), (uint64_t)offset, (uint32_t)value);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicWrite32(
    JNIEnv *env, jclass cls, jlong handle, jlong offset, jint value) {
    (void)env; (void)cls;
    ocriscv_plic_write32(handle_to_plic(handle), (uint64_t)offset, (uint32_t)value);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicWrite64(
    JNIEnv *env, jclass cls, jlong handle, jlong offset, jlong value) {
    (void)env; (void)cls;
    ocriscv_plic_write64(handle_to_plic(handle), (uint64_t)offset, (uint64_t)value);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicReset(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_plic_reset(handle_to_plic(handle));
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicExportState(
    JNIEnv *env, jclass cls, jlong handle, jintArray priorities, jintArray enablesLo,
    jintArray enablesHi, jintArray thresholds, jlongArray irqBits) {
    (void)cls;
    ocriscv_plic_t *p = handle_to_plic(handle);
    if (p == NULL) return;
    uint32_t pri[64];
    uint64_t en[16];
    uint32_t th[16];
    uint64_t levels = 0ULL, pending = 0ULL, claimed = 0ULL;
    ocriscv_plic_export_state(p, pri, en, th, &levels, &pending, &claimed);
    if (priorities != NULL) {
        jsize n = (*env)->GetArrayLength(env, priorities);
        jint tmp[64];
        for (jsize i = 0; i < 64; ++i) tmp[i] = (jint)pri[i];
        jsize m = n < 64 ? n : 64;
        if (m > 0) (*env)->SetIntArrayRegion(env, priorities, 0, m, tmp);
    }
    if (enablesLo != NULL) {
        jsize n = (*env)->GetArrayLength(env, enablesLo);
        jint tmp[16];
        for (jsize i = 0; i < 16; ++i) tmp[i] = (i < 16) ? (jint)(uint32_t)en[i] : 0;
        jsize m = n < 16 ? n : 16;
        if (m > 0) (*env)->SetIntArrayRegion(env, enablesLo, 0, m, tmp);
    }
    if (enablesHi != NULL) {
        jsize n = (*env)->GetArrayLength(env, enablesHi);
        jint tmp[16];
        for (jsize i = 0; i < 16; ++i) tmp[i] = (i < 16) ? (jint)(uint32_t)(en[i] >> 32) : 0;
        jsize m = n < 16 ? n : 16;
        if (m > 0) (*env)->SetIntArrayRegion(env, enablesHi, 0, m, tmp);
    }
    if (thresholds != NULL) {
        jsize n = (*env)->GetArrayLength(env, thresholds);
        jint tmp[16];
        for (jsize i = 0; i < 16; ++i) tmp[i] = (jint)th[i];
        jsize m = n < 16 ? n : 16;
        if (m > 0) (*env)->SetIntArrayRegion(env, thresholds, 0, m, tmp);
    }
    if (irqBits != NULL && (*env)->GetArrayLength(env, irqBits) >= 3) {
        jlong bits[3] = { (jlong)levels, (jlong)pending, (jlong)claimed };
        (*env)->SetLongArrayRegion(env, irqBits, 0, 3, bits);
    }
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_plicImportState(
    JNIEnv *env, jclass cls, jlong handle, jintArray priorities, jintArray enablesLo,
    jintArray enablesHi, jintArray thresholds, jlong levels, jlong pending, jlong claimed) {
    (void)cls;
    ocriscv_plic_t *p = handle_to_plic(handle);
    if (p == NULL) return;
    uint32_t pri[64];
    uint64_t en[16];
    uint32_t th[16];
    memset(pri, 0, sizeof(pri));
    memset(en, 0, sizeof(en));
    memset(th, 0, sizeof(th));
    if (priorities != NULL) {
        jsize n = (*env)->GetArrayLength(env, priorities);
        jint tmp[64];
        jsize m = n < 64 ? n : 64;
        memset(tmp, 0, sizeof(tmp));
        if (m > 0) (*env)->GetIntArrayRegion(env, priorities, 0, m, tmp);
        for (jsize i = 0; i < 64; ++i) pri[i] = (uint32_t)tmp[i];
    }
    if (enablesLo != NULL) {
        jsize n = (*env)->GetArrayLength(env, enablesLo);
        jint tmp[16];
        jsize m = n < 16 ? n : 16;
        memset(tmp, 0, sizeof(tmp));
        if (m > 0) (*env)->GetIntArrayRegion(env, enablesLo, 0, m, tmp);
        for (jsize i = 0; i < 16; ++i) en[i] |= (uint64_t)(uint32_t)tmp[i];
    }
    if (enablesHi != NULL) {
        jsize n = (*env)->GetArrayLength(env, enablesHi);
        jint tmp[16];
        jsize m = n < 16 ? n : 16;
        memset(tmp, 0, sizeof(tmp));
        if (m > 0) (*env)->GetIntArrayRegion(env, enablesHi, 0, m, tmp);
        for (jsize i = 0; i < 16; ++i) en[i] |= ((uint64_t)(uint32_t)tmp[i]) << 32;
    }
    if (thresholds != NULL) {
        jsize n = (*env)->GetArrayLength(env, thresholds);
        jint tmp[16];
        jsize m = n < 16 ? n : 16;
        memset(tmp, 0, sizeof(tmp));
        if (m > 0) (*env)->GetIntArrayRegion(env, thresholds, 0, m, tmp);
        for (jsize i = 0; i < 16; ++i) th[i] = (uint32_t)tmp[i];
    }
    ocriscv_plic_import_state(p, pri, en, th, (uint64_t)levels, (uint64_t)pending, (uint64_t)claimed);
}
#endif /* OCRISCV_NO_JNI */

/* ============================================================================
 * Public pure-C core API (native/include/ocriscv.h) — shared by libocriscv
 * and the standalone ocriscv-cli; no JNI/JVM types cross this boundary.
 * ========================================================================== */

void ocriscv_platform_machine_cleanup(ocriscv_machine_t *machine);

static rv64_cpu_t *ocriscv_hart_ptr(ocriscv_machine_t *machine, uint32_t hart) {
    if (machine == NULL || machine->m == NULL || hart >= machine->m->num_harts) {
        return NULL;
    }
    return machine->m->harts[hart];
}

static const rv64_cpu_t *ocriscv_hart_ptr_const(const ocriscv_machine_t *machine, uint32_t hart) {
    if (machine == NULL || machine->m == NULL || hart >= machine->m->num_harts) {
        return NULL;
    }
    return machine->m->harts[hart];
}

ocriscv_machine_t *ocriscv_create(uint64_t ram_base, uint64_t ram_size, uint32_t num_harts) {
    if (ram_size > RV_MAX_NATIVE_RAM_BYTES) {
        return NULL;
    }
    if (num_harts < 1U) {
        num_harts = 1U;
    }
    if (num_harts > RV_MAX_HARTS) {
        num_harts = RV_MAX_HARTS;
    }
    rv64_machine_t *m = create_machine(ram_base, ram_size, num_harts);
    if (m == NULL) {
        return NULL;
    }
    ocriscv_machine_t *handle = (ocriscv_machine_t *)calloc(1U, sizeof(ocriscv_machine_t));
    if (handle == NULL) {
        destroy_machine(m);
        return NULL;
    }
    handle->m = m;
    return handle;
}

void ocriscv_destroy(ocriscv_machine_t *machine) {
    if (machine == NULL) {
        return;
    }
    ocriscv_snap_codec_t *sc = machine->snap_codecs;
    while (sc != NULL) {
        ocriscv_snap_codec_t *next = sc->next;
        free(sc->name);
        free(sc);
        sc = next;
    }
    machine->snap_codecs = NULL;
    ocriscv_platform_machine_cleanup(machine);
    destroy_machine(machine->m);
    machine->m = NULL;
    free(machine);
}

uint32_t ocriscv_num_harts(const ocriscv_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->num_harts : 0U;
}

void ocriscv_reset(ocriscv_machine_t *machine, uint32_t hart, uint64_t entry_pc) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    cpu_reset(ctx, entry_pc);
}

bool ocriscv_ram_read(const ocriscv_machine_t *machine, uint64_t phys_addr, void *dst, size_t len) {
    if (machine == NULL || machine->m == NULL || (len > 0U && dst == NULL)) {
        return false;
    }
    rv64_machine_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL) || len == 0U;
    }
    if (!ram_in_bounds_m(m, phys_addr, (uint64_t)len)) {
        return false;
    }
    uint8_t *out = (uint8_t *)dst;
    uint64_t cur = phys_addr - m->ram_base;
    size_t remaining = len;
    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        size_t chunk = (size_t)RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;
        const uint8_t *page = __atomic_load_n(&m->pages[page_idx], __ATOMIC_ACQUIRE);
        if (page != NULL) {
            memcpy(out, page + page_off, chunk);
        } else {
            memset(out, 0, chunk);
        }
        out += chunk;
        cur += chunk;
        remaining -= chunk;
    }
    return true;
}

bool ocriscv_ram_write(ocriscv_machine_t *machine, uint64_t phys_addr, const void *src, size_t len) {
    if (machine == NULL || machine->m == NULL || (len > 0U && src == NULL)) {
        return false;
    }
    rv64_machine_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL);
    }
    if (!ram_in_bounds_m(m, phys_addr, (uint64_t)len)) {
        return false;
    }
    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    const uint8_t *in = (const uint8_t *)src;
    uint64_t cur = phys_addr - m->ram_base;
    size_t remaining = len;
    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        size_t chunk = (size_t)RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;
        uint8_t *page = ram_get_or_alloc_page_m(m, single_ctx, page_idx);
        if (page == NULL) {
            return false;
        }
        memcpy(page + page_off, in, chunk);
        in += chunk;
        cur += chunk;
        remaining -= chunk;
    }
    uint64_t off = phys_addr - m->ram_base;
    size_t left = len;
    while (left > 0U) {
        uint32_t chunk = (left > (size_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)left;
        rv64_jit_smc_write_range_machine(m, off, chunk);
        off += chunk;
        left -= chunk;
    }
    return true;
}

bool ocriscv_ram_zero(ocriscv_machine_t *machine, uint64_t phys_addr, size_t len) {
    if (machine == NULL || machine->m == NULL) {
        return false;
    }
    rv64_machine_t *m = machine->m;
    if (len == 0U) {
        return ram_in_bounds_m(m, phys_addr, 0ULL);
    }
    if (!ram_in_bounds_m(m, phys_addr, (uint64_t)len)) {
        return false;
    }
    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    uint64_t cur = phys_addr - m->ram_base;
    size_t remaining = len;
    while (remaining > 0U) {
        uint32_t page_idx = (uint32_t)(cur >> RV_RAM_PAGE_SHIFT);
        uint32_t page_off = (uint32_t)(cur & RV_RAM_PAGE_MASK);
        size_t chunk = (size_t)RV_RAM_PAGE_SIZE - page_off;
        if (chunk > remaining) chunk = remaining;
        uint8_t *page = ram_get_or_alloc_page_m(m, single_ctx, page_idx);
        if (page == NULL) {
            return false;
        }
        memset(page + page_off, 0, chunk);
        cur += chunk;
        remaining -= chunk;
    }
    rv64_jit_smc_write_range_machine(m, phys_addr - m->ram_base,
                                     (uint32_t)((len > (size_t)UINT32_MAX) ? UINT32_MAX : len));
    return true;
}

uint64_t ocriscv_get_reg(const ocriscv_machine_t *machine, uint32_t hart, uint32_t index) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    if (ctx == NULL || index >= 32U) {
        return 0ULL;
    }
    return (index == 0U) ? 0ULL : ctx->regs[index];
}

void ocriscv_set_reg(ocriscv_machine_t *machine, uint32_t hart, uint32_t index, uint64_t value) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL || index == 0U || index >= 32U) {
        return;
    }
    ctx->regs[index] = value;
}

uint64_t ocriscv_get_pc(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? ctx->pc : 0ULL;
}

void ocriscv_set_pc(ocriscv_machine_t *machine, uint32_t hart, uint64_t pc) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL) {
        ctx->pc = pc;
    }
}

void ocriscv_set_privilege(ocriscv_machine_t *machine, uint32_t hart, int privilege) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL && (privilege == RV_PRIV_U || privilege == RV_PRIV_S || privilege == RV_PRIV_M)) {
        ctx->privilege = (int32_t)privilege;
    }
}

void ocriscv_set_jit_enabled(ocriscv_machine_t *machine, bool enabled) {
    if (machine == NULL || machine->m == NULL) {
        return;
    }
    for (uint32_t h = 0U; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            machine->m->harts[h]->jit_enabled = enabled ? 1 : 0;
        }
    }
}

bool ocriscv_is_jit_active(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return ctx != NULL && ctx->jit != NULL;
}

int ocriscv_run_slice(ocriscv_machine_t *machine, uint32_t hart, int32_t max_steps,
                      const ocriscv_clint_t *clint, ocriscv_slice_result_t *out) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return OCRISCV_EXIT_BUDGET;
    }
    jlong cparams[6];
    const jlong *cp = NULL;
    if (clint != NULL) {
        cparams[0] = (jlong)clint->mtime;
        cparams[1] = (jlong)clint->mtimecmp;
        cparams[2] = (jlong)clint->stimecmp;
        cparams[3] = clint->sbi_timer_armed ? 1LL : 0LL;
        cparams[4] = (jlong)(clint->msip & 1);
        cparams[5] = (clint->ticks_per_256_insns < 0) ? -1LL : (jlong)clint->ticks_per_256_insns;
        cp = cparams;
    }
    jlong raw[14];
    jint rc = run_hart_slice_core_raw(ctx, (jint)max_steps, cp, raw);
    if (out != NULL) {
        out->exit_code = (int)rc;
        out->steps_executed = (int64_t)raw[1];
        out->trap_cause = (uint64_t)raw[2];
        out->trap_tval = (uint64_t)raw[3];
        out->mmio_phys_addr = (uint64_t)raw[4];
        out->mmio_width = (uint32_t)raw[5];
        out->mmio_write_val = (uint64_t)raw[6];
        out->new_mtime = (uint64_t)raw[7];
        out->mip = (uint64_t)raw[8];
        out->timer_valid = (int)raw[9];
        out->stimecmp = (uint64_t)raw[10];
        out->sbi_timer_armed = (int)raw[11];
        out->fast_uart_tx = (int)raw[12];
        out->state_dirty = (uint64_t)raw[13];
    }
    return (int)rc;
}

bool ocriscv_complete_mmio(ocriscv_machine_t *machine, uint32_t hart, uint64_t read_value,
                           bool fault, uint64_t fault_cause, uint64_t fault_tval) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return false;
    }
    return complete_mmio_core(ctx, (jlong)read_value, fault ? JNI_TRUE : JNI_FALSE,
                              (jlong)fault_cause, (jlong)fault_tval, false);
}

void ocriscv_advance_pc_after_ecall(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    ctx->pc += (uint64_t)(uint32_t)ctx->pending_ecall_len;
    ctx->mcycle++;
    ctx->minstret++;
    ctx->clint_insn_accum++;
}

void ocriscv_set_mip(ocriscv_machine_t *machine, uint32_t hart, uint64_t mip) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL) {
        __atomic_store_n(&ctx->mip, mip, __ATOMIC_RELEASE);
    }
}

void ocriscv_update_mip_bits(ocriscv_machine_t *machine, uint32_t hart,
                             uint64_t set_bits, uint64_t clear_bits) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) {
        return;
    }
    rv64_mip_update_atomic(ctx, set_bits, clear_bits);
    if (set_bits != 0ULL && ctx->num_harts > 1U) {
        __atomic_fetch_or(&ctx->async_exit_flags, RV_EXIT_FLAG_IRQ, __ATOMIC_SEQ_CST);
    }
}

uint64_t ocriscv_get_mip(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return (ctx != NULL) ? rv64_mip_load_atomic(ctx) : 0ULL;
}

uint64_t ocriscv_ram_base(const ocriscv_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->ram_base : 0ULL;
}
uint64_t ocriscv_ram_size(const ocriscv_machine_t *machine) {
    return (machine != NULL && machine->m != NULL) ? machine->m->ram_size : 0ULL;
}
void ocriscv_ram_clear(ocriscv_machine_t *machine) {
    if (machine == NULL || machine->m == NULL) return;
    ram_clear_m(machine->m);
    for (uint32_t h = 0; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            rv64_cpu_t *ctx = machine->m->harts[h];
            rv64_softmmu_flush_all(ctx);
        }
    }
}

/* Pure-C PFlash mirror hooks shared by the standalone PFlash device and JNI. */
bool ocriscv_machine_pflash_configure(ocriscv_machine_t *machine, int slot, uint64_t base,
                                      uint64_t size, const uint8_t *fill_per_64k) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS) return false;
    rv64_machine_t *m = machine->m;
    uint32_t s = (uint32_t)slot;
    pflash_destroy_slot_m(m, s);
    if (size == 0ULL) return true;
    uint64_t ubase = base, usize = size;
    if (usize > RV_PFLASH_MAX_BYTES || (usize & RV_PFLASH_CHUNK_MASK) != 0ULL ||
        (ubase & 0xFFFULL) != 0ULL || ubase > UINT64_MAX - usize) return false;
    uint32_t num_chunks = (uint32_t)(usize >> RV_PFLASH_CHUNK_SHIFT);
    if (num_chunks == 0U) return false;
    uint8_t **chunks = (uint8_t **)calloc(num_chunks, sizeof(uint8_t *));
    uint8_t *fills = (uint8_t *)malloc(num_chunks);
    if (chunks == NULL || fills == NULL) { free(chunks); free(fills); return false; }
    memset(fills, 0xFF, num_chunks);
    if (fill_per_64k != NULL) {
        for (uint32_t i = 0U; i < num_chunks; ++i) fills[i] = fill_per_64k[i];
    }
    for (uint32_t i = 0U; i < num_chunks; ++i) {
        uint8_t fb = fills[i];
        if (fb != 0x00U && fb != 0xFFU) {
            uint8_t *ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
            if (ch == NULL) {
                for (uint32_t k = 0U; k < i; ++k) free(chunks[k]);
                free(chunks); free(fills); return false;
            }
            memset(ch, fb, RV_PFLASH_CHUNK_SIZE);
            chunks[i] = ch;
        }
    }
    rv64_pflash_slot_t *pf = &m->pflash[s];
    pf->base = ubase; pf->size = usize; pf->chunks_64k = chunks; pf->default_fill = fills;
    pf->num_chunks = num_chunks; pf->array_mode = 1U; pf->has_jit_tb = 0U;
    machine_flush_softmmu_all_harts(m);
    return true;
}
void ocriscv_machine_pflash_set_array(ocriscv_machine_t *machine, int slot, bool array_mode) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS) return;
    rv64_pflash_slot_t *pf = &machine->m->pflash[(uint32_t)slot];
    if (pf->size == 0ULL) return;
    uint8_t old_mode = pf->array_mode;
    uint8_t new_mode = array_mode ? 1U : 0U;
    __atomic_store_n(&pf->array_mode, new_mode, __ATOMIC_RELEASE);
    if (old_mode != 0U && new_mode == 0U) {
        bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
        machine_sync_flush_all_harts(machine->m, need_jit);
    }
}
void ocriscv_machine_pflash_fill_range(ocriscv_machine_t *machine, int slot, uint64_t offset,
                                       uint64_t len, uint8_t fill_byte) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS || len == 0ULL) return;
    rv64_machine_t *m = machine->m;
    rv64_pflash_slot_t *pf = &m->pflash[(uint32_t)slot];
    if (pf->size == 0ULL || pf->chunks_64k == NULL || pf->default_fill == NULL) return;
    if (offset > pf->size || len > pf->size - offset) return;
    uint8_t fb = fill_byte;
    bool ptr_changed = false;
    uint64_t cur = offset, rem = len;
    bool allow_free = (m->num_harts == 1U);
    while (rem > 0ULL) {
        uint32_t c = (uint32_t)(cur >> RV_PFLASH_CHUNK_SHIFT);
        uint32_t in_chunk = (uint32_t)(cur & RV_PFLASH_CHUNK_MASK);
        uint32_t step = RV_PFLASH_CHUNK_SIZE - in_chunk;
        if ((uint64_t)step > rem) step = (uint32_t)rem;
        if (allow_free && in_chunk == 0U && step == RV_PFLASH_CHUNK_SIZE && (fb == 0x00U || fb == 0xFFU)) {
            if (pf->chunks_64k[c] != NULL) { free(pf->chunks_64k[c]); pf->chunks_64k[c] = NULL; ptr_changed = true; }
            if (pf->default_fill[c] != fb) { pf->default_fill[c] = fb; ptr_changed = true; }
        } else {
            uint8_t *ch = __atomic_load_n(&pf->chunks_64k[c], __ATOMIC_ACQUIRE);
            if (ch == NULL) {
                if (pf->default_fill[c] != fb) {
                    ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
                    if (ch == NULL) break;
                    memset(ch, pf->default_fill[c], RV_PFLASH_CHUNK_SIZE);
                    memset(ch + in_chunk, fb, step);
                    __atomic_store_n(&pf->chunks_64k[c], ch, __ATOMIC_RELEASE);
                    ptr_changed = true;
                }
            } else memset(ch + in_chunk, fb, step);
        }
        cur += (uint64_t)step; rem -= (uint64_t)step;
    }
    bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
    if (ptr_changed || need_jit) machine_sync_flush_all_harts(m, need_jit);
}
void ocriscv_machine_pflash_patch(ocriscv_machine_t *machine, int slot, uint64_t offset,
                                  const uint8_t *data, size_t len) {
    if (machine == NULL || machine->m == NULL || slot < 0 || slot >= (int)RV_MAX_PFLASH_SLOTS ||
        data == NULL || len == 0U) return;
    rv64_machine_t *m = machine->m;
    rv64_pflash_slot_t *pf = &m->pflash[(uint32_t)slot];
    if (pf->size == 0ULL || pf->chunks_64k == NULL || pf->default_fill == NULL) return;
    if (offset > pf->size || (uint64_t)len > pf->size - offset) return;
    bool allocated_new_chunk = false;
    uint64_t cur = offset; size_t rem = len; size_t src_pos = 0U;
    while (rem > 0U) {
        uint32_t c = (uint32_t)(cur >> RV_PFLASH_CHUNK_SHIFT);
        uint32_t in_chunk = (uint32_t)(cur & RV_PFLASH_CHUNK_MASK);
        size_t step = RV_PFLASH_CHUNK_SIZE - in_chunk;
        if (step > rem) step = rem;
        uint8_t *ch = __atomic_load_n(&pf->chunks_64k[c], __ATOMIC_ACQUIRE);
        if (ch == NULL) {
            ch = (uint8_t *)malloc(RV_PFLASH_CHUNK_SIZE);
            if (ch == NULL) break;
            memset(ch, pf->default_fill[c], RV_PFLASH_CHUNK_SIZE);
            __atomic_store_n(&pf->chunks_64k[c], ch, __ATOMIC_RELEASE);
            allocated_new_chunk = true;
        }
        memcpy(ch + in_chunk, data + src_pos, step);
        cur += (uint64_t)step; rem -= step; src_pos += step;
    }
    bool need_jit = (__atomic_load_n(&pf->has_jit_tb, __ATOMIC_ACQUIRE) != 0U);
    if (allocated_new_chunk || need_jit) machine_sync_flush_all_harts(m, need_jit);
}

/* Platform VRAM hooks (the C framebuffer device currently owns its own linear buffer;
 * these hooks let future shared-VRAM integration drive the native JIT fast path). */
uint32_t ocriscv_machine_configure_vram(ocriscv_machine_t *machine, uint64_t base_addr,
                                        uint32_t width, uint32_t height, uint32_t aperture_bytes,
                                        bool clear_memory) {
    (void)machine; (void)base_addr; (void)width; (void)height;
    (void)aperture_bytes; (void)clear_memory;
    return 0U;
}

uint32_t *ocriscv_machine_vram_pixels(ocriscv_machine_t *machine, uint32_t *out_width,
                                      uint32_t *out_height, uint64_t *out_aperture_bytes) {
    (void)machine;
    if (out_width) *out_width = 0;
    if (out_height) *out_height = 0;
    if (out_aperture_bytes) *out_aperture_bytes = 0;
    return NULL;
}

void ocriscv_machine_vram_mark_written(ocriscv_machine_t *machine, bool has_writes) {
    (void)machine; (void)has_writes;
}

void ocriscv_flush_tlb(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    tlb_flush(ctx);
    rv64_softmmu_sync_active(ctx);
}
void ocriscv_flush_jit(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL && ctx->jit != NULL) rv64_jit_flush(ctx);
}
void ocriscv_set_hart_state(ocriscv_machine_t *machine, uint32_t hart, int state) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx != NULL) __atomic_store_n(&ctx->hart_state, (uint32_t)state, __ATOMIC_RELEASE);
}
int ocriscv_get_hart_state(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    return ctx != NULL ? (int)__atomic_load_n(&ctx->hart_state, __ATOMIC_ACQUIRE) : -1;
}
uint64_t ocriscv_enqueue_rfence(ocriscv_machine_t *machine, uint32_t hart, uint32_t mask,
                                uint64_t va, uint64_t size) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL || mask == 0U) return 0ULL;
    return (uint64_t)rv64_enqueue_rfence_hart(ctx, mask, va, size);
}
uint64_t ocriscv_rfence_ack_seq(const ocriscv_machine_t *machine, uint32_t hart) {
    const rv64_cpu_t *ctx = ocriscv_hart_ptr_const(machine, hart);
    if (ctx == NULL) return 0ULL;
    return __atomic_load_n(&ctx->rfence_ack_seq, __ATOMIC_ACQUIRE);
}
bool ocriscv_poll_hart_async(ocriscv_machine_t *machine, uint32_t hart) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return false;
    return rv64_process_async_flags(ctx);
}
void ocriscv_set_live_wallclock(ocriscv_machine_t *machine, uint64_t anchor_mtime, bool enabled) {
    if (machine == NULL || machine->m == NULL) return;
    rv64_machine_t *m = machine->m;
    uint32_t seq = __atomic_load_n(&m->mtime_anchor_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_anchor_seq, (seq + 1U) | 1U, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    __atomic_store_n(&m->mtime_anchor_ns, rv_host_monotonic_ns(), __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_anchor_val, anchor_mtime, __ATOMIC_RELAXED);
    __atomic_store_n(&m->mtime_live_wallclock, enabled ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&m->mtime_anchor_seq, ((seq + 1U) | 1U) + 1U, __ATOMIC_RELEASE);
}
bool ocriscv_get_live_mtime(const ocriscv_machine_t *machine, uint64_t *out_mtime) {
    if (out_mtime != NULL) *out_mtime = 0ULL;
    if (machine == NULL || machine->m == NULL || out_mtime == NULL) return false;
    return rv_read_machine_live_mtime(machine->m, out_mtime);
}

void ocriscv_set_host_sbi_enabled(ocriscv_machine_t *machine, bool enabled) {
    if (machine == NULL || machine->m == NULL) return;
    for (uint32_t h = 0; h < machine->m->num_harts; ++h) {
        if (machine->m->harts[h] != NULL) {
            machine->m->harts[h]->host_sbi_enabled = enabled ? 1 : 0;
        }
    }
}

void ocriscv_boot_supervisor(ocriscv_machine_t *machine, uint32_t hart, uint64_t entry_pc,
                             uint64_t dtb_pa) {
    rv64_cpu_t *ctx = ocriscv_hart_ptr(machine, hart);
    if (ctx == NULL) return;
    cpu_reset(ctx, entry_pc);
    ctx->misa = (2ULL << 62) | (1ULL << 0) | (1ULL << 2) | (1ULL << 3) | (1ULL << 5) |
                (1ULL << 8) | (1ULL << 12) | (1ULL << 18) | (1ULL << 20) | (1ULL << 21);
    ctx->medeleg = 0xB1FFULL;
    ctx->mideleg = (1ULL << 1) | (1ULL << 5) | (1ULL << 9);
    ctx->mcounteren = 0x7ULL;
    ctx->satp = 0ULL;
    ctx->privilege = RV_PRIV_S;
    ctx->host_sbi_enabled = 1;
    ctx->regs[10] = 0ULL;
    ctx->regs[11] = dtb_pa;
    tlb_flush(ctx);
    rv64_softmmu_sync_active(ctx);
    if (ctx->jit != NULL) rv64_jit_flush(ctx);
}


/* ============================================================================
 * Pure-C VM snapshot export/import (OCRSNAP1 binary container)
 * ========================================================================== */
typedef struct snap_buf { uint8_t *data; size_t len, cap; bool fail; } snap_buf_t;
static void snap_put(snap_buf_t *b, const void *src, size_t n) {
    if (b->fail) return;
    if (n > SIZE_MAX - b->len) { b->fail = true; return; }
    size_t need = b->len + n;
    if (need > b->cap) {
        size_t nc = b->cap ? b->cap : 4096U;
        while (nc < need) { if (nc > SIZE_MAX / 2U) { nc = need; break; } nc *= 2U; }
        uint8_t *nd = (uint8_t *)realloc(b->data, nc);
        if (!nd) { b->fail = true; return; }
        b->data = nd; b->cap = nc;
    }
    if (n > 0) memcpy(b->data + b->len, src, n);
    b->len += n;
}
static void snap_put_u8(snap_buf_t *b, uint8_t v) { snap_put(b, &v, 1); }
static void snap_put_u32(snap_buf_t *b, uint32_t v) { uint8_t x[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)}; snap_put(b,x,4); }
static void snap_put_u64(snap_buf_t *b, uint64_t v) { uint8_t x[8]; for(int i=0;i<8;i++) x[i]=(uint8_t)(v>>(i*8)); snap_put(b,x,8); }
typedef struct snap_rd { const uint8_t *data; size_t len, pos; bool fail; } snap_rd_t;
static void snap_get(snap_rd_t *r, void *dst, size_t n) {
    if (r->fail || r->pos > r->len || n > r->len - r->pos) { r->fail = true; return; }
    if (n > 0) memcpy(dst, r->data + r->pos, n);
    r->pos += n;
}
static uint8_t snap_get_u8(snap_rd_t *r) { uint8_t v=0; snap_get(r,&v,1); return v; }
static uint32_t snap_get_u32(snap_rd_t *r) { uint8_t x[4]={0}; snap_get(r,x,4); return (uint32_t)x[0]|((uint32_t)x[1]<<8)|((uint32_t)x[2]<<16)|((uint32_t)x[3]<<24); }
static uint64_t snap_get_u64(snap_rd_t *r) { uint8_t x[8]={0}; snap_get(r,x,8); uint64_t v=0; for(int i=7;i>=0;i--) v=(v<<8)|x[i]; return v; }

bool ocriscv_snapshot_register(ocriscv_machine_t *machine, const char *name, void *user,
                               ocriscv_snapshot_save_fn save, ocriscv_snapshot_load_fn load) {
    if (machine == NULL || name == NULL || name[0] == '\0' || save == NULL || load == NULL) return false;
    for (ocriscv_snap_codec_t *c = machine->snap_codecs; c != NULL; c = c->next) {
        if (strcmp(c->name, name) == 0) {
            c->user = user; c->save = save; c->load = load;
            return true;
        }
    }
    ocriscv_snap_codec_t *c = (ocriscv_snap_codec_t *)calloc(1U, sizeof(*c));
    if (c == NULL) return false;
    size_t nl = strlen(name) + 1U;
    c->name = (char *)malloc(nl);
    if (c->name == NULL) { free(c); return false; }
    memcpy(c->name, name, nl);
    c->user = user; c->save = save; c->load = load;
    c->next = NULL;
    ocriscv_snap_codec_t **pp = &machine->snap_codecs;
    while (*pp != NULL) pp = &(*pp)->next;
    *pp = c;
    return true;
}

static void snap_put_hart_states(snap_buf_t *b, rv64_machine_t *m) {
    for (uint32_t h = 0; h < m->num_harts; ++h) {
        rv64_cpu_t *c = m->harts[h];
        if (c == NULL) { snap_put_u8(b, 0); continue; }
        snap_put_u8(b, 1);
        snap_put_u64(b, c->pc);
        snap_put(b, c->regs, sizeof(c->regs));
        snap_put(b, c->fregs, sizeof(c->fregs));
        snap_put_u32(b, (uint32_t)c->privilege);
        snap_put_u32(b, (uint32_t)c->host_sbi_enabled);
        snap_put_u32(b, (uint32_t)c->res_valid);
        snap_put_u32(b, (uint32_t)c->pending_ecall_len);
        snap_put_u32(b, c->hart_state);
        snap_put_u64(b, c->res_addr);
        snap_put_u64(b, c->lr_res_val);
        snap_put_u64(b, c->mstatus);
        snap_put_u64(b, c->misa);
        snap_put_u64(b, c->medeleg);
        snap_put_u64(b, c->mideleg);
        snap_put_u64(b, c->mie);
        snap_put_u64(b, c->mtvec);
        snap_put_u64(b, c->mcounteren);
        snap_put_u64(b, c->mscratch);
        snap_put_u64(b, c->mepc);
        snap_put_u64(b, c->mcause);
        snap_put_u64(b, c->mtval);
        snap_put_u64(b, c->mip);
        snap_put_u64(b, c->mcycle);
        snap_put_u64(b, c->minstret);
        snap_put_u64(b, c->stvec);
        snap_put_u64(b, c->scounteren);
        snap_put_u64(b, c->sscratch);
        snap_put_u64(b, c->sepc);
        snap_put_u64(b, c->scause);
        snap_put_u64(b, c->stval);
        snap_put_u64(b, c->satp);
        snap_put_u32(b, c->fcsr);
        snap_put(b, c->vregs, sizeof(c->vregs));
        snap_put_u64(b, c->vstart);
        snap_put_u64(b, c->vl);
        snap_put_u64(b, c->vtype);
        snap_put_u32(b, c->vcsr);
    }
}
static bool snap_get_hart_states(snap_rd_t *r, rv64_machine_t *m) {
    for (uint32_t h = 0; h < m->num_harts; ++h) {
        uint8_t present = snap_get_u8(r);
        if (r->fail) return false;
        rv64_cpu_t *c = m->harts[h];
        if (!present) continue;
        if (!c) return false;
        c->pc = snap_get_u64(r);
        snap_get(r, c->regs, sizeof(c->regs));
        snap_get(r, c->fregs, sizeof(c->fregs));
        c->privilege = (int32_t)snap_get_u32(r);
        c->host_sbi_enabled = (int32_t)snap_get_u32(r);
        c->res_valid = (int32_t)snap_get_u32(r);
        c->pending_ecall_len = (int32_t)snap_get_u32(r);
        c->hart_state = snap_get_u32(r);
        c->res_addr = snap_get_u64(r);
        c->lr_res_val = snap_get_u64(r);
        c->mstatus = snap_get_u64(r);
        c->misa = snap_get_u64(r);
        c->medeleg = snap_get_u64(r);
        c->mideleg = snap_get_u64(r);
        c->mie = snap_get_u64(r);
        c->mtvec = snap_get_u64(r);
        c->mcounteren = snap_get_u64(r);
        c->mscratch = snap_get_u64(r);
        c->mepc = snap_get_u64(r);
        c->mcause = snap_get_u64(r);
        c->mtval = snap_get_u64(r);
        c->mip = snap_get_u64(r);
        c->mcycle = snap_get_u64(r);
        c->minstret = snap_get_u64(r);
        c->stvec = snap_get_u64(r);
        c->scounteren = snap_get_u64(r);
        c->sscratch = snap_get_u64(r);
        c->sepc = snap_get_u64(r);
        c->scause = snap_get_u64(r);
        c->stval = snap_get_u64(r);
        c->satp = snap_get_u64(r);
        c->fcsr = snap_get_u32(r);
        snap_get(r, c->vregs, sizeof(c->vregs));
        c->vstart = snap_get_u64(r);
        c->vl = snap_get_u64(r);
        c->vtype = snap_get_u64(r);
        c->vcsr = snap_get_u32(r);
        if (r->fail) return false;
    }
    return !r->fail;
}
static bool snap_put_sections(snap_buf_t *b, ocriscv_machine_t *machine) {
    uint32_t codec_count = 0U;
    for (ocriscv_snap_codec_t *sc = machine->snap_codecs; sc != NULL; sc = sc->next) codec_count++;
    snap_put_u32(b, codec_count);
    for (ocriscv_snap_codec_t *sc = machine->snap_codecs; sc != NULL; sc = sc->next) {
        uint8_t *blob = NULL;
        size_t blen = 0U;
        if (!sc->save(sc->user, &blob, &blen) || (blen > 0U && blob == NULL)) {
            free(blob);
            b->fail = true;
            return false;
        }
        size_t nlen = strlen(sc->name);
        snap_put_u32(b, (uint32_t)nlen);
        snap_put(b, sc->name, nlen);
        snap_put_u32(b, (uint32_t)blen);
        snap_put(b, blob, blen);
        free(blob);
        if (b->fail) return false;
    }
    return !b->fail;
}
static bool snap_get_sections(snap_rd_t *r, ocriscv_machine_t *machine) {
    uint32_t section_count = snap_get_u32(r);
    if (r->fail || section_count > 1024U) return false;
    for (uint32_t si = 0; si < section_count; ++si) {
        uint32_t name_len = snap_get_u32(r);
        if (r->fail || name_len == 0U || name_len > 256U || name_len > r->len - r->pos) {
            r->fail = true;
            return false;
        }
        char name[257];
        snap_get(r, name, name_len);
        name[name_len] = '\0';
        uint32_t data_len = snap_get_u32(r);
        if (r->fail || data_len > r->len - r->pos) {
            r->fail = true;
            return false;
        }
        const uint8_t *payload = r->data + r->pos;
        r->pos += data_len;
        ocriscv_snap_codec_t *codec = NULL;
        for (ocriscv_snap_codec_t *sc = machine->snap_codecs; sc != NULL; sc = sc->next) {
            if (strcmp(sc->name, name) == 0) { codec = sc; break; }
        }
        if (codec != NULL && !codec->load(codec->user, payload, (size_t)data_len)) {
            return false;
        }
    }
    return !r->fail;
}
static void snap_flush_restored(rv64_machine_t *m) {
    for (uint32_t h = 0; h < m->num_harts; ++h) {
        if (!m->harts[h]) continue;
        tlb_flush(m->harts[h]);
        rv64_softmmu_sync_active(m->harts[h]);
        if (m->harts[h]->jit) rv64_jit_flush(m->harts[h]);
    }
}

uint8_t *ocriscv_snapshot_export(ocriscv_machine_t *machine, size_t *out_len) {
    if (out_len) *out_len = 0;
    if (machine == NULL || machine->m == NULL) return NULL;
    rv64_machine_t *m = machine->m;
    snap_buf_t b; memset(&b, 0, sizeof(b));
    snap_put(&b, "OCRSNAP1", 8);
    snap_put_u32(&b, 2U);
    snap_put_u64(&b, m->ram_base);
    snap_put_u64(&b, m->ram_size);
    snap_put_u32(&b, m->num_harts);
    uint32_t saved_pages = 0;
    for (uint32_t i = 0; i < m->page_count; ++i) if (m->pages && m->pages[i] != NULL) saved_pages++;
    snap_put_u32(&b, saved_pages);
    if (m->pages) {
        for (uint32_t i = 0; i < m->page_count; ++i) {
            if (m->pages[i] == NULL) continue;
            uint32_t plen = ram_page_length_m(m, i);
            snap_put_u32(&b, i);
            snap_put_u32(&b, plen);
            snap_put(&b, m->pages[i], plen);
        }
    }
    snap_put_hart_states(&b, m);
    (void)snap_put_sections(&b, machine);
    if (b.fail) { free(b.data); return NULL; }
    if (out_len) *out_len = b.len;
    return b.data;
}
bool ocriscv_snapshot_import(ocriscv_machine_t *machine, const uint8_t *data, size_t len) {
    if (machine == NULL || machine->m == NULL || data == NULL) return false;
    rv64_machine_t *m = machine->m;
    snap_rd_t r; memset(&r, 0, sizeof(r)); r.data = data; r.len = len;
    char magic[8]; snap_get(&r, magic, 8);
    if (r.fail || memcmp(magic, "OCRSNAP1", 8) != 0) return false;
    uint32_t version = snap_get_u32(&r);
    uint64_t ram_base = snap_get_u64(&r), ram_size = snap_get_u64(&r);
    uint32_t num_harts = snap_get_u32(&r);
    if (r.fail || (version != 1U && version != 2U) ||
        ram_base != m->ram_base || ram_size != m->ram_size || num_harts != m->num_harts) return false;
    uint32_t saved_pages = snap_get_u32(&r);
    if (r.fail || saved_pages > m->page_count) return false;
    ram_clear_m(m);
    rv64_cpu_t *single_ctx = (m->num_harts == 1U) ? m->harts[0] : NULL;
    for (uint32_t k = 0; k < saved_pages; ++k) {
        uint32_t idx = snap_get_u32(&r), plen = snap_get_u32(&r);
        if (r.fail || idx >= m->page_count || plen > RV_RAM_PAGE_SIZE || plen > r.len - r.pos) { ram_clear_m(m); return false; }
        uint8_t *pg = ram_get_or_alloc_page_m(m, single_ctx, idx);
        if (!pg) { ram_clear_m(m); return false; }
        uint32_t expected = ram_page_length_m(m, idx);
        uint32_t copy_len = plen < expected ? plen : expected;
        if (copy_len > 0) memcpy(pg, r.data + r.pos, copy_len);
        r.pos += plen;
    }
    if (!snap_get_hart_states(&r, m)) { ram_clear_m(m); return false; }
    if (version >= 2U && !snap_get_sections(&r, machine)) return false;
    snap_flush_restored(m);
    return true;
}

#define SNAP_FILE_HDR_SIZE 4096U
#define SNAP_FILE_VERSION  3U
static uint32_t snap_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t snap_le64(const uint8_t *p) {
    uint64_t v = 0ULL;
    for (int i = 7; i >= 0; --i) v = (v << 8) | (uint64_t)p[i];
    return v;
}
static void snap_store_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void snap_store_le64(uint8_t *p, uint64_t v) {
    for (int i = 0; i < 8; ++i) { p[i] = (uint8_t)v; v >>= 8; }
}
static bool snap_align_up_4k(uint64_t v, uint64_t *out) {
    if (v > UINT64_MAX - (SNAP_FILE_HDR_SIZE - 1U)) return false;
    *out = (v + (SNAP_FILE_HDR_SIZE - 1U)) & ~((uint64_t)SNAP_FILE_HDR_SIZE - 1ULL);
    return true;
}
static void snap_build_v3_header(uint8_t hdr[SNAP_FILE_HDR_SIZE], uint64_t ram_base,
                                 uint64_t ram_size, uint32_t num_harts, uint64_t meta_len,
                                 uint64_t ram_offset, uint64_t ram_image_len, uint32_t page_count) {
    memset(hdr, 0, SNAP_FILE_HDR_SIZE);
    memcpy(hdr, "OCRSNAP1", 8);
    snap_store_le32(hdr + 8, SNAP_FILE_VERSION);
    snap_store_le32(hdr + 12, SNAP_FILE_HDR_SIZE);
    snap_store_le64(hdr + 16, ram_base);
    snap_store_le64(hdr + 24, ram_size);
    snap_store_le32(hdr + 32, num_harts);
    snap_store_le32(hdr + 36, 1U); /* bit0: sparse file-backed RAM image */
    snap_store_le64(hdr + 40, SNAP_FILE_HDR_SIZE);
    snap_store_le64(hdr + 48, meta_len);
    snap_store_le64(hdr + 56, ram_offset);
    snap_store_le64(hdr + 64, ram_image_len);
    snap_store_le32(hdr + 72, page_count);
}
static bool snap_parse_v3_header(const uint8_t hdr[SNAP_FILE_HDR_SIZE], rv64_machine_t *m,
                                 uint64_t *out_meta_len, uint64_t *out_ram_offset,
                                 uint64_t *out_ram_image_len) {
    if (memcmp(hdr, "OCRSNAP1", 8) != 0 || snap_le32(hdr + 8) != SNAP_FILE_VERSION ||
        snap_le32(hdr + 12) != SNAP_FILE_HDR_SIZE) return false;
    uint64_t ram_base = snap_le64(hdr + 16), ram_size = snap_le64(hdr + 24);
    uint32_t num_harts = snap_le32(hdr + 32);
    uint64_t meta_offset = snap_le64(hdr + 40), meta_len = snap_le64(hdr + 48);
    uint64_t ram_offset = snap_le64(hdr + 56), ram_image_len = snap_le64(hdr + 64);
    uint32_t page_count = snap_le32(hdr + 72);
    if (ram_base != m->ram_base || ram_size != m->ram_size || num_harts != m->num_harts ||
        page_count != m->page_count || meta_offset != SNAP_FILE_HDR_SIZE) return false;
    uint64_t expected_ram_len = 0ULL;
    if (!snap_align_up_4k(ram_size, &expected_ram_len) || ram_image_len != expected_ram_len) return false;
    if ((ram_offset & (SNAP_FILE_HDR_SIZE - 1ULL)) != 0ULL) return false;
    uint64_t meta_end = 0ULL;
    if (meta_len > UINT64_MAX - meta_offset) return false;
    meta_end = meta_offset + meta_len;
    if (ram_offset < meta_end) return false;
    if (ram_offset > UINT64_MAX - ram_image_len) return false;
    *out_meta_len = meta_len;
    *out_ram_offset = ram_offset;
    *out_ram_image_len = ram_image_len;
    return true;
}

#if !defined(_WIN32)
static bool snap_fd_write_all(int fd, const void *data, size_t len, uint64_t off) {
    const uint8_t *p = (const uint8_t *)data;
    while (len > 0U) {
        size_t chunk = len > (size_t)(1U << 30) ? (size_t)(1U << 30) : len;
        ssize_t n = pwrite(fd, p, chunk, (off_t)off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p += (size_t)n;
        len -= (size_t)n;
        off += (uint64_t)n;
    }
    return true;
}
static bool snap_fd_read_all(int fd, void *data, size_t len, uint64_t off) {
    uint8_t *p = (uint8_t *)data;
    while (len > 0U) {
        size_t chunk = len > (size_t)(1U << 30) ? (size_t)(1U << 30) : len;
        ssize_t n = pread(fd, p, chunk, (off_t)off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p += (size_t)n;
        len -= (size_t)n;
        off += (uint64_t)n;
    }
    return true;
}
static bool snap_page_is_zero(const uint8_t *p, uint32_t len) {
    static const uint8_t zeros[RV_RAM_PAGE_SIZE];
    return memcmp(p, zeros, len) == 0;
}
static bool snap_save_v3_file(ocriscv_machine_t *machine, const char *path) {
    if (machine == NULL || machine->m == NULL || path == NULL) return false;
    rv64_machine_t *m = machine->m;
    snap_buf_t meta; memset(&meta, 0, sizeof(meta));
    uint32_t saved_pages = 0U;
    if (m->pages != NULL) {
        for (uint32_t i = 0; i < m->page_count; ++i) {
            if (__atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE) != NULL) saved_pages++;
        }
    }
    snap_put_u32(&meta, saved_pages);
    if (saved_pages > 0U) {
        if (m->pages == NULL) { free(meta.data); return false; }
        for (uint32_t i = 0; i < m->page_count; ++i) {
            if (__atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE) == NULL) continue;
            snap_put_u32(&meta, i);
            snap_put_u32(&meta, ram_page_length_m(m, i));
        }
    }
    snap_put_hart_states(&meta, m);
    if (!snap_put_sections(&meta, machine) || meta.fail) {
        free(meta.data);
        return false;
    }
    uint64_t meta_len = (uint64_t)meta.len;
    uint64_t meta_end = SNAP_FILE_HDR_SIZE + meta_len;
    uint64_t ram_offset = 0ULL, ram_image_len = 0ULL;
    if (!snap_align_up_4k(meta_end, &ram_offset) ||
        !snap_align_up_4k(m->ram_size, &ram_image_len) ||
        ram_offset > UINT64_MAX - ram_image_len) {
        free(meta.data);
        return false;
    }
    uint64_t file_size = ram_offset + ram_image_len;
    if ((uint64_t)(off_t)ram_offset != ram_offset || (uint64_t)(off_t)file_size != file_size) {
        free(meta.data);
        return false;
    }
    uint8_t hdr[SNAP_FILE_HDR_SIZE];
    snap_build_v3_header(hdr, m->ram_base, m->ram_size, m->num_harts,
                         meta_len, ram_offset, ram_image_len, m->page_count);
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) { free(meta.data); return false; }
    bool ok = ftruncate(fd, (off_t)file_size) == 0 &&
              snap_fd_write_all(fd, hdr, SNAP_FILE_HDR_SIZE, 0ULL) &&
              snap_fd_write_all(fd, meta.data, meta.len, SNAP_FILE_HDR_SIZE);
    free(meta.data);
    if (ok && saved_pages > 0U && m->pages != NULL) {
        for (uint32_t i = 0; i < m->page_count; ++i) {
            const uint8_t *page = __atomic_load_n(&m->pages[i], __ATOMIC_ACQUIRE);
            if (page == NULL) continue;
            uint32_t plen = ram_page_length_m(m, i);
            if (plen == 0U || snap_page_is_zero(page, plen)) continue;
            uint64_t off = ram_offset + (uint64_t)i * (uint64_t)RV_RAM_PAGE_SIZE;
            if (!snap_fd_write_all(fd, page, plen, off)) { ok = false; break; }
        }
    }
    if (close(fd) != 0) ok = false;
    if (!ok) unlink(path);
    return ok;
}
static bool snap_load_v3_file(ocriscv_machine_t *machine, const char *path) {
    if (machine == NULL || machine->m == NULL || path == NULL) return false;
    rv64_machine_t *m = machine->m;
    int fd = open(path, O_RDONLY);
    if (fd < 0) return false;
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size < (off_t)SNAP_FILE_HDR_SIZE) { close(fd); return false; }
    uint64_t file_size = (uint64_t)st.st_size;
    uint8_t hdr[SNAP_FILE_HDR_SIZE];
    if (!snap_fd_read_all(fd, hdr, SNAP_FILE_HDR_SIZE, 0ULL)) { close(fd); return false; }
    uint64_t meta_len = 0ULL, ram_offset = 0ULL, ram_image_len = 0ULL;
    if (!snap_parse_v3_header(hdr, m, &meta_len, &ram_offset, &ram_image_len)) { close(fd); return false; }
    if (meta_len > (uint64_t)SIZE_MAX || meta_len > UINT64_MAX - SNAP_FILE_HDR_SIZE ||
        SNAP_FILE_HDR_SIZE + meta_len > file_size ||
        ram_image_len > (uint64_t)SIZE_MAX ||
        ram_offset > file_size || ram_image_len > file_size - ram_offset) {
        close(fd);
        return false;
    }
    uint8_t *meta = (uint8_t *)malloc((size_t)(meta_len > 0U ? meta_len : 1U));
    if (meta == NULL) { close(fd); return false; }
    if (meta_len > 0U && !snap_fd_read_all(fd, meta, (size_t)meta_len, SNAP_FILE_HDR_SIZE)) {
        free(meta); close(fd); return false;
    }
    void *map = NULL;
    if (ram_image_len > 0U) {
        map = mmap(NULL, (size_t)ram_image_len, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd, (off_t)ram_offset);
        if (map == MAP_FAILED) { map = NULL; free(meta); close(fd); return false; }
    }
    close(fd);
    fd = -1;
    bool success = false, committed = false;
    uint32_t *idxs = NULL;
    snap_rd_t r; memset(&r, 0, sizeof(r));
    r.data = meta; r.len = (size_t)meta_len;
    uint32_t saved_pages = snap_get_u32(&r);
    if (r.fail || saved_pages > m->page_count || (saved_pages > 0U && m->pages == NULL)) goto done;
    if (saved_pages > 0U) {
        idxs = (uint32_t *)malloc((size_t)saved_pages * sizeof(*idxs));
        if (idxs == NULL) goto done;
    }
    for (uint32_t k = 0; k < saved_pages; ++k) {
        uint32_t idx = snap_get_u32(&r), plen = snap_get_u32(&r);
        if (r.fail || idx >= m->page_count || plen != ram_page_length_m(m, idx)) goto done;
        idxs[k] = idx;
    }
    ram_clear_m(m);
    committed = true;
    if (map != NULL) {
        m->ram_cow_base = (uint8_t *)map;
        m->ram_cow_len = (size_t)ram_image_len;
        for (uint32_t k = 0; k < saved_pages; ++k) {
            uint32_t idx = idxs[k];
            __atomic_store_n(&m->pages[idx], m->ram_cow_base + (size_t)idx * (size_t)RV_RAM_PAGE_SIZE,
                             __ATOMIC_RELEASE);
        }
    }
    if (snap_get_hart_states(&r, m) && snap_get_sections(&r, machine)) {
        snap_flush_restored(m);
        success = true;
    }
done:
    if (!success) {
        if (committed) {
            ram_clear_m(m);
        } else if (map != NULL) {
            munmap(map, (size_t)ram_image_len);
        }
    }
    if (fd >= 0) close(fd);
    free(idxs);
    free(meta);
    return success;
}
#endif /* !_WIN32 */

bool ocriscv_snapshot_save_file(ocriscv_machine_t *machine, const char *path) {
    if (!path) return false;
#if !defined(_WIN32)
    return snap_save_v3_file(machine, path);
#else
    size_t len = 0;
    uint8_t *blob = ocriscv_snapshot_export(machine, &len);
    if (!blob) return false;
    FILE *f = fopen(path, "wb");
    if (!f) { free(blob); return false; }
    bool ok = fwrite(blob, 1, len, f) == len && fclose(f) == 0;
    if (!ok) fclose(f);
    free(blob);
    return ok;
#endif
}
bool ocriscv_snapshot_load_file(ocriscv_machine_t *machine, const char *path) {
    if (!path) return false;
#if !defined(_WIN32)
    {
        int fd = open(path, O_RDONLY);
        if (fd < 0) return false;
        uint8_t peek[12];
        bool is_v3 = false;
        if (snap_fd_read_all(fd, peek, sizeof(peek), 0ULL) &&
            memcmp(peek, "OCRSNAP1", 8) == 0 && snap_le32(peek + 8) == SNAP_FILE_VERSION) {
            is_v3 = true;
        }
        close(fd);
        if (is_v3) return snap_load_v3_file(machine, path);
    }
#endif
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    long end = ftell(f);
    if (end <= 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return false; }
    uint8_t *buf = (uint8_t *)malloc((size_t)end);
    if (!buf) { fclose(f); return false; }
    bool ok = fread(buf, 1, (size_t)end, f) == (size_t)end;
    fclose(f);
    if (ok) ok = ocriscv_snapshot_import(machine, buf, (size_t)end);
    free(buf);
    return ok;
}

#ifndef OCRISCV_NO_JNI
/* ============================================================================
 * Pure-C platform/host-services JNI bridge (com.ocriscv.platform.NativePlatformBridge)
 * ========================================================================== */
static char *npb_utf(JNIEnv *env, jstring js) {
    if (!js) return NULL;
    const char *u = (*env)->GetStringUTFChars(env, js, NULL);
    if (!u) return NULL;
    char *copy = (char *)malloc(strlen(u) + 1U);
    if (copy) memcpy(copy, u, strlen(u) + 1U);
    (*env)->ReleaseStringUTFChars(env, js, u);
    return copy;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeVersion(JNIEnv *env, jclass cls) {
    (void)env; (void)cls; return 1;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskProbe(
        JNIEnv *env, jclass cls, jstring jpath, jlongArray jout) {
    (void)cls;
    char *path = npb_utf(env, jpath); if (!path) return -1;
    ocriscv_disk_image_info_t info;
    bool ok = ocriscv_disk_image_probe(path, &info);
    free(path);
    if (!ok) return -1;
    if (jout) {
        jlong vals[3];
        vals[0] = (jlong)info.virtual_size_bytes;
        vals[1] = info.exact_size ? 1 : 0;
        vals[2] = info.read_only ? 1 : 0;
        (*env)->SetLongArrayRegion(env, jout, 0, 3, vals);
    }
    return (jint)info.format;
}
JNIEXPORT jstring JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskFormatName(
        JNIEnv *env, jclass cls, jint fmt) {
    (void)cls;
    const char *name = ocriscv_disk_image_format_name((ocriscv_disk_image_format_t)fmt);
    return (*env)->NewStringUTF(env, name ? name : "unknown");
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskOpen(
        JNIEnv *env, jclass cls, jstring jpath, jboolean read_only) {
    (void)cls;
    char *path = npb_utf(env, jpath); if (!path) return 0;
    ocriscv_disk_image_format_t fmt = OCRISCV_DISK_IMG_UNKNOWN;
    ocriscv_block_backend_t *be = ocriscv_block_backend_open_image(path, read_only != 0, &fmt);
    free(path);
    return (jlong)(intptr_t)be;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskSize(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    return be ? (jlong)ocriscv_block_backend_size(be) : 0;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jbyteArray dst, jint dst_off, jint len) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    if (!be || !dst || dst_off < 0 || len < 0) return -1;
    jsize alen = (*env)->GetArrayLength(env, dst);
    if ((jlong)dst_off + len > alen) return -1;
    jbyte *buf = (*env)->GetByteArrayElements(env, dst, NULL);
    if (!buf) return -1;
    bool ok = ocriscv_block_backend_read(be, (uint64_t)offset, buf + dst_off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, dst, buf, 0);
    return ok ? len : -1;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jbyteArray src, jint src_off, jint len) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    if (!be || !src || src_off < 0 || len < 0) return -1;
    jsize alen = (*env)->GetArrayLength(env, src);
    if ((jlong)src_off + len > alen) return -1;
    jbyte *buf = (*env)->GetByteArrayElements(env, src, NULL);
    if (!buf) return -1;
    bool ok = ocriscv_block_backend_write(be, (uint64_t)offset, buf + src_off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, src, buf, JNI_ABORT);
    return ok ? len : -1;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeDiskClose(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    if (be) ocriscv_block_backend_destroy(be);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeIsoReadFile(
        JNIEnv *env, jclass cls, jstring jiso, jstring jfile, jint max_bytes) {
    (void)cls;
    char *iso = npb_utf(env, jiso), *file = npb_utf(env, jfile);
    if (!iso || !file) { free(iso); free(file); return NULL; }
    size_t len = 0;
    uint8_t *buf = ocriscv_iso9660_read_file(iso, file, &len);
    free(iso); free(file);
    if (!buf) return NULL;
    if (max_bytes > 0 && len > (size_t)max_bytes) len = (size_t)max_bytes;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (arr && len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)len, (const jbyte *)buf);
    free(buf);
    return arr;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeIsoList(
        JNIEnv *env, jclass cls, jstring jiso, jstring jdir) {
    (void)cls;
    char *iso = npb_utf(env, jiso), *dir = npb_utf(env, jdir);
    if (!iso) { free(dir); return NULL; }
    ocriscv_iso_entry_t entries[256];
    int n = ocriscv_iso9660_list(iso, dir ? dir : "/", entries, 256);
    free(iso); free(dir);
    if (n < 0) return NULL;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) return NULL;
    jobjectArray out = (*env)->NewObjectArray(env, n, str_cls, NULL);
    if (!out) return NULL;
    for (int i = 0; i < n; ++i) {
        char line[400];
        snprintf(line, sizeof(line), "%c|%s|%u|%u", entries[i].is_dir ? 'd' : '-', entries[i].name,
                 entries[i].size, entries[i].lba);
        jstring s = (*env)->NewStringUTF(env, line);
        (*env)->SetObjectArrayElement(env, out, i, s);
        (*env)->DeleteLocalRef(env, s);
    }
    return out;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeAdpcmEncodedSize(
        JNIEnv *env, jclass cls, jint samples, jint channels) {
    (void)env; (void)cls; return (jint)ocriscv_ima_adpcm_encoded_size(samples, channels);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeAdpcmEncode(
        JNIEnv *env, jclass cls, jshortArray jpcm, jint pcm_offset, jint samples, jint channels) {
    (void)cls;
    int total = ocriscv_ima_adpcm_encoded_size(samples, channels);
    if (total <= 0 || !jpcm || pcm_offset < 0) return NULL;
    jsize plen = (*env)->GetArrayLength(env, jpcm);
    if ((jlong)pcm_offset + (jlong)samples * channels > plen) return NULL;
    jshort *pcm = (*env)->GetShortArrayElements(env, jpcm, NULL);
    if (!pcm) return NULL;
    uint8_t *out = (uint8_t *)malloc((size_t)total);
    int n = out ? ocriscv_ima_adpcm_encode_frame((const int16_t *)pcm, pcm_offset, samples, channels, out, total) : -1;
    (*env)->ReleaseShortArrayElements(env, jpcm, pcm, JNI_ABORT);
    if (n <= 0) { free(out); return NULL; }
    jbyteArray arr = (*env)->NewByteArray(env, n);
    if (arr) (*env)->SetByteArrayRegion(env, arr, 0, n, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeAdpcmEncodeInto(
        JNIEnv *env, jclass cls, jshortArray jpcm, jint pcm_offset, jint samples, jint channels,
        jbyteArray jout, jint out_offset) {
    (void)cls;
    int total = ocriscv_ima_adpcm_encoded_size(samples, channels);
    if (total <= 0 || !jpcm || !jout || pcm_offset < 0 || out_offset < 0) return -1;
    jsize plen = (*env)->GetArrayLength(env, jpcm), olen = (*env)->GetArrayLength(env, jout);
    if ((jlong)pcm_offset + (jlong)samples * channels > plen || (jlong)out_offset + total > olen) return -1;
    jshort *pcm = (*env)->GetShortArrayElements(env, jpcm, NULL);
    if (!pcm) return -1;
    jbyte *out = (*env)->GetByteArrayElements(env, jout, NULL);
    if (!out) { (*env)->ReleaseShortArrayElements(env, jpcm, pcm, JNI_ABORT); return -1; }
    int n = ocriscv_ima_adpcm_encode_frame((const int16_t *)pcm, pcm_offset, samples, channels,
                                           (uint8_t *)out + out_offset, total);
    (*env)->ReleaseShortArrayElements(env, jpcm, pcm, JNI_ABORT);
    (*env)->ReleaseByteArrayElements(env, jout, out, 0);
    return n;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeAdpcmDecode(
        JNIEnv *env, jclass cls, jbyteArray jin, jint in_off, jint in_len, jint samples, jint channels,
        jshortArray jout, jint out_offset) {
    (void)cls;
    int expected = ocriscv_ima_adpcm_encoded_size(samples, channels);
    if (expected <= 0 || !jin || !jout || in_off < 0 || in_len < expected || out_offset < 0) return -1;
    jsize ilen = (*env)->GetArrayLength(env, jin), olen = (*env)->GetArrayLength(env, jout);
    if ((jlong)in_off + in_len > ilen) return -1;
    if ((jlong)out_offset + (jlong)samples * channels > olen) return -1;
    jbyte *in = (*env)->GetByteArrayElements(env, jin, NULL);
    jshort *out = (*env)->GetShortArrayElements(env, jout, NULL);
    if (!in || !out) {
        if (in) (*env)->ReleaseByteArrayElements(env, jin, in, JNI_ABORT);
        if (out) (*env)->ReleaseShortArrayElements(env, jout, out, JNI_ABORT);
        return -1;
    }
    int n = ocriscv_ima_adpcm_decode_frame((const uint8_t *)in + in_off, in_len, samples, channels,
                                           (int16_t *)out + out_offset, samples * channels);
    (*env)->ReleaseByteArrayElements(env, jin, in, JNI_ABORT);
    (*env)->ReleaseShortArrayElements(env, jout, out, 0);
    return n;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePe32PlusInspect(
        JNIEnv *env, jclass cls, jbyteArray jdata) {
    (void)cls;
    if (!jdata) return NULL;
    jsize len = (*env)->GetArrayLength(env, jdata);
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL);
    if (!data) return NULL;
    ocriscv_pe32plus_info_t info;
    bool ok = ocriscv_pe32plus_inspect((const uint8_t *)data, (size_t)len, &info);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
    if (!ok) return NULL;
    jlong vals[8] = { (jlong)info.image_base, (jlong)info.entry_rva, (jlong)info.size_of_image,
                      (jlong)info.size_of_headers, (jlong)info.section_alignment, (jlong)info.subsystem,
                      (jlong)info.reloc_rva, (jlong)info.reloc_size };
    jlongArray out = (*env)->NewLongArray(env, 8);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 8, vals);
    return out;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePe32PlusLoad(
        JNIEnv *env, jclass cls, jlong machine_handle, jbyteArray jdata, jlong load_addr) {
    (void)cls;
    if (!jdata) return NULL;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)(uintptr_t)machine_handle;
    if (!machine) return NULL;
    jsize len = (*env)->GetArrayLength(env, jdata);
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL);
    if (!data) return NULL;
    ocriscv_pe_load_result_t lr;
    bool ok = ocriscv_pe32plus_load(machine, (const uint8_t *)data, (size_t)len, (uint64_t)load_addr, &lr);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
    if (!ok) return NULL;
    jlong vals[4] = { (jlong)lr.entry_pc, (jlong)lr.load_address, (jlong)lr.image_size, (jlong)lr.subsystem };
    jlongArray out = (*env)->NewLongArray(env, 4);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 4, vals);
    return out;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatList(
        JNIEnv *env, jclass cls, jlong handle, jstring jpath) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    char *path = npb_utf(env, jpath);
    if (!be) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(be);
    if (!fs) { free(path); return NULL; }
    ocriscv_fat_entry_t ents[256];
    int n = ocriscv_fat_list(fs, path ? path : "/", ents, 256);
    free(path); ocriscv_fat_close(fs);
    if (n < 0) return NULL;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) return NULL;
    jobjectArray out = (*env)->NewObjectArray(env, n, str_cls, NULL);
    if (!out) return NULL;
    for (int i = 0; i < n; ++i) {
        char line[400];
        snprintf(line, sizeof(line), "%c|%s|%u", ents[i].directory ? 'd' : '-', ents[i].name, ents[i].size);
        jstring s = (*env)->NewStringUTF(env, line);
        (*env)->SetObjectArrayElement(env, out, i, s);
        (*env)->DeleteLocalRef(env, s);
    }
    return out;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatReadFile(
        JNIEnv *env, jclass cls, jlong handle, jstring jpath, jlong max_bytes) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    char *path = npb_utf(env, jpath);
    if (!be || !path) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(be);
    if (!fs) { free(path); return NULL; }
    size_t len = 0;
    uint8_t *buf = ocriscv_fat_read_file(fs, path, (uint64_t)max_bytes, &len);
    free(path); ocriscv_fat_close(fs);
    if (!buf) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (arr && len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)len, (const jbyte *)buf);
    free(buf);
    return arr;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFirmwareScan(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)handle;
    if (!be) return NULL;
    ocriscv_firmware_scan_t sc;
    if (!ocriscv_firmware_scan_backend(be, &sc)) return NULL;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) return NULL;
    jobjectArray out = (*env)->NewObjectArray(env, sc.partition_count + 1, str_cls, NULL);
    if (!out) return NULL;
    char head[128];
    snprintf(head, sizeof(head), "flags|gpt=%d|mbr=%d|iso=%d|preferred=%d",
             sc.has_gpt ? 1 : 0, sc.has_mbr ? 1 : 0, sc.has_iso9660 ? 1 : 0, sc.preferred_esp);
    jstring hs = (*env)->NewStringUTF(env, head);
    (*env)->SetObjectArrayElement(env, out, 0, hs); (*env)->DeleteLocalRef(env, hs);
    for (int i = 0; i < sc.partition_count; ++i) {
        const ocriscv_firmware_partition_t *p = &sc.partitions[i];
        char line[256];
        snprintf(line, sizeof(line), "%d|%d|%llu|%llu|%llu|%llu|%d", p->number, p->scheme,
                 (unsigned long long)p->byte_offset, (unsigned long long)p->byte_length,
                 (unsigned long long)p->start_lba, (unsigned long long)p->lba_count, p->esp ? 1 : 0);
        jstring s = (*env)->NewStringUTF(env, line);
        (*env)->SetObjectArrayElement(env, out, i + 1, s); (*env)->DeleteLocalRef(env, s);
    }
    return out;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUefiLoadFromDisk(
        JNIEnv *env, jclass cls, jlong machine_handle, jlong disk_handle, jlong load_addr, jstring jpath) {
    (void)cls;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)(uintptr_t)machine_handle;
    ocriscv_block_backend_t *be = (ocriscv_block_backend_t *)(intptr_t)disk_handle;
    char *path = npb_utf(env, jpath);
    if (!machine || !be) { free(path); return NULL; }
    ocriscv_uefi_boot_result_t br;
    bool ok = ocriscv_uefi_load_from_disk(machine, be, (uint64_t)load_addr, path, &br);
    free(path);
    if (!ok) return NULL;
    jlong vals[4] = { (jlong)br.entry_pc, (jlong)br.load_address, (jlong)br.image_size, (jlong)br.partition_scheme };
    jlongArray out = (*env)->NewLongArray(env, 4);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 4, vals);
    return out;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconCreate(
        JNIEnv *env, jclass cls) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_syscon_create();
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_syscon_destroy((ocriscv_syscon_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_syscon_t *s = (ocriscv_syscon_t *)(intptr_t)handle;
    ocriscv_device_t *d = ocriscv_syscon_device(s);
    if (!d || !d->ops || !d->ops->read) return 0;
    return (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_syscon_t *s = (ocriscv_syscon_t *)(intptr_t)handle;
    ocriscv_device_t *d = ocriscv_syscon_device(s);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_syscon_t *s = (ocriscv_syscon_t *)(intptr_t)handle;
    ocriscv_device_t *d = ocriscv_syscon_device(s);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconAction(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_syscon_requested_action((const ocriscv_syscon_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeSysconClear(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_syscon_clear_action((ocriscv_syscon_t *)(intptr_t)handle);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeZlibCompress(
        JNIEnv *env, jclass cls, jbyteArray jsrc) {
    (void)cls;
    if (!jsrc) return NULL;
    jsize len = (*env)->GetArrayLength(env, jsrc);
    jbyte *src = (*env)->GetByteArrayElements(env, jsrc, NULL);
    if (!src) return NULL;
    size_t olen = 0;
    uint8_t *out = ocriscv_zlib_compress_stored(src, (size_t)len, &olen);
    (*env)->ReleaseByteArrayElements(env, jsrc, src, JNI_ABORT);
    if (!out) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeZlibDecompress(
        JNIEnv *env, jclass cls, jbyteArray jsrc, jint max_out) {
    (void)cls;
    if (!jsrc || max_out <= 0) return NULL;
    jsize len = (*env)->GetArrayLength(env, jsrc);
    jbyte *src = (*env)->GetByteArrayElements(env, jsrc, NULL);
    if (!src) return NULL;
    size_t olen = 0;
    uint8_t *out = ocriscv_zlib_decompress(src, (size_t)len, &olen, (size_t)max_out);
    (*env)->ReleaseByteArrayElements(env, jsrc, src, JNI_ABORT);
    if (!out) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNvramEncode(
        JNIEnv *env, jclass cls, jint flash_size, jbyteArray jtags, jbyteArray jliterals) {
    (void)cls;
    if (!jtags || flash_size <= 0) return NULL;
    jsize tag_len = (*env)->GetArrayLength(env, jtags);
    jbyte *tags = (*env)->GetByteArrayElements(env, jtags, NULL);
    if (!tags) return NULL;
    jsize lit_len = jliterals ? (*env)->GetArrayLength(env, jliterals) : 0;
    jbyte *lits = jliterals ? (*env)->GetByteArrayElements(env, jliterals, NULL) : NULL;
    if (jliterals && !lits) {
        (*env)->ReleaseByteArrayElements(env, jtags, tags, JNI_ABORT);
        return NULL;
    }
    size_t olen = 0;
    uint8_t *out = ocriscv_uefi_nvram_encode_sparse((uint32_t)flash_size, 4096U,
        (const uint8_t *)tags, (size_t)tag_len, (const uint8_t *)lits, (size_t)lit_len, &olen);
    (*env)->ReleaseByteArrayElements(env, jtags, tags, JNI_ABORT);
    if (lits) (*env)->ReleaseByteArrayElements(env, jliterals, lits, JNI_ABORT);
    if (!out) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNvramDecode(
        JNIEnv *env, jclass cls, jbyteArray jencoded, jint flash_size, jboolean require_fvh) {
    (void)cls;
    if (!jencoded || flash_size <= 0) return NULL;
    jsize len = (*env)->GetArrayLength(env, jencoded);
    jbyte *buf = (*env)->GetByteArrayElements(env, jencoded, NULL);
    if (!buf) return NULL;
    size_t olen = 0;
    uint8_t *out = ocriscv_uefi_nvram_decode_sparse((const uint8_t *)buf, (size_t)len,
        (uint32_t)flash_size, 4096U, require_fvh != 0, &olen);
    (*env)->ReleaseByteArrayElements(env, jencoded, buf, JNI_ABORT);
    if (!out) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
typedef struct npb_jblock {
    JNIEnv *env;
    jobject obj;
    jmethodID read_mid;
    jmethodID write_mid;
} npb_jblock_t;
static bool npb_jblock_read(void *user, uint64_t offset, void *dst, size_t len) {
    npb_jblock_t *b = (npb_jblock_t *)user;
    if (len == 0) return true;
    if (len > 0x7FFFFFFFU) return false;
    JNIEnv *env = b->env;
    if ((*env)->ExceptionCheck(env)) return false;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (!arr) return false;
    (*env)->CallVoidMethod(env, b->obj, b->read_mid, (jlong)offset, arr, 0, (jint)len);
    bool ok = !(*env)->ExceptionCheck(env);
    if (ok) {
        (*env)->GetByteArrayRegion(env, arr, 0, (jint)len, (jbyte *)dst);
        ok = !(*env)->ExceptionCheck(env);
    }
    (*env)->DeleteLocalRef(env, arr);
    return ok;
}
static bool npb_jblock_write(void *user, uint64_t offset, const void *src, size_t len) {
    npb_jblock_t *b = (npb_jblock_t *)user;
    if (len == 0) return true;
    if (len > 0x7FFFFFFFU) return false;
    JNIEnv *env = b->env;
    if ((*env)->ExceptionCheck(env)) return false;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (!arr) return false;
    (*env)->SetByteArrayRegion(env, arr, 0, (jint)len, (const jbyte *)src);
    if ((*env)->ExceptionCheck(env)) {
        (*env)->DeleteLocalRef(env, arr);
        return false;
    }
    (*env)->CallVoidMethod(env, b->obj, b->write_mid, (jlong)offset, arr, 0, (jint)len);
    bool ok = !(*env)->ExceptionCheck(env);
    (*env)->DeleteLocalRef(env, arr);
    return ok;
}
static jlongArray npb_gpt_result_array(JNIEnv *env, const ocriscv_gpt_repair_result_t *rr) {
    jlong vals[10] = { 1, rr->repaired ? 1 : 0, rr->recovered_primary_from_backup ? 1 : 0,
                       rr->updated_tables ? 1 : 0, rr->updated_protective_mbr ? 1 : 0,
                       rr->synthesized_protective_mbr ? 1 : 0, (jlong)rr->old_alternate_lba,
                       (jlong)rr->new_alternate_lba, (jlong)rr->new_last_usable_lba,
                       (jlong)rr->partition_entries };
    jlongArray out = (*env)->NewLongArray(env, 10);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 10, vals);
    return out;
}
static bool npb_jblock_init(JNIEnv *env, jobject obj, npb_jblock_t *jb) {
    if (!obj || !jb) return false;
    jclass cls = (*env)->GetObjectClass(env, obj);
    if (!cls) return false;
    jmethodID read_mid = (*env)->GetMethodID(env, cls, "read", "(J[BII)V");
    if (!read_mid) { (*env)->ExceptionClear(env); (*env)->DeleteLocalRef(env, cls); return false; }
    jmethodID write_mid = (*env)->GetMethodID(env, cls, "write", "(J[BII)V");
    (*env)->DeleteLocalRef(env, cls);
    if (!write_mid) { (*env)->ExceptionClear(env); return false; }
    jb->env = env; jb->obj = obj; jb->read_mid = read_mid; jb->write_mid = write_mid;
    return true;
}
static bool npb_jbackend_setup(JNIEnv *env, jobject jbackend, jlong disk_bytes, jboolean read_only,
                               npb_jblock_t *jb, ocriscv_block_backend_t *be) {
    if (!jbackend || disk_bytes < 0 || !npb_jblock_init(env, jbackend, jb)) return false;
    memset(be, 0, sizeof(*be));
    be->user = jb; be->size_bytes = (uint64_t)disk_bytes; be->read_only = read_only != 0;
    be->read = npb_jblock_read; be->write = npb_jblock_write;
    return true;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatProbeBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only) {
    (void)cls;
    if (disk_bytes < 512) return 0;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) return -1;
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(&be);
    if ((*env)->ExceptionCheck(env)) { if (fs) ocriscv_fat_close(fs); return -1; }
    if (!fs) return 0;
    int type = ocriscv_fat_type(fs);
    ocriscv_fat_close(fs);
    return (jint)type;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatStatBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only, jstring jpath) {
    (void)cls;
    char *path = npb_utf(env, jpath);
    if (!path) return NULL;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(&be);
    if ((*env)->ExceptionCheck(env)) { if (fs) ocriscv_fat_close(fs); free(path); return NULL; }
    if (!fs) { free(path); return NULL; }
    ocriscv_fat_entry_t e; memset(&e, 0, sizeof(e));
    bool found = ocriscv_fat_stat(fs, path, &e);
    ocriscv_fat_close(fs); free(path);
    if ((*env)->ExceptionCheck(env)) return NULL;
    jlong vals[5] = { 1, found ? 1 : 0, (found && e.directory) ? 1 : 0,
                      found ? (jlong)e.first_cluster : 0, found ? (jlong)e.size : 0 };
    jlongArray out = (*env)->NewLongArray(env, 5);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 5, vals);
    return out;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatListBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only, jstring jpath) {
    (void)cls;
    char *path = npb_utf(env, jpath);
    if (!path) return NULL;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(&be);
    if ((*env)->ExceptionCheck(env)) { if (fs) ocriscv_fat_close(fs); free(path); return NULL; }
    if (!fs) { free(path); return NULL; }
    const int cap = 4096;
    ocriscv_fat_entry_t *ents = (ocriscv_fat_entry_t *)malloc((size_t)cap * sizeof(*ents));
    int n = ents ? ocriscv_fat_list(fs, path, ents, cap) : -1;
    ocriscv_fat_close(fs); free(path);
    if ((*env)->ExceptionCheck(env)) { free(ents); return NULL; }
    if (n < 0) { free(ents); return NULL; }
    if (n > cap) n = cap;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) { free(ents); return NULL; }
    jobjectArray out = (*env)->NewObjectArray(env, n, str_cls, NULL);
    if (!out) { free(ents); return NULL; }
    for (int i = 0; i < n; ++i) {
        char line[400];
        snprintf(line, sizeof(line), "%c|%u|%u|%s", ents[i].directory ? 'd' : '-',
                 ents[i].first_cluster, ents[i].size, ents[i].name);
        jstring js = (*env)->NewStringUTF(env, line);
        if (!js) { free(ents); return NULL; }
        (*env)->SetObjectArrayElement(env, out, i, js);
        (*env)->DeleteLocalRef(env, js);
    }
    free(ents);
    return out;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFatReadFileBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only, jstring jpath,
        jlong max_bytes) {
    (void)cls;
    if (max_bytes < 0) return NULL;
    char *path = npb_utf(env, jpath);
    if (!path) return NULL;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) { free(path); return NULL; }
    ocriscv_fat_fs_t *fs = ocriscv_fat_open_backend(&be);
    if ((*env)->ExceptionCheck(env)) { if (fs) ocriscv_fat_close(fs); free(path); return NULL; }
    if (!fs) { free(path); return NULL; }
    size_t len = 0;
    uint8_t *buf = ocriscv_fat_read_file(fs, path, (uint64_t)max_bytes, &len);
    ocriscv_fat_close(fs); free(path);
    if ((*env)->ExceptionCheck(env)) { free(buf); return NULL; }
    if (!buf) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (arr && len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)len, (const jbyte *)buf);
    free(buf);
    return arr;
}
JNIEXPORT jobjectArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFirmwareScanBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only) {
    (void)cls;
    if (disk_bytes < 512) return NULL;
    npb_jblock_t jb; ocriscv_block_backend_t be;
    if (!npb_jbackend_setup(env, jbackend, disk_bytes, read_only, &jb, &be)) return NULL;
    ocriscv_firmware_scan_t sc;
    bool ok = ocriscv_firmware_scan_backend(&be, &sc);
    if ((*env)->ExceptionCheck(env)) return NULL;
    if (!ok) return NULL;
    jclass str_cls = (*env)->FindClass(env, "java/lang/String");
    if (!str_cls) return NULL;
    jobjectArray out = (*env)->NewObjectArray(env, sc.partition_count + 1, str_cls, NULL);
    if (!out) return NULL;
    char head[160];
    snprintf(head, sizeof(head), "F|%d|%d|%d|%d|%d|%d|%d|%d",
             sc.has_iso9660 ? 1 : 0, sc.has_gpt ? 1 : 0, sc.has_mbr ? 1 : 0,
             sc.eltorito_esp, sc.gpt_esp, sc.mbr_esp, sc.preferred_esp, sc.partition_count);
    jstring hs = (*env)->NewStringUTF(env, head);
    if (!hs) return NULL;
    (*env)->SetObjectArrayElement(env, out, 0, hs); (*env)->DeleteLocalRef(env, hs);
    static const char hx[] = "0123456789abcdef";
    for (int i = 0; i < sc.partition_count; ++i) {
        const ocriscv_firmware_partition_t *p = &sc.partitions[i];
        char guid[33];
        for (int k = 0; k < 16; ++k) { guid[k * 2] = hx[(p->unique_guid[k] >> 4) & 0xF]; guid[k * 2 + 1] = hx[p->unique_guid[k] & 0xF]; }
        guid[32] = 0;
        char line[512];
        snprintf(line, sizeof(line), "%d|%d|%llu|%llu|%u|%llu|%llu|%d|%s|%d",
                 p->number, p->scheme, (unsigned long long)p->start_lba, (unsigned long long)p->lba_count,
                 p->lba_size, (unsigned long long)p->byte_offset, (unsigned long long)p->byte_length,
                 p->esp ? 1 : 0, guid, p->mbr_signature);
        jstring js = (*env)->NewStringUTF(env, line);
        if (!js) return NULL;
        (*env)->SetObjectArrayElement(env, out, i + 1, js);
        (*env)->DeleteLocalRef(env, js);
    }
    return out;
}
typedef struct npb_pflash_obs_ctx {
    JNIEnv *env;
    jobject listener;
    jmethodID mode_mid;
    jmethodID bytes_mid;
    jmethodID fill_mid;
} npb_pflash_obs_ctx_t;
static void npb_pflash_obs_mode(void *user, bool array_mode) {
    npb_pflash_obs_ctx_t *c = (npb_pflash_obs_ctx_t *)user;
    if (!c || !c->listener || !c->mode_mid) return;
    (*c->env)->CallVoidMethod(c->env, c->listener, c->mode_mid, array_mode ? JNI_TRUE : JNI_FALSE);
}
static void npb_pflash_obs_bytes(void *user, uint64_t offset, const uint8_t *data, size_t len) {
    npb_pflash_obs_ctx_t *c = (npb_pflash_obs_ctx_t *)user;
    if (!c || !c->listener || !c->bytes_mid || !data || len == 0 || len > 0x7FFFFFFFU) return;
    JNIEnv *env = c->env;
    if ((*env)->ExceptionCheck(env)) return;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)len);
    if (!arr) return;
    (*env)->SetByteArrayRegion(env, arr, 0, (jsize)len, (const jbyte *)data);
    if (!(*env)->ExceptionCheck(env)) {
        (*env)->CallVoidMethod(env, c->listener, c->bytes_mid, (jint)offset, arr);
    }
    (*env)->DeleteLocalRef(env, arr);
}
static void npb_pflash_obs_fill(void *user, uint64_t offset, uint64_t len, uint8_t fill) {
    npb_pflash_obs_ctx_t *c = (npb_pflash_obs_ctx_t *)user;
    if (!c || !c->listener || !c->fill_mid) return;
    JNIEnv *env = c->env;
    if ((*env)->ExceptionCheck(env)) return;
    (*env)->CallVoidMethod(env, c->listener, c->fill_mid, (jint)offset, (jint)len, (jbyte)fill);
}
static bool npb_pflash_obs_init(JNIEnv *env, jobject listener, npb_pflash_obs_ctx_t *ctx,
                                ocriscv_pflash_observer_t *obs) {
    memset(ctx, 0, sizeof(*ctx));
    memset(obs, 0, sizeof(*obs));
    if (!listener) return true;
    jclass cls = (*env)->GetObjectClass(env, listener);
    if (!cls) return false;
    jmethodID mode_mid = (*env)->GetMethodID(env, cls, "onArrayModeChanged", "(Z)V");
    jmethodID bytes_mid = (*env)->GetMethodID(env, cls, "onBytesModified", "(I[B)V");
    jmethodID fill_mid = (*env)->GetMethodID(env, cls, "onRangeFilled", "(IIB)V");
    (*env)->DeleteLocalRef(env, cls);
    if (!mode_mid || !bytes_mid || !fill_mid) {
        (*env)->ExceptionClear(env);
        return false;
    }
    ctx->env = env; ctx->listener = listener;
    ctx->mode_mid = mode_mid; ctx->bytes_mid = bytes_mid; ctx->fill_mid = fill_mid;
    obs->user = ctx;
    obs->on_mode = npb_pflash_obs_mode;
    obs->on_bytes = npb_pflash_obs_bytes;
    obs->on_fill = npb_pflash_obs_fill;
    return true;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashCreate(
        JNIEnv *env, jclass cls, jlong base_addr, jint size_bytes, jboolean read_only, jint initial_fill) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_pflash_create(NULL, -1, (uint64_t)base_addr, (uint32_t)size_bytes,
                                                  read_only != 0, (uint8_t)(initial_fill & 0xFF));
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_pflash_destroy((ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    ocriscv_device_t *d = ocriscv_pflash_device(pf);
    if (!d || !d->ops || !d->ops->read) return 0;
    return (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value, jobject jlistener) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf) return;
    npb_pflash_obs_ctx_t ctx; ocriscv_pflash_observer_t obs;
    bool obs_ok = npb_pflash_obs_init(env, jlistener, &ctx, &obs);
    if (jlistener && !obs_ok) return;
    if (jlistener) ocriscv_pflash_set_observer(pf, &obs);
    ocriscv_device_t *d = ocriscv_pflash_device(pf);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
    ocriscv_pflash_set_observer(pf, NULL);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_pflash_device((ocriscv_pflash_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashIsArrayMode(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_pflash_is_array_mode((const ocriscv_pflash_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashCfiMode(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_pflash_cfi_mode((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashStatusRegister(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_pflash_status_register((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashIsDirty(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_pflash_is_dirty((const ocriscv_pflash_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashLastDirtyNanos(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)ocriscv_pflash_last_dirty_ns((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashDirtyGeneration(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)ocriscv_pflash_dirty_generation((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashClearDirty(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_pflash_clear_dirty((ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashClearDirtyIfGenerationMatches(
        JNIEnv *env, jclass cls, jlong handle, jlong generation) {
    (void)env; (void)cls;
    return ocriscv_pflash_clear_dirty_if_generation_matches((ocriscv_pflash_t *)(intptr_t)handle,
                                                             (uint64_t)generation) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashMarkDirty(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_pflash_mark_dirty((ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashAllocatedPageCount(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jint)ocriscv_pflash_allocated_page_count((const ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashCrc32(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)(uint64_t)ocriscv_pflash_crc32((ocriscv_pflash_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashIsPageUniform(
        JNIEnv *env, jclass cls, jlong handle, jint page_index) {
    (void)env; (void)cls;
    bool allocated = false;
    if (!ocriscv_pflash_get_page((const ocriscv_pflash_t *)(intptr_t)handle, (uint32_t)page_index, NULL, NULL, &allocated)) return JNI_FALSE;
    return allocated ? JNI_FALSE : JNI_TRUE;
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashClassifyPage(
        JNIEnv *env, jclass cls, jlong handle, jint page_index) {
    (void)env; (void)cls;
    return (jint)ocriscv_pflash_classify_page((const ocriscv_pflash_t *)(intptr_t)handle, (uint32_t)page_index);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashReadRaw(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jbyteArray jdst, jint dst_off, jint len) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf || !jdst || dst_off < 0 || len < 0) return JNI_FALSE;
    jsize alen = (*env)->GetArrayLength(env, jdst);
    if ((jlong)dst_off + len > alen) return JNI_FALSE;
    if (len == 0) return JNI_TRUE;
    jbyte *dst = (*env)->GetByteArrayElements(env, jdst, NULL);
    if (!dst) return JNI_FALSE;
    bool ok = ocriscv_pflash_read_raw(pf, (uint64_t)offset, dst + dst_off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jdst, dst, ok ? 0 : JNI_ABORT);
    return ok ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashPageMeta(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jfills, jbyteArray jalloc) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf || !jfills || !jalloc) return JNI_FALSE;
    uint32_t pages = ocriscv_pflash_size(pf) >> 12;
    if ((uint32_t)(*env)->GetArrayLength(env, jfills) < pages ||
        (uint32_t)(*env)->GetArrayLength(env, jalloc) < pages) return JNI_FALSE;
    jbyte *fills = (*env)->GetByteArrayElements(env, jfills, NULL);
    jbyte *alloc = (*env)->GetByteArrayElements(env, jalloc, NULL);
    if (!fills || !alloc) {
        if (fills) (*env)->ReleaseByteArrayElements(env, jfills, fills, JNI_ABORT);
        if (alloc) (*env)->ReleaseByteArrayElements(env, jalloc, alloc, JNI_ABORT);
        return JNI_FALSE;
    }
    for (uint32_t p = 0; p < pages; ++p) {
        uint8_t fill = 0; bool a = false;
        if (!ocriscv_pflash_get_page(pf, p, NULL, &fill, &a)) { fills[p] = 0; alloc[p] = 0; continue; }
        fills[p] = (jbyte)fill;
        alloc[p] = a ? 1 : 0;
    }
    (*env)->ReleaseByteArrayElements(env, jfills, fills, 0);
    (*env)->ReleaseByteArrayElements(env, jalloc, alloc, 0);
    return JNI_TRUE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashImportSparse(
        JNIEnv *env, jclass cls, jlong handle, jobjectArray jpages, jbyteArray jfills,
        jboolean clear_dirty, jboolean allow_read_only, jobject jlistener) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf || !jpages || !jfills) return JNI_FALSE;
    uint32_t pages = ocriscv_pflash_size(pf) >> 12;
    if ((uint32_t)(*env)->GetArrayLength(env, jpages) != pages ||
        (uint32_t)(*env)->GetArrayLength(env, jfills) != pages) return JNI_FALSE;
    if ((*env)->EnsureLocalCapacity(env, (jint)(pages + 64)) != 0) return JNI_FALSE;
    const uint8_t **ptrs = (const uint8_t **)calloc(pages, sizeof(*ptrs));
    jbyte **elems = (jbyte **)calloc(pages, sizeof(*elems));
    jbyteArray *refs = (jbyteArray *)calloc(pages, sizeof(*refs));
    if (!ptrs || !elems || !refs) { free(ptrs); free(elems); free(refs); return JNI_FALSE; }
    bool ok = true;
    for (uint32_t p = 0; p < pages && ok; ++p) {
        jobject page = (*env)->GetObjectArrayElement(env, jpages, (jsize)p);
        if (!page) continue;
        if ((*env)->ExceptionCheck(env)) { ok = false; break; }
        jbyteArray arr = (jbyteArray)page;
        refs[p] = arr;
        if ((*env)->GetArrayLength(env, arr) != 4096) { ok = false; break; }
        elems[p] = (*env)->GetByteArrayElements(env, arr, NULL);
        if (!elems[p]) { ok = false; break; }
        ptrs[p] = (const uint8_t *)elems[p];
    }
    jbyte *fills = ok ? (*env)->GetByteArrayElements(env, jfills, NULL) : NULL;
    if (ok && !fills) ok = false;
    npb_pflash_obs_ctx_t ctx; ocriscv_pflash_observer_t obs;
    if (ok && jlistener && !npb_pflash_obs_init(env, jlistener, &ctx, &obs)) ok = false;
    if (ok) {
        if (jlistener) ocriscv_pflash_set_observer(pf, &obs);
        ok = ocriscv_pflash_import_sparse(pf, pages, ptrs, (const uint8_t *)fills,
                                          clear_dirty != 0, allow_read_only != 0);
        if (jlistener) ocriscv_pflash_set_observer(pf, NULL);
    }
    if (fills) (*env)->ReleaseByteArrayElements(env, jfills, fills, JNI_ABORT);
    for (uint32_t p = 0; p < pages; ++p) {
        if (elems[p]) (*env)->ReleaseByteArrayElements(env, refs[p], elems[p], JNI_ABORT);
        if (refs[p]) (*env)->DeleteLocalRef(env, refs[p]);
    }
    free(ptrs); free(elems); free(refs);
    return ok ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashGetState(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf) return NULL;
    ocriscv_pflash_state_t st;
    ocriscv_pflash_export_state(pf, &st);
    jlong vals[8 + OCRISCV_PFLASH_WBUF_WORDS * 3];
    memset(vals, 0, sizeof(vals));
    vals[0] = st.mode; vals[1] = st.wcycle; vals[2] = st.active_cmd; vals[3] = st.status;
    vals[4] = st.wbuf_remaining; vals[5] = st.wbuf_count; vals[6] = st.dirty ? 1 : 0;
    for (uint32_t i = 0; i < OCRISCV_PFLASH_WBUF_WORDS; ++i) {
        vals[8 + i] = (jlong)st.wbuf_offsets[i];
        vals[8 + OCRISCV_PFLASH_WBUF_WORDS + i] = (jlong)st.wbuf_values[i];
        vals[8 + OCRISCV_PFLASH_WBUF_WORDS * 2 + i] = (jlong)st.wbuf_widths[i];
    }
    jsize n = (jsize)(8 + OCRISCV_PFLASH_WBUF_WORDS * 3);
    jlongArray out = (*env)->NewLongArray(env, n);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, n, vals);
    return out;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativePflashSetState(
        JNIEnv *env, jclass cls, jlong handle, jlongArray jstate) {
    (void)cls;
    ocriscv_pflash_t *pf = (ocriscv_pflash_t *)(intptr_t)handle;
    if (!pf || !jstate) return;
    jsize n = (jsize)(8 + OCRISCV_PFLASH_WBUF_WORDS * 3);
    if ((*env)->GetArrayLength(env, jstate) < n) return;
    jlong *v = (jlong *)malloc(sizeof(jlong) * (size_t)n);
    if (!v) return;
    (*env)->GetLongArrayRegion(env, jstate, 0, n, v);
    ocriscv_pflash_state_t st;
    memset(&st, 0, sizeof(st));
    st.mode = (uint32_t)v[0]; st.wcycle = (uint32_t)v[1]; st.active_cmd = (uint32_t)v[2];
    st.status = (uint32_t)v[3]; st.wbuf_remaining = (int32_t)v[4]; st.wbuf_count = (int32_t)v[5];
    st.dirty = v[6] != 0;
    for (uint32_t i = 0; i < OCRISCV_PFLASH_WBUF_WORDS; ++i) {
        st.wbuf_offsets[i] = (uint64_t)v[8 + i];
        st.wbuf_values[i] = (uint64_t)v[8 + OCRISCV_PFLASH_WBUF_WORDS + i];
        st.wbuf_widths[i] = (uint8_t)v[8 + OCRISCV_PFLASH_WBUF_WORDS * 2 + i];
    }
    free(v);
    ocriscv_pflash_import_state(pf, &st);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsCreate(
        JNIEnv *env, jclass cls, jint preferred_w, jint preferred_h) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_bochs_display_create_standalone(preferred_w, preferred_h);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_bochs_display_destroy((ocriscv_bochs_display_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsMmioRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    return (jlong)ocriscv_bochs_display_mmio_read((ocriscv_bochs_display_t *)(intptr_t)handle,
                                                  (uint64_t)offset, (uint32_t)width);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsMmioWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_bochs_display_mmio_write((ocriscv_bochs_display_t *)(intptr_t)handle, (uint64_t)offset,
                                     (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsSetPreferredResolution(
        JNIEnv *env, jclass cls, jlong handle, jint width, jint height) {
    (void)env; (void)cls;
    ocriscv_bochs_display_set_preferred_resolution((ocriscv_bochs_display_t *)(intptr_t)handle, width, height);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_bochs_display_reset_registers((ocriscv_bochs_display_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsSetOsModeSet(
        JNIEnv *env, jclass cls, jlong handle, jboolean set) {
    (void)env; (void)cls;
    ocriscv_bochs_display_set_os_mode_set((ocriscv_bochs_display_t *)(intptr_t)handle, set != 0);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsCopyEdid(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    uint8_t edid[128];
    ocriscv_bochs_display_copy_edid((const ocriscv_bochs_display_t *)(intptr_t)handle, edid);
    jbyteArray out = (*env)->NewByteArray(env, 128);
    if (out) (*env)->SetByteArrayRegion(env, out, 0, 128, (const jbyte *)edid);
    return out;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsGetState(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_bochs_display_t *b = (ocriscv_bochs_display_t *)(intptr_t)handle;
    if (!b) return NULL;
    ocriscv_bochs_state_t st;
    ocriscv_bochs_display_get_state(b, &st);
    jlong vals[16] = { st.preferred_w, st.preferred_h, st.vbe_id, st.vbe_xres, st.vbe_yres, st.vbe_bpp,
                       st.vbe_enable, st.vbe_bank, st.virt_w, st.virt_h, st.x_off, st.y_off,
                       st.unblanked ? 1 : 0, (jlong)st.qext_endian, st.mode_set_count, st.os_mode_set ? 1 : 0 };
    jlongArray out = (*env)->NewLongArray(env, 16);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 16, vals);
    return out;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBochsSetState(
        JNIEnv *env, jclass cls, jlong handle, jlongArray jstate) {
    (void)cls;
    ocriscv_bochs_display_t *b = (ocriscv_bochs_display_t *)(intptr_t)handle;
    if (!b || !jstate || (*env)->GetArrayLength(env, jstate) < 16) return;
    jlong v[16];
    (*env)->GetLongArrayRegion(env, jstate, 0, 16, v);
    ocriscv_bochs_state_t st;
    st.preferred_w = (int)v[0]; st.preferred_h = (int)v[1]; st.vbe_id = (int)v[2];
    st.vbe_xres = (int)v[3]; st.vbe_yres = (int)v[4]; st.vbe_bpp = (int)v[5];
    st.vbe_enable = (int)v[6]; st.vbe_bank = (int)v[7]; st.virt_w = (int)v[8]; st.virt_h = (int)v[9];
    st.x_off = (int)v[10]; st.y_off = (int)v[11]; st.unblanked = (int)v[12];
    st.qext_endian = (uint32_t)v[13]; st.mode_set_count = (int)v[14]; st.os_mode_set = v[15] != 0;
    ocriscv_bochs_display_set_state(b, &st);
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeGptRepairBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only, jlong source_size) {
    (void)cls;
    if (!jbackend || disk_bytes < 0 || source_size < 0) return NULL;
    jclass jcls = (*env)->GetObjectClass(env, jbackend);
    if (!jcls) return NULL;
    jmethodID read_mid = (*env)->GetMethodID(env, jcls, "read", "(J[BII)V");
    if (!read_mid) { (*env)->ExceptionClear(env); (*env)->DeleteLocalRef(env, jcls); return NULL; }
    jmethodID write_mid = (*env)->GetMethodID(env, jcls, "write", "(J[BII)V");
    (*env)->DeleteLocalRef(env, jcls);
    if (!write_mid) { (*env)->ExceptionClear(env); return NULL; }
    npb_jblock_t jb = { env, jbackend, read_mid, write_mid };
    ocriscv_block_backend_t be;
    memset(&be, 0, sizeof(be));
    be.user = &jb;
    be.size_bytes = (uint64_t)disk_bytes;
    be.read_only = read_only != 0;
    be.read = npb_jblock_read;
    be.write = npb_jblock_write;
    ocriscv_gpt_repair_result_t rr;
    bool ok = ocriscv_gpt_repair_after_download(&be, (uint64_t)source_size, &rr);
    if ((*env)->ExceptionCheck(env)) return NULL;
    if (!ok) return NULL;
    return npb_gpt_result_array(env, &rr);
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeGptAutoHealBackend(
        JNIEnv *env, jclass cls, jobject jbackend, jlong disk_bytes, jboolean read_only) {
    (void)cls;
    if (!jbackend || disk_bytes < 0) return NULL;
    jclass jcls = (*env)->GetObjectClass(env, jbackend);
    if (!jcls) return NULL;
    jmethodID read_mid = (*env)->GetMethodID(env, jcls, "read", "(J[BII)V");
    if (!read_mid) { (*env)->ExceptionClear(env); (*env)->DeleteLocalRef(env, jcls); return NULL; }
    jmethodID write_mid = (*env)->GetMethodID(env, jcls, "write", "(J[BII)V");
    (*env)->DeleteLocalRef(env, jcls);
    if (!write_mid) { (*env)->ExceptionClear(env); return NULL; }
    npb_jblock_t jb = { env, jbackend, read_mid, write_mid };
    ocriscv_block_backend_t be;
    memset(&be, 0, sizeof(be));
    be.user = &jb;
    be.size_bytes = (uint64_t)disk_bytes;
    be.read_only = read_only != 0;
    be.read = npb_jblock_read;
    be.write = npb_jblock_write;
    ocriscv_gpt_repair_result_t rr;
    bool ok = ocriscv_gpt_auto_heal_on_open(&be, &rr);
    if ((*env)->ExceptionCheck(env)) return NULL;
    if (!ok) return NULL;
    return npb_gpt_result_array(env, &rr);
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeBootLinux(
        JNIEnv *env, jclass cls, jlong machine_handle, jbyteArray jkernel, jbyteArray jinitrd,
        jstring jbootargs, jint virtio_blk_count, jint fdt_flags, jlong framebuffer_base,
        jint framebuffer_width, jint framebuffer_height, jint num_harts, jbyteArray jrng_seed) {
    (void)cls;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)(uintptr_t)machine_handle;
    if (!machine || !jkernel) return NULL;
    jsize klen = (*env)->GetArrayLength(env, jkernel);
    if (klen <= 0) return NULL;
    jbyte *kbuf = (*env)->GetByteArrayElements(env, jkernel, NULL);
    if (!kbuf) return NULL;
    jbyte *ibuf = NULL;
    jsize ilen = 0;
    if (jinitrd) {
        ilen = (*env)->GetArrayLength(env, jinitrd);
        if (ilen > 0) {
            ibuf = (*env)->GetByteArrayElements(env, jinitrd, NULL);
            if (!ibuf) {
                (*env)->ReleaseByteArrayElements(env, jkernel, kbuf, JNI_ABORT);
                return NULL;
            }
        }
    }
    const char *bootargs = NULL;
    if (jbootargs) bootargs = (*env)->GetStringUTFChars(env, jbootargs, NULL);
    uint8_t seed[64];
    bool has_seed = false;
    if (jrng_seed && (*env)->GetArrayLength(env, jrng_seed) >= 64) {
        (*env)->GetByteArrayRegion(env, jrng_seed, 0, 64, (jbyte *)seed);
        has_seed = true;
    }
    ocriscv_linux_boot_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.kernel = (const void *)kbuf;
    cfg.kernel_len = (size_t)klen;
    cfg.initrd = (const void *)ibuf;
    cfg.initrd_len = (size_t)ilen;
    cfg.bootargs = bootargs;
    cfg.virtio_blk_count = (int32_t)virtio_blk_count;
    cfg.fdt_flags = (uint32_t)fdt_flags;
    cfg.framebuffer_base = (uint64_t)framebuffer_base;
    cfg.framebuffer_width = (uint32_t)framebuffer_width;
    cfg.framebuffer_height = (uint32_t)framebuffer_height;
    cfg.num_harts = (uint32_t)num_harts;
    cfg.clear_ram = true;
    cfg.rng_seed = has_seed ? seed : NULL;
    ocriscv_linux_boot_result_t out;
    memset(&out, 0, sizeof(out));
    bool ok = ocriscv_boot_linux_image(machine, 0U, &cfg, &out);
    if (bootargs) (*env)->ReleaseStringUTFChars(env, jbootargs, bootargs);
    if (ibuf) (*env)->ReleaseByteArrayElements(env, jinitrd, ibuf, JNI_ABORT);
    (*env)->ReleaseByteArrayElements(env, jkernel, kbuf, JNI_ABORT);
    if (!ok) return NULL;
    jlong vals[5] = { (jlong)out.entry_pc, (jlong)out.dtb_addr, (jlong)out.initrd_start,
                      (jlong)out.initrd_end, (jlong)out.kernel_end };
    jlongArray arr = (*env)->NewLongArray(env, 5);
    if (arr) (*env)->SetLongArrayRegion(env, arr, 0, 5, vals);
    return arr;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalCreate(
        JNIEnv *env, jclass cls, jint width, jint height) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_terminal_create(width, height);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_terminal_destroy((ocriscv_terminal_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_terminal_reset((ocriscv_terminal_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalFeed(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jdata, jint off, jint len) {
    (void)cls;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)(intptr_t)handle;
    if (!t || !jdata || off < 0 || len < 0) return;
    jsize alen = (*env)->GetArrayLength(env, jdata);
    if ((jlong)off + len > alen) return;
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL);
    if (!data) return;
    ocriscv_terminal_feed(t, (const uint8_t *)data + off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalCell(
        JNIEnv *env, jclass cls, jlong handle, jint x, jint y, jlongArray jout) {
    (void)cls;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)(intptr_t)handle;
    if (!t || !jout) return JNI_FALSE;
    ocriscv_term_cell_t cell;
    if (!ocriscv_terminal_cell(t, x, y, &cell)) return JNI_FALSE;
    jlong vals[4] = { (jlong)cell.codepoint, (jlong)cell.fg, (jlong)cell.bg, (jlong)cell.attrs };
    (*env)->SetLongArrayRegion(env, jout, 0, 4, vals);
    return JNI_TRUE;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalState(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)(intptr_t)handle;
    if (!t) return NULL;
    jlong vals[8] = { ocriscv_terminal_width(t), ocriscv_terminal_height(t), ocriscv_terminal_cursor_x(t),
                      ocriscv_terminal_cursor_y(t), ocriscv_terminal_cursor_visible(t) ? 1 : 0,
                      ocriscv_terminal_is_alt_screen(t) ? 1 : 0,
                      ocriscv_terminal_application_cursor_keys(t) ? 1 : 0,
                      ocriscv_terminal_bracketed_paste(t) ? 1 : 0 };
    jlongArray out = (*env)->NewLongArray(env, 8);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 8, vals);
    return out;
}
JNIEXPORT jstring JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalTitle(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)(intptr_t)handle;
    return (*env)->NewStringUTF(env, t ? ocriscv_terminal_title(t) : "");
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalEncodeKey(
        JNIEnv *env, jclass cls, jlong handle, jint codepoint, jint special, jint mods) {
    (void)cls;
    uint8_t buf[16];
    int n = ocriscv_terminal_encode_key((const ocriscv_terminal_t *)(intptr_t)handle, (uint32_t)codepoint, special, mods, buf, sizeof(buf));
    if (n <= 0) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, n);
    if (arr) (*env)->SetByteArrayRegion(env, arr, 0, n, (const jbyte *)buf);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeTerminalEncodeMouse(
        JNIEnv *env, jclass cls, jlong handle, jint button, jint x, jint y, jboolean press, jboolean release, jint mods) {
    (void)cls;
    uint8_t buf[32];
    int n = ocriscv_terminal_encode_mouse((const ocriscv_terminal_t *)(intptr_t)handle, button, x, y,
                                          press != 0, release != 0, mods, buf, sizeof(buf));
    if (n <= 0) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, n);
    if (arr) (*env)->SetByteArrayRegion(env, arr, 0, n, (const jbyte *)buf);
    return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeScreenStreamEncode(
        JNIEnv *env, jclass cls, jintArray jcur, jintArray jref, jint width, jint height,
        jboolean keyframe, jboolean allow_lossy, jlongArray jinfo) {
    (void)cls;
    if (!jcur) return NULL;
    jint *cur = (*env)->GetIntArrayElements(env, jcur, NULL);
    jint *ref = jref ? (*env)->GetIntArrayElements(env, jref, NULL) : NULL;
    if (!cur) { if (ref) (*env)->ReleaseIntArrayElements(env, jref, ref, JNI_ABORT); return NULL; }
    size_t olen = 0;
    ocriscv_screen_stream_info_t info;
    uint8_t *out = ocriscv_screen_stream_encode((const uint32_t *)cur, (const uint32_t *)ref, width, height,
                                                keyframe != 0, allow_lossy != 0, &olen, &info);
    (*env)->ReleaseIntArrayElements(env, jcur, cur, JNI_ABORT);
    if (ref) (*env)->ReleaseIntArrayElements(env, jref, ref, JNI_ABORT);
    if (!out) return NULL;
    if (jinfo) {
        jlong iv[10] = { info.keyframe ? 1 : 0, info.lossy ? 1 : 0, info.op_count, info.raw_tiles,
                         info.solid_tiles, info.xor_tiles, info.rgb565_tiles, info.copy_rects,
                         info.pal4_tiles, info.pal8_tiles };
        (*env)->SetLongArrayRegion(env, jinfo, 0, 10, iv);
    }
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)olen);
    if (arr && olen) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)olen, (const jbyte *)out);
    free(out);
    return arr;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeScreenStreamValidate(
        JNIEnv *env, jclass cls, jbyteArray jpayload, jint width, jint height) {
    (void)cls;
    if (!jpayload) return JNI_FALSE;
    jsize len = (*env)->GetArrayLength(env, jpayload);
    jbyte *buf = (*env)->GetByteArrayElements(env, jpayload, NULL);
    if (!buf) return JNI_FALSE;
    bool ok = ocriscv_screen_stream_validate((const uint8_t *)buf, (size_t)len, width, height);
    (*env)->ReleaseByteArrayElements(env, jpayload, buf, JNI_ABORT);
    return ok ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeScreenStreamDecode(
        JNIEnv *env, jclass cls, jbyteArray jpayload, jint width, jint height, jintArray jout) {
    (void)cls;
    if (!jpayload || !jout) return NULL;
    jsize len = (*env)->GetArrayLength(env, jpayload);
    jsize olen = (*env)->GetArrayLength(env, jout);
    if ((jlong)width * height > olen) return NULL;
    jbyte *buf = (*env)->GetByteArrayElements(env, jpayload, NULL);
    jint *out = (*env)->GetIntArrayElements(env, jout, NULL);
    if (!buf || !out) {
        if (buf) (*env)->ReleaseByteArrayElements(env, jpayload, buf, JNI_ABORT);
        if (out) (*env)->ReleaseIntArrayElements(env, jout, out, JNI_ABORT);
        return NULL;
    }
    ocriscv_screen_stream_info_t info;
    bool ok = ocriscv_screen_stream_decode((const uint8_t *)buf, (size_t)len, width, height,
                                           (uint32_t *)out, &info);
    (*env)->ReleaseByteArrayElements(env, jpayload, buf, JNI_ABORT);
    (*env)->ReleaseIntArrayElements(env, jout, out, ok ? 0 : JNI_ABORT);
    if (!ok) return NULL;
    jlong iv[10] = { info.op_count, info.dirty_min_y, info.dirty_max_y, info.keyframe ? 1 : 0,
                     info.lossy ? 1 : 0, info.raw_tiles, info.solid_tiles, info.xor_tiles,
                     info.rgb565_tiles, info.copy_rects };
    jlongArray res = (*env)->NewLongArray(env, 10);
    if (res) (*env)->SetLongArrayRegion(env, res, 0, 10, iv);
    return res;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackCreate(
        JNIEnv *env, jclass cls, jboolean attach_host) {
    (void)env; (void)cls;
    ocriscv_net_stack_t *s = ocriscv_net_stack_create(NULL, NULL);
    if (s && attach_host) (void)ocriscv_net_stack_attach_host_network(s);
    return (jlong)(intptr_t)s;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_net_stack_destroy((ocriscv_net_stack_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackConfig(
        JNIEnv *env, jclass cls, jlong handle, jint guest_ip, jint gateway_ip, jint mask, jint dns_ip) {
    (void)env; (void)cls;
    ocriscv_net_stack_config((ocriscv_net_stack_t *)(intptr_t)handle, (uint32_t)guest_ip, (uint32_t)gateway_ip,
                             (uint32_t)mask, (uint32_t)dns_ip);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackFeedFrame(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jframe, jint len) {
    (void)cls;
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)(intptr_t)handle;
    if (!s || !jframe || len < 0) return 0;
    jsize alen = (*env)->GetArrayLength(env, jframe);
    if (len > alen) len = alen;
    jbyte *buf = (*env)->GetByteArrayElements(env, jframe, NULL);
    if (!buf) return 0;
    size_t n = ocriscv_net_stack_handle_frame(s, (const uint8_t *)buf, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jframe, buf, JNI_ABORT);
    return (jint)n;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackPoll(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)(intptr_t)handle;
    ocriscv_net_backend_t *be = ocriscv_net_stack_backend(s);
    if (be && be->poll) be->poll(be->user);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackPopFrame(
        JNIEnv *env, jclass cls, jlong handle, jint max_len) {
    (void)cls;
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)(intptr_t)handle;
    if (!s || max_len <= 0) return NULL;
    uint8_t *tmp = (uint8_t *)malloc((size_t)max_len);
    if (!tmp) return NULL;
    size_t n = ocriscv_net_stack_pop_frame(s, tmp, (size_t)max_len);
    if (!n) { free(tmp); return NULL; }
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)n);
    if (arr) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)n, (const jbyte *)tmp);
    free(tmp);
    return arr;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeNetStackStats(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)(intptr_t)handle;
    if (!s) return NULL;
    ocriscv_net_stack_stats_t st;
    ocriscv_net_stack_get_stats(s, &st);
    jlong vals[13] = { (jlong)st.frames_in, (jlong)st.frames_out, (jlong)st.arp_rx, (jlong)st.arp_tx,
                       (jlong)st.icmp_rx, (jlong)st.icmp_tx, (jlong)st.dhcp_rx, (jlong)st.dhcp_tx,
                       (jlong)st.dns_rx, (jlong)st.dns_tx, (jlong)st.udp_rx, (jlong)st.tcp_rx, (jlong)st.dropped };
    jlongArray out = (*env)->NewLongArray(env, 13);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 13, vals);
    return out;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeGptRepairBytes(
        JNIEnv *env, jclass cls, jbyteArray jdisk, jlong source_virtual_size) {
    (void)cls;
    if (!jdisk) return NULL;
    jsize len = (*env)->GetArrayLength(env, jdisk);
    jbyte *buf = (*env)->GetByteArrayElements(env, jdisk, NULL);
    if (!buf) return NULL;
    ocriscv_block_backend_t *be = ocriscv_block_backend_memory_create(buf, (size_t)len, false, false);
    if (!be) { (*env)->ReleaseByteArrayElements(env, jdisk, buf, JNI_ABORT); return NULL; }
    ocriscv_gpt_repair_result_t rr;
    bool ok = ocriscv_gpt_repair_after_download(be, (uint64_t)source_virtual_size, &rr);
    ocriscv_block_backend_destroy(be);
    (*env)->ReleaseByteArrayElements(env, jdisk, buf, ok ? 0 : JNI_ABORT);
    if (!ok) return NULL;
    jlong vals[10] = { rr.repaired ? 1 : 0, rr.recovered_primary_from_backup ? 1 : 0,
                       rr.updated_tables ? 1 : 0, rr.updated_protective_mbr ? 1 : 0,
                       rr.synthesized_protective_mbr ? 1 : 0,
                       (jlong)rr.old_alternate_lba, (jlong)rr.new_alternate_lba,
                       (jlong)rr.new_last_usable_lba, rr.partition_entries, 0 };
    jlongArray out = (*env)->NewLongArray(env, 10);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 10, vals);
    return out;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcCreate(
        JNIEnv *env, jclass cls) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_rtc_create(NULL, 0, NULL, NULL);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_rtc_destroy((ocriscv_rtc_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcSetNow(
        JNIEnv *env, jclass cls, jlong handle, jlong now_ns) {
    (void)env; (void)cls;
    ocriscv_rtc_set_external_time((ocriscv_rtc_t *)(intptr_t)handle, (uint64_t)now_ns);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_rtc_device((ocriscv_rtc_t *)(intptr_t)handle);
    return (d && d->ops && d->ops->read) ? (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width) : 0;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_rtc_device((ocriscv_rtc_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_rtc_device((ocriscv_rtc_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcTick(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_rtc_tick((ocriscv_rtc_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcTimeOffset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return (jlong)ocriscv_rtc_time_offset_ns((const ocriscv_rtc_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcAlarmRunning(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_rtc_is_alarm_running((const ocriscv_rtc_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcIrqEnabled(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_rtc_is_irq_enabled((const ocriscv_rtc_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcIrqPending(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_rtc_is_irq_pending((const ocriscv_rtc_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlongArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcGetState(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_rtc_t *r = (ocriscv_rtc_t *)(intptr_t)handle;
    if (!r) return NULL;
    ocriscv_rtc_state_t st;
    ocriscv_rtc_get_state(r, &st);
    jlong v[6] = { (jlong)st.time_offset_ns, (jlong)st.latched_high, (jlong)st.alarm_next_ns,
                   st.alarm_running ? 1 : 0, st.irq_enabled ? 1 : 0, st.irq_pending ? 1 : 0 };
    jlongArray out = (*env)->NewLongArray(env, 6);
    if (out) (*env)->SetLongArrayRegion(env, out, 0, 6, v);
    return out;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeRtcSetState(
        JNIEnv *env, jclass cls, jlong handle, jlongArray jstate) {
    (void)cls;
    ocriscv_rtc_t *r = (ocriscv_rtc_t *)(intptr_t)handle;
    if (!r || !jstate || (*env)->GetArrayLength(env, jstate) < 6) return;
    jlong v[6]; (*env)->GetLongArrayRegion(env, jstate, 0, 6, v);
    ocriscv_rtc_state_t st;
    st.time_offset_ns = (uint64_t)v[0]; st.latched_high = (uint32_t)v[1]; st.alarm_next_ns = (uint64_t)v[2];
    st.alarm_running = v[3] != 0; st.irq_enabled = v[4] != 0; st.irq_pending = v[5] != 0;
    ocriscv_rtc_set_state(r, &st);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgCreate(
        JNIEnv *env, jclass cls, jlong machine_handle, jint wait_ms, jboolean nographic, jint num_harts) {
    (void)env; (void)cls;
    ocriscv_machine_t *machine = (ocriscv_machine_t *)(uintptr_t)machine_handle;
    if (!machine) return 0;
    return (jlong)(intptr_t)ocriscv_fwcfg_create(machine, wait_ms, nographic != 0, (uint32_t)num_harts);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_fwcfg_destroy((ocriscv_fwcfg_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_fwcfg_device((ocriscv_fwcfg_t *)(intptr_t)handle);
    return (d && d->ops && d->ops->read) ? (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width) : 0;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_fwcfg_device((ocriscv_fwcfg_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_fwcfg_device((ocriscv_fwcfg_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetBootMenuWait(
        JNIEnv *env, jclass cls, jlong handle, jint wait_ms) {
    (void)env; (void)cls; ocriscv_fwcfg_set_boot_menu_wait((ocriscv_fwcfg_t *)(intptr_t)handle, wait_ms);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetNographic(
        JNIEnv *env, jclass cls, jlong handle, jboolean nographic) {
    (void)env; (void)cls; ocriscv_fwcfg_set_nographic((ocriscv_fwcfg_t *)(intptr_t)handle, nographic != 0);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetNumHarts(
        JNIEnv *env, jclass cls, jlong handle, jint num_harts) {
    (void)env; (void)cls; ocriscv_fwcfg_set_num_harts((ocriscv_fwcfg_t *)(intptr_t)handle, (uint32_t)num_harts);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgPutFile(
        JNIEnv *env, jclass cls, jlong handle, jstring jname, jbyteArray jdata) {
    (void)cls;
    ocriscv_fwcfg_t *f = (ocriscv_fwcfg_t *)(intptr_t)handle;
    if (!f || !jname) return JNI_FALSE;
    char *name = npb_utf(env, jname); if (!name) return JNI_FALSE;
    jsize len = jdata ? (*env)->GetArrayLength(env, jdata) : 0;
    jbyte *data = jdata ? (*env)->GetByteArrayElements(env, jdata, NULL) : NULL;
    int rc = ocriscv_fwcfg_put_file(f, name, data, (size_t)len);
    if (data) (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
    free(name);
    return rc == 0 ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgRemoveFile(
        JNIEnv *env, jclass cls, jlong handle, jstring jname) {
    (void)cls;
    ocriscv_fwcfg_t *f = (ocriscv_fwcfg_t *)(intptr_t)handle;
    char *name = npb_utf(env, jname);
    if (f && name) ocriscv_fwcfg_remove_file(f, name);
    free(name);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSelector(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return ocriscv_fwcfg_selector((const ocriscv_fwcfg_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetSelector(
        JNIEnv *env, jclass cls, jlong handle, jint selector) {
    (void)env; (void)cls; ocriscv_fwcfg_set_selector((ocriscv_fwcfg_t *)(intptr_t)handle, (uint16_t)selector);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgDataOffset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jlong)ocriscv_fwcfg_data_offset((const ocriscv_fwcfg_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetDataOffset(
        JNIEnv *env, jclass cls, jlong handle, jlong offset) {
    (void)env; (void)cls; ocriscv_fwcfg_set_data_offset((ocriscv_fwcfg_t *)(intptr_t)handle, (uint64_t)offset);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgDmaHigh(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jlong)ocriscv_fwcfg_dma_addr_high((const ocriscv_fwcfg_t *)(intptr_t)handle);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeFwcfgSetDmaHigh(
        JNIEnv *env, jclass cls, jlong handle, jlong high) {
    (void)env; (void)cls; ocriscv_fwcfg_set_dma_addr_high((ocriscv_fwcfg_t *)(intptr_t)handle, (uint64_t)high);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartCreate(
        JNIEnv *env, jclass cls, jlong base_addr) {
    (void)env; (void)cls;
    return (jlong)(intptr_t)ocriscv_uart_create(NULL, OCRISCV_UART_IRQ, (uint64_t)base_addr);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartDestroy(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_uart_destroy((ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartRead(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_uart_device((ocriscv_uart_t *)(intptr_t)handle);
    return (d && d->ops && d->ops->read) ? (jlong)d->ops->read(d->ctx, (uint64_t)offset, (uint32_t)width) : 0;
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartWrite(
        JNIEnv *env, jclass cls, jlong handle, jlong offset, jint width, jlong value) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_uart_device((ocriscv_uart_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->write) d->ops->write(d->ctx, (uint64_t)offset, (uint32_t)width, (uint64_t)value);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartReset(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    ocriscv_device_t *d = ocriscv_uart_device((ocriscv_uart_t *)(intptr_t)handle);
    if (d && d->ops && d->ops->reset) d->ops->reset(d->ctx);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartPushRxByte(
        JNIEnv *env, jclass cls, jlong handle, jint value) {
    (void)env; (void)cls; ocriscv_uart_push_rx((ocriscv_uart_t *)(intptr_t)handle, (uint32_t)value & 0xFFU);
}
JNIEXPORT void JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartPushRxBytes(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jdata, jint off, jint len) {
    (void)cls; ocriscv_uart_t *u = (ocriscv_uart_t *)(intptr_t)handle;
    if (!u || !jdata || off < 0 || len <= 0) return;
    jsize alen = (*env)->GetArrayLength(env, jdata); if ((jlong)off + len > alen) return;
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL); if (!data) return;
    ocriscv_uart_push_rx_bytes(u, data + off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartPollRx(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jint)ocriscv_uart_poll_rx((ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartDrainTx(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls; ocriscv_uart_t *u = (ocriscv_uart_t *)(intptr_t)handle;
    size_t n = ocriscv_uart_tx_count(u);
    uint8_t *tmp = (uint8_t *)malloc(n ? n : 1U); if (!tmp) return NULL;
    size_t got = n ? ocriscv_uart_drain_tx(u, tmp, n) : 0;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)got);
    if (arr && got) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)got, (const jbyte *)tmp);
    free(tmp); return arr;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartHostWrite(
        JNIEnv *env, jclass cls, jlong handle, jbyteArray jdata, jint off, jint len) {
    (void)cls; ocriscv_uart_t *u = (ocriscv_uart_t *)(intptr_t)handle;
    if (!u || !jdata || off < 0 || len <= 0) return JNI_FALSE;
    jsize alen = (*env)->GetArrayLength(env, jdata); if ((jlong)off + len > alen) return JNI_FALSE;
    jbyte *data = (*env)->GetByteArrayElements(env, jdata, NULL); if (!data) return JNI_FALSE;
    bool q = ocriscv_uart_host_write(u, data + off, (size_t)len);
    (*env)->ReleaseByteArrayElements(env, jdata, data, JNI_ABORT);
    return q ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartTakeQuery(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return ocriscv_uart_take_query_event((ocriscv_uart_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jlong JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartStateVersion(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jlong)ocriscv_uart_state_version((const ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartTxCount(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jint)ocriscv_uart_tx_count((const ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartRxCount(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jint)ocriscv_uart_rx_count((const ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jint JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartAvailableRxSpace(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls; return (jint)ocriscv_uart_available_rx_space((const ocriscv_uart_t *)(intptr_t)handle);
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartFastTxSafe(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_uart_is_fast_tx_safe((const ocriscv_uart_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartIrqAsserted(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_uart_irq_asserted((const ocriscv_uart_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartRxIrqEnabled(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)env; (void)cls;
    return ocriscv_uart_is_rx_irq_enabled((const ocriscv_uart_t *)(intptr_t)handle) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jintArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartStateRegs(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls;
    ocriscv_uart_state_t st;
    if (!ocriscv_uart_export_state((const ocriscv_uart_t *)(intptr_t)handle, &st)) return NULL;
    jint vals[8] = { st.ier, st.lcr, st.mcr, st.scr, st.dll, st.dlm, st.fifo_enabled ? 1 : 0, st.tx_irq_pending ? 1 : 0 };
    ocriscv_uart_state_free(&st);
    jintArray out = (*env)->NewIntArray(env, 8);
    if (out) (*env)->SetIntArrayRegion(env, out, 0, 8, vals);
    return out;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartCopyRx(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls; ocriscv_uart_state_t st;
    if (!ocriscv_uart_export_state((const ocriscv_uart_t *)(intptr_t)handle, &st)) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)st.rx_len);
    if (arr && st.rx_len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)st.rx_len, (const jbyte *)st.rx_data);
    ocriscv_uart_state_free(&st); return arr;
}
JNIEXPORT jbyteArray JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartCopyTx(
        JNIEnv *env, jclass cls, jlong handle) {
    (void)cls; ocriscv_uart_state_t st;
    if (!ocriscv_uart_export_state((const ocriscv_uart_t *)(intptr_t)handle, &st)) return NULL;
    jbyteArray arr = (*env)->NewByteArray(env, (jsize)st.tx_len);
    if (arr && st.tx_len) (*env)->SetByteArrayRegion(env, arr, 0, (jsize)st.tx_len, (const jbyte *)st.tx_data);
    ocriscv_uart_state_free(&st); return arr;
}
JNIEXPORT jboolean JNICALL Java_com_ocriscv_platform_NativePlatformBridge_nativeUartImportState(
        JNIEnv *env, jclass cls, jlong handle, jintArray jregs, jbyteArray jrx, jbyteArray jtx) {
    (void)cls; ocriscv_uart_t *u = (ocriscv_uart_t *)(intptr_t)handle;
    if (!u) return JNI_FALSE;
    ocriscv_uart_state_t st; memset(&st, 0, sizeof(st));
    if (jregs && (*env)->GetArrayLength(env, jregs) >= 8) {
        jint vals[8]; (*env)->GetIntArrayRegion(env, jregs, 0, 8, vals);
        st.ier = vals[0]; st.lcr = vals[1]; st.mcr = vals[2]; st.scr = vals[3]; st.dll = vals[4]; st.dlm = vals[5];
        st.fifo_enabled = vals[6] != 0; st.tx_irq_pending = vals[7] != 0;
    }
    jbyte *rptr = jrx ? (*env)->GetByteArrayElements(env, jrx, NULL) : NULL;
    jbyte *tptr = jtx ? (*env)->GetByteArrayElements(env, jtx, NULL) : NULL;
    if (jrx) { st.rx_data = (uint8_t *)rptr; st.rx_len = (size_t)(*env)->GetArrayLength(env, jrx); }
    if (jtx) { st.tx_data = (uint8_t *)tptr; st.tx_len = (size_t)(*env)->GetArrayLength(env, jtx); }
    bool ok = ocriscv_uart_import_state(u, &st);
    if (rptr) (*env)->ReleaseByteArrayElements(env, jrx, rptr, JNI_ABORT);
    if (tptr) (*env)->ReleaseByteArrayElements(env, jtx, tptr, JNI_ABORT);
    return ok ? JNI_TRUE : JNI_FALSE;
}
#endif /* !OCRISCV_NO_JNI */

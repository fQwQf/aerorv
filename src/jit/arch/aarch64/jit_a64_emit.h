/* AAPCS64 emitter for Linux (memfd dual RW/RX aliases) and macOS
 * (single MAP_JIT mapping with per-thread pthread_jit_write_protect_np W^X). */
#include <unistd.h>
#include <assert.h>
#if defined(__APPLE__)
#include <pthread.h>
#include <sys/mman.h>
#include <sys/sysctl.h>
#include <libkern/OSCacheControl.h>
#ifndef MAP_ANON
#define MAP_ANON MAP_ANONYMOUS
#endif
#ifndef MAP_JIT
#define MAP_JIT 0x800
#endif
#endif

_Static_assert(RV_JIT_CODE_CAP <= (1u << 27), "A64 B range");
static inline void a64_jit_write_protect(bool enable) {
#if defined(__APPLE__) && defined(__aarch64__)
    pthread_jit_write_protect_np(enable ? 1 : 0);
#else
    (void)enable;
#endif
}
static void *a64_map(rv64_jit_state_t *jit, uint32_t size) {
#if defined(__APPLE__)
    void *mem = mmap(NULL, size, PROT_READ | PROT_WRITE | PROT_EXEC,
                     MAP_PRIVATE | MAP_ANON | MAP_JIT, -1, 0);
    if (mem == MAP_FAILED) return MAP_FAILED;
    jit->writable = (uint8_t *)mem;
    return mem;
#else
    int fd = memfd_create("ocriscv-jit", MFD_CLOEXEC);
    if (fd < 0) return MAP_FAILED;
    void *rx = MAP_FAILED;
    if (ftruncate(fd, size) == 0) {
        jit->writable = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (jit->writable != MAP_FAILED) {
            rx = mmap(NULL, size, PROT_READ | PROT_EXEC, MAP_SHARED, fd, 0);
            if (rx == MAP_FAILED) munmap(jit->writable, size);
        }
    }
    close(fd);
    return rx;
#endif
}

static void a64_flush_pending(rv64_jit_state_t *jit);
static void a64_publish(rv64_jit_state_t *jit, uint32_t from, uint32_t to) {
    /* Coalesce code publication and branch-patch ranges; flush once right
     * before entering translated code. Keep a bounded interval list instead
     * of one min/max span (bulk unlink can scatter 4-byte patches widely). */
    if (from >= to) return;
    for (uint32_t i = 0; i < jit->flush_cnt; ++i) {
        if (from <= jit->flush_hi[i] + 256u && to + 256u >= jit->flush_lo[i]) {
            if (from < jit->flush_lo[i]) jit->flush_lo[i] = from;
            if (to > jit->flush_hi[i]) jit->flush_hi[i] = to;
            jit->flush_pending = true;
            return;
        }
    }
    if (jit->flush_cnt >= 64u) a64_flush_pending(jit);
    jit->flush_lo[jit->flush_cnt] = from;
    jit->flush_hi[jit->flush_cnt] = to;
    jit->flush_cnt++;
    jit->flush_pending = true;
}
static void a64_flush_pending(rv64_jit_state_t *jit) {
    if (!jit->flush_pending) return;
    uint32_t cnt = jit->flush_cnt;
    jit->flush_cnt = 0u;
    jit->flush_pending = false;
    if (cnt == 0u) return;
#if defined(__APPLE__)
    for (uint32_t i = 0; i < cnt; ++i) {
        sys_icache_invalidate(jit->code_buf + jit->flush_lo[i],
                              (size_t)(jit->flush_hi[i] - jit->flush_lo[i]));
    }
#else
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uint32_t dline = 4u << ((uint32_t)(ctr >> 16) & 0xFu);
    uint32_t iline = 4u << ((uint32_t)ctr & 0xFu);
    if (dline < 16u || dline > 256u) dline = 64u;
    if (iline < 16u || iline > 256u) iline = 64u;
    for (uint32_t i = 0; i < cnt; ++i) {
        uintptr_t wp = ((uintptr_t)jit->writable + jit->flush_lo[i]) &
                       ~(uintptr_t)(dline - 1u);
        uintptr_t we = (uintptr_t)jit->writable + jit->flush_hi[i];
        for (; wp < we; wp += dline)
            __asm__ volatile("dc cvau, %0" :: "r"(wp) : "memory");
    }
    __asm__ volatile("dsb ish" ::: "memory");
    for (uint32_t i = 0; i < cnt; ++i) {
        uintptr_t cp = ((uintptr_t)jit->code_buf + jit->flush_lo[i]) &
                       ~(uintptr_t)(iline - 1u);
        uintptr_t ce = (uintptr_t)jit->code_buf + jit->flush_hi[i];
        for (; cp < ce; cp += iline)
            __asm__ volatile("ic ivau, %0" :: "r"(cp) : "memory");
    }
    __asm__ volatile("dsb ish\n\tisb" ::: "memory");
#endif
}

#define A64_NOP 0xd503201fu
static uint32_t a64_jump(uint32_t from, uint32_t to) {
    return 0x14000000u | (((to - from) >> 2) & 0x03ffffffu);
}
static void jit_set_chain(rv64_jit_state_t *jit, uint32_t off, uint32_t target) {
    uint32_t word = target ? a64_jump(off, target) : A64_NOP;
    __atomic_store_n((uint32_t *)(jit->writable + off), word, __ATOMIC_RELEASE);
    a64_publish(jit, off, off + 4);
}

/* x19..x21 survive helpers, x22..x29 cache guest registers; x10..x15 and x18
 * are volatile extra pins spilled around C helper calls.
 * x0..x17 and v0..v7 are volatile. The dispatcher owns the frame. */
enum { CTX = 19, BUD = 20, PC = 21, ZR = 31 };
enum { EQ = 0, NE = 1, HS = 2, LO = 3, GE = 10, LT = 11 };
#define CPU_OFF(field) ((uint32_t)offsetof(rv64_cpu_t, field))

typedef struct {
    uint32_t branch_off;
    uint64_t pc;
    uint32_t insn;
    uint16_t idx;
    uint8_t len;
    uintptr_t fn;
} a64_slow_job_t;
typedef struct {
    uint32_t miss_br;
    uint32_t reserved_br;
    uint32_t resume_off;
    uint64_t pc;
    uint32_t insn;
    uint16_t idx;
    uint8_t len;
    uint8_t is_store;
    uint8_t va_reg;
    uint8_t fix_tag;
    uint8_t _va_pad[2];
    uint32_t fix_mask;
    uintptr_t fn;
} a64_mem_job_t;
#define A64_MAX_SLOW_JOBS 256
#define A64_MAX_MEM_JOBS  256
#define A64_MAX_BR_JOBS   256
#define A64_MAX_CACHE_JOBS 4
typedef struct {
    uint32_t miss_branch_off;
    uint32_t resume_label;
    uint64_t pc;
    uint32_t insn;
    uint16_t idx;
    uint8_t len;
    uint8_t va_reg;
    uint8_t cache_slot;
    uint8_t _pad[3];
    uint32_t fix_mask;
} a64_cache_job_t;
typedef struct {
    uint32_t br_off;
    uint32_t dirty;
    uint64_t target;
    uint16_t idx;
    uint16_t _pad;
} a64_br_job_t;
typedef struct {
    rv64_jit_state_t *jit;
    uint32_t pos, cap;
    bool overflow;
    uint8_t slot[32];
    uint32_t dirty;
    uint8_t fp_slot[32];
    bool fp_marked;
    uint32_t flags, page, loop;
    uint64_t start;
    bool unlinked;
    bool partial;
    uint32_t cold_lbl0, cold_lbl1;
    bool has_cold, cold_sync;
    bool omit_sxtw;
    uint8_t cache_n;
    uint8_t cache_tag[4]; /* per-load-site page tag registers */
    uint8_t cache_add[4]; /* per-load-site host addend registers */
    const uint32_t *s32_before;
    a64_slow_job_t slow_jobs[A64_MAX_SLOW_JOBS];
    uint16_t slow_n;
    a64_mem_job_t mem_jobs[A64_MAX_MEM_JOBS];
    uint16_t mem_n;
    a64_br_job_t br_jobs[A64_MAX_BR_JOBS];
    uint16_t br_n;
    a64_cache_job_t cache_jobs[A64_MAX_CACHE_JOBS];
    uint16_t cache_job_n;
} a64_t;

static void word(a64_t *b, uint32_t w) {
    if (b->pos + 4 > b->cap) {
        b->overflow = true;
        return;
    }
    memcpy(b->jit->writable + b->pos, &w, 4);
    b->pos += 4;
}
static void rr(a64_t *b, uint32_t w, int d, int a) {
    word(b, w | (a << 5) | d);
}
static void rrr(a64_t *b, uint32_t w, int d, int a, int c) {
    rr(b, w | (c << 16), d, a);
}
static void mov(a64_t *b, int d, int a) {
    if (d != a) rrr(b, 0xaa000000, d, ZR, a);
}
static void imm(a64_t *b, int d, uint64_t val) {
    bool neg = (val >> 48) == 0xffff;
    uint64_t rest = neg ? ~val : val;
    bool first = true;
    for (int i = 0; i < 4; ++i, rest >>= 16) {
        if (!(rest & 65535) && (rest || !first)) continue;
        uint32_t part = (first ? rest : (val >> (16*i))) & 65535;
        word(b, (first ? (neg ? 0x92800000 : 0xd2800000) : 0xf2800000) |
                (i << 21) | (part << 5) | d);
        first = false;
        if (!rest) break;
    }
}
static void addi(a64_t *b, int d, int a, int64_t v) {
    if (a == ZR) imm(b, d, v);
    else if (!v) mov(b, d, a);
    else if (v > -4096 && v < 4096)
        rr(b, (v < 0 ? 0xd1000000 : 0x91000000) | ((uint32_t)llabs(v) << 10), d, a);
    else {
        imm(b, 17, v);
        rrr(b, 0x8b000000, d, a, 17);
    }
}
static void memop(a64_t *b, bool load, int reg, int base, unsigned off, unsigned scale) {
    assert((off >> scale) < 4096 && (off & ((1u << scale)-1)) == 0);
    rr(b, 0x39000000u | (scale << 30) | (load << 22) | ((off >> scale) << 10), reg, base);
}
static void ld(a64_t *b, int d, unsigned off) { memop(b, true, d, CTX, off, 3); }
/* SoftMMU tag reads need acquire ordering only when another hart can race
 * with this hart's SMC invalidation; single-hart JIT uses a plain load. */
static void ld_tag(a64_t *b, int d, int base) {
    if (b->jit->is_smp) rr(b, 0xc8dffc00, d, base); /* ldar */
    else word(b, 0xf9400000u | ((uint32_t)base << 5) | (uint32_t)d);
}
static void st(a64_t *b, int s, unsigned off) { memop(b, false, s, CTX, off, 3); }
static void ldp_ctx(a64_t *b, int r1, int r2, unsigned off) {
    assert((off & 7u) == 0u && (off >> 3) < 128u);
    word(b, 0xa9400000u | ((off >> 3) << 15) | ((uint32_t)r2 << 10) |
             ((uint32_t)CTX << 5) | (uint32_t)r1);
}
static void stp_ctx(a64_t *b, int r1, int r2, unsigned off) {
    assert((off & 7u) == 0u && (off >> 3) < 128u);
    word(b, 0xa9000000u | ((off >> 3) << 15) | ((uint32_t)r2 << 10) |
             ((uint32_t)CTX << 5) | (uint32_t)r1);
}
static void jump(a64_t *b, uint32_t to) { word(b, a64_jump(b->pos, to)); }
static uint32_t label(a64_t *b, unsigned cond) {
    uint32_t at = b->pos;
    word(b, 0x54000000 | cond);
    return at;
}
/* CBZ/CBNZ use the same imm19 field as B.cond, so bind() patches both. */
static uint32_t label_cbz(a64_t *b, int reg, bool nonzero) {
    uint32_t at = b->pos;
    word(b, (nonzero ? 0xb5000000u : 0xb4000000u) | (uint32_t)reg);
    return at;
}
static void bind(a64_t *b, uint32_t at) {
    if (b->overflow) return;
    assert(b->pos - at < (1u << 20));
    uint32_t *w = (uint32_t *)(b->jit->writable + at);
    *w |= ((b->pos - at) >> 2) << 5;
}
static void a64_cache_invalidate_all(a64_t *b) {
    for (uint8_t k = 0; k < b->cache_n; ++k) imm(b, b->cache_tag[k], RV_JIT_MEM_CACHE_INVALID_TAG);
}
static void call(a64_t *b, uintptr_t fn) {
    imm(b, 16, fn);
    word(b, 0xd63f0200); /* blr x16 */
    /* Caller-saved tag registers may be clobbered by the C helper; callee-
     * saved tag registers survive and non-fill helpers do not change mappings. */
    for (uint8_t k = 0; k < b->cache_n; ++k) {
        int r = b->cache_tag[k];
        if (r < 19) imm(b, r, 1u);
    }
}
static void leave(a64_t *b) { jump(b, b->jit->exit_epilogue_off); }
static void jit_detect_cpu_features(rv64_jit_state_t *jit) {
    jit->has_fma3 = true; /* fused multiply-add is baseline on arm64 */
    jit->has_sha2 = rv64_host_has_sha2();
}
static void jit_emit_trampoline(rv64_jit_state_t *jit) {
    a64_t code = {.jit = jit, .cap = jit->code_cap};
    a64_t *b = &code;
    word(b, 0xd503245f); /* bti c */
    for (int i = 18; i <= 28; i += 2)
        rr(b, 0xa9bf0000 | ((i+1) << 10), i, 31); /* stp x18..x29 [sp,#-16]! */
    rr(b, 0xa9bf0000 | (31u << 10), 30, 31);      /* stp x30, xzr [sp,#-16]! */
    mov(b, CTX, 0);
    mov(b, BUD, 1);
    ld(b, PC, CPU_OFF(pc));
    word(b, 0xd61f0040); /* br x2 */
    jit->exit_epilogue_off = b->pos;
    mov(b, 0, BUD);
    rr(b, 0xa8c10000 | (31u << 10), 30, 31);      /* ldp x30, xzr [sp],#16 */
    for (int i = 28; i >= 18; i -= 2)
        rr(b, 0xa8c10000 | ((i+1) << 10), i, 31); /* ldp x18..x29 [sp],#16 */
    word(b, 0xd65f03c0);
    jit->trampoline_end = jit->code_used = b->pos;
    a64_publish(jit, 0, b->pos);
    memcpy(&jit->enter_fn, &jit->code_buf, sizeof(jit->enter_fn));
}

/*
 * OC-RISC-V Host OS Executable Memory & Cache-Coherency HAL
 *
 * Isolates all OS-specific executable memory allocation, W^X per-thread write
 * protection, and instruction-cache invalidation away from ISA codegen backends:
 *   - Windows x64 / ARM64 : VirtualAlloc(PAGE_EXECUTE_READWRITE) + FlushInstructionCache
 *   - macOS Apple Silicon : single MAP_JIT mapping + pthread_jit_write_protect_np
 *                           + coalesced sys_icache_invalidate
 *   - Linux AArch64       : memfd_create dual RW/RX MAP_SHARED mappings + ctr_el0
 *                           dc cvau / ic ivau cache-line maintenance
 *   - Linux x86-64 / POSIX: mmap(PROT_READ|PROT_WRITE|PROT_EXEC) (+ __builtin___clear_cache
 *                           on non-x86 architectures when running external backend plugins)
 */
#ifndef OCRISCV_JIT_OS_MEM_H
#define OCRISCV_JIT_OS_MEM_H

#include "../ocriscv_jit.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#elif defined(__linux__) || defined(__APPLE__)
#include <sys/mman.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <pthread.h>
#include <sys/sysctl.h>
#include <libkern/OSCacheControl.h>
#ifndef MAP_ANON
#define MAP_ANON MAP_ANONYMOUS
#endif
#ifndef MAP_JIT
#define MAP_JIT 0x800
#endif
#endif
#endif

static inline void rv64_jit_os_write_protect(bool enable_exec_only) {
#if defined(__APPLE__) && defined(__aarch64__)
    pthread_jit_write_protect_np(enable_exec_only ? 1 : 0);
#else
    (void)enable_exec_only;
#endif
}

static inline bool rv64_jit_os_alloc(rv64_jit_state_t *jit, uint32_t size) {
    if (jit == NULL || size == 0U) return false;
#if defined(_WIN32)
    void *mem = VirtualAlloc(NULL, size, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (mem == NULL) return false;
    jit->code_buf = (uint8_t *)mem;
    jit->writable = (uint8_t *)mem;
    return true;
#elif defined(__APPLE__)
    void *mem = mmap(NULL, size, PROT_READ | PROT_WRITE | PROT_EXEC,
                     MAP_PRIVATE | MAP_ANON | MAP_JIT, -1, 0);
    if (mem == MAP_FAILED) return false;
    jit->code_buf = (uint8_t *)mem;
    jit->writable = (uint8_t *)mem;
    rv64_jit_os_write_protect(false);
    return true;
#elif defined(__linux__) && defined(__aarch64__) && !defined(__AARCH64EB__)
    int fd = memfd_create("ocriscv-jit", MFD_CLOEXEC);
    if (fd < 0) return false;
    void *rx = MAP_FAILED;
    uint8_t *rw = (uint8_t *)MAP_FAILED;
    if (ftruncate(fd, size) == 0) {
        rw = (uint8_t *)mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (rw != (uint8_t *)MAP_FAILED) {
            rx = mmap(NULL, size, PROT_READ | PROT_EXEC, MAP_SHARED, fd, 0);
            if (rx == MAP_FAILED) {
                munmap(rw, size);
                rw = (uint8_t *)MAP_FAILED;
            }
        }
    }
    close(fd);
    if (rx == MAP_FAILED) return false;
    jit->code_buf = (uint8_t *)rx;
    jit->writable = rw;
    return true;
#elif defined(__linux__)
    void *mem = mmap(NULL, size, PROT_READ | PROT_WRITE | PROT_EXEC,
                     MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (mem == MAP_FAILED) return false;
    jit->code_buf = (uint8_t *)mem;
    jit->writable = (uint8_t *)mem;
    return true;
#else
    return false;
#endif
}

static inline void rv64_jit_os_free(rv64_jit_state_t *jit) {
    if (jit == NULL || jit->code_buf == NULL) return;
#if defined(_WIN32)
    VirtualFree(jit->code_buf, 0, MEM_RELEASE);
#elif defined(__linux__) || defined(__APPLE__)
    if (jit->writable != NULL && jit->writable != jit->code_buf) {
        munmap(jit->writable, jit->code_alloc_size);
    }
    munmap(jit->code_buf, jit->code_alloc_size);
#endif
    jit->code_buf = NULL;
    jit->writable = NULL;
}

static inline void rv64_jit_os_flush_icache(rv64_jit_state_t *jit) {
#if defined(__x86_64__) || defined(_M_X64)
    /* x86-64 hardware maintains coherent I/D caches for same-address writes; zero cost. */
    (void)jit;
#else
    if (!jit->flush_pending) return;
    uint32_t cnt = jit->flush_cnt;
    jit->flush_cnt = 0U;
    jit->flush_pending = false;
    if (cnt == 0U) return;
#if defined(__APPLE__)
    for (uint32_t i = 0U; i < cnt; ++i) {
        sys_icache_invalidate(jit->code_buf + jit->flush_lo[i],
                              (size_t)(jit->flush_hi[i] - jit->flush_lo[i]));
    }
#elif defined(__aarch64__) && defined(__linux__)
    uint64_t ctr = 0ULL;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uint32_t dline = 4U << ((uint32_t)(ctr >> 16) & 0xFU);
    uint32_t iline = 4U << ((uint32_t)ctr & 0xFU);
    if (dline < 16U || dline > 256U) dline = 64U;
    if (iline < 16U || iline > 256U) iline = 64U;
    for (uint32_t i = 0U; i < cnt; ++i) {
        uintptr_t wp = ((uintptr_t)jit->writable + jit->flush_lo[i]) &
                       ~(uintptr_t)(dline - 1U);
        uintptr_t we = (uintptr_t)jit->writable + jit->flush_hi[i];
        for (; wp < we; wp += dline) {
            __asm__ volatile("dc cvau, %0" :: "r"(wp) : "memory");
        }
    }
    __asm__ volatile("dsb ish" ::: "memory");
    for (uint32_t i = 0U; i < cnt; ++i) {
        uintptr_t cp = ((uintptr_t)jit->code_buf + jit->flush_lo[i]) &
                       ~(uintptr_t)(iline - 1U);
        uintptr_t ce = (uintptr_t)jit->code_buf + jit->flush_hi[i];
        for (; cp < ce; cp += iline) {
            __asm__ volatile("ic ivau, %0" :: "r"(cp) : "memory");
        }
    }
    __asm__ volatile("dsb ish\n\tisb" ::: "memory");
#elif defined(_WIN32)
    for (uint32_t i = 0U; i < cnt; ++i) {
        FlushInstructionCache(GetCurrentProcess(),
                              jit->code_buf + jit->flush_lo[i],
                              (SIZE_T)(jit->flush_hi[i] - jit->flush_lo[i]));
    }
#elif defined(__GNUC__) || defined(__clang__)
    for (uint32_t i = 0U; i < cnt; ++i) {
        __builtin___clear_cache((char *)(jit->code_buf + jit->flush_lo[i]),
                                (char *)(jit->code_buf + jit->flush_hi[i]));
    }
#endif
#endif
}

static inline void rv64_jit_os_publish_range(rv64_jit_state_t *jit, uint32_t from, uint32_t to) {
#if defined(__x86_64__) || defined(_M_X64)
    (void)jit;
    (void)from;
    (void)to;
#else
    if (from >= to) return;
    for (uint32_t i = 0U; i < jit->flush_cnt; ++i) {
        if (from <= jit->flush_hi[i] + 256U && to + 256U >= jit->flush_lo[i]) {
            if (from < jit->flush_lo[i]) jit->flush_lo[i] = from;
            if (to > jit->flush_hi[i]) jit->flush_hi[i] = to;
            jit->flush_pending = true;
            return;
        }
    }
    if (jit->flush_cnt >= 64U) {
        rv64_jit_os_flush_icache(jit);
    }
    jit->flush_lo[jit->flush_cnt] = from;
    jit->flush_hi[jit->flush_cnt] = to;
    jit->flush_cnt++;
    jit->flush_pending = true;
#endif
}

#endif /* OCRISCV_JIT_OS_MEM_H */

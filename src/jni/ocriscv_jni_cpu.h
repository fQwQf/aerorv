/*
 * OC-RISC-V JNI CPU & Direct-Memory Bridge (com.ocriscv.cpu.NativeCpuBridge)
 *
 * Included by src/ocriscv_native.c when building the Minecraft/Forge JNI library
 * (omitted in pure-C standalone builds via -DOCRISCV_NO_JNI).
 */
#ifndef OCRISCV_JNI_CPU_H
#define OCRISCV_JNI_CPU_H

#include <jni.h>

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

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_virtioBlockRead(
    JNIEnv *env, jclass cls, jlong handle, jlong guestAddr, jint len,
    jlong fileOffset, jstring path, jboolean readOnly) {
    (void)cls;
    return rv_virtio_direct_io(env, handle, guestAddr, len, fileOffset, path, readOnly, true);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_virtioBlockWrite(
    JNIEnv *env, jclass cls, jlong handle, jlong guestAddr, jint len,
    jlong fileOffset, jstring path, jboolean readOnly) {
    (void)cls;
    return rv_virtio_direct_io(env, handle, guestAddr, len, fileOffset, path, readOnly, false);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_virtioBlockFlush(
    JNIEnv *env, jclass cls, jstring path) {
    (void)cls;
    return rv_virtio_direct_flush(env, path);
}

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

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_create(
    JNIEnv *env, jclass cls, jlong ramBase, jlong ramSize) {
    (void)env;
    (void)cls;
    if (ramSize < 0) {
        return 0;
    }
    return (jlong)(uintptr_t)wrap_ocriscv_machine(create_machine((uint64_t)ramBase, (uint64_t)ramSize, 1U));
}

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_createMachine(
    JNIEnv *env, jclass cls, jlong ramBase, jlong ramSize, jint numHarts) {
    (void)env;
    (void)cls;
    if (ramSize < 0 || numHarts < 1 || numHarts > (jint)RV_MAX_HARTS) {
        return 0;
    }
    return (jlong)(uintptr_t)wrap_ocriscv_machine(create_machine((uint64_t)ramBase, (uint64_t)ramSize, (uint32_t)numHarts));
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getNumHarts(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    return (m != NULL) ? (jint)m->num_harts : 0;
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_destroy(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    ocriscv_destroy((ocriscv_machine_t *)(uintptr_t)handle);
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
    jni_views_pack_csrs(ctx);
}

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

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncStateToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_state_to_native_core(env, handle_to_ctx(handle), regs, fregs, csrs);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartStateToNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_state_to_native_core(env, handle_to_hart(handle, hartId), regs, fregs, csrs);
}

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

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncCpuRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_cpu_regs_to_native_core(env, handle_to_ctx(handle), regs, fregs, csrs);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartCpuRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_cpu_regs_to_native_core(env, handle_to_hart(handle, hartId), regs, fregs, csrs);
}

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

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncStateFromNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_state_from_native_core(env, handle_to_ctx(handle), regs, fregs, csrs);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartStateFromNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray regs, jlongArray fregs, jlongArray csrs) {
    (void)cls;
    sync_state_from_native_core(env, handle_to_hart(handle, hartId), regs, fregs, csrs);
}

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

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncVectorRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray vregs) {
    (void)cls;
    sync_vregs_to_native_core(env, handle_to_ctx(handle), vregs);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartVectorRegsToNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray vregs) {
    (void)cls;
    sync_vregs_to_native_core(env, handle_to_hart(handle, hartId), vregs);
}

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

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncVectorRegsFromNative(
    JNIEnv *env, jclass cls, jlong handle, jlongArray vregs) {
    (void)cls;
    sync_vregs_from_native_core(env, handle_to_ctx(handle), vregs);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartVectorRegsFromNative(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlongArray vregs) {
    (void)cls;
    sync_vregs_from_native_core(env, handle_to_hart(handle, hartId), vregs);
}

/* ============================================================================
 * Zero-copy DirectByteBuffer state views (native rv64_cpu_t is single source).
 * Java writes/reads native register arrays and the contiguous CSR mirror in
 * place; only tiny status/CRC-style projector calls cross JNI.
 * ========================================================================== */

static jobject make_state_view(JNIEnv *env, const void *ptr, jlong bytes) {
    if (env == NULL || ptr == NULL || bytes <= 0) {
        return NULL;
    }
    return (*env)->NewDirectByteBuffer(env, (void *)(uintptr_t)ptr, bytes);
}

JNIEXPORT jobject JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartRegsView(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    return make_state_view(env, ctx ? (const void *)ctx->regs : NULL,
                           (jlong)(sizeof(ctx->regs)));
}

JNIEXPORT jobject JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartFregsView(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    return make_state_view(env, ctx ? (const void *)ctx->fregs : NULL,
                           (jlong)(sizeof(ctx->fregs)));
}

JNIEXPORT jobject JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_getHartVregsView(
    JNIEnv *env, jclass cls, jlong handle, jint hartId) {
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    return make_state_view(env, ctx ? (const void *)ctx->vregs : NULL,
                           (jlong)(sizeof(ctx->vregs)));
}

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

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartStateToNativeDirect(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jboolean full) {
    (void)env;
    (void)cls;
    sync_direct_state_to_native_core(handle_to_hart(handle, hartId), full != JNI_FALSE);
}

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

JNIEXPORT jlong JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_syncHartStateFromNativeDirect(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jboolean pullFp, jboolean pullVec) {
    (void)env;
    (void)cls;
    return sync_direct_state_from_native_core(handle_to_hart(handle, hartId),
                                              pullFp != JNI_FALSE, pullVec != JNI_FALSE);
}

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

_Static_assert(sizeof(jlong) == sizeof(int64_t), "jlong must be 64-bit");

static jint run_hart_slice_core(
    JNIEnv *env, rv64_cpu_t *ctx, jint maxSteps, jlongArray clintParams, jlongArray outMeta) {
    int64_t cparams[6];
    const int64_t *cp = NULL;
    if (clintParams != NULL) {
        jlong jcparams[6];
        (*env)->GetLongArrayRegion(env, clintParams, 0, 6, jcparams);
        memcpy(cparams, jcparams, sizeof(cparams));
        cp = cparams;
    }
    int64_t out[14];
    jint rc = (jint)run_hart_slice_core_raw(ctx, (int32_t)maxSteps, cp, out);
    jni_views_pack_csrs(ctx);
    jlong jout[14];
    memcpy(jout, out, sizeof(jout));
    run_slice_write_out_meta(env, outMeta, jout);
    return rc;
}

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
    int64_t local_out[14];
    int64_t *out = local_out;
    if (outMeta != NULL) {
        if ((*env)->GetDirectBufferCapacity(env, outMeta) < 14) {
            return RV_EXIT_BUDGET;
        }
        void *p = (*env)->GetDirectBufferAddress(env, outMeta);
        if (p == NULL) {
            return RV_EXIT_BUDGET;
        }
        out = (int64_t *)p;
    }
    jni_views_apply_csrs(ctx);
    jint rc = (jint)run_hart_slice_core_raw(ctx, (int32_t)maxSteps, (const int64_t *)(const void *)cp, out);
    jni_views_pack_csrs(ctx);
    return rc;
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runSlice(
    JNIEnv *env, jclass cls, jlong handle, jint maxSteps, jlongArray clintParams, jlongArray outMeta) {
    (void)cls;
    return run_hart_slice_core(env, handle_to_ctx(handle), maxSteps, clintParams, outMeta);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runHartSlice(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jint maxSteps, jlongArray clintParams, jlongArray outMeta) {
    (void)cls;
    return run_hart_slice_core(env, handle_to_hart(handle, hartId), maxSteps, clintParams, outMeta);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runSliceDirect(
    JNIEnv *env, jclass cls, jlong handle, jint maxSteps, jobject clintParams, jobject outMeta) {
    (void)cls;
    return run_hart_slice_direct(env, handle_to_ctx(handle), maxSteps, clintParams, outMeta);
}

JNIEXPORT jint JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_runHartSliceDirect(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jint maxSteps, jobject clintParams, jobject outMeta) {
    (void)cls;
    return run_hart_slice_direct(env, handle_to_hart(handle, hartId), maxSteps, clintParams, outMeta);
}

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_completeMmio(
    JNIEnv *env, jclass cls, jlong handle, jlong readValue, jboolean fault,
    jlong faultCause, jlong faultTval) {
    (void)env;
    (void)cls;
    (void)complete_mmio_core(handle_to_ctx(handle), (uint64_t)readValue, fault != JNI_FALSE, (uint64_t)faultCause, (uint64_t)faultTval, false);
}

JNIEXPORT jboolean JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_completeHartMmio(
    JNIEnv *env, jclass cls, jlong handle, jint hartId, jlong readValue, jboolean fault,
    jlong faultCause, jlong faultTval) {
    (void)env;
    (void)cls;
    rv64_cpu_t *ctx = handle_to_hart(handle, hartId);
    if (ctx == NULL) {
        return JNI_FALSE;
    }
    bool unhandled = complete_mmio_core(ctx, (uint64_t)readValue, fault != JNI_FALSE, (uint64_t)faultCause, (uint64_t)faultTval, true);
    return unhandled ? JNI_TRUE : JNI_FALSE;
}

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
    bool unhandled = complete_mmio_core(ctx, (uint64_t)readValue, fault != JNI_FALSE, (uint64_t)faultCause, (uint64_t)faultTval, true);
    return unhandled ? JNI_TRUE : JNI_FALSE;
}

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
    bool unhandled = complete_mmio_core(ctx, (uint64_t)readValue, fault != JNI_FALSE, (uint64_t)faultCause, (uint64_t)faultTval, true);
    return unhandled ? JNI_TRUE : JNI_FALSE;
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
    jni_views_pack_csrs(ctx);
}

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

JNIEXPORT void JNICALL Java_com_ocriscv_cpu_NativeCpuBridge_beginAsyncIoTimeHold(
    JNIEnv *env, jclass cls, jlong handle) {
    (void)env;
    (void)cls;
    rv64_machine_t *m = handle_to_machine(handle);
    if (m != NULL) {
        __atomic_add_fetch(&m->io_time_hold, 1U, __ATOMIC_ACQ_REL);
    }
}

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

#endif /* OCRISCV_JNI_CPU_H */

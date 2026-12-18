/* Pure-C platform device bus and host time helpers. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "ocriscv_platform_internal.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if defined(_WIN32)
#include <windows.h>
#else
#include <sys/time.h>
#include <unistd.h>
#endif

typedef struct ocriscv_platform_state {
    ocriscv_machine_t *machine;
    ocriscv_device_t **devices;
    size_t count;
    size_t cap;
    struct ocriscv_platform_state *next;
} ocriscv_platform_state_t;

static ocriscv_platform_state_t *g_platform_states;
static volatile int g_platform_lock;

static void platform_lock(void) {
    while (__atomic_exchange_n(&g_platform_lock, 1, __ATOMIC_ACQUIRE) != 0) {}
}
static void platform_unlock(void) {
    __atomic_store_n(&g_platform_lock, 0, __ATOMIC_RELEASE);
}

static ocriscv_platform_state_t *platform_find_locked(ocriscv_machine_t *machine) {
    for (ocriscv_platform_state_t *s = g_platform_states; s != NULL; s = s->next) {
        if (s->machine == machine) return s;
    }
    return NULL;
}

static ocriscv_platform_state_t *platform_get(ocriscv_machine_t *machine, bool create) {
    if (machine == NULL) return NULL;
    platform_lock();
    ocriscv_platform_state_t *s = platform_find_locked(machine);
    if (s == NULL && create) {
        s = (ocriscv_platform_state_t *)calloc(1, sizeof(*s));
        if (s != NULL) {
            s->machine = machine;
            s->next = g_platform_states;
            g_platform_states = s;
        }
    }
    platform_unlock();
    return s;
}

void ocriscv_platform_machine_cleanup(ocriscv_machine_t *machine) {
    if (machine == NULL) return;
    platform_lock();
    ocriscv_platform_state_t **pp = &g_platform_states;
    while (*pp != NULL) {
        ocriscv_platform_state_t *s = *pp;
        if (s->machine == machine) {
            *pp = s->next;
            free(s->devices);
            free(s);
            platform_unlock();
            return;
        }
        pp = &s->next;
    }
    platform_unlock();
}

uint64_t ocriscv_host_monotonic_ns(void) {
#if defined(_WIN32)
    LARGE_INTEGER freq, cur;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&cur);
    if (freq.QuadPart > 0) {
        uint64_t q = (uint64_t)cur.QuadPart;
        uint64_t f = (uint64_t)freq.QuadPart;
        return (q / f) * 1000000000ULL + ((q % f) * 1000000000ULL) / f;
    }
    return (uint64_t)GetTickCount64() * 1000000ULL;
#else
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0ULL;
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#endif
}

uint64_t ocriscv_host_epoch_ns(void) {
#if defined(_WIN32)
    FILETIME ft;
    GetSystemTimeAsFileTime(&ft);
    uint64_t t = ((uint64_t)ft.dwHighDateTime << 32) | ft.dwLowDateTime;
    return (t - 116444736000000000ULL) * 100ULL;
#else
    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) return 0ULL;
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#endif
}

bool ocriscv_machine_add_device(ocriscv_machine_t *machine, ocriscv_device_t *device) {
    if (machine == NULL || device == NULL || device->ops == NULL || device->size == 0ULL) return false;
    ocriscv_platform_state_t *s = platform_get(machine, true);
    if (s == NULL) return false;
    platform_lock();
    for (size_t i = 0; i < s->count; ++i) {
        if (s->devices[i] == device) { platform_unlock(); return true; }
    }
    if (s->count == s->cap) {
        size_t nc = (s->cap == 0) ? 8 : s->cap * 2;
        ocriscv_device_t **nd = (ocriscv_device_t **)realloc(s->devices, nc * sizeof(*nd));
        if (nd == NULL) { platform_unlock(); return false; }
        s->devices = nd;
        s->cap = nc;
    }
    s->devices[s->count++] = device;
    platform_unlock();
    return true;
}

bool ocriscv_machine_remove_device(ocriscv_machine_t *machine, const ocriscv_device_t *device) {
    ocriscv_platform_state_t *s = platform_get(machine, false);
    if (s == NULL || device == NULL) return false;
    platform_lock();
    for (size_t i = 0; i < s->count; ++i) {
        if (s->devices[i] == device) {
            for (size_t j = i + 1; j < s->count; ++j) s->devices[j - 1] = s->devices[j];
            s->count--;
            platform_unlock();
            return true;
        }
    }
    platform_unlock();
    return false;
}

void ocriscv_machine_reset_devices(ocriscv_machine_t *machine) {
    ocriscv_platform_state_t *s = platform_get(machine, false);
    if (s == NULL) return;
    platform_lock();
    for (size_t i = 0; i < s->count; ++i) {
        ocriscv_device_t *d = s->devices[i];
        if (d != NULL && d->ops != NULL && d->ops->reset != NULL) d->ops->reset(d->ctx);
    }
    platform_unlock();
}

void ocriscv_machine_tick_devices(ocriscv_machine_t *machine, uint64_t now_ns) {
    ocriscv_platform_state_t *s = platform_get(machine, false);
    if (s == NULL) return;
    platform_lock();
    for (size_t i = 0; i < s->count; ++i) {
        ocriscv_device_t *d = s->devices[i];
        if (d != NULL && d->ops != NULL && d->ops->tick != NULL) d->ops->tick(d->ctx, now_ns);
    }
    platform_unlock();
}

static ocriscv_device_t *platform_find_device(ocriscv_platform_state_t *s, uint64_t phys_addr,
                                              uint32_t width) {
    if (s == NULL || (width != 1U && width != 2U && width != 4U && width != 8U)) return NULL;
    for (size_t i = s->count; i > 0; --i) {
        ocriscv_device_t *d = s->devices[i - 1];
        if (d == NULL || d->ops == NULL) continue;
        if (phys_addr < d->base) continue;
        uint64_t off = phys_addr - d->base;
        if (off <= d->size && (uint64_t)width <= d->size - off) return d;
    }
    return NULL;
}

bool ocriscv_machine_mmio_read(ocriscv_machine_t *machine, uint64_t phys_addr,
                               uint32_t width, uint64_t *out_value) {
    if (out_value != NULL) *out_value = 0ULL;
    ocriscv_platform_state_t *s = platform_get(machine, false);
    if (s == NULL) return false;
    platform_lock();
    ocriscv_device_t *d = platform_find_device(s, phys_addr, width);
    uint64_t val = 0ULL;
    bool handled = false;
    if (d != NULL) {
        val = d->ops->read(d->ctx, phys_addr - d->base, width);
        handled = true;
    }
    platform_unlock();
    if (handled && out_value != NULL) *out_value = val;
    return handled;
}

bool ocriscv_machine_mmio_write(ocriscv_machine_t *machine, uint64_t phys_addr,
                                uint32_t width, uint64_t value) {
    ocriscv_platform_state_t *s = platform_get(machine, false);
    if (s == NULL) return false;
    platform_lock();
    ocriscv_device_t *d = platform_find_device(s, phys_addr, width);
    if (d != NULL) d->ops->write(d->ctx, phys_addr - d->base, width, value);
    platform_unlock();
    return d != NULL;
}

size_t ocriscv_machine_device_count(const ocriscv_machine_t *machine) {
    ocriscv_platform_state_t *s = platform_get((ocriscv_machine_t *)machine, false);
    return s != NULL ? s->count : 0U;
}

ocriscv_device_t *ocriscv_machine_device_at(const ocriscv_machine_t *machine, size_t index) {
    ocriscv_platform_state_t *s = platform_get((ocriscv_machine_t *)machine, false);
    if (s == NULL) return NULL;
    platform_lock();
    ocriscv_device_t *d = (index < s->count) ? s->devices[index] : NULL;
    platform_unlock();
    return d;
}

/* Pure-C per-machine MMIO platform bus (sorted O(log N) interval dispatch),
 * automatic plugin snapshot binding, host-backed memory region mapper, and time helpers. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "aerovm_platform_internal.h"
#include "aerovm_snap_codec.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if defined(_WIN32)
#include <windows.h>
#else
#include <sys/time.h>
#include <unistd.h>
#endif

typedef struct aerovm_mmio_entry {
    uint64_t base;
    uint64_t end;            /* saturating base + size */
    uint64_t prefix_max_end; /* max(end) over [0..i] for O(log N) interval pruning */
    uint64_t reg_seq;        /* registration order (higher wins on overlap) */
    aerovm_device_t *dev;
} aerovm_mmio_entry_t;

typedef struct aerovm_owned_dev_entry {
    const aerovm_device_t *dev;
    void (*destroy_fn)(void *owner);
    void *owner;
} aerovm_owned_dev_entry_t;

typedef struct aerovm_platform_bus {
    volatile int lock;
    uint64_t next_seq;
    aerovm_device_t **devices;
    uint64_t *device_seqs;
    size_t count;
    size_t cap;
    aerovm_mmio_entry_t *mmio_map;
    size_t map_cap;
    bool map_dirty;
    aerovm_owned_dev_entry_t *owned;
    size_t owned_count;
    size_t owned_cap;
} aerovm_platform_bus_t;

static inline void bus_lock(aerovm_platform_bus_t *b) {
    while (__atomic_exchange_n(&b->lock, 1, __ATOMIC_ACQUIRE) != 0) {}
}

static inline void bus_unlock(aerovm_platform_bus_t *b) {
    __atomic_store_n(&b->lock, 0, __ATOMIC_RELEASE);
}

static void format_dev_snap_key(const aerovm_device_t *dev, char *buf, size_t cap) {
    const char *nm = (dev->name != NULL && dev->name[0] != '\0') ? dev->name : "anon";
    snprintf(buf, cap, "dev:%s@%llx", nm, (unsigned long long)dev->base);
}

static aerovm_platform_bus_t *platform_bus_get(aerovm_machine_t *machine, bool create) {
    if (machine == NULL) return NULL;
    aerovm_platform_bus_t *b = (aerovm_platform_bus_t *)aerovm_machine_get_platform_bus(machine);
    if (b != NULL || !create) return b;
    aerovm_platform_bus_t *nb = (aerovm_platform_bus_t *)calloc(1U, sizeof(*nb));
    if (nb == NULL) return NULL;
    aerovm_machine_set_platform_bus(machine, nb);
    return nb;
}

void aerovm_platform_machine_cleanup(aerovm_machine_t *machine) {
    if (machine == NULL) return;
    aerovm_platform_bus_t *b = (aerovm_platform_bus_t *)aerovm_machine_get_platform_bus(machine);
    if (b == NULL) return;
    aerovm_machine_set_platform_bus(machine, NULL);
    for (size_t i = b->owned_count; i > 0U; --i) {
        if (b->owned[i - 1U].destroy_fn != NULL) {
            b->owned[i - 1U].destroy_fn(b->owned[i - 1U].owner);
        }
    }
    free(b->owned);
    free(b->devices);
    free(b->device_seqs);
    free(b->mmio_map);
    free(b);
}

static void bus_rebuild_mmio_map_locked(aerovm_platform_bus_t *b) {
    if (!b->map_dirty) return;
    if (b->count > b->map_cap) {
        size_t nc = (b->map_cap == 0U) ? 16U : b->map_cap;
        while (nc < b->count) nc *= 2U;
        aerovm_mmio_entry_t *nm = (aerovm_mmio_entry_t *)realloc(b->mmio_map, nc * sizeof(*nm));
        if (nm == NULL) return;
        b->mmio_map = nm;
        b->map_cap = nc;
    }
    size_t n = 0U;
    for (size_t i = 0U; i < b->count; ++i) {
        aerovm_device_t *d = b->devices[i];
        if (d == NULL || d->ops == NULL || d->size == 0ULL) continue;
        uint64_t end = (d->size > UINT64_MAX - d->base) ? UINT64_MAX : (d->base + d->size);
        aerovm_mmio_entry_t e;
        e.base = d->base;
        e.end = end;
        e.prefix_max_end = 0ULL;
        e.reg_seq = b->device_seqs[i];
        e.dev = d;
        /* Insertion sort by (base ASC, reg_seq ASC). Typically N <= 32, done once on attach. */
        size_t pos = n;
        while (pos > 0U &&
               (b->mmio_map[pos - 1U].base > e.base ||
                (b->mmio_map[pos - 1U].base == e.base && b->mmio_map[pos - 1U].reg_seq > e.reg_seq))) {
            b->mmio_map[pos] = b->mmio_map[pos - 1U];
            pos--;
        }
        b->mmio_map[pos] = e;
        n++;
    }
    uint64_t max_end = 0ULL;
    for (size_t i = 0U; i < n; ++i) {
        if (b->mmio_map[i].end > max_end) max_end = b->mmio_map[i].end;
        b->mmio_map[i].prefix_max_end = max_end;
    }
    /* Zero any unused tail slot if a NULL/zero-size device was skipped */
    for (size_t i = n; i < b->count; ++i) {
        memset(&b->mmio_map[i], 0, sizeof(b->mmio_map[i]));
    }
    b->map_dirty = false;
}

static aerovm_device_t *bus_find_device_locked(aerovm_platform_bus_t *b, uint64_t phys_addr,
                                                uint32_t width) {
    if (b == NULL || b->count == 0U || (width != 1U && width != 2U && width != 4U && width != 8U)) {
        return NULL;
    }
    if (b->map_dirty) {
        bus_rebuild_mmio_map_locked(b);
    }
    if (b->mmio_map == NULL) {
        return NULL;
    }
    /* Binary search for rightmost entry with base <= phys_addr: O(log N) */
    size_t lo = 0U;
    size_t hi = b->count;
    while (lo < hi) {
        size_t mid = lo + ((hi - lo) >> 1);
        if (b->mmio_map[mid].dev != NULL && b->mmio_map[mid].base <= phys_addr) {
            lo = mid + 1U;
        } else {
            hi = mid;
        }
    }
    if (lo == 0U) return NULL;

    /* Interval-pruned backward scan: for disjoint MMIO maps, prefix_max_end[lo-2] <= phys_addr,
     * so this terminates after checking 1 entry while preserving exact LIFO overlay priority! */
    aerovm_device_t *best = NULL;
    uint64_t best_seq = 0ULL;
    for (size_t idx = lo; idx > 0U; --idx) {
        const aerovm_mmio_entry_t *e = &b->mmio_map[idx - 1U];
        if (e->prefix_max_end <= phys_addr) break;
        aerovm_device_t *d = e->dev;
        if (d == NULL) continue;
        uint64_t off = phys_addr - e->base;
        if (off <= d->size && (uint64_t)width <= d->size - off) {
            if (best == NULL || e->reg_seq > best_seq) {
                best = d;
                best_seq = e->reg_seq;
            }
        }
    }
    return best;
}

uint64_t aerovm_host_monotonic_ns(void) {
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

uint64_t aerovm_host_epoch_ns(void) {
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

bool aerovm_machine_add_device(aerovm_machine_t *machine, aerovm_device_t *device) {
    if (machine == NULL || device == NULL || device->ops == NULL || device->size == 0ULL) return false;
    aerovm_platform_bus_t *b = platform_bus_get(machine, true);
    if (b == NULL) return false;
    bus_lock(b);
    for (size_t i = 0U; i < b->count; ++i) {
        if (b->devices[i] == device) {
            bus_unlock(b);
            return true;
        }
    }
    if (b->count == b->cap) {
        size_t nc = (b->cap == 0U) ? 16U : b->cap * 2U;
        aerovm_device_t **nd = (aerovm_device_t **)realloc(b->devices, nc * sizeof(*nd));
        if (nd == NULL) { bus_unlock(b); return false; }
        b->devices = nd;
        uint64_t *ns = (uint64_t *)realloc(b->device_seqs, nc * sizeof(*ns));
        if (ns == NULL) { bus_unlock(b); return false; }
        b->device_seqs = ns;
        b->cap = nc;
    }
    b->devices[b->count] = device;
    b->device_seqs[b->count] = ++b->next_seq;
    b->count++;
    b->map_dirty = true;
    bus_rebuild_mmio_map_locked(b);
    bus_unlock(b);

    if (device->name != NULL && strcmp(device->name, "uart16550") == 0 && device->ctx != NULL) {
        aerovm_uart_bind_machine((aerovm_uart_t *)device->ctx, machine);
    }
    if (device->ops->save_state != NULL && device->ops->load_state != NULL) {
        char key[128];
        format_dev_snap_key(device, key, sizeof(key));
        (void)aerovm_snapshot_register(machine, key, device->ctx,
                                        device->ops->save_state, device->ops->load_state);
    }
    return true;
}

bool aerovm_machine_add_owned_device(aerovm_machine_t *machine, aerovm_device_t *device,
                                      void (*destroy_fn)(void *owner), void *owner) {
    if (!aerovm_machine_add_device(machine, device)) return false;
    if (destroy_fn == NULL) return true;
    aerovm_platform_bus_t *b = platform_bus_get(machine, false);
    if (b == NULL) return false;
    bus_lock(b);
    for (size_t i = 0U; i < b->owned_count; ++i) {
        if (b->owned[i].dev == device) {
            b->owned[i].destroy_fn = destroy_fn;
            b->owned[i].owner = owner;
            bus_unlock(b);
            return true;
        }
    }
    if (b->owned_count == b->owned_cap) {
        size_t nc = (b->owned_cap == 0U) ? 8U : b->owned_cap * 2U;
        aerovm_owned_dev_entry_t *no = (aerovm_owned_dev_entry_t *)realloc(b->owned, nc * sizeof(*no));
        if (no == NULL) {
            bus_unlock(b);
            (void)aerovm_machine_remove_device(machine, device);
            return false;
        }
        b->owned = no;
        b->owned_cap = nc;
    }
    b->owned[b->owned_count].dev = device;
    b->owned[b->owned_count].destroy_fn = destroy_fn;
    b->owned[b->owned_count].owner = owner;
    b->owned_count++;
    bus_unlock(b);
    return true;
}

bool aerovm_machine_remove_device(aerovm_machine_t *machine, const aerovm_device_t *device) {
    aerovm_platform_bus_t *b = platform_bus_get(machine, false);
    if (b == NULL || device == NULL) return false;
    bool removed = false;
    bus_lock(b);
    for (size_t i = 0U; i < b->count; ++i) {
        if (b->devices[i] == device) {
            for (size_t j = i + 1U; j < b->count; ++j) {
                b->devices[j - 1U] = b->devices[j];
                b->device_seqs[j - 1U] = b->device_seqs[j];
            }
            b->count--;
            b->map_dirty = true;
            bus_rebuild_mmio_map_locked(b);
            removed = true;
            break;
        }
    }
    bus_unlock(b);
    if (removed && device->name != NULL && strcmp(device->name, "uart16550") == 0 && device->ctx != NULL) {
        aerovm_uart_unbind_machine((aerovm_uart_t *)device->ctx, machine);
    }
    if (removed && device->ops != NULL &&
        device->ops->save_state != NULL && device->ops->load_state != NULL) {
        char key[128];
        format_dev_snap_key(device, key, sizeof(key));
        (void)aerovm_snapshot_unregister(machine, key);
    }
    return removed;
}

void aerovm_machine_reset_devices(aerovm_machine_t *machine) {
    aerovm_platform_bus_t *b = platform_bus_get(machine, false);
    if (b == NULL) return;
    bus_lock(b);
    for (size_t i = 0U; i < b->count; ++i) {
        aerovm_device_t *d = b->devices[i];
        if (d != NULL && d->ops != NULL && d->ops->reset != NULL) d->ops->reset(d->ctx);
    }
    bus_unlock(b);
}

void aerovm_machine_tick_devices(aerovm_machine_t *machine, uint64_t now_ns) {
    aerovm_platform_bus_t *b = platform_bus_get(machine, false);
    if (b == NULL) return;
    bus_lock(b);
    for (size_t i = 0U; i < b->count; ++i) {
        aerovm_device_t *d = b->devices[i];
        if (d != NULL && d->ops != NULL && d->ops->tick != NULL) d->ops->tick(d->ctx, now_ns);
    }
    bus_unlock(b);
}

bool aerovm_machine_mmio_read(aerovm_machine_t *machine, uint64_t phys_addr,
                               uint32_t width, uint64_t *out_value) {
    if (out_value != NULL) *out_value = 0ULL;
    aerovm_platform_bus_t *b = platform_bus_get(machine, false);
    if (b == NULL) return false;
    bus_lock(b);
    aerovm_device_t *d = bus_find_device_locked(b, phys_addr, width);
    uint64_t val = 0ULL;
    bool handled = false;
    if (d != NULL && d->ops->read != NULL) {
        val = d->ops->read(d->ctx, phys_addr - d->base, width);
        handled = true;
    }
    bus_unlock(b);
    if (handled && out_value != NULL) *out_value = val;
    return handled;
}

bool aerovm_machine_mmio_write(aerovm_machine_t *machine, uint64_t phys_addr,
                                uint32_t width, uint64_t value) {
    aerovm_platform_bus_t *b = platform_bus_get(machine, false);
    if (b == NULL) return false;
    bus_lock(b);
    aerovm_device_t *d = bus_find_device_locked(b, phys_addr, width);
    if (d != NULL && d->ops->write != NULL) {
        d->ops->write(d->ctx, phys_addr - d->base, width, value);
    }
    bus_unlock(b);
    return d != NULL;
}

/* Lock-free MTTCG MMIO fastpath for fine-grained thread-safe devices (VirtIO-BLK):
 * releases bus_lock BEFORE invoking device ops so parallel queues & preadv/pwritev never serialize! */
bool aerovm_machine_mmio_try_lockfree(aerovm_machine_t *machine, bool is_read,
                                      uint64_t phys_addr, uint32_t width, uint64_t write_val,
                                      uint64_t *out_read_val) {
    if (out_read_val != NULL) *out_read_val = 0ULL;
    aerovm_platform_bus_t *b = platform_bus_get(machine, false);
    if (b == NULL) return false;
    bus_lock(b);
    aerovm_device_t *d = bus_find_device_locked(b, phys_addr, width);
    bool is_lf_dev = (d != NULL && d->ops != NULL && d->name != NULL &&
                      strcmp(d->name, "virtio-blk") == 0);
    const aerovm_device_ops_t *ops = is_lf_dev ? d->ops : NULL;
    void *dctx = is_lf_dev ? d->ctx : NULL;
    uint64_t off = is_lf_dev ? (phys_addr - d->base) : 0ULL;
    bus_unlock(b);
    if (!is_lf_dev) return false;
    if (is_read) {
        if (ops->read != NULL) {
            uint64_t v = ops->read(dctx, off, width);
            if (out_read_val != NULL) *out_read_val = v;
        }
    } else {
        if (ops->write != NULL) {
            ops->write(dctx, off, width, write_val);
        }
    }
    return true;
}

size_t aerovm_machine_device_count(const aerovm_machine_t *machine) {
    aerovm_platform_bus_t *b = platform_bus_get((aerovm_machine_t *)machine, false);
    if (b == NULL) return 0U;
    bus_lock(b);
    size_t n = b->count;
    bus_unlock(b);
    return n;
}

aerovm_device_t *aerovm_machine_device_at(const aerovm_machine_t *machine, size_t index) {
    aerovm_platform_bus_t *b = platform_bus_get((aerovm_machine_t *)machine, false);
    if (b == NULL) return NULL;
    bus_lock(b);
    aerovm_device_t *d = (index < b->count) ? b->devices[index] : NULL;
    bus_unlock(b);
    return d;
}

/* ============================================================================
 * Generic Host-Backed Memory / Register Aperture Device (aerovm_host_region_t)
 * ========================================================================== */

struct aerovm_host_region {
    uint8_t *ptr;
    uint64_t size;
    bool read_only;
    bool owns_buffer;
    char *name_copy;
    aerovm_device_t dev;
};

static uint64_t host_region_read(void *ctx, uint64_t offset, uint32_t width) {
    const aerovm_host_region_t *hr = (const aerovm_host_region_t *)ctx;
    if (hr == NULL || hr->ptr == NULL || offset > hr->size || (uint64_t)width > hr->size - offset) {
        return 0ULL;
    }
    const uint8_t *p = hr->ptr + offset;
    switch (width) {
        case 1U: return (uint64_t)p[0];
        case 2U: return (uint64_t)p[0] | ((uint64_t)p[1] << 8);
        case 4U: return (uint64_t)p[0] | ((uint64_t)p[1] << 8) |
                        ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24);
        case 8U: {
            uint64_t v = 0ULL;
            for (unsigned i = 0U; i < 8U; ++i) v |= ((uint64_t)p[i] << (i * 8U));
            return v;
        }
        default: return 0ULL;
    }
}

static void host_region_write(void *ctx, uint64_t offset, uint32_t width, uint64_t value) {
    aerovm_host_region_t *hr = (aerovm_host_region_t *)ctx;
    if (hr == NULL || hr->ptr == NULL || hr->read_only ||
        offset > hr->size || (uint64_t)width > hr->size - offset) {
        return;
    }
    uint8_t *p = hr->ptr + offset;
    for (uint32_t i = 0U; i < width; ++i) {
        p[i] = (uint8_t)((value >> (i * 8U)) & 0xFFULL);
    }
}

static bool host_region_save(void *ctx, uint8_t **out, size_t *len) {
    const aerovm_host_region_t *hr = (const aerovm_host_region_t *)ctx;
    if (hr == NULL) return false;
    snapw_t w;
    memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x48524731U); /* "HRG1" */
    snapw_u64(&w, hr->size);
    snapw_u8(&w, hr->read_only ? 1U : 0U);
    if (!hr->read_only && hr->ptr != NULL && hr->size > 0ULL && hr->size <= (64ULL << 20)) {
        snapw_u8(&w, 1U);
        snapw_put(&w, hr->ptr, (size_t)hr->size);
    } else {
        snapw_u8(&w, 0U);
    }
    return snapw_finish(&w, out, len);
}

static bool host_region_load(void *ctx, const uint8_t *data, size_t len) {
    aerovm_host_region_t *hr = (aerovm_host_region_t *)ctx;
    if (hr == NULL) return false;
    snapr_t r;
    snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x48524731U) return false;
    uint64_t sz = snapr_u64(&r);
    (void)snapr_u8(&r);
    uint8_t has_payload = snapr_u8(&r);
    if (r.fail || sz != hr->size) return false;
    if (has_payload != 0U) {
        if (hr->read_only || hr->ptr == NULL || !snapr_get(&r, hr->ptr, (size_t)sz)) return false;
    }
    return !r.fail;
}

static const aerovm_device_ops_t k_host_region_ops = {
    .read = host_region_read,
    .write = host_region_write,
    .reset = NULL,
    .tick = NULL,
    .emit_fdt = NULL,
    .save_state = host_region_save,
    .load_state = host_region_load,
};

aerovm_host_region_t *aerovm_host_region_create(void *host_ptr, uint64_t phys_base,
                                                  uint64_t size, bool read_only,
                                                  const char *name) {
    if (size == 0ULL || size > (uint64_t)SIZE_MAX) return NULL;
    aerovm_host_region_t *hr = (aerovm_host_region_t *)calloc(1U, sizeof(*hr));
    if (hr == NULL) return NULL;
    if (host_ptr != NULL) {
        hr->ptr = (uint8_t *)host_ptr;
        hr->owns_buffer = false;
    } else {
        hr->ptr = (uint8_t *)calloc(1U, (size_t)size);
        if (hr->ptr == NULL) { free(hr); return NULL; }
        hr->owns_buffer = true;
    }
    hr->size = size;
    hr->read_only = read_only;
    const char *nm = (name != NULL && name[0] != '\0') ? name : "host-region";
    size_t nlen = strlen(nm) + 1U;
    hr->name_copy = (char *)malloc(nlen);
    if (hr->name_copy != NULL) memcpy(hr->name_copy, nm, nlen);
    hr->dev.ops = &k_host_region_ops;
    hr->dev.ctx = hr;
    hr->dev.base = phys_base;
    hr->dev.size = size;
    hr->dev.name = hr->name_copy != NULL ? hr->name_copy : "host-region";
    return hr;
}

void aerovm_host_region_destroy(aerovm_host_region_t *region) {
    if (region == NULL) return;
    if (region->owns_buffer) free(region->ptr);
    free(region->name_copy);
    free(region);
}

aerovm_device_t *aerovm_host_region_device(aerovm_host_region_t *region) {
    return region != NULL ? &region->dev : NULL;
}

void *aerovm_host_region_data(aerovm_host_region_t *region) {
    return region != NULL ? region->ptr : NULL;
}

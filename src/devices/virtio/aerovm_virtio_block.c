/* Pure-C VirtIO-MMIO v2 block device core (QEMU 11.2 virt compatible:
 * zero-copy preadv/pwritev MultiReqBuffer batching, MQ 1..16, INDIRECT_DESC, CONFIG_WCE). */
#if !defined(_WIN32) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE
#endif
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#ifndef _FILE_OFFSET_BITS
#define _FILE_OFFSET_BITS 64
#endif
#include "aerovm_block_internal.h"
#include "aerovm_snap_codec.h"

#include <errno.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if !defined(_WIN32)
#include <fcntl.h>
#include <pthread.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <unistd.h>
#endif

#define VBLK_MAGIC_VALUE             0x74726976U
#define VBLK_VERSION_MODERN          2U
#define VBLK_DEVICE_ID_BLOCK         2U
#define VBLK_VENDOR_ID_QEMU          0x554D4551U
#define VBLK_QUEUE_NUM_MAX           256U
#define VBLK_MAX_QUEUES              16U
#define VBLK_REG_MAGIC_VALUE         0x000ULL
#define VBLK_REG_VERSION             0x004ULL
#define VBLK_REG_DEVICE_ID           0x008ULL
#define VBLK_REG_VENDOR_ID           0x00CULL
#define VBLK_REG_DEVICE_FEATURES     0x010ULL
#define VBLK_REG_DEVICE_FEATURES_SEL 0x014ULL
#define VBLK_REG_DRIVER_FEATURES     0x020ULL
#define VBLK_REG_DRIVER_FEATURES_SEL 0x024ULL
#define VBLK_REG_QUEUE_SEL           0x030ULL
#define VBLK_REG_QUEUE_NUM_MAX       0x034ULL
#define VBLK_REG_QUEUE_NUM           0x038ULL
#define VBLK_REG_QUEUE_READY         0x044ULL
#define VBLK_REG_QUEUE_NOTIFY        0x050ULL
#define VBLK_REG_INTERRUPT_STATUS    0x060ULL
#define VBLK_REG_INTERRUPT_ACK       0x064ULL
#define VBLK_REG_STATUS              0x070ULL
#define VBLK_REG_QUEUE_DESC_LOW      0x080ULL
#define VBLK_REG_QUEUE_DESC_HIGH     0x084ULL
#define VBLK_REG_QUEUE_DRIVER_LOW    0x090ULL
#define VBLK_REG_QUEUE_DRIVER_HIGH   0x094ULL
#define VBLK_REG_QUEUE_DEVICE_LOW    0x0A0ULL
#define VBLK_REG_QUEUE_DEVICE_HIGH   0x0A4ULL
#define VBLK_REG_CONFIG_GENERATION   0x0FCULL
#define VBLK_REG_CONFIG_BASE         0x100ULL

#define VBLK_F_SIZE_MAX              (1ULL << 1)
#define VBLK_F_SEG_MAX               (1ULL << 2)
#define VBLK_F_RO                    (1ULL << 5)
#define VBLK_F_BLK_SIZE              (1ULL << 6)
#define VBLK_F_FLUSH                 (1ULL << 9)
#define VBLK_F_CONFIG_WCE            (1ULL << 11)
#define VBLK_F_MQ                    (1ULL << 12)
#define VBLK_F_INDIRECT_DESC         (1ULL << 28)
#define VBLK_F_VERSION_1             (1ULL << 32)

#define VBLK_DESC_F_NEXT             1U
#define VBLK_DESC_F_WRITE            2U
#define VBLK_DESC_F_INDIRECT         4U
#define VBLK_T_IN                    0U
#define VBLK_T_OUT                   1U
#define VBLK_T_FLUSH                 4U
#define VBLK_T_GET_ID                8U
#define VBLK_S_OK                    0U
#define VBLK_S_IOERR                 1U
#define VBLK_S_UNSUPP                2U
#define VBLK_ID_BYTES                20U
#define VBLK_CONFIG_SIZE_MAX         (1U << 20)
#define VBLK_MAX_SEG_SIZE            (64U << 20)
#define VBLK_SECTOR_SIZE             512U

#define VBLK_BATCH_MAX_IOV           512U
#define VBLK_BATCH_MAX_REQS          64U

typedef struct file_backend {
#if !defined(_WIN32)
    int fd;
#else
    FILE *f;
#endif
    uint64_t size_bytes;
    bool read_only;
    bool owns;
    bool force_fsync;
} file_backend_t;

typedef struct mem_backend {
    uint8_t *data;
    uint64_t size_bytes;
    bool read_only;
    bool owns;
} mem_backend_t;

typedef struct vdesc {
    uint64_t addr;
    uint32_t len;
    uint16_t flags;
} vdesc_t;

typedef struct vblk_vq {
    uint32_t queue_num;
    bool queue_ready;
    uint64_t queue_desc;
    uint64_t queue_avail;
    uint64_t queue_used;
    uint16_t last_avail_idx;
    uint16_t last_used_idx;
#if !defined(_WIN32)
    pthread_mutex_t mu;
#endif
} vblk_vq_t;

struct aerovm_virtio_block {
    aerovm_device_t dev;
    aerovm_machine_t *machine;
    aerovm_plic_t *plic;
    int irq;
    int slot_index;
    aerovm_block_backend_t *backend;
    bool detached;
    volatile int reg_lock;
    uint32_t status;
    uint32_t device_features_sel;
    uint64_t driver_features;
    uint32_t driver_features_sel;
    uint32_t queue_sel;
    uint16_t num_queues;
    uint8_t wce;
    uint8_t _cfg_pad;
    vblk_vq_t vqs[VBLK_MAX_QUEUES];
    uint32_t interrupt_status;
    uint32_t config_generation;
    uint64_t completed_requests;
    aerovm_virtio_block_irq_fn irq_fn;
    void *irq_user;
};

static inline void vblk_reg_lock(aerovm_virtio_block_t *d) {
    while (__atomic_exchange_n(&d->reg_lock, 1, __ATOMIC_ACQUIRE) != 0) {}
}
static inline void vblk_reg_unlock(aerovm_virtio_block_t *d) {
    __atomic_store_n(&d->reg_lock, 0, __ATOMIC_RELEASE);
}

#if !defined(_WIN32)
static bool file_read(void *user, uint64_t offset, void *dst, size_t len) {
    file_backend_t *fb = (file_backend_t *)user;
    uint8_t *out = (uint8_t *)dst;
    if (offset > fb->size_bytes || (uint64_t)len > fb->size_bytes - offset) return false;
    size_t done = 0U;
    while (done < len) {
        ssize_t got = pread(fb->fd, out + done, len - done, (off_t)(offset + done));
        if (got < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (got == 0) {
            memset(out + done, 0, len - done);
            break;
        }
        done += (size_t)got;
    }
    return true;
}

static bool file_write(void *user, uint64_t offset, const void *src, size_t len) {
    file_backend_t *fb = (file_backend_t *)user;
    const uint8_t *in = (const uint8_t *)src;
    if (fb->read_only || offset > fb->size_bytes || (uint64_t)len > fb->size_bytes - offset) return false;
    size_t done = 0U;
    while (done < len) {
        ssize_t put = pwrite(fb->fd, in + done, len - done, (off_t)(offset + done));
        if (put < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (put == 0) return false;
        done += (size_t)put;
    }
    return true;
}

static bool file_readv(void *user, uint64_t offset, const struct aerovm_iov_seg *segs,
                       size_t seg_count, size_t total_len) {
    file_backend_t *fb = (file_backend_t *)user;
    if (offset > fb->size_bytes || (uint64_t)total_len > fb->size_bytes - offset) return false;
    if (total_len == 0U || seg_count == 0U) return true;
    struct iovec local_iov[VBLK_BATCH_MAX_IOV];
    if (seg_count > VBLK_BATCH_MAX_IOV) return false;
    for (size_t i = 0U; i < seg_count; ++i) {
        local_iov[i].iov_base = segs[i].base;
        local_iov[i].iov_len = segs[i].len;
    }
    size_t cur_idx = 0U;
    size_t rem_bytes = total_len;
    uint64_t cur_off = offset;
    while (rem_bytes > 0U && cur_idx < seg_count) {
        ssize_t got = preadv(fb->fd, &local_iov[cur_idx], (int)(seg_count - cur_idx), (off_t)cur_off);
        if (got < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (got == 0) {
            for (size_t k = cur_idx; k < seg_count; ++k) {
                if (local_iov[k].iov_len > 0U) memset(local_iov[k].iov_base, 0, local_iov[k].iov_len);
            }
            break;
        }
        size_t adv = (size_t)got;
        cur_off += adv;
        rem_bytes -= adv;
        while (adv > 0U && cur_idx < seg_count) {
            if (adv >= local_iov[cur_idx].iov_len) {
                adv -= local_iov[cur_idx].iov_len;
                cur_idx++;
            } else {
                local_iov[cur_idx].iov_base = (uint8_t *)local_iov[cur_idx].iov_base + adv;
                local_iov[cur_idx].iov_len -= adv;
                adv = 0U;
            }
        }
    }
    return true;
}

static bool file_writev(void *user, uint64_t offset, const struct aerovm_iov_seg *segs,
                        size_t seg_count, size_t total_len) {
    file_backend_t *fb = (file_backend_t *)user;
    if (fb->read_only || offset > fb->size_bytes || (uint64_t)total_len > fb->size_bytes - offset) return false;
    if (total_len == 0U || seg_count == 0U) return true;
    struct iovec local_iov[VBLK_BATCH_MAX_IOV];
    if (seg_count > VBLK_BATCH_MAX_IOV) return false;
    for (size_t i = 0U; i < seg_count; ++i) {
        local_iov[i].iov_base = segs[i].base;
        local_iov[i].iov_len = segs[i].len;
    }
    size_t cur_idx = 0U;
    size_t rem_bytes = total_len;
    uint64_t cur_off = offset;
    while (rem_bytes > 0U && cur_idx < seg_count) {
        ssize_t put = pwritev(fb->fd, &local_iov[cur_idx], (int)(seg_count - cur_idx), (off_t)cur_off);
        if (put < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (put == 0) return false;
        size_t adv = (size_t)put;
        cur_off += adv;
        rem_bytes -= adv;
        while (adv > 0U && cur_idx < seg_count) {
            if (adv >= local_iov[cur_idx].iov_len) {
                adv -= local_iov[cur_idx].iov_len;
                cur_idx++;
            } else {
                local_iov[cur_idx].iov_base = (uint8_t *)local_iov[cur_idx].iov_base + adv;
                local_iov[cur_idx].iov_len -= adv;
                adv = 0U;
            }
        }
    }
    return true;
}

static bool file_flush(void *user) {
    file_backend_t *fb = (file_backend_t *)user;
    if (fb->read_only || fb->fd < 0) return true;
    if (fb->force_fsync) return fdatasync(fb->fd) == 0;
    return true; /* Raw fd pwrite/pwritev is already visible in OS kernel page cache */
}

static bool file_sync(void *user) {
    file_backend_t *fb = (file_backend_t *)user;
    if (fb->read_only || fb->fd < 0) return true;
    return fdatasync(fb->fd) == 0;
}

static void file_destroy(void *user) {
    file_backend_t *fb = (file_backend_t *)user;
    if (fb->fd >= 0) close(fb->fd);
    free(fb);
}
#else
static bool file_read(void *user, uint64_t offset, void *dst, size_t len) {
    file_backend_t *fb = (file_backend_t *)user;
    uint8_t *out = (uint8_t *)dst;
    if (offset > fb->size_bytes || (uint64_t)len > fb->size_bytes - offset) return false;
    if (len == 0) return true;
    if (fseek(fb->f, (long)offset, SEEK_SET) != 0) return false;
    size_t got = fread(out, 1, len, fb->f);
    if (got < len) memset(out + got, 0, len - got);
    return true;
}
static bool file_write(void *user, uint64_t offset, const void *src, size_t len) {
    file_backend_t *fb = (file_backend_t *)user;
    if (fb->read_only || offset > fb->size_bytes || (uint64_t)len > fb->size_bytes - offset) return false;
    if (len == 0) return true;
    if (fseek(fb->f, (long)offset, SEEK_SET) != 0) return false;
    return fwrite(src, 1, len, fb->f) == len;
}
static bool file_flush(void *user) {
    file_backend_t *fb = (file_backend_t *)user;
    return fb->read_only || fflush(fb->f) == 0;
}
static void file_destroy(void *user) {
    file_backend_t *fb = (file_backend_t *)user;
    if (fb->f != NULL) fclose(fb->f);
    free(fb);
}
#endif

static bool mem_read(void *user, uint64_t offset, void *dst, size_t len) {
    mem_backend_t *mb = (mem_backend_t *)user;
    if (offset > mb->size_bytes || (uint64_t)len > mb->size_bytes - offset) return false;
    if (len && mb->data) memcpy(dst, mb->data + offset, len);
    return true;
}
static bool mem_write(void *user, uint64_t offset, const void *src, size_t len) {
    mem_backend_t *mb = (mem_backend_t *)user;
    if (mb->read_only || offset > mb->size_bytes || (uint64_t)len > mb->size_bytes - offset) return false;
    if (len && mb->data) memcpy(mb->data + offset, src, len);
    return true;
}
static bool mem_readv(void *user, uint64_t offset, const struct aerovm_iov_seg *segs,
                      size_t seg_count, size_t total_len) {
    mem_backend_t *mb = (mem_backend_t *)user;
    if (offset > mb->size_bytes || (uint64_t)total_len > mb->size_bytes - offset) return false;
    uint64_t cur = offset;
    for (size_t i = 0U; i < seg_count; ++i) {
        if (segs[i].len && mb->data) memcpy(segs[i].base, mb->data + cur, segs[i].len);
        cur += segs[i].len;
    }
    return true;
}
static bool mem_writev(void *user, uint64_t offset, const struct aerovm_iov_seg *segs,
                       size_t seg_count, size_t total_len) {
    mem_backend_t *mb = (mem_backend_t *)user;
    if (mb->read_only || offset > mb->size_bytes || (uint64_t)total_len > mb->size_bytes - offset) return false;
    uint64_t cur = offset;
    for (size_t i = 0U; i < seg_count; ++i) {
        if (segs[i].len && mb->data) memcpy(mb->data + cur, segs[i].base, segs[i].len);
        cur += segs[i].len;
    }
    return true;
}
static bool mem_flush(void *user) { (void)user; return true; }
static void mem_destroy(void *user) {
    mem_backend_t *mb = (mem_backend_t *)user;
    if (mb->owns) free(mb->data);
    free(mb);
}

aerovm_block_backend_t *aerovm_block_backend_file_create(const char *path, bool read_only, int64_t fixed_size) {
    if (path == NULL) return NULL;
    file_backend_t *fb = (file_backend_t *)calloc(1, sizeof(*fb));
    if (fb == NULL) return NULL;
#if !defined(_WIN32)
    int flags = read_only ? O_RDONLY : O_RDWR;
#ifdef O_CLOEXEC
    flags |= O_CLOEXEC;
#endif
    fb->fd = open(path, flags, 0666);
    if (fb->fd < 0 && !read_only) {
        fb->fd = open(path, flags | O_CREAT, 0666);
    }
    if (fb->fd < 0) { free(fb); return NULL; }
    struct stat st;
    if (fstat(fb->fd, &st) != 0) { close(fb->fd); free(fb); return NULL; }
    fb->size_bytes = st.st_size > 0 ? (uint64_t)st.st_size : 0ULL;
    if (fixed_size >= 0 && (uint64_t)fixed_size > fb->size_bytes && !read_only) {
        if (ftruncate(fb->fd, (off_t)fixed_size) == 0) {
            fb->size_bytes = (uint64_t)fixed_size;
        }
    }
#ifdef POSIX_FADV_RANDOM
    (void)posix_fadvise(fb->fd, 0, 0, POSIX_FADV_NORMAL);
#endif
    const char *fsync_env = getenv("AEROVM_BLK_FSYNC");
    fb->force_fsync = (fsync_env != NULL && fsync_env[0] == '1');
#else
    fb->f = fopen(path, read_only ? "rb" : "r+b");
    if (fb->f == NULL && !read_only) fb->f = fopen(path, "w+b");
    if (fb->f == NULL) { free(fb); return NULL; }
    fseek(fb->f, 0, SEEK_END);
    long end = ftell(fb->f);
    fb->size_bytes = end > 0 ? (uint64_t)end : 0ULL;
    if (fixed_size >= 0 && (uint64_t)fixed_size > fb->size_bytes && !read_only) {
        fseek(fb->f, (long)fixed_size - 1, SEEK_SET);
        fputc(0, fb->f);
        fb->size_bytes = (uint64_t)fixed_size;
    }
#endif
    fb->read_only = read_only;
    fb->owns = true;
    aerovm_block_backend_t *b = (aerovm_block_backend_t *)calloc(1, sizeof(*b));
    if (b == NULL) { file_destroy(fb); return NULL; }
    b->user = fb;
    b->size_bytes = fb->size_bytes;
    b->read_only = read_only;
    b->read = file_read;
    b->write = file_write;
    b->flush = file_flush;
    b->destroy = file_destroy;
#if !defined(_WIN32)
    b->readv = file_readv;
    b->writev = file_writev;
    b->sync = file_sync;
#endif
    return b;
}

aerovm_block_backend_t *aerovm_block_backend_memory_create(void *data, size_t len, bool read_only, bool take_ownership) {
    mem_backend_t *mb = (mem_backend_t *)calloc(1, sizeof(*mb));
    if (mb == NULL) return NULL;
    mb->data = (uint8_t *)data;
    mb->size_bytes = (uint64_t)len;
    mb->read_only = read_only;
    mb->owns = take_ownership;
    aerovm_block_backend_t *b = (aerovm_block_backend_t *)calloc(1, sizeof(*b));
    if (b == NULL) { if (take_ownership) free(data); free(mb); return NULL; }
    b->user = mb;
    b->size_bytes = (uint64_t)len;
    b->read_only = read_only;
    b->read = mem_read;
    b->write = mem_write;
    b->flush = mem_flush;
    b->destroy = mem_destroy;
    b->readv = mem_readv;
    b->writev = mem_writev;
    b->sync = mem_flush;
    return b;
}

uint64_t aerovm_block_backend_size(const aerovm_block_backend_t *backend) {
    return backend != NULL ? backend->size_bytes : 0ULL;
}
bool aerovm_block_backend_is_read_only(const aerovm_block_backend_t *backend) {
    return backend == NULL || backend->read_only;
}
bool aerovm_block_backend_read(aerovm_block_backend_t *backend, uint64_t offset, void *dst, size_t len) {
    if (backend == NULL || backend->read == NULL) return false;
    return backend->read(backend->user, offset, dst, len);
}
bool aerovm_block_backend_write(aerovm_block_backend_t *backend, uint64_t offset, const void *src, size_t len) {
    if (backend == NULL || backend->write == NULL || backend->read_only) return false;
    return backend->write(backend->user, offset, src, len);
}
bool aerovm_block_backend_flush(aerovm_block_backend_t *backend) {
    if (backend == NULL || backend->flush == NULL) return false;
    return backend->flush(backend->user);
}
void aerovm_block_backend_destroy(aerovm_block_backend_t *backend) {
    if (backend == NULL) return;
    if (backend->destroy) backend->destroy(backend->user);
    free(backend);
}

static uint64_t vblk_get_device_features(aerovm_virtio_block_t *d) {
    uint64_t f = VBLK_F_VERSION_1 | VBLK_F_BLK_SIZE | VBLK_F_FLUSH |
                 VBLK_F_SIZE_MAX | VBLK_F_SEG_MAX | VBLK_F_CONFIG_WCE | VBLK_F_INDIRECT_DESC;
    if (d->num_queues > 1U) f |= VBLK_F_MQ;
    if (d->backend != NULL && d->backend->read_only) f |= VBLK_F_RO;
    return f;
}

static void vblk_update_irq(aerovm_virtio_block_t *d) {
    bool high = (__atomic_load_n(&d->interrupt_status, __ATOMIC_ACQUIRE) != 0U);
    if (d->irq_fn != NULL) d->irq_fn(d->irq_user, high);
    else if (d->plic != NULL) aerovm_plic_set_irq_level(d->plic, d->irq, high);
}

static uint8_t vblk_read_config_byte(aerovm_virtio_block_t *d, int off) {
    uint64_t sectors = (!d->detached && d->backend != NULL) ? d->backend->size_bytes / VBLK_SECTOR_SIZE : 0ULL;
    if (off >= 0 && off < 8) return (uint8_t)(sectors >> (off * 8));
    if (off >= 8 && off < 12) return (uint8_t)(VBLK_CONFIG_SIZE_MAX >> ((off - 8) * 8));
    if (off >= 12 && off < 16) return (uint8_t)((VBLK_QUEUE_NUM_MAX - 2U) >> ((off - 12) * 8));
    if (off >= 20 && off < 24) return (uint8_t)(VBLK_SECTOR_SIZE >> ((off - 20) * 8));
    if (off == 32) return d->wce;
    if (off == 34) return (uint8_t)(d->num_queues & 0xFFU);
    if (off == 35) return (uint8_t)((d->num_queues >> 8) & 0xFFU);
    return 0;
}

static void vblk_write_config_byte(aerovm_virtio_block_t *d, int off, uint8_t val) {
    if (off == 32) {
        d->wce = (val != 0U) ? 1U : 0U;
    }
}

static uint32_t vblk_read32_internal(aerovm_virtio_block_t *d, uint64_t off) {
    if (off >= VBLK_REG_CONFIG_BASE) {
        int base = (int)(off - VBLK_REG_CONFIG_BASE);
        return (uint32_t)vblk_read_config_byte(d, base) |
               ((uint32_t)vblk_read_config_byte(d, base + 1) << 8) |
               ((uint32_t)vblk_read_config_byte(d, base + 2) << 16) |
               ((uint32_t)vblk_read_config_byte(d, base + 3) << 24);
    }
    if (off == VBLK_REG_MAGIC_VALUE) return VBLK_MAGIC_VALUE;
    if (off == VBLK_REG_VERSION) return VBLK_VERSION_MODERN;
    if (off == VBLK_REG_DEVICE_ID) return (d->backend != NULL || d->detached) ? VBLK_DEVICE_ID_BLOCK : 0U;
    if (off == VBLK_REG_VENDOR_ID) return VBLK_VENDOR_ID_QEMU;
    if (off == VBLK_REG_DEVICE_FEATURES) {
        uint64_t f = vblk_get_device_features(d);
        return d->device_features_sel == 0 ? (uint32_t)f : (d->device_features_sel == 1 ? (uint32_t)(f >> 32) : 0U);
    }
    uint32_t qsel = d->queue_sel;
    bool q_ok = (qsel < (uint32_t)d->num_queues);
    if (off == VBLK_REG_QUEUE_NUM_MAX) return q_ok ? VBLK_QUEUE_NUM_MAX : 0U;
    if (off == VBLK_REG_QUEUE_READY) return (q_ok && d->vqs[qsel].queue_ready) ? 1U : 0U;
    if (off == VBLK_REG_INTERRUPT_STATUS) return __atomic_load_n(&d->interrupt_status, __ATOMIC_ACQUIRE);
    if (off == VBLK_REG_STATUS) return d->status;
    if (off == VBLK_REG_QUEUE_DESC_LOW) return q_ok ? (uint32_t)d->vqs[qsel].queue_desc : 0U;
    if (off == VBLK_REG_QUEUE_DESC_HIGH) return q_ok ? (uint32_t)(d->vqs[qsel].queue_desc >> 32) : 0U;
    if (off == VBLK_REG_QUEUE_DRIVER_LOW) return q_ok ? (uint32_t)d->vqs[qsel].queue_avail : 0U;
    if (off == VBLK_REG_QUEUE_DRIVER_HIGH) return q_ok ? (uint32_t)(d->vqs[qsel].queue_avail >> 32) : 0U;
    if (off == VBLK_REG_QUEUE_DEVICE_LOW) return q_ok ? (uint32_t)d->vqs[qsel].queue_used : 0U;
    if (off == VBLK_REG_QUEUE_DEVICE_HIGH) return q_ok ? (uint32_t)(d->vqs[qsel].queue_used >> 32) : 0U;
    if (off == VBLK_REG_DEVICE_FEATURES_SEL) return d->device_features_sel;
    if (off == VBLK_REG_DRIVER_FEATURES_SEL) return d->driver_features_sel;
    if (off == VBLK_REG_DRIVER_FEATURES) return d->driver_features_sel == 0 ? (uint32_t)d->driver_features : (uint32_t)(d->driver_features >> 32);
    if (off == VBLK_REG_QUEUE_SEL) return d->queue_sel;
    if (off == VBLK_REG_QUEUE_NUM) return q_ok ? d->vqs[qsel].queue_num : 0U;
    if (off == VBLK_REG_CONFIG_GENERATION) return d->config_generation;
    return 0U;
}

static uint16_t rd16_le(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t rd32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64_le(const uint8_t *p) {
    return (uint64_t)rd32_le(p) | ((uint64_t)rd32_le(p + 4) << 32);
}
static void wr16_le(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static bool vram_read(aerovm_virtio_block_t *d, uint64_t addr, void *dst, size_t len) {
    return aerovm_ram_read(d->machine, addr, dst, len);
}
static bool vram_write(aerovm_virtio_block_t *d, uint64_t addr, const void *src, size_t len) {
    return aerovm_ram_write(d->machine, addr, src, len);
}

typedef struct vblk_batch_req {
    uint16_t head_idx;
    uint64_t status_addr;
    uint32_t data_bytes;
} vblk_batch_req_t;

typedef struct vblk_multi_req_buf {
    bool active;
    uint32_t req_type; /* VBLK_T_IN or VBLK_T_OUT */
    uint64_t start_off;
    size_t total_bytes;
    size_t iov_cnt;
    size_t req_cnt;
    struct aerovm_iov_seg iovs[VBLK_BATCH_MAX_IOV];
    vblk_batch_req_t reqs[VBLK_BATCH_MAX_REQS];
} vblk_multi_req_buf_t;

static void vblk_complete_one(aerovm_virtio_block_t *d, vblk_vq_t *vq,
                              uint16_t head_idx, uint64_t status_addr,
                              uint8_t status_byte, uint32_t written_payload) {
    (void)vram_write(d, status_addr, &status_byte, 1U);
    uint32_t used_slot = vq->last_used_idx % vq->queue_num;
    uint64_t used_elem = vq->queue_used + 4ULL + (uint64_t)used_slot * 8ULL;
    uint8_t used_buf[8];
    wr32_le(used_buf, head_idx);
    wr32_le(used_buf + 4, written_payload + 1U);
    (void)vram_write(d, used_elem, used_buf, 8U);
    vq->last_used_idx = (uint16_t)(vq->last_used_idx + 1U);
}

static void vblk_flush_batch(aerovm_virtio_block_t *d, vblk_vq_t *vq, vblk_multi_req_buf_t *mrb) {
    if (!mrb->active || mrb->req_cnt == 0U) {
        mrb->active = false;
        mrb->iov_cnt = 0U;
        mrb->req_cnt = 0U;
        mrb->total_bytes = 0U;
        return;
    }
    bool ok = false;
    if (!d->detached && d->backend != NULL) {
        if (mrb->req_type == VBLK_T_IN) {
            if (d->backend->readv != NULL) {
                ok = d->backend->readv(d->backend->user, mrb->start_off, mrb->iovs, mrb->iov_cnt, mrb->total_bytes);
            } else if (d->backend->read != NULL) {
                ok = true;
                uint64_t cur = mrb->start_off;
                for (size_t i = 0U; i < mrb->iov_cnt; ++i) {
                    if (!d->backend->read(d->backend->user, cur, mrb->iovs[i].base, mrb->iovs[i].len)) {
                        ok = false;
                        break;
                    }
                    cur += mrb->iovs[i].len;
                }
            }
        } else if (mrb->req_type == VBLK_T_OUT) {
            if (d->backend->writev != NULL) {
                ok = d->backend->writev(d->backend->user, mrb->start_off, mrb->iovs, mrb->iov_cnt, mrb->total_bytes);
            } else if (d->backend->write != NULL) {
                ok = true;
                uint64_t cur = mrb->start_off;
                for (size_t i = 0U; i < mrb->iov_cnt; ++i) {
                    if (!d->backend->write(d->backend->user, cur, mrb->iovs[i].base, mrb->iovs[i].len)) {
                        ok = false;
                        break;
                    }
                    cur += mrb->iovs[i].len;
                }
            }
            if (ok && d->wce == 0U && d->backend->sync != NULL) {
                (void)d->backend->sync(d->backend->user);
            }
        }
    }
    uint8_t st_byte = ok ? VBLK_S_OK : VBLK_S_IOERR;
    for (size_t r = 0U; r < mrb->req_cnt; ++r) {
        uint32_t payload = (ok && mrb->req_type == VBLK_T_IN) ? mrb->reqs[r].data_bytes : 0U;
        vblk_complete_one(d, vq, mrb->reqs[r].head_idx, mrb->reqs[r].status_addr, st_byte, payload);
    }
    __atomic_add_fetch(&d->completed_requests, mrb->req_cnt, __ATOMIC_RELAXED);
    mrb->active = false;
    mrb->iov_cnt = 0U;
    mrb->req_cnt = 0U;
    mrb->total_bytes = 0U;
}

static size_t vblk_collect_chain(aerovm_virtio_block_t *d, const vblk_vq_t *vq,
                                 uint32_t head_idx, vdesc_t *chain, size_t max_chain) {
    size_t chain_n = 0U;
    uint32_t cur = head_idx;
    uint32_t limit = vq->queue_num < (uint32_t)max_chain ? vq->queue_num : (uint32_t)max_chain;
    for (uint32_t step = 0U; step < limit && chain_n < max_chain; ++step) {
        if (cur >= vq->queue_num) break;
        uint64_t desc_addr = vq->queue_desc + (uint64_t)cur * 16ULL;
        uint8_t db[16];
        if (!vram_read(d, desc_addr, db, 16U)) return 0U;
        uint64_t d_addr = rd64_le(db);
        uint32_t d_len = rd32_le(db + 8);
        uint16_t d_flags = rd16_le(db + 12);
        uint16_t d_next = rd16_le(db + 14);
        if ((d_flags & VBLK_DESC_F_INDIRECT) != 0U) {
            if (d_len < 16U || (d_len & 15U) != 0U || d_len > 16384U) return 0U;
            uint32_t icount = d_len >> 4;
            uint8_t ibuf[4096];
            uint8_t *itab = (d_len <= sizeof(ibuf)) ? ibuf : (uint8_t *)malloc(d_len);
            if (itab == NULL) return 0U;
            if (!vram_read(d, d_addr, itab, d_len)) {
                if (itab != ibuf) free(itab);
                return 0U;
            }
            uint32_t icur = 0U;
            for (uint32_t istep = 0U; istep < icount && chain_n < max_chain; ++istep) {
                if (icur >= icount) {
                    if (itab != ibuf) free(itab);
                    return 0U;
                }
                const uint8_t *idb = itab + (size_t)icur * 16U;
                uint16_t iflags = rd16_le(idb + 12);
                if ((iflags & VBLK_DESC_F_INDIRECT) != 0U) {
                    if (itab != ibuf) free(itab);
                    return 0U;
                }
                chain[chain_n].addr = rd64_le(idb);
                chain[chain_n].len = rd32_le(idb + 8);
                chain[chain_n].flags = iflags;
                icur = rd16_le(idb + 14);
                chain_n++;
                if ((iflags & VBLK_DESC_F_NEXT) == 0U) break;
            }
            if (itab != ibuf) free(itab);
        } else {
            chain[chain_n].addr = d_addr;
            chain[chain_n].len = d_len;
            chain[chain_n].flags = d_flags;
            chain_n++;
        }
        if ((d_flags & VBLK_DESC_F_NEXT) == 0U) break;
        cur = d_next;
    }
    return chain_n;
}

static void vblk_process_queue(aerovm_virtio_block_t *d, uint32_t qidx) {
    if (qidx >= (uint32_t)d->num_queues) return;
    vblk_vq_t *vq = &d->vqs[qidx];
#if !defined(_WIN32)
    pthread_mutex_lock(&vq->mu);
#endif
    if (!vq->queue_ready || vq->queue_num == 0U) {
#if !defined(_WIN32)
        pthread_mutex_unlock(&vq->mu);
#endif
        return;
    }
    bool processed_any = false;
    vblk_multi_req_buf_t mrb;
    memset(&mrb, 0, sizeof(mrb));

    for (;;) {
        uint8_t b2[2];
        if (!vram_read(d, vq->queue_avail + 2ULL, b2, 2U)) break;
        uint16_t avail_idx = rd16_le(b2);
        if (vq->last_avail_idx == avail_idx) break;

        uint32_t max_iterations = vq->queue_num;
        uint32_t processed = 0U;
        while (vq->last_avail_idx != avail_idx && processed < max_iterations) {
            uint32_t ring_slot = vq->last_avail_idx % vq->queue_num;
            uint8_t hb[2];
            if (!vram_read(d, vq->queue_avail + 4ULL + (uint64_t)ring_slot * 2ULL, hb, 2U)) break;
            uint16_t head_idx = rd16_le(hb);
            vq->last_avail_idx = (uint16_t)(vq->last_avail_idx + 1U);
            processed++;
            processed_any = true;

            vdesc_t chain[1024];
            size_t chain_n = vblk_collect_chain(d, vq, head_idx, chain, 1024U);
            if (chain_n < 2U) {
                vblk_flush_batch(d, vq, &mrb);
                uint32_t used_slot = vq->last_used_idx % vq->queue_num;
                uint8_t used_buf[8];
                wr32_le(used_buf, head_idx);
                wr32_le(used_buf + 4, 0U);
                (void)vram_write(d, vq->queue_used + 4ULL + (uint64_t)used_slot * 8ULL, used_buf, 8U);
                vq->last_used_idx = (uint16_t)(vq->last_used_idx + 1U);
                __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
                continue;
            }
            vdesc_t header = chain[0];
            vdesc_t st = chain[chain_n - 1U];
            if (header.len < 16U || st.len < 1U) {
                vblk_flush_batch(d, vq, &mrb);
                if (st.len >= 1U) {
                    vblk_complete_one(d, vq, head_idx, st.addr, VBLK_S_IOERR, 0U);
                } else {
                    uint32_t used_slot = vq->last_used_idx % vq->queue_num;
                    uint8_t used_buf[8];
                    wr32_le(used_buf, head_idx);
                    wr32_le(used_buf + 4, 0U);
                    (void)vram_write(d, vq->queue_used + 4ULL + (uint64_t)used_slot * 8ULL, used_buf, 8U);
                    vq->last_used_idx = (uint16_t)(vq->last_used_idx + 1U);
                }
                __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
                continue;
            }
            uint8_t hdr[16];
            if (!vram_read(d, header.addr, hdr, 16U)) {
                vblk_flush_batch(d, vq, &mrb);
                vblk_complete_one(d, vq, head_idx, st.addr, VBLK_S_IOERR, 0U);
                __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
                continue;
            }
            uint32_t req_type = rd32_le(hdr);
            uint64_t sector = rd64_le(hdr + 8);
            if (d->detached || d->backend == NULL) {
                vblk_flush_batch(d, vq, &mrb);
                vblk_complete_one(d, vq, head_idx, st.addr, VBLK_S_IOERR, 0U);
                __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
                continue;
            }
            uint64_t backend_size = d->backend->size_bytes;

            if (req_type == VBLK_T_IN || req_type == VBLK_T_OUT) {
                bool write_to_ram = (req_type == VBLK_T_IN);
                if (req_type == VBLK_T_OUT && d->backend->read_only) {
                    vblk_flush_batch(d, vq, &mrb);
                    vblk_complete_one(d, vq, head_idx, st.addr, VBLK_S_UNSUPP, 0U);
                    __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
                    continue;
                }
                if (sector > backend_size / VBLK_SECTOR_SIZE) {
                    vblk_flush_batch(d, vq, &mrb);
                    vblk_complete_one(d, vq, head_idx, st.addr, VBLK_S_IOERR, 0U);
                    __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
                    continue;
                }
                uint64_t disk_off = sector * VBLK_SECTOR_SIZE;
                struct aerovm_iov_seg req_iov[VBLK_BATCH_MAX_IOV];
                size_t req_niov = 0U;
                size_t req_bytes = 0U;
                bool map_ok = true;
                for (size_t i = 1U; i + 1U < chain_n; ++i) {
                    vdesc_t seg = chain[i];
                    if (seg.len == 0U) continue;
                    if (seg.len > VBLK_MAX_SEG_SIZE ||
                        (uint64_t)seg.len > backend_size - (disk_off + req_bytes) ||
                        req_bytes + seg.len > (size_t)INT32_MAX - 1U) {
                        map_ok = false;
                        break;
                    }
                    size_t added = aerovm_ram_map_iov_internal(
                        d->machine, seg.addr, seg.len, write_to_ram,
                        &req_iov[req_niov], VBLK_BATCH_MAX_IOV - req_niov);
                    if (added == 0U) {
                        map_ok = false;
                        break;
                    }
                    req_niov += added;
                    req_bytes += seg.len;
                }
                if (!map_ok) {
                    vblk_flush_batch(d, vq, &mrb);
                    /* Fallback or IOERR */
                    vblk_complete_one(d, vq, head_idx, st.addr, VBLK_S_IOERR, 0U);
                    __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
                    continue;
                }
                if (req_bytes == 0U) {
                    vblk_flush_batch(d, vq, &mrb);
                    vblk_complete_one(d, vq, head_idx, st.addr, VBLK_S_OK, 0U);
                    __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
                    continue;
                }
                /* QEMU MultiReqBuffer: merge contiguous same-direction requests into 1 preadv/pwritev! */
                if (mrb.active &&
                    (mrb.req_type != req_type ||
                     mrb.start_off + mrb.total_bytes != disk_off ||
                     mrb.iov_cnt + req_niov > VBLK_BATCH_MAX_IOV ||
                     mrb.req_cnt >= VBLK_BATCH_MAX_REQS)) {
                    vblk_flush_batch(d, vq, &mrb);
                }
                if (!mrb.active) {
                    mrb.active = true;
                    mrb.req_type = req_type;
                    mrb.start_off = disk_off;
                    mrb.total_bytes = 0U;
                    mrb.iov_cnt = 0U;
                    mrb.req_cnt = 0U;
                }
                for (size_t k = 0U; k < req_niov; ++k) {
                    if (mrb.iov_cnt > 0U &&
                        (uint8_t *)mrb.iovs[mrb.iov_cnt - 1U].base + mrb.iovs[mrb.iov_cnt - 1U].len ==
                            (uint8_t *)req_iov[k].base) {
                        mrb.iovs[mrb.iov_cnt - 1U].len += req_iov[k].len;
                    } else {
                        mrb.iovs[mrb.iov_cnt++] = req_iov[k];
                    }
                }
                mrb.reqs[mrb.req_cnt].head_idx = head_idx;
                mrb.reqs[mrb.req_cnt].status_addr = st.addr;
                mrb.reqs[mrb.req_cnt].data_bytes = (uint32_t)req_bytes;
                mrb.req_cnt++;
                mrb.total_bytes += req_bytes;
            } else {
                vblk_flush_batch(d, vq, &mrb);
                uint8_t req_status = VBLK_S_OK;
                uint32_t written_bytes = 0U;
                if (req_type == VBLK_T_FLUSH) {
                    bool ok = true;
                    if (d->backend->flush != NULL) ok = d->backend->flush(d->backend->user);
                    if (ok && d->wce == 0U && d->backend->sync != NULL) ok = d->backend->sync(d->backend->user);
                    if (!ok) req_status = VBLK_S_IOERR;
                } else if (req_type == VBLK_T_GET_ID) {
                    uint8_t id[VBLK_ID_BYTES];
                    memset(id, 0, sizeof(id));
                    char tmp[32];
                    snprintf(tmp, sizeof(tmp), "aerovm-vblk%d", d->slot_index);
                    size_t l = strlen(tmp);
                    if (l > sizeof(id)) l = sizeof(id);
                    memcpy(id, tmp, l);
                    size_t pos = 0U;
                    for (size_t i = 1U; i + 1U < chain_n && pos < VBLK_ID_BYTES; ++i) {
                        vdesc_t seg = chain[i];
                        if (seg.len == 0U) continue;
                        size_t copy = seg.len < VBLK_ID_BYTES - pos ? seg.len : VBLK_ID_BYTES - pos;
                        if (!vram_write(d, seg.addr, id + pos, copy)) { req_status = VBLK_S_IOERR; break; }
                        pos += copy;
                        written_bytes += (uint32_t)copy;
                    }
                } else {
                    req_status = VBLK_S_UNSUPP;
                }
                vblk_complete_one(d, vq, head_idx, st.addr, req_status, written_bytes);
                __atomic_add_fetch(&d->completed_requests, 1ULL, __ATOMIC_RELAXED);
            }
        }
        vblk_flush_batch(d, vq, &mrb);
        if (processed_any) {
            __atomic_thread_fence(__ATOMIC_RELEASE);
            uint8_t idx_buf[2];
            wr16_le(idx_buf, vq->last_used_idx);
            (void)vram_write(d, vq->queue_used + 2ULL, idx_buf, 2U);
        }
        if (processed < max_iterations) break;
    }

#if !defined(_WIN32)
    pthread_mutex_unlock(&vq->mu);
#endif
    if (processed_any) {
        __atomic_fetch_or(&d->interrupt_status, 1U, __ATOMIC_SEQ_CST);
        vblk_update_irq(d);
    }
}

static uint64_t vblk_dev_read(void *ctx, uint64_t off, uint32_t width) {
    aerovm_virtio_block_t *d = (aerovm_virtio_block_t *)ctx;
    if (off == VBLK_REG_INTERRUPT_STATUS && width == 4U) {
        return __atomic_load_n(&d->interrupt_status, __ATOMIC_ACQUIRE);
    }
    vblk_reg_lock(d);
    uint64_t res = 0ULL;
    if (width == 1U) {
        if (off >= VBLK_REG_CONFIG_BASE) res = vblk_read_config_byte(d, (int)(off - VBLK_REG_CONFIG_BASE));
        else {
            uint32_t w = vblk_read32_internal(d, off & ~3ULL);
            res = (w >> ((off & 3ULL) * 8ULL)) & 0xFFULL;
        }
    } else if (width == 2U) {
        if (off >= VBLK_REG_CONFIG_BASE) {
            int base = (int)(off - VBLK_REG_CONFIG_BASE);
            res = (uint32_t)vblk_read_config_byte(d, base) |
                  ((uint32_t)vblk_read_config_byte(d, base + 1) << 8);
        } else {
            uint32_t w = vblk_read32_internal(d, off & ~3ULL);
            res = (w >> ((off & 2ULL) * 8ULL)) & 0xFFFFULL;
        }
    } else if (width == 4U) {
        res = vblk_read32_internal(d, off);
    } else if (width == 8U) {
        uint64_t lo = vblk_read32_internal(d, off) & 0xFFFFFFFFULL;
        uint64_t hi = vblk_read32_internal(d, off + 4ULL) & 0xFFFFFFFFULL;
        res = lo | (hi << 32);
    }
    vblk_reg_unlock(d);
    return res;
}

static void vblk_reset_queues_unlocked(aerovm_virtio_block_t *d) {
    for (uint32_t q = 0U; q < VBLK_MAX_QUEUES; ++q) {
        d->vqs[q].queue_num = 0U;
        d->vqs[q].queue_ready = false;
        d->vqs[q].queue_desc = 0ULL;
        d->vqs[q].queue_avail = 0ULL;
        d->vqs[q].queue_used = 0ULL;
        d->vqs[q].last_avail_idx = 0U;
        d->vqs[q].last_used_idx = 0U;
    }
}

static void vblk_dev_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_virtio_block_t *d = (aerovm_virtio_block_t *)ctx;
    /* Fast lock-free VirtQueue Notify & Interrupt ACK! */
    if (off == VBLK_REG_QUEUE_NOTIFY && width == 4U) {
        uint32_t qidx = (uint32_t)value;
        if (qidx < (uint32_t)d->num_queues) {
            vblk_process_queue(d, qidx);
        }
        return;
    }
    if (off == VBLK_REG_INTERRUPT_ACK && width == 4U) {
        __atomic_fetch_and(&d->interrupt_status, ~(uint32_t)value, __ATOMIC_SEQ_CST);
        vblk_update_irq(d);
        return;
    }
    if (off >= VBLK_REG_CONFIG_BASE) {
        vblk_reg_lock(d);
        int base = (int)(off - VBLK_REG_CONFIG_BASE);
        for (uint32_t b = 0U; b < width && b < 8U; ++b) {
            vblk_write_config_byte(d, base + (int)b, (uint8_t)((value >> (b * 8U)) & 0xFFULL));
        }
        vblk_reg_unlock(d);
        return;
    }
    if (width == 1U || width == 2U) return;
    if (width == 8U) {
        vblk_dev_write(ctx, off, 4U, value & 0xFFFFFFFFULL);
        vblk_dev_write(ctx, off + 4ULL, 4U, value >> 32);
        return;
    }
    if (width != 4U) return;

    uint32_t v = (uint32_t)value;
    bool need_irq_sync = false;
    vblk_reg_lock(d);
    uint32_t qsel = d->queue_sel;
    bool q_ok = (qsel < (uint32_t)d->num_queues);
    if (off == VBLK_REG_DEVICE_FEATURES_SEL) d->device_features_sel = v;
    else if (off == VBLK_REG_DRIVER_FEATURES) {
        if (d->driver_features_sel == 0) d->driver_features = (d->driver_features & 0xFFFFFFFF00000000ULL) | v;
        else if (d->driver_features_sel == 1) d->driver_features = (d->driver_features & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
    } else if (off == VBLK_REG_DRIVER_FEATURES_SEL) d->driver_features_sel = v;
    else if (off == VBLK_REG_QUEUE_SEL) d->queue_sel = v;
    else if (off == VBLK_REG_QUEUE_NUM) {
        if (q_ok && (v & 0xFFFFU) <= VBLK_QUEUE_NUM_MAX) d->vqs[qsel].queue_num = v & 0xFFFFU;
    } else if (off == VBLK_REG_QUEUE_READY) {
        if (q_ok) {
            d->vqs[qsel].queue_ready = (v & 1U) != 0U;
            if (!d->vqs[qsel].queue_ready) {
                d->vqs[qsel].last_avail_idx = 0U;
                d->vqs[qsel].last_used_idx = 0U;
            }
        }
    } else if (off == VBLK_REG_STATUS) {
        if (v == 0U) {
            d->status = 0U;
            d->device_features_sel = 0U;
            d->driver_features = 0ULL;
            d->driver_features_sel = 0U;
            d->queue_sel = 0U;
            d->wce = 1U;
            vblk_reset_queues_unlocked(d);
            __atomic_store_n(&d->interrupt_status, 0U, __ATOMIC_SEQ_CST);
            need_irq_sync = true;
        } else {
            d->status = v & 0xFFU;
        }
    } else if (off == VBLK_REG_QUEUE_DESC_LOW) {
        if (q_ok) d->vqs[qsel].queue_desc = (d->vqs[qsel].queue_desc & 0xFFFFFFFF00000000ULL) | v;
    } else if (off == VBLK_REG_QUEUE_DESC_HIGH) {
        if (q_ok) d->vqs[qsel].queue_desc = (d->vqs[qsel].queue_desc & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
    } else if (off == VBLK_REG_QUEUE_DRIVER_LOW) {
        if (q_ok) d->vqs[qsel].queue_avail = (d->vqs[qsel].queue_avail & 0xFFFFFFFF00000000ULL) | v;
    } else if (off == VBLK_REG_QUEUE_DRIVER_HIGH) {
        if (q_ok) d->vqs[qsel].queue_avail = (d->vqs[qsel].queue_avail & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
    } else if (off == VBLK_REG_QUEUE_DEVICE_LOW) {
        if (q_ok) d->vqs[qsel].queue_used = (d->vqs[qsel].queue_used & 0xFFFFFFFF00000000ULL) | v;
    } else if (off == VBLK_REG_QUEUE_DEVICE_HIGH) {
        if (q_ok) d->vqs[qsel].queue_used = (d->vqs[qsel].queue_used & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
    }
    vblk_reg_unlock(d);
    if (need_irq_sync) vblk_update_irq(d);
}

static void vblk_dev_reset(void *ctx) {
    aerovm_virtio_block_t *d = (aerovm_virtio_block_t *)ctx;
    vblk_reg_lock(d);
    d->status = 0U;
    d->device_features_sel = 0U;
    d->driver_features = 0ULL;
    d->driver_features_sel = 0U;
    d->queue_sel = 0U;
    d->wce = 1U;
    vblk_reset_queues_unlocked(d);
    __atomic_store_n(&d->interrupt_status, 0U, __ATOMIC_SEQ_CST);
    vblk_reg_unlock(d);
    vblk_update_irq(d);
}

static const aerovm_device_ops_t k_vblk_ops = {
    .read = vblk_dev_read, .write = vblk_dev_write, .reset = vblk_dev_reset, .tick = NULL
};

static bool vblk_snap_save(void *user, uint8_t **out, size_t *out_len) {
    aerovm_virtio_block_t *d = (aerovm_virtio_block_t *)user;
    if (d == NULL) return false;
    snapw_t w;
    memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x56424B32U); /* "VBK2" (backward-compatible loader accepts VBK1 & VBK2) */
    snapw_u32(&w, (uint32_t)d->slot_index);
    snapw_u8(&w, d->detached ? 1U : 0U);
    snapw_u32(&w, d->status);
    snapw_u32(&w, d->device_features_sel);
    snapw_u64(&w, d->driver_features);
    snapw_u32(&w, d->driver_features_sel);
    snapw_u32(&w, d->queue_sel);
    snapw_u32(&w, d->num_queues);
    snapw_u8(&w, d->wce);
    for (uint32_t q = 0U; q < (uint32_t)d->num_queues; ++q) {
        snapw_u32(&w, d->vqs[q].queue_num);
        snapw_u8(&w, d->vqs[q].queue_ready ? 1U : 0U);
        snapw_u64(&w, d->vqs[q].queue_desc);
        snapw_u64(&w, d->vqs[q].queue_avail);
        snapw_u64(&w, d->vqs[q].queue_used);
        snapw_u32(&w, d->vqs[q].last_avail_idx);
        snapw_u32(&w, d->vqs[q].last_used_idx);
    }
    snapw_u32(&w, __atomic_load_n(&d->interrupt_status, __ATOMIC_ACQUIRE));
    snapw_u32(&w, d->config_generation);
    snapw_u64(&w, __atomic_load_n(&d->completed_requests, __ATOMIC_RELAXED));
    return snapw_finish(&w, out, out_len);
}

static bool vblk_snap_load(void *user, const uint8_t *data, size_t len) {
    aerovm_virtio_block_t *d = (aerovm_virtio_block_t *)user;
    if (d == NULL || data == NULL) return false;
    snapr_t r;
    snapr_init(&r, data, len);
    uint32_t magic = snapr_u32(&r);
    if (magic != 0x56424B31U && magic != 0x56424B32U) return false;
    uint32_t slot = snapr_u32(&r);
    if (slot != (uint32_t)d->slot_index) return false;
    vblk_reg_lock(d);
    vblk_reset_queues_unlocked(d);
    d->detached = snapr_u8(&r) != 0U;
    d->status = snapr_u32(&r);
    d->device_features_sel = snapr_u32(&r);
    d->driver_features = snapr_u64(&r);
    d->driver_features_sel = snapr_u32(&r);
    d->queue_sel = snapr_u32(&r);
    if (magic == 0x56424B31U) {
        d->wce = 1U;
        d->vqs[0].queue_num = snapr_u32(&r);
        d->vqs[0].queue_ready = snapr_u8(&r) != 0U;
        d->vqs[0].queue_desc = snapr_u64(&r);
        d->vqs[0].queue_avail = snapr_u64(&r);
        d->vqs[0].queue_used = snapr_u64(&r);
        d->vqs[0].last_avail_idx = (uint16_t)snapr_u32(&r);
        d->vqs[0].last_used_idx = (uint16_t)snapr_u32(&r);
    } else {
        uint32_t nq = snapr_u32(&r);
        if (nq < 1U || nq > VBLK_MAX_QUEUES) {
            vblk_reg_unlock(d);
            return false;
        }
        d->num_queues = (uint16_t)nq;
        d->wce = snapr_u8(&r) ? 1U : 0U;
        for (uint32_t q = 0U; q < nq; ++q) {
            d->vqs[q].queue_num = snapr_u32(&r);
            d->vqs[q].queue_ready = snapr_u8(&r) != 0U;
            d->vqs[q].queue_desc = snapr_u64(&r);
            d->vqs[q].queue_avail = snapr_u64(&r);
            d->vqs[q].queue_used = snapr_u64(&r);
            d->vqs[q].last_avail_idx = (uint16_t)snapr_u32(&r);
            d->vqs[q].last_used_idx = (uint16_t)snapr_u32(&r);
        }
    }
    __atomic_store_n(&d->interrupt_status, snapr_u32(&r), __ATOMIC_SEQ_CST);
    d->config_generation = snapr_u32(&r);
    __atomic_store_n(&d->completed_requests, snapr_u64(&r), __ATOMIC_RELAXED);
    vblk_reg_unlock(d);
    if (r.fail) return false;
    vblk_update_irq(d);
    return true;
}

aerovm_virtio_block_t *aerovm_virtio_block_create(aerovm_machine_t *machine, aerovm_plic_t *plic,
                                                     int slot_index, uint64_t base_addr, int irq,
                                                     aerovm_block_backend_t *backend) {
    if (slot_index < 0 || slot_index >= 8) return NULL;
    aerovm_virtio_block_t *d = (aerovm_virtio_block_t *)calloc(1, sizeof(*d));
    if (d == NULL) return NULL;
#if !defined(_WIN32)
    for (uint32_t q = 0U; q < VBLK_MAX_QUEUES; ++q) {
        pthread_mutex_init(&d->vqs[q].mu, NULL);
    }
#endif
    d->machine = machine;
    d->plic = plic;
    if (plic != NULL && machine != NULL) {
        aerovm_plic_bind_machine(plic, machine);
    }
    d->irq = irq;
    d->slot_index = slot_index;
    d->backend = backend;
    d->detached = (backend == NULL);
    uint32_t nh = (machine != NULL) ? aerovm_num_harts(machine) : 1U;
    if (nh < 1U) nh = 1U;
    if (nh > VBLK_MAX_QUEUES) nh = VBLK_MAX_QUEUES;
    d->num_queues = (uint16_t)nh;
    d->wce = 1U;
    d->config_generation = 0U;
    d->dev.ops = &k_vblk_ops;
    d->dev.ctx = d;
    d->dev.base = base_addr;
    d->dev.size = 4096ULL;
    d->dev.name = "virtio-blk";
    if (machine != NULL) {
        char section[32];
        snprintf(section, sizeof(section), "virtio-blk-%d", slot_index);
        (void)aerovm_snapshot_register(machine, section, d, vblk_snap_save, vblk_snap_load);
    }
    return d;
}

void aerovm_virtio_block_destroy(aerovm_virtio_block_t *dev) {
    if (dev == NULL) return;
#if !defined(_WIN32)
    for (uint32_t q = 0U; q < VBLK_MAX_QUEUES; ++q) {
        pthread_mutex_destroy(&dev->vqs[q].mu);
    }
#endif
    free(dev);
}

aerovm_device_t *aerovm_virtio_block_device(aerovm_virtio_block_t *dev) { return dev ? &dev->dev : NULL; }

void aerovm_virtio_block_set_plic(aerovm_virtio_block_t *dev, aerovm_plic_t *plic, int irq) {
    if (dev) {
        dev->plic = plic;
        dev->irq = irq;
        if (plic != NULL && dev->machine != NULL) aerovm_plic_bind_machine(plic, dev->machine);
        vblk_update_irq(dev);
    }
}

void aerovm_virtio_block_set_backend(aerovm_virtio_block_t *dev, aerovm_block_backend_t *backend) {
    if (dev == NULL) return;
    vblk_reg_lock(dev);
    dev->backend = backend;
    dev->detached = (backend == NULL);
    dev->config_generation++;
    vblk_reg_unlock(dev);
    if (dev->detached) {
        __atomic_fetch_or(&dev->interrupt_status, 2U, __ATOMIC_SEQ_CST);
        for (uint32_t q = 0U; q < (uint32_t)dev->num_queues; ++q) {
            vblk_process_queue(dev, q);
        }
        vblk_update_irq(dev);
    }
}

void aerovm_virtio_block_set_num_queues(aerovm_virtio_block_t *dev, uint16_t num_queues) {
    if (dev == NULL) return;
    if (num_queues < 1U) num_queues = 1U;
    if (num_queues > VBLK_MAX_QUEUES) num_queues = VBLK_MAX_QUEUES;
    vblk_reg_lock(dev);
    dev->num_queues = num_queues;
    dev->config_generation++;
    vblk_reg_unlock(dev);
}

uint16_t aerovm_virtio_block_num_queues(const aerovm_virtio_block_t *dev) {
    return dev != NULL ? dev->num_queues : 0U;
}

uint8_t aerovm_virtio_block_writeback(const aerovm_virtio_block_t *dev) {
    return dev != NULL ? dev->wce : 0U;
}

uint64_t aerovm_virtio_block_completed_requests(const aerovm_virtio_block_t *dev) {
    return dev ? __atomic_load_n(&dev->completed_requests, __ATOMIC_RELAXED) : 0ULL;
}

void aerovm_virtio_block_set_interrupt_sink(aerovm_virtio_block_t *dev, aerovm_virtio_block_irq_fn fn, void *user) {
    if (dev == NULL) return;
    dev->irq_fn = fn;
    dev->irq_user = user;
    vblk_update_irq(dev);
}

uint64_t aerovm_virtio_block_read_reg(aerovm_virtio_block_t *dev, uint64_t offset, uint32_t width) {
    if (dev == NULL) return 0ULL;
    return vblk_dev_read(dev, offset, width);
}

void aerovm_virtio_block_write_reg(aerovm_virtio_block_t *dev, uint64_t offset, uint32_t width, uint64_t value) {
    if (dev == NULL) return;
    vblk_dev_write(dev, offset, width, value);
}

void aerovm_virtio_block_reset(aerovm_virtio_block_t *dev) {
    if (dev != NULL) vblk_dev_reset(dev);
}

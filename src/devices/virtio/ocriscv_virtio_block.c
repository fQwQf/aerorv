/* Pure-C VirtIO-MMIO v2 block device core (QEMU virt compatible). */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "ocriscv_block_internal.h"
#include "ocriscv_snap_codec.h"

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VBLK_MAGIC_VALUE 0x74726976U
#define VBLK_VERSION_MODERN 2U
#define VBLK_DEVICE_ID_BLOCK 2U
#define VBLK_VENDOR_ID_QEMU 0x554D4551U
#define VBLK_QUEUE_NUM_MAX 128U
#define VBLK_REG_MAGIC_VALUE 0x000ULL
#define VBLK_REG_VERSION 0x004ULL
#define VBLK_REG_DEVICE_ID 0x008ULL
#define VBLK_REG_VENDOR_ID 0x00CULL
#define VBLK_REG_DEVICE_FEATURES 0x010ULL
#define VBLK_REG_DEVICE_FEATURES_SEL 0x014ULL
#define VBLK_REG_DRIVER_FEATURES 0x020ULL
#define VBLK_REG_DRIVER_FEATURES_SEL 0x024ULL
#define VBLK_REG_QUEUE_SEL 0x030ULL
#define VBLK_REG_QUEUE_NUM_MAX 0x034ULL
#define VBLK_REG_QUEUE_NUM 0x038ULL
#define VBLK_REG_QUEUE_READY 0x044ULL
#define VBLK_REG_QUEUE_NOTIFY 0x050ULL
#define VBLK_REG_INTERRUPT_STATUS 0x060ULL
#define VBLK_REG_INTERRUPT_ACK 0x064ULL
#define VBLK_REG_STATUS 0x070ULL
#define VBLK_REG_QUEUE_DESC_LOW 0x080ULL
#define VBLK_REG_QUEUE_DESC_HIGH 0x084ULL
#define VBLK_REG_QUEUE_DRIVER_LOW 0x090ULL
#define VBLK_REG_QUEUE_DRIVER_HIGH 0x094ULL
#define VBLK_REG_QUEUE_DEVICE_LOW 0x0A0ULL
#define VBLK_REG_QUEUE_DEVICE_HIGH 0x0A4ULL
#define VBLK_REG_CONFIG_GENERATION 0x0FCULL
#define VBLK_REG_CONFIG_BASE 0x100ULL
#define VBLK_F_VERSION_1 (1ULL << 32)
#define VBLK_F_SIZE_MAX (1ULL << 1)
#define VBLK_F_SEG_MAX (1ULL << 2)
#define VBLK_F_RO (1ULL << 5)
#define VBLK_F_BLK_SIZE (1ULL << 6)
#define VBLK_F_FLUSH (1ULL << 9)
#define VBLK_DESC_F_NEXT 1U
#define VBLK_DESC_F_WRITE 2U
#define VBLK_T_IN 0U
#define VBLK_T_OUT 1U
#define VBLK_T_FLUSH 4U
#define VBLK_T_GET_ID 8U
#define VBLK_S_OK 0U
#define VBLK_S_IOERR 1U
#define VBLK_S_UNSUPP 2U
#define VBLK_ID_BYTES 20U
#define VBLK_CONFIG_SIZE_MAX (1U << 20)
#define VBLK_MAX_SEG_SIZE (64U << 20)
#define VBLK_SECTOR_SIZE 512U


typedef struct file_backend {
    FILE *f;
    uint64_t size_bytes;
    bool read_only;
    bool owns;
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

struct ocriscv_virtio_block {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    int slot_index;
    ocriscv_block_backend_t *backend;
    bool detached;
    uint32_t status;
    uint32_t device_features_sel;
    uint64_t driver_features;
    uint32_t driver_features_sel;
    uint32_t queue_sel;
    uint32_t queue_num;
    bool queue_ready;
    uint64_t queue_desc;
    uint64_t queue_avail;
    uint64_t queue_used;
    uint16_t last_avail_idx;
    uint16_t last_used_idx;
    uint32_t interrupt_status;
    uint32_t config_generation;
    uint64_t completed_requests;
    ocriscv_virtio_block_irq_fn irq_fn;
    void *irq_user;
};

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
    if (fb->read_only) return false;
    if (offset > fb->size_bytes || (uint64_t)len > fb->size_bytes - offset) return false;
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
static bool mem_flush(void *user) { (void)user; return true; }
static void mem_destroy(void *user) {
    mem_backend_t *mb = (mem_backend_t *)user;
    if (mb->owns) free(mb->data);
    free(mb);
}

ocriscv_block_backend_t *ocriscv_block_backend_file_create(const char *path, bool read_only, int64_t fixed_size) {
    if (path == NULL) return NULL;
    file_backend_t *fb = (file_backend_t *)calloc(1, sizeof(*fb));
    if (fb == NULL) return NULL;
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
    fb->read_only = read_only;
    fb->owns = true;
    ocriscv_block_backend_t *b = (ocriscv_block_backend_t *)calloc(1, sizeof(*b));
    if (b == NULL) { file_destroy(fb); return NULL; }
    b->user = fb;
    b->size_bytes = fb->size_bytes;
    b->read_only = read_only;
    b->read = file_read;
    b->write = file_write;
    b->flush = file_flush;
    b->destroy = file_destroy;
    return b;
}

ocriscv_block_backend_t *ocriscv_block_backend_memory_create(void *data, size_t len, bool read_only, bool take_ownership) {
    mem_backend_t *mb = (mem_backend_t *)calloc(1, sizeof(*mb));
    if (mb == NULL) return NULL;
    mb->data = (uint8_t *)data;
    mb->size_bytes = (uint64_t)len;
    mb->read_only = read_only;
    mb->owns = take_ownership;
    ocriscv_block_backend_t *b = (ocriscv_block_backend_t *)calloc(1, sizeof(*b));
    if (b == NULL) { if (take_ownership) free(data); free(mb); return NULL; }
    b->user = mb;
    b->size_bytes = (uint64_t)len;
    b->read_only = read_only;
    b->read = mem_read;
    b->write = mem_write;
    b->flush = mem_flush;
    b->destroy = mem_destroy;
    return b;
}

uint64_t ocriscv_block_backend_size(const ocriscv_block_backend_t *backend) {
    return backend != NULL ? backend->size_bytes : 0ULL;
}
bool ocriscv_block_backend_is_read_only(const ocriscv_block_backend_t *backend) {
    return backend == NULL || backend->read_only;
}
bool ocriscv_block_backend_read(ocriscv_block_backend_t *backend, uint64_t offset, void *dst, size_t len) {
    if (backend == NULL || backend->read == NULL) return false;
    return backend->read(backend->user, offset, dst, len);
}
bool ocriscv_block_backend_write(ocriscv_block_backend_t *backend, uint64_t offset, const void *src, size_t len) {
    if (backend == NULL || backend->write == NULL || backend->read_only) return false;
    return backend->write(backend->user, offset, src, len);
}
bool ocriscv_block_backend_flush(ocriscv_block_backend_t *backend) {
    if (backend == NULL || backend->flush == NULL) return false;
    return backend->flush(backend->user);
}
void ocriscv_block_backend_destroy(ocriscv_block_backend_t *backend) {
    if (backend == NULL) return;
    if (backend->destroy) backend->destroy(backend->user);
    free(backend);
}

static uint64_t vblk_get_device_features(ocriscv_virtio_block_t *d) {
    uint64_t f = VBLK_F_VERSION_1 | VBLK_F_BLK_SIZE | VBLK_F_FLUSH | VBLK_F_SIZE_MAX | VBLK_F_SEG_MAX;
    if (d->backend != NULL && d->backend->read_only) f |= VBLK_F_RO;
    return f;
}
static void vblk_update_irq(ocriscv_virtio_block_t *d) {
    bool high = d->interrupt_status != 0U;
    if (d->irq_fn != NULL) d->irq_fn(d->irq_user, high);
    else if (d->plic != NULL) ocriscv_plic_set_irq_level(d->plic, d->irq, high);
}
static uint8_t vblk_read_config_byte(ocriscv_virtio_block_t *d, int off) {
    uint64_t sectors = (!d->detached && d->backend != NULL) ? d->backend->size_bytes / VBLK_SECTOR_SIZE : 0ULL;
    if (off >= 0 && off < 8) return (uint8_t)(sectors >> (off * 8));
    if (off >= 8 && off < 12) return (uint8_t)(VBLK_CONFIG_SIZE_MAX >> ((off - 8) * 8));
    if (off >= 12 && off < 16) return (uint8_t)((VBLK_QUEUE_NUM_MAX - 2U) >> ((off - 12) * 8));
    if (off >= 20 && off < 24) return (uint8_t)(VBLK_SECTOR_SIZE >> ((off - 20) * 8));
    return 0;
}
static uint32_t vblk_read32_internal(ocriscv_virtio_block_t *d, uint64_t off) {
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
    if (off == VBLK_REG_QUEUE_NUM_MAX) return d->queue_sel == 0 ? VBLK_QUEUE_NUM_MAX : 0U;
    if (off == VBLK_REG_QUEUE_READY) return (d->queue_sel == 0 && d->queue_ready) ? 1U : 0U;
    if (off == VBLK_REG_INTERRUPT_STATUS) return d->interrupt_status;
    if (off == VBLK_REG_STATUS) return d->status;
    if (off == VBLK_REG_QUEUE_DESC_LOW) return (uint32_t)d->queue_desc;
    if (off == VBLK_REG_QUEUE_DESC_HIGH) return (uint32_t)(d->queue_desc >> 32);
    if (off == VBLK_REG_QUEUE_DRIVER_LOW) return (uint32_t)d->queue_avail;
    if (off == VBLK_REG_QUEUE_DRIVER_HIGH) return (uint32_t)(d->queue_avail >> 32);
    if (off == VBLK_REG_QUEUE_DEVICE_LOW) return (uint32_t)d->queue_used;
    if (off == VBLK_REG_QUEUE_DEVICE_HIGH) return (uint32_t)(d->queue_used >> 32);
    if (off == VBLK_REG_DEVICE_FEATURES_SEL) return d->device_features_sel;
    if (off == VBLK_REG_DRIVER_FEATURES_SEL) return d->driver_features_sel;
    if (off == VBLK_REG_DRIVER_FEATURES) return d->driver_features_sel == 0 ? (uint32_t)d->driver_features : (uint32_t)(d->driver_features >> 32);
    if (off == VBLK_REG_QUEUE_SEL) return d->queue_sel;
    if (off == VBLK_REG_QUEUE_NUM) return d->queue_sel == 0 ? d->queue_num : 0U;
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

static bool vram_read(ocriscv_virtio_block_t *d, uint64_t addr, void *dst, size_t len) {
    return ocriscv_ram_read(d->machine, addr, dst, len);
}
static bool vram_write(ocriscv_virtio_block_t *d, uint64_t addr, const void *src, size_t len) {
    return ocriscv_ram_write(d->machine, addr, src, len);
}

static int vblk_process_chain(ocriscv_virtio_block_t *d, uint32_t head_idx) {
    vdesc_t chain[1024];
    size_t chain_n = 0;
    uint32_t cur = head_idx;
    uint32_t limit = d->queue_num < 1024U ? d->queue_num : 1024U;
    for (uint32_t step = 0; step < limit; ++step) {
        if (cur >= d->queue_num) break;
        uint64_t desc_addr = d->queue_desc + (uint64_t)cur * 16ULL;
        uint8_t db[16];
        if (!vram_read(d, desc_addr, db, 16U)) return 0;
        chain[chain_n].addr = rd64_le(db);
        chain[chain_n].len = rd32_le(db + 8);
        chain[chain_n].flags = rd16_le(db + 12);
        cur = rd16_le(db + 14);
        chain_n++;
        if ((chain[chain_n - 1].flags & VBLK_DESC_F_NEXT) == 0U) break;
    }
    if (chain_n < 2U) return 0;
    vdesc_t header = chain[0];
    vdesc_t st = chain[chain_n - 1];
    if (header.len < 16U || st.len < 1U) {
        if (st.len >= 1U) {
            uint8_t ioerr = VBLK_S_IOERR;
            vram_write(d, st.addr, &ioerr, 1U);
            return 1;
        }
        return 0;
    }
    uint8_t hdr[16];
    if (!vram_read(d, header.addr, hdr, 16U)) return 0;
    uint32_t req_type = rd32_le(hdr);
    uint64_t sector = rd64_le(hdr + 8);
    uint32_t req_status = VBLK_S_OK;
    int written_bytes = 0;
    if (d->detached || d->backend == NULL) {
        uint8_t ioerr = VBLK_S_IOERR;
        vram_write(d, st.addr, &ioerr, 1U);
        return 1;
    }
    uint64_t backend_size = d->backend->size_bytes;
    if (req_type == VBLK_T_IN) {
        if (sector > backend_size / VBLK_SECTOR_SIZE) req_status = VBLK_S_IOERR;
        else {
            uint64_t off = sector * VBLK_SECTOR_SIZE;
            for (size_t i = 1; i + 1 < chain_n; ++i) {
                vdesc_t seg = chain[i];
                if (seg.len > VBLK_MAX_SEG_SIZE || (uint64_t)seg.len > backend_size - off ||
                    (uint64_t)written_bytes + seg.len > (uint64_t)INT32_MAX - 1ULL) {
                    req_status = VBLK_S_IOERR;
                    break;
                }
                if (seg.len == 0) continue;
                uint32_t remaining = seg.len;
                uint64_t guest = seg.addr;
                while (remaining > 0U) {
                    uint32_t chunk = remaining > 65536U ? 65536U : remaining;
                    uint8_t *buf = (uint8_t *)malloc(chunk);
                    if (buf == NULL) { req_status = VBLK_S_IOERR; break; }
                    if (!d->backend->read(d->backend->user, off, buf, chunk) ||
                        !vram_write(d, guest, buf, chunk)) {
                        free(buf);
                        req_status = VBLK_S_IOERR;
                        break;
                    }
                    free(buf);
                    off += chunk; guest += chunk; remaining -= chunk; written_bytes += (int)chunk;
                }
                if (req_status != VBLK_S_OK) break;
            }
        }
    } else if (req_type == VBLK_T_OUT) {
        if (d->backend->read_only) req_status = VBLK_S_UNSUPP;
        else if (sector > backend_size / VBLK_SECTOR_SIZE) req_status = VBLK_S_IOERR;
        else {
            uint64_t off = sector * VBLK_SECTOR_SIZE;
            for (size_t i = 1; i + 1 < chain_n; ++i) {
                vdesc_t seg = chain[i];
                if (seg.len > VBLK_MAX_SEG_SIZE || (uint64_t)seg.len > backend_size - off) {
                    req_status = VBLK_S_IOERR; break;
                }
                if (seg.len == 0) continue;
                uint32_t remaining = seg.len;
                uint64_t guest = seg.addr;
                while (remaining > 0U) {
                    uint32_t chunk = remaining > 65536U ? 65536U : remaining;
                    uint8_t *buf = (uint8_t *)malloc(chunk);
                    if (buf == NULL) { req_status = VBLK_S_IOERR; break; }
                    if (!vram_read(d, guest, buf, chunk) ||
                        !d->backend->write(d->backend->user, off, buf, chunk)) {
                        free(buf); req_status = VBLK_S_IOERR; break;
                    }
                    free(buf);
                    off += chunk; guest += chunk; remaining -= chunk;
                }
                if (req_status != VBLK_S_OK) break;
            }
        }
    } else if (req_type == VBLK_T_FLUSH) {
        if (!d->backend->flush || !d->backend->flush(d->backend->user)) req_status = VBLK_S_IOERR;
    } else if (req_type == VBLK_T_GET_ID) {
        uint8_t id[VBLK_ID_BYTES];
        memset(id, 0, sizeof(id));
        char tmp[32];
        snprintf(tmp, sizeof(tmp), "ocriscv-vblk%d", d->slot_index);
        size_t l = strlen(tmp);
        if (l > sizeof(id)) l = sizeof(id);
        memcpy(id, tmp, l);
        size_t pos = 0;
        for (size_t i = 1; i + 1 < chain_n && pos < VBLK_ID_BYTES; ++i) {
            vdesc_t seg = chain[i];
            if (seg.len == 0) continue;
            size_t copy = seg.len < VBLK_ID_BYTES - pos ? seg.len : VBLK_ID_BYTES - pos;
            if (!vram_write(d, seg.addr, id + pos, copy)) { req_status = VBLK_S_IOERR; break; }
            pos += copy;
            written_bytes += (int)copy;
        }
    } else {
        req_status = VBLK_S_UNSUPP;
    }
    uint8_t status_byte = (uint8_t)req_status;
    vram_write(d, st.addr, &status_byte, 1U);
    return written_bytes + 1;
}

static void vblk_process_queue(ocriscv_virtio_block_t *d) {
    if (!d->queue_ready || d->queue_num == 0U) return;
    uint8_t b2[2];
    if (!vram_read(d, d->queue_avail + 2ULL, b2, 2U)) return;
    uint16_t avail_idx = rd16_le(b2);
    uint32_t max_iterations = d->queue_num > 0U ? d->queue_num : 1U;
    uint32_t processed = 0;
    bool processed_any = false;
    while (d->last_avail_idx != avail_idx && processed < max_iterations) {
        uint32_t ring_slot = d->last_avail_idx % d->queue_num;
        uint8_t hb[2];
        if (!vram_read(d, d->queue_avail + 4ULL + (uint64_t)ring_slot * 2ULL, hb, 2U)) break;
        uint16_t head_idx = rd16_le(hb);
        d->last_avail_idx = (uint16_t)(d->last_avail_idx + 1U);
        int written = vblk_process_chain(d, head_idx);
        uint32_t used_slot = d->last_used_idx % d->queue_num;
        uint64_t used_elem = d->queue_used + 4ULL + (uint64_t)used_slot * 8ULL;
        uint8_t used_buf[8];
        wr32_le(used_buf, head_idx);
        wr32_le(used_buf + 4, (uint32_t)written);
        vram_write(d, used_elem, used_buf, 8U);
        d->last_used_idx = (uint16_t)(d->last_used_idx + 1U);
        uint8_t idx_buf[2];
        wr16_le(idx_buf, d->last_used_idx);
        vram_write(d, d->queue_used + 2ULL, idx_buf, 2U);
        processed_any = true;
        processed++;
        d->completed_requests++;
    }
    if (processed_any) {
        d->interrupt_status |= 1U;
        vblk_update_irq(d);
    }
}

static uint64_t vblk_dev_read(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_virtio_block_t *d = (ocriscv_virtio_block_t *)ctx;
    if (width == 1U) {
        if (off >= VBLK_REG_CONFIG_BASE) return vblk_read_config_byte(d, (int)(off - VBLK_REG_CONFIG_BASE));
        uint32_t w = vblk_read32_internal(d, off & ~3ULL);
        return (w >> ((off & 3ULL) * 8ULL)) & 0xFFULL;
    }
    if (width == 2U) {
        if (off >= VBLK_REG_CONFIG_BASE) {
            int base = (int)(off - VBLK_REG_CONFIG_BASE);
            return (uint32_t)vblk_read_config_byte(d, base) | ((uint32_t)vblk_read_config_byte(d, base + 1) << 8);
        }
        uint32_t w = vblk_read32_internal(d, off & ~3ULL);
        return (w >> ((off & 2ULL) * 8ULL)) & 0xFFFFULL;
    }
    if (width == 4U) return vblk_read32_internal(d, off);
    if (width == 8U) {
        uint64_t lo = vblk_read32_internal(d, off) & 0xFFFFFFFFULL;
        uint64_t hi = vblk_read32_internal(d, off + 4ULL) & 0xFFFFFFFFULL;
        return lo | (hi << 32);
    }
    return 0ULL;
}

static void vblk_dev_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_virtio_block_t *d = (ocriscv_virtio_block_t *)ctx;
    if (width == 1U || width == 2U) return;
    if (width == 8U) {
        vblk_dev_write(ctx, off, 4U, value & 0xFFFFFFFFULL);
        vblk_dev_write(ctx, off + 4ULL, 4U, value >> 32);
        return;
    }
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    if (off == VBLK_REG_DEVICE_FEATURES_SEL) d->device_features_sel = v;
    else if (off == VBLK_REG_DRIVER_FEATURES) {
        if (d->driver_features_sel == 0) d->driver_features = (d->driver_features & 0xFFFFFFFF00000000ULL) | v;
        else if (d->driver_features_sel == 1) d->driver_features = (d->driver_features & 0xFFFFFFFFULL) | ((uint64_t)v << 32);
    } else if (off == VBLK_REG_DRIVER_FEATURES_SEL) d->driver_features_sel = v;
    else if (off == VBLK_REG_QUEUE_SEL) d->queue_sel = v;
    else if (off == VBLK_REG_QUEUE_NUM) { if (d->queue_sel == 0) d->queue_num = v & 0xFFFFU; }
    else if (off == VBLK_REG_QUEUE_READY) {
        if (d->queue_sel == 0) {
            d->queue_ready = (v & 1U) != 0U;
            if (!d->queue_ready) { d->last_avail_idx = 0; d->last_used_idx = 0; }
        }
    } else if (off == VBLK_REG_QUEUE_NOTIFY) { if (v == 0U) vblk_process_queue(d); }
    else if (off == VBLK_REG_INTERRUPT_ACK) { d->interrupt_status &= ~v; vblk_update_irq(d); }
    else if (off == VBLK_REG_STATUS) {
        if (v == 0U) {
            d->status = 0; d->device_features_sel = 0; d->driver_features = 0; d->driver_features_sel = 0;
            d->queue_sel = 0; d->queue_num = 0; d->queue_ready = false; d->queue_desc = 0;
            d->queue_avail = 0; d->queue_used = 0; d->last_avail_idx = 0; d->last_used_idx = 0;
            d->interrupt_status = 0; vblk_update_irq(d);
        } else d->status = v & 0xFFU;
    } else if (off == VBLK_REG_QUEUE_DESC_LOW) { if (d->queue_sel == 0) d->queue_desc = (d->queue_desc & 0xFFFFFFFF00000000ULL) | v; }
    else if (off == VBLK_REG_QUEUE_DESC_HIGH) { if (d->queue_sel == 0) d->queue_desc = (d->queue_desc & 0xFFFFFFFFULL) | ((uint64_t)v << 32); }
    else if (off == VBLK_REG_QUEUE_DRIVER_LOW) { if (d->queue_sel == 0) d->queue_avail = (d->queue_avail & 0xFFFFFFFF00000000ULL) | v; }
    else if (off == VBLK_REG_QUEUE_DRIVER_HIGH) { if (d->queue_sel == 0) d->queue_avail = (d->queue_avail & 0xFFFFFFFFULL) | ((uint64_t)v << 32); }
    else if (off == VBLK_REG_QUEUE_DEVICE_LOW) { if (d->queue_sel == 0) d->queue_used = (d->queue_used & 0xFFFFFFFF00000000ULL) | v; }
    else if (off == VBLK_REG_QUEUE_DEVICE_HIGH) { if (d->queue_sel == 0) d->queue_used = (d->queue_used & 0xFFFFFFFFULL) | ((uint64_t)v << 32); }
}

static void vblk_dev_reset(void *ctx) {
    ocriscv_virtio_block_t *d = (ocriscv_virtio_block_t *)ctx;
    d->status = 0; d->device_features_sel = 0; d->driver_features = 0; d->driver_features_sel = 0;
    d->queue_sel = 0; d->queue_num = 0; d->queue_ready = false; d->queue_desc = 0;
    d->queue_avail = 0; d->queue_used = 0; d->last_avail_idx = 0; d->last_used_idx = 0;
    d->interrupt_status = 0;
    vblk_update_irq(d);
}

static const ocriscv_device_ops_t k_vblk_ops = {
    .read = vblk_dev_read, .write = vblk_dev_write, .reset = vblk_dev_reset, .tick = NULL
};

static bool vblk_snap_save(void *user, uint8_t **out, size_t *out_len) {
    ocriscv_virtio_block_t *d = (ocriscv_virtio_block_t *)user;
    if (d == NULL) return false;
    snapw_t w; memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x56424B31U); /* "VBK1" */
    snapw_u32(&w, (uint32_t)d->slot_index);
    snapw_u8(&w, d->detached ? 1U : 0U);
    snapw_u32(&w, d->status);
    snapw_u32(&w, d->device_features_sel);
    snapw_u64(&w, d->driver_features);
    snapw_u32(&w, d->driver_features_sel);
    snapw_u32(&w, d->queue_sel);
    snapw_u32(&w, d->queue_num);
    snapw_u8(&w, d->queue_ready ? 1U : 0U);
    snapw_u64(&w, d->queue_desc);
    snapw_u64(&w, d->queue_avail);
    snapw_u64(&w, d->queue_used);
    snapw_u32(&w, d->last_avail_idx);
    snapw_u32(&w, d->last_used_idx);
    snapw_u32(&w, d->interrupt_status);
    snapw_u32(&w, d->config_generation);
    snapw_u64(&w, d->completed_requests);
    return snapw_finish(&w, out, out_len);
}
static bool vblk_snap_load(void *user, const uint8_t *data, size_t len) {
    ocriscv_virtio_block_t *d = (ocriscv_virtio_block_t *)user;
    if (d == NULL || data == NULL) return false;
    snapr_t r; snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x56424B31U) return false;
    uint32_t slot = snapr_u32(&r);
    if (slot != (uint32_t)d->slot_index) return false;
    d->detached = snapr_u8(&r) != 0U;
    d->status = snapr_u32(&r);
    d->device_features_sel = snapr_u32(&r);
    d->driver_features = snapr_u64(&r);
    d->driver_features_sel = snapr_u32(&r);
    d->queue_sel = snapr_u32(&r);
    d->queue_num = snapr_u32(&r);
    d->queue_ready = snapr_u8(&r) != 0U;
    d->queue_desc = snapr_u64(&r);
    d->queue_avail = snapr_u64(&r);
    d->queue_used = snapr_u64(&r);
    d->last_avail_idx = (uint16_t)snapr_u32(&r);
    d->last_used_idx = (uint16_t)snapr_u32(&r);
    d->interrupt_status = snapr_u32(&r);
    d->config_generation = snapr_u32(&r);
    d->completed_requests = snapr_u64(&r);
    if (r.fail) return false;
    vblk_update_irq(d);
    return true;
}

ocriscv_virtio_block_t *ocriscv_virtio_block_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                     int slot_index, uint64_t base_addr, int irq,
                                                     ocriscv_block_backend_t *backend) {
    if (slot_index < 0 || slot_index >= 8) return NULL;
    ocriscv_virtio_block_t *d = (ocriscv_virtio_block_t *)calloc(1, sizeof(*d));
    if (d == NULL) return NULL;
    d->machine = machine;
    d->plic = plic;
    d->irq = irq;
    d->slot_index = slot_index;
    d->backend = backend;
    d->detached = (backend == NULL);
    d->config_generation = 0;
    d->dev.ops = &k_vblk_ops;
    d->dev.ctx = d;
    d->dev.base = base_addr;
    d->dev.size = 4096ULL;
    d->dev.name = "virtio-blk";
    if (machine != NULL) {
        char section[32];
        snprintf(section, sizeof(section), "virtio-blk-%d", slot_index);
        (void)ocriscv_snapshot_register(machine, section, d, vblk_snap_save, vblk_snap_load);
    }
    return d;
}
void ocriscv_virtio_block_destroy(ocriscv_virtio_block_t *dev) { free(dev); }
ocriscv_device_t *ocriscv_virtio_block_device(ocriscv_virtio_block_t *dev) { return dev ? &dev->dev : NULL; }
void ocriscv_virtio_block_set_plic(ocriscv_virtio_block_t *dev, ocriscv_plic_t *plic, int irq) {
    if (dev) { dev->plic = plic; dev->irq = irq; vblk_update_irq(dev); }
}
void ocriscv_virtio_block_set_backend(ocriscv_virtio_block_t *dev, ocriscv_block_backend_t *backend) {
    if (dev == NULL) return;
    dev->backend = backend;
    dev->detached = (backend == NULL);
    dev->config_generation++;
    if (dev->detached) {
        dev->interrupt_status |= 2U;
        vblk_process_queue(dev);
        vblk_update_irq(dev);
    }
}
uint64_t ocriscv_virtio_block_completed_requests(const ocriscv_virtio_block_t *dev) {
    return dev ? dev->completed_requests : 0ULL;
}

void ocriscv_virtio_block_set_interrupt_sink(ocriscv_virtio_block_t *dev, ocriscv_virtio_block_irq_fn fn, void *user) {
    if (dev == NULL) return;
    dev->irq_fn = fn; dev->irq_user = user;
    vblk_update_irq(dev);
}
uint64_t ocriscv_virtio_block_read_reg(ocriscv_virtio_block_t *dev, uint64_t offset, uint32_t width) {
    if (dev == NULL) return 0ULL;
    return vblk_dev_read(dev, offset, width);
}
void ocriscv_virtio_block_write_reg(ocriscv_virtio_block_t *dev, uint64_t offset, uint32_t width, uint64_t value) {
    if (dev == NULL) return;
    vblk_dev_write(dev, offset, width, value);
}
void ocriscv_virtio_block_reset(ocriscv_virtio_block_t *dev) {
    if (dev != NULL) vblk_dev_reset(dev);
}

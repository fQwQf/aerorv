#ifndef OCRISCV_VIRTIO_COMMON_H
#define OCRISCV_VIRTIO_COMMON_H

#include "ocriscv_platform_internal.h"
#include <stdint.h>
#include <string.h>

typedef struct ocriscv_vdesc {
    uint64_t addr;
    uint32_t len;
    uint16_t flags;
} ocriscv_vdesc_t;

typedef struct ocriscv_vqueue {
    uint32_t num;
    bool ready;
    uint64_t desc_addr;
    uint64_t avail_addr;
    uint64_t used_addr;
    uint16_t last_avail_idx;
    uint16_t last_used_idx;
} ocriscv_vqueue_t;

static inline uint16_t ovq_rd16(ocriscv_machine_t *m, uint64_t a) {
    uint8_t b[2] = {0,0};
    ocriscv_ram_read(m, a, b, 2);
    return (uint16_t)(b[0] | ((uint16_t)b[1] << 8));
}
static inline uint32_t ovq_rd32(ocriscv_machine_t *m, uint64_t a) {
    uint8_t b[4] = {0,0,0,0};
    ocriscv_ram_read(m, a, b, 4);
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static inline uint64_t ovq_rd64(ocriscv_machine_t *m, uint64_t a) {
    return (uint64_t)ovq_rd32(m, a) | ((uint64_t)ovq_rd32(m, a + 4) << 32);
}
static inline void ovq_wr16(ocriscv_machine_t *m, uint64_t a, uint16_t v) {
    uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    ocriscv_ram_write(m, a, b, 2);
}
static inline void ovq_wr32(ocriscv_machine_t *m, uint64_t a, uint32_t v) {
    uint8_t b[4] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
    ocriscv_ram_write(m, a, b, 4);
}
static inline size_t ovq_fetch_chain(ocriscv_machine_t *m, const ocriscv_vqueue_t *q, uint32_t head,
                                     ocriscv_vdesc_t *out, size_t max_desc) {
    uint32_t cur = head;
    uint32_t limit = q->num < 1024U ? q->num : 1024U;
    if (limit == 0U) return 0U;
    size_t n = 0U;
    for (uint32_t step = 0; step < limit && n < max_desc; ++step) {
        if (cur >= q->num) break;
        uint64_t p = q->desc_addr + (uint64_t)cur * 16ULL;
        uint8_t buf[16];
        if (!ocriscv_ram_read(m, p, buf, 16U)) break;
        out[n].addr = (uint64_t)buf[0] | ((uint64_t)buf[1] << 8) | ((uint64_t)buf[2] << 16) |
                      ((uint64_t)buf[3] << 24) | ((uint64_t)buf[4] << 32) | ((uint64_t)buf[5] << 40) |
                      ((uint64_t)buf[6] << 48) | ((uint64_t)buf[7] << 56);
        out[n].len = (uint32_t)buf[8] | ((uint32_t)buf[9] << 8) | ((uint32_t)buf[10] << 16) | ((uint32_t)buf[11] << 24);
        out[n].flags = (uint16_t)(buf[12] | ((uint16_t)buf[13] << 8));
        uint16_t next = (uint16_t)(buf[14] | ((uint16_t)buf[15] << 8));
        n++;
        if ((out[n - 1].flags & 1U) == 0U) break;
        cur = next;
    }
    return n;
}
static inline void ovq_push_used(ocriscv_machine_t *m, ocriscv_vqueue_t *q, uint32_t head,
                                 uint32_t written) {
    if (q->num == 0U || q->used_addr == 0ULL) return;
    uint32_t slot = q->last_used_idx % q->num;
    uint64_t elem = q->used_addr + 4ULL + (uint64_t)slot * 8ULL;
    ovq_wr32(m, elem, head);
    ovq_wr32(m, elem + 4ULL, written);
    q->last_used_idx = (uint16_t)(q->last_used_idx + 1U);
    ovq_wr16(m, q->used_addr + 2ULL, q->last_used_idx);
}
static inline bool ovq_next_avail(ocriscv_machine_t *m, ocriscv_vqueue_t *q, uint32_t *out_head) {
    if (!q->ready || q->num == 0U) return false;
    uint16_t avail_idx = ovq_rd16(m, q->avail_addr + 2ULL);
    if (q->last_avail_idx == avail_idx) return false;
    uint32_t slot = (uint32_t)(q->last_avail_idx % q->num);
    *out_head = ovq_rd16(m, q->avail_addr + 4ULL + (uint64_t)slot * 2ULL);
    q->last_avail_idx = (uint16_t)(q->last_avail_idx + 1U);
    return true;
}

#endif

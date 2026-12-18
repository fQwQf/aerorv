/* Pure-C VirtIO-MMIO v2 GPU device core (2D command pipeline). */
#include "ocriscv_virtio_common.h"
#include <stdlib.h>

#define VGPU_MAGIC 0x74726976U
#define VGPU_DEVICE_ID 16U
#define VGPU_VENDOR 0x554D4551U
#define VGPU_QUEUE_CONTROL 0U
#define VGPU_QUEUE_CURSOR 1U
#define VGPU_NUM_QUEUES 2U
#define VGPU_QUEUE_NUM_MAX 256U
#define VGPU_MAX_RESOURCES 256U
#define VGPU_MAX_DIM 4096U
#define VGPU_MAX_RESOURCE_PIXELS (4096ULL * 2160ULL)
#define VGPU_MAX_TOTAL_PIXELS (32ULL * 1024ULL * 1024ULL)
#define VGPU_MAX_BACKING 4096U
#define VGPU_CTRL_HDR_SIZE 24U
#define VGPU_EVENT_DISPLAY 1U
#define VGPU_FLAG_FENCE 1U
#define VGPU_F_VERSION_1 (1ULL << 32)
#define VGPU_CMD_GET_DISPLAY_INFO 0x0100U
#define VGPU_CMD_RESOURCE_CREATE_2D 0x0101U
#define VGPU_CMD_RESOURCE_UNREF 0x0102U
#define VGPU_CMD_SET_SCANOUT 0x0103U
#define VGPU_CMD_RESOURCE_FLUSH 0x0104U
#define VGPU_CMD_TRANSFER_TO_HOST_2D 0x0105U
#define VGPU_CMD_RESOURCE_ATTACH_BACKING 0x0106U
#define VGPU_CMD_RESOURCE_DETACH_BACKING 0x0107U
#define VGPU_CMD_UPDATE_CURSOR 0x0300U
#define VGPU_CMD_MOVE_CURSOR 0x0301U
#define VGPU_RESP_OK_NODATA 0x1100U
#define VGPU_RESP_OK_DISPLAY_INFO 0x1101U
#define VGPU_RESP_ERR_UNSPEC 0x1200U
#define VGPU_RESP_ERR_OUT_OF_MEMORY 0x1201U
#define VGPU_RESP_ERR_INVALID_SCANOUT 0x1202U
#define VGPU_RESP_ERR_INVALID_RESOURCE 0x1203U
#define VGPU_RESP_ERR_INVALID_PARAM 0x1205U
#define VGPU_FORMAT_B8G8R8A8 1U
#define VGPU_FORMAT_B8G8R8X8 2U
#define VGPU_FORMAT_A8R8G8B8 3U
#define VGPU_FORMAT_X8R8G8B8 4U
#define VGPU_FORMAT_R8G8B8A8 67U
#define VGPU_FORMAT_X8B8G8R8 68U
#define VGPU_FORMAT_A8B8G8R8 121U
#define VGPU_FORMAT_R8G8B8X8 134U

typedef struct gpu_mem_entry { uint64_t addr; uint32_t len; } gpu_mem_entry_t;
typedef struct gpu_resource {
    bool used;
    uint32_t id, format, width, height;
    uint32_t *pixels;
    bool has_transferred;
    gpu_mem_entry_t *backing;
    uint32_t backing_count, backing_cap;
    uint64_t backing_bytes;
} gpu_resource_t;

struct ocriscv_virtio_gpu {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    ocriscv_vqueue_t queues[VGPU_NUM_QUEUES];
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status, cfg_gen, events_read;
    uint64_t drv_feat;
    uint32_t display_width, display_height;
    gpu_resource_t *resources[VGPU_MAX_RESOURCES];
    uint64_t total_allocated_pixels;
    uint32_t scanout_res_id, scanout_x, scanout_y, scanout_w, scanout_h;
    bool scanout_has_visible;
    uint32_t *presented;
    uint32_t presented_w, presented_h;
    bool presented_valid;
    uint32_t cursor_res_id, cursor_x, cursor_y, cursor_hot_x, cursor_hot_y, cursor_w, cursor_h, cursor_max;
    bool cursor_visible;
    uint32_t *cursor_pixels;
    uint32_t total_display_queries, total_flushes;
    bool dirty;
    int dirty_min_y, dirty_max_y;
    ocriscv_fb_present_fn present_fn;
    void *present_user;
};

static void vgpu_update_irq(ocriscv_virtio_gpu_t *g) {
    if (g->plic) ocriscv_plic_set_irq_level(g->plic, g->irq, g->irq_status != 0);
}
static void vgpu_free_resource(ocriscv_virtio_gpu_t *g, gpu_resource_t *r) {
    if (!r) return;
    uint64_t px = r->used ? (uint64_t)r->width * r->height : 0ULL;
    if (px <= g->total_allocated_pixels) g->total_allocated_pixels -= px; else g->total_allocated_pixels = 0;
    free(r->pixels);
    free(r->backing);
    free(r);
}
static gpu_resource_t *vgpu_find_resource(ocriscv_virtio_gpu_t *g, uint32_t id) {
    for (uint32_t i = 0; i < VGPU_MAX_RESOURCES; ++i) {
        if (g->resources[i] && g->resources[i]->id == id) return g->resources[i];
    }
    return NULL;
}
static gpu_resource_t *vgpu_alloc_resource(ocriscv_virtio_gpu_t *g, uint32_t id, uint32_t fmt, uint32_t w, uint32_t h) {
    for (uint32_t i = 0; i < VGPU_MAX_RESOURCES; ++i) {
        if (!g->resources[i]) {
            gpu_resource_t *r = (gpu_resource_t *)calloc(1, sizeof(*r));
            if (!r) return NULL;
            r->pixels = (uint32_t *)calloc((size_t)w * (size_t)h, sizeof(uint32_t));
            if (!r->pixels) { free(r); return NULL; }
            r->used = true; r->id = id; r->format = fmt; r->width = w; r->height = h;
            g->resources[i] = r;
            g->total_allocated_pixels += (uint64_t)w * h;
            return r;
        }
    }
    return NULL;
}
static void vgpu_scanout_clear(ocriscv_virtio_gpu_t *g) {
    g->scanout_res_id = 0; g->scanout_x = g->scanout_y = g->scanout_w = g->scanout_h = 0;
    g->scanout_has_visible = false; g->presented_valid = false;
    g->presented_w = g->presented_h = 0;
}
static void vgpu_notify_present(ocriscv_virtio_gpu_t *g, int min_y, int max_y) {
    if (!g->present_fn || !g->presented_valid || g->presented_w == 0 || g->presented_h == 0) return;
    int h = (int)g->presented_h;
    if (min_y < 0) min_y = 0;
    if (max_y >= h) max_y = h - 1;
    if (max_y < min_y) { min_y = 0; max_y = h - 1; }
    g->present_fn(g->present_user, g->presented, (int)g->presented_w, (int)g->presented_h, min_y, max_y);
    g->dirty = false;
}
static bool vgpu_scanout_nonzero(const gpu_resource_t *r, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    for (uint32_t row = 0; row < h; ++row) {
        const uint32_t *p = r->pixels + (size_t)(y + row) * r->width + x;
        for (uint32_t col = 0; col < w; ++col) if ((p[col] & 0x00FFFFFFU) != 0U) return true;
    }
    return false;
}
static void vgpu_snapshot_scanout(ocriscv_virtio_gpu_t *g, const gpu_resource_t *r) {
    uint32_t w = g->scanout_w, h = g->scanout_h;
    size_t n = (size_t)w * h;
    if (n == 0 || !r) return;
    uint32_t *buf = (uint32_t *)realloc(g->presented, n * sizeof(uint32_t));
    if (!buf) return;
    g->presented = buf;
    g->presented_w = w; g->presented_h = h; g->presented_valid = true;
    for (uint32_t row = 0; row < h; ++row) {
        const uint32_t *src = r->pixels + (size_t)(g->scanout_y + row) * r->width + g->scanout_x;
        memcpy(g->presented + (size_t)row * w, src, (size_t)w * sizeof(uint32_t));
        for (uint32_t c = 0; c < w; ++c) g->presented[(size_t)row * w + c] |= 0xFF000000U;
    }
}
static bool vgpu_read_backing(const gpu_resource_t *r, uint64_t off, uint8_t *dst, size_t len, ocriscv_machine_t *m) {
    if (!r->backing || r->backing_count == 0U) return false;
    size_t got = 0;
    uint64_t cur = off;
    for (uint32_t i = 0; i < r->backing_count && got < len; ++i) {
        uint64_t start = 0;
        for (uint32_t j = 0; j < i; ++j) start += r->backing[j].len;
        if (cur >= start + r->backing[i].len) continue;
        uint64_t local = cur - start;
        size_t take = (size_t)(r->backing[i].len - local);
        if (take > len - got) take = len - got;
        if (!ocriscv_ram_read(m, r->backing[i].addr + local, dst + got, take)) return false;
        got += take; cur += take;
    }
    if (got < len) memset(dst + got, 0, len - got);
    return got > 0;
}
static void vgpu_transfer_rect(ocriscv_virtio_gpu_t *g, gpu_resource_t *r, uint32_t rx, uint32_t ry,
                               uint32_t rw, uint32_t rh, uint64_t src_off) {
    bool is_rgba = (r->format == VGPU_FORMAT_R8G8B8A8 || r->format == VGPU_FORMAT_R8G8B8X8);
    bool is_argb = (r->format == VGPU_FORMAT_A8R8G8B8 || r->format == VGPU_FORMAT_X8R8G8B8);
    bool is_abgr = (r->format == VGPU_FORMAT_A8B8G8R8 || r->format == VGPU_FORMAT_X8B8G8R8);
    bool has_alpha = (r->format == VGPU_FORMAT_B8G8R8A8 || r->format == VGPU_FORMAT_A8R8G8B8 ||
                      r->format == VGPU_FORMAT_R8G8B8A8 || r->format == VGPU_FORMAT_A8B8G8R8);
    uint64_t stride = (uint64_t)r->width * 4ULL;
    uint8_t *rowbuf = (uint8_t *)malloc((size_t)rw * 4U);
    if (!rowbuf) return;
    for (uint32_t row = 0; row < rh; ++row) {
        if (!vgpu_read_backing(r, src_off + (uint64_t)row * stride, rowbuf, (size_t)rw * 4U, g->machine)) continue;
        uint32_t *dst = r->pixels + (size_t)(ry + row) * r->width + rx;
        for (uint32_t i = 0; i < rw; ++i) {
            uint8_t b0 = rowbuf[i*4+0], b1 = rowbuf[i*4+1], b2 = rowbuf[i*4+2], b3 = rowbuf[i*4+3];
            uint32_t argb;
            if (is_rgba) argb = ((uint32_t)(has_alpha ? b3 : 0xFFU) << 24) | ((uint32_t)b0 << 16) | ((uint32_t)b1 << 8) | b2;
            else if (is_argb) argb = ((uint32_t)(has_alpha ? b0 : 0xFFU) << 24) | ((uint32_t)b1 << 16) | ((uint32_t)b2 << 8) | b3;
            else if (is_abgr) argb = ((uint32_t)(has_alpha ? b0 : 0xFFU) << 24) | ((uint32_t)b3 << 16) | ((uint32_t)b2 << 8) | b1;
            else argb = ((uint32_t)(has_alpha ? b3 : 0xFFU) << 24) | ((uint32_t)b2 << 16) | ((uint32_t)b1 << 8) | b0;
            dst[i] = argb;
        }
    }
    free(rowbuf);
}
static gpu_resource_t *vgpu_find_cursor_resource(ocriscv_virtio_gpu_t *g, uint32_t id) {
    return id ? vgpu_find_resource(g, id) : NULL;
}
static void vgpu_snapshot_cursor(ocriscv_virtio_gpu_t *g, gpu_resource_t *r) {
    uint32_t cw = r->width > 64U ? 64U : r->width, ch = r->height > 64U ? 64U : r->height;
    uint32_t *px = (uint32_t *)realloc(g->cursor_pixels, (size_t)cw * ch * sizeof(uint32_t));
    if (!px) return;
    g->cursor_pixels = px; g->cursor_w = cw; g->cursor_h = ch;
    for (uint32_t row = 0; row < ch; ++row) memcpy(px + (size_t)row * cw, r->pixels + (size_t)row * r->width, (size_t)cw * 4U);
}
static size_t vgpu_build_response(uint8_t *resp, size_t cap, uint32_t type, const uint8_t *req, size_t req_len, size_t total_len) {
    if (total_len > cap) total_len = cap;
    memset(resp, 0, total_len);
    if (total_len >= 4) { resp[0] = (uint8_t)type; resp[1] = (uint8_t)(type >> 8); resp[2] = (uint8_t)(type >> 16); resp[3] = (uint8_t)(type >> 24); }
    if (req && req_len >= VGPU_CTRL_HDR_SIZE && total_len >= VGPU_CTRL_HDR_SIZE) {
        uint32_t flags = (uint32_t)req[4] | ((uint32_t)req[5] << 8) | ((uint32_t)req[6] << 16) | ((uint32_t)req[7] << 24);
        if (flags & VGPU_FLAG_FENCE) {
            uint32_t rf = VGPU_FLAG_FENCE;
            resp[4] = (uint8_t)rf; resp[5] = (uint8_t)(rf >> 8); resp[6] = (uint8_t)(rf >>16); resp[7] = (uint8_t)(rf >> 24);
            memcpy(resp + 8, req + 8, 8);
        }
        memcpy(resp + 16, req + 16, 4);
        resp[20] = req[20];
    }
    return total_len;
}
static uint32_t rd_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint64_t rd_le64(const uint8_t *p) { return (uint64_t)rd_le32(p) | ((uint64_t)rd_le32(p + 4) << 32); }
static void wr_le32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }

static size_t vgpu_dispatch(ocriscv_virtio_gpu_t *g, const uint8_t *req, size_t req_len,
                            uint8_t *resp, size_t resp_cap) {
    if (req_len < VGPU_CTRL_HDR_SIZE) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
    uint32_t cmd = rd_le32(req);
    if (cmd == VGPU_CMD_GET_DISPLAY_INFO) {
        g->total_display_queries++;
        size_t total = VGPU_CTRL_HDR_SIZE + 16U * 24U;
        vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_DISPLAY_INFO, req, req_len, total);
        if (total <= resp_cap) {
            uint8_t *p = resp + VGPU_CTRL_HDR_SIZE;
            wr_le32(p + 8, g->display_width); wr_le32(p + 12, g->display_height); wr_le32(p + 16, 1U);
        }
        return total;
    }
    if (cmd == VGPU_CMD_RESOURCE_CREATE_2D) {
        if (req_len < 40) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t id = rd_le32(req + 24), fmt = rd_le32(req + 28), w = rd_le32(req + 32), h = rd_le32(req + 36);
        if (id == 0 || vgpu_find_resource(g, id) != NULL) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_RESOURCE, req, req_len, VGPU_CTRL_HDR_SIZE);
        if (w == 0 || h == 0 || w > VGPU_MAX_DIM || h > VGPU_MAX_DIM || (uint64_t)w * h > VGPU_MAX_RESOURCE_PIXELS)
            return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t count = 0; for (uint32_t i = 0; i < VGPU_MAX_RESOURCES; ++i) if (g->resources[i]) count++;
        if (count >= VGPU_MAX_RESOURCES || g->total_allocated_pixels + (uint64_t)w * h > VGPU_MAX_TOTAL_PIXELS)
            return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_OUT_OF_MEMORY, req, req_len, VGPU_CTRL_HDR_SIZE);
        if (!vgpu_alloc_resource(g, id, fmt, w, h)) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_OUT_OF_MEMORY, req, req_len, VGPU_CTRL_HDR_SIZE);
        return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
    }
    if (cmd == VGPU_CMD_RESOURCE_UNREF) {
        if (req_len < 32) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t id = rd_le32(req + 24);
        gpu_resource_t *r = vgpu_find_resource(g, id);
        if (!r) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_RESOURCE, req, req_len, VGPU_CTRL_HDR_SIZE);
        if (g->scanout_res_id == id) vgpu_scanout_clear(g);
        if (g->cursor_res_id == id) { g->cursor_visible = false; g->cursor_res_id = 0; g->cursor_w = g->cursor_h = 0; }
        for (uint32_t i = 0; i < VGPU_MAX_RESOURCES; ++i) if (g->resources[i] == r) { g->resources[i] = NULL; break; }
        vgpu_free_resource(g, r);
        return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
    }
    if (cmd == VGPU_CMD_SET_SCANOUT) {
        if (req_len < 48) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t rx = rd_le32(req + 24), ry = rd_le32(req + 28), rw = rd_le32(req + 32), rh = rd_le32(req + 36);
        uint32_t scanout = rd_le32(req + 40), id = rd_le32(req + 44);
        if (scanout != 0) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_SCANOUT, req, req_len, VGPU_CTRL_HDR_SIZE);
        if (id == 0) { vgpu_scanout_clear(g); return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE); }
        gpu_resource_t *r = vgpu_find_resource(g, id);
        if (!r) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_RESOURCE, req, req_len, VGPU_CTRL_HDR_SIZE);
        if ((uint64_t)rx + rw > r->width || (uint64_t)ry + rh > r->height || rw == 0 || rh == 0)
            return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        g->scanout_res_id = id; g->scanout_x = rx; g->scanout_y = ry; g->scanout_w = rw; g->scanout_h = rh;
        if (r->has_transferred || vgpu_scanout_nonzero(r, rx, ry, rw, rh)) {
            vgpu_snapshot_scanout(g, r);
            g->scanout_has_visible = vgpu_scanout_nonzero(r, rx, ry, rw, rh);
            g->dirty = true; g->dirty_min_y = 0; g->dirty_max_y = (int)rh - 1;
            vgpu_notify_present(g, 0, (int)rh - 1);
        }
        return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
    }
    if (cmd == VGPU_CMD_RESOURCE_ATTACH_BACKING) {
        if (req_len < 32) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t id = rd_le32(req + 24), count = rd_le32(req + 28);
        gpu_resource_t *r = vgpu_find_resource(g, id);
        if (!r) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_RESOURCE, req, req_len, VGPU_CTRL_HDR_SIZE);
        if (count > VGPU_MAX_BACKING || (uint64_t)req_len < 32ULL + (uint64_t)count * 16ULL)
            return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        free(r->backing); r->backing = NULL; r->backing_count = 0; r->backing_cap = 0; r->backing_bytes = 0;
        if (count > 0U) {
            r->backing = (gpu_mem_entry_t *)calloc(count, sizeof(*r->backing));
            if (!r->backing) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_OUT_OF_MEMORY, req, req_len, VGPU_CTRL_HDR_SIZE);
            r->backing_cap = count;
            for (uint32_t i = 0; i < count; ++i) {
                const uint8_t *e = req + 32U + (size_t)i * 16U;
                uint64_t addr = rd_le64(e); uint32_t len = rd_le32(e + 8);
                if (len > 0U) { r->backing[r->backing_count].addr = addr; r->backing[r->backing_count].len = len; r->backing_count++; r->backing_bytes += len; }
            }
        }
        return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
    }
    if (cmd == VGPU_CMD_RESOURCE_DETACH_BACKING) {
        if (req_len < 32) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        gpu_resource_t *r = vgpu_find_resource(g, rd_le32(req + 24));
        if (!r) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_RESOURCE, req, req_len, VGPU_CTRL_HDR_SIZE);
        free(r->backing); r->backing = NULL; r->backing_count = r->backing_cap = 0; r->backing_bytes = 0;
        return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
    }
    if (cmd == VGPU_CMD_TRANSFER_TO_HOST_2D) {
        if (req_len < 56) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t rx = rd_le32(req + 24), ry = rd_le32(req + 28), rw = rd_le32(req + 32), rh = rd_le32(req + 36);
        uint64_t off = rd_le64(req + 40); uint32_t id = rd_le32(req + 48);
        gpu_resource_t *r = vgpu_find_resource(g, id);
        if (!r) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_RESOURCE, req, req_len, VGPU_CTRL_HDR_SIZE);
        if (!r->backing || r->backing_count == 0U || rw == 0 || rh == 0 ||
            (uint64_t)rx + rw > r->width || (uint64_t)ry + rh > r->height)
            return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        vgpu_transfer_rect(g, r, rx, ry, rw, rh, off);
        r->has_transferred = true;
        if (g->cursor_visible && id == g->cursor_res_id) {
            vgpu_snapshot_cursor(g, r);
            vgpu_notify_present(g, (int)g->cursor_y, (int)g->cursor_y + (int)g->cursor_h - 1);
        }
        return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
    }
    if (cmd == VGPU_CMD_RESOURCE_FLUSH) {
        if (req_len < 48) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t rx = rd_le32(req + 24), ry = rd_le32(req + 28), rw = rd_le32(req + 32), rh = rd_le32(req + 36);
        uint32_t id = rd_le32(req + 40);
        gpu_resource_t *r = vgpu_find_resource(g, id);
        if (!r) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_RESOURCE, req, req_len, VGPU_CTRL_HDR_SIZE);
        if ((uint64_t)rx + rw > r->width || (uint64_t)ry + rh > r->height)
            return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        g->total_flushes++;
        if (id == g->scanout_res_id && rw > 0 && rh > 0) {
            int ix0 = (int)(rx > g->scanout_x ? rx - g->scanout_x : 0);
            int iy0 = (int)(ry > g->scanout_y ? ry - g->scanout_y : 0);
            uint64_t rx1 = (uint64_t)rx + rw, ry1 = (uint64_t)ry + rh;
            uint64_t sx1 = (uint64_t)g->scanout_x + g->scanout_w, sy1 = (uint64_t)g->scanout_y + g->scanout_h;
            int ix1 = (int)((rx1 < sx1 ? rx1 : sx1) - g->scanout_x);
            int iy1 = (int)((ry1 < sy1 ? ry1 : sy1) - g->scanout_y);
            if (ix0 < ix1 && iy0 < iy1) {
                if (!g->presented_valid || g->presented_w != g->scanout_w || g->presented_h != g->scanout_h) {
                    vgpu_snapshot_scanout(g, r);
                    g->dirty = true; g->dirty_min_y = 0; g->dirty_max_y = (int)g->scanout_h - 1;
                } else {
                    for (int row = iy0; row < iy1; ++row) {
                        const uint32_t *src = r->pixels + (size_t)(g->scanout_y + (uint32_t)row) * r->width + g->scanout_x + (uint32_t)ix0;
                        uint32_t *dst = g->presented + (size_t)row * g->presented_w + (uint32_t)ix0;
                        for (int c = ix0; c < ix1; ++c) dst[c - ix0] = src[c - ix0] | 0xFF000000U;
                    }
                    g->dirty = true; g->dirty_min_y = iy0; g->dirty_max_y = iy1 - 1;
                }
                if (!g->scanout_has_visible && vgpu_scanout_nonzero(r, (uint32_t)(g->scanout_x + ix0), (uint32_t)(g->scanout_y + iy0),
                                                                    (uint32_t)(ix1 - ix0), (uint32_t)(iy1 - iy0)))
                    g->scanout_has_visible = true;
                if (g->scanout_has_visible) vgpu_notify_present(g, g->dirty_min_y, g->dirty_max_y);
            }
        }
        return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
    }
    if (cmd == VGPU_CMD_UPDATE_CURSOR || cmd == VGPU_CMD_MOVE_CURSOR) {
        if (req_len < 56) return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_INVALID_PARAM, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t scanout = rd_le32(req + 24);
        if (scanout != 0) return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
        uint32_t cx = rd_le32(req + 28), cy = rd_le32(req + 32), id = rd_le32(req + 40);
        uint32_t hx = rd_le32(req + 44), hy = rd_le32(req + 48);
        int min_y = 0x7fffffff, max_y = -1;
        if (g->cursor_visible && g->cursor_w > 0) { min_y = (int)g->cursor_y; max_y = (int)g->cursor_y + (int)g->cursor_h - 1; }
        if (cmd == VGPU_CMD_UPDATE_CURSOR) {
            g->cursor_x = cx; g->cursor_y = cy; g->cursor_hot_x = hx; g->cursor_hot_y = hy; g->cursor_res_id = id;
            gpu_resource_t *cr = vgpu_find_cursor_resource(g, id);
            if (cr) { vgpu_snapshot_cursor(g, cr); g->cursor_visible = true; }
            else { g->cursor_visible = false; g->cursor_w = g->cursor_h = 0; free(g->cursor_pixels); g->cursor_pixels = NULL; }
        } else { g->cursor_x = cx; g->cursor_y = cy; }
        if (g->cursor_visible && g->cursor_w > 0) {
            if ((int)g->cursor_y < min_y) min_y = (int)g->cursor_y;
            if ((int)(g->cursor_y + g->cursor_h - 1) > max_y) max_y = (int)(g->cursor_y + g->cursor_h - 1);
        }
        if (min_y <= max_y && g->presented_valid) vgpu_notify_present(g, min_y, max_y);
        return vgpu_build_response(resp, resp_cap, VGPU_RESP_OK_NODATA, req, req_len, VGPU_CTRL_HDR_SIZE);
    }
    return vgpu_build_response(resp, resp_cap, VGPU_RESP_ERR_UNSPEC, req, req_len, VGPU_CTRL_HDR_SIZE);
}

static size_t vgpu_chain_readable(ocriscv_machine_t *m, const ocriscv_vdesc_t *d, size_t n, uint8_t *out, size_t cap) {
    size_t total = 0;
    for (size_t i = 0; i < n; ++i) if ((d[i].flags & 2U) == 0U) total += d[i].len;
    if (total == 0 || total > 1024U * 1024U || total > cap) return 0;
    size_t pos = 0;
    for (size_t i = 0; i < n && pos < total; ++i) {
        if ((d[i].flags & 2U) != 0U) continue;
        size_t take = d[i].len < total - pos ? d[i].len : total - pos;
        if (!ocriscv_ram_read(m, d[i].addr, out + pos, take)) return 0;
        pos += take;
    }
    return total;
}
static uint32_t vgpu_chain_writeable(ocriscv_machine_t *m, const ocriscv_vdesc_t *d, size_t n, const uint8_t *src, uint32_t len) {
    uint32_t pos = 0;
    for (size_t i = 0; i < n && pos < len; ++i) {
        if ((d[i].flags & 2U) == 0U || d[i].len == 0U) continue;
        uint32_t take = d[i].len < len - pos ? d[i].len : len - pos;
        ocriscv_ram_write(m, d[i].addr, src + pos, take);
        pos += take;
    }
    return pos;
}
static void vgpu_process_queue(ocriscv_virtio_gpu_t *g, uint32_t qidx) {
    if (qidx >= VGPU_NUM_QUEUES) return;
    ocriscv_vqueue_t *q = &g->queues[qidx];
    if (!q->ready || q->num == 0U) return;
    bool any = false;
    uint32_t maxit = q->num ? q->num : 1U;
    uint8_t *req = (uint8_t *)malloc(1024U * 1024U + 16U);
    if (!req) return;
    uint8_t resp[VGPU_CTRL_HDR_SIZE + 16U * 24U];
    for (uint32_t it = 0; it < maxit; ++it) {
        uint32_t head = 0;
        if (!ovq_next_avail(g->machine, q, &head)) break;
        ocriscv_vdesc_t descs[256];
        size_t n = ovq_fetch_chain(g->machine, q, head, descs, 256U);
        size_t req_len = vgpu_chain_readable(g->machine, descs, n, req, 1024U * 1024U + 16U);
        size_t resp_len = vgpu_dispatch(g, req, req_len, resp, sizeof(resp));
        uint32_t written = vgpu_chain_writeable(g->machine, descs, n, resp, (uint32_t)resp_len);
        ovq_push_used(g->machine, q, head, written);
        any = true;
    }
    free(req);
    if (any) { g->irq_status |= 1U; vgpu_update_irq(g); }
}
static void vgpu_reset_internal(ocriscv_virtio_gpu_t *g, bool clear_metrics) {
    g->status = 0; g->dev_feat_sel = 0; g->drv_feat = 0; g->drv_feat_sel = 0; g->queue_sel = 0;
    g->irq_status = 0; g->events_read = 0;
    for (uint32_t i = 0; i < VGPU_MAX_RESOURCES; ++i) if (g->resources[i]) { vgpu_free_resource(g, g->resources[i]); g->resources[i] = NULL; }
    g->total_allocated_pixels = 0;
    vgpu_scanout_clear(g);
    free(g->presented); g->presented = NULL;
    g->cursor_visible = false; g->cursor_res_id = 0; g->cursor_w = g->cursor_h = 0;
    free(g->cursor_pixels); g->cursor_pixels = NULL;
    memset(g->queues, 0, sizeof(g->queues));
    if (clear_metrics) { g->total_display_queries = 0; g->total_flushes = 0; }
    vgpu_update_irq(g);
}
static uint8_t vgpu_config_byte(const ocriscv_virtio_gpu_t *g, int off) {
    if (off < 0 || off >= 16) return 0;
    uint32_t word = (off >> 2) == 0 ? g->events_read : ((off >> 2) == 2 ? 1U : 0U);
    return (uint8_t)((word >> ((off & 3) * 8)) & 0xFFU);
}
static uint64_t vgpu_read(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_virtio_gpu_t *g = (ocriscv_virtio_gpu_t *)ctx;
    if (width == 1U) {
        if (off >= 0x100ULL) return vgpu_config_byte(g, (int)(off - 0x100ULL));
        return ((uint32_t)vgpu_read(ctx, off & ~3ULL, 4U) >> ((off & 3ULL) * 8ULL)) & 0xFFU;
    }
    if (width == 2U) {
        if (off >= 0x100ULL) { int b=(int)(off-0x100ULL); return (uint32_t)vgpu_config_byte(g,b)|((uint32_t)vgpu_config_byte(g,b+1)<<8); }
        return ((uint32_t)vgpu_read(ctx, off & ~3ULL, 4U) >> ((off & 2ULL) * 8ULL)) & 0xFFFFU;
    }
    if (width == 8U) return (vgpu_read(ctx, off, 4U) & 0xFFFFFFFFULL) | ((vgpu_read(ctx, off + 4, 4U) & 0xFFFFFFFFULL) << 32);
    if (off >= 0x100ULL) {
        int b = (int)(off - 0x100ULL);
        return (uint64_t)vgpu_config_byte(g,b)|((uint64_t)vgpu_config_byte(g,b+1)<<8)|
               ((uint64_t)vgpu_config_byte(g,b+2)<<16)|((uint64_t)vgpu_config_byte(g,b+3)<<24);
    }
    ocriscv_vqueue_t *q = g->queue_sel < VGPU_NUM_QUEUES ? &g->queues[g->queue_sel] : NULL;
    switch (off) {
    case 0x000: return VGPU_MAGIC;
    case 0x004: return 2U;
    case 0x008: return VGPU_DEVICE_ID;
    case 0x00C: return VGPU_VENDOR;
    case 0x010: return g->dev_feat_sel == 0 ? (uint32_t)VGPU_F_VERSION_1 : (g->dev_feat_sel == 1 ? (uint32_t)(VGPU_F_VERSION_1 >> 32) : 0U);
    case 0x034: return q ? VGPU_QUEUE_NUM_MAX : 0U;
    case 0x044: return (q && q->ready) ? 1U : 0U;
    case 0x060: return g->irq_status;
    case 0x070: return g->status;
    case 0x080: return q ? (uint32_t)q->desc_addr : 0U;
    case 0x084: return q ? (uint32_t)(q->desc_addr >> 32) : 0U;
    case 0x090: return q ? (uint32_t)q->avail_addr : 0U;
    case 0x094: return q ? (uint32_t)(q->avail_addr >> 32) : 0U;
    case 0x0A0: return q ? (uint32_t)q->used_addr : 0U;
    case 0x0A4: return q ? (uint32_t)(q->used_addr >> 32) : 0U;
    case 0x0B0: case 0x0B4: return 0xFFFFFFFFU;
    case 0x0FC: return g->cfg_gen;
    default: return 0U;
    }
}
static void vgpu_write(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_virtio_gpu_t *g = (ocriscv_virtio_gpu_t *)ctx;
    if (width == 1U) {
        if (off >= 0x104ULL && off < 0x108ULL) { g->events_read &= ~((uint32_t)(value & 0xFFU) << ((off - 0x104ULL) * 8U)); return; }
        if (off < 0x100ULL) vgpu_write(ctx, off & ~3ULL, 4U, (uint32_t)(value & 0xFFU));
        return;
    }
    if (width == 2U) {
        if (off >= 0x104ULL && off < 0x108ULL) { g->events_read &= ~((uint32_t)(value & 0xFFFFU) << ((off - 0x104ULL) * 8U)); return; }
        if (off < 0x100ULL) vgpu_write(ctx, off & ~3ULL, 4U, (uint32_t)(value & 0xFFFFU));
        return;
    }
    if (width == 8U) { vgpu_write(ctx, off, 4U, value); vgpu_write(ctx, off + 4, 4U, value >> 32); return; }
    if (width != 4U) return;
    uint32_t v = (uint32_t)value;
    if (off == 0x104ULL) { g->events_read &= ~v; return; }
    ocriscv_vqueue_t *q = g->queue_sel < VGPU_NUM_QUEUES ? &g->queues[g->queue_sel] : NULL;
    switch (off) {
    case 0x014: g->dev_feat_sel = v; break;
    case 0x020: if (g->drv_feat_sel == 0) g->drv_feat = (g->drv_feat & 0xFFFFFFFF00000000ULL) | v; else if (g->drv_feat_sel == 1) g->drv_feat = (g->drv_feat & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x024: g->drv_feat_sel = v; break;
    case 0x030: g->queue_sel = v; break;
    case 0x038: if (q) q->num = v < VGPU_QUEUE_NUM_MAX ? v : VGPU_QUEUE_NUM_MAX; break;
    case 0x044: if (q) { q->ready = v != 0; if (q->ready && q->num == 0U) q->num = VGPU_QUEUE_NUM_MAX; else if (!q->ready) { q->last_avail_idx = 0; q->last_used_idx = 0; } } break;
    case 0x050: vgpu_process_queue(g, v); break;
    case 0x064: g->irq_status &= ~v; vgpu_update_irq(g); break;
    case 0x070: if (v == 0U) vgpu_reset_internal(g, false); else g->status = v; break;
    case 0x080: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x084: if (q) q->desc_addr = (q->desc_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x090: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x094: if (q) q->avail_addr = (q->avail_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x0A0: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFF00000000ULL) | v; break;
    case 0x0A4: if (q) q->used_addr = (q->used_addr & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    default: break;
    }
}
static void vgpu_reset_op(void *ctx) { vgpu_reset_internal((ocriscv_virtio_gpu_t *)ctx, true); }
static const ocriscv_device_ops_t k_vgpu_ops = { .read = vgpu_read, .write = vgpu_write, .reset = vgpu_reset_op, .tick = NULL };
ocriscv_virtio_gpu_t *ocriscv_virtio_gpu_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                int irq, uint64_t base_addr, uint32_t width, uint32_t height) {
    ocriscv_virtio_gpu_t *g = (ocriscv_virtio_gpu_t *)calloc(1, sizeof(*g));
    if (!g) return NULL;
    g->machine = machine; g->plic = plic; g->irq = irq;
    g->display_width = width ? width : 800; g->display_height = height ? height : 600;
    g->dev.ops = &k_vgpu_ops; g->dev.ctx = g; g->dev.base = base_addr;
    g->dev.size = 0x1000ULL; g->dev.name = "virtio-gpu";
    return g;
}
void ocriscv_virtio_gpu_destroy(ocriscv_virtio_gpu_t *g) {
    if (!g) return;
    vgpu_reset_internal(g, true);
    free(g);
}
ocriscv_device_t *ocriscv_virtio_gpu_device(ocriscv_virtio_gpu_t *g) { return g ? &g->dev : NULL; }
void ocriscv_virtio_gpu_set_present_callback(ocriscv_virtio_gpu_t *g, ocriscv_fb_present_fn fn, void *user) {
    if (g) { g->present_fn = fn; g->present_user = user; }
}
void ocriscv_virtio_gpu_set_display_size(ocriscv_virtio_gpu_t *g, uint32_t width, uint32_t height) {
    if (!g) return;
    g->display_width = width; g->display_height = height; g->cfg_gen++;
    if (g->status & 4U) { g->events_read |= VGPU_EVENT_DISPLAY; g->irq_status |= 2U; vgpu_update_irq(g); }
}
uint32_t ocriscv_virtio_gpu_display_width(const ocriscv_virtio_gpu_t *g) { return g ? g->display_width : 0U; }
uint32_t ocriscv_virtio_gpu_display_height(const ocriscv_virtio_gpu_t *g) { return g ? g->display_height : 0U; }
bool ocriscv_virtio_gpu_driver_ready(const ocriscv_virtio_gpu_t *g) {
    return g && (g->status & 4U) && g->queues[VGPU_QUEUE_CONTROL].ready && g->queues[VGPU_QUEUE_CONTROL].num > 0U;
}
bool ocriscv_virtio_gpu_has_active_scanout(const ocriscv_virtio_gpu_t *g) {
    return g && g->scanout_res_id != 0U && g->scanout_w > 0U && g->scanout_h > 0U;
}
bool ocriscv_virtio_gpu_has_visible_scanout(const ocriscv_virtio_gpu_t *g) {
    return g && g->scanout_has_visible;
}
bool ocriscv_virtio_gpu_get_scanout_pixel(const ocriscv_virtio_gpu_t *g, uint32_t x, uint32_t y, uint32_t *out) {
    if (!g || !out || !g->presented_valid || x >= g->presented_w || y >= g->presented_h) return false;
    *out = g->presented[(size_t)y * g->presented_w + x];
    return true;
}
uint32_t ocriscv_virtio_gpu_scanout_width(const ocriscv_virtio_gpu_t *g) {
    return g && g->presented_valid ? g->presented_w : 0U;
}
uint32_t ocriscv_virtio_gpu_scanout_height(const ocriscv_virtio_gpu_t *g) {
    return g && g->presented_valid ? g->presented_h : 0U;
}
const uint32_t *ocriscv_virtio_gpu_presented_pixels(const ocriscv_virtio_gpu_t *g) {
    return g && g->presented_valid ? g->presented : NULL;
}
uint32_t ocriscv_virtio_gpu_total_flushes(const ocriscv_virtio_gpu_t *g) { return g ? g->total_flushes : 0U; }
uint32_t ocriscv_virtio_gpu_total_display_queries(const ocriscv_virtio_gpu_t *g) { return g ? g->total_display_queries : 0U; }

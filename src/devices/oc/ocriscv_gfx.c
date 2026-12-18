/* Pure-C 2D graphics accelerator MMIO device + VirtIO OCG1 graphics channel. */
#include "ocriscv_multiport_internal.h"
#include "ocriscv_gfx_font.h"
#include <limits.h>
#include <stdlib.h>
#include <string.h>

#define GFX_TILE 32
#define GFX_MIN_DIM 64
#define GFX_MAX_W 1920
#define GFX_MAX_H 1200
#define GFX_DEFAULT_W 1280
#define GFX_DEFAULT_H 960
#define GFX_MAX_PIXELS (GFX_MAX_W * GFX_MAX_H)
#define GFX_STATUS_READY (1U << 0)
#define GFX_STATUS_ACTIVE (1U << 1)
#define GFX_STATUS_TURBO (1U << 2)
#define GFX_STATUS_CURSOR (1U << 3)
#define GFX_STATUS_IRQ (1U << 4)
#define GFX_IRQ_PRESENT_DONE (1U << 0)
#define GFX_REG_MAGIC 0x000ULL
#define GFX_REG_VERSION 0x004ULL
#define GFX_REG_CAPS 0x008ULL
#define GFX_REG_STATUS 0x00CULL
#define GFX_REG_WIDTH 0x010ULL
#define GFX_REG_HEIGHT 0x014ULL
#define GFX_REG_FRAME_LO 0x018ULL
#define GFX_REG_FRAME_HI 0x01CULL
#define GFX_REG_IRQ_ENABLE 0x020ULL
#define GFX_REG_IRQ_STATUS 0x024ULL
#define GFX_REG_LAST_ERROR 0x028ULL
#define GFX_REG_LAST_DIRTY 0x02CULL
#define GFX_REG_ARG0 0x030ULL
#define GFX_REG_ARG7 0x04CULL
#define GFX_REG_DMA_LO 0x050ULL
#define GFX_REG_DMA_HI 0x054ULL
#define GFX_REG_CMD 0x058ULL
#define GFX_REG_TILES_SKIPPED 0x05CULL
#define GFX_HEADER_BYTES 16U

struct ocriscv_gfx_accel {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    int width, height, tiles_x, tiles_y, total_tiles;
    uint32_t *back, *front;
    uint32_t *presented;
    uint8_t *back_dirty, *front_dirty;
    bool front_full_dirty;
    uint64_t frame_count, total_draw_ops, total_tiles_flipped, total_tiles_skipped;
    int last_dirty_tiles, last_skipped_tiles;
    bool has_presented, turbo_mode, hardware_enabled;
    bool cursor_visible;
    int cursor_x, cursor_y, cursor_w, cursor_h, cursor_hot_x, cursor_hot_y;
    uint32_t *cursor_pixels;
    uint32_t irq_enable, irq_status;
    int32_t last_error;
    uint32_t args[8];
    uint64_t dma_addr;
    ocriscv_fb_present_fn present_cb;
    void *present_user;
};
static int gfx_clamp_dim(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
static int gfx_blend_pixel(uint32_t bg, uint32_t fg) {
    uint32_t a = (fg >> 24) & 0xFFU;
    if (a == 0U) return (int)bg;
    if (a == 255U) return (int)(0xFF000000U | (fg & 0x00FFFFFFU));
    uint32_t inv = 255U - a;
    uint32_t r = (((fg >> 16) & 0xFFU) * a + ((bg >> 16) & 0xFFU) * inv + 127U) / 255U;
    uint32_t g = (((fg >> 8) & 0xFFU) * a + ((bg >> 8) & 0xFFU) * inv + 127U) / 255U;
    uint32_t b = ((fg & 0xFFU) * a + (bg & 0xFFU) * inv + 127U) / 255U;
    return (int)(0xFF000000U | (r << 16) | (g << 8) | b);
}
static void gfx_mark_tile(ocriscv_gfx_accel_t *g, int tx, int ty, bool front) {
    if (tx < 0 || tx >= g->tiles_x || ty < 0 || ty >= g->tiles_y) return;
    if (front) g->front_dirty[ty * g->tiles_x + tx] = 1;
    else g->back_dirty[ty * g->tiles_x + tx] = 1;
}
static void gfx_mark_back_rect(ocriscv_gfx_accel_t *g, int x0, int y0, int x1, int y1) {
    if (x0 >= x1 || y0 >= y1) return;
    int tx0 = x0 >> 5, tx1 = (x1 - 1) >> 5, ty0 = y0 >> 5, ty1 = (y1 - 1) >> 5;
    for (int ty = ty0; ty <= ty1; ++ty) for (int tx = tx0; tx <= tx1; ++tx) gfx_mark_tile(g, tx, ty, false);
}
static void gfx_mark_front_rect(ocriscv_gfx_accel_t *g, int x0, int y0, int x1, int y1) {
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > g->width) x1 = g->width;
    if (y1 > g->height) y1 = g->height;
    if (x0 >= x1 || y0 >= y1) return;
    int tx0 = x0 >> 5, tx1 = (x1 - 1) >> 5, ty0 = y0 >> 5, ty1 = (y1 - 1) >> 5;
    for (int ty = ty0; ty <= ty1; ++ty) for (int tx = tx0; tx <= tx1; ++tx) gfx_mark_tile(g, tx, ty, true);
}
static void gfx_update_irq(ocriscv_gfx_accel_t *g) {
    if (g->plic) ocriscv_plic_set_irq_level(g->plic, g->irq, g->irq_status != 0);
}
static bool gfx_alloc_buffers(ocriscv_gfx_accel_t *g, int w, int h) {
    w = gfx_clamp_dim(w, GFX_MIN_DIM, GFX_MAX_W);
    h = gfx_clamp_dim(h, GFX_MIN_DIM, GFX_MAX_H);
    if ((int64_t)w * (int64_t)h > GFX_MAX_PIXELS) { w = GFX_DEFAULT_W; h = GFX_DEFAULT_H; }
    size_t npix = (size_t)w * (size_t)h;
    uint32_t *back = (uint32_t *)malloc(npix * sizeof(uint32_t));
    uint32_t *front = (uint32_t *)malloc(npix * sizeof(uint32_t));
    int tx = (w + GFX_TILE - 1) / GFX_TILE, ty = (h + GFX_TILE - 1) / GFX_TILE;
    int total = tx * ty;
    uint8_t *bd = (uint8_t *)calloc((size_t)total, 1);
    uint8_t *fd = (uint8_t *)calloc((size_t)total, 1);
    uint32_t *pres = (uint32_t *)malloc(npix * sizeof(uint32_t));
    if (!back || !front || !bd || !fd || !pres) { free(back); free(front); free(bd); free(fd); free(pres); return false; }
    for (size_t i = 0; i < npix; ++i) { back[i] = 0xFF000000U; front[i] = 0xFF000000U; }
    free(g->back); free(g->front); free(g->back_dirty); free(g->front_dirty); free(g->presented);
    g->back = back; g->front = front; g->back_dirty = bd; g->front_dirty = fd; g->presented = pres;
    g->width = w; g->height = h; g->tiles_x = tx; g->tiles_y = ty; g->total_tiles = total;
    g->front_full_dirty = g->has_presented;
    return true;
}
static void gfx_composite_cursor(ocriscv_gfx_accel_t *g, uint32_t *dst, int min_y, int max_y) {
    if (!g->cursor_visible || !g->cursor_pixels || g->cursor_w <= 0 || g->cursor_h <= 0) return;
    int ox = g->cursor_x - g->cursor_hot_x, oy = g->cursor_y - g->cursor_hot_y;
    int x0 = ox < 0 ? 0 : ox, y0 = oy < 0 ? 0 : oy;
    int x1 = ox + g->cursor_w > g->width ? g->width : ox + g->cursor_w;
    int y1 = oy + g->cursor_h > g->height ? g->height : oy + g->cursor_h;
    if (y0 < min_y) y0 = min_y;
    if (y1 > max_y + 1) y1 = max_y + 1;
    if (x0 >= x1 || y0 >= y1) return;
    for (int sy = y0; sy < y1; ++sy) {
        int cy = sy - oy;
        for (int sx = x0; sx < x1; ++sx) {
            uint32_t argb = g->cursor_pixels[(size_t)cy * g->cursor_w + (sx - ox)];
            uint32_t a = (argb >> 24) & 0xFFU;
            if (a == 0U) continue;
            uint32_t idx = (uint32_t)sy * (uint32_t)g->width + (uint32_t)sx;
            dst[idx] = a == 255U ? (0xFF000000U | (argb & 0x00FFFFFFU)) : (uint32_t)gfx_blend_pixel(dst[idx], argb);
        }
    }
}
static void gfx_notify_present(ocriscv_gfx_accel_t *g, int min_y, int max_y) {
    if (!g->present_cb || !g->has_presented) return;
    if (min_y < 0) min_y = 0;
    if (max_y >= g->height) max_y = g->height - 1;
    if (max_y < min_y) { min_y = 0; max_y = g->height - 1; }
    size_t npix = (size_t)g->width * (size_t)g->height;
    memcpy(g->presented, g->front, npix * sizeof(uint32_t));
    gfx_composite_cursor(g, g->presented, min_y, max_y);
    g->present_cb(g->present_user, g->presented, g->width, g->height, min_y, max_y);
}
static void gfx_execute_mmio_cmd(ocriscv_gfx_accel_t *g, uint32_t opcode) {
    switch (opcode) {
    case OCRISCV_GFX_OP_GET_INFO:
        g->args[0] = (uint32_t)g->width; g->args[1] = (uint32_t)g->height; g->args[2] = OCRISCV_GFX_CAPS_ALL;
        g->args[3] = (uint32_t)g->frame_count; g->args[4] = (uint32_t)(g->frame_count >> 32);
        g->args[5] = g->turbo_mode ? 1U : 0U; g->last_error = OCRISCV_GFX_ERR_OK; break;
    case OCRISCV_GFX_OP_CLEAR: ocriscv_gfx_accel_clear(g, g->args[0]); g->last_error = OCRISCV_GFX_ERR_OK; break;
    case OCRISCV_GFX_OP_FILL_RECT: ocriscv_gfx_accel_fill_rect(g, (int)g->args[0], (int)g->args[1], (int)g->args[2], (int)g->args[3], g->args[4], g->args[5] != 0); g->last_error = OCRISCV_GFX_ERR_OK; break;
    case OCRISCV_GFX_OP_COPY_RECT: ocriscv_gfx_accel_copy_rect(g, (int)g->args[0], (int)g->args[1], (int)g->args[2], (int)g->args[3], (int)g->args[4], (int)g->args[5]); g->last_error = OCRISCV_GFX_ERR_OK; break;
    case OCRISCV_GFX_OP_DRAW_LINE: ocriscv_gfx_accel_draw_line(g, (int)g->args[0], (int)g->args[1], (int)g->args[2], (int)g->args[3], g->args[4], g->args[5] != 0); g->last_error = OCRISCV_GFX_ERR_OK; break;
    case OCRISCV_GFX_OP_BLIT_RGBA: {
        int dstx = (int)g->args[0], dsty = (int)g->args[1], w = (int)g->args[2], h = (int)g->args[3];
        int stride = (int)g->args[4], fmt = (int)g->args[5];
        int bpp = fmt <= 3 ? 4 : (fmt == 4 ? 2 : (fmt == 5 ? 3 : -1));
        if (w <= 0 || h <= 0 || bpp <= 0) { g->last_error = OCRISCV_GFX_ERR_BAD_PAYLOAD; break; }
        int64_t min_stride = (int64_t)w * bpp; int64_t row_stride = stride <= 0 ? min_stride : stride;
        if (row_stride < min_stride || row_stride > INT_MAX) { g->last_error = OCRISCV_GFX_ERR_BAD_PAYLOAD; break; }
        int64_t total = (int64_t)(h - 1) * row_stride + min_stride;
        if (total <= 0 || total > (int64_t)OCRISCV_GFX_MAX_PAYLOAD_BYTES) { g->last_error = OCRISCV_GFX_ERR_TOO_LARGE; break; }
        uint8_t *buf = (uint8_t *)malloc((size_t)total);
        if (!buf) { g->last_error = OCRISCV_GFX_ERR_DMA_FAULT; break; }
        if (!ocriscv_ram_read(g->machine, g->dma_addr, buf, (size_t)total)) { free(buf); g->last_error = OCRISCV_GFX_ERR_DMA_FAULT; break; }
        g->last_error = ocriscv_gfx_accel_blit_pixels(g, dstx, dsty, w, h, (int)row_stride, fmt, buf, (int)total);
        free(buf); break;
    }
    case OCRISCV_GFX_OP_DRAW_TEXT: {
        int x = (int)g->args[0], y = (int)g->args[1]; uint32_t fg = g->args[2], bg = g->args[3]; int scale = (int)g->args[4];
        uint32_t len = g->args[5];
        if (len == 0 || len > 4096) { g->last_error = OCRISCV_GFX_ERR_BAD_PAYLOAD; break; }
        char *buf = (char *)malloc(len + 1U);
        if (!buf) { g->last_error = OCRISCV_GFX_ERR_DMA_FAULT; break; }
        if (!ocriscv_ram_read(g->machine, g->dma_addr, buf, len)) { free(buf); g->last_error = OCRISCV_GFX_ERR_DMA_FAULT; break; }
        buf[len] = 0;
        ocriscv_gfx_accel_draw_text(g, x, y, fg, bg, scale, buf);
        free(buf); g->last_error = OCRISCV_GFX_ERR_OK; break;
    }
    case OCRISCV_GFX_OP_SET_CURSOR: {
        bool vis = g->args[0] != 0; int cx = (int)g->args[1], cy = (int)g->args[2], cw = (int)g->args[3], ch = (int)g->args[4];
        int hx = (int)g->args[5], hy = (int)g->args[6];
        uint32_t *pix = NULL;
        if (cw > 0 && ch > 0) {
            if (cw > OCRISCV_GFX_MAX_CURSOR_SIZE || ch > OCRISCV_GFX_MAX_CURSOR_SIZE) { g->last_error = OCRISCV_GFX_ERR_OUT_OF_RANGE; break; }
            size_t bytes = (size_t)cw * (size_t)ch * 4U;
            uint8_t *buf = (uint8_t *)malloc(bytes);
            if (!buf) { g->last_error = OCRISCV_GFX_ERR_DMA_FAULT; break; }
            if (!ocriscv_ram_read(g->machine, g->dma_addr, buf, bytes)) { free(buf); g->last_error = OCRISCV_GFX_ERR_DMA_FAULT; break; }
            pix = (uint32_t *)malloc((size_t)cw * (size_t)ch * sizeof(uint32_t));
            if (!pix) { free(buf); g->last_error = OCRISCV_GFX_ERR_DMA_FAULT; break; }
            for (size_t i = 0; i < (size_t)cw * (size_t)ch; ++i) pix[i] = (uint32_t)buf[i*4] | ((uint32_t)buf[i*4+1]<<8) | ((uint32_t)buf[i*4+2]<<16) | ((uint32_t)buf[i*4+3]<<24);
            free(buf);
        }
        g->last_error = ocriscv_gfx_accel_set_cursor(g, vis, cx, cy, cw, ch, hx, hy, pix);
        free(pix); break;
    }
    case OCRISCV_GFX_OP_PRESENT: ocriscv_gfx_accel_present(g, g->args[0] != 0); g->last_error = OCRISCV_GFX_ERR_OK; break;
    default: g->last_error = OCRISCV_GFX_ERR_INVALID_OP; break;
    }
}
static uint64_t gfx_read32(ocriscv_gfx_accel_t *g, uint64_t off) {
    if (!g->hardware_enabled) return 0U;
    if (off == GFX_REG_MAGIC) return OCRISCV_GFX_MAGIC_OCG1;
    if (off == GFX_REG_VERSION) return (uint64_t)OCRISCV_GFX_PROTOCOL_VERSION << 16;
    if (off == GFX_REG_CAPS) return OCRISCV_GFX_CAPS_ALL;
    if (off == GFX_REG_STATUS) {
        uint32_t st = GFX_STATUS_READY;
        if (g->has_presented) st |= GFX_STATUS_ACTIVE;
        if (g->turbo_mode) st |= GFX_STATUS_TURBO;
        if (g->cursor_visible) st |= GFX_STATUS_CURSOR;
        if (g->irq_status) st |= GFX_STATUS_IRQ;
        return st;
    }
    if (off == GFX_REG_WIDTH) return (uint32_t)g->width;
    if (off == GFX_REG_HEIGHT) return (uint32_t)g->height;
    if (off == GFX_REG_FRAME_LO) return (uint32_t)g->frame_count;
    if (off == GFX_REG_FRAME_HI) return (uint32_t)(g->frame_count >> 32);
    if (off == GFX_REG_IRQ_ENABLE) return g->irq_enable;
    if (off == GFX_REG_IRQ_STATUS) return g->irq_status;
    if (off == GFX_REG_LAST_ERROR) return (uint32_t)g->last_error;
    if (off == GFX_REG_LAST_DIRTY) return (uint32_t)g->last_dirty_tiles;
    if (off >= GFX_REG_ARG0 && off <= GFX_REG_ARG7 && (off & 3ULL) == 0ULL) return g->args[(off - GFX_REG_ARG0) >> 2];
    if (off == GFX_REG_DMA_LO) return (uint32_t)g->dma_addr;
    if (off == GFX_REG_DMA_HI) return (uint32_t)(g->dma_addr >> 32);
    if (off == GFX_REG_TILES_SKIPPED) return (uint32_t)g->total_tiles_skipped;
    return 0U;
}
static uint64_t gfx_read_op(void *ctx, uint64_t off, uint32_t width) {
    ocriscv_gfx_accel_t *g = (ocriscv_gfx_accel_t *)ctx;
    if (width == 4U && (off & 3ULL) == 0ULL) return gfx_read32(g, off);
    if (width == 8U) return (gfx_read_op(ctx, off, 4U) & 0xFFFFFFFFULL) | ((gfx_read_op(ctx, off + 4, 4U) & 0xFFFFFFFFULL) << 32);
    uint64_t res = 0;
    for (uint32_t i = 0; i < width; ++i) {
        uint64_t a = off + i;
        uint32_t w = (uint32_t)gfx_read32(g, a & ~3ULL);
        res |= (uint64_t)((w >> ((a & 3ULL) * 8ULL)) & 0xFFU) << (i * 8U);
    }
    return res;
}
static void gfx_write32(ocriscv_gfx_accel_t *g, uint64_t off, uint32_t value) {
    if (!g->hardware_enabled) { g->last_error = OCRISCV_GFX_ERR_INVALID_OP; return; }
    if (off == GFX_REG_IRQ_ENABLE) { g->irq_enable = value & GFX_IRQ_PRESENT_DONE; return; }
    if (off == GFX_REG_IRQ_STATUS) { g->irq_status &= ~value; gfx_update_irq(g); return; }
    if (off >= GFX_REG_ARG0 && off <= GFX_REG_ARG7 && (off & 3ULL) == 0ULL) { g->args[(off - GFX_REG_ARG0) >> 2] = value; return; }
    if (off == GFX_REG_DMA_LO) { g->dma_addr = (g->dma_addr & 0xFFFFFFFF00000000ULL) | value; return; }
    if (off == GFX_REG_DMA_HI) { g->dma_addr = (g->dma_addr & 0xFFFFFFFFULL) | ((uint64_t)value << 32); return; }
    if (off == GFX_REG_CMD) gfx_execute_mmio_cmd(g, value);
}
static void gfx_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    ocriscv_gfx_accel_t *g = (ocriscv_gfx_accel_t *)ctx;
    if (width == 8U) { gfx_write32(g, off, (uint32_t)value); gfx_write32(g, off + 4, (uint32_t)(value >> 32)); return; }
    if (width == 4U) { gfx_write32(g, off, (uint32_t)value); return; }
    if (width == 1U || width == 2U) {
        uint32_t mask = width == 1U ? 0xFFU : 0xFFFFU;
        gfx_write32(g, off & ~3ULL, (uint32_t)value & mask);
    }
}
static void gfx_reset_op(void *ctx) {
    ocriscv_gfx_accel_t *g = (ocriscv_gfx_accel_t *)ctx;
    size_t npix = (size_t)g->width * (size_t)g->height;
    for (size_t i = 0; i < npix; ++i) { g->back[i] = 0xFF000000U; g->front[i] = 0xFF000000U; }
    memset(g->back_dirty, 0, (size_t)g->total_tiles);
    memset(g->front_dirty, 0, (size_t)g->total_tiles);
    g->front_full_dirty = false; g->frame_count = 0; g->total_draw_ops = 0;
    g->total_tiles_flipped = 0; g->total_tiles_skipped = 0;
    g->last_dirty_tiles = 0; g->last_skipped_tiles = 0; g->has_presented = false;
    g->cursor_visible = false; g->cursor_x = g->cursor_y = g->cursor_w = g->cursor_h = g->cursor_hot_x = g->cursor_hot_y = 0;
    free(g->cursor_pixels); g->cursor_pixels = NULL;
    g->irq_enable = 0; g->irq_status = 0; g->last_error = OCRISCV_GFX_ERR_OK;
    memset(g->args, 0, sizeof(g->args)); g->dma_addr = 0;
    gfx_update_irq(g);
}
static const ocriscv_device_ops_t k_gfx_ops = { .read = gfx_read_op, .write = gfx_write_op, .reset = gfx_reset_op, .tick = NULL };
ocriscv_gfx_accel_t *ocriscv_gfx_accel_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                               int irq, uint64_t base_addr, int width, int height) {
    ocriscv_gfx_accel_t *g = (ocriscv_gfx_accel_t *)calloc(1, sizeof(*g));
    if (!g) return NULL;
    g->machine = machine; g->plic = plic; g->irq = irq; g->turbo_mode = true; g->hardware_enabled = true;
    if (!gfx_alloc_buffers(g, width, height)) { free(g); return NULL; }
    g->dev.ops = &k_gfx_ops; g->dev.ctx = g; g->dev.base = base_addr;
    g->dev.size = 0x1000ULL; g->dev.name = "gfx-accel";
    return g;
}
void ocriscv_gfx_accel_destroy(ocriscv_gfx_accel_t *g) {
    if (!g) return;
    free(g->back); free(g->front); free(g->back_dirty); free(g->front_dirty);
    free(g->presented); free(g->cursor_pixels); free(g);
}
ocriscv_device_t *ocriscv_gfx_accel_device(ocriscv_gfx_accel_t *g) { return g ? &g->dev : NULL; }
void ocriscv_gfx_accel_set_hardware_enabled(ocriscv_gfx_accel_t *g, bool enabled) {
    if (!g || g->hardware_enabled == enabled) return;
    g->hardware_enabled = enabled;
    if (!enabled) { ocriscv_gfx_accel_deactivate_presentation(g); g->irq_status = 0; gfx_update_irq(g); }
}
bool ocriscv_gfx_accel_is_hardware_enabled(const ocriscv_gfx_accel_t *g) { return g && g->hardware_enabled; }
void ocriscv_gfx_accel_set_turbo_mode(ocriscv_gfx_accel_t *g, bool turbo) { if (g) g->turbo_mode = turbo; }
bool ocriscv_gfx_accel_is_turbo_mode(const ocriscv_gfx_accel_t *g) { return g && g->turbo_mode; }
bool ocriscv_gfx_accel_resize(ocriscv_gfx_accel_t *g, int width, int height) {
    if (!g) return false;
    int w = gfx_clamp_dim(width, GFX_MIN_DIM, GFX_MAX_W), h = gfx_clamp_dim(height, GFX_MIN_DIM, GFX_MAX_H);
    if (w == g->width && h == g->height) return true;
    return gfx_alloc_buffers(g, w, h);
}
int ocriscv_gfx_accel_width(const ocriscv_gfx_accel_t *g) { return g ? g->width : 0; }
int ocriscv_gfx_accel_height(const ocriscv_gfx_accel_t *g) { return g ? g->height : 0; }
uint64_t ocriscv_gfx_accel_frame_count(const ocriscv_gfx_accel_t *g) { return g ? g->frame_count : 0; }
uint64_t ocriscv_gfx_accel_total_draw_ops(const ocriscv_gfx_accel_t *g) { return g ? g->total_draw_ops : 0; }
uint64_t ocriscv_gfx_accel_total_tiles_flipped(const ocriscv_gfx_accel_t *g) { return g ? g->total_tiles_flipped : 0; }
uint64_t ocriscv_gfx_accel_total_tiles_skipped(const ocriscv_gfx_accel_t *g) { return g ? g->total_tiles_skipped : 0; }
int ocriscv_gfx_accel_last_present_dirty_tiles(const ocriscv_gfx_accel_t *g) { return g ? g->last_dirty_tiles : 0; }
int ocriscv_gfx_accel_last_present_skipped_tiles(const ocriscv_gfx_accel_t *g) { return g ? g->last_skipped_tiles : 0; }
bool ocriscv_gfx_accel_has_presented_frame(const ocriscv_gfx_accel_t *g) { return g && g->has_presented; }
bool ocriscv_gfx_accel_has_back_dirty_tiles(const ocriscv_gfx_accel_t *g) {
    if (!g) return false;
    for (int i = 0; i < g->total_tiles; ++i) if (g->back_dirty[i]) return true;
    return false;
}
bool ocriscv_gfx_accel_has_front_dirty_tiles(const ocriscv_gfx_accel_t *g) {
    if (!g) return false;
    if (g->front_full_dirty) return true;
    for (int i = 0; i < g->total_tiles; ++i) if (g->front_dirty[i]) return true;
    return false;
}
void ocriscv_gfx_accel_mark_front_all_dirty(ocriscv_gfx_accel_t *g) { if (g && g->has_presented) g->front_full_dirty = true; }
void ocriscv_gfx_accel_deactivate_presentation(ocriscv_gfx_accel_t *g) {
    if (!g) return;
    g->has_presented = false; g->cursor_visible = false;
    g->cursor_x = g->cursor_y = g->cursor_w = g->cursor_h = g->cursor_hot_x = g->cursor_hot_y = 0;
    free(g->cursor_pixels); g->cursor_pixels = NULL;
    g->front_full_dirty = false;
    memset(g->front_dirty, 0, (size_t)g->total_tiles);
}
int ocriscv_gfx_accel_get_back_pixel_rgb24(const ocriscv_gfx_accel_t *g, int x, int y) {
    if (!g || x < 0 || y < 0 || x >= g->width || y >= g->height) return 0;
    return (int)(g->back[(size_t)y * g->width + x] & 0x00FFFFFFU);
}
int ocriscv_gfx_accel_get_front_pixel_rgb24(const ocriscv_gfx_accel_t *g, int x, int y) {
    if (!g || x < 0 || y < 0 || x >= g->width || y >= g->height) return 0;
    return (int)(g->front[(size_t)y * g->width + x] & 0x00FFFFFFU);
}
const uint32_t *ocriscv_gfx_accel_back_pixels(const ocriscv_gfx_accel_t *g) { return g ? g->back : NULL; }
const uint32_t *ocriscv_gfx_accel_front_pixels(const ocriscv_gfx_accel_t *g) { return g ? g->front : NULL; }
int ocriscv_gfx_accel_last_error(const ocriscv_gfx_accel_t *g) { return g ? g->last_error : 0; }
int ocriscv_gfx_accel_irq_status(const ocriscv_gfx_accel_t *g) { return g ? (int)g->irq_status : 0; }
void ocriscv_gfx_accel_clear(ocriscv_gfx_accel_t *g, uint32_t argb) {
    if (!g) return;
    uint32_t v = 0xFF000000U | (argb & 0x00FFFFFFU);
    size_t npix = (size_t)g->width * (size_t)g->height;
    for (size_t i = 0; i < npix; ++i) g->back[i] = v;
    memset(g->back_dirty, 1, (size_t)g->total_tiles);
    g->total_draw_ops++;
}
void ocriscv_gfx_accel_fill_rect(ocriscv_gfx_accel_t *g, int x, int y, int w, int h, uint32_t argb, bool alpha_blend) {
    if (!g || w <= 0 || h <= 0) return;
    int64_t x1l = (int64_t)x + w, y1l = (int64_t)y + h;
    int x0 = x > 0 ? x : 0;
    int y0 = y > 0 ? y : 0;
    int x1 = x1l < g->width ? (int)x1l : g->width, y1 = y1l < g->height ? (int)y1l : g->height;
    if (x0 >= x1 || y0 >= y1) return;
    if (!alpha_blend || ((argb >> 24) & 0xFFU) == 255U) {
        uint32_t opaque = 0xFF000000U | (argb & 0x00FFFFFFU);
        for (int row = y0; row < y1; ++row) {
            uint32_t *p = g->back + (size_t)row * g->width + x0;
            for (int c = x0; c < x1; ++c) *p++ = opaque;
        }
        gfx_mark_back_rect(g, x0, y0, x1, y1);
    } else if (((argb >> 24) & 0xFFU) != 0U) {
        for (int row = y0; row < y1; ++row) for (int col = x0; col < x1; ++col) {
            uint32_t idx = (uint32_t)row * (uint32_t)g->width + (uint32_t)col;
            g->back[idx] = (uint32_t)gfx_blend_pixel(g->back[idx], argb);
        }
        gfx_mark_back_rect(g, x0, y0, x1, y1);
    }
    g->total_draw_ops++;
}
void ocriscv_gfx_accel_copy_rect(ocriscv_gfx_accel_t *g, int sx, int sy, int dx, int dy, int w, int h) {
    if (!g || w <= 0 || h <= 0 || (sx == dx && sy == dy)) return;
    int64_t SX = sx, SY = sy, DX = dx, DY = dy, CW = w, CH = h;
    if (SX < 0) { CW += SX; DX -= SX; SX = 0; }
    if (SY < 0) { CH += SY; DY -= SY; SY = 0; }
    if (DX < 0) { CW += DX; SX -= DX; DX = 0; }
    if (DY < 0) { CH += DY; SY -= DY; DY = 0; }
    if (SX >= g->width || SY >= g->height || DX >= g->width || DY >= g->height) return;
    int64_t rw = g->width - SX < g->width - DX ? g->width - SX : g->width - DX;
    int64_t rh = g->height - SY < g->height - DY ? g->height - SY : g->height - DY;
    if (CW > rw) CW = rw;
    if (CH > rh) CH = rh;
    if (CW <= 0 || CH <= 0) return;
    int isx = (int)SX, isy = (int)SY, idx = (int)DX, idy = (int)DY, icw = (int)CW, ich = (int)CH;
    if (idy > isy) {
        for (int r = ich - 1; r >= 0; --r) memmove(g->back + (size_t)(idy + r) * g->width + idx,
            g->back + (size_t)(isy + r) * g->width + isx, (size_t)icw * sizeof(uint32_t));
    } else {
        for (int r = 0; r < ich; ++r) memmove(g->back + (size_t)(idy + r) * g->width + idx,
            g->back + (size_t)(isy + r) * g->width + isx, (size_t)icw * sizeof(uint32_t));
    }
    gfx_mark_back_rect(g, idx, idy, idx + icw, idy + ich);
    g->total_draw_ops++;
}
void ocriscv_gfx_accel_draw_line(ocriscv_gfx_accel_t *g, int x0, int y0, int x1, int y1, uint32_t argb, bool alpha_blend) {
    if (!g) return;
    int a = alpha_blend ? (int)((argb >> 24) & 0xFFU) : 255;
    if (a == 0) { g->total_draw_ops++; return; }
    uint32_t opaque = 0xFF000000U | (argb & 0x00FFFFFFU);
    int dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int dy = -(y1 > y0 ? y1 - y0 : y0 - y1);
    int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
    int err = dx + dy, cx = x0, cy = y0;
    int max_steps = (g->width > g->height ? g->width : g->height) * 4 + 16;
    for (int step = 0; step < max_steps; ++step) {
        if (cx >= 0 && cx < g->width && cy >= 0 && cy < g->height) {
            uint32_t idx = (uint32_t)cy * (uint32_t)g->width + (uint32_t)cx;
            g->back[idx] = a == 255 ? opaque : (uint32_t)gfx_blend_pixel(g->back[idx], argb);
            gfx_mark_tile(g, cx >> 5, cy >> 5, false);
        }
        if (cx == x1 && cy == y1) break;
        int e2 = err << 1;
        if (e2 >= dy) { if (cx == x1) break; err += dy; cx += sx; }
        if (e2 <= dx) { if (cy == y1) break; err += dx; cy += sy; }
    }
    g->total_draw_ops++;
}
int ocriscv_gfx_accel_blit_pixels(ocriscv_gfx_accel_t *g, int dst_x, int dst_y, int w, int h,
                                  int stride_bytes, int format, const uint8_t *src, int src_len) {
    if (!g || w <= 0 || h <= 0 || !src || src_len < 0) return OCRISCV_GFX_ERR_BAD_PAYLOAD;
    int bpp = format <= 3 ? 4 : (format == 4 ? 2 : (format == 5 ? 3 : -1));
    if (bpp <= 0) return OCRISCV_GFX_ERR_BAD_PAYLOAD;
    int64_t min_stride = (int64_t)w * bpp, row_stride = stride_bytes <= 0 ? min_stride : stride_bytes;
    if (row_stride < min_stride || row_stride > INT_MAX) return OCRISCV_GFX_ERR_BAD_PAYLOAD;
    int64_t required = (int64_t)(h - 1) * row_stride + min_stride;
    if (required <= 0 || required > src_len) return OCRISCV_GFX_ERR_BAD_PAYLOAD;
    int64_t dx1l = (int64_t)dst_x + w, dy1l = (int64_t)dst_y + h;
    int x0 = dst_x > 0 ? dst_x : 0;
    int y0 = dst_y > 0 ? dst_y : 0;
    int x1 = dx1l < g->width ? (int)dx1l : g->width, y1 = dy1l < g->height ? (int)dy1l : g->height;
    if (x0 >= x1 || y0 >= y1) { g->total_draw_ops++; return OCRISCV_GFX_ERR_OK; }
    for (int dy = y0; dy < y1; ++dy) {
        int sy = dy - dst_y;
        const uint8_t *row = src + (size_t)sy * (size_t)row_stride;
        uint32_t *dst_row = g->back + (size_t)dy * g->width;
        for (int dx = x0; dx < x1; ++dx) {
            int sx = dx - dst_x;
            const uint8_t *p = row + (size_t)sx * bpp;
            uint32_t idx = (uint32_t)dx;
            switch (format) {
            case OCRISCV_GFX_FMT_XRGB8888:
                dst_row[idx] = 0xFF000000U | ((uint32_t)p[2] << 16) | ((uint32_t)p[1] << 8) | p[0]; break;
            case OCRISCV_GFX_FMT_ARGB8888:
                dst_row[idx] = (uint32_t)gfx_blend_pixel(dst_row[idx], ((uint32_t)p[3] << 24) | ((uint32_t)p[2] << 16) | ((uint32_t)p[1] << 8) | p[0]); break;
            case OCRISCV_GFX_FMT_RGBA8888:
                dst_row[idx] = (uint32_t)gfx_blend_pixel(dst_row[idx], ((uint32_t)p[3] << 24) | ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2]); break;
            case OCRISCV_GFX_FMT_RGBX8888:
                dst_row[idx] = 0xFF000000U | ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2]; break;
            case OCRISCV_GFX_FMT_RGB565: {
                uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
                uint32_t r5 = (v >> 11) & 0x1F, g6 = (v >> 5) & 0x3F, b5 = v & 0x1F;
                dst_row[idx] = 0xFF000000U | (((r5 << 3) | (r5 >> 2)) << 16) | (((g6 << 2) | (g6 >> 4)) << 8) | ((b5 << 3) | (b5 >> 2)); break;
            }
            case OCRISCV_GFX_FMT_RGB24:
                dst_row[idx] = 0xFF000000U | ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2]; break;
            default: return OCRISCV_GFX_ERR_BAD_PAYLOAD;
            }
        }
    }
    gfx_mark_back_rect(g, x0, y0, x1, y1);
    g->total_draw_ops++;
    return OCRISCV_GFX_ERR_OK;
}
static void gfx_glyph_fallback(uint8_t out[16]) {
    static const uint8_t fb[16] = {0,0,0x7E,0x42,0x42,0x5A,0x42,0x5A,0x42,0x42,0x42,0x7E,0,0,0,0};
    memcpy(out, fb, 16);
}
void ocriscv_gfx_accel_draw_text(ocriscv_gfx_accel_t *g, int x, int y, uint32_t fg_rgb,
                                 uint32_t bg_argb, int scale, const char *text) {
    if (!g || !text || !*text) return;
    int sc = scale < 1 ? 1 : (scale > 4 ? 4 : scale);
    uint32_t fg = 0xFF000000U | (fg_rgb & 0x00FFFFFFU);
    uint32_t bg_a = (bg_argb >> 24) & 0xFFU;
    uint32_t bg_opaque = 0xFF000000U | (bg_argb & 0x00FFFFFFU);
    int char_w = 8 * sc, char_h = 16 * sc;
    int cur_x = x, cur_y = y;
    int min_dx = INT_MAX, min_dy = INT_MAX, max_dx = INT_MIN, max_dy = INT_MIN;
    const uint8_t *p = (const uint8_t *)text;
    while (*p) {
        uint32_t cp = *p++;
        if (cp >= 0xC0U) {
            int extra = (cp & 0xE0U) == 0xC0U ? 1 : ((cp & 0xF0U) == 0xE0U ? 2 : ((cp & 0xF8U) == 0xF0U ? 3 : 0));
            cp &= (uint32_t)(0x3F >> extra);
            for (int k = 0; k < extra && (*p & 0xC0U) == 0x80U; ++k) cp = (cp << 6) | (*p++ & 0x3FU);
        }
        if (cp == '\n') { cur_x = x; cur_y += char_h; continue; }
        if (cp == '\r') continue;
        if (cur_x < g->width && cur_y < g->height && cur_x + char_w > 0 && cur_y + char_h > 0) {
            uint8_t glyph[16];
            if (cp >= 0x20 && cp <= 0x7E) memcpy(glyph, k_gfx_font_8x16[cp - 0x20], 16);
            else gfx_glyph_fallback(glyph);
            for (int gr = 0; gr < 16; ++gr) {
                uint32_t bits = glyph[gr];
                int py0 = cur_y + gr * sc;
                for (int sy = 0; sy < sc; ++sy) {
                    int py = py0 + sy;
                    if (py < 0 || py >= g->height) continue;
                    uint32_t *row = g->back + (size_t)py * g->width;
                    for (int gc = 0; gc < 8; ++gc) {
                        bool lit = (bits & (0x80U >> gc)) != 0;
                        if (!lit && bg_a == 0U) continue;
                        int px0 = cur_x + gc * sc;
                        for (int sx = 0; sx < sc; ++sx) {
                            int px = px0 + sx;
                            if (px < 0 || px >= g->width) continue;
                            if (lit) row[px] = fg;
                            else if (bg_a == 255U) row[px] = bg_opaque;
                            else row[px] = (uint32_t)gfx_blend_pixel(row[px], bg_argb);
                            if (px < min_dx) min_dx = px;
                            if (px + 1 > max_dx) max_dx = px + 1;
                            if (py < min_dy) min_dy = py;
                            if (py + 1 > max_dy) max_dy = py + 1;
                        }
                    }
                }
            }
        }
        cur_x += char_w;
    }
    if (min_dx < max_dx && min_dy < max_dy) gfx_mark_back_rect(g, min_dx, min_dy, max_dx, max_dy);
    g->total_draw_ops++;
}
int ocriscv_gfx_accel_set_cursor(ocriscv_gfx_accel_t *g, bool visible, int x, int y, int w, int h,
                                 int hot_x, int hot_y, const uint32_t *argb_pixels) {
    if (!g) return OCRISCV_GFX_ERR_BAD_PAYLOAD;
    if (w < 0 || h < 0 || w > OCRISCV_GFX_MAX_CURSOR_SIZE || h > OCRISCV_GFX_MAX_CURSOR_SIZE) return OCRISCV_GFX_ERR_OUT_OF_RANGE;
    if (w > 0 && h > 0 && !argb_pixels) return OCRISCV_GFX_ERR_BAD_PAYLOAD;
    int dirty_min_y = INT_MAX, dirty_max_y = -1;
    if (g->has_presented && g->cursor_visible && g->cursor_w > 0 && g->cursor_h > 0) {
        int ox = g->cursor_x - g->cursor_hot_x, oy = g->cursor_y - g->cursor_hot_y;
        gfx_mark_front_rect(g, ox, oy, ox + g->cursor_w, oy + g->cursor_h);
        if (oy < dirty_min_y) dirty_min_y = oy;
        if (oy + g->cursor_h - 1 > dirty_max_y) dirty_max_y = oy + g->cursor_h - 1;
    }
    g->cursor_visible = visible; g->cursor_x = x; g->cursor_y = y; g->cursor_hot_x = hot_x; g->cursor_hot_y = hot_y;
    if (w > 0 && h > 0) {
        uint32_t *copy = (uint32_t *)malloc((size_t)w * (size_t)h * sizeof(uint32_t));
        if (!copy) return OCRISCV_GFX_ERR_BAD_PAYLOAD;
        memcpy(copy, argb_pixels, (size_t)w * (size_t)h * sizeof(uint32_t));
        free(g->cursor_pixels); g->cursor_pixels = copy; g->cursor_w = w; g->cursor_h = h;
    }
    if (g->has_presented && g->cursor_visible && g->cursor_w > 0 && g->cursor_h > 0) {
        int nx = g->cursor_x - g->cursor_hot_x, ny = g->cursor_y - g->cursor_hot_y;
        gfx_mark_front_rect(g, nx, ny, nx + g->cursor_w, ny + g->cursor_h);
        if (ny < dirty_min_y) dirty_min_y = ny;
        if (ny + g->cursor_h - 1 > dirty_max_y) dirty_max_y = ny + g->cursor_h - 1;
    }
    if (g->has_presented && dirty_min_y <= dirty_max_y) gfx_notify_present(g, dirty_min_y, dirty_max_y);
    return OCRISCV_GFX_ERR_OK;
}
bool ocriscv_gfx_accel_present(ocriscv_gfx_accel_t *g, bool vsync) {
    (void)vsync;
    if (!g || !g->hardware_enabled) return false;
    int flipped = 0, skipped = 0;
    bool first_frame = !g->has_presented;
    int dirty_min_y = first_frame ? 0 : INT_MAX, dirty_max_y = first_frame ? g->height - 1 : -1;
    for (int ty = 0; ty < g->tiles_y; ++ty) {
        for (int tx = 0; tx < g->tiles_x; ++tx) {
            int idx = ty * g->tiles_x + tx;
            if (!g->back_dirty[idx]) continue;
            g->back_dirty[idx] = 0;
            int px = tx * GFX_TILE, py = ty * GFX_TILE;
            int tw = g->width - px < GFX_TILE ? g->width - px : GFX_TILE;
            int th = g->height - py < GFX_TILE ? g->height - py : GFX_TILE;
            bool same = !first_frame;
            if (same) {
                for (int r = 0; r < th && same; ++r) {
                    uint32_t *br = g->back + (size_t)(py + r) * g->width + px;
                    uint32_t *fr = g->front + (size_t)(py + r) * g->width + px;
                    if (memcmp(br, fr, (size_t)tw * sizeof(uint32_t)) != 0) same = false;
                }
            }
            if (same) { skipped++; continue; }
            for (int r = 0; r < th; ++r) {
                size_t off = (size_t)(py + r) * g->width + px;
                memcpy(g->front + off, g->back + off, (size_t)tw * sizeof(uint32_t));
            }
            g->front_dirty[idx] = 1;
            if (py < dirty_min_y) dirty_min_y = py;
            int py1 = py + th - 1; if (py1 > dirty_max_y) dirty_max_y = py1;
            flipped++;
        }
    }
    if (first_frame) g->front_full_dirty = true;
    if (g->cursor_visible && g->cursor_w > 0 && g->cursor_h > 0) {
        int cx = g->cursor_x - g->cursor_hot_x, cy = g->cursor_y - g->cursor_hot_y;
        gfx_mark_front_rect(g, cx, cy, cx + g->cursor_w, cy + g->cursor_h);
        if (cy < dirty_min_y) dirty_min_y = cy;
        if (cy + g->cursor_h - 1 > dirty_max_y) dirty_max_y = cy + g->cursor_h - 1;
    }
    g->has_presented = true; g->frame_count++;
    g->last_dirty_tiles = flipped; g->last_skipped_tiles = skipped;
    g->total_tiles_flipped += (uint64_t)flipped; g->total_tiles_skipped += (uint64_t)skipped;
    if (dirty_min_y <= dirty_max_y) gfx_notify_present(g, dirty_min_y, dirty_max_y);
    if (g->irq_enable & GFX_IRQ_PRESENT_DONE) { g->irq_status |= GFX_IRQ_PRESENT_DONE; gfx_update_irq(g); }
    return true;
}
void ocriscv_gfx_accel_set_present_callback(ocriscv_gfx_accel_t *g, ocriscv_fb_present_fn fn, void *user) {
    if (g) { g->present_cb = fn; g->present_user = user; }
}
bool ocriscv_gfx_accel_is_cursor_visible(const ocriscv_gfx_accel_t *g) { return g && g->cursor_visible; }
int ocriscv_gfx_accel_cursor_x(const ocriscv_gfx_accel_t *g) { return g ? g->cursor_x : 0; }
int ocriscv_gfx_accel_cursor_y(const ocriscv_gfx_accel_t *g) { return g ? g->cursor_y : 0; }
int ocriscv_gfx_accel_cursor_width(const ocriscv_gfx_accel_t *g) { return g ? g->cursor_w : 0; }
int ocriscv_gfx_accel_cursor_height(const ocriscv_gfx_accel_t *g) { return g ? g->cursor_h : 0; }

/* ------------------------------------------------------------------------- */
/* OCG1 VirtIO graphics channel                                              */
/* ------------------------------------------------------------------------- */
struct ocriscv_gfx_channel {
    ocriscv_mp_console_t mp;
    ocriscv_gfx_accel_t *accel;
    uint8_t header_buf[GFX_HEADER_BYTES];
    int header_pos;
    bool reading_payload;
    uint32_t cur_version, cur_opcode_raw, cur_seq, cur_payload_len, payload_pos;
    uint8_t *payload_buf;
    size_t payload_cap;
    uint64_t skip_remaining;
    uint64_t frames_received, frames_dropped;
};
static uint16_t gfx_le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t gfx_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static void gfx_wr16le(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void gfx_wr32le(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void gfx_wr64le(uint8_t *p, uint64_t v) { gfx_wr32le(p, (uint32_t)v); gfx_wr32le(p + 4, (uint32_t)(v >> 32)); }
size_t ocriscv_gfx_build_frame(void *dst, size_t cap, uint16_t opcode, uint32_t seq, const void *payload, size_t payload_len) {
    if (!dst || cap < GFX_HEADER_BYTES + payload_len) return 0;
    uint8_t *f = (uint8_t *)dst;
    gfx_wr32le(f, OCRISCV_GFX_MAGIC_OCG1);
    gfx_wr16le(f + 4, OCRISCV_GFX_PROTOCOL_VERSION);
    gfx_wr16le(f + 6, opcode);
    gfx_wr32le(f + 8, seq);
    gfx_wr32le(f + 12, (uint32_t)payload_len);
    if (payload_len) memcpy(f + GFX_HEADER_BYTES, payload, payload_len);
    return GFX_HEADER_BYTES + payload_len;
}
static void gfx_ch_reply(ocriscv_gfx_channel_t *ch, uint16_t opcode, uint32_t seq, const void *payload, size_t plen) {
    size_t total = GFX_HEADER_BYTES + plen;
    uint8_t *frame = (uint8_t *)malloc(total);
    if (!frame) return;
    if (plen) memcpy(frame + GFX_HEADER_BYTES, payload, plen);
    gfx_wr32le(frame, OCRISCV_GFX_MAGIC_OCG1);
    gfx_wr16le(frame + 4, OCRISCV_GFX_PROTOCOL_VERSION);
    gfx_wr16le(frame + 6, (uint16_t)((opcode & OCRISCV_GFX_OPCODE_MASK) | OCRISCV_GFX_FLAG_REPLY));
    gfx_wr32le(frame + 8, seq);
    gfx_wr32le(frame + 12, (uint32_t)plen);
    ocriscv_mp_send_rx(&ch->mp, frame, total, true, false);
    free(frame);
}
static void gfx_ch_simple_status(ocriscv_gfx_channel_t *ch, uint16_t opcode, uint32_t seq, int status) {
    uint8_t payload[4]; gfx_wr32le(payload, (uint32_t)status);
    gfx_ch_reply(ch, opcode, seq, payload, 4);
}
static void gfx_ch_dispatch(ocriscv_gfx_channel_t *ch, uint32_t version, uint32_t opcode_raw,
                            uint32_t seq, const uint8_t *payload, uint32_t plen) {
    ch->frames_received++;
    uint32_t opcode = opcode_raw & OCRISCV_GFX_OPCODE_MASK;
    bool want_reply = (opcode_raw & OCRISCV_GFX_FLAG_WANT_REPLY) != 0;
    if (version != OCRISCV_GFX_PROTOCOL_VERSION) {
        if (opcode == OCRISCV_GFX_OP_GET_INFO || opcode == OCRISCV_GFX_OP_PRESENT || want_reply)
            gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_INVALID_OP);
        return;
    }
    uint8_t reply[64];
    switch (opcode) {
    case OCRISCV_GFX_OP_GET_INFO:
        memset(reply, 0, 28);
        gfx_wr32le(reply + 0, OCRISCV_GFX_ERR_OK);
        gfx_wr32le(reply + 4, (uint32_t)ocriscv_gfx_accel_width(ch->accel));
        gfx_wr32le(reply + 8, (uint32_t)ocriscv_gfx_accel_height(ch->accel));
        gfx_wr32le(reply + 12, OCRISCV_GFX_CAPS_ALL);
        gfx_wr64le(reply + 16, ocriscv_gfx_accel_frame_count(ch->accel));
        gfx_wr32le(reply + 24, ocriscv_gfx_accel_is_turbo_mode(ch->accel) ? 1U : 0U);
        gfx_ch_reply(ch, (uint16_t)opcode, seq, reply, 28);
        return;
    case OCRISCV_GFX_OP_CLEAR:
        if (plen < 4) { if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_BAD_PAYLOAD); return; }
        ocriscv_gfx_accel_clear(ch->accel, gfx_le32(payload));
        if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_OK);
        return;
    case OCRISCV_GFX_OP_FILL_RECT:
        if (plen < 24) { if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_BAD_PAYLOAD); return; }
        ocriscv_gfx_accel_fill_rect(ch->accel, (int)gfx_le32(payload), (int)gfx_le32(payload+4),
                                    (int)gfx_le32(payload+8), (int)gfx_le32(payload+12),
                                    gfx_le32(payload+16), gfx_le32(payload+20) != 0);
        if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_OK);
        return;
    case OCRISCV_GFX_OP_COPY_RECT:
        if (plen < 24) { if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_BAD_PAYLOAD); return; }
        ocriscv_gfx_accel_copy_rect(ch->accel, (int)gfx_le32(payload), (int)gfx_le32(payload+4),
                                    (int)gfx_le32(payload+8), (int)gfx_le32(payload+12),
                                    (int)gfx_le32(payload+16), (int)gfx_le32(payload+20));
        if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_OK);
        return;
    case OCRISCV_GFX_OP_DRAW_LINE:
        if (plen < 24) { if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_BAD_PAYLOAD); return; }
        ocriscv_gfx_accel_draw_line(ch->accel, (int)gfx_le32(payload), (int)gfx_le32(payload+4),
                                    (int)gfx_le32(payload+8), (int)gfx_le32(payload+12),
                                    gfx_le32(payload+16), gfx_le32(payload+20) != 0);
        if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_OK);
        return;
    case OCRISCV_GFX_OP_BLIT_RGBA: {
        if (plen < 24) { if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_BAD_PAYLOAD); return; }
        int st = ocriscv_gfx_accel_blit_pixels(ch->accel, (int)gfx_le32(payload), (int)gfx_le32(payload+4),
                    (int)gfx_le32(payload+8), (int)gfx_le32(payload+12), (int)gfx_le32(payload+16),
                    (int)gfx_le32(payload+20), payload + 24, (int)(plen - 24));
        if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, st);
        return;
    }
    case OCRISCV_GFX_OP_DRAW_TEXT: {
        if (plen < 20) { if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_BAD_PAYLOAD); return; }
        uint32_t tlen = plen - 20; if (tlen > 4096) tlen = 4096;
        char *text = (char *)malloc(tlen + 1U);
        if (text) {
            memcpy(text, payload + 20, tlen); text[tlen] = 0;
            ocriscv_gfx_accel_draw_text(ch->accel, (int)gfx_le32(payload), (int)gfx_le32(payload+4),
                                        gfx_le32(payload+8), gfx_le32(payload+12), (int)gfx_le32(payload+16), text);
            free(text);
        }
        if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_OK);
        return;
    }
    case OCRISCV_GFX_OP_SET_CURSOR: {
        if (plen < 28) { if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_BAD_PAYLOAD); return; }
        bool vis = gfx_le32(payload) != 0; int cx = (int)gfx_le32(payload+4), cy = (int)gfx_le32(payload+8);
        int cw = (int)gfx_le32(payload+12), chh = (int)gfx_le32(payload+16);
        int hx = (int)gfx_le32(payload+20), hy = (int)gfx_le32(payload+24);
        uint32_t *pix = NULL; int st = OCRISCV_GFX_ERR_OK;
        if (cw > 0 && chh > 0) {
            if (cw > OCRISCV_GFX_MAX_CURSOR_SIZE || chh > OCRISCV_GFX_MAX_CURSOR_SIZE) st = OCRISCV_GFX_ERR_OUT_OF_RANGE;
            else if (plen < 28U + (uint32_t)cw * (uint32_t)chh * 4U) st = OCRISCV_GFX_ERR_BAD_PAYLOAD;
            else {
                pix = (uint32_t *)malloc((size_t)cw * (size_t)chh * sizeof(uint32_t));
                if (pix) for (size_t i = 0; i < (size_t)cw * (size_t)chh; ++i) pix[i] = gfx_le32(payload + 28 + i * 4);
                else st = OCRISCV_GFX_ERR_BAD_PAYLOAD;
            }
        }
        if (st == OCRISCV_GFX_ERR_OK) st = ocriscv_gfx_accel_set_cursor(ch->accel, vis, cx, cy, cw, chh, hx, hy, pix);
        free(pix);
        if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, st);
        return;
    }
    case OCRISCV_GFX_OP_PRESENT: {
        bool vsync = plen >= 4 && gfx_le32(payload) != 0;
        ocriscv_gfx_accel_present(ch->accel, vsync);
        memset(reply, 0, 20);
        gfx_wr32le(reply + 0, OCRISCV_GFX_ERR_OK);
        gfx_wr64le(reply + 4, ocriscv_gfx_accel_frame_count(ch->accel));
        gfx_wr32le(reply + 12, (uint32_t)ocriscv_gfx_accel_last_present_dirty_tiles(ch->accel));
        gfx_wr32le(reply + 16, (uint32_t)ocriscv_gfx_accel_last_present_skipped_tiles(ch->accel));
        gfx_ch_reply(ch, (uint16_t)opcode, seq, reply, 20);
        return;
    }
    default:
        if (want_reply) gfx_ch_simple_status(ch, (uint16_t)opcode, seq, OCRISCV_GFX_ERR_INVALID_OP);
        return;
    }
}
static void gfx_ch_reset_parser(ocriscv_gfx_channel_t *ch) {
    ch->header_pos = 0; ch->reading_payload = false;
    ch->cur_version = ch->cur_opcode_raw = ch->cur_seq = ch->cur_payload_len = ch->payload_pos = 0;
    ch->skip_remaining = 0;
}
static void gfx_ch_on_tx(void *owner, const uint8_t *bytes, size_t len) {
    ocriscv_gfx_channel_t *ch = (ocriscv_gfx_channel_t *)owner;
    size_t pos = 0;
    while (pos < len) {
        if (ch->skip_remaining > 0) {
            size_t avail = len - pos;
            uint64_t skip = ch->skip_remaining < avail ? ch->skip_remaining : avail;
            pos += (size_t)skip; ch->skip_remaining -= skip;
            continue;
        }
        if (!ch->reading_payload) {
            size_t need = GFX_HEADER_BYTES - (size_t)ch->header_pos;
            size_t take = len - pos < need ? len - pos : need;
            memcpy(ch->header_buf + ch->header_pos, bytes + pos, take);
            ch->header_pos += (int)take; pos += take;
            if (ch->header_pos < (int)GFX_HEADER_BYTES) break;
            uint32_t magic = gfx_le32(ch->header_buf);
            if (magic != OCRISCV_GFX_MAGIC_OCG1) {
                ch->frames_dropped++;
                int next_o = -1;
                for (int k = 1; k < (int)GFX_HEADER_BYTES; ++k) if (ch->header_buf[k] == (uint8_t)'O') { next_o = k; break; }
                if (next_o > 0) {
                    int rem = (int)GFX_HEADER_BYTES - next_o;
                    memmove(ch->header_buf, ch->header_buf + next_o, (size_t)rem);
                    ch->header_pos = rem;
                } else ch->header_pos = 0;
                continue;
            }
            ch->cur_version = gfx_le16(ch->header_buf + 4);
            ch->cur_opcode_raw = gfx_le16(ch->header_buf + 6);
            ch->cur_seq = gfx_le32(ch->header_buf + 8);
            ch->cur_payload_len = gfx_le32(ch->header_buf + 12);
            ch->header_pos = 0;
            if (ch->cur_payload_len > OCRISCV_GFX_MAX_PAYLOAD_BYTES) {
                ch->frames_dropped++;
                uint32_t op = ch->cur_opcode_raw & OCRISCV_GFX_OPCODE_MASK;
                if (op == OCRISCV_GFX_OP_GET_INFO || op == OCRISCV_GFX_OP_PRESENT ||
                    (ch->cur_opcode_raw & OCRISCV_GFX_FLAG_WANT_REPLY) != 0)
                    gfx_ch_simple_status(ch, (uint16_t)op, ch->cur_seq, OCRISCV_GFX_ERR_TOO_LARGE);
                ch->skip_remaining = ch->cur_payload_len;
                continue;
            }
            if (ch->cur_payload_len == 0) {
                gfx_ch_dispatch(ch, ch->cur_version, ch->cur_opcode_raw, ch->cur_seq, NULL, 0);
            } else {
                if (ch->payload_cap < ch->cur_payload_len) {
                    size_t nc = ch->cur_payload_len;
                    uint8_t *nb = (uint8_t *)realloc(ch->payload_buf, nc);
                    if (!nb) { ch->frames_dropped++; ch->skip_remaining = ch->cur_payload_len; continue; }
                    ch->payload_buf = nb; ch->payload_cap = nc;
                }
                ch->payload_pos = 0; ch->reading_payload = true;
            }
        } else {
            size_t need = ch->cur_payload_len - ch->payload_pos;
            size_t take = len - pos < need ? len - pos : need;
            memcpy(ch->payload_buf + ch->payload_pos, bytes + pos, take);
            ch->payload_pos += (uint32_t)take; pos += take;
            if (ch->payload_pos >= ch->cur_payload_len) {
                ch->reading_payload = false;
                gfx_ch_dispatch(ch, ch->cur_version, ch->cur_opcode_raw, ch->cur_seq, ch->payload_buf, ch->cur_payload_len);
                ch->payload_pos = 0;
            }
        }
    }
}
static void gfx_ch_on_open(void *owner) { gfx_ch_reset_parser((ocriscv_gfx_channel_t *)owner); }
static void gfx_ch_on_close(void *owner) {
    ocriscv_gfx_channel_t *ch = (ocriscv_gfx_channel_t *)owner;
    gfx_ch_reset_parser(ch);
    ocriscv_mp_clear_rx(&ch->mp);
    ocriscv_gfx_accel_deactivate_presentation(ch->accel);
}
static void gfx_ch_on_reset(void *owner) { gfx_ch_reset_parser((ocriscv_gfx_channel_t *)owner); }
ocriscv_gfx_channel_t *ocriscv_gfx_channel_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                                   int irq, uint64_t base_addr, ocriscv_gfx_accel_t *accel) {
    if (!accel) return NULL;
    ocriscv_gfx_channel_t *ch = (ocriscv_gfx_channel_t *)calloc(1, sizeof(*ch));
    if (!ch) return NULL;
    ch->accel = accel;
    ocriscv_mp_init(&ch->mp, machine, plic, irq, base_addr, "org.ocriscv.gfx", ch,
                    GFX_HEADER_BYTES + OCRISCV_GFX_MAX_PAYLOAD_BYTES, 256U * 1024U);
    ch->mp.on_port_tx = gfx_ch_on_tx;
    ch->mp.on_port_open = gfx_ch_on_open;
    ch->mp.on_port_close = gfx_ch_on_close;
    ch->mp.on_reset = gfx_ch_on_reset;
    ch->mp.dev.name = "virtio-gfx-channel";
    return ch;
}
void ocriscv_gfx_channel_destroy(ocriscv_gfx_channel_t *ch) {
    if (!ch) return;
    free(ch->payload_buf);
    ocriscv_mp_destroy(&ch->mp);
    free(ch);
}
ocriscv_device_t *ocriscv_gfx_channel_device(ocriscv_gfx_channel_t *ch) { return ch ? &ch->mp.dev : NULL; }
ocriscv_gfx_accel_t *ocriscv_gfx_channel_accelerator(ocriscv_gfx_channel_t *ch) { return ch ? ch->accel : NULL; }
uint64_t ocriscv_gfx_channel_frames_received(const ocriscv_gfx_channel_t *ch) { return ch ? ch->frames_received : 0; }
uint64_t ocriscv_gfx_channel_frames_dropped(const ocriscv_gfx_channel_t *ch) { return ch ? ch->frames_dropped : 0; }
int ocriscv_gfx_channel_pending_header_bytes(const ocriscv_gfx_channel_t *ch) { return ch ? ch->header_pos : 0; }
int ocriscv_gfx_channel_pending_payload_bytes(const ocriscv_gfx_channel_t *ch) { return ch && ch->reading_payload ? (int)ch->payload_pos : 0; }
uint64_t ocriscv_gfx_channel_skip_payload_remaining(const ocriscv_gfx_channel_t *ch) { return ch ? ch->skip_remaining : 0; }
bool ocriscv_gfx_channel_driver_ready(const ocriscv_gfx_channel_t *ch) { return ch && ocriscv_mp_is_driver_ready(&ch->mp); }
bool ocriscv_gfx_channel_device_ready(const ocriscv_gfx_channel_t *ch) { return ch && ocriscv_mp_is_device_ready(&ch->mp); }
bool ocriscv_gfx_channel_port_ready(const ocriscv_gfx_channel_t *ch) { return ch && ocriscv_mp_is_port_ready(&ch->mp); }
bool ocriscv_gfx_channel_port_available(const ocriscv_gfx_channel_t *ch) { return ch && ch->mp.port_available; }
bool ocriscv_gfx_channel_guest_port_open(const ocriscv_gfx_channel_t *ch) { return ch && ocriscv_mp_is_guest_port_open(&ch->mp); }
bool ocriscv_gfx_channel_host_port_open(const ocriscv_gfx_channel_t *ch) { return ch && ocriscv_mp_is_host_port_open(&ch->mp); }
size_t ocriscv_gfx_channel_pending_rx_bytes(const ocriscv_gfx_channel_t *ch) { return ch ? ocriscv_mp_pending_rx_bytes(&ch->mp) : 0; }
void ocriscv_gfx_channel_set_port_available(ocriscv_gfx_channel_t *ch, bool available) {
    if (ch) ocriscv_mp_set_port_available(&ch->mp, available, true);
}
void ocriscv_gfx_channel_poll(ocriscv_gfx_channel_t *ch) { if (ch) ocriscv_mp_poll(&ch->mp); }
void ocriscv_gfx_channel_clear_pending_rx(ocriscv_gfx_channel_t *ch) { if (ch) ocriscv_mp_clear_rx(&ch->mp); }
bool ocriscv_gfx_channel_send_rx_bytes(ocriscv_gfx_channel_t *ch, const void *data, size_t len) {
    return ch && ocriscv_mp_send_rx(&ch->mp, (const uint8_t *)data, len, true, false);
}

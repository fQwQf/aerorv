/* Pure-C linear 32bpp x8r8g8b8 framebuffer device core. */
#include "aerovm_platform_internal.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define FB_TILE_SHIFT 5U
#define FB_TILE_SIZE  (1U << FB_TILE_SHIFT)
#define FB_MAX_WORDS  (AEROVM_FB_MAX_SIZE / 4U)

struct aerovm_framebuffer {
    aerovm_device_t dev;
    aerovm_machine_t *machine;
    uint64_t base_addr;
    int width;
    int height;
    int tiles_x;
    int tiles_y;
    int total_tiles;
    int aperture_bytes;
    uint32_t *pixels;
    size_t word_capacity;
    bool owns_pixels;
    uint64_t dirty_tiles[64];
    bool pixel_written;
    bool direct_publish_dirty;
    aerovm_fb_present_fn present_fn;
    void *present_user;
};

static int fb_clamp_dim(int v, int min_v, int max_v) {
    if (v < min_v) return min_v;
    if (v > max_v) return max_v;
    return v;
}

static int fb_aperture_words(const aerovm_framebuffer_t *fb) {
    int scan = fb->width * fb->height;
    int ap = fb->aperture_bytes > 0 ? fb->aperture_bytes : scan * 4;
    if (ap < scan * 4) ap = scan * 4;
    if (ap > (int)AEROVM_FB_MAX_SIZE) ap = (int)AEROVM_FB_MAX_SIZE;
    return ap / 4;
}

static void fb_mark_pixel_dirty_locked(aerovm_framebuffer_t *fb, int word_idx) {
    if (word_idx < 0 || fb->width <= 0) return;
    size_t scan_words = (size_t)fb->width * (size_t)fb->height;
    if ((size_t)word_idx >= scan_words) return;
    int py = (int)((size_t)word_idx / (size_t)fb->width);
    int px = (int)((size_t)word_idx - (size_t)py * (size_t)fb->width);
    int tile = (py >> FB_TILE_SHIFT) * fb->tiles_x + (px >> FB_TILE_SHIFT);
    int wi = tile >> 6;
    if (wi < 0 || wi >= 64) return;
    fb->dirty_tiles[wi] |= 1ULL << (tile & 63);
    fb->pixel_written = true;
    fb->direct_publish_dirty = true;
}

static uint32_t fb_read_word_locked(const aerovm_framebuffer_t *fb, int word_idx) {
    if (word_idx < 0) return 0U;
    int total = fb_aperture_words(fb);
    if (word_idx >= total) return 0U;
    return fb->pixels[word_idx];
}

static void fb_write_word_locked(aerovm_framebuffer_t *fb, int word_idx, uint32_t value) {
    if (word_idx < 0) return;
    int total = fb_aperture_words(fb);
    if (word_idx >= total) return;
    uint32_t old = fb->pixels[word_idx];
    fb->pixels[word_idx] = value;
    if (word_idx < fb->width * fb->height && (value != old || !fb->pixel_written)) {
        fb_mark_pixel_dirty_locked(fb, word_idx);
    }
}

int aerovm_framebuffer_configure(aerovm_framebuffer_t *fb, int width, int height, bool clear) {
    if (fb == NULL) return -1;
    int w = fb_clamp_dim(width, AEROVM_FB_MIN_WIDTH, AEROVM_FB_MAX_WIDTH);
    int h = fb_clamp_dim(height, AEROVM_FB_MIN_HEIGHT, AEROVM_FB_MAX_HEIGHT);
    if ((uint64_t)w * (uint64_t)h * 4ULL > AEROVM_FB_MAX_SIZE) {
        /* shrink to fit maximum aperture */
        while (w > AEROVM_FB_MIN_WIDTH && (uint64_t)w * (uint64_t)h * 4ULL > AEROVM_FB_MAX_SIZE) w--;
        while (h > AEROVM_FB_MIN_HEIGHT && (uint64_t)w * (uint64_t)h * 4ULL > AEROVM_FB_MAX_SIZE) h--;
    }
    bool same = (w == fb->width && h == fb->height && fb->pixels != NULL);
    if (!clear && same) return 0;
    int tx = (w + AEROVM_FB_TILE_SIZE - 1) / AEROVM_FB_TILE_SIZE;
    int ty = (h + AEROVM_FB_TILE_SIZE - 1) / AEROVM_FB_TILE_SIZE;
    int total_words = fb_aperture_words(fb);
    int scan_words = w * h;
    if (total_words < scan_words) total_words = scan_words;
    uint32_t *shared_px = NULL;
    uint64_t shared_ap = 0ULL;
    if (fb->machine != NULL) {
        uint32_t cfg_bytes = aerovm_machine_configure_vram(
            fb->machine, fb->base_addr, (uint32_t)w, (uint32_t)h,
            (uint32_t)(total_words * 4), clear);
        if (cfg_bytes > 0U) {
            shared_px = aerovm_machine_vram_pixels(fb->machine, NULL, NULL, &shared_ap);
        }
    }
    if (shared_px != NULL && shared_ap >= (uint64_t)total_words * 4ULL) {
        if (!clear && fb->owns_pixels && fb->pixels != NULL) {
            int old_words = fb_aperture_words(fb);
            int copy = old_words < total_words ? old_words : total_words;
            memcpy(shared_px, fb->pixels, (size_t)copy * sizeof(uint32_t));
        }
        if (fb->owns_pixels) free(fb->pixels);
        fb->pixels = shared_px;
        fb->owns_pixels = false;
        fb->word_capacity = (size_t)(shared_ap / 4ULL);
    } else {
        uint32_t *pixels = (uint32_t *)calloc((size_t)total_words, sizeof(uint32_t));
        if (pixels == NULL) return -1;
        if (!clear && fb->pixels != NULL) {
            int old_words = fb_aperture_words(fb);
            int copy = old_words < total_words ? old_words : total_words;
            memcpy(pixels, fb->pixels, (size_t)copy * sizeof(uint32_t));
        }
        if (fb->owns_pixels) free(fb->pixels);
        fb->pixels = pixels;
        fb->owns_pixels = true;
        fb->word_capacity = (size_t)total_words;
    }
    fb->width = w;
    fb->height = h;
    fb->tiles_x = tx;
    fb->tiles_y = ty;
    fb->total_tiles = tx * ty;
    memset(fb->dirty_tiles, 0, sizeof(fb->dirty_tiles));
    fb->pixel_written = false;
    fb->direct_publish_dirty = false;
    return 0;
}

aerovm_framebuffer_t *aerovm_framebuffer_create(aerovm_machine_t *machine, uint64_t base_addr,
                                                   int width, int height, int aperture_bytes) {
    aerovm_framebuffer_t *fb = (aerovm_framebuffer_t *)calloc(1, sizeof(*fb));
    if (fb == NULL) return NULL;
    fb->machine = machine;
    fb->base_addr = base_addr != 0 ? base_addr : AEROVM_FB_BASE_ADDR;
    fb->width = 64;
    fb->height = 64;
    fb->aperture_bytes = aperture_bytes;
    if (aerovm_framebuffer_configure(fb, width, height, true) != 0) {
        free(fb);
        return NULL;
    }
    return fb;
}

static uint64_t fb_read_op(void *ctx, uint64_t off, uint32_t width) {
    aerovm_framebuffer_t *fb = (aerovm_framebuffer_t *)ctx;
    switch (width) {
    case 1U: {
        int wi = (int)(off >> 2);
        uint32_t w = fb_read_word_locked(fb, wi);
        return (w >> ((off & 3ULL) * 8ULL)) & 0xFFULL;
    }
    case 2U: {
        if ((off & 3ULL) <= 2ULL) {
            int wi = (int)(off >> 2);
            uint32_t w = fb_read_word_locked(fb, wi);
            return (w >> ((off & 3ULL) * 8ULL)) & 0xFFFFULL;
        }
        return (uint64_t)((fb_read_op(fb, off, 1U) | (fb_read_op(fb, off + 1U, 1U) << 8)) & 0xFFFFU);
    }
    case 4U: {
        if ((off & 3ULL) == 0ULL) return fb_read_word_locked(fb, (int)(off >> 2));
        uint64_t v = fb_read_op(fb, off, 1U) | (fb_read_op(fb, off + 1U, 1U) << 8) |
                     (fb_read_op(fb, off + 2U, 1U) << 16) | (fb_read_op(fb, off + 3U, 1U) << 24);
        return v & 0xFFFFFFFFULL;
    }
    case 8U: {
        if ((off & 3ULL) == 0ULL) {
            int idx = (int)(off >> 2);
            uint64_t lo = fb_read_word_locked(fb, idx);
            uint64_t hi = fb_read_word_locked(fb, idx + 1);
            return lo | (hi << 32);
        }
        uint64_t lo = fb_read_op(fb, off, 4U);
        uint64_t hi = fb_read_op(fb, off + 4U, 4U);
        return lo | (hi << 32);
    }
    default: return 0ULL;
    }
}

static void fb_write_op(void *ctx, uint64_t off, uint32_t width, uint64_t value) {
    aerovm_framebuffer_t *fb = (aerovm_framebuffer_t *)ctx;
    switch (width) {
    case 1U: {
        int wi = (int)(off >> 2);
        uint32_t shift = (uint32_t)((off & 3ULL) * 8ULL);
        uint32_t old = fb_read_word_locked(fb, wi);
        fb_write_word_locked(fb, wi, (old & ~(0xFFU << shift)) | (((uint32_t)value & 0xFFU) << shift));
        break;
    }
    case 2U: {
        if ((off & 3ULL) <= 2ULL) {
            int wi = (int)(off >> 2);
            uint32_t shift = (uint32_t)((off & 3ULL) * 8ULL);
            uint32_t old = fb_read_word_locked(fb, wi);
            fb_write_word_locked(fb, wi, (old & ~(0xFFFFU << shift)) | (((uint32_t)value & 0xFFFFU) << shift));
        } else {
            fb_write_op(fb, off, 1U, value & 0xFFU);
            fb_write_op(fb, off + 1U, 1U, (value >> 8) & 0xFFU);
        }
        break;
    }
    case 4U: {
        if ((off & 3ULL) == 0ULL) {
            fb_write_word_locked(fb, (int)(off >> 2), (uint32_t)value);
        } else {
            fb_write_op(fb, off, 1U, value & 0xFFU);
            fb_write_op(fb, off + 1U, 1U, (value >> 8) & 0xFFU);
            fb_write_op(fb, off + 2U, 1U, (value >> 16) & 0xFFU);
            fb_write_op(fb, off + 3U, 1U, (value >> 24) & 0xFFU);
        }
        break;
    }
    case 8U: {
        if ((off & 3ULL) == 0ULL) {
            int idx = (int)(off >> 2);
            fb_write_word_locked(fb, idx, (uint32_t)value);
            fb_write_word_locked(fb, idx + 1, (uint32_t)(value >> 32));
        } else {
            fb_write_op(fb, off, 4U, value & 0xFFFFFFFFULL);
            fb_write_op(fb, off + 4U, 4U, value >> 32);
        }
        break;
    }
    default: break;
    }
}

uint64_t aerovm_framebuffer_mmio_read(aerovm_framebuffer_t *fb, uint64_t offset, uint32_t width) {
    return fb ? fb_read_op(fb, offset, width) : 0ULL;
}
void aerovm_framebuffer_mmio_write(aerovm_framebuffer_t *fb, uint64_t offset, uint32_t width, uint64_t value) {
    if (fb) fb_write_op(fb, offset, width, value);
}
static void fb_sync_machine_dirty(aerovm_framebuffer_t *fb) {
    if (fb == NULL || fb->machine == NULL || fb->owns_pixels) return;
    uint64_t vtiles[64];
    if (!aerovm_machine_vram_consume_dirty(fb->machine, vtiles, 64U)) return;
    bool any = false;
    for (int i = 0; i < 64; ++i) {
        if (vtiles[i] != 0ULL) {
            fb->dirty_tiles[i] |= vtiles[i];
            any = true;
        }
    }
    if (!any && fb->total_tiles > 0) {
        fb->dirty_tiles[0] |= 1ULL;
    }
    fb->pixel_written = true;
    fb->direct_publish_dirty = true;
}

static void fb_reset_op(void *ctx) {
    aerovm_framebuffer_t *fb = (aerovm_framebuffer_t *)ctx;
    int words = fb_aperture_words(fb);
    if (fb->pixels != NULL && words > 0) memset(fb->pixels, 0, (size_t)words * sizeof(uint32_t));
    if (fb->machine != NULL && !fb->owns_pixels) {
        (void)aerovm_machine_vram_consume_dirty(fb->machine, NULL, 0U);
    }
    memset(fb->dirty_tiles, 0, sizeof(fb->dirty_tiles));
    fb->pixel_written = false;
    fb->direct_publish_dirty = false;
}

static const aerovm_device_ops_t k_fb_ops = {
    .read = fb_read_op, .write = fb_write_op, .reset = fb_reset_op, .tick = NULL
};

void aerovm_framebuffer_destroy(aerovm_framebuffer_t *fb) {
    if (fb == NULL) return;
    if (fb->owns_pixels) free(fb->pixels);
    free(fb);
}

aerovm_device_t *aerovm_framebuffer_device(aerovm_framebuffer_t *fb) {
    if (fb == NULL) return NULL;
    fb->dev.ops = &k_fb_ops;
    fb->dev.ctx = fb;
    fb->dev.base = fb->base_addr;
    fb->dev.size = AEROVM_FB_MAX_SIZE;
    fb->dev.name = "framebuffer";
    return &fb->dev;
}

int aerovm_framebuffer_width(const aerovm_framebuffer_t *fb) { return fb ? fb->width : 0; }
int aerovm_framebuffer_height(const aerovm_framebuffer_t *fb) { return fb ? fb->height : 0; }
int aerovm_framebuffer_aperture_bytes(const aerovm_framebuffer_t *fb) {
    return fb ? fb_aperture_words(fb) * 4 : 0;
}
const uint32_t *aerovm_framebuffer_pixels(const aerovm_framebuffer_t *fb) { return fb ? fb->pixels : NULL; }
uint32_t *aerovm_framebuffer_pixels_mut(aerovm_framebuffer_t *fb) {
    if (fb == NULL) return NULL;
    return fb->pixels;
}
void aerovm_framebuffer_fill_rect(aerovm_framebuffer_t *fb, int x, int y, int w, int h, uint32_t rgb24) {
    if (fb == NULL || w <= 0 || h <= 0) return;
    int x0 = x < 0 ? 0 : x;
    int y0 = y < 0 ? 0 : y;
    int x1 = (int)((int64_t)x + w < fb->width ? (int64_t)x + w : fb->width);
    int y1 = (int)((int64_t)y + h < fb->height ? (int64_t)y + h : fb->height);
    if (x0 >= x1 || y0 >= y1) return;
    uint32_t val = rgb24 & 0x00FFFFFFU;
    for (int row = y0; row < y1; ++row) {
        int base = row * fb->width;
        for (int col = x0; col < x1; ++col) fb->pixels[base + col] = val;
    }
    int tX0 = x0 >> FB_TILE_SHIFT, tX1 = (x1 - 1) >> FB_TILE_SHIFT;
    int tY0 = y0 >> FB_TILE_SHIFT, tY1 = (y1 - 1) >> FB_TILE_SHIFT;
    for (int ty = tY0; ty <= tY1; ++ty) {
        for (int tx = tX0; tx <= tX1; ++tx) {
            int tile = ty * fb->tiles_x + tx;
            fb->dirty_tiles[tile >> 6] |= 1ULL << (tile & 63);
        }
    }
    fb->pixel_written = true;
    fb->direct_publish_dirty = true;
}
void aerovm_framebuffer_mark_all_dirty(aerovm_framebuffer_t *fb) {
    if (fb == NULL) return;
    memset(fb->dirty_tiles, 0, sizeof(fb->dirty_tiles));
    int total = fb->total_tiles;
    for (int t = 0; t < total; ++t) fb->dirty_tiles[t >> 6] |= 1ULL << (t & 63);
    fb->direct_publish_dirty = true;
}
bool aerovm_framebuffer_has_writes(const aerovm_framebuffer_t *fb) {
    if (fb == NULL) return false;
    if (fb->pixel_written) return true;
    return (!fb->owns_pixels && fb->machine != NULL) && aerovm_machine_vram_has_writes(fb->machine);
}
void aerovm_framebuffer_clear_writes(aerovm_framebuffer_t *fb) {
    if (fb) {
        if (fb->machine != NULL && !fb->owns_pixels) {
            (void)aerovm_machine_vram_consume_dirty(fb->machine, NULL, 0U);
        }
        fb->pixel_written = false;
        fb->direct_publish_dirty = false;
    }
}
void aerovm_framebuffer_set_present_callback(aerovm_framebuffer_t *fb, aerovm_fb_present_fn fn, void *user) {
    if (fb) { fb->present_fn = fn; fb->present_user = user; }
}
int aerovm_framebuffer_present_if_dirty(aerovm_framebuffer_t *fb, bool force_full) {
    if (fb == NULL || fb->present_fn == NULL) return 0;
    fb_sync_machine_dirty(fb);
    if (!force_full && !fb->direct_publish_dirty) return 0;
    int min_ty = 0, max_ty = fb->tiles_y - 1;
    if (!force_full) {
        min_ty = fb->tiles_y;
        max_ty = -1;
        int words = (fb->total_tiles + 63) >> 6;
        if (words > 64) words = 64;
        for (int i = 0; i < words; ++i) {
            uint64_t w = fb->dirty_tiles[i];
            if (w == 0) continue;
            int first = (i << 6) + __builtin_ctzll(w);
            int last = (i << 6) + (63 - __builtin_clzll(w));
            if (first < fb->total_tiles) {
                int row = first / fb->tiles_x;
                if (row < min_ty) min_ty = row;
            }
            if (last >= fb->total_tiles) last = fb->total_tiles - 1;
            if (last >= 0) {
                int row = last / fb->tiles_x;
                if (row > max_ty) max_ty = row;
            }
        }
        if (min_ty > max_ty) { min_ty = 0; max_ty = fb->tiles_y - 1; }
    }
    int dirty_min_y = min_ty * AEROVM_FB_TILE_SIZE;
    int dirty_max_y = (max_ty + 1) * AEROVM_FB_TILE_SIZE - 1;
    if (dirty_min_y < 0) dirty_min_y = 0;
    if (dirty_max_y >= fb->height) dirty_max_y = fb->height - 1;
    fb->direct_publish_dirty = false;
    fb->present_fn(fb->present_user, fb->pixels, fb->width, fb->height, dirty_min_y, dirty_max_y);
    return 1;
}
int aerovm_framebuffer_drain_tiles(aerovm_framebuffer_t *fb, uint64_t *out_bits, size_t max_bits) {
    if (fb == NULL) return 0;
    fb_sync_machine_dirty(fb);
    int words = (fb->total_tiles + 63) >> 6;
    if (words > 64) words = 64;
    size_t n = (size_t)words < max_bits ? (size_t)words : max_bits;
    int count = 0;
    for (int i = 0; i < 64; ++i) {
        uint64_t w = fb->dirty_tiles[i];
        if (w != 0) count += __builtin_popcountll(w);
        fb->dirty_tiles[i] = 0;
        if ((size_t)i < n && out_bits != NULL) out_bits[i] = w;
    }
    fb->direct_publish_dirty = false;
    return count;
}

aerovm_machine_t *aerovm_framebuffer_machine(const aerovm_framebuffer_t *fb) {
    return fb != NULL ? fb->machine : NULL;
}

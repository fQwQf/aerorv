/* Pure-C ScreenT4 Stream V3 tile codec (32x32 tiles, zlib-wrapped op stream).
 * Wire-compatible with Java ScreenT4StreamCodec: decode supports all six ops; encode emits
 * solid/delta/raw/rgb565 tiles (lossless keyframes and P-frames). */
#include "aerovm_platform_internal.h"
#include <stdlib.h>
#include <string.h>

#define SS_TILE 32
#define SS_MAGIC 0x53
#define SS_VERSION 3
#define SS_FLAG_KEYFRAME 1
#define SS_FLAG_LOSSY 2
#define SS_OP_COPY 0x01
#define SS_OP_SOLID 0x02
#define SS_OP_PALETTE 0x03
#define SS_OP_XOR 0x04
#define SS_OP_RAW 0x05
#define SS_OP_RGB565 0x06
#define SS_MAX_INFLATED (8U * 1024U * 1024U)
#define SS_SENTINEL 0xFFFF

static uint16_t ss_rd16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static void ss_wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static bool ss_valid_res(int w, int h) { return w >= 16 && h >= 16 && w <= 1920 && h <= 1200; }
static int ss_tiles_x(int w) { return (w + SS_TILE - 1) / SS_TILE; }
static int ss_tiles_y(int h) { return (h + SS_TILE - 1) / SS_TILE; }

static bool ss_validate_raw(const uint8_t *raw, size_t len, int width, int height, int declared, int *ops_out) {
    if (len < 5 || raw[0] != SS_MAGIC || raw[1] != SS_VERSION) return false;
    int tx_n = ss_tiles_x(width), ty_n = ss_tiles_y(height);
    bool streaming = declared == SS_SENTINEL;
    size_t pos = 5; int ops = 0;
    while (streaming ? (pos < len) : (ops < declared)) {
        if (pos >= len) return false;
        uint8_t op = raw[pos++];
        if (op == SS_OP_COPY) {
            if (pos + 12 > len) return false;
            int sx = ss_rd16(raw + pos), sy = ss_rd16(raw + pos + 2), rw = ss_rd16(raw + pos + 4), rh = ss_rd16(raw + pos + 6);
            int dx = ss_rd16(raw + pos + 8), dy = ss_rd16(raw + pos + 10); pos += 12;
            if (rw <= 0 || rh <= 0 || sx + rw > width || sy + rh > height || dx + rw > width || dy + rh > height) return false;
        } else if (op == SS_OP_SOLID) {
            if (pos + 5 > len) return false;
            int tx = raw[pos], ty = raw[pos + 1]; pos += 5;
            if (tx >= tx_n || ty >= ty_n) return false;
        } else if (op == SS_OP_PALETTE) {
            if (pos + 3 > len) return false;
            int tx = raw[pos++], ty = raw[pos++], count = (raw[pos++] & 0xFF) + 1;
            if (tx >= tx_n || ty >= ty_n) return false;
            int tw = width - tx * SS_TILE < SS_TILE ? width - tx * SS_TILE : SS_TILE;
            int th = height - ty * SS_TILE < SS_TILE ? height - ty * SS_TILE : SS_TILE;
            int total = tw * th, pbytes = count * 3, ibytes = count <= 16 ? (total + 1) / 2 : total;
            if (pos + (size_t)pbytes + (size_t)ibytes > len) return false;
            if (count <= 16) {
                for (int p = 0; p < total; ++p) {
                    uint8_t b = raw[pos + pbytes + (p >> 1)];
                    int idx = (p & 1) ? (b & 0xF) : (b >> 4);
                    if (idx >= count) return false;
                }
            } else if (count < 256) {
                for (int p = 0; p < total; ++p) if (raw[pos + pbytes + p] >= count) return false;
            }
            pos += (size_t)pbytes + (size_t)ibytes;
        } else if (op == SS_OP_XOR || op == SS_OP_RAW) {
            if (pos + 2 > len) return false;
            int tx = raw[pos++], ty = raw[pos++];
            if (tx >= tx_n || ty >= ty_n) return false;
            int tw = width - tx * SS_TILE < SS_TILE ? width - tx * SS_TILE : SS_TILE;
            int th = height - ty * SS_TILE < SS_TILE ? height - ty * SS_TILE : SS_TILE;
            size_t need = (size_t)tw * (size_t)th * 3U;
            if (pos + need > len) return false;
            pos += need;
        } else if (op == SS_OP_RGB565) {
            if (pos + 2 > len) return false;
            int tx = raw[pos++], ty = raw[pos++];
            if (tx >= tx_n || ty >= ty_n) return false;
            int tw = width - tx * SS_TILE < SS_TILE ? width - tx * SS_TILE : SS_TILE;
            int th = height - ty * SS_TILE < SS_TILE ? height - ty * SS_TILE : SS_TILE;
            size_t need = (size_t)tw * (size_t)th * 2U;
            if (pos + need > len) return false;
            pos += need;
        } else return false;
        ops++;
    }
    if (!streaming && (ops != declared || pos != len)) return false;
    if (streaming && pos != len) return false;
    if (ops_out) *ops_out = ops;
    return true;
}

typedef struct ss_encoder {
    uint8_t *buf; size_t pos, cap;
    aerovm_screen_stream_info_t info;
} ss_encoder_t;
static bool ss_ensure(ss_encoder_t *e, size_t extra) {
    if (e->pos + extra <= e->cap) return true;
    size_t nc = e->cap ? e->cap * 2 : 1024; while (nc < e->pos + extra) nc *= 2;
    uint8_t *nb = (uint8_t *)realloc(e->buf, nc); if (!nb) return false; e->buf = nb; e->cap = nc; return true;
}
uint8_t *aerovm_screen_stream_encode(const uint32_t *cur, const uint32_t *ref, int width, int height,
                                      bool keyframe, bool allow_lossy, size_t *out_len,
                                      aerovm_screen_stream_info_t *info) {
    if (out_len) *out_len = 0;
    if (!cur || !ss_valid_res(width, height)) return NULL;
    ss_encoder_t e; memset(&e, 0, sizeof(e));
    e.cap = 64 + (size_t)width * height * 3U / 2U;
    e.buf = (uint8_t *)malloc(e.cap); if (!e.buf) return NULL;
    memset(e.buf, 0, 5); e.pos = 5;
    e.info.keyframe = keyframe;
    int tx_n = ss_tiles_x(width), ty_n = ss_tiles_y(height);
    uint16_t ops = 0;
    for (int ty = 0; ty < ty_n; ++ty) {
        for (int tx = 0; tx < tx_n; ++tx) {
            int px = tx * SS_TILE, py = ty * SS_TILE;
            int tw = width - px < SS_TILE ? width - px : SS_TILE;
            int th = height - py < SS_TILE ? height - py : SS_TILE;
            uint32_t first = cur[(size_t)py * width + px] & 0xFFFFFFU;
            bool solid = true; int unchanged = 0, total = tw * th;
            for (int r = 0; r < th && solid; ++r)
                for (int c = 0; c < tw; ++c) if ((cur[(size_t)(py + r) * width + px + c] & 0xFFFFFFU) != first) { solid = false; break; }
            if (!keyframe && ref) {
                bool same = true;
                for (int r = 0; r < th && same; ++r)
                    for (int c = 0; c < tw; ++c) {
                        uint32_t a = cur[(size_t)(py + r) * width + px + c], b = ref[(size_t)(py + r) * width + px + c];
                        if ((a & 0xFFFFFFU) != (b & 0xFFFFFFU)) same = false;
                        if ((a & 0xFFFFFFU) == (b & 0xFFFFFFU)) unchanged++;
                    }
                if (same) { e.info.hash_skipped++; continue; }
            }
            if (solid) {
                if (!ss_ensure(&e, 6)) { free(e.buf); return NULL; }
                e.buf[e.pos++] = SS_OP_SOLID; e.buf[e.pos++] = (uint8_t)tx; e.buf[e.pos++] = (uint8_t)ty;
                e.buf[e.pos++] = (uint8_t)(first >> 16); e.buf[e.pos++] = (uint8_t)(first >> 8); e.buf[e.pos++] = (uint8_t)first;
                e.info.solid_tiles++; ops++;
            } else if (!keyframe && ref && unchanged * 100 >= total * 40) {
                if (!ss_ensure(&e, 3 + (size_t)total * 3)) { free(e.buf); return NULL; }
                e.buf[e.pos++] = SS_OP_XOR; e.buf[e.pos++] = (uint8_t)tx; e.buf[e.pos++] = (uint8_t)ty;
                for (int r = 0; r < th; ++r) for (int c = 0; c < tw; ++c) {
                    size_t idx = (size_t)(py + r) * width + px + c;
                    uint32_t v = (cur[idx] ^ ref[idx]) & 0xFFFFFFU;
                    e.buf[e.pos++] = (uint8_t)(v >> 16); e.buf[e.pos++] = (uint8_t)(v >> 8); e.buf[e.pos++] = (uint8_t)v;
                }
                e.info.xor_tiles++; ops++;
            } else if (allow_lossy) {
                if (!ss_ensure(&e, 3 + (size_t)total * 2)) { free(e.buf); return NULL; }
                e.buf[e.pos++] = SS_OP_RGB565; e.buf[e.pos++] = (uint8_t)tx; e.buf[e.pos++] = (uint8_t)ty;
                for (int r = 0; r < th; ++r) for (int c = 0; c < tw; ++c) {
                    uint32_t p = cur[(size_t)(py + r) * width + px + c];
                    int r5 = (p >> 19) & 0x1F, g6 = (p >> 10) & 0x3F, b5 = (p >> 3) & 0x1F;
                    uint16_t v = (uint16_t)((r5 << 11) | (g6 << 5) | b5);
                    e.buf[e.pos++] = (uint8_t)v; e.buf[e.pos++] = (uint8_t)(v >> 8);
                }
                e.info.rgb565_tiles++; e.info.lossy = true; ops++;
            } else {
                if (!ss_ensure(&e, 3 + (size_t)total * 3)) { free(e.buf); return NULL; }
                e.buf[e.pos++] = SS_OP_RAW; e.buf[e.pos++] = (uint8_t)tx; e.buf[e.pos++] = (uint8_t)ty;
                for (int r = 0; r < th; ++r) for (int c = 0; c < tw; ++c) {
                    uint32_t p = cur[(size_t)(py + r) * width + px + c];
                    e.buf[e.pos++] = (uint8_t)(p >> 16); e.buf[e.pos++] = (uint8_t)(p >> 8); e.buf[e.pos++] = (uint8_t)p;
                }
                e.info.raw_tiles++; ops++;
            }
        }
    }
    if (ops == 0 && !keyframe) { free(e.buf); return NULL; }
    e.buf[0] = SS_MAGIC; e.buf[1] = SS_VERSION;
    e.buf[2] = (uint8_t)((keyframe ? SS_FLAG_KEYFRAME : 0) | (e.info.lossy ? SS_FLAG_LOSSY : 0));
    ss_wr16(e.buf + 3, ops < SS_SENTINEL ? ops : SS_SENTINEL);
    e.info.op_count = ops;
    size_t clen = 0;
    uint8_t *comp = aerovm_zlib_compress_stored(e.buf, e.pos, &clen);
    free(e.buf);
    if (comp && out_len) *out_len = clen;
    if (comp && info) *info = e.info;
    return comp;
}

bool aerovm_screen_stream_validate(const uint8_t *payload, size_t len, int width, int height) {
    if (!payload || !ss_valid_res(width, height) || len == 0 || len > 512U * 24576U) return false;
    size_t rawlen = 0; uint8_t *raw = aerovm_zlib_decompress(payload, len, &rawlen, SS_MAX_INFLATED);
    if (!raw) return false;
    bool ok = ss_validate_raw(raw, rawlen, width, height, rawlen >= 5 ? ss_rd16(raw + 3) : 0, NULL);
    free(raw);
    return ok;
}

bool aerovm_screen_stream_decode(const uint8_t *payload, size_t len, int width, int height,
                                  uint32_t *pixels, aerovm_screen_stream_info_t *info) {
    if (!payload || !pixels || !ss_valid_res(width, height) || len == 0 || len > 512U * 24576U) return false;
    size_t rawlen = 0; uint8_t *raw = aerovm_zlib_decompress(payload, len, &rawlen, SS_MAX_INFLATED);
    if (!raw) return false;
    if (rawlen < 5 || raw[0] != SS_MAGIC || raw[1] != SS_VERSION) { free(raw); return false; }
    int declared = ss_rd16(raw + 3);
    int expected_ops = 0;
    if (!ss_validate_raw(raw, rawlen, width, height, declared, &expected_ops)) { free(raw); return false; }
    aerovm_screen_stream_info_t inf; memset(&inf, 0, sizeof(inf));
    inf.keyframe = (raw[2] & SS_FLAG_KEYFRAME) != 0;
    inf.lossy = (raw[2] & SS_FLAG_LOSSY) != 0;
    int min_y = height, max_y = -1;
    bool streaming = declared == SS_SENTINEL;
    size_t pos = 5; int applied = 0;
    while (streaming ? (pos < rawlen) : (applied < declared)) {
        uint8_t op = raw[pos++];
        if (op == SS_OP_COPY) {
            int sx = ss_rd16(raw + pos), sy = ss_rd16(raw + pos + 2), rw = ss_rd16(raw + pos + 4);
            int rh = ss_rd16(raw + pos + 6), dx = ss_rd16(raw + pos + 8), dy = ss_rd16(raw + pos + 10); pos += 12;
            if (!(sx == dx && sy == dy)) {
                if (dy > sy) {
                    for (int row = rh - 1; row >= 0; --row)
                        memmove(&pixels[(size_t)(dy + row) * width + dx], &pixels[(size_t)(sy + row) * width + sx], (size_t)rw * sizeof(uint32_t));
                } else {
                    for (int row = 0; row < rh; ++row)
                        memmove(&pixels[(size_t)(dy + row) * width + dx], &pixels[(size_t)(sy + row) * width + sx], (size_t)rw * sizeof(uint32_t));
                }
            }
            inf.copy_rects++;
            if (dy < min_y) min_y = dy;
            if (dy + rh - 1 > max_y) max_y = dy + rh - 1;
        } else if (op == SS_OP_SOLID) {
            int tx = raw[pos++], ty = raw[pos++]; uint32_t rgb = ((uint32_t)raw[pos] << 16) | ((uint32_t)raw[pos+1] << 8) | raw[pos+2]; pos += 3;
            int px = tx * SS_TILE, py = ty * SS_TILE;
            int tw = width - px < SS_TILE ? width - px : SS_TILE, th = height - py < SS_TILE ? height - py : SS_TILE;
            for (int r = 0; r < th; ++r) for (int c = 0; c < tw; ++c) pixels[(size_t)(py + r) * width + px + c] = 0xFF000000U | rgb;
            inf.solid_tiles++;
            if (py < min_y) min_y = py;
            if (py + th - 1 > max_y) max_y = py + th - 1;
        } else if (op == SS_OP_PALETTE) {
            int tx = raw[pos++], ty = raw[pos++], count = raw[pos++] + 1;
            int px = tx * SS_TILE, py = ty * SS_TILE;
            int tw = width - px < SS_TILE ? width - px : SS_TILE, th = height - py < SS_TILE ? height - py : SS_TILE;
            const uint8_t *pal = raw + pos; pos += (size_t)count * 3;
            if (count <= 16) {
                size_t idxpos = pos; int pidx = 0;
                for (int r = 0; r < th; ++r) for (int c = 0; c < tw; ++c) {
                    uint8_t b = raw[idxpos + (pidx >> 1)];
                    int idx = (pidx & 1) ? (b & 0xF) : (b >> 4); pidx++;
                    pixels[(size_t)(py + r) * width + px + c] = 0xFF000000U | ((uint32_t)pal[idx*3] << 16) | ((uint32_t)pal[idx*3+1] << 8) | pal[idx*3+2];
                }
                pos += ((size_t)tw * th + 1) / 2; inf.pal4_tiles++;
            } else {
                for (int r = 0; r < th; ++r) for (int c = 0; c < tw; ++c) {
                    int idx = raw[pos++];
                    pixels[(size_t)(py + r) * width + px + c] = 0xFF000000U | ((uint32_t)pal[idx*3] << 16) | ((uint32_t)pal[idx*3+1] << 8) | pal[idx*3+2];
                }
                inf.pal8_tiles++;
            }
            if (py < min_y) min_y = py;
            if (py + th - 1 > max_y) max_y = py + th - 1;
        } else if (op == SS_OP_XOR || op == SS_OP_RAW) {
            int tx = raw[pos++], ty = raw[pos++];
            int px = tx * SS_TILE, py = ty * SS_TILE;
            int tw = width - px < SS_TILE ? width - px : SS_TILE, th = height - py < SS_TILE ? height - py : SS_TILE;
            for (int r = 0; r < th; ++r) for (int c = 0; c < tw; ++c) {
                uint32_t rgb = ((uint32_t)raw[pos] << 16) | ((uint32_t)raw[pos+1] << 8) | raw[pos+2]; pos += 3;
                size_t idx = (size_t)(py + r) * width + px + c;
                if (op == SS_OP_XOR) pixels[idx] = 0xFF000000U | ((pixels[idx] ^ rgb) & 0xFFFFFFU);
                else pixels[idx] = 0xFF000000U | rgb;
            }
            if (op == SS_OP_XOR) inf.xor_tiles++; else inf.raw_tiles++;
            if (py < min_y) min_y = py;
            if (py + th - 1 > max_y) max_y = py + th - 1;
        } else if (op == SS_OP_RGB565) {
            int tx = raw[pos++], ty = raw[pos++];
            int px = tx * SS_TILE, py = ty * SS_TILE;
            int tw = width - px < SS_TILE ? width - px : SS_TILE, th = height - py < SS_TILE ? height - py : SS_TILE;
            for (int r = 0; r < th; ++r) for (int c = 0; c < tw; ++c) {
                uint16_t v = (uint16_t)(raw[pos] | ((uint16_t)raw[pos+1] << 8)); pos += 2;
                int r5 = (v >> 11) & 0x1F, g6 = (v >> 5) & 0x3F, b5 = v & 0x1F;
                uint32_t rr = (uint32_t)((r5 << 3) | (r5 >> 2)), gg = (uint32_t)((g6 << 2) | (g6 >> 4)), bb = (uint32_t)((b5 << 3) | (b5 >> 2));
                pixels[(size_t)(py + r) * width + px + c] = 0xFF000000U | (rr << 16) | (gg << 8) | bb;
            }
            inf.rgb565_tiles++;
            if (py < min_y) min_y = py;
            if (py + th - 1 > max_y) max_y = py + th - 1;
        }
        applied++;
    }
    inf.op_count = applied;
    inf.dirty_min_y = min_y <= max_y ? min_y : 0;
    inf.dirty_max_y = min_y <= max_y ? max_y : -1;
    if (info) *info = inf;
    free(raw);
    return true;
}
int aerovm_screen_stream_chunk_count(size_t payload_len) {
    if (payload_len == 0 || payload_len > 512U * 24576U) return 0;
    return (int)((payload_len + 24575U) / 24576U);
}
int aerovm_screen_stream_slice_chunk(const uint8_t *payload, size_t len, int index, uint8_t *out, size_t cap) {
    if (!payload || !out || index < 0) return 0;
    size_t off = (size_t)index * 24576U;
    if (off >= len) return 0;
    size_t n = len - off; if (n > 24576U) n = 24576U; if (n > cap) return 0;
    memcpy(out, payload + off, n);
    return (int)n;
}

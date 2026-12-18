#ifndef OCRISCV_SNAP_CODEC_H
#define OCRISCV_SNAP_CODEC_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct { uint8_t *data; size_t len, cap; bool fail; } snapw_t;
static inline bool snapw_reserve(snapw_t *w, size_t extra) {
    if (w->fail) return false;
    if (extra > SIZE_MAX - w->len) { w->fail = true; return false; }
    size_t need = w->len + extra;
    if (need <= w->cap) return true;
    size_t nc = w->cap ? w->cap : 128U;
    while (nc < need) { if (nc > SIZE_MAX / 2U) { nc = need; break; } nc *= 2U; }
    uint8_t *nd = (uint8_t *)realloc(w->data, nc);
    if (nd == NULL) { w->fail = true; return false; }
    w->data = nd; w->cap = nc;
    return true;
}
static inline void snapw_put(snapw_t *w, const void *src, size_t n) {
    if (n == 0U) return;
    if (!snapw_reserve(w, n)) return;
    memcpy(w->data + w->len, src, n);
    w->len += n;
}
static inline void snapw_u8(snapw_t *w, uint8_t v) { snapw_put(w, &v, 1U); }
static inline void snapw_u32(snapw_t *w, uint32_t v) {
    uint8_t b[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    snapw_put(w, b, 4U);
}
static inline void snapw_u64(snapw_t *w, uint64_t v) {
    uint8_t b[8];
    for (unsigned i = 0U; i < 8U; ++i) b[i] = (uint8_t)(v >> (8U * i));
    snapw_put(w, b, 8U);
}
static inline bool snapw_finish(snapw_t *w, uint8_t **out, size_t *out_len) {
    if (w->fail) { free(w->data); w->data = NULL; w->len = w->cap = 0U; return false; }
    if (w->data == NULL) { w->data = (uint8_t *)malloc(1U); w->cap = 1U; }
    if (w->data == NULL) return false;
    *out = w->data;
    if (out_len != NULL) *out_len = w->len;
    w->data = NULL; w->len = w->cap = 0U;
    return true;
}

typedef struct { const uint8_t *data; size_t len, pos; bool fail; } snapr_t;
static inline void snapr_init(snapr_t *r, const uint8_t *data, size_t len) {
    r->data = data; r->len = len; r->pos = 0U; r->fail = data == NULL;
}
static inline bool snapr_get(snapr_t *r, void *dst, size_t n) {
    if (r->fail || n > r->len - r->pos) { r->fail = true; return false; }
    if (n > 0U && dst != NULL) memcpy(dst, r->data + r->pos, n);
    r->pos += n;
    return true;
}
static inline uint8_t snapr_u8(snapr_t *r) { uint8_t v = 0; (void)snapr_get(r, &v, 1U); return v; }
static inline uint32_t snapr_u32(snapr_t *r) {
    uint8_t b[4] = {0, 0, 0, 0};
    (void)snapr_get(r, b, 4U);
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static inline uint64_t snapr_u64(snapr_t *r) {
    uint8_t b[8];
    memset(b, 0, sizeof(b));
    (void)snapr_get(r, b, 8U);
    uint64_t v = 0;
    for (int i = 7; i >= 0; --i) v = (v << 8) | b[i];
    return v;
}
static inline bool snapr_done(const snapr_t *r) { return !r->fail && r->pos == r->len; }
#endif

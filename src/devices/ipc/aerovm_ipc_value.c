/* Pure-C OpenComputers tagged value constructor and OCV1 tuple wire codec. */
#include "aerovm.h"
#include <float.h>
#include <stdlib.h>
#include <string.h>

#define OCV_MAX_DEPTH 16
#define OCV_MAX_COUNT 65536U

static aerovm_ipc_value_t *ocv_alloc(uint8_t tag) {
    aerovm_ipc_value_t *v = (aerovm_ipc_value_t *)calloc(1, sizeof(*v));
    if (v) v->tag = tag;
    return v;
}
aerovm_ipc_value_t *aerovm_ipc_value_nil(void) { return ocv_alloc(AEROVM_OC_TAG_NIL); }
aerovm_ipc_value_t *aerovm_ipc_value_bool(bool v) { return ocv_alloc(v ? AEROVM_OC_TAG_TRUE : AEROVM_OC_TAG_FALSE); }
aerovm_ipc_value_t *aerovm_ipc_value_int(int64_t v) { aerovm_ipc_value_t *x = ocv_alloc(AEROVM_OC_TAG_INT64); if (x) x->u.i64 = v; return x; }
aerovm_ipc_value_t *aerovm_ipc_value_double(double v) { aerovm_ipc_value_t *x = ocv_alloc(AEROVM_OC_TAG_DOUBLE); if (x) x->u.f64 = v; return x; }
aerovm_ipc_value_t *aerovm_ipc_value_string(const char *s) {
    if (!s) s = "";
    size_t len = strlen(s);
    aerovm_ipc_value_t *x = ocv_alloc(AEROVM_OC_TAG_STRING);
    if (!x) return NULL;
    x->u.str.data = (char *)malloc(len + 1U);
    if (!x->u.str.data) { free(x); return NULL; }
    memcpy(x->u.str.data, s, len); x->u.str.data[len] = 0; x->u.str.len = len;
    return x;
}
aerovm_ipc_value_t *aerovm_ipc_value_bytes(const void *data, size_t len) {
    aerovm_ipc_value_t *x = ocv_alloc(AEROVM_OC_TAG_BYTES);
    if (!x) return NULL;
    x->u.bytes.data = (uint8_t *)malloc(len > 0 ? len : 1U);
    if (!x->u.bytes.data) { free(x); return NULL; }
    if (len > 0 && data) memcpy(x->u.bytes.data, data, len);
    x->u.bytes.len = len;
    return x;
}
aerovm_ipc_value_t *aerovm_ipc_value_array(void) { return ocv_alloc(AEROVM_OC_TAG_ARRAY); }
aerovm_ipc_value_t *aerovm_ipc_value_map(void) { return ocv_alloc(AEROVM_OC_TAG_MAP); }
aerovm_ipc_value_t *aerovm_ipc_value_userdata(uint32_t handle) { aerovm_ipc_value_t *x = ocv_alloc(AEROVM_OC_TAG_USERDATA); if (x) x->u.handle = handle; return x; }
void aerovm_ipc_value_destroy(aerovm_ipc_value_t *v) {
    if (!v) return;
    if (v->tag == AEROVM_OC_TAG_STRING) free(v->u.str.data);
    else if (v->tag == AEROVM_OC_TAG_BYTES) free(v->u.bytes.data);
    else if (v->tag == AEROVM_OC_TAG_ARRAY) {
        for (size_t i = 0; i < v->u.array.count; ++i) aerovm_ipc_value_destroy(v->u.array.items[i]);
        free(v->u.array.items);
    } else if (v->tag == AEROVM_OC_TAG_MAP) {
        for (size_t i = 0; i < v->u.map.count; ++i) {
            aerovm_ipc_value_destroy(v->u.map.keys[i]);
            aerovm_ipc_value_destroy(v->u.map.vals[i]);
        }
        free(v->u.map.keys); free(v->u.map.vals);
    }
    free(v);
}
aerovm_ipc_value_t *aerovm_ipc_value_clone(const aerovm_ipc_value_t *v) {
    if (!v) return NULL;
    switch (v->tag) {
    case AEROVM_OC_TAG_NIL: return aerovm_ipc_value_nil();
    case AEROVM_OC_TAG_FALSE: return aerovm_ipc_value_bool(false);
    case AEROVM_OC_TAG_TRUE: return aerovm_ipc_value_bool(true);
    case AEROVM_OC_TAG_INT64: return aerovm_ipc_value_int(v->u.i64);
    case AEROVM_OC_TAG_DOUBLE: return aerovm_ipc_value_double(v->u.f64);
    case AEROVM_OC_TAG_STRING: {
        aerovm_ipc_value_t *x = ocv_alloc(AEROVM_OC_TAG_STRING);
        if (!x) return NULL;
        x->u.str.data = (char *)malloc(v->u.str.len + 1U);
        if (!x->u.str.data) { free(x); return NULL; }
        memcpy(x->u.str.data, v->u.str.data, v->u.str.len); x->u.str.data[v->u.str.len] = 0;
        x->u.str.len = v->u.str.len; return x;
    }
    case AEROVM_OC_TAG_BYTES: return aerovm_ipc_value_bytes(v->u.bytes.data, v->u.bytes.len);
    case AEROVM_OC_TAG_USERDATA: return aerovm_ipc_value_userdata(v->u.handle);
    case AEROVM_OC_TAG_ARRAY: {
        aerovm_ipc_value_t *x = aerovm_ipc_value_array();
        if (!x) return NULL;
        for (size_t i = 0; i < v->u.array.count; ++i) {
            aerovm_ipc_value_t *c = aerovm_ipc_value_clone(v->u.array.items[i]);
            if (!c || !aerovm_ipc_value_array_append(x, c)) { aerovm_ipc_value_destroy(c); aerovm_ipc_value_destroy(x); return NULL; }
        }
        return x;
    }
    case AEROVM_OC_TAG_MAP: {
        aerovm_ipc_value_t *x = aerovm_ipc_value_map();
        if (!x) return NULL;
        for (size_t i = 0; i < v->u.map.count; ++i) {
            aerovm_ipc_value_t *k = aerovm_ipc_value_clone(v->u.map.keys[i]);
            aerovm_ipc_value_t *val = aerovm_ipc_value_clone(v->u.map.vals[i]);
            if (!k || !val || !aerovm_ipc_value_map_put(x, k, val)) {
                aerovm_ipc_value_destroy(k); aerovm_ipc_value_destroy(val); aerovm_ipc_value_destroy(x); return NULL;
            }
        }
        return x;
    }
    default: return NULL;
    }
}
bool aerovm_ipc_value_array_append(aerovm_ipc_value_t *arr, aerovm_ipc_value_t *item) {
    if (!arr || arr->tag != AEROVM_OC_TAG_ARRAY || !item) { aerovm_ipc_value_destroy(item); return false; }
    if (arr->u.array.count == arr->u.array.cap) {
        size_t nc = arr->u.array.cap ? arr->u.array.cap * 2U : 8U;
        aerovm_ipc_value_t **ni = (aerovm_ipc_value_t **)realloc(arr->u.array.items, nc * sizeof(*ni));
        if (!ni) { aerovm_ipc_value_destroy(item); return false; }
        arr->u.array.items = ni; arr->u.array.cap = nc;
    }
    arr->u.array.items[arr->u.array.count++] = item;
    return true;
}
bool aerovm_ipc_value_map_put(aerovm_ipc_value_t *map, aerovm_ipc_value_t *key, aerovm_ipc_value_t *val) {
    if (!map || map->tag != AEROVM_OC_TAG_MAP || !key || !val) { aerovm_ipc_value_destroy(key); aerovm_ipc_value_destroy(val); return false; }
    if (map->u.map.count == map->u.map.cap) {
        size_t nc = map->u.map.cap ? map->u.map.cap * 2U : 8U;
        aerovm_ipc_value_t **nk = (aerovm_ipc_value_t **)realloc(map->u.map.keys, nc * sizeof(*nk));
        if (!nk) { aerovm_ipc_value_destroy(key); aerovm_ipc_value_destroy(val); return false; }
        map->u.map.keys = nk;
        aerovm_ipc_value_t **nv = (aerovm_ipc_value_t **)realloc(map->u.map.vals, nc * sizeof(*nv));
        if (!nv) { aerovm_ipc_value_destroy(key); aerovm_ipc_value_destroy(val); return false; }
        map->u.map.vals = nv; map->u.map.cap = nc;
    }
    size_t i = map->u.map.count++;
    map->u.map.keys[i] = key; map->u.map.vals[i] = val;
    return true;
}
void aerovm_ipc_buf_free(aerovm_ipc_buf_t *buf) {
    if (!buf) return;
    free(buf->data); buf->data = NULL; buf->len = buf->cap = 0;
}
static bool ocv_buf_reserve(aerovm_ipc_buf_t *b, size_t add) {
    if (add > SIZE_MAX - b->len) return false;
    size_t need = b->len + add;
    if (need <= b->cap) return true;
    size_t nc = b->cap ? b->cap : 64U;
    while (nc < need) { if (nc > SIZE_MAX / 2U) { nc = need; break; } nc *= 2U; }
    uint8_t *nd = (uint8_t *)realloc(b->data, nc);
    if (!nd) return false;
    b->data = nd; b->cap = nc;
    return true;
}
static bool ocv_put_u8(aerovm_ipc_buf_t *b, uint8_t v) { if (!ocv_buf_reserve(b, 1)) return false; b->data[b->len++] = v; return true; }
static bool ocv_put_u16(aerovm_ipc_buf_t *b, uint16_t v) { if (!ocv_buf_reserve(b, 2)) return false; b->data[b->len++]=(uint8_t)v; b->data[b->len++]=(uint8_t)(v>>8); return true; }
static bool ocv_put_u32(aerovm_ipc_buf_t *b, uint32_t v) {
    if (!ocv_buf_reserve(b, 4)) return false;
    b->data[b->len++]=(uint8_t)v; b->data[b->len++]=(uint8_t)(v>>8);
    b->data[b->len++]=(uint8_t)(v>>16); b->data[b->len++]=(uint8_t)(v>>24);
    return true;
}
static bool ocv_put_u64(aerovm_ipc_buf_t *b, uint64_t v) { return ocv_put_u32(b, (uint32_t)v) && ocv_put_u32(b, (uint32_t)(v >> 32)); }
static bool ocv_put_span(aerovm_ipc_buf_t *b, const void *src, size_t len) {
    if (!ocv_buf_reserve(b, len)) return false;
    if (len > 0) memcpy(b->data + b->len, src, len);
    b->len += len; return true;
}
static bool ocv_encode_value(aerovm_ipc_buf_t *b, const aerovm_ipc_value_t *v, int depth) {
    if (!v || depth >= OCV_MAX_DEPTH) return ocv_put_u8(b, AEROVM_OC_TAG_NIL);
    switch (v->tag) {
    case AEROVM_OC_TAG_NIL: case AEROVM_OC_TAG_FALSE: case AEROVM_OC_TAG_TRUE:
        return ocv_put_u8(b, v->tag);
    case AEROVM_OC_TAG_INT64: return ocv_put_u8(b, v->tag) && ocv_put_u64(b, (uint64_t)v->u.i64);
    case AEROVM_OC_TAG_DOUBLE: {
        uint64_t bits = 0; memcpy(&bits, &v->u.f64, sizeof(bits));
        return ocv_put_u8(b, v->tag) && ocv_put_u64(b, bits);
    }
    case AEROVM_OC_TAG_STRING:
        if (v->u.str.len > UINT32_MAX) return false;
        return ocv_put_u8(b, v->tag) && ocv_put_u32(b, (uint32_t)v->u.str.len) && ocv_put_span(b, v->u.str.data, v->u.str.len);
    case AEROVM_OC_TAG_BYTES:
        if (v->u.bytes.len > UINT32_MAX) return false;
        return ocv_put_u8(b, v->tag) && ocv_put_u32(b, (uint32_t)v->u.bytes.len) && ocv_put_span(b, v->u.bytes.data, v->u.bytes.len);
    case AEROVM_OC_TAG_MAP:
        if (v->u.map.count > UINT32_MAX) return false;
        if (!ocv_put_u8(b, v->tag) || !ocv_put_u32(b, (uint32_t)v->u.map.count)) return false;
        for (size_t i = 0; i < v->u.map.count; ++i) {
            if (!ocv_encode_value(b, v->u.map.keys[i], depth + 1) ||
                !ocv_encode_value(b, v->u.map.vals[i], depth + 1)) return false;
        }
        return true;
    case AEROVM_OC_TAG_ARRAY:
        if (v->u.array.count > UINT32_MAX) return false;
        if (!ocv_put_u8(b, v->tag) || !ocv_put_u32(b, (uint32_t)v->u.array.count)) return false;
        for (size_t i = 0; i < v->u.array.count; ++i) {
            if (!ocv_encode_value(b, v->u.array.items[i], depth + 1)) return false;
        }
        return true;
    case AEROVM_OC_TAG_USERDATA:
        return ocv_put_u8(b, v->tag) && ocv_put_u32(b, v->u.handle);
    default:
        return ocv_put_u8(b, AEROVM_OC_TAG_NIL);
    }
}
bool aerovm_oc_tuple_encode(const aerovm_ipc_value_t *const *values, size_t count, aerovm_ipc_buf_t *out) {
    if (!out) return false;
    out->data = NULL; out->len = out->cap = 0;
    if (count > 65535U) count = 65535U;
    if (!ocv_put_u16(out, (uint16_t)count)) return false;
    for (size_t i = 0; i < count; ++i) {
        if (!ocv_encode_value(out, values ? values[i] : NULL, 0)) { aerovm_ipc_buf_free(out); return false; }
    }
    return true;
}
typedef struct ocv_cursor { const uint8_t *data; size_t pos, end; } ocv_cursor_t;
static bool ocv_need(const ocv_cursor_t *c, size_t n) { return c->pos <= c->end && n <= c->end - c->pos; }
static bool ocv_get_u8(ocv_cursor_t *c, uint8_t *out) { if (!ocv_need(c, 1)) return false; *out = c->data[c->pos++]; return true; }
static bool ocv_get_u16(ocv_cursor_t *c, uint16_t *out) { if (!ocv_need(c, 2)) return false; *out = (uint16_t)(c->data[c->pos] | ((uint16_t)c->data[c->pos+1] << 8)); c->pos += 2; return true; }
static bool ocv_get_u32(ocv_cursor_t *c, uint32_t *out) {
    if (!ocv_need(c, 4)) return false;
    const uint8_t *p = c->data + c->pos; c->pos += 4;
    *out = (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
    return true;
}
static bool ocv_get_u64(ocv_cursor_t *c, uint64_t *out) {
    uint32_t lo = 0, hi = 0;
    if (!ocv_get_u32(c, &lo) || !ocv_get_u32(c, &hi)) return false;
    *out = (uint64_t)lo | ((uint64_t)hi << 32); return true;
}
static aerovm_ipc_value_t *ocv_decode_value(ocv_cursor_t *c, int depth) {
    if (depth >= OCV_MAX_DEPTH) return NULL;
    uint8_t tag = 0;
    if (!ocv_get_u8(c, &tag)) return NULL;
    switch (tag) {
    case AEROVM_OC_TAG_NIL: return aerovm_ipc_value_nil();
    case AEROVM_OC_TAG_FALSE: return aerovm_ipc_value_bool(false);
    case AEROVM_OC_TAG_TRUE: return aerovm_ipc_value_bool(true);
    case AEROVM_OC_TAG_INT64: { uint64_t u = 0; if (!ocv_get_u64(c, &u)) return NULL; aerovm_ipc_value_t *v = aerovm_ipc_value_int((int64_t)u); return v; }
    case AEROVM_OC_TAG_DOUBLE: {
        uint64_t bits = 0; if (!ocv_get_u64(c, &bits)) return NULL;
        double d = 0; memcpy(&d, &bits, sizeof(d)); return aerovm_ipc_value_double(d);
    }
    case AEROVM_OC_TAG_STRING: {
        uint32_t len = 0; if (!ocv_get_u32(c, &len) || !ocv_need(c, len) || len > 16U * 1024U * 1024U) return NULL;
        aerovm_ipc_value_t *v = ocv_alloc(AEROVM_OC_TAG_STRING);
        if (!v) return NULL;
        v->u.str.data = (char *)malloc((size_t)len + 1U);
        if (!v->u.str.data) { free(v); return NULL; }
        memcpy(v->u.str.data, c->data + c->pos, len); v->u.str.data[len] = 0; v->u.str.len = len;
        c->pos += len; return v;
    }
    case AEROVM_OC_TAG_BYTES: {
        uint32_t len = 0; if (!ocv_get_u32(c, &len) || !ocv_need(c, len)) return NULL;
        aerovm_ipc_value_t *v = aerovm_ipc_value_bytes(c->data + c->pos, len);
        if (!v) return NULL;
        c->pos += len; return v;
    }
    case AEROVM_OC_TAG_MAP: {
        uint32_t entries = 0; if (!ocv_get_u32(c, &entries) || entries > OCV_MAX_COUNT || entries > (c->end - c->pos) / 2U) return NULL;
        aerovm_ipc_value_t *m = aerovm_ipc_value_map();
        if (!m) return NULL;
        for (uint32_t i = 0; i < entries; ++i) {
            aerovm_ipc_value_t *k = ocv_decode_value(c, depth + 1);
            aerovm_ipc_value_t *val = ocv_decode_value(c, depth + 1);
            if (!k || !val || !aerovm_ipc_value_map_put(m, k, val)) {
                aerovm_ipc_value_destroy(k); aerovm_ipc_value_destroy(val); aerovm_ipc_value_destroy(m); return NULL;
            }
        }
        return m;
    }
    case AEROVM_OC_TAG_ARRAY: {
        uint32_t len = 0; if (!ocv_get_u32(c, &len) || len > OCV_MAX_COUNT || len > c->end - c->pos) return NULL;
        aerovm_ipc_value_t *a = aerovm_ipc_value_array();
        if (!a) return NULL;
        for (uint32_t i = 0; i < len; ++i) {
            aerovm_ipc_value_t *item = ocv_decode_value(c, depth + 1);
            if (!item || !aerovm_ipc_value_array_append(a, item)) { aerovm_ipc_value_destroy(item); aerovm_ipc_value_destroy(a); return NULL; }
        }
        return a;
    }
    case AEROVM_OC_TAG_USERDATA: { uint32_t h = 0; if (!ocv_get_u32(c, &h)) return NULL; return aerovm_ipc_value_userdata(h); }
    default: return NULL;
    }
}
bool aerovm_oc_tuple_decode(const uint8_t *data, size_t len, aerovm_ipc_value_t ***out_values, size_t *out_count) {
    if (!out_values || !out_count) return false;
    *out_values = NULL; *out_count = 0;
    if (!data || len == 0) return true;
    ocv_cursor_t c = { data, 0, len };
    uint16_t count = 0;
    if (!ocv_get_u16(&c, &count) || (size_t)count > len - c.pos) return false;
    aerovm_ipc_value_t **vals = count ? (aerovm_ipc_value_t **)calloc(count, sizeof(*vals)) : NULL;
    if (count && !vals) return false;
    for (uint16_t i = 0; i < count; ++i) {
        vals[i] = ocv_decode_value(&c, 0);
        if (!vals[i]) {
            for (uint16_t k = 0; k < i; ++k) aerovm_ipc_value_destroy(vals[k]);
            free(vals); return false;
        }
    }
    *out_values = vals; *out_count = count;
    return true;
}
void aerovm_oc_tuple_free(aerovm_ipc_value_t **values, size_t count) {
    if (!values) return;
    for (size_t i = 0; i < count; ++i) aerovm_ipc_value_destroy(values[i]);
    free(values);
}

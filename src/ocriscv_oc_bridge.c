/* Pure-C VirtIO OCB1 OpenComputers World Bridge channel. */
#include "ocriscv_multiport_internal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define OCB_HEADER_BYTES 16U
#define OCB_MAX_PAYLOAD (1024U * 1024U)
#define OCB_MAX_SIGNAL_RING 256U
#define OCB_MAX_SIGNAL_WAITS 8U
#define OCB_MAX_SIGNAL_PULL_MS 60000ULL

typedef struct ocb_signal {
    char *name;
    ocriscv_oc_value_t *args; /* array value owning cloned args */
} ocb_signal_t;
typedef struct ocb_wait {
    bool used;
    uint32_t req_id;
    uint64_t deadline_ns;
    char *filter;
} ocb_wait_t;
struct ocriscv_oc_bridge {
    ocriscv_mp_console_t mp;
    ocriscv_oc_bridge_host_t *host;
    uint8_t header_buf[OCB_HEADER_BYTES];
    int header_pos;
    bool reading_payload;
    uint32_t cur_version, cur_opcode, cur_req_id, cur_payload_len, payload_pos;
    uint8_t *payload_buf;
    size_t payload_cap;
    uint64_t skip_remaining;
    ocb_signal_t signals[OCB_MAX_SIGNAL_RING];
    uint32_t sig_head, sig_tail, sig_count;
    ocb_wait_t waits[OCB_MAX_SIGNAL_WAITS];
    bool signal_subscribed;
    uint64_t requests_total, direct_calls, server_thread_calls, errors_total;
    uint64_t signals_dropped, signals_pushed_async, frames_dropped;
};
static char *ocb_strdup(const char *s) {
    if (!s) return NULL;
    size_t n = strlen(s) + 1U;
    char *d = (char *)malloc(n);
    if (d) memcpy(d, s, n);
    return d;
}
static uint16_t ocb_le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t ocb_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static void ocb_wr16le(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void ocb_wr32le(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
size_t ocriscv_oc_bridge_build_frame(void *dst, size_t cap, uint16_t opcode, uint32_t req_id,
                                     const void *payload, size_t payload_len) {
    if (!dst || cap < OCB_HEADER_BYTES + payload_len) return 0;
    uint8_t *f = (uint8_t *)dst;
    ocb_wr32le(f, OCRISCV_OC_BRIDGE_MAGIC_OCB1);
    ocb_wr16le(f + 4, OCRISCV_OC_BRIDGE_PROTOCOL_VERSION);
    ocb_wr16le(f + 6, opcode);
    ocb_wr32le(f + 8, req_id);
    ocb_wr32le(f + 12, (uint32_t)payload_len);
    if (payload_len) memcpy(f + OCB_HEADER_BYTES, payload, payload_len);
    return OCB_HEADER_BYTES + payload_len;
}
static bool ocb_send_frame(ocriscv_oc_bridge_t *b, uint16_t opcode_raw, uint32_t req_id,
                           const uint8_t *payload, size_t payload_len, bool async_signal) {
    size_t total = OCB_HEADER_BYTES + payload_len;
    uint8_t *frame = (uint8_t *)malloc(total);
    if (!frame) { b->frames_dropped++; return false; }
    ocriscv_oc_bridge_build_frame(frame, total, opcode_raw, req_id, payload, payload_len);
    bool ok = ocriscv_mp_send_rx(&b->mp, frame, total, true, async_signal);
    free(frame);
    if (!ok) b->frames_dropped++;
    return ok;
}
static void ocb_send_tuple_reply(ocriscv_oc_bridge_t *b, uint16_t opcode, uint32_t req_id,
                                 const ocriscv_oc_value_t *const *values, size_t count) {
    ocriscv_oc_value_t **tuple = (ocriscv_oc_value_t **)calloc(count + 2U, sizeof(*tuple));
    if (!tuple) { b->errors_total++; return; }
    ocriscv_oc_value_t *okval = ocriscv_oc_value_bool(true);
    tuple[0] = okval;
    for (size_t i = 0; i < count; ++i) tuple[i + 1U] = (ocriscv_oc_value_t *)values[i];
    ocriscv_oc_buf_t buf;
    if (!ocriscv_oc_tuple_encode((const ocriscv_oc_value_t *const *)tuple, count + 1U, &buf)) {
        b->errors_total++; free(tuple); ocriscv_oc_value_destroy(okval); return;
    }
    if (buf.len > OCB_MAX_PAYLOAD) {
        ocriscv_oc_buf_free(&buf); free(tuple); ocriscv_oc_value_destroy(okval);
        b->errors_total++;
        return;
    }
    ocb_send_frame(b, (uint16_t)((opcode & OCRISCV_OC_BRIDGE_OPCODE_MASK) | OCRISCV_OC_BRIDGE_FLAG_REPLY),
                   req_id, buf.data, buf.len, false);
    ocriscv_oc_buf_free(&buf); free(tuple); ocriscv_oc_value_destroy(okval);
}
static void ocb_send_ok_empty(ocriscv_oc_bridge_t *b, uint16_t opcode, uint32_t req_id) {
    ocb_send_tuple_reply(b, opcode, req_id, NULL, 0);
}
static void ocb_send_ok_value(ocriscv_oc_bridge_t *b, uint16_t opcode, uint32_t req_id, const ocriscv_oc_value_t *v) {
    const ocriscv_oc_value_t *vals[1] = { v };
    ocb_send_tuple_reply(b, opcode, req_id, vals, v ? 1U : 0U);
}
static void ocb_send_error(ocriscv_oc_bridge_t *b, uint16_t opcode, uint32_t req_id, const char *msg) {
    if (!msg || !*msg) msg = "bridge error";
    ocriscv_oc_value_t *v[2];
    v[0] = ocriscv_oc_value_bool(false);
    v[1] = ocriscv_oc_value_string(msg);
    ocriscv_oc_buf_t buf;
    if (ocriscv_oc_tuple_encode((const ocriscv_oc_value_t *const *)v, 2U, &buf)) {
        ocb_send_frame(b, (uint16_t)((opcode & OCRISCV_OC_BRIDGE_OPCODE_MASK) | OCRISCV_OC_BRIDGE_FLAG_REPLY),
                       req_id, buf.data, buf.len, false);
        ocriscv_oc_buf_free(&buf);
    } else b->errors_total++;
    ocriscv_oc_value_destroy(v[0]); ocriscv_oc_value_destroy(v[1]);
}
static void ocb_send_signal_none(ocriscv_oc_bridge_t *b, uint32_t req_id) {
    ocriscv_oc_value_t *v[3];
    v[0] = ocriscv_oc_value_bool(false);
    v[1] = ocriscv_oc_value_nil();
    v[2] = ocriscv_oc_value_array();
    ocb_send_tuple_reply(b, OCRISCV_OC_OP_SIGNAL_PULL, req_id, (const ocriscv_oc_value_t *const *)v, 3U);
    ocriscv_oc_value_destroy(v[0]); ocriscv_oc_value_destroy(v[1]); ocriscv_oc_value_destroy(v[2]);
}
static void ocb_send_signal_match(ocriscv_oc_bridge_t *b, uint32_t req_id, const char *name,
                                  ocriscv_oc_value_t *args_array) {
    ocriscv_oc_value_t *v[3];
    v[0] = ocriscv_oc_value_bool(true);
    v[1] = ocriscv_oc_value_string(name);
    v[2] = args_array;
    ocb_send_tuple_reply(b, OCRISCV_OC_OP_SIGNAL_PULL, req_id, (const ocriscv_oc_value_t *const *)v, 3U);
    ocriscv_oc_value_destroy(v[0]); ocriscv_oc_value_destroy(v[1]);
}
static void ocb_free_signals(ocriscv_oc_bridge_t *b) {
    for (uint32_t i = 0; i < b->sig_count; ++i) {
        ocb_signal_t *s = &b->signals[(b->sig_head + i) % OCB_MAX_SIGNAL_RING];
        free(s->name); ocriscv_oc_value_destroy(s->args);
        s->name = NULL; s->args = NULL;
    }
    b->sig_head = b->sig_tail = b->sig_count = 0;
}
static void ocb_free_waits(ocriscv_oc_bridge_t *b) {
    for (uint32_t i = 0; i < OCB_MAX_SIGNAL_WAITS; ++i) {
        free(b->waits[i].filter); b->waits[i].filter = NULL; b->waits[i].used = false;
    }
}
static ocriscv_oc_value_t *ocb_build_args_array(const ocriscv_oc_value_t *const *args, size_t argc) {
    ocriscv_oc_value_t *arr = ocriscv_oc_value_array();
    if (!arr) return NULL;
    for (size_t i = 0; i < argc; ++i) {
        ocriscv_oc_value_t *c = ocriscv_oc_value_clone(args ? args[i] : NULL);
        if (!c || !ocriscv_oc_value_array_append(arr, c)) { ocriscv_oc_value_destroy(c); ocriscv_oc_value_destroy(arr); return NULL; }
    }
    return arr;
}
static bool ocb_arg_is_number(const ocriscv_oc_value_t *v) { return v && (v->tag == OCRISCV_OC_TAG_INT64 || v->tag == OCRISCV_OC_TAG_DOUBLE); }
static double ocb_arg_number(const ocriscv_oc_value_t *v, double def) {
    if (!v) return def;
    if (v->tag == OCRISCV_OC_TAG_INT64) return (double)v->u.i64;
    if (v->tag == OCRISCV_OC_TAG_DOUBLE) return v->u.f64;
    return def;
}
static int64_t ocb_arg_int64(const ocriscv_oc_value_t *v, int64_t def) {
    if (!v) return def;
    if (v->tag == OCRISCV_OC_TAG_INT64) return v->u.i64;
    if (v->tag == OCRISCV_OC_TAG_DOUBLE) return (int64_t)v->u.f64;
    return def;
}
static bool ocb_arg_bool(const ocriscv_oc_value_t *v, bool def) {
    if (!v) return def;
    if (v->tag == OCRISCV_OC_TAG_TRUE) return true;
    if (v->tag == OCRISCV_OC_TAG_FALSE) return false;
    if (v->tag == OCRISCV_OC_TAG_INT64) return v->u.i64 != 0;
    if (v->tag == OCRISCV_OC_TAG_DOUBLE) return v->u.f64 != 0.0;
    return def;
}
static const char *ocb_arg_string(const ocriscv_oc_value_t *v) {
    return (v && v->tag == OCRISCV_OC_TAG_STRING) ? v->u.str.data : NULL;
}
static void ocb_handle_signal_pull(ocriscv_oc_bridge_t *b, uint32_t req_id,
                                   const ocriscv_oc_value_t *const *args, size_t argc, uint64_t now_ns) {
    uint64_t timeout_ms = 0ULL;
    if (argc >= 1 && ocb_arg_is_number(args[0])) {
        int64_t t = ocb_arg_int64(args[0], 0);
        if (t < 0 || (uint64_t)t > OCB_MAX_SIGNAL_PULL_MS) timeout_ms = OCB_MAX_SIGNAL_PULL_MS;
        else timeout_ms = (uint64_t)t;
    }
    const char *filter = NULL;
    if (argc >= 2) { const char *s = ocb_arg_string(args[1]); if (s && *s) filter = s; }
    for (uint32_t i = 0; i < b->sig_count; ++i) {
        uint32_t idx = (b->sig_head + i) % OCB_MAX_SIGNAL_RING;
        ocb_signal_t *s = &b->signals[idx];
        if (!filter || strcmp(filter, s->name) == 0) {
            char *name = s->name; ocriscv_oc_value_t *arr = s->args;
            /* remove entry by shifting remaining */
            for (uint32_t k = i; k + 1U < b->sig_count; ++k) {
                uint32_t dst = (b->sig_head + k) % OCB_MAX_SIGNAL_RING;
                uint32_t src = (b->sig_head + k + 1U) % OCB_MAX_SIGNAL_RING;
                b->signals[dst] = b->signals[src];
            }
            b->sig_tail = (b->sig_tail + OCB_MAX_SIGNAL_RING - 1U) % OCB_MAX_SIGNAL_RING;
            b->sig_count--;
            b->signals[b->sig_tail].name = NULL; b->signals[b->sig_tail].args = NULL;
            ocb_send_signal_match(b, req_id, name, arr);
            free(name); ocriscv_oc_value_destroy(arr);
            return;
        }
    }
    if (timeout_ms > 0ULL) {
        int slot = -1;
        for (int i = 0; i < (int)OCB_MAX_SIGNAL_WAITS; ++i) if (!b->waits[i].used) { slot = i; break; }
        if (slot < 0) {
            slot = 0;
            for (int i = 1; i < (int)OCB_MAX_SIGNAL_WAITS; ++i) {
                if (b->waits[i].deadline_ns < b->waits[slot].deadline_ns) slot = i;
            }
            ocb_send_signal_none(b, b->waits[slot].req_id);
            free(b->waits[slot].filter);
            b->waits[slot].used = false;
        }
        b->waits[slot].used = true; b->waits[slot].req_id = req_id;
        b->waits[slot].deadline_ns = now_ns + timeout_ms * 1000000ULL;
        b->waits[slot].filter = filter ? ocb_strdup(filter) : NULL;
        return;
    }
    ocb_send_signal_none(b, req_id);
}
static void ocb_dispatch_frame(ocriscv_oc_bridge_t *b, uint32_t version, uint32_t opcode, uint32_t req_id,
                               const uint8_t *payload, uint32_t payload_len) {
    b->requests_total++;
    if (version != OCRISCV_OC_BRIDGE_PROTOCOL_VERSION) {
        b->errors_total++;
        char msg[96]; snprintf(msg, sizeof(msg), "unsupported OCB1 protocol version: %u", version);
        ocb_send_error(b, (uint16_t)opcode, req_id, msg);
        return;
    }
    ocriscv_oc_value_t **args = NULL; size_t argc = 0;
    if (payload_len > 0 && payload != NULL) {
        if (!ocriscv_oc_tuple_decode(payload, payload_len, &args, &argc)) {
            b->errors_total++;
            ocb_send_error(b, (uint16_t)opcode, req_id, "invalid request payload: malformed OC value tuple");
            return;
        }
    }
    bool machine_avail = !b->host || !b->host->machine_available || b->host->machine_available(b->host->user);
    if (!machine_avail && opcode != OCRISCV_OC_OP_PING) {
        b->errors_total++;
        ocb_send_error(b, (uint16_t)opcode, req_id, "machine unavailable");
        goto done;
    }
    switch (opcode) {
    case OCRISCV_OC_OP_PING: {
        ocriscv_oc_value_t *pong = ocriscv_oc_value_string("pong");
        ocb_send_ok_value(b, (uint16_t)opcode, req_id, pong);
        ocriscv_oc_value_destroy(pong);
        break;
    }
    case OCRISCV_OC_OP_COMPUTER_BEEP: {
        if (argc >= 1 && args[0] && args[0]->tag == OCRISCV_OC_TAG_STRING) {
            char pattern[65]; size_t len = args[0]->u.str.len < 64 ? args[0]->u.str.len : 64;
            memcpy(pattern, args[0]->u.str.data, len); pattern[len] = 0;
            if (b->host && b->host->beep_pattern) b->host->beep_pattern(b->host->user, pattern);
        } else {
            int freq = argc >= 1 && ocb_arg_is_number(args[0]) ? (int)ocb_arg_number(args[0], 440.0) : 440;
            int dur = argc >= 2 && ocb_arg_is_number(args[1]) ? (int)ocb_arg_number(args[1], 200.0) : 200;
            if (freq < 20) freq = 20;
            if (freq > 2000) freq = 2000;
            if (dur < 10) dur = 10;
            if (dur > 5000) dur = 5000;
            if (b->host && b->host->beep_tone) b->host->beep_tone(b->host->user, freq, dur);
        }
        ocb_send_ok_empty(b, (uint16_t)opcode, req_id);
        break;
    }
    case OCRISCV_OC_OP_COMPUTER_POWER: {
        bool reboot = false;
        if (argc >= 1) {
            if (args[0] && args[0]->tag == OCRISCV_OC_TAG_TRUE) reboot = true;
            else if (args[0] && args[0]->tag == OCRISCV_OC_TAG_FALSE) reboot = false;
            else if (ocb_arg_is_number(args[0])) reboot = ocb_arg_int64(args[0], 0) != 0;
        }
        if (b->host && b->host->power) b->host->power(b->host->user, reboot);
        ocb_send_ok_empty(b, (uint16_t)opcode, req_id);
        break;
    }
    case OCRISCV_OC_OP_SIGNAL_SUBSCRIBE: {
        bool enable = argc >= 1 ? ocb_arg_bool(args[0], true) : true;
        b->signal_subscribed = enable;
        ocriscv_oc_value_t *ev = ocriscv_oc_value_bool(enable);
        ocb_send_ok_value(b, (uint16_t)opcode, req_id, ev);
        ocriscv_oc_value_destroy(ev);
        break;
    }
    case OCRISCV_OC_OP_SIGNAL_PULL:
        ocb_handle_signal_pull(b, req_id, (const ocriscv_oc_value_t *const *)args, argc, ocriscv_host_monotonic_ns());
        break;
    case OCRISCV_OC_OP_SIGNAL_PUSH: {
        const char *name = argc >= 1 ? ocb_arg_string(args[0]) : NULL;
        if (!name || !*name) {
            b->errors_total++;
            ocb_send_error(b, (uint16_t)opcode, req_id, "expected non-empty signal name");
            break;
        }
        const ocriscv_oc_value_t **sigargs = NULL; size_t sigargc = 0;
        const ocriscv_oc_value_t *tmp[1];
        if (argc == 2 && args[1] && args[1]->tag == OCRISCV_OC_TAG_ARRAY) {
            sigargs = (const ocriscv_oc_value_t **)args[1]->u.array.items; sigargc = args[1]->u.array.count;
        } else if (argc == 2 && args[1]) { tmp[0] = args[1]; sigargs = tmp; sigargc = 1; }
        else if (argc > 2) { sigargs = (const ocriscv_oc_value_t **)(args + 1); sigargc = argc - 1; }
        bool ok = !b->host || !b->host->signal_push || b->host->signal_push(b->host->user, name, sigargs, sigargc);
        if (!ok) { b->errors_total++; ocb_send_error(b, (uint16_t)opcode, req_id, "signal push failed"); }
        else ocb_send_ok_empty(b, (uint16_t)opcode, req_id);
        break;
    }
    default: {
        if (b->host && b->host->dispatch) {
            ocriscv_oc_value_t **results = NULL; size_t rcount = 0; char *err = NULL;
            bool ok = b->host->dispatch(b->host->user, (uint16_t)opcode,
                                        (const ocriscv_oc_value_t *const *)args, argc,
                                        &results, &rcount, &err);
            if (ok) {
                b->direct_calls++;
                ocb_send_tuple_reply(b, (uint16_t)opcode, req_id,
                                     (const ocriscv_oc_value_t *const *)results, rcount);
            } else {
                b->errors_total++;
                ocb_send_error(b, (uint16_t)opcode, req_id, err ? err : "bridge error");
            }
            if (results) {
                for (size_t i = 0; i < rcount; ++i) ocriscv_oc_value_destroy(results[i]);
                free(results);
            }
            free(err);
        } else {
            b->errors_total++;
            ocb_send_error(b, (uint16_t)opcode, req_id, "no host bridge dispatcher");
        }
        break;
    }
    }
done:
    ocriscv_oc_tuple_free(args, argc);
}
static void ocb_reset_parser(ocriscv_oc_bridge_t *b) {
    b->header_pos = 0; b->reading_payload = false;
    b->cur_version = b->cur_opcode = b->cur_req_id = b->cur_payload_len = b->payload_pos = 0;
    b->skip_remaining = 0;
}
static void ocb_process_byte_stream(ocriscv_oc_bridge_t *b, const uint8_t *bytes, size_t len) {
    size_t pos = 0;
    while (pos < len) {
        if (b->skip_remaining > 0ULL) {
            size_t avail = len - pos;
            uint64_t skip = b->skip_remaining < avail ? b->skip_remaining : avail;
            pos += (size_t)skip; b->skip_remaining -= skip;
            continue;
        }
        if (!b->reading_payload) {
            size_t need = OCB_HEADER_BYTES - (size_t)b->header_pos;
            size_t take = len - pos < need ? len - pos : need;
            memcpy(b->header_buf + b->header_pos, bytes + pos, take);
            b->header_pos += (int)take; pos += take;
            if (b->header_pos < (int)OCB_HEADER_BYTES) break;
            uint32_t magic = ocb_le32(b->header_buf);
            if (magic != OCRISCV_OC_BRIDGE_MAGIC_OCB1) {
                b->frames_dropped++;
                int next_o = -1;
                for (int k = 1; k < (int)OCB_HEADER_BYTES; ++k) if (b->header_buf[k] == (uint8_t)'O') { next_o = k; break; }
                if (next_o > 0) {
                    int rem = (int)OCB_HEADER_BYTES - next_o;
                    memmove(b->header_buf, b->header_buf + next_o, (size_t)rem);
                    b->header_pos = rem;
                } else b->header_pos = 0;
                continue;
            }
            b->cur_version = ocb_le16(b->header_buf + 4);
            b->cur_opcode = ocb_le16(b->header_buf + 6);
            b->cur_req_id = ocb_le32(b->header_buf + 8);
            b->cur_payload_len = ocb_le32(b->header_buf + 12);
            b->header_pos = 0;
            if (b->cur_payload_len > OCB_MAX_PAYLOAD) {
                b->frames_dropped++; b->errors_total++;
                ocb_send_error(b, (uint16_t)(b->cur_opcode & OCRISCV_OC_BRIDGE_OPCODE_MASK),
                               b->cur_req_id, "payload exceeds 1 MiB limit");
                b->skip_remaining = b->cur_payload_len;
                continue;
            }
            if (b->cur_payload_len == 0U) {
                ocb_dispatch_frame(b, b->cur_version, b->cur_opcode, b->cur_req_id, NULL, 0);
            } else {
                if (b->payload_cap < b->cur_payload_len) {
                    uint8_t *nb = (uint8_t *)realloc(b->payload_buf, b->cur_payload_len);
                    if (!nb) { b->frames_dropped++; b->skip_remaining = b->cur_payload_len; continue; }
                    b->payload_buf = nb; b->payload_cap = b->cur_payload_len;
                }
                b->payload_pos = 0; b->reading_payload = true;
            }
        } else {
            size_t need = b->cur_payload_len - b->payload_pos;
            size_t take = len - pos < need ? len - pos : need;
            memcpy(b->payload_buf + b->payload_pos, bytes + pos, take);
            b->payload_pos += (uint32_t)take; pos += take;
            if (b->payload_pos >= b->cur_payload_len) {
                b->reading_payload = false;
                ocb_dispatch_frame(b, b->cur_version, b->cur_opcode, b->cur_req_id, b->payload_buf, b->cur_payload_len);
                b->payload_pos = 0;
            }
        }
    }
}
static void ocb_on_port_tx(void *owner, const uint8_t *bytes, size_t len) {
    ocriscv_oc_bridge_t *b = (ocriscv_oc_bridge_t *)owner;
    ocb_process_byte_stream(b, bytes, len);
}
static void ocb_on_port_open(void *owner) { ocb_reset_parser((ocriscv_oc_bridge_t *)owner); }
static void ocb_on_port_close(void *owner) {
    ocriscv_oc_bridge_t *b = (ocriscv_oc_bridge_t *)owner;
    ocb_reset_parser(b);
    ocriscv_mp_clear_rx(&b->mp);
    b->signal_subscribed = false;
    ocb_free_signals(b);
    ocb_free_waits(b);
    if (b->host && b->host->on_close) b->host->on_close(b->host->user);
}
static void ocb_on_reset(void *owner) {
    ocriscv_oc_bridge_t *b = (ocriscv_oc_bridge_t *)owner;
    ocb_reset_parser(b);
    b->signal_subscribed = false;
    ocb_free_signals(b);
    ocb_free_waits(b);
}
ocriscv_oc_bridge_t *ocriscv_oc_bridge_create(ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                                              int irq, uint64_t base_addr, ocriscv_oc_bridge_host_t *host) {
    ocriscv_oc_bridge_t *b = (ocriscv_oc_bridge_t *)calloc(1, sizeof(*b));
    if (!b) return NULL;
    b->host = host;
    ocriscv_mp_init(&b->mp, machine, plic, irq, base_addr, "org.ocriscv.bridge", b,
                    OCB_HEADER_BYTES + OCB_MAX_PAYLOAD, 2U * 1024U * 1024U);
    b->mp.on_port_tx = ocb_on_port_tx;
    b->mp.on_port_open = ocb_on_port_open;
    b->mp.on_port_close = ocb_on_port_close;
    b->mp.on_reset = ocb_on_reset;
    b->mp.dev.name = "virtio-oc-bridge";
    return b;
}
void ocriscv_oc_bridge_destroy(ocriscv_oc_bridge_t *b) {
    if (!b) return;
    ocb_free_signals(b); ocb_free_waits(b); free(b->payload_buf);
    ocriscv_mp_destroy(&b->mp);
    free(b);
}
ocriscv_device_t *ocriscv_oc_bridge_device(ocriscv_oc_bridge_t *b) { return b ? &b->mp.dev : NULL; }
void ocriscv_oc_bridge_set_host(ocriscv_oc_bridge_t *b, ocriscv_oc_bridge_host_t *host) { if (b) b->host = host; }
bool ocriscv_oc_bridge_offer_signal(ocriscv_oc_bridge_t *b, const char *name,
                                    const ocriscv_oc_value_t *const *args, size_t argc, bool flush_now) {
    (void)flush_now;
    if (!b || !name || !*name) return false;
    ocriscv_oc_value_t *arr = ocb_build_args_array(args, argc);
    if (!arr) return false;
    for (uint32_t i = 0; i < OCB_MAX_SIGNAL_WAITS; ++i) {
        ocb_wait_t *w = &b->waits[i];
        if (!w->used) continue;
        if (w->filter && strcmp(w->filter, name) != 0) continue;
        uint32_t req_id = w->req_id;
        free(w->filter); w->filter = NULL; w->used = false;
        ocb_send_signal_match(b, req_id, name, arr);
        return true;
    }
    if (b->signal_subscribed) {
        ocriscv_oc_value_t *nv = ocriscv_oc_value_string(name);
        const ocriscv_oc_value_t *vals[2] = { nv, arr };
        ocriscv_oc_buf_t buf;
        if (!nv || !ocriscv_oc_tuple_encode(vals, 2U, &buf)) {
            ocriscv_oc_value_destroy(nv); ocriscv_oc_value_destroy(arr);
            b->signals_dropped++; return false;
        }
        bool ok = false;
        if (buf.len <= OCB_MAX_PAYLOAD)
            ok = ocb_send_frame(b, OCRISCV_OC_OP_SIGNAL_EVENT, 0U, buf.data, buf.len, true);
        ocriscv_oc_buf_free(&buf); ocriscv_oc_value_destroy(nv); ocriscv_oc_value_destroy(arr);
        if (ok) b->signals_pushed_async++;
        else b->signals_dropped++;
        return ok;
    }
    if (b->sig_count >= OCB_MAX_SIGNAL_RING) {
        ocb_signal_t *old = &b->signals[b->sig_head];
        free(old->name); ocriscv_oc_value_destroy(old->args);
        old->name = NULL; old->args = NULL;
        b->sig_head = (b->sig_head + 1U) % OCB_MAX_SIGNAL_RING;
        b->sig_count--; b->signals_dropped++;
    }
    ocb_signal_t *s = &b->signals[b->sig_tail];
    s->name = ocb_strdup(name);
    if (!s->name) { ocriscv_oc_value_destroy(arr); return false; }
    s->args = arr;
    b->sig_tail = (b->sig_tail + 1U) % OCB_MAX_SIGNAL_RING;
    b->sig_count++;
    return false;
}
bool ocriscv_oc_bridge_poll_expired_signal_waits(ocriscv_oc_bridge_t *b, uint64_t now_ns, bool flush_now) {
    (void)flush_now;
    if (!b) return false;
    bool sent = false;
    for (int i = 0; i < (int)OCB_MAX_SIGNAL_WAITS; ++i) {
        ocb_wait_t *w = &b->waits[i];
        if (w->used && now_ns >= w->deadline_ns) {
            uint32_t req_id = w->req_id;
            free(w->filter); w->filter = NULL; w->used = false;
            ocb_send_signal_none(b, req_id);
            sent = true;
        }
    }
    return sent;
}
uint64_t ocriscv_oc_bridge_requests_total(const ocriscv_oc_bridge_t *b) { return b ? b->requests_total : 0; }
uint64_t ocriscv_oc_bridge_direct_calls(const ocriscv_oc_bridge_t *b) { return b ? b->direct_calls : 0; }
uint64_t ocriscv_oc_bridge_server_thread_calls(const ocriscv_oc_bridge_t *b) { return b ? b->server_thread_calls : 0; }
uint64_t ocriscv_oc_bridge_errors_total(const ocriscv_oc_bridge_t *b) { return b ? b->errors_total : 0; }
uint64_t ocriscv_oc_bridge_signals_dropped(const ocriscv_oc_bridge_t *b) { return b ? b->signals_dropped : 0; }
uint64_t ocriscv_oc_bridge_signals_pushed_async(const ocriscv_oc_bridge_t *b) { return b ? b->signals_pushed_async : 0; }
uint64_t ocriscv_oc_bridge_frames_dropped(const ocriscv_oc_bridge_t *b) { return b ? b->frames_dropped : 0; }
bool ocriscv_oc_bridge_is_signal_subscribed(const ocriscv_oc_bridge_t *b) { return b && b->signal_subscribed; }
size_t ocriscv_oc_bridge_queued_signal_count(const ocriscv_oc_bridge_t *b) { return b ? (size_t)b->sig_count : 0U; }
size_t ocriscv_oc_bridge_pending_signal_wait_count(const ocriscv_oc_bridge_t *b) {
    if (!b) return 0U; size_t n = 0U; for (int i = 0; i < (int)OCB_MAX_SIGNAL_WAITS; ++i) if (b->waits[i].used) n++; return n;
}
int ocriscv_oc_bridge_pending_header_bytes(const ocriscv_oc_bridge_t *b) { return b ? b->header_pos : 0; }
int ocriscv_oc_bridge_pending_payload_bytes(const ocriscv_oc_bridge_t *b) { return b && b->reading_payload ? (int)b->payload_pos : 0; }
bool ocriscv_oc_bridge_driver_ready(const ocriscv_oc_bridge_t *b) { return b && ocriscv_mp_is_driver_ready(&b->mp); }
bool ocriscv_oc_bridge_device_ready(const ocriscv_oc_bridge_t *b) { return b && ocriscv_mp_is_device_ready(&b->mp); }
bool ocriscv_oc_bridge_port_ready(const ocriscv_oc_bridge_t *b) { return b && ocriscv_mp_is_port_ready(&b->mp); }
bool ocriscv_oc_bridge_guest_port_open(const ocriscv_oc_bridge_t *b) { return b && ocriscv_mp_is_guest_port_open(&b->mp); }
bool ocriscv_oc_bridge_host_port_open(const ocriscv_oc_bridge_t *b) { return b && ocriscv_mp_is_host_port_open(&b->mp); }
size_t ocriscv_oc_bridge_pending_rx_bytes(const ocriscv_oc_bridge_t *b) { return b ? ocriscv_mp_pending_rx_bytes(&b->mp) : 0U; }
void ocriscv_oc_bridge_set_port_available(ocriscv_oc_bridge_t *b, bool available) {
    if (b) ocriscv_mp_set_port_available(&b->mp, available, true);
}
void ocriscv_oc_bridge_poll(ocriscv_oc_bridge_t *b) { if (b) ocriscv_mp_poll(&b->mp); }
void ocriscv_oc_bridge_clear_pending_rx(ocriscv_oc_bridge_t *b) { if (b) ocriscv_mp_clear_rx(&b->mp); }

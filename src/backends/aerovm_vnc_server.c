/*
 * Zero-Dependency Built-in RFB 3.8 / VNC Server (`--vnc [HOST]:DISPLAY`)
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "aerovm_display_internal.h"

#define vnc_mono_ns aerovm_display_mono_ns

/* ============================================================================
 * Part 1: Zero-Dependency Built-in RFB 3.8 / VNC Server
 * ========================================================================== */

#define VNC_MAX_CLIENTS 4
#define VNC_IN_CAP      65536U

typedef enum {
    VNC_ST_VERSION = 0,
    VNC_ST_AUTH_CHOICE,
    VNC_ST_CLIENT_INIT,
    VNC_ST_ACTIVE
} vnc_state_t;

typedef struct vnc_pixfmt {
    uint8_t bpp;
    uint8_t depth;
    uint8_t big_endian;
    uint8_t true_colour;
    uint16_t red_max, green_max, blue_max;
    uint8_t red_shift, green_shift, blue_shift;
} vnc_pixfmt_t;

typedef struct vnc_client {
    bool used;
    int fd;
    vnc_state_t state;
    bool proto_33;
    bool supports_desktop_size;
    bool fb_req_pending;
    bool fb_req_incremental;
    uint8_t prev_buttons;
    vnc_pixfmt_t pf;
    uint32_t sent_w, sent_h;
    uint32_t *shadow_fb;
    uint8_t in_buf[VNC_IN_CAP];
    size_t in_len;
} vnc_client_t;

struct aerovm_vnc_server {
    int listen_fd;
    uint16_t bound_port;
    aerovm_framebuffer_t *fb;
    aerovm_virtio_gpu_t *vgpu;
    aerovm_virtio_input_t *kbd;
    aerovm_virtio_input_t *ptr;
    uint64_t last_frame_ns;
    vnc_client_t clients[VNC_MAX_CLIENTS];
};

#if !defined(_WIN32)
static inline uint64_t vnc_mono_ns_unused(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void vnc_wr16_be(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void vnc_wr32_be(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
static uint16_t vnc_rd16_be(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t vnc_rd32_be(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static bool vnc_send_all(int fd, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    while (len > 0U) {
        ssize_t n = send(fd, p, len, MSG_NOSIGNAL);
        if (n > 0) { p += (size_t)n; len -= (size_t)n; }
        else if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd = { fd, POLLOUT, 0 };
            if (poll(&pfd, 1, 50) <= 0) return false;
        } else return false;
    }
    return true;
}

static void vnc_close_client(vnc_client_t *c) {
    if (c->fd >= 0) close(c->fd);
    free(c->shadow_fb);
    memset(c, 0, sizeof(*c));
    c->fd = -1;
}

static void vnc_default_pixfmt(vnc_pixfmt_t *pf) {
    pf->bpp = 32;
    pf->depth = 24;
    pf->big_endian = 0;
    pf->true_colour = 1;
    pf->red_max = 255;
    pf->green_max = 255;
    pf->blue_max = 255;
    pf->red_shift = 16;
    pf->green_shift = 8;
    pf->blue_shift = 0;
}

static void vnc_consume(vnc_client_t *c, size_t n) {
    if (n >= c->in_len) { c->in_len = 0U; return; }
    memmove(c->in_buf, c->in_buf + n, c->in_len - n);
    c->in_len -= n;
}

static void vnc_process_client_rx(aerovm_vnc_server_t *s, vnc_client_t *c) {
    for (;;) {
        ssize_t n = recv(c->fd, c->in_buf + c->in_len, sizeof(c->in_buf) - c->in_len, MSG_DONTWAIT);
        if (n > 0) c->in_len += (size_t)n;
        else if (n == 0) { vnc_close_client(c); return; }
        else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) { vnc_close_client(c); return; }
        else break;
        if (c->in_len == sizeof(c->in_buf)) break;
    }

    while (c->used && c->in_len > 0U) {
        if (c->state == VNC_ST_VERSION) {
            if (c->in_len < 12U) break;
            c->proto_33 = (memcmp(c->in_buf, "RFB 003.003", 11) == 0);
            vnc_consume(c, 12U);
            if (c->proto_33) {
                uint8_t auth33[4] = {0, 0, 0, 1}; /* None */
                if (!vnc_send_all(c->fd, auth33, 4U)) { vnc_close_client(c); return; }
                c->state = VNC_ST_CLIENT_INIT;
            } else {
                uint8_t sec[2] = {1, 1}; /* 1 security type: None (1) */
                if (!vnc_send_all(c->fd, sec, 2U)) { vnc_close_client(c); return; }
                c->state = VNC_ST_AUTH_CHOICE;
            }
            continue;
        }
        if (c->state == VNC_ST_AUTH_CHOICE) {
            uint8_t choice = c->in_buf[0];
            vnc_consume(c, 1U);
            if (choice != 1U) { vnc_close_client(c); return; }
            uint8_t ok[4] = {0, 0, 0, 0}; /* SecurityResult OK */
            if (!vnc_send_all(c->fd, ok, 4U)) { vnc_close_client(c); return; }
            c->state = VNC_ST_CLIENT_INIT;
            continue;
        }
        if (c->state == VNC_ST_CLIENT_INIT) {
            vnc_consume(c, 1U);
            uint32_t w = 640U, h = 480U;
            (void)harvest_display_pixels(s->vgpu, s->fb, &w, &h);
            vnc_default_pixfmt(&c->pf);
            const char *name = "AeroVM";
            uint32_t nlen = (uint32_t)strlen(name);
            uint8_t init[24 + 16];
            memset(init, 0, sizeof(init));
            vnc_wr16_be(init + 0, (uint16_t)w);
            vnc_wr16_be(init + 2, (uint16_t)h);
            init[4] = c->pf.bpp;
            init[5] = c->pf.depth;
            init[6] = c->pf.big_endian;
            init[7] = c->pf.true_colour;
            vnc_wr16_be(init + 8,  c->pf.red_max);
            vnc_wr16_be(init + 10, c->pf.green_max);
            vnc_wr16_be(init + 12, c->pf.blue_max);
            init[14] = c->pf.red_shift;
            init[15] = c->pf.green_shift;
            init[16] = c->pf.blue_shift;
            vnc_wr32_be(init + 20, nlen);
            memcpy(init + 24, name, nlen);
            if (!vnc_send_all(c->fd, init, 24U + nlen)) { vnc_close_client(c); return; }
            c->sent_w = w;
            c->sent_h = h;
            c->shadow_fb = (uint32_t *)calloc((size_t)w * (size_t)h, sizeof(uint32_t));
            c->state = VNC_ST_ACTIVE;
            continue;
        }

        /* VNC_ST_ACTIVE: dispatch RFB client-to-server messages */
        uint8_t mtype = c->in_buf[0];
        if (mtype == 0U) { /* SetPixelFormat (20 bytes) */
            if (c->in_len < 20U) break;
            const uint8_t *p = c->in_buf + 4;
            if (p[0] == 8U || p[0] == 16U || p[0] == 32U) {
                c->pf.bpp = p[0];
                c->pf.depth = p[1];
                c->pf.big_endian = p[2];
                c->pf.true_colour = p[3];
                c->pf.red_max = vnc_rd16_be(p + 4);
                c->pf.green_max = vnc_rd16_be(p + 6);
                c->pf.blue_max = vnc_rd16_be(p + 8);
                c->pf.red_shift = p[10];
                c->pf.green_shift = p[11];
                c->pf.blue_shift = p[12];
            }
            vnc_consume(c, 20U);
        } else if (mtype == 2U) { /* SetEncodings */
            if (c->in_len < 4U) break;
            uint16_t nenc = vnc_rd16_be(c->in_buf + 2);
            size_t tot = 4U + (size_t)nenc * 4U;
            if (c->in_len < tot) break;
            c->supports_desktop_size = false;
            for (uint16_t i = 0U; i < nenc; ++i) {
                int32_t enc = (int32_t)vnc_rd32_be(c->in_buf + 4U + (size_t)i * 4U);
                if (enc == -223) c->supports_desktop_size = true;
            }
            vnc_consume(c, tot);
        } else if (mtype == 3U) { /* FramebufferUpdateRequest (10 bytes) */
            if (c->in_len < 10U) break;
            bool inc = c->in_buf[1] != 0U;
            if (!c->fb_req_pending) {
                c->fb_req_pending = true;
                c->fb_req_incremental = inc;
            } else if (!inc) {
                c->fb_req_incremental = false;
            }
            vnc_consume(c, 10U);
        } else if (mtype == 4U) { /* KeyEvent (8 bytes) */
            if (c->in_len < 8U) break;
            bool down = c->in_buf[1] != 0U;
            uint32_t keysym = vnc_rd32_be(c->in_buf + 4);
            bool need_shift = false;
            uint32_t lkey = x11_keysym_to_linux_key(keysym, &need_shift);
            if (lkey != 0U && s->kbd != NULL) {
                (void)need_shift;
                aerovm_virtio_input_push_key(s->kbd, lkey, down);
                (void)aerovm_virtio_input_flush_events(s->kbd);
            }
            vnc_consume(c, 8U);
        } else if (mtype == 5U) { /* PointerEvent (6 bytes) */
            if (c->in_len < 6U) break;
            uint8_t bmask = c->in_buf[1];
            uint16_t px = vnc_rd16_be(c->in_buf + 2);
            uint16_t py = vnc_rd16_be(c->in_buf + 4);
            inject_pointer_state(s->ptr, px, py, c->sent_w ? c->sent_w : 640U,
                                 c->sent_h ? c->sent_h : 480U, bmask, c->prev_buttons);
            c->prev_buttons = bmask;
            vnc_consume(c, 6U);
        } else if (mtype == 6U) { /* ClientCutText */
            if (c->in_len < 8U) break;
            uint32_t clen = vnc_rd32_be(c->in_buf + 4);
            if (clen > 32768U) { vnc_close_client(c); return; }
            if (c->in_len < 8U + (size_t)clen) break;
            vnc_consume(c, 8U + (size_t)clen);
        } else {
            vnc_close_client(c);
            return;
        }
    }
}

static void vnc_pack_pixel(const vnc_pixfmt_t *pf, uint32_t xrgb, uint8_t *dst) {
    if (pf->bpp == 32U && !pf->big_endian && pf->red_max == 255U &&
        pf->green_max == 255U && pf->blue_max == 255U &&
        pf->red_shift == 16U && pf->green_shift == 8U && pf->blue_shift == 0U) {
        dst[0] = (uint8_t)xrgb;
        dst[1] = (uint8_t)(xrgb >> 8);
        dst[2] = (uint8_t)(xrgb >> 16);
        dst[3] = 0U;
        return;
    }
    uint32_t r = ((xrgb >> 16) & 0xFFU) * pf->red_max / 255U;
    uint32_t g = ((xrgb >> 8)  & 0xFFU) * pf->green_max / 255U;
    uint32_t b = (xrgb         & 0xFFU) * pf->blue_max / 255U;
    uint32_t v = (r << pf->red_shift) | (g << pf->green_shift) | (b << pf->blue_shift);
    if (pf->bpp == 32U) {
        if (pf->big_endian) vnc_wr32_be(dst, v);
        else { dst[0]=(uint8_t)v; dst[1]=(uint8_t)(v>>8); dst[2]=(uint8_t)(v>>16); dst[3]=(uint8_t)(v>>24); }
    } else if (pf->bpp == 16U) {
        if (pf->big_endian) vnc_wr16_be(dst, (uint16_t)v);
        else { dst[0]=(uint8_t)v; dst[1]=(uint8_t)(v>>8); }
    } else {
        dst[0] = (uint8_t)v;
    }
}

static void vnc_send_fb_update(aerovm_vnc_server_t *s, vnc_client_t *c) {
    if (!c->used || c->state != VNC_ST_ACTIVE || !c->fb_req_pending) return;
    uint32_t w = 640U, h = 480U;
    const uint32_t *px = harvest_display_pixels(s->vgpu, s->fb, &w, &h);

    if ((w != c->sent_w || h != c->sent_h)) {
        free(c->shadow_fb);
        c->shadow_fb = (uint32_t *)calloc((size_t)w * (size_t)h, sizeof(uint32_t));
        c->sent_w = w;
        c->sent_h = h;
        c->fb_req_incremental = false;
        if (c->supports_desktop_size) {
            uint8_t dsz[16] = {0, 0, 0, 1};
            vnc_wr16_be(dsz + 4, 0);
            vnc_wr16_be(dsz + 6, 0);
            vnc_wr16_be(dsz + 8, (uint16_t)w);
            vnc_wr16_be(dsz + 10, (uint16_t)h);
            vnc_wr32_be(dsz + 12, (uint32_t)(-223));
            if (!vnc_send_all(c->fd, dsz, 16U)) { vnc_close_client(c); return; }
        }
    }

    uint32_t x0 = 0U, y0 = 0U, x1 = w, y1 = h;
    if (c->fb_req_incremental && c->shadow_fb != NULL) {
        uint32_t min_x = w, min_y = h, max_x = 0U, max_y = 0U;
        for (uint32_t y = 0U; y < h; ++y) {
            const uint32_t *srow = c->shadow_fb + (size_t)y * w;
            for (uint32_t x = 0U; x < w; ++x) {
                uint32_t cur = px ? (px[(size_t)y * w + x] & 0x00FFFFFFU) : 0U;
                if (srow[x] != cur) {
                    if (x < min_x) min_x = x;
                    if (x >= max_x) max_x = x + 1U;
                    if (y < min_y) min_y = y;
                    if (y >= max_y) max_y = y + 1U;
                }
            }
        }
        if (min_x >= max_x || min_y >= max_y) return; /* clean: keep request pending until dirty */
        x0 = min_x; y0 = min_y; x1 = max_x; y1 = max_y;
    }

    uint32_t rw = x1 - x0;
    uint32_t rh = y1 - y0;
    size_t bytes_pp = c->pf.bpp / 8U;
    if (bytes_pp == 0U) bytes_pp = 4U;
    size_t pay_len = (size_t)rw * (size_t)rh * bytes_pp;
    uint8_t *msg = (uint8_t *)malloc(16U + pay_len);
    if (!msg) return;

    msg[0] = 0U; /* FramebufferUpdate */
    msg[1] = 0U;
    vnc_wr16_be(msg + 2, 1U); /* 1 rectangle */
    vnc_wr16_be(msg + 4, (uint16_t)x0);
    vnc_wr16_be(msg + 6, (uint16_t)y0);
    vnc_wr16_be(msg + 8, (uint16_t)rw);
    vnc_wr16_be(msg + 10, (uint16_t)rh);
    vnc_wr32_be(msg + 12, 0U); /* Raw encoding */

    uint8_t *dst = msg + 16U;
    for (uint32_t y = y0; y < y1; ++y) {
        for (uint32_t x = x0; x < x1; ++x) {
            uint32_t cur = px ? (px[(size_t)y * w + x] & 0x00FFFFFFU) : 0U;
            if (c->shadow_fb) c->shadow_fb[(size_t)y * w + x] = cur;
            vnc_pack_pixel(&c->pf, cur, dst);
            dst += bytes_pp;
        }
    }
    c->fb_req_pending = false;
    c->fb_req_incremental = true;
    bool ok = vnc_send_all(c->fd, msg, 16U + pay_len);
    free(msg);
    if (!ok) vnc_close_client(c);
}
#endif /* !_WIN32 */

bool aerovm_vnc_parse_spec(const char *spec, char *out_host, size_t host_cap, uint16_t *out_port) {
    if (!spec || !*spec || !out_host || !out_port) return false;
    snprintf(out_host, host_cap, "127.0.0.1");
    const char *colon = strrchr(spec, ':');
    long val = 0L;
    char *end = NULL;
    if (colon != NULL) {
        size_t hl = (size_t)(colon - spec);
        if (hl > 0U) {
            if (hl >= host_cap) return false;
            memcpy(out_host, spec, hl);
            out_host[hl] = '\0';
        }
        val = strtol(colon + 1, &end, 10);
        if (end == colon + 1 || *end != '\0' || val < 0L || val > 65535L) return false;
        *out_port = (val < 100L) ? (uint16_t)(5900L + val) : (uint16_t)val;
        return true;
    }
    val = strtol(spec, &end, 10);
    if (end == spec || *end != '\0' || val < 0L || val > 65535L) return false;
    *out_port = (val < 100L) ? (uint16_t)(5900L + val) : (uint16_t)val;
    return true;
}

aerovm_vnc_server_t *aerovm_vnc_server_create(const char *bind_host, uint16_t port,
                                                aerovm_framebuffer_t *fb,
                                                aerovm_virtio_gpu_t *vgpu,
                                                aerovm_virtio_input_t *kbd,
                                                aerovm_virtio_input_t *ptr) {
#if defined(_WIN32)
    (void)bind_host; (void)port; (void)fb; (void)vgpu; (void)kbd; (void)ptr;
    return NULL;
#else
    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) return NULL;
    int one = 1;
    (void)setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port);
    if (!bind_host || !*bind_host || strcmp(bind_host, "localhost") == 0) {
        sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    } else if (strcmp(bind_host, "0.0.0.0") == 0 || strcmp(bind_host, "*") == 0) {
        sa.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (inet_pton(AF_INET, bind_host, &sa.sin_addr) != 1) {
        close(lfd);
        return NULL;
    }
    if (bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(lfd, 4) != 0) {
        close(lfd);
        return NULL;
    }
    socklen_t sl = sizeof(sa);
    if (getsockname(lfd, (struct sockaddr *)&sa, &sl) == 0) port = ntohs(sa.sin_port);
    int fl = fcntl(lfd, F_GETFL, 0);
    if (fl >= 0) (void)fcntl(lfd, F_SETFL, fl | O_NONBLOCK);

    aerovm_vnc_server_t *s = (aerovm_vnc_server_t *)calloc(1U, sizeof(*s));
    if (!s) { close(lfd); return NULL; }
    s->listen_fd = lfd;
    s->bound_port = port;
    s->fb = fb;
    s->vgpu = vgpu;
    s->kbd = kbd;
    s->ptr = ptr;
    for (int i = 0; i < VNC_MAX_CLIENTS; ++i) s->clients[i].fd = -1;
    return s;
#endif
}

void aerovm_vnc_server_destroy(aerovm_vnc_server_t *s) {
    if (!s) return;
#if !defined(_WIN32)
    for (int i = 0; i < VNC_MAX_CLIENTS; ++i) {
        if (s->clients[i].used) vnc_close_client(&s->clients[i]);
    }
    if (s->listen_fd >= 0) close(s->listen_fd);
#endif
    free(s);
}

uint16_t aerovm_vnc_server_port(const aerovm_vnc_server_t *s) {
    return s ? s->bound_port : 0U;
}

void aerovm_vnc_server_poll(aerovm_vnc_server_t *s) {
    if (!s) return;
#if !defined(_WIN32)
    for (;;) {
        struct sockaddr_in ca;
        socklen_t cl = sizeof(ca);
        int fd = accept(s->listen_fd, (struct sockaddr *)&ca, &cl);
        if (fd < 0) break;
        int slot = -1;
        for (int i = 0; i < VNC_MAX_CLIENTS; ++i) {
            if (!s->clients[i].used) { slot = i; break; }
        }
        if (slot < 0) { close(fd); continue; }
        int one = 1;
        (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        int fl = fcntl(fd, F_GETFL, 0);
        if (fl >= 0) (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
        if (!vnc_send_all(fd, "RFB 003.008\n", 12U)) { close(fd); continue; }
        vnc_client_t *c = &s->clients[slot];
        memset(c, 0, sizeof(*c));
        c->used = true;
        c->fd = fd;
        c->state = VNC_ST_VERSION;
    }

    for (int i = 0; i < VNC_MAX_CLIENTS; ++i) {
        if (s->clients[i].used) vnc_process_client_rx(s, &s->clients[i]);
    }

    uint64_t now = vnc_mono_ns();
    if (now - s->last_frame_ns < 16000000ULL) return; /* cap updates at ~60 Hz */
    s->last_frame_ns = now;
    for (int i = 0; i < VNC_MAX_CLIENTS; ++i) {
        if (s->clients[i].used) vnc_send_fb_update(s, &s->clients[i]);
    }
#endif
}


/*
 * Pure-C11 Host Display, Input & Audio Frontends for Standalone OC-RISC-V:
 *   1. Zero-dependency built-in RFB 3.8 / VNC Server (`--vnc [HOST]:DISPLAY`)
 *      bridging VirtIO-GPU / Bochs VGA / Framebuffer + VirtIO-Input keyboard &
 *      tablet pointer over standard TCP RFB (Raw + Zlib + DesktopSize).
 *   2. Zero-build-dependency runtime `dlopen` SDL2 native desktop window,
 *      keyboard/mouse input, and 48 kHz S16LE PCM audio frontend (`--display sdl`).
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "ocriscv.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !defined(_WIN32)
#include <arpa/inet.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#endif

/* Linux input-event-codes.h key & mouse button constants */
#define EV_BTN_LEFT   0x110U
#define EV_BTN_RIGHT  0x111U
#define EV_BTN_MIDDLE 0x112U

static uint32_t x11_keysym_to_linux_key(uint32_t ks, bool *out_need_shift) {
    if (out_need_shift) *out_need_shift = false;
    /* Lowercase / uppercase ASCII letters */
    if (ks >= 'A' && ks <= 'Z') {
        if (out_need_shift) *out_need_shift = true;
        ks = ks - 'A' + 'a';
    }
    switch (ks) {
    case 'a': return 30; case 'b': return 48; case 'c': return 46; case 'd': return 32;
    case 'e': return 18; case 'f': return 33; case 'g': return 34; case 'h': return 35;
    case 'i': return 23; case 'j': return 36; case 'k': return 37; case 'l': return 38;
    case 'm': return 50; case 'n': return 49; case 'o': return 24; case 'p': return 25;
    case 'q': return 16; case 'r': return 19; case 's': return 31; case 't': return 20;
    case 'u': return 22; case 'v': return 47; case 'w': return 17; case 'x': return 45;
    case 'y': return 21; case 'z': return 44;
    case '1': return 2;  case '2': return 3;  case '3': return 4;  case '4': return 5;
    case '5': return 6;  case '6': return 7;  case '7': return 8;  case '8': return 9;
    case '9': return 10; case '0': return 11;
    case '!': if (out_need_shift) *out_need_shift = true; return 2;
    case '@': if (out_need_shift) *out_need_shift = true; return 3;
    case '#': if (out_need_shift) *out_need_shift = true; return 4;
    case '$': if (out_need_shift) *out_need_shift = true; return 5;
    case '%': if (out_need_shift) *out_need_shift = true; return 6;
    case '^': if (out_need_shift) *out_need_shift = true; return 7;
    case '&': if (out_need_shift) *out_need_shift = true; return 8;
    case '*': if (out_need_shift) *out_need_shift = true; return 9;
    case '(': if (out_need_shift) *out_need_shift = true; return 10;
    case ')': if (out_need_shift) *out_need_shift = true; return 11;
    case ' ': return 57;
    case '-': return 12; case '_': if (out_need_shift) *out_need_shift = true; return 12;
    case '=': return 13; case '+': if (out_need_shift) *out_need_shift = true; return 13;
    case '[': return 26; case '{': if (out_need_shift) *out_need_shift = true; return 26;
    case ']': return 27; case '}': if (out_need_shift) *out_need_shift = true; return 27;
    case '\\': return 43; case '|': if (out_need_shift) *out_need_shift = true; return 43;
    case ';': return 39; case ':': if (out_need_shift) *out_need_shift = true; return 39;
    case '\'': return 40; case '"': if (out_need_shift) *out_need_shift = true; return 40;
    case '`': return 41; case '~': if (out_need_shift) *out_need_shift = true; return 41;
    case ',': return 51; case '<': if (out_need_shift) *out_need_shift = true; return 51;
    case '.': return 52; case '>': if (out_need_shift) *out_need_shift = true; return 52;
    case '/': return 53; case '?': if (out_need_shift) *out_need_shift = true; return 53;
    /* X11 special keysyms */
    case 0xFF08U: return 14;  /* BackSpace */
    case 0xFF09U: return 15;  /* Tab */
    case 0xFF0DU: return 28;  /* Return */
    case 0xFF1BU: return 1;   /* Escape */
    case 0xFFFFU: return 111; /* Delete */
    case 0xFF50U: return 102; /* Home */
    case 0xFF51U: return 105; /* Left */
    case 0xFF52U: return 103; /* Up */
    case 0xFF53U: return 106; /* Right */
    case 0xFF54U: return 108; /* Down */
    case 0xFF55U: return 104; /* Page_Up */
    case 0xFF56U: return 109; /* Page_Down */
    case 0xFF57U: return 107; /* End */
    case 0xFF63U: return 110; /* Insert */
    case 0xFFE1U: return 42;  /* Shift_L */
    case 0xFFE2U: return 54;  /* Shift_R */
    case 0xFFE3U: return 29;  /* Control_L */
    case 0xFFE4U: return 97;  /* Control_R */
    case 0xFFE9U: return 56;  /* Alt_L */
    case 0xFFEAU: return 100; /* Alt_R */
    case 0xFFEBU: return 125; /* Super_L */
    default:
        if (ks >= 0xFFBEU && ks <= 0xFFC7U) return 59U + (ks - 0xFFBEU); /* F1..F10 */
        if (ks == 0xFFC8U) return 87U; /* F11 */
        if (ks == 0xFFC9U) return 88U; /* F12 */
        return 0U;
    }
}

/* USB HID / SDL2 Scancode (4..231) -> Linux evdev KEY_* table */
static uint32_t sdl_scancode_to_linux_key(uint32_t sc) {
    if (sc >= 4U && sc <= 29U) { /* A..Z */
        static const uint8_t az[26] = {
            30,48,46,32,18,33,34,35,23,36,37,38,50,49,24,25,16,19,31,20,22,47,17,45,21,44
        };
        return az[sc - 4U];
    }
    if (sc >= 30U && sc <= 39U) return 2U + (sc - 30U); /* 1..9, 0 */
    switch (sc) {
    case 40: return 28;  /* Return */
    case 41: return 1;   /* Escape */
    case 42: return 14;  /* Backspace */
    case 43: return 15;  /* Tab */
    case 44: return 57;  /* Space */
    case 45: return 12;  /* - */
    case 46: return 13;  /* = */
    case 47: return 26;  /* [ */
    case 48: return 27;  /* ] */
    case 49: return 43;  /* \ */
    case 51: return 39;  /* ; */
    case 52: return 40;  /* ' */
    case 53: return 41;  /* ` */
    case 54: return 51;  /* , */
    case 55: return 52;  /* . */
    case 56: return 53;  /* / */
    case 57: return 58;  /* CapsLock */
    case 73: return 110; /* Insert */
    case 74: return 102; /* Home */
    case 75: return 104; /* PageUp */
    case 76: return 111; /* Delete */
    case 77: return 107; /* End */
    case 78: return 109; /* PageDown */
    case 79: return 106; /* Right */
    case 80: return 105; /* Left */
    case 81: return 108; /* Down */
    case 82: return 103; /* Up */
    case 224: return 29; /* LCtrl */
    case 225: return 42; /* LShift */
    case 226: return 56; /* LAlt */
    case 227: return 125;/* LGUI */
    case 228: return 97; /* RCtrl */
    case 229: return 54; /* RShift */
    case 230: return 100;/* RAlt */
    default:
        if (sc >= 58U && sc <= 67U) return 59U + (sc - 58U); /* F1..F10 */
        if (sc == 68U) return 87U;
        if (sc == 69U) return 88U;
        return 0U;
    }
}

/* Query active scanout pixels (0x00RRGGBB / 0xFFRRGGBB) from VirtIO-GPU or Framebuffer. */
static const uint32_t *harvest_display_pixels(ocriscv_virtio_gpu_t *vgpu,
                                              ocriscv_framebuffer_t *fb,
                                              uint32_t *out_w, uint32_t *out_h) {
    if (vgpu != NULL && ocriscv_virtio_gpu_has_visible_scanout(vgpu)) {
        const uint32_t *px = ocriscv_virtio_gpu_presented_pixels(vgpu);
        uint32_t w = ocriscv_virtio_gpu_scanout_width(vgpu);
        uint32_t h = ocriscv_virtio_gpu_scanout_height(vgpu);
        if (px != NULL && w > 0U && h > 0U) {
            *out_w = w;
            *out_h = h;
            return px;
        }
    }
    if (fb != NULL) {
        const uint32_t *px = ocriscv_framebuffer_pixels(fb);
        int w = ocriscv_framebuffer_width(fb);
        int h = ocriscv_framebuffer_height(fb);
        if (px != NULL && w > 0 && h > 0) {
            *out_w = (uint32_t)w;
            *out_h = (uint32_t)h;
            return px;
        }
    }
    *out_w = 640U;
    *out_h = 480U;
    return NULL;
}

static void inject_pointer_state(ocriscv_virtio_input_t *ptr,
                                 uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                                 uint8_t btn_mask, uint8_t prev_mask) {
    if (!ptr) return;
    int32_t nx = (w > 1U) ? (int32_t)(((uint64_t)x * 32767ULL) / (uint64_t)(w - 1U)) : 0;
    int32_t ny = (h > 1U) ? (int32_t)(((uint64_t)y * 32767ULL) / (uint64_t)(h - 1U)) : 0;
    if (nx < 0) nx = 0; else if (nx > 32767) nx = 32767;
    if (ny < 0) ny = 0; else if (ny > 32767) ny = 32767;
    ocriscv_virtio_input_push_mouse_move(ptr, nx, ny);
    uint8_t diff = (uint8_t)(btn_mask ^ prev_mask);
    if (diff & 1U) ocriscv_virtio_input_push_mouse_button(ptr, EV_BTN_LEFT,   (btn_mask & 1U) != 0U);
    if (diff & 2U) ocriscv_virtio_input_push_mouse_button(ptr, EV_BTN_MIDDLE, (btn_mask & 2U) != 0U);
    if (diff & 4U) ocriscv_virtio_input_push_mouse_button(ptr, EV_BTN_RIGHT,  (btn_mask & 4U) != 0U);
    if ((btn_mask & 8U) && !(prev_mask & 8U))   ocriscv_virtio_input_push_mouse_wheel(ptr, 1);
    if ((btn_mask & 16U) && !(prev_mask & 16U)) ocriscv_virtio_input_push_mouse_wheel(ptr, -1);
    (void)ocriscv_virtio_input_flush_events(ptr);
}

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

struct ocriscv_vnc_server {
    int listen_fd;
    uint16_t bound_port;
    ocriscv_framebuffer_t *fb;
    ocriscv_virtio_gpu_t *vgpu;
    ocriscv_virtio_input_t *kbd;
    ocriscv_virtio_input_t *ptr;
    uint64_t last_frame_ns;
    vnc_client_t clients[VNC_MAX_CLIENTS];
};

#if !defined(_WIN32)
static uint64_t vnc_mono_ns(void) {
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

static void vnc_process_client_rx(ocriscv_vnc_server_t *s, vnc_client_t *c) {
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
            const char *name = "OC-RISC-V";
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
                ocriscv_virtio_input_push_key(s->kbd, lkey, down);
                (void)ocriscv_virtio_input_flush_events(s->kbd);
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

static void vnc_send_fb_update(ocriscv_vnc_server_t *s, vnc_client_t *c) {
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

bool ocriscv_vnc_parse_spec(const char *spec, char *out_host, size_t host_cap, uint16_t *out_port) {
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

ocriscv_vnc_server_t *ocriscv_vnc_server_create(const char *bind_host, uint16_t port,
                                                ocriscv_framebuffer_t *fb,
                                                ocriscv_virtio_gpu_t *vgpu,
                                                ocriscv_virtio_input_t *kbd,
                                                ocriscv_virtio_input_t *ptr) {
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

    ocriscv_vnc_server_t *s = (ocriscv_vnc_server_t *)calloc(1U, sizeof(*s));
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

void ocriscv_vnc_server_destroy(ocriscv_vnc_server_t *s) {
    if (!s) return;
#if !defined(_WIN32)
    for (int i = 0; i < VNC_MAX_CLIENTS; ++i) {
        if (s->clients[i].used) vnc_close_client(&s->clients[i]);
    }
    if (s->listen_fd >= 0) close(s->listen_fd);
#endif
    free(s);
}

uint16_t ocriscv_vnc_server_port(const ocriscv_vnc_server_t *s) {
    return s ? s->bound_port : 0U;
}

void ocriscv_vnc_server_poll(ocriscv_vnc_server_t *s) {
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

/* ============================================================================
 * Part 2: Zero-Build-Dep Dynamic `dlopen` SDL2 Window, Input & Audio Frontend
 * ========================================================================== */

#if !defined(_WIN32)
typedef union sdl_min_event {
    uint32_t type;
    uint8_t  pad[64];
} sdl_min_event_t;

typedef struct sdl_min_audiospec {
    int freq;
    uint16_t format;
    uint8_t channels;
    uint8_t silence;
    uint16_t samples;
    uint16_t padding;
    uint32_t size;
    void (*callback)(void *userdata, uint8_t *stream, int len);
    void *userdata;
} sdl_min_audiospec_t;
#endif

struct ocriscv_sdl_frontend {
    void *lib;
    void *win;
    void *ren;
    void *tex;
    uint32_t tex_w, tex_h;
    uint32_t audio_dev;
    uint8_t btn_mask;
    uint64_t last_poll_ns;
    ocriscv_control_t *control;
    ocriscv_framebuffer_t *fb;
    ocriscv_virtio_gpu_t *vgpu;
    ocriscv_virtio_input_t *kbd;
    ocriscv_virtio_input_t *ptr;
#if !defined(_WIN32)
    int   (*p_Init)(uint32_t flags);
    void  (*p_Quit)(void);
    const char *(*p_GetError)(void);
    void *(*p_CreateWindow)(const char *title, int x, int y, int w, int h, uint32_t flags);
    void  (*p_DestroyWindow)(void *w);
    void  (*p_GetWindowSize)(void *w, int *ow, int *oh);
    void *(*p_CreateRenderer)(void *w, int idx, uint32_t flags);
    void  (*p_DestroyRenderer)(void *r);
    void *(*p_CreateTexture)(void *r, uint32_t fmt, int access, int w, int h);
    void  (*p_DestroyTexture)(void *t);
    int   (*p_UpdateTexture)(void *t, const void *rect, const void *pixels, int pitch);
    int   (*p_RenderClear)(void *r);
    int   (*p_RenderCopy)(void *r, void *t, const void *sr, const void *dr);
    void  (*p_RenderPresent)(void *r);
    int   (*p_PollEvent)(sdl_min_event_t *ev);
    uint32_t (*p_OpenAudioDevice)(const char *dev, int iscapture, const sdl_min_audiospec_t *desired,
                                  sdl_min_audiospec_t *obtained, int allowed_changes);
    void  (*p_PauseAudioDevice)(uint32_t dev, int pause_on);
    int   (*p_QueueAudio)(uint32_t dev, const void *data, uint32_t len);
    uint32_t (*p_GetQueuedAudioSize)(uint32_t dev);
    void  (*p_CloseAudioDevice)(uint32_t dev);
#endif
};

ocriscv_sdl_frontend_t *ocriscv_sdl_frontend_create(ocriscv_control_t *control,
                                                    ocriscv_framebuffer_t *fb,
                                                    ocriscv_virtio_gpu_t *vgpu,
                                                    ocriscv_virtio_input_t *kbd,
                                                    ocriscv_virtio_input_t *ptr,
                                                    const char *title) {
#if defined(_WIN32)
    (void)control; (void)fb; (void)vgpu; (void)kbd; (void)ptr; (void)title;
    return NULL;
#else
    static const char *const libs[] = {
        "libSDL2-2.0.so.0", "libSDL2.so", "libSDL2-2.0.0.dylib", "libSDL2.dylib", NULL
    };
    void *lib = NULL;
    for (int i = 0; libs[i] != NULL && lib == NULL; ++i) {
        lib = dlopen(libs[i], RTLD_LAZY | RTLD_LOCAL);
    }
    if (!lib) return NULL;

    ocriscv_sdl_frontend_t *ui = (ocriscv_sdl_frontend_t *)calloc(1U, sizeof(*ui));
    if (!ui) { dlclose(lib); return NULL; }
    ui->lib = lib;
    ui->control = control;
    ui->fb = fb;
    ui->vgpu = vgpu;
    ui->kbd = kbd;
    ui->ptr = ptr;

    #define LOAD_SYM(field, sym) do { \
        *(void **)(&ui->field) = dlsym(lib, sym); \
        if (!ui->field) { dlclose(lib); free(ui); return NULL; } \
    } while (0)
    LOAD_SYM(p_Init, "SDL_Init");
    LOAD_SYM(p_Quit, "SDL_Quit");
    LOAD_SYM(p_GetError, "SDL_GetError");
    LOAD_SYM(p_CreateWindow, "SDL_CreateWindow");
    LOAD_SYM(p_DestroyWindow, "SDL_DestroyWindow");
    LOAD_SYM(p_GetWindowSize, "SDL_GetWindowSize");
    LOAD_SYM(p_CreateRenderer, "SDL_CreateRenderer");
    LOAD_SYM(p_DestroyRenderer, "SDL_DestroyRenderer");
    LOAD_SYM(p_CreateTexture, "SDL_CreateTexture");
    LOAD_SYM(p_DestroyTexture, "SDL_DestroyTexture");
    LOAD_SYM(p_UpdateTexture, "SDL_UpdateTexture");
    LOAD_SYM(p_RenderClear, "SDL_RenderClear");
    LOAD_SYM(p_RenderCopy, "SDL_RenderCopy");
    LOAD_SYM(p_RenderPresent, "SDL_RenderPresent");
    LOAD_SYM(p_PollEvent, "SDL_PollEvent");
    LOAD_SYM(p_OpenAudioDevice, "SDL_OpenAudioDevice");
    LOAD_SYM(p_PauseAudioDevice, "SDL_PauseAudioDevice");
    LOAD_SYM(p_QueueAudio, "SDL_QueueAudio");
    LOAD_SYM(p_GetQueuedAudioSize, "SDL_GetQueuedAudioSize");
    LOAD_SYM(p_CloseAudioDevice, "SDL_CloseAudioDevice");
    #undef LOAD_SYM

    /* SDL_INIT_VIDEO (0x20) | SDL_INIT_EVENTS (0x4000) */
    if (ui->p_Init(0x00004020U) != 0) {
        dlclose(lib); free(ui); return NULL;
    }
    /* Optional SDL_INIT_AUDIO (0x10) — non-fatal on headless audio environments */
    if (ui->p_Init(0x00000010U) == 0) {
        sdl_min_audiospec_t want, got;
        memset(&want, 0, sizeof(want));
        memset(&got, 0, sizeof(got));
        want.freq = 48000;
        want.format = 0x8010U; /* AUDIO_S16LSB */
        want.channels = 2;
        want.samples = 1024;
        ui->audio_dev = ui->p_OpenAudioDevice(NULL, 0, &want, &got, 0);
        if (ui->audio_dev != 0U) ui->p_PauseAudioDevice(ui->audio_dev, 0);
    }

    uint32_t w = 1024U, h = 768U;
    (void)harvest_display_pixels(vgpu, fb, &w, &h);
    /* SDL_WINDOWPOS_UNDEFINED (0x1FFF0000), SDL_WINDOW_RESIZABLE (0x20) */
    ui->win = ui->p_CreateWindow(title ? title : "OC-RISC-V VM", 0x1FFF0000, 0x1FFF0000,
                                 (int)w, (int)h, 0x00000020U);
    if (!ui->win) {
        if (ui->audio_dev) ui->p_CloseAudioDevice(ui->audio_dev);
        ui->p_Quit(); dlclose(lib); free(ui);
        return NULL;
    }
    /* Try accelerated renderer first, fall back to software renderer (0x01) */
    ui->ren = ui->p_CreateRenderer(ui->win, -1, 0U);
    if (!ui->ren) ui->ren = ui->p_CreateRenderer(ui->win, -1, 1U);
    if (!ui->ren) {
        ui->p_DestroyWindow(ui->win);
        if (ui->audio_dev) ui->p_CloseAudioDevice(ui->audio_dev);
        ui->p_Quit(); dlclose(lib); free(ui);
        return NULL;
    }
    /* SDL_PIXELFORMAT_ARGB8888 = 0x16362004, SDL_TEXTUREACCESS_STREAMING = 1 */
    ui->tex = ui->p_CreateTexture(ui->ren, 0x16362004U, 1, (int)w, (int)h);
    ui->tex_w = w;
    ui->tex_h = h;
    return ui;
#endif
}

void ocriscv_sdl_frontend_destroy(ocriscv_sdl_frontend_t *ui) {
    if (!ui) return;
#if !defined(_WIN32)
    if (ui->audio_dev) ui->p_CloseAudioDevice(ui->audio_dev);
    if (ui->tex) ui->p_DestroyTexture(ui->tex);
    if (ui->ren) ui->p_DestroyRenderer(ui->ren);
    if (ui->win) ui->p_DestroyWindow(ui->win);
    if (ui->p_Quit) ui->p_Quit();
    if (ui->lib) dlclose(ui->lib);
#endif
    free(ui);
}

bool ocriscv_sdl_frontend_write_audio(ocriscv_sdl_frontend_t *ui, const void *pcm_s16le, size_t bytes) {
    if (!ui || bytes == 0U) return false;
#if !defined(_WIN32)
    if (ui->audio_dev != 0U && ui->p_GetQueuedAudioSize(ui->audio_dev) < 48000U * 4U) {
        return ui->p_QueueAudio(ui->audio_dev, pcm_s16le, (uint32_t)bytes) == 0;
    }
#else
    (void)pcm_s16le;
#endif
    return false;
}

void ocriscv_sdl_frontend_poll(ocriscv_sdl_frontend_t *ui) {
    if (!ui) return;
#if !defined(_WIN32)
    uint64_t now = vnc_mono_ns();
    if (now - ui->last_poll_ns < 16000000ULL) return;
    ui->last_poll_ns = now;

    int win_w = (int)ui->tex_w, win_h = (int)ui->tex_h;
    ui->p_GetWindowSize(ui->win, &win_w, &win_h);
    if (win_w < 1) win_w = 1;
    if (win_h < 1) win_h = 1;

    sdl_min_event_t ev;
    while (ui->p_PollEvent(&ev)) {
        if (ev.type == 0x100U) { /* SDL_QUIT */
            if (ui->control) ocriscv_control_request_stop(ui->control);
            return;
        }
        if (ev.type == 0x300U || ev.type == 0x301U) { /* SDL_KEYDOWN / SDL_KEYUP */
            uint8_t repeat = ev.pad[13];
            if (repeat == 0U && ui->kbd != NULL) {
                uint32_t sc = 0U;
                memcpy(&sc, ev.pad + 16, 4U); /* SDL_KeyboardEvent.keysym.scancode @ offset 16 */
                uint32_t lk = sdl_scancode_to_linux_key(sc);
                if (lk != 0U) {
                    ocriscv_virtio_input_push_key(ui->kbd, lk, ev.type == 0x300U);
                    (void)ocriscv_virtio_input_flush_events(ui->kbd);
                }
            }
        } else if (ev.type == 0x400U) { /* SDL_MOUSEMOTION */
            int32_t mx = 0, my = 0;
            memcpy(&mx, ev.pad + 20, 4U);
            memcpy(&my, ev.pad + 24, 4U);
            if (mx < 0) mx = 0;
            if (my < 0) my = 0;
            inject_pointer_state(ui->ptr, (uint32_t)mx, (uint32_t)my,
                                 (uint32_t)win_w, (uint32_t)win_h, ui->btn_mask, ui->btn_mask);
        } else if (ev.type == 0x401U || ev.type == 0x402U) { /* SDL_MOUSEBUTTONDOWN / UP */
            uint8_t sdl_btn = ev.pad[16];
            int32_t mx = 0, my = 0;
            memcpy(&mx, ev.pad + 20, 4U);
            memcpy(&my, ev.pad + 24, 4U);
            if (mx < 0) mx = 0;
            if (my < 0) my = 0;
            uint8_t bit = (sdl_btn == 1U) ? 1U : ((sdl_btn == 2U) ? 2U : ((sdl_btn == 3U) ? 4U : 0U));
            uint8_t next = (ev.type == 0x401U) ? (uint8_t)(ui->btn_mask | bit) : (uint8_t)(ui->btn_mask & ~bit);
            inject_pointer_state(ui->ptr, (uint32_t)mx, (uint32_t)my,
                                 (uint32_t)win_w, (uint32_t)win_h, next, ui->btn_mask);
            ui->btn_mask = next;
        } else if (ev.type == 0x403U && ui->ptr != NULL) { /* SDL_MOUSEWHEEL */
            int32_t wy = 0;
            memcpy(&wy, ev.pad + 20, 4U);
            if (wy != 0) {
                ocriscv_virtio_input_push_mouse_wheel(ui->ptr, wy);
                (void)ocriscv_virtio_input_flush_events(ui->ptr);
            }
        }
    }

    uint32_t fw = 640U, fh = 480U;
    const uint32_t *px = harvest_display_pixels(ui->vgpu, ui->fb, &fw, &fh);
    if (fw != ui->tex_w || fh != ui->tex_h || !ui->tex) {
        if (ui->tex) ui->p_DestroyTexture(ui->tex);
        ui->tex = ui->p_CreateTexture(ui->ren, 0x16362004U, 1, (int)fw, (int)fh);
        ui->tex_w = fw;
        ui->tex_h = fh;
    }
    if (ui->tex && px) {
        (void)ui->p_UpdateTexture(ui->tex, NULL, px, (int)(fw * 4U));
        (void)ui->p_RenderClear(ui->ren);
        (void)ui->p_RenderCopy(ui->ren, ui->tex, NULL, NULL);
        ui->p_RenderPresent(ui->ren);
    }
#endif
}

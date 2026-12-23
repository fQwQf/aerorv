/*
 * Shared scanout pixel harvester, pointer normalizer, and X11/SDL2 -> Linux
 * evdev keymap helpers for AeroVM's VNC and SDL2 display frontends.
 */
#ifndef AEROVM_DISPLAY_INTERNAL_H
#define AEROVM_DISPLAY_INTERNAL_H

#include "aerovm.h"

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

static inline uint64_t aerovm_display_mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
#endif

/* Linux input-event-codes.h key & mouse button constants */
#define EV_BTN_LEFT   0x110U
#define EV_BTN_RIGHT  0x111U
#define EV_BTN_MIDDLE 0x112U

static inline uint32_t x11_keysym_to_linux_key(uint32_t ks, bool *out_need_shift) {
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
static inline uint32_t sdl_scancode_to_linux_key(uint32_t sc) {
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
static inline const uint32_t *harvest_display_pixels(aerovm_virtio_gpu_t *vgpu,
                                              aerovm_framebuffer_t *fb,
                                              uint32_t *out_w, uint32_t *out_h) {
    if (vgpu != NULL && aerovm_virtio_gpu_has_visible_scanout(vgpu)) {
        const uint32_t *px = aerovm_virtio_gpu_presented_pixels(vgpu);
        uint32_t w = aerovm_virtio_gpu_scanout_width(vgpu);
        uint32_t h = aerovm_virtio_gpu_scanout_height(vgpu);
        if (px != NULL && w > 0U && h > 0U) {
            *out_w = w;
            *out_h = h;
            return px;
        }
    }
    if (fb != NULL) {
        const uint32_t *px = aerovm_framebuffer_pixels(fb);
        int w = aerovm_framebuffer_width(fb);
        int h = aerovm_framebuffer_height(fb);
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

static inline void inject_pointer_state(aerovm_virtio_input_t *ptr,
                                 uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                                 uint8_t btn_mask, uint8_t prev_mask) {
    if (!ptr) return;
    int32_t nx = (w > 1U) ? (int32_t)(((uint64_t)x * 32767ULL) / (uint64_t)(w - 1U)) : 0;
    int32_t ny = (h > 1U) ? (int32_t)(((uint64_t)y * 32767ULL) / (uint64_t)(h - 1U)) : 0;
    if (nx < 0) nx = 0; else if (nx > 32767) nx = 32767;
    if (ny < 0) ny = 0; else if (ny > 32767) ny = 32767;
    aerovm_virtio_input_push_mouse_move(ptr, nx, ny);
    uint8_t diff = (uint8_t)(btn_mask ^ prev_mask);
    if (diff & 1U) aerovm_virtio_input_push_mouse_button(ptr, EV_BTN_LEFT,   (btn_mask & 1U) != 0U);
    if (diff & 2U) aerovm_virtio_input_push_mouse_button(ptr, EV_BTN_MIDDLE, (btn_mask & 2U) != 0U);
    if (diff & 4U) aerovm_virtio_input_push_mouse_button(ptr, EV_BTN_RIGHT,  (btn_mask & 4U) != 0U);
    if ((btn_mask & 8U) && !(prev_mask & 8U))   aerovm_virtio_input_push_mouse_wheel(ptr, 1);
    if ((btn_mask & 16U) && !(prev_mask & 16U)) aerovm_virtio_input_push_mouse_wheel(ptr, -1);
    (void)aerovm_virtio_input_flush_events(ptr);
}


#endif /* AEROVM_DISPLAY_INTERNAL_H */

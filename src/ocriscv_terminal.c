/* Pure-C VT100/xterm-compatible terminal screen state: UTF-8, CSI/OSC parser, SGR colors,
 * scroll regions, alternate screen, cursor save/restore, common DEC private modes, key/mouse encoding. */
#include "ocriscv_platform_internal.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TM_MAX_W 320
#define TM_MAX_H 120
#define TM_MAX_PARAMS 32
#define TM_MAX_TITLE 256

typedef struct tm_cell {
    uint32_t ch;
    uint32_t fg, bg;
    uint16_t attr; /* 1 bold, 2 underline, 4 italic, 8 reverse */
} tm_cell_t;
struct ocriscv_terminal {
    int width, height;
    tm_cell_t cells[TM_MAX_W * TM_MAX_H];
    int cursor_x, cursor_y, saved_x, saved_y;
    bool cursor_visible, pending_wrap, bell, app_cursor_keys, bracketed_paste, origin_mode, auto_wrap;
    int mouse_mode, mouse_encoding;
    int scroll_top, scroll_bottom;
    uint32_t cur_fg, cur_bg; uint16_t cur_attr;
    int state; /* 0 normal, 1 esc, 2 csi, 3 osc, 4 osc_esc, 5 dcs */
    int params[TM_MAX_PARAMS]; int param_count, cur_param; bool has_param, private_q;
    int utf8_need, utf8_len; uint32_t utf8_cp;
    bool use_alt, saved_alt;
    tm_cell_t alt_cells[TM_MAX_W * TM_MAX_H];
    char title[TM_MAX_TITLE];
    ocriscv_term_reply_fn reply_fn; void *reply_user;
    /* save/restore attribute snapshot */
    uint32_t saved_fg, saved_bg; uint16_t saved_attr; bool saved_app_cursor, saved_auto_wrap;
    bool line_drawing, saved_line_drawing;
    uint8_t input_utf8[8];
};
static uint32_t tm_palette(int idx) {
    static const uint32_t base[16] = {
        0x000000,0xCD0000,0x00CD00,0xCDCD00,0x0000EE,0xCD00CD,0x00CDCD,0xE5E5E5,
        0x7F7F7F,0xFF0000,0x00FF00,0xFFFF00,0x5C5CFF,0xFF00FF,0x00FFFF,0xFFFFFF
    };
    if (idx >= 0 && idx < 16) return base[idx];
    if (idx >= 16 && idx <= 231) {
        int v = idx - 16, r = v / 36, g = (v / 6) % 6, b = v % 6;
        int rv = r ? 55 + r * 40 : 0, gv = g ? 55 + g * 40 : 0, bv = b ? 55 + b * 40 : 0;
        return ((uint32_t)rv << 16) | ((uint32_t)gv << 8) | (uint32_t)bv;
    }
    if (idx >= 232 && idx <= 255) { uint32_t g = (uint32_t)(8 + (idx - 232) * 10); return (g << 16) | (g << 8) | g; }
    return 0;
}
static tm_cell_t *tm_at(ocriscv_terminal_t *t, int x, int y) {
    if (x < 0) x = 0; if (x >= t->width) x = t->width - 1;
    if (y < 0) y = 0; if (y >= t->height) y = t->height - 1;
    return &t->cells[y * t->width + x];
}
static void tm_blank_cell(ocriscv_terminal_t *t, tm_cell_t *c, bool with_bg) {
    c->ch = ' '; c->fg = t->cur_fg; c->bg = with_bg ? t->cur_bg : 0; c->attr = 0;
}
static void tm_clear_range(ocriscv_terminal_t *t, int x0, int y0, int x1, int y1) {
    if (y0 < 0) y0 = 0; if (y1 >= t->height) y1 = t->height - 1;
    for (int y = y0; y <= y1; ++y) {
        int a = x0, b = x1;
        if (a < 0) a = 0; if (b >= t->width) b = t->width - 1;
        for (int x = a; x <= b; ++x) tm_blank_cell(t, &t->cells[y * t->width + x], true);
    }
}
static void tm_scroll_up(ocriscv_terminal_t *t, int top, int bottom, int lines) {
    if (top < 0) top = 0; if (bottom >= t->height) bottom = t->height - 1; if (top > bottom || lines <= 0) return;
    int h = bottom - top + 1; if (lines > h) lines = h;
    for (int y = top; y <= bottom - lines; ++y)
        memcpy(&t->cells[y * t->width], &t->cells[(y + lines) * t->width], (size_t)t->width * sizeof(tm_cell_t));
    tm_clear_range(t, 0, bottom - lines + 1, t->width - 1, bottom);
}
static void tm_scroll_down(ocriscv_terminal_t *t, int top, int bottom, int lines) {
    if (top < 0) top = 0; if (bottom >= t->height) bottom = t->height - 1; if (top > bottom || lines <= 0) return;
    int h = bottom - top + 1; if (lines > h) lines = h;
    for (int y = bottom; y >= top + lines; --y)
        memcpy(&t->cells[y * t->width], &t->cells[(y - lines) * t->width], (size_t)t->width * sizeof(tm_cell_t));
    tm_clear_range(t, 0, top, t->width - 1, top + lines - 1);
}
static void tm_finish_osc(ocriscv_terminal_t *t) {
    size_t l = strlen(t->title);
    if (l >= 2 && (t->title[0] == '0' || t->title[0] == '1' || t->title[0] == '2') && t->title[1] == ';') {
        memmove(t->title, t->title + 2, l - 1);
    }
    t->title[TM_MAX_TITLE - 1] = 0;
}
static void tm_reply(ocriscv_terminal_t *t, const char *fmt, ...) {
    if (!t->reply_fn) return;
    char buf[128]; va_list ap; va_start(ap, fmt); int n = vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
    if (n > 0) t->reply_fn(t->reply_user, (const uint8_t *)buf, (size_t)(n < (int)sizeof(buf) ? n : (int)sizeof(buf)));
}
static void tm_reset_attrs(ocriscv_terminal_t *t) { t->cur_fg = 0xFFFFFF; t->cur_bg = 0; t->cur_attr = 0; }
static int tm_param(ocriscv_terminal_t *t, int i, int def) {
    if (i >= t->param_count) return def;
    int v = t->params[i];
    return v == 0 ? 1 : v;
}
static int tm_raw(ocriscv_terminal_t *t, int i, int def) { return i < t->param_count ? t->params[i] : def; }
static void tm_sgr(ocriscv_terminal_t *t) {
    if (t->param_count == 0) { tm_reset_attrs(t); return; }
    for (int i = 0; i < t->param_count; ++i) {
        int p = t->params[i];
        if (p == 0) tm_reset_attrs(t);
        else if (p == 1) t->cur_attr |= 1;
        else if (p == 2) t->cur_attr |= 1;
        else if (p == 3) t->cur_attr |= 4;
        else if (p == 4) t->cur_attr |= 2;
        else if (p == 7) t->cur_attr |= 8;
        else if (p == 22 || p == 23 || p == 24 || p == 27) t->cur_attr &= (uint16_t)~(1 | 4 | 2 | 8);
        else if (p == 39) t->cur_fg = 0xFFFFFF;
        else if (p == 49) t->cur_bg = 0;
        else if (p >= 30 && p <= 37) t->cur_fg = tm_palette(p - 30);
        else if (p >= 90 && p <= 97) t->cur_fg = tm_palette(p - 90 + 8);
        else if (p >= 40 && p <= 47) t->cur_bg = tm_palette(p - 40);
        else if (p >= 100 && p <= 107) t->cur_bg = tm_palette(p - 100 + 8);
        else if ((p == 38 || p == 48) && i + 1 < t->param_count) {
            int kind = t->params[++i]; uint32_t col = 0;
            if (kind == 5 && i + 1 < t->param_count) col = tm_palette(t->params[++i] & 0xFF);
            else if (kind == 2 && i + 3 < t->param_count) {
                int r = t->params[i+1] & 0xFF, g = t->params[i+2] & 0xFF, b = t->params[i+3] & 0xFF; i += 3;
                col = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
            }
            if (p == 38) t->cur_fg = col; else t->cur_bg = col;
        }
    }
}
static void tm_alt_switch(ocriscv_terminal_t *t, bool enable) {
    if (t->use_alt == enable) return;
    if (enable) {
        memcpy(t->alt_cells, t->cells, sizeof(t->alt_cells)); t->use_alt = true;
        tm_clear_range(t, 0, 0, t->width - 1, t->height - 1); t->cursor_x = t->cursor_y = 0;
    } else {
        memcpy(t->cells, t->alt_cells, sizeof(t->cells)); t->use_alt = false;
    }
}
static void tm_erase_display(ocriscv_terminal_t *t, int mode) {
    if (mode == 2 || mode == 3) { tm_clear_range(t, 0, 0, t->width - 1, t->height - 1); t->cursor_x = t->cursor_y = 0; return; }
    if (mode == 0) {
        tm_clear_range(t, t->cursor_x, t->cursor_y, t->width - 1, t->cursor_y);
        if (t->cursor_y + 1 < t->height) tm_clear_range(t, 0, t->cursor_y + 1, t->width - 1, t->height - 1);
    } else if (mode == 1) {
        if (t->cursor_y > 0) tm_clear_range(t, 0, 0, t->width - 1, t->cursor_y - 1);
        tm_clear_range(t, 0, t->cursor_y, t->cursor_x, t->cursor_y);
    }
}
static void tm_csi(ocriscv_terminal_t *t, uint8_t final) {
    int p0 = t->param_count > 0 ? t->params[0] : 0;
    if (t->private_q) {
        if (final == 'h' || final == 'l') {
            bool set = final == 'h';
            for (int i = 0; i < t->param_count; ++i) switch (t->params[i]) {
            case 1: t->app_cursor_keys = set; break;
            case 6: t->origin_mode = set; break;
            case 7: t->auto_wrap = set; break;
            case 25: t->cursor_visible = set; break;
            case 47: case 1047: case 1049: tm_alt_switch(t, set); break;
            case 1000: case 1002: case 1003: t->mouse_mode = set ? t->params[i] : 0; break;
            case 1006: t->mouse_encoding = set ? 1006 : 0; break;
            case 2004: t->bracketed_paste = set; break;
            default: break;
            }
        }
        return;
    }
    switch (final) {
    case 'A': t->cursor_y -= tm_param(t, 0, 1); if (t->cursor_y < 0) t->cursor_y = 0; t->pending_wrap = false; break;
    case 'B': case 'e': t->cursor_y += tm_param(t, 0, 1); if (t->cursor_y >= t->height) t->cursor_y = t->height - 1; t->pending_wrap = false; break;
    case 'C': case 'a': t->cursor_x += tm_param(t, 0, 1); if (t->cursor_x >= t->width) t->cursor_x = t->width - 1; t->pending_wrap = false; break;
    case 'D': t->cursor_x -= tm_param(t, 0, 1); if (t->cursor_x < 0) t->cursor_x = 0; t->pending_wrap = false; break;
    case 'E': t->cursor_x = 0; t->cursor_y += tm_param(t, 0, 1); if (t->cursor_y >= t->height) t->cursor_y = t->height - 1; break;
    case 'F': t->cursor_x = 0; t->cursor_y -= tm_param(t, 0, 1); if (t->cursor_y < 0) t->cursor_y = 0; break;
    case 'G': case '`': t->cursor_x = tm_param(t, 0, 1) - 1; break;
    case 'd': t->cursor_y = tm_param(t, 0, 1) - 1; break;
    case 'H': case 'f':
        t->cursor_y = tm_raw(t, 0, 1); if (t->cursor_y < 1) t->cursor_y = 1;
        t->cursor_x = tm_raw(t, 1, 1); if (t->cursor_x < 1) t->cursor_x = 1;
        t->cursor_y--; t->cursor_x--;
        if (t->origin_mode) { t->cursor_y += t->scroll_top; if (t->cursor_y > t->scroll_bottom) t->cursor_y = t->scroll_bottom; }
        t->pending_wrap = false; break;
    case 'J': tm_erase_display(t, p0); break;
    case 'K':
        if (p0 == 0) tm_clear_range(t, t->cursor_x, t->cursor_y, t->width - 1, t->cursor_y);
        else if (p0 == 1) tm_clear_range(t, 0, t->cursor_y, t->cursor_x, t->cursor_y);
        else if (p0 == 2) tm_clear_range(t, 0, t->cursor_y, t->width - 1, t->cursor_y);
        break;
    case 'L': if (t->cursor_y >= t->scroll_top && t->cursor_y <= t->scroll_bottom) { tm_scroll_down(t, t->cursor_y, t->scroll_bottom, tm_param(t, 0, 1)); } break;
    case 'M': if (t->cursor_y >= t->scroll_top && t->cursor_y <= t->scroll_bottom) { tm_scroll_up(t, t->cursor_y, t->scroll_bottom, tm_param(t, 0, 1)); } break;
    case 'P': {
        int n = tm_param(t, 0, 1); if (n > t->width) n = t->width;
        for (int y = 0; y < t->height; ++y) for (int x = t->cursor_x; x < t->width - n; ++x)
            t->cells[y * t->width + x] = t->cells[y * t->width + x + n];
        for (int y = 0; y < t->height; ++y) tm_clear_range(t, t->width - n, y, t->width - 1, y);
        break;
    }
    case '@': {
        int n = tm_param(t, 0, 1); if (n > t->width) n = t->width;
        for (int y = 0; y < t->height; ++y) for (int x = t->width - 1; x >= t->cursor_x + n; --x)
            t->cells[y * t->width + x] = t->cells[y * t->width + x - n];
        for (int y = 0; y < t->height; ++y) tm_clear_range(t, t->cursor_x, y, t->cursor_x + n - 1, y);
        break;
    }
    case 'X': tm_clear_range(t, t->cursor_x, t->cursor_y, t->cursor_x + tm_param(t, 0, 1) - 1, t->cursor_y); break;
    case 'S': tm_scroll_up(t, t->scroll_top, t->scroll_bottom, tm_param(t, 0, 1)); break;
    case 'T': tm_scroll_down(t, t->scroll_top, t->scroll_bottom, tm_param(t, 0, 1)); break;
    case 'r': {
        int top = tm_raw(t, 0, 1), bot = tm_raw(t, 1, t->height);
        if (top < 1) top = 1; if (bot > t->height) bot = t->height;
        if (top < bot) { t->scroll_top = top - 1; t->scroll_bottom = bot - 1; t->cursor_x = t->cursor_y = 0; }
        break;
    }
    case 'm': tm_sgr(t); break;
    case 's': t->saved_x = t->cursor_x; t->saved_y = t->cursor_y; t->saved_fg = t->cur_fg; t->saved_bg = t->cur_bg;
              t->saved_attr = t->cur_attr; t->saved_app_cursor = t->app_cursor_keys; t->saved_auto_wrap = t->auto_wrap; break;
    case 'u': t->cursor_x = t->saved_x; t->cursor_y = t->saved_y; t->cur_fg = t->saved_fg; t->cur_bg = t->saved_bg;
              t->cur_attr = t->saved_attr; t->app_cursor_keys = t->saved_app_cursor; t->auto_wrap = t->saved_auto_wrap; break;
    case 'n': if (p0 == 6) tm_reply(t, "\x1b[%d;%dR", t->cursor_y + 1, t->cursor_x + 1); else if (p0 == 5) tm_reply(t, "\x1b[0n"); break;
    case 'c': if (p0 == 0) tm_reply(t, "\x1b[?1;2c"); break;
    case 'g': if (p0 == 3) { /* tab stops are fixed every 8 in this compact core */ } break;
    default: break;
    }
}
static void tm_put(ocriscv_terminal_t *t, uint32_t cp) {
    if (cp == '\0') return;
    if (t->pending_wrap) {
        if (t->auto_wrap) { t->cursor_x = 0; t->cursor_y++; if (t->cursor_y > t->scroll_bottom) { tm_scroll_up(t, t->scroll_top, t->scroll_bottom, 1); t->cursor_y = t->scroll_bottom; } }
        t->pending_wrap = false;
    }
    if (cp >= 0x60 && cp <= 0x7E && t->line_drawing) {
        static const uint16_t map[31] = {0x25C6,0x2592,0x2409,0x240C,0x240D,0x240A,0x00B0,0x00B1,0x2424,0x240B,0x2518,0x2510,0x250C,0x2514,0x253C,0x23BA,0x23BB,0x2500,0x23BC,0x23BD,0x251C,0x2524,0x2534,0x252C,0x2502,0x2264,0x2265,0x03C0,0x2260,0x00A3,0x00B7};
        cp = map[cp - 0x60];
    }
    tm_cell_t *c = tm_at(t, t->cursor_x, t->cursor_y);
    c->ch = cp; c->fg = t->cur_fg; c->bg = t->cur_bg; c->attr = t->cur_attr;
    if (t->cursor_x + 1 >= t->width) { if (t->auto_wrap) t->pending_wrap = true; else t->cursor_x = t->width - 1; }
    else t->cursor_x++;
}
static void tm_control(ocriscv_terminal_t *t, uint8_t b) {
    switch (b) {
    case '\a': t->bell = true; break;
    case '\b': if (t->pending_wrap) t->pending_wrap = false; else if (t->cursor_x > 0) t->cursor_x--; break;
    case '\t': { int nx = ((t->cursor_x / 8) + 1) * 8; if (nx >= t->width) nx = t->width - 1; t->cursor_x = nx; t->pending_wrap = false; break; }
    case '\n': case '\v': case '\f':
        t->pending_wrap = false;
        if (t->cursor_y == t->scroll_bottom) tm_scroll_up(t, t->scroll_top, t->scroll_bottom, 1);
        else if (t->cursor_y < t->height - 1) t->cursor_y++;
        break;
    case '\r': t->cursor_x = 0; t->pending_wrap = false; break;
    default: break;
    }
}
static void tm_reset(ocriscv_terminal_t *t) {
    tm_reset_attrs(t);
    t->state = 0; t->param_count = 0; t->cur_param = 0; t->has_param = false; t->private_q = false;
    t->utf8_need = 0; t->utf8_cp = 0; t->cursor_x = t->cursor_y = 0; t->saved_x = t->saved_y = 0;
    t->pending_wrap = false; t->cursor_visible = true; t->app_cursor_keys = false; t->auto_wrap = true;
    t->scroll_top = 0; t->scroll_bottom = t->height - 1; t->origin_mode = false; t->line_drawing = false;
    t->bracketed_paste = false; t->mouse_mode = 0; t->mouse_encoding = 0; t->title[0] = 0;
    tm_clear_range(t, 0, 0, t->width - 1, t->height - 1);
}
ocriscv_terminal_t *ocriscv_terminal_create(int width, int height) {
    if (width < 1 || width > TM_MAX_W || height < 1 || height > TM_MAX_H) return NULL;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)calloc(1, sizeof(*t));
    if (!t) return NULL;
    t->width = width; t->height = height; tm_reset(t);
    return t;
}
void ocriscv_terminal_destroy(ocriscv_terminal_t *t) { free(t); }
void ocriscv_terminal_reset(ocriscv_terminal_t *t) { if (t) { tm_alt_switch(t, false); tm_reset(t); } }
void ocriscv_terminal_feed(ocriscv_terminal_t *t, const uint8_t *data, size_t len) {
    if (!t || !data) return;
    for (size_t i = 0; i < len; ++i) {
        uint8_t b = data[i];
        if (t->state == 0) {
            if (t->utf8_need) {
                if ((b & 0xC0) == 0x80) {
                    t->utf8_cp = (t->utf8_cp << 6) | (b & 0x3F); t->utf8_need--;
                    if (t->utf8_need == 0) tm_put(t, t->utf8_cp);
                    continue;
                }
                t->utf8_need = 0; /* invalid continuation */
            }
            if (b == 0x1B) { t->state = 1; continue; }
            if (b < 0x20) { tm_control(t, b); continue; }
            if (b == 0x7F) continue;
            if (b < 0x80) { tm_put(t, b); continue; }
            if ((b & 0xE0) == 0xC0) { t->utf8_cp = b & 0x1F; t->utf8_need = 1; }
            else if ((b & 0xF0) == 0xE0) { t->utf8_cp = b & 0x0F; t->utf8_need = 2; }
            else if ((b & 0xF8) == 0xF0) { t->utf8_cp = b & 0x07; t->utf8_need = 3; }
        } else if (t->state == 1) {
            if (b == '[') { t->state = 2; t->param_count = 0; t->cur_param = 0; t->has_param = false; t->private_q = false; }
            else if (b == ']') { t->state = 3; t->utf8_len = 0; }
            else if (b == 'P' || b == 'X') t->state = 5;
            else if (b == '7') { t->saved_x = t->cursor_x; t->saved_y = t->cursor_y; t->saved_fg = t->cur_fg; t->saved_bg = t->cur_bg; t->saved_attr = t->cur_attr; t->saved_app_cursor = t->app_cursor_keys; t->state = 0; }
            else if (b == '8') { t->cursor_x = t->saved_x; t->cursor_y = t->saved_y; t->cur_fg = t->saved_fg; t->cur_bg = t->saved_bg; t->cur_attr = t->saved_attr; t->app_cursor_keys = t->saved_app_cursor; t->state = 0; }
            else if (b == 'D') { if (t->cursor_y == t->scroll_bottom) tm_scroll_up(t, t->scroll_top, t->scroll_bottom, 1); else if (t->cursor_y < t->height - 1) t->cursor_y++; t->state = 0; }
            else if (b == 'M') { if (t->cursor_y == t->scroll_top) tm_scroll_down(t, t->scroll_top, t->scroll_bottom, 1); else if (t->cursor_y > 0) t->cursor_y--; t->state = 0; }
            else if (b == 'E') { t->cursor_x = 0; if (t->cursor_y < t->height - 1) t->cursor_y++; t->state = 0; }
            else if (b == 'c') { tm_reset(t); }
            else if (b == '(' || b == ')' || b == '#' || b == '%' || b == '=' || b == '>' || b == 'Z') {
                if (b == '=' || b == '>') { t->state = 0; continue; }
                t->state = 6; t->utf8_len = b;
            } else t->state = 0;
        } else if (t->state == 6) {
            if (t->utf8_len == '(') t->line_drawing = (b == '0');
            else if (t->utf8_len == ')') { }
            t->state = 0;
        } else if (t->state == 2) {
            if (b >= '0' && b <= '9') { t->cur_param = t->cur_param * 10 + (b - '0'); t->has_param = true; if (t->cur_param > 100000) t->cur_param = 100000; }
            else if (b == ';' || b == ':') {
                if (t->param_count < TM_MAX_PARAMS) t->params[t->param_count++] = t->has_param ? t->cur_param : 0;
                t->cur_param = 0; t->has_param = false;
            } else if (b == '?') t->private_q = true;
            else if (b >= 0x40 && b <= 0x7E) {
                if (t->has_param || t->param_count == 0) { if (t->param_count < TM_MAX_PARAMS) t->params[t->param_count++] = t->has_param ? t->cur_param : 0; }
                tm_csi(t, b); t->state = 0;
            } else if (b == 0x1B) { t->state = 1; }
            else if (b < 0x20) { tm_control(t, b); }
        } else if (t->state == 3) {
            if (b == 0x07) { tm_finish_osc(t); t->state = 0; }
            else if (b == 0x1B) t->state = 4;
            else if (t->utf8_len < TM_MAX_TITLE - 1) t->title[t->utf8_len++] = (char)b;
        } else if (t->state == 4) {
            if (b == '\\') { tm_finish_osc(t); t->state = 0; }
            else if (b == ']') { t->state = 3; t->utf8_len = 0; }
            else t->state = 0;
        } else if (t->state == 5) {
            if (b == 0x1B) t->state = 4; /* reuse ST handling approximately */
        }
    }
}
void ocriscv_terminal_set_reply_callback(ocriscv_terminal_t *t, ocriscv_term_reply_fn fn, void *user) { if (t) { t->reply_fn = fn; t->reply_user = user; } }
int ocriscv_terminal_width(const ocriscv_terminal_t *t) { return t ? t->width : 0; }
int ocriscv_terminal_height(const ocriscv_terminal_t *t) { return t ? t->height : 0; }
int ocriscv_terminal_cursor_x(const ocriscv_terminal_t *t) { return t ? t->cursor_x : 0; }
int ocriscv_terminal_cursor_y(const ocriscv_terminal_t *t) { return t ? t->cursor_y : 0; }
bool ocriscv_terminal_cursor_visible(const ocriscv_terminal_t *t) { return t && t->cursor_visible; }
bool ocriscv_terminal_consume_bell(ocriscv_terminal_t *t) { if (!t) return false; bool b = t->bell; t->bell = false; return b; }
bool ocriscv_terminal_is_alt_screen(const ocriscv_terminal_t *t) { return t && t->use_alt; }
bool ocriscv_terminal_application_cursor_keys(const ocriscv_terminal_t *t) { return t && t->app_cursor_keys; }
bool ocriscv_terminal_bracketed_paste(const ocriscv_terminal_t *t) { return t && t->bracketed_paste; }
int ocriscv_terminal_mouse_mode(const ocriscv_terminal_t *t) { return t ? t->mouse_mode : 0; }
int ocriscv_terminal_mouse_encoding(const ocriscv_terminal_t *t) { return t ? t->mouse_encoding : 0; }
const char *ocriscv_terminal_title(const ocriscv_terminal_t *t) { return t ? t->title : ""; }
bool ocriscv_terminal_cell(const ocriscv_terminal_t *t, int x, int y, ocriscv_term_cell_t *out) {
    if (!t || !out || x < 0 || y < 0 || x >= t->width || y >= t->height) return false;
    const tm_cell_t *c = &t->cells[y * t->width + x];
    out->codepoint = c->ch; out->fg = c->fg; out->bg = c->bg; out->attrs = c->attr;
    return true;
}
int ocriscv_terminal_encode_key(const ocriscv_terminal_t *t, uint32_t codepoint, int special, int mods, uint8_t *out, size_t cap) {
    if (!out || cap < 12) return -1;
    bool shift = (mods & 1) != 0, ctrl = (mods & 2) != 0, alt = (mods & 4) != 0;
    int mparam = 1 + (shift ? 1 : 0) + (alt ? 2 : 0) + (ctrl ? 4 : 0);
    int n = 0;
    if (special >= 1 && special <= 4) {
        char fin = (char)('A' + special - 1);
        if (alt) out[n++] = 0x1B;
        if (mparam > 1) { out[n++] = 0x1B; out[n++] = '['; out[n++] = '1'; out[n++] = ';'; out[n++] = (uint8_t)('0' + mparam); out[n++] = (uint8_t)fin; }
        else if (t && t->app_cursor_keys) { out[n++] = 0x1B; out[n++] = 'O'; out[n++] = (uint8_t)fin; }
        else { out[n++] = 0x1B; out[n++] = '['; out[n++] = (uint8_t)fin; }
        return n;
    }
    if (special >= 5 && special <= 10) {
        char fin = special == 5 ? 'H' : (special == 6 ? 'F' : (special == 7 ? '2' : (special == 8 ? '3' : (special == 9 ? '5' : '6'))));
        bool tilde = special >= 7;
        if (alt) out[n++] = 0x1B;
        if (special <= 6 && mparam == 1 && t && t->app_cursor_keys) { out[n++] = 0x1B; out[n++] = 'O'; out[n++] = (uint8_t)fin; return n; }
        out[n++] = 0x1B; out[n++] = '[';
        if (mparam > 1) { out[n++] = (uint8_t)('0' + (mparam / 10)); out[n++] = (uint8_t)('0' + (mparam % 10)); out[n++] = ';'; }
        out[n++] = (uint8_t)fin;
        if (tilde) out[n++] = '~';
        return n;
    }
    if (special >= 11 && special <= 14) {
        if (alt) out[n++] = 0x1B;
        out[n++] = 0x1B; out[n++] = 'O'; out[n++] = (uint8_t)('P' + special - 11); return n;
    }
    if (special == 0 && codepoint == '\r') { out[n++] = '\r'; return n; }
    if (special == 0 && codepoint == '\t') { out[n++] = '\t'; return n; }
    if (special == 0 && codepoint == 0x1B) { out[n++] = 0x1B; return n; }
    if (special == 0 && codepoint >= 32 && codepoint < 127) {
        if (ctrl) {
            uint8_t c = (uint8_t)(codepoint >= 'a' && codepoint <= 'z' ? codepoint - 'a' + 1
                                : (codepoint >= 'A' && codepoint <= 'Z' ? codepoint - 'A' + 1
                                : (codepoint == ' ' ? 0 : (codepoint & 0x1F))));
            if (alt) out[n++] = 0x1B;
            out[n++] = c; return n;
        }
        if (alt) out[n++] = 0x1B;
        out[n++] = (uint8_t)codepoint; return n;
    }
    if (special == 0 && codepoint >= 0x80) {
        if (alt) out[n++] = 0x1B;
        if (codepoint < 0x800) { out[n++] = (uint8_t)(0xC0 | (codepoint >> 6)); out[n++] = (uint8_t)(0x80 | (codepoint & 0x3F)); }
        else if (codepoint < 0x10000) { out[n++] = (uint8_t)(0xE0 | (codepoint >> 12)); out[n++] = (uint8_t)(0x80 | ((codepoint >> 6) & 0x3F)); out[n++] = (uint8_t)(0x80 | (codepoint & 0x3F)); }
        else { out[n++] = (uint8_t)(0xF0 | (codepoint >> 18)); out[n++] = (uint8_t)(0x80 | ((codepoint >> 12) & 0x3F)); out[n++] = (uint8_t)(0x80 | ((codepoint >> 6) & 0x3F)); out[n++] = (uint8_t)(0x80 | (codepoint & 0x3F)); }
        return n;
    }
    return 0;
}
int ocriscv_terminal_encode_mouse(const ocriscv_terminal_t *t, int button, int x, int y, bool press, bool release, int mods, uint8_t *out, size_t cap) {
    if (!t || !out || t->mouse_mode == 0) return 0;
    int btn = button & 3;
    if (button == 3) btn = 3; /* release */
    if (release) btn = 3;
    int cb = btn | ((mods & 1) ? 4 : 0) | ((mods & 2) ? 8 : 0) | ((mods & 4) ? 16 : 0);
    if (t->mouse_encoding == 1006)
        return snprintf((char *)out, cap, "\x1b[<%d;%d;%d%c", cb, x + 1, y + 1, press ? 'M' : 'm');
    int cx = x + 1, cy = y + 1; if (cx > 223) cx = 223; if (cy > 223) cy = 223;
    if (cap < 8) return -1;
    out[0] = 0x1B; out[1] = '['; out[2] = 'M'; out[3] = (uint8_t)(32 + cb); out[4] = (uint8_t)(32 + cx); out[5] = (uint8_t)(32 + cy);
    return 6;
}

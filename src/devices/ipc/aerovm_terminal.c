/* Pure-C VT100/xterm terminal core: byte-exact parity with OcConsoleBridge.
 * UTF-8, CSI/DCS/OSC/APC parser, DEC special graphics G0/G1 + SO/SI, alternate screen,
 * scroll regions, 16/256/24-bit SGR (semicolon + ITU T.416 colon), editing primitives,
 * XTWINOPS queries/resize, DEC private modes/DECRQM, dirty/scroll metadata, key/mouse input. */
#include "aerovm_platform_internal.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TM_MAX_W 320
#define TM_MAX_H 120
#define TM_MAX_PARAMS 32
#define TM_MAX_SUBPARAMS 8
#define TM_MAX_STRING 256
#define TM_MAX_TITLE 256

#define TM_DEFAULT_FG 0xFFFFFFU
#define TM_DEFAULT_BG 0x000000U

typedef struct tm_cell {
    uint32_t ch;
    uint32_t fg, bg;
    uint16_t attr; /* 1 bold, 8 reverse (legacy C cell metadata; render uses fg/bg) */
} tm_cell_t;

enum {
    TM_STATE_NORMAL = 0,
    TM_STATE_ESC,
    TM_STATE_CSI,
    TM_STATE_OSC,
    TM_STATE_OSC_ESC,
    TM_STATE_DCS,
    TM_STATE_DCS_ESC,
    TM_STATE_ST_STRING,
    TM_STATE_ST_STRING_ESC,
    TM_STATE_CHARSET,
    TM_STATE_ESC_SKIP_ONE
};

struct aerovm_terminal {
    int width, height;
    int physical_width, physical_height;
    bool allow_guest_resize, guest_window_resized;

    tm_cell_t *cells;
    tm_cell_t *saved_main;
    int saved_main_w, saved_main_h;
    bool using_alt;

    char title[TM_MAX_TITLE + 1];

    int cursor_x, cursor_y;
    bool pending_wrap;

    int saved_cursor_x, saved_cursor_y;
    bool saved_pending_wrap;
    uint32_t saved_fg, saved_bg;
    int saved_fg_palette_idx;
    bool saved_bold, saved_reverse, saved_origin_mode, saved_auto_wrap;
    bool saved_g0_line_drawing, saved_g1_line_drawing, saved_shift_out;

    int scroll_top, scroll_bottom;

    uint32_t current_fg, current_bg;
    int current_fg_palette_idx;
    bool bold, reverse;
    bool origin_mode, auto_wrap;
    bool application_cursor_keys, bracketed_paste;
    int mouse_tracking_mode, mouse_encoding_mode;
    bool g0_line_drawing, g1_line_drawing, shift_out;
    uint32_t last_printed_char;
    bool cursor_visible;
    bool bell_pending;

    uint64_t dirty_rows[2]; /* bits 0..63 rows 0..63, bits 64..119 rows 64..119 */
    int pending_full_scroll_up;
    uint64_t total_full_scroll_up_count;
    uint64_t scroll_epoch;
    uint64_t grid_generation;

    int prev_rendered_cursor_x, prev_rendered_cursor_y;
    bool prev_rendered_cursor_visible;

    int parser_state;
    int csi_params[TM_MAX_PARAMS];
    int csi_sub_params[TM_MAX_PARAMS][TM_MAX_SUBPARAMS];
    int csi_sub_param_counts[TM_MAX_PARAMS];
    int csi_param_count;
    int csi_current_param;
    bool csi_has_current_param;
    bool csi_in_sub_param;
    uint8_t csi_prefix;
    uint8_t csi_intermediate;
    bool csi_invalid;
    int charset_target;
    char osc_buf[TM_MAX_STRING + 2];
    int osc_len;
    char dcs_buf[TM_MAX_STRING + 2];
    int dcs_len;

    int utf8_codepoint;
    int utf8_remaining;

    aerovm_term_reply_fn reply_fn;
    void *reply_user;
};


#include "aerovm_terminal_vt_inl.h"

aerovm_terminal_t *aerovm_terminal_create(int width, int height) {
    if (width < 1 || width > TM_MAX_W || height < 1 || height > TM_MAX_H) return NULL;
    aerovm_terminal_t *t = (aerovm_terminal_t *)calloc(1, sizeof(*t));
    if (!t) return NULL;
    t->cells = tm_grid_alloc(width, height);
    if (!t->cells) {
        free(t);
        return NULL;
    }
    t->width = width;
    t->height = height;
    t->physical_width = width;
    t->physical_height = height;
    t->allow_guest_resize = false;
    t->mouse_tracking_mode = 0;
    t->mouse_encoding_mode = 0;
    t->scroll_top = 0;
    t->scroll_bottom = height - 1;
    t->pending_full_scroll_up = 0;
    t->scroll_epoch = 1;
    t->grid_generation = 1;
    tm_reset_locked(t);
    return t;
}

void aerovm_terminal_destroy(aerovm_terminal_t *t) {
    if (!t) return;
    free(t->saved_main);
    free(t->cells);
    free(t);
}

void aerovm_terminal_reset(aerovm_terminal_t *t) {
    if (t) tm_reset_locked(t);
}

void aerovm_terminal_feed(aerovm_terminal_t *t, const uint8_t *data, size_t len) {
    if (!t || !data) return;
    for (size_t i = 0; i < len; ++i) tm_process_byte(t, data[i]);
}

void aerovm_terminal_set_reply_callback(aerovm_terminal_t *t, aerovm_term_reply_fn fn, void *user) {
    if (!t) return;
    t->reply_fn = fn;
    t->reply_user = user;
}

void aerovm_terminal_set_allow_guest_resize(aerovm_terminal_t *t, bool allow) {
    if (!t) return;
    t->allow_guest_resize = allow;
    if (allow && (t->physical_width <= 0 || t->physical_height <= 0)) {
        t->physical_width = t->width;
        t->physical_height = t->height;
    }
    if (!allow) t->guest_window_resized = false;
}

void aerovm_terminal_restore_physical_size(aerovm_terminal_t *t) {
    if (!t) return;
    t->allow_guest_resize = false;
    t->guest_window_resized = false;
    int target_w = t->physical_width > 0 ? t->physical_width : 80;
    int target_h = t->physical_height > 0 ? t->physical_height : 25;
    tm_resize_locked(t, target_w, target_h);
}

void aerovm_terminal_resize(aerovm_terminal_t *t, int new_width, int new_height) {
    if (!t) return;
    int clamped_w = tm_clamp(new_width, 1, TM_MAX_W);
    int clamped_h = tm_clamp(new_height, 1, TM_MAX_H);
    t->physical_width = clamped_w;
    t->physical_height = clamped_h;
    if (t->guest_window_resized) return;
    tm_resize_locked(t, clamped_w, clamped_h);
}

void aerovm_terminal_mark_all_dirty(aerovm_terminal_t *t) {
    if (!t) return;
    t->pending_full_scroll_up = 0;
    t->scroll_epoch++;
    tm_fill_dirty_all(t);
}

int aerovm_terminal_width(const aerovm_terminal_t *t) { return t ? t->width : 0; }
int aerovm_terminal_height(const aerovm_terminal_t *t) { return t ? t->height : 0; }
int aerovm_terminal_cursor_x(const aerovm_terminal_t *t) { return t ? t->cursor_x : 0; }
int aerovm_terminal_cursor_y(const aerovm_terminal_t *t) { return t ? t->cursor_y : 0; }
bool aerovm_terminal_cursor_visible(const aerovm_terminal_t *t) { return t && t->cursor_visible; }
bool aerovm_terminal_consume_bell(aerovm_terminal_t *t) {
    if (!t) return false;
    bool b = t->bell_pending;
    t->bell_pending = false;
    return b;
}
bool aerovm_terminal_is_alt_screen(const aerovm_terminal_t *t) { return t && t->using_alt; }
bool aerovm_terminal_application_cursor_keys(const aerovm_terminal_t *t) { return t && t->application_cursor_keys; }
bool aerovm_terminal_bracketed_paste(const aerovm_terminal_t *t) { return t && t->bracketed_paste; }
int aerovm_terminal_mouse_mode(const aerovm_terminal_t *t) { return t ? t->mouse_tracking_mode : 0; }
int aerovm_terminal_mouse_encoding(const aerovm_terminal_t *t) { return t ? t->mouse_encoding_mode : 0; }
const char *aerovm_terminal_title(const aerovm_terminal_t *t) { return t ? t->title : ""; }

bool aerovm_terminal_cell(const aerovm_terminal_t *t, int x, int y, aerovm_term_cell_t *out) {
    if (!t || !out || x < 0 || y < 0 || x >= t->width || y >= t->height) return false;
    const tm_cell_t *c = &t->cells[(size_t)y * (size_t)t->width + (size_t)x];
    out->codepoint = c->ch;
    out->fg = c->fg;
    out->bg = c->bg;
    out->attrs = c->attr;
    return true;
}

void aerovm_terminal_get_state(const aerovm_terminal_t *t, aerovm_terminal_state_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!t) return;
    out->width = t->width;
    out->height = t->height;
    out->physical_width = t->physical_width;
    out->physical_height = t->physical_height;
    out->allow_guest_resize = t->allow_guest_resize;
    out->guest_window_resized = t->guest_window_resized;
    out->cursor_x = t->cursor_x;
    out->cursor_y = t->cursor_y;
    out->pending_wrap = t->pending_wrap;
    out->saved_cursor_x = t->saved_cursor_x;
    out->saved_cursor_y = t->saved_cursor_y;
    out->saved_pending_wrap = t->saved_pending_wrap;
    out->saved_fg = t->saved_fg;
    out->saved_bg = t->saved_bg;
    out->saved_fg_palette_idx = t->saved_fg_palette_idx;
    out->saved_bold = t->saved_bold;
    out->saved_reverse = t->saved_reverse;
    out->saved_origin_mode = t->saved_origin_mode;
    out->saved_auto_wrap = t->saved_auto_wrap;
    out->saved_g0_line_drawing = t->saved_g0_line_drawing;
    out->saved_g1_line_drawing = t->saved_g1_line_drawing;
    out->saved_shift_out = t->saved_shift_out;
    out->scroll_top = t->scroll_top;
    out->scroll_bottom = t->scroll_bottom;
    out->current_fg = t->current_fg;
    out->current_bg = t->current_bg;
    out->current_fg_palette_idx = t->current_fg_palette_idx;
    out->bold = t->bold;
    out->reverse = t->reverse;
    out->origin_mode = t->origin_mode;
    out->auto_wrap = t->auto_wrap;
    out->application_cursor_keys = t->application_cursor_keys;
    out->bracketed_paste = t->bracketed_paste;
    out->mouse_tracking_mode = t->mouse_tracking_mode;
    out->mouse_encoding_mode = t->mouse_encoding_mode;
    out->g0_line_drawing = t->g0_line_drawing;
    out->g1_line_drawing = t->g1_line_drawing;
    out->shift_out = t->shift_out;
    out->last_printed_char = t->last_printed_char;
    out->cursor_visible = t->cursor_visible;
    out->bell_pending = t->bell_pending;
    out->using_alt_screen = t->using_alt;
    out->dirty_rows_lo = t->dirty_rows[0];
    out->dirty_rows_hi = t->dirty_rows[1];
    out->pending_full_scroll_up = t->pending_full_scroll_up;
    out->total_full_scroll_up_count = t->total_full_scroll_up_count;
    out->scroll_epoch = t->scroll_epoch;
    out->grid_generation = t->grid_generation;
    out->saved_main_width = t->saved_main_w;
    out->saved_main_height = t->saved_main_h;
    out->prev_rendered_cursor_x = t->prev_rendered_cursor_x;
    out->prev_rendered_cursor_y = t->prev_rendered_cursor_y;
    out->prev_rendered_cursor_visible = t->prev_rendered_cursor_visible;
}

void aerovm_terminal_sync_render_state(aerovm_terminal_t *t, uint64_t dirty_lo, uint64_t dirty_hi,
                                        int pending_scroll, uint64_t total_scroll,
                                        uint64_t scroll_epoch, uint64_t grid_generation,
                                        int prev_cursor_x, int prev_cursor_y, bool prev_cursor_visible) {
    if (!t) return;
    t->dirty_rows[0] = dirty_lo;
    t->dirty_rows[1] = dirty_hi;
    t->pending_full_scroll_up = pending_scroll;
    t->total_full_scroll_up_count = total_scroll;
    t->scroll_epoch = scroll_epoch;
    t->grid_generation = grid_generation;
    t->prev_rendered_cursor_x = prev_cursor_x;
    t->prev_rendered_cursor_y = prev_cursor_y;
    t->prev_rendered_cursor_visible = prev_cursor_visible;
}

bool aerovm_terminal_export_grid(const aerovm_terminal_t *t, uint32_t *chars, uint32_t *fg, uint32_t *bg) {
    if (!t || !chars || !fg || !bg) return false;
    size_t n = (size_t)t->width * (size_t)t->height;
    for (size_t i = 0; i < n; ++i) {
        chars[i] = t->cells[i].ch;
        fg[i] = t->cells[i].fg;
        bg[i] = t->cells[i].bg;
    }
    return true;
}

bool aerovm_terminal_export_saved_main(const aerovm_terminal_t *t, uint32_t *chars, uint32_t *fg,
                                        uint32_t *bg, int *out_width, int *out_height) {
    if (!t || !t->using_alt || !t->saved_main) return false;
    if (out_width) *out_width = t->saved_main_w;
    if (out_height) *out_height = t->saved_main_h;
    if (!chars || !fg || !bg) return true;
    size_t n = (size_t)t->saved_main_w * (size_t)t->saved_main_h;
    for (size_t i = 0; i < n; ++i) {
        chars[i] = t->saved_main[i].ch;
        fg[i] = t->saved_main[i].fg;
        bg[i] = t->saved_main[i].bg;
    }
    return true;
}

bool aerovm_terminal_import_state(aerovm_terminal_t *t, const aerovm_terminal_state_t *st,
                                   const uint32_t *chars, const uint32_t *fg, const uint32_t *bg,
                                   const uint32_t *main_chars, const uint32_t *main_fg,
                                   const uint32_t *main_bg) {
    if (!t || !st || !chars || !fg || !bg) return false;
    int w = tm_clamp(st->width, 1, TM_MAX_W);
    int h = tm_clamp(st->height, 1, TM_MAX_H);
    tm_cell_t *new_cells = tm_grid_alloc(w, h);
    if (!new_cells) return false;
    size_t n = (size_t)w * (size_t)h;
    for (size_t i = 0; i < n; ++i) {
        new_cells[i].ch = chars[i];
        new_cells[i].fg = fg[i];
        new_cells[i].bg = bg[i];
        new_cells[i].attr = 0;
    }

    tm_cell_t *new_main = NULL;
    int main_w = 0, main_h = 0;
    if (st->using_alt_screen && st->saved_main_width > 0 && st->saved_main_height > 0 &&
        main_chars && main_fg && main_bg) {
        main_w = tm_clamp(st->saved_main_width, 1, TM_MAX_W);
        main_h = tm_clamp(st->saved_main_height, 1, TM_MAX_H);
        new_main = tm_grid_alloc(main_w, main_h);
        if (!new_main) {
            free(new_cells);
            return false;
        }
        size_t mn = (size_t)main_w * (size_t)main_h;
        for (size_t i = 0; i < mn; ++i) {
            new_main[i].ch = main_chars[i];
            new_main[i].fg = main_fg[i];
            new_main[i].bg = main_bg[i];
            new_main[i].attr = 0;
        }
    }

    free(t->cells);
    free(t->saved_main);
    t->cells = new_cells;
    t->saved_main = new_main;
    t->saved_main_w = main_w;
    t->saved_main_h = main_h;
    t->width = w;
    t->height = h;

    t->physical_width = st->physical_width > 0 ? tm_clamp(st->physical_width, 1, TM_MAX_W) : w;
    t->physical_height = st->physical_height > 0 ? tm_clamp(st->physical_height, 1, TM_MAX_H) : h;
    t->allow_guest_resize = st->allow_guest_resize;
    t->guest_window_resized = st->guest_window_resized;
    t->using_alt = st->using_alt_screen;

    t->cursor_x = tm_clamp(st->cursor_x, 0, w - 1);
    t->cursor_y = tm_clamp(st->cursor_y, 0, h - 1);
    t->pending_wrap = st->pending_wrap;
    t->saved_cursor_x = tm_clamp(st->saved_cursor_x, 0, w - 1);
    t->saved_cursor_y = tm_clamp(st->saved_cursor_y, 0, h - 1);
    t->saved_pending_wrap = st->saved_pending_wrap;
    t->saved_fg = st->saved_fg;
    t->saved_bg = st->saved_bg;
    t->saved_fg_palette_idx = st->saved_fg_palette_idx;
    t->saved_bold = st->saved_bold;
    t->saved_reverse = st->saved_reverse;
    t->saved_origin_mode = st->saved_origin_mode;
    t->saved_auto_wrap = st->saved_auto_wrap;
    t->saved_g0_line_drawing = st->saved_g0_line_drawing;
    t->saved_g1_line_drawing = st->saved_g1_line_drawing;
    t->saved_shift_out = st->saved_shift_out;

    int s_top = tm_clamp(st->scroll_top, 0, h - 1);
    int s_bot = tm_clamp(st->scroll_bottom, 0, h - 1);
    if (s_top < s_bot) {
        t->scroll_top = s_top;
        t->scroll_bottom = s_bot;
    } else {
        t->scroll_top = 0;
        t->scroll_bottom = h - 1;
    }
    t->current_fg = st->current_fg;
    t->current_bg = st->current_bg;
    t->current_fg_palette_idx = st->current_fg_palette_idx;
    t->bold = st->bold;
    t->reverse = st->reverse;
    t->origin_mode = st->origin_mode;
    t->auto_wrap = st->auto_wrap;
    t->application_cursor_keys = st->application_cursor_keys;
    t->bracketed_paste = st->bracketed_paste;
    t->mouse_tracking_mode = st->mouse_tracking_mode;
    t->mouse_encoding_mode = st->mouse_encoding_mode;
    t->g0_line_drawing = st->g0_line_drawing;
    t->g1_line_drawing = st->g1_line_drawing;
    t->shift_out = st->shift_out;
    t->last_printed_char = st->last_printed_char;
    t->cursor_visible = st->cursor_visible;
    t->bell_pending = st->bell_pending;

    t->dirty_rows[0] = 0;
    t->dirty_rows[1] = 0;
    for (int y = 0; y < h; ++y) {
        bool d = y < 64 ? (((st->dirty_rows_lo >> y) & 1ULL) != 0)
                        : (((st->dirty_rows_hi >> (y - 64)) & 1ULL) != 0);
        if (d) tm_set_row_dirty(t, y, true);
    }
    t->pending_full_scroll_up = st->pending_full_scroll_up;
    t->total_full_scroll_up_count = st->total_full_scroll_up_count;
    t->scroll_epoch = st->scroll_epoch;
    t->grid_generation = st->grid_generation;
    t->prev_rendered_cursor_x = st->prev_rendered_cursor_x;
    t->prev_rendered_cursor_y = st->prev_rendered_cursor_y;
    t->prev_rendered_cursor_visible = st->prev_rendered_cursor_visible;
    t->title[0] = '\0';
    tm_reset_parser(t);
    return true;
}

static int tm_encode_key_event_impl(const aerovm_terminal_t *t, int char_code, int key_code,
                                    uint8_t *out, size_t cap) {
    if (!out || cap == 0) return 0;
    if (char_code == 13 || key_code == 28 || key_code == 156) {
        out[0] = '\r';
        return 1;
    }
    if (char_code == 8 || key_code == 14) {
        out[0] = 0x7F;
        return 1;
    }
    if (char_code == 9 || key_code == 15) {
        out[0] = '\t';
        return 1;
    }
    if (char_code == 27 || key_code == 1) {
        out[0] = 0x1B;
        return 1;
    }

    bool app_cursor = t && t->application_cursor_keys;
    switch (key_code) {
        case 200: if (cap < 3) return 0; out[0] = 0x1B; out[1] = app_cursor ? 'O' : '['; out[2] = 'A'; return 3;
        case 208: if (cap < 3) return 0; out[0] = 0x1B; out[1] = app_cursor ? 'O' : '['; out[2] = 'B'; return 3;
        case 205: if (cap < 3) return 0; out[0] = 0x1B; out[1] = app_cursor ? 'O' : '['; out[2] = 'C'; return 3;
        case 203: if (cap < 3) return 0; out[0] = 0x1B; out[1] = app_cursor ? 'O' : '['; out[2] = 'D'; return 3;
        case 199: if (cap < 3) return 0; out[0] = 0x1B; out[1] = app_cursor ? 'O' : '['; out[2] = 'H'; return 3;
        case 207: if (cap < 3) return 0; out[0] = 0x1B; out[1] = app_cursor ? 'O' : '['; out[2] = 'F'; return 3;
        case 211: if (cap < 4) return 0; memcpy(out, "\x1b[3~", 4); return 4;
        case 210: if (cap < 4) return 0; memcpy(out, "\x1b[2~", 4); return 4;
        case 201: if (cap < 4) return 0; memcpy(out, "\x1b[5~", 4); return 4;
        case 209: if (cap < 4) return 0; memcpy(out, "\x1b[6~", 4); return 4;
        case 59: if (cap < 3) return 0; memcpy(out, "\x1bOP", 3); return 3;
        case 60: if (cap < 3) return 0; memcpy(out, "\x1bOQ", 3); return 3;
        case 61: if (cap < 3) return 0; memcpy(out, "\x1bOR", 3); return 3;
        case 62: if (cap < 3) return 0; memcpy(out, "\x1bOS", 3); return 3;
        case 63: if (cap < 5) return 0; memcpy(out, "\x1b[15~", 5); return 5;
        case 64: if (cap < 5) return 0; memcpy(out, "\x1b[17~", 5); return 5;
        case 65: if (cap < 5) return 0; memcpy(out, "\x1b[18~", 5); return 5;
        case 66: if (cap < 5) return 0; memcpy(out, "\x1b[19~", 5); return 5;
        case 67: if (cap < 5) return 0; memcpy(out, "\x1b[20~", 5); return 5;
        case 68: if (cap < 5) return 0; memcpy(out, "\x1b[21~", 5); return 5;
        case 87: if (cap < 5) return 0; memcpy(out, "\x1b[23~", 5); return 5;
        case 88: if (cap < 5) return 0; memcpy(out, "\x1b[24~", 5); return 5;
        default: break;
    }

    if ((char_code >= 1 && char_code <= 31) || (char_code >= 32 && char_code <= 126)) {
        out[0] = (uint8_t)char_code;
        return 1;
    }
    if (char_code >= 128 && char_code <= 0xFFFF) {
        uint32_t cp = (uint32_t)char_code;
        if (cp >= 0xD800 && cp <= 0xDFFF) cp = '?';
        if (cp < 0x800) {
            if (cap < 2) return 0;
            out[0] = (uint8_t)(0xC0 | (cp >> 6));
            out[1] = (uint8_t)(0x80 | (cp & 0x3F));
            return 2;
        }
        if (cap < 3) return 0;
        out[0] = (uint8_t)(0xE0 | (cp >> 12));
        out[1] = (uint8_t)(0x80 | ((cp >> 6) & 0x3F));
        out[2] = (uint8_t)(0x80 | (cp & 0x3F));
        return 3;
    }
    return 0;
}

int aerovm_terminal_encode_key_event(const aerovm_terminal_t *t, int char_code, int key_code,
                                      uint8_t *out, size_t cap) {
    return tm_encode_key_event_impl(t, char_code, key_code, out, cap);
}

int aerovm_terminal_encode_key(const aerovm_terminal_t *t, uint32_t codepoint, int special, int mods,
                                uint8_t *out, size_t cap) {
    if (!out || cap < 12) return -1;
    bool shift = (mods & 1) != 0, ctrl = (mods & 2) != 0, alt = (mods & 4) != 0;
    int mparam = 1 + (shift ? 1 : 0) + (alt ? 2 : 0) + (ctrl ? 4 : 0);
    int n = 0;
    if (special >= 1 && special <= 4) {
        char fin = (char)('A' + special - 1);
        if (alt) out[n++] = 0x1B;
        if (mparam > 1) {
            out[n++] = 0x1B; out[n++] = '['; out[n++] = '1'; out[n++] = ';';
            out[n++] = (uint8_t)('0' + mparam); out[n++] = (uint8_t)fin;
        } else if (t && t->application_cursor_keys) {
            out[n++] = 0x1B; out[n++] = 'O'; out[n++] = (uint8_t)fin;
        } else {
            out[n++] = 0x1B; out[n++] = '['; out[n++] = (uint8_t)fin;
        }
        return n;
    }
    if (special >= 5 && special <= 10) {
        char fin = special == 5 ? 'H' : (special == 6 ? 'F' : (special == 7 ? '2' : (special == 8 ? '3' : (special == 9 ? '5' : '6'))));
        bool tilde = special >= 7;
        if (alt) out[n++] = 0x1B;
        if (special <= 6 && mparam == 1 && t && t->application_cursor_keys) {
            out[n++] = 0x1B; out[n++] = 'O'; out[n++] = (uint8_t)fin; return n;
        }
        out[n++] = 0x1B; out[n++] = '[';
        if (mparam > 1) {
            out[n++] = '1'; out[n++] = ';'; out[n++] = (uint8_t)('0' + mparam);
        }
        out[n++] = (uint8_t)fin;
        if (tilde) out[n++] = '~';
        return n;
    }
    if (special >= 11 && special <= 14) {
        if (alt) out[n++] = 0x1B;
        out[n++] = 0x1B; out[n++] = 'O'; out[n++] = (uint8_t)('P' + special - 11);
        return n;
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
            out[n++] = c;
            return n;
        }
        if (alt) out[n++] = 0x1B;
        out[n++] = (uint8_t)codepoint;
        return n;
    }
    if (special == 0 && codepoint >= 0x80) {
        if (alt) out[n++] = 0x1B;
        if (codepoint < 0x800) {
            out[n++] = (uint8_t)(0xC0 | (codepoint >> 6));
            out[n++] = (uint8_t)(0x80 | (codepoint & 0x3F));
        } else if (codepoint < 0x10000) {
            out[n++] = (uint8_t)(0xE0 | (codepoint >> 12));
            out[n++] = (uint8_t)(0x80 | ((codepoint >> 6) & 0x3F));
            out[n++] = (uint8_t)(0x80 | (codepoint & 0x3F));
        } else {
            out[n++] = (uint8_t)(0xF0 | (codepoint >> 18));
            out[n++] = (uint8_t)(0x80 | ((codepoint >> 12) & 0x3F));
            out[n++] = (uint8_t)(0x80 | ((codepoint >> 6) & 0x3F));
            out[n++] = (uint8_t)(0x80 | (codepoint & 0x3F));
        }
        return n;
    }
    return 0;
}

static int tm_mouse_mods_to_xterm(int mods) {
    int bits = 0;
    if (mods & 1) bits |= 4;
    if (mods & 4) bits |= 8;
    if (mods & 2) bits |= 16;
    return bits;
}

static int tm_map_mc_button_to_xterm(int mc_button) {
    if (mc_button == 0) return 0;
    if (mc_button == 1) return 2;
    if (mc_button == 2) return 1;
    return -1;
}

static int tm_emit_mouse_report(int cb, int col, int row, bool is_release, int encoding,
                                int term_w, int term_h, uint8_t *out, size_t cap) {
    int max_x = term_w > 1 ? term_w : 1;
    int max_y = term_h > 1 ? term_h : 1;
    int cx = tm_clamp(col, 1, max_x);
    int cy = tm_clamp(row, 1, max_y);
    char buf[64];
    if (encoding == 1006) {
        int n = snprintf(buf, sizeof(buf), "\x1b[<%d;%d;%d%c", cb, cx, cy, is_release ? 'm' : 'M');
        if (n <= 0 || (size_t)n > cap) return -1;
        memcpy(out, buf, (size_t)n);
        return n;
    }
    if (encoding == 1015) {
        int n = snprintf(buf, sizeof(buf), "\x1b[%d;%d;%dM", 32 + cb, cx, cy);
        if (n <= 0 || (size_t)n > cap) return -1;
        memcpy(out, buf, (size_t)n);
        return n;
    }
    int clamped_x = cx < 223 ? cx : 223;
    int clamped_y = cy < 223 ? cy : 223;
    if (cap < 6) return -1;
    out[0] = 0x1B; out[1] = '['; out[2] = 'M';
    out[3] = (uint8_t)(32 + cb);
    out[4] = (uint8_t)(32 + clamped_x);
    out[5] = (uint8_t)(32 + clamped_y);
    return 6;
}

int aerovm_terminal_encode_mouse_action(const aerovm_terminal_t *t, int action, int mc_button,
                                         int col, int row, int delta, int mods,
                                         uint8_t *out, size_t cap) {
    if (!t || !out) return -1;
    int mode = t->mouse_tracking_mode;
    int encoding = t->mouse_encoding_mode;
    if (mode == 0) return 0;
    if (action == 1) {
        int xterm_btn = tm_map_mc_button_to_xterm(mc_button);
        if (xterm_btn < 0) return 0;
        int mod_bits = (mode == 9) ? 0 : tm_mouse_mods_to_xterm(mods);
        int cb = xterm_btn | mod_bits;
        return tm_emit_mouse_report(cb, col, row, false, encoding, t->width, t->height, out, cap);
    }
    if (action == 2) {
        if (mode != 1000 && mode != 1002 && mode != 1003) return 0;
        int mod_bits = tm_mouse_mods_to_xterm(mods);
        int cb;
        if (encoding == 1006) {
            int xterm_btn = tm_map_mc_button_to_xterm(mc_button);
            if (xterm_btn < 0) xterm_btn = 0;
            cb = xterm_btn | mod_bits;
        } else {
            cb = 3 | mod_bits;
        }
        return tm_emit_mouse_report(cb, col, row, true, encoding, t->width, t->height, out, cap);
    }
    if (action == 3) {
        int xterm_btn = tm_map_mc_button_to_xterm(mc_button);
        if (xterm_btn < 0) return 0;
        if (mode != 1002 && mode != 1003) return 0;
        int cb = (32 + xterm_btn) | tm_mouse_mods_to_xterm(mods);
        return tm_emit_mouse_report(cb, col, row, false, encoding, t->width, t->height, out, cap);
    }
    if (action == 4) {
        if (mode != 1003) return 0;
        int cb = 35 | tm_mouse_mods_to_xterm(mods);
        return tm_emit_mouse_report(cb, col, row, false, encoding, t->width, t->height, out, cap);
    }
    if (action == 5) {
        if (delta == 0) return 0;
        if (mode != 1000 && mode != 1002 && mode != 1003) return 0;
        int base = delta > 0 ? 64 : 65;
        int cb = base | tm_mouse_mods_to_xterm(mods);
        return tm_emit_mouse_report(cb, col, row, false, encoding, t->width, t->height, out, cap);
    }
    return 0;
}

int aerovm_terminal_encode_mouse(const aerovm_terminal_t *t, int button, int x, int y, bool press,
                                  bool release, int mods, uint8_t *out, size_t cap) {
    if (!t || !out) return 0;
    if (t->mouse_tracking_mode == 0) return 0;
    int action = release ? 2 : (press ? 1 : 3);
    int n = aerovm_terminal_encode_mouse_action(t, action, button, x + 1, y + 1, 0, mods, out, cap);
    return n < 0 ? 0 : n;
}

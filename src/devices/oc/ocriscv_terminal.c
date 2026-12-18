/* Pure-C VT100/xterm terminal core: byte-exact parity with OcConsoleBridge.
 * UTF-8, CSI/DCS/OSC/APC parser, DEC special graphics G0/G1 + SO/SI, alternate screen,
 * scroll regions, 16/256/24-bit SGR (semicolon + ITU T.416 colon), editing primitives,
 * XTWINOPS queries/resize, DEC private modes/DECRQM, dirty/scroll metadata, key/mouse input. */
#include "ocriscv_platform_internal.h"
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

struct ocriscv_terminal {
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

    ocriscv_term_reply_fn reply_fn;
    void *reply_user;
};

static const uint32_t tm_ansi_palette[16] = {
    0x000000U, 0xCC0000U, 0x00CC00U, 0xCCCC00U, 0x3465A4U, 0xCC00CCU, 0x00CCCCU, 0xCCCCCCU,
    0x555555U, 0xFF5555U, 0x55FF55U, 0xFFFF55U, 0x5555FFU, 0xFF55FFU, 0x55FFFFU, 0xFFFFFFU
};

static const uint16_t tm_dec_graphics[32] = {
    0x0020, 0x25C6, 0x2592, 0x2409, 0x240C, 0x240D, 0x240A, 0x00B0,
    0x00B1, 0x2424, 0x240B, 0x2518, 0x2510, 0x250C, 0x2514, 0x253C,
    0x23BA, 0x23BB, 0x2500, 0x23BC, 0x23BD, 0x251C, 0x2524, 0x2534,
    0x252C, 0x2502, 0x2264, 0x2265, 0x03C0, 0x2260, 0x00A3, 0x00B7
};

static int tm_clamp(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static uint32_t tm_ansi256_to_rgb(int n) {
    int idx = tm_clamp(n, 0, 255);
    if (idx < 16) return tm_ansi_palette[idx];
    if (idx < 232) {
        int c = idx - 16;
        int r = (c / 36) % 6;
        int g = (c / 6) % 6;
        int b = c % 6;
        int rv = (r == 0) ? 0 : 55 + r * 40;
        int gv = (g == 0) ? 0 : 55 + g * 40;
        int bv = (b == 0) ? 0 : 55 + b * 40;
        return ((uint32_t)rv << 16) | ((uint32_t)gv << 8) | (uint32_t)bv;
    }
    int gray = 8 + (idx - 232) * 10;
    return ((uint32_t)gray << 16) | ((uint32_t)gray << 8) | (uint32_t)gray;
}

static tm_cell_t *tm_grid_alloc(int w, int h) {
    size_t n = (size_t)w * (size_t)h;
    tm_cell_t *g = (tm_cell_t *)calloc(n ? n : 1, sizeof(tm_cell_t));
    if (!g) return NULL;
    for (size_t i = 0; i < n; ++i) {
        g[i].ch = ' ';
        g[i].fg = TM_DEFAULT_FG;
        g[i].bg = TM_DEFAULT_BG;
        g[i].attr = 0;
    }
    return g;
}

static tm_cell_t *tm_row(ocriscv_terminal_t *t, int y) {
    return t->cells + (size_t)y * (size_t)t->width;
}

static bool tm_row_dirty(const ocriscv_terminal_t *t, int y) {
    if (y < 0 || y >= t->height) return false;
    return ((t->dirty_rows[y >> 6] >> (y & 63)) & 1ULL) != 0;
}

static void tm_set_row_dirty(ocriscv_terminal_t *t, int y, bool dirty) {
    if (y < 0 || y >= t->height) return;
    uint64_t mask = 1ULL << (y & 63);
    if (dirty) t->dirty_rows[y >> 6] |= mask;
    else t->dirty_rows[y >> 6] &= ~mask;
}

static void tm_clear_dirty(ocriscv_terminal_t *t) {
    t->dirty_rows[0] = 0;
    t->dirty_rows[1] = 0;
}

static void tm_fill_dirty_all(ocriscv_terminal_t *t) {
    tm_clear_dirty(t);
    for (int y = 0; y < t->height; ++y) tm_set_row_dirty(t, y, true);
}

static void tm_mark_cursor_rows_dirty(ocriscv_terminal_t *t) {
    if (t->prev_rendered_cursor_y >= 0 && t->prev_rendered_cursor_y < t->height) {
        tm_set_row_dirty(t, t->prev_rendered_cursor_y, true);
    }
    if (t->cursor_y >= 0 && t->cursor_y < t->height) {
        tm_set_row_dirty(t, t->cursor_y, true);
    }
}

static uint32_t tm_effective_fg(const ocriscv_terminal_t *t) {
    return t->reverse ? t->current_bg : t->current_fg;
}

static uint32_t tm_effective_bg(const ocriscv_terminal_t *t) {
    return t->reverse ? t->current_fg : t->current_bg;
}

static void tm_reply(ocriscv_terminal_t *t, const char *fmt, ...) {
    if (!t->reply_fn) return;
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    size_t len = (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1U;
    t->reply_fn(t->reply_user, (const uint8_t *)buf, len);
}

static void tm_reset_parser(ocriscv_terminal_t *t) {
    t->parser_state = TM_STATE_NORMAL;
    t->csi_param_count = 0;
    t->csi_current_param = 0;
    t->csi_has_current_param = false;
    t->csi_in_sub_param = false;
    t->csi_prefix = 0;
    t->csi_intermediate = 0;
    t->csi_invalid = false;
    t->charset_target = 0;
    t->osc_len = 0;
    t->dcs_len = 0;
    t->utf8_codepoint = 0;
    t->utf8_remaining = 0;
}

static void tm_reset_attributes(ocriscv_terminal_t *t) {
    t->current_fg = TM_DEFAULT_FG;
    t->current_bg = TM_DEFAULT_BG;
    t->current_fg_palette_idx = -1;
    t->bold = false;
    t->reverse = false;
}

static void tm_save_cursor(ocriscv_terminal_t *t) {
    t->saved_cursor_x = t->cursor_x;
    t->saved_cursor_y = t->cursor_y;
    t->saved_pending_wrap = t->pending_wrap;
    t->saved_fg = t->current_fg;
    t->saved_bg = t->current_bg;
    t->saved_fg_palette_idx = t->current_fg_palette_idx;
    t->saved_bold = t->bold;
    t->saved_reverse = t->reverse;
    t->saved_origin_mode = t->origin_mode;
    t->saved_auto_wrap = t->auto_wrap;
    t->saved_g0_line_drawing = t->g0_line_drawing;
    t->saved_g1_line_drawing = t->g1_line_drawing;
    t->saved_shift_out = t->shift_out;
}

static void tm_restore_cursor(ocriscv_terminal_t *t) {
    t->cursor_x = tm_clamp(t->saved_cursor_x, 0, t->width - 1);
    t->cursor_y = tm_clamp(t->saved_cursor_y, 0, t->height - 1);
    t->pending_wrap = t->saved_pending_wrap;
    t->current_fg = t->saved_fg;
    t->current_bg = t->saved_bg;
    t->current_fg_palette_idx = t->saved_fg_palette_idx;
    t->bold = t->saved_bold;
    t->reverse = t->saved_reverse;
    t->origin_mode = t->saved_origin_mode;
    t->auto_wrap = t->saved_auto_wrap;
    t->g0_line_drawing = t->saved_g0_line_drawing;
    t->g1_line_drawing = t->saved_g1_line_drawing;
    t->shift_out = t->saved_shift_out;
}

static void tm_clear_row(ocriscv_terminal_t *t, int y, uint32_t fg, uint32_t bg) {
    if (y < 0 || y >= t->height) return;
    tm_cell_t *row = tm_row(t, y);
    for (int x = 0; x < t->width; ++x) {
        row[x].ch = ' ';
        row[x].fg = fg;
        row[x].bg = bg;
        row[x].attr = 0;
    }
    tm_set_row_dirty(t, y, true);
}

static void tm_clear_row_range(ocriscv_terminal_t *t, int y, int start_x, int end_x, uint32_t fg, uint32_t bg) {
    if (y < 0 || y >= t->height) return;
    int s = tm_clamp(start_x, 0, t->width);
    int e = tm_clamp(end_x, s, t->width);
    if (s >= e) return;
    tm_cell_t *row = tm_row(t, y);
    for (int x = s; x < e; ++x) {
        row[x].ch = ' ';
        row[x].fg = fg;
        row[x].bg = bg;
        row[x].attr = 0;
    }
    tm_set_row_dirty(t, y, true);
}

static void tm_copy_grid_into(const tm_cell_t *src, int src_w, int src_h,
                              tm_cell_t *dst, int dst_w, int dst_h) {
    for (int y = 0; y < dst_h; ++y) {
        tm_cell_t *drow = dst + (size_t)y * (size_t)dst_w;
        for (int x = 0; x < dst_w; ++x) {
            drow[x].ch = ' ';
            drow[x].fg = TM_DEFAULT_FG;
            drow[x].bg = TM_DEFAULT_BG;
            drow[x].attr = 0;
        }
        if (y < src_h) {
            const tm_cell_t *srow = src + (size_t)y * (size_t)src_w;
            int cw = src_w < dst_w ? src_w : dst_w;
            if (cw > 0) memcpy(drow, srow, (size_t)cw * sizeof(tm_cell_t));
        }
    }
}

static void tm_reset_locked(ocriscv_terminal_t *t) {
    free(t->saved_main);
    t->saved_main = NULL;
    t->saved_main_w = 0;
    t->saved_main_h = 0;
    t->using_alt = false;
    t->guest_window_resized = false;

    t->cursor_x = 0;
    t->cursor_y = 0;
    t->pending_wrap = false;
    t->saved_cursor_x = 0;
    t->saved_cursor_y = 0;
    t->saved_pending_wrap = false;
    t->saved_fg = TM_DEFAULT_FG;
    t->saved_bg = TM_DEFAULT_BG;
    t->saved_fg_palette_idx = -1;
    t->saved_bold = false;
    t->saved_reverse = false;
    t->saved_origin_mode = false;
    t->saved_auto_wrap = true;
    t->saved_g0_line_drawing = false;
    t->saved_g1_line_drawing = false;
    t->saved_shift_out = false;
    t->scroll_top = 0;
    t->scroll_bottom = t->height - 1;
    t->current_fg = TM_DEFAULT_FG;
    t->current_bg = TM_DEFAULT_BG;
    t->current_fg_palette_idx = -1;
    t->bold = false;
    t->reverse = false;
    t->origin_mode = false;
    t->auto_wrap = true;
    t->application_cursor_keys = false;
    t->bracketed_paste = false;
    t->mouse_tracking_mode = 0;
    t->mouse_encoding_mode = 0;
    t->g0_line_drawing = false;
    t->g1_line_drawing = false;
    t->shift_out = false;
    t->last_printed_char = 0;
    t->cursor_visible = true;
    t->bell_pending = false;
    t->pending_full_scroll_up = 0;
    t->scroll_epoch++;
    t->grid_generation++;
    tm_reset_parser(t);
    t->title[0] = '\0';
    for (int y = 0; y < t->height; ++y) tm_clear_row(t, y, TM_DEFAULT_FG, TM_DEFAULT_BG);
    t->prev_rendered_cursor_x = -1;
    t->prev_rendered_cursor_y = -1;
    t->prev_rendered_cursor_visible = false;
}

static void tm_soft_reset_locked(ocriscv_terminal_t *t) {
    t->cursor_visible = true;
    t->origin_mode = false;
    t->auto_wrap = true;
    t->application_cursor_keys = false;
    t->mouse_tracking_mode = 0;
    t->mouse_encoding_mode = 0;
    t->scroll_top = 0;
    t->scroll_bottom = t->height - 1;
    t->pending_wrap = false;
    t->g0_line_drawing = false;
    t->g1_line_drawing = false;
    t->shift_out = false;
    tm_reset_attributes(t);
    t->saved_cursor_x = 0;
    t->saved_cursor_y = 0;
    t->saved_pending_wrap = false;
    t->saved_fg = TM_DEFAULT_FG;
    t->saved_bg = TM_DEFAULT_BG;
    t->saved_fg_palette_idx = -1;
    t->saved_bold = false;
    t->saved_reverse = false;
    t->saved_origin_mode = false;
    t->saved_auto_wrap = true;
    t->saved_g0_line_drawing = false;
    t->saved_g1_line_drawing = false;
    t->saved_shift_out = false;
    tm_mark_cursor_rows_dirty(t);
}

static void tm_line_feed(ocriscv_terminal_t *t);
static void tm_scroll_up(ocriscv_terminal_t *t, int top, int bottom, int lines);
static void tm_scroll_down(ocriscv_terminal_t *t, int top, int bottom, int lines);

static void tm_put_char(ocriscv_terminal_t *t, uint32_t ch) {
    if (t->pending_wrap) {
        t->pending_wrap = false;
        if (t->auto_wrap) {
            t->cursor_x = 0;
            tm_line_feed(t);
        }
    }
    t->last_printed_char = ch;
    uint32_t fg = tm_effective_fg(t);
    uint32_t bg = tm_effective_bg(t);
    tm_cell_t *c = &tm_row(t, t->cursor_y)[t->cursor_x];
    uint16_t attr = (uint16_t)((t->bold ? 1 : 0) | (t->reverse ? 8 : 0));
    if (c->ch != ch || c->fg != fg || c->bg != bg) {
        c->ch = ch;
        c->fg = fg;
        c->bg = bg;
        c->attr = attr;
        tm_set_row_dirty(t, t->cursor_y, true);
    } else {
        c->attr = attr;
    }
    if (t->cursor_x >= t->width - 1) {
        if (t->auto_wrap) t->pending_wrap = true;
    } else {
        t->cursor_x++;
    }
}

static void tm_put_code_point(ocriscv_terminal_t *t, int cp) {
    if (cp < 0x20 || cp == 0x7F) return;
    if (cp <= 0xFFFF) tm_put_char(t, (uint32_t)cp);
    else tm_put_char(t, '?');
}

static void tm_line_feed(ocriscv_terminal_t *t) {
    t->pending_wrap = false;
    if (t->cursor_y == t->scroll_bottom) {
        tm_scroll_up(t, t->scroll_top, t->scroll_bottom, 1);
    } else if (t->cursor_y < t->height - 1) {
        t->cursor_y++;
    }
}

static void tm_reverse_index(ocriscv_terminal_t *t) {
    t->pending_wrap = false;
    if (t->cursor_y == t->scroll_top) {
        tm_scroll_down(t, t->scroll_top, t->scroll_bottom, 1);
    } else if (t->cursor_y > 0) {
        t->cursor_y--;
    }
}

static void tm_scroll_up(ocriscv_terminal_t *t, int top, int bottom, int lines) {
    if (top < 0 || bottom >= t->height || top > bottom || lines <= 0) return;
    int region_height = bottom - top + 1;
    int shift = lines < region_height ? lines : region_height;
    uint32_t fg = tm_effective_fg(t);
    uint32_t bg = tm_effective_bg(t);

    if (top == 0 && bottom == t->height - 1) {
        uint64_t old_lo = t->dirty_rows[0];
        uint64_t old_hi = t->dirty_rows[1];
        if (shift < t->height) {
            size_t move_cells = (size_t)(t->height - shift) * (size_t)t->width;
            if (move_cells > 0) {
                memmove(t->cells, t->cells + (size_t)shift * (size_t)t->width,
                        move_cells * sizeof(tm_cell_t));
            }
        }
        for (int y = t->height - shift; y < t->height; ++y) {
            if (y < 0) continue;
            tm_cell_t *row = tm_row(t, y);
            for (int x = 0; x < t->width; ++x) {
                row[x].ch = ' ';
                row[x].fg = fg;
                row[x].bg = bg;
                row[x].attr = 0;
            }
        }
        tm_clear_dirty(t);
        int keep = t->height - shift;
        for (int y = 0; y < keep; ++y) {
            int src = y + shift;
            bool d = src < 64 ? (((old_lo >> src) & 1ULL) != 0)
                              : (((old_hi >> (src - 64)) & 1ULL) != 0);
            if (d) tm_set_row_dirty(t, y, true);
        }
        for (int y = keep; y < t->height; ++y) tm_set_row_dirty(t, y, true);

        if (t->pending_full_scroll_up + shift < t->height) {
            t->pending_full_scroll_up += shift;
            t->total_full_scroll_up_count += (uint64_t)shift;
        } else {
            t->pending_full_scroll_up = 0;
            t->scroll_epoch++;
            tm_fill_dirty_all(t);
        }
        return;
    }

    if (t->pending_full_scroll_up > 0) {
        t->pending_full_scroll_up = 0;
        t->scroll_epoch++;
        tm_fill_dirty_all(t);
    }
    if (shift < region_height) {
        size_t move_cells = (size_t)(region_height - shift) * (size_t)t->width;
        memmove(tm_row(t, top), tm_row(t, top + shift), move_cells * sizeof(tm_cell_t));
    }
    for (int y = bottom - shift + 1; y <= bottom; ++y) {
        if (y < top) continue;
        tm_cell_t *row = tm_row(t, y);
        for (int x = 0; x < t->width; ++x) {
            row[x].ch = ' ';
            row[x].fg = fg;
            row[x].bg = bg;
            row[x].attr = 0;
        }
    }
    for (int y = top; y <= bottom; ++y) tm_set_row_dirty(t, y, true);
}

static void tm_scroll_down(ocriscv_terminal_t *t, int top, int bottom, int lines) {
    if (top < 0 || bottom >= t->height || top > bottom || lines <= 0) return;
    if (t->pending_full_scroll_up > 0) {
        t->pending_full_scroll_up = 0;
        t->scroll_epoch++;
        tm_fill_dirty_all(t);
    }
    int region_height = bottom - top + 1;
    int shift = lines < region_height ? lines : region_height;
    uint32_t fg = tm_effective_fg(t);
    uint32_t bg = tm_effective_bg(t);

    if (shift < region_height) {
        size_t move_cells = (size_t)(region_height - shift) * (size_t)t->width;
        memmove(tm_row(t, top + shift), tm_row(t, top), move_cells * sizeof(tm_cell_t));
    }
    for (int y = top; y < top + shift; ++y) {
        tm_cell_t *row = tm_row(t, y);
        for (int x = 0; x < t->width; ++x) {
            row[x].ch = ' ';
            row[x].fg = fg;
            row[x].bg = bg;
            row[x].attr = 0;
        }
    }
    for (int y = top; y <= bottom; ++y) tm_set_row_dirty(t, y, true);
}

static void tm_enter_alt(ocriscv_terminal_t *t, bool save_cur, bool clear_alt) {
    if (save_cur) tm_save_cursor(t);
    if (!t->using_alt) {
        free(t->saved_main);
        t->saved_main = t->cells;
        t->saved_main_w = t->width;
        t->saved_main_h = t->height;
        t->cells = tm_grid_alloc(t->width, t->height);
        if (!t->cells) {
            t->cells = t->saved_main;
            t->saved_main = NULL;
            t->saved_main_w = 0;
            t->saved_main_h = 0;
            return;
        }
        t->using_alt = true;
        for (int y = 0; y < t->height; ++y) tm_clear_row(t, y, TM_DEFAULT_FG, TM_DEFAULT_BG);
    } else if (clear_alt) {
        for (int y = 0; y < t->height; ++y) tm_clear_row(t, y, TM_DEFAULT_FG, TM_DEFAULT_BG);
    }
    t->scroll_top = 0;
    t->scroll_bottom = t->height - 1;
    t->origin_mode = false;
    t->pending_wrap = false;
    t->pending_full_scroll_up = 0;
    t->grid_generation++;
    t->prev_rendered_cursor_x = -1;
    t->prev_rendered_cursor_y = -1;
    t->prev_rendered_cursor_visible = false;
    tm_fill_dirty_all(t);
}

static void tm_exit_alt(ocriscv_terminal_t *t, bool restore_cur) {
    if (t->using_alt) {
        if (t->saved_main) {
            if (t->saved_main_w == t->width && t->saved_main_h == t->height) {
                free(t->cells);
                t->cells = t->saved_main;
                t->saved_main = NULL;
            } else {
                tm_cell_t *adapted = tm_grid_alloc(t->width, t->height);
                if (adapted) {
                    tm_copy_grid_into(t->saved_main, t->saved_main_w, t->saved_main_h,
                                      adapted, t->width, t->height);
                    free(t->cells);
                    free(t->saved_main);
                    t->cells = adapted;
                    t->saved_main = NULL;
                } else {
                    free(t->saved_main);
                    t->saved_main = NULL;
                }
            }
        }
        t->saved_main_w = 0;
        t->saved_main_h = 0;
        t->using_alt = false;
        t->scroll_top = 0;
        t->scroll_bottom = t->height - 1;
        t->pending_full_scroll_up = 0;
        t->grid_generation++;
        t->prev_rendered_cursor_x = -1;
        t->prev_rendered_cursor_y = -1;
        t->prev_rendered_cursor_visible = false;
        tm_fill_dirty_all(t);
    }
    if (restore_cur) tm_restore_cursor(t);
}

static void tm_resize_locked(ocriscv_terminal_t *t, int new_w, int new_h) {
    int clamped_w = tm_clamp(new_w, 1, TM_MAX_W);
    int clamped_h = tm_clamp(new_h, 1, TM_MAX_H);
    if (clamped_w == t->width && clamped_h == t->height) return;
    int old_w = t->width;
    int old_h = t->height;
    tm_cell_t *old_cells = t->cells;
    tm_cell_t *new_cells = tm_grid_alloc(clamped_w, clamped_h);
    if (!new_cells) return;
    tm_copy_grid_into(old_cells, old_w, old_h, new_cells, clamped_w, clamped_h);
    free(old_cells);

    t->width = clamped_w;
    t->height = clamped_h;
    t->cells = new_cells;
    t->pending_full_scroll_up = 0;
    t->scroll_epoch++;
    t->scroll_top = 0;
    t->scroll_bottom = clamped_h - 1;
    t->grid_generation++;
    tm_fill_dirty_all(t);

    if (t->using_alt && t->saved_main) {
        tm_cell_t *new_main = tm_grid_alloc(clamped_w, clamped_h);
        if (new_main) {
            tm_copy_grid_into(t->saved_main, t->saved_main_w, t->saved_main_h,
                              new_main, clamped_w, clamped_h);
            free(t->saved_main);
            t->saved_main = new_main;
            t->saved_main_w = clamped_w;
            t->saved_main_h = clamped_h;
        }
    }

    t->cursor_x = tm_clamp(t->cursor_x, 0, clamped_w - 1);
    t->cursor_y = tm_clamp(t->cursor_y, 0, clamped_h - 1);
    t->saved_cursor_x = tm_clamp(t->saved_cursor_x, 0, clamped_w - 1);
    t->saved_cursor_y = tm_clamp(t->saved_cursor_y, 0, clamped_h - 1);
    t->pending_wrap = false;
    t->prev_rendered_cursor_x = -1;
    t->prev_rendered_cursor_y = -1;
    t->prev_rendered_cursor_visible = false;
}

static int tm_csi_param(const ocriscv_terminal_t *t, int index, int default_val) {
    if (index >= t->csi_param_count) return default_val;
    int v = t->csi_params[index];
    return v == 0 ? default_val : v;
}

static int tm_csi_raw(const ocriscv_terminal_t *t, int index, int default_val) {
    if (index >= t->csi_param_count) return default_val;
    return t->csi_params[index];
}

static void tm_apply_extended_rgb(ocriscv_terminal_t *t, uint32_t rgb, bool foreground) {
    if (foreground) {
        t->current_fg_palette_idx = -1;
        t->current_fg = rgb;
    } else {
        t->current_bg = rgb;
    }
}

static int tm_parse_extended_color(ocriscv_terminal_t *t, int index, bool foreground) {
    int sub_count = t->csi_sub_param_counts[index];
    if (sub_count > 0) {
        int mode = t->csi_sub_params[index][0];
        if (mode == 5 && sub_count >= 2) {
            tm_apply_extended_rgb(t, tm_ansi256_to_rgb(t->csi_sub_params[index][1]), foreground);
        } else if (mode == 2 && sub_count >= 5) {
            int r = tm_clamp(t->csi_sub_params[index][2], 0, 255);
            int g = tm_clamp(t->csi_sub_params[index][3], 0, 255);
            int b = tm_clamp(t->csi_sub_params[index][4], 0, 255);
            tm_apply_extended_rgb(t, ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b, foreground);
        } else if (mode == 2 && sub_count == 4) {
            int r = tm_clamp(t->csi_sub_params[index][1], 0, 255);
            int g = tm_clamp(t->csi_sub_params[index][2], 0, 255);
            int b = tm_clamp(t->csi_sub_params[index][3], 0, 255);
            tm_apply_extended_rgb(t, ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b, foreground);
        }
        return index;
    }
    if (index + 1 >= t->csi_param_count) return index;
    int mode = t->csi_params[index + 1];
    if (mode == 5 && index + 2 < t->csi_param_count) {
        tm_apply_extended_rgb(t, tm_ansi256_to_rgb(t->csi_params[index + 2]), foreground);
        return index + 2;
    }
    if (mode == 2 && index + 4 < t->csi_param_count) {
        int r = tm_clamp(t->csi_params[index + 2], 0, 255);
        int g = tm_clamp(t->csi_params[index + 3], 0, 255);
        int b = tm_clamp(t->csi_params[index + 4], 0, 255);
        tm_apply_extended_rgb(t, ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b, foreground);
        return index + 4;
    }
    return index;
}

static void tm_apply_sgr(ocriscv_terminal_t *t) {
    if (t->csi_param_count == 0) {
        tm_reset_attributes(t);
        return;
    }
    for (int i = 0; i < t->csi_param_count; ++i) {
        int p = t->csi_params[i];
        if (p == 0) {
            tm_reset_attributes(t);
        } else if (p == 1) {
            t->bold = true;
            if (t->current_fg_palette_idx >= 0 && t->current_fg_palette_idx < 8) {
                t->current_fg = tm_ansi_palette[t->current_fg_palette_idx + 8];
            }
        } else if (p == 2 || p == 22) {
            t->bold = false;
            if (t->current_fg_palette_idx >= 0 && t->current_fg_palette_idx < 8) {
                t->current_fg = tm_ansi_palette[t->current_fg_palette_idx];
            }
        } else if (p == 7) {
            t->reverse = true;
        } else if (p == 27) {
            t->reverse = false;
        } else if (p >= 30 && p <= 37) {
            int idx = p - 30;
            t->current_fg_palette_idx = idx;
            t->current_fg = tm_ansi_palette[t->bold ? idx + 8 : idx];
        } else if (p == 38) {
            i = tm_parse_extended_color(t, i, true);
        } else if (p == 39) {
            t->current_fg_palette_idx = -1;
            t->current_fg = TM_DEFAULT_FG;
        } else if (p >= 40 && p <= 47) {
            t->current_bg = tm_ansi_palette[p - 40];
        } else if (p == 48) {
            i = tm_parse_extended_color(t, i, false);
        } else if (p == 49) {
            t->current_bg = TM_DEFAULT_BG;
        } else if (p >= 90 && p <= 97) {
            int idx = (p - 90) + 8;
            t->current_fg_palette_idx = idx;
            t->current_fg = tm_ansi_palette[idx];
        } else if (p >= 100 && p <= 107) {
            t->current_bg = tm_ansi_palette[(p - 100) + 8];
        }
    }
}

static void tm_erase_display(ocriscv_terminal_t *t, int mode) {
    uint32_t fg = tm_effective_fg(t);
    uint32_t bg = tm_effective_bg(t);
    if (mode == 0) {
        tm_clear_row_range(t, t->cursor_y, t->cursor_x, t->width, fg, bg);
        for (int y = t->cursor_y + 1; y < t->height; ++y) tm_clear_row(t, y, fg, bg);
    } else if (mode == 1) {
        for (int y = 0; y < t->cursor_y; ++y) tm_clear_row(t, y, fg, bg);
        int end = t->cursor_x + 1;
        if (end > t->width) end = t->width;
        tm_clear_row_range(t, t->cursor_y, 0, end, fg, bg);
    } else if (mode == 2 || mode == 3) {
        t->pending_full_scroll_up = 0;
        t->scroll_epoch++;
        for (int y = 0; y < t->height; ++y) tm_clear_row(t, y, fg, bg);
    }
}

static void tm_erase_line(ocriscv_terminal_t *t, int mode) {
    uint32_t fg = tm_effective_fg(t);
    uint32_t bg = tm_effective_bg(t);
    if (mode == 0) {
        tm_clear_row_range(t, t->cursor_y, t->cursor_x, t->width, fg, bg);
    } else if (mode == 1) {
        int end = t->cursor_x + 1;
        if (end > t->width) end = t->width;
        tm_clear_row_range(t, t->cursor_y, 0, end, fg, bg);
    } else if (mode == 2) {
        tm_clear_row(t, t->cursor_y, fg, bg);
    }
}

static void tm_delete_chars(ocriscv_terminal_t *t, int count) {
    t->pending_wrap = false;
    int n = count < (t->width - t->cursor_x) ? count : (t->width - t->cursor_x);
    if (n <= 0) return;
    tm_cell_t *row = tm_row(t, t->cursor_y);
    int remain = t->width - t->cursor_x - n;
    if (remain > 0) {
        memmove(row + t->cursor_x, row + t->cursor_x + n, (size_t)remain * sizeof(tm_cell_t));
    }
    uint32_t fg = tm_effective_fg(t);
    uint32_t bg = tm_effective_bg(t);
    for (int x = t->width - n; x < t->width; ++x) {
        row[x].ch = ' ';
        row[x].fg = fg;
        row[x].bg = bg;
        row[x].attr = 0;
    }
    tm_set_row_dirty(t, t->cursor_y, true);
}

static void tm_insert_chars(ocriscv_terminal_t *t, int count) {
    t->pending_wrap = false;
    int n = count < (t->width - t->cursor_x) ? count : (t->width - t->cursor_x);
    if (n <= 0) return;
    tm_cell_t *row = tm_row(t, t->cursor_y);
    int remain = t->width - t->cursor_x - n;
    if (remain > 0) {
        memmove(row + t->cursor_x + n, row + t->cursor_x, (size_t)remain * sizeof(tm_cell_t));
    }
    uint32_t fg = tm_effective_fg(t);
    uint32_t bg = tm_effective_bg(t);
    for (int x = t->cursor_x; x < t->cursor_x + n; ++x) {
        row[x].ch = ' ';
        row[x].fg = fg;
        row[x].bg = bg;
        row[x].attr = 0;
    }
    tm_set_row_dirty(t, t->cursor_y, true);
}

static void tm_erase_chars(ocriscv_terminal_t *t, int count) {
    t->pending_wrap = false;
    int end = t->cursor_x + count;
    if (end > t->width) end = t->width;
    tm_clear_row_range(t, t->cursor_y, t->cursor_x, end, tm_effective_fg(t), tm_effective_bg(t));
}

static void tm_execute_private_csi(ocriscv_terminal_t *t, char final_char) {
    if (t->csi_intermediate == '$' && final_char == 'p') {
        int mode = tm_csi_raw(t, 0, 0);
        int status;
        switch (mode) {
            case 1: status = t->application_cursor_keys ? 1 : 2; break;
            case 6: status = t->origin_mode ? 1 : 2; break;
            case 7: status = t->auto_wrap ? 1 : 2; break;
            case 9: status = (t->mouse_tracking_mode == 9) ? 1 : 2; break;
            case 25: status = t->cursor_visible ? 1 : 2; break;
            case 47:
            case 1047:
            case 1049: status = t->using_alt ? 1 : 2; break;
            case 1000: status = (t->mouse_tracking_mode == 1000) ? 1 : 2; break;
            case 1002: status = (t->mouse_tracking_mode == 1002) ? 1 : 2; break;
            case 1003: status = (t->mouse_tracking_mode == 1003) ? 1 : 2; break;
            case 1006: status = (t->mouse_encoding_mode == 1006) ? 1 : 2; break;
            case 1015: status = (t->mouse_encoding_mode == 1015) ? 1 : 2; break;
            case 2004: status = t->bracketed_paste ? 1 : 2; break;
            case 2026: status = 2; break;
            default: status = 0; break;
        }
        tm_reply(t, "\x1b[?%d;%d$y", mode, status);
        return;
    }
    if (t->csi_intermediate != 0) return;
    if (final_char == 'n') {
        int mode = tm_csi_raw(t, 0, 0);
        if (mode == 6) {
            int report_row = t->origin_mode ? (t->cursor_y - t->scroll_top + 1) : (t->cursor_y + 1);
            tm_reply(t, "\x1b[?%d;%dR", report_row, t->cursor_x + 1);
        } else if (mode == 5) {
            tm_reply(t, "\x1b[?0n");
        } else if (mode == 996) {
            tm_reply(t, "\x1b[?997;1n");
        }
        return;
    }
    if (final_char != 'h' && final_char != 'l') return;
    bool enable = (final_char == 'h');
    for (int i = 0; i < t->csi_param_count; ++i) {
        int mode = t->csi_params[i];
        switch (mode) {
            case 1:
                t->application_cursor_keys = enable;
                break;
            case 6:
                t->origin_mode = enable;
                t->cursor_x = 0;
                t->cursor_y = enable ? t->scroll_top : 0;
                t->pending_wrap = false;
                break;
            case 7:
                t->auto_wrap = enable;
                if (!enable) t->pending_wrap = false;
                break;
            case 9:
            case 1000:
            case 1002:
            case 1003:
                if (enable) t->mouse_tracking_mode = mode;
                else if (t->mouse_tracking_mode == mode) t->mouse_tracking_mode = 0;
                break;
            case 1006:
            case 1015:
                if (enable) t->mouse_encoding_mode = mode;
                else if (t->mouse_encoding_mode == mode) t->mouse_encoding_mode = 0;
                break;
            case 25:
                if (t->cursor_visible != enable) {
                    t->cursor_visible = enable;
                    tm_mark_cursor_rows_dirty(t);
                }
                break;
            case 47:
                if (enable) tm_enter_alt(t, false, false);
                else tm_exit_alt(t, false);
                break;
            case 1047:
                if (enable) tm_enter_alt(t, false, true);
                else tm_exit_alt(t, false);
                break;
            case 1048:
                if (enable) tm_save_cursor(t);
                else tm_restore_cursor(t);
                break;
            case 1049:
                if (enable) tm_enter_alt(t, true, true);
                else tm_exit_alt(t, true);
                break;
            case 2004:
                t->bracketed_paste = enable;
                break;
            default:
                break;
        }
    }
}

static void tm_execute_secondary_csi(ocriscv_terminal_t *t, char final_char) {
    if (t->csi_intermediate != 0) return;
    if (final_char == 'c' && tm_csi_raw(t, 0, 0) == 0) {
        tm_reply(t, "\x1b[>0;95;0c");
    } else if (final_char == 'q' && tm_csi_raw(t, 0, 0) == 0) {
        tm_reply(t, "\x1bP>|xterm(370)\x1b\\");
    }
}

static void tm_execute_csi(ocriscv_terminal_t *t, char final_char) {
    if (t->csi_prefix == '?') {
        tm_execute_private_csi(t, final_char);
        return;
    }
    if (t->csi_prefix == '>') {
        tm_execute_secondary_csi(t, final_char);
        return;
    }
    if (t->csi_prefix != 0) return;
    if (t->csi_intermediate != 0) {
        if (t->csi_intermediate == '!' && final_char == 'p') {
            tm_soft_reset_locked(t);
        } else if (t->csi_intermediate == '$' && final_char == 'p') {
            int mode = tm_csi_raw(t, 0, 0);
            tm_reply(t, "\x1b[%d;0$y", mode);
        }
        return;
    }
    switch (final_char) {
        case 'A': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            int min_row = (t->cursor_y >= t->scroll_top && t->cursor_y <= t->scroll_bottom) ? t->scroll_top : 0;
            t->cursor_y -= n;
            if (t->cursor_y < min_row) t->cursor_y = min_row;
            break;
        }
        case 'B': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            int max_row = (t->cursor_y >= t->scroll_top && t->cursor_y <= t->scroll_bottom) ? t->scroll_bottom : t->height - 1;
            t->cursor_y += n;
            if (t->cursor_y > max_row) t->cursor_y = max_row;
            break;
        }
        case 'C':
        case 'a': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            t->cursor_x += n;
            if (t->cursor_x > t->width - 1) t->cursor_x = t->width - 1;
            break;
        }
        case 'D': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            t->cursor_x -= n;
            if (t->cursor_x < 0) t->cursor_x = 0;
            break;
        }
        case 'e': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            int max_row = t->origin_mode ? t->scroll_bottom : (t->height - 1);
            t->cursor_y += n;
            if (t->cursor_y > max_row) t->cursor_y = max_row;
            break;
        }
        case 'E': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            t->cursor_x = 0;
            int max_row = (t->cursor_y >= t->scroll_top && t->cursor_y <= t->scroll_bottom) ? t->scroll_bottom : t->height - 1;
            t->cursor_y += n;
            if (t->cursor_y > max_row) t->cursor_y = max_row;
            break;
        }
        case 'F': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            t->cursor_x = 0;
            int min_row = (t->cursor_y >= t->scroll_top && t->cursor_y <= t->scroll_bottom) ? t->scroll_top : 0;
            t->cursor_y -= n;
            if (t->cursor_y < min_row) t->cursor_y = min_row;
            break;
        }
        case 'G':
        case '`': {
            int col = tm_csi_param(t, 0, 1) - 1;
            t->pending_wrap = false;
            t->cursor_x = tm_clamp(col, 0, t->width - 1);
            break;
        }
        case 'I': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            for (int k = 0; k < n && t->cursor_x < t->width - 1; ++k) {
                int nx = ((t->cursor_x / 8) + 1) * 8;
                if (nx > t->width - 1) nx = t->width - 1;
                t->cursor_x = nx;
            }
            break;
        }
        case 'Z': {
            int n = tm_csi_param(t, 0, 1);
            t->pending_wrap = false;
            for (int k = 0; k < n && t->cursor_x > 0; ++k) {
                int prev = ((t->cursor_x - 1) / 8) * 8;
                t->cursor_x = prev > 0 ? prev : 0;
            }
            break;
        }
        case 'b': {
            if (t->last_printed_char != 0) {
                int count = tm_csi_param(t, 0, 1);
                if (count > t->width * t->height) count = t->width * t->height;
                uint32_t ch = t->last_printed_char;
                for (int k = 0; k < count; ++k) tm_put_char(t, ch);
            }
            break;
        }
        case 'd': {
            int row = tm_csi_param(t, 0, 1) - 1;
            t->pending_wrap = false;
            if (t->origin_mode) {
                t->cursor_y = tm_clamp(t->scroll_top + row, t->scroll_top, t->scroll_bottom);
            } else {
                t->cursor_y = tm_clamp(row, 0, t->height - 1);
            }
            break;
        }
        case 'H':
        case 'f': {
            int row = tm_csi_param(t, 0, 1) - 1;
            int col = tm_csi_param(t, 1, 1) - 1;
            t->pending_wrap = false;
            if (t->origin_mode) {
                t->cursor_y = tm_clamp(t->scroll_top + row, t->scroll_top, t->scroll_bottom);
            } else {
                t->cursor_y = tm_clamp(row, 0, t->height - 1);
            }
            t->cursor_x = tm_clamp(col, 0, t->width - 1);
            break;
        }
        case 'J':
            tm_erase_display(t, tm_csi_raw(t, 0, 0));
            break;
        case 'K':
            tm_erase_line(t, tm_csi_raw(t, 0, 0));
            break;
        case 'L':
            t->pending_wrap = false;
            if (t->cursor_y >= t->scroll_top && t->cursor_y <= t->scroll_bottom) {
                t->cursor_x = 0;
                tm_scroll_down(t, t->cursor_y, t->scroll_bottom, tm_csi_param(t, 0, 1));
            }
            break;
        case 'M':
            t->pending_wrap = false;
            if (t->cursor_y >= t->scroll_top && t->cursor_y <= t->scroll_bottom) {
                t->cursor_x = 0;
                tm_scroll_up(t, t->cursor_y, t->scroll_bottom, tm_csi_param(t, 0, 1));
            }
            break;
        case 'P':
            tm_delete_chars(t, tm_csi_param(t, 0, 1));
            break;
        case '@':
            tm_insert_chars(t, tm_csi_param(t, 0, 1));
            break;
        case 'X':
            tm_erase_chars(t, tm_csi_param(t, 0, 1));
            break;
        case 'S':
            tm_scroll_up(t, t->scroll_top, t->scroll_bottom, tm_csi_param(t, 0, 1));
            break;
        case 'T':
            tm_scroll_down(t, t->scroll_top, t->scroll_bottom, tm_csi_param(t, 0, 1));
            break;
        case 'm':
            tm_apply_sgr(t);
            break;
        case 's':
            tm_save_cursor(t);
            break;
        case 'u':
            tm_restore_cursor(t);
            break;
        case 'n': {
            int mode = tm_csi_raw(t, 0, 0);
            if (mode == 6) {
                int report_row = t->origin_mode ? (t->cursor_y - t->scroll_top + 1) : (t->cursor_y + 1);
                tm_reply(t, "\x1b[%d;%dR", report_row, t->cursor_x + 1);
            } else if (mode == 5) {
                tm_reply(t, "\x1b[0n");
            }
            break;
        }
        case 't': {
            int op = tm_csi_raw(t, 0, 0);
            if (op == 8 && t->allow_guest_resize) {
                int req_rows = tm_csi_raw(t, 1, 0);
                int req_cols = tm_csi_raw(t, 2, 0);
                if (req_rows >= 16 && req_cols >= 40) {
                    if (t->physical_width <= 0 || t->physical_height <= 0) {
                        t->physical_width = t->width;
                        t->physical_height = t->height;
                    }
                    t->guest_window_resized = true;
                    tm_resize_locked(t, req_cols, req_rows);
                }
            } else if (op == 14) {
                tm_reply(t, "\x1b[4;%d;%dt", t->height * 16, t->width * 8);
            } else if (op == 16) {
                tm_reply(t, "\x1b[6;16;8t");
            } else if (op == 18) {
                tm_reply(t, "\x1b[8;%d;%dt", t->height, t->width);
            } else if (op == 19) {
                tm_reply(t, "\x1b[9;%d;%dt", t->height, t->width);
            }
            break;
        }
        case 'c':
            if (tm_csi_raw(t, 0, 0) == 0) tm_reply(t, "\x1b[?62;22c");
            break;
        case 'r': {
            int top = tm_csi_param(t, 0, 1) - 1;
            int bottom = tm_csi_param(t, 1, t->height) - 1;
            top = tm_clamp(top, 0, t->height - 1);
            bottom = tm_clamp(bottom, 0, t->height - 1);
            if (top < bottom) {
                t->scroll_top = top;
                t->scroll_bottom = bottom;
            } else {
                t->scroll_top = 0;
                t->scroll_bottom = t->height - 1;
            }
            t->cursor_x = 0;
            t->cursor_y = t->origin_mode ? t->scroll_top : 0;
            t->pending_wrap = false;
            break;
        }
        default:
            break;
    }
}

static void tm_push_csi_subparam_delimiter(ocriscv_terminal_t *t) {
    if (t->csi_param_count < TM_MAX_PARAMS) {
        if (!t->csi_in_sub_param) {
            t->csi_params[t->csi_param_count] = t->csi_has_current_param ? t->csi_current_param : 0;
            t->csi_sub_param_counts[t->csi_param_count] = 0;
            t->csi_in_sub_param = true;
        } else {
            int sub_count = t->csi_sub_param_counts[t->csi_param_count];
            if (sub_count < TM_MAX_SUBPARAMS) {
                t->csi_sub_params[t->csi_param_count][sub_count] =
                    t->csi_has_current_param ? t->csi_current_param : 0;
                t->csi_sub_param_counts[t->csi_param_count] = sub_count + 1;
            }
        }
    }
    t->csi_current_param = 0;
    t->csi_has_current_param = false;
}

static void tm_push_csi_param(ocriscv_terminal_t *t) {
    if (t->csi_param_count < TM_MAX_PARAMS) {
        if (t->csi_in_sub_param) {
            int sub_count = t->csi_sub_param_counts[t->csi_param_count];
            if (sub_count < TM_MAX_SUBPARAMS) {
                t->csi_sub_params[t->csi_param_count][sub_count] =
                    t->csi_has_current_param ? t->csi_current_param : 0;
                t->csi_sub_param_counts[t->csi_param_count] = sub_count + 1;
            }
            t->csi_param_count++;
        } else {
            t->csi_sub_param_counts[t->csi_param_count] = 0;
            t->csi_params[t->csi_param_count++] = t->csi_has_current_param ? t->csi_current_param : 0;
        }
    }
    t->csi_in_sub_param = false;
    t->csi_current_param = 0;
    t->csi_has_current_param = false;
}

static void tm_process_ascii_normal(ocriscv_terminal_t *t, uint8_t b) {
    switch (b) {
        case 0x00:
            break;
        case 0x07:
            t->bell_pending = true;
            break;
        case 0x08:
            t->pending_wrap = false;
            if (t->cursor_x > 0) t->cursor_x--;
            break;
        case 0x09: {
            t->pending_wrap = false;
            int next = ((t->cursor_x / 8) + 1) * 8;
            if (next > t->width - 1) next = t->width - 1;
            t->cursor_x = next;
            break;
        }
        case 0x0A:
        case 0x0B:
        case 0x0C:
            tm_line_feed(t);
            break;
        case 0x0D:
            t->pending_wrap = false;
            t->cursor_x = 0;
            break;
        case 0x0E:
            t->shift_out = true;
            break;
        case 0x0F:
            t->shift_out = false;
            break;
        case 0x1B:
            t->parser_state = TM_STATE_ESC;
            break;
        case 0x7F:
            break;
        default:
            if (b >= 0x20) {
                bool use_dec = t->shift_out ? t->g1_line_drawing : t->g0_line_drawing;
                uint32_t ch = (uint32_t)b;
                if (use_dec && b >= 0x5F && b <= 0x7E) ch = tm_dec_graphics[b - 0x5F];
                tm_put_char(t, ch);
            }
            break;
    }
}

static void tm_execute_osc(ocriscv_terminal_t *t) {
    if (t->osc_len == 0) return;
    t->osc_buf[t->osc_len] = '\0';
    if (t->osc_len == 4 && strncmp(t->osc_buf, "10;?", 4) == 0) {
        tm_reply(t, "\x1b]10;rgb:ffff/ffff/ffff\x1b\\");
    } else if (t->osc_len == 4 && strncmp(t->osc_buf, "11;?", 4) == 0) {
        tm_reply(t, "\x1b]11;rgb:0000/0000/0000\x1b\\");
    } else if (t->osc_len >= 2 &&
               (t->osc_buf[0] == '0' || t->osc_buf[0] == '1' || t->osc_buf[0] == '2') &&
               t->osc_buf[1] == ';') {
        int len = t->osc_len - 2;
        if (len > TM_MAX_TITLE) len = TM_MAX_TITLE;
        memcpy(t->title, t->osc_buf + 2, (size_t)len);
        t->title[len] = '\0';
    }
    t->osc_len = 0;
}

static void tm_execute_dcs(ocriscv_terminal_t *t) {
    if (t->dcs_len == 0) return;
    t->dcs_buf[t->dcs_len] = '\0';
    if (t->dcs_len >= 2 && t->dcs_buf[0] == '+' && t->dcs_buf[1] == 'q') {
        tm_reply(t, "\x1bP0+r\x1b\\");
    }
    t->dcs_len = 0;
}

static void tm_process_osc_byte(ocriscv_terminal_t *t, uint8_t b) {
    if (b == 0x07) {
        tm_execute_osc(t);
        t->parser_state = TM_STATE_NORMAL;
    } else if (b == 0x1B) {
        t->parser_state = TM_STATE_OSC_ESC;
    } else if (b == 0x18 || b == 0x1A) {
        t->osc_len = 0;
        t->parser_state = TM_STATE_NORMAL;
    } else if (t->osc_len < TM_MAX_STRING) {
        t->osc_buf[t->osc_len++] = (char)b;
    }
}

static void tm_process_dcs_byte(ocriscv_terminal_t *t, uint8_t b) {
    if (b == 0x1B) {
        t->parser_state = TM_STATE_DCS_ESC;
    } else if (b == 0x18 || b == 0x1A) {
        t->dcs_len = 0;
        t->parser_state = TM_STATE_NORMAL;
    } else if (t->dcs_len < TM_MAX_STRING) {
        t->dcs_buf[t->dcs_len++] = (char)b;
    }
}

static void tm_process_csi_byte(ocriscv_terminal_t *t, uint8_t b) {
    if (b < 0x20) {
        if (b == 0x1B) {
            t->parser_state = TM_STATE_ESC;
        } else if (b == 0x18 || b == 0x1A) {
            t->parser_state = TM_STATE_NORMAL;
        } else {
            tm_process_ascii_normal(t, b);
        }
        return;
    }
    if (b == 0x7F) return;

    if (b >= '0' && b <= '9') {
        if (t->csi_intermediate != 0) {
            t->csi_invalid = true;
            return;
        }
        t->csi_has_current_param = true;
        if (t->csi_current_param < 10000) {
            t->csi_current_param = t->csi_current_param * 10 + (b - '0');
        }
        return;
    }
    if (b == ':') {
        if (t->csi_intermediate != 0) {
            t->csi_invalid = true;
            return;
        }
        tm_push_csi_subparam_delimiter(t);
        return;
    }
    if (b == ';') {
        if (t->csi_intermediate != 0) {
            t->csi_invalid = true;
            return;
        }
        tm_push_csi_param(t);
        return;
    }
    if (b >= 0x3C && b <= 0x3F) {
        if (t->csi_param_count == 0 && !t->csi_has_current_param && !t->csi_in_sub_param &&
            t->csi_prefix == 0 && t->csi_intermediate == 0) {
            t->csi_prefix = b;
        } else {
            t->csi_invalid = true;
        }
        return;
    }
    if (b >= 0x20 && b <= 0x2F) {
        if (t->csi_intermediate == 0) {
            t->csi_intermediate = b;
        } else {
            t->csi_invalid = true;
        }
        return;
    }
    if (b >= 0x40 && b <= 0x7E) {
        if (!t->csi_invalid) {
            if (t->csi_has_current_param || t->csi_param_count > 0 || t->csi_in_sub_param) {
                tm_push_csi_param(t);
            }
            tm_execute_csi(t, (char)b);
        }
        t->parser_state = TM_STATE_NORMAL;
        return;
    }
    t->parser_state = TM_STATE_NORMAL;
}

static void tm_apply_charset_designator(ocriscv_terminal_t *t, uint8_t b) {
    bool is_dec_special = (b == '0');
    if (t->charset_target == 0) t->g0_line_drawing = is_dec_special;
    else if (t->charset_target == 1) t->g1_line_drawing = is_dec_special;
}

static void tm_process_esc_byte(ocriscv_terminal_t *t, uint8_t b) {
    switch (b) {
        case '[':
            t->parser_state = TM_STATE_CSI;
            t->csi_param_count = 0;
            t->csi_current_param = 0;
            t->csi_has_current_param = false;
            t->csi_in_sub_param = false;
            t->csi_prefix = 0;
            t->csi_intermediate = 0;
            t->csi_invalid = false;
            break;
        case ']':
            t->osc_len = 0;
            t->parser_state = TM_STATE_OSC;
            break;
        case 'P':
            t->dcs_len = 0;
            t->parser_state = TM_STATE_DCS;
            break;
        case '_':
        case '^':
        case 'X':
            t->parser_state = TM_STATE_ST_STRING;
            break;
        case '(':
            t->charset_target = 0;
            t->parser_state = TM_STATE_CHARSET;
            break;
        case ')':
            t->charset_target = 1;
            t->parser_state = TM_STATE_CHARSET;
            break;
        case '*':
            t->charset_target = 2;
            t->parser_state = TM_STATE_CHARSET;
            break;
        case '+':
            t->charset_target = 3;
            t->parser_state = TM_STATE_CHARSET;
            break;
        case '#':
        case ' ':
            t->parser_state = TM_STATE_ESC_SKIP_ONE;
            break;
        case '7':
            tm_save_cursor(t);
            t->parser_state = TM_STATE_NORMAL;
            break;
        case '8':
            tm_restore_cursor(t);
            t->parser_state = TM_STATE_NORMAL;
            break;
        case 'D':
            tm_line_feed(t);
            t->parser_state = TM_STATE_NORMAL;
            break;
        case 'E':
            t->pending_wrap = false;
            t->cursor_x = 0;
            tm_line_feed(t);
            t->parser_state = TM_STATE_NORMAL;
            break;
        case 'M':
            tm_reverse_index(t);
            t->parser_state = TM_STATE_NORMAL;
            break;
        case 'c':
            tm_reset_locked(t);
            break;
        default:
            t->parser_state = TM_STATE_NORMAL;
            break;
    }
}

static void tm_process_byte(ocriscv_terminal_t *t, uint8_t b) {
    if (t->parser_state == TM_STATE_NORMAL) {
        if (t->utf8_remaining > 0) {
            if ((b & 0xC0) == 0x80) {
                t->utf8_codepoint = (t->utf8_codepoint << 6) | (b & 0x3F);
                t->utf8_remaining--;
                if (t->utf8_remaining == 0) tm_put_code_point(t, t->utf8_codepoint);
                return;
            }
            t->utf8_remaining = 0;
            tm_put_char(t, 0xFFFD);
        }
        if (b < 0x80) {
            tm_process_ascii_normal(t, b);
        } else if ((b & 0xE0) == 0xC0) {
            t->utf8_codepoint = b & 0x1F;
            t->utf8_remaining = 1;
        } else if ((b & 0xF0) == 0xE0) {
            t->utf8_codepoint = b & 0x0F;
            t->utf8_remaining = 2;
        } else if ((b & 0xF8) == 0xF0) {
            t->utf8_codepoint = b & 0x07;
            t->utf8_remaining = 3;
        } else {
            tm_put_char(t, 0xFFFD);
        }
        return;
    }

    switch (t->parser_state) {
        case TM_STATE_ESC:
            tm_process_esc_byte(t, b);
            break;
        case TM_STATE_CSI:
            tm_process_csi_byte(t, b);
            break;
        case TM_STATE_OSC:
            tm_process_osc_byte(t, b);
            break;
        case TM_STATE_OSC_ESC:
            if (b == '\\') {
                tm_execute_osc(t);
                t->parser_state = TM_STATE_NORMAL;
            } else if (b == 0x1B) {
                /* stay */
            } else {
                t->parser_state = TM_STATE_OSC;
            }
            break;
        case TM_STATE_DCS:
            tm_process_dcs_byte(t, b);
            break;
        case TM_STATE_DCS_ESC:
            if (b == '\\') {
                tm_execute_dcs(t);
                t->parser_state = TM_STATE_NORMAL;
            } else if (b == 0x1B) {
                /* stay */
            } else {
                t->parser_state = TM_STATE_DCS;
            }
            break;
        case TM_STATE_ST_STRING:
            if (b == 0x1B) t->parser_state = TM_STATE_ST_STRING_ESC;
            else if (b == 0x18 || b == 0x1A) t->parser_state = TM_STATE_NORMAL;
            break;
        case TM_STATE_ST_STRING_ESC:
            if (b == '\\') t->parser_state = TM_STATE_NORMAL;
            else if (b != 0x1B) t->parser_state = TM_STATE_ST_STRING;
            break;
        case TM_STATE_CHARSET:
            tm_apply_charset_designator(t, b);
            t->parser_state = TM_STATE_NORMAL;
            break;
        case TM_STATE_ESC_SKIP_ONE:
            t->parser_state = TM_STATE_NORMAL;
            break;
        default:
            t->parser_state = TM_STATE_NORMAL;
            break;
    }
}

ocriscv_terminal_t *ocriscv_terminal_create(int width, int height) {
    if (width < 1 || width > TM_MAX_W || height < 1 || height > TM_MAX_H) return NULL;
    ocriscv_terminal_t *t = (ocriscv_terminal_t *)calloc(1, sizeof(*t));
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

void ocriscv_terminal_destroy(ocriscv_terminal_t *t) {
    if (!t) return;
    free(t->saved_main);
    free(t->cells);
    free(t);
}

void ocriscv_terminal_reset(ocriscv_terminal_t *t) {
    if (t) tm_reset_locked(t);
}

void ocriscv_terminal_feed(ocriscv_terminal_t *t, const uint8_t *data, size_t len) {
    if (!t || !data) return;
    for (size_t i = 0; i < len; ++i) tm_process_byte(t, data[i]);
}

void ocriscv_terminal_set_reply_callback(ocriscv_terminal_t *t, ocriscv_term_reply_fn fn, void *user) {
    if (!t) return;
    t->reply_fn = fn;
    t->reply_user = user;
}

void ocriscv_terminal_set_allow_guest_resize(ocriscv_terminal_t *t, bool allow) {
    if (!t) return;
    t->allow_guest_resize = allow;
    if (allow && (t->physical_width <= 0 || t->physical_height <= 0)) {
        t->physical_width = t->width;
        t->physical_height = t->height;
    }
    if (!allow) t->guest_window_resized = false;
}

void ocriscv_terminal_restore_physical_size(ocriscv_terminal_t *t) {
    if (!t) return;
    t->allow_guest_resize = false;
    t->guest_window_resized = false;
    int target_w = t->physical_width > 0 ? t->physical_width : 80;
    int target_h = t->physical_height > 0 ? t->physical_height : 25;
    tm_resize_locked(t, target_w, target_h);
}

void ocriscv_terminal_resize(ocriscv_terminal_t *t, int new_width, int new_height) {
    if (!t) return;
    int clamped_w = tm_clamp(new_width, 1, TM_MAX_W);
    int clamped_h = tm_clamp(new_height, 1, TM_MAX_H);
    t->physical_width = clamped_w;
    t->physical_height = clamped_h;
    if (t->guest_window_resized) return;
    tm_resize_locked(t, clamped_w, clamped_h);
}

void ocriscv_terminal_mark_all_dirty(ocriscv_terminal_t *t) {
    if (!t) return;
    t->pending_full_scroll_up = 0;
    t->scroll_epoch++;
    tm_fill_dirty_all(t);
}

int ocriscv_terminal_width(const ocriscv_terminal_t *t) { return t ? t->width : 0; }
int ocriscv_terminal_height(const ocriscv_terminal_t *t) { return t ? t->height : 0; }
int ocriscv_terminal_cursor_x(const ocriscv_terminal_t *t) { return t ? t->cursor_x : 0; }
int ocriscv_terminal_cursor_y(const ocriscv_terminal_t *t) { return t ? t->cursor_y : 0; }
bool ocriscv_terminal_cursor_visible(const ocriscv_terminal_t *t) { return t && t->cursor_visible; }
bool ocriscv_terminal_consume_bell(ocriscv_terminal_t *t) {
    if (!t) return false;
    bool b = t->bell_pending;
    t->bell_pending = false;
    return b;
}
bool ocriscv_terminal_is_alt_screen(const ocriscv_terminal_t *t) { return t && t->using_alt; }
bool ocriscv_terminal_application_cursor_keys(const ocriscv_terminal_t *t) { return t && t->application_cursor_keys; }
bool ocriscv_terminal_bracketed_paste(const ocriscv_terminal_t *t) { return t && t->bracketed_paste; }
int ocriscv_terminal_mouse_mode(const ocriscv_terminal_t *t) { return t ? t->mouse_tracking_mode : 0; }
int ocriscv_terminal_mouse_encoding(const ocriscv_terminal_t *t) { return t ? t->mouse_encoding_mode : 0; }
const char *ocriscv_terminal_title(const ocriscv_terminal_t *t) { return t ? t->title : ""; }

bool ocriscv_terminal_cell(const ocriscv_terminal_t *t, int x, int y, ocriscv_term_cell_t *out) {
    if (!t || !out || x < 0 || y < 0 || x >= t->width || y >= t->height) return false;
    const tm_cell_t *c = &t->cells[(size_t)y * (size_t)t->width + (size_t)x];
    out->codepoint = c->ch;
    out->fg = c->fg;
    out->bg = c->bg;
    out->attrs = c->attr;
    return true;
}

void ocriscv_terminal_get_state(const ocriscv_terminal_t *t, ocriscv_terminal_state_t *out) {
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

void ocriscv_terminal_sync_render_state(ocriscv_terminal_t *t, uint64_t dirty_lo, uint64_t dirty_hi,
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

bool ocriscv_terminal_export_grid(const ocriscv_terminal_t *t, uint32_t *chars, uint32_t *fg, uint32_t *bg) {
    if (!t || !chars || !fg || !bg) return false;
    size_t n = (size_t)t->width * (size_t)t->height;
    for (size_t i = 0; i < n; ++i) {
        chars[i] = t->cells[i].ch;
        fg[i] = t->cells[i].fg;
        bg[i] = t->cells[i].bg;
    }
    return true;
}

bool ocriscv_terminal_export_saved_main(const ocriscv_terminal_t *t, uint32_t *chars, uint32_t *fg,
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

bool ocriscv_terminal_import_state(ocriscv_terminal_t *t, const ocriscv_terminal_state_t *st,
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

static int tm_encode_key_event_impl(const ocriscv_terminal_t *t, int char_code, int key_code,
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

int ocriscv_terminal_encode_key_event(const ocriscv_terminal_t *t, int char_code, int key_code,
                                      uint8_t *out, size_t cap) {
    return tm_encode_key_event_impl(t, char_code, key_code, out, cap);
}

int ocriscv_terminal_encode_key(const ocriscv_terminal_t *t, uint32_t codepoint, int special, int mods,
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

int ocriscv_terminal_encode_mouse_action(const ocriscv_terminal_t *t, int action, int mc_button,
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

int ocriscv_terminal_encode_mouse(const ocriscv_terminal_t *t, int button, int x, int y, bool press,
                                  bool release, int mods, uint8_t *out, size_t cap) {
    if (!t || !out) return 0;
    if (t->mouse_tracking_mode == 0) return 0;
    int action = release ? 2 : (press ? 1 : 3);
    int n = ocriscv_terminal_encode_mouse_action(t, action, button, x + 1, y + 1, 0, mods, out, cap);
    return n < 0 ? 0 : n;
}

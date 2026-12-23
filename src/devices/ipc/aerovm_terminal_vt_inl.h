/* ANSI/VT100/xterm CSI/OSC/DCS escape state machine, SGR truecolor & screen grid ops. */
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

static tm_cell_t *tm_row(aerovm_terminal_t *t, int y) {
    return t->cells + (size_t)y * (size_t)t->width;
}

static __attribute__((unused)) bool tm_row_dirty(const aerovm_terminal_t *t, int y) {
    if (y < 0 || y >= t->height) return false;
    return ((t->dirty_rows[y >> 6] >> (y & 63)) & 1ULL) != 0;
}

static void tm_set_row_dirty(aerovm_terminal_t *t, int y, bool dirty) {
    if (y < 0 || y >= t->height) return;
    uint64_t mask = 1ULL << (y & 63);
    if (dirty) t->dirty_rows[y >> 6] |= mask;
    else t->dirty_rows[y >> 6] &= ~mask;
}

static void tm_clear_dirty(aerovm_terminal_t *t) {
    t->dirty_rows[0] = 0;
    t->dirty_rows[1] = 0;
}

static void tm_fill_dirty_all(aerovm_terminal_t *t) {
    tm_clear_dirty(t);
    for (int y = 0; y < t->height; ++y) tm_set_row_dirty(t, y, true);
}

static void tm_mark_cursor_rows_dirty(aerovm_terminal_t *t) {
    if (t->prev_rendered_cursor_y >= 0 && t->prev_rendered_cursor_y < t->height) {
        tm_set_row_dirty(t, t->prev_rendered_cursor_y, true);
    }
    if (t->cursor_y >= 0 && t->cursor_y < t->height) {
        tm_set_row_dirty(t, t->cursor_y, true);
    }
}

static uint32_t tm_effective_fg(const aerovm_terminal_t *t) {
    return t->reverse ? t->current_bg : t->current_fg;
}

static uint32_t tm_effective_bg(const aerovm_terminal_t *t) {
    return t->reverse ? t->current_fg : t->current_bg;
}

static void tm_reply(aerovm_terminal_t *t, const char *fmt, ...) {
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

static void tm_reset_parser(aerovm_terminal_t *t) {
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

static void tm_reset_attributes(aerovm_terminal_t *t) {
    t->current_fg = TM_DEFAULT_FG;
    t->current_bg = TM_DEFAULT_BG;
    t->current_fg_palette_idx = -1;
    t->bold = false;
    t->reverse = false;
}

static void tm_save_cursor(aerovm_terminal_t *t) {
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

static void tm_restore_cursor(aerovm_terminal_t *t) {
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

static void tm_clear_row(aerovm_terminal_t *t, int y, uint32_t fg, uint32_t bg) {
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

static void tm_clear_row_range(aerovm_terminal_t *t, int y, int start_x, int end_x, uint32_t fg, uint32_t bg) {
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

static void tm_reset_locked(aerovm_terminal_t *t) {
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

static void tm_soft_reset_locked(aerovm_terminal_t *t) {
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

static void tm_line_feed(aerovm_terminal_t *t);
static void tm_scroll_up(aerovm_terminal_t *t, int top, int bottom, int lines);
static void tm_scroll_down(aerovm_terminal_t *t, int top, int bottom, int lines);

static void tm_put_char(aerovm_terminal_t *t, uint32_t ch) {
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

static void tm_put_code_point(aerovm_terminal_t *t, int cp) {
    if (cp < 0x20 || cp == 0x7F) return;
    if (cp <= 0xFFFF) tm_put_char(t, (uint32_t)cp);
    else tm_put_char(t, '?');
}

static void tm_line_feed(aerovm_terminal_t *t) {
    t->pending_wrap = false;
    if (t->cursor_y == t->scroll_bottom) {
        tm_scroll_up(t, t->scroll_top, t->scroll_bottom, 1);
    } else if (t->cursor_y < t->height - 1) {
        t->cursor_y++;
    }
}

static void tm_reverse_index(aerovm_terminal_t *t) {
    t->pending_wrap = false;
    if (t->cursor_y == t->scroll_top) {
        tm_scroll_down(t, t->scroll_top, t->scroll_bottom, 1);
    } else if (t->cursor_y > 0) {
        t->cursor_y--;
    }
}

static void tm_scroll_up(aerovm_terminal_t *t, int top, int bottom, int lines) {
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

static void tm_scroll_down(aerovm_terminal_t *t, int top, int bottom, int lines) {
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

static void tm_enter_alt(aerovm_terminal_t *t, bool save_cur, bool clear_alt) {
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

static void tm_exit_alt(aerovm_terminal_t *t, bool restore_cur) {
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

static void tm_resize_locked(aerovm_terminal_t *t, int new_w, int new_h) {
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

static int tm_csi_param(const aerovm_terminal_t *t, int index, int default_val) {
    if (index >= t->csi_param_count) return default_val;
    int v = t->csi_params[index];
    return v == 0 ? default_val : v;
}

static int tm_csi_raw(const aerovm_terminal_t *t, int index, int default_val) {
    if (index >= t->csi_param_count) return default_val;
    return t->csi_params[index];
}

static void tm_apply_extended_rgb(aerovm_terminal_t *t, uint32_t rgb, bool foreground) {
    if (foreground) {
        t->current_fg_palette_idx = -1;
        t->current_fg = rgb;
    } else {
        t->current_bg = rgb;
    }
}

static int tm_parse_extended_color(aerovm_terminal_t *t, int index, bool foreground) {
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

static void tm_apply_sgr(aerovm_terminal_t *t) {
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

static void tm_erase_display(aerovm_terminal_t *t, int mode) {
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

static void tm_erase_line(aerovm_terminal_t *t, int mode) {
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

static void tm_delete_chars(aerovm_terminal_t *t, int count) {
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

static void tm_insert_chars(aerovm_terminal_t *t, int count) {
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

static void tm_erase_chars(aerovm_terminal_t *t, int count) {
    t->pending_wrap = false;
    int end = t->cursor_x + count;
    if (end > t->width) end = t->width;
    tm_clear_row_range(t, t->cursor_y, t->cursor_x, end, tm_effective_fg(t), tm_effective_bg(t));
}

static void tm_execute_private_csi(aerovm_terminal_t *t, char final_char) {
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

static void tm_execute_secondary_csi(aerovm_terminal_t *t, char final_char) {
    if (t->csi_intermediate != 0) return;
    if (final_char == 'c' && tm_csi_raw(t, 0, 0) == 0) {
        tm_reply(t, "\x1b[>0;95;0c");
    } else if (final_char == 'q' && tm_csi_raw(t, 0, 0) == 0) {
        tm_reply(t, "\x1bP>|xterm(370)\x1b\\");
    }
}

static void tm_execute_csi(aerovm_terminal_t *t, char final_char) {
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

static void tm_push_csi_subparam_delimiter(aerovm_terminal_t *t) {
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

static void tm_push_csi_param(aerovm_terminal_t *t) {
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

static void tm_process_ascii_normal(aerovm_terminal_t *t, uint8_t b) {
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

static void tm_execute_osc(aerovm_terminal_t *t) {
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

static void tm_execute_dcs(aerovm_terminal_t *t) {
    if (t->dcs_len == 0) return;
    t->dcs_buf[t->dcs_len] = '\0';
    if (t->dcs_len >= 2 && t->dcs_buf[0] == '+' && t->dcs_buf[1] == 'q') {
        tm_reply(t, "\x1bP0+r\x1b\\");
    }
    t->dcs_len = 0;
}

static void tm_process_osc_byte(aerovm_terminal_t *t, uint8_t b) {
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

static void tm_process_dcs_byte(aerovm_terminal_t *t, uint8_t b) {
    if (b == 0x1B) {
        t->parser_state = TM_STATE_DCS_ESC;
    } else if (b == 0x18 || b == 0x1A) {
        t->dcs_len = 0;
        t->parser_state = TM_STATE_NORMAL;
    } else if (t->dcs_len < TM_MAX_STRING) {
        t->dcs_buf[t->dcs_len++] = (char)b;
    }
}

static void tm_process_csi_byte(aerovm_terminal_t *t, uint8_t b) {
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

static void tm_apply_charset_designator(aerovm_terminal_t *t, uint8_t b) {
    bool is_dec_special = (b == '0');
    if (t->charset_target == 0) t->g0_line_drawing = is_dec_special;
    else if (t->charset_target == 1) t->g1_line_drawing = is_dec_special;
}

static void tm_process_esc_byte(aerovm_terminal_t *t, uint8_t b) {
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

static void tm_process_byte(aerovm_terminal_t *t, uint8_t b) {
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


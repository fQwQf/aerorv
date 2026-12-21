/* Pure-C AEVMSNP1 codecs for standard platform devices (PLIC/UART/CLINT/RTC/Bochs/FB). */
#include "aerovm_platform_internal.h"
#include "aerovm_snap_codec.h"
#include <stdlib.h>
#include <string.h>

static bool snapdev_plic_save(void *u, uint8_t **out, size_t *len) {
    aerovm_plic_t *p = (aerovm_plic_t *)u;
    int nctx = aerovm_plic_num_contexts(p);
    unsigned slots = (nctx > 16) ? 128U : 16U;
    uint32_t pri[64], th[128];
    uint64_t en[128], lev = 0ULL, pend = 0ULL, clm = 0ULL;
    aerovm_plic_export_contexts(p, pri, en, th, slots, &lev, &pend, &clm);
    snapw_t w; memset(&w, 0, sizeof(w));
    snapw_u32(&w, (slots == 16U) ? 0x504C4931U : 0x504C4932U);
    for (unsigned i = 0; i < 64; ++i) snapw_u32(&w, pri[i]);
    for (unsigned i = 0; i < slots; ++i) snapw_u64(&w, en[i]);
    for (unsigned i = 0; i < slots; ++i) snapw_u32(&w, th[i]);
    snapw_u64(&w, lev); snapw_u64(&w, pend); snapw_u64(&w, clm);
    return snapw_finish(&w, out, len);
}
static bool snapdev_plic_load(void *u, const uint8_t *data, size_t len) {
    snapr_t r; snapr_init(&r, data, len);
    uint32_t magic = snapr_u32(&r);
    if (magic != 0x504C4931U && magic != 0x504C4932U) return false;
    unsigned slots = (magic == 0x504C4932U) ? 128U : 16U;
    uint32_t pri[64], th[128]; uint64_t en[128];
    for (unsigned i = 0; i < 64; ++i) pri[i] = snapr_u32(&r);
    for (unsigned i = 0; i < slots; ++i) en[i] = snapr_u64(&r);
    for (unsigned i = 0; i < slots; ++i) th[i] = snapr_u32(&r);
    uint64_t lev = snapr_u64(&r), pend = snapr_u64(&r), clm = snapr_u64(&r);
    if (r.fail) return false;
    aerovm_plic_import_contexts((aerovm_plic_t *)u, pri, en, th, slots, lev, pend, clm);
    return true;
}
static bool snapdev_uart_save(void *u, uint8_t **out, size_t *len) {
    aerovm_uart_state_t st; memset(&st, 0, sizeof(st));
    if (!aerovm_uart_export_state((aerovm_uart_t *)u, &st)) return false;
    snapw_t w; memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x55415231U);
    snapw_u32(&w, (uint32_t)st.ier); snapw_u32(&w, (uint32_t)st.lcr);
    snapw_u32(&w, (uint32_t)st.mcr); snapw_u32(&w, (uint32_t)st.scr);
    snapw_u32(&w, (uint32_t)st.dll); snapw_u32(&w, (uint32_t)st.dlm);
    snapw_u8(&w, st.fifo_enabled ? 1U : 0U); snapw_u8(&w, st.tx_irq_pending ? 1U : 0U);
    snapw_u32(&w, (uint32_t)st.rx_len); if (st.rx_len) snapw_put(&w, st.rx_data, st.rx_len);
    snapw_u32(&w, (uint32_t)st.tx_len); if (st.tx_len) snapw_put(&w, st.tx_data, st.tx_len);
    aerovm_uart_state_free(&st);
    return snapw_finish(&w, out, len);
}
static bool snapdev_uart_load(void *u, const uint8_t *data, size_t len) {
    snapr_t r; snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x55415231U) return false;
    aerovm_uart_state_t st; memset(&st, 0, sizeof(st));
    st.ier = (int)(int32_t)snapr_u32(&r); st.lcr = (int)(int32_t)snapr_u32(&r);
    st.mcr = (int)(int32_t)snapr_u32(&r); st.scr = (int)(int32_t)snapr_u32(&r);
    st.dll = (int)(int32_t)snapr_u32(&r); st.dlm = (int)(int32_t)snapr_u32(&r);
    st.fifo_enabled = snapr_u8(&r) != 0U; st.tx_irq_pending = snapr_u8(&r) != 0U;
    st.rx_len = snapr_u32(&r);
    if (r.fail || st.rx_len > (1U << 20) || st.rx_len > len - r.pos) return false;
    if (st.rx_len) {
        st.rx_data = (uint8_t *)malloc(st.rx_len);
        if (!st.rx_data || !snapr_get(&r, st.rx_data, st.rx_len)) {
            free(st.rx_data); return false;
        }
    }
    st.tx_len = snapr_u32(&r);
    if (r.fail || st.tx_len > (1U << 20) || st.tx_len > len - r.pos) {
        free(st.rx_data); return false;
    }
    if (st.tx_len) {
        st.tx_data = (uint8_t *)malloc(st.tx_len);
        if (!st.tx_data || !snapr_get(&r, st.tx_data, st.tx_len)) {
            free(st.rx_data); free(st.tx_data); return false;
        }
    }
    bool ok = !r.fail && aerovm_uart_import_state((aerovm_uart_t *)u, &st);
    free(st.rx_data); free(st.tx_data);
    return ok;
}
static bool snapdev_rtc_save(void *u, uint8_t **out, size_t *len) {
    aerovm_rtc_state_t st; memset(&st, 0, sizeof(st));
    aerovm_rtc_get_state((aerovm_rtc_t *)u, &st);
    snapw_t w; memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x52544331U);
    snapw_u64(&w, st.time_offset_ns); snapw_u64(&w, st.alarm_next_ns);
    snapw_u32(&w, st.latched_high);
    snapw_u8(&w, st.alarm_running ? 1U : 0U); snapw_u8(&w, st.irq_enabled ? 1U : 0U);
    snapw_u8(&w, st.irq_pending ? 1U : 0U);
    return snapw_finish(&w, out, len);
}
static bool snapdev_rtc_load(void *u, const uint8_t *data, size_t len) {
    snapr_t r; snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x52544331U) return false;
    aerovm_rtc_state_t st; memset(&st, 0, sizeof(st));
    st.time_offset_ns = snapr_u64(&r); st.alarm_next_ns = snapr_u64(&r);
    st.latched_high = snapr_u32(&r);
    st.alarm_running = snapr_u8(&r) != 0U; st.irq_enabled = snapr_u8(&r) != 0U;
    st.irq_pending = snapr_u8(&r) != 0U;
    if (r.fail) return false;
    aerovm_rtc_set_state((aerovm_rtc_t *)u, &st);
    return true;
}
static bool snapdev_clint_save(void *u, uint8_t **out, size_t *len) {
    aerovm_clint_state_t st; memset(&st, 0, sizeof(st));
    aerovm_clint_dev_export_state((aerovm_clint_dev_t *)u, &st);
    snapw_t w; memset(&w, 0, sizeof(w));
    unsigned slots = (st.num_harts > 16U) ? 64U : ((st.num_harts > 8U) ? 16U : 8U);
    snapw_u32(&w, (slots == 64U) ? 0x434C4E33U : ((slots == 16U) ? 0x434C4E32U : 0x434C4E31U));
    snapw_u64(&w, st.mtime); snapw_u32(&w, st.num_harts);
    for (unsigned i = 0; i < slots; ++i) {
        snapw_u64(&w, st.mtimecmp[i]); snapw_u64(&w, st.stimecmp[i]);
        snapw_u8(&w, st.sbi_timer_armed[i]); snapw_u8(&w, st.msip[i]); snapw_u8(&w, st.sbi_ipi[i]);
    }
    return snapw_finish(&w, out, len);
}
static bool snapdev_clint_load(void *u, const uint8_t *data, size_t len) {
    snapr_t r; snapr_init(&r, data, len);
    uint32_t magic = snapr_u32(&r);
    if (magic != 0x434C4E31U && magic != 0x434C4E32U && magic != 0x434C4E33U) return false;
    unsigned slots = (magic == 0x434C4E33U) ? 64U : ((magic == 0x434C4E32U) ? 16U : 8U);
    aerovm_clint_state_t st; memset(&st, 0, sizeof(st));
    st.mtime = snapr_u64(&r); st.num_harts = snapr_u32(&r);
    for (unsigned i = 0; i < slots; ++i) {
        st.mtimecmp[i] = snapr_u64(&r); st.stimecmp[i] = snapr_u64(&r);
        st.sbi_timer_armed[i] = snapr_u8(&r); st.msip[i] = snapr_u8(&r); st.sbi_ipi[i] = snapr_u8(&r);
    }
    if (r.fail) return false;
    return aerovm_clint_dev_import_state((aerovm_clint_dev_t *)u, &st);
}
#if !defined(AEROVM_MINIMAL)
static bool snapdev_bochs_save(void *u, uint8_t **out, size_t *len) {
    aerovm_bochs_state_t st; memset(&st, 0, sizeof(st));
    aerovm_bochs_display_get_state((aerovm_bochs_display_t *)u, &st);
    snapw_t w; memset(&w, 0, sizeof(w));
    snapw_u32(&w, 0x424F4331U);
    int32_t vals[15] = { st.preferred_w, st.preferred_h, st.vbe_id, st.vbe_xres, st.vbe_yres,
                         st.vbe_bpp, st.vbe_enable, st.vbe_bank, st.virt_w, st.virt_h,
                         st.x_off, st.y_off, st.unblanked, (int32_t)st.qext_endian, st.mode_set_count };
    for (unsigned i = 0; i < 15; ++i) snapw_u32(&w, (uint32_t)vals[i]);
    snapw_u8(&w, st.os_mode_set ? 1U : 0U);
    return snapw_finish(&w, out, len);
}
static bool snapdev_bochs_load(void *u, const uint8_t *data, size_t len) {
    snapr_t r; snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x424F4331U) return false;
    int32_t v[15];
    for (unsigned i = 0; i < 15; ++i) v[i] = (int32_t)snapr_u32(&r);
    aerovm_bochs_state_t st; memset(&st, 0, sizeof(st));
    st.preferred_w = v[0]; st.preferred_h = v[1]; st.vbe_id = v[2]; st.vbe_xres = v[3];
    st.vbe_yres = v[4]; st.vbe_bpp = v[5]; st.vbe_enable = v[6]; st.vbe_bank = v[7];
    st.virt_w = v[8]; st.virt_h = v[9]; st.x_off = v[10]; st.y_off = v[11];
    st.unblanked = v[12]; st.qext_endian = (uint32_t)v[13]; st.mode_set_count = v[14];
    st.os_mode_set = snapr_u8(&r) != 0U;
    if (r.fail) return false;
    aerovm_bochs_display_set_state((aerovm_bochs_display_t *)u, &st);
    return true;
}
static bool snapdev_fb_save(void *u, uint8_t **out, size_t *len) {
    aerovm_framebuffer_t *fb = (aerovm_framebuffer_t *)u;
    int w = aerovm_framebuffer_width(fb), h = aerovm_framebuffer_height(fb);
    int ab = aerovm_framebuffer_aperture_bytes(fb);
    const uint32_t *px = aerovm_framebuffer_pixels(fb);
    snapw_t wbuf; memset(&wbuf, 0, sizeof(wbuf));
    snapw_u32(&wbuf, 0x46423131U);
    snapw_u32(&wbuf, (uint32_t)w); snapw_u32(&wbuf, (uint32_t)h);
    snapw_u32(&wbuf, (uint32_t)ab);
    if (px != NULL && ab > 0 && ab <= (16 << 20)) snapw_put(&wbuf, px, (size_t)ab);
    return snapw_finish(&wbuf, out, len);
}
static bool snapdev_fb_load(void *u, const uint8_t *data, size_t len) {
    snapr_t r; snapr_init(&r, data, len);
    if (snapr_u32(&r) != 0x46423131U) return false;
    uint32_t w = snapr_u32(&r), h = snapr_u32(&r), ab = snapr_u32(&r);
    aerovm_framebuffer_t *fb = (aerovm_framebuffer_t *)u;
    if (r.fail || (int)w != aerovm_framebuffer_width(fb) ||
        (int)h != aerovm_framebuffer_height(fb) ||
        (int)ab != aerovm_framebuffer_aperture_bytes(fb) || ab > (16U << 20)) return false;
    if (ab > 0U) {
        uint32_t *px = aerovm_framebuffer_pixels_mut(fb);
        if (px == NULL || !snapr_get(&r, px, ab)) return false;
        aerovm_framebuffer_mark_all_dirty(fb);
    }
    return true;
}
#endif /* !AEROVM_MINIMAL */
bool aerovm_snapshot_register_platform_devices(aerovm_machine_t *m, aerovm_plic_t *plic, aerovm_uart_t *uart,
                                         aerovm_clint_dev_t *clint, aerovm_rtc_t *rtc,
                                         aerovm_bochs_display_t *bochs, aerovm_framebuffer_t *fb) {
    if (m == NULL) return false;
    bool ok = true;
    if (plic) ok &= aerovm_snapshot_register(m, "plic", plic, snapdev_plic_save, snapdev_plic_load);
    if (uart) ok &= aerovm_snapshot_register(m, "uart", uart, snapdev_uart_save, snapdev_uart_load);
    if (clint) ok &= aerovm_snapshot_register(m, "clint", clint, snapdev_clint_save, snapdev_clint_load);
    if (rtc) ok &= aerovm_snapshot_register(m, "rtc", rtc, snapdev_rtc_save, snapdev_rtc_load);
#if !defined(AEROVM_MINIMAL)
    if (bochs) ok &= aerovm_snapshot_register(m, "bochs", bochs, snapdev_bochs_save, snapdev_bochs_load);
    if (fb) ok &= aerovm_snapshot_register(m, "framebuffer", fb, snapdev_fb_save, snapdev_fb_load);
#else
    (void)bochs;
    (void)fb;
#endif
    return ok;
}


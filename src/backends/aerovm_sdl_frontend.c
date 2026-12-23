/*
 * Zero-Build-Dependency Runtime `dlopen` SDL2 Desktop Window, Input & Audio Frontend
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "aerovm_display_internal.h"

#define vnc_mono_ns aerovm_display_mono_ns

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

struct aerovm_sdl_frontend {
    void *lib;
    void *win;
    void *ren;
    void *tex;
    uint32_t tex_w, tex_h;
    uint32_t audio_dev;
    uint8_t btn_mask;
    uint8_t mod_mask; /* bit0=LCtrl, bit1=RCtrl, bit2=LAlt, bit3=RAlt */
    bool force_redraw;
    uint64_t last_poll_ns;
    aerovm_control_t *control;
    aerovm_framebuffer_t *fb;
    aerovm_virtio_gpu_t *vgpu;
    aerovm_virtio_input_t *kbd;
    aerovm_virtio_input_t *ptr;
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

aerovm_sdl_frontend_t *aerovm_sdl_frontend_create(aerovm_control_t *control,
                                                    aerovm_framebuffer_t *fb,
                                                    aerovm_virtio_gpu_t *vgpu,
                                                    aerovm_virtio_input_t *kbd,
                                                    aerovm_virtio_input_t *ptr,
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

    aerovm_sdl_frontend_t *ui = (aerovm_sdl_frontend_t *)calloc(1U, sizeof(*ui));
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
    ui->win = ui->p_CreateWindow(title ? title : "AeroVM (Ctrl+Alt+Q or Close Window to Quit)", 0x1FFF0000, 0x1FFF0000,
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
    ui->force_redraw = true;
    return ui;
#endif
}

void aerovm_sdl_frontend_destroy(aerovm_sdl_frontend_t *ui) {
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

bool aerovm_sdl_frontend_write_audio(aerovm_sdl_frontend_t *ui, const void *pcm_s16le, size_t bytes) {
    if (!ui || bytes == 0U) return false;
#if !defined(_WIN32)
    if (ui->audio_dev != 0U && ui->p_GetQueuedAudioSize(ui->audio_dev) < 48000U * 4U) {
        ui->p_PauseAudioDevice(ui->audio_dev, 0);
        return ui->p_QueueAudio(ui->audio_dev, pcm_s16le, (uint32_t)bytes) == 0;
    }
#else
    (void)pcm_s16le;
#endif
    return false;
}

void aerovm_sdl_frontend_set_audio_active(aerovm_sdl_frontend_t *ui, bool active) {
    if (!ui) return;
#if !defined(_WIN32)
    if (ui->audio_dev != 0U && ui->p_PauseAudioDevice != NULL) {
        if (active || ui->p_GetQueuedAudioSize(ui->audio_dev) == 0U) {
            ui->p_PauseAudioDevice(ui->audio_dev, active ? 0 : 1);
        }
    }
#else
    (void)active;
#endif
}

void aerovm_sdl_frontend_poll(aerovm_sdl_frontend_t *ui) {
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
        /* SDL_QUIT (0x100) or SDL_WINDOWEVENT (0x200) -> SDL_WINDOWEVENT_CLOSE (14) */
        if (ev.type == 0x100U || (ev.type == 0x200U && ev.pad[12] == 14U)) {
            if (ui->control) aerovm_control_request_stop(ui->control);
            return;
        }
        if (ev.type == 0x200U) {
            ui->force_redraw = true;
        }
        if (ev.type == 0x300U || ev.type == 0x301U) { /* SDL_KEYDOWN / SDL_KEYUP */
            bool pressed = (ev.type == 0x300U);
            uint8_t repeat = ev.pad[13];
            uint32_t sc = 0U;
            memcpy(&sc, ev.pad + 16, 4U); /* SDL_KeyboardEvent.keysym.scancode @ offset 16 */
            uint32_t lk = sdl_scancode_to_linux_key(sc);
            uint8_t mbit = (lk == 29U) ? 1U : ((lk == 97U) ? 2U : ((lk == 56U) ? 4U : ((lk == 100U) ? 8U : 0U)));
            if (mbit != 0U) {
                if (pressed) ui->mod_mask |= mbit;
                else ui->mod_mask &= (uint8_t)~mbit;
            }
            /* Host GUI escape shortcut: Ctrl+Alt+Q cleanly shuts down the VM */
            if (pressed && lk == 16U && (ui->mod_mask & 3U) != 0U && (ui->mod_mask & 12U) != 0U) {
                if (ui->control) aerovm_control_request_stop(ui->control);
                return;
            }
            if (repeat == 0U && ui->kbd != NULL && lk != 0U) {
                aerovm_virtio_input_push_key(ui->kbd, lk, pressed);
                (void)aerovm_virtio_input_flush_events(ui->kbd);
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
                aerovm_virtio_input_push_mouse_wheel(ui->ptr, wy);
                (void)aerovm_virtio_input_flush_events(ui->ptr);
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
        ui->force_redraw = true;
    }
    bool vgpu_active = (ui->vgpu != NULL && aerovm_virtio_gpu_has_visible_scanout(ui->vgpu));
    bool fb_dirty = (!vgpu_active && ui->fb != NULL &&
                     aerovm_framebuffer_drain_tiles(ui->fb, NULL, 0U) > 0);
    if (ui->tex && px && (ui->force_redraw || vgpu_active || fb_dirty)) {
        ui->force_redraw = false;
        (void)ui->p_UpdateTexture(ui->tex, NULL, px, (int)(fw * 4U));
        (void)ui->p_RenderClear(ui->ren);
        (void)ui->p_RenderCopy(ui->ren, ui->tex, NULL, NULL);
        ui->p_RenderPresent(ui->ren);
    }
#endif
}

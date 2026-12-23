/*
 * Interactive raw console I/O, signal handling, multi-shortcut VM escape
 * sequences (`Ctrl-]`, QEMU `Ctrl-A x` / `Ctrl-A h`, 3x rapid `Ctrl-C`),
 * audio host callbacks, and SDL2/VNC host poll bridge.
 */
#include "cli_internal.h"

void cli_uart_tx(void *user, uint8_t ch) {
    (void)user;
    fputc((int)ch, stdout);
    if (ch == '\n' || ch == '\r') fflush(stdout);
}

void cli_console_tx(void *user, const uint8_t *data, size_t len) {
    (void)user;
    if (data && len) fwrite(data, 1, len, stdout);
}

#if !defined(AEROVM_MINIMAL)
bool cli_audio_closed(void *u) { (void)u; return false; }
bool cli_audio_write(void *u, const void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    cli_audio_state_t *a = (cli_audio_state_t *)u;
    (void)rate; (void)ch;
    if (a->out && bytes > 0) fwrite(pcm, 1, bytes, a->out);
    if (a->sdl && bytes > 0) (void)aerovm_sdl_frontend_write_audio(a->sdl, pcm, bytes);
    return true;
}
size_t cli_audio_read(void *u, void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    cli_audio_state_t *a = (cli_audio_state_t *)u;
    (void)rate; (void)ch;
    memset(pcm, 0, bytes);
    if (!a->in_buf || a->in_pos >= a->in_len) return bytes;
    size_t avail = a->in_len - a->in_pos;
    size_t n = avail < bytes ? avail : bytes;
    memcpy(pcm, a->in_buf + a->in_pos, n);
    a->in_pos += n;
    return bytes;
}
void cli_audio_active(void *u, bool pb, bool cap) {
    cli_audio_state_t *a = (cli_audio_state_t *)u;
    (void)cap;
    if (!a) return;
    if (!pb && a->out) fflush(a->out);
    if (a->sdl) aerovm_sdl_frontend_set_audio_active(a->sdl, pb);
}
#endif

#if !defined(_WIN32)
static volatile sig_atomic_t g_cli_signal_stop = 0;
static volatile sig_atomic_t g_cli_termios_active = 0;
static struct termios g_cli_saved_termios;

static void cli_signal_handler(int sig) {
    (void)sig;
    g_cli_signal_stop = 1;
}

void cli_install_signal_handlers(void) {
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = cli_signal_handler;
    sigemptyset(&sa.sa_mask);
    (void)sigaction(SIGINT, &sa, NULL);
    (void)sigaction(SIGTERM, &sa, NULL);
    (void)sigaction(SIGHUP, &sa, NULL);
}

bool cli_signal_stop_requested(void) {
    return g_cli_signal_stop != 0;
}

static void cli_restore_terminal_atexit(void) {
    if (g_cli_termios_active) {
        (void)tcsetattr(STDIN_FILENO, TCSANOW, &g_cli_saved_termios);
        g_cli_termios_active = 0;
    }
}

static uint64_t cli_mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static void cli_io_inject_all(cli_console_io_t *io, const uint8_t *data, size_t len) {
    size_t off = 0U;
    while (off < len && __atomic_load_n(&io->stop, __ATOMIC_RELAXED) == 0 && !g_cli_signal_stop) {
        size_t n = aerovm_control_inject_input(io->ctl, data + off, len - off);
        if (n == 0U) {
            struct timespec ts = {0, 1000000L};
            (void)nanosleep(&ts, NULL);
            continue;
        }
        off += n;
    }
}

static void *cli_console_io_main(void *arg) {
    cli_console_io_t *io = (cli_console_io_t *)arg;
    if (io->wake_pipe[0] < 0) return NULL;
    struct pollfd pfds[2];
    pfds[0].fd = STDIN_FILENO;
    pfds[0].events = POLLIN;
    pfds[0].revents = 0;
    pfds[1].fd = io->wake_pipe[0];
    pfds[1].events = POLLIN;
    pfds[1].revents = 0;

    uint8_t buf[512];
    bool ctrl_a_pending = false;
    uint64_t ctrl_c_first_ms = 0ULL;
    uint32_t ctrl_c_streak = 0U;

    while (__atomic_load_n(&io->stop, __ATOMIC_ACQUIRE) == 0) {
        if (g_cli_signal_stop) {
            aerovm_control_request_stop(io->ctl);
            __atomic_store_n(&io->stop, 1, __ATOMIC_RELEASE);
            break;
        }
        pfds[0].revents = 0;
        pfds[1].revents = 0;
        /* 50 ms timeout ensures SIGINT/SIGTERM delivered to other SMP threads is caught promptly */
        int pr = poll(pfds, 2, 50);
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (pr == 0) continue;
        if (pfds[1].revents != 0) break;
        if (pfds[0].fd >= 0 && (pfds[0].revents & (POLLIN | POLLHUP)) != 0) {
            ssize_t n = read(pfds[0].fd, buf, sizeof(buf));
            if (n > 0) {
                uint8_t out[512];
                size_t out_len = 0U;
                bool quit = false;
                const char *quit_reason = NULL;

                for (ssize_t i = 0; i < n; ++i) {
                    uint8_t ch = buf[i];
                    if (ctrl_a_pending) {
                        ctrl_a_pending = false;
                        if (ch == 'x' || ch == 'X' || ch == 'q' || ch == 'Q') {
                            quit = true;
                            quit_reason = "Ctrl-A x";
                            break;
                        } else if (ch == 'r' || ch == 'R') {
                            fprintf(stderr, "\r\n[aerovm: hard reset requested by Ctrl-A r]\r\n");
                            __atomic_store_n(&io->reboot_requested, 1, __ATOMIC_RELEASE);
                            aerovm_control_request_stop(io->ctl);
                            continue;
                        } else if (ch == 0x01U || ch == 'a' || ch == 'A') {
                            if (out_len < sizeof(out)) out[out_len++] = 0x01U;
                            continue;
                        } else if (ch == 'h' || ch == 'H' || ch == '?') {
                            fprintf(stderr,
                                    "\r\n[aerovm console help] "
                                    "Ctrl-A x / Ctrl-] : quit VM | "
                                    "Ctrl-A r : reset/reboot VM | "
                                    "Ctrl-A a : send Ctrl-A | "
                                    "3x Ctrl-C (<1s) : force quit\r\n");
                            continue;
                        } else {
                            if (out_len < sizeof(out)) out[out_len++] = ch;
                            continue;
                        }
                    }
                    if (ch == 0x1DU) { /* Ctrl-] */
                        quit = true;
                        quit_reason = "Ctrl-]";
                        break;
                    }
                    if (ch == 0x01U) { /* Ctrl-A escape prefix */
                        ctrl_a_pending = true;
                        ctrl_c_streak = 0U;
                        continue;
                    }
                    if (ch == 0x03U) { /* Track 3x rapid Ctrl-C within 1000 ms */
                        uint64_t now_ms = cli_mono_ms();
                        if (ctrl_c_streak == 0U || (now_ms - ctrl_c_first_ms) > 1000ULL) {
                            ctrl_c_first_ms = now_ms;
                            ctrl_c_streak = 1U;
                        } else {
                            ctrl_c_streak++;
                            if (ctrl_c_streak >= 3U) {
                                quit = true;
                                quit_reason = "3x Ctrl-C";
                                break;
                            }
                        }
                    } else {
                        ctrl_c_streak = 0U;
                    }
                    if (out_len < sizeof(out)) out[out_len++] = ch;
                }
                if (out_len > 0U) cli_io_inject_all(io, out, out_len);
                if (quit) {
                    if (quit_reason) {
                        fprintf(stderr, "\r\n[aerovm: terminated by %s]\r\n", quit_reason);
                    }
                    aerovm_control_request_stop(io->ctl);
                    __atomic_store_n(&io->stop, 1, __ATOMIC_RELEASE);
                    break;
                }
            } else if (n == 0) {
                pfds[0].fd = -1;
            } else if (errno != EINTR && errno != EAGAIN) {
                pfds[0].fd = -1;
            }
        } else if (pfds[0].fd >= 0 && (pfds[0].revents & (POLLERR | POLLNVAL)) != 0) {
            pfds[0].fd = -1;
        }
    }
    return NULL;
}

bool cli_console_io_start(cli_console_io_t *io, aerovm_control_t *ctl) {
    memset(io, 0, sizeof(*io));
    io->ctl = ctl;
    io->wake_pipe[0] = -1;
    io->wake_pipe[1] = -1;
    if (pipe(io->wake_pipe) != 0) {
        io->wake_pipe[0] = -1;
        io->wake_pipe[1] = -1;
        return false;
    }
    if (isatty(STDIN_FILENO)) {
        if (tcgetattr(STDIN_FILENO, &g_cli_saved_termios) == 0) {
            struct termios raw = g_cli_saved_termios;
            raw.c_iflag &= (tcflag_t)~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
            raw.c_oflag &= (tcflag_t)~OPOST;
            raw.c_lflag &= (tcflag_t)~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
            raw.c_cflag &= (tcflag_t)~(CSIZE | PARENB);
            raw.c_cflag |= CS8;
            raw.c_cc[VMIN] = 1;
            raw.c_cc[VTIME] = 0;
            if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
                g_cli_termios_active = 1;
                io->termios_saved = true;
                atexit(cli_restore_terminal_atexit);
            }
        }
    }
    setvbuf(stdout, NULL, _IONBF, 0);
    cli_install_signal_handlers();
    if (pthread_create(&io->thread, NULL, cli_console_io_main, io) != 0) {
        if (io->termios_saved) cli_restore_terminal_atexit();
        close(io->wake_pipe[0]);
        close(io->wake_pipe[1]);
        io->wake_pipe[0] = -1;
        io->wake_pipe[1] = -1;
        return false;
    }
    io->started = true;
    return true;
}

void cli_console_io_stop(cli_console_io_t *io) {
    if (io == NULL) return;
    __atomic_store_n(&io->stop, 1, __ATOMIC_RELEASE);
    if (io->wake_pipe[1] >= 0) {
        uint8_t b = 1U;
        ssize_t wr = write(io->wake_pipe[1], &b, 1U);
        (void)wr;
    }
    if (io->started) {
        (void)pthread_join(io->thread, NULL);
        io->started = false;
    }
    if (io->wake_pipe[0] >= 0) { close(io->wake_pipe[0]); io->wake_pipe[0] = -1; }
    if (io->wake_pipe[1] >= 0) { close(io->wake_pipe[1]); io->wake_pipe[1] = -1; }
    if (io->termios_saved || g_cli_termios_active) cli_restore_terminal_atexit();
}
#else
void cli_install_signal_handlers(void) {}
bool cli_signal_stop_requested(void) { return false; }
#endif

void cli_host_poll_cb(void *user) {
    cli_host_poll_ctx_t *hp = (cli_host_poll_ctx_t *)user;
    if (!hp) return;
    if (cli_signal_stop_requested() && hp->ctl != NULL) {
        aerovm_control_request_stop(hp->ctl);
        return;
    }
#if !defined(AEROVM_MINIMAL)
    if (hp->vnc) aerovm_vnc_server_poll(hp->vnc);
    if (hp->sdl) aerovm_sdl_frontend_poll(hp->sdl);
#endif
}

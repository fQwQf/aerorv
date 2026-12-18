/* POSIX host socket backend for the pure-C user-mode network stack:
 * getaddrinfo DNS resolver, non-blocking UDP NAT peers, and a compact TCP proxy. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "ocriscv_platform_internal.h"
#include <stdlib.h>
#include <string.h>
#if !defined(_WIN32)
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <sys/types.h>
#include <unistd.h>
#include <time.h>

#define PN_MAX_UDP 64
#define PN_MAX_TCP 64
#define PN_TCP_OUT_CAP 65536
typedef struct pn_udp {
    bool used;
    uint32_t guest_ip, remote_ip;
    uint16_t guest_port, remote_port;
    int fd;
    uint64_t stamp;
} pn_udp_t;
typedef struct pn_tcp {
    bool used, connecting, established, fin_sent, fin_rcvd, need_synack;
    uint32_t guest_ip, remote_ip, guest_iss, guest_next, host_iss, host_seq;
    uint16_t guest_port, remote_port, guest_window;
    int fd;
    uint8_t out[PN_TCP_OUT_CAP];
    size_t out_len, out_off;
    uint64_t stamp;
} pn_tcp_t;
typedef struct pn_ctx {
    ocriscv_net_stack_t *stack;
    uint64_t ticks;
    pn_udp_t udp[PN_MAX_UDP];
    pn_tcp_t *tcp; /* allocated lazily to keep context small */
    ocriscv_net_host_t host;
} pn_ctx_t;
static uint64_t pn_now(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec; }
static int pn_nonblock(int fd) { int fl = fcntl(fd, F_GETFL, 0); return fl < 0 ? -1 : fcntl(fd, F_SETFL, fl | O_NONBLOCK); }
static int pn_connect_addr(uint32_t ip, uint16_t port, int type, int *out_fd) {
    struct sockaddr_in sa; memset(&sa, 0, sizeof(sa)); sa.sin_family = AF_INET; sa.sin_port = htons(port); sa.sin_addr.s_addr = htonl(ip);
    int fd = socket(AF_INET, type, 0); if (fd < 0) return -1;
    pn_nonblock(fd);
    int rc = connect(fd, (struct sockaddr *)&sa, sizeof(sa));
    if (rc < 0 && errno != EINPROGRESS) { close(fd); return -1; }
    *out_fd = fd; return rc < 0 ? 1 : 0;
}
static bool pn_resolve(void *user, const char *hostname, uint32_t *out_ip) {
    (void)user; if (!hostname || !*hostname || !out_ip) return false;
    struct addrinfo hints; memset(&hints, 0, sizeof(hints)); hints.ai_family = AF_INET; hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *res = NULL;
    if (getaddrinfo(hostname, NULL, &hints, &res) != 0 || !res) return false;
    bool ok = false;
    for (struct addrinfo *ai = res; ai; ai = ai->ai_next) {
        if (ai->ai_family == AF_INET && ai->ai_addr && ai->ai_addrlen >= sizeof(struct sockaddr_in)) {
            const struct sockaddr_in *sa = (const struct sockaddr_in *)ai->ai_addr;
            *out_ip = ntohl(sa->sin_addr.s_addr); ok = true; break;
        }
    }
    freeaddrinfo(res);
    return ok;
}
static bool pn_udp_send(void *user, uint32_t sip, uint16_t sport, uint32_t dip, uint16_t dport, const uint8_t *data, size_t len) {
    (void)sip; pn_ctx_t *c = (pn_ctx_t *)user; uint64_t now = pn_now();
    pn_udp_t *slot = NULL, *oldest = NULL;
    for (int i = 0; i < PN_MAX_UDP; ++i) {
        pn_udp_t *u = &c->udp[i];
        if (u->used && u->remote_ip == dip && u->remote_port == dport && u->guest_port == sport) { slot = u; break; }
        if (!u->used && !slot) slot = u;
        if (u->used && (!oldest || u->stamp < oldest->stamp)) oldest = u;
    }
    if (!slot) { if (!oldest) return false; close(oldest->fd); memset(oldest, 0, sizeof(*oldest)); slot = oldest; }
    if (!slot->used) {
        int fd = socket(AF_INET, SOCK_DGRAM, 0); if (fd < 0) return false; pn_nonblock(fd);
        slot->used = true; slot->fd = fd; slot->guest_ip = sip; slot->remote_ip = dip; slot->remote_port = dport; slot->guest_port = sport;
    }
    struct sockaddr_in sa; memset(&sa, 0, sizeof(sa)); sa.sin_family = AF_INET; sa.sin_port = htons(dport); sa.sin_addr.s_addr = htonl(dip);
    ssize_t n = sendto(slot->fd, data, len, 0, (struct sockaddr *)&sa, sizeof(sa));
    slot->stamp = now; (void)c->ticks;
    return n >= 0;
}
static void pn_close_tcp(pn_tcp_t *t) { if (t->fd >= 0) { close(t->fd); t->fd = -1; } memset(t, 0, sizeof(*t)); t->fd = -1; }
static pn_tcp_t *pn_find_tcp(pn_ctx_t *c, uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport) {
    if (!c->tcp) return NULL;
    for (int i = 0; i < PN_MAX_TCP; ++i) {
        pn_tcp_t *t = &c->tcp[i];
        if (t->used && t->guest_ip == gip && t->guest_port == gport && t->remote_ip == rip && t->remote_port == rport) return t;
    }
    return NULL;
}
static pn_tcp_t *pn_alloc_tcp(pn_ctx_t *c) {
    if (!c->tcp) {
        c->tcp = (pn_tcp_t *)calloc(PN_MAX_TCP, sizeof(pn_tcp_t));
        if (!c->tcp) return NULL;
        for (int i = 0; i < PN_MAX_TCP; ++i) c->tcp[i].fd = -1;
    }
    pn_tcp_t *oldest = NULL;
    for (int i = 0; i < PN_MAX_TCP; ++i) {
        pn_tcp_t *t = &c->tcp[i];
        if (!t->used) return t;
        if (!oldest || t->stamp < oldest->stamp) oldest = t;
    }
    if (oldest) pn_close_tcp(oldest);
    return oldest;
}
static bool pn_tcp_queue(pn_tcp_t *t, const uint8_t *data, size_t len) {
    if (t->out_len + len > PN_TCP_OUT_CAP) return false;
    if (t->out_off > 0 && t->out_off + t->out_len + len > PN_TCP_OUT_CAP) {
        memmove(t->out, t->out + t->out_off, t->out_len); t->out_off = 0;
    }
    memcpy(t->out + t->out_off + t->out_len, data, len); t->out_len += len; return true;
}
static void pn_tcp_flush(pn_tcp_t *t) {
    while (t->out_len > 0) {
        ssize_t n = send(t->fd, t->out + t->out_off, t->out_len, MSG_NOSIGNAL);
        if (n > 0) { t->out_off += (size_t)n; t->out_len -= (size_t)n; if (t->out_len == 0) t->out_off = 0; }
        else break;
    }
}
static bool pn_tcp_send(void *user, uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport,
                        uint8_t flags, uint32_t seq, uint32_t ack, uint16_t win, const uint8_t *data, size_t len) {
    pn_ctx_t *c = (pn_ctx_t *)user;
    bool syn = (flags & 0x02) != 0, ackf = (flags & 0x10) != 0, fin = (flags & 0x01) != 0, rst = (flags & 0x04) != 0;
    (void)ack; (void)win;
    pn_tcp_t *t = pn_find_tcp(c, gip, gport, rip, rport);
    if (!t) {
        if (syn && !rst) {
            t = pn_alloc_tcp(c); if (!t) return false;
            memset(t, 0, sizeof(*t)); t->fd = -1; t->used = true;
            t->guest_ip = gip; t->guest_port = gport; t->remote_ip = rip; t->remote_port = rport;
            t->guest_iss = seq; t->guest_next = seq + 1; t->guest_window = win; t->stamp = pn_now();
            t->host_iss = 0x70000000U + (uint32_t)(c->ticks * 7919U + (uint16_t)gport);
            t->host_seq = t->host_iss;
            int fd = -1; int rc = pn_connect_addr(rip, rport, SOCK_STREAM, &fd);
            if (fd < 0) {
                ocriscv_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x14, t->host_iss, seq + 1, 0, NULL, 0);
                pn_close_tcp(t); return true;
            }
            t->fd = fd; t->connecting = rc == 1; t->established = rc == 0;
            if (t->established) {
                ocriscv_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x12, t->host_iss, t->guest_next, 65535, NULL, 0);
                t->host_seq = t->host_iss + 1;
            }
            return true;
        }
        ocriscv_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x14, 0, seq + (uint32_t)len, 0, NULL, 0);
        return true;
    }
    t->stamp = pn_now();
    if (rst) { pn_close_tcp(t); return true; }
    if (syn) {
        if (t->established) ocriscv_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x12, t->host_iss, t->guest_next, 65535, NULL, 0);
        return true;
    }
    if (ackf && !fin && len == 0) return true;
    if (len > 0) {
        uint32_t expect = t->guest_next;
        if (seq == expect) { t->guest_next += (uint32_t)len; pn_tcp_queue(t, data, len); }
        else if ((int32_t)(seq - expect) < 0 && seq + len > expect) {
            size_t skip = expect - seq; if (skip < len) { pn_tcp_queue(t, data + skip, len - skip); t->guest_next += (uint32_t)(len - skip); }
        }
        if (t->established) {
            pn_tcp_flush(t);
            ocriscv_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x10, t->host_seq, t->guest_next, 65535, NULL, 0);
        }
    }
    if (fin) {
        t->guest_next++;
        t->fin_rcvd = true;
        if (t->established && t->fd >= 0) { pn_tcp_flush(t); shutdown(t->fd, SHUT_WR); }
        ocriscv_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x10, t->host_seq, t->guest_next, 65535, NULL, 0);
        if (t->fin_sent) pn_close_tcp(t);
    }
    return true;
}
static void pn_poll(void *user) {
    pn_ctx_t *c = (pn_ctx_t *)user; uint64_t now = pn_now(); c->ticks++;
    uint8_t buf[65536];
    for (int i = 0; i < PN_MAX_UDP; ++i) {
        pn_udp_t *u = &c->udp[i]; if (!u->used) continue;
        if (now - u->stamp > 120000000000ULL) { close(u->fd); memset(u, 0, sizeof(*u)); continue; }
        for (;;) {
            struct sockaddr_in from; socklen_t fl = sizeof(from);
            ssize_t n = recvfrom(u->fd, buf, sizeof(buf), 0, (struct sockaddr *)&from, &fl);
            if (n <= 0) break;
            if (fl >= sizeof(struct sockaddr_in)) {
                u->remote_ip = ntohl(from.sin_addr.s_addr); u->remote_port = ntohs(from.sin_port);
                ocriscv_net_stack_send_udp(c->stack, u->remote_ip, u->remote_port, u->guest_ip, u->guest_port, buf, (size_t)n);
            }
        }
        u->stamp = now;
    }
    if (!c->tcp) return;
    for (int i = 0; i < PN_MAX_TCP; ++i) {
        pn_tcp_t *t = &c->tcp[i]; if (!t->used) continue;
        if (now - t->stamp > 120000000000ULL) { pn_close_tcp(t); continue; }
        if (t->connecting) {
            fd_set wfds, efds; FD_ZERO(&wfds); FD_ZERO(&efds); FD_SET(t->fd, &wfds); FD_SET(t->fd, &efds);
            struct timeval tv = {0, 0};
            if (select(t->fd + 1, NULL, &wfds, &efds, &tv) <= 0) continue;
            int err = 0; socklen_t el = sizeof(err);
            if (getsockopt(t->fd, SOL_SOCKET, SO_ERROR, &err, &el) < 0 || err != 0) {
                ocriscv_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port, t->guest_ip, t->guest_port, 0x14, t->host_iss, t->guest_next, 0, NULL, 0);
                pn_close_tcp(t); continue;
            }
            t->connecting = false; t->established = true;
            ocriscv_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port, t->guest_ip, t->guest_port, 0x12, t->host_iss, t->guest_next, 65535, NULL, 0);
            t->host_seq = t->host_iss + 1;
        }
        if (!t->established || t->fd < 0) continue;
        pn_tcp_flush(t);
        for (;;) {
            ssize_t n = recv(t->fd, buf, sizeof(buf), 0);
            if (n > 0) {
                size_t off = 0;
                while (off < (size_t)n) {
                    size_t step = (size_t)n - off; if (step > 1400) step = 1400;
                    if (!ocriscv_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port, t->guest_ip, t->guest_port,
                                                    0x18, t->host_seq, t->guest_next, 65535, buf + off, step)) break;
                    t->host_seq += (uint32_t)step; off += step;
                }
                t->stamp = now;
                continue;
            }
            if (n == 0) {
                ocriscv_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port, t->guest_ip, t->guest_port,
                                            0x11, t->host_seq, t->guest_next, 65535, NULL, 0);
                t->host_seq++; t->fin_sent = true;
                if (t->fin_rcvd) pn_close_tcp(t);
                else { close(t->fd); t->fd = -1; t->established = false; }
            } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                ocriscv_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port, t->guest_ip, t->guest_port,
                                            0x14, t->host_seq, t->guest_next, 0, NULL, 0);
                pn_close_tcp(t);
            }
            break;
        }
    }
}
bool ocriscv_net_stack_attach_host_network(ocriscv_net_stack_t *stack) {
    if (!stack) return false;
    pn_ctx_t *c = (pn_ctx_t *)calloc(1, sizeof(pn_ctx_t));
    if (!c) return false;
    c->stack = stack;
    c->host.user = c;
    c->host.resolve_ipv4 = pn_resolve;
    c->host.udp_send = pn_udp_send;
    c->host.tcp_send = pn_tcp_send;
    c->host.poll = pn_poll;
    ocriscv_net_stack_set_host(stack, &c->host);
    return true;
}
#else
bool ocriscv_net_stack_attach_host_network(ocriscv_net_stack_t *stack) { (void)stack; return false; }
#endif

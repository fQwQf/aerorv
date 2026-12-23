/* POSIX host socket & Linux TAP backends for the pure-C network subsystem:
 *   1. User-mode NAT: getaddrinfo DNS resolver, outbound UDP/TCP proxy, AND
 *      QEMU-compatible inbound TCP/UDP host port forwarding (hostfwd).
 *   2. Linux /dev/net/tun raw L2 TAP backend (aerovm_net_tap_create). */
#if !defined(_WIN32) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE
#endif
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "aerovm_platform_internal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void aerovm_net_stack_set_host_destroy_internal(aerovm_net_stack_t *s, void (*fn)(void *user));
void *aerovm_net_stack_get_host_user_internal(const aerovm_net_stack_t *s);
size_t aerovm_net_stack_free_frames(const aerovm_net_stack_t *s);

#if !defined(_WIN32)
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#if defined(__linux__)
#include <linux/if_tun.h>
#include <net/if.h>
#include <sys/ioctl.h>
#endif

#define PN_MAX_UDP     64
#define PN_MAX_TCP     64
#define PN_MAX_FWD     32
#define PN_TCP_OUT_CAP 65536
#define PN_TCP_RX_CAP  65536U /* power-of-2 host->guest sliding retransmit ring */
#define PN_TCP_RX_MASK (PN_TCP_RX_CAP - 1U)
#define PN_MAGIC       0x504E4358U /* "PNCX" */

typedef struct pn_udp {
    bool used, inbound;
    uint32_t guest_ip, remote_ip;
    uint16_t guest_port, remote_port;
    int fd;
    struct sockaddr_in client_addr;
    uint64_t stamp;
} pn_udp_t;

typedef struct pn_tcp {
    bool used, inbound, syn_sent, connecting, established, eof_pending, fin_sent, fin_rcvd;
    uint32_t guest_ip, remote_ip, guest_iss, guest_next, host_iss, host_seq, host_acked;
    uint16_t guest_port, remote_port, guest_window;
    uint8_t syn_retries, dup_acks;
    int fd;
    uint8_t out[PN_TCP_OUT_CAP];
    uint8_t *rx_ring;
    size_t out_len, out_off;
    uint64_t stamp, syn_stamp, last_tx_ns;
} pn_tcp_t;

typedef struct pn_fwd {
    bool used, is_udp;
    int fd;
    uint32_t bind_ip, guest_ip;
    uint16_t host_port, guest_port;
} pn_fwd_t;

typedef struct pn_ctx {
    uint32_t magic;
    aerovm_net_stack_t *stack;
    uint64_t ticks;
    uint16_t next_synth_port;
    pn_udp_t udp[PN_MAX_UDP];
    pn_tcp_t *tcp;
    pn_fwd_t fwd[PN_MAX_FWD];
    aerovm_net_host_t host;
} pn_ctx_t;

static uint64_t pn_now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
static int pn_nonblock(int fd) {
    int fl = fcntl(fd, F_GETFL, 0);
    return fl < 0 ? -1 : fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}
static uint16_t pn_alloc_synth_port(pn_ctx_t *c) {
    if (c->next_synth_port < 40000U || c->next_synth_port > 64000U) c->next_synth_port = 40000U;
    return c->next_synth_port++;
}
static uint32_t pn_map_dest_ip(const pn_ctx_t *c, uint32_t ip) {
    uint32_t gw_ip = (c != NULL && c->stack != NULL)
        ? aerovm_net_stack_get_gateway_ip(c->stack) : 0x0A000202U;
    return (ip == gw_ip) ? 0x7F000001U : ip;
}
static int pn_connect_addr(const pn_ctx_t *c, uint32_t ip, uint16_t port, int type, int *out_fd) {
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port);
    sa.sin_addr.s_addr = htonl(pn_map_dest_ip(c, ip));
    int fd = socket(AF_INET, type, 0);
    if (fd < 0) return -1;
    pn_nonblock(fd);
    if (type == SOCK_STREAM) {
        int one = 1;
        (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    }
    int rc = connect(fd, (struct sockaddr *)&sa, sizeof(sa));
    if (rc < 0 && errno != EINPROGRESS) { close(fd); return -1; }
    *out_fd = fd;
    return rc < 0 ? 1 : 0;
}
static bool pn_resolve(void *user, const char *hostname, uint32_t *out_ip) {
    (void)user;
    if (!hostname || !*hostname || !out_ip) return false;
    struct addrinfo hints;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *res = NULL;
    if (getaddrinfo(hostname, NULL, &hints, &res) != 0 || !res) return false;
    bool ok = false;
    for (struct addrinfo *ai = res; ai; ai = ai->ai_next) {
        if (ai->ai_family == AF_INET && ai->ai_addr && ai->ai_addrlen >= sizeof(struct sockaddr_in)) {
            const struct sockaddr_in *sa = (const struct sockaddr_in *)ai->ai_addr;
            *out_ip = ntohl(sa->sin_addr.s_addr);
            ok = true;
            break;
        }
    }
    freeaddrinfo(res);
    return ok;
}
static bool pn_udp_send(void *user, uint32_t sip, uint16_t sport, uint32_t dip, uint16_t dport,
                        const uint8_t *data, size_t len) {
    pn_ctx_t *c = (pn_ctx_t *)user;
    uint64_t now = pn_now();
    /* First check inbound UDP hostfwd sessions replying back to a host peer */
    for (int i = 0; i < PN_MAX_UDP; ++i) {
        pn_udp_t *u = &c->udp[i];
        if (u->used && u->inbound && u->guest_port == sport && u->remote_ip == dip && u->remote_port == dport) {
            ssize_t n = sendto(u->fd, data, len, 0, (struct sockaddr *)&u->client_addr, sizeof(u->client_addr));
            u->stamp = now;
            return n >= 0;
        }
    }
    pn_udp_t *slot = NULL, *oldest = NULL;
    for (int i = 0; i < PN_MAX_UDP; ++i) {
        pn_udp_t *u = &c->udp[i];
        if (u->used && !u->inbound && u->remote_ip == dip && u->remote_port == dport && u->guest_port == sport) {
            slot = u;
            break;
        }
        if (!u->used && !slot) slot = u;
        if (u->used && !u->inbound && (!oldest || u->stamp < oldest->stamp)) oldest = u;
    }
    if (!slot) {
        if (!oldest) return false;
        close(oldest->fd);
        memset(oldest, 0, sizeof(*oldest));
        slot = oldest;
    }
    if (!slot->used) {
        int fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) return false;
        pn_nonblock(fd);
        slot->used = true;
        slot->inbound = false;
        slot->fd = fd;
        slot->guest_ip = sip;
        slot->remote_ip = dip;
        slot->remote_port = dport;
        slot->guest_port = sport;
    }
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(dport);
    sa.sin_addr.s_addr = htonl(pn_map_dest_ip(c, dip));
    ssize_t n = sendto(slot->fd, data, len, 0, (struct sockaddr *)&sa, sizeof(sa));
    slot->stamp = now;
    return n >= 0;
}
static void pn_close_tcp(pn_tcp_t *t) {
    if (t->fd >= 0) { close(t->fd); t->fd = -1; }
    free(t->rx_ring);
    memset(t, 0, sizeof(*t));
    t->fd = -1;
}

static bool pn_ensure_rx_ring(pn_tcp_t *t) {
    if (t->rx_ring != NULL) return true;
    t->rx_ring = (uint8_t *)malloc(PN_TCP_RX_CAP);
    return t->rx_ring != NULL;
}

static void pn_retransmit_from_acked(pn_ctx_t *c, pn_tcp_t *t, uint32_t max_segs, uint64_t now) {
    uint32_t payload_end = t->fin_sent ? (t->host_seq - 1U) : t->host_seq;
    uint32_t cur = t->host_acked;
    if (t->rx_ring != NULL && (int32_t)(payload_end - cur) > 0) {
        uint8_t seg[1400];
        for (uint32_t s = 0U; s < max_segs && (int32_t)(payload_end - cur) > 0; ++s) {
            if (aerovm_net_stack_free_frames(c->stack) <= 2U) break;
            uint32_t rem = payload_end - cur;
            uint32_t step = rem > 1400U ? 1400U : rem;
            for (uint32_t k = 0U; k < step; ++k) {
                seg[k] = t->rx_ring[(cur + k) & PN_TCP_RX_MASK];
            }
            if (!aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port,
                                           t->guest_ip, t->guest_port, 0x18U,
                                           cur, t->guest_next, 65535U, seg, step)) {
                break;
            }
            cur += step;
            t->last_tx_ns = now;
        }
    } else if (t->fin_sent && t->host_acked == t->host_seq - 1U) {
        if (aerovm_net_stack_free_frames(c->stack) > 2U) {
            (void)aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port,
                                            t->guest_ip, t->guest_port, 0x11U,
                                            t->host_seq - 1U, t->guest_next, 65535U, NULL, 0U);
            t->last_tx_ns = now;
        }
    }
}
static pn_tcp_t *pn_find_tcp(pn_ctx_t *c, uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport) {
    if (!c->tcp) return NULL;
    for (int i = 0; i < PN_MAX_TCP; ++i) {
        pn_tcp_t *t = &c->tcp[i];
        if (t->used && t->guest_ip == gip && t->guest_port == gport &&
            t->remote_ip == rip && t->remote_port == rport)
            return t;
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
        memmove(t->out, t->out + t->out_off, t->out_len);
        t->out_off = 0;
    }
    memcpy(t->out + t->out_off + t->out_len, data, len);
    t->out_len += len;
    return true;
}
static void pn_tcp_flush(pn_tcp_t *t) {
    if (t->fd < 0) return;
    while (t->out_len > 0) {
        ssize_t n = send(t->fd, t->out + t->out_off, t->out_len, MSG_NOSIGNAL);
        if (n > 0) {
            t->out_off += (size_t)n;
            t->out_len -= (size_t)n;
            if (t->out_len == 0) t->out_off = 0;
        } else break;
    }
}
static bool pn_tcp_send(void *user, uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport,
                        uint8_t flags, uint32_t seq, uint32_t ack, uint16_t win, const uint8_t *data, size_t len) {
    pn_ctx_t *c = (pn_ctx_t *)user;
    bool syn = (flags & 0x02) != 0, ackf = (flags & 0x10) != 0, fin = (flags & 0x01) != 0, rst = (flags & 0x04) != 0;
    uint64_t now = pn_now();
    pn_tcp_t *t = pn_find_tcp(c, gip, gport, rip, rport);
    if (!t) {
        if (syn && !ackf && !rst) {
            t = pn_alloc_tcp(c);
            if (!t) return false;
            memset(t, 0, sizeof(*t));
            t->fd = -1;
            t->used = true;
            t->guest_ip = gip; t->guest_port = gport; t->remote_ip = rip; t->remote_port = rport;
            t->guest_iss = seq; t->guest_next = seq + 1U;
            t->guest_window = win > 0U ? win : 14600U;
            t->stamp = now;
            t->host_iss = 0x70000000U + (uint32_t)(c->ticks * 7919U + (uint16_t)gport);
            t->host_seq = t->host_iss;
            t->host_acked = t->host_iss;
            int fd = -1;
            int rc = pn_connect_addr(c, rip, rport, SOCK_STREAM, &fd);
            if (fd < 0) {
                aerovm_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x14, t->host_iss, seq + 1U, 0, NULL, 0);
                pn_close_tcp(t);
                return true;
            }
            t->fd = fd;
            t->connecting = (rc == 1);
            t->established = (rc == 0);
            if (t->established) {
                aerovm_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x12, t->host_iss, t->guest_next, 65535, NULL, 0);
                t->host_seq = t->host_iss + 1U;
                t->host_acked = t->host_iss + 1U;
                t->last_tx_ns = now;
            }
            return true;
        }
        if (!rst) {
            aerovm_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x14, ack,
                                      seq + (uint32_t)len + (syn ? 1U : 0U) + (fin ? 1U : 0U), 0, NULL, 0);
        }
        return true;
    }
    t->stamp = now;
    t->guest_window = win;
    if (rst) { pn_close_tcp(t); return true; }

    /* Inbound hostfwd SYN-SENT completing 3-way handshake with guest SYN+ACK */
    if (t->inbound && t->syn_sent && !t->established) {
        if (syn && ackf) {
            t->guest_iss = seq;
            t->guest_next = seq + 1U;
            t->syn_sent = false;
            t->established = true;
            t->host_acked = t->host_seq;
            t->last_tx_ns = now;
            aerovm_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x10, t->host_seq, t->guest_next, 65535, NULL, 0);
        }
        return true;
    }

    if (syn) {
        if (t->established && !t->inbound)
            aerovm_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x12, t->host_iss, t->guest_next, 65535, NULL, 0);
        return true;
    }

    if (ackf && t->established) {
        if ((int32_t)(ack - t->host_acked) > 0 && (int32_t)(ack - t->host_seq) <= 0) {
            t->host_acked = ack;
            t->dup_acks = 0U;
            t->last_tx_ns = now;
        } else if (len == 0U && !fin && ack == t->host_acked && (int32_t)(t->host_seq - t->host_acked) > 0) {
            if (++t->dup_acks >= 3U) {
                t->dup_acks = 0U;
                pn_retransmit_from_acked(c, t, 2U, now);
            }
        }
    }

    if (len > 0U) {
        uint32_t expect = t->guest_next;
        if (seq == expect) {
            if (pn_tcp_queue(t, data, len)) {
                t->guest_next += (uint32_t)len;
            }
        } else if ((int32_t)(seq - expect) < 0 && (int32_t)(seq + (uint32_t)len - expect) > 0) {
            size_t skip = (size_t)(expect - seq);
            if (skip < len && pn_tcp_queue(t, data + skip, len - skip)) {
                t->guest_next += (uint32_t)(len - skip);
            }
        }
        if (t->established) {
            pn_tcp_flush(t);
            aerovm_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x10, t->host_seq, t->guest_next, 65535, NULL, 0);
        }
    }
    if (fin) {
        if (seq == t->guest_next || !t->fin_rcvd) {
            t->guest_next++;
            t->fin_rcvd = true;
        }
        if (t->fd >= 0) { pn_tcp_flush(t); shutdown(t->fd, SHUT_WR); }
        aerovm_net_stack_send_tcp(c->stack, rip, rport, gip, gport, 0x10, t->host_seq, t->guest_next, 65535, NULL, 0);
    }
    if (t->fin_sent && t->fin_rcvd && t->host_acked == t->host_seq) {
        pn_close_tcp(t);
        return true;
    }
    return true;
}

static void pn_poll_hostfwd(pn_ctx_t *c, uint64_t now, uint8_t *buf, size_t buf_cap) {
    uint32_t gw_ip = aerovm_net_stack_get_gateway_ip(c->stack);
    uint32_t def_guest_ip = aerovm_net_stack_get_guest_ip(c->stack);
    for (int i = 0; i < PN_MAX_FWD; ++i) {
        pn_fwd_t *f = &c->fwd[i];
        if (!f->used || f->fd < 0) continue;
        uint32_t gip = f->guest_ip ? f->guest_ip : def_guest_ip;
        if (!f->is_udp) {
            for (;;) {
                struct sockaddr_in ca;
                socklen_t cl = sizeof(ca);
                int cfd = accept(f->fd, (struct sockaddr *)&ca, &cl);
                if (cfd < 0) break;
                pn_nonblock(cfd);
                int one = 1;
                (void)setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
                pn_tcp_t *t = pn_alloc_tcp(c);
                if (!t) { close(cfd); break; }
                memset(t, 0, sizeof(*t));
                t->used = true;
                t->inbound = true;
                t->syn_sent = true;
                t->fd = cfd;
                t->guest_ip = gip;
                t->guest_port = f->guest_port;
                t->remote_ip = gw_ip;
                t->remote_port = pn_alloc_synth_port(c);
                t->guest_window = 65535U;
                t->host_iss = 0x50000000U + (uint32_t)(c->ticks * 6151U + t->remote_port);
                t->host_seq = t->host_iss + 1U;
                t->host_acked = t->host_iss;
                t->stamp = now;
                t->syn_stamp = now;
                t->last_tx_ns = now;
                aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port,
                                           t->guest_ip, t->guest_port, 0x02, t->host_iss, 0U, 65535U, NULL, 0U);
            }
        } else {
            for (;;) {
                struct sockaddr_in ca;
                socklen_t cl = sizeof(ca);
                ssize_t n = recvfrom(f->fd, buf, buf_cap > 1472U ? 1472U : buf_cap, 0, (struct sockaddr *)&ca, &cl);
                if (n <= 0) break;
                pn_udp_t *slot = NULL, *oldest = NULL;
                for (int u_i = 0; u_i < PN_MAX_UDP; ++u_i) {
                    pn_udp_t *u = &c->udp[u_i];
                    if (u->used && u->inbound && u->fd == f->fd &&
                        u->client_addr.sin_addr.s_addr == ca.sin_addr.s_addr &&
                        u->client_addr.sin_port == ca.sin_port) {
                        slot = u;
                        break;
                    }
                    if (!u->used && !slot) slot = u;
                    if (u->used && u->inbound && (!oldest || u->stamp < oldest->stamp)) oldest = u;
                }
                if (!slot) slot = oldest;
                if (!slot) break;
                if (!slot->used || !slot->inbound || slot->fd != f->fd ||
                    slot->client_addr.sin_addr.s_addr != ca.sin_addr.s_addr ||
                    slot->client_addr.sin_port != ca.sin_port) {
                    if (slot->used && !slot->inbound && slot->fd >= 0) close(slot->fd);
                    memset(slot, 0, sizeof(*slot));
                    slot->used = true;
                    slot->inbound = true;
                    slot->fd = f->fd;
                    slot->client_addr = ca;
                    slot->guest_ip = gip;
                    slot->guest_port = f->guest_port;
                    slot->remote_ip = gw_ip;
                    slot->remote_port = pn_alloc_synth_port(c);
                }
                slot->stamp = now;
                aerovm_net_stack_send_udp(c->stack, slot->remote_ip, slot->remote_port,
                                           slot->guest_ip, slot->guest_port, buf, (size_t)n);
            }
        }
    }
}

static void pn_poll(void *user) {
    pn_ctx_t *c = (pn_ctx_t *)user;
    uint64_t now = pn_now();
    c->ticks++;
    uint8_t buf[65536];

    pn_poll_hostfwd(c, now, buf, sizeof(buf));

    for (int i = 0; i < PN_MAX_UDP; ++i) {
        pn_udp_t *u = &c->udp[i];
        if (!u->used) continue;
        if (now - u->stamp > 120000000000ULL) {
            if (!u->inbound && u->fd >= 0) close(u->fd);
            memset(u, 0, sizeof(*u));
            continue;
        }
        if (u->inbound) continue;
        for (;;) {
            struct sockaddr_in from;
            socklen_t fl = sizeof(from);
            ssize_t n = recvfrom(u->fd, buf, sizeof(buf), 0, (struct sockaddr *)&from, &fl);
            if (n <= 0) break;
            if (fl >= sizeof(struct sockaddr_in)) {
                uint32_t gw_ip = (c->stack != NULL) ? aerovm_net_stack_get_gateway_ip(c->stack) : 0x0A000202U;
                uint32_t from_ip = ntohl(from.sin_addr.s_addr);
                if (from_ip == 0x7F000001U && u->remote_ip == gw_ip) from_ip = gw_ip;
                u->remote_ip = from_ip;
                u->remote_port = ntohs(from.sin_port);
                aerovm_net_stack_send_udp(c->stack, u->remote_ip, u->remote_port, u->guest_ip, u->guest_port, buf, (size_t)n);
                u->stamp = now;
            }
        }
    }
    if (!c->tcp) return;
    for (int i = 0; i < PN_MAX_TCP; ++i) {
        pn_tcp_t *t = &c->tcp[i];
        if (!t->used) continue;
        uint64_t idle_limit = (t->fin_sent && t->host_acked == t->host_seq) ? 15000000000ULL : 120000000000ULL;
        if (now - t->stamp > idle_limit) { pn_close_tcp(t); continue; }
        if (t->inbound && t->syn_sent && !t->established) {
            if (now - t->syn_stamp >= 200000000ULL) {
                if (t->syn_retries >= 10U) { pn_close_tcp(t); continue; }
                t->syn_retries++;
                t->syn_stamp = now;
                (void)aerovm_net_stack_send_arp_request(c->stack, t->guest_ip);
                aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port,
                                           t->guest_ip, t->guest_port, 0x02, t->host_iss, 0U, 65535U, NULL, 0U);
            }
            continue;
        }
        if (t->connecting) {
            if (t->fd < 0 || t->fd >= FD_SETSIZE) {
                aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port, t->guest_ip, t->guest_port, 0x14, t->host_iss, t->guest_next, 0, NULL, 0);
                pn_close_tcp(t);
                continue;
            }
            fd_set wfds, efds;
            FD_ZERO(&wfds); FD_ZERO(&efds); FD_SET(t->fd, &wfds); FD_SET(t->fd, &efds);
            struct timeval tv = {0, 0};
            if (select(t->fd + 1, NULL, &wfds, &efds, &tv) <= 0) continue;
            int err = 0; socklen_t el = sizeof(err);
            if (getsockopt(t->fd, SOL_SOCKET, SO_ERROR, &err, &el) < 0 || err != 0) {
                aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port, t->guest_ip, t->guest_port, 0x14, t->host_iss, t->guest_next, 0, NULL, 0);
                pn_close_tcp(t);
                continue;
            }
            t->connecting = false;
            t->established = true;
            aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port, t->guest_ip, t->guest_port, 0x12, t->host_iss, t->guest_next, 65535, NULL, 0);
            t->host_seq = t->host_iss + 1U;
            t->host_acked = t->host_iss + 1U;
            t->last_tx_ns = now;
        }
        if (!t->established) continue;
        if (t->fd >= 0) pn_tcp_flush(t);

        /* RTO retransmit if guest dropped an in-flight segment or FIN */
        if ((int32_t)(t->host_seq - t->host_acked) > 0 &&
            t->last_tx_ns != 0ULL && (now - t->last_tx_ns >= 250000000ULL)) {
            pn_retransmit_from_acked(c, t, 4U, now);
        }

        if (t->fd >= 0 && !t->eof_pending && pn_ensure_rx_ring(t)) {
            for (;;) {
                size_t free_fr = aerovm_net_stack_free_frames(c->stack);
                if (free_fr <= 4U) break;
                uint32_t in_flight = t->host_seq - t->host_acked;
                uint32_t ring_room = (PN_TCP_RX_CAP - 2048U > in_flight) ? ((PN_TCP_RX_CAP - 2048U) - in_flight) : 0U;
                uint32_t win_room = ((uint32_t)t->guest_window > in_flight) ? ((uint32_t)t->guest_window - in_flight) : 0U;
                /* RFC zero-window probe: send 1 byte after 250 ms if guest advertised window 0 */
                if (win_room == 0U && t->guest_window == 0U && in_flight == 0U &&
                    (now - t->last_tx_ns >= 250000000ULL) && ring_room > 0U) {
                    win_room = 1U;
                }
                if (win_room == 0U || ring_room == 0U) break;
                size_t max_bytes = (free_fr - 4U) * 1400U;
                if (max_bytes > 22400U) max_bytes = 22400U;
                if (max_bytes > (size_t)win_room) max_bytes = (size_t)win_room;
                if (max_bytes > (size_t)ring_room) max_bytes = (size_t)ring_room;
                ssize_t n = recv(t->fd, buf, max_bytes, MSG_PEEK);
                if (n > 0) {
                    size_t off = 0U;
                    while (off < (size_t)n) {
                        size_t step = (size_t)n - off;
                        if (step > 1400U) step = 1400U;
                        if (!aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port,
                                                       t->guest_ip, t->guest_port, 0x18U,
                                                       t->host_seq, t->guest_next, 65535U,
                                                       buf + off, step)) {
                            break;
                        }
                        for (size_t k = 0U; k < step; ++k) {
                            t->rx_ring[(t->host_seq + (uint32_t)k) & PN_TCP_RX_MASK] = buf[off + k];
                        }
                        t->host_seq += (uint32_t)step;
                        off += step;
                    }
                    if (off > 0U) {
                        ssize_t consumed = recv(t->fd, buf, off, 0);
                        (void)consumed;
                        t->stamp = now;
                        t->last_tx_ns = now;
                        if (off == (size_t)n) continue;
                    }
                    break;
                }
                if (n == 0) {
                    t->eof_pending = true;
                    close(t->fd);
                    t->fd = -1;
                } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port,
                                               t->guest_ip, t->guest_port, 0x14U,
                                               t->host_seq, t->guest_next, 0U, NULL, 0U);
                    pn_close_tcp(t);
                }
                break;
            }
        }

        if (t != NULL && t->used && t->eof_pending && !t->fin_sent) {
            if (aerovm_net_stack_free_frames(c->stack) > 2U) {
                if (aerovm_net_stack_send_tcp(c->stack, t->remote_ip, t->remote_port,
                                              t->guest_ip, t->guest_port, 0x11U,
                                              t->host_seq, t->guest_next, 65535U, NULL, 0U)) {
                    t->host_seq++;
                    t->fin_sent = true;
                    t->last_tx_ns = now;
                    if (t->fin_rcvd && t->host_acked == t->host_seq) {
                        pn_close_tcp(t);
                    }
                }
            }
        }
    }
}

static void pn_destroy(void *user) {
    pn_ctx_t *c = (pn_ctx_t *)user;
    if (!c || c->magic != PN_MAGIC) return;
    c->magic = 0U;
    for (int i = 0; i < PN_MAX_FWD; ++i) {
        if (c->fwd[i].used && c->fwd[i].fd >= 0) close(c->fwd[i].fd);
    }
    for (int i = 0; i < PN_MAX_UDP; ++i) {
        if (c->udp[i].used && !c->udp[i].inbound && c->udp[i].fd >= 0) close(c->udp[i].fd);
    }
    if (c->tcp) {
        for (int i = 0; i < PN_MAX_TCP; ++i) {
            if (c->tcp[i].used) pn_close_tcp(&c->tcp[i]);
        }
        free(c->tcp);
    }
    free(c);
}

bool aerovm_net_stack_attach_host_network(aerovm_net_stack_t *stack) {
    if (!stack) return false;
    pn_ctx_t *existing = (pn_ctx_t *)aerovm_net_stack_get_host_user_internal(stack);
    if (existing && existing->magic == PN_MAGIC) return true;
    pn_ctx_t *c = (pn_ctx_t *)calloc(1, sizeof(pn_ctx_t));
    if (!c) return false;
    c->magic = PN_MAGIC;
    c->stack = stack;
    c->next_synth_port = 40000U;
    for (int i = 0; i < PN_MAX_FWD; ++i) c->fwd[i].fd = -1;
    c->host.user = c;
    c->host.resolve_ipv4 = pn_resolve;
    c->host.udp_send = pn_udp_send;
    c->host.tcp_send = pn_tcp_send;
    c->host.poll = pn_poll;
    aerovm_net_stack_set_host(stack, &c->host);
    aerovm_net_stack_set_host_destroy_internal(stack, pn_destroy);
    return true;
}

bool aerovm_net_stack_add_hostfwd(aerovm_net_stack_t *stack, bool is_udp,
                                   uint32_t bind_ip, uint16_t host_port,
                                   uint32_t guest_ip, uint16_t guest_port,
                                   uint16_t *out_bound_port) {
    if (out_bound_port) *out_bound_port = 0U;
    if (!stack || guest_port == 0U) return false;
    if (!aerovm_net_stack_attach_host_network(stack)) return false;
    pn_ctx_t *c = (pn_ctx_t *)aerovm_net_stack_get_host_user_internal(stack);
    if (!c || c->magic != PN_MAGIC) return false;

    int slot = -1;
    for (int i = 0; i < PN_MAX_FWD; ++i) {
        if (!c->fwd[i].used) { slot = i; break; }
    }
    if (slot < 0) return false;

    int fd = socket(AF_INET, is_udp ? SOCK_DGRAM : SOCK_STREAM, 0);
    if (fd < 0) return false;
    int one = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(host_port);
    sa.sin_addr.s_addr = htonl(bind_ip);
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0 ||
        (!is_udp && listen(fd, 16) != 0)) {
        close(fd);
        return false;
    }
    socklen_t sl = sizeof(sa);
    if (getsockname(fd, (struct sockaddr *)&sa, &sl) == 0) host_port = ntohs(sa.sin_port);
    pn_nonblock(fd);

    c->fwd[slot].used = true;
    c->fwd[slot].is_udp = is_udp;
    c->fwd[slot].fd = fd;
    c->fwd[slot].bind_ip = bind_ip;
    c->fwd[slot].host_port = host_port;
    c->fwd[slot].guest_ip = guest_ip;
    c->fwd[slot].guest_port = guest_port;
    if (out_bound_port) *out_bound_port = host_port;
    return true;
}

static bool parse_ipv4_or_empty(const char *s, uint32_t default_ip, uint32_t *out_ip) {
    if (!s || *s == '\0' || strcmp(s, "*") == 0) { *out_ip = default_ip; return true; }
    if (strcmp(s, "localhost") == 0) { *out_ip = 0x7F000001U; return true; }
    struct in_addr ia;
    if (inet_pton(AF_INET, s, &ia) != 1) return false;
    *out_ip = ntohl(ia.s_addr);
    return true;
}

/* Accepts QEMU hostfwd syntax AND concise shorthands:
 *   - tcp::2222-:22  /  tcp:127.0.0.1:8080-10.0.2.15:80  /  udp::5353-:53
 *   - 2222:22        /  127.0.0.1:2222:22                /  udp:5353:53 */
bool aerovm_net_stack_parse_hostfwd(aerovm_net_stack_t *stack, const char *spec, uint16_t *out_bound_port) {
    if (!stack || !spec || !*spec) return false;
    char buf[256];
    snprintf(buf, sizeof(buf), "%s", spec);
    char *p = buf;
    bool is_udp = false;
    if (strncmp(p, "tcp:", 4) == 0) { is_udp = false; p += 4; }
    else if (strncmp(p, "udp:", 4) == 0) { is_udp = true; p += 4; }

    uint32_t bind_ip = 0U, guest_ip = 0U;
    unsigned long hport = 0UL, gport = 0UL;
    char *dash = strchr(p, '-');
    if (dash != NULL) {
        *dash = '\0';
        char *rhs = dash + 1;
        char *lcol = strrchr(p, ':');
        if (lcol) {
            *lcol = '\0';
            if (!parse_ipv4_or_empty(p, 0U, &bind_ip)) return false;
            hport = strtoul(lcol + 1, NULL, 10);
        } else {
            hport = strtoul(p, NULL, 10);
        }
        char *rcol = strrchr(rhs, ':');
        if (rcol) {
            *rcol = '\0';
            if (!parse_ipv4_or_empty(rhs, 0U, &guest_ip)) return false;
            gport = strtoul(rcol + 1, NULL, 10);
        } else {
            gport = strtoul(rhs, NULL, 10);
        }
    } else {
        /* Shorthand [BIND_IP:]HOST_PORT:GUEST_PORT */
        char *last_col = strrchr(p, ':');
        if (!last_col) return false;
        *last_col = '\0';
        gport = strtoul(last_col + 1, NULL, 10);
        char *first_col = strrchr(p, ':');
        if (first_col) {
            *first_col = '\0';
            if (!parse_ipv4_or_empty(p, 0U, &bind_ip)) return false;
            hport = strtoul(first_col + 1, NULL, 10);
        } else {
            hport = strtoul(p, NULL, 10);
        }
    }
    if (hport > 65535UL || gport == 0UL || gport > 65535UL) return false;
    return aerovm_net_stack_add_hostfwd(stack, is_udp, bind_ip, (uint16_t)hport,
                                         guest_ip, (uint16_t)gport, out_bound_port);
}

/* ============================================================================
 * Linux /dev/net/tun Raw L2 TAP Backend (aerovm_net_tap_create / destroy)
 * ========================================================================== */
typedef struct tap_ctx {
    aerovm_net_backend_t be;
    int fd;
    char ifname[32];
    uint8_t rx_buf[65536];
    size_t rx_len;
} tap_ctx_t;

#if defined(__linux__)
static bool tap_tx(void *user, const uint8_t *frame, size_t len) {
    tap_ctx_t *t = (tap_ctx_t *)user;
    if (!t || t->fd < 0 || len == 0U) return false;
    ssize_t n = write(t->fd, frame, len);
    return n == (ssize_t)len;
}
static void tap_poll(void *user) {
    tap_ctx_t *t = (tap_ctx_t *)user;
    if (!t || t->fd < 0 || t->rx_len > 0U) return;
    ssize_t n = read(t->fd, t->rx_buf, sizeof(t->rx_buf));
    if (n > 0) t->rx_len = (size_t)n;
}
static bool tap_has_rx(void *user) {
    tap_poll(user);
    tap_ctx_t *t = (tap_ctx_t *)user;
    return t && t->rx_len > 0U;
}
static size_t tap_poll_rx(void *user, uint8_t *buf, size_t cap) {
    tap_poll(user);
    tap_ctx_t *t = (tap_ctx_t *)user;
    if (!t || t->rx_len == 0U) return 0U;
    size_t n = t->rx_len <= cap ? t->rx_len : cap;
    memcpy(buf, t->rx_buf, n);
    t->rx_len = 0U;
    return n;
}
static void tap_reset(void *user) {
    tap_ctx_t *t = (tap_ctx_t *)user;
    if (t) t->rx_len = 0U;
}
static void tap_close_cb(void *user) {
    tap_ctx_t *t = (tap_ctx_t *)user;
    if (t && t->fd >= 0) { close(t->fd); t->fd = -1; }
}
#endif

aerovm_net_backend_t *aerovm_net_tap_create(const char *ifname, char *out_ifname, size_t out_cap) {
    if (out_ifname && out_cap > 0U) out_ifname[0] = '\0';
#if defined(__linux__)
    int fd = open("/dev/net/tun", O_RDWR);
    if (fd < 0) return NULL;
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    ifr.ifr_flags = (short)(IFF_TAP | IFF_NO_PI);
    if (ifname && *ifname) {
        snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", ifname);
    }
    if (ioctl(fd, TUNSETIFF, (void *)&ifr) < 0) {
        close(fd);
        return NULL;
    }
    (void)pn_nonblock(fd);
    tap_ctx_t *t = (tap_ctx_t *)calloc(1U, sizeof(*t));
    if (!t) { close(fd); return NULL; }
    t->fd = fd;
    snprintf(t->ifname, sizeof(t->ifname), "%s", ifr.ifr_name);
    if (out_ifname && out_cap > 0U) snprintf(out_ifname, out_cap, "%s", t->ifname);
    t->be.user = t;
    t->be.on_guest_tx = tap_tx;
    t->be.poll = tap_poll;
    t->be.has_rx = tap_has_rx;
    t->be.poll_rx = tap_poll_rx;
    t->be.reset = tap_reset;
    t->be.close = tap_close_cb;
    return &t->be;
#else
    (void)ifname;
    return NULL;
#endif
}

void aerovm_net_tap_destroy(aerovm_net_backend_t *backend) {
    if (!backend) return;
    tap_ctx_t *t = (tap_ctx_t *)backend->user;
    if (t) {
        if (t->fd >= 0) close(t->fd);
        free(t);
    }
}

#else /* _WIN32 */
bool aerovm_net_stack_attach_host_network(aerovm_net_stack_t *stack) { (void)stack; return false; }
bool aerovm_net_stack_add_hostfwd(aerovm_net_stack_t *stack, bool is_udp, uint32_t bind_ip,
                                   uint16_t host_port, uint32_t guest_ip, uint16_t guest_port,
                                   uint16_t *out_bound_port) {
    (void)stack; (void)is_udp; (void)bind_ip; (void)host_port; (void)guest_ip; (void)guest_port;
    if (out_bound_port) *out_bound_port = 0U;
    return false;
}
bool aerovm_net_stack_parse_hostfwd(aerovm_net_stack_t *stack, const char *spec, uint16_t *out_bound_port) {
    (void)stack; (void)spec;
    if (out_bound_port) *out_bound_port = 0U;
    return false;
}
aerovm_net_backend_t *aerovm_net_tap_create(const char *ifname, char *out_ifname, size_t out_cap) {
    (void)ifname; if (out_ifname && out_cap > 0U) out_ifname[0] = '\0';
    return NULL;
}
void aerovm_net_tap_destroy(aerovm_net_backend_t *backend) { (void)backend; }
#endif

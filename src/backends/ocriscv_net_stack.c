/* Pure-C user-mode network core: Ethernet/ARP/IPv4/ICMP echo/DHCP/DNS proxy and
 * bidirectional UDP/TCP host-forwarding hooks, usable as a VirtIO-net backend or standalone. */
#include "ocriscv_platform_internal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NS_QUEUE_FRAMES 128
#define NS_MAX_FRAME 1600
#define NS_ARP_CACHE 32
#define NS_MAX_DNS_NAME 255
#define NS_DHCP_LEASE 86400U
#define NS_ETH_HDR 14
#define NS_IP_HDR 20
#define NS_UDP_HDR 8

typedef struct ns_arp_entry { bool valid; uint32_t ip; uint8_t mac[6]; uint64_t stamp; } ns_arp_entry_t;
struct ocriscv_net_stack {
    ocriscv_net_host_t host;
    void (*host_destroy)(void *user);
    uint8_t mac[6], gateway_mac[6], guest_mac[6];
    bool has_guest_mac;
    uint32_t guest_ip, gateway_ip, subnet_mask, dns_ip;
    uint32_t ip_id;
    uint64_t ticks;
    ns_arp_entry_t arp[NS_ARP_CACHE];
    uint8_t queue[NS_QUEUE_FRAMES][NS_MAX_FRAME];
    uint16_t qlen[NS_QUEUE_FRAMES];
    int qhead, qcount;
    ocriscv_net_backend_t backend;
    uint64_t frames_in, frames_out, arp_rx, arp_tx, icmp_rx, icmp_tx, dhcp_rx, dhcp_tx, dns_rx, dns_tx, udp_rx, tcp_rx, dropped;
    bool closed;
};
static uint16_t ns_rd16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t ns_rd32(const uint8_t *p) { return ((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3]; }
static void ns_wr16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)(v>>8); p[1]=(uint8_t)v; }
static void ns_wr32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)(v>>24); p[1]=(uint8_t)(v>>16); p[2]=(uint8_t)(v>>8); p[3]=(uint8_t)v; }
static uint32_t ns_csum(const uint8_t *p, size_t len, uint32_t sum) {
    while (len >= 2) { sum += ((uint32_t)p[0] << 8) | p[1]; p += 2; len -= 2; }
    if (len) sum += (uint32_t)p[0] << 8;
    while (sum >> 16) sum = (sum & 0xFFFFU) + (sum >> 16);
    return sum;
}
static uint16_t ns_csum_final(uint32_t sum) { return (uint16_t)~sum & 0xFFFFU; }
static uint32_t ns_pseudo_sum(uint32_t src, uint32_t dst, uint8_t proto, size_t len) {
    uint8_t ph[12]; ns_wr32(ph, src); ns_wr32(ph + 4, dst); ph[8]=0; ph[9]=proto; ns_wr16(ph+10,(uint16_t)len);
    return ns_csum(ph, 12, 0);
}
static uint16_t ns_l4_csum(uint32_t src, uint32_t dst, uint8_t proto, const uint8_t *seg, size_t len) {
    return ns_csum_final(ns_csum(seg, len, ns_pseudo_sum(src, dst, proto, len)));
}
static void ns_mac_copy(uint8_t dst[6], const uint8_t src[6]) { memcpy(dst, src, 6); }
static void ns_mac_bcast(uint8_t dst[6]) { memset(dst, 0xFF, 6); }
static bool ns_enqueue(ocriscv_net_stack_t *s, const uint8_t *frame, size_t len) {
    if (!s || len == 0 || len > NS_MAX_FRAME) return false;
    if (s->qcount >= NS_QUEUE_FRAMES) { s->dropped++; return false; }
    int idx = (s->qhead + s->qcount) % NS_QUEUE_FRAMES;
    memcpy(s->queue[idx], frame, len); s->qlen[idx] = (uint16_t)len; s->qcount++; s->frames_out++;
    return true;
}
static void ns_arp_put(ocriscv_net_stack_t *s, uint32_t ip, const uint8_t mac[6]) {
    int slot = -1, oldest = 0;
    for (int i = 0; i < NS_ARP_CACHE; ++i) {
        if (s->arp[i].valid && s->arp[i].ip == ip) { slot = i; break; }
        if (!s->arp[i].valid && slot < 0) slot = i;
        if (s->arp[i].valid && s->arp[i].stamp < s->arp[oldest].stamp) oldest = i;
    }
    if (slot < 0) slot = oldest;
    s->arp[slot].valid = true; s->arp[slot].ip = ip; s->arp[slot].stamp = ++s->ticks;
    memcpy(s->arp[slot].mac, mac, 6);
}
static bool ns_arp_get(const ocriscv_net_stack_t *s, uint32_t ip, uint8_t out[6]) {
    if (ip == s->gateway_ip) { memcpy(out, s->gateway_mac, 6); return true; }
    for (int i = 0; i < NS_ARP_CACHE; ++i) {
        if (s->arp[i].valid && s->arp[i].ip == ip) { memcpy(out, s->arp[i].mac, 6); return true; }
    }
    if (ip == s->guest_ip && s->has_guest_mac) { memcpy(out, s->guest_mac, 6); return true; }
    return false;
}
static bool ns_build_eth_ip(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip, uint8_t proto, const uint8_t *payload, size_t plen,
                            uint8_t *out, size_t cap, size_t *out_len) {
    size_t total = NS_ETH_HDR + NS_IP_HDR + plen;
    if (plen > 65535 - NS_IP_HDR || total > cap) return false;
    uint8_t dst_mac[6];
    if (!ns_arp_get(s, dst_ip, dst_mac)) ns_mac_bcast(dst_mac);
    ns_mac_copy(out, dst_mac); ns_mac_copy(out + 6, s->mac);
    out[12] = 0x08; out[13] = 0x00;
    uint8_t *ip = out + NS_ETH_HDR;
    memset(ip, 0, NS_IP_HDR);
    ip[0] = 0x45; ip[1] = 0; ns_wr16(ip + 2, (uint16_t)(NS_IP_HDR + plen));
    ns_wr16(ip + 4, (uint16_t)(++s->ip_id)); ns_wr16(ip + 6, 0x4000);
    ip[8] = 64; ip[9] = proto; ns_wr32(ip + 12, src_ip); ns_wr32(ip + 16, dst_ip);
    ns_wr16(ip + 10, ns_csum_final(ns_csum(ip, NS_IP_HDR, 0)));
    if (plen) memcpy(ip + NS_IP_HDR, payload, plen);
    *out_len = total;
    return true;
}
static bool ns_send_udp(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip, uint16_t src_port, uint16_t dst_port,
                        const uint8_t *payload, size_t plen) {
    if (plen > 65535 - NS_IP_HDR - NS_UDP_HDR) return false;
    uint8_t seg[65535]; size_t slen = NS_UDP_HDR + plen;
    ns_wr16(seg, src_port); ns_wr16(seg + 2, dst_port); ns_wr16(seg + 4, (uint16_t)slen); ns_wr16(seg + 6, 0);
    if (plen) memcpy(seg + NS_UDP_HDR, payload, plen);
    uint16_t cs = ns_l4_csum(src_ip, dst_ip, 17, seg, slen); if (cs == 0) cs = 0xFFFF;
    ns_wr16(seg + 6, cs);
    uint8_t frame[NS_MAX_FRAME]; size_t flen = 0;
    if (!ns_build_eth_ip(s, src_ip, dst_ip, 17, seg, slen, frame, sizeof(frame), &flen)) return false;
    return ns_enqueue(s, frame, flen);
}
static bool ns_send_icmp(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip, uint8_t type, uint8_t code,
                         const uint8_t *data, size_t dlen) {
    uint8_t msg[NS_MAX_FRAME - NS_ETH_HDR - NS_IP_HDR];
    if (dlen + 8 > sizeof(msg)) return false;
    msg[0]=type; msg[1]=code; msg[2]=msg[3]=0; memcpy(msg+4, data, dlen);
    ns_wr16(msg + 2, ns_csum_final(ns_csum(msg, dlen + 8, 0)));
    uint8_t frame[NS_MAX_FRAME]; size_t flen = 0;
    if (!ns_build_eth_ip(s, src_ip, dst_ip, 1, msg, dlen + 8, frame, sizeof(frame), &flen)) return false;
    return ns_enqueue(s, frame, flen);
}
static bool ns_send_tcp_segment(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip, uint16_t src_port, uint16_t dst_port,
                                uint8_t flags, uint32_t seq, uint32_t ack, uint16_t window, const uint8_t *payload, size_t plen) {
    size_t slen = 20 + plen; if (slen > 65535 - NS_IP_HDR) return false;
    uint8_t seg[65535]; memset(seg, 0, 20);
    ns_wr16(seg, src_port); ns_wr16(seg + 2, dst_port); ns_wr32(seg + 4, seq); ns_wr32(seg + 8, ack);
    seg[12] = 0x50; seg[13] = flags; ns_wr16(seg + 14, window); ns_wr16(seg + 16, 0); ns_wr16(seg + 18, 0);
    if (plen) memcpy(seg + 20, payload, plen);
    ns_wr16(seg + 16, ns_l4_csum(src_ip, dst_ip, 6, seg, slen));
    uint8_t frame[NS_MAX_FRAME]; size_t flen = 0;
    if (!ns_build_eth_ip(s, src_ip, dst_ip, 6, seg, slen, frame, sizeof(frame), &flen)) return false;
    return ns_enqueue(s, frame, flen);
}
static bool ns_handle_arp(ocriscv_net_stack_t *s, const uint8_t *f, size_t len) {
    if (len < NS_ETH_HDR + 28) return false;
    const uint8_t *a = f + NS_ETH_HDR;
    if (ns_rd16(a) != 1 || a[4] != 6 || a[5] != 4 || ns_rd16(a + 2) != 0x0800) return false;
    uint16_t op = ns_rd16(a + 6);
    uint32_t spa = ns_rd32(a + 14), tpa = ns_rd32(a + 24);
    ns_arp_put(s, spa, a + 8);
    s->arp_rx++;
    if (op == 1 && (tpa == s->gateway_ip || tpa == s->dns_ip)) {
        uint8_t out[42]; memset(out, 0, sizeof(out));
        ns_mac_copy(out, a + 8); ns_mac_copy(out + 6, s->mac); out[12]=0x08; out[13]=0x06;
        uint8_t *r = out + 14; ns_wr16(r, 1); ns_wr16(r + 2, 0x0800); r[4]=6; r[5]=4; ns_wr16(r + 6, 2);
        ns_mac_copy(r + 8, s->mac); ns_wr32(r + 14, tpa); ns_mac_copy(r + 18, a + 8); ns_wr32(r + 24, spa);
        s->arp_tx++;
        return ns_enqueue(s, out, sizeof(out));
    }
    return true;
}
static bool ns_handle_icmp(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip, const uint8_t *d, size_t len) {
    (void)dst_ip;
    if (len < 8) return false;
    s->icmp_rx++;
    if (d[0] == 8 && d[1] == 0) {
        if (ns_csum_final(ns_csum(d, len, 0)) != 0) return false;
        uint8_t *reply = (uint8_t *)malloc(len); if (!reply) return false;
        memcpy(reply, d, len); reply[0] = 0; reply[1] = 0; reply[2] = reply[3] = 0;
        ns_wr16(reply + 2, ns_csum_final(ns_csum(reply, len, 0)));
        uint8_t frame[NS_MAX_FRAME]; size_t flen = 0;
        bool ok = ns_build_eth_ip(s, s->gateway_ip, src_ip, 1, reply, len, frame, sizeof(frame), &flen) && ns_enqueue(s, frame, flen);
        free(reply); if (ok) s->icmp_tx++;
        return ok;
    }
    return true;
}
static bool ns_dhcp_build_server_reply(ocriscv_net_stack_t *s, const uint8_t *req, size_t rlen, uint8_t msg_type, uint8_t *out, size_t cap, size_t *out_len) {
    if (rlen < 240 || cap < 300) return false;
    uint8_t *r = out; memset(r, 0, 300);
    r[0] = 2; r[1] = req[1]; r[2] = req[2]; r[3] = req[3];
    memcpy(r + 4, req + 4, 4); /* xid */
    uint16_t flags = ns_rd16(req + 10); ns_wr16(r + 10, flags);
    memcpy(r + 12, req + 12, 16); /* ciaddr/yiaddr/siaddr/giaddr */
    ns_wr32(r + 16, s->guest_ip);
    ns_wr32(r + 20, s->gateway_ip);
    memcpy(r + 28, req + 28, 16); /* chaddr */
    memcpy(r + 44, req + 44, 60); /* sname/file adaptive: copy up to 60 from request if present */
    uint8_t *o = r + 240; size_t maxo = 300 - 240;
    uint8_t opts[64]; size_t n = 0;
    opts[n++] = 53; opts[n++] = 1; opts[n++] = msg_type;
    opts[n++] = 54; opts[n++] = 4; ns_wr32(opts + n, s->gateway_ip); n += 4;
    opts[n++] = 51; opts[n++] = 4; ns_wr32(opts + n, NS_DHCP_LEASE); n += 4;
    opts[n++] = 1; opts[n++] = 4; ns_wr32(opts + n, s->subnet_mask); n += 4;
    opts[n++] = 3; opts[n++] = 4; ns_wr32(opts + n, s->gateway_ip); n += 4;
    opts[n++] = 6; opts[n++] = 4; ns_wr32(opts + n, s->dns_ip); n += 4;
    opts[n++] = 255;
    if (n > maxo) return false;
    memcpy(o, opts, n); ns_wr32(r + 236, 0x63825363U);
    *out_len = 300;
    return true;
}
static bool ns_handle_dhcp(ocriscv_net_stack_t *s, const uint8_t *udp, size_t ulen) {
    if (ulen < NS_UDP_HDR + 240) return false;
    const uint8_t *p = udp + NS_UDP_HDR; size_t plen = ulen - NS_UDP_HDR;
    if (ns_rd32(p + 236) != 0x63825363U) return false;
    uint8_t mtype = 0;
    for (size_t i = 240; i < plen; ) {
        uint8_t code = p[i++]; if (code == 255) break; if (code == 0) continue;
        if (i >= plen) break;
        uint8_t l = p[i++];
        if (i + l > plen) break;
        if (code == 53 && l == 1) mtype = p[i];
        i += l;
    }
    if (mtype != 1 && mtype != 3 && mtype != 7 && mtype != 8) return true;
    s->dhcp_rx++;
    ns_arp_put(s, s->guest_ip, p + 28);
    uint8_t reply[512]; size_t rlen = 0;
    uint8_t rtype = (mtype == 1) ? 2 : (mtype == 3 ? 5 : (mtype == 7 ? 7 : 6));
    if (!ns_dhcp_build_server_reply(s, p, plen, rtype, reply, sizeof(reply), &rlen)) return false;
    if (mtype == 8) return true; /* INFORM: no reply needed in this core */
    uint8_t seg[520]; ns_wr16(seg, 67); ns_wr16(seg + 2, 68); ns_wr16(seg + 4, (uint16_t)(NS_UDP_HDR + rlen)); ns_wr16(seg + 6, 0);
    memcpy(seg + NS_UDP_HDR, reply, rlen);
    uint16_t cs = ns_l4_csum(s->gateway_ip, 0xFFFFFFFFU, 17, seg, NS_UDP_HDR + rlen); if (!cs) cs = 0xFFFF; ns_wr16(seg + 6, cs);
    uint8_t frame[NS_MAX_FRAME]; size_t flen = 0;
    ns_mac_bcast(frame); ns_mac_copy(frame + 6, s->mac); frame[12]=0x08; frame[13]=0x00;
    uint8_t *ip = frame + NS_ETH_HDR; memset(ip, 0, NS_IP_HDR);
    ip[0]=0x45; ns_wr16(ip + 2, (uint16_t)(NS_IP_HDR + NS_UDP_HDR + rlen)); ns_wr16(ip + 4, (uint16_t)(++s->ip_id)); ip[8]=64; ip[9]=17;
    ns_wr32(ip + 12, s->gateway_ip); ns_wr32(ip + 16, 0xFFFFFFFFU);
    ns_wr16(ip + 10, ns_csum_final(ns_csum(ip, NS_IP_HDR, 0)));
    memcpy(ip + NS_IP_HDR, seg, NS_UDP_HDR + rlen); flen = NS_ETH_HDR + NS_IP_HDR + NS_UDP_HDR + rlen;
    if (ns_enqueue(s, frame, flen)) { s->dhcp_tx++; return true; }
    return false;
}
static size_t ns_dns_parse_name(const uint8_t *p, size_t len, size_t off, char *out, size_t cap) {
    size_t pos = off, w = 0;
    while (pos < len && p[pos]) {
        uint8_t l = p[pos++];
        if (l & 0xC0) return 0;
        if (pos + l > len || w + l + 2 >= cap) return 0;
        if (w) out[w++] = '.';
        memcpy(out + w, p + pos, l); w += l; pos += l;
    }
    if (pos >= len) return 0;
    out[w] = '\0';
    return pos - off + 1;
}
static bool ns_handle_dns(ocriscv_net_stack_t *s, uint32_t src_ip, uint16_t src_port, uint32_t dst_ip, uint16_t dst_port,
                          const uint8_t *dns, size_t dlen) {
    (void)dst_ip; (void)dst_port;
    if (dlen < 12) return false;
    s->dns_rx++;
    uint16_t id = ns_rd16(dns), flags = ns_rd16(dns + 2), qd = ns_rd16(dns + 4);
    if (qd != 1) return true;
    char name[NS_MAX_DNS_NAME + 1];
    size_t qn = ns_dns_parse_name(dns, dlen, 12, name, sizeof(name));
    if (!qn || 12 + qn + 4 > dlen) return true;
    const uint8_t *qtail = dns + 12 + qn; uint16_t qtype = ns_rd16(qtail), qclass = ns_rd16(qtail + 2);
    uint8_t resp[512]; memset(resp, 0, sizeof(resp));
    ns_wr16(resp, id); ns_wr16(resp + 2, 0x8180U | (flags & 0x0100U)); ns_wr16(resp + 4, 1);
    size_t qsec = qn + 4; memcpy(resp + 12, dns + 12, qsec);
    size_t pos = 12 + qsec; uint16_t an = 0;
    if ((qtype == 1 || qtype == 255) && qclass == 1 && s->host.resolve_ipv4) {
        uint32_t ip = 0;
        if (s->host.resolve_ipv4(s->host.user, name, &ip)) {
            if (pos + 16 <= sizeof(resp)) {
                resp[pos++] = 0xC0; resp[pos++] = 0x0C;
                ns_wr16(resp + pos, 1); pos += 2; ns_wr16(resp + pos, 1); pos += 2;
                ns_wr32(resp + pos, 60); pos += 4; ns_wr16(resp + pos, 4); pos += 2; ns_wr32(resp + pos, ip); pos += 4;
                an = 1;
            }
        } else ns_wr16(resp + 2, 0x8183U);
    }
    ns_wr16(resp + 6, an);
    if (ns_send_udp(s, s->dns_ip, src_ip, 53, src_port, resp, pos)) { s->dns_tx++; return true; }
    return false;
}
static bool ns_handle_udp(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip, const uint8_t *u, size_t len) {
    if (len < NS_UDP_HDR) return false;
    uint16_t sport = ns_rd16(u), dport = ns_rd16(u + 2), ulen = ns_rd16(u + 4);
    if (ulen < NS_UDP_HDR || ulen > len) return false;
    if (ns_rd16(u + 6) != 0 && ns_l4_csum(src_ip, dst_ip, 17, u, ulen) != 0) return false;
    const uint8_t *payload = u + NS_UDP_HDR; size_t plen = ulen - NS_UDP_HDR;
    s->udp_rx++;
    if (sport == 68 && dport == 67) return ns_handle_dhcp(s, u, ulen);
    if (dport == 53 && (dst_ip == s->dns_ip || dst_ip == s->gateway_ip)) return ns_handle_dns(s, src_ip, sport, dst_ip, dport, payload, plen);
    if (s->host.udp_send) {
        s->host.udp_send(s->host.user, src_ip, sport, dst_ip, dport, payload, plen);
        return true;
    }
    return true;
}
static bool ns_handle_tcp(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip, const uint8_t *t, size_t len) {
    if (len < 20) return false;
    uint8_t doff = (uint8_t)((t[12] >> 4) * 4);
    if (doff < 20 || doff > len) return false;
    uint16_t sport = ns_rd16(t), dport = ns_rd16(t + 2);
    if (ns_l4_csum(src_ip, dst_ip, 6, t, len) != 0) return false;
    uint32_t seq = ns_rd32(t + 4), ack = ns_rd32(t + 8); uint16_t win = ns_rd16(t + 14);
    s->tcp_rx++;
    if (s->host.tcp_send)
        s->host.tcp_send(s->host.user, src_ip, sport, dst_ip, dport, t[13], seq, ack, win, t + doff, len - doff);
    return true;
}
static bool ns_handle_ipv4(ocriscv_net_stack_t *s, const uint8_t *f, size_t len) {
    if (len < NS_ETH_HDR + NS_IP_HDR) return false;
    const uint8_t *ip = f + NS_ETH_HDR;
    if ((ip[0] >> 4) != 4) return false;
    size_t ihl = (size_t)(ip[0] & 0x0F) * 4U;
    if (ihl < 20 || NS_ETH_HDR + ihl > len) return false;
    if (ns_csum_final(ns_csum(ip, ihl, 0)) != 0) return false;
    uint16_t total = ns_rd16(ip + 2);
    if ((size_t)total < ihl || NS_ETH_HDR + (size_t)total > len) return false;
    if (ns_rd16(ip + 6) & 0x1FFFU) return true; /* fragments ignored in compact core */
    uint8_t proto = ip[9];
    uint32_t src = ns_rd32(ip + 12), dst = ns_rd32(ip + 16);
    if (src != 0U) ns_arp_put(s, src, f + 6);
    const uint8_t *l4 = ip + ihl; size_t l4len = total - ihl;
    if (proto == 1) return ns_handle_icmp(s, src, dst, l4, l4len);
    if (proto == 17) return ns_handle_udp(s, src, dst, l4, l4len);
    if (proto == 6) return ns_handle_tcp(s, src, dst, l4, l4len);
    return true;
}
static bool ns_backend_tx(void *user, const uint8_t *frame, size_t len) {
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)user;
    return ocriscv_net_stack_handle_frame(s, frame, len) > 0;
}
static void ns_backend_poll(void *user) { ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)user; if (s && s->host.poll) s->host.poll(s->host.user); }
static bool ns_backend_has_rx(void *user) { ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)user; return s && s->qcount > 0; }
static size_t ns_backend_poll_rx(void *user, uint8_t *buf, size_t cap) { return ocriscv_net_stack_pop_frame((ocriscv_net_stack_t *)user, buf, cap); }
static void ns_backend_reset(void *user) { ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)user; if (s) { s->qhead = 0; s->qcount = 0; } }
static ocriscv_net_backend_t *ns_backend_get(ocriscv_net_stack_t *s) {
    if (!s) return NULL;
    s->backend.user = s; s->backend.on_guest_tx = ns_backend_tx; s->backend.poll = ns_backend_poll;
    s->backend.has_rx = ns_backend_has_rx; s->backend.poll_rx = ns_backend_poll_rx;
    s->backend.reset = ns_backend_reset; s->backend.close = NULL;
    return &s->backend;
}
ocriscv_net_stack_t *ocriscv_net_stack_create(ocriscv_net_host_t *host, const uint8_t mac[6]) {
    ocriscv_net_stack_t *s = (ocriscv_net_stack_t *)calloc(1, sizeof(*s));
    if (!s) return NULL;
    if (host) s->host = *host;
    static const uint8_t defmac[6] = {0x52,0x54,0x00,0x12,0x34,0x56};
    static const uint8_t defgw[6] = {0x52,0x54,0x00,0x12,0x35,0x02};
    if (mac) memcpy(s->mac, mac, 6); else memcpy(s->mac, defgw, 6);
    memcpy(s->gateway_mac, defgw, 6);
    memcpy(s->guest_mac, defmac, 6);
    s->has_guest_mac = true;
    s->guest_ip = 0x0A00020FU; s->gateway_ip = 0x0A000202U; s->subnet_mask = 0xFFFFFF00U; s->dns_ip = s->gateway_ip;
    ns_backend_get(s);
    return s;
}
void ocriscv_net_stack_destroy(ocriscv_net_stack_t *s) {
    if (!s) return;
    if (s->host_destroy && s->host.user) {
        s->host_destroy(s->host.user);
        s->host.user = NULL;
    }
    free(s);
}
void ocriscv_net_stack_set_host(ocriscv_net_stack_t *s, ocriscv_net_host_t *host) {
    if (!s) return;
    if (s->host_destroy && s->host.user && (!host || host->user != s->host.user)) {
        s->host_destroy(s->host.user);
        s->host_destroy = NULL;
    }
    if (host) s->host = *host;
    else memset(&s->host, 0, sizeof(s->host));
}
void ocriscv_net_stack_set_host_destroy_internal(ocriscv_net_stack_t *s, void (*fn)(void *user)) {
    if (s) s->host_destroy = fn;
}
void *ocriscv_net_stack_get_host_user_internal(const ocriscv_net_stack_t *s) {
    return s ? s->host.user : NULL;
}
uint32_t ocriscv_net_stack_get_guest_ip(const ocriscv_net_stack_t *s) { return s ? s->guest_ip : 0U; }
uint32_t ocriscv_net_stack_get_gateway_ip(const ocriscv_net_stack_t *s) { return s ? s->gateway_ip : 0U; }
size_t ocriscv_net_stack_free_frames(const ocriscv_net_stack_t *s) {
    if (!s || s->qcount >= NS_QUEUE_FRAMES) return 0U;
    return (size_t)(NS_QUEUE_FRAMES - s->qcount);
}
bool ocriscv_net_stack_send_arp_request(ocriscv_net_stack_t *s, uint32_t target_ip) {
    if (!s) return false;
    uint8_t out[42]; memset(out, 0, sizeof(out));
    ns_mac_bcast(out); ns_mac_copy(out + 6, s->mac); out[12] = 0x08; out[13] = 0x06;
    uint8_t *r = out + 14; ns_wr16(r, 1); ns_wr16(r + 2, 0x0800); r[4] = 6; r[5] = 4; ns_wr16(r + 6, 1);
    ns_mac_copy(r + 8, s->mac); ns_wr32(r + 14, s->gateway_ip);
    memset(r + 18, 0, 6); ns_wr32(r + 24, target_ip);
    s->arp_tx++;
    return ns_enqueue(s, out, sizeof(out));
}
void ocriscv_net_stack_config(ocriscv_net_stack_t *s, uint32_t guest_ip, uint32_t gateway_ip, uint32_t mask, uint32_t dns_ip) {
    if (!s) return;
    s->guest_ip = guest_ip; s->gateway_ip = gateway_ip; s->subnet_mask = mask; s->dns_ip = dns_ip ? dns_ip : gateway_ip;
}
void ocriscv_net_stack_set_macs(ocriscv_net_stack_t *s, const uint8_t guest_mac[6], const uint8_t gateway_mac[6]) {
    if (!s) return;
    if (guest_mac) { memcpy(s->guest_mac, guest_mac, 6); s->has_guest_mac = true; }
    if (gateway_mac) { memcpy(s->mac, gateway_mac, 6); memcpy(s->gateway_mac, gateway_mac, 6); }
}
void ocriscv_net_stack_get_mac(const ocriscv_net_stack_t *s, uint8_t out[6]) { if (s && out) memcpy(out, s->mac, 6); }
ocriscv_net_backend_t *ocriscv_net_stack_backend(ocriscv_net_stack_t *s) { return ns_backend_get(s); }
size_t ocriscv_net_stack_handle_frame(ocriscv_net_stack_t *s, const uint8_t *frame, size_t len) {
    if (!s || !frame || len < NS_ETH_HDR) return 0;
    s->frames_in++;
    uint16_t type = ns_rd16(frame + 12);
    if (type == 0x0806) { ns_handle_arp(s, frame, len); return len; }
    if (type == 0x0800) { ns_handle_ipv4(s, frame, len); return len; }
    return 0;
}
bool ocriscv_net_stack_has_frame(const ocriscv_net_stack_t *s) { return s && s->qcount > 0; }
size_t ocriscv_net_stack_pop_frame(ocriscv_net_stack_t *s, uint8_t *buf, size_t cap) {
    if (!s || !buf || s->qcount == 0) return 0;
    size_t n = s->qlen[s->qhead];
    if (n > cap) { s->qhead = (s->qhead + 1) % NS_QUEUE_FRAMES; s->qcount--; s->dropped++; return 0; }
    memcpy(buf, s->queue[s->qhead], n);
    s->qhead = (s->qhead + 1) % NS_QUEUE_FRAMES; s->qcount--;
    return n;
}
bool ocriscv_net_stack_send_udp(ocriscv_net_stack_t *s, uint32_t src_ip, uint16_t src_port,
                                uint32_t dst_ip, uint16_t dst_port, const uint8_t *data, size_t len) {
    return ns_send_udp(s, src_ip, dst_ip, src_port, dst_port, data, len);
}
bool ocriscv_net_stack_send_tcp(ocriscv_net_stack_t *s, uint32_t src_ip, uint16_t src_port,
                                uint32_t dst_ip, uint16_t dst_port, uint8_t flags, uint32_t seq, uint32_t ack,
                                uint16_t window, const uint8_t *data, size_t len) {
    return ns_send_tcp_segment(s, src_ip, dst_ip, src_port, dst_port, flags, seq, ack, window, data, len);
}
bool ocriscv_net_stack_send_icmp_echo_reply(ocriscv_net_stack_t *s, uint32_t src_ip, uint32_t dst_ip,
                                            uint16_t id, uint16_t seq, const uint8_t *data, size_t len) {
    uint8_t *msg = (uint8_t *)malloc(len + 8); if (!msg) return false;
    msg[0]=0; msg[1]=0; msg[2]=msg[3]=0; ns_wr16(msg + 4, id); ns_wr16(msg + 6, seq); if (len) memcpy(msg + 8, data, len);
    bool ok = ns_send_icmp(s, src_ip, dst_ip, 0, 0, msg, len + 8); free(msg); return ok;
}
void ocriscv_net_stack_get_stats(const ocriscv_net_stack_t *s, ocriscv_net_stack_stats_t *out) {
    if (!s || !out) return;
    memset(out, 0, sizeof(*out));
    out->frames_in=s->frames_in; out->frames_out=s->frames_out; out->arp_rx=s->arp_rx; out->arp_tx=s->arp_tx;
    out->icmp_rx=s->icmp_rx; out->icmp_tx=s->icmp_tx; out->dhcp_rx=s->dhcp_rx; out->dhcp_tx=s->dhcp_tx;
    out->dns_rx=s->dns_rx; out->dns_tx=s->dns_tx; out->udp_rx=s->udp_rx; out->tcp_rx=s->tcp_rx; out->dropped=s->dropped;
}

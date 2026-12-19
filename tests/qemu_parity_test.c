/*
 * Automated integration test suite for OC-RISC-V's QEMU-replacement feature set:
 *   1. Host directory passthrough: In-process VirtIO-FS (ID 26, FUSE 7.31) &
 *      VirtIO-9P (ID 9, 9P2000.L), including FDT emission & path-traversal sandboxing.
 *   2. Inbound TCP & UDP host port forwarding (hostfwd) through VirtIO-Net.
 *   3. GDB Remote Serial Protocol (RSP) stub (--gdb / -s -S): target.xml, GPR/FPR/CSR
 *      read/write, virtual/physical memory read/write + JIT SMC invalidation,
 *      Z0 breakpoints, exact 1-instruction single-step with JIT enabled, and continue.
 *   4. Built-in RFB 3.8 VNC display/input server + dynamic dlopen SDL2 frontend
 *      (when built without -DOCRISCV_MINIMAL).
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "ocriscv.h"

#include <arpa/inet.h>
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

static void wr16_le(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void wr64_le(uint8_t *p, uint64_t v) { wr32_le(p, (uint32_t)v); wr32_le(p + 4, (uint32_t)(v >> 32)); }
static uint16_t rd16_le(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t rd32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64_le(const uint8_t *p) { return (uint64_t)rd32_le(p) | ((uint64_t)rd32_le(p + 4) << 32); }
static void wr16_be(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void wr32_be(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
static uint16_t rd16_be(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t rd32_be(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

/* Helper to drive a VirtIO-MMIO v2 split virtqueue request/response in guest RAM */
static void vq_init_mmio(ocriscv_machine_t *m, uint64_t mmio_base, uint32_t qidx,
                         uint64_t desc_pa, uint64_t avail_pa, uint64_t used_pa) {
    ocriscv_ram_zero(m, desc_pa, 0x3000U);
    ocriscv_machine_mmio_write(m, mmio_base + 0x070, 4, 0);
    ocriscv_machine_mmio_write(m, mmio_base + 0x070, 4, 1 | 2);
    ocriscv_machine_mmio_write(m, mmio_base + 0x014, 4, 1);
    ocriscv_machine_mmio_write(m, mmio_base + 0x024, 4, 1);
    ocriscv_machine_mmio_write(m, mmio_base + 0x020, 4, 1);
    ocriscv_machine_mmio_write(m, mmio_base + 0x070, 4, 1 | 2 | 8);
    ocriscv_machine_mmio_write(m, mmio_base + 0x030, 4, qidx);
    ocriscv_machine_mmio_write(m, mmio_base + 0x038, 4, 16);
    ocriscv_machine_mmio_write(m, mmio_base + 0x080, 4, (uint32_t)desc_pa);
    ocriscv_machine_mmio_write(m, mmio_base + 0x084, 4, (uint32_t)(desc_pa >> 32));
    ocriscv_machine_mmio_write(m, mmio_base + 0x090, 4, (uint32_t)avail_pa);
    ocriscv_machine_mmio_write(m, mmio_base + 0x094, 4, (uint32_t)(avail_pa >> 32));
    ocriscv_machine_mmio_write(m, mmio_base + 0x0A0, 4, (uint32_t)used_pa);
    ocriscv_machine_mmio_write(m, mmio_base + 0x0A4, 4, (uint32_t)(used_pa >> 32));
    ocriscv_machine_mmio_write(m, mmio_base + 0x044, 4, 1);
    ocriscv_machine_mmio_write(m, mmio_base + 0x070, 4, 1 | 2 | 4 | 8);
}

static uint32_t vq_submit_sync(ocriscv_machine_t *m, uint64_t mmio_base, uint32_t qidx,
                               uint64_t desc_pa, uint64_t avail_pa, uint64_t used_pa,
                               uint16_t *io_avail_idx,
                               const void *req, uint32_t req_len,
                               void *resp, uint32_t resp_cap) {
    uint64_t req_pa = desc_pa + 0x4000ULL;
    uint64_t resp_pa = desc_pa + 0x8000ULL;
    ocriscv_ram_write(m, req_pa, req, req_len);
    ocriscv_ram_zero(m, resp_pa, resp_cap);

    uint8_t d0[16], d1[16];
    wr64_le(d0 + 0, req_pa);  wr32_le(d0 + 8, req_len);  wr16_le(d0 + 12, 1U); wr16_le(d0 + 14, 1U);
    wr64_le(d1 + 0, resp_pa); wr32_le(d1 + 8, resp_cap); wr16_le(d1 + 12, 2U); wr16_le(d1 + 14, 0U);
    ocriscv_ram_write(m, desc_pa + 0, d0, 16);
    ocriscv_ram_write(m, desc_pa + 16, d1, 16);

    uint16_t slot = (*io_avail_idx) % 16U;
    uint8_t head_b[2], idx_b[2];
    wr16_le(head_b, 0U);
    ocriscv_ram_write(m, avail_pa + 4ULL + (uint64_t)slot * 2ULL, head_b, 2);
    (*io_avail_idx)++;
    wr16_le(idx_b, *io_avail_idx);
    ocriscv_ram_write(m, avail_pa + 2ULL, idx_b, 2);

    ocriscv_machine_mmio_write(m, mmio_base + 0x050, 4, qidx);

    uint8_t u_elem[8];
    ocriscv_ram_read(m, used_pa + 4ULL + (uint64_t)slot * 8ULL, u_elem, 8);
    uint32_t wlen = rd32_le(u_elem + 4);
    if (wlen > resp_cap) wlen = resp_cap;
    ocriscv_ram_read(m, resp_pa, resp, wlen);
    return wlen;
}

/* ============================================================================
 * 1. Test In-Process VirtIO-FS (FUSE 7.31) & VirtIO-9P (9P2000.L) + Sandbox
 * ========================================================================== */
static void test_virtio_fs_and_9p(void) {
    char dir_tmpl[] = "/tmp/ocriscv_fs_test_XXXXXX";
    char *dir = mkdtemp(dir_tmpl);
    assert(dir != NULL);

    char seed_path[512];
    snprintf(seed_path, sizeof(seed_path), "%s/hello.txt", dir);
    FILE *sf = fopen(seed_path, "wb");
    assert(sf != NULL);
    fwrite("Host-to-Guest-OK!", 1, 17, sf);
    fclose(sf);

    ocriscv_machine_t *m = ocriscv_create(0x80000000ULL, 16ULL * 1024ULL * 1024ULL, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    assert(m && plic);

    ocriscv_virtio_fs_t *vfs = ocriscv_virtio_fs_create(
        m, plic, OCRISCV_VIRTIO_FS_BASE_IRQ, OCRISCV_VIRTIO_FS_BASE_ADDR, dir, "myfs", false);
    ocriscv_virtio_9p_t *p9 = ocriscv_virtio_9p_create(
        m, plic, OCRISCV_VIRTIO_9P_BASE_IRQ, OCRISCV_VIRTIO_9P_BASE_ADDR, dir, "my9p", false);
    assert(vfs && p9);
    assert(ocriscv_machine_add_device(m, ocriscv_virtio_fs_device(vfs)));
    assert(ocriscv_machine_add_device(m, ocriscv_virtio_9p_device(p9)));

    /* Verify FDT auto-emission emits both virtio_mmio@10015000 and virtio_mmio@10019000 */
    ocriscv_fdt_config_t fcfg;
    memset(&fcfg, 0, sizeof(fcfg));
    fcfg.ram_base = 0x80000000ULL;
    fcfg.ram_size = 16ULL * 1024ULL * 1024ULL;
    fcfg.num_harts = 1U;
    size_t dtb_len = 0U;
    uint8_t *dtb = ocriscv_fdt_build_for_machine(m, &fcfg, &dtb_len);
    assert(dtb != NULL && dtb_len > 256U);
    bool found_fs_node = false, found_9p_node = false;
    for (size_t i = 0; i + 24 < dtb_len; ++i) {
        if (memcmp(dtb + i, "virtio_mmio@10015000", 20) == 0) found_fs_node = true;
        if (memcmp(dtb + i, "virtio_mmio@10019000", 20) == 0) found_9p_node = true;
    }
    free(dtb);
    assert(found_fs_node && found_9p_node);

    /* Check Device IDs & tags */
    uint64_t id_fs = 0, id_9p = 0;
    ocriscv_machine_mmio_read(m, OCRISCV_VIRTIO_FS_BASE_ADDR + 0x008, 4, &id_fs);
    ocriscv_machine_mmio_read(m, OCRISCV_VIRTIO_9P_BASE_ADDR + 0x008, 4, &id_9p);
    assert(id_fs == 26ULL && id_9p == 9ULL);

    /* --- Drive VirtIO-FS (Queue 1 = request queue) --- */
    uint64_t fs_qbase = 0x80100000ULL;
    uint16_t fs_avail = 0U;
    vq_init_mmio(m, OCRISCV_VIRTIO_FS_BASE_ADDR, 1U, fs_qbase, fs_qbase + 0x1000ULL, fs_qbase + 0x2000ULL);

    uint8_t req[512], resp[1024];
    /* FUSE_INIT (opcode 26) */
    memset(req, 0, 56);
    wr32_le(req + 0, 56); wr32_le(req + 4, 26); wr64_le(req + 8, 1); wr64_le(req + 16, 1);
    wr32_le(req + 40, 7); wr32_le(req + 44, 31); wr32_le(req + 48, 65536);
    uint32_t rl = vq_submit_sync(m, OCRISCV_VIRTIO_FS_BASE_ADDR, 1U, fs_qbase, fs_qbase + 0x1000ULL,
                                 fs_qbase + 0x2000ULL, &fs_avail, req, 56, resp, sizeof(resp));
    assert(rl == 80U && (int32_t)rd32_le(resp + 4) == 0 && rd32_le(resp + 16) == 7U);

    /* FUSE_LOOKUP (opcode 1) for "hello.txt" */
    memset(req, 0, 64);
    memcpy(req + 40, "hello.txt", 10);
    wr32_le(req + 0, 50); wr32_le(req + 4, 1); wr64_le(req + 8, 2); wr64_le(req + 16, 1);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_FS_BASE_ADDR, 1U, fs_qbase, fs_qbase + 0x1000ULL,
                        fs_qbase + 0x2000ULL, &fs_avail, req, 50, resp, sizeof(resp));
    assert(rl == 144U && (int32_t)rd32_le(resp + 4) == 0);
    uint64_t hello_nid = rd64_le(resp + 16);
    assert(hello_nid >= 2ULL);

    /* FUSE_OPEN (opcode 14) + FUSE_READ (opcode 15) */
    memset(req, 0, 48);
    wr32_le(req + 0, 48); wr32_le(req + 4, 14); wr64_le(req + 8, 3); wr64_le(req + 16, hello_nid);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_FS_BASE_ADDR, 1U, fs_qbase, fs_qbase + 0x1000ULL,
                        fs_qbase + 0x2000ULL, &fs_avail, req, 48, resp, sizeof(resp));
    assert(rl == 32U && (int32_t)rd32_le(resp + 4) == 0);
    uint64_t fh = rd64_le(resp + 16);

    memset(req, 0, 80);
    wr32_le(req + 0, 80); wr32_le(req + 4, 15); wr64_le(req + 8, 4); wr64_le(req + 16, hello_nid);
    wr64_le(req + 40, fh); wr64_le(req + 48, 0); wr32_le(req + 56, 64);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_FS_BASE_ADDR, 1U, fs_qbase, fs_qbase + 0x1000ULL,
                        fs_qbase + 0x2000ULL, &fs_avail, req, 80, resp, sizeof(resp));
    assert(rl == 16U + 17U && memcmp(resp + 16, "Host-to-Guest-OK!", 17) == 0);

    /* FUSE_CREATE (opcode 35) + FUSE_WRITE (opcode 16) from guest -> verify host file */
    memset(req, 0, 80);
    wr32_le(req + 0, 56 + 13); wr32_le(req + 4, 35); wr64_le(req + 8, 5); wr64_le(req + 16, 1);
    wr32_le(req + 40, 02); wr32_le(req + 44, 0644);
    memcpy(req + 56, "from_vfs.txt", 13);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_FS_BASE_ADDR, 1U, fs_qbase, fs_qbase + 0x1000ULL,
                        fs_qbase + 0x2000ULL, &fs_avail, req, 69, resp, sizeof(resp));
    assert(rl == 160U && (int32_t)rd32_le(resp + 4) == 0);
    uint64_t w_nid = rd64_le(resp + 16);
    uint64_t w_fh = rd64_le(resp + 16 + 128);

    memset(req, 0, 128);
    wr32_le(req + 0, 80 + 12); wr32_le(req + 4, 16); wr64_le(req + 8, 6); wr64_le(req + 16, w_nid);
    wr64_le(req + 40, w_fh); wr64_le(req + 48, 0); wr32_le(req + 56, 12);
    memcpy(req + 80, "VirtIOFS-Win", 12);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_FS_BASE_ADDR, 1U, fs_qbase, fs_qbase + 0x1000ULL,
                        fs_qbase + 0x2000ULL, &fs_avail, req, 92, resp, sizeof(resp));
    assert(rl == 24U && rd32_le(resp + 16) == 12U);

    /* Path-traversal sandbox check: FUSE_CREATE with "../escape" MUST fail with -EACCES (-13) */
    memset(req, 0, 80);
    wr32_le(req + 0, 56 + 10); wr32_le(req + 4, 35); wr64_le(req + 8, 7); wr64_le(req + 16, 1);
    wr32_le(req + 40, 02); wr32_le(req + 44, 0644);
    memcpy(req + 56, "../escape", 10);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_FS_BASE_ADDR, 1U, fs_qbase, fs_qbase + 0x1000ULL,
                        fs_qbase + 0x2000ULL, &fs_avail, req, 66, resp, sizeof(resp));
    assert(rl == 16U && (int32_t)rd32_le(resp + 4) < 0);

    /* --- Drive VirtIO-9P (Queue 0) --- */
    uint64_t p9_qbase = 0x80200000ULL;
    uint16_t p9_avail = 0U;
    vq_init_mmio(m, OCRISCV_VIRTIO_9P_BASE_ADDR, 0U, p9_qbase, p9_qbase + 0x1000ULL, p9_qbase + 0x2000ULL);

    /* Tversion (100) */
    wr32_le(req + 0, 21); req[4] = 100; wr16_le(req + 5, 0xFFFFU);
    wr32_le(req + 7, 65536); wr16_le(req + 11, 8); memcpy(req + 13, "9P2000.L", 8);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_9P_BASE_ADDR, 0U, p9_qbase, p9_qbase + 0x1000ULL,
                        p9_qbase + 0x2000ULL, &p9_avail, req, 21, resp, sizeof(resp));
    assert(rl >= 21U && resp[4] == 101U);

    /* Tattach (104) fid=1 */
    memset(req, 0, 32);
    wr32_le(req + 0, 23); req[4] = 104; wr16_le(req + 5, 1);
    wr32_le(req + 7, 1); wr32_le(req + 11, 0xFFFFFFFFU);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_9P_BASE_ADDR, 0U, p9_qbase, p9_qbase + 0x1000ULL,
                        p9_qbase + 0x2000ULL, &p9_avail, req, 23, resp, sizeof(resp));
    assert(rl == 20U && resp[4] == 105U);

    /* Twalk (110) fid=1 -> newfid=2 "from_vfs.txt" + Tlopen (12) + Tread (116) */
    wr32_le(req + 0, 31); req[4] = 110; wr16_le(req + 5, 2);
    wr32_le(req + 7, 1); wr32_le(req + 11, 2); wr16_le(req + 15, 1);
    wr16_le(req + 17, 12); memcpy(req + 19, "from_vfs.txt", 12);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_9P_BASE_ADDR, 0U, p9_qbase, p9_qbase + 0x1000ULL,
                        p9_qbase + 0x2000ULL, &p9_avail, req, 31, resp, sizeof(resp));
    assert(rl == 22U && resp[4] == 111U && rd16_le(resp + 7) == 1U);

    wr32_le(req + 0, 15); req[4] = 12; wr16_le(req + 5, 3);
    wr32_le(req + 7, 2); wr32_le(req + 11, 0);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_9P_BASE_ADDR, 0U, p9_qbase, p9_qbase + 0x1000ULL,
                        p9_qbase + 0x2000ULL, &p9_avail, req, 15, resp, sizeof(resp));
    assert(rl == 24U && resp[4] == 13U);

    wr32_le(req + 0, 23); req[4] = 116; wr16_le(req + 5, 4);
    wr32_le(req + 7, 2); wr64_le(req + 11, 0); wr32_le(req + 19, 64);
    rl = vq_submit_sync(m, OCRISCV_VIRTIO_9P_BASE_ADDR, 0U, p9_qbase, p9_qbase + 0x1000ULL,
                        p9_qbase + 0x2000ULL, &p9_avail, req, 23, resp, sizeof(resp));
    assert(rl == 11U + 12U && resp[4] == 117U && memcmp(resp + 11, "VirtIOFS-Win", 12) == 0);

    ocriscv_virtio_9p_destroy(p9);
    ocriscv_virtio_fs_destroy(vfs);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);

    char created_path[512];
    snprintf(created_path, sizeof(created_path), "%s/from_vfs.txt", dir);
    unlink(created_path);
    unlink(seed_path);
    rmdir(dir);
}

/* ============================================================================
 * 2. Test Inbound TCP & UDP hostfwd Port Forwarding
 * ========================================================================== */
static uint16_t ip_csum(const uint8_t *p, size_t len, uint32_t sum) {
    while (len >= 2U) { sum += ((uint32_t)p[0] << 8) | p[1]; p += 2; len -= 2U; }
    if (len) sum += (uint32_t)p[0] << 8;
    while (sum >> 16) sum = (sum & 0xFFFFU) + (sum >> 16);
    return (uint16_t)(~sum & 0xFFFFU);
}

static size_t build_guest_l4_frame(uint8_t *out, uint8_t proto, uint32_t sip, uint32_t dip,
                                   const uint8_t *l4, size_t l4_len) {
    static const uint8_t gw_mac[6] = {0x52, 0x54, 0x00, 0x12, 0x35, 0x02};
    static const uint8_t g_mac[6]  = {0x52, 0x54, 0x00, 0x12, 0x34, 0x56};
    memcpy(out + 0, gw_mac, 6);
    memcpy(out + 6, g_mac, 6);
    out[12] = 0x08; out[13] = 0x00;
    uint8_t *ip = out + 14;
    memset(ip, 0, 20);
    ip[0] = 0x45;
    wr16_be(ip + 2, (uint16_t)(20U + l4_len));
    ip[8] = 64; ip[9] = proto;
    wr32_be(ip + 12, sip);
    wr32_be(ip + 16, dip);
    wr16_be(ip + 10, ip_csum(ip, 20, 0));
    memcpy(ip + 20, l4, l4_len);
    return 34U + l4_len;
}

static void test_inbound_hostfwd(void) {
    static const uint8_t g_mac[6] = {0x52, 0x54, 0x00, 0x12, 0x34, 0x56};
    ocriscv_net_stack_t *ns = ocriscv_net_stack_create(NULL, NULL);
    assert(ns != NULL);
    ocriscv_net_stack_set_macs(ns, g_mac, NULL);
    assert(ocriscv_net_stack_attach_host_network(ns));

    uint16_t tcp_port = 0U, udp_port = 0U;
    assert(ocriscv_net_stack_parse_hostfwd(ns, "tcp:127.0.0.1:0-:2222", &tcp_port) && tcp_port > 0U);
    assert(ocriscv_net_stack_parse_hostfwd(ns, "udp:127.0.0.1:0-:5353", &udp_port) && udp_port > 0U);
    ocriscv_net_backend_t *be = ocriscv_net_stack_backend(ns);

    /* 2A. Inbound TCP hostfwd: connect from host socket -> guest port 2222 */
    int cfd = socket(AF_INET, SOCK_STREAM, 0);
    assert(cfd >= 0);
    fcntl(cfd, F_SETFL, fcntl(cfd, F_GETFL, 0) | O_NONBLOCK);
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(tcp_port);
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    (void)connect(cfd, (struct sockaddr *)&sa, sizeof(sa));

    uint8_t frame[1600];
    size_t flen = 0U;
    for (int i = 0; i < 50 && flen == 0U; ++i) {
        be->poll(be->user);
        if (ocriscv_net_stack_has_frame(ns)) flen = ocriscv_net_stack_pop_frame(ns, frame, sizeof(frame));
    }
    assert(flen >= 54U && memcmp(frame, g_mac, 6) == 0); /* Unicast guest MAC (PACKET_HOST)! */
    assert(frame[23] == 6U && frame[34 + 13] == 0x02U);  /* TCP SYN */
    uint16_t synth_port = rd16_be(frame + 34);
    uint16_t dst_port   = rd16_be(frame + 36);
    uint32_t host_iss   = rd32_be(frame + 38);
    assert(dst_port == 2222U);

    /* Guest replies with SYN+ACK (seq=9000, ack=host_iss+1) */
    uint8_t tcp[64];
    memset(tcp, 0, 20);
    wr16_be(tcp + 0, 2222U); wr16_be(tcp + 2, synth_port);
    wr32_be(tcp + 4, 9000U); wr32_be(tcp + 8, host_iss + 1U);
    tcp[12] = 0x50; tcp[13] = 0x12; wr16_be(tcp + 14, 65535U);
    uint8_t ph[12];
    wr32_be(ph + 0, 0x0A00020FU); wr32_be(ph + 4, 0x0A000202U); ph[8] = 0; ph[9] = 6; wr16_be(ph + 10, 20);
    uint32_t psum = (uint32_t)(~ip_csum(ph, 12, 0) & 0xFFFFU);
    wr16_be(tcp + 16, ip_csum(tcp, 20, psum));
    uint8_t gframe[256];
    size_t gflen = build_guest_l4_frame(gframe, 6, 0x0A00020FU, 0x0A000202U, tcp, 20);
    assert(ocriscv_net_stack_handle_frame(ns, gframe, gflen) == gflen);
    /* Pop ACK */
    flen = ocriscv_net_stack_pop_frame(ns, frame, sizeof(frame));
    assert(flen >= 54U && frame[34 + 13] == 0x10U);

    /* Host sends "PING-SSH" over TCP -> guest receives PSH+ACK */
    assert(send(cfd, "PING-SSH", 8, 0) == 8);
    flen = 0U;
    for (int i = 0; i < 50 && flen == 0U; ++i) {
        be->poll(be->user);
        if (ocriscv_net_stack_has_frame(ns)) flen = ocriscv_net_stack_pop_frame(ns, frame, sizeof(frame));
    }
    assert(flen == 54U + 8U && memcmp(frame + 54, "PING-SSH", 8) == 0);

    /* Guest sends "PONG-SSH" back -> host socket reads it! */
    memset(tcp, 0, 28);
    wr16_be(tcp + 0, 2222U); wr16_be(tcp + 2, synth_port);
    wr32_be(tcp + 4, 9001U); wr32_be(tcp + 8, host_iss + 9U);
    tcp[12] = 0x50; tcp[13] = 0x18; wr16_be(tcp + 14, 65535U);
    memcpy(tcp + 20, "PONG-SSH", 8);
    wr16_be(ph + 10, 28);
    psum = (uint32_t)(~ip_csum(ph, 12, 0) & 0xFFFFU);
    wr16_be(tcp + 16, ip_csum(tcp, 28, psum));
    gflen = build_guest_l4_frame(gframe, 6, 0x0A00020FU, 0x0A000202U, tcp, 28);
    assert(ocriscv_net_stack_handle_frame(ns, gframe, gflen) == gflen);
    (void)ocriscv_net_stack_pop_frame(ns, frame, sizeof(frame));

    char rbuf[32] = {0};
    ssize_t rn = 0;
    for (int i = 0; i < 50 && rn <= 0; ++i) {
        be->poll(be->user);
        rn = recv(cfd, rbuf, sizeof(rbuf), 0);
    }
    assert(rn == 8 && memcmp(rbuf, "PONG-SSH", 8) == 0);
    close(cfd);

    /* 2B. Inbound UDP hostfwd */
    int ufd = socket(AF_INET, SOCK_DGRAM, 0);
    assert(ufd >= 0);
    fcntl(ufd, F_SETFL, fcntl(ufd, F_GETFL, 0) | O_NONBLOCK);
    sa.sin_port = htons(udp_port);
    assert(sendto(ufd, "UDP-IN", 6, 0, (struct sockaddr *)&sa, sizeof(sa)) == 6);
    flen = 0U;
    for (int i = 0; i < 50 && flen == 0U; ++i) {
        be->poll(be->user);
        if (ocriscv_net_stack_has_frame(ns)) flen = ocriscv_net_stack_pop_frame(ns, frame, sizeof(frame));
    }
    assert(flen == 42U + 6U && frame[23] == 17U && memcmp(frame + 42, "UDP-IN", 6) == 0);
    uint16_t usynth = rd16_be(frame + 34);

    /* Guest sends UDP reply back */
    uint8_t udp[16];
    wr16_be(udp + 0, 5353U); wr16_be(udp + 2, usynth); wr16_be(udp + 4, 15U); wr16_be(udp + 6, 0U);
    memcpy(udp + 8, "UDP-OUT", 7);
    gflen = build_guest_l4_frame(gframe, 17, 0x0A00020FU, 0x0A000202U, udp, 15);
    assert(ocriscv_net_stack_handle_frame(ns, gframe, gflen) == gflen);
    rn = recvfrom(ufd, rbuf, sizeof(rbuf), 0, NULL, NULL);
    assert(rn == 7 && memcmp(rbuf, "UDP-OUT", 7) == 0);
    close(ufd);

    ocriscv_net_stack_destroy(ns);
}

/* ============================================================================
 * 3. Test GDB Remote Serial Protocol (RSP) Stub with Active JIT
 * ========================================================================== */
typedef struct gdb_thread_ctx {
    ocriscv_control_t *ctl;
    ocriscv_control_result_t res;
} gdb_thread_ctx_t;

static void *gdb_vm_worker(void *arg) {
    gdb_thread_ctx_t *tc = (gdb_thread_ctx_t *)arg;
    (void)ocriscv_control_run(tc->ctl, &tc->res);
    return NULL;
}

static void rsp_send(int fd, const char *cmd, bool no_ack) {
    uint8_t csum = 0U;
    for (const char *p = cmd; *p; ++p) csum = (uint8_t)(csum + (uint8_t)*p);
    char pkt[1024];
    int n = snprintf(pkt, sizeof(pkt), "$%s#%02x", cmd, csum);
    assert(send(fd, pkt, (size_t)n, 0) == n);
    if (!no_ack) {
        char ack = 0;
        assert(recv(fd, &ack, 1, 0) == 1 && ack == '+');
    }
}

static size_t rsp_recv(int fd, char *out, size_t cap, bool no_ack) {
    char c = 0;
    while (recv(fd, &c, 1, 0) == 1) {
        if (c == '$') break;
    }
    size_t pos = 0U;
    bool esc = false;
    while (recv(fd, &c, 1, 0) == 1) {
        if (!esc && c == '#') break;
        if (!esc && c == '}') { esc = true; continue; }
        if (esc) { c ^= 0x20; esc = false; }
        if (pos + 1U < cap) out[pos++] = c;
    }
    out[pos] = '\0';
    char cks[2];
    assert(recv(fd, &cks[0], 1, 0) == 1 && recv(fd, &cks[1], 1, 0) == 1);
    if (!no_ack) {
        char plus = '+';
        assert(send(fd, &plus, 1, 0) == 1);
    }
    return pos;
}

static void test_gdb_rsp_stub(void) {
    ocriscv_machine_t *m = ocriscv_create(0x80000000ULL, 4ULL * 1024ULL * 1024ULL, 1U);
    assert(m != NULL);
    ocriscv_set_jit_enabled(m, true);

    /* RV64 guest program at 0x80000000:
     *   0x80000000: addi a0, x0, 10   (0x00a00513)
     *   0x80000004: addi a0, a0, 20   (0x01450513)
     *   0x80000008: addi a0, a0, 12   (0x00c50513)
     *   0x8000000c: ecall             (0x00000073) */
    const uint32_t prog[4] = { 0x00a00513U, 0x01450513U, 0x00c50513U, 0x00000073U };
    assert(ocriscv_ram_write(m, 0x80000000ULL, prog, sizeof(prog)));

    ocriscv_control_options_t copts;
    memset(&copts, 0, sizeof(copts));
    copts.max_steps = 1000000LL;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &copts);
    assert(ctl != NULL);
    ocriscv_control_reset(ctl, 0x80000000ULL);
    ocriscv_set_hart_state(m, 0U, 2);

    ocriscv_gdb_t *gdb = ocriscv_gdb_create(m, ctl, "127.0.0.1", 0U, true);
    assert(gdb != NULL);
    uint16_t port = ocriscv_gdb_port(gdb);
    assert(port > 0U);
    ocriscv_control_set_gdb(ctl, gdb);

    gdb_thread_ctx_t tc;
    memset(&tc, 0, sizeof(tc));
    tc.ctl = ctl;
    pthread_t th;
    assert(pthread_create(&th, NULL, gdb_vm_worker, &tc) == 0);

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    assert(fd >= 0);
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port);
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    assert(connect(fd, (struct sockaddr *)&sa, sizeof(sa)) == 0);

    char reply[4096];
    rsp_send(fd, "qSupported:multiprocess+;xmlRegisters=i386", false);
    rsp_recv(fd, reply, sizeof(reply), false);
    assert(strstr(reply, "qXfer:features:read+") != NULL);

    rsp_send(fd, "QStartNoAckMode", false);
    rsp_recv(fd, reply, sizeof(reply), false);
    assert(strcmp(reply, "OK") == 0);

    rsp_send(fd, "qXfer:features:read:target.xml:0,fff", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strstr(reply, "<architecture>riscv:rv64</architecture>") != NULL);

    /* Verify initial PC == 0x80000000 (reg 0x20 = 32, LE hex 0000008000000000) */
    rsp_send(fd, "p20", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "0000008000000000") == 0);

    /* Test FPR write/read (reg 0x2b = 43 = fa0) and CSR write/read (mscratch = 66 + 0x340 = 0x382) */
    rsp_send(fd, "P2b=1122334455667788", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "OK") == 0);
    rsp_send(fd, "p2b", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "1122334455667788") == 0);

    rsp_send(fd, "P382=deadbeefcafebabe", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "OK") == 0);
    rsp_send(fd, "p382", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "deadbeefcafebabe") == 0);

    /* Single-step 1 instruction ('s') with JIT enabled -> PC MUST be strictly 0x80000004 and a0 == 10! */
    rsp_send(fd, "s", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strncmp(reply, "T05", 3) == 0);
    rsp_send(fd, "p20", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "0400008000000000") == 0);
    rsp_send(fd, "pa", true); /* reg 10 = a0 */
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "0a00000000000000") == 0);

    /* Set breakpoint Z0 at 0x8000000c, patch instruction at 0x80000008 via 'M' to addi a0, a0, 47 (0x02f50513) */
    const uint32_t patched = 0x02f50513U;
    char mcmd[64];
    snprintf(mcmd, sizeof(mcmd), "M80000008,4:%02x%02x%02x%02x",
             patched & 0xFFU, (patched >> 8) & 0xFFU, (patched >> 16) & 0xFFU, (patched >> 24) & 0xFFU);
    rsp_send(fd, mcmd, true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "OK") == 0);

    rsp_send(fd, "Z0,8000000c,4", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "OK") == 0);

    /* Continue ('c') -> hits breakpoint at 0x8000000c with a0 == 10 + 20 + 47 == 77 (0x4d)! */
    rsp_send(fd, "c", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strstr(reply, "T05") != NULL && strstr(reply, "swbreak:") != NULL);
    rsp_send(fd, "pa", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "4d00000000000000") == 0);

    /* Remove breakpoint and detach ('D') -> guest finishes ecall with exit_code == 77! */
    rsp_send(fd, "z0,8000000c,4", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "OK") == 0);
    rsp_send(fd, "D", true);
    rsp_recv(fd, reply, sizeof(reply), true);
    assert(strcmp(reply, "OK") == 0);
    close(fd);

    pthread_join(th, NULL);
    assert(tc.res.exit_code == 77);

    ocriscv_gdb_destroy(gdb);
    ocriscv_control_destroy(ctl);
    ocriscv_destroy(m);
}

#if !defined(OCRISCV_MINIMAL)
/* ============================================================================
 * 4. Test Built-in VNC RFB 3.8 Server + Dynamic dlopen SDL2 Frontend
 * ========================================================================== */
static bool recv_exact(int fd, void *dst, size_t len) {
    uint8_t *p = (uint8_t *)dst;
    size_t got = 0U;
    while (got < len) {
        ssize_t n = recv(fd, p + got, len - got, 0);
        if (n > 0) got += (size_t)n;
        else if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct timespec ts = {0, 1000000L};
            nanosleep(&ts, NULL);
        } else return false;
    }
    return true;
}

typedef struct vnc_poll_worker_ctx {
    ocriscv_vnc_server_t *vnc;
    volatile int stop;
} vnc_poll_worker_ctx_t;

static void *vnc_poll_worker(void *arg) {
    vnc_poll_worker_ctx_t *w = (vnc_poll_worker_ctx_t *)arg;
    while (!__atomic_load_n(&w->stop, __ATOMIC_ACQUIRE)) {
        ocriscv_vnc_server_poll(w->vnc);
        struct timespec ts = {0, 2000000L};
        nanosleep(&ts, NULL);
    }
    return NULL;
}

static void test_vnc_and_sdl2_frontends(void) {
    ocriscv_machine_t *m = ocriscv_create(0x80000000ULL, 16ULL * 1024ULL * 1024ULL, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_framebuffer_t *fb = ocriscv_framebuffer_create(m, OCRISCV_FB_BASE_ADDR, 128, 96, 0);
    ocriscv_virtio_input_t *kbd = ocriscv_virtio_input_create(
        m, plic, OCRISCV_VIRTIO_INPUT_KEYBOARD_IRQ, OCRISCV_VIRTIO_INPUT_KEYBOARD_BASE_ADDR, OCRISCV_INPUT_KEYBOARD);
    ocriscv_virtio_input_t *ptr = ocriscv_virtio_input_create(
        m, plic, OCRISCV_VIRTIO_INPUT_POINTER_IRQ, OCRISCV_VIRTIO_INPUT_POINTER_BASE_ADDR, OCRISCV_INPUT_POINTER_TABLET);
    assert(m && plic && fb && kbd && ptr);

    ocriscv_framebuffer_fill_rect(fb, 0, 0, 128, 96, 0x112233U);
    ocriscv_framebuffer_fill_rect(fb, 10, 20, 16, 12, 0xFF8040U);

    ocriscv_vnc_server_t *vnc = ocriscv_vnc_server_create("127.0.0.1", 0U, fb, NULL, kbd, ptr);
    assert(vnc != NULL);
    uint16_t port = ocriscv_vnc_server_port(vnc);
    assert(port > 0U);

    vnc_poll_worker_ctx_t wc = { .vnc = vnc, .stop = 0 };
    pthread_t th;
    assert(pthread_create(&th, NULL, vnc_poll_worker, &wc) == 0);

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    assert(fd >= 0);
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port);
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    assert(connect(fd, (struct sockaddr *)&sa, sizeof(sa)) == 0);

    char banner[13] = {0};
    assert(recv_exact(fd, banner, 12U) && strcmp(banner, "RFB 003.008\n") == 0);
    assert(send(fd, "RFB 003.008\n", 12U, 0) == 12);

    uint8_t sec[2];
    assert(recv_exact(fd, sec, 2U) && sec[0] == 1U && sec[1] == 1U);
    uint8_t pick = 1U;
    assert(send(fd, &pick, 1U, 0) == 1);

    uint8_t sec_res[4];
    assert(recv_exact(fd, sec_res, 4U) && rd32_be(sec_res) == 0U);

    uint8_t cinit = 1U;
    assert(send(fd, &cinit, 1U, 0) == 1);

    uint8_t sinit[24];
    assert(recv_exact(fd, sinit, 24U));
    assert(rd16_be(sinit + 0) == 128U && rd16_be(sinit + 2) == 96U);
    uint32_t name_len = rd32_be(sinit + 20);
    char sname[64] = {0};
    assert(name_len < sizeof(sname) && recv_exact(fd, sname, name_len));

    /* Request full FramebufferUpdate */
    uint8_t fureq[10] = { 3, 0, 0, 0, 0, 0, 0, 128, 0, 96 };
    assert(send(fd, fureq, 10U, 0) == 10);

    uint8_t fuhdr[16];
    assert(recv_exact(fd, fuhdr, 16U));
    assert(fuhdr[0] == 0U && rd16_be(fuhdr + 2) == 1U);
    assert(rd16_be(fuhdr + 8) == 128U && rd16_be(fuhdr + 10) == 96U);
    uint8_t *pixels = (uint8_t *)malloc(128U * 96U * 4U);
    assert(pixels != NULL && recv_exact(fd, pixels, 128U * 96U * 4U));
    /* Check pixel (0,0) == 0x112233 (LE BGRX: 33 22 11 00) and (15,25) == 0xFF8040 (40 80 FF 00) */
    assert(pixels[0] == 0x33U && pixels[1] == 0x22U && pixels[2] == 0x11U);
    size_t p_off = (25U * 128U + 15U) * 4U;
    assert(pixels[p_off + 0] == 0x40U && pixels[p_off + 1] == 0x80U && pixels[p_off + 2] == 0xFFU);
    free(pixels);

    /* Inject VNC KeyEvent 'a' (keysym 0x61 -> Linux KEY_A = 30) and PointerEvent left click */
    uint8_t kev[8] = { 4, 1, 0, 0, 0, 0, 0, 0x61 };
    uint8_t pev[6] = { 5, 1, 0, 64, 0, 48 };
    assert(send(fd, kev, 8U, 0) == 8);
    assert(send(fd, pev, 6U, 0) == 6);

    /* Wait briefly for VNC poll worker to push events into VirtIO-Input */
    for (int i = 0; i < 40; ++i) {
        if (ocriscv_virtio_input_is_key_pressed(kbd, 30U) &&
            ocriscv_virtio_input_is_mouse_button_pressed(ptr, 0x110U))
            break;
        struct timespec ts = {0, 2000000L};
        nanosleep(&ts, NULL);
    }
    assert(ocriscv_virtio_input_is_key_pressed(kbd, 30U));
    assert(ocriscv_virtio_input_is_mouse_button_pressed(ptr, 0x110U));

    close(fd);
    __atomic_store_n(&wc.stop, 1, __ATOMIC_RELEASE);
    pthread_join(th, NULL);
    ocriscv_vnc_server_destroy(vnc);

    /* Test Dynamic dlopen SDL2 Frontend under dummy driver if libSDL2 is present on host */
    setenv("SDL_VIDEODRIVER", "dummy", 1);
    setenv("SDL_AUDIODRIVER", "dummy", 1);
    ocriscv_sdl_frontend_t *sdl = ocriscv_sdl_frontend_create(NULL, fb, NULL, kbd, ptr, "OCRISCV-SDL2-Test");
    if (sdl != NULL) {
        int16_t pcm[256];
        memset(pcm, 0, sizeof(pcm));
        (void)ocriscv_sdl_frontend_write_audio(sdl, pcm, sizeof(pcm));
        ocriscv_sdl_frontend_poll(sdl);
        ocriscv_sdl_frontend_destroy(sdl);
    }

    ocriscv_virtio_input_destroy(ptr);
    ocriscv_virtio_input_destroy(kbd);
    ocriscv_framebuffer_destroy(fb);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
}
#endif /* !OCRISCV_MINIMAL */

int main(void) {
    test_virtio_fs_and_9p();
    test_inbound_hostfwd();
    test_gdb_rsp_stub();
#if !defined(OCRISCV_MINIMAL)
    test_vnc_and_sdl2_frontends();
#endif
    printf("QEMU_PARITY_SUITE_OK\n");
    return 0;
}

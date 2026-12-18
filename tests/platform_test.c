#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "ocriscv.h"
#include <stdio.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#if !defined(_WIN32)
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#endif

static uint32_t g_rtc_now = 1000000000U;
static uint64_t test_clock(void *user) { (void)user; return (uint64_t)g_rtc_now; }
static uint32_t g_fb_seen = 0;
static void test_present(void *user, const uint32_t *xrgb, int w, int h, int y0, int y1) {
    (void)user; (void)xrgb;
    if (w == 128 && h == 64 && y0 == 0 && y1 == 63) g_fb_seen++;
}

static void wr32(ocriscv_machine_t *m, uint64_t addr, uint32_t v) {
    if (!ocriscv_machine_mmio_write(m, addr, 4, v)) { fprintf(stderr, "wr32 unhandled %llx\n", (unsigned long long)addr); exit(1); }
}
static uint32_t rd32(ocriscv_machine_t *m, uint64_t addr) {
    uint64_t v = 0;
    if (!ocriscv_machine_mmio_read(m, addr, 4, &v)) { fprintf(stderr, "rd32 unhandled %llx\n", (unsigned long long)addr); exit(1); }
    return (uint32_t)v;
}

static int test_basic_devices(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    if (!m) return 1;
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_uart_t *uart = ocriscv_uart_create(plic, OCRISCV_UART_IRQ, OCRISCV_UART_BASE_ADDR);
    ocriscv_clint_dev_t *clint = ocriscv_clint_dev_create(1);
    ocriscv_rtc_t *rtc = ocriscv_rtc_create(plic, OCRISCV_RTC_IRQ, test_clock, NULL);
    ocriscv_fwcfg_t *fw = ocriscv_fwcfg_create(m, 123, false, 1);
    ocriscv_framebuffer_t *fb = ocriscv_framebuffer_create(m, OCRISCV_FB_BASE_ADDR, 128, 64, 0);
    if (!plic || !uart || !clint || !rtc || !fw || !fb) return 1;
    ocriscv_machine_add_device(m, ocriscv_uart_device(uart));
    ocriscv_machine_add_device(m, ocriscv_clint_dev_device(clint));
    ocriscv_machine_add_device(m, ocriscv_rtc_device(rtc));
    ocriscv_machine_add_device(m, ocriscv_fwcfg_device(fw));
    ocriscv_machine_add_device(m, ocriscv_framebuffer_device(fb));
    if (ocriscv_machine_device_count(m) != 5U) return 1;

    /* UART: configure RX IRQ, push bytes, check PLIC, read RBR/IIR, loopback TX. */
    ocriscv_uart_set_irq(uart, plic, 10);
    wr32(m, OCRISCV_UART_BASE_ADDR + 1, 0x01); /* IER RX */
    ocriscv_uart_push_rx(uart, 'Z');
    if (!ocriscv_uart_irq_asserted(uart) || !ocriscv_plic_is_irq_pending(plic, 10)) {
        fprintf(stderr, "uart: rx irq not asserted\n"); return 1;
    }
    ocriscv_plic_write32(plic, 10ULL * 4ULL, 1);
    ocriscv_plic_write32(plic, 0x2000ULL, 1U << 10);
    if (ocriscv_plic_pending_mip_bits(plic, 0) != OCRISCV_MIP_MEIP) { fprintf(stderr, "uart: plic mip\n"); return 1; }
    uint32_t iir = rd32(m, OCRISCV_UART_BASE_ADDR + 2);
    if ((iir & 0x0F) != 0x04) { fprintf(stderr, "uart: iir=%x\n", iir); return 1; }
    uint32_t rbr = rd32(m, OCRISCV_UART_BASE_ADDR + 0);
    if (rbr != 'Z') { fprintf(stderr, "uart: rbr=%x\n", rbr); return 1; }
    wr32(m, OCRISCV_UART_BASE_ADDR + 3, 0x03); /* LCR 8N1 */
    wr32(m, OCRISCV_UART_BASE_ADDR + 0, 'Q');
    uint8_t txb[4]; size_t txn = ocriscv_uart_drain_tx(uart, txb, sizeof(txb));
    if (txn != 1 || txb[0] != 'Q') { fprintf(stderr, "uart: tx ring failed\n"); return 1; }

    /* CLINT registers and SBI timer params. */
    wr32(m, OCRISCV_CLINT_BASE_ADDR, 1);
    if (ocriscv_clint_dev_get_msip(clint, 0) != 1) { fprintf(stderr, "clint msip\n"); return 1; }
    wr32(m, OCRISCV_CLINT_BASE_ADDR + 0x4000ULL, 0x12345678U);
    wr32(m, OCRISCV_CLINT_BASE_ADDR + 0x4004ULL, 0x9ABCDEF0U);
    if (ocriscv_clint_dev_get_mtimecmp(clint, 0) != 0x9ABCDEF012345678ULL) { fprintf(stderr, "clint mtimecmp\n"); return 1; }
    ocriscv_clint_dev_set_sbi_timer(clint, 0, 5000);
    if (!ocriscv_clint_dev_sbi_timer_armed(clint, 0) || ocriscv_clint_dev_get_stimecmp(clint, 0) != 5000) return 1;

    /* RTC alarm + IRQ + 64-bit write ordering. */
    ocriscv_plic_write32(plic, 19ULL * 4ULL, 1);
    ocriscv_plic_write32(plic, 0x2080ULL, 1U << 19); /* ctx1 S */
    ocriscv_plic_write32(plic, 0x201000ULL, 0);
    wr32(m, OCRISCV_RTC_BASE_ADDR + 0x10ULL, 1); /* irq enabled */
    uint64_t alarm = (uint64_t)g_rtc_now + 500ULL;
    if (!ocriscv_machine_mmio_write(m, OCRISCV_RTC_BASE_ADDR + 0x08ULL, 8, alarm)) return 1;
    g_rtc_now += 1000;
    ocriscv_rtc_tick(rtc);
    if (ocriscv_plic_pending_mip_bits(plic, 0) != OCRISCV_MIP_SEIP) { fprintf(stderr, "rtc alarm irq\n"); return 1; }
    wr32(m, OCRISCV_RTC_BASE_ADDR + 0x1CULL, 1);
    if (ocriscv_plic_pending_mip_bits(plic, 0) != 0ULL) { fprintf(stderr, "rtc irq clear\n"); return 1; }

    /* fw_cfg signature/selector and named file directory + DMA read. */
    if (!ocriscv_machine_mmio_write(m, OCRISCV_FWCFG_BASE_ADDR + 8, 2, 0x0100)) return 1; /* htons(0x0000)=0x0000? */
    /* Use direct 8-bit selector high/low writes (big-endian selector bytes). */
    if (!ocriscv_machine_mmio_write(m, OCRISCV_FWCFG_BASE_ADDR + 8, 1, 0)) return 1;
    if (!ocriscv_machine_mmio_write(m, OCRISCV_FWCFG_BASE_ADDR + 9, 1, 0)) return 1;
    uint64_t sigv = 0;
    if (!ocriscv_machine_mmio_read(m, OCRISCV_FWCFG_BASE_ADDR, 4, &sigv) ||
        (uint32_t)sigv != 0x554D4551U) { fprintf(stderr, "fwcfg sig %x\n", (unsigned)sigv); return 1; }
    const char payload[] = "hello-fwcfg";
    if (ocriscv_fwcfg_put_file(fw, "etc/test", payload, sizeof(payload)) != 0) return 1;
    /* select file selector 0x21 (etc/boot-menu-wait sorts before etc/test) by reading directory: just DMA select */
    uint8_t desc[16];
    memset(desc, 0, sizeof(desc));
    /* control BE32: SELECT (0x08) | READ (0x02) with selector FW_CFG_FILE_DIR (0x19) => 0x0019000A */
    desc[0]=0; desc[1]=0x19; desc[2]=0; desc[3]=0x0A;
    uint32_t len = 4; desc[4]=0; desc[5]=0; desc[6]=0; desc[7]=(uint8_t)len;
    uint64_t bufaddr = base + 0x3000ULL;
    for (int i=0;i<8;i++) desc[8+i]=(uint8_t)(bufaddr >> (56-8*i));
    if (!ocriscv_ram_write(m, base+0x2000ULL, desc, 16)) return 1;
    /* reverse bytes for 64-bit DMA write: write64 at +0x10 expects value such that bswap64(value)=descAddr */
    uint64_t desc_be = 0; for (int i=0;i<8;i++) desc_be = (desc_be<<8) | ((base+0x2000ULL) >> (8*i) & 0xff);
    if (!ocriscv_machine_mmio_write(m, OCRISCV_FWCFG_BASE_ADDR + 0x10ULL, 8, desc_be)) return 1;
    uint32_t status_be = 0; uint8_t sb[4]; ocriscv_ram_read(m, base+0x2000ULL, sb, 4);
    status_be = ((uint32_t)sb[0]<<24)|((uint32_t)sb[1]<<16)|((uint32_t)sb[2]<<8)|sb[3];
    if (status_be != 0) { fprintf(stderr, "fwcfg dma status %x\n", status_be); return 1; }
    uint8_t dirbuf[4]; if (!ocriscv_ram_read(m, bufaddr, dirbuf, 4)) return 1;
    uint32_t count = ((uint32_t)dirbuf[0]<<24)|((uint32_t)dirbuf[1]<<16)|((uint32_t)dirbuf[2]<<8)|dirbuf[3];
    if (count != 2U) { fprintf(stderr, "fwcfg file count=%u\n", count); return 1; }

    /* Framebuffer MMIO + dirty tiles + present callback. */
    wr32(m, OCRISCV_FB_BASE_ADDR + 4ULL * 17ULL, 0x00112233U);
    if (rd32(m, OCRISCV_FB_BASE_ADDR + 4ULL * 17ULL) != 0x00112233U) { fprintf(stderr, "fb readback\n"); return 1; }
    if (!ocriscv_framebuffer_has_writes(fb)) { fprintf(stderr, "fb writes flag\n"); return 1; }
    ocriscv_framebuffer_set_present_callback(fb, test_present, NULL);
    if (ocriscv_framebuffer_present_if_dirty(fb, true) != 1 || g_fb_seen != 1) { fprintf(stderr, "fb present\n"); return 1; }
    uint64_t bits[64]; int dirty = ocriscv_framebuffer_drain_tiles(fb, bits, 64);
    if (dirty <= 0) { fprintf(stderr, "fb dirty tiles\n"); return 1; }

    ocriscv_framebuffer_destroy(fb);
    ocriscv_fwcfg_destroy(fw);
    ocriscv_rtc_destroy(rtc);
    ocriscv_clint_dev_destroy(clint);
    ocriscv_uart_destroy(uart);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}

static int test_virtio_block(void) {
    const uint64_t base = 0x80000000ULL;
    static uint8_t disk[1024];
    for (int i = 0; i < 1024; ++i) disk[i] = (uint8_t)(i * 7 + 3);
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_block_backend_t *be = ocriscv_block_backend_memory_create(disk, sizeof(disk), false, false);
    ocriscv_virtio_block_t *dev = ocriscv_virtio_block_create(m, plic, 0, OCRISCV_VIRTIO_BLK_BASE_ADDR,
                                                               OCRISCV_VIRTIO_BLK_BASE_IRQ, be);
    if (!m || !plic || !be || !dev) return 1;
    ocriscv_machine_add_device(m, ocriscv_virtio_block_device(dev));
    uint64_t dbase = OCRISCV_VIRTIO_BLK_BASE_ADDR;
    /* reset, ack status, features, queue setup */
    wr32(m, dbase + 0x70, 0);
    wr32(m, dbase + 0x70, 1 | 2 | 4); /* ACK|DRIVER|DRIVER_OK */
    wr32(m, dbase + 0x38, 8); /* queue num */
    uint64_t desc = base + 0x1000, avail = base + 0x2000, used = base + 0x3000;
    uint64_t header = base + 0x4000, data = base + 0x5000, status = base + 0x6000;
    wr32(m, dbase + 0x80, (uint32_t)desc); wr32(m, dbase + 0x84, (uint32_t)(desc >> 32));
    wr32(m, dbase + 0x90, (uint32_t)avail); wr32(m, dbase + 0x94, (uint32_t)(avail >> 32));
    wr32(m, dbase + 0xA0, (uint32_t)used); wr32(m, dbase + 0xA4, (uint32_t)(used >> 32));
    wr32(m, dbase + 0x44, 1); /* ready */
    /* request header IN sector 0 */
    uint8_t req[16] = {0}; req[8] = 0; // type=0, sector=0
    ocriscv_ram_write(m, header, req, 16);
    uint8_t d0[16] = {0};
    /* desc0 header: addr, len=16, flags=NEXT, next=1 */
    memcpy(d0, &header, 8); uint32_t l16=16; memcpy(d0+8,&l16,4); d0[12]=1; d0[14]=1;
    ocriscv_ram_write(m, desc, d0, 16);
    uint8_t d1[16] = {0};
    memcpy(d1, &data, 8); uint32_t l512=512; memcpy(d1+8,&l512,4); d1[12]=2|1; d1[14]=2; // WRITE|NEXT
    ocriscv_ram_write(m, desc + 16, d1, 16);
    uint8_t d2[16] = {0};
    memcpy(d2, &status, 8); uint32_t l1=1; memcpy(d2+8,&l1,4); d2[12]=2; d2[14]=0;
    ocriscv_ram_write(m, desc + 32, d2, 16);
    uint8_t av[4] = {0,0,1,0};
    ocriscv_ram_write(m, avail, av, 4);
    uint8_t ring[2] = {0,0};
    ocriscv_ram_write(m, avail + 4, ring, 2);
    uint8_t zero = 0; ocriscv_ram_write(m, used + 2, &zero, 2); // used idx 0
    wr32(m, dbase + 0x50, 0); /* notify */
    if (ocriscv_virtio_block_completed_requests(dev) != 1ULL) { fprintf(stderr, "vblk: no completion\n"); return 1; }
    uint8_t got[512];
    if (!ocriscv_ram_read(m, data, got, 512) || memcmp(got, disk, 512) != 0) { fprintf(stderr, "vblk: IN data mismatch\n"); return 1; }
    uint8_t stb = 0xFF; ocriscv_ram_read(m, status, &stb, 1);
    if (stb != 0) { fprintf(stderr, "vblk: IN status %u\n", stb); return 1; }
    if (!ocriscv_plic_is_irq_pending(plic, OCRISCV_VIRTIO_BLK_BASE_IRQ)) { fprintf(stderr, "vblk: irq\n"); return 1; }
    if (rd32(m, dbase + 0x60) != 1U) { fprintf(stderr, "vblk: irq status\n"); return 1; }
    wr32(m, dbase + 0x64, 1); /* ack */
    if (ocriscv_plic_is_irq_pending(plic, OCRISCV_VIRTIO_BLK_BASE_IRQ)) { fprintf(stderr, "vblk: irq ack\n"); return 1; }
    /* OUT sector 1 modify */
    uint8_t outdata[512]; for (int i=0;i<512;i++) outdata[i]=(uint8_t)(0xA0+i);
    ocriscv_ram_write(m, data, outdata, 512);
    req[0]=1; req[8]=1; ocriscv_ram_write(m, header, req, 16);
    av[2]=2; ocriscv_ram_write(m, avail, av, 4);
    wr32(m, dbase + 0x50, 0);
    if (ocriscv_virtio_block_completed_requests(dev) != 2ULL) { fprintf(stderr, "vblk: out completion\n"); return 1; }
    if (memcmp(disk + 512, outdata, 512) != 0) { fprintf(stderr, "vblk: OUT data mismatch\n"); return 1; }
    ocriscv_virtio_block_destroy(dev);
    ocriscv_block_backend_destroy(be);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}

static int test_codecs(void) {
    /* Pure-C H.264 encode/decode round trip. */
    enum { W = 32, H = 32 };
    static uint32_t frame[W * H];
    for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) {
        uint32_t r = (uint32_t)(x * 8), g = (uint32_t)(y * 8), b = (uint32_t)((x + y) * 4);
        frame[y * W + x] = (r << 16) | (g << 8) | b;
    }
    ocriscv_h264_encoder_t *enc = ocriscv_h264_encoder_create(W, H, 24);
    ocriscv_h264_decoder_t *dec = ocriscv_h264_decoder_create();
    if (!enc || !dec) return 1;
    uint8_t bs[65536];
    int n = ocriscv_h264_encoder_encode_xrgb(enc, frame, W, H, 1, 24, bs, (int)sizeof(bs));
    if (n <= 0) { fprintf(stderr, "h264 encode failed %d\n", n); return 1; }
    int dw = 0, dh = 0;
    int dr = ocriscv_h264_decoder_decode_nal_stream(dec, bs, n, &dw, &dh);
    if (dr != 1 || dw != W || dh != H) { fprintf(stderr, "h264 decode failed %d %dx%d\n", dr, dw, dh); return 1; }
    uint32_t out[W * H];
    if (ocriscv_h264_decoder_to_xrgb(dec, out, W * H) != OCRISCV_H264_OK) return 1;
    if (out[0] == 0 && out[W * H - 1] == 0) { fprintf(stderr, "h264 output empty\n"); return 1; }
    ocriscv_h264_decoder_destroy(dec);
    ocriscv_h264_encoder_destroy(enc);
    /* Pure-C Opus CELT encode/decode round trip. */
    if (ocriscv_opus_get_version() < 1) return 1;
    ocriscv_opus_encoder_t *oe = ocriscv_opus_encoder_create(48000, 1, 64000);
    ocriscv_opus_decoder_t *od = ocriscv_opus_decoder_create(48000, 1);
    if (!oe || !od) return 1;
    static int16_t pcm[960], pcm_out[960];
    for (int i = 0; i < 960; ++i) {
        double t = (double)i / 48000.0;
        pcm[i] = (int16_t)(12000.0 * __builtin_sin(2.0 * 3.14159265358979323846 * 440.0 * t));
    }
    uint8_t opus_pkt[1275];
    int on = ocriscv_opus_encoder_encode(oe, pcm, 960, opus_pkt, (int)sizeof(opus_pkt));
    if (on <= 0) { fprintf(stderr, "opus encode failed %d\n", on); return 1; }
    int samples = ocriscv_opus_decoder_decode(od, opus_pkt, on, pcm_out, 960);
    if (samples != 960) { fprintf(stderr, "opus decode failed %d\n", samples); return 1; }
    int energy = 0;
    for (int i = 0; i < 960; ++i) energy += pcm_out[i] < 0 ? -pcm_out[i] : pcm_out[i];
    if (energy <= 0) { fprintf(stderr, "opus decoded silence\n"); return 1; }
    ocriscv_opus_decoder_destroy(od);
    ocriscv_opus_encoder_destroy(oe);
    return 0;
}


/* --- VirtIO console / net / input / GPU tests --- */
static uint8_t g_con_tx[128]; static size_t g_con_tx_len;
static void con_tx_cb(void *user, const uint8_t *data, size_t len) {
    (void)user;
    if (g_con_tx_len + len <= sizeof(g_con_tx)) { memcpy(g_con_tx + g_con_tx_len, data, len); g_con_tx_len += len; }
}
static void write_desc(ocriscv_machine_t *m, uint64_t addr, uint64_t buf, uint32_t len, uint16_t flags, uint16_t next) {
    uint8_t d[16]; memset(d, 0, sizeof(d));
    for (int i = 0; i < 8; ++i) d[i] = (uint8_t)(buf >> (8 * i));
    for (int i = 0; i < 4; ++i) d[8 + i] = (uint8_t)(len >> (8 * i));
    d[12] = (uint8_t)flags; d[13] = (uint8_t)(flags >> 8);
    d[14] = (uint8_t)next; d[15] = (uint8_t)(next >> 8);
    ocriscv_ram_write(m, addr, d, 16);
}
static void setup_queue(ocriscv_machine_t *m, uint64_t base, uint32_t qsel,
                        uint64_t desc, uint64_t avail, uint64_t used, uint32_t num) {
    wr32(m, base + 0x30, qsel);
    wr32(m, base + 0x38, num);
    wr32(m, base + 0x80, (uint32_t)desc); wr32(m, base + 0x84, (uint32_t)(desc >> 32));
    wr32(m, base + 0x90, (uint32_t)avail); wr32(m, base + 0x94, (uint32_t)(avail >> 32));
    wr32(m, base + 0xA0, (uint32_t)used); wr32(m, base + 0xA4, (uint32_t)(used >> 32));
}
static void avail_add(ocriscv_machine_t *m, uint64_t avail, uint16_t *idx, uint16_t head) {
    uint16_t slot = (uint16_t)(*idx % 8U);
    uint8_t b[2] = { (uint8_t)head, (uint8_t)(head >> 8) };
    ocriscv_ram_write(m, avail + 4U + (uint64_t)slot * 2U, b, 2);
    (*idx)++;
    ocriscv_ram_write(m, avail + 2U, (const uint8_t *)idx, 2);
}
static int test_virtio_console(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_virtio_console_t *c = ocriscv_virtio_console_create(m, plic, OCRISCV_VIRTIO_CONSOLE_IRQ,
                                                                 OCRISCV_VIRTIO_CONSOLE_BASE_ADDR, 80, 24);
    if (!m || !plic || !c) return 1;
    ocriscv_virtio_console_set_tx_callback(c, con_tx_cb, NULL);
    ocriscv_machine_add_device(m, ocriscv_virtio_console_device(c));
    uint64_t dbase = OCRISCV_VIRTIO_CONSOLE_BASE_ADDR;
    if ((rd32(m, dbase) & 0xFFFFFFFFU) != 0x74726976U || rd32(m, dbase + 8) != 3U) return 1;
    if ((rd32(m, dbase + 0x100ULL) & 0xFFFFU) != 80U * 1U && (rd32(m, dbase + 0x100ULL) & 0xFFFFU) != 80U) return 1;
    uint8_t cb[4]; uint64_t v = 0;
    if (!ocriscv_machine_mmio_read(m, dbase + 0x100ULL, 4, &v)) return 1;
    cb[0] = (uint8_t)v; cb[1] = (uint8_t)(v >> 8); cb[2] = (uint8_t)(v >> 16); cb[3] = (uint8_t)(v >> 24);
    if ((uint16_t)(cb[0] | (cb[1] << 8)) != 80U || (uint16_t)(cb[2] | (cb[3] << 8)) != 24U) return 1;
    uint64_t rx_desc = base + 0x1000, rx_avail = base + 0x2000, rx_used = base + 0x3000, rx_buf = base + 0x4000;
    uint64_t tx_desc = base + 0x5000, tx_avail = base + 0x6000, tx_used = base + 0x7000, tx_buf = base + 0x8000;
    setup_queue(m, dbase, 0, rx_desc, rx_avail, rx_used, 8);
    wr32(m, dbase + 0x44, 1);
    setup_queue(m, dbase, 1, tx_desc, tx_avail, tx_used, 8);
    wr32(m, dbase + 0x44, 1);
    write_desc(m, rx_desc, rx_buf, 64, 2, 0);
    uint16_t rx_idx = 0, tx_idx = 0;
    avail_add(m, rx_avail, &rx_idx, 0);
    write_desc(m, tx_desc, tx_buf, 5, 0, 0);
    const char msg[5] = {'h','e','l','l','o'};
    ocriscv_ram_write(m, tx_buf, msg, 5);
    avail_add(m, tx_avail, &tx_idx, 0);
    wr32(m, dbase + 0x70, 1 | 2 | 4);
    if (!ocriscv_virtio_console_driver_ready(c)) { fprintf(stderr, "vcon: not ready\n"); return 1; }
    if (ocriscv_virtio_console_push_rx(c, "AB", 2) != 2) return 1;
    char got[8] = {0}; uint8_t used_idx = 0;
    ocriscv_ram_read(m, rx_buf, got, 2);
    ocriscv_ram_read(m, rx_used + 2, &used_idx, 1);
    if (got[0] != 'A' || got[1] != 'B' || used_idx != 1) { fprintf(stderr, "vcon: rx failed %x %x %u\n", (unsigned char)got[0], (unsigned char)got[1], used_idx); return 1; }
    wr32(m, dbase + 0x50, 1);
    if (g_con_tx_len != 5 || memcmp(g_con_tx, "hello", 5) != 0) { fprintf(stderr, "vcon: tx failed len=%zu\n", g_con_tx_len); return 1; }
    ocriscv_virtio_console_destroy(c);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}

typedef struct {
    uint8_t tx[256]; size_t tx_len;
    uint8_t rx[256]; size_t rx_len;
    bool have_rx;
} test_net_state_t;
static bool net_tx(void *user, const uint8_t *frame, size_t len) {
    test_net_state_t *st = (test_net_state_t *)user;
    if (st->tx_len + len <= sizeof(st->tx)) { memcpy(st->tx + st->tx_len, frame, len); st->tx_len += len; }
    return true;
}
static bool net_has_rx(void *user) { return ((test_net_state_t *)user)->have_rx; }
static size_t net_poll_rx(void *user, uint8_t *buf, size_t cap) {
    test_net_state_t *st = (test_net_state_t *)user;
    if (!st->have_rx) return 0;
    size_t n = st->rx_len < cap ? st->rx_len : cap;
    memcpy(buf, st->rx, n);
    st->have_rx = false;
    return n;
}
static int test_virtio_net(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    test_net_state_t st; memset(&st, 0, sizeof(st));
    ocriscv_net_backend_t be;
    memset(&be, 0, sizeof(be));
    be.user = &st; be.on_guest_tx = net_tx; be.has_rx = net_has_rx; be.poll_rx = net_poll_rx;
    uint8_t mac[6] = {0x02,0x11,0x22,0x33,0x44,0x55};
    ocriscv_virtio_net_t *n = ocriscv_virtio_net_create(m, plic, OCRISCV_VIRTIO_NET_IRQ,
                                                         OCRISCV_VIRTIO_NET_BASE_ADDR, &be, mac);
    if (!m || !plic || !n) return 1;
    ocriscv_machine_add_device(m, ocriscv_virtio_net_device(n));
    uint64_t dbase = OCRISCV_VIRTIO_NET_BASE_ADDR;
    uint8_t gotmac[6] = {0}; uint64_t mv = 0;
    for (int i = 0; i < 6; ++i) { ocriscv_machine_mmio_read(m, dbase + 0x100ULL + (uint64_t)i, 1, &mv); gotmac[i] = (uint8_t)mv; }
    if (memcmp(gotmac, mac, 6) != 0) { fprintf(stderr, "vnet: mac mismatch\n"); return 1; }
    uint64_t rx_desc = base + 0x1000, rx_avail = base + 0x2000, rx_used = base + 0x3000, rx_buf = base + 0x4000;
    uint64_t tx_desc = base + 0x5000, tx_avail = base + 0x6000, tx_used = base + 0x7000, tx_buf = base + 0x8000;
    setup_queue(m, dbase, 0, rx_desc, rx_avail, rx_used, 8); wr32(m, dbase + 0x44, 1);
    setup_queue(m, dbase, 1, tx_desc, tx_avail, tx_used, 8); wr32(m, dbase + 0x44, 1);
    wr32(m, dbase + 0x70, 1 | 2 | 4);
    uint16_t idx = 0;
    write_desc(m, tx_desc, tx_buf, 12 + 4, 0, 0);
    uint8_t txpkt[16] = {0}; memcpy(txpkt + 12, "ping", 4);
    ocriscv_ram_write(m, tx_buf, txpkt, 16);
    avail_add(m, tx_avail, &idx, 0);
    wr32(m, dbase + 0x50, 1);
    if (st.tx_len != 4 || memcmp(st.tx, "ping", 4) != 0) { fprintf(stderr, "vnet: tx failed %zu\n", st.tx_len); return 1; }
    write_desc(m, rx_desc, rx_buf, 128, 2, 0);
    uint16_t rx_idx = 0; avail_add(m, rx_avail, &rx_idx, 0);
    memcpy(st.rx, "pong", 4); st.rx_len = 4; st.have_rx = true;
    wr32(m, dbase + 0x50, 0);
    uint8_t rxpkt[32] = {0}; ocriscv_ram_read(m, rx_buf, rxpkt, 16);
    if (memcmp(rxpkt + 12, "pong", 4) != 0) { fprintf(stderr, "vnet: rx failed\n"); return 1; }
    ocriscv_virtio_net_destroy(n);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}

static int test_virtio_input(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_virtio_input_t *kbd = ocriscv_virtio_input_create(m, plic, OCRISCV_VIRTIO_INPUT_KEYBOARD_IRQ,
                                                               OCRISCV_VIRTIO_INPUT_KEYBOARD_BASE_ADDR,
                                                               OCRISCV_INPUT_KEYBOARD);
    ocriscv_virtio_input_t *ptr = ocriscv_virtio_input_create(m, plic, OCRISCV_VIRTIO_INPUT_POINTER_IRQ,
                                                               OCRISCV_VIRTIO_INPUT_POINTER_BASE_ADDR,
                                                               OCRISCV_INPUT_POINTER_TABLET);
    if (!m || !plic || !kbd || !ptr) return 1;
    ocriscv_machine_add_device(m, ocriscv_virtio_input_device(kbd));
    ocriscv_machine_add_device(m, ocriscv_virtio_input_device(ptr));
    uint64_t b = OCRISCV_VIRTIO_INPUT_KEYBOARD_BASE_ADDR;
    uint64_t desc = base + 0x1000, avail = base + 0x2000, used = base + 0x3000, evbuf = base + 0x4000;
    setup_queue(m, b, 0, desc, avail, used, 8); wr32(m, b + 0x44, 1);
    wr32(m, b + 0x70, 1 | 2 | 4);
    write_desc(m, desc, evbuf, 64, 2, 0);
    uint16_t idx = 0; avail_add(m, avail, &idx, 0);
    ocriscv_virtio_input_push_key(kbd, 30, true);
    if (!ocriscv_virtio_input_is_key_pressed(kbd, 30)) return 1;
    uint8_t ev[16]; ocriscv_ram_read(m, evbuf, ev, 16);
    uint16_t type = (uint16_t)(ev[0] | (ev[1] << 8));
    uint16_t code = (uint16_t)(ev[2] | (ev[3] << 8));
    int32_t val = (int32_t)(ev[4] | (ev[5] << 8) | (ev[6] << 16) | ((uint32_t)ev[7] << 24));
    if (type != 1 || code != 30 || val != 1) { fprintf(stderr, "vinp: event mismatch %u %u %d\n", type, code, val); return 1; }
    /* Tablet config name + mouse move */
    uint64_t pb = OCRISCV_VIRTIO_INPUT_POINTER_BASE_ADDR;
    uint8_t zero = 1; if (!ocriscv_machine_mmio_write(m, pb + 0x100ULL, 1, zero)) return 1; /* CFG_ID_NAME */
    uint8_t name[32] = {0};
    for (int i = 0; i < 24; ++i) { uint64_t ch = 0; ocriscv_machine_mmio_read(m, pb + 0x108ULL + (uint64_t)i, 1, &ch); name[i] = (uint8_t)ch; }
    if (memcmp(name, "OC-RISC-V VirtIO Tablet", 23) != 0) { fprintf(stderr, "vinp: name '%.24s'\n", name); return 1; }
    ocriscv_virtio_input_push_mouse_move(ptr, 100, 200);
    if (ocriscv_virtio_input_pending_count(ptr) != 3U) { fprintf(stderr, "vinp: pending %u\n", ocriscv_virtio_input_pending_count(ptr)); return 1; }
    ocriscv_virtio_input_release_all_keys(kbd);
    if (ocriscv_virtio_input_is_key_pressed(kbd, 30)) return 1;
    ocriscv_virtio_input_destroy(ptr);
    ocriscv_virtio_input_destroy(kbd);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}

static int g_gpu_present = 0; static int g_gpu_w = 0, g_gpu_h = 0;
static void gpu_present_cb(void *user, const uint32_t *xrgb, int w, int h, int y0, int y1) {
    (void)user; (void)xrgb; (void)y0; (void)y1;
    g_gpu_present++; g_gpu_w = w; g_gpu_h = h;
}
static uint32_t gpu_cmd(ocriscv_machine_t *m, uint64_t dbase, uint64_t desc, uint64_t avail, uint64_t used,
                        uint16_t *avail_idx, const uint8_t *req, uint32_t req_len, uint8_t *resp, uint32_t resp_cap) {
    (void)used;
    uint64_t reqbuf = 0x80000000ULL + 0x10000ULL, respbuf = 0x80000000ULL + 0x20000ULL;
    ocriscv_ram_write(m, reqbuf, req, req_len);
    write_desc(m, desc, reqbuf, req_len, 1, 1);
    write_desc(m, desc + 16ULL, respbuf, resp_cap, 2, 0);
    avail_add(m, avail, avail_idx, 0);
    wr32(m, dbase + 0x50, 0);
    ocriscv_ram_read(m, respbuf, resp, resp_cap);
    return resp_cap;
}
static int test_virtio_gpu(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_virtio_gpu_t *g = ocriscv_virtio_gpu_create(m, plic, OCRISCV_VIRTIO_GPU_IRQ,
                                                         OCRISCV_VIRTIO_GPU_BASE_ADDR, 64, 32);
    if (!m || !plic || !g) return 1;
    g_gpu_present = 0; g_gpu_w = g_gpu_h = 0;
    ocriscv_virtio_gpu_set_present_callback(g, gpu_present_cb, NULL);
    ocriscv_machine_add_device(m, ocriscv_virtio_gpu_device(g));
    uint64_t dbase = OCRISCV_VIRTIO_GPU_BASE_ADDR;
    uint64_t desc = base + 0x1000, avail = base + 0x2000, used = base + 0x3000;
    setup_queue(m, dbase, 0, desc, avail, used, 8); wr32(m, dbase + 0x44, 1);
    wr32(m, dbase + 0x70, 1 | 2 | 4);
    uint16_t idx = 0; uint8_t req[256], resp[512];
    memset(req, 0, sizeof(req)); req[0] = 0x00; req[1] = 0x01; /* GET_DISPLAY_INFO */
    gpu_cmd(m, dbase, desc, avail, used, &idx, req, 24, resp, sizeof(resp));
    uint32_t rtype = (uint32_t)resp[0] | ((uint32_t)resp[1] << 8) | ((uint32_t)resp[2] << 16) | ((uint32_t)resp[3] << 24);
    if (rtype != 0x1101U) { fprintf(stderr, "vgpu: display info type %x\n", rtype); return 1; }
    if (ocriscv_virtio_gpu_display_width(g) != 64U || ocriscv_virtio_gpu_display_height(g) != 32U) return 1;
    /* CREATE_2D id=1 B8G8R8A8 2x2 */
    memset(req, 0, sizeof(req)); req[0] = 0x01; req[1] = 0x01; /* 0x0101 */
    req[24] = 1; req[28] = 1; req[32] = 2; req[36] = 2;
    gpu_cmd(m, dbase, desc, avail, used, &idx, req, 40, resp, sizeof(resp));
    rtype = (uint32_t)resp[0] | ((uint32_t)resp[1] << 8) | ((uint32_t)resp[2] << 16) | ((uint32_t)resp[3] << 24);
    if (rtype != 0x1100U) { fprintf(stderr, "vgpu: create type %x\n", rtype); return 1; }
    /* backing buffer with 2x2 BGRA pixels */
    uint64_t pixbuf = base + 0x8000;
    uint8_t px[16] = { 0x11,0x22,0x33,0xFF, 0,0,0,0, 0,0,0,0, 0,0,0,0 };
    ocriscv_ram_write(m, pixbuf, px, 16);
    memset(req, 0, sizeof(req)); req[0] = 0x06; req[1] = 0x01; /* ATTACH_BACKING 0x0106 */
    req[24] = 1; req[28] = 1;
    memcpy(req + 32, &pixbuf, 8); req[40] = 16; req[41] = 0; req[42] = 0; req[43] = 0;
    gpu_cmd(m, dbase, desc, avail, used, &idx, req, 48, resp, sizeof(resp));
    /* TRANSFER_TO_HOST_2D 0x0105: rx=0 ry=0 rw=2 rh=2 off=0 id=1 */
    memset(req, 0, sizeof(req)); req[0] = 0x05; req[1] = 0x01; req[24]=0; req[28]=0; req[32]=2; req[36]=2; req[40]=0; req[48]=1;
    gpu_cmd(m, dbase, desc, avail, used, &idx, req, 56, resp, sizeof(resp));
    /* SET_SCANOUT 0x0103: 0,0,2,2 scanout 0 id 1 */
    memset(req, 0, sizeof(req)); req[0] = 0x03; req[1] = 0x01; req[24]=0; req[28]=0; req[32]=2; req[36]=2; req[40]=0; req[44]=1;
    gpu_cmd(m, dbase, desc, avail, used, &idx, req, 48, resp, sizeof(resp));
    if (!ocriscv_virtio_gpu_has_active_scanout(g) || !ocriscv_virtio_gpu_has_visible_scanout(g)) { fprintf(stderr, "vgpu: scanout inactive\n"); return 1; }
    /* RESOURCE_FLUSH 0x0104 */
    memset(req, 0, sizeof(req)); req[0] = 0x04; req[1] = 0x01; req[24]=0; req[28]=0; req[32]=2; req[36]=2; req[40]=1;
    gpu_cmd(m, dbase, desc, avail, used, &idx, req, 48, resp, sizeof(resp));
    uint32_t pix = 0;
    if (!ocriscv_virtio_gpu_get_scanout_pixel(g, 0, 0, &pix) || pix != 0xFF332211U) { fprintf(stderr, "vgpu: pixel %x\n", pix); return 1; }
    if (ocriscv_virtio_gpu_scanout_width(g) != 2U || ocriscv_virtio_gpu_scanout_height(g) != 2U) return 1;
    if (ocriscv_virtio_gpu_total_flushes(g) != 1U || ocriscv_virtio_gpu_total_display_queries(g) != 1U) return 1;
    if (g_gpu_present == 0 || g_gpu_w != 2 || g_gpu_h != 2) { fprintf(stderr, "vgpu: present %d %dx%d\n", g_gpu_present, g_gpu_w, g_gpu_h); return 1; }
    ocriscv_virtio_gpu_destroy(g);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}


static int test_pflash(void) {
    const uint64_t base = 0x80000000ULL;
    const uint32_t fsize = 256U * 1024U;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    if (!m) return 1;
    ocriscv_pflash_t *pf = ocriscv_pflash_create(m, 1, OCRISCV_PFLASH1_BASE_ADDR, fsize, false, 0xFF);
    if (!pf) return 1;
    if (!ocriscv_machine_add_device(m, ocriscv_pflash_device(pf))) return 1;
    uint64_t pbase = OCRISCV_PFLASH1_BASE_ADDR;
    if (!ocriscv_pflash_is_array_mode(pf)) return 1;
    if (rd32(m, pbase) != 0xFFFFFFFFU) { fprintf(stderr, "pflash: initial read\n"); return 1; }
    /* Read ID */
    wr32(m, pbase, 0x90);
    if (ocriscv_pflash_is_array_mode(pf) || ocriscv_pflash_cfi_mode(pf) != OCRISCV_PFLASH_MODE_READ_ID) return 1;
    if (rd32(m, pbase + 0) != 0x00890089U || rd32(m, pbase + 4) != 0x00180018U) {
        fprintf(stderr, "pflash: id %08x %08x\n", rd32(m, pbase), rd32(m, pbase + 4)); return 1;
    }
    /* CFI query */
    wr32(m, pbase, 0x98);
    if (rd32(m, pbase + 0x40) != 0x00510051U) { fprintf(stderr, "pflash: cfi Q %08x\n", rd32(m, pbase + 0x40)); return 1; }
    if (rd32(m, pbase + 0x27U * 4U) != 0x00120012U) { fprintf(stderr, "pflash: cfi log2 %08x\n", rd32(m, pbase + 0x27U*4U)); return 1; }
    /* Status + read array */
    wr32(m, pbase, 0x70);
    if (rd32(m, pbase) != 0x00800080U) { fprintf(stderr, "pflash: status %08x\n", rd32(m, pbase)); return 1; }
    wr32(m, pbase, 0xFF);
    if (!ocriscv_pflash_is_array_mode(pf)) return 1;
    /* Word program (NOR AND semantics) */
    wr32(m, pbase + 0x100, 0x40);
    wr32(m, pbase + 0x100, 0x12345678);
    wr32(m, pbase + 0x100, 0xFF);
    if (rd32(m, pbase + 0x100) != 0x12345678U) { fprintf(stderr, "pflash: program %08x\n", rd32(m, pbase + 0x100)); return 1; }
    wr32(m, pbase + 0x100, 0x40);
    wr32(m, pbase + 0x100, 0xF0F0F0F0U);
    wr32(m, pbase + 0x100, 0xFF);
    if (rd32(m, pbase + 0x100) != 0x10305070U) { fprintf(stderr, "pflash: nor and %08x\n", rd32(m, pbase + 0x100)); return 1; }
    if (!ocriscv_pflash_is_dirty(pf) || ocriscv_pflash_dirty_generation(pf) < 2ULL) return 1;
    /* Buffered write 2 words */
    wr32(m, pbase + 0x200, 0xE8);
    wr32(m, pbase + 0x200, 0x01);
    wr32(m, pbase + 0x200, 0x11111111U);
    wr32(m, pbase + 0x204, 0x22222222U);
    wr32(m, pbase + 0x208, 0xD0);
    wr32(m, pbase, 0xFF);
    if (rd32(m, pbase + 0x200) != 0x11111111U || rd32(m, pbase + 0x204) != 0x22222222U) {
        fprintf(stderr, "pflash: wbuf %08x %08x\n", rd32(m, pbase + 0x200), rd32(m, pbase + 0x204)); return 1;
    }
    /* Sector erase */
    wr32(m, pbase, 0x20);
    wr32(m, pbase, 0xD0);
    wr32(m, pbase, 0xFF);
    if (rd32(m, pbase + 0x100) != 0xFFFFFFFFU || rd32(m, pbase + 0x200) != 0xFFFFFFFFU) {
        fprintf(stderr, "pflash: erase\n"); return 1;
    }
    /* Raw APIs */
    uint8_t raw[16];
    const uint8_t pat[8] = {1,2,3,4,5,6,7,8};
    if (!ocriscv_pflash_write_raw(pf, 0x8000, pat, 8) || !ocriscv_pflash_read_raw(pf, 0x8000, raw, 8) ||
        memcmp(raw, pat, 8) != 0) { fprintf(stderr, "pflash: raw rw\n"); return 1; }
    if (ocriscv_pflash_allocated_page_count(pf) < 1U) return 1;
    if (!ocriscv_pflash_fill(pf, 0x8000, 8, 0xAA) || !ocriscv_pflash_read_raw(pf, 0x8000, raw, 8) ||
        raw[0] != 0xAA || raw[7] != 0xAA) { fprintf(stderr, "pflash: fill\n"); return 1; }
    if (ocriscv_pflash_crc32(pf) == 0U) return 1;
    ocriscv_pflash_clear_dirty(pf);
    if (ocriscv_pflash_is_dirty(pf)) return 1;
    /* Read-only flash rejects program */
    ocriscv_pflash_t *ro = ocriscv_pflash_create(m, 0, OCRISCV_PFLASH0_BASE_ADDR, fsize, true, 0x00);
    if (!ro) return 1;
    ocriscv_machine_add_device(m, ocriscv_pflash_device(ro));
    wr32(m, OCRISCV_PFLASH0_BASE_ADDR, 0x40);
    wr32(m, OCRISCV_PFLASH0_BASE_ADDR, 0xAA);
    wr32(m, OCRISCV_PFLASH0_BASE_ADDR, 0x70);
    if ((rd32(m, OCRISCV_PFLASH0_BASE_ADDR) & 0xFFU) != 0x90U) {
        fprintf(stderr, "pflash: ro status %08x\n", rd32(m, OCRISCV_PFLASH0_BASE_ADDR)); return 1;
    }
    wr32(m, OCRISCV_PFLASH0_BASE_ADDR, 0xFF);
    if (rd32(m, OCRISCV_PFLASH0_BASE_ADDR) != 0U) return 1;
    ocriscv_pflash_destroy(ro);
    ocriscv_pflash_destroy(pf);
    ocriscv_destroy(m);
    return 0;
}


typedef struct {
    uint8_t playback[256]; size_t playback_len;
    uint8_t capture_fill[256]; size_t capture_fill_len;
    bool closed; bool pb_active; bool cap_active;
} test_audio_host_t;
static bool tah_closed(void *u) { return ((test_audio_host_t *)u)->closed; }
static bool tah_write(void *u, const void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    test_audio_host_t *h = (test_audio_host_t *)u; (void)rate; (void)ch;
    if (h->playback_len + bytes <= sizeof(h->playback)) { memcpy(h->playback + h->playback_len, pcm, bytes); h->playback_len += bytes; }
    return true;
}
static size_t tah_read(void *u, void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    test_audio_host_t *h = (test_audio_host_t *)u; (void)rate; (void)ch;
    size_t n = bytes < sizeof(h->capture_fill) ? bytes : sizeof(h->capture_fill);
    if (h->capture_fill_len < n) {
        for (size_t i = h->capture_fill_len; i < n; ++i)
            h->capture_fill[i] = (uint8_t)((i & 1) ? 0x10 : 0x00);
        h->capture_fill_len = n;
    }
    memcpy(pcm, h->capture_fill, n);
    return n;
}
static void tah_active(void *u, bool pb, bool cap) {
    test_audio_host_t *h = (test_audio_host_t *)u; h->pb_active = pb; h->cap_active = cap;
}
static void sound_put_le32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static int test_virtio_sound(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    test_audio_host_t h; memset(&h, 0, sizeof(h));
    ocriscv_audio_host_t ah = { .user = &h, .is_closed = tah_closed, .write_playback_le = tah_write,
                                .read_capture_le = tah_read, .set_stream_active = tah_active };
    ocriscv_virtio_sound_t *snd = ocriscv_virtio_sound_create(m, plic, OCRISCV_VIRTIO_SOUND_IRQ,
                                                              OCRISCV_VIRTIO_SOUND_BASE_ADDR, &ah);
    if (!m || !plic || !snd) return 1;
    ocriscv_machine_add_device(m, ocriscv_virtio_sound_device(snd));
    uint64_t b = OCRISCV_VIRTIO_SOUND_BASE_ADDR;
    if (rd32(m, b) != 0x74726976U || rd32(m, b + 8) != 0x19U) return 1;
    uint64_t cfgv = 0;
    if (!ocriscv_machine_mmio_read(m, b + 0x104ULL, 4, &cfgv) || (uint32_t)cfgv != 2U) return 1;
    if (!ocriscv_machine_mmio_read(m, b + 0x10CULL, 4, &cfgv) || (uint32_t)cfgv != 4U) return 1;
    uint64_t cdesc = base + 0x1000, cav = base + 0x2000, cused = base + 0x3000;
    uint64_t reqbuf = base + 0x4000, respbuf = base + 0x5000;
    setup_queue(m, b, 0, cdesc, cav, cused, 8); wr32(m, b + 0x44, 1);
    wr32(m, b + 0x70, 1 | 2 | 4);
    uint16_t cidx = 0;
    uint8_t req[64], resp[1028];
    /* PCM_INFO for 2 streams */
    memset(req, 0, sizeof(req)); sound_put_le32(req, 0x100); sound_put_le32(req + 4, 0);
    sound_put_le32(req + 8, 2); sound_put_le32(req + 12, 32);
    write_desc(m, cdesc, reqbuf, 16, 1, 1);
    write_desc(m, cdesc + 16, respbuf, 4 + 2 * 32, 2, 0);
    ocriscv_ram_write(m, reqbuf, req, 16);
    avail_add(m, cav, &cidx, 0);
    wr32(m, b + 0x50, 0);
    ocriscv_ram_read(m, respbuf, resp, 4 + 64);
    if ((uint32_t)(resp[0] | (resp[1]<<8) | (resp[2]<<16) | (resp[3]<<24)) != 0x8000U) { fprintf(stderr, "vsnd: pcm info\n"); return 1; }
    if (resp[4 + 24] != 0 || resp[4 + 32 + 24] != 1 || resp[4 + 32 + 25] != 1) { fprintf(stderr, "vsnd: pcm info fields\n"); return 1; }
    /* SET_PARAMS playback 48k stereo S16 */
    memset(req, 0, sizeof(req)); sound_put_le32(req, 0x101); sound_put_le32(req + 4, 0);
    sound_put_le32(req + 8, 1920); sound_put_le32(req + 12, 1920); req[20] = 2; req[21] = 5; req[22] = 7;
    write_desc(m, cdesc, reqbuf, 24, 1, 1); write_desc(m, cdesc + 16, respbuf, 4, 2, 0);
    ocriscv_ram_write(m, reqbuf, req, 24); avail_add(m, cav, &cidx, 0); wr32(m, b + 0x50, 0);
    ocriscv_ram_read(m, respbuf, resp, 4);
    if (resp[0] != 0 || resp[1] != 0x80) { fprintf(stderr, "vsnd: set params\n"); return 1; }
    /* PREPARE + START playback */
    for (int cmd = 0; cmd < 2; ++cmd) {
        memset(req, 0, sizeof(req)); sound_put_le32(req, cmd == 0 ? 0x102 : 0x104); sound_put_le32(req + 4, 0);
        write_desc(m, cdesc, reqbuf, 8, 1, 1); write_desc(m, cdesc + 16, respbuf, 4, 2, 0);
        ocriscv_ram_write(m, reqbuf, req, 8); avail_add(m, cav, &cidx, 0); wr32(m, b + 0x50, 0);
        ocriscv_ram_read(m, respbuf, resp, 4);
        if (resp[0] != 0 || resp[1] != 0x80) { fprintf(stderr, "vsnd: prep/start %d\n", cmd); return 1; }
    }
    if (ocriscv_virtio_sound_stream_state(snd, 0) != 3 || !h.pb_active) { fprintf(stderr, "vsnd: running\n"); return 1; }
    /* TX queue 2: 4-byte stream header + 12-byte PCM */
    uint64_t txdesc = base + 0x6000, txavail = base + 0x7000, txused = base + 0x8000;
    setup_queue(m, b, 2, txdesc, txavail, txused, 8); wr32(m, b + 0x44, 1);
    uint64_t txdata = base + 0x9000;
    uint8_t pcm[16] = {0}; sound_put_le32(pcm, 0); pcm[4]=0xE8; pcm[5]=0x03; pcm[6]=0xE8; pcm[7]=0x03; /* 1000,1000 */
    ocriscv_ram_write(m, txdata, pcm, 16);
    write_desc(m, txdesc, txdata, 16, 1, 1);
    write_desc(m, txdesc + 16, respbuf, 8, 2, 0);
    uint16_t txidx = 0; avail_add(m, txavail, &txidx, 0);
    wr32(m, b + 0x50, 2);
    if (h.playback_len != 12 || ocriscv_virtio_sound_tx_transfers_completed(snd) != 1ULL) {
        fprintf(stderr, "vsnd: tx len=%zu done=%llu\n", h.playback_len, (unsigned long long)ocriscv_virtio_sound_tx_transfers_completed(snd)); return 1;
    }
    ocriscv_ram_read(m, respbuf, resp, 8);
    if ((resp[0] | (resp[1]<<8)) != 0x8000U) { fprintf(stderr, "vsnd: tx status\n"); return 1; }
    /* Mixer write playback volume 50/25 + STOP/START resets pacing */
    memset(req, 0, sizeof(req)); sound_put_le32(req, 0x303); sound_put_le32(req + 4, 0);
    sound_put_le32(req + 8, 50); sound_put_le32(req + 12, 25);
    write_desc(m, cdesc, reqbuf, 16, 1, 1); write_desc(m, cdesc + 16, respbuf, 4, 2, 0);
    ocriscv_ram_write(m, reqbuf, req, 16); avail_add(m, cav, &cidx, 0); wr32(m, b + 0x50, 0);
    ocriscv_ram_read(m, respbuf, resp, 4);
    if (resp[0] != 0 || resp[1] != 0x80 || ocriscv_virtio_sound_playback_volume_left(snd) != 50 ||
        ocriscv_virtio_sound_playback_volume_right(snd) != 25) { fprintf(stderr, "vsnd: ctl vol\n"); return 1; }
    for (int cmd = 0; cmd < 2; ++cmd) {
        memset(req, 0, sizeof(req)); sound_put_le32(req, cmd == 0 ? 0x105 : 0x104); sound_put_le32(req + 4, 0);
        write_desc(m, cdesc, reqbuf, 8, 1, 1); write_desc(m, cdesc + 16, respbuf, 4, 2, 0);
        ocriscv_ram_write(m, reqbuf, req, 8); avail_add(m, cav, &cidx, 0); wr32(m, b + 0x50, 0);
        ocriscv_ram_read(m, respbuf, resp, 4);
    }
    h.playback_len = 0;
    write_desc(m, txdesc, txdata, 16, 1, 1);
    write_desc(m, txdesc + 16, respbuf, 8, 2, 0);
    avail_add(m, txavail, &txidx, 0);
    wr32(m, b + 0x50, 2);
    ocriscv_virtio_sound_poll_at(snd, 0xFFFFFFFFFFFFFFFFULL);
    if (h.playback_len != 12) {
        /* monotonic poll inside notify may already have completed; just verify buffer scaled */
        fprintf(stderr, "vsnd: second tx len=%zu\n", h.playback_len); return 1;
    }
    int16_t sl = (int16_t)((uint16_t)h.playback[0] | ((uint16_t)h.playback[1] << 8));
    int16_t sr = (int16_t)((uint16_t)h.playback[2] | ((uint16_t)h.playback[3] << 8));
    if (sl != 500 || sr != 250) { fprintf(stderr, "vsnd: mixer %d %d\n", sl, sr); return 1; }
    /* Capture setup stereo->mono 48k */
    memset(req, 0, sizeof(req)); sound_put_le32(req, 0x101); sound_put_le32(req + 4, 1);
    sound_put_le32(req + 8, 1920); sound_put_le32(req + 12, 1920); req[20] = 1; req[21] = 5; req[22] = 7;
    write_desc(m, cdesc, reqbuf, 24, 1, 1); write_desc(m, cdesc + 16, respbuf, 4, 2, 0);
    ocriscv_ram_write(m, reqbuf, req, 24); avail_add(m, cav, &cidx, 0); wr32(m, b + 0x50, 0);
    ocriscv_ram_read(m, respbuf, resp, 4);
    for (int cmd = 0; cmd < 2; ++cmd) {
        memset(req, 0, sizeof(req)); sound_put_le32(req, cmd == 0 ? 0x102 : 0x104); sound_put_le32(req + 4, 1);
        write_desc(m, cdesc, reqbuf, 8, 1, 1); write_desc(m, cdesc + 16, respbuf, 4, 2, 0);
        ocriscv_ram_write(m, reqbuf, req, 8); avail_add(m, cav, &cidx, 0); wr32(m, b + 0x50, 0);
        ocriscv_ram_read(m, respbuf, resp, 4);
    }
    uint64_t rxdesc = base + 0xA000, rxavail = base + 0xB000, rxused = base + 0xC000, rxdata = base + 0xD000;
    setup_queue(m, b, 3, rxdesc, rxavail, rxused, 8); wr32(m, b + 0x44, 1);
    uint8_t hdr[4] = {0}; sound_put_le32(hdr, 1);
    ocriscv_ram_write(m, rxdata, hdr, 4);
    write_desc(m, rxdesc, rxdata, 4, 1, 1);
    write_desc(m, rxdesc + 16, rxdata + 16, 12, 2, 0); /* 4 bytes PCM + 8 status */
    uint16_t rxidx = 0; avail_add(m, rxavail, &rxidx, 0);
    wr32(m, b + 0x50, 3);
    if (ocriscv_virtio_sound_rx_transfers_completed(snd) != 1ULL) { fprintf(stderr, "vsnd: rx not done\n"); return 1; }
    uint8_t rxpkt[12]; ocriscv_ram_read(m, rxdata + 16, rxpkt, 12);
    if ((rxpkt[0] != 0x00 || rxpkt[1] != 0x10) || (rxpkt[4] != 0 || rxpkt[5] != 0x80)) {
        fprintf(stderr, "vsnd: rx data %02x%02x status %02x%02x\n", rxpkt[0], rxpkt[1], rxpkt[4], rxpkt[5]); return 1;
    }
    ocriscv_virtio_sound_destroy(snd);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}


static int g_scsi_eject = -1;
static void scsi_eject_cb(void *u, int target) { (void)u; g_scsi_eject = target; }
static void scsi_put_be16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)(v>>8); p[1]=(uint8_t)v; }
static uint32_t scsi_rd_le32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static int test_virtio_scsi(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 2ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_virtio_scsi_t *sc = ocriscv_virtio_scsi_create(m, plic, OCRISCV_VIRTIO_SCSI_IRQ,
                                                           OCRISCV_VIRTIO_SCSI_BASE_ADDR);
    if (!m || !plic || !sc) return 1;
    ocriscv_machine_add_device(m, ocriscv_virtio_scsi_device(sc));
    uint8_t disk[1024];
    for (int i = 0; i < 1024; ++i) disk[i] = (uint8_t)(i * 3 + 5);
    ocriscv_block_backend_t *be = ocriscv_block_backend_memory_create(disk, sizeof(disk), false, false);
    uint8_t floppy[512]; memset(floppy, 0x55, sizeof(floppy));
    ocriscv_block_backend_t *fbe = ocriscv_block_backend_memory_create(floppy, sizeof(floppy), false, false);
    if (!be || !fbe) return 1;
    ocriscv_virtio_scsi_set_eject_callback(sc, scsi_eject_cb, NULL);
    if (!ocriscv_virtio_scsi_attach_target(sc, 16, OCRISCV_SCSI_TARGET_HDD, be, "TEST DISK", "hdd0", false, false)) return 1;
    if (!ocriscv_virtio_scsi_attach_target(sc, 8, OCRISCV_SCSI_TARGET_FLOPPY, fbe, "FLOPPY", "fd0", false, false)) return 1;
    if (ocriscv_virtio_scsi_target_count(sc) != 2 || !ocriscv_virtio_scsi_target_has_media(sc, 16) ||
        ocriscv_virtio_scsi_find_free_target(sc, 8, 8) != -1) return 1;
    uint64_t b = OCRISCV_VIRTIO_SCSI_BASE_ADDR;
    if (rd32(m, b) != 0x74726976U || rd32(m, b + 8) != 8U) return 1;
    uint64_t cfgv = 0;
    if (!ocriscv_machine_mmio_read(m, b + 0x100ULL + 30ULL, 1, &cfgv) || (uint32_t)cfgv != 23U) return 1;
    uint64_t rdesc = base + 0x1000, rav = base + 0x2000, rused = base + 0x3000;
    uint64_t edesc = base + 0x4000, eav = base + 0x5000, eused = base + 0x6000;
    setup_queue(m, b, 2, rdesc, rav, rused, 8); wr32(m, b + 0x44, 1);
    setup_queue(m, b, 1, edesc, eav, eused, 8); wr32(m, b + 0x44, 1);
    wr32(m, b + 0x70, 1 | 2 | 4);
    if (!ocriscv_virtio_scsi_driver_ready(sc)) { fprintf(stderr, "vscsi: not ready\n"); return 1; }
    uint64_t reqbuf = base + 0x10000, datain = base + 0x20000, respbuf = base + 0x40000;
    uint16_t aidx = 0; uint8_t resp[128], sense[24], data[512];
    /* helper via local repeated block for INQUIRY */
    uint8_t hdr[51]; memset(hdr, 0, sizeof(hdr)); hdr[0] = 1; hdr[1] = 16; hdr[19] = 0x12;
    scsi_put_be16(hdr + 19 + 3, 36);
    ocriscv_ram_write(m, reqbuf, hdr, 51);
    write_desc(m, rdesc, reqbuf, 51, 1, 1);
    write_desc(m, rdesc + 16, respbuf, 108, 3, 2);
    write_desc(m, rdesc + 32, datain, 36, 2, 0);
    avail_add(m, rav, &aidx, 0);
    wr32(m, b + 0x50, 2);
    ocriscv_ram_read(m, respbuf, resp, 108);
    ocriscv_ram_read(m, datain, data, 36);
    if (resp[10] != 0 || resp[11] != 0 || scsi_rd_le32(resp) != 0) { fprintf(stderr, "vscsi: inquiry status %u %u\n", resp[10], resp[11]); return 1; }
    if (data[1] != 0 || memcmp(data + 8, "OCRISCV", 7) != 0 || memcmp(data + 16, "TEST DISK", 9) != 0) {
        fprintf(stderr, "vscsi: inquiry data '%.8s' '%.16s'\n", data + 8, data + 16); return 1;
    }
    /* READ_CAPACITY_10 */
    memset(hdr, 0, sizeof(hdr)); hdr[0] = 1; hdr[1] = 16; hdr[19] = 0x25;
    ocriscv_ram_write(m, reqbuf, hdr, 51);
    write_desc(m, rdesc, reqbuf, 51, 1, 1);
    write_desc(m, rdesc + 16, respbuf, 108, 3, 2);
    write_desc(m, rdesc + 32, datain, 8, 2, 0);
    avail_add(m, rav, &aidx, 0); wr32(m, b + 0x50, 2);
    ocriscv_ram_read(m, respbuf, resp, 108); ocriscv_ram_read(m, datain, data, 8);
    uint32_t last_lba = ((uint32_t)data[0]<<24)|((uint32_t)data[1]<<16)|((uint32_t)data[2]<<8)|data[3];
    uint32_t blk_sz = ((uint32_t)data[4]<<24)|((uint32_t)data[5]<<16)|((uint32_t)data[6]<<8)|data[7];
    if (resp[10] != 0 || last_lba != 1U || blk_sz != 512U) { fprintf(stderr, "vscsi: capacity %u %u st=%u\n", last_lba, blk_sz, resp[10]); return 1; }
    /* READ_10 sector 0 */
    memset(hdr, 0, sizeof(hdr)); hdr[0] = 1; hdr[1] = 16; hdr[19] = 0x28; hdr[19 + 8] = 1;
    ocriscv_ram_write(m, reqbuf, hdr, 51);
    write_desc(m, rdesc, reqbuf, 51, 1, 1);
    write_desc(m, rdesc + 16, respbuf, 108, 3, 2);
    write_desc(m, rdesc + 32, datain, 512, 2, 0);
    avail_add(m, rav, &aidx, 0); wr32(m, b + 0x50, 2);
    ocriscv_ram_read(m, respbuf, resp, 108); ocriscv_ram_read(m, datain, data, 512);
    if (resp[10] != 0 || memcmp(data, disk, 512) != 0) { fprintf(stderr, "vscsi: read10 st=%u sl=%u sk=%u asc=%u ascq=%u\n", resp[10], scsi_rd_le32(resp), resp[14], resp[24], resp[25]); return 1; }
    /* WRITE_10 sector 1 + read back */
    uint8_t outdata[512]; for (int i = 0; i < 512; ++i) outdata[i] = (uint8_t)(0xA0 + i);
    memset(hdr, 0, sizeof(hdr)); hdr[0] = 1; hdr[1] = 16; hdr[19] = 0x2A; hdr[19 + 5] = 1; hdr[19 + 8] = 1;
    ocriscv_ram_write(m, reqbuf, hdr, 51 + 512);
    ocriscv_ram_write(m, reqbuf + 51, outdata, 512);
    write_desc(m, rdesc, reqbuf, 51 + 512, 1, 1);
    write_desc(m, rdesc + 16, respbuf, 108, 2, 0);
    avail_add(m, rav, &aidx, 0); wr32(m, b + 0x50, 2);
    ocriscv_ram_read(m, respbuf, resp, 108);
    if (resp[10] != 0 || memcmp(disk + 512, outdata, 512) != 0) { fprintf(stderr, "vscsi: write10 st=%u\n", resp[10]); return 1; }
    memset(hdr, 0, sizeof(hdr)); hdr[0] = 1; hdr[1] = 16; hdr[19] = 0x28; hdr[19 + 5] = 1; hdr[19 + 8] = 1;
    ocriscv_ram_write(m, reqbuf, hdr, 51);
    write_desc(m, rdesc, reqbuf, 51, 1, 1);
    write_desc(m, rdesc + 16, respbuf, 108, 3, 2);
    write_desc(m, rdesc + 32, datain, 512, 2, 0);
    avail_add(m, rav, &aidx, 0); wr32(m, b + 0x50, 2);
    ocriscv_ram_read(m, respbuf, resp, 108); ocriscv_ram_read(m, datain, data, 512);
    if (memcmp(data, outdata, 512) != 0) { fprintf(stderr, "vscsi: readback failed\n"); return 1; }
    /* invalid LBA -> CHECK CONDITION with sense 5/0x21 */
    memset(hdr, 0, sizeof(hdr)); hdr[0] = 1; hdr[1] = 16; hdr[19] = 0x28; hdr[19 + 5] = 99; hdr[19 + 8] = 1;
    ocriscv_ram_write(m, reqbuf, hdr, 51);
    write_desc(m, rdesc, reqbuf, 51, 1, 1);
    write_desc(m, rdesc + 16, respbuf, 108, 3, 2);
    write_desc(m, rdesc + 32, datain, 512, 2, 0);
    avail_add(m, rav, &aidx, 0); wr32(m, b + 0x50, 2);
    ocriscv_ram_read(m, respbuf, resp, 108);
    if (resp[10] != 2 || scsi_rd_le32(resp) != 18 || resp[12 + 2] != 5 || resp[12 + 12] != 0x21) {
        fprintf(stderr, "vscsi: check cond st=%u sl=%u sk=%u asc=%u\n", resp[10], scsi_rd_le32(resp), resp[14], resp[24]); return 1;
    }
    /* eventq rescan event via attach target 17 */
    uint64_t evbuf = base + 0x7000; write_desc(m, edesc, evbuf, 16, 2, 0);
    uint16_t eidx = 0; avail_add(m, eav, &eidx, 0);
    if (!ocriscv_virtio_scsi_attach_target(sc, 17, OCRISCV_SCSI_TARGET_HDD, NULL, "EMPTY", "", false, true)) return 1;
    if (ocriscv_virtio_scsi_pending_event_count(sc) != 0) { fprintf(stderr, "vscsi: event not flushed\n"); return 1; }
    uint8_t ev[16]; ocriscv_ram_read(m, evbuf, ev, 16);
    if (scsi_rd_le32(ev) != 1 || ev[4] != 1 || ev[5] != 17 || scsi_rd_le32(ev + 12) != 1) {
        fprintf(stderr, "vscsi: event payload %u %u %u %u\n", scsi_rd_le32(ev), ev[4], ev[5], scsi_rd_le32(ev + 12)); return 1;
    }
    /* guest eject on removable floppy */
    memset(hdr, 0, sizeof(hdr)); hdr[0] = 1; hdr[1] = 8; hdr[19] = 0x1B; hdr[19 + 4] = 0x02;
    ocriscv_ram_write(m, reqbuf, hdr, 51);
    write_desc(m, rdesc, reqbuf, 51, 1, 1);
    write_desc(m, rdesc + 16, respbuf, 108, 2, 0);
    avail_add(m, rav, &aidx, 0); wr32(m, b + 0x50, 2);
    int ej = -1;
    if (!ocriscv_virtio_scsi_pop_guest_eject(sc, &ej) || ej != 8 || g_scsi_eject != 8) {
        fprintf(stderr, "vscsi: eject %d %d\n", ej, g_scsi_eject); return 1;
    }
    (void)sense;
    ocriscv_virtio_scsi_destroy(sc);
    ocriscv_block_backend_destroy(be);
    ocriscv_block_backend_destroy(fbe);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}


static int g_gfx_present = 0; static int g_gfx_w = 0, g_gfx_h = 0;
static uint32_t g_gfx_px0 = 0;
static void gfx_present_cb(void *u, const uint32_t *xrgb, int w, int h, int y0, int y1) {
    (void)u; (void)y0; (void)y1;
    g_gfx_present++; g_gfx_w = w; g_gfx_h = h;
    g_gfx_px0 = xrgb[0];
}
static void mp_put_le16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void mp_put_le32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static uint32_t mp_rd32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static int test_gfx_device_and_channel(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 2ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_gfx_accel_t *gfx = ocriscv_gfx_accel_create(m, plic, OCRISCV_GFX_ACCEL_IRQ,
                                                        OCRISCV_GFX_ACCEL_BASE_ADDR, 128, 96);
    ocriscv_gfx_channel_t *ch = ocriscv_gfx_channel_create(m, plic, OCRISCV_GFX_CHANNEL_IRQ,
                                                            OCRISCV_GFX_CHANNEL_BASE_ADDR, gfx);
    if (!m || !plic || !gfx || !ch) return 1;
    ocriscv_machine_add_device(m, ocriscv_gfx_accel_device(gfx));
    ocriscv_machine_add_device(m, ocriscv_gfx_channel_device(ch));
    uint64_t gb = OCRISCV_GFX_ACCEL_BASE_ADDR;
    if (rd32(m, gb) != 0x3147434FU || (rd32(m, gb + 4) >> 16) != 1U) return 1;
    if (rd32(m, gb + 0x10) != 128U || rd32(m, gb + 0x14) != 96U) return 1;
    /* direct primitives */
    ocriscv_gfx_accel_set_present_callback(gfx, gfx_present_cb, NULL);
    ocriscv_gfx_accel_clear(gfx, 0x112233);
    if (ocriscv_gfx_accel_get_back_pixel_rgb24(gfx, 0, 0) != 0x112233) { fprintf(stderr, "gfx: clear\n"); return 1; }
    ocriscv_gfx_accel_fill_rect(gfx, 2, 2, 4, 4, 0xFFAABBCC, false);
    if (ocriscv_gfx_accel_get_back_pixel_rgb24(gfx, 3, 3) != 0xAABBCC) { fprintf(stderr, "gfx: fill\n"); return 1; }
    uint8_t blitpx[8] = { 0x33, 0x22, 0x11, 0, 0xFF, 0x00, 0x00, 0 };
    if (ocriscv_gfx_accel_blit_pixels(gfx, 10, 10, 2, 1, 8, OCRISCV_GFX_FMT_XRGB8888, blitpx, 8) != 0) return 1;
    if (ocriscv_gfx_accel_get_back_pixel_rgb24(gfx, 10, 10) != 0x112233 || ocriscv_gfx_accel_get_back_pixel_rgb24(gfx, 11, 10) != 0x0000FF) {
        fprintf(stderr, "gfx: blit %x %x\n", ocriscv_gfx_accel_get_back_pixel_rgb24(gfx,10,10), ocriscv_gfx_accel_get_back_pixel_rgb24(gfx,11,10)); return 1;
    }
    ocriscv_gfx_accel_draw_text(gfx, 0, 20, 0x00FF00, 0xFF000000, 1, "A");
    if (ocriscv_gfx_accel_get_back_pixel_rgb24(gfx, 3, 22) != 0x00FF00) {
        fprintf(stderr, "gfx: text %x\n", ocriscv_gfx_accel_get_back_pixel_rgb24(gfx, 3, 22)); return 1;
    }
    uint32_t curpx[4] = { 0xFFFF0000U, 0, 0, 0xFF00FF00U };
    if (ocriscv_gfx_accel_set_cursor(gfx, true, 5, 5, 2, 2, 0, 0, curpx) != 0) return 1;
    g_gfx_present = 0; g_gfx_px0 = 0;
    if (!ocriscv_gfx_accel_present(gfx, true)) return 1;
    if (!ocriscv_gfx_accel_has_presented_frame(gfx) || ocriscv_gfx_accel_frame_count(gfx) != 1ULL) return 1;
    if (g_gfx_present == 0 || g_gfx_w != 128 || g_gfx_h != 96) { fprintf(stderr, "gfx: present cb %d %d %d\n", g_gfx_present, g_gfx_w, g_gfx_h); return 1; }
    if (ocriscv_gfx_accel_last_present_dirty_tiles(gfx) <= 0) { fprintf(stderr, "gfx: dirty0\n"); return 1; }
    if (ocriscv_gfx_accel_get_front_pixel_rgb24(gfx, 10, 10) != 0x112233) return 1;
    /* second present with no changes -> skipped tiles */
    uint64_t ops_before = ocriscv_gfx_accel_total_draw_ops(gfx);
    ocriscv_gfx_accel_present(gfx, false);
    if (ocriscv_gfx_accel_total_draw_ops(gfx) != ops_before) return 1;
    /* MMIO GET_INFO + DMA blit */
    wr32(m, gb + 0x58, OCRISCV_GFX_OP_GET_INFO);
    if (rd32(m, gb + 0x30) != 128U || rd32(m, gb + 0x34) != 96U || rd32(m, gb + 0x38) != OCRISCV_GFX_CAPS_ALL) return 1;
    uint64_t dmabuf = base + 0x8000;
    uint8_t dpx[4] = { 0x33, 0x22, 0x11, 0xFF };
    ocriscv_ram_write(m, dmabuf, dpx, 4);
    wr32(m, gb + 0x30, 0); wr32(m, gb + 0x34, 0); wr32(m, gb + 0x38, 1); wr32(m, gb + 0x3C, 1);
    wr32(m, gb + 0x40, 4); wr32(m, gb + 0x44, OCRISCV_GFX_FMT_XRGB8888);
    wr32(m, gb + 0x50, (uint32_t)dmabuf); wr32(m, gb + 0x54, (uint32_t)(dmabuf >> 32));
    wr32(m, gb + 0x58, OCRISCV_GFX_OP_BLIT_RGBA);
    if (ocriscv_gfx_accel_get_back_pixel_rgb24(gfx, 0, 0) != 0x112233) return 1;
    /* Channel multiport handshake + OCG1 frames */
    uint64_t cb = OCRISCV_GFX_CHANNEL_BASE_ADDR;
    uint64_t rx_desc = base + 0x1000, rx_av = base + 0x2000, rx_used = base + 0x3000, rx_buf = base + 0x4000;
    uint64_t tx_desc = base + 0x5000, tx_av = base + 0x6000, tx_used = base + 0x7000, tx_buf = base + 0x8000;
    uint64_t crx_desc = base + 0x9000, crx_av = base + 0xA000, crx_used = base + 0xB000, crx_buf = base + 0xC000;
    uint64_t ctx_desc = base + 0xD000, ctx_av = base + 0xE000, ctx_used = base + 0xF000, ctx_buf = base + 0x10000;
    setup_queue(m, cb, 0, rx_desc, rx_av, rx_used, 8); wr32(m, cb + 0x44, 1);
    setup_queue(m, cb, 1, tx_desc, tx_av, tx_used, 8); wr32(m, cb + 0x44, 1);
    setup_queue(m, cb, 2, crx_desc, crx_av, crx_used, 8); wr32(m, cb + 0x44, 1);
    setup_queue(m, cb, 3, ctx_desc, ctx_av, ctx_used, 8); wr32(m, cb + 0x44, 1);
    wr32(m, cb + 0x70, 1 | 2 | 4);
    if (!ocriscv_gfx_channel_driver_ready(ch)) { fprintf(stderr, "gfxch: not ready\n"); return 1; }
    write_desc(m, crx_desc, crx_buf, 256, 2, 0);
    write_desc(m, crx_desc + 16, crx_buf + 256, 256, 2, 0);
    write_desc(m, crx_desc + 32, crx_buf + 512, 256, 2, 0);
    uint16_t crx_idx = 0, ctx_idx = 0, rx_idx = 0, tx_idx = 0;
    avail_add(m, crx_av, &crx_idx, 0); avail_add(m, crx_av, &crx_idx, 1); avail_add(m, crx_av, &crx_idx, 2);
    /* DEVICE_READY */
    uint8_t msg[8] = {0}; msg[4] = 0; msg[5] = 0; msg[6] = 1; msg[7] = 0;
    ocriscv_ram_write(m, ctx_buf, msg, 8);
    write_desc(m, ctx_desc, ctx_buf, 8, 0, 0);
    avail_add(m, ctx_av, &ctx_idx, 0);
    wr32(m, cb + 0x50, 3);
    uint8_t cbuf[512]; ocriscv_ram_read(m, crx_buf, cbuf, 16);
    if ((cbuf[4] | (cbuf[5] << 8)) != 1) { fprintf(stderr, "gfxch: dev add evt=%u\n", cbuf[4]); return 1; }
    /* PORT_READY -> PORT_NAME and PORT_OPEN */
    memset(msg, 0, 8); msg[4] = 3; msg[6] = 1;
    ocriscv_ram_write(m, ctx_buf, msg, 8);
    write_desc(m, ctx_desc, ctx_buf, 8, 0, 0);
    avail_add(m, ctx_av, &ctx_idx, 0);
    wr32(m, cb + 0x50, 3);
    if (!ocriscv_gfx_channel_port_ready(ch) || !ocriscv_gfx_channel_host_port_open(ch)) { fprintf(stderr, "gfxch: port ready\n"); return 1; }
    ocriscv_ram_read(m, crx_buf + 256, cbuf, 64);
    ocriscv_ram_read(m, crx_buf + 512, cbuf + 64, 16);
    if ((cbuf[4] | (cbuf[5] << 8)) != 7 || memcmp(cbuf + 8, "org.ocriscv.gfx", 16) != 0) {
        fprintf(stderr, "gfxch: port name evt=%u name='%.16s'\n", cbuf[4], cbuf + 8); return 1;
    }
    if ((cbuf[64 + 4] | (cbuf[64 + 5] << 8)) != 6 || cbuf[64 + 6] != 1) { fprintf(stderr, "gfxch: host open evt=%u\n", cbuf[68]); return 1; }
    /* PORT_OPEN guest */
    memset(msg, 0, 8); msg[4] = 6; msg[6] = 1;
    ocriscv_ram_write(m, ctx_buf, msg, 8);
    write_desc(m, ctx_desc, ctx_buf, 8, 0, 0);
    avail_add(m, ctx_av, &ctx_idx, 0);
    wr32(m, cb + 0x50, 3);
    if (!ocriscv_gfx_channel_guest_port_open(ch)) { fprintf(stderr, "gfxch: guest open\n"); return 1; }
    /* Post RX buffer and send OCG1 GET_INFO split into two TX descriptors */
    write_desc(m, rx_desc, rx_buf, 1024, 2, 0);
    avail_add(m, rx_av, &rx_idx, 0);
    uint8_t frame[36]; memset(frame, 0, sizeof(frame));
    mp_put_le32(frame, OCRISCV_GFX_MAGIC_OCG1); mp_put_le16(frame + 4, 1); mp_put_le16(frame + 6, OCRISCV_GFX_OP_GET_INFO);
    mp_put_le32(frame + 8, 7); mp_put_le32(frame + 12, 0);
    ocriscv_ram_write(m, tx_buf, frame, 8);
    ocriscv_ram_write(m, tx_buf + 16, frame + 8, 8);
    write_desc(m, tx_desc, tx_buf, 8, 1, 1);
    write_desc(m, tx_desc + 16, tx_buf + 16, 8, 0, 0);
    avail_add(m, tx_av, &tx_idx, 0);
    wr32(m, cb + 0x50, 1);
    uint8_t reply[256]; ocriscv_ram_read(m, rx_buf, reply, 44);
    if (ocriscv_gfx_channel_frames_received(ch) != 1ULL) { fprintf(stderr, "gfxch: frames=%llu\n", (unsigned long long)ocriscv_gfx_channel_frames_received(ch)); return 1; }
    if (mp_rd32(reply) != OCRISCV_GFX_MAGIC_OCG1 || mp_rd32(reply + 8) != 7U ||
        (uint16_t)(reply[6] | (reply[7] << 8)) != (OCRISCV_GFX_OP_GET_INFO | OCRISCV_GFX_FLAG_REPLY)) {
        fprintf(stderr, "gfxch: reply header %x %x %x\n", mp_rd32(reply), mp_rd32(reply+8), reply[6]); return 1;
    }
    if (mp_rd32(reply + 12) != 28U || mp_rd32(reply + 16) != 0U || mp_rd32(reply + 20) != 128U || mp_rd32(reply + 24) != 96U) {
        fprintf(stderr, "gfxch: info reply %u %u %u\n", mp_rd32(reply+12), mp_rd32(reply+20), mp_rd32(reply+24)); return 1;
    }
    /* Send CLEAR with WANT_REPLY */
    write_desc(m, rx_desc + 32, rx_buf + 1024, 1024, 2, 0);
    avail_add(m, rx_av, &rx_idx, 2);
    uint8_t clear_frame[20]; memset(clear_frame, 0, sizeof(clear_frame));
    mp_put_le32(clear_frame, OCRISCV_GFX_MAGIC_OCG1); mp_put_le16(clear_frame + 4, 1);
    mp_put_le16(clear_frame + 6, OCRISCV_GFX_OP_CLEAR | OCRISCV_GFX_FLAG_WANT_REPLY);
    mp_put_le32(clear_frame + 8, 9); mp_put_le32(clear_frame + 12, 4); mp_put_le32(clear_frame + 16, 0x445566);
    ocriscv_ram_write(m, tx_buf + 32, clear_frame, 20);
    write_desc(m, tx_desc + 32, tx_buf + 32, 20, 0, 0);
    avail_add(m, tx_av, &tx_idx, 2);
    wr32(m, cb + 0x50, 1);
    if (ocriscv_gfx_accel_get_back_pixel_rgb24(gfx, 1, 1) != 0x445566) { fprintf(stderr, "gfxch: clear cmd\n"); return 1; }
    ocriscv_ram_read(m, rx_buf + 1024, reply, 20);
    if (mp_rd32(reply + 16) != 0U) return 1;
    /* Close port */
    memset(msg, 0, 8); msg[4] = 6; msg[6] = 0;
    ocriscv_ram_write(m, ctx_buf, msg, 8);
    write_desc(m, ctx_desc, ctx_buf, 8, 0, 0);
    avail_add(m, ctx_av, &ctx_idx, 0);
    wr32(m, cb + 0x50, 3);
    if (ocriscv_gfx_channel_guest_port_open(ch) || ocriscv_gfx_accel_has_presented_frame(gfx)) {
        fprintf(stderr, "gfxch: close cleanup\n"); return 1;
    }
    ocriscv_gfx_channel_destroy(ch);
    ocriscv_gfx_accel_destroy(gfx);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}


typedef struct {
    int dispatch_calls;
    uint16_t last_opcode;
    int beep_freq, beep_dur;
    char beep_pattern[80];
    bool power_reboot; int power_calls;
    char push_name[64]; int push_argc; int64_t push_first;
    int close_calls;
} test_ocb_host_t;
static bool test_ocb_available(void *u) { (void)u; return true; }
static char *test_strdup(const char *s) { size_t n = strlen(s) + 1; char *d = (char *)malloc(n); if (d) memcpy(d, s, n); return d; }
static bool test_ocb_dispatch(void *u, uint16_t opcode, const ocriscv_oc_value_t *const *args, size_t argc,
                              ocriscv_oc_value_t ***out_results, size_t *out_count, char **out_error) {
    test_ocb_host_t *h = (test_ocb_host_t *)u;
    h->dispatch_calls++; h->last_opcode = opcode;
    (void)args; (void)argc;
    if (opcode == OCRISCV_OC_OP_COMPUTER_INFO) {
        ocriscv_oc_value_t *m = ocriscv_oc_value_map();
        ocriscv_oc_value_map_put(m, ocriscv_oc_value_string("address"), ocriscv_oc_value_string("bridge-test"));
        ocriscv_oc_value_map_put(m, ocriscv_oc_value_string("value"), ocriscv_oc_value_int(42));
        ocriscv_oc_value_t **arr = (ocriscv_oc_value_t **)calloc(1, sizeof(*arr));
        arr[0] = m;
        *out_results = arr; *out_count = 1;
        return true;
    }
    if (opcode == OCRISCV_OC_OP_COMPONENT_TYPE) {
        ocriscv_oc_value_t **res = (ocriscv_oc_value_t **)calloc(1, sizeof(*res));
        res[0] = ocriscv_oc_value_string("redstone");
        *out_results = res; *out_count = 1;
        return true;
    }
    if (out_error) {
        char msg[64]; snprintf(msg, sizeof(msg), "unknown opcode: 0x%x", opcode);
        *out_error = test_strdup(msg);
    }
    return false;
}
static void test_ocb_beep_tone(void *u, int f, int d) { test_ocb_host_t *h = (test_ocb_host_t *)u; h->beep_freq=f; h->beep_dur=d; }
static void test_ocb_beep_pat(void *u, const char *p) { test_ocb_host_t *h = (test_ocb_host_t *)u; strncpy(h->beep_pattern, p, 79); }
static void test_ocb_power(void *u, bool r) { test_ocb_host_t *h = (test_ocb_host_t *)u; h->power_reboot = r; h->power_calls++; }
static bool test_ocb_signal_push(void *u, const char *name, const ocriscv_oc_value_t *const *args, size_t argc) {
    test_ocb_host_t *h = (test_ocb_host_t *)u;
    strncpy(h->push_name, name, 63); h->push_argc = (int)argc;
    if (argc > 0 && args[0] && args[0]->tag == OCRISCV_OC_TAG_INT64) h->push_first = args[0]->u.i64;
    return true;
}
static void test_ocb_close(void *u) { ((test_ocb_host_t *)u)->close_calls++; }
static int test_oc_value_codec_api(void) {
    ocriscv_oc_value_t *map = ocriscv_oc_value_map();
    ocriscv_oc_value_map_put(map, ocriscv_oc_value_string("s"), ocriscv_oc_value_string("hello"));
    ocriscv_oc_value_map_put(map, ocriscv_oc_value_string("i"), ocriscv_oc_value_int(-1234567890123LL));
    ocriscv_oc_value_t *arr = ocriscv_oc_value_array();
    ocriscv_oc_value_array_append(arr, ocriscv_oc_value_double(3.25));
    ocriscv_oc_value_array_append(arr, ocriscv_oc_value_bool(true));
    ocriscv_oc_value_array_append(arr, ocriscv_oc_value_userdata(77));
    const uint8_t rawb[3] = {1,2,3};
    ocriscv_oc_value_t *vals[7];
    vals[0] = ocriscv_oc_value_nil();
    vals[1] = ocriscv_oc_value_bool(false);
    vals[2] = ocriscv_oc_value_int(42);
    vals[3] = ocriscv_oc_value_bytes(rawb, 3);
    vals[4] = map;
    vals[5] = arr;
    vals[6] = ocriscv_oc_value_double(1.5);
    ocriscv_oc_buf_t buf;
    if (!ocriscv_oc_tuple_encode((const ocriscv_oc_value_t *const *)vals, 7, &buf)) return 1;
    ocriscv_oc_value_t **dec = NULL; size_t n = 0;
    if (!ocriscv_oc_tuple_decode(buf.data, buf.len, &dec, &n) || n != 7 || dec[0]->tag != OCRISCV_OC_TAG_NIL ||
        dec[1]->tag != OCRISCV_OC_TAG_FALSE || dec[2]->u.i64 != 42 || dec[3]->u.bytes.len != 3 || dec[3]->u.bytes.data[2] != 3 ||
        dec[4]->u.map.count != 2 || dec[5]->u.array.count != 3 || dec[6]->u.f64 != 1.5) {
        fprintf(stderr, "ocv: roundtrip failed\n"); return 1;
    }
    if (strcmp(dec[5]->u.array.items[0]->u.f64 == 3.25 ? "x" : "", "x") != 0 || dec[5]->u.array.items[2]->u.handle != 77) return 1;
    ocriscv_oc_tuple_free(dec, n);
    ocriscv_oc_buf_free(&buf);
    for (int i = 0; i < 7; ++i) ocriscv_oc_value_destroy(vals[i]);
    if (ocriscv_oc_tuple_decode((const uint8_t *)"\x01\x00\x09", 3, &dec, &n)) return 1; /* unknown tag */
    return 0;
}
static int test_oc_bridge(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 2ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    test_ocb_host_t h; memset(&h, 0, sizeof(h));
    ocriscv_oc_bridge_host_t host = { .user = &h, .machine_available = test_ocb_available, .dispatch = test_ocb_dispatch,
        .signal_push = test_ocb_signal_push, .beep_tone = test_ocb_beep_tone, .beep_pattern = test_ocb_beep_pat,
        .power = test_ocb_power, .on_close = test_ocb_close };
    ocriscv_oc_bridge_t *b = ocriscv_oc_bridge_create(m, plic, OCRISCV_OC_BRIDGE_IRQ, OCRISCV_OC_BRIDGE_BASE_ADDR, &host);
    if (!m || !plic || !b) return 1;
    ocriscv_machine_add_device(m, ocriscv_oc_bridge_device(b));
    uint64_t mb = OCRISCV_OC_BRIDGE_BASE_ADDR;
    if (rd32(m, mb) != 0x74726976U || rd32(m, mb + 8) != 3U) return 1;
    /* setup 4 queues and buffers */
    uint64_t qd[4] = {base+0x1000, base+0x4000, base+0x7000, base+0xA000};
    uint64_t qa[4] = {base+0x2000, base+0x5000, base+0x8000, base+0xB000};
    uint64_t qu[4] = {base+0x3000, base+0x6000, base+0x9000, base+0xC000};
    for (int q = 0; q < 4; ++q) { setup_queue(m, mb, (uint32_t)q, qd[q], qa[q], qu[q], 8); wr32(m, mb + 0x44, 1); }
    wr32(m, mb + 0x70, 1 | 2 | 4);
    if (!ocriscv_oc_bridge_driver_ready(b)) { fprintf(stderr, "ocb: not ready\n"); return 1; }
    uint64_t crx_buf = base + 0x20000, ctx_buf = base + 0x30000;
    write_desc(m, qd[2], crx_buf, 512, 2, 0);
    write_desc(m, qd[2] + 16, crx_buf + 512, 512, 2, 0);
    write_desc(m, qd[2] + 32, crx_buf + 1024, 512, 2, 0);
    write_desc(m, qd[2] + 48, crx_buf + 1536, 512, 2, 0);
    uint16_t crx_idx = 0, ctx_idx = 0;
    for (int i = 0; i < 4; ++i) avail_add(m, qa[2], &crx_idx, (uint16_t)i);
    uint8_t msg[8];
    /* DEVICE_READY */
    memset(msg, 0, sizeof(msg)); msg[6] = 1;
    ocriscv_ram_write(m, ctx_buf, msg, 8);
    write_desc(m, qd[3], ctx_buf, 8, 0, 0); avail_add(m, qa[3], &ctx_idx, 0); wr32(m, mb + 0x50, 3);
    uint8_t cbuf[256]; ocriscv_ram_read(m, crx_buf, cbuf, 8);
    if ((cbuf[4] | (cbuf[5] << 8)) != 1) return 1;
    /* PORT_READY */
    memset(msg, 0, sizeof(msg)); msg[4] = 3; msg[6] = 1;
    ocriscv_ram_write(m, ctx_buf, msg, 8);
    write_desc(m, qd[3] + 16, ctx_buf, 8, 0, 0); avail_add(m, qa[3], &ctx_idx, 1); wr32(m, mb + 0x50, 3);
    ocriscv_ram_read(m, crx_buf + 512, cbuf, 64);
    if ((cbuf[4] | (cbuf[5] << 8)) != 7 || memcmp(cbuf + 8, "org.ocriscv.bridge", 18) != 0) {
        fprintf(stderr, "ocb: port name '%s' evt=%u\n", cbuf + 8, cbuf[4]); return 1;
    }
    /* PORT_OPEN */
    memset(msg, 0, sizeof(msg)); msg[4] = 6; msg[6] = 1;
    ocriscv_ram_write(m, ctx_buf, msg, 8);
    write_desc(m, qd[3] + 32, ctx_buf, 8, 0, 0); avail_add(m, qa[3], &ctx_idx, 2); wr32(m, mb + 0x50, 3);
    if (!ocriscv_oc_bridge_guest_port_open(b)) { fprintf(stderr, "ocb: guest open\n"); return 1; }
    uint64_t rx_buf = base + 0x40000, tx_buf = base + 0x60000;
    uint16_t tx_idx = 0, rx_idx = 0; uint8_t frame[1024], reply[4096];
    /* helper macro-like send RPC: use separate request slots in ring */
    #define OCB_SEND_REQ(op, reqid, vals, nvals) do { \
        ocriscv_oc_buf_t _pb; _pb.data=NULL; _pb.len=_pb.cap=0; \
        if ((nvals) > 0) { if (!ocriscv_oc_tuple_encode((const ocriscv_oc_value_t *const *)(vals), (nvals), &_pb)) return 1; } \
        size_t _fl = ocriscv_oc_bridge_build_frame(frame, sizeof(frame), (op), (reqid), _pb.data, _pb.len); \
        uint16_t _ts = (uint16_t)(tx_idx % 8); uint16_t _rs = (uint16_t)(rx_idx % 8); \
        ocriscv_ram_write(m, tx_buf + (uint64_t)_ts * 4096ULL, frame, _fl); \
        write_desc(m, qd[1] + (uint64_t)_ts * 16ULL, tx_buf + (uint64_t)_ts * 4096ULL, (uint32_t)_fl, 0, 0); \
        write_desc(m, qd[0] + (uint64_t)_rs * 16ULL, rx_buf + (uint64_t)_rs * 4096ULL, 4096, 2, 0); \
        avail_add(m, qa[1], &tx_idx, _ts); avail_add(m, qa[0], &rx_idx, _rs); \
        wr32(m, mb + 0x50, 1); \
        ocriscv_oc_buf_free(&_pb); \
    } while (0)
    /* PING */
    OCB_SEND_REQ(OCRISCV_OC_OP_PING, 1, NULL, 0);
    ocriscv_ram_read(m, rx_buf + 0ULL, reply, 64);
    {
        uint8_t *payload = reply + 16; size_t plen = (size_t)reply[12] | ((size_t)reply[13]<<8) | ((size_t)reply[14]<<16) | ((size_t)reply[15]<<24);
        ocriscv_oc_value_t **dv = NULL; size_t dn = 0;
        if (mp_rd32(reply) != 0x3142434FU || mp_rd32(reply + 8) != 1U || (uint16_t)(reply[6] | (reply[7]<<8)) != (0x8001U)) {
            fprintf(stderr, "ocb: ping header %x %x %x\n", mp_rd32(reply), mp_rd32(reply+8), reply[6]); return 1;
        }
        if (!ocriscv_oc_tuple_decode(payload, plen, &dv, &dn) || dn != 2 || dv[0]->tag != OCRISCV_OC_TAG_TRUE ||
            dv[1]->tag != OCRISCV_OC_TAG_STRING || strcmp(dv[1]->u.str.data, "pong") != 0) {
            fprintf(stderr, "ocb: ping payload dn=%zu\n", dn); return 1;
        }
        ocriscv_oc_tuple_free(dv, dn);
    }
    /* COMPUTER_INFO via host dispatch */
    OCB_SEND_REQ(OCRISCV_OC_OP_COMPUTER_INFO, 2, NULL, 0);
    ocriscv_ram_read(m, rx_buf + 4096ULL, reply, 256);
    {
        size_t plen = (size_t)reply[12] | ((size_t)reply[13]<<8) | ((size_t)reply[14]<<16) | ((size_t)reply[15]<<24);
        ocriscv_oc_value_t **dv = NULL; size_t dn = 0;
        if (!ocriscv_oc_tuple_decode(reply + 16, plen, &dv, &dn) || dn != 2 || dv[0]->tag != OCRISCV_OC_TAG_TRUE ||
            dv[1]->tag != OCRISCV_OC_TAG_MAP || dv[1]->u.map.count != 2) {
            fprintf(stderr, "ocb: info reply\n"); return 1;
        }
        ocriscv_oc_tuple_free(dv, dn);
    }
    if (h.dispatch_calls != 1 || h.last_opcode != OCRISCV_OC_OP_COMPUTER_INFO) return 1;
    /* BEEP pattern + POWER via no-payload reply */
    ocriscv_oc_value_t *a1[1] = { ocriscv_oc_value_string("T240L120") };
    OCB_SEND_REQ(OCRISCV_OC_OP_COMPUTER_BEEP, 3, a1, 1);
    ocriscv_oc_value_destroy(a1[0]);
    ocriscv_ram_read(m, rx_buf + 2 * 4096ULL, reply, 64);
    if (strcmp(h.beep_pattern, "T240L120") != 0) { fprintf(stderr, "ocb: beep pattern '%s'\n", h.beep_pattern); return 1; }
    ocriscv_oc_value_t *a2[1] = { ocriscv_oc_value_bool(true) };
    OCB_SEND_REQ(OCRISCV_OC_OP_COMPUTER_POWER, 4, a2, 1);
    ocriscv_oc_value_destroy(a2[0]);
    if (!h.power_reboot || h.power_calls != 1) return 1;
    /* SIGNAL_SUBSCRIBE true */
    ocriscv_oc_value_t *a3[1] = { ocriscv_oc_value_bool(true) };
    OCB_SEND_REQ(OCRISCV_OC_OP_SIGNAL_SUBSCRIBE, 5, a3, 1);
    ocriscv_oc_value_destroy(a3[0]);
    if (!ocriscv_oc_bridge_is_signal_subscribed(b)) { fprintf(stderr, "ocb: subscribe\n"); return 1; }
    /* SIGNAL_PULL with timeout then offer_signal matches */
    ocriscv_oc_value_t *a4[2] = { ocriscv_oc_value_int(5000), ocriscv_oc_value_string("foo") };
    OCB_SEND_REQ(OCRISCV_OC_OP_SIGNAL_PULL, 6, a4, 2);
    ocriscv_oc_value_destroy(a4[0]); ocriscv_oc_value_destroy(a4[1]);
    if (ocriscv_oc_bridge_pending_signal_wait_count(b) != 1) { fprintf(stderr, "ocb: wait count\n"); return 1; }
    ocriscv_oc_value_t *sa[1] = { ocriscv_oc_value_int(7) };
    if (!ocriscv_oc_bridge_offer_signal(b, "foo", (const ocriscv_oc_value_t *const *)sa, 1, true)) { fprintf(stderr, "ocb: offer wait\n"); return 1; }
    ocriscv_oc_value_destroy(sa[0]);
    ocriscv_ram_read(m, rx_buf + 5 * 4096ULL, reply, 256);
    {
        size_t plen = (size_t)reply[12] | ((size_t)reply[13]<<8) | ((size_t)reply[14]<<16) | ((size_t)reply[15]<<24);
        ocriscv_oc_value_t **dv = NULL; size_t dn = 0;
        if (!ocriscv_oc_tuple_decode(reply + 16, plen, &dv, &dn) || dn != 4 || dv[0]->tag != OCRISCV_OC_TAG_TRUE ||
            dv[1]->tag != OCRISCV_OC_TAG_TRUE || dv[2]->tag != OCRISCV_OC_TAG_STRING ||
            strcmp(dv[2]->u.str.data, "foo") != 0 ||
            dv[3]->tag != OCRISCV_OC_TAG_ARRAY || dv[3]->u.array.count != 1 || dv[3]->u.array.items[0]->u.i64 != 7) {
            fprintf(stderr, "ocb: signal pull reply dn=%zu\n", dn); return 1;
        }
        ocriscv_oc_tuple_free(dv, dn);
    }
    if (ocriscv_oc_bridge_pending_signal_wait_count(b) != 0) return 1;
    /* SIGNAL_PUSH guest->host */
    ocriscv_oc_value_t *pa0 = ocriscv_oc_value_string("guest_evt");
    ocriscv_oc_value_t *pa1 = ocriscv_oc_value_array();
    ocriscv_oc_value_array_append(pa1, ocriscv_oc_value_int(11));
    ocriscv_oc_value_t *a5[2] = { pa0, pa1 };
    OCB_SEND_REQ(OCRISCV_OC_OP_SIGNAL_PUSH, 7, a5, 2);
    ocriscv_oc_value_destroy(pa0); ocriscv_oc_value_destroy(pa1);
    if (strcmp(h.push_name, "guest_evt") != 0 || h.push_argc != 1 || h.push_first != 11) {
        fprintf(stderr, "ocb: push host %s %d %lld\n", h.push_name, h.push_argc, (long long)h.push_first); return 1;
    }
    /* async signal event when subscribed */
    uint16_t erx_slot = (uint16_t)(rx_idx % 8);
    write_desc(m, qd[0] + (uint64_t)erx_slot * 16ULL, rx_buf + (uint64_t)erx_slot * 4096ULL, 4096, 2, 0);
    avail_add(m, qa[0], &rx_idx, erx_slot);
    ocriscv_oc_value_t *ta[1] = { ocriscv_oc_value_string("arg") };
    if (!ocriscv_oc_bridge_offer_signal(b, "tick", (const ocriscv_oc_value_t *const *)ta, 1, true)) { fprintf(stderr, "ocb: async signal\n"); return 1; }
    ocriscv_oc_value_destroy(ta[0]);
    ocriscv_ram_read(m, rx_buf + (uint64_t)erx_slot * 4096ULL, reply, 256);
    if (mp_rd32(reply + 8) != 0U || (uint16_t)(reply[6] | (reply[7] << 8)) != OCRISCV_OC_OP_SIGNAL_EVENT) {
        fprintf(stderr, "ocb: async header %x %x\n", mp_rd32(reply+8), reply[6]); return 1;
    }
    if (ocriscv_oc_bridge_signals_pushed_async(b) != 1ULL) return 1;
    /* close port cleanup */
    memset(msg, 0, sizeof(msg)); msg[4] = 6; msg[6] = 0;
    ocriscv_ram_write(m, ctx_buf, msg, 8);
    write_desc(m, qd[3] + 48, ctx_buf, 8, 0, 0); avail_add(m, qa[3], &ctx_idx, 3); wr32(m, mb + 0x50, 3);
    if (ocriscv_oc_bridge_guest_port_open(b) || ocriscv_oc_bridge_is_signal_subscribed(b) || h.close_calls != 1) {
        fprintf(stderr, "ocb: close cleanup\n"); return 1;
    }
    #undef OCB_SEND_REQ
    ocriscv_oc_bridge_destroy(b);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}


static int test_pci_bus_and_devices(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 2ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_pci_bus_t *bus = ocriscv_pci_bus_create(m, plic);
    if (!m || !plic || !bus) return 1;
    ocriscv_machine_add_device(m, ocriscv_pci_bus_ecam_device(bus));
    ocriscv_machine_add_device(m, ocriscv_pci_bus_mmio_device(bus));
    ocriscv_machine_add_device(m, ocriscv_pci_bus_io_device(bus));
    uint64_t ecam = OCRISCV_PCI_ECAM_BASE_ADDR;
    uint64_t v = 0;
    if (!ocriscv_machine_mmio_read(m, ecam, 4, &v)) return 1;
    if ((v & 0xFFFFU) != 0x1B36U) { fprintf(stderr, "pci: host vendor %llx\n", (unsigned long long)v); return 1; }
    if (!ocriscv_machine_mmio_read(m, ecam + (1ULL << 15), 4, &v) || (uint32_t)v != 0xFFFFFFFFU) return 1;
    /* VirtIO PCI block */
    static uint8_t disk[1024]; for (int i = 0; i < 1024; ++i) disk[i] = (uint8_t)(i * 5 + 1);
    ocriscv_block_backend_t *be = ocriscv_block_backend_memory_create(disk, sizeof(disk), false, false);
    ocriscv_virtio_pci_block_t *vp = ocriscv_virtio_pci_block_create(m, bus, 1, be);
    if (!vp || !be) return 1;
    uint64_t cfg1 = ecam + (1ULL << 15);
    if (!ocriscv_machine_mmio_read(m, cfg1, 4, &v) || (v & 0xFFFFU) != 0x1AF4U || ((v >> 16) & 0xFFFFU) != 0x1042U) {
        fprintf(stderr, "pci: vpblk ids %llx\n", (unsigned long long)v); return 1;
    }
    /* BAR4 sizing + assignment */
    ocriscv_machine_mmio_write(m, cfg1 + 0x10 + 4 * 4, 4, 0xFFFFFFFFULL);
    ocriscv_machine_mmio_read(m, cfg1 + 0x10 + 4 * 4, 4, &v);
    if ((uint32_t)v != 0xFFFFC000U) { fprintf(stderr, "pci: bar4 mask %x\n", (unsigned)v); return 1; }
    ocriscv_machine_mmio_write(m, cfg1 + 0x10 + 4 * 4, 4, 0x40000000ULL);
    ocriscv_machine_mmio_write(m, cfg1 + 0x04, 2, OCRISCV_PCI_CMD_MEM_SPACE | OCRISCV_PCI_CMD_BUS_MASTER);
    uint64_t bar = 0x40000000ULL;
    ocriscv_machine_mmio_read(m, bar + 0x00, 4, &v);
    if ((v & 0xFFU) != 0U) { /* df_sel */ }
    ocriscv_machine_mmio_read(m, bar + 0x12, 2, &v);
    if ((uint16_t)v != 1U) { fprintf(stderr, "pci: vpblk numq %u\n", (unsigned)v); return 1; }
    ocriscv_machine_mmio_read(m, bar + 0x18, 2, &v);
    if ((uint16_t)v != 128U) { fprintf(stderr, "pci: vpblk qsize default %u\n", (unsigned)v); return 1; }
    /* setup queue via common cfg + request */
    ocriscv_machine_mmio_write(m, bar + 0x16, 2, 0); /* q_select */
    ocriscv_machine_mmio_write(m, bar + 0x18, 2, 8); /* q_size */
    uint64_t desc = base + 0x1000, avail = base + 0x2000, used = base + 0x3000;
    uint64_t header = base + 0x4000, data = base + 0x5000, status = base + 0x6000;
    ocriscv_machine_mmio_write(m, bar + 0x20, 8, desc);
    ocriscv_machine_mmio_write(m, bar + 0x28, 8, avail);
    ocriscv_machine_mmio_write(m, bar + 0x30, 8, used);
    ocriscv_machine_mmio_write(m, bar + 0x14, 1, 1 | 2 | 4); /* status */
    ocriscv_machine_mmio_write(m, bar + 0x1C, 2, 1); /* q_enable */
    uint8_t req[16] = {0}; ocriscv_ram_write(m, header, req, 16);
    uint8_t d0[16] = {0}; memcpy(d0, &header, 8); uint32_t l16 = 16; memcpy(d0 + 8, &l16, 4); d0[12] = 1; d0[14] = 1;
    ocriscv_ram_write(m, desc, d0, 16);
    uint8_t d1[16] = {0}; memcpy(d1, &data, 8); uint32_t l512 = 512; memcpy(d1 + 8, &l512, 4); d1[12] = 2 | 1; d1[14] = 2;
    ocriscv_ram_write(m, desc + 16, d1, 16);
    uint8_t d2[16] = {0}; memcpy(d2, &status, 8); uint32_t l1 = 1; memcpy(d2 + 8, &l1, 4); d2[12] = 2; d2[14] = 0;
    ocriscv_ram_write(m, desc + 32, d2, 16);
    uint8_t av[4] = {0,0,1,0}; ocriscv_ram_write(m, avail, av, 4);
    ocriscv_machine_mmio_write(m, bar + 0x1000, 2, 0); /* notify queue 0 */
    uint8_t got[512]; ocriscv_ram_read(m, data, got, 512);
    if (memcmp(got, disk, 512) != 0 || ocriscv_virtio_block_completed_requests(ocriscv_virtio_pci_block_core(vp)) != 1ULL) {
        fprintf(stderr, "pci: vpblk request failed\n"); return 1;
    }
    if (!ocriscv_pci_bus_is_intx_line_high(bus, 33)) { fprintf(stderr, "pci: intx not high\n"); return 1; }
    ocriscv_machine_mmio_read(m, bar + 0x2000, 1, &v);
    if ((v & 0xFFU) != 1U) { fprintf(stderr, "pci: isr %llx\n", (unsigned long long)v); return 1; }
    if (ocriscv_pci_bus_is_intx_line_high(bus, 33)) { fprintf(stderr, "pci: intx did not clear\n"); return 1; }
    /* Bochs display */
    ocriscv_framebuffer_t *fb = ocriscv_framebuffer_create(m, OCRISCV_FB_BASE_ADDR, 640, 480, 0x01000000);
    ocriscv_bochs_display_t *bo = ocriscv_bochs_display_create(bus, 9, fb, 1024, 768);
    if (!fb || !bo) return 1;
    uint64_t cfg9 = ecam + (9ULL << 15);
    ocriscv_machine_mmio_read(m, cfg9, 4, &v);
    if ((v & 0xFFFFU) != 0x1234U || ((v >> 16) & 0xFFFFU) != 0x1111U) return 1;
    ocriscv_machine_mmio_write(m, cfg9 + 0x10, 4, 0xFFFFFFFFULL);
    ocriscv_machine_mmio_read(m, cfg9 + 0x10, 4, &v);
    if ((uint32_t)v != 0xFF000000U) { fprintf(stderr, "pci: bochs bar0 mask %x\n", (unsigned)v); return 1; }
    ocriscv_machine_mmio_write(m, cfg9 + 0x10, 4, 0x41000000ULL);
    ocriscv_machine_mmio_write(m, cfg9 + 0x10 + 2 * 4, 4, 0x42000000ULL);
    ocriscv_machine_mmio_write(m, cfg9 + 0x04, 2, OCRISCV_PCI_CMD_MEM_SPACE);
    uint8_t edid[8]; for (int i = 0; i < 8; ++i) { ocriscv_machine_mmio_read(m, 0x42000000ULL + (uint64_t)i, 1, &v); edid[i] = (uint8_t)v; }
    if (edid[0] != 0 || edid[1] != 0xFF || edid[7] != 0) { fprintf(stderr, "pci: edid header\n"); return 1; }
    ocriscv_machine_mmio_read(m, 0x42000500ULL, 2, &v);
    if ((uint16_t)v != 0xB0C5U) { fprintf(stderr, "pci: bochs id %x\n", (unsigned)v); return 1; }
    ocriscv_machine_mmio_write(m, 0x42000502ULL, 2, 800);
    ocriscv_machine_mmio_write(m, 0x42000504ULL, 2, 600);
    ocriscv_machine_mmio_write(m, 0x42000506ULL, 2, 32);
    ocriscv_machine_mmio_write(m, 0x42000508ULL, 2, 0x41);
    if (!ocriscv_bochs_display_is_display_enabled(bo) || ocriscv_bochs_display_active_width(bo) != 800 ||
        ocriscv_bochs_display_active_height(bo) != 600 || ocriscv_framebuffer_width(fb) != 800 || ocriscv_framebuffer_height(fb) != 600 ||
        ocriscv_bochs_display_mode_set_count(bo) != 1) {
        fprintf(stderr, "pci: bochs mode %dx%d fb=%dx%d\n", ocriscv_bochs_display_active_width(bo),
                ocriscv_bochs_display_active_height(bo), ocriscv_framebuffer_width(fb), ocriscv_framebuffer_height(fb)); return 1;
    }
    ocriscv_machine_mmio_write(m, 0x41000000ULL + 4ULL * 17ULL, 4, 0x00112233U);
    ocriscv_machine_mmio_read(m, 0x41000000ULL + 4ULL * 17ULL, 4, &v);
    if ((uint32_t)v != 0x00112233U) return 1;
    ocriscv_machine_mmio_read(m, 0x42000600ULL, 4, &v);
    if ((uint32_t)v != 8U) return 1;
    ocriscv_bochs_display_destroy(bo);
    ocriscv_framebuffer_destroy(fb);
    ocriscv_virtio_pci_block_destroy(vp);
    ocriscv_block_backend_destroy(be);
    ocriscv_pci_bus_destroy(bus);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}


typedef struct {
    uint8_t playback[8192]; size_t playback_len;
    int cap_counter;
    bool pb_active, cap_active;
} test_audio2_t;
static bool ta2_closed(void *u) { (void)u; return false; }
static bool ta2_write(void *u, const void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    test_audio2_t *h = (test_audio2_t *)u; (void)rate; (void)ch;
    if (h->playback_len + bytes <= sizeof(h->playback)) { memcpy(h->playback + h->playback_len, pcm, bytes); h->playback_len += bytes; }
    return true;
}
static size_t ta2_read(void *u, void *pcm, size_t bytes, uint32_t rate, uint32_t ch) {
    test_audio2_t *h = (test_audio2_t *)u; (void)rate;
    size_t samples = bytes / 2U, frames = samples / ch;
    int16_t *out = (int16_t *)pcm;
    for (size_t f = 0; f < frames; ++f) {
        for (uint32_t c = 0; c < ch; ++c) out[f * ch + c] = (int16_t)((c == 0 ? 1000 : 2000) + h->cap_counter);
        h->cap_counter++;
    }
    return bytes;
}
static void ta2_active(void *u, bool pb, bool cap) { test_audio2_t *h = (test_audio2_t *)u; h->pb_active = pb; h->cap_active = cap; }
static uint64_t g_audio_fake_ns = 1000000000ULL;
static uint64_t audio_fake_clock(void *u) { (void)u; return g_audio_fake_ns; }
static int test_audio_pci_devices(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 1U);
    ocriscv_plic_t *plic = ocriscv_plic_create(1);
    ocriscv_pci_bus_t *bus = ocriscv_pci_bus_create(m, plic);
    if (!m || !plic || !bus) return 1;
    ocriscv_machine_add_device(m, ocriscv_pci_bus_ecam_device(bus));
    ocriscv_machine_add_device(m, ocriscv_pci_bus_mmio_device(bus));
    ocriscv_machine_add_device(m, ocriscv_pci_bus_io_device(bus));
    test_audio2_t h; memset(&h, 0, sizeof(h));
    ocriscv_audio_host_t ah = { .user = &h, .is_closed = ta2_closed, .write_playback_le = ta2_write,
                                .read_capture_le = ta2_read, .set_stream_active = ta2_active };
    uint64_t ecam = OCRISCV_PCI_ECAM_BASE_ADDR;
    uint64_t io_base = OCRISCV_PCI_PIO_BASE_ADDR;
    /* AC97 */
    g_audio_fake_ns = 1000000000ULL;
    ocriscv_pci_ac97_t *ac = ocriscv_pci_ac97_create(bus, 11, m, &ah);
    if (!ac) return 1;
    ocriscv_pci_ac97_set_clock(ac, audio_fake_clock, NULL);
    uint64_t cfg11 = ecam + (11ULL << 15), v = 0;
    ocriscv_machine_mmio_read(m, cfg11, 4, &v);
    if ((v & 0xFFFFU) != 0x8086U || ((v >> 16) & 0xFFFFU) != 0x2415U) return 1;
    ocriscv_machine_mmio_read(m, cfg11 + 8, 4, &v);
    if (((v >> 8) & 0xFFFFFFU) != 0x040100U) return 1;
    ocriscv_machine_mmio_write(m, cfg11 + 0x10, 4, 0xFFFFFFFFULL);
    ocriscv_machine_mmio_read(m, cfg11 + 0x10, 4, &v);
    if ((v & 1U) != 1U || ((~(v & ~3U) + 1U) & 0xFFFFU) != 256U) return 1;
    ocriscv_machine_mmio_write(m, cfg11 + 0x10, 4, 0x1000ULL);
    ocriscv_machine_mmio_write(m, cfg11 + 0x14, 4, 0x1100ULL);
    ocriscv_machine_mmio_read(m, io_base + 0x1000ULL + 0x7C, 2, &v);
    if ((uint16_t)v != 0xFFFFU) return 1;
    ocriscv_machine_mmio_write(m, cfg11 + 0x04, 2, OCRISCV_PCI_CMD_IO_SPACE | OCRISCV_PCI_CMD_BUS_MASTER);
    ocriscv_machine_mmio_read(m, io_base + 0x1000ULL + 0x26, 2, &v);
    if ((uint16_t)v != 0x000FU) return 1;
    ocriscv_machine_mmio_read(m, io_base + 0x1000ULL + 0x7C, 2, &v);
    if ((uint16_t)v != 0x8384U) return 1;
    ocriscv_machine_mmio_read(m, io_base + 0x1000ULL + 0x7E, 2, &v);
    if ((uint16_t)v != 0x7600U) return 1;
    ocriscv_machine_mmio_read(m, io_base + 0x1100ULL + 0x30, 4, &v);
    if ((v & (1U << 8)) == 0) return 1;
    /* AC97 playback BDL 480 stereo frames */
    uint64_t po_bdl = base + 0x1000, po_pcm = base + 0x2000;
    uint8_t tx[480 * 4];
    for (int i = 0; i < 480; ++i) {
        int16_t l = (int16_t)(12000 - i * 4), r = (int16_t)(-10000 + i * 3);
        tx[i*4]=(uint8_t)l; tx[i*4+1]=(uint8_t)((uint16_t)l>>8); tx[i*4+2]=(uint8_t)r; tx[i*4+3]=(uint8_t)((uint16_t)r>>8);
    }
    ocriscv_ram_write(m, po_pcm, tx, sizeof(tx));
    uint8_t bdl[8]; uint32_t addr32 = (uint32_t)po_pcm, ctl32 = 480U * 2U | 0x80000000U;
    memcpy(bdl, &addr32, 4); memcpy(bdl + 4, &ctl32, 4);
    ocriscv_ram_write(m, po_bdl, bdl, 8);
    ocriscv_machine_mmio_write(m, io_base + 0x1110ULL, 4, (uint32_t)po_bdl);
    ocriscv_machine_mmio_write(m, io_base + 0x1115ULL, 1, 0);
    ocriscv_machine_mmio_write(m, io_base + 0x111BULL, 1, 0x01 | 0x04 | 0x10);
    if (!h.pb_active || !ocriscv_pci_ac97_has_active_streams(ac)) return 1;
    g_audio_fake_ns += 10000000ULL;
    ocriscv_pci_ac97_poll(ac);
    if (h.playback_len != sizeof(tx) || memcmp(h.playback, tx, sizeof(tx)) != 0) {
        fprintf(stderr, "ac97: playback len=%zu\n", h.playback_len); return 1;
    }
    ocriscv_machine_mmio_read(m, io_base + 0x1116ULL, 2, &v);
    if ((v & 0x0CU) != 0x0CU) { fprintf(stderr, "ac97: sr %x\n", (unsigned)v); return 1; }
    if (!ocriscv_pci_bus_is_intx_line_high(bus, 35)) { fprintf(stderr, "ac97: intx\n"); return 1; }
    ocriscv_machine_mmio_write(m, io_base + 0x1116ULL, 2, 0x0C);
    if (ocriscv_pci_bus_is_intx_line_high(bus, 35)) return 1;
    /* AC97 capture BDL */
    uint64_t pi_bdl = base + 0x4000, pi_pcm = base + 0x5000;
    addr32 = (uint32_t)pi_pcm; ctl32 = 480U * 2U | 0x80000000U;
    memcpy(bdl, &addr32, 4); memcpy(bdl + 4, &ctl32, 4);
    ocriscv_ram_write(m, pi_bdl, bdl, 8);
    ocriscv_machine_mmio_write(m, io_base + 0x1100ULL, 4, (uint32_t)pi_bdl);
    ocriscv_machine_mmio_write(m, io_base + 0x1105ULL, 1, 0);
    ocriscv_machine_mmio_write(m, io_base + 0x110BULL, 1, 0x01 | 0x10);
    if (!h.cap_active) return 1;
    g_audio_fake_ns += 10000000ULL;
    ocriscv_pci_ac97_poll(ac);
    uint8_t cap[480 * 4]; ocriscv_ram_read(m, pi_pcm, cap, sizeof(cap));
    for (int f = 0; f < 480; ++f) {
        int16_t l = (int16_t)(cap[f*4] | (cap[f*4+1] << 8)), r = (int16_t)(cap[f*4+2] | (cap[f*4+3] << 8));
        if (l != (int16_t)(1000 + f) || r != (int16_t)(2000 + f)) { fprintf(stderr, "ac97: cap f=%d %d %d\n", f, l, r); return 1; }
    }
    ocriscv_pci_ac97_destroy(ac);
    /* HDA */
    g_audio_fake_ns = 2000000000ULL;
    ocriscv_pci_hda_t *hda = ocriscv_pci_hda_create(bus, 11, m, &ah);
    if (!hda) return 1;
    ocriscv_pci_hda_set_clock(hda, audio_fake_clock, NULL);
    ocriscv_machine_mmio_read(m, cfg11, 4, &v);
    if ((v & 0xFFFFU) != 0x8086U || ((v >> 16) & 0xFFFFU) != 0x2668U) return 1;
    ocriscv_machine_mmio_write(m, cfg11 + 0x10, 4, 0xFFFFFFFFULL);
    ocriscv_machine_mmio_read(m, cfg11 + 0x10, 4, &v);
    if ((v & 0xF) != 0 || ((~v + 1U) & 0xFFFFC000U) != 0) { /* mask check below */ }
    uint64_t hda_base = OCRISCV_PCI_MMIO_BASE_ADDR + 0x100000ULL;
    ocriscv_machine_mmio_write(m, cfg11 + 0x10, 4, (uint32_t)hda_base);
    ocriscv_machine_mmio_write(m, cfg11 + 0x04, 2, OCRISCV_PCI_CMD_MEM_SPACE | OCRISCV_PCI_CMD_BUS_MASTER);
    ocriscv_machine_mmio_read(m, hda_base + 0x00, 2, &v);
    if ((v & 0xFFFFU) != 0x4401U) return 1;
    ocriscv_machine_mmio_read(m, hda_base + 0x02, 1, &v);
    if (v != 0) return 1;
    ocriscv_machine_mmio_read(m, hda_base + 0x03, 1, &v);
    if (v != 1) return 1;
    ocriscv_machine_mmio_write(m, hda_base + 0x08, 4, 1);
    ocriscv_machine_mmio_read(m, hda_base + 0x0E, 2, &v);
    if ((v & 0xFFFFU) != 1U) return 1;
    uint32_t verb_vendor = (0U << 20) | (0xF00U << 8) | 0x00U;
    ocriscv_machine_mmio_write(m, hda_base + 0x60, 4, verb_vendor);
    ocriscv_machine_mmio_write(m, hda_base + 0x68, 2, 1);
    ocriscv_machine_mmio_read(m, hda_base + 0x68, 2, &v);
    if ((v & 2U) == 0) return 1;
    ocriscv_machine_mmio_read(m, hda_base + 0x64, 4, &v);
    if ((uint32_t)v != 0x1AF40022U) { fprintf(stderr, "hda: vendor %x\n", (unsigned)v); return 1; }
    /* CORB/RIRB */
    uint64_t corb = base + 0x1000, rirb = base + 0x2000;
    uint8_t cv[4] = { (uint8_t)verb_vendor, (uint8_t)(verb_vendor>>8), (uint8_t)(verb_vendor>>16), (uint8_t)(verb_vendor>>24) };
    ocriscv_ram_write(m, corb + 4, cv, 4);
    ocriscv_machine_mmio_write(m, hda_base + 0x4E, 1, 0); /* 2 entries */
    ocriscv_machine_mmio_write(m, hda_base + 0x40, 4, (uint32_t)corb);
    ocriscv_machine_mmio_write(m, hda_base + 0x50, 4, (uint32_t)rirb);
    ocriscv_machine_mmio_write(m, hda_base + 0x5E, 1, 0);
    ocriscv_machine_mmio_write(m, hda_base + 0x5C, 1, 2); /* RIRB DMA */
    ocriscv_machine_mmio_write(m, hda_base + 0x4C, 1, 2); /* CORB RUN */
    ocriscv_machine_mmio_write(m, hda_base + 0x48, 2, 5); /* WP mod 2 ->1 */
    ocriscv_machine_mmio_read(m, hda_base + 0x4A, 2, &v);
    if ((v & 0xFFU) != 1U) { fprintf(stderr, "hda: corbrp %llx\n", (unsigned long long)v); return 1; }
    ocriscv_ram_read(m, rirb + 8, &v, 4);
    if ((uint32_t)v != 0x1AF40022U) { fprintf(stderr, "hda: rirb %x\n", (unsigned)v); return 1; }
    /* HDA playback stream OSS0 = stream 4 -> offset 0x100 */
    uint64_t po_bdl2 = base + 0x4000, po_pcm2 = base + 0x5000;
    addr32 = (uint32_t)po_pcm2;
    uint8_t bdl2[16]; memset(bdl2, 0, sizeof(bdl2)); memcpy(bdl2, &addr32, 4);
    uint32_t elen = 1920U; memcpy(bdl2 + 8, &elen, 4); uint32_t ioc = 1U; memcpy(bdl2 + 12, &ioc, 4);
    ocriscv_ram_write(m, po_bdl2, bdl2, 16);
    h.playback_len = 0;
    ocriscv_ram_write(m, po_pcm2, tx, sizeof(tx));
    uint64_t st = hda_base + 0x100ULL;
    ocriscv_machine_mmio_write(m, st + 0x00, 4, 1); /* SRST */
    ocriscv_machine_mmio_write(m, st + 0x00, 4, 0);
    ocriscv_machine_mmio_write(m, st + 0x08, 4, 1920);
    ocriscv_machine_mmio_write(m, st + 0x0C, 2, 0);
    ocriscv_machine_mmio_write(m, st + 0x12, 2, 0x0011); /* 48k 16-bit stereo */
    ocriscv_machine_mmio_write(m, st + 0x18, 4, (uint32_t)po_bdl2);
    ocriscv_machine_mmio_write(m, st + 0x00, 4, 0x02 | 0x04); /* RUN|IOCE */
    if (!h.pb_active) { fprintf(stderr, "hda: not active\n"); return 1; }
    g_audio_fake_ns += 10000000ULL;
    ocriscv_pci_hda_poll(hda);
    if (h.playback_len != sizeof(tx) || memcmp(h.playback, tx, sizeof(tx)) != 0) {
        fprintf(stderr, "hda: playback len=%zu\n", h.playback_len); return 1;
    }
    ocriscv_machine_mmio_read(m, st + 0x03, 1, &v);
    if ((v & 4U) == 0) { fprintf(stderr, "hda: bcis %llx\n", (unsigned long long)v); return 1; }
    /* HDA capture stream ISS0 = stream 0 -> offset 0x80 */
    uint64_t pi_bdl2 = base + 0x6000, pi_pcm2 = base + 0x7000;
    addr32 = (uint32_t)pi_pcm2; memcpy(bdl2, &addr32, 4); memcpy(bdl2 + 8, &elen, 4); memcpy(bdl2 + 12, &ioc, 4);
    ocriscv_ram_write(m, pi_bdl2, bdl2, 16);
    h.cap_counter = 0;
    uint64_t cs = hda_base + 0x80ULL;
    ocriscv_machine_mmio_write(m, cs + 0x00, 4, 1);
    ocriscv_machine_mmio_write(m, cs + 0x00, 4, 0);
    ocriscv_machine_mmio_write(m, cs + 0x08, 4, 1920);
    ocriscv_machine_mmio_write(m, cs + 0x0C, 2, 0);
    ocriscv_machine_mmio_write(m, cs + 0x12, 2, 0x0011);
    ocriscv_machine_mmio_write(m, cs + 0x18, 4, (uint32_t)pi_bdl2);
    ocriscv_machine_mmio_write(m, cs + 0x00, 4, 0x06);
    g_audio_fake_ns += 10000000ULL;
    ocriscv_pci_hda_poll(hda);
    ocriscv_ram_read(m, pi_pcm2, cap, sizeof(cap));
    for (int f = 0; f < 480; ++f) {
        int16_t l = (int16_t)(cap[f*4] | (cap[f*4+1] << 8)), r = (int16_t)(cap[f*4+2] | (cap[f*4+3] << 8));
        if (l != (int16_t)(1000 + f) || r != (int16_t)(2000 + f)) { fprintf(stderr, "hda: cap f=%d %d %d\n", f, l, r); return 1; }
    }
    ocriscv_pci_hda_destroy(hda);
    /* SB16 */
    g_audio_fake_ns = 3000000000ULL;
    ocriscv_sb16_t *sb = ocriscv_sb16_create(m, plic, &ah);
    if (!sb) return 1;
    ocriscv_sb16_set_clock(sb, audio_fake_clock, NULL);
    if (!ocriscv_sb16_register_legacy_io(sb, bus)) return 1;
    ocriscv_machine_add_device(m, ocriscv_sb16_device(sb));
    uint64_t isa = io_base + OCRISCV_SB16_ISA_IO_BASE, mm = OCRISCV_SB16_BASE_ADDR;
    ocriscv_machine_mmio_write(m, isa + 6, 1, 1);
    ocriscv_machine_mmio_write(m, isa + 6, 1, 0);
    ocriscv_machine_mmio_read(m, isa + 0x0E, 1, &v);
    if ((v & 0x80U) == 0) return 1;
    ocriscv_machine_mmio_read(m, isa + 0x0A, 1, &v);
    if ((v & 0xFFU) != 0xAAU) return 1;
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, 0xE1);
    ocriscv_machine_mmio_read(m, isa + 0x0A, 1, &v); if ((v & 0xFFU) != 4U) return 1;
    ocriscv_machine_mmio_read(m, isa + 0x0A, 1, &v); if ((v & 0xFFU) != 5U) return 1;
    ocriscv_machine_mmio_write(m, mm + 0x0C, 1, 0xE0);
    ocriscv_machine_mmio_write(m, mm + 0x0C, 1, 0x5A);
    ocriscv_machine_mmio_read(m, mm + 0x0A, 1, &v); if ((v & 0xFFU) != 0xA5U) return 1;
    ocriscv_machine_mmio_write(m, isa + 0x04, 1, 0x30);
    ocriscv_machine_mmio_read(m, isa + 0x05, 1, &v); if ((v & 0xFFU) != 0xF8U) return 1;
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, 0x41);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, 0xBB);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, 0x80);
    if (ocriscv_sb16_output_sample_rate(sb) != 48000) return 1;
    uint64_t txaddr = base + 0x10000;
    ocriscv_ram_write(m, txaddr, tx, sizeof(tx));
    h.playback_len = 0;
    ocriscv_machine_mmio_write(m, mm + 0x100, 4, (uint32_t)txaddr);
    ocriscv_machine_mmio_write(m, mm + 0x104, 4, 0);
    ocriscv_machine_mmio_write(m, mm + 0x108, 4, sizeof(tx));
    int sample_minus1 = 480 * 2 - 1;
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, 0xB0);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, 0x10 | 0x20);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, (uint32_t)sample_minus1 & 0xFF);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, ((uint32_t)sample_minus1 >> 8) & 0xFF);
    if (!ocriscv_sb16_has_active_streams(sb) || !h.pb_active) return 1;
    g_audio_fake_ns += 10000000ULL;
    ocriscv_sb16_poll(sb);
    if (h.playback_len != sizeof(tx) || memcmp(h.playback, tx, sizeof(tx)) != 0) {
        fprintf(stderr, "sb16: playback len=%zu\n", h.playback_len); return 1;
    }
    if (!ocriscv_sb16_is_irq16_pending(sb)) { fprintf(stderr, "sb16: irq16\n"); return 1; }
    ocriscv_machine_mmio_read(m, isa + 0x0F, 1, &v);
    if (ocriscv_sb16_is_irq16_pending(sb)) return 1;
    /* SB16 capture */
    uint64_t rxaddr = base + 0x20000;
    h.cap_counter = 0;
    ocriscv_machine_mmio_write(m, mm + 0x110, 4, (uint32_t)rxaddr);
    ocriscv_machine_mmio_write(m, mm + 0x114, 4, 0);
    ocriscv_machine_mmio_write(m, mm + 0x118, 4, 480 * 4);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, 0xB8);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, 0x10 | 0x20);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, (uint32_t)sample_minus1 & 0xFF);
    ocriscv_machine_mmio_write(m, isa + 0x0C, 1, ((uint32_t)sample_minus1 >> 8) & 0xFF);
    g_audio_fake_ns += 10000000ULL;
    ocriscv_sb16_poll(sb);
    ocriscv_ram_read(m, rxaddr, cap, 480 * 4);
    for (int f = 0; f < 480; ++f) {
        int16_t l = (int16_t)(cap[f*4] | (cap[f*4+1] << 8)), r = (int16_t)(cap[f*4+2] | (cap[f*4+3] << 8));
        if (l != (int16_t)(1000 + f) || r != (int16_t)(2000 + f)) { fprintf(stderr, "sb16: cap f=%d %d %d\n", f, l, r); return 1; }
    }
    ocriscv_sb16_destroy(sb);
    ocriscv_pci_bus_destroy(bus);
    ocriscv_plic_destroy(plic);
    ocriscv_destroy(m);
    return 0;
}


static int test_host_services(void) {
    /* SVHD sparse backend */
    const char *path = "/tmp/ocriscv_svhd_test.img";
    remove(path);
    ocriscv_block_backend_t *be = ocriscv_block_backend_svhd_create(path, 2ULL << 20, false);
    if (!be || ocriscv_block_backend_size(be) != (2ULL << 20) || ocriscv_block_backend_is_read_only(be)) { fprintf(stderr, "svhd: create %p\n", (void*)be); return 1; }
    uint8_t buf[64]; memset(buf, 0, sizeof(buf));
    if (!ocriscv_block_backend_read(be, 70000, buf, sizeof(buf))) { fprintf(stderr, "svhd: zero read fail\n"); return 1; }
    for (size_t i = 0; i < sizeof(buf); ++i) if (buf[i] != 0) return 1;
    const uint8_t pat[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    if (!ocriscv_block_backend_write(be, 0, pat, 16) || !ocriscv_block_backend_write(be, 70000, pat, 16) ||
        !ocriscv_block_backend_write(be, (2ULL << 20) - 512, pat, 16) || !ocriscv_block_backend_flush(be)) { fprintf(stderr, "svhd: write fail\n"); return 1; }
    if (ocriscv_block_backend_svhd_allocated_chunks(be) != 3U) { fprintf(stderr, "svhd: alloc %llu\n", (unsigned long long)ocriscv_block_backend_svhd_allocated_chunks(be)); return 1; }
    ocriscv_block_backend_destroy(be);
    be = ocriscv_block_backend_svhd_create(path, 2ULL << 20, true);
    if (!be || !ocriscv_block_backend_is_read_only(be)) { fprintf(stderr, "svhd: reopen fail %p\n", (void*)be); return 1; }
    memset(buf, 0, sizeof(buf));
    if (!ocriscv_block_backend_read(be, 70000, buf, 16) || memcmp(buf, pat, 16) != 0) return 1;
    if (!ocriscv_block_backend_read(be, 963000, buf, 64)) return 1;
    for (int i = 0; i < 64; ++i) if (buf[i] != 0) return 1;
    ocriscv_block_backend_destroy(be);
    remove(path);
    /* Audio channel & ADPCM */
    ocriscv_audio_channel_t *ch = ocriscv_audio_channel_create(1024);
    if (!ch) return 1;
    ocriscv_audio_host_t ah; if (!ocriscv_audio_channel_make_host(ch, &ah)) return 1;
    int16_t pcm[960]; for (int i = 0; i < 960; ++i) pcm[i] = (int16_t)((i * 13) % 20000 - 10000);
    uint8_t pcm_bytes[1920];
    for (int i = 0; i < 960; ++i) { pcm_bytes[i*2] = (uint8_t)pcm[i]; pcm_bytes[i*2+1] = (uint8_t)((uint16_t)pcm[i] >> 8); }
    if (ah.write_playback_le(ah.user, pcm_bytes, sizeof(pcm_bytes), 48000, 2) <= 0) return 1;
    if (ocriscv_audio_channel_available_playback_frames(ch) != 480) return 1;
    int16_t out[960]; if (ocriscv_audio_channel_read_playback_frames(ch, out, 480) != 480 || memcmp(out, pcm, sizeof(pcm)) != 0) return 1;
    if (ocriscv_audio_channel_push_capture_frames(ch, pcm, 480, 2) != 480) return 1;
    uint8_t cap_bytes[1920];
    if (ocriscv_audio_channel_read_capture_bytes_le(ch, cap_bytes, sizeof(cap_bytes), 48000, 2) != sizeof(cap_bytes) ||
        memcmp(cap_bytes, pcm_bytes, sizeof(pcm_bytes)) != 0) return 1;
    ocriscv_audio_channel_destroy(ch);
    if (ocriscv_ima_adpcm_encoded_size(960, 2) != 968 || ocriscv_ima_adpcm_encoded_size(960, 1) != 484) return 1;
    int16_t adp_pcm[1920]; for (int i = 0; i < 1920; ++i) adp_pcm[i] = (int16_t)((i * 11) % 20000 - 10000);
    uint8_t adp[2048]; int alen = ocriscv_ima_adpcm_encode_frame(adp_pcm, 0, 960, 2, adp, sizeof(adp));
    if (alen != 968) { fprintf(stderr, "adpcm alen=%d\n", alen); return 1; }
    int16_t dec[1920]; if (ocriscv_ima_adpcm_decode_frame(adp, alen, 960, 2, dec, 1920) != 960) return 1;
    if (dec[0] != adp_pcm[0] || dec[1] != adp_pcm[1]) return 1;
    if (ocriscv_ima_adpcm_decode_silence(dec, 960, 2) != 960 || dec[10] != 0) return 1;
    /* ISO9660 listing & file read */
    const char *iso = "/tmp/ocriscv_test.iso";
    {
        FILE *f = fopen(iso, "wb");
        if (!f) return 1;
        uint8_t sec[2048]; memset(sec, 0, sizeof(sec));
        for (int s = 0; s < 32; ++s) {
            memset(sec, 0, sizeof(sec));
            if (s == 16) {
                sec[1]='C'; sec[2]='D'; sec[3]='0'; sec[4]='0'; sec[5]='1'; sec[6]=1;
                uint8_t *root = sec + 156;
                root[0] = 34; root[1] = 0; root[2] = 20; root[6] = 0; root[7] = 20; root[10] = 0; root[11] = 8;
                root[25] = 2; root[32] = 1; root[33] = 0;
            } else if (s == 20) {
                uint8_t *r = sec;
                r[0]=34; r[1]=0; r[2]=20; r[6]=20; r[10]=0; r[14]=8; r[25]=2; r[32]=1; r[33]=0; r += 34;
                r[0]=34; r[2]=20; r[10]=0; r[14]=8; r[25]=2; r[32]=1; r[33]=1; r += 34;
                r[0]=46; r[2]=21; r[10]=5; r[25]=0; r[32]=11; memcpy(r+33, "HELLO.TXT;1", 11); r += 46;
            } else if (s == 21) { memcpy(sec, "hello", 5); }
            if (fwrite(sec, 1, sizeof(sec), f) != sizeof(sec)) { fclose(f); return 1; }
        }
        fclose(f);
        ocriscv_iso_entry_t entries[4]; int n = ocriscv_iso9660_list(iso, "/", entries, 4);
        if (n != 1 || entries[0].is_dir || strcmp(entries[0].name, "HELLO.TXT") != 0 || entries[0].size != 5 || entries[0].lba != 21) {
            fprintf(stderr, "iso list n=%d name='%s'\n", n, n > 0 ? entries[0].name : ""); return 1;
        }
        size_t flen = 0; uint8_t *fb = ocriscv_iso9660_read_file(iso, "/hello.txt", &flen);
        if (!fb || flen != 5 || memcmp(fb, "hello", 5) != 0) { free(fb); return 1; }
        free(fb);
        ocriscv_block_backend_t *ib = ocriscv_block_backend_file_create(iso, true, -1);
        if (!ib) return 1;
        ocriscv_iso_entry_t be_entries[4];
        int bn = ocriscv_iso9660_list_backend(ib, "/", be_entries, 4);
        if (bn != 1 || be_entries[0].is_dir || strcmp(be_entries[0].name, "HELLO.TXT") != 0 || be_entries[0].size != 5) { ocriscv_block_backend_destroy(ib); return 1; }
        size_t bflen = 0; uint8_t *bfb = ocriscv_iso9660_read_file_backend(ib, "/hello.txt", &bflen);
        if (!bfb || bflen != 5 || memcmp(bfb, "hello", 5) != 0) { free(bfb); ocriscv_block_backend_destroy(ib); return 1; }
        free(bfb); ocriscv_block_backend_destroy(ib);
        remove(iso);
    }
    /* Snapshot export/import */
    ocriscv_machine_t *m1 = ocriscv_create(0x80000000ULL, 1ULL << 20, 1U);
    ocriscv_machine_t *m2 = ocriscv_create(0x80000000ULL, 1ULL << 20, 1U);
    if (!m1 || !m2) return 1;
    uint8_t rpat[32]; for (int i = 0; i < 32; ++i) rpat[i] = (uint8_t)(i * 7 + 1);
    ocriscv_ram_write(m1, 0x80000000ULL + 0x4000ULL, rpat, 32);
    ocriscv_set_reg(m1, 0, 5, 0x123456789ABCDEF0ULL);
    ocriscv_set_pc(m1, 0, 0x80001234ULL);
    ocriscv_set_privilege(m1, 0, 1);
    size_t slen = 0; uint8_t *snap = ocriscv_snapshot_export(m1, &slen);
    if (!snap || slen < 64) return 1;
    if (!ocriscv_snapshot_import(m2, snap, slen)) return 1;
    uint8_t got[32]; ocriscv_ram_read(m2, 0x80000000ULL + 0x4000ULL, got, 32);
    if (memcmp(got, rpat, 32) != 0 || ocriscv_get_reg(m2, 0, 5) != 0x123456789ABCDEF0ULL ||
        ocriscv_get_pc(m2, 0) != 0x80001234ULL) { fprintf(stderr, "snap: state mismatch\n"); free(snap); return 1; }
    free(snap);
    const char *spath = "/tmp/ocriscv_snap_test.bin";
    if (!ocriscv_snapshot_save_file(m1, spath)) return 1;
    ocriscv_machine_t *m3 = ocriscv_create(0x80000000ULL, 1ULL << 20, 1U);
    if (!m3 || !ocriscv_snapshot_load_file(m3, spath)) return 1;
    ocriscv_ram_read(m3, 0x80000000ULL + 0x4000ULL, got, 32);
    if (memcmp(got, rpat, 32) != 0 || ocriscv_get_reg(m3, 0, 5) != 0x123456789ABCDEF0ULL) return 1;
    /* v3 sparse snapshot is mmap(Map_PRIVATE): writes must CoW without touching file. */
    uint8_t modpat[32]; for (int i = 0; i < 32; ++i) modpat[i] = (uint8_t)(0xE0 + i);
    if (!ocriscv_ram_write(m3, 0x80000000ULL + 0x4000ULL, modpat, 32)) return 1;
    uint8_t got3[32]; ocriscv_ram_read(m3, 0x80000000ULL + 0x4000ULL, got3, 32);
    if (memcmp(got3, modpat, 32) != 0) { fprintf(stderr, "snap v3: cow write failed\n"); return 1; }
    ocriscv_machine_t *m4 = ocriscv_create(0x80000000ULL, 1ULL << 20, 1U);
    if (!m4 || !ocriscv_snapshot_load_file(m4, spath)) return 1;
    ocriscv_ram_read(m4, 0x80000000ULL + 0x4000ULL, got, 32);
    if (memcmp(got, rpat, 32) != 0) { fprintf(stderr, "snap v3: cow leaked into file\n"); return 1; }
    ocriscv_ram_read(m3, 0x80000000ULL + 0x4000ULL, got3, 32);
    if (memcmp(got3, modpat, 32) != 0) { fprintf(stderr, "snap v3: cow changed after second map\n"); return 1; }
    /* Reloading over an active CoW mapping releases the old map and restores original bytes. */
    if (!ocriscv_snapshot_load_file(m3, spath)) return 1;
    ocriscv_ram_read(m3, 0x80000000ULL + 0x4000ULL, got, 32);
    if (memcmp(got, rpat, 32) != 0) { fprintf(stderr, "snap v3: reload over cow failed\n"); return 1; }
    /* Zeroing a mapped page must not free a pointer inside the mmap, and reload works after it. */
    if (!ocriscv_ram_zero(m3, 0x80000000ULL + 0x4000ULL, 32)) return 1;
    memset(got, 0x55, 32); ocriscv_ram_read(m3, 0x80000000ULL + 0x4000ULL, got, 32);
    for (int i = 0; i < 32; ++i) if (got[i] != 0) { fprintf(stderr, "snap v3: zero failed\n"); return 1; }
    if (!ocriscv_snapshot_load_file(m3, spath)) return 1;
    ocriscv_ram_read(m3, 0x80000000ULL + 0x4000ULL, got, 32);
    if (memcmp(got, rpat, 32) != 0) { fprintf(stderr, "snap v3: reload after zero failed\n"); return 1; }
    /* Unmapped zero pages stay sparse across v3 file round-trip. */
    uint8_t zgot[64]; ocriscv_ram_read(m3, 0x80000000ULL + 0x30000ULL, zgot, 64);
    for (int i = 0; i < 64; ++i) if (zgot[i] != 0) { fprintf(stderr, "snap v3: sparse zero mismatch\n"); return 1; }
    ocriscv_destroy(m4); ocriscv_destroy(m3); ocriscv_destroy(m2); ocriscv_destroy(m1); remove(spath);
    return 0;
}

static void xh_w64m(ocriscv_machine_t *m, uint64_t a, uint64_t v) { uint8_t b[8]; for (int i=0;i<8;++i) { b[i]=(uint8_t)v; v>>=8; } ocriscv_ram_write(m, a, b, 8); }
static void xh_w32m(ocriscv_machine_t *m, uint64_t a, uint32_t v) { uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)}; ocriscv_ram_write(m, a, b, 4); }
static void xh_trb(ocriscv_machine_t *m, uint64_t ring, int idx, uint64_t param, uint32_t status, uint32_t ctrl) {
    uint64_t a=ring+(uint64_t)idx*16U; xh_w64m(m,a,param); xh_w32m(m,a+8,status); xh_w32m(m,a+12,ctrl);
}
static int xh_ev_pop(ocriscv_machine_t *m, uint64_t ring, int *idx, uint64_t *param, uint32_t *status, uint32_t *ctrl) {
    uint8_t raw[16]; uint64_t a=ring+(uint64_t)(*idx)*16U;
    if (!ocriscv_ram_read(m,a,raw,16)) return 0;
    uint32_t c=(uint32_t)raw[12]|((uint32_t)raw[13]<<8)|((uint32_t)raw[14]<<16)|((uint32_t)raw[15]<<24);
    if ((c&1U)==0) return 0;
    *param=0; for(int i=7;i>=0;--i) *param=(*param<<8)|raw[i];
    *status=(uint32_t)raw[8]|((uint32_t)raw[9]<<8)|((uint32_t)raw[10]<<16)|((uint32_t)raw[11]<<24);
    *ctrl=c; (*idx)++;
    memset(raw,0,sizeof(raw)); ocriscv_ram_write(m,a,raw,16);
    return 1;
}
static uint32_t xh_mmio32(ocriscv_machine_t *m, uint64_t a) { uint64_t v=0; ocriscv_machine_mmio_read(m,a,4,&v); return (uint32_t)v; }
static void xh_mmio_w32(ocriscv_machine_t *m, uint64_t a, uint32_t v) { ocriscv_machine_mmio_write(m,a,4,v); }
static void xh_mmio_w64(ocriscv_machine_t *m, uint64_t a, uint64_t v) { ocriscv_machine_mmio_write(m,a,8,v); }
static int xh_send_ctrl_no_data(ocriscv_machine_t *m, uint64_t bar, uint64_t ring, int *idx, int slot, int *ev_idx, uint32_t bm, uint32_t req, uint32_t wval, uint32_t widx) {
    uint64_t setup = (uint64_t)(bm&0xFFU) | ((uint64_t)(req&0xFFU)<<8) | ((uint64_t)(wval&0xFFFFU)<<16) | ((uint64_t)(widx&0xFFFFU)<<32);
    xh_trb(m,ring,(*idx)++,setup,8,(2U<<10)|(1U<<6)|1U);
    xh_trb(m,ring,(*idx)++,0,0,(4U<<10)|(1U<<5)|1U);
    xh_mmio_w32(m,bar+0x2000U+(uint64_t)slot*4U,1U);
    uint64_t p=0; uint32_t st=0,ct=0;
    if (!xh_ev_pop(m,0x80004000ULL,ev_idx,&p,&st,&ct)) return 0;
    return ((st>>24)&0xFFU)==1U;
}
static int test_snapshot_device_state(void) {
    const uint64_t base = 0x80000000ULL;
    const uint32_t fsize = 256U * 1024U;
    ocriscv_machine_t *m1 = ocriscv_create(base, 1ULL << 20, 1U);
    ocriscv_machine_t *m2 = ocriscv_create(base, 1ULL << 20, 1U);
    if (!m1 || !m2) return 1;
    if (!ocriscv_ram_write(m1, base, "SNAP-DEV", 8U)) return 1;
    ocriscv_set_reg(m1, 0, 5, 0x1234ULL);
    ocriscv_set_pc(m1, 0, base + 0x40ULL);

    ocriscv_plic_t *p1 = ocriscv_plic_create(1), *p2 = ocriscv_plic_create(1);
    ocriscv_uart_t *u1 = ocriscv_uart_create(p1, OCRISCV_UART_IRQ, OCRISCV_UART_BASE_ADDR);
    ocriscv_uart_t *u2 = ocriscv_uart_create(p2, OCRISCV_UART_IRQ, OCRISCV_UART_BASE_ADDR);
    ocriscv_clint_dev_t *c1 = ocriscv_clint_dev_create(1), *c2 = ocriscv_clint_dev_create(1);
    ocriscv_rtc_t *r1 = ocriscv_rtc_create(p1, OCRISCV_RTC_IRQ, NULL, NULL);
    ocriscv_rtc_t *r2 = ocriscv_rtc_create(p2, OCRISCV_RTC_IRQ, NULL, NULL);
    ocriscv_pflash_t *pf10 = ocriscv_pflash_create(m1, 0, OCRISCV_PFLASH0_BASE_ADDR, 256U * 1024U, false, 0xFF);
    ocriscv_pflash_t *pf20 = ocriscv_pflash_create(m2, 0, OCRISCV_PFLASH0_BASE_ADDR, 256U * 1024U, true, 0x00);
    ocriscv_pflash_t *pf11 = ocriscv_pflash_create(m1, 1, OCRISCV_PFLASH1_BASE_ADDR, fsize, false, 0xFF);
    ocriscv_pflash_t *pf21 = ocriscv_pflash_create(m2, 1, OCRISCV_PFLASH1_BASE_ADDR, fsize, false, 0xFF);
    ocriscv_framebuffer_t *fb1 = ocriscv_framebuffer_create(m1, 0x70000000ULL, 64, 64, 0);
    ocriscv_framebuffer_t *fb2 = ocriscv_framebuffer_create(m2, 0x70000000ULL, 64, 64, 0);
    ocriscv_bochs_display_t *b1 = ocriscv_bochs_display_create_standalone(1024, 768);
    ocriscv_bochs_display_t *b2 = ocriscv_bochs_display_create_standalone(1024, 768);
    if (!p1 || !p2 || !u1 || !u2 || !c1 || !c2 || !r1 || !r2 ||
        !pf10 || !pf20 || !pf11 || !pf21 || !fb1 || !fb2 || !b1 || !b2) {
        fprintf(stderr, "snapshot-dev: alloc failed\n"); return 1;
    }
    /* Populate distinct device state on m1. */
    uint8_t p1pri[64 * 4]; memset(p1pri, 0, sizeof(p1pri));
    for (int i = 0; i < 64; ++i) { uint32_t v = (uint32_t)(i * 3 + 1); memcpy(p1pri + i * 4, &v, 4); ocriscv_plic_write32(p1, 4U * (uint64_t)i, v); }
    ocriscv_plic_write32(p1, 0x2080ULL, (1U << 5) | (1U << 6));
    ocriscv_plic_set_irq_level(p1, 5, true);
    ocriscv_plic_set_irq_level(p1, 6, true);
    (void)ocriscv_uart_push_rx_bytes(u1, "AB\x03", 3U);
    ocriscv_clint_dev_set_mtime(c1, 0x123456789ULL);
    ocriscv_clint_dev_set_mtimecmp(c1, 0, 0x1111222233334444ULL);
    ocriscv_clint_dev_set_sbi_timer(c1, 0, 0x5555666677778888ULL);
    ocriscv_clint_dev_set_msip(c1, 0, 1);
    ocriscv_clint_dev_set_sbi_ipi(c1, 0, true);
    ocriscv_rtc_state_t rst; memset(&rst, 0, sizeof(rst));
    rst.time_offset_ns = 0xABCDEF0123ULL; rst.alarm_next_ns = 0x1234567890ULL;
    rst.latched_high = 0x55AAU; rst.alarm_running = true; rst.irq_enabled = true; rst.irq_pending = true;
    ocriscv_rtc_set_state(r1, &rst);
    uint8_t pg[4096]; memset(pg, 0xA5, sizeof(pg));
    if (!ocriscv_pflash_load_page(pf11, 2, pg)) { fprintf(stderr, "snapshot-dev: pflash load page\n"); return 1; }
    memset(pg, 0x5A, sizeof(pg));
    if (!ocriscv_pflash_load_page(pf10, 0, pg)) { fprintf(stderr, "snapshot-dev: pflash0 load page\n"); return 1; }
    if (!ocriscv_pflash_fill(pf11, 0x4000ULL, 0x1000ULL, 0x00)) { fprintf(stderr, "snapshot-dev: pflash fill\n"); return 1; }
    uint32_t *fbpx = ocriscv_framebuffer_pixels_mut(fb1);
    if (!fbpx) return 1;
    for (int i = 0; i < 64 * 64; ++i) fbpx[i] = (uint32_t)(0x00102030U + (uint32_t)i * 7U);
    ocriscv_bochs_state_t bst; memset(&bst, 0, sizeof(bst));
    bst.preferred_w = 800; bst.preferred_h = 600; bst.vbe_id = 0xB0C5;
    bst.vbe_xres = 640; bst.vbe_yres = 480; bst.vbe_bpp = 32; bst.vbe_enable = 1;
    bst.virt_w = 640; bst.virt_h = 480; bst.unblanked = 1; bst.qext_endian = 0x1E1E1E1E;
    bst.mode_set_count = 7; bst.os_mode_set = true;
    ocriscv_bochs_display_set_state(b1, &bst);
    ocriscv_bochs_display_get_state(b1, &bst);
    /* VirtIO block queue state. */
    uint8_t disk1[4096], disk2[4096]; memset(disk1, 0x11, sizeof(disk1)); memset(disk2, 0x22, sizeof(disk2));
    ocriscv_block_backend_t *be1 = ocriscv_block_backend_memory_create(disk1, sizeof(disk1), false, false);
    ocriscv_block_backend_t *be2 = ocriscv_block_backend_memory_create(disk2, sizeof(disk2), false, false);
    ocriscv_virtio_block_t *vb1 = ocriscv_virtio_block_create(m1, p1, 0, OCRISCV_VIRTIO_BLK_BASE_ADDR, OCRISCV_VIRTIO_BLK_BASE_IRQ, be1);
    ocriscv_virtio_block_t *vb2 = ocriscv_virtio_block_create(m2, p2, 0, OCRISCV_VIRTIO_BLK_BASE_ADDR, OCRISCV_VIRTIO_BLK_BASE_IRQ, be2);
    if (!vb1 || !vb2) return 1;
    ocriscv_machine_add_device(m1, ocriscv_virtio_block_device(vb1));
    ocriscv_machine_add_device(m2, ocriscv_virtio_block_device(vb2));
    uint64_t qbase = OCRISCV_VIRTIO_BLK_BASE_ADDR;
    ocriscv_machine_mmio_write(m1, qbase + 0x030ULL, 4, 0);    /* queue_sel */
    ocriscv_machine_mmio_write(m1, qbase + 0x038ULL, 4, 8);    /* queue_num */
    ocriscv_machine_mmio_write(m1, qbase + 0x080ULL, 4, 0x10000);
    ocriscv_machine_mmio_write(m1, qbase + 0x084ULL, 4, 0x0);
    ocriscv_machine_mmio_write(m1, qbase + 0x090ULL, 4, 0x11000);
    ocriscv_machine_mmio_write(m1, qbase + 0x0A0ULL, 4, 0x12000);
    ocriscv_machine_mmio_write(m1, qbase + 0x044ULL, 4, 1);    /* ready */
    ocriscv_machine_mmio_write(m1, qbase + 0x070ULL, 4, 4);    /* DRIVER_OK */
    if (!ocriscv_snapshot_register_platform_devices(m1, p1, u1, c1, r1, b1, fb1) ||
        !ocriscv_snapshot_register_platform_devices(m2, p2, u2, c2, r2, b2, fb2)) {
        fprintf(stderr, "snapshot-dev: register failed\n"); return 1;
    }
    size_t slen = 0U;
    uint8_t *snap = ocriscv_snapshot_export(m1, &slen);
    if (!snap || slen < 128U) { fprintf(stderr, "snapshot-dev: export failed\n"); return 1; }
    if (!ocriscv_snapshot_import(m2, snap, slen)) {
        fprintf(stderr, "snapshot-dev: import failed len=%zu\n", slen); free(snap); return 1;
    }
    free(snap);
    /* Verify CPU/RAM + PLIC/UART/CLINT/RTC/PFlash/FB/Bochs/VirtIO block. */
    uint8_t rb[8]; ocriscv_ram_read(m2, base, rb, 8);
    if (memcmp(rb, "SNAP-DEV", 8) != 0 || ocriscv_get_reg(m2, 0, 5) != 0x1234ULL ||
        ocriscv_get_pc(m2, 0) != base + 0x40ULL) { fprintf(stderr, "snapshot-dev: cpu/ram\n"); return 1; }
    uint32_t pri1[64], pri2[64], th1[16], th2[16]; uint64_t en1[16], en2[16], lv1, lv2, pd1, pd2, cl1, cl2;
    ocriscv_plic_export_state(p1, pri1, en1, th1, &lv1, &pd1, &cl1);
    ocriscv_plic_export_state(p2, pri2, en2, th2, &lv2, &pd2, &cl2);
    if (memcmp(pri1, pri2, sizeof(pri1)) || memcmp(en1, en2, sizeof(en1)) || memcmp(th1, th2, sizeof(th1)) ||
        lv1 != lv2 || pd1 != pd2 || cl1 != cl2) { fprintf(stderr, "snapshot-dev: plic\n"); return 1; }
    ocriscv_uart_state_t us1, us2; memset(&us1, 0, sizeof(us1)); memset(&us2, 0, sizeof(us2));
    if (!ocriscv_uart_export_state(u1, &us1) || !ocriscv_uart_export_state(u2, &us2)) return 1;
    bool uart_ok = us1.ier == us2.ier && us1.lcr == us2.lcr && us1.mcr == us2.mcr && us1.scr == us2.scr &&
                   us1.dll == us2.dll && us1.dlm == us2.dlm && us1.fifo_enabled == us2.fifo_enabled &&
                   us1.tx_irq_pending == us2.tx_irq_pending && us1.rx_len == us2.rx_len && us1.tx_len == us2.tx_len &&
                   (us1.rx_len == 0 || memcmp(us1.rx_data, us2.rx_data, us1.rx_len) == 0) &&
                   (us1.tx_len == 0 || memcmp(us1.tx_data, us2.tx_data, us1.tx_len) == 0);
    ocriscv_uart_state_free(&us1); ocriscv_uart_state_free(&us2);
    if (!uart_ok || ocriscv_uart_rx_count(u2) != 3U) { fprintf(stderr, "snapshot-dev: uart\n"); return 1; }
    ocriscv_clint_state_t cs1, cs2; memset(&cs1, 0, sizeof(cs1)); memset(&cs2, 0, sizeof(cs2));
    ocriscv_clint_dev_export_state(c1, &cs1); ocriscv_clint_dev_export_state(c2, &cs2);
    if (memcmp(&cs1, &cs2, sizeof(cs1)) != 0) { fprintf(stderr, "snapshot-dev: clint\n"); return 1; }
    ocriscv_rtc_state_t rs1, rs2; memset(&rs1, 0, sizeof(rs1)); memset(&rs2, 0, sizeof(rs2));
    ocriscv_rtc_get_state(r1, &rs1); ocriscv_rtc_get_state(r2, &rs2);
    if (memcmp(&rs1, &rs2, sizeof(rs1)) != 0) { fprintf(stderr, "snapshot-dev: rtc\n"); return 1; }
    for (uint32_t pgidx = 0U; pgidx < 2U; ++pgidx) {
        uint8_t pa[4096], pb[4096];
        if (pgidx == 0U) {
            uint8_t p1a[4096], p1b[4096];
            bool a1 = false, a2 = false; uint8_t f1 = 0, f2 = 0;
            ocriscv_pflash_get_page(pf10, 0, p1a, &f1, &a1); ocriscv_pflash_get_page(pf20, 0, p1b, &f2, &a2);
            if (f1 != f2 || a1 != a2 || memcmp(p1a, p1b, 4096) != 0) { fprintf(stderr, "snapshot-dev: pflash0 ro\n"); return 1; }
        } else {
            for (uint32_t p = 0U; p < 4U; ++p) {
                (void)pa; (void)pb;
                uint8_t q1[4096], q2[4096]; bool a1 = false, a2 = false; uint8_t f1 = 0, f2 = 0;
                ocriscv_pflash_get_page(pf11, p, q1, &f1, &a1); ocriscv_pflash_get_page(pf21, p, q2, &f2, &a2);
                if (f1 != f2 || a1 != a2 || memcmp(q1, q2, 4096) != 0) { fprintf(stderr, "snapshot-dev: pflash1 page %u\n", p); return 1; }
            }
        }
    }
    ocriscv_bochs_state_t b1s, b2s; memset(&b1s, 0, sizeof(b1s)); memset(&b2s, 0, sizeof(b2s));
    ocriscv_bochs_display_get_state(b1, &b1s); ocriscv_bochs_display_get_state(b2, &b2s);
    if (memcmp(&b1s, &b2s, sizeof(b1s)) != 0) { fprintf(stderr, "snapshot-dev: bochs\n"); return 1; }
    if (memcmp(ocriscv_framebuffer_pixels(fb1), ocriscv_framebuffer_pixels(fb2), 64U * 64U * 4U) != 0) {
        fprintf(stderr, "snapshot-dev: framebuffer\n"); return 1;
    }
    uint64_t v;
    ocriscv_machine_mmio_read(m2, qbase + 0x038ULL, 4, &v); if (v != 8ULL) { fprintf(stderr, "snapshot-dev: vblk qnum %llu\n", (unsigned long long)v); return 1; }
    ocriscv_machine_mmio_read(m2, qbase + 0x044ULL, 4, &v); if (v != 1ULL) { fprintf(stderr, "snapshot-dev: vblk ready %llu\n", (unsigned long long)v); return 1; }
    ocriscv_machine_mmio_read(m2, qbase + 0x080ULL, 4, &v); if (v != 0x10000ULL) { fprintf(stderr, "snapshot-dev: vblk desc %llu\n", (unsigned long long)v); return 1; }
    ocriscv_machine_mmio_read(m2, qbase + 0x090ULL, 4, &v); if (v != 0x11000ULL) { fprintf(stderr, "snapshot-dev: vblk avail %llu\n", (unsigned long long)v); return 1; }
    ocriscv_machine_mmio_read(m2, qbase + 0x0A0ULL, 4, &v); if (v != 0x12000ULL) { fprintf(stderr, "snapshot-dev: vblk used %llu\n", (unsigned long long)v); return 1; }
    ocriscv_machine_mmio_read(m2, qbase + 0x070ULL, 4, &v); if (v != 4ULL) { fprintf(stderr, "snapshot-dev: vblk status %llu\n", (unsigned long long)v); return 1; }
    /* Also exercise OCRSNAP1 v3 sparse-file save/load with all device sections. */
    const char *sdev_path = "/tmp/ocriscv_snap_dev_test.bin";
    if (!ocriscv_snapshot_save_file(m1, sdev_path) || !ocriscv_snapshot_load_file(m2, sdev_path)) {
        fprintf(stderr, "snapshot-dev: v3 file save/load failed\n"); remove(sdev_path); return 1;
    }
    remove(sdev_path);
    if (ocriscv_uart_rx_count(u2) != 3U) { fprintf(stderr, "snapshot-dev: v3 uart count\n"); return 1; }
    ocriscv_rtc_get_state(r2, &rs2);
    if (memcmp(&rs1, &rs2, sizeof(rs1)) != 0) { fprintf(stderr, "snapshot-dev: v3 rtc\n"); return 1; }
    {
        uint8_t q1[4096], q2[4096]; bool a1 = false, a2 = false; uint8_t f1 = 0, f2 = 0;
        ocriscv_pflash_get_page(pf11, 2, q1, &f1, &a1); ocriscv_pflash_get_page(pf21, 2, q2, &f2, &a2);
        if (f1 != f2 || a1 != a2 || memcmp(q1, q2, 4096) != 0) { fprintf(stderr, "snapshot-dev: v3 pflash\n"); return 1; }
    }
    ocriscv_machine_mmio_read(m2, qbase + 0x038ULL, 4, &v); if (v != 8ULL) { fprintf(stderr, "snapshot-dev: v3 vblk\n"); return 1; }

    ocriscv_virtio_block_destroy(vb1); ocriscv_virtio_block_destroy(vb2);
    ocriscv_block_backend_destroy(be1); ocriscv_block_backend_destroy(be2);
    ocriscv_bochs_display_destroy(b1); ocriscv_bochs_display_destroy(b2);
    ocriscv_framebuffer_destroy(fb1); ocriscv_framebuffer_destroy(fb2);
    ocriscv_pflash_destroy(pf10); ocriscv_pflash_destroy(pf20);
    ocriscv_pflash_destroy(pf11); ocriscv_pflash_destroy(pf21);
    ocriscv_rtc_destroy(r1); ocriscv_rtc_destroy(r2);
    ocriscv_clint_dev_destroy(c1); ocriscv_clint_dev_destroy(c2);
    ocriscv_uart_destroy(u1); ocriscv_uart_destroy(u2);
    ocriscv_plic_destroy(p1); ocriscv_plic_destroy(p2);
    ocriscv_destroy(m1); ocriscv_destroy(m2);
    return 0;
}

static int test_usb_and_xhci(void) {
    const uint64_t base=0x80000000ULL;
    ocriscv_machine_t *m=ocriscv_create(base, 512ULL<<10, 1U);
    ocriscv_plic_t *plic=ocriscv_plic_create(1);
    ocriscv_pci_bus_t *bus=ocriscv_pci_bus_create(m,plic);
    if(!m||!plic||!bus) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    ocriscv_machine_add_device(m,ocriscv_pci_bus_ecam_device(bus));
    ocriscv_machine_add_device(m,ocriscv_pci_bus_mmio_device(bus));
    ocriscv_machine_add_device(m,ocriscv_pci_bus_io_device(bus));
    test_audio2_t h; memset(&h,0,sizeof(h));
    ocriscv_audio_host_t ah={.user=&h,.is_closed=ta2_closed,.write_playback_le=ta2_write,.read_capture_le=ta2_read,.set_stream_active=ta2_active};
    g_audio_fake_ns=100000000ULL;
    ocriscv_xhci_usb_t *xhci=ocriscv_xhci_usb_create(bus,10,m);
    ocriscv_usb_audio_t *ua=ocriscv_usb_audio_create(&ah);
    if(!xhci||!ua) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    ocriscv_xhci_usb_set_clock(xhci,audio_fake_clock,NULL);
    uint64_t ecam=OCRISCV_PCI_ECAM_BASE_ADDR, cfg=ecam+(10ULL<<15), v64=0;
    if(!ocriscv_machine_mmio_read(m,cfg,4,&v64)||(uint32_t)v64!=0x000D1B36U) { fprintf(stderr,"xhci id %llx\n",(unsigned long long)v64); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(!ocriscv_machine_mmio_read(m,cfg+0x10,4,&v64)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    ocriscv_machine_mmio_write(m,cfg+0x10,4,0xFFFFFFFFULL);
    ocriscv_machine_mmio_read(m,cfg+0x10,4,&v64);
    if((uint32_t)v64!=0xFFFFC000U) { fprintf(stderr,"xhci bar mask %x\n",(unsigned)v64); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    ocriscv_machine_mmio_write(m,cfg+0x10,4,0x42000000ULL);
    ocriscv_machine_mmio_write(m,cfg+0x04,2,6);
    const uint64_t bar=0x42000000ULL;
    if(xh_mmio32(m,bar+0x00)!=0x01000040U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(xh_mmio32(m,bar+0x04)!=(13U<<24|(1U<<8)|16U)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(xh_mmio32(m,bar+0x10)!=0x00080001U) { fprintf(stderr,"hcc %x\n",xh_mmio32(m,bar+0x10)); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(xh_mmio32(m,bar+0x20)!=0x02000402U||xh_mmio32(m,bar+0x30)!=0x03000002U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    /* reset + configure ring/event ring */
    xh_mmio_w32(m,bar+0x40,2U);
    xh_mmio_w32(m,bar+0x78,16U);
    const uint64_t DCBAA=base+0x1000ULL, CMD=base+0x2000ULL, ERST=base+0x3000ULL, EVT=base+0x4000ULL,
                   ICTX=base+0x5000ULL, OCTX=base+0x6000ULL, EP0=base+0x8000ULL, OUTR=base+0x9000ULL,
                   INR=base+0xA000ULL, DBUF=base+0xC000ULL, DBUF2=base+0xD000ULL;
    xh_mmio_w64(m,bar+0x70,DCBAA); xh_w64m(m,DCBAA+8,OCTX);
    xh_mmio_w64(m,bar+0x58,CMD|1ULL);
    xh_w64m(m,ERST,EVT); xh_w32m(m,ERST+8,32);
    xh_mmio_w32(m,bar+0x1020+0x08,1U);
    xh_mmio_w64(m,bar+0x1020+0x18,EVT);
    xh_mmio_w64(m,bar+0x1020+0x10,ERST);
    xh_mmio_w32(m,bar+0x1020+0x00,3U);
    xh_mmio_w32(m,bar+0x40,5U);
    int evi=0; uint64_t ep=0; uint32_t est=0,ect=0;
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((ect>>10)&0x3F)!=34U||((ep>>24)&0xFF)!=1U) { fprintf(stderr,"init psc1 %x %llx\n",ect,(unsigned long long)ep); return 1; }
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((ect>>10)&0x3F)!=34U||((ep>>24)&0xFF)!=2U) { fprintf(stderr,"init psc2 %x %llx\n",ect,(unsigned long long)ep); return 1; }
    /* attach audio on port 3, poll -> PSC event */
    if(xh_mmio32(m,bar+0x440+2*0x10)&1U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(!ocriscv_xhci_usb_attach_port_device(xhci,3,ocriscv_usb_audio_device(ua))) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    ocriscv_xhci_usb_poll(xhci);
    uint32_t p3=xh_mmio32(m,bar+0x440+2*0x10);
    if((p3&1U)==0||(p3&(1U<<17))==0||((p3>>10)&0xF)!=1U){ fprintf(stderr,"port3 %x\n",p3); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((ect>>10)&0x3F)!=34U||((ep>>24)&0xFF)!=3U){ fprintf(stderr,"psc ev %x %llx\n",ect,(unsigned long long)ep); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    xh_mmio_w32(m,bar+0x440+2*0x10,1U<<17);
    xh_mmio_w32(m,bar+0x440+2*0x10,1U<<4);
    xh_mmio_w32(m,bar+0x440+2*0x10,1U<<21);
    while(xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)){}
    /* enable slot */
    int ci=0;
    xh_trb(m,CMD,ci++,0,0,(9U<<10)|1U);
    xh_mmio_w32(m,bar+0x2000,0);
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((est>>24)&0xFF)!=1U||((ect>>24)&0xFF)!=1) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    /* address device */
    ocriscv_ram_zero(m, 0x80005000ULL, 0x200);
    xh_w32m(m,ICTX+4,3); xh_w32m(m,ICTX+0x20,(1U<<27)|(2U<<20)); xh_w32m(m,ICTX+0x24,3U<<16);
    xh_w32m(m,ICTX+0x44,(64U<<16)|(4U<<3)|(3U<<1)); xh_w64m(m,ICTX+0x48,EP0|1ULL);
    xh_trb(m,CMD,ci++,ICTX,0,(1U<<24)|(11U<<10)|1U);
    xh_mmio_w32(m,bar+0x2000,0);
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((est>>24)&0xFF)!=1U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    /* configure endpoints 4 & 7 */
    ocriscv_ram_zero(m, 0x80005000ULL, 0x200);
    xh_w32m(m,ICTX+4,(1U<<0)|(1U<<4)|(1U<<7));
    xh_w32m(m,ICTX+0x20,(7U<<27)|(2U<<20)); xh_w32m(m,ICTX+0x24,3U<<16);
    uint64_t ep4=ICTX+0x20+4*0x20, ep7=ICTX+0x20+7*0x20;
    xh_w32m(m,ep4+4,(196U<<16)|(1U<<3)); xh_w64m(m,ep4+8,OUTR|1ULL);
    xh_w32m(m,ep7+4,(196U<<16)|(5U<<3)); xh_w64m(m,ep7+8,INR|1ULL);
    xh_trb(m,CMD,ci++,ICTX,0,(1U<<24)|(12U<<10)|1U);
    xh_mmio_w32(m,bar+0x2000,0);
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((est>>24)&0xFF)!=1U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    /* control: set configuration 1, alt 1/2 */
    int ei=0;
    if(!xh_send_ctrl_no_data(m,bar,EP0,&ei,1,&evi,0x00,0x09,1,0)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(!xh_send_ctrl_no_data(m,bar,EP0,&ei,1,&evi,0x01,0x0B,1,1)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(!xh_send_ctrl_no_data(m,bar,EP0,&ei,1,&evi,0x01,0x0B,2,2)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(ocriscv_usb_audio_configuration(ua)!=1||ocriscv_usb_audio_playback_alt(ua)!=1||ocriscv_usb_audio_capture_alt(ua)!=2) { fprintf(stderr,"ua cfg %d %d %d\n",ocriscv_usb_audio_configuration(ua),ocriscv_usb_audio_playback_alt(ua),ocriscv_usb_audio_capture_alt(ua)); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(!h.pb_active||!h.cap_active) { fprintf(stderr,"ua active %d %d\n",h.pb_active,h.cap_active); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    /* control IN descriptor: 18 bytes */
    uint64_t setup=(0x80U)|(6ULL<<8)|(0x0100ULL<<16)|(0ULL<<32)|(18ULL<<48);
    xh_trb(m,EP0,ei++,setup,8,(2U<<10)|(1U<<6)|1U);
    xh_trb(m,EP0,ei++,DBUF,18,(3U<<10)|(1U<<16)|1U);
    xh_trb(m,EP0,ei++,0,0,(4U<<10)|(1U<<5)|1U);
    xh_mmio_w32(m,bar+0x2000+4,1);
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((est>>24)&0xFF)!=1U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    uint8_t d[18]; ocriscv_ram_read(m,DBUF,d,18);
    if(d[0]!=18||d[1]!=1||d[8]!=(OCRISCV_USB_VID&0xFF)||d[10]!=(OCRISCV_USB_AUDIO_PID&0xFF)) { fprintf(stderr,"desc %d %d %x\n",d[0],d[1],d[10]); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    /* 4 isoch OUT TDs */
    uint8_t pcm[192]; for(int i=0;i<48;++i){ int16_t l=(int16_t)(3000+i*10), r=(int16_t)(-3000-i*10); pcm[i*4]=l; pcm[i*4+1]=(uint16_t)l>>8; pcm[i*4+2]=r; pcm[i*4+3]=(uint16_t)r>>8; }
    ocriscv_ram_write(m,DBUF,pcm,96); ocriscv_ram_write(m,DBUF+96,pcm+96,96);
    int oi=0;
    for(int td=0;td<4;++td){
        xh_trb(m,OUTR,oi++,DBUF,96,(1U<<31)|(5U<<10)|(1U<<4)|1U);
        xh_trb(m,OUTR,oi++,DBUF+96,96,(1U<<10)|(1U<<4)|1U);
        xh_trb(m,OUTR,oi++,0xCAFE0000ULL+td,0,(7U<<10)|(1U<<5)|1U);
    }
    xh_mmio_w32(m,bar+0x2000+4,4);
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||(ep&0xFFFFFF00ULL)!=0xCAFE0000ULL||(est&0xFFFFFF)!=192||((ect>>10)&0x3F)!=32||(ect&4)==0) { fprintf(stderr,"ed ev %llx %x %x\n",(unsigned long long)ep,est,ect); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(h.playback_len!=192) { fprintf(stderr,"pb len %zu\n",h.playback_len); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    g_audio_fake_ns+=3ULL*1000000ULL;
    ocriscv_xhci_usb_poll(xhci);
    if(h.playback_len!=768) { fprintf(stderr,"pb len after poll %zu\n",h.playback_len); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    int drained=0; while(xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)) drained++;
    if(drained!=3) { fprintf(stderr,"drained %d\n",drained); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    /* isoch IN capture */
    h.cap_counter=0;
    xh_trb(m,INR,0,DBUF2,196,(1U<<31)|(5U<<10)|(1U<<5)|(1U<<2)|1U);
    xh_trb(m,INR,1,DBUF2+256,196,(1U<<31)|(5U<<10)|(1U<<5)|(1U<<2)|1U);
    xh_mmio_w32(m,bar+0x2000+4,7);
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((est>>24)&0xFF)!=13U||(est&0xFFFFFF)!=4U) { fprintf(stderr,"in ev ep=%llx st=%x ct=%x evi=%d\n",(unsigned long long)ep,est,ect,evi); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    uint8_t inb[4]; ocriscv_ram_read(m,DBUF2,inb,4);
    if((int16_t)(inb[0]|(inb[1]<<8))!=1000){ fprintf(stderr,"in sample %x %x\n",inb[0],inb[1]); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    /* stop endpoint + set tr dequeue */
    xh_trb(m,CMD,ci++,0,0,(1U<<24)|(7U<<16)|(15U<<10)|1U);
    xh_mmio_w32(m,bar+0x2000,0);
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((ect>>10)&0x3F)!=32U||((est>>24)&0xFF)!=26U) { fprintf(stderr,"stop trb ev %x %x\n",est,ect); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((ect>>10)&0x3F)!=33U||((est>>24)&0xFF)!=1U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    xh_trb(m,CMD,ci++,INR+2*16,0,(1U<<24)|(7U<<16)|(16U<<10)|1U);
    xh_mmio_w32(m,bar+0x2000,0);
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((est>>24)&0xFF)!=1U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    /* detach port -> CCS clear + PSC event */
    if(ocriscv_xhci_usb_detach_port_device(xhci,3)!=ocriscv_usb_audio_device(ua)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    ocriscv_xhci_usb_poll(xhci);
    p3=xh_mmio32(m,bar+0x440+2*0x10);
    if((p3&1U)!=0||(p3&(1U<<17))==0) { fprintf(stderr,"detach p3 %x\n",p3); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(!xh_ev_pop(m,EVT,&evi,&ep,&est,&ect)||((ect>>10)&0x3F)!=34U||((ep>>24)&0xFF)!=3U) { fprintf(stderr,"detach ev %x\n",ect); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    /* USB mass storage BOT direct API */
    static uint8_t disk[65536]; for(int i=0;i<65536;++i) disk[i]=(uint8_t)(i*7+3);
    ocriscv_block_backend_t *be=ocriscv_block_backend_memory_create(disk,sizeof(disk),false,false);
    ocriscv_usb_mass_storage_t *ms=ocriscv_usb_mass_storage_create(be,512,false,false);
    if(!be||!ms) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    ocriscv_usb_device_t *md=ocriscv_usb_mass_storage_device(ms);
    uint8_t cbw[31]; memset(cbw,0,sizeof(cbw));
    uint8_t *p=cbw;
    uint32_t sig=0x43425355U; p[0]=sig;p[1]=sig>>8;p[2]=sig>>16;p[3]=sig>>24;
    uint32_t tag=0x11223344U; p[4]=tag;p[5]=tag>>8;p[6]=tag>>16;p[7]=tag>>24;
    uint32_t dlen=36; p[8]=dlen;p[9]=dlen>>8;p[10]=dlen>>16;p[11]=dlen>>24;
    p[12]=0x80; p[14]=6; p[15]=0x12; p[19]=36;
    if(!ocriscv_usb_device_bulk_out(md,2,cbw,31)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    uint8_t inq[36]; int n=ocriscv_usb_device_bulk_in(md,5,inq,36);
    if(n!=36||inq[0]!=0||inq[2]!=5||memcmp(inq+8,"OCRISCV ",8)!=0) { fprintf(stderr,"inq n=%d %s\n",n,inq+8); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    uint8_t csw[13]; n=ocriscv_usb_device_bulk_in(md,5,csw,13);
    if(n!=13||csw[0]!=0x55||csw[1]!=0x53||csw[2]!=0x42||csw[3]!=0x53||((uint32_t)csw[4]|((uint32_t)csw[5]<<8)|((uint32_t)csw[6]<<16)|((uint32_t)csw[7]<<24))!=tag||csw[12]!=0) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    /* READ CAPACITY(10) */
    memset(cbw,0,sizeof(cbw)); p=cbw; p[0]=0x55;p[1]=0x53;p[2]=0x42;p[3]=0x43; tag++; p[4]=tag;p[5]=tag>>8;p[6]=tag>>16;p[7]=tag>>24; p[8]=8; p[12]=0x80; p[14]=10; p[15]=0x25;
    if(!ocriscv_usb_device_bulk_out(md,2,cbw,31)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    uint8_t cap[8]; if(ocriscv_usb_device_bulk_in(md,5,cap,8)!=8) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    uint32_t last=(uint32_t)cap[0]<<24|(uint32_t)cap[1]<<16|(uint32_t)cap[2]<<8|cap[3];
    uint32_t bs=(uint32_t)cap[4]<<24|(uint32_t)cap[5]<<16|(uint32_t)cap[6]<<8|cap[7];
    if(last!=127||bs!=512) { fprintf(stderr,"cap %u %u\n",last,bs); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(ocriscv_usb_device_bulk_in(md,5,csw,13)!=13||csw[12]!=0) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    /* READ(10) LBA 1, 1 block */
    memset(cbw,0,sizeof(cbw)); p=cbw; p[0]=0x55;p[1]=0x53;p[2]=0x42;p[3]=0x43; tag++; p[4]=tag;p[5]=tag>>8;p[6]=tag>>16;p[7]=tag>>24; p[8]=0; p[9]=2; p[12]=0x80; p[14]=10; p[15]=0x28; p[20]=1; p[23]=1;
    /* dlen=512 little endian: p[8]=0, p[9]=2 */
    if(!ocriscv_usb_device_bulk_out(md,2,cbw,31)) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    uint8_t rb[512]; if(ocriscv_usb_device_bulk_in(md,5,rb,512)!=512) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(rb[0]!=disk[512]||rb[511]!=disk[1023]) { fprintf(stderr,"read10 %x %x\n",rb[0],disk[512]); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    if(ocriscv_usb_device_bulk_in(md,5,csw,13)!=13||csw[12]!=0) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(ocriscv_usb_mass_storage_completed_commands(ms)<3) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    ocriscv_usb_mass_storage_destroy(ms);
    ocriscv_block_backend_destroy(be);
    /* USB HID keyboard + tablet cores */
    ocriscv_usb_hid_t *kbd=ocriscv_usb_hid_create(false), *tab=ocriscv_usb_hid_create(true);
    if(!kbd||!tab) return 1;
    ocriscv_usb_device_t *kd=ocriscv_usb_hid_device(kbd), *td_dev=ocriscv_usb_hid_device(tab);
    uint8_t hbuf[128];
    if(ocriscv_usb_device_control(kd,0x80,6,0x0100,0,18,NULL,0,hbuf,sizeof(hbuf))!=18||hbuf[8]!=0x27||hbuf[10]!=1) { fprintf(stderr,"hid kbd desc\n"); return 1; }
    if(ocriscv_usb_device_control(kd,0x80,6,0x0200,0,34,NULL,0,hbuf,sizeof(hbuf))!=34||hbuf[18]!=9||hbuf[19]!=0x21) { fprintf(stderr,"hid cfg\n"); return 1; }
    if(ocriscv_usb_device_control(kd,0x81,6,0x2200,0,64,NULL,0,hbuf,sizeof(hbuf))!=64||hbuf[0]!=5||hbuf[63]!=0xC0) { fprintf(stderr,"hid repdesc\n"); return 1; }
    if(!ocriscv_usb_hid_push_key(kbd,0x04,true)||ocriscv_usb_hid_pending_reports(kbd)!=1) return 1;
    int hn=ocriscv_usb_device_bulk_in(kd,3,hbuf,8);
    if(hn!=8||hbuf[0]!=0||hbuf[2]!=4) { fprintf(stderr,"hid kbd report %d %x\n",hn,hbuf[2]); return 1; }
    uint8_t led=5; ocriscv_usb_device_control(kd,0x21,0x09,0,0,1,&led,1,NULL,0);
    if(ocriscv_usb_hid_keyboard_leds(kbd)!=5) return 1;
    if(ocriscv_usb_hid_release_all_keys(kbd)!=1) return 1;
    hn=ocriscv_usb_device_bulk_in(kd,3,hbuf,8); if(hn!=8||hbuf[2]!=0) return 1;
    ocriscv_usb_hid_push_mouse_move(tab,1000,2000); ocriscv_usb_hid_push_mouse_move(tab,1500,2500);
    if(ocriscv_usb_hid_pending_reports(tab)!=1) return 1;
    ocriscv_usb_hid_push_mouse_button(tab,0,true); ocriscv_usb_hid_push_mouse_wheel(tab,3);
    if(ocriscv_usb_hid_pending_reports(tab)!=3) return 1;
    hn=ocriscv_usb_device_bulk_in(td_dev,3,hbuf,8);
    if(hn!=6||hbuf[0]!=0||hbuf[1]!=(1500&0xFF)||hbuf[2]!=(1500>>8)||hbuf[3]!=(2500&0xFF)) { fprintf(stderr,"hid tab move %d\n",hn); return 1; }
    hn=ocriscv_usb_device_bulk_in(td_dev,3,hbuf,8); if(hn!=6||hbuf[0]!=1) return 1;
    hn=ocriscv_usb_device_bulk_in(td_dev,3,hbuf,8); if(hn!=6||hbuf[5]!=(uint8_t)3) return 1;
    ocriscv_usb_hid_destroy(kbd); ocriscv_usb_hid_destroy(tab);
    ocriscv_usb_audio_destroy(ua);
    ocriscv_xhci_usb_destroy(xhci);
    ocriscv_pci_bus_destroy(bus); ocriscv_plic_destroy(plic); ocriscv_destroy(m);
    return 0;
}

static const uint8_t k_rawfixed[] = {99,23,81,212,179,246,8,77,202,175,233,156,182,120,195,222,83,215,159,124,252,199,45,161,106,100,239,19,153,86,220,208,59,107,249,150,131,231,110,191,248,202,196,47,163,105,230,28,16,155,85,222,50,113,222,234,29,71,47,221,127,243,147,77,88,65,215,202,61,36,49,175,186,99,234,162,245,123,78,94,123,252,225,47,151,184,138,161,157,119,68,106,81,125,207,204,101,155,15,156,189,245,252,11,35,159,180,134,169,147,127,76,102,89,243,132,185,171,182,31,185,120,239,245,15,86,33,121,29,75,183,224,132,220,170,246,41,11,215,237,62,113,245,209,251,63,156,98,202,6,182,94,225,41,133,117,221,51,150,110,218,127,230,230,179,207,12,188,82,234,38,142,126,209,25,165,77,253,115,86,110,59,124,225,238,171,239,44,130,114,218,22,174,65,241,57,149,109,147,23,172,221,117,252,202,195,119,191,57,68,149,244,109,60,195,146,11,106,187,166,47,217,184,239,244,141,167,159,254,243,72,170,25,59,248,70,165,151,52,246,205,94,177,245,208,249,59,47,191,49,11,200,106,153,187,4,198,101,87,180,78,154,191,102,231,177,203,15,222,254,98,31,245,255,104,252,143,166,255,209,252,63,90,254,141,150,255,163,245,223,104,253,63,218,254,25,109,255,141,182,127,71,219,255,163,253,159,209,254,223,8,232,255,2,0};
static const uint8_t k_rawdyn[] = {237,197,65,17,0,32,8,0,176,108,8,8,253,19,217,195,219,62,139,147,213,119,54,108,219,182,109,219,246,183,63};

static bool dt_write_at(FILE *f, uint64_t off, const void *data, size_t len) {
    return fseek(f, (long)off, SEEK_SET) == 0 && fwrite(data, 1, len, f) == len;
}
static void dt_wr_le16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void dt_wr_le32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void dt_wr_le64(uint8_t *p, uint64_t v) { dt_wr_le32(p,(uint32_t)v); dt_wr_le32(p+4,(uint32_t)(v>>32)); }
static void dt_wr_be32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)(v>>24); p[1]=(uint8_t)(v>>16); p[2]=(uint8_t)(v>>8); p[3]=(uint8_t)v; }
static void dt_wr_be64(uint8_t *p, uint64_t v) { dt_wr_be32(p,(uint32_t)(v>>32)); dt_wr_be32(p+4,(uint32_t)v); }
static void dt_pat(uint8_t *buf, size_t len, uint8_t seed) { for (size_t i=0;i<len;++i) buf[i]=(uint8_t)(i*13+7+seed); }

static uint32_t dt_crc32c(const uint8_t *p, size_t len) {
    uint32_t crc=0xFFFFFFFFU;
    for (size_t i=0;i<len;++i) { crc ^= p[i]; for (int k=0;k<8;++k) crc = (crc>>1) ^ (0x82F63B78U & (0U - (crc & 1U))); }
    return ~crc;
}
static int test_disk_image_formats(void) {
    const char *paths[8] = {"/tmp/ocriscv_disktest.raw","/tmp/ocriscv_disktest.svhd","/tmp/ocriscv_disktest.gz",
                            "/tmp/ocriscv_disktest.qcow2","/tmp/ocriscv_disktest.vhd","/tmp/ocriscv_disktest.vdi",
                            "/tmp/ocriscv_disktest.vmdk","/tmp/ocriscv_disktest.vhdx"};
    for (int i=0;i<8;++i) remove(paths[i]);
    uint8_t blk[65536], rb[8192], pat[4096];
    /* RAW */
    {
        dt_pat(blk, 65536, 1);
        FILE *f=fopen(paths[0],"wb"); if(!f||fwrite(blk,1,65536,f)!=65536){ if(f)fclose(f); do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); } fclose(f);
        ocriscv_disk_image_info_t info; if(!ocriscv_disk_image_probe(paths[0],&info)||info.format!=OCRISCV_DISK_IMG_RAW||info.virtual_size_bytes!=65536) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_format_t fmt; ocriscv_block_backend_t *be=ocriscv_block_backend_open_image(paths[0],true,&fmt);
        if(!be||fmt!=OCRISCV_DISK_IMG_RAW) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,0,rb,64)||memcmp(rb,blk,64)!=0||!ocriscv_block_backend_read(be,60000,rb,5536)||memcmp(rb,blk+60000,5536)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
    }
    /* SVHD */
    {
        ocriscv_block_backend_t *w=ocriscv_block_backend_svhd_create(paths[1],65536,false); if(!w) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        dt_pat(blk,4096,0x22); if(!ocriscv_block_backend_write(w,0,blk,4096)||!ocriscv_block_backend_write(w,60000,blk,512)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(w);
        ocriscv_disk_image_info_t info; if(!ocriscv_disk_image_probe(paths[1],&info)||info.format!=OCRISCV_DISK_IMG_SVHD||info.virtual_size_bytes!=65536) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_format_t fmt; ocriscv_block_backend_t *be=ocriscv_block_backend_open_image(paths[1],true,&fmt);
        if(!be||fmt!=OCRISCV_DISK_IMG_SVHD) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,0,pat,4096)||memcmp(pat,blk,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,8192,rb,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        for (int i=0;i<4096;++i) if(rb[i]!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,60000,rb,512)||memcmp(rb,blk,512)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
    }
    /* GZIP: dynamic Huffman + stored block */
    {
        uint8_t gz[4096]; memset(gz,0,sizeof(gz));
        gz[0]=0x1f; gz[1]=0x8b; gz[2]=8; gz[9]=3;
        memcpy(gz+10,k_rawdyn,sizeof(k_rawdyn));
        size_t rawlen = sizeof(k_rawdyn);
        dt_wr_le32(gz+10+rawlen,0); dt_wr_le32(gz+14+rawlen,4096);
        FILE *f=fopen(paths[2],"wb"); if(!f||fwrite(gz,1,18+rawlen,f)!=18+rawlen){if(f)fclose(f);do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);} fclose(f);
        ocriscv_disk_image_info_t info; if(!ocriscv_disk_image_probe(paths[2],&info)||info.format!=OCRISCV_DISK_IMG_GZIP||info.virtual_size_bytes!=4096) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_format_t fmt; ocriscv_block_backend_t *be=ocriscv_block_backend_open_image(paths[2],true,&fmt);
        if(!be||fmt!=OCRISCV_DISK_IMG_GZIP) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,0,pat,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        for (int i=0;i<4096;++i) if(pat[i]!="ABCDEFGH"[i&7]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
        /* stored block gzip */
        dt_pat(pat,4096,0x55);
        uint8_t stored[4096+10+5+8]; size_t p=0; stored[p++]=0x1f;stored[p++]=0x8b;stored[p++]=8;stored[p++]=0;stored[p++]=0;stored[p++]=0;stored[p++]=0;stored[p++]=0;stored[p++]=0;stored[p++]=3;
        stored[p++]=0x01; dt_wr_le16(stored+p,4096); p+=2; dt_wr_le16(stored+p,0xEFFFU); p+=2;
        memcpy(stored+p,pat,4096); p+=4096; dt_wr_le32(stored+p,0); p+=4; dt_wr_le32(stored+p,4096); p+=4;
        f=fopen(paths[2],"wb"); if(!f||fwrite(stored,1,p,f)!=p){if(f)fclose(f);do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);} fclose(f);
        be=ocriscv_block_backend_open_image(paths[2],true,&fmt); if(!be) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,0,rb,4096)||memcmp(rb,pat,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
    }
    /* QCOW2 v3 with standard/zero/compressed clusters */
    {
        memset(blk,0,16384);
        dt_wr_be32(blk,0x514649FB); dt_wr_be32(blk+4,3); dt_wr_be32(blk+20,12); dt_wr_be64(blk+24,65536);
        dt_wr_be32(blk+36,1); dt_wr_be64(blk+40,4096);
        dt_wr_be64(blk+4096,8192);
        dt_wr_be64(blk+8192+0*8,12288); dt_wr_be64(blk+8192+1*8,1); dt_wr_be64(blk+8192+2*8,16384);
        uint64_t comp = (1ULL<<62) | 32768ULL;
        dt_wr_be64(blk+8192+3*8,comp);
        dt_pat(pat,4096,0); memcpy(blk+12288,pat,4096);
        dt_pat(pat,4096,0x33); memcpy(blk+16384,pat,4096);
        uint8_t filebuf[32768+512]; memset(filebuf,0,sizeof(filebuf));
        memcpy(filebuf,blk,20480); memcpy(filebuf+32768,k_rawfixed,sizeof(k_rawfixed));
        FILE *f=fopen(paths[3],"wb"); if(!f||fwrite(filebuf,1,sizeof(filebuf),f)!=sizeof(filebuf)){if(f)fclose(f);do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);} fclose(f);
        ocriscv_disk_image_info_t info; if(!ocriscv_disk_image_probe(paths[3],&info)||info.format!=OCRISCV_DISK_IMG_QCOW2||info.virtual_size_bytes!=65536) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_format_t fmt; ocriscv_block_backend_t *be=ocriscv_block_backend_open_image(paths[3],true,&fmt);
        if(!be||fmt!=OCRISCV_DISK_IMG_QCOW2||ocriscv_block_backend_size(be)!=65536) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,0,pat,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        uint8_t exp[4096]; dt_pat(exp,4096,0);
        if(memcmp(pat,exp,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,4096,rb,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); for(int i=0;i<4096;++i) if(rb[i]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,8192,pat,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); dt_pat(exp,4096,0x33); if(memcmp(pat,exp,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,12288,pat,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); dt_pat(exp,4096,0); if(memcmp(pat,exp,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,16384,rb,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); for(int i=0;i<4096;++i) if(rb[i]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
    }
    /* VHD fixed */
    {
        dt_pat(pat,4096,0x44);
        uint8_t foot[512]; memset(foot,0,sizeof(foot)); memcpy(foot,"conectix",8);
        dt_wr_be32(foot+60,2); dt_wr_be64(foot+48,65536); dt_wr_be64(foot+16,~0ULL);
        FILE *f=fopen(paths[4],"wb"); if(!f||fwrite(pat,1,4096,f)!=4096||fwrite(foot,1,512,f)!=512){if(f)fclose(f);do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);} fclose(f);
        ocriscv_disk_image_info_t info; if(!ocriscv_disk_image_probe(paths[4],&info)||info.format!=OCRISCV_DISK_IMG_VHD||info.virtual_size_bytes!=65536) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_format_t fmt; ocriscv_block_backend_t *be=ocriscv_block_backend_open_image(paths[4],true,&fmt);
        if(!be||fmt!=OCRISCV_DISK_IMG_VHD) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        uint8_t exp[4096]; if(!ocriscv_block_backend_read(be,0,exp,4096)||memcmp(exp,pat,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
        /* VHD dynamic: footer/header/BAT/blocks */
        uint8_t img[13824]; memset(img,0,sizeof(img));
        memcpy(img+512,"cxsparse",8); dt_wr_be64(img+512+8,0xFFFFFFFFFFFFFFFFULL); dt_wr_be64(img+512+16,1536);
        dt_wr_be32(img+512+24,0x10000); dt_wr_be32(img+512+28,16); dt_wr_be32(img+512+32,4096);
        dt_wr_be32(img+1536+0,8); dt_wr_be32(img+1536+4,17);
        img[4096]=0xFF; dt_pat(img+4096+512,4096,0);
        img[8704]=0x80; dt_pat(img+8704+512,4096,0x22);
        memcpy(img+13312,"conectix",8); dt_wr_be32(img+13312+60,3); dt_wr_be64(img+13312+48,65536); dt_wr_be64(img+13312+16,512);
        f=fopen(paths[4],"wb"); if(!f||fwrite(img,1,sizeof(img),f)!=sizeof(img)){if(f)fclose(f);do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);} fclose(f);
        be=ocriscv_block_backend_open_image(paths[4],true,&fmt); if(!be) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,0,pat,4096)||pat[0]!=7) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        dt_pat(exp,4096,0); if(memcmp(pat,exp,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,4096,pat,512)||memcmp(pat,exp+4096,0)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,4096,pat,512)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); dt_pat(exp,512,0x22); if(memcmp(pat,exp,512)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,4608,rb,512)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); for(int i=0;i<512;++i) if(rb[i]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,8192,rb,1024)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); for(int i=0;i<1024;++i) if(rb[i]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
    }
    /* VDI */
    {
        uint8_t img[0x3000]; memset(img,0,sizeof(img));
        dt_wr_le32(img+0x40,0xBEDA107FU); dt_wr_le32(img+0x44,0x00010001U); dt_wr_le32(img+0x48,0x200);
        dt_wr_le32(img+0x4C,1); dt_wr_le32(img+0x154,0x200); dt_wr_le32(img+0x158,0x1000);
        dt_wr_le64(img+0x170,65536); dt_wr_le32(img+0x178,4096); dt_wr_le32(img+0x17C,0); dt_wr_le32(img+0x180,16);
        dt_wr_le32(img+0x200+0*4,0); dt_wr_le32(img+0x200+1*4,0xFFFFFFFEU); dt_wr_le32(img+0x200+2*4,1);
        dt_pat(img+0x1000,4096,0x11); dt_pat(img+0x2000,4096,0x77);
        FILE *f=fopen(paths[5],"wb"); if(!f||fwrite(img,1,sizeof(img),f)!=sizeof(img)){if(f)fclose(f);do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);} fclose(f);
        ocriscv_disk_image_info_t info; if(!ocriscv_disk_image_probe(paths[5],&info)||info.format!=OCRISCV_DISK_IMG_VDI||info.virtual_size_bytes!=65536) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_format_t fmt; ocriscv_block_backend_t *be=ocriscv_block_backend_open_image(paths[5],true,&fmt);
        if(!be||fmt!=OCRISCV_DISK_IMG_VDI) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        uint8_t exp[4096]; if(!ocriscv_block_backend_read(be,0,pat,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); dt_pat(exp,4096,0x11); if(memcmp(pat,exp,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,4096,rb,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); for(int i=0;i<4096;++i) if(rb[i]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,8192,pat,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); dt_pat(exp,4096,0x77); if(memcmp(pat,exp,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
    }
    /* VMDK sparse with compressed grain */
    {
        uint8_t img[8192]; memset(img,0,sizeof(img));
        dt_wr_le32(img,0x564D444BU); dt_wr_le32(img+4,1); dt_wr_le32(img+8,0x10003U);
        dt_wr_le64(img+12,128); dt_wr_le64(img+20,8); dt_wr_le32(img+44,512); dt_wr_le64(img+56,1); dt_wr_le16(img+77,1);
        dt_wr_le32(img+512,2); dt_wr_le32(img+1024+0*4,6); dt_wr_le32(img+1024+2*4,14); dt_wr_le32(img+1024+3*4,1);
        uint8_t z[2+sizeof(k_rawfixed)+4]; z[0]=0x78; z[1]=0x01; memcpy(z+2,k_rawfixed,sizeof(k_rawfixed)); memset(z+2+sizeof(k_rawfixed),0,4);
        dt_wr_le32(img+6*512+8,(uint32_t)sizeof(z)); memcpy(img+6*512+12,z,sizeof(z));
        dt_wr_le32(img+14*512+8,(uint32_t)sizeof(z)); memcpy(img+14*512+12,z,sizeof(z));
        FILE *f=fopen(paths[6],"wb"); if(!f||fwrite(img,1,sizeof(img),f)!=sizeof(img)){if(f)fclose(f);do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);} fclose(f);
        ocriscv_disk_image_info_t info; if(!ocriscv_disk_image_probe(paths[6],&info)||info.format!=OCRISCV_DISK_IMG_VMDK||info.virtual_size_bytes!=65536) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_format_t fmt; ocriscv_block_backend_t *be=ocriscv_block_backend_open_image(paths[6],true,&fmt);
        if(!be||fmt!=OCRISCV_DISK_IMG_VMDK) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        uint8_t exp[4096];
        if(!ocriscv_block_backend_read(be,0,pat,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); dt_pat(exp,4096,0); if(memcmp(pat,exp,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,4096,rb,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); for(int i=0;i<4096;++i) if(rb[i]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,8192,pat,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); dt_pat(exp,4096,0); if(memcmp(pat,exp,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,12288,rb,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); for(int i=0;i<4096;++i) if(rb[i]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
        remove(paths[6]);
    }
    /* VHDX minimal */
    {
        uint8_t rt[4096]; memset(rt,0,sizeof(rt)); memcpy(rt,"regi",4); dt_wr_le32(rt+8,2);
        static const uint8_t gbat[16]={0x66,0x77,0xc2,0x2d,0x23,0xf6,0x00,0x42,0x9d,0x64,0x11,0x5e,0x9b,0xfd,0x4a,0x08};
        static const uint8_t gmeta[16]={0x06,0xa2,0x7c,0x8b,0x90,0x47,0x9a,0x4b,0xb8,0xfe,0x57,0x5f,0x05,0x0f,0x88,0x6e};
        static const uint8_t gfp[16]={0x37,0x67,0xa1,0xca,0x36,0xfa,0x43,0x4d,0xb3,0xb6,0x33,0xf0,0xaa,0x44,0xe7,0x6b};
        static const uint8_t gvs[16]={0x24,0x42,0xa5,0x2f,0x1b,0xcd,0x76,0x48,0xb2,0x11,0x5d,0xbe,0xd8,0x3b,0xf4,0xb8};
        static const uint8_t gls[16]={0x1d,0xbf,0x41,0x81,0x6f,0xa9,0x09,0x47,0xba,0x47,0xf2,0x33,0xa8,0xfa,0xab,0x5f};
        memcpy(rt+16,gbat,16); dt_wr_le64(rt+32,0x100000); dt_wr_le32(rt+40,0x10000); dt_wr_le32(rt+44,1);
        memcpy(rt+48,gmeta,16); dt_wr_le64(rt+64,0x120000); dt_wr_le32(rt+72,0x10000); dt_wr_le32(rt+76,1);
        uint8_t meta[4096]; memset(meta,0,sizeof(meta)); memcpy(meta,"metadata",8); dt_wr_le16(meta+10,3);
        memcpy(meta+32,gfp,16); dt_wr_le32(meta+48,64); dt_wr_le32(meta+52,8);
        memcpy(meta+64,gvs,16); dt_wr_le32(meta+80,72); dt_wr_le32(meta+84,8);
        memcpy(meta+96,gls,16); dt_wr_le32(meta+112,80); dt_wr_le32(meta+116,4);
        dt_wr_le32(meta+64+0,0); /* oops will overwrite item data below */
        memset(meta+64,0,64);
        /* metadata items live at offset 64+, so entries overlap? Java allows itemOffset >=64 within region; put data at 128 */
        dt_wr_le32(meta+48,128); dt_wr_le32(meta+80,136); dt_wr_le32(meta+112,144);
        dt_wr_le32(meta+128,1048576); dt_wr_le32(meta+132,0); dt_wr_le64(meta+136,1048576); dt_wr_le32(meta+144,512);
        /* rebuild entries because offsets above overwrote entry area? entries at 32..127, item data at 128 safe */
        memset(meta+32,0,96);
        memcpy(meta+32,gfp,16); dt_wr_le32(meta+48,128); dt_wr_le32(meta+52,8);
        memcpy(meta+64,gvs,16); dt_wr_le32(meta+80,136); dt_wr_le32(meta+84,8);
        memcpy(meta+96,gls,16); dt_wr_le32(meta+112,144); dt_wr_le32(meta+116,4);
        uint8_t bat[8]; dt_wr_le64(bat,0x200000ULL|6ULL);
        dt_pat(pat,4096,0x66);
        uint8_t hdr[4096]; memset(hdr,0,sizeof(hdr)); memcpy(hdr,"head",4); dt_wr_le64(hdr+8,1); dt_wr_le16(hdr+64,0); dt_wr_le16(hdr+66,1);
        uint32_t hcrc=dt_crc32c(hdr,sizeof(hdr)); dt_wr_le32(hdr+4,hcrc);
        uint8_t rtbig[65536]; memset(rtbig,0,sizeof(rtbig)); memcpy(rtbig,rt,4096);
        uint32_t rcrc=dt_crc32c(rtbig,sizeof(rtbig)); dt_wr_le32(rtbig+4,rcrc);
        FILE *f=fopen(paths[7],"w+b"); if(!f) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        bool ok = dt_write_at(f,0,"vhdxfile",8)&&dt_write_at(f,0x10000,hdr,sizeof(hdr))&&dt_write_at(f,0x30000,rtbig,sizeof(rtbig))&&dt_write_at(f,0x120000,meta,4096)&&dt_write_at(f,0x100000,bat,8)&&dt_write_at(f,0x200000,pat,4096);
        fclose(f); if(!ok) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_info_t info; if(!ocriscv_disk_image_probe(paths[7],&info)||info.format!=OCRISCV_DISK_IMG_VHDX||info.virtual_size_bytes!=1048576) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_disk_image_format_t fmt; ocriscv_block_backend_t *be=ocriscv_block_backend_open_image(paths[7],true,&fmt);
        if(!be||fmt!=OCRISCV_DISK_IMG_VHDX) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        uint8_t exp[4096]; if(!ocriscv_block_backend_read(be,0,exp,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); dt_pat(pat,4096,0x66); if(memcmp(exp,pat,4096)!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        if(!ocriscv_block_backend_read(be,4096,rb,4096)) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0); for(int i=0;i<4096;++i) if(rb[i]) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
        ocriscv_block_backend_destroy(be);
    }
    for (int i=0;i<8;++i) remove(paths[i]);
    if (strcmp(ocriscv_disk_image_format_name(OCRISCV_DISK_IMG_QCOW2),"qcow2")!=0) do { fprintf(stderr, "disk fail line %d\n", __LINE__); return 1; } while (0);
    return 0;
}


typedef struct nt_host {
    bool udp_called, tcp_called;
    uint32_t udp_src, udp_dst; uint16_t udp_sport, udp_dport;
    uint8_t udp_data[128]; size_t udp_len;
    uint8_t tcp_flags; uint32_t tcp_src, tcp_dst, tcp_seq, tcp_ack; uint16_t tcp_sport, tcp_dport;
    uint8_t tcp_data[64]; size_t tcp_len;
} nt_host_t;
static uint16_t nt_csum(const uint8_t *p, size_t len) {
    uint32_t sum=0; while (len>=2) { sum += ((uint32_t)p[0]<<8)|p[1]; p+=2; len-=2; }
    if (len) sum += (uint32_t)p[0]<<8;
    while (sum>>16) sum=(sum&0xFFFFU)+(sum>>16);
    return (uint16_t)~sum;
}
static uint16_t nt_l4csum(uint32_t src, uint32_t dst, uint8_t proto, const uint8_t *seg, size_t len) {
    uint8_t ph[12]; ph[0]=src>>24; ph[1]=src>>16; ph[2]=src>>8; ph[3]=src; ph[4]=dst>>24; ph[5]=dst>>16; ph[6]=dst>>8; ph[7]=dst;
    ph[8]=0; ph[9]=proto; ph[10]=len>>8; ph[11]=len;
    uint32_t sum=0; for(int i=0;i<12;i+=2) sum+=((uint32_t)ph[i]<<8)|ph[i+1];
    const uint8_t *p=seg; size_t n=len;
    while(n>=2){sum+=((uint32_t)p[0]<<8)|p[1];p+=2;n-=2;} if(n) sum+=(uint32_t)p[0]<<8;
    while(sum>>16) sum=(sum&0xFFFFU)+(sum>>16);
    return (uint16_t)~sum;
}
static size_t nt_ip_frame(uint8_t *f, const uint8_t dstmac[6], const uint8_t srcmac[6], uint32_t sip, uint32_t dip,
                          uint8_t proto, const uint8_t *payload, size_t plen) {
    memset(f,0,14+20); memcpy(f,dstmac,6); memcpy(f+6,srcmac,6); f[12]=8; f[13]=0;
    uint8_t *ip=f+14; ip[0]=0x45; ip[2]=(20+plen)>>8; ip[3]=(uint8_t)(20+plen); ip[4]=0; ip[5]=1; ip[6]=0x40; ip[8]=64; ip[9]=proto;
    ip[12]=sip>>24; ip[13]=sip>>16; ip[14]=sip>>8; ip[15]=sip; ip[16]=dip>>24; ip[17]=dip>>16; ip[18]=dip>>8; ip[19]=dip;
    uint16_t cs=nt_csum(ip,20); ip[10]=cs>>8; ip[11]=cs;
    memcpy(ip+20,payload,plen);
    return 14+20+plen;
}
static size_t nt_udp_frame(uint8_t *f, const uint8_t dstmac[6], const uint8_t srcmac[6], uint32_t sip, uint32_t dip,
                           uint16_t sport, uint16_t dport, const uint8_t *data, size_t dlen) {
    uint8_t seg[1600]; seg[0]=sport>>8; seg[1]=sport; seg[2]=dport>>8; seg[3]=dport; seg[4]=(8+dlen)>>8; seg[5]=(uint8_t)(8+dlen); seg[6]=0; seg[7]=0;
    memcpy(seg+8,data,dlen);
    uint16_t cs=nt_l4csum(sip,dip,17,seg,8+dlen); if(!cs) cs=0xFFFF; seg[6]=cs>>8; seg[7]=cs;
    return nt_ip_frame(f,dstmac,srcmac,sip,dip,17,seg,8+dlen);
}
static size_t nt_tcp_frame(uint8_t *f, const uint8_t dstmac[6], const uint8_t srcmac[6], uint32_t sip, uint32_t dip,
                           uint16_t sport, uint16_t dport, uint8_t flags, uint32_t seq, uint32_t ack, const uint8_t *data, size_t dlen) {
    uint8_t seg[1600]; memset(seg,0,20);
    seg[0]=sport>>8; seg[1]=sport; seg[2]=dport>>8; seg[3]=dport; seg[4]=seq>>24; seg[5]=seq>>16; seg[6]=seq>>8; seg[7]=seq;
    seg[8]=ack>>24; seg[9]=ack>>16; seg[10]=ack>>8; seg[11]=ack; seg[12]=0x50; seg[13]=flags; seg[14]=0xFF; seg[15]=0xFF;
    memcpy(seg+20,data,dlen);
    uint16_t cs=nt_l4csum(sip,dip,6,seg,20+dlen); seg[16]=cs>>8; seg[17]=cs;
    return nt_ip_frame(f,dstmac,srcmac,sip,dip,6,seg,20+dlen);
}
static bool nt_resolve_ipv4(void *u, const char *name, uint32_t *out) { (void)u; if(strcmp(name,"test.local")==0){ *out=0x01020304U; return true; } return false; }
static bool nt_udp_send(void *u, uint32_t sip, uint16_t sp, uint32_t dip, uint16_t dp, const uint8_t *data, size_t len) {
    nt_host_t *h=(nt_host_t*)u; h->udp_called=true; h->udp_src=sip; h->udp_dst=dip; h->udp_sport=sp; h->udp_dport=dp;
    h->udp_len=len<sizeof(h->udp_data)?len:sizeof(h->udp_data); memcpy(h->udp_data,data,h->udp_len); return true;
}
static bool nt_tcp_send(void *u, uint32_t sip, uint16_t sp, uint32_t dip, uint16_t dp, uint8_t flags, uint32_t seq, uint32_t ack,
                        uint16_t win, const uint8_t *data, size_t len) {
    (void)win; nt_host_t *h=(nt_host_t*)u; h->tcp_called=true; h->tcp_flags=flags; h->tcp_src=sip; h->tcp_dst=dip; h->tcp_sport=sp; h->tcp_dport=dp;
    h->tcp_seq=seq; h->tcp_ack=ack; h->tcp_len=len<sizeof(h->tcp_data)?len:sizeof(h->tcp_data); memcpy(h->tcp_data,data,h->tcp_len); return true;
}
static int test_net_stack(void) {
    static const uint8_t gmac[6]={0x52,0x54,0x00,0x12,0x34,0x56}, gwmac[6]={0x52,0x54,0x00,0x12,0x35,0x02};
    const uint32_t gip=0x0A00020FU, gwip=0x0A000202U, mask=0xFFFFFF00U;
    nt_host_t h; memset(&h,0,sizeof(h));
    ocriscv_net_host_t nh={.user=&h,.resolve_ipv4=nt_resolve_ipv4,.udp_send=nt_udp_send,.tcp_send=nt_tcp_send};
    ocriscv_net_stack_t *s=ocriscv_net_stack_create(&nh,gmac); if(!s) return 1;
    ocriscv_net_stack_config(s,gip,gwip,mask,gwip);
    ocriscv_net_stack_set_macs(s,gmac,gwmac);
    uint8_t frame[2048], out[2048];
    /* ARP request for gateway */
    memset(frame,0,42); memset(frame,0xFF,6); memcpy(frame+6,gmac,6); frame[12]=8; frame[13]=6;
    uint8_t *a=frame+14; a[1]=1; a[2]=8; a[3]=0; a[4]=6; a[5]=4; a[7]=1; memcpy(a+8,gmac,6); a[14]=gip>>24; a[15]=gip>>16; a[16]=gip>>8; a[17]=gip;
    a[24]=gwip>>24; a[25]=gwip>>16; a[26]=gwip>>8; a[27]=gwip;
    uint8_t arpf[42]; memcpy(arpf, frame, 42);
    if(ocriscv_net_stack_handle_frame(s,frame,42)==0) return 1;
    size_t n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n!=42||memcmp(out,gmac,6)!=0||memcmp(out+6,gwmac,6)!=0||out[12]!=8||out[13]!=6||out[21]!=2||memcmp(out+22,gwmac,6)!=0||
       out[28]!=10||out[31]!=2||memcmp(out+32,gmac,6)!=0||out[38]!=10||out[41]!=15) { fprintf(stderr,"net arp n=%zu\n",n); return 1; }
    /* ICMP echo */
    uint8_t icmp[8+16]; memset(icmp,0,sizeof(icmp)); icmp[0]=8; icmp[4]=0x12; icmp[5]=0x34; icmp[6]=0; icmp[7]=1;
    for(int i=0;i<16;++i) icmp[8+i]=(uint8_t)(i+1); uint16_t ic=nt_csum(icmp,24); icmp[2]=ic>>8; icmp[3]=ic;
    size_t fl=nt_ip_frame(frame,gwmac,gmac,gip,gwip,1,icmp,sizeof(icmp));
    if(ocriscv_net_stack_handle_frame(s,frame,fl)==0) return 1;
    n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n!=14+20+24||out[14+9]!=1||out[14+20]!=0||memcmp(out+14+28,icmp+8,16)!=0) { fprintf(stderr,"net icmp n=%zu\n",n); return 1; }
    /* DHCP DISCOVER + REQUEST */
    uint8_t dh[300]; memset(dh,0,sizeof(dh)); dh[0]=1; dh[1]=1; dh[2]=6; dh[4]=0x12; dh[5]=0x34; dh[6]=0x56; dh[7]=0x78;
    dh[10]=0x80; memcpy(dh+28,gmac,6); dh[236]=0x63; dh[237]=0x82; dh[238]=0x53; dh[239]=0x63; dh[240]=53; dh[241]=1; dh[242]=1; dh[243]=255;
    fl=nt_udp_frame(frame,(const uint8_t*)"\xff\xff\xff\xff\xff\xff",gmac,0,0xFFFFFFFFU,68,67,dh,sizeof(dh));
    if(ocriscv_net_stack_handle_frame(s,frame,fl)==0) return 1;
    n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n!=14+20+8+300||out[14+9]!=17||out[14+20]!=0||out[14+20+1]!=67||out[14+20+3]!=68||out[14+20+8]!=2||
       out[14+20+8+16]!=10||out[14+20+8+19]!=15||out[14+20+8+240+2]!=2) { fprintf(stderr,"net dhcp n=%zu op=%u\n",n,out[42]); return 1; }
    dh[242]=3; dh[10]=0; /* REQUEST broadcast */
    fl=nt_udp_frame(frame,(const uint8_t*)"\xff\xff\xff\xff\xff\xff",gmac,0,0xFFFFFFFFU,68,67,dh,sizeof(dh));
    ocriscv_net_stack_handle_frame(s,frame,fl);
    n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n==0||out[14+20+8+240+2]!=5) { fprintf(stderr,"net dhcp ack\n"); return 1; }
    /* DNS proxy query -> A 1.2.3.4 */
    uint8_t dns[32]; memset(dns,0,sizeof(dns)); dns[0]=0xAB; dns[1]=0xCD; dns[2]=1; dns[5]=1;
    const char qname[]="\x04test\x05local"; memcpy(dns+12,qname,sizeof(qname)-1); size_t qp=12+sizeof(qname)-1; dns[qp]=0; dns[qp+1]=0; dns[qp+2]=1; dns[qp+3]=0; dns[qp+4]=1;
    fl=nt_udp_frame(frame,gwmac,gmac,gip,gwip,5353,53,dns,28);
    ocriscv_net_stack_handle_frame(s,frame,fl);
    n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n<14+20+8+12+16||out[14+20+1]!=53||out[14+20+2]!=0x14||out[14+20+3]!=0xE9||out[14+20+8+2]!=0x81||out[14+20+8+6]!=0||out[14+20+8+7]!=1||
       out[n-4]!=1||out[n-3]!=2||out[n-2]!=3||out[n-1]!=4) { fprintf(stderr,"net dns n=%zu\n",n); return 1; }
    /* UDP host forwarding + reply injection */
    fl=nt_udp_frame(frame,gwmac,gmac,gip,0x08080808U,4444,9999,(const uint8_t*)"ping",4);
    ocriscv_net_stack_handle_frame(s,frame,fl);
    if(!h.udp_called||h.udp_dst!=0x08080808U||h.udp_dport!=9999||h.udp_len!=4||memcmp(h.udp_data,"ping",4)!=0) { fprintf(stderr,"net udp hook\n"); return 1; }
    if(!ocriscv_net_stack_send_udp(s,0x08080808U,9999,gip,4444,(const uint8_t*)"pong",4)) return 1;
    n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n!=14+20+8+4||out[14+20]!=0x27||out[14+20+1]!=0x0F||out[14+20+2]!=0x11||out[14+20+3]!=0x5C||memcmp(out+n-4,"pong",4)!=0) { fprintf(stderr,"net udp inject\n"); return 1; }
    /* TCP hook + segment injection */
    fl=nt_tcp_frame(frame,gwmac,gmac,gip,gwip,5555,80,0x02,1000,0,NULL,0);
    ocriscv_net_stack_handle_frame(s,frame,fl);
    if(!h.tcp_called||h.tcp_flags!=0x02||h.tcp_dport!=80||h.tcp_sport!=5555) { fprintf(stderr,"net tcp hook\n"); return 1; }
    if(!ocriscv_net_stack_send_tcp(s,0x01020304U,80,gip,5555,0x12,77,1001,65535,NULL,0)) return 1;
    n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n!=14+20+20||out[14+9]!=6||out[14+20+1]!=80||out[14+20+2]!=0x15||out[14+20+3]!=0xB3||out[14+20+13]!=0x12) { fprintf(stderr,"net tcp inject\n"); return 1; }
    if(nt_l4csum(0x01020304U,gip,6,out+14+20,20)!=0) { fprintf(stderr,"net tcp csum\n"); return 1; }
    ocriscv_net_stack_stats_t st; ocriscv_net_stack_get_stats(s,&st);
    if(st.arp_tx!=1||st.icmp_tx!=1||st.dhcp_tx!=2||st.dns_tx!=1||st.tcp_rx!=1) { fprintf(stderr,"net stats %llu %llu %llu\n",(unsigned long long)st.arp_tx,(unsigned long long)st.dhcp_tx,(unsigned long long)st.dns_tx); return 1; }
    /* backend callbacks */
    ocriscv_net_backend_t *be=ocriscv_net_stack_backend(s);
    if(!be||!be->on_guest_tx(be->user,arpf,42)||!be->has_rx(be->user)) { fprintf(stderr,"net backend tx\n"); return 1; }
    if(be->poll_rx(be->user,out,sizeof(out))==0) { fprintf(stderr,"net backend rx\n"); return 1; }
    ocriscv_net_stack_destroy(s);
    return 0;
}

static void uf_w16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void uf_w32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void uf_w64(uint8_t *p, uint64_t v) { uf_w32(p,(uint32_t)v); uf_w32(p+4,(uint32_t)(v>>32)); }
static uint64_t uf_r64(const uint8_t *p) {
    uint64_t v=0; for (int i=7;i>=0;--i) v=(v<<8)|p[i]; return v;
}
static void uf_fat12_set(uint8_t *img, uint32_t fat_sector, uint32_t bps, uint32_t cl, uint16_t val) {
    uint64_t off=(uint64_t)fat_sector*bps + cl + cl/2;
    if (cl & 1U) { img[off]=(uint8_t)((img[off]&0x0F)|((val&0x0F)<<4)); img[off+1]=(uint8_t)((val>>4)&0xFF); }
    else { img[off]=(uint8_t)(val&0xFF); img[off+1]=(uint8_t)((img[off+1]&0xF0)|((val>>8)&0x0F)); }
}
static void uf_short_entry(uint8_t *e, const char *name83, uint8_t attr, uint16_t cluster, uint32_t size) {
    memset(e,0,32); memcpy(e,name83,11); e[11]=attr;
    e[20]=(uint8_t)(cluster>>16); e[26]=(uint8_t)cluster; e[27]=(uint8_t)(cluster>>8);
    e[28]=(uint8_t)size; e[29]=(uint8_t)(size>>8); e[30]=(uint8_t)(size>>16); e[31]=(uint8_t)(size>>24);
}
static void uf_lfn_entry(uint8_t *e, uint8_t ord, const uint16_t chars[13]) {
    memset(e,0,32); e[0]=ord; e[11]=0x0F;
    static const uint8_t offs[13]={1,3,5,7,9,14,16,18,20,22,24,28,30};
    for (int i=0;i<13;++i) { uf_w16(e+offs[i], chars[i]); }
}
static size_t uf_build_fat12(uint8_t *img, size_t size, bool with_efi) {
    memset(img,0,size);
    const uint32_t bps=512, spc=1, reserved=1, nfats=1, root_entries=224, spf=1;
    uint32_t total=(uint32_t)(size/bps);
    uf_w16(img+11,(uint16_t)bps); img[13]=(uint8_t)spc; uf_w16(img+14,(uint16_t)reserved); img[16]=(uint8_t)nfats;
    uf_w16(img+17,(uint16_t)root_entries); uf_w16(img+19,(uint16_t)total); img[21]=0xF8; uf_w16(img+22,(uint16_t)spf);
    uint32_t root_sectors=(root_entries*32+bps-1)/bps;
    uint32_t fat_sector=reserved;
    size_t root_off=(size_t)(reserved+nfats*spf)*bps;
    size_t data_off=(size_t)(reserved+nfats*spf+root_sectors)*bps;
    uf_fat12_set(img,fat_sector,bps,0,0xFF8); uf_fat12_set(img,fat_sector,bps,1,0xFFF);
    uint8_t *root=img+root_off;
    uint16_t lo[13]={'M','y',' ','L','o','n','g',' ','F','i','l','e','.'};
    uint16_t hi[13]={'t','x','t',0,0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF};
    uf_lfn_entry(root+0*32,0x42,hi);
    uf_lfn_entry(root+1*32,0x01,lo);
    uf_short_entry(root+2*32,"MYLONG~1TXT",0x20,2,12);
    const char txt[]="Hello World\n"; memcpy(img+(size_t)(data_off+(2-2)*512),txt,12);
    uf_fat12_set(img,fat_sector,bps,2,0xFFF);
    uf_short_entry(root+3*32,"BIG     BIN",0x20,3,700);
    uf_fat12_set(img,fat_sector,bps,3,4); uf_fat12_set(img,fat_sector,bps,4,0xFFF);
    uint8_t big[700]; for (int i=0;i<700;++i) big[i]=(uint8_t)(i*7+3);
    memcpy(img+(size_t)(data_off+(3-2)*512),big,512); memcpy(img+(size_t)(data_off+(4-2)*512),big+512,188);
    if (with_efi) {
        uf_short_entry(root+4*32,"EFI        ",0x10,5,0);
        uf_fat12_set(img,fat_sector,bps,5,0xFFF);
        uint8_t *d5=img+(size_t)(data_off+(5-2)*512);
        uf_short_entry(d5,"BOOT       ",0x10,6,0);
        uf_fat12_set(img,fat_sector,bps,6,0xFFF);
        uint8_t *d6=img+(size_t)(data_off+(6-2)*512);
        uf_short_entry(d6,"BOOTRISCEFI",0x20,7,0x220);
        uf_fat12_set(img,fat_sector,bps,7,8); uf_fat12_set(img,fat_sector,bps,8,0xFFF);
    }
    return data_off;
}

#if !defined(_WIN32)
static int test_net_stack_host_network(void) {
    static const uint8_t gmac[6]={0x52,0x54,0x00,0x12,0x34,0x56}, gwmac[6]={0x52,0x54,0x00,0x12,0x35,0x02};
    const uint32_t gip=0x0A00020FU, gwip=0x0A000202U;
    ocriscv_net_stack_t *s=ocriscv_net_stack_create(NULL,gmac); if(!s) return 1;
    ocriscv_net_stack_config(s,gip,gwip,0xFFFFFF00U,gwip);
    ocriscv_net_stack_set_macs(s,gmac,gwmac);
    if(!ocriscv_net_stack_attach_host_network(s)) { fprintf(stderr,"netposix attach\n"); return 1; }
    ocriscv_net_backend_t *be=ocriscv_net_stack_backend(s);
    /* UDP host socket echo */
    int fd=socket(AF_INET,SOCK_DGRAM,0); if(fd<0) return 1;
    struct sockaddr_in sa; memset(&sa,0,sizeof(sa)); sa.sin_family=AF_INET; sa.sin_addr.s_addr=htonl(INADDR_LOOPBACK); sa.sin_port=0;
    if(bind(fd,(struct sockaddr*)&sa,sizeof(sa))!=0) { close(fd); return 1; }
    socklen_t sl=sizeof(sa); if(getsockname(fd,(struct sockaddr*)&sa,&sl)!=0) { close(fd); return 1; }
    uint16_t port=ntohs(sa.sin_port);
    uint8_t frame[2048], out[2048];
    size_t fl=nt_udp_frame(frame,gwmac,gmac,gip,0x7F000001U,4444,port,(const uint8_t*)"ping",4);
    if(ocriscv_net_stack_handle_frame(s,frame,fl)==0) { close(fd); return 1; }
    uint8_t rb[64]; struct sockaddr_in peer; socklen_t pl=sizeof(peer);
    ssize_t rn=recvfrom(fd,rb,sizeof(rb),0,(struct sockaddr*)&peer,&pl);
    if(rn!=4||memcmp(rb,"ping",4)!=0) { fprintf(stderr,"netposix udp recv %zd\n",rn); close(fd); return 1; }
    if(sendto(fd,(const uint8_t*)"pong",4,0,(struct sockaddr*)&peer,pl)!=4) { close(fd); return 1; }
    for(int i=0;i<20;i++) { if(be->poll) be->poll(be->user); if(ocriscv_net_stack_has_frame(s)) break; }
    size_t n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n!=14+20+8+4||out[14+12]!=127||out[14+15]!=1||out[14+20]!=(uint8_t)(port>>8)||out[14+20+1]!=(uint8_t)port||out[14+20+3]!=0x5C||memcmp(out+n-4,"pong",4)!=0) {
        fprintf(stderr,"netposix udp reply n=%zu\n",n); close(fd); return 1;
    }
    close(fd);
    /* DNS resolver via getaddrinfo(localhost) */
    uint8_t dns[64]; memset(dns,0,sizeof(dns)); dns[0]=0x12; dns[1]=0x34; dns[2]=1; dns[5]=1;
    const char qn[]="\x09localhost"; memcpy(dns+12,qn,sizeof(qn)-1);
    size_t qp=12+sizeof(qn)-1; dns[qp]=0; dns[qp+1]=0; dns[qp+2]=1; dns[qp+3]=0; dns[qp+4]=1;
    fl=nt_udp_frame(frame,gwmac,gmac,gip,gwip,5353,53,dns,qp+5);
    ocriscv_net_stack_handle_frame(s,frame,fl);
    n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n<14+20+8+12+16||out[n-4]!=127||out[n-3]!=0||out[n-2]!=0||out[n-1]!=1) { fprintf(stderr,"netposix dns n=%zu\n",n); return 1; }
    /* TCP host proxy loopback handshake + data */
    int lfd=socket(AF_INET,SOCK_STREAM,0); if(lfd<0) return 1;
    int one=1; setsockopt(lfd,SOL_SOCKET,SO_REUSEADDR,&one,sizeof(one));
    struct sockaddr_in la; memset(&la,0,sizeof(la)); la.sin_family=AF_INET; la.sin_addr.s_addr=htonl(INADDR_LOOPBACK); la.sin_port=0;
    if(bind(lfd,(struct sockaddr*)&la,sizeof(la))!=0||listen(lfd,1)!=0) { close(lfd); return 1; }
    socklen_t ll=sizeof(la); if(getsockname(lfd,(struct sockaddr*)&la,&ll)!=0) { close(lfd); return 1; }
    uint16_t tport=ntohs(la.sin_port);
    fl=nt_tcp_frame(frame,gwmac,gmac,gip,0x7F000001U,5555,tport,0x02,1000,0,NULL,0);
    ocriscv_net_stack_handle_frame(s,frame,fl);
    for(int i=0;i<50&&!ocriscv_net_stack_has_frame(s);++i) if(be->poll) be->poll(be->user);
    n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
    if(n!=14+20+20||(out[14+20+13]&0x12)!=0x12) { fprintf(stderr,"netposix tcp synack n=%zu\n",n); close(lfd); return 1; }
    uint32_t hseq=(uint32_t)out[14+20+4]<<24|(uint32_t)out[14+20+5]<<16|(uint32_t)out[14+20+6]<<8|out[14+20+7];
    int cfd=accept(lfd,NULL,NULL); if(cfd<0) { close(lfd); return 1; }
    /* guest ACK + data */
    fl=nt_tcp_frame(frame,gwmac,gmac,gip,0x7F000001U,5555,tport,0x10,1001,hseq+1,NULL,0);
    ocriscv_net_stack_handle_frame(s,frame,fl);
    fl=nt_tcp_frame(frame,gwmac,gmac,gip,0x7F000001U,5555,tport,0x18,1001,hseq+1,(const uint8_t*)"hello",5);
    ocriscv_net_stack_handle_frame(s,frame,fl);
    char sbuf[32]; ssize_t got=recv(cfd,sbuf,sizeof(sbuf),0);
    if(got!=5||memcmp(sbuf,"hello",5)!=0) { fprintf(stderr,"netposix tcp srv recv %zd\n",got); close(cfd); close(lfd); return 1; }
    while(ocriscv_net_stack_pop_frame(s,out,sizeof(out))>0) {}
    if(send(cfd,"world",5,0)!=5) { close(cfd); close(lfd); return 1; }
    bool got_world=false;
    for(int i=0;i<100&&!got_world;++i) {
        if(be->poll) be->poll(be->user);
        while(ocriscv_net_stack_has_frame(s)) {
            n=ocriscv_net_stack_pop_frame(s,out,sizeof(out));
            if(n==14+20+20+5&&(out[14+20+13]&0x18)==0x18&&memcmp(out+54,"world",5)==0) { got_world=true; break; }
        }
    }
    if(!got_world) { fprintf(stderr,"netposix tcp reply missing\n"); close(cfd); close(lfd); return 1; }
    close(cfd); close(lfd);
    ocriscv_net_stack_destroy(s);
    return 0;
}
#endif

static int test_uefi_helpers(void) {
    const uint64_t base=0x80000000ULL;
    uint8_t pe[0x1200]; memset(pe,0,sizeof(pe));
    pe[0]='M'; pe[1]='Z'; uf_w32(pe+0x3C,0x80); pe[0x80]='P'; pe[0x81]='E';
    uf_w16(pe+0x84,0x5064); uf_w16(pe+0x86,1); uf_w16(pe+0x80+20,0xF0);
    uint8_t *opt=pe+0x98; uf_w16(opt,0x020B); uf_w32(opt+16,0x1000); uf_w64(opt+24,0x80000000ULL);
    uf_w32(opt+32,0x1000); uf_w32(opt+56,0x2000); uf_w32(opt+60,0x200); uf_w16(opt+68,10);
    uf_w32(opt+108,16); uf_w32(opt+112+5*8,0x1800); uf_w32(opt+112+5*8+4,12);
    uint8_t *sec=pe+0x80+24+0xF0; uf_w32(sec+8,0x1000); uf_w32(sec+12,0x1000); uf_w32(sec+16,0x1000); uf_w32(sec+20,0x200);
    uf_w64(pe+0x300,0x80001234ULL);
    uf_w32(pe+0xA00,0x1000); uf_w32(pe+0xA04,12); uf_w16(pe+0xA08,(10U<<12)|0x100U); uf_w16(pe+0xA0A,0);
    ocriscv_pe32plus_info_t pi;
    if (!ocriscv_pe32plus_is_riscv64(pe,sizeof(pe)) || !ocriscv_pe32plus_inspect(pe,sizeof(pe),&pi)) { fprintf(stderr,"pe inspect\n"); return 1; }
    if (pi.entry_rva!=0x1000 || pi.image_base!=0x80000000ULL || pi.section_count!=1 || pi.reloc_rva!=0x1800) return 1;
    ocriscv_machine_t *m=ocriscv_create(base,1ULL<<20,1); if (!m) return 1;
    ocriscv_pe_load_result_t lr;
    if (!ocriscv_pe32plus_load(m,pe,sizeof(pe),base+0x10000,&lr)) { fprintf(stderr,"pe load\n"); return 1; }
    uint8_t r8[8]; ocriscv_ram_read(m,base+0x10000+0x1100,r8,8);
    if (uf_r64(r8)!=0x80011234ULL) { fprintf(stderr,"pe reloc %llx\n",(unsigned long long)uf_r64(r8)); return 1; }
    if (lr.entry_pc!=base+0x11000 || lr.subsystem!=10) return 1;
    ocriscv_destroy(m);
    static uint8_t fat[64*1024];
    uf_build_fat12(fat,sizeof(fat),false);
    ocriscv_block_backend_t *be=ocriscv_block_backend_memory_create(fat,sizeof(fat),true,false); if (!be) return 1;
    ocriscv_fat_fs_t *fs=ocriscv_fat_open_backend(be);
    if (!fs || ocriscv_fat_type(fs)!=12) { fprintf(stderr,"fat open\n"); return 1; }
    ocriscv_fat_entry_t ents[8]; int n=ocriscv_fat_list(fs,"/",ents,8);
    if (n!=2) { fprintf(stderr,"fat list n=%d\n",n); return 1; }
    bool flong=false, fbig=false;
    for (int i=0;i<n;++i) {
        if (strcmp(ents[i].name,"My Long File.txt")==0 && !ents[i].directory && ents[i].size==12) flong=true;
        if (strcmp(ents[i].name,"BIG.BIN")==0 && ents[i].size==700) fbig=true;
    }
    if (!flong || !fbig) { fprintf(stderr,"fat names '%s' '%s'\n",ents[0].name,ents[1].name); return 1; }
    size_t fl=0; uint8_t *fb=ocriscv_fat_read_file(fs,"/my long file.txt",4096,&fl);
    if (!fb || fl!=12 || memcmp(fb,"Hello World\n",12)!=0) { free(fb); return 1; } free(fb);
    fb=ocriscv_fat_read_file(fs,"BIG.BIN",4096,&fl);
    if (!fb || fl!=700) { free(fb); return 1; }
    for (int i=0;i<700;++i) if (fb[i]!=(uint8_t)(i*7+3)) { free(fb); return 1; }
    free(fb); ocriscv_fat_close(fs);
    const size_t esp_off=64*512, esp_len=64*1024;
    static uint8_t gpt[64*512+64*1024]; memset(gpt,0,sizeof(gpt));
    memcpy(gpt+512,"EFI PART",8); uf_w64(gpt+512+72,2); uf_w32(gpt+512+80,128); uf_w32(gpt+512+84,128);
    uint8_t *ge=gpt+2*512;
    static const uint8_t esp_guid[16]={0x28,0x73,0x2A,0xC1,0x1F,0xF8,0xD2,0x11,0xBA,0x4B,0,0xA0,0xC9,0x3E,0xC9,0x3B};
    memcpy(ge,esp_guid,16); ge[16]=1; ge[17]=2; uf_w64(ge+32,64); uf_w64(ge+40,64+esp_len/512-1);
    ocriscv_block_backend_t *gb=ocriscv_block_backend_memory_create(gpt,sizeof(gpt),true,false); if (!gb) return 1;
    ocriscv_firmware_scan_t sc;
    if (!ocriscv_firmware_scan_backend(gb,&sc) || !sc.has_gpt || sc.gpt_esp<0 || sc.partitions[sc.gpt_esp].byte_offset!=esp_off) { fprintf(stderr,"gpt scan\n"); return 1; }
    uint8_t tiny[0x220]; memset(tiny,0,sizeof(tiny)); memcpy(tiny,pe,0x200);
    tiny[0x200]=0x13; tiny[0x201]=0x05;
    uf_w32(tiny+0x98+56,0x2000); uf_w32(tiny+0x98+60,0x200);
    uf_w32(tiny+0x98+112+5*8,0); uf_w32(tiny+0x98+112+5*8+4,0);
    uint8_t *tsec=tiny+0x80+24+0xF0; uf_w32(tsec+8,0x20); uf_w32(tsec+12,0x1000); uf_w32(tsec+16,0x20); uf_w32(tsec+20,0x200);
    uint8_t *espimg=gpt+esp_off; size_t d_off=uf_build_fat12(espimg,esp_len,true);
    memcpy(espimg+(d_off+(7-2)*512),tiny,sizeof(tiny));
    ocriscv_machine_t *m2=ocriscv_create(base,1ULL<<20,1); if (!m2) return 1;
    ocriscv_uefi_boot_result_t br;
    if (!ocriscv_uefi_load_from_disk(m2,gb,base+0x20000,"EFI/BOOT/BOOTRISC.EFI",&br)) { fprintf(stderr,"uefi load\n"); return 1; }
    if (!br.loaded || br.entry_pc!=base+0x21000 || br.partition_scheme!=OCRISCV_PART_GPT) { fprintf(stderr,"uefi pc=%llx\n",(unsigned long long)br.entry_pc); return 1; }
    uint8_t c4[4]; ocriscv_ram_read(m2,base+0x21000,c4,4);
    if (c4[0]!=0x13 || c4[1]!=0x05) return 1;
    ocriscv_destroy(m2); ocriscv_block_backend_destroy(gb);
    static uint8_t iso[32*2048]; memset(iso,0,sizeof(iso));
    iso[16*2048]=1; memcpy(iso+16*2048+1,"CD001",5);
    iso[17*2048]=0; memcpy(iso+17*2048+1,"CD001",5); iso[17*2048+6]=1; memcpy(iso+17*2048+7,"EL TORITO SPECIFICATION",23);
    uf_w32(iso+17*2048+71,20);
    uint8_t *cat=iso+20*2048; cat[0]=1; cat[1]=0xEF; cat[30]=0x55; cat[31]=0xAA;
    cat[32]=0x88; cat[32+6]=8; uf_w32(cat+32+8,24);
    ocriscv_block_backend_t *ib=ocriscv_block_backend_memory_create(iso,sizeof(iso),true,false); if (!ib) return 1;
    ocriscv_firmware_scan_t isc;
    if (!ocriscv_firmware_scan_backend(ib,&isc) || !isc.has_iso9660 || isc.eltorito_esp<0 ||
        isc.partitions[isc.eltorito_esp].byte_offset!=24*2048 || isc.partitions[isc.eltorito_esp].byte_length!=4096) {
        fprintf(stderr,"eltorito scan\n"); return 1;
    }
    ocriscv_block_backend_destroy(ib); ocriscv_block_backend_destroy(be);
    return 0;
}

typedef struct tm_reply_cap { uint8_t buf[128]; size_t len; } tm_reply_cap_t;
static void tm_test_reply(void *u, const uint8_t *d, size_t n) {
    tm_reply_cap_t *c=(tm_reply_cap_t*)u; size_t cp=n; if(cp>sizeof(c->buf)-c->len) cp=sizeof(c->buf)-c->len; memcpy(c->buf+c->len,d,cp); c->len+=cp;
}
static int test_terminal(void) {
    ocriscv_terminal_t *t=ocriscv_terminal_create(20,5); if(!t) return 1;
    tm_reply_cap_t rep; memset(&rep,0,sizeof(rep));
    ocriscv_terminal_set_reply_callback(t,tm_test_reply,&rep);
    const char *s1="He\x1b[1;31mllo\x1b[0m\nAB\tC";
    ocriscv_terminal_feed(t,(const uint8_t*)s1,strlen(s1));
    ocriscv_term_cell_t c;
    if(!ocriscv_terminal_cell(t,0,0,&c)||c.codepoint!='H'||c.fg!=0xFFFFFF||!ocriscv_terminal_cell(t,2,0,&c)||c.codepoint!='l'||
       c.fg!=0xFF5555||(c.attrs&1)==0) { fprintf(stderr,"term sgr\n"); return 1; }
    if(!ocriscv_terminal_cell(t,5,1,&c)||c.codepoint!='A'||ocriscv_terminal_cursor_x(t)!=9||ocriscv_terminal_cursor_y(t)!=1) { fprintf(stderr,"term pos %d,%d\n",ocriscv_terminal_cursor_x(t),ocriscv_terminal_cursor_y(t)); return 1; }
    const char *s2="\x1b[2;3HXY\x1b[0K";
    ocriscv_terminal_feed(t,(const uint8_t*)s2,strlen(s2));
    { ocriscv_term_cell_t a,b,d; ocriscv_terminal_cell(t,2,1,&a); ocriscv_terminal_cell(t,3,1,&b); ocriscv_terminal_cell(t,0,1,&d);
      if(a.codepoint!='X'||b.codepoint!='Y'||d.codepoint!=' ') { fprintf(stderr,"term csi %x %x %x cur=%d,%d\n",a.codepoint,b.codepoint,d.codepoint,ocriscv_terminal_cursor_x(t),ocriscv_terminal_cursor_y(t)); return 1; } }
    const uint8_t utf[]={0x1B,'[','2',';','2','H',0xE2,0x82,0xAC,0x1B,'[','3','8',';','2',';','1',';','2',';','3','m','Z'};
    ocriscv_terminal_feed(t,utf,sizeof(utf));
    if(!ocriscv_terminal_cell(t,1,1,&c)||c.codepoint!=0x20AC||!ocriscv_terminal_cell(t,2,1,&c)||c.codepoint!='Z'||c.fg!=0x010203) { fprintf(stderr,"term utf %x %x\n",c.codepoint,c.fg); return 1; }
    const char *s3="\x1b]0;MyTitle\x07\x1b[6n";
    ocriscv_terminal_feed(t,(const uint8_t*)s3,strlen(s3));
    if(strcmp(ocriscv_terminal_title(t),"MyTitle")!=0) { fprintf(stderr,"term title '%s'\n",ocriscv_terminal_title(t)); return 1; }
    if(rep.len!=6||memcmp(rep.buf,"\x1b[2;4R",6)!=0) { fprintf(stderr,"term dsr %.*s\n",(int)rep.len,rep.buf); return 1; }
    const char *s4="\x1b[1;3r\x1b[3;1Hline\x1b[1;1Htop\n\n\n";
    ocriscv_terminal_feed(t,(const uint8_t*)s4,strlen(s4));
    ocriscv_terminal_feed(t,(const uint8_t*)"\x1b[?1049h\x1b[HALT",strlen("\x1b[?1049h\x1b[HALT"));
    if(!ocriscv_terminal_is_alt_screen(t)||!ocriscv_terminal_cell(t,0,0,&c)||c.codepoint!='A') { fprintf(stderr,"term alt\n"); return 1; }
    ocriscv_terminal_feed(t,(const uint8_t*)"\x1b[?1049l",strlen("\x1b[?1049l"));
    if(ocriscv_terminal_is_alt_screen(t)) return 1;
    uint8_t k[16];
    int kn=ocriscv_terminal_encode_key(t,0,1,0,k,sizeof(k));
    if(kn!=3||k[0]!=0x1B||k[1]!='['||k[2]!='A') { fprintf(stderr,"term key norm %d %x%x%x\n",kn,k[0],k[1],k[2]); return 1; }
    ocriscv_terminal_feed(t,(const uint8_t*)"\x1b[?1h",5);
    kn=ocriscv_terminal_encode_key(t,0,1,0,k,sizeof(k));
    if(kn!=3||k[0]!=0x1B||k[1]!='O'||k[2]!='A') { fprintf(stderr,"term key app\n"); return 1; }
    kn=ocriscv_terminal_encode_key(t,0,1,1,k,sizeof(k));
    if(kn!=6||k[0]!=0x1B||k[1]!='['||memcmp(k+2,"1;2A",4)!=0) { fprintf(stderr,"term key mods %d %.6s\n",kn,k); return 1; }
    kn=ocriscv_terminal_encode_key(t,'c',0,2,k,sizeof(k)); if(kn!=1||k[0]!=3) return 1;
    kn=ocriscv_terminal_encode_key(t,0,5,1,k,sizeof(k));
    if(kn!=6||memcmp(k,"\x1b[1;2H",6)!=0) { fprintf(stderr,"term key home mods %d\n",kn); return 1; }
    ocriscv_terminal_feed(t,(const uint8_t*)"\x1b[?1000h\x1b[?1006h",strlen("\x1b[?1000h\x1b[?1006h"));
    kn=ocriscv_terminal_encode_mouse(t,0,4,2,true,false,0,k,sizeof(k));
    if(kn<=0||memcmp(k,"\x1b[<0;5;3M",kn)!=0) { fprintf(stderr,"term mouse %d\n",kn); return 1; }
    ocriscv_terminal_destroy(t);
    return 0;
}

static int test_zlib_and_nvram(void) {
    /* zlib helper roundtrip */
    static uint8_t zin[100000], zout[100000];
    for (size_t i=0;i<sizeof(zin);++i) zin[i]=(uint8_t)(i*11+5);
    size_t zclen=0; uint8_t *zc=ocriscv_zlib_compress_stored(zin,sizeof(zin),&zclen);
    if(!zc||zclen<sizeof(zin)) { free(zc); return 1; }
    size_t zdlen=0; uint8_t *zd=ocriscv_zlib_decompress(zc,zclen,&zdlen,sizeof(zout));
    if(!zd||zdlen!=sizeof(zin)||memcmp(zd,zin,sizeof(zin))!=0) { free(zc); free(zd); return 1; }
    free(zc); free(zd);
    /* fixed-Huffman LZ77 deflate roundtrip and size check */
    static uint8_t rpt[200000];
    for (size_t i=0;i<sizeof(rpt);++i) rpt[i]=(uint8_t)(i%7U);
    size_t rclen=0; uint8_t *rc=ocriscv_zlib_compress(rpt,sizeof(rpt),&rclen);
    if(!rc||rclen>4096) { free(rc); return 1; }
    size_t rdlen=0; uint8_t *rd=ocriscv_zlib_decompress(rc,rclen,&rdlen,sizeof(rpt));
    if(!rd||rdlen!=sizeof(rpt)||memcmp(rd,rpt,sizeof(rpt))!=0) { free(rc); free(rd); return 1; }
    free(rc); free(rd);
    /* incompressible fallback to stored also roundtrips */
    uint8_t noise[4096]; uint32_t lcg=0x12345678U;
    for (size_t i=0;i<sizeof(noise);++i) { lcg=lcg*1664525U+1013904223U; noise[i]=(uint8_t)(lcg>>24); }
    size_t nclen=0; uint8_t *nc=ocriscv_zlib_compress(noise,sizeof(noise),&nclen);
    if(!nc) return 1;
    size_t ndlen=0; uint8_t *nd=ocriscv_zlib_decompress(nc,nclen,&ndlen,sizeof(noise));
    if(!nd||ndlen!=sizeof(noise)||memcmp(nd,noise,sizeof(noise))!=0) { free(nc); free(nd); return 1; }
    free(nc); free(nd);
    /* UEFI NVRAM sparse encode/decode */
    const uint64_t base=0x80000000ULL;
    ocriscv_machine_t *m=ocriscv_create(base,1ULL<<20,1); if(!m) return 1;
    ocriscv_pflash_t *pf=ocriscv_pflash_create(m,0,0x20000000ULL,256U*1024U,false,0xFF);
    if(!pf) { ocriscv_destroy(m); return 1; }
    uint8_t page[4096]; for(int i=0;i<4096;++i) page[i]=(uint8_t)(i*3+1);
    memcpy(page+0x28,"_FVH",4);
    if(!ocriscv_pflash_load_page(pf,0,page)||!ocriscv_pflash_fill(pf,4096,4096,0x00)) { ocriscv_pflash_destroy(pf); ocriscv_destroy(m); return 1; }
    uint8_t page3[4096]; for(int i=0;i<4096;++i) page3[i]=(uint8_t)(255-i*5);
    if(!ocriscv_pflash_load_page(pf,3,page3)) { ocriscv_pflash_destroy(pf); ocriscv_destroy(m); return 1; }
    size_t nlen=0; uint8_t *nbuf=ocriscv_uefi_nvram_encode(pf,&nlen);
    ocriscv_pflash_destroy(pf);
    if(!nbuf||nlen<64) { free(nbuf); ocriscv_destroy(m); return 1; }
    /* decode into target initialized with different fill */
    pf=ocriscv_pflash_create(m,0,0x20000000ULL,256U*1024U,false,0xAA);
    if(!pf||!ocriscv_uefi_nvram_decode(nbuf,nlen,pf,true)) { free(nbuf); if(pf) ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram decode\n"); return 1; }
    uint8_t got[4096];
    if(!ocriscv_pflash_get_page(pf,0,got,NULL,NULL)||memcmp(got,page,4096)!=0) { free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram page0\n"); return 1; }
    if(!ocriscv_pflash_get_page(pf,1,got,NULL,NULL)||memcmp(got,page+0,0)!=0) { }
    for(int i=0;i<4096;++i) if(got[i]!=0) { free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram page1\n"); return 1; }
    if(!ocriscv_pflash_get_page(pf,2,got,NULL,NULL)) return 1;
    for(int i=0;i<4096;++i) if(got[i]!=0xFF) { free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram page2 %x\n",got[i]); return 1; }
    if(!ocriscv_pflash_get_page(pf,3,got,NULL,NULL)||memcmp(got,page3,4096)!=0) { free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram page3\n"); return 1; }
    /* sparse API encode/decode roundtrip (independent client path) */
    uint8_t sp_tags[16]; memset(sp_tags,0,16);
    for (int i=0;i<16;++i) sp_tags[i]=0x55; /* tag1 (all 0xFF) for pages 4..63 */
    sp_tags[0]=146; /* page0=literal, page1=zero, page2=FF, page3=literal */
    uint8_t sp_lits[8192]; memcpy(sp_lits,page,4096); memcpy(sp_lits+4096,page3,4096);
    size_t sp_len=0; uint8_t *sp=ocriscv_uefi_nvram_encode_sparse(256U*1024U,4096U,sp_tags,16,sp_lits,sizeof(sp_lits),&sp_len);
    if(!sp||sp_len>=1024) { free(sp); free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram sparse encode %zu\n",sp_len); return 1; }
    size_t sp_olen=0; uint8_t *sp_dec=ocriscv_uefi_nvram_decode_sparse(sp,sp_len,256U*1024U,4096U,true,&sp_olen);
    if(!sp_dec||sp_olen!=16+8192||memcmp(sp_dec,sp_tags,16)!=0||memcmp(sp_dec+16,sp_lits,8192)!=0) {
        free(sp_dec); free(sp); free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram sparse decode\n"); return 1;
    }
    free(sp_dec); free(sp);
    /* corruption checks */
    uint8_t *bad=(uint8_t*)malloc(nlen); if(!bad) return 1;
    memcpy(bad,nbuf,nlen); bad[30]^=0x01;
    if(ocriscv_uefi_nvram_decode(bad,nlen,pf,false)) { free(bad); free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram crc not rejected\n"); return 1; }
    memcpy(bad,nbuf,nlen); bad[nlen-1]^=0x01;
    if(ocriscv_uefi_nvram_decode(bad,nlen,pf,false)) { free(bad); free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram trailer not rejected\n"); return 1; }
    const char *spath="/tmp/ocriscv_nvram_test.bin";
    if(!ocriscv_uefi_nvram_save_file(spath,pf)) { free(bad); free(nbuf); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); return 1; }
    free(bad); free(nbuf); ocriscv_pflash_destroy(pf);
    pf=ocriscv_pflash_create(m,0,0x20000000ULL,256U*1024U,false,0xFF);
    if(!pf||!ocriscv_uefi_nvram_load_file(spath,pf,true)) { if(pf) ocriscv_pflash_destroy(pf); ocriscv_destroy(m); remove(spath); return 1; }
    if(!ocriscv_pflash_get_page(pf,3,got,NULL,NULL)||memcmp(got,page3,4096)!=0) { ocriscv_pflash_destroy(pf); ocriscv_destroy(m); remove(spath); return 1; }
    remove(spath); ocriscv_pflash_destroy(pf);
    /* missing _FVH rejected when requested */
    pf=ocriscv_pflash_create(m,0,0x20000000ULL,256U*1024U,false,0xFF);
    memset(page,0x5A,4096); ocriscv_pflash_load_page(pf,0,page);
    size_t nlen2=0; uint8_t *nbuf2=ocriscv_uefi_nvram_encode(pf,&nlen2); ocriscv_pflash_destroy(pf);
    pf=ocriscv_pflash_create(m,0,0x20000000ULL,256U*1024U,false,0xFF);
    if(!nbuf2||ocriscv_uefi_nvram_decode(nbuf2,nlen2,pf,true)) { free(nbuf2); ocriscv_pflash_destroy(pf); ocriscv_destroy(m); fprintf(stderr,"nvram fvh not rejected\n"); return 1; }
    free(nbuf2); ocriscv_pflash_destroy(pf); ocriscv_destroy(m);
    return 0;
}

static int test_optical_archive(void) {
    ocriscv_optical_archive_t *a=ocriscv_optical_archive_create(); if(!a) return 1;
    if(!ocriscv_optical_archive_burn_file(a,"/boot/vmlinuz",(const uint8_t*)"KERNEL",6,100)||
       !ocriscv_optical_archive_burn_file(a,"hello.txt",(const uint8_t*)"abc",3,101)||
       !ocriscv_optical_archive_mkdir(a,"dir/sub",102)||
       !ocriscv_optical_archive_append_file(a,"dir/sub/data.bin",(const uint8_t*)"one",3,103)||
       !ocriscv_optical_archive_append_file(a,"dir/sub/data.bin",(const uint8_t*)"two",3,104)) { fprintf(stderr,"opt burn\n"); return 1; }
    if(ocriscv_optical_archive_exists(a,"../escape")||ocriscv_optical_archive_exists(a,"boot/../../x")) return 1;
    if(ocriscv_optical_archive_file_count(a)!=3||!ocriscv_optical_archive_is_dir(a,"dir/sub")||ocriscv_optical_archive_used_bytes(a)!=15) { fprintf(stderr,"opt counts %d %llu\n",ocriscv_optical_archive_file_count(a),(unsigned long long)ocriscv_optical_archive_used_bytes(a)); return 1; }
    ocriscv_optical_archive_entry_t ents[8];
    int n=ocriscv_optical_archive_list(a,"/",ents,8); if(n!=3) { fprintf(stderr,"opt root n=%d\n",n); return 1; }
    bool fd=false, ff=false;
    for(int i=0;i<n;++i){ if(ents[i].is_dir&&strcmp(ents[i].name,"boot")==0) fd=true; if(!ents[i].is_dir&&strcmp(ents[i].name,"hello.txt")==0&&ents[i].size==3) ff=true; }
    if(!fd||!ff) return 1;
    size_t rl=0; uint8_t *rd=ocriscv_optical_archive_read_file(a,"/dir/sub/data.bin",&rl);
    if(!rd||rl!=6||memcmp(rd,"onetwo",6)!=0) { free(rd); return 1; } free(rd);
    size_t el=0; uint8_t *enc=ocriscv_optical_archive_encode(a,&el); if(!enc||el<10) return 1;
    if(enc[0]!=0x78||enc[1]!=0x01) return 1;
    size_t rawl=0; uint8_t *raw=ocriscv_zlib_decompress(enc,el,&rawl,65536);
    if(!raw||rawl<12||raw[0]!=0x4F||raw[1]!=0x43||raw[2]!=0x44||raw[3]!=0x41||raw[4]!=0||raw[5]!=1) { free(raw); free(enc); return 1; }
    free(raw);
    ocriscv_optical_archive_t *b=ocriscv_optical_archive_create(); if(!b) return 1;
    if(!ocriscv_optical_archive_decode(b,enc,el)) { fprintf(stderr,"opt decode\n"); return 1; }
    if(ocriscv_optical_archive_file_count(b)!=3) return 1;
    rd=ocriscv_optical_archive_read_file(b,"boot/vmlinuz",&rl); if(!rd||rl!=6||memcmp(rd,"KERNEL",6)!=0) { free(rd); return 1; } free(rd);
    if(!ocriscv_optical_archive_delete(b,"dir")||ocriscv_optical_archive_exists(b,"dir/sub/data.bin")) return 1;
    const char *p="/tmp/ocriscv_opt_archive.bin";
    if(!ocriscv_optical_archive_save_file(a,p)) return 1;
    ocriscv_optical_archive_erase(b);
    if(!ocriscv_optical_archive_load_file(b,p)) return 1;
    rd=ocriscv_optical_archive_read_file(b,"hello.txt",&rl); if(!rd||rl!=3||memcmp(rd,"abc",3)!=0) { free(rd); return 1; } free(rd);
    remove(p);
    if(ocriscv_optical_archive_decode(b,enc,el-1)) { /* truncated may or may not fail */ }
    free(enc); ocriscv_optical_archive_destroy(b); ocriscv_optical_archive_destroy(a);
    return 0;
}

static int test_screen_stream_codec(void) {
    const int W=96, H=96;
    static uint32_t cur[96*96], ref[96*96], dst[96*96];
    for (int y=0;y<H;++y) for (int x=0;x<W;++x) {
        if (x<32 && y<32) cur[y*W+x]=0xFF102030u;
        else cur[y*W+x]=0xFF000000u | (uint32_t)((x*3)&0xFF)<<16 | (uint32_t)((y*5)&0xFF)<<8 | (uint32_t)((x+y)&0xFF);
    }
    ocriscv_screen_stream_info_t info; size_t plen=0;
    uint8_t *payload=ocriscv_screen_stream_encode(cur,NULL,W,H,true,false,&plen,&info);
    if(!payload||plen<6||!info.keyframe||info.op_count<2) { free(payload); return 1; }
    if(payload[0]!=0x78||payload[1]!=0x01) return 1;
    if(!ocriscv_screen_stream_validate(payload,plen,W,H)) return 1;
    memset(dst,0,sizeof(dst));
    if(!ocriscv_screen_stream_decode(payload,plen,W,H,dst,&info)||memcmp(dst,cur,sizeof(cur))!=0) { fprintf(stderr,"ss decode key\n"); return 1; }
    if(info.dirty_min_y!=0||info.dirty_max_y!=H-1||info.solid_tiles<1||info.raw_tiles<1) { fprintf(stderr,"ss info %d %d %d %d\n",info.dirty_min_y,info.dirty_max_y,info.solid_tiles,info.raw_tiles); return 1; }
    int chunks=ocriscv_screen_stream_chunk_count(plen);
    if(chunks<1) return 1; uint8_t cbuf[24576];
    for(int i=0;i<chunks;++i) { int n=ocriscv_screen_stream_slice_chunk(payload,plen,i,cbuf,sizeof(cbuf)); if(n<=0) return 1; }
    memcpy(ref,cur,sizeof(cur)); memcpy(dst,cur,sizeof(cur));
    cur[40*W+40]=0xFFABCDEFu;
    uint8_t *p2=ocriscv_screen_stream_encode(cur,ref,W,H,false,false,&plen,&info);
    if(!p2||info.keyframe||info.op_count!=1) { fprintf(stderr,"ss pframe %d\n",info.op_count); free(p2); return 1; }
    if(!ocriscv_screen_stream_decode(p2,plen,W,H,dst,&info)||memcmp(dst,cur,sizeof(cur))!=0) { fprintf(stderr,"ss decode p\n"); free(p2); return 1; }
    free(p2); free(payload);
    /* Manual all-ops stream on a 3x3 tile grid. */
    uint8_t raw[16384]; size_t rp=0; memset(raw,0,sizeof(raw));
    raw[0]=0x53; raw[1]=0x03; raw[2]=1; raw[3]=0; raw[4]=7; rp=5;
    /* OP_SOLID tile(0,0) = 12 34 56 */
    raw[rp++]=0x02; raw[rp++]=0; raw[rp++]=0; raw[rp++]=0x12; raw[rp++]=0x34; raw[rp++]=0x56;
    /* OP_COPY 8x4 from (0,0) to (64,32) -> tile(2,1) */
    raw[rp++]=0x01; raw[rp++]=0; raw[rp++]=0; raw[rp++]=0; raw[rp++]=0; raw[rp++]=0; raw[rp++]=8; raw[rp++]=0; raw[rp++]=4;
    raw[rp++]=0; raw[rp++]=64; raw[rp++]=0; raw[rp++]=32;
    /* OP_PALETTE tile(1,0) 2 colors */
    raw[rp++]=0x03; raw[rp++]=1; raw[rp++]=0; raw[rp++]=1; raw[rp++]=255; raw[rp++]=0; raw[rp++]=0; raw[rp++]=0; raw[rp++]=0; raw[rp++]=255;
    for(int i=0;i<512;++i) raw[rp++]=0x01;
    /* OP_PALETTE tile(2,0) 17 colors */
    raw[rp++]=0x03; raw[rp++]=2; raw[rp++]=0; raw[rp++]=16;
    for(int i=0;i<16;++i) { raw[rp++]=(uint8_t)i; raw[rp++]=(uint8_t)(i+1); raw[rp++]=(uint8_t)(i+2); }
    raw[rp++]=7; raw[rp++]=8; raw[rp++]=9;
    for(int i=0;i<1024;++i) raw[rp++]=16;
    /* OP_XOR tile(0,1) over zero with 1,2,3 */
    raw[rp++]=0x04; raw[rp++]=0; raw[rp++]=1;
    for(int i=0;i<1024;++i) { raw[rp++]=1; raw[rp++]=2; raw[rp++]=3; }
    /* OP_RAW tile(1,1) with 10,20,30 */
    raw[rp++]=0x05; raw[rp++]=1; raw[rp++]=1;
    for(int i=0;i<1024;++i) { raw[rp++]=0x10; raw[rp++]=0x20; raw[rp++]=0x30; }
    /* OP_RGB565 tile(2,2) pure red */
    raw[rp++]=0x06; raw[rp++]=2; raw[rp++]=2;
    for(int i=0;i<1024;++i) { raw[rp++]=0x00; raw[rp++]=0xF8; }
    size_t clen=0; uint8_t *comp=ocriscv_zlib_compress_stored(raw,rp,&clen);
    memset(dst,0,sizeof(dst));
    ocriscv_screen_stream_info_t mi;
    if(!comp||!ocriscv_screen_stream_decode(comp,clen,W,H,dst,&mi)) { fprintf(stderr,"ss manual decode\n"); free(comp); return 1; }
    if(!mi.keyframe||mi.op_count!=7||mi.copy_rects!=1||mi.solid_tiles!=1||mi.pal4_tiles!=1||mi.pal8_tiles!=1||mi.xor_tiles!=1||mi.raw_tiles!=1||mi.rgb565_tiles!=1) { fprintf(stderr,"ss manual info %d %d %d %d %d %d %d\n",mi.op_count,mi.copy_rects,mi.solid_tiles,mi.pal4_tiles,mi.pal8_tiles,mi.xor_tiles,mi.raw_tiles); free(comp); return 1; }
    if(dst[0]!=0xFF123456u||dst[32*W+64]!=0xFF123456u) { fprintf(stderr,"ss solid/copy %x %x\n",dst[0],dst[32*W+64]); free(comp); return 1; }
    if(dst[0*W+32]!=0xFFFF0000u||dst[0*W+33]!=0xFF0000FFu) { fprintf(stderr,"ss pal4 %x %x\n",dst[32],dst[33]); free(comp); return 1; }
    if(dst[0*W+64]!=0xFF070809u) { fprintf(stderr,"ss pal8 %x\n",dst[64]); free(comp); return 1; }
    if(dst[32*W+0]!=0xFF010203u||dst[40*W+10]!=0xFF010203u) { fprintf(stderr,"ss xor %x\n",dst[32*W]); free(comp); return 1; }
    if(dst[32*W+32]!=0xFF102030u) { fprintf(stderr,"ss raw %x\n",dst[32*W+32]); free(comp); return 1; }
    if(dst[64*W+64]!=0xFFFF0000u||dst[95*W+95]!=0xFFFF0000u) { fprintf(stderr,"ss rgb565 %x\n",dst[64*W+64]); free(comp); return 1; }
    if(mi.dirty_min_y!=0||mi.dirty_max_y!=H-1) { fprintf(stderr,"ss dirty %d %d\n",mi.dirty_min_y,mi.dirty_max_y); free(comp); return 1; }
    uint32_t keep=dst[32*W+32];
    raw[5]=0xFE;
    size_t blen=0; uint8_t *bad=ocriscv_zlib_compress_stored(raw,rp,&blen);
    if(!bad||ocriscv_screen_stream_decode(bad,blen,W,H,dst,NULL)) { free(bad); free(comp); return 1; }
    if(dst[32*W+32]!=keep) { free(bad); free(comp); return 1; }
    free(bad); free(comp);
    return 0;
}

static void gp_wr32(uint8_t *p,uint32_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24);}
static void gp_wr64(uint8_t *p,uint64_t v){gp_wr32(p,(uint32_t)v);gp_wr32(p+4,(uint32_t)(v>>32));}
static uint32_t gp_rd32(const uint8_t *p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static uint64_t gp_rd64(const uint8_t *p){return (uint64_t)gp_rd32(p)|((uint64_t)gp_rd32(p+4)<<32);}
static uint32_t gp_hcrc(uint8_t *h){uint8_t tmp[512];memcpy(tmp,h,92);memset(tmp+16,0,4);return ocriscv_crc32(tmp,92);}
static void gp_make_hdr(uint8_t *h,uint64_t my,uint64_t alt,uint64_t entry_lba,uint32_t ecrc){
    memset(h,0,512);memcpy(h,"EFI PART",8);gp_wr32(h+8,0x00010000U);gp_wr32(h+12,92);gp_wr64(h+24,my);gp_wr64(h+32,alt);
    gp_wr64(h+40,34);gp_wr64(h+48,2046);gp_wr64(h+56,0x123456789abcdef0ULL);gp_wr64(h+72,entry_lba);gp_wr32(h+80,128);gp_wr32(h+84,128);
    gp_wr32(h+88,ecrc);gp_wr32(h+16,gp_hcrc(h));
}
static uint8_t *gp_build_disk(bool keep_primary,bool write_old_backup,size_t *out_size) {
    size_t size=2ULL<<20; uint8_t *disk=(uint8_t*)calloc(1,size); if(!disk) return NULL;
    uint8_t tbl[128*128]; memset(tbl,0,sizeof(tbl));
    for(int i=0;i<16;++i) tbl[i]=0x11;
    for(int i=0;i<16;++i) tbl[16+i]=0x22;
    gp_wr64(tbl+32,100); gp_wr64(tbl+40,200);
    uint32_t ecrc=ocriscv_crc32(tbl,sizeof(tbl));
    /* MBR */
    uint8_t *e=disk+446; e[2]=2; e[4]=0xEE; e[5]=e[6]=e[7]=0xFF; gp_wr32(e+8,1); gp_wr32(e+12,2047); disk[510]=0x55; disk[511]=0xAA;
    memcpy(disk+2*512,tbl,sizeof(tbl));
    if(keep_primary) gp_make_hdr(disk+512,1,2047,2,ecrc);
    if(write_old_backup) {
        memcpy(disk+2015*512,tbl,sizeof(tbl));
        gp_make_hdr(disk+2047*512,2047,1,2015,ecrc);
    }
    *out_size=size; return disk;
}
static int test_gpt_repair(void) {
    size_t sz=0; uint8_t *disk=gp_build_disk(true,true,&sz); if(!disk) return 1;
    ocriscv_block_backend_t *be=ocriscv_block_backend_memory_create(disk,sz,false,false); if(!be) return 1;
    ocriscv_gpt_repair_result_t rr;
    if(!ocriscv_gpt_repair_after_download(be,1ULL<<20,&rr)||!rr.repaired||rr.recovered_primary_from_backup||
       !rr.updated_tables||!rr.updated_protective_mbr||rr.old_alternate_lba!=2047||rr.new_alternate_lba!=4095||rr.new_last_usable_lba!=4062) {
        fprintf(stderr,"gpt repair flags %d %d %d %d %llu %llu\n",rr.repaired,rr.recovered_primary_from_backup,rr.updated_tables,rr.updated_protective_mbr,(unsigned long long)rr.new_alternate_lba,(unsigned long long)rr.new_last_usable_lba); return 1;
    }
    uint8_t *p=disk+512, *b=disk+4095*512;
    if(gp_rd64(p+24)!=1||gp_rd64(p+32)!=4095||gp_rd64(p+48)!=4062||gp_rd32(p+16)!=gp_hcrc(p)) { fprintf(stderr,"gpt primary hdr\n"); return 1; }
    if(gp_rd64(b+24)!=4095||gp_rd64(b+32)!=1||gp_rd64(b+48)!=4062||gp_rd64(b+72)!=4063||gp_rd32(b+16)!=gp_hcrc(b)) { fprintf(stderr,"gpt backup hdr\n"); return 1; }
    if(memcmp(disk+2*512,disk+4063*512,128*128)!=0) { fprintf(stderr,"gpt entries copy\n"); return 1; }
    if(gp_rd32(disk+446+12)!=4095) { fprintf(stderr,"gpt mbr size %u\n",gp_rd32(disk+446+12)); return 1; }
    ocriscv_block_backend_destroy(be); free(disk);
    /* Recovery from backup when primary header is missing. */
    disk=gp_build_disk(false,true,&sz); if(!disk) return 1;
    be=ocriscv_block_backend_memory_create(disk,sz,false,false); if(!be) return 1;
    if(!ocriscv_gpt_repair_after_download(be,1ULL<<20,&rr)||!rr.repaired||!rr.recovered_primary_from_backup||!rr.updated_tables) {
        fprintf(stderr,"gpt recover flags %d %d\n",rr.repaired,rr.recovered_primary_from_backup); return 1;
    }
    p=disk+512; if(memcmp(p,"EFI PART",8)!=0||gp_rd64(p+32)!=4095||gp_rd32(p+16)!=gp_hcrc(p)) { fprintf(stderr,"gpt recovered primary\n"); return 1; }
    ocriscv_block_backend_destroy(be); free(disk);
    return 0;
}

static int test_control_smp(void) {
    ocriscv_machine_t *m = ocriscv_create(0x80000000ULL, 1ULL << 20, 2U);
    if (!m) return 1;
    /* addi x1,x1,1 ; jal x0,-4 (spin increment loop) */
    uint8_t prog[8] = { 0x93,0x80,0x10,0x00, 0x6F,0xF0,0xDF,0xFF };
    if (!ocriscv_ram_write(m, 0x80000000ULL, prog, sizeof(prog))) { ocriscv_destroy(m); return 1; }
    ocriscv_control_options_t opts;
    memset(&opts, 0, sizeof(opts));
    opts.enable_uart = false; opts.enable_plic = false;
    opts.uart_base = 0; opts.plic_base = 0;
    opts.max_steps = 100000; opts.chunk_steps = 2048;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &opts);
    if (!ctl) { ocriscv_destroy(m); return 1; }
    ocriscv_control_reset(ctl, 0x80000000ULL);
    ocriscv_set_hart_state(m, 0U, 2);
    ocriscv_set_hart_state(m, 1U, 2);
    ocriscv_control_result_t res;
    int rc = ocriscv_control_run(ctl, &res);
    uint64_t x1_0 = ocriscv_get_reg(m, 0U, 1U), x1_1 = ocriscv_get_reg(m, 1U, 1U);
    ocriscv_control_destroy(ctl); ocriscv_destroy(m);
    if (rc != 0 || !res.max_steps_reached) { fprintf(stderr, "smp rc=%d max=%d\n", rc, res.max_steps_reached); return 1; }
    if (x1_0 == 0 || x1_1 == 0) { fprintf(stderr, "smp hart regs %llu %llu\n", (unsigned long long)x1_0, (unsigned long long)x1_1); return 1; }
    return 0;
}

static uint32_t smp_i(int rd, int rs1, int imm, int f3, int op) {
    return (((uint32_t)imm & 0xFFFU) << 20) | ((uint32_t)rs1 << 15) | ((uint32_t)f3 << 12) | ((uint32_t)rd << 7) | (uint32_t)op;
}
static uint32_t smp_u(int rd, uint32_t imm20, int op) { return (imm20 << 12) | ((uint32_t)rd << 7) | (uint32_t)op; }
static uint32_t smp_jal(int rd, int32_t off) {
    uint32_t u = (uint32_t)off;
    return (((u >> 20) & 1U) << 31) | (((u >> 1) & 0x3FFU) << 21) | (((u >> 11) & 1U) << 20) |
           (((u >> 12) & 0xFFU) << 12) | ((uint32_t)rd << 7) | 0x6FU;
}
static int test_sbi_hsm_start(void) {
    ocriscv_machine_t *m = ocriscv_create(0x80000000ULL, 1ULL << 20, 2U);
    if (!m) return 1;
    uint32_t prog[16]; int n = 0;
    prog[n++] = smp_u(17, 0x485U, 0x37);             /* lui x17,0x485 -> 0x485000 */
    prog[n++] = smp_i(17, 17, 0x34D, 0, 0x13);       /* addi x17,x17,0x34d -> EID HSM */
    prog[n++] = smp_i(16, 0, 0, 0, 0x13);            /* a6 = 0 fid */
    prog[n++] = smp_i(10, 0, 1, 0, 0x13);            /* a0 = hart 1 */
    prog[n++] = smp_u(11, 1, 0x17);                  /* auipc x11,1 -> pc + 0x1000 = base + 0x1010 */
    prog[n++] = smp_i(12, 0, 0x55, 0, 0x13);         /* a2 = opaque 0x55 */
    prog[n++] = 0x00000073U;                         /* ecall */
    prog[n++] = smp_i(1, 1, 1, 0, 0x13);             /* x1++ spin */
    prog[n++] = smp_jal(0, -4);
    if (!ocriscv_ram_write(m, 0x80000000ULL, prog, (size_t)n * 4U)) { ocriscv_destroy(m); return 1; }
    uint32_t target[2] = { smp_i(2, 2, 1, 0, 0x13), smp_jal(0, -4) };
    if (!ocriscv_ram_write(m, 0x80001010ULL, target, sizeof(target))) { ocriscv_destroy(m); return 1; }
    ocriscv_control_options_t opts; memset(&opts, 0, sizeof(opts));
    opts.enable_uart = false; opts.enable_plic = false; opts.uart_base = 0; opts.plic_base = 0;
    opts.max_steps = 200000; opts.chunk_steps = 2048;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &opts);
    if (!ctl) { ocriscv_destroy(m); return 1; }
    ocriscv_control_reset(ctl, 0x80000000ULL);
    ocriscv_boot_supervisor(m, 0U, 0x80000000ULL, 0ULL);
    ocriscv_control_result_t res;
    int rc = ocriscv_control_run(ctl, &res);
    uint64_t h1_a0 = ocriscv_get_reg(m, 1U, 10U), h1_a1 = ocriscv_get_reg(m, 1U, 11U);
    uint64_t h1_x2 = ocriscv_get_reg(m, 1U, 2U), h0_a0 = ocriscv_get_reg(m, 0U, 10U);
    int st1 = ocriscv_get_hart_state(m, 1U);
    ocriscv_control_destroy(ctl); ocriscv_destroy(m);
    if (rc != 0 || !res.max_steps_reached || st1 != 2) { fprintf(stderr, "hsm rc=%d max=%d st1=%d\n", rc, res.max_steps_reached, st1); return 1; }
    if (h0_a0 != 0 || h1_a0 != 1 || h1_a1 != 0x55 || h1_x2 == 0) { fprintf(stderr, "hsm a0=%llu h1: a0=%llu a1=%llx x2=%llu\n", (unsigned long long)h0_a0, (unsigned long long)h1_a0, (unsigned long long)h1_a1, (unsigned long long)h1_x2); return 1; }
    return 0;
}

static uint32_t smp_bne(int rs1, int rs2, int off) {
    uint32_t u = (uint32_t)off;
    return (((u >> 12) & 1U) << 31) | (((u >> 5) & 0x3FU) << 25) |
           ((uint32_t)rs2 << 20) | ((uint32_t)rs1 << 15) | (1U << 12) |
           (((u >> 1) & 0xFU) << 8) | (((u >> 11) & 1U) << 7) | 0x63U;
}
static uint32_t smp_amoadd_w(int rd, int rs2, int rs1) {
    return 0x06000000U | ((uint32_t)rs2 << 20) | ((uint32_t)rs1 << 15) |
           (2U << 12) | ((uint32_t)rd << 7) | 0x2FU;
}

static int test_control_mt_atomic(void) {
    const uint64_t base = 0x80000000ULL;
    const uint32_t nh = 4U;
    const int loop_n = 1000;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, nh);
    if (!m) return 1;
    uint32_t prog[] = {
        (0U << 12) | (5U << 7) | 0x17U,                       /* auipc x5, 0 -> pc */
        smp_i(5, 5, 0x400, 0, 0x13),                         /* x5 = base + 0x400 */
        smp_i(7, 0, 1, 0, 0x13),                              /* x7 = 1 */
        smp_i(8, 5, 4, 0, 0x13),                              /* x8 = done */
        smp_i(9, 0, loop_n, 0, 0x13),                         /* x9 = N */
        smp_amoadd_w(6, 7, 5),                                /* amoadd.w x6, x7, (x5) */
        smp_i(9, 9, -1, 0, 0x13),                             /* x9-- */
        smp_bne(9, 0, -8),                                    /* bne x9,x0,loop */
        smp_amoadd_w(6, 7, 8),                                /* done += 1 */
        smp_i(6, 6, 1, 0, 0x13),                              /* x6 = new done */
        smp_bne(6, 11, 12),                                   /* if not last -> wfi */
        smp_i(10, 0, 0, 0, 0x13),                             /* a0 = 0 */
        0x00000073U,                                          /* ecall */
        0x10500073U,                                          /* wfi */
        smp_jal(0, 0)
    };
    if (!ocriscv_ram_write(m, base, prog, sizeof(prog))) { ocriscv_destroy(m); return 1; }
    uint32_t zeros[2] = {0U, 0U};
    if (!ocriscv_ram_write(m, base + 0x400ULL, zeros, sizeof(zeros))) { ocriscv_destroy(m); return 1; }
    ocriscv_control_options_t opts; memset(&opts, 0, sizeof(opts));
    opts.enable_uart = false; opts.enable_plic = false;
    opts.uart_base = 0; opts.plic_base = 0;
    opts.max_steps = 5000000; opts.chunk_steps = 256;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &opts);
    if (!ctl) { ocriscv_destroy(m); return 1; }
    ocriscv_control_reset(ctl, base);
    for (uint32_t h = 0; h < nh; ++h) {
        ocriscv_set_reg(m, h, 11U, nh);
        ocriscv_set_hart_state(m, h, 2);
    }
    ocriscv_control_result_t res;
    int rc = ocriscv_control_run(ctl, &res);
    uint32_t got[2] = {0U, 0U};
    (void)ocriscv_ram_read(m, base + 0x400ULL, got, sizeof(got));
    ocriscv_control_destroy(ctl); ocriscv_destroy(m);
    if (rc != 0 || res.exit_code != 0 || got[0] != nh * (uint32_t)loop_n || got[1] != nh) {
        fprintf(stderr, "mt-atomic rc=%d exit=%d count=%u/%u done=%u trap=%d cause=%llu tval=%llx pc=%llx steps=%lld\n",
                rc, res.exit_code, got[0], nh * (uint32_t)loop_n, got[1], res.unhandled_trap,
                (unsigned long long)res.trap_cause, (unsigned long long)res.trap_tval,
                (unsigned long long)res.trap_pc, (long long)res.steps_executed);
        return 1;
    }
    return 0;
}

static int test_control_mt_wfi_ipi(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 2U);
    if (!m) return 1;
    uint32_t hart0[] = {
        smp_i(17, 0, 4, 0, 0x13),   /* a7 = legacy SEND_IPI EID */
        smp_i(16, 0, 0, 0, 0x13),   /* a6 = fid 0 */
        smp_i(10, 0, 0, 0, 0x13),   /* a0 = 0 -> all harts */
        0x00000073U,                /* ecall -> SBI */
        smp_jal(0, 0)
    };
    uint32_t hart1[] = {
        0x10500073U,                /* wfi */
        smp_i(5, 0, 0x55, 0, 0x13), /* x5 = 0x55 */
        smp_i(10, 0, 0x11, 0, 0x13),/* a0 = 0x11 */
        0x00000073U,                /* ecall */
        smp_jal(0, 0)
    };
    if (!ocriscv_ram_write(m, base, hart0, sizeof(hart0)) ||
        !ocriscv_ram_write(m, base + 0x100ULL, hart1, sizeof(hart1))) {
        ocriscv_destroy(m); return 1;
    }
    ocriscv_control_options_t opts; memset(&opts, 0, sizeof(opts));
    opts.enable_uart = false; opts.enable_plic = false;
    opts.uart_base = 0; opts.plic_base = 0;
    opts.max_steps = 1000000; opts.chunk_steps = 128;
    opts.wfi_wait = false;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &opts);
    if (!ctl) { ocriscv_destroy(m); return 1; }
    ocriscv_control_reset(ctl, base);
    ocriscv_boot_supervisor(m, 0U, base, 0ULL);
    ocriscv_set_pc(m, 1U, base + 0x100ULL);
    ocriscv_set_hart_state(m, 0U, 2);
    ocriscv_set_hart_state(m, 1U, 2);
    ocriscv_control_result_t res;
    int rc = ocriscv_control_run(ctl, &res);
    uint64_t h1x5 = ocriscv_get_reg(m, 1U, 5U);
    uint64_t dbg_pc0 = ocriscv_get_pc(m, 0U), dbg_pc1 = ocriscv_get_pc(m, 1U);
    ocriscv_control_destroy(ctl); ocriscv_destroy(m);
    if (rc != 0x11 || res.exit_code != 0x11 || h1x5 != 0x55) {
        fprintf(stderr, "mt-wfi-ipi rc=%x exit=%x x5=%llx max=%d wfi=%d steps=%lld pc0=%llx pc1=%llx\n",
                rc, res.exit_code, (unsigned long long)h1x5, res.max_steps_reached, res.wfi,
                (long long)res.steps_executed, (unsigned long long)dbg_pc0,
                (unsigned long long)dbg_pc1);
        return 1;
    }
    return 0;
}

static int test_control_mt_wfi_wallclock(void) {
    const uint64_t base = 0x80000000ULL;
    ocriscv_machine_t *m = ocriscv_create(base, 1ULL << 20, 2U);
    if (!m) return 1;
    uint32_t prog[] = {
        (0xc01U << 20) | (2U << 12) | (5U << 7) | 0x73U, /* csrrs x5, time, x0 */
        smp_i(5, 5, 2000, 0, 0x13),                       /* + 2000 ticks (200 us) */
        smp_u(17, 0x54495U, 0x37),                        /* a7 = 0x54495000 */
        smp_i(17, 17, -699, 0, 0x13),                     /* a7 = SBI TIME EID */
        smp_i(16, 0, 0, 0, 0x13),                         /* a6 = fid 0 */
        smp_i(10, 5, 0, 0, 0x13),                         /* a0 = stimecmp */
        0x00000073U,                                      /* ecall: set timer */
        0x10500073U,                                      /* wfi */
        smp_i(6, 0, 0x77, 0, 0x13),                       /* x6 = 0x77 after wake */
        smp_i(17, 0, 8, 0, 0x13),                         /* legacy shutdown EID */
        smp_i(16, 0, 0, 0, 0x13),
        smp_i(10, 0, 1, 0, 0x13),
        0x00000073U,                                      /* ecall: shutdown */
        smp_jal(0, 0)
    };
    if (!ocriscv_ram_write(m, base, prog, sizeof(prog))) { ocriscv_destroy(m); return 1; }
    ocriscv_control_options_t opts; memset(&opts, 0, sizeof(opts));
    opts.enable_uart = false; opts.enable_plic = false;
    opts.uart_base = 0; opts.plic_base = 0;
    opts.max_steps = 1000000; opts.chunk_steps = 512;
    opts.wfi_wait = true; opts.live_wallclock = true;
    ocriscv_control_t *ctl = ocriscv_control_create(m, &opts);
    if (!ctl) { ocriscv_destroy(m); return 1; }
    ocriscv_control_reset(ctl, base);
    ocriscv_boot_supervisor(m, 0U, base, 0ULL);
    ocriscv_set_hart_state(m, 0U, 2);
    struct timespec ts0, ts1;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts0);
    ocriscv_control_result_t res;
    int rc = ocriscv_control_run(ctl, &res);
    (void)clock_gettime(CLOCK_MONOTONIC, &ts1);
    uint64_t t0 = (uint64_t)ts0.tv_sec * 1000000000ULL + (uint64_t)ts0.tv_nsec;
    uint64_t t1 = (uint64_t)ts1.tv_sec * 1000000000ULL + (uint64_t)ts1.tv_nsec;
    uint64_t x6 = ocriscv_get_reg(m, 0U, 6U);
    ocriscv_control_destroy(ctl); ocriscv_destroy(m);
    if (rc != 0 || res.exit_code != 0 || x6 != 0x77 || t1 - t0 < 50000ULL) {
        fprintf(stderr, "mt-wfi-wallclock rc=%d exit=%d x6=%llx elapsed_ns=%llu\n",
                rc, res.exit_code, (unsigned long long)x6,
                (unsigned long long)(t1 - t0));
        return 1;
    }
    return 0;
}

static void lb_w16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void lb_w32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void lb_w64(uint8_t *p, uint64_t v) { lb_w32(p,(uint32_t)v); lb_w32(p+4,(uint32_t)(v>>32)); }
static int test_linux_boot(void) {
    const uint64_t base = 0x80000000ULL, size = 16ULL << 20;
    ocriscv_machine_t *m = ocriscv_create(base, size, 1U);
    if (!m) return 1;
    uint8_t kernel[4096]; memset(kernel, 0, sizeof(kernel));
    lb_w64(kernel + 0x08, 0x200000ULL);
    lb_w64(kernel + 0x10, sizeof(kernel));
    memcpy(kernel + 0x30, "RISCV\0\0\0", 8);
    for (size_t i = 64; i < sizeof(kernel); ++i) kernel[i] = (uint8_t)(i * 7U + 3U);
    uint8_t initrd[3000];
    for (size_t i = 0; i < sizeof(initrd); ++i) initrd[i] = (uint8_t)(i * 13U + 1U);
    uint8_t seed[64];
    for (size_t i = 0; i < sizeof(seed); ++i) seed[i] = (uint8_t)(i * 29U + 5U);
    ocriscv_linux_boot_config_t bcfg; memset(&bcfg, 0, sizeof(bcfg));
    bcfg.kernel = kernel; bcfg.kernel_len = sizeof(kernel);
    bcfg.initrd = initrd; bcfg.initrd_len = sizeof(initrd);
    bcfg.bootargs = "console=ttyS0 ocriscv-test";
    bcfg.virtio_blk_count = 2;
    bcfg.fdt_flags = OCRISCV_FDT_VIRTIO_NET | OCRISCV_FDT_VIRTIO_CONSOLE;
    bcfg.num_harts = 1;
    bcfg.clear_ram = true;
    bcfg.rng_seed = seed;
    ocriscv_linux_boot_result_t res; memset(&res, 0, sizeof(res));
    if (!ocriscv_boot_linux_image(m, 0U, &bcfg, &res)) { ocriscv_destroy(m); fprintf(stderr, "boot image failed\n"); return 1; }
    if (res.entry_pc != base + 0x200000ULL || res.kernel_end != res.entry_pc + sizeof(kernel)) { ocriscv_destroy(m); fprintf(stderr, "boot image layout\n"); return 1; }
    if (res.initrd_start == 0 || res.initrd_end - res.initrd_start != sizeof(initrd) || res.dtb_addr <= res.initrd_end) { ocriscv_destroy(m); fprintf(stderr, "boot initrd/fdt layout\n"); return 1; }
    uint8_t got[4096];
    if (!ocriscv_ram_read(m, res.entry_pc, got, sizeof(got)) || memcmp(got, kernel, sizeof(got)) != 0) { ocriscv_destroy(m); fprintf(stderr, "boot kernel mem\n"); return 1; }
    if (!ocriscv_ram_read(m, res.initrd_start, got, sizeof(initrd)) || memcmp(got, initrd, sizeof(initrd)) != 0) { ocriscv_destroy(m); fprintf(stderr, "boot initrd mem\n"); return 1; }
    if (ocriscv_get_pc(m, 0U) != res.entry_pc || ocriscv_get_reg(m, 0U, 11U) != res.dtb_addr || ocriscv_get_reg(m, 0U, 10U) != 0U) { ocriscv_destroy(m); fprintf(stderr, "boot supervisor state\n"); return 1; }
    size_t dtb_cap = (size_t)(base + size - res.dtb_addr);
    if (dtb_cap > 65536U) dtb_cap = 65536U;
    uint8_t *dtb = (uint8_t *)malloc(dtb_cap);
    if (!dtb || !ocriscv_ram_read(m, res.dtb_addr, dtb, dtb_cap)) { free(dtb); ocriscv_destroy(m); return 1; }
    bool found_args = false, found_seed = false;
    for (size_t i = 0; i + strlen(bcfg.bootargs) <= dtb_cap; ++i)
        if (memcmp(dtb + i, bcfg.bootargs, strlen(bcfg.bootargs)) == 0) { found_args = true; break; }
    for (size_t i = 0; i + sizeof(seed) <= dtb_cap; ++i)
        if (memcmp(dtb + i, seed, sizeof(seed)) == 0) { found_seed = true; break; }
    free(dtb);
    if (!found_args || !found_seed) { ocriscv_destroy(m); fprintf(stderr, "boot dtb props %d/%d\n", found_args, found_seed); return 1; }

    /* ELF64 PT_LOAD + entry translation + zero-fill + malformed machine rejection. */
    uint8_t elf[512]; memset(elf, 0, sizeof(elf));
    elf[0]=0x7f; elf[1]='E'; elf[2]='L'; elf[3]='F'; elf[4]=2; elf[5]=1;
    lb_w16(elf + 18, 243U);
    lb_w64(elf + 24, 0x1010ULL);
    lb_w64(elf + 32, 64ULL);
    lb_w16(elf + 54, 56U);
    lb_w16(elf + 56, 1U);
    lb_w32(elf + 64, 1U);
    lb_w64(elf + 64 + 8, 0x100ULL);
    lb_w64(elf + 64 + 16, 0x1000ULL);
    lb_w64(elf + 64 + 24, base + 0x100000ULL);
    lb_w64(elf + 64 + 32, 0x20ULL);
    lb_w64(elf + 64 + 40, 0x40ULL);
    for (size_t i = 0; i < 0x20; ++i) elf[0x100 + i] = (uint8_t)(0xA0U + i);
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.kernel = elf; bcfg.kernel_len = sizeof(elf);
    bcfg.bootargs = "rdinit=/init";
    bcfg.clear_ram = true;
    if (!ocriscv_boot_linux_image(m, 0U, &bcfg, &res)) { ocriscv_destroy(m); fprintf(stderr, "boot elf failed\n"); return 1; }
    if (res.entry_pc != base + 0x100010ULL || res.kernel_end != base + 0x100040ULL) { ocriscv_destroy(m); fprintf(stderr, "boot elf entry\n"); return 1; }
    memset(got, 0xCC, 0x40);
    if (!ocriscv_ram_read(m, base + 0x100000ULL, got, 0x40) || memcmp(got, elf + 0x100, 0x20) != 0) { ocriscv_destroy(m); fprintf(stderr, "boot elf payload\n"); return 1; }
    for (size_t i = 0x20; i < 0x40; ++i) if (got[i] != 0) { ocriscv_destroy(m); fprintf(stderr, "boot elf bss %zu\n", i); return 1; }
    lb_w16(elf + 18, 0U);
    if (ocriscv_boot_linux_image(m, 0U, &bcfg, &res)) { ocriscv_destroy(m); fprintf(stderr, "boot bad elf accepted\n"); return 1; }
    ocriscv_destroy(m);
    return 0;
}

int main(void) {
    if (test_basic_devices() != 0 || test_virtio_block() != 0 ||
        test_virtio_console() != 0 || test_virtio_net() != 0 ||
        test_virtio_input() != 0 || test_virtio_gpu() != 0 || test_virtio_sound() != 0 || test_virtio_scsi() != 0 || test_gfx_device_and_channel() != 0 || test_oc_value_codec_api() != 0 || test_oc_bridge() != 0 || test_pci_bus_and_devices() != 0 || test_audio_pci_devices() != 0 || test_host_services() != 0 || test_pflash() != 0 || test_snapshot_device_state() != 0 || test_usb_and_xhci() != 0 || test_disk_image_formats() != 0 || test_net_stack() != 0 ||
#if !defined(_WIN32)
        test_net_stack_host_network() != 0 ||
#endif
         test_uefi_helpers() != 0 || test_terminal() != 0 || test_zlib_and_nvram() != 0 || test_optical_archive() != 0 || test_screen_stream_codec() != 0 || test_gpt_repair() != 0 || test_control_smp() != 0 || test_control_mt_atomic() != 0 || test_control_mt_wfi_ipi() != 0 || test_control_mt_wfi_wallclock() != 0 || test_sbi_hsm_start() != 0 ||
        test_linux_boot() != 0 || test_codecs() != 0) return 1;
    printf("PLATFORM_TEST_OK\n");
    return 0;
}

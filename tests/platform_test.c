#include "ocriscv.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
        free(fb); remove(iso);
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
    ocriscv_destroy(m3); ocriscv_destroy(m2); ocriscv_destroy(m1); remove(spath);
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
    /* attach audio on port 3, poll -> PSC event */
    if(xh_mmio32(m,bar+0x440+2*0x10)&1U) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    if(!ocriscv_xhci_usb_attach_port_device(xhci,3,ocriscv_usb_audio_device(ua))) do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0);
    ocriscv_xhci_usb_poll(xhci);
    uint32_t p3=xh_mmio32(m,bar+0x440+2*0x10);
    if((p3&1U)==0||(p3&(1U<<17))==0||((p3>>10)&0xF)!=1U){ fprintf(stderr,"port3 %x\n",p3); do { fprintf(stderr, "usbtest fail line %d\n", __LINE__); return 1; } while (0); }
    int evi=0; uint64_t ep=0; uint32_t est=0,ect=0;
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
    ocriscv_usb_audio_destroy(ua);
    ocriscv_xhci_usb_destroy(xhci);
    ocriscv_pci_bus_destroy(bus); ocriscv_plic_destroy(plic); ocriscv_destroy(m);
    return 0;
}

int main(void) {
    if (test_basic_devices() != 0 || test_virtio_block() != 0 ||
        test_virtio_console() != 0 || test_virtio_net() != 0 ||
        test_virtio_input() != 0 || test_virtio_gpu() != 0 || test_virtio_sound() != 0 || test_virtio_scsi() != 0 || test_gfx_device_and_channel() != 0 || test_oc_value_codec_api() != 0 || test_oc_bridge() != 0 || test_pci_bus_and_devices() != 0 || test_audio_pci_devices() != 0 || test_host_services() != 0 || test_pflash() != 0 || test_usb_and_xhci() != 0 ||
        test_codecs() != 0) return 1;
    printf("PLATFORM_TEST_OK\n");
    return 0;
}

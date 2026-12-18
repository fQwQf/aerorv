#ifndef OCRISCV_MULTIPORT_INTERNAL_H
#define OCRISCV_MULTIPORT_INTERNAL_H
#include "ocriscv_virtio_common.h"

#define OCRISCV_MP_QUEUE_PORT_RX 0U
#define OCRISCV_MP_QUEUE_PORT_TX 1U
#define OCRISCV_MP_QUEUE_CTRL_RX 2U
#define OCRISCV_MP_QUEUE_CTRL_TX 3U
#define OCRISCV_MP_NUM_QUEUES 4U
#define OCRISCV_MP_QUEUE_NUM_MAX 128U
#define OCRISCV_MP_MAX_CTRL_MSG 64U
#define OCRISCV_MP_MAX_RX_CHUNKS 64U
#define OCRISCV_MP_REG_BASE 0x100ULL
#define OCRISCV_MP_INT_VRING 1U
#define OCRISCV_MP_INT_CONFIG 2U
#define OCRISCV_MP_S_DRIVER_OK 0x04U
#define OCRISCV_MP_CTRL_DEVICE_READY 0U
#define OCRISCV_MP_CTRL_DEVICE_ADD 1U
#define OCRISCV_MP_CTRL_DEVICE_REMOVE 2U
#define OCRISCV_MP_CTRL_PORT_READY 3U
#define OCRISCV_MP_CTRL_CONSOLE_PORT 4U
#define OCRISCV_MP_CTRL_RESIZE 5U
#define OCRISCV_MP_CTRL_PORT_OPEN 6U
#define OCRISCV_MP_CTRL_PORT_NAME 7U

typedef struct ocriscv_mp_rx_chunk {
    uint8_t *data;
    size_t len;
    size_t off;
    bool droppable;
} ocriscv_mp_rx_chunk_t;

typedef struct ocriscv_mp_console {
    ocriscv_device_t dev;
    ocriscv_machine_t *machine;
    ocriscv_plic_t *plic;
    int irq;
    uint64_t base_addr;
    char port_name[128];
    size_t max_tx_chunk_bytes;
    size_t max_rx_queue_bytes;
    ocriscv_vqueue_t queues[OCRISCV_MP_NUM_QUEUES];
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status, cfg_gen;
    uint64_t drv_feat;
    bool device_ready, port_ready, host_port_open, guest_port_open, port_available, port_added;
    uint8_t *ctrl_msgs[OCRISCV_MP_MAX_CTRL_MSG];
    size_t ctrl_lens[OCRISCV_MP_MAX_CTRL_MSG];
    uint32_t ctrl_head, ctrl_tail, ctrl_count;
    ocriscv_mp_rx_chunk_t rx_chunks[OCRISCV_MP_MAX_RX_CHUNKS];
    uint32_t rx_head, rx_tail, rx_count;
    size_t rx_queued_bytes;
    void *owner;
    void (*on_port_tx)(void *owner, const uint8_t *bytes, size_t len);
    void (*on_port_open)(void *owner);
    void (*on_port_close)(void *owner);
    void (*on_reset)(void *owner);
    bool (*on_rx_space)(void *owner);
} ocriscv_mp_console_t;

void ocriscv_mp_init(ocriscv_mp_console_t *mp, ocriscv_machine_t *machine, ocriscv_plic_t *plic,
                     int irq, uint64_t base_addr, const char *port_name, void *owner,
                     size_t max_tx_chunk, size_t max_rx_queue);
void ocriscv_mp_destroy(ocriscv_mp_console_t *mp);
void ocriscv_mp_reset(ocriscv_mp_console_t *mp);
void ocriscv_mp_poll(ocriscv_mp_console_t *mp);
bool ocriscv_mp_send_rx(ocriscv_mp_console_t *mp, const uint8_t *data, size_t len, bool flush_now, bool droppable);
void ocriscv_mp_clear_rx(ocriscv_mp_console_t *mp);
void ocriscv_mp_set_port_available(ocriscv_mp_console_t *mp, bool available, bool flush_now);
void ocriscv_mp_set_initial_port_available(ocriscv_mp_console_t *mp, bool available);
bool ocriscv_mp_is_driver_ready(const ocriscv_mp_console_t *mp);
bool ocriscv_mp_is_device_ready(const ocriscv_mp_console_t *mp);
bool ocriscv_mp_is_port_ready(const ocriscv_mp_console_t *mp);
bool ocriscv_mp_is_guest_port_open(const ocriscv_mp_console_t *mp);
bool ocriscv_mp_is_host_port_open(const ocriscv_mp_console_t *mp);
uint32_t ocriscv_mp_interrupt_status(const ocriscv_mp_console_t *mp);
size_t ocriscv_mp_pending_rx_bytes(const ocriscv_mp_console_t *mp);
uint32_t ocriscv_mp_pending_ctrl_count(const ocriscv_mp_console_t *mp);
#endif

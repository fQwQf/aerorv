#ifndef AEROVM_MULTIPORT_INTERNAL_H
#define AEROVM_MULTIPORT_INTERNAL_H
#include "aerovm_virtio_common.h"

#define AEROVM_MP_QUEUE_PORT_RX 0U
#define AEROVM_MP_QUEUE_PORT_TX 1U
#define AEROVM_MP_QUEUE_CTRL_RX 2U
#define AEROVM_MP_QUEUE_CTRL_TX 3U
#define AEROVM_MP_NUM_QUEUES 4U
#define AEROVM_MP_QUEUE_NUM_MAX 128U
#define AEROVM_MP_MAX_CTRL_MSG 64U
#define AEROVM_MP_MAX_RX_CHUNKS 64U
#define AEROVM_MP_REG_BASE 0x100ULL
#define AEROVM_MP_INT_VRING 1U
#define AEROVM_MP_INT_CONFIG 2U
#define AEROVM_MP_S_DRIVER_OK 0x04U
#define AEROVM_MP_CTRL_DEVICE_READY 0U
#define AEROVM_MP_CTRL_DEVICE_ADD 1U
#define AEROVM_MP_CTRL_DEVICE_REMOVE 2U
#define AEROVM_MP_CTRL_PORT_READY 3U
#define AEROVM_MP_CTRL_CONSOLE_PORT 4U
#define AEROVM_MP_CTRL_RESIZE 5U
#define AEROVM_MP_CTRL_PORT_OPEN 6U
#define AEROVM_MP_CTRL_PORT_NAME 7U

typedef struct aerovm_mp_rx_chunk {
    uint8_t *data;
    size_t len;
    size_t off;
    bool droppable;
} aerovm_mp_rx_chunk_t;

typedef struct aerovm_mp_console {
    aerovm_device_t dev;
    aerovm_machine_t *machine;
    aerovm_plic_t *plic;
    int irq;
    uint64_t base_addr;
    char port_name[128];
    size_t max_tx_chunk_bytes;
    size_t max_rx_queue_bytes;
    aerovm_vqueue_t queues[AEROVM_MP_NUM_QUEUES];
    uint32_t status, dev_feat_sel, drv_feat_sel, queue_sel, irq_status, cfg_gen;
    uint64_t drv_feat;
    bool device_ready, port_ready, host_port_open, guest_port_open, port_available, port_added;
    uint8_t *ctrl_msgs[AEROVM_MP_MAX_CTRL_MSG];
    size_t ctrl_lens[AEROVM_MP_MAX_CTRL_MSG];
    uint32_t ctrl_head, ctrl_tail, ctrl_count;
    aerovm_mp_rx_chunk_t rx_chunks[AEROVM_MP_MAX_RX_CHUNKS];
    uint32_t rx_head, rx_tail, rx_count;
    size_t rx_queued_bytes;
    void *owner;
    void (*on_port_tx)(void *owner, const uint8_t *bytes, size_t len);
    void (*on_port_open)(void *owner);
    void (*on_port_close)(void *owner);
    void (*on_reset)(void *owner);
    bool (*on_rx_space)(void *owner);
} aerovm_mp_console_t;

void aerovm_mp_init(aerovm_mp_console_t *mp, aerovm_machine_t *machine, aerovm_plic_t *plic,
                     int irq, uint64_t base_addr, const char *port_name, void *owner,
                     size_t max_tx_chunk, size_t max_rx_queue);
void aerovm_mp_destroy(aerovm_mp_console_t *mp);
void aerovm_mp_reset(aerovm_mp_console_t *mp);
void aerovm_mp_poll(aerovm_mp_console_t *mp);
bool aerovm_mp_send_rx(aerovm_mp_console_t *mp, const uint8_t *data, size_t len, bool flush_now, bool droppable);
void aerovm_mp_clear_rx(aerovm_mp_console_t *mp);
void aerovm_mp_set_port_available(aerovm_mp_console_t *mp, bool available, bool flush_now);
void aerovm_mp_set_initial_port_available(aerovm_mp_console_t *mp, bool available);
bool aerovm_mp_is_driver_ready(const aerovm_mp_console_t *mp);
bool aerovm_mp_is_device_ready(const aerovm_mp_console_t *mp);
bool aerovm_mp_is_port_ready(const aerovm_mp_console_t *mp);
bool aerovm_mp_is_guest_port_open(const aerovm_mp_console_t *mp);
bool aerovm_mp_is_host_port_open(const aerovm_mp_console_t *mp);
uint32_t aerovm_mp_interrupt_status(const aerovm_mp_console_t *mp);
size_t aerovm_mp_pending_rx_bytes(const aerovm_mp_console_t *mp);
uint32_t aerovm_mp_pending_ctrl_count(const aerovm_mp_console_t *mp);
#endif

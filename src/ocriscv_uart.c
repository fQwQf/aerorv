/* Pure-C NS16550A UART core matching the QEMU virt platform device. */
#include "ocriscv_platform_internal.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define UART_RX_BUFFER_SIZE 16384U
#define UART_TX_BUFFER_SIZE 131072U
#define UART_TX_HIGH_WATER_MARK 12288U
#define UART_REG_RBR_THR_DLL 0U
#define UART_REG_IER_DLM 1U
#define UART_REG_IIR_FCR 2U
#define UART_REG_LCR 3U
#define UART_REG_MCR 4U
#define UART_REG_LSR 5U
#define UART_REG_MSR 6U
#define UART_REG_SCR 7U
#define UART_IER_RX_AVAILABLE 0x01U
#define UART_IER_THR_EMPTY 0x02U
#define UART_IIR_NO_INT 0x01U
#define UART_IIR_THRE 0x02U
#define UART_IIR_RDA 0x04U
#define UART_IIR_FIFO_ENABLED 0xC0U
#define UART_LCR_DLAB 0x80U
#define UART_MCR_LOOP 0x10U
#define UART_LSR_DR 0x01U
#define UART_LSR_THRE 0x20U
#define UART_LSR_TEMT 0x40U

struct ocriscv_uart {
    ocriscv_device_t dev;
    ocriscv_plic_t *plic;
    int irq;
    uint8_t *rx_buf;
    uint32_t rx_head, rx_tail, rx_count;
    uint8_t *tx_buf;
    uint32_t tx_head, tx_tail, tx_count;
    int ier, lcr, mcr, scr, dll, dlm;
    bool fifo_enabled;
    bool tx_irq_pending;
    int tx_esc_state;
    bool tx_osc_has_query;
    bool query_event;
    uint64_t state_version;
    ocriscv_uart_tx_fn tx_fn;
    void *tx_user;
    ocriscv_uart_query_fn query_fn;
    void *query_user;
    volatile int lock;
};

static inline void uart_lock(ocriscv_uart_t *u) {
    while (__atomic_exchange_n(&u->lock, 1, __ATOMIC_ACQUIRE) != 0) {}
}
static inline void uart_unlock(ocriscv_uart_t *u) {
    __atomic_store_n(&u->lock, 0, __ATOMIC_RELEASE);
}

static void uart_update_irq_locked(ocriscv_uart_t *u) {
    if (u->plic == NULL) return;
    bool rx_pending = ((u->ier & UART_IER_RX_AVAILABLE) != 0) && u->rx_count > 0U;
    bool tx_pending = ((u->ier & UART_IER_THR_EMPTY) != 0) && u->tx_irq_pending;
    ocriscv_plic_set_irq_level(u->plic, u->irq, rx_pending || tx_pending);
}

static void uart_enqueue_rx_locked(ocriscv_uart_t *u, int b) {
    if (u->rx_count >= UART_RX_BUFFER_SIZE) return;
    u->rx_buf[u->rx_tail] = (uint8_t)b;
    u->rx_tail = (u->rx_tail + 1U) % UART_RX_BUFFER_SIZE;
    u->rx_count++;
    u->state_version++;
}

static int uart_dequeue_rx_locked(ocriscv_uart_t *u) {
    if (u->rx_count == 0U) return -1;
    int b = u->rx_buf[u->rx_head];
    u->rx_head = (u->rx_head + 1U) % UART_RX_BUFFER_SIZE;
    u->rx_count--;
    u->state_version++;
    return b;
}

static bool uart_track_query_byte_locked(ocriscv_uart_t *u, int b) {
    switch (u->tx_esc_state) {
    case 0:
        if (b == 0x1B) u->tx_esc_state = 1;
        return false;
    case 1:
        if (b == '[') u->tx_esc_state = 2;
        else if (b == ']') { u->tx_esc_state = 3; u->tx_osc_has_query = false; }
        else if (b == 'P') u->tx_esc_state = 5;
        else if (b == 0x1B) u->tx_esc_state = 1;
        else u->tx_esc_state = 0;
        return false;
    case 2:
        if (b == 0x1B) { u->tx_esc_state = 1; return false; }
        if (b >= 0x40 && b <= 0x7E) {
            u->tx_esc_state = 0;
            return b == 'n' || b == 't' || b == 'c' || b == 'q' || b == 'p';
        }
        if (b < 0x20 || b > 0x3F) u->tx_esc_state = 0;
        return false;
    case 3:
        if (b == 0x07) {
            u->tx_esc_state = 0;
            bool trigger = u->tx_osc_has_query;
            u->tx_osc_has_query = false;
            return trigger;
        }
        if (b == 0x1B) { u->tx_esc_state = 4; return false; }
        if (b == '?') u->tx_osc_has_query = true;
        return false;
    case 4:
        if (b == '\\') {
            u->tx_esc_state = 0;
            bool trigger = u->tx_osc_has_query;
            u->tx_osc_has_query = false;
            return trigger;
        }
        if (b == 0x1B) return false;
        u->tx_esc_state = 3;
        if (b == '?') u->tx_osc_has_query = true;
        return false;
    case 5:
        if (b == 0x1B) u->tx_esc_state = 6;
        else if (b == 0x18 || b == 0x1A) u->tx_esc_state = 0;
        return false;
    case 6:
        if (b == '\\') { u->tx_esc_state = 0; return true; }
        if (b != 0x1B) u->tx_esc_state = 5;
        return false;
    default:
        u->tx_esc_state = 0;
        u->tx_osc_has_query = false;
        return false;
    }
}

static bool uart_enqueue_tx_locked(ocriscv_uart_t *u, int b) {
    if (u->tx_count >= UART_TX_BUFFER_SIZE) {
        u->tx_head = (u->tx_head + 1U) % UART_TX_BUFFER_SIZE;
        u->tx_count--;
    }
    u->tx_buf[u->tx_tail] = (uint8_t)b;
    u->tx_tail = (u->tx_tail + 1U) % UART_TX_BUFFER_SIZE;
    u->tx_count++;
    bool query = uart_track_query_byte_locked(u, b);
    return query || u->tx_count == UART_TX_HIGH_WATER_MARK ||
           u->tx_count >= UART_TX_BUFFER_SIZE - 1024U;
}

static uint64_t uart_read_op(void *ctx, uint64_t offset, uint32_t width) {
    (void)width;
    ocriscv_uart_t *u = (ocriscv_uart_t *)ctx;
    if (offset > 7ULL) return 0ULL;
    uart_lock(u);
    int reg = (int)offset;
    bool dlab = (u->lcr & UART_LCR_DLAB) != 0;
    uint32_t result = 0U;
    switch (reg) {
    case UART_REG_RBR_THR_DLL:
        if (dlab) result = (uint32_t)(u->dll & 0xFF);
        else {
            int b = uart_dequeue_rx_locked(u);
            uart_update_irq_locked(u);
            result = (uint32_t)(b < 0 ? 0 : b);
        }
        break;
    case UART_REG_IER_DLM:
        result = (uint32_t)(dlab ? (u->dlm & 0xFF) : (u->ier & 0x0F));
        break;
    case UART_REG_IIR_FCR: {
        uint32_t fifo_bits = u->fifo_enabled ? UART_IIR_FIFO_ENABLED : 0U;
        if ((u->ier & UART_IER_RX_AVAILABLE) != 0 && u->rx_count > 0U) {
            result = fifo_bits | UART_IIR_RDA;
        } else if ((u->ier & UART_IER_THR_EMPTY) != 0 && u->tx_irq_pending) {
            u->tx_irq_pending = false;
            uart_update_irq_locked(u);
            result = fifo_bits | UART_IIR_THRE;
        } else {
            result = fifo_bits | UART_IIR_NO_INT;
        }
        break;
    }
    case UART_REG_LCR: result = (uint32_t)(u->lcr & 0xFF); break;
    case UART_REG_MCR: result = (uint32_t)(u->mcr & 0xFF); break;
    case UART_REG_LSR:
        result = (u->rx_count > 0U ? UART_LSR_DR : 0U) | UART_LSR_THRE | UART_LSR_TEMT;
        break;
    case UART_REG_MSR:
        if ((u->mcr & UART_MCR_LOOP) != 0) {
            uint32_t msr = 0;
            if ((u->mcr & 0x02) != 0) msr |= 0x10;
            if ((u->mcr & 0x01) != 0) msr |= 0x20;
            if ((u->mcr & 0x04) != 0) msr |= 0x40;
            if ((u->mcr & 0x08) != 0) msr |= 0x80;
            result = msr;
        } else {
            result = 0xB0U;
        }
        break;
    case UART_REG_SCR: result = (uint32_t)(u->scr & 0xFF); break;
    default: result = 0U; break;
    }
    uart_unlock(u);
    return result;
}

static void uart_write_op(void *ctx, uint64_t offset, uint32_t width, uint64_t value) {
    (void)width;
    ocriscv_uart_t *u = (ocriscv_uart_t *)ctx;
    uint8_t tx_ch = 0;
    bool have_tx = false;
    bool query_triggered = false;
    uart_lock(u);
    if (offset <= 7ULL) {
        int v = (int)(value & 0xFFULL);
        int reg = (int)offset;
        bool dlab = (u->lcr & UART_LCR_DLAB) != 0;
        switch (reg) {
        case UART_REG_RBR_THR_DLL:
            if (dlab) {
                u->dll = v;
            } else {
                u->tx_irq_pending = false;
                if ((u->mcr & UART_MCR_LOOP) != 0) {
                    uart_enqueue_rx_locked(u, v);
                } else {
                    query_triggered = uart_enqueue_tx_locked(u, v);
                    tx_ch = (uint8_t)v;
                    have_tx = true;
                }
                if ((u->ier & UART_IER_THR_EMPTY) != 0) u->tx_irq_pending = true;
                uart_update_irq_locked(u);
            }
            break;
        case UART_REG_IER_DLM:
            if (dlab) {
                u->dlm = v;
            } else {
                int old_ier = u->ier;
                u->ier = v & 0x0F;
                if ((u->ier & UART_IER_THR_EMPTY) != 0) {
                    if ((old_ier & UART_IER_THR_EMPTY) == 0) u->tx_irq_pending = true;
                } else {
                    u->tx_irq_pending = false;
                }
                uart_update_irq_locked(u);
            }
            break;
        case UART_REG_IIR_FCR:
            u->fifo_enabled = (v & 0x01) != 0;
            if ((v & 0x02) != 0) {
                u->rx_head = 0;
                u->rx_tail = 0;
                u->rx_count = 0;
            }
            uart_update_irq_locked(u);
            break;
        case UART_REG_LCR: u->lcr = v; break;
        case UART_REG_MCR: u->mcr = v & 0x1F; break;
        case UART_REG_SCR: u->scr = v; break;
        default: break;
        }
        u->state_version++;
    }
    ocriscv_uart_tx_fn tx_fn = u->tx_fn;
    void *tx_user = u->tx_user;
    ocriscv_uart_query_fn query_fn = u->query_fn;
    void *query_user = u->query_user;
    uart_unlock(u);
    if (have_tx && tx_fn != NULL) tx_fn(tx_user, tx_ch);
    if (query_triggered) { uart_lock(u); u->query_event = true; uart_unlock(u); }
    if (query_triggered && query_fn != NULL) query_fn(query_user);
}

static void uart_reset_op(void *ctx) {
    ocriscv_uart_t *u = (ocriscv_uart_t *)ctx;
    uart_lock(u);
    u->rx_head = u->rx_tail = u->rx_count = 0;
    u->tx_head = u->tx_tail = u->tx_count = 0;
    u->state_version++;
    u->ier = 0;
    u->lcr = 0x03;
    u->mcr = 0;
    u->scr = 0;
    u->dll = 1;
    u->dlm = 0;
    u->fifo_enabled = false;
    u->tx_irq_pending = false;
    u->tx_esc_state = 0;
    u->tx_osc_has_query = false;
    uart_update_irq_locked(u);
    uart_unlock(u);
}

static const ocriscv_device_ops_t k_uart_ops = {
    .read = uart_read_op,
    .write = uart_write_op,
    .reset = uart_reset_op,
    .tick = NULL,
};

ocriscv_uart_t *ocriscv_uart_create(ocriscv_plic_t *plic, int irq, uint64_t base_addr) {
    ocriscv_uart_t *u = (ocriscv_uart_t *)calloc(1, sizeof(*u));
    if (u == NULL) return NULL;
    u->rx_buf = (uint8_t *)calloc(1, UART_RX_BUFFER_SIZE);
    u->tx_buf = (uint8_t *)calloc(1, UART_TX_BUFFER_SIZE);
    if (u->rx_buf == NULL || u->tx_buf == NULL) {
        free(u->rx_buf);
        free(u->tx_buf);
        free(u);
        return NULL;
    }
    u->plic = plic;
    u->irq = irq;
    u->lcr = 0x03;
    u->dll = 1;
    u->dev.ops = &k_uart_ops;
    u->dev.ctx = u;
    u->dev.base = base_addr;
    u->dev.size = OCRISCV_UART_SIZE;
    u->dev.name = "uart16550";
    return u;
}

void ocriscv_uart_destroy(ocriscv_uart_t *uart) {
    if (uart == NULL) return;
    free(uart->rx_buf);
    free(uart->tx_buf);
    free(uart);
}

ocriscv_device_t *ocriscv_uart_device(ocriscv_uart_t *uart) {
    return uart != NULL ? &uart->dev : NULL;
}

void ocriscv_uart_set_tx_callback(ocriscv_uart_t *uart, ocriscv_uart_tx_fn fn, void *user) {
    if (uart == NULL) return;
    uart_lock(uart);
    uart->tx_fn = fn;
    uart->tx_user = user;
    uart_unlock(uart);
}

void ocriscv_uart_set_tx_query_callback(ocriscv_uart_t *uart, ocriscv_uart_query_fn fn, void *user) {
    if (uart == NULL) return;
    uart_lock(uart);
    uart->query_fn = fn;
    uart->query_user = user;
    uart_unlock(uart);
}

void ocriscv_uart_set_irq(ocriscv_uart_t *uart, ocriscv_plic_t *plic, int irq) {
    if (uart == NULL) return;
    uart_lock(uart);
    uart->plic = plic;
    uart->irq = irq;
    uart_update_irq_locked(uart);
    uart_unlock(uart);
}

bool ocriscv_uart_push_rx(ocriscv_uart_t *uart, uint32_t byte) {
    if (uart == NULL) return false;
    uart_lock(uart);
    if (uart->rx_count >= UART_RX_BUFFER_SIZE) {
        uart_unlock(uart);
        return false;
    }
    uart_enqueue_rx_locked(uart, (int)(byte & 0xFFU));
    uart_update_irq_locked(uart);
    uart_unlock(uart);
    return true;
}

size_t ocriscv_uart_push_rx_bytes(ocriscv_uart_t *uart, const void *data, size_t len) {
    if (uart == NULL || data == NULL || len == 0U) return 0U;
    const uint8_t *p = (const uint8_t *)data;
    size_t accepted = 0;
    uart_lock(uart);
    for (size_t i = 0; i < len; ++i) {
        if (uart->rx_count >= UART_RX_BUFFER_SIZE) break;
        uart_enqueue_rx_locked(uart, p[i]);
        accepted++;
    }
    uart_update_irq_locked(uart);
    uart_unlock(uart);
    return accepted;
}

int ocriscv_uart_poll_rx(ocriscv_uart_t *uart) {
    if (uart == NULL) return -1;
    uart_lock(uart);
    int v = uart_dequeue_rx_locked(uart);
    uart_update_irq_locked(uart);
    uart_unlock(uart);
    return v;
}

size_t ocriscv_uart_rx_count(const ocriscv_uart_t *uart) {
    if (uart == NULL) return 0U;
    ocriscv_uart_t *u = (ocriscv_uart_t *)uart;
    uart_lock(u);
    size_t n = u->rx_count;
    uart_unlock(u);
    return n;
}

size_t ocriscv_uart_tx_count(const ocriscv_uart_t *uart) {
    if (uart == NULL) return 0U;
    ocriscv_uart_t *u = (ocriscv_uart_t *)uart;
    uart_lock(u);
    size_t n = u->tx_count;
    uart_unlock(u);
    return n;
}

size_t ocriscv_uart_available_rx_space(const ocriscv_uart_t *uart) {
    if (uart == NULL) return 0U;
    ocriscv_uart_t *u = (ocriscv_uart_t *)uart;
    uart_lock(u);
    size_t n = UART_RX_BUFFER_SIZE - u->rx_count;
    uart_unlock(u);
    return n;
}

size_t ocriscv_uart_drain_tx(ocriscv_uart_t *uart, void *dst, size_t cap) {
    if (uart == NULL) return 0U;
    uart_lock(uart);
    size_t n = uart->tx_count;
    if (n > cap) n = cap;
    if (dst != NULL) {
        uint8_t *out = (uint8_t *)dst;
        for (size_t i = 0; i < n; ++i) {
            out[i] = uart->tx_buf[uart->tx_head];
            uart->tx_head = (uart->tx_head + 1U) % UART_TX_BUFFER_SIZE;
        }
        uart->tx_count -= (uint32_t)n;
    }
    uart_unlock(uart);
    return n;
}

bool ocriscv_uart_is_fast_tx_safe(const ocriscv_uart_t *uart) {
    if (uart == NULL) return false;
    ocriscv_uart_t *u = (ocriscv_uart_t *)uart;
    uart_lock(u);
    bool safe = (u->lcr & UART_LCR_DLAB) == 0 && (u->mcr & UART_MCR_LOOP) == 0 &&
                (u->ier & UART_IER_THR_EMPTY) == 0;
    uart_unlock(u);
    return safe;
}

bool ocriscv_uart_irq_asserted(const ocriscv_uart_t *uart) {
    if (uart == NULL) return false;
    ocriscv_uart_t *u = (ocriscv_uart_t *)uart;
    uart_lock(u);
    bool asserted = (((u->ier & UART_IER_RX_AVAILABLE) != 0) && u->rx_count > 0U) ||
                    (((u->ier & UART_IER_THR_EMPTY) != 0) && u->tx_irq_pending);
    uart_unlock(u);
    return asserted;
}

uint64_t ocriscv_uart_state_version(const ocriscv_uart_t *uart) {
    if (uart == NULL) return 0ULL;
    ocriscv_uart_t *u = (ocriscv_uart_t *)uart;
    uart_lock(u);
    uint64_t v = u->state_version;
    uart_unlock(u);
    return v;
}

void ocriscv_uart_sbi_putchar(ocriscv_uart_t *uart, uint8_t ch) {
    if (uart == NULL) return;
    bool query_triggered = false;
    uart_lock(uart);
    query_triggered = uart_enqueue_tx_locked(uart, (int)ch);
    ocriscv_uart_tx_fn tx_fn = uart->tx_fn;
    void *tx_user = uart->tx_user;
    ocriscv_uart_query_fn query_fn = uart->query_fn;
    void *query_user = uart->query_user;
    uart_unlock(uart);
    if (tx_fn != NULL) tx_fn(tx_user, ch);
    if (query_triggered && query_fn != NULL) query_fn(query_user);
}

int ocriscv_uart_sbi_getchar(ocriscv_uart_t *uart) {
    return ocriscv_uart_poll_rx(uart);
}
bool ocriscv_uart_is_rx_irq_enabled(const ocriscv_uart_t *uart) { return uart && (uart->ier & UART_IER_RX_AVAILABLE) != 0; }
bool ocriscv_uart_host_write(ocriscv_uart_t *u, const void *data, size_t len) {
    if (!u || (!data && len)) return false;
    const uint8_t *p = (const uint8_t *)data; bool query = false;
    uart_lock(u);
    for (size_t i = 0; i < len; ++i) if (uart_enqueue_tx_locked(u, p[i])) query = true;
    if (query) u->query_event = true;
    uart_unlock(u);
    return query;
}
bool ocriscv_uart_take_query_event(ocriscv_uart_t *u) {
    if (!u) return false; uart_lock(u); bool v = u->query_event; u->query_event = false; uart_unlock(u); return v;
}
bool ocriscv_uart_export_state(const ocriscv_uart_t *cu, ocriscv_uart_state_t *out) {
    if (!cu || !out) return false;
    ocriscv_uart_t *u = (ocriscv_uart_t *)cu;
    memset(out, 0, sizeof(*out));
    uart_lock(u);
    out->ier = u->ier; out->lcr = u->lcr; out->mcr = u->mcr; out->scr = u->scr; out->dll = u->dll; out->dlm = u->dlm;
    out->fifo_enabled = u->fifo_enabled; out->tx_irq_pending = u->tx_irq_pending;
    out->rx_len = u->rx_count; out->rx_data = u->rx_count ? (uint8_t *)malloc(u->rx_count) : NULL;
    out->tx_len = u->tx_count; out->tx_data = u->tx_count ? (uint8_t *)malloc(u->tx_count) : NULL;
    if ((u->rx_count && !out->rx_data) || (u->tx_count && !out->tx_data)) { uart_unlock(u); ocriscv_uart_state_free(out); return false; }
    for (uint32_t i = 0; i < u->rx_count; ++i) out->rx_data[i] = u->rx_buf[(u->rx_head + i) % UART_RX_BUFFER_SIZE];
    for (uint32_t i = 0; i < u->tx_count; ++i) out->tx_data[i] = u->tx_buf[(u->tx_head + i) % UART_TX_BUFFER_SIZE];
    uart_unlock(u);
    return true;
}
void ocriscv_uart_state_free(ocriscv_uart_state_t *state) { if (!state) return; free(state->rx_data); free(state->tx_data); memset(state, 0, sizeof(*state)); }
bool ocriscv_uart_import_state(ocriscv_uart_t *u, const ocriscv_uart_state_t *state) {
    if (!u || !state) return false;
    uart_lock(u);
    u->rx_head = u->rx_tail = u->rx_count = 0;
    u->tx_head = u->tx_tail = u->tx_count = 0;
    u->ier = state->ier & 0x0F; u->lcr = state->lcr & 0xFF; u->mcr = state->mcr & 0x1F; u->scr = state->scr & 0xFF;
    u->dll = state->dll & 0xFF; u->dlm = state->dlm & 0xFF; u->fifo_enabled = state->fifo_enabled; u->tx_irq_pending = state->tx_irq_pending;
    u->tx_esc_state = 0; u->tx_osc_has_query = false;
    if (state->rx_data) for (size_t i = 0; i < state->rx_len && i < UART_RX_BUFFER_SIZE; ++i) {
        u->rx_buf[u->rx_tail] = state->rx_data[i]; u->rx_tail = (u->rx_tail + 1U) % UART_RX_BUFFER_SIZE; u->rx_count++;
    }
    if (state->tx_data) for (size_t i = 0; i < state->tx_len && i < UART_TX_BUFFER_SIZE; ++i) {
        u->tx_buf[u->tx_tail] = state->tx_data[i]; u->tx_tail = (u->tx_tail + 1U) % UART_TX_BUFFER_SIZE; u->tx_count++;
    }
    u->query_event = false;
    u->state_version++;
    uart_update_irq_locked(u);
    uart_unlock(u);
    return true;
}

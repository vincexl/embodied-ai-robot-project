#include "lidar_bridge.h"

#include <stdio.h>

#include "hardware/irq.h"
#include "hardware/uart.h"
#include "lwip/tcp.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#define LIDAR_UART uart0
#define RX_RING_SIZE 16384  // power of two; ~0.35 s of lidar output at 460800 baud

// Single producer (UART IRQ writes head), single consumer (main loop moves tail).
static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_head;
static volatile uint32_t rx_tail;

static struct tcp_pcb *listener;
static struct tcp_pcb *client;
static lidar_bridge_stats_t stats;

// RPLIDAR STOP request: stop scanning when the host goes away, so the lidar
// is not streaming into a dead connection.
static const uint8_t LIDAR_CMD_STOP[] = {0xA5, 0x25};

static void on_uart_rx(void) {
    while (uart_is_readable(LIDAR_UART)) {
        uint8_t byte = (uint8_t) uart_get_hw(LIDAR_UART)->dr;
        uint32_t next = (rx_head + 1) & (RX_RING_SIZE - 1);
        if (next == rx_tail) {
            stats.rx_overflows++;
            continue;
        }
        rx_ring[rx_head] = byte;
        rx_head = next;
    }
}

static void drop_buffered_bytes(void) {
    rx_tail = rx_head;
}

// Detach callbacks and forget the client. `pcb_alive` is false when lwIP has
// already freed the pcb (error callback), so it must not be touched.
static void end_session(const char *why, bool pcb_alive) {
    if (client && pcb_alive) {
        tcp_arg(client, NULL);
        tcp_recv(client, NULL);
        tcp_err(client, NULL);
        if (tcp_close(client) != ERR_OK) {
            tcp_abort(client);
        }
    }
    client = NULL;
    stats.client_connected = false;
    uart_write_blocking(LIDAR_UART, LIDAR_CMD_STOP, sizeof LIDAR_CMD_STOP);
    drop_buffered_bytes();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    printf("lidar bridge: client gone (%s), lidar told to stop\n", why);
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    (void) arg;
    if (p == NULL) {  // orderly close from the host
        end_session("closed by host", true);
        return ERR_OK;
    }
    // Host -> lidar traffic is a few command bytes at a time, so a blocking
    // write here is short (2 bytes = ~45 us at 460800 baud).
    for (struct pbuf *q = p; q != NULL; q = q->next) {
        uart_write_blocking(LIDAR_UART, q->payload, q->len);
    }
    stats.bytes_to_lidar += p->tot_len;
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static void on_error(void *arg, err_t err) {
    (void) arg;
    char why[32];
    snprintf(why, sizeof why, "lwIP error %d", (int) err);
    end_session(why, false);
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    (void) arg;
    if (err != ERR_OK || pcb == NULL) {
        return ERR_VAL;
    }
    if (client != NULL) {  // one driver at a time: two would interleave commands
        printf("lidar bridge: refused a second client\n");
        tcp_abort(pcb);
        return ERR_ABRT;
    }
    client = pcb;
    tcp_nagle_disable(pcb);  // send small replies (device info, health) immediately
    // Keepalive notices a host that vanished without closing (Wi-Fi drop, crash).
    pcb->so_options |= SOF_KEEPALIVE;
    pcb->keep_idle = 3000;
    pcb->keep_intvl = 1000;
    pcb->keep_cnt = 3;
    tcp_recv(pcb, on_recv);
    tcp_err(pcb, on_error);

    drop_buffered_bytes();  // old scan data belongs to no one
    stats.client_connected = true;
    stats.sessions++;
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
    printf("lidar bridge: client connected\n");
    return ERR_OK;
}

bool lidar_bridge_init(void) {
    uart_init(LIDAR_UART, LIDAR_BAUD);
    gpio_set_function(LIDAR_UART_TX_PIN, UART_FUNCSEL_NUM(LIDAR_UART, LIDAR_UART_TX_PIN));
    gpio_set_function(LIDAR_UART_RX_PIN, UART_FUNCSEL_NUM(LIDAR_UART, LIDAR_UART_RX_PIN));
    uart_set_format(LIDAR_UART, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(LIDAR_UART, false, false);
    uart_set_fifo_enabled(LIDAR_UART, true);
    irq_set_exclusive_handler(UART_IRQ_NUM(LIDAR_UART), on_uart_rx);
    irq_set_enabled(UART_IRQ_NUM(LIDAR_UART), true);
    uart_set_irq_enables(LIDAR_UART, true, false);

    cyw43_arch_lwip_begin();
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    bool ok = pcb != NULL && tcp_bind(pcb, IP_ANY_TYPE, LIDAR_BRIDGE_PORT) == ERR_OK;
    if (ok) {
        listener = tcp_listen_with_backlog(pcb, 1);
        ok = listener != NULL;
    }
    if (ok) {
        tcp_accept(listener, on_accept);
    } else if (pcb != NULL) {
        tcp_close(pcb);
    }
    cyw43_arch_lwip_end();

    if (ok) {
        printf("lidar bridge: UART0 %d baud on GP%d/GP%d, TCP port %d\n",
               LIDAR_BAUD, LIDAR_UART_TX_PIN, LIDAR_UART_RX_PIN, LIDAR_BRIDGE_PORT);
    }
    return ok;
}

void lidar_bridge_poll(void) {
    cyw43_arch_lwip_begin();
    if (client == NULL) {
        drop_buffered_bytes();
        cyw43_arch_lwip_end();
        return;
    }
    bool wrote = false;
    while (rx_tail != rx_head) {
        uint32_t head = rx_head;
        uint32_t tail = rx_tail;
        uint32_t contiguous = (head > tail ? head : RX_RING_SIZE) - tail;
        uint32_t room = tcp_sndbuf(client);
        if (room == 0) {
            break;  // TCP is backed up; the ring keeps filling until it drains
        }
        uint32_t len = contiguous < room ? contiguous : room;
        if (tcp_write(client, &rx_ring[tail], (u16_t) len, TCP_WRITE_FLAG_COPY) != ERR_OK) {
            break;  // out of lwIP memory this round; retry on the next poll
        }
        rx_tail = (tail + len) & (RX_RING_SIZE - 1);
        stats.bytes_to_host += len;
        wrote = true;
    }
    if (wrote) {
        tcp_output(client);
    }
    cyw43_arch_lwip_end();
}

lidar_bridge_stats_t lidar_bridge_stats(void) {
    return stats;
}

#include "lidar_bridge.h"

#include <stdio.h>

#include "hardware/irq.h"
#include "hardware/uart.h"
#include "lwip/tcp.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#define LIDAR_UART uart0
// Power of two. Standard scan mode sends ~25 kB/s, so 64 kB rides out a TCP stall of
// ~2.6 s without dropping lidar bytes (16 kB overflowed after ~0.65 s; Claude, 2026-11-26).
#define RX_RING_SIZE 65536

// Batch the lidar bytes into few, large TCP segments. The main loop polls every 1-5 ms;
// sending each poll's 25-125 bytes as its own segment (Nagle is off) filled lwIP's
// 32-segment queue within ~0.1 s whenever one Wi-Fi frame was lost, and the stream then
// stalled 1-2 s until the retransmit timer. Send once BATCH_BYTES are waiting, or when the
// oldest waiting byte is BATCH_MAX_AGE_MS old (small replies still go out promptly).
#define BATCH_BYTES 1024
#define BATCH_MAX_AGE_MS 20

// Longest wait before lost data is sent again, in lwIP slow ticks (50 ms): 0.3 s. lwIP doubles
// the wait after every loss, which turned a 1 s Wi-Fi outage into a 2-4 s gap in the scans.
#define RTO_MAX_TICKS (300 / (2 * TCP_TMR_INTERVAL))
// lwIP drops a connection after 12 resends, now only ~3.5 s. Keep it for this long without
// any acknowledged data, so a short outage does not cost a driver restart.
#define GIVE_UP_MS 12000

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
    if (client != NULL) {
        // One driver at a time, and the newest wins: there is one host, so a new client
        // means its driver restarted and the old connection is dead but not yet noticed
        // (keepalive does not run while data is unacknowledged). Refusing the new client
        // left the lidar unreachable until the old pcb timed out (Claude, 2026-11-27).
        struct tcp_pcb *old = client;
        tcp_arg(old, NULL);
        tcp_recv(old, NULL);
        tcp_err(old, NULL);
        tcp_abort(old);
        client = NULL;
        stats.client_connected = false;
        printf("lidar bridge: new client replaces the old one\n");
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
    if (client->rto > RTO_MAX_TICKS) {
        client->rto = RTO_MAX_TICKS;
    }
    static u32_t acked;                  // newest byte the host has acknowledged
    static absolute_time_t acked_at;
    if (client->lastack != acked || client->unacked == NULL) {
        acked = client->lastack;
        acked_at = get_absolute_time();
    }
    if (client->nrtx > TCP_MAXRTX / 2 &&
        absolute_time_diff_us(acked_at, get_absolute_time()) < GIVE_UP_MS * 1000) {
        client->nrtx = TCP_MAXRTX / 2;
    }
    // Hold small amounts back until a full batch is waiting or the oldest byte is too old.
    static absolute_time_t waiting_since;
    static bool waiting = false;
    uint32_t pending = (rx_head - rx_tail) & (RX_RING_SIZE - 1);
    if (pending == 0) {
        waiting = false;
        cyw43_arch_lwip_end();
        return;
    }
    if (!waiting) {
        waiting = true;
        waiting_since = get_absolute_time();
    }
    if (pending < BATCH_BYTES &&
        absolute_time_diff_us(waiting_since, get_absolute_time()) < BATCH_MAX_AGE_MS * 1000) {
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
    if (rx_tail == rx_head) {
        waiting = false;    // all sent; the next byte starts a new batch
    } else if (wrote) {
        waiting_since = get_absolute_time();   // TCP took part of it; age the rest from now
    }
    cyw43_arch_lwip_end();
}

lidar_bridge_stats_t lidar_bridge_stats(void) {
    lidar_bridge_stats_t now = stats;
    now.ring_bytes = (rx_head - rx_tail) & (RX_RING_SIZE - 1);
    now.tcp_queued = 0;
    now.tcp_resends = 0;
    cyw43_arch_lwip_begin();
    if (client != NULL) {
        now.tcp_queued = TCP_SND_BUF - tcp_sndbuf(client);
        now.tcp_resends = client->nrtx;
    }
    cyw43_arch_lwip_end();
    return now;
}

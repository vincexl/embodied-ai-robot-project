#pragma once
// lidar_bridge: RPLIDAR C1 on UART0 <-> one TCP client over Wi-Fi.
// The bytes pass through unchanged; the host's Slamtec SDK speaks the lidar
// protocol (rplidar_node / my_rplidar with channel_type:=tcp).
//
// Written so the car's main firmware can absorb it later: call
// lidar_bridge_init() once after Wi-Fi is up, then lidar_bridge_poll() from the
// main loop. Nothing here blocks, so encoder and control work keep running.

#include <stdbool.h>
#include <stdint.h>

#define LIDAR_UART_TX_PIN 0      // GP0, header pin 1 -> lidar RX (wiring.md)
#define LIDAR_UART_RX_PIN 1      // GP1, header pin 2 <- lidar TX
#define LIDAR_BAUD 460800        // C1: 8N1, 3.3 V logic
#define LIDAR_BRIDGE_PORT 20108  // Slamtec's default TCP port, same as the bench bridge

typedef struct {
    bool client_connected;
    uint32_t bytes_to_host;      // lidar -> TCP
    uint32_t bytes_to_lidar;     // TCP -> lidar
    uint32_t rx_overflows;       // UART bytes dropped because the ring was full
    uint32_t sessions;           // TCP clients served since boot
    uint32_t ring_bytes;         // UART bytes waiting to be sent, now
    uint32_t tcp_queued;         // bytes handed to TCP and not yet acknowledged, now
    uint32_t tcp_resends;        // resends in a row of the oldest unacknowledged data, now
} lidar_bridge_stats_t;

bool lidar_bridge_init(void);    // UART0 + TCP listener; false if the listener fails
void lidar_bridge_poll(void);    // move buffered UART bytes to the client
lidar_bridge_stats_t lidar_bridge_stats(void);

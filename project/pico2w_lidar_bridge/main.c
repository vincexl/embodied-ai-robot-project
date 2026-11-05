// pico2w_lidar_bridge: standalone firmware that joins Wi-Fi and runs the lidar
// bridge. Logs go to USB serial only; UART0 belongs to the lidar.
#include <stdio.h>

#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#include "lidar_bridge.h"
#include "wifi_config.h"

#define STATUS_PERIOD_MS 5000

static void wifi_connect_blocking(void) {
    for (;;) {
        printf("Connecting to %s...\n", WIFI_SSID);
        if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                               CYW43_AUTH_WPA2_AES_PSK, 30000) == 0) {
            return;
        }
        printf("Wi-Fi connection failed, retrying.\n");
    }
}

static void print_status(void) {
    const uint8_t *ip = (const uint8_t *) &cyw43_state.netif[CYW43_ITF_STA].ip_addr.addr;
    lidar_bridge_stats_t s = lidar_bridge_stats();
    printf("ip %d.%d.%d.%d port %d | client %s | to host %lu B, to lidar %lu B | "
           "overflows %lu | sessions %lu\n",
           ip[0], ip[1], ip[2], ip[3], LIDAR_BRIDGE_PORT,
           s.client_connected ? "yes" : "no",
           (unsigned long) s.bytes_to_host, (unsigned long) s.bytes_to_lidar,
           (unsigned long) s.rx_overflows, (unsigned long) s.sessions);
}

int main(void) {
    stdio_init_all();
    if (cyw43_arch_init()) {
        printf("Wi-Fi initialization failed.\n");
        return 1;
    }
    cyw43_arch_enable_sta_mode();
    wifi_connect_blocking();
    // Power saving delays incoming packets by up to a beacon interval, which
    // shows up as slow command replies from the lidar. Keep the radio awake.
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);

    if (!lidar_bridge_init()) {
        printf("Could not open TCP port %d.\n", LIDAR_BRIDGE_PORT);
        return 1;
    }
    print_status();

    absolute_time_t next_status = make_timeout_time_ms(STATUS_PERIOD_MS);
    for (;;) {
        lidar_bridge_poll();
        if (time_reached(next_status)) {
            next_status = make_timeout_time_ms(STATUS_PERIOD_MS);
            if (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
                printf("Wi-Fi link lost, reconnecting.\n");
                cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
            }
            print_status();
        }
    }
}

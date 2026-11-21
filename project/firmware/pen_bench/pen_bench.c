// pen_bench.c: bench firmware for the pen-lift stage (Claude-written, 2026-11-19;
// 2026-11-20: Wi-Fi retries and reconnects, and the LED shows the network state).
//
// Flash this instead of pico_fusion to test the stage on its own: no micro-ROS
// agent needed. Open the address it prints (or http://pen-bench.local) in a
// browser on the same Wi-Fi, or type commands into the USB serial monitor.
// Type "help" for the command list.
//
// The green LED on the Pico tells you the network state without USB:
//   slow blink (1 Hz)    connecting to Wi-Fi
//   solid on             connected; the page is up
//   fast blink (5 Hz)    the last attempt failed; it tries again in 5 s
//   off                  the Wi-Fi chip did not start (or the board has no power)
//
// The wheel driver (driver no. 1) is held in standby the whole time.

#include <stdio.h>
#include <string.h>

#include "lwip/apps/mdns.h"
#include "lwip/netif.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#include "bench_cmd.h"
#include "bench_log.h"
#include "bench_stage.h"
#include "bench_web.h"
#include "wifi_config.h"

#define WHEEL_STBY_PIN 17       // driver no. 1 STBY (tb6612.c): keep the wheels off
#define WEB_PORT 80
#define CONNECT_TIMEOUT_MS 30000
#define RETRY_WAIT_MS 5000

typedef enum { NET_NO_CHIP, NET_CONNECTING, NET_UP, NET_WAIT_RETRY } net_state_t;

static net_state_t net = NET_NO_CHIP;
static char address[24] = "no Wi-Fi yet";
static bool services_started;
static absolute_time_t net_deadline;
static uint32_t attempts;

static void start_connect(void) {
    attempts++;
    blog("Wi-Fi: connecting to %s (attempt %lu)", WIFI_SSID, (unsigned long) attempts);
    if (cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK) != 0) {
        blog("Wi-Fi: could not start connecting; retrying in 5 s");
        net = NET_WAIT_RETRY;
        net_deadline = make_timeout_time_ms(RETRY_WAIT_MS);
        return;
    }
    net = NET_CONNECTING;
    net_deadline = make_timeout_time_ms(CONNECT_TIMEOUT_MS);
}

static void on_link_up(void) {
    const uint8_t *ip = (const uint8_t *) &cyw43_state.netif[CYW43_ITF_STA].ip_addr.addr;
    snprintf(address, sizeof address, "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);     // keep the page responsive

    cyw43_arch_lwip_begin();
    if (!services_started) {
        mdns_resp_init();
        mdns_resp_add_netif(&cyw43_state.netif[CYW43_ITF_STA], CYW43_HOST_NAME);
    } else {
        mdns_resp_announce(&cyw43_state.netif[CYW43_ITF_STA]);
    }
    cyw43_arch_lwip_end();

    if (!services_started) {
        if (bench_web_init(WEB_PORT)) {
            services_started = true;
        } else {
            blog("could not open TCP port %d", WEB_PORT);
        }
    }
    net = NET_UP;
    net_deadline = make_timeout_time_ms(1000);
    blog("Wi-Fi up: page at http://%s/ or http://%s.local/", address, CYW43_HOST_NAME);
}

static const char *link_text(int status) {
    switch (status) {
    case CYW43_LINK_FAIL: return "connection failed";
    case CYW43_LINK_NONET: return "network not found (2.4 GHz in range?)";
    case CYW43_LINK_BADAUTH: return "wrong password";
    default: return "timed out";
    }
}

// Called every pass of the main loop: never blocks.
static void network_poll(void) {
    static uint32_t blink_ms;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (net == NET_NO_CHIP) {
        return;
    }
    int status = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);

    switch (net) {
    case NET_CONNECTING:
        if (status == CYW43_LINK_UP) {
            on_link_up();
        } else if (status == CYW43_LINK_FAIL || status == CYW43_LINK_NONET ||
                   status == CYW43_LINK_BADAUTH || time_reached(net_deadline)) {
            blog("Wi-Fi: %s; retrying in 5 s", link_text(status));
            cyw43_arch_disable_sta_mode();
            cyw43_arch_enable_sta_mode();
            net = NET_WAIT_RETRY;
            net_deadline = make_timeout_time_ms(RETRY_WAIT_MS);
        }
        break;
    case NET_UP:
        if (time_reached(net_deadline)) {
            net_deadline = make_timeout_time_ms(1000);
            if (status != CYW43_LINK_UP) {
                blog("Wi-Fi lost (%s); reconnecting", link_text(status));
                strcpy(address, "reconnecting");
                start_connect();
            }
        }
        break;
    case NET_WAIT_RETRY:
        if (time_reached(net_deadline)) {
            start_connect();
        }
        break;
    default:
        break;
    }

    // LED: slow blink connecting, solid up, fast blink after a failure.
    bool led = net == NET_UP ? true
             : net == NET_CONNECTING ? (now / 500) % 2 == 0
             : (now / 100) % 2 == 0;
    if (now - blink_ms >= 50) {
        blink_ms = now;
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led);
    }
}

int main(void) {
    gpio_init(WHEEL_STBY_PIN);
    gpio_set_dir(WHEEL_STBY_PIN, GPIO_OUT);
    gpio_put(WHEEL_STBY_PIN, 0);

    stdio_init_all();
    stage_init();
    sleep_ms(1500);             // time for the serial monitor to attach (no wait without USB)

    printf("\n=== pen_bench: pen-lift stage bench firmware ===\n%s\n\n", BENCH_HELP);
    blog("bench firmware started");
    if (cyw43_arch_init()) {
        blog("Wi-Fi chip did not start: USB serial only");
    } else {
        cyw43_arch_enable_sta_mode();
        start_connect();
    }

    char line[96];
    size_t length = 0;
    uint32_t printed = 0;
    absolute_time_t next_reminder = make_timeout_time_ms(15000);

    while (true) {
        network_poll();

        // New event messages go to the serial monitor too.
        uint32_t count = blog_count();
        char text[BLOG_LENGTH];
        if (count - printed > BLOG_SIZE) {
            printed = count - BLOG_SIZE;
        }
        for (; printed < count; printed++) {
            if (blog_get(printed, text, sizeof text)) {
                printf("[%lu] %s\n", (unsigned long) printed, text);
            }
        }

        // One command per line from USB serial.
        int ch = getchar_timeout_us(2000);
        if (ch == '\r' || ch == '\n') {
            if (length > 0) {
                line[length] = '\0';
                char reply[400];
                bool ok = bench_command(line, reply, sizeof reply);
                printf("%s %s\n", ok ? ">" : "> refused:", reply);
                length = 0;
            }
        } else if (ch >= 0x20 && ch < 0x7f && length + 1 < sizeof line) {
            line[length++] = (char) ch;
        }

        if (time_reached(next_reminder)) {
            char status[200];
            bench_command("status", status, sizeof status);
            printf("-- %s | page http://%s/\n", status, address);
            next_reminder = make_timeout_time_ms(15000);
        }
    }
}

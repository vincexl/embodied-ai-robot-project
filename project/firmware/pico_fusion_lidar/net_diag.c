// net_diag: console and radio/loop status over Wi-Fi. See net_diag.h.
// Claude-written, 2026-11-29.
#include "net_diag.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lwip/tcp.h"
#include "pico/critical_section.h"
#include "pico/cyw43_arch.h"
#include "pico/stdio.h"
#include "pico/stdio/driver.h"
#include "pico/stdlib.h"

#include "encoders.h"
#include "lidar_bridge.h"
#include "tb6612.h"
#include "wheel_control.h"
#include "wifi_config.h"     // WIFI_SSID only: marks this network's access points in a scan

#define NET_DIAG_VERSION 1

// Broadcom ioctl numbers (wlioctl.h). cyw43_ioctl() takes number << 1, plus 1 for "set".
#define WLC_GET_RATE 12         // current transmit rate, in units of 500 kbit/s
#define WLC_GET_CHANNEL 29      // three ints: radio channel, target channel, channel being scanned
#define WLC_GET_PHY_NOISE 135   // noise floor, dBm

net_diag_counters_t net_diag;
bool net_diag_telemetry;

// In cyw43_ll_stall.c: how long a send waits for the Wi-Fi chip to accept data, and counters.
extern uint32_t cyw43_stall_timeout_us;
extern uint32_t cyw43_stall_count;
extern uint32_t cyw43_stall_timeouts;
extern uint32_t cyw43_stall_total_us;
extern uint32_t cyw43_stall_flow_control;

// ---------- console buffer: printf output, newest 16 kB ----------
// con_written and con_read count bytes since boot; the buffer index is the count modulo the
// size. printf can run in an interrupt (the Wi-Fi driver's warnings), so every access holds
// the critical section.
#define CON_SIZE 16384u      // power of two
static char con[CON_SIZE];
static uint32_t con_written;
static uint32_t con_read;
static uint32_t con_lost;
static critical_section_t con_lock;
static bool con_ready;

static void con_out_chars(const char *buf, int len) {
    if (!con_ready || len <= 0) {
        return;
    }
    critical_section_enter_blocking(&con_lock);
    for (int i = 0; i < len; i++) {
        con[con_written & (CON_SIZE - 1)] = buf[i];
        con_written++;
    }
    if (con_written - con_read > CON_SIZE) {      // full: the oldest text is overwritten
        con_lost += con_written - con_read - CON_SIZE;
        con_read = con_written - CON_SIZE;
    }
    critical_section_exit(&con_lock);
}

static stdio_driver_t con_driver = {
    .out_chars = con_out_chars,
};

// Copy up to max unread bytes to out without removing them; *from is where they start.
static uint32_t con_peek(char *out, uint32_t max, uint32_t *from) {
    critical_section_enter_blocking(&con_lock);
    uint32_t start = con_read;
    uint32_t count = con_written - start;
    if (count > max) {
        count = max;
    }
    for (uint32_t i = 0; i < count; i++) {
        out[i] = con[(start + i) & (CON_SIZE - 1)];
    }
    critical_section_exit(&con_lock);
    *from = start;
    return count;
}

// Remove count bytes that con_peek() returned starting at from.
static void con_consume(uint32_t from, uint32_t count) {
    critical_section_enter_blocking(&con_lock);
    if ((int32_t) (from + count - con_read) > 0) {   // unless newer text already overwrote them
        con_read = from + count;
    }
    critical_section_exit(&con_lock);
}

void net_diag_init_console(void) {
    critical_section_init(&con_lock);
    con_ready = true;
    stdio_set_driver_enabled(&con_driver, true);
}

// ---------- TCP: one client, the newest wins (as in lidar_bridge.c) ----------
static struct tcp_pcb *listener;
static struct tcp_pcb *client;
static bool greet;                 // a client just connected: print the header line
static char cmd_buf[100];          // one command line, written by on_recv
static uint32_t cmd_len;
static bool cmd_ready;

static void forget_client(void) {
    client = NULL;
    cmd_len = 0;
    cmd_ready = false;
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    (void) arg;
    (void) err;
    if (p == NULL) {               // closed by the host
        tcp_arg(pcb, NULL);
        tcp_recv(pcb, NULL);
        tcp_err(pcb, NULL);
        if (tcp_close(pcb) != ERR_OK) {
            tcp_abort(pcb);
            forget_client();
            return ERR_ABRT;
        }
        forget_client();
        return ERR_OK;
    }
    for (struct pbuf *q = p; q != NULL; q = q->next) {
        const char *data = q->payload;
        for (u16_t i = 0; i < q->len && !cmd_ready; i++) {   // one command at a time
            char c = data[i];
            if (c == '\n' || c == '\r') {
                if (cmd_len > 0) {
                    cmd_buf[cmd_len] = 0;
                    cmd_ready = true;
                }
            } else if (cmd_len < sizeof cmd_buf - 1) {
                cmd_buf[cmd_len++] = c;
            }
        }
    }
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static void on_error(void *arg, err_t err) {
    (void) arg;
    (void) err;
    forget_client();               // lwIP has already freed the pcb
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    (void) arg;
    if (err != ERR_OK || pcb == NULL) {
        return ERR_VAL;
    }
    if (client != NULL) {
        struct tcp_pcb *old = client;
        tcp_arg(old, NULL);
        tcp_recv(old, NULL);
        tcp_err(old, NULL);
        tcp_abort(old);
    }
    forget_client();
    client = pcb;
    pcb->so_options |= SOF_KEEPALIVE;
    pcb->keep_idle = 3000;
    pcb->keep_intvl = 1000;
    pcb->keep_cnt = 3;
    tcp_recv(pcb, on_recv);
    tcp_err(pcb, on_error);
    greet = true;
    return ERR_OK;
}

bool net_diag_init_server(void) {
    cyw43_arch_lwip_begin();
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    bool ok = pcb != NULL && tcp_bind(pcb, IP_ANY_TYPE, NET_DIAG_PORT) == ERR_OK;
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
    return ok;
}

// ---------- commands ----------
static uint8_t io[640];            // ioctl buffer

static void print_hex(const char *what, const char *name, int err, const uint8_t *data,
                      uint32_t len) {
    static char hex[2 * 600 + 1];
    static const char digits[] = "0123456789abcdef";
    if (len > 600) {
        len = 600;
    }
    for (uint32_t i = 0; i < len; i++) {
        hex[2 * i] = digits[data[i] >> 4];
        hex[2 * i + 1] = digits[data[i] & 15];
    }
    hex[2 * len] = 0;
    int32_t first;
    memcpy(&first, data, sizeof first);
    printf("#R,%s,%s,err %d,int %ld,hex %s\n", what, name, err, (long) first, hex);
}

// Set a named variable of the Wi-Fi chip's firmware to one or two 32-bit values.
static void set_iovar(const char *name, int count, long a, long b) {
    size_t name_len = strlen(name) + 1;
    int32_t values[2] = {(int32_t) a, (int32_t) b};
    memset(io, 0, 64);
    memcpy(io, name, name_len);
    memcpy(io + name_len, values, 4 * (size_t) count);
    int err = cyw43_ioctl(&cyw43_state, CYW43_IOCTL_SET_VAR, name_len + 4 * (size_t) count, io,
                          CYW43_ITF_STA);
    printf("#R,iovar,%s,err %d,set %ld %ld (%d values)\n", name, err, a, b, count);
}

static void get_iovar(const char *name, long len) {
    size_t name_len = strlen(name) + 1;
    if (len < 4) {
        len = 4;
    }
    if (len > 600) {
        len = 600;
    }
    memset(io, 0, sizeof io);
    memcpy(io, name, name_len);
    int err = cyw43_ioctl(&cyw43_state, CYW43_IOCTL_GET_VAR, name_len + (size_t) len, io,
                          CYW43_ITF_STA);
    print_hex("giovar", name, err, io, (uint32_t) len);
}

static void set_ioctl(long number, int count, long a, long b) {
    int32_t values[2] = {(int32_t) a, (int32_t) b};
    memcpy(io, values, sizeof values);
    int err = cyw43_ioctl(&cyw43_state, ((uint32_t) number << 1) | 1, 4 * (size_t) count, io,
                          CYW43_ITF_STA);
    printf("#R,ioctl,%ld,err %d,set %ld %ld (%d values)\n", number, err, a, b, count);
}

// in0 and in1 are put in the buffer first: some "get" ioctls read an argument from it.
static void get_ioctl(long number, long len, long in0, long in1) {
    char name[16];
    int32_t values[2] = {(int32_t) in0, (int32_t) in1};
    if (len < 4) {
        len = 4;
    }
    if (len > 600) {
        len = 600;
    }
    memset(io, 0, sizeof io);
    memcpy(io, values, sizeof values);
    int err = cyw43_ioctl(&cyw43_state, (uint32_t) number << 1, (size_t) len, io, CYW43_ITF_STA);
    snprintf(name, sizeof name, "%ld", number);
    print_hex("gioctl", name, err, io, (uint32_t) len);
}

// Ask the chip to report more of its events (they are printed as "ASYNC(...)" lines). The
// driver switches these off at start-up: 19 roam attempt, 20 transmit failure, 40 radio,
// 44 probe request, 54 interface change, 71 probe response. The numbers given are switched on.
static void set_events(int count, long a, long b, long c) {
    static const uint8_t off[] = {19, 20, 40, 44, 54, 71};
    long on[3] = {a, b, c};
    uint8_t *mask = io + 18 + 4;       // after the name and a 4-byte interface index (0)
    memset(io, 0, 64);
    memcpy(io, "bsscfg:event_msgs", 18);
    memset(mask, 0xff, 19);
    for (size_t i = 0; i < sizeof off; i++) {
        mask[off[i] / 8] &= (uint8_t) ~(1u << (off[i] % 8));
    }
    for (int i = 0; i < count && i < 3; i++) {
        if (on[i] >= 0 && on[i] < 19 * 8) {
            mask[on[i] / 8] |= (uint8_t) (1u << (on[i] % 8));
        }
    }
    int err = cyw43_ioctl(&cyw43_state, CYW43_IOCTL_SET_VAR, 18 + 4 + 19, io, CYW43_ITF_STA);
    printf("#R,events,err %d,%d switched on: %ld %ld %ld\n", err, count, a, b, c);
}

// One line per access point heard: time, channel, signal, last three bytes of its address,
// and 1 if it carries this network's name. Names are never printed.
static int on_scan_result(void *env, const cyw43_ev_scan_result_t *result) {
    (void) env;
    if (result != NULL) {
        size_t mine_len = strlen(WIFI_SSID);
        bool mine = result->ssid_len == mine_len && memcmp(result->ssid, WIFI_SSID, mine_len) == 0;
        printf("#S,%lu,%u,%d,%02x%02x%02x,%d\n",
               (unsigned long) to_ms_since_boot(get_absolute_time()),
               (unsigned) result->channel, (int) result->rssi,
               result->bssid[3], result->bssid[4], result->bssid[5], mine ? 1 : 0);
    }
    return 0;
}

static void start_scan(void) {
    static cyw43_wifi_scan_options_t options;
    memset(&options, 0, sizeof options);          // all channels, active scan
    int err = cyw43_wifi_scan(&cyw43_state, &options, NULL, on_scan_result);
    printf("#R,scan,err %d\n", err);
}

static uint32_t period_ms = 100;
static uint32_t radio_mode = 1;    // radio queries: 0 none, 1 pause 1 s after a slow or failed one, 2 always

// Split s at spaces, in place, into at most max words; returns how many.
static int split_words(char *s, char *words[], int max) {
    int count = 0;
    while (*s != 0 && count < max) {
        while (*s == ' ') {
            s++;
        }
        if (*s == 0) {
            break;
        }
        words[count++] = s;
        while (*s != 0 && *s != ' ') {
            s++;
        }
        if (*s != 0) {
            *s++ = 0;
        }
    }
    return count;
}

// ---------- wheel encoders and motor PWM (2026-11-29) ----------
// "#R,edges,<Pico ms>,<left A>,<left B>,<right A>,<right B>,<errors>,<quad left>,<quad right>,
//  <count left>,<count right>,<left rule 1>,<left rule 2>,<right rule 1>,<right rule 2>":
// edges seen per pin since power-on, impossible transitions, the plain x4 counts, the counts
// the wheel controller uses, and how often each repair rule applied (encoder_decode.h).
static void print_edges(void) {
    uint32_t edges[4];
    uint32_t repairs[4];
    int32_t quad[2];
    int32_t left = 0, right = 0;
    encoders_debug(edges, quad, repairs);
    encoders_read(&left, &right);
    printf("#R,edges,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%lu\n",
           (unsigned long) to_ms_since_boot(get_absolute_time()),
           (unsigned long) edges[0], (unsigned long) edges[1], (unsigned long) edges[2],
           (unsigned long) edges[3], (unsigned long) encoders_error_count(),
           (long) quad[0], (long) quad[1], (long) left, (long) right,
           (unsigned long) repairs[0], (unsigned long) repairs[1],
           (unsigned long) repairs[2], (unsigned long) repairs[3]);
}

// Record the four encoder pins for ms (1 to 120) and print every change:
// "#Q,<hex>,..." where each hex value is (microseconds << 4) | pins, pins bit 3 = left B,
// bit 2 = left A, bit 1 = right B, bit 0 = right A. The main loop stands still meanwhile, so
// the motors keep their last duty; 120 ms stays under the 200 ms loop guard.
static uint32_t capture[1000];

static void capture_encoders(long ms) {
    if (ms < 1) {
        ms = 1;
    } else if (ms > 120) {
        ms = 120;
    }
    print_edges();
    uint32_t count = encoders_capture(capture, sizeof capture / sizeof capture[0], (uint32_t) ms * 1000u);
    print_edges();
    printf("#Q,begin,%lu,%ld\n", (unsigned long) count, ms);
    for (uint32_t i = 0; i < count; i += 16) {
        printf("#Q");
        for (uint32_t k = i; k < count && k < i + 16; k++) {
            printf(",%lx", (unsigned long) capture[k]);
        }
        printf("\n");
    }
    printf("#Q,end\n");
}

// One command line. Numbers may be decimal, negative or 0x hex.
//   iovar <name> <value> [<value>]       set a variable of the chip's firmware     iovar roam_off 1
//   giovar <name> [<bytes>]              read one (default 16 bytes)               giovar roam_off
//   ioctl <number> <value> [<value>]     set by ioctl number                       ioctl 55 -80 0
//   gioctl <number> [<bytes> [<in> [<in>]]]  read by ioctl number                  gioctl 54 8
//   period <ms>      status line period          radio <0|1|2>   radio queries off / careful / always
//   stall <us>       longest wait for the chip to accept a frame (SDK: 1000000)
//   pm <value>       power management word       trace <flags>   driver trace flags
//   events [<n> ...] report these chip events too (19 roam, 20 transmit failure)
//   scan             scan all channels; one "#S" line per access point heard
//   edges            encoder edges per pin, errors and counts (see print_edges)
//   enc <ms>         record the encoder pins for 1 to 120 ms and print every change
//   encmode [<left> <right>]  decoder per wheel: 0 plain x4, 1 all edges, 2 A edges, 3 B edges,
//                    4 repaired x4 (the power-on default)
//   pwm [<hz>]       motor PWM frequency, 600 to 40000 Hz (1200 at power-on)
//   tel <0|1>        one "#T" line per wheel-control step (see pico_fusion.c)
static void run_command(char *s) {
    char *word[6];
    long value[6] = {0, 0, 0, 0, 0, 0};
    int n = split_words(s, word, 6);
    if (n == 0) {
        return;
    }
    for (int i = 1; i < n; i++) {
        value[i] = strtol(word[i], NULL, 0);
    }
    const char *cmd = word[0];
    bool named = n >= 2 && strlen(word[1]) < 40;
    if (strcmp(cmd, "iovar") == 0 && n >= 3 && named) {
        set_iovar(word[1], n >= 4 ? 2 : 1, value[2], value[3]);
    } else if (strcmp(cmd, "giovar") == 0 && named) {
        get_iovar(word[1], n >= 3 ? value[2] : 16);
    } else if (strcmp(cmd, "ioctl") == 0 && n >= 3) {
        set_ioctl(value[1], n >= 4 ? 2 : 1, value[2], value[3]);
    } else if (strcmp(cmd, "gioctl") == 0 && n >= 2) {
        get_ioctl(value[1], n >= 3 ? value[2] : 4, value[3], value[4]);
    } else if (strcmp(cmd, "period") == 0 && n >= 2) {
        period_ms = value[1] < 20 ? 20 : (value[1] > 5000 ? 5000 : (uint32_t) value[1]);
        printf("#R,period,%lu ms\n", (unsigned long) period_ms);
    } else if (strcmp(cmd, "radio") == 0 && n >= 2) {
        radio_mode = (uint32_t) value[1];
        printf("#R,radio,%lu\n", (unsigned long) radio_mode);
    } else if (strcmp(cmd, "stall") == 0 && n >= 2) {
        cyw43_stall_timeout_us = value[1] < 1000 ? 1000 : (uint32_t) value[1];
        printf("#R,stall,%lu us\n", (unsigned long) cyw43_stall_timeout_us);
    } else if (strcmp(cmd, "pm") == 0 && n >= 2) {
        int err = cyw43_wifi_pm(&cyw43_state, (uint32_t) value[1]);
        printf("#R,pm,0x%lx,err %d\n", (unsigned long) value[1], err);
    } else if (strcmp(cmd, "trace") == 0 && n >= 2) {
        cyw43_state.trace_flags = (uint32_t) value[1];
        printf("#R,trace,0x%lx\n", (unsigned long) value[1]);
    } else if (strcmp(cmd, "events") == 0) {
        set_events(n - 1 > 3 ? 3 : n - 1, value[1], value[2], value[3]);
    } else if (strcmp(cmd, "scan") == 0) {
        start_scan();
    } else if (strcmp(cmd, "edges") == 0) {
        print_edges();
    } else if (strcmp(cmd, "enc") == 0) {
        capture_encoders(n >= 2 ? value[1] : 50);
    } else if (strcmp(cmd, "encmode") == 0) {
        int left_mode, right_mode;
        if (n >= 3) {
            encoders_set_mode((int) value[1], (int) value[2]);
        }
        encoders_get_mode(&left_mode, &right_mode);
        printf("#R,encmode,%d,%d\n", left_mode, right_mode);
    } else if (strcmp(cmd, "pwm") == 0) {
        if (n >= 2 && value[1] >= 600 && value[1] <= 40000) {
            tb6612_set_pwm_hz((float) value[1]);
        }
        printf("#R,pwm,%.0f Hz\n", (double) tb6612_pwm_hz());
    } else if (strcmp(cmd, "tel") == 0 && n >= 2) {
        net_diag_telemetry = value[1] != 0;
        printf("#R,tel,%d\n", net_diag_telemetry ? 1 : 0);
    } else {
        printf("#R,unknown,%s\n", cmd);
    }
}

// ---------- the status line ----------
static absolute_time_t next_sample;
static absolute_time_t radio_pause_until;
static uint32_t sample_number;
static int32_t rssi_dbm;
static int32_t noise_dbm;
static int32_t rate_half_mbps;
static int32_t channel[3];

static void sample(void) {
    uint32_t radio_us = 0;
    int err = 0;
    if (radio_mode == 2 || (radio_mode == 1 && time_reached(radio_pause_until))) {
        uint32_t start = time_us_32();
        err = cyw43_wifi_get_rssi(&cyw43_state, &rssi_dbm);
        if (err == 0) {
            err = cyw43_ioctl(&cyw43_state, WLC_GET_CHANNEL << 1, sizeof channel,
                              (uint8_t *) channel, CYW43_ITF_STA);
        }
        if (err == 0 && sample_number % 5 == 0) {
            err = cyw43_ioctl(&cyw43_state, WLC_GET_RATE << 1, sizeof rate_half_mbps,
                              (uint8_t *) &rate_half_mbps, CYW43_ITF_STA);
            if (err == 0) {
                err = cyw43_ioctl(&cyw43_state, WLC_GET_PHY_NOISE << 1, sizeof noise_dbm,
                                  (uint8_t *) &noise_dbm, CYW43_ITF_STA);
            }
        }
        radio_us = time_us_32() - start;
        if (radio_us == 0) {
            radio_us = 1;                  // 0 means "not asked this time"
        }
        // A slow answer means the chip is busy: do not add to its load for a second.
        if (err != 0 || radio_us > 20000) {
            radio_pause_until = make_timeout_time_ms(1000);
        }
    }
    sample_number++;
    lidar_bridge_stats_t lidar = lidar_bridge_stats();
    printf("#D,%lu,%ld,%ld,%ld,%ld,%ld,%d,%d,%lu,%d,"
           "%lu,%lu,%lu,%lu,%lu,%lu,%lu,"
           "%lu,%lu,%lu,%lu,%lu,"
           "%lu,%lu,%lu,%lu,"
           "%lu,%lu,%lu,%ld,%lu\n",
           // time; signal, noise (dBm); rate (x 0.5 Mbit/s); channel; channel being scanned;
           // IP link state; scan running; time the radio queries took (us, 0 = not asked); their error
           (unsigned long) to_ms_since_boot(get_absolute_time()),
           (long) rssi_dbm, (long) noise_dbm, (long) rate_half_mbps,
           (long) channel[0], (long) channel[2],
           cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA),
           cyw43_wifi_scan_active(&cyw43_state) ? 1 : 0,
           (unsigned long) radio_us, err,
           // longest since the last line (us): loop pass, executor, lidar bridge, 50 Hz step,
           // one UDP send; then UDP sends and failed UDP sends since boot
           (unsigned long) net_diag.loop_max_us, (unsigned long) net_diag.spin_max_us,
           (unsigned long) net_diag.bridge_max_us, (unsigned long) net_diag.publish_max_us,
           (unsigned long) net_diag.tx_max_us,
           (unsigned long) net_diag.tx_count, (unsigned long) net_diag.tx_errors,
           // lidar: bytes waiting in the UART ring, bytes queued in TCP, TCP resends in a row,
           // bytes sent to the host since boot, UART bytes dropped
           (unsigned long) lidar.ring_bytes, (unsigned long) lidar.tcp_queued,
           (unsigned long) lidar.tcp_resends, (unsigned long) lidar.bytes_to_host,
           (unsigned long) lidar.rx_overflows,
           // Wi-Fi chip would not take data: times, of which gave up, total wait (ms),
           // of which the chip asked for a pause (flow control)
           (unsigned long) cyw43_stall_count, (unsigned long) cyw43_stall_timeouts,
           (unsigned long) (cyw43_stall_total_us / 1000), (unsigned long) cyw43_stall_flow_control,
           // cmd_vel messages; motor cut-offs by the loop guard; Wi-Fi link drops; wheel status;
           // console bytes lost
           (unsigned long) net_diag.cmd_vel_count, (unsigned long) wheel_control_guard_trips(),
           (unsigned long) net_diag.wifi_drops, (long) net_diag.wheel_status,
           (unsigned long) con_lost);
    net_diag.loop_max_us = 0;
    net_diag.spin_max_us = 0;
    net_diag.bridge_max_us = 0;
    net_diag.publish_max_us = 0;
    net_diag.tx_max_us = 0;
}

// ---------- main-loop work ----------
// Move console text to the client. At most ~6 kB waits inside lwIP, so the lidar stream keeps
// its memory; the rest waits in the console buffer.
static void send_console(void) {
    static char chunk[512];
    bool wrote = false;
    cyw43_arch_lwip_begin();
    for (int pass = 0; pass < 4 && client != NULL; pass++) {
        uint32_t room = tcp_sndbuf(client);
        if (TCP_SND_BUF - room > 6000 || room == 0) {
            break;
        }
        uint32_t from;
        uint32_t count = con_peek(chunk, sizeof chunk, &from);
        if (count == 0) {
            break;
        }
        if (count > room) {
            count = room;
        }
        if (tcp_write(client, chunk, (u16_t) count, TCP_WRITE_FLAG_COPY) != ERR_OK) {
            break;                         // no lwIP memory just now; try again next pass
        }
        con_consume(from, count);
        wrote = true;
    }
    if (wrote && client != NULL) {
        tcp_output(client);
    }
    cyw43_arch_lwip_end();
}

void net_diag_poll(void) {
    if (listener == NULL) {
        return;
    }
    static char line[sizeof cmd_buf];
    bool have_command = false;
    bool connected;
    bool say_hello;
    cyw43_arch_lwip_begin();
    if (cmd_ready) {
        memcpy(line, cmd_buf, sizeof line);
        cmd_len = 0;
        cmd_ready = false;
        have_command = true;
    }
    connected = client != NULL;
    say_hello = greet;
    greet = false;
    cyw43_arch_lwip_end();

    if (say_hello) {
        printf("#H,net_diag %d,period %lu ms,radio %lu,stall %lu us\n", NET_DIAG_VERSION,
               (unsigned long) period_ms, (unsigned long) radio_mode,
               (unsigned long) cyw43_stall_timeout_us);
    }
    if (have_command) {
        run_command(line);
    }
    if (connected && time_reached(next_sample)) {
        next_sample = make_timeout_time_ms(period_ms);
        sample();
    }
    if (connected) {
        send_console();
    }
}

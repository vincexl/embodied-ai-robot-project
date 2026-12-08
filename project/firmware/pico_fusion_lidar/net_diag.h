#pragma once
// net_diag: the firmware's console (everything printf prints) and a status line about the
// radio and the main loop, sent to one TCP client over Wi-Fi.
//
// Why: the car must never have USB connected while its battery is on, so the USB console
// cannot be read while it drives. Wi-Fi dropouts could only be watched from the laptop.
// With this, the Pico reports what it sees itself: signal strength, scans by the Wi-Fi
// chip, sends that had to wait, and how long each part of the main loop took.
//
//   Host:  connect to <Pico IP>:20109 and read text lines.
//          "#D,..." status lines (10 a second, only while a client is connected),
//          "#R,..." replies to commands, "#S,..." scan results, everything else is the console.
//   Commands (one per line): see run_command() in net_diag.c.
//
// With no client connected it only keeps the last 16 kB of console text, so the car behaves
// as before. Claude-written, 2026-11-29.

#include <stdbool.h>
#include <stdint.h>

#define NET_DIAG_PORT 20109

// Filled in by the main loop and the micro-ROS transport; printed in the "#D" lines.
typedef struct {
    uint32_t loop_max_us;      // longest pass of the main loop          } since the
    uint32_t spin_max_us;      // longest rclc_executor_spin_some()      } last status
    uint32_t bridge_max_us;    // longest lidar_bridge_poll()            } line
    uint32_t publish_max_us;   // longest 50 Hz step (ticks, PID, IMU)   }
    uint32_t tx_max_us;        // longest micro-ROS UDP send             }
    uint32_t tx_count;         // micro-ROS UDP sends since boot
    uint32_t tx_errors;        // ... of which failed
    uint32_t cmd_vel_count;    // /pico/cmd_vel messages since boot
    uint32_t wifi_drops;       // times the Wi-Fi keepalive found the link down
    int32_t wheel_status;      // WHEEL_STATUS_*
} net_diag_counters_t;

extern net_diag_counters_t net_diag;

// "tel 1" on the diagnostic port: the main loop prints one "#T" line per wheel-control step.
extern bool net_diag_telemetry;

static inline void net_diag_max(uint32_t *slot, uint32_t value) {
    if (value > *slot) {
        *slot = value;
    }
}

void net_diag_init_console(void);   // right after stdio_init_all(): start keeping printf output
bool net_diag_init_server(void);    // once Wi-Fi is up: open the TCP port; false if that fails
void net_diag_poll(void);           // every main-loop pass: commands, status line, send text

#pragma once
// bench_web: a tiny HTTP server for the bench page (Claude-written).
//   GET /                      the control page (page.html, built into the firmware)
//   GET /api/status?since=N    status JSON, with event messages from index N on
//   GET /api/cmd?c=<command>   runs one command, e.g. /api/cmd?c=jog%2010
// Call bench_web_init() once after Wi-Fi is connected. Everything runs in lwIP
// callbacks, so the main loop does not need to poll it.

#include <stdbool.h>
#include <stdint.h>

bool bench_web_init(uint16_t port);
uint32_t bench_web_requests(void);

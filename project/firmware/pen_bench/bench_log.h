#pragma once
// bench_log: a small ring of event messages (Claude-written).
// Any context may add a message, including the step timer. The main loop
// prints new messages to USB serial, and the web page fetches them.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BLOG_SIZE 32        // messages kept
#define BLOG_LENGTH 96      // characters per message, including the terminator

void blog(const char *format, ...) __attribute__((format(printf, 1, 2)));
uint32_t blog_count(void);                              // messages added since boot
bool blog_get(uint32_t index, char *out, size_t size);  // false if overwritten or not yet added

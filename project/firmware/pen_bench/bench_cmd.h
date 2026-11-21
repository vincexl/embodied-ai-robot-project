#pragma once
// bench_cmd: the text commands of the bench firmware, shared by USB serial and
// the web page, and the status report as JSON (Claude-written).

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Runs one command line such as "jog 10". Writes a one-line reply.
// Returns false when the command was refused or not understood.
bool bench_command(const char *line, char *reply, size_t size);

// Status as JSON, with the event messages from index `since` on.
size_t bench_status_json(char *out, size_t size, uint32_t since);

extern const char BENCH_HELP[];

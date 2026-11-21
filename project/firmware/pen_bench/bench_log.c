// bench_log.c: event ring for the bench firmware (Claude-written).
#include "bench_log.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "hardware/sync.h"

static char ring[BLOG_SIZE][BLOG_LENGTH];
static uint32_t count;

void blog(const char *format, ...) {
    char text[BLOG_LENGTH];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof text, format, args);
    va_end(args);

    uint32_t irq = save_and_disable_interrupts();
    memcpy(ring[count % BLOG_SIZE], text, BLOG_LENGTH);
    count++;
    restore_interrupts(irq);
}

uint32_t blog_count(void) {
    uint32_t irq = save_and_disable_interrupts();
    uint32_t n = count;
    restore_interrupts(irq);
    return n;
}

bool blog_get(uint32_t index, char *out, size_t size) {
    bool ok = false;
    uint32_t irq = save_and_disable_interrupts();
    if (index < count && count - index <= BLOG_SIZE) {
        strncpy(out, ring[index % BLOG_SIZE], size - 1);
        out[size - 1] = '\0';
        ok = true;
    }
    restore_interrupts(irq);
    return ok;
}

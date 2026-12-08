#include "encoders.h"

#include <stdbool.h>

#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

// The motors are mirror-mounted, so their raw counts have opposite signs. On the
// course robot the RIGHT encoder counts DOWN when the robot drives forward, so it
// is flipped and both wheels count up for forward motion (tested on the robot).
// If the bench test in the guide shows a wheel counting the wrong way, flip its sign.
#define LEFT_SIGN (+1)
#define RIGHT_SIGN (-1)

// Decoder at power-on. The repaired x4 decoder is needed for the all-metal gear motors
// fitted 2026-11-29 (see encoder_decode.h); "encmode 0 0" on the diagnostic port switches
// back to plain x4 for a comparison.
#define ENCODER_DEFAULT_MODE ENCODER_MODE_REPAIRED

typedef struct {
    uint pin_a;
    uint pin_b;
    encoder_decode_t dec;    // counts and decoder state (encoder_decode.h)
} encoder_t;

static encoder_t left_enc = {.pin_a = ENCODER_LEFT_A_PIN, .pin_b = ENCODER_LEFT_B_PIN};
static encoder_t right_enc = {.pin_a = ENCODER_RIGHT_A_PIN, .pin_b = ENCODER_RIGHT_B_PIN};

static uint8_t read_state(const encoder_t *enc) {
    return (uint8_t) ((gpio_get(enc->pin_a) << 1) | gpio_get(enc->pin_b));
}

// Runs on every rising AND falling edge of all four encoder pins.
// events can hold both edges: the pin rose and fell before this interrupt ran.
static void encoder_irq(uint gpio, uint32_t events) {
    uint32_t edges = ((events & GPIO_IRQ_EDGE_RISE) ? 1u : 0u) + ((events & GPIO_IRQ_EDGE_FALL) ? 1u : 0u);
    encoder_t *enc;
    bool pin_is_a;
    if (gpio == ENCODER_LEFT_A_PIN) {
        enc = &left_enc;
        pin_is_a = true;
    } else if (gpio == ENCODER_LEFT_B_PIN) {
        enc = &left_enc;
        pin_is_a = false;
    } else if (gpio == ENCODER_RIGHT_A_PIN) {
        enc = &right_enc;
        pin_is_a = true;
    } else if (gpio == ENCODER_RIGHT_B_PIN) {
        enc = &right_enc;
        pin_is_a = false;
    } else {
        return;
    }
    encoder_decode_update(&enc->dec, read_state(enc), time_us_32(), pin_is_a, edges);
}

static void setup_pin(uint pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
}

void encoders_init(void) {
    const uint pins[] = {ENCODER_LEFT_A_PIN, ENCODER_LEFT_B_PIN,
                         ENCODER_RIGHT_A_PIN, ENCODER_RIGHT_B_PIN};
    for (int i = 0; i < 4; i++) {
        setup_pin(pins[i]);
    }
    encoder_decode_init(&left_enc.dec, read_state(&left_enc), ENCODER_DEFAULT_MODE);
    encoder_decode_init(&right_enc.dec, read_state(&right_enc), ENCODER_DEFAULT_MODE);
    left_enc.dec.drive = LEFT_SIGN;
    right_enc.dec.drive = RIGHT_SIGN;

    const uint32_t edges = GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL;
    gpio_set_irq_enabled_with_callback(pins[0], edges, true, &encoder_irq);
    for (int i = 1; i < 4; i++) {
        gpio_set_irq_enabled(pins[i], edges, true);
    }
}

void encoders_read(int32_t *left, int32_t *right) {
    // Pause interrupts briefly so both counts come from the same instant
    uint32_t irq_state = save_and_disable_interrupts();
    int32_t l = left_enc.dec.count;
    int32_t r = right_enc.dec.count;
    restore_interrupts(irq_state);
    *left = LEFT_SIGN * l;
    *right = RIGHT_SIGN * r;
}

uint32_t encoders_error_count(void) {
    return left_enc.dec.errors + right_enc.dec.errors;
}

// ----- Decoder choice and diagnostics (Claude-written, 2026-11-29) -----

void encoders_set_mode(int left_mode, int right_mode) {
    uint32_t irq_state = save_and_disable_interrupts();
    if (left_mode >= 0 && left_mode < ENCODER_MODE_COUNT) {
        left_enc.dec.mode = (uint8_t) left_mode;
    }
    if (right_mode >= 0 && right_mode < ENCODER_MODE_COUNT) {
        right_enc.dec.mode = (uint8_t) right_mode;
    }
    restore_interrupts(irq_state);
}

void encoders_get_mode(int *left_mode, int *right_mode) {
    *left_mode = left_enc.dec.mode;
    *right_mode = right_enc.dec.mode;
}

void encoders_set_drive(int left_direction, int right_direction) {
    uint32_t irq_state = save_and_disable_interrupts();
    left_enc.dec.driven = left_direction != 0;
    if (left_direction != 0) {
        left_enc.dec.drive = (int8_t) (LEFT_SIGN * (left_direction > 0 ? 1 : -1));
    }
    right_enc.dec.driven = right_direction != 0;
    if (right_direction != 0) {
        right_enc.dec.drive = (int8_t) (RIGHT_SIGN * (right_direction > 0 ? 1 : -1));
    }
    restore_interrupts(irq_state);
}

void encoders_debug(uint32_t edges[4], int32_t quad[2], uint32_t repairs[4]) {
    uint32_t irq_state = save_and_disable_interrupts();
    edges[0] = left_enc.dec.edges[0];
    edges[1] = left_enc.dec.edges[1];
    edges[2] = right_enc.dec.edges[0];
    edges[3] = right_enc.dec.edges[1];
    quad[0] = LEFT_SIGN * left_enc.dec.quad;
    quad[1] = RIGHT_SIGN * right_enc.dec.quad;
    repairs[0] = left_enc.dec.repaired;
    repairs[1] = left_enc.dec.missing;
    repairs[2] = right_enc.dec.repaired;
    repairs[3] = right_enc.dec.missing;
    restore_interrupts(irq_state);
}

// The capture reads GPIO 8 to 11 in one go, so the four pins must be exactly those.
_Static_assert(ENCODER_RIGHT_A_PIN == 8 && ENCODER_RIGHT_B_PIN == 9 &&
               ENCODER_LEFT_A_PIN == 10 && ENCODER_LEFT_B_PIN == 11,
               "encoders_capture() expects the encoder pins on GPIO 8 to 11");

uint32_t encoders_capture(uint32_t *out, uint32_t max, uint32_t duration_us) {
    if (max == 0) {
        return 0;
    }
    uint32_t start = time_us_32();
    uint32_t last = (gpio_get_all() >> 8) & 0xFu;
    uint32_t n = 0;
    out[n++] = last;                       // time 0: the pins as they were at the start
    while (n < max) {
        uint32_t t = time_us_32() - start;
        if (t >= duration_us) {
            break;
        }
        uint32_t pins = (gpio_get_all() >> 8) & 0xFu;
        if (pins != last) {
            out[n++] = (t << 4) | pins;
            last = pins;
        }
    }
    return n;
}

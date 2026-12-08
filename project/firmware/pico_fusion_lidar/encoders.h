#ifndef ENCODERS_H
#define ENCODERS_H

#include <stdint.h>

#include "encoder_decode.h"   // the decoder itself and the ENCODER_MODE_* values

// Course robot wiring
#define ENCODER_LEFT_A_PIN 10   // motor A (left) encoder A, as-built wiring
#define ENCODER_LEFT_B_PIN 11
#define ENCODER_RIGHT_A_PIN 8    // motor B (right) encoder A
#define ENCODER_RIGHT_B_PIN 9

// Counts per wheel turn with x4 decoding: 12 PPR x 90 gear ratio x 4 edges.
// Checked against the lidar for the all-metal gear motors fitted 2026-11-29: unchanged.
#define ENCODER_COUNTS_PER_REV 4320

// Start counting edges on both channels of both encoders.
void encoders_init(void);

// Total counts since power-on. Both wheels count UP when the robot drives forward.
void encoders_read(int32_t *left, int32_t *right);

// Number of impossible transitions seen (both A and B changed at once), both encoders.
// Should stay at or near 0; a growing number means missed edges or noise.
uint32_t encoders_error_count(void);

// ----- Decoder choice and diagnostics (Claude-written, 2026-11-29) -----
// The counts come from the repaired x4 decoder by default (ENCODER_MODE_REPAIRED, see
// encoder_decode.h for why). The other modes are for comparing on the diagnostic port.

// Decoder per wheel, ENCODER_MODE_*. A value out of range keeps that wheel's decoder.
void encoders_set_mode(int left_mode, int right_mode);
void encoders_get_mode(int *left_mode, int *right_mode);

// The direction each wheel is driven: +1 forward, -1 backward, 0 = not driven (setpoint 0).
// The wheel controller calls this every step. The repair rules only add steps to a driven
// wheel, in that direction.
void encoders_set_drive(int left_direction, int right_direction);

// edges: edges seen on each pin since power-on, in the order left A, left B, right A, right B
// (a healthy encoder has the same number on A and B). quad: the plain x4 counts, kept
// whatever the mode, forward positive, left then right. repairs: left rule 1, left rule 2,
// right rule 1, right rule 2 (times a pulse did not advance the x4 count; times the other
// channel's pulse was missing).
void encoders_debug(uint32_t edges[4], int32_t quad[2], uint32_t repairs[4]);

// Record every change of the four encoder pins for duration_us (at most max entries; blocks
// the caller for that long). Each entry is (microseconds since the start << 4) | pins, with
// pins bit 3 = left B, bit 2 = left A, bit 1 = right B, bit 0 = right A. The first entry is
// the pins at time 0. Returns the number of entries.
uint32_t encoders_capture(uint32_t *out, uint32_t max, uint32_t duration_us);

#endif

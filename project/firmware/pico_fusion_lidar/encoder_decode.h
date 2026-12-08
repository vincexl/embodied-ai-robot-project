#ifndef ENCODER_DECODE_H
#define ENCODER_DECODE_H

// The decoding of one hall encoder's two channels, free of hardware calls so that the same
// code runs in the Pico's interrupt (encoders.c) and can be compiled on a PC.
// Claude-written, 2026-11-29.
//
// Why there is more than plain quadrature here. The all-metal gear motors fitted on
// 2026-11-29 have encoders whose channels are low for only 23 to 42 % of a cycle (a clean
// encoder gives 50 %), so the low pulses of A and B overlap by only 6 to 15 % of a cycle.
// x4 quadrature takes the direction from that overlap. A cycle without it reads
// A low, A high, B low, B high: +1 -1 -1 +1, no net count and no error. The same happens when
// one channel's pulse is missing. In one session (2026-11-29 22:18 to 22:44) x4 lost 13 to
// 31 % of the right wheel's counts at 0.10 to 0.15 m/s, with few impossible transitions; the
// speed loop then over-drove that wheel and the car curved. Its trigger is not known and the
// pins were not recorded in that state. With healthy signals x4 on the Pico is exact
// (checked against the pulses in eight 100 ms captures), and the rules below stay silent.
//
// ENCODER_MODE_REPAIRED keeps the x4 count and adds two rules, both only while the wheel is
// driven (its speed setpoint is not zero) and both in the driven direction:
//   1. A low pulse ended and the other channel is at the level it had when the pulse began:
//      the pulse's two x4 steps cancelled. Add 2 steps.
//   2. A channel completed two low pulses, less than ENCODER_GAP_MAX_US apart, with no pulse
//      on the other channel in between: the other channel missed one. Add 2 steps.
// Pulses shorter than ENCODER_PULSE_MIN_US are noise (the motor PWM couples spikes of under
// a microsecond into the lines) and are left out of both rules. A wheel rocked by hand, or
// rocking at rest, is not driven, so it is counted by plain quadrature as before.
// The rules were tested on a PC with made-up signals with a known answer, random pulse
// shapes and recorded captures. They are a safeguard: they have not met the failure of
// 2026-11-29 on the car.

#include <stdbool.h>
#include <stdint.h>

enum {
    ENCODER_MODE_QUADRATURE = 0,   // x4: direction from the order of the A and B edges
    ENCODER_MODE_ALL_EDGES = 1,    // diagnostics: every edge of A and B is one step, driven direction
    ENCODER_MODE_A_EDGES = 2,      // diagnostics: every edge of A is two steps, driven direction
    ENCODER_MODE_B_EDGES = 3,      // diagnostics: every edge of B is two steps, driven direction
    ENCODER_MODE_REPAIRED = 4,     // x4 plus the two repair rules above
    ENCODER_MODE_COUNT
};

#define ENCODER_PULSE_MIN_US 30u       // shorter low pulses are noise
#define ENCODER_PULSE_MAX_US 20000u    // rule 1 only for pulses up to this long
#define ENCODER_GAP_MAX_US 3000u       // rule 2 only when the same channel's pulses are this close

typedef struct {
    uint8_t state;             // 2*A + B at the last update
    uint8_t mode;              // ENCODER_MODE_*
    int8_t drive;              // raw direction the wheel is driven: +1 or -1
    bool driven;               // the wheel's speed setpoint is not zero
    int32_t count;             // counts for the controller and odometry (raw sign)
    int32_t quad;              // plain x4 count, kept whatever the mode (raw sign)
    uint32_t edges[2];         // edge events seen per channel: [0] A, [1] B
    uint32_t errors;           // both channels changed at once
    uint32_t repaired;         // times rule 1 applied (also counted in mode 0, without adding steps)
    uint32_t missing;          // times rule 2 applied
    // per channel, [0] A and [1] B
    uint32_t t_fall[2];        // when its low pulse began (microseconds)
    uint32_t t_rise[2];        // when its last counted low pulse ended
    uint8_t other_at_fall[2];  // the other channel's level when its low pulse began
    bool seen_other[2];        // the other channel completed a pulse since this one's last
    bool have_fall[2];         // the beginning of the pulse in progress was seen
    bool have_rise[2];         // t_rise is valid
} encoder_decode_t;

// Index = 4 * previous state + new state, state = 2*A + B.
// +1 / -1 = one step, 0 = no change or both channels changed (an impossible jump).
static const int8_t ENCODER_QDEC[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0,
};

static inline void encoder_decode_init(encoder_decode_t *e, uint8_t state, uint8_t mode) {
    *e = (encoder_decode_t) {0};
    e->state = state;
    e->mode = mode;
    e->drive = 1;
    e->seen_other[0] = e->seen_other[1] = true;
}

// One update, from the interrupt of one pin. now: 2*A + B read after the edge. t_us: time.
// pin_is_a: which pin raised the interrupt. edge_events: edges that interrupt reports (2 when
// the pin rose and fell before the interrupt ran).
static inline void encoder_decode_update(encoder_decode_t *e, uint8_t now, uint32_t t_us,
                                         bool pin_is_a, uint32_t edge_events) {
    uint8_t changed = (uint8_t) (now ^ e->state);
    int8_t step = ENCODER_QDEC[(uint8_t) ((e->state << 2) | now)];
    if (changed == 3u) {
        e->errors++;
    }
    e->quad += step;
    e->state = now;
    e->edges[pin_is_a ? 0 : 1] += edge_events;

    switch (e->mode) {
    case ENCODER_MODE_ALL_EDGES:
        e->count += e->drive * (int32_t) edge_events;
        return;
    case ENCODER_MODE_A_EDGES:
        if (pin_is_a) {
            e->count += e->drive * 2 * (int32_t) edge_events;
        }
        return;
    case ENCODER_MODE_B_EDGES:
        if (!pin_is_a) {
            e->count += e->drive * 2 * (int32_t) edge_events;
        }
        return;
    default:
        break;
    }
    e->count += step;

    // The two repair rules. Mode 0 runs them too but only counts how often they would apply.
    bool add = e->mode == ENCODER_MODE_REPAIRED;
    for (int c = 0; c < 2; c++) {
        uint8_t mask = c == 0 ? 2u : 1u;
        if ((changed & mask) == 0u) {
            continue;
        }
        int o = 1 - c;
        uint8_t level_other = (now & (c == 0 ? 1u : 2u)) != 0u ? 1u : 0u;
        if ((now & mask) == 0u) {                 // this channel fell: a low pulse begins
            e->t_fall[c] = t_us;
            e->other_at_fall[c] = level_other;
            e->have_fall[c] = true;
            continue;
        }
        // This channel rose: its low pulse ended. If its beginning was not seen (the pulse
        // was under way at power-on), its width and rule 1 cannot be judged.
        bool whole = e->have_fall[c];
        uint32_t width = t_us - e->t_fall[c];
        e->have_fall[c] = false;
        if (whole && width < ENCODER_PULSE_MIN_US) {
            continue;                             // a noise spike, not a pulse
        }
        if (e->driven) {
            if (whole && width <= ENCODER_PULSE_MAX_US && level_other == e->other_at_fall[c]) {
                e->repaired++;                    // rule 1: this pulse's two steps cancelled
                if (add) {
                    e->count += 2 * e->drive;
                }
            }
            if (!e->seen_other[c] && e->have_rise[c] && t_us - e->t_rise[c] <= ENCODER_GAP_MAX_US) {
                e->missing++;                     // rule 2: the other channel missed a pulse
                if (add) {
                    e->count += 2 * e->drive;
                }
            }
        }
        e->seen_other[c] = false;
        e->seen_other[o] = true;
        e->t_rise[c] = t_us;
        e->have_rise[c] = true;
    }
}

#endif

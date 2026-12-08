// pen_config.h: pen-lift stage settings (format of pen-lift-integration-companion.html,
// values from the pen_bench tests, 2026-11-20).
#ifndef PEN_CONFIG_H
#define PEN_CONFIG_H

#define PEN_BEAM_BLOCKED_LEVEL    1        // GP19 with the beam blocked (KS0487), measured on the bench
#define PEN_STEPS_PER_MM          6.67f    // k = (360 / 18) steps/rev / 3 mm/rev (section 3.2)
#define PEN_STROKE_STEPS          320      // N_stroke = 48 mm x k
#define PEN_HOME_LIMIT_STEPS      352      // 1.1 x N_stroke: homing gives up after this
#define PEN_ESCAPE_STEPS          15       // homing from a blocked start: step up this far to see which end
// Pen up is the top edge of the limiter window: position 0. Pen down is the
// bottom edge plus PEN_PRESS_STEPS. Both edges are found with the sensor.
#define PEN_SPAN_STEPS            60       // N_span, measured on the bench (window 9.00 mm)
#define PEN_DOWN_SEARCH_STEPS     70       // N_span + 10: pen-down faults if no bottom edge
#define PEN_PRESS_STEPS           0        // stop at the bottom edge; set N_touch + 1 after the paper test
// Pen-down by depth (2026-11-30). 0 = the original way: go down to the bottom edge, then
// PEN_PRESS_STEPS more. A value above 0 = stop that many full steps below the top edge,
// counted, without looking for the bottom edge. Needed when the pen meets the paper before
// the stage meets its bottom edge: the edge is then never found and pen-down ends in a fault.
// /pico/pen/cmd can change it while running (PEN_CMD_DEPTH_BASE + n).
#define PEN_DOWN_DEPTH_STEPS      0
#define PEN_UP_SEARCH_STEPS       70       // N_span + N_press + 10: pen-up faults if no top edge
#define PEN_STEP_RATE_HZ          100      // chosen on the bench, with 1/16 stepping
#define PEN_MICROSTEPS            16       // 1/16 stepping, chosen on the bench
#define PEN_RUN_DUTY_PERCENT      100      // PWM on GP6/GP7 while moving (section 3.1)
#define PEN_COILS_OFF_WHEN_IDLE   0        // PLACEHOLDER: hold until the no-power test is done
#define PEN_HOLD_DUTY_PERCENT     30       // PLACEHOLDER: holding current between moves
#define PEN_WATCHDOG_MS           2000     // lift if no pen-down command for this long (section 4.4)

#define PEN_CONFIG_COMPLETE       1        // span, level and rate measured; press and holding still open

#endif

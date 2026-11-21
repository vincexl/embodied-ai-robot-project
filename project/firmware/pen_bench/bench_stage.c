// bench_stage.c: pen-lift stage driver for the bench firmware.
// Claude-written (2026-11-19; reworked 2026-11-20 for the photo interrupter that
// rides on the carriage). Not the graded pen_stage.c: no watchdog, no ROS, and
// every move is started by a person at the bench page or serial port.
//
// A repeating timer runs at the step rate times the microsteps per step. Each
// full step is split into `micro` smaller moves (sine/cosine microstepping,
// below); the state machine itself still thinks in full steps and only runs
// once a full step is complete. Everything that moves the carriage
// happens inside that timer callback, as a small state machine. The command
// functions only set up a job, with interrupts disabled for a few
// microseconds, so they are safe to call from the main loop and from the
// lwIP callbacks of the web server.
//
// The sensor: a Keyestudio KS0487 photo interrupter on the carriage. A fixed
// range limiter has a window as long as the pen's travel, so the beam is clear
// in between and blocked at both ends. Both ends read the same, so the firmware
// tells them apart by position and by the direction it was moving:
//   - An edge is where the beam goes from clear to blocked. It is confirmed
//     with the carriage standing still (debounce readings in a row).
//   - Each edge is always approached from inside the window: the top edge
//     moving up, the bottom edge moving down. A carriage that starts blocked
//     first steps out of the block, back into the window.
//   - When the firmware does not know which end it is at (power-up, or after a
//     fault), it tries stepping up first, because stepping up never pushes the
//     pen into the paper. If the beam clears, it was at the bottom; if not, it
//     is at the top, and it steps down out of the block instead.
//
// Pins (Fritzing sketch and section 2 of the companion guide):
//   GP2..GP5  AIN1, AIN2, BIN1, BIN2     GP6/GP7  PWMA/PWMB (PWM slice 3)
//   GP22      STBY                        GP19     photo interrupter S

#include "bench_stage.h"

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "pico/time.h"

#include "bench_log.h"
#include "bench_config.h"   // pen_config.h: starting values; every one can be changed at run time

#define IN_FIRST_PIN 2
#define IN_MASK (0xFu << IN_FIRST_PIN)
#define STBY_PIN 22
#define PWMA_PIN 6
#define PWMB_PIN 7
#define SENSOR_PIN 19

#define PWM_WRAP 999                // duty in steps of 0.1 %
#define PWM_FREQUENCY_HZ 20000      // above hearing

#define MAX_RATE_HZ 1000
#define MAX_TICK_HZ 20000           // step rate x microsteps
#define E_PER_STEP 16                // electrical units per full step (1/16 step each)
#define E_PER_CYCLE (4 * E_PER_STEP) // four full steps = one electrical cycle
#define SOFT_LIMIT (PEN_STROKE_STEPS - 3)   // never drive into the bottom end stop
#define ESCAPE_STEPS 15             // unknown end: step up this far to see if the beam clears
#define RELEASE_LIMIT_STEPS 20      // stepping down out of the top block must clear within this:
                                    // 3 mm, so even a sensor stuck at "blocked" cannot reach the paper
#define RELEASE_EXTRA_STEPS 10      // then go this much further, to approach the edge from inside
#define UP_MARGIN_STEPS 10          // up: fault if no top edge this far past position 0
#define DOWN_MARGIN_STEPS 10        // down: fault if no bottom edge this far past `span`
#define MAX_PRESS_STEPS 20          // press: at most 3 mm past the bottom edge
#define ENERGIZE_MS 50              // coils on, before the first step, so the rotor lines up
#define SETTLE_MS 60                // coils on after the last step, before the idle mode

#define UP (-1)
#define DOWN (+1)

// Microstepping. The electrical angle is theta = (electrical + 8) x 360 / 64 degrees,
// so electrical = 0, 16, 32, 48 are the four full-step rows (45, 135, 225, 315 degrees:
// both coils on, rows 0b0101, 0b0110, 0b1010, 0b1001 of the full-step table). Coil A
// gets duty |cos theta| and coil B |sin theta|, with the IN pins giving the sign. The
// 20 kHz PWM is far faster than the coils' L/R time, and the TB6612FNG short-brakes
// the coil while PWM is low, so the coil current follows the duty at these low speeds.
// Bits in pin order: bit0 AIN1, bit1 AIN2, bit2 BIN1, bit3 BIN2.
static int16_t COS1000[E_PER_CYCLE];   // cos(theta) x 1000, filled in stage_init

typedef enum { PH_MOVE, PH_LEAVE, PH_EXTRA, PH_SEEK, PH_CONFIRM, PH_DWELL, PH_SETTLE } phase_t;
typedef enum { EDGE_TOP, EDGE_BOTTOM } edge_t;
typedef enum { THEN_SEEK, THEN_PRESSED } extra_next_t;

static const char *const PHASE_NAMES[] = {
    "moving", "stepping out of the block", "moving clear", "seeking the edge",
    "confirming the edge", "waiting", "settling"
};

static struct {
    // settings
    int32_t rate_hz, run_percent, hold_percent, debounce, span, press, micro;
    idle_mode_t idle;
    int level;
    bool invert;
    // where the carriage is
    int32_t position;       // steps from the top edge; reset to 0 there
    int32_t electrical;     // rotor angle in 1/16 steps; never reset, so a re-zero cannot jerk it
    int32_t e_target;       // where the current full step ends
    bool homed;
    bool energized;
    // the current job
    stage_job_t job;
    phase_t phase, confirm_return;
    edge_t goal, next_goal;
    extra_next_t extra_next;
    int dir;                // UP or DOWN, for leave, extra and seek
    bool stuck_means_top;   // leave: still blocked at the limit means "at the top end"
    bool armed;             // move: the beam has been clear, so a block is an edge
    int32_t target, start, limit, count, wait, pre_ticks;
    int32_t cycle_total, cycle_done, dwell_ticks;
    // results
    stage_errors_t top, bottom;
    uint32_t steps_total;
    char fault[80];
} S;

static repeating_timer_t step_timer;

// ---------- outputs ----------
static void set_levels(uint a, uint b) {     // 0..PWM_WRAP + 1 (= always on)
    uint slice = pwm_gpio_to_slice_num(PWMA_PIN);
    pwm_set_chan_level(slice, pwm_gpio_to_channel(PWMA_PIN), a);
    pwm_set_chan_level(slice, pwm_gpio_to_channel(PWMB_PIN), b);
}

// Coil currents for the present electrical angle, scaled to `percent`.
static void apply_output(int32_t percent) {
    int idx = S.electrical & (E_PER_CYCLE - 1);
    int32_t ca = COS1000[idx];
    int32_t sb = COS1000[(idx - E_PER_STEP) & (E_PER_CYCLE - 1)];   // sin = cos(theta - 90)
    uint32_t pins = (ca >= 0 ? 0b0001u : 0b0010u) | (sb >= 0 ? 0b0100u : 0b1000u);
    uint full = (uint) (percent * (PWM_WRAP + 1) / 100);
    if (S.micro == 1) {
        set_levels(full, full);     // classic full steps: both coils at the full duty
    } else {
        set_levels((uint) (full * (uint) abs(ca) / 1000), (uint) (full * (uint) abs(sb) / 1000));
    }
    gpio_put_masked(IN_MASK, pins << IN_FIRST_PIN);
}

static void coils_off(void) {
    gpio_put(STBY_PIN, 0);
    gpio_put_masked(IN_MASK, 0);
    set_levels(0, 0);
    S.energized = false;
}

static void energize(void) {
    apply_output(S.run_percent);
    gpio_put(STBY_PIN, 1);
    S.energized = true;
}

static void apply_idle(void) {
    switch (S.idle) {
    case IDLE_HOLD:     // the present rotor angle, at the holding duty
        apply_output(S.hold_percent);
        gpio_put(STBY_PIN, 1);
        S.energized = false;
        break;
    case IDLE_BRAKE:    // IN1 = IN2 = H on both channels: both coils shorted
        gpio_put_masked(IN_MASK, IN_MASK);
        gpio_put(STBY_PIN, 1);
        S.energized = false;
        break;
    default:
        coils_off();
        break;
    }
}

// Move the rotor one microstep toward the end of the current full step.
// Returns false when the full step is already complete.
static bool advance_micro(void) {
    int32_t d = S.e_target - S.electrical;
    if (d == 0) {
        return false;
    }
    int32_t inc = E_PER_STEP / S.micro;
    S.electrical += d > 0 ? (d < inc ? d : inc) : (-d < inc ? d : -inc);
    apply_output(S.run_percent);
    return true;
}

// Start one full step. The position counts it at once; the rotor gets there over
// the next `micro` timer ticks.
static void step(int direction) {
    S.e_target += (S.invert ? -direction : direction) * E_PER_STEP;
    S.position += direction;
    S.steps_total++;
    advance_micro();
}

static bool sensor_blocked(void) {
    return (int) gpio_get(SENSOR_PIN) == S.level;
}

// ---------- job helpers (called with interrupts off, or from the timer) ----------
static int32_t tick_hz(void) {
    return S.rate_hz * S.micro;
}

static int32_t ticks_for_ms(int32_t ms) {
    int32_t ticks = (int32_t) ((int64_t) ms * tick_hz() / 1000);
    return ticks < 1 ? 1 : ticks;
}

// Positions at or below this count as "at the top end" when the beam is blocked.
static int32_t middle(void) {
    return S.span > 0 ? S.span / 2 : UP_MARGIN_STEPS;
}

static int32_t move_limit(void) {
    int32_t limit = S.span > 0 ? S.span + MAX_PRESS_STEPS : SOFT_LIMIT;
    return limit < SOFT_LIMIT ? limit : SOFT_LIMIT;
}

static void end_job(void) {
    S.phase = PH_SETTLE;
    S.wait = ticks_for_ms(SETTLE_MS);
}

static void fail(const char *reason) {
    snprintf(S.fault, sizeof S.fault, "%s", reason);
    S.job = JOB_NONE;
    S.homed = false;
    coils_off();
    blog("FAULT at position %ld: %s", (long) S.position, reason);
}

static void record(stage_errors_t *e, int32_t error) {
    e->last = error;
    if (abs(error) > e->max) {
        e->max = abs(error);
    }
    e->history[e->count % STAGE_HISTORY] = error;
    e->count++;
}

static void start_seek(edge_t goal) {
    S.goal = goal;
    S.phase = PH_SEEK;
    S.start = S.position;
    if (goal == EDGE_TOP) {
        S.dir = UP;
        S.limit = (S.homed && S.job != JOB_HOME) ? -UP_MARGIN_STEPS
                                                 : S.position - PEN_HOME_LIMIT_STEPS;
    } else {
        S.dir = DOWN;
        S.limit = S.span > 0 ? S.span + DOWN_MARGIN_STEPS : SOFT_LIMIT;
        if (S.limit > SOFT_LIMIT) {
            S.limit = SOFT_LIMIT;
        }
    }
}

static void start_leave(int dir, int32_t limit, bool stuck_means_top) {
    S.phase = PH_LEAVE;
    S.dir = dir;
    S.limit = limit;
    S.start = S.position;
    S.count = 0;
    S.stuck_means_top = stuck_means_top;
}

static void start_extra(int dir, int32_t steps, extra_next_t next) {
    S.phase = PH_EXTRA;
    S.dir = dir;
    S.limit = steps;
    S.count = 0;
    S.extra_next = next;
}

// Head for an edge from wherever the carriage is.
static void go_to_edge(edge_t goal, bool blocked) {
    S.goal = goal;
    if (!blocked) {
        start_seek(goal);
    } else if (!S.homed || S.job == JOB_HOME) {
        start_leave(UP, ESCAPE_STEPS, true);            // which end? try up first
    } else if (S.position <= middle()) {
        start_leave(DOWN, RELEASE_LIMIT_STEPS, false);  // at the top end
    } else {
        start_leave(UP, S.press + ESCAPE_STEPS, false); // at the bottom end
    }
}

// The beam is clear again after stepping out of a block.
static void left_block(void) {
    int goal_dir = S.goal == EDGE_TOP ? UP : DOWN;
    if (S.dir == goal_dir) {
        start_seek(S.goal);         // came off the far end: head straight for the goal
    } else {
        // came off the goal edge itself: go a little further in, then come back to it
        start_extra(S.dir, RELEASE_EXTRA_STEPS, THEN_SEEK);
    }
}

static void pressed(void) {
    if (S.job == JOB_CYCLE) {
        S.phase = PH_DWELL;
        S.wait = S.dwell_ticks;
        S.next_goal = EDGE_TOP;
    } else {
        blog("pen down at position %ld", (long) S.position);
        end_job();
    }
}

// An edge is confirmed while seeking it.
static void edge_found(void) {
    if (S.goal == EDGE_TOP) {
        int32_t error = S.position;
        bool was_homed = S.homed;
        S.position = 0;
        S.homed = true;
        if (was_homed) {
            record(&S.top, error);
        }
        if (S.job == JOB_CYCLE) {
            S.cycle_done++;
            blog("cycle %ld/%ld: top edge at %+ld, bottom edge at %+ld steps from expected",
                 (long) S.cycle_done, (long) S.cycle_total, (long) error, (long) S.bottom.last);
            if (S.cycle_done >= S.cycle_total) {
                blog("cycle test done: largest error top %ld, bottom %ld steps over %ld cycles",
                     (long) S.top.max, (long) S.bottom.max, (long) S.cycle_done);
                end_job();
            } else {
                S.phase = PH_DWELL;
                S.wait = S.dwell_ticks;
                S.next_goal = EDGE_BOTTOM;
            }
            return;
        }
        if (was_homed) {
            blog("top edge at %+ld steps from the expected 0; position set to 0", (long) error);
        } else {
            blog("homed: top edge found, position set to 0");
        }
        end_job();
        return;
    }

    int32_t edge = S.position;
    if (S.span == 0) {
        S.span = edge;
        blog("bottom edge at %ld steps (%.2f mm): learned as the span",
             (long) edge, (double) (edge / PEN_STEPS_PER_MM));
    } else {
        record(&S.bottom, edge - S.span);
        if (S.job != JOB_CYCLE) {
            blog("bottom edge at %ld steps, %+ld from the span", (long) edge, (long) (edge - S.span));
        }
    }
    if (S.press > 0) {
        start_extra(DOWN, S.press, THEN_PRESSED);
    } else {
        pressed();
    }
}

// A jog or go-to ran into an edge.
static void move_hit_edge(void) {
    bool down = S.target > S.position;
    if (down && S.homed && S.span == 0) {
        S.span = S.position;
        blog("bottom edge at %ld steps: learned as the span; stopped", (long) S.position);
    } else {
        blog("beam blocked at position %ld: %s edge, stopped", (long) S.position,
             down ? "bottom" : "top");
    }
    end_job();
}

static void confirm(phase_t back) {
    S.confirm_return = back;
    S.phase = PH_CONFIRM;
    S.count = 1;
    if (S.debounce <= 1) {
        if (back == PH_MOVE) {
            move_hit_edge();
        } else {
            edge_found();
        }
    }
}

// ---------- the step timer ----------
static bool on_tick(repeating_timer_t *rt) {
    (void) rt;
    if (S.job == JOB_NONE) {
        return true;
    }
    if (S.pre_ticks > 0) {          // coils on before the first step
        if (!S.energized) {
            energize();
        }
        S.pre_ticks--;
        return true;
    }
    if (advance_micro()) {          // still inside a full step
        return true;
    }
    bool blocked = sensor_blocked();
    char reason[80];

    switch (S.phase) {
    case PH_MOVE:
        if (S.position == S.target) {
            blog("at position %ld", (long) S.position);
            end_job();
        } else if (blocked && S.armed) {
            confirm(PH_MOVE);
        } else {
            if (!blocked) {
                S.armed = true;
            }
            step(S.target > S.position ? DOWN : UP);
        }
        break;

    case PH_LEAVE:                  // step until the beam stays clear
        if (blocked) {
            S.count = 0;
        } else if (++S.count >= S.debounce) {
            left_block();
            break;
        }
        if (abs(S.position - S.start) >= S.limit) {
            if (S.stuck_means_top) {
                blog("still blocked after %ld steps up: at the top end; stepping down out of it",
                     (long) S.limit);
                start_leave(DOWN, RELEASE_LIMIT_STEPS, false);
                break;
            }
            snprintf(reason, sizeof reason,
                     "still blocked after %ld steps %s: check level and limiter",
                     (long) S.limit, S.dir == UP ? "up" : "down");
            fail(reason);
            break;
        }
        step(S.dir);
        break;

    case PH_EXTRA:
        if (S.count++ >= S.limit) {
            if (S.extra_next == THEN_SEEK) {
                start_seek(S.goal);
            } else {
                pressed();
            }
            break;
        }
        step(S.dir);
        break;

    case PH_SEEK:
        if (blocked) {
            confirm(PH_SEEK);
        } else if (S.dir == UP ? S.position <= S.limit : S.position >= S.limit) {
            snprintf(reason, sizeof reason,
                     "no %s edge after %ld steps %s: check wiring, level, span",
                     S.goal == EDGE_TOP ? "top" : "bottom", (long) abs(S.position - S.start),
                     S.dir == UP ? "up" : "down");
            fail(reason);
        } else {
            step(S.dir);
        }
        break;

    case PH_CONFIRM:                // stand still and read the sensor again
        if (!blocked) {
            S.phase = S.confirm_return;   // a flicker: keep going
            S.count = 0;
        } else if (++S.count >= S.debounce) {
            if (S.confirm_return == PH_MOVE) {
                move_hit_edge();
            } else {
                edge_found();
            }
        }
        break;

    case PH_DWELL:
        if (--S.wait <= 0) {
            go_to_edge(S.next_goal, blocked);
        }
        break;

    case PH_SETTLE:
        if (--S.wait <= 0) {
            apply_idle();
            S.job = JOB_NONE;
        }
        break;
    }
    return true;
}

static void restart_timer(void) {
    cancel_repeating_timer(&step_timer);
    add_repeating_timer_us(-(int64_t) (1000000 / tick_hz()), on_tick, NULL, &step_timer);
}

// ---------- commands ----------
#define LOCK() uint32_t irq_ = save_and_disable_interrupts()
#define UNLOCK() restore_interrupts(irq_)

// Caller holds the lock.
static const char *begin(stage_job_t job) {
    if (S.job != JOB_NONE) {
        return "busy: wait for the current move, or press Stop";
    }
    if (S.fault[0] != '\0' && job != JOB_HOME) {
        return "fault set: home the stage, or clear the fault first";
    }
    S.job = job;
    S.count = 0;
    S.pre_ticks = ticks_for_ms(ENERGIZE_MS);
    return NULL;
}

void stage_init(void) {
    uint32_t outputs = IN_MASK | (1u << STBY_PIN);
    gpio_init_mask(outputs);
    gpio_set_dir_out_masked(outputs);
    gpio_put_masked(outputs, 0);

    gpio_init(SENSOR_PIN);
    gpio_set_dir(SENSOR_PIN, GPIO_IN);
    // KS0487 on 3V3: S is high when the limiter blocks the beam (measured) and low
    // when it is clear. The pull-down only matters if S comes loose: GP19 then
    // reads 0 (clear), and a seek stops with a fault at its step limit instead of
    // taking the loose wire for an edge. (RP2350 erratum E9 can make a floating pin
    // with pull-down stick near 2 V, so the short RELEASE_LIMIT_STEPS is the backstop.)
    gpio_pull_down(SENSOR_PIN);

    gpio_set_function(PWMA_PIN, GPIO_FUNC_PWM);
    gpio_set_function(PWMB_PIN, GPIO_FUNC_PWM);
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv(&config,
                          (float) clock_get_hz(clk_sys) / (PWM_FREQUENCY_HZ * (PWM_WRAP + 1)));
    pwm_config_set_wrap(&config, PWM_WRAP);
    pwm_init(pwm_gpio_to_slice_num(PWMA_PIN), &config, true);
    set_levels(0, 0);

    for (int i = 0; i < E_PER_CYCLE; i++) {
        COS1000[i] = (int16_t) lroundf(1000.0f * cosf((float) (i + E_PER_STEP / 2) * 6.2831853f / E_PER_CYCLE));
    }
    S.micro = PEN_MICROSTEPS;
    S.rate_hz = PEN_STEP_RATE_HZ;
    S.run_percent = PEN_RUN_DUTY_PERCENT;
    S.hold_percent = PEN_HOLD_DUTY_PERCENT;
    S.span = PEN_SPAN_STEPS > 0 && PEN_SPAN_STEPS < SOFT_LIMIT ? PEN_SPAN_STEPS : 0;
    S.press = PEN_PRESS_STEPS >= 0 && PEN_PRESS_STEPS <= MAX_PRESS_STEPS ? PEN_PRESS_STEPS : 0;
    S.level = PEN_BEAM_BLOCKED_LEVEL;
    S.debounce = 3;
    S.idle = IDLE_OFF;              // cold coils until you choose otherwise
    S.job = JOB_NONE;
    coils_off();

    add_repeating_timer_us(-(int64_t) (1000000 / tick_hz()), on_tick, NULL, &step_timer);
}

// Caller holds the lock.
static void start_move(int32_t to) {
    S.phase = PH_MOVE;
    S.target = to;
    S.armed = !sensor_blocked();    // starting at an edge: it may step out of the block
}

const char *stage_jog(int32_t steps) {
    if (steps == 0) {
        return "a jog of 0 steps does nothing";
    }
    if (abs(steps) > PEN_STROKE_STEPS) {
        return "one jog is limited to the length of the slide";
    }
    const char *refused = NULL;
    int32_t from, to;
    LOCK();
    from = S.position;
    to = S.position + steps;
    if (S.homed && to < 0) {
        refused = "position 0 is the top edge: the stage cannot go higher";
    } else if (S.homed && to > move_limit()) {
        refused = S.span > 0 ? "more than 20 steps past the bottom edge"
                             : "that would leave the slide";
    } else if (!S.homed && sensor_blocked() && abs(steps) > ESCAPE_STEPS) {
        refused = "not homed and at an end: jog at most 15 steps, or press Home";
    } else {
        refused = begin(JOB_MOVE);
    }
    if (!refused) {
        start_move(to);
    }
    UNLOCK();
    if (!refused) {
        blog("jog %+ld: %ld -> %ld%s", (long) steps, (long) from, (long) to,
             S.homed ? "" : " (not homed: positions are relative)");
    }
    return refused;
}

const char *stage_goto(int32_t position) {
    const char *refused = NULL;
    LOCK();
    if (!S.homed) {
        refused = "not homed: press Home first";
    } else if (position < 0 || position > move_limit()) {
        refused = "outside the travel";
    } else {
        refused = begin(JOB_MOVE);
    }
    if (!refused) {
        start_move(position);
    }
    UNLOCK();
    if (!refused) {
        blog("go to %ld", (long) position);
    }
    return refused;
}

const char *stage_home(void) {
    const char *refused;
    bool blocked = false;
    LOCK();
    refused = begin(JOB_HOME);
    if (!refused) {
        S.fault[0] = '\0';
        blocked = sensor_blocked();
        go_to_edge(EDGE_TOP, blocked);
    }
    UNLOCK();
    if (!refused) {
        blog(blocked ? "home: beam blocked at an end; stepping up to see which end"
                     : "home: seeking the top edge");
    }
    return refused;
}

const char *stage_up(void) {
    const char *refused;
    LOCK();
    if (!S.homed) {
        UNLOCK();
        return stage_home();
    }
    refused = begin(JOB_UP);
    if (!refused) {
        go_to_edge(EDGE_TOP, sensor_blocked());
    }
    UNLOCK();
    if (!refused) {
        blog("up: seeking the top edge");
    }
    return refused;
}

const char *stage_down(void) {
    const char *refused;
    LOCK();
    refused = S.homed ? begin(JOB_DOWN) : "not homed: press Home first";
    if (!refused) {
        go_to_edge(EDGE_BOTTOM, sensor_blocked());
    }
    UNLOCK();
    if (!refused) {
        blog("down: seeking the bottom edge");
    }
    return refused;
}

const char *stage_cycle(int32_t count, int32_t dwell_ms) {
    if (count < 1 || count > 500) {
        return "count must be 1 to 500";
    }
    if (dwell_ms < 0 || dwell_ms > 10000) {
        return "dwell must be 0 to 10000 ms";
    }
    const char *refused;
    LOCK();
    refused = S.homed ? begin(JOB_CYCLE) : "not homed: press Home first";
    if (!refused) {
        S.cycle_total = count;
        S.cycle_done = 0;
        S.dwell_ticks = ticks_for_ms(dwell_ms);
        memset(&S.top, 0, sizeof S.top);
        memset(&S.bottom, 0, sizeof S.bottom);
        go_to_edge(EDGE_BOTTOM, sensor_blocked());
    }
    UNLOCK();
    if (!refused) {
        blog("cycle test: %ld x (down to the bottom edge, wait %ld ms, up to the top edge)",
             (long) count, (long) dwell_ms);
    }
    return refused;
}

void stage_stop(void) {
    bool stopped = false;
    int32_t at;
    LOCK();
    if (S.job != JOB_NONE) {
        S.job = JOB_NONE;
        apply_idle();
        stopped = true;
    }
    at = S.position;
    UNLOCK();
    if (stopped) {
        blog("stopped at position %ld", (long) at);
    }
}

void stage_clear_fault(void) {
    LOCK();
    S.fault[0] = '\0';
    UNLOCK();
    blog("fault cleared; the stage is not homed");
}

// ---------- settings ----------
const char *stage_set_rate(int32_t hz) {
    if (hz < 1 || hz > MAX_RATE_HZ) {
        return "rate must be 1 to 1000 steps/s";
    }
    if (hz * S.micro > MAX_TICK_HZ) {
        return "rate x microsteps must stay under 20000: use fewer microsteps";
    }
    LOCK();
    S.rate_hz = hz;
    UNLOCK();
    restart_timer();
    blog("step rate %ld steps/s", (long) hz);
    return NULL;
}

const char *stage_set_run(int32_t percent) {
    if (percent < 0 || percent > 100) {
        return "duty must be 0 to 100 %";
    }
    LOCK();
    S.run_percent = percent;
    if (S.energized) {
        apply_output(percent);
    }
    UNLOCK();
    blog("run duty %ld %%", (long) percent);
    return NULL;
}

const char *stage_set_hold(int32_t percent) {
    if (percent < 0 || percent > 100) {
        return "duty must be 0 to 100 %";
    }
    LOCK();
    S.hold_percent = percent;
    if (S.job == JOB_NONE && S.idle == IDLE_HOLD) {
        apply_output(percent);
    }
    UNLOCK();
    blog("hold duty %ld %%", (long) percent);
    return NULL;
}

const char *stage_set_idle(idle_mode_t mode) {
    LOCK();
    S.idle = mode;
    if (S.job == JOB_NONE) {
        apply_idle();
    }
    UNLOCK();
    blog("idle mode: %s", stage_idle_name(mode));
    return NULL;
}

const char *stage_set_level(int32_t level) {
    if (level != 0 && level != 1) {
        return "level must be 0 or 1";
    }
    LOCK();
    S.level = (int) level;
    S.homed = false;                // the edges mean something else now
    UNLOCK();
    blog("GP19 = %ld means blocked; not homed until you home again", (long) level);
    return NULL;
}

const char *stage_set_debounce(int32_t reads) {
    if (reads < 1 || reads > 20) {
        return "debounce must be 1 to 20 readings";
    }
    LOCK();
    S.debounce = reads;
    UNLOCK();
    blog("debounce: %ld readings in a row", (long) reads);
    return NULL;
}

const char *stage_set_invert(int32_t invert) {
    const char *refused = NULL;
    LOCK();
    if (S.job != JOB_NONE) {
        refused = "stop the stage before changing the direction";
    } else {
        S.invert = invert != 0;
        S.homed = false;
    }
    UNLOCK();
    if (!refused) {
        blog("direction %s; not homed until you home again", invert ? "inverted" : "normal");
    }
    return refused;
}

const char *stage_set_micro(int32_t micro) {
    if (micro != 1 && micro != 2 && micro != 4 && micro != 8 && micro != 16) {
        return "microsteps must be 1, 2, 4, 8 or 16";
    }
    const char *refused = NULL;
    LOCK();
    if (S.job != JOB_NONE) {
        refused = "stop the stage before changing the microsteps";
    } else if (S.rate_hz * micro > MAX_TICK_HZ) {
        refused = "rate x microsteps must stay under 20000: lower the rate first";
    } else {
        S.micro = micro;
    }
    UNLOCK();
    if (refused) {
        return refused;
    }
    restart_timer();
    blog(micro == 1 ? "full steps" : "%ld microsteps per step", (long) micro);
    return NULL;
}

const char *stage_set_span(int32_t steps) {
    if (steps < 0 || steps > SOFT_LIMIT) {
        return "span must be 0 (learn it) up to the stroke";
    }
    LOCK();
    S.span = steps;
    memset(&S.bottom, 0, sizeof S.bottom);
    UNLOCK();
    if (steps == 0) {
        blog("span cleared: the next Down learns it");
    } else {
        blog("span %ld steps (%.2f mm)", (long) steps, (double) (steps / PEN_STEPS_PER_MM));
    }
    return NULL;
}

const char *stage_set_press(int32_t steps) {
    if (steps < 0 || steps > MAX_PRESS_STEPS) {
        return "press must be 0 to 20 steps";
    }
    LOCK();
    S.press = steps;
    UNLOCK();
    blog("press: %ld steps past the bottom edge", (long) steps);
    return NULL;
}

// ---------- status ----------
static void copy_errors(stage_errors_t *out, const stage_errors_t *in) {
    out->last = in->last;
    out->max = in->max;
    out->count = in->count;
    int32_t n = in->count < STAGE_HISTORY ? in->count : STAGE_HISTORY;
    for (int32_t i = 0; i < n; i++) {
        out->history[i] = in->history[(in->count - n + i) % STAGE_HISTORY];
    }
    out->history_length = n;
}

void stage_status(stage_status_t *out) {
    LOCK();
    out->job = S.job;
    out->phase = S.job == JOB_NONE ? "idle" : (S.pre_ticks > 0 ? "coils on" : PHASE_NAMES[S.phase]);
    out->homed = S.homed;
    out->position = S.position;
    out->target = S.target;
    out->sensor_raw = (int) gpio_get(SENSOR_PIN);
    out->blocked = out->sensor_raw == S.level;
    out->rate_hz = S.rate_hz;
    out->run_percent = S.run_percent;
    out->hold_percent = S.hold_percent;
    out->debounce = S.debounce;
    out->span = S.span;
    out->press = S.press;
    out->micro = S.micro;
    out->idle = S.idle;
    out->level = S.level;
    out->invert = S.invert;
    out->cycle_done = S.cycle_done;
    out->cycle_total = S.cycle_total;
    copy_errors(&out->top, &S.top);
    copy_errors(&out->bottom, &S.bottom);
    out->steps_total = S.steps_total;
    memcpy(out->fault, S.fault, sizeof out->fault);
    UNLOCK();
}

const char *stage_job_name(stage_job_t job) {
    static const char *const names[] = {"none", "move", "home", "up", "down", "cycle"};
    return names[job];
}

const char *stage_idle_name(idle_mode_t mode) {
    static const char *const names[] = {"off", "hold", "brake"};
    return names[mode];
}

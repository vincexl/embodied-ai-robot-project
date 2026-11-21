// pen_stage.c: the pen-lift stage on motor driver no. 2 (Claude-written, 2026-11-20,
// ported from the pen_bench firmware's bench_stage.c, which was tested on the bench).
//
// How it works
//   - A repeating hardware timer runs at PEN_STEP_RATE_HZ x PEN_MICROSTEPS. Every
//     tick moves the rotor one microstep; once a full step is complete, a small
//     state machine reads the photo interrupter and decides the next full step.
//     The main loop never waits for the pen.
//   - Microstepping: coil A gets duty |cos theta| and coil B |sin theta|, with the
//     IN pins giving the sign. Full steps (PEN_MICROSTEPS 1) were jerky on the bench.
//   - Both edges of the limiter window read the same (beam blocked). Each edge is
//     approached from inside the window and confirmed with the carriage standing
//     still. A carriage that starts blocked first steps out of the block; when the
//     firmware does not know which end it is at, it steps UP first, because that
//     never pushes the pen into the paper.
//   - Commands come from the /pico/pen/cmd callback and may replace the job in
//     progress (an "up" always wins). The shared state is changed only with
//     interrupts off, so the timer never sees a half-written job.
//   - Watchdog: while the pen is down (or going down), the host resends "down"
//     every second. If nothing arrives for PEN_WATCHDOG_MS, the pen goes up. The
//     check runs in the step timer, so it still works when the main loop is stuck.
//   - Stepping down out of a block is the one move made without the sensor
//     confirming anything, so it draws on a budget of RELEASE_LIMIT_STEPS that only
//     refills when the top edge is found. Retries after a fault cannot add up and
//     walk the pen toward the paper.
//   - Messages from the timer go into a small ring; pen_stage_poll() prints them,
//     because printf does not belong in an interrupt.

#include "pen_stage.h"

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "pico/time.h"

#include "pen_config.h"

// ---------- settings with defaults (override them in pen_config.h) ----------
#ifndef PEN_MICROSTEPS
#define PEN_MICROSTEPS 16           // 1, 2, 4, 8 or 16; 16 chosen on the bench (100 steps/s)
#endif
#ifndef PEN_INVERT_DIRECTION
#define PEN_INVERT_DIRECTION 0      // 1 if the bench page needed "Direction: inverted"
#endif
#ifndef PEN_DEBOUNCE_READS
#define PEN_DEBOUNCE_READS 3        // readings in a row, standing still, that confirm an edge
#endif
#ifndef PEN_EDGE_TOLERANCE_STEPS
#define PEN_EDGE_TOLERANCE_STEPS 2  // an edge further off than this is logged as lost steps
#endif

// ---------- pins (section 2 of the companion guide) ----------
#define PEN_IN_FIRST_PIN 2          // GP2..GP5 = AIN1, AIN2, BIN1, BIN2
// Bit mask selecting the four IN pins, GP2..GP5. In the SDK's masked GPIO calls, bit n of a
// 32-bit value stands for pin GPn, so a mask is the set of pins a call may touch.
//   0xFu            = 0b0000...0000_1111   bits 0..3 set (four pins in a row); the u makes it
//                                          unsigned, so shifting never hits the sign bit
//   << 2            = 0b0000...0011_1100   moved up to start at bit 2
//   PEN_IN_MASK     = 0x3C                 bits 2, 3, 4, 5 = GP2 (AIN1), GP3 (AIN2), GP4 (BIN1),
//                                          GP5 (BIN2)
// gpio_put_masked(PEN_IN_MASK, value) changes only those four pins, all in the same register
// write, so the two coils never see a mix of old and new directions; every other pin keeps
// its level. The value must use the same bit positions, hence "pins << PEN_IN_FIRST_PIN"
// in apply_output.
#define PEN_IN_MASK (0xFu << PEN_IN_FIRST_PIN)
#define PEN_STBY_PIN 22
#define PEN_PWMA_PIN 6              // GP6/GP7 = PWM slice 3, channels A and B
#define PEN_PWMB_PIN 7
#define PEN_SENSOR_PIN 19           // KS0487 S: PEN_BEAM_BLOCKED_LEVEL at either edge

#define PWM_WRAP 999                // duty in steps of 0.1 %
#define PWM_FREQUENCY_HZ 20000      // above hearing, far above the coils' L/R rate

#define E_PER_STEP 16               // electrical units per full step (1/16 step each)
#define E_PER_CYCLE (4 * E_PER_STEP) // 4 full steps = one 360-degree electrical cycle = 64 units.
                                    // A power of two, so "& (E_PER_CYCLE - 1)" is a cheap modulo
                                    // that also wraps negative angles correctly.
#define RELEASE_LIMIT_STEPS 20      // stepping down out of the top block must clear within
                                    // 3 mm, so a sensor stuck at "blocked" cannot reach the paper
#define RELEASE_EXTRA_STEPS 10      // then go this much further, to approach the edge from inside
#define ENERGIZE_MS 50              // coils on before the first step, so the rotor lines up
#define SETTLE_MS 60                // coils on after the last step, before the idle mode

#define WATCHDOG_US ((uint64_t) PEN_WATCHDOG_MS * 1000)

#define UP (-1)                     // position counts down toward the top edge (0)
#define DOWN (+1)                   // and up toward the paper

// The timer fires once per microstep, so its rate is step rate x microsteps. Above 20 kHz
// a tick (50 us) would be shorter than the work done in on_tick, and the timer would fall behind.
#if PEN_STEP_RATE_HZ * PEN_MICROSTEPS > 20000
#error "PEN_STEP_RATE_HZ x PEN_MICROSTEPS must stay at or below 20000 timer ticks per second"
#endif

typedef enum { JOB_NONE, JOB_HOME, JOB_UP, JOB_DOWN } job_t;
// Phases of a job, in the order they can happen:
//   PH_LEAVE   step out of a blocked beam until it reads clear
//   PH_EXTRA   a fixed number of extra steps (past an edge, or the press into the paper)
//   PH_SEEK    step toward the goal edge until the beam is blocked
//   PH_CONFIRM stand still and re-read the sensor to rule out a flicker
//   PH_SETTLE  keep the coils on briefly, then drop to the idle mode and end the job
typedef enum { PH_LEAVE, PH_EXTRA, PH_SEEK, PH_CONFIRM, PH_SETTLE } phase_t;
typedef enum { EDGE_TOP, EDGE_BOTTOM } edge_t;
typedef enum { THEN_SEEK, THEN_PRESSED } extra_next_t;  // what PH_EXTRA does when it finishes

static int16_t COS1000[E_PER_CYCLE];    // cos(theta) x 1000, filled in pen_stage_init
static repeating_timer_t step_timer;

// Shared with the timer callback: change only with interrupts off.
static struct {
    int32_t position;       // full steps from the top edge; reset to 0 there
    int32_t electrical;     // rotor angle in 1/16 steps; never reset, so a re-zero cannot jerk it
    int32_t e_target;       // where the current full step ends
    bool homed;
    bool energized;
    bool pen_down;          // the last finished move was a pen-down
    bool fault;
    job_t job;
    phase_t phase;
    edge_t goal;
    extra_next_t extra_next;
    int dir;                // UP or DOWN, for leave, extra and seek
    bool stuck_means_top;   // leave: still blocked at the limit means "at the top end"
    int32_t start;          // position where the current phase began
    int32_t limit;          // meaning depends on the phase: LEAVE = max distance from start,
                            // EXTRA = number of steps, SEEK = absolute position to give up at
    int32_t count;          // LEAVE: clear reads in a row; EXTRA: steps taken; CONFIRM: blocked reads
    int32_t wait;           // SETTLE: ticks left
    int32_t pre_ticks;      // ticks left to energize the coils before the first step
    int32_t release_budget; // down steps still allowed while leaving a block; refilled to
                            // RELEASE_LIMIT_STEPS only when the top edge is found, which
                            // proves the sensor can read clear. Faults do not refill it.
    uint64_t last_down_us;  // time_us_64() of the last "down" command, for the watchdog
} S;

// LOCK declares a local irq_, so use it at most once per block and pair it with UNLOCK.
// Turning interrupts off is enough here because only core 0 touches S; it would not
// protect S from the second core.
#define LOCK() uint32_t irq_ = save_and_disable_interrupts()
#define UNLOCK() restore_interrupts(irq_)

// ---------- messages: written anywhere, printed by pen_stage_poll ----------
#define LOG_SIZE 8
#define LOG_LENGTH 96
static char log_ring[LOG_SIZE][LOG_LENGTH];
// Two free-running counters: the slot is the counter % LOG_SIZE, and written - printed is the
// number of unprinted messages. Unsigned subtraction keeps that right after the counters wrap.
// volatile because the timer interrupt increments log_written behind the main loop's back.
static volatile uint32_t log_written;
static uint32_t log_printed;

static void pen_log(const char *format, ...) {
    char text[LOG_LENGTH];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof text, format, args);     // truncates long messages to fit the slot
    va_end(args);
    // Formatting above runs with interrupts on; only the copy into the ring is locked, so
    // the timer cannot claim the same slot while it is half written.
    uint32_t irq = save_and_disable_interrupts();
    char *slot = log_ring[log_written % LOG_SIZE];
    for (int i = 0; i < LOG_LENGTH; i++) {
        slot[i] = text[i];
    }
    log_written++;
    restore_interrupts(irq);
}

// ---------- outputs ----------
static void set_levels(uint a, uint b) {
    uint slice = pwm_gpio_to_slice_num(PEN_PWMA_PIN);
    pwm_set_chan_level(slice, pwm_gpio_to_channel(PEN_PWMA_PIN), a);
    pwm_set_chan_level(slice, pwm_gpio_to_channel(PEN_PWMB_PIN), b);
}

// Coil currents for the present electrical angle, scaled to `percent`.
// theta = (electrical + 8) x 360 / 64 degrees, so electrical = 0, 16, 32, 48 are
// the four full-step rows (both coils on) of section 4.1 of the companion guide.
static void apply_output(int32_t percent) {
    int idx = S.electrical & (E_PER_CYCLE - 1);
    int32_t ca = COS1000[idx];
    int32_t sb = COS1000[(idx - E_PER_STEP) & (E_PER_CYCLE - 1)];   // sin = cos(theta - 90)
    // Current direction per coil: bits 0..3 are AIN1, AIN2, BIN1, BIN2. IN1 high drives the
    // coil one way, IN2 high the other way; the PWM duty sets how much current flows.
    uint32_t pins = (ca >= 0 ? 0b0001u : 0b0010u) | (sb >= 0 ? 0b0100u : 0b1000u);
    uint full = (uint) (percent * (PWM_WRAP + 1) / 100);    // PWM level for `percent` duty
#if PEN_MICROSTEPS == 1
    // Full steps: both coils at full current, only the direction changes. The casts silence
    // unused-variable warnings, since ca and sb are needed above for the signs only.
    (void) ca;
    (void) sb;
    set_levels(full, full);
#else
    // Microsteps: scale each coil by |cos| or |sin| (the table holds them x 1000).
    set_levels((uint) (full * (uint) abs(ca) / 1000), (uint) (full * (uint) abs(sb) / 1000));
#endif
    gpio_put_masked(PEN_IN_MASK, pins << PEN_IN_FIRST_PIN);
}

static void coils_off(void) {
    gpio_put(PEN_STBY_PIN, 0);      // STBY low puts the whole driver to sleep
    gpio_put_masked(PEN_IN_MASK, 0);
    set_levels(0, 0);
    S.energized = false;
}

static void energize(void) {
    apply_output(PEN_RUN_DUTY_PERCENT);
    gpio_put(PEN_STBY_PIN, 1);
    S.energized = true;
}

static void apply_idle(void) {
#if PEN_COILS_OFF_WHEN_IDLE
    coils_off();
#else
    apply_output(PEN_HOLD_DUTY_PERCENT);    // hold the present rotor angle gently
    gpio_put(PEN_STBY_PIN, 1);
    // Still powered, but at hold current: false makes the next job switch to run current
    // and wait ENERGIZE_MS before its first step.
    S.energized = false;
#endif
}

// Move the rotor one microstep toward the end of the current full step.
// Returns false when the full step is already complete.
static bool advance_micro(void) {
    int32_t d = S.e_target - S.electrical;
    if (d == 0) {
        return false;
    }
    const int32_t inc = E_PER_STEP / PEN_MICROSTEPS;   // electrical units per microstep
    // Move by inc toward the target, or by the remainder if that is less: the sign of d
    // gives the direction, and the rotor never overshoots e_target.
    S.electrical += d > 0 ? (d < inc ? d : inc) : (-d < inc ? d : -inc);
    apply_output(PEN_RUN_DUTY_PERCENT);
    return true;
}

// Start one full step: the position counts it at once, the rotor gets there over
// the next PEN_MICROSTEPS ticks.
static void step(int direction) {
    // The inversion applies only to the rotor: position always counts in pen terms
    // (UP toward 0), whichever way the motor happens to be wired.
    S.e_target += (PEN_INVERT_DIRECTION ? -direction : direction) * E_PER_STEP;
    S.position += direction;
    advance_micro();                // the first microstep happens on this tick
}

static bool sensor_blocked(void) {
    return (int) gpio_get(PEN_SENSOR_PIN) == PEN_BEAM_BLOCKED_LEVEL;
}

// ---------- job helpers (called with interrupts off, or from the timer) ----------
// Convert a delay to timer ticks (64-bit to avoid overflow); at least 1, so a wait always
// lasts one tick.
static int32_t ticks_for_ms(int32_t ms) {
    int32_t ticks = (int32_t) ((int64_t) ms * PEN_STEP_RATE_HZ * PEN_MICROSTEPS / 1000);
    return ticks < 1 ? 1 : ticks;
}

// Blocked at or above this position (that is, nearer 0) means "at the top end".
// The 10 is a fallback for when the span has not been measured yet.
static int32_t middle(void) {
    return PEN_SPAN_STEPS > 0 ? PEN_SPAN_STEPS / 2 : 10;
}

static void end_job(void) {
    S.phase = PH_SETTLE;
    S.wait = ticks_for_ms(SETTLE_MS);
}

static void fail(const char *reason) {
    S.fault = true;
    S.job = JOB_NONE;
    S.homed = false;
    S.pen_down = false;
    coils_off();
    pen_log("pen FAULT at position %ld: %s", (long) S.position, reason);
}

static void start_seek(edge_t goal) {
    S.goal = goal;
    S.phase = PH_SEEK;
    S.start = S.position;
    // limit is an absolute position here: the seek fails if it gets that far without an edge.
    if (goal == EDGE_TOP) {
        S.dir = UP;
        // Homing does not trust the position, so it allows the full stroke and more.
        S.limit = S.position - (S.job == JOB_HOME ? PEN_HOME_LIMIT_STEPS : PEN_UP_SEARCH_STEPS);
    } else {
        S.dir = DOWN;
        // Measured from the top edge (0), and kept 3 steps short of the end of the stroke.
        S.limit = PEN_DOWN_SEARCH_STEPS < PEN_STROKE_STEPS - 3 ? PEN_DOWN_SEARCH_STEPS
                                                               : PEN_STROKE_STEPS - 3;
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

// Head for an edge from wherever the carriage is. If the beam is blocked, the carriage
// sits on one of the two edges and must step off it first; which way depends on what
// the firmware knows about the position.
static void go_to_edge(edge_t goal, bool blocked) {
    S.goal = goal;
    if (!blocked) {
        start_seek(goal);
    } else if (!S.homed || S.job == JOB_HOME) {
        start_leave(UP, PEN_ESCAPE_STEPS, true);                // which end? try up first
    } else if (S.position <= middle()) {
        start_leave(DOWN, RELEASE_LIMIT_STEPS, false);          // at the top end
    } else {
        start_leave(UP, PEN_PRESS_STEPS + PEN_ESCAPE_STEPS, false); // at the bottom end,
                                                                    // possibly pressed past it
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
    S.pen_down = true;
    pen_log("pen down at position %ld", (long) S.position);
    end_job();
}

// An edge is confirmed while seeking it.
static void edge_found(void) {
    if (S.goal == EDGE_TOP) {
        int32_t error = S.position;     // the top edge should be at 0, so this is the drift
        bool was_homed = S.homed;
        S.position = 0;
        S.homed = true;
        S.pen_down = false;
        S.release_budget = RELEASE_LIMIT_STEPS;  // the sensor just went clear -> blocked
        if (!was_homed || S.job == JOB_HOME) {
            pen_log("pen homed: top edge found, position set to 0");
        } else if (abs(error) > PEN_EDGE_TOLERANCE_STEPS) {
            pen_log("pen up: top edge %+ld steps from 0: steps were lost", (long) error);
        } else {
            pen_log("pen up (top edge %+ld)", (long) error);
        }
        end_job();
        return;
    }
    int32_t error = S.position - PEN_SPAN_STEPS;
    if (abs(error) > PEN_EDGE_TOLERANCE_STEPS) {
        pen_log("bottom edge at %ld, %+ld from PEN_SPAN_STEPS: steps lost, or the span changed",
                (long) S.position, (long) error);
    }
    if (PEN_PRESS_STEPS > 0) {
        start_extra(DOWN, PEN_PRESS_STEPS, THEN_PRESSED);
    } else {
        pressed();
    }
}

static bool down_or_going(void) {
    return S.job == JOB_DOWN || (S.job == JOB_NONE && S.pen_down);
}

static const char *request_up(void);

// ---------- the step timer ----------
// Runs in interrupt context once per microstep. The state machine below runs only on
// ticks where no full step is in progress, so the sensor is read with the rotor at a
// full-step position. Returning true keeps the timer repeating.
static bool on_tick(repeating_timer_t *rt) {
    (void) rt;
    // Watchdog first, on every tick: it must not depend on the main loop running.
    // Unsigned 64-bit microseconds do not wrap in the life of the robot.
    if (down_or_going() && time_us_64() - S.last_down_us > WATCHDOG_US) {
        pen_log("pen watchdog: no down command for %d ms, lifting", PEN_WATCHDOG_MS);
        request_up();
    }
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
    char reason[64];

    switch (S.phase) {
    case PH_LEAVE:                  // step until the beam stays clear
        // Keeps stepping while it counts: "clear" must hold for PEN_DEBOUNCE_READS full
        // steps in a row, and any blocked read starts the count over.
        if (blocked) {
            S.count = 0;
        } else if (++S.count >= PEN_DEBOUNCE_READS) {
            left_block();
            break;
        }
        if (abs(S.position - S.start) >= S.limit) {
            if (S.stuck_means_top) {
                // Stepping up from below the bottom edge would have re-entered the clear
                // window by now, so the carriage must be above the top edge.
                pen_log("pen: still blocked after %ld steps up, so at the top end", (long) S.limit);
                start_leave(DOWN, RELEASE_LIMIT_STEPS, false);
                break;
            }
            snprintf(reason, sizeof reason, "still blocked after %ld steps %s",
                     (long) S.limit, S.dir == UP ? "up" : "down");
            fail(reason);
            break;
        }
        if (S.dir == DOWN) {
            // A sensor stuck at "blocked" looks exactly like "above the top edge", so
            // every one of these steps is unconfirmed. The budget caps them in total,
            // across faults and retries, not just per attempt.
            if (S.release_budget <= 0) {
                fail("down-step budget used up: sensor may be stuck at blocked");
                break;
            }
            S.release_budget--;
        }
        step(S.dir);
        break;

    case PH_EXTRA:                  // exactly S.limit steps, no sensor checks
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
            S.phase = PH_CONFIRM;   // stop stepping; this read counts as the first of the confirm
            S.count = 1;
            if (PEN_DEBOUNCE_READS <= 1) {
                edge_found();
            }
        } else if (S.dir == UP ? S.position <= S.limit : S.position >= S.limit) {  // reached limit
            snprintf(reason, sizeof reason, "no %s edge after %ld steps",
                     S.goal == EDGE_TOP ? "top" : "bottom", (long) abs(S.position - S.start));
            fail(reason);
        } else {
            step(S.dir);
        }
        break;

    case PH_CONFIRM:                // stand still and read the sensor again
        // No step is started here, so every tick (not every full step) reads the sensor:
        // the confirm takes PEN_DEBOUNCE_READS microstep periods.
        if (!blocked) {
            S.phase = PH_SEEK;      // a flicker: keep going
        } else if (++S.count >= PEN_DEBOUNCE_READS) {
            edge_found();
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

// Caller holds the lock. Replaces any job in progress.
static void start_job(job_t job, edge_t goal) {
    S.job = job;
    S.count = 0;
    S.pre_ticks = S.energized ? 0 : ticks_for_ms(ENERGIZE_MS);  // a job replacing a moving one
                                                                // skips the wait
    go_to_edge(goal, sensor_blocked());
}

// Caller holds the lock, or is the timer. Shared by the "up" command and the watchdog.
// Returns a message to log, or NULL.
static const char *request_up(void) {
    if (S.job == JOB_HOME || S.job == JOB_UP) {
        return NULL;                // already going up
    }
    if (S.fault || !S.homed) {
        S.fault = false;            // up is always safe: home, which goes up first
        start_job(JOB_HOME, EDGE_TOP);
        return "pen: up while not homed, homing";
    }
    if (S.job == JOB_NONE && !S.pen_down) {
        return NULL;                // already up
    }
    start_job(JOB_UP, EDGE_TOP);
    return NULL;
}

// ---------- public interface ----------
void pen_stage_init(void) {
    uint32_t outputs = PEN_IN_MASK | (1u << PEN_STBY_PIN);
    gpio_init_mask(outputs);
    gpio_set_dir_out_masked(outputs);
    gpio_put_masked(outputs, 0);

    gpio_init(PEN_SENSOR_PIN);
    gpio_set_dir(PEN_SENSOR_PIN, GPIO_IN);
    // The KS0487 drives S high when the beam is blocked. The pull-down makes a loose
    // S wire read "clear", so a search ends in a fault instead of a false edge.
    gpio_pull_down(PEN_SENSOR_PIN);

    gpio_set_function(PEN_PWMA_PIN, GPIO_FUNC_PWM);
    gpio_set_function(PEN_PWMB_PIN, GPIO_FUNC_PWM);
    pwm_config config = pwm_get_default_config();
    // PWM frequency = clk_sys / (clkdiv x (wrap + 1)), so solve for clkdiv
    // (150 MHz / (20 kHz x 1000) = 7.5 at the RP2350's default clock).
    pwm_config_set_clkdiv(&config,
                          (float) clock_get_hz(clk_sys) / (PWM_FREQUENCY_HZ * (PWM_WRAP + 1)));
    pwm_config_set_wrap(&config, PWM_WRAP);
    pwm_init(pwm_gpio_to_slice_num(PEN_PWMA_PIN), &config, true);
    set_levels(0, 0);

    // One cos value per electrical unit (6.2831853 = 2 pi). The half-step offset puts the
    // full-step positions at 45, 135, 225 and 315 degrees, where both coils carry the same
    // current (|cos| = |sin| = 0.707), as in classic two-phase full stepping.
    for (int i = 0; i < E_PER_CYCLE; i++) {
        COS1000[i] = (int16_t) lroundf(
            1000.0f * cosf((float) (i + E_PER_STEP / 2) * 6.2831853f / E_PER_CYCLE));
    }
    coils_off();
    S.release_budget = RELEASE_LIMIT_STEPS;
    // A negative period makes the SDK space the calls from start to start, so the step
    // rate does not drift by however long on_tick takes.
    add_repeating_timer_us(-(int64_t) (1000000 / (PEN_STEP_RATE_HZ * PEN_MICROSTEPS)),
                           on_tick, NULL, &step_timer);

    LOCK();
    start_job(JOB_HOME, EDGE_TOP);
    UNLOCK();
    pen_log("pen: homing (%d microsteps, %d steps/s)", PEN_MICROSTEPS, PEN_STEP_RATE_HZ);
}

void pen_stage_command(int32_t cmd) {
    const char *note = NULL;
    LOCK();
    switch (cmd) {
    case PEN_CMD_HOME:
        S.fault = false;
        S.pen_down = false;
        start_job(JOB_HOME, EDGE_TOP);
        note = "pen: homing";
        break;

    case PEN_CMD_DOWN:
        S.last_down_us = time_us_64();  // also the watchdog keep-alive
        if (!PEN_CONFIG_COMPLETE) {
            note = "pen: down refused, PEN_CONFIG_COMPLETE is 0";
        } else if (S.fault || !S.homed || S.job == JOB_HOME) {
            note = "pen: down refused, not homed (send 2 to home)";
        } else if (S.job == JOB_DOWN || (S.job == JOB_NONE && S.pen_down)) {
            // already down or on its way: only the keep-alive
        } else {
            start_job(JOB_DOWN, EDGE_BOTTOM);
        }
        break;

    case PEN_CMD_UP:
        note = request_up();
        break;

    default:
        note = "pen: unknown command (0 up, 1 down, 2 home)";
        break;
    }
    UNLOCK();
    if (note) {
        pen_log("%s", note);
    }
}

void pen_stage_poll(void) {
    char text[LOG_LENGTH];
    while (log_printed != log_written) {
        if (log_written - log_printed > LOG_SIZE) {
            log_printed = log_written - LOG_SIZE;   // fell behind: skip the oldest
        }
        // Copy the slot out with interrupts off, then print from the copy, so the slow
        // printf runs with interrupts on and the timer cannot overwrite the text mid-print.
        uint32_t irq = save_and_disable_interrupts();
        const char *slot = log_ring[log_printed % LOG_SIZE];
        for (int i = 0; i < LOG_LENGTH; i++) {
            text[i] = slot[i];
        }
        restore_interrupts(irq);
        log_printed++;
        printf("%s\n", text);
    }
}

int32_t pen_stage_state(void) {
    int32_t state;
    LOCK();
    if (S.fault) {
        state = PEN_STATE_FAULT;
    } else if (S.job == JOB_HOME) {
        state = PEN_STATE_HOMING;
    } else if (!S.homed) {
        state = PEN_STATE_NOT_HOMED;
    } else if (S.job != JOB_NONE) {
        state = PEN_STATE_MOVING;
    } else {
        state = S.pen_down ? PEN_STATE_DOWN : PEN_STATE_UP;
    }
    UNLOCK();
    return state;
}

int32_t pen_stage_position(void) {
    int32_t position;
    LOCK();
    position = S.position;
    UNLOCK();
    return position;
}

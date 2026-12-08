// pen_stage.c controls the pen-lift motor on driver 2.
//
// The repeating timer calls on_tick() for every microstep. The timer advances the
// motor and runs the movement state machine; the main loop does not wait for motion.
// The sensor reports blocked at both ends of the travel. The firmware leaves a
// blocked edge, approaches the requested edge from inside the travel, and confirms
// the sensor while the carriage is stopped.
// Commands can replace the current job. Interrupts are disabled while shared state
// is changed so on_tick() cannot observe a partially updated job.
// The down-command watchdog runs in on_tick(), so it still works if the main loop
// stops running. pen_log() stores messages in log_ring; pen_stage_poll() prints them
// outside interrupt context.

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

// ---------- configurable defaults; pen_config.h can override them ----------
#ifndef PEN_MICROSTEPS
#define PEN_MICROSTEPS 16           // Microsteps per full step.
#endif
#ifndef PEN_INVERT_DIRECTION
#define PEN_INVERT_DIRECTION 0      // Set to 1 if the motor wiring reverses direction.
#endif
#ifndef PEN_DEBOUNCE_READS
#define PEN_DEBOUNCE_READS 3        // Consecutive blocked/clear readings required at an edge.
#endif
#ifndef PEN_EDGE_TOLERANCE_STEPS
#define PEN_EDGE_TOLERANCE_STEPS 2  // Position error above this value is reported.
#endif

// ---------- motor, sensor, and PWM pins ----------
#define PEN_IN_FIRST_PIN 2          // GP2..GP5: AIN1, AIN2, BIN1, BIN2.
// PEN_IN_MASK selects the four motor-direction pins for gpio_put_masked().
// apply_output() shifts the direction bits into these GPIO bit positions.
#define PEN_IN_MASK (0xFu << PEN_IN_FIRST_PIN)
#define PEN_STBY_PIN 22
#define PEN_PWMA_PIN 6              // GP6 and GP7 carry the two coil PWM signals.
#define PEN_PWMB_PIN 7
#define PEN_SENSOR_PIN 19           // Sensor output; blocked level is PEN_BEAM_BLOCKED_LEVEL.

#define PWM_WRAP 999                // PWM range: 1000 levels, or 0.1% per level.
#define PWM_FREQUENCY_HZ 20000      // PWM carrier frequency in hertz.

#define E_PER_STEP 16               // Electrical angle units in one full step.
#define E_PER_CYCLE (4 * E_PER_STEP) // Four full steps make one electrical cycle.
// Maximum unconfirmed down steps while leaving the top edge. 20 until 2026-11-30: homing from
// a blocked start first goes PEN_ESCAPE_STEPS (15) up and the lead screw has about 12 steps
// of backlash, so 20 steps down often did not get clear of the top edge (a fault at 2 of 5
// power-ons, and on 2026-11-30 one that a home command could not clear).
#define RELEASE_LIMIT_STEPS 40
#define RELEASE_EXTRA_STEPS 10      // Extra steps before returning to the requested edge.
#define ENERGIZE_MS 50              // Coil-settling time before a new job starts stepping.
#define SETTLE_MS 60                // Coil-settling time after a job reaches its destination.

#define WATCHDOG_US ((uint64_t) PEN_WATCHDOG_MS * 1000)

#define UP (-1)                     // Position moves toward the top edge at position 0.
#define DOWN (+1)                   // Position moves toward the paper.

// on_tick() must finish before the next timer tick. Limit the tick rate to 20 kHz.
#if PEN_STEP_RATE_HZ * PEN_MICROSTEPS > 20000
#error "PEN_STEP_RATE_HZ x PEN_MICROSTEPS must stay at or below 20000 timer ticks per second"
#endif

typedef enum { JOB_NONE, JOB_HOME, JOB_UP, JOB_DOWN } job_t;
// A job leaves a blocked edge, takes any required extra steps, seeks the target,
// confirms the sensor, and then settles the motor.
typedef enum { PH_LEAVE, PH_EXTRA, PH_SEEK, PH_CONFIRM, PH_SETTLE } phase_t;
typedef enum { EDGE_TOP, EDGE_BOTTOM } edge_t;
typedef enum { THEN_SEEK, THEN_PRESSED } extra_next_t;  // Action after PH_EXTRA finishes.

static int16_t COS1000[E_PER_CYCLE];    // Cosine lookup table scaled by 1000.
// Steps past the bottom edge at pen-down. Starts at PEN_PRESS_STEPS; /pico/pen/cmd can change
// it (PEN_CMD_PRESS_BASE + n). Read by the step timer, written with interrupts off.
static volatile int32_t press_steps = PEN_PRESS_STEPS;
// Pen-down depth in full steps below the top edge, or 0 for the bottom-edge way.
static volatile int32_t down_depth = PEN_DOWN_DEPTH_STEPS;
// For /pico/drive/status[5] and [6] (2026-11-30): how far the step count was off when the
// last pen-up found the top edge (beyond PEN_EDGE_TOLERANCE_STEPS = steps were lost), and how
// many pen-ups there have been. The host scores each drawn line with it. Homing does not
// count: its error says nothing.
static volatile int32_t last_up_error;
static volatile int32_t up_count;
static repeating_timer_t step_timer;

// S contains the movement state shared by command handlers and on_tick().
// Access S with interrupts disabled unless the caller is already on the timer.
static struct {
    int32_t position;       // Full steps from the top edge; reset to 0 at the top edge.
    int32_t electrical;     // Rotor angle in electrical units; retained when position is reset.
    int32_t e_target;       // Electrical angle at the end of the current full step.
    bool homed;
    bool energized;
    bool pen_down;          // True when the last completed move lowered the pen.
    bool fault;
    job_t job;
    phase_t phase;
    edge_t goal;
    extra_next_t extra_next;
    int dir;                // Direction used by the current leave, extra, or seek phase.
    bool stuck_means_top;   // True when a blocked carriage is assumed to be above the top edge.
    int32_t start;          // Position at which the current phase started.
    int32_t limit;          // Phase-specific distance or absolute position limit.
    int32_t count;          // Phase-specific reading or step counter.
    int32_t wait;           // Timer ticks remaining in PH_SETTLE.
    int32_t pre_ticks;      // Timer ticks remaining before the first step.
    int32_t release_budget; // Unconfirmed down steps remaining while leaving a blocked edge.
    uint64_t last_down_us;  // Time of the most recent down command.
} S;

// LOCK() protects S from on_tick(). It is sufficient because this module runs on core 0.
// Do not use LOCK() twice in the same scope because both macros declare irq_.
#define LOCK() uint32_t irq_ = save_and_disable_interrupts()
#define UNLOCK() restore_interrupts(irq_)

// ---------- messages: pen_log() writes; pen_stage_poll() prints ----------
#define LOG_SIZE 8
#define LOG_LENGTH 96
static char log_ring[LOG_SIZE][LOG_LENGTH];
// log_written counts messages added by pen_log(). log_printed counts messages already
// handled by pen_stage_poll(). The counters select slots with counter % LOG_SIZE.
// log_written is volatile because on_tick() can call pen_log() while the main loop polls it.
static volatile uint32_t log_written;
static uint32_t log_printed;

static void pen_log(const char *format, ...) {
    char text[LOG_LENGTH];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof text, format, args);     // Keep the formatted message within text[].
    va_end(args);
    // Format before disabling interrupts. Lock only the copy so another pen_log() call
    // cannot select or overwrite this slot while it is being filled.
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

// apply_output() converts S.electrical into two coil directions and PWM levels.
// COS1000[] stores the sine/cosine magnitudes used for microstepping.
static void apply_output(int32_t percent) {
    int idx = S.electrical & (E_PER_CYCLE - 1);
    int32_t ca = COS1000[idx];
    int32_t sb = COS1000[(idx - E_PER_STEP) & (E_PER_CYCLE - 1)];   // Sine from the cosine table.
    // pins contains the direction bits for coils A and B before shifting to GP2..GP5.
    uint32_t pins = (ca >= 0 ? 0b0001u : 0b0010u) | (sb >= 0 ? 0b0100u : 0b1000u);
    uint full = (uint) (percent * (PWM_WRAP + 1) / 100);    // Convert percent to a PWM level.
#if PEN_MICROSTEPS == 1
    // Full-step mode uses full current in both coils. ca and sb are needed for direction only.
    (void) ca;
    (void) sb;
    set_levels(full, full);
#else
    // Microstep mode scales each coil by its lookup-table magnitude.
    set_levels((uint) (full * (uint) abs(ca) / 1000), (uint) (full * (uint) abs(sb) / 1000));
#endif
    gpio_put_masked(PEN_IN_MASK, pins << PEN_IN_FIRST_PIN);
}

static void coils_off(void) {
    gpio_put(PEN_STBY_PIN, 0);      // Put the motor driver in standby.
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
    apply_output(PEN_HOLD_DUTY_PERCENT);    // Hold the current rotor angle gently.
    gpio_put(PEN_STBY_PIN, 1);
    // The next job will restore run current and apply its normal startup delay.
    S.energized = false;
#endif
}

// advance_micro() moves S.electrical toward S.e_target by one microstep.
// It returns false when the current full step is complete.
static bool advance_micro(void) {
    int32_t d = S.e_target - S.electrical;
    if (d == 0) {
        return false;
    }
    const int32_t inc = E_PER_STEP / PEN_MICROSTEPS;   // Electrical units in one microstep.
    // Use the remaining distance for the final microstep so S.electrical never overshoots.
    S.electrical += d > 0 ? (d < inc ? d : inc) : (-d < inc ? d : -inc);
    apply_output(PEN_RUN_DUTY_PERCENT);
    return true;
}

// step() records one full position step and starts its microsteps.
static void step(int direction) {
    // Direction inversion changes the rotor angle only; S.position always uses pen coordinates.
    S.e_target += (PEN_INVERT_DIRECTION ? -direction : direction) * E_PER_STEP;
    S.position += direction;
    advance_micro();                // Start the first microstep immediately.
}

static bool sensor_blocked(void) {
    return (int) gpio_get(PEN_SENSOR_PIN) == PEN_BEAM_BLOCKED_LEVEL;
}

// ---------- job helpers; called with interrupts disabled or from on_tick() ----------
// Convert milliseconds to timer ticks. Return at least one tick for every delay.
static int32_t ticks_for_ms(int32_t ms) {
    int32_t ticks = (int32_t) ((int64_t) ms * PEN_STEP_RATE_HZ * PEN_MICROSTEPS / 1000);
    return ticks < 1 ? 1 : ticks;
}

// Return the midpoint used to decide which blocked edge the carriage is near.
// Use 10 until PEN_SPAN_STEPS provides a measured span.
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
    // For PH_SEEK, S.limit is the absolute position at which the search fails.
    if (goal == EDGE_TOP) {
        S.dir = UP;
        // Homing allows a longer search because S.position may be stale.
        // PEN_UP_SEARCH_STEPS covers the span and a margin; the press depth comes on top, and
        // a pen-down depth beyond the span needs its own allowance.
        int32_t up_search = PEN_UP_SEARCH_STEPS + press_steps;
        if (down_depth + 15 > up_search) {
            up_search = down_depth + 15;
        }
        S.limit = S.position - (S.job == JOB_HOME ? PEN_HOME_LIMIT_STEPS : up_search);
    } else {
        S.dir = DOWN;
        // Stop three steps before the configured stroke limit.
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

// Choose the safe sequence for reaching goal from the current sensor and position.
static void go_to_edge(edge_t goal, bool blocked) {
    S.goal = goal;
    if (!blocked) {
        start_seek(goal);
    } else if (!S.homed || S.job == JOB_HOME) {
        start_leave(UP, PEN_ESCAPE_STEPS, true);                // Unknown edge: move up first.
    } else if (S.position <= middle()) {
        start_leave(DOWN, RELEASE_LIMIT_STEPS, false);          // Near the top edge.
    } else {
        // Near or below the bottom edge: as far below it as the press or the depth took the pen.
        int32_t below = down_depth > PEN_SPAN_STEPS ? down_depth - PEN_SPAN_STEPS : 0;
        start_leave(UP, (press_steps > below ? press_steps : below) + PEN_ESCAPE_STEPS, false);
    }
}

// Continue the job after the sensor changes from blocked to clear.
static void left_block(void) {
    int goal_dir = S.goal == EDGE_TOP ? UP : DOWN;
    if (S.dir == goal_dir) {
        start_seek(S.goal);         // The carriage left the opposite edge.
    } else {
        // The carriage left the requested edge; move farther inside before returning.
        start_extra(S.dir, RELEASE_EXTRA_STEPS, THEN_SEEK);
    }
}

static void pressed(void) {
    S.pen_down = true;
    pen_log("pen down at position %ld", (long) S.position);
    end_job();
}

// Finish the current seek after the sensor confirms an edge.
static void edge_found(void) {
    if (S.goal == EDGE_TOP) {
        int32_t error = S.position;     // The expected top-edge position is zero.
        bool was_homed = S.homed;
        S.position = 0;
        S.homed = true;
        S.pen_down = false;
        S.release_budget = RELEASE_LIMIT_STEPS;  // A confirmed top edge resets the safety budget.
        if (was_homed && S.job != JOB_HOME) {
            last_up_error = error;
            up_count++;
        }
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
    if (press_steps > 0) {
        start_extra(DOWN, press_steps, THEN_PRESSED);
    } else {
        pressed();
    }
}

static bool down_or_going(void) {
    return S.job == JOB_DOWN || (S.job == JOB_NONE && S.pen_down);
}

static const char *request_up(void);

// ---------- the step timer ----------
// on_tick() runs in interrupt context once per microstep. Sensor decisions are made
// after the rotor reaches a full-step position. Returning true keeps the timer active.
static bool on_tick(repeating_timer_t *rt) {
    (void) rt;
    // Check the watchdog before motion so it does not depend on the main loop.
    if (down_or_going() && time_us_64() - S.last_down_us > WATCHDOG_US) {
        pen_log("pen watchdog: no down command for %d ms, lifting", PEN_WATCHDOG_MS);
        request_up();
    }
    if (S.job == JOB_NONE) {
        return true;
    }
    if (S.pre_ticks > 0) {          // Allow the energized coils to settle before stepping.
        if (!S.energized) {
            energize();
        }
        S.pre_ticks--;
        return true;
    }
    if (advance_micro()) {          // Continue an incomplete full step.
        return true;
    }
    bool blocked = sensor_blocked();
    char reason[64];

    switch (S.phase) {
    case PH_LEAVE:                  // Move away from a blocked edge until clear is stable.
        // A blocked reading resets the clear-reading counter.
        if (blocked) {
            S.count = 0;
        } else if (++S.count >= PEN_DEBOUNCE_READS) {
            left_block();
            break;
        }
        if (abs(S.position - S.start) >= S.limit) {
            if (S.stuck_means_top) {
                // If moving up did not find clear, the carriage is assumed to be above the top edge.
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
            // These down steps are unconfirmed. The persistent budget limits their total
            // number across retries when the sensor remains blocked.
            if (S.release_budget <= 0) {
                fail("down-step budget used up: sensor may be stuck at blocked");
                break;
            }
            S.release_budget--;
        }
        step(S.dir);
        break;

    case PH_EXTRA:                  // Take the configured number of steps without sensor checks.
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
        if (S.job == JOB_DOWN && S.goal == EDGE_BOTTOM && down_depth > 0) {
            // Pen-down by depth: count steps from the top edge and stop; the sensor is not
            // consulted (the pen may be resting on the paper above the bottom edge).
            if (S.position >= down_depth) {
                pressed();
            } else {
                step(DOWN);
            }
            break;
        }
        if (blocked) {
            S.phase = PH_CONFIRM;   // Stop and count this blocked reading as the first confirmation.
            S.count = 1;
            if (PEN_DEBOUNCE_READS <= 1) {
                edge_found();
            }
        } else if (S.dir == UP ? S.position <= S.limit : S.position >= S.limit) {  // Search limit reached.
            snprintf(reason, sizeof reason, "no %s edge after %ld steps",
                     S.goal == EDGE_TOP ? "top" : "bottom", (long) abs(S.position - S.start));
            fail(reason);
        } else {
            step(S.dir);
        }
        break;

    case PH_CONFIRM:                // Verify the blocked reading while the carriage is stopped.
        // This phase reads once per timer tick because it does not start another step.
        if (!blocked) {
            S.phase = PH_SEEK;      // The sensor flickered clear; resume the search.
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

// Start job and replace any job currently in progress. Caller holds the lock.
static void start_job(job_t job, edge_t goal) {
    S.job = job;
    S.count = 0;
    S.pre_ticks = S.energized ? 0 : ticks_for_ms(ENERGIZE_MS);  // Avoid a second delay if powered.
    go_to_edge(goal, sensor_blocked());
}

// Request an upward move. Caller holds the lock, or is on the timer.
// Return a message for the caller to log, or NULL when no message is needed.
static const char *request_up(void) {
    if (S.job == JOB_HOME || S.job == JOB_UP) {
        return NULL;                // An upward job is already active.
    }
    if (S.fault || !S.homed) {
        S.fault = false;            // Clear the fault because homing moves upward first.
        start_job(JOB_HOME, EDGE_TOP);
        return "pen: up while not homed, homing";
    }
    if (S.job == JOB_NONE && !S.pen_down) {
        return NULL;                // The pen is already up.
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
    // A pull-down makes a disconnected sensor read clear, causing a search fault
    // instead of falsely reporting an edge.
    gpio_pull_down(PEN_SENSOR_PIN);

    gpio_set_function(PEN_PWMA_PIN, GPIO_FUNC_PWM);
    gpio_set_function(PEN_PWMB_PIN, GPIO_FUNC_PWM);
    pwm_config config = pwm_get_default_config();
    // Set the PWM divider from the system clock, carrier frequency, and PWM range.
    pwm_config_set_clkdiv(&config,
                          (float) clock_get_hz(clk_sys) / (PWM_FREQUENCY_HZ * (PWM_WRAP + 1)));
    pwm_config_set_wrap(&config, PWM_WRAP);
    pwm_init(pwm_gpio_to_slice_num(PEN_PWMA_PIN), &config, true);
    set_levels(0, 0);

    // Build one cosine value for each electrical unit. The half-step offset gives
    // equal current in both coils at each full-step position.
    for (int i = 0; i < E_PER_CYCLE; i++) {
        COS1000[i] = (int16_t) lroundf(
            1000.0f * cosf((float) (i + E_PER_STEP / 2) * 6.2831853f / E_PER_CYCLE));
    }
    coils_off();
    S.release_budget = RELEASE_LIMIT_STEPS;
    // A negative period schedules each callback relative to the previous start time,
    // keeping the step rate independent of on_tick() duration.
    add_repeating_timer_us(-(int64_t) (1000000 / (PEN_STEP_RATE_HZ * PEN_MICROSTEPS)),
                           on_tick, NULL, &step_timer);

    LOCK();
    start_job(JOB_HOME, EDGE_TOP);
    UNLOCK();
    pen_log("pen: homing (%d microsteps, %d steps/s)", PEN_MICROSTEPS, PEN_STEP_RATE_HZ);
}

void pen_stage_command(int32_t cmd) {
    const char *note = NULL;
    int32_t new_press = -1;
    int32_t new_depth = -1;
    LOCK();
    switch (cmd) {
    case PEN_CMD_HOME:
        S.fault = false;
        S.pen_down = false;
        // An operator's home command re-arms the allowance for unconfirmed down steps. Until
        // 2026-11-30 only a confirmed top edge or a power cycle did, so a homing that had run
        // out of steps short of the edge could not be retried.
        S.release_budget = RELEASE_LIMIT_STEPS;
        start_job(JOB_HOME, EDGE_TOP);
        note = "pen: homing";
        break;

    case PEN_CMD_DOWN:
        S.last_down_us = time_us_64();  // Refresh the down-command watchdog.
        if (!PEN_CONFIG_COMPLETE) {
            note = "pen: down refused, PEN_CONFIG_COMPLETE is 0";
        } else if (S.fault || !S.homed || S.job == JOB_HOME) {
            note = "pen: down refused, not homed (send 2 to home)";
        } else if (S.job == JOB_DOWN || (S.job == JOB_NONE && S.pen_down)) {
            // Already down or moving down; the timestamp above is sufficient.
        } else {
            start_job(JOB_DOWN, EDGE_BOTTOM);
        }
        break;

    case PEN_CMD_UP:
        note = request_up();
        break;

    default:
        if (cmd >= PEN_CMD_PRESS_BASE && cmd <= PEN_CMD_PRESS_BASE + PEN_PRESS_MAX_STEPS) {
            press_steps = cmd - PEN_CMD_PRESS_BASE;      // used by the next pen-down
            new_press = press_steps;
        } else if (cmd >= PEN_CMD_DEPTH_BASE && cmd <= PEN_CMD_DEPTH_BASE + PEN_DEPTH_MAX_STEPS) {
            down_depth = cmd - PEN_CMD_DEPTH_BASE;       // used by the next pen-down
            new_depth = down_depth;
        } else {
            note = "pen: unknown command (0 up, 1 down, 2 home, 100 + n press, 200 + n depth)";
        }
        break;
    }
    UNLOCK();
    if (note) {
        pen_log("%s", note);
    }
    if (new_press >= 0) {
        pen_log("pen: press depth set to %ld steps past the bottom edge", (long) new_press);
    }
    if (new_depth > 0) {
        pen_log("pen: pen-down depth set to %ld steps below the top edge", (long) new_depth);
    } else if (new_depth == 0) {
        pen_log("pen: pen-down goes to the bottom edge again");
    }
}

int32_t pen_stage_press(void) {
    return press_steps;
}

int32_t pen_stage_depth(void) {
    return down_depth;
}

int32_t pen_stage_last_up_error(void) {
    return last_up_error;
}

int32_t pen_stage_up_count(void) {
    return up_count;
}

void pen_stage_poll(void) {
    char text[LOG_LENGTH];
    while (log_printed != log_written) {
        if (log_written - log_printed > LOG_SIZE) {
            log_printed = log_written - LOG_SIZE;   // Discard messages overwritten by newer ones.
        }
        // Copy the slot while interrupts are disabled. Print the local copy after re-enabling
        // interrupts so printf() cannot delay the timer.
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

// Raw sensor level, for /pico/drive/status[4]: lets the host see where the beam changes.
int32_t pen_stage_sensor(void) {
    return (int32_t) gpio_get(PEN_SENSOR_PIN);
}

int32_t pen_stage_position(void) {
    int32_t position;
    LOCK();
    position = S.position;
    UNLOCK();
    return position;
}

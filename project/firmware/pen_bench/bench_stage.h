#pragma once
// bench_stage: low-level driver for the pen-lift stage on motor driver no. 2,
// for the bench firmware (Claude-written, 2026-11-19; reworked 2026-11-20 for
// the photo interrupter that rides on the carriage).
//
// The photo interrupter moves with the pen. A fixed range limiter has a window
// as long as the pen's travel: inside it the beam is clear, and at either end
// the limiter blocks the beam. So the one sensor marks two edges:
//   top edge    = pen up   = position 0 (home)
//   bottom edge = pen down = position `span` (measured in steps)
// Position counts full steps from the top edge; positive moves toward the
// paper. Command functions return NULL when the command was accepted, or a
// short reason why it was refused.

#include <stdbool.h>
#include <stdint.h>

#define STAGE_HISTORY 32

typedef enum { JOB_NONE, JOB_MOVE, JOB_HOME, JOB_UP, JOB_DOWN, JOB_CYCLE } stage_job_t;
typedef enum { IDLE_OFF, IDLE_HOLD, IDLE_BRAKE } idle_mode_t;

typedef struct {
    int32_t last;               // latest error, in steps
    int32_t max;                // largest |error| since the last reset
    int32_t count;
    int32_t history[STAGE_HISTORY];     // oldest first
    int32_t history_length;
} stage_errors_t;

typedef struct {
    stage_job_t job;
    const char *phase;          // what the current job is doing
    bool homed;
    int32_t position;           // steps from the top edge
    int32_t target;
    int sensor_raw;             // GP19 level now
    bool blocked;               // sensor_raw == level setting: the carriage is at an edge

    int32_t rate_hz, run_percent, hold_percent, debounce;
    int32_t span;               // expected bottom edge position; 0 = learn it on the next Down
    int32_t press;              // extra steps down after the bottom edge
    int32_t micro;              // microsteps per full step: 1 (full steps), 2, 4, 8 or 16
    idle_mode_t idle;
    int level;                  // GP19 level that means "beam blocked"
    bool invert;                // swap the stepping direction

    int32_t cycle_done, cycle_total;
    stage_errors_t top;         // where the top edge was found, relative to the expected 0
    stage_errors_t bottom;      // where the bottom edge was found, relative to `span`
    uint32_t steps_total;
    char fault[80];
} stage_status_t;

void stage_init(void);

const char *stage_jog(int32_t steps);
const char *stage_goto(int32_t position);
const char *stage_home(void);
const char *stage_up(void);
const char *stage_down(void);
const char *stage_cycle(int32_t count, int32_t dwell_ms);
void stage_stop(void);
void stage_clear_fault(void);

const char *stage_set_rate(int32_t hz);
const char *stage_set_run(int32_t percent);
const char *stage_set_hold(int32_t percent);
const char *stage_set_idle(idle_mode_t mode);
const char *stage_set_level(int32_t level);
const char *stage_set_debounce(int32_t reads);
const char *stage_set_invert(int32_t invert);
const char *stage_set_span(int32_t steps);
const char *stage_set_press(int32_t steps);
const char *stage_set_micro(int32_t micro);

void stage_status(stage_status_t *out);
const char *stage_job_name(stage_job_t job);
const char *stage_idle_name(idle_mode_t mode);

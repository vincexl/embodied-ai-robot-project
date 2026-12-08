#include "wheel_control.h"

#include <math.h>

#include "pico/stdlib.h"

#include "encoders.h"
#include "pid.h"
#include "tb6612.h"

// ===== Course robot =====
#define WHEEL_SEPARATION_M 0.1327f           // IMU-referenced turns in place, loaded, 2026-11-22 (was 0.1338)
#define WHEEL_DIAMETER_M 0.0659f             // floor-calibrated 2026-10-27, 3 x 1 m tape runs (nominal 2.5 in = 0.0635)
#define COUNTS_PER_REV 4320.0f               // x4 counts per wheel turn
#define M_PER_COUNT (3.14159265f * WHEEL_DIAMETER_M / COUNTS_PER_REV)

// ===== Calibrate these for your robot (PID guide, Step 6) =====
// Wheel speed at full PWM (feed-forward scale), per wheel. Fitted from ff_only
// (wheels lifted, 2026-10-26): speed = slope * (duty - MIN_DUTY). Rescaled
// by 0.0659 / 0.0668 for the 2026-10-27 diameter.
// 2026-11-22: refitted ON THE FLOOR with the pen stage fitted (ff_fit.py, then +6 % on the left
// after the drive check): the left gear motor now has noticeably more friction than the right.
// Lifted values were 0.513 / 0.493. Floor values for those motors: 0.268 / 0.377, MIN_DUTY 0.05.
// 2026-11-29: both gear motors replaced by the all-metal 1:90 version. Refitted on the floor
// (ff_fit.py, PID off, battery 12.2 V): left 0.518 m/s per unit duty from duty 0.028, right
// 0.508 from 0.043. With one MIN_DUTY for both wheels (the lower breakaway), the least-squares
// scales are the two below. With the old values the new left wheel ran 12-19 % fast and
// overshot 33-41 %, the right 5-8 % fast (docs/CALIBRATION.md, section 7).
#define MAX_WHEEL_SPEED_LEFT_MPS 0.503f
#define MAX_WHEEL_SPEED_RIGHT_MPS 0.466f
// Duty where the speed line crosses 0. Keep it at or below the real breakaway:
// above it, the wheel cannot run slower than MIN_DUTY's speed and limit-cycles.
#define MIN_DUTY 0.028f

// ===== Limits =====
#define MAX_LINEAR_MPS 0.30f
#define MAX_ANGULAR_RPS 1.50f
#define MAX_ACCEL_MPS2 0.50f                 // setpoint ramp (smooth starts and stops)
#define COMMAND_TIMEOUT_MS 500               // stop if /pico/cmd_vel goes quiet
// Motor cut-off that does not need the main loop (Claude, 2026-11-29). When the radio cannot
// send, the Wi-Fi driver waits up to 1 s per packet inside the main loop's publish and drops
// what it receives meanwhile, stop commands included: the timeout above cannot run. A hardware
// timer then cuts the motors once the loop has been silent this long.
#define LOOP_STALL_MS 200
#define LOOP_GUARD_PERIOD_MS 20
#define SPEED_FILTER 0.5f                    // 0..1, higher = smoother but slower

// ===== Default gains (tune in the PID guide) =====
// Ki was 5 until 2026-11-29. With the feed-forward above, Ki 5, 10 and 20 behave the same at
// 0.05 to 0.15 m/s (speed within 3 %, overshoot 6-13 %, no ringing), and at 0.01 to 0.02 m/s
// Ki 20 keeps each wheel within 1 mm of its commanded distance (Ki 5: up to 2.4 mm, and the
// car turned up to 1.6 deg on a straight command). Measured from the Pico's own 50 Hz log.
#define DEFAULT_KP 3.0f
#define DEFAULT_KI 20.0f
#define DEFAULT_KD 0.05f

typedef struct {
    wheel_pid_t pid;
    float max_speed;     // feed-forward scale (m/s at full PWM)
    float target;        // from inverse kinematics (m/s)
    float setpoint;      // target after the acceleration ramp (m/s)
    float measured;      // filtered speed from the encoder (m/s)
    float effort;        // PID output, -1..1
    int32_t last_counts;
} wheel_t;

static wheel_t left_wheel, right_wheel;
static bool feed_forward_on = true;
static float min_duty = MIN_DUTY;   // live-tunable (wheel_control_set_feed_forward)
static float gain_kp = DEFAULT_KP, gain_ki = DEFAULT_KI, gain_kd = DEFAULT_KD;
static bool ramp_on = true;
static volatile bool have_counts = false;      // also read by the guard timer
static uint32_t last_command_ms = 0;
static volatile uint32_t last_update_ms = 0;   // also read by the guard timer
static int32_t status = WHEEL_STATUS_STOPPED;
static float telemetry[TEL_COUNT];

static float clampf(float value, float limit) {
    return value > limit ? limit : (value < -limit ? -limit : value);
}

// PID effort (-1..1) -> motor duty, skipping the dead zone where the motor
// does not turn: any effort above 0.01 starts at MIN_DUTY.
static float effort_to_duty(float effort) {
    if (fabsf(effort) < 0.01f) {
        return 0.0f;
    }
    float duty = min_duty + (1.0f - min_duty) * fabsf(effort);
    return effort > 0.0f ? duty : -duty;
}

static void reset_wheel(wheel_t *wheel) {
    wheel->target = 0.0f;
    wheel->setpoint = 0.0f;
    wheel->effort = 0.0f;
    pid_reset(&wheel->pid);
}

static repeating_timer_t guard_timer;

// Runs in the timer interrupt, so also while the main loop is stuck.
static volatile uint32_t guard_trips;     // times the guard found the loop stuck
static volatile bool guard_tripped;

static bool guard_tick(repeating_timer_t *rt) {
    (void) rt;
    if (have_counts &&
        to_ms_since_boot(get_absolute_time()) - last_update_ms > LOOP_STALL_MS) {
        if (!guard_tripped) {
            guard_tripped = true;
            guard_trips++;
        }
        tb6612_stop();
    } else {
        guard_tripped = false;
    }
    return true;
}

uint32_t wheel_control_guard_trips(void) {
    return guard_trips;
}

void wheel_control_init(void) {
    left_wheel.max_speed = MAX_WHEEL_SPEED_LEFT_MPS;
    right_wheel.max_speed = MAX_WHEEL_SPEED_RIGHT_MPS;
    pid_init(&left_wheel.pid, DEFAULT_KP, DEFAULT_KI, DEFAULT_KD);
    pid_init(&right_wheel.pid, DEFAULT_KP, DEFAULT_KI, DEFAULT_KD);
    reset_wheel(&left_wheel);
    reset_wheel(&right_wheel);
    left_wheel.measured = right_wheel.measured = 0.0f;
    tb6612_stop();
    add_repeating_timer_ms(-LOOP_GUARD_PERIOD_MS, guard_tick, NULL, &guard_timer);
}

void wheel_control_command(float v, float w, uint32_t now_ms) {
    v = clampf(v, MAX_LINEAR_MPS);
    w = clampf(w, MAX_ANGULAR_RPS);
    // Inverse kinematics: robot command (v, w) -> wheel speeds
    left_wheel.target = v - w * WHEEL_SEPARATION_M / 2.0f;
    right_wheel.target = v + w * WHEEL_SEPARATION_M / 2.0f;
    last_command_ms = now_ms;
}

void wheel_control_set_gains(float kp, float ki, float kd, bool feed_forward, bool ramp) {
    gain_kp = kp;
    gain_ki = ki;
    gain_kd = kd;
    pid_init(&left_wheel.pid, kp, ki, kd);
    pid_init(&right_wheel.pid, kp, ki, kd);
    feed_forward_on = feed_forward;
    ramp_on = ramp;
}

static void control_wheel(wheel_t *wheel, int32_t counts, float dt) {
    // Measure: encoder counts since the last step -> speed, lightly filtered
    float raw = (float) (counts - wheel->last_counts) * M_PER_COUNT / dt;
    wheel->last_counts = counts;
    wheel->measured = SPEED_FILTER * wheel->measured + (1.0f - SPEED_FILTER) * raw;

    // Ramp the setpoint toward the target: at most MAX_ACCEL_MPS2 * dt per step
    if (ramp_on) {
        wheel->setpoint += clampf(wheel->target - wheel->setpoint, MAX_ACCEL_MPS2 * dt);
    } else {
        wheel->setpoint = wheel->target;
    }

    // Zero setpoint: motors off and PID reset. Do not servo toward 0: the jump
    // to MIN_DUTY at small efforts makes the wheel rock back and forth.
    if (wheel->setpoint == 0.0f) {
        wheel->effort = 0.0f;
        pid_reset(&wheel->pid);
        return;
    }
    float u_ff = feed_forward_on ? wheel->setpoint / wheel->max_speed : 0.0f;
    wheel->effort = pid_step(&wheel->pid, wheel->setpoint, wheel->measured, u_ff, dt);
}

int32_t wheel_control_update(uint32_t now_ms, int32_t left_counts, int32_t right_counts) {
    if (!have_counts) {
        left_wheel.last_counts = left_counts;
        right_wheel.last_counts = right_counts;
        last_update_ms = now_ms;
        have_counts = true;
        return status;
    }
    float dt = (float) (now_ms - last_update_ms) / 1000.0f;
    last_update_ms = now_ms;
    if (dt <= 0.0f) {
        return status;
    }

    // The loop was stuck and the guard cut the motors: start again from rest. A PID step over
    // such a long dt would kick the wheels. The next command sets the target again.
    if (dt * 1000.0f > LOOP_STALL_MS) {
        reset_wheel(&left_wheel);
        reset_wheel(&right_wheel);
        left_wheel.target = right_wheel.target = 0.0f;
        left_wheel.measured = right_wheel.measured = 0.0f;
        left_wheel.last_counts = left_counts;
        right_wheel.last_counts = right_counts;
        tb6612_stop();
        encoders_set_drive(0, 0);
        status = WHEEL_STATUS_STOPPED;
        return status;
    }

    // Watchdog: no fresh command -> target speed 0 (the ramp brings the robot to a stop)
    bool timed_out = now_ms - last_command_ms > COMMAND_TIMEOUT_MS;
    if (timed_out) {
        left_wheel.target = right_wheel.target = 0.0f;
    }

    control_wheel(&left_wheel, left_counts, dt);
    control_wheel(&right_wheel, right_counts, dt);

    float left_duty = effort_to_duty(left_wheel.effort);
    float right_duty = effort_to_duty(right_wheel.effort);
    tb6612_set(left_duty, right_duty);
    // The direction each wheel is meant to turn, and whether it is driven at all (0), for the
    // encoder decoder's repair rules (Claude, 2026-11-29). The setpoint's sign, not the
    // duty's: the duty can change sign for a moment while the wheel still rolls the other way.
    encoders_set_drive(left_wheel.setpoint > 0.0f ? 1 : (left_wheel.setpoint < 0.0f ? -1 : 0),
                       right_wheel.setpoint > 0.0f ? 1 : (right_wheel.setpoint < 0.0f ? -1 : 0));

    bool moving = left_duty != 0.0f || right_duty != 0.0f;
    status = moving ? WHEEL_STATUS_DRIVING
                    : (timed_out && last_command_ms != 0 ? WHEEL_STATUS_TIMEOUT_STOP
                                                         : WHEEL_STATUS_STOPPED);

    telemetry[TEL_TIME_S] = (float) now_ms / 1000.0f;
    telemetry[TEL_LEFT_SETPOINT] = left_wheel.setpoint;
    telemetry[TEL_LEFT_MEASURED] = left_wheel.measured;
    telemetry[TEL_LEFT_EFFORT] = left_wheel.effort;
    telemetry[TEL_RIGHT_SETPOINT] = right_wheel.setpoint;
    telemetry[TEL_RIGHT_MEASURED] = right_wheel.measured;
    telemetry[TEL_RIGHT_EFFORT] = right_wheel.effort;
    telemetry[TEL_STATUS] = (float) status;
    return status;
}

void wheel_control_telemetry(float *out) {
    for (int i = 0; i < TEL_COUNT; i++) {
        out[i] = telemetry[i];
    }
}

void wheel_control_stop(void) {
    reset_wheel(&left_wheel);
    reset_wheel(&right_wheel);
    tb6612_stop();
    encoders_set_drive(0, 0);
    status = WHEEL_STATUS_STOPPED;
}

// Live tuning (2026-11-22, Claude-written): feed-forward scale per wheel and the dead-zone
// duty. A value of 0 or less keeps the current one.
void wheel_control_set_feed_forward(float max_speed_left, float max_speed_right, float new_min_duty) {
    if (max_speed_left > 0.0f) {
        left_wheel.max_speed = max_speed_left;
    }
    if (max_speed_right > 0.0f) {
        right_wheel.max_speed = max_speed_right;
    }
    if (new_min_duty > 0.0f && new_min_duty < 0.5f) {
        min_duty = new_min_duty;
    }
}

void wheel_control_get_params(float out[8]) {
    out[0] = gain_kp;
    out[1] = gain_ki;
    out[2] = gain_kd;
    out[3] = feed_forward_on ? 1.0f : 0.0f;
    out[4] = ramp_on ? 1.0f : 0.0f;
    out[5] = left_wheel.max_speed;
    out[6] = right_wheel.max_speed;
    out[7] = min_duty;
}

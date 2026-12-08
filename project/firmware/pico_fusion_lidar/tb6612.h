#ifndef TB6612_H
#define TB6612_H

void tb6612_init(void);
void tb6612_stop(void);

// Set each wheel's speed from -1.0 (full reverse) to 1.0 (full forward).
// 0.0 stops that wheel.
void tb6612_set(float left, float right);

// PWM frequency of both motors, in Hz (about 590 Hz to 150 kHz). Returns the frequency
// really set. Claude-written, 2026-11-29, for testing the encoders against the PWM.
float tb6612_set_pwm_hz(float hz);
float tb6612_pwm_hz(void);

#endif

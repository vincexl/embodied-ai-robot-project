# pen_bench: bench firmware for the pen-lift stage

Claude-written (2026-11-19; reworked 2026-11-20 for the photo interrupter on the carriage). It tests the pen-lift stage (linear stepper on TB6612FNG driver no. 2) with no micro-ROS agent. It is a test tool, not the car firmware. It has no pen watchdog and no ROS, and a person starts every move.

## What it does

- Drives the stage from a repeating timer. Each full step is split into microsteps (8 by default): coil A gets a PWM duty of |cos θ| and coil B |sin θ|, so the rotor turns in small even moves instead of 18° jumps. Positions, the span and the press still count full steps. Homing, jogging and the repeat test all run inside that timer.
- Finds pen up and pen down with one photo interrupter (see "The sensor" below).
- Serves a control page over Wi-Fi at `http://<ip>/` or `http://pen-bench.local/`, from `page.html`, which is built into the firmware.
- Takes the same commands over USB serial. Type `help` in the serial monitor.
- Holds the wheel driver (driver no. 1, STBY on GP17) in standby the whole time.
- Keeps trying to join the Wi-Fi (every 5 s after a failed attempt) and reconnects if the link drops. The green LED shows the state without USB: slow blink = connecting, solid = page up, fast blink = last attempt failed, off = no Wi-Fi chip or no power.

It shares three files with `../pico_fusion_lidar`:
- `wifi_config.h`: Wi-Fi name and password.
- `lwipopts.h`: extended here to add mDNS.
- `pen_config.h`: the starting values. Every one can be changed at run time. `bench_config.h` lets the bench build with either the current names (`PEN_BEAM_BLOCKED_LEVEL`, `PEN_SPAN_STEPS`, `PEN_PRESS_STEPS`) or the older ones (`PEN_HOME_TRIGGERED_LEVEL`, `PEN_DOWN_STEPS`).

## The sensor

A Keyestudio KS0487 photo interrupter rides on the carriage. A fixed range limiter has a window as long as the pen's travel. Inside the window the beam is clear; at either end the limiter blocks it. So the one sensor marks two edges:

| Edge | Means | Position |
|---|---|---|
| Top edge | pen up (home) | 0 |
| Bottom edge | pen down | the span, learned on the first Down (about 30 steps for 4.5 mm) |

Both ends read the same (GP19 = 1, blocked), so the firmware tells them apart by position and by the way it was moving:
- An edge is where the beam goes from clear to blocked. It is confirmed with the carriage standing still, `debounce` readings in a row.
- Each edge is approached from inside the window: the top edge moving up, the bottom edge moving down. A carriage that starts blocked first steps out of the block.
- At power-up the firmware does not know which end it is at. Home steps **up** first, because that never pushes the pen into the paper. If the beam clears within 15 steps, it was at the bottom; if not, it is at the top, and it steps down out of the block and comes back up to the edge.
- After the bottom edge, Down goes `press` more steps (0 to 20), so the pen touches the paper. With no spring, the press sets the pen force.
- Every Up records where the top edge was found, and every Down where the bottom edge was found. Both should stay within ±1 step; more means lost steps.

## Build and flash

Open this folder in VS Code with the Raspberry Pi Pico extension, or build from a terminal:

```
cmake -G Ninja -S . -B build
ninja -C build
```

Hold BOOTSEL, plug in the Pico, and copy `build/pen_bench.uf2` to the drive that appears. Open the serial monitor: the firmware prints the page address. Flash `pico_fusion` again when you are done.

## Pins

| Signal | Pico |
|---|---|
| AIN1, AIN2, BIN1, BIN2 | GP2, GP3, GP4, GP5 |
| PWMA, PWMB | GP6, GP7 (PWM slice 3, 20 kHz) |
| STBY | GP22 |
| Keyestudio KS0487 photo interrupter (on the carriage) | S to GP19, + to 3V3 (pin 36), − to GND. Reads 1 (high) when the limiter blocks the beam. Internal pull-down. |

## Commands

| Command | Does |
|---|---|
| `home` | Finds the top edge and calls it position 0, from anywhere (see above). Also clears a fault. |
| `up` | Goes up to the top edge and re-zeroes there (pen up). Faults if there is no edge 10 steps past 0. |
| `down` | Goes down to the bottom edge, then `press` more steps. Learns the span if it is 0. Faults if there is no edge 10 steps past the span. |
| `jog <n>` | Moves n steps; + is toward the paper. Stops at an edge (beam clear to blocked). |
| `goto <p>` | Goes to position p (homed only). |
| `cycle <count> [dwell_ms]` | The repeat test: down, wait, up, wait, count times. Records where both edges were found each time. |
| `stop`, `clear` | Stops at once / clears a fault. |
| `rate`, `run`, `hold` | Step rate (steps/s), PWM duty while moving, and PWM duty when idle in hold mode (%). |
| `idle off\|hold\|brake` | Coils when idle: STBY low, the present rotor angle at the hold duty, or short brake. |
| `micro 1\|2\|4\|8\|16` | Microsteps per full step. 1 is the old full stepping (both coils at the run duty, jerky); 8 or 16 is smooth, with about 30 % less peak torque at the same run duty. |
| `level 0\|1`, `debounce <n>`, `invert 0\|1` | GP19 level when the beam is blocked, readings in a row that confirm an edge, stepping direction. |
| `span <n>`, `press <n>` | Expected bottom edge position (0 = learn it on the next Down), and steps past the bottom edge (0 to 20). |
| `status`, `help` | One-line status, and the command list. |

## Safety limits

- **Homed:** moves are kept between 0 and the span + 20 steps (or `PEN_STROKE_STEPS` − 3 before the span is known), and every move stops at an edge.
- **Not homed:** one jog is limited to one stroke length, or 15 steps if it starts at an end.
- **Seeking an edge:** Home gives up after `PEN_HOME_LIMIT_STEPS`, Up 10 steps past 0, Down 10 steps past the span. An unplugged sensor reads clear (pull-down), so it ends in one of these faults. Stepping down out of the top block is limited to 20 steps (3 mm), so even a sensor stuck at "blocked" cannot drive the pen into the paper.
- **Faults:** switch the coils off, and the stage must be homed again before it moves.

Settings changed on the page are lost at power-off. Copy the values you settle on into the companion guide, which regenerates `pen_config.h`.

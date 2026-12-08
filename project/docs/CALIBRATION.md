# Robot calibration procedure

How the course robot's wheel-speed PID, wheel diameter and wheel separation
were calibrated, in the order they must be done. Last full run: 2026-10-27; feed-forward,
wheel separation and IMU noise redone on 2026-11-22 with the pen stage fitted (section 6).
Both gear motors were replaced on 2026-11-29: feed-forward, the integral gain and the encoder
decoder were redone (section 7).

| Order | What | Where it lives | Reference used |
|---|---|---|---|
| 1 | Feed-forward + dead zone | `firmware/pico_pid/wheel_control.c` | encoder speed, wheels lifted |
| 2 | PID gains | firmware defaults / `/pico/pid/gains` | encoder speed, on the floor |
| 3 | Wheel diameter D | odometry node + firmware | tape measure |
| 4 | Wheel separation L (per direction) | odometry node + firmware | BNO055 heading |
| 5 | Verify | — | tape + IMU |

Order matters: D sets the m/s scale the PID works in, and odometry's turn angle
depends on D / L, so **every time D changes, L must be rescaled (step 4.3)**.

## Current values

| Parameter | Value | Set in |
|---|---|---|
| `MIN_DUTY` | 0.028 (2026-11-29, new motors; was 0.05) | `wheel_control.c` |
| `MAX_WHEEL_SPEED_LEFT_MPS` / `RIGHT` | 0.503 / 0.466 (2026-11-29, new motors, on the floor; old motors: 0.268 / 0.377) | `wheel_control.c` |
| Kp / Ki / Kd | 3 / 20 / 0.05 (Ki was 5 until 2026-11-29) | `DEFAULT_KP/KI/KD` in `wheel_control.c` |
| Encoder decoder | repaired x4, `ENCODER_MODE_REPAIRED` (2026-11-29) | `encoders.c`, `encoder_decode.h` |
| Motor PWM frequency | 1.2 kHz (unchanged) | `tb6612.c` |
| `WHEEL_DIAMETER_M` (D) | 0.0659 m | `wheel_control.c` and odometry node |
| `wheel_separation_ccw` (left turns) | 0.1330 m | odometry node |
| `wheel_separation_cw` (right turns) | 0.1346 m | odometry node |
| `WHEEL_SEPARATION_M` / odometry `wheel_separation` | 0.1327 m (2026-11-22, loaded; was 0.1338) | `wheel_control.c`, `localization.launch.py`, `cad_offsets.yaml` |
| BNO055 gyro std (`DEFAULT_GYRO_STD_RAD_S`) | 0.005 rad/s (measured 0.00054 at rest) | `pico_fusion.c` |

Odometry node command with these values:

```
python3 /workspace/odometry/odometry_node.py --ros-args -p wheel_diameter:=0.0659 -p wheel_separation_ccw:=0.1330 -p wheel_separation_cw:=0.1346
```

The node's defaults are the nominal 0.0635 / 0.127. Starting it without the
`-p` arguments silently undoes the calibration.

## 0. Before every session

All commands run inside the container (`docker compose exec gazebo bash`)
unless marked *host*.

1. **Charge the battery, and recalibrate after any battery change.** Wheel speed
   per unit duty scales with the motor supply voltage: upgrading the pack from
   6 V to 12 V made the same duty up to 40 % faster (feed-forward runs of
   2026-10-26), and a low battery made `move_test` turns time out short of their
   target. The current calibration is for the 12 V pack.
2. **Run exactly one odometry node.** Two nodes publishing `/odom` with
   different D make `move_test` stop at random distances, which looks like a
   calibration error. Check:
   ```
   ros2 topic info /odom          # must say: Publisher count: 1
   ps aux | grep "[o]dometry_node"
   ```
   To stop stray nodes use `pkill -INT -f "[o]dometry_node.py"`. The brackets
   stop `pkill` from matching its own shell.
3. Confirm the Pico is up: `ros2 topic echo --once /pico/pid/telemetry`.
   If a script says "No /pico/pid/telemetry received", rerun it; it is usually
   a Wi-Fi hiccup during the script's 1 s start window.
4. Gains sent with `set_gains.py` or `step_test.py --kp ...` (including
   `--no-ramp`) stay active until the Pico restarts. After testing, send the
   normal ones back: `python3 /workspace/pid/set_gains.py 3 5 0.05`.

## 1. Feed-forward and dead zone (wheels lifted)

Firmware model (`wheel_control.c`):

```
effort_ff = setpoint / MAX_WHEEL_SPEED          (per wheel)
duty      = MIN_DUTY + (1 - MIN_DUTY) * |effort|   (for |effort| >= 0.01, else 0)
```

The motor itself is close to a straight line, `speed = slope * (duty - d0)`.
Feed-forward is exact when the two match:

```
MIN_DUTY        = d0
MAX_WHEEL_SPEED = slope * (1 - MIN_DUTY)       (= speed at full duty)
```

**Procedure**

1. Put the robot on a box, wheels free.
2. Feed-forward only, two speeds:
   ```
   cd /workspace/pid
   python3 step_test.py --kp 0 --ki 0 --kd 0 --no-ramp --speeds 0.15 0.25 --hold 3 --name ff_only
   ```
3. For each wheel, average `*_measured` over the last 1 s of each step in
   `results/ff_only.csv`. Convert each step's effort to duty with the
   `MIN_DUTY` that was flashed: `duty = MIN_DUTY + (1 - MIN_DUTY) * effort`.
4. Fit a line through the two (duty, speed) points per wheel:
   `slope = (v2 - v1) / (duty2 - duty1)`, `d0 = duty1 - v1 / slope`.
5. Set `MIN_DUTY` to d0 (round up slightly) and each wheel's
   `MAX_WHEEL_SPEED_*` to `slope * (1 - MIN_DUTY)`. Rebuild and flash (step 6).
6. Check: rerun step 2 as `ff_only_v2`. Steady error should be within about
   ±5 % on both wheels. Then
   `python3 step_test.py --kp 0 --ki 0 --kd 0 --no-ramp --speeds 0.03 0.05 --hold 3 --name slow_v2`:
   both wheels must turn. If one stalls, raise `MIN_DUTY` by 0.03.

2026-10-26 run (at D = 0.0668): left slope 0.545, right 0.519, d0 ≈ 0.04 for
both, giving `MIN_DUTY` 0.05 and MAX 0.52 / 0.50.

**Why `MIN_DUTY` must not be too high.** Near zero effort the duty jumps from
0 to ±`MIN_DUTY`. If that jump is worth more speed than the controller is
trying to hold, the loop limit-cycles. With the original `MIN_DUTY` 0.40 the
right wheel already ran at about 0.18 m/s at the minimum duty, so it
sawtoothed at 0.15 m/s and rocked back and forth after every stop
(`results/kp3_p_only.png`). For the same reason a zero setpoint now switches
the motor off directly instead of servoing toward 0.

## 2. PID gains (on the floor)

1. Robot on the floor with about 1 m free in front and behind.
2. For each candidate gain set, run a forward and a reverse test so the robot
   ends where it started. Include 0.05 m/s: it is the speed `move_test`
   approaches its targets at.
   ```
   cd /workspace/pid
   python3 step_test.py --kp 3 --ki 5 --kd 0.05 --no-ramp --speeds 0.05 0.15 0.25 --hold 1.2 --name floor_kp3_ki5_kd0.05_fwd
   python3 step_test.py --kp 3 --ki 5 --kd 0.05 --no-ramp --speeds -0.05 -0.15 -0.25 --hold 1.2 --name floor_kp3_ki5_kd0.05_rev
   ```
3. Compare overshoot, settling time and steady error from the printed tables,
   and check the effort plot for chatter (too much Kd or Kp).
4. Floor feed-forward check: steady effort should be within about 15 % of
   `setpoint / MAX_WHEEL_SPEED`. Much more means step 1 needs redoing.
5. Put the winner in `DEFAULT_KP/KI/KD` and send it live with `set_gains.py`.

2026-10-27 floor sweep (fwd + rev, 0.05/0.15/0.25 m/s):

| Kp / Ki / Kd | Overshoot | Settle | Steady error |
|---|---|---|---|
| 0.5 / 5 / 0 | 5–12 % | 0.3–1.1 s | 1–5 % |
| 1 / 3 / 0 | 3–9 % | 0.1–1.1 s | ≈ 4 % |
| 1 / 5 / 0 | 4–13 % | 0.4–1.2 s | 1–4 % |
| 2 / 5 / 0 | 4–13 % | 0.1–1.1 s | ≈ 1 % |
| 2 / 10 / 0 | 7–20 % | 0.2–1.0 s | 1–2 % |
| **3 / 5 / 0.05** | **2–8 %** | 0.1–1.1 s | 1–2 % |

Floor texture adds about ±5 % of noise to the overshoot figures, so treat
differences smaller than that as ties.

## 3. Wheel diameter D (tape measure)

`move_test.py straight` stops when odometry says the distance is done, and it
prints the odometry distance 1 s after stopping, so coasting is included.

1. Mark a start line at the axle and a 1 m line ahead.
2. Three times: place the robot on the start mark facing forward, run
   ```
   cd /workspace/odometry
   python3 move_test.py straight 1.0
   ```
   and record the `odom` forward value and the true axle travel from the tape.
3. Compute with the D the node was running:
   ```
   D_new = D_used * (sum of tape) / (sum of odom)
   ```
   Use the odom value, not the commanded 1.000 m.
4. Reading the result:
   - odom ≈ tape, both past 1 m: stopping overshoot, D is fine.
   - odom ≈ 1.00, tape differs: D is wrong; apply the formula.

2026-10-27 runs at D = 0.0668:

| Run | odom (m) | tape (m) |
|---|---|---|
| 1 | 0.999 | 0.985 |
| 2 | 0.999 | 0.985 |
| 3 | 1.000 | 0.988 |
| Sum | 2.998 | 2.958 |

D_new = 0.0668 × 2.958 / 2.998 = **0.0659 m**.

## 4. Wheel separation L (IMU reference)

The BNO055 runs in IMU mode (gyroscope + accelerometer, no magnetometer, see
`bno055.c`), so the motors cannot distort its heading. It publishes
`/pico/imu/heading` in degrees, counter-clockwise positive, at about 9 Hz.
That makes it a better rotation reference than tape on the floor.

### 4.1 Measure

```
python3 /workspace/odometry/imu_turn_cal.py <L_ccw used> <L_cw used> 170 3
```

The script drives odometry-controlled 170° turns, alternating left and right,
waits 0.8 s after each turn for the robot and IMU to settle, and prints for
each direction:

```
L_new = L_used * (odom angle / IMU angle)
```

If odometry reads more degrees than the IMU, L is too small. Use turns below
180°: `move_test`'s turn cannot tell +180° from −180°.

### 4.2 Iterate

Restart the odometry node with the new L values and run the script again.
Stop when the odom/IMU ratio is within about 0.5 % for both directions. That is
the run-to-run noise level, about 1° per 170° turn.

### 4.3 After any change to D

Odometry's turn angle is proportional to D / L, so scale both separations by
the same factor as D, then rerun 4.1 once to confirm:

```
L_new = L_old * D_new / D_old
```

2026-10-27 runs:

| Round | D | L_ccw / L_cw used | odom/IMU ccw / cw | Result |
|---|---|---|---|---|
| 1 | 0.0668 | 0.1211 / 0.1350 (old tape values) | 1.117 / 1.013 | 0.1352 / 0.1367 |
| 2 | 0.0668 | 0.1352 / 0.1367 | 0.995 / 0.993 | 0.1345 / 0.1357 |
| 3 | 0.0659 | 0.1327 / 0.1339 (rescaled, 4.3) | 1.002 / 1.006 | **0.1330 / 0.1346** |

The old tape-based L_ccw made odometry over-read left turns by 11 %:
commanded 170° turns were really about 152°.

`WHEEL_SEPARATION_M` in the firmware is used only to turn (v, ω) commands into
wheel speeds. Set it to the mean of the two values.

## 5. Update the firmware and verify

### 5.1 Firmware constants

When D changes, update in `firmware/pico_pid/wheel_control.c`:

- `WHEEL_DIAMETER_M` = D_new
- `MAX_WHEEL_SPEED_*` multiplied by D_new / D_old. Measured speeds scale with
  D, so the feed-forward scale must scale with them.
- `WHEEL_SEPARATION_M` = mean of L_ccw and L_cw

### 5.2 Build and flash

VS Code: **Raspberry Pi Pico: Compile Project**. Or, *host*, from
`firmware/pico_pid/build`:

```
C:/Users/vince/.pico-sdk/ninja/v1.13.2/ninja.exe
```

Then hold BOOTSEL, plug in the Pico and copy `build/pico_pid.uf2` to it. The
gains reset to `DEFAULT_KP/KI/KD` on restart.

### 5.3 Verify

```
cd /workspace/odometry
python3 move_test.py straight 1.0      # tape should read 1.000 ± 0.01 m
python3 move_test.py square 1.0        # compare odom end pose with tape
ros2 topic echo --once --field data /pico/imu/heading   # before and after the square
```

- The IMU heading change over the square should match odometry's within
  about 1° (0.3 % of 360°).
- If the *odometry* end pose itself is far from (0, 0), the square did not
  close because `move_test`'s turns coasted 1–2° past target. That is a test
  script limitation, not a calibration error; rerun. Run 1 of the 2026-10-27
  check ended at odom (−0.107, 0.038, −4.3°); run 2 at (0.010, −0.015, +1.3°),
  with the IMU agreeing to 0.9°.
- If odometry closes but the tape does not, D (straight-line error) or L
  (heading error) needs another pass.

## Files

| File | Purpose |
|---|---|
| `pid/step_test.py` | Step response test, CSV and PNG in `pid/results/` |
| `pid/set_gains.py` | Send gains, feed-forward and ramp settings live |
| `odometry/odometry_node.py` | Wheel odometry, takes D and L as parameters |
| `odometry/move_test.py` | Odometry-driven straight, turn and square moves |
| `odometry/imu_turn_cal.py` | Separation calibration against the IMU (step 4) |
| `firmware/pico_pid/wheel_control.c` | All firmware calibration constants |
| `pid/results/floor_*.png` | 2026-10-27 floor PID sweep |

## 6. Recalibration with the pen stage fitted (2026-11-22)

The pen stage made the car heavier, and the left gear motor now turns with noticeably more
friction than the right (felt by hand; nothing rubs). Measured on the floor, battery 12.0 V:

| Step | Tool | Result |
|---|---|---|
| Speed loop before | `scripts/wheel_pid_check.py` | left wheel 8-26 % slow, right within 4 %; left turns: wheels 69 deg vs IMU 83 deg |
| Feed-forward fit (PID off) | `scripts/ff_fit.py` | left gives 0.236 m/s per unit duty, right 0.423 (left about 56 % of right); no motion at duty 0.088, so MIN_DUTY 0.05 kept; fitted max speed L 0.253, R 0.377, left then raised 6 % to 0.268 |
| Speed loop after | `scripts/wheel_pid_check.py` | left within +4..+10 %, right within 2 %; 90 deg turns: wheels 87.9 / -88.7, IMU 86.0 / -88.3 deg |
| Wheel separation | `scripts/track_cal.py` (4 half turns in place, BNO055 reference) | 0.1327 m, spread 0.7 mm, left 0.1328 / right 0.1325 |
| IMU noise at rest | 15 s still, 49 Hz | gyro z std 0.00054 rad/s, no heading drift; firmware gyro std set to 0.005 rad/s |
| Check after flashing | `wheel_pid_check.py`, `track_cal.py` | left +5..+9 %, right within 2 %, ripple <= 0.004 m/s; 90 deg turns wheels / IMU within 2-3 deg; track 0.1329 m (0.1324-0.1335) |
| Ki 10 tried live, rejected | `wheel_pid_check.py` | at 0.05 m/s both wheels oscillated (ripple 0.016 m/s, ~100 % overshoot); left excess unchanged (+5..+8 %), so it is not integral-limited. Ki stays 5 |

The firmware takes the wheel tuning live as an 8-value message on `/pico/imu/std`:
`[kp, ki, kd, feed_forward 0/1, ramp 0/1, max_speed_left, max_speed_right, min_duty]`
(a negative gain or a speed/duty of 0 keeps the current value). The micro-ROS library allows
three subscriptions, all used, so the tuning shares that topic. If the left motor is replaced,
run `ff_fit.py` again.

## 7. New gear motors (2026-11-29)

Both gear motors were replaced by the all-metal-gearbox version of the same type: 1:90, hall
encoder with 12 pulses per motor turn, 113 rpm with no load at 12 V, encoder supply 3.3 to 5 V
(Amazon B0GHYFZ2SQ). The wheels are the same. Checked against the lidar position and the IMU,
the encoder scale is within 1 % of the old one (7.5). What had to be redone: the feed-forward
and the integral gain. The new encoders also leave plain quadrature decoding little margin,
and a large count loss was seen once (7.1); the firmware now counts with a repaired decoder
as a safeguard.

Every number below was measured on the paper_test sheet with the car's own lidar position
(taken while standing still, so it does not depend on the wheels) and the BNO055 heading as
the reference.

### 7.1 The encoders and the repaired decoder

What a capture of the four encoder pins showed at 0.15 m/s (diagnostic port `enc`, 100 ms windows):

| | Low for this part of a cycle (a clean encoder: 50 %) | Low pulses of A and B overlap for |
|---|---|---|
| Left encoder | A 23 %, B 35 % | 6 to 10 % of a cycle (63 to 102 us) |
| Right encoder | A 36 %, B 42 % | about 14 % of a cycle (170 us) |

Plain x4 quadrature takes the direction from that overlap. In a cycle without it the pins read
A low, A high, B low, B high, which x4 counts as +1 -1 -1 +1: nothing, and no error either. The
same would happen if one channel's pulse were missing. So these encoders leave x4 little
margin.

| When | x4 counts lost |
|---|---|
| 2026-11-29 22:18 to 22:44, 0.10 to 0.15 m/s | right wheel forward 13 to 31 %, left wheel backward 3 to 7 % (up to 0.07 m/s: none) |
| After the restart of 2026-11-29 23:20: cold, after a 4 min patrol, 45 min powered, after the flash | none: over eight 100 ms windows at 0.15 and 0.25 m/s the Pico counted 4 counts per recorded pulse pair, within 2 counts |

The loss of 22:18 to 22:44 was real: the IMU and the lidar agreed that the car had turned
+11.8 degrees in a run where the wheel counts said -13.6. It made the speed loop over-drive the
wheel that under-reported (told to drive straight at 0.10 m/s, the car curved 59 degrees in
0.37 m). It could not be reproduced after the car had been off for 22 minutes, its trigger is
not known, and the pins were never recorded in that state. The Wi-Fi link was clean during
those runs and the count of impossible transitions stayed low, so it was not missed interrupts.

A caution about the pin captures (`enc` on the diagnostic port): the capture loop is itself
interrupted by the encoder interrupts, so two edges a few microseconds apart can be recorded
late or out of order. Decoded offline, the captures come out 1 % short of the pulses they
contain. That is the capture, not the car: the interrupt decoder on the Pico counted every
pulse pair in the same windows. The duty and
overlap figures above are medians and are not affected.

The firmware now counts with `ENCODER_MODE_REPAIRED` (`encoder_decode.h`): x4 as before, plus
two rules that only apply while the wheel is driven and add steps in the driven direction.

1. A low pulse ended and the other channel is at the level it had when the pulse began: the
   pulse's two x4 steps cancelled, so 2 steps are added.
2. A channel completed two low pulses less than 3 ms apart with none on the other channel in
   between: the other channel missed a pulse, so 2 more steps are added.

Pulses shorter than 30 us are left out of both rules. They are noise: the motor PWM couples
spikes of under a microsecond into the encoder lines (300 to 585 extra edge events on the left
B line per backward run at 1.2 kHz, 35 to 157 at 20 kHz; a pin poll with 1 us resolution does
not see them).

This decoder is a safeguard against the signal failure that fits the loss of 22:18 (valid
transitions, few errors, counts short). It has not met that failure on the car.

| Check | Result |
|---|---|
| C decoder compiled for the PC against a Python model of the rules | identical counts on 372 inputs: 60 captures, 12 made-up signals with a known answer (no overlap, nested pulses, missing pulses, one channel dead, spikes, a wheel pushed by hand, a wheel rocking at rest), 300 random pulse shapes |
| On the car, healthy signals (2026-11-30 00:47, eight moves, 0.05 to 0.25 m/s and turns) | counts equal plain x4 within 2 counts per move; the rules applied 0 or 1 time per move |

Reading the decoder on the car: the Pico's console prints once a second
`Encoders: decoder L 4 R 4 | plain x4 ... | no-overlap repairs ... | missing-pulse repairs ...`.
A few per cent of the counts as repairs is normal for these encoders. On the diagnostic port
(TCP 20109), `encmode 0 0` switches to plain x4 for a comparison and `encmode 4 4` back,
`edges` prints the counters, and `enc 100` records the pins for 100 ms.

### 7.2 Feed-forward

`ff_fit.py` (PID off, car on the sheet, battery 12.2 V), speed = slope * (duty - breakaway):

| PWM | Left: slope, breakaway | Right: slope, breakaway | MIN_DUTY, MAX left / right |
|---|---|---|---|
| 1.2 kHz (in use) | 0.518 m/s, 0.028 | 0.508 m/s, 0.043 | 0.028, 0.503 / 0.466 |
| 20 kHz (tried) | 0.518 m/s, 0.038 | 0.539 m/s, 0.056 | 0.038, 0.498 / 0.483 |

The constants of the old motors (0.268 / 0.377, MIN_DUTY 0.05) asked for 88 % too much duty
on the left wheel and 24 % too much on the right.

### 7.3 Gains

From the Pico's own log of every control step, with
the new feed-forward, 1.2 kHz:

| Kp / Ki / Kd | 0.05 to 0.15 m/s | 0.01 to 0.02 m/s and turns at 0.2 rad/s |
|---|---|---|
| 3 / 5 / 0.05 | speed within 3 %, overshoot 5 to 11 % | wheels up to 2.4 mm from the commanded distance; a straight command turned up to 1.6 deg; 45.8 deg turn gave 43.9 |
| 3 / 10 / 0.05 | same | within 1.0 mm; 0.4 deg; 45.0 deg |
| **3 / 20 / 0.05** | same, overshoot 6 to 13 % | within 0.9 mm; 0.3 deg; 45.2 deg |
| 5 / 15 / 0.05 | not run | as 3 / 20, with more effort noise |

No setting showed ringing. The remaining 6 to 13 % overshoot comes from the 0.5 m/s2 setpoint
ramp, not from the gains: it is the same for Ki 5, 10 and 20.

### 7.4 Before and after

Same test sequence, firmware constants of the old motors against the new
ones, both with the new motors:

| | Old constants | New constants |
|---|---|---|
| Wheel speed against the command | left 12 to 19 % fast, right 5 to 8 % fast | both within 0 to 2.3 % |
| Overshoot after a start | left 33 to 41 %, right 16 to 25 % | 6 to 13 % |
| Wheel ahead of its commanded distance after a move | left 22 to 45 mm, right 8 to 19 mm | up to 5 mm, both wheels alike |
| 0.15 m/s straight for 1.6 s | turned 9.3 and 10.4 deg | turned 0.3 and 0.1 deg |
| 0.05 m/s straight for 3 s, 0.150 m commanded | 0.168 m, turned 7.1 deg | 0.152 m, turned 1.5 deg |
| Turn on the spot, 90 deg commanded | 103.7 and 102.5 deg | 92.0 and 92.3 deg |
| Pen-up job, four lines: lateral error (rms / max) | 2.7 to 4.6 / 6.0 to 7.7 mm (2026-11-29 22:18) | 1.0 to 2.0 / 2.7 to 4.7 mm (2026-11-30 00:19) |

With the old motors the same job had 8.7 to 10.9 mm rms (take ink6, 2026-11-29 18:13).
The "new constants" column was measured with the values sent live to the build of 22:55.

After flashing the build of 2026-11-30 00:11 (constants built in, repaired decoder), 00:46 to
01:06, battery 12.1 to 12.3 V:

| Check | Result |
|---|---|
| `startup_check.py --no-camera` | passed |
| Wheel speed at 0.05 and 0.15 m/s | within 1.6 %, overshoot 10 to 16 %, wheels within 5.5 mm of the commanded distance |
| Straight commands, 0.01 to 0.15 m/s | turned 0.3 to 0.8 deg |
| 90 deg turns at 1.0 rad/s; 45.8 deg turns at 0.2 rad/s | 92.8 and 93.0 deg; 45.3 and 45.2 deg |
| Pen-up job, four lines and back to the dock | all done; lateral error 0.8 to 1.7 mm rms, 1.6 to 3.0 mm max; 154 s |

### 7.5 Distance scale and track with the new gearboxes

| Measurement (flashed build, 2026-11-30 00:57) | Result |
|---|---|
| Four straight runs of 1.14 m at 0.15 m/s, lidar distance against wheel counts | the car travels 0.5 to 1.2 % farther than the counts say (mean 0.8 %) |
| `track_cal.py`, four half turns against the IMU | track 0.1318 m, spread 0.4 mm (constant in use: 0.1327) |

Both fit one cause: the new gearboxes give about 0.7 % fewer counts per wheel turn than the
old ones, with the wheels and the real track unchanged (0.1318 * 1.007 = 0.1327). In this
document's terms the effective D is about 0.0664 m instead of 0.0659, with L left at 0.1327.

The constants were not changed. The effect is 0.7 % on distance and on turn angle from the
wheels alone, the lidar corrects it ten times a second, and D is set from a tape measure here
(section 3), not from the car's own lidar. To settle it: one tape run as in section 3, then
put D in `wheel_control.c`, `sim/robot/cad_offsets.yaml` and `localization.launch.py`, and
leave L alone.

Short moves show a second, smaller effect that is not a scale error: 2 to 3 mm per stop,
with a sign that depends on the speed and on the direction of the previous move (gear
backlash and coasting). It makes a 0.25 m move read 1 to 2 % long at 0.15 m/s and up to 1 %
short at 0.03 m/s.

### 7.6 How to repeat

In `localization/scripts/`, run in the ros2 container with the lidar, system and perception
launches up. The car moves, pen up.

| Tool | What it does |
|---|---|
| `ff_fit.py` | the feed-forward line per wheel (it sends the car's tuning back afterwards) |
| `track_cal.py` | track from half turns against the IMU (section 6) |

After a motor change: check the counts against the lidar first (the console's `Encoders:`
line and `edges` on the diagnostic port), then `ff_fit.py`, then the gains, then put the
constants in `wheel_control.c` and flash.

### 7.7 Left open

- The trigger of the 13 to 31 % count loss of 2026-11-29 22:18 to 22:44 is unknown, and the
  pins were not recorded in that state. If it comes back: the console's `Encoders:` line shows
  the repair counters climbing, and `enc 100` on the diagnostic port records the pins.
- Effective wheel diameter with the new gearboxes (7.5): a tape run is still to be done.
- 20 kHz PWM cuts the spikes on the encoder lines to about a fifth and gave the same control
  accuracy. It was not adopted, to change no more than needed the night before the demo
  (`pwm 20000` on the diagnostic port tries it live; the feed-forward values are in 7.2).
- One MIN_DUTY serves both wheels although the right one starts at 0.043. A dead zone per wheel
  would make the right wheel's feed-forward exact at 0.05 m/s; the integral term covers it now.
- The encoders run on 3.3 V, the bottom of their rated range. Whether 5 V would give cleaner
  pulses was not tried (the outputs would then need a check against the Pico's input limits).

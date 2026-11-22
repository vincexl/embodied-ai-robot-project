# Robot calibration procedure

How the course robot's wheel-speed PID, wheel diameter and wheel separation
were calibrated, in the order they must be done. Last full run: 2026-10-27; feed-forward,
wheel separation and IMU noise redone on 2026-11-22 with the pen stage fitted (section 6).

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
| `MIN_DUTY` | 0.05 | `wheel_control.c` |
| `MAX_WHEEL_SPEED_LEFT_MPS` / `RIGHT` | 0.268 / 0.377 (on the floor, loaded; lifted 2026-10-27: 0.513 / 0.493) | `wheel_control.c` |
| Kp / Ki / Kd | 3 / 5 / 0.05 | `DEFAULT_KP/KI/KD` in `wheel_control.c` |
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


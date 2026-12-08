"""The simulated Pico's logic, without ROS or Gazebo, so it can be unit-tested (SM-4, SM-6).

Claude-written, 2026-11-20. Mirrors the car firmware in project/firmware/pico_fusion_lidar/:
  - PenStage       pen_stage.c: commands 0 up / 1 down / 2 home, states 0..5, the 2 s
                   pen-down watchdog, homing at power-on. Moves take MOVE_TIME_S (60 steps
                   at 100 steps/s on the real stage) and report state 2 (moving) meanwhile;
                   homing reports state 3.
  - DriveControl   wheel_control.c: (v, w) clamped to 0.30 m/s and 1.5 rad/s, split into
                   wheel speeds, each ramped at 0.5 m/s^2; no command for 500 ms -> target 0.
                   Status 0 stopped, 1 driving, 2 timeout stop.
  - TickCounter    encoders.c: wheel joint angle (rad) -> total x4 counts (4320 per turn),
                   both wheels counting up when the robot drives forward.
All times are in seconds and passed in by the caller, so tests can step a fake clock.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

# ----- pen stage (pen_stage.h, pen_config.h) -----
PEN_CMD_UP, PEN_CMD_DOWN, PEN_CMD_HOME = 0, 1, 2
PEN_UP, PEN_DOWN, PEN_MOVING, PEN_HOMING, PEN_NOT_HOMED, PEN_FAULT = 0, 1, 2, 3, 4, 5
PEN_DOWN_POSITION = 60         # PEN_SPAN_STEPS + PEN_PRESS_STEPS (0): steps from the top edge
PEN_STEP_RATE_HZ = 100.0
PEN_STEPS_PER_MM = 6.67        # pen_config.h: 20 steps/rev / 3 mm lead
MOVE_TIME_S = PEN_DOWN_POSITION / PEN_STEP_RATE_HZ   # 0.6 s
HOME_TIME_S = 0.8              # homing from an unknown position: a little longer than a move
WATCHDOG_S = 2.0               # PEN_WATCHDOG_MS


@dataclass
class PenStage:
    """Pen-lift stage state machine. Call update(now) often (the node does it at 50 Hz)."""

    move_time: float = MOVE_TIME_S
    home_time: float = HOME_TIME_S
    watchdog: float = WATCHDOG_S
    homed: bool = False
    pen_down: bool = False       # the last finished move was a pen-down
    job: str = "none"            # none, home, up, down
    job_start: float = 0.0
    job_from: int = 0            # position when the job started
    position: int = 0
    last_down: float = -1e9
    log: list = field(default_factory=list)   # messages, like the firmware's printf ring

    def start(self, now: float) -> None:
        """Power-on: the firmware starts homing at once (pen_stage_init)."""
        self._start_job("home", now)

    def _start_job(self, job: str, now: float) -> None:
        self.job, self.job_start, self.job_from = job, now, self.position

    def command(self, cmd: int, now: float) -> None:
        """/pico/pen/cmd callback (pen_stage_command)."""
        if cmd == PEN_CMD_HOME:
            self.pen_down = False
            self._start_job("home", now)
            self.log.append("pen: homing")
        elif cmd == PEN_CMD_DOWN:
            self.last_down = now           # also the watchdog keep-alive
            if not self.homed or self.job == "home":
                self.log.append("pen: down refused, not homed (send 2 to home)")
            elif self.job == "down" or (self.job == "none" and self.pen_down):
                pass                       # already down or on its way
            else:
                self._start_job("down", now)
        elif cmd == PEN_CMD_UP:
            self._request_up(now)
        elif 100 <= cmd <= 130 or 200 <= cmd <= 275:
            pass                           # press / pen-down depth settings: no effect in the simulator
        else:
            self.log.append("pen: unknown command (0 up, 1 down, 2 home)")

    def _request_up(self, now: float) -> None:
        if not self.homed:
            self._start_job("home", now)
            self.log.append("pen: up while not homed, homing")
            return
        if self.job == "none" and not self.pen_down:
            return                         # already up
        if self.job == "up":
            return
        self._start_job("up", now)         # "up" replaces a pen-down in progress

    def _down_or_going(self) -> bool:
        return self.job == "down" or (self.job == "none" and self.pen_down)

    def update(self, now: float) -> None:
        """Watchdog, then advance the job in progress (the firmware's step timer)."""
        if self._down_or_going() and now - self.last_down > self.watchdog:
            self.log.append(f"pen watchdog: no down command for {int(self.watchdog * 1000)} ms, lifting")
            self._request_up(now)
        if self.job == "none":
            return
        elapsed = now - self.job_start
        if self.job == "home":
            frac = min(1.0, elapsed / self.home_time)
            self.position = round(self.job_from * (1.0 - frac))
            if elapsed >= self.home_time:
                self.position, self.homed, self.pen_down, self.job = 0, True, False, "none"
                self.log.append("pen homed: top edge found, position set to 0")
            return
        target = PEN_DOWN_POSITION if self.job == "down" else 0
        # Same step rate both ways: the time depends on how far the carriage has to go.
        steps = abs(target - self.job_from)
        duration = self.move_time * steps / PEN_DOWN_POSITION
        frac = 1.0 if duration <= 0 else min(1.0, elapsed / duration)
        self.position = round(self.job_from + (target - self.job_from) * frac)
        if frac >= 1.0:
            self.pen_down = self.job == "down"
            self.job = "none"
            self.log.append(f"pen {'down' if self.pen_down else 'up'} at position {self.position}")

    def state(self) -> int:
        """data[2] of /pico/drive/status (pen_stage_state)."""
        if self.job == "home":
            return PEN_HOMING
        if not self.homed:
            return PEN_NOT_HOMED
        if self.job != "none":
            return PEN_MOVING
        return PEN_DOWN if self.pen_down else PEN_UP

    def ink_on_floor(self) -> bool:
        """True while the tip touches the floor: only in the finished down state."""
        return self.state() == PEN_DOWN


# ----- drive (wheel_control.c) -----
MAX_LINEAR_MPS = 0.30
MAX_ANGULAR_RPS = 1.50
MAX_ACCEL_MPS2 = 0.50
COMMAND_TIMEOUT_S = 0.5
DRIVE_STOPPED, DRIVE_DRIVING, DRIVE_TIMEOUT = 0, 1, 2


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


@dataclass
class DriveControl:
    """cmd_vel -> ramped wheel speed setpoints, with the 500 ms command watchdog."""

    track: float = 0.1338
    left_target: float = 0.0
    right_target: float = 0.0
    left: float = 0.0              # ramped setpoints (m/s): what the PID makes the wheels do
    right: float = 0.0
    last_command: float | None = None
    last_update: float | None = None
    status: int = DRIVE_STOPPED

    def command(self, v: float, w: float, now: float) -> None:
        v, w = clamp(v, MAX_LINEAR_MPS), clamp(w, MAX_ANGULAR_RPS)
        self.left_target = v - w * self.track / 2.0
        self.right_target = v + w * self.track / 2.0
        self.last_command = now

    def update(self, now: float) -> tuple[float, float]:
        """One control step. Returns the robot (v, w) to send to the simulated motors."""
        if self.last_update is None:
            self.last_update = now
            return self.twist()
        dt = now - self.last_update
        self.last_update = now
        if dt <= 0:
            return self.twist()
        timed_out = self.last_command is None or now - self.last_command > COMMAND_TIMEOUT_S
        if timed_out:
            self.left_target = self.right_target = 0.0
        step = MAX_ACCEL_MPS2 * dt
        self.left += clamp(self.left_target - self.left, step)
        self.right += clamp(self.right_target - self.right, step)
        moving = self.left != 0.0 or self.right != 0.0
        if moving:
            self.status = DRIVE_DRIVING
        elif timed_out and self.last_command is not None:
            self.status = DRIVE_TIMEOUT
        else:
            self.status = DRIVE_STOPPED
        return self.twist()

    def twist(self) -> tuple[float, float]:
        return (self.left + self.right) / 2.0, (self.right - self.left) / self.track


# ----- encoders -----
COUNTS_PER_REV = 4320


@dataclass
class TickCounter:
    """Wheel joint angles (rad, continuous) -> total encoder counts, as the Pico reports them.

    slip_std adds realistic odometry noise: each update's angle change is scaled by
    (1 + N(0, slip_std)), like a wheel that slips a little. scale models a diameter error.
    """

    counts_per_rev: int = COUNTS_PER_REV
    slip_std: float = 0.0
    scale: float = 1.0
    seed: int | None = None
    _last: float | None = None
    _total: float = 0.0

    def __post_init__(self) -> None:
        self._rng = random.Random(self.seed)

    def update(self, angle: float) -> int:
        if self._last is None:
            self._last = angle
            return int(math.floor(self._total))
        delta = angle - self._last
        self._last = angle
        if self.slip_std > 0.0:
            delta *= 1.0 + self._rng.gauss(0.0, self.slip_std)
        self._total += delta * self.scale * self.counts_per_rev / (2.0 * math.pi)
        return int(math.floor(self._total))

    @property
    def counts(self) -> int:
        return int(math.floor(self._total))


def counts_to_meters(counts: int, wheel_diameter: float = 0.0659,
                     counts_per_rev: int = COUNTS_PER_REV) -> float:
    """Inverse used by tests: the odometry node's m_per_count."""
    return counts * math.pi * wheel_diameter / counts_per_rev


# ----- lidar (my_rplidar lidar_node.cpp) -----
LIDAR_RANGE_MIN = 0.12
LIDAR_RANGE_MAX = 12.0


def filter_ranges(ranges: list[float], range_min: float = LIDAR_RANGE_MIN,
                  range_max: float = LIDAR_RANGE_MAX) -> list[float]:
    """Returns under range_min (the car's own parts) and no-returns become +inf, as on the car."""
    out = []
    for r in ranges:
        if math.isnan(r) or r < range_min or r > range_max:
            out.append(math.inf)
        else:
            out.append(float(r))
    return out


def pen_lift_m(position: int) -> float:
    """Carriage drop below the top edge (pen up), metres, for pen_lift_joint in Gazebo.
    position = steps from the top edge, as /pico/drive/status reports it (0 up, 60 down).
    Added 2026-11-21 (Claude-written)."""
    return max(0, position) / PEN_STEPS_PER_MM / 1000.0

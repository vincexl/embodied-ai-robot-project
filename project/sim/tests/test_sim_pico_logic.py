"""Unit tests for the simulated Pico (SM-4, SM-6): pen state machine, watchdog, drive ramp
and timeout, tick conversion, lidar filter. No ROS, no Gazebo.

Claude-written, 2026-11-20. Run: python3 -m pytest project/sim/tests -q
"""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from sim_pico_logic import (  # noqa: E402
    COUNTS_PER_REV, DRIVE_DRIVING, DRIVE_STOPPED, DRIVE_TIMEOUT, PEN_CMD_DOWN, PEN_CMD_HOME,
    PEN_CMD_UP, PEN_DOWN, PEN_DOWN_POSITION, PEN_HOMING, PEN_MOVING, PEN_NOT_HOMED, PEN_UP,
    DriveControl, PenStage, TickCounter, counts_to_meters, filter_ranges)

DT = 0.02   # the node's 50 Hz step


def run(stage: PenStage, t0: float, t1: float, keepalive: float | None = None) -> float:
    """Step the stage from t0 to t1; optionally resend pen-down every `keepalive` s."""
    t, next_keep = t0, t0
    while t < t1 - 1e-9:
        t += DT
        if keepalive is not None and t >= next_keep:
            stage.command(PEN_CMD_DOWN, t)
            next_keep = t + keepalive
        stage.update(t)
    return t


def homed_stage() -> PenStage:
    s = PenStage()
    s.start(0.0)
    run(s, 0.0, 1.0)
    return s


def test_power_on_homes_then_up():
    s = PenStage()
    assert s.state() == PEN_NOT_HOMED
    s.start(0.0)
    assert s.state() == PEN_HOMING
    run(s, 0.0, 1.0)
    assert s.state() == PEN_UP and s.position == 0


def test_down_refused_before_homing():
    s = PenStage()
    s.command(PEN_CMD_DOWN, 0.0)
    s.update(0.02)
    assert s.state() == PEN_NOT_HOMED
    assert any("refused" in m for m in s.log)


def test_down_takes_0_6_s_through_moving():
    s = homed_stage()
    s.command(PEN_CMD_DOWN, 1.0)
    s.update(1.02)
    assert s.state() == PEN_MOVING
    s.update(1.58)
    assert s.state() == PEN_MOVING and not s.ink_on_floor()
    s.update(1.61)
    assert s.state() == PEN_DOWN and s.position == PEN_DOWN_POSITION
    assert s.ink_on_floor()


def test_up_takes_0_6_s():
    s = homed_stage()
    s.command(PEN_CMD_DOWN, 1.0)
    run(s, 1.0, 1.7)
    s.command(PEN_CMD_UP, 1.7)
    s.update(1.72)
    assert s.state() == PEN_MOVING
    run(s, 1.72, 2.32)
    assert s.state() == PEN_UP and s.position == 0


def test_watchdog_lifts_after_2_s_without_down():
    s = homed_stage()
    s.command(PEN_CMD_DOWN, 1.0)
    t = run(s, 1.0, 2.9)
    assert s.state() == PEN_DOWN          # 1.9 s after the last down: still down
    t = run(s, t, 3.06)
    assert s.state() == PEN_MOVING         # 2 s passed: lifting
    assert any("watchdog" in m for m in s.log)
    run(s, t, 3.8)
    assert s.state() == PEN_UP


def test_keepalive_every_second_keeps_pen_down():
    s = homed_stage()
    run(s, 1.0, 8.0, keepalive=1.0)
    assert s.state() == PEN_DOWN


def test_up_interrupts_down_move():
    s = homed_stage()
    s.command(PEN_CMD_DOWN, 1.0)
    run(s, 1.0, 1.3)                       # halfway down
    assert 20 < s.position < 40
    s.command(PEN_CMD_UP, 1.3)
    run(s, 1.3, 1.65)                      # half the way back takes about 0.3 s
    assert s.state() == PEN_UP and s.position == 0


def test_home_command():
    s = homed_stage()
    s.command(PEN_CMD_HOME, 1.0)
    s.update(1.02)
    assert s.state() == PEN_HOMING
    run(s, 1.02, 2.0)
    assert s.state() == PEN_UP


def test_drive_ramp_0_5_m_s2():
    d = DriveControl()
    d.update(0.0)
    d.command(0.2, 0.0, 0.0)
    v, _ = d.update(0.2)
    assert v == pytest.approx(0.1, abs=1e-6)   # 0.5 m/s^2 x 0.2 s
    assert d.status == DRIVE_DRIVING
    t = 0.2
    while t < 0.5:
        t += DT
        d.command(0.2, 0.0, t)
        v, _ = d.update(t)
    assert v == pytest.approx(0.2)


def test_drive_clamps_speed_and_turn_rate():
    d = DriveControl()
    d.update(0.0)
    d.command(1.0, 0.0, 0.0)
    assert d.left_target == pytest.approx(0.30)
    d.command(0.0, 5.0, 0.0)
    assert d.right_target == pytest.approx(1.5 * 0.1338 / 2)


def test_drive_timeout_ramps_to_stop():
    d = DriveControl()
    d.update(0.0)
    t = 0.0
    while t < 1.0:
        t += DT
        d.command(0.2, 0.0, t)
        d.update(t)
    last_cmd = t
    while t < last_cmd + 0.45:
        t += DT
        v, _ = d.update(t)
    assert v == pytest.approx(0.2)          # still within 500 ms
    while t < last_cmd + 1.5:
        t += DT
        v, _ = d.update(t)
    assert v == pytest.approx(0.0)
    assert d.status == DRIVE_TIMEOUT


def test_drive_stopped_at_start():
    d = DriveControl()
    d.update(0.0)
    d.update(0.02)
    assert d.status == DRIVE_STOPPED


def test_ticks_one_turn_is_4320_counts():
    c = TickCounter()
    c.update(0.0)
    assert c.update(2 * math.pi) == COUNTS_PER_REV
    assert c.update(4 * math.pi) == 2 * COUNTS_PER_REV
    assert counts_to_meters(COUNTS_PER_REV) == pytest.approx(math.pi * 0.0659)


def test_ticks_start_at_zero_from_any_angle():
    c = TickCounter()
    assert c.update(123.4) == 0
    assert c.update(123.4 + math.pi) == COUNTS_PER_REV // 2


def test_ticks_backwards_count_down():
    c = TickCounter()
    c.update(0.0)
    assert c.update(-2 * math.pi) == -COUNTS_PER_REV


def test_ticks_slip_noise_is_small_and_seeded():
    a, b = TickCounter(slip_std=0.01, seed=1), TickCounter(slip_std=0.01, seed=1)
    for c in (a, b):
        c.update(0.0)
        for i in range(1, 501):
            c.update(i * 0.05)
    assert a.counts == b.counts
    assert a.counts == pytest.approx(25.0 / (2 * math.pi) * COUNTS_PER_REV, rel=0.01)


def test_lidar_filter_drops_close_and_bad_returns():
    out = filter_ranges([0.05, 0.119, 0.12, 1.0, float("nan"), 13.0, float("inf")])
    assert out[:2] == [math.inf, math.inf]
    assert out[2] == 0.12 and out[3] == 1.0
    assert all(math.isinf(x) for x in out[4:])

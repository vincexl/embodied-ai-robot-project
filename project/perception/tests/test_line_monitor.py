"""Tests for the missing-line monitor (VS-4), the per-line summary (VS-5),
the planned-line selection and the MJPEG splitter (VS-1).

Claude-written (2026-11-20).
"""

import io
import math

import numpy as np
import pytest
from PIL import Image

from perception_lib.geometry import Pose2D, load_mission
from perception_lib.line_monitor import (LineMonitor, pen_mm_to_map, planned_in_pen_frame,
                                         select_planned_line)
from perception_lib.mjpeg import MjpegSplitter, decode_jpeg
from pathlib import Path

MISSION = load_mission(Path(__file__).parent / "fixtures" / "mission_paper.json")
PEN = (-0.08, 0.0)


def drive(mon, x0, x1, present_fn, step=0.005, t0=0.0):
    """Move along +x in 5 mm steps (0.05 m/s at 10 Hz), one camera frame per step."""
    x, t = x0, t0
    while x < x1 - 1e-9:
        x += step
        t += 0.1
        mon.update_odom(x, 0.0)
        mon.update_check(t, present_fn(x), 0.5, 0.1, (x - 0.12, 0.0005), "L1")
    return t


def test_line_present_no_alarm():
    mon = LineMonitor(grace_m=0.05)
    mon.update_odom(0.0, 0.0)
    mon.update_pen(1, 0.0)
    drive(mon, 0.0, 0.5, lambda x: x > 0.04)    # ink reaches the camera after 4 cm
    assert not mon.alarm


def test_missing_more_than_5cm_raises_alarm_and_pen_up_clears():
    mon = LineMonitor(grace_m=0.05)
    mon.update_odom(0.0, 0.0)
    mon.update_pen(1, 0.0)
    drive(mon, 0.0, 0.20, lambda x: x > 0.04)
    drive(mon, 0.20, 0.245, lambda x: False)    # 4.5 cm gap: still fine
    assert not mon.alarm
    drive(mon, 0.245, 0.30, lambda x: False)    # 10 cm gap in total
    assert mon.alarm
    assert mon.status()["missing_m"] == pytest.approx(0.10, abs=0.006)
    summary = mon.update_pen(0, 9.0)
    assert summary["missing_alarm"] is True and not mon.alarm


def test_short_gap_then_line_again_no_alarm():
    mon = LineMonitor(grace_m=0.05)
    mon.update_odom(0.0, 0.0)
    mon.update_pen(1, 0.0)
    drive(mon, 0.0, 0.5, lambda x: not (0.2 < x < 0.24))
    assert not mon.alarm and mon.max_missing_m < 0.05


def test_never_seen_and_dead_camera_both_alarm():
    mon = LineMonitor(grace_m=0.05)
    mon.update_odom(0.0, 0.0)
    mon.update_pen(1, 0.0)
    drive(mon, 0.0, 0.09, lambda x: False)      # grace 5 cm + 4 cm: not yet
    assert not mon.alarm
    drive(mon, 0.09, 0.11, lambda x: False)
    assert mon.alarm
    # No frames at all: odometry alone moves the count.
    mon = LineMonitor(grace_m=0.05)
    mon.update_odom(0.0, 0.0)
    mon.update_pen(1, 0.0)
    for k in range(25):
        mon.update_odom(0.005 * (k + 1), 0.0)
    assert mon.alarm


def test_pen_up_travel_is_not_counted():
    mon = LineMonitor(grace_m=0.05)
    mon.update_odom(0.0, 0.0)
    for k in range(100):
        mon.update_odom(0.01 * k, 0.0)          # 1 m of transit, pen up
    assert not mon.alarm and mon.missing_m() == 0.0


def test_summary_values():
    mon = LineMonitor(grace_m=0.05)
    mon.update_odom(0.0, 0.0)
    mon.update_pen(1, 0.0)
    rng = np.random.default_rng(0)
    x, t = 0.0, 0.0
    for k in range(100):
        x += 0.005
        t += 0.1
        mon.update_odom(x, 0.0)
        wobble = 0.001 if k == 51 else 0.0      # one 1 mm kink in the map
        off = 0.8 + rng.normal(0, 0.1)
        mon.update_check(t, k % 10 != 0, off, 0.2, (x, 0.75 + wobble), "L1")
    s = mon.update_pen(0, t)
    assert s["line_id"] == "L1" and s["frames"] == 100 and s["frames_present"] == 90
    assert s["offset_mm_mean"] == pytest.approx(0.8, abs=0.05)
    assert s["straightness_mm"] == pytest.approx(1.0, abs=0.15)
    assert s["travel_m"] == pytest.approx(0.5, abs=1e-6)


def test_select_planned_line_and_frames():
    pose = Pose2D(1.0 + 0.08, 0.75 + 0.004, math.radians(2.0))
    sel = select_planned_line(MISSION, pose, PEN)
    assert sel is not None and sel[0] == "L1"
    pen_map = pen_mm_to_map(pose, PEN, (0.0, 0.0))
    p, d = planned_in_pen_frame(pose, PEN, sel[1], sel[2])
    # The pen tip's side of L1 (y = 0.75), seen from the planned line, in mm:
    pen_left_of_line = d[0] * (0 - p[1]) - d[1] * (0 - p[0])
    assert pen_left_of_line == pytest.approx(1000 * (pen_map[1] - 0.75), abs=0.05)
    # L1 runs 2 deg clockwise of the robot heading.
    assert math.degrees(math.atan2(d[1], d[0])) == pytest.approx(-2.0, abs=0.01)
    # Heading 90 deg off the line: no match.
    assert select_planned_line(MISSION, Pose2D(1.08, 0.75, math.pi / 2), PEN) is None


def _jpeg(value: int) -> bytes:
    buf = io.BytesIO()
    Image.fromarray(np.full((24, 32), value, np.uint8)).save(buf, "JPEG")
    return buf.getvalue()


def test_mjpeg_splitter_random_chunks():
    parts = b""
    for v in (40, 200):
        j = _jpeg(v)
        parts += (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                  + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
    sp = MjpegSplitter()
    frames, i = [], 0
    rng = np.random.default_rng(3)
    while i < len(parts):
        n = int(rng.integers(1, 700))
        frames += sp.feed(parts[i:i + n])
        i += n
    assert len(frames) == 2
    assert abs(int(decode_jpeg(frames[0]).mean()) - 40) < 3
    assert abs(int(decode_jpeg(frames[1]).mean()) - 200) < 3

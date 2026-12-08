"""LC-1..LC-5 tests: ICP accuracy, outlier rejection, start-up, gating, health.

Claude-written (2026-11-20). No ROS, no Gazebo: scans are ray-cast by sim2d.
"""
from __future__ import annotations

import math

import numpy as np

from conftest import make_world
from navigation.geometry import segments_array, wrap
from navigation.icp import IcpParams, match, scan_to_points
from navigation.localizer import GlobalLocalizer, OdomBuffer
from navigation.mission import Mission
from navigation.sim2d import ANGLE_INC, ANGLE_MIN, Sim2D, SimParams


def _scan(mission, geo, pose, objects=None, sigma=0.01, seed=3):
    sim = Sim2D(mission, geo, SimParams(range_sigma=sigma, seed=seed), start=pose, objects=objects)
    return scan_to_points(sim.scan(), ANGLE_MIN, ANGLE_INC, geo.laser)


def test_icp_converges_from_offsets(paper, geo):
    """LC-1: from 5-8 cm / 5 deg off, ICP finds the true pose to a few mm."""
    segs = segments_array(paper.map_segments())
    rng = np.random.default_rng(0)
    errs = []
    for k in range(20):
        true = (0.4 + 1.1 * rng.random(), 0.45 + 0.6 * rng.random(), rng.uniform(-math.pi, math.pi))
        pts = _scan(paper, geo, true, seed=k)
        guess = (true[0] + rng.uniform(-0.08, 0.08), true[1] + rng.uniform(-0.08, 0.08),
                 true[2] + math.radians(rng.uniform(-5, 5)))
        m = match(pts, segs, guess)
        assert m.ok, m.reason
        errs.append(math.dist(m.pose[:2], true[:2]))
        assert abs(wrap(m.pose[2] - true[2])) < math.radians(0.5)
    assert np.median(errs) < 0.005 and max(errs) < 0.01, errs


def test_icp_ignores_unexpected_object_and_room_walls(paper, geo):
    """Outlier rejection: a 20 cm box next to the robot and unmapped room walls do not pull the fit."""
    segs = segments_array(paper.map_segments())
    true = (0.8, 0.62, 0.0)
    box = [(0.95, 0.66), (1.15, 0.66), (1.15, 0.78), (0.95, 0.78)]   # 4 cm beside the path
    clean = match(_scan(paper, geo, true), segs, (0.83, 0.60, 0.05))
    dirty = match(_scan(paper, geo, true, objects=[box]), segs, (0.83, 0.60, 0.05))
    assert clean.ok and dirty.ok
    assert math.dist(dirty.pose[:2], true[:2]) < 0.006
    assert math.dist(dirty.pose[:2], clean.pose[:2]) < 0.004
    assert dirty.n_points > dirty.n_inliers + 40      # the box and the walls were dropped


def test_icp_degenerate_geometry_reports_it(geo):
    """A scan of two parallel walls fixes only one direction: the match is refused, not trusted."""
    walls = Mission("walls", "x", ((-5, -1), (5, 1)), (0.0, 0.0, 0.0), [], [], [])
    from navigation.mission import Obstacle
    walls.obstacles = [Obstacle("W1", [(-5, 0.5), (5, 0.5)], "WALLS"), Obstacle("W2", [(-5, -0.5), (5, -0.5)], "WALLS")]
    sim = Sim2D(walls, geo, SimParams(room=None, range_sigma=0.005), start=(0.0, 0.0, 0.0))
    pts = scan_to_points(sim.scan(), ANGLE_MIN, ANGLE_INC, geo.laser, range_max=3.0)
    m = match(pts, segments_array(walls.map_segments()), (0.05, 0.01, 0.0))
    assert not m.ok and "degenerate" in m.reason


def test_deskew_moves_points_back():
    """Scan de-skew: a wall seen while driving at 0.15 m/s is straightened."""
    ranges = np.full(720, 1.0)
    pts0 = scan_to_points(ranges, -math.pi, 2 * math.pi / 720, (0.0, 0.0, 0.0))
    pts1 = scan_to_points(ranges, -math.pi, 2 * math.pi / 720, (0.0, 0.0, 0.0),
                          time_increment=0.1 / 720, twist=(0.15, 0.0))
    shift = (pts1 - pts0)[:, 0]
    assert abs(shift[0]) < 1e-6 and abs(shift[-1] - 0.015) < 1e-3


def test_lc2_start_pose_refined_from_scans(paper, geo):
    sim, loc, io, ex, init = make_world(paper, geo, start_offset=(0.04, -0.03, 4.0))
    assert init.ok, init.reason
    assert math.dist(init.pose[:2], sim.true[:2]) < 0.006
    assert abs(wrap(init.pose[2] - sim.true[2])) < math.radians(0.5)


def test_lc2_refuses_when_robot_is_not_on_the_dock(paper, geo):
    sim, loc, io, ex, init = make_world(paper, geo, start_offset=(0.35, 0.20, 0.0))
    assert not init.ok and init.reason
    assert loc.state == "refused" and ex.preflight() is not None


def test_lc2_refuses_without_landmarks(geo, paper):
    empty = Mission("empty", "x", paper.bounds, paper.dock, paper.lines, [], [])
    sim = Sim2D(empty, geo, SimParams(), start=paper.dock)
    loc = GlobalLocalizer(segments_array([((5.0, 5.0), (5.0, 5.1))]))
    from navigation.sim2d import SimIO
    res = SimIO(sim, loc).initialize()
    assert not res.ok and "no confident match" in res.reason


def test_lc3_gate_rejects_and_logs_a_50cm_fix():
    """S5 false update: a confident fix 50 cm off is rejected and logged; the state is unchanged."""
    loc = GlobalLocalizer(segments_array([((0, 0), (1, 0))]))
    loc.set_pose((1.0, 1.0, 0.0), (0.0, 0.0, 0.0), 0.0, sigma_xy=0.005)
    d = loc.fuse((1.5, 1.0, 0.0), np.diag([1e-6, 1e-6, 1e-6]), True, "", (0.0, 0.0, 0.0), 0.1)
    assert not d["accepted"] and d["reason"].startswith("gated")
    assert loc.x[:2] == (1.0, 1.0) and loc.n_rejected == 1 and loc.rejections[-1]["innovation_m"] == 0.5
    d = loc.fuse((1.0, 1.0, math.radians(12)), np.eye(3) * 1e-6, True, "", (0.0, 0.0, 0.0), 0.2)
    assert not d["accepted"]                  # 12 deg > 10 deg
    d = loc.fuse((1.01, 1.0, 0.0), np.eye(3) * 1e-5, True, "", (0.0, 0.0, 0.0), 0.3)
    assert d["accepted"] and loc.x[0] > 1.0


def test_lc4_health_goes_stale_after_1_5_seconds():
    loc = GlobalLocalizer(segments_array([((0, 0), (1, 0))]))
    loc.set_pose((1.0, 1.0, 0.0), (0.0, 0.0, 0.0), 10.0)
    assert loc.health(11.2)["state"] == "ok"
    h = loc.health(11.7)
    assert h["state"] == "stale" and abs(h["last_update_age_s"] - 1.7) < 1e-6


def test_lc5_health_reports_covariance_and_quality(paper, geo):
    sim, loc, io, ex, init = make_world(paper, geo)
    io.sleep(1.0)
    h = loc.health(sim.t)
    assert h["state"] == "ok" and 0 < h["sigma_xy_m"] < 0.01 and h["quality"] > 0.3
    loc.P[0, 0] = 0.05 ** 2                   # pretend the estimate became uncertain
    assert "uncertainty" in ex.preflight()


def test_odom_buffer_interpolates():
    b = OdomBuffer()
    b.add(0.0, (0.0, 0.0, 0.0))
    b.add(1.0, (1.0, 0.0, 0.2))
    assert all(abs(a - b_) < 1e-9 for a, b_ in zip(b.at(0.5), (0.5, 0.0, 0.1)))
    assert b.at(5.0) is None


def test_injected_false_update_is_gated_and_logged_as_a_row():
    """S5 hook: inject_false_update(0.5 m) goes through the gate; update_row gives W6's columns."""
    from navigation.localizer import UPDATE_COLUMNS, update_row
    loc = GlobalLocalizer(segments_array([((0, 0), (1, 0))]))
    loc.set_pose((1.0, 1.0, 0.0), (0.0, 0.0, 0.0), 0.0, sigma_xy=0.005)
    d = loc.inject_false_update(0.5, 0.0, 0.0, (0.0, 0.0, 0.0), 0.1)
    assert not d["accepted"] and d["reason"].startswith("gated") and loc.x[:2] == (1.0, 1.0)
    row = update_row(d)
    assert set(row) == set(UPDATE_COLUMNS) and row["accepted"] == 0
    assert row["dx"] == 0.5 and row["gate_dist_m"] == 0.5 and row["x"] == 1.5
    ok = update_row(loc.inject_false_update(0.01, 0.0, 0.0, (0.0, 0.0, 0.0), 0.2))
    assert ok["accepted"] == 1 and ok["reason"] == "ok"


def test_default_geometry_is_the_cad_table():
    """Without a path, load_geometry reads project/sim/robot/cad_offsets.yaml (W2)."""
    from navigation.robot import CAD_OFFSETS, load_geometry
    if not CAD_OFFSETS.exists():
        import pytest
        pytest.skip("cad_offsets.yaml not in this checkout")
    g = load_geometry()
    assert g.laser[0] == 0.0731 and g.pen == (0.1635, 0.0) and len(g.footprint) == 8


# ── D5 (W8, 2026-11-21): corrections off = dock match, then wheel + IMU only ──
from navigation.localizer import LocalizerParams  # noqa: E402


def _off_localizer():
    loc = GlobalLocalizer(segments_array([((0, 0), (1, 0))]), LocalizerParams(corrections=False))
    loc.set_pose((1.0, 1.0, 0.0), (0.0, 0.0, 0.0), 10.0, sigma_xy=0.004)   # the dock match
    return loc


def test_corrections_off_fuses_nothing_after_the_dock_match():
    loc = _off_localizer()
    d = loc.fuse((1.03, 1.0, 0.0), np.eye(3) * 1e-6, True, "", (0.0, 0.0, 0.0), 10.1)
    assert not d["accepted"] and d["reason"] == "corrections off"
    assert loc.x == (1.0, 1.0, 0.0) and loc.n_rejected == 0 and loc.n_accepted == 0
    assert loc.state == "ok"                      # never "lost" from refused fixes


def test_corrections_off_pose_is_the_dock_match_composed_with_odometry():
    loc = _off_localizer()
    (x, y, th), P = loc.global_pose((0.5, 0.0, math.radians(90)), t=12.0)
    assert (round(x, 6), round(y, 6)) == (1.5, 1.0) and abs(th - math.radians(90)) < 1e-9
    assert loc.map_to_odom() == (1.0, 1.0, 0.0)  # frozen
    assert math.isclose(math.sqrt(P[0, 0]), 0.004, rel_tol=1e-6)   # the dock match's sigma


def test_corrections_off_health_is_ok_and_says_so():
    loc = _off_localizer()
    loc.global_pose((2.0, 0.0, 0.0), t=30.0)     # 2 m driven, odometry still flowing
    h = loc.health(30.2)
    assert h["state"] == "ok" and h["corrections"] == "off"
    assert abs(h["last_update_age_s"] - 0.2) < 1e-6 and abs(h["last_lidar_fix_age_s"] - 20.2) < 1e-6
    assert h["sigma_xy_m"] < 0.01                 # the executor's LC-5 gate still accepts it
    assert h["sigma_xy_dead_reckoning_m"] > 0.03  # 2 % of 2 m: reported, not hidden
    assert loc.health(31.7)["state"] == "stale"  # odometry silent for over 1.5 s: LC-4 still applies


def test_corrections_on_is_the_default():
    loc = GlobalLocalizer(segments_array([((0, 0), (1, 0))]))
    loc.set_pose((1.0, 1.0, 0.0), (0.0, 0.0, 0.0), 10.0)
    assert loc.health(10.1)["corrections"] == "on" and "sigma_xy_dead_reckoning_m" not in loc.health(10.1)

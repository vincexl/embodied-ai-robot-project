"""Shared fixtures for the navigation tests. Claude-written (2026-11-20).

Missions: paper_test_mission.json is a snapshot of W1's maps/paper_test/mission.json
(the real paper plan); stub_mission.json is our own 4-line stub. Geometry:
cad_offsets_w2.yaml is a snapshot of W2's project/sim/robot/cad_offsets.yaml
(pen tip 0.1635 m AHEAD of the axle, footprint with the pen stage).

Run in the container:  cd /workspace/project/navigation && python3 -m pytest -p no:anyio -q tests
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))          # project/

from navigation.executor import MotionExecutor  # noqa: E402
from navigation.geometry import segments_array  # noqa: E402
from navigation.localizer import GlobalLocalizer  # noqa: E402
from navigation.mission import load_mission  # noqa: E402
from navigation.planner import Planner  # noqa: E402
from navigation.robot import load_geometry  # noqa: E402
from navigation.sim2d import Sim2D, SimIO, SimParams  # noqa: E402

FX = HERE / "fixtures"


@pytest.fixture(scope="session")
def paper():
    return load_mission(FX / "paper_test_mission.json")


@pytest.fixture(scope="session")
def stub():
    return load_mission(FX / "stub_mission.json")


@pytest.fixture(scope="session")
def geo():
    return load_geometry(FX / "cad_offsets_w2.yaml")


def make_world(mission, geo, seed=1, start_offset=(0.02, -0.015, 2.0), objects=None, **simkw):
    """Sim + localizer + executor, initialized at the dock (LC-2)."""
    params = SimParams(range_sigma=simkw.pop("range_sigma", 0.01), map_error_m=simkw.pop("map_error_m", 0.003),
                       map_error_deg=simkw.pop("map_error_deg", 0.3), time_increment=0.1 / 720,
                       seed=seed, **simkw)
    d = mission.dock
    start = (d[0] + start_offset[0], d[1] + start_offset[1], d[2] + math.radians(start_offset[2]))
    sim = Sim2D(mission, geo, params, start=start, objects=objects)
    loc = GlobalLocalizer(segments_array(mission.map_segments()))
    io = SimIO(sim, loc)
    init = io.initialize()
    ex = MotionExecutor(io, Planner(mission, geo))
    return sim, loc, io, ex, init


@pytest.fixture(scope="session")
def full_job(paper, geo):
    """The whole paper_test job, driven once and shared by the S2-type tests."""
    sim, loc, io, ex, init = make_world(paper, geo)
    assert init.ok, init.reason
    plan = ex.planner.plan(start=io.pose())
    results, traces = {}, {}
    for job in plan["jobs"]:
        n0 = len(sim.trace)
        results[job["line_id"]] = ex.execute_line(job["line_id"])
        traces[job["line_id"]] = (sim.trace[n0:], job)
    return {"sim": sim, "loc": loc, "io": io, "ex": ex, "plan": plan, "results": results, "traces": traces}

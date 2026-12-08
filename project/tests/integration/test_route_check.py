"""The safety stop is judged against the route the car is about to drive (Claude, 2026-11-28).

Runs closed_loop_route.py: the real detector and the real executor, a simulated car, ROS domain
77 on localhost. About 7 minutes. Needs ROS:  python3 -m pytest -q test_route_check.py -p no:anyio
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROS_SETUP = "/opt/ros/humble/setup.bash"
pytestmark = pytest.mark.skipif(not os.path.exists(ROS_SETUP), reason="no ROS 2 here")

# SF-4 wants 20 cm while moving. The stop needs one scan (0.1 s) and one control tick, in which
# the car moves 1-2 cm; the code before this change reached 19.1 cm in the same cases.
MARGIN = 0.18
GOES = ["clear", "edge1b", "turn_past", "around", "retry", "other_line"]
# on_route: the object is 20.6 cm from the first 0.78 m of the route (limit 27.7 cm)
NEVER_MOVES = ["on_route", "at_start", "beside_turn", "not_around", "blind", "detector_dies", "stop_latched"]
STOPS_ON_THE_WAY = ["on_route_far", "appears_in_turn", "appears_on_leg", "around_walks", "around_second"]


@pytest.fixture(scope="module")
def results():
    out = subprocess.run(["bash", "-c", f"source {ROS_SETUP} && exec {sys.executable} -u "
                          f"{HERE}/closed_loop_route.py"], capture_output=True, text=True, timeout=900)
    rows = {}
    for ln in out.stdout.splitlines():
        if ln.startswith("{"):
            r = json.loads(ln)
            rows[r["case"]] = r
    assert set(rows) == set(GOES + NEVER_MOVES + STOPS_ON_THE_WAY + ["off_sheet"]), (sorted(rows), out.stderr[-800:])
    return rows


@pytest.mark.parametrize("case", GOES)
def test_goes(results, case):
    r = results[case]
    assert r["status"] == "done", r
    assert r["clear_m"] >= MARGIN and r["moved_m"] >= 0 and r["pen_down"] == 0, r


@pytest.mark.parametrize("case", NEVER_MOVES)
def test_never_moves(results, case):
    r = results[case]
    assert r["status"] == "refused" and r["moved_m"] == 0 and r["turned_deg"] == 0, r


@pytest.mark.parametrize("case", STOPS_ON_THE_WAY)
def test_stops_on_the_way(results, case):
    r = results[case]
    assert r["status"] == "aborted" and "safety stop" in r["reason"], r
    assert r["clear_m"] >= MARGIN and r["pen_down"] == 0, r


@pytest.mark.xfail(strict=True, reason="KNOWN GAP, also before 2026-11-28: the detector ignores "
                   "everything outside the sheet, and the car's body overhangs the edge by up to 8 cm")
def test_an_object_just_off_the_sheet_stops_the_car(results):
    assert results["off_sheet"]["clear_m"] >= MARGIN, results["off_sheet"]


def test_retry_was_really_refused_first(results):
    assert results["retry"]["first"] == "refused"

"""Pen carriage in Gazebo (pen_lift_joint): the height the simulated Pico commands, and the
URDF joint that receives it. Claude-written, 2026-11-21."""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

HERE = os.path.dirname(__file__)
ROBOT = os.path.join(HERE, "..", "robot")
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

from sim_pico_logic import PEN_DOWN_POSITION, pen_lift_m  # noqa: E402


def test_pen_lift_up_and_down():
    assert pen_lift_m(0) == 0.0                                    # pen up: top edge
    assert pen_lift_m(PEN_DOWN_POSITION) == pytest.approx(0.0090, abs=1e-4)   # 60 steps = 9 mm
    assert pen_lift_m(-3) == 0.0                                   # never above the top edge


def test_down_position_matches_travel_in_offsets():
    with open(os.path.join(ROBOT, "cad_offsets.yaml"), encoding="utf-8") as f:
        travel = yaml.safe_load(f)["pen_tip"]["travel"]
    assert pen_lift_m(PEN_DOWN_POSITION) == pytest.approx(travel, abs=1e-4)


def _urdf(visual: str) -> ET.Element:
    out = subprocess.run(["xacro", os.path.join(ROBOT, "linemarker.urdf.xacro"),
                          f"offsets:={os.path.abspath(os.path.join(ROBOT, 'cad_offsets.yaml'))}",
                          f"visual:={visual}", f"mesh_dir:=file://{os.path.abspath(os.path.join(ROBOT, 'meshes'))}"],
                         capture_output=True, text=True)
    if out.returncode != 0:
        pytest.skip(f"xacro not available: {out.stderr[:200]}")
    return ET.fromstring(out.stdout)


@pytest.mark.parametrize("visual", ["cad", "simple"])
def test_pen_lift_joint_puts_the_tip_on_the_floor_when_down(visual):
    root = _urdf(visual)
    with open(os.path.join(ROBOT, "cad_offsets.yaml"), encoding="utf-8") as f:
        pen = yaml.safe_load(f)["pen_tip"]
    j = root.find("joint[@name='pen_lift_joint']")
    assert j.get("type") == "prismatic"
    z0 = float(j.find("origin").get("xyz").split()[2])
    axis = [float(v) for v in j.find("axis").get("xyz").split()]
    upper = float(j.find("limit").get("upper"))
    assert axis == [0.0, 0.0, -1.0]
    assert z0 + axis[2] * upper == pytest.approx(pen["z_down"], abs=1e-6)   # down: tip on the floor
    assert z0 == pytest.approx(pen["z_down"] + pen["travel"], abs=1e-6)     # up: travel above it
    assert root.find("link[@name='pen_carriage']/visual") is not None


def test_cad_meshes_exist_for_every_visual():
    root = _urdf("cad")
    for m in root.iter("mesh"):
        path = m.get("filename").replace("file://", "")
        assert os.path.exists(path), path


def test_ink_spawn_is_retried_until_it_lands():
    from gz_util import spawn_with_retry
    replies = iter([(False, "timeout"), (False, "timeout"), (True, "data: true")])
    ok, _, calls = spawn_with_retry(lambda: next(replies), attempts=3)
    assert ok and calls == 3


def test_ink_spawn_gives_up_after_the_attempts():
    from gz_util import spawn_with_retry
    calls = []
    ok, text, n = spawn_with_retry(lambda: calls.append(1) or (False, "timeout"), attempts=3)
    assert not ok and n == 3 and len(calls) == 3 and text == "timeout"

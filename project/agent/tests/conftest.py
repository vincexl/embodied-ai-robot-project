"""Shared test helpers: stub robot, stub planner, scripted operator, fake clock.

Claude-written (2026-11-20). No ROS, no LLM, no car. Run in the container:
    cd /workspace/project/agent && python3 -m pytest -q tests
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

AGENT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AGENT_DIR))

from job_log import JobLog  # noqa: E402
from job_runner import JobRunner, Settings  # noqa: E402
from mission import FIXTURE, Mission, load_mission  # noqa: E402
from nav_adapter import NavAdapter  # noqa: E402
from stub_nav import StubNav  # noqa: E402
from stub_robot_io import StubRobotIO  # noqa: E402


class FakeClock:
    """time.monotonic and time.sleep that advance instantly."""

    def __init__(self):
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t

    def sleep(self, s: float) -> None:
        self.t += s


class Operator:
    """Scripted operator: answers in order and remembers every prompt."""

    def __init__(self, answers, clock=None):
        self.answers = list(answers)
        self.prompts: list[str] = []
        self.prompt_times: list[float] = []
        self.clock = clock

    def __call__(self, prompt: str) -> str:
        self.prompts.append(prompt)
        if self.clock is not None:
            self.prompt_times.append(self.clock())
        if not self.answers:
            raise AssertionError(f"operator asked more than scripted: {prompt}")
        return self.answers.pop(0)


class Harness:
    def __init__(self, tmp_path: Path, answers=(), mission: Mission | None = None,
                 settings: Settings | None = None, nav_backend=None):
        self.clock = FakeClock()
        self.mission = mission or load_mission(FIXTURE)
        self.log = JobLog(tmp_path / "job_log.jsonl")
        dock = self.mission.dock
        self.io = StubRobotIO(dock["x"], dock["y"], dock["heading_deg"], clock=self.clock)
        self.stub = nav_backend or StubNav(self.io)
        self.nav = NavAdapter(self.stub, "stub")
        self.op = Operator(answers, self.clock)
        self.said: list[str] = []
        self.events: list[tuple[str, str]] = []      # ("say" | "ask", text) in order
        self.runner = self.make_runner(settings)

    def make_runner(self, settings=None) -> JobRunner:
        def ask(p):
            self.events.append(("ask", p))
            return self.op(p)

        def say(t):
            self.said.append(t)
            self.events.append(("say", t))

        return JobRunner(self.mission, self.log, self.io, self.nav, ask=ask, say=say,
                         clock=self.clock, sleep=self.clock.sleep,
                         # the dock drive has its own tests (test_return_to_dock.py); it would add a
                         # question to every job here that had a stop or a skipped line
                         settings=settings or Settings(poll_s=0.05, return_to_dock=False))

    def text(self) -> str:
        return "\n".join(self.said)


@pytest.fixture
def harness(tmp_path):
    def make(answers=(), **kw) -> Harness:
        return Harness(tmp_path, answers, **kw)
    return make


def mission_with(tmp_path: Path, **changes) -> Mission:
    data = json.loads(FIXTURE.read_text())
    data.update(changes)
    path = tmp_path / "mission.json"
    path.write_text(json.dumps(data))
    return load_mission(path)


OBJ = {"id": "OBJ1", "x": 0.80, "y": 0.70, "size_m": 0.25, "moving": False, "distance_m": 0.30}
PERSON = {"id": "P1", "x": 0.80, "y": 0.72, "size_m": 0.40, "moving": True, "distance_m": 0.35}


@pytest.fixture(autouse=True)
def placeholder_pen_offset(monkeypatch):
    """Stub-planner tests use the brief's placeholder pen tip (-0.08, 0) so the line order
    they script against does not change when W2's cad_offsets.yaml changes. The real
    geometry is exercised by test_w3_backend.py through W3's planner."""
    import mission
    import stub_nav
    monkeypatch.setattr(mission, "pen_tip_offset", lambda: mission.PEN_TIP_PLACEHOLDER)
    monkeypatch.setattr(stub_nav, "pen_tip_offset", lambda: mission.PEN_TIP_PLACEHOLDER)

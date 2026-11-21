"""Stub robot for tests and the recorded LLM traces: no ROS, no car.

Claude-written (2026-11-20). Same interface as robot_io.RosRobotIO. A test sets
the values it wants (pose, battery, objects); stub_nav moves the pose to the end
of each line it "draws". Objects can be scripted to appear when a given line
starts and to clear after a time, which drives the object-prompt paths.
Never commands anything: stop_motion only counts the calls.
"""
from __future__ import annotations

import time
from typing import Callable


class StubRobotIO:
    def __init__(self, x: float = 0.2, y: float = 0.2, heading_deg: float = 0.0,
                 battery_mv: int = 12400, clock: Callable[[], float] = time.monotonic):
        self.clock = clock
        self.auto_fresh = True          # False: stamps stay where a test put them (stale data)
        self.x, self.y, self.heading_deg = x, y, heading_deg
        self.std_m = 0.005
        self.pose_stamp: float | None = clock()        # None = localizer silent
        self.battery_mv = battery_mv
        self.drive = 0
        self.pen_state = 0
        self.status_stamp: float | None = clock()
        self.detector_running = True                    # False = /objects/unexpected silent
        self._objects: list[dict] = []
        self._objects_until: float | None = None        # clock time the scripted object clears
        self.scenario: dict[str, dict] = {}             # line_id -> {"object": {...}, "clear_after_s": s}
        self.line_checks: list[dict] = []
        self.summary: tuple[dict, float] | None = None   # (W4 line summary, clock time)
        self.safety: dict | None = None                  # W4 /safety/status
        self.stop_calls = 0
        self.published_states: list[dict] = []

    # ── test controls ───────────────────────────────────────────────────
    def keep_fresh(self) -> None:
        """Pretend the localizer and the Pico just published (stubs have no publishers)."""
        if not self.auto_fresh:
            return
        now = self.clock()
        if self.pose_stamp is not None:
            self.pose_stamp = now
        if self.status_stamp is not None:
            self.status_stamp = now

    def set_objects(self, objs: list[dict], clear_after_s: float | None = None) -> None:
        self._objects = list(objs)
        self._objects_until = self.clock() + clear_after_s if clear_after_s is not None else None

    def on_line_start(self, line_id: str) -> dict | None:
        """Called by stub_nav when a line starts: inject the scripted object, if any.
        Each scripted object appears once."""
        event = self.scenario.pop(line_id, None)
        if event:
            self.set_objects([event["object"]], event.get("clear_after_s"))
            return event["object"]
        return None

    # ── RobotIO ─────────────────────────────────────────────────────────
    def pose(self) -> dict | None:
        self.keep_fresh()
        if self.pose_stamp is None:
            return None
        return {"x": round(self.x, 3), "y": round(self.y, 3),
                "heading_deg": round(self.heading_deg, 1), "std_m": self.std_m,
                "age_s": round(self.clock() - self.pose_stamp, 2)}

    def status(self) -> dict | None:
        self.keep_fresh()
        if self.status_stamp is None:
            return None
        return {"drive": self.drive, "battery_mv": self.battery_mv, "pen_state": self.pen_state,
                "pen_position": 0, "age_s": round(self.clock() - self.status_stamp, 2)}

    def objects(self) -> tuple[list[dict], float | None]:
        if not self.detector_running:
            return [], None
        if self._objects_until is not None and self.clock() >= self._objects_until:
            self._objects, self._objects_until = [], None
        return list(self._objects), 0.0

    def start_line_check(self) -> None:
        self.line_checks = []

    def stop_line_check(self) -> list[dict]:
        return list(self.line_checks)

    def line_summary(self) -> tuple[dict | None, float | None]:
        return self.summary if self.summary else (None, None)

    def safety_status(self) -> tuple[dict | None, float | None]:
        return (dict(self.safety), 0.0) if self.safety is not None else (None, None)

    def stop_motion(self) -> None:
        self.stop_calls += 1
        self.drive = 0
        self.pen_state = 0

    def publish_job_state(self, state: dict) -> None:
        self.published_states.append(state)

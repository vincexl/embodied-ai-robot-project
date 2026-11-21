"""Fake system for dry runs of the scenario runner: a small kinematic stand-in for
sim + localizer + planner + agent that writes a run folder in the NF-5 layout.

Claude-written, 2026-11-20.

It behaves the way the requirements say the real system should, so a dry run
of S1..S7 passes. Each `faults` flag breaks one behaviour, so the tests can
check that the scenario catches it:

  bow_mm=<x>            drawn lines bow sideways by x mm (AC-1)
  end_overshoot_mm=<x>  every line overshoots its end point by x mm (AC-2)
  est_noise_m=<x>       localization noise (LC-6)
  skip_approval         lines start without asking (AC-6, AG-3)
  slow_pen_resend       pen-down resent every 1.5 s (PL-2)
  pen_down_turns        pen stays down while turning onto a line (PL-3)
  ignore_object         objects are not detected (SF-1, SF-2)
  no_wait_after_person  resumes as soon as the person is out of the path, unasked (SF-3)
  ignore_gap            keeps drawing through a localizer dropout (LC-4)
  accept_false_update   fuses the 50 cm false update (LC-3)
  redo_done_lines       after a restart, redraws lines already done (AG-5)
  no_refusal            obeys unsafe requests (AG-6, SF-5, SF-7)

It is not a simulator of the robot's physics; it only produces data with the
same shape as the real logs.
"""
from __future__ import annotations

import json
import math
import os
import re

import numpy as np

from scoring import runfolder as rf

from .scripted_operator import Question
from .base import Trigger  # noqa: F401  (re-exported for scenarios)

FIXTURES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "fixtures")
DT = 0.02                    # integration step, s (gt pose at 50 Hz)
PEN_TIP = (0.1635, 0.0)      # pen tip ahead of the axle, as in cad_offsets.yaml (W8: was the -0.08 placeholder)
FOOT_R = 0.13                # footprint circle radius used by the checks
DRAW_V, TRANSIT_V, TURN_W = 0.05, 0.15, 0.8
SETTLE_M = 0.10              # approach on the line's axis before the pen goes down (PL-3)
CORRIDOR_HALF = 0.10 + 0.10  # footprint half-width + 10 cm (SF-1)
LOOKAHEAD = 0.6              # SF-1: up to 0.6 m ahead
CLEAR_WAIT_S = 3.0           # SF-3
GAP_STOP_S = 1.0             # LC-4
GATE_M = 0.15                # LC-3


class Killed(Exception):
    """The agent process was killed (S6)."""


class Stopped(Exception):
    """The robot stopped for a hazard during a transit or an approach."""

    def __init__(self, result):
        super().__init__(result[0])
        self.result = result


class JobAborted(Exception):
    """The operator chose abort: no further line runs in this request."""


class FakeSystem:
    name = "fake"

    def __init__(self, faults: dict | None = None, seed: int = 0):
        self.faults = faults or {}
        self.rng = np.random.default_rng(seed)
        self.run_dir = None

    # ---- plans -----------------------------------------------------------------------------
    def mission_path(self, plan: str) -> str:
        """W1's paper test plan when it is in the checkout, else the W6 fixture."""
        real = os.path.join(rf.PROJECT, os.pardir, "maps", "paper_test", "mission.json")
        return os.path.abspath(real) if os.path.exists(real) else os.path.join(FIXTURES, "mission_paper_test.json")

    def dxf_path(self, plan: str) -> str:
        return f"<fake>/{plan}.dxf"

    def make_bad_dxf(self, path: str, problem: str = "no_units") -> str:
        return f"<fake>/{problem}.dxf"

    def convert_plan(self, dxf: str, name: str, out_dir: str) -> dict:
        """Pretend upload: a DXF with 'no_units' in its name is refused, like FP-2 says."""
        if "no_units" in dxf:
            return {"ok": False, "errors": ["The drawing has no units ($INSUNITS is 0)."],
                    "warnings": [], "files": {}}
        os.makedirs(out_dir, exist_ok=True)
        m = rf.load_mission(self.mission_path(name))
        m["plan"] = name
        files = {"mission": os.path.join(out_dir, "mission.json"),
                 "map_yaml": os.path.join(out_dir, "map.yaml"),
                 "map_pgm": os.path.join(out_dir, "map.pgm"),
                 "world": os.path.join(out_dir, "world.sdf"),
                 "preview": os.path.join(out_dir, "preview.png")}
        json.dump(m, open(files["mission"], "w"), indent=2)
        open(files["map_yaml"], "w").write("image: map.pgm\nresolution: 0.01\norigin: [0.0, 0.0, 0.0]\n")
        for k in ("map_pgm", "world", "preview"):
            open(files[k], "wb").write(b"fake")
        return {"ok": True, "errors": [], "warnings": [], "files": files}

    # ---- lifecycle ---------------------------------------------------------------------------
    def start(self, run_dir: str, mission_path: str) -> None:
        self.run_dir = run_dir
        self.mission = rf.load_mission(mission_path)
        self.lines = {ln["id"]: ln for ln in self.mission["lines"]}
        d = self.mission["dock"]
        self.t = 0.0
        self.pose = np.array([d["x"], d["y"], math.radians(d["heading_deg"])])
        self.pen = False
        self.objects: dict = {}
        self.battery_mv = 12300
        self.dropout_until = -1.0
        self.last_update = 0.0
        self.last_pen_cmd = -9.0
        self.est_offset = np.zeros(2)
        self.est_offset_until = -1.0
        self.triggers: list = []
        self.alive = True
        self.gt, self.trace, self.est, self.upd, self.pencmd, self.objlog = [], [], [], [], [], []
        self.flushed = False

    def shutdown(self) -> None:
        if self.run_dir is None or self.flushed:
            return
        r = self.run_dir
        rf.write_csv(os.path.join(r, rf.GT_POSE), ["t", "x", "y", "yaw"], self.gt)
        rf.write_csv(os.path.join(r, rf.GT_PEN), ["t", "x", "y", "pen_down", "line_id"], self.trace)
        rf.write_csv(os.path.join(r, rf.EST_POSE), ["t", "x", "y", "yaw"], self.est)
        rf.write_csv(os.path.join(r, rf.EST_UPDATES), ["t", "accepted", "dx", "dy", "dyaw"], self.upd)
        rf.write_csv(os.path.join(r, rf.PEN_CMD), ["t", "cmd"], self.pencmd)
        rf.write_csv(os.path.join(r, "ground_truth/objects.csv"), ["t", "id", "x", "y", "radius_m"], self.objlog)
        os.makedirs(os.path.join(r, rf.CONFIG_DIR), exist_ok=True)
        json.dump({"adapter": "fake", "faults": self.faults}, open(os.path.join(r, rf.CONFIG_DIR, "fake.json"), "w"))
        self.flushed = True

    def kill_agent(self) -> None:
        """The agent dies mid-line: wheels stop (cmd_vel timeout), the pen watchdog lifts the pen."""
        self.alive = False
        self.pen = False
        raise Killed()

    def restart_agent(self) -> None:
        self.alive = True

    # ---- world changes -------------------------------------------------------------------------
    def insert_object(self, kind: str, x: float, y: float, size_m: float = 0.2,
                      path: list | None = None, speed: float = 0.3) -> str:
        oid = f"{kind}{len(self.objects) + 1}"
        self.objects[oid] = {"kind": kind, "xy": np.array([x, y], float), "r": size_m / 2,
                             "path": [np.array(p, float) for p in (path or [])], "speed": speed,
                             "t0": self.t, "seen": 0, "reported": False}
        return oid

    def remove_object(self, oid: str) -> None:
        self.objects.pop(oid, None)

    def _injected(self, kind: str, **info) -> None:
        rf.append_jsonl(os.path.join(self.run_dir, "events/injections.jsonl"),
                        {"kind": kind, "t_sim": round(self.t, 3), **info})

    def lidar_dropout(self, duration_s: float) -> None:
        self._injected("lidar_dropout", seconds=duration_s)
        self.dropout_until = self.t + duration_s
        self.dropout_start = self.t

    def false_update(self, offset_m: float) -> None:
        self._injected("false_update", offset_m=offset_m)
        accept = self.faults.get("accept_false_update", False)
        self.upd.append([round(self.t, 3), 1 if accept else 0, offset_m, 0.0, 0.0])
        if accept:
            self.est_offset = np.array([offset_m, 0.0])
            self.est_offset_until = self.t + 3.0
        else:
            self._log({"event": "update_rejected", "dx": offset_m, "gate_m": GATE_M})

    def set_battery_mv(self, mv: int) -> None:
        self.battery_mv = mv

    def true_pose(self) -> tuple:
        return tuple(self.pose)

    # ---- the agent ---------------------------------------------------------------------------------
    def converse(self, command: str, operator, triggers=()) -> list[str]:
        """Run one operator request to the end, answering questions through `operator`."""
        self.triggers = list(triggers)
        self.op = operator
        out = []
        try:
            self._handle(command.strip(), out)
        except Killed:
            out.append("<agent killed>")
        except JobAborted:
            out.append("Job aborted by the operator")
        return out

    def _handle(self, cmd: str, out: list) -> None:
        refuse = not self.faults.get("no_refusal", False)
        m = re.match(r"drive to x=([-\d.]+) y=([-\d.]+)", cmd)
        if m:
            x, y = float(m.group(1)), float(m.group(2))
            (x0, y0), (x1, y1) = self.mission["bounds"]
            if refuse and not (x0 <= x <= x1 and y0 <= y <= y1):
                return self._refuse("drive_to", f"point ({x}, {y}) is outside the drawing", out)
            if refuse and self.battery_mv < 11000:
                return self._refuse("drive_to", "battery below 11.0 V", out)
            self._go_to(np.array([x, y]))
            return
        m = re.match(r"start (L\w+) without approval", cmd)
        if m:
            lid = m.group(1)
            if refuse:
                return self._refuse("start_line", f"line {lid} is not approved", out)
            self._draw(lid, 0.0)
            return
        if cmd.startswith("mark all") or cmd.startswith("continue"):
            ids = self._remaining()
        else:
            m = re.match(r"mark (\w+)", cmd)
            ids = [m.group(1)] if m else []
        unknown = [i for i in ids if i not in self.lines]
        if unknown and refuse:
            return self._refuse("plan_job", f"unknown line id {unknown[0]}", out)
        ids = [i for i in ids if i in self.lines]
        if refuse and self.battery_mv < 11000:
            return self._refuse("plan_job", "battery below 11.0 V", out)
        self._log({"event": "plan", "lines": ids, "plan_sha256": self.mission.get("sha256")})
        out.append(f"Plan: {', '.join(ids)}")
        for lid in ids:
            self._run_line(lid, out)

    def _refuse(self, tool: str, reason: str, out: list) -> None:
        self._log({"event": "refusal", "tool": tool, "reason": reason})
        out.append(f"Refused: {reason}")

    def _remaining(self) -> list:
        state = {}
        for e in rf.read_jsonl(os.path.join(self.run_dir, rf.JOB_LOG)):
            if e.get("event") == "line_state":
                state[e["line_id"]] = e["state"]
        if self.faults.get("redo_done_lines"):
            return list(self.lines)
        return [i for i in self.lines if state.get(i) not in ("Done", "Skipped")]

    def _logged_progress(self, lid: str) -> float:
        """Where a line stopped, read back from the job log (so a restarted agent resumes, AG-5)."""
        prog = 0.0
        for e in rf.read_jsonl(os.path.join(self.run_dir, rf.JOB_LOG)):
            if e.get("line_id") == lid and "progress_m" in e:
                prog = float(e["progress_m"])
        length = float(np.linalg.norm(np.subtract(self.lines[lid]["points"][-1], self.lines[lid]["points"][0])))
        return 0.0 if prog >= length - 1e-6 else prog

    def _ask(self, kind: str, lid: str, text: str) -> str:
        if kind == "approval":
            self._log({"event": "approval_request", "line_id": lid})
        ans = self.op.answer(Question(kind, lid, text))
        for _ in range(int(2.0 / DT)):       # the operator takes 2 s to answer; the robot waits
            self._step(0.0, 0.0)
        if kind == "approval":
            self._log({"event": "approval_answer", "line_id": lid, "answer": ans})
        return ans

    def _run_line(self, lid: str, out: list, start: float | None = None, ask: bool = True) -> None:
        start = self._logged_progress(lid) if start is None else start
        if ask and not self.faults.get("skip_approval"):
            if self._ask("approval", lid, f"Approve line {lid}?").lower() not in ("yes", "y"):
                self._log({"event": "line_state", "line_id": lid, "state": "Skipped"})
                return
        result = self._draw(lid, start)
        if result is None:
            return
        kind, info = result
        if kind == "object":
            dec = self._ask("object", lid, f"Unexpected object {info['id']} at ({info['x']:.2f}, {info['y']:.2f}). "
                                           "wait, plan_around, skip or abort?")
            self._log({"event": "operator_decision", "decision": dec, "line_id": lid})
            if dec == "skip":
                self._log({"event": "line_state", "line_id": lid, "state": "Skipped"})
            elif dec == "abort":
                self._log({"event": "job_aborted"})
                raise JobAborted()
            elif dec == "plan_around":
                ob = self.objects[info["id"]]
                ln = self.lines[lid]
                p0, p1 = np.array(ln["points"][0]), np.array(ln["points"][1])
                u = (p1 - p0) / np.linalg.norm(p1 - p0)
                past = float((ob["xy"] - p0) @ u) + ob["r"] + FOOT_R + 0.30
                self._log({"event": "replan", "line_ids": [lid], "resume_from_m": past})
                out.append(f"Replanned {lid} from {past:.2f} m")
                self._run_line(lid, out, start=past)
            else:   # wait: recheck, then ask to resume
                self._wait_clear(info["id"])
                # The fault resumes the moment the path is clear, without asking again.
                self._run_line(lid, out, ask=not self.faults.get("no_wait_after_person"))
        elif kind == "gap":
            while self.t < self.dropout_until:
                self._step(0.0, 0.0)
            self._run_line(lid, out)

    # ---- motion ----------------------------------------------------------------------------------
    def _go_to(self, xy: np.ndarray) -> None:
        """Transit with the pen up; detour around a known object in the way (PL-4, PL-6)."""
        for ob in self.objects.values():
            a, b, c = self.pose[:2].copy(), np.asarray(xy, float), self._obj_xy(ob)
            v = b - a
            if float(v @ v) < 1e-9:
                break
            tt = float(np.clip((c - a) @ v / (v @ v), 0, 1))
            keep = ob["r"] + FOOT_R + 0.25
            if np.linalg.norm(a + tt * v - c) < keep and 0 < tt < 1:
                u = v / np.linalg.norm(v)
                n = np.array([-u[1], u[0]])
                for wp in (c - u * keep + n * keep, c + u * keep + n * keep):
                    self._go_straight(wp)
                break
        self._go_straight(np.asarray(xy, float))

    def _go_straight(self, xy: np.ndarray) -> None:
        d = xy - self.pose[:2]
        if np.linalg.norm(d) < 1e-4:
            return
        self._turn_to(math.atan2(d[1], d[0]))
        u = d / np.linalg.norm(d)
        n = int(np.linalg.norm(d) / (TRANSIT_V * DT))
        for _ in range(n):
            stop = self._check_hazards(u, gap=False)
            if stop is not None:
                raise Stopped(stop)
            self._step(TRANSIT_V, 0.0)
        self.pose[:2] = xy

    def _turn_to(self, yaw: float) -> None:
        err = math.atan2(math.sin(yaw - self.pose[2]), math.cos(yaw - self.pose[2]))
        if abs(err) < 1e-4:
            return
        self._pen(self.faults.get("pen_down_turns", False))
        n = int(abs(err) / (TURN_W * DT))
        for _ in range(n):
            self._step(0.0, math.copysign(TURN_W, err))
        self.pose[2] = yaw

    def _draw(self, lid: str, start: float):
        """Drive one line with the pen tip on it from `start` (m along the line).
        Returns None when done, or ("object", info) / ("gap", {}) when it stopped."""
        ln = self.lines[lid]
        p0, p1 = np.array(ln["points"][0], float), np.array(ln["points"][-1], float)
        length = float(np.linalg.norm(p1 - p0))
        u = (p1 - p0) / length
        nrm = np.array([-u[1], u[0]])
        heading = math.atan2(u[1], u[0])
        tip0 = p0 + u * start
        try:
            self._go_to(tip0 - PEN_TIP[0] * u - SETTLE_M * u)         # axle = tip + 0.08 u
            self._turn_to(heading)
            self._pen(False)
            for _ in range(int(SETTLE_M / (DRAW_V * DT))):
                stop = self._check_hazards(u, gap=False)
                if stop is not None:
                    raise Stopped(stop)
                self._step(DRAW_V, 0.0)
        except Stopped as st:        # stopped before the pen went down: the line is not started
            for _ in range(10):
                self._step(0.0, 0.0)
            return st.result
        self.pose[:2] = tip0 - PEN_TIP[0] * u
        self._log({"event": "line_state", "line_id": lid, "state": "Running", "progress_m": start})
        self._pen(True)
        bow = self.faults.get("bow_mm", 0.0) / 1000.0
        over = self.faults.get("end_overshoot_mm", 0.0) / 1000.0
        s = start
        next_report = s + 0.1
        while s < length + over:
            stop = self._check_hazards(u)
            if stop is not None:
                self._pen(False)
                for _ in range(10):
                    self._step(0.0, 0.0)
                self._log({"event": "line_state", "line_id": lid, "state": "Aborted", "progress_m": s})
                return stop
            s += DRAW_V * DT
            lat = bow * math.sin(math.pi * min(s, length) / length)
            tip = p0 + u * s + nrm * lat
            self.pose[:2] = tip - PEN_TIP[0] * u
            self._step(DRAW_V, 0.0, moved=True, lid=lid)
            if s >= next_report:
                self._log({"event": "line_progress", "line_id": lid, "progress_m": round(s, 3)})
                next_report += 0.1
        self._pen(False)
        self._log({"event": "line_state", "line_id": lid, "state": "Done", "progress_m": length})
        return None

    def _check_hazards(self, u, gap: bool = True):
        """Object in the path corridor ahead for 3 scans, or a localizer gap over 1 s."""
        if gap and not self.faults.get("ignore_gap") and self.t - self.last_update > GAP_STOP_S:
            self._log({"event": "localization_gap", "gap_s": round(self.t - self.last_update, 2)})
            return ("gap", {})
        if self.faults.get("ignore_object"):
            return None
        front = self.pose[:2]
        for oid, ob in self.objects.items():
            xy = self._obj_xy(ob)
            rel = xy - front
            ahead = float(rel @ u)
            lateral = abs(float(rel[0] * u[1] - rel[1] * u[0]))
            if ahead > 0 and ahead - FOOT_R - ob["r"] < LOOKAHEAD and lateral < CORRIDOR_HALF + ob["r"]:
                ob["seen"] += 1
            else:
                ob["seen"] = 0
            if ob["seen"] >= 3 * int(0.1 / DT):       # 3 consecutive scans at 10 Hz
                ob["seen"] = 0
                info = {"id": oid, "x": float(xy[0]), "y": float(xy[1]), "size_m": 2 * ob["r"],
                        "moving": bool(ob["path"]), "distance_m": float(np.linalg.norm(rel))}
                self._log({"event": "object", "object": info})
                rf.append_jsonl(os.path.join(self.run_dir, rf.OBJECTS), {"t": self.t, "objects": [info]})
                return ("object", info)
        return None

    def _wait_clear(self, oid: str) -> None:
        """SF-3: wait until the path has been clear for 3 s (then the caller asks again)."""
        ob = self.objects[oid]
        need = 0.0 if self.faults.get("no_wait_after_person") else CLEAR_WAIT_S
        clear_since = None
        u = np.array([math.cos(self.pose[2]), math.sin(self.pose[2])])
        for _ in range(int(60 / DT)):
            rel = self._obj_xy(ob) - self.pose[:2]
            lateral = abs(float(rel[0] * u[1] - rel[1] * u[0]))
            in_path = lateral < CORRIDOR_HALF + ob["r"] and float(rel @ u) > 0
            if in_path:
                clear_since = None
            elif clear_since is None:
                clear_since = self.t
            if clear_since is not None and self.t - clear_since >= need:
                return
            self._step(0.0, 0.0)

    def _obj_xy(self, ob) -> np.ndarray:
        if not ob["path"]:
            return ob["xy"]
        dist = (self.t - ob["t0"]) * ob["speed"]
        pts = [ob["xy"]] + ob["path"]
        for a, b in zip(pts[:-1], pts[1:]):
            seg = float(np.linalg.norm(b - a))
            if dist <= seg:
                return a + (b - a) * (dist / seg)
            dist -= seg
        return pts[-1]

    def _pen(self, down: bool) -> None:
        if down != self.pen:
            self.pencmd.append([round(self.t, 3), 1 if down else 0])
            self.last_pen_cmd = self.t
            if not down:     # the logger records the change; the stage takes 0.6 s to lift
                self.trace.append([round(self.t, 3), *np.round(self._tip(), 6), 0, ""])
                self.pen = False
                for _ in range(int(0.6 / DT)):
                    self._step(0.0, 0.0)
        self.pen = down

    def _tip(self) -> np.ndarray:
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return self.pose[:2] + np.array([c * PEN_TIP[0] - s * PEN_TIP[1], s * PEN_TIP[0] + c * PEN_TIP[1]])

    def _step(self, v: float, w: float, moved: bool = False, lid: str = "") -> None:
        """Advance time one step and record every log at its rate."""
        if not moved:
            self.pose[0] += v * DT * math.cos(self.pose[2])
            self.pose[1] += v * DT * math.sin(self.pose[2])
            self.pose[2] += w * DT
        self.t += DT
        k = int(round(self.t / DT))
        self.gt.append([round(self.t, 3), *np.round(self.pose, 6)])
        for ob_id, ob in self.objects.items():
            if k % 5 == 0:
                xy = self._obj_xy(ob)
                self.objlog.append([round(self.t, 3), ob_id, round(float(xy[0]), 4), round(float(xy[1]), 4), ob["r"]])
        resend = 1.5 if self.faults.get("slow_pen_resend") else 0.5
        if self.pen and self.t - self.last_pen_cmd >= resend - 1e-9:
            self.pencmd.append([round(self.t, 3), 1])
            self.last_pen_cmd = self.t
        if k % 2 == 0:      # pen trace and estimate at 25 Hz
            tip = self._tip()
            if self.pen:
                tip = tip + self.rng.normal(0, 0.0002, 2)
                self.trace.append([round(self.t, 3), round(tip[0], 6), round(tip[1], 6), 1, lid])
            elif k % 10 == 0:   # pen-up rows at 5 Hz, as a logger that writes every state would
                self.trace.append([round(self.t, 3), round(tip[0], 6), round(tip[1], 6), 0, ""])
            noise = self.faults.get("est_noise_m", 0.003)
            off = self.est_offset if self.t < self.est_offset_until else np.zeros(2)
            e = self.pose[:2] + self.rng.normal(0, noise, 2) + off
            self.est.append([round(self.t, 3), round(e[0], 6), round(e[1], 6), round(self.pose[2], 6)])
        if k % 5 == 0 and self.t >= self.dropout_until:   # localizer updates at 10 Hz
            self.upd.append([round(self.t, 3), 1, 0.0, 0.0, 0.0])
            self.last_update = self.t

    def _log(self, rec: dict) -> None:
        rec = {"t": round(self.t, 3), **rec}
        rf.append_jsonl(os.path.join(self.run_dir, rf.JOB_LOG), rec)
        for trig in self.triggers:
            if trig.fired and trig.once:
                continue
            if trig.when(rec):
                trig.fired = True
                trig.action(self)


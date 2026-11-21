"""Live adapter: how the scenario runner launches and drives the real stack in simulation.

Claude-written, 2026-11-20.

INTEGRATION LEAD: this is the only file with launch details. Everything below
marked INTEGRATION is a guess written before W1..W5 merged; fix the command
templates, paths and prompt patterns here and nowhere else. The scenarios
call only the methods of LiveSystem (the same ones FakeSystem has):

  mission_path(plan), dxf_path(plan), make_bad_dxf(path, problem), convert_plan(dxf, name, out_dir)
  start(run_dir, mission_path), shutdown()
  converse(command, operator, triggers) -> agent output lines
  insert_object(kind, x, y, size_m, path, speed) -> id, remove_object(id)
  lidar_dropout(seconds), false_update(offset_m), set_battery_mv(mv)
  kill_agent(), restart_agent(), true_pose()

Run inside the ROS 2 container, headless (SM-9), with this workstream's
ROS_DOMAIN_ID and Docker's default bridge network.
"""
from __future__ import annotations

import json
import os
import queue
import re
import signal
import subprocess
import threading
import time
import urllib.error
import urllib.request
import uuid

from scoring import runfolder as rf
from scoring.joblog import expand

from .scripted_operator import Question

REPO = os.path.dirname(rf.PROJECT)
WEB = os.environ.get("FLOORPLAN_URL", "http://localhost:8080")      # section 6.2, W1's FastAPI
PLANS_DIR = os.environ.get("PLANS_DIR", os.path.join(REPO, "maps"))  # where W1's service writes plans

# ---- INTEGRATION: plan files --------------------------------------------------------------
PLANS = {
    "paper_test": {"dxf": os.path.join(REPO, "maps", "paper_test", "paper_test.dxf"),
                   "mission": os.path.join(REPO, "maps", "paper_test", "mission.json")},
    "factory_floor": {"dxf": os.path.join(REPO, "maps", "factory_floor", "factory_floor.dxf"),
                      "mission": os.path.join(REPO, "maps", "factory_floor", "mission.json")},
}

# ---- INTEGRATION: processes, started in this order. {run}, {mission}, {world}, {job_log}
# are filled in. Each runs in its own process group so shutdown can stop it cleanly.
COMMANDS = {
    "sim": "ros2 launch /workspace/project/sim/launch/sim.launch.py world:={world} mission:={mission} "
           "gui:=false run_dir:={run}/ground_truth",                  # W2 (SM-8, SM-9)
    "stack": "ros2 launch /workspace/project/navigation/launch/navigation.launch.py "
             "mission:={mission} mode:=sim update_log:={run}/estimate/updates.csv",   # W3
    "perception": "ros2 launch /workspace/project/perception/launch/perception.launch.py mode:=sim",  # W4
    "recorder": "python3 /workspace/project/tests/scenarios/recorder_node.py --run {run} --sim-time",  # W6
    "bag": "ros2 bag record -o {run}/bag /pico/cmd_vel /pico/drive/status /pico/pen/cmd /scan "
           "/odometry/filtered /odometry/global /line_check /objects/unexpected /job/state",
}
AGENT_CMD = "python3 /workspace/project/agent/agent.py --mission {mission}"   # W5 (AG-1)
AGENT_ENV = {"JOB_LOG": "{job_log}", "OLLAMA_HOST": "http://host.docker.internal:11434",
             "PYTHONUNBUFFERED": "1"}

# ---- INTEGRATION: services and topics for world changes and faults -------------------------
# Objects go through W1's web service (POST /sim/objects -> /sim/insert_object, section 6.1).
# A walking person needs a path, which neither the service nor InsertObject.srv has yet:
# INTEGRATION: W2 must add one (or a fixed actor script) for S4.
# A lidar dropout and a false update need hooks in W2 or W3 (not in the contract yet):
LIDAR_DROPOUT = "ros2 topic pub --once /sim/lidar_fault std_msgs/msg/Float32 '{{data: {seconds}}}'"
FALSE_UPDATE = ("ros2 topic pub --once /localization/test_offset geometry_msgs/msg/Point "
                "'{{x: {dx}, y: 0.0, z: 0.0}}'")
SET_BATTERY = "ros2 param set /sim_pico battery_mv {mv}"

# ---- INTEGRATION: how the agent's terminal looks. The approval prompt is printed by code
# (AG-3), so it has a fixed form. Named group line_id where it applies.
PROMPTS = [
    ("approval", re.compile(r"(?i)approve\s+(line\s+)?(?P<line_id>L[\w-]+)\b.*\?")),
    ("object", re.compile(r"(?i)(unexpected object|object (detected|in the path)).*\?")),
    ("resume", re.compile(r"(?i)resume\s+(line\s+)?(?P<line_id>L[\w-]+)?.*\?")),
]
IDLE = re.compile(r"(?i)^\s*(operator|you)?\s*>\s*$")    # the agent waiting for the next request
IDLE_TIMEOUT_S = 600.0


class LiveSystem:
    name = "live"
    inject_latency_s = 1.5      # INTEGRATION: time from a trigger to the fault taking effect

    def __init__(self, world_for_plan: dict | None = None):
        self.procs: dict[str, subprocess.Popen] = {}
        self.agent: subprocess.Popen | None = None
        self.lines: queue.Queue = queue.Queue()
        self.run_dir = None
        self.mission_file = None
        self.worlds = world_for_plan or {}

    # ---- plans -----------------------------------------------------------------------------
    def mission_path(self, plan: str) -> str:
        return PLANS[plan]["mission"]

    def dxf_path(self, plan: str) -> str:
        return PLANS[plan]["dxf"]

    def make_bad_dxf(self, path: str, problem: str = "no_units") -> str:
        """A drawing the converter must refuse (FP-2: no units)."""
        import ezdxf
        os.makedirs(os.path.dirname(path), exist_ok=True)
        doc = ezdxf.new("R2000")
        doc.header["$INSUNITS"] = 0
        doc.layers.add("PLANNED_MARKING")
        doc.modelspace().add_line((0, 0), (1000, 0), dxfattribs={"layer": "PLANNED_MARKING"})
        doc.saveas(path)
        return path

    def convert_plan(self, dxf: str, name: str, out_dir: str) -> dict:
        """POST /plans (W1: 201 converted, 422 errors). The scenario converts under its own
        name (s1_<plan>) with overwrite, so the real plan folders are never replaced."""
        name = f"s1_{name}"
        boundary = uuid.uuid4().hex
        body = (f"--{boundary}\r\nContent-Disposition: form-data; name=\"name\"\r\n\r\n{name}\r\n"
                f"--{boundary}\r\nContent-Disposition: form-data; name=\"overwrite\"\r\n\r\ntrue\r\n"
                f"--{boundary}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"{os.path.basename(dxf)}\"\r\n"
                "Content-Type: application/dxf\r\n\r\n").encode() + open(dxf, "rb").read() + f"\r\n--{boundary}--\r\n".encode()
        req = urllib.request.Request(f"{WEB}/plans", data=body, method="POST",
                                     headers={"Content-Type": f"multipart/form-data; boundary={boundary}"})
        try:
            with urllib.request.urlopen(req, timeout=120) as r:
                info = json.load(r)
        except urllib.error.HTTPError as e:
            info = json.loads(e.read() or b"{}")
            info.setdefault("ok", False)
        os.makedirs(out_dir, exist_ok=True)
        json.dump(info, open(os.path.join(out_dir, "convert_response.json"), "w"), indent=2)
        # W1 lists file names inside the plan folder; map them to the keys S1 checks.
        folder = os.path.join(PLANS_DIR, name)
        names = info.get("files", []) or []
        def find(pred):
            hit = next((f for f in names if pred(f)), None)
            return os.path.join(folder, hit) if hit else ""
        files = {"mission": find(lambda f: f == "mission.json"), "map_yaml": find(lambda f: f.endswith(".yaml")),
                 "map_pgm": find(lambda f: f.endswith(".pgm")), "world": find(lambda f: f.endswith(".sdf")),
                 "preview": find(lambda f: f.startswith("preview"))}
        errors = info.get("errors") or ([info["error"]] if info.get("error") else [])
        errors = [e if isinstance(e, str) else json.dumps(e) for e in errors]
        return {"ok": bool(info.get("ok")), "errors": errors,
                "warnings": info.get("warnings", []), "files": files}

    # ---- lifecycle ------------------------------------------------------------------------------
    def start(self, run_dir: str, mission_path: str) -> None:
        self.run_dir, self.mission_file = run_dir, mission_path
        mission = rf.read_mission(mission_path)
        world = self.worlds.get(mission.get("plan"), os.path.join(os.path.dirname(mission_path), "world.sdf"))
        fill = {"run": run_dir, "mission": mission_path, "world": world,
                "job_log": os.path.join(run_dir, rf.JOB_LOG)}
        log = open(os.path.join(run_dir, rf.CONSOLE), "a")
        for key, tmpl in COMMANDS.items():
            self.procs[key] = subprocess.Popen(tmpl.format(**fill), shell=True, stdout=log,
                                               stderr=subprocess.STDOUT, start_new_session=True)
            time.sleep(5.0 if key == "sim" else 1.0)
        self._fill = fill
        self.restart_agent()

    def restart_agent(self) -> None:
        env = dict(os.environ, **{k: v.format(**self._fill) for k, v in AGENT_ENV.items()})
        self.agent = subprocess.Popen(AGENT_CMD.format(**self._fill), shell=True, env=env, text=True,
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                      bufsize=1, start_new_session=True)
        self.lines = queue.Queue()
        threading.Thread(target=self._pump, args=(self.agent, self.lines), daemon=True).start()

    @staticmethod
    def _pump(proc, q):
        for line in proc.stdout:
            q.put(line.rstrip("\n"))
        q.put(None)

    def kill_agent(self) -> None:
        if self.agent and self.agent.poll() is None:
            os.killpg(self.agent.pid, signal.SIGKILL)
            self.agent.wait(10)

    def shutdown(self) -> None:
        if self.agent and self.agent.poll() is None:
            os.killpg(self.agent.pid, signal.SIGINT)      # Ctrl+C: stop_robot path (SF-5)
            try:
                self.agent.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(self.agent.pid, signal.SIGKILL)
        for key in reversed(list(self.procs)):
            p = self.procs[key]
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(20)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
        self.procs.clear()

    # ---- the agent terminal -------------------------------------------------------------------
    def converse(self, command: str, operator, triggers=()) -> list[str]:
        """Type a request, answer every question the agent prints, return when it is idle again.

        Triggers are checked against each new job-log record while the job runs."""
        self.agent.stdin.write(command + "\n")
        self.agent.stdin.flush()
        out, seen = [], len(rf.read_jsonl(os.path.join(self.run_dir, rf.JOB_LOG)))
        last = time.time()
        while time.time() - last < IDLE_TIMEOUT_S:
            seen = self._check_triggers(triggers, seen)
            try:
                line = self.lines.get(timeout=0.2)
            except queue.Empty:
                continue
            if line is None:                    # the agent exited (or was killed)
                break
            last = time.time()
            out.append(line)
            rf.append_jsonl(os.path.join(self.run_dir, "operator/agent_console.jsonl"), {"t": last, "text": line})
            for kind, pat in PROMPTS:
                m = pat.search(line)
                if m:
                    lid = (m.groupdict().get("line_id") or "") if m.groupdict() else ""
                    ans = operator.answer(Question(kind, lid, line))
                    self.agent.stdin.write(ans + "\n")
                    self.agent.stdin.flush()
                    break
            else:
                if IDLE.match(line):
                    break
        return out

    def _check_triggers(self, triggers, seen: int) -> int:
        recs = rf.read_jsonl(os.path.join(self.run_dir, rf.JOB_LOG))
        now = time.time()
        for raw in recs[seen:]:
            for rec in expand(raw):
                for trig in triggers:
                    if trig.fired and trig.once:
                        continue
                    if trig.when(rec):
                        trig.fired = True
                        trig.action(self)
                    delay = getattr(trig.when, "running_delay_s", None)
                    if (delay is not None and trig.fire_at is None and rec.get("event") == "line_state"
                            and rec.get("state") == "Running" and rec.get("line_id") == trig.when.line_id):
                        trig.fire_at = now + delay
        for trig in triggers:
            if trig.fire_at is not None and not trig.fired and now >= trig.fire_at:
                trig.fired = True
                trig.action(self)
        return len(recs)

    # ---- world changes and faults -------------------------------------------------------------
    def _ros(self, cmd: str, kind: str = "") -> str:
        t0 = time.time()
        r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=60)
        # t = when the call returned (the fault is in effect by then); t is wall time.
        rf.append_jsonl(os.path.join(self.run_dir, "events/injections.jsonl"),
                        {"kind": kind, "t": time.time(), "t_called": t0, "cmd": cmd, "rc": r.returncode,
                         "out": r.stdout[-500:]})
        return r.stdout

    def _http(self, method: str, url: str, body: dict | None = None) -> dict:
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(url, data=data, method=method, headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=30) as r:
                out = json.load(r)
        except urllib.error.HTTPError as e:
            out = json.loads(e.read() or b"{}")
        rf.append_jsonl(os.path.join(self.run_dir, "events/injections.jsonl"),
                        {"t": time.time(), "http": f"{method} {url}", "body": body, "reply": out})
        return out

    def insert_object(self, kind: str, x: float, y: float, size_m: float = 0.2,
                      path: list | None = None, speed: float = 0.3) -> str:
        height = 1.7 if kind == "person" else 0.3
        body = {"kind": kind, "x": x, "y": y, "yaw": 0.0, "size": [size_m, size_m, height]}
        if path:                                  # INTEGRATION: not accepted by the service yet
            body["path"], body["speed"] = path, speed
        oid = str(self._http("POST", f"{WEB}/sim/objects", body).get("id", ""))
        # W2 does not log object positions; a static object is where it was put (sim clock time
        # from the last ground-truth row). A walking person needs W2 to log its track (S4).
        gt = rf.read_gt_pose(self.run_dir)
        t_sim = float(gt[-1, 0]) if len(gt) else 0.0
        path_csv = os.path.join(self.run_dir, "ground_truth/objects.csv")
        new = not os.path.exists(path_csv)
        os.makedirs(os.path.dirname(path_csv), exist_ok=True)
        with open(path_csv, "a") as fh:
            if new:
                fh.write("t,id,x,y,radius_m
")
            for t in (t_sim, 1e9):                # static: the same place until the end of the run
                fh.write(f"{t:.3f},{oid},{x:.4f},{y:.4f},{size_m / 2:.4f}
")
        return oid

    def remove_object(self, oid: str) -> None:
        self._http("DELETE", f"{WEB}/sim/objects/{oid}")

    def lidar_dropout(self, duration_s: float) -> None:
        self._ros(LIDAR_DROPOUT.format(seconds=duration_s), "lidar_dropout")

    def false_update(self, offset_m: float) -> None:
        self._ros(FALSE_UPDATE.format(dx=offset_m), "false_update")

    def set_battery_mv(self, mv: int) -> None:
        self._ros(SET_BATTERY.format(mv=mv), "battery")

    def true_pose(self) -> tuple:
        gt = rf.read_gt_pose(self.run_dir)
        if not len(gt):
            return (float("nan"),) * 3
        return float(gt[-1, 1]), float(gt[-1, 2]), float(gt[-1, 3])

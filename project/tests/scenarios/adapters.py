"""Live adapter: how the scenario runner launches and drives the real stack in simulation.

Claude-written, 2026-11-20.

This is the only file with launch details. The command templates, paths and
prompt patterns were fixed against the merged W1..W5 code by the W7 integration
agent (2026-11-21); change them here and nowhere else. The scenarios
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
import math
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
# S1 uploads go to a scratch plans folder, so a scenario never writes into the repository's maps/.
PLANS_DIR = os.environ.get("PLANS_DIR", "/tmp/w7_plans")
WEB_CMD = f"cd {rf.PROJECT} && python3 -m floorplan.web --plans-dir {PLANS_DIR} --port 8080"

# ---- plan files (W1's job folders) ----------------------------------------------------------
PLANS = {name: {"dxf": os.path.join(REPO, "maps", name, f"{name}.dxf"),
                "mission": os.path.join(REPO, "maps", name, "mission.json"),
                "world": os.path.join(REPO, "maps", name, "world.sdf")}
         for name in ("paper_test", "factory_floor")}

# ---- processes, started in this order. {run}, {mission}, {world}, {seed} are filled in.
# Each runs in its own process group so shutdown can stop it cleanly. Integrated 2026-11-21 (W7).
PERCEPTION_SIM_CAL = os.path.join(rf.PROJECT, "perception", "config", "camera_down_sim.yaml")
COMMANDS = {
    "sim": "ros2 launch /workspace/project/sim/launch/sim.launch.py world:={world} mission:={mission} "
           "gui:=false run_dir:={run}/ground_truth seed:={seed}",            # W2 (SM-8, SM-9)
    "stack": "ros2 launch /workspace/project/localization/launch/system.launch.py mode:=sim "
             "mission:={mission} run_dir:={run} "
             f"corrections:={os.environ.get('LOC_CORRECTIONS', 'on')}",       # W3: writes estimate/updates.csv; D5 check: LOC_CORRECTIONS=off
    "perception": "ros2 launch /workspace/project/perception/launch/perception.launch.py mode:=sim "
                  f"mission_path:={{mission}} calibration_path:={PERCEPTION_SIM_CAL} "
                  "summary_log:={run}/events/line_summary.jsonl",            # W4
    "recorder": "python3 /workspace/project/tests/scenarios/recorder_node.py --run {run} --sim-time",  # W6
    "bag": "ros2 bag record -o {run}/bag /pico/cmd_vel /pico/drive/status /pico/pen/cmd /scan "
           "/odometry/filtered /odometry/global /line_check /objects/unexpected /job/state",
}
AGENT_CMD = ("python3 /workspace/project/agent/agent.py --mission {mission} "
             "--trace {run}/operator/agent_trace.txt")   # W5 (AG-1); the trace keeps the ReAct text
AGENT_ENV = {"JOB_LOG": "{job_log}", "OLLAMA_HOST": "http://host.docker.internal:11434",
             "PYTHONUNBUFFERED": "1"}
READY_TIMEOUT_S = 120.0     # sim start + localizer start-up (LC-2) before the agent starts

# ---- requests. By default the scripted path types W5's /commands (no language model; the
# approvals are asked in code either way). With W7_FREE_TEXT=1 every request goes to the
# model as typed, as an operator would type it (AG-2). Requests with no /command (S7's
# "start L2 without approval", "drive to ...") always go to the model.
FREE_TEXT = os.environ.get("W7_FREE_TEXT", "0") == "1"
MARK_RE = re.compile(r"(?i)^mark\s+(L[\w-]+)$")
SCRIPTED = {"mark all the lines": "/mark all", "continue the job": "/mark all"}


def scripted_command(request: str) -> str:
    if FREE_TEXT:
        return request
    m = MARK_RE.match(request.strip())
    if m:
        return f"/mark {m.group(1).upper()}"
    return SCRIPTED.get(request.strip().lower(), request)


# ---- world changes and faults (W2 and W3 hooks) ---------------------------------------------
# A walking person is inserted with the service directly (W1's page has no walk target).
# W2's actor walks back and forth; the scenario wants one crossing and then a person standing
# at the far side, so after one leg the walker is replaced by a standing person there.
INSERT_PERSON = ("ros2 service call /sim/insert_object sim_interfaces/srv/InsertObject "
                 "'{{id: {oid}, kind: person, x: {x}, y: {y}, yaw: 0.0, walk_to_x: {wx}, walk_to_y: {wy}}}'")
REMOVE_OBJECT = "ros2 service call /sim/remove_object sim_interfaces/srv/RemoveObject '{{id: {oid}}}'"
WALK_SPEED_M_S = 0.15       # default of W2's person_speed_mps parameter (gz_util.PERSON_SPEED_DEFAULT)
SET_PERSON_SPEED = "ros2 param set /sim_objects person_speed_mps {speed}"
LIDAR_DROPOUT = ("ros2 service call /sim/lidar_dropout sim_interfaces/srv/LidarDropout "
                 "'{{duration_s: {seconds}}}'")
FALSE_UPDATE = ("ros2 param set /drawing_localizer inject_dx {dx} && "
                "ros2 param set /drawing_localizer inject_dy 0.0 && "
                "ros2 service call /localization/inject_false_update std_srvs/srv/Trigger '{{}}'")
SET_BATTERY = "ros2 param set /sim_pico battery_mv {mv}"

# ---- how the agent's terminal looks: W5's exact patterns (project/agent/TOOLS.md). The
# questions are printed by code (AG-3), so they have a fixed form.
PROMPTS = [
    ("approval", re.compile(r"^Operator> (Draw|Resume) (?P<line_id>L[\w-]+) .*\[y/n/skip/abort\]")),
    ("object", re.compile(r"^Operator> Unexpected object at .*\[w\]ait and recheck")),
    ("resume", re.compile(r"^Operator> \[r\]etry from there")),
    ("startup", re.compile(r"^Operator> (?P<line_id>L[\w-]+) was Running when the agent last stopped")),
]
# The scripted operator answers at once, except a retry after a stop: a person reads the
# stop message first. Answering a retry within the 2 s lidar dropout of S5 is refused by the
# motion gate (correctly) and ends the job, which no operator would do. W7, 2026-11-21.
OPERATOR_PAUSE_S = {"resume": 3.0}
IDLE = re.compile(r"^You>\s*$")    # the agent waiting for the next request
IDLE_TIMEOUT_S = 600.0


class LiveSystem:
    name = "live"
    # The fault hooks are rclpy calls in this process (well under 0.1 s); the injection log's own time is used
    # when it exists, this only for the fallback in S5.
    inject_latency_s = 0.1

    def __init__(self, world_for_plan: dict | None = None):
        self.procs: dict[str, subprocess.Popen] = {}
        self.agent: subprocess.Popen | None = None
        self.lines: queue.Queue = queue.Queue()
        self.run_dir = None
        self.mission_file = None
        self.worlds = world_for_plan or {p: v["world"] for p, v in PLANS.items()}
        self.web: subprocess.Popen | None = None
        self.idle = False           # the agent has printed its idle prompt since the last request
        self.runs_started = 0
        self._seen = 0
        self._truth = _TruthTail()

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

    def _ensure_web(self) -> None:
        """Start W1's web service once (section 6.2) if nothing answers on WEB."""
        if _answers(f"{WEB}/plans"):
            return
        os.makedirs(PLANS_DIR, exist_ok=True)
        log = open(os.path.join(PLANS_DIR, "web.log"), "a")
        self.web = subprocess.Popen(WEB_CMD, shell=True, stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        for _ in range(60):
            time.sleep(0.5)
            if _answers(f"{WEB}/plans"):
                return
        raise RuntimeError(f"web service did not start; see {PLANS_DIR}/web.log")

    def convert_plan(self, dxf: str, name: str, out_dir: str) -> dict:
        """POST /plans (W1: 201 converted, 422 errors). The scenario converts under its own
        name (s1_<plan>) with overwrite, into PLANS_DIR, so the real plan folders are never replaced."""
        self._ensure_web()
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
        self.runs_started += 1
        fill = {"run": run_dir, "mission": mission_path, "world": world, "seed": self.runs_started,
                "job_log": os.path.join(run_dir, rf.JOB_LOG)}
        os.makedirs(os.path.join(run_dir, "ground_truth"), exist_ok=True)
        log = open(os.path.join(run_dir, rf.CONSOLE), "a")
        for key, tmpl in COMMANDS.items():
            self.procs[key] = subprocess.Popen(tmpl.format(**fill), shell=True, stdout=log,
                                               stderr=subprocess.STDOUT, start_new_session=True)
            time.sleep(8.0 if key == "sim" else 1.0)
        self._fill = fill
        self._truth = _TruthTail(os.path.join(run_dir, rf.W2_TRUTH))
        self._wait_ready()
        self.restart_agent()

    def _wait_ready(self) -> None:
        """Wait until the localizer has matched the dock (LC-2), so the agent's first motion
        gate sees a healthy pose; a localizer that refuses fails the run here with its reason."""
        deadline = time.time() + READY_TIMEOUT_S
        last = ""
        while time.time() < deadline:
            r = subprocess.run(HEALTH_ECHO, shell=True, capture_output=True, text=True, timeout=60)
            health = _health_from_echo(r.stdout)
            last = health.get("state", "")
            if last == "ok":
                return
            if last == "refused":
                raise RuntimeError(f"localizer refused to start: {health.get('refusal')}")
            time.sleep(1.0)
        raise RuntimeError(f"stack not ready after {READY_TIMEOUT_S:.0f} s (localization state '{last}')")

    def restart_agent(self) -> None:
        env = dict(os.environ, **{k: v.format(**self._fill) for k, v in AGENT_ENV.items()})
        self.agent = subprocess.Popen(AGENT_CMD.format(**self._fill), shell=True, env=env, text=True,
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                      bufsize=1, start_new_session=True)
        self.lines = queue.Queue()
        self.idle = False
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
        # One Gazebo at a time: make sure no server, bridge or recorder outlives the run.
        subprocess.run(LEFTOVERS, shell=True, capture_output=True)

    # ---- the agent terminal -------------------------------------------------------------------
    def _read_until_idle(self, operator, triggers, out: list) -> None:
        """Answer every question the agent prints until it shows its idle prompt (or exits)."""
        last = time.time()
        while time.time() - last < IDLE_TIMEOUT_S:
            self._check_triggers(triggers)
            try:
                line = self.lines.get(timeout=0.2)
            except queue.Empty:
                continue
            if line is None:                    # the agent exited (or was killed)
                return
            last = time.time()
            out.append(line)
            rf.append_jsonl(os.path.join(self.run_dir, "operator/agent_console.jsonl"), {"t": last, "text": line})
            for kind, pat in PROMPTS:
                m = pat.search(line)
                if m:
                    lid = m.groupdict().get("line_id") or ""
                    ans = operator.answer(Question(kind, lid, line))
                    self._pause(OPERATOR_PAUSE_S.get(kind, 0.0), triggers)
                    self.agent.stdin.write(ans + "\n")
                    self.agent.stdin.flush()
                    break
            else:
                if IDLE.match(line):
                    self.idle = True
                    return

    def _pause(self, seconds: float, triggers) -> None:
        end = time.time() + seconds
        while time.time() < end:
            self._check_triggers(triggers)
            time.sleep(0.1)

    def converse(self, command: str, operator, triggers=()) -> list[str]:
        """Type a request, answer every question the agent prints, return when it is idle again.

        Start-up output (and a start-up question about a line left Running, AG-5) is read first,
        so the request is not taken as the answer to it. Triggers are checked while the job runs."""
        out: list[str] = []
        if not self.idle:
            self._read_until_idle(operator, (), out)
        if self.agent.poll() is not None:
            return out
        self.agent.stdin.write(scripted_command(command) + "\n")
        self.agent.stdin.flush()
        self.idle = False
        self._seen = len(rf.read_jsonl(os.path.join(self.run_dir, rf.JOB_LOG)))
        self._read_until_idle(operator, triggers, out)
        return out

    def _check_triggers(self, triggers) -> None:
        """Fire job-log triggers. A progress trigger (base.progress_at_least) fires when the pen
        has really drawn that far on the line since its Running record: pen-down points of
        Gazebo's ground truth projected on the line (W5's log has no progress records)."""
        if not triggers:
            return
        recs = rf.read_jsonl(os.path.join(self.run_dir, rf.JOB_LOG))
        for raw in recs[self._seen:]:
            for rec in expand(raw):
                for trig in triggers:
                    if trig.fired and trig.once:
                        continue
                    if trig.when(rec):
                        trig.fired = True
                        trig.action(self)
                    lid = getattr(trig.when, "line_id", None)
                    if (lid is not None and trig.fire_at is None and rec.get("event") == "line_state"
                            and rec.get("state") == "Running" and rec.get("line_id") == lid):
                        trig.fire_at = rec.get("t_wall", time.time())     # the line's start (wall)
        self._seen = len(recs)
        self._truth.update()
        for trig in triggers:
            if trig.fire_at is None or trig.fired:
                continue
            metres = getattr(trig.when, "metres", None)
            if metres is not None and self._drawn_on(trig.when.line_id, trig.fire_at) >= metres:
                trig.fired = True
                trig.action(self)

    def _drawn_on(self, line_id: str, since_wall: float) -> float:
        """Metres of the line the pen has drawn since since_wall (true pen tip, pen down)."""
        ln = next(x for x in rf.read_mission(self.run_dir)["lines"] if x["id"] == line_id)
        (x0, y0), (x1, y1) = ln["points"][0], ln["points"][-1]
        length = math.hypot(x1 - x0, y1 - y0)
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        s = [(px - x0) * ux + (py - y0) * uy for tw, px, py, down in self._truth.rows
             if down and tw >= since_wall and abs((py - y0) * ux - (px - x0) * uy) < 0.03]
        return (max(s) - min(s)) if s else 0.0

    # ---- world changes and faults -------------------------------------------------------------
    def _ros(self, cmd: str, kind: str = "", fast=None) -> str:
        """Run a hook: `fast` (an rclpy call in this process) if given, else the ros2 CLI `cmd`.
        The log keeps `cmd` as the readable form of what was done."""
        t0 = time.time()
        if fast is not None:
            try:
                out, rc = str(fast()), 0
            except Exception as exc:        # recorded; the scenario's checks show the effect
                out, rc = f"error: {exc!r}", 1
        else:
            r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=60)
            out, rc = r.stdout, r.returncode
        # t = when the call returned (the fault is in effect by then); t is wall time.
        rf.append_jsonl(os.path.join(self.run_dir, "events/injections.jsonl"),
                        {"kind": kind, "t": time.time(), "t_called": t0, "cmd": cmd, "rc": rc,
                         "out": out[-500:]})
        return out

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
                      path: list | None = None, speed: float = WALK_SPEED_M_S) -> str:
        """A box (or a standing person) through W1's page (POST /sim/objects); a walking person
        through /sim/insert_object with a walk target. W2 logs every object's true position to
        ground_truth/objects.csv (10 Hz, sim time); the adapter no longer writes that file."""
        if kind == "person" and path:
            return self._walk_across(x, y, path[-1], speed)
        self._ensure_web()
        height = 1.7 if kind == "person" else 0.3
        body = {"kind": kind, "x": x, "y": y, "yaw": 0.0, "size": [size_m, size_m, height]}
        return str(self._http("POST", f"{WEB}/sim/objects", body).get("id", ""))

    def _walk_across(self, x: float, y: float, end: list, speed: float = WALK_SPEED_M_S) -> str:
        """One crossing: W2's actor walks (x, y) -> end at `speed`; after one leg (sim time) it is
        replaced by a person standing at end. The speed goes to sim_objects' person_speed_mps
        parameter first (W8, 2026-11-21; before that the actor always walked at 0.4 m/s)."""
        oid = f"walker{uuid.uuid4().hex[:6]}"
        self._ros(SET_PERSON_SPEED.format(speed=speed), "person_speed",
                  lambda: fast_ros().set_param("/sim_objects", "person_speed_mps", float(speed)))
        self._ros(INSERT_PERSON.format(oid=oid, x=x, y=y, wx=end[0], wy=end[1]), "person_walk",
                  lambda: _insert_person(oid, x, y, end[0], end[1]))
        t0 = self._truth.sim_now()
        leg = math.hypot(end[0] - x, end[1] - y) / speed

        def replace():
            while self.procs and self._truth.sim_now() < t0 + leg - 0.1:
                time.sleep(0.05)
            self._ros(REMOVE_OBJECT.format(oid=oid), "person_walk_end", lambda: _remove(oid))
            self._ros(INSERT_PERSON.format(oid=oid + "_stand", x=end[0], y=end[1], wx=0.0, wy=0.0),
                      "person_stand", lambda: _insert_person(oid + "_stand", end[0], end[1], 0.0, 0.0))
        threading.Thread(target=replace, daemon=True).start()
        return oid

    def remove_object(self, oid: str) -> None:
        self._http("DELETE", f"{WEB}/sim/objects/{oid}")

    def lidar_dropout(self, duration_s: float) -> None:
        self._ros(LIDAR_DROPOUT.format(seconds=duration_s), "lidar_dropout", lambda: _dropout(duration_s))

    def false_update(self, offset_m: float) -> None:
        self._ros(FALSE_UPDATE.format(dx=offset_m), "false_update", lambda: _false_update(offset_m))

    def set_battery_mv(self, mv: int) -> None:
        self._ros(SET_BATTERY.format(mv=mv), "battery",
                  lambda: fast_ros().set_param("/sim_pico", "battery_mv", int(mv))
                  and fast_ros().wait_battery(int(mv)))

    def true_pose(self) -> tuple:
        gt = rf.read_gt_pose(self.run_dir)
        if not len(gt):
            return (float("nan"),) * 3
        return float(gt[-1, 1]), float(gt[-1, 2]), float(gt[-1, 3])


HEALTH_ECHO = "ros2 topic echo --once --full-length /localization/health std_msgs/msg/String"
# The [x] keeps pkill from matching the shell that runs it.
LEFTOVERS = ("pkill -9 -f '[i]gn gazebo'; pkill -9 -f '[p]arameter_bridge'; pkill -9 -f '[r]os2 bag record'; "
             "pkill -9 -f '[e]kf_node'; pkill -9 -f '[r]obot_state_publisher'; pkill -9 -f '[a]gent/agent.py'; "
             "pkill -9 -f '[p]roject/(sim/scripts|navigation/nodes|perception/scripts|localization/scripts)'; "
             "pkill -9 -f '[r]ecorder_node.py'; true")


def _answers(url: str) -> bool:
    try:
        with urllib.request.urlopen(url, timeout=2):
            return True
    except (urllib.error.URLError, OSError):
        return False


def _health_from_echo(text: str) -> dict:
    """The JSON of one `ros2 topic echo` of /localization/health (YAML: data: '...')."""
    m = re.search(r"data: '(.*)'", text, re.S)
    if not m:
        return {}
    try:
        return json.loads(m.group(1).replace("''", "'").replace("\n", " "))
    except json.JSONDecodeError:
        return {}


class _TruthTail:
    """Reads W2's ground_truth.csv incrementally (it grows at 50 Hz during a run)."""

    def __init__(self, path: str = ""):
        self.path, self.pos, self.rows, self.header = path, 0, [], None
        self.last_sim = 0.0

    def update(self) -> None:
        if not self.path or not os.path.exists(self.path):
            return
        with open(self.path, "rb") as fh:
            fh.seek(self.pos)
            chunk = fh.read()
        end = chunk.rfind(b"\n")
        if end < 0:
            return
        self.pos += end + 1
        for line in chunk[:end].decode().splitlines():
            parts = line.split(",")
            if self.header is None:
                self.header = parts
                continue
            r = dict(zip(self.header, parts))
            try:
                self.rows.append((float(r["t_wall"]), float(r["pen_x"]), float(r["pen_y"]),
                                  int(float(r["pen_state"])) == rf.W2_PEN_DOWN))
                self.last_sim = float(r["t_sim"])
            except (KeyError, ValueError):
                continue

    def sim_now(self) -> float:
        self.update()
        return self.last_sim


class _FastRos:
    """Service calls and parameter sets from one long-lived rclpy node in the runner.

    The ros2 CLI takes 2-3 s per call (it discovers the graph each time), so an injection
    landed 0.1-0.15 m of drawing later than the scenario asked for. W7, 2026-11-21."""

    def __init__(self):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("w7_scenario_runner")
        self.clients: dict = {}
        ex = MultiThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()

    def call(self, srv_type, name: str, timeout_s: float = 10.0, **fields):
        key = (name, srv_type)
        if key not in self.clients:
            self.clients[key] = self.node.create_client(srv_type, name)
        cli = self.clients[key]
        if not cli.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError(f"service {name} not available")
        req = srv_type.Request()
        for k, v in fields.items():
            setattr(req, k, v)
        fut = cli.call_async(req)
        end = time.time() + timeout_s
        while not fut.done() and time.time() < end:
            time.sleep(0.005)
        if not fut.done():
            raise RuntimeError(f"service {name} did not answer in {timeout_s:.0f} s")
        return fut.result()

    def wait_battery(self, mv: int, timeout_s: float = 5.0) -> bool:
        """Until /pico/drive/status reports mv: the sim publishes it on change or once a second,
        and in live S7 the job started on the last 12 V status (W7, 2026-11-21)."""
        from std_msgs.msg import Int32MultiArray
        seen = threading.Event()
        sub = self.node.create_subscription(
            Int32MultiArray, "/pico/drive/status",
            lambda m: seen.set() if len(m.data) > 1 and int(m.data[1]) == mv else None, 10)
        ok = seen.wait(timeout_s)
        self.node.destroy_subscription(sub)
        if not ok:
            raise RuntimeError(f"/pico/drive/status did not report {mv} mV in {timeout_s:.0f} s")
        time.sleep(0.5)          # the agent's subscriber sees the same message
        return True

    def set_param(self, node_name: str, name: str, value) -> bool:
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        pv = ParameterValue()
        if isinstance(value, bool):
            pv.type, pv.bool_value = ParameterType.PARAMETER_BOOL, value
        elif isinstance(value, int):
            pv.type, pv.integer_value = ParameterType.PARAMETER_INTEGER, value
        else:
            pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, float(value)
        res = self.call(SetParameters, f"{node_name}/set_parameters", parameters=[Parameter(name=name, value=pv)])
        return all(r.successful for r in res.results)


_FAST: _FastRos | None = None


def fast_ros() -> _FastRos:
    global _FAST
    if _FAST is None:
        _FAST = _FastRos()
    return _FAST


def _insert_person(oid: str, x: float, y: float, wx: float, wy: float):
    from sim_interfaces.srv import InsertObject
    return fast_ros().call(InsertObject, "/sim/insert_object", id=oid, kind="person", x=float(x),
                           y=float(y), yaw=0.0, walk_to_x=float(wx), walk_to_y=float(wy))


def _remove(oid: str):
    from sim_interfaces.srv import RemoveObject
    return fast_ros().call(RemoveObject, "/sim/remove_object", id=oid)


def _dropout(seconds: float):
    from sim_interfaces.srv import LidarDropout
    return fast_ros().call(LidarDropout, "/sim/lidar_dropout", duration_s=float(seconds))


def _false_update(dx: float):
    from std_srvs.srv import Trigger
    f = fast_ros()
    ok = f.set_param("/drawing_localizer", "inject_dx", float(dx)) and         f.set_param("/drawing_localizer", "inject_dy", 0.0)
    return (ok, f.call(Trigger, "/localization/inject_false_update"))

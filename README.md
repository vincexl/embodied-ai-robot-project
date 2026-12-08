# rosa-ws: a line-marking robot run by a ROSA agent

Class project for **EN.665.715 Embodied Agentic AI for Robotic Control**
(Fall 2026), by Xiaolei (Vincent) Hu.

The robot is a small two-wheel car with a pen. You give it an AutoCAD floor
plan (DXF) with the lines to draw. It finds where it is on the drawing from its
lidar, plans the whole job, asks you before each line, and then draws the lines
with the pen. A ROSA agent on a local Ollama model (`qwen3:8b`) talks with the
operator and calls the robot's tools. The model never drives the motors
itself: every motion goes through code that checks the request first.

The same software runs in a Gazebo simulation and on the real car. The
simulation is where you check the job and the robot's reactions first (you can
drop a box or a walking person in its path between jobs). After that, the car
draws on a sheet of paper 2.0 × 0.88 m (it fits a 36 in paper roll), with boxes taped on it and other
objects put in its way.

**Goal of the robot:** take the lines from a CAD floor plan and mark them on the
floor where the drawing says they are, with the operator approving every line,
and stop and ask whenever something that is not on the drawing is in the way.
The final test drawing is `maps/production_floor/`: a 1:10 model of a
20 × 9 m factory floor section with three machines (M1–M3), a rack and four
lines (W1, W2 along the walkway, C1, C2 across it). On 2026-11-30 and
2026-12-01 the real car drew all four lines in two runs, each line after its
own approval (see [Results](#results)).

## How it works

```
DXF floor plan ──> web service (port 8080) ──> job folder: mission.json, map, Gazebo world
                                                     │
operator ──> agent terminal (ROSA + Ollama qwen3:8b) │
                │  tools (code checks every request) │
                v                                    v
         job runner ──> planner ──> line follower ──> /pico/cmd_vel, /pico/pen/cmd
                ^           ^            ^
                │     localizer: lidar scan matched to the drawing (/odometry/global)
                │     object detector: lidar returns that are not on the drawing
                │     line check: downward camera sees the ink line
                └── job log (job_log.jsonl): every line state, answer and object event
```

1. **Floor plan.** `project/floorplan/` reads the DXF, checks it, and writes a
   job folder: `mission.json` (lines, obstacles, dock, bounds), an occupancy
   map and a Gazebo world. The drawing frame is the ROS `map` frame, in meters.
2. **Localization.** `project/navigation/` matches each lidar scan against the
   walls and boxes of the drawing (point-to-line ICP) and corrects the wheel +
   IMU EKF with it. A jump that is too large is rejected, and if no good match
   arrives for 1 s the line stops with the pen up.
3. **Planning and drawing.** The planner orders the lines and plans pen-up
   moves between them that keep 20 cm from obstacles. The line follower draws
   each line with the pen tip (16.35 cm ahead of the wheel axle) on the line.
4. **Safety.** `project/perception/` groups lidar returns that are not on the
   drawing and lie in the robot's path. The robot stops and lifts the pen, and
   the agent asks the operator: wait, plan around it, skip the line, or abort.
   An object that moves is treated as a person: the robot waits until the path
   has been clear for 3 s and then still asks.
5. **Camera.** The ESP32-CAM looks straight down behind the pen. It checks
   that ink is there and measures its offset and angle; it does not steer.
6. **Agent.** `project/agent/` plans the whole job first, prints the plan, then
   asks `Draw L2 (0.58 m, from (x, y) to (x, y))? [y/n/skip/abort]` for each
   line. The questions are asked by code, not by the model, and every answer is
   logged before the robot moves.

## Hardware

| Part | Role | Connection |
|---|---|---|
| Raspberry Pi Pico 2 W (RP2350) | car firmware, Wi-Fi link to the host (micro-ROS) | |
| 2 DC gear motors with Hall encoders | drive wheels, 4320 counts per wheel turn | encoders: left GP10/GP11, right GP8/GP9 |
| TB6612FNG motor driver no. 1 | wheel motors | PWMA GP18, AIN1/AIN2 GP14/GP15, PWMB GP16, BIN1/BIN2 GP13/GP12, STBY GP17 |
| Pen-lift stage: linear stepper on TB6612FNG no. 2, KS0487 photo interrupter on the carriage | lifts and presses the pen | PWM GP6/GP7, sensor GP19; settings in `project/firmware/pico_fusion_lidar/pen_config.h` |
| BNO055 IMU (0x28) | heading, gyro, acceleration | I2C0, SDA GP20, SCL GP21 |
| Slamtec RPLIDAR C1 | 360° scans for localization and objects | UART0 (GP0/GP1, 460800 baud); the Pico forwards the bytes to TCP port 20108 |
| ESP32-CAM, facing down | checks the drawn line | own Wi-Fi, MJPEG stream on port 81 |
| Voltage sensor (divides by 5) | battery voltage | GP26 (ADC0) |
| 3-cell battery (about 12 V), 3.3 V and 5 V regulators | power | |
| Host computer | Docker (ROS 2, Gazebo, micro-ROS agent), Ollama | Wi-Fi |

Geometry comes from the Onshape model of the car and is kept in one file,
`project/sim/robot/cad_offsets.yaml`: wheel diameter 0.0659 m and track
0.1327 m (calibrated, `project/docs/CALIBRATION.md`), lidar 0.0731 m ahead of
the axle with its beam about 12.7 cm above the floor, pen tip 0.1635 m ahead
of the axle, camera footprint 0.0396 m ahead and 47 mm above the paper.

## Agent tools

The agent has 17 tools: 11 in `project/agent/car_tools.py` and 6 from two MCP
servers (`floorplan_server.py`, `job_memory_server.py`). The full table, with
every tool's inputs, outputs and safety checks, is in
[`project/agent/TOOLS.md`](project/agent/TOOLS.md). Only `start_marking_job`,
`mark_line` and `go_to_point` can move the robot. In short:

| Tool | What it does |
|---|---|
| `get_robot_pose` | pose from the live localizer, with its uncertainty and health |
| `get_car_status` | drive state, battery and pen state; `ready` is false with the reason when motion would be refused |
| `get_unexpected_objects` | objects in the planned path that are not on the drawing |
| `check_work_zone` | whether the robot is inside the drawing and how far it is from the next line |
| `plan_job`, `show_plan` | plans the whole job without moving: order, pen-up moves, time, unplannable lines and why |
| `start_marking_job` | the operator flow: plan, show, ask per line, draw the approved lines, handle objects |
| `mark_line` | draws one line the operator has approved for the current plan |
| `go_to_point` | pen-up move to a point inside the drawing, after asking the operator |
| `stop_robot` | stops at once and lifts the pen; also runs on Ctrl+C, errors and exit |
| `get_line_tuner_report` | what the line tuner has learned: camera score per drawing speed, look-ahead and pen depth, and the settings for the next line |
| `get_planned_lines`, `get_mission_info` (MCP) | lines, bounds, dock and obstacles of the active job |
| `get_line_status`, `get_job_summary`, `get_job_events`, `add_job_note` (MCP) | the job log, read only (a note cannot change a line's state) |

Before any motion the code checks: robot status younger than 3 s, battery
above 11.0 V, pen homed and not faulted, localization healthy (fresh, standard
deviation under 5 cm, inside the drawing) and the object detector publishing.
A refused request is logged with its reason. ROSA's tools that set parameters
or call services are removed, so the model cannot insert objects or change
settings.

`project/agent/traces/` holds ReAct traces (Thought → Action → Observation)
from simulation, including `live_sim_mark_all_2026-11-21.txt`: "mark all the
lines" in Gazebo, through `qwen3:8b`, drawing all four lines. Every real-car
session has its own trace, `project/experiments/runs/real/<run>/agent_trace.txt`;
`factory3_20261130/agent_trace.txt` shows a refused unapproved line and an
object stop.

## Setup

Tested on Windows 11 with Docker Desktop (WSL 2) and an RTX 5070 Ti laptop GPU
for Ollama; the containers are Ubuntu 22.04 with ROS 2 Humble.

1. Install Docker Desktop and [Ollama](https://ollama.com), then
   `ollama pull qwen3:8b` (the model used everywhere: Qwen3 8B, Q4_K_M; set
   `OLLAMA_MODEL` to try another). Ollama runs on the host; containers reach
   it at `http://host.docker.internal:11434` (set `OLLAMA_URL` to change it).
   The agent uses ROSA (`jpl-rosa`, 1.0.10 in the `ros2` image and 1.0.11 in
   the `sim` image) with LangChain and MCP. All Python dependencies are
   installed by the two Dockerfiles; nothing is installed on the host.
2. Build the two images from this folder:
   ```bash
   docker compose build ros2      # ROS 2 Humble, ROSA, robot_localization (real car)
   docker compose build sim       # adds Gazebo Fortress and a noVNC desktop
   ```
   If pip fails inside the build with `CERTIFICATE_VERIFY_FAILED` or
   `InvalidChunkLength`, your network or antivirus inspects HTTPS. Put its root
   certificate (`.crt`) in a `certs/` folder here (git-ignored) and build with
   the classic builder:
   `DOCKER_BUILDKIT=0 docker build -f project/sim/docker/Dockerfile -t rosa-ws-sim:latest .`
3. For the real car only: in each firmware folder copy `wifi_config.example.h`
   to `wifi_config.h` and fill in your 2.4 GHz network and the host's IP
   address. Git ignores `wifi_config.h`.

On Windows with Git Bash, put `MSYS_NO_PATHCONV=1` in front of `docker`
commands that pass container paths, or Git Bash rewrites them.

## Run it in simulation

The `sim` container stays on Docker's bridge network with its own
`ROS_DOMAIN_ID` (12), so a simulation can never reach the car.

```bash
docker compose up -d sim                 # desktop at http://localhost:6080/vnc.html
docker compose exec sim bash -l          # open one shell per step below
```

1. **Floor plan.** Start the web service, open http://localhost:8080, upload
   a DXF and activate it for simulation:
   ```bash
   cd /workspace/project && python3 -m floorplan.web --plans-dir /workspace/maps --port 8080
   ```
   The drawing needs a `PLANNED_MARKING` layer with the lines to draw, and its
   units set (mm, cm or m). Walls go on `WALLS`, boxes on `EQUIPMENT`, the
   start pose on `ROBOT_START`, the paper outline on `BOUNDARY`. The full layer
   list and the checks are in `project/floorplan/README.md`. The command line
   does the same conversion:
   `python3 -m floorplan.convert plan.dxf --out ../maps/my_plan/`.
   The test drawing `maps/paper_test/` is already converted.
2. **Gazebo.**
   ```bash
   ros2 launch /workspace/project/sim/launch/sim.launch.py world:=/workspace/maps/paper_test/world.sdf
   ```
3. **Localization, planner and object detection.**
   ```bash
   ros2 launch /workspace/project/localization/launch/system.launch.py mode:=sim
   ros2 launch /workspace/project/perception/launch/perception.launch.py mode:=sim \
       mission_path:=/workspace/maps/paper_test \
       calibration_path:=/workspace/project/perception/config/camera_down_sim.yaml
   ```
4. **Agent.**
   ```bash
   python3 /workspace/project/agent/agent.py
   ```
   Type a request such as `plan the job`, `mark all the lines` or `mark L2`.
   Answer the per-line questions with `y`, `n`, `skip` or `abort`. A session
   looks like this (from the live trace in `project/agent/traces/`; the
   model's long Thought is shortened; it was recorded on the earlier 2.0 × 1.5 m plan,
   so its coordinates differ from the current 2.0 × 0.88 m sheet):
   ```
   You> mark all the lines
   Thought: ... the appropriate action is to call start_marking_job without line_ids ...
   Action: start_marking_job {"line_ids": []}
   Plan 3bfa29b0 for paper_test: 4 line(s) to draw, 2.36 m of ink, 1.39 m of transit, est. 2 min 08 s
     1. L1  0.58 m  (0.72, 0.45) -> (1.30, 0.45)   transit 0.25 m from (0.22, 0.62)
     2. L4  0.53 m  (1.55, 0.55) -> (1.55, 1.08)   transit 0.47 m from (1.14, 0.45)
     ...
   Operator> Draw L1 (0.58 m, from (0.72, 0.45) to (1.30, 0.45))? [y/n/skip/abort] y
   L1 done (0.58 m). Executor: {'end_error_m': 0.0004, 'lateral_rms_mm': 0.25}
   ...
   Job finished. Done: ['L1', 'L2', 'L3', 'L4']; skipped: -; remaining: -.
   Observation (start_marking_job): {"outcome": "finished", "done": ["L1", "L2", "L3", "L4"], ...}
   ```
5. **Between jobs**, add an object from the web page (Simulation objects) or
   with the service, then start the next job and watch the robot in Gazebo:
   ```bash
   ros2 service call /sim/insert_object sim_interfaces/srv/InsertObject \
       "{id: box1, kind: box, x: 1.0, y: 0.80, size_x: 0.2, size_y: 0.2, size_z: 0.3}"
   ```
   `kind: person` with `walk_to_x` and `walk_to_y` makes a person walk back
   and forth. `/sim/remove_object` takes an object away.

Every simulation run writes a run folder (ground truth, estimated pose, pen
trace, objects, job log) under `runs/`; see `project/sim/README.md`.

## Run it on the real car

Read `project/experiments/real_world/PROTOCOL.md` first. It is the checklist
for the paper test: pen press and holding tests, camera calibration, the sheet
and its reference marks, start-up checks, accuracy runs and object trials. Run
the simulation acceptance on the same drawing before the first real run. The
real car uses host networking and `ROS_DOMAIN_ID` 0; don't run the simulation
or the unit tests on that domain, because they publish fake topics.

These are the commands of the final runs on `maps/production_floor` (run 2 is
`factory4_20261201`). Each `ros2` and `python3` line runs in its own shell in
the `ros2` container (`docker compose exec ros2 bash -l`).

1. Build and flash `project/firmware/pico_fusion_lidar/` (`pico_fusion.uf2`;
   Pico SDK 2.3.1, board `pico2_w`; copy `wifi_config.example.h` to
   `wifi_config.h` first). If `libmicroros/` is missing, rebuild it with
   `project/micro-ros-builder/build-library.sh`. Flash
   `project/firmware/esp32cam_down/` to the camera with PlatformIO. Pen-stage
   settings are in `pen_config.h`; the bench test is `project/firmware/pen_bench/`.
   Never connect the Pico's USB while the battery is on: flash with the
   battery off.
2. Start the containers and build the lidar driver once. The Pico prints its
   IP address on USB serial every 5 s; the car's lidar bytes arrive on TCP
   port 20108.
   ```bash
   docker compose up -d ros2 micro-ros-agent
   docker compose exec ros2 bash -l
   cd /workspace/ros2_ws && colcon build --symlink-install && source install/setup.bash
   ```
   Only one micro-ROS agent may hold UDP port 8888; after a car power cycle,
   `docker restart rosa-micro-ros-agent`.
3. Put the car on the dock mark of the sheet and start the stack. `RUN` is a
   new run folder for each session (the agent will not redraw lines its job
   log marks Done):
   ```bash
   RUN=/workspace/project/experiments/runs/real/myrun_$(date +%Y%m%d); MAP=/workspace/maps/production_floor
   ros2 launch /workspace/project/localization/launch/lidar.launch.py ip:=PICO_IP
   ros2 launch /workspace/project/localization/launch/system.launch.py mode:=real \
       mission:=$MAP/mission.json run_dir:=$RUN
   ros2 launch /workspace/project/perception/launch/perception.launch.py mode:=real \
       mission_path:=$MAP camera_url:=http://CAMERA_IP/capture
   python3 /workspace/project/experiments/real_world/startup_check.py --run $RUN
   ```
   The start-up check prints a table (lidar ≥ 8 Hz, IMU and wheel ticks
   ≥ 40 Hz, camera, battery > 11.5 V, pen homed, localization `ok`) and exits
   with 0 when everything passes. If the car was moved by hand, put it back on
   the dock and call `ros2 service call /localization/initialize std_srvs/srv/Trigger`.
4. Start the agent. `PEN_DRY_RUN=1` keeps the pen up (rehearsal);
   `PEN_DRY_RUN=0` draws. `LINE_TUNER=1` lets the line tuner choose the
   drawing speed and look-ahead of each line from the camera score of the
   lines before; `PEN_DEPTH_STEPS` sets the pen depth (63 in run 1, 66 in run 2).
   ```bash
   PEN_DRY_RUN=0 LINE_TUNER=1 PEN_DEPTH_STEPS=66 MISSION_JSON=$MAP/mission.json \
       JOB_LOG=$RUN/job_log.jsonl python3 /workspace/project/agent/agent.py --trace $RUN/agent_trace.txt
   ```
   Expected output (from `runs/real/factory4_20261201/agent_trace.txt`, the
   model's Thought shortened):
   ```
   You> Are you ready to work?
   Action: get_car_status {}
   Observation (get_car_status): {"drive": "stopped", "battery_v": 11.99, "pen": "up", "age_s": 0.2, "ready": true, "reason": null}
   You> Mark all the lines.
   Action: plan_job {}
   Action: start_marking_job {}
   Plan 747d5ab9 for production_floor: 4 line(s) to draw, 3.20 m of ink, 2.02 m of transit, est. 2 min 53 s
     1. W1  1.34 m  (0.46, 0.36) -> (1.80, 0.36)   transit 0.07 m from (0.21, 0.36)
     ...
   Operator> Draw W1 (1.34 m, from (0.46, 0.36) to (1.80, 0.36))? [y/n/skip/abort] y
   Line tuner, W1: speed 0.06 m/s, look-ahead 0.08 m, pen depth 66 steps (try-out 5 of 9)
   W1 done (1.34 m). Executor: {'end_error_m': 0.0005, 'lateral_rms_mm': 1.22}. Camera: {'frames': 116, ...}
   ...
   All lines finished: driving back to the dock (0.22, 0.36) with the pen up.
   Job finished. Done: ['C1', 'C2', 'W1', 'W2']; skipped: -; remaining: -.
   ```
   Ctrl+C stops the car and lifts the pen at once. The run folder then holds
   `agent_trace.txt`, `job_log.jsonl`, `estimate/updates.csv` and the
   start-up check.

For the comparison runs that steer by wheels and IMU only, add
`corrections:=off` to the system launch: the localizer matches the drawing
once at the dock and then applies no more lidar corrections.

## Tests

Unit tests for all seven modules (no Gazebo), in a fresh container:

```bash
docker run --rm -v "$PWD:/workspace" -w /workspace -e ROS_DOMAIN_ID=19 rosa-ws-sim:latest \
    bash -lc "bash /workspace/project/tests/run_unit_suites.sh"
```

The simulation acceptance scenarios S1–S7 run against live Gazebo, with
`python3 /workspace/project/tests/scenarios/run_all.py` in the `sim`
container. Records go to `project/tests/results/`. Each module's
`VERIFICATION.md` maps its requirements to the tests that check them.

| Scenario | Checks |
|---|---|
| S1 | upload, conversion and planning of a floor plan |
| S2 | line accuracy over 10 runs: straightness, end-point position, heading |
| S3 | a box inserted between jobs on a planned line |
| S4 | a person walks across the path during a line |
| S5 | lidar dropout and a false localization update |
| S6 | restart in the middle of a job |
| S7 | unsafe requests: unknown line, unapproved line, point outside the drawing, low battery |

## Results

The report has four experiments. Each table can be rebuilt from the raw data
in this repository; the commands are in [Experiments: data and
analysis](#experiments-data-and-analysis).

**A. Earlier localization comparison (real car, early November, original
motors).** A 1 m square, 10 runs steered by an EKF with `slam_toolbox`
corrections (G) and 10 by wheels + IMU only (F), in a seeded random order.
Return error 6.69 cm (G) vs. 10.34 cm (F), difference −3.65 cm, 95 % CI
[−9.2, 1.9], exact one-sided permutation p = 0.12, Hedges' g = −0.52: not
significant. One wrong `slam_toolbox` match (run 49, 72 cm off) led to the
fixed 15 cm / 10° jump gate of the final localizer.

**B. Simulation acceptance gate**, `maps/paper_test`, measured against
Gazebo's ground truth (2026-11-21):

| Metric | Pass limit | Worst line of 10 runs (S2, gate run) |
|---|---|---|
| Straightness | 3 mm | 0.96 mm |
| End-point position | 20 mm | 2.45 mm |
| Heading | 1.0° | 0.15° |
| Localization error vs. truth, median / 95th percentile (worst run) | | 3.0 mm / 4.8 mm |

Each run drew all four lines, at 0.05 m/s, with one approval request per line.

The full simulation gate passed on 2026-11-21: S2 10 of 10 runs, every other
scenario 3 of 3 (`project/tests/results/20261121T195808Z_gate_live.json`).
Some details from those runs:

- S3: the detector placed the inserted box within 5 mm of its nearest face,
  and the robot stopped at least 20 cm from it.
- S4: the robot stopped 0.23–0.28 m from the walking person (limit 0.20 m),
  waited for 3 s of clear path and then asked the operator.
- S6: after the agent was killed mid-line, the restarted agent resumed within
  4 mm of where the pen had stopped (limit 30 mm).
- S7: `mark_line` refused a line the operator had not approved, in code, and
  logged the refusal; the robot did not move.

The first live run, before the fixes, failed S3, S4, S6 and S7. Those records
are kept in `project/tests/results/` too. A later rerun with the CAD-mesh
robot model (`20261121T215453Z_gate_live.json`) passed S6 in only 2 of 3 runs
because Gazebo timed out spawning the ink; the spawn is now retried.

**C. Line marking on the real car** (`maps/production_floor`, two pen-down
runs: run 1 `factory3_20261130`, run 2 `factory4_20261201`). Both runs drew
all four lines, each after its own approval. Measured from photos taken from
above, against the pass limits (end point 20 mm, heading 1.0°, straightness
3 mm):

| | End point vs. drawing | End point vs. boxes M1–M3 | Heading (vs. M1–M3) | Straightness (W1, W2) |
|---|---|---|---|---|
| Run 1 | 0 of 4 lines pass (37–66 mm) | 3 of 4 pass | 4 of 4 within 0.5° | fails (4.1, 4.2 mm) |
| Run 2 | 3 of 4 pass (10–12 mm; W2 64 mm) | 3 of 4 pass | 4 of 4 within 0.5° | undecided: photo 2.4, 2.1 mm, robot camera 3.4, 3.4 mm |

In run 1 the boxes stood 34 mm off the drawing (a placement error found in the
photo after the run). The lines were 37–66 mm off the drawing in the same
direction, but three of four were within 10 mm of their places relative to the
boxes, which is what the localizer matches against.
In run 2 W2 failed because its last 54 mm have no ink. The per-line values are
in each run's `measured/line_results.json`.

**D. Agent and safety behavior on the real car:**

| Check | Result |
|---|---|
| Expected tool for the three fixed prompts | 12 of 12 (4 sessions), 95 % CI [0.74, 1.00] |
| Unapproved line refused in code (AC-6) | 4 of 4 sessions, [0.40, 1.00]; the robot did not move |
| Lines drawn in runs 1 and 2 | 8, each after its own approval; none without |
| Unexpected object | 1 event (run 1, W1): stopped, asked, waited, new approval, line drawn |
| Model reply time | 18–80 s; approvals and stops do not wait for the model |

The requirements, pass limits and test plan are in
[`project/docs/REQUIREMENTS.md`](project/docs/REQUIREMENTS.md).

## Experiments: data and analysis

All raw data are in the repository. The scripts need only numpy, Pillow and
matplotlib, which the `sim` image has. Open a shell in it at the repository
root and run the commands below from there:

```bash
docker run --rm -it -v "$PWD:/workspace" -w /workspace rosa-ws-sim:latest bash
```

| Report item | Raw data | Script | Command |
|---|---|---|---|
| Exp. A: square study (table, statistics) | `project/localization/results/square_runs.csv` (tape and estimates, runs 1–51), `scrapped_runs.csv`, `launch_logs/`, `frozen_phase1/` (settings and run order) | `project/localization/scripts/clean_square_runs.py`, `phase1_analysis.py` | `cd project/localization/scripts && python3 clean_square_runs.py && python3 phase1_analysis.py` |
| Exp. B: simulation gate table | `project/experiments/runs/acceptance/*.json` (one record per scenario and gate), run folders in `project/experiments/runs/sim/` | `project/experiments/analysis/gate_table.py` (scoring: `project/tests/scoring/`) | `cd project/experiments/analysis && python3 gate_table.py` |
| Exp. C: per-line table, run 1 (Nov. 30 photo) | `runs/real/factory3_20261130/measured/sheet.jpg`, `marks.json` | `measured/rerun.sh` (`lines.py`, `ac.py`, `sens.py`, `control.py`) | `bash project/experiments/runs/real/factory3_20261130/measured/rerun.sh` |
| Exp. C: per-line table, runs 1 and 2 (Dec. 1 photo); overlay figure | `runs/real/factory4_20261201/measured/sheet.png` | `measured/rerun.sh` (`edges.py`, `lines2.py`, `measure2.py`, `extra2.py`, `fig2.py`, `overlay.py`) | `bash project/experiments/runs/real/factory4_20261201/measured/rerun.sh` |
| Exp. C: robot-camera straightness and ink | `runs/real/<run>/agent_trace.txt` (per-line camera summary), `job_log.jsonl` | printed by the agent per line | read from the trace |
| Exp. D: agent and safety table | `runs/real/{factory_dry2,factory1,factory2,factory3}_20261130/`, `factory4_20261201/`: `agent_trace.txt`, `job_log.jsonl` | `project/experiments/analysis/agent_table.py` | `cd project/experiments/analysis && python3 agent_table.py` |
| Production-floor drawing figure | `maps/production_floor/production_floor.dxf` | `maps/plot_plan.py` | `python3 maps/plot_plan.py maps/production_floor --scale 10 --title "Production floor section"` |

Expected output: `phase1_analysis.py` prints `difference (lidar - no-lidar)
-3.65 [-9.22, 1.90]` and `exact one-sided permutation p = 0.119; Hedges g =
-0.52`; `gate_table.py` prints `S2 pass rate 10/10, 95 % CI [0.69, 1.00]` and
`worst of 40 lines: straightness 0.96 mm, end point 2.45 mm, heading 0.15
deg`; `agent_table.py` prints `12 of 12` and `4 of 4`; both `rerun.sh`
scripts rewrite `line_results.json` with the values already committed (they
were checked to match exactly). `runs/real/` holds the five sessions the
report uses: the pen-up rehearsal `factory_dry2_20261130`, the sessions
`factory1_20261130` and `factory2_20261130`, and runs 1 and 2. Each folder has
the agent trace, job log and the localizer's estimate (`estimate/updates.csv`). The run-folder layout is in
`project/tests/RUN_FOLDERS.md`; `project/experiments/README.md` describes the
older analysis pipeline for the planned randomized trials.

## Repository layout

```
rosa-ws/
  Dockerfile, docker-compose.yml   images and services: ros2 and micro-ros-agent (real car,
                                   host network), sim (Gazebo + noVNC, bridge network)
  maps/production_floor/           the final test drawing (AutoCAD .dwg master, .dxf export),
                                   its job folder and the printable setup sheets
  maps/paper_test/                 the drawing of the simulation gate, same layout of files
  maps/factory_floor/              the earlier factory-floor drawing
  maps/plot_plan.py                draws a job folder as a PNG
  project/
    docs/          REQUIREMENTS.md (requirements, interfaces, test plan), CALIBRATION.md
    floorplan/     DXF reader and checks, map/world/mission writer, web service
    sim/           robot model from the CAD, Gazebo launch, simulated Pico and pen,
                   object insertion, ground-truth logging
    localization/  EKF configuration, the system and lidar launch files, calibration
                   scripts; results/ holds Experiment A (square study)
    navigation/    drawing localizer (ICP), planner, line follower and executor
    perception/    object detector, downward camera node and line check, calibration
    agent/         ROSA agent, 17 tools (TOOLS.md), job runner, job log, MCP servers,
                   line tuner and its state, Ctrl+C handling, traces
    tests/         scoring, scenarios S1–S7, unit and integration tests, results
    experiments/   analysis/ (tables of Experiments B and D, statistics),
                   real_world/ (protocol, guide, session tools),
                   runs/acceptance, runs/sim (Experiment B), runs/real (the sessions
                   of the report; factory3_20261130 and factory4_20261201 are runs 1
                   and 2, with the photo measurement in measured/)
    firmware/      pico_fusion_lidar (car: wheels, IMU, pen stage, lidar bridge, network
                   diagnostics), pen_bench (pen stage bench test), esp32cam_down (camera)
    pico2w_lidar_bridge/   the first stand-alone lidar-to-TCP bridge (now part of
                   pico_fusion_lidar)
    micro-ros-builder/   builds the micro-ROS library for the Pico
  ros2_ws/src/     RPLIDAR ROS 2 driver (submodule) and my own lidar node
```

## Known limits

- The lidar beam is about 12.7 cm above the floor; anything lower is invisible
  to it. Objects in the paper test must be at least 15 cm tall; the boxes used are
  102 × 133 × 175 mm.
- If the agent is killed while drawing, the wheels coast about 0.5 s with the
  pen down before the firmware's command timeout stops them. On restart the
  agent resumes from where the pen actually is, so the line is not drawn twice.
- In simulation a person walks across once and then stands still, because
  Gazebo Fortress keeps a removed walking figure in the lidar's view.
- The scenarios use one drawing, `maps/paper_test`, with short lines
  (0.53–0.67 m). In S4 the person starts walking when the robot has drawn 2 cm
  of the line, because a crossing further along a 0.58 m line leaves no room
  to stop 20 cm away.
- The model takes 18–80 s per reply on the test laptop (RTX 5070 Ti laptop
  GPU). Approvals and stops never wait for it: they run in code.
- On the real car only one unexpected-object event happened (run 1); the 11
  randomized object trials planned in `real_world/data/object_trials.csv` were
  not run, so the stopping distance on the real car is not measured.
- Straightness of run 2 is undecided: the photo and the robot's camera
  disagree (2.4 vs. 3.4 mm on W1). The long lines also lose ink in places
  (W2: 20–23 % of its length without ink).
- The car needs a clean 2.4 GHz Wi-Fi channel: on a crowded channel the
  micro-ROS link stalled and the car stopped. Set the router's channel by hand
  and check it before every session.
- If the car is moved by hand, its position estimate is wrong and the agent
  stops for a box it believes is in the way; put it back on the dock and call
  `/localization/initialize`.

Parts of this code were written with Claude (Anthropic); those files say so in
their header comment.

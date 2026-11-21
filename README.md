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
draws on a sheet of paper about 2.0 × 1.5 m, with boxes taped on it and other
objects put in its way.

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
0.1338 m (calibrated, `project/docs/CALIBRATION.md`), lidar 0.0731 m ahead of
the axle with its beam about 12.7 cm above the floor, pen tip 0.1635 m ahead
of the axle, camera footprint 0.0396 m ahead and 47 mm above the paper.

## Agent tools

The full table, with every tool's inputs, outputs and safety checks, is in
[`project/agent/TOOLS.md`](project/agent/TOOLS.md). In short:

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
| `get_planned_lines`, `get_mission_info` (MCP) | lines, bounds, dock and obstacles of the active job |
| `get_line_status`, `get_job_summary`, `get_job_events`, `add_job_note` (MCP) | the job log, read only (a note cannot change a line's state) |

Before any motion the code checks: robot status younger than 3 s, battery
above 11.0 V, pen homed and not faulted, localization healthy (fresh, standard
deviation under 5 cm, inside the drawing) and the object detector publishing.
A refused request is logged with its reason. ROSA's tools that set parameters
or call services are removed, so the model cannot insert objects or change
settings.

`project/agent/traces/` holds ReAct traces (Thought → Action → Observation)
from real runs, including `live_sim_mark_all_2026-11-21.txt`: "mark all the
lines" in Gazebo, through `qwen3:8b`, drawing all four lines.

## Setup

1. Install Docker Desktop and [Ollama](https://ollama.com), then
   `ollama pull qwen3:8b`. Ollama runs on the host; containers reach it at
   `http://host.docker.internal:11434`.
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
   model's long Thought is shortened):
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

1. Build and flash `project/firmware/pico_fusion_lidar/` (`pico_fusion.uf2`;
   Pico SDK 2.3.1, board `pico2_w`). If `libmicroros/` is missing, rebuild it
   with `project/micro-ros-builder/build-library.sh`. Flash
   `project/firmware/esp32cam_down/` to the camera with PlatformIO.
2. Start the containers, build the lidar driver once, and start the lidar
   node (the Pico prints its IP address on USB serial every 5 s):
   ```bash
   docker compose up -d ros2 micro-ros-agent
   docker compose exec ros2 bash -l
   cd /workspace/ros2_ws && colcon build --symlink-install && source install/setup.bash
   ros2 run rplidar_ros rplidar_node --ros-args -p channel_type:=tcp -p tcp_ip:=PICO_IP \
       -p tcp_port:=20108 -p frame_id:=laser -p scan_mode:=Standard
   ```
   Only one micro-ROS agent may hold UDP port 8888.
3. Activate the plan for the real robot (web page, `mode=real`), put the car on
   the dock mark, and start the same stack as in simulation with `mode:=real`:
   ```bash
   ros2 launch /workspace/project/localization/launch/system.launch.py mode:=real
   ros2 launch /workspace/project/perception/launch/perception.launch.py mode:=real \
       mission_path:=/workspace/maps/paper_test camera_url:=http://CAMERA_IP:81/stream
   python3 /workspace/project/agent/agent.py
   ```
   For the comparison runs that steer by wheels and IMU only, add
   `corrections:=off` to the first launch: the localizer matches the drawing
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

## Results so far

Simulation, `maps/paper_test`, measured against Gazebo's ground truth
(2026-11-21):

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
are kept in `project/tests/results/` too.

The real-car tests have not been run yet. The requirements, pass limits and
test plan are in [`project/docs/REQUIREMENTS.md`](project/docs/REQUIREMENTS.md).

## Repository layout

```
rosa-ws/
  Dockerfile, docker-compose.yml   images and services: ros2 and micro-ros-agent (real car,
                                   host network), sim (Gazebo + noVNC, bridge network)
  maps/paper_test/                 the paper test drawing (DXF) and its job folder
  maps/factory_floor/              the earlier factory-floor drawing
  project/
    docs/          REQUIREMENTS.md (requirements, interfaces, test plan), CALIBRATION.md
    floorplan/     DXF reader and checks, map/world/mission writer, web service
    sim/           robot model from the CAD, Gazebo launch, simulated Pico and pen,
                   object insertion, ground-truth logging
    localization/  EKF configuration and the system launch file
    navigation/    drawing localizer (ICP), planner, line follower and executor
    perception/    object detector, downward camera node and line check, calibration
    agent/         ROSA agent, tools, job runner, job log, MCP servers, traces
    tests/         scoring, scenarios S1–S7, unit and integration tests, results
    experiments/   simulation run folders, real-world protocol and analysis
    firmware/      pico_fusion_lidar (car), pen_bench (pen stage bench test),
                   esp32cam_down (downward camera)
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
- The stopping-distance budget uses estimated latencies; the real-car object
  trials measure it.

Parts of this code were written with Claude (Anthropic); those files say so in
their header comment.

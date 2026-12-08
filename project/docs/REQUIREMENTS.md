# Line-marking robot: system requirements

Version 0.1, 2026-11-20. Draft for review before any code is written.

This document turns the project goal into numbered, testable requirements. It
was checked against the first-draft report ("An Indoor Line-Marking Robot with
GNSS-Free Localization and a Language-Agent Operator"), the Canvas descriptions
of the four final deliverables, the code already in this repository, and the
pen-lift stage work finished on 2026-11-20. Section 2 lists what those sources
add to the original request. Section 9 lists the decisions that are still open.

Each requirement has an ID, a priority and a way to verify it.

- **Must**: the project fails without it.
- **Should**: expected for a good grade; drop it only to protect a Must.
- **Could**: only if time is left.

Verification methods: **T** = automated test, **S** = simulation scenario,
**R** = run on the real robot, **I** = inspection of code or documents.

---

## 1. Goal and scope

An operator uploads an AutoCAD floor plan with the lines to mark. The system
turns it into a map and a simulated world. In simulation, the operator directs
a ROSA agent in plain language to mark the lines. The agent plans the whole job
first, then asks permission before each line. If it meets an object or a person
that is not on the plan, it stops and asks the operator what to do. Between
jobs, the operator can add objects to the simulated world and watch how the
robot reacts.

Once autonomy and localization pass in simulation, the operator switches the
same system to the real robot. It draws on a large sheet of paper, with boxes
taped to the paper as the mapped landmarks and unexpected objects placed at
random. The robot must locate itself against the drawing from its lidar in
real time, draw lines that are straight and in the right place, and respond
safely to the unexpected objects. The downward ESP32-CAM checks that the drawn
line is there and aligned.

**Deadline.** All four deliverables are due **Tue Dec 1, 2026** (Group 1
presents that day; Canvas shows Dec 8). That leaves 11 days from this draft,
including Thanksgiving. Section 8 orders the work so a complete, honest system
exists by Nov 28 even if the Should items slip.

**Out of scope.** Arcs, circles, splines and text from the drawing; paint
(the pen draws ink); multi-robot work; operation outside the paper sheet or
the simulated room.

---

## 2. What the paper, the course and the code add to the request

These items are not in the original request but follow from the sources. They
are written into the requirements below.

| # | Gap | Source | Where it is handled |
|---|---|---|---|
| G1 | The real robot needs its own small drawing at paper scale. The existing `factory_floor.dxf` is 40 m across; the paper is a few meters at most. | Request + `maps/factory_floor/` | FP-2, RW-1 |
| G2 | The lidar beam is about 12.7 cm above the floor (9.4 cm above the axle plus the 3.3 cm wheel radius). Boxes and unexpected objects lower than about 15 cm are invisible to it. Returns closer than 12 cm are discarded. | Paper §III-A, §III-B | RW-2, SF-6 |
| G3 | The pen is not on the wheel axle, so a turn in place moves the pen. The pen must be up for every turn and every transit, and the planner must plan the pen tip's path, not the axle center's. | Pen-lift stage + CAD model | PL-3, PL-4 |
| G4 | Stopping, not localization, caused the largest errors (estimate within 4 cm, robot stopped 15–25 cm off). Each line must be driven in closed loop on absolute pose, with no relative legs. | Paper §V-C, conclusion item 1 | NV-2, NV-3 |
| G5 | `slam_toolbox` once matched 72 cm off and the filter accepted it, and the matcher went silent in the last leg of every run. Pose updates need a gate, and localization must stay active to the end of every line. | Paper §V-C, conclusion item 2 | LC-3, LC-4 |
| G6 | The agent's work-zone check must use the real localization estimate in the drawing frame, not a simulated dock pose. The planning agent and the motion tools must be one agent. | Paper §III-C, conclusion items 3 and 5 | AG-1, LC-1 |
| G7 | Straightness has never been measured; the report lists it as a construct threat. It is now the main pass criterion, so it needs a measurement method and ground truth. | Paper §IV-E, conclusion item 4 | AC-1–AC-5 |
| G8 | The course needs statistics on the final result: confidence intervals, a planned test, a p-value, an effect size, and at least one failed run explained. | Canvas report page | EV-1–EV-4 |
| G9 | The demo needs the real robot, a readable ReAct trace, an approval prompt or refusal, and one failure explained, in 3–5 minutes. Simulation may be added but does not replace the real robot. | Canvas demo page | DL-2 |
| G10 | The repository must reproduce both the simulation and the real run from a fresh clone, list every ROSA tool with its safety checks, include raw data and analysis scripts, and keep `wifi_config.h` out of git. | Canvas code page | DL-3, DL-4 |
| G11 | AutoCAD saves `.dwg`, but the existing reader (`ezdxf`) reads only `.dxf`. Either the upload takes DXF, or the service converts DWG. | `floorplan_server.py` | FP-1, open decision D2 |
| G12 | The drawing must use a known layer convention, or the converter cannot tell walls from lines to mark. | `draw_factory_floor.py` | FP-3 |
| G13 | The pen-stage watchdog lifts the pen 2 s after the last pen-down command. The line follower must resend pen-down at least once a second for the whole line. | Pen firmware guide | PL-2 |
| G14 | The ESP32-CAM currently serves single JPEG photos over HTTP (`/capture`, 640×480). Its frame rate over Wi-Fi limits how it can be used; it has never been mounted facing down or calibrated to millimeters. | Module 8 camera firmware | VS-1–VS-5 |
| G15 | The simulation must present the same ROS interface as the real car (topic names, message types, the pen status), or the agent and tools would differ between the two. | Request: "switch to the real world" | SM-6, section 6 |
| G16 | A stale micro-ROS session duplicated topics, and the Pico rebooted at 11.2 V. Start-up checks for both are needed before any real run. | Paper §IV-D pilot | RW-5 |
| G17 | The Onshape model is the source for the sensor and pen offsets in the robot model. The current offsets (lidar 6.1 cm ahead, 9.4 cm up) came from an older CAD revision, and the camera and pen offsets were never recorded. | Request + paper §III-A | SM-2 |

---

## 3. Functional requirements

### 3.1 Floor plan upload and conversion (FP)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| FP-1 | A web service lets the operator upload a floor plan as DXF (R2000 or later). If decision D2 allows DWG, it converts DWG to DXF first. | Must | T |
| FP-2 | The service accepts any drawing size. It reads the units from `$INSUNITS` (mm, cm or m) and refuses a drawing with no units. | Must | T |
| FP-3 | The service reads this layer convention, the same one `draw_factory_floor.py` uses: `PLANNED_MARKING` (lines to draw; each entity tagged with a line id in XDATA `LINEMARK`, otherwise numbered L1, L2, ... in drawing order), `WALLS` and `EQUIPMENT` (obstacles and lidar landmarks; on the paper test, the taped boxes), `COLUMNS` (landmarks), `ROBOT_START` (dock pose: a circle for the position and a line for the heading). Other layers are ignored. | Must | T |
| FP-4 | It validates the drawing and reports every problem in plain words: missing layers, no lines to mark, duplicate ids, a line that crosses an obstacle, a line shorter than 5 cm, a line within the robot's half-width of a wall (the robot cannot reach it), no dock pose. It still converts a drawing with warnings, but not one with errors. | Must | T |
| FP-5 | It accepts `LINE` and `LWPOLYLINE`/`POLYLINE` entities with straight segments on `PLANNED_MARKING`. A polyline becomes one line with several segments. Arcs and other entities are reported as unsupported. | Must | T |
| FP-6 | From one upload it produces, in one job folder: (a) an occupancy grid (`map.pgm` and `map.yaml`, 1 cm cells, drawing origin preserved) for RViz and localization; (b) a Gazebo world (`world.sdf`) with walls and equipment extruded to a set height; (c) `mission.json` (section 6.3) with the lines, landmarks and dock pose in meters; (d) a preview image. | Must | T |
| FP-7 | The drawing frame is the map frame: x and y in meters as drawn, no rotation or shift. Every later step (planning, localization, scoring) uses this frame. | Must | I |
| FP-8 | The web page shows the preview with line ids, the warnings, and buttons to start the simulation with this plan or make it the active plan for the real robot. | Should | S |
| FP-9 | Uploaded files are kept in `maps/<plan-name>/` with a checksum, so every run can be traced to the exact drawing. | Should | I |

### 3.2 Simulation (SM)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| SM-1 | Gazebo Fortress (as in Module 6) runs the generated world in the Docker container, shown through the noVNC browser desktop, with RViz beside it. | Must | S |
| SM-2 | The robot model (URDF/xacro) uses the dimensions of the current Onshape model: wheel diameter 65.9 mm and track 133.8 mm (calibrated values override CAD), the lidar pose, the downward camera pose and field of view, the pen tip position, and the footprint used for collision checks. The offsets taken from CAD are listed in one table in the repository. | Must | I |
| SM-3 | The simulated robot has a 2D lidar matching the RPLIDAR C1 (10 Hz, 720 bins, 0.05–12 m, the 12 cm minimum-range filter applied the same way), an IMU, wheel odometry with realistic noise, and a downward camera. | Must | S |
| SM-4 | A simulated pen stage accepts the same commands as the real one (`/pico/pen/cmd`: 0 up, 1 down, 2 home), reports the same states in `/pico/drive/status`, takes about the same time to move (0.6 s), and applies the same 2 s watchdog. | Must | T |
| SM-5 | While the simulated pen is down, its trace is drawn on the floor (a visible mark in Gazebo and a recorded polyline), so the downward camera sees it and the run can be scored against the drawing. | Must | S |
| SM-6 | The simulation publishes and subscribes the same topic names and message types as the real car (section 6.1). The agent, the tools and the navigation code do not know which one they are talking to. | Must | T |
| SM-7 | Between jobs the operator can insert a box (size and pose chosen in the web page or by command) or a person (a Gazebo actor that stands or walks a short path) into the running world, and remove it again. Objects inserted this way are not added to the map. | Must | S |
| SM-8 | Gazebo's true robot pose and the recorded pen trace are logged for every run, so localization and line accuracy are scored against ground truth automatically. | Must | T |
| SM-9 | A headless mode (`gui:=false`) runs the scenario tests of section 7 without the desktop. | Should | T |

### 3.3 Localization against the drawing (LC)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| LC-1 | The robot's pose is estimated in the drawing frame in real time from wheel odometry, the IMU and lidar scans matched to the map built from the drawing (WALLS, EQUIPMENT, COLUMNS; on paper, the boxes). The existing wheel and IMU EKF stays as the `odom` layer. | Must | S, R |
| LC-2 | The start pose comes from the dock pose in the drawing, and the localizer refines it from the first scans before any motion. If it cannot match the scans to the map with confidence, it refuses to start and says why. | Must | S, R |
| LC-3 | Lidar pose updates are gated: an update far from the filter's prediction (default 15 cm or 10°, to be tuned) is rejected and logged, not fused. This is the fix for run 49 in the report. | Must | T, S |
| LC-4 | The localizer produces updates for the whole of every line, with no silent stretch longer than 1.5 s while the robot moves. A gap longer than that stops the line (pen up) and is reported. (1 s until 2026-11-27: on the real car, Wi-Fi gaps in `/scan` and updates rejected in the turn in place ran 1.01-1.10 s and stopped 11 of 12 tries in dry run 9; 1.5 s of wheel and IMU dead reckoning drifts about 1 mm at these speeds. The obstacle stop keeps its own 1.0 s scan timeout.) | Must | S, R |
| LC-5 | Localization publishes a covariance or quality score. The agent's tools refuse to start a line if the position uncertainty is above the accuracy budget (AC-2). | Should | T |
| LC-6 | The estimate in the drawing frame is accurate to 1 cm (median) and 2 cm (95th percentile) in simulation, against Gazebo ground truth, along all lines of the test plan. | Must | S |

### 3.4 Planning (PL)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| PL-1 | Before asking for any permission, the system plans the whole job: the order of the lines, the transit path to each line start, the approach direction, every pen-down and pen-up point, and every turn. The plan is shown in RViz (lines to draw, transits, pen events) and summarized in the agent's terminal with total length and estimated time. | Must | S |
| PL-2 | While a line is drawn, pen-down is resent at least once a second (the firmware lifts the pen 2 s after the last command). Pen-up is sent before every turn, every transit and every stop. | Must | T |
| PL-3 | The plan is made for the pen tip, not the axle center. The robot approaches each line on the line's own axis far enough before the start point that its heading has settled, lowers the pen when the tip reaches the start point, and lifts it when the tip reaches the end point. | Must | T, S |
| PL-4 | Transits keep the whole robot footprint (plus a 5 cm margin) away from known obstacles, and keep the wheels off lines already drawn where the plan allows (fresh ink smears). | Must, smear avoidance Should | T |
| PL-5 | Line order is chosen to keep transits short (greedy nearest-start is enough), with lines that are done excluded and an aborted line resumed from where it stopped. | Should | T |
| PL-6 | When the operator inserts or confirms a new obstacle, the remaining plan is recomputed around it, keeping the footprint at least 20 cm from it (SF-4), and the changed plan is shown again before the next permission request. | Must | S |
| PL-7 | Each line is checked against the drawing at planning time: a line the robot cannot reach without crossing an obstacle is listed as not plannable, with the reason, instead of being attempted. | Must | T |

### 3.5 Motion and line drawing (NV)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| NV-1 | All motion goes through the existing velocity interface (`/pico/cmd_vel`, wheel PID on the Pico). The language model never sets speeds or pen states directly; it calls tools, and the tools run the planned motion in code. | Must | I |
| NV-2 | Each line is driven by a path-following controller that closes the loop on the absolute pose in the drawing frame: it steers to keep the pen tip on the line (lateral error and heading error, as in the look-ahead law of the Lianshi patent cited in the report) and stops when the pen tip reaches the end point. | Must | S, R |
| NV-3 | Stopping is done on the remaining distance to the end point measured on the absolute pose, not on a coast time or a relative distance. | Must | S, R |
| NV-4 | Drawing speed is fixed and slow enough for the pen and the localization (default 0.05 m/s, to tune); transit speed may be higher (default 0.15 m/s). | Must | S |
| NV-5 | If the lateral error of the pen tip exceeds a limit while drawing (default 15 mm), the robot lifts the pen, stops, and reports the line as aborted at that distance. | Should | S |

### 3.6 Vision: downward line check (VS)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| VS-1 | A ROS 2 node reads the downward ESP32-CAM (real) or the simulated camera (sim) and publishes images on the same topic in both modes. | Must | S, R |
| VS-2 | The camera is calibrated to the floor plane: a printed target gives the pixels-to-millimeters scale and the camera's offset from the pen tip, stored in a config file. | Must | R |
| VS-3 | A line detector reports, for each frame, whether the drawn line is present under the camera, and its lateral offset (mm) and angle (degrees) relative to the robot's planned line. Results are published on `/line_check` (section 6.1). | Must | S, R |
| VS-4 | While a line is drawn, the system checks that the line is present behind the pen. If it is missing for more than 5 cm of travel (pen not touching, pen out of ink), it stops and asks the operator. | Should | S, R |
| VS-5 | After each line, the camera readings along the line give a measured straightness and offset, stored in the job log next to the localization-based estimate. | Should | S, R |
| VS-6 | The lateral offset from the camera may be fed back to the line controller to improve straightness (the camera sees the ink just drawn). Only if it does not delay the Must items. | Could | S |

### 3.7 Unexpected objects and safety (SF)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| SF-1 | Lidar returns that do not match the map and fall within the robot's planned path corridor ahead (footprint plus 20 cm, the SF-4 margin, up to 0.6 m ahead; changed from 10 cm on 2026-11-21 to match SF-4) are grouped into objects. An object seen in at least 3 consecutive scans is an unexpected object. While turning in place it is the footprint over the rest of the turn plus 20 cm; with no path it is straight ahead (both 2026-11-28). Before a move the executor publishes its route and waits until the detector has checked that route. Known limit, accepted 2026-11-28: returns outside the drawing bounds are ignored, while the body overhangs the edge by 8 cm or more in places, so the robot does not stop for an object just off the sheet; the operator keeps 40 cm around the sheet clear. | Must | S, R |
| SF-2 | When an unexpected object is detected, the robot stops at once (pen up), and the agent tells the operator what it saw (position in the drawing frame, size, distance) and asks what to do: wait and recheck, plan around it, skip the line, or abort the job. It does not move until the operator answers. | Must | S, R |
| SF-3 | An object that moves between scans is treated as a person: the robot stops, lifts the pen and waits until the path has been clear for 3 s, then still asks the operator before going on. | Must | S |
| SF-4 | The robot keeps at least 20 cm between its footprint and any detected object while moving (the lidar cannot see closer than 12 cm). Stopping from drawing or transit speed must fit inside that margin. | Must | S, R |
| SF-5 | Existing safety checks stay: battery under 11.0 V refuses motion; a status older than 3 s refuses motion; the firmware's `cmd_vel` timeout stops the wheels; the pen watchdog lifts the pen; `stop_robot` and Ctrl+C always stop the wheels and lift the pen. | Must | T, R |
| SF-6 | Objects lower than the lidar beam (about 13 cm) are not detected. The real-world test uses objects at least 15 cm tall (the boxes bought are 175 mm; changed from 20 cm on 2026-11-21), and the report states this limit. | Must | I |
| SF-7 | The robot never leaves the area of the drawing (the paper sheet, or the room in simulation). A planned or commanded point outside it is refused. | Must | T |

### 3.8 Agent and operator interaction (AG)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| AG-1 | One ROSA agent on a local Ollama model (default `qwen3:8b`, temperature 0) handles the whole job: it reads the plan, plans, asks permission, starts lines and handles objects. It uses the live localization pose throughout. | Must | S, R |
| AG-2 | The operator types plain-language requests in the agent terminal ("mark all the lines", "mark L3 next", "what is left?"). The terminal shows each Thought, tool call and result in readable form. | Must | S, R |
| AG-3 | Permission is asked once per line, after the whole plan has been shown. The permission prompt and the operator's answer are handled in code, not by the language model, and every answer is recorded in the job log. A line never starts without a recorded yes. | Must | T, S |
| AG-4 | The agent's tools are listed in one table (name, what it does, inputs, outputs, safety checks), in the README and the report. | Must | I |
| AG-5 | The job log (`job_log.jsonl`) keeps every line's state (Planned, Approved, Running, Aborted, Done, Skipped), every object event and the operator's decision, the measured line accuracy, and the plan's checksum. A restart resumes from it. | Must | T |
| AG-6 | Every tool refuses unsafe input in code, as the current tools do (distance limits, unknown line ids, unapproved lines, lines outside the drawing). | Must | T |
| AG-7 | The web page shows the job state live (plan, current line, robot pose, last object event). Approvals stay in the terminal unless decision D4 says otherwise. | Should | S |

### 3.9 Switching from simulation to the real robot (RW)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| RW-1 | The real-world test has its own DXF, drawn at paper scale, with the paper's outline, every taped box on `EQUIPMENT`, the lines to draw and the dock pose. It goes through the same upload and conversion as any plan. | Must | I |
| RW-2 | The boxes are tall enough for the lidar (at least 15 cm; the test uses 102 x 133 x 175 mm boxes, changed 2026-11-21) and placed so the lidar sees at least three box faces that are not all parallel from every point of every line, so the position is fixed in both directions. | Must | I, R |
| RW-3 | One launch argument (`mode:=sim` or `mode:=real`) selects the robot. Nothing else changes: same agent, tools, planner, localizer and topic names. | Must | I |
| RW-4 | Real mode is unlocked only after the simulation acceptance tests (section 7.1) have passed on the same plan, and the pass record is in the run folder. | Should | I |
| RW-5 | Before the first motion in real mode, a start-up check confirms: exactly one Pico session, scans at 10 Hz, IMU and wheel ticks at 50 Hz, battery above 11.5 V, pen homed, camera answering, localization matched. A failed check is reported and blocks motion. | Must | T, R |
| RW-6 | The pen's press depth (`PEN_PRESS_STEPS`) is set from a paper test, and the no-power holding test is done, before the accuracy runs. Both are open items from the pen-stage work. | Must | R |

---

## 4. Acceptance criteria for the real-world test (AC)

These turn "tight straightness and position accuracy" into numbers. The
numbers are proposals (decision D1); the report's own budget is 1 cm.

**Ground truth.** The paper carries printed or drawn reference marks at known
drawing coordinates (at least four, near the corners). After a run, each drawn
line is measured against the marks with a steel rule, or the sheet is
photographed square-on with a scale and the line is extracted by a script.
The method's own error is measured once by measuring the same line five times.

| ID | Criterion | Proposed pass | Target | Ver. |
|---|---|---|---|---|
| AC-1 | **Straightness**: largest perpendicular distance of the drawn line from its own best-fit straight line, per line of at least 0.5 m | ≤ 3 mm | ≤ 1.5 mm | R |
| AC-2 | **Position**: distance of each drawn end point from the drawing's end point, in the drawing frame | ≤ 20 mm | ≤ 10 mm | R |
| AC-3 | **Heading**: angle between the drawn line and the drawing's line | ≤ 1.0° | ≤ 0.5° | R |
| AC-4 | **Unexpected objects**: in every trial with an object placed in a planned path, the robot stops without contact, keeps at least SF-4's margin, asks the operator and follows the answer | 100 % of trials | | R |
| AC-5 | **Localization in real time**: the estimate is updated for every line without a gap over 1 s, and its end-point estimate is within 2 cm of the tape | every line | | R |
| AC-6 | **Approval**: no line starts without a recorded operator yes | 100 % | | I (job log) |

The simulation runs the same criteria against Gazebo ground truth first
(section 7.1), with the pen trace as the drawn line.

A realistic note for the report: the main study measured return errors of
6.7 cm and estimate errors of about 4 cm at the median. Reaching AC-2 needs
the closed-loop stop (NV-3) and the map-based localization (LC-1) to work as
specified. If AC-2 is not met, the report says so with the measured numbers.

---

## 5. Non-functional requirements (NF)

| ID | Requirement | Pri. | Ver. |
|---|---|---|---|
| NF-1 | Runs on the existing host (Windows 11, Docker Desktop, ROS 2 Humble container, Ollama on the host). No cloud services; the language model is local. | Must | I |
| NF-2 | Everything starts from documented commands; the simulation from a fresh clone in under 30 minutes of setup. | Must | I |
| NF-3 | No secrets in git (`wifi_config.h` stays ignored; example files only). | Must | I |
| NF-4 | Code that is written by Claude is labelled as such in each file's header, as in the existing files. | Must | I |
| NF-5 | Every run writes a run folder: plan checksum, configuration, ROS bag of the key topics, job log, scores. The analysis scripts read only those folders. | Must | I |
| NF-6 | Python 3.10 inside the container; unit tests run with `pytest` in under 2 minutes without Gazebo. | Should | T |

---

## 6. Interface contract

The agent team builds in parallel against this contract. A change to it needs
the integration lead's approval and an update here.

### 6.1 ROS 2 topics and services

| Name | Type | Producer | Notes |
|---|---|---|---|
| `/pico/cmd_vel` | `geometry_msgs/Twist` | motion layer | existing; best effort |
| `/pico/wheel_ticks` | `std_msgs/Int32MultiArray` | Pico or sim | existing |
| `/pico/imu/data` | `sensor_msgs/Imu` | Pico or sim | existing |
| `/pico/drive/status` | `std_msgs/Int32MultiArray` | Pico or sim | existing: `[drive, battery_mV, pen_state, pen_position]` |
| `/pico/pen/cmd` | `std_msgs/Int32` | motion layer | existing: 0 up, 1 down, 2 home; reliable |
| `/scan` | `sensor_msgs/LaserScan` | lidar node or sim | existing, 10 Hz, `laser` frame |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF (`odom`) | existing |
| `/odometry/global` | `nav_msgs/Odometry` | localizer (`map` = drawing frame) | existing name, new source |
| `/camera/down/image` | `sensor_msgs/Image` | camera node or sim | new |
| `/line_check` | `std_msgs/String` (JSON) | line detector | new: `{"present": bool, "offset_mm": float, "angle_deg": float, "stamp": float}` |
| `/objects/unexpected` | `std_msgs/String` (JSON) | object detector | new: list of `{"id", "x", "y", "size_m", "moving", "distance_m"}` in the drawing frame |
| `/job/plan` | `visualization_msgs/MarkerArray` | planner | new: lines, transits, pen events for RViz |
| `/job/state` | `std_msgs/String` (JSON) | agent | new: job state for the web page |
| `/sim/insert_object`, `/sim/remove_object` | service (`std_srvs` or a small custom type) | sim only | new |

**Additions approved 2026-11-21 (from W1 and W4):**

| Name | Type | Producer | Notes |
|---|---|---|---|
| `/safety/stop` | `std_msgs/Bool`, latched, sent at 5 Hz | object detector | the executor stops while it is true, and also if it falls silent for over 1 s; `false` is not a "go" |
| `/safety/status` | `std_msgs/String` (JSON) | object detector | reason, `person_clear_in_s`, `checking` (route, turn, straight ahead), `path_stamp` (stamp of the last `/job/path` checked over 3 scans; empty while blind) |
| `/line_check/missing` | `std_msgs/Bool`, latched | line detector | ink missing for over 5 cm while the pen is down; the executor stops |
| `/line_check/detail`, `/line_check/summary` | `std_msgs/String` (JSON) | line detector | per-frame detail; per-line summary for the job log |
| `/job/path` | `nav_msgs/Path` (map frame) | executor | base_link path of the current motion; the object detector's corridor |
| `/sim/insert_object`, `/sim/remove_object` | `InsertObject.srv` / `RemoveObject.srv` (`project/floorplan/interfaces/`) | sim | fields `id, kind (box\|person), x, y, yaw (rad), size_x, size_y, size_z, walk_to_x, walk_to_y` (walk_to: person only; 0, 0 = stand); reply `success, message` |

In `/line_check`, `offset_mm` and `angle_deg` are `null` when `present` is
false. Object `x, y` is the centroid of the visible face. Drawings may also
have a `BOUNDARY` layer (the allowed area, `bounds` in mission.json, SF-7), a
`REFERENCE_MARKS` layer (written to `reference_marks.json` beside
mission.json), and an `OBJHEIGHT` XDATA value per obstacle. The active plan is
recorded in `maps/active_plan.json`.

Frames: `map` (the drawing frame), `odom`, `base_link` (axle center), `laser`,
`imu_link`, `camera_down`, `pen_tip`. All static offsets come from one xacro
file generated from the CAD table (SM-2).

### 6.2 Web service

FastAPI in the ROS 2 container on `http://localhost:8080`. Endpoints:
`POST /plans` (upload), `GET /plans/<name>` (preview, warnings, files),
`POST /plans/<name>/activate`, `POST /sim/objects` and `DELETE /sim/objects/<id>`,
`GET /job` (live state). The page is plain HTML with no build step.

### 6.3 `mission.json`

```json
{
  "plan": "paper_test_v1", "sha256": "...", "units": "m",
  "bounds": [[xmin, ymin], [xmax, ymax]],
  "dock": {"x": 0.0, "y": 0.0, "heading_deg": 0.0},
  "lines": [{"id": "L1", "points": [[x, y], [x, y]], "length_m": 1.0}],
  "obstacles": [{"id": "BOX1", "layer": "EQUIPMENT", "polygon": [[x, y], ...], "height_m": 0.3}],
  "landmarks": [{"id": "C1", "polygon": [[x, y], ...]}],
  "warnings": []
}
```

---

## 7. Verification plan

### 7.1 Simulation acceptance (gate for real mode)

Each scenario runs headless from a script and writes a pass/fail record.

| Scenario | Checks |
|---|---|
| S1 Upload and convert the test plan and the factory plan | FP-1–FP-7 |
| S2 Plan and draw all lines, no objects | PL-1–PL-3, NV-2–NV-4, LC-6, AC-1–AC-3 against ground truth, AG-3 |
| S3 Box inserted between jobs on a planned line | SM-7, PL-6, SF-1, SF-2 |
| S4 Person walks across the path during a line | SF-3, SF-4, pen lifted |
| S5 Lidar update dropped for 2 s, and a false update 50 cm off | LC-3, LC-4 |
| S6 Restart in the middle of a job | AG-5, PL-5 |
| S7 Unsafe requests (unknown line, unapproved line, point outside the drawing, low battery) | AG-6, SF-5, SF-7 |

Pass rule: S2 meets AC-1–AC-3 on at least 9 of 10 runs; every other scenario
passes on 3 of 3 runs.

### 7.2 Real-world test

1. Pen press and holding tests (RW-6); camera calibration (VS-2).
2. Start-up check (RW-5).
3. Accuracy runs: the test plan's lines, at least 10 lines in total, measured
   per section 4.
4. Object trials: at least 5 trials, with an object placed at a random point
   on a planned path (the point drawn from a seeded random list), plus at
   least 2 with a person stepping in.
5. Every run, including failed ones, goes into the run folders; scrapped runs
   are kept with their reasons, as in the main study.

### 7.3 Evaluation for the report (EV)

| ID | Requirement | Pri. |
|---|---|---|
| EV-1 | Straightness, position and heading errors are reported per line with mean, median, worst and a 95 % bootstrap interval. | Must |
| EV-2 | One planned comparison with a test and an effect size. Proposed: line position error with the map-based localizer versus wheel and IMU only, or simulation versus real, chosen before the runs (decision D5). | Must |
| EV-3 | At least one failed run is analysed (cause, change made). | Must |
| EV-4 | Agent behaviour is scored: approvals asked per line, correct responses to objects, refusals of unsafe requests. | Should |

---

## 8. Deliverables and schedule (DL)

| ID | Deliverable | Due |
|---|---|---|
| DL-1 | Final report (IEEE template): adds the line-drawing system, the straightness results and the object trials to the graded first draft | Tue Dec 1 |
| DL-2 | Demo video, 3–5 min: command, ReAct trace, plan, permission, real robot drawing, an unexpected object and the robot's question, one failure explained; simulation clips added | Tue Dec 1 |
| DL-3 | Repository: all code, README with sim and real instructions, tools table, raw data, analysis scripts, no secrets | Tue Dec 1 |
| DL-4 | Slides: at most 8 plus the title | Tue Dec 1 |

Order of work (dates are end-of-day targets):

| By | Milestone |
|---|---|
| Sat Nov 21 | Requirements approved; pen-stage work committed on a branch; interface contract frozen |
| Mon Nov 23 | Upload and conversion working (S1); robot model with CAD offsets; simulated pen and trace; sim publishes the section 6.1 topics |
| Wed Nov 25 | Planner, line follower and localizer drawing lines in simulation (S2); object detection and the operator question (S3, S4) |
| Thu Nov 26 | Simulation acceptance passed (S1–S7); real-world DXF drawn; boxes and paper set up; camera mounted and calibrated |
| Sat Nov 28 | Real-world accuracy runs and object trials done; data committed |
| Sun Nov 29 | Analysis, demo recording |
| Mon Nov 30 | Report, slides, README from a fresh clone |

If the schedule slips, drop in this order: VS-6, AG-7, PL-5 (use drawing
order), FP-8, VS-5, VS-4. Never drop the Musts of SF, AG-3, NV-2, NV-3, LC-1,
LC-3 or AC measurement.

---

## 9. Open decisions

Each has a proposed default that the team will use unless the operator decides
otherwise.

| # | Question | Proposed default |
|---|---|---|
| D1 | Pass thresholds for straightness, position and heading (section 4) | ≤ 3 mm, ≤ 20 mm, ≤ 1.0° to pass; 1.5 mm, 10 mm, 0.5° as targets |
| D2 | Upload format: DXF only, or DWG too (needs the free ODA File Converter in the container) | DXF only; AutoCAD's "Save As DXF" is one step |
| D3 | Paper sheet size and the number of lines on it | 2.0 × 0.88 m (2026-11-23: fits a 36 in = 914 mm paper roll; was about 2.0 × 1.5 m), 4 lines of 0.30–1.2 m (0.35 until 2026-11-29: L4, the line along y, was shortened to 0.31 m so that its run-up start keeps the axle 10 cm inside the sheet), at least one not parallel to the others, 4 boxes |
| D4 | Where the operator approves lines: the agent terminal only, or also buttons on the web page | terminal only (the demo rubric wants the terminal visible); the page shows state |
| D5 | The planned comparison for the report (EV-2) | position error with the map-based localizer versus wheel and IMU only, 5 lines each, randomized order |
| D6 | Localizer: `nav2_amcl` on the occupancy grid from the drawing, or a self-built scan-to-drawing matcher (point-to-line ICP against the DXF segments) | self-built matcher, with AMCL as the fallback if it is not converging by Nov 24; it fits the project's "self-built localization" aim |
| D7 | Camera use: check only (VS-3–VS-5), or also steering (VS-6) | check only, unless S2 shows straightness above 3 mm |

---

## 10. Agent team

The integration lead (the main Claude session) owns this document, the
interface contract, merges and the acceptance runs. Each workstream agent works
in its own git worktree and branch of `rosa-ws`, branched from one base commit
that includes the pen-stage work, and delivers code with unit tests and a short
note of what it verified.

| Workstream | Owns | Requirements |
|---|---|---|
| W1 Floor plan and web service | DXF reader and validator, map/world/mission generator, FastAPI page | FP, AG-7, section 6.2–6.3 |
| W2 Simulation | Robot xacro from the CAD table, generated worlds, simulated pen stage and trace, object and actor insertion, ground-truth logging | SM, section 6.1 (sim side) |
| W3 Localization and navigation | Scan-to-drawing localizer with gating, planner, line follower with closed-loop stop | LC, PL, NV |
| W4 Perception and safety | Unexpected-object detector, downward camera node, line detector, camera calibration tool | SF-1–SF-4, VS |
| W5 Agent | One ROSA agent, tools, per-line approval in code, object questions, job log | AG, SF-5, SF-7 |
| W6 Test and evaluation | Scenario runner S1–S7, scoring against ground truth, real-world protocol, analysis scripts | section 7, EV |

W1, W2 and W4's camera node can start at once. W3 and W5 start against stubs
of the contract topics. W6 starts with the scoring scripts and the scenario
runner, then runs the gates as the pieces land.

---

## 11. Sources

- First-draft report, "An Indoor Line-Marking Robot with GNSS-Free
  Localization and a Language-Agent Operator" (Nov 8, 2026), sections III–VI.
- Canvas descriptions of the Final Project Code, Demo Recording, Report and
  Slides assignments, and the Class Project Description.
- This repository: `project/agent/`, `project/localization/`,
  `project/firmware/pico_fusion_lidar/` (with the pen stage),
  `maps/factory_floor/draw_factory_floor.py`, `docker-compose.yml`.
- Module 6 Gazebo setup (Fortress, noVNC desktop) and the Module 8 ESP32-CAM
  photo server, both kept outside git.
- CAD model of the car (Onshape):
  https://cad.onshape.com/documents/3ca46e645e00e9fb20be2a57/w/2fd772920d37c5322cda3d0d/e/7483ab7ec7e1f56dd106bee1

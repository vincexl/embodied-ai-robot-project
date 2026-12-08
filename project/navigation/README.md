# Navigation: drawing localizer, job planner, line follower

Claude-written (2026-11-20). Workstream W3. Requirements LC-1..LC-6, PL-1..PL-7,
NV-1..NV-5, SF-7 (`project/docs/REQUIREMENTS.md`). Measured results: `VERIFICATION.md`.

```
geometry.py   poses, segments, polygons
robot.py      robot geometry: project/sim/robot/cad_offsets.yaml (W2), else brief placeholders
mission.py    mission.json via floorplan.mission.load_mission (W1); map segments for the matcher
icp.py        point-to-line ICP of a scan against the drawing's segments, with outlier rejection
localizer.py  global filter: ICP (or AMCL) pose fused with the odom EKF, gate, health, start-up
planner.py    job plan for the pen tip: order, transits, approach, pen events, refusals
follower.py   look-ahead line-following law and the closed-loop stop
executor.py   runs one line on a RobotIO (aborts, pen timing, results)
ros_io.py     RobotIO on ROS topics; /job/plan markers
api.py        Navigator: the Python API for the agent's tools
sim2d.py      2D kinematic simulator for the tests (scans ray-cast from the mission)
nodes/        localizer_node.py, planner_node.py, executor_node.py
tests/        pytest (no ROS needed) + stub_ros_smoke.py (ROS), fixtures/
```

Start everything (odometry node, odom EKF, localizer, planner; same in both modes, RW-3):

```
ros2 launch /workspace/project/localization/launch/system.launch.py mode:=sim
ros2 launch /workspace/project/localization/launch/system.launch.py mode:=real
    matcher:=amcl     fallback localizer (D6), needs DEPENDENCIES.md
    executor:=true    also start the executor node (the agent normally runs it in-process)
    mission:=...      default: maps/active_plan.json, else maps/paper_test/mission.json
```

Tests: `cd /workspace/project/navigation && python3 -m pytest -p no:anyio -q tests`
(about 1 minute; `-p no:anyio` because the image's anyio pytest plugin is broken).

## Localization (LC-1..LC-5)

Two layers. The **odom layer** is the existing robot_localization EKF
(`project/localization/config/ekf_odom.yaml`, unchanged): wheels + IMU,
`/odometry/filtered`, TF `odom -> base_link`. The **global layer** is
`localizer.py`: a 3-state Kalman filter on the robot's pose in the drawing
frame. Its prediction is the odom layer's motion since the last step; its
measurement is the ICP fix of each scan. It publishes `map -> odom` and
`/odometry/global` (with covariance).

**Why our own small filter, not robot_localization with the ICP pose as `pose0`.**
(1) The gate has to be metric (15 cm / 10 deg, LC-3). robot_localization only
offers a Mahalanobis threshold, which depends on the covariances it is fed;
the 72 cm slam_toolbox fix of run 49 passed exactly that kind of filter.
(2) Wheels and IMU are already fused once; a second EKF that fuses them again
counts them twice. (3) Each fix is applied at its scan's own time (odom
buffer), and every rejection is logged with its reason. That is about 100 lines
here; in robot_localization it is not configurable.

**Matcher (D6).** Each scan becomes points in `base_link` (C1 12 cm filter,
de-skewed with the odom twist), and point-to-line ICP aligns them to the
outlines of the mission's obstacles and landmarks (the paper edge is not a
wall). Unexpected objects and unmapped walls do not pull the fit: a point is
used only if it is within a shrinking distance of a mapped face (15 cm -> 3 cm,
widened to 3 robust sigmas for a noisy lidar) and then gets a Huber weight.
The fix's covariance comes from the normal equations, so a scan that sees only
parallel faces is refused as "degenerate" instead of trusted.

**Start (LC-2).** The node waits for 10 scans with the robot standing still,
runs ICP from a 3x3x3 grid of starts around the mission's dock pose, and
refuses (health `refused` with the reason, and no `/odometry/global`, so
nothing can drive) if: a scan does not match confidently, two different poses
fit equally well, the per-scan fixes disagree (std > 1 cm / 0.5 deg), the
result is more than 15 cm / 10 deg from the dock, or the sigma is above 1 cm.
`/localization/initialize` (std_srvs/Trigger) repeats it.

**Gate (LC-3).** A fix more than 15 cm or 10 deg from the prediction is
rejected and logged (`/localization/events`, node log, `health.last_rejection`).
After 20 rejections in a row the state becomes `lost`.

**Health (LC-4, LC-5).** `/localization/health`, String JSON at 5 Hz:
`{"state": "initializing|refused|ok|stale|lost", "last_update_age_s", "accepted",
"rejected", "consecutive_rejects", "sigma_xy_m", "sigma_yaw_deg", "quality" (0..1),
"pose", "last_rejection", "refusal", "matcher"}`. `stale` = no accepted fix for 1 s.

**Corrections off (D5).** `system.launch.py corrections:=off` (node parameter
`corrections:=false`) is the "wheel + IMU only" condition of the planned comparison.
The start-up match (LC-2) runs as usual; after it, no lidar fix (ICP, AMCL or the S5
injection) is fused, so `map -> odom` stays frozen and `/odometry/global` = dock match
composed with `/odometry/filtered`. Topic names do not change, so the executor and the
agent need nothing new. Health keeps `state: ok` while odometry arrives (`stale` after
1 s without it) and says what it is: `"corrections": "off"`, `last_update_age_s` = age
of the last odometry sample, `last_lidar_fix_age_s` = age of the dock match,
`sigma_xy_m` = the dock match's sigma (the frame's uncertainty, which the LC-5 gate
reads) and `sigma_xy_dead_reckoning_m` = the filter's predicted growth from driving.
Tests: `test_corrections_off_*` in `tests/test_localization.py`.

**AMCL fallback.** `matcher:=amcl` starts map_server + nav2_amcl on the
generated `map.pgm`, with AMCL's own TF off. The localizer then fuses
`/amcl_pose` through the same gate and publishes the same outputs, so nothing
else changes. Not run yet (nav2_amcl is not in the image).

## Planner (PL-1, PL-3..PL-7, SF-7)

`Planner(mission, robot, extra=[...]).plan(start, done, partial, only)` returns
the plan below. Per stroke (a polyline gives one stroke per straight segment,
because turns need the pen up):

1. **transit** (pen up): visibility graph over points just outside each obstacle
   corner. Legs keep the robot's circumscribed circle plus 5 cm from every
   obstacle (PL-4), stay inside `bounds` (SF-7), and pay a penalty of 1 m for
   each drawn line they cross (smear avoidance, Should).
2. **turns** in place (pen up). The footprint, swept every 5 deg, must stay
   1 cm clear of obstacles. If the direct arrival leaves no room to turn, a
   lead-in waypoint makes the robot arrive along a heading that does.
3. **approach** on the line's own axis until the pen tip is at the start point
   (PL-3): 15 cm of pen travel, or less (down to 6 cm) where a box leaves no
   room. The robot stops there.
4. **pen_down** at the start point; **draw**; **pen_up** at the end point,
   robot stopped. Optional **exit** back-off along the axis if there is no room
   to turn after the line.

Order (PL-5): greedy nearest approach start, either direction. `done` lines are
left out. `partial` (`{id: [[from_m, to_m], ...]}`, the drawn intervals the
executor reports) is resumed from where it stopped. Lines that cannot be
reached or drawn are listed in `unplannable` with the reason (PL-7). Inserted
objects (PL-6): `extra=[{"id","x","y","size_m"}]` (the `/objects/unexpected`
format) or `{"id","polygon"}`. They get 0.20 m from the footprint everywhere,
in transits, turns, approach and drawing (`object_margin_m`, SF-4).

### Plan JSON (`format: "w3-job-plan/1"`; also on `/job/plan_json`)

```json
{"format": "w3-job-plan/1", "plan": "paper_test", "mission_sha256": "...",
 "start_pose": {"x":, "y":, "heading_deg":},
 "robot": {"pen_tip": [x, y], "footprint": [[x, y], ...], "radius_m":, "source":},
 "params": {...}, "obstacles": [{"id", "mapped"}],
 "order": ["L1", "L2"],
 "jobs": [{"line_id": "L1", "length_m":, "direction": "forward|reverse",
   "strokes": [{"index": 0, "from_m":, "to_m":, "heading_deg":,
     "transit":  {"path": [[x, y], ...], "length_m":, "smear_crossings":},   # base_link
     "turns":    [{"at": [x, y], "from_deg":, "to_deg":}],
     "approach": {"base_start": [x, y], "base_end": [x, y], "length_m":},
     "pen_down": {"pen_at": [x, y], "base_at": [x, y]},
     "draw":     {"pen_start":, "pen_end":, "base_start":, "base_end":, "length_m":},
     "pen_up":   {"pen_at": [x, y], "base_at": [x, y]},
     "exit":     {"back_off_m":, "base_to": [x, y]}}]}],
 "unplannable": [{"line_id":, "reason":}], "done": [...],
 "summary": {"lines", "strokes", "draw_m", "transit_m", "turns", "turn_deg",
             "smear_crossings", "est_time_s"}}
```

`plan_summary_text(plan)` gives the terminal summary (PL-1). `/job/plan`
(MarkerArray, latched): green = lines to draw, grey = transits, yellow =
approaches, red / blue spheres = pen down / up, thick red = unplannable, labels
with the order.

## Line follower and executor (NV-1..NV-5, PL-2)

All motion is `/pico/cmd_vel` from code; the agent only calls functions (NV-1).
`execute_line(line_id)` re-plans that line from the robot's current pose, then
runs transit, turn, approach, pen down (it waits until `/pico/drive/status`
reports DOWN), draw, stop, pen up.

**Law (NV-2).** The pen tip sits off the axle (CAD: 16 cm ahead; the brief's
placeholder was 8 cm behind). The law works for both. It steers a look-ahead
point Q, 8 cm ahead of `base_link`, onto the base line that puts the pen on the
drawn line: `omega = (-k e_Q - v sin psi) / (Ld cos psi)`, `k = v / 0.045 m`,
with `e_Q = e_base + Ld sin psi`. That uses both the lateral and the heading
error. A point behind the axle cannot be steered directly when driving forward
(its zero dynamics diverge), which is why Q is ahead. The errors that are
reported, and used for the abort, are the pen tip's own.

**Stop (NV-3).** Speed ramps up at 0.15 m/s^2. Near the end it is
`v = 1.2/s x remaining` (floor 8 mm/s), and it stops when the pen tip's
remaining distance on the absolute pose is under 1.5 mm. There is no
coast-time constant.

**Speeds (NV-4).** Draw 0.05 m/s, approach 0.05 m/s, transit 0.15 m/s.

**Pen (PL-2).** Pen-down is resent every 0.5 s while drawing and while settling
at the end. Pen-up is sent before every transit and turn, after every line,
and in every abort.

**Abort.** On any of these, the wheels stop and the pen goes up in the same
20 Hz tick, and the reason is reported:
- `/safety/stop` true, silent for over 1 s, or never received (SF-2; `false`
  is not a go);
- an agent `stop()`;
- `/line_check/missing` true while drawing;
- no accepted localization fix for over 1.5 s while moving (LC-4);
- pen tip more than 15 mm off the line (NV-5);
- pen tip more than 10 mm off the line at the start, after the extra approach (`start_offset`).
  Before every pen-down the robot stands still until 3 consecutive accepted lidar fixes agree
  (pen-tip lateral within 3 mm, heading within 1 deg; at most 4 s), so late scans land before
  the check. Over 10 mm off, it backs off 10 cm and approaches once more. Each check is in the
  line result's `start_checks` (2026-11-27, dry run 13: a scan burst swung the heading 6 deg
  at the end of an approach and NV-5 aborted the line at 0.00 m);
- pen fault, robot out of bounds by 5 cm, or a timeout.

**Refusal (LC-5).** A line does not start if any of these hold: localization
is not `ok`, its sigma is above 10 mm (AC-2: 2 sigma within 20 mm), the drive
status is older than 3 s, the battery is under 11.0 V, the pen is not homed, or
a stop is active.

## Python API for the agent (W5)

```python
from navigation.api import Navigator
nav = Navigator()                 # own rclpy node; mission from maps/active_plan.json
plan = nav.plan_job()             # dict above + plan["text"]; publishes /job/plan(_json)
res = nav.execute_line("L1")      # blocks until done / aborted / refused
nav.stop("operator")              # any thread; latched until nav.clear_stop()
nav.add_obstacles([{"id": "X1", "x": 1.0, "y": 0.6, "size_m": 0.2}]); nav.plan_job()
nav.status()                      # pose, localization health, stop reason, done, partial
nav.restore(done=[...], partial={...})   # after a restart, from the job log (AG-5)
```

`execute_line` result: `{"line_id", "status": "done|aborted|refused", "reason",
"abort_code": ""|"safety_stop"|"localization_silent"|"lateral_error"|"line_missing"|
"pen_fault"|"pen_timeout"|"bounds"|"timeout"|"drive"|"internal", "length_m", "drawn_m",
"drawn_intervals": [[from_m, to_m]], "progress_m", "max_lateral_error_mm",
"rms_lateral_error_mm", "end_error_mm": {"along", "lateral"}, "pen_down_sends",
"max_pen_down_gap_s", "max_localization_silence_s", "duration_s", "strokes": [...]}`.
These errors come from the estimate, not from ground truth.

The executor node offers the same over topics: `/nav/execute_line` (String
line id) -> `/nav/result` (String JSON), `/nav/stop`, `/nav/clear_stop`. Use the
node or the in-process API, not both.

## Topics

| Topic | Type | Dir | Notes |
|---|---|---|---|
| `/scan`, `/odometry/filtered` | LaserScan, Odometry | in | localizer |
| `/odometry/global` | Odometry (map) | out | localizer; covariance from the filter |
| `/localization/health` | String JSON, 5 Hz | out | see above (W5: show/refuse on it) |
| `/localization/events` | String JSON | out | start-up result; every lidar update (`"event": "update"` or `"rejected"`, with t, x, y, yaw_deg, dx, dy, dyaw_deg, residual_m, innovation, reason) |
| `<run_dir>/estimate/updates.csv` | CSV | out | same updates, launch arg `run_dir:=` (W6 run folders) |
| `/localization/inject_false_update` | std_srvs/Trigger | srv | S5 hook, sim mode only: one fix offset by params `inject_dx`, `inject_dy`, `inject_dyaw_deg` (default 0.5 m), through the normal gate |
| `/localization/initialize` | std_srvs/Trigger | srv | redo LC-2 |
| `/job/plan`, `/job/plan_json`, `/job/plan_text` | MarkerArray, String | out | latched |
| `/job/plan_request` | String JSON | in | planner node: `{"done", "partial", "extra_obstacles"}` |
| `/job/path` | nav_msgs/Path (map) | out | base_link path of the current move (W4 corridor); one point while turning; empty when idle. Published before a move and kept after a stop, so the detector judges the route and not where the car points; the move waits for its stamp in `/safety/status` `path_stamp` |
| `/safety/stop` | Bool, latched, 5 Hz | in | from W4 |
| `/line_check/missing` | Bool, latched | in | from W4 |
| `/pico/cmd_vel`, `/pico/pen/cmd` | Twist, Int32 | out | executor only |
| `/pico/drive/status` | Int32MultiArray | in | pen state, battery |

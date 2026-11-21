# W3 verification: localization, planning, navigation

Claude-written (2026-11-20). All numbers below are measured. "2D sim" means
`sim2d.py`: a kinematic simulator with 60 ms command latency, acceleration
limits, wheel-scale errors (+0.4 % / -0.3 %), IMU heading drift, 720-bin scans
ray-cast from the true pose with 10 mm range noise and the 12 cm cut-off,
motion skew over the 0.1 s sweep, boxes placed up to 3 mm / 0.3 deg off their
drawn positions (taping error), and unmapped room walls. It is **not Gazebo**,
and it is not the real robot.

Test setup. Mission: W1's `maps/paper_test/mission.json` (snapshot in
`tests/fixtures/paper_test_mission.json`). Geometry: W2's `cad_offsets.yaml`
(snapshot `tests/fixtures/cad_offsets_w2.yaml`: pen tip 0.1635 m ahead of the
axle, footprint with the pen stage).

**Clean-checkout run.** Fresh `git clone --branch feat/w3-nav` (commit
4694f60), in `rosa-ws-ros2:latest`:
`cd project/navigation && python3 -m pytest -p no:anyio -q -s tests` ->
**33 passed in 55.75 s**.

**ROS smoke run.** `tests/stub_ros_smoke.py` against `system.launch.py
mode:=real executor:=true` (ROS_DOMAIN_ID 13, bridge network, stub sensors
only, no robot) -> **SMOKE PASS**.

| Req | How verified | Result | Evidence |
|---|---|---|---|
| LC-1 | `test_icp_converges_from_offsets` (20 random poses, starting 8 cm / 5 deg off); `test_icp_ignores_unexpected_object_and_room_walls`; full job in the 2D sim; ROS smoke | pass (2D sim, ROS stub); Gazebo and real **not yet run** | ICP median < 5 mm, max < 10 mm, yaw < 0.5 deg. A 20 cm box 4 cm from the robot moves the fix < 4 mm. Smoke: `/odometry/global` 1.8 mm from the stub's true pose |
| LC-2 | `test_lc2_start_pose_refined_from_scans`, `..._refuses_when_robot_is_not_on_the_dock`, `..._refuses_without_landmarks`; ROS smoke | pass (2D sim, ROS stub) | Start 4 cm / 4 deg off the dock: refined to < 6 mm / 0.5 deg. 35 cm off: refused with the reason. No landmarks: "no confident match to the drawing". Smoke: "Start pose matched to the drawing: (0.240, 0.610, 1.5 deg), sigma 3.1 mm" |
| LC-3 | `test_lc3_gate_rejects_and_logs_a_50cm_fix` (unit); `test_s5_false_update_50cm_is_gated_line_completes` (in the loop) | pass | Unit: a confident 50 cm fix is rejected as "gated", logged with innovation 0.500 m, and the state is unchanged; 12 deg is rejected; 1 cm is accepted. In the loop: 5 of 5 shifted scans were rejected. Note: they were rejected as "no fix" (ICP found no faces near the 50 cm pose), not by the gate; the gate path is shown by the unit test. The line finished with max lateral 0.67 mm |
| LC-4 | `test_s5_lidar_dropped_2s_stops_the_line`; `test_lc4_health_goes_stale_after_one_second`; health over ROS (smoke) | pass (2D sim) | Scans dropped 2 s while drawing: aborted (`localization_silent`) with the pen up **1.00 s** after the last fix. Over the full job, the longest gap while moving was 0.10 s. Smoke: `last_update_age_s` 0.007 |
| LC-5 | `test_lc5_health_reports_covariance_and_quality`; covariance on `/odometry/global` (smoke) | pass | Health sigma_xy 0.7-1.8 mm, quality 0.59. With sigma forced to 50 mm, `execute_line` refuses ("position uncertainty 50 mm is above the 10 mm budget (LC-5)") |
| LC-6 | `test_lc6_accuracy_along_the_lines` (full paper_test job, 548 scans with the pen down) | pass in the 2D sim; **Gazebo ground truth not yet run** (that is what the requirement asks for) | base_link error: median **2.39 mm**, p95 **2.85 mm**, max 3.07 mm. Pen tip: median 2.37 mm, p95 2.84 mm. All moving: p95 3.14 mm |
| LC-6 stress | manual runs of the same job | info | 20 mm range noise and 5 mm box error: all lines done, p95 6.2 mm. 30 mm noise (the C1's worst-case spec): **LC-2 refuses** (fit residual 1.6 cm > 1.5 cm limit). See Known problems |
| PL-1 | `test_pl1_plan_has_every_part_and_a_summary`; `/job/plan_json` in the smoke test | pass (T); RViz view **not yet run** | Every stroke has transit, turns, approach, pen_down, draw, pen_up, exit. The text summary shows totals and the time estimate (paper_test: draw 2.47 m, transit 1.63 m, 2.1 min) |
| PL-2 | `test_pl2_pen_down_resent_and_pen_up_for_turns`, `test_pen_down_only_after_stage_reports_down` | pass (2D sim with the firmware's 0.6 s move and 2 s watchdog) | Longest pen-down gap 0.55 s. Every turn in place and every transit command had the pen up. One ink trace per stroke, so the watchdog never lifted the pen. Drawing starts at least 0.6 s after pen-down |
| PL-3 | `test_pl3_plan_is_for_the_pen_tip_on_the_line_axis`; ground-truth start errors | pass | Pen tip within 1 mm of the drawn start and end points in the plan. The approach is on the line axis (lateral < 1 mm), with 6-15 cm of travel. True start errors 2.2-3.1 mm |
| PL-4 | `test_pl4_transits_keep_footprint_plus_5cm`, `test_pl4_smear_penalty_prefers_not_crossing` | pass (Must); smear avoidance partial (Should) | Interior transit legs are at least radius + 5 cm from obstacles; legs at the start or goal are never closer than their end points; all inside bounds. Crossings are penalized and counted (paper_test: 2 unavoidable) |
| PL-5 | `test_pl5_greedy_order_done_and_resume`; `test_safety_stop_aborts_and_line_resumes` | pass | Done lines are excluded. A line drawn to 0.40 m resumes at 0.397 m (3 mm overlap). Safety-stop resume: 0.187 + 0.666 m of 0.85 m |
| PL-6 | `test_pl6_replans_around_an_inserted_obstacle` | pass (planner); agent flow (S3) **not yet run** | Re-planning with an object on a transit leg routes around it |
| PL-7 | `test_pl7_unplannable_lines_have_reasons` | pass | A line through BOX1: "the line crosses BOX1". paper_test L4: "no room to turn onto the line at (1.55, 0.28) from any reachable direction" |
| SF-7 | `test_sf7_lines_outside_bounds_are_refused`; bounds asserted on every transit leg; executor aborts more than 5 cm outside | pass (planner) | "the line leaves the mission bounds (SF-7)" |
| NV-1 | inspection: only `executor.py` / `ros_io.py` publish `/pico/cmd_vel` and `/pico/pen/cmd`; the API takes line ids only | pass (I) | |
| NV-2 | `test_nv2_nv3_straightness_and_end_points` (ground-truth pen trace) | pass in the 2D sim; Gazebo and real **not yet run** | Straightness L1 0.98 / L2 0.43 / L3 0.32 mm (AC-1 <= 3 mm). Heading 0.02-0.09 deg (AC-3 <= 1 deg) |
| NV-3 | same | pass in the 2D sim | End point errors (truth) 1.75-2.65 mm and start errors 2.16-3.12 mm (AC-2 <= 20 mm). Along-track stop error (estimate) -0.6 to -0.8 mm. No coast constant |
| NV-4 | `test_nv4_speeds` | pass | Commands never exceed 0.05 m/s with the pen down or 0.15 m/s overall |
| NV-5 | `test_nv5_lateral_error_aborts_with_pen_up` | pass, with a caveat | An 8 cm shove gives `lateral_error`, pen up. The abort uses the filtered estimate, which takes in a sudden jump over a few scans while the controller already steers back: a 3 cm shove peaked at 7.4 mm and a 6 cm shove at 14.5 mm, so neither aborted |
| SF-2 (executor side) | `test_safety_stop_aborts_and_line_resumes`; smoke (no `/safety/stop` -> refused) | pass | Pen up within 0.05 s (one tick) of the stop. Refuses while the stop is active, and when `/safety/stop` was never received |
| VS-4 (executor side) | `test_line_check_missing_stops_drawing` | pass | `/line_check/missing` gives `line_missing`, pen up |
| `/job/path` | `test_job_path_published` | pass (2D sim) | |
| RW-3 | `system.launch.py`: `mode:=real` smoke passed | real: pass (stub); `mode:=sim` **not yet run** (W2's sim is not merged) | |
| D6 fallback | `matcher:=amcl` | **not yet run** (nav2_amcl is not in the image; DEPENDENCIES.md) | |

## Known problems

1. **paper_test L4 cannot be planned with the CAD geometry.** The pen stage
   sticks out 18 cm ahead of the axle. The robot would have to turn 9 cm from
   BOX3 to approach L4 from below, and from above it would hit BOX2. W1's
   validator checks only the half-width. Moving L4's start to y >= 0.60, or
   moving BOX3, would fix it. With the brief's placeholder geometry (pen
   behind) all 4 lines plan.
2. LC-6 is measured only in the 2D sim. Gazebo and the real C1 will be worse.
   If the real C1 noise is near its 30 mm spec, LC-2 refuses to start; raise
   `IcpParams.max_rms_m` to 0.025 only after looking at real scans.
3. NV-5 sees the filtered estimate (see the NV-5 row).

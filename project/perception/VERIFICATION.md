# W4 verification: perception and safety

Claude-written (2026-11-20). Test command (in `rosa-ws-ros2:latest`, worktree at `/workspace`):

```
source /opt/ros/humble/setup.bash; PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest project/perception/tests -v -s
=> 37 passed in 7.67 s   (run 2026-11-21, after merging final-integration 99bb6ff)
```

The ROS smoke test runs all three nodes through `perception.launch.py
mode:=real`. A stub (`tests/fixtures/stub_ros_smoke.py`) plays the robot: it
serves a fake MJPEG camera on 127.0.0.1 and publishes `/scan`,
`/odometry/global` and `/pico/drive/status`. Over 10 s it gave:
`objects_msgs 99, objects_nonempty 97, image 190 (320x240 mono8), line_check 95, line_present 95`,
`/safety/stop` went false then true ("unexpected object in path"), and the
last `/line_check` read `offset_mm 3.031` for ink placed 3.0 mm to the left.

Since 2026-11-21 the tests and configs use W2's real CAD offsets
(`project/sim/robot/cad_offsets.yaml`): lidar +0.0731 m, pen tip +0.1635 m,
camera +0.0396 m and 47.2 mm above the floor, footprint x -0.081 to +0.179 m,
y ±0.077 m. The SF-1 corridor is footprint + 20 cm (requirement change).
The smoke test was rerun with these values: `/line_check` read 2.987 mm for
ink 3.0 mm to the left; the stop went false then true.

All tests use **synthetic** data: ray-cast scans, and camera frames rendered
through a known homography. No result below comes from the real car or from
Gazebo. W2's sim was not ready, so it was not tried.

| Req. | How verified | Result | Evidence |
|---|---|---|---|
| SF-1 | `test_objects.py::test_object_on_path_confirmed_after_three_scans_at_right_position`: a 5 cm round object 0.4 m ahead; `test_corridor_follows_the_planned_path` | pass (synthetic) | Not reported on scans 1 and 2; reported with the stop on at scan 3. Map position error against the visible-face centroid: **1.7 mm** (CAD lidar offset). `distance_m` within 2 cm of the truth. Keys are exactly `id, x, y, size_m, moving, distance_m`. |
| SF-1 (corridor width) | `test_corridor_is_footprint_plus_20cm` | pass (synthetic) | object edge 17 cm beside the footprint, 0.4 m ahead: reported; 23 cm: not reported |
| SF-1 (W3 path) | `test_corridor_from_w3_job_path_message`: the message is built by W3's own `RosRobotIO.publish_path`, read by the node's `path_points`; the node subscribes latched, as W3 publishes | pass | `frame_id` map; empty path gives None; object straight ahead but off a left-turning path is ignored; object on the path after the turn is reported, stop on |
| SF-1 (false alarms) | `test_mapped_boxes_with_localization_error_are_not_flagged`: pose 3 cm / 2 cm / 1° off the truth, 5 mm range noise, robot spinning so it sees all 4 boxes, room wall outside the bounds | pass (synthetic) | 20 scans, 0 objects, no stop |
| SF-1 (box is not a person) | `test_static_box_not_moving_while_robot_drives_toward_it`: robot at 0.15 m/s | pass | `moving` false |
| SF-2 | Detector side: `/safety/stop` true plus `/objects/unexpected`. Stopping the wheels, lifting the pen and asking the operator belong to W3 and W5. | partly (W4 side only) | smoke test: the stop went true, objects were published |
| SF-3 | `test_moving_cluster_is_a_person_and_clear_needs_three_seconds`: walker at 0.5 m/s crossing 0.45 m ahead | pass (synthetic) | `moving` true; the stop stays on, with the person still listed, until 2.9 s after they were last in the path; at 3.05 s it is off and the list is empty |
| SF-4 | `test_object_outside_corridor_ignored_unless_inside_margin` (object 15 cm beside the footprint) and `test_stopping_budget_fits_margins` | pass (synthetic and analysis); not yet run on the car | Margin object reported on the **first** scan, `distance_m` 0.15. Budget: 0.15 m/s gives **93 mm** stopping distance with 3 scans and **63 mm** with 1 scan; braking alone is 22.5 mm (README table). The latency terms are estimates. On the CAD robot the lidar sees from about 1.4 cm ahead of the footprint front. |
| SF-4 timing | `test_processing_time_per_scan` | pass | **1.9 ms** per scan, including the test's ray caster |
| SF-6 | Inspection: the limit is written in README "Limits (SF-6)" | pass (I) | Objects lower than about 13 cm are invisible (beam 12.7 cm above the floor); blind zone under 12 cm; trials use objects at least 15 cm tall (175 mm boxes) |
| VS-1 | Node: `test_mjpeg_splitter_random_chunks` and the ROS smoke test (MJPEG to `/camera/down/image`). Firmware: written, not compiled (PlatformIO's platform install failed on this host), not flashed (team rule). | node pass (stub); firmware not yet run | Smoke test: 190 frames in 10 s from a 20 fps stub, 320x240 mono8. The node's own counter read 12.8 fps, because it started before the stub server. Sim side: W2. |
| VS-2 | `test_calibration.py`: target rendered through a rotated (6°), perspective camera, once mirrored; CLI run end to end (`make_target.py` then `calibrate_camera.py --image`) | pass (synthetic); real calibration not yet run | Fit rms 0.002 mm (mirrored: 0.007 mm); floor error over the whole frame at most **0.089 mm**; camera center error at most 0.026 mm; mm/px 0.2906 against 0.2904 true. **CAD camera** (`test_cad_camera_geometry_target_and_line`: 47.2 mm high, 0.170 mm/px, the 18 mm target from `make_target.py`'s defaults): floor error at most **0.031 mm**, line offset error at most **0.011 mm**. Committed `camera_down.yaml` (real camera) is the CAD placeholder (`calibrated: false`); `camera_down_sim.yaml` is the Gazebo camera's ideal model. |
| VS-3 | `test_line_detect.py`: 25 offsets and angles (offset −15 to +11 mm, angle −10 to +8°), 1.2 mm stroke, noise σ 8, blur 3, 35 % light falloff, with and without perspective | pass (synthetic) | Offset error at most **0.010 mm**, angle error at most **0.041°**. Harsh case (0.6 mm faint stroke, σ 20, blur 5, 50 % falloff): found 25/25, offset at most **0.070 mm**, angle at most 0.21°. Sim-style 6 mm dashed trace on a grey floor: at most 0.016 mm. With the calibration fitted from a target frame (not the true H): at most **0.009 mm**. No line and a 40 mm dark patch both give not present. A crossing old line does not take over from the planned one. |
| VS-4 | `test_line_monitor.py`: 4.5 cm gap gives no alarm; 10 cm gap gives an alarm; short gap then the line again; never seen; no frames at all (dead camera); pen-up travel not counted | pass (synthetic) | alarm only above 5 cm of pen-down travel without the line, after the grace distance (pen-to-camera distance plus 1 cm: 13.4 cm on the CAD robot, 5 cm in the unit tests) |
| VS-5 | `test_summary_values` | pass (synthetic) | 100 frames, 90 present: `offset_mm_mean` 0.8 ± 0.05; a 1 mm kink gives `straightness_mm` ≈ 1.0 |
| VS-6 | not built (Could; decision D7 = check only) | not done | none |

## Still to do on the real robot (operator)

1. VS-1: flash `project/firmware/esp32cam_down`, run `camera_down_node.py`, and
   record frames/s from both logs. The estimate is 15–25 fps on the stream and
   5–10 fps polling `/capture`.
2. VS-2: run the calibration procedure in README.md, then commit
   `camera_down.yaml` with `calibrated: true`, the fit rms, and the hand-drawn
   line check (offset near 0).
3. SF-4 latency: put a box in the path, then compare the scan stamp of the
   first scan that sees it with the time `/safety/stop` goes true, and with
   the time `/wheel/odom` reaches zero speed. Replace the estimates in
   `perception_lib/safety_budget.py` with the measured values.
4. SF-1 to SF-4 on the car: the object trials of section 7.2, using objects
   at least 15 cm tall (the 175 mm test boxes).

## W8 fix round (2026-11-21, Claude-written)

| Req. | Change | Evidence |
|---|---|---|
| SF-3 | A track is a person when its centroid moves faster than 0.08 m/s over a full 1 s window (10 scans); was 0.15 m/s over 3 scans. A static box's visible-face centroid shifted ~3 cm in 0.2 s while the robot drove past it (live S3 run 20261121T180720Z_sim_S3_02, replay) and was latched as a person; S4's person walks at 0.15 m/s, the old threshold itself. | `test_static_box_whose_visible_centroid_jitters_is_not_a_person`, `test_person_walking_at_s4_speed_is_a_person`, the turning test kept with the old window; live S3/S4 |
| VS-3/VS-5 | No change needed: in run 20261121T145247Z_sim_S2_01 all 427 pen-down `/line_check` frames were within 5 mm / 2 deg and W4's per-line summaries read under 1.2 mm; the 27 mm / 5 deg figures came from the agent averaging pen-up frames (fixed in project/agent). | analysis in the W8 report |

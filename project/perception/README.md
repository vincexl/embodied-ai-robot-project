# Perception and safety (W4)

Claude-written (2026-11-20). This folder covers unexpected objects from the
lidar with a safety stop (SF-1 to SF-4), the downward camera (VS-1), the camera
calibration (VS-2), and the ink line check (VS-3 to VS-5). It uses only numpy,
Pillow and PyYAML. The container has no OpenCV, and cv_bridge does not work
with its numpy 2.

```
perception_lib/          logic without ROS (unit-tested)
  objects.py             detector: map explanation, clusters, tracks, corridor, stop
  safety_budget.py       stopping-distance budget (SF-4)
  geometry.py            poses, segments, mission.json reader
  offsets.py             reads project/sim/robot/cad_offsets.yaml (W2's CAD), same numbers as fallback
  homography.py          floor homography (DLT), camera_down.yaml read/write
  calib_target.py        printable target + its detector
  line_detect.py         ink line detector
  line_monitor.py        planned-line choice, missing-line monitor, per-line summary
  mjpeg.py               MJPEG splitter, JPEG decode
scripts/                 ROS 2 nodes and tools
  object_detector_node.py   /scan + /odometry/global (+ /job/path) -> /objects/unexpected, /safety/stop
  camera_down_node.py       ESP32-CAM -> /camera/down/image (real mode only)
  line_check_node.py        /camera/down/image -> /line_check, /line_check/missing, /line_check/summary
  make_target.py            writes config/target/camera_target.{png,pdf,json}
  calibrate_camera.py       writes config/camera_down.yaml
launch/perception.launch.py
config/camera_down.yaml  real camera: ideal-pinhole placeholder from the CAD (calibrated: false)
config/camera_down_sim.yaml  Gazebo camera (from cad_offsets.yaml: 320x240, 60 deg, 47 mm up)
tests/                   pytest + fixtures (synthetic scans/images, ROS smoke stub)
```

## Run

```
ros2 launch /workspace/project/perception/launch/perception.launch.py \
    mode:=real mission_path:=/workspace/maps/paper_test camera_url:=http://CAMERA_IP:81/stream \
    summary_log:=/workspace/runs/<run>/line_camera.jsonl
ros2 launch ... mode:=sim mission_path:=<job folder> \n    calibration_path:=/workspace/project/perception/config/camera_down_sim.yaml
```

Tests (in the container, about 10 s; source ROS first, or the `/job/path` test is skipped):
`source /opt/ros/humble/setup.bash; PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest project/perception/tests -q`.
Autoload is switched off because the image's apt pytest 6 crashes on the
pip-installed anyio plugin.

## Topics (W4 publishes)

| Topic | Type | Content |
|---|---|---|
| `/objects/unexpected` | String (JSON) | Section 6.1. Published every scan, `[]` when nothing is there. `x, y` = centroid of the lidar returns (the visible face) in `map`. `distance_m` = footprint to the nearest return. `moving` = person. |
| `/safety/stop` | Bool, reliable + transient_local | `true` = stop now (pen up, wheels zero). Sent on every change and at 5 Hz. **Proposed contract:** the executor stops on `true`, and also when it has heard nothing for more than 1 s. `false` only means the detector no longer objects. It is not a "go": after a stop the robot moves again only on a new command approved by the operator (SF-2). |
| `/safety/status` | String (JSON) | `stop`, `reason` (`unexpected object in path`, `object inside 20 cm margin`, `person in path`, `person gone: path must stay clear N s more`, `no fresh map pose`, `no lidar scans`, `clear`), `person_clear_in_s`, counts |
| `/camera/down/image` | Image mono8 | real mode. In sim, W2's Gazebo camera publishes the same topic. |
| `/line_check` | String (JSON) | `{"present", "offset_mm", "angle_deg", "stamp"}`. The two numbers are `null` when `present` is false. `offset_mm > 0` = ink to the left of the planned line's direction. |
| `/line_check/detail` | String (JSON) | the same, plus `line_id`, `ink_xy` (map), `reason`, `missing_m`, ... |
| `/line_check/missing` | Bool, latched | VS-4: the line was missing for more than 5 cm with the pen down. The executor should stop (pen up) and the agent asks the operator. |
| `/line_check/summary` | String (JSON), latched | VS-5: one per pen-down stretch. Fields: `line_id`, `frames_present`, `present_fraction`, `offset_mm_mean/median/std/max_abs`, `angle_deg_mean`, `straightness_mm`, `straightness_rms_mm`, `travel_m`, `max_missing_m`, `missing_alarm`. The agent stores it in the job log. |

Inputs: `/scan`, `/odometry/global`, `/pico/drive/status` (pen state), and the
job's `mission.json`, given with the `mission_path` parameter, and W3's
**`/job/path`** (nav_msgs/Path, latched, map frame, base_link positions of the
current move, empty when idle; the detector subscribes latched). While it is
empty, the corridor is straight ahead of the robot. The line check works out which
mission line the pen is on from the pose (nearest line piece within 5 cm of
the pen tip, within 25° of the heading), so it needs nothing from W3.

## How the object detector decides (SF-1 to SF-4)

1. Each return goes into the map frame using the pose and the lidar offset
   from W2's `project/sim/robot/cad_offsets.yaml` (0.0731 m ahead of the axle).
   The footprint is the bounding box of that file's outline: x from -0.081 to
   +0.179 m (the pen stage sticks out in front), y ±0.077 m.
2. A return counts as explained if it is within `5 cm + 2 cm per meter of range`
   of a mapped box, wall or landmark edge, or inside one, or outside the
   drawing bounds. The range term covers about 1° of heading error. The test
   with a pose that is 3 cm and 1° off gives no false objects.
3. Returns that are not explained are clustered: points closer than 6 cm join
   one cluster, and a cluster needs at least 3 points. Each cluster is tracked
   by its nearest centroid, within 0.30 m.
4. A track is an object after **3 consecutive scans** (SF-1). If it is inside
   the **20 cm margin**, **1 scan** is enough (SF-4, see the budget below).
5. A centroid that moves faster than 0.15 m/s over 3 scans makes the track a
   **person**. This stays set for the life of the track. After a person, the
   stop stays on until the path has been **clear for 3 s** (SF-3).
6. The detector reports only objects in the corridor (footprint half-width
   + 20 cm, the same as the SF-4 margin since the 2026-11-21 requirement
   change; up to 0.6 m beyond the front) and objects inside the margin.
   After a box goes, the stop stays on for 0.5 s more.
7. If the pose is older than 0.5 s, or no scan has come in for 1.0 s
   (`scan_timeout_s`), the stop goes on. The scan limit was 0.5 s until
   2026-11-27: over the Pico's Wi-Fi the lidar stream pauses for 0.5-1 s
   several times a minute, and every pause stopped the line being drawn. While
   no scans come in the robot is blind: at transit speed (0.15 m/s) it can move
   up to 150 mm before the stop goes on, then 22.5 mm braking, 173 mm in all.
   That is inside the 20 cm margin, with less to spare than at 0.5 s (98 mm).

### Stopping budget (SF-4)

Stopping distance is `v · latency + v² / 2a`, with a = 0.5 m/s². The latency
terms are estimates, not measurements: up to one scan period (0.1 s) before
the object is in a scan, then (n − 1) more scans to confirm it, 0.05 s for the
lidar link (Pico to Wi-Fi), 0.02 s of processing (measured at about 3 ms per
scan in the tests), 0.05 s for the executor loop and 0.05 s for the command
link over micro-ROS and Wi-Fi.

| Speed | Confirm | Latency | Braking | Stopping distance |
|---|---|---|---|---|
| 0.15 m/s (transit) | 3 scans | 0.47 s | 22.5 mm | **93 mm** |
| 0.15 m/s | 1 scan (in margin) | 0.27 s | 22.5 mm | **63 mm** |
| 0.05 m/s (drawing) | 3 scans | 0.47 s | 2.5 mm | 26 mm |
| 0.05 m/s | 1 scan | 0.27 s | 2.5 mm | 16 mm |

- A static object in the path is reported at up to 0.6 m beyond the front.
  At transit speed the robot stops 93 mm after that, so it still keeps more
  than 0.4 m. That is well outside the 20 cm margin.
- An object that appears inside the 20 cm margin (a person stepping in) is
  confirmed on its first scan. The robot then closes at most 63 mm, plus
  however fast the object moves toward it, so it stops about 13 cm or more
  away. The lidar sits 10.6 cm behind the front of the CAD footprint (the pen
  stage) and is blind under 12 cm, so it sees from about 1.4 cm in front of
  the footprint. Beside and behind the robot the blind zone is larger.
- If the Wi-Fi delay is 0.2 s instead of 0.05 s on each link, the stopping
  distance at 0.15 m/s with 3 scans grows to 138 mm, which still fits.
  Measure it on the car (procedure in VERIFICATION.md).

### Limits (SF-6)

- **Objects lower than the lidar beam are invisible.** The beam is about
  12.7 cm above the floor. Anything shorter than about 13 cm, such as a shoe,
  a tape roll or a low box, is not detected. The real-world test uses objects
  at least 15 cm tall (the test boxes are 175 mm). The report must state this limit.
- Under 12 cm from the lidar the returns are dropped: about 1.4 cm ahead of
  the pen stage, more at the sides and rear.
- Thin objects (a chair leg, a table leg under 2 cm) may give fewer than 3
  returns at range and be ignored.
- A person who stands still is first seen as a box. They become a person only
  once they move.
- An unexpected object placed right against a mapped box, within the 5 to
  8 cm tolerance, is counted as part of the box.

## Camera calibration (VS-2), operator procedure

1. Print `config/target/camera_target.pdf` at **100 %** (no fit-to-page).
   Measure the 50 mm scale bar with a ruler. If it is off by more than 0.5 mm,
   print again. The target's crosshair is 123.9 mm ahead of the dot pattern
   (pen tip minus camera in `cad_offsets.yaml`), and the dot square is 18 mm
   so it fits the camera's small view (about 55 x 41 mm at 47 mm height). If
   the camera is mounted differently, run `python3 make_target.py
   --crosshair-x MM --square MM` again first.
2. Tape the sheet flat on a hard floor. Home the pen (`/pico/pen/cmd` 2), then
   lower it (1). Place the robot by hand so that the pen tip touches the
   crosshair center, the robot's center line lies on the long printed center
   line, and FORWARD points the way the robot drives. Do not start the motors.
3. Set the LED so the paper is white and not burned out: `http://CAMERA_IP/`.
4. `python3 scripts/calibrate_camera.py --url http://CAMERA_IP/capture` (or save
   a frame and use `--image frame.jpg`). It finds the 5 dots, fits the
   homography, and refuses the result if the fit error is above 0.5 mm. It
   writes `config/camera_down.yaml` with `calibrated: true`, `mm_per_px`,
   `camera_center_from_pen_mm` and `camera_center_in_base_m`.
5. Check: lift the pen and draw a short line along the center line by hand.
   With `line_check_node` running, `/line_check` should read an `offset_mm`
   near 0 and an `angle_deg` near 0. Record both in VERIFICATION.md.
   Commit the yaml.

The fit is only as good as step 2. A 1° twist of the robot on the sheet
gives 2.2 mm of offset error at the camera, 124 mm behind the pen, so align
the center line carefully (it is drawn long for that reason).

For simulation, `config/camera_down_sim.yaml` is already generated:
`calibrate_camera.py --default --out ../config/camera_down_sim.yaml` reads the
camera size, field of view and height from `cad_offsets.yaml`. It assumes
the image top faces the robot's front and the image right is the robot's
right (not mirrored). That is not yet checked against a Gazebo frame.

## What the camera numbers mean (VS-5)

`straightness_mm` comes from ink centers placed on the map with the
**estimated** pose, so localization noise adds to it. The detector's own
error is under 0.1 mm on synthetic frames. The ground truth for AC-1 remains
the ruler or the photo method of section 4.

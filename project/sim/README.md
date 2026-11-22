# Simulation (workstream W2)

Claude-written, 2026-11-20. Gazebo Fortress simulation of the line-marking robot that
presents the same ROS interface as the real car (requirements SM-1 to SM-9, section 6.1).

```
docker/Dockerfile, start-desktop.sh   the sim image (rosa-ws-sim:latest), `sim` service in docker-compose.yml
robot/cad_offsets.yaml                every robot dimension (the CAD table below)
robot/linemarker.urdf.xacro           robot model; reads cad_offsets.yaml
launch/sim.launch.py                  world + robot + sim nodes (args below)
config/bridge.yaml, sim.rviz          Gazebo <-> ROS topics, RViz layout
scripts/sim_pico_node.py              the simulated Pico (cmd_vel, ticks, IMU, status, pen)
scripts/sim_pico_logic.py             its logic (pen state machine, drive ramp, ticks), unit-tested
scripts/sim_sensor_relay.py           /scan and /camera/down/image as the real drivers publish them
scripts/sim_truth_node.py             ground truth log, pen trace CSV, ink in Gazebo, RViz markers
scripts/sim_objects_node.py           /sim/insert_object, /sim/remove_object
scripts/gz_util.py, pen_trace_logic.py  helpers
interfaces/sim_interfaces/            the two service types (built into the images)
tests/                                unit tests, headless smoke test, stub job fixture
```

## Start it

```
docker compose build sim                      # once (see "Building behind an antivirus")
docker compose up -d sim                      # desktop at http://localhost:6080/vnc.html
docker compose exec sim bash -l
ros2 launch /workspace/project/sim/launch/sim.launch.py world:=/workspace/maps/<plan>/world.sdf
```

| Argument | Default | Meaning |
|---|---|---|
| `world` | `maps/paper_test/world.sdf` | the job folder's `world.sdf` (W1); a stub is in `tests/fixtures/stub_job/` |
| `mission` | `mission.json` beside `world` | the robot spawns at its `dock` pose |
| `gui` | `true` | Gazebo window in the desktop; `false` = headless (SM-9) |
| `rviz` | same as `gui` | RViz with `config/sim.rviz` |
| `run_dir` | `<repo>/runs/sim_<date>_<time>` | run folder (below) |
| `offsets` | `robot/cad_offsets.yaml` | robot geometry |
| `slip_std` | `0.005` | wheel slip noise per 20 ms step (odometry noise) |
| `seed` | `0` | noise seed |

Then start the real system on top, unchanged, for example
`ros2 launch /workspace/project/localization/launch/localization.launch.py laser_x:=0.0731`.

The sensors render on the virtual screen `:1` even with `gui:=false`, so the desktop
(`start-desktop.sh`, the image's default command) or a bare `Xvfb :1` must be running.

**Networking.** The `sim` service stays on Docker's default bridge network with
`ROS_DOMAIN_ID=12` (override with `SIM_ROS_DOMAIN_ID`), so a simulation can never reach the
car. The real-robot services (`ros2`, `micro-ros-agent`) use host networking. In sim mode run
the agent, localization and web service inside the `sim` container (port 8080 is published).

**Clock.** Gazebo's clock is bridged to `/clock` and every sim node runs with
`use_sim_time:=true` (launch argument `use_sim_time`, default true), the same as W3's
`system.launch.py mode:=sim` runs the rest of the stack. The sim nodes restamp Gazebo's
messages with the node clock's `now()`, so all stamps in a sim run are sim time.

## Topics (same as the car, section 6.1)

| Topic | Type | QoS | From |
|---|---|---|---|
| `/pico/cmd_vel` (in) | `geometry_msgs/Twist` | best effort | clamped 0.30 m/s, 1.5 rad/s; wheel speeds ramped at 0.5 m/s²; no command for 500 ms → ramp to 0 |
| `/pico/pen/cmd` (in) | `std_msgs/Int32` | reliable | 0 up, 1 down, 2 home |
| `/pico/wheel_ticks` | `std_msgs/Int32MultiArray` `[left, right]` | best effort, 50 Hz | total x4 counts, 4320 per wheel turn, both count up driving forward |
| `/pico/imu/data` | `sensor_msgs/Imu`, frame `imu_link` | best effort, 50 Hz | Gazebo IMU; firmware covariances |
| `/pico/drive/status` | `std_msgs/Int32MultiArray` `[drive, battery_mV, pen_state, pen_position]` | reliable | on change and every 1 s; battery 12000, change it live with `ros2 param set /sim_pico battery_mv 10800` |
| `/scan` | `sensor_msgs/LaserScan`, frame `laser` | best effort, 10 Hz | 720 bins from −π, 0.12–12 m, no return = +inf, σ 1 cm |
| `/camera/down/image`, `/camera/down/camera_info` | `sensor_msgs/Image`, frame `camera_down` | best effort, 10 Hz | 320×240, ideal pinhole |
| `/tf_static` | | | `base_link` → `laser`, `imu_link`, `camera_down`, `camera_down_link`, `pen_tip`, wheels, caster |

Pen stage (SM-4): homes at start (state 3 for 0.8 s), moves take 0.6 s (60 steps at
100 steps/s) and report state 2, `pen_position` 0 (up) or 60 (down), down is refused until
homed, an "up" interrupts a move, and the pen lifts 2 s after the last down command.

`camera_down` is an optical frame: z out of the lens (straight down), x = image right =
robot right, y = image down = robot backward. The image top is the robot's front.

Sim only: `/sim/ground_truth` (`nav_msgs/Odometry`, true `base_link` pose in `map`, 50 Hz),
`/sim/pen_trace` (`MarkerArray`), `/sim/objects` (`String` JSON, latched), `/clock`, and
the raw Gazebo topics `/sim/*_raw`, `/sim/joint_states`, `/sim/cmd_vel_gz` (do not use).

## Object insertion (SM-7)

Services (contract 6.1), types copied unchanged from W1's `project/floorplan/interfaces/`
into the package `sim_interfaces` (built into both images at `/opt/linemarker_ws`):

```
/sim/insert_object   sim_interfaces/srv/InsertObject
  string id          # caller's unique name (letters/digits/_, starting with a letter);
                     # "" = the sim picks box_1, person_1, ... (named in the message)
  string kind        # "box" or "person"
  float64 x, y       # map (= drawing = Gazebo world) frame, m: box centre / person position
  float64 yaw        # rad, counter-clockwise from +x
  float64 size_x, size_y, size_z   # box size, m (0 = 0.2 x 0.2 x 0.3); ignored for a person
  float64 walk_to_x, walk_to_y     # person only: walks back and forth (x,y) <-> here at 0.4 m/s;
                                   # both 0 = stands still
  ---
  bool success
  string message     # plain-words reason when success is false

/sim/remove_object   sim_interfaces/srv/RemoveObject
  string id          # "*" removes every inserted object
  ---
  bool success
  string message
```

```
ros2 service call /sim/insert_object sim_interfaces/srv/InsertObject   "{kind: box, id: crate1, x: 1.0, y: 0.5, yaw: 0.3, size_x: 0.3, size_y: 0.2, size_z: 0.3}"
ros2 service call /sim/insert_object sim_interfaces/srv/InsertObject "{kind: person, id: p1, x: 1.0, y: 0.2}"
ros2 service call /sim/insert_object sim_interfaces/srv/InsertObject   "{kind: person, id: p2, x: 1.0, y: 0.2, walk_to_x: 1.0, walk_to_y: 1.2}"
ros2 service call /sim/remove_object sim_interfaces/srv/RemoveObject "{id: crate1}"
```

A box is a static model. A standing person is a static model with two legs (what the
0.13 m-high lidar sees), a torso and a head. A walking person is a Gazebo actor that loops
(x, y) → walk_to → (x, y) at 0.4 m/s, turning round in 0.8 s at each end. Inserted objects
are never added to the map. `/sim/objects` (latched) always holds the current list:
`[{"id", "kind", "x", "y", "yaw", "size", "walk_to", "path", "speed", "t_inserted"}]`
(`path` = `[[x, y], [walk_to_x, walk_to_y]]` and `speed` for a walking person, else null;
`t_inserted` in sim time).

## Lidar dropout (scenario S5, sim only)

```
ros2 service call /sim/lidar_dropout sim_interfaces/srv/LidarDropout "{duration_s: 2.0}"
ros2 topic pub --once /sim/lidar_fault std_msgs/msg/Float32 "{data: 2.0}"     # same, as W6's adapter sends it
```
`/scan` stops for that many seconds of sim time; a new call replaces a dropout in progress,
0 ends it.

## Run folder (SM-8, NF-5)

```
<run_dir>/
  sim_config.yaml     world source, world name, mission, dock pose, offsets used, noise, start time
  world.sdf           the world actually loaded (W1's world + any missing system plugins)
  ground_truth.csv    t_wall, t_sim, x, y, yaw, pen_x, pen_y, pen_state     50 Hz, map frame
  pen_trace.csv       stroke, t_wall, x, y, t_sim   pen tip while pen_state = 1, a point per >= 1 mm
  objects.csv         t, id, x, y, radius_m     true position of every inserted object, 10 Hz
                      (walking person included), t = sim time; W6's schema, opened for append
  objects_log.csv     t, t_wall, action, id, kind, x, y, yaw, sx, sy, sz, walk_to_x, walk_to_y
                      one row per insert / remove
```

`t_sim` and `t` are sim time (the clock of every ROS stamp in a sim run); `t_wall` is Unix
time. A walking person's logged position is computed from the same script Gazebo plays,
started at the sim time the insert call returned (Gazebo starts it up to ~0.3 s earlier).
`radius_m` is half the larger box side, or 0.2 m for a person. `x, y, yaw` is
`base_link`; `pen_x, pen_y` is the pen tip. A stroke is one pen-down period. The ink also
appears in Gazebo as thin dark boxes (2 mm wide, z 0.0005-0.0007 m, just above W1's paper
sheet, no collision, about 2 cm each, added once a second), so the downward camera sees it.

## CAD table (SM-2)

Source: Onshape document "EN.665.715 Robot Car", assembly **Robot Car - Full Build**
(element `7483ab7ec7e1f56dd106bee1`), read 2026-11-20 through the REST API: the assembly
definition (instance transforms) and each part's bounding box. Assembly axes: X = robot
left, −Y = forward, Z = up; the axle centre (midpoint of the two wheel centres) is at
(0, 26.0, −11.25) mm. `x = 26.0 − Y`, `y = X`, `z = Z + 11.25` (mm).

| Item | Value in base_link (m) | Source | Status |
|---|---|---|---|
| Wheel diameter | 0.0659 | CALIBRATION.md (CAD 0.0669: wheel bounding box 66.9 mm) | calibrated |
| Track | 0.1327 | CALIBRATION.md, 2026-11-22 (was 0.1338; CAD 0.1265 between tyre centres) | calibrated |
| Lidar spin axis x, y | 0.0731, 0 | RPLIDAR C1 mesh origin at Y = −47.1 mm; its front edge is 27.8 mm ahead of it (C1 radius) | CAD |
| Lidar scan plane z | 0.094 | earlier CAD/tape (beam ≈ 0.127 m above the floor); current CAD: C1 base at 0.083, top at 0.125 | kept, check |
| Lidar yaw | 0 | C1 part x axis points forward in the assembly | CAD |
| Downward camera x, y | 0.0396, 0 | centre of "ESP32-CAM Tray" (Y −36.8…9.7 mm); the ESP32-CAM board is not in the CAD | CAD, approx. |
| Downward camera z (lens) | 0.0143 (0.047 above floor) | tray floor (Z 3.0 mm); lens assumed there, facing straight down | approx., check |
| Camera field of view | 1.05 rad horizontal, 320×240 | OV2640 stock lens, not measured | placeholder |
| Pen tip x, y | 0.1635, 0 | "sharpie" axis (Y −143.6…−131.3 mm, X ±6.1 mm) | CAD |
| Pen tip z (down) | −0.03295 | the floor (= −wheel radius); CAD shows the tip 13.5 mm above the floor (pen up) | CAD |
| Chassis plate | x −0.0814…0.1296, y ±0.074 | "Emo Chassis Plate" bounding box | CAD |
| Pen stage | x 0.1296…0.1794, y −0.0301…0.0124 | Marker Holder, Part 1 (1), Ks0009 bounding boxes | CAD |
| Footprint | polygon in `cad_offsets.yaml` | plate + wheels (y ±0.0774) + pen stage | CAD |
| Height | 0.1246 above the axle (0.158 above floor) | top of the C1 mesh | CAD |
| IMU | 0, 0, 0.04 | not in the CAD; localization.launch.py defaults | placeholder |
| Caster x | 0.111 | not in the CAD; module 6 tape | placeholder |
| Total mass | 0.75 kg | CAD sums to 0.124 kg (bought parts have no material) | PLACEHOLDER: weigh |
| Centre of mass | x 0.0625, z 0.0223 | CAD mass properties (parts with material only) | CAD, partial |

Note for W3: the lidar is 0.0731 m ahead of the axle in the current CAD, not the 0.061 m
default in `localization.launch.py`. Pass `laser_x:=0.0731` (sim and real), or tape it.

The pen is at the **front** (16 cm ahead of the axle), not behind it as the brief's
placeholder assumed; the downward camera is 12 cm behind the pen, so it passes over fresh
ink when the robot drives forward.

## CAD meshes (visual only)

Since 2026-11-21 the robot is drawn with the Onshape parts themselves
(`robot/meshes/*.stl`, about 3.4 MB). `sim.launch.py visual:=simple` brings back the
boxes and cylinders. Collisions, mass and every sensor and pen position are unchanged:
they still come from the simple shapes and `cad_offsets.yaml`.

How the meshes were made:
1. Each unique part of "Robot Car - Full Build" was exported as a binary STL (metres, coarse
   resolution) with the Onshape REST API, from the logged-in browser tab: a part-studio
   translation per part, then the result file. The per-part `/stl` endpoint redirects to
   another host, which the page cannot read. The assembly definition (with
   `includeNonSolids=true`, so the RPLIDAR C1 and ESP32-CAM meshes are included) gave
   each occurrence's transform. Parts and transforms were packed into one file.
2. `python3 robot/tools/build_cad_meshes.py <pack> --out robot/meshes` places every
   part, converts assembly coordinates to base_link (the CAD table's mapping), groups the
   parts by colour, simplifies the finest meshes (lidar, breadboards, ESP32-CAM, plates,
   wheels) by vertex clustering at 0.6–1.5 mm, and writes each wheel in its own link frame,
   centred on the calibrated wheel joint.
3. Lidar-mesh triangles that cross the scan plane more than 4.5 cm from the spin axis (the
   cable and connector) are removed. Gazebo's gpu_lidar renders visuals and would
   otherwise shadow part of the scan behind the robot. Nothing else crosses the scan
   plane, and nothing is in the downward camera's view: the plate and the camera board
   are within the camera's 5 mm near clip.

Check (2026-11-21, paper_test, robot at the dock, 30 scans and 5 frames per mode):
`visual:=cad` and `visual:=simple` see the same 123 lidar bins, their median ranges
differ by 2.45 mm median (inside the 1 cm range noise), and the downward camera images
are identical pixel for pixel. Screenshot: `project/docs/figures/sim_robot_cad_meshes.png`.

## Moving pen (pen_lift_joint)

The pen carriage is its own link, `pen_carriage`, on a prismatic joint `pen_lift_joint`
(axis down, 0 = pen up at the top edge, 0.009 m = pen down with the tip on the floor;
`pen_tip.travel` in `cad_offsets.yaml` = PEN_SPAN_STEPS 60 / 6.67 steps per mm). It carries
what the CAD's Slider mate moves: Slider Block, Marker Holder, Sharpie, "Part 1 <1>" and the
Ks0009 photo interrupter. `sim_pico_node.py` publishes the simulated stage position on
`/sim/pen_lift_cmd` (std_msgs/Float64, metres) every 20 ms, the bridge passes it to a
JointPositionController, and `/sim/joint_states` reports the joint back. So the pen is
seen going down and up at the firmware's step rate (0.6 s for the full travel, also during
homing and the 2 s watchdog lift), and every sensor sees it where it is. `pen_tip` stays the
fixed drawing point on the floor, as on the car.

Checked 2026-11-21 in headless Gazebo: pen down drives the joint 0 to 9.0 mm in 0.62 s and
`/pico/drive/status` reports state 1, position 60; pen up returns it to 0.

**The raised pen blocks the lidar straight ahead.** The Sharpie is 0.126 m long. Pen up,
its top is 0.102 m above the axle, above the scan plane (0.094 m), 9 cm ahead of the
lidar. With a wall 0.3 m ahead, 15 bins (7.5°) centred on straight ahead had no return
with the pen up, and none were lost with the pen down (top 0.093 m, 1.2 mm under the
plane). The real car does the same if its beam is really at 0.094 m (that height is from
an earlier measurement, see the CAD table). On the car the return is closer than 0.12 m
and is dropped like any return that near, so the bins read "no return", as here. Effect:
during pen-up transits, the object detector can miss a narrow object right ahead, inside
a cone about 8 cm wide at its 0.6 m look-ahead. Localization loses 15 of 720 bins.

## Building behind an antivirus

The image installs Python packages with pip. On this PC an HTTPS-scanning antivirus breaks
pip's index downloads inside BuildKit builds (`InvalidChunkLength`) while the same downloads
work in `docker run`. If `docker compose build sim` fails that way, build with the classic
builder: `DOCKER_BUILDKIT=0 docker build -f project/sim/docker/Dockerfile -t rosa-ws-sim:latest .`
Put the antivirus root certificate in a git-ignored `certs/` folder at the repository root.

## Tests

```
docker run --rm -v "<repo>:/workspace" -w /workspace rosa-ws-sim:latest python3 -m pytest project/sim/tests -q
docker run --rm -v "<repo>:/workspace" -w /workspace -e ROS_DOMAIN_ID=12 rosa-ws-sim:latest \
    bash -c "sed 's/\r$//' project/sim/tests/smoke_test.sh > /tmp/s.sh && bash /tmp/s.sh"   # headless, ~2 min
```
Results: `VERIFICATION.md`.

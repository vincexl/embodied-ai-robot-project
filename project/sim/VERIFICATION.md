# W2 Simulation: verification

Claude-written, 2026-11-21. Requirement → how verified → result → evidence.
Image `rosa-ws-sim:latest` built from `project/sim/docker/Dockerfile` (classic builder,
see README). Unit tests: `python3 -m pytest project/sim/tests -q`. Smoke test:
`project/sim/tests/smoke_test.sh` = headless Gazebo on `maps/paper_test` + the real
`odometry_node.py` and `ekf_node` (`ekf_odom.yaml`) unchanged + `smoke_check.py`.

| Req. | How verified | Result | Evidence |
|---|---|---|---|
| SM-1 Gazebo Fortress in the container, noVNC desktop, RViz | Smoke test runs Gazebo in the image (headless); `sim` compose service publishes 6080 with the module-6 desktop script; `sim.rviz` | partial: headless pass; the desktop/RViz view was not opened in this session | smoke test 19/19 (below) |
| SM-2 Robot model from CAD; offsets in one table | Inspection: `robot/cad_offsets.yaml` read from the Onshape Full Build assembly over REST; xacro reads it; table in README | pass (mass, IMU, caster, camera FOV are PLACEHOLDER, see README) | `xacro` expands; `robot_state_publisher` lists base_link, laser, imu_link, camera_down, pen_tip, wheels |
| SM-3 Lidar C1 (10 Hz, 720 bins, 0.05–12 m, 0.12 m filter), IMU, noisy odometry, downward camera | smoke `scan_10hz_720`, `scan_min_range`, `imu_50hz`, `ticks_50hz`, `camera_down`; unit `test_lidar_filter_drops_close_and_bad_returns`, `test_ticks_slip_noise_is_small_and_seeded` | pass | `10.0 Hz, 720 bins, frame laser`; `161 returns, min 0.289 m`; ticks/IMU `50.0 Hz`; camera `10.0 Hz` |
| SM-4 Pen stage: commands, states, 0.6 s, 2 s watchdog | unit tests `test_power_on_homes_then_up` … `test_home_command` (8); smoke `pen_cycle`, `pen_watchdog`, `status_homed` | pass | `states seen [2, 1, 2, 0]`; `lifted 2.0 s after the down command`; `[0, 12000, 0, 0]` |
| SM-5 Trace drawn on the floor and recorded | smoke `pen_trace_file`, `camera_sees_ink` (the downward camera image after a 0.5 m pen-down drive) | pass | `188 points, x span 0.531 m`; `240/240 image rows contain ink, median brightness 235` (a 12 px dark band, centre of the image) |
| SM-6 Same topics/types as the car; real nodes run unchanged | smoke drive: `/pico/cmd_vel` → sim → `/pico/wheel_ticks`, `/pico/imu/data` → real `odometry_node.py` + EKF (both `use_sim_time:=true`, as `system.launch.py mode:=sim`) → `/odometry/filtered` vs ground truth | pass | `true 0.5271 m, EKF 0.5269 m, error 0.2 mm` (follow-up run); drive status 2 (timeout stop) after commands stopped, as the firmware does |
| SM-7 Insert/remove box and person (standing or walking); not in the map | smoke `insert_box`, `remove_box`, `insert_person`, `remove_person`, `walking_person` (contract service with `walk_to_x/y`), `remove_walking_person` | pass | box `front range 0.30 m` → `inf`; person `0.42 m` → `inf`; walker: lidar ranges `[0.48, 0.37, 0.36, 0.36, 0.33, 0.33, 0.41, 0.33]`, path listed in `/sim/objects` |
| SM-8 Ground truth, pen trace and object truth logged per run | smoke `ground_truth_file`, `spawn_at_dock`, `pen_trace_file` (now with `t_sim`), `walker_truth_log`; unit `test_pen_trace_logic.py` (8, incl. `test_walk_position_follows_the_actor_script`) | pass | `1650 rows`; pen trace columns `stroke, t_wall, x, y, t_sim`; walker `39 rows at 10.1 Hz (sim time), y from 0.30 to 1.02` |
| SM-9 Headless mode | the whole smoke test runs with `gui:=false rviz:=false` | pass | smoke test |
| S5 hook: `/sim/lidar_dropout`, `/sim/lidar_fault` | smoke `lidar_dropout` (service, 2 s) | pass | `first scan after 1.99 s, 16 scans in 3.5 s` |
| 6.1 (sim side) frames | `robot_state_publisher` frames; `/scan` frame `laser`, IMU `imu_link`, image `camera_down` | pass | smoke `scan_10hz_720` frame; launch log segments |

## Runs

Final run after the W6 follow-up, clean tree at commit ad2106b, image 67540c83a775
(2026-11-21). The sim now runs on Gazebo's /clock (`use_sim_time:=true`); the real
odometry node and EKF were started with `use_sim_time:=true`, as `system.launch.py mode:=sim` does.

```
$ docker run --rm -v <worktree>:/workspace -w /workspace rosa-ws-sim:latest python3 -m pytest project/sim/tests -q
25 passed in 0.24s

$ docker run --rm -v <worktree>:/workspace -w /workspace -e ROS_DOMAIN_ID=12 rosa-ws-sim:latest     bash -c "sed 's/$//' project/sim/tests/smoke_test.sh > /tmp/s.sh && bash /tmp/s.sh"
PASS scan_10hz_720: 9.6 Hz, 720 bins, frame laser
PASS scan_min_range: 123 returns, min 0.338 m
PASS ticks_50hz: 47.8 Hz
PASS imu_50hz: 47.8 Hz
PASS camera_down: 9.6 Hz
PASS status_homed: /pico/drive/status [0, 12000, 0, 0]
PASS pen_cycle: states seen [2, 1, 2, 0]
PASS pen_watchdog: lifted 2.0 s after the down command
PASS drive_0_5m_odometry: true 0.5262 m, EKF 0.5261 m, error 0.1 mm (status [2, 12000, 0, 0])
PASS pen_trace_file: 185 points, x span 0.526 m, columns ['stroke', 't_wall', 'x', 'y', 't_sim']
PASS spawn_at_dock: first ground-truth pose (0.22000, 0.62000) vs dock (0.22, 0.62)
PASS camera_sees_ink: 240/240 image rows contain ink, median brightness 235
PASS ground_truth_file: 1500 rows
PASS insert_box: inserted box 'smoke_box'; front range 0.29 m
PASS remove_box: removed smoke_box; front range inf m
PASS insert_person: inserted person 'smoke_person'; front range 0.42 m
PASS remove_person: removed smoke_person; front range inf m
PASS walking_person: inserted person 'smoke_walker'; nearest return ahead over 4 s: [0.69, 0.46, 0.36, 0.37, 0.37, 0.37, 0.55, 0.39]; path [[1.346, 0.22], [1.346, 1.02]]
PASS walker_truth_log: 39 rows at 10.2 Hz (sim time), y from 0.31 to 1.02
PASS remove_walking_person: removed smoke_walker
PASS lidar_dropout: lidar dropout: no /scan for 2.0 s (sim time); first scan after 1.92 s, 16 scans in 3.5 s
SUMMARY 21 passed, 0 failed
```

Images checked: `rosa-ws-sim:latest` and `rosa-ws-ros2:w2-test` both import matplotlib 3.10.9
with numpy 2.2.6 and `sim_interfaces` with `walk_to_x`. The table above quotes the earlier
run of the same checks; the numbers differ only by run-to-run noise.

## Not yet run

- The desktop view (noVNC + Gazebo GUI + RViz) by eye.
- `localization.launch.py` in full (slam_toolbox, `/odometry/global`) against the sim; only
  the wheel odometry + EKF part was run.
- Root image: built as `rosa-ws-ros2:w2-test` (classic builder) and checked: `sim_interfaces` (with walk_to and LidarDropout), fastapi 0.162.5, matplotlib 3.10.9, nav2_amcl. Not retagged as `rosa-ws-ros2:latest`, since other workstreams use that tag now.

## W8 fix round (2026-11-21, Claude-written)

| Req. | Change | Evidence |
|---|---|---|
| SM-7 | Walking speed is the `sim_objects` parameter `person_speed_mps` (default 0.15 m/s; `sim.launch.py person_speed_mps:=`), read at insert time; InsertObject.srv unchanged | `tests/test_person_speed.py` |
| SM-7, SM-8 | The actor's script starts at its insert time (`delay_start` = insert sim time): Gazebo plays actor scripts on world sim time, so the actor had walked a different phase of its loop than `objects.csv` logged | live S4 run 20261121T181801Z: detections follow the logged track within ~4 cm |
| SM-7 | A walking person crosses once and stands at `walk_to` (`person_loop:=false` default; a long stand waypoint in a looping script). Removing an actor does not take it out of the lidar's rendering in Fortress (a removed walker kept walking), and `<loop>false</loop>` froze the legs mid-walk for the lidar | live S4 3/3 |

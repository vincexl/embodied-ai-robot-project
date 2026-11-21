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
| SM-6 Same topics/types as the car; real nodes run unchanged | smoke drive: `/pico/cmd_vel` → sim → `/pico/wheel_ticks`, `/pico/imu/data` → real `odometry_node.py` + EKF → `/odometry/filtered` vs ground truth | pass | `true 0.5307 m, EKF 0.5308 m, error 0.1 mm`; drive status went to 2 (timeout stop) after commands stopped, as the firmware does |
| SM-7 Insert/remove box and person; not in the map | smoke `insert_box`, `remove_box`, `insert_person`, `remove_person` (lidar range ahead changes), `walking_actor`, `remove_walking_actor` | pass for box and standing person through the contract services; walking person works in Gazebo but the contract type has no walk target (see README, contract request) | `front range 0.29 m` → `inf`; person `0.41 m` → `inf`; walker ranges `[0.67, 0.61, 0.46, 0.35, 0.39, 0.39, 0.37, 0.51]` |
| SM-8 Ground truth and pen trace logged per run | smoke `ground_truth_file`, `spawn_at_dock`, `pen_trace_file`; unit `test_pen_trace_logic.py` (7) | pass | `1500 rows`; first pose `(0.22000, 0.62000)` = paper_test dock |
| SM-9 Headless mode | the whole smoke test runs with `gui:=false rviz:=false` | pass | smoke test |
| 6.1 (sim side) frames | `robot_state_publisher` frames; `/scan` frame `laser`, IMU `imu_link`, image `camera_down` | pass | smoke `scan_10hz_720` frame; launch log segments |

## Runs

Final run, clean tree at commit c9bf214, image a70ab11cdd38 (2026-11-21):

```
$ docker run --rm -v <worktree>:/workspace -w /workspace rosa-ws-sim:latest python3 -m pytest project/sim/tests -q
........................                                                 [100%]
24 passed in 0.76s

$ docker run --rm -v <worktree>:/workspace -w /workspace -e ROS_DOMAIN_ID=12 rosa-ws-sim:latest \
    bash -c "sed 's/\r$//' project/sim/tests/smoke_test.sh > /tmp/s.sh && bash /tmp/s.sh"
PASS scan_10hz_720: 9.8 Hz, 720 bins, frame laser
PASS scan_min_range: 161 returns, min 0.288 m
PASS ticks_50hz: 50.0 Hz
PASS imu_50hz: 49.5 Hz
PASS camera_down: 9.9 Hz
PASS status_homed: /pico/drive/status [0, 12000, 0, 0]
PASS pen_cycle: states seen [2, 1, 2, 0]
PASS pen_watchdog: lifted 2.0 s after the down command
PASS drive_0_5m_odometry: true 0.5329 m, EKF 0.5322 m, error 0.7 mm (status [2, 12000, 0, 0])
PASS pen_trace_file: 189 points, x span 0.533 m
PASS spawn_at_dock: first ground-truth pose (0.22000, 0.62000) vs dock (0.22, 0.62)
PASS camera_sees_ink: 240/240 image rows contain ink, median brightness 235
PASS ground_truth_file: 1600 rows
PASS insert_box: inserted box 'smoke_box'; front range 0.29 m
PASS remove_box: removed smoke_box; front range inf m
PASS insert_person: inserted person 'smoke_person'; front range 0.41 m
PASS remove_person: removed smoke_person; front range inf m
PASS walking_actor: spawn True; nearest return ahead over 4 s: [0.88, 0.87, 0.47, 0.39, 0.36, 0.38, 0.32, 0.31]
PASS remove_walking_actor: data: true
SUMMARY 19 passed, 0 failed
```

## Not yet run

- The desktop view (noVNC + Gazebo GUI + RViz) by eye.
- `localization.launch.py` in full (slam_toolbox, `/odometry/global`) against the sim; only
  the wheel odometry + EKF part was run.
- Root image: built as `rosa-ws-ros2:w2-test` (classic builder) and checked: `sim_interfaces` imports, fastapi 0.162.5, nav2_amcl present. Not retagged as `rosa-ws-ros2:latest`, since other workstreams use that tag now.

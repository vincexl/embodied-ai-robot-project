# Localization: wheels + IMU, with and without the lidar

**Final system (2026-11-20, W3):** `launch/system.launch.py mode:=sim|real` starts the
odometry node, the odom EKF (`config/ekf_odom.yaml`, unchanged) and the scan-to-drawing
localizer, planner and executor from `project/navigation/` (see its README). The rest of
this page is the earlier study setup with slam_toolbox (`localization.launch.py`), kept
for the report's main study.

Earlier study: two position estimates run side by side:

| Estimate | Inputs | Output |
|---|---|---|
| EKF without lidar | wheel speeds + BNO055 heading | `/odometry/filtered` (odom frame) |
| EKF with lidar | the same + `slam_toolbox`'s position from the C1 | `/odometry/global` (map frame) |

```
config/ekf_odom.yaml       EKF without lidar (the Module 8 filter, unchanged)
config/ekf_lidar.yaml      EKF with lidar: the same + pose0 = /pose from slam_toolbox
config/slam_toolbox.yaml   scan matching; changes from Slamtec's defaults are marked
launch/system.launch.py         final system: odometry + EKF + drawing localizer + planner (Claude-written)
launch/localization.launch.py   study setup: starts everything below on the real robot
scripts/odometry_node.py   /pico/wheel_ticks -> /wheel/odom (from Module 8)
scripts/move_test.py       drive straight / turn / square, steering by either estimate
scripts/transforms.py      helper for move_test.py
```

Run in the `rosa-ros2` container (needs `/pico/wheel_ticks`, `/pico/imu/data`, `/scan`):

```
ros2 launch /workspace/project/localization/launch/localization.launch.py
# defaults: calibrated wheels; lidar at x 0.061, y 0, z 0.094 m (from the Onshape CAD)
cd /workspace/project/localization/scripts
python3 move_test.py square 1.0 --feedback /odometry/global      # with lidar
python3 move_test.py square 1.0 --feedback /odometry/filtered    # without lidar
```

Step-by-step guide with checks and troubleshooting: `lidar-ekf-implementation-guide.html`
in the course folder (`Project/experiments/`). Wheel calibration defaults (0.0659 m,
0.1338 m) come from `project/docs/CALIBRATION.md` (copied from the Module 7 lab).

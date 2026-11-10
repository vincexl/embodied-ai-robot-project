# Phase 1 settings, frozen Nov 8, 2026

Phase 1: does steering by the EKF **with** lidar (`/odometry/global`) bring the car back
closer to its start than steering by the EKF **without** lidar (`/odometry/filtered`)?
20 runs (32-51), 5 ccw + 5 cw per filter, interleaved in the shuffled order in
`run_order.csv` (seed 1106). Firmware label in `square_runs.csv`: `pid_phase1`.

Frozen here, as copies taken before run 32:

| File | What |
|---|---|
| `ekf_odom.yaml` | EKF without lidar (the Module 8 filter) |
| `ekf_lidar.yaml` | EKF with lidar: the same + `slam_toolbox`'s position |
| `slam_toolbox.yaml` | after tuning: `resolution` 0.02 m, `min_laser_range` 0.12 m |
| `localization.launch.py` | calibrated wheels; lidar at x 0.061, y 0, z 0.094 m |
| `lidar.launch.py`, `lidar_node.cpp` | lidar node: `range_min` 0.12 m, first-sample time stamp |
| `firmware_sha256.txt` | fingerprint of the Pico firmware (wheel PID, battery sensor, lidar bridge) |
| `settings_sha256.txt` | fingerprints of the files above |

Tuning that led here: runs 25-28 (`pid_checkB`, before) and 29-31 (`pid_slamtune`, after).
Those runs are not part of Phase 1. Any change to these files after run 32 starts makes
the following runs a different experiment: note it, and do not pool them with Phase 1.

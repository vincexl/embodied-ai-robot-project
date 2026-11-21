#!/usr/bin/env bash
# Headless Gazebo smoke test (SM-1, SM-3..SM-9). Claude-written, 2026-11-20.
# Starts a virtual screen (sensors render even headless), the sim with gui:=false on the
# paper_test job (maps/paper_test), the REAL wheel odometry node and EKF (unchanged
# project/localization code, on sim time as system.launch.py mode:=sim runs them),
# then runs smoke_check.py. Run in the sim image from the repository root:
#   docker run --rm -v "<repo>:/workspace" -w /workspace -e ROS_DOMAIN_ID=12 \
#       rosa-ws-sim:latest bash project/sim/tests/smoke_test.sh

source /opt/ros/humble/setup.bash
source /opt/linemarker_ws/install/setup.bash
RUN_DIR=${RUN_DIR:-/tmp/sim_smoke}
rm -rf "$RUN_DIR"
export DISPLAY=:1 LIBGL_ALWAYS_SOFTWARE=1
Xvfb :1 -screen 0 1280x800x24 +extension GLX > /tmp/xvfb.log 2>&1 &
sleep 2

ros2 launch /workspace/project/sim/launch/sim.launch.py gui:=false rviz:=false \
    run_dir:="$RUN_DIR" > /tmp/sim_launch.log 2>&1 &
SIM=$!
# The real system's odometry and EKF, as localization.launch.py starts them
python3 /workspace/project/localization/scripts/odometry_node.py --ros-args \
    -p wheel_diameter:=0.0659 -p wheel_separation:=0.1338 -p use_sim_time:=true > /tmp/odom.log 2>&1 &
ODOM=$!
ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node \
    --params-file /workspace/project/localization/config/ekf_odom.yaml -p use_sim_time:=true > /tmp/ekf.log 2>&1 &
EKF=$!

sleep 15
python3 /workspace/project/sim/tests/smoke_check.py "$RUN_DIR"
RESULT=$?

kill $EKF $ODOM 2>/dev/null
kill -INT $SIM 2>/dev/null
sleep 3
pkill -f "ign gazebo" 2>/dev/null
pkill -f parameter_bridge 2>/dev/null
echo "--- run folder $RUN_DIR:"; ls -la "$RUN_DIR"
echo "--- launch log errors:"; grep -iE "error|exception|traceback" /tmp/sim_launch.log | head -20
exit $RESULT

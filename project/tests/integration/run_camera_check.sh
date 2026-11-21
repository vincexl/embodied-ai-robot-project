#!/usr/bin/env bash
# Draws L1 of paper_test in the sim, then runs check_camera_orientation.py (W7, Claude-written 2026-11-21).
#   docker exec <sim container> bash -l /workspace/project/tests/integration/run_camera_check.sh
set -u
RUN=/workspace/project/experiments/runs/sim/$(date -u +%Y%m%dT%H%M%SZ)_sim_camera_check
mkdir -p $RUN/ground_truth && cp /workspace/maps/paper_test/mission.json $RUN/
ros2 launch /workspace/project/sim/launch/sim.launch.py world:=/workspace/maps/paper_test/world.sdf \
    mission:=$RUN/mission.json gui:=false run_dir:=$RUN/ground_truth > $RUN/console.log 2>&1 &
sleep 10
ros2 launch /workspace/project/localization/launch/system.launch.py mode:=sim mission:=$RUN/mission.json run_dir:=$RUN >> $RUN/console.log 2>&1 &
ros2 launch /workspace/project/perception/launch/perception.launch.py mode:=sim mission_path:=$RUN/mission.json \
    calibration_path:=/workspace/project/perception/config/camera_down_sim.yaml >> $RUN/console.log 2>&1 &
sleep 20
JOB_LOG=$RUN/job_log.jsonl python3 /workspace/project/agent/agent.py --mission $RUN/mission.json --answers y \
    --query '/mark L1' > $RUN/agent.log 2>&1
python3 /workspace/project/tests/integration/check_camera_orientation.py --line-y 0.45 --out $RUN
pkill -INT -f '[r]os2 launch'; sleep 5
pkill -9 -f '[i]gn gazebo'; pkill -9 -f '[p]roject/(sim/scripts|navigation/nodes|perception/scripts|localization/scripts)'
pkill -9 -f '[e]kf_node'; pkill -9 -f '[r]obot_state_publisher'; pkill -9 -f '[p]arameter_bridge'; true

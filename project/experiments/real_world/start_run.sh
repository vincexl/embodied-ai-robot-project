#!/usr/bin/env bash
# One run on the real car, in ONE terminal: starts the system for the run folder, checks it,
# runs the agent, and records the end point when the agent exits. Claude-written, 2026-11-21.
#
# In the ros2 container, after `enter_line.py new` printed the run folder, with the car on the
# dock mark, the micro-ROS agent and the lidar node already running:
#     export CAMERA_IP=192.168.x.y          # the ESP32-CAM, not a secret
#     bash start_run.sh <run folder>
# Quit the agent with /quit (not Ctrl+C) so the end point is captured before shutdown.
#
# What it starts (logs in <run>/console/):
#     system.launch.py mode:=real run_dir:=<run> corrections:=on|off (from run.json: map|odom)
#     perception.launch.py mode:=real ... summary_log:=<run>/line_camera.jsonl
#     recorder_node.py --run <run>          estimate/pose.csv, events/*
#     ros2 bag record -o <run>/bag ...       the contract topics
#     startup_check.py --run <run>           RW-5, waits for your OK if anything fails
#     agent.py (foreground)                  JOB_LOG=<run>/job_log.jsonl, trace <run>/agent_trace.txt
#     capture_end.py --run <run>             after the agent exits: estimate/end_estimate.json
set -u
RUN=${1:?usage: start_run.sh <run folder>}
RUN=$(cd "$RUN" && pwd)
: "${CAMERA_IP:?set CAMERA_IP to the ESP32-CAM address first}"
HERE=$(cd "$(dirname "$0")" && pwd)
P=/workspace/project
source /opt/ros/humble/setup.bash
[ -f /opt/linemarker_ws/install/setup.bash ] && source /opt/linemarker_ws/install/setup.bash

LOC=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1] + '/run.json')).get('localization') or 'map')" "$RUN")
CORR=on; [ "$LOC" = "odom" ] && CORR=off
mkdir -p "$RUN/console"
echo "run $(basename "$RUN"): localization $LOC -> corrections:=$CORR"

PIDS=()
start() {   # start <log name> <command...>
    local name=$1; shift
    "$@" > "$RUN/console/$name.log" 2>&1 &
    PIDS+=($!)
    echo "  started $name (pid $!)"
}
cleanup() {
    echo "stopping the run's processes"
    # the bag first, with SIGINT, so it closes its file cleanly
    [ -n "${BAG:-}" ] && kill -INT "$BAG" 2>/dev/null && sleep 2
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
    sleep 3
    for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null; done
}
trap cleanup EXIT

start system ros2 launch $P/localization/launch/system.launch.py mode:=real run_dir:="$RUN" corrections:=$CORR
start perception ros2 launch $P/perception/launch/perception.launch.py mode:=real \
    mission_path:=/workspace/maps/paper_test camera_url:="http://$CAMERA_IP:81/stream" \
    summary_log:="$RUN/line_camera.jsonl"
start recorder python3 $P/tests/scenarios/recorder_node.py --run "$RUN"
ros2 bag record -o "$RUN/bag" /pico/cmd_vel /pico/drive/status /pico/pen/cmd /scan \
    /odometry/filtered /odometry/global /line_check /objects/unexpected /job/state \
    > "$RUN/console/bag.log" 2>&1 &
BAG=$!
echo "  started bag (pid $BAG)"

echo "waiting 10 s for the localizer to match the dock..."
sleep 10
if ! python3 "$HERE/startup_check.py" --run "$RUN" --corrections $CORR; then
    read -r -p "start-up check FAILED (see above and $RUN/checks/startup.json). Continue anyway? [y/N] " a
    [ "$a" = "y" ] || exit 1
fi

echo "agent: type your request (e.g. 'mark L2'), approve with y, quit with /quit"
JOB_LOG="$RUN/job_log.jsonl" MISSION_JSON="$RUN/mission.json" \
    python3 $P/agent/agent.py --trace "$RUN/agent_trace.txt"

echo "capturing the localizer's end point (AC-5)..."
python3 "$HERE/capture_end.py" --run "$RUN" || echo "end point NOT captured: give --est-end by hand"

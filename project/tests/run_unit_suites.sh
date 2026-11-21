#!/usr/bin/env bash
# Runs all seven unit suites (no Gazebo) in the container, one pytest per folder.
# Claude-written, 2026-11-21 (W7 integration).
#   docker exec <sim container> bash -lc "bash /workspace/project/tests/run_unit_suites.sh"
source /opt/ros/humble/setup.bash
source /opt/linemarker_ws/install/setup.bash 2>/dev/null
cd /workspace/project
# The ROS tests publish fake topics: never run them beside a live scenario on the same domain.
if pgrep -f "[i]gn gazebo" >/dev/null; then echo "a simulation is running on this ROS domain; stop it first"; exit 2; fi
fail=0
for d in floorplan sim/tests navigation perception agent tests experiments; do
    if [ -d "$d/tests" ]; then (cd "$d" && python3 -m pytest -p no:anyio -p no:cacheprovider -q tests 2>&1 | tail -3) > /tmp/suite.out
    else python3 -m pytest -p no:anyio -p no:cacheprovider -q "$d" 2>&1 | tail -3 > /tmp/suite.out; fi
    rc=${PIPESTATUS[0]}
    echo "== $d: $(tail -1 /tmp/suite.out)"
    grep -q -E "failed|error" /tmp/suite.out && fail=1
done
exit $fail

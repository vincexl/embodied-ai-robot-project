#!/usr/bin/env bash
# Load generated worlds in Gazebo Fortress headless for 10 iterations (FP-6b). Fails on a
# non-zero exit or any [Err] line. Claude-written (2026-11-20), workstream W1.
#
# Run from the host (Gazebo is in the module-6 image, not the ROS 2 image):
#   docker run --rm -v "<worktree>:/workspace" -w /workspace module-6-gazebo-sim-gazebo:latest \
#     bash -lc "bash project/floorplan/tests/gazebo_load.sh maps/paper_test/world.sdf"
set -u
status=0
for world in "$@"; do
  echo "== $world"
  ign sdf -k "$world" || { echo "FAIL: ign sdf -k"; status=1; continue; }
  log=$(timeout 180 ign gazebo -s -r --iterations 10 -v 2 "$world" 2>&1)
  code=$?
  errors=$(printf '%s\n' "$log" | grep -c '\[Err\]')
  printf '%s\n' "$log" | grep '\[Err\]' | head -5
  echo "exit=$code err_lines=$errors"
  if [ "$code" -ne 0 ] || [ "$errors" -ne 0 ]; then status=1; fi
done
[ "$status" -eq 0 ] && echo "PASS: all worlds loaded" || echo "FAIL"
exit $status

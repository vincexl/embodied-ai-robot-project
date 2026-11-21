"""Start the floor-plan web service with uvicorn.

Claude-written (2026-11-20), workstream W1.

    cd /workspace/project && python3 -m floorplan.web                 # port 8080, plans in /workspace/maps
    python3 -m floorplan.web --plans-dir /tmp/plans --no-ros           # without ROS (fake simulation)

Source the ROS 2 setup first (the container's login shell does) so /job/state and the
/sim services work.
"""
from __future__ import annotations

import argparse
import os

import uvicorn

from .app import create_app
from .ros_bridge import FakeBridge, RosBridge


def main() -> None:
    ap = argparse.ArgumentParser(prog="python3 -m floorplan.web")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--plans-dir", default=os.environ.get("FLOORPLAN_PLANS_DIR", "/workspace/maps"))
    ap.add_argument("--no-ros", action="store_true", help="use a fake bridge that accepts every object")
    args = ap.parse_args()
    bridge = FakeBridge() if args.no_ros else RosBridge()
    uvicorn.run(create_app(args.plans_dir, bridge), host=args.host, port=args.port)


if __name__ == "__main__":
    main()

"""Check that W3's planner can draw every line of this plan (no simulation).

Claude-written, 2026-11-21. In the container:
    cd /workspace/project && python3 ../maps/production_floor/check_plan.py [mission.json]
Prints the order, each line's strokes and the estimated time; exit 1 if a line is unplannable.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, "/workspace/project")
from navigation.mission import load_mission  # noqa: E402
from navigation.planner import Planner  # noqa: E402
from navigation.robot import load_geometry  # noqa: E402

mission = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).with_name("mission.json"))
plan = Planner(load_mission(mission), load_geometry("/workspace/project/sim/robot/cad_offsets.yaml")).plan()
print("order:", plan["order"])
for u in plan["unplannable"]:
    print("UNPLANNABLE", u["line_id"], u["reason"])
print(json.dumps({k: v for k, v in plan.items() if k not in ("jobs", "order", "unplannable", "robot")}, default=str)[:600])
sys.exit(1 if plan["unplannable"] else 0)

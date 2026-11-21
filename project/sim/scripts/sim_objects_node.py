#!/usr/bin/env python3
"""Insert and remove unexpected objects in the running Gazebo world (SM-7).

Claude-written, 2026-11-20.

Services    /sim/insert_object   sim_interfaces/srv/InsertObject
            /sim/remove_object   sim_interfaces/srv/RemoveObject
Publishes   /sim/objects         std_msgs/String (JSON, latched): every inserted object,
                                 [{"id", "kind", "x", "y", "yaw", "size": [sx, sy, sz],
                                   "walk_to": [x, y] or null}], for scoring the detector (W6)
Writes      <run_dir>/objects.csv: t_wall, action, id, kind, x, y, yaw, sx, sy, sz, walk_to_x, walk_to_y

Service types: W1's InsertObject/RemoveObject (contract 6.1, fields id, kind, x, y, yaw,
size_x, size_y, size_z; reply success, message), built as package sim_interfaces.
Objects are never added to the map or mission (they are "unexpected"). A box is a static
model; a person is a static model with two legs, torso and head, standing at (x, y).
A walking person (a Gazebo actor looping between two points at 0.4 m/s) is ready in
gz_util.walking_person_sdf and is used here as soon as the request type gains the
optional fields walk_to_x, walk_to_y (requested contract addition; until then persons stand).
"""

from __future__ import annotations

import csv
import json
import math
import os
import time

import rclpy
from sim_interfaces.srv import InsertObject, RemoveObject
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from gz_util import (VALID_ID, box_sdf, remove_entity, spawn_sdf, standing_person_sdf,
                     walking_person_sdf)

DEFAULT_BOX = (0.2, 0.2, 0.3)
MAX_SIZE = 3.0


def is_standing(x: float, y: float, wx: float, wy: float) -> bool:
    """No walk target: NaN, both exactly 0 (a caller that never set them, such as W1's
    web page), or within 5 cm of the start point."""
    if math.isnan(wx) or math.isnan(wy) or (wx == 0.0 and wy == 0.0):
        return True
    return math.hypot(wx - x, wy - y) < 0.05


class ObjectsNode(Node):
    def __init__(self) -> None:
        super().__init__("sim_objects")
        self.declare_parameter("world", "default")
        self.declare_parameter("run_dir", "/tmp/sim_run")
        self.world = str(self.get_parameter("world").value)
        run_dir = str(self.get_parameter("run_dir").value)
        os.makedirs(run_dir, exist_ok=True)
        self.log_file = open(os.path.join(run_dir, "objects.csv"), "w", newline="")
        self.log = csv.writer(self.log_file)
        self.log.writerow(["t_wall", "action", "id", "kind", "x", "y", "yaw", "sx", "sy", "sz",
                           "walk_to_x", "walk_to_y"])
        self.objects: dict[str, dict] = {}
        self.counter = {"box": 0, "person": 0}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, "/sim/objects", latched)
        self.create_service(InsertObject, "/sim/insert_object", self.on_insert)
        self.create_service(RemoveObject, "/sim/remove_object", self.on_remove)
        self.publish()
        self.get_logger().info(f"Object services ready for world '{self.world}'")

    def new_id(self, kind: str) -> str:
        while True:
            self.counter[kind] += 1
            name = f"{kind}_{self.counter[kind]}"
            if name not in self.objects:
                return name

    def on_insert(self, req, res):
        kind = req.kind.strip().lower()
        res.success = False
        if kind not in ("box", "person"):
            res.message = f"unknown kind '{req.kind}': use 'box' or 'person'"
            return res
        obj_id = req.id.strip() or self.new_id(kind)
        if not VALID_ID.match(obj_id):
            res.message = f"id '{obj_id}' must start with a letter and use only letters, digits and _"
            return res
        if obj_id in self.objects:
            res.message = f"an object called '{obj_id}' is already in the world"
            return res
        if not all(math.isfinite(v) for v in (req.x, req.y, req.yaw)):
            res.message = "x, y and yaw must be numbers"
            return res
        obj = {"id": obj_id, "kind": kind, "x": req.x, "y": req.y, "yaw": req.yaw,
               "size": None, "walk_to": None}
        if kind == "box":
            size = (req.size_x or DEFAULT_BOX[0], req.size_y or DEFAULT_BOX[1], req.size_z or DEFAULT_BOX[2])
            if not all(0.01 <= s <= MAX_SIZE for s in size):
                res.message = f"box size must be between 0.01 and {MAX_SIZE} m on each side"
                return res
            obj["size"] = list(size)
            sdf, gz_kind = box_sdf(obj_id, req.x, req.y, req.yaw, *size), "MODEL"
        elif is_standing(req.x, req.y, getattr(req, "walk_to_x", math.nan),
                         getattr(req, "walk_to_y", math.nan)):
            sdf, gz_kind = standing_person_sdf(obj_id, req.x, req.y, req.yaw), "MODEL"
        else:
            obj["walk_to"] = [req.walk_to_x, req.walk_to_y]
            sdf, gz_kind = walking_person_sdf(obj_id, req.x, req.y, req.walk_to_x, req.walk_to_y), "ACTOR"
        ok, text = spawn_sdf(self.world, [sdf])
        if not ok:
            res.message = f"Gazebo refused to create '{obj_id}': {text[:200]}"
            return res
        obj["gz_kind"] = gz_kind
        self.objects[obj_id] = obj
        self.write_log("insert", obj)
        self.publish()
        res.success, res.message = True, f"inserted {kind} '{obj_id}'"
        self.get_logger().info(res.message)
        return res

    def on_remove(self, req, res):
        ids = list(self.objects) if req.id.strip() == "*" else [req.id.strip()]
        problems = []
        for obj_id in ids:
            obj = self.objects.get(obj_id)
            if obj is None:
                problems.append(f"no inserted object called '{obj_id}'")
                continue
            ok, text = remove_entity(self.world, obj_id, obj["gz_kind"])
            if not ok:
                problems.append(f"Gazebo refused to remove '{obj_id}': {text[:200]}")
                continue
            del self.objects[obj_id]
            self.write_log("remove", obj)
        self.publish()
        res.success = not problems
        res.message = "; ".join(problems) if problems else f"removed {', '.join(ids) or 'nothing'}"
        self.get_logger().info(res.message)
        return res

    def write_log(self, action: str, obj: dict) -> None:
        size = obj["size"] or ["", "", ""]
        walk = obj["walk_to"] or ["", ""]
        self.log.writerow([f"{time.time():.3f}", action, obj["id"], obj["kind"], f"{obj['x']:.4f}",
                           f"{obj['y']:.4f}", f"{obj['yaw']:.4f}", *size, *walk])
        self.log_file.flush()

    def publish(self) -> None:
        public = [{k: v for k, v in o.items() if k != "gz_kind"} for o in self.objects.values()]
        self.pub.publish(String(data=json.dumps(public)))


def main() -> None:
    rclpy.init()
    node = ObjectsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

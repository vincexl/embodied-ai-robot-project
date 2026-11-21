#!/usr/bin/env python3
"""Insert and remove unexpected objects in the running Gazebo world (SM-7).

Claude-written, 2026-11-20.

Services    /sim/insert_object   sim_interfaces/srv/InsertObject
            /sim/remove_object   sim_interfaces/srv/RemoveObject
Publishes   /sim/objects         std_msgs/String (JSON, latched): every inserted object,
                                 [{"id", "kind", "x", "y", "yaw", "size": [sx, sy, sz] or null,
                                   "walk_to": [x, y] or null, "path": [[x, y], [x, y]] or null,
                                   "speed": m/s or null, "t_inserted": sim time}]
Writes      <run_dir>/objects.csv      t, id, x, y, radius_m: true position of every object
                                       in the world, 10 Hz, t = sim time (W6's schema)
            <run_dir>/objects_log.csv  t, t_wall, action, id, kind, x, y, yaw, sx, sy, sz,
                                       walk_to_x, walk_to_y: one row per insert/remove

Service types: W1's InsertObject/RemoveObject (contract 6.1: id, kind, x, y, yaw, size_x,
size_y, size_z, walk_to_x, walk_to_y; reply success, message), package sim_interfaces.
Objects are never added to the map or mission (they are "unexpected"). A box is a static
model; a standing person is a static model with two legs, torso and head; a walking person
is a Gazebo actor walking from (x, y) to (walk_to_x, walk_to_y) once and then standing there
(parameter person_loop:=true: back and forth, the earlier behaviour) at the ROS parameter
person_speed_mps (default 0.15 m/s, S4's walking speed; W8 2026-11-21; it was a fixed
0.4 m/s, and the frozen InsertObject.srv has no speed field). Its logged
position comes from the same script Gazebo plays (gz_util.walk_position), started at the
sim time the insert call returned (Gazebo starts it up to ~0.3 s earlier).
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

from gz_util import (PERSON_SPEED_DEFAULT, VALID_ID, box_sdf, valid_speed, remove_entity, spawn_sdf,
                     standing_person_sdf, walk_position, walking_person_sdf)

DEFAULT_BOX = (0.2, 0.2, 0.3)
MAX_SIZE = 3.0
PERSON_RADIUS = 0.2     # m: legs 0.18 m apart, 0.06 m radius each, plus margin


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
        self.declare_parameter("person_speed_mps", PERSON_SPEED_DEFAULT)
        # false (default): a walking person crosses once and then stands at walk_to (W8)
        self.declare_parameter("person_loop", False)
        self.world = str(self.get_parameter("world").value)
        run_dir = str(self.get_parameter("run_dir").value)
        os.makedirs(run_dir, exist_ok=True)
        self.log_file = open(os.path.join(run_dir, "objects_log.csv"), "w", newline="")
        self.log = csv.writer(self.log_file)
        self.log.writerow(["t", "t_wall", "action", "id", "kind", "x", "y", "yaw", "sx", "sy", "sz",
                           "walk_to_x", "walk_to_y"])
        # Appended to, not truncated: W6's runner may also write rows (same columns).
        truth_path = os.path.join(run_dir, "objects.csv")
        new = not os.path.exists(truth_path) or os.path.getsize(truth_path) == 0
        self.truth_file = open(truth_path, "a", newline="")
        self.truth = csv.writer(self.truth_file)
        if new:
            self.truth.writerow(["t", "id", "x", "y", "radius_m"])
        self.create_timer(0.1, self.log_truth)
        self.objects: dict[str, dict] = {}
        self.counter = {"box": 0, "person": 0}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, "/sim/objects", latched)
        self.create_service(InsertObject, "/sim/insert_object", self.on_insert)
        self.create_service(RemoveObject, "/sim/remove_object", self.on_remove)
        self.publish()
        self.get_logger().info(f"Object services ready for world '{self.world}'")

    def person_speed(self) -> float:
        """Walking speed for the next actor, read at insert time so `ros2 param set` works."""
        return valid_speed(float(self.get_parameter("person_speed_mps").value))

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
               "size": None, "walk_to": None, "path": None, "speed": None}
        if kind == "box":
            size = (req.size_x or DEFAULT_BOX[0], req.size_y or DEFAULT_BOX[1], req.size_z or DEFAULT_BOX[2])
            if not all(0.01 <= s <= MAX_SIZE for s in size):
                res.message = f"box size must be between 0.01 and {MAX_SIZE} m on each side"
                return res
            obj["size"] = list(size)
            sdf, gz_kind = box_sdf(obj_id, req.x, req.y, req.yaw, *size), "MODEL"
        elif is_standing(req.x, req.y, req.walk_to_x, req.walk_to_y):
            sdf, gz_kind = standing_person_sdf(obj_id, req.x, req.y, req.yaw), "MODEL"
        else:
            obj["walk_to"] = [req.walk_to_x, req.walk_to_y]
            obj["path"] = [[req.x, req.y], [req.walk_to_x, req.walk_to_y]]
            speed = self.person_speed()
            obj["speed"] = speed
            obj["t_inserted"] = self.now()      # the script starts here (delay_start), see gz_util
            obj["loop"] = bool(self.get_parameter("person_loop").value)
            sdf, gz_kind = walking_person_sdf(obj_id, req.x, req.y, req.walk_to_x, req.walk_to_y,
                                              speed, obj["t_inserted"], obj["loop"]), "ACTOR"
        ok, text = spawn_sdf(self.world, [sdf])
        if not ok:
            res.message = f"Gazebo refused to create '{obj_id}': {text[:200]}"
            return res
        obj["gz_kind"] = gz_kind
        obj.setdefault("t_inserted", self.now())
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

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def position(self, obj: dict, t: float) -> tuple[float, float]:
        if obj["path"] is None:
            return obj["x"], obj["y"]
        (x0, y0), (x1, y1) = obj["path"]
        return walk_position(t - obj["t_inserted"], x0, y0, x1, y1, obj["speed"], obj.get("loop", True))

    def log_truth(self) -> None:
        """10 Hz: the true position of every object now in the world."""
        if not self.objects:
            return
        t = self.now()
        for obj in self.objects.values():
            x, y = self.position(obj, t)
            radius = max(obj["size"][0], obj["size"][1]) / 2 if obj["size"] else PERSON_RADIUS
            self.truth.writerow([f"{t:.3f}", obj["id"], f"{x:.4f}", f"{y:.4f}", f"{radius:.4f}"])
        self.truth_file.flush()

    def write_log(self, action: str, obj: dict) -> None:
        size = obj["size"] or ["", "", ""]
        walk = obj["walk_to"] or ["", ""]
        self.log.writerow([f"{self.now():.3f}", f"{time.time():.3f}", action, obj["id"], obj["kind"],
                           f"{obj['x']:.4f}", f"{obj['y']:.4f}", f"{obj['yaw']:.4f}", *size, *walk])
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
        node.truth_file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

"""ROS 2 side of the web service: /job/state subscriber and the /sim object service clients.

Claude-written (2026-11-20), workstream W1.

The web service must start even where ROS is missing (unit tests, a laptop without ROS), so
every ROS import is inside RosBridge.start(). When something is missing, the bridge stays up
and every call returns a plain error message instead.

Service types (section 6.1 leaves the type open; W2 implements the servers). Proposed
definitions are in project/floorplan/interfaces/. Override the type names with environment
variables if W2 picks other ones:
    FLOORPLAN_INSERT_SRV  default sim_interfaces/srv/InsertObject
    FLOORPLAN_REMOVE_SRV  default sim_interfaces/srv/RemoveObject
"""
from __future__ import annotations

import json
import os
import threading
import time
from dataclasses import dataclass

INSERT_SERVICE = "/sim/insert_object"
REMOVE_SERVICE = "/sim/remove_object"
STATE_TOPIC = "/job/state"
CALL_TIMEOUT_S = 5.0
WAIT_SERVICE_S = 2.0


@dataclass
class CallResult:
    ok: bool
    message: str
    status: int = 200   # HTTP status the web layer should use


class RosBridge:
    def __init__(self) -> None:
        self.available = False
        self.reason = "ROS bridge not started"
        self.state: dict | None = None
        self.state_raw: str | None = None
        self.state_time: float | None = None
        self._lock = threading.Lock()
        self._node = None
        self._executor = None
        self._clients: dict[str, object] = {}
        self._srv_types: dict[str, object] = {}
        self._srv_errors: dict[str, str] = {}

    # ----- life cycle -----

    def start(self) -> None:
        try:
            import rclpy
            from rclpy.executors import MultiThreadedExecutor
            from std_msgs.msg import String
        except ImportError as exc:
            self.reason = f"rclpy is not available ({exc}); run the web service in the ROS 2 container"
            return
        try:
            if not rclpy.ok():
                rclpy.init()
            self._node = rclpy.create_node("floorplan_web")
            self._node.create_subscription(String, STATE_TOPIC, self._on_state, 10)
            for key, env, default, service in (
                    ("insert", "FLOORPLAN_INSERT_SRV", "sim_interfaces/srv/InsertObject", INSERT_SERVICE),
                    ("remove", "FLOORPLAN_REMOVE_SRV", "sim_interfaces/srv/RemoveObject", REMOVE_SERVICE)):
                self._make_client(key, os.environ.get(env, default), service)
            self._executor = MultiThreadedExecutor()
            self._executor.add_node(self._node)
            threading.Thread(target=self._executor.spin, daemon=True).start()
            self.available = True
            self.reason = ""
        except Exception as exc:  # noqa: BLE001 - report any ROS start-up failure to the page
            self.reason = f"ROS 2 start-up failed: {exc}"

    def _make_client(self, key: str, type_name: str, service: str) -> None:
        try:
            from rosidl_runtime_py.utilities import get_service
            srv_type = get_service(type_name)
        except (ImportError, ValueError, AttributeError, ModuleNotFoundError) as exc:
            self._srv_errors[key] = (f"service type {type_name} is not installed ({exc.__class__.__name__}); "
                                     f"the simulation workstream provides it with {service}")
            return
        self._srv_types[key] = srv_type
        self._clients[key] = self._node.create_client(srv_type, service)

    def shutdown(self) -> None:
        if self._executor:
            self._executor.shutdown()
        if self._node:
            self._node.destroy_node()

    # ----- /job/state -----

    def _on_state(self, msg) -> None:
        self.update_state(msg.data)

    def update_state(self, raw: str) -> None:
        """Store the latest /job/state message (also used by tests)."""
        try:
            parsed = json.loads(raw)
        except json.JSONDecodeError:
            parsed = {"unparsed": raw}
        with self._lock:
            self.state_raw, self.state, self.state_time = raw, parsed, time.time()

    def job_state(self) -> dict:
        with self._lock:
            age = None if self.state_time is None else round(time.time() - self.state_time, 2)
            return {"ros": self.available, "reason": self.reason, "topic": STATE_TOPIC,
                    "age_s": age, "state": self.state}

    # ----- /sim/insert_object and /sim/remove_object -----

    def insert_object(self, obj: dict) -> CallResult:
        return self._call("insert", INSERT_SERVICE, obj)

    def remove_object(self, obj_id: str) -> CallResult:
        return self._call("remove", REMOVE_SERVICE, {"id": obj_id})

    def _call(self, key: str, service: str, fields: dict) -> CallResult:
        if not self.available:
            return CallResult(False, f"Cannot reach {service}: {self.reason}.", 503)
        if key in self._srv_errors:
            return CallResult(False, f"Cannot call {service}: {self._srv_errors[key]}.", 503)
        client = self._clients[key]
        if not client.wait_for_service(timeout_sec=WAIT_SERVICE_S):
            return CallResult(False, f"Service {service} is not running. Start the simulation first.", 503)
        req = self._srv_types[key].Request()
        for name, value in fields.items():
            if hasattr(req, name):
                setattr(req, name, value)
        future = client.call_async(req)
        end = time.time() + CALL_TIMEOUT_S
        while not future.done() and time.time() < end:
            time.sleep(0.02)
        if not future.done():
            return CallResult(False, f"{service} did not answer within {CALL_TIMEOUT_S:.0f} s.", 504)
        resp = future.result()
        ok = bool(getattr(resp, "success", True))
        return CallResult(ok, str(getattr(resp, "message", "")), 200 if ok else 502)


class FakeBridge(RosBridge):
    """Stand-in for tests and for running the page without ROS: records calls, answers yes."""

    def __init__(self, ok: bool = True) -> None:
        super().__init__()
        self.available, self.reason, self.calls, self._ok = True, "", [], ok

    def start(self) -> None:
        pass

    def _call(self, key: str, service: str, fields: dict) -> CallResult:
        self.calls.append((service, dict(fields)))
        return CallResult(self._ok, "fake " + ("ok" if self._ok else "refused"), 200 if self._ok else 502)

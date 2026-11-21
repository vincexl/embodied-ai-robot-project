"""Tests for the web service (section 6.2): FP-1 upload, FP-8 page, FP-9 checksum on activate,
SM-7 object insert/remove forwarding, AG-7 job state.

Claude-written (2026-11-20), workstream W1. Uses FastAPI's TestClient and a fake ROS bridge;
the last tests use real rclpy when it is installed (ROS 2 container).
"""
from __future__ import annotations

import io
import json
import time

import pytest
from conftest import good_drawing

pytest.importorskip("fastapi")
from fastapi.testclient import TestClient  # noqa: E402

from floorplan.web.app import create_app  # noqa: E402
from floorplan.web.ros_bridge import FakeBridge, RosBridge  # noqa: E402

HTML = {"accept": "text/html"}


def dxf_bytes(tmp_path, drawing=None, name="up.dxf") -> bytes:
    return (drawing or good_drawing()).save(tmp_path / name).read_bytes()


@pytest.fixture
def client(tmp_path):
    bridge = FakeBridge()
    app = create_app(tmp_path / "maps", bridge)
    with TestClient(app) as c:
        c.bridge = bridge
        c.plans = tmp_path / "maps"
        yield c


def upload(client, data, filename="paper.dxf", **form):
    return client.post("/plans", files={"file": (filename, io.BytesIO(data), "application/dxf")}, data=form)


def test_index_page(client):
    r = client.get("/")
    assert r.status_code == 200 and "<form id=\"upload\"" in r.text
    assert client.get("/static/style.css").status_code == 200


def test_upload_convert_and_view(client, tmp_path):
    r = upload(client, dxf_bytes(tmp_path), name="paper_v1")
    assert r.status_code == 201, r.text
    body = r.json()
    assert body["ok"] and body["name"] == "paper_v1" and "mission.json" in body["files"]
    assert (client.plans / "paper_v1" / "mission.json").is_file()
    assert client.get("/plans").json()["plans"] == ["paper_v1"]

    info = client.get("/plans/paper_v1").json()
    assert info["sha256"] == body["sha256"] and [ln["id"] for ln in info["lines"]] == ["L1", "L2"]
    assert info["files"]["preview.png"] == "/plans/paper_v1/files/preview.png"

    page = client.get("/plans/paper_v1", headers=HTML)
    assert page.headers["content-type"].startswith("text/html")
    assert "preview.png" in page.text and "Start the simulation" in page.text and "L1" in page.text

    png = client.get("/plans/paper_v1/files/preview.png")
    assert png.status_code == 200 and png.content[:4] == b"\x89PNG"
    assert client.get("/plans/paper_v1/files/mission.json").json()["plan"] == "paper_v1"
    assert client.get("/plans/paper_v1/files/secret.txt").status_code == 404
    assert client.get("/plans/..%2F..%2Fetc").status_code == 404
    assert client.get("/plans/nothere").status_code == 404


def test_upload_name_from_filename(client, tmp_path):
    r = upload(client, dxf_bytes(tmp_path), filename="My Plan.DXF")
    assert r.status_code == 201 and r.json()["name"] == "My_Plan"


def test_upload_with_errors_keeps_nothing(client, tmp_path):
    d = good_drawing()
    d.doc.header["$INSUNITS"] = 0
    r = upload(client, dxf_bytes(tmp_path, d), name="nounits")
    assert r.status_code == 422
    assert r.json()["errors"][0]["code"] == "no_units"
    assert not (client.plans / "nounits").exists()


def test_upload_warnings_are_returned(client, tmp_path):
    d = good_drawing()
    d.line((0.46, 0.30), (0.9, 0.30), "C1")
    r = upload(client, dxf_bytes(tmp_path, d), name="warned")
    assert r.status_code == 201 and any(w["code"] == "close" for w in r.json()["warnings"])
    page = client.get("/plans/warned", headers=HTML).text
    assert "C1 passes" in page


def test_upload_refuses_dwg_and_bad_names(client, tmp_path):
    assert upload(client, b"AC1032....", filename="plan.dwg").status_code == 415
    assert upload(client, dxf_bytes(tmp_path), name="../evil").status_code == 422


def test_upload_name_conflict_and_overwrite(client, tmp_path):
    assert upload(client, dxf_bytes(tmp_path), name="p").status_code == 201
    assert upload(client, dxf_bytes(tmp_path), name="p").status_code == 409
    assert upload(client, dxf_bytes(tmp_path), name="p", overwrite="true").status_code == 201
    (client.plans / "handmade").mkdir()
    r = upload(client, dxf_bytes(tmp_path), name="handmade", overwrite="true")
    assert r.status_code == 409 and "not made by the converter" in r.json()["error"]


def test_activate_writes_active_plan(client, tmp_path):
    upload(client, dxf_bytes(tmp_path), name="p")
    r = client.post("/plans/p/activate?mode=real")
    assert r.status_code == 200
    rec = json.loads((client.plans / "active_plan.json").read_text())
    assert rec["name"] == "p" and rec["mode"] == "real" and rec["mission"].endswith("mission.json")
    assert client.get("/plans").json()["active"]["name"] == "p"
    assert client.get("/plans/p").json()["active"] is True
    assert client.post("/plans/p/activate?mode=moon").status_code == 422


def test_activate_refuses_a_changed_drawing(client, tmp_path):
    upload(client, dxf_bytes(tmp_path), filename="paper.dxf", name="p")
    with open(client.plans / "p" / "paper.dxf", "ab") as f:
        f.write(b"\n999\nedited by hand\n")
    r = client.post("/plans/p/activate")
    assert r.status_code == 409 and "checksum" in r.json()["detail"]


def test_sim_objects_are_forwarded(client):
    r = client.post("/sim/objects", json={"kind": "box", "x": 1.0, "y": 0.5, "yaw": 0.3, "size": [0.2, 0.3, 0.25]})
    assert r.status_code == 201, r.text
    oid = r.json()["id"]
    service, fields = client.bridge.calls[-1]
    assert service == "/sim/insert_object"
    assert fields == {"id": oid, "kind": "box", "x": 1.0, "y": 0.5, "yaw": 0.3,
                      "size_x": 0.2, "size_y": 0.3, "size_z": 0.25}
    r = client.post("/sim/objects", json={"kind": "person", "x": 0.5, "y": 0.5})
    assert r.status_code == 201 and client.bridge.calls[-1][1]["size_z"] == 1.7
    assert len(client.get("/sim/objects").json()["objects"]) == 2

    r = client.delete(f"/sim/objects/{oid}")
    assert r.status_code == 200 and client.bridge.calls[-1] == ("/sim/remove_object", {"id": oid})
    assert client.delete(f"/sim/objects/{oid}").status_code == 404


def test_sim_object_validation(client, tmp_path):
    assert client.post("/sim/objects", json={"kind": "cat", "x": 1, "y": 1}).status_code == 422
    assert client.post("/sim/objects", json={"kind": "box", "x": 1, "y": 1, "size": [0, 1, 1]}).status_code == 422
    upload(client, dxf_bytes(tmp_path), name="p")
    client.post("/plans/p/activate")
    r = client.post("/sim/objects", json={"kind": "box", "x": 5.0, "y": 0.5})
    assert r.status_code == 422 and "outside" in r.json()["error"]


def test_sim_object_refused_by_simulation(tmp_path):
    with TestClient(create_app(tmp_path / "maps", FakeBridge(ok=False))) as c:
        r = c.post("/sim/objects", json={"kind": "box", "x": 1, "y": 1})
        assert r.status_code == 502 and c.get("/sim/objects").json()["objects"] == []


def test_without_ros_gives_a_clear_error(tmp_path):
    bridge = RosBridge()
    bridge.start = lambda: None            # behave as if rclpy were missing
    bridge.reason = "rclpy is not available"
    with TestClient(create_app(tmp_path / "maps", bridge)) as c:
        r = c.post("/sim/objects", json={"kind": "box", "x": 1, "y": 1})
        assert r.status_code == 503 and "rclpy is not available" in r.json()["error"]
        j = c.get("/job").json()
        assert j["ros"] is False and j["state"] is None


def test_job_state(client):
    page = client.get("/job", headers=HTML)
    assert page.status_code == 200 and "/job?format=json" in page.text and "terminal" in page.text
    assert client.get("/job").json()["state"] is None
    client.bridge.update_state(json.dumps({"plan": "p", "current_line": "L2", "pose": [1, 2, 0]}))
    j = client.get("/job?format=json").json()
    assert j["state"]["current_line"] == "L2" and j["age_s"] >= 0


# ----- real rclpy (runs in the ROS 2 container) -----

def test_real_ros_bridge_job_state_and_missing_service_type(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    from std_msgs.msg import String
    bridge = RosBridge()
    with TestClient(create_app(tmp_path / "maps", bridge)) as c:
        assert bridge.available, bridge.reason
        pub_node = rclpy.create_node("test_job_state_pub")
        pub = pub_node.create_publisher(String, "/job/state", 10)
        deadline = time.time() + 10
        while time.time() < deadline and bridge.state is None:
            pub.publish(String(data=json.dumps({"current_line": "L3"})))
            time.sleep(0.2)
        pub_node.destroy_node()
        assert c.get("/job").json()["state"] == {"current_line": "L3"}
        r = c.post("/sim/objects", json={"kind": "box", "x": 1, "y": 1})
        assert r.status_code == 503
        assert "sim_interfaces/srv/InsertObject" in r.json()["error"] or "not running" in r.json()["error"]

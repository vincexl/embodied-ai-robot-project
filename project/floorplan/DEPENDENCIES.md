# project/floorplan dependencies

Claude-written (2026-11-20), workstream W1. For W2 (root Dockerfile and docker-compose.yml).

## Missing from rosa-ws-ros2:latest

| Package | Kind | Version tested | Why |
|---|---|---|---|
| `fastapi` | pip | 0.162.5 | the web service (section 6.2) |

Proposed Dockerfile line: `RUN pip3 install --no-cache-dir fastapi==0.162.5`

## Already in the image (used as is)

ezdxf 1.4.4, numpy 2.2.6, Pillow 12.3.0, uvicorn 0.54.0, python-multipart 0.0.32,
httpx 0.28.1 (TestClient), PyYAML, pytest 6.2.5, rclpy (Humble).

Note: anyio's pytest plugin needs a newer pytest than 6.2.5; `project/floorplan/pytest.ini`
disables it (`-p no:anyio`). Anyone running pytest over a tree that imports FastAPI needs the
same flag.

## Compose

- Publish port 8080 for the web service (`ports: ["8080:8080"]` on the bridge network).
- Command: `bash -lc "cd /workspace/project && python3 -m floorplan.web --plans-dir /workspace/maps"`.
- The service needs the simulation's `sim_interfaces` package (InsertObject/RemoveObject, see
  `interfaces/`) on its path to insert objects; without it, those endpoints answer 503.

## Tested without being in the ROS image

Gazebo load test uses `module-6-gazebo-sim-gazebo:latest` (`ign gazebo`, Fortress).

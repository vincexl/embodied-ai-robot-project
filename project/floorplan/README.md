# project/floorplan: floor plan to job folder, and the web service

Claude-written (2026-11-20), workstream W1. Requirements FP-1 to FP-9, AG-7 (page side),
sections 6.2 and 6.3 of `project/docs/REQUIREMENTS.md`.

## Convert a drawing (command line)

Inside the ROS 2 container, from `/workspace/project`:

```bash
python3 -m floorplan.convert ../maps/paper_test/paper_test.dxf --out ../maps/paper_test/
python3 -m floorplan.convert plan.dxf --out ../maps/my_plan/ --name my_plan_v2   # name defaults to the folder
python3 -m floorplan.convert plan.dxf --out /tmp/x --check                       # validate only
```

Exit code 0 = converted, 1 = the drawing has errors (nothing written), 2 = bad arguments.
The job folder holds: a copy of the DXF, `mission.json`, `map.pgm` + `map.yaml`, `world.sdf`,
`preview.png`, `report.json` (errors, warnings, files, checksum) and, if the drawing has
reference marks, `reference_marks.json`.

### From AutoCAD

Only DXF is read. To bring a drawing in from AutoCAD, save it into its job folder with
`SAVEAS`, file type "AutoCAD 2018 DXF (*.dxf)", and convert it in place:

```bash
python3 -m floorplan.convert ../maps/production_floor/production_floor.dxf --out ../maps/production_floor/
```

`maps/production_floor/production_floor.dwg` is the same drawing as an AutoCAD file. Checked on
2026-11-30 with AutoCAD 2026: the DXF exported from that DWG converts to the same lines, boxes,
dock and map as the generated drawing. Line ids and box heights survive the round trip, and
only the checksum differs.

## Layer convention (FP-3)

| Layer | Meaning | Entities |
|---|---|---|
| `PLANNED_MARKING` | lines to draw; id = XDATA `LINEMARK` tag, else L1, L2, ... in drawing order | LINE, LWPOLYLINE/POLYLINE with straight segments (a polyline is one line with several segments) |
| `WALLS` | obstacles, 0.5 m tall in the world | LINE, polylines, CIRCLE |
| `EQUIPMENT` | obstacles and lidar landmarks (the taped boxes); 0.3 m unless XDATA `OBJHEIGHT` (real, drawing units) | same |
| `COLUMNS` | landmarks, also obstacles, 0.5 m | same |
| `ROBOT_START` | dock: CIRCLE = position, LINE from it = heading | |
| `BOUNDARY` (new, optional) | closed polyline: the area the robot must not leave (SF-7), e.g. the paper sheet. Not an obstacle. Without it the area is the walls' extent. | closed LWPOLYLINE |
| `REFERENCE_MARKS` (new, optional) | ground-truth marks for measuring drawn lines (section 4), tagged R1.. | POINT or CIRCLE |

Units come from `$INSUNITS` (mm, cm or m; anything else is refused). DXF R2000 or later.
Block references are expanded. Other layers are ignored.

## Checks (FP-4)

Errors (no conversion): no units / unsupported units, DXF older than R2000, not a DXF, no
`PLANNED_MARKING` layer or no lines on it, duplicate line ids, line shorter than 5 cm, line
crossing or inside an obstacle, line closer than the robot's half-width (0.10 m) to an
obstacle or to the area edge, line outside the area, no dock, dock inside an obstacle or
outside the area.

Warnings: missing `WALLS`/`EQUIPMENT`/`COLUMNS`/`ROBOT_START` layer, no landmarks, no area
outline, untagged line, unsupported entity (arcs, splines, bulged polylines on
`PLANNED_MARKING`), line within 0.15 m of an obstacle or the edge, obstacle lower than 0.15 m
(the lidar beam is at 0.127 m), and RW-2: from some point of a line a simulated 720-bin lidar
(0.141 m ahead of the pen, either direction) sees fewer than 3 landmark faces or only parallel ones.

## Outputs

- `map.pgm`/`map.yaml`: 1 cm cells, `origin` snapped to a whole cell, so the map frame is the
  drawing frame (FP-7). 0 occupied, 254 free inside the area, 205 unknown outside.
- `world.sdf`: SDF 1.8 for Gazebo Fortress, same plugins as module 6. Rectangles become boxes,
  circles cylinders, other outlines and walls thin (1 cm) boxes per segment. The drawing area
  is a visual-only white sheet 0.2 mm thick: draw pen traces above z = 0.0005 m. The robot is
  not in the file; spawn it at `mission.json` `dock`.
- `mission.json`: exactly section 6.3. Inside that schema: units are always `m`; a closed
  marking polyline repeats its first point; an obstacle with a 2-point `polygon` is a wall
  segment (open polylines are split, ids `<id>_s1`, `_s2`, ...); `COLUMNS` appear both in
  `landmarks` and `obstacles`; `bounds` is the box around the area.
- Load it with `floorplan.mission`:

```python
import sys; sys.path.insert(0, "/workspace/project")
from floorplan.mission import load_mission
m = load_mission("/workspace/maps/paper_test/mission.json")
m.line("L1").start, m.dock.heading_rad, m.in_bounds(x, y, margin=0.1)
for o in m.obstacles: o.edges()        # handles 2-point segments
```

## Web service (section 6.2)

```bash
cd /workspace/project && python3 -m floorplan.web --plans-dir /workspace/maps --port 8080
python3 -m floorplan.web --plans-dir /tmp/plans --no-ros     # fake simulation, no ROS
```

Needs FastAPI (see `DEPENDENCIES.md`) and, for `docker run`, `-p 8080:8080`.

| Endpoint | Does |
|---|---|
| `GET /` | upload form, plan list, simulation objects |
| `GET /plans` | JSON list and the active plan |
| `POST /plans` | multipart `file` (.dxf), optional `name`, `overwrite=true`; 201 / 422 errors / 409 / 415 |
| `GET /plans/<name>` | preview, warnings, lines, files (HTML for a browser, else JSON) |
| `GET /plans/<name>/files/<file>` | a file of the job folder |
| `POST /plans/<name>/activate?mode=sim\|real` | re-checks the DXF checksum, writes `<plans dir>/active_plan.json` `{name, mode, sha256, mission, world, map_yaml, activated_at}` |
| `GET/POST /sim/objects`, `DELETE /sim/objects/<id>` | forward to `/sim/insert_object` / `/sim/remove_object` |
| `GET /job` | live `/job/state` (page polls `/job?format=json` once a second) |

Approvals stay in the agent terminal (D4); the job page shows state only.

### Simulation object services (for W2)

Proposed types in `interfaces/` (`InsertObject.srv`, `RemoveObject.srv`), default type names
`sim_interfaces/srv/InsertObject` and `sim_interfaces/srv/RemoveObject` (override with
`FLOORPLAN_INSERT_SRV` / `FLOORPLAN_REMOVE_SRV`). Request fields sent: `id` (string, e.g.
`obj3`), `kind` (`box`|`person`), `x`, `y` (m, map frame), `yaw` (rad), `size_x`, `size_y`,
`size_z` (m; defaults box 0.3^3, person 0.5 x 0.5 x 1.7). Response: `success`, `message`.
If the type is not installed or the service is not running, the endpoint answers 503 with
that reason.

### /job/state (for W5)

Any JSON. The page shows these keys if present: `plan`, `state`, `current_line`, `pose`,
`last_object_event`, `last_event`, `mode`, and a table for `lines: [{id, status, ...}]`.
The raw message is always shown.

## Tests

```bash
cd /workspace/project/floorplan && python3 -m pytest -q          # ~75 tests, ~10 s
bash tests/gazebo_load.sh <world.sdf>...                          # in module-6-gazebo-sim-gazebo
```

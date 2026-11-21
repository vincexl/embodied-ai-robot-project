"""FastAPI web service for floor plans, simulation objects and the live job state (section 6.2).

Claude-written (2026-11-20), workstream W1. FP-1, FP-8, FP-9, AG-7 (page side), SM-7 (page side).

Endpoints (plain HTML pages, no build step; JSON unless the browser asks for HTML):
  GET    /                          upload form, plan list, sim objects, link to the job page
  GET    /plans                     list of converted plans (JSON)
  POST   /plans                     upload a DXF (multipart: file, optional name, overwrite)
                                    201 converted; 422 drawing has errors (nothing kept);
                                    409 name taken; 415 not a .dxf
  GET    /plans/{name}              preview, warnings, files (HTML page or JSON)
  GET    /plans/{name}/files/{f}    one file of the job folder (preview.png, mission.json, ...)
  POST   /plans/{name}/activate     make it the active plan; ?mode=sim (start the simulation with
                                    it) or ?mode=real. Writes <plans dir>/active_plan.json
  GET    /sim/objects               objects inserted through this service
  POST   /sim/objects               JSON {kind: box|person, x, y, yaw, size: [sx, sy, sz]}
                                    -> ROS service /sim/insert_object
  DELETE /sim/objects/{id}          -> ROS service /sim/remove_object
  GET    /job                       live job state from /job/state (HTML page polls ?format=json)

Approvals are not here (decision D4): the operator approves lines in the agent terminal.
"""
from __future__ import annotations

import json
import math
import shutil
import tempfile
import threading
from contextlib import asynccontextmanager
from datetime import datetime, timezone
from html import escape
from pathlib import Path
from typing import Literal

from fastapi import FastAPI, File, Form, HTTPException, Request, UploadFile
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from ..convert import NAME_RE, convert, sha256_file
from ..mission import MissionError, load_mission
from .ros_bridge import RosBridge

STATIC = Path(__file__).resolve().parent / "static"
MAX_UPLOAD_BYTES = 50 * 1024 * 1024
ACTIVE_FILE = "active_plan.json"
DEFAULT_SIZE = {"box": [0.3, 0.3, 0.3], "person": [0.5, 0.5, 1.7]}


class SimObjectIn(BaseModel):
    kind: Literal["box", "person"]
    x: float = Field(description="m, drawing (map) frame")
    y: float = Field(description="m, drawing (map) frame")
    yaw: float = Field(0.0, description="rad")
    size: list[float] | None = Field(None, description="[sx, sy, sz] m; box footprint and height, "
                                     "person: footprint and height")


def _wants_html(request: Request) -> bool:
    if request.query_params.get("format") == "json":
        return False
    return "text/html" in request.headers.get("accept", "")


def _check_name(name: str) -> None:
    if not NAME_RE.match(name):
        raise HTTPException(404, f"no plan named {name!r}")


def create_app(plans_dir: str | Path, bridge: RosBridge | None = None) -> FastAPI:
    plans = Path(plans_dir)
    plans.mkdir(parents=True, exist_ok=True)
    bridge = bridge or RosBridge()
    objects: dict[str, dict] = {}
    counter = {"n": 0}
    lock = threading.Lock()

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        bridge.start()       # ROS starts with the server and stops with it
        yield
        bridge.shutdown()

    app = FastAPI(title="Line-marking robot: floor plans", lifespan=lifespan)
    app.state.bridge = bridge
    app.state.plans_dir = plans
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    # ----- helpers that need plans_dir -----

    def plan_dir(name: str) -> Path:
        _check_name(name)
        d = plans / name
        if not (d / "report.json").is_file():
            raise HTTPException(404, f"no converted plan named {name!r}")
        return d

    def active() -> dict | None:
        f = plans / ACTIVE_FILE
        return json.loads(f.read_text(encoding="utf-8")) if f.is_file() else None

    def plan_info(name: str) -> dict:
        d = plan_dir(name)
        report = json.loads((d / "report.json").read_text(encoding="utf-8"))
        info = {"name": name, "sha256": report["sha256"], "source": report.get("source"),
                "warnings": [w["message"] for w in report.get("warnings", [])],
                "files": {f: f"/plans/{name}/files/{f}" for f in report.get("files", [])},
                "active": (active() or {}).get("name") == name}
        try:
            m = load_mission(d / "mission.json")
            info["lines"] = [{"id": ln.id, "length_m": round(ln.length_m, 3), "start": ln.start, "end": ln.end}
                             for ln in m.lines]
            info["bounds"] = m.bounds
            info["dock"] = m.dock.__dict__
        except (OSError, MissionError) as exc:
            info["mission_error"] = str(exc)
        return info

    # ----- pages -----

    @app.get("/", response_class=HTMLResponse)
    def index() -> str:
        return (STATIC / "index.html").read_text(encoding="utf-8")

    @app.get("/plans")
    def list_plans() -> dict:
        names = sorted(p.name for p in plans.iterdir()
                       if p.is_dir() and (p / "report.json").is_file() and NAME_RE.match(p.name))
        return {"plans": names, "active": active()}

    @app.post("/plans", status_code=201)
    async def upload(file: UploadFile = File(...), name: str | None = Form(None),
                     overwrite: bool = Form(False)):
        filename = Path(file.filename or "").name
        if not filename.lower().endswith(".dxf"):
            return JSONResponse({"ok": False, "error": "Only DXF files are accepted (decision D2). In "
                                 "AutoCAD use Save As > DXF."}, status_code=415)
        data = await file.read(MAX_UPLOAD_BYTES + 1)
        if len(data) > MAX_UPLOAD_BYTES:
            return JSONResponse({"ok": False, "error": "The file is larger than 50 MB."}, status_code=413)
        stem = "".join(c if c.isalnum() or c in "_-" else "_" for c in Path(filename).stem) or "plan"
        name = name or stem
        if not NAME_RE.match(name):
            return JSONResponse({"ok": False, "error": f"Plan name {name!r} must be letters, digits, "
                                 "'_' or '-'."}, status_code=422)
        target = plans / name
        if target.exists() and (not overwrite or not (target / "report.json").is_file()):
            why = ("was not made by the converter" if not (target / "report.json").is_file()
                   else "already exists; send overwrite=true to replace it")
            return JSONResponse({"ok": False, "error": f"Folder {name} {why}."}, status_code=409)
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / f"{stem}.dxf"
            src.write_bytes(data)
            result = convert(src, target, name)
        body = result.as_dict()
        body["out_dir"] = f"/plans/{name}" if result.ok else ""
        return JSONResponse(body, status_code=201 if result.ok else 422)

    @app.get("/plans/{name}")
    def get_plan(name: str, request: Request):
        info = plan_info(name)
        if _wants_html(request):
            return HTMLResponse(_plan_page(info))
        return info

    @app.get("/plans/{name}/files/{filename}")
    def get_file(name: str, filename: str):
        d = plan_dir(name)
        report = json.loads((d / "report.json").read_text(encoding="utf-8"))
        if filename not in report.get("files", []):
            raise HTTPException(404, f"{filename} is not a file of plan {name}")
        return FileResponse(d / filename)

    @app.post("/plans/{name}/activate")
    def activate(name: str, mode: Literal["sim", "real"] = "sim") -> dict:
        d = plan_dir(name)
        report = json.loads((d / "report.json").read_text(encoding="utf-8"))
        src = d / report["source"]
        if not src.is_file() or sha256_file(src) != report["sha256"]:
            raise HTTPException(409, f"The drawing in {name} no longer matches its checksum; upload it again.")
        record = {"name": name, "mode": mode, "sha256": report["sha256"],
                  "mission": str((d / "mission.json").resolve()), "world": str((d / "world.sdf").resolve()),
                  "map_yaml": str((d / "map.yaml").resolve()),
                  "activated_at": datetime.now(timezone.utc).isoformat(timespec="seconds")}
        (plans / ACTIVE_FILE).write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
        return record

    # ----- simulation objects (SM-7) -----

    @app.get("/sim/objects")
    def list_objects() -> dict:
        return {"objects": list(objects.values())}

    @app.post("/sim/objects", status_code=201)
    def insert_object(obj: SimObjectIn):
        size = obj.size or DEFAULT_SIZE[obj.kind]
        if len(size) == 1:
            size = size * 3
        if len(size) != 3 or any(not (0 < s <= 5) or math.isnan(s) for s in size):
            return JSONResponse({"ok": False, "error": "size must be 1 or 3 values between 0 and 5 m"},
                                status_code=422)
        act = active()
        if act:
            try:
                m = load_mission(act["mission"])
                if not m.in_bounds(obj.x, obj.y):
                    return JSONResponse({"ok": False, "error": f"({obj.x}, {obj.y}) is outside the active "
                                         f"plan's area {m.bounds}."}, status_code=422)
            except (OSError, MissionError):
                pass  # no usable active plan: let the simulation decide
        with lock:
            counter["n"] += 1
            oid = f"obj{counter['n']}"
        fields = {"id": oid, "kind": obj.kind, "x": obj.x, "y": obj.y, "yaw": obj.yaw,
                  "size_x": size[0], "size_y": size[1], "size_z": size[2]}
        res = bridge.insert_object(fields)
        if not res.ok:
            return JSONResponse({"ok": False, "id": oid, "error": res.message}, status_code=res.status)
        record = {"id": oid, "kind": obj.kind, "x": obj.x, "y": obj.y, "yaw": obj.yaw, "size": size,
                  "message": res.message}
        objects[oid] = record
        return {"ok": True, **record}

    @app.delete("/sim/objects/{obj_id}")
    def remove_object(obj_id: str):
        if obj_id not in objects:
            return JSONResponse({"ok": False, "error": f"no object {obj_id!r} was inserted through this page"},
                                status_code=404)
        res = bridge.remove_object(obj_id)
        if not res.ok:
            return JSONResponse({"ok": False, "id": obj_id, "error": res.message}, status_code=res.status)
        objects.pop(obj_id)
        return {"ok": True, "id": obj_id, "message": res.message}

    # ----- job state (AG-7) -----

    @app.get("/job")
    def job(request: Request):
        if _wants_html(request):
            return HTMLResponse((STATIC / "job.html").read_text(encoding="utf-8"))
        return {**bridge.job_state(), "active_plan": active()}

    return app


def _plan_page(info: dict) -> str:
    name = escape(info["name"])
    warn = "".join(f"<li>{escape(w)}</li>" for w in info["warnings"]) or "<li>none</li>"
    files = "".join(f'<li><a href="{escape(u)}">{escape(f)}</a></li>' for f, u in info["files"].items())
    lines = "".join(f"<tr><td>{escape(ln['id'])}</td><td>{ln['length_m']:.3f}</td>"
                    f"<td>({ln['start'][0]:.3f}, {ln['start'][1]:.3f})</td>"
                    f"<td>({ln['end'][0]:.3f}, {ln['end'][1]:.3f})</td></tr>" for ln in info.get("lines", []))
    active = " (active plan)" if info["active"] else ""
    return f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Plan {name}</title>
<link rel="stylesheet" href="/static/style.css"></head><body>
<p><a href="/">All plans</a> | <a href="/job">Job state</a></p>
<h1>Plan {name}{active}</h1>
<p>sha256 <code>{escape(info['sha256'])}</code>, source {escape(str(info.get('source')))}</p>
<p><button onclick="act('sim')">Start the simulation with this plan</button>
<button onclick="act('real')">Make it the active plan for the real robot</button>
<span id="msg"></span></p>
<img class="preview" src="/plans/{name}/files/preview.png" alt="preview of {name}">
<h2>Warnings</h2><ul>{warn}</ul>
<h2>Lines (meters, drawing frame)</h2>
<table><tr><th>id</th><th>length</th><th>start</th><th>end</th></tr>{lines}</table>
<h2>Files</h2><ul>{files}</ul>
<script>
async function act(mode) {{
  const r = await fetch('/plans/{name}/activate?mode=' + mode, {{method: 'POST'}});
  const j = await r.json();
  document.getElementById('msg').textContent = r.ok ? 'active (' + j.mode + ') at ' + j.activated_at
                                                     : 'failed: ' + (j.detail || JSON.stringify(j));
}}
</script></body></html>"""

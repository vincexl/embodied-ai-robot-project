"""Convert one floor-plan DXF into one job folder (FP-6, FP-9). Also the command-line entry point.

Claude-written (2026-11-20), workstream W1.

Usage (inside the ROS 2 container, from /workspace/project or with PYTHONPATH=/workspace/project):
    python3 -m floorplan.convert ../maps/paper_test/paper_test.dxf --out ../maps/paper_test/
    python3 -m floorplan.convert plan.dxf --out ../maps/my_plan/ --name my_plan_v2

Job folder contents:
    <name>.dxf               copy of the source drawing (unless it is already there)
    mission.json             section 6.3; sha256 is the DXF's checksum
    map.pgm, map.yaml        1 cm occupancy grid, origin = drawing frame
    world.sdf                Gazebo Fortress world
    preview.png              plan with line ids
    report.json              errors, warnings, converter version, file list
    reference_marks.json     only if the drawing has a REFERENCE_MARKS layer

A drawing with errors writes nothing; the errors are returned (and printed by the CLI).
Exit code: 0 converted, 1 errors in the drawing, 2 bad arguments.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import shutil
import sys
from dataclasses import dataclass, field
from pathlib import Path

from . import VERSION
from .dxf_reader import LAYER_COLUMNS, ParsedPlan, read_dxf
from .geometry import bbox, path_length, segments_of
from .mission import Dock, Landmark, Line, Mission, Obstacle, save_mission
from .preview import render_preview
from .raster import build_grid
from .validate import plan_bounds, validate
from .world import build_world

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_\-]{0,63}$")


@dataclass
class ConversionResult:
    ok: bool
    name: str
    sha256: str
    errors: list[dict] = field(default_factory=list)
    warnings: list[dict] = field(default_factory=list)
    files: list[str] = field(default_factory=list)
    out_dir: str = ""

    def as_dict(self) -> dict:
        return {"ok": self.ok, "name": self.name, "sha256": self.sha256, "errors": self.errors,
                "warnings": self.warnings, "files": self.files, "out_dir": self.out_dir}


def sha256_file(path: str | Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def build_mission(plan: ParsedPlan, name: str, sha: str) -> Mission:
    ring, _ = plan_bounds(plan)
    x0, y0, x1, y1 = bbox(ring)
    lines = [Line(ln.id, tuple(ln.points), path_length(ln.points)) for ln in plan.lines]
    obstacles: list[Obstacle] = []
    for sh in plan.shapes:
        if sh.kind in ("polygon", "circle"):
            obstacles.append(Obstacle(sh.id, sh.layer, tuple(sh.points), sh.height_m))
            continue
        segs = segments_of(sh.points, closed=False)  # open polylines become 2-point segments
        for k, (a, b) in enumerate(segs, start=1):
            oid = sh.id if len(segs) == 1 else f"{sh.id}_s{k}"
            obstacles.append(Obstacle(oid, sh.layer, (a, b), sh.height_m))
    landmarks = [Landmark(sh.id, tuple(sh.points)) for sh in plan.shapes if sh.layer == LAYER_COLUMNS]
    d = plan.dock
    return Mission(plan=name, sha256=sha, units="m", bounds=((x0, y0), (x1, y1)),
                   dock=Dock(d.x, d.y, d.heading_deg), lines=lines, obstacles=obstacles,
                   landmarks=landmarks, warnings=[w.message for w in plan.warnings])


def check_report(dxf_path: str | Path) -> tuple[ParsedPlan, str]:
    """Read and validate without writing anything. Returns the plan and the file's sha256."""
    plan = read_dxf(str(dxf_path))
    validate(plan)
    sha = sha256_file(dxf_path) if Path(dxf_path).is_file() else ""
    return plan, sha


def convert(dxf_path: str | Path, out_dir: str | Path, name: str | None = None) -> ConversionResult:
    dxf_path, out = Path(dxf_path), Path(out_dir)
    name = name or out.resolve().name or dxf_path.stem
    plan, sha = check_report(dxf_path)
    result = ConversionResult(ok=False, name=name, sha256=sha,
                              errors=[i.as_dict() for i in plan.errors],
                              warnings=[i.as_dict() for i in plan.warnings], out_dir=str(out))
    if not NAME_RE.match(name):
        result.errors.append({"level": "error", "code": "bad_name", "message":
                              f"Plan name {name!r} must be letters, digits, '_' or '-' (up to 64)."})
    if result.errors:
        return result

    out.mkdir(parents=True, exist_ok=True)
    files = []
    src_copy = out / f"{dxf_path.stem}.dxf"
    if not src_copy.exists() or not src_copy.samefile(dxf_path):
        shutil.copyfile(dxf_path, src_copy)
    files.append(src_copy.name)

    mission = build_mission(plan, name, sha)
    save_mission(mission, out / "mission.json")
    files.append("mission.json")

    ring, bounds_source = plan_bounds(plan)
    closed = [sh.points for sh in plan.shapes if sh.kind in ("polygon", "circle")]
    open_segs = [s for sh in plan.shapes if sh.kind == "polyline" for s in segments_of(sh.points, False)]
    closed_edges = [s for sh in plan.shapes if sh.kind in ("polygon", "circle")
                    for s in segments_of(sh.points, True)]
    files += build_grid(ring, closed, open_segs + closed_edges).save(out)

    (out / "world.sdf").write_text(build_world(plan, ring, name, sha, dxf_path.name), encoding="utf-8")
    files.append("world.sdf")
    render_preview(plan, ring, name, out / "preview.png")
    files.append("preview.png")

    if plan.ref_marks:
        refs = {"plan": name, "sha256": sha, "units": "m",
                "marks": [{"id": m.id, "x": round(m.x, 4), "y": round(m.y, 4)} for m in plan.ref_marks]}
        (out / "reference_marks.json").write_text(json.dumps(refs, indent=2) + "\n", encoding="utf-8")
        files.append("reference_marks.json")

    files.append("report.json")
    report = {"plan": name, "sha256": sha, "source": dxf_path.name, "converter_version": VERSION,
              "drawing_units": plan.units, "dxf_version": plan.dxf_version, "bounds_source": bounds_source,
              "errors": result.errors, "warnings": result.warnings, "files": files}
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    result.ok, result.files = True, files
    return result


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m floorplan.convert",
                                 description="Convert a floor-plan DXF into a job folder.")
    ap.add_argument("dxf", help="input drawing (.dxf, R2000 or later, $INSUNITS set)")
    ap.add_argument("--out", required=True, help="job folder to write, e.g. maps/paper_test/")
    ap.add_argument("--name", help="plan name in mission.json (default: the folder name)")
    ap.add_argument("--check", action="store_true", help="validate only, write nothing")
    args = ap.parse_args(argv)
    if not Path(args.dxf).is_file():
        print(f"error: {args.dxf} not found", file=sys.stderr)
        return 2
    if args.check:
        plan, sha = check_report(args.dxf)
        res = ConversionResult(ok=not plan.errors, name=args.name or "", sha256=sha,
                               errors=[i.as_dict() for i in plan.errors],
                               warnings=[i.as_dict() for i in plan.warnings])
    else:
        res = convert(args.dxf, args.out, args.name)
    for e in res.errors:
        print(f"ERROR   {e['message']}")
    for w in res.warnings:
        print(f"warning {w['message']}")
    if res.ok:
        print(f"ok: {res.name} sha256={res.sha256[:12]}... -> {res.out_dir or '(check only)'}: {', '.join(res.files)}")
        return 0
    print(f"not converted: {len(res.errors)} error(s)")
    return 1


if __name__ == "__main__":
    sys.exit(main())

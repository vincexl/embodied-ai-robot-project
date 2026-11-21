"""Render a job folder's floor plan as a PNG to look at or print: sheet, boxes, lines, marks, dock.

Claude-written, 2026-11-21. Reads <job folder>/mission.json and reference_marks.json (the
converter's outputs), so the picture is exactly what the robot plans from. In the container:
    python3 /workspace/maps/plot_plan.py /workspace/maps/paper_test
    python3 /workspace/maps/plot_plan.py /workspace/maps/production_floor --scale 10 \
        --title "Production floor section"
    ... --trials /workspace/project/experiments/real_world/data/object_trials.csv
Writes <job folder>/<plan>_plot.png (or --out).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

# Robot outline in base_link (cad_offsets.yaml footprint) and the pen tip, for the dock picture
FOOTPRINT = [(-0.0814, -0.0774), (0.1296, -0.0774), (0.1296, -0.0301), (0.1794, -0.0301),
             (0.1794, 0.0124), (0.1296, 0.0124), (0.1296, 0.0774), (-0.0814, 0.0774)]
PEN_X = 0.1635
LINE_COLORS = {"W": "#1f4e79", "C": "#2e75b6", "Z": "#b45309", "S": "#7c3aed", "L": "#1f4e79"}


def place(pts, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def main() -> None:
    ap = argparse.ArgumentParser(description="Plot a floor plan job folder")
    ap.add_argument("job", type=Path)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--scale", type=float, default=None, help="drawing scale 1:N, adds full-scale labels")
    ap.add_argument("--title", default=None)
    ap.add_argument("--trials", type=Path, default=None, help="object_trials.csv to overlay")
    ap.add_argument("--names", default="", help='box names, e.g. "M1=CNC mill,M2=CNC lathe"')
    a = ap.parse_args()
    names = dict(kv.split("=", 1) for kv in a.names.split(",") if "=" in kv)

    m = json.loads((a.job / "mission.json").read_text())
    marks_path = a.job / "reference_marks.json"
    marks = json.loads(marks_path.read_text())["marks"] if marks_path.exists() else []
    (x0, y0), (x1, y1) = m["bounds"]
    w, h = x1 - x0, y1 - y0

    fig, ax = plt.subplots(figsize=(13, 13 * h / w + 1.2))
    ax.add_patch(plt.Rectangle((x0, y0), w, h, fill=True, fc="#fbfaf7", ec="#333", lw=1.5))
    for gx in [x0 + 0.1 * k for k in range(int(w / 0.1) + 1)]:
        ax.plot([gx, gx], [y0, y1], color="#e6e6e6", lw=0.5, zorder=0)
    for gy in [y0 + 0.1 * k for k in range(int(h / 0.1) + 1)]:
        ax.plot([x0, x1], [gy, gy], color="#e6e6e6", lw=0.5, zorder=0)

    for ob in m["obstacles"]:
        poly = ob["polygon"]
        ax.add_patch(Polygon(poly, closed=True, fc="#d9c7a8", ec="#7a6a50", lw=1.2, zorder=2))
        cx = sum(p[0] for p in poly[:4]) / 4
        cy = sum(p[1] for p in poly[:4]) / 4
        name = f" {names[ob['id']]}" if ob["id"] in names else ""
        label = f"{ob['id']}{name}\n{ob.get('height_m', 0) * 1000:.0f} mm tall"
        ax.text(cx, cy, label, ha="center", va="center", fontsize=7.5, color="#4a3f2c", zorder=3)
        ax.text(cx, cy - 0.085, f"({cx:.3f}, {cy:.3f})", ha="center", fontsize=6.5, color="#7a6a50", zorder=3)

    for ln in m["lines"]:
        pts = ln["points"]
        col = LINE_COLORS.get(ln["id"][0], "#1f4e79")
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color=col, lw=3, solid_capstyle="round", zorder=4)
        for p in (pts[0], pts[-1]) if pts[0] != pts[-1] else (pts[0],):
            ax.plot(*p, "o", color=col, ms=3.5, zorder=5)
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        rot = 0.0
        if pts[0] == pts[-1]:                       # closed zone: label inside
            lx, ly = sum(xs[:-1]) / (len(xs) - 1), sum(ys[:-1]) / (len(ys) - 1)
        else:                                       # beside the line (its left), along it
            ang = math.atan2(ys[-1] - ys[0], xs[-1] - xs[0])
            lx = (xs[0] + xs[-1]) / 2 - 0.03 * math.sin(ang)
            ly = (ys[0] + ys[-1]) / 2 + 0.03 * math.cos(ang)
            rot = math.degrees(ang)
            rot = rot - 180 if rot > 90 else rot + 180 if rot < -90 else rot
        ax.text(lx, ly, f"{ln['id']}  {ln['length_m']:.2f} m", ha="center", va="center", rotation=rot,
                rotation_mode="anchor", fontsize=8.5,
                fontweight="bold", color=col, zorder=6,
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.8))
        if pts[0] != pts[-1]:
            ax.text(pts[0][0], pts[0][1] - 0.035, f"({pts[0][0]:.2f}, {pts[0][1]:.2f})", fontsize=6.5,
                    ha="center", color="#555", zorder=6)
            ax.text(pts[-1][0], pts[-1][1] - 0.035, f"({pts[-1][0]:.2f}, {pts[-1][1]:.2f})", fontsize=6.5,
                    ha="center", color="#555", zorder=6)

    for mk in marks:
        ax.plot([mk["x"] - 0.02, mk["x"] + 0.02], [mk["y"], mk["y"]], color="#b91c1c", lw=1.4, zorder=5)
        ax.plot([mk["x"], mk["x"]], [mk["y"] - 0.02, mk["y"] + 0.02], color="#b91c1c", lw=1.4, zorder=5)
        ax.text(mk["x"] + 0.025, mk["y"] + 0.012, mk["id"], fontsize=8, color="#b91c1c", zorder=5)

    d = m["dock"]
    yaw = math.radians(d.get("heading_deg", 0.0))
    ax.add_patch(Polygon(place(FOOTPRINT, d["x"], d["y"], yaw), closed=True, fc="#99f6e4", ec="#0f766e",
                         alpha=0.6, lw=1, zorder=3))
    tip = place([(PEN_X, 0.0)], d["x"], d["y"], yaw)[0]
    ax.annotate("", xy=(d["x"] + 0.12 * math.cos(yaw), d["y"] + 0.12 * math.sin(yaw)), xytext=(d["x"], d["y"]),
                arrowprops=dict(arrowstyle="->", color="#0f766e", lw=1.5), zorder=6)
    ax.plot(*tip, "x", color="#0f766e", ms=6, zorder=6)
    ax.text(d["x"], d["y"] - 0.11, f"dock ({d['x']:.2f}, {d['y']:.2f}), {d.get('heading_deg', 0):.0f}°\n"
            "robot outline, x = pen tip", ha="center", fontsize=7, color="#0f766e", zorder=6)

    if a.trials and a.trials.exists():
        seen: dict = {}
        for r in csv.DictReader(a.trials.open()):
            x, y = float(r["x_m"]), float(r["y_m"])
            spare = r.get("spare") == "1"
            mk = "s" if r["kind"] == "box" else "o"
            ax.plot(x, y, mk, ms=8, mfc="none" if spare else ("#fde68a" if mk == "s" else "#fbcfe8"),
                    mec="#a16207" if mk == "s" else "#9d174d", zorder=7)
            # below the line (line labels are above it); trials within 2 cm stack their numbers
            key = next((k for k in seen if math.dist(k, (x, y)) < 0.02), (x, y))
            dy = 0.035 + 0.028 * seen.get(key, 0)
            seen[key] = seen.get(key, 0) + 1
            ax.text(x + 0.012, y - dy, f"T{r['trial']}" + (" spare" if spare else ""), fontsize=7,
                    va="top", zorder=7)

    title = a.title or m["plan"]
    sub = f"sheet {w:.1f} × {h:.1f} m, grid 10 cm, origin at R1's corner"
    if a.scale:
        sub += f"; scale 1:{a.scale:g} = {w * a.scale:.0f} × {h * a.scale:.0f} m floor, 1 grid square = {0.1 * a.scale:g} m"
    ax.set_title(f"{title}\n{sub}", fontsize=11)
    ax.set_xlim(x0 - 0.05, x1 + 0.05)
    ax.set_ylim(y0 - 0.05, y1 + 0.05)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    total = sum(ln["length_m"] for ln in m["lines"])
    out = a.out or a.job / f"{m['plan']}_plot.png"
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.text(0.99, 0.01, f"{len(m['lines'])} lines, {total:.2f} m of ink; {len(m['obstacles'])} boxes; "
             f"plan sha256 {m['sha256'][:12]}", ha="right", va="bottom", fontsize=8, color="#555")
    fig.savefig(out, dpi=150)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()

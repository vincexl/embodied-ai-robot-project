"""Setup sheets for laying out the paper test on the large paper.

Claude-written, 2026-11-23. Reads ../mission.json and ../reference_marks.json (the plan the
robot uses, converted from the AutoCAD master paper_test.dwg), so every number is the plan's.
In the container:
    python3 /workspace/maps/paper_test/setup/make_setup_sheets.py
Writes, next to this script:
    paper_test_setup.pdf   A3 landscape: dimensioned layout (not to scale) and the coordinate tables (mm)
    paper_test_1to1.pdf    2000 x 1500 mm page for a large-format plotter: outline, reference
                           marks, box outlines and the dock. The robot's lines are left off.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

HERE = Path(__file__).resolve().parent
PLAN = HERE.parent
MM = 1000.0


def load():
    m = json.loads((PLAN / "mission.json").read_text())
    marks = json.loads((PLAN / "reference_marks.json").read_text())["marks"]
    boxes = []
    for ob in m["obstacles"]:
        p = [(q[0] * MM, q[1] * MM) for q in ob["polygon"][:4]]
        cx = sum(q[0] for q in p) / 4
        cy = sum(q[1] for q in p) / 4
        long_i = 0 if math.dist(p[0], p[1]) >= math.dist(p[1], p[2]) else 1
        a, b = p[long_i], p[long_i + 1]
        ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 180
        boxes.append({"id": ob["id"], "corners": p, "c": (cx, cy), "long_deg": ang,
                      "h": ob.get("height_m", 0) * MM})
    return m, marks, boxes


def draw_plan(ax, m, marks, boxes, *, lines: bool, labels: bool, small: float):
    (x0, y0), (x1, y1) = m["bounds"]
    W, H = (x1 - x0) * MM, (y1 - y0) * MM
    ax.add_patch(plt.Rectangle((0, 0), W, H, fill=False, ec="black", lw=1.2))
    for b in boxes:
        ax.add_patch(Polygon(b["corners"], closed=True, fc="#e9dcc4", ec="#5b4a2e", lw=1.0))
        if labels:
            ax.text(*b["c"], b["id"], ha="center", va="center", fontsize=small + 1, weight="bold")
    for mk in marks:
        x, y = mk["x"] * MM, mk["y"] * MM
        ax.plot([x - 20, x + 20], [y, y], color="#b91c1c", lw=1.0)
        ax.plot([x, x], [y - 20, y + 20], color="#b91c1c", lw=1.0)
        ax.text(x + 14, y + 10, mk["id"], fontsize=small, color="#b91c1c")
    d = m["dock"]
    dx, dy, hd = d["x"] * MM, d["y"] * MM, math.radians(d.get("heading_deg", 0.0))
    ax.plot([dx - 15, dx + 15], [dy, dy], color="#0f766e", lw=1.2)
    ax.plot([dx, dx], [dy - 15, dy + 15], color="#0f766e", lw=1.2)
    ax.plot([dx, dx + 120 * math.cos(hd)], [dy, dy + 120 * math.sin(hd)], color="#0f766e", lw=1.2)
    ax.text(dx, dy - 35, "DOCK", ha="center", fontsize=small, color="#0f766e")
    if lines:
        for ln in m["lines"]:
            p = [(q[0] * MM, q[1] * MM) for q in ln["points"]]
            ax.plot([q[0] for q in p], [q[1] for q in p], color="#1f4e79", lw=1.0, ls="--")
            mx = (p[0][0] + p[-1][0]) / 2
            my = (p[0][1] + p[-1][1]) / 2
            ax.text(mx, my + 18, f"{ln['id']} (robot draws)", ha="center", fontsize=small, color="#1f4e79")
    ax.set_xlim(-60, W + 60)
    ax.set_ylim(-60, H + 60)
    ax.set_aspect("equal")


def setup_sheet(m, marks, boxes):
    fig = plt.figure(figsize=(16.54, 11.69))          # A3 landscape
    ax = fig.add_axes([0.04, 0.33, 0.56, 0.60])
    draw_plan(ax, m, marks, boxes, lines=True, labels=True, small=7)
    (x0, y0), (x1, y1) = m["bounds"]
    W, H = (x1 - x0) * MM, (y1 - y0) * MM
    # overall dimensions
    ax.annotate("", xy=(0, -40), xytext=(W, -40), arrowprops=dict(arrowstyle="<->", lw=0.8))
    ax.text(W / 2, -55, f"{W:.0f} mm", ha="center", va="top", fontsize=8)
    ax.annotate("", xy=(-40, 0), xytext=(-40, H), arrowprops=dict(arrowstyle="<->", lw=0.8))
    ax.text(-55, H / 2, f"{H:.0f} mm", ha="right", va="center", rotation=90, fontsize=8)
    ax.text(5, 5, "ORIGIN (0, 0)\nx along the 2000 mm edge, y up", fontsize=6, va="bottom")
    for b in boxes:
        ax.text(b["c"][0], b["c"][1] - 95, f"centre ({b['c'][0]:.0f}, {b['c'][1]:.0f})\n"
                f"long side at {b['long_deg']:.0f}°", ha="center", va="top", fontsize=6, color="#5b4a2e")
    ax.set_xticks(range(0, int(W) + 1, 250))
    ax.set_yticks(range(0, int(H) + 1, 250))
    ax.tick_params(labelsize=7)
    ax.grid(color="#eeeeee", lw=0.5)
    ax.set_title("Paper test layout, not to scale: use the numbers (mm from the sheet's lower-left corner)",
                 fontsize=10, loc="left")

    # tables
    t = fig.add_axes([0.62, 0.05, 0.36, 0.90])
    t.axis("off")
    rows = ["SHEET", f"  outline {W:.0f} x {H:.0f} mm; check diagonal {math.hypot(W, H):.1f} mm", "",
            "REFERENCE MARKS (fine crosses, < 0.5 mm wide)"]
    for mk in marks:
        rows.append(f"  {mk['id']}   x {mk['x'] * MM:7.1f}   y {mk['y'] * MM:7.1f}")
    pos = {mk["id"]: (mk["x"] * MM, mk["y"] * MM) for mk in marks}
    rows.append("  check: R1-R2 {:.1f}  R2-R3 {:.1f}  R1-R3 {:.1f} mm (each within 1 mm)".format(
        math.dist(pos["R1"], pos["R2"]), math.dist(pos["R2"], pos["R3"]), math.dist(pos["R1"], pos["R3"])))
    rows += ["", "DOCK (robot start; centre between the wheels)",
             f"  cross at x {m['dock']['x'] * MM:.0f}  y {m['dock']['y'] * MM:.0f}; heading "
             f"{m['dock'].get('heading_deg', 0):.0f}° (facing +x); heading line 120 mm long", "",
             "BOXES 102 x 133 x 175 mm, standing on the 102 x 133 face"]
    for b in boxes:
        rows.append(f"  {b['id']}  centre ({b['c'][0]:.1f}, {b['c'][1]:.1f}); long (133) side at "
                    f"{b['long_deg']:.0f}° from +x")
        rows.append("        corners: " + "  ".join(f"({x:.1f}, {y:.1f})" for x, y in b["corners"]))
    rows += [f"  check each box: diagonal {math.hypot(133, 102):.1f} mm between opposite corners", "",
             "LINES THE ROBOT DRAWS (do not draw them; for measuring afterwards)"]
    for ln in m["lines"]:
        (a, b2) = ln["points"][0], ln["points"][-1]
        rows.append(f"  {ln['id']}  ({a[0] * MM:.0f}, {a[1] * MM:.0f}) -> ({b2[0] * MM:.0f}, {b2[1] * MM:.0f})"
                    f"   {ln['length_m'] * MM:.0f} mm")
    rows += ["", f"plan {m['plan']}, sha256 {m['sha256'][:16]}"]
    t.text(0, 1, "\n".join(rows), va="top", family="monospace", fontsize=7.6)

    # procedure
    p = fig.add_axes([0.04, 0.03, 0.56, 0.26])
    p.axis("off")
    steps = [
        "LAYOUT PROCEDURE",
        "1  Lay the paper flat on a hard floor, at least 0.5 m from walls. Tape the edges.",
        "2  Mark the origin (0, 0) at one corner. Draw the 2000 mm x edge and the 1500 mm y edge",
        "   with a straightedge and a large square; check the diagonal (2500.0 mm).",
        "3  Reference marks: measure x along the x edge, then y square to it. Mark fine crosses.",
        "   Check R1-R2, R2-R3, R3-R4, R4-R1 and both diagonals: each within 1 mm, else redo.",
        "4  Boxes: mark the four corners of each box (table), joining them with light pencil.",
        "   BOX1 and BOX2 are turned: use the corner coordinates, not a square from the edge.",
        "   Check each outline's diagonal (167.6 mm). Stand the box on its outline; tape its base.",
        "5  Dock: mark the cross and a 120 mm line toward +x. The robot starts with the midpoint",
        "   between its wheels on the cross, facing along the line.",
        "6  Photograph the whole sheet from above for the record (photos/s6_sheet_overview.jpg),",
        "   and enter the six mark distances: python3 session_log.py sheet",
    ]
    p.text(0, 1, "\n".join(steps), va="top", family="monospace", fontsize=7.8)
    out = HERE / "paper_test_setup.pdf"
    fig.savefig(out)
    fig.savefig(HERE / "paper_test_setup.png", dpi=110)
    plt.close(fig)
    return out


def full_scale(m, marks, boxes):
    (x0, y0), (x1, y1) = m["bounds"]
    W, H = (x1 - x0) * MM, (y1 - y0) * MM
    margin = 30.0
    fig = plt.figure(figsize=((W + 2 * margin) / 25.4, (H + 2 * margin) / 25.4))
    ax = fig.add_axes([margin / (W + 2 * margin), margin / (H + 2 * margin),
                       W / (W + 2 * margin), H / (H + 2 * margin)])
    draw_plan(ax, m, marks, boxes, lines=False, labels=True, small=18)
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis("off")
    # 100 mm scale bar to check the print scale
    ax.plot([60, 160], [750, 750], color="black", lw=2)
    ax.text(110, 765, "100 mm: check the print scale", ha="center", fontsize=14)
    out = HERE / "paper_test_1to1.pdf"
    fig.savefig(out)
    plt.close(fig)
    return out


def main():
    m, marks, boxes = load()
    print("wrote", setup_sheet(m, marks, boxes))
    print("wrote", full_scale(m, marks, boxes))


if __name__ == "__main__":
    main()

"""Setup sheets for laying out the paper test on the large paper.

Claude-written, 2026-11-23. Reads ../mission.json and ../reference_marks.json (the plan the
robot uses, converted from the AutoCAD master paper_test.dwg), so every number is the plan's.
In the container:
    python3 /workspace/maps/paper_test/setup/make_setup_sheets.py
Writes, next to this script:
    paper_test_setup.pdf   A3 landscape: dimensioned layout (not to scale) and the coordinate tables (mm)
    paper_test_1to1.pdf    full-size page (sheet + 12 mm margin, 904 mm wide) for a large-format plotter: outline, reference
                           marks, box outlines and the dock. The robot's lines are left off.
    paper_test_dimensioned.png/.pdf   A2: fully dimensioned map (every feature with its mm
                           coordinates, edge dimensions, enlarged views of the four boxes)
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
            name = f"{ln['id']} (robot draws)"
            ex, ey = p[-1][0] - p[0][0], p[-1][1] - p[0][1]
            if abs(ey) < 1e-6:                        # a line along x: above its middle
                ax.text(mx, my + 18, name, ha="center", fontsize=small, color="#1f4e79")
            else:                                     # along y or diagonal: beside its middle, never on the line
                n = math.hypot(ex, ey)
                nx, ny = -ey / n, ex / n              # normal to the line
                if ny < -1e-6 or (abs(ny) <= 1e-6 and nx > 0):
                    nx, ny = -nx, -ny                 # the side that points up; left for a line along y
                ax.text(mx + 16 * nx, my + 16 * ny, name, ha="right" if nx < 0 else "left",
                        va="bottom" if ny > 0.3 else "center", fontsize=small, color="#1f4e79")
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
        f"   with a straightedge and a large square; check the diagonal ({math.hypot(W, H):.1f} mm).",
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
    margin = 12.0      # page 904 mm wide: fits a 36 in (914 mm) roll with the 880 mm sheet
    fig = plt.figure(figsize=((W + 2 * margin) / 25.4, (H + 2 * margin) / 25.4))
    ax = fig.add_axes([margin / (W + 2 * margin), margin / (H + 2 * margin),
                       W / (W + 2 * margin), H / (H + 2 * margin)])
    draw_plan(ax, m, marks, boxes, lines=False, labels=True, small=18)
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis("off")
    # 100 mm scale bar to check the print scale
    ax.plot([1300, 1400], [110, 110], color="black", lw=2)      # empty floor between L3 and BOX3
    ax.text(1350, 125, "100 mm: check the print scale", ha="center", fontsize=14)
    out = HERE / "paper_test_1to1.pdf"
    fig.savefig(out)
    plt.close(fig)
    return out


def dim_h(ax, xa, xb, y, text, fs=8, color="black"):
    """Horizontal dimension line from xa to xb at height y, text above it."""
    ax.annotate("", xy=(xa, y), xytext=(xb, y), arrowprops=dict(arrowstyle="<->", lw=0.7, color=color))
    ax.text((xa + xb) / 2, y + 8, text, ha="center", va="bottom", fontsize=fs, color=color)


def dim_v(ax, ya, yb, x, text, fs=8, color="black"):
    ax.annotate("", xy=(x, ya), xytext=(x, yb), arrowprops=dict(arrowstyle="<->", lw=0.7, color=color))
    ax.text(x - 8, (ya + yb) / 2, text, ha="right", va="center", rotation=90, fontsize=fs, color=color)


def box_detail(ax, b):
    """Enlarged view of one box: outline, corners with coordinates, side lengths, angle."""
    p = b["corners"]
    ax.add_patch(Polygon(p, closed=True, fc="#e9dcc4", ec="#5b4a2e", lw=1.4))
    cx, cy = b["c"]
    ax.plot(cx, cy, "+", color="#5b4a2e", ms=10)
    ax.text(cx, cy + 6, f"centre\n({cx:.1f}, {cy:.1f})", ha="center", va="bottom", fontsize=7)
    for k, (x, y) in enumerate(p):
        ox = 1 if x >= cx else -1
        oy = 1 if y >= cy else -1
        ax.plot(x, y, "o", color="#b45309", ms=4)
        ax.annotate(f"({x:.1f}, {y:.1f})", (x, y), xytext=(x + ox * 14, y + oy * 14), fontsize=7.5,
                    ha="left" if ox > 0 else "right", va="bottom" if oy > 0 else "top",
                    arrowprops=dict(arrowstyle="-", lw=0.5, color="#b45309"))
    for i in range(2):                                   # side lengths on two adjacent sides
        a, c = p[i], p[i + 1]
        mx, my = (a[0] + c[0]) / 2, (a[1] + c[1]) / 2
        nx, ny = mx - cx, my - cy
        nlen = math.hypot(nx, ny)
        ax.text(mx + nx / nlen * 12, my + ny / nlen * 12, f"{math.dist(a, c):.0f}", ha="center",
                va="center", fontsize=8, color="#1f4e79", weight="bold")
    ang = b["long_deg"]
    if 0.5 < ang < 89.5:                                  # turned box: show the angle to +x
        li = 0 if math.dist(p[0], p[1]) >= math.dist(p[1], p[2]) else 1
        a = p[li]
        r = 55
        ax.plot([a[0], a[0] + r * 1.4], [a[1], a[1]], color="#555", lw=0.6, ls="--")
        th = [math.radians(t) for t in range(0, int(ang) + 1)]
        ax.plot([a[0] + r * math.cos(t) for t in th], [a[1] + r * math.sin(t) for t in th], color="#555", lw=0.7)
        ax.text(a[0] + r * 1.45, a[1] - 6, f"{ang:.0f}°", fontsize=8.5, color="#555", weight="bold",
                va="top")
    ax.set_title(f"{b['id']}  (102 x 133 x 175 mm; long side {ang:.0f}° from +x)", fontsize=9)
    ax.set_xlim(cx - 160, cx + 160)
    ax.set_ylim(cy - 115, cy + 115)
    ax.set_aspect("equal")
    ax.tick_params(labelsize=6)
    ax.grid(color="#eeeeee", lw=0.5)


def dimensioned_map(m, marks, boxes):
    """Fully dimensioned drawing: every feature with its coordinates (mm), dimension lines from
    the sheet edges, and an enlarged view of each box."""
    (x0, y0), (x1, y1) = m["bounds"]
    W, H = (x1 - x0) * MM, (y1 - y0) * MM
    fig = plt.figure(figsize=(23.4, 16.5))              # A2 landscape
    ax = fig.add_axes([0.20, 0.22, 0.60, 0.70])
    draw_plan(ax, m, marks, boxes, lines=True, labels=True, small=8)
    # sheet size
    dim_h(ax, 0, W, -75, f"{W:.0f}", fs=10)
    dim_v(ax, 0, H, -75, f"{H:.0f}", fs=10)
    ax.text(-20, -20, "(0, 0)", ha="right", va="top", fontsize=9, weight="bold")
    # reference marks: 50 mm in from each edge
    for mk in marks:
        x, y = mk["x"] * MM, mk["y"] * MM
        ax.text(x + (25 if x < W / 2 else -25), y + 22, f"({x:.0f}, {y:.0f})",   # above: boxes sit below the top marks
                ha="left" if x < W / 2 else "right", fontsize=8, color="#b91c1c")
    dim_h(ax, 0, 50, -35, "50", fs=7, color="#b91c1c")        # just outside the sheet
    dim_v(ax, 0, 50, -35, "50", fs=7, color="#b91c1c")
    # dock: from the left and bottom edges
    d = m["dock"]
    dx, dy = d["x"] * MM, d["y"] * MM
    dim_h(ax, 0, dx, dy + 35, f"{dx:.0f}", fs=8, color="#0f766e")
    dim_v(ax, 0, dy, dx + 90, f"{dy:.0f}", fs=8, color="#0f766e")   # right of BOX4, clear of it
    ax.text(dx + 125, dy, "heading 0° (+x),\nline 120 mm", va="center", fontsize=7.5, color="#0f766e")
    # box centres from the nearest edges (ordinates)
    for b in boxes:
        cx, cy = b["c"]
        ax.plot(cx, cy, "+", color="#5b4a2e", ms=8)
        ax.text(cx, cy - 85 if cy > H / 2 else cy + 75, f"centre ({cx:.0f}, {cy:.0f})", ha="center",
                fontsize=7.5, color="#5b4a2e")
    # robot lines: end points
    for ln in m["lines"]:
        pa, pb = ln["points"][0], ln["points"][-1]
        along_x = abs(pb[1] - pa[1]) < 1e-9
        for q, other in ((pa, pb), (pb, pa)):
            ax.plot(q[0] * MM, q[1] * MM, "o", color="#1f4e79", ms=3)
            # under the point, except at the upper end of a line that climbs: there the line itself is below
            dy = -28 if along_x or q[1] < other[1] else 14
            ax.text(q[0] * MM, q[1] * MM + dy, f"({q[0] * MM:.0f}, {q[1] * MM:.0f})", ha="center",
                    fontsize=7, color="#1f4e79")
    ax.set_xticks(range(0, int(W) + 1, 100))
    ax.set_yticks(range(0, int(H) + 1, 100))
    ax.tick_params(labelsize=6)
    ax.grid(color="#f0f0f0", lw=0.4)
    ax.set_xlim(-130, W + 60)
    ax.set_ylim(-130, H + 60)
    ax.set_title("Paper test: fully dimensioned map. All dimensions in mm, measured from the sheet's "
                 "lower-left corner (x along the 2000 mm edge, y up). Not to scale.", fontsize=12, loc="left")
    # enlarged box views in the four corners of the page, next to their boxes
    spots = {"BOX1": [0.01, 0.62, 0.18, 0.30], "BOX2": [0.81, 0.62, 0.18, 0.30],
             "BOX4": [0.01, 0.22, 0.18, 0.30], "BOX3": [0.81, 0.22, 0.18, 0.30]}
    for b in boxes:
        box_detail(fig.add_axes(spots.get(b["id"], [0.81, 0.02, 0.18, 0.18])), b)
    # legend and checks
    t = fig.add_axes([0.20, 0.02, 0.60, 0.15])
    t.axis("off")
    pos = {mk["id"]: (mk["x"] * MM, mk["y"] * MM) for mk in marks}
    lines = [
        "Red crosses R1-R4: reference marks, fine (< 0.5 mm wide). Check R1-R2 {:.1f}, R2-R3 {:.1f}, R3-R4 {:.1f}, "
        "R4-R1 {:.1f}, R1-R3 {:.1f}, R2-R4 {:.1f}: each within 1 mm.".format(
            math.dist(pos["R1"], pos["R2"]), math.dist(pos["R2"], pos["R3"]), math.dist(pos["R3"], pos["R4"]),
            math.dist(pos["R4"], pos["R1"]), math.dist(pos["R1"], pos["R3"]), math.dist(pos["R2"], pos["R4"])),
        "Brown: boxes 102 x 133 x 175 mm standing on the 102 x 133 face. Mark the four corners (enlarged views); "
        f"each outline's diagonal is {math.hypot(133, 102):.1f} mm.",
        "Green: dock. The robot starts with the midpoint between its wheels on the cross, facing along the line.",
        "Blue dashed: lines the robot draws (do not draw them). Sheet diagonal "
        f"{math.hypot(W, H):.1f} mm. Plan {m['plan']}, sha256 {m['sha256'][:16]}.",
    ]
    t.text(0, 1, "\n".join(lines), va="top", fontsize=9.5)
    out_png = HERE / "paper_test_dimensioned.png"
    fig.savefig(out_png, dpi=100)
    fig.savefig(HERE / "paper_test_dimensioned.pdf")
    plt.close(fig)
    return out_png


def main():
    m, marks, boxes = load()
    print("wrote", setup_sheet(m, marks, boxes))
    print("wrote", full_scale(m, marks, boxes))
    print("wrote", dimensioned_map(m, marks, boxes))


if __name__ == "__main__":
    main()

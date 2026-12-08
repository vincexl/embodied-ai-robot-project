"""Full-size layout print of the production floor for a 36 in plotter roll.

Claude-written, 2026-11-28. Draws with paper_test's setup script, from this plan's mission.json
and reference_marks.json. Page = sheet + 12 mm margin (904 mm wide; the roll is 914 mm):
outline, reference marks, box outlines and the dock. The robot's lines are left off. Needs
matplotlib (in the sim container):
    python3 /workspace/maps/production_floor/setup/make_1to1.py
"""
import importlib.util
from pathlib import Path

HERE = Path(__file__).resolve().parent
PLAN = HERE.parent
spec = importlib.util.spec_from_file_location("sheets", PLAN.parent / "paper_test/setup/make_setup_sheets.py")
S = importlib.util.module_from_spec(spec)
spec.loader.exec_module(S)
S.PLAN, S.HERE = PLAN, HERE
plt = S.plt

m, marks, boxes = S.load()
(x0, y0), (x1, y1) = m["bounds"]
W, H, margin = (x1 - x0) * 1000, (y1 - y0) * 1000, 12.0
assert H + 2 * margin <= 914.4, f"{H + 2 * margin:.0f} mm does not fit a 36 in roll"
fig = plt.figure(figsize=((W + 2 * margin) / 25.4, (H + 2 * margin) / 25.4))
ax = fig.add_axes([margin / (W + 2 * margin), margin / (H + 2 * margin), W / (W + 2 * margin), H / (H + 2 * margin)])
S.draw_plan(ax, m, marks, boxes, lines=False, labels=True, small=18)
ax.set_xlim(0, W)
ax.set_ylim(0, H)
ax.axis("off")
ax.plot([0, W, W, 0, 0], [0, 0, H, H, 0], color="black", lw=1.5, clip_on=False)     # all four cut edges
ax.plot([950, 1050], [640, 640], color="black", lw=2)       # empty floor between M2 and M3
ax.text(1000, 655, "100 mm: check the print scale", ha="center", fontsize=14)
out = HERE / "production_floor_1to1.pdf"
fig.savefig(out)
fig.savefig(HERE / "production_floor_1to1.png", dpi=40)
print("wrote", out, f"{W + 2 * margin:.0f} x {H + 2 * margin:.0f} mm")

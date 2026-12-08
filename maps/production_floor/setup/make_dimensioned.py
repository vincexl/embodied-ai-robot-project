"""Fully dimensioned map of the production floor, like paper_test's (Claude, 2026-11-29).

Reuses paper_test/setup/make_setup_sheets.py with this plan's mission.json; only the title, the
places of the enlarged box views and the file names differ. Needs matplotlib (sim container):
    python3 /workspace/maps/production_floor/setup/make_dimensioned.py
Writes production_floor_dimensioned.png and .pdf next to this script.
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent
src = (HERE.parent.parent / "paper_test/setup/make_setup_sheets.py").read_text(encoding="utf-8")
for old, new in (
    ('"Paper test: fully dimensioned map.', '"Production floor section (1:10): fully dimensioned map.'),
    ('spots = {"BOX1": [0.01, 0.62, 0.18, 0.30], "BOX2": [0.81, 0.62, 0.18, 0.30],',
     'spots = {"M1": [0.01, 0.62, 0.18, 0.30], "M3": [0.81, 0.62, 0.18, 0.30],'),
    ('"BOX4": [0.01, 0.22, 0.18, 0.30], "BOX3": [0.81, 0.22, 0.18, 0.30]}',
     '"M2": [0.01, 0.22, 0.18, 0.30], "RACK": [0.81, 0.22, 0.18, 0.30]}'),
    ("paper_test_dimensioned", "production_floor_dimensioned"),
    ("dim_v(ax, 0, dy, dx + 90,", "dim_v(ax, 0, dy, dx - 90,"),      # left of the dock: W1 starts right of it
    (' (robot draws)"', '"'),                                        # C1 and C2 are 120 mm apart: ids only
    ("ax.text(dx + 125, dy,", "ax.text(dx + 125, dy + 45,"),        # clear of W1's end-point label
):
    assert old in src, old
    src = src.replace(old, new)
ns = {"__name__": "sheets", "__file__": str(HERE / "make_dimensioned.py")}
exec(compile(src, "make_setup_sheets.py", "exec"), ns)
ns["PLAN"], ns["HERE"] = HERE.parent, HERE
print("wrote", ns["dimensioned_map"](*ns["load"]()))

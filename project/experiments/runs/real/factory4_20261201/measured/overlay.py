"""Figure of both runs on the rectified photo: overlay.png.

Blue: the drawing. Grey: ink of run 1. Red: ink of run 2 (polylines from ink.json, machine
frame, gaps in the ink left open). The report's figure is this image with labels added.
Claude-written, 2026-12-07.
"""
import json
from PIL import Image, ImageDraw

PLAN = {"W1": ((.46, .36), (1.8, .36)), "W2": ((.46, .48), (1.8, .48)),
        "C1": ((.94, .36), (.94, .10)), "C2": ((1.06, .36), (1.06, .10))}
X0, Y0, PPM = -0.04, 0.95, 1000        # rect.jpg: x from -0.04 m, y from 0.95 m down, 1 px per mm
im = Image.open("rect.jpg").convert("RGB")
d = ImageDraw.Draw(im)
px = lambda p: ((p[0] - X0) * PPM, (Y0 - p[1]) * PPM)
for a, b in PLAN.values():
    d.line([px(a), px(b)], fill=(110, 170, 230), width=12)
ink = json.load(open("ink.json"))["machine"]
for key, colour, width in (("old", (120, 120, 120), 8), ("new", (210, 50, 30), 5)):
    for name, segs in ink.items():
        if name.startswith(key):
            for seg in segs:
                d.line([px(p) for p in seg], fill=colour, width=width)
im.resize((im.width // 2, im.height // 2)).save("overlay.png")
print("overlay.png", im.width // 2, "x", im.height // 2)

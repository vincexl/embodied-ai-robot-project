"""Upright copy of the sheet photo for the measurement scripts: work/sheet_up.png.

sheet.jpg is the phone photo as taken (stored sideways; its location metadata was removed
before it was committed). The scripts work in the upright frame, which is the photo turned
90 degrees clockwise. Claude-written, 2026-12-07.
"""
import os
import numpy as np
from PIL import Image

os.makedirs("work", exist_ok=True)
a = np.asarray(Image.open("sheet.jpg").convert("RGB"))
Image.fromarray(np.rot90(a, 3).copy()).save("work/sheet_up.png")
print("work/sheet_up.png", a.shape[1::-1], "->", a.shape[:2])

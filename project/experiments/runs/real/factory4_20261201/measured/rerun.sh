#!/usr/bin/env bash
# Photo measurement of runs 1 and 2 on the Dec. 1 photo (take factory4_20261201).
# Run inside the sim (or ros2) container:  bash rerun.sh
# Inputs: sheet.png (the phone photo, decoded, no metadata); the camera model reuses
# campose.py from ../../factory3_20261130/measured.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p work
python3 edges.py                      # work/img2.npy, edge_left.npy (left paper edge)
python3 lines2.py                     # traces.npz: ink traces of the 4 new (run 2) and 4 old (run 1) lines
python3 measure2.py                   # line_results.json: per-line results for every camera-model variant
python3 extra2.py                     # ink gaps per line, rack as fourth reference
python3 fig2.py                       # rect.jpg (rectified photo), ink.json (ink polylines)
python3 overlay.py                    # overlay.png: drawing (blue), run 1 (grey), run 2 (red)

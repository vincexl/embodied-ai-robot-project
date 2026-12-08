#!/usr/bin/env bash
# Photo measurement of run 1 (take factory3_20261130), Table "Real robot, per line" of the report.
# Run inside the sim (or ros2) container:  bash rerun.sh
# Inputs: sheet.jpg (photo from above), marks.json (pixel corners of the reference marks).
set -euo pipefail
cd "$(dirname "$0")"
python3 prepare.py                    # work/sheet_up.png
python3 tape.py                       # tape.npy: cm marks of the tape measure on the floor
python3 lines.py .99 q                # result_0.99.json: per-line straightness, heading, ends, ink share
cp result_0.99.json line_results.json
python3 ac.py                         # ac_results.json: AC-1..AC-3 against the drawing and against M1-M3
python3 sens.py                       # sensitivity: photo scale +-0.7 %, no lens term, one box left out
python3 control.py                    # control: straight edges traced the same way

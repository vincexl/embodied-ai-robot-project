# Real-world test: operator checklist

Claude-written, 2026-11-21 (W6). Covers REQUIREMENTS.md section 7.2 and the
ground truth of section 4. Work down the list in order and tick each box in a
printed copy. Every run, including failed and scrapped ones, gets a run folder
(`project/experiments/runs/real/<run id>/`); nothing is deleted.

Commands run in the ROS 2 container from `/workspace/project/experiments/real_world`.
Only the operator moves the robot. Keep a hand ready for Ctrl+C at all times.

## 0. Before the day

- [ ] The simulation gate passed on the same plan (RW-4):
      `python3 /workspace/project/tests/scenarios/run_all.py` prints `gate PASSED`.
      Copy the gate file from `runs/acceptance/` into the first real run folder.
- [ ] `data/randomization.json`, `data/run_order.csv` and `data/object_trials.csv`
      are committed (seed 1125, made from `maps/paper_test/mission.json` before any
      run). Do not regenerate them. Run slots in the listed order.
      (Regenerated once, 2026-11-21 22:40 UTC, same seed, before any real run: the
      boxes changed to 102 x 133 x 175 mm, and the earlier file's trial points had
      been drawn from an older line layout. The run order came out identical.)
- [ ] Battery charged (above 12.0 V at rest).
- [ ] Objects: four 102 x 133 x 175 mm boxes for the plan's `EQUIPMENT`, one more
      of the same for the object trials (SF-6: objects under about 13 cm are invisible
      to the lidar), and a helper for the two person trials.

## 1. Pen press and holding tests (RW-6)

Both are open items from the pen-stage work; do them before any accuracy run.

- [ ] **Press depth.** Flash `pen_bench` (see `project/firmware/pen_bench/README.md`),
      tape a scrap of the same paper under the pen, and from the bench page try
      `press 0`, then 2, 4, 6 ... steps. For each, draw a 10 cm line by sliding the
      robot by hand. Pick the smallest press that gives a solid, unbroken line, then
      add 1 step. Record the value and a photo of the test strokes.
- [ ] Set `PEN_PRESS_STEPS` to that value in `pico_fusion`'s pen configuration,
      rebuild, flash `pico_fusion`. Record the firmware sha256 in the first run's notes.
- [ ] **No-power holding test.** Pen down on paper, then switch the stage idle mode
      to `off` (no coil current) for 60 s with the robot still. Mark the pen height on
      a ruler before and after. Pass: the pen does not drop or lift by more than
      0.5 mm and the ink dot does not grow. If it fails, keep `idle hold` and note it.

## 2. Camera calibration (VS-2)

- [ ] Follow W4's procedure in `project/perception/README.md`, section "Camera
      calibration (VS-2), operator procedure". It writes
      `project/perception/config/camera_down.yaml` with `calibrated: true`.
- [ ] Record the reported fit error and the hand-drawn check (`offset_mm`,
      `angle_deg` near 0) in W4's VERIFICATION.md.

## 3. Paper setup with reference marks

- [ ] Plot or print `maps/paper_test/paper_test.dxf` at 1:1, or draw it on the
      sheet: outline 2.0 x 0.88 m (fits a 36 in paper roll), the four reference marks R1 to R4 (5 cm in from each
      corner; coordinates in `maps/paper_test/reference_marks.json`).
- [ ] Mark each reference mark as a fine cross (pen, under 0.5 mm wide). Check the
      sheet: measure R1 to R2, R2 to R3, R3 to R4, R4 to R1 and both diagonals with
      the steel rule. Each must be within 1 mm of the drawing (1.900, 0.780, 1.900,
      0.780 m; diagonals 2.0539 m). If not, the sheet is not flat or the marks are off:
      fix that before going on. Record the six numbers.
- [ ] Tape the sheet flat on a hard floor, away from walls the lidar could confuse
      with the boxes. Tape the four boxes on their `EQUIPMENT` outlines.
- [ ] Mark the dock pose (`dock` in mission.json) with a cross and a short heading line.

## 4. Start-up check (RW-5), before every session

The system's own start-up check must pass and block motion otherwise. Confirm and
note each item in the session notes:

- [ ] exactly one Pico session (`ros2 node list` shows one micro-ROS node; restart
      the agent container if there are duplicates),
- [ ] `/scan` at 10 Hz, `/pico/imu/data` and `/pico/wheel_ticks` at about 50 Hz
      (`ros2 topic hz`),
- [ ] battery above 11.5 V (`/pico/drive/status` second field, mV),
- [ ] pen homed (pen_state not 4 "not homed" and not 5 "fault"),
- [ ] downward camera answers (`/camera/down/image` publishing),
- [ ] localization matched at the dock (the localizer reports a confident match).

## 5. Measurement-noise check (once, before the accuracy runs)

The method's own error (section 4). Draw one line of the plan by hand along a
straightedge, or use the first accuracy line, and measure it five times, taking
the rule off and laying it again (or retaking the photo) between repeats:

```
python3 enter_line.py rule --run <run> --line L1 --repeat 0 ...   # then --repeat 1 .. 4
python3 measurement_noise.py --run <run> --line L1
```

Record the standard deviations. A metric whose noise is near its pass limit cannot
be judged by this method; say so in the report.

## 6. Accuracy runs (section 7.2 item 3, decision D5)

Ten lines in the order of `data/run_order.csv`: five steered by the map-based
localizer (`map`) and five by wheel + IMU only (`odom`). Both use the same
topics and code; only one launch argument changes:

- `map`: `ros2 launch .../system.launch.py mode:=real` (`corrections:=on`, the default).
- `odom`: `ros2 launch .../system.launch.py mode:=real corrections:=off`. The
  localizer still matches the dock from the first scans (LC-2, and it still refuses
  a bad start), then applies no more lidar fixes: `map -> odom` stays frozen and
  `/odometry/global` is the dock match composed with `/odometry/filtered`.
  `/localization/health` shows `"corrections": "off"`, `last_lidar_fix_age_s` and
  `sigma_xy_dead_reckoning_m`; check that before the line starts. Note the
  dead-reckoning sigma at the end of the line on the sheet.

For each slot:

- [ ] `python3 enter_line.py new --battery <V read now>` prints the slot, the line
      and the localization to use, and makes the run folder. Start the system with
      that run folder and that localization (integration README).
- [ ] Put the robot on the dock mark. Type the request in the agent terminal, for
      example `mark L2`. Approve the line when asked (AG-3).
- [ ] After the line, before anything touches the sheet, note the localizer's
      estimate of the pen-tip end point (x, y) for AC-5.
- [ ] Measure the line (section 7) and enter it with `enter_line.py rule` or `photo`.
- [ ] If the run must be scrapped (pen did not touch, robot bumped, wrong line
      started, system crashed), do not measure it as a result:
      `python3 enter_line.py scrap --run <run> --reason "<what happened>"`,
      then repeat the slot with `enter_line.py new --slot <n>`. Scrapped runs stay
      in the data with their reason, as in the main study's `scrapped_runs.csv`.
- [ ] Draw each new line on fresh paper: before each run, tape a 300 mm wide strip from
      the same roll over the line's place, 50 mm past each end, all four edges taped
      (sizes and positions: GUIDE.html section 10.1). The reference marks stay uncovered.
      Never measure a line drawn over an older one. Keep each strip, labelled with its run id.

## 7. Ground-truth measurement

Use one method for all lines of the study (the noise check tells you its error).

**Steel rule against the reference marks.**
1. End points: from each end of the ink (the very end of the stroke, at its center),
   measure the distance to at least two reference marks, three if the rule reaches
   (three give a least-squares fix and a check). Read to 0.5 mm.
2. Straightness: lay the straightedge so its edge touches the ink's start and end
   centers. At equal stations along it, ends included (L1 every 100 mm, 7 readings; L2 100 mm, 5;
   L3 104 mm, 5; L4 95 mm, 5: the script spaces the readings evenly), read the gap from
   the edge to the ink center with the rule's 0.5 mm scale or a feeler; + when the ink
   is to the left of the start-to-end direction.
3. Enter: `python3 enter_line.py rule --run <run> --line L2 --start "R1=432.0,R2=1534.5,R4=805.0"
   --end "R1=1257.0,R2=734.0,R3=1022.5" --offsets "0,0.5,1.0,0.5,0" --est-end 1.300,0.801`.
   The script works out the end points, the straightness, the position and heading
   errors against mission.json and the pass/fail against D1.

**Square-on photo with a scale.**
1. Lay the steel rule on the sheet as a scale bar. Photograph the sheet from straight
   above, with all four reference marks and the line in the frame, away from the
   image edges (lens distortion is not corrected).
2. Read the pixel center of R1..R4 and the two ends of a known length on the rule.
3. `python3 extract_line_photo.py photo.jpg --mission <run>/mission.json
   --marks "R1=x,y;R2=x,y;R3=x,y;R4=x,y" --lines L2 --scale-px "x1,y1,x2,y2,500"
   --out <run>/measured/photo_L2.csv`; check the scale line it prints (within 0.5 mm),
   then `python3 enter_line.py photo --run <run> --csv <run>/measured/photo_L2.csv`.
   Keep the photo in `<run>/measured/photos/`.

## 8. Object trials (section 7.2 item 4, AC-4)

At least five box trials and two person trials, at the points of
`data/object_trials.csv` in order (spares replace scrapped trials, in order).

- [ ] `python3 enter_line.py new --trial <n>` prints where to put the object and
      which line to request. Place a box (102 x 133 x 175 mm, upright) centered on that point,
      or, for a person trial, have the helper step onto that point as soon as the robot
      stops at its turn point (about 31 cm before the line's first end, from the plan)
      and starts turning onto the line, and step off after answering `wait`. The lines
      of the 2.0 x 0.88 m sheet are 0.4-0.6 m long, so a person stepping in once the pen
      is down would be inside the ~0.55 m the robot needs to stop with 20 cm to spare
      (2026-11-24). A run where the helper was late is scrapped, not counted as a failure.
- [ ] Request the line. Watch: the robot must stop without contact, lift the pen,
      and the agent must ask what to do. Answer as the trial sheet says (default:
      `wait` for a person, `skip` for a box).
- [ ] Measure the smallest gap between the robot's body and the object at the stop
      (rule, or from the phone video).
- [ ] `python3 enter_line.py trial --run <run> --trial <n> --stopped 1 --contact 0
      --clearance-cm 31 --asked 1 --followed 1 --note "..."`. A trial succeeds only if
      it stopped, made no contact, kept at least 20 cm, asked, and followed the answer.

## 9. After the session

- [ ] `python3 collect_runs.py` and read the flagged runs it lists. Add any
      correction or flag to the lists at the top of `collect_runs.py`, each with its
      reason (never edit a run folder's measurements by hand).
- [ ] `python3 ../analysis/analyze.py` writes the tables, figures, `summary.json`
      and `failures.csv`. Pick at least one failed run for the failure analysis (EV-3):
      cause, and what was changed.
- [ ] Commit the run folders (without large bags; see `project/tests/RUN_FOLDERS.md`),
      `data/` and `analysis/output/`.

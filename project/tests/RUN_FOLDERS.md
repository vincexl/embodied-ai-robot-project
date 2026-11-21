# Run folders (NF-5)

Claude-written, 2026-11-21 (W6). Every run, in simulation or on the real robot,
writes one folder. The scoring and analysis scripts read only these folders.
The code that reads and writes them is `project/tests/scoring/runfolder.py`;
keep the two in step.

## Where

```
project/experiments/runs/            RUN_ROOT (override with the RUN_ROOT environment variable)
  sim/<run id>/                      one folder per simulated run (scenario runs S1..S7)
  real/<run id>/                     one folder per real run (accuracy line or object trial)
  acceptance/<time>_<S#>_<adapter>.json   pass/fail record of one scenario
  acceptance/<time>_gate_<adapter>.json   summary of S1..S7 (the RW-4 gate)
```

Run id: `<UTC time YYYYMMDDTHHMMSSZ>_<mode>_<label>`, for example
`20261127T153012Z_real_slot03_L2_odom` or `20261124T101500Z_sim_S2_07`.

## What is in a folder

| Path | Written by | Contents |
|---|---|---|
| `run.json` | runner / `enter_line.py` | run id, mode, label, status (`running`, `completed`, `aborted`, `scrapped`, `invalid`), start and end, git commit, plan name, plan sha256, mission file sha256, scrap reason, notes; scenario runs add scenario, adapter, checks, passed; real runs add kind (`accuracy` or `object_trial`), slot or trial, line, localization (`map` or `odom`), battery, randomization seed; synthetic test data has `"synthetic": true` |
| `mission.json` | runner | copy of the plan's mission.json (section 6.3), loaded through `floorplan.mission.load_mission()` |
| `reference_marks.json` | runner | copy of the plan's reference marks (W1), when the plan has them |
| `config/` | system launch | copies of the configuration used (localizer, EKF, controller yaml, camera calibration) |
| `bag/` | `ros2 bag record` | the contract topics: `/pico/cmd_vel`, `/pico/drive/status`, `/pico/pen/cmd`, `/scan`, `/odometry/filtered`, `/odometry/global`, `/line_check`, `/objects/unexpected`, `/job/state` |
| `job_log.jsonl` | agent (W5) | the job log (AG-5); the events W6 reads are listed in `scoring/joblog.py` |
| `ground_truth/ground_truth.csv` | W2 `sim_truth_node` (sim) | `t_wall, t_sim, x, y, yaw, pen_x, pen_y, pen_state` at 50 Hz: Gazebo's true base_link pose and pen tip in the map frame |
| `ground_truth/pen_trace.csv` | W2 `sim_truth_node` (sim) | `stroke, t_wall, x, y`: pen tip while down, every 1 mm or more |
| `ground_truth/objects.csv` | runner (static objects); W2 (person track, requested) | `t, id, x, y, radius_m`, true positions of inserted objects |
| `estimate/pose.csv` | W6 `recorder_node.py` | `t, x, y, yaw` of `/odometry/global` (message stamp) |
| `estimate/updates.csv` | localizer (W3), or the recorder from a topic | `t, accepted, dx, dy, dyaw`: every lidar pose update, kept (1) or rejected by the gate (0), with its jump from the prediction |
| `events/pen_cmd.csv` | recorder | `t, cmd` of every `/pico/pen/cmd` |
| `events/objects.jsonl`, `events/line_check.jsonl` | recorder | the JSON messages, each with `t` |
| `events/injections.jsonl` | runner | every fault or object the runner injected, with the reply |
| `operator/transcript.jsonl` | runner | each question the agent asked and the operator's answer |
| `operator/agent_console.jsonl` | runner (live) | the agent terminal, line by line |
| `console.log` | runner (live) | output of the launched processes |
| `measured/lines.csv` | `enter_line.py` (real) | one row per line, segment and repeat: method (`rule` or `photo`), ink points, end points, scores, raw inputs, AC-5 estimate error |
| `measured/object_trial.json` | `enter_line.py trial` (real) | the trial's observed result and success |
| `measured/photos/` | operator (real) | photos used for measurement |
| `scores/score.json` | `scoring/score_run.py` | all scores of the run (lines, localization, gaps, pen, motion, agent) |

## Clocks

All `t` in one sim run are **sim time** in seconds (`use_sim_time`): W2's
`t_sim`, the recorder's message stamps and node clock. W2's `pen_trace.csv` has
only wall time, so W6 takes pen positions and states from the `pen_x, pen_y,
pen_state` columns of `ground_truth.csv` instead (pen_state 1 = down). On the
real robot, `t` is wall time.

## Large files

Bags of simulated runs are not committed (regenerate them by rerunning the
scenario). Bags of real runs are committed only if small; the CSV and JSON files
above are always committed, because the analysis reads only those. The root
`.gitignore` is the integration lead's: it needs `project/experiments/runs/sim/*/bag/`.

## Differences from what W2 ships (reported to the integration lead)

1. W2 writes its two files into the folder given as `run_dir`; the runner passes
   `run_dir:=<run>/ground_truth`, so they land in `ground_truth/`. No change needed.
2. W2's `pen_trace.csv` uses wall time only; W6 works around it as above.
   Adding `t_sim` to it would let the stroke file be used directly.
3. W2 does not log the true position of inserted objects or the walking person.
   Static boxes are logged by the runner from the insert request; S4 (person) needs
   W2 to log the actor's track to `ground_truth/objects.csv`.
4. The localizer's accepted and rejected updates (`estimate/updates.csv`) are not in
   the section 6.1 contract. LC-3 and LC-4 cannot be scored without them: W3 should
   write the file (or publish a JSON topic the recorder can log).

# ROSA agent tools (AG-4)

Claude-written (2026-11-20). Text for the README and the report. The integration
lead pastes it in.

`project/agent/agent.py` is one ROSA agent (Ollama `qwen3:8b`, temperature 0,
16384-token context) that runs the whole job: it reads the plan, plans, asks
permission, starts lines and handles objects (AG-1). Positions are meters in
the drawing frame, which is the ROS `map` frame. The pose is the live
`/odometry/global` from the localizer. There is no dock offset any more.

The language model chooses which tool to call. It never answers a permission
question and never sets a speed or a pen state. Every question to the operator
is asked by code in `job_runner.py` and written to the job log (AG-3, decision
D4). Every tool checks its input in code and returns `refused` or `error` with
the reason (AG-6).

Shared motion gate. These checks run before any line or transit starts. Any one
of them refuses the motion:

- the drive status (`/pico/drive/status`) is older than 3 s;
- the battery is under 11.0 V;
- the pen stage reports a fault or is not homed;
- localization is not healthy: no `/odometry/global`, the last estimate is older
  than 1 s, the position standard deviation is above 5 cm (`LOC_MAX_STD_M`), or
  the robot is outside the drawing;
- the object detector is silent (no `/objects/unexpected` in the last 2 s).

| Tool | Source | What it does | Inputs | Outputs | Safety checks |
|---|---|---|---|---|---|
| `get_robot_pose` | `car_tools.py` | robot pose from the live localization | none | `x`, `y` (m), `heading_deg`, `std_m`, `age_s`, `frame`, `localization_ok`, `problem` | error if no `/odometry/global` has arrived; reports why localization is not healthy |
| `get_car_status` | `car_tools.py` | drive state, battery and pen state reported by the Pico (or the simulation) | none | `drive`, `battery_v`, `pen`, `age_s`, `ready`, `reason` | `ready` is false with the reason whenever the motion gate would refuse or a safety stop is on |
| `get_unexpected_objects` | `car_tools.py` | objects in the planned path that are not on the map, from `/objects/unexpected` | none | `objects` (`id`, `x`, `y`, `size_m`, `moving`, `distance_m`), `count`, `age_s`, `stale` | error if the detector has never published |
| `check_work_zone` | `car_tools.py` | whether the robot is inside the drawing and how far it is from the next line (or a given line) | optional `line_id` | `robot`, `pen_tip`, `inside_drawing`, `localization_ok`, `next_line`, `state` (arrived / in_zone / outside), `distance_m`, `target`, `line_state` | uses the live pose, never a position the model types in; error with the known ids for an unknown line |
| `plan_job` | `car_tools.py` -> W3 planner | plans the whole job (or only the given lines) without moving: order, transits, pen events, time | optional `line_ids` | `summary` (printed), `order`, `unplannable` (id and reason), `est_time_s`, `plan_sha256` | error for unknown ids; Done lines left out; Aborted lines resume from where they stopped; a line still Running from a crash is not planned; any planned point outside the drawing makes that line unplannable (SF-7) |
| `show_plan` | `car_tools.py` | the current plan and the next line | none | `summary`, `order`, `next_line`, `remaining_in_plan`, `unplannable`, `plan_sha256` | error if no plan has been made |
| `start_marking_job` | `car_tools.py` -> `job_runner.py` | the operator flow: plan, show the plan, then for each line ask `Draw L2 (0.80 m, from (x, y) to (x, y))? [y/n/skip/abort]`, draw the approved lines, and handle objects; when the job finishes, drive back to the dock with the pen up: unasked only if every line was drawn without a stop, otherwise after `Drive back to the dock ...? [y/n]`; never after an abort or Ctrl+C (`RETURN_TO_DOCK=0` turns it off) | optional `line_ids` (none = all lines) | `outcome`, `states`, `done`, `remaining`, `skipped`, `plan_sha256`, `return_to_dock` | refuses unknown ids; motion gate before the job, before each line and before the dock drive; the questions are asked in code, and each answer is logged before anything moves; the dock drive refuses while an object is reported, is watched like a line, and clears a stop only after a recorded yes; a stopped one asks `Dock drive: [r]etry / [s]tay here` |
| `mark_line` | `car_tools.py` -> `job_runner.py` | draws one line the operator already approved | `line_id` | executor result: `status` (done / aborted / stopped), `progress_m`, accuracy fields, `camera` summary; `operator_decision` if an object stopped it | refuses unknown lines, lines outside the drawing, Done lines, lines not in the plan or not plannable, and lines not Approved for the current plan's sha256 (an approval does not carry over to a changed plan); motion gate; one line at a time; stops the line if an object appears or localization goes unhealthy |
| `go_to_point` | `car_tools.py` -> navigation | pen-up transit to a point | `x`, `y` (m) | navigation result | refuses points outside the drawing; motion gate; refuses while an object is in the path; asks the operator `Drive to (x, y) with the pen up? [y/n]` in code |
| `stop_robot` | `car_tools.py` | stops at once | none | `stopped`, `pen: up`, `pose` | always allowed; stops the navigation executor, publishes zero `/pico/cmd_vel` and `0` (pen up) on `/pico/pen/cmd`; also runs on Ctrl+C (`interrupts.py`: the job ends, motion is refused and approvals are dropped until the next request), on any agent error and when the agent exits |
| `get_line_tuner_report` | `car_tools.py` -> `line_tuner.py` | what the line tuner has learned: mean camera score of every value of drawing speed, steering look-ahead and pen depth it has tried, the best of each, and the settings for the next line | none | `lines_scored`, `tryout`, `settings` (per setting: `best`, `values` with `lines` and `mean_reward`), `next_line` | read only; says `off` when the agent runs without `LINE_TUNER=1` or as a pen-up dry run |
| `get_planned_lines` | `floorplan_server.py` (MCP) | the active job's lines, from `maps/<plan>/mission.json` | none | per line: `id`, `type`, `start`, `end`, `length_m`, `points`; `warnings` | returns an error instead of crashing if mission.json is missing or malformed |
| `get_mission_info` | `floorplan_server.py` (MCP) | drawing bounds, dock pose, obstacles, landmarks, drawing checksum | none | `plan`, `sha256`, `bounds`, `dock`, `obstacles`, `landmarks`, `warnings` | read only |
| `get_line_status` | `job_memory_server.py` (MCP) | latest job-log state per line | optional `line_id` | per line: `outcome` (Planned / Approved / Running / Aborted / Done / Skipped), `progress_m`, `accuracy`; `completed_ids` | read only; a line never recorded is `unknown` |
| `get_job_summary` | `job_memory_server.py` (MCP) | what is done, left, skipped; resume points; last object event | none | `states`, `done`, `remaining`, `skipped`, `resume_points_m`, `running`, `last_object_event`, `plan_sha256` | read only |
| `get_job_events` | `job_memory_server.py` (MCP) | recent object events, operator answers, plans, start-up decisions or notes | `kind`, `limit` (1-50) | `events` | rejects an unknown kind or a limit out of range |
| `add_job_note` | `job_memory_server.py` (MCP) | adds a free-text note to the job log | `line_id`, `note` | the stored record | at most 500 characters; cannot change a line's state |

ROSA's built-in read-only ROS 2 tools (node, topic, service and parameter
lists, topic echo, logs) stay available. `ros2_param_set` and
`ros2_service_call` are removed, so the model cannot change parameters or call
services such as `/sim/insert_object`.

The Nov 9 tools `drive_straight`, `turn_in_place` and the EKF-steered
`go_to_point` are gone: driving now belongs to the navigation executor (NV-1).
The MCP tool `record_marking` is gone too, because it let the model write
Running, Done or Aborted itself. The job log still reads the Nov 9 records.

Every refusal is also written to the job log as a `note` record with
`source: "refusal"`, the tool name, its arguments and the reason (W6's scenario
S7 scores them).

## Line tuner (`line_tuner.py`, 2026-11-30)

With `LINE_TUNER=1` in the agent's environment (and no `PEN_DRY_RUN`), every drawn line is one
trial of a small learner. Before a line `job_runner.py` asks the tuner for the drawing speed,
the steering look-ahead and the pen depth and passes them to the navigator
(`Navigator.set_draw_settings`); after pen-up it scores the line from the camera's
`/line_check/summary` and tells the tuner:

    reward = ink_fill - 0.2 * waviness_rms_mm - 1.0 * (width std / width mean) - 0.1 * lost pen steps

The first nine scored lines follow a balanced try-out (orthogonal array L9, starting with the
old settings); after that each setting takes the value with the best mean reward plus a bonus
for values tried less often (UCB). The state is `agent/state/line_tuner.json`
(`LINE_TUNER_FILE`), every trial is appended to `line_tuner_episodes.jsonl` next to it, and the
job log's `accuracy` of a Done line holds the settings and the reward under `tuner`.
`python3 line_tuner.py --show` prints the table; `--set-depth N` after a new pen calibration;
`--reset` starts over. Lost pen steps need firmware that sends `/pico/drive/status[5..6]`
(source of 2026-11-30); without it that term is left out. A line the camera could not follow
(shorter than about 0.2 m, camera off, line stopped) is logged and not scored.
Without the tuner, `PEN_DEPTH_STEPS=N` in the environment gives the executor a fixed pen depth.

Roll-on (2026-11-30): the camera rides 0.135 m behind the pen, so at pen-up it has not seen the
end of the line. When a line check is running the executor therefore drives straight on up to
0.14 m with the pen up (less if the body would leave the sheet or come within 1 cm of a box),
then reverses to the line end, and the line check keeps judging pictures until the camera has
passed the end. The summary says how far it rolled (`roll_on_m`) and how much of the line's
end it did not see (`end_not_seen_m`). `ROLL_ON_M=0` switches the roll-on off. A stop during
the roll-on does not fail the line (the ink is complete); the result carries the reason in
`after_line_stop`. Start perception with `camera_url:=http://CAMERA_IP/capture` (photos, 5 a
second): the `:81/stream` address stalls the car's own data on the shared Wi-Fi channel.

## Navigation backend

`nav_adapter.py` runs W3's `navigation.api.Navigator` in the agent's process
(the in-process API, never the `/nav/execute_line` node). Before each plan it
restores the Done lines and the drawn intervals of aborted lines
(`nav.restore`), passes the objects the operator chose to plan around in the
`/objects/unexpected` format (`nav.add_obstacles`; W3 keeps the footprint at
least 0.20 m from them), and converts W3's `w3-job-plan/1` plan into the
agent's plan dict. `nav.clear_stop()` is called only right before a line the
operator approved. `--stub` uses `stub_nav.py` instead; the agent never falls
back to the stub by itself.

## Operator questions, all asked in code

| When | Question | Answers | What happens |
|---|---|---|---|
| before each line, after the whole plan has been printed | `Draw L2 (0.80 m, from (0.40, 0.70) to (1.20, 0.70))? [y/n/skip/abort]` (or `Resume L2 from 0.32 m ...`) | `y` records Approved and draws; `n` leaves the line for later; `skip` records Skipped; `abort` ends the job | every answer is logged with the plan's sha256 |
| an unexpected object (the robot has already stopped and lifted the pen) | `Unexpected object at (0.80, 0.70), 0.25 m wide, 0.30 m ahead. [w]ait and recheck / [p]lan around it / [s]kip this line / [a]bort job` | `w` waits up to 10 s; if the path is clear, it asks permission to resume, else asks again. `p` adds the object as an obstacle, re-plans the rest, prints what changed and the new plan, then asks the next permission. `s` records Skipped. `a` ends the job | the object and the decision are logged and published on `/job/state` |
| a moving object (a person) | as above, after `Waiting until the path is clear for 3 s...` | as above | the robot waits until nothing has been reported for 3 s, then still asks |
| a line stopped for another reason (executor error, localization lost) | `[r]etry from there / [s]kip this line / [a]bort job` | | the resume point is the progress the executor reported |
| at start-up, for a line still Running in the job log | `L2 was Running when the agent last stopped (last recorded 0.40 m). [r]esume it later / [d]one, it was finished / [s]kip it` | | the decision is logged |

Accepted answers: `y`/`yes`, `n`/`no`, `skip`/`s`, `abort`/`a`; for objects
`w`/`wait`, `p`/`plan`/`plan_around`, `s`/`skip`, `a`/`abort`; `yes` also means
retry or resume. Anything else is asked again; a closed input means `abort`.
When stdin is not a terminal (W6's scenario runner), every question and the
idle prompt `You>` end with a newline. Exact line patterns:

| Question | Pattern (Python regex, on the agent's stdout) |
|---|---|
| approval | `^Operator> (Draw\|Resume) (?P<line_id>L[\w-]+) .*\[y/n/skip/abort\]` |
| object | `^Operator> Unexpected object at .*\[w\]ait and recheck` |
| retry after a stop | `^Operator> \[r\]etry from there` |
| start-up, line left Running | `^Operator> (?P<line_id>L[\w-]+) was Running when the agent last stopped` |
| idle | `^You>\s*$` |

## Job log (AG-5)

Each job folder holds a `job_log.jsonl` with one JSON record per line. A state
record stores the state under `outcome`, as the Nov 9 records did, so old logs
read unchanged. The record kinds are:

- `state`: Planned, Approved, Running, Aborted, Done, Skipped. Done records
  carry `accuracy.executor` (end error and lateral error from the line
  executor), `accuracy.camera` (a summary of `/line_check` during the line) and
  `accuracy.line_check_summary` (W4's `/line_check/summary` for the line).
- `answer`: each operator answer.
- `object`: an unexpected object and the operator's decision.
- `plan`: the plan's sha256, the drawing's sha256, the line order, the
  unplannable lines and any extra obstacles.
- `startup`: the start-up decision about a line left Running.
- `note`: a free-text note.

Code enforces the state transitions. Done is final, and Running can only follow
Approved.

## Job state for the web page (AG-7)

`/job/state` (`std_msgs/String`, JSON, reliable, transient local) is published
once a second and on every change. W1's job page shows `plan`, `state` (the
job: idle, planned, waiting_for_operator, running, stopped, finished, aborted),
`current_line`, `pose`, `last_object_event` and `lines` (`[{id, status,
progress_m, length_m}]`, status `Unplannable` for lines the plan could not
include). The message also carries `states` (the same per-line status as a
dict), `order`, `mission_sha256`, `plan_sha256` and `stamp`.

## Topics the agent reads and writes

| Topic | Direction | Use |
|---|---|---|
| `/odometry/global` | read | live pose in the map (drawing) frame; age and covariance give the localization gate |
| `/pico/drive/status` | read | drive state, battery, pen state for the motion gate |
| `/objects/unexpected` | read | objects in the path (x, y is the centroid of the visible face); stops a running line and starts the operator question |
| `/safety/status` | read | W4's reason and `person_clear_in_s`, shown while a person is waited out |
| `/line_check` | read | per-frame line check, condensed into `accuracy.camera` |
| `/line_check/summary` | read (latched) | W4's per-line summary, stored as `accuracy.line_check_summary` with the line's result |
| `/pico/pen/cmd` | write | `0` (pen up), only from `stop_robot` and the other stop paths |
| `/pico/pen/cmd` | write (navigation executor) | `1` pen down, `0` pen up, and `200 + n` just before a pen-down: pen depth n steps below the top stop (line tuner or `PEN_DEPTH_STEPS`) |
| `/pico/cmd_vel` | write | zero velocity, only from the stop paths |
| `/job/state` | write | job state for the web page |

The active job is the one in `maps/active_plan.json` (written by the web page's
activate button), unless `MISSION_JSON` or `JOB_DIR` is set. The mission is
validated with W1's `floorplan.mission.load_mission()`. The job log is
`job_log.jsonl` beside `mission.json`.

## Commands that bypass the model

`/status`, `/plan`, `/mark [all | L1 L2 ...]` (the same coded flow as
`start_marking_job`), `/stop`, `/quit`.

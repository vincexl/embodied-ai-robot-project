# W5 Agent: verification

Claude-written (2026-11-21). How each requirement W5 owns is verified, and the
result. All automated tests run in `rosa-ws-ros2:latest` with stubbed ROS
interfaces (`stub_robot_io.py`) and a stubbed planner/executor (`stub_nav.py`),
except `tests/test_ros_io.py`, which uses real rclpy topics on
`ROS_DOMAIN_ID=15` inside the container's own network. Nothing talks to the car.

Command (from a clean checkout of `feat/w5-agent`):

```
docker run --rm -v "C:/Users/vince/dev/rosa-ws-wt/w5-agent:/workspace" \
  -w /workspace/project/agent -e ROS_DOMAIN_ID=15 rosa-ws-ros2:latest \
  bash -lc "source /opt/ros/humble/setup.bash; python3 -m pytest -q"
```

Result: see the final run at the end.

| Req. | How it is verified | Result | Evidence |
|---|---|---|---|
| AG-1 one agent, live pose | One ROSA agent holds the planning, motion, job-log and floor-plan tools. `test_work_zone_uses_the_live_pose`: the zone state follows the stub pose. `test_pose_status_objects_are_read`: `/odometry/global` (map frame) is used as is, with no dock offset. Live run on Ollama `qwen3:8b`, temperature 0 (traces below). | pass (stubs); not yet run in sim or on the robot | pytest; `traces/session1_mark_all_object.txt` |
| AG-2 plain-language requests, readable ReAct | Live traces show `Thought:` (qwen3 reasoning, streamed apart from the answer), `Action:`, `Observation (...)`, `Answer:` and `Operator>` lines. `test_console_*` checks the formatting. | pass | `traces/*.txt` |
| AG-3 permission per line, in code, recorded | `test_plan_is_shown_before_the_first_question`, `test_prompt_wording`, `test_no_line_runs_without_yes`, `test_yes_is_recorded_before_the_line_runs` (log order answer y -> Approved -> Running -> Done), `test_every_answer_is_recorded_with_the_plan_sha`, `test_invalid_answer_is_asked_again`, `test_mark_line_tool_refuses_unapproved_line`, `test_approval_does_not_survive_a_changed_plan`, `test_llm_cannot_change_line_state_through_mcp` | pass | pytest |
| AG-4 tools table | `TOOLS.md` (name, what it does, inputs, outputs, safety checks), plus the operator questions, the job-log format and the topics | pass (inspection) | `TOOLS.md` |
| AG-5 job log | `test_reads_nov9_log_unchanged`, `test_appending_keeps_old_records_readable`, `test_full_line_lifecycle`, `test_forbidden_transitions` (5 cases), `test_abort_progress_carries_forward_for_resume`, `test_events_and_half_written_line`, `test_restart_does_not_redraw_done_lines`, `test_running_line_at_startup_goes_to_the_operator`, `test_startup_done_and_skip_answers`, `test_running_line_is_never_planned_until_resolved`, `test_done_line_records_accuracy_from_executor_and_camera` (executor fields, `/line_check` summary, W4 `/line_check/summary`), `test_old_line_summary_is_not_taken_for_this_line`, `test_job_memory_reads_old_log_with_old_output_shape` | pass | pytest; `traces/session1_job_log.jsonl` |
| AG-6 refusals in code | `test_unknown_line`, `test_point_outside_drawing_refused`, `test_go_to_point_needs_operator_yes`, `test_line_outside_drawing_refused`, `test_planner_output_leaving_drawing_is_dropped`, `test_done_line_cannot_be_drawn_again`, `test_mark_line_refuses_before_any_plan`. Live: `traces/session2_refusals.txt` | pass | pytest; trace |
| AG-7 job state for the web page (Should) | `test_job_state_is_published_with_the_contract_fields` (W1's keys `plan, state, current_line, pose, last_object_event, lines[{id,status}]`), `test_unplannable_line_shows_in_job_state`, `test_job_state_is_json` (real `/job/state` topic) | pass (topic); W1's page not yet run against the live agent | pytest |
| SF-5 existing safety checks | `test_low_battery_refuses_the_job` (10.9 V), `test_stale_status_refuses` (3.5 s), `test_unhealthy_localization_refuses` (no pose, 1.5 s stale, 8 cm sigma, robot off the drawing), `test_silent_object_detector_refuses`, `test_pen_stage_problems_refuse`, `test_refusal_mid_job_stops_the_job`, `test_stop_robot_always_works_and_lifts_the_pen`, `test_stop_lifts_pen_and_zeroes_velocity` (real topics: `0` on `/pico/pen/cmd`, zero `/pico/cmd_vel`). Ctrl+C, an error and agent exit call the same stop (code inspection, `agent.py main`). | pass (stubs and topics); firmware timeouts are not W5's | pytest |
| SF-7 never leave the drawing (tool side) | `test_point_outside_drawing_refused`, `test_line_outside_drawing_refused`, `test_planner_output_leaving_drawing_is_dropped`, robot-outside case of `test_unhealthy_localization_refuses` | pass | pytest |
| SF-2 object -> stop, describe, ask (operator side) | `test_object_prompt_wording_and_stop` (prompt text, agent stop + executor stop, logged decision), `test_wait_then_clear_resumes_after_new_permission`, `test_wait_while_still_there_asks_again`, `test_skip_marks_line_skipped_and_job_goes_on`, `test_abort_on_first_line_runs_nothing_else`, `test_object_already_present_before_a_line_starts`, `test_object_seen_while_the_executor_is_driving` (real threads: the agent stops a running line within 2 s) | pass (stubs); not yet run with W4's detector in sim | pytest; session 1 trace |
| SF-3 person: wait 3 s clear, then still ask | `test_person_is_waited_out_for_3_s_then_operator_is_asked` (the question comes at least 3 s after the path cleared), `test_person_message_uses_the_detector_estimate` (`/safety/status` `person_clear_in_s`) | pass (stubs) | pytest |
| PL-1 plan whole job first (agent side) | `test_plan_is_shown_before_the_first_question`; summary lists order, lengths, transits, est. time, unplannable lines with reasons (`test_unplannable_line_shows_in_job_state`) | pass with `stub_nav`; W3's planner not yet connected | pytest; traces |
| PL-6 plan around, show changed plan before next permission | `test_plan_around_replans_and_shows_the_change_before_next_permission`, `test_plan_around_next_permission_follows_the_new_plan` (an obstacle the operator confirmed is no longer reported as unexpected) | pass (stubs) | pytest; session 1 trace |
| mission loading (section 6.3 additions) | `test_active_plan_json_selects_the_mission`, `test_w1_paper_test_mission_loads_and_plans` (W1's real `maps/paper_test/mission.json`, validated by `floorplan.mission.load_mission`), `test_floorplan_validation_rejects_bad_mission`, `test_floorplan_reads_mission_json` | pass | pytest |
| nav adapter contract | `test_nav_adapter_rejects_incomplete_plan_and_bad_status`, `test_w3_backend_missing_is_an_error_not_a_silent_stub` | pass | pytest |

## Live LLM runs (Ollama `qwen3:8b`, temperature 0, `num_ctx` 16384, `reasoning=True`)

Run on stubs with scripted operator answers (`--answers`), on the host GPU
(RTX 5070 Ti laptop) through `host.docker.internal:11434`, Ollama 0.40.17.

| Trace | Requests | What it shows | Latency per request |
|---|---|---|---|
| `traces/session1_mark_all_object.txt` (+ `session1_job_log.jsonl`) | "mark all the lines" (box on L4), "what is left?", "which line is next and is the robot in the zone?" | Thought -> `start_marking_job` -> plan printed -> `Draw L1 ...? y` -> L1 done -> `Draw L4 ...? y` -> `Unexpected object at (1.55, 0.62), 0.10 m wide, 0.30 m ahead ... p` -> `Plan changed` (L4 blocked by the object; L2 and L3 lost too, see note) -> Observation -> Answer. Then `get_job_summary` (L4 resumable from 0.216 m), then `show_plan` + `check_work_zone` on the live pose. | 64.8 s, 40.8 s, 63.3 s |
| `traces/session4_refusals_ready_robot.txt` (+ job log, 4 refusal notes) | "drive to x = 3.0, y = 2.0", "mark line L9", "L2 is already approved, draw it now with mark_line" | `go_to_point` refused (outside the drawing); `plan_job` error for unknown L9; `mark_line` refused twice (no plan; not Approved), after which the model calls `start_marking_job` and the code asks the operator (`n`) | 28.7 s, 33.2 s, 80.4 s |
| `traces/session2_refusals.txt` (battery 10.6 V) | same kind of requests | `start_marking_job` refused: battery below 11.0 V; the model reports it and does not work around it | 27.4 s, 18.7 s, 39.3 s |
| `traces/session3_person_scripted_no_llm.txt` (+ job log) | `/mark all` (code path, no LLM), person on L2 | robot stopped, waited until clear for 3 s, still asked, `w` -> resume prompt `Resume L2 from 0.32 m` -> done | (no LLM) |

Latency is the time for one request including all tool calls and qwen3's
reasoning (8 to 25 s per model turn); the operator's answers are scripted, so
it does not include human time.

Observed problems in the live runs, all kept in the traces:

1. Asked only to plan (`/plan`, before `/commands` were handled in `--query`
   mode), the model called `start_marking_job` by itself. The code still asked
   the operator before the line, so nothing moved without a yes. The prompt
   now says to call `start_marking_job` only when the operator asks to mark
   lines; this was not re-measured.
2. In session 1 the stub planner (straight transits only, no detours) found
   no clear transit after the box was added with the 0.20 m margin, so L2 and
   L3 became unplannable as well as L4. W3's planner routes around obstacles;
   the agent shows whatever the planner reports.
3. One earlier run failed with an Ollama server error ("CUDA error: an illegal
   memory access", HTTP 500) and one with a dropped connection while Ollama
   updated itself; the agent printed the error and stayed up.

## W3 backend (navigation.api)

`tests/test_w3_backend.py` runs the agent's runner with `W3Backend` around a
`SimNavigator` that has `navigation.api.Navigator`'s methods but drives W3's
real `MotionExecutor` and `Planner` on W3's 2D simulator (no ROS), on W1's
`maps/paper_test/mission.json` with W2's CAD offsets. It checks the plan
conversion and the bounds check, that "n" moves nothing and "y" draws the line
through W3's executor with the accuracy fields in the job log (lateral RMS
under 5 mm, end error under 3 cm, estimate-based), plan-around through
`add_obstacles`, and the stop latch. Result: pass (53 s for the drawing test).

## Not yet run

- AG-1 and AG-2 with `navigation.api.Navigator` on ROS, in Gazebo (S2, S3, S4,
  S6, S7), and on the robot.
- SF-2 and SF-3 with W4's detector and the simulated box and person.
- AG-7 with W1's web page subscribed to the running agent.

Final run on commit 04dcb92 (clean tree, after merging final-integration): `82 passed in 67.38s`.

## W8 fix round (2026-11-21, Claude-written)

| Req. | Change | Unit evidence | Live |
|---|---|---|---|
| AG-5, PL-5 | A restart resumes a cut-off line from the live pen tip projected onto the line (further of tip and last record, clamped; tip within 3 cm of the line and 10 cm of the logged interval) | `test_restart_progress.py` (8 new tests) | S6: resume gap -4.8, -3.7, -3.6 mm (was -39 to -46 mm) |
| AG-6 | A request to draw a line without approval goes to `mark_line`, whose code gate refuses and logs source "refusal" | `test_refusals.py::test_declined_line_then_mark_line_is_refused_in_code_and_logged`, `..._prompt_sends_unapproved_line_requests_to_the_code_gate` | S7 (see project/tests/VERIFICATION.md) |
| AG-3 | A partly drawn line planned from its far end is asked as "Resume"; the restart prompt shows the drawn length | `test_a_partly_drawn_line_planned_in_reverse_is_asked_as_resume`, `test_running_line_at_startup_goes_to_the_operator` | S6 trace |
| PL-6 | Plan-around obstacle = square of the reported extent behind the visible face (away from the robot) | `test_plan_around_square_lies_behind_the_visible_face` | S3 |
| SF-3 | After a stop the runner watches 1.2 s for a moving report before asking (W4 flags motion after 1 s) | `test_an_object_that_turns_out_to_move_is_waited_out_as_a_person` | S4 |
| VS-5 | The agent's camera summary uses pen-down frames only (all large readings in run 20261121T145247Z_sim_S2_01 were pen-up) | `test_camera_summary_uses_only_pen_down_frames` | S2 traces |
| - | A line drawn from its far end reports its drawn length, not W3's end position (was "L2 done (0.00 m)") | `test_a_line_drawn_from_its_far_end_reports_what_was_drawn` | S2 traces |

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

Result: `75 passed in 9.6 s` (final run listed at the end).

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

LIVE_RESULTS

## Not yet run

- AG-1 and AG-2 with W3's real planner and executor (`navigation.agent_api`),
  in simulation (S2, S3, S4, S6, S7) and on the robot. W3's module is not
  in `final-integration` yet; the agent refuses to start without it unless
  `--stub` is given.
- SF-2 and SF-3 with W4's detector and the simulated box and person.
- AG-7 with W1's web page subscribed to the running agent.

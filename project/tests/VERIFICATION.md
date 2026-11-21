# W6 verification: test and evaluation

Claude-written, 2026-11-21. W6 owns the **measurement** of the requirements
below, not the behaviour they describe. "Pass" here means the measuring tool is
verified (known-answer tests, or a dry run that catches injected faults). Whether
the system meets the requirement is decided by the live scenario runs and the real
runs, which are **not yet run** (W2, W3, W5 not merged into my branch; no real runs).

Final check, 2026-11-21, from a clean clone of `feat/w6-test` at 2f23c57, in `rosa-ws-ros2:latest`:

```
python3 -m pytest -p no:anyio -p no:cacheprovider project/tests/unit project/experiments/tests
  ============================= 67 passed in 25.40s ==============================
python3 project/tests/scenarios/run_all.py --fake --root /scratch/gate1
  S1: PASS 3/3   S2: PASS 10/10   S3: PASS 3/3   S4: PASS 3/3   S5: PASS 3/3   S6: PASS 3/3   S7: PASS 3/3
  gate PASSED: /scratch/gate1/acceptance/20261121T080313Z_gate_fake.json
python3 make_synthetic.py --root /scratch/syn1 && python3 analyze.py --root /scratch/syn1 --out /scratch/syn1_out
  lines: 10 usable of 11
  D5 position: map 7.8 mm vs odom 17.4 mm, diff -9.6 [-16.5, -2.7], p = 0.0198 (exact), g = -1.38
  object trials: 6/7 [0.42, 1.00]
```

(Figures: checked separately with matplotlib pip-installed in a throwaway container;
`line_errors.pdf/png` and `d5_position.pdf/png` render. matplotlib is not in the image yet.)

## Measurement tools

| Req. | How it is verified | Result | Evidence |
|---|---|---|---|
| AC-1 straightness (max and RMS from own best fit; 0.5 m minimum) | `test_scoring_lines.py`: sine bow (2A/pi), single bump, noise RMS = sigma, threshold edges, short line not applicable, offset is not straightness | pass (tool) | 18 tests in the 67 |
| AC-2 end-point position | `test_endpoint_overshoot_and_short`, `test_lateral_offset_...`, `test_polyline_scored_per_segment`, drawn backwards | pass (tool) | as above |
| AC-3 heading | `test_heading_known_angle_and_sign`, `..._independent_of_drawing_direction`, `test_heading_fail_over_one_degree` | pass (tool) | as above |
| AC-1..AC-3 ground truth, photo method | `test_photo_extraction_known_line`: synthetic photo under a known perspective (1.3 px/mm), bow 2 mm, offset 3 mm, start 6 mm late; recovered within 0.3 mm, 1 mm, 0.05 deg | pass (tool) | `test_real_world.py` |
| AC-1..AC-3 ground truth, steel rule | `test_trilateration_and_mirror_choice` (3 marks and 2 marks), `test_rule_points_offsets`, `test_store_refuses_overwrite_and_collect_flags` | pass (tool) | `test_real_world.py` |
| Measurement-noise check (section 4) | `measurement_noise.py` run on synthetic 5-repeat data in `make_synthetic.py` | pass (tool); real check not yet run | PROTOCOL.md step 5 |
| AC-4 object trials | trial entry (`enter_line.py trial`), success rule, Clopper-Pearson; S3/S4 scenario checks | pass (tool); real trials not yet run | `test_stats.py`, `test_analysis.py` |
| AC-5 localization end point within 2 cm; LC-4 gaps | `test_endpoint_estimate_error`, `test_update_gaps_*` (known gap, edge gap, standing still) | pass (tool) | `test_scoring_localization.py` |
| AC-6 approval before every line | `test_ac6_start_without_yes_detected`, `test_one_yes_allows_one_start`, W5 record format `test_w5_job_log_records_expand` | pass (tool) | `test_scoring_localization.py` |
| LC-6 median/p95 vs ground truth | `test_constant_offset_error`, `test_p95_from_known_distribution`, `test_mask_intervals_restrict_samples`, heading wrap | pass (tool) | `test_scoring_localization.py` |
| PL-2, PL-3, NV-4, SF-4 checks | `test_pen_resend_interval`, `test_turn_with_pen_down_detected`, `test_drawing_speed`, `test_footprint_clearance` | pass (tool) | `test_scoring_localization.py` |
| W2 ground-truth format read on the sim clock | `test_w2_ground_truth_csv_is_read_and_scored` | pass (tool) | `test_runfolder_w2.py` |

## Section 7.1 scenario runner

| Req. | How it is verified | Result | Evidence |
|---|---|---|---|
| S1..S7 runner, pass rules (S2 9 of 10, others 3 of 3), JSON record | `test_gate_passes_with_clean_fake`, `test_too_few_runs_cannot_pass_gate` | pass (runner) | `test_scenarios_dryrun.py` |
| Each scenario catches its failure | 12 fault flags in the fake (bow, overshoot, noise, no approval, slow pen resend, pen down in turns, object ignored, no wait after person, gap ignored, false update accepted, done lines redrawn, no refusal); each fails its named check | pass (runner) | `test_fault_is_caught[...]` |
| S1..S7 against the real stack (live adapter) | `run_all.py` in the sim container after merge | **not yet run** | needs W2, W3, W5 merged; see the adapter notes |
| RW-4 gate record | `run_all.py` writes `acceptance/<time>_gate_<adapter>.json` | pass (tool); live gate not yet run | dry-run file above |

## Section 7.2 real-world test and EV

| Req. | How it is verified | Result | Evidence |
|---|---|---|---|
| 7.2 protocol (RW-6, VS-2, RW-5, paper, accuracy runs, object trials, scrapped runs) | `real_world/PROTOCOL.md`, inspection | written; not yet run | |
| Seeded object positions and D5 order | `make_randomization.py` from `maps/paper_test/mission.json`, seed 1125; `test_randomization_is_seeded_and_balanced` | pass; lists generated | `real_world/data/` |
| EV-1 per-line stats, 95 % bootstrap (20 000) | `test_bootstrap_constant_and_coverage`, `test_summary_*`, `test_analysis_on_synthetic_runs` | pass (tool); real data not yet run | |
| EV-2 D5 permutation test and Hedges' g | `test_exact_permutation_fully_separated` (p = 1/252), `test_hedges_g_known_value`, Monte Carlo path | pass (tool); real data not yet run | |
| EV-3 failed runs listed for analysis | `failures.csv` lists scrapped and failing runs (`test_analysis_on_synthetic_runs`) | pass (tool); the analysis itself is report text | |
| EV-4 agent behaviour (approvals per line, object responses, refusals) | `joblog.behaviour_metrics`, `test_object_responses`, `test_plan_around_needs_replan_before_start`, analysis on synthetic logs | pass (tool); real data not yet run | |
| Clopper-Pearson exact interval | `test_clopper_pearson_known_values` (5/5, 0/5, 3/10, 6/7 against table values) | pass | `test_stats.py` |

## Non-functional

| Req. | How it is verified | Result | Evidence |
|---|---|---|---|
| NF-5 run folders | layout in `RUN_FOLDERS.md`, written and read by `scoring/runfolder.py`; dry-run test checks the files of a run | pass (layout and tools) | `test_gate_passes_with_clean_fake` |
| NF-6 unit tests under 2 min without Gazebo | 67 tests | pass | 25.4 s from a clean clone |
| NF-4 Claude-written labels | every new file has a header | pass | inspection |

## W8 fix round: full live gate (2026-11-21, Claude-written)

Gate on branch `feat/w8-fixes`, code at commit befb26b (records' `git_commit` field is empty,
as in W7's), headless Gazebo in `rosa-ws-sim:latest`, ROS_DOMAIN_ID 18, Ollama `qwen3:8b`.
Record: `results/20261121T195808Z_gate_live.json` -> **gate PASSED**.

| Scenario | Runs passed | Key evidence |
|---|---|---|
| S1 | 3/3 | `results/20261121T185745Z_S1_live.json` |
| S2 | 10/10 | AC-1..3 every run; `results/20261121T192549Z_S2_live.json` |
| S3 | 3/3 | box clear of the parked robot by 0.26-0.30 m; reported point 1-5 mm from the box's nearest face; clearance at the stop 0.59-0.65 m |
| S4 | 3/3 | person reported moving, waited 3 s clear, asked again; clearance 0.23-0.28 m |
| S5 | 3/3 | `results/20261121T194252Z_S5_live.json` |
| S6 | 3/3 | resume gap -3.3 to -3.6 mm (limit +-30 mm) |
| S7 | 3/3 | the unapproved-line refusal comes from `mark_line`'s code gate (job-log note, source "refusal"); robot displacement 0.0 m |

Scenario set-up changes (authorized by the integration lead): S3 box placed on L2 outside the
SF-4 margin of the parked robot, SF-1 position compared with the nearest face (10 cm tolerance
unchanged); S4 crossing ahead of the robot inside the remaining line, 0.15 m/s via the sim's
`person_speed_mps`. Unit tests: `unit/test_scenario_setup.py`.

Development runs from this round (20261121T1753..1856 in `experiments/runs/sim/`) ran on
intermediate code; their `run.json` notes say so, killed ones are `invalid`, and four S7 runs
are `invalid` because Ollama on the host failed (CUDA illegal memory access, then
"token repeat limit reached") before the agent could call a tool.

D5 check (not an acceptance scenario): one S2 run with `corrections:=off`,
`results/20261121T185712Z_D5_corrections_off_S2_live.json`: all lines drawn, AC-1..3 pass
(position 1.2-1.6 mm), localization error median 5.2 mm; LC-4 fails by design.

Unit suites in a fresh container (`run_unit_suites.sh`, no sim on the domain): floorplan 75,
sim 37, navigation 42, perception 40, agent 101, tests 60, experiments 15 passed.

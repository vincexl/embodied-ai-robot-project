# Rubric check: final deliverables

Claude-written, 2026-11-21 (W6). One row per grading criterion of the four final
deliverables (code, demo, report, slides), in our own words, with the evidence that
should satisfy it and where that evidence will live. Status: **ready** (exists now),
**planned** (the tool or procedure exists; the content needs real runs or writing),
**open** (nobody owns it yet). Update the status as items land.

## Code (repository)

| Criterion (paraphrased) | Evidence that satisfies it | Where | Owner | Status |
|---|---|---|---|---|
| README lets a stranger set up and run it from a fresh clone, with hardware, exact model names and expected output | README: hardware list, Docker build, `ollama pull qwen3:8b`, sim and real commands with sample output; a fresh-clone test recorded | `README.md`; fresh-clone log in `project/tests/VERIFICATION.md` | lead | ready (README rewritten 2026-11-21 with a sample session; fresh clone of `final-integration` f428f97 ran all 7 unit suites, 334 passed, in `rosa-ws-sim:latest`. Image build from scratch not re-timed.) |
| All code present, organized, readable | one folder per workstream, labelled Claude-written headers, unit tests per folder | `project/*/` | all | ready |
| Every ROSA tool documented with inputs, outputs and safety checks | the tools table (AG-4) | `project/agent/TOOLS.md`, summarized in README | W5 | ready |
| Raw data and the scripts that make the tables and figures, with rerun instructions | run folders (CSV/JSON), `collect_runs.py`, `analyze.py`, `make_randomization.py`; the earlier study's `square_runs.csv` and `phase1_analysis.py` | `project/experiments/runs/`, `project/experiments/README.md`, `project/localization/results/` | W6 | ready (tools), planned (real data) |
| Clean repository: no secrets or large generated files, a `.gitignore`, link opens | `wifi_config.h` ignored, example file present, sim bags ignored, link checked in a private window | `.gitignore`, `project/pico2w_lidar_bridge/wifi_config.example.h` | lead | ready locally (2026-11-21: no `wifi_config.h`, certificates or credentials tracked; `certs/` and run bags ignored; `.git` 27 MB). Open: push to GitHub and check the link in a private window. |

## Demo video (3 to 5 min)

| Criterion (paraphrased) | Evidence that satisfies it | Where | Owner | Status |
|---|---|---|---|---|
| A typed command, visible reasoning, and the robot finishing the task | screen recording of the agent terminal ("mark all the lines") beside phone video of the real car drawing | video; command script in the demo plan | lead | planned |
| Multi-step ReAct loop with tool calls and their results readable | the plan, the per-line approval, `execute_line` results in the terminal at a readable font size | video | W5, lead | planned |
| Real robot shown, result stated honestly, one failure explained | real car on the paper; the measured numbers from `analyze.py` stated; one failed run from `failures.csv` explained | video; `project/experiments/analysis/output/failures.csv` | W6 (numbers), lead | planned |
| Approval and safety behaviour shown; no secrets on screen | approval prompt, a refusal (S7 type request), an object trial stop and question; no `wifi_config.h` | video | lead | planned |
| Narrated, readable, 3 to 5 minutes, cuts declared | narration script, timing check | video | lead | planned |

## Report (IEEE template)

| Criterion (paraphrased) | Evidence that satisfies it | Where | Owner | Status |
|---|---|---|---|---|
| Abstract and introduction: problem, goal, contributions, research questions | RQ: line accuracy against D1; D5 comparison; object handling | report | lead | planned |
| Related work compared with ours, 5+ credible sources including evaluation methods, working citations | add sources on bootstrap intervals, permutation tests and Clopper-Pearson intervals to the existing set | `mybib.bib` | lead | planned |
| System overview: architecture, tools with safety checks, an example ReAct trace, repository link | architecture figure, tools table, trace from a real run's `operator/agent_console.jsonl` | report; run folders | lead, W5 | planned |
| Experiments repeatable: hypotheses, setup, metrics and ground truth, procedure, analysis plan, confounders | D1 metrics (scoring/lines.py definitions); ground truth by steel rule or photo against reference marks; measurement-noise check; seeded order (seed 1125) and object points; analysis plan fixed in `analyze.py`; confounders: battery (logged per run), paper flatness (mark check), line identity (balanced across conditions) | `project/experiments/real_world/PROTOCOL.md`, `make_randomization.py`, `analysis/analyze.py` | W6 | ready (protocol), planned (text) |
| Results: complete tables and figures, correct statistics with intervals and effect sizes, failure analysis, threats to validity | `tables/line_accuracy.tex`, `d5_comparison.tex` (exact permutation p, Hedges' g, CI of the difference), `trials_agent.tex` (Clopper-Pearson), `figures/line_errors.pdf`, `d5_position.pdf`, `failures.csv`, measurement noise; sim acceptance records | `project/experiments/analysis/output/`, `runs/acceptance/` | W6 | ready (tested on synthetic data), planned (real data) |
| Conclusions follow from the evidence, with limits and future work | numbers from `summary.json` only; limits: small n, one paper layout, lidar height (SF-6), measurement noise | report | lead | planned |
| Clear writing, numbered and referenced figures and tables | the generated tables carry captions and labels | report | lead | planned |

## Slides (8 plus title)

| Criterion (paraphrased) | Evidence that satisfies it | Where | Owner | Status |
|---|---|---|---|---|
| Problem, motivation and a specific goal early | goal stated with the D1 numbers | slides 1-2 | lead | planned |
| Architecture diagram, the custom tools and one Thought-Action-Observation trace | same figure and trace as the report | slides 2-3 | lead | planned |
| Sound design and real results with uncertainty; claims match data | hypotheses and metrics slide; `line_errors.png` and `d5_position.png` with the p-value and g in the title | slides 4-5; `analysis/output/figures/*.png` | W6 (figures), lead | ready (figures render), planned (real data) |
| Honest failures with causes and next steps | one failed run from `failures.csv`, cause, change made | slide 6 | lead | planned |
| Readable, within the slide limit, sources cited | short text, author-year citations | slides | lead | planned |

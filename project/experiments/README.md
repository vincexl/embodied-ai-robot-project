# Experiments: real-world test and analysis

Claude-written, 2026-11-21 (W6). Raw data are the run folders
(`runs/`, layout in `project/tests/RUN_FOLDERS.md`); everything else is made from them.

## The report's tables (2026-12-07)

The final runs were measured from photos rather than with the steel-rule
workflow below, so the report's tables come from these scripts (commands and
expected output in the root README, section "Experiments: data and analysis"):

```
analysis/gate_table.py           Experiment B: simulation gate table, from runs/acceptance/
analysis/agent_table.py          Experiment D: agent and safety table, from the real sessions'
                                 agent_trace.txt and job_log.jsonl
runs/real/factory3_20261130/measured/rerun.sh   Experiment C, run 1, photo of Nov. 30
runs/real/factory4_20261201/measured/rerun.sh   Experiment C, runs 1 and 2, photo of Dec. 1,
                                                and the overlay figure
../localization/scripts/phase1_analysis.py      Experiment A: the square study
```

The pipeline below (randomized line runs and object trials) was built for the
planned real-world test; its randomized object trials were not run.

```
real_world/PROTOCOL.md           operator checklist for the real-world test (section 7.2)
real_world/make_randomization.py seeded run order (D5) and object-trial points -> real_world/data/
real_world/enter_line.py         new run folder, steel-rule or photo measurement, scrap, object trial
real_world/extract_line_photo.py measure lines from a square-on photo (four reference marks)
real_world/measurement_noise.py  the same line measured five times
real_world/collect_runs.py       run folders -> data/lines_real.csv, data/trials_real.csv (with flags)
analysis/analyze.py              tables, figures, summary.json, failures.csv -> analysis/output/
analysis/stats.py                bootstrap, exact permutation test, Hedges' g, Clopper-Pearson
analysis/make_synthetic.py       synthetic run folders for testing (not data)
runs/                            the run folders (sim/, real/, acceptance/)
```

## Rerun the analysis

In the ROS 2 container (needs matplotlib for the figures, see `project/tests/DEPENDENCIES.md`):

```
cd /workspace/project/experiments/real_world && python3 collect_runs.py
cd ../analysis && python3 analyze.py
```

Expected output: the per-condition line accuracy, the D5 comparison
(`p = ...`, `g = ...`), the object-trial success with its interval, and
`analysis/output/` with `tables/*.tex`, `figures/*.pdf|png`, `summary.json` and
`failures.csv`.

To try it before any real run, on synthetic folders outside `runs/`:

```
python3 make_synthetic.py --root /tmp/w6_synthetic
python3 analyze.py --root /tmp/w6_synthetic --out /tmp/w6_out
```

## Simulation acceptance (S1..S7)

```
python3 /workspace/project/tests/scenarios/run_all.py          # live, in the sim container
python3 /workspace/project/tests/scenarios/run_all.py --fake   # dry run of the runner itself
```

Records go to `runs/acceptance/`. Tests: `python3 -m pytest -p no:anyio project/tests/unit project/experiments/tests`.

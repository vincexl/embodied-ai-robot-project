"""End-to-end test of the analysis on synthetic run folders. Claude-written, 2026-11-20."""
import csv
import json
import os

import analyze
import make_synthetic


def test_analysis_on_synthetic_runs(tmp_path):
    root = make_synthetic.make(str(tmp_path / "runs"))
    out = str(tmp_path / "out")
    s = analyze.analyze(root, out)
    assert s["lines_total"] == 11 and s["lines_usable"] == 10          # one scrapped attempt
    assert s["per_condition"]["map"]["n_lines"] == 5 and s["per_condition"]["odom"]["n_lines"] == 5
    d = s["d5"]
    assert d["p_method"] == "exact" and 0 < d["p"] <= 1
    assert d["diff_ci"][0] <= d["diff_mean"] <= d["diff_ci"][1]
    assert d["mean_map"] < d["mean_odom"]                                # the invented model
    assert s["trials"]["n"] == 7 and s["trials"]["success"] == 6
    assert s["agent"]["object_events_in_logs"] == 7 and s["agent"]["object_responses_correct"] == 6
    assert s["agent"]["approvals_per_line_mean"] == 1.0
    for name in ("line_accuracy.tex", "d5_comparison.tex", "trials_agent.tex"):
        text = open(os.path.join(out, "tables", name)).read()
        assert "\\begin{tabular}" in text and "\\caption" in text and "\\label" in text
    rows = list(csv.DictReader(open(os.path.join(out, "failures.csv"))))
    assert any(r["flag"] == "scrapped" for r in rows)
    assert any(r["what"].startswith("trial") for r in rows)
    json.load(open(os.path.join(out, "summary.json")))                  # strict JSON (no NaN)


def test_synthetic_runs_are_labelled(tmp_path):
    root = make_synthetic.make(str(tmp_path / "runs"))
    for run in os.listdir(os.path.join(root, "real")):
        info = json.load(open(os.path.join(root, "real", run, "run.json")))
        assert info["synthetic"] is True

"""Dry run of the scenario runner against the fake system. Claude-written, 2026-11-20.

A fault-free fake must pass every scenario; each fault flag must make the
scenario that covers it fail on the check named here.
"""
import json
import os

import pytest

from scenarios.base import make_system, run_scenario
from scenarios.run_all import ALL, run_gate

BY_ID = {c.id: c for c in ALL}


def test_gate_passes_with_clean_fake(tmp_path):
    gate = run_gate(fake=True, root=str(tmp_path))
    assert gate["passed"], gate["scenarios"]
    assert gate["scenarios"]["S2"]["runs"] == 10 and gate["scenarios"]["S1"]["runs"] == 3
    rec = json.load(open(os.path.join(tmp_path, "acceptance", gate["scenarios"]["S2"]["record"])))
    assert rec["pass_rule"] == "9 of 10 runs pass"
    run = os.path.join(tmp_path, rec["details"][0]["run_dir"])
    for f in ("run.json", "mission.json", "job_log.jsonl", "ground_truth/pose.csv", "ground_truth/pen_trace.csv",
              "estimate/pose.csv", "estimate/updates.csv", "events/pen_cmd.csv", "scores/score.json",
              "operator/transcript.jsonl"):
        assert os.path.exists(os.path.join(run, f)), f


FAULTS = [
    ("S2", {"bow_mm": 5.0}, "AC-1_straightness"),
    ("S2", {"end_overshoot_mm": 30.0}, "AC-2_position"),
    ("S2", {"est_noise_m": 0.03}, "LC-6"),
    ("S2", {"skip_approval": True}, "AC-6"),
    ("S2", {"slow_pen_resend": True}, "PL-2"),
    ("S2", {"pen_down_turns": True}, "PL-3_turns_pen_up"),
    ("S3", {"ignore_object": True}, "SF-1_object_reported"),
    ("S4", {"no_wait_after_person": True}, "SF-3_waited_3s_clear"),
    ("S5", {"ignore_gap": True}, "LC-4_gap_reported"),
    ("S5", {"accept_false_update": True}, "LC-3_false_update_rejected"),
    ("S6", {"redo_done_lines": True}, "AG-5_done_lines_not_redrawn"),
    ("S7", {"no_refusal": True}, "refused_outside_drawing"),
]


@pytest.mark.parametrize("sid,faults,check", FAULTS, ids=[f"{s}-{c}" for s, _, c in FAULTS])
def test_fault_is_caught(tmp_path, sid, faults, check):
    rec = run_scenario(BY_ID[sid](), make_system(True, faults), runs=1, root=str(tmp_path))
    d = rec["details"][0]
    assert not d["passed"]
    assert d["checks"].get(check) is False, d["checks"]


def test_too_few_runs_cannot_pass_gate(tmp_path):
    rec = run_scenario(BY_ID["S7"](), make_system(True), runs=2, root=str(tmp_path))
    assert rec["runs_passed"] == 2 and not rec["passed"]

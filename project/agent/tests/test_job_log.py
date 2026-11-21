"""AG-5: job-log states, transitions, events and backward compatibility.
Claude-written (2026-11-20)."""
import shutil
from pathlib import Path

import pytest

from job_log import JobLog, TransitionError

OLD_LOG = Path(__file__).parent / "fixtures" / "old_job_log.jsonl"


def test_reads_nov9_log_unchanged(tmp_path):
    path = tmp_path / "job_log.jsonl"
    shutil.copy(OLD_LOG, path)
    log = JobLog(path)
    assert {r["kind"] for r in log.records()} == {"state"}
    assert log.state("L4") == "Done" and log.state("L2") == "Done"
    assert log.ids_in("Done") == ["L2", "L4"]
    s = log.summary(["L1", "L2", "L3", "L4"])
    assert s["states"]["L1"] == "unknown" and s["remaining"] == ["L1", "L3"]


def test_appending_keeps_old_records_readable(tmp_path):
    path = tmp_path / "job_log.jsonl"
    shutil.copy(OLD_LOG, path)
    log = JobLog(path)
    log.set_state("L1", "Planned", plan_sha256="abc")
    lines = path.read_text().splitlines()
    assert len(lines) == 5 and lines[0].startswith('{"ts": "2026-09-30')
    assert log.state("L1") == "Planned" and log.state("L4") == "Done"


def test_full_line_lifecycle(tmp_path):
    log = JobLog(tmp_path / "j.jsonl")
    for state in ("Planned", "Approved", "Running", "Done"):
        log.set_state("L1", state)
    assert log.state("L1") == "Done"
    with pytest.raises(TransitionError):
        log.set_state("L1", "Planned")            # Done is final


@pytest.mark.parametrize("before,after", [(None, "Running"), (None, "Done"),
                                          ("Planned", "Running"), ("Running", "Approved"),
                                          ("Planned", "Done")])
def test_forbidden_transitions(tmp_path, before, after):
    log = JobLog(tmp_path / "j.jsonl")
    path = {"Planned": ["Planned"], "Running": ["Planned", "Approved", "Running"]}.get(before, [])
    for s in path:
        log.set_state("L1", s)
    with pytest.raises(TransitionError):
        log.set_state("L1", after)


def test_unknown_state_rejected(tmp_path):
    with pytest.raises(TransitionError):
        JobLog(tmp_path / "j.jsonl").set_state("L1", "Painted")


def test_abort_progress_carries_forward_for_resume(tmp_path):
    log = JobLog(tmp_path / "j.jsonl")
    for s in ("Planned", "Approved", "Running"):
        log.set_state("L2", s)
    log.set_state("L2", "Aborted", progress_m=0.32, note="object")
    log.set_state("L2", "Planned")                 # a re-plan keeps the resume point
    assert log.latest()["L2"]["progress_m"] == 0.32
    assert log.resume_points() == {"L2": 0.32}


def test_events_and_half_written_line(tmp_path):
    path = tmp_path / "j.jsonl"
    log = JobLog(path)
    log.record_plan("sha", "msha", ["L1"], [{"id": "L2", "reason": "x"}], [])
    log.record_answer("L1", "Draw L1?", "y", "sha")
    log.record_object("L1", {"x": 1, "y": 2}, "wait")
    with open(path, "a") as f:
        f.write('{"ts": "2026-11-20", "kind": "sta')       # crash in the middle of a write
    assert log.last_plan()["plan_sha256"] == "sha"
    assert log.events("answer")[0]["answer"] == "y"
    assert log.summary(["L1"])["last_object_event"]["decision"] == "wait"

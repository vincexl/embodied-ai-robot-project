"""AG-3, PL-1: the whole plan is shown first, then one permission question per line,
asked and recorded in code; no line runs without a recorded yes.
Claude-written (2026-11-20)."""
import car_tools


def _kinds(log):
    return [(r["kind"], r.get("line_id"), r.get("outcome") or r.get("answer")) for r in log.records()]


def test_plan_is_shown_before_the_first_question(harness):
    h = harness(["abort"])
    h.runner.run_job()
    first_ask = next(i for i, (k, _) in enumerate(h.events) if k == "ask")
    summary = next(i for i, (k, t) in enumerate(h.events) if k == "say" and t.startswith("Plan "))
    assert summary < first_ask
    assert "L1" in h.events[summary][1] and "est." in h.events[summary][1]


def test_prompt_wording(harness):
    h = harness(["abort"])
    h.runner.run_job()
    assert h.op.prompts[0] == "Draw L1 (1.00 m, from (0.40, 0.40) to (1.40, 0.40))? [y/n/skip/abort] "


def test_no_line_runs_without_yes(harness):
    h = harness(["n", "n", "n", "n"])
    report = h.runner.run_job()
    assert h.stub.executed == []
    assert [r["answer"] for r in h.log.events("answer")] == ["n"] * 4
    assert h.log.ids_in("Approved", "Running", "Done") == []
    assert set(report["remaining"]) == {"L1", "L2", "L3", "L4"}


def test_yes_is_recorded_before_the_line_runs(harness):
    h = harness(["y", "abort"])
    h.runner.run_job()
    assert h.stub.executed == ["L1"]
    seq = [k for k in _kinds(h.log) if k[1] == "L1"]
    answer = seq.index(("answer", "L1", "y"))
    assert seq[answer + 1] == ("state", "L1", "Approved")
    assert seq[answer + 2] == ("state", "L1", "Running")
    assert seq[answer + 3] == ("state", "L1", "Done")


def test_every_answer_is_recorded_with_the_plan_sha(harness):
    h = harness(["y", "skip", "n", "abort"])
    h.runner.run_job()
    answers = h.log.events("answer")
    assert [a["answer"] for a in answers] == ["y", "skip", "n", "abort"]
    assert {a["plan_sha256"] for a in answers} == {h.runner.plan_sha}
    assert h.log.state("L4") == "Skipped"           # L4 is second in the stub plan


def test_invalid_answer_is_asked_again(harness):
    h = harness(["maybe", "Y", "abort"])
    h.runner.run_job()
    assert h.op.prompts[0] == h.op.prompts[1]
    assert h.stub.executed == ["L1"]


def test_mark_line_tool_refuses_unapproved_line(harness):
    h = harness([])
    car_tools.configure(h.runner)
    h.runner.make_plan()
    out = car_tools.mark_line.invoke({"line_id": "L1"})
    assert "refused" in out and "not Approved" in out["refused"]
    assert h.stub.executed == []


def test_mark_line_refuses_before_any_plan(harness):
    h = harness([])
    car_tools.configure(h.runner)
    out = car_tools.mark_line.invoke({"line_id": "L1"})
    assert "plan_job" in out["refused"]


def test_approval_does_not_survive_a_changed_plan(harness):
    h = harness(["y"])
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    assert h.runner.line_refusal("L1") is None
    h.runner.extra_obstacles.append({"id": "X", "polygon": [[1.0, 0.1], [1.1, 0.1], [1.1, 0.2], [1.0, 0.2]]})
    h.runner.make_plan()                             # new sha256
    assert "not Approved" in h.runner.line_refusal("L1")


def test_start_marking_job_tool_runs_the_coded_flow(harness):
    h = harness(["y", "y", "y", "y"])
    car_tools.configure(h.runner)
    out = car_tools.start_marking_job.invoke({})
    assert out["outcome"] == "finished" and sorted(out["done"]) == ["L1", "L2", "L3", "L4"]
    assert len(h.op.prompts) == 4


def test_mark_specific_line_only(harness):
    h = harness(["y"])
    car_tools.configure(h.runner)
    out = car_tools.start_marking_job.invoke({"line_ids": ["l3"]})
    assert h.stub.executed == ["L3"] and out["done"] == ["L3"]

"""MCP servers (job memory, floor plan), the nav adapter contract, and the terminal
formatter. Claude-written (2026-11-20)."""
import importlib
import shutil
from pathlib import Path

import pytest

from console import Console
from mission import FIXTURE

OLD_LOG = Path(__file__).parent / "fixtures" / "old_job_log.jsonl"


@pytest.fixture
def servers(tmp_path, monkeypatch):
    log = tmp_path / "job_log.jsonl"
    shutil.copy(OLD_LOG, log)
    monkeypatch.setenv("JOB_LOG", str(log))
    monkeypatch.setenv("MISSION_JSON", str(FIXTURE))
    import floorplan_server
    import job_memory_server
    return importlib.reload(job_memory_server), importlib.reload(floorplan_server)


def test_job_memory_reads_old_log_with_old_output_shape(servers):
    jm, _ = servers
    out = jm.get_line_status()
    assert set(out) == {"lines", "completed_ids"} and out["completed_ids"] == ["L2", "L4"]
    assert jm.get_line_status("l4")["status"]["outcome"] == "Done"
    summary = jm.get_job_summary()
    assert summary["remaining"] == ["L1", "L3"] and summary["states"]["L1"] == "unknown"


def test_llm_cannot_change_line_state_through_mcp(servers):
    jm, _ = servers
    names = {t.name for t in jm.mcp._tool_manager.list_tools()}
    assert names == {"get_line_status", "get_job_summary", "get_job_events", "add_job_note"}
    jm.add_job_note("L1", "operator says the paper is wrinkled here")
    assert jm.get_line_status("L1")["status"] == "unknown"       # a note is not a state
    assert jm.get_job_events("note")["events"][0]["source"] == "llm"
    assert "error" in jm.get_job_events("bogus")


def test_floorplan_reads_mission_json(servers):
    _, fp = servers
    out = fp.get_planned_lines()
    assert out["count"] == 4 and out["lines"][0]["start"] == [0.4, 0.4]
    info = fp.get_mission_info()
    assert info["bounds"] == [[0.0, 0.0], [2.0, 1.5]] and len(info["obstacles"]) == 4


def test_nav_adapter_rejects_incomplete_plan_and_bad_status():
    from nav_adapter import NavAdapter, NavUnavailable

    class Bad:
        def plan_job(self, mission, done, aborted, extra):     # no start_pose: still accepted
            return {"order": []}

        def execute_line(self, line_id):
            return {"status": "weird"}

        def stop(self):
            pass

    nav = NavAdapter(Bad(), "bad")
    with pytest.raises(NavUnavailable):
        nav.plan_job({}, [], {}, [], {"x": 0, "y": 0})
    assert nav.execute_line("L1")["status"] == "aborted"


def test_w3_backend_missing_is_an_error_not_a_silent_stub(monkeypatch):
    from nav_adapter import NavUnavailable, load_nav
    monkeypatch.delenv("NAV_BACKEND", raising=False)
    with pytest.raises(NavUnavailable):
        load_nav()


def test_console_splits_think_tags_and_labels_steps(capsys):
    c = Console(color=False)
    buf, think = "", False
    for chunk in ["<thi", "nk>I should plan", " first.</th", "ink>", "Calling the tool"]:
        buf, think = c.tokens(buf, chunk, think)
    c.action("plan_job", {"line_ids": None, "blacklist": []})
    c.observation("plan_job", '{"order": ["L1"], "summary": "Plan abc\\n  1. L1"}')
    c.answer("<think>x</think>Done.")
    out = capsys.readouterr().out
    assert "Thought: I should plan first.\n" in out
    assert "Thought: Calling the tool\n" in out          # text before a tool call is a thought
    assert 'Action: plan_job {"line_ids": null}' in out
    assert 'Observation (plan_job): {"order": ["L1"]}\n  Plan abc\n    1. L1' in out
    assert out.rstrip().endswith("Answer: Done.")


def test_console_scripted_operator_defaults_to_abort():
    c = Console(color=False, answers=["y"])
    assert c.ask("Draw L1? ") == "y"
    assert c.ask("Draw L2? ") == "abort"

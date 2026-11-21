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
    import nav_adapter
    from nav_adapter import NavUnavailable, load_nav
    monkeypatch.delenv("NAV_BACKEND", raising=False)
    monkeypatch.setattr(nav_adapter, "W3_MODULE", "navigation.not_installed")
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


def test_active_plan_json_selects_the_mission(tmp_path, monkeypatch):
    import json as _json
    import mission as mission_mod
    monkeypatch.delenv("MISSION_JSON", raising=False)
    monkeypatch.delenv("JOB_DIR", raising=False)
    maps = tmp_path / "maps"
    (maps / "paper_test").mkdir(parents=True)
    shutil.copy(FIXTURE, maps / "paper_test" / "mission.json")
    (maps / "active_plan.json").write_text(_json.dumps(
        {"name": "paper_test", "mode": "sim", "mission": "/elsewhere/mission.json"}))
    monkeypatch.setattr(mission_mod, "REPO_ROOT", tmp_path)
    assert mission_mod.active_mission_path() == maps / "paper_test" / "mission.json"


def test_w1_paper_test_mission_loads_and_plans():
    """W1's real maps/paper_test/mission.json, validated by floorplan.mission."""
    from mission import REPO_ROOT, load_mission
    from stub_nav import StubNav
    path = REPO_ROOT / "maps" / "paper_test" / "mission.json"
    if not path.exists():
        pytest.skip("W1's paper_test plan is not in this checkout")
    m = load_mission(path)
    assert m.name == "paper_test" and len(m.lines) >= 4
    plan = StubNav().plan_job(m.data, [], {}, [], None)
    assert plan["order"], plan["unplannable"]


def test_floorplan_validation_rejects_bad_mission(tmp_path):
    import json as _json
    from mission import MissionError, load_mission
    data = _json.loads(FIXTURE.read_text())
    data["units"] = "mm"
    bad = tmp_path / "mission.json"
    bad.write_text(_json.dumps(data))
    with pytest.raises(MissionError):
        load_mission(bad)


def test_console_separate_reasoning_becomes_thought(capsys):
    c = Console(color=False)
    c.thinking("The operator wants all lines.")
    c.thinking(" I will start the job.")
    c.action("start_marking_job", {})
    assert "Thought: The operator wants all lines. I will start the job.\nAction: start_marking_job {}" \
        in capsys.readouterr().out

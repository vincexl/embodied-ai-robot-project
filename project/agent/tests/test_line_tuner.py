"""The line tuner (Claude-written, 2026-11-30): reward, try-out order, learning, state file,
and its place in the job runner. No ROS, no car."""
from __future__ import annotations

import itertools
import json
import random

import pytest

import line_tuner
from line_tuner import L9, LineTuner, line_reward

GOOD = {"ink_fill": 0.97, "watched_m": 0.25, "waviness_rms_mm": 0.2, "width_mm_mean": 1.7,
        "width_mm_std": 0.034, "darkness_mean": 0.15}


def run(tuner, reward_of, lines):
    """Draw `lines` lines: choose, score with reward_of(settings), update. Returns the choices."""
    out = []
    for _ in range(lines):
        choice = tuner.choose()
        tuner.update(choice, reward_of(choice["settings"]))
        out.append(choice)
    return out


# ----- reward -------------------------------------------------------------------------
def test_reward_of_a_good_line_and_its_parts():
    reward, parts = line_reward(GOOD, lost_steps=1)
    assert reward == pytest.approx(0.97 * (1 - 0.2 * 0.2 - 1.0 * 0.02), abs=1e-4)      # 0.912
    assert parts["ink_fill"] == 0.97 and parts["penalty_waviness"] == pytest.approx(0.039, abs=1e-3)
    assert parts["penalty_width"] == pytest.approx(0.019, abs=1e-3) and parts["penalty_lost_steps"] == 0.0
    assert parts["lost_steps"] == 1


def test_reward_orders_lines_the_way_a_person_would():
    gaps = dict(GOOD, ink_fill=0.6)
    wavy = dict(GOOD, waviness_rms_mm=1.0)
    uneven = dict(GOOD, width_mm_std=0.34)
    good = line_reward(GOOD)[0]
    assert line_reward(gaps)[0] < good and line_reward(wavy)[0] < good and line_reward(uneven)[0] < good
    assert line_reward(GOOD, lost_steps=2)[0] == good            # 2 steps is the stage's own tolerance
    assert line_reward(GOOD, lost_steps=-4)[0] == pytest.approx(good - 0.2)
    assert line_reward(GOOD, lost_steps=40)[0] == pytest.approx(good - 0.5)     # capped
    assert line_reward(dict(GOOD, waviness_rms_mm=9.0))[0] == pytest.approx(0.97 * (1 - 0.4 - 0.02), abs=1e-4)   # capped


def test_a_nearly_blank_line_never_scores_below_a_blank_one():
    """First run on the car (2026-11-30): 8 % ink, seen in 14 frames with wild width and
    waviness readings, scored -0.62 while a blank line scored 0."""
    blank = line_reward({"ink_fill": 0.0, "watched_m": 0.25})[0]
    scraps = line_reward({"ink_fill": 0.076, "watched_m": 0.25, "waviness_rms_mm": 5.2,
                          "width_mm_mean": 1.6, "width_mm_std": 0.64})[0]
    assert blank == 0.0 and 0.0 < scraps < 0.08
    assert scraps < line_reward(dict(GOOD, ink_fill=0.5))[0] < line_reward(GOOD)[0]


def test_lines_that_cannot_be_scored():
    for summary in (None, {}, {"frames": 3, "present_fraction": 1.0},
                    dict(GOOD, watched_m=0.02)):
        reward, parts = line_reward(summary)
        assert reward is None and parts["not_scored"]
    assert line_reward(dict(GOOD, lost_steps=None))[1]["lost_steps"] is None    # firmware without it


# ----- choosing ----------------------------------------------------------------------
def test_tryout_starts_with_the_old_settings_and_is_balanced(tmp_path):
    tuner = LineTuner(tmp_path / "t.json")
    choices = run(tuner, lambda s: 0.9, 9)
    assert choices[0]["settings"] == {"v_draw": 0.05, "lookahead_m": 0.08, "pen_depth_steps": 62}
    assert [tuple(c["levels"].values()) for c in choices] == L9
    assert [c["phase"] for c in choices][:2] == ["try-out 1 of 9", "try-out 2 of 9"]
    for stats in tuner.state["stats"].values():                 # every value three times
        assert [st["n"] for st in stats] == [3, 3, 3]
    for a, b in itertools.combinations(range(3), 2):           # every pair of values once
        assert len({(row[a], row[b]) for row in L9}) == 9
    assert not tuner.in_tryout() and tuner.state["scored"] == 9


def test_a_line_that_is_not_scored_repeats_the_same_tryout_row(tmp_path):
    tuner = LineTuner(tmp_path / "t.json")
    first = tuner.choose()
    tuner.update(first, None, {"not_scored": "the line was stopped"})
    again = tuner.choose()
    assert again["levels"] == first["levels"] and again["phase"] == "try-out 1 of 9"
    assert tuner.state["trials"] == 1 and tuner.state["scored"] == 0
    assert all(st["n"] == 0 for stats in tuner.state["stats"].values() for st in stats)


def test_it_learns_the_best_values_and_then_mostly_uses_them(tmp_path):
    """A made-up car: slow is best, the middle look-ahead is best, depth 61 leaves gaps."""
    rng = random.Random(3)

    def reward_of(s):
        r = 0.95 - 3.0 * (s["v_draw"] - 0.04) - 2.0 * abs(s["lookahead_m"] - 0.08)
        r -= 0.25 if s["pen_depth_steps"] == 61 else 0.0
        return r + rng.gauss(0.0, 0.01)

    tuner = LineTuner(tmp_path / "t.json")
    choices = run(tuner, reward_of, 49)
    best = {"v_draw": 0.04, "lookahead_m": 0.08}
    after = choices[9:]
    assert tuner.report_dict()["settings"]["v_draw"]["best"] == 0.04
    assert tuner.report_dict()["settings"]["lookahead_m"]["best"] == 0.08
    assert tuner.report_dict()["settings"]["pen_depth_steps"]["best"] in (62, 63)
    share = sum(all(c["settings"][k] == v for k, v in best.items()) for c in after) / len(after)
    assert share > 0.6, share                                   # it exploits what it found
    assert sum(c["settings"]["pen_depth_steps"] == 61 for c in after) <= 2      # and drops the bad depth
    assert {c["phase"] for c in after} <= {"best so far", "re-trying a value"}


def test_a_value_that_lost_by_little_is_tried_again(tmp_path):
    tuner = LineTuner(tmp_path / "t.json", explore=0.04)
    choices = run(tuner, lambda s: 0.90 + (0.02 if s["v_draw"] == 0.05 else 0.0), 71)
    speeds = [c["settings"]["v_draw"] for c in choices[9:]]
    assert speeds.count(0.05) > 0.6 * len(speeds)               # the better one is used most
    assert speeds.count(0.04) >= 2 and speeds.count(0.06) >= 2  # the others still get tries


# ----- state file ------------------------------------------------------------------------
def test_the_next_job_goes_on_where_the_last_one_stopped(tmp_path):
    path = tmp_path / "state" / "t.json"
    run(LineTuner(path), lambda s: 0.9, 4)
    tuner = LineTuner(path)
    assert tuner.state["design_pos"] == 4 and tuner.choose()["phase"] == "try-out 5 of 9"
    run(tuner, lambda s: 0.8, 1)
    episodes = [json.loads(line) for line in tuner.episodes_path.read_text().splitlines()]
    assert [e["trial"] for e in episodes] == [1, 2, 3, 4, 5]
    assert episodes[-1]["reward"] == 0.8 and episodes[0]["settings"]["pen_depth_steps"] == 62
    assert "lines scored" in tuner.report() and str(path) in tuner.report()


def test_a_new_pen_calibration_keeps_speed_and_steering_and_restarts_depth(tmp_path):
    tuner = LineTuner(tmp_path / "t.json")
    run(tuner, lambda s: 0.9, 12)
    tuner.set_depth(58)
    assert tuner.state["knobs"]["pen_depth_steps"] == [57, 58, 59]
    assert [st["n"] for st in tuner.state["stats"]["pen_depth_steps"]] == [0, 0, 0]
    assert sum(st["n"] for st in tuner.state["stats"]["v_draw"]) == 12
    depths = [c["settings"]["pen_depth_steps"] for c in run(LineTuner(tmp_path / "t.json"), lambda s: 0.9, 3)]
    assert depths[0] == 58 and sorted(depths) == [57, 58, 59]   # middle first, then the others


def test_switch(monkeypatch):
    monkeypatch.delenv("LINE_TUNER", raising=False)
    monkeypatch.delenv("PEN_DRY_RUN", raising=False)
    assert not line_tuner.enabled()
    monkeypatch.setenv("LINE_TUNER", "1")
    assert line_tuner.enabled()
    monkeypatch.setenv("PEN_DRY_RUN", "1")
    assert not line_tuner.enabled()             # pen up: nothing to score


# ----- in the job runner -----------------------------------------------------------------
def test_job_runner_sets_the_settings_before_each_line_and_scores_it_after(harness, tmp_path):
    h = harness(["y"] * 4)
    h.runner.tuner = LineTuner(tmp_path / "tuner.json")
    applied = []
    real = h.stub.apply_draw_settings

    def apply(settings):
        applied.append((dict(settings), list(h.stub.executed)))
        return real(settings)
    h.stub.apply_draw_settings = apply
    report = h.runner.run_job()
    assert len(report["done"]) == 4, report
    # each line got its settings before it was drawn, in the try-out order
    assert [len(done_before) for _, done_before in applied] == [0, 1, 2, 3]
    assert applied[0][0] == {"v_draw": 0.05, "lookahead_m": 0.08, "pen_depth_steps": 62}
    assert applied[1][0] == {"v_draw": 0.04, "lookahead_m": 0.06, "pen_depth_steps": 63}
    assert h.runner.tuner.state["scored"] == 4 and h.runner.tuner.state["design_pos"] == 4
    said = h.text()
    first = report["done"] and next(lid for lid in h.stub.executed)
    assert f"Line tuner, {first}: speed 0.05 m/s, look-ahead 0.08 m, pen depth 62 steps (try-out 1 of 9)" in said
    assert said.count("score 0.") == 4
    done = [r for r in h.log.records() if r.get("kind") == "state" and r.get("outcome") == "Done"]
    tuned = [json.loads(r["sensor_reading"])["tuner"] for r in done]
    assert len(tuned) == 4 and all(0.0 < t["reward"] < 1.0 for t in tuned)
    assert tuned[0]["settings"]["pen_depth_steps"] == 62 and tuned[0]["parts"]["ink_fill"] > 0.5


def test_job_runner_without_camera_scores_or_with_a_stopped_line(harness, tmp_path):
    h = harness(["y"] * 4)
    h.runner.tuner = LineTuner(tmp_path / "tuner.json")
    h.stub.simulate_scores = False              # the camera summary has no ink fill
    h.runner.run_job()
    assert h.runner.tuner.state["trials"] == 4 and h.runner.tuner.state["scored"] == 0
    assert "not scored" in h.text()
    episodes = [json.loads(line) for line in h.runner.tuner.episodes_path.read_text().splitlines()]
    assert all(e["reward"] is None and e["status"] == "done" for e in episodes)


def test_a_tuner_fault_never_stops_the_job(harness, tmp_path):
    h = harness(["y"] * 4)

    class Broken:
        def choose(self):
            raise RuntimeError("state file unreadable")
    h.runner.tuner = Broken()
    report = h.runner.run_job()
    assert len(report["done"]) == 4 and "Line tuner skipped for L2" in h.text()


def test_no_tuner_means_nothing_changes(harness):
    h = harness(["y"] * 4)
    h.runner.run_job()
    assert h.runner.tuner is None and "Line tuner" not in h.text()
    assert h.stub.draw_settings is None

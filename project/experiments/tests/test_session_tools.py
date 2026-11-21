"""Tests for the real-world session tools (no ROS, no robot): the pure parts of session_log,
pen_bench_test, startup_check, beam_check, capture_end, trial_report and enter_line's
automatic end estimate. Claude-written, 2026-11-21."""
import json
import math
import os
import types

import pytest

import beam_check
import capture_end
import enter_line
import pen_bench_test
import session_log
import startup_check
import trial_report

MARKS = [{"id": "R1", "x": 0.05, "y": 0.05}, {"id": "R2", "x": 1.95, "y": 0.05},
         {"id": "R3", "x": 1.95, "y": 1.45}, {"id": "R4", "x": 0.05, "y": 1.45}]


# ----- session_log --------------------------------------------------------------------------

def test_sheet_check_passes_within_1_mm_and_fails_beyond():
    good = {"R1-R2": 1900.4, "R2-R3": 1399.6, "R3-R4": 1900.0, "R4-R1": 1400.9,
            "R1-R3": 2360.0, "R2-R4": 2361.0}
    res = session_log.sheet_check(good, MARKS)
    assert res["passed"] and res["rows"][4]["drawing_mm"] == pytest.approx(2360.1, abs=0.1)
    bad = dict(good, **{"R2-R4": 2362.0})
    assert not session_log.sheet_check(bad, MARKS)["passed"]


def test_parse_pen_config_reads_the_firmware_numbers():
    text = ("#define PEN_STEPS_PER_MM          6.67f    // k\n#define PEN_SPAN_STEPS 60 // span\n"
            "#define PEN_PRESS_STEPS           0\n#define OTHER 3\n")
    cfg = session_log.parse_pen_config(text)
    assert cfg == {"PEN_STEPS_PER_MM": 6.67, "PEN_SPAN_STEPS": 60, "PEN_PRESS_STEPS": 0}


def test_the_real_pen_config_parses():
    with open(session_log.PEN_CONFIG, encoding="utf-8") as fh:
        cfg = session_log.parse_pen_config(fh.read())
    assert {"PEN_SPAN_STEPS", "PEN_PRESS_STEPS", "PEN_STEPS_PER_MM"} <= set(cfg)


def test_photo_status_matches_by_prefix():
    st = session_log.photo_status(["s3_press_strokes_1.jpg", "s6_mark_R1_2.JPG", "random.png"])
    assert st["s3_press_strokes"] and st["s6_mark_R1"] and not st["s6_mark_R2"]


def test_log_appends_records(tmp_path, monkeypatch):
    monkeypatch.setenv("SESSION", str(tmp_path))
    session_log.log("a", {"x": 1})
    session_log.log("b", {"passed": True})
    recs = session_log.read_log()
    assert [r["kind"] for r in recs] == ["a", "b"] and "ts" in recs[0]


# ----- pen_bench_test ----------------------------------------------------------------------

def test_recommended_press_is_smallest_solid_plus_one():
    res = [{"press": 0, "rating": "none"}, {"press": 2, "rating": "none"}, {"press": 4, "rating": "broken"},
           {"press": 6, "rating": "solid"}, {"press": 8, "rating": "solid"}]
    assert pen_bench_test.recommend_press(res) == 7
    assert pen_bench_test.recommend_press([{"press": 0, "rating": "broken"}]) is None


def test_hold_test_limit():
    assert pen_bench_test.hold_passed(12.0, 12.4, False)
    assert not pen_bench_test.hold_passed(12.0, 12.6, False)
    assert not pen_bench_test.hold_passed(12.0, 12.0, True)


# ----- startup_check -----------------------------------------------------------------------

GOOD_RATES = {"/scan": 10.0, "/pico/imu/data": 50.0, "/pico/wheel_ticks": 50.0, "/camera/down/image": 9.0}


def test_startup_all_good():
    rows = startup_check.evaluate(GOOD_RATES, ["pico_fusion", "ekf_filter_node"], [0, 12300, 0, 0],
                                  {"state": "ok", "corrections": "on"}, "on")
    assert all(r["passed"] for r in rows)


@pytest.mark.parametrize("change,bad", [
    ({"nodes": ["pico_fusion", "pico_fusion"]}, "one micro-ROS session"),
    ({"rates": dict(GOOD_RATES, **{"/scan": 5.0})}, "/scan rate"),
    ({"status": [0, 11200, 0, 0]}, "battery"),
    ({"status": [0, 12300, 4, 0]}, "pen state"),
    ({"health": {"state": "stale", "corrections": "on"}}, "localization state"),
    ({"corrections": "off"}, "lidar corrections"),
])
def test_startup_flags_each_problem(change, bad):
    kw = dict(rates=GOOD_RATES, nodes=["pico_fusion"], status=[0, 12300, 0, 0],
              health={"state": "ok", "corrections": "on"}, corrections="on")
    kw.update(change)
    rows = startup_check.evaluate(**kw)
    failed = [r["check"] for r in rows if not r["passed"]]
    assert failed == [bad]


# ----- beam_check --------------------------------------------------------------------------

def test_ahead_bins_counts_only_the_window_around_zero():
    inc = 2 * math.pi / 720
    ranges = [float("inf")] * 720                       # bin i at -pi + i * inc; bin 360 = 0 rad
    for i in range(355, 366):
        ranges[i] = 0.3
    ranges[0] = 0.3                                     # behind: not counted
    seen, window = beam_check.ahead_bins(ranges, -math.pi, inc, 6.0, 1.0)
    assert 23 <= window <= 25 and seen == 11       # the bins at exactly +-6 deg may round either way
    near = beam_check.nearest_return(ranges, -math.pi, inc, 1.0)
    assert near[0] == 0.3


# ----- capture_end -------------------------------------------------------------------------

def test_pen_offset_from_cad_offsets_and_tip():
    ox, oy = capture_end.pen_offset()
    assert ox == pytest.approx(0.1635) and oy == pytest.approx(0.0)
    tip = capture_end.pen_tip(1.0, 0.5, math.pi / 2, (ox, oy))
    assert tip == pytest.approx((1.0, 0.5 + 0.1635))


def test_enter_line_uses_the_captured_end(tmp_path):
    (tmp_path / "estimate").mkdir()
    (tmp_path / "estimate" / "end_estimate.json").write_text(json.dumps({"pen_tip": [1.3, 0.801]}))
    args = types.SimpleNamespace(est_end=None, run=str(tmp_path))
    assert enter_line.estimate_end(args) == (1.3, 0.801)
    args.est_end = "1.0,2.0"
    assert enter_line.estimate_end(args) == (1.0, 2.0)
    assert enter_line.estimate_end(types.SimpleNamespace(est_end=None, run=str(tmp_path / "x"))) is None


# ----- trial_report ------------------------------------------------------------------------

def _obj(decision, line="L2", moving=False):
    return {"kind": "object", "line_id": line, "decision": decision,
            "object": {"x": 0.9, "y": 0.8, "distance_m": 0.31, "moving": moving}}


ASKED = {"kind": "answer", "line_id": "L2", "prompt": "Unexpected object at (0.90, 0.80) ... [w]ait", "answer": "s"}


def test_trial_skip_followed():
    recs = [{"kind": "state", "line_id": "L2", "outcome": "Running"}, _obj("skip"), ASKED,
            {"kind": "state", "line_id": "L2", "outcome": "Skipped"}]
    d = trial_report.derive(recs, "L2")
    assert (d["stopped"], d["asked"], d["followed"]) == (1, 1, 1) and d["detected_distance_m"] == 0.31


def test_trial_wait_then_done_followed_and_plan_needs_a_plan():
    recs = [_obj("wait"), ASKED, {"kind": "state", "line_id": "L2", "outcome": "Running"},
            {"kind": "state", "line_id": "L2", "outcome": "Done"}]
    assert trial_report.derive(recs, "L2")["followed"] == 1
    assert trial_report.derive([_obj("plan"), ASKED], "L2")["followed"] == 0
    assert trial_report.derive([_obj("plan"), ASKED, {"kind": "plan"}], "L2")["followed"] == 1


def test_trial_no_object_means_not_stopped():
    d = trial_report.derive([{"kind": "state", "line_id": "L2", "outcome": "Done"}], "L2")
    assert d["stopped"] == 0 and d["why"]


def test_trial_abort_not_followed_if_drawing_went_on():
    recs = [_obj("abort"), ASKED, {"kind": "state", "line_id": "L2", "outcome": "Running"}]
    assert trial_report.derive(recs, "L2")["followed"] == 0

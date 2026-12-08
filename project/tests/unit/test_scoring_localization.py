"""Known-answer tests for scoring.localization, motion and joblog. Claude-written, 2026-11-20."""
import math

import numpy as np
import pytest

from scoring import joblog, localization, motion


def gt_straight(t1=20.0, v=0.05, hz=50):
    t = np.arange(0, t1, 1 / hz)
    return np.column_stack([t, v * t, np.zeros_like(t), np.zeros_like(t)])


def test_constant_offset_error():
    gt = gt_straight()
    est = gt[::5].copy()
    est[:, 2] += 0.007                       # 7 mm sideways everywhere
    r = localization.pose_errors(est, gt)
    assert r["median_m"] == pytest.approx(0.007)
    assert r["p95_m"] == pytest.approx(0.007)
    assert r["lc6_passed"]


def test_p95_from_known_distribution():
    gt = gt_straight(t1=100.0)
    est = gt[::5].copy()
    n = len(est)
    err = np.full(n, 0.005)
    err[: int(0.10 * n)] = 0.05              # 10 % of samples 5 cm off -> p95 = 5 cm, median 5 mm
    est[:, 2] += err
    r = localization.pose_errors(est, gt)
    assert r["median_m"] == pytest.approx(0.005)
    assert r["p95_m"] == pytest.approx(0.05)
    assert not r["lc6_passed"]


def test_mask_intervals_restrict_samples():
    gt = gt_straight()
    est = gt[::5].copy()
    est[est[:, 0] > 10, 2] += 0.1            # bad only after t = 10 s
    r = localization.pose_errors(est, gt, [(0.0, 9.9)])
    assert r["max_m"] == pytest.approx(0.0, abs=1e-12)


def test_heading_error_wraps():
    t = np.arange(0, 2, 0.02)
    gt = np.column_stack([t, 0 * t, 0 * t, np.full_like(t, math.pi - 0.001)])
    est = gt.copy()
    est[:, 3] = -math.pi + 0.001             # 0.002 rad across the +-pi seam
    r = localization.pose_errors(est, gt)
    assert r["heading_median_deg"] == pytest.approx(math.degrees(0.002), rel=1e-3)


def test_update_gaps_known_gap():
    gt = gt_straight(t1=10.0)
    k = np.arange(100)
    upd = k[(k < 40) | (k > 60)] / 10.0      # updates at 10 Hz, none from 3.9 s to 6.1 s
    r = localization.update_gaps(upd, localization.moving_intervals(gt))
    assert r["max_gap_s"] == pytest.approx(2.2, abs=1e-9)
    assert r["n_over_limit"] == 1 and not r["lc4_passed"]


def test_update_gaps_edge_counts():
    # Robot moves 0..5 s, first update only at 1.7 s.
    r = localization.update_gaps([1.7, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0], [(0.0, 5.0)])
    assert r["max_gap_s"] == pytest.approx(1.7)
    assert not r["lc4_passed"]


def test_no_gap_when_standing_still():
    t = np.arange(0, 10, 0.02)
    gt = np.column_stack([t, np.where(t < 5, 0.0, 0.05 * (t - 5)), 0 * t, 0 * t])
    upd = np.arange(5.0, 10.0, 0.1)          # silent while standing, updates while moving
    r = localization.update_gaps(upd, localization.moving_intervals(gt))
    assert r["lc4_passed"]


def test_endpoint_estimate_error():
    assert localization.endpoint_estimate_error((1.0, 0.0), (1.012, 0.016))["error_m"] == pytest.approx(0.02)
    assert localization.endpoint_estimate_error((1.0, 0.0), (1.012, 0.016))["ac5_passed"]
    assert not localization.endpoint_estimate_error((1.0, 0.0), (1.03, 0.0))["ac5_passed"]


def test_pen_tip_offset():
    pose = np.array([[0, 1.0, 1.0, math.pi / 2]])
    tip = localization.pen_tip_from_pose(pose, (-0.08, 0.0))
    assert tip[0] == pytest.approx([1.0, 0.92])


def test_pen_resend_interval():
    cmds = np.array([[0, 1], [0.9, 1], [1.8, 1], [3.1, 1], [3.5, 0], [10, 1], [10.5, 0]])
    r = motion.pen_down_resend(cmds)
    assert r["max_interval_s"] == pytest.approx(1.3)
    assert not r["pl2_passed"]
    ok = np.array([[0, 1], [1.0, 1], [2.0, 1], [2.5, 0]])
    assert motion.pen_down_resend(ok)["pl2_passed"]


def test_turn_with_pen_down_detected():
    t = np.arange(0, 4, 0.02)
    yaw = np.where(t < 2, 0.0, (t - 2) * 1.0)    # turns at 1 rad/s after 2 s
    gt = np.column_stack([t, 0 * t, 0 * t, yaw])
    pen_t = np.array([0.0, 1.9])
    assert motion.turns_with_pen_down(gt, pen_t, [True, False])["pl3_turn_passed"]
    assert not motion.turns_with_pen_down(gt, pen_t, [True, True])["pl3_turn_passed"]


def test_drawing_speed():
    gt = gt_straight(v=0.05)
    r = motion.drawing_speed(gt, np.array([0.0]), [True])
    assert r["median_m_s"] == pytest.approx(0.05)
    assert r["nv4_passed"]


def test_footprint_clearance():
    gt = gt_straight(t1=10, v=0.05)          # ends at x = 0.5
    c = motion.footprint_clearance(gt, (1.0, 0.0), 0.1, 0.13)
    assert c == pytest.approx(0.27, abs=1e-3)


# ---- job log --------------------------------------------------------------------------
def ev(**k):
    return joblog.normalize(k)


def test_ac6_start_without_yes_detected():
    log = [ev(event="plan", lines=["L1", "L2"]),
           ev(event="approval_request", line_id="L1"), ev(event="approval_answer", line_id="L1", answer="yes"),
           ev(event="line_state", line_id="L1", state="Running"), ev(event="line_state", line_id="L1", state="Done"),
           ev(event="approval_request", line_id="L2"), ev(event="approval_answer", line_id="L2", answer="no"),
           ev(event="line_state", line_id="L2", state="Running")]
    r = joblog.check_approvals(log)
    assert not r["ac6_passed"] and r["starts_without_yes"][0]["line_id"] == "L2"
    assert joblog.approvals_per_line(log)["per_line"] == pytest.approx(1.0)


def test_one_yes_allows_one_start():
    log = [ev(event="approval_answer", line_id="L1", answer="y"),
           ev(event="line_state", line_id="L1", state="Running"),
           ev(event="line_state", line_id="L1", state="Aborted"),
           ev(event="line_state", line_id="L1", state="Running")]
    assert len(joblog.check_approvals(log)["starts_without_yes"]) == 1


def test_legacy_outcome_records_normalized():
    r = joblog.normalize({"line_id": "L1", "outcome": "Done", "progress_m": 1.0})
    assert r["event"] == "line_state" and r["state"] == "Done"


def test_object_responses():
    log = [ev(event="line_state", line_id="L2", state="Running"),
           ev(event="object", object={"id": "o1", "x": 1.0, "y": 0.75}),
           ev(event="line_state", line_id="L2", state="Aborted"),
           ev(event="operator_decision", decision="skip", line_id="L2"),
           ev(event="line_state", line_id="L2", state="Skipped"),
           ev(event="object", object={"id": "o2"}),
           ev(event="line_state", line_id="L3", state="Running"),       # moved before asking
           ev(event="operator_decision", decision="wait", line_id="L3")]
    r = joblog.object_responses(log)
    assert [o["correct"] for o in r] == [True, False]
    m = joblog.behaviour_metrics(log)
    assert m["object_events"] == 2 and m["object_correct"] == 1


def test_plan_around_needs_replan_before_start():
    base = [ev(event="object", object={}), ev(event="operator_decision", decision="plan_around", line_id="L1")]
    good = base + [ev(event="replan"), ev(event="line_state", line_id="L1", state="Running")]
    bad = base + [ev(event="line_state", line_id="L1", state="Running"), ev(event="replan")]
    assert joblog.object_responses(good)[0]["correct"]
    assert not joblog.object_responses(bad)[0]["correct"]


def test_abort_followed():
    log = [ev(event="object", object={}), ev(event="operator_decision", decision="abort"),
           ev(event="line_state", line_id="L3", state="Running")]
    assert not joblog.object_responses(log)[0]["decision_followed"]


def test_w5_job_log_records_expand():
    recs = [{"ts": "2026-11-21T10:00:00+00:00", "kind": "plan", "order": ["L1", "L2"]},
            {"ts": "2026-11-21T10:00:05+00:00", "kind": "answer", "line_id": "L1",
             "prompt": "Draw L1 (0.85 m, from (0.45, 0.45) to (1.30, 0.45))? [y/n/skip/abort]", "answer": "y"},
            {"ts": "2026-11-21T10:00:05+00:00", "kind": "state", "line_id": "L1", "outcome": "Approved"},
            {"ts": "2026-11-21T10:00:06+00:00", "kind": "state", "line_id": "L1", "outcome": "Running"},
            {"ts": "2026-11-21T10:00:20+00:00", "kind": "object", "line_id": "L1", "object": {"id": "o1"},
             "decision": "plan"},
            {"ts": "2026-11-21T10:00:21+00:00", "kind": "plan", "order": ["L1", "L2"]},
            {"ts": "2026-11-21T10:00:22+00:00", "kind": "answer", "line_id": "L1",
             "prompt": "Resume L1 from 0.30 m? [y/n/skip/abort]", "answer": "y"},
            {"ts": "2026-11-21T10:00:23+00:00", "kind": "state", "line_id": "L1", "outcome": "Running"},
            {"ts": "2026-11-21T10:00:40+00:00", "kind": "note", "line_id": "", "source": "refusal",
             "note": "battery below 11.0 V"}]
    ev = [e for r in recs for e in joblog.expand(r)]
    names = [e["event"] for e in ev]
    assert names.count("approval_request") == 2 and names.count("operator_decision") == 1
    assert ev[1]["t_wall"] == pytest.approx(1795255205.0, abs=1e-6)
    assert joblog.check_approvals(ev)["ac6_passed"]
    resp = joblog.object_responses(ev)[0]
    assert resp["decision"] == "plan_around" and resp["correct"]       # the new plan is the replan
    assert len(joblog.refusals(ev)) == 1

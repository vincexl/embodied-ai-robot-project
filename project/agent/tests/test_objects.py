"""SF-2, SF-3, PL-6: unexpected objects stop the robot and the code asks the operator:
wait and recheck / plan around / skip / abort. A person is waited out (3 s clear),
and the operator is still asked. Claude-written (2026-11-20)."""
import threading
import time

from conftest import OBJ, PERSON, Harness
from job_runner import Settings

OBJ_PROMPT = ("Unexpected object at (0.80, 0.70), 0.25 m wide, 0.30 m ahead. "
              "[w]ait and recheck / [p]lan around it / [s]kip this line / [a]bort job ")


def _l2_object(h, obj=OBJ, clear_after_s=None):
    h.io.scenario["L2"] = {"object": dict(obj), "clear_after_s": clear_after_s}


def test_object_prompt_wording_and_stop(harness):
    h = harness(["y", "y", "y", "y", "a"])
    _l2_object(h)
    report = h.runner.run_job()
    assert h.op.prompts[-1] == OBJ_PROMPT
    assert h.io.stop_calls >= 1                        # pen up + zero velocity sent by the agent
    assert h.stub.stopped                               # and the executor was told to stop
    ev = h.log.events("object")[-1]
    assert ev["decision"] == "abort" and ev["object"]["id"] == "OBJ1" and ev["line_id"] == "L2"
    assert report["outcome"] == "aborted by the operator"
    assert h.log.state("L2") == "Aborted" and h.log.latest()["L2"]["progress_m"] > 0


def test_wait_then_clear_resumes_after_new_permission(harness):
    h = harness(["y", "y", "y", "y", "w", "y"])
    _l2_object(h, clear_after_s=2.0)
    report = h.runner.run_job()
    assert "Rechecked: the path is clear." in h.text()
    assert h.op.prompts[-1].startswith("Resume L2 from 0.32 m")
    assert report["outcome"] == "finished" and h.log.state("L2") == "Done"
    assert h.stub.executed.count("L2") == 2
    assert h.log.events("object")[-1]["decision"] == "wait"


def test_wait_while_still_there_asks_again(harness):
    h = harness(["y", "y", "y", "y", "w", "a"])
    _l2_object(h)                                       # never clears
    h.runner.run_job()
    assert "still there" in h.text()
    assert h.op.prompts[-2] == h.op.prompts[-1] == OBJ_PROMPT
    assert [e["decision"] for e in h.log.events("object")] == ["wait", "abort"]


def test_plan_around_replans_and_shows_the_change_before_next_permission(harness):
    h = harness(["y", "y", "y", "y", "p"])
    _l2_object(h)
    h.runner.run_job()
    obs = h.runner.extra_obstacles
    assert len(obs) == 1 and obs[0]["id"] == "unexpected:OBJ1"
    changed = next(i for i, (k, t) in enumerate(h.events) if k == "say" and t.startswith("Plan changed"))
    assert "L2 is no longer plannable" in h.events[changed][1]
    # the new plan summary follows the change list, and no further question was asked after it
    assert h.events[changed + 1][1].startswith("Plan ")
    assert all(k != "ask" for k, _ in h.events[changed:])
    assert h.stub.executed.count("L2") == 1
    plans = h.log.events("plan")
    assert len(plans) == 2 and plans[-1]["extra_obstacles"][0]["id"] == "unexpected:OBJ1"


def test_plan_around_next_permission_follows_the_new_plan(harness):
    # object on L1 (the first line): after plan-around, the next question is for the new first line
    h = harness(["y", "p", "y", "y", "y"])
    h.io.scenario["L1"] = {"object": {"id": "B", "x": 0.9, "y": 0.4, "size_m": 0.2,
                                      "moving": False, "distance_m": 0.3}}
    h.runner.run_job()
    changed = next(i for i, (k, t) in enumerate(h.events) if k == "say" and t.startswith("Plan changed"))
    next_ask = next(t for k, t in h.events[changed:] if k == "ask")
    replanned = h.log.events("plan")[1]
    assert "L1" not in replanned["order"]
    assert next_ask.startswith(f"Draw {replanned['order'][0]} ")


def test_skip_marks_line_skipped_and_job_goes_on(harness):
    h = harness(["y", "y", "y", "y", "s"])
    _l2_object(h)
    report = h.runner.run_job()
    assert h.log.state("L2") == "Skipped"
    assert report["outcome"] == "finished" and sorted(report["done"]) == ["L1", "L3", "L4"]


def test_abort_on_first_line_runs_nothing_else(harness):
    h = harness(["y", "a"])
    h.io.scenario["L1"] = {"object": dict(OBJ)}
    h.runner.run_job()
    assert h.stub.executed == ["L1"]
    assert h.log.state("L4") == "Planned"


def test_person_is_waited_out_for_3_s_then_operator_is_asked(harness):
    h = harness(["y", "y", "y", "y", "w", "y"])
    _l2_object(h, PERSON, clear_after_s=2.0)
    t0 = h.clock()
    h.runner.run_job()
    assert "moving object (a person?)" in h.text()
    assert "clear for 3 s" in h.text()
    person_prompt = next(i for i, p in enumerate(h.op.prompts) if p.startswith("Unexpected object"))
    # cleared at t0 + 2 s, then 3 s of clear path before the question
    assert h.op.prompt_times[person_prompt] >= t0 + 2.0 + 3.0 - 1e-6
    assert h.log.events("object")[0]["note"] == "moving"


def test_person_message_uses_the_detector_estimate(harness):
    h = harness(["y", "y", "y", "y", "a"])
    _l2_object(h, PERSON, clear_after_s=2.0)
    h.io.safety = {"stop": True, "reason": "person in path", "person_clear_in_s": 4.5}
    h.runner.run_job()
    assert "expects it clear in 4.5 s" in h.text()


def test_object_already_present_before_a_line_starts(harness):
    h = harness(["y", "a"])
    h.io.set_objects([dict(OBJ)])
    h.runner.run_job()
    assert h.stub.executed == []                        # never handed to the executor
    assert h.op.prompts[-1] == OBJ_PROMPT


class BlockingNav:
    """An executor that drives until it is stopped, like W3's will."""

    def __init__(self):
        self.plan = None
        self.stop_event = threading.Event()
        self.stub = None
        self.on_start = None

    def plan_job(self, mission, done, aborted, extra, start_pose=None):
        from stub_nav import StubNav
        self.stub = StubNav()
        return self.stub.plan_job(mission, done, aborted, extra, start_pose)

    def execute_line(self, line_id):
        if self.on_start:
            self.on_start()
        stopped = self.stop_event.wait(timeout=3.0)
        return {"line_id": line_id, "status": "stopped" if stopped else "done", "progress_m": 0.2}

    def stop(self):
        self.stop_event.set()


def test_object_seen_while_the_executor_is_driving(tmp_path):
    """Real threads and the real clock: the agent itself stops a running line."""
    import job_runner
    nav = BlockingNav()
    h = Harness(tmp_path, ["y", "a"], nav_backend=nav,
                settings=Settings(poll_s=0.01, stop_join_s=2.0, classify_s=0.0))
    h.runner.clock, h.runner.sleep = time.monotonic, time.sleep
    h.io.clock = time.monotonic
    nav.on_start = lambda: threading.Timer(0.2, lambda: h.io.set_objects([dict(OBJ)])).start()
    start = time.monotonic()
    h.runner.run_job()
    assert time.monotonic() - start < 2.0               # stopped long before the 3 s drive
    assert nav.stop_event.is_set() and h.io.stop_calls >= 1
    assert h.log.state("L1") == "Aborted"
    assert h.op.prompts[-1].startswith("Unexpected object")
    assert job_runner  # imported for clarity of what is under test


def test_w6_answer_words_and_object_passed_through(harness):
    """W6's scripted operator answers 'yes' and 'plan_around'; the object keeps x, y, size_m
    so W3 can hold the footprint 0.20 m away (PL-6)."""
    h = harness(["yes", "yes", "yes", "yes", "plan_around"])
    _l2_object(h)
    h.runner.run_job()
    obs = h.runner.extra_obstacles[0]
    assert (obs["face_x"], obs["face_y"], obs["size_m"]) == (0.80, 0.70, 0.25)
    assert obs["x"] != 0.80 or obs["y"] != 0.70          # pushed behind the face (W8)
    assert h.log.events("object")[-1]["decision"] == "plan"


def test_plan_around_square_lies_behind_the_visible_face(harness):
    """W8: the detector reports the visible face's centroid and the extent it saw. The
    obstacle is a square of that extent behind the face, away from the robot: for a 0.2 m
    box seen face-on it is the box itself, not a square reaching 0.1 m toward the robot."""
    h = harness()
    h.io.x, h.io.y, h.io.heading_deg = 0.40, 0.70, 0.0       # robot west of the box, facing it
    face = {"id": "B", "x": 0.90, "y": 0.70, "size_m": 0.20, "moving": False, "distance_m": 0.3}
    cx, cy = h.runner.obstacle_centre(face, 0.20)
    assert abs(cx - 1.00) < 1e-6 and abs(cy - 0.70) < 1e-6   # true box: x 0.90..1.10
    h.io.pose_stamp = None
    assert h.runner.obstacle_centre(face, 0.20) == (0.90, 0.70)


def test_an_object_that_turns_out_to_move_is_waited_out_as_a_person(harness):
    """Live S4 (W8): the detector reports a person as not moving for its first second; the
    runner watches for classify_s after the stop and then treats it as a person (SF-3)."""
    h = harness(["w"])
    still = dict(PERSON, moving=False)
    h.io.set_objects([still])
    calls = {"n": 0}
    real = h.io.objects

    def objects():
        calls["n"] += 1
        objs, age = real()
        if calls["n"] > 5 and objs:                  # flagged moving after a few polls
            objs = [dict(o, moving=True) for o in objs]
        return objs, age
    h.io.objects = objects
    h.io.set_objects([still], clear_after_s=2.0)
    h.runner.plan = {"order": [], "lines": [], "transits": [], "unplannable": []}
    decision = h.runner.handle_object("L2", still)
    assert decision == "wait"
    assert any("moving object (a person?)" in t for t in h.said)
    assert any("clear for 3 s" in t for t in h.said)

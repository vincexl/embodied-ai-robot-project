"""Ctrl+C: the stop is really sent, the job ends, and nothing moves again without a new
request and a new yes (SF-5). Claude-written, 2026-11-28."""
from __future__ import annotations

import os
import re
import signal
import subprocess
import sys
import textwrap
import threading
import time
from pathlib import Path

import pytest

from conftest import OBJ
from interrupts import StopOnSignal
from job_runner import Settings

AGENT_DIR = Path(__file__).resolve().parents[1]
ON = Settings(poll_s=0.05, return_to_dock=True)


def blocking(h, result=None):
    """A backend call that lasts until something calls stop(), like a real line or drive."""
    started, stopped = threading.Event(), threading.Event()
    stop = h.stub.stop
    h.stub.stop = lambda: (stop(), stopped.set())

    def run(*a, **k):
        started.set()
        assert stopped.wait(10), "nobody stopped the car"
        return dict(result or {"line_id": a[0], "status": "aborted", "progress_m": 0.1,
                               "reason": "stop requested"})
    return run, started


# ── the job ends and stays ended ─────────────────────────────────────────
def test_ctrl_c_during_a_line_ends_the_job_without_a_question(harness):
    h = harness(["y"], settings=ON)
    h.stub.execute_line, started = blocking(h)
    out = {}
    t = threading.Thread(target=lambda: out.update(h.runner.run_job()))     # as the model's tool does
    t.start()
    assert started.wait(5)
    h.runner.interrupt("Ctrl+C")
    t.join(10)
    assert out["outcome"] == "aborted by Ctrl+C" and "return_to_dock" not in out
    assert len(h.op.prompts) == 1                       # only the "Draw ...?" before it
    assert h.io.stop_calls >= 1 and h.log.ids_in("Aborted") and not h.log.ids_in("Running")


def test_ctrl_c_wins_over_a_stop_latch_cleared_in_the_same_instant(harness):
    # interrupt lands after the runner's checks and before the backend clears the latch
    h = harness(["y"])
    run, _ = blocking(h)

    def execute_line(lid):
        h.runner.interrupt("Ctrl+C")
        h.stub.stopped = False                          # what clear_stop() does
        n = h.io.stop_calls
        end = time.time() + 3
        while h.io.stop_calls == n and time.time() < end:
            time.sleep(0.005)
        again.append(h.io.stop_calls > n)       # asserted below: a worker's assert is swallowed
        h.stub.stop()
        return run(lid)
    again = []
    h.stub.execute_line = execute_line
    assert h.runner.run_job()["outcome"] == "aborted by Ctrl+C"
    assert again == [True], "the watching loop did not stop it again"


def test_ctrl_c_wins_over_a_latch_cleared_during_the_dock_drive(harness):
    h = harness(["y"] * 4, settings=ON)
    again = []

    def go_to(x, y, clear_stop=True):
        h.runner.interrupt("Ctrl+C")
        h.stub.stopped = False
        n, end = h.io.stop_calls, time.time() + 3
        while h.io.stop_calls == n and time.time() < end:
            time.sleep(0.005)
        again.append(h.io.stop_calls > n)
        return {"status": "aborted", "reason": "stop requested"}
    h.stub.go_to = go_to
    assert h.runner.run_job()["outcome"] == "aborted by Ctrl+C"
    assert again == [True], "the watching loop did not stop it again"


@pytest.mark.parametrize("typed", ["y", "", "r"])
def test_an_answer_typed_after_ctrl_c_counts_for_nothing(harness, typed):
    h = harness()

    def ask(prompt):
        h.runner.interrupt("Ctrl+C")
        return typed
    h.runner.ask = ask
    assert h.runner.run_job()["outcome"] == "aborted by Ctrl+C"
    assert h.stub.executed == [] and not h.log.ids_in("Approved")
    # not even for a moment: no answer and no approval was ever written to the job log
    assert not [r for r in h.log.records() if r.get("kind") == "answer" or r.get("outcome") == "Approved"]


def test_ctrl_c_during_the_person_wait(harness):
    h = harness(["y"])
    h.io.scenario["L1"] = {"object": dict(OBJ, moving=True)}
    h.io.scenario["L2"] = {"object": dict(OBJ, moving=True)}
    real = h.runner.wait_until_clear

    def wait(*a):
        h.runner.interrupt("Ctrl+C")
        return real(*a)
    h.runner.wait_until_clear = wait
    assert h.runner.run_job()["outcome"] == "aborted by Ctrl+C"
    assert "Still not clear" not in h.text()    # it did not sit out the 120 s first


def test_ctrl_c_during_the_dock_drive(harness):
    h = harness(["y"] * 4, settings=ON)
    h.stub.go_to, started = blocking(h, {"status": "aborted", "reason": "stop requested"})
    out = {}
    t = threading.Thread(target=lambda: out.update(h.runner.run_job()))
    t.start()
    assert started.wait(10)
    h.runner.interrupt("Ctrl+C")
    t.join(10)
    assert out["outcome"] == "aborted by Ctrl+C"
    assert not any(p.startswith("Dock drive") for p in h.op.prompts)


def test_motion_is_refused_until_the_next_request_and_approvals_are_dropped(harness):
    h = harness(["y"])
    plan = h.runner.make_plan()
    lid = plan["order"][0]
    assert h.runner.ask_permission(lid) == "y" and h.log.ids_in("Approved") == [lid]
    h.runner.interrupt("Ctrl+C")
    assert "stopped by Ctrl+C" in h.runner.execute_line(lid)["refused"]     # the model tries again
    assert "refused" in h.runner.run_job()
    assert h.runner.begin_request() is None
    assert h.log.ids_in("Approved") == []
    assert "not Approved" in h.runner.execute_line(lid)["refused"]
    assert h.stub.executed == []


def test_a_new_request_waits_for_the_interrupted_job_to_close(harness):
    h = harness()
    asking, answer = threading.Event(), threading.Event()

    def ask(prompt):
        asking.set()
        answer.wait(5)
        return "y"
    h.runner.ask = ask
    t = threading.Thread(target=h.runner.run_job)
    t.start()
    assert asking.wait(5)
    h.runner.interrupt("Ctrl+C")
    assert "still closing" in h.runner.begin_request()
    assert h.runner.interrupted                         # the old job cannot come back to life
    answer.set()
    t.join(5)
    assert h.runner.begin_request() is None and h.runner.interrupted is None
    assert h.stub.executed == []


# ── the signal side ──────────────────────────────────────────────────────
class Runner:
    def __init__(self, fail=False):
        self.reasons, self.fail = [], fail

    def interrupt(self, reason):
        self.reasons.append(reason)
        if self.fail:
            raise RuntimeError("publisher's context is invalid")


def make(fail=False):
    t, said, left = [0.0], [], []
    s = StopOnSignal(Runner(fail), said.append, left.append, clock=lambda: t[0])
    return s, t, said, left


def test_one_ctrl_c_stops_and_stays_two_leave():
    s, t, said, left = make()
    s.handle(signal.SIGINT)
    assert s.runner.reasons == ["Ctrl+C"] and not left and "stop sent" in said[-1]
    t[0] = 5.0
    s.handle(signal.SIGINT)
    assert not left
    t[0] = 6.0
    s.handle(signal.SIGINT)
    assert left == [130] and len(s.runner.reasons) == 3     # stopped every time, also when leaving


def test_a_closed_terminal_stops_and_leaves():
    s, _, _, left = make()
    s.handle(signal.SIGHUP)
    assert s.runner.reasons == ["SIGHUP"] and left == [129]


def test_a_stop_that_failed_is_never_reported_as_sent():
    s, _, said, _ = make(fail=True)
    s.handle(signal.SIGINT)
    assert "NOT SENT" in said[-1] and "battery" in said[-1]
    assert not any("stop sent" in x for x in said)


# ── end to end: the real agent in a real terminal (stub robot, no model) ─
def test_ctrl_c_in_a_real_terminal(tmp_path):
    """agent.main() on a pty: Ctrl+C at You> and at an open question. ROSA and the model are
    replaced; input(), the threads and the signal path are the real ones."""
    import pty
    import select
    script = tmp_path / "run.py"
    script.write_text(textwrap.dedent(f"""
        import sys; sys.path.insert(0, {str(AGENT_DIR)!r})
        import asyncio, agent
        async def fake(runner, stub=False): return object(), []
        agent.build_agent = fake
        sys.argv = ["agent.py", "--stub", "--fresh-log"]
        asyncio.run(agent.main())
    """))
    env = dict(os.environ, JOB_LOG=str(tmp_path / "log.jsonl"), TERM="dumb")
    pid, fd = pty.fork()
    if pid == 0:
        os.execve(sys.executable, [sys.executable, "-u", str(script)], env)
    buf = [""]

    def expect(pattern, timeout=15):
        end = time.time() + timeout
        while time.time() < end:
            m = re.search(pattern, buf[0])
            if m:
                buf[0] = buf[0][m.end():]
                return
            if select.select([fd], [], [], 0.2)[0]:
                try:
                    buf[0] += os.read(fd, 4096).decode(errors="replace")
                except OSError:
                    break
        raise AssertionError(f"no {pattern!r} in: {buf[0][-600:]!r}")
    try:
        expect(r"You> ")
        os.write(fd, b"\x03")
        expect(r"Ctrl\+C: stop sent")                   # idle: the agent survives
        time.sleep(2.2)
        os.write(fd, b"/mark all\n")
        expect(r"Draw L\d .*\[y/n/skip/abort\] ")
        os.write(fd, b"\x03")
        expect(r"Ctrl\+C: stop sent")
        os.write(fd, b"y\n")                            # typed too late: must not count
        expect(r"Job aborted by Ctrl\+C")
        expect(r"You> ")                                # back at the prompt
        time.sleep(2.2)
        os.write(fd, b"\x03")
        expect(r"stop sent")
        os.write(fd, b"\x03")                           # twice: leaves at once
        expect(r"stop sent")
        end = time.time() + 5
        done = 0
        while not done and time.time() < end:
            done, status = os.waitpid(pid, os.WNOHANG)
            time.sleep(0.05)
        assert done == pid and os.WEXITSTATUS(status) == 130
        pid = 0
        assert '"outcome": "Running"' not in (tmp_path / "log.jsonl").read_text()
    finally:
        if pid:
            os.kill(pid, signal.SIGKILL)
            os.waitpid(pid, 0)
        os.close(fd)


# ── end to end: the stop reaches the ROS topics ──────────────────────────
ROS_SETUP = "/opt/ros/humble/setup.bash"


@pytest.mark.skipif(not os.path.exists(ROS_SETUP), reason="no ROS 2 here")
@pytest.mark.parametrize("order", ["ros first", "handler first"])
def test_ctrl_c_publishes_the_stop_on_ros(tmp_path, order):
    """A process using RosRobotIO gets a real SIGINT; a separate node must receive zero
    velocity and pen-up AFTER it. Domain 77 on localhost: this can never reach the car."""
    (tmp_path / "car.py").write_text(textwrap.dedent(f"""
        import sys, os, time; sys.path.insert(0, {str(AGENT_DIR)!r})
        from robot_io import RosRobotIO
        from interrupts import StopOnSignal
        class R:
            def interrupt(self, reason): io.stop_motion()
        s = StopOnSignal(R(), lambda t: print(t, flush=True), os._exit)
        if {order == "handler first"}:
            s.install()                 # rclpy.init must not take the signals back
            io = RosRobotIO("ctrl_c_test")
        else:
            io = RosRobotIO("ctrl_c_test")
            s.install()
        print("ready", flush=True)
        while True: time.sleep(0.1)
    """))
    (tmp_path / "listen.py").write_text(textwrap.dedent("""
        import rclpy, time
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Int32
        rclpy.init(); n = rclpy.create_node("listener")
        n.create_subscription(Twist, "/pico/cmd_vel", lambda m: print("VEL", m.linear.x, m.angular.z, flush=True), qos_profile_sensor_data)
        n.create_subscription(Int32, "/pico/pen/cmd", lambda m: print("PEN", m.data, flush=True), 10)
        while True:
            rclpy.spin_once(n, timeout_sec=0.1)
            if n.count_publishers("/pico/cmd_vel") and n.count_publishers("/pico/pen/cmd"):
                print("MATCHED", flush=True); break
        rclpy.spin(n)
    """))
    env = dict(os.environ, ROS_DOMAIN_ID="77", ROS_LOCALHOST_ONLY="1")
    logs = {k: tmp_path / f"{k}.log" for k in ("car", "listen")}
    procs = {k: subprocess.Popen(["bash", "-c", f"source {ROS_SETUP} && exec python3 -u {tmp_path}/{k}.py"],
                                 env=env, stdout=open(logs[k], "w"), stderr=subprocess.STDOUT)
             for k in logs}

    def wait_for(k, text, timeout=20):
        end = time.time() + timeout
        while time.time() < end:
            if text in logs[k].read_text():
                return
            time.sleep(0.1)
        raise AssertionError(f"{k}: no {text!r} in {logs[k].read_text()!r}")
    try:
        wait_for("car", "ready")
        wait_for("listen", "MATCHED")
        time.sleep(1.0)
        assert "VEL" not in logs["listen"].read_text()
        procs["car"].send_signal(signal.SIGINT)
        wait_for("car", "stop sent", 5)
        wait_for("listen", "VEL 0.0 0.0", 5)
        wait_for("listen", "PEN 0", 5)
        assert "invalid" not in logs["car"].read_text() and procs["car"].poll() is None
    finally:
        for p in procs.values():
            p.kill()
            p.wait()

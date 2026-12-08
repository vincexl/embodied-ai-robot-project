"""Ctrl+C stops the car and keeps the agent alive (SF-5). Claude-written, 2026-11-28.

Before this, Ctrl+C did not send a stop. rclpy's own SIGINT handler shut the ROS context
down first, so the agent's zero velocity and pen-up failed with "publisher's context is
invalid" (trace of take edge1_20261128), and only the Pico's 0.5 s command timeout was left
to stop the wheels. A job started by the model runs on another thread, which Ctrl+C does not
reach, so it could also go on asking questions.

Now robot_io.py starts rclpy without signal handlers, and this class owns the signals. The
handler only writes one byte to a pipe: it can run in the middle of anything the main thread
does, so it must not take a lock or publish. A thread of its own reads the pipe and stops the
car through runner.interrupt(), whichever thread the job is on.

    Ctrl+C                       stop, end the job, back to the You> prompt
    Ctrl+C again within 2 s      stop, then leave the agent
    SIGTERM, SIGHUP              stop, then leave (docker stop, the terminal was closed)
"""
from __future__ import annotations

import os
import signal
import threading
import time
from typing import Callable

DOUBLE_S = 2.0


class StopOnSignal:
    def __init__(self, runner, say: Callable[[str], None], leave: Callable[[int], None],
                 clock: Callable[[], float] = time.monotonic):
        self.runner, self.say, self.leave, self.clock = runner, say, leave, clock
        self._last: float | None = None
        self._r, self._w = os.pipe()
        os.set_blocking(self._w, False)         # a full pipe must never block the handler

    def install(self) -> "StopOnSignal":
        threading.Thread(target=self._loop, daemon=True, name="stop-on-signal").start()
        for name in ("SIGINT", "SIGTERM", "SIGHUP"):
            if hasattr(signal, name):
                signal.signal(getattr(signal, name), self._on_signal)
        return self

    def _on_signal(self, signum, _frame) -> None:
        try:
            os.write(self._w, bytes([signum]))
        except BlockingIOError:
            pass                                # stops are already queued

    def _loop(self) -> None:
        while True:
            for signum in os.read(self._r, 64):
                try:
                    self.handle(signum)
                except Exception as exc:        # this thread must survive to stop the car again
                    print(f"\nstop handler error: {exc}; use the battery switch", flush=True)

    def handle(self, signum: int) -> None:
        now = self.clock()
        again = self._last is not None and now - self._last <= DOUBLE_S
        self._last = now
        ctrl_c = signum == signal.SIGINT
        name = "Ctrl+C" if ctrl_c else signal.Signals(signum).name
        leaving = again or not ctrl_c
        try:
            self.runner.interrupt(name)
            sent = True
        except Exception as exc:
            sent = False
            self.say(f"\n{name}: THE STOP COMMAND WAS NOT SENT ({exc}). Switch the battery off.")
        if sent:
            self.say(f"\n{name}: stop sent (wheels 0, pen up)."
                     + ("" if leaving else " If a question is open, press Enter to close it. "
                        "Ctrl+C again within 2 s leaves the agent."))
        if leaving:
            self.leave(130 if ctrl_c else 128 + signum)

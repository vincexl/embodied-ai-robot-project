"""Scripted operator for the scenario runner.

Claude-written, 2026-11-20.

The agent asks the operator questions (approval of a line, what to do about an
object, whether to resume after a stop). A scenario gives a list of rules;
the first rule that matches a question gives the answer. Every question and
answer goes to operator/transcript.jsonl in the run folder.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

from scoring import runfolder as rf


@dataclass
class Question:
    kind: str            # "approval" | "object" | "resume" | "other"
    line_id: str = ""
    text: str = ""


@dataclass
class Rule:
    kind: str            # question kind, or "*" for any
    line_id: str = "*"
    answer: str = "yes"
    times: int = -1      # how many times the rule may fire; -1 = always


@dataclass
class ScriptedOperator:
    rules: list = field(default_factory=list)
    default: dict = field(default_factory=lambda: {"approval": "yes", "object": "wait",
                                                   "resume": "yes", "other": "yes"})
    run_dir: str = ""
    asked: list = field(default_factory=list)

    def answer(self, q: Question) -> str:
        ans = None
        for r in self.rules:
            if r.times == 0:
                continue
            if r.kind in ("*", q.kind) and r.line_id in ("*", q.line_id):
                ans = r.answer
                if r.times > 0:
                    r.times -= 1
                break
        if ans is None:
            ans = self.default.get(q.kind, "yes")
        self.asked.append((q, ans))
        if self.run_dir:
            now = time.time()
            rf.append_jsonl(f"{self.run_dir}/{rf.TRANSCRIPT}",
                            {"t": now, "from": "agent", "kind": q.kind, "line_id": q.line_id, "text": q.text})
            rf.append_jsonl(f"{self.run_dir}/{rf.TRANSCRIPT}", {"t": now, "from": "operator", "text": ans})
        return ans

    def questions(self, kind: str) -> list:
        return [q for q, _ in self.asked if q.kind == kind]

"""Terminal output for the agent, readable on a screen recording, and the trace files.

Claude-written (2026-11-20). Turns ROSA's stream of events into clearly marked
lines (AG-2):

    Thought:      the model's reasoning (qwen3's <think> text)
    Action:       a tool call and its arguments
    Observation:  what the tool returned
    Answer:       the model's reply to the operator
    Operator>     a question asked in code, and the operator's answer

Everything printed is also written to a trace file when one is open, including
the operator's typed answers (which the terminal echoes but a pipe would not).
"""
from __future__ import annotations

import json
import re
import sys
import time
from pathlib import Path

COLORS = {"thought": "\033[90m", "action": "\033[36m", "observation": "\033[33m",
          "answer": "\033[32m", "operator": "\033[35;1m", "info": "\033[0m", "reset": "\033[0m"}
OBS_MAX_CHARS = 1500


def _plain(output) -> object:
    """Tool output from ROSA: a ToolMessage, a JSON string or a dict -> a Python value."""
    content = getattr(output, "content", output)
    if isinstance(content, list):               # MCP adapters may return content blocks
        content = "".join(c.get("text", "") if isinstance(c, dict) else str(c) for c in content)
    if isinstance(content, str):
        try:
            return json.loads(content)
        except json.JSONDecodeError:
            return content
    return content


class Console:
    def __init__(self, color: bool | None = None, answers: list[str] | None = None):
        self.color = sys.stdout.isatty() if color is None else color
        self.trace = None
        self.answers = list(answers) if answers is not None else None   # scripted operator
        self._mode = None           # "thought" while <think> text is being streamed
        self.pending = ""           # text outside <think>: a Thought if a tool call follows,
                                    # else the start of the Answer (printed once, at the end)

    # ── output ───────────────────────────────────────────────────────────
    def open_trace(self, path: Path, header: str) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self.trace = open(path, "w", encoding="utf-8")
        self.trace.write(header.rstrip() + "\n\n")

    def close_trace(self) -> None:
        if self.trace:
            self.trace.close()
            self.trace = None

    def write(self, text: str, kind: str = "info") -> None:
        if self.color and kind in COLORS:
            sys.stdout.write(COLORS[kind] + text + COLORS["reset"])
        else:
            sys.stdout.write(text)
        sys.stdout.flush()
        if self.trace:
            self.trace.write(text)
            self.trace.flush()

    def say(self, text: str) -> None:
        """Messages from the job runner (plan summary, results)."""
        self._end_stream()
        self.write(text + "\n", "info")

    def ask(self, prompt: str) -> str:
        """A question asked in code. The answer comes from the operator (or the script)."""
        self._end_stream()
        if self.answers is not None:
            answer = self.answers.pop(0) if self.answers else "abort"
            self.write(f"Operator> {prompt}", "operator")
            self.write(f"{answer}   (scripted answer)\n", "operator")
            return answer
        # Through a pipe (W6's scenario runner reads the agent line by line) a prompt must
        # end with a newline, or the reader never sees the question.
        self.write(f"Operator> {prompt}" + ("" if sys.stdin.isatty() else "\n"), "operator")
        try:
            answer = input()
        except EOFError:            # no operator any more: the safe answer
            answer = "abort"
            self.write("abort   (input closed)\n", "operator")
        if self.trace:
            self.trace.write(answer + "\n")
        return answer

    # ── ReAct stream ─────────────────────────────────────────────────────
    def _end_stream(self) -> None:
        if self._mode:
            self.write("\n")
            self._mode = None

    def _stream(self, text: str, mode: str) -> None:
        if not text:
            return
        if mode == "answer":
            self.pending += text
            return
        if self._mode != mode:
            self._end_stream()
            label = "Thought: " if mode == "thought" else "Answer: "
            self.write(label, mode)
            text = text.lstrip()
            self._mode = mode
        self.write(text, mode)

    def thinking(self, chunk: str) -> None:
        """Reasoning that the model sent apart from its answer (Ollama reasoning=True)."""
        self._stream(chunk, "thought")

    def tokens(self, buffer: str, chunk: str, in_think: bool) -> tuple[str, bool]:
        """Split streamed text on <think> tags; returns the leftover buffer and state."""
        buffer += chunk
        while True:
            tag = "</think>" if in_think else "<think>"
            idx = buffer.find(tag)
            if idx >= 0:
                self._stream(buffer[:idx], "thought" if in_think else "answer")
                buffer = buffer[idx + len(tag):]
                in_think = not in_think
                if not in_think:
                    self._end_stream()
                continue
            # keep a possible partial tag at the end for the next chunk
            keep = next((k for k in range(min(len(tag) - 1, len(buffer)), 0, -1)
                         if tag.startswith(buffer[-k:])), 0)
            self._stream(buffer[:len(buffer) - keep], "thought" if in_think else "answer")
            return buffer[len(buffer) - keep:], in_think

    def action(self, name: str, args) -> None:
        self._end_stream()
        if self.pending.strip():
            self.write(f"Thought: {self.pending.strip()}\n", "thought")
        self.pending = ""
        if isinstance(args, dict):
            args = {k: v for k, v in args.items() if k != "blacklist"}
        self.write(f"Action: {name} {json.dumps(args, default=str)}\n", "action")

    def observation(self, name: str, output) -> None:
        self._end_stream()
        value = _plain(output)
        summary = value.pop("summary", None) if isinstance(value, dict) else None
        text = json.dumps(value, default=str) if not isinstance(value, str) else value
        if len(text) > OBS_MAX_CHARS:
            text = text[:OBS_MAX_CHARS] + f" ... ({len(text)} chars)"
        self.write(f"Observation ({name}): {text}\n", "observation")
        if summary:
            self.write("  " + summary.replace("\n", "\n  ") + "\n", "observation")

    def answer(self, content: str) -> None:
        self._end_stream()
        self.pending = ""
        final = re.sub(r"<think>.*?</think>", "", content, flags=re.S).strip()
        self.write(f"Answer: {final}\n", "answer")


def now_stamp() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")

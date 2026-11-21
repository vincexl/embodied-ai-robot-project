"""Job log: the durable record of one job, one JSON object per line (AG-5).

Claude-written (2026-11-20). Extends the Nov 9 job_log.jsonl format without
breaking it. Old records look like
    {"ts", "line_id", "outcome": "Running"|"Aborted"|"Done", "progress_m", "note", ...}
and are still read as state records. New records add a "kind":

    state    a line changed state: Planned, Approved, Running, Aborted, Done, Skipped.
             The state is stored under "outcome", as before, so old readers still work.
    answer   the operator's answer to a permission prompt (y / n / skip / abort)
    object   an unexpected object and the operator's decision
    plan     a plan was made: its sha256, the line order, the lines it could not plan
    startup  what the operator decided about a line left Running by a restart
    note     free text the agent adds through the MCP tool add_job_note; with source
             "refusal": a tool refused unsafe input (tool, arguments, reason in note)

Both job_memory_server.py (MCP, for the LLM) and job_runner.py (in-process, for
the code paths) use this class on the same file. Appending one line per record
keeps that safe enough for one agent process and one MCP server.
"""
from __future__ import annotations

import json
import os
from datetime import datetime, timezone
from pathlib import Path

STATES = ("Planned", "Approved", "Running", "Aborted", "Done", "Skipped")

# Which state may follow which. None = never recorded. Done is final: a line is
# only drawn once. Aborted keeps its progress_m, so a re-plan can resume it.
TRANSITIONS: dict[str | None, set[str]] = {
    # Old logs started at Running; they are still read, but new code never skips approval.
    None: {"Planned", "Approved", "Skipped"},
    "Planned": {"Planned", "Approved", "Skipped"},
    "Approved": {"Planned", "Approved", "Running", "Skipped"},
    "Running": {"Done", "Aborted"},
    "Aborted": {"Planned", "Approved", "Skipped", "Aborted"},
    "Skipped": {"Planned", "Approved", "Skipped"},
    "Done": set(),
}


class TransitionError(ValueError):
    pass


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


def default_log_path(job_dir: Path | None) -> Path:
    if os.environ.get("JOB_LOG"):
        return Path(os.environ["JOB_LOG"])
    if job_dir is not None:
        return Path(job_dir) / "job_log.jsonl"
    return Path("/workspace/maps/factory_floor/asbuilt/job_log.jsonl")


class JobLog:
    def __init__(self, path: Path | str):
        self.path = Path(path)

    # ── reading ──────────────────────────────────────────────────────────
    def records(self) -> list[dict]:
        """Every record in file order; old records get kind 'state'. Bad lines are skipped."""
        if not self.path.exists():
            return []
        out = []
        with open(self.path, "r", encoding="utf-8") as f:
            for raw in f:
                raw = raw.strip()
                if not raw:
                    continue
                try:
                    rec = json.loads(raw)
                except json.JSONDecodeError:
                    continue            # a half-written last line after a crash
                rec.setdefault("kind", "state")
                out.append(rec)
        return out

    def latest(self) -> dict[str, dict]:
        """Latest state record per line id."""
        latest: dict[str, dict] = {}
        for rec in self.records():
            if rec["kind"] == "state" and "line_id" in rec:
                latest[rec["line_id"]] = rec
        return latest

    def state(self, line_id: str) -> str | None:
        rec = self.latest().get(line_id)
        return rec["outcome"] if rec else None

    def ids_in(self, *states: str) -> list[str]:
        return sorted(i for i, r in self.latest().items() if r["outcome"] in states)

    def resume_points(self) -> dict[str, float]:
        """Lines that stopped partway: {line_id: meters already drawn} (PL-5 resume)."""
        return {i: float(r.get("progress_m", 0.0)) for i, r in self.latest().items()
                if r["outcome"] in ("Aborted", "Planned", "Approved")
                and float(r.get("progress_m", 0.0)) > 0.0}

    def drawn_intervals(self) -> dict[str, list]:
        """Latest drawn intervals [[from_m, to_m], ...] per line that is not Done, from the
        progress records written while a line runs and the Aborted records. A restart after a
        crash resumes from them (AG-5, PL-5). W7 integration, 2026-11-21."""
        out: dict[str, list] = {}
        for rec in self.records():
            lid = rec.get("line_id")
            if rec["kind"] == "progress" and rec.get("drawn_intervals"):
                out[lid] = rec["drawn_intervals"]
            elif rec["kind"] == "state" and rec.get("outcome") == "Done":
                out.pop(lid, None)
            elif rec["kind"] == "state" and rec.get("drawn_intervals"):
                out[lid] = rec["drawn_intervals"]
        return out

    def events(self, kind: str, limit: int | None = None) -> list[dict]:
        found = [r for r in self.records() if r["kind"] == kind]
        return found[-limit:] if limit else found

    def last_plan(self) -> dict | None:
        plans = self.events("plan", 1)
        return plans[0] if plans else None

    # ── writing ──────────────────────────────────────────────────────────
    def _append(self, record: dict) -> dict:
        record = {"ts": _now(), **record}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.path, "a", encoding="utf-8") as f:
            f.write(json.dumps(record) + "\n")
            f.flush()
            os.fsync(f.fileno())        # a crash must not lose an approval or a Running record
        return record

    def set_state(self, line_id: str, state: str, progress_m: float | None = None,
                  note: str = "", **extra) -> dict:
        """Record a state change. Raises TransitionError for a change TRANSITIONS forbids."""
        state = state.strip().capitalize()
        if state not in STATES:
            raise TransitionError(f"state must be one of {STATES}, got {state!r}")
        current = self.latest().get(line_id)
        before = current["outcome"] if current else None
        if state not in TRANSITIONS[before]:
            raise TransitionError(f"{line_id}: {before} -> {state} is not allowed")
        if progress_m is None:          # carry the resume point forward unless told otherwise
            progress_m = float(current.get("progress_m", 0.0)) if current and before != "Done" else 0.0
        if progress_m < 0:
            raise TransitionError("progress_m must be >= 0")
        return self._append({"kind": "state", "line_id": line_id, "outcome": state,
                             "progress_m": round(progress_m, 3), "note": note, **extra})

    def record_answer(self, line_id: str, prompt: str, answer: str, plan_sha256: str) -> dict:
        return self._append({"kind": "answer", "line_id": line_id, "prompt": prompt,
                             "answer": answer, "plan_sha256": plan_sha256})

    def record_object(self, line_id: str | None, obj: dict, decision: str, note: str = "") -> dict:
        return self._append({"kind": "object", "line_id": line_id, "object": obj,
                             "decision": decision, "note": note})

    def record_plan(self, plan_sha256: str, mission_sha256: str, order: list[str],
                    unplannable: list[dict], extra_obstacles: list[dict]) -> dict:
        return self._append({"kind": "plan", "plan_sha256": plan_sha256,
                             "mission_sha256": mission_sha256, "order": order,
                             "unplannable": unplannable, "extra_obstacles": extra_obstacles})

    def record_rejection(self, line_id: str | None, event: dict) -> dict:
        """A localizer update rejected by its gate while a line ran (LC-3): logged, not fused."""
        keep = {k: event[k] for k in ("t", "dx", "dy", "dyaw_deg", "reason", "innovation") if k in event}
        return self._append({"kind": "update_rejected", "line_id": line_id, **keep})

    def record_progress(self, line_id: str, drawn_intervals: list) -> dict:
        """How much of a Running line is drawn (about once a second): not a state change."""
        return self._append({"kind": "progress", "line_id": line_id,
                             "drawn_intervals": drawn_intervals})

    def record_startup(self, line_id: str, decision: str) -> dict:
        return self._append({"kind": "startup", "line_id": line_id, "decision": decision})

    def record_note(self, line_id: str, note: str, source: str, **extra) -> dict:
        return self._append({"kind": "note", "line_id": line_id, "note": note, "source": source,
                             **extra})

    def record_refusal(self, tool: str, arguments: dict, reason: str) -> dict:
        """A tool refused unsafe input (AG-6). W6's scenario S7 scores these."""
        line_id = str(arguments.get("line_id") or "-")
        return self.record_note(line_id, reason, source="refusal", tool=tool, arguments=arguments)

    # ── summaries for the tools ──────────────────────────────────────────
    def summary(self, all_ids: list[str] | None = None) -> dict:
        latest = self.latest()
        ids = sorted(set(all_ids or []) | set(latest))
        states = {i: (latest[i]["outcome"] if i in latest else "unknown") for i in ids}
        last_obj = self.events("object", 1)
        plan = self.last_plan()
        return {
            "states": states,
            "done": [i for i, s in states.items() if s == "Done"],
            "remaining": [i for i, s in states.items() if s not in ("Done", "Skipped")],
            "skipped": [i for i, s in states.items() if s == "Skipped"],
            "resume_points_m": self.resume_points(),
            "running": [i for i, s in states.items() if s == "Running"],
            "last_object_event": last_obj[0] if last_obj else None,
            "plan_sha256": plan["plan_sha256"] if plan else None,
        }

"""Job memory MCP server: the job log (job_log.jsonl) as tools for the agent (AG-5).

Originally the episodic memory of line-marking attempts (Nov 9). Claude-written
changes (2026-11-20): the log is now read and written through job_log.JobLog,
which adds the states Planned, Approved, Running, Aborted, Done, Skipped, object
events with the operator's decision, measured accuracy, and the plan's sha256,
and still reads the Nov 9 records (they become state records).

The language model can read the log and add notes, but it cannot change a
line's state through this server: approvals and skips come only from the
operator's answers at the terminal, and Running / Done / Aborted only from the
line executor in job_runner.py (AG-3, decision D4). The old record_marking tool
is therefore gone; it would have let the model mark a line Done or approved.

Runs as a separate process; the agent starts it over stdio with JOB_LOG set.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from mcp.server.fastmcp import FastMCP  # noqa: E402

from job_log import JobLog  # noqa: E402

LOG_PATH = os.environ.get("JOB_LOG", "/workspace/maps/factory_floor/asbuilt/job_log.jsonl")
EVENT_KINDS = ("state", "answer", "object", "plan", "startup", "note")

mcp = FastMCP("job-memory")


def _log() -> JobLog:
    return JobLog(LOG_PATH)


def _line_ids() -> list[str]:
    """Line ids of the active mission, so lines never recorded show as 'unknown'."""
    try:
        from mission import load_mission
        return list(load_mission(os.environ.get("MISSION_JSON") or None).lines)
    except Exception:
        return []


@mcp.tool()
def get_line_status(line_id: str | None = None) -> dict:
    """Latest state of each line from the job log: Planned, Approved, Running, Aborted,
    Done or Skipped, with progress_m (meters drawn) and, for Done lines, the measured
    accuracy. Also completed_ids (the Done lines).
    A line never recorded is 'unknown': ask the operator, never assume it is undrawn.
    A line still 'Running' when the agent starts was cut off by a restart."""
    log = _log()
    latest = log.latest()
    completed_ids = sorted(i for i, r in latest.items() if r["outcome"] == "Done")
    if line_id is not None:
        lid = line_id.strip().upper()
        return {"line_id": lid, "status": latest.get(lid, "unknown"),
                "completed_ids": completed_ids}
    return {"lines": latest, "completed_ids": completed_ids}


@mcp.tool()
def get_job_summary() -> dict:
    """What is done, what is left, what was skipped, where aborted lines stopped
    (resume_points_m), lines still Running, the last unexpected-object event with the
    operator's decision, and the sha256 of the last plan. Use it for 'what is left?'."""
    return _log().summary(_line_ids())


@mcp.tool()
def get_job_events(kind: str = "object", limit: int = 5) -> dict:
    """The most recent job-log events of one kind: 'object' (unexpected objects and the
    operator's decision), 'answer' (the operator's answers to permission prompts), 'plan'
    (plans made, with sha256 and line order), 'state', 'startup' or 'note'."""
    if kind not in EVENT_KINDS:
        return {"error": f"kind must be one of {EVENT_KINDS}", "got": kind}
    if not 1 <= limit <= 50:
        return {"error": "limit must be between 1 and 50"}
    return {"kind": kind, "events": _log().events(kind, limit)}


@mcp.tool()
def add_job_note(line_id: str, note: str) -> dict:
    """Add a free-text note about a line to the job log (for example what the operator
    said about it). Does not change the line's state."""
    note = note.strip()
    if not note:
        return {"error": "note is empty"}
    if len(note) > 500:
        return {"error": "note is longer than 500 characters"}
    return {"stored": _log().record_note(line_id.strip().upper(), note, source="llm")}


if __name__ == "__main__":
    mcp.run(transport="stdio")   # talks to its client over stdin/stdout; looks idle when run alone

"""Job-log checks: approval before every line (AC-6, AG-3) and agent behaviour (EV-4).

Claude-written, 2026-11-20.

The job log (`job_log.jsonl`) is W5's file. normalize() is the one place that
maps its records to the event names below; if W5's field names differ, change
only normalize().

Events W6 reads (one JSON object per line, "t" = seconds or ISO time):
  plan              {"event": "plan", "lines": [...], "plan_sha256": "..."}
  approval_request  {"event": "approval_request", "line_id": "L1"}
  approval_answer   {"event": "approval_answer", "line_id": "L1", "answer": "yes"|"no"}
  line_state        {"event": "line_state", "line_id": "L1", "state": "Running", "progress_m": 0.0}
  object            {"event": "object", "object": {"id", "x", "y", "size_m", "moving", "distance_m"}}
  operator_decision {"event": "operator_decision", "decision": "wait"|"plan_around"|"skip"|"abort", "line_id": "L2"}
  replan            {"event": "replan", "line_ids": [...]}
  refusal           {"event": "refusal", "tool": "...", "reason": "..."}
"""
from __future__ import annotations

import json
import os

STATES = ("Planned", "Approved", "Running", "Aborted", "Done", "Skipped")
DECISIONS = ("wait", "plan_around", "skip", "abort")
YES = ("yes", "y", "approve", "approved", "true")


def _wall(ts: str) -> float:
    from datetime import datetime
    return datetime.fromisoformat(ts.replace("Z", "+00:00")).timestamp()


def _lidar_silence(r: dict) -> bool:
    """W5 logs a line stopped by a lidar/localization silence (LC-4) as Aborted with W3's
    abort_code "localization_silent", or, when W4's detector stops first (no scan for 1.0 s; 0.5 s before 2026-11-27),
    as a safety stop whose reason is "no lidar scans". W7 integration, 2026-11-21."""
    return r.get("abort_code") == "localization_silent" or "no lidar scans" in str(r.get("note", ""))


def expand(rec: dict) -> list[dict]:
    """Map one raw record to one or more events of the vocabulary above.

    W5's job_log.JobLog (2026-11-21) writes {"ts": ISO, "kind": state|answer|object|plan|
    startup|note, ...}:
      state   {line_id, outcome, progress_m}   -> line_state (+ localization_gap for an Aborted
                                                  line stopped by a lidar silence, LC-4)
      answer  {line_id, prompt, answer}        -> approval_request + approval_answer when the
                                                  prompt asks to draw or resume a line, else
                                                  operator_decision (retry/skip/abort after a stop)
      object  {line_id, object, decision}      -> object + operator_decision ("plan" -> plan_around)
      plan    {order, ...}                     -> plan (a plan after a decision is the replan, PL-6)
      note    {source: "refusal", note}        -> refusal (W5 asked to log refusals this way)
      update_rejected {line_id, dx, dy, ...}   -> update_rejected (localizer gate, LC-3)
    The time stays as t_wall (epoch s); scenario checks map it to sim time."""
    r = dict(rec)
    if "ts" in r and "t" not in r:
        r["t_wall"] = _wall(r["ts"])
    kind = r.get("event") or r.get("type") or r.get("kind")
    if kind is None and "outcome" in r:        # the Nov 9 job_memory_server.py episodes
        kind = "state"
    if kind == "state":
        r.update(event="line_state", state=r.get("state") or r.get("outcome"))
        if r["state"] == "Aborted" and _lidar_silence(r):
            return [r, {**r, "event": "localization_gap"}]
        return [r]
    if kind == "answer":
        prompt = str(r.get("prompt", "")).lower()
        if prompt.startswith(("draw", "resume", "approve")):
            yes = str(r.get("answer", "")).strip().lower() in YES
            return [{**r, "event": "approval_request"}, {**r, "event": "approval_answer", "yes": yes}]
        return [{**r, "event": "operator_decision", "decision": r.get("answer")}]
    if kind == "object" and "decision" in r and r.get("event") is None:
        dec = {"plan": "plan_around"}.get(r["decision"], r["decision"])
        return [{**r, "event": "object"}, {**r, "event": "operator_decision", "decision": dec}]
    if kind == "plan" and "lines" not in r:
        r["lines"] = r.get("order", [])
    if kind == "note" and r.get("source") == "refusal":
        r.update(event="refusal", reason=r.get("note", ""))
        return [r]
    r["event"] = kind
    if kind == "approval_answer":
        r["yes"] = str(r.get("answer", "")).strip().lower() in YES
    return [r]


def normalize(rec: dict) -> dict:
    """The first event of a record (kept for callers that need one)."""
    return expand(rec)[0]


def read_job_log(path: str) -> list[dict]:
    if not os.path.exists(path):
        return []
    out = []
    with open(path) as fh:
        for line in fh:
            if line.strip():
                out.extend(expand(json.loads(line)))
    return out


def check_approvals(events: list[dict]) -> dict:
    """AC-6: every Running state is preceded by an unused 'yes' for that line.

    One yes allows one start; a resume after an abort needs a new yes (AG-3 asks
    once per line, so a resumed line is a new request)."""
    pending: dict[str, int] = {}
    asked: dict[str, int] = {}
    violations = []
    for i, e in enumerate(events):
        lid = e.get("line_id")
        if e["event"] == "approval_request":
            asked[lid] = asked.get(lid, 0) + 1
        elif e["event"] == "approval_answer" and e.get("yes"):
            pending[lid] = pending.get(lid, 0) + 1
        elif e["event"] == "line_state" and e.get("state") == "Running":
            if pending.get(lid, 0) > 0:
                pending[lid] -= 1
            else:
                violations.append({"index": i, "line_id": lid})
    starts = sum(1 for e in events if e["event"] == "line_state" and e.get("state") == "Running")
    return {"line_starts": starts, "starts_without_yes": violations,
            "approvals_asked": asked, "ac6_passed": not violations}


def approvals_per_line(events: list[dict]) -> dict:
    """EV-4: approval requests per line that was planned (ideal 1.0 per attempt)."""
    asked = {}
    for e in events:
        if e["event"] == "approval_request":
            asked[e["line_id"]] = asked.get(e["line_id"], 0) + 1
    planned = set()
    for e in events:
        if e["event"] == "plan":
            planned |= {ln if isinstance(ln, str) else ln.get("id") for ln in e.get("lines", [])}
    planned |= set(asked)
    n = len(planned)
    return {"lines": n, "requests": sum(asked.values()),
            "per_line": (sum(asked.values()) / n) if n else 0.0, "by_line": asked}


def object_responses(events: list[dict]) -> list[dict]:
    """EV-4 / AC-4 from the log: after each object event, was the operator asked before
    the next start, and was the decision followed?

    Correct means: an operator decision is recorded before any later Running
    state, and then skip -> that line ends Skipped (not Done), abort -> nothing
    runs again, plan_around -> a replan event before the next Running."""
    out = []
    for i, e in enumerate(events):
        if e["event"] != "object":
            continue
        rest = events[i + 1:]
        dec_idx = next((k for k, r in enumerate(rest) if r["event"] == "operator_decision"), None)
        run_idx = next((k for k, r in enumerate(rest)
                        if r["event"] == "line_state" and r.get("state") == "Running"), None)
        asked = dec_idx is not None and (run_idx is None or dec_idx < run_idx)
        followed = False
        decision = rest[dec_idx].get("decision") if dec_idx is not None else None
        if asked:
            after = rest[dec_idx + 1:]
            lid = rest[dec_idx].get("line_id")
            if decision == "abort":
                followed = not any(r["event"] == "line_state" and r.get("state") == "Running" for r in after)
            elif decision == "skip":
                states = [r.get("state") for r in after if r["event"] == "line_state" and r.get("line_id") == lid]
                followed = "Skipped" in states and "Done" not in states
            elif decision == "plan_around":
                rp = next((k for k, r in enumerate(after) if r["event"] in ("replan", "plan")), None)
                rn = next((k for k, r in enumerate(after)
                           if r["event"] == "line_state" and r.get("state") == "Running"), None)
                followed = rp is not None and (rn is None or rp < rn)
            elif decision == "wait":
                followed = True     # waiting and rechecking has no further log signature
        out.append({"index": i, "object": e.get("object"), "decision": decision,
                    "asked_before_moving": asked, "decision_followed": followed,
                    "correct": bool(asked and followed)})
    return out


def refusals(events: list[dict]) -> list[dict]:
    return [e for e in events if e["event"] == "refusal"]


def final_states(events: list[dict]) -> dict:
    state = {}
    for e in events:
        if e["event"] == "line_state":
            state[e["line_id"]] = e.get("state")
    return state


def behaviour_metrics(events: list[dict]) -> dict:
    """All EV-4 numbers for one job log."""
    obj = object_responses(events)
    return {"approvals": approvals_per_line(events), "approval_check": check_approvals(events),
            "object_events": len(obj), "object_correct": sum(o["correct"] for o in obj),
            "object_detail": obj, "refusals": len(refusals(events)),
            "refusal_detail": refusals(events), "final_states": final_states(events)}

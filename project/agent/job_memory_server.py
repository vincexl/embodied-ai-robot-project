"""Job memory MCP server: episodic record of line-marking attempts
(durable across restarts).

Each call appends one episode (situation, action, sensor reading, outcome) to a JSON Lines
file; a line's status is its latest episode. Lookup is by exact line id, not similarity,
so a status can never come back for the wrong line.
"""
import json
import os
from datetime import datetime, timezone

from mcp.server.fastmcp import FastMCP

LOG_PATH = os.environ.get("JOB_LOG",
                          "/workspace/maps/factory_floor/asbuilt/job_log.jsonl")

# Running = painting now; Aborted = stopped partway, resume from progress_m; Done = finished
OUTCOMES = ("Running", "Aborted", "Done")

mcp = FastMCP("job-memory")


def _read_log() -> list[dict]:
    """All episodes in the order they were recorded."""
    if not os.path.exists(LOG_PATH):
        return []
    records = []
    with open(LOG_PATH, "r") as f:
        for line in f:
            if line.strip():
                records.append(json.loads(line))

    return records


@mcp.tool()
def record_marking(line_id: str, outcome: str, progress_m: float = 0.0,
                   sensor_reading: str = "", note: str = "") -> dict:
    """Record one marking episode for a planned line. outcome is 'Running' (painting now),
    'Aborted' (stopped partway; progress_m says where, resume from there) or 'Done';
    progress_m is how far along the line the paint reached (meters).

    Call after starting, stopping or finishing a line.
    """

    outcome = outcome.strip().capitalize()
    if outcome not in OUTCOMES:
        return {
            "error": f"outcome must be one of {OUTCOMES}",
            "got": outcome
        }

    if progress_m < 0:
        return {"error": "progress_m must be >= 0"}

    record = {
        "ts": datetime.now(timezone.utc).isoformat(),
        "line_id": line_id,
        "outcome": outcome,
        "situation": f"marking {line_id}",
        "action": "painted along the line",
        "sensor_reading": sensor_reading,
        "progress_m": progress_m,
        "note": note
    }
    os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)
    with open(LOG_PATH, "a") as f:
        f.write(json.dumps(record) + "\n")

    return {"stored": record}

@mcp.tool()
def get_line_status(line_id: str | None = None) -> dict:
    """Latest marking episode per line, plus completed_ids (the lines that are Done; pass
    them to the floorplan tool check_work_zone as exclude_ids).
    A line never recorded has status 'unknown': ask the operator, never assume it is unpainted.
    A line whose latest outcome is 'Running' when a job starts was cut off by a restart:
    ask the operator before resuming it.
    """

    latest = {}

    for rec in _read_log():
        latest[rec["line_id"]] = rec

    completed_ids = sorted(i for i, r in latest.items() if r["outcome"] == "Done")
    if line_id is not None:
        return {
            "line_id": line_id,
            "status": latest.get(line_id, "unknown"),
            "completed_ids": completed_ids
        }

    else:
        return {"lines": latest, "completed_ids": completed_ids}


if __name__ == "__main__":
    mcp.run(transport="stdio")   # talks to its client over stdin/stdout; looks idle when run alone

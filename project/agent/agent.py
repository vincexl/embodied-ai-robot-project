"""Line-marking ROSA agent on the real car.

Adapted from the Module 4 line-marking agent (structure, memory and job commands
are the same). Claude-written changes (Nov 9, 2026): the simulated robot position
is replaced by the car's localization estimate, and /goto and /confirm drive the
car with the tools in car_tools.py. The car has no pen yet, so "painting" a line
means driving along it.

  build_agent()      load MCP tools from both servers, build ROSA (LLM + tools + prompts)
  run_job_command()  deterministic /commands that read and write memory (no LLM involved)
  run_query()        free-text requests go to ROSA, with memory added as context
  main()             the You> loop that routes each input to one of the two paths

Memory:
  short-term  NEARBY           unpainted lines around the car; refreshed after moving
                               more than REFRESH_DISTANCE_M or finishing a line
  episodic    job_memory MCP   Running / Aborted / Done per line; survives restarts

Run inside the rosa-ros2 container, with the car connected and localization running:
    ros2 launch /workspace/project/localization/launch/localization.launch.py
    ros2 launch my_rplidar lidar.launch.py            # for the default /odometry/global
    python3 /workspace/project/agent/agent.py
"""
import asyncio
import json
import math
import os
from pathlib import Path

from langchain_mcp_adapters.client import MultiServerMCPClient
from langchain_ollama import ChatOllama
from rosa import ROSA, RobotSystemPrompts

from car_tools import CAR_TOOLS, go_to_point, get_robot_pose, stop_robot

AGENT_DIR = Path(__file__).resolve().parent

# stdio servers only inherit a minimal environment, so pass what they need explicitly
SERVER_ENV = {
    "FLOORPLAN_DXF": os.environ.get("FLOORPLAN_DXF", "/workspace/maps/factory_floor/factory_floor.dxf"),
    "JOB_LOG": os.environ.get("JOB_LOG", "/workspace/maps/factory_floor/asbuilt/job_log.jsonl"),
}
MCP_SERVERS = {
    name: {"command": "python3", "args": [str(AGENT_DIR / f"{name}_server.py")],
           "transport": "stdio", "env": SERVER_ENV}
    for name in ("floorplan", "job_memory")
}
MEMORY_TOOLS = ("record_marking", "get_line_status")
REFRESH_DISTANCE_M = 2.0

# Short-term memory: unpainted lines around the car, and where they were measured from.
NEARBY = {"measured_at": None, "lines": []}

# Latest episodic memory, loaded from the job_memory server before every decision.
JOB = {"done": [], "aborted": {}, "running": []}


# ── Helpers ───────────────────────────────────────────────────────────────
def car_xy() -> tuple[float, float]:
    """The car's position in the drawing frame. Raises if localization is not available."""
    pose = get_robot_pose.invoke({})
    if "error" in pose:
        raise RuntimeError(pose["error"])
    return pose["x"], pose["y"]


async def call(mcp_tools: dict, name: str, args: dict) -> dict:
    """Call an MCP tool from code and return its result as a dict (prints the call as evidence)."""
    kind = "memory" if name in MEMORY_TOOLS else "floorplan"
    print(f"Invoking {kind} tool: {name} {json.dumps(args)}")
    result = await mcp_tools[name].ainvoke(args)
    # langchain-mcp-adapters 0.1.x returns the tool's JSON as a string
    return json.loads(result) if isinstance(result, str) else result


async def drive_to(x: float, y: float) -> dict:
    """go_to_point in a worker thread, so the event loop keeps running while the car drives."""
    print(f"Invoking car tool: go_to_point {json.dumps({'x': x, 'y': y})}")
    return await asyncio.to_thread(go_to_point.invoke, {"x": x, "y": y})


async def line_info(mcp_tools: dict, line_id: str) -> dict | None:
    """Points and length of one planned line, from get_planned_lines."""
    plan = await call(mcp_tools, "get_planned_lines", {})
    return next((ln for ln in plan.get("lines", []) if ln["id"] == line_id), None)


async def load_job_memory(mcp_tools: dict) -> None:
    """Retrieve the episodic job memory (latest outcome per line) into JOB."""
    status = await call(mcp_tools, "get_line_status", {})
    lines = status.get("lines", {})
    JOB["done"] = status.get("completed_ids", [])
    JOB["aborted"] = {i: r["progress_m"] for i, r in lines.items() if r["outcome"] == "Aborted"}
    JOB["running"] = [i for i, r in lines.items() if r["outcome"] == "Running"]
    print(f"Retrieved episodic memory: done={JOB['done']} aborted={JOB['aborted']} running={JOB['running']}")


async def refresh_nearby(mcp_tools: dict, force: bool = False) -> None:
    """Rebuild the short-term memory of unpainted lines around the car."""
    here = car_xy()
    if (not force and NEARBY["measured_at"] is not None
            and math.dist(here, NEARBY["measured_at"]) < REFRESH_DISTANCE_M):
        return

    await load_job_memory(mcp_tools)
    zone = await call(mcp_tools, "check_work_zone",
                      {"x": here[0], "y": here[1], "exclude_ids": JOB["done"]})
    if "error" in zone or zone["state"] == "outside":
        NEARBY["lines"] = []          # no remaining lines, or none unpainted within the zone
    else:
        NEARBY["lines"] = [{"id": zone["line_id"], "distance_m": zone["distance_m"]}] + zone["also_in_zone"]
    NEARBY["measured_at"] = [round(here[0], 3), round(here[1], 3)]
    print(f"Short-term memory updated: {NEARBY}")


def memory_context() -> str:
    """Memory added in front of every free-text request."""
    x, y = car_xy()
    return (f"Context: car at ({x:.2f}, {y:.2f}) in the drawing frame.\n"
            f"Episodic job memory: lines already painted (Done) = {JOB['done']}; "
            f"Aborted lines with meters painted = {JOB['aborted']}; "
            f"still Running from an earlier session = {JOB['running']}.\n"
            f"Short-term memory: nearby unpainted lines measured at {NEARBY['measured_at']} = "
            f"{NEARBY['lines']}.")


# ── Agent ─────────────────────────────────────────────────────────────────
async def build_agent(llm: ChatOllama) -> tuple[ROSA, dict]:
    mcp_tools = await MultiServerMCPClient(MCP_SERVERS).get_tools()
    print(f"Loaded {len(mcp_tools)} MCP tool(s): {[t.name for t in mcp_tools]}")

    prompts = RobotSystemPrompts(
        embodiment_and_persona=(
            "You are a floor line-marking robot car. You paint planned lines from a CAD "
            "floor plan. An operator confirms before you paint."
        ),
        about_your_environment=(
            "Positions are in meters in the drawing frame of the floor plan. Your position "
            "comes from get_robot_pose. Planned lines come from the floorplan tools; which "
            "lines are painted comes from the job memory tool get_line_status."
        ),
        critical_instructions=(
            "Only move the car when the operator asks you to. Check get_car_status before "
            "driving and do not drive if it is not ready. If a move returns an error, stop "
            "and report it. "
            "The context lists the lines already painted, from episodic job memory. To choose "
            "the next line, call check_work_zone with the car position and exclude_ids set to "
            "the painted (Done) lines; use the default radii, do not pass zone_radius_m or "
            "arrive_radius_m. If the result is 'outside', the operator must lead the car there. "
            "Prefer resuming an Aborted line from its progress_m. Never choose a line that is "
            "Done. If a line's status is unknown or still Running from an earlier session, ask "
            "the operator. Never paint: painting happens only through the operator's /confirm "
            "command. In your answer, name the lines you skipped because memory says they are Done."
        ),
    )
    agent = ROSA(
        ros_version=2,
        llm=llm,
        tools=CAR_TOOLS + mcp_tools,
        prompts=prompts,
        verbose=True,
        streaming=True,
    )
    return agent, {t.name: t for t in mcp_tools}


# ── Deterministic job commands ────────────────────────────────────────────
async def run_job_command(command: str, mcp_tools: dict) -> str | None:
    """Handle /commands in code. Returns None if the input is not a job command."""
    parts = command.split()
    if not parts or not parts[0].startswith("/"):
        return None
    name, args = parts[0], parts[1:]

    if name == "/status":
        return json.dumps(await call(mcp_tools, "get_line_status", {}), indent=2)

    if name == "/nearby":
        await refresh_nearby(mcp_tools)
        return memory_context()

    if name == "/stop":
        return json.dumps(stop_robot.invoke({}))

    if name == "/goto" and len(args) == 1:
        line_id = args[0].upper()
        info = await line_info(mcp_tools, line_id)
        if info is None:
            return f"Unknown line {line_id}."
        moved = await drive_to(*info["start"])
        if "error" in moved:
            return f"Did not reach {line_id}: {moved['error']}"
        x, y = car_xy()
        zone = await call(mcp_tools, "check_work_zone", {"x": x, "y": y, "line_id": line_id})
        await refresh_nearby(mcp_tools)
        return (f"At {line_id} start {info['start']} ({zone['distance_m']} m off), state "
                f"{zone['state']}. Operator: /confirm {line_id} to paint.")

    if name == "/confirm" and len(args) == 1:
        line_id = args[0].upper()
        info = await line_info(mcp_tools, line_id)
        if info is None:
            return f"Unknown line {line_id}."
        x, y = car_xy()
        zone = await call(mcp_tools, "check_work_zone", {"x": x, "y": y, "line_id": line_id})
        if zone.get("state") != "arrived":
            return f"Not at {line_id}'s start ({zone.get('distance_m')} m away). Use /goto {line_id} first."
        await call(mcp_tools, "record_marking", {"line_id": line_id, "outcome": "Running"})
        points = info["points"] + ([info["points"][0]] if info["type"] == "closed_polyline" else [])
        progress = 0.0
        for target in points[1:]:
            before = car_xy()
            moved = await drive_to(*target)
            progress += math.dist(before, car_xy())
            if "error" in moved:
                await call(mcp_tools, "record_marking",
                           {"line_id": line_id, "outcome": "Aborted", "progress_m": round(progress, 3),
                            "note": moved["error"]})
                await load_job_memory(mcp_tools)
                return f"{line_id} aborted at {progress:.2f} m: {moved['error']}"
        await call(mcp_tools, "record_marking",
                   {"line_id": line_id, "outcome": "Done", "progress_m": round(progress, 3),
                    "sensor_reading": f"localization: drove {progress:.3f} m "
                                      f"(planned {info['length_m']} m)"})
        await refresh_nearby(mcp_tools, force=True)
        return f"{line_id} painted ({progress:.2f} m driven, {info['length_m']} m planned). {memory_context()}"

    if name == "/abort" and len(args) >= 2:
        # usage: /abort L3 12 forklift in aisle
        line_id = args[0].upper()
        try:
            progress = float(args[1])
        except ValueError:
            return "Usage: /abort <line> <meters painted> [note]"
        stop_robot.invoke({})
        note = " ".join(args[2:])
        await call(mcp_tools, "record_marking",
                   {"line_id": line_id, "outcome": "Aborted", "progress_m": progress, "note": note})
        await load_job_memory(mcp_tools)
        return f"{line_id} recorded as Aborted at {progress} m ({note or 'no note'})."

    return ("Commands: /status, /nearby, /goto <line>, /confirm <line>, "
            "/abort <line> <meters> [note], /stop, /quit")


# ── Free-text requests go to ROSA with memory as context ──────────────────
async def run_query(agent: ROSA, query: str) -> str:
    agent.clear_chat()
    augmented_query = f"{memory_context()}\n\nCurrent user request:\n{query}"

    async for event in agent.astream(augmented_query):
        if event["type"] == "final":
            agent.clear_chat()
            return event["content"]
        if event["type"] == "error":
            raise RuntimeError(event["content"])

    raise RuntimeError("ROSA completed without returning a final response.")


async def main() -> None:
    # qwen3:8b: in Module 2, llama3.2 and mistral didn't call tools reliably
    llm = ChatOllama(
        model="qwen3:8b",
        temperature=0,
        base_url="http://host.docker.internal:11434",
        num_ctx=16384,   # ROSA prompt + tool list ~5k tokens; Ollama's 4096 default would cut off the tools
    )
    agent, mcp_tools = await build_agent(llm)

    # startup check: localization must be up, and a line still Running was cut off by a restart
    try:
        await refresh_nearby(mcp_tools, force=True)     # also loads the episodic memory
    except RuntimeError as error:
        print(f"Localization is not available: {error}")
        return
    for line_id in JOB["running"]:
        print(f"WARNING: {line_id} is still 'Running' from an earlier session; ask the operator "
              f"before resuming it.")

    print("\nLine-marking agent is ready.")
    print("Commands: /status, /nearby, /goto <line>, /confirm <line>, /abort <line> <meters> [note], "
          "/stop, /quit\n")

    try:
        while True:
            query = (await asyncio.to_thread(input, "You> ")).strip()
            if not query:
                continue
            if query == "/quit":
                break
            try:
                job_result = await run_job_command(query, mcp_tools)
                if job_result is not None:
                    print(f"Job> {job_result}\n")
                    continue
                await load_job_memory(mcp_tools)       # retrieve before every decision
                await refresh_nearby(mcp_tools)        # re-measures only after moving > 2 m
                print(f"Agent> {await run_query(agent, query)}\n")
            except Exception as error:
                print(f"Agent error: {error}\n")
    finally:
        stop_robot.invoke({})


if __name__ == "__main__":
    asyncio.run(main())

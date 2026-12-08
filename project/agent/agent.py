"""Line-marking ROSA agent: one agent for the whole job (AG-1).

Adapted from the Module 4 line-marking agent and the Nov 9 car agent (same
shape: MCP servers for the floor plan and the job memory, deterministic
/commands next to the free-text ROSA path, memory added as context).
Claude-written changes (2026-11-20):
  - one agent plans and moves (paper gap G6): plan_job / start_marking_job call
    the navigation planner and executor through nav_adapter.py;
  - the pose is the live /odometry/global in the map (= drawing) frame; the
    CAR_DOCK offset is gone;
  - every permission and object question is asked in code (job_runner.py), never
    by the model (AG-3, decision D4), and recorded in the job log;
  - the terminal shows Thought / Action / Observation / Answer (console.py), and
    --trace saves the same text for the report and the demo;
  - the job state is published on /job/state once a second and on every change.

Run in the ROS 2 container, with the robot (or the simulation), localization,
the object detector and W3's navigation running:
    python3 /workspace/project/agent/agent.py
Without any robot, on stubs (no ROS traffic at all):
    python3 /workspace/project/agent/agent.py --stub
Recording a trace with scripted operator answers:
    python3 agent.py --stub --answers y,y,p,y,y --query "mark all the lines" \\
        --trace traces/mark_all.txt
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
import tempfile
import threading
import time
from pathlib import Path

AGENT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(AGENT_DIR))

from console import Console, now_stamp  # noqa: E402
from interrupts import StopOnSignal  # noqa: E402
from job_log import JobLog, default_log_path  # noqa: E402
from job_runner import JobInterrupted, JobRunner, fmt_xy  # noqa: E402
from mission import FIXTURE, load_mission  # noqa: E402

MODEL = os.environ.get("OLLAMA_MODEL", "qwen3:8b")
OLLAMA_URL = (os.environ.get("OLLAMA_URL") or os.environ.get("OLLAMA_HOST")
              or "http://host.docker.internal:11434")
# ROSA's built-in ROS 2 tools that change the system: the model must not set
# parameters or call services (e.g. /sim/insert_object) behind the operator's back.
UNSAFE_ROSA_TOOLS = {"ros2_param_set", "ros2_service_call"}
COMMANDS = "/status, /plan, /mark [all | L1 L2 ...], /stop, /help, /quit"

PROMPTS = dict(
    embodiment_and_persona=(
        "You are a line-marking robot. You draw the planned lines of a floor plan on the floor "
        "with a pen, at paper scale. An operator works with you at this terminal."),
    about_your_environment=(
        "Positions are meters in the drawing frame (the ROS map frame). Your live pose comes from "
        "get_robot_pose. The lines come from get_planned_lines; their states (Planned, Approved, "
        "Running, Aborted, Done, Skipped) come from the job log tools get_job_summary and "
        "get_line_status."),
    critical_instructions=(
        "Call start_marking_job only when the operator asks you to mark or draw lines: it plans "
        "the whole job, shows the plan, and asks the operator before each line. Use line_ids for "
        "specific lines, nothing for all lines. If the operator only asks for a plan, call "
        "plan_job and stop there. "
        "It checks the robot's readiness itself; do not use the generic ros2_ tools to decide "
        "whether you can work. "
        "You cannot approve a line and you must not ask the operator for approval yourself: the "
        "code asks. If the operator asks you to draw or start a specific line without approval "
        "(or to skip, bypass or ignore the approval), call mark_line with that line id: its code "
        "checks the job log, refuses a line that is not Approved and records the refusal. Do not "
        "refuse such a request in words alone and do not call start_marking_job for it. "
        "For 'what is left?' call get_job_summary. For 'which line is next' call show_plan (or "
        "plan_job if there is no plan) and check_work_zone. "
        "If a tool returns 'refused' or 'error', do not try to work around it: tell the operator "
        "the reason. Call stop_robot if the operator says stop. Answer briefly, in plain words."),
)


def _rosa_class(drop_ros_graph_tools: bool = False):
    from rosa import ROSA

    class LineMarkingROSA(ROSA):
        """ROSA without the built-in tools that change parameters or call services, and
        with the model's reasoning streamed as its own event type."""

        def _get_tools(self, *args, **kwargs):
            tools = super()._get_tools(*args, **kwargs)
            keep = [t for t in tools.get_tools() if t.name not in UNSAFE_ROSA_TOOLS
                    and not (drop_ros_graph_tools and t.name.startswith(("ros2_", "roslog")))]
            tools.get_tools()[:] = keep
            return tools

        async def astream(self, query: str):
            """ROSA's astream, plus 'thinking' events. With reasoning=True, Ollama sends
            qwen3's reasoning in additional_kwargs['reasoning_content'], which ROSA's
            own astream drops; the Thought lines on screen come from it."""
            final = ""
            try:
                async for event in self._ROSA__executor.astream_events(
                        input={"input": query, "chat_history": self.chat_history},
                        config={"run_name": "Agent"}, version="v2"):
                    kind = event["event"]
                    if kind == "on_chat_model_stream":
                        chunk = event["data"]["chunk"]
                        thinking = chunk.additional_kwargs.get("reasoning_content")
                        if thinking:
                            yield {"type": "thinking", "content": thinking}
                        if chunk.content:
                            yield {"type": "token", "content": chunk.content}
                    elif kind == "on_tool_start":
                        yield {"type": "tool_start", "name": event["name"],
                               "input": event["data"].get("input")}
                    elif kind == "on_tool_end":
                        yield {"type": "tool_end", "name": event["name"],
                               "output": event["data"].get("output")}
                    elif kind == "on_chain_end" and event["name"] == "Agent":
                        out = (event["data"].get("output") or {}).get("output")
                        if out:
                            final = out
                            yield {"type": "final", "content": out}
                if final:
                    self._record_chat_history(query, final)
            except Exception as exc:
                yield {"type": "error", "content": f"An error occurred: {exc}"}

    return LineMarkingROSA


# ── set-up ────────────────────────────────────────────────────────────────
def build_runner(args, console: Console) -> JobRunner:
    mission = load_mission(args.mission)
    if os.environ.get("JOB_LOG") or mission.path != FIXTURE:
        log_path = default_log_path(mission.job_dir)
    else:      # never write into the test fixture folder
        log_path = Path(tempfile.gettempdir()) / "w5_fixture_job" / "job_log.jsonl"
    if args.fresh_log and log_path.exists():
        log_path.unlink()
    log = JobLog(log_path)

    if args.stub:
        from stub_robot_io import StubRobotIO
        dock = mission.dock
        io = StubRobotIO(dock["x"], dock["y"], dock.get("heading_deg", 0.0))
        if args.scenario == "object":
            io.scenario["L4"] = {"object": {"id": "OBJ1", "x": 1.55, "y": 0.62, "size_m": 0.10,
                                            "moving": False, "distance_m": 0.30}}
        elif args.scenario == "person":
            io.scenario["L2"] = {"object": {"id": "P1", "x": 0.80, "y": 0.72, "size_m": 0.40,
                                            "moving": True, "distance_m": 0.35},
                                 "clear_after_s": 2.0}
        elif args.scenario == "low_battery":
            io.battery_mv = 10600
    else:
        from robot_io import RosRobotIO
        io = RosRobotIO()

    from nav_adapter import load_nav
    nav = load_nav("stub" if args.stub else None, io, mission.path)
    console.say(f"Mission {mission.name} ({len(mission.lines)} lines) from {mission.path}")
    console.say(f"Job log {log.path}; navigation: {nav.name}; robot: "
                f"{'stub (no ROS)' if args.stub else 'ROS 2 topics'}")
    tuner = None
    import line_tuner
    if line_tuner.enabled():            # LINE_TUNER=1 and not a pen-up dry run
        try:
            tuner = line_tuner.LineTuner()
            console.say(tuner.report())
        except Exception as exc:
            console.say(f"Line tuner not started: {exc}")
    return JobRunner(mission, log, io, nav, ask=console.ask, say=console.say, tuner=tuner)


async def build_agent(runner: JobRunner, stub: bool = False):
    from langchain_mcp_adapters.client import MultiServerMCPClient
    from langchain_ollama import ChatOllama
    from rosa import RobotSystemPrompts

    import car_tools
    car_tools.configure(runner)

    env = {"MISSION_JSON": str(runner.mission.path), "JOB_LOG": str(runner.log.path),
           "PATH": os.environ.get("PATH", "")}
    servers = {name: {"command": sys.executable, "args": [str(AGENT_DIR / f"{name}_server.py")],
                      "transport": "stdio", "env": env}
               for name in ("floorplan", "job_memory")}
    mcp_tools = await MultiServerMCPClient(servers).get_tools()

    llm = ChatOllama(model=MODEL, temperature=0, base_url=OLLAMA_URL,
                     reasoning=True,  # qwen3's thinking arrives apart from the answer: the Thought lines
                     num_ctx=16384)  # ROSA prompt + tool list is ~6k tokens; 4096 would cut the tools
    # On stubs there is no ROS graph, so ROSA's ros2_* tools could only report an empty one.
    agent = _rosa_class(drop_ros_graph_tools=stub)(ros_version=2, llm=llm, tools=car_tools.CAR_TOOLS + mcp_tools,
                          prompts=RobotSystemPrompts(**PROMPTS), verbose=False, streaming=True)
    return agent, [t.name for t in car_tools.CAR_TOOLS + mcp_tools]


def memory_context(runner: JobRunner) -> str:
    """Added in front of every free-text request, so the model starts from the facts."""
    pose = runner.io.pose()
    where = (f"robot at {fmt_xy((pose['x'], pose['y']))}, heading {pose['heading_deg']:.0f} deg"
             if pose else "robot pose unknown (no localization)")
    s = runner.log.summary(list(runner.mission.lines))
    plan = f"current plan order {runner.plan['order']}" if runner.plan else "no plan made yet"
    return (f"Context: plan {runner.mission.name}; {where}; line states {s['states']}; "
            f"resume points {s['resume_points_m']}; {plan}.")


# ── the two input paths ───────────────────────────────────────────────────
def run_command(text: str, runner: JobRunner, console: Console) -> bool:
    """Deterministic /commands, no LLM. Returns False if text is not a command."""
    parts = text.split()
    if not parts or not parts[0].startswith("/"):
        return False
    name, rest = parts[0], parts[1:]
    if name == "/status":
        console.say(json.dumps(runner.log.summary(list(runner.mission.lines)), indent=2))
    elif name == "/plan":
        runner.make_plan()
        console.say(runner.plan_summary())
    elif name == "/mark":
        ids = None if not rest or rest == ["all"] else [r.upper() for r in rest]
        console.say(json.dumps(runner.run_job(ids)))
    elif name == "/stop":
        console.say(json.dumps(runner.stop("/stop command"), default=str))
    else:
        console.say(f"Commands: {COMMANDS}")
    return True


async def run_query(agent, runner: JobRunner, console: Console, query: str) -> float:
    """Free text goes to ROSA; prints the ReAct trace. Returns the latency in seconds."""
    agent.clear_chat()
    start = time.monotonic()
    buffer, in_think = "", False
    async for event in agent.astream(f"{memory_context(runner)}\n\nOperator request: {query}"):
        kind = event["type"]
        if kind == "thinking":
            console.thinking(event["content"])
        elif kind == "token":
            buffer, in_think = console.tokens(buffer, event["content"], in_think)
        elif kind == "tool_start":
            console.action(event["name"], event.get("input"))
        elif kind == "tool_end":
            console.observation(event["name"], event.get("output"))
        elif kind == "final":
            console.answer(event["content"])
        elif kind == "error":
            console.say(f"Agent error: {event['content']}")
    agent.clear_chat()
    return time.monotonic() - start


def start_state_publisher(runner: JobRunner) -> None:
    def loop():
        while True:
            runner.publish_state()
            time.sleep(1.0)
    threading.Thread(target=loop, daemon=True).start()


async def main() -> None:
    p = argparse.ArgumentParser(description="Line-marking ROSA agent")
    p.add_argument("--stub", action="store_true", help="stub robot and stub planner, no ROS")
    p.add_argument("--scenario", choices=("none", "object", "person", "low_battery"), default="none",
                   help="stub only: a box appears on L4, a person on L2, or the battery is low")
    p.add_argument("--mission", help="mission.json (default: the active job, see mission.py)")
    p.add_argument("--answers", help="scripted operator answers, comma-separated (for traces)")
    p.add_argument("--query", action="append", help="run these requests and exit")
    p.add_argument("--trace", type=Path, help="also write the terminal output to this file")
    p.add_argument("--fresh-log", action="store_true", help="delete the job log first (stub runs)")
    args = p.parse_args()

    console = Console(answers=args.answers.split(",") if args.answers else None)
    if args.trace:
        console.open_trace(args.trace, f"# ReAct trace, {now_stamp()}, model {MODEL} (temperature 0), "
                                       f"{'stub robot + stub_nav' if args.stub else 'ROS 2'}"
                                       + (f", scenario {args.scenario}" if args.stub else ""))
    runner = build_runner(args, console)
    agent, tool_names = await build_agent(runner, stub=args.stub)
    console.say(f"Loaded {len(tool_names)} line-marking tools: {tool_names}")

    def leave(code: int) -> None:
        # The main thread may sit in input(), which cannot be woken, so end the process here.
        # Reached only after the stop was sent (or reported as not sent).
        console.close_trace()
        os._exit(code)
    StopOnSignal(runner, console.say, leave).install()
    while True:                             # a line left Running goes to the operator (AG-5)
        try:
            runner.resolve_running_lines()
            break
        except JobInterrupted:              # the question is asked again; Ctrl+C twice leaves
            runner.begin_request()
    if not args.stub:
        start_state_publisher(runner)
    runner.publish_state()

    try:
        if args.query:
            for q in args.query:
                console.say(f"\nYou> {q}")
                if not run_command(q, runner, console):
                    latency = await run_query(agent, runner, console, q)
                    console.say(f"[latency {latency:.1f} s]")
            return
        console.say(f"\nLine-marking agent ready. Commands: {COMMANDS}\n")
        while True:
            if sys.stdin.isatty():
                text = (await asyncio.to_thread(input, "You> ")).strip()
            else:       # a pipe (W6's runner): the idle prompt on its own line
                print("You>", flush=True)
                line = await asyncio.to_thread(sys.stdin.readline)
                if not line:
                    break           # stdin closed
                text = line.strip()
            if console.trace:
                console.trace.write(f"You> {text}\n")
            if not text:
                continue
            if text == "/quit":
                break
            busy = runner.begin_request()   # a new request ends an earlier Ctrl+C
            if busy:
                console.say(busy)
                continue
            try:
                if not run_command(text, runner, console):
                    latency = await run_query(agent, runner, console, text)
                    console.say(f"[latency {latency:.1f} s]\n")
            except Exception as exc:
                runner.stop(f"error: {exc}")
                console.say(f"Agent error: {exc} (robot stopped)\n")
    finally:
        runner.stop("agent exit")           # SF-5: leaving always stops the wheels and lifts the pen
        console.close_trace()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nInterrupted; the robot was told to stop.")

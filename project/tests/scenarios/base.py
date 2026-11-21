"""Scenario framework: run a scenario N times, apply the pass rule, write the record.

Claude-written, 2026-11-20.

Section 7.1 pass rule: S2 meets AC-1..AC-3 on at least 9 of 10 runs; every
other scenario passes on 3 of 3 runs. A run passes when every one of its
checks is true. The record (JSON) lists every run folder, every check and
its evidence, so a failed gate can be traced to the run that failed it.
"""
from __future__ import annotations

import json
import math
import os
import traceback
from dataclasses import dataclass, field
from datetime import datetime, timezone

import numpy as np

from scoring import runfolder as rf

PASS_RULES = {"S2": (9, 10)}
DEFAULT_RULE = (3, 3)


@dataclass
class RunOutcome:
    run_dir: str
    checks: dict = field(default_factory=dict)     # check name -> bool
    evidence: dict = field(default_factory=dict)   # check name -> numbers behind it
    error: str = ""

    @property
    def passed(self) -> bool:
        return not self.error and bool(self.checks) and all(self.checks.values())


class Trigger:
    """Do `action(system)` the first time a job-log record satisfies `when(record)`.

    Used to inject an event during a line (a person, a lidar dropout, a kill)."""

    def __init__(self, when, action, once: bool = True):
        self.when, self.action, self.once, self.fired = when, action, once, False
        self.fire_at = None     # live adapter: set when a delayed condition has matched


DRAW_SPEED_M_S = 0.05   # NV-4 default; used when the log has no progress records


def progress_at_least(line_id: str, metres: float):
    """Trigger condition: the line has been drawn to at least `metres`.

    Matches a line_progress record when the log has them (the fake). W5's log has no
    progress records during a line, so the condition also carries running_delay_s:
    the live adapter fires that long after the line's Running record."""
    def when(r):
        return (r.get("event") == "line_progress" and r.get("line_id") == line_id
                and float(r.get("progress_m", 0)) >= metres)
    when.line_id = line_id
    when.metres = metres          # live adapter: measured on the true pen trace (W7)
    when.running_delay_s = metres / DRAW_SPEED_M_S
    return when


class Scenario:
    """Subclass: set id, title, requirements, mission; implement run_once()."""
    id = "S0"
    title = ""
    requirements: tuple = ()
    mission_name = "paper_test"     # which plan the scenario uses (adapter resolves it)

    def pass_rule(self) -> tuple[int, int]:
        return PASS_RULES.get(self.id, DEFAULT_RULE)

    def run_once(self, system, run_dir: str, index: int) -> RunOutcome:
        raise NotImplementedError


def clean_json(o):
    """NaN -> None and numpy -> Python, so records are strict JSON."""
    if isinstance(o, dict):
        return {str(k): clean_json(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean_json(v) for v in o]
    if isinstance(o, np.generic):
        o = o.item()
    if isinstance(o, float) and (math.isnan(o) or math.isinf(o)):
        return None
    return o


def run_scenario(scenario: Scenario, system, runs: int | None = None,
                 root: str | None = None) -> dict:
    """Run a scenario the number of times its pass rule needs and write the record."""
    need, total = scenario.pass_rule()
    runs = runs or total
    outcomes = []
    for i in range(runs):
        mission = system.mission_path(scenario.mission_name)
        run_dir = rf.create_run("sim", f"{scenario.id}_{i + 1:02d}", mission, root=root,
                                extra={"scenario": scenario.id, "adapter": system.name,
                                       "requirements": list(scenario.requirements)})
        try:
            out = scenario.run_once(system, run_dir, i)
        except Exception as exc:        # a crash is a failed run, recorded with its trace
            out = RunOutcome(run_dir, error=f"{exc!r}\n{traceback.format_exc()}")
        finally:
            system.shutdown()
        rf.update_run_json(run_dir, status="completed" if not out.error else "invalid",
                           ended=datetime.now(timezone.utc).isoformat(),
                           passed=out.passed, checks=out.checks)
        outcomes.append(out)
    n_pass = sum(o.passed for o in outcomes)
    # With fewer runs than the rule needs, the gate cannot pass.
    gate = runs >= total and n_pass >= need
    record = {
        "scenario": scenario.id, "title": scenario.title,
        "requirements": list(scenario.requirements),
        "pass_rule": f"{need} of {total} runs pass",
        "runs": len(outcomes), "runs_passed": n_pass, "passed": bool(gate),
        "adapter": system.name, "git_commit": rf.git_commit(),
        "written": datetime.now(timezone.utc).isoformat(),
        "details": [{"run_dir": os.path.relpath(o.run_dir, root or rf.RUN_ROOT), "passed": o.passed,
                     "checks": o.checks, "evidence": o.evidence, "error": o.error} for o in outcomes],
    }
    out_dir = os.path.join(root or rf.RUN_ROOT, "acceptance")
    os.makedirs(out_dir, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    path = os.path.join(out_dir, f"{stamp}_{scenario.id}_{system.name}.json")
    with open(path, "w") as fh:
        json.dump(clean_json(record), fh, indent=2)
    record["record_path"] = path
    return record


def make_system(fake: bool, faults: dict | None = None, seed: int = 0):
    if fake:
        from scenarios.fake import FakeSystem
        return FakeSystem(faults=faults, seed=seed)
    from scenarios.adapters import LiveSystem
    return LiveSystem()


def main(scenario_cls) -> None:
    """Command line shared by every scenario script."""
    import argparse
    ap = argparse.ArgumentParser(description=f"{scenario_cls.id}: {scenario_cls.title}")
    ap.add_argument("--fake", action="store_true", help="dry run against the fake system")
    ap.add_argument("--fault", action="append", default=[],
                    help="fake only: name or name=value, e.g. --fault bow_mm=5")
    ap.add_argument("--runs", type=int, default=None, help="default: the pass rule's run count")
    ap.add_argument("--root", default=None, help="run-folder root (default RUN_ROOT)")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    faults = {}
    for f in args.fault:
        k, _, v = f.partition("=")
        faults[k] = float(v) if v else True
    rec = run_scenario(scenario_cls(), make_system(args.fake, faults, args.seed), args.runs, args.root)
    print(f"{rec['scenario']} {'PASS' if rec['passed'] else 'FAIL'}: {rec['runs_passed']}/{rec['runs']} runs "
          f"({rec['pass_rule']}); record {rec['record_path']}")
    for d in rec["details"]:
        bad = [k for k, v in d["checks"].items() if not v]
        print(f"  {d['run_dir']}: {'pass' if d['passed'] else 'FAIL ' + ', '.join(bad) + (' ' + d['error'][:200] if d['error'] else '')}")
    raise SystemExit(0 if rec["passed"] else 1)

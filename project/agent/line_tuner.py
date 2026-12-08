"""Learn the drawing settings from the lines the car draws.

Claude-written (2026-11-30). No ROS in this file.

One trial (an "episode") is one line of a job. Before the line the tuner picks the settings;
after pen-up the downward camera's summary of that line, and the pen stage's lost steps, are
turned into one reward and the tuner's averages are updated. Nothing is drawn only for the
tuner: the trials are the production lines themselves.

Settings it picks (three values each, all inside the range that is known to draw):
    v_draw            drawing speed, m/s
    lookahead_m       steering look-ahead of the line follower, m (smaller = steers harder)
    pen_depth_steps   pen-down depth, motor steps below the top stop (0.15 mm per step)

Reward of a line (higher is better; about 0.9 for a good line, 0 for a blank one):
    ink_fill * (1 - 0.2 * waviness - 1.0 * width unevenness) - 0.1 * lost pen steps
  The waviness and width terms take away a share of the ink that is there: on a nearly blank
  line they are measured on a few frames only and must not outweigh the missing ink (first
  run on the car, 2026-11-30: a line with 8 % ink scored below a blank one).
    ink_fill           share of the stroke that has ink, 0..1 (perception: line_monitor summary)
    waviness           rms of how far the ink, seen behind the pen, strays from the car's own
                       straight-ahead line, mm
    width unevenness   standard deviation of the stroke width over its mean
    lost pen steps     how far the pen stage's count was off when it came back to its top
                       stop, beyond the 2 steps the firmware allows

How it picks: a multi-armed bandit per setting (the settings are treated as independent).
  1. The first nine scored lines follow a 3 x 3 x 3 orthogonal array (L9): every value of
     every setting is tried three times and every pair of values once. It starts with the
     middle values, which are the settings the car had before.
  2. After that each setting takes the value with the highest
         mean reward + explore * sqrt(ln(lines scored) / times this value was tried)
     (UCB): the best average so far, with a bonus for values tried less often, so a value
     that lost by a little is tried again now and then.

The state is a JSON file (LINE_TUNER_FILE, default project/agent/state/line_tuner.json), so the
next job goes on where the last one stopped. Every trial is appended to a .jsonl file next to
it. The agent uses the tuner when LINE_TUNER=1 (and never in a pen-up dry run).

    python3 line_tuner.py --show            what it has learned
    python3 line_tuner.py --set-depth 62    after a new pen calibration: depth values 61 62 63,
                                            the old depth averages are dropped
    python3 line_tuner.py --reset           forget everything
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time
from pathlib import Path
from typing import Callable

KNOB_ORDER = ("v_draw", "lookahead_m", "pen_depth_steps")
DEFAULT_KNOBS = {"v_draw": [0.04, 0.05, 0.06],
                 "lookahead_m": [0.06, 0.08, 0.10],
                 "pen_depth_steps": [61, 62, 63]}      # camera sweep 2026-11-30: touch 59, solid 60-64
NAMES = {"v_draw": "drawing speed", "lookahead_m": "steering look-ahead",
         "pen_depth_steps": "pen depth"}
UNITS = {"v_draw": "m/s", "lookahead_m": "m", "pen_depth_steps": "steps"}

# Orthogonal array L9 for three settings with three values each, as value indexes. Third
# column = (first + second + 2) mod 3. Run 1 is the middle value of everything.
L9 = [(1, 1, 1), (0, 0, 2), (2, 2, 0), (0, 1, 0), (2, 1, 2), (1, 0, 0), (1, 2, 2), (0, 2, 1),
      (2, 0, 1)]

# Reward weights and limits
W_WAVE = 0.2            # per mm of waviness (rms)
W_WIDTH = 1.0           # per unit of width std / width mean
W_LOST = 0.1            # per lost pen step beyond the tolerance
WAVE_CAP_MM = 2.0
WIDTH_CAP = 0.3
LOST_TOLERANCE = 2      # firmware PEN_EDGE_TOLERANCE_STEPS
LOST_CAP = 5
MIN_WATCHED_M = 0.05    # the camera must have followed at least this much of the stroke
DEFAULT_EXPLORE = 0.04  # about the scatter of the reward between two equal lines


def default_path() -> Path:
    env = os.environ.get("LINE_TUNER_FILE")
    return Path(env) if env else Path(__file__).resolve().parent / "state" / "line_tuner.json"


def enabled() -> bool:
    """LINE_TUNER=1 switches the tuner on; a pen-up dry run has no ink to score."""
    on = os.environ.get("LINE_TUNER", "") in ("1", "true", "yes")
    dry = os.environ.get("PEN_DRY_RUN", "") in ("1", "true", "yes")
    return on and not dry


def line_reward(summary: dict | None, lost_steps: int | None = None) -> tuple[float | None, dict]:
    """(reward, parts) for one line from the line check's per-line summary. The reward is None
    when the line cannot be scored; parts then says why under "not_scored"."""
    if not summary:
        return None, {"not_scored": "no camera summary for this line"}
    fill = summary.get("ink_fill")
    if fill is None:
        return None, {"not_scored": "the camera did not follow the stroke long enough "
                                    "(it sees the ink 0.15 m after pen-down)"}
    watched = summary.get("watched_m")
    if watched is not None and float(watched) < MIN_WATCHED_M:
        return None, {"not_scored": f"the camera followed only {float(watched):.3f} m of the stroke"}
    fill = float(fill)
    waviness = min(float(summary.get("waviness_rms_mm") or 0.0), WAVE_CAP_MM)
    mean, std = summary.get("width_mm_mean"), summary.get("width_mm_std")
    uneven = min(float(std) / float(mean), WIDTH_CAP) if mean and std is not None else 0.0
    lost = 0 if lost_steps is None else min(max(0, abs(int(lost_steps)) - LOST_TOLERANCE), LOST_CAP)
    reward = fill * (1.0 - W_WAVE * waviness - W_WIDTH * uneven) - W_LOST * lost
    parts = {"ink_fill": round(fill, 3), "waviness_rms_mm": round(waviness, 3),
             "width_unevenness": round(uneven, 3),
             "lost_steps": None if lost_steps is None else int(lost_steps),
             "penalty_waviness": round(fill * W_WAVE * waviness, 3),
             "penalty_width": round(fill * W_WIDTH * uneven, 3),
             "penalty_lost_steps": round(W_LOST * lost, 3)}
    return round(reward, 4), parts


def new_state(knobs: dict | None = None, explore: float = DEFAULT_EXPLORE) -> dict:
    knobs = knobs or DEFAULT_KNOBS
    ordered = {k: list(knobs[k]) for k in KNOB_ORDER if k in knobs}
    ordered.update({k: list(v) for k, v in knobs.items() if k not in ordered})
    for name, values in ordered.items():
        if not values:
            raise ValueError(f"setting {name} has no values")
    return {"version": 1, "knobs": ordered,
            "stats": {k: [{"n": 0, "mean": 0.0} for _ in v] for k, v in ordered.items()},
            "design_pos": 0, "trials": 0, "scored": 0, "explore": float(explore), "updated": ""}


class LineTuner:
    def __init__(self, path: str | Path | None = None, knobs: dict | None = None,
                 explore: float | None = None, clock: Callable[[], float] = time.time) -> None:
        """knobs: used only when there is no state file yet. explore: overrides the stored value."""
        self.path = Path(path) if path else default_path()
        self.clock = clock
        self.state = self._load() or new_state(knobs, DEFAULT_EXPLORE if explore is None else explore)
        if explore is not None:
            self.state["explore"] = float(explore)

    # ----- files -------------------------------------------------------------------
    @property
    def episodes_path(self) -> Path:
        return self.path.with_name(self.path.stem + "_episodes.jsonl")

    def _load(self) -> dict | None:
        if not self.path.exists():
            return None
        state = json.loads(self.path.read_text(encoding="utf-8"))
        for name, values in state["knobs"].items():       # a hand-edited file: keep it consistent
            stats = state["stats"].setdefault(name, [])
            if len(stats) != len(values):
                state["stats"][name] = [{"n": 0, "mean": 0.0} for _ in values]
        return state

    def save(self) -> None:
        self.state["updated"] = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(self.clock()))
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.state, indent=2) + "\n", encoding="utf-8")
        tmp.replace(self.path)

    # ----- choosing ----------------------------------------------------------------
    def _design(self) -> list | None:
        knobs = self.state["knobs"]
        return L9 if len(knobs) == 3 and all(len(v) == 3 for v in knobs.values()) else None

    def in_tryout(self) -> bool:
        design = self._design()
        return design is not None and self.state["design_pos"] < len(design)

    def _centre_first(self, name: str) -> list[int]:
        n = len(self.state["knobs"][name])
        return sorted(range(n), key=lambda i: abs(i - (n - 1) / 2))

    def best_levels(self) -> dict:
        """Per setting the value with the best mean so far; the middle value while nothing is tried."""
        out = {}
        for name in self.state["knobs"]:
            stats = self.state["stats"][name]
            tried = [i for i in self._centre_first(name) if stats[i]["n"] > 0]
            out[name] = max(tried, key=lambda i: stats[i]["mean"]) if tried else self._centre_first(name)[0]
        return out

    def _ucb_level(self, name: str) -> int:
        stats = self.state["stats"][name]
        order = self._centre_first(name)
        untried = [i for i in order if stats[i]["n"] == 0]
        if untried:
            return untried[0]
        total = max(2, self.state["scored"])
        return max(order, key=lambda i: stats[i]["mean"]
                   + self.state["explore"] * math.sqrt(math.log(total) / stats[i]["n"]))

    def choose(self) -> dict:
        """Settings for the next line: {"settings", "levels", "phase", "trial"}."""
        s = self.state
        names = list(s["knobs"])
        if self.in_tryout():
            design = self._design()
            levels = dict(zip(names, design[s["design_pos"]]))
            phase = f"try-out {s['design_pos'] + 1} of {len(design)}"
        else:
            levels = {name: self._ucb_level(name) for name in names}
            phase = "best so far" if levels == self.best_levels() else "re-trying a value"
        return {"settings": {name: s["knobs"][name][i] for name, i in levels.items()},
                "levels": levels, "phase": phase, "trial": s["trials"] + 1}

    # ----- learning ----------------------------------------------------------------
    def update(self, choice: dict, reward: float | None, parts: dict | None = None,
               info: dict | None = None) -> dict:
        """Record one trial. reward None = the line could not be scored: it is logged, the
        averages and the try-out position stay as they are."""
        s = self.state
        s["trials"] += 1
        if reward is not None:
            for name, i in choice["levels"].items():
                st = s["stats"][name][i]
                st["n"] += 1
                st["mean"] += (float(reward) - st["mean"]) / st["n"]
            s["scored"] += 1
            if self.in_tryout() and tuple(choice["levels"][name] for name in s["knobs"]) \
                    == tuple(self._design()[s["design_pos"]]):
                s["design_pos"] += 1
        episode = {"time": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(self.clock())),
                   "trial": s["trials"], "phase": choice.get("phase"),
                   "settings": choice["settings"], "levels": choice["levels"],
                   "reward": reward, "parts": parts or {}}
        episode.update(info or {})
        self.save()
        with open(self.episodes_path, "a", encoding="utf-8") as f:
            f.write(json.dumps(episode) + "\n")
        return episode

    def set_depth(self, centre: int) -> None:
        """New pen calibration: depth values centre-1, centre, centre+1; their averages start over."""
        self.state["knobs"]["pen_depth_steps"] = [int(centre) - 1, int(centre), int(centre) + 1]
        self.state["stats"]["pen_depth_steps"] = [{"n": 0, "mean": 0.0} for _ in range(3)]
        self.save()

    # ----- reporting -----------------------------------------------------------------
    def report_dict(self) -> dict:
        s = self.state
        best = self.best_levels()
        settings = {}
        for name, values in s["knobs"].items():
            settings[name] = {"unit": UNITS.get(name, ""), "best": values[best[name]],
                              "values": [{"value": v, "lines": st["n"],
                                          "mean_reward": round(st["mean"], 3) if st["n"] else None}
                                         for v, st in zip(values, s["stats"][name])]}
        design = self._design()
        return {"lines_scored": s["scored"], "trials": s["trials"],
                "tryout": (f"{min(s['design_pos'], len(design))} of {len(design)} done"
                           if design else "none (not three settings with three values)"),
                "settings": settings, "next_line": self.choose(), "file": str(self.path)}

    def report(self) -> str:
        d = self.report_dict()
        lines = [f"Line tuner: {d['lines_scored']} lines scored ({d['trials']} trials), "
                 f"try-out {d['tryout']} | {d['file']}"]
        for name, info in d["settings"].items():
            cells = []
            for v in info["values"]:
                mean = "not tried" if v["mean_reward"] is None else f"{v['mean_reward']:.3f} (n={v['lines']})"
                mark = "  <- best" if v["value"] == info["best"] and v["lines"] else ""
                cells.append(f"{v['value']}: {mean}{mark}")
            lines.append(f"  {NAMES.get(name, name)} ({info['unit']}):  " + "   ".join(cells))
        nxt = d["next_line"]
        lines.append("  next line: " + ", ".join(f"{NAMES.get(k, k)} {v}" for k, v in nxt["settings"].items())
                     + f" ({nxt['phase']})")
        return "\n".join(lines)


def describe(settings: dict) -> str:
    """One line for the terminal: "speed 0.05 m/s, look-ahead 0.08 m, pen depth 62 steps"."""
    short = {"v_draw": "speed", "lookahead_m": "look-ahead", "pen_depth_steps": "pen depth"}
    return ", ".join(f"{short.get(k, k)} {v} {UNITS.get(k, '')}".rstrip() for k, v in settings.items())


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--file", help="state file (default: LINE_TUNER_FILE or agent/state/line_tuner.json)")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--set-depth", type=int, metavar="STEPS")
    ap.add_argument("--explore", type=float, help="set the exploration weight")
    ap.add_argument("--reset", action="store_true")
    a = ap.parse_args()
    path = Path(a.file) if a.file else default_path()
    if a.reset:
        for p in (path, path.with_name(path.stem + "_episodes.jsonl")):
            if p.exists():
                p.rename(p.with_name(p.name + time.strftime(".%Y%m%d_%H%M%S.old")))
        print("tuner state set aside; the next job starts a new try-out")
    tuner = LineTuner(path, explore=a.explore)
    if a.set_depth is not None:
        tuner.set_depth(a.set_depth)
    if a.explore is not None or a.reset:
        tuner.save()
    print(tuner.report())


if __name__ == "__main__":
    main()

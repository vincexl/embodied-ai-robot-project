#!/usr/bin/env python3
"""Pen-stage tests on the BENCH firmware (pen_bench.uf2), logged to the session automatically.

Claude-written, 2026-11-21. Runs on the host with plain Python 3 (no packages): it sends the
bench page's own commands over Wi-Fi (GET /api/cmd?c=..., /api/status), so the robot needs
no micro-ROS agent and no motors move except the pen stage. The operator slides the robot
by hand and answers the questions; everything is written to the session log
(session_log.py) and to a CSV beside it.

    python3 pen_bench_test.py press  --host 192.168.1.50 [--values 0,2,4,6,8,10]
    python3 pen_bench_test.py hold   --host 192.168.1.50 [--seconds 60]
    python3 pen_bench_test.py repeat --host 192.168.1.50 [--cycles 20]

press : for each press value: home, `press n`, down, the operator slides the robot ~10 cm and
        rates the stroke (solid / broken / none), up. Recommends the smallest press that
        gives a solid line, plus 1 (PROTOCOL.md section 1). Expect about 7 with the CAD of
        2026-11-21 (tip 0.95 mm above the floor at the bottom switching point).
hold  : pen down, the operator reads the carriage height, coils off (`idle off`) for 60 s,
        reads it again. Pass: moved <= 0.5 mm and the ink dot did not grow.
repeat: `cycle N 500`: down/up N times; logs where both switching edges were found.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
import http.client
import time
import urllib.parse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import session_log  # noqa: E402

HOLD_LIMIT_MM = 0.5


def get_json(host: str, path: str, timeout: float = 5.0) -> dict:
    """Plain HTTP GET. http.client, not urllib.request: urllib builds an SSL context even for
    http:// URLs, and on a PC whose antivirus sets SSLKEYLOGFILE that crashes Python's OpenSSL
    ("no OPENSSL_Applink"), seen on the development PC 2026-11-21."""
    conn = http.client.HTTPConnection(host, timeout=timeout)
    try:
        conn.request("GET", path)
        return json.loads(conn.getresponse().read().decode())
    finally:
        conn.close()


def bench(host: str, command: str, timeout: float = 5.0) -> tuple[bool, str]:
    reply = get_json(host, "/api/cmd?c=" + urllib.parse.quote(command), timeout)
    return bool(reply.get("ok")), str(reply.get("msg", ""))


def status(host: str, timeout: float = 5.0) -> dict:
    return get_json(host, "/api/status?since=999999999", timeout)


def run(host: str, command: str, wait: bool = True, limit_s: float = 15.0) -> dict:
    """Send a command, then (for moves) wait until the stage is idle. Returns the last status."""
    ok, msg = bench(host, command)
    print(f"  > {command}: {msg}")
    if not ok:
        raise RuntimeError(f"bench refused '{command}': {msg}")
    st = status(host)
    t0 = time.time()
    while wait and st.get("job") not in ("none", None) and time.time() - t0 < limit_s:
        time.sleep(0.2)
        st = status(host)
    if st.get("fault"):
        raise RuntimeError(f"stage fault after '{command}': {st['fault']}")
    return st


def recommend_press(results: list[dict]) -> int | None:
    """Smallest press whose stroke was rated solid, plus 1 (None if none was solid)."""
    solid = sorted(int(r["press"]) for r in results if r["rating"] == "solid")
    return solid[0] + 1 if solid else None


def hold_passed(before_mm: float, after_mm: float, dot_grew: bool) -> bool:
    return abs(after_mm - before_mm) <= HOLD_LIMIT_MM and not dot_grew


def ask(prompt: str, choices: dict) -> str:
    while True:
        a = input(prompt).strip().lower()
        if a in choices:
            return choices[a]
        print("  answer one of: " + ", ".join(choices))


def ask_float(prompt: str) -> float:
    while True:
        try:
            return float(input(prompt).strip())
        except ValueError:
            print("  a number, please")


def cmd_press(a) -> None:
    folder = session_log.session_dir()
    values = [int(v) for v in a.values.split(",")]
    results = []
    run(a.host, "home")
    for n in values:
        print(f"\npress {n}: put fresh paper under the pen")
        run(a.host, f"press {n}", wait=False)
        st = run(a.host, "down")
        input("  slide the robot about 10 cm by hand, keep it straight, then press Enter ")
        rating = ask("  stroke: [s]olid / [b]roken / [n]one ? ", {"s": "solid", "b": "broken", "n": "none"})
        run(a.host, "up")
        row = {"press": n, "rating": rating, "span": st.get("span"), "position_down": st.get("position")}
        results.append(row)
        print(f"  label the stroke 'press {n}'")
    best = recommend_press(results)
    path = os.path.join(folder, "pen_press_test.csv")
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(results[0]))
        w.writeheader()
        w.writerows(results)
    session_log.log("pen_press_test", {"host_note": "pen_bench", "results": results,
                                       "recommended_press": best, "passed": best is not None})
    print(f"\nrecommended PEN_PRESS_STEPS = {best}   (results in {path})")
    print("photograph the labelled strokes with a rule: photos/s3_press_strokes_1.jpg")


def cmd_hold(a) -> None:
    run(a.host, "idle hold", wait=False)
    run(a.host, "down")
    before = ask_float("carriage height on the rule now (mm): ")
    input("photo s3_hold_before.jpg, then press Enter to switch the coils off ")
    run(a.host, "idle off", wait=False)
    for left in range(a.seconds, 0, -10):
        print(f"  coils off, keep the robot still: {left} s left")
        time.sleep(min(10, left))
    after = ask_float("carriage height now (mm): ")
    grew = ask("did the ink dot grow? [y/n] ", {"y": True, "n": False})
    run(a.host, "idle hold", wait=False)
    run(a.host, "up")
    ok = hold_passed(before, after, grew)
    session_log.log("pen_hold_test", {"seconds": a.seconds, "before_mm": before, "after_mm": after,
                                      "moved_mm": round(after - before, 2), "dot_grew": grew, "passed": ok,
                                      "idle_mode_to_use": "off" if ok else "hold"})
    print(f"holding test {'PASSED: idle off is safe' if ok else 'FAILED: keep idle hold'}; photo s3_hold_after.jpg")


def cmd_repeat(a) -> None:
    run(a.host, "home")
    run(a.host, f"cycle {a.cycles} {a.dwell_ms}", wait=True, limit_s=a.cycles * 4 + 20)
    st = status(a.host)
    rec = {"cycles": a.cycles, "done": st.get("cycle_done"), "top": st.get("top"), "bottom": st.get("bottom"),
           "span": st.get("span"), "fault": st.get("fault")}
    rec["passed"] = not st.get("fault") and st.get("cycle_done") == a.cycles
    session_log.log("pen_repeat_test", rec)
    print(json.dumps(rec, indent=1))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("press", "hold", "repeat"):
        p = sub.add_parser(name)
        p.add_argument("--host", required=True, help="the bench page address the Pico prints on USB serial")
    sub.choices["press"].add_argument("--values", default="0,2,4,6,8,10")
    sub.choices["hold"].add_argument("--seconds", type=int, default=60)
    sub.choices["repeat"].add_argument("--cycles", type=int, default=20)
    sub.choices["repeat"].add_argument("--dwell-ms", type=int, default=500)
    a = ap.parse_args()
    try:
        {"press": cmd_press, "hold": cmd_hold, "repeat": cmd_repeat}[a.cmd](a)
    except (OSError, RuntimeError) as e:
        session_log.log(f"pen_{a.cmd}_test_error", {"error": str(e), "passed": False})
        sys.exit(f"stopped: {e}")


if __name__ == "__main__":
    main()

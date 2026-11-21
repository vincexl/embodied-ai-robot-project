"""Stopping-distance budget for SF-1 and SF-4.

Claude-written (2026-11-20). Distance the robot covers between an object
appearing and the wheels standing still:

    d = v * (scan wait + confirmation + processing + links + executor) + v^2 / (2 a)

Latency terms (seconds, worst case, all estimates; none measured on the car):
- scan_wait: the object can appear just after the beam passed, so up to one
  full rotation (0.1 s at 10 Hz) before it is in a scan.
- confirmation: (scans - 1) more scan periods.
- lidar_link: C1 -> Pico UART -> Wi-Fi TCP -> host (estimate 0.05 s).
- processing: detector per scan (measured in tests well under 0.01 s; 0.02 s budget).
- executor: W3's control loop picking up /safety/stop (0.05 s at 20 Hz).
- cmd_link: host -> micro-ROS over Wi-Fi UDP -> Pico (estimate 0.05 s).
The deceleration is the wheel PID's (0.5 m/s^2, the brief's figure).
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Budget:
    speed_mps: float = 0.15
    decel_mps2: float = 0.5
    scan_period_s: float = 0.1
    confirm_scans: int = 3
    lidar_link_s: float = 0.05
    processing_s: float = 0.02
    executor_s: float = 0.05
    cmd_link_s: float = 0.05

    def latency_s(self) -> float:
        return (self.scan_period_s * self.confirm_scans   # wait + (n-1) confirmations
                + self.lidar_link_s + self.processing_s + self.executor_s + self.cmd_link_s)

    def braking_m(self) -> float:
        return self.speed_mps ** 2 / (2.0 * self.decel_mps2)

    def stopping_m(self) -> float:
        return self.speed_mps * self.latency_s() + self.braking_m()


def table() -> list[dict]:
    """The cases written into VERIFICATION.md."""
    rows = []
    for speed in (0.05, 0.15):
        for scans in (3, 1):
            b = Budget(speed_mps=speed, confirm_scans=scans)
            rows.append({"speed_mps": speed, "confirm_scans": scans,
                         "latency_s": round(b.latency_s(), 3),
                         "braking_mm": round(1000 * b.braking_m(), 1),
                         "stopping_mm": round(1000 * b.stopping_m(), 1)})
    return rows


if __name__ == "__main__":
    for row in table():
        print(row)

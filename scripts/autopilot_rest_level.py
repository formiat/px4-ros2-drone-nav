#!/usr/bin/env python3
"""The simulated autopilot's level on the pad at a flight's start (specification A18), on the standard library
alone: the mission check reads it after a flight, and the flight of CI reads it at the flight's first records
(tools/flight_without_gpu.sh), on a runner's Python, which has nothing else."""

from __future__ import annotations

import csv
import math
from pathlib import Path

# The simulated autopilot's level left the truth while the vehicle stood on its
# pad, before the stack gave it anything (specification A18): the autopilot's
# process is not locked to the simulator's clock, and a host that gives it too
# little CPU leaves its attitude drifting at rest. The lidar estimator takes the
# autopilot's level as its outside level (K45) and leaves the pad after it; the
# vehicle that still arms lifts on that estimate (a runner of CI, a rotor on the
# staging area). Measured in the first half second of the records: 0.06 degrees
# on a host that carries the flight (r5882, r5883), 7.6 to 16 on one that does
# not (r5884, r5885: two CPUs).
AUTOPILOT_REST_TILT_LIMIT_DEG = 2.0
AUTOPILOT_REST_WINDOW_S = 0.5


def autopilot_tilt_off_truth_at_rest_deg(run_directory: Path) -> float | None:
    """The most the autopilot's tilt differs from the true one in the first half second of the flight's records
    (px4_attitude.csv: stamp, roll, pitch, yaw; gz_pose.csv: stamp, position, quaternion w x y z), while the
    vehicle stands where its truth record began; none without both records or where the vehicle already moves."""

    def rows(path: Path) -> list[list[float]]:
        try:
            with path.open(newline="", encoding="utf-8") as stream:
                parsed = []
                for row in csv.reader(stream):
                    try:
                        parsed.append([float(value) for value in row])
                    except ValueError:
                        continue
                return parsed
        except OSError:
            return []

    attitude = [row for row in rows(run_directory / "px4_attitude.csv") if len(row) >= 3]
    truth = [row for row in rows(run_directory / "gz_pose.csv") if len(row) >= 8]
    if not attitude or not truth:
        return None
    truth = [row for row in truth if row[0] - truth[0][0] <= AUTOPILOT_REST_WINDOW_S]
    if any(math.dist(row[1:4], truth[0][1:4]) > 0.05 for row in truth):
        return None
    true_tilt = max(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (row[5] ** 2 + row[6] ** 2)))) for row in truth)
    window = [row for row in attitude if row[0] - attitude[0][0] <= AUTOPILOT_REST_WINDOW_S]
    return max(
        abs(math.degrees(math.acos(max(-1.0, min(1.0, math.cos(row[1]) * math.cos(row[2])))) - true_tilt))
        for row in window
    )

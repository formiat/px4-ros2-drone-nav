#!/usr/bin/env python3
"""patrol_laps.py RUN...: a patrol flight read lap by lap (roadmap item 47, part 5's criteria): from
`log/runs/RUN/ros_drone_nav.log` the mission monitor's `PATROL_LAP started/done` lines and the planner's goal
acknowledgements, against `log/runs/RUN/gz_pose.csv` (the true pose, both clocks) and `mppi/mppi_track.jsonl` (the
estimate the planner flies by, on the simulation clock). For each lap: its simulation time, the true path, the mean
speed by the truth on the simulation clock, every acknowledged goal's distance from the true position (R2: within
2.0 m), the estimate's horizontal error at the lap's end (the median over the last second of the planner's records before it; the vertical
rest offset of 0.24 m removed, K22, as tools/estimate_error.py does), the seconds the vehicle stood (the true speed
under 0.3 m/s over half a second or more) and the seconds its controller had no route or horizon to execute (the ticks
whose `execution_reason` is `no_executable_route` or `no_executable_horizon`, each to the next tick and half a second
at the most). Then whether the mission landed and disarmed.
"""
from __future__ import annotations

import bisect
import csv
import json
import math
import re
import sys
from pathlib import Path

STAMP = r"\[(\d+\.\d+)\]"
LAP = re.compile(STAMP + r" \[mission_monitor_node\]: PATROL_LAP (started|done)=true lap=(\d+)")
ACKNOWLEDGED = re.compile(STAMP + r" \[production_mppi_node\]: MISSION_WAYPOINT_ACKNOWLEDGED [^\n]*? "
                          r"goal=\(([-+0-9.eE]+),([-+0-9.eE]+),([-+0-9.eE]+)\)")
REST_OFFSET_M = 0.24
STANDING_SPEED_MPS = 0.3
STANDING_STEP_S = 0.5
NOTHING_TO_EXECUTE = ("no_executable_route", "no_executable_horizon")


def read(run: str) -> str:
    base = Path("log/runs") / run
    log = (base / "ros_drone_nav.log").read_text(errors="replace")
    truth = [[float(v) for v in row] for row in csv.reader(open(base / "gz_pose.csv")) if len(row) >= 9]
    truth.sort()
    stamps = [row[0] for row in truth]
    clock = sorted((row[8], row[0]) for row in truth)

    def sim_at(wall_s: float) -> float:
        i = bisect.bisect_left(clock, (wall_s, -math.inf))
        if i == 0 or i >= len(clock):
            return clock[min(i, len(clock) - 1)][1]
        (w0, s0), (w1, s1) = clock[i - 1], clock[i]
        return s0 if w1 <= w0 else s0 + (wall_s - w0) / (w1 - w0) * (s1 - s0)

    def true_at(sim_s: float) -> list[float]:
        return truth[min(bisect.bisect_left(stamps, sim_s), len(truth) - 1)][1:4]

    track = [json.loads(line) for line in open(base / "mppi" / "mppi_track.jsonl")]
    track_stamps = [record["stamp_ns"] / 1.0e9 for record in track]
    starts, ends = {}, {}
    for match in LAP.finditer(log):
        (starts if match.group(2) == "started" else ends)[int(match.group(3))] = sim_at(float(match.group(1)))
    acknowledgements = [(sim_at(float(m.group(1))), [float(m.group(i)) for i in (2, 3, 4)])
                        for m in ACKNOWLEDGED.finditer(log)]
    lines = [f"{run}: {len(starts)} laps started, {len(ends)} done"]
    for lap in sorted(starts):
        begin, end = starts[lap], ends.get(lap)
        if end is None:
            lines.append(f"  lap {lap}: started at {begin:.1f} s, not done")
            continue
        a, b = bisect.bisect_left(stamps, begin), bisect.bisect_right(stamps, end)
        path = sum(math.dist(truth[i][1:4], truth[i + 1][1:4]) for i in range(a, b - 1))
        goals = [math.dist(goal, true_at(at)) for at, goal in acknowledgements if begin <= at <= end + 0.5]
        # The planner records no tick while it captures a goal (about 2 s before the acknowledgement): the second
        # of records that ends at the last one before the lap's end.
        k1 = bisect.bisect_right(track_stamps, end)
        k0 = bisect.bisect_left(track_stamps, track_stamps[k1 - 1] - 1.0) if k1 else 0
        errors = sorted(math.hypot(track[k]["p"][0] - true_at(track_stamps[k])[0],
                                   track[k]["p"][1] - true_at(track_stamps[k])[1]) for k in range(k0, k1))
        vertical = sorted(track[k]["p"][2] - true_at(track_stamps[k])[2] - REST_OFFSET_M for k in range(k0, k1))
        error = errors[len(errors) // 2] if errors else float("nan")
        height = vertical[len(vertical) // 2] if vertical else float("nan")
        stood, i = 0.0, a
        for j in range(a + 1, b):
            if truth[j][0] - truth[i][0] >= STANDING_STEP_S:
                if math.dist(truth[j][1:4], truth[i][1:4]) < STANDING_SPEED_MPS * (truth[j][0] - truth[i][0]):
                    stood += truth[j][0] - truth[i][0]
                i = j
        t0, t1 = bisect.bisect_left(track_stamps, begin), bisect.bisect_right(track_stamps, end)
        nothing = sum(min(track_stamps[k + 1] - track_stamps[k], STANDING_STEP_S) for k in range(t0, min(t1, len(track) - 1))
                      if track[k].get("execution_reason") in NOTHING_TO_EXECUTE)
        lines.append(f"  lap {lap}: {begin:.1f} to {end:.1f} s ({end - begin:.1f} s), true path {path:.1f} m, "
                     f"mean {path / (end - begin):.3f} m/s; goals by the truth "
                     + " ".join(f"{g:.2f}" for g in goals) + f" m (worst {max(goals, default=float('nan')):.2f}); "
                     f"the estimate at the lap's end {error:.2f} m horizontal, {height:+.2f} m vertical; "
                     f"stood {stood:.1f} s, nothing to execute {nothing:.1f} s")
    landed = re.search(r"MISSION_LANDED disarmed=true", log) is not None
    contact = re.search(r"CRASH_EVENT|cause=physical_collision|VEHICLE_DESTROYED", log) is not None
    lines.append(f"  landed and disarmed: {landed}; a contact reported: {contact}")
    return "\n".join(lines)


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    for run in sys.argv[1:]:
        print(read(run))
    return 0


if __name__ == "__main__":
    sys.exit(main())

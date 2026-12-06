#!/usr/bin/env python3
"""progress_stall.py FIRST LAST [THRESHOLD_S...]: what ending a flight early "for no progress" would do, measured
on kept flights r<FIRST> to r<LAST> (log/runs/RUN/ros_drone_nav.log, the mission monitor's summary lines, and the
run's manifest). Progress is the nearest approach to the goal getting 1 m nearer; a stall is the time, in seconds of
simulation (the wall clock times the asked real-time factor), without it once the vehicle has moved. A scenario and
a sensor set a line: the flights, those that reached their goal (MISSION_RESULT success=true), the longest stall
among those (the largest and the 95th percentile), and for every THRESHOLD_S (300 400 450): how many flights that
reached the goal a rule "end after so long without progress" would have cut, and the wall time it would have saved
on the others. Host, repository root."""
import collections
import datetime
import json
import os
import re
import sys
from concurrent.futures import ProcessPoolExecutor

SUMMARY = re.compile(r"\[(\d+\.\d+)\] \[mission_monitor_node\]: Mission summary: .*moved=(\w+).*"
                     r"min_goal_distance=([\d.]+)")


def flight(run: str):
    try:
        overrides = json.load(open(f"log/runs/{run}/manifest.json"))["effective_overrides"]
        log = open(f"log/runs/{run}/ros_drone_nav.log", errors="ignore")
    except (FileNotFoundError, KeyError, json.JSONDecodeError):
        return None
    factor = float(overrides.get("REAL_TIME_FACTOR", 1.0))
    scenario = os.path.basename(overrides.get("POINT_TO_POINT_SCENARIO_PATH", "?"))
    group = (scenario.replace("_point_to_point_scenario.json", ""),
             overrides.get("NAVIGATION_SENSOR_PROFILE", "?"))
    samples = []
    reached = False
    with log:
        for line in log:
            if "Mission summary" in line:
                match = SUMMARY.search(line)
                if match and match.group(2) == "true":
                    samples.append((float(match.group(1)) * factor, float(match.group(3))))
            elif "MISSION_RESULT success=true" in line:
                reached = True
    if len(samples) < 3:
        return None
    # The stalls of the flight: each stretch between two gains of 1 m, and the one the flight ended in.
    best, since = samples[0][1], samples[0][0]
    longest = 0.0
    for time_s, nearest in samples:
        if nearest < best - 1.0:
            best, since = nearest, time_s
        longest = max(longest, time_s - since)
    return group, factor, reached, longest, samples[-1][0] - since, samples[-1][0] - samples[0][0]


def main() -> None:
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    runs = [f"r{n}" for n in range(int(sys.argv[1].lstrip("r")), int(sys.argv[2].lstrip("r")) + 1)]
    thresholds = [float(v) for v in sys.argv[3:]] or [300.0, 400.0, 450.0]
    print(f"batch start {datetime.datetime.now():%F %T} total {len(runs)}", file=sys.stderr, flush=True)
    groups = collections.defaultdict(list)
    with ProcessPoolExecutor(max(1, (os.cpu_count() or 3) - 2)) as pool:
        for done, result in enumerate(pool.map(flight, runs, chunksize=8), 1):
            if result:
                groups[result[0]].append(result[1:])
            if done % 200 == 0 or done == len(runs):
                print(f"done {done} of {len(runs)} {datetime.datetime.now():%T}", file=sys.stderr, flush=True)
    for group in sorted(groups):
        flights = groups[group]
        stalls = sorted(f[2] for f in flights if f[1])
        wall_min = sum(f[4] / f[0] for f in flights) / 60.0
        line = f"{group[0]} {group[1]}: {len(flights)} flights, {len(stalls)} reached the goal"
        if stalls:
            line += (f", their longest stall {stalls[-1]:.0f} s"
                     f" (95th percentile {stalls[int(0.95 * (len(stalls) - 1))]:.0f} s)")
        for threshold in thresholds:
            cut = sum(1 for f in flights if f[1] and f[2] >= threshold)
            saved_min = sum((f[3] - threshold) / f[0] for f in flights if not f[1] and f[3] >= threshold) / 60.0
            line += (f" | {threshold:.0f} s: {cut} reached and cut, {saved_min:.1f} min saved"
                     f" ({100.0 * saved_min / wall_min:.1f} percent)")
        print(line)


if __name__ == "__main__":
    main()

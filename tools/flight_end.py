#!/usr/bin/env python3
"""flight_end.py RUN...: where a point-to-point flight ended against its last goal, by the truth
(log/runs/RUN/gz_pose.csv; the goal from the scenario the run's manifest names): the time and the length flown, the
end's distance from the goal, the nearest approach and its time, and the share of the time flown 8 m or more under
the goal's height (the lower level of a world of two levels: the register's row on the finals world). Host,
repository root."""
import csv
import json
import math
import sys

if len(sys.argv) < 2:
    sys.exit(__doc__)
for run in sys.argv[1:]:
    try:
        manifest = json.load(open(f'log/runs/{run}/manifest.json'))
        goal = json.load(open(manifest['mission']['scenario']['path']))['mission_goal_sequence_m'][-1]
        rows = [tuple(float(v) for v in r[:4]) for r in csv.reader(open(f'log/runs/{run}/gz_pose.csv')) if len(r) >= 9]
    except (FileNotFoundError, KeyError):
        print(run, 'no truth or no scenario')
        continue
    start = rows[0][0]
    flown = [r for r in rows if r[0] > start + 10][::10]
    path = sum(math.dist(a[1:], b[1:]) for a, b in zip(flown, flown[1:]))
    nearest = min((math.dist(r[1:], goal), r[0] - start) for r in flown)
    below = sum(1 for r in flown if r[3] <= goal[2] - 8.0) / len(flown)
    print(f"{run}: {flown[-1][0] - flown[0][0]:.0f} s, {path:.0f} m | the end {math.dist(flown[-1][1:], goal):.1f} m "
          f"from the goal | nearest {nearest[0]:.1f} m at {nearest[1]:.0f} s | {100.0 * below:.0f} percent of the time "
          f"8 m or more under the goal's height")

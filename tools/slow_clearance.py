#!/usr/bin/env python3
"""slow_clearance.py [--grid=PATH] RUN...: where the vehicle crawls, what the truth has beside it.

For every second of a flight in which the vehicle moves under 0.5 m/s with a route (mppi_track.jsonl,
planning_state planned, after the first 45 s): the true body's clearance to the true location at the vehicle's
true pose (tools/body_truth_clearance.py's body and grid, the urban 0.25 m truth grid unless --grid= names
another) beside what the memory gave the planner there: the body's contact distance where it read one
(contact_distance_m of 0 or more) and the constrained clearance. Printed a flight: the seconds read, the true
clearance at the median and at the least, the seconds the memory held the body within 0.05 m of evidence, the true
clearance in those seconds at the median, and the estimate's height against the truth at the median.
Evaluation only: nothing of the truth reaches the vehicle."""
import bisect
import csv
import json
import sys

RUNS = [a for a in sys.argv[1:] if not a.startswith("--")]
sys.argv = [sys.argv[0]] + [a for a in sys.argv[1:] if a.startswith("--grid=")]
sys.path.insert(0, "tools")
import body_truth_clearance as body  # noqa: E402
import numpy as np  # noqa: E402

for run in RUNS:
    rows = [(float(r[0]), float(r[1]), float(r[2]), float(r[3]))
            for r in csv.reader(open(f"log/runs/{run}/gz_pose.csv"))]
    stamps = [r[0] for r in rows]
    read = []
    last = -9.0
    for line in open(f"log/runs/{run}/mppi/mppi_track.jsonl"):
        d = json.loads(line)
        t = d["stamp_ns"] * 1e-9
        if t < 45.0 or t - last < 1.0 or d["planning_state"] != "planned" or d["actual_speed_mps"] > 0.5:
            continue
        last = t
        r = rows[min(bisect.bisect_left(stamps, t), len(rows) - 1)]
        contact = d["contact_distance_m"]
        read.append((body.clearance(r[1], r[2], r[3] + body.CENTRE, reach=1.5),
                     contact if contact is not None and contact >= 0.0 else np.nan,
                     d["p"][2] - r[3] - body.CENTRE))
    if not read:
        print(f"{run}: no second under 0.5 m/s with a route")
        continue
    a = np.array(read)
    held = a[a[:, 1] < 0.05]
    print(f"{run}: {len(a)} s under 0.5 m/s with a route; the true clearance {np.median(a[:, 0]):.2f} m at the median, "
          f"{a[:, 0].min():.2f} at the least; the memory held the body within 0.05 m for {len(held)} s"
          + (f", the true clearance in them {np.median(held[:, 0]):.2f} m at the median and {held[:, 0].min():.2f} at "
             f"the least" if len(held) else "")
          + f"; the estimate's height {np.median(a[:, 2]):+.2f} m from the truth at the median")

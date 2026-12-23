#!/usr/bin/env python3
"""slow_clearance.py [--grid=PATH] RUN...: where the vehicle crawls, what the truth has beside it.

For every second of a flight in which the vehicle moves under 0.5 m/s with a route (mppi_track.jsonl,
planning_state planned, after the first 45 s): the true body's clearance to the true location at the vehicle's
true pose (tools/body_truth_clearance.py's body and grid, the urban 0.25 m truth grid unless --grid= names
another) beside what the memory gave the planner there: the body's contact distance where it read one
(contact_distance_m of 0 or more) and the constrained clearance. Printed a flight: the seconds read, the true
clearance at the median and at the least, the seconds the memory held the body within 0.05 m of evidence, the true
clearance in those seconds at the median, and the estimate's height against the truth at the median.
The contact distance is the chosen rollout's: its envelope (0.82 m) in the distance field's bound, which reads a
contact anywhere within a voxel of an occupied voxel. Since specification K130 the clearance laws read the
occupied voxels themselves there, and a track that carries the body's clearance at the motion's first constrained
sample (constrained_body_clearance_m with distance_to_constraint_m at nought) is read for it too: the seconds the
laws read the body within 0.05 m of evidence, and the true clearance in them. A second line reads those seconds
as the law itself reads a body (specification K27; the owner's measure of 2026-12-22): the true clearance the
least of the three heights the law measures the body at, where the truth has it and half a metre lower and
higher, so that a hold by the height's allowance is read against what stands at that height.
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
    k27 = []
    last = -9.0
    for line in open(f"log/runs/{run}/mppi/mppi_track.jsonl"):
        d = json.loads(line)
        t = d["stamp_ns"] * 1e-9
        if t < 45.0 or t - last < 1.0 or d["planning_state"] != "planned" or d["actual_speed_mps"] > 0.5:
            continue
        last = t
        r = rows[min(bisect.bisect_left(stamps, t), len(rows) - 1)]
        contact = d["contact_distance_m"]
        laws = d.get("constrained_body_clearance_m")
        k27.append(min(body.clearance(r[1], r[2], r[3] + body.CENTRE + shift, reach=1.5)
                       for shift in (-0.5, 0.0, 0.5)))
        read.append((body.clearance(r[1], r[2], r[3] + body.CENTRE, reach=1.5),
                     contact if contact is not None and contact >= 0.0 else np.nan,
                     d["p"][2] - r[3] - body.CENTRE,
                     -1.0 if laws is None else
                     (laws if laws >= 0.0 and d["distance_to_constraint_m"] == 0.0 else np.inf)))
    if not read:
        print(f"{run}: no second under 0.5 m/s with a route")
        continue
    a = np.array(read)
    held = a[a[:, 1] < 0.05]
    print(f"{run}: {len(a)} s under 0.5 m/s with a route; the true clearance {np.median(a[:, 0]):.2f} m at the median, "
          f"{a[:, 0].min():.2f} at the least; the memory held the body within 0.05 m for {len(held)} s"
          + (f" ({int((held[:, 0] > 0.25).sum())} of them with the true clearance over 0.25 m), the true clearance "
             f"in them {np.median(held[:, 0]):.2f} m at the median and {held[:, 0].min():.2f} at the least"
             if len(held) else "")
          + f"; the estimate's height {np.median(a[:, 2]):+.2f} m from the truth at the median"
          + ("" if (a[:, 3] < 0.0).all() else
             f"; the laws read the body within 0.05 m for {int((a[:, 3] < 0.05).sum())} s"
             + (f", the true clearance in them {np.median(a[a[:, 3] < 0.05, 0]):.2f} m at the median and "
                f"{a[a[:, 3] < 0.05, 0].min():.2f} at the least" if (a[:, 3] < 0.05).any() else "")))
    lawful = (a[:, 3] >= 0.0) & (a[:, 3] < 0.05)
    k = np.array(k27)
    if lawful.any():
        print(f"{run}: by the law's own measure, the least true clearance of K27's three heights, in the "
              f"{int(lawful.sum())} s the laws held the body within 0.05 m: {np.median(k[lawful]):.2f} m at the median, "
              f"{k[lawful].min():.2f} at the least, {k[lawful].max():.2f} at the most; {int((k[lawful] > 0.25).sum())} of "
              f"them over 0.25 m; at the body's own height {np.median(a[lawful, 0]):.2f} m at the median")

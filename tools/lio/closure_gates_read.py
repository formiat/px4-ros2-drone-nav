#!/usr/bin/env python3
"""closure_gates_read.py PREFIX... [--gate=M,R,I,D,K,P,C]: what a set of gates makes of the registrations
tools/lio/closure_gates.cpp wrote (PREFIX.pairs.csv, PREFIX.keyframes.csv), record by record (roadmap item 41, the
lidar set). A registration passes when it converged, its matched fraction is M or more and its matched points P or
more, its residual R m or less, its innovation I m or less and D degrees or less, and the distance it claims from
the old keyframe C m or less; a closure is accepted when K registrations of its group pass and agree (their
registered positions within 0.3 m and their headings within a degree of each other: a keyframe's candidates, or a
stress pair's two old keyframes) and the one of them that claims the least distance from its old keyframe, the
closure's pair, claims C m or less. Per record:

- the stress groups (places 10 m apart or more by the truth, registered as if one stood where the other's estimate
  does, against two old keyframes) accepted: false recognitions;
- the closures accepted, those whose pair's two keyframes lie more than 2.0 m apart by the truth (false closures by
  the definition of step (b3)), the agreeing registrations whose relation lies more than 0.5 m from the truth's,
  and the closures whose pair is a true revisit (within 1 m by the truth);
- the loops: runs of keyframes that revisit (within 1 m of an older keyframe by the truth, gaps of five keyframes
  joined), and how many of them hold at least one accepted closure.

Without --gate, a grid of gates is searched and the one that closes the most loops with no false recognition and
no false closure on every record given is printed with its figures. Host.

  python3 tools/lio/closure_gates_read.py log/tools/scm/part3/closure/gates/r4268 --gate=0.85,0.065,1.0,2.0,2,200,1.5
"""
from __future__ import annotations

import csv
import itertools
import sys

import numpy as np


def load(prefix):
    with open(prefix + ".pairs.csv", encoding="utf-8") as source:
        pairs = list(csv.DictReader(source))
    with open(prefix + ".keyframes.csv", encoding="utf-8") as source:
        keyframes = list(csv.DictReader(source))
    columns = ("apart_m", "matched_fraction", "residual_rms_m", "innovation_m", "innovation_deg", "error_m",
               "registered_n", "registered_e", "registered_d", "registered_yaw")
    table = {name: np.array([float(p[name]) for p in pairs]) for name in columns}
    table["converged"] = np.array([p["converged"] == "1" for p in pairs])
    table["stress"] = np.array([p["kind"] == "stress" for p in pairs])
    table["b"] = np.array([int(p["stamp_b_ns"]) for p in pairs])
    table["group"] = np.array([int(p["group"]) for p in pairs])
    table["claimed_m"] = np.array([float(p["claimed_m"]) for p in pairs])
    table["points"] = np.array([float(p["matched_points"]) for p in pairs])
    revisit = [float(k["nearest_old_m"]) <= 1.0 for k in keyframes]
    stamps = [int(k["stamp_ns"]) for k in keyframes]
    loops, current, gap = [], [], 0
    for stamp, flag in zip(stamps, revisit):
        if flag:
            current.append(stamp)
            gap = 0
        elif current:
            gap += 1
            if gap > 5:
                loops.append(current)
                current, gap = [], 0
    if current:
        loops.append(current)
    return table, loops, sum(revisit)


def judge(table, loops, gate):
    matched, residual, innovation, turn, agree, points, claimed = gate
    passed = (table["converged"] & (table["matched_fraction"] >= matched) & (table["residual_rms_m"] <= residual)
              & (table["innovation_m"] <= innovation) & (np.abs(table["innovation_deg"]) <= turn)
              & (table["points"] >= points))
    # A closure: the largest agreeing set of a group's passing registrations, K or more; its pair is the member
    # that claims the least distance from its old keyframe, and that distance is C or less.
    accepted = np.zeros(len(passed), dtype=bool)
    pairs = []
    for group in np.unique(table["group"][passed]):
        rows = np.flatnonzero(passed & (table["group"] == group))
        position = np.stack([table[k][rows] for k in ("registered_n", "registered_e", "registered_d")], 1)
        heading = table["registered_yaw"][rows]
        best = []
        for i in range(len(rows)):
            close = (np.linalg.norm(position - position[i], axis=1) <= 0.3) & (
                np.degrees(np.abs(np.remainder(heading - heading[i] + np.pi, 2 * np.pi) - np.pi)) <= 1.0)
            if close.sum() > len(best):
                best = rows[close]
        if len(best) >= agree:
            pair = best[int(np.argmin(table["claimed_m"][best]))]
            if table["claimed_m"][pair] <= claimed:
                accepted[best] = True
                pairs.append(pair)
    pairs = np.array(pairs, dtype=int)
    stress_pairs = pairs[table["stress"][pairs]] if len(pairs) else pairs
    pairs = pairs[~table["stress"][pairs]] if len(pairs) else pairs
    accepted &= ~table["stress"]
    closed = set(table["b"][pairs])
    return {
        "false_recognitions": len(stress_pairs),
        "accepted": int(accepted.sum()),
        "closures": len(closed),
        "false_closures": int(np.sum(table["apart_m"][pairs] > 2.0)),
        "misplaced": int(np.sum(accepted & (table["error_m"] > 0.5))),
        "true_accepted": int(np.sum(table["apart_m"][pairs] <= 1.0)),
        "true_candidates": int(np.sum(~table["stress"] & (table["apart_m"] <= 1.0))),
        "loops": len(loops),
        "loops_closed": sum(1 for loop in loops if closed.intersection(loop)),
    }


def report(name, figures, revisits):
    print(f"  {name}: false recognitions {figures['false_recognitions']}; closures {figures['closures']} "
          f"({figures['accepted']} registrations), false {figures['false_closures']}, misplaced over 0.5 m "
          f"{figures['misplaced']}; closures on a true revisit {figures['true_accepted']} (candidates within 1 m "
          f"{figures['true_candidates']}, {revisits} keyframes revisit); loops closed "
          f"{figures['loops_closed']} of {figures['loops']}")


def main() -> int:
    gate = None
    arguments = []
    for argument in sys.argv[1:]:
        if argument.startswith("--gate="):
            gate = tuple(float(v) for v in argument.split("=", 1)[1].split(","))
        else:
            arguments.append(argument)
    if not arguments:
        print(__doc__)
        return 2
    records = {prefix: load(prefix) for prefix in arguments}
    if gate is None:
        grid = itertools.product((0.92, 0.88, 0.85, 0.80, 0.75), (0.06, 0.065, 0.07, 0.075, 0.08),
                                 (1.0, 2.0, 4.0), (1.0, 2.0, 3.0), (2, 1), (200.0,), (1.5,))
        best = None
        for candidate in grid:
            figures = {p: judge(*records[p][:2], candidate) for p in records}
            if any(f["false_recognitions"] or f["false_closures"] for f in figures.values()):
                continue
            score = (sum(f["loops_closed"] for f in figures.values()), sum(f["true_accepted"] for f in figures.values()))
            if best is None or score > best[0]:
                best = (score, candidate, figures)
        if best is None:
            print("no gate of the grid has no false recognition and no false closure on every record")
            return 1
        gate = best[1]
        print(f"the gate of the grid that closes the most loops with none false: matched {gate[0]}, residual "
              f"{gate[1]} m, innovation {gate[2]} m and {gate[3]} deg, agreement of {int(gate[4])}, matched points "
              f"{int(gate[5])}, claimed {gate[6]} m")
    else:
        print(f"the gate: matched {gate[0]}, residual {gate[1]} m, innovation {gate[2]} m and {gate[3]} deg, "
              f"agreement of {int(gate[4])}, matched points {int(gate[5])}, claimed {gate[6]} m")
    for prefix, (table, loops, revisits) in records.items():
        report(prefix.rsplit("/", 1)[-1], judge(table, loops, gate), revisits)
    return 0


if __name__ == "__main__":
    sys.exit(main())

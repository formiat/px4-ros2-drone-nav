#!/usr/bin/env python3
"""closure_replay_error.py TRUTH_CSV REPLAY_CSV [LABEL]: a lidar-inertial replay's horizontal error against the truth
(roadmap item 41, the lidar set: what the loop closure does to the estimate), from tools/lio/replay_lio.cpp's CSV
(stamp_ns, x, y, z north-east-down from the start, healthy, ...) and the flight's gz_pose.csv, the replay's frame laid
on the truth by the start (the replay initialised at the true heading, as tools/lio/replay_error.py lays it), after
the first ten seconds: the error's median, 95th percentile, most and its value at the end; its median over each 250 m
of the true path and the slope of those medians in metres a kilometre; and, when REPLAY_CSV.closures is there
(closure=act or measure), the closures accepted and how many of them pair two keyframes more than 2.0 m apart by the
truth (a false closure by part 3's definition) or whose registered pair claims a place more than 0.5 m from the
truth's relation is not checked here (tools/lio/closure_gates.cpp measures that). One line a replay. Host.

  python3 tools/lio/closure_replay_error.py log/tools/gpscl/part5/lidar/runs/r4268/gz_pose.csv replay_act.csv act
"""
from __future__ import annotations

import csv
import os
import re
import sys

import numpy as np


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    truth_path, replay_path = sys.argv[1], sys.argv[2]
    label = sys.argv[3] if len(sys.argv) > 3 else replay_path
    with open(truth_path, encoding="utf-8") as source:
        truth = np.array([[float(v) for v in row[:4]] for row in csv.reader(source) if len(row) >= 9])
    replay = np.loadtxt(replay_path, delimiter=",", usecols=(0, 1, 2, 3, 4))
    replay = replay[replay[:, 4] == 1]
    replay = replay[np.concatenate([[True], np.diff(replay[:, 0]) > 0])]
    spawn = truth[0]
    t = replay[:, 0] * 1e-9
    east, north = replay[:, 2] + spawn[1], replay[:, 1] + spawn[2]
    true_east, true_north = (np.interp(t, truth[:, 0], truth[:, k]) for k in (1, 2))
    error = np.hypot(east - true_east, north - true_north)
    settled = t > t[0] + 10.0
    error, te, tn = error[settled], true_east[settled], true_north[settled]
    path = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(te), np.diff(tn)))])
    medians, ends = [], []
    for start in np.arange(0.0, path[-1], 250.0):
        inside = (path >= start) & (path < start + 250.0)
        if inside.sum() > 10:
            medians.append(float(np.median(error[inside])))
            ends.append(start + 250.0)
    slope = float(np.polyfit(np.array(ends) / 1000.0, medians, 1)[0]) if len(medians) >= 2 else float("nan")
    line = (f"{label}: path {path[-1]:.0f} m; horizontal error p50 {np.median(error):.2f} p95 "
            f"{np.percentile(error, 95):.2f} most {error.max():.2f} end {error[-1]:.2f} m; per 250 m "
            f"{' '.join(f'{m:.2f}' for m in medians)}; slope {slope:+.2f} m/km")
    closures_path = replay_path + ".closures"
    if os.path.exists(closures_path):
        accepted = false = 0
        with open(closures_path, encoding="utf-8") as source:
            for row in source:
                if "outcome=accepted" not in row:
                    continue
                accepted += 1
                stamp = float(re.search(r"stamp_s=([\d.]+)", row).group(1))
                matched = float(re.search(r"matched_stamp_s=([\d.]+)", row).group(1))
                at = [np.array([np.interp(s, truth[:, 0], truth[:, k]) for k in (1, 2, 3)]) for s in (stamp, matched)]
                if np.linalg.norm(at[0] - at[1]) > 2.0:
                    false += 1
        line += f"; closures accepted {accepted}, false {false}"
    print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())

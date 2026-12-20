#!/usr/bin/env python3
"""replay_axis_stretches.py TRUTH_CSV REPLAY_CSV [LABEL]: what a lidar-inertial replay did over each stretch of
scans that left an axis unobserved (specification K70; the register's row of the lidar set's place along such an
axis), against the truth.

A stretch is the scans of tools/lio/replay_lio.cpp's CSV with a degenerate axis (column 7), joined when under 3 s
apart and kept from 1 s of length. For each: when it began and how long it lasted on the simulation clock, the
scans flagged, the true path over it, its axis (the direction the vehicle went by the truth when it went 2 m or
more, else the direction the estimate's error went), the slide of the estimate (its horizontal error a second
after the stretch less its error a second before it, the replay's frame laid on the truth by the start as
tools/lio/closure_replay_error.py lays it) along that axis and across it, and the error of the velocity the
estimator carried along the axis over the stretch (its median and the 95th percentile of its size): what the
axis rode on, the rotors' drag today. One line a stretch and one a replay. Host, numpy.

  python3 tools/lio/replay_axis_stretches.py log/tools/gpscl/part5/lidar/runs/r4254/gz_pose.csv replay.csv r4254
"""
from __future__ import annotations

import csv
import sys

import numpy as np

JOIN_S = 3.0
MINIMUM_S = 1.0
MARGIN_S = 1.0
MINIMUM_PATH_M = 2.0


def stretches(stamps: np.ndarray, flagged: np.ndarray) -> list[tuple[int, int]]:
    """The first and the last flagged scan of each stretch."""
    found: list[tuple[int, int]] = []
    for index in np.flatnonzero(flagged):
        if found and stamps[index] - stamps[found[-1][1]] < JOIN_S:
            found[-1] = (found[-1][0], int(index))
        else:
            found.append((int(index), int(index)))
    return [(first, last) for first, last in found if stamps[last] - stamps[first] >= MINIMUM_S]


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    label = sys.argv[3] if len(sys.argv) > 3 else sys.argv[2]
    truth = np.array([[float(v) for v in row[:4]] for row in csv.reader(open(sys.argv[1])) if len(row) >= 8])
    replay = np.loadtxt(sys.argv[2], delimiter=",", ndmin=2)
    stamps = replay[:, 0] * 1.0e-9
    start = truth[0]
    # The replay is north, east, down from the start; the truth east, north, up.
    estimate = np.stack([replay[:, 2] + start[1], replay[:, 1] + start[2]], axis=1)
    velocity = np.stack([replay[:, 11], replay[:, 10]], axis=1)

    def true_place(at: np.ndarray | float) -> np.ndarray:
        return np.stack([np.interp(at, truth[:, 0], truth[:, 1]), np.interp(at, truth[:, 0], truth[:, 2])], axis=-1)

    error = estimate - true_place(stamps)
    true_velocity = (true_place(stamps + 0.5) - true_place(stamps - 0.5)) / 1.0
    found = stretches(stamps, replay[:, 6] > 0)
    worst = 0.0
    total_s = 0.0
    for first, last in found:
        begin, end = stamps[first], stamps[last]
        before = int(np.searchsorted(stamps, begin - MARGIN_S))
        after = min(int(np.searchsorted(stamps, end + MARGIN_S)), len(stamps) - 1)
        inside = truth[(truth[:, 0] >= begin) & (truth[:, 0] <= end)]
        path = float(np.sum(np.hypot(np.diff(inside[:, 1]), np.diff(inside[:, 2])))) if len(inside) > 1 else 0.0
        went = true_place(end) - true_place(begin)
        slide = error[after] - error[before]
        by_truth = float(np.hypot(*went)) >= MINIMUM_PATH_M
        axis = went if by_truth else slide
        length = float(np.hypot(*axis))
        axis = axis / length if length > 1.0e-9 else np.array([1.0, 0.0])
        along = float(slide @ axis)
        across = float(slide @ np.array([-axis[1], axis[0]]))
        carried = (velocity[first:last + 1] - true_velocity[first:last + 1]) @ axis
        flagged = int(np.count_nonzero(replay[first:last + 1, 6] > 0))
        worst = max(worst, abs(along))
        total_s += end - begin
        print(f"{label}: stretch from {begin:.1f} s, {end - begin:.1f} s, {flagged} scans flagged, true path "
              f"{path:.1f} m, axis ({axis[0]:+.2f}, {axis[1]:+.2f}) east-north by "
              f"{'the truth' if by_truth else 'the slide'}; slide along {along:+.2f} m, across {across:+.2f} m "
              f"(error {np.hypot(*error[before]):.2f} m before, {np.hypot(*error[after]):.2f} m after); carried "
              f"velocity's error along the axis median {np.median(carried):+.2f}, |p95| "
              f"{np.percentile(np.abs(carried), 95):.2f} m/s")
    print(f"{label}: {len(found)} stretches, {total_s:.1f} s together, the largest slide along an axis "
          f"{worst:.2f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())

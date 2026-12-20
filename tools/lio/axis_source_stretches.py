#!/usr/bin/env python3
"""axis_source_stretches.py TRUTH_CSV BASE_REPLAY_CSV SOURCE_CSV RATE_HZ [LABEL] [--vio]: what a second source of motion
would have given over each stretch of scans that left an axis unobserved (the goal of 2026-12-18, part 2; the
measures of its candidates), against the truth.

The stretches are those of the lidar-inertial replay BASE_REPLAY_CSV (tools/lio/replay_axis_stretches.py: its
scans with a degenerate axis, joined under 3 s apart, from 1 s; the axis is the way the vehicle went by the truth
over 2 m or more, else the way the base's error went). SOURCE_CSV holds the source's readings, a line each:
stamp_s, east_mps, north_mps (a header line is skipped), only where it has one; RATE_HZ is the rate it reads at.
With --vio SOURCE_CSV is a replay of the stereo estimator (tools/vio/replay_vio.cpp: its velocity north, east,
down in columns 9 to 11; a frame is a reading where the pair's tracker holds 20 features or more, column 19: the
filter's updates come as tracks end, not every frame, so a frame without one is no frame without sight).
For each stretch: the share of its time the source has a reading (its readings inside over RATE_HZ times the
length), the error of its velocity along the axis (median, the 95th percentile of its size) beside the error of
the velocity the base carried there (the rotors' drag), and the slide a place carried on the source alone would
take over the stretch: the source's error along the axis summed over its readings, each for 1 / RATE_HZ, and
where it has none the base's carried error over those scans. Host, numpy."""
from __future__ import annotations

import csv
import sys

import numpy as np

JOIN_S = 3.0
MINIMUM_S = 1.0
MINIMUM_PATH_M = 2.0


def main() -> int:
    if len([a for a in sys.argv[1:] if a != "--vio"]) < 4:
        print(__doc__)
        return 2
    truth = np.array([[float(v) for v in row[:4]] for row in csv.reader(open(sys.argv[1])) if len(row) >= 8])
    replay = np.loadtxt([a for a in sys.argv[1:] if a != "--vio"][1], delimiter=",", ndmin=2)
    arguments = [a for a in sys.argv[1:] if a != "--vio"]
    rows = [row for row in list(csv.reader(open(arguments[2])))[1:] if len(row) >= 3]
    if "--vio" in sys.argv:
        source = np.array([[float(row[0]), float(row[9]), float(row[8])] for row in rows if float(row[18]) >= 20.0])
    else:
        source = np.array([[float(v) for v in row[:3]] for row in rows])
    rate = float(arguments[3])
    label = arguments[4] if len(arguments) > 4 else arguments[2]
    stamps = replay[:, 0] * 1.0e-9
    start = truth[0]
    estimate = np.stack([replay[:, 2] + start[1], replay[:, 1] + start[2]], axis=1)
    carried = np.stack([replay[:, 11], replay[:, 10]], axis=1)

    def place(at):
        return np.stack([np.interp(at, truth[:, 0], truth[:, 1]), np.interp(at, truth[:, 0], truth[:, 2])], axis=-1)

    def true_velocity(at):
        return (place(at + 0.5) - place(at - 0.5)) / 1.0

    error = estimate - place(stamps)
    found: list[tuple[int, int]] = []
    for index in np.flatnonzero(replay[:, 6] > 0):
        if found and stamps[index] - stamps[found[-1][1]] < JOIN_S:
            found[-1] = (found[-1][0], int(index))
        else:
            found.append((int(index), int(index)))
    found = [(a, b) for a, b in found if stamps[b] - stamps[a] >= MINIMUM_S]
    worst = 0.0
    least_share = 1.0
    for first, last in found:
        begin, end = stamps[first], stamps[last]
        went = place(end) - place(begin)
        before = max(int(np.searchsorted(stamps, begin - 1.0)), 0)
        after = min(int(np.searchsorted(stamps, end + 1.0)), len(stamps) - 1)
        axis = went if np.hypot(*went) >= MINIMUM_PATH_M else error[after] - error[before]
        length = float(np.hypot(*axis))
        axis = axis / length if length > 1.0e-9 else np.array([1.0, 0.0])
        base_error = (carried[first:last + 1] - true_velocity(stamps[first:last + 1])) @ axis
        inside = source[(source[:, 0] >= begin) & (source[:, 0] <= end)] if len(source) else source
        share = min(1.0, len(inside) / max(1.0, rate * (end - begin)))
        if len(inside):
            reading_error = (inside[:, 1:3] - true_velocity(inside[:, 0])) @ axis
            median, p95 = float(np.median(reading_error)), float(np.percentile(np.abs(reading_error), 95))
            slide = float(np.sum(reading_error) / rate)
        else:
            median = p95 = float("nan")
            slide = 0.0
        # Where the source has no reading the place rides what it rides today.
        scan_s = (end - begin) / max(1, last - first)
        covered = np.zeros(last - first + 1, dtype=bool)
        if len(inside):
            nearest = np.searchsorted(stamps[first:last + 1], inside[:, 0])
            for k in nearest:
                covered[max(0, min(len(covered) - 1, int(k)) - int(0.5 / rate / scan_s)):
                        min(len(covered), int(k) + int(0.5 / rate / scan_s) + 1)] = True
        slide += float(np.sum(base_error[~covered]) * scan_s)
        worst = max(worst, abs(slide))
        least_share = min(least_share, share)
        print(f"{label}: stretch from {begin:.1f} s, {end - begin:.1f} s; readings {len(inside)}, share {share:.2f}; "
              f"the source's velocity error along the axis median {median:+.2f}, |p95| {p95:.2f} m/s (the base's "
              f"carried {np.median(base_error):+.2f}, {np.percentile(np.abs(base_error), 95):.2f}); slide on the "
              f"source {slide:+.2f} m (the base's own {float((error[after] - error[before]) @ axis):+.2f} m)")
    print(f"{label}: {len(found)} stretches, the largest slide on the source {worst:.2f} m, the least share of "
          f"readings {least_share:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

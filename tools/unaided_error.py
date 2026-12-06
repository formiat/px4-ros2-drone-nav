#!/usr/bin/env python3
"""unaided_error.py [--between=A_S,B_S] TRUTH_CSV FROM_S TO_S LOG...: the stereo estimate's horizontal error against the truth through
a window with no absolute position (a satellite fault's, FROM_S to TO_S on the simulation's clock), from the
estimator's `VIO_FRAME` lines (`estimator_frame_log`, on with `RECORD_STACK_BAG`) of a flight's log or of its
replays' (`tools/replay_stack.sh`: log/tools/replay/<run>/stack/ros_replay.log): the lines carry the frame's own
stamp, so a replay is read as the flight is. The estimate's local frame is laid on the truth's by the frames of the
15 s before the window. Printed a log: the most the error reached in the window, when and after what path; the
error 10, 20, 30, 60 and 90 s into it; the error as a share of the path past the window's first 100 m (median and
most); the features used and gated in the window; the most error of the 15 s before it. With --between, how far the
error moved between two moments (its median over the second round each) and how much of that along the true track
between them: the step of a swing of the attitude (specification K103). TRUTH_CSV is the flight's gz_pose.csv. Host.

  python3 tools/unaided_error.py log/runs/r4688/gz_pose.csv 57.9 147.9 log/runs/r4688/ros_drone_nav.log
"""
from __future__ import annotations

import csv
import re
import sys

import numpy as np

FRAME = re.compile(r"VIO_FRAME stamp_s=([\d.]+) .*? used=(\d+) gated=(\d+) .*?position=\(([-\d.]+),([-\d.]+),")
BEFORE_S = 15.0
FIRST_PATH_M = 100.0


def main() -> int:
    between = None
    if len(sys.argv) > 1 and sys.argv[1].startswith("--between="):
        between = [float(value) for value in sys.argv.pop(1).split("=", 1)[1].split(",")]
    if len(sys.argv) < 5:
        print(__doc__)
        return 2
    begin, end = float(sys.argv[2]), float(sys.argv[3])
    with open(sys.argv[1], encoding="utf-8") as source:
        truth = np.array([[float(value) for value in row[:3]] for row in csv.reader(source) if len(row) >= 9])
    for log in sys.argv[4:]:
        with open(log, encoding="utf-8", errors="ignore") as source:
            found = [match for match in map(FRAME.search, source) if match]
        if not found:
            print(f"{log}: no VIO_FRAME line")
            continue
        # North and east of the estimate's local frame are the truth's y and x.
        frames = np.array([[float(m.group(1)), float(m.group(5)), float(m.group(4)), int(m.group(2)), int(m.group(3))]
                           for m in found])
        true = np.stack([np.interp(frames[:, 0], truth[:, 0], truth[:, axis]) for axis in (1, 2)], 1)
        before = (frames[:, 0] > begin - BEFORE_S) & (frames[:, 0] < begin)
        offset = np.median(true[before] - frames[before, 1:3], axis=0)
        error = np.linalg.norm(frames[:, 1:3] + offset - true, axis=1)
        step = ""
        if between:
            ends = [np.abs(frames[:, 0] - moment) < 0.5 for moment in between]
            moved = np.diff([np.median((frames[:, 1:3] + offset - true)[end], axis=0) for end in ends], axis=0)[0]
            track = np.diff([np.median(true[end], axis=0) for end in ends], axis=0)[0]
            step = (f"; between {between[0]:.1f} and {between[1]:.1f} s the error moved {np.linalg.norm(moved):.2f} m, "
                    f"{float(moved @ track) / np.linalg.norm(track):+.2f} along the track")
        window = (frames[:, 0] >= begin) & (frames[:, 0] <= end)
        since = frames[window, 0] - begin
        own = error[window]
        path = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(true[window], axis=0), axis=1))])
        at = [own[min(int(np.searchsorted(since, seconds)), len(own) - 1)] for seconds in (10, 20, 30, 60, 90)]
        share = 100.0 * own[path > FIRST_PATH_M] / path[path > FIRST_PATH_M]
        most = int(own.argmax())
        print(f"{log}: most {own[most]:.2f} m at {since[most]:.0f} s after {path[most]:.0f} m; at 10, 20, 30, 60, "
              f"90 s {' '.join(f'{value:.2f}' for value in at)} m; of the path past {FIRST_PATH_M:.0f} m: median "
              f"{np.median(share):.2f}, most {share.max():.2f} percent; used {int(frames[window, 3].sum())}, gated "
              f"{int(frames[window, 4].sum())}; before the window {error[before].max():.2f} m{step}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

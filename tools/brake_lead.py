#!/usr/bin/env python3
"""brake_lead.py TRUTH_CSV LOSS_S FROM_S TO_S LOG...: how the stereo estimate's lead along the track builds through a
stretch of a flight with no absolute position (the brake at a satellite signal's loss, roadmap item 39), from the
estimator's `VIO_FRAME` lines of a flight's log or of its replays' (`tools/replay_variant.sh`; the lines carry the
frame's own stamp, so a replay is read as the flight is). The estimate's local frame is laid on the truth's by the
frames of the 15 s before LOSS_S, as `tools/unaided_error.py` lays it. One line a log, then one a second:

- the error along the true track and across it at FROM_S and at TO_S (the median of the half second round each),
  and how far the lead moved between them;
- each second: the estimate's speed along the track (its displacement over the second, from the frames) against
  the truth's, and the features the frames of that second used and gated.

TRUTH_CSV is the flight's gz_pose.csv (the simulation's time, x, y first). Host.

  python3 tools/brake_lead.py log/tools/efs/stage4/fourteenth/bag/r4867/gz_pose.csv 58.47 58.5 64.5 \\
      log/tools/scm/part3/signal/replays/none_1/ros_replay.log
"""
from __future__ import annotations

import csv
import re
import sys

import numpy as np

FRAME = re.compile(r"VIO_FRAME stamp_s=([\d.]+) .*? used=(\d+) gated=(\d+) .*?position=\(([-\d.]+),([-\d.]+),")
BEFORE_S = 15.0


def main() -> int:
    if len(sys.argv) < 6:
        print(__doc__)
        return 2
    loss, begin, end = (float(value) for value in sys.argv[2:5])
    with open(sys.argv[1], encoding="utf-8") as source:
        truth = np.array([[float(value) for value in row[:3]] for row in csv.reader(source) if len(row) >= 9])
    for log in sys.argv[5:]:
        with open(log, encoding="utf-8", errors="ignore") as source:
            found = [match for match in map(FRAME.search, source) if match]
        if not found:
            print(f"{log}: no VIO_FRAME line")
            continue
        # North and east of the estimate's local frame are the truth's y and x.
        frames = np.array([[float(m.group(1)), float(m.group(5)), float(m.group(4)), int(m.group(2)), int(m.group(3))]
                           for m in found])
        true = np.stack([np.interp(frames[:, 0], truth[:, 0], truth[:, axis]) for axis in (1, 2)], 1)
        before = (frames[:, 0] > loss - BEFORE_S) & (frames[:, 0] < loss)
        estimate = frames[:, 1:3] + np.median(true[before] - frames[before, 1:3], axis=0)

        def near(moment, values):
            return np.median(values[np.abs(frames[:, 0] - moment) < 0.25], axis=0)

        track = near(end, true) - near(begin, true)
        along = track / np.linalg.norm(track)
        across = np.array([-along[1], along[0]])
        first, last = near(begin, estimate - true), near(end, estimate - true)
        print(f"{log}: the error at {begin:.1f} s {first @ along:+.2f} along, {first @ across:+.2f} across; at "
              f"{end:.1f} s {last @ along:+.2f} along, {last @ across:+.2f} across; the lead moved "
              f"{(last - first) @ along:+.2f} m along the track")
        for second in np.arange(begin, end - 0.5, 1.0):
            inside = (frames[:, 0] >= second) & (frames[:, 0] < second + 1.0)
            stamps = frames[inside, 0]
            if len(stamps) < 2:
                continue
            span = stamps[-1] - stamps[0]
            estimated = (estimate[inside][-1] - estimate[inside][0]) @ along / span
            truly = (true[inside][-1] - true[inside][0]) @ along / span
            print(f"  {second:6.1f} s: along the track the estimate {estimated:6.2f} m/s, the truth {truly:6.2f} "
                  f"({estimated - truly:+.2f}); used {int(frames[inside, 3].sum())}, gated "
                  f"{int(frames[inside, 4].sum())} in {int(inside.sum())} frames")
    return 0


if __name__ == "__main__":
    sys.exit(main())

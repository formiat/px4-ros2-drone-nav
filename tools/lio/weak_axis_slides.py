#!/usr/bin/env python3
"""weak_axis_slides.py RUN...: how far a lidar flight's estimate slid over each stretch of weak information
(specification K70; the register's row of the axis the scans do not observe).

A stretch is the once-a-second LIDAR_INERTIAL_ODOMETRY lines of log/runs/RUN/ros_drone_nav.log that read the
weakest axis's information under 0.010 or flag a degenerate axis, joined when under 3 s apart. For each: its
length, the lines flagged, where the vehicle was by the truth 3 s before and 3 s after (gz_pose.csv), the
estimate's horizontal error at both (lio_estimate.csv) and the slide between them, with its rate over the
stretch. Host, repository root.
"""
import bisect
import csv
import math
import re
import sys

LINE = re.compile(r"\] \[(\d+\.\d+)\] \[.*information=(\S+) degenerate_axes=(\d)")

for name in sys.argv[1:]:
    run = f"log/runs/{name}"
    truth = []
    wall = []
    with open(f"{run}/gz_pose.csv", encoding="utf-8") as stream:
        for row in csv.reader(stream):
            if len(row) >= 9:
                truth.append((float(row[0]), float(row[1]), float(row[2])))
                wall.append(float(row[8]))
    truth_stamps = [pose[0] for pose in truth]
    estimate = []
    with open(f"{run}/lio_estimate.csv", encoding="utf-8") as stream:
        for row in csv.reader(stream):
            try:
                estimate.append((float(row[0]), float(row[1]), float(row[2])))
            except (ValueError, IndexError):
                continue
    estimate_stamps = [pose[0] for pose in estimate]

    def error(stamp_s):
        pose = estimate[min(bisect.bisect_left(estimate_stamps, stamp_s), len(estimate) - 1)]
        true = truth[min(bisect.bisect_left(truth_stamps, pose[0]), len(truth) - 1)]
        return pose[1] - true[1], pose[2] - true[2], true

    stretches = []
    with open(f"{run}/ros_drone_nav.log", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            if "LIDAR_INERTIAL_ODOMETRY healthy=" not in line:
                continue
            match = LINE.search(line)
            if not match:
                continue
            information = float(match.group(2))
            flagged = match.group(3) != "0"
            if not flagged and not 0.0 < information < 0.010:
                continue
            # The log is stamped by the wall clock and the estimate by the simulation's: the truth holds both.
            stamp_s = truth_stamps[min(bisect.bisect_left(wall, float(match.group(1))), len(truth) - 1)]
            if stretches and stamp_s - stretches[-1][1] <= 3.0:
                stretches[-1][1] = stamp_s
                stretches[-1][2] += flagged
            else:
                stretches.append([stamp_s, stamp_s, int(flagged)])
    if not stretches:
        print(f"{name}: no line under 0.010 and none degenerate")
    for begin_s, end_s, flagged in stretches:
        before_x, before_y, before = error(begin_s - 3.0)
        after_x, after_y, after = error(end_s + 3.0)
        slide_m = math.hypot(after_x - before_x, after_y - before_y)
        # A stretch of one line is a second long: the lines come once a second.
        length_s = end_s - begin_s + 1.0
        print(f"{name}: weak {length_s:4.1f} s, {flagged} flagged, truth ({before[1]:.0f},{before[2]:.0f}) to "
              f"({after[1]:.0f},{after[2]:.0f}), error ({before_x:+.2f},{before_y:+.2f}) to "
              f"({after_x:+.2f},{after_y:+.2f}), slide {slide_m:.2f} m, {slide_m / length_s:.2f} m/s")

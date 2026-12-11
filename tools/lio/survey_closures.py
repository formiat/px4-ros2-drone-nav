#!/usr/bin/env python3
"""survey_closures.py RUN_DIR...: a flight of the lidar set with the loop closure acting, read against its truth
(roadmap item 41, the lidar set; specification K107): the published estimate's horizontal error (lio_estimate.csv
against gz_pose.csv, after the first ten seconds; the map frame is the world's) at the median, the 95th percentile
and the end, the closures accepted (the LIDAR_LOOP_CLOSURE lines of ros_drone_nav.log) and how many of them pair
keyframes more than 2.0 m apart by the truth (a false closure), and how far from its start the flight ended by the
truth. One line a flight. Host, numpy; a directory of log/runs or a kept copy of one."""
import csv
import re
import sys

import numpy as np

for run in sys.argv[1:]:
    truth = np.array([[float(v) for v in r[:4]] for r in csv.reader(open(f"{run}/gz_pose.csv")) if len(r) >= 9])
    est = np.loadtxt(f"{run}/lio_estimate.csv", delimiter=",", usecols=(0, 1, 2, 3))
    t = est[:, 0]
    error = np.hypot(est[:, 1] - np.interp(t, truth[:, 0], truth[:, 1]), est[:, 2] - np.interp(t, truth[:, 0], truth[:, 2]))
    late = t > t[0] + 10
    accepted = false = 0
    for line in open(f"{run}/ros_drone_nav.log", errors="ignore"):
        if "LIDAR_LOOP_CLOSURE" in line and "outcome=accepted" in line:
            accepted += 1
            stamps = (float(re.search(r" stamp_s=([\d.]+)", line).group(1)),
                      float(re.search(r"matched_stamp_s=([\d.]+)", line).group(1)))
            a, b = (np.array([np.interp(s, truth[:, 0], truth[:, c]) for c in (1, 2, 3)]) for s in stamps)
            false += int(np.linalg.norm(a - b) > 2.0)
    home = np.linalg.norm(truth[-1, 1:3] - truth[0, 1:3])
    print(f"{run.rstrip('/').rsplit('/', 1)[-1]}: estimate error p50 {np.median(error[late]):.2f} p95 "
          f"{np.percentile(error[late], 95):.2f} end {error[-1]:.2f} m; closures {accepted}, false {false}; "
          f"the last pose {home:.2f} m from the start by the truth")

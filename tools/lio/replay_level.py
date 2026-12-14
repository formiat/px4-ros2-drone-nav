#!/usr/bin/env python3
"""replay_level.py GZ_POSE REPLAY_CSV T0 T1 [STEP]: the level a lidar-inertial replay held against the truth over a
window of a flight (specification K70). The body's up axis in the world by the truth's quaternion and by the
replay's roll, pitch and yaw (tools/lio/replay_lio.cpp writes north, east, down); the difference's east and north
parts in degrees, the north part also as the gravity it leaks into the horizontal, the accelerometer bias the
replay holds in the body, the error of the replay's velocity north and the share of scans with a degenerate axis,
a step each. A tunnel that runs north has the turn about its axis in the east part. Host python, numpy.

  python3 tools/lio/replay_level.py log/tools/scm/stage7/ladder3/flights/r5191/gz_pose.csv REPLAY.csv 340 380 4
"""
import csv
import sys

import numpy as np

truth = np.array([[float(v) for v in r[:8]] for r in csv.reader(open(sys.argv[1])) if len(r) >= 9])
rep = np.loadtxt(sys.argv[2], delimiter=",")
t0, t1 = float(sys.argv[3]), float(sys.argv[4])
step = float(sys.argv[5]) if len(sys.argv) > 5 else 4.0
t = rep[:, 0] * 1e-9


def rotation(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def up_of_replay(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    down = np.array([cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp])  # the body's z in north, east, down
    return np.array([-down[1], -down[0], down[2]])  # the body's up in east, north, up


nearest = np.minimum(np.searchsorted(truth[:, 0], t), len(truth) - 1)
true_north = np.interp(t + 0.5, truth[:, 0], truth[:, 2]) - np.interp(t - 0.5, truth[:, 0], truth[:, 2])
print("     t | level east north deg | gravity north m/s^2 | bias x      y      z m/s^2 | velocity north m/s | degenerate")
for start in np.arange(t0, t1, step):
    rows = np.flatnonzero((t >= start) & (t < start + step))
    if not len(rows):
        continue
    d = np.array([up_of_replay(*rep[i, 13:16]) - rotation(*truth[nearest[i], 4:8])[:, 2] for i in rows])
    print(f"{start:6.0f} |      {np.degrees(d[:, 0].mean()):+5.2f} {np.degrees(d[:, 1].mean()):+5.2f}     |"
          f"       {9.81 * d[:, 1].mean():+.3f}        | {rep[rows, 7].mean():+.3f} {rep[rows, 8].mean():+.3f}"
          f" {rep[rows, 9].mean():+.3f}       |       {np.mean(rep[rows, 10] - true_north[rows]):+.2f}        |"
          f"    {rep[rows, 6].mean():.2f}")

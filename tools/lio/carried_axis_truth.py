#!/usr/bin/env python3
"""carried_axis_truth.py RECORD GZ_POSE T0 T1 [STEP]: what the lidar-inertial estimator has to carry an unobserved
axis by, against the truth, over a window of a flight (specification K70): the autopilot's level (the record's
attitude.csv, the estimator's outside level) less the truth's, in degrees east and north; the barometer's change of
height (baro.csv, 12.013 Pa a metre) less the truth's since the window's start; and the body's velocity the rotors'
drag reads (the accelerometer's mean across the rotor axis over 0.104 1/s, no offset taken off) beside the truth's,
a second each. RECORD is what tools/lio/extract_stack_bag.py --inertial writes, GZ_POSE the flight's gz_pose.csv.
Host python, numpy.

  python3 tools/lio/carried_axis_truth.py $DRONE_GAZEBO_HEAVY_DATA_DIR/scm/stage7/records/r5112 \\
      $DRONE_GAZEBO_HEAVY_DATA_DIR/scm/stage7/bags/r5112/gz_pose.csv 380 475 4
"""
import csv
import math
import sys

import numpy as np

rec, gz, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
step = float(sys.argv[5]) if len(sys.argv) > 5 else 4.0
g = np.array([[float(v) for v in r[:8]] for r in csv.reader(open(gz)) if len(r) >= 8])
att = np.loadtxt(f"{rec}/attitude.csv", delimiter=",")
baro = np.loadtxt(f"{rec}/baro.csv", delimiter=",")
imu = np.loadtxt(f"{rec}/imu.csv", delimiter=",")
ta, tb, ti = att[:, 0] * 1e-9, baro[:, 0] * 1e-9, imu[:, 0] * 1e-9


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


datum = None
print("    t | truth y      z     vy | level east north deg | height m | drag reads x     y | truth x     y m/s")
for t in np.arange(t0, t1, step):
    k, k2 = np.searchsorted(g[:, 0], t), np.searchsorted(g[:, 0], t + 1.0)
    a, b = g[min(k, len(g) - 1)], g[min(k2, len(g) - 1)]
    truth = rot(a[4:8])                         # the body, forward-left-up, in the world, east-north-up
    down = rot(att[min(np.searchsorted(ta, t), len(att) - 1), 1:5])[:, 2]   # the body's down in north-east-down
    level_east = math.degrees(-down[1] - truth[0, 2])
    level_north = math.degrees(-down[0] - truth[1, 2])
    m = (tb >= t) & (tb < t + 1.0)
    height = float(np.mean(-baro[m, 1] / 12.013)) if m.any() else float("nan")
    if datum is None:
        datum = (height, a[3])
    mi = (ti >= t) & (ti < t + 1.0)
    read = -imu[mi, 4:6].mean(axis=0) / 0.104 if mi.any() else np.array([float("nan")] * 2)
    v_world = (b[1:4] - a[1:4]) / max(b[0] - a[0], 1e-9)
    v_body = truth.T @ v_world
    print(f"  {t:5.0f} | {a[2]:7.1f} {a[3]:6.1f} {v_world[1]:+6.2f} | {level_east:+9.2f} {level_north:+5.2f}     | "
          f"{(height - datum[0]) - (a[3] - datum[1]):+8.2f} | {read[0]:+12.2f} {read[1]:+5.2f} | {v_body[0]:+7.2f} {-v_body[1]:+5.2f}")

#!/usr/bin/env python3
"""drag_offset_truth.py RECORD GZ_POSE: what offset the lidar-inertial estimator's drag reading needs, by the truth
(specification K70): the accelerometer's mean reading across the rotor axis each second (RECORD/imu.csv of
tools/lio/extract_stack_bag.py --inertial, body forward-right-down) plus K (0.104 1/s) times the truth's body velocity
there (GZ_POSE: the flight's gz_pose.csv, t,x,y,z,qw,qx,qy,qz, the map's frame, the body forward-left-up). Printed by
time (thirty seconds a line: the median speed, the needed offset along the body's x and y, the median tilt) and by
speed, with the line's coefficient fitted and what a quadratic term takes off the residual: an offset that moves with
the time and not with the speed is the accelerometer's bias walking, which no model of the drag reads. Host python
(NumPy), repository root (the goal of 2026-12-07: r5004's stand on a tunnel's axis)."""
import csv, sys
import numpy as np
record, pose = sys.argv[1], sys.argv[2]
K = 0.104
imu = np.loadtxt(f"{record}/imu.csv", delimiter=",")
truth = np.array([[float(v) for v in r[:8]] for r in csv.reader(open(pose)) if r and r[0][:1].isdigit()])
ti = imu[:, 0] * 1e-9
first = np.floor(max(ti[0], truth[0, 0]) + 2.0); last = np.floor(min(ti[-1], truth[-1, 0]) - 2.0)
print(f"DRAG_OFFSET start: seconds {int(last - first)} of {record}")
rows = []
for second in np.arange(first, last):
    a, b = np.searchsorted(ti, [second, second + 1.0])
    i, j = np.searchsorted(truth[:, 0], [second, second + 1.0])
    if b - a < 50 or j - i < 5:
        continue
    velocity = (truth[j, 1:4] - truth[i, 1:4]) / (truth[j, 0] - truth[i, 0])
    w, x, y, z = truth[(i + j) // 2, 4:8]
    rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    body = rotation.T @ velocity
    reading = imu[a:b, 4:6].mean(axis=0)
    rows.append([second, reading[0], reading[1], body[0], -body[1], np.degrees(np.arccos(rotation[2, 2]))])
r = np.array(rows)
need = r[:, 1:3] + K * r[:, 3:5]
speed = np.hypot(r[:, 3], r[:, 4])
print("by time: s, speed m/s (median), needed offset x and y m/s^2 (median), tilt deg (median)")
for start in np.arange(r[0, 0], r[-1, 0], 30.0):
    m = (r[:, 0] >= start) & (r[:, 0] < start + 30.0)
    if m.sum() >= 10:
        print(f"  {start:6.0f} {np.median(speed[m]):5.2f}  {np.median(need[m, 0]):+.4f} {np.median(need[m, 1]):+.4f}  {np.median(r[m, 5]):5.2f}")
print("by speed: m/s, seconds, needed offset x and y m/s^2 (median)")
for low, high in ((0.0, 0.3), (0.3, 1.0), (1.0, 2.0), (2.0, 3.5), (3.5, 5.0), (5.0, 8.0)):
    m = (speed >= low) & (speed < high)
    if m.sum() >= 5:
        print(f"  {low}-{high}: {m.sum():4d}  {np.median(need[m, 0]):+.4f} {np.median(need[m, 1]):+.4f}")
for axis, name in ((0, "x"), (1, "y")):
    v = r[:, 3 + axis]
    line = np.stack([np.ones(len(r)), -v], 1)
    fit, *_ = np.linalg.lstsq(line, r[:, 1 + axis], rcond=None)
    curve = np.stack([np.ones(len(r)), -v, -v * np.abs(v)], 1)
    fit2, *_ = np.linalg.lstsq(curve, r[:, 1 + axis], rcond=None)
    print(f"fit {name}: offset {fit[0]:+.4f} m/s^2, K {fit[1]:.4f} 1/s, residual {(r[:, 1 + axis] - line @ fit).std():.4f} m/s^2; "
          f"with a quadratic term {(r[:, 1 + axis] - curve @ fit2).std():.4f}")
print("DRAG_OFFSET end")

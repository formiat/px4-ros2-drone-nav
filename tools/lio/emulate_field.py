#!/usr/bin/env python3
"""emulate_field.py SOURCE_RECORD TARGET_RECORD OUT_CSV SEED: a record's magnetometer emulated from the truth as
the simulator makes it (specification K133), for a record of tools/lio/record_axis_flight.sh flown before the bag
took the field. The world's field is read off SOURCE_RECORD (its mag.csv turned by its true attitude, the mean)
with the sensor's noise an axis (the readings' scatter about it); OUT_CSV is that field turned into TARGET_RECORD's
body by its true attitude (gz_pose.csv) at the source's rate, with white noise of the measured size drawn by SEED,
in mag.csv's format (stamp_ns and the field of the body forward-right-down), for the replay's mag=. Prints the
field, its dip, the noise and the number of readings. An emulation says what a sensor would have read, it is not
a record of one: emulating SOURCE_RECORD itself and replaying both shows how near it stands."""
import csv, sys
import numpy as np
source, target, out, seed = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
def truth_of(record):
    t = np.array([[float(v) for v in row[:8]] for row in csv.reader(open(f"{record}/gz_pose.csv")) if len(row) >= 9])
    q = t[:, 4:8].copy()
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0: q[i] = -q[i]
    return t[:, 0], q
def rotation(stamps, ts, q):
    Q = np.stack([np.interp(stamps, ts, q[:, k]) for k in range(4)], 1); Q /= np.linalg.norm(Q, axis=1, keepdims=True)
    w, x, y, z = Q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], 1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], 1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1)], 1)
mag = np.loadtxt(f"{source}/mag.csv", delimiter=","); ts, q = truth_of(source)
R = rotation(mag[:, 0] * 1e-9, ts, q); flu = mag[:, 1:4] * np.array([1.0, -1.0, -1.0])
world = np.einsum("nij,nj->ni", R, flu); field = world.mean(0)
noise = (flu - np.einsum("nji,j->ni", R, field)).std(0)
step_ns = int(np.median(np.diff(mag[:, 0])))
ts2, q2 = truth_of(target)
stamps = np.arange(int(mag[0, 0]), int(ts2[-1] * 1e9), step_ns)
R2 = rotation(stamps * 1e-9, ts2, q2)
body = np.einsum("nji,j->ni", R2, field) + np.random.default_rng(seed).normal(0.0, noise, (len(stamps), 3))
with open(out, "w") as f:
    for s, b in zip(stamps, body): f.write("%d,%.9g,%.9g,%.9g\n" % (s, b[0], -b[1], -b[2]))
print(f"world field ENU {field}, dip {np.degrees(np.arctan2(-field[2], np.hypot(field[0], field[1]))):.1f} deg, noise per axis {noise}, step {step_ns/1e6:.1f} ms, {len(stamps)} readings -> {out}")

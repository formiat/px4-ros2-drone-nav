#!/usr/bin/env python3
"""vio_body_velocity.py REPLAY_VIO_CSV OUT_CSV [MINIMUM_TRACKED]: the stereo estimator's velocity of the body as
the lidar-inertial estimator takes an outside source's (specification K129), from a replay of tools/vio/
replay_vio.cpp: for each frame whose tracker holds MINIMUM_TRACKED features or more (20), the estimate's velocity
(north, east, down) turned into the body by the estimate's own attitude, a line stamp_ns,vx,vy,vz (forward,
right, down). tools/lio/replay_lio.cpp reads the file by axisvel=OUT_CSV. Host."""
import csv
import sys

import numpy as np

rows = list(csv.reader(open(sys.argv[1])))[1:]
minimum = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
written = 0
with open(sys.argv[2], "w") as out:
    for row in rows:
        if len(row) < 21 or float(row[18]) < minimum:
            continue
        w, x, y, z = (float(v) for v in row[4:8])
        body_to_ned = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        velocity = body_to_ned.T @ np.array([float(v) for v in row[8:11]])
        out.write("%d,%.5f,%.5f,%.5f\n" % (round(float(row[0]) * 1.0e9), *velocity))
        written += 1
print(f"{sys.argv[2]}: {written} readings of {len(rows)} frames")

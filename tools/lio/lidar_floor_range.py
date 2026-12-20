#!/usr/bin/env python3
"""lidar_floor_range.py RECORD: a stand-in for the rangefinder that looks down, for an axis record made before the
rangefinder was recorded (r5623, r5624): from the record's lidar scans (scans.bin, the body's forward-right-down),
the median range of the returns inside the rangefinder's own cone (0.3436 rad to each side of straight down, from
its place 0.32 m behind and 0.12 m under the body's origin) and its 2.8 m, a line a scan into RECORD/tof_down.csv
(stamp_ns, range_m or nan, returns), marked by RECORD/tof_down.source. A record that has the rangefinder's own
file (tools/lio/record_tof_down.py) is refused. Host, numpy (the goal of 2026-12-18, part 2)."""
import math
import struct
import sys

import numpy as np

import os

record = sys.argv[1]
if os.path.exists(f"{record}/tof_down.csv") and not os.path.exists(f"{record}/tof_down.source"):
    sys.exit(f"{record} holds the rangefinder's own record")
PLACE = np.array([-0.32, 0.0, 0.12], dtype=np.float32)
HALF_ANGLE = 0.3436116964863836
MAXIMUM_M = 2.8
MINIMUM_M = 0.25  # nearer returns are the vehicle's own
lines = 0
with open(f"{record}/scans.bin", "rb") as scans, open(f"{record}/tof_down.csv", "w") as out:
    while True:
        head = scans.read(12)
        if len(head) < 12:
            break
        stamp, count = struct.unpack("<qI", head)
        points = np.frombuffer(scans.read(count * 12), dtype=np.float32).reshape(-1, 3) - PLACE
        distance = np.linalg.norm(points, axis=1)
        inside = (points[:, 2] > 0.0) & (distance > MINIMUM_M) & (distance <= MAXIMUM_M) & \
                 (np.arctan2(np.abs(points[:, 0]), points[:, 2]) <= HALF_ANGLE) & \
                 (np.arctan2(np.abs(points[:, 1]), points[:, 2]) <= HALF_ANGLE)
        returns = int(inside.sum())
        out.write("%d,%.4f,%d\n" % (stamp, float(np.median(distance[inside])) if returns else math.nan, returns))
        lines += 1
open(f"{record}/tof_down.source", "w").write("the lidar's returns inside the rangefinder's cone and range (tools/lio/lidar_floor_range.py)\n")
print(record, lines, "scans")

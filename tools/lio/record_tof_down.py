#!/usr/bin/env python3
"""record_tof_down.py OUT_DIR [WORLD MODEL]: the rangefinder that looks down, recorded over gz-transport while a
flight flies (inside the simulation container): OUT_DIR/tof_down.csv, a line a scan: stamp_ns, the median range of
its returns in metres (nan with none inside the sensor's 2.8 m), the returns' count. The camera block's ROS topic
of it carries nothing on the lidar set (its bridge waits for the relayed topic of the camera sets), so the record
of tools/lio/record_axis_flight.sh takes the sensor's own."""
import math
import os
import struct
import sys
import time

from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.transport13 import Node

out = sys.argv[1]
world = sys.argv[2] if len(sys.argv) > 2 else "final_event_07_collisions"
model = sys.argv[3] if len(sys.argv) > 3 else "x500_lidar_3d_0"
topic = f"/world/{world}/model/{model}/link/stereo_tof_link/sensor/tof_down/scan/points"
os.makedirs(out, exist_ok=True)
record = open(os.path.join(out, "tof_down.csv"), "w")
count = [0]


def scan(message: PointCloudPacked) -> None:
    offsets = {field.name: field.offset for field in message.field}
    ranges = []
    for start in range(0, len(message.data), message.point_step):
        x, y, z = (struct.unpack_from("<f", message.data, start + offsets[name])[0] for name in ("x", "y", "z"))
        distance = math.sqrt(x * x + y * y + z * z)
        if math.isfinite(distance):
            ranges.append(distance)
    ranges.sort()
    stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nsec
    record.write("%d,%.4f,%d\n" % (stamp, ranges[len(ranges) // 2] if ranges else math.nan, len(ranges)))
    record.flush()
    count[0] += 1


node = Node()
print(topic, node.subscribe(PointCloudPacked, topic, scan), flush=True)
while True:
    time.sleep(10)
    print("scans", count[0], flush=True)

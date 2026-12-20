#!/usr/bin/env python3
"""axis_record_vio_view.py RECORD: a view of an axis record (tools/lio/record_axis_flight.sh) that tools/vio/replay_vio.cpp
reads, in RECORD/vio: frames.csv with the pair's rows alone (the replay takes any other side for the right one),
left.bin and right.bin as links, imu_px4.csv (stamp_s,gx,gy,gz,ax,ay,az: the record's imu.csv, the autopilot's IMU
in the body's forward-right-down, its stamps in seconds) and truth.csv (the flight's gz_pose.csv with a header).
Then, inside the container: log/tools/vio/replay_vio RECORD/vio tag=NAME (tools/vio/build_replay_src.sh). Host
(the goal of 2026-12-18, part 2: the stereo pair as a source of an unobserved axis)."""
import csv
import os
import sys

record = sys.argv[1]
view = os.path.join(record, "vio")
os.makedirs(view, exist_ok=True)
with open(os.path.join(record, "frames.csv")) as source, open(os.path.join(view, "frames.csv"), "w") as out:
    out.write(source.readline())
    kept = 0
    for line in source:
        if line.startswith(("left,", "right,")):
            out.write(line)
            kept += 1
for side in ("left", "right"):
    link = os.path.join(view, f"{side}.bin")
    if not os.path.lexists(link):
        os.symlink(f"../{side}.bin", link)
with open(os.path.join(record, "imu.csv")) as source, open(os.path.join(view, "imu_px4.csv"), "w") as out:
    out.write("stamp_s,gx,gy,gz,ax,ay,az\n")
    samples = 0
    for line in source:
        fields = line.strip().split(",")
        out.write("%.6f,%s\n" % (int(fields[0]) * 1.0e-9, ",".join(fields[1:7])))
        samples += 1
with open(os.path.join(record, "gz_pose.csv")) as source, open(os.path.join(view, "truth.csv"), "w") as out:
    out.write("stamp_s,x,y,z,qw,qx,qy,qz\n")
    poses = 0
    for row in csv.reader(source):
        if len(row) >= 8:
            out.write(",".join(row[:8]) + "\n")
            poses += 1
print(f"{view}: {kept} frame rows, {samples} IMU samples, {poses} poses")

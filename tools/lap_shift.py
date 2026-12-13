#!/usr/bin/env python3
"""lap_shift.py TRUTH_CSV LAP_STARTS ESTIMATE...: how far each lap of a patrol lays a place from where an earlier
lap laid it (specification K116).

The obstacle memory holds a surface where the published estimate stood against the truth when the surface was seen:
the estimate minus the truth is the offset a pass lays a place with. For every sample of a later lap, that offset less
the mean offset of the earlier lap's samples in the same metre of true space (a cell of 1 m). A shift of half a voxel
of the memory (0.125 m) lays a wall's cells a second time beside the first.

TRUTH_CSV is the flight's gz_pose.csv. LAP_STARTS are simulation seconds, comma separated: every lap's start and the
last lap's end (tools/patrol_laps.py prints them). An ESTIMATE is either the lidar-inertial replay's CSV
(tools/lio/replay_lio.cpp: stamp_ns, north, east, down from the start, healthy; laid on the truth by the start, and
the hop of the frame's target between accepted closures under 15 s apart is printed from the .closures file beside
it), a planner's track (mppi_track.jsonl of a flight: the pose the planner flew by; samples at 1.5 m/s of true
speed or more are left out, the track's pose being some 60 ms old) or a bag's directory (the estimator's published
pose in a flight's stack_bag or in the replay_bag of tools/replay_stack.sh, read with rosbag2_py: run in the dev
container; the same samples left out). A stack replay's own planner track is no estimate of the replay: its planner
reads the pose the flight's autopilot recorded.

Per pair of laps: samples compared, the shift's median / 95th percentile in three dimensions and in the horizontal,
and the share of samples at 0.125 m or more; then the estimate's horizontal error against the truth over the laps.
"""
import csv
import json
import math
import os
import re
import sys

import numpy as np


POSE_TOPICS = ("/drone_city_nav/visual_inertial_odometry/pose", "/drone_city_nav/lidar_inertial_odometry/pose")


def bag_poses(path):
    """The estimator's published poses of a bag: stamps in seconds and positions."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    types = {entry.name: get_message(entry.type) for entry in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic for topic in POSE_TOPICS if topic in types]))
    stamps, positions = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        message = deserialize_message(data, types[topic])
        stamps.append(message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)
        positions.append([message.pose.position.x, message.pose.position.y, message.pose.position.z])
    order = np.argsort(stamps, kind="stable")
    return np.array(stamps)[order], np.array(positions)[order]


def main():
    truth = np.array(sorted([float(v) for v in row[:4]] for row in csv.reader(open(sys.argv[1]))
                            if row and row[0][0].isdigit() and len(row) >= 9))
    laps = [float(v) for v in sys.argv[2].split(",")]
    for path in sys.argv[3:]:
        track = path.endswith(".jsonl") or os.path.isdir(path)
        if os.path.isdir(path):
            t, estimate = bag_poses(path)
        elif track:
            rows = [json.loads(line) for line in open(path)]
            t = np.array([row["stamp_ns"] / 1e9 for row in rows])
            estimate = np.array([row["p"] for row in rows])
            # The planner's pose is the vehicle's body; the truth is the model's origin 0.24 m under it.
            estimate[:, 2] -= 0.24
        else:
            replay = np.loadtxt(path, delimiter=",", usecols=(0, 1, 2, 3, 4))
            replay = replay[replay[:, 4] == 1]
            t = replay[:, 0] * 1e-9
            start = truth[0]
            estimate = np.stack([replay[:, 2] + start[1], replay[:, 1] + start[2], -replay[:, 3] + start[3]], axis=1)
        keep = np.concatenate([[True], np.diff(t) > 0])
        t, estimate = t[keep], estimate[keep]
        true = np.stack([np.interp(t, truth[:, 0], truth[:, k]) for k in (1, 2, 3)], axis=1)
        used = np.ones(len(t), dtype=bool)
        if track:
            ahead = np.stack([np.interp(t + 0.5, truth[:, 0], truth[:, k]) for k in (1, 2, 3)], axis=1)
            used = np.linalg.norm(ahead - true, axis=1) / 0.5 < 1.5
        offset = estimate - true
        out = ["/".join(path.split("/")[-4:-2]) if track else path.split("/")[-1]]
        for earlier in range(len(laps) - 1):
            for later in range(earlier + 1, len(laps) - 1):
                cells = {}
                for i in np.where((t >= laps[earlier]) & (t < laps[earlier + 1]) & used)[0]:
                    cell = cells.setdefault(tuple(int(math.floor(v)) for v in true[i]), [np.zeros(3), 0])
                    cell[0] += offset[i]
                    cell[1] += 1
                shift, horizontal = [], []
                for i in np.where((t >= laps[later]) & (t < laps[later + 1]) & used)[0]:
                    cell = cells.get(tuple(int(math.floor(v)) for v in true[i]))
                    if cell:
                        moved = offset[i] - cell[0] / cell[1]
                        shift.append(np.linalg.norm(moved))
                        horizontal.append(math.hypot(moved[0], moved[1]))
                if shift:
                    shift, horizontal = np.array(shift), np.array(horizontal)
                    out.append(f"lap {later + 1} from {earlier + 1}: n {len(shift)} "
                               f"3d {np.median(shift):.2f}/{np.percentile(shift, 95):.2f} "
                               f"horizontal {np.median(horizontal):.2f}/{np.percentile(horizontal, 95):.2f} "
                               f"share {np.mean(shift >= 0.125):.2f}")
        inside = (t >= laps[0]) & (t < laps[-1])
        error = np.hypot(offset[inside, 0], offset[inside, 1])
        out.append(f"error horizontal p50 {np.median(error):.2f} p95 {np.percentile(error, 95):.2f} most {error.max():.2f}")
        targets = []
        if not track:
            try:
                for line in open(path + ".closures"):
                    found = re.search(r"stamp_s=([\d.]+) outcome=accepted .*target=\(([-\d.,]+)\)", line)
                    if found:
                        targets.append([float(found.group(1))] + [float(v) for v in found.group(2).split(",")])
            except FileNotFoundError:
                pass
        if len(targets) > 2:
            targets = np.array(targets)
            hop = np.linalg.norm(np.diff(targets[:, 1:4], axis=0), axis=1)[np.diff(targets[:, 0]) < 15]
            out.append(f"closures {len(targets)} target hop p50 {np.median(hop):.3f} p95 {np.percentile(hop, 95):.3f} "
                       f"most {hop.max():.3f}, over 0.1 m {int((hop > 0.1).sum())}")
        print(" | ".join(out))


if __name__ == "__main__":
    main()

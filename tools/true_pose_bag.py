#!/usr/bin/env python3
"""true_pose_bag.py BAG_DIR GZ_POSE SCENARIO_JSON OUT_BAG_DIR: a copy of a flight's stack bag in which the autopilot's local
position and attitude are the truth's (specification K18's question of where the obstacle memory's surfaces lie:
the goal of 2026-12-18, part 3). A replay of the copy (tools/replay_memory.sh) lays the memory from the flight's
own scans by the true pose: what the voxel grid and the sensor do to a surface with the estimate's error taken
out, to read beside the replay of the bag as it is.

The obstacle memory lays a scan by the autopilot's pose at the scan's time (/fmu/out/vehicle_local_position_v1,
/fmu/out/vehicle_attitude). Each message of those two is rewritten at its own sample time: the position, the
velocity and the heading from GZ_POSE (the flight's gz_pose.csv: t, x east, y north, z up, the attitude's
quaternion w x y z of the body forward-left-up in the world), the attitude turned into the autopilot's
(forward-right-down in north-east-down). The autopilot's local origin is the scenario's start
(SCENARIO_JSON's vehicle.map_start_m, the flight's point_to_point_scenario_path), and the body's origin stands
0.24 m over the simulator's model origin (base_link over the model's feet, as tools/body_truth_clearance.py has
it). Every other message is copied as it is. Printed: the recorded position's distance from the truth over the
flight (the estimate's error the copy leaves out) at the median and the 95th percentile, by axis at the median,
and the messages rewritten. Inside the container (rosbag2_py, px4_msgs)."""
import csv
import json
import sys

import numpy as np
import rosbag2_py
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from rclpy.serialization import deserialize_message, serialize_message

POSITION = "/fmu/out/vehicle_local_position_v1"
ATTITUDE = "/fmu/out/vehicle_attitude"
ENU_TO_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
FRD_TO_FLU = np.diag([1.0, -1.0, -1.0])
BASE_LINK_OVER_MODEL_M = 0.24


def rotation(w: float, x: float, y: float, z: float) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quaternion(m: np.ndarray) -> tuple[float, float, float, float]:
    w = 0.5 * np.sqrt(max(0.0, 1.0 + m[0, 0] + m[1, 1] + m[2, 2]))
    x = 0.5 * np.sqrt(max(0.0, 1.0 + m[0, 0] - m[1, 1] - m[2, 2]))
    y = 0.5 * np.sqrt(max(0.0, 1.0 - m[0, 0] + m[1, 1] - m[2, 2]))
    z = 0.5 * np.sqrt(max(0.0, 1.0 - m[0, 0] - m[1, 1] + m[2, 2]))
    x = np.copysign(x, m[2, 1] - m[1, 2])
    y = np.copysign(y, m[0, 2] - m[2, 0])
    z = np.copysign(z, m[1, 0] - m[0, 1])
    return float(w), float(x), float(y), float(z)


def main() -> int:
    if len(sys.argv) != 5:
        print(__doc__)
        return 2
    source, pose_path, scenario_path, target = sys.argv[1:5]
    start = json.load(open(scenario_path))["vehicle"]["map_start_m"]
    truth = np.array([[float(v) for v in row[:8]] for row in csv.reader(open(pose_path)) if len(row) >= 8])

    def true_ned(t: float) -> np.ndarray:
        """The body's origin north, east and down of the autopilot's local origin, by the truth."""
        return np.array([np.interp(t, truth[:, 0], truth[:, 2]) - start[1],
                         np.interp(t, truth[:, 0], truth[:, 1]) - start[0],
                         start[2] - np.interp(t, truth[:, 0], truth[:, 3]) - BASE_LINK_OVER_MODEL_M])

    def true_attitude(t: float) -> np.ndarray:
        row = truth[min(int(np.searchsorted(truth[:, 0], t)), len(truth) - 1)]
        return ENU_TO_NED @ rotation(*row[4:8]) @ FRD_TO_FLU

    def reader() -> rosbag2_py.SequentialReader:
        opened = rosbag2_py.SequentialReader()
        opened.open(rosbag2_py.StorageOptions(uri=source, storage_id="mcap"),
                    rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                                output_serialization_format="cdr"))
        return opened

    # What the copy leaves out: the recorded position against the truth.
    first = reader()
    first.set_filter(rosbag2_py.StorageFilter(topics=[POSITION]))
    errors = []
    while first.has_next():
        _, data, _ = first.read_next()
        message = deserialize_message(data, VehicleLocalPosition)
        errors.append(np.array([message.x, message.y, message.z]) - true_ned(message.timestamp_sample * 1.0e-6))
    errors = np.array(errors)
    error = np.linalg.norm(errors, axis=1)
    print(f"the recorded position {np.median(error):.2f} m from the truth at the median, "
          f"{np.percentile(error, 95):.2f} at the 95th percentile, {error.max():.2f} at the most; north, east, "
          f"down at the median {np.median(errors[:, 0]):+.2f} {np.median(errors[:, 1]):+.2f} "
          f"{np.median(errors[:, 2]):+.2f} m", flush=True)

    opened = reader()
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=target, storage_id="mcap", storage_preset_profile="zstd_fast"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    for topic in opened.get_all_topics_and_types():
        writer.create_topic(topic)
    rewritten = {POSITION: 0, ATTITUDE: 0}
    copied = 0
    while opened.has_next():
        topic, data, stamp = opened.read_next()
        if topic == POSITION:
            message = deserialize_message(data, VehicleLocalPosition)
            t = message.timestamp_sample * 1.0e-6
            place = true_ned(t)
            velocity = (true_ned(t + 0.05) - true_ned(t - 0.05)) / 0.1
            body = true_attitude(t)
            message.x, message.y, message.z = (float(v) for v in place)
            message.vx, message.vy, message.vz = (float(v) for v in velocity)
            message.heading = float(np.arctan2(body[1, 0], body[0, 0]))
            data = serialize_message(message)
            rewritten[topic] += 1
        elif topic == ATTITUDE:
            message = deserialize_message(data, VehicleAttitude)
            message.q = [float(v) for v in quaternion(true_attitude(message.timestamp_sample * 1.0e-6))]
            data = serialize_message(message)
            rewritten[topic] += 1
        else:
            copied += 1
        writer.write(topic, data, stamp)
    del writer
    print(f"rewritten: {rewritten[POSITION]} positions, {rewritten[ATTITUDE]} attitudes; copied {copied} messages")
    return 0


if __name__ == "__main__":
    sys.exit(main())

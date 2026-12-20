#!/usr/bin/env python3
"""axis_source_double.py SECONDS: the stack round the lidar-inertial estimator's node, played by one process, for
test_axis_source.py (specification K129).

It stands where the autopilot's IMU, the 3D lidar and the stereo estimator stand, on the wall clock: the IMU of a
vehicle at rest at 100 Hz, the scan of a straight corridor with no end in sight ten times a second (60 m of two
walls, a floor and a ceiling round the vehicle: its axis is one the scans do not observe), and the stereo
estimator's velocity of the body, none, beside each scan. Ends after SECONDS."""
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from px4_msgs.msg import SensorCombined
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


def corridor() -> bytes:
    """The corridor in the lidar's frame (forward, left, up), a point every quarter of a metre."""
    points = []
    for along in np.arange(-30.0, 30.01, 0.25):
        for height in np.arange(-2.0, 2.01, 0.25):
            points.append((along, 3.0, height))
            points.append((along, -3.0, height))
        for across in np.arange(-3.0, 3.01, 0.25):
            points.append((along, across, -2.0))
            points.append((along, across, 2.0))
    return np.asarray(points, dtype=np.float32).tobytes()


def main() -> None:
    seconds = float(sys.argv[1])
    rclpy.init()
    node = rclpy.create_node("axis_source_double")
    px4 = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=100, reliability=QoSReliabilityPolicy.BEST_EFFORT)
    imu = node.create_publisher(SensorCombined, "/fmu/out/sensor_combined", px4)
    scans = node.create_publisher(PointCloud2, "/lidar_3d/points", qos_profile_sensor_data)
    velocity = node.create_publisher(TwistStamped, "/axis_source_test/body_velocity", 10)
    cloud = PointCloud2()
    cloud.header.frame_id = "lidar"
    cloud.fields = [PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
                    for index, name in enumerate("xyz")]
    cloud.point_step = 12
    cloud.data = corridor()
    cloud.height = 1
    cloud.width = len(cloud.data) // 12
    cloud.row_step = len(cloud.data)
    cloud.is_dense = True
    started = time.monotonic()
    tick = 0
    while rclpy.ok() and time.monotonic() - started < seconds:
        now = node.get_clock().now()
        sample = SensorCombined()
        sample.timestamp = now.nanoseconds // 1000
        sample.gyro_rad = [0.0, 0.0, 0.0]
        sample.accelerometer_m_s2 = [0.0, 0.0, -9.80665]
        imu.publish(sample)
        if tick % 10 == 5:
            # A scan stamped a moment before the IMU sample that follows it.
            cloud.header.stamp = now.to_msg()
            scans.publish(cloud)
            twist = TwistStamped()
            twist.header.stamp = now.to_msg()
            velocity.publish(twist)
        tick += 1
        time.sleep(max(0.0, started + 0.01 * tick - time.monotonic()))
    print("END", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

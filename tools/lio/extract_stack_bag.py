#!/usr/bin/env python3
"""extract_stack_bag.py MCAP_FILE OUT_DIR [--inertial|--stereo]: the lidar scans of a flight's stack bag
(RECORD_STACK_BAG=true, zstd chunks, which tools/lio/extract_bag.py does not open) as scans.bin of a record of
tools/lio/extract_bag.py: repeated [int64 stamp_ns][uint32 n][n*3 float32], the points in the body frame
(forward-right-down, the lidar's extrinsic applied). With --stereo, the camera set's depth instead
(`/stereo_depth/points`, which a replay records: `tools/replay_stack.sh DIR RATE /stereo_depth/points`), the
left camera's extrinsic applied (drone_city_nav/config/sensor_extrinsics.yaml). With --inertial, instead of the scans, the record's other
files, as tools/lio/extract_bag.py writes them and tools/lio/replay_lio.cpp reads them: imu.csv
(stamp_ns,gx,gy,gz,ax,ay,az: the IMU the lidar-inertial estimator read in the flight, the relayed stream of the
simulation's faults when the bag carries it, PX4's own otherwise; the stamps PX4's, the simulation's clock with
UXRCE_DDS_SYNCT=0), attitude.csv (stamp_ns,qw,qx,qy,qz: the autopilot's vehicle_attitude, body FRD to NED) and
baro.csv (stamp_ns,pressure_pa). Read with the mcap library and its ROS 2 decoder (host:
$DRONE_GAZEBO_HEAVY_DATA_DIR/tools/bagpy/bin/python -I); logs the messages done every thousand scans or hundred thousand samples."""
import os
import struct
import sys
import time

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

path, out = sys.argv[1], sys.argv[2]
inertial = "--inertial" in sys.argv[3:]
stereo = "--stereo" in sys.argv[3:]
os.makedirs(out, exist_ok=True)
topic = "/stereo_depth/points" if stereo else "/lidar_3d/points"
t_body = np.array([0.32, -0.10, -0.02] if stereo else [0.12, 0.0, -0.315], dtype=np.float32)
started = time.time()
count = 0
if inertial:
    with open(path, "rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        topics = {channel.topic for channel in reader.get_summary().channels.values()}
    imu_topic = "/fmu/out/sensor_combined/relayed" if "/fmu/out/sensor_combined/relayed" in topics else "/fmu/out/sensor_combined"
    print(f"start {time.strftime('%F %T')} {path}: the IMU from {imu_topic}", flush=True)
    with open(path, "rb") as stream, open(os.path.join(out, "imu.csv"), "w") as imu, \
            open(os.path.join(out, "attitude.csv"), "w") as attitude, open(os.path.join(out, "baro.csv"), "w") as baro:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        for _, channel, _, m in reader.iter_decoded_messages(
                topics=[imu_topic, "/fmu/out/vehicle_attitude", "/barometer/air_pressure"]):
            if channel.topic == imu_topic:
                imu.write("%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n" % (m.timestamp * 1000, *m.gyro_rad, *m.accelerometer_m_s2))
                count += 1
                if count % 100000 == 0:
                    print(f"  done {count} IMU samples, elapsed {time.time() - started:.0f} s", flush=True)
            elif channel.topic == "/fmu/out/vehicle_attitude":
                attitude.write("%d,%.7f,%.7f,%.7f,%.7f\n" % (m.timestamp_sample * 1000, *m.q))
            else:
                baro.write("%d,%.4f\n" % (m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec, m.fluid_pressure))
    print(f"end {time.strftime('%F %T')}: {count} IMU samples, elapsed {time.time() - started:.0f} s", flush=True)
    sys.exit(0)
with open(path, "rb") as stream, open(os.path.join(out, "scans.bin"), "wb") as scans:
    reader = make_reader(stream, decoder_factories=[DecoderFactory()])
    total = next((c.message_count for c in [reader.get_summary().statistics] if c), 0)
    print(f"start {time.strftime('%F %T')} {path}: {total} messages in the bag", flush=True)
    for _, _, _, m in reader.iter_decoded_messages(topics=[topic]):
        offsets = {f.name: f.offset for f in m.fields}
        raw = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)
        xyz = np.stack([raw[:, offsets[k]:offsets[k] + 4].copy().view(np.float32)[:, 0] for k in ("x", "y", "z")], 1)
        body = np.stack([xyz[:, 0], -xyz[:, 1], -xyz[:, 2]], 1) + t_body
        body = body[np.isfinite(body).all(1)].astype(np.float32)
        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        scans.write(struct.pack("<qI", stamp, len(body)))
        scans.write(body.tobytes())
        count += 1
        if count % 1000 == 0:
            print(f"  done {count} scans, elapsed {time.time() - started:.0f} s", flush=True)
print(f"end {time.strftime('%F %T')}: {count} scans, elapsed {time.time() - started:.0f} s", flush=True)

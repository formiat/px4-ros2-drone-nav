#!/usr/bin/env bash
# record_axis_flight.sh RUN [NAME=value...]: one flight of the finals world to its goal on the lidar set (the lidar
# for the obstacles and the lidar-inertial estimate, as the group finals-lidar) with the camera block mounted for
# the record alone (NAVIGATION_SENSOR_PROFILE=lidar CAMERA_PROFILE=stereo_tof), through tools/fly_until_valid.sh
# (one attempt), at a real-time factor of 0.35: with the whole block and the 3D lidar the finals world renders at
# about 0.4 on the development host (r5622 was stopped at 0.42 against the 0.8 asked). Recorded inside the
# simulation container from its start to the flight's end: a rosbag of the lidar's scans, the autopilot's IMU,
# attitude and timesync, the barometer, the magnetometer as the camera block's node relays it and the stereo
# estimator's velocity of the body as the flight published it (specification K133, K129); every frame of the stereo pair and of the camera that looks down
# (tools/vio/record_frames.cpp, built by tools/vio/build_recorder.sh); the rangefinder that looks down
# (tools/lio/record_tof_down.py).
# The record is RUN's directory under aos/part2/records of the host's heavy data directory
# (DRONE_GAZEBO_HEAVY_DATA_DIR; a .keep in it, a link to it from log/tools/aos/part2/records/RUN): bag/, left.bin,
# right.bin, evaluation_down.bin, frames.csv, tof_down.csv, the flight's gz_pose.csv and, after the flight, the estimator's
# record (tools/lio/extract_bag.py: scans.bin, imu.csv, attitude.csv, baro.csv, mag.csv, axis_velocity.csv). Each NAME=value after RUN is set
# for the flight (a scenario's goal). The goal of 2026-12-18, part 2: the records that carry the three sources of
# an axis the scans do not observe.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/../.." || exit 2
heavy=${DRONE_GAZEBO_HEAVY_DATA_DIR:?the heavy data directory of the host, where the record goes}
run=$1; shift
record=aos/part2/records/$run
logs=log/tools/aos/part2/records
[ -x log/tools/vio/record_frames ] || { echo "build the recorder first: tools/vio/build_recorder.sh, inside the container" >&2; exit 2; }
mkdir -p "$heavy/$record" "$logs"
touch "$heavy/$record/.keep"
ln -sfn "$heavy/$record" "$logs/$run"
before=$(docker ps -q | sort)
env TARGET=sim-finals-point-to-point-headless REAL_TIME_FACTOR=0.35 NAVIGATION_SENSOR_PROFILE=lidar \
  CAMERA_PROFILE=stereo_tof DATASETS_DIR="$heavy" "$@" \
  tools/fly_until_valid.sh "${run#r}" 1 > "$logs/${run}_series.log" 2>&1 &
series=$!
c=""; for _ in $(seq 1 900); do sleep 1; c=$(docker ps --format '{{.ID}}' | sort | comm -13 <(echo "$before") - | head -1); [ -n "$c" ] && break; done
if [ -z "$c" ]; then echo "no simulation container appeared for $run" >&2; wait "$series"; exit 1; fi
docker exec "$c" bash -lc "source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; sleep 25; exec ros2 bag record -s mcap --max-cache-size 268435456 -o /datasets/$record/bag /lidar_3d/points /fmu/out/sensor_combined /fmu/out/timesync_status /fmu/out/vehicle_attitude /barometer/air_pressure /magnetometer/magnetic_field /drone_city_nav/visual_inertial_odometry/body_velocity" > "$logs/${run}_bag.log" 2>&1 &
docker exec "$c" bash -lc "sleep 25; exec /workspace/log/tools/vio/record_frames /datasets/$record final_event_07_collisions x500_lidar_3d_0 18 evaluation_down" > "$logs/${run}_frames.log" 2>&1 &
docker exec "$c" bash -lc "sleep 25; exec python3 /workspace/tools/lio/record_tof_down.py /datasets/$record" > "$logs/${run}_tof.log" 2>&1 &
wait "$series"
./scripts/stop_sim.sh > /dev/null 2>&1
python3 tools/vio/trim_record.py "$heavy/$record" >> "$logs/${run}_frames.log" 2>&1
cp "log/runs/$run/gz_pose.csv" "$heavy/$record/" 2>> "$logs/${run}_bag.log"
bag=$(find "$heavy/$record/bag" -name '*.mcap' 2>/dev/null | head -1)
DATASETS_DIR="$heavy" ./scripts/container_run.sh bash -lc "source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; python3 /workspace/tools/lio/extract_bag.py /datasets/$record/bag/$(basename "$bag") /datasets/$record" >> "$logs/${run}_bag.log" 2>&1
echo "RECORDED $run: $(grep -m1 "^$run " log/tools/fly_until_valid.txt)" | tee -a "$logs/${run}_bag.log"

#!/usr/bin/env bash
# flight_without_gpu.sh RUN [FACTOR]: a short Urban flight on the lidar set in the dev image with no GPU, the simulator
# rendering in software and the MPPI on its CPU engine at 256 rollouts, to a goal 12 m from the start (a point of a
# kept flight's true path): the flight of CI's flight job (roadmap item 46), and the same on the workstation, where
# CPUSET=0-3 confines it to a runner's four CPUs. FACTOR is the simulation's rate, 0.2 unless given. GOALS gives
# other goals ("x,y,z;x,y,z": a second goal flies the goal's capture, its acknowledgement and the next leg, which no
# replay of a record executes). The flight is
# judged by R1 and R2 alone, the lines of the mission check that say them: no crash and no collision, the mission
# complete, the true position at the goal's acknowledgement within its capture radius, the vehicle landed and
# disarmed. The other lines are a full flight's (R3's floor, a scan with a miss, which the place by the start gives
# none) and are printed, not judged. It accepts nothing: the acceptance stays on the workstation's GPU.
# A flight the mission check calls void (specification A15 and A18: the simulated autopilot left, lost its IMU
# stream, or lost its level on the pad before the stack gave it anything, which a host short of CPU does to it) is
# no verdict on the stack: the script says FLIGHT VOID and returns 2, and CI's job flies once more.
# The flight's output goes to log/tools/run_RUN.log, its records to log/runs/RUN/.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.."
run=$1; factor=${2:-0.2}
# One flight a checkout, between two cleanups, as scripts/run_sim_wrapped.sh flies.
. scripts/flight_lock_runtime.sh
./scripts/prune_sim_logs.sh
./scripts/cleanup_sim_processes.sh
trap './scripts/cleanup_sim_processes.sh || true' EXIT
cpus=(); [[ -n "${CPUSET:-}" ]] && cpus=(--cpuset-cpus "$CPUSET")
mkdir -p log/tools
# The window is 120 s of simulation: the flight and its landing take 30.
docker run --rm --user "$(id -u):$(id -g)" --env HOME=/tmp --shm-size 8g "${cpus[@]}" \
  --env FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/docker/fastdds_profiles.xml \
  --env DRONE_GAZEBO_FLIGHT_LOCK_HELD=1 --env DRONE_GAZEBO_RUN_ID="$run" \
  --env CAMERA_PROFILE=none --env NAVIGATION_SENSOR_PROFILE=lidar \
  --env IMPERFECTIONS=nominal --env IMPERFECTION_SEED="${run#r}" \
  --env MPPI_ENGINE=cpu --env MPPI_ROLLOUTS=256 --env REAL_TIME_FACTOR="$factor" --env SMOKE_DURATION_S=120 \
  --env "MISSION_GOALS_XYZ_M=${GOALS:-10.012,27.595,12.398}" \
  --env OBSERVED_3D_ROUTE_VOLUME_BOUNDS_M=3,20,6,8,32,16 --env RAW_SNAPSHOT_BOUNDS_M=3,20,6,8,32,16 \
  --volume "$(pwd):/workspace" --workdir /workspace "${IMAGE:-drone-gazebo-dev-rust:latest}" bash -c '
  export PATH=/usr/local/cuda/bin:$PATH LD_LIBRARY_PATH=/usr/local/cuda/lib64 &&
  git config --global --add safe.directory /workspace &&
  source /opt/ros/jazzy/setup.bash && source /opt/px4_msgs_ws/install/setup.bash &&
  source /opt/ros_rust/local_setup.bash && make sim-urban-point-to-point-headless' > "log/tools/run_$run.log" 2>&1
grep -E '^(OK|FAIL|NOTE|VOID): ' "log/tools/run_$run.log"
if grep -q '^VOID: ' "log/tools/run_$run.log"; then
  echo "FLIGHT VOID"
  exit 2
fi
verdict=0
for line in 'OK: no crash was reported' 'OK: no vehicle collided with a static world obstacle' \
            'OK: mission monitor verifies complete flight' 'OK: point-to-point mission completes every waypoint' \
            'OK: the true position is [0-9.]+ m from the goal at its acknowledgement' \
            'OK: the vehicle landed and disarmed at the mission.s end'; do
  grep -qE "^$line" "log/tools/run_$run.log" || { echo "FLIGHT FAIL: no line '$line'"; verdict=1; }
done
[[ "$verdict" -eq 0 ]] && echo "FLIGHT PASS"
exit "$verdict"

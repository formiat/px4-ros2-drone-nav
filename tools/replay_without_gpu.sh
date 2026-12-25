#!/usr/bin/env bash
# replay_without_gpu.sh DIR [RATE]: tools/replay_stack.sh's replay of a kept record (a directory with the stack's bag
# and the flight's ros_launch_args.txt, such as log/tools/replay/regression/RUN) in the dev image with no GPU, the
# MPPI on its CPU engine: the replay step of CI's x86-64 job (roadmap item 46; the runners have no GPU), and the same
# on the workstation. CPUSET=0-3 confines it to those CPUs, a runner's four; IMAGE names the image, the dev image with
# its Rust layer unless given. The outputs and the verdict are replay_stack.sh's: log/tools/replay/RUN/stack/, REPLAY
# PASS or FAIL on compare.txt's last line, and the exit status.
set -eu
cd "$(dirname "${BASH_SOURCE[0]}")/.."
dir=${1%/}; rate=${2:-}
[[ -d "$dir/stack_bag" ]] || { echo "no stack bag in $dir"; exit 1; }
run=$(basename "$dir"); real=$(realpath "$dir")
mkdir -p "log/tools/replay/$run/stack"
# A record kept outside the repository is mounted beside it, as replay_stack.sh does.
mounts=(--volume "$(pwd):/workspace"); inner="/workspace/$dir"
if [[ "$real" != "$(pwd)/"* ]]; then mounts+=(--volume "${real%/*}:/datasets"); inner="/datasets/${real##*/}"; fi
cpus=(); [[ -n "${CPUSET:-}" ]] && cpus=(--cpuset-cpus "$CPUSET")
# The middleware's shared memory needs more than the 64 MB a container is given (docker/fastdds_profiles.xml).
exec docker run --rm --user "$(id -u):$(id -g)" --env HOME=/tmp --env MPPI_ENGINE=cpu \
  --env FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/docker/fastdds_profiles.xml --shm-size 8g \
  "${cpus[@]}" "${mounts[@]}" --workdir /workspace "${IMAGE:-drone-gazebo-dev-rust:latest}" bash -c "
  export PATH=/usr/local/cuda/bin:\$PATH LD_LIBRARY_PATH=/usr/local/cuda/lib64 &&
  source /opt/ros/jazzy/setup.bash && source /opt/px4_msgs_ws/install/setup.bash &&
  source /opt/ros_rust/local_setup.bash && source /workspace/install/setup.bash &&
  exec bash /workspace/tools/replay_stack.sh --inner $run $inner '$rate'"

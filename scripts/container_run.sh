#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
user_uid="$(id -u)"
user_gid="$(id -g)"
container_home="/tmp/drone-gazebo-home-${user_uid}"
container_runtime="/tmp/drone-gazebo-runtime-${user_uid}"
container_xauthority="/tmp/drone-gazebo-xauthority-${user_uid}"
# The dev image with its Rust layer (docker/Dockerfile.rust, scripts/build_dev_rust_image.sh).
image_name="${DRONE_GAZEBO_DEV_IMAGE:-drone-gazebo-dev-rust:latest}"

# A flight asked for by its make target takes the checkout's lock here, before
# the container exists: inside it the target builds and prepares the world
# before the flight script could refuse (seen under r4049).
if [[ "${1:-}" == "make" && "${2:-}" == sim-* ]]; then
  # shellcheck source=flight_lock_runtime.sh
  source "${repo_root}/scripts/flight_lock_runtime.sh"
fi

group_args=()
if getent group render >/dev/null; then
  group_args+=(--group-add "$(getent group render | cut -d: -f3)")
fi
if getent group video >/dev/null; then
  group_args+=(--group-add "$(getent group video | cut -d: -f3)")
fi

if ! command -v nvidia-smi >/dev/null 2>&1 ||
    ! docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q '"nvidia"'; then
  echo "NVIDIA container runtime is required but unavailable." >&2
  exit 2
fi
gpu_args=(--gpus all)
# Roadmap item 28 way B: Vulkan compute in the container. The toolkit injects
# the driver's libraries (libGLX_nvidia) with the GPU; the capabilities ask
# for the graphics ones too, and the loader's ICD file, which the toolkit
# does not carry, is the host's, mounted read-only where the loader looks.
env_args_vulkan=(--env NVIDIA_DRIVER_CAPABILITIES=all)
vulkan_icd_args=()
if [[ -r /usr/share/vulkan/icd.d/nvidia_icd.json ]]; then
  vulkan_icd_args=(--volume /usr/share/vulkan/icd.d/nvidia_icd.json:/usr/share/vulkan/icd.d/nvidia_icd.json:ro)
fi
# The flight's core set (specification A4): the whole container, simulator and
# onboard nodes alike, confined to these CPUs, the rest of the host left to
# its owner. Empty: the container runs on every CPU, as before.
cpuset_args=()
if [[ -n "${FLIGHT_CPUSET:-}" ]]; then
  cpuset_args=(--cpuset-cpus "${FLIGHT_CPUSET}")
fi

# An explicit build yields the CPU to the desktop: its container goes to the
# host's background.slice (CPUWeight=30 in /etc/systemd/system; without that
# file a slice of the usual weight). A flight keeps the usual weight.
cgroup_args=()
if [[ "$*" =~ (make\ build|colcon\ build|g\+\+\ ) && "$*" != *"make sim-"* ]]; then
  cgroup_args=(--cgroup-parent background.slice)
fi

# The container's network and IPC namespaces: the host's, unless
# FLIGHT_NAMESPACES=private gives it its own, with no network but loopback
# and a /dev/shm of its own. A second flight on the host (another checkout:
# the lock, the records and the cleanup are a checkout's) then shares neither
# the DDS domain, Gazebo's partition, the agent's and the autopilot's UDP
# ports nor the shared-memory segments with the first (roadmap item 36, the
# measurement of two flights at once). The stack's middleware needs loopback
# and shared memory alone; 8g holds a flight's segments (64 MB a participant,
# docker/fastdds_profiles.xml) and is a limit, not a reservation.
case "${FLIGHT_NAMESPACES:-host}" in
  host) namespace_args=(--network host --ipc host) ;;
  private) namespace_args=(--network none --ipc private --shm-size 8g) ;;
  *)
    echo "FLIGHT_NAMESPACES is 'host' or 'private', not '${FLIGHT_NAMESPACES}'." >&2
    exit 2
    ;;
esac

tty_args=(-i)
if [[ -t 0 && -t 1 ]]; then
  tty_args=(-it)
fi

env_args=(
  --env DISPLAY="${DISPLAY:-}"
  --env HOME="${container_home}"
  --env XDG_RUNTIME_DIR="${container_runtime}"
  # The resource record of a flight names the image it ran in.
  --env DRONE_GAZEBO_DEV_IMAGE="${image_name}"
  # The middleware's transports: the pair's frames through shared memory
  # (docker/fastdds_profiles.xml; the container shares the host's /dev/shm).
  --env FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/docker/fastdds_profiles.xml
)

# A GUI run needs the X server to accept the container. The container has its
# own HOME, so it carries no authority cookie of its own and would need an
# `xhost` grant on the host; mounting the session's cookie read-only removes
# that step. The file in use is the one XAUTHORITY names, which on a Wayland
# session is a compositor path under /run/user and not ~/.Xauthority (often
# present and empty), so an empty or missing file is skipped rather than
# mounted.
xauthority_args=()
host_xauthority="${XAUTHORITY:-${HOME}/.Xauthority}"
if [[ -n "${DISPLAY:-}" && -s "${host_xauthority}" ]]; then
  xauthority_args=(--volume "${host_xauthority}:${container_xauthority}:ro")
  env_args+=(--env XAUTHORITY="${container_xauthority}")
fi

optional_env_vars=(
  ALLOW_MISSION_FAILURE
  CITY_NAV_PARAMS_FILE
  COOPERATIVE_DESIRED_MINIMUM_SEPARATION_M
  COOPERATIVE_MISSION_TIMEOUT_S
  COOPERATIVE_PREDICTION_HORIZON_S
  COOPERATIVE_RELEASE_SEPARATION_M
  DRONE_GAZEBO_CLEAN_STALE_DRY_RUN
  DRONE_GAZEBO_CLEAN_STALE_PROCESSES
  DRONE_GAZEBO_CAPTURE_DYNAMICS
  DRONE_GAZEBO_LOG_DIR
  DRONE_GAZEBO_RUN_ID
  ENABLE_GAZEBO_BRIDGE
  ENABLE_GZ_GUI_FOLLOW_CAMERA
  ENABLE_GZ_SCENE_DIAGNOSTICS
  LIDAR_PROFILE
  CAMERA_PROFILE
  NAVIGATION_SENSOR_PROFILE
  LOCALIZATION_PROFILE
  ENABLE_LIDAR_DEBUG
  ENABLE_ROUTE_STALL_RECOVERY
  ENABLE_LIVENESS_RECOVERY
  ENABLE_MISSION_MONITOR
  ENABLE_RVIZ
  RECORD_VIDEO
  RENDER_BAG
  RECORDING_VIRTUALGL
  RECORD_STACK_BAG
  ENABLE_RVIZ_FOLLOW_CAMERA
  ENABLE_STATIC_MAP
  ENABLE_STATIC_SCENARIO_PREFLIGHT
  ENVIRONMENT_DEMO_ID
  GZ_GUI_CAMERA_LOG_FILE
  GZ_GUI_CAMERA_LOG_INTERVAL_S
  GZ_GUI_FOLLOW_OFFSET
  GZ_GUI_FOLLOW_TARGET
  GZ_GUI_FOLLOW_WAIT_S
  GZ_GUI_LOG_FILE
  GZ_LOG_FILE
  GZ_SCENE_DIAGNOSTICS_DIR
  GZ_SPECTATOR_LOG_FILE
  GZ_VERBOSE
  GZ_WORLD_UNPAUSE_WAIT_S
  HEADLESS
  TRACKING_ERROR_TUBE_RESPONSE_TIME_S
  CRUISE_SPEED_MPS
  ABSOLUTE_SPEED_LIMIT_MPS
  MAXIMUM_HORIZONTAL_ACCELERATION_MPS2
  MISSION_GOALS_XYZ_M
  MISSION_GOAL_UNREACHABLE
  TRUTH_OCCUPANCY_3D_PATH
  LIDAR_DEBUG_DIR
  MISSION_CHECK
  MISSION_TYPE
  MULTI_VEHICLE_SCENARIO_PATH
  MULTI_VEHICLE_SHUTDOWN_ON_TERMINAL_OUTCOME
  MULTI_VEHICLE_SPECTATOR_INITIAL_VEHICLE_ID
  MULTI_VEHICLE_SPECTATOR_RESELECTION_DELAY_S
  MULTI_VEHICLE_SPECTATOR_RESELECTION_POLICY
  PX4_AUTOPILOT_DIR
  PX4_LOG_FILE
  PX4_MODEL_TARGET
  PX4_PARAM_DELAY_S
  PX4_MSGS_SETUP_FILE
  POINT_TO_POINT_SHUTDOWN_ON_MISSION_RESULT
  POINT_TO_POINT_SCENARIO_PATH
  ROS_SETUP_FILE
  ROS_LOG_FILE
  RVIZ_CONFIG_FILE
  REQUIRE_OBSERVED_3D_ROUTE_VOLUME_CROSSING
  SIM_START_X_M
  SIM_START_YAW_RAD
  SIM_START_Y_M
  SIM_START_Z_M
  SIM_WORLD_NAME
  SIM_WORLD_RESOURCE_PATH
  SIM_WORLD_SDF_PATH
  SIM_COLLISION_WORLD_SDF_PATH
  SIM_SENSOR_WORLD_SDF_PATH
  SIM_GUI_WORLD_SDF_PATH
  SIM_DARK_WORLD_SDF_PATH
  BLANK_PANELS
  REAL_TIME_FACTOR
  LIGHT_FAULTS
  LIGHT_FAULT_SEED
  LIGHT_BATTERY_S
  LIGHT_ZONES
  STREAM_FAULTS
  STREAM_FAULT_SEED
  GNSS_FAULTS
  GNSS_FAULT_SEED
  MAP_REGISTRATION
  LOOP_CLOSURE
  SMOKE_ZONES
  SMOKE_SEED
  SMOKE_FACE
  HEAT_SOURCES
  MOVING_BODIES
  MOVING_BODY_SEED
  SCENARIO_OBJECTS
  FLIGHT_CPUSET
  FLIGHT_NAMESPACES
  IMU_FAULTS
  IMU_FAULT_SEED
  IMPERFECTIONS
  IMPERFECTION_SEED
  MAGNETIC_DISTURBANCE
  BUDGET_RELAY
  STEP_CONTROLLER
  STEP_MS
  PILOT_EVENTS
  PILOT_RC
  LAUNCH_EXIT_WATCH_S
  PX4_EXTERNAL_MODE
  MAIN_BATTERY_DRAIN_S
  RETURN_HOME_EXPECTED
  RETURN_HOME_ALLOWED
  RETURN_TRIGGERS_ALLOWED
  VEHICLE_INTACT_EXPECTED
  SMOKE_DURATION_S
  OBSERVED_3D_ROUTE_VOLUME_BOUNDS_M
  RAW_SNAPSHOT_BOUNDS_M
  SAFETY_AREA_BOUNDS_M
  MEMORY_PRIOR_OCCUPANCY_3D_PATH
  SURVEY_COVERAGE_MINIMUM
  INSPECTION_MISSION
  DARK_VOID_SCENARIO_PATH
  MPPI_ROLLOUTS
  MPPI_ENGINE
  STATIC_CITY_MAP_PATH
  STATIC_ESDF_3D_CACHE_PATH
  STATIC_FREE_SPACE_TOPOLOGY_3D_PATH
  STATIC_OCCUPANCY_3D_PATH
  STARTUP_SLEEP_S
  UXRCE_AGENT_LOG_FILE
  # Set by scripts/flight_lock_runtime.sh on the host: the flight inside is
  # its holder's own and takes no lock of its own.
  DRONE_GAZEBO_FLIGHT_LOCK_HELD
)

for env_name in "${optional_env_vars[@]}"; do
  if [[ -v "${env_name}" ]]; then
    env_args+=(--env "${env_name}")
  fi
done

container_command='
set -euo pipefail

source_setup_file() {
  local setup_file="$1"
  if [[ ! -f "${setup_file}" ]]; then
    return 0
  fi

  set +u
  source "${setup_file}"
  set -u
}

mkdir -p "${HOME}" "${XDG_RUNTIME_DIR}"
chmod 700 "${XDG_RUNTIME_DIR}"
export PATH="/usr/local/cuda/bin:${PATH}"
export LD_LIBRARY_PATH="/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}"

source_setup_file "${ROS_SETUP_FILE:-/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash}"
source_setup_file "${PX4_MSGS_SETUP_FILE:-/opt/px4_msgs_ws/install/setup.bash}"
# The Rust layer of the image (docker/Dockerfile.rust): its message generator and the generated message code.
source_setup_file /opt/ros_rust/local_setup.bash

if [[ "$#" -eq 0 ]]; then
  exec bash -i
fi

exec "$@"
'

docker run --rm "${tty_args[@]}" \
  --privileged \
  "${namespace_args[@]}" \
  --user "${user_uid}:${user_gid}" \
  "${gpu_args[@]}" "${env_args_vulkan[@]}" "${vulkan_icd_args[@]}" \
  "${cpuset_args[@]}" \
  "${cgroup_args[@]}" \
  "${group_args[@]}" \
  "${env_args[@]}" \
  --volume "${repo_root}:/workspace:rw" \
  ${DATASETS_DIR:+--volume "${DATASETS_DIR}:/datasets:rw"} \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:ro \
  "${xauthority_args[@]}" \
  --workdir /workspace \
  "${image_name}" \
  bash -c "${container_command}" bash "$@"

#!/usr/bin/env bash

initialize_runtime_evidence_paths() {
  runtime_artifact_dir="${run_log_dir}/runs/${run_id}"
  runtime_manifest_path="${runtime_artifact_dir}/manifest.json"
  raw_snapshot_capture_log_file="${runtime_artifact_dir}/raw_snapshot_capture.log"
}

# The true pose in the map frame: the scenario's start less its spawn is the
# canonical world's map_to_sdf offset, taken back; zero where the map frame is
# the SDF frame. Read by the true pose record and the evaluation overlay alike.
sdf_to_map_offset() {
  if [[ -n "${point_to_point_map_start_pose:-}" && -n "${point_to_point_gazebo_spawn_pose:-}" ]]; then
    awk -v start="${point_to_point_map_start_pose}" -v spawn="${point_to_point_gazebo_spawn_pose}" \
      'BEGIN { split(start, a, ","); split(spawn, b, ",");
               printf "%.9g,%.9g,%.9g", a[1] - b[1], a[2] - b[2], a[3] - b[3] }'
  else
    printf '0,0,0'
  fi
}

prepare_runtime_evidence() {
  local runtime_scenario_path=""
  local -a runtime_manifest_args
  mkdir -p "${runtime_artifact_dir}"
  if bool_is_true "${multi_vehicle_mission}"; then
    runtime_scenario_path="${multi_vehicle_scenario_path}"
  elif [[ -n "${point_to_point_scenario_path}" ]]; then
    runtime_scenario_path="${point_to_point_scenario_path}"
  fi
  runtime_manifest_args=(
    --output "${runtime_manifest_path}"
    --repository "${repo_root}"
    --run-id "${run_id}"
    --config "${city_nav_params_file}"
    --world "${gazebo_world_sdf_path}"
    --mission-type "${mission_type}"
    --mission-goals "${mission_goal_sequence_xyz_m}"
    --lidar-profile "${lidar_profile}"
    --static-map-enabled "${active_static_map}"
    --unreachable-goal-injected "${mission_goal_unreachable}"
    --truth-occupancy-3d "${truth_occupancy_3d_path}"
  )
  if [[ -n "${runtime_scenario_path}" ]]; then
    runtime_manifest_args+=(--scenario "${runtime_scenario_path}")
  fi
  if [[ -n "${observed_3d_route_volume_bounds_m}" ]]; then
    runtime_manifest_args+=(
      --route-volume-bounds="${observed_3d_route_volume_bounds_m}"
    )
  fi
  if [[ -n "${raw_snapshot_bounds_m}" ]]; then
    runtime_manifest_args+=(--raw-snapshot-bounds="${raw_snapshot_bounds_m}")
  fi
  # The launch overrides that change what was flown. Without them the manifest
  # binds a configuration file two runs share while their speed limits differ.
  local override_name
  for override_name in \
    CRUISE_SPEED_MPS ABSOLUTE_SPEED_LIMIT_MPS MAXIMUM_HORIZONTAL_ACCELERATION_MPS2 \
    MAXIMUM_VERTICAL_ACCELERATION_MPS2 MAXIMUM_CONTROL_JERK_MPS3 \
    ENABLE_STATIC_MAP LIDAR_PROFILE LOCALIZATION_PROFILE HEADLESS SMOKE_DURATION_S \
    CAMERA_PROFILE NAVIGATION_SENSOR_PROFILE \
    MISSION_GOALS_XYZ_M POINT_TO_POINT_SCENARIO_PATH CITY_NAV_PARAMS_FILE \
    OBSERVED_3D_ROUTE_VOLUME_BOUNDS_M RAW_SNAPSHOT_BOUNDS_M SURVEY_COVERAGE_MINIMUM INSPECTION_MISSION \
    BLANK_PANELS REAL_TIME_FACTOR LIGHT_FAULTS LIGHT_FAULT_SEED \
    LIGHT_BATTERY_S RETURN_HOME_EXPECTED STREAM_FAULTS \
    STREAM_FAULT_SEED RETURN_HOME_ALLOWED RETURN_TRIGGERS_ALLOWED VEHICLE_INTACT_EXPECTED \
    IMPERFECTIONS IMPERFECTION_SEED IMU_FAULTS IMU_FAULT_SEED BUDGET_RELAY STEP_CONTROLLER \
    GNSS_FAULTS GNSS_FAULT_SEED MAP_REGISTRATION MAGNETIC_DISTURBANCE RECORD_STACK_BAG \
    MEMORY_PRIOR_OCCUPANCY_3D_PATH \
    SAFETY_AREA_BOUNDS_M \
    PX4_EXTERNAL_MODE \
    FLIGHT_NAMESPACES \
    MOVING_BODIES MOVING_BODY_SEED SCENARIO_OBJECTS \
    HEAT_SOURCES SMOKE_ZONES SMOKE_SEED MPPI_ROLLOUTS MPPI_ENGINE SMOKE_FACE FLIGHT_CPUSET; do
    if [[ -n "${!override_name:-}" ]]; then
      runtime_manifest_args+=(
        --effective-override "${override_name}=${!override_name}"
      )
    fi
  done
  python3 "${repo_root}/scripts/runtime_manifest.py" "${runtime_manifest_args[@]}"
}

# Roadmap item 27 block 6: the recorder closed before the flight's processes
# are ended. Its cache (up to 256 MB) and the file's index are written when it
# is told to stop, which the bounded termination's two seconds do not allow.
stop_stack_bag_recorder() {
  [[ -n "${stack_bag_pid:-}" ]] || return 0
  kill -TERM "${stack_bag_pid}" 2>/dev/null || true
  local _
  for _ in $(seq 1 1200); do
    kill -0 "${stack_bag_pid}" 2>/dev/null || break
    sleep 0.1
  done
  echo "stack bag recorder stopped $(date -u +%H:%M:%S)" >> "${runtime_artifact_dir}/stack_bag.log"
  stack_bag_pid=""
}

start_runtime_evidence_capture() {
  echo "Runtime manifest: ${runtime_manifest_path}"
  # Roadmap item 27 block 6: the stack's inputs and outputs recorded
  # (RECORD_STACK_BAG=true; the topics scripts/stack_bag_topics.py names), so
  # that tools/replay_stack.sh runs the stack again on the bag alone.
  stack_bag_pid=""
  if bool_is_true "${RECORD_STACK_BAG:-false}"; then
    local -a stack_bag_topics
    mapfile -t stack_bag_topics < <(python3 "${repo_root}/scripts/stack_bag_topics.py" record \
      --navigation-sensor-profile "${navigation_sensor_profile}" --camera-profile "${camera_profile}")
    # The simulation's clock reaches ROS before the recorder and the stack:
    # under --use-sim-time the recorder subscribes to nothing until it has
    # seen /clock, and a clock that came up with the stack's launch left the
    # bag without the stack's first second (r4299: the recorder's
    # subscriptions 0.4 s after the launch's bridge, the replayed estimator's
    # pose declared 2 s after the flown one, sixteen depth frames of 4696
    # the replay never had). The launch is told not to bridge it again
    # (bridge_clock:=false).
    ros2 run ros_gz_bridge parameter_bridge "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
      --ros-args -r __node:=stack_bag_clock_bridge \
      > "${runtime_artifact_dir}/stack_bag_clock.log" 2>&1 &
    # The receive stamps on the simulation clock: the player's clock is these
    # (r2874's were the wall's, and the replayed stack read every message as
    # years old).
    ros2 bag record -s mcap --storage-preset-profile zstd_fast --max-cache-size 268435456 \
      --use-sim-time --qos-profile-overrides-path "${repo_root}/scripts/stack_bag_qos.yaml" \
      -o "${runtime_artifact_dir}/stack_bag" --topics "${stack_bag_topics[@]}" \
      > "${runtime_artifact_dir}/stack_bag.log" 2>&1 &
    stack_bag_pid=$!
    # The recorder holds its subscriptions before the stack starts: the
    # autopilot's stream, which is there already, is the sign.
    local _
    for _ in $(seq 1 200); do
      grep -q "Subscribed to topic '/fmu/out/sensor_combined'" \
        "${runtime_artifact_dir}/stack_bag.log" 2>/dev/null && break
      sleep 0.1
    done
  fi
  # What every process of the flight consumes, for the resource-budget checks
  # and the budget document; every flight records it, whatever it flies.
  python3 "${repo_root}/scripts/capture_process_resources.py" \
    "${runtime_artifact_dir}/resources.csv" \
    "${runtime_artifact_dir}/resources_host.json" \
    --world "${world_name}" \
    > "${runtime_artifact_dir}/resources_capture.log" 2>&1 &
  # Roadmap item 27 block 1 (specification K29): the pilot, an evaluation
  # component, puts each vehicle in offboard and arms it; nothing of the stack
  # does. PILOT_EVENTS schedules its and the operator's actions, PILOT_RC a
  # radio heard from the start.
  local pilot_namespaces=""
  if bool_is_true "${multi_vehicle_mission:-false}"; then
    pilot_namespaces="${multi_vehicle_px4_namespaces[*]}"
  fi
  python3 "${repo_root}/scripts/sim_pilot.py" --namespaces "${pilot_namespaces}" \
    --events "${PILOT_EVENTS:-}" $(bool_is_true "${PILOT_RC:-false}" && echo --rc) \
    $(bool_is_true "${PX4_EXTERNAL_MODE:-false}" && echo --external-mode) \
    $([[ "${STEP_CONTROLLER:-off}" == on ]] && echo --step-protocol) \
    --output "${runtime_artifact_dir}/pilot.csv" \
    > "${runtime_artifact_dir}/pilot.log" 2>&1 &
  # Roadmap item 17 stage 5: the light the camera vehicle carries, its
  # battery (the charge is published) and its injected failures (never
  # announced); the schedule and every change land beside the manifest.
  if [[ "${CAMERA_PROFILE:-}" == "stereo_tof" ]] && ! bool_is_true "${multi_vehicle_mission}"; then
    python3 "${repo_root}/scripts/carried_light.py" \
      --world "${world_name}" --profile "${LIGHT_FAULTS:-none}" \
      --seed "${LIGHT_FAULT_SEED:-0}" ${LIGHT_BATTERY_S:+--battery-s "${LIGHT_BATTERY_S}"} \
      ${LIGHT_ZONES:+--zones="${LIGHT_ZONES}"} \
      --model "${default_gazebo_follow_target}" \
      --output "${runtime_artifact_dir}/carried_light.csv" \
      > "${runtime_artifact_dir}/carried_light.log" 2>&1 &
    # The camera stream's failures, the same kind of component: the camera
    # driver reads the pair from its relay (run_drone_nav_sim.sh). Under the
    # imperfections profile (roadmap item 35, K52) the relay also moves every
    # frame's stamp by +-2 ms, the sign from the seed.
    if [[ ( -n "${STREAM_FAULTS:-}" && "${STREAM_FAULTS}" != none ) ]] ||
      { imperfection_family_on stamps && [[ -z "${SMOKE_ZONES:-}" ]]; }; then
      local frame_offset_ms=0
      if imperfection_family_on stamps; then
        frame_offset_ms=$(( ${IMPERFECTION_SEED:-0} % 2 == 0 ? 2 : -2 ))
      fi
      "${colcon_install_base}/drone_fault_relays/lib/drone_fault_relays/camera_stream_faults" \
        --world "${world_name}" --model "${default_gazebo_follow_target}" \
        --profile "${STREAM_FAULTS:-none}" --seed "${STREAM_FAULT_SEED:-0}" \
        --stamp-offset-ms "${frame_offset_ms}" \
        --output "${runtime_artifact_dir}/camera_stream.csv" \
        > "${runtime_artifact_dir}/camera_stream.log" 2>&1 &
    fi
    # The field's slow disturbance a vehicle reads beside its currents and a
    # building's steel (roadmap item 40), a scenario of its own as smoke is,
    # not the vehicle's profile: MAGNETIC_DISTURBANCE=ntu, seeded by the run;
    # the camera process relays the field from this relay
    # (simulation_resource_runtime.sh).
    if [[ -n "${MAGNETIC_DISTURBANCE:-}" ]]; then
      python3 "${repo_root}/scripts/magnetometer_disturbance.py" \
        --profile "${MAGNETIC_DISTURBANCE}" \
        --world "${world_name}" --model "${default_gazebo_follow_target}" \
        --seed "${IMPERFECTION_SEED:-0}" \
        --output "${runtime_artifact_dir}/magnetometer_disturbance.csv" \
        > "${runtime_artifact_dir}/magnetometer_disturbance.log" 2>&1 &
    fi
  fi
  if ! bool_is_true "${multi_vehicle_mission}"; then
    # Roadmap item 21: warm bodies that walk through the location
    # (MOVING_BODIES, a scenario of its own; where on its walk each starts is
    # drawn from the run's seed), an evaluation component as the light's and
    # the streams' failures are: no production node reads the walks.
    if [[ -n "${MOVING_BODIES:-}" ]]; then
      python3 "${repo_root}/scripts/moving_bodies.py" \
        --world "${world_name}" --bodies="${MOVING_BODIES}" \
        --seed "${MOVING_BODY_SEED:-${IMPERFECTION_SEED:-0}}" \
        --output "${runtime_artifact_dir}/moving_bodies.csv" \
        > "${runtime_artifact_dir}/moving_bodies.log" 2>&1 &
    fi
    # Roadmap item 47: objects a scenario sets down in the world
    # (SCENARIO_OBJECTS, boxes that stand still), an evaluation component of
    # the same kind: the mission is given its object by the operator's command.
    if [[ -n "${SCENARIO_OBJECTS:-}" ]]; then
      python3 "${repo_root}/scripts/scenario_objects.py" \
        --world "${world_name}" --objects="${SCENARIO_OBJECTS}" \
        --seed "${IMPERFECTION_SEED:-0}" \
        --output "${runtime_artifact_dir}/scenario_objects.csv" \
        > "${runtime_artifact_dir}/scenario_objects.log" 2>&1 &
    fi
    # Specification K28: the autopilot's IMU stream failing, the same kind of
    # component: the estimators read its samples from the relay (the holes of
    # K28, or the jitter and gaps of the imperfections profile, K52).
    if [[ -n "${IMU_FAULTS:-}" && "${IMU_FAULTS}" != none ]]; then
      "${colcon_install_base}/drone_fault_relays/lib/drone_fault_relays/imu_stream_faults" \
        --profile "${IMU_FAULTS}" --seed "${IMU_FAULT_SEED:-0}" \
        --output "${runtime_artifact_dir}/imu_stream.csv" \
        > "${runtime_artifact_dir}/imu_stream.log" 2>&1 &
    fi
    # Roadmap item 39: the satellite signal failing in every way its table
    # names, a relay the estimator reads the fixes through on the hybrid
    # profile (GNSS_FAULTS, empty for the honest signal; the seed the run's).
    if [[ "${LOCALIZATION_PROFILE:-}" == hybrid ]]; then
      "${colcon_install_base}/drone_fault_relays/lib/drone_fault_relays/gnss_fault_relay" \
        --faults "${GNSS_FAULTS:-}" --seed "${GNSS_FAULT_SEED:-${IMPERFECTION_SEED:-0}}" \
        --output "${runtime_artifact_dir}/gnss_relay.csv" \
        > "${runtime_artifact_dir}/gnss_relay.log" 2>&1 &
    fi
    # Roadmap item 35 (K52): the lidar's sweeps delivered with a real driver's
    # cadence spread; the bridge reads the relay (run_drone_nav_sim.sh).
    if imperfection_family_on stamps && [[ "${NAVIGATION_SENSOR_PROFILE:-}" == lidar &&
      -z "${SMOKE_ZONES:-}" ]]; then
      python3 "${repo_root}/scripts/lidar_sweep_jitter.py" \
        --world "${world_name}" --model "${default_gazebo_follow_target}" \
        --seed "${IMPERFECTION_SEED:-0}" \
        --output "${runtime_artifact_dir}/lidar_sweeps.csv" \
        > "${runtime_artifact_dir}/lidar_sweeps.log" 2>&1 &
    fi
    # Roadmap item 36 (K53): the onboard budget as a relay ('on'), or its measurement ('measure').
    if [[ "${BUDGET_RELAY:-off}" == on || "${BUDGET_RELAY:-off}" == measure ]]; then
      # The values quoted: ros2's parameter parser reads an unquoted 'on' as a bool.
      ros2 run drone_city_nav budget_relay_node --ros-args -p "mode:='${BUDGET_RELAY}'" \
        -p "profile:='${NAVIGATION_SENSOR_PROFILE:-stereo_tof}'" \
        -p "output:='${runtime_artifact_dir}/budget_relay.csv'" -p use_sim_time:=true \
        > "${runtime_artifact_dir}/budget_relay.log" 2>&1 &
    fi
    # Roadmap item 36: the simulator waits for the onboard loop (the step controller, a simulation process).
    if [[ "${STEP_CONTROLLER:-off}" == on ]]; then
      local step_nodes=pilot,offboard,mission_monitor,memory,planner,visual_inertial,stereo_depth
      # The step's sensor output the controller waits for before announcing the step: the pair's returns
      # (7.5 Hz) or the lidar's sweeps (10 Hz). The autopilot's stream through its bridge is not waited for:
      # the autopilot's clock is the simulation's, and with the world paused it keeps a step's samples in its
      # own pipeline until the next step, from none to all five by the race of its threads (a wait for every
      # sample timed out at every step, r5065 and r5066; a wait for one of the step in bursts, r5068, r5069).
      local step_sensors="/stereo_depth/points:133.333"
      if [[ "${NAVIGATION_SENSOR_PROFILE:-}" == lidar ]]; then
        step_nodes=pilot,offboard,mission_monitor,memory,planner,lidar_inertial
        step_sensors="/lidar_3d/points:100"
      fi
      python3 "${repo_root}/scripts/step_controller.py" --world "${world_name}" \
        --expected "${step_nodes}" --step-ms "${STEP_MS:-20}" --timeout-s 10 \
        --sensors "${step_sensors}" \
        --output "${runtime_artifact_dir}/step_controller.csv" \
        > "${runtime_artifact_dir}/step_controller.log" 2>&1 &
    fi
  fi
  # The evaluation overlay of RViz: the vehicle's decisions in words, its
  # estimate against the truth, and the carried light. Only where RViz is
  # open; a headless acceptance flight carries nothing of it.
  if bool_is_true "${enable_rviz}" && ! bool_is_true "${multi_vehicle_mission}"; then
    python3 "${repo_root}/scripts/evaluation_overlay.py" \
      --world "${world_name}" --model "${default_gazebo_follow_target}" \
      --sdf-to-map-offset="$(sdf_to_map_offset)" --mission "${mission_type}" \
      > "${runtime_artifact_dir}/evaluation_overlay.log" 2>&1 &
  fi
  # A flight rendered afterwards (RENDER_BAG=1, scripts/render_flight_video.py):
  # what both RViz views show, on the simulation's clock, for RViz to play back
  # after the flight; the true pose and the light are the run's own records.
  if bool_is_true "${RENDER_BAG:-false}"; then
    ros2 bag record --use-sim-time -s sqlite3 -o "${runtime_artifact_dir}/render_bag" --topics \
      /tf /tf_static /drone_city_nav/drone_marker /drone_city_nav/mppi/markers \
      /drone_city_nav/mppi/path /drone_city_nav/raw_memory_darkness_points_3d \
      /drone_city_nav/raw_memory_obstacle_points /drone_city_nav/raw_memory_obstacle_points_3d \
      /drone_city_nav/raw_occupied_cells /drone_city_nav/remembered_lidar_points \
      /drone_city_nav/static_building_markers /drone_city_nav/static_map_points \
      /drone_city_nav/vehicle_directions /drone_city_nav/current_lidar_returns_3d \
      /drone_city_nav/raw_lidar_hit_points_3d /evaluation/markers_follow /evaluation/markers_top \
      /stereo/left/image \
      > "${runtime_artifact_dir}/render_bag.log" 2>&1 &
  fi
  if bool_is_true "${multi_vehicle_mission}" ||
    bool_is_true "${active_static_map}"; then
    return
  fi
  # The snapshot only where the scenario states its volume; the records
  # below in every headless flight (the dark hall states none and flew
  # without its true pose, r1466, r1471).
  if [[ -n "${raw_snapshot_bounds_m}" ]]; then
    python3 "${repo_root}/scripts/capture_raw_snapshot_3d.py" \
      --topic /drone_city_nav/raw_obstacle_snapshot_3d \
      --output-directory "${runtime_artifact_dir}" \
      --manifest "${runtime_manifest_path}" \
      --bounds="${raw_snapshot_bounds_m}" \
      > "${raw_snapshot_capture_log_file}" 2>&1 &
  fi
  # The controller-dynamics records the mission check reads: the setpoints
  # against the local position, and the true pose. Every headless flight
  # records them; a GUI flight on request.
  if [[ -n "${headless}" ]] || bool_is_true "${DRONE_GAZEBO_CAPTURE_DYNAMICS:-false}"; then
    python3 "${repo_root}/scripts/capture_tracking_setpoints.py" \
      "${runtime_artifact_dir}/tracking.npz" \
      > "${runtime_artifact_dir}/tracking_capture.log" 2>&1 &
    python3 "${repo_root}/scripts/capture_gazebo_pose.py" \
      "${runtime_artifact_dir}/gz_pose.csv" \
      --world "${world_name}" --model "${default_gazebo_follow_target}" \
      --sdf-to-map-offset="$(sdf_to_map_offset)" \
      > "${runtime_artifact_dir}/gz_pose.log" 2>&1 &
    gz_pose_capture_pid=$!
    # The lidar-inertial estimate, when the localization profile runs it;
    # the mission check holds it against the true pose.
    python3 "${repo_root}/scripts/capture_lidar_inertial_estimate.py" \
      "${runtime_artifact_dir}/lio_estimate.csv" \
      > "${runtime_artifact_dir}/lio_estimate.log" 2>&1 &
    # The visual-inertial estimate, likewise.
    python3 "${repo_root}/scripts/capture_lidar_inertial_estimate.py" \
      "${runtime_artifact_dir}/vio_estimate.csv" \
      --topic /drone_city_nav/visual_inertial_odometry/pose \
      > "${runtime_artifact_dir}/vio_estimate.log" 2>&1 &
  fi
}

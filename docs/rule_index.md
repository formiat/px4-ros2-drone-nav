# Rule Index

One row for every rule K of the [specification](specification.md) ("Numbers The Stack Relies On"): what kind of
rule it is, where it is in the code, which test holds it, and the signature a flight's records show when the rule
acted. The specification says what a rule requires and why; this index says where it lives and how to see it
work, and repeats none of the specification's text. A rule's row is added here in the commit that adds the rule
(`scripts/tests/test_rule_index.py` fails on a rule without a row, on a row whose file, symbol or test is gone,
and on a rule of execution without a signature).

**Kinds.** *execution*: the rule decides something in flight (a law, a gate, a threshold, a reaction) and has a
signature. *acceptance*: a measure a flight is judged by after it. *tool*: a rule of a script or a scenario.
*document*: an arrangement of the code, a measured statement or a withdrawn entry; nothing in a flight is its
event.

**Signatures.** A rule acted in a flight when any item of its signature is met in that flight's records
(`ros_drone_nav.log`, `mppi/mppi_track.jsonl`):

| Item | Met when |
|---|---|
| `log NAME token ...` | a log line named NAME carries every token among its fields: `key=value` a whole field, `key=value*` a field that begins so, a bare word a field of its own |
| `field NAME key > number` | a line named NAME carries the numeric field `key` beyond the number |
| `value TOKEN` | any log line carries a field whose value is TOKEN |
| `track key == value` | a tick of the tick record carries the field with that value |
| `track key > number` | a tick carries the numeric field beyond the number |
| `track key < number` | a tick carries the numeric field under the number |
| `shared Kn` | the rule refines the law of Kn and is seen by Kn's signature |

No signature stands in every tick. A law that runs in every tick is counted where it changed what the tick
did: the frame's share under one, the promise over its floor, a reading the height's error bounded.
`tools/rule_activity.py` counts the signatures over the kept flights; the column **Flights** is its count on the
date under the table: "N of M" where M flights' records carry the signature's line or field and the rule acted
in N of them (a signature added later than a flight is absent from it), a bare N for a line that the event alone
prints, of all the flights read.

| Rule | Kind | Code | Test | Signature | Flights | Note |
|---|---|---|---|---|---|---|
| K1 | execution | `drone_city_nav/include/drone_city_nav/autopilot_state.hpp` (`autopilotFrameReset`); `drone_city_nav/src/runtime/ros/production_mppi_execution_holds.cpp` (`publishFailClosedExecutionRevocation`) | `drone_city_nav/tests/px4_autopilot_adapter_test.cpp` | `log LOCAL_POSITION frame_reset_within_tolerance=true`; `log LOCAL_POSITION frame_reset_unresolved=true` | 73 of 106 | |
| K11 | execution | `drone_city_nav/src/mission_monitor_node_return.cpp` (`onNavigationProgress`) | `drone_city_nav/tests/return_trail_test.cpp` | `log GOAL_UNREACHABLE trigger=battery` | 32 of 163 | |
| K12 | execution | `drone_city_nav/src/carried_light_judgment.cpp` (`LightReliabilityJudgment::observe`) | `drone_city_nav/tests/carried_light_judgment_test.cpp` | `log GOAL_UNREACHABLE trigger=unreliable_light` | 58 of 163 | |
| K14 | execution | `drone_city_nav/src/stereo_depth_returns.cpp` (`DarknessWatch::observe`); `drone_city_nav/src/stereo_depth_node_match.cpp` (`unobservable_total_`) | `drone_city_nav/tests/stereo_depth_returns_test.cpp` | `field STEREO_DEPTH unobservable_total > 0` | 82 of 523 | |
| K15 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`measuredSensorContract`) | `drone_city_nav/tests/mppi_speed_policy_test.cpp` | `track limiter == sensor_braking` | 944 of 953 | |
| K13 | execution | `drone_city_nav/src/visual_inertial_odometry.cpp` (`judgeDeadReckoning`) | `drone_city_nav/tests/visual_inertial_odometry_test.cpp` | `log VISUAL_INERTIAL_ODOMETRY_DEAD_RECKONING started=true` | 272 | |
| K5 | tool | `drone_city_nav/config/urban_circuit_practice_01_point_to_point_scenario.json` | `scripts/tests/test_urban_point_to_point_scenario_contract.py` | - | - | a scenario's number; the goal outside the location is a scenario's value, flown on the owner's word alone |
| K16 | execution | `drone_city_nav/src/goal_reachability_proof_3d.cpp` (`proveGoalUnreachable3D`) | `drone_city_nav/tests/goal_reachability_proof_3d_test.cpp` | `log GOAL_REACHABILITY_PROOF verdict=*` | 909 | |
| K17 | execution | `drone_city_nav/include/drone_city_nav/px4_offboard_setpoint_io.hpp` (`buildVelocityTrajectorySetpoint`); `drone_city_nav/src/mppi_offboard_node.cpp` (`yaw_rate_lead_ns_`) | `drone_city_nav/tests/px4_offboard_setpoint_io_test.cpp` | `field OFFBOARD_PLANNED_HORIZON_APPLIED led_yaw_rate_setpoints > 0` | - | the lead changed the rate handed to the autopilot |
| K18 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`kContactDepartureSpeedMps`) | `drone_city_nav/tests/mppi_speed_policy_test.cpp` | `track limiter == clearance` | 946 of 953 | |
| K19 | execution | `drone_city_nav/src/mppi_offboard_node_horizon.cpp` (`publishDeadReckoningLandingSetpoint`); `drone_city_nav/include/drone_city_nav/dead_reckoning_landing.hpp` (`DeadReckoningLanding`) | `drone_city_nav/tests/dead_reckoning_landing_test.cpp` | `log DEAD_RECKONING_LANDING descending=true` | 59 | |
| K20 | execution | `drone_city_nav/src/mission_monitor_node_return.cpp` (`publishReturnObjective`); `drone_city_nav/include/drone_city_nav/return_trail.hpp` (`ReturnTrail`) | `drone_city_nav/tests/return_trail_test.cpp` | `log RETURN_TRAIL objective=*` | 163 | |
| K21 | execution | `drone_city_nav/src/visual_inertial_odometry_update.cpp` (`fuseRotorDrag`) | `drone_city_nav/tests/visual_inertial_odometry_test.cpp` | `field VISUAL_INERTIAL_ODOMETRY drag_readings > 0` | 5 of 5 | |
| K22 | document | `drone_city_nav/config/sensor_extrinsics.yaml` | `scripts/tests/test_sensor_extrinsics.py` | - | - | a standing arrangement |
| K97 | execution | `drone_city_nav/include/drone_city_nav/lidar_self_filter.hpp` (`LidarSelfFilter`) | `scripts/tests/test_self_filter_config.py` | `field LIDAR3D_MEMORY self_filtered > 0` | 967 of 967 | |
| K23 | execution | `drone_city_nav/src/lidar_inertial_odometry_node.cpp` (`dropped_scans_`) | `drone_city_nav/tests/lidar_inertial_odometry_test.cpp` | `field LIDAR_INERTIAL_ODOMETRY dropped_scans > 0` | 247 of 445 | |
| K24 | document | `drone_city_nav/src/runtime/ros/production_mppi_node_inputs.cpp` (`onAutopilotStatus`); `flight_supervisor/src/ladder.rs` (`declare`) | `scripts/tests/test_step_controller.py` | - | - | a standing arrangement (every period on the node clock) |
| K25 | acceptance | `scripts/prepare_environment_simulation.py` (`configure_real_time_factor`); `scripts/headless_runtime_evidence.py` (`validate_runtime_manifest`) | `scripts/tests/test_runtime_acceptance_evidence.py` | - | - | check line `real-time factor is` |
| K26 | execution | `drone_city_nav/src/mission_monitor_node.cpp` (`report`); `drone_city_nav/src/mppi_offboard_node.cpp` (`controlTick`) | `scripts/tests/test_evaluation_overlay.py` | `log MISSION_READINESS` | 955 | |
| K28 | execution | `drone_city_nav/src/visual_inertial_odometry.cpp` (`propagateTo`); `drone_city_nav/src/visual_inertial_odometry_node_class.hpp` (`VISUAL_INERTIAL_ODOMETRY_REINITIALISATION`) | `drone_city_nav/tests/visual_inertial_odometry_test.cpp` | `log VISUAL_INERTIAL_ODOMETRY_REINITIALISATION outcome=started` | 7 of 23 | |
| K33 | document | `drone_city_nav/src/stereo_calibration_ros.hpp`; `drone_city_nav/config/sensor_extrinsics.yaml` | `drone_city_nav/tests/stereo_rectifier_test.cpp`; `scripts/tests/test_sensor_extrinsics.py` | - | - | a standing arrangement |
| K29 | execution | `drone_city_nav/src/mppi_offboard_node_state.cpp` (`onAutopilotStatus`) | `scripts/tests/test_pilot_authority_contract.py` | `log AUTOPILOT_CONTROL state=released` | 16 of 769 | |
| K30 | execution | `drone_city_nav/src/mission_monitor_node.cpp` (`report`); `drone_city_nav/include/drone_city_nav/dead_reckoning_landing.hpp` (`LandingStanding`) | `drone_city_nav/tests/dead_reckoning_landing_test.cpp` | `log MISSION_LANDING started=true`; `log MISSION_LANDED disarmed=true` | 727 | |
| K31 | execution | `drone_city_nav/src/mission_monitor_node_operator.cpp` (`onOperatorCommand`); `drone_city_nav/include/drone_city_nav/operator_command.hpp` (`OperatorCommand`) | `drone_city_nav/tests/operator_command_test.cpp` | `log OPERATOR_COMMAND accepted=true` | 95 | |
| K32 | execution | `flight_supervisor/src/battery.rs` (`time_left_s`); `flight_supervisor/src/returns.rs` (`GOAL_UNREACHABLE`) | `scripts/tests/test_flight_supervisor_process.py` | `log GOAL_UNREACHABLE trigger=main_battery` | 1 of 163 | |
| K34 | document | `scripts/px4_parameter_runtime.sh`; `drone_city_nav/config/px4/real_vehicle.params` | `scripts/tests/test_run_drone_nav_sim_launch_contract.py` | - | - | a standing arrangement |
| K35 | execution | `drone_city_nav/src/stereo_depth_node_internal.hpp` (`rejectLoneHits`) | `drone_city_nav/tests/stereo_depth_returns_test.cpp` | `field STEREO_DEPTH lone_dropped > 0` | 5 of 5 | |
| K94 | execution | `drone_city_nav/src/stereo_depth_node_match.cpp` (`matchIfPaired`) | `scripts/tests/test_stereo_depth_matching.py` | `field STEREO_DEPTH pairs > 0` | 523 of 523 | both searches run on every pair and no field says which answered |
| K36 | execution | `drone_city_nav/include/drone_city_nav/stereo_silent_patches.hpp` (`silentPatches`) | `drone_city_nav/tests/stereo_silent_patches_test.cpp` | `field STEREO_DEPTH silent_patches > 0` | 349 of 349 | |
| K37 | execution | `drone_city_nav/src/obstacle_memory_3d_worker.cpp` (`aerosol_beams`) | `drone_city_nav/tests/lidar_scan_patterns_3d_test.cpp` | `field LIDAR3D_MEMORY aerosol > 0`; `field LIDAR3D_MEMORY thin > 0`; `field LIDAR3D_MEMORY dropout > 0` | 374 of 733 | |
| K38 | execution | `drone_city_nav/include/drone_city_nav/tof_zone_returns.hpp` (`TofZoneReturnsConfig`); `drone_city_nav/src/stereo_depth_node_match.cpp` (`smoky_zones`) | `drone_city_nav/tests/tof_zone_returns_test.cpp` | `field STEREO_DEPTH tof_smoky_zones > 0` | 11 of 349 | |
| K39 | execution | `drone_city_nav/include/drone_city_nav/thermal_reading.hpp` (`readThermalFrame`); `drone_city_nav/src/thermal_core_node.cpp` (`ThermalCoreNode`) | `drone_city_nav/tests/thermal_reading_test.cpp` | `log THERMAL_CORE ready` | 334 | |
| K40 | document | - | - | - | - | withdrawn by the owner on 2026-10-18 |
| K41 | document | - | - | - | - | withdrawn on 2026-10-16; K42 stands in its place |
| K42 | execution | `drone_city_nav/src/obstacle_memory_3d.cpp` (`inGrazedSurface`) | `drone_city_nav/tests/obstacle_memory_3d_moving_test.cpp` | `field LIDAR3D_MEMORY grazed_kept > 0` | 11 of 11 | |
| K43 | acceptance | `scripts/headless_runtime_evidence.py` | `scripts/tests/test_runtime_acceptance_evidence.py` | - | - | smoky flights are never flown (the owner, 2026-10-24) |
| K44 | execution | `drone_city_nav/include/drone_city_nav/stereo_silent_patches.hpp` (`SmokeFaceConfig`); `drone_city_nav/src/stereo_depth_node_match.cpp` (`matchIfPaired`) | `drone_city_nav/tests/stereo_silent_patches_test.cpp` | `log SMOKE_FACE_MARKS`; `field STEREO_DEPTH smoke_faces > 0` | 17 of 341 | off unless asked for (`SMOKE_FACE`) |
| K45 | execution | `drone_city_nav/src/lidar_inertial_odometry.cpp` (`level_held`); `drone_city_nav/src/lidar_inertial_submap.hpp` (`tilt_prior_share`) | `drone_city_nav/tests/point_plane_map_3d_test.cpp`; `scripts/tests/test_lidar_barometer.py` | `field LIDAR_INERTIAL_ODOMETRY outside_level_scans > 0`; `field LIDAR_INERTIAL_ODOMETRY outside_height_scans > 0` | 6 of 6 | |
| K46 | execution | `drone_city_nav/include/drone_city_nav/stereo_void_frame.hpp` (`VoidFrameWitness`); `drone_city_nav/src/visual_inertial_odometry.cpp` (`judgeDeadReckoning`) | `drone_city_nav/tests/stereo_void_frame_test.cpp` | `log VISUAL_INERTIAL_ODOMETRY_VOID started=true` | 16 | |
| K47 | document | `tools/unaided_error.py` | `scripts/tests/test_tools_tracked.py` | - | - | a measured figure |
| K48 | document | `drone_city_nav/src/mppi_rollout_budget.cpp` | `scripts/tests/test_mppi_rollouts.py` | - | - | a measured figure |
| K49 | execution | `drone_city_nav/include/drone_city_nav/thermal_reading.hpp` (`ThermalReadingConfig`); `drone_city_nav/src/stereo_depth_node_internal.hpp` (`HEAT_SOURCE`) | `drone_city_nav/tests/thermal_reading_test.cpp` | `log HEAT_SOURCE seen=true` | 102 | |
| K51 | execution | `drone_city_nav/src/lidar_inertial_odometry.cpp` (`minimum_matched_points`) | `drone_city_nav/tests/lidar_inertial_odometry_test.cpp` | `field LIDAR_INERTIAL_ODOMETRY healthy_scans > 0` | 452 of 452 | |
| K52 | acceptance | `scripts/configure_imperfections.py`; `drone_fault_relays/src/imu.rs` | `scripts/tests/test_imperfections.py` | - | - | log `IMU_STREAM_FAULTS profile=`; the manifest's `IMPERFECTIONS` |
| K53 | document | `tools/node_budget.py`; `drone_city_nav/src/budget_relay.hpp` (`Relayed`) | `scripts/tests/test_budget_relay.py` | - | - | a measured figure |
| K54 | document | `drone_city_nav/src/mppi/mppi_rollout_body.hpp` | `drone_city_nav/tests/mppi_engine_parity_test.cpp` | - | - | a standing arrangement (one rollout model for every engine) |
| K55 | document | `scripts/headless_runtime_evidence.py` | `scripts/tests/test_heldout_scenarios.py` | - | - | a measured statement |
| K56 | execution | `drone_city_nav/src/gnss_trust.cpp` (`GnssTrust::read`); `drone_city_nav/src/visual_inertial_gnss_input.cpp` (`GNSS_TRUST`) | `drone_city_nav/tests/gnss_trust_test.cpp` | `log GNSS_TRUST changed` | 27 | |
| K95 | acceptance | `drone_city_nav/src/visual_inertial_odometry_node_class.hpp` (`position_sigma_m`) | `scripts/tests/test_runtime_acceptance_evidence.py` | - | - | log `VISUAL_INERTIAL_ODOMETRY` field `position_sigma_m=` |
| K57 | document | `drone_city_nav/src/stereo_map_registration.hpp` | `drone_city_nav/tests/stereo_map_registration_test.cpp` | - | - | a measured statement; the registration's own line counts its readings |
| K58 | execution | `drone_city_nav/src/visual_inertial_odometry_update.cpp` (`barometricHeightPrior`) | `drone_city_nav/tests/visual_inertial_odometry_test.cpp` | `field VISUAL_INERTIAL_ODOMETRY height_priors > 0` | 5 of 5 | the prior is applied on every frame and no field says so |
| K59 | execution | `drone_city_nav/src/survey_mission.cpp` (`SURVEY_FRONTIER`); `drone_city_nav/src/survey_reading.cpp` (`SURVEY_READING`) | `drone_city_nav/tests/survey_mission_test.cpp` | `log SURVEY_FRONTIER chosen` | 57 | |
| K60 | execution | `drone_city_nav/src/visual_inertial_odometry_update.cpp` (`magneticHeadingPrior`) | `drone_city_nav/tests/visual_inertial_odometry_test.cpp` | `log VIO_MAGNETOMETER` | 188 | |
| K61 | document | `drone_city_nav/config/sensor_extrinsics.yaml`; `drone_city_nav/launch/sensor_extrinsics.py` | `scripts/tests/test_sensor_extrinsics.py` | - | - | a standing arrangement |
| K62 | acceptance | `tools/replay_stack.sh`; `tools/replay_compare.py`; `scripts/stack_bag_topics.py` | `scripts/tests/test_stack_replay.py` | - | - | the replay's `REPLAY PASS` or `REPLAY FAIL` |
| K63 | acceptance | `tools/scenario_inside.py`; `scripts/world_enclosure.py` (`validate_scenario_inside`) | `scripts/tests/test_world_enclosure.py` | - | - | check line of the scenario's points inside the world |
| K64 | execution | `drone_city_nav/include/drone_city_nav/thermal_reading.hpp` (`sightBodies`); `drone_city_nav/src/obstacle_memory_3d.cpp` (`applyChunkEvidence`) | `drone_city_nav/tests/thermal_reading_test.cpp` | `log BODY_SIGHTINGS`; `field LIDAR3D_MEMORY warm_voxels > 0` | 63 of 444 | |
| K65 | execution | `drone_city_nav/src/obstacle_memory_3d_moving.cpp` (`followMoving`) | `drone_city_nav/tests/obstacle_memory_3d_moving_test.cpp` | `field LIDAR3D_MEMORY moving_hits > 0` | 444 of 444 | |
| K66 | execution | `drone_city_nav/include/drone_city_nav/moving_body_tracker_3d.hpp` (`MovingBody3D`); `drone_city_nav/src/mppi_speed_policy.cpp` (`moving_body_limit_mps`) | `drone_city_nav/tests/moving_body_tracker_3d_test.cpp` | `field LIDAR3D_MEMORY followed_bodies > 0`; `track limiter == moving_body` | 54 of 956 | |
| K67 | tool | `tools/survey_map.py` | `scripts/tests/test_survey_map.py` | - | - | a tool's artifact |
| K68 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`alongMotion`) | `drone_city_nav/tests/mppi_speed_policy_test.cpp` | `track vertical_braking == true` | - | |
| K69 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`vertical_column_limited`) | `drone_city_nav/tests/mppi_speed_policy_test.cpp` | `track column_limited == true` | 11 of 11 | |
| K70 | execution | `drone_city_nav/src/lidar_inertial_odometry.cpp` (`minimum_information_per_point`) | `drone_city_nav/tests/lidar_inertial_odometry_test.cpp` | `field LIDAR_INERTIAL_ODOMETRY degenerate_axes > 0` | 45 of 452 | |
| K71 | execution | `drone_city_nav/src/obstacle_memory_3d_worker.cpp` (`OBSTACLE_MEMORY_PRIOR`) | `scripts/tests/test_survey_map.py` | `log OBSTACLE_MEMORY_PRIOR` | 11 | |
| K72 | execution | `drone_city_nav/src/obstacle_memory_3d.cpp` (`heldSurface`) | `drone_city_nav/tests/obstacle_memory_3d_test.cpp` | `field LIDAR3D_MEMORY rays_ended_at_surface > 0` | 5 of 11 | no field counts the rays ended at a held surface |
| K73 | document | `tools/view_flight.sh` | `scripts/tests/test_view_flight.py` | - | - | a tool's choice |
| K74 | execution | `drone_city_nav/include/drone_city_nav/executed_horizon_clearance_3d.hpp` (`ExecutedHorizonClearance3D`); `drone_city_nav/src/mppi_speed_policy.cpp` (`unobserved_frontier_limit_mps`) | `drone_city_nav/tests/executed_horizon_clearance_3d_test.cpp` | `track limiter == unobserved_frontier` | 246 of 953 | |
| K75 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`measuredSensorContract`); `drone_city_nav/launch/sensor_profile.py` (`LIDAR_OBSERVABILITY`) | `scripts/tests/test_open_sky_scenario.py` | `track open_sky_promise == true` | - | the open sky's promise taken |
| K76 | execution | `drone_city_nav/src/persistent_dstar_lite_planner_3d_overflight.cpp` (`highestObservedObstacleZM`); `drone_city_nav/src/persistent_dstar_lite_planner_3d_update.cpp` (`holdOverflight`) | `drone_city_nav/tests/persistent_dstar_lite_planner_3d_overflight_test.cpp` | `log PERSISTENT_PLANNER3D source=overflight` | 48 of 967 | the planner's line does not say that its candidate is the leg over the seen |
| K77 | execution | `drone_city_nav/include/drone_city_nav/autopilot_state.hpp` (`autopilotFrameReset`); `drone_city_nav/src/runtime/ros/production_mppi_node_navigation_input.cpp` (`resolveFrameResetByRawWorld`) | `drone_city_nav/tests/px4_autopilot_adapter_test.cpp` | `log LIDAR3D_FRAME_RESET`; `log LOCAL_POSITION frame_reset_resolved=true` | 7 | |
| K78 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`evaluateMppiSpeedPolicy`) | `drone_city_nav/tests/mppi_speed_policy_test.cpp` | `track limiter == route_endpoint` | 859 of 953 | a standing law of the endpoint's limiter; not told apart from the endpoint's other bounds |
| K79 | execution | `drone_city_nav/src/execution_route_snapshot_3d_internal.hpp` (`kTerminalBoundaryToleranceM`); `drone_city_nav/src/finite_execution_path_3d.cpp` (`withinTerminalBoundary`) | `drone_city_nav/tests/execution_route_snapshot_3d_certification_test.cpp` | `value route_endpoint_exceeded` | 41 | |
| K81 | execution | `drone_city_nav/src/obstacle_memory_transport_3d.cpp` (`maximum_snapshot_period_s`) | `drone_city_nav/tests/obstacle_memory_transport_policy_3d_test.cpp` | `log ONLINE_OCCUPANCY3D_UPDATE dirty_since_base=0 snapshot=true` | 967 | |
| K82 | execution | `drone_city_nav/src/runtime/ros/production_mppi_execution_holds.cpp` (`publishNoExecutablePathHold`) | `drone_city_nav/tests/execution_supervisor_hold_3d_test.cpp` | `log GOAL_CAPTURE route_horizon_revoked=true` | 274 | |
| K83 | execution | `drone_city_nav/src/mppi/mppi_control_sequence.cpp` (`straightConnectorDurationS`) | `drone_city_nav/tests/mppi_control_sequence_test.cpp` | `track control_selection == route_directed_candidate` | 953 of 953 | the connector's duration is in no record |
| K84 | execution | `drone_city_nav/src/mission_waypoint_acknowledgement_admission.cpp` (`kNodeClockStepToleranceNs`) | `drone_city_nav/tests/mission_waypoint_acknowledgement_admission_test.cpp` | `log MISSION_WAYPOINT_REACHED` | 835 | |
| K85 | execution | `drone_city_nav/src/execution_evidence_3d_lidar.cpp` (`latestSensorClearSightValid`); `drone_city_nav/src/runtime/planning_cycle_coordinator_3d.cpp` (`selectTarget`) | `drone_city_nav/tests/latest_sensor_obstacle_scan_test.cpp` | `log UNSEEN_MOTION` | 471 | |
| K86 | execution | `drone_city_nav/src/runtime/ros/production_mppi_node_execution_stop.cpp` (`publishStopExecution`) | `drone_city_nav/tests/execution_supervisor_stop_3d_test.cpp` | `log STOP_EXECUTION published=false` | 932 of 954 | |
| K87 | execution | `drone_city_nav/include/drone_city_nav/moving_body_tracker_3d.hpp` (`MovingBody3D`); `drone_city_nav/include/drone_city_nav/mppi/mppi_control_sequence.hpp` (`gazeRestHeading`) | `drone_city_nav/tests/moving_body_tracker_3d_test.cpp` | `track gaze_rule == body` | 341 of 953 | |
| K88 | execution | `drone_city_nav/include/drone_city_nav/latest_sensor_obstacle_scan.hpp` (`LatestSensorObstacleScanBuildResult`); `drone_city_nav/src/latest_sensor_obstacle_scan_ros.cpp` (`sky_open`) | `scripts/tests/test_open_sky_scenario.py` | `log LIDAR3D_CURRENT_SCAN sky_open=true` | 18 of 441 | |
| K89 | execution | `drone_city_nav/include/drone_city_nav/horizon_renewal_promise.hpp` (`HorizonRenewalPromise`); `drone_city_nav/src/mppi_offboard_node.cpp` (`HORIZON_RENEWAL`) | `drone_city_nav/tests/execution_horizon_contract_ros_test.cpp` | `track renewal_promise_s > 0.2`; `log HORIZON_RENEWAL overdue=true` | - | the promise over its floor, charged as latency |
| K98 | execution | `drone_city_nav/src/mppi_offboard_node.cpp` (`unavailable_path_braking_acceleration_mps2_`); `drone_city_nav/include/drone_city_nav/px4_offboard_setpoint_io.hpp` (`buildTurningPositionTrajectorySetpoint`) | `drone_city_nav/tests/px4_offboard_setpoint_io_test.cpp` | `log FINITE_EXECUTION_PATH unavailable=true` | 893 | |
| K99 | execution | `drone_city_nav/include/drone_city_nav/local_hold_pin.hpp` (`RestAnchor`); `drone_city_nav/src/mppi_offboard_node_horizon.cpp` (`restPlace`) | `drone_city_nav/tests/local_hold_pin_test.cpp` | `log REST_ANCHOR kept=true` | 1 | |
| K100 | execution | `drone_city_nav/src/mppi/mppi_control_sequence.cpp` (`buildGuideDirectedSeed`) | `drone_city_nav/tests/mppi_control_sequence_test.cpp` | `track control_selection == route_directed_candidate` | 953 of 953 | the seed's bound is in no record (tools/reference_overspeed.py reads its effect) |
| K101 | execution | `drone_city_nav/src/visual_inertial_odometry_update.cpp` (`fast_rotor_drag_1ps`) | `drone_city_nav/tests/visual_inertial_odometry_test.cpp` | `field VISUAL_INERTIAL_ODOMETRY fast_drag_readings > 0` | 5 of 5 | with K21: no field counts the drag's readings, slow or fast |
| K102 | execution | `drone_city_nav/launch/sensor_profile.py` (`unaided_range_bound`); `drone_city_nav/src/visual_inertial_odometry_node_class.hpp` (`unaided_range_pub_`) | `scripts/tests/test_hybrid_profile.py` | `field VISUAL_INERTIAL_ODOMETRY unaided_path_m > 0` | 188 of 188 | |
| K103 | execution | `drone_city_nav/src/visual_inertial_odometry.cpp` (`accelerometer_from_mass_centre_m`) | `drone_city_nav/tests/visual_inertial_odometry_test.cpp` | `shared K21` | 5 of 5 | |
| K104 | execution | `flight_supervisor/src/main.rs` (`Supervisor`); `flight_supervisor/src/ladder.rs` (`declare`) | `scripts/tests/test_flight_supervisor_process.py` | `log FLIGHT_SUPERVISOR started` | 441 | |
| K105 | execution | `drone_city_nav/include/drone_city_nav/dead_reckoning_landing.hpp` (`LandingStanding`) | `drone_city_nav/tests/dead_reckoning_landing_test.cpp` | `shared K30` | 727 | |
| K106 | tool | `scripts/px4_parameter_runtime.sh` | `scripts/tests/test_run_drone_nav_sim_launch_contract.py` | - | - | a parameter of the simulated autopilot |
| K107 | execution | `drone_city_nav/src/lidar_loop_closure.cpp` (`LIDAR_LOOP_CLOSURE`); `drone_city_nav/include/drone_city_nav/lidar_loop_closure.hpp` (`LidarLoopClosureConfig`) | `drone_city_nav/tests/lidar_loop_closure_test.cpp`; `scripts/tests/test_lidar_loop_closure.py` | `log LIDAR_LOOP_CLOSURE outcome=*` | 202 | |
| K108 | document | - | - | - | - | a measured decision not to build |
| K109 | document | - | - | - | - | a measured decision not to build |
| K110 | execution | `drone_city_nav/src/inspection_passes.hpp`; `drone_city_nav/src/survey_mission_node.cpp` (`INSPECTION_VIEWPOINT`) | `drone_city_nav/tests/inspection_passes_test.cpp`; `scripts/tests/test_inspection_faces_process.py` | `log INSPECTION_VIEWPOINT index=*` | 53 | |
| K111 | execution | `drone_city_nav/src/route_application/route_activation_coordinator_3d.cpp` (`residentWorldAdmissibleForCommit3D`) | `drone_city_nav/tests/route_activation_coordinator_3d_test.cpp` | `log PRODUCTION_MPPI_ROUTE3D activation_status=certified_pending activation_currentness=(resident=false*` | 194 of 967 | |
| K112 | execution | `drone_city_nav/src/persistent_dstar_lite_planner_3d_lattice.cpp` (`placeNode`) | `drone_city_nav/tests/persistent_dstar_lite_planner_3d_refinement_test.cpp` | `field PERSISTENT_PLANNER3D nodes_placed_vertically > 0` | 11 of 11 | no field counts the nodes moved along the vertical |
| K113 | execution | `drone_city_nav/src/persistent_dstar_lite_planner_3d_lattice.cpp` (`placeNode`); `drone_city_nav/src/persistent_dstar_lite_planner_3d_lattice_edges.cpp` (`forgetEdgeCost`) | `drone_city_nav/tests/persistent_dstar_lite_planner_3d_refinement_test.cpp` | `field PERSISTENT_PLANNER3D nodes_moved > 0` | 11 of 11 | |
| K114 | document | - | - | - | - | withdrawn on 2026-12-11 |
| K115 | execution | `drone_city_nav/src/persistent_dstar_lite_planner_3d_feasible_search.cpp` (`meetingPath`) | `drone_city_nav/tests/persistent_dstar_lite_planner_3d_feasibility_test.cpp` | `field PERSISTENT_PLANNER3D feasibility_meetings > 0` | 421 of 436 | |
| K116 | execution | `drone_city_nav/src/lidar_loop_closure.cpp` (`applied`); `drone_city_nav/include/drone_city_nav/lidar_loop_closure.hpp` (`LidarLoopClosureConfig`) | `drone_city_nav/tests/lidar_loop_closure_test.cpp` | `log LIDAR_LOOP_CLOSURE outcome=accepted` | 133 of 202 | |
| K117 | execution | `drone_city_nav/src/persistent_dstar_lite_planner_3d_update.cpp` (`selectGoalConnection`) | `drone_city_nav/tests/persistent_dstar_lite_planner_3d_feasibility_test.cpp` | `log PERSISTENT_PLANNER3D goal_refined=true` | 52 of 967 | |
| K118 | document | - | - | - | - | withdrawn on the day it was set |
| K119 | execution | `drone_city_nav/src/flight_time_model_3d.cpp` (`segmentTravelTime`) | `drone_city_nav/tests/route_time_parameterization_test.cpp` | `log PRODUCTION_MPPI_ROUTE3D` | 967 | |
| K120 | execution | `drone_city_nav/src/finite_execution_path_3d.cpp` (`rebuildFiniteExecutionPathContinuation3D`) | `drone_city_nav/tests/finite_execution_path_test.cpp` | `log EXECUTION_RETENTION retained=true` | 922 | |
| K121 | execution | `drone_city_nav/src/mission_goal_capture.cpp` (`arrival_heading_rad_`) | `drone_city_nav/tests/mission_goal_capture_test.cpp` | `log MISSION_GOAL_CAPTURE state=latched` | 836 | |
| K122 | execution | `drone_city_nav/src/mppi/mppi_control_sequence.cpp` (`held_route`) | `drone_city_nav/tests/mppi_gaze_test.cpp` | `track gaze_rule == held` | 129 of 953 | |
| K123 | execution | `drone_city_nav/src/persistent_dstar_lite_planner_3d_update.cpp` (`feasibility_start_changed`) | `drone_city_nav/tests/persistent_dstar_lite_planner_3d_feasibility_test.cpp` | `log PERSISTENT_PLANNER3D feasibility_attempted=true` | 958 of 967 | |
| K124 | execution | `drone_city_nav/src/runtime/ros/production_mppi_node_planning_tick.cpp` (`recaptureExecutionInput`) | `drone_city_nav/tests/planning_cycle_coordinator_3d_test.cpp` | `log PLANNING_TICK input_recaptured=true` | 86 | |
| K125 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`maximum_lateral_acceleration_mps2`) | `drone_city_nav/tests/mppi_speed_policy_test.cpp` | `track limiter == curvature` | 936 of 953 | |
| K126 | execution | `drone_city_nav/include/drone_city_nav/mppi/mppi_engine.hpp` (`kHeld`) | `drone_city_nav/tests/mppi_gaze_test.cpp` | `shared K122` | 129 of 953 | |
| K127 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`evaluateMppiSpeedPolicy`) | `drone_city_nav/tests/mppi_speed_policy_test.cpp` | `shared K125` | 936 of 953 | |
| K128 | execution | `drone_city_nav/src/inspection_passes.hpp`; `drone_city_nav/src/survey_mission.hpp` (`SurveyConfig`) | `drone_city_nav/tests/inspection_passes_test.cpp` | `log INSPECTION_PLAN` | 53 | |
| K129 | execution | `drone_city_nav/src/lidar_inertial_odometry_node.cpp` (`outside_velocity_sub_`); `drone_city_nav/launch/localization_profile.py` (`axis_source_overrides`) | `scripts/tests/test_axis_source.py` | `field LIDAR_INERTIAL_ODOMETRY outside_velocity_scans > 0` | 11 of 152 | |
| K130 | execution | `drone_city_nav/src/executed_horizon_clearance_3d.cpp` (`sweptClearanceM`) | `drone_city_nav/tests/executed_horizon_clearance_3d_test.cpp` | `track voxel_readings > 0` | 11 of 11 | |
| K131 | execution | `flight_supervisor/src/area.rs` (`SafetyArea`); `flight_supervisor/src/ladder.rs` (`rung`) | `scripts/tests/test_safety_area.py` | `log FLIGHT_SUPERVISOR outside_s=*` | 6 | |
| K132 | execution | `drone_city_nav/src/inspection_passes.hpp` (`inspectionRange`) | `drone_city_nav/tests/inspection_passes_test.cpp`; `scripts/tests/test_inspection_faces_process.py` | `log INSPECTION_FRAME range_m=*` | 29 | |
| K133 | execution | `drone_city_nav/src/lidar_inertial_odometry.cpp` (`heading_held`); `drone_city_nav/src/lidar_inertial_odometry_node.cpp` (`magnetic_field_topic`) | `scripts/tests/test_axis_source.py` | `field LIDAR_INERTIAL_ODOMETRY outside_heading_scans > 0` | 0 of 6 | acts on a lidar set that carries the camera block's magnetometer; the flights with the signature carry none: not verified by a kept flight |
| K134 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`evaluateMppiSpeedPolicy`) | `drone_city_nav/tests/mppi_speed_policy_terminal_test.cpp` | `track limiter == goal` | 825 of 953 | |
| K135 | tool | `scripts/run_drone_nav_sim.sh` (`launch_wait_s`) | `scripts/tests/test_run_drone_nav_sim_launch_contract.py` | - | - | the flight script's waits |
| K136 | execution | `drone_city_nav/include/drone_city_nav/local_hold_pin.hpp` (`RestingEstimate`); `drone_city_nav/src/mppi_offboard_node.cpp` (`PRE_ARM_HOLD`) | `drone_city_nav/tests/local_hold_pin_test.cpp` | `log PRE_ARM_HOLD estimate_moving=true` | - | no stream before a flight while the estimate moves |
| K96 | execution | `drone_city_nav/src/persistent_dstar_lite_planner_3d_lattice_edges.cpp` (`setRefinementLeft`) | `drone_city_nav/tests/persistent_dstar_lite_planner_3d_test.cpp` | `field PERSISTENT_PLANNER3D edges_left_to_refinement_budget > 0` | 426 of 441 | |
| K90 | execution | `drone_city_nav/src/mppi_offboard_node.cpp` (`FAILSAFE_LADDER`); `flight_supervisor/src/ladder.rs` (`declare`) | `drone_city_nav/tests/supervised_rung_test.cpp` | `log FAILSAFE_LADDER rung=1`; `log FAILSAFE_LADDER rung=2` | 10 | |
| K91 | execution | `drone_city_nav/src/mppi_offboard_node.cpp` (`StackExternalMode`); `drone_city_nav/src/mppi_offboard_node_external_mode.hpp` | `scripts/tests/test_pilot_authority_contract.py` | `log PX4_EXTERNAL_MODE registered=true` | 0 | a switch of the launch (`PX4_EXTERNAL_MODE=true`) no kept flight sets: not verified by a kept flight |
| K92 | execution | `drone_city_nav/src/stereo_loop_closure.cpp` (`VIO_LOOP_CLOSURE`) | `drone_city_nav/tests/stereo_loop_closure_test.cpp` | `log VIO_LOOP_CLOSURE outcome=*` | 129 | |
| K93 | document | `tools/lio/closure_gates.cpp`; `tools/estimate_error.py` | - | - | - | a measured statement |
| K50 | document | - | - | - | - | references measured on recordings |
| K27 | execution | `drone_city_nav/src/executed_horizon_clearance_3d.cpp`; `drone_city_nav/include/drone_city_nav/executed_horizon_clearance_3d.hpp` (`ConstrainedHorizonSample3D`) | `drone_city_nav/tests/executed_horizon_clearance_3d_test.cpp` | `track height_error_readings > 0` | - | the owner's row; the body half a metre lower or higher bounded the clearance |
| K7 | document | `drone_city_nav/include/drone_city_nav/stereo_void_frame.hpp` | `drone_city_nav/tests/stereo_void_frame_test.cpp` | - | - | a measured figure |
| K8 | execution | `drone_city_nav/src/visual_inertial_odometry_node_class.hpp` (`maximum_unaided_ns_`) | `drone_city_nav/tests/visual_inertial_odometry_test.cpp` | `log VISUAL_INERTIAL_ODOMETRY healthy=false` | 519 | |
| K9 | execution | `drone_city_nav/src/mppi_speed_policy.cpp` (`measuredSensorContract`); `drone_city_nav/src/stereo_depth_node_match.cpp` (`sensorFrameShare`) | `drone_city_nav/tests/sensor_braking_contract_3d_test.cpp` | `track sensor_frame_share < 1` | - | the frame took something off the configured range |
| K10 | document | `drone_city_nav/config/urban_mvp.yaml` | `drone_city_nav/tests/obstacle_memory_3d_test.cpp` | - | - | a switch that stays off (`decayed_total=0` in `LIDAR3D_MEMORY`) |

Counted on 2026-12-26 over 968 kept flights (404 of them counted flights).

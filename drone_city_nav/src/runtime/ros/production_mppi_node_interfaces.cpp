#include "drone_city_nav/mppi/static_route_handoff.hpp"
#include "drone_city_nav/sensor_braking_contract_3d.hpp"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <exception>
#include <string>
#include <utility>

#include "execution_horizon_assembler_3d.hpp"
#include "mppi_controller_3d.hpp"
#include "planning_cycle_coordinator_3d.hpp"
#include "production_mppi_diagnostics.hpp"
#include "production_mppi_node.hpp"
#include "production_mppi_raw_input_internal.hpp"
#include "raw_world_ingress_ros_3d.hpp"
#include "route_activation_coordinator_3d.hpp"
#include "route_materializer_3d.hpp"
#include "world_pipeline_3d.hpp"

namespace drone_city_nav {

void ProductionMppiNode::initializeRuntimeInterfaces(
    StaticWorldResources3D&& static_world_resources) {
  const WorldPipeline3D::ProcessingFailureHandler world_failure_handler =
      [this](const std::exception_ptr& failure) {
        try {
          std::rethrow_exception(failure);
        } catch (const std::exception& error) {
          RCLCPP_ERROR(get_logger(), "WORLD_PIPELINE3D failure: %s", error.what());
        } catch (...) {
          RCLCPP_ERROR(get_logger(), "WORLD_PIPELINE3D failure: unknown exception");
        }
      };
  if (config_.world.use_static_map) {
    world_pipeline_ = std::make_unique<WorldPipeline3D>(
        StaticWorldRuntime3D{
            .builder_config =
                StaticWorldBuilderConfig3D{
                    .resources = std::move(static_world_resources),
                    .route_lookahead_m = config_.planning.static_esdf_route_lookahead_m,
                    .roi_halo_m = 40.0,
                    .maximum_distance_m =
                        static_cast<double>(
                            config_.control.mppi.risk.preferred_distance_m) +
                        20.0,
                    .worker_pool = world_worker_pool_.get(),
                },
            .request_provider =
                [this](const StaticWorldRefreshRequest3D& refresh) {
                  return makeStaticWorldBuildRequest3D(refresh);
                },
            .commit_context_provider =
                [this]() { return makeStaticWorldCommitContext3D(); },
            .uploader =
                [this](const WorldEsdfUploadRequest3D& request) {
                  const mppi::EsdfUploadResult upload = mppi_controller_->updateEsdf(
                      mppi::EsdfSnapshot{request.grid, request.distances_m,
                                         request.revision, request.dirty_regions});
                  return WorldEsdfUploadResult3D{
                      .accepted = upload.accepted,
                      .upload_ms = upload.upload_ms,
                      .revision = upload.revision,
                  };
                },
            .update_handler =
                [this](const StaticWorldUpdate3D& update) {
                  handleStaticWorldUpdate3D(update);
                },
        },
        world_failure_handler);
  } else {
    world_pipeline_ = std::make_unique<WorldPipeline3D>(
        ObservedWorldRuntime3D{
            .builder_config =
                ObservedWorldBuilderConfig3D{
                    .local_window = config_.world.no_static_3d_esdf_window,
                    .footprint = config_.world.physical_footprint,
                    .preferred_distance_m = static_cast<double>(
                        config_.control.mppi.risk.preferred_distance_m),
                    .update_rate_hz = config_.world.no_static_3d_esdf_update_rate_hz,
                    .worker_pool = world_worker_pool_.get(),
                },
            .request_provider =
                [this](std::shared_ptr<const ProductionMppiRawWorld3D> raw_world) {
                  return makeObservedWorldBuildRequest3D(std::move(raw_world));
                },
            .uploader =
                [this](const WorldEsdfUploadRequest3D& request) {
                  const mppi::EsdfUploadResult upload = mppi_controller_->updateEsdf(
                      mppi::EsdfSnapshot{request.grid, request.distances_m,
                                         request.revision, request.dirty_regions});
                  return WorldEsdfUploadResult3D{
                      .accepted = upload.accepted,
                      .upload_ms = upload.upload_ms,
                      .revision = upload.revision,
                  };
                },
            .evidence_handler =
                [this](const ObservedWorldEvidenceChange3D& change) {
                  handleObservedWorldEvidenceChange3D(change);
                },
            .update_handler =
                [this](const ObservedWorldUpdate3D& update) {
                  handleObservedWorldUpdate3D(update);
                },
            .now =
                [this]() {
                  return std::chrono::steady_clock::time_point{
                      std::chrono::nanoseconds{get_clock()->now().nanoseconds()}};
                },
        },
        world_failure_handler);
  }
  raw_world_ingress_ = std::make_unique<RawWorldIngressRos3D>(
      *world_pipeline_,
      RawWorldIngressRosConfig3D{
          .producer_epoch = production_mppi_raw_input_detail::producerEpochConfig(
              config_.world.maximum_esdf_age_ms,
              config_.execution.stale_esdf_execution_window_ms),
          .frame_id = config_.world.frame_id,
      });
  RouteMaterializerConfig3D route_materializer_config{
      .route_envelope = config_.planning.route_envelope,
      .future_route_connector = config_.planning.future_route_connector,
      .route_geometry = config_.planning.static_route_geometry,
      .physical_footprint = config_.world.physical_footprint,
      .flight_envelope = config_.world.flight_envelope,
      .route_extension = config_.planning.static_route_extension,
      .passage_volume = config_.planning.cooperative_passage_volume,
      .cooperative_passage_route = config_.planning.cooperative_passage_route,
      .critical_distance_m =
          static_cast<double>(config_.control.mppi.risk.critical_distance_m),
      .preferred_distance_m =
          static_cast<double>(config_.control.mppi.risk.preferred_distance_m),
      .worker_pool = planning_worker_pool_.get(),
      .cooperative_traffic_enabled = config_.planning.cooperative_traffic_enabled,
  };
  RouteActivationCoordinatorConfig3D route_activation_config{
      .trajectory_compiler =
          RouteTrajectoryCompilerConfig3D{
              .trajectory =
                  TrajectoryCompilerConfig3D{
                      .unconstrained_speed_mps =
                          config_.control.speed_policy.cruise_speed_mps,
                      .constrained_speed_mps =
                          config_.planning.constrained_route_speed_limit_mps,
                      .maximum_lateral_acceleration_mps2 =
                          config_.control.speed_policy
                              .maximum_lateral_acceleration_mps2,
                      .minimum_continuous_turn_alignment =
                          config_.planning.future_route_connector
                              .minimum_continuous_turn_alignment,
                      .time_model =
                          FlightTimeModel3D{
                              .maximum_horizontal_speed_mps = std::min(
                                  {config_.control.speed_policy.cruise_speed_mps,
                                   config_.control.speed_policy
                                       .absolute_speed_limit_mps,
                                   static_cast<double>(
                                       config_.control.mppi.dynamics
                                           .maximum_horizontal_speed_mps)}),
                              .maximum_vertical_speed_mps =
                                  static_cast<double>(config_.control.mppi.dynamics
                                                          .maximum_vertical_speed_mps),
                              .maximum_translational_speed_mps = static_cast<double>(
                                  config_.control.mppi.dynamics
                                      .maximum_translational_speed_mps),
                              .maximum_horizontal_acceleration_mps2 =
                                  static_cast<double>(
                                      config_.control.mppi.dynamics
                                          .maximum_horizontal_acceleration_mps2),
                              .maximum_vertical_acceleration_mps2 = static_cast<double>(
                                  config_.control.mppi.dynamics
                                      .maximum_vertical_acceleration_mps2),
                              .maximum_control_jerk_mps3 =
                                  static_cast<double>(config_.control.mppi.dynamics
                                                          .maximum_control_jerk_mps3),
                              .maximum_yaw_acceleration_radps2 = static_cast<double>(
                                  config_.control.mppi.dynamics
                                      .maximum_yaw_acceleration_radps2),
                              .maximum_yaw_rate_radps = static_cast<double>(
                                  config_.control.mppi.dynamics.maximum_yaw_rate_radps),
                          },
                      .physical_footprint = config_.world.physical_footprint,
                      .tracking_error_tube = config_.control.tracking_error_tube,
                  },
              .passage_volume = config_.planning.cooperative_passage_volume,
          },
      .route_extension = config_.planning.static_route_extension,
      .successor_improvement = config_.planning.route_successor_improvement,
      .flight_envelope = config_.world.flight_envelope,
      .route_tracking = config_.planning.route_tracking_policy,
      .physical_footprint = config_.world.physical_footprint,
      .certified_splice = config_.planning.certified_route_splice,
      .validation_policy = config_.execution.validation_policy,
      .route_risk =
          RouteRiskPolicy3D{
              .critical_distance_m =
                  static_cast<double>(config_.control.mppi.risk.critical_distance_m),
              .preferred_distance_m =
                  static_cast<double>(config_.control.mppi.risk.preferred_distance_m),
          },
      .dynamic_handoff_validator =
          mppi::makeMppiDynamicHandoffValidator3D(config_.control.mppi),
      .cruise_speed_mps = config_.control.speed_policy.cruise_speed_mps,
      .maximum_control_feedback_age_ms =
          config_.execution.maximum_control_feedback_age_ms,
  };
  planning_cycle_coordinator_ = std::make_unique<PlanningCycleCoordinator3D>(
      execution_supervisor_,
      PlanningCycleCoordinatorConfig3D{
          .route_execution =
              RouteExecutionSelectorConfig3D{
                  .physical_footprint = config_.world.physical_footprint,
                  .flight_envelope = config_.world.flight_envelope,
                  .route_tracking = config_.planning.route_tracking_policy,
                  .route_cross_track_constraints_enabled =
                      config_.planning.optional_constraints
                          .route_cross_track_constraints_enabled,
                  .route_tracking_tube_constraints_enabled =
                      config_.planning.optional_constraints
                          .route_tracking_tube_constraints_enabled,
                  // The scan is checked along the route for the distance the
                  // vehicle needs to react to an obstacle at its absolute
                  // speed limit: latency, stopping distance and the physical
                  // margin the sensor braking contract keeps.
                  .latest_sensor_route_lookahead_m =
                      assessSensorBrakingContract3D(
                          config_.control.speed_policy.sensor_braking_contract,
                          config_.control.speed_policy.stopping_capability,
                          config_.control.speed_policy.absolute_speed_limit_mps)
                          .required_detection_range_m,
              },
          .liveness = config_.planning.liveness,
          .route_progress =
              config_.planning.route_stall_recovery_enabled
                  ? std::optional<RouteProgressConfig3D>{config_.planning
                                                             .route_progress}
                  : std::nullopt,
          .goal_capture = config_.planning.mission_goal_capture,
          .route_envelope = config_.planning.route_envelope,
          .constrained_route_control = config_.control.constrained_route,
          .speed_policy = config_.control.speed_policy,
          .rollout_budget = config_.control.rollout_budget,
          .cooperative_timing = config_.planning.cooperative_passage_timing,
          .cooperative_yield = config_.planning.cooperative_passage_yield,
          .flight_envelope = config_.world.flight_envelope,
          .dynamics = config_.control.mppi.dynamics,
          .physical_footprint = config_.world.physical_footprint,
          // A sample of the executing horizon constrains the reference speed
          // once the tube law there admits less than cruise: below cruise
          // times the tube response time the clearance binds, above it the
          // limiter could never bite. Nothing else defines "close".
          .executed_horizon_constraint_clearance_m =
              config_.control.speed_policy.cruise_speed_mps *
              config_.control.tracking_error_tube.response_time_s,
          .vehicle_id = config_.planning.vehicle_id,
          .horizon_steps = config_.control.mppi.steps,
          .route_constraint_diagnostics_distance_m =
              config_.diagnostics.route_constraint_distance_m,
          .cooperative_traffic_enabled = config_.planning.cooperative_traffic_enabled,
          .route_progress_replan_enabled =
              config_.planning.optional_constraints.route_progress_replan_enabled,
          .route_cross_track_constraints_enabled =
              config_.planning.optional_constraints
                  .route_cross_track_constraints_enabled,
          .stochastic_trajectory_selection_enabled =
              config_.planning.optional_constraints
                  .stochastic_trajectory_selection_enabled,
      });
  execution_horizon_assembler_ =
      std::make_unique<ExecutionHorizonAssembler3D>(ExecutionHorizonAssemblerConfig3D{
          .flight_envelope = config_.world.flight_envelope,
          .finite_horizon = config_.execution.finite_horizon,
          .maximum_assembly_ms = config_.execution.maximum_assembly_ms,
          .sensor_braking_contract =
              config_.control.speed_policy.sensor_braking_contract,
          .stopping_capability = config_.control.speed_policy.stopping_capability,
          .absolute_speed_limit_mps =
              config_.control.speed_policy.absolute_speed_limit_mps,
          .body_radius_m = config_.world.physical_footprint.body_radius_m,
          .unseen_travel_allowance_m = config_.world.physical_footprint.radius_m -
                                       config_.world.physical_footprint.body_radius_m,
      });
  route_lifecycle_coordinator_ = std::make_unique<RouteLifecycleCoordinator3D>(
      execution_supervisor_,
      RouteLifecycleCoordinatorConfig3D{
          .planner =
              RoutePlannerConfig3D{
                  .planner = config_.planning.persistent_planner,
                  .extension = config_.planning.static_route_extension,
                  .route_sampling_step_m = config_.planning.route_sampling_step_m,
                  .cruise_speed_mps = config_.control.speed_policy.cruise_speed_mps,
              },
          .materializer = route_materializer_config,
          .activation = std::move(route_activation_config),
          .extension = config_.planning.static_route_extension,
          .search_retry = config_.planning.static_route_search_retry,
          .flight_envelope = config_.world.flight_envelope,
          .static_route_lookahead_m = config_.planning.static_esdf_route_lookahead_m,
          .tracking_world_refresh_margin_m =
              config_.planning.static_tracking_esdf_refresh_margin_m,
          .observed_world = !config_.world.use_static_map,
          .vehicle_state_provider =
              [this]() {
                const auto lock = evidence_boundary_.input();
                // A route search needs where the vehicle is and how fast it
                // moves, the same authority world construction needs; the
                // heading and yaw-rate authorities belong to execution.
                // Judged by the full contract, the first search waited for
                // the heading to settle at the end of the takeoff climb and
                // the vehicle then held at the start for the search it could
                // have run during the climb.
                const std::shared_ptr<const ExecutionPlan3D> execution =
                    execution_supervisor_.plan();
                return RoutePlannerVehicleState3D{
                    .position = Point3{navigation_.state.x, navigation_.state.y,
                                       navigation_.state.z},
                    .velocity = Vec3{navigation_.state.vx, navigation_.state.vy,
                                     navigation_.state.vz},
                    .valid = navigation_.world_state_authoritative &&
                             !navigation_revision_exhausted_ &&
                             !navigation_frame_reset_unresolved_,
                    .route_available =
                        execution != nullptr && execution->route() != nullptr,
                };
              },
          .activation_snapshot_provider =
              [this]() { return captureRouteActivationSnapshot3D(); },
          .activation_commit_boundary =
              [this](PreparedRouteActivation3D prepared,
                     const RouteActivationCommitOperation3D& commit) {
                RouteActivationCommitResult3D committed;
                {
                  const auto lock = evidence_boundary_.evidence();
                  WorldPipeline3D::ResidentLease resident =
                      world_pipeline_->lockResident();
                  const std::shared_ptr<const ProductionNavigationObjectiveState>
                      objective_state = navigationObjectiveState();
                  committed =
                      commit(std::move(prepared),
                             RouteActivationCommitContext3D{
                                 .resident_world = resident.world(),
                                 .objective = objective_state != nullptr
                                                  ? objective_state->objective
                                                  : nullptr,
                                 .raw_world = world_pipeline_->latestRawWorld(),
                                 .minimum_tracking_route_mission_epoch =
                                     objective_state != nullptr
                                         ? objective_state
                                               ->minimum_tracking_route_mission_epoch
                                         : 0U,
                                 .minimum_tracking_route_sample_sequence =
                                     objective_state != nullptr
                                         ? objective_state
                                               ->minimum_tracking_route_sample_sequence
                                         : 0U,
                             });
                }
                latest_route_pipeline_event_.store(
                    std::make_shared<const ProductionRouteActivationResult3D>(
                        committed.result),
                    std::memory_order_release);
                return committed;
              },
          .tracking_context_provider =
              [this]() {
                const std::shared_ptr<const ProductionNavigationObjectiveState> state =
                    navigationObjectiveState();
                if (state == nullptr) {
                  return RouteLifecycleTrackingContext3D{};
                }
                return RouteLifecycleTrackingContext3D{
                    .objective = state->objective,
                    .minimum_route_mission_epoch =
                        state->minimum_tracking_route_mission_epoch,
                    .minimum_route_sample_sequence =
                        state->minimum_tracking_route_sample_sequence,
                };
              },
          .replan_snapshot_provider =
              [this]() {
                RouteLifecycleReplanSnapshot3D snapshot;
                {
                  const auto input_lock = evidence_boundary_.input();
                  snapshot.navigation = navigation_;
                }
                const std::shared_ptr<const ProductionNavigationObjectiveState>
                    objective_state = navigationObjectiveState();
                if (objective_state != nullptr) {
                  snapshot.objective = objective_state->objective;
                }
                const std::shared_ptr<const ExecutionPlan3D> execution =
                    execution_supervisor_.plan();
                snapshot.committed_route_generation =
                    execution != nullptr ? execution->routeGenerationHighWater() : 0U;
                // The resident route, where the vehicle stands on it and where
                // its suffix is blocked: a replacement of a route blocked far
                // ahead stitches onto the prefix before the block.
                if (const CertifiedRouteSuffix3D* const active_route =
                        execution != nullptr ? execution->route() : nullptr;
                    active_route != nullptr && active_route->geometry != nullptr &&
                    active_route->geometry->route != nullptr) {
                  snapshot.active_route = std::shared_ptr<const CertifiedRouteSuffix3D>{
                      execution, active_route};
                  const RouteProjection3D projection =
                      projectOntoRoute3DWithinStationWindow(
                          *active_route->geometry->route,
                          Point3{snapshot.navigation.state.x,
                                 snapshot.navigation.state.y,
                                 snapshot.navigation.state.z},
                          active_route->progress.station_m,
                          active_route->endStationM());
                  if (projection.valid) {
                    snapshot.route_projection = RouteProgressProjection3D{
                        .valid = true,
                        .station_m = projection.station_m,
                        .total_length_m = active_route->endStationM(),
                        .remaining_m = projection.remaining_m,
                        .cross_track_m = projection.distance_m,
                        .point = {projection.point.x, projection.point.y},
                    };
                  }
                  const double blocked_station_m =
                      observed_route_blocked_station_m_.load(std::memory_order_acquire);
                  if (std::isfinite(blocked_station_m)) {
                    snapshot.blocked_station_m = blocked_station_m;
                  }
                }
                {
                  WorldPipeline3D::ResidentLease resident =
                      world_pipeline_->lockResident();
                  snapshot.resident_world = resident.world();
                  snapshot.world_telemetry = resident.telemetry();
                  if (snapshot.resident_world != nullptr) {
                    snapshot.resident_planner_world =
                        captureResidentPlannerWorld3D(*snapshot.resident_world);
                  }
                }
                snapshot.latest_raw_world = world_pipeline_->latestRawWorld();
                snapshot.blocked_raw_revision =
                    observed_route_blocked_raw_revision_.load(
                        std::memory_order_acquire);
                if (objective_state != nullptr) {
                  snapshot.minimum_route_mission_epoch =
                      objective_state->minimum_tracking_route_mission_epoch;
                  snapshot.minimum_route_sample_sequence =
                      objective_state->minimum_tracking_route_sample_sequence;
                }
                snapshot.stamp_ns = get_clock()->now().nanoseconds();
                return snapshot;
              },
          .world_refresh_requester =
              [this](const std::uint64_t base_generation,
                     const RouteLifecycleWorldRefreshPurpose3D purpose) {
                const StaticWorldRefreshRequest3D refresh =
                    world_pipeline_->requestStaticRefresh(
                        base_generation,
                        purpose ==
                                RouteLifecycleWorldRefreshPurpose3D::kTrackingObjective
                            ? StaticWorldRefreshPurpose3D::kTrackingObjective
                            : StaticWorldRefreshPurpose3D::kRouteExtension);
                return RouteLifecycleWorldRefreshResult3D{
                    .sequence = refresh.sequence,
                    .base_route_generation = refresh.base_route_generation,
                };
              },
          .stamp_provider = [this]() { return get_clock()->now().nanoseconds(); },
          .update_handler =
              [this](RouteLifecycleUpdate3D update) {
                processRouteSearch3D(std::move(update));
              },
          .rejection_handler =
              [this](const RoutePlanningRejection3D& rejection) {
                handleRoutePlanningRejection3D(rejection);
              },
          .replan_outcome_handler =
              [this](const RouteLifecycleReplanOutcome3D& outcome) {
                logRouteLifecycleReplanOutcome3D(outcome);
              },
          .tracking_followup_handler =
              [this](const RouteLifecycleTrackingFollowup3D& followup) {
                RCLCPP_INFO(get_logger(),
                            "STATIC_ROUTE_SHADOW status=followup_required "
                            "required_epoch=%" PRIu64 " required_sample=%" PRIu64
                            " resident_epoch=%" PRIu64 " resident_sample=%" PRIu64,
                            followup.required_mission_epoch,
                            followup.required_sample_sequence,
                            followup.resident_objective.mission_epoch,
                            followup.resident_objective.sample_sequence);
                requestRouteRelease(RouteReleaseReason3D::kObjectiveChanged);
              },
          .failure_handler =
              [this](const std::exception_ptr failure) {
                try {
                  std::rethrow_exception(failure);
                } catch (const std::exception& error) {
                  RCLCPP_ERROR(get_logger(),
                               "ROUTE_LIFECYCLE_COORDINATOR3D failure: %s",
                               error.what());
                } catch (...) {
                  RCLCPP_ERROR(
                      get_logger(),
                      "ROUTE_LIFECYCLE_COORDINATOR3D failure: unknown exception");
                }
              },
      });

  input_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  // Large sensor evidence messages must not compete with continuously ready PX4
  // navigation inputs. Evidence admission has its own commit mutex and may run
  // concurrently with the lightweight input callbacks.
  sensor_evidence_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  world_input_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  planning_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions input_subscription_options;
  input_subscription_options.callback_group = input_callback_group_;
  rclcpp::SubscriptionOptions sensor_evidence_subscription_options;
  sensor_evidence_subscription_options.callback_group = sensor_evidence_callback_group_;
  rclcpp::SubscriptionOptions world_subscription_options;
  world_subscription_options.callback_group = world_input_callback_group_;
  const auto sensor_qos = rclcpp::SensorDataQoS{};
  autopilot_state_source_ = std::make_unique<AutopilotStateSource>(
      *this, config_.world.px4_map_transform,
      AutopilotStateTopics{
          .local_state = config_.world.topics.px4_local_position,
          .status = config_.execution.topics.px4_vehicle_status,
          .ground_contact = config_.execution.topics.px4_vehicle_land_detected,
      },
      sensor_qos,
      AutopilotStateCallbacks{
          .local_state =
              [this](const AutopilotLocalState& sample) {
                // Roadmap item 36: the sample waits for the tick a step after
                // its stamp under the step acknowledgement (held_inputs_).
                const std::int64_t stamp_ns =
                    static_cast<std::int64_t>(sample.timestamp_sample_us) * 1'000;
                if (!holdInput(stamp_ns, [this, sample] { onLocalState(sample); })) {
                  onLocalState(sample);
                }
              },
          .status =
              [this](const AutopilotStatus& status) { onAutopilotStatus(status); },
          .ground_contact =
              [this](const AutopilotGroundContact& contact) {
                onGroundContact(contact);
              },
      },
      input_subscription_options, input_subscription_options);
  navigation_readiness_sub_ = create_subscription<std_msgs::msg::Bool>(
      config_.world.topics.navigation_readiness,
      rclcpp::QoS{1}.reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        onNavigationReadiness(*message);
      },
      input_subscription_options);

  const std::string& raw_snapshot_3d_topic =
      config_.world.topics.raw_obstacle_snapshot_3d;
  const std::string& raw_delta_3d_topic = config_.world.topics.raw_obstacle_delta_3d;
  if (!config_.world.use_static_map) {
    raw_snapshot_3d_sub_ = create_subscription<msg::RawObstacleSnapshot3D>(
        raw_snapshot_3d_topic, rclcpp::QoS{1}.reliable().transient_local(),
        [this](msg::RawObstacleSnapshot3D::ConstSharedPtr message,
               const rclcpp::MessageInfo& info) {
          const std::int64_t stamp_ns =
              rclcpp::Time(message->header.stamp).nanoseconds();
          if (!holdInput(stamp_ns, [this, message, info] {
                onRawObstacleSnapshot3D(message, info);
              })) {
            onRawObstacleSnapshot3D(std::move(message), info);
          }
        },
        world_subscription_options);
    raw_delta_3d_sub_ = create_subscription<msg::RawObstacleDelta3D>(
        raw_delta_3d_topic, rclcpp::QoS{1}.best_effort().transient_local(),
        [this](msg::RawObstacleDelta3D::ConstSharedPtr message,
               const rclcpp::MessageInfo& info) {
          const std::int64_t stamp_ns =
              rclcpp::Time(message->header.stamp).nanoseconds();
          if (!holdInput(stamp_ns, [this, message, info] {
                onRawObstacleDelta3D(message, info);
              })) {
            onRawObstacleDelta3D(std::move(message), info);
          }
        },
        world_subscription_options);
  }
  // The pair's readings of its own frame: the light's headroom (roadmap item
  // 17 stage 7), the silent patch, the void, the carried light's output. A
  // topic left empty is not read: the planner of a vehicle that navigates by
  // the lidar reads none of them even with the camera set mounted, where the
  // pair's lamp bounded the lidar's range (r3253: the contract's 14 m read
  // down to 10.9 m under the sun).
  if (!config_.world.topics.light_headroom.empty()) {
    light_headroom_sub_ = create_subscription<std_msgs::msg::Float64>(
        config_.world.topics.light_headroom, rclcpp::SensorDataQoS{},
        [this](const std_msgs::msg::Float64::SharedPtr message) {
          light_headroom_.store(message->data, std::memory_order_relaxed);
          light_headroom_stamp_ns_.store(get_clock()->now().nanoseconds(),
                                         std::memory_order_relaxed);
        },
        sensor_evidence_subscription_options);
  }
  if (!config_.world.topics.silent_range.empty()) {
    silent_range_sub_ = create_subscription<std_msgs::msg::Float64>(
        config_.world.topics.silent_range, rclcpp::SensorDataQoS{},
        [this](const std_msgs::msg::Float64::SharedPtr message) {
          silent_range_.store(message->data, std::memory_order_relaxed);
          silent_range_stamp_ns_.store(get_clock()->now().nanoseconds(),
                                       std::memory_order_relaxed);
        },
        sensor_evidence_subscription_options);
  }
  if (!config_.world.topics.void_range.empty()) {
    void_range_sub_ = create_subscription<std_msgs::msg::Float64>(
        config_.world.topics.void_range, rclcpp::SensorDataQoS{},
        [this](const std_msgs::msg::Float64::SharedPtr message) {
          void_range_.store(message->data, std::memory_order_relaxed);
          void_range_stamp_ns_.store(get_clock()->now().nanoseconds(),
                                     std::memory_order_relaxed);
        },
        sensor_evidence_subscription_options);
  }
  if (!config_.world.topics.carried_light_output.empty()) {
    light_reading_sub_ = create_subscription<std_msgs::msg::Float64>(
        config_.world.topics.carried_light_output, rclcpp::QoS{1}.reliable(),
        [this](const std_msgs::msg::Float64::SharedPtr message) {
          light_reading_.store(message->data, std::memory_order_relaxed);
          light_reading_stamp_ns_.store(get_clock()->now().nanoseconds(),
                                        std::memory_order_relaxed);
        },
        sensor_evidence_subscription_options);
  }
  latest_sensor_obstacle_scan_sub_ = create_subscription<msg::LatestSensorObstacleScan>(
      config_.world.topics.latest_sensor_obstacle_scan, rclcpp::SensorDataQoS{},
      [this](const msg::LatestSensorObstacleScan::SharedPtr message,
             const rclcpp::MessageInfo& info) {
        const std::int64_t stamp_ns = rclcpp::Time(message->header.stamp).nanoseconds();
        if (!holdInput(stamp_ns, [this, message, info] {
              onLatestSensorObstacleScan(*message, info);
            })) {
          onLatestSensorObstacleScan(*message, info);
        }
      },
      sensor_evidence_subscription_options);
  moving_body_evidence_sub_ = create_subscription<msg::MovingBodyEvidence3D>(
      config_.world.topics.moving_body_evidence, rclcpp::SensorDataQoS{},
      [this](const msg::MovingBodyEvidence3D::SharedPtr message) {
        const std::int64_t stamp_ns = rclcpp::Time(message->header.stamp).nanoseconds();
        if (!holdInput(stamp_ns, [this, message] { onMovingBodyEvidence(*message); })) {
          onMovingBodyEvidence(*message);
        }
      },
      sensor_evidence_subscription_options);
  memory_status_sub_ = create_subscription<msg::ObstacleMemoryStatus>(
      config_.world.topics.obstacle_memory_status,
      rclcpp::QoS{1}.reliable().transient_local(),
      [this](const msg::ObstacleMemoryStatus::SharedPtr message) {
        const std::int64_t stamp_ns = rclcpp::Time(message->header.stamp).nanoseconds();
        if (!holdInput(stamp_ns, [this, message] { onMemoryStatus(*message); })) {
          onMemoryStatus(*message);
        }
      },
      world_subscription_options);
  applied_control_sub_ = create_subscription<msg::MppiControlFeedback>(
      config_.execution.topics.applied_control_feedback, rclcpp::QoS{10}.reliable(),
      [this](const msg::MppiControlFeedback::SharedPtr message) {
        onAppliedControl(*message);
      },
      input_subscription_options);
  navigation_objective_sub_ = create_subscription<msg::NavigationObjective>(
      config_.planning.topics.navigation_objective,
      rclcpp::QoS{1}.reliable().transient_local(),
      [this](const msg::NavigationObjective::SharedPtr message) {
        onNavigationObjective(*message);
      },
      input_subscription_options);
  createCooperativeTrafficInterfaces(input_subscription_options);

  // The diagnostics' publishers are made here, in the order they always were,
  // and handed over: the node stays the ROS boundary.
  ProductionMppiDiagnosticsPublishers diagnostics_publishers;
  diagnostics_publishers.path = create_publisher<nav_msgs::msg::Path>(
      config_.diagnostics.topics.path, rclcpp::QoS{1}.reliable());
  diagnostics_publishers.markers =
      create_publisher<visualization_msgs::msg::MarkerArray>(
          config_.diagnostics.topics.markers, rclcpp::QoS{1}.reliable());
  diagnostics_publishers.status = create_publisher<std_msgs::msg::String>(
      config_.diagnostics.topics.status, rclcpp::QoS{10}.best_effort());
  diagnostics_ = std::make_unique<ProductionMppiDiagnostics>(
      config_, get_clock(), get_logger(), std::move(diagnostics_publishers),
      ProductionMppiDiagnosticsSources{
          .mission_goal = mission_goal_,
          .raw_delivery_ms = raw_delivery_ms_,
          .lidar_delivery_ms = lidar_delivery_ms_,
          .last_raw_receive_stamp_ns = last_raw_receive_stamp_ns_,
          .summary =
              [this]() {
                return ProductionMppiSummarySources{
                    .world = world_pipeline_->statistics(),
                    .route_planning = route_lifecycle_coordinator_->statistics(),
                    .planner_update_latency =
                        route_lifecycle_coordinator_->plannerUpdateLatencyStatistics(),
                    .route_lead_time =
                        route_lifecycle_coordinator_->planningLatencyStatistics(),
                    .planning_workers = planning_worker_pool_
                                            ? planning_worker_pool_->snapshot()
                                            : BoundedWorkerPoolSnapshot{},
                    .world_workers = world_worker_pool_ ? world_worker_pool_->snapshot()
                                                        : BoundedWorkerPoolSnapshot{},
                    .horizon_publications =
                        horizon_publications_.load(std::memory_order_relaxed),
                    .horizon_commit_rejections =
                        horizon_commit_rejections_.load(std::memory_order_relaxed),
                    .horizon_supersession_deferrals =
                        horizon_supersession_deferrals_.load(std::memory_order_relaxed),
                    .horizon_supersession_grace_replacements =
                        horizon_supersession_grace_replacements_.load(
                            std::memory_order_relaxed),
                };
              },
      });
  world_readiness_pub_ = create_publisher<std_msgs::msg::Bool>(
      config_.diagnostics.topics.world_readiness,
      rclcpp::QoS{1}.reliable().transient_local());
  planner_health_pub_ = create_publisher<std_msgs::msg::Bool>(
      config_.diagnostics.topics.planner_health,
      rclcpp::QoS{1}.reliable().transient_local());
  navigation_health_pub_ = create_publisher<msg::NavigationHealth>(
      config_.diagnostics.topics.navigation_health,
      rclcpp::QoS{1}.reliable().transient_local());
  navigation_progress_pub_ = create_publisher<msg::NavigationProgress>(
      config_.diagnostics.topics.navigation_progress, rclcpp::QoS{1}.reliable());
  execution_horizon_pub_ = create_publisher<msg::MppiTrajectoryHorizon>(
      config_.execution.topics.execution_horizon, rclcpp::QoS{2}.reliable());
  mission_waypoint_acknowledgement_pub_ =
      create_publisher<msg::MissionWaypointAcknowledgement>(
          config_.execution.topics.mission_waypoint_acknowledgement,
          rclcpp::QoS{32}.reliable().transient_local());
  publishWorldReadiness(false);
  std_msgs::msg::Bool planner_alive;
  planner_alive.data = true;
  planner_health_pub_->publish(planner_alive);
  planner_health_timer_ = create_timer(std::chrono::milliseconds{250}, [this]() {
    std_msgs::msg::Bool heartbeat;
    heartbeat.data = true;
    planner_health_pub_->publish(heartbeat);
  });

  diagnostics_->sink().start();
  route_lifecycle_coordinator_->start();
  world_pipeline_->start();
  if (config_.planning.planning_tick_phase_offset_s > 0.0) {
    planning_start_timer_ = create_timer(
        std::chrono::duration<double>{config_.planning.planning_tick_phase_offset_s},
        [this]() {
          planning_start_timer_->cancel();
          startPlanningTimer();
        },
        planning_callback_group_);
  } else {
    startPlanningTimer();
  }
}

} // namespace drone_city_nav

#include "production_mppi_node_planning_tick_finalize.hpp"

#include "drone_city_nav/mppi/trajectory_reference_adapter_3d.hpp"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <utility>

#include "production_mppi_diagnostics.hpp"
#include "production_mppi_diagnostics_snapshot.hpp"
#include "production_mppi_route_helpers.hpp"

namespace drone_city_nav {
namespace {

template<typename T>
[[nodiscard]] const T* optionalAddress(const std::optional<T>& value) noexcept {
  if (!value.has_value()) {
    return nullptr;
  }
  return std::addressof(value.value());
}

} // namespace

void ProductionMppiNode::finalizePlanningTick(
    const ProductionMppiPlanningTickFinalization& finalization) {
  const mppi::MppiTickInput& input = finalization.input;
  mppi::MppiTickResult& result = finalization.result;
  const std::shared_ptr<const WorldSnapshot3D>& world = finalization.world;
  const ProductionRouteExecutionSelection3D& route_execution =
      finalization.route_execution;
  const std::shared_ptr<const VersionedExecutionInput3D>& execution_input =
      finalization.execution_input;
  const std::shared_ptr<const VersionedLatestSensorEvidence3D>& latest_sensor_evidence =
      finalization.latest_sensor_evidence;
  const ProductionMppiNavigation& navigation = finalization.navigation;
  const std::shared_ptr<const std::vector<mppi::RouteSample3D>>& execution_mppi_route =
      finalization.execution_mppi_route;
  const std::shared_ptr<const std::vector<PassageTraversalId>>&
      execution_selected_passage_traversal_ids =
          finalization.execution_selected_passage_traversal_ids;
  const std::shared_ptr<const ProductionNavigationObjective>& objective =
      finalization.objective;
  const ProductionMppiPredictionError& prediction = finalization.prediction;
  const MppiLivenessResult& liveness = finalization.liveness;
  const MppiSpeedPolicyResult& speed_policy = finalization.speed_policy;
  const RouteProgressUpdate3D& route_progress = finalization.route_progress;
  const MppiEligibleRolloutUpdate& no_eligible_recovery =
      finalization.no_eligible_recovery;
  const MissionGoalCaptureResult& goal_capture = finalization.goal_capture;
  const MppiRolloutBudgetDecision& rollout_budget = finalization.rollout_budget;
  const ProductionMppiCooperativeUpdate& cooperative = finalization.cooperative;
  const RouteProgressProjection3D& route_projection = finalization.route_projection;
  const std::string& target_source = finalization.target_source;
  const std::uint64_t route_generation = finalization.route_generation;
  const std::uint64_t memory_sequence = finalization.memory_sequence;
  const std::int64_t now_ns = finalization.now_ns;
  const double pose_age_ms = finalization.pose_age_ms;
  const double esdf_age_ms = finalization.esdf_age_ms;
  const double observation_age_ms = finalization.observation_age_ms;
  const double control_feedback_age_ms = finalization.control_feedback_age_ms;
  const RouteExecutionStatus3D route_execution_status =
      finalization.route_execution_status;
  const ProductionMppiPlanningState planning_state = finalization.planning_state;
  const ProductionMppiPreviousControlSource previous_control_source =
      finalization.previous_control_source;
  const mppi::RiskTier route_required_risk_tier = finalization.route_required_risk_tier;
  const bool route_usable = finalization.route_usable;
  const bool local_route_stop_is_terminal = finalization.local_route_stop_is_terminal;
  const bool pose_predicted = finalization.pose_predicted;

  if (result.cooperative_acquisition_reseeded) {
    RCLCPP_INFO(get_logger(),
                "COOPERATIVE_SEPARATION_ACQUISITION_RESEED available=%s "
                "positive_progress=%s backward_fallback=%s candidate_index=%zu "
                "head_progress_m=%.3f terminal_progress_m=%.3f separation_gain_m=%.3f "
                "route_generation=%" PRIu64,
                result.cooperative_acquisition_available ? "true" : "false",
                result.cooperative_acquisition_positive_progress ? "true" : "false",
                result.cooperative_acquisition_backward_fallback ? "true" : "false",
                result.cooperative_acquisition_candidate_index,
                static_cast<double>(result.cooperative_acquisition_head_progress_m),
                static_cast<double>(result.cooperative_acquisition_terminal_progress_m),
                static_cast<double>(result.cooperative_acquisition_separation_gain_m),
                route_generation);
  }
  if (result.cooperative_release_reseeded) {
    RCLCPP_INFO(get_logger(),
                "COOPERATIVE_SEPARATION_RELEASE_RESEED route_generation=%" PRIu64,
                route_generation);
  }
  ++tick_sequence_;
  const auto publication_started = std::chrono::steady_clock::now();
  latest_horizon_commit_ms_ = 0.0;
  latest_horizon_assembly_ms_ = 0.0;
  latest_horizon_assemble_ms_ = 0.0;
  latest_horizon_certification_ms_ = 0.0;
  latest_horizon_lock_wait_ms_ = 0.0;
  latest_horizon_revalidation_ms_ = 0.0;
  latest_horizon_wire_ms_ = 0.0;
  latest_publication_started_ = publication_started;
  ProductionMppiExecutionPublication execution = publishExecutionHorizon(
      input, result, *world, route_execution, objective, execution_input,
      latest_sensor_evidence, finalization.offboard_session,
      finalization.offboard_session_receive_stamp_ns, planning_state, now_ns);
  const auto publication_finished = std::chrono::steady_clock::now();
  const ProductionMppiTickPhaseTimings phases{
      .snapshot_ms = finalization.snapshot_ms,
      .capture_ms = finalization.capture_ms,
      .execution_input_ms = finalization.execution_input_ms,
      .cycle_prepare_ms = finalization.cycle_prepare_ms,
      .route_selection_ms = finalization.route_selection_ms,
      .route_clearance_ms = finalization.route_clearance_ms,
      .controller_ms = finalization.controller_ms,
      .publication_ms = std::chrono::duration<double, std::milli>(publication_finished -
                                                                  publication_started)
                            .count(),
      .assembly_ms = latest_horizon_assembly_ms_,
      .assemble_ms = latest_horizon_assemble_ms_,
      .certification_ms = latest_horizon_certification_ms_,
      .lock_wait_ms = latest_horizon_lock_wait_ms_,
      .revalidation_ms = latest_horizon_revalidation_ms_,
      .commit_ms = latest_horizon_commit_ms_,
      .wire_ms = latest_horizon_wire_ms_,
      .total_ms = std::chrono::duration<double, std::milli>(publication_finished -
                                                            finalization.tick_started)
                      .count(),
  };
  const std::shared_ptr<const ExecutionPlan3D> committed_execution_snapshot =
      execution_supervisor_.plan();
  const CertifiedRouteSuffix3D* const committed_route =
      committed_execution_snapshot != nullptr ? committed_execution_snapshot->route()
                                              : nullptr;
  publishNavigationProgress(
      speed_policy,
      committed_route != nullptr &&
              committed_route->identity.proposal.reaches_mission_goal
          ? committed_route->remainingM()
          : std::numeric_limits<double>::quiet_NaN(),
      finalization.now_ns);
  const bool committed_execution_owner =
      committed_execution_snapshot != nullptr &&
      (committed_execution_snapshot->finiteExecution() != nullptr ||
       committed_execution_snapshot->stationaryHold() != nullptr);
  const bool raw_invalidation_active =
      committed_route != nullptr &&
      route_execution_status == RouteExecutionStatus3D::kRawCollision;
  // A route the vehicle is not advancing on is not a route it has. The
  // stopping law holds the reference speed at zero while a block sits inside
  // its margin, and a route that ends short of the goal ends wherever the
  // search ran out: either way the vehicle stands on a route the searches
  // keep trying to repair, and the escape fill and the trail retreat are both
  // gated on it holding none. One flight stood three minutes sixty metres
  // from its goal that way and another four minutes at the end of a recovery
  // route. Whichever law is holding it, standing still for the grace with a
  // route is the same verdict, and it releases the route so the searches
  // start again from where the vehicle actually is. The goal's own hold is
  // not this: a captured mission goal is where the vehicle is meant to rest.
  constexpr double kStalledRouteReleaseGraceS{3.0};
  const double vehicle_speed_mps =
      routeSpeed3D(Vec3{navigation.state.vx, navigation.state.vy, navigation.state.vz});
  // The stall is measured on one route, from its activation or the last
  // motion, whichever is later: a route the vehicle has only just been handed
  // has had no time to move it. One recorded flight released a replacement a
  // tenth of a second after it was activated, because the vehicle had stood
  // through the block's grace on the route before it.
  const std::uint64_t stalled_route_generation =
      committed_route != nullptr ? committed_route->identity.generation : 0U;
  if (vehicle_speed_mps > kStationaryExecutionHoldSpeedToleranceMps ||
      last_moving_stamp_ns_ == 0 ||
      stalled_route_generation != last_moving_route_generation_) {
    last_moving_stamp_ns_ = now_ns;
    last_moving_route_generation_ = stalled_route_generation;
  }
  const double stalled_s = static_cast<double>(now_ns - last_moving_stamp_ns_) / 1.0e9;
  // A vehicle standing at a block while the lifecycle holds the block's
  // worse replacement for the search is not stalled: it is waiting on
  // purpose, for the grace the replacement's extra cost earns. Releasing the
  // route then handed the vehicle the very replacement the hold was refusing,
  // with no route left to weigh it against.
  const bool holding_blocked_replacement =
      route_lifecycle_coordinator_ != nullptr &&
      route_lifecycle_coordinator_->blockedReplacementHoldActive(now_ns);
  // Released as stalled, not blocked: the vehicle has already stood through
  // whatever grace the block earned, so the successor is searched from where
  // it stands and taken as found, not weighed against the route it stood on.
  if (committed_route != nullptr && !goal_capture.latched &&
      stalled_s >= kStalledRouteReleaseGraceS && !holding_blocked_replacement) {
    last_moving_stamp_ns_ = now_ns;
    RCLCPP_WARN(get_logger(),
                "STALLED_ROUTE_RELEASE route_generation=%" PRIu64
                " stalled_s=%.1f action=release_route_and_search_from_the_vehicle",
                committed_route->identity.generation, stalled_s);
    requestRouteRelease(RouteReleaseReason3D::kStalled,
                        committed_route->identity.generation);
  }
  // Where the planner has a leg over the seen to give (K76), a route the
  // clearance of what was seen since holds under half the cruise in level
  // flight is released as a blocked one is, and the vehicle is handed that
  // leg instead of threading what it could fly over: r3297 and r3298 flew
  // 12 s of their first legs at 0.6 to 4 m/s between crowns reaching their
  // 36 m, the planner's leg risen meanwhile and never delivered, because a
  // successor has to be faster by the routes' compiled times and the crawl
  // is in neither. Further from the route's end than the sensor sees, the
  // end's own surroundings are not the cause; one release in a stall's grace.
  // The vehicle moves, at the bound or over it: one at rest is leaving a goal
  // or the stall's own case, not held (r3300 to r3302 released the routes they
  // had just been handed, four times at rest).
  constexpr double kLevelVerticalSpeedMps{0.25};
  const bool clearance_bound =
      speed_policy.active_limiter == MppiSpeedLimiter::kClearance ||
      speed_policy.active_limiter == MppiSpeedLimiter::kRouteClearance;
  if (planner_holds_leg_over_seen_.load(std::memory_order_relaxed) &&
      committed_route != nullptr && !goal_capture.latched && clearance_bound &&
      speed_policy.reference_speed_mps <
          0.5 * config_.control.speed_policy.cruise_speed_mps &&
      vehicle_speed_mps > kStationaryExecutionHoldSpeedToleranceMps &&
      vehicle_speed_mps >= speed_policy.reference_speed_mps &&
      std::abs(static_cast<double>(navigation.state.vz)) < kLevelVerticalSpeedMps &&
      committed_route->remainingM() >
          std::max(config_.control.speed_policy.sensor_braking_contract
                       .guaranteed_detection_range_m,
                   config_.control.speed_policy.open_sky_detection_range_m) &&
      static_cast<double>(now_ns - last_constrained_leg_release_stamp_ns_) / 1.0e9 >=
          kStalledRouteReleaseGraceS) {
    last_constrained_leg_release_stamp_ns_ = now_ns;
    RCLCPP_WARN(get_logger(),
                "CONSTRAINED_LEG_RELEASE route_generation=%" PRIu64
                " reference_mps=%.2f action=release_route_for_the_leg_over_the_seen",
                committed_route->identity.generation, speed_policy.reference_speed_mps);
    requestRouteRelease(RouteReleaseReason3D::kBlocked,
                        committed_route->identity.generation);
  }
  const bool finite_braking_tail_active =
      execution.retained_previous_finite_path && execution.terminal_rest_state;
  const RollingRouteTelemetryObservation3D rolling_route{
      .route_generation =
          committed_route != nullptr ? committed_route->identity.generation : 0U,
      .continuity_id = committed_route != nullptr ? committed_route->continuity_id : 0U,
      .geometry_revision = committed_route != nullptr
                               ? committed_route->geometry->compiled_trajectory_revision
                               : 0U,
      .endpoint_semantics =
          committed_execution_snapshot != nullptr
              ? effectiveRouteEndpointSemantics3D(
                    executionRouteEndpointSemantics3D(*committed_execution_snapshot),
                    raw_invalidation_active, finite_braking_tail_active)
              : RouteEndpointSemantics3D::kContinuation,
      .route_remaining_m = committed_route != nullptr
                               ? committed_route->remainingM()
                               : std::numeric_limits<double>::infinity(),
      .speed_mps = routeSpeed3D(
          Vec3{navigation.state.vx, navigation.state.vy, navigation.state.vz}),
      .resident_route_available = committed_route != nullptr,
      .execution_owner_available = committed_execution_owner,
      // A stationary hold owns execution without carrying the vehicle
      // anywhere; only a finite execution flies a route.
      .route_execution_owner_available =
          committed_execution_snapshot != nullptr &&
          committed_execution_snapshot->finiteExecution() != nullptr,
      .endpoint_limiter_active =
          speed_policy.active_limiter == MppiSpeedLimiter::kRouteEndpoint,
      .raw_invalidation_active = raw_invalidation_active,
      .finite_braking_tail_active = finite_braking_tail_active,
      .nominal_reseeded = result.nominal_reseeded,
      .no_executable_route_hold =
          planning_state == ProductionMppiPlanningState::kNoExecutableRouteHold,
  };
  diagnostics_->sink().recordTick(result, planning_state, execution,
                                  liveness.reseed_requested ||
                                      route_progress.local_reseed_requested,
                                  rolling_route, phases);

  const auto stability_started = std::chrono::steady_clock::now();
  const ProductionMppiStability stability = compareWithPrevious(result);
  const double stability_ms = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - stability_started)
                                  .count();
  std::optional<ProductionMppiRvizSnapshot> rviz;
  if (now_ns - last_rviz_stamp_ns_ >= config_.diagnostics.rviz_period_ns) {
    std::shared_ptr<const std::vector<mppi::RouteSample3D>> rviz_route =
        route_usable ? execution_mppi_route : nullptr;
    rviz = ProductionMppiRvizSnapshot{
        .candidate_horizon = result.horizon,
        .previous_horizon = previous_result_.has_value() ? previous_result_->horizon
                                                         : std::vector<mppi::State>{},
        .execution_horizon = execution.horizon,
        .route = std::move(rviz_route),
        .passage_traversals = world->topology_passage_traversals,
        .selected_passage_traversal_ids = execution_selected_passage_traversal_ids,
    };
    last_rviz_stamp_ns_ = now_ns;
  }

  {
    const auto lock = evidence_boundary_.input();
    if (result.horizon.size() > 1U) {
      previous_predicted_next_state_ = result.horizon[1U];
      previous_prediction_stamp_ns_ = now_ns;
    }
  }
  previous_result_ = result;
  mppi::MppiTickResult diagnostic_result = std::move(result);
  diagnostic_result.horizon.clear();
  diagnostic_result.controls.clear();
  static_cast<void>(diagnostics_->sink().enqueue(ProductionMppiDiagnosticsSnapshot{
      .input = input,
      .result = std::move(diagnostic_result),
      .world = world,
      .world_build = finalization.world_build,
      .route_pipeline = finalization.route_pipeline,
      .execution_route = route_execution.route,
      .stability = stability,
      .prediction = prediction,
      .liveness = liveness,
      .speed_policy = speed_policy,
      .route_progress = route_progress,
      .no_eligible_recovery = no_eligible_recovery,
      .goal_capture = goal_capture,
      .execution = std::move(execution),
      .planning_state = planning_state,
      .rviz = std::move(rviz),
      .objective = objective,
      .target_source = target_source,
      .tick_sequence = tick_sequence_,
      .memory_sequence = memory_sequence,
      .pose_age_ms = pose_age_ms,
      .esdf_age_ms = esdf_age_ms,
      .observation_age_ms = observation_age_ms,
      .control_feedback_age_ms = control_feedback_age_ms,
      .route_station_m = route_projection.station_m,
      .route_remaining_m = route_projection.remaining_m,
      .route_cross_track_m = route_projection.cross_track_m,
      .route_progress_retry_status = route_execution.progress_retry_status,
      .route_progress_retry_detail = route_execution.progress_retry_detail,
      .phases = phases,
      .stability_ms = stability_ms,
      .rolling_route = rolling_route,
      .route_projection_valid = route_projection.valid,
      .local_route_stop_is_terminal = local_route_stop_is_terminal,
      .liveness_reseed_requested = liveness.reseed_requested,
      .pose_predicted = pose_predicted,
      .previous_control_source = previous_control_source,
      .rollout_budget = rollout_budget,
      .cooperative = cooperative,
      .route_required_risk_tier = route_required_risk_tier,
      .executed_horizon_clearance = finalization.executed_horizon_clearance,
  }));
}

// What the mission monitor weighs (roadmap item 17 stage 5): whether the
// vehicle sees and how far B lies along its route, five times a second.
void ProductionMppiNode::publishNavigationProgress(
    const MppiSpeedPolicyResult& speed_policy, const double route_remaining_m,
    const std::int64_t now_ns) {
  constexpr std::int64_t kNavigationProgressPeriodNs{200'000'000};
  if (navigation_progress_pub_ == nullptr ||
      now_ns - last_navigation_progress_ns_ < kNavigationProgressPeriodNs) {
    return;
  }
  last_navigation_progress_ns_ = now_ns;
  msg::NavigationProgress message;
  message.header.stamp = get_clock()->now();
  message.header.frame_id = config_.world.frame_id;
  message.sensor_measured_range_m = speed_policy.sensor_frame_range_m;
  message.sensor_frame_share = speed_policy.sensor_frame_share;
  message.sensor_guaranteed_range_m =
      config_.control.speed_policy.sensor_braking_contract.guaranteed_detection_range_m;
  message.route_remaining_m = route_remaining_m;
  navigation_progress_pub_->publish(message);
}

} // namespace drone_city_nav

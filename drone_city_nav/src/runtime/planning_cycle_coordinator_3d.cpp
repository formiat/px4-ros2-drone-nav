#include "planning_cycle_coordinator_3d.hpp"

#include "drone_city_nav/carried_light_judgment.hpp"
#include "drone_city_nav/control_route_projection_3d.hpp"
#include "drone_city_nav/cooperative_mppi_adapter.hpp"
#include "drone_city_nav/esdf_query.hpp"
#include "drone_city_nav/executed_horizon_clearance_3d.hpp"
#include "drone_city_nav/flight_envelope.hpp"
#include "drone_city_nav/mppi/mppi_control_sequence.hpp"
#include "drone_city_nav/pending_certified_route_3d.hpp"
#include "drone_city_nav/route_execution_contract_3d.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <ranges>
#include <stdexcept>
#include <utility>

#include "planning_cycle_passages_3d.hpp"
#include "production_mppi_raw_world.hpp"

namespace drone_city_nav {
namespace {

// The nearer of the persistent block and the latest scan's block ahead: the
// distance the vehicle has before it reaches the evidence, and nullopt when
// neither block exists. The route's own stations measure the path, and the
// path may turn on its way to the block; the vehicle crosses the turn's chord
// while it brakes, so the free distance is the straight line to the blocked
// sample where that is shorter. In r320 the block sat 4.8 m along a turning
// route while the wall stood 2.7 m ahead, the limiter admitted 4.36 m/s for
// the former, the stop it then needed was 2.81 m long, and the vehicle met
// the wall a second later.
[[nodiscard]] std::optional<double>
blockedRouteRemainingM(const PlanningRouteDecision3D& route,
                       const Point3& position) noexcept {
  if (!route.usable || !route.projection.valid) {
    return std::nullopt;
  }
  std::optional<double> blocked_station_m = route.execution.raw_blocked_station_m;
  if (route.execution.latest_sensor_blocked_station_m.has_value() &&
      (!blocked_station_m.has_value() ||
       *route.execution.latest_sensor_blocked_station_m < *blocked_station_m)) {
    blocked_station_m = route.execution.latest_sensor_blocked_station_m;
  }
  if (!blocked_station_m.has_value()) {
    return std::nullopt;
  }
  const std::span<const RouteSample3D> samples =
      route.execution.route != nullptr && route.execution.route->geometry != nullptr &&
              route.execution.route->geometry->route != nullptr
          ? std::span<const RouteSample3D>{*route.execution.route->geometry->route}
          : std::span<const RouteSample3D>{};
  return routeBlockFreeDistanceM(samples, route.projection.station_m,
                                 *blocked_station_m, position);
}

} // namespace

namespace {

[[nodiscard]] mppi::DeterministicCandidateKind planningDeterministicCandidate(
    const ProductionMppiPlanningState planning_state, const bool route_usable,
    const bool route_projection_valid, const bool route_hold) noexcept {
  if (planning_state == ProductionMppiPlanningState::kPlanned && route_usable &&
      route_projection_valid && !route_hold) {
    return mppi::DeterministicCandidateKind::kRouteDirectedCruise;
  }
  return mppi::DeterministicCandidateKind::kDisabled;
}

[[nodiscard]] std::uint64_t planningRawRevision(
    const bool use_static_map, const std::uint64_t esdf_revision,
    const std::shared_ptr<const ProductionMppiRawWorld3D>& latest_raw_world) noexcept {
  if (use_static_map) {
    return esdf_revision;
  }
  return latest_raw_world != nullptr ? latest_raw_world->version().revision
                                     : esdf_revision;
}

[[nodiscard]] mppi::State
selectTarget(const std::span<const RouteSample3D> route,
             const std::span<const mppi::RouteSample3D> controller_route,
             const Point3& mission_goal, const double current_station_m,
             const double lookahead_m, std::string& target_source,
             double& target_station_m) {
  mppi::State target{static_cast<float>(mission_goal.x),
                     static_cast<float>(mission_goal.y),
                     static_cast<float>(mission_goal.z)};
  target_source = "mission_goal_direct";
  target_station_m = 0.0;
  const double desired_station_m = current_station_m + std::max(0.0, lookahead_m);
  if (!route.empty()) {
    const RouteSample3D sample = sampleRoute3DAtStation(route, desired_station_m);
    target.x = static_cast<float>(sample.position.x);
    target.y = static_cast<float>(sample.position.y);
    target.z = static_cast<float>(sample.position.z);
    target_station_m = sample.station_m;
    target_source = "persistent_route_3d";
    return target;
  }
  if (!controller_route.empty()) {
    const float desired_station = static_cast<float>(desired_station_m);
    const auto selected = std::ranges::lower_bound(controller_route, desired_station,
                                                   {}, &mppi::RouteSample3D::station_m);
    const mppi::RouteSample3D& sample =
        selected == controller_route.end() ? controller_route.back() : *selected;
    target.x = sample.x_m;
    target.y = sample.y_m;
    target.z = sample.z_m;
    target_station_m = sample.station_m;
    target_source = "persistent_route_3d";
  }
  return target;
}

// What the sensor promises to see on this tick (specification K75, K88):
// under a sky its frame saw open, the obstacles of the open sky's size to the
// open sky's range; under a roof the voxel to the contract's own range. And
// the frame's cone of clear sight (K85) as far as that promise reaches. The
// frame is read while it is no older than the evidence the braking contract
// admits; an older one promises the voxel and reports no cone.
struct SensorPromise3D {
  bool sky_open{false};
  double obstacle_size_m{0.0};
  std::optional<LatestSensorClearSight3D> clear_sight;

  [[nodiscard]] const LatestSensorClearSight3D* clearSight() const noexcept {
    return clear_sight.has_value() ? &*clear_sight : nullptr;
  }
};

[[nodiscard]] SensorPromise3D
sensorPromise(const PlanningCycleRequest3D& request,
              const MppiSpeedPolicyConfig& policy) noexcept {
  SensorPromise3D promise;
  const auto& frame = request.latest_sensor_evidence;
  const SensorBrakingContract3D& contract = policy.sensor_braking_contract;
  if (frame == nullptr || !frame->valid() ||
      static_cast<double>(request.now_ns - frame->acquisitionStampNs()) >
          1.0e9 * contract.maximum_evidence_age_s) {
    return promise;
  }
  promise.sky_open = frame->skyOpen() && policy.open_sky_detection_range_m >
                                             contract.guaranteed_detection_range_m;
  promise.obstacle_size_m = promise.sky_open ? policy.guaranteed_obstacle_size_m : 0.0;
  promise.clear_sight = frame->clearSight();
  promise.clear_sight->range_m =
      std::min(promise.clear_sight->range_m,
               promise.sky_open ? policy.open_sky_detection_range_m
                                : contract.guaranteed_detection_range_m);
  return promise;
}

} // namespace

bool PlanningCycleRequest3D::valid() const noexcept {
  // A stationary capture rearm input carries an assumed-zero previous control
  // instead of a nominal one; the cycle it prepares is the goal hold, which
  // plans no motion from it.
  return world != nullptr && world->distances_m != nullptr &&
         execution_input != nullptr && execution_input->valid() &&
         (execution_input->nominalStateAuthoritative() ||
          execution_input->stationaryCaptureStateAuthoritative()) &&
         now_ns > 0;
}

void rebaseControllerInput3D(mppi::MppiTickInput& input,
                             const VersionedExecutionInput3D& execution_input) {
  input.initial_state = execution_input.state();
  input.pose_revision = execution_input.poseRevision();
  input.previous_applied_control = execution_input.previousControl();
  input.planning_stamp_ns = execution_input.effectiveStampNs();
}

const char* planningCycleStatus3DName(const PlanningCycleStatus3D status) noexcept {
  switch (status) {
    case PlanningCycleStatus3D::kReady:
      return "ready";
    case PlanningCycleStatus3D::kInvalidRequest:
      return "invalid_request";
    case PlanningCycleStatus3D::kTrackingHandoffRetained:
      return "tracking_handoff_retained";
  }
  return "invalid_request";
}

PlanningCycleCoordinator3D::PlanningCycleCoordinator3D(
    ExecutionSupervisor3D& execution_supervisor,
    PlanningCycleCoordinatorConfig3D config)
    : execution_supervisor_{execution_supervisor},
      config_{std::move(config)},
      route_execution_selector_{execution_supervisor_, config_.route_execution},
      liveness_supervisor_{config_.liveness},
      goal_capture_latch_{config_.goal_capture} {
  if (config_.horizon_steps == 0U || !(config_.dynamics.dt_s > 0.0F) ||
      !(config_.route_constraint_diagnostics_distance_m >= 0.0)) {
    throw std::invalid_argument{"invalid planning cycle coordinator configuration"};
  }
  if (config_.route_progress.has_value()) {
    route_progress_tracker_ =
        std::make_unique<RouteProgressTracker3D>(*config_.route_progress);
  }
}

bool PlanningCycleCoordinator3D::goalCaptureLatchedFor(
    const Point3& mission_goal) const noexcept {
  return goal_capture_latch_.latchedFor(mission_goal);
}

namespace {

// The occupancy the clearance laws read the voxels of (specification K130):
// the memory's, where the distance field was built from it alone.
[[nodiscard]] const ObservedOccupancyGrid3D*
fieldOccupancy(const WorldSnapshot3D& world) noexcept {
  return world.static_occupancy == nullptr ? world.observed_occupancy.get() : nullptr;
}

} // namespace

std::optional<ExecutedHorizonClearance3D>
PlanningCycleCoordinator3D::measureResidentExecutionClearance(
    const PlanningCycleRequest3D& request) const {
  const std::shared_ptr<const ExecutionPlan3D> plan = execution_supervisor_.plan();
  if (plan == nullptr || request.world == nullptr ||
      request.world->distances_m == nullptr) {
    return std::nullopt;
  }
  const FiniteMotionHorizon3D* horizon{nullptr};
  std::int64_t valid_from_ns{0};
  std::int64_t control_interval_ns{0};
  if (const FiniteExecutionState3D* const finite = plan->finiteExecution();
      finite != nullptr && finite->horizon != nullptr) {
    horizon = finite->horizon.get();
    valid_from_ns = finite->valid_from_ns;
    control_interval_ns = finite->control_interval_ns;
  }
  if (horizon == nullptr || control_interval_ns <= 0 || valid_from_ns <= 0 ||
      horizon->states.size() < 2U) {
    return std::nullopt;
  }
  // Only the part still ahead of the vehicle constrains what it may do next.
  const std::int64_t elapsed_ns =
      std::max<std::int64_t>(0, request.now_ns - valid_from_ns);
  const std::size_t first_remaining_state_index =
      std::min(static_cast<std::size_t>(elapsed_ns / control_interval_ns),
               horizon->states.size() - 2U);
  // The field's window ends before the memory does: beyond it the memory says
  // what was observed (specification K74).
  const SensorPromise3D promise = sensorPromise(request, config_.speed_policy);
  const ExecutedHorizonClearance3D clearance = measureExecutedHorizonClearance3D(
      *horizon, first_remaining_state_index, request.world->grid,
      *request.world->distances_m, config_.physical_footprint,
      config_.executed_horizon_constraint_clearance_m,
      request.latest_raw_world != nullptr && request.latest_raw_world->valid()
          ? &request.latest_raw_world->occupancy()
          : nullptr,
      promise.obstacle_size_m, promise.clearSight(), fieldOccupancy(*request.world));
  return clearance.available ? std::optional<ExecutedHorizonClearance3D>{clearance}
                             : std::nullopt;
}

void PlanningCycleCoordinator3D::setMovingBodyEvidence(
    std::shared_ptr<const MovingBodyEvidence3D> evidence) noexcept {
  moving_body_evidence_.store(std::move(evidence), std::memory_order_release);
}

void PlanningCycleCoordinator3D::setRenewalPromiseNs(
    const std::int64_t promise_ns) noexcept {
  renewal_promise_ns_.store(promise_ns, std::memory_order_release);
}

PlanningCycleOutcome3D
PlanningCycleCoordinator3D::prepare(const PlanningCycleRequest3D& request) {
  PlanningCycleOutcome3D output;
  if (!request.valid()) {
    return output;
  }

  const auto route_selection_started = std::chrono::steady_clock::now();
  RouteExecutionSelectorResult3D route_selection =
      route_execution_selector_.select(RouteExecutionSelectorRequest3D{
          .world = request.world,
          .objective = request.objective,
          .navigation = request.navigation,
          .execution_input = request.execution_input,
          .latest_raw_world = request.latest_raw_world,
          .latest_sensor_evidence = request.latest_sensor_evidence,
          .validation_stamp_ns = request.now_ns,
          .minimum_tracking_sample_sequence = request.minimum_tracking_sample_sequence,
          .physically_invalidated_through_generation =
              request.physically_invalidated_through_generation,
          .observed_3d_world = request.observed_3d_world,
      });
  output.route_selection_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                route_selection_started)
          .count();
  output.effects.route_execution = std::move(route_selection.effects);
  output.route.execution = std::move(route_selection.selection);
  const PendingCertifiedRouteRecoveryResult3D pending_recovery =
      recoverPendingCertifiedRouteLiveness3D(
          execution_supervisor_, output.route.execution.pending_route,
          PendingCertifiedRouteRecoveryObservation3D{
              // A stationary hold pins a position and a stop brakes to one:
              // both own the wire while the vehicle executes no route, so
              // neither may suppress the successor search it waits for. A stop
              // that suppressed it left one recorded flight braking and
              // resting for two and a half seconds before anything asked for
              // a route again.
              .execution_owner_available =
                  output.route.execution.execution_owner_available &&
                  !output.route.execution.routeless_execution_owner,
              .pending_activation = output.route.execution.pending_activation,
          });
  output.effects.request_pending_successor = pending_recovery.request_successor;
  if (output.route.execution.tracking_error_tube_handoff_active) {
    output.status = PlanningCycleStatus3D::kTrackingHandoffRetained;
    return output;
  }

  const CertifiedRouteSuffix3D* const activated_route =
      output.route.execution.route.get();
  const std::shared_ptr<const CompiledTrajectory3D> route_geometry =
      activated_route != nullptr ? activated_route->geometry : nullptr;
  const std::shared_ptr<const RouteDecorations3D> route_decorations =
      activated_route != nullptr ? activated_route->decorations : nullptr;
  output.route.generation =
      activated_route != nullptr ? activated_route->identity.generation : 0U;
  const bool route_reaches_mission_goal =
      activated_route != nullptr &&
      activated_route->identity.proposal.reaches_mission_goal;
  RouteEndpointSemantics3D route_endpoint_semantics =
      RouteEndpointSemantics3D::kLocalStop;
  if (activated_route != nullptr) {
    route_endpoint_semantics = activated_route->planned_endpoint_semantics;
  } else if (route_reaches_mission_goal) {
    route_endpoint_semantics = request.terminal_hold_enabled
                                   ? RouteEndpointSemantics3D::kMissionStop
                                   : RouteEndpointSemantics3D::kContinuation;
  }

  const std::shared_ptr<const std::vector<RouteSample3D>> execution_route =
      route_geometry != nullptr ? route_geometry->route : nullptr;
  output.route.controller_route = trajectory_reference_adapter_.adapt(route_geometry);
  const std::shared_ptr<const std::vector<ConstrainedRouteSpan>> constrained_spans =
      route_geometry != nullptr ? route_geometry->constrained_spans : nullptr;
  const std::shared_ptr<const std::vector<CooperativePassageAssignment>>
      passage_assignments_owner =
          route_decorations != nullptr
              ? route_decorations->cooperative_passage_assignments
              : nullptr;
  output.route.selected_passage_traversal_ids =
      route_decorations != nullptr ? route_decorations->selected_passage_traversal_ids
                                   : nullptr;
  output.route.usable = output.route.execution.route_usable;
  output.route.execution_status = output.route.execution.status;
  output.route.projection = output.route.execution.projection;
  if (output.route.projection.valid) {
    output.route.projection.station_m = output.route.execution.station_m;
    output.route.projection.remaining_m = std::max(
        0.0, output.route.projection.total_length_m - output.route.execution.station_m);
  }
  output.effects.request_static_tracking_world_refresh =
      request.use_static_map && request.objective != nullptr &&
      request.objective->continuous_tracking;
  output.effects.request_route_extension =
      request.use_static_map || request.observed_3d_world;

  const std::span<const RouteSample3D> route =
      output.route.usable && execution_route != nullptr
          ? std::span<const RouteSample3D>{*execution_route}
          : std::span<const RouteSample3D>{};
  const std::span<const ConstrainedRouteSpan> spans =
      output.route.usable && constrained_spans != nullptr
          ? std::span<const ConstrainedRouteSpan>{*constrained_spans}
          : std::span<const ConstrainedRouteSpan>{};
  const Point3 actual_position{request.navigation.state.x, request.navigation.state.y,
                               request.navigation.state.z};
  const ConstrainedRouteObservation route_constraint = observeConstrainedRoute(
      route, spans, output.route.generation, output.route.projection.station_m,
      actual_position,
      Vec3{request.navigation.state.vx, request.navigation.state.vy,
           request.navigation.state.vz},
      config_.route_envelope, config_.route_constraint_diagnostics_distance_m);
  output.effects.passage_traversal_events = passage_traversal_evidence_tracker_.update(
      route_constraint, actual_position, request.now_ns);
  std::vector<PassageGeometryObservation> passage_geometry_observations;
  output.effects.passage_geometry_proximity = observePassageGeometry(
      *request.world, actual_position, passage_geometry_observations);
  output.effects.passage_geometry_events = passage_geometry_evidence_tracker_.update(
      passage_geometry_observations, actual_position, request.now_ns,
      PassageGeometryEvidenceConfig{});

  const ConstrainedRouteControl route_control = constrained_route_coordinator_.update(
      route_constraint, config_.speed_policy.cruise_speed_mps,
      config_.constrained_route_control);
  output.controller.goal_capture =
      request.terminal_hold_enabled
          ? goal_capture_latch_.update(MissionGoalCaptureObservation{
                .mission_goal = request.mission_goal,
                .state = request.navigation.state,
                .terminal_route_available = route_reaches_mission_goal,
                .leg_follows =
                    request.objective != nullptr && request.objective->leg_follows,
                .gaze_heading_rad =
                    request.previous_result != nullptr &&
                            (request.previous_result->gaze.rule ==
                                 mppi::GazeRule::kMotion ||
                             request.previous_result->gaze.rule ==
                                 mppi::GazeRule::kRest)
                        ? std::optional<float>{request.previous_result->gaze
                                                   .target_yaw_rad}
                        : std::nullopt,
                .stamp_ns = request.now_ns,
            })
          : MissionGoalCaptureResult{};
  output.route.local_stop_is_terminal =
      output.route.usable && output.route.projection.valid &&
      route_endpoint_semantics == RouteEndpointSemantics3D::kLocalStop;
  // The clearance the speed policy answers to is the clearance of the motion
  // the vehicle is carrying out, measured against the world as it stands now.
  // A controller candidate that never reached the offboard moved nothing.
  const auto route_clearance_started = std::chrono::steady_clock::now();
  const std::optional<ExecutedHorizonClearance3D> executed_horizon_clearance =
      measureResidentExecutionClearance(request);
  // The executed horizon ends where the vehicle can come to rest, so the
  // frontier it can find is never beyond the stopping path: it reports one
  // only once the vehicle can no longer stop before it. The route is where
  // the vehicle goes next; the evidence along it is probed as far as the
  // latest scan is checked along the route, the distance the vehicle needs to
  // react at its absolute speed limit, so an opening the lidar has not looked
  // into is approached at the speed the vehicle can stop from before it.
  const SensorPromise3D promise = sensorPromise(request, config_.speed_policy);
  const std::optional<double> route_observed_range_m =
      output.route.usable && output.route.projection.valid && !route.empty() &&
              request.world->distances_m != nullptr
          ? measureRouteObservedRange3D(
                route, output.route.projection.station_m,
                config_.route_execution.latest_sensor_route_lookahead_m,
                request.world->grid, *request.world->distances_m,
                config_.physical_footprint,
                request.latest_raw_world != nullptr && request.latest_raw_world->valid()
                    ? &request.latest_raw_world->occupancy()
                    : nullptr,
                promise.obstacle_size_m, promise.clearSight())
          : std::nullopt;
  // The clearance of the route ahead, read by the same tube and stopping laws
  // as the executed horizon and over the same lookahead as the scan check.
  // The horizon reaches only as far as the vehicle can stop, so what it can
  // see is decided by the speed the reference already asked for; the route's
  // clearance does not move with the speed, so it bounds the reference before
  // the vehicle accelerates into a constraint the horizon cannot yet reach.
  const std::optional<ExecutedHorizonClearance3D> route_clearance =
      output.route.usable && output.route.projection.valid && !route.empty() &&
              request.world->distances_m != nullptr
          ? std::optional<ExecutedHorizonClearance3D>{measureRouteClearance3D(
                route, output.route.projection.station_m,
                config_.route_execution.latest_sensor_route_lookahead_m,
                request.world->grid, *request.world->distances_m,
                config_.physical_footprint,
                config_.executed_horizon_constraint_clearance_m,
                fieldOccupancy(*request.world))}
          : std::nullopt;
  // The column the vertical motion sweeps, as far as that motion goes before
  // it can stop: a second of it and the braking distance at the vertical
  // deceleration the laws rely on.
  const double vertical_velocity_mps = static_cast<double>(request.navigation.state.vz);
  const std::optional<ExecutedHorizonClearance3D> vertical_motion_clearance =
      request.world->distances_m != nullptr
          ? std::optional<ExecutedHorizonClearance3D>{measureVerticalMotionClearance3D(
                Point3{request.navigation.state.x, request.navigation.state.y,
                       request.navigation.state.z},
                vertical_velocity_mps,
                std::abs(vertical_velocity_mps) +
                    vertical_velocity_mps * vertical_velocity_mps /
                        (2.0 * config_.speed_policy.stopping_capability
                                   .guaranteed_vertical_deceleration_mps2),
                request.world->grid, *request.world->distances_m,
                config_.physical_footprint,
                config_.executed_horizon_constraint_clearance_m,
                fieldOccupancy(*request.world))}
          : std::nullopt;
  output.route_clearance_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                route_clearance_started)
          .count();
  const double reference_elapsed_s =
      previous_reference_stamp_ns_ > 0 && request.now_ns > previous_reference_stamp_ns_
          ? static_cast<double>(request.now_ns - previous_reference_stamp_ns_) * 1.0e-9
          : 0.0;
  MppiSpeedPolicyInput speed_policy_input{
      .state = request.navigation.state,
      .mission_goal = request.mission_goal,
      .route = route,
      .route_endpoint_remaining_m =
          output.route.usable && output.route.projection.valid &&
                  routeEndpointHasTerminalStop3D(route_endpoint_semantics)
              ? std::optional<double>{output.route.projection.remaining_m}
              : std::nullopt,
      .route_constraint_speed_limit_mps =
          route_control.active ? std::optional<double>{route_control.speed_limit_mps}
                               : std::nullopt,
      .blocked_route_remaining_m = blockedRouteRemainingM(
          output.route, Point3{request.navigation.state.x, request.navigation.state.y,
                               request.navigation.state.z}),
      .executed_horizon_clearance = executed_horizon_clearance,
      .route_observed_range_m = route_observed_range_m,
      .route_clearance = route_clearance,
      .vertical_motion_clearance = vertical_motion_clearance,
      .esdf_evidence_age_s =
          request.world != nullptr && request.now_ns > request.world->source_stamp_ns
              ? static_cast<double>(request.now_ns - request.world->source_stamp_ns) *
                    1.0e-9
              : 0.0,
      .forward_acceleration_mps2 =
          productionMppiForwardAcceleration3D(request.navigation).horizontal_mps2,
      .vertical_forward_acceleration_mps2 =
          productionMppiForwardAcceleration3D(request.navigation).vertical_mps2,
      .previous_reference_speed_mps = previous_reference_speed_mps_,
      .elapsed_since_previous_reference_s = reference_elapsed_s,
      .route_endpoint_semantics = route_endpoint_semantics,
      .terminal_goal_limit_enabled = request.terminal_hold_enabled,
  };
  // The forward sensor's latest frame, as the contract now reads it: the share
  // of its beams that observed anything and the frame's age.
  if (request.latest_sensor_evidence != nullptr &&
      request.latest_sensor_evidence->valid()) {
    const VersionedLatestSensorEvidence3D& frame = *request.latest_sensor_evidence;
    const std::size_t whole = std::max(frame.sourceBeamCount(),
                                       config_.speed_policy.sensor_expected_beam_count);
    if (whole > 0U) {
      speed_policy_input.sensor_observed_fraction =
          static_cast<double>(frame.sourceBeamCount() - frame.invalidBeamCount()) /
          static_cast<double>(whole);
    }
    speed_policy_input.sensor_light_headroom = request.latest_light_headroom;
    speed_policy_input.sensor_silent_range_m = request.latest_silent_range_m;
    speed_policy_input.sensor_void_range_m = request.latest_void_range_m;
    speed_policy_input.light_reads_sound =
        request.latest_light_reading.has_value() &&
        *request.latest_light_reading >= LightReliabilityJudgment::kLightReadingOutage;
    speed_policy_input.sensor_evidence_age_s =
        request.now_ns > frame.acquisitionStampNs()
            ? static_cast<double>(request.now_ns - frame.acquisitionStampNs()) * 1.0e-9
            : 0.0;
  }
  speed_policy_input.sky_open = promise.sky_open;
  speed_policy_input.renewal_promise_s =
      static_cast<double>(renewal_promise_ns_.load(std::memory_order_acquire)) * 1.0e-9;
  // The bodies the memory follows moving (K66), charged with the age of the
  // scan they were read on.
  const std::shared_ptr<const MovingBodyEvidence3D> moving_body_evidence =
      moving_body_evidence_.load(std::memory_order_acquire);
  std::optional<mppi::GazePlace> gaze_place;
  if (moving_body_evidence != nullptr) {
    const MovingBodyEvidence3D& bodies = *moving_body_evidence;
    if (const std::optional<Point3> place =
            unseenBodyPlace(bodies.bodies, bodies.unread_places,
                            {request.navigation.state.x, request.navigation.state.y,
                             request.navigation.state.z})) {
      gaze_place = mppi::GazePlace{.x = static_cast<float>(place->x),
                                   .y = static_cast<float>(place->y)};
    }
    speed_policy_input.followed_bodies = bodies.bodies;
    speed_policy_input.moving_body_age_s =
        request.now_ns > bodies.stamp_ns
            ? static_cast<double>(request.now_ns - bodies.stamp_ns) * 1.0e-9
            : 0.0;
  }
  // A forward sensor that does not see all around leaves memory to answer for
  // a motion the vehicle does not face, and for the way back along the path
  // it has flown.
  const Point3 position{request.navigation.state.x, request.navigation.state.y,
                        request.navigation.state.z};
  constexpr double kFlownPathSpacingM{0.5};
  constexpr std::size_t kFlownPathPoses{120U};
  if (flown_path_.empty() || squaredDistance(flown_path_.back(), position) >=
                                 kFlownPathSpacingM * kFlownPathSpacingM) {
    flown_path_.push_back(position);
    if (flown_path_.size() > kFlownPathPoses) {
      flown_path_.pop_front();
    }
  }
  if (config_.speed_policy.sensor_braking_contract.forward_horizontal_half_angle_rad <
          std::numbers::pi &&
      request.latest_raw_world != nullptr && request.latest_raw_world->valid()) {
    const Vec3 faced = mppiSpeedPolicyFacedDirection(speed_policy_input);
    speed_policy_input.unfaced_observed_range_m = measureObservedRangeAlong3D(
        request.latest_raw_world->occupancy(), position, faced,
        config_.physical_footprint.body_radius_m,
        config_.speed_policy.sensor_braking_contract.guaranteed_detection_range_m);
    // Back along the path: a pose flown 1.5 to 4 m away within 30 degrees of
    // the motion.
    const double faced_norm = std::hypot(std::hypot(faced.x, faced.y), faced.z);
    speed_policy_input.motion_along_flown_path =
        faced_norm > 1.0e-9 &&
        std::ranges::any_of(flown_path_, [&](const Point3& pose) {
          const Vec3 to{pose.x - position.x, pose.y - position.y, pose.z - position.z};
          const double distance = std::hypot(std::hypot(to.x, to.y), to.z);
          return distance >= 1.5 && distance <= 4.0 &&
                 (to.x * faced.x + to.y * faced.y + to.z * faced.z) >=
                     std::cos(std::numbers::pi / 6.0) * distance * faced_norm;
        });
  }
  output.controller.speed_policy =
      evaluateMppiSpeedPolicy(config_.speed_policy, speed_policy_input);
  previous_reference_speed_mps_ = output.controller.speed_policy.reference_speed_mps;
  previous_reference_stamp_ns_ = request.now_ns;
  output.controller.executed_horizon_clearance = executed_horizon_clearance;
  const std::span<const CooperativePassageAssignment> passage_assignments =
      passage_assignments_owner != nullptr
          ? std::span<const CooperativePassageAssignment>{*passage_assignments_owner}
          : std::span<const CooperativePassageAssignment>{};
  output.controller.cooperative = prepareCooperativeUpdate(
      config_, passage_assignments, route_constraint, request.cooperative_command,
      request.now_ns, output.controller.speed_policy.reference_speed_mps);
  if (output.controller.cooperative.yield.active) {
    output.controller.speed_policy.reference_speed_mps =
        std::min(output.controller.speed_policy.reference_speed_mps,
                 output.controller.cooperative.yield.maximum_speed_mps);
    output.controller.speed_policy.target_lookahead_m =
        std::min(output.controller.speed_policy.target_lookahead_m,
                 std::max(0.0, output.controller.cooperative.yield.hold_station_m -
                                   output.route.projection.station_m));
  }

  const bool route_execution_blocked =
      request.objective != nullptr && !output.route.usable;
  double target_station_m = 0.0;
  mppi::State target;
  if (route_execution_blocked) {
    const Point3& hold = output.route.execution.hold_position;
    target = mppi::State{
        .x = static_cast<float>(hold.x),
        .y = static_cast<float>(hold.y),
        .z = static_cast<float>(hold.z),
        .yaw = request.navigation.state.yaw,
    };
    output.controller.target_source = request.objective->continuous_tracking
                                          ? "tracking_no_executable_route_"
                                          : "no_executable_route_";
    output.controller.target_source +=
        routeExecutionStatus3DName(output.route.execution_status);
  } else {
    const std::span<const mppi::RouteSample3D> controller_route =
        output.route.controller_route != nullptr
            ? std::span<const mppi::RouteSample3D>{*output.route.controller_route}
            : std::span<const mppi::RouteSample3D>{};
    target = selectTarget(route, controller_route, request.mission_goal,
                          output.route.execution.station_m,
                          output.controller.speed_policy.target_lookahead_m,
                          output.controller.target_source, target_station_m);
  }
  // A route's projection moves on with the vehicle, so a target on it drew a
  // blind vehicle on at a third of a metre a second (r809), and so did its own
  // position taken afresh each tick (r811, 1.8 m in 30 s): the hold is where
  // the vehicle stood when it went blind, until it sees again. A route whose
  // free remainder is spent holds the vehicle the same way, where it stood
  // when the last free metre went, until the route changes (r3258).
  const bool rest_in_place = output.controller.speed_policy.blind_along_motion ||
                             output.controller.speed_policy.route_remainder_spent;
  if (rest_in_place) {
    if (!blind_hold_position_.has_value()) {
      blind_hold_position_ = position;
    }
    target.x = static_cast<float>(blind_hold_position_->x);
    target.y = static_cast<float>(blind_hold_position_->y);
    target.z = static_cast<float>(blind_hold_position_->z);
    output.controller.target_source = output.controller.speed_policy.blind_along_motion
                                          ? "blind_hold"
                                          : "route_remainder_hold";
  } else {
    blind_hold_position_.reset();
  }
  if (route_control.active) {
    target.z = static_cast<float>(route_control.reference_z_m);
    if (route_control.hold_xy) {
      output.controller.target_source = "passage_vertical_alignment_hold";
      target.x = request.navigation.state.x;
      target.y = request.navigation.state.y;
      output.controller.speed_policy.reference_speed_mps = 0.0;
      output.controller.speed_policy.target_lookahead_m = 0.0;
    } else if (route_control.vertical_ready) {
      output.controller.target_source = "passage_traversal";
    } else {
      output.controller.target_source = "passage_vertical_alignment";
    }
  }
  if (output.controller.cooperative.yield.active && output.route.usable &&
      output.route.projection.valid && execution_route != nullptr &&
      !execution_route->empty() && !route_control.hold_xy) {
    const RouteSample3D hold_sample = sampleRoute3DAtStation(
        *execution_route, output.controller.cooperative.yield.hold_station_m);
    target.x = static_cast<float>(hold_sample.position.x);
    target.y = static_cast<float>(hold_sample.position.y);
    target.z = static_cast<float>(hold_sample.position.z);
    target_station_m = hold_sample.station_m;
    output.controller.target_source = output.controller.cooperative.yield.hold_at_entry
                                          ? "cooperative_passage_yield_hold"
                                          : "cooperative_passage_yield_deceleration";
  }

  output.controller.planning_state = ProductionMppiPlanningState::kPlanned;
  if (request.objective != nullptr && request.objective->immediate_hold) {
    output.controller.planning_state =
        ProductionMppiPlanningState::kMissionCommandPositionHold;
    target = mppi::State{
        .x = static_cast<float>(request.mission_goal.x),
        .y = static_cast<float>(request.mission_goal.y),
        .z = static_cast<float>(request.mission_goal.z),
        .yaw = request.navigation.state.yaw,
    };
    output.controller.speed_policy.reference_speed_mps = 0.0;
    output.controller.speed_policy.target_lookahead_m = 0.0;
    output.controller.target_source = "mission_command_position_hold";
  } else if (output.controller.goal_capture.latched) {
    output.controller.planning_state =
        ProductionMppiPlanningState::kMissionGoalPositionHold;
    // The hold at a captured goal names the heading the gaze was turning the
    // vehicle to when it was captured: the capture ends the planned horizons,
    // and the turn with them, wherever the heading then is (r5318: 20 to 47
    // degrees short of the surface a frame was to face, 42 frames of 64).
    target = mppi::State{
        .x = static_cast<float>(request.mission_goal.x),
        .y = static_cast<float>(request.mission_goal.y),
        .z = static_cast<float>(request.mission_goal.z),
        .yaw = output.controller.goal_capture.arrival_heading_rad.value_or(
            request.navigation.state.yaw),
    };
    output.controller.speed_policy.reference_speed_mps = 0.0;
    output.controller.speed_policy.target_lookahead_m = 0.0;
    output.controller.target_source = "mission_goal_position_hold";
  } else if (route_execution_blocked) {
    output.controller.planning_state =
        ProductionMppiPlanningState::kNoExecutableRouteHold;
    output.controller.speed_policy.reference_speed_mps = 0.0;
    output.controller.speed_policy.target_lookahead_m = 0.0;
  } else if (output.controller.cooperative.yield.active &&
             output.controller.cooperative.yield.hold_at_entry &&
             !output.controller.cooperative.mppi.avoidance_active &&
             !route_control.hold_xy) {
    output.controller.planning_state =
        ProductionMppiPlanningState::kCooperativePassageYieldHold;
    output.controller.speed_policy.reference_speed_mps = 0.0;
    output.controller.speed_policy.target_lookahead_m = 0.0;
    output.controller.target_source = "cooperative_passage_yield_hold";
  }

  {
    // The route tangent where the vehicle projects: displacement along it is
    // progress the station coordinate misses whenever the route the vehicle
    // follows is replaced under it.
    const std::span<const mppi::RouteSample3D> liveness_route =
        output.route.controller_route != nullptr
            ? std::span<const mppi::RouteSample3D>{*output.route.controller_route}
            : std::span<const mppi::RouteSample3D>{};
    const ControlRouteProjection3D liveness_projection =
        liveness_route.size() >= 2U
            ? projectOntoControlRoute3D(request.navigation.state, liveness_route, 0.0F)
            : ControlRouteProjection3D{};
    output.controller.liveness = liveness_supervisor_.evaluate(MppiLivenessObservation{
        .stamp_ns = request.now_ns,
        .actual_state = request.navigation.state,
        .controller_active =
            request.control_feedback_fresh &&
            output.controller.planning_state == ProductionMppiPlanningState::kPlanned &&
            !route_control.hold_xy && output.route.projection.valid,
        .predicted_head_progress_m = request.previous_result != nullptr
                                         ? request.previous_result->head_progress_m
                                         : 0.0,
        .route_generation = output.route.generation,
        .route_station_m = output.route.projection.station_m,
        .route_station_valid = output.route.projection.valid,
        .route_tangent = Vec3{static_cast<double>(liveness_projection.tangent_x),
                              static_cast<double>(liveness_projection.tangent_y),
                              static_cast<double>(liveness_projection.tangent_z)},
        .route_tangent_valid = liveness_projection.valid,
    });
  }
  if (route_progress_tracker_ != nullptr) {
    output.controller.route_progress =
        route_progress_tracker_->evaluate(RouteProgressObservation3D{
            .stamp_ns = request.now_ns,
            .route_generation = output.route.projection.valid &&
                                        output.controller.planning_state ==
                                            ProductionMppiPlanningState::kPlanned
                                    ? output.route.generation
                                    : 0U,
            .station_m = output.route.projection.station_m,
            .predicted_head_progress_m = request.previous_result != nullptr
                                             ? request.previous_result->head_progress_m
                                             : 0.0,
            .cross_track_m = output.route.projection.cross_track_m,
            .recovery_active = output.controller.liveness.recovery_active,
            .controller_active = request.control_feedback_fresh &&
                                 output.controller.planning_state ==
                                     ProductionMppiPlanningState::kPlanned &&
                                 !route_control.hold_xy,
        });
    output.effects.request_stalled_route_release =
        output.controller.route_progress.stalled &&
        config_.route_progress_replan_enabled;
  }

  output.controller.route_required_risk_tier = mppi::RiskTier::kPreferred;
  if (output.route.usable && output.route.controller_route != nullptr &&
      output.route.projection.valid) {
    const double horizon_distance_m =
        std::max(target_station_m - output.route.projection.station_m,
                 output.controller.speed_policy.reference_speed_mps *
                     static_cast<double>(config_.horizon_steps) *
                     static_cast<double>(config_.dynamics.dt_s));
    output.controller.route_required_risk_tier = mppi::maximumRequiredRiskTier(
        *output.route.controller_route,
        static_cast<float>(output.route.projection.station_m),
        static_cast<float>(output.route.projection.station_m +
                           std::max(0.0, horizon_distance_m)));
  }

  const EsdfQueryResult current_clearance = queryConservativeEsdf3D(
      request.world->grid, *request.world->distances_m, request.navigation.state.x,
      request.navigation.state.y, request.navigation.state.z);
  output.controller.rollout_budget = selectMppiRolloutBudget(
      config_.rollout_budget,
      MppiRolloutBudgetObservation{
          .static_world = request.use_static_map,
          .route_available = output.route.usable && output.route.projection.valid,
          .clearance_valid = current_clearance.status == EsdfQueryStatus::kValid,
          .clearance_m = current_clearance.clearance_m,
          .world_age_ms = request.observation_age_ms,
          .required_risk_tier = output.controller.route_required_risk_tier,
      });
  // A hold in place follows no route: with the route and its route-directed
  // candidate in the rollouts a blind vehicle held on its route at 0.1 to
  // 0.2 m/s past its hold point into the dark over B (r813).
  const bool hold_in_place = route_control.hold_xy || rest_in_place;
  const mppi::DeterministicCandidateKind deterministic_candidate =
      planningDeterministicCandidate(output.controller.planning_state,
                                     output.route.usable, output.route.projection.valid,
                                     hold_in_place);
  const std::optional<mppi::RouteReference> route_reference =
      output.controller.planning_state == ProductionMppiPlanningState::kPlanned &&
              output.route.usable && output.route.controller_route != nullptr &&
              output.route.projection.valid
          ? std::optional<mppi::RouteReference>{mppi::RouteReference{
                .points = output.route.controller_route,
                .generation = output.route.generation,
                .initial_station_m =
                    static_cast<float>(output.route.projection.station_m),
                .terminal_cross_track_tolerance_m = routeCrossTrackTolerance3D(
                    config_.route_cross_track_constraints_enabled),
            }}
          : std::nullopt;
  output.controller.request = MppiControllerRequest3D{
      .input =
          mppi::MppiTickInput{
              .initial_state = request.execution_input->state(),
              .target = target,
              .pose_revision = request.execution_input->poseRevision(),
              .obstacle_revision =
                  planningRawRevision(request.use_static_map, request.world->revision,
                                      request.latest_raw_world),
              .expected_esdf_revision =
                  request.world->local_world_generation.gpu_esdf_revision,
              .planning_stamp_ns = request.now_ns,
              .previous_applied_control = request.execution_input->previousControl(),
              .reference_speed_mps =
                  output.controller.speed_policy.enabled
                      ? static_cast<float>(
                            output.controller.speed_policy.reference_speed_mps)
                      : -1.0F,
              .route = hold_in_place ? std::nullopt : route_reference,
              // Blind where it faces, the vehicle turns where it stands
              // to where its route leaves: facing on, it waited out 3 to
              // 30 s before a wall whose silent patch let no speed
              // through, its route leading away from it (r5371).
              .held_route = output.controller.speed_policy.blind_along_motion
                                ? route_reference
                                : std::nullopt,
              .gaze_place = gaze_place,
              .dynamic_aircraft = output.controller.cooperative.mppi.dynamic_aircraft,
              .cooperative_maneuver = output.controller.cooperative.mppi.maneuver,
              .cooperative_acquisition = output.controller.cooperative.mppi.acquisition,
              .active_rollouts = output.controller.rollout_budget.active_rollouts,
              .deterministic_candidate = deterministic_candidate,
              .prefer_route_directed_candidate =
                  !config_.stochastic_trajectory_selection_enabled,
              .force_route_directed_candidate =
                  output.controller.liveness.recovery_active ||
                  output.controller.route_progress.local_reseed_requested,
              .cooperative_avoidance_active =
                  output.controller.cooperative.mppi.avoidance_active,
          },
      .nominal_reseed =
          MppiNominalReseedObservation{
              .route_generation = output.route.generation,
              .local_liveness_generation = output.controller.liveness.reseed_generation,
              .route_liveness_generation =
                  output.controller.route_progress.local_reseed_generation,
          },
      .tick_started = request.tick_started,
      .world_revision = request.world_revision,
      .mode = output.controller.planning_state ==
                          ProductionMppiPlanningState::kMissionGoalPositionHold ||
                      output.controller.planning_state ==
                          ProductionMppiPlanningState::kNoExecutableRouteHold
                  ? MppiControllerMode3D::kStationaryHold
                  : MppiControllerMode3D::kPlan,
  };
  output.status = PlanningCycleStatus3D::kReady;
  return output;
}

} // namespace drone_city_nav

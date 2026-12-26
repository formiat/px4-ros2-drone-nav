#include "production_mppi_execution_holds.hpp"

#include "drone_city_nav/execution_horizon_contract_ros.hpp"
#include "drone_city_nav/mppi/mppi_control_sequence.hpp"

#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string_view>
#include <utility>

#include "production_mppi_execution_detail.hpp"

namespace drone_city_nav {
namespace {

constexpr std::uint64_t kExecutionRevocationReasonMask{0xffU};
constexpr std::uint64_t kExecutionRevocationRequestStep{kExecutionRevocationReasonMask +
                                                        1U};

[[nodiscard]] bool vehicleAtRest(const mppi::State& state) noexcept {
  return std::hypot(
             std::hypot(static_cast<double>(state.vx), static_cast<double>(state.vy)),
             static_cast<double>(state.vz)) <=
         kStationaryExecutionHoldSpeedToleranceMps;
}

[[nodiscard]] bool
failClosedExecutionReason(const ProductionMppiExecutionReason reason) noexcept {
  return reason == ProductionMppiExecutionReason::kNoExecutableHorizon ||
         reason == ProductionMppiExecutionReason::kNoExecutableRoute ||
         reason == ProductionMppiExecutionReason::kUnavailableWorld;
}

} // namespace

ProductionMppiExecutionHolds::ProductionMppiExecutionHolds(
    const ProductionMppiConfig& config, rclcpp::Clock::SharedPtr clock,
    rclcpp::Logger logger, const std::uint64_t horizon_producer_instance_id,
    ProductionMppiExecutionHoldsSources sources)
    : config_{config},
      clock_{std::move(clock)},
      logger_{std::move(logger)},
      horizon_producer_instance_id_{horizon_producer_instance_id},
      sources_{std::move(sources)} {
}

ProductionMppiExecutionPublication ProductionMppiExecutionHolds::publishPositionHold(
    const ProductionMppiExecutionCycle& cycle, const Point3& hold_position,
    const ProductionMppiExecutionReason reason, const ExecutionHoldIntent3D intent) {
  ProductionMppiExecutionPublication& publication = cycle.publicationRef();
  const auto evidence_lock = sources_.evidence_boundary.evidenceWithLatestSensor();
  const RawWorldIngressSnapshot3D world_input = sources_.raw_world_snapshot();
  const std::shared_ptr<const VersionedObservedRawWorld3D> current_observed_raw_world =
      world_input.latest_raw_world != nullptr
          ? world_input.latest_raw_world->authoritativeOwner()
          : nullptr;
  const std::shared_ptr<const VersionedLatestSensorEvidence3D> current_lidar =
      sources_.latest_sensor_evidence.load(std::memory_order_acquire);
  const ExecutionHoldPreparation3D prepared =
      sources_.execution_supervisor.prepareHold(ExecutionHoldRequest3D{
          .intent = intent,
          .requested_position = hold_position,
          .cycle_source_plan = cycle.route.execution.source_snapshot,
          .execution_input = cycle.evidence.execution_input,
          .latest_sensor_evidence = cycle.evidence.latest_sensor_evidence,
          .current_sensor_evidence = current_lidar,
          .current_observed_raw_world = current_observed_raw_world,
          .stationary_capture_observed_raw_world = cycle.evidence.rearm_observed_world,
          .stationary_capture_static_world = cycle.evidence.rearm_static_world,
          .selected_validation_policy = cycle.evidence.selected_policy,
          .stationary_capture_validation_policy = config_.execution.validation_policy,
          .validation_now_ns = cycle.evidence.lidar_validation_now_ns,
          .raw_world_identity_conflicted = world_input.raw_world_identity_conflicted,
          .latest_sensor_identity_conflicted =
              sources_.latest_sensor_evidence_identity_conflicted.load(
                  std::memory_order_acquire),
      });
  if (!prepared.prepared() ||
      prepared.executionInput() != cycle.evidence.execution_input) {
    RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 1000,
        "EXECUTION_HOLD prepared=false stage=%s kind=%s transition=%.*s detail=%.*s",
        executionHoldPreparationStatus3DName(prepared.status),
        executionHoldPreparationKind3DName(prepared.kind),
        static_cast<int>(
            executionRouteTransitionStatus3DName(prepared.transition_status).size()),
        executionRouteTransitionStatus3DName(prepared.transition_status).data(),
        static_cast<int>(
            executionRouteTransitionDetail3DName(prepared.transition_detail).size()),
        executionRouteTransitionDetail3DName(prepared.transition_detail).data());
    return publication;
  }
  const Point3 owned_hold_position = prepared.position;
  if (!insideFlightEnvelope(owned_hold_position, config_.world.flight_envelope)) {
    RCLCPP_ERROR(logger_,
                 "EXECUTION_HORIZON rejected reason=hold_outside_flight_envelope "
                 "target_z=%.3f",
                 owned_hold_position.z);
    return publication;
  }
  if (cycle.controller.finite_path_control_interval_ns <= 0 ||
      cycle.controller.finite_path_control_interval_ns >
          std::numeric_limits<std::int64_t>::max() / 2) {
    return publication;
  }
  const std::int64_t requested_hold_duration_ns =
      reason == ProductionMppiExecutionReason::kGoalCapture
          ? config_.execution.mission_goal_capture_hold_validity_ns
          : config_.execution.stationary_hold_validity_ns;
  const std::int64_t hold_duration_ns = std::max(
      requested_hold_duration_ns, 2 * cycle.controller.finite_path_control_interval_ns);
  const std::optional<std::int64_t> hold_valid_until_ns =
      production_mppi_execution_detail::canonicalHorizonEndTime(cycle.controller.now_ns,
                                                                hold_duration_ns);
  if (!hold_valid_until_ns.has_value()) {
    return publication;
  }
  msg::MppiTrajectoryHorizon horizon = sources_.make_execution_horizon(
      cycle, *hold_valid_until_ns, ProductionMppiExecutionMode::kPositionHold, reason);
  // A hold keeps the heading the vehicle has, but for two things it turns to.
  // The place of a body the memory read and no longer shows (K87): the
  // offboard closes the heading to the one the hold names
  // (stationaryHoldYawRateRadps), so a vehicle held before such a place looks
  // at it and the place is either read or taken off; held 9 s with no
  // executable route, its heading 75 degrees off the place, a vehicle never
  // looked (r4066). And, at a captured goal, the heading the gaze was turning
  // it to when the goal was captured (K121, the hold's target): the turn the
  // arrival began is finished, a body's place is not looked for from a goal.
  // The route's own heading is not named in the other holds: the planned
  // gaze closes it once a horizon is planned.
  const mppi::MppiTickInput* const hold_input = cycle.controller.input;
  const bool goal_captured = reason == ProductionMppiExecutionReason::kGoalCapture;
  float hold_yaw = cycle.evidence.exact_initial_state.yaw;
  if (config_.control.mppi.gaze_follows_motion && hold_input != nullptr) {
    if (goal_captured) {
      hold_yaw = hold_input->target.yaw;
    } else if (hold_input->gaze_place.has_value()) {
      hold_yaw =
          std::atan2(hold_input->gaze_place->y - cycle.evidence.exact_initial_state.y,
                     hold_input->gaze_place->x - cycle.evidence.exact_initial_state.x);
    }
  }
  horizon.stationary_position_hold = true;
  horizon.stationary_hold_position.x = owned_hold_position.x;
  horizon.stationary_hold_position.y = owned_hold_position.y;
  horizon.stationary_hold_position.z = owned_hold_position.z;
  horizon.points.reserve(2U);
  production_mppi_execution_detail::appendStationaryHoldPoint(
      horizon, owned_hold_position, 0, hold_yaw);
  production_mppi_execution_detail::appendStationaryHoldPoint(
      horizon, owned_hold_position, cycle.controller.finite_path_control_interval_ns,
      hold_yaw);

  ExecutionHorizonLeaseCandidate3D candidate;
  const std::shared_ptr<const ExecutionPlan3D> hold_expected = prepared.expectedPlan();
  if (hold_expected == nullptr) {
    return publication;
  }
  if (prepared.kind == ExecutionHoldPreparationKind3D::kTransition &&
      prepared.transition != nullptr) {
    candidate.kind = ExecutionHorizonCommitKind3D::kTransition;
    candidate.expected_plan = hold_expected;
    candidate.transition = prepared.transition;
  } else if (prepared.kind == ExecutionHoldPreparationKind3D::kUnchangedPlan) {
    candidate.kind = ExecutionHorizonCommitKind3D::kUnchangedPlan;
    candidate.expected_plan = hold_expected;
  } else {
    return publication;
  }
  candidate.expected_authority = prepared.expected_authority;
  candidate.certification_plan = hold_expected;
  candidate.stationary_capture_rearm_intent = prepared.stationary_capture_rearm;
  if (sources_.commit_and_publish(cycle, horizon, std::move(candidate)) !=
      ProductionMppiHorizonCommitStatus::kPublished) {
    return publication;
  }
  publication.horizon = {
      mppi::State{.x = static_cast<float>(owned_hold_position.x),
                  .y = static_cast<float>(owned_hold_position.y),
                  .z = static_cast<float>(owned_hold_position.z),
                  .yaw = hold_yaw},
      mppi::State{.x = static_cast<float>(owned_hold_position.x),
                  .y = static_cast<float>(owned_hold_position.y),
                  .z = static_cast<float>(owned_hold_position.z),
                  .yaw = hold_yaw},
  };
  publication.mode = ProductionMppiExecutionMode::kPositionHold;
  publication.reason = reason;
  publication.latest_sensor_obstacle_sequence =
      cycle.evidence.latest_sensor_obstacle_sequence;
  publication.latest_sensor_obstacle_hit_count =
      cycle.evidence.latest_sensor_obstacle_points.size();
  publication.latest_sensor_obstacle_age_ms =
      cycle.evidence.latest_sensor_obstacle_age_ms;
  publication.latest_sensor_obstacle_fresh =
      cycle.evidence.latest_sensor_obstacle_fresh;
  publication.latest_sensor_obstacle_receive_time_fallback =
      cycle.evidence.latest_sensor_obstacle_receive_time_fallback;
  publication.published = true;
  return publication;
}

ProductionMppiExecutionPublication
ProductionMppiExecutionHolds::publishNoExecutablePathHold(
    const ProductionMppiExecutionCycle& cycle,
    const ProductionMppiExecutionReason reason,
    const bool physical_candidate_rejection) {
  const bool mission_goal_hold = cycle.route.planning_state ==
                                 ProductionMppiPlanningState::kMissionGoalPositionHold;
  if (cycle.route.execution.source_snapshot != nullptr &&
      cycle.route.execution.source_snapshot->stationaryHold() != nullptr) {
    // A resident hold is re-leased only when its lease is about to run out.
    // Every re-lease is a new horizon on the wire: it restarts the waypoint
    // capture continuity, and it moves the execution base a pending certified
    // route has to hand off from, so a per-tick refresh keeps a new route from
    // ever activating out of the hold.
    if (!residentHoldLeaseNearExpiry(cycle.controller.now_ns)) {
      return residentOwnerContinuation(reason, cycle.controller.now_ns, {},
                                       mission_goal_hold);
    }
    ProductionMppiExecutionPublication hold = publishPositionHold(
        cycle, cycle.route.execution.source_snapshot->stationaryHold()->position,
        reason, ExecutionHoldIntent3D::kRefreshResident);
    if (hold.published) {
      return hold;
    }
  }
  // A stop that has brought the vehicle to rest is finished. The resting
  // vehicle is handed over exactly as a captured goal is: the execution is
  // revoked, the offboard holds the position it is at, and the next certified
  // route takes the vehicle back from the revoked plan. A stationary hold
  // would need control feedback the offboard stops sending once it holds
  // locally, and its lease would expire with nothing to retire it.
  if (cycle.route.execution.source_snapshot != nullptr &&
      cycle.route.execution.source_snapshot->stopExecution() != nullptr &&
      vehicleAtRest(cycle.evidence.exact_initial_state)) {
    ProductionMppiExecutionPublication completed = publishExecutionRevocation(
        reason, cycle.controller.now_ns, /*physical_route_invalidation=*/true);
    if (completed.published) {
      RCLCPP_INFO(
          logger_,
          "STOP_EXECUTION completed=true speed_mps=%.2f position=(%.2f,%.2f,%.2f) "
          "action=revoke_and_hold_locally",
          std::hypot(std::hypot(cycle.evidence.exact_initial_state.vx,
                                cycle.evidence.exact_initial_state.vy),
                     cycle.evidence.exact_initial_state.vz),
          cycle.evidence.exact_initial_state.x, cycle.evidence.exact_initial_state.y,
          cycle.evidence.exact_initial_state.z);
      return completed;
    }
  }
  // At a captured goal the route's horizon is finished the same way once the
  // vehicle rests: the hold's transfer was refused through it (it still
  // commanded motion, or the gaze still turned), and left to its lease of 4 s
  // the capture waited 5.2 to 7.7 s of the wall clock at every goal (r3317;
  // 1.3 s where the transfer was not refused). Revoked, the vehicle is held
  // where it stands and the capture's hold is armed from the revoked plan.
  if (mission_goal_hold && cycle.route.execution.source_snapshot != nullptr &&
      cycle.route.execution.source_snapshot->finiteExecution() != nullptr &&
      vehicleAtRest(cycle.evidence.exact_initial_state)) {
    ProductionMppiExecutionPublication finished = publishExecutionRevocation(
        reason, cycle.controller.now_ns, /*physical_route_invalidation=*/true);
    if (finished.published) {
      RCLCPP_INFO(
          logger_,
          "GOAL_CAPTURE route_horizon_revoked=true action=hold_locally_and_rearm");
      return finished;
    }
  }
  bool retention_physically_rejected{false};
  bool resident_trajectory_clear{false};
  // At the mission goal the route is finished: re-leasing its finite path
  // would keep extending the lease the goal hold has to outlive.
  if (!mission_goal_hold) {
    if (std::optional<ProductionMppiExecutionPublication> retained =
            sources_.retain_active_finite_path(cycle, reason,
                                               &retention_physically_rejected,
                                               &resident_trajectory_clear);
        retained.has_value()) {
      return *retained;
    }
  }
  const bool physical_route_invalidation =
      physical_candidate_rejection || retention_physically_rejected ||
      cycle.route.execution.physical_trajectory_invalidated ||
      (cycle.route.execution.lifecycle_event.has_value() &&
       (cycle.route.execution.lifecycle_event->kind ==
            RouteLifecycleEventKind3D::kRawInvalidated ||
        cycle.route.execution.lifecycle_event->kind ==
            RouteLifecycleEventKind3D::kLatestSensorInvalidated));
  // Any lifecycle event that ends the resident path's claim on the vehicle
  // leaves the vehicle without a plan to execute, physical or not.
  const bool path_claim_ended =
      cycle.route.execution.lifecycle_event.has_value() &&
      routeLifecycleEventEndsPathClaim3D(cycle.route.execution.lifecycle_event->kind);
  // Physical evidence against the resident path ends that path's claim on the
  // vehicle. Revoking it would hand the moving vehicle to the offboard's local
  // hold, which knows nothing about obstacles; a certified stop is the same
  // decision carried out along a trajectory the world was actually checked
  // against.
  //
  // The same holds for a moving vehicle whatever ended the replacement: a
  // commit refused because a newer scan arrived, or an input no longer fresh,
  // is no evidence against the world, and it was answered by the blind brake
  // all the same (r456: eight revocations above 2 m/s, one at 4.55 m/s, all
  // with neither flag set).
  //
  // Not at the mission goal: there the vehicle is handed to the goal hold, and
  // a stop published in its place is a finite execution the hold's transfer
  // conflicts with. A vehicle that arrived above the rest tolerance was given a
  // fresh stop every second, the hold never took over, the capture gate never
  // saw one horizon for its two seconds, and the mission was not acknowledged
  // although the vehicle stood on the goal for five minutes (r481).
  const bool vehicle_moving =
      !mission_goal_hold && !vehicleAtRest(cycle.evidence.exact_initial_state);
  if (physical_route_invalidation || path_claim_ended || vehicle_moving) {
    // The stop is the resident route's end from where the vehicle stands: the
    // successor is searched from now on, while the vehicle is still braking,
    // not once it has come to rest. The route stays resident through the
    // stop, so the search anchors at the vehicle, and a successor certified
    // while the stop is still braking takes the vehicle from it then: most
    // stops are replaced within a second, at a median of 0.1 to 0.6 s a flight
    // (naipi11's stop_supersession.py on r3820 to r3836). The request is
    // latched per route generation, as for a resident owner the selector
    // invalidated.
    if (physical_route_invalidation && cycle.route.execution.route != nullptr) {
      sources_.handle_physical_trajectory_collision(
          cycle.route.execution.route->identity.generation,
          cycle.route.execution.lifecycle_observed_raw_world != nullptr
              ? cycle.route.execution.lifecycle_observed_raw_world
              : cycle.route.execution.route->observed_raw_world,
          physical_candidate_rejection ? "physical_stop_after_candidate_rejection"
                                       : "physical_stop_after_resident_rejection",
          ProductionMppiPhysicalTrajectoryAuthority::kResidentOwner);
    }
    bool braking_path_blocked{false};
    ProductionMppiExecutionPublication stop =
        sources_.publish_stop_execution(cycle, reason, &braking_path_blocked);
    if (stop.published || stop.resident_owner_continues) {
      return stop;
    }
    // A stop refused because braking along the velocity sweeps into evidence
    // must not be answered by a revocation: the revocation hands the vehicle
    // to the offboard's local hold, which brakes along that same velocity with
    // no world behind it, the motion the certifier has just refused. When the
    // resident trajectory itself still sweeps clear of the newest evidence it
    // is the only motion the world was checked against, and it ends at rest
    // within its lease: the resident owner keeps the vehicle. r440 lost the
    // vehicle to the other choice: the resident trajectory validated, the stop
    // from 5.66 m/s was refused for the wall 4 m ahead, the execution was
    // revoked, and the local hold braked into that wall at 3.83 m/s.
    //
    // A stop refused only for the clearance of its rest pose is the opposite
    // case: its braking path sweeps clear, so the local hold's brake is the
    // shortest clear motion there is, and the revocation stands. r445 flew the
    // resident trajectory on instead, from 3.45 m/s with 2.6 m of free path,
    // and met the wall 1.1 s later at 3.7 m/s.
    if (braking_path_blocked && resident_trajectory_clear) {
      ProductionMppiExecutionPublication continuation = residentOwnerContinuation(
          reason, cycle.controller.now_ns, stop, /*retire_route_on_expiry=*/false);
      if (continuation.resident_owner_continues) {
        return continuation;
      }
    }
    // A vehicle already at rest has no stop to fly, and a revocation cannot
    // be committed while the route stays resident: the plan a suspension
    // leaves is not publishable. Nothing then reached the offboard, which
    // kept flying the last horizon it had accepted — certified before the
    // evidence that has just invalidated it — to that horizon's rest point,
    // and one recorded flight ended against a wall that way. The rest
    // position is held explicitly instead: a stationary hold supersedes the
    // stale horizon on the wire, and the next certified route takes the
    // vehicle back from the hold.
    ProductionMppiExecutionPublication rest_hold = publishRestHold(cycle, reason);
    if (rest_hold.published) {
      return rest_hold;
    }
  }
  if (vehicle_moving) {
    // A revocation hands a moving vehicle to the offboard's blind brake; what
    // led to it is recorded, because no stop line says so when none was tried.
    ++moving_revocations_;
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                         "EXECUTION_REVOCATION moving=true reason=%s speed_mps=%.2f "
                         "physical_route_invalidation=%s path_claim_ended=%s "
                         "resident_trajectory_clear=%s total=%" PRIu64,
                         productionMppiExecutionReasonName(reason),
                         std::hypot(std::hypot(cycle.evidence.exact_initial_state.vx,
                                               cycle.evidence.exact_initial_state.vy),
                                    cycle.evidence.exact_initial_state.vz),
                         physical_route_invalidation ? "true" : "false",
                         path_claim_ended ? "true" : "false",
                         resident_trajectory_clear ? "true" : "false",
                         moving_revocations_);
  }
  ProductionMppiExecutionPublication revocation = publishExecutionRevocation(
      reason, cycle.controller.now_ns, physical_route_invalidation);
  if (revocation.published ||
      executionRevocationAllowed(physical_route_invalidation,
                                 config_.planning.optional_constraints
                                     .nonphysical_execution_revocation_enabled)) {
    return revocation;
  }
  ProductionMppiExecutionPublication continuation = residentOwnerContinuation(
      reason, cycle.controller.now_ns, revocation,
      cycle.route.planning_state ==
          ProductionMppiPlanningState::kMissionGoalPositionHold);
  if (continuation.resident_owner_continues) {
    return continuation;
  }
  // Nothing owns the vehicle any more: no replacement, no retained path and no
  // lease left to continue. Whatever the vehicle is still carrying, it is
  // carrying it without a plan, so it is stopped along a validated trajectory
  // instead of being left to coast into the offboard's blind hold; a vehicle
  // already at rest is held where it is for the same reason.
  ProductionMppiExecutionPublication stop =
      sources_.publish_stop_execution(cycle, reason, nullptr);
  if (stop.published || stop.resident_owner_continues) {
    return stop;
  }
  ProductionMppiExecutionPublication rest_hold = publishRestHold(cycle, reason);
  return rest_hold.published ? rest_hold : continuation;
}

ProductionMppiExecutionPublication ProductionMppiExecutionHolds::publishRestHold(
    const ProductionMppiExecutionCycle& cycle,
    const ProductionMppiExecutionReason reason) {
  if (!vehicleAtRest(cycle.evidence.exact_initial_state)) {
    return {};
  }
  const Point3 measured_rest{cycle.evidence.exact_initial_state.x,
                             cycle.evidence.exact_initial_state.y,
                             cycle.evidence.exact_initial_state.z};
  // The hold rests at the anchor the vehicle last came to rest on, as long as
  // it still stands within the hold tolerance of it; a motion that carried it
  // further away sets a new anchor. Taking every rest hold at the estimate of
  // the moment let the hold walk: in the urban flight r244 six rest holds at
  // a wall, each taken where the vehicle had drifted to since the previous
  // one, carried the anchor 0.3 m towards the wall in ten seconds, and the
  // rotor reached it. The tolerance is the hold certification's own, so a
  // kept anchor is within reach of the hold; one the certification rejects
  // all the same gives way to the measured rest.
  rest_hold_anchor_.release();
  static_cast<void>(rest_hold_anchor_.acquire(measured_rest));
  Point3 rest_position = rest_hold_anchor_.pin().value_or(measured_rest);
  // A plan that owns nothing has no resident evidence an explicit transfer
  // could certify the hold against; the rest hold on such a plan is the
  // stationary rearm, from the input the planning tick labelled for it.
  const bool rest_rearm =
      executionSnapshotRevokedEmpty(cycle.route.execution.source_snapshot) &&
      cycle.evidence.execution_input != nullptr &&
      cycle.evidence.execution_input->stationaryCaptureStateAuthoritative();
  const ExecutionHoldIntent3D intent =
      rest_rearm ? ExecutionHoldIntent3D::kExplicitTransferWithStationaryCaptureRearm
                 : ExecutionHoldIntent3D::kExplicitTransfer;
  ProductionMppiExecutionPublication hold =
      publishPositionHold(cycle, rest_position, reason, intent);
  if (!hold.published && distance3D(rest_position, measured_rest) > 0.0) {
    rest_hold_anchor_.reset();
    static_cast<void>(rest_hold_anchor_.acquire(measured_rest));
    rest_position = measured_rest;
    hold = publishPositionHold(cycle, rest_position, reason, intent);
  }
  if (hold.published) {
    RCLCPP_WARN(logger_,
                "EXECUTION_HOLD rest=true reason=%s position=(%.2f,%.2f,%.2f) "
                "action=hold_rest_position_instead_of_stale_horizon",
                productionMppiExecutionReasonName(reason), rest_position.x,
                rest_position.y, rest_position.z);
  }
  return hold;
}

bool ProductionMppiExecutionHolds::residentHoldLeaseNearExpiry(
    const std::int64_t now_ns) const {
  const std::shared_ptr<const CommittedExecutionAuthority3D> authority =
      sources_.execution_supervisor.authority();
  if (authority == nullptr || !authority->valid() || !authority->owner().valid) {
    return true;
  }
  // Two nominal ticks, or two measured ones when the planning tick runs
  // slower than its nominal rate, so the renewal lands before the lease ends.
  const std::int64_t nominal_margin_ns = static_cast<std::int64_t>(
      std::llround(2.0e9 / std::max(config_.planning.tick_rate_hz, 1.0)));
  const std::int64_t renewal_margin_ns =
      std::max(nominal_margin_ns, 2 * sources_.last_planning_tick_period_ns);
  return authority->owner().valid_until_ns - now_ns <= renewal_margin_ns;
}

ProductionMppiExecutionPublication
ProductionMppiExecutionHolds::residentOwnerContinuation(
    const ProductionMppiExecutionReason replacement_failure_reason,
    const std::int64_t now_ns,
    const ProductionMppiExecutionPublication& unpublished_revocation,
    const bool retire_route_on_expiry) {
  // A non-physical replacement failure leaves the last committed lease in
  // force by policy. Report that state honestly: the vehicle keeps executing
  // the resident planned horizon, nothing was revoked on the wire.
  const std::shared_ptr<const CommittedExecutionAuthority3D> authority =
      sources_.execution_supervisor.authority();
  if (authority == nullptr || !authority->valid()) {
    return unpublished_revocation;
  }
  const ExecutionOwnerIdentity3D& owner = authority->owner();
  const std::shared_ptr<const ExecutionPlan3D>& plan = authority->plan();
  if (owner.valid && now_ns >= owner.valid_until_ns) {
    expireResidentOwner(now_ns, retire_route_on_expiry);
    return unpublished_revocation;
  }
  if (!owner.valid || owner.execution_mode != ExecutionAuthorityMode3D::kPlanned ||
      now_ns < owner.valid_from_ns || plan == nullptr) {
    return unpublished_revocation;
  }
  const mppi::FiniteHorizon* resident_horizon{nullptr};
  if (const FiniteExecutionState3D* const finite = plan->finiteExecution()) {
    resident_horizon = finite->horizon.get();
  } else if (const StopExecution3D* const stop = plan->stopExecution()) {
    resident_horizon = stop->horizon.get();
  }
  if (resident_horizon == nullptr || resident_horizon->controls.empty()) {
    return unpublished_revocation;
  }
  resident_owner_continuation_ticks_.fetch_add(1U, std::memory_order_relaxed);
  ProductionMppiExecutionPublication continuation;
  continuation.horizon = resident_horizon->states;
  continuation.mode = ProductionMppiExecutionMode::kPlanned;
  continuation.reason = replacement_failure_reason;
  continuation.planned_control_count = resident_horizon->controls.size();
  continuation.nominal_prefix_control_count =
      resident_horizon->nominal_prefix_control_count;
  continuation.arrival_control_count = resident_horizon->arrival_control_count;
  continuation.first_control = resident_horizon->controls.front();
  continuation.first_control_available = true;
  continuation.resident_owner_continues = true;
  continuation.terminal_rest_state = true;
  continuation.published = false;
  RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000,
      "EXECUTION_HORIZON resident_owner_continues=true sequence=%" PRIu64
      " replacement_failure=%s remaining_lease_ms=%.1f",
      owner.sequence, productionMppiExecutionReasonName(replacement_failure_reason),
      static_cast<double>(owner.valid_until_ns - now_ns) * 1.0e-6);
  return continuation;
}

ProductionMppiExecutionPublication
ProductionMppiExecutionHolds::publishExecutionRevocation(
    const ProductionMppiExecutionReason reason, const std::int64_t now_ns,
    const bool physical_route_invalidation) {
  ProductionMppiExecutionPublication publication;
  publication.mode = ProductionMppiExecutionMode::kRevoked;
  publication.reason = reason;
  if (!executionRevocationAllowed(physical_route_invalidation,
                                  config_.planning.optional_constraints
                                      .nonphysical_execution_revocation_enabled)) {
    return publication;
  }
  if (!failClosedExecutionReason(reason) || sources_.execution_horizon_pub == nullptr ||
      now_ns <= 0 ||
      sources_.execution_horizon_sequence ==
          std::numeric_limits<std::uint64_t>::max()) {
    return publication;
  }

  const auto lock = sources_.evidence_boundary.evidenceWithInput();
  const std::shared_ptr<const CommittedExecutionAuthority3D> expected_authority =
      sources_.execution_supervisor.authority();
  if (expected_authority == nullptr || !expected_authority->valid()) {
    return publication;
  }
  const std::shared_ptr<const ExecutionPlan3D> expected = expected_authority->plan();
  if (expected == nullptr) {
    return publication;
  }
  // The revocation is committed as a revocation, never as a suspension. The
  // suspension keeps the certified route for a successor to resume from, but
  // the plan it leaves is deliberately not publishable, and an authority
  // transition is committed only to a publishable plan: every suspension
  // offered here was refused, and the revocation returned with nothing sent.
  // Every recorded flight showed the same shape -- the node decided to revoke
  // while the vehicle carried three to five metres a second, no message
  // reached the offboard, and it went on flying the horizon whose evidence had
  // just invalidated it. One of them met a structure a second later. The route
  // the plan was holding is worth less than the vehicle: it is dropped, the
  // offboard is told the horizon is void, and the search replans from the hold
  // the revocation leaves.
  const ExecutionRouteTransitionResult3D transition =
      revokeExecution3D(*expected, expected->version);
  const bool certified_route_preserved =
      expected->route() != nullptr &&
      ((transition.applied() && transition.next != nullptr &&
        transition.next->route() != nullptr) ||
       transition.status == ExecutionRouteTransitionStatus3D::kNoChange);
  const bool transition_required = transition.applied();
  if (!transition_required &&
      transition.status != ExecutionRouteTransitionStatus3D::kNoChange) {
    const std::string_view transition_name =
        executionRouteTransitionStatus3DName(transition.status);
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                         "EXECUTION_HORIZON revoked=false reason=%s "
                         "stage=plan_transition_refused transition=%.*s "
                         "action=stale_horizon_left_on_the_wire",
                         productionMppiExecutionReasonName(reason),
                         static_cast<int>(transition_name.size()),
                         transition_name.data());
    return publication;
  }
  const std::int64_t publication_now_ns = clock_->now().nanoseconds();
  // A revoked snapshot with no live horizon owner already represents the
  // requested tombstone. Do not emit a fresh transport sequence for every
  // duplicate callback; publish only while there is an owner to revoke.
  if (!transition_required && !expected_authority->owner().valid) {
    return publication;
  }
  const bool current_session =
      sources_.offboard_session_admission.valid() &&
      sources_.offboard_session_admission.latest_source_stamp_ns > 0 &&
      sources_.offboard_session_receive_stamp_ns > 0 &&
      publication_now_ns >=
          sources_.offboard_session_admission.latest_source_stamp_ns &&
      publication_now_ns >= sources_.offboard_session_receive_stamp_ns &&
      static_cast<double>(publication_now_ns -
                          sources_.offboard_session_admission.latest_source_stamp_ns) *
              1.0e-6 <=
          config_.execution.maximum_control_feedback_age_ms &&
      static_cast<double>(publication_now_ns -
                          sources_.offboard_session_receive_stamp_ns) *
              1.0e-6 <=
          config_.execution.maximum_control_feedback_age_ms;
  if (!current_session) {
    return publication;
  }
  const std::uint64_t target_offboard_instance_id =
      sources_.offboard_session_admission.current_producer_instance_id;
  if (target_offboard_instance_id == 0U) {
    return publication;
  }

  msg::MppiTrajectoryHorizon revocation;
  revocation.header.stamp = clock_->now();
  revocation.header.frame_id = config_.world.frame_id;
  revocation.producer_instance_id = horizon_producer_instance_id_;
  revocation.target_offboard_instance_id = target_offboard_instance_id;
  revocation.sequence = sources_.execution_horizon_sequence + 1U;
  revocation.valid_from = production_mppi_execution_detail::timeFromNanoseconds(now_ns);
  revocation.valid_until = revocation.valid_from;
  revocation.execution_mode = msg::MppiTrajectoryHorizon::EXECUTION_MODE_REVOKED;
  revocation.execution_reason = static_cast<std::uint8_t>(reason);
  if (assessExecutionHorizonPayload(revocation,
                                    ExecutionHorizonPayloadValidationConfig{
                                        .expected_frame_id = config_.world.frame_id}) !=
      ExecutionHorizonPayloadStatus::kValid) {
    return publication;
  }

  const bool authority_cleared =
      transition_required
          ? sources_.execution_supervisor.commitDetachedTransition(expected_authority,
                                                                   transition) ==
                ExecutionRoutePublicationStatus3D::kPublished
          : sources_.execution_supervisor.clearLeaseIfSame(expected_authority);
  if (!authority_cleared) {
    return publication;
  }
  sources_.execution_horizon_sequence = revocation.sequence;
  if (expected_authority->control().valid) {
    sources_.record_applied_control_discontinuity_locked();
  }
  sources_.execution_horizon_pub->publish(revocation);
  publication.published = true;
  RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000,
      "EXECUTION_HORIZON revoked=true snapshot_version=%" PRIu64 " owner_epoch=%" PRIu64
      " sequence=%" PRIu64 " reason=%s certified_route_preserved=%s",
      transition_required ? transition.next->version : expected->version,
      transition_required ? transition.next->execution_owner_epoch
                          : expected->execution_owner_epoch,
      revocation.sequence, productionMppiExecutionReasonName(reason),
      certified_route_preserved ? "true" : "false");
  return publication;
}

void ProductionMppiExecutionHolds::expireResidentOwner(const std::int64_t now_ns,
                                                       const bool retire_route) {
  const auto lock = sources_.evidence_boundary.evidenceWithInput();
  const std::shared_ptr<const CommittedExecutionAuthority3D> expected_authority =
      sources_.execution_supervisor.authority();
  if (expected_authority == nullptr || !expected_authority->valid()) {
    return;
  }
  const ExecutionOwnerIdentity3D& owner = expected_authority->owner();
  const std::shared_ptr<const ExecutionPlan3D> expected = expected_authority->plan();
  if (!owner.valid || now_ns < owner.valid_until_ns || expected == nullptr) {
    return;
  }
  // A suspended route plan is not publishable, so a detached suspension can
  // never be committed. Mid-route the plan therefore keeps its sticky route
  // and stale finite execution exactly as before the lease expired: the next
  // executable horizon replaces them, and a certified replacement can be
  // handed off against them. Only a finished route, whose mission goal capture
  // is latched, is revoked outright so the stationary capture rearm can take
  // the revoked plan over.
  if (!retire_route) {
    return;
  }
  const ExecutionRouteTransitionResult3D transition =
      revokeExecution3D(*expected, expected->version);
  const bool transition_required = transition.applied();
  if (!transition_required &&
      transition.status != ExecutionRouteTransitionStatus3D::kNoChange) {
    const std::string_view status_name =
        executionRouteTransitionStatus3DName(transition.status);
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                         "EXECUTION_HORIZON owner_expired=true sequence=%" PRIu64
                         " plan_transition=rejected status=%.*s retire_route=%s",
                         owner.sequence, static_cast<int>(status_name.size()),
                         status_name.data(), retire_route ? "true" : "false");
    return;
  }
  ExecutionRoutePublicationStatus3D publication_status{
      ExecutionRoutePublicationStatus3D::kPublished};
  bool authority_cleared{false};
  if (transition_required) {
    publication_status = sources_.execution_supervisor.commitDetachedTransition(
        expected_authority, transition);
    authority_cleared =
        publication_status == ExecutionRoutePublicationStatus3D::kPublished;
  } else {
    authority_cleared =
        sources_.execution_supervisor.clearLeaseIfSame(expected_authority);
  }
  RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000,
      "EXECUTION_HORIZON owner_expired=true sequence=%" PRIu64
      " lease_age_ms=%.1f plan_transition=%s publication=%s "
      "authority_cleared=%s retire_route=%s",
      owner.sequence, static_cast<double>(now_ns - owner.valid_until_ns) * 1.0e-6,
      transition_required ? "applied" : "unchanged",
      executionRoutePublicationStatus3DName(publication_status),
      authority_cleared ? "true" : "false", retire_route ? "true" : "false");
}

void ProductionMppiExecutionHolds::retireGoalHoldForSuccessorLeg() {
  // The completed leg's goal hold has served its purpose once the waypoint is
  // acknowledged. Left resident, it would be re-leased indefinitely and every
  // successor route would have to hand off from it under the hold-evidence
  // ordering; revoked here, the successor activates from an empty base.
  const auto lock = sources_.evidence_boundary.evidenceWithInput();
  const std::shared_ptr<const CommittedExecutionAuthority3D> expected_authority =
      sources_.execution_supervisor.authority();
  if (expected_authority == nullptr || !expected_authority->valid()) {
    return;
  }
  const std::shared_ptr<const ExecutionPlan3D> expected = expected_authority->plan();
  if (expected == nullptr || expected->stationaryHold() == nullptr ||
      expected->finiteExecution() != nullptr) {
    return;
  }
  const ExecutionRouteTransitionResult3D transition =
      revokeExecution3D(*expected, expected->version);
  if (!transition.applied()) {
    const std::string_view status_name =
        executionRouteTransitionStatus3DName(transition.status);
    RCLCPP_WARN(logger_, "MISSION_GOAL_HOLD_RETIRED=false status=%.*s",
                static_cast<int>(status_name.size()), status_name.data());
    return;
  }
  const ExecutionRoutePublicationStatus3D publication_status =
      sources_.execution_supervisor.commitDetachedTransition(expected_authority,
                                                             transition);
  RCLCPP_INFO(logger_, "MISSION_GOAL_HOLD_RETIRED=true publication=%s",
              executionRoutePublicationStatus3DName(publication_status));
}

bool ProductionMppiExecutionHolds::handleRequestedExecutionRevocation(
    const std::int64_t now_ns) {
  const std::uint64_t requested_revocation =
      requested_execution_revocation_.load(std::memory_order_acquire);
  if (!config_.planning.optional_constraints.nonphysical_execution_revocation_enabled) {
    // Callback requests describe evidence/freshness discontinuities, not a
    // certified raw-occupancy intersection. Drain them without turning a
    // transient publication race into a permanent planning barrier.
    handled_execution_revocation_request_ = requested_revocation;
    return false;
  }
  if (requested_revocation == handled_execution_revocation_request_) {
    return false;
  }

  const auto requested_reason = static_cast<ProductionMppiExecutionReason>(
      requested_revocation & kExecutionRevocationReasonMask);
  const ProductionMppiExecutionPublication revocation =
      publishExecutionRevocation(requested_reason, now_ns);
  if (revocation.published) {
    handled_execution_revocation_request_ = requested_revocation;
    return true;
  }

  bool revocation_already_satisfied{false};
  {
    const auto lock = sources_.evidence_boundary.evidenceWithInput();
    const std::shared_ptr<const CommittedExecutionAuthority3D> authority =
        sources_.execution_supervisor.authority();
    const std::shared_ptr<const ExecutionPlan3D> snapshot =
        authority != nullptr ? authority->plan() : nullptr;
    const bool snapshot_has_executable_authority =
        snapshot != nullptr &&
        (snapshot->finiteExecution() != nullptr ||
         snapshot->stopExecution() != nullptr || snapshot->stationaryHold() != nullptr);
    revocation_already_satisfied = !snapshot_has_executable_authority &&
                                   authority != nullptr && !authority->owner().valid;
  }
  if (revocation_already_satisfied) {
    handled_execution_revocation_request_ = requested_revocation;
  }
  return true;
}

void ProductionMppiExecutionHolds::publishFailClosedExecutionRevocation(
    const ProductionMppiExecutionReason reason, const std::int64_t now_ns) {
  // A frame the stack cannot repair (the autopilot's estimate reset beyond
  // K1's tolerance) is a physical discontinuity: the resident horizon was
  // certified in a frame the vehicle no longer flies in, so it is revoked at
  // once whatever the optional nonphysical revocation says, and the offboard
  // brakes at the stack's deceleration. Before, the navigation closed
  // silently and the horizon ran to the end of its lease: r2584 met a tunnel
  // wall at 8.6 m/s 2.3 s after a 7.5 m reset at cruise, r2567 a cave tile at
  // 4.1 m/s after a 3.5 m one (the held-out worlds, roadmap item 33).
  bool frame_reset_unresolved{false};
  {
    const auto lock = sources_.evidence_boundary.input();
    frame_reset_unresolved = sources_.navigation_frame_reset_unresolved;
  }
  if (!executionRevocationAllowed(frame_reset_unresolved,
                                  config_.planning.optional_constraints
                                      .nonphysical_execution_revocation_enabled)) {
    return;
  }
  const std::shared_ptr<const ExecutionPlan3D> snapshot =
      sources_.execution_supervisor.plan();
  const bool authority_present =
      snapshot != nullptr &&
      (snapshot->phase() == ExecutionRoutePhase3D::kRevoked ||
       snapshot->finiteExecution() != nullptr || snapshot->stopExecution() != nullptr ||
       snapshot->stationaryHold() != nullptr);
  if (authority_present) {
    static_cast<void>(
        publishExecutionRevocation(reason, now_ns, frame_reset_unresolved));
  }
}

void ProductionMppiExecutionHolds::requestExecutionRevocation(
    const ProductionMppiExecutionReason reason) noexcept {
  if (!config_.planning.optional_constraints.nonphysical_execution_revocation_enabled ||
      !failClosedExecutionReason(reason)) {
    return;
  }
  const std::uint64_t encoded_reason = static_cast<std::uint8_t>(reason);
  std::uint64_t current =
      requested_execution_revocation_.load(std::memory_order_relaxed);
  while (current <=
         std::numeric_limits<std::uint64_t>::max() - kExecutionRevocationRequestStep) {
    const std::uint64_t desired = ((current & ~kExecutionRevocationReasonMask) +
                                   kExecutionRevocationRequestStep) |
                                  encoded_reason;
    if (requested_execution_revocation_.compare_exchange_weak(
            current, desired, std::memory_order_release, std::memory_order_relaxed)) {
      return;
    }
  }
}

ProductionMppiExecutionPublication ProductionMppiExecutionHolds::publishExplicitHold(
    const ProductionMppiExecutionCycle& cycle, const Point3& hold_position,
    const ProductionMppiExecutionReason reason) {
  // The goal's hold pins the vehicle's measured rest on every lease: a hold
  // held to the position it pinned first could not be certified once the
  // vehicle had moved from it (r2729: 713 leases refused as stale, no capture
  // hold for 700 s), so a vehicle sinking under the autopilot's own altitude
  // hold is followed (r2719), and the register carries the sink.
  const ExecutionHoldIntent3D intent =
      reason == ProductionMppiExecutionReason::kGoalCapture &&
              cycle.route.planning_state ==
                  ProductionMppiPlanningState::kMissionGoalPositionHold
          ? ExecutionHoldIntent3D::kExplicitTransferWithStationaryCaptureRearm
          : ExecutionHoldIntent3D::kExplicitTransfer;
  return publishPositionHold(cycle, hold_position, reason, intent);
}

} // namespace drone_city_nav

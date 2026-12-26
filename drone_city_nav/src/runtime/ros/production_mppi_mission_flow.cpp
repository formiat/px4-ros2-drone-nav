#include "production_mppi_mission_flow.hpp"

#include "drone_city_nav/flight_envelope.hpp"

#include <cinttypes>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "production_mppi_node_types.hpp"

namespace drone_city_nav {
namespace {

[[nodiscard]] builtin_interfaces::msg::Time
timeFromNanoseconds(const std::int64_t nanoseconds) noexcept {
  builtin_interfaces::msg::Time time;
  if (nanoseconds <= 0) {
    return time;
  }
  time.sec = static_cast<std::int32_t>(nanoseconds / 1'000'000'000LL);
  time.nanosec = static_cast<std::uint32_t>(nanoseconds % 1'000'000'000LL);
  return time;
}

[[nodiscard]] std::int64_t
timeNanoseconds(const builtin_interfaces::msg::Time& stamp) noexcept {
  return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

[[nodiscard]] bool finitePoint(const geometry_msgs::msg::Point& point) noexcept {
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

[[nodiscard]] double pointDistance(const Point3& first, const Point3& second) noexcept {
  return std::hypot(std::hypot(first.x - second.x, first.y - second.y),
                    first.z - second.z);
}

} // namespace

ProductionMppiMissionFlow::ProductionMppiMissionFlow(
    const ProductionMppiConfig& config, rclcpp::Clock::SharedPtr clock,
    rclcpp::Logger logger,
    rclcpp::Publisher<msg::MissionWaypointAcknowledgement>::SharedPtr acknowledgement,
    const std::uint64_t horizon_producer_instance_id,
    ProductionMppiMissionFlowSources sources)
    : config_{config},
      clock_{std::move(clock)},
      logger_{std::move(logger)},
      mission_waypoint_acknowledgement_pub_{std::move(acknowledgement)},
      horizon_producer_instance_id_{horizon_producer_instance_id},
      sources_{std::move(sources)},
      mission_goal_{config_.planning.mission_waypoints.front()},
      mission_waypoint_sequence_{std::make_unique<MissionWaypointSequence>(
          config_.planning.mission_waypoints,
          config_.planning.mission_waypoint_sequence)},
      mission_waypoint_capture_gate_{std::make_unique<MissionWaypointCaptureGate>(
          config_.execution.mission_waypoint_capture_gate)},
      objective_replan_anchor_{mission_goal_} {
  navigation_objective_state_.store(
      std::make_shared<const ProductionNavigationObjectiveState>(
          ProductionNavigationObjectiveState{
              .objective = std::make_shared<const ProductionNavigationObjective>(
                  ProductionNavigationObjective{
                      .goal = mission_goal_,
                      .mission_epoch =
                          config_.planning.configured_mission_objective_enabled ? 1U
                                                                                : 0U,
                      .sample_sequence = 0U,
                      .leg_follows = config_.planning.mission_waypoints.size() > 1U,
                  }),
              .minimum_tracking_route_mission_epoch = 0U,
              .minimum_tracking_route_sample_sequence = 0U,
          }),
      std::memory_order_release);
}

void ProductionMppiMissionFlow::beginTick(const std::int64_t now_ns) {
  if (mission_waypoint_capture_gate_) {
    mission_waypoint_capture_gate_->beginTick(now_ns);
  }
}

MissionWaypointUpdate ProductionMppiMissionFlow::updateWaypoint(
    const std::shared_ptr<const ProductionNavigationObjectiveState>& objective_state,
    const ProductionMppiNavigation& navigation,
    const ProductionMppiVehicleStatus& vehicle_status,
    const std::shared_ptr<const CommittedExecutionAuthority3D>& execution_authority,
    const std::uint64_t applied_control_discontinuity_generation,
    const bool applied_control_discontinuity_generation_valid,
    const bool vehicle_status_epoch_stable, const bool goal_capture_latched,
    const std::int64_t now_ns) {
  const std::shared_ptr<const ProductionNavigationObjective> objective =
      objective_state != nullptr ? objective_state->objective : nullptr;
  if (!mission_waypoint_sequence_ || !mission_waypoint_capture_gate_ || !objective ||
      objective->immediate_hold || !mission_waypoint_acknowledgement_pub_ ||
      execution_authority == nullptr || !execution_authority->valid()) {
    if (mission_waypoint_capture_gate_) {
      mission_waypoint_capture_gate_->reset();
    }
    return {};
  }
  // A goal that came in on the objective channel while the mission flew (the
  // mission monitor's return home of roadmap item 19) is the mission's new
  // and only remaining waypoint: the sequence follows the objective, so the
  // capture and its acknowledgement work for it as for a configured goal.
  // The sequence belongs to the planning tick, which is why it is rebased
  // here and not in the channel's callback.
  if (config_.planning.configured_mission_objective_enabled &&
      distance3D(mission_waypoint_sequence_->activeGoal(), objective->goal) >
          config_.execution.mission_waypoint_capture_gate.target_match_tolerance_m) {
    mission_waypoint_sequence_ = std::make_unique<MissionWaypointSequence>(
        std::vector<Point3>{objective->goal},
        config_.planning.mission_waypoint_sequence);
    mission_goal_ = objective->goal;
    mission_waypoint_capture_gate_->reset();
    RCLCPP_INFO(logger_,
                "MISSION_WAYPOINT_SEQUENCE substituted goal=(%.3f,%.3f,%.3f) "
                "mission_epoch=%" PRIu64,
                objective->goal.x, objective->goal.y, objective->goal.z,
                objective->mission_epoch);
  }
  const AppliedControlEvidence3D& applied_control = execution_authority->control();
  const ExecutionOwnerIdentity3D& execution_horizon_owner =
      execution_authority->owner();
  const std::shared_ptr<const ExecutionPlan3D> authority_plan =
      execution_authority->plan();
  const std::uint64_t hold_id =
      authority_plan != nullptr && authority_plan->stationaryHold() != nullptr
          ? authority_plan->stationaryHold()->hold_id
          : 0U;
  const std::uint64_t previous_horizon_sequence_same_hold =
      hold_id != 0U && last_capture_hold_id_ == hold_id &&
              last_capture_hold_sequence_ != execution_horizon_owner.sequence
          ? last_capture_hold_sequence_
          : 0U;
  last_capture_hold_id_ = hold_id;
  last_capture_hold_sequence_ = execution_horizon_owner.sequence;

  const MissionWaypointCaptureGateResult capture =
      mission_waypoint_capture_gate_->update(MissionWaypointCaptureObservation{
          .stamp_ns = now_ns,
          .goal = mission_waypoint_sequence_->activeGoal(),
          .position =
              Point3{navigation.state.x, navigation.state.y, navigation.state.z},
          .velocity =
              Point3{navigation.state.vx, navigation.state.vy, navigation.state.vz},
          .route_target = execution_horizon_owner.route_target,
          .stationary_hold_position = execution_horizon_owner.stationary_hold_position,
          .pose_receive_stamp_ns = navigation.receive_stamp_ns,
          .vehicle_status_receive_stamp_ns = vehicle_status.receive_stamp_ns,
          .horizon_valid_from_ns = execution_horizon_owner.valid_from_ns,
          .horizon_valid_until_ns = execution_horizon_owner.valid_until_ns,
          .feedback_source_stamp_ns = applied_control.source_stamp_ns,
          .feedback_receive_stamp_ns = applied_control.receive_stamp_ns,
          .horizon_producer_instance_id = execution_horizon_owner.producer_instance_id,
          .horizon_sequence = execution_horizon_owner.sequence,
          .hold_id = hold_id,
          .previous_horizon_sequence_same_hold = previous_horizon_sequence_same_hold,
          .target_offboard_instance_id =
              execution_horizon_owner.target_offboard_instance_id,
          .feedback_horizon_producer_instance_id =
              applied_control.horizon_producer_instance_id,
          .feedback_horizon_sequence = applied_control.horizon_sequence,
          .feedback_offboard_instance_id = applied_control.producer_instance_id,
          .feedback_continuity_generation = applied_control_discontinuity_generation,
          .goal_capture_latched = goal_capture_latched,
          .position_velocity_authoritative = navigation.position_velocity_authoritative,
          .vehicle_status_valid = vehicle_status.valid,
          .vehicle_status_epoch_stable = vehicle_status_epoch_stable,
          .armed = vehicle_status.armed,
          .horizon_valid = execution_horizon_owner.valid,
          .horizon_position_hold = execution_horizon_owner.execution_mode ==
                                   ExecutionAuthorityMode3D::kPositionHold,
          .horizon_goal_capture = execution_horizon_owner.execution_reason ==
                                  ExecutionAuthorityReason3D::kGoalCapture,
          .horizon_stationary_position_hold =
              execution_horizon_owner.stationary_position_hold,
          .feedback_valid = applied_control.valid,
          .feedback_position_hold =
              applied_control.execution_mode == ExecutionAuthorityMode3D::kPositionHold,
          .feedback_control_authoritative = applied_control.control_authoritative,
          .feedback_continuity_generation_valid =
              applied_control_discontinuity_generation_valid,
      });
  // A broken witness restarts the gate's own continuity; it is not evidence
  // against the resident hold. Invalidating the applied-control witness here
  // would change its continuity generation, which the next observation would
  // see as another break, and every break would revoke and re-lease the hold.
  if (capture.continuity_broken) {
    ++mission_capture_continuity_breaks_;
    mission_capture_last_break_reason_ = capture.continuity_break_reason;
  }
  if (goal_capture_latched && !capture.ready) {
    RCLCPP_INFO_THROTTLE(
        logger_, *clock_, 1000,
        "MISSION_CAPTURE_GATE ready=false evidence=%s reason=%s continuous_ms=%.0f "
        "breaks=%" PRIu64 " last_break=%s horizon=%" PRIu64 " feedback_horizon=%" PRIu64
        " feedback_age_ms=%.0f",
        capture.evidence_valid ? "valid" : "invalid", capture.ineligibility,
        static_cast<double>(capture.continuous_duration_ns) * 1.0e-6,
        mission_capture_continuity_breaks_, mission_capture_last_break_reason_,
        execution_horizon_owner.sequence, applied_control.horizon_sequence,
        applied_control.source_stamp_ns > 0
            ? static_cast<double>(now_ns - applied_control.source_stamp_ns) * 1.0e-6
            : -1.0);
  }
  if (!capture.ready ||
      mission_waypoint_acknowledgement_sequence_ ==
          std::numeric_limits<std::uint64_t>::max() ||
      mission_waypoint_sequence_->waypointCount() >
          std::numeric_limits<std::uint32_t>::max() ||
      (mission_waypoint_sequence_->activeIndex() + 1U <
           mission_waypoint_sequence_->waypointCount() &&
       objective->mission_epoch == std::numeric_limits<std::uint64_t>::max())) {
    return {};
  }

  MissionWaypointUpdate update;
  std::int64_t acknowledgement_stamp_ns{0};
  {
    // Goal capture is an irreversible mission transition. Linearize it with the
    // exact objective and controller witness sampled by this planning tick so a
    // concurrent objective, status, feedback, or horizon update cannot be
    // acknowledged and then overwritten by the successor leg below.
    const auto lock = sources_.evidence_boundary.inputWithObjectiveReplan();
    const std::int64_t commit_now_ns = clock_->now().nanoseconds();
    const ProductionMppiMissionCaptureCurrency witness =
        sources_.capture_witness_current_locked(ProductionMppiMissionCaptureWitness{
            .navigation = navigation,
            .vehicle_status = vehicle_status,
            .execution_authority = execution_authority,
            .applied_control_discontinuity_generation =
                applied_control_discontinuity_generation,
            .applied_control_discontinuity_generation_valid =
                applied_control_discontinuity_generation_valid,
            .tick_now_ns = now_ns,
            .commit_now_ns = commit_now_ns,
        });
    const bool objective_current =
        navigation_objective_state_.load(std::memory_order_acquire) == objective_state;
    const bool active_goal_current =
        distance3D(mission_waypoint_sequence_->activeGoal(), objective->goal) <=
        config_.execution.mission_waypoint_capture_gate.target_match_tolerance_m;
    if (!witness.commit_time || !objective_current || !witness.navigation ||
        !witness.status || !witness.authority || !witness.owner || !witness.feedback ||
        !witness.feedback_continuity || !witness.revocation || !active_goal_current) {
      RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 1000,
          "MISSION_CAPTURE_COMMIT rejected=true commit_time=%s objective=%s "
          "navigation=%s status=%s authority=%s owner=%s feedback=%s "
          "feedback_continuity=%s revocation=%s active_goal=%s",
          witness.commit_time ? "current" : "stale",
          objective_current ? "current" : "stale",
          witness.navigation ? "current" : "stale",
          witness.status ? "current" : "stale", witness.authority ? "current" : "stale",
          witness.owner ? "current" : "stale", witness.feedback ? "current" : "stale",
          witness.feedback_continuity ? "current" : "stale",
          witness.revocation ? "current" : "stale",
          active_goal_current ? "current" : "stale");
      return {};
    }

    acknowledgement_stamp_ns = commit_now_ns;
    update = mission_waypoint_sequence_->acknowledgeGoalCapture();
    if (update.advanced) {
      mission_goal_ = mission_waypoint_sequence_->activeGoal();
      // The successor leg is a non-tracking objective, so it carries no minimum
      // tracking-route requirement. Publishing both halves together keeps the
      // requirement from outliving the epoch that produced it.
      navigation_objective_state_.store(
          std::make_shared<const ProductionNavigationObjectiveState>(
              ProductionNavigationObjectiveState{
                  .objective = std::make_shared<const ProductionNavigationObjective>(
                      ProductionNavigationObjective{
                          .goal = mission_goal_,
                          .mission_epoch = objective->mission_epoch + 1U,
                          .sample_sequence = 0U,
                          .stamp_ns = commit_now_ns,
                          .immediate_hold = false,
                          .leg_follows =
                              mission_waypoint_sequence_->activeIndex() + 1U <
                              mission_waypoint_sequence_->waypointCount(),
                      }),
              }),
          std::memory_order_release);
      // Keep the completed leg's wire owner as the revocation witness, but make
      // its applied-control evidence unusable as soon as the objective epoch
      // advances. The next planning tick must linearize the queued revocation
      // before it can publish an owner for the successor leg.
      sources_.invalidate_applied_control_witness_locked();
      sources_.revoke_execution_for_objective();
      objective_replan_anchor_ = mission_goal_;
      objective_replan_stamp_ns_ = commit_now_ns;
    }
  }
  if (!update.waypoint_completed) {
    mission_waypoint_capture_gate_->reset();
    return update;
  }
  publishAcknowledgement(*objective, update, applied_control, execution_horizon_owner,
                         acknowledgement_stamp_ns);
  mission_waypoint_capture_gate_->reset();
  if (!update.advanced) {
    RCLCPP_INFO(logger_,
                "MISSION_WAYPOINT_ACKNOWLEDGED completed_index=%zu waypoint_count=%zu "
                "terminal=true horizon=%" PRIu64 " offboard=%" PRIu64
                " goal=(%.3f,%.3f,%.3f)",
                update.completed_index, mission_waypoint_sequence_->waypointCount(),
                execution_horizon_owner.sequence,
                execution_horizon_owner.target_offboard_instance_id, objective->goal.x,
                objective->goal.y, objective->goal.z);
    return update;
  }

  sources_.retire_goal_hold_for_successor_leg();
  sources_.release_route_for_objective();
  RCLCPP_INFO(logger_,
              "MISSION_WAYPOINT_ACKNOWLEDGED completed_index=%zu waypoint_count=%zu "
              "horizon=%" PRIu64 " offboard=%" PRIu64
              " goal=(%.3f,%.3f,%.3f) next_goal=(%.2f,%.2f,%.2f)",
              update.completed_index, mission_waypoint_sequence_->waypointCount(),
              execution_horizon_owner.sequence,
              execution_horizon_owner.target_offboard_instance_id, objective->goal.x,
              objective->goal.y, objective->goal.z, mission_goal_.x, mission_goal_.y,
              mission_goal_.z);
  return update;
}

void ProductionMppiMissionFlow::publishAcknowledgement(
    const ProductionNavigationObjective& completed_objective,
    const MissionWaypointUpdate& update,
    const AppliedControlEvidence3D& applied_control,
    const ExecutionOwnerIdentity3D& execution_horizon_owner,
    const std::int64_t now_ns) {
  msg::MissionWaypointAcknowledgement acknowledgement;
  acknowledgement.header.stamp = timeFromNanoseconds(now_ns);
  acknowledgement.header.frame_id = config_.world.frame_id;
  acknowledgement.producer_instance_id = horizon_producer_instance_id_;
  acknowledgement.acknowledgement_sequence =
      ++mission_waypoint_acknowledgement_sequence_;
  acknowledgement.mission_epoch = completed_objective.mission_epoch;
  acknowledgement.completed_waypoint_index =
      static_cast<std::uint32_t>(update.completed_index);
  acknowledgement.completed_waypoint_count =
      static_cast<std::uint32_t>(mission_waypoint_sequence_->completedWaypointCount());
  acknowledgement.waypoint_count =
      static_cast<std::uint32_t>(mission_waypoint_sequence_->waypointCount());
  acknowledgement.active_waypoint_index =
      static_cast<std::uint32_t>(mission_waypoint_sequence_->activeIndex());
  acknowledgement.mission_completed = update.mission_completed;
  const Point3& completed_goal = completed_objective.goal;
  acknowledgement.completed_goal.x = completed_goal.x;
  acknowledgement.completed_goal.y = completed_goal.y;
  acknowledgement.completed_goal.z = completed_goal.z;
  acknowledgement.horizon_producer_instance_id =
      execution_horizon_owner.producer_instance_id;
  acknowledgement.horizon_sequence = execution_horizon_owner.sequence;
  acknowledgement.offboard_producer_instance_id =
      execution_horizon_owner.target_offboard_instance_id;
  acknowledgement.horizon_valid_from =
      timeFromNanoseconds(execution_horizon_owner.valid_from_ns);
  acknowledgement.horizon_valid_until =
      timeFromNanoseconds(execution_horizon_owner.valid_until_ns);
  acknowledgement.witness_stamp = timeFromNanoseconds(applied_control.source_stamp_ns);
  acknowledgement.route_target.x = execution_horizon_owner.route_target.x;
  acknowledgement.route_target.y = execution_horizon_owner.route_target.y;
  acknowledgement.route_target.z = execution_horizon_owner.route_target.z;
  acknowledgement.stationary_hold_position.x =
      execution_horizon_owner.stationary_hold_position.x;
  acknowledgement.stationary_hold_position.y =
      execution_horizon_owner.stationary_hold_position.y;
  acknowledgement.stationary_hold_position.z =
      execution_horizon_owner.stationary_hold_position.z;
  mission_waypoint_acknowledgement_pub_->publish(acknowledgement);
}

std::shared_ptr<const ProductionNavigationObjectiveState>
ProductionMppiMissionFlow::objectiveState() const {
  return navigation_objective_state_.load(std::memory_order_acquire);
}

std::shared_ptr<const ProductionNavigationObjective>
ProductionMppiMissionFlow::objective() const {
  const std::shared_ptr<const ProductionNavigationObjectiveState> state =
      navigation_objective_state_.load(std::memory_order_acquire);
  return state != nullptr ? state->objective : nullptr;
}

void ProductionMppiMissionFlow::onNavigationObjective(
    const msg::NavigationObjective& message) {
  const FlightEnvelopeStatus target_altitude_status =
      evaluateFlightEnvelopeAltitude(message.position.z, config_.world.flight_envelope);
  if (target_altitude_status != FlightEnvelopeStatus::kValid) {
    RCLCPP_WARN(logger_,
                "NAVIGATION_OBJECTIVE rejected mission_epoch=%" PRIu64
                " sample=%" PRIu64 " reason=flight_envelope_%s target_z=%.3f",
                message.mission_epoch, message.sample_sequence,
                flightEnvelopeStatusName(target_altitude_status), message.position.z);
    return;
  }
  if (!finitePoint(message.position) ||
      message.objective_type != msg::NavigationObjective::OBJECTIVE_TYPE_POSITION ||
      message.terminal_policy >
          msg::NavigationObjective::TERMINAL_POLICY_IMMEDIATE_HOLD) {
    RCLCPP_WARN(logger_,
                "NAVIGATION_OBJECTIVE rejected mission_epoch=%" PRIu64
                " sample=%" PRIu64 " reason=invalid_payload",
                message.mission_epoch, message.sample_sequence);
    return;
  }
  std::shared_ptr<const ProductionNavigationObjectiveState> previous_state;
  std::shared_ptr<const ProductionNavigationObjective> previous;
  {
    const auto lock = sources_.evidence_boundary.input();
    previous_state = navigation_objective_state_.load(std::memory_order_acquire);
  }
  if (previous_state != nullptr) {
    previous = previous_state->objective;
  }
  if (previous && message.mission_epoch < previous->mission_epoch) {
    return;
  }
  if (previous && message.mission_epoch == previous->mission_epoch &&
      message.sample_sequence <= previous->sample_sequence) {
    return;
  }

  const std::int64_t objective_stamp_ns = timeNanoseconds(message.stamp);
  const Point3 unconstrained_goal{message.position.x, message.position.y,
                                  message.position.z};
  const std::optional<double> bounded_goal_z =
      clampToFlightEnvelope(unconstrained_goal.z, config_.world.flight_envelope);
  if (!bounded_goal_z.has_value()) {
    RCLCPP_WARN(logger_,
                "NAVIGATION_OBJECTIVE rejected mission_epoch=%" PRIu64
                " sample=%" PRIu64 " reason=invalid_target_altitude target_z=%.3f",
                message.mission_epoch, message.sample_sequence, unconstrained_goal.z);
    return;
  }
  const Point3 goal{unconstrained_goal.x, unconstrained_goal.y, *bounded_goal_z};
  const auto objective = std::make_shared<const ProductionNavigationObjective>(
      ProductionNavigationObjective{
          .goal = goal,
          .mission_epoch = message.mission_epoch,
          .sample_sequence = message.sample_sequence,
          .stamp_ns = objective_stamp_ns,
          .immediate_hold = message.terminal_policy ==
                            msg::NavigationObjective::TERMINAL_POLICY_IMMEDIATE_HOLD,
      });
  bool request_replan = false;
  const std::int64_t now_ns = clock_->now().nanoseconds();
  const bool execution_lineage_changed =
      previous != nullptr && (previous->mission_epoch != objective->mission_epoch ||
                              previous->immediate_hold != objective->immediate_hold);
  {
    const auto lock = sources_.evidence_boundary.inputWithObjectiveReplan();
    if (navigation_objective_state_.load(std::memory_order_acquire) != previous_state) {
      return;
    }
    const bool epoch_changed =
        !previous || previous->mission_epoch != message.mission_epoch;
    const bool moved = pointDistance(goal, objective_replan_anchor_) >=
                       config_.planning.dynamic_objective_replan_distance_m;
    const bool period_elapsed =
        objective_replan_stamp_ns_ <= 0 ||
        static_cast<double>(now_ns - objective_replan_stamp_ns_) * 1.0e-9 >=
            config_.planning.dynamic_objective_replan_period_s;
    request_replan = epoch_changed || (moved && period_elapsed);
    navigation_objective_state_.store(
        std::make_shared<const ProductionNavigationObjectiveState>(
            ProductionNavigationObjectiveState{.objective = objective}),
        std::memory_order_release);
    if (request_replan) {
      objective_replan_anchor_ = goal;
      objective_replan_stamp_ns_ = now_ns;
    }
    if (execution_lineage_changed) {
      sources_.revoke_execution_for_objective();
    }
  }
  sources_.request_static_world_work();
  if (request_replan) {
    sources_.release_route_for_objective();
  }
  RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000,
      "NAVIGATION_OBJECTIVE accepted mission_epoch=%" PRIu64 " sample=%" PRIu64
      " type=position goal=(%.2f,%.2f,%.2f) policy=%s replan=%s",
      message.mission_epoch, message.sample_sequence, goal.x, goal.y, goal.z,
      objective->immediate_hold ? "immediate_hold" : "position_hold",
      request_replan ? "true" : "false");
}

} // namespace drone_city_nav

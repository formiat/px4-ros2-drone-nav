
#include <cmath>

#include "mppi_offboard_node.hpp"

namespace drone_city_nav {

void MppiOffboardNode::onHorizon(const msg::MppiTrajectoryHorizon& horizon) {
  if (horizon.target_offboard_instance_id != offboard_producer_instance_id_) {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "EXECUTION_HORIZON rejected producer=%" PRIu64 " sequence=%" PRIu64
        " target_offboard=%" PRIu64 " current_offboard=%" PRIu64
        " reason=non_current_offboard_session",
        horizon.producer_instance_id, horizon.sequence,
        horizon.target_offboard_instance_id, offboard_producer_instance_id_);
    return;
  }

  const ExecutionHorizonAdmissionCandidate candidate{
      .producer_instance_id = horizon.producer_instance_id,
      .sequence = horizon.sequence,
      .source_stamp_ns = executionHorizonTimeNanoseconds(horizon.header.stamp),
      .valid_from_ns = executionHorizonTimeNanoseconds(horizon.valid_from),
      .content_fingerprint = executionHorizonContentFingerprint(horizon),
  };
  const std::uint64_t previous_sequence = horizon_admission_.current_sequence;
  const ExecutionHorizonPayloadStatus payload_status = assessExecutionHorizonPayload(
      horizon, ExecutionHorizonPayloadValidationConfig{
                   .expected_frame_id = "map",
                   .flight_envelope = &flight_envelope_config_,
               });
  const bool revoked =
      horizon.execution_mode == msg::MppiTrajectoryHorizon::EXECUTION_MODE_REVOKED;
  const bool expired =
      !revoked &&
      now().nanoseconds() >= executionHorizonTimeNanoseconds(horizon.valid_until);
  const bool rearm_blocked = execution_horizon_rearm_required_ && !revoked;
  const bool payload_admissible =
      payload_status == ExecutionHorizonPayloadStatus::kValid && !expired &&
      !rearm_blocked;
  const ExecutionHorizonAdmissionResult admission =
      admitExecutionHorizonIdentity(horizon_admission_, candidate, payload_admissible);
  if (admission.state_advanced) {
    horizon_admission_ = admission.next_state;
  }
  if (admission.revoke) {
    // A newer current-producer identity or an ambiguity is authoritative even
    // when its payload is unusable. A rejected prospective producer does not
    // receive authority and therefore cannot clear the resident horizon.
    horizon_.reset();
  }
  if (admission.replay) {
    // An exact replay proves no new lease or evidence. A rejected exact
    // identity remains tombstoned and cannot be repaired in place.
    return;
  }
  if (!admission.accept_identity &&
      (!candidate.valid() || payload_admissible || admission.stale ||
       admission.conflict || admission.retired_capacity_exhausted ||
       admission.prospective_capacity_exhausted)) {
    const char* reason = "invalid_identity";
    if (admission.conflict) {
      reason = "identity_content_conflict";
    } else if (admission.stale) {
      reason = "stale_identity";
    } else if (admission.retired_capacity_exhausted) {
      reason = "retired_identity_capacity_exhausted";
    } else if (admission.prospective_capacity_exhausted) {
      reason = "prospective_identity_capacity_exhausted";
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "EXECUTION_HORIZON rejected producer=%" PRIu64
                         " sequence=%" PRIu64 " current_producer=%" PRIu64
                         " current_sequence=%" PRIu64 " reason=%s",
                         horizon.producer_instance_id, horizon.sequence,
                         horizon_admission_.current_producer_instance_id,
                         horizon_admission_.current_sequence, reason);
    return;
  }
  if (payload_status != ExecutionHorizonPayloadStatus::kValid || expired ||
      rearm_blocked) {
    std::string_view rejection_reason{"vehicle_disarmed_require_new_identity"};
    if (payload_status != ExecutionHorizonPayloadStatus::kValid) {
      rejection_reason = executionHorizonPayloadStatusName(payload_status);
    } else if (expired) {
      rejection_reason = "expired_validity_window";
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "EXECUTION_HORIZON rejected sequence=%" PRIu64
                         " previous=%" PRIu64 " reason=%.*s",
                         horizon.sequence, previous_sequence,
                         static_cast<int>(rejection_reason.size()),
                         rejection_reason.data());
    return;
  }
  if (!admission.payload_installable) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "EXECUTION_HORIZON rejected producer=%" PRIu64
                         " sequence=%" PRIu64
                         " reason=non_advancing_timestamp_identity_tombstoned",
                         horizon.producer_instance_id, horizon.sequence);
    return;
  }
  if (revoked) {
    horizon_.reset();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "EXECUTION_HORIZON revoked=true producer=%" PRIu64
                         " sequence=%" PRIu64
                         " reason=%s action=local_non_authoritative_hold",
                         horizon.producer_instance_id, horizon.sequence,
                         executionReasonName(horizon.execution_reason));
    return;
  }
  const bool execution_changed = !horizon_.has_value() ||
                                 horizon_->execution_mode != horizon.execution_mode ||
                                 horizon_->execution_reason != horizon.execution_reason;
  horizon_ = horizon;
  horizon_flown_ = false;
  horizon_received_ns_ = now().nanoseconds();
  unavailable_path_hold_pin_.release();
  RCLCPP_INFO(get_logger(),
              "EXECUTION_HORIZON accepted=true producer=%" PRIu64 " sequence=%" PRIu64
              " mode=%s",
              horizon.producer_instance_id, horizon.sequence,
              executionModeName(horizon.execution_mode));
  if (execution_changed) {
    RCLCPP_INFO(get_logger(),
                "EXECUTION_HORIZON mode=%s reason=%s sequence=%" PRIu64 " hold=%s"
                " target=(%.3f,%.3f,%.3f)",
                executionModeName(horizon.execution_mode),
                executionReasonName(horizon.execution_reason), horizon.sequence,
                horizon.stationary_position_hold ? "true" : "false",
                horizon.stationary_hold_position.x, horizon.stationary_hold_position.y,
                horizon.stationary_hold_position.z);
  }
}

bool MppiOffboardNode::horizonFresh() const {
  if (!horizon_.has_value()) {
    return false;
  }
  const std::int64_t now_ns = now().nanoseconds();
  return now_ns >= executionHorizonTimeNanoseconds(horizon_->valid_from) &&
         now_ns < executionHorizonTimeNanoseconds(horizon_->valid_until);
}

bool MppiOffboardNode::stationaryPositionHoldActive() const noexcept {
  return horizon_.has_value() && horizon_->stationary_position_hold && horizonFresh();
}

bool MppiOffboardNode::plannedFinitePathFresh() const {
  return horizon_.has_value() &&
         horizon_->execution_mode ==
             msg::MppiTrajectoryHorizon::EXECUTION_MODE_PLANNED &&
         horizonFresh();
}

bool MppiOffboardNode::plannedFinitePathCompleted() const {
  return horizon_.has_value() &&
         horizon_->execution_mode ==
             msg::MppiTrajectoryHorizon::EXECUTION_MODE_PLANNED &&
         now().nanoseconds() >= executionHorizonTimeNanoseconds(horizon_->valid_until);
}

// A planned horizon flown past its renewal promise (specification K89): the
// planner said when the next would come, the speeds were planned for that
// long a reaction, and what was seen since has no answer in this one.
bool MppiOffboardNode::plannedFinitePathOverdue() const {
  if (!horizon_.has_value() || !plannedFinitePathFresh()) {
    return false;
  }
  const std::int64_t promise_ns = horizon_->renewal_promise_ns > 0
                                      ? horizon_->renewal_promise_ns
                                      : kHorizonRenewalPromiseFloorNs;
  return now().nanoseconds() - horizon_received_ns_ > promise_ns;
}

// Level, holding no position: a position held on a dead-reckoned estimate
// tipped the landed vehicle over (r881). At 0.7 m/s one touched at 1.04.
// Not descending, the same level hold keeps the vehicle where a stationary
// hold stood when dead reckoning began, before the descent is due.
void MppiOffboardNode::publishDeadReckoningLandingSetpoint(const bool descending) {
  constexpr double kLandingSpeedMps{0.5};
  constexpr double nan{std::numeric_limits<double>::quiet_NaN()};
  // The ring keeps the surfaces it sees off the body (the reflex of K19);
  // without a heading the descent is vertical as before.
  const TofRingRanges ranges = freshTofRingRanges();
  Point2 reflex = heading_valid_
                      ? blind_descent_reflex_.observe(
                            ranges, now().nanoseconds(),
                            px4_map_transform_.mapYawToPx4Heading(heading_rad_))
                      : Point2{0.0, 0.0};
  setpoint_pub_->publish(buildMppiTrajectorySetpoint(
      nowMicros(), reflex, descending ? -kLandingSpeedMps : 0.0, Point2{0.0, 0.0}, nan,
      nan, 0.0));
  // A throttle of its own for each: sharing one, the hold's lines kept the
  // descent's first line up to 2 s behind its start (r1459 to r1461).
  if (descending) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "DEAD_RECKONING_LANDING descending=true reflex=(%.2f,%.2f) "
                         "ring_m=(%.2f,%.2f,%.2f,%.2f) down_m=%.2f",
                         reflex.x, reflex.y, ranges.front_m.value_or(-1.0),
                         ranges.back_m.value_or(-1.0), ranges.left_m.value_or(-1.0),
                         ranges.right_m.value_or(-1.0), ranges.down_m.value_or(-1.0));
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "DEAD_RECKONING_HOLD level=true reflex=(%.2f,%.2f) "
                         "ring_m=(%.2f,%.2f,%.2f,%.2f) down_m=%.2f",
                         reflex.x, reflex.y, ranges.front_m.value_or(-1.0),
                         ranges.back_m.value_or(-1.0), ranges.left_m.value_or(-1.0),
                         ranges.right_m.value_or(-1.0), ranges.down_m.value_or(-1.0));
  }
}

// Specification K30 (the owner's decision of 2026-10-10): a mission ends with
// a landing where the vehicle stands, on the floor below it, and the
// autopilot's own disarm once it detects the landing (COM_DISARM_LAND). The
// position is held where the landing began and the vehicle descends at the
// blind descent's 0.5 m/s, which the touchdown rule (A9) admits. A landed
// vehicle holds no position: the estimate stepped 0.75 m under one standing
// on the ground, the hold answered with tilt, and the vehicle went over onto
// a rotor before the autopilot disarmed it (r3261; r881 for the dead-reckoned
// landing). A descent that has flowed at 0.35 m/s and then stays slower than
// 0.15 m/s for 0.2 s, with a body that has stopped turning (K105,
// LandingStanding), stands on the ground, and from there to the disarm the
// setpoint is the level one, latched: the estimate's altitude creeps down
// under a vehicle on the ground, and read as a descent again it handed the
// vehicle back to the position hold, which tipped r3271 over 4 s after its
// touchdown. On the ground the descent's 0.5 m/s stays in the setpoint with g
// fed forward downwards and nought in the plane: the collective thrust at its
// floor at once, and the descent commanded that the autopilot's land detector
// needs to read a ground contact (1.1 LNDMC_Z_VEL_MAX under the climb rate's
// control). The velocity loop alone wound the thrust down over seconds, and a
// vehicle whose first leg met the park's mesh rotating at 23 deg/s, over the
// detector's 20, stood with the descent's thrust and turned over 2 s later
// (r3271, r3275, r3283); g without the descent left the detector without a
// contact (r3284), and an acceleration alone under the acceleration flag set
// its minimal thrust (MPC_MANTHR_MIN + 0.01) under the controller's floor
// (MPC_THR_MIN, r3287): neither disarmed.
void MppiOffboardNode::publishMissionLandingSetpoint() {
  constexpr double kLandingSpeedMps{0.5};
  constexpr double nan{std::numeric_limits<double>::quiet_NaN()};
  constexpr double kGravityMps2{9.80665};
  if (mission_landing_standing_.observe(now().nanoseconds(), velocity_up_mps_,
                                        body_tilt_rad_)) {
    setpoint_pub_->publish(
        buildMppiTrajectorySetpoint(nowMicros(), Point2{nan, nan}, -kLandingSpeedMps,
                                    Point2{0.0, 0.0}, -kGravityMps2, nan, 0.0));
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                         "MISSION_LANDING grounded=true altitude_m=%.2f",
                         mapAltitudeM());
    return;
  }
  setpoint_pub_->publish(
      buildPositionTrajectorySetpoint(nowMicros(), mission_landing_local_, nan,
                                      mission_landing_yaw_rad_, -kLandingSpeedMps));
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                       "MISSION_LANDING descending=true altitude_m=%.2f",
                       mapAltitudeM());
}

void MppiOffboardNode::publishTakeoffSetpoint() {
  setpoint_pub_->publish(buildPositionTrajectorySetpoint(
      nowMicros(), Point2{local_x_, local_y_},
      takeoffAltitudeM() - px4_map_transform_.map_origin.z,
      px4_map_transform_.mapYawToPx4Heading(heading_rad_)));
}

bool MppiOffboardNode::publishPrestartPlannedHorizonReceipt() {
  if (!plannedFinitePathFresh()) {
    return false;
  }
  // The takeoff/hover setpoint was emitted immediately before this receipt.
  // It proves delivery of the exact planned identity for cooperative startup,
  // but remains non-authoritative until mission-start permits trajectory use.
  publishAppliedControlFeedback(Point2{}, 0.0, 0.0, 0.0, false,
                                msg::MppiControlFeedback::EXECUTION_MODE_PLANNED);
  return true;
}

Point3 MppiOffboardNode::restPlace(const Point3& commanded) {
  rest_commanded_ = true;
  const Point3 place = rest_anchor_.keep(commanded);
  if (place.x != commanded.x || place.y != commanded.y || place.z != commanded.z) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "REST_ANCHOR kept=true place=(%.3f,%.3f,%.3f) "
                         "commanded=(%.3f,%.3f,%.3f)",
                         place.x, place.y, place.z, commanded.x, commanded.y,
                         commanded.z);
  }
  return place;
}

bool MppiOffboardNode::publishStationaryPositionHoldSetpoint() {
  if (!horizon_.has_value()) {
    return false;
  }
  const geometry_msgs::msg::Point& target = horizon_.value().stationary_hold_position;
  const Point2 commanded =
      px4_map_transform_.mapPositionToLocal(Point2{target.x, target.y});
  const Point3 place = restPlace(
      Point3{commanded.x, commanded.y, target.z - px4_map_transform_.map_origin.z});
  const Point2 local_target{place.x, place.y};
  // The hold keeps the heading the vehicle has, unless it names another: the
  // place of a body the vehicle has not looked at (K87), turned to at the
  // gaze's rate.
  const double map_yaw_rate =
      horizon_->points.empty()
          ? 0.0
          : stationaryHoldYawRateRadps(horizon_->points.front().yaw_rad, heading_rad_);
  if (map_yaw_rate != 0.0) {
    setpoint_pub_->publish(buildTurningPositionTrajectorySetpoint(
        nowMicros(), local_target, place.z,
        px4_map_transform_.mapYawRateToPx4(map_yaw_rate)));
  } else {
    setpoint_pub_->publish(buildPositionTrajectorySetpoint(
        nowMicros(), local_target, place.z,
        px4_map_transform_.mapYawToPx4Heading(heading_rad_)));
  }
  // This exact non-authoritative witness is valid only because the matching
  // certified stationary setpoint was emitted immediately above.
  publishAppliedControlFeedback(Point2{}, 0.0, map_yaw_rate, 0.0, false,
                                msg::MppiControlFeedback::EXECUTION_MODE_POSITION_HOLD);
  return true;
}

void MppiOffboardNode::publishCompletedFinitePathHoldSetpoint() {
  if (!horizon_.has_value() || horizon_->points.empty()) {
    return;
  }
  const msg::MppiHorizonPoint& terminal = horizon_->points.back();
  const Point2 local_target = px4_map_transform_.mapPositionToLocal(
      Point2{terminal.position.x, terminal.position.y});
  setpoint_pub_->publish(buildPositionTrajectorySetpoint(
      nowMicros(), local_target, terminal.position.z - px4_map_transform_.map_origin.z,
      px4_map_transform_.mapYawToPx4Heading(terminal.yaw_rad)));
  const Point2 map_position =
      px4_map_transform_.localPositionToMap(Point2{local_x_, local_y_});
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                       "FINITE_EXECUTION_PATH terminal_hold=true sequence=%" PRIu64
                       " target=(%.3f,%.3f,%.3f) current=(%.3f,%.3f,%.3f) speed=%.3f",
                       horizon_admission_.current_sequence, terminal.position.x,
                       terminal.position.y, terminal.position.z, map_position.x,
                       map_position.y, mapAltitudeM(), currentSpeedMps());
}

bool MppiOffboardNode::publishHorizonSetpoint() {
  if (!horizon_.has_value() || !horizonFresh()) {
    return false;
  }
  const msg::MppiTrajectoryHorizon& horizon = horizon_.value();
  const std::int64_t elapsed_ns = executionHorizonTimeAheadNs(
      now().nanoseconds() - executionHorizonTimeNanoseconds(horizon.valid_from),
      control_lookahead_ns_);
  const std::optional<ExecutionHorizonBracket> bracket = executionHorizonBracketAt(
      horizon.points.size(), horizon.control_interval_ns, elapsed_ns);
  if (!bracket || !bracket->valid()) {
    return false;
  }
  const auto& first = horizon.points[bracket->lower_index];
  const auto& second = horizon.points[bracket->upper_index];
  const double ratio = bracket->ratio();
  const Point2 map_position{interpolate(first.position.x, second.position.x, ratio),
                            interpolate(first.position.y, second.position.y, ratio)};
  Point2 local_position = px4_map_transform_.mapPositionToLocal(map_position);
  double altitude = interpolate(first.position.z, second.position.z, ratio) -
                    px4_map_transform_.map_origin.z;
  // A stretch of the horizon that commands no motion is a command of rest
  // like a hold's: it is sent to the place its run began at (RestAnchor).
  constexpr double kNoMotion{1.0e-3};
  const auto still = [](const msg::MppiHorizonPoint& point) {
    return std::hypot(point.velocity.x, point.velocity.y, point.velocity.z) <
               kNoMotion &&
           std::hypot(point.acceleration.x, point.acceleration.y,
                      point.acceleration.z) < kNoMotion;
  };
  if (still(first) && still(second) &&
      std::hypot(second.position.x - first.position.x,
                 second.position.y - first.position.y,
                 second.position.z - first.position.z) < kNoMotion) {
    const Point3 place =
        restPlace(Point3{local_position.x, local_position.y, altitude});
    local_position = Point2{place.x, place.y};
    altitude = place.z;
  }
  const Point2 map_velocity{interpolate(first.velocity.x, second.velocity.x, ratio),
                            interpolate(first.velocity.y, second.velocity.y, ratio)};
  const Point2 velocity = px4_map_transform_.mapVectorToLocal(map_velocity);
  const double vertical_velocity =
      interpolate(first.velocity.z, second.velocity.z, ratio);
  const Point2 map_acceleration{
      interpolate(first.acceleration.x, second.acceleration.x, ratio),
      interpolate(first.acceleration.y, second.acceleration.y, ratio)};
  const Point2 acceleration = px4_map_transform_.mapVectorToLocal(map_acceleration);
  const double vertical_acceleration =
      interpolate(first.acceleration.z, second.acceleration.z, ratio);
  // No yaw: the gaze law closes the heading each tick, and the autopilot takes
  // the rate planned its yaw rate loop's lag ahead (r781 to r825).
  const ExecutionHorizonBracket rate =
      executionHorizonBracketAt(
          horizon.points.size(), horizon.control_interval_ns,
          executionHorizonTimeAheadNs(elapsed_ns, yaw_rate_lead_ns_))
          .value_or(*bracket);
  const double map_yaw_rate =
      interpolate(horizon.points[rate.lower_index].yaw_rate_radps,
                  horizon.points[rate.upper_index].yaw_rate_radps, rate.ratio());
  led_yaw_rate_setpoints_ +=
      map_yaw_rate != interpolate(first.yaw_rate_radps, second.yaw_rate_radps, ratio)
          ? 1U
          : 0U;
  const double map_yaw_acceleration =
      interpolate(first.yaw_acceleration_radps2, second.yaw_acceleration_radps2, ratio);
  setpoint_pub_->publish(buildMppiPathTrajectorySetpoint(
      nowMicros(), local_position, altitude, velocity, vertical_velocity, acceleration,
      vertical_acceleration, std::numeric_limits<double>::quiet_NaN(),
      px4_map_transform_.mapYawRateToPx4(map_yaw_rate)));
  horizon_flown_ = true;
  publishAppliedControlFeedback(map_acceleration, vertical_acceleration, map_yaw_rate,
                                map_yaw_acceleration, true,
                                msg::MppiControlFeedback::EXECUTION_MODE_PLANNED);
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                       "OFFBOARD_PLANNED_HORIZON_APPLIED producer=%" PRIu64
                       " sequence=%" PRIu64 " %s led_yaw_rate_setpoints=%" PRIu64,
                       horizon_admission_.current_producer_instance_id,
                       horizon_admission_.current_sequence,
                       transportLatencyFields(horizon_delivery_ms_).c_str(),
                       led_yaw_rate_setpoints_);
  return true;
}

void MppiOffboardNode::publishUnavailablePathHoldSetpoint() {
  // An expired stationary hold goes on at its own position. A pin where the
  // estimate stands when the lease lapses moves the hold with every
  // excursion: r244 re-anchored 0.25 m nearer a wall and stayed there.
  const bool expired_stationary_hold =
      horizon_.has_value() && horizon_->stationary_position_hold;
  const Point2 hold_local = expired_stationary_hold
                                ? px4_map_transform_.mapPositionToLocal(
                                      Point2{horizon_->stationary_hold_position.x,
                                             horizon_->stationary_hold_position.y})
                                : Point2{local_x_, local_y_};
  const double hold_altitude_m =
      expired_stationary_hold
          ? horizon_->stationary_hold_position.z - px4_map_transform_.map_origin.z
          : altitude_m_;
  const bool pinned_now = unavailable_path_hold_pin_.acquire(
      Point3{hold_local.x, hold_local.y, hold_altitude_m});
  // The brake runs until the vehicle first rests in this hold; from there the
  // hold is a position, whatever speed the retreat or a gust gives.
  const bool braking = !unavailable_path_hold_pin_.rested() &&
                       currentSpeedMps() > kStationaryExecutionHoldSpeedToleranceMps;
  const Point3 target = unavailable_path_hold_pin_.pin().value_or(
      Point3{hold_local.x, hold_local.y, hold_altitude_m});
  if (pinned_now) {
    const Point2 map_target =
        px4_map_transform_.localPositionToMap(Point2{target.x, target.y});
    RCLCPP_WARN(get_logger(),
                "FINITE_EXECUTION_PATH unavailable=true "
                "authority=local_non_authoritative action=%s speed=%.2f "
                "target=(%.3f,%.3f,%.3f)",
                braking ? "brake_then_position_hold" : "position_hold",
                currentSpeedMps(), map_target.x, map_target.y,
                target.z + px4_map_transform_.map_origin.z);
  }
  const double yaw = px4_map_transform_.mapYawToPx4Heading(heading_rad_);
  const std::uint64_t now_us = nowMicros();
  // While the vehicle still moves, the hold brakes it at the stack's own
  // deceleration instead of leaving the braking to the position loop's
  // response to a zero error.
  if (braking) {
    const Point2 local_velocity =
        px4_map_transform_.mapVectorToLocal(Point2{velocity_x_, velocity_y_});
    setpoint_pub_->publish(buildBrakingHoldTrajectorySetpoint(
        now_us, Point2{target.x, target.y}, target.z, altitude_m_, local_velocity,
        velocity_up_mps_, unavailable_path_braking_acceleration_mps2_,
        unavailable_path_braking_response_s_, yaw));
    return;
  }
  // At rest it is drawn back to where the hold began, no faster than the
  // speed the brake itself treats as near rest (its acceleration over its
  // response time): the brake ended nearer whatever the motion was revoked
  // for than the stack had planned to come.
  unavailable_path_hold_pin_.rest(Point3{local_x_, local_y_, altitude_m_});
  const double elapsed_s = std::min(
      0.1, static_cast<double>(now_us - unavailable_path_hold_retreat_us_) * 1.0e-6);
  unavailable_path_hold_retreat_us_ = now_us;
  const Point3 place = unavailable_path_hold_pin_.retreat(
      unavailable_path_braking_acceleration_mps2_ *
      unavailable_path_braking_response_s_ * elapsed_s);
  setpoint_pub_->publish(
      buildPositionTrajectorySetpoint(now_us, Point2{place.x, place.y}, place.z, yaw));
}

} // namespace drone_city_nav

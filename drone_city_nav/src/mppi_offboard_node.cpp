#include "mppi_offboard_node.hpp"

#include "drone_city_nav/ros_conversions.hpp"

namespace drone_city_nav {

MppiOffboardNode::MppiOffboardNode()
    : Node{"mppi_offboard_node"} {
  constexpr std::uint64_t kOffboardFeedbackProducerDomain{0x4f4646424f415244ULL};
  offboard_producer_instance_id_ =
      createProducerInstanceId(kOffboardFeedbackProducerDomain);
  // Takeoff is a real climb above the spawn point: at rest the EKF never
  // certifies a control-grade heading. A spawn below the envelope's floor
  // climbs to that floor plus the capture tolerance, where routes start.
  // The yaw rate's lead is the airframe's: the lag of its autopilot's yaw
  // rate loop (0.26 s for the x500 as tuned here, r825), fitted per vehicle.
  yaw_rate_lead_ns_ = static_cast<std::int64_t>(
      1.0e9 * std::max(0.0, declare_parameter<double>("yaw_rate_lead_s", 0.26)));
  takeoff_climb_m_ = declare_parameter<double>("takeoff_climb_m", 2.0);
  if (!std::isfinite(takeoff_climb_m_) || takeoff_climb_m_ <= 0.0) {
    throw std::invalid_argument{"takeoff climb must be a positive height"};
  }
  flight_envelope_config_.minimum_target_z_m =
      declare_parameter<double>("minimum_target_z_m", 1.0);
  flight_envelope_config_.maximum_target_z_m =
      declare_parameter<double>("maximum_target_z_m", 32.0);
  takeoff_hover_s_ = declare_parameter<double>("takeoff_hover_s", 1.0);
  // The deceleration the hold brakes with while nothing owns the vehicle's
  // motion: the same horizontal acceleration the navigation stack plans its
  // stopping distances against and PX4 is configured to.
  unavailable_path_braking_acceleration_mps2_ =
      declare_parameter<double>("unavailable_path_braking_acceleration_mps2", 4.0);
  if (!std::isfinite(unavailable_path_braking_acceleration_mps2_) ||
      unavailable_path_braking_acceleration_mps2_ <= 0.0) {
    throw std::invalid_argument{
        "unavailable path braking acceleration must be a positive acceleration"};
  }
  // The time the hold brings a residual velocity to zero over: full braking
  // above response times acceleration, proportional below it, so a vehicle
  // that has all but stopped is settled rather than thrown the other way.
  unavailable_path_braking_response_s_ =
      declare_parameter<double>("unavailable_path_braking_response_s", 0.25);
  if (!std::isfinite(unavailable_path_braking_response_s_) ||
      unavailable_path_braking_response_s_ <= 0.0) {
    throw std::invalid_argument{
        "unavailable path braking response must be a positive time"};
  }
  const double control_lookahead_s =
      declare_parameter<double>("mppi_control_lookahead_s", 0.05);
  const long double control_lookahead_ns =
      static_cast<long double>(control_lookahead_s) * 1'000'000'000.0L;
  if (!std::isfinite(control_lookahead_s) || control_lookahead_s < 0.0 ||
      control_lookahead_ns >
          static_cast<long double>(std::numeric_limits<std::int64_t>::max()) - 0.5L) {
    throw std::invalid_argument{"mppi_control_lookahead_s is invalid"};
  }
  control_lookahead_ns_ =
      static_cast<std::int64_t>(std::floor(control_lookahead_ns + 0.5L));
  destruction_disarm_lifecycle_ = std::make_unique<VehicleDestructionDisarmLifecycle>(
      VehicleDestructionDisarmConfig{.retry_period_s = declare_parameter<double>(
                                         "death_force_disarm_retry_period_s", 0.2)});
  expected_vehicle_role_ = static_cast<std::uint8_t>(declare_parameter<std::int64_t>(
      "vehicle_role", msg::VehicleDestroyed::ROLE_UNSPECIFIED));
  expected_vehicle_id_ = declare_parameter<std::string>("vehicle_id", "");
  mission_epoch_ =
      static_cast<std::uint64_t>(declare_parameter<std::int64_t>("mission_epoch", 0));
  if (expected_vehicle_role_ > msg::VehicleDestroyed::ROLE_CIVILIAN) {
    throw std::invalid_argument{"invalid offboard vehicle role"};
  }
  rviz_drone_follow_tf_enabled_ =
      declare_parameter<bool>("rviz_drone_follow_tf_enabled", true);
  rviz_drone_follow_parent_frame_ =
      declare_parameter<std::string>("rviz_drone_follow_parent_frame", "gazebo_map");
  rviz_drone_follow_frame_ =
      declare_parameter<std::string>("rviz_drone_follow_frame", "drone_follow");
  gazebo_aligned_rviz_axes_swapped_ = declare_parameter<bool>(
      std::string{kGazeboAlignedRvizAxesSwappedParameter}, true);
  px4_map_transform_ = Px4MapFrameTransform{
      .map_origin = Point3{declare_parameter<double>("px4_local_origin_x_m", 54.0),
                           declare_parameter<double>("px4_local_origin_y_m", 54.0),
                           declare_parameter<double>("px4_local_origin_z_m", 0.0)},
      .m00 = declare_parameter<double>("px4_to_map_m00", 1.0),
      .m01 = declare_parameter<double>("px4_to_map_m01", 0.0),
      .m10 = declare_parameter<double>("px4_to_map_m10", 0.0),
      .m11 = declare_parameter<double>("px4_to_map_m11", 1.0),
  };
  if (!insideFlightEnvelope(takeoffAltitudeM(), flight_envelope_config_)) {
    throw std::invalid_argument{"takeoff altitude is outside flight envelope"};
  }
  px4_map_transform_.validate();
  if (rviz_drone_follow_tf_enabled_) {
    rviz_drone_follow_tf_broadcaster_ =
        std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }
  rviz_drone_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      declare_parameter<std::string>("rviz_drone_marker_topic",
                                     "/drone_city_nav/drone_marker"),
      rclcpp::QoS{1}.reliable());
  rviz_drone_marker_id_ = static_cast<std::int32_t>(
      declare_parameter<std::int64_t>("rviz_drone_marker_id", 0));
  rviz_drone_marker_color_r_ =
      declare_parameter<double>("rviz_drone_marker_color_r", 0.15);
  rviz_drone_marker_color_g_ =
      declare_parameter<double>("rviz_drone_marker_color_g", 0.65);
  rviz_drone_marker_color_b_ =
      declare_parameter<double>("rviz_drone_marker_color_b", 1.0);
  navigation_state_pub_ = create_publisher<msg::VehicleNavigationState>(
      declare_parameter<std::string>("vehicle_navigation_state_topic",
                                     "/drone_city_nav/vehicle_state"),
      rclcpp::QoS{10}.best_effort());
  navigation_readiness_pub_ = create_publisher<std_msgs::msg::Bool>(
      declare_parameter<std::string>("navigation_readiness_topic",
                                     "/drone_city_nav/navigation_ready"),
      rclcpp::QoS{1}.reliable().transient_local());
  publishNavigationReadiness(false);
  require_planner_health_ = declare_parameter<bool>("require_planner_health", true);
  // Specification K91: the stack as PX4's own mode, the pilot's to switch on
  // and off. Registered once, before the node spins; a mode PX4 refuses
  // leaves the stack unflyable in it, and says so.
  if (declare_parameter<bool>("px4_external_mode", false)) {
    external_mode_ = std::make_unique<StackExternalMode>(*this);
    if (external_mode_->doRegister()) {
      RCLCPP_INFO(
          get_logger(), "PX4_EXTERNAL_MODE registered=true mode_id=%u name='%s'",
          static_cast<unsigned>(external_mode_->id()), StackExternalMode::kName);
    } else {
      RCLCPP_ERROR(get_logger(), "PX4_EXTERNAL_MODE registered=false name='%s'",
                   StackExternalMode::kName);
      external_mode_.reset();
    }
  }
  planner_health_timeout_s_ =
      declare_parameter<double>("planner_health_timeout_s", 1.0);
  planner_health_sub_ = create_subscription<std_msgs::msg::Bool>(
      declare_parameter<std::string>("planner_health_topic",
                                     "/drone_city_nav/mppi/planner_alive"),
      rclcpp::QoS{1}.reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr health) {
        planner_healthy_ = health->data;
        planner_health_received_at_ = now();
      });
  flight_supervisor_timeout_s_ =
      declare_parameter<double>("flight_supervisor_timeout_s", 1.0);
  flight_supervisor_land_after_s_ =
      declare_parameter<double>("flight_supervisor_land_after_s", 5.0);
  flight_supervisor_sub_ = create_subscription<msg::FlightSupervisorState>(
      declare_parameter<std::string>("flight_supervisor_state_topic",
                                     "/drone_city_nav/flight_supervisor_state"),
      rclcpp::QoS{1}.reliable(),
      [this](const msg::FlightSupervisorState::SharedPtr state) {
        flight_supervisor_state_ = *state;
        flight_supervisor_heard_at_ = now();
      });
  // This node's own heartbeat, for the supervisor (specification K104).
  offboard_health_pub_ = create_publisher<std_msgs::msg::Bool>(
      declare_parameter<std::string>("offboard_health_topic",
                                     "/drone_city_nav/offboard_health"),
      rclcpp::QoS{1}.reliable().transient_local());
  offboard_health_timer_ = create_timer(std::chrono::milliseconds{250}, [this]() {
    std_msgs::msg::Bool heartbeat;
    heartbeat.data = true;
    offboard_health_pub_->publish(heartbeat);
  });
  applied_control_feedback_frame_id_ =
      declare_parameter<std::string>("applied_control_feedback_frame_id", "map");
  applied_control_feedback_pub_ = create_publisher<msg::MppiControlFeedback>(
      declare_parameter<std::string>("applied_control_feedback_topic",
                                     "/drone_city_nav/mppi/applied_control"),
      rclcpp::QoS{10}.reliable());
  endpoint_.target_system =
      static_cast<std::uint8_t>(declare_parameter<int>("target_system", 1));
  endpoint_.target_component =
      static_cast<std::uint8_t>(declare_parameter<int>("target_component", 1));
  endpoint_.source_system =
      static_cast<std::uint8_t>(declare_parameter<int>("source_system", 1));
  endpoint_.source_component =
      static_cast<std::uint16_t>(declare_parameter<int>("source_component", 1));

  const auto px4_qos =
      rclcpp::QoS{rclcpp::KeepLast{10}}.best_effort().durability_volatile();
  horizon_sub_ = create_subscription<msg::MppiTrajectoryHorizon>(
      declare_parameter<std::string>("mppi_execution_horizon_topic",
                                     "/drone_city_nav/mppi/execution_horizon"),
      rclcpp::QoS{2}.reliable(),
      [this](const msg::MppiTrajectoryHorizon::SharedPtr horizon,
             const rclcpp::MessageInfo& info) {
        horizon_delivery_ms_.add(transportDeliveryLatencyMs(info));
        onHorizon(*horizon);
      });
  autopilot_state_source_ = std::make_unique<AutopilotStateSource>(
      *this, px4_map_transform_,
      AutopilotStateTopics{
          .local_state = declare_parameter<std::string>(
              "px4_local_position_topic", "/fmu/out/vehicle_local_position_v1"),
          .attitude = declare_parameter<std::string>("px4_vehicle_attitude_topic",
                                                     "/fmu/out/vehicle_attitude"),
          .status = declare_parameter<std::string>("px4_vehicle_status_topic",
                                                   "/fmu/out/vehicle_status_v1"),
          .links = declare_parameter<std::string>("px4_failsafe_flags_topic",
                                                  "/fmu/out/failsafe_flags"),
      },
      px4_qos,
      AutopilotStateCallbacks{
          .local_state =
              [this](const AutopilotLocalState& state) { onLocalState(state); },
          // The body's tilt from the vertical, for the landing (K105).
          .attitude =
              [this](const AutopilotAttitude& attitude) {
                const auto& q = attitude.quaternion;
                body_tilt_rad_ = std::acos(std::clamp(
                    1.0 - 2.0 * static_cast<double>(q[1] * q[1] + q[2] * q[2]), -1.0,
                    1.0));
              },
          .status =
              [this](const AutopilotStatus& status) { onAutopilotStatus(status); },
          .links = [this](const AutopilotLinks& links) { onAutopilotLinks(links); },
      });
  // Who flies the vehicle, as the evaluation overlay draws it (K26, K29).
  mission_event_pub_ = create_publisher<std_msgs::msg::String>(
      declare_parameter<std::string>("mission_event_topic",
                                     "/drone_city_nav/mission_events"),
      rclcpp::QoS{50}.reliable().transient_local());
  // The operator's commands (specification K31); the node acts on "land".
  operator_command_sub_ = create_subscription<std_msgs::msg::String>(
      declare_parameter<std::string>("operator_command_topic",
                                     "/drone_city_nav/operator_command"),
      rclcpp::QoS{10}.reliable().transient_local(),
      [this](const std_msgs::msg::String::SharedPtr command) {
        onOperatorCommand(command->data);
      });
  vehicle_destroyed_sub_ = create_subscription<msg::VehicleDestroyed>(
      declare_parameter<std::string>("vehicle_destroyed_topic",
                                     "/drone_city_nav/vehicle_destroyed"),
      rclcpp::QoS{rclcpp::KeepLast{1}}.reliable().transient_local(),
      [this](const msg::VehicleDestroyed::SharedPtr destroyed) {
        const bool expected_role =
            expected_vehicle_role_ == msg::VehicleDestroyed::ROLE_UNSPECIFIED ||
            destroyed->vehicle_role == expected_vehicle_role_;
        const bool expected_epoch =
            mission_epoch_ == 0U || destroyed->mission_epoch == mission_epoch_;
        const bool expected_id = expected_vehicle_id_.empty() ||
                                 destroyed->vehicle_id == expected_vehicle_id_;
        if (!validVehicleDeathCause(destroyed->death_cause) || !expected_role ||
            !expected_epoch || !expected_id) {
          RCLCPP_ERROR(get_logger(),
                       "VEHICLE_DESTROYED rejected=true reason=invalid_contract "
                       "cause=%u role=%u vehicle_id='%s' mission_epoch=%" PRIu64
                       " expected_role=%u expected_vehicle_id='%s' "
                       "expected_epoch=%" PRIu64,
                       static_cast<unsigned>(destroyed->death_cause),
                       static_cast<unsigned>(destroyed->vehicle_role),
                       destroyed->vehicle_id.c_str(), destroyed->mission_epoch,
                       static_cast<unsigned>(expected_vehicle_role_),
                       expected_vehicle_id_.c_str(), mission_epoch_);
          return;
        }
        if (destruction_disarm_lifecycle_->latched()) {
          return;
        }
        destroyed_role_ = destroyed->vehicle_role;
        destroyed_cause_ = destroyed->death_cause;
        destruction_detail_ = destroyed->detail;
        destruction_mission_epoch_ = destroyed->mission_epoch;
        destruction_disarm_lifecycle_->latch(now().nanoseconds());
        horizon_.reset();
        RCLCPP_ERROR(get_logger(),
                     "VEHICLE_DESTROYED latched=true role=%s vehicle_id='%s' cause=%s "
                     "mission_epoch=%" PRIu64 " detail='%s' "
                     "drone_collision='%s' obstacle_collision='%s'",
                     vehicleRoleName(destroyed_role_), destroyed->vehicle_id.c_str(),
                     vehicleDeathCauseName(destroyed_cause_),
                     destruction_mission_epoch_, destruction_detail_.c_str(),
                     destroyed->drone_collision.c_str(),
                     destroyed->obstacle_collision.c_str());
      });
  require_mission_start_signal_ =
      declare_parameter<bool>("require_mission_start_signal", false);
  mission_start_sub_ = create_subscription<std_msgs::msg::Bool>(
      declare_parameter<std::string>("mission_start_topic",
                                     "/drone_city_nav/mission_start"),
      rclcpp::QoS{1}.reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr start) {
        mission_started_ = start->data;
      });
  // The position source's poses to the autopilot: quality 0 is dead reckoning.
  visual_odometry_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
      declare_parameter<std::string>("px4_visual_odometry_topic",
                                     "/fmu/in/vehicle_visual_odometry"),
      px4_qos, [this](const px4_msgs::msg::VehicleOdometry::SharedPtr odometry) {
        dead_reckoning_landing_.observe(now().nanoseconds(), odometry->quality == 0);
      });
  // The braking contract's share of its range, the measure the mission
  // monitor judges the light by (K12): in the dark no plan is flown on dead
  // reckoning (K19).
  navigation_progress_sub_ = create_subscription<msg::NavigationProgress>(
      declare_parameter<std::string>("navigation_progress_topic",
                                     "/drone_city_nav/mppi/navigation_progress"),
      rclcpp::QoS{1}.reliable(),
      [this](const msg::NavigationProgress::SharedPtr progress) {
        // The frame's share of its configured range (K12), as the mission
        // monitor judges the light: the measured range's floor at the margin
        // is over the blind line since K7's 5.2 m (r1536: no hold in smoke).
        if (progress->sensor_guaranteed_range_m > 0.0) {
          dead_reckoning_landing_.observeSensorShare(now().nanoseconds(),
                                                     progress->sensor_frame_share);
        }
      });
  // The ring's lateral units, as the stereo node reads them (the same
  // topics), and the down unit; the nearest return of each is the reflex of
  // the blind descent. A lateral unit counts its near-horizontal rows only
  // (the four middle ones of eight, within 9 degrees): its lower rows meet
  // the floor below, not a wall beside the body (r1267, r1268).
  constexpr std::array<const char*, kTofRingUnits> kTofRingSides{
      "front", "back", "left", "right", "down"};
  constexpr std::size_t kTofDownUnit{4U};
  constexpr double kRingElevationRad{0.16};
  for (std::size_t unit = 0U; unit < kTofRingUnits; ++unit) {
    const std::string side{kTofRingSides.at(unit)};
    tof_ring_subs_.at(unit) = create_subscription<sensor_msgs::msg::PointCloud2>(
        declare_parameter<std::string>("tof_" + side + "_topic",
                                       "/tof/" + side + "/points"),
        rclcpp::SensorDataQoS{}.keep_last(1),
        [this, unit](const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
          const std::optional<std::vector<Point3>> points =
              decodePointCloudReturns(*cloud);
          if (!points.has_value()) {
            return;
          }
          double nearest_m = std::numeric_limits<double>::infinity();
          for (const Point3& point : *points) {
            const double range_m = std::hypot(point.x, point.y, point.z);
            const bool level =
                unit == kTofDownUnit ||
                std::abs(std::atan2(point.z, std::hypot(point.x, point.y))) <=
                    kRingElevationRad;
            if (level && std::isfinite(range_m) && range_m > 0.0) {
              nearest_m = std::min(nearest_m, range_m);
            }
          }
          tof_ring_nearest_m_.at(unit) = std::make_pair(now(), nearest_m);
        });
  }
  offboard_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      declare_parameter<std::string>("offboard_control_mode_topic",
                                     "/fmu/in/offboard_control_mode"),
      px4_qos);
  setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      declare_parameter<std::string>("trajectory_setpoint_topic",
                                     "/fmu/in/trajectory_setpoint"),
      px4_qos);
  command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      declare_parameter<std::string>("vehicle_command_topic",
                                     "/fmu/in/vehicle_command"),
      px4_qos);
  timer_ = create_timer(std::chrono::milliseconds{20}, [this]() { controlTick(); });
  // Roadmap item 36: the step acknowledgement follows the tick and the inputs (one
  // executor).
  step_acknowledger_ = std::make_unique<StepAcknowledger>(*this, "offboard", nullptr,
                                                          [] { return true; });
  RCLCPP_INFO(get_logger(),
              "Production MPPI offboard ready: takeoff_climb_m=%.1f "
              "takeoff_altitude_m=%.1f",
              takeoff_climb_m_, takeoffAltitudeM());
}

TofRingRanges MppiOffboardNode::freshTofRingRanges() const {
  constexpr double kFreshS{0.5};
  const rclcpp::Time current = now();
  const auto fresh = [&](const std::size_t unit) -> std::optional<double> {
    const std::optional<std::pair<rclcpp::Time, double>>& reading =
        tof_ring_nearest_m_.at(unit);
    if (!reading.has_value() || (current - reading->first).seconds() > kFreshS) {
      return std::nullopt;
    }
    return reading->second;
  };
  return TofRingRanges{.front_m = fresh(0U),
                       .back_m = fresh(1U),
                       .left_m = fresh(2U),
                       .right_m = fresh(3U),
                       .down_m = fresh(4U)};
}

void MppiOffboardNode::controlTick() {
  const bool armed = vehicle_status_.armed;
  const VehicleDestructionDisarmUpdate destruction_disarm =
      destruction_disarm_lifecycle_->update(now().nanoseconds(), vehicle_status_seen_,
                                            armed);
  if (destruction_disarm.latched) {
    if (destruction_disarm.force_disarm_requested) {
      publishCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
                     0.0F, kPx4ForceDisarmMagicParam2);
      RCLCPP_INFO(get_logger(),
                  "VEHICLE_DESTROYED force_disarm_sent=true role=%s cause=%s "
                  "armed=%s mission_epoch=%" PRIu64 " detail='%s'",
                  vehicleRoleName(destroyed_role_),
                  vehicleDeathCauseName(destroyed_cause_),
                  armed ? "true" : "unknown_or_false", destruction_mission_epoch_,
                  destruction_detail_.c_str());
    }
    if (destruction_disarm.confirmed && !destruction_disarm_confirmed_logged_) {
      destruction_disarm_confirmed_logged_ = true;
      RCLCPP_INFO(get_logger(),
                  "VEHICLE_DESTROYED disarm_confirmed=true role=%s cause=%s "
                  "mission_epoch=%" PRIu64 " detail='%s'",
                  vehicleRoleName(destroyed_role_),
                  vehicleDeathCauseName(destroyed_cause_), destruction_mission_epoch_,
                  destruction_detail_.c_str());
    }
    publishUnavailableControlFeedback();
    return;
  }
  // Specification K29: after the flight, nothing; while the pilot or the
  // autopilot's failsafe flies the vehicle, a hold the pilot may hand the
  // vehicle back to; the mission's landing (K30) before anything else.
  if (flight_over_) {
    publishUnavailableControlFeedback();
    return;
  }
  if (released_) {
    publishControlMode(OffboardSetpointMode::kPositionHold);
    publishUnavailablePathHoldSetpoint();
    publishUnavailableControlFeedback();
    return;
  }
  if (mission_landing_) {
    publishControlMode(OffboardSetpointMode::kPositionHold);
    publishMissionLandingSetpoint();
    publishUnavailableControlFeedback();
    return;
  }
  // Specification K136: no stream before a flight while the estimate moves
  // under a vehicle that stands. The autopilot takes offboard only with the
  // stream, so the pilot cannot start the flight until the estimate stands
  // (K29: the stack arms nothing and refuses nothing itself).
  if (!armed && !in_control_seen_ && position_valid_ &&
      resting_estimate_.moving(now().nanoseconds(), currentSpeedMps())) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "PRE_ARM_HOLD estimate_moving=true speed_mps=%.2f",
                         currentSpeedMps());
    publishUnavailableControlFeedback();
    return;
  }
  const bool takeoff_hovered =
      takeoff_complete_stamp_.has_value() &&
      (now() - *takeoff_complete_stamp_).seconds() >= takeoff_hover_s_;
  const bool takeoff_ready = position_valid_ && takeoff_hovered;
  const bool planner_heartbeat_fresh =
      planner_health_received_at_.has_value() &&
      (now() - *planner_health_received_at_).seconds() <= planner_health_timeout_s_;
  const bool planner_authorized =
      !require_planner_health_ || (planner_healthy_ && planner_heartbeat_fresh);
  // The rung the flight supervisor asks for, by its declaration or by its own
  // silence (specification K104).
  const double supervisor_silence_s = (now() - flight_supervisor_heard_at_).seconds();
  const std::uint8_t supervised_rung =
      supervisedRung(supervisor_silence_s, flight_supervisor_state_,
                     flight_supervisor_timeout_s_, flight_supervisor_land_after_s_);
  if (takeoff_ready && (!planner_authorized || supervised_rung > 0U)) {
    const char* const reason =
        supervised_rung > 0U
            ? supervisedRungReason(supervisor_silence_s, flight_supervisor_state_,
                                   flight_supervisor_timeout_s_)
            : "planner_lost";
    if (!ladder_hold_) {
      ladder_hold_ = true;
      RCLCPP_ERROR(get_logger(), "FAILSAFE_LADDER rung=1 reason=%s", reason);
    }
    // The offboard stream goes on through the hold: without its mode the
    // autopilot leaves offboard within its own loss timeout and acts before
    // the landing below (roadmap item 27, block 1).
    publishControlMode(OffboardSetpointMode::kPositionHold);
    if (!emergency_landing_ && supervised_rung >= 2U) {
      // The ladder's second rung (specification K90): the landing where the
      // vehicle stands, the mission's own (K30), not the autopilot's mode:
      // the stack commands no mode (K29), the autopilot's landing left the
      // vehicle on the ground armed (r4194), and this one is given up if the
      // rung is left before the ground.
      emergency_landing_ = true;
      mission_landing_local_ = Point2{local_x_, local_y_};
      mission_landing_yaw_rad_ = px4_map_transform_.mapYawToPx4Heading(heading_rad_);
      RCLCPP_ERROR(get_logger(), "FAILSAFE_LADDER rung=2 reason=%s", reason);
      publishMissionEvent(std::string{"EMERGENCY_LANDING started=true reason="} +
                          reason);
    } else if (emergency_landing_ && supervised_rung < 2U &&
               !mission_landing_standing_.standing()) {
      emergency_landing_ = false;
      mission_landing_standing_ = LandingStanding{};
      RCLCPP_WARN(get_logger(), "FAILSAFE_LADDER rung=1 reason=%s", reason);
      publishMissionEvent("EMERGENCY_LANDING started=false reason=rung_left");
    }
    if (emergency_landing_) {
      publishMissionLandingSetpoint();
    } else {
      publishUnavailablePathHoldSetpoint();
    }
    publishUnavailableControlFeedback();
    return;
  }
  if (ladder_hold_) {
    ladder_hold_ = false;
    RCLCPP_WARN(get_logger(), "FAILSAFE_LADDER rung=0");
  }
  if (emergency_landing_) {
    if (mission_landing_standing_.standing()) {
      // On the ground the landing is finished to the autopilot's disarm.
      publishControlMode(OffboardSetpointMode::kPositionHold);
      publishMissionLandingSetpoint();
      publishUnavailableControlFeedback();
      return;
    }
    emergency_landing_ = false;
    mission_landing_standing_ = LandingStanding{};
    publishMissionEvent("EMERGENCY_LANDING started=false reason=heard_again");
  }
  const bool navigating =
      takeoff_ready && (!require_mission_start_signal_ || mission_started_);
  const bool stationary_position_hold = navigating && stationaryPositionHoldActive();
  const bool planned_path_fresh = navigating && plannedFinitePathFresh();
  const bool planned_path_completed = navigating && plannedFinitePathCompleted();
  const bool planned_path_overdue = planned_path_fresh && plannedFinitePathOverdue();
  dead_reckoning_landing_.observeSilence(now().nanoseconds());
  blind_landing_ = takeoff_hovered &&
                   (!require_mission_start_signal_ || mission_started_) &&
                   dead_reckoning_landing_.due(now().nanoseconds());
  // The autopilot's position lost in flight (its accuracy past its limit):
  // the takeoff setpoint, a position, went out in its place, at a stale
  // position, and the autopilot judged it invalid and landed blind at 2 m/s
  // (r1296). The vehicle holds still in the velocity mode instead.
  const bool position_lost_in_flight =
      !blind_landing_ && !position_valid_ && takeoff_complete_stamp_.has_value();
  // Specification K19: the ring's reflex holds from the first moment of dead
  // reckoning, not from the descent. A stationary hold kept on the
  // dead-reckoned estimate drifted 0.5 m into a wall in the three seconds
  // before the descent, and the reflex that began with it came 0.4 s before
  // the rotor met the wall (r1367). The hold is the descent's, level, and in
  // the dark it replaces a plan in flight too (DeadReckoningLanding).
  const bool dead_reckoning_hold =
      !blind_landing_ && !position_lost_in_flight && dead_reckoning_landing_.active() &&
      (stationary_position_hold ||
       (navigating && (dead_reckoning_landing_.blind(now().nanoseconds()) ||
                       dead_reckoning_landing_.silent())));
  OffboardSetpointMode mode{OffboardSetpointMode::kPositionHold};
  if (blind_landing_ || position_lost_in_flight || dead_reckoning_hold) {
    mode = OffboardSetpointMode::kVelocityCruise;
  }
  if (!blind_landing_ && !dead_reckoning_hold) {
    blind_descent_reflex_.reset();
  }
  if (!blind_landing_ && !dead_reckoning_hold && planned_path_fresh &&
      !planned_path_overdue) {
    mode = OffboardSetpointMode::kTrajectoryPositionTracking;
  }
  publishControlMode(mode);
  rest_commanded_ = false;
  bool exact_horizon_feedback_published{false};
  if (blind_landing_ || dead_reckoning_hold) {
    publishDeadReckoningLandingSetpoint(blind_landing_);
  } else if (position_lost_in_flight) {
    constexpr double nan{std::numeric_limits<double>::quiet_NaN()};
    setpoint_pub_->publish(buildMppiTrajectorySetpoint(
        nowMicros(), Point2{0.0, 0.0}, 0.0, Point2{0.0, 0.0}, nan, nan, 0.0));
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "POSITION_LOST in_flight=true action=velocity_hold");
  } else if (!navigating) {
    publishTakeoffSetpoint();
    if (takeoff_ready && require_mission_start_signal_ && !mission_started_) {
      exact_horizon_feedback_published = publishPrestartPlannedHorizonReceipt();
    }
    if (position_valid_ &&
        mapAltitudeM() >= takeoffAltitudeM() - kTakeoffCaptureToleranceM &&
        !takeoff_complete_stamp_.has_value()) {
      takeoff_complete_stamp_ = now();
    }
  } else if (stationary_position_hold) {
    exact_horizon_feedback_published = publishStationaryPositionHoldSetpoint();
  } else if (planned_path_completed && horizon_flown_) {
    publishCompletedFinitePathHoldSetpoint();
  } else if (planned_path_completed) {
    // A horizon that lapsed unflown ends where the vehicle never went: one
    // received on the pad and outlived by the takeoff ended a metre under the
    // vehicle and beside it, and the hold at its end was a step of position
    // and of heading that the autopilot flew down onto the pad (r4181).
    publishUnavailablePathHoldSetpoint();
  } else if (planned_path_overdue) {
    // The horizon was not renewed within its promise (specification K89): a
    // planner that refused its candidate, or took half a second over a tick,
    // left the resident horizon flying on into what was seen after it
    // (r4150, r4176, r4182). The vehicle brakes and holds where it stops
    // until the next horizon takes it over.
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 200,
        "HORIZON_RENEWAL overdue=true sequence=%" PRIu64 " age_ms=%.0f speed=%.2f",
        horizon_admission_.current_sequence,
        static_cast<double>(now().nanoseconds() - horizon_received_ns_) * 1.0e-6,
        currentSpeedMps());
    publishUnavailablePathHoldSetpoint();
  } else {
    exact_horizon_feedback_published = publishHorizonSetpoint();
    if (!exact_horizon_feedback_published) {
      publishUnavailablePathHoldSetpoint();
    }
  }
  if (!exact_horizon_feedback_published) {
    publishUnavailableControlFeedback();
  }
  // Anything but a command of rest ends the run the anchor was kept for.
  if (!rest_commanded_) {
    rest_anchor_.release();
  }
}

} // namespace drone_city_nav

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<drone_city_nav::MppiOffboardNode>());
  rclcpp::shutdown();
  return 0;
}

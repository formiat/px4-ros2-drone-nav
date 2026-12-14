#include "drone_city_nav/px4_autopilot_adapter.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

namespace drone_city_nav {
namespace {

// A map whose x axis is PX4's east (y) and whose y axis is PX4's north (x):
// the ENU reading of a NED estimate, with the origin shifted.
[[nodiscard]] Px4MapFrameTransform enuTransform() {
  return Px4MapFrameTransform{.map_origin = Point3{10.0, 20.0, 5.0},
                              .m00 = 0.0,
                              .m01 = 1.0,
                              .m10 = 1.0,
                              .m11 = 0.0};
}

[[nodiscard]] px4_msgs::msg::VehicleLocalPosition validLocalPosition() {
  px4_msgs::msg::VehicleLocalPosition message;
  message.timestamp = 1'000U;
  message.timestamp_sample = 990U;
  message.x = 3.0F;  // north
  message.y = 4.0F;  // east
  message.z = -7.0F; // down: 7 m above the origin
  message.vx = 1.0F;
  message.vy = 2.0F;
  message.vz = -0.5F;
  message.ax = 0.25F;
  message.ay = 0.5F;
  message.az = -1.0F;
  message.heading = 0.0F; // north
  message.heading_var = 0.01F;
  message.xy_valid = true;
  message.z_valid = true;
  message.v_xy_valid = true;
  message.v_z_valid = true;
  message.heading_good_for_control = true;
  message.xy_reset_counter = 3U;
  message.heading_reset_counter = 2U;
  return message;
}

} // namespace

TEST(Px4AutopilotAdapter, ReadsTheNedEstimateInTheMapFrame) {
  const AutopilotLocalState state =
      px4LocalPositionToAutopilotState(validLocalPosition(), enuTransform());

  EXPECT_EQ(state.timestamp_us, 1'000U);
  EXPECT_EQ(state.timestamp_sample_us, 990U);
  // East becomes map x, north becomes map y, the origin is added, down flips.
  EXPECT_DOUBLE_EQ(state.position.x, 14.0);
  EXPECT_DOUBLE_EQ(state.position.y, 23.0);
  EXPECT_DOUBLE_EQ(state.position.z, 12.0);
  EXPECT_DOUBLE_EQ(state.velocity.x, 2.0);
  EXPECT_DOUBLE_EQ(state.velocity.y, 1.0);
  EXPECT_DOUBLE_EQ(state.velocity.z, 0.5);
  EXPECT_DOUBLE_EQ(state.acceleration.x, 0.5);
  EXPECT_DOUBLE_EQ(state.acceleration.y, 0.25);
  EXPECT_DOUBLE_EQ(state.acceleration.z, 1.0);
  // A heading of north is a map yaw of +90 degrees.
  EXPECT_NEAR(state.yaw_rad, std::numbers::pi / 2.0, 1.0e-9);
  EXPECT_TRUE(state.heading_valid);
  EXPECT_TRUE(state.position_valid && state.altitude_valid && state.velocity_valid &&
              state.vertical_velocity_valid);
  EXPECT_EQ(state.xy_reset_counter, 3U);
  EXPECT_EQ(state.heading_reset_counter, 2U);
  EXPECT_NE(state.payload_fingerprint, 0U);
}

// Specification K77: a reset that moves the estimate beyond the tolerance, or
// that cannot be carried over its interval, is a new frame; within it, or
// without a reset, the same frame.
TEST(Px4AutopilotAdapter, AResetBeyondTheToleranceIsANewFrame) {
  AutopilotLocalState previous;
  previous.position = Point3{10.0, 20.0, 30.0};
  previous.velocity = Vec3{13.0, 0.0, 0.0};
  AutopilotLocalState current = previous;
  current.position = Point3{11.3 + 3.5, 20.0, 30.0};
  EXPECT_FALSE(autopilotFrameReset(previous, current, 0.1));
  current.xy_reset_counter = 1U;
  EXPECT_TRUE(autopilotFrameReset(previous, current, 0.1));
  current.position = Point3{11.3 + 0.5, 20.0, 30.0};
  EXPECT_FALSE(autopilotFrameReset(previous, current, 0.1));
  // The jump itself: half a metre along x past the 1.3 m flown in the interval.
  EXPECT_NEAR(autopilotResetJump(previous, current, 0.1).x, 0.5, 1.0e-9);
  EXPECT_NEAR(autopilotResetJump(previous, current, 0.1).z, 0.0, 1.0e-9);
  EXPECT_TRUE(autopilotFrameReset(previous, current, 0.5));
  current.xy_reset_counter = 0U;
  current.z_reset_counter = 1U;
  current.position = Point3{11.3, 20.0, 34.0};
  EXPECT_TRUE(autopilotFrameReset(previous, current, 0.1));
}

// r5250: the planner read the autopilot's alignment as a new frame over a late
// callback and the memory did not; the memory's status settles it.
TEST(Px4AutopilotAdapter, TheMemoryKeepsAFrameOnlyInTheLineageHeldAtTheReset) {
  constexpr std::uint64_t kLineage{17U};
  // A scan posed after the memory saw the reset, in the same lineage.
  EXPECT_TRUE(autopilotFrameKeptByMemory(kLineage, kLineage, 4U, 2U, 4U, 2U));
  // A scan posed before the memory saw the reset says nothing yet.
  EXPECT_FALSE(autopilotFrameKeptByMemory(kLineage, kLineage, 4U, 2U, 3U, 2U));
  EXPECT_FALSE(autopilotFrameKeptByMemory(kLineage, kLineage, 4U, 2U, 4U, 1U));
  // The memory cleared into a new lineage: the world's commit takes it over.
  EXPECT_FALSE(autopilotFrameKeptByMemory(kLineage, 18U, 4U, 2U, 4U, 2U));
  // No world was held at the reset.
  EXPECT_FALSE(autopilotFrameKeptByMemory(0U, 0U, 4U, 2U, 4U, 2U));
}

TEST(Px4AutopilotAdapter, AnUnusableHeadingOrAccelerationIsReportedAsSuch) {
  px4_msgs::msg::VehicleLocalPosition message = validLocalPosition();
  message.heading_good_for_control = false;
  message.ax = std::numeric_limits<float>::quiet_NaN();
  const AutopilotLocalState state =
      px4LocalPositionToAutopilotState(message, enuTransform());

  EXPECT_FALSE(state.heading_valid);
  EXPECT_TRUE(std::isnan(state.acceleration.x));
  EXPECT_TRUE(std::isnan(state.acceleration.y));
  EXPECT_TRUE(std::isnan(state.acceleration.z));
}

// Without an aiding source the autopilot dead-reckons for EKF2_NOAID_TOUT
// and then withdraws its horizontal estimate. On the lidar-inertial profile
// that source is the estimator's odometry, published only while a scan
// registers; the withdrawn estimate reaches the stack as an invalid state,
// which the controller revokes execution on and the offboard holds for.
TEST(Px4AutopilotAdapter, AnEstimateTheAutopilotWithdrewIsNotAPosition) {
  px4_msgs::msg::VehicleLocalPosition message = validLocalPosition();
  message.xy_valid = false;
  message.v_xy_valid = false;
  const AutopilotLocalState state =
      px4LocalPositionToAutopilotState(message, enuTransform());

  EXPECT_FALSE(state.position_valid);
  EXPECT_FALSE(state.velocity_valid);
  EXPECT_TRUE(state.altitude_valid);
}

TEST(Px4AutopilotAdapter, TheFingerprintTellsSamplesApartByContentNotStamps) {
  const px4_msgs::msg::VehicleLocalPosition first = validLocalPosition();
  px4_msgs::msg::VehicleLocalPosition restamped = first;
  restamped.timestamp += 100U;
  px4_msgs::msg::VehicleLocalPosition moved = first;
  moved.x += 0.01F;

  const Px4MapFrameTransform transform = enuTransform();
  EXPECT_EQ(px4LocalPositionToAutopilotState(first, transform).payload_fingerprint,
            px4LocalPositionToAutopilotState(restamped, transform).payload_fingerprint);
  EXPECT_NE(px4LocalPositionToAutopilotState(first, transform).payload_fingerprint,
            px4LocalPositionToAutopilotState(moved, transform).payload_fingerprint);
}

// Specification K29: the pilot's mode, the autopilot's own landing and
// failsafe, a kill (termination, kill switch, forced disarm) and the links.
TEST(Px4AutopilotAdapter, TheStatusTellsWhoFliesAndTheLinksAndBatteryCarryOver) {
  using Status = px4_msgs::msg::VehicleStatus;
  Status status;
  status.arming_state = Status::ARMING_STATE_ARMED;
  status.nav_state = Status::NAVIGATION_STATE_AUTO_LOITER;
  status.failsafe = false;
  AutopilotStatus converted = px4VehicleStatusToAutopilotStatus(status);
  EXPECT_FALSE(converted.external_control);
  EXPECT_FALSE(converted.autopilot_landing);
  EXPECT_FALSE(converted.terminated);
  status.nav_state = Status::NAVIGATION_STATE_DESCEND;
  status.failsafe = true;
  converted = px4VehicleStatusToAutopilotStatus(status);
  EXPECT_TRUE(converted.autopilot_landing);
  EXPECT_TRUE(converted.failsafe);
  status.arming_state = Status::ARMING_STATE_DISARMED;
  status.latest_disarming_reason = Status::ARM_DISARM_REASON_AUTO_DISARM_LAND;
  EXPECT_FALSE(px4VehicleStatusToAutopilotStatus(status).terminated);
  status.latest_disarming_reason = Status::ARM_DISARM_REASON_KILL_SWITCH;
  EXPECT_TRUE(px4VehicleStatusToAutopilotStatus(status).terminated);
  status.arming_state = Status::ARMING_STATE_ARMED;
  status.nav_state = Status::NAVIGATION_STATE_TERMINATION;
  EXPECT_TRUE(px4VehicleStatusToAutopilotStatus(status).terminated);

  px4_msgs::msg::FailsafeFlags flags;
  flags.manual_control_signal_lost = true;
  flags.gcs_connection_lost = false;
  const AutopilotLinks links = px4FailsafeFlagsToAutopilotLinks(flags);
  EXPECT_TRUE(links.manual_control_lost);
  EXPECT_FALSE(links.ground_station_lost);
}

TEST(Px4AutopilotAdapter, StatusClockAndGroundContactCarryOver) {
  px4_msgs::msg::VehicleStatus status;
  status.timestamp = 5U;
  status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
  status.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  const AutopilotStatus converted = px4VehicleStatusToAutopilotStatus(status);
  EXPECT_EQ(converted.timestamp_us, 5U);
  EXPECT_TRUE(converted.armed);
  EXPECT_TRUE(converted.external_control);

  px4_msgs::msg::TimesyncStatus timesync;
  timesync.timestamp = 7U;
  timesync.estimated_offset = -12;
  timesync.round_trip_time = 300U;
  const AutopilotClockSync clock = px4TimesyncToAutopilotClockSync(timesync);
  EXPECT_EQ(clock.timestamp_us, 7U);
  EXPECT_EQ(clock.estimated_offset_us, -12);
  EXPECT_EQ(clock.round_trip_time_us, 300U);

  px4_msgs::msg::VehicleAttitude attitude;
  attitude.timestamp_sample = 9U;
  attitude.q = {0.0F, 1.0F, 0.0F, 0.0F};
  const AutopilotAttitude converted_attitude = px4AttitudeToAutopilotAttitude(attitude);
  EXPECT_EQ(converted_attitude.timestamp_sample_us, 9U);
  EXPECT_FLOAT_EQ(converted_attitude.quaternion[1], 1.0F);

  px4_msgs::msg::VehicleLandDetected land;
  land.maybe_landed = true;
  EXPECT_TRUE(px4LandDetectedToAutopilotGroundContact(land).detected);
  land.maybe_landed = false;
  EXPECT_FALSE(px4LandDetectedToAutopilotGroundContact(land).detected);
}

} // namespace drone_city_nav

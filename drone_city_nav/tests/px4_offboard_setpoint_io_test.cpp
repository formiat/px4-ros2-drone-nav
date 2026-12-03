#include "drone_city_nav/px4_offboard_setpoint_io.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

namespace drone_city_nav {

TEST(Px4OffboardSetpointIo, BuildsPositionAndVelocityControlModes) {
  const auto position =
      buildOffboardControlMode(11U, OffboardSetpointMode::kPositionHold);
  EXPECT_EQ(position.timestamp, 11U);
  EXPECT_TRUE(position.position);
  EXPECT_FALSE(position.velocity);
  EXPECT_FALSE(position.acceleration);

  const auto trajectory =
      buildOffboardControlMode(13U, OffboardSetpointMode::kTrajectoryPositionTracking);
  EXPECT_EQ(trajectory.timestamp, 13U);
  EXPECT_TRUE(trajectory.position);
  EXPECT_FALSE(trajectory.velocity);
  EXPECT_FALSE(trajectory.acceleration);

  const auto velocity =
      buildOffboardControlMode(12U, OffboardSetpointMode::kVelocityCruise);
  EXPECT_EQ(velocity.timestamp, 12U);
  EXPECT_FALSE(velocity.position);
  EXPECT_TRUE(velocity.velocity);
  EXPECT_FALSE(velocity.acceleration);
}

TEST(Px4OffboardSetpointIo, BrakingHoldOpposesTheVelocityAtTheBrakingAcceleration) {
  // Moving at 3-4-0 m/s (speed 5), the hold brakes along the velocity at the
  // given magnitude, 4 m/s^2 split as -2.4, -3.2 horizontally and nothing
  // vertically, and asks for the velocity that leaves a quarter of a second
  // on: 4 m/s, split as 2.4, 3.2. It names no horizontal position: a pin
  // behind the vehicle and a zero velocity made the autopilot ask more than
  // the airframe gives, and its integrator kept the difference (K98). The
  // height it carries is the vehicle's own, 12 m, not the 10 m the hold began
  // at: with a vertical velocity asked and no height the autopilot reads that
  // velocity against the derivative of its altitude (r4689).
  const auto braking = buildBrakingHoldTrajectorySetpoint(
      7U, Point2{1.0, 2.0}, 10.0, 12.0, Point2{3.0, 4.0}, 0.0, 4.0, 0.25, 0.5);
  EXPECT_TRUE(std::isnan(braking.position[0]));
  EXPECT_TRUE(std::isnan(braking.position[1]));
  EXPECT_FLOAT_EQ(braking.position[2], -12.0F);
  EXPECT_FLOAT_EQ(braking.velocity[0], 2.4F);
  EXPECT_FLOAT_EQ(braking.velocity[1], 3.2F);
  EXPECT_FLOAT_EQ(braking.velocity[2], 0.0F);
  EXPECT_FLOAT_EQ(braking.acceleration[0], -2.4F);
  EXPECT_FLOAT_EQ(braking.acceleration[1], -3.2F);
  EXPECT_FLOAT_EQ(braking.acceleration[2], 0.0F);
  EXPECT_FLOAT_EQ(braking.yaw, 0.5F);

  // A climb is braked by the same acceleration, and upward motion reads as a
  // downward (NED positive) acceleration. The vertical velocity asked for is
  // the vehicle's own, 2 m/s up (NED negative), and so is the height: held
  // where the hold began, a descent had the autopilot spend its thrust on the
  // height it was leaving (r4498).
  const auto climbing = buildBrakingHoldTrajectorySetpoint(
      7U, Point2{0.0, 0.0}, 10.0, 12.0, Point2{0.0, 0.0}, 2.0, 4.0, 0.25, 0.0);
  EXPECT_FLOAT_EQ(climbing.acceleration[0], 0.0F);
  EXPECT_FLOAT_EQ(climbing.acceleration[2], 4.0F);
  EXPECT_FLOAT_EQ(climbing.velocity[2], -2.0F);
  EXPECT_FLOAT_EQ(climbing.position[2], -12.0F);

  // A descent while flying on: 3-0-(-4) m/s, 4 m/s^2 along it.
  const auto descending = buildBrakingHoldTrajectorySetpoint(
      7U, Point2{0.0, 0.0}, 10.0, 12.0, Point2{3.0, 0.0}, -4.0, 4.0, 0.25, 0.0);
  EXPECT_FLOAT_EQ(descending.velocity[0], 2.4F);
  EXPECT_FLOAT_EQ(descending.velocity[2], 4.0F);
  EXPECT_FLOAT_EQ(descending.acceleration[0], -2.4F);
  EXPECT_FLOAT_EQ(descending.acceleration[2], -3.2F);

  // Near rest the braking is proportional: a residual of 0.4 m/s over a
  // quarter of a second is 1.6 m/s^2, not the full four.
  const auto settling = buildBrakingHoldTrajectorySetpoint(
      7U, Point2{0.0, 0.0}, 10.0, 12.0, Point2{0.4, 0.0}, 0.0, 4.0, 0.25, 0.0);
  EXPECT_FLOAT_EQ(settling.acceleration[0], -1.6F);
  EXPECT_FLOAT_EQ(settling.acceleration[1], 0.0F);
  // The velocity asked for is nought there, as it was at every speed before.
  EXPECT_FLOAT_EQ(settling.velocity[0], 0.0F);
  EXPECT_FLOAT_EQ(settling.velocity[1], 0.0F);

  // At rest the hold is the plain position hold, with no motion feedforward.
  const auto resting = buildBrakingHoldTrajectorySetpoint(
      7U, Point2{1.0, 2.0}, 10.0, 12.0, Point2{0.0, 0.0}, 0.0, 4.0, 0.25, 0.0);
  EXPECT_FLOAT_EQ(resting.position[0], 1.0F);
  EXPECT_FLOAT_EQ(resting.position[2], -10.0F);
  EXPECT_TRUE(std::isnan(resting.velocity[0]));
  EXPECT_TRUE(std::isnan(resting.acceleration[0]));
}

TEST(Px4OffboardSetpointIo, BuildsPositionSetpointWithNedAltitude) {
  const auto msg = buildPositionTrajectorySetpoint(100U, Point2{3.0, -4.0}, 12.5, 1.2);

  EXPECT_EQ(msg.timestamp, 100U);
  EXPECT_FLOAT_EQ(msg.position[0], 3.0F);
  EXPECT_FLOAT_EQ(msg.position[1], -4.0F);
  EXPECT_FLOAT_EQ(msg.position[2], -12.5F);
  EXPECT_TRUE(std::isnan(msg.velocity[0]));
  EXPECT_TRUE(std::isnan(msg.acceleration[0]));
  EXPECT_TRUE(std::isnan(msg.jerk[0]));
  EXPECT_FLOAT_EQ(msg.yaw, 1.2F);
  EXPECT_TRUE(std::isnan(msg.yawspeed));
}

TEST(Px4OffboardSetpointIo, KeepsPositionSetpointBelowTheLocalOrigin) {
  // A hold 3.77 m below the spawn level stays below it in NED instead of being
  // mirrored to 3.77 m above.
  const auto msg = buildPositionTrajectorySetpoint(102U, Point2{1.0, 2.0}, -3.77, 0.0);

  EXPECT_FLOAT_EQ(msg.position[2], 3.77F);
}

TEST(Px4OffboardSetpointIo, BuildsVelocitySetpointWithoutPosition) {
  const auto msg =
      buildVelocityTrajectorySetpoint(200U, Point2{5.0, -6.0}, -0.75, -1.0);

  EXPECT_EQ(msg.timestamp, 200U);
  EXPECT_TRUE(std::isnan(msg.position[0]));
  EXPECT_FLOAT_EQ(msg.velocity[0], 5.0F);
  EXPECT_FLOAT_EQ(msg.velocity[1], -6.0F);
  EXPECT_FLOAT_EQ(msg.velocity[2], -0.75F);
  EXPECT_TRUE(std::isnan(msg.acceleration[0]));
  EXPECT_TRUE(std::isnan(msg.jerk[0]));
  EXPECT_FLOAT_EQ(msg.yaw, -1.0F);
}

TEST(Px4OffboardSetpointIo, AddsVerticalFeedforwardToPositionSetpoint) {
  const auto msg =
      buildPositionTrajectorySetpoint(101U, Point2{3.0, -4.0}, 12.5, 1.2, -2.0);

  EXPECT_TRUE(std::isnan(msg.velocity[0]));
  EXPECT_TRUE(std::isnan(msg.velocity[1]));
  EXPECT_FLOAT_EQ(msg.velocity[2], 2.0F);
}

TEST(Px4OffboardSetpointIo, BuildsPathPositionWithDynamicFeedforward) {
  const auto msg =
      buildMppiPathTrajectorySetpoint(201U, Point2{3.0, -4.0}, 12.5, Point2{5.0, -6.0},
                                      0.75, Point2{1.5, -2.5}, -0.4, 1.2, -0.3);

  EXPECT_EQ(msg.timestamp, 201U);
  EXPECT_FLOAT_EQ(msg.position[0], 3.0F);
  EXPECT_FLOAT_EQ(msg.position[1], -4.0F);
  EXPECT_FLOAT_EQ(msg.position[2], -12.5F);
  EXPECT_FLOAT_EQ(msg.velocity[0], 5.0F);
  EXPECT_FLOAT_EQ(msg.velocity[1], -6.0F);
  EXPECT_FLOAT_EQ(msg.velocity[2], -0.75F);
  EXPECT_FLOAT_EQ(msg.acceleration[0], 1.5F);
  EXPECT_FLOAT_EQ(msg.acceleration[1], -2.5F);
  EXPECT_FLOAT_EQ(msg.acceleration[2], 0.4F);
  EXPECT_FLOAT_EQ(msg.yaw, 1.2F);
  EXPECT_FLOAT_EQ(msg.yawspeed, -0.3F);
}

TEST(Px4OffboardSetpointIo, BuildsVehicleCommandEndpoint) {
  const VehicleCommandEndpoint endpoint{2U, 3U, 4U, 5U};
  const auto msg = buildVehicleCommand(
      300U, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F,
      21196.0F, endpoint);

  EXPECT_EQ(msg.timestamp, 300U);
  EXPECT_EQ(msg.command,
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM);
  EXPECT_FLOAT_EQ(msg.param1, 1.0F);
  EXPECT_FLOAT_EQ(msg.param2, 21196.0F);
  EXPECT_EQ(msg.target_system, 2U);
  EXPECT_EQ(msg.target_component, 3U);
  EXPECT_EQ(msg.source_system, 4U);
  EXPECT_EQ(msg.source_component, 5U);
  EXPECT_TRUE(msg.from_external);
  EXPECT_STREQ(commandName(msg.command), "VEHICLE_CMD_COMPONENT_ARM_DISARM");
  EXPECT_STREQ(offboardSetpointModeName(OffboardSetpointMode::kPositionHold),
               "position_hold");
  EXPECT_STREQ(
      offboardSetpointModeName(OffboardSetpointMode::kTrajectoryPositionTracking),
      "trajectory_position_tracking");
  EXPECT_STREQ(offboardSetpointModeName(OffboardSetpointMode::kVelocityCruise),
               "velocity_cruise");
}

TEST(Px4OffboardSetpointIo, BuildsPx4ForceDisarmCommand) {
  const VehicleCommandEndpoint endpoint;

  const auto msg = buildVehicleCommand(
      301U, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F,
      kPx4ForceDisarmMagicParam2, endpoint);

  EXPECT_FLOAT_EQ(msg.param1, 0.0F);
  EXPECT_FLOAT_EQ(msg.param2, 21196.0F);
}

TEST(Px4OffboardSetpointIo, AHeldVehicleTurnsToTheHeadingItsHoldNamesAtTheGazesRate) {
  // Specification K87: a hold that names the heading the vehicle has (within
  // 0.1 rad) commands no turn; one that names another turns to it the short
  // way, 1.5 a second of the remaining angle, inside 0.8 rad/s.
  EXPECT_DOUBLE_EQ(stationaryHoldYawRateRadps(1.0, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(stationaryHoldYawRateRadps(1.0, 0.92), 0.0);
  EXPECT_NEAR(stationaryHoldYawRateRadps(1.0, 0.7), 0.45, 1.0e-9);
  EXPECT_DOUBLE_EQ(stationaryHoldYawRateRadps(1.0, -1.0), 0.8);
  EXPECT_NEAR(stationaryHoldYawRateRadps(-3.0, 3.0),
              1.5 * (2.0 * std::numbers::pi - 6.0), 1.0e-9);
  EXPECT_DOUBLE_EQ(
      stationaryHoldYawRateRadps(std::numeric_limits<double>::quiet_NaN(), 0.0), 0.0);

  const auto msg =
      buildTurningPositionTrajectorySetpoint(77U, Point2{1.0, 2.0}, 3.0, -0.4);
  EXPECT_FLOAT_EQ(msg.position[0], 1.0F);
  EXPECT_FLOAT_EQ(msg.position[1], 2.0F);
  EXPECT_FLOAT_EQ(msg.position[2], -3.0F);
  EXPECT_TRUE(std::isnan(msg.yaw));
  EXPECT_FLOAT_EQ(msg.yawspeed, -0.4F);
}

} // namespace drone_city_nav

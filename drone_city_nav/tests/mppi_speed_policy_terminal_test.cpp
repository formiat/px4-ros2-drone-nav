#include "drone_city_nav/mppi_speed_policy.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace drone_city_nav {
namespace {

// The laws of a terminal stop (specification K134), apart from the speed
// policy's other tests: the stop is approached no faster than the distance
// left to it over e times the lag the laws charge.

[[nodiscard]] MppiSpeedPolicyConfig flightConfig() {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 5.0;
  config.absolute_speed_limit_mps = 10.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 5.0;
  config.stopping_capability.guaranteed_horizontal_deceleration_mps2 = 5.0;
  config.stopping_capability.reaction_latency_s = 0.1;
  config.reference_tracking_lag_s = 0.3;
  config.goal_margin_m = 0.125;
  config.sensor_braking_contract.guaranteed_detection_range_m = 1000.0;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.0;
  config.sensor_braking_contract.physical_margin_m = 0.0;
  return config;
}

// The route's end, where the vehicle is to stop: 0.68 m before it the
// stopping law admitted 1.1 m/s and nought 0.2 m on (r5708); the approach
// admits the distance over 1.09 s there and falls with it, and far from the
// end the stopping law is the lower and stands.
TEST(MppiSpeedPolicyTerminalTest, ARoutesEndIsApproachedByTheDistanceLeftOverELags) {
  const MppiSpeedPolicyConfig config = flightConfig();
  const double approach_s = std::numbers::e * 0.4;
  StoppingCapability law = config.stopping_capability;
  law.reaction_latency_s += config.reference_tracking_lag_s;
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{300.0, 0.0, 18.0};
  input.route_endpoint_semantics = RouteEndpointSemantics3D::kLocalStop;
  double before = 0.0;
  for (const double distance : {0.1, 0.3, 0.68, 1.5, 3.0}) {
    input.route_endpoint_remaining_m = distance;
    const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);
    EXPECT_NEAR(result.route_endpoint_limit_mps, distance / approach_s, 1.0e-9)
        << distance;
    EXPECT_LT(
        result.route_endpoint_limit_mps,
        stoppingLimitedSpeed(distance, 0.0, law, config.sensor_braking_contract, 0.0))
        << distance;
    EXPECT_GT(result.route_endpoint_limit_mps, before);
    before = result.route_endpoint_limit_mps;
  }
  input.route_endpoint_remaining_m = 40.0;
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).route_endpoint_limit_mps,
              stoppingLimitedSpeed(40.0, 0.0, law, config.sensor_braking_contract, 0.0),
              1.0e-9);
}

// The mission's goal the same, from the goal's own margin; and a policy
// that charges no lag at all is what it was.
TEST(MppiSpeedPolicyTerminalTest, AGoalIsApproachedTheSameAndNoLagIsNoApproachLaw) {
  MppiSpeedPolicyConfig config = flightConfig();
  MppiSpeedPolicyInput input;
  input.state.x = 0.0F;
  input.mission_goal = Point3{1.0, 0.0, 0.0};
  input.terminal_goal_limit_enabled = true;
  const double approach_s = std::numbers::e * 0.4;
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).goal_limit_mps,
              (1.0 - config.goal_margin_m) / approach_s, 1.0e-6);
  config.stopping_capability.reaction_latency_s = 0.0;
  config.reference_tracking_lag_s = 0.0;
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).goal_limit_mps,
              stoppingLimitedSpeed(1.0 - config.goal_margin_m, 0.0,
                                   config.stopping_capability,
                                   config.sensor_braking_contract, 0.0),
              1.0e-6);
}

} // namespace
} // namespace drone_city_nav

#include "drone_city_nav/mppi/mppi_clearance_cost.hpp"
#include "drone_city_nav/mppi_speed_policy.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

namespace drone_city_nav {
namespace {

void allowHighSensorBrakingSpeed(MppiSpeedPolicyConfig& config) {
  config.sensor_braking_contract.guaranteed_detection_range_m = 1000.0;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.0;
  config.sensor_braking_contract.physical_margin_m = 0.0;
}

TEST(MppiSpeedPolicyTest, SensorBrakingContractLimitsReferenceSpeed) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 30.0;
  config.sensor_braking_contract.maximum_evidence_age_s = 1.0;
  config.sensor_braking_contract.physical_margin_m = 3.0;
  config.sensor_braking_contract.maximum_horizontal_acceleration_mps2 = 5.0;
  config.sensor_braking_contract.maximum_vertical_acceleration_mps2 = 5.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 4.0;
  config.stopping_capability.reaction_latency_s = 0.1;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_DOUBLE_EQ(result.reference_speed_mps, result.sensor_braking_limit_mps);
  EXPECT_EQ(result.active_limiter, MppiSpeedLimiter::kSensorBraking);
  EXPECT_STREQ(mppiSpeedLimiterName(result.active_limiter), "sensor_braking");
  EXPECT_TRUE(result.sensor_braking_assessment.accepted());
  EXPECT_NEAR(result.sensor_braking_assessment.required_detection_range_m,
              config.sensor_braking_contract.guaranteed_detection_range_m, 1.0e-10);
}

TEST(MppiSpeedPolicyTest, TheContractReadsTheSensorsLatestFrame) {
  // Roadmap item 17 stage 0: a frame whose beams observe what a lit scene
  // gives keeps the configured range, a blind one admits almost nothing
  // forward while the sensors that look up and down still carry a climb, and
  // the evidence age charged is the frame's own.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 6.4;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.6;
  config.sensor_braking_contract.physical_margin_m = 2.0;
  config.sensor_braking_contract.forward_vertical_half_angle_rad = 0.9;
  config.sensor_braking_contract.vertical_detection_range_m = 2.8;
  config.sensor_braking_contract.vertical_cone_half_angle_rad = 0.4;
  config.sensor_braking_contract.vertical_physical_margin_m = 1.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 2.0F;
  const double configured =
      evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps;

  input.sensor_observed_fraction = 0.9;
  input.sensor_evidence_age_s = 0.6;
  const MppiSpeedPolicyResult lit = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(lit.sensor_braking_limit_mps, configured);
  EXPECT_DOUBLE_EQ(lit.sensor_measured_range_m, 6.4);
  EXPECT_DOUBLE_EQ(lit.sensor_frame_share, 1.0);

  input.sensor_observed_fraction = 0.15;
  const double dim = evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps;
  input.sensor_observed_fraction = 0.0;
  const MppiSpeedPolicyResult blind = evaluateMppiSpeedPolicy(config, input);
  EXPECT_LT(dim, configured);
  EXPECT_GT(dim, blind.sensor_braking_limit_mps);
  EXPECT_LT(blind.sensor_braking_limit_mps, 0.2);
  EXPECT_GT(blind.sensor_measured_range_m,
            config.sensor_braking_contract.physical_margin_m);
  // The range has a floor at the margin, the share has none: it is what
  // the evaluation shows as what the vehicle sees (K26), and the line of
  // the dark (K14) and the carried light's judgement (K12) read it.
  EXPECT_DOUBLE_EQ(blind.sensor_frame_share, 0.0);
  EXPECT_DOUBLE_EQ(sensorFrameShare(0.9, std::nullopt), 1.0);
  EXPECT_NEAR(sensorFrameShare(0.05, 0.9), 0.107, 0.001);
  EXPECT_DOUBLE_EQ(sensorFrameShare(0.9, 0.04), 0.04);
  EXPECT_LT(sensorFrameShare(0.05, 0.04), kSensorBlindFrameShare);

  input.state.vx = 0.1F;
  input.state.vz = 1.0F;
  EXPECT_GT(evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps, 0.5);
  input.state.vx = 2.0F;
  input.state.vz = 0.0F;

  input.sensor_observed_fraction = 0.9;
  input.sensor_evidence_age_s = 0.2;
  const MppiSpeedPolicyResult fresh = evaluateMppiSpeedPolicy(config, input);
  input.sensor_evidence_age_s = 1.5;
  const MppiSpeedPolicyResult stale = evaluateMppiSpeedPolicy(config, input);
  EXPECT_GT(fresh.sensor_braking_limit_mps, configured);
  EXPECT_LT(stale.sensor_braking_limit_mps, configured);
  EXPECT_DOUBLE_EQ(stale.sensor_evidence_age_s, 1.5);
}

TEST(MppiSpeedPolicyTest, ADimFrameLeavesTheWayTheVehicleCameOpen) {
  // Where the light has faded every frame is dark. The way
  // the vehicle came admits the speed the memory's range gives; space seen
  // free before, off that way, admits nothing; the unobserved way on admits
  // nothing and the target holds where the vehicle stands.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 6.4;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.6;
  config.sensor_braking_contract.physical_margin_m = 2.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 0.5F;
  input.sensor_observed_fraction = 0.9;
  input.sensor_light_headroom = 1.0;
  const MppiSpeedPolicyResult lit = evaluateMppiSpeedPolicy(config, input);

  input.sensor_light_headroom = 0.1;
  const MppiSpeedPolicyResult dark = evaluateMppiSpeedPolicy(config, input);
  EXPECT_LT(dark.sensor_braking_limit_mps, 0.1);

  input.unfaced_observed_range_m = 20.0;
  const MppiSpeedPolicyResult on_seen = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(on_seen.sensor_braking_limit_mps, dark.sensor_braking_limit_mps);
  input.motion_along_flown_path = true;
  const MppiSpeedPolicyResult back = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(back.sensor_measured_range_m, 6.4);
  EXPECT_DOUBLE_EQ(back.sensor_braking_limit_mps, lit.sensor_braking_limit_mps);
  // The light is judged by the frame alone: the memory's range back along the
  // flown path leaves it dark (r860 judged its light 160 s late on the mix).
  EXPECT_DOUBLE_EQ(back.sensor_frame_range_m, dark.sensor_frame_range_m);
  EXPECT_LT(back.sensor_frame_range_m / 6.4, 0.35);
  EXPECT_DOUBLE_EQ(lit.sensor_frame_range_m, 6.4);
  input.motion_along_flown_path = false;

  input.unfaced_observed_range_m = 0.0;
  input.state.vx = 0.0F;
  const MppiSpeedPolicyResult on = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(on.active_limiter, MppiSpeedLimiter::kSensorBraking);
  EXPECT_TRUE(on.blind_along_motion);
  EXPECT_DOUBLE_EQ(on.target_lookahead_m, 0.0);
  EXPECT_FALSE(lit.blind_along_motion);
  EXPECT_GE(lit.target_lookahead_m, config.minimum_target_lookahead_m);
}

TEST(MppiSpeedPolicyTest, ASilentPatchOnTheHeadingBoundsTheMotionByItsRim) {
  // A healthy frame; the pair silent on the heading past a rim at 3 m: the
  // measured range is 3 m and the limit falls with it; no patch, the frame's.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 5.2;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.6;
  config.sensor_braking_contract.physical_margin_m = 2.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 1.0F;
  input.sensor_observed_fraction = 0.5;
  input.sensor_light_headroom = 1.0;
  const MppiSpeedPolicyResult open = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(open.sensor_measured_range_m, 5.2);
  input.sensor_silent_range_m = 3.0;
  const MppiSpeedPolicyResult silent = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(silent.sensor_measured_range_m, 3.0);
  EXPECT_LT(silent.sensor_braking_limit_mps, open.sensor_braking_limit_mps);
  EXPECT_GT(silent.sensor_braking_limit_mps, 0.3);
  // Never under the margin, whatever the rim says.
  input.sensor_silent_range_m = 1.0;
  EXPECT_GT(evaluateMppiSpeedPolicy(config, input).sensor_measured_range_m, 2.0);
  // The bound caps what the memory answers for under a sound light (r2241:
  // the memory had seen the way free before the heat mark was laid), and
  // holds for a frame that observed nothing (its returns dropped).
  input.light_reads_sound = true;
  input.unfaced_observed_range_m = 5.2;
  input.sensor_silent_range_m = 1.2;
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).sensor_measured_range_m, 2.0,
              0.01);
  input.sensor_observed_fraction = std::nullopt;
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).sensor_measured_range_m, 2.0,
              0.01);
  input.sensor_silent_range_m = std::nullopt;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_measured_range_m, 5.2);
  // A smoke face's bound fallen to nought is the face at hand: the margin,
  // the limit nought, not the open frame's (K44, r2047).
  input.sensor_silent_range_m = 0.0;
  const MppiSpeedPolicyResult at_hand = evaluateMppiSpeedPolicy(config, input);
  EXPECT_LT(at_hand.sensor_measured_range_m, 2.01);
  EXPECT_LT(at_hand.sensor_braking_limit_mps, 0.3);
}

TEST(MppiSpeedPolicyTest, UnderASoundLightTheMemoryAnswersADarkFrameAnywhere) {
  // Roadmap item 29: a large dark space under a light its driver reads
  // sound. The frame is blind; the memory has observed 2.8 m ahead (the
  // time-of-flight ring), and the vehicle may fly what that range admits and
  // no more; read unsound, the dark frame holds it as before.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 6.4;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.6;
  config.sensor_braking_contract.physical_margin_m = 2.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 0.5F;
  input.sensor_observed_fraction = 0.04;
  input.sensor_light_headroom = 1.0;
  input.unfaced_observed_range_m = 2.8;
  const MppiSpeedPolicyResult unsound = evaluateMppiSpeedPolicy(config, input);
  EXPECT_TRUE(unsound.blind_along_motion);
  input.light_reads_sound = true;
  const MppiSpeedPolicyResult sound = evaluateMppiSpeedPolicy(config, input);
  EXPECT_FALSE(sound.blind_along_motion);
  EXPECT_DOUBLE_EQ(sound.sensor_measured_range_m, 2.8);
  EXPECT_GT(sound.sensor_braking_limit_mps, 0.3);
  EXPECT_LT(sound.sensor_braking_limit_mps, 1.5);
  // The frame's own range, what the light is judged by, stays blind.
  EXPECT_DOUBLE_EQ(sound.sensor_frame_range_m, unsound.sensor_frame_range_m);
  // Never past the configured range, whatever the memory has seen.
  input.unfaced_observed_range_m = 20.0;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_measured_range_m, 6.4);
}

TEST(MppiSpeedPolicyTest, AVoidFrameStandsBehindTheLightsReach) {
  // Roadmap item 31: the frame is blind and the light read sound; the stereo
  // node has judged it a void frame, empty to the pair's confident depth.
  // The frame alone then stands behind that depth and the contract gives the
  // speed it admits; without the judgment, the memory's range as before (K15).
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 5.2;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.6;
  config.sensor_braking_contract.physical_margin_m = 2.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 0.5F;
  input.sensor_observed_fraction = 0.0;
  input.sensor_light_headroom = 1.0;
  input.light_reads_sound = true;
  input.unfaced_observed_range_m = 2.8;
  const MppiSpeedPolicyResult dark = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(dark.sensor_measured_range_m, 2.8);
  input.sensor_void_range_m = 5.2;
  const MppiSpeedPolicyResult empty = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(empty.sensor_frame_range_m, 5.2);
  EXPECT_DOUBLE_EQ(empty.sensor_measured_range_m, 5.2);
  EXPECT_FALSE(empty.blind_along_motion);
  EXPECT_GT(empty.sensor_braking_limit_mps, dark.sensor_braking_limit_mps);
  // The share the light is judged by (K12) stays the frame's own.
  EXPECT_DOUBLE_EQ(empty.sensor_frame_share, dark.sensor_frame_share);
  // Never past the configured range.
  input.sensor_void_range_m = 9.0;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_measured_range_m, 5.2);
}

TEST(MppiSpeedPolicyTest, MemoryAnswersForAMotionAForwardSensorDoesNotFace) {
  // A pair that sees 60 degrees either side of the heading. Flying where it
  // looks the contract's range answers; flying sideways nothing looks, and
  // the contract is read with what memory has observed along the motion.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  allowHighSensorBrakingSpeed(config);
  config.sensor_braking_contract.forward_horizontal_half_angle_rad = 1.0471975511965976;
  config.sensor_braking_contract.unobserved_speed_mps = 1.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 3.0F;
  input.state.yaw = 0.0F;
  const MppiSpeedPolicyResult facing = evaluateMppiSpeedPolicy(config, input);
  EXPECT_GT(facing.sensor_braking_limit_mps, 10.0);

  // Nothing observed along it (r500: a wall 1 m away that no sensor had
  // looked at): nothing is admitted until the gaze has turned the vehicle.
  input.state.yaw = 1.5707964F;
  const MppiSpeedPolicyResult blind = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(blind.sensor_braking_limit_mps, 0.0);
  EXPECT_EQ(blind.active_limiter, MppiSpeedLimiter::kSensorBraking);
  input.unfaced_observed_range_m = config.sensor_braking_contract.physical_margin_m;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps,
                   0.0);

  // Space seen before is flown through without facing it, at what its depth
  // lets the vehicle stop within, and never faster than facing it would.
  input.unfaced_observed_range_m = 8.0;
  const double through_short =
      evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps;
  input.unfaced_observed_range_m = 16.0;
  const double through_long =
      evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps;
  EXPECT_GT(through_short, 0.0);
  EXPECT_GT(through_long, through_short);
  input.unfaced_observed_range_m = 1000.0;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps,
                   facing.sensor_braking_limit_mps);
  input.unfaced_observed_range_m.reset();

  // A climb inside the cone of the sensors that look up and down is not the
  // pair's to face, whatever its horizontal remnant points at.
  config.sensor_braking_contract.forward_vertical_half_angle_rad = 0.9;
  config.sensor_braking_contract.vertical_detection_range_m = 30.0;
  config.sensor_braking_contract.vertical_cone_half_angle_rad = 0.5;
  config.sensor_braking_contract.vertical_physical_margin_m = 1.0;
  input.state.vx = 0.1F;
  input.state.vz = 2.0F;
  EXPECT_GT(evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps, 1.0);
  input.state.vx = 3.0F;
  input.state.vz = 0.0F;
  config.sensor_braking_contract.forward_vertical_half_angle_rad = 1.5707963267948966;

  // A lidar that sees the whole sphere does not care where the vehicle looks.
  config.sensor_braking_contract.forward_horizontal_half_angle_rad = std::numbers::pi;
  EXPECT_GT(evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps, 10.0);
}

TEST(MppiSpeedPolicyTest, MeasuredOverspeedKeepsTheReferenceAtTheSensorBrakingLimit) {
  // The excess above the reference is priced as overspeed by the optimizer,
  // so the policy names the sensor limiter and keeps the reference at the
  // speed the sensor range can stop within instead of dropping it to zero
  // and releasing it again once the vehicle dips under the limit.
  MppiSpeedPolicyConfig config;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 20.0F;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_GT(result.reference_speed_mps, 0.0);
  EXPECT_DOUBLE_EQ(result.reference_speed_mps,
                   std::min(result.cruise_limit_mps, result.sensor_braking_limit_mps));
  EXPECT_EQ(result.active_limiter, MppiSpeedLimiter::kSensorBraking);
  EXPECT_DOUBLE_EQ(result.sensor_braking_assessment.speed_mps, 20.0);
  EXPECT_FALSE(result.sensor_braking_assessment.accepted());
}

TEST(MppiSpeedPolicyTest, ABlockedRouteLimitsSpeedToStopBeforeTheBlock) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 4.0;
  config.stopping_capability.guaranteed_horizontal_deceleration_mps2 = 4.0;
  config.stopping_capability.reaction_latency_s = 0.0;
  allowHighSensorBrakingSpeed(config);
  config.sensor_braking_contract.physical_margin_m = 3.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.blocked_route_remaining_m = 8.0;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  // The stop lands the body margin before the block: 8 m less the 3 m margin.
  EXPECT_EQ(result.active_limiter, MppiSpeedLimiter::kBlockedRoute);
  EXPECT_STREQ(mppiSpeedLimiterName(result.active_limiter), "blocked_route");
  EXPECT_NEAR(result.blocked_route_limit_mps,
              stoppingLimitedSpeed(5.0, 0.0, config.stopping_capability,
                                   config.sensor_braking_contract, 0.0),
              1.0e-9);
  EXPECT_LT(result.blocked_route_limit_mps, std::sqrt(2.0 * 4.0 * 5.0));
  EXPECT_DOUBLE_EQ(result.reference_speed_mps, result.blocked_route_limit_mps);

  EXPECT_FALSE(result.route_remainder_spent);
  EXPECT_GT(result.target_lookahead_m, 0.0);

  // Within the margin the route leaves no free metre: nothing is admitted and
  // the target is not led ahead of the vehicle (r3258).
  input.blocked_route_remaining_m = 2.5;
  const MppiSpeedPolicyResult spent = evaluateMppiSpeedPolicy(config, input);
  EXPECT_TRUE(spent.route_remainder_spent);
  EXPECT_DOUBLE_EQ(spent.reference_speed_mps, 0.0);
  EXPECT_DOUBLE_EQ(spent.target_lookahead_m, 0.0);

  input.blocked_route_remaining_m = std::nullopt;
  const MppiSpeedPolicyResult open = evaluateMppiSpeedPolicy(config, input);
  EXPECT_NE(open.active_limiter, MppiSpeedLimiter::kBlockedRoute);
  EXPECT_FALSE(open.route_remainder_spent);
  EXPECT_DOUBLE_EQ(open.reference_speed_mps, 20.0);
}

MppiSpeedPolicyConfig clearanceLimiterConfig() {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 4.0;
  config.stopping_capability.guaranteed_horizontal_deceleration_mps2 = 4.0;
  config.stopping_capability.reaction_latency_s = 0.0;
  config.clearance_response_time_s = 0.5;
  config.clearance_minimum_progress_speed_mps = 1.0;
  allowHighSensorBrakingSpeed(config);
  return config;
}

ExecutedHorizonClearance3D executedClearance(const double distance_m,
                                             const double clearance_m) {
  return ExecutedHorizonClearance3D{
      .available = true,
      .constrained_samples = {ConstrainedHorizonSample3D{.distance_m = distance_m,
                                                         .clearance_m = clearance_m}},
      .minimum_clearance_m = clearance_m,
  };
}

// A descent toward a floor two metres down the motion is braked by the
// vertical deceleration, not the horizontal one (r3164).
TEST(MppiSpeedPolicyTest, ADescentTowardAFloorIsBrakedByTheVerticalDeceleration) {
  MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  config.stopping_capability.guaranteed_vertical_deceleration_mps2 = 1.4;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vz = -2.0F;
  input.executed_horizon_clearance = executedClearance(2.0, 0.0);
  const MppiSpeedPolicyResult descent = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(descent.active_limiter, MppiSpeedLimiter::kClearance);
  // v^2 = 2 a d + the progress floor squared, with the vertical 1.4 m/s^2 over
  // 2 m: 2.57 m/s, less for the jerk ramp; the horizontal 4 m/s^2 would read 4.1.
  EXPECT_LE(descent.clearance_limit_mps, std::sqrt(2.0 * 1.4 * 2.0 + 1.0) + 1.0e-6);
  input.state.vz = 0.0F;
  input.state.vx = 2.0F;
  const MppiSpeedPolicyResult level = evaluateMppiSpeedPolicy(config, input);
  EXPECT_GT(level.clearance_limit_mps, 3.5);
  EXPECT_LT(descent.clearance_limit_mps, level.clearance_limit_mps);
}

// A descent is bound by the column under it whatever the horizon says: the
// floor a metre and a half under a vehicle that the horizon has levelling
// above it (r3177).
TEST(MppiSpeedPolicyTest, ADescentIsBoundByTheColumnUnderIt) {
  MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  config.stopping_capability.guaranteed_vertical_deceleration_mps2 = 1.4;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vz = -2.2F;
  const MppiSpeedPolicyResult free_fall = evaluateMppiSpeedPolicy(config, input);
  EXPECT_NE(free_fall.active_limiter, MppiSpeedLimiter::kClearance);
  input.vertical_motion_clearance = ExecutedHorizonClearance3D{
      .available = true,
      .constrained_samples = {ConstrainedHorizonSample3D{
          .distance_m = 1.5, .clearance_m = 0.0, .body_clearance_m = 0.0}},
      .minimum_clearance_m = 0.0,
  };
  const MppiSpeedPolicyResult descent = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(descent.active_limiter, MppiSpeedLimiter::kClearance);
  // The body stops short of the floor: v^2 = 2 a d with the vertical
  // 1.4 m/s^2 over 1.5 m, 2.05 m/s, less for the jerk ramp.
  EXPECT_LE(descent.clearance_limit_mps, std::sqrt(2.0 * 1.4 * 1.5) + 1.0e-6);
  EXPECT_GT(descent.clearance_limit_mps, 0.0);
  // A level flight over the same floor that sinks a little owes the column
  // its vertical share alone.
  input.state.vx = 4.0F;
  input.state.vz = -0.05F;
  const MppiSpeedPolicyResult level = evaluateMppiSpeedPolicy(config, input);
  EXPECT_GT(level.clearance_limit_mps, config.cruise_speed_mps);
  EXPECT_NE(level.active_limiter, MppiSpeedLimiter::kClearance);
}

TEST(MppiSpeedPolicyTest,
     TheExecutedHorizonClearanceCapsTheReferenceSpeedAtTheTightPoint) {
  const MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.executed_horizon_clearance = executedClearance(0.0, 2.0);

  const MppiSpeedPolicyResult beside = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(beside.active_limiter, MppiSpeedLimiter::kClearance);
  EXPECT_STREQ(mppiSpeedLimiterName(beside.active_limiter), "clearance");
  // Evidence beside the motion answers to the tube law alone: the error the
  // controller can accumulate within 0.5 s must fit inside 2 m, so 4 m/s. No
  // braking distance is owed to a wall the vehicle flies along.
  EXPECT_NEAR(beside.clearance_limit_mps, 2.0 / 0.5, 1.0e-6);
  EXPECT_DOUBLE_EQ(beside.reference_speed_mps, beside.clearance_limit_mps);

  input.executed_horizon_clearance = executedClearance(0.0, 0.0);
  const MppiSpeedPolicyResult touching = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(touching.active_limiter, MppiSpeedLimiter::kClearance);
  EXPECT_DOUBLE_EQ(touching.reference_speed_mps, 1.0);

  input.executed_horizon_clearance = std::nullopt;
  const MppiSpeedPolicyResult open = evaluateMppiSpeedPolicy(config, input);
  EXPECT_NE(open.active_limiter, MppiSpeedLimiter::kClearance);
  EXPECT_DOUBLE_EQ(open.reference_speed_mps, 20.0);
}

TEST(MppiSpeedPolicyTest, TheRouteClearanceBoundsTheSpeedTheHorizonCannotYetSee) {
  // A vehicle at rest publishes a horizon that ends where it can stop, so the
  // horizon sees only the space beside the vehicle and admits cruise. The
  // route is the geometry the vehicle is committed to, and the tight spot it
  // enters bounds the reference before the vehicle accelerates into it.
  const MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.executed_horizon_clearance = ExecutedHorizonClearance3D{.available = true};

  const MppiSpeedPolicyResult horizon_only = evaluateMppiSpeedPolicy(config, input);
  EXPECT_NE(horizon_only.active_limiter, MppiSpeedLimiter::kRouteClearance);
  EXPECT_DOUBLE_EQ(horizon_only.reference_speed_mps, 20.0);

  // A 1 m clearance 10 m along the route: the tube law admits 2 m/s there, and
  // the stopping law decides what may be carried on the way to it.
  input.route_clearance = executedClearance(10.0, 1.0);
  const MppiSpeedPolicyResult ahead = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(ahead.active_limiter, MppiSpeedLimiter::kRouteClearance);
  EXPECT_STREQ(mppiSpeedLimiterName(ahead.active_limiter), "route_clearance");
  EXPECT_NEAR(ahead.route_clearance_limit_mps,
              stoppingLimitedSpeed(10.0, 1.0 / 0.5, config.stopping_capability,
                                   config.sensor_braking_contract, 0.0),
              1.0e-9);
  EXPECT_DOUBLE_EQ(ahead.reference_speed_mps, ahead.route_clearance_limit_mps);

  // Standing at the tight point, the tube law alone answers.
  input.route_clearance = executedClearance(0.0, 1.0);
  const MppiSpeedPolicyResult beside = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(beside.active_limiter, MppiSpeedLimiter::kRouteClearance);
  EXPECT_NEAR(beside.route_clearance_limit_mps, 1.0 / 0.5, 1.0e-9);

  // The horizon keeps its own authority: the tighter of the two answers wins.
  input.executed_horizon_clearance = executedClearance(0.0, 0.25);
  const MppiSpeedPolicyResult both = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(both.active_limiter, MppiSpeedLimiter::kClearance);
  EXPECT_DOUBLE_EQ(both.reference_speed_mps, 1.0);
}

TEST(MppiSpeedPolicyTest, TheLagBehindAFallingReferenceIsLatencyInTheDistanceLaws) {
  // The same tight spot 10 m ahead and the same block 8 m ahead: a vehicle
  // that follows a falling reference half a second late is owed half a
  // second of travel more, and the sensor-braking limit is not touched.
  MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.executed_horizon_clearance = executedClearance(10.0, 1.0);
  input.blocked_route_remaining_m = 8.0;
  const MppiSpeedPolicyResult prompt = evaluateMppiSpeedPolicy(config, input);
  config.reference_tracking_lag_s = 0.5;
  const MppiSpeedPolicyResult late = evaluateMppiSpeedPolicy(config, input);
  StoppingCapability delayed = config.stopping_capability;
  delayed.reaction_latency_s += 0.5;
  EXPECT_NEAR(
      late.clearance_limit_mps,
      stoppingLimitedSpeed(10.0, 2.0, delayed, config.sensor_braking_contract, 0.0),
      1.0e-9);
  EXPECT_LT(late.clearance_limit_mps, prompt.clearance_limit_mps);
  EXPECT_LT(late.blocked_route_limit_mps, prompt.blocked_route_limit_mps);
  EXPECT_DOUBLE_EQ(late.sensor_braking_limit_mps, prompt.sensor_braking_limit_mps);
}

TEST(MppiSpeedPolicyTest, TheAgeOfTheClearanceEvidenceIsLatencyInTheStoppingLaw) {
  // The same tight spot 10 m ahead: read off evidence half a second old, the
  // free path to it is owed half a second of travel more than the reaction
  // latency alone, on the horizon and on the route alike.
  const MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.executed_horizon_clearance = executedClearance(10.0, 1.0);
  const MppiSpeedPolicyResult fresh = evaluateMppiSpeedPolicy(config, input);
  input.esdf_evidence_age_s = 0.5;
  const MppiSpeedPolicyResult aged = evaluateMppiSpeedPolicy(config, input);
  StoppingCapability delayed = config.stopping_capability;
  delayed.reaction_latency_s += 0.5;
  EXPECT_NEAR(fresh.clearance_limit_mps,
              stoppingLimitedSpeed(10.0, 2.0, config.stopping_capability,
                                   config.sensor_braking_contract, 0.0),
              1.0e-9);
  EXPECT_NEAR(
      aged.clearance_limit_mps,
      stoppingLimitedSpeed(10.0, 2.0, delayed, config.sensor_braking_contract, 0.0),
      1.0e-9);
  EXPECT_LT(aged.clearance_limit_mps, fresh.clearance_limit_mps);

  input.executed_horizon_clearance.reset();
  input.route_clearance = executedClearance(10.0, 1.0);
  const MppiSpeedPolicyResult aged_route = evaluateMppiSpeedPolicy(config, input);
  EXPECT_NEAR(
      aged_route.route_clearance_limit_mps,
      stoppingLimitedSpeed(10.0, 2.0, delayed, config.sensor_braking_contract, 0.0),
      1.0e-9);
  // Beside the tight spot the tube law alone answers, whatever the age.
  input.route_clearance = executedClearance(0.0, 1.0);
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).route_clearance_limit_mps, 2.0,
              1.0e-9);
}

TEST(MppiSpeedPolicyTest,
     TheObservedRangeAlongTheMotionBoundsTheSpeedLikeTheSensorRange) {
  // The sensor-braking contract bounds the speed by the range the sensor is
  // guaranteed to have seen. Where the motion under execution enters space the
  // evidence has not observed, the same contract is read with the range the
  // evidence actually covers along that motion.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 30.0;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.25;
  config.sensor_braking_contract.physical_margin_m = 3.0;
  config.clearance_minimum_progress_speed_mps = 1.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  ExecutedHorizonClearance3D clearance;
  clearance.available = true;

  clearance.unobserved_distance_m = 10.0;
  input.executed_horizon_clearance = clearance;
  const MppiSpeedPolicyResult near = evaluateMppiSpeedPolicy(config, input);
  SensorBrakingContract3D observed = config.sensor_braking_contract;
  observed.guaranteed_detection_range_m = 10.0;
  const double expected_mps = sensorBrakingMaximumSpeedMps(
      observed, config.stopping_capability, config.absolute_speed_limit_mps, Vec3{});
  EXPECT_EQ(near.active_limiter, MppiSpeedLimiter::kUnobservedFrontier);
  EXPECT_STREQ(mppiSpeedLimiterName(near.active_limiter), "unobserved_frontier");
  EXPECT_NEAR(near.unobserved_frontier_limit_mps, expected_mps, 1.0e-9);
  EXPECT_LT(near.unobserved_frontier_limit_mps, near.sensor_braking_limit_mps);
  EXPECT_DOUBLE_EQ(near.reference_speed_mps, near.unobserved_frontier_limit_mps);

  // Inside the physical margin the contract admits nothing; unobserved space
  // stays enterable at the progress floor.
  clearance.unobserved_distance_m = 2.0;
  input.executed_horizon_clearance = clearance;
  const MppiSpeedPolicyResult touching = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(touching.active_limiter, MppiSpeedLimiter::kUnobservedFrontier);
  EXPECT_DOUBLE_EQ(touching.unobserved_frontier_limit_mps, 1.0);
  EXPECT_DOUBLE_EQ(touching.reference_speed_mps, 1.0);

  // Beyond the guaranteed range the observed range adds nothing.
  clearance.unobserved_distance_m = 60.0;
  input.executed_horizon_clearance = clearance;
  const MppiSpeedPolicyResult far = evaluateMppiSpeedPolicy(config, input);
  EXPECT_NE(far.active_limiter, MppiSpeedLimiter::kUnobservedFrontier);
  EXPECT_GE(far.unobserved_frontier_limit_mps, far.sensor_braking_limit_mps);

  clearance.unobserved_distance_m.reset();
  input.executed_horizon_clearance = clearance;
  const MppiSpeedPolicyResult observed_throughout =
      evaluateMppiSpeedPolicy(config, input);
  EXPECT_TRUE(std::isinf(observed_throughout.unobserved_frontier_limit_mps));
}

TEST(MppiSpeedPolicyTest, TheRouteAheadBoundsTheSpeedWhereTheHorizonSeesNoFrontier) {
  // The executed horizon ends where the vehicle can rest, so it reports no
  // frontier while the vehicle can still stop before one; the route ahead
  // does, and the contract is read with the shorter of the two ranges.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 30.0;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.25;
  config.sensor_braking_contract.physical_margin_m = 3.0;
  config.clearance_minimum_progress_speed_mps = 1.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  ExecutedHorizonClearance3D clearance;
  clearance.available = true;
  input.executed_horizon_clearance = clearance;

  input.route_observed_range_m = 10.0;
  const MppiSpeedPolicyResult route_only = evaluateMppiSpeedPolicy(config, input);
  SensorBrakingContract3D observed = config.sensor_braking_contract;
  observed.guaranteed_detection_range_m = 10.0;
  const double expected_mps = sensorBrakingMaximumSpeedMps(
      observed, config.stopping_capability, config.absolute_speed_limit_mps, Vec3{});
  EXPECT_EQ(route_only.active_limiter, MppiSpeedLimiter::kUnobservedFrontier);
  EXPECT_NEAR(route_only.unobserved_frontier_limit_mps, expected_mps, 1.0e-9);
  EXPECT_DOUBLE_EQ(route_only.unobserved_frontier_range_m, 10.0);

  clearance.unobserved_distance_m = 6.0;
  input.executed_horizon_clearance = clearance;
  const MppiSpeedPolicyResult nearer_horizon = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(nearer_horizon.unobserved_frontier_range_m, 6.0);
  EXPECT_LT(nearer_horizon.unobserved_frontier_limit_mps,
            route_only.unobserved_frontier_limit_mps);

  input.route_observed_range_m.reset();
  input.executed_horizon_clearance.reset();
  const MppiSpeedPolicyResult unbounded = evaluateMppiSpeedPolicy(config, input);
  EXPECT_TRUE(std::isinf(unbounded.unobserved_frontier_limit_mps));
  EXPECT_TRUE(std::isinf(unbounded.unobserved_frontier_range_m));
}

TEST(MppiSpeedPolicyTest, ATightPointFarAheadOnlyHasToBeReachedSlowly) {
  const MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  // The tube admits 0.5 / 0.5 = 1 m/s where the horizon grazes an obstacle
  // fifteen metres ahead, which is also the floor. The vehicle may still be
  // fast now: less than the 11 m/s of an instantaneous 4 m/s^2, by the ramp
  // the jerk limit takes to get there.
  input.executed_horizon_clearance = executedClearance(15.0, 0.5);

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_LT(result.clearance_limit_mps, std::sqrt(1.0 + 2.0 * 4.0 * 15.0));
  EXPECT_GT(result.clearance_limit_mps, 7.0);
}

TEST(MppiSpeedPolicyTest, TheStoppingLawHoldsForAVehicleStillAccelerating) {
  // Whatever the distance, and at the few metres a camera resolves as much as
  // at a lidar's fourteen: a vehicle at the admitted speed and the measured
  // forward acceleration, integrated under the jerk limit, is down to the
  // terminal speed within the distance, and one 5 percent faster is not.
  const MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  const double jerk_mps3 = config.sensor_braking_contract.maximum_control_jerk_mps3;
  const double deceleration_mps2 =
      config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2;
  const auto slowdownDistanceM = [&](const double speed_mps,
                                     const double terminal_speed_mps,
                                     const double forward_acceleration_mps2) {
    constexpr double kStepS{1.0e-4};
    double acceleration_mps2 = forward_acceleration_mps2;
    double speed = speed_mps;
    double distance_m{0.0};
    for (double elapsed_s = 0.0; speed > terminal_speed_mps; elapsed_s += kStepS) {
      if (elapsed_s >= config.stopping_capability.reaction_latency_s) {
        acceleration_mps2 =
            std::max(-deceleration_mps2, acceleration_mps2 - jerk_mps3 * kStepS);
      }
      distance_m += speed * kStepS;
      speed += acceleration_mps2 * kStepS;
    }
    return distance_m;
  };
  for (const double distance_m : {3.0, 4.3, 5.7, 14.0}) {
    for (const double terminal_speed_mps : {0.0, 1.0, 3.0}) {
      for (const double forward_acceleration_mps2 : {0.0, 2.0, 4.0}) {
        const double admitted_mps = stoppingLimitedSpeed(
            distance_m, terminal_speed_mps, config.stopping_capability,
            config.sensor_braking_contract, forward_acceleration_mps2);
        ASSERT_GE(admitted_mps, terminal_speed_mps);
        if (admitted_mps > terminal_speed_mps) {
          EXPECT_LE(slowdownDistanceM(admitted_mps, terminal_speed_mps,
                                      forward_acceleration_mps2),
                    distance_m + 1.0e-2);
          EXPECT_GT(slowdownDistanceM(1.05 * admitted_mps, terminal_speed_mps,
                                      forward_acceleration_mps2),
                    distance_m);
        }
      }
    }
  }
}

TEST(MppiSpeedPolicyTest, TheBodyClearanceBoundsTheProgressFloor) {
  MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  config.clearance_minimum_progress_speed_mps = 3.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;

  // The envelope stands in evidence, the body keeps 0.1 m: the floor would
  // admit 3 m/s, the body's tube 0.2 m/s, and a contact is left at 1 m/s.
  ExecutedHorizonClearance3D grazing = executedClearance(0.0, 0.0);
  grazing.constrained_samples.front().body_clearance_m = 0.1;
  input.executed_horizon_clearance = grazing;
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).clearance_limit_mps, 1.0, 1.0e-6);

  // The body keeps 2 m: its tube admits 4 m/s and the floor stands.
  grazing.constrained_samples.front().body_clearance_m = 2.0;
  input.executed_horizon_clearance = grazing;
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).clearance_limit_mps, 3.0, 1.0e-6);

  // Unmeasured, the body's clearance bounds nothing.
  input.executed_horizon_clearance = executedClearance(0.0, 0.0);
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).clearance_limit_mps, 3.0, 1.0e-6);
}

TEST(MppiSpeedPolicyTest, AContactIsLeftAtTheFloorAndApproachedAtItsTube) {
  MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  config.clearance_minimum_progress_speed_mps = 3.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;

  // The body keeps 2 m where it stands and 0.03 m half a metre on: it arrives
  // there at what its tube admits, not at the contact floor.
  ExecutedHorizonClearance3D approach = executedClearance(0.0, 0.0);
  approach.constrained_samples.front().body_clearance_m = 2.0;
  approach.constrained_samples.push_back(ConstrainedHorizonSample3D{
      .distance_m = 0.5, .clearance_m = 0.0, .body_clearance_m = 0.03});
  input.executed_horizon_clearance = approach;
  const double tube_mps = static_cast<double>(mppi::tubeAdmissibleSpeedMps(
      0.03F, static_cast<float>(config.clearance_response_time_s)));
  const double approached_mps =
      evaluateMppiSpeedPolicy(config, input).clearance_limit_mps;
  EXPECT_NEAR(approached_mps,
              stoppingLimitedSpeed(0.5, tube_mps, config.stopping_capability,
                                   config.sensor_braking_contract, 0.0),
              1.0e-6);
  EXPECT_LT(approached_mps, stoppingLimitedSpeed(0.5, 1.0, config.stopping_capability,
                                                 config.sensor_braking_contract, 0.0));

  // In contact where it stands, the same clearance on is left at the floor.
  approach.constrained_samples.front().body_clearance_m = 0.0;
  approach.constrained_samples.back().body_clearance_m = 0.0;
  input.executed_horizon_clearance = approach;
  EXPECT_NEAR(evaluateMppiSpeedPolicy(config, input).clearance_limit_mps, 1.0, 1.0e-6);
}

// r3416, r3435: the body's measure at nil along a passage, a sample at half a
// centimetre and one at nought.
TEST(MppiSpeedPolicyTest, ABodyWithinTwoCentimetresOfEvidenceIsInContact) {
  MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  config.clearance_minimum_progress_speed_mps = 3.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  const double contact_tube_mps = static_cast<double>(mppi::tubeAdmissibleSpeedMps(
      0.02F, static_cast<float>(config.clearance_response_time_s)));

  // Half a centimetre where the body stands and nought a third of a metre on:
  // both a contact, left at the floor, by the motion's law and the route's.
  ExecutedHorizonClearance3D passage = executedClearance(0.0, 0.0);
  passage.constrained_samples.front().body_clearance_m = 0.005;
  passage.constrained_samples.push_back(ConstrainedHorizonSample3D{
      .distance_m = 0.3, .clearance_m = 0.0, .body_clearance_m = 0.0});
  input.executed_horizon_clearance = passage;
  input.route_clearance = passage;
  MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);
  EXPECT_NEAR(result.clearance_limit_mps, 1.0, 1.0e-6);
  EXPECT_NEAR(result.route_clearance_limit_mps, 1.0, 1.0e-6);

  // A fifth of a metre where it stands: the contact is reached at the tube of
  // two centimetres, however near, never at nought.
  for (const double distance_m : {0.1, 0.001}) {
    passage.constrained_samples.front().body_clearance_m = 0.2;
    passage.constrained_samples.back().distance_m = distance_m;
    input.executed_horizon_clearance = passage;
    input.route_clearance = passage;
    result = evaluateMppiSpeedPolicy(config, input);
    const double approached_mps =
        stoppingLimitedSpeed(distance_m, contact_tube_mps, config.stopping_capability,
                             config.sensor_braking_contract, 0.0);
    EXPECT_NEAR(result.clearance_limit_mps, approached_mps, 1.0e-6);
    EXPECT_NEAR(result.route_clearance_limit_mps, approached_mps, 1.0e-6);
    EXPECT_GE(result.clearance_limit_mps, contact_tube_mps);
    EXPECT_LT(result.clearance_limit_mps, 1.0);
  }

  // The column under a descent reads the measure as it is: half a centimetre
  // and nought five centimetres down are not one contact, and the descent is
  // brought to nought.
  config.stopping_capability.guaranteed_vertical_deceleration_mps2 = 1.4;
  input.executed_horizon_clearance.reset();
  input.route_clearance.reset();
  input.state.vz = -1.0F;
  passage.constrained_samples.front().body_clearance_m = 0.005;
  passage.constrained_samples.back().distance_m = 0.05;
  input.vertical_motion_clearance = passage;
  EXPECT_LT(evaluateMppiSpeedPolicy(config, input).clearance_limit_mps, 1.0);
}

TEST(MppiSpeedPolicyTest, ATightPointBehindAMildOneStillBindsTheReference) {
  // A mild constraint nearby must not hide a tight one a few metres behind
  // it: every constrained sample is folded, and the tightest answer wins.
  const MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  ExecutedHorizonClearance3D clearance = executedClearance(0.0, 5.0);
  clearance.constrained_samples.push_back(
      ConstrainedHorizonSample3D{.distance_m = 2.0, .clearance_m = 0.5});
  input.executed_horizon_clearance = clearance;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  // The mild point alone admits 10 m/s; the tight one two metres on admits
  // 1 m/s and what the stopping law carries over two metres to it.
  EXPECT_NEAR(result.clearance_limit_mps,
              stoppingLimitedSpeed(2.0, 1.0, config.stopping_capability,
                                   config.sensor_braking_contract, 0.0),
              1.0e-9);
  EXPECT_LT(result.clearance_limit_mps, std::sqrt(1.0 + 16.0));
  EXPECT_GT(result.clearance_limit_mps, 1.0);
  EXPECT_EQ(result.active_limiter, MppiSpeedLimiter::kClearance);
}

TEST(MppiSpeedPolicyTest, TheReferenceSpeedRisesNoFasterThanTheAirframeFollows) {
  MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  config.reference_speed_rise_mps2 = 4.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.previous_reference_speed_mps = 1.0;
  input.elapsed_since_previous_reference_s = 0.05;

  const MppiSpeedPolicyResult rising = evaluateMppiSpeedPolicy(config, input);
  EXPECT_TRUE(rising.reference_speed_rise_limited);
  EXPECT_DOUBLE_EQ(rising.unslewed_reference_speed_mps, 20.0);
  EXPECT_DOUBLE_EQ(rising.reference_speed_mps, 1.0 + 4.0 * 0.05);

  // A cap is always allowed to bite at once, so a fall is never slewed.
  input.previous_reference_speed_mps = 20.0;
  input.executed_horizon_clearance = executedClearance(0.0, 0.0);
  const MppiSpeedPolicyResult falling = evaluateMppiSpeedPolicy(config, input);
  EXPECT_FALSE(falling.reference_speed_rise_limited);
  EXPECT_DOUBLE_EQ(falling.reference_speed_mps, 1.0);
}

TEST(MppiSpeedPolicyTest, TheReferenceSpeedClimbsFromTheActualSpeedAfterAFall) {
  MppiSpeedPolicyConfig config = clearanceLimiterConfig();
  config.reference_speed_rise_mps2 = 4.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 2.4F;
  input.elapsed_since_previous_reference_s = 0.05;

  // A law fell to 0 for one tick while the vehicle flew at 2.4 m/s: the
  // climb resumes from the speed the vehicle has, not from 0.
  input.previous_reference_speed_mps = 0.0;
  const MppiSpeedPolicyResult resumed = evaluateMppiSpeedPolicy(config, input);
  EXPECT_TRUE(resumed.reference_speed_rise_limited);
  EXPECT_NEAR(resumed.reference_speed_mps, 2.4 + 4.0 * 0.05, 1.0e-6);

  // The floor never lifts the reference above what the laws admit.
  input.executed_horizon_clearance = executedClearance(0.0, 0.0);
  const MppiSpeedPolicyResult bounded = evaluateMppiSpeedPolicy(config, input);
  EXPECT_FALSE(bounded.reference_speed_rise_limited);
  EXPECT_DOUBLE_EQ(bounded.reference_speed_mps, 1.0);
}

TEST(MppiSpeedPolicyTest, StraightGuideUsesCruiseAndHundredMeterLookahead) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 8.0;
  config.stopping_capability.reaction_latency_s = 0.1;
  allowHighSensorBrakingSpeed(config);
  const std::array<RouteSample3D, 4> route{
      RouteSample3D{.position = {0.0, 0.0, 0.0}},
      RouteSample3D{.position = {40.0, 0.0, 0.0}},
      RouteSample3D{.position = {80.0, 0.0, 0.0}},
      RouteSample3D{.position = {180.0, 0.0, 0.0}}};
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{300.0, 0.0, 18.0};
  input.route = route;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_DOUBLE_EQ(result.reference_speed_mps, 20.0);
  EXPECT_DOUBLE_EQ(result.target_lookahead_m, 100.0);
  EXPECT_DOUBLE_EQ(result.maximum_preview_curvature_1pm, 0.0);
}

TEST(MppiSpeedPolicyTest, UpcomingTurnReducesReferenceSpeedBeforeTurn) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  allowHighSensorBrakingSpeed(config);
  const std::array<RouteSample3D, 4> route{RouteSample3D{.position = {0.0, 0.0, 0.0}},
                                           RouteSample3D{.position = {8.0, 0.0, 0.0}},
                                           RouteSample3D{.position = {8.0, 8.0, 0.0}},
                                           RouteSample3D{.position = {8.0, 40.0, 0.0}}};
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{8.0, 100.0, 18.0};
  input.route = route;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_GT(result.maximum_preview_curvature_1pm, 0.19);
  EXPECT_LT(result.curvature_limit_mps, 14.0);
  EXPECT_LT(result.reference_speed_mps, config.cruise_speed_mps);
}

// r5446: a turn into a climb owes its vertical part to the thrust above hover.
TEST(MppiSpeedPolicyTest, ATurnIntoAClimbIsTakenSlowerThanTheSameTurnInThePlane) {
  MppiSpeedPolicyConfig config;
  allowHighSensorBrakingSpeed(config);
  const auto limit = [&](const Point3& after) {
    const std::array<RouteSample3D, 3> route{RouteSample3D{.position = {0.0, 0.0, 0.0}},
                                             RouteSample3D{.position = {8.0, 0.0, 0.0}},
                                             RouteSample3D{.position = after}};
    MppiSpeedPolicyInput input;
    input.mission_goal = Point3{8.0, 100.0, 18.0};
    input.route = route;
    return evaluateMppiSpeedPolicy(config, input).curvature_limit_mps;
  };
  EXPECT_LT(limit(Point3{8.0, 0.0, 8.0}), limit(Point3{8.0, 8.0, 0.0}));
  // A turn down is flown on less thrust than hover (K127).
  EXPECT_LT(limit(Point3{8.0, 0.0, 8.0}), limit(Point3{8.0, 0.0, -8.0}));
}

TEST(MppiSpeedPolicyTest, RouteConstraintAndGoalApplyIndependentCaps) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  allowHighSensorBrakingSpeed(config);
  MppiSpeedPolicyInput passage_input;
  passage_input.mission_goal = Point3{200.0, 0.0, 18.0};
  passage_input.route_constraint_speed_limit_mps = 10.0;
  const MppiSpeedPolicyResult passage = evaluateMppiSpeedPolicy(config, passage_input);
  EXPECT_DOUBLE_EQ(passage.reference_speed_mps, 10.0);

  MppiSpeedPolicyInput goal_input;
  goal_input.mission_goal = Point3{10.0, 0.0, 0.0};
  const MppiSpeedPolicyResult goal = evaluateMppiSpeedPolicy(config, goal_input);
  EXPECT_LT(goal.goal_limit_mps, 12.0);
  EXPECT_DOUBLE_EQ(goal.reference_speed_mps, goal.goal_limit_mps);
  EXPECT_EQ(goal.active_limiter, MppiSpeedLimiter::kGoal);
}

TEST(MppiSpeedPolicyTest, PureVerticalMissionUsesTheSameGoalBrakingMetric) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  allowHighSensorBrakingSpeed(config);
  MppiSpeedPolicyInput input;
  input.state.z = 10.0F;
  input.mission_goal = Point3{0.0, 0.0, 20.0};

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_LT(result.goal_limit_mps, config.cruise_speed_mps);
  EXPECT_DOUBLE_EQ(result.reference_speed_mps, result.goal_limit_mps);
  EXPECT_EQ(result.active_limiter, MppiSpeedLimiter::kGoal);
}

TEST(MppiSpeedPolicyTest, ContinuousTrackingDoesNotBrakeForMovingGoal) {
  MppiSpeedPolicyConfig config;
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{1.0, 0.0, 18.0};
  input.terminal_goal_limit_enabled = false;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_FALSE(result.terminal_goal_limit_enabled);
  EXPECT_TRUE(std::isinf(result.goal_limit_mps));
  EXPECT_DOUBLE_EQ(result.reference_speed_mps, config.cruise_speed_mps);
  EXPECT_NE(result.active_limiter, MppiSpeedLimiter::kGoal);
}

TEST(MppiSpeedPolicyTest, ContinuationIgnoresItsLocalEndpointDistance) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  allowHighSensorBrakingSpeed(config);
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{300.0, 0.0, 18.0};
  input.route_endpoint_remaining_m = 0.0;
  input.route_endpoint_semantics = RouteEndpointSemantics3D::kContinuation;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_FALSE(result.route_endpoint_stop_required);
  EXPECT_EQ(result.route_endpoint_semantics, RouteEndpointSemantics3D::kContinuation);
  EXPECT_TRUE(std::isinf(result.route_endpoint_limit_mps));
  EXPECT_DOUBLE_EQ(result.reference_speed_mps, config.cruise_speed_mps);
  EXPECT_NE(result.active_limiter, MppiSpeedLimiter::kRouteEndpoint);
}

TEST(MppiSpeedPolicyTest, LocalStopBesideItsEndpointKeepsTheStraightDistanceAllowance) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 8.0;
  config.stopping_capability.reaction_latency_s = 0.1;
  allowHighSensorBrakingSpeed(config);
  // The vehicle projects onto the route's last sample (no station left) while
  // the endpoint itself is still half a metre away.
  std::array<RouteSample3D, 1U> route{};
  route.front().position = Point3{0.5, 0.0, 0.0};
  route.front().station_m = 3.5;
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{300.0, 0.0, 18.0};
  input.route = route;
  input.route_endpoint_remaining_m = 0.0;
  input.route_endpoint_semantics = RouteEndpointSemantics3D::kLocalStop;

  const MppiSpeedPolicyResult beside_endpoint = evaluateMppiSpeedPolicy(config, input);

  EXPECT_GT(beside_endpoint.route_endpoint_limit_mps, 1.0);
  EXPECT_TRUE(beside_endpoint.route_endpoint_stop_required);

  route.front().position = Point3{0.0, 0.0, 0.0};
  const MppiSpeedPolicyResult at_endpoint = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(at_endpoint.route_endpoint_limit_mps, 0.0);
}

TEST(MppiSpeedPolicyTest, LocalStopBrakesAtItsFiniteEndpoint) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 8.0;
  config.stopping_capability.reaction_latency_s = 0.1;
  config.goal_margin_m = 2.0;
  allowHighSensorBrakingSpeed(config);
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{300.0, 0.0, 18.0};
  input.route_endpoint_remaining_m = 6.0;
  input.route_endpoint_semantics = RouteEndpointSemantics3D::kLocalStop;

  const MppiSpeedPolicyResult approaching = evaluateMppiSpeedPolicy(config, input);

  EXPECT_NEAR(approaching.route_endpoint_limit_mps,
              stoppingLimitedSpeed(6.0, 0.0, config.stopping_capability,
                                   config.sensor_braking_contract, 0.0),
              1.0e-9);
  EXPECT_LT(approaching.route_endpoint_limit_mps, 9.03);
  EXPECT_TRUE(approaching.route_endpoint_stop_required);
  EXPECT_EQ(approaching.route_endpoint_semantics, RouteEndpointSemantics3D::kLocalStop);
  EXPECT_DOUBLE_EQ(approaching.reference_speed_mps,
                   approaching.route_endpoint_limit_mps);
  EXPECT_EQ(approaching.active_limiter, MppiSpeedLimiter::kRouteEndpoint);

  input.route_endpoint_remaining_m = 1.0;
  const MppiSpeedPolicyResult near_endpoint = evaluateMppiSpeedPolicy(config, input);
  EXPECT_GT(near_endpoint.route_endpoint_limit_mps, 0.0);
  EXPECT_DOUBLE_EQ(near_endpoint.reference_speed_mps,
                   near_endpoint.route_endpoint_limit_mps);

  input.route_endpoint_remaining_m = 0.0;
  const MppiSpeedPolicyResult at_endpoint = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(at_endpoint.route_endpoint_limit_mps, 0.0);
  EXPECT_DOUBLE_EQ(at_endpoint.reference_speed_mps, 0.0);
}

TEST(MppiSpeedPolicyTest, MissionStopAlsoHonorsItsCertifiedRouteEndpoint) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{300.0, 0.0, 18.0};
  input.route_endpoint_remaining_m = 0.0;
  input.route_endpoint_semantics = RouteEndpointSemantics3D::kMissionStop;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_TRUE(result.route_endpoint_stop_required);
  EXPECT_DOUBLE_EQ(result.route_endpoint_limit_mps, 0.0);
  EXPECT_DOUBLE_EQ(result.reference_speed_mps, 0.0);
  EXPECT_EQ(result.active_limiter, MppiSpeedLimiter::kRouteEndpoint);
}

// A descent stops at the lowest height the route still has to fly, whatever
// the distance along it: a vehicle that ran past the route's corner and came
// down beside the goal kept the distance law's speed while it passed the
// goal's height, and r3294 struck the ground under it.
TEST(MppiSpeedPolicyTest, ADescentStopsAtTheRoutesLowestRemainingHeight) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 8.0;
  config.stopping_capability.guaranteed_vertical_deceleration_mps2 = 1.4;
  allowHighSensorBrakingSpeed(config);
  // Down from 30 m to the goal's height 10 m out, then level into the goal.
  const std::array route{
      RouteSample3D{.position = Point3{0.0, 0.0, 30.0}, .station_m = 0.0},
      RouteSample3D{.position = Point3{10.0, 0.0, 16.0}, .station_m = 17.2},
      RouteSample3D{.position = Point3{20.0, 0.0, 16.0}, .station_m = 27.2},
  };
  MppiSpeedPolicyInput input;
  input.mission_goal = route.back().position;
  input.route = route;
  input.route_endpoint_remaining_m = 20.0;
  input.route_endpoint_semantics = RouteEndpointSemantics3D::kMissionStop;
  input.state.x = 17.0F;
  input.state.z = 19.0F;
  input.state.vx = 1.0F;
  input.state.vz = -4.0F;

  const MppiSpeedPolicyResult descending = evaluateMppiSpeedPolicy(config, input);

  // 0.8 of the vertical guarantee: the descent's deceleration while the
  // plane brakes too; the law aims at the lowest height.
  StoppingCapability vertical = config.stopping_capability;
  vertical.maximum_commanded_horizontal_deceleration_mps2 = 0.8 * 1.4;
  vertical.guaranteed_horizontal_deceleration_mps2 = 0.8 * 1.4;
  vertical.reaction_latency_s += config.reference_tracking_lag_s;
  SensorBrakingContract3D vertical_contract = config.sensor_braking_contract;
  vertical_contract.maximum_horizontal_acceleration_mps2 =
      config.sensor_braking_contract.maximum_vertical_acceleration_mps2;
  const double speed_mps = std::hypot(1.0, 4.0);
  EXPECT_NEAR(descending.route_endpoint_limit_mps,
              stoppingLimitedSpeed(3.0, 0.0, vertical, vertical_contract, 0.0) *
                  speed_mps / 4.0,
              1.0e-6);
  // Under that height a descent is still admitted, the one a quarter of a
  // metre stops: the reference does not fall to nought (r3316).
  input.state.z = 15.8F;
  input.state.vz = -0.6F;
  const MppiSpeedPolicyResult under = evaluateMppiSpeedPolicy(config, input);
  EXPECT_NEAR(under.route_endpoint_limit_mps,
              stoppingLimitedSpeed(0.25, 0.0, vertical, vertical_contract, 0.0) *
                  std::hypot(1.0, 0.6) / 0.6,
              1.0e-6);
  EXPECT_GT(under.route_endpoint_limit_mps, 0.1);
  input.state.z = 19.0F;
  input.state.vz = -4.0F;
  EXPECT_LT(descending.route_endpoint_limit_mps,
            stoppingLimitedSpeed(20.0, 0.0, config.stopping_capability,
                                 config.sensor_braking_contract, 0.0));

  // High over the route's lowest point the descent has room, and the plane's
  // law binds at 0.6 of its deceleration: the thrust is one.
  input.state.x = 0.0F;
  input.state.z = 60.0F;
  input.state.vx = 8.0F;
  input.state.vz = -0.4F;
  const MppiSpeedPolicyResult shared = evaluateMppiSpeedPolicy(config, input);
  input.state.vz = -0.2F;
  const MppiSpeedPolicyResult whole = evaluateMppiSpeedPolicy(config, input);
  EXPECT_LT(shared.route_endpoint_limit_mps, 0.9 * whole.route_endpoint_limit_mps);
  EXPECT_GT(shared.route_endpoint_limit_mps, 0.7 * whole.route_endpoint_limit_mps);

  // Level at the goal's height, its jitter included, the descent law has
  // nothing to brake.
  input.state.z = 16.0F;
  input.state.vz = -0.2F;
  input.state.vx = 4.0F;
  const MppiSpeedPolicyResult level = evaluateMppiSpeedPolicy(config, input);
  EXPECT_GE(level.route_endpoint_limit_mps,
            stoppingLimitedSpeed(20.0, 0.0, config.stopping_capability,
                                 config.sensor_braking_contract, 0.0));
}

TEST(MppiSpeedPolicyTest, TerminalRouteUsesMissionGoalLimitOnly) {
  MppiSpeedPolicyConfig config;
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{100.0, 0.0, 18.0};

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_TRUE(std::isinf(result.route_endpoint_limit_mps));
  EXPECT_NE(result.active_limiter, MppiSpeedLimiter::kRouteEndpoint);
}

TEST(MppiSpeedPolicyTest, ExplicitProfileTracksTenMetersPerSecondAtFixedLookahead) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 10.0;
  config.absolute_speed_limit_mps = 10.0;
  config.maximum_lateral_acceleration_mps2 = 4.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 4.0;
  config.horizon_duration_s = 4.0;
  config.minimum_target_lookahead_m = 30.0;
  config.maximum_target_lookahead_m = 30.0;
  allowHighSensorBrakingSpeed(config);
  const std::array<RouteSample3D, 3> route{RouteSample3D{.position = {0.0, 0.0, 0.0}},
                                           RouteSample3D{.position = {30.0, 0.0, 0.0}},
                                           RouteSample3D{.position = {60.0, 0.0, 0.0}}};
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{300.0, 0.0, 18.0};
  input.route = route;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_TRUE(result.enabled);
  EXPECT_DOUBLE_EQ(result.reference_speed_mps, 10.0);
  EXPECT_DOUBLE_EQ(result.absolute_limit_mps, 10.0);
  EXPECT_DOUBLE_EQ(result.target_lookahead_m, 30.0);
}

TEST(MppiSpeedPolicyTest, RouteConstraintLimitOverridesCruiseSpeed) {
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 10.0;
  config.absolute_speed_limit_mps = 10.0;
  config.stopping_capability.maximum_commanded_horizontal_deceleration_mps2 = 4.0;
  config.minimum_target_lookahead_m = 30.0;
  config.maximum_target_lookahead_m = 30.0;
  allowHighSensorBrakingSpeed(config);
  MppiSpeedPolicyInput input;
  input.mission_goal = Point3{300.0, 0.0, 18.0};
  input.route_constraint_speed_limit_mps = 5.0;

  const MppiSpeedPolicyResult result = evaluateMppiSpeedPolicy(config, input);

  EXPECT_DOUBLE_EQ(result.reference_speed_mps, 5.0);
  EXPECT_DOUBLE_EQ(result.route_constraint_limit_mps, 5.0);
}

TEST(MppiSpeedPolicyTest, AMovingBodyAheadOwesTheStoppingLawAndOneBehindNothing) {
  // Roadmap item 21 (K66): the vehicle flies +x at 3 m/s with the route ahead;
  // a body 4 m ahead bounds the reference to the speed it can stop from before
  // the body's envelope and the clearance, a body walking toward it tighter,
  // one behind it not at all, and one it flies straight over not either.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 20.0;
  config.absolute_speed_limit_mps = 20.0;
  allowHighSensorBrakingSpeed(config);
  config.stopping_capability.reaction_latency_s = 0.1;
  config.moving_body_clearance_m = 0.6;
  std::vector<RouteSample3D> route;
  route.reserve(40);
  for (int index = 0; index < 40; ++index) {
    route.push_back(
        RouteSample3D{.position = {index * 0.5, 0.0, 2.0}, .tangent = {1.0, 0.0, 0.0}});
  }
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.route = route;
  input.state.z = 2.0F;
  input.state.vx = 3.0F;
  const double unbounded = evaluateMppiSpeedPolicy(config, input).reference_speed_mps;

  // The law charges the deceleration a falling reference is followed at.
  StoppingCapability followed = config.stopping_capability;
  followed.maximum_commanded_horizontal_deceleration_mps2 = kBodyLawDecelerationMps2;
  followed.guaranteed_horizontal_deceleration_mps2 = kBodyLawDecelerationMps2;
  const MovingBody3D standing{.centre_map = {4.3, 0.0, 1.85},
                              .radius_m = 0.3,
                              .bottom_m = 1.0,
                              .top_m = 2.7,
                              .age_s = 1.0,
                              .voxels = 14U};
  std::array bodies{standing};
  input.followed_bodies = bodies;
  const MppiSpeedPolicyResult ahead = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(ahead.active_limiter, MppiSpeedLimiter::kMovingBody);
  EXPECT_STREQ(mppiSpeedLimiterName(ahead.active_limiter), "moving_body");
  EXPECT_LT(ahead.moving_body_limit_mps, unbounded);
  EXPECT_NEAR(ahead.nearest_moving_body_m, 4.0, 1.0e-9);
  EXPECT_NEAR(ahead.moving_body_limit_mps,
              stoppingLimitedSpeed(4.0 - 0.6, 0.0, followed,
                                   config.sensor_braking_contract, 0.0),
              1.0e-9);

  bodies[0].velocity_map_mps = {-1.5, 0.0, 0.0};
  const MppiSpeedPolicyResult walking = evaluateMppiSpeedPolicy(config, input);
  EXPECT_LT(walking.moving_body_limit_mps, ahead.moving_body_limit_mps);
  // A warm body not yet seen to move is met as one walking a person's walk at
  // the vehicle (r3465): as tight as the body measured walking 1.5 m/s.
  bodies[0].velocity_map_mps = {};
  bodies[0].warm = true;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).moving_body_limit_mps,
                   walking.moving_body_limit_mps);
  bodies[0].warm = false;
  bodies[0].velocity_map_mps = {-1.5, 0.0, 0.0};
  // Walking away it is met as if it could turn back at once: as tight.
  bodies[0].velocity_map_mps = {1.5, 0.0, 0.0};
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).moving_body_limit_mps,
                   walking.moving_body_limit_mps);

  bodies[0].velocity_map_mps = {};
  bodies[0].centre_map.x = -4.3;
  const MppiSpeedPolicyResult behind = evaluateMppiSpeedPolicy(config, input);
  EXPECT_TRUE(std::isinf(behind.moving_body_limit_mps));
  EXPECT_NE(behind.active_limiter, MppiSpeedLimiter::kMovingBody);

  // Straight over the body's top: the commanded motion does not close on it.
  bodies[0].centre_map.x = 0.0;
  input.state.z = 4.0F;
  const MppiSpeedPolicyResult over = evaluateMppiSpeedPolicy(config, input);
  EXPECT_TRUE(std::isinf(over.moving_body_limit_mps));
  // Two metres before it, 1.3 m over its top: the approach closes on it, and
  // the law bites over the share that does.
  bodies[0].centre_map.x = 2.0;
  const MppiSpeedPolicyResult approach = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(approach.active_limiter, MppiSpeedLimiter::kMovingBody);
  EXPECT_LT(approach.moving_body_limit_mps, unbounded);
  // Walking 1.5 m/s under that approach it takes its way from the horizontal
  // gap alone: the vehicle is left what stops over the height it keeps above
  // the head, not nought.
  bodies[0].velocity_map_mps = {-1.5, 0.0, 0.0};
  const MppiSpeedPolicyResult under = evaluateMppiSpeedPolicy(config, input);
  EXPECT_LT(under.moving_body_limit_mps, approach.moving_body_limit_mps);
  EXPECT_GT(under.moving_body_limit_mps, 0.0);
  // The default clearance is what the encounters' measure charges a vehicle
  // that stands against a body walking at it (0.89 m). 0.8 m over the head of
  // a body that may be under it by then, the vehicle is left nought, where
  // the body's reach and the radius alone left it a speed (r4005: over a head
  // by 0.81 m at 0.75 m/s, the margin -0.08 m).
  input.state.z = 3.5F;
  bodies[0].centre_map.x = 1.0;
  EXPECT_GT(evaluateMppiSpeedPolicy(config, input).moving_body_limit_mps, 0.0);
  config.moving_body_clearance_m = MppiSpeedPolicyConfig{}.moving_body_clearance_m;
  EXPECT_DOUBLE_EQ(config.moving_body_clearance_m, 0.9);
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).moving_body_limit_mps, 0.0);
  config.moving_body_clearance_m = 0.6;
  input.state.z = 4.0F;
  bodies[0].centre_map.x = 2.0;
  // A route that climbs before it, at its own height, owes it nothing (r3545).
  std::vector<RouteSample3D> climb;
  climb.reserve(10);
  for (int index = 0; index < 10; ++index) {
    climb.push_back(RouteSample3D{.position = {0.0, 0.0, 2.0 + index * 0.5},
                                  .tangent = {0.0, 0.0, 1.0}});
  }
  input.state.z = 2.0F;
  input.route = climb;
  EXPECT_TRUE(std::isinf(evaluateMppiSpeedPolicy(config, input).moving_body_limit_mps));
  // A route that leads away from it owes it nothing, the vehicle still flying
  // at it and the body unseen or not (r3560).
  std::vector<RouteSample3D> back;
  back.reserve(10);
  for (int index = 0; index < 10; ++index) {
    back.push_back(RouteSample3D{.position = {-index * 0.5, 0.0, 2.0},
                                 .tangent = {-1.0, 0.0, 0.0}});
  }
  input.route = back;
  EXPECT_TRUE(std::isinf(evaluateMppiSpeedPolicy(config, input).moving_body_limit_mps));
  bodies[0].unseen_s = 1.0;
  EXPECT_TRUE(std::isinf(evaluateMppiSpeedPolicy(config, input).moving_body_limit_mps));
  bodies[0].unseen_s = 0.0;
  input.state.z = 4.0F;
  input.route = route;
  // Unseen for a second it may stand anywhere within its walk: straight over
  bodies[0].centre_map.x = 0.0;
  bodies[0].unseen_s = 1.0;
  // where it was last seen, the law is owed to the worst place ahead on the
  // floor: more than what stops within the height kept over it (it walks the
  // floor, r3584), no more than the stop before a body 1.5 m ahead.
  const MppiSpeedPolicyResult unseen = evaluateMppiSpeedPolicy(config, input);
  EXPECT_EQ(unseen.active_limiter, MppiSpeedLimiter::kMovingBody);
  EXPECT_GT(unseen.moving_body_limit_mps,
            stoppingLimitedSpeed(1.3 - 0.6, 0.0, followed,
                                 config.sensor_braking_contract, 0.0));
  const double ahead_m = std::hypot(1.5, 1.3);
  EXPECT_LE(unseen.moving_body_limit_mps,
            stoppingLimitedSpeed(ahead_m - 0.6, 0.0, followed,
                                 config.sensor_braking_contract, 0.0) *
                    ahead_m / 1.5 +
                1.0e-9);
  // Within the law's clearance of its height nothing is left.
  input.state.z = 3.2F;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).moving_body_limit_mps, 0.0);
}

TEST(MppiSpeedPolicyTest, TheOpenSkysPromiseStandsOnlyOnATickWhoseFrameSawTheSkyOpen) {
  // Specification K75 and K88: under a roof the contract's range is the
  // voxel's 14 m; under a sky the frame saw open, the lidar's 35 m for the
  // obstacles of the open sky. A sensor with no such promise keeps its range.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 15.0;
  config.absolute_speed_limit_mps = 15.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 14.0;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.3;
  config.sensor_braking_contract.physical_margin_m = 3.0;
  config.open_sky_detection_range_m = 35.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 2.0F;

  const MppiSpeedPolicyResult roofed = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(roofed.sensor_measured_range_m, 14.0);

  input.sky_open = true;
  const MppiSpeedPolicyResult open = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(open.sensor_measured_range_m, 35.0);
  EXPECT_GT(open.sensor_braking_limit_mps, roofed.sensor_braking_limit_mps + 3.0);

  input.sky_open = false;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps,
                   roofed.sensor_braking_limit_mps);

  config.open_sky_detection_range_m = 0.0;
  input.sky_open = true;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_measured_range_m,
                   14.0);
}

TEST(MppiSpeedPolicyTest, ALateRenewalPromiseIsLatencyAndPastItsLimitRest) {
  // Specification K89: the promise the planner measured for its next horizon
  // is reaction latency over its floor of 0.2 s, and no speed past 1.0 s.
  MppiSpeedPolicyConfig config;
  config.cruise_speed_mps = 15.0;
  config.absolute_speed_limit_mps = 15.0;
  config.sensor_braking_contract.guaranteed_detection_range_m = 14.0;
  config.sensor_braking_contract.maximum_evidence_age_s = 0.3;
  config.sensor_braking_contract.physical_margin_m = 3.0;
  MppiSpeedPolicyInput input;
  input.terminal_goal_limit_enabled = false;
  input.state.vx = 2.0F;
  const double unmeasured =
      evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps;

  // The ticks at their rate: the floor, and nothing is charged.
  input.renewal_promise_s = 0.2;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps,
                   unmeasured);
  // The ticks twice as slow as the floor carries: the contract's speed for
  // a reaction 0.2 s later, to the digit.
  MppiSpeedPolicyConfig charged = config;
  charged.stopping_capability.reaction_latency_s += 0.2;
  const double charged_limit =
      evaluateMppiSpeedPolicy(charged, input).sensor_braking_limit_mps;
  input.renewal_promise_s = 0.4;
  const MppiSpeedPolicyResult late = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(late.sensor_braking_limit_mps, charged_limit);
  EXPECT_LT(late.sensor_braking_limit_mps, unmeasured - 0.3);
  EXPECT_DOUBLE_EQ(late.renewal_promise_s, 0.4);
  // Past the limit the vehicle rests.
  input.renewal_promise_s = 1.2;
  const MppiSpeedPolicyResult rest = evaluateMppiSpeedPolicy(config, input);
  EXPECT_DOUBLE_EQ(rest.sensor_braking_limit_mps, 0.0);
  EXPECT_DOUBLE_EQ(rest.reference_speed_mps, 0.0);
  // The ticks return, and the speed with them: nothing remembers the slow.
  input.renewal_promise_s = 0.2;
  EXPECT_DOUBLE_EQ(evaluateMppiSpeedPolicy(config, input).sensor_braking_limit_mps,
                   unmeasured);
}

} // namespace
} // namespace drone_city_nav

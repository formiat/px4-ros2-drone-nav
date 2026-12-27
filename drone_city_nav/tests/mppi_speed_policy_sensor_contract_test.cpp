#include "drone_city_nav/mppi_speed_policy.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

// The sensor's braking contract and what the forward frame grants of it
// (specification K9, K15, F13, K46): the tests of mppi_speed_policy_test.cpp
// on that theme, parted from it by the size contract.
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

} // namespace
} // namespace drone_city_nav

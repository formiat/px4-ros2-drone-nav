#include "drone_city_nav/dead_reckoning_landing.hpp"

#include <gtest/gtest.h>

#include <numbers>
#include <optional>

namespace drone_city_nav {

constexpr std::int64_t kSecondNs{1'000'000'000};

TEST(DeadReckoningLanding, LandsOnceTheSourceHasDeadReckonedThreeSeconds) {
  DeadReckoningLanding landing;
  EXPECT_FALSE(landing.due(100 * kSecondNs));

  landing.observe(10 * kSecondNs, false);
  EXPECT_FALSE(landing.due(100 * kSecondNs));

  EXPECT_FALSE(landing.active());
  landing.observe(20 * kSecondNs, true);
  // Active from the first dead-reckoned pose: the level hold and its reflex
  // begin there, the descent three seconds on (r1367).
  EXPECT_TRUE(landing.active());
  landing.observe(21 * kSecondNs, true);
  EXPECT_FALSE(landing.due(22 * kSecondNs + kSecondNs / 2));
  EXPECT_TRUE(landing.due(23 * kSecondNs));
  landing.observe(24 * kSecondNs, false);
  EXPECT_FALSE(landing.active());
}

TEST(DeadReckoningLanding, ASourceThatSeesAgainTakesTheFlightBack) {
  DeadReckoningLanding landing;
  landing.observe(20 * kSecondNs, true);
  ASSERT_TRUE(landing.due(24 * kSecondNs));

  landing.observe(24 * kSecondNs, false);
  EXPECT_FALSE(landing.due(30 * kSecondNs));

  // The next outage is counted from its own start.
  landing.observe(40 * kSecondNs, true);
  EXPECT_FALSE(landing.due(41 * kSecondNs));
  EXPECT_TRUE(landing.due(43 * kSecondNs));
}

TEST(DeadReckoningLanding, ASilentSourceIsStillDeadReckoning) {
  DeadReckoningLanding landing;
  landing.observe(20 * kSecondNs, true);
  EXPECT_TRUE(landing.due(500 * kSecondNs));
}

TEST(DeadReckoningLanding, ASourceHeardOnceAndSilentIsDeadReckoning) {
  // Specification K90, r4196: the lidar's estimator hung, nothing declared
  // dead reckoning, and the planner flew on until the autopilot landed blind.
  DeadReckoningLanding landing;
  // A source never heard is no source: nothing is owed to its silence.
  landing.observeSilence(10 * kSecondNs);
  EXPECT_FALSE(landing.active());
  EXPECT_FALSE(landing.silent());
  landing.observe(10 * kSecondNs, false);
  landing.observeSilence(10 * kSecondNs + kSecondNs / 2);
  EXPECT_FALSE(landing.silent());
  // Past half a second no plan is flown, and three seconds on the descent.
  landing.observeSilence(10 * kSecondNs + 600'000'000);
  EXPECT_TRUE(landing.silent());
  EXPECT_TRUE(landing.active());
  EXPECT_FALSE(landing.due(13 * kSecondNs));
  EXPECT_TRUE(landing.due(13 * kSecondNs + 600'000'000));
  // The source speaks again, sound: the flight is taken back, nothing kept.
  landing.observe(14 * kSecondNs, false);
  landing.observeSilence(14 * kSecondNs + kSecondNs / 10);
  EXPECT_FALSE(landing.silent());
  EXPECT_FALSE(landing.active());
  EXPECT_FALSE(landing.due(20 * kSecondNs));
}

TEST(DeadReckoningLanding, DeadReckoningInTheDarkFliesNoPlan) {
  DeadReckoningLanding landing;
  // Blind frames before dead reckoning: the plan is flown.
  landing.observeSensorShare(19 * kSecondNs, 0.31);
  EXPECT_FALSE(landing.blind(19 * kSecondNs));
  landing.observe(20 * kSecondNs, true);
  landing.observeSensorShare(20 * kSecondNs, 0.31);
  EXPECT_TRUE(landing.blind(20 * kSecondNs));
  // A frame that sees, while the estimator still has no features.
  landing.observeSensorShare(21 * kSecondNs, 0.99);
  EXPECT_FALSE(landing.blind(21 * kSecondNs));
  // A blind frame more than a second old says nothing.
  landing.observeSensorShare(22 * kSecondNs, 0.31);
  EXPECT_TRUE(landing.blind(23 * kSecondNs));
  EXPECT_FALSE(landing.blind(23 * kSecondNs + 1));
  // The source sees again.
  landing.observeSensorShare(24 * kSecondNs, 0.31);
  landing.observe(24 * kSecondNs, false);
  EXPECT_FALSE(landing.blind(24 * kSecondNs));
}

TEST(BlindDescentReflex, ASurfaceOnTheLeftSendsTheVehicleRight) {
  BlindDescentReflex reflex;
  const Point2 velocity = reflex.observe(TofRingRanges{.front_m = 2.5,
                                                       .back_m = std::nullopt,
                                                       .left_m = 0.8,
                                                       .right_m = 2.0,
                                                       .down_m = std::nullopt},
                                         0, 0.0);
  EXPECT_NEAR(velocity.x, 0.0, 1.0e-9);
  EXPECT_NEAR(velocity.y, 0.3, 1.0e-9);
}

TEST(BlindDescentReflex, TheVelocityFollowsTheHeading) {
  BlindDescentReflex reflex;
  const Point2 velocity = reflex.observe(TofRingRanges{.front_m = 0.9,
                                                       .back_m = 2.5,
                                                       .left_m = 2.5,
                                                       .right_m = 2.5,
                                                       .down_m = std::nullopt},
                                         0, 0.5 * std::numbers::pi);
  // Backward in the body is south when the vehicle faces east.
  EXPECT_NEAR(velocity.x, 0.0, 1.0e-9);
  EXPECT_NEAR(velocity.y, -0.3, 1.0e-9);
}

TEST(BlindDescentReflex, FacingSurfacesCancelAndFarOnesCount) {
  BlindDescentReflex reflex;
  const Point2 both = reflex.observe(TofRingRanges{.front_m = 2.5,
                                                   .back_m = 2.5,
                                                   .left_m = 0.7,
                                                   .right_m = 0.9,
                                                   .down_m = std::nullopt},
                                     0, 1.0);
  EXPECT_NEAR(both.x, 0.0, 1.0e-9);
  EXPECT_NEAR(both.y, 0.0, 1.0e-9);
  const Point2 none = reflex.observe(TofRingRanges{.front_m = 1.3,
                                                   .back_m = std::nullopt,
                                                   .left_m = 2.8,
                                                   .right_m = 2.8,
                                                   .down_m = std::nullopt},
                                     kSecondNs, 1.0);
  EXPECT_NEAR(none.x, 0.0, 1.0e-9);
  EXPECT_NEAR(none.y, 0.0, 1.0e-9);
}

// Specification K19: within half a metre of the floor the down unit reads the
// push stops, whatever a lateral unit says (a sloped floor closes its range
// by the descent alone, r1267, r1268); higher up it resumes afresh.
TEST(BlindDescentReflex, NoPushOverANearFloor) {
  BlindDescentReflex reflex;
  TofRingRanges ranges{
      .front_m = 0.8, .back_m = 2.5, .left_m = 2.5, .right_m = 2.5, .down_m = 0.5};
  const Point2 near_floor = reflex.observe(ranges, 0, 0.0);
  EXPECT_NEAR(near_floor.x, 0.0, 1.0e-9);
  EXPECT_NEAR(near_floor.y, 0.0, 1.0e-9);
  ranges.down_m = 2.0;
  EXPECT_NEAR(reflex.observe(ranges, kSecondNs, 0.0).x, -0.3, 1.0e-9);
}

// Specification K19: the push is closed on the range the unit reads. A range
// that does not open (the drift of the estimate the autopilot's velocity loop
// runs on, r1237 to r1240) raises the push by a metre per second for each
// metre of lag; one that opens as asked keeps it at 0.3 m/s; one that opens
// faster lowers it and never pulls toward the surface; the push is bounded.
TEST(BlindDescentReflex, ThePushFollowsTheRangeItReads) {
  BlindDescentReflex still;
  const TofRingRanges left_near{.front_m = 2.5,
                                .back_m = 2.5,
                                .left_m = 0.8,
                                .right_m = 2.5,
                                .down_m = std::nullopt};
  EXPECT_NEAR(still.observe(left_near, 0, 0.0).y, 0.3, 1.0e-9);
  EXPECT_NEAR(still.observe(left_near, kSecondNs, 0.0).y, 0.6, 1.0e-9);
  EXPECT_NEAR(still.observe(left_near, 5 * kSecondNs, 0.0).y, 1.0, 1.0e-9);

  BlindDescentReflex opening;
  EXPECT_NEAR(opening.observe(left_near, 0, 0.0).y, 0.3, 1.0e-9);
  TofRingRanges opened = left_near;
  opened.left_m = 1.1;
  EXPECT_NEAR(opening.observe(opened, kSecondNs, 0.0).y, 0.3, 1.0e-9);
  opened.left_m = 1.19;
  EXPECT_NEAR(opening.observe(opened, kSecondNs + kSecondNs / 10, 0.0).y, 0.24, 1.0e-9);

  BlindDescentReflex fast;
  EXPECT_NEAR(fast.observe(left_near, 0, 0.0).y, 0.3, 1.0e-9);
  opened.left_m = 1.19;
  EXPECT_NEAR(fast.observe(opened, kSecondNs / 2, 0.0).y, 0.06, 1.0e-9);
  opened.left_m = 1.15;
  fast.reset();
  // After a reset the push begins afresh from the range read.
  EXPECT_NEAR(fast.observe(opened, 3 * kSecondNs, 0.0).y, 0.3, 1.0e-9);
}

namespace {

constexpr std::int64_t kTickNs{kSecondNs / 50};
constexpr double kDegree{std::numbers::pi / 180.0};

// The descent of a landing to its touch, a second at 0.5 m/s, level; the
// stamp of the last descending tick comes back.
std::int64_t descend(LandingStanding& landing) {
  std::int64_t stamp_ns = 0;
  for (; stamp_ns <= kSecondNs; stamp_ns += kTickNs) {
    EXPECT_FALSE(landing.observe(stamp_ns, -0.5, 0.0));
  }
  return stamp_ns - kTickNs;
}

} // namespace

// Specification K30: a level floor is read as it was, 0.2 s after the
// descent stopped, and the standing is not given back.
TEST(LandingStanding, ALevelFloorStandsAFifthOfASecondAfterTheDescentStopped) {
  LandingStanding landing;
  const std::int64_t touch_ns = descend(landing);
  EXPECT_FALSE(landing.observe(touch_ns + kSecondNs / 5, -0.05, 0.2 * kDegree));
  EXPECT_FALSE(landing.standing());
  EXPECT_TRUE(
      landing.observe(touch_ns + kSecondNs / 5 + kTickNs, -0.05, 0.4 * kDegree));
  EXPECT_TRUE(landing.standing());
  // The estimate's altitude creeps under a vehicle on the ground.
  EXPECT_TRUE(landing.observe(touch_ns + kSecondNs, -0.4, 0.0));
}

// A descent that has not flowed yet is not a vehicle on the ground.
TEST(LandingStanding, ADescentThatHasNotFlowedDoesNotStand) {
  LandingStanding landing;
  for (std::int64_t stamp_ns = 0; stamp_ns <= 3 * kSecondNs; stamp_ns += kTickNs) {
    EXPECT_FALSE(landing.observe(stamp_ns, -0.1, 0.0));
  }
}

// Specification K105, r4935: the body turns onto the ramp's 13.4 deg with its
// centre descending under K30's number (and a degree past it, as r4924 did);
// it stands 0.2 s after the turn ended, not 0.2 s after the touch.
TEST(LandingStanding, ABodyTurningOntoASlopeIsNotStanding) {
  LandingStanding landing;
  const std::int64_t touch_ns = descend(landing);
  std::int64_t stamp_ns = touch_ns;
  for (const double pitch_deg : {1.6, 3.2, 5.0, 6.9, 9.0, 11.2, 13.0, 14.4}) {
    stamp_ns += kSecondNs / 20;
    EXPECT_FALSE(landing.observe(stamp_ns, -0.12, pitch_deg * kDegree));
  }
  const std::int64_t flat_ns = stamp_ns;
  ASSERT_EQ(flat_ns - touch_ns, 2 * kSecondNs / 5);
  EXPECT_FALSE(landing.observe(flat_ns + kSecondNs / 5, -0.02, 13.5 * kDegree));
  EXPECT_TRUE(
      landing.observe(flat_ns + kSecondNs / 5 + kTickNs, -0.02, 13.5 * kDegree));
}

// The wait is bounded: a body that goes on turning stands 0.2 s after the
// half second the turning counts for (r3271: 2 s with the descent's thrust
// turned the vehicle over).
TEST(LandingStanding, ABodyThatGoesOnTurningStandsWithinSevenTenthsOfASecond) {
  LandingStanding landing;
  const std::int64_t touch_ns = descend(landing);
  double tilt_rad = 0.0;
  std::int64_t stood_ns = 0;
  for (std::int64_t stamp_ns = touch_ns + kTickNs; stamp_ns <= touch_ns + 2 * kSecondNs;
       stamp_ns += kTickNs) {
    tilt_rad += 1.2 * kDegree;
    if (landing.observe(stamp_ns, -0.05, tilt_rad)) {
      stood_ns = stamp_ns;
      break;
    }
  }
  EXPECT_GT(stood_ns - touch_ns, kSecondNs / 2);
  EXPECT_LE(stood_ns - touch_ns, 7 * kSecondNs / 10 + 2 * kTickNs);
}

} // namespace drone_city_nav

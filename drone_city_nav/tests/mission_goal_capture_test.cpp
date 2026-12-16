#include "drone_city_nav/mission_goal_capture.hpp"

#include <gtest/gtest.h>

namespace drone_city_nav {
namespace {

TEST(MissionGoalCaptureLatchTest, RequiresExactTerminalRoute) {
  MissionGoalCaptureLatch latch;
  mppi::State state;
  state.x = 9.0F;
  state.y = 10.0F;
  state.z = 18.0F;

  const MissionGoalCaptureResult result = latch.update(MissionGoalCaptureObservation{
      .mission_goal = Point3{10.0, 10.0, 18.0},
      .state = state,
      .terminal_route_available = false,
  });

  EXPECT_FALSE(result.latched);
}

TEST(MissionGoalCaptureLatchTest, LatchesOnlyWhenRestingInsideTheCaptureRadius) {
  MissionGoalCaptureLatch latch;
  mppi::State state;
  state.x = 7.5F;
  state.y = 10.0F;
  state.z = 18.0F;
  // At rest but outside the capture radius: the mission has not accepted it.
  EXPECT_FALSE(latch
                   .update(MissionGoalCaptureObservation{
                       .mission_goal = Point3{10.0, 10.0, 18.0},
                       .state = state,
                       .terminal_route_available = true,
                   })
                   .latched);

  // Inside the capture radius but still moving: no stationary hold could be
  // certified there yet.
  state.x = 9.0F;
  state.vx = 1.0F;
  const MissionGoalCaptureResult moving = latch.update(MissionGoalCaptureObservation{
      .mission_goal = Point3{10.0, 10.0, 18.0},
      .state = state,
      .terminal_route_available = true,
  });
  EXPECT_FALSE(moving.latched);
  EXPECT_NEAR(moving.speed_mps, 1.0, 1.0e-6);

  // Resting one metre from the goal the vehicle may still be approaching:
  // no capture yet.
  state.vx = 0.1F;
  const MissionGoalCaptureResult resting = latch.update(MissionGoalCaptureObservation{
      .mission_goal = Point3{10.0, 10.0, 18.0},
      .state = state,
      .terminal_route_available = true,
      .stamp_ns = 1'000'000'000,
  });
  EXPECT_FALSE(resting.latched);
  EXPECT_NEAR(resting.distance_m, 1.0, 1.0e-6);

  // Resting there for three seconds without getting closer is a capture:
  // the hold pins this rest position, the vehicle never has to creep onto
  // the exact coordinate.
  const MissionGoalCaptureResult settled = latch.update(MissionGoalCaptureObservation{
      .mission_goal = Point3{10.0, 10.0, 18.0},
      .state = state,
      .terminal_route_available = true,
      .stamp_ns = 4'000'000'000,
  });
  EXPECT_TRUE(settled.newly_latched);
}

TEST(MissionGoalCaptureLatchTest, LatchesAtOnceWhereTheApproachEnds) {
  MissionGoalCaptureLatch latch;
  mppi::State state;
  state.x = 9.5F;
  state.y = 10.0F;
  state.z = 18.0F;
  state.vx = 0.1F;
  EXPECT_TRUE(latch
                  .update(MissionGoalCaptureObservation{
                      .mission_goal = Point3{10.0, 10.0, 18.0},
                      .state = state,
                      .terminal_route_available = true,
                      .stamp_ns = 1'000'000'000,
                  })
                  .newly_latched);
}

TEST(MissionGoalCaptureLatchTest, AVehiclePastItsGoalIsCapturedWhereItRests) {
  // Past the goal at 2 m/s, 0.3 m from it at the nearest, and at rest 1.1 m
  // beyond: the approach ended at the goal (r3357).
  MissionGoalCaptureLatch latch;
  mppi::State state;
  state.y = 10.0F;
  state.z = 18.0F;
  const auto at = [&](MissionGoalCaptureLatch& goal, const float x, const float vx,
                      const bool leg_follows) {
    state.x = x;
    state.vx = vx;
    return goal
        .update(MissionGoalCaptureObservation{
            .mission_goal = Point3{10.0, 10.0, 18.0},
            .state = state,
            .terminal_route_available = true,
            .leg_follows = leg_follows,
            .stamp_ns = 1'000'000'000,
        })
        .latched;
  };
  EXPECT_FALSE(at(latch, 9.7F, 2.0F, true));
  EXPECT_FALSE(at(latch, 10.6F, 1.0F, true));
  EXPECT_TRUE(at(latch, 11.1F, 0.1F, true));
  // The mission's last goal is landed on where the vehicle is captured: there
  // the same vehicle is captured only back within the approach's end (r3368).
  MissionGoalCaptureLatch last;
  EXPECT_FALSE(at(last, 9.7F, 2.0F, false));
  EXPECT_FALSE(at(last, 11.1F, 0.1F, false));
  EXPECT_TRUE(at(last, 10.6F, 0.1F, false));
  // Past the goal 0.9 m beside it, never nearer, and at rest 1 m beyond
  // (r3363).
  MissionGoalCaptureLatch beside;
  state.y = 10.9F;
  state.x = 10.0F;
  state.vx = 1.0F;
  const auto beside_at = [&] {
    return beside
        .update(MissionGoalCaptureObservation{
            .mission_goal = Point3{10.0, 10.0, 18.0},
            .state = state,
            .terminal_route_available = true,
            .leg_follows = true,
            .stamp_ns = 1'000'000'000,
        })
        .latched;
  };
  EXPECT_FALSE(beside_at());
  state.x = 10.5F;
  EXPECT_FALSE(beside_at());
  state.vx = 0.1F;
  EXPECT_TRUE(beside_at());
  state.y = 10.0F;
  // One that never came near and rests as far short is still approaching.
  MissionGoalCaptureLatch short_of_it;
  state.x = 8.9F;
  state.vx = 0.1F;
  EXPECT_FALSE(short_of_it
                   .update(MissionGoalCaptureObservation{
                       .mission_goal = Point3{10.0, 10.0, 18.0},
                       .state = state,
                       .terminal_route_available = true,
                       .stamp_ns = 1'000'000'000,
                   })
                   .latched);
}

TEST(MissionGoalCaptureLatchTest, ACrawlTowardTheGoalIsNoCapture) {
  // The clearance laws slow the vehicle below the rest tolerance inside the
  // radius; while it still closes on the goal the approach goes on (r772).
  MissionGoalCaptureLatch latch;
  mppi::State state;
  state.y = 10.0F;
  state.z = 18.0F;
  state.vx = 0.2F;
  const auto at = [&](const float x, const std::int64_t stamp_ns) {
    state.x = x;
    return latch
        .update(MissionGoalCaptureObservation{
            .mission_goal = Point3{10.0, 10.0, 18.0},
            .state = state,
            .terminal_route_available = true,
            .stamp_ns = stamp_ns,
        })
        .latched;
  };
  EXPECT_FALSE(at(8.1F, 0));
  EXPECT_FALSE(at(8.4F, 2'000'000'000));
  EXPECT_FALSE(at(8.7F, 4'000'000'000));
  EXPECT_FALSE(at(8.7F, 6'000'000'000));
  EXPECT_TRUE(at(8.7F, 7'000'000'000));
}

TEST(MissionGoalCaptureLatchTest, ReleasesAfterLeavingTheCaptureRadius) {
  // A latched planner holds and flies no route. A vehicle that drifted out of
  // the capture radius cannot be acknowledged there, so the latch releases
  // and the route takes it back inside; resting inside latches it again.
  MissionGoalCaptureLatch latch;
  mppi::State state;
  state.x = 10.0F;
  state.y = 10.0F;
  state.z = 18.0F;
  ASSERT_TRUE(latch
                  .update(MissionGoalCaptureObservation{
                      .mission_goal = Point3{10.0, 10.0, 18.0},
                      .state = state,
                      .terminal_route_available = true,
                  })
                  .newly_latched);

  // Still inside the radius: the latch holds, moving or not.
  state.x = 11.5F;
  state.vx = 0.5F;
  const MissionGoalCaptureResult inside = latch.update(MissionGoalCaptureObservation{
      .mission_goal = Point3{10.0, 10.0, 18.0},
      .state = state,
      .terminal_route_available = false,
  });
  EXPECT_TRUE(inside.latched);
  EXPECT_FALSE(inside.newly_latched);

  state.x = 12.1F;
  state.vx = 0.0F;
  const MissionGoalCaptureResult outside = latch.update(MissionGoalCaptureObservation{
      .mission_goal = Point3{10.0, 10.0, 18.0},
      .state = state,
      .terminal_route_available = false,
  });
  EXPECT_FALSE(outside.latched);
  EXPECT_FALSE(outside.newly_latched);
  EXPECT_FALSE(latch.latchedFor(Point3{10.0, 10.0, 18.0}));

  // Back inside but moving: not yet.
  state.x = 10.5F;
  state.vx = 1.0F;
  EXPECT_FALSE(latch
                   .update(MissionGoalCaptureObservation{
                       .mission_goal = Point3{10.0, 10.0, 18.0},
                       .state = state,
                       .terminal_route_available = true,
                   })
                   .latched);

  state.vx = 0.0F;
  const MissionGoalCaptureResult relatched = latch.update(MissionGoalCaptureObservation{
      .mission_goal = Point3{10.0, 10.0, 18.0},
      .state = state,
      .terminal_route_available = true,
  });
  EXPECT_TRUE(relatched.latched);
  EXPECT_TRUE(relatched.newly_latched);
  EXPECT_TRUE(latch.latchedFor(Point3{10.0, 10.0, 18.0}));
}

TEST(MissionGoalCaptureLatchTest, NewMissionResetsLatch) {
  MissionGoalCaptureLatch latch;
  mppi::State state;
  state.x = 10.0F;
  state.y = 10.0F;
  state.z = 18.0F;
  ASSERT_TRUE(latch
                  .update(MissionGoalCaptureObservation{
                      .mission_goal = Point3{10.0, 10.0, 18.0},
                      .state = state,
                      .terminal_route_available = true,
                  })
                  .latched);

  const MissionGoalCaptureResult result = latch.update(MissionGoalCaptureObservation{
      .mission_goal = Point3{30.0, 30.0, 18.0},
      .state = state,
      .terminal_route_available = true,
  });

  EXPECT_FALSE(result.latched);
}

// The hold at a captured goal finishes the turn the arrival began (r5318: an
// inspection's frames looked 20 to 47 degrees past their surface, the heading
// kept where the capture found it).
TEST(MissionGoalCaptureLatchTest,
     ACapturedGoalKeepsTheHeadingTheGazeNamedOnTheWayToIt) {
  MissionGoalCaptureLatch latch;
  const Point3 goal{10.0, 10.0, 18.0};
  mppi::State away;
  away.x = 4.0F;
  away.y = 10.0F;
  away.z = 18.0F;
  away.vx = 1.0F;
  mppi::State resting;
  resting.x = 10.0F;
  resting.y = 10.0F;
  resting.z = 18.0F;

  // The first observation of a goal carries what the gaze named on the way to
  // the goal before.
  EXPECT_FALSE(
      latch
          .update(MissionGoalCaptureObservation{.mission_goal = goal,
                                                .state = away,
                                                .terminal_route_available = true,
                                                .gaze_heading_rad = 0.5F})
          .arrival_heading_rad.has_value());
  EXPECT_FALSE(
      latch
          .update(MissionGoalCaptureObservation{.mission_goal = goal,
                                                .state = away,
                                                .terminal_route_available = true,
                                                .gaze_heading_rad = 1.6F})
          .arrival_heading_rad.has_value());
  // Captured by a tick that planned nothing, and held on.
  for (int tick = 0; tick < 2; ++tick) {
    const MissionGoalCaptureResult captured =
        latch.update(MissionGoalCaptureObservation{
            .mission_goal = goal, .state = resting, .terminal_route_available = true});
    ASSERT_TRUE(captured.latched);
    EXPECT_FLOAT_EQ(captured.arrival_heading_rad.value_or(0.0F), 1.6F);
  }

  // A goal captured where the vehicle already rests was not flown to: the
  // hold keeps the heading the vehicle has.
  const MissionGoalCaptureResult next = latch.update(
      MissionGoalCaptureObservation{.mission_goal = Point3{10.2, 10.0, 18.0},
                                    .state = resting,
                                    .terminal_route_available = true,
                                    .gaze_heading_rad = 2.0F});
  ASSERT_TRUE(next.latched);
  EXPECT_FALSE(next.arrival_heading_rad.has_value());
}

// r5371: a goal 1.9 m off captured three seconds after it was given, the
// vehicle still facing the wall its route led away from.
TEST(MissionGoalCaptureLatchTest, AVehicleTurningWhereItStandsHasNotEndedItsApproach) {
  MissionGoalCaptureLatch latch;
  const auto at = [&](const float yaw_rate, const std::int64_t stamp_ns) {
    return latch
        .update(MissionGoalCaptureObservation{
            .mission_goal = Point3{1.9, 0.0, 5.0},
            .state = mppi::State{.z = 5.0F, .yaw_rate = yaw_rate},
            .terminal_route_available = true,
            .stamp_ns = stamp_ns,
        })
        .latched;
  };
  EXPECT_FALSE(at(0.0F, 1'000'000'000));
  EXPECT_FALSE(at(-0.8F, 2'000'000'000));
  EXPECT_FALSE(at(-0.8F, 5'000'000'000));
  // The turn done, three seconds of rest count from here.
  EXPECT_FALSE(at(0.1F, 5'500'000'000));
  EXPECT_FALSE(at(0.0F, 8'400'000'000));
  EXPECT_TRUE(at(0.0F, 8'500'000'000));
}

TEST(MissionGoalCaptureLatchTest, RequiresThreeDimensionalCapture) {
  MissionGoalCaptureLatch latch;
  mppi::State state;
  state.x = 10.0F;
  state.y = 10.0F;
  state.z = 21.0F;
  EXPECT_FALSE(latch
                   .update(MissionGoalCaptureObservation{
                       .mission_goal = Point3{10.0, 10.0, 18.0},
                       .state = state,
                       .terminal_route_available = true,
                   })
                   .latched);
  EXPECT_FALSE(latch.latchedFor(Point3{10.0, 10.0, 18.0}));
}

} // namespace
} // namespace drone_city_nav

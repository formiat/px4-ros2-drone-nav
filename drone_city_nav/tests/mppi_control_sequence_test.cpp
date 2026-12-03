#include "drone_city_nav/mppi/mppi_control_sequence.hpp"
#include "drone_city_nav/mppi/mppi_finite_horizon.hpp"
#include "drone_city_nav/mppi/mppi_reference.hpp"
#include "drone_city_nav/mppi/mppi_route_projection.hpp"
#include "drone_city_nav/mppi/mppi_separation_acquisition.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
#include <vector>

namespace drone_city_nav::mppi {
namespace {

TEST(MppiControlSequenceTest, UploadsInteriorEsdfDirtyRegion) {
  BenchmarkConfig config;
  config.rollouts = 64U;
  config.steps = 8U;
  MppiCudaEngine engine{config};
  const EsdfGrid grid{
      .width = 161,
      .height = 161,
      .resolution_m = 0.25F,
      .depth = 121,
  };
  std::vector<float> esdf(static_cast<std::size_t>(grid.width) *
                              static_cast<std::size_t>(grid.height) *
                              static_cast<std::size_t>(grid.depth),
                          20.0F);

  ASSERT_TRUE(engine.updateEsdf(EsdfSnapshot{grid, esdf, 1U}).accepted);
  esdf[(60U * static_cast<std::size_t>(grid.height) + 80U) *
           static_cast<std::size_t>(grid.width) +
       80U] = 0.0F;
  const std::array dirty_regions{EsdfDirtyRegion{
      .minimum_x = 80,
      .minimum_y = 80,
      .minimum_z = 60,
      .maximum_x_exclusive = 81,
      .maximum_y_exclusive = 81,
      .maximum_z_exclusive = 61,
  }};

  const EsdfUploadResult patched =
      engine.updateEsdf(EsdfSnapshot{grid, esdf, 2U, dirty_regions});

  EXPECT_TRUE(patched.accepted);
  EXPECT_EQ(patched.revision, 2U);
}

TEST(MppiControlSequenceTest, FractionalShiftInterpolatesWithoutDroppingWholeTick) {
  const std::array<Control, 3> controls{
      Control{.ax = 0.0F},
      Control{.ax = 10.0F},
      Control{.ax = 20.0F},
  };

  const std::vector<Control> shifted = shiftControlSequence(controls, 1.0F, 0.5);

  ASSERT_EQ(shifted.size(), controls.size());
  EXPECT_FLOAT_EQ(shifted[0].ax, 5.0F);
  EXPECT_FLOAT_EQ(shifted[1].ax, 15.0F);
  EXPECT_FLOAT_EQ(shifted[2].ax, 20.0F);
}

TEST(MppiControlSequenceTest, ShiftBeyondHorizonHoldsTheLastPlannedControl) {
  const std::array<Control, 2> controls{
      Control{.ax = 1.0F},
      Control{.ax = 2.0F},
  };

  const std::vector<Control> shifted = shiftControlSequence(controls, 0.05F, 0.2);

  ASSERT_EQ(shifted.size(), controls.size());
  EXPECT_FLOAT_EQ(shifted[0].ax, 2.0F);
  EXPECT_FLOAT_EQ(shifted[1].ax, 2.0F);
}

TEST(MppiControlSequenceTest, ReseedFollowsRouteWithoutAlternatingLateralBias) {
  DynamicsConfig dynamics;
  const State initial{};
  const State target{.x = 10.0F};
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .y_m = 0.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 10.0F, .y_m = 0.0F, .station_m = 10.0F},
  };

  const std::vector<Control> seed = buildGuideDirectedNominalSeed(
      initial, target, route, 0.0F, 5.0F, dynamics, 8U, Control{});

  ASSERT_FALSE(seed.empty());
  EXPECT_GT(seed.front().ax, 0.0F);
  EXPECT_NEAR(seed.front().ay, 0.0F, 1.0e-6F);
}

TEST(MppiControlSequenceTest, ReseedUsesCurrentRouteAltitudeProfile) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.1F;
  const State initial{.x = 5.0F, .z = 5.0F};
  const State distant_target{.x = 30.0F, .z = 18.0F};
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .y_m = 0.0F, .z_m = 5.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 30.0F, .y_m = 0.0F, .z_m = 5.0F, .station_m = 30.0F},
  };

  const std::vector<Control> seed = buildGuideDirectedNominalSeed(
      initial, distant_target, route, 5.0F, 5.0F, dynamics, 8U, Control{});

  ASSERT_FALSE(seed.empty());
  EXPECT_NEAR(seed.front().az, 0.0F, 1.0e-6F);
}

TEST(MppiControlSequenceTest, RouteProjectionSupportsPureVerticalSegments) {
  const std::array route{
      RouteSample3D{.x_m = 4.0F,
                    .y_m = 7.0F,
                    .z_m = 2.0F,
                    .station_m = 0.0F,
                    .reference_speed_mps = 3.0F},
      RouteSample3D{.x_m = 4.0F,
                    .y_m = 7.0F,
                    .z_m = 12.0F,
                    .station_m = 10.0F,
                    .reference_speed_mps = 5.0F},
  };

  const MppiRouteProjection3D projection =
      projectOntoMppiRoute3D(State{.x = 4.5F, .y = 7.0F, .z = 8.0F}, route, 0.0F);

  ASSERT_TRUE(projection.valid);
  EXPECT_NEAR(projection.station_m, 6.0F, 1.0e-5F);
  EXPECT_NEAR(projection.distance_m, 0.5F, 1.0e-5F);
  EXPECT_NEAR(projection.reference_z_m, 8.0F, 1.0e-5F);
  EXPECT_NEAR(projection.reference_speed_mps, 4.2F, 1.0e-5F);
}

TEST(MppiControlSequenceTest, RouteProjectionUsesZToDisambiguateStackedSegments) {
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .z_m = 0.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 10.0F, .z_m = 0.0F, .station_m = 10.0F},
      RouteSample3D{.x_m = 10.0F, .z_m = 10.0F, .station_m = 20.0F},
      RouteSample3D{.x_m = 0.0F, .z_m = 10.0F, .station_m = 30.0F},
  };

  const MppiRouteProjection3D projection =
      projectOntoMppiRoute3D(State{.x = 2.0F, .z = 9.0F}, route, 0.0F);

  ASSERT_TRUE(projection.valid);
  EXPECT_NEAR(projection.station_m, 28.0F, 1.0e-5F);
  EXPECT_NEAR(projection.reference_x_m, 2.0F, 1.0e-5F);
  EXPECT_NEAR(projection.reference_z_m, 10.0F, 1.0e-5F);
}

TEST(MppiControlSequenceTest, FoldedRouteCannotCreditMoreThanPhysicalTravel) {
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .y_m = 0.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 10.0F, .y_m = 0.0F, .station_m = 10.0F},
      RouteSample3D{.x_m = 10.0F, .y_m = 1.0F, .station_m = 11.0F},
      RouteSample3D{.x_m = 0.0F, .y_m = 1.0F, .station_m = 21.0F},
  };
  const MppiRouteProjection3D projection =
      projectOntoMppiRoute3D(State{.x = 0.0F, .y = 1.0F}, route, 0.0F);

  ASSERT_TRUE(projection.valid);
  EXPECT_FLOAT_EQ(projection.station_m, 21.0F);
  EXPECT_FLOAT_EQ(creditedRouteProgressM(projection.station_m, 0.0F, 1.0F), 1.0F);
}

TEST(MppiControlSequenceTest, VerticalRouteProjectionNeverMovesBehindPreviousStation) {
  const std::array route{
      RouteSample3D{.z_m = 0.0F, .station_m = 0.0F},
      RouteSample3D{.z_m = 10.0F, .station_m = 10.0F},
      RouteSample3D{.z_m = 0.0F, .station_m = 20.0F},
  };

  const std::optional<float> station =
      projectForwardRouteStation(route, State{.z = 2.0F}, 15.0F);

  EXPECT_EQ(station, std::optional<float>{18.0F});
}

TEST(MppiControlSequenceTest, RouteSeedTracksThreeDimensionalTangentVelocity) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.1F;
  dynamics.maximum_control_jerk_mps3 = 100.0F;
  const float diagonal_tangent = 1.0F / std::numbers::sqrt2_v<float>;
  const std::array route{
      RouteSample3D{.x_m = 0.0F,
                    .z_m = 0.0F,
                    .tangent_x = diagonal_tangent,
                    .tangent_z = diagonal_tangent,
                    .station_m = 0.0F},
      RouteSample3D{.x_m = 10.0F,
                    .z_m = 10.0F,
                    .tangent_x = diagonal_tangent,
                    .tangent_z = diagonal_tangent,
                    .station_m = 10.0F * std::numbers::sqrt2_v<float>},
  };

  const std::vector<Control> seed =
      buildGuideDirectedNominalSeed(State{}, State{.x = 10.0F, .z = 10.0F}, route, 0.0F,
                                    5.0F, dynamics, 8U, Control{});

  ASSERT_FALSE(seed.empty());
  EXPECT_GT(seed.front().ax, 1.0F);
  EXPECT_GT(seed.front().az, 1.0F);
}

// A seed that asks the whole velocity error within one step runs at the
// acceleration limit until the requested speed is reached, and the jerk limit
// then takes a^2 / 2j more speed to bring that acceleration to nought: 0.69
// m/s at 5 m/s2 and 18 m/s3. The speed it is given is the speed the laws can
// still stop within (r4581: a contact at a corner 1.5 m short of a wall).
TEST(MppiControlSequenceTest, ASeedThatSpeedsUpDoesNotPassTheSpeedItWasGiven) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.05F;
  dynamics.linear_drag_1ps = 0.0F;
  dynamics.maximum_horizontal_acceleration_mps2 = 5.0F;
  dynamics.maximum_control_jerk_mps3 = 18.0F;
  constexpr float kRequestedSpeedMps{2.2F};
  const std::array straight{
      RouteSample3D{.x_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 40.0F, .tangent_x = 1.0F, .station_m = 40.0F},
  };
  // The leg of r4581: three metres, then a turn of 110 degrees.
  const std::array bent{
      RouteSample3D{.x_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 3.0F, .tangent_x = 1.0F, .station_m = 3.0F},
      RouteSample3D{.x_m = -0.42F,
                    .y_m = -9.4F,
                    .tangent_x = -0.342F,
                    .tangent_y = -0.940F,
                    .station_m = 13.0F},
  };

  struct Flown {
    float fastest_mps{0.0F};
    float reached_s{-1.0F};
    float last_mps{0.0F};
  };

  const auto fly = [&](const std::span<const RouteSample3D> route) {
    const std::vector<Control> seed = buildGuideDirectedNominalSeed(
        State{}, State{.x = route.back().x_m, .y = route.back().y_m}, route, 0.0F,
        kRequestedSpeedMps, dynamics, 80U, Control{});
    Flown flown;
    State state{};
    for (std::size_t index = 0U; index < seed.size(); ++index) {
      state = integrateReference(state, seed[index], dynamics);
      flown.last_mps = std::hypot(state.vx, state.vy);
      flown.fastest_mps = std::max(flown.fastest_mps, flown.last_mps);
      if (flown.reached_s < 0.0F && flown.last_mps >= 0.95F * kRequestedSpeedMps) {
        flown.reached_s = static_cast<float>(index + 1U) * dynamics.dt_s;
      }
    }
    return flown;
  };

  const Flown along = fly(straight);
  const Flown around = fly(bent);

  // Under the whole gain: 2.75 m/s, and 95 percent of the speed after 0.55 s
  // (0.95 s now).
  EXPECT_LE(along.fastest_mps, kRequestedSpeedMps + 0.05F);
  ASSERT_GT(along.reached_s, 0.0F);
  EXPECT_LE(along.reached_s, 1.0F);
  EXPECT_GE(along.last_mps, 0.98F * kRequestedSpeedMps);
  EXPECT_LE(around.fastest_mps, kRequestedSpeedMps + 0.05F);
  EXPECT_GE(around.last_mps, 0.98F * kRequestedSpeedMps);
}

// The loop the seed flies in: every tick its first control is asked anew of
// the measured state, and the vehicle's acceleration is the control asked one
// reaction latency before. Under the whole gain the speed cycled a metre a
// second about its reference; held to the jerk limit alone it passed the
// reference by 0.5 m/s and fell 0.9 under it (the flights r4626 to r4629: 0.4
// to 0.8 over). With the vehicle's answer in the bound: 0.02 over, 0.07 under,
// 95 percent of the speed after 0.80 s for 0.65.
TEST(MppiControlSequenceTest, ASeedFlownByAVehicleThatAnswersLateSettlesOnItsSpeed) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.05F;
  dynamics.linear_drag_1ps = 0.0F;
  dynamics.maximum_horizontal_acceleration_mps2 = 5.0F;
  dynamics.maximum_control_jerk_mps3 = 18.0F;
  const StoppingCapability capability{.reaction_latency_s = 0.10};
  constexpr float kRequestedSpeedMps{2.2F};
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 60.0F, .tangent_x = 1.0F, .station_m = 60.0F},
  };

  State state{};
  Control asked{};
  Control asked_one_step_ago{};
  Control asked_two_steps_ago{};
  float fastest_mps = 0.0F;
  float slowest_after_mps = kRequestedSpeedMps;
  float reached_s = -1.0F;
  for (std::size_t tick = 0U; tick < 120U; ++tick) {
    asked = buildGuideDirectedNominalSeed(state, State{.x = 60.0F}, route, 0.0F,
                                          kRequestedSpeedMps, dynamics, 80U, asked,
                                          capability)
                .front();
    const Control flown = asked_two_steps_ago;
    asked_two_steps_ago = asked_one_step_ago;
    asked_one_step_ago = asked;
    state = integrateReference(state, flown, dynamics);
    fastest_mps = std::max(fastest_mps, state.vx);
    if (reached_s < 0.0F && state.vx >= 0.95F * kRequestedSpeedMps) {
      reached_s = static_cast<float>(tick + 1U) * dynamics.dt_s;
    }
    if (reached_s >= 0.0F) {
      slowest_after_mps = std::min(slowest_after_mps, state.vx);
    }
  }

  EXPECT_LE(fastest_mps, kRequestedSpeedMps + 0.1F);
  EXPECT_GE(slowest_after_mps, kRequestedSpeedMps - 0.2F);
  ASSERT_GT(reached_s, 0.0F);
  EXPECT_LE(reached_s, 1.2F);
}

TEST(MppiControlSequenceTest, AFastVehicleNearARouteEndIsNotLedPastIt) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.05F;
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .y_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 2.5F, .y_m = 0.0F, .tangent_x = 1.0F, .station_m = 2.5F},
  };
  constexpr std::size_t kSteps{80U};
  // A metre short of the route's end at 2 m/s and braking, under a reference
  // of 0.6 m/s: the maneuver's speed asks for 2.5 s, the vehicle's for 1.5 s.
  const State initial{.x = 1.5F, .vx = 2.0F};

  const std::vector<Control> seed =
      buildFiniteRouteDirectedSeed(initial, State{.x = 2.5F}, route, 1.5F, 0.6F,
                                   dynamics, kSteps, Control{.ax = -2.0F});

  ASSERT_EQ(seed.size(), kSteps);
  State state = initial;
  float farthest_x = state.x;
  for (const Control& control : seed) {
    state = integrateReference(state, control, dynamics);
    farthest_x = std::max(farthest_x, state.x);
  }
  // Given 2.5 s the cubic ran 0.14 m past the end and came back; given three
  // distances over the speed it stops there.
  EXPECT_LT(farthest_x, 2.5F + 0.05F) << "final x " << state.x << " vx " << state.vx;
  EXPECT_NEAR(state.x, 2.5F, 0.1F);
  EXPECT_NEAR(state.vx, 0.0F, 0.1F);
}

TEST(MppiControlSequenceTest, AVehiclePastARouteEndComesStraightBackToIt) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.05F;
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .y_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 2.5F, .y_m = 0.0F, .tangent_x = 1.0F, .station_m = 2.5F},
  };
  constexpr std::size_t kSteps{80U};
  // 0.8 m past the route's end and still leaving it at 0.85 m/s.
  const State initial{.x = 3.3F, .vx = 0.85F};

  const std::vector<Control> seed = buildFiniteRouteDirectedSeed(
      initial, State{.x = 2.5F}, route, 2.5F, 1.3F, dynamics, kSteps, Control{});

  ASSERT_EQ(seed.size(), kSteps);
  State state = initial;
  State after_two_and_a_half_seconds = initial;
  for (std::size_t step = 0U; step < seed.size(); ++step) {
    state = integrateReference(state, seed[step], dynamics);
    if (step + 1U == 50U) {
      after_two_and_a_half_seconds = state;
    }
  }
  // Given the whole horizon the return was a slack one, still a third of a
  // metre out by then; given the distance it is back and at rest.
  EXPECT_NEAR(after_two_and_a_half_seconds.x, 2.5F, 0.15F);
  EXPECT_NEAR(state.x, 2.5F, 0.1F);
  EXPECT_NEAR(state.vx, 0.0F, 0.1F);
}

TEST(MppiControlSequenceTest, RouteDirectedSeedReachesANearRouteEndWithinTheHorizon) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.05F;
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .y_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 2.5F, .y_m = 0.0F, .tangent_x = 1.0F, .station_m = 2.5F},
  };
  constexpr std::size_t kSteps{80U};

  const std::vector<Control> seed = buildFiniteRouteDirectedSeed(
      State{}, State{.x = 2.5F}, route, 0.0F, 4.0F, dynamics, kSteps, Control{});

  ASSERT_EQ(seed.size(), kSteps);
  State state{};
  std::size_t arrival_step = kSteps;
  for (std::size_t step = 0U; step < seed.size(); ++step) {
    state = integrateReference(state, seed[step], dynamics);
    if (arrival_step == kSteps && std::abs(state.x - 2.5F) < 0.1F &&
        std::abs(state.vx) < 0.3F) {
      arrival_step = step;
    }
  }
  // A connector stretched over the whole four-second horizon would only
  // arrive at its very end; the shortest feasible maneuver, settled at the
  // time constant the loop follows (1.5 s), arrives within two thirds of the
  // horizon and rests there.
  EXPECT_LT(arrival_step, 2U * kSteps / 3U);
  EXPECT_NEAR(state.x, 2.5F, 0.1F);
  EXPECT_NEAR(state.vx, 0.0F, 0.1F);
  // The jerk limit ramps the first controls; the maneuver itself demands far
  // more than the horizon-stretched connector's ~0.9 m/s^2.
  float peak_ax = 0.0F;
  for (const Control& control : seed) {
    peak_ax = std::max(peak_ax, control.ax);
  }
  EXPECT_GT(peak_ax, 1.5F);
}

TEST(MppiControlSequenceTest, HostLimiterMatchesAccelerationAndJerkContract) {
  std::array<Control, 2> controls{
      Control{.ax = 20.0F, .ay = 20.0F, .az = 20.0F},
      Control{.ax = -20.0F, .ay = -20.0F, .az = -20.0F},
  };
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.1F;
  dynamics.maximum_horizontal_acceleration_mps2 = 4.0F;
  dynamics.maximum_vertical_acceleration_mps2 = 3.0F;
  dynamics.maximum_control_jerk_mps3 = 10.0F;

  limitControlSequence(controls, dynamics, Control{}, 0.05F);

  EXPECT_NEAR(controls[0].ax, 0.5F, 1.0e-6F);
  EXPECT_NEAR(controls[0].ay, 0.5F, 1.0e-6F);
  EXPECT_NEAR(controls[0].az, 0.5F, 1.0e-6F);
  EXPECT_NEAR(controls[1].ax, -0.5F, 1.0e-6F);
  EXPECT_NEAR(controls[1].ay, -0.5F, 1.0e-6F);
  EXPECT_NEAR(controls[1].az, -0.5F, 1.0e-6F);
}

TEST(MppiControlSequenceTest, HostLimiterKeepsRotatingAccelerationInsideDisk) {
  std::array controls{Control{.ax = 0.0F, .ay = 4.0F}};
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.1F;
  dynamics.maximum_horizontal_acceleration_mps2 = 4.0F;
  dynamics.maximum_control_jerk_mps3 = 6.0F;
  const Control previous{.ax = -2.4F, .ay = 3.2F};

  limitControlSequence(controls, dynamics, previous, dynamics.dt_s);

  EXPECT_LE(std::hypot(controls.front().ax, controls.front().ay), 4.0F);
  EXPECT_LE(std::abs(controls.front().ax - previous.ax), 0.6F);
  EXPECT_LE(std::abs(controls.front().ay - previous.ay), 0.6F);
  EXPECT_NEAR(controls.front().ax, -1.8F, 1.0e-6F);
  EXPECT_NEAR(controls.front().ay, 3.4F, 1.0e-6F);
}

TEST(MppiControlSequenceTest, BuildsAllDeterministicCooperativeCandidates) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.1F;
  dynamics.maximum_control_jerk_mps3 = 100.0F;
  const std::array<Control, 20> nominal{};
  const State initial{.vx = 5.0F};

  const std::vector<Control> candidates =
      buildCooperativeManeuverCandidates(initial, State{.x = 100.0F}, nominal, dynamics,
                                         CooperativeConfig{}, Control{}, dynamics.dt_s);

  ASSERT_EQ(candidates.size(), kCooperativeManeuverCandidateCount * nominal.size());
  const auto first = [&](const CooperativeManeuver maneuver) -> const Control& {
    return candidates[static_cast<std::size_t>(maneuver) * nominal.size()];
  };
  EXPECT_FLOAT_EQ(first(CooperativeManeuver::kKeep).ax, 0.0F);
  EXPECT_GT(first(CooperativeManeuver::kClimb).az, 0.0F);
  EXPECT_LT(first(CooperativeManeuver::kDescend).az, 0.0F);
  EXPECT_GT(first(CooperativeManeuver::kLeft).ay, 0.0F);
  EXPECT_LT(first(CooperativeManeuver::kRight).ay, 0.0F);
  EXPECT_LT(first(CooperativeManeuver::kSlow).ax, 0.0F);
}

TEST(MppiControlSequenceTest, FiniteRouteSeedStopsAtTemporaryFrontier) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.1F;
  dynamics.maximum_control_jerk_mps3 = 100.0F;
  const State initial{};
  const State target{.x = 5.0F};
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 5.0F, .tangent_x = 1.0F, .station_m = 5.0F},
  };

  const std::vector<Control> controls = buildFiniteRouteDirectedSeed(
      initial, target, route, 0.0F, 5.0F, dynamics, 30U, Control{});
  State terminal = initial;
  for (const Control& control : controls) {
    terminal = integrateReference(terminal, control, dynamics);
  }

  EXPECT_LE(terminal.x, route.back().x_m + 0.25F);
  EXPECT_LT(std::abs(terminal.vx), 0.5F);
}

TEST(MppiControlSequenceTest, FiniteRouteSeedFollowsABendInsteadOfCuttingItsChord) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.1F;
  dynamics.linear_drag_1ps = 0.0F;
  dynamics.maximum_control_jerk_mps3 = 100.0F;
  const State initial{};
  const State target{.x = 5.0F, .y = 5.0F};
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .y_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 5.0F, .y_m = 0.0F, .tangent_x = 1.0F, .station_m = 5.0F},
      RouteSample3D{.x_m = 5.0F, .y_m = 5.0F, .tangent_y = 1.0F, .station_m = 10.0F},
  };

  const std::vector<Control> controls = buildFiniteRouteDirectedSeed(
      initial, target, route, 0.0F, 2.0F, dynamics, 80U, Control{});
  std::vector<State> states;
  states.reserve(controls.size() + 1U);
  states.push_back(initial);
  for (const Control& control : controls) {
    states.push_back(integrateReference(states.back(), control, dynamics));
  }
  const FiniteHorizon seed_horizon{.states = states, .controls = controls};
  const RouteConvergentFiniteHorizon finite = buildRouteConvergentFiniteHorizon(
      states, controls, Control{}, dynamics, route, 0.0F, 0.5F,
      finiteHorizonArrivalSearchStepControls(dynamics.dt_s));

  ASSERT_EQ(controls.size(), 80U);
  EXPECT_GT(controls.front().ax, 0.0F);
  EXPECT_NEAR(controls.front().ay, 0.0F, 1.0e-6F);
  ASSERT_TRUE(finite.accepted());
  EXPECT_EQ(finite.nominal_prefix_control_count, controls.size());
  EXPECT_TRUE(finiteHorizonHasTerminalRestState(seed_horizon));
  const MppiRouteProjection3D terminal_projection =
      projectOntoMppiRoute3D(states.back(), route, 0.0F);
  ASSERT_TRUE(terminal_projection.valid);
  EXPECT_GT(terminal_projection.station_m, 5.0F);
  EXPECT_LE(terminal_projection.distance_m, 0.5F);
}

TEST(MppiControlSequenceTest, FiniteRouteSeedAdvancesAlongCurvedDescendingRoute) {
  DynamicsConfig dynamics;
  const std::array route_positions{
      std::array{53.946346F, 54.038868F, 17.869816F},
      std::array{53.662441F, 54.327209F, 17.758871F},
      std::array{53.378540F, 54.615547F, 17.647926F},
      std::array{53.236237F, 54.807056F, 17.571554F},
      std::array{53.187874F, 54.997128F, 17.490362F},
      std::array{53.233452F, 55.185764F, 17.404350F},
      std::array{53.372963F, 55.372963F, 17.313519F},
      std::array{53.701862F, 55.701862F, 17.149069F},
      std::array{54.030758F, 56.030758F, 16.984621F},
      std::array{54.359657F, 56.359657F, 16.820171F},
      std::array{54.688557F, 56.688557F, 16.655722F},
      std::array{55.017456F, 57.017456F, 16.491272F},
      std::array{55.346352F, 57.346352F, 16.326824F},
      std::array{55.675251F, 57.675251F, 16.162374F},
      std::array{56.004150F, 58.004150F, 15.997925F},
      std::array{56.333050F, 58.333050F, 15.833476F},
  };
  std::vector<RouteSample3D> route;
  route.reserve(route_positions.size());
  float station_m = 0.0F;
  for (std::size_t index = 0U; index < route_positions.size(); ++index) {
    if (index > 0U) {
      const auto& previous = route_positions.at(index - 1U);
      const auto& current = route_positions.at(index);
      station_m += std::hypot(
          std::hypot(current.at(0) - previous.at(0), current.at(1) - previous.at(1)),
          current.at(2) - previous.at(2));
    }
    const auto& position = route_positions.at(index);
    route.push_back(RouteSample3D{.x_m = position.at(0),
                                  .y_m = position.at(1),
                                  .z_m = position.at(2),
                                  .station_m = station_m});
  }
  const State initial{
      .x = route.front().x_m, .y = route.front().y_m, .z = route.front().z_m};
  const State target{
      .x = route.back().x_m, .y = route.back().y_m, .z = route.back().z_m};

  const std::vector<Control> controls = buildFiniteRouteDirectedSeed(
      initial, target, route, 0.0F, 2.566F, dynamics, 80U, Control{});
  std::vector<State> states;
  states.reserve(controls.size() + 1U);
  states.push_back(initial);
  for (const Control& control : controls) {
    states.push_back(integrateReference(states.back(), control, dynamics));
  }
  const FiniteHorizon horizon{.states = states, .controls = controls};
  const MppiRouteProjection3D terminal_projection =
      projectOntoMppiRoute3D(states.back(), route, 0.0F);

  EXPECT_TRUE(finiteHorizonHasTerminalRestState(horizon));
  ASSERT_TRUE(terminal_projection.valid);
  EXPECT_GT(terminal_projection.station_m, 1.0F);
  EXPECT_LE(terminal_projection.distance_m, 0.5F);
}

TEST(MppiControlSequenceTest,
     FiniteRouteSeedStartsFromCurrentProjectionWhenProgressLedgerLags) {
  DynamicsConfig dynamics;
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 30.0F, .tangent_x = 1.0F, .station_m = 30.0F},
  };
  const State initial{.x = 8.0F};
  constexpr float kLedgerStationM{0.0F};
  const MppiRouteProjection3D initial_projection =
      projectOntoMppiRoute3D(initial, route, kLedgerStationM);
  ASSERT_TRUE(initial_projection.valid);

  const std::vector<Control> controls =
      buildFiniteRouteDirectedSeed(initial, State{.x = 30.0F}, route, kLedgerStationM,
                                   4.0F, dynamics, 80U, Control{});
  std::vector<State> states;
  states.reserve(controls.size() + 1U);
  states.push_back(initial);
  for (const Control& control : controls) {
    states.push_back(integrateReference(states.back(), control, dynamics));
  }
  const FiniteHorizon horizon{.states = states, .controls = controls};
  const MppiRouteProjection3D terminal_projection =
      projectOntoMppiRoute3D(states.back(), route, kLedgerStationM);

  EXPECT_TRUE(finiteHorizonHasTerminalRestState(horizon));
  ASSERT_TRUE(terminal_projection.valid);
  EXPECT_GT(terminal_projection.station_m, initial_projection.station_m + 1.0F);
}

TEST(MppiControlSequenceTest,
     SelectsBestFiniteRouteCandidateInsteadOfDilutingItInWeightedUpdate) {
  BenchmarkConfig config;
  config.rollouts = 512U;
  config.steps = 40U;
  config.dynamics.dt_s = 0.05F;
  config.noise.horizontal_acceleration_sigma_mps2 = 0.01F;
  config.noise.vertical_acceleration_sigma_mps2 = 0.01F;
  config.noise.yaw_acceleration_sigma_radps2 = 0.01F;
  config.costs.temperature = 1000.0F;
  config.seed = 31U;
  MppiCudaEngine engine{config};
  const EsdfGrid grid{.width = 50,
                      .height = 40,
                      .resolution_m = 1.0F,
                      .origin_x_m = 0.0F,
                      .origin_y_m = 0.0F,
                      .depth = 20,
                      .origin_z_m = 0.0F};
  const std::vector<float> esdf(static_cast<std::size_t>(50U) * 40U * 20U, 20.0F);
  ASSERT_TRUE(engine.updateEsdf(EsdfSnapshot{grid, esdf, 1U}).accepted);
  auto route =
      std::make_shared<const std::vector<RouteSample3D>>(std::vector<RouteSample3D>{
          RouteSample3D{.x_m = 5.0F,
                        .y_m = 20.0F,
                        .z_m = 10.0F,
                        .tangent_x = 1.0F,
                        .station_m = 0.0F},
          RouteSample3D{.x_m = 35.0F,
                        .y_m = 20.0F,
                        .z_m = 10.0F,
                        .tangent_x = 1.0F,
                        .station_m = 30.0F},
      });
  MppiTickInput input;
  input.initial_state = State{.x = 5.0F, .y = 20.0F, .z = 10.0F};
  input.target = State{.x = 35.0F, .y = 20.0F, .z = 10.0F};
  input.planning_stamp_ns = 1;
  input.reference_speed_mps = 5.0F;
  input.route = RouteReference{.points = std::move(route),
                               .generation = 1U,
                               .terminal_cross_track_tolerance_m = std::nullopt};
  input.deterministic_candidate = DeterministicCandidateKind::kRouteDirectedCruise;

  const MppiTickResult result = engine.plan(input);

  EXPECT_TRUE(result.route_directed_candidate_device_feasible);
  EXPECT_TRUE(result.route_directed_candidate_best_feasible);
  EXPECT_EQ(result.control_selection, MppiControlSelection::kRouteDirectedCandidate);
  ASSERT_FALSE(result.controls.empty());
  ASSERT_FALSE(result.horizon.empty());
  EXPECT_GT(result.controls.front().ax, 0.0F);
  EXPECT_GT(result.terminal_progress_m, 1.0F);
}

TEST(MppiControlSequenceTest, LongRouteUsesRollingFiniteHorizonDeviceWindow) {
  BenchmarkConfig config;
  config.rollouts = 64U;
  config.steps = 8U;
  config.dynamics.dt_s = 0.05F;
  config.dynamics.maximum_horizontal_speed_mps = 10.0F;
  config.seed = 43U;
  MppiCudaEngine engine{config};
  const EsdfGrid grid{.width = 800,
                      .height = 40,
                      .resolution_m = 1.0F,
                      .origin_x_m = 0.0F,
                      .origin_y_m = 0.0F,
                      .depth = 20,
                      .origin_z_m = 0.0F};
  constexpr std::size_t kEsdfCellCount = static_cast<std::size_t>(800U) * 40U * 20U;
  const std::vector<float> esdf(kEsdfCellCount, 20.0F);
  ASSERT_TRUE(engine.updateEsdf(EsdfSnapshot{grid, esdf, 1U}).accepted);

  auto route = std::make_shared<std::vector<RouteSample3D>>();
  constexpr std::size_t kRouteSampleCount{744U};
  route->reserve(kRouteSampleCount);
  for (std::size_t index = 0U; index < kRouteSampleCount; ++index) {
    const float station_m = 0.5F * static_cast<float>(index);
    route->push_back(RouteSample3D{
        .x_m = 5.0F + station_m,
        .y_m = 20.0F,
        .z_m = 10.0F,
        .tangent_x = 1.0F,
        .station_m = station_m,
        .reference_speed_mps = 5.0F,
    });
  }

  MppiTickInput input;
  input.initial_state = State{.x = 5.0F, .y = 20.0F, .z = 10.0F};
  input.target = State{.x = 35.0F, .y = 20.0F, .z = 10.0F};
  input.planning_stamp_ns = 1;
  input.reference_speed_mps = 5.0F;
  input.route = RouteReference{
      .points = std::move(route),
      .generation = 1U,
      .initial_station_m = 0.0F,
      .terminal_cross_track_tolerance_m = std::nullopt,
  };

  MppiTickResult result;
  ASSERT_NO_THROW(result = engine.plan(input));
  EXPECT_EQ(result.horizon.size(), config.steps + 1U);

  input.initial_state = State{.x = 265.0F, .y = 20.0F, .z = 10.0F};
  input.target = State{.x = 295.0F, .y = 20.0F, .z = 10.0F};
  input.planning_stamp_ns = 100'000'001;
  input.nominal_reseed_generation = 1U;
  input.route->initial_station_m = 260.0F;

  ASSERT_NO_THROW(result = engine.plan(input));
  EXPECT_EQ(result.horizon.size(), config.steps + 1U);
}

TEST(MppiControlSequenceTest,
     RepairsPhysicallySafeWeightedUpdateWithRouteConvergentCandidate) {
  BenchmarkConfig config;
  config.rollouts = 128U;
  config.steps = 80U;
  config.dynamics.dt_s = 0.05F;
  config.noise.horizontal_acceleration_sigma_mps2 = 0.0F;
  config.noise.vertical_acceleration_sigma_mps2 = 0.0F;
  config.noise.yaw_acceleration_sigma_radps2 = 0.0F;
  config.costs.guide_deviation_weight = 0.0F;
  config.costs.altitude_tracking_weight = 0.0F;
  config.costs.head_progress_weight = 0.0F;
  config.costs.progress_weight = 0.0F;
  config.costs.route_progress_integral_weight = 0.0F;
  config.costs.speed_tracking_weight = 0.0F;
  config.costs.terminal_weight = 0.0F;
  config.seed = 37U;
  MppiCudaEngine engine{config};
  const EsdfGrid grid{.width = 50,
                      .height = 40,
                      .resolution_m = 1.0F,
                      .origin_x_m = 0.0F,
                      .origin_y_m = 0.0F,
                      .depth = 20,
                      .origin_z_m = 0.0F};
  const std::vector<float> esdf(static_cast<std::size_t>(50U) * 40U * 20U, 20.0F);
  ASSERT_TRUE(engine.updateEsdf(EsdfSnapshot{grid, esdf, 1U}).accepted);
  auto route =
      std::make_shared<const std::vector<RouteSample3D>>(std::vector<RouteSample3D>{
          RouteSample3D{.x_m = 5.0F,
                        .y_m = 20.0F,
                        .z_m = 10.0F,
                        .tangent_x = 1.0F,
                        .station_m = 0.0F},
          RouteSample3D{.x_m = 35.0F,
                        .y_m = 20.0F,
                        .z_m = 10.0F,
                        .tangent_x = 1.0F,
                        .station_m = 30.0F},
      });
  MppiTickInput input;
  input.initial_state = State{.x = 5.0F, .y = 11.5F, .z = 10.0F};
  input.target = State{.x = 35.0F, .y = 20.0F, .z = 10.0F};
  input.planning_stamp_ns = 1;
  input.reference_speed_mps = 5.0F;
  input.route = RouteReference{.points = std::move(route),
                               .generation = 1U,
                               .terminal_cross_track_tolerance_m = 2.0F};
  input.deterministic_candidate = DeterministicCandidateKind::kRouteDirectedCruise;

  const std::vector<Control> route_controls = buildFiniteRouteDirectedSeed(
      input.initial_state, input.target, *input.route->points,
      input.route->initial_station_m, input.reference_speed_mps, config.dynamics,
      config.steps, Control{}, config.stopping_capability);
  State route_terminal = input.initial_state;
  for (const Control& control : route_controls) {
    route_terminal = integrateReference(route_terminal, control, config.dynamics);
  }
  const MppiRouteProjection3D route_terminal_projection = projectOntoMppiRoute3D(
      route_terminal, *input.route->points, input.route->initial_station_m);
  ASSERT_TRUE(route_terminal_projection.valid);
  ASSERT_LE(route_terminal_projection.distance_m, 2.0F);

  const MppiTickResult result = engine.plan(input);

  EXPECT_TRUE(result.route_directed_candidate_device_feasible);
  EXPECT_FALSE(result.route_directed_candidate_best_feasible);
  EXPECT_EQ(result.post_update_repair, MppiPostUpdateRepair::kDeterministicCandidate);
  EXPECT_EQ(result.control_selection, MppiControlSelection::kRouteDirectedCandidate);
  EXPECT_TRUE(result.post_update_classification.executable);
  EXPECT_FALSE(result.route_terminal_cross_track_violation);
  EXPECT_GE(result.terminal_route_cross_track_m, 0.0F);
  EXPECT_LE(result.terminal_route_cross_track_m, 2.0F);
  EXPECT_GT(result.route_terminal_arrival_shaping_attempts, 0U);
  EXPECT_EQ(result.route_terminal_nominal_prefix_control_count, config.steps);
}

TEST(MppiControlSequenceTest,
     LivenessRecoverySelectsRawSafeRouteCandidateWithoutCostDominance) {
  BenchmarkConfig config;
  config.rollouts = 128U;
  config.steps = 80U;
  config.dynamics.dt_s = 0.05F;
  config.noise.horizontal_acceleration_sigma_mps2 = 0.0F;
  config.noise.vertical_acceleration_sigma_mps2 = 0.0F;
  config.noise.yaw_acceleration_sigma_radps2 = 0.0F;
  config.costs.guide_deviation_weight = 0.0F;
  config.costs.altitude_tracking_weight = 0.0F;
  config.costs.head_progress_weight = 0.0F;
  config.costs.progress_weight = 0.0F;
  config.costs.route_progress_integral_weight = 0.0F;
  config.costs.speed_tracking_weight = 0.0F;
  config.costs.terminal_weight = 0.0F;
  config.seed = 41U;
  MppiCudaEngine engine{config};
  const EsdfGrid grid{.width = 50,
                      .height = 40,
                      .resolution_m = 1.0F,
                      .origin_x_m = 0.0F,
                      .origin_y_m = 0.0F,
                      .depth = 20,
                      .origin_z_m = 0.0F};
  const std::vector<float> esdf(static_cast<std::size_t>(50U) * 40U * 20U, 20.0F);
  ASSERT_TRUE(engine.updateEsdf(EsdfSnapshot{grid, esdf, 1U}).accepted);
  auto route =
      std::make_shared<const std::vector<RouteSample3D>>(std::vector<RouteSample3D>{
          RouteSample3D{.x_m = 5.0F,
                        .y_m = 20.0F,
                        .z_m = 10.0F,
                        .tangent_x = 1.0F,
                        .station_m = 0.0F},
          RouteSample3D{.x_m = 35.0F,
                        .y_m = 20.0F,
                        .z_m = 10.0F,
                        .tangent_x = 1.0F,
                        .station_m = 30.0F},
      });
  MppiTickInput input;
  input.initial_state = State{.x = 5.0F, .y = 11.5F, .z = 10.0F};
  input.target = State{.x = 35.0F, .y = 20.0F, .z = 10.0F};
  input.planning_stamp_ns = 1;
  input.reference_speed_mps = 5.0F;
  input.route = RouteReference{.points = std::move(route),
                               .generation = 1U,
                               .terminal_cross_track_tolerance_m = std::nullopt};
  input.deterministic_candidate = DeterministicCandidateKind::kRouteDirectedCruise;
  // Liveness recovery forces the certified route candidate; mere preference
  // accepts it only within the configured cost tolerance.
  input.prefer_route_directed_candidate = true;
  input.force_route_directed_candidate = true;

  const MppiTickResult result = engine.plan(input);

  EXPECT_TRUE(result.route_directed_candidate_device_feasible);
  EXPECT_FALSE(result.route_directed_candidate_best_feasible);
  EXPECT_EQ(result.control_selection, MppiControlSelection::kRouteDirectedCandidate);
  EXPECT_EQ(result.post_update_repair, MppiPostUpdateRepair::kNotRequired);
  ASSERT_FALSE(result.controls.empty());
  EXPECT_GT(result.controls.front().ay, 0.0F);
}

TEST(MppiControlSequenceTest, AcquisitionCombinesRouteAccelerationAndClimb) {
  DynamicsConfig dynamics;
  dynamics.dt_s = 0.1F;
  dynamics.maximum_control_jerk_mps3 = 100.0F;
  const State initial{.z = 10.0F};
  const State target{.x = 100.0F, .z = 10.0F};
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .z_m = 10.0F, .tangent_x = 1.0F, .station_m = 0.0F},
      RouteSample3D{
          .x_m = 100.0F, .z_m = 10.0F, .tangent_x = 1.0F, .station_m = 100.0F},
  };
  const CooperativeSeparationAcquisition acquisition{
      .preference =
          CooperativeManeuverPreference{
              .maneuver = CooperativeManeuver::kClimb,
              .direction_z = 1.0F,
              .generation = 1U,
          },
  };

  const std::vector<Control> candidates =
      buildCooperativeSeparationAcquisitionCandidates(
          initial, target, route, 0.0F, 10.0F, acquisition, dynamics,
          CooperativeConfig{}, 20U, Control{}, dynamics.dt_s, StoppingCapability{});

  ASSERT_EQ(candidates.size(), kCooperativeAcquisitionCandidateCount * 20U);
  EXPECT_GT(candidates.front().ax, 0.0F);
  EXPECT_GT(candidates.front().az, 0.0F);
  EXPECT_LT(candidates[(kCooperativeAcquisitionCandidateCount - 1U) * 20U].ax, 0.0F);
}

TEST(MppiControlSequenceTest, CudaEngineEvaluatesCooperativePeers) {
  BenchmarkConfig config;
  config.rollouts = 64U;
  config.steps = 20U;
  config.dynamics.dt_s = 0.1F;
  config.seed = 17U;
  MppiCudaEngine engine{config};
  const EsdfGrid grid{40, 20, 1.0F, 0.0F, 0.0F};
  const std::vector<float> esdf(800U, 20.0F);
  ASSERT_TRUE(engine.updateEsdf(EsdfSnapshot{grid, esdf, 1U}).accepted);
  auto peer_samples = std::make_shared<const std::vector<DynamicAircraftSample>>(
      config.steps, DynamicAircraftSample{.x = 8.0F, .y = 10.0F});

  MppiTickInput input;
  input.initial_state = State{.x = 5.0F, .y = 10.0F, .vx = 2.0F};
  input.target = State{.x = 30.0F, .y = 10.0F};
  input.planning_stamp_ns = 1;
  input.dynamic_aircraft = {
      DynamicAircraftTrajectory{.samples = std::move(peer_samples),
                                .footprint_radius_m = 0.82F,
                                .active_steps = config.steps}};
  input.cooperative_maneuver = CooperativeManeuverPreference{
      .maneuver = CooperativeManeuver::kLeft,
      .direction_y = 1.0F,
      .generation = 1U,
  };
  input.cooperative_avoidance_active = true;

  const MppiTickResult result = engine.plan(input);

  EXPECT_TRUE(result.cooperative_candidates_injected);
  EXPECT_EQ(result.dynamic_aircraft_count, 1U);
  EXPECT_TRUE(std::isfinite(result.minimum_peer_separation_m));
  EXPECT_GT(result.peer_separation_cost, 0.0F);
}

TEST(MppiControlSequenceTest, ReverseAcquisitionIsOnlyABackwardFallback) {
  BenchmarkConfig config;
  config.steps = 30U;
  config.dynamics.dt_s = 0.1F;
  config.dynamics.maximum_control_jerk_mps3 = 100.0F;
  const EsdfGrid grid{.width = 40,
                      .height = 20,
                      .resolution_m = 1.0F,
                      .origin_x_m = 0.0F,
                      .origin_y_m = 0.0F,
                      .depth = 20,
                      .origin_z_m = 0.0F};
  constexpr std::size_t kEsdfCellCount = static_cast<std::size_t>(40U) * 20U * 20U;
  const std::vector<float> esdf(kEsdfCellCount, 20.0F);
  const std::array route{
      RouteSample3D{.x_m = 5.0F,
                    .y_m = 10.0F,
                    .z_m = 10.0F,
                    .tangent_x = 1.0F,
                    .station_m = 0.0F},
      RouteSample3D{.x_m = 30.0F,
                    .y_m = 10.0F,
                    .z_m = 10.0F,
                    .tangent_x = 1.0F,
                    .station_m = 25.0F},
  };
  const auto peer_samples = std::make_shared<const std::vector<DynamicAircraftSample>>(
      config.steps, DynamicAircraftSample{.x = 25.0F, .y = 10.0F, .z = 10.0F});
  const std::array peers{DynamicAircraftTrajectory{
      .samples = peer_samples,
      .footprint_radius_m = 0.82F,
      .active_steps = config.steps,
  }};

  const CooperativeSeparationAcquisitionResult result =
      evaluateCooperativeSeparationAcquisition(
          CooperativeSeparationAcquisitionEvaluationInput{
              .initial_state = State{.x = 5.0F, .y = 10.0F, .z = 10.0F},
              .target = State{.x = 30.0F, .y = 10.0F, .z = 10.0F},
              .route = route,
              .initial_route_station_m = 0.0F,
              .reference_speed_mps = 5.0F,
              .previous_applied_control = {},
              .first_control_interval_s = config.dynamics.dt_s,
              .grid = grid,
              .esdf = esdf,
              .aircraft = peers,
              .acquisition = CooperativeSeparationAcquisition{},
              .config = config,
          });

  ASSERT_TRUE(result.available);
  EXPECT_TRUE(result.backward_fallback);
  EXPECT_FALSE(result.positive_progress);
  EXPECT_LT(result.terminal_progress_m, 0.0F);
}

TEST(MppiControlSequenceTest, AvoidanceReseedsOnceOnEntryAndRelease) {
  BenchmarkConfig config;
  config.rollouts = 64U;
  config.steps = 20U;
  config.dynamics.dt_s = 0.1F;
  config.dynamics.maximum_control_jerk_mps3 = 100.0F;
  MppiCudaEngine engine{config};
  const EsdfGrid grid{.width = 40,
                      .height = 20,
                      .resolution_m = 1.0F,
                      .origin_x_m = 0.0F,
                      .origin_y_m = 0.0F,
                      .depth = 20,
                      .origin_z_m = 0.0F};
  constexpr std::size_t kEsdfCellCount = static_cast<std::size_t>(40U) * 20U * 20U;
  const std::vector<float> esdf(kEsdfCellCount, 20.0F);
  ASSERT_TRUE(engine.updateEsdf(EsdfSnapshot{grid, esdf, 1U}).accepted);
  auto route =
      std::make_shared<const std::vector<RouteSample3D>>(std::vector<RouteSample3D>{
          RouteSample3D{.x_m = 5.0F,
                        .y_m = 10.0F,
                        .z_m = 10.0F,
                        .tangent_x = 1.0F,
                        .station_m = 0.0F},
          RouteSample3D{.x_m = 30.0F,
                        .y_m = 10.0F,
                        .z_m = 10.0F,
                        .tangent_x = 1.0F,
                        .station_m = 25.0F},
      });
  auto peers = std::make_shared<const std::vector<DynamicAircraftSample>>(
      config.steps, DynamicAircraftSample{.x = 8.0F, .y = 10.0F, .z = 10.0F});
  MppiTickInput input;
  input.initial_state = State{.x = 5.0F, .y = 10.0F, .z = 10.0F};
  input.target = State{.x = 30.0F, .y = 10.0F, .z = 10.0F};
  input.planning_stamp_ns = 1;
  input.reference_speed_mps = 5.0F;
  input.route = RouteReference{.points = route,
                               .generation = 1U,
                               .terminal_cross_track_tolerance_m = std::nullopt};
  input.dynamic_aircraft = {DynamicAircraftTrajectory{
      .samples = peers, .footprint_radius_m = 0.82F, .active_steps = config.steps}};
  input.cooperative_maneuver = CooperativeManeuverPreference{
      .maneuver = CooperativeManeuver::kClimb,
      .direction_z = 1.0F,
      .generation = 1U,
  };
  input.cooperative_acquisition = CooperativeSeparationAcquisition{
      .preference = *input.cooperative_maneuver,
  };
  input.cooperative_avoidance_active = true;

  const MppiTickResult entered = engine.plan(input);
  EXPECT_TRUE(entered.cooperative_acquisition_reseeded);
  EXPECT_TRUE(entered.cooperative_acquisition_available);
  EXPECT_TRUE(entered.cooperative_acquisition_positive_progress);
  EXPECT_FALSE(entered.cooperative_acquisition_backward_fallback);

  input.planning_stamp_ns = 100'000'001;
  input.dynamic_aircraft.clear();
  input.cooperative_maneuver.reset();
  input.cooperative_acquisition.reset();
  input.cooperative_avoidance_active = false;
  const MppiTickResult released = engine.plan(input);
  EXPECT_TRUE(released.cooperative_release_reseeded);

  input.planning_stamp_ns = 200'000'001;
  const MppiTickResult steady = engine.plan(input);
  EXPECT_FALSE(steady.cooperative_release_reseeded);
}

TEST(MppiControlSequenceTest, AvoidanceWithoutPeerCoverageDoesNotReseed) {
  BenchmarkConfig config;
  config.rollouts = 64U;
  config.steps = 20U;
  MppiCudaEngine engine{config};
  const EsdfGrid grid{20, 20, 1.0F, 0.0F, 0.0F};
  const std::vector<float> esdf(400U, 20.0F);
  ASSERT_TRUE(engine.updateEsdf(EsdfSnapshot{grid, esdf, 1U}).accepted);
  MppiTickInput input;
  input.initial_state = State{.x = 5.0F, .y = 10.0F};
  input.target = State{.x = 15.0F, .y = 10.0F};
  input.planning_stamp_ns = 1;
  input.cooperative_acquisition = CooperativeSeparationAcquisition{};
  input.cooperative_avoidance_active = true;

  const MppiTickResult entered_without_coverage = engine.plan(input);
  EXPECT_FALSE(entered_without_coverage.cooperative_acquisition_reseeded);

  input.planning_stamp_ns = 100'000'001;
  input.cooperative_acquisition.reset();
  input.cooperative_avoidance_active = false;
  const MppiTickResult released_without_acquisition = engine.plan(input);
  EXPECT_FALSE(released_without_acquisition.cooperative_release_reseeded);
}

TEST(MppiControlSequenceTest, RouteProjectionNeverMovesBehindPreviousStation) {
  const std::array route{
      RouteSample3D{.x_m = 0.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 10.0F, .station_m = 10.0F},
      RouteSample3D{.x_m = 0.0F, .station_m = 20.0F},
  };

  const std::optional<float> station =
      projectForwardRouteStation(route, State{.x = 2.0F}, 15.0F);

  EXPECT_EQ(station, std::optional<float>{18.0F});
}

TEST(MppiControlSequenceTest, RouteTrackingSpeedUsesTheThreeDimensionalTangent) {
  const std::array flat_route{
      RouteSample3D{.x_m = 0.0F, .z_m = 10.0F, .station_m = 0.0F},
      RouteSample3D{.x_m = 10.0F, .z_m = 10.0F, .station_m = 10.0F},
  };
  const MppiRouteProjection3D flat =
      projectOntoMppiRoute3D(State{.x = 5.0F, .z = 10.0F}, flat_route, 0.0F);
  ASSERT_TRUE(flat.valid);
  EXPECT_FLOAT_EQ(routeTrackingSpeedMps(State{.vx = 5.0F, .vz = 8.0F}, flat), 5.0F);

  const float diagonal_length = std::sqrt(200.0F);
  const std::array climbing_route{
      RouteSample3D{.station_m = 0.0F},
      RouteSample3D{.x_m = 10.0F, .z_m = 10.0F, .station_m = diagonal_length},
  };
  const MppiRouteProjection3D climbing =
      projectOntoMppiRoute3D(State{.x = 5.0F, .z = 5.0F}, climbing_route, 0.0F);
  ASSERT_TRUE(climbing.valid);
  EXPECT_NEAR(routeTrackingSpeedMps(State{.vx = 5.0F, .vz = 5.0F}, climbing),
              std::sqrt(50.0F), 1.0e-5F);
  EXPECT_FLOAT_EQ(routeTrackingSpeedMps(State{.vx = -5.0F, .vz = -5.0F}, climbing),
                  0.0F);
}

TEST(MppiControlSequenceTest, RequiredRiskTierIsLocalToRouteInterval) {
  const std::array route{
      RouteSample3D{.station_m = 0.0F, .required_risk_tier = RiskTier::kPreferred},
      RouteSample3D{.station_m = 10.0F, .required_risk_tier = RiskTier::kPlanning},
      RouteSample3D{.station_m = 20.0F, .required_risk_tier = RiskTier::kCritical},
      RouteSample3D{.station_m = 30.0F, .required_risk_tier = RiskTier::kPreferred},
  };

  EXPECT_EQ(maximumRequiredRiskTier(route, 0.0F, 8.0F), RiskTier::kPlanning);
  EXPECT_EQ(maximumRequiredRiskTier(route, 12.0F, 25.0F), RiskTier::kCritical);
}

} // namespace
} // namespace drone_city_nav::mppi

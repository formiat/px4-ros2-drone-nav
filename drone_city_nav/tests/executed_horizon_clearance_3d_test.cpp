#include "drone_city_nav/executed_horizon_clearance_3d.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <vector>

namespace drone_city_nav {
namespace {

// A 1 m lattice, three cells wide and deep, twenty cells long: the first ten
// cells along x are observed free, far from anything; the rest are unknown.
constexpr int kLength{20};
constexpr int kKnownLength{10};

[[nodiscard]] EsdfGrid3D grid() {
  return EsdfGrid3D{.width = kLength,
                    .height = 3,
                    .resolution_m = 1.0F,
                    .origin_x_m = 0.0F,
                    .origin_y_m = 0.0F,
                    .depth = 3,
                    .origin_z_m = 0.0F,
                    .outside_is_unknown = true};
}

[[nodiscard]] std::vector<float> esdf() {
  std::vector<float> field(static_cast<std::size_t>(kLength) * 3U * 3U, 5.0F);
  for (int z = 0; z < 3; ++z) {
    for (int y = 0; y < 3; ++y) {
      for (int x = kKnownLength; x < kLength; ++x) {
        field[(static_cast<std::size_t>(z) * 3U + static_cast<std::size_t>(y)) *
                  static_cast<std::size_t>(kLength) +
              static_cast<std::size_t>(x)] = kUnknownEsdfDistanceM;
      }
    }
  }
  return field;
}

[[nodiscard]] SweptFootprintConfig pointFootprint() {
  SweptFootprintConfig footprint;
  footprint.radius_m = 0.0;
  footprint.lower_extent_m = 0.0;
  footprint.upper_extent_m = 0.0;
  footprint.perimeter_samples = 0U;
  footprint.radial_rings = 0U;
  footprint.axial_samples = 0U;
  footprint.sweep_step_m = 0.5;
  return footprint;
}

[[nodiscard]] FiniteMotionHorizon3D horizonAlongX(const float first_x,
                                                  const std::size_t states) {
  FiniteMotionHorizon3D horizon;
  for (std::size_t index = 0U; index < states; ++index) {
    MotionState3D state;
    state.x = first_x + static_cast<float>(index);
    state.y = 1.5F;
    state.z = 1.5F;
    horizon.states.push_back(state);
  }
  return horizon;
}

TEST(ExecutedHorizonClearance3DTest, TheFirstUnobservedSampleEndsTheObservedRange) {
  // From x = 0.5 the motion runs one metre per state. The segment leaving
  // x = 9.5 sweeps into the unknown cells from x = 10: the observed range
  // along the motion is the nine metres travelled before that segment.
  const ExecutedHorizonClearance3D clearance = measureExecutedHorizonClearance3D(
      horizonAlongX(0.5F, 15U), 0U, grid(), esdf(), pointFootprint(), 0.1);
  ASSERT_TRUE(clearance.available);
  EXPECT_TRUE(clearance.unobserved());
  EXPECT_NEAR(clearance.distanceToUnobservedM(), 9.0, 1.0e-6);
  // Unknown space is not a clearance constraint.
  EXPECT_FALSE(clearance.constrained());
  EXPECT_TRUE(std::isfinite(clearance.minimum_clearance_m));
}

TEST(ExecutedHorizonClearance3DTest, AMotionThroughObservedSpaceHasNoFrontier) {
  const ExecutedHorizonClearance3D clearance = measureExecutedHorizonClearance3D(
      horizonAlongX(0.5F, 8U), 0U, grid(), esdf(), pointFootprint(), 0.1);
  ASSERT_TRUE(clearance.available);
  EXPECT_FALSE(clearance.unobserved());
  EXPECT_TRUE(std::isinf(clearance.distanceToUnobservedM()));
}

TEST(ExecutedHorizonClearance3DTest, TheRangeIsMeasuredFromTheRemainingMotion) {
  // Execution has advanced four states: the observed range is what remains.
  const ExecutedHorizonClearance3D clearance = measureExecutedHorizonClearance3D(
      horizonAlongX(0.5F, 15U), 4U, grid(), esdf(), pointFootprint(), 0.1);
  ASSERT_TRUE(clearance.available);
  EXPECT_NEAR(clearance.distanceToUnobservedM(), 5.0, 1.0e-6);
}

[[nodiscard]] std::vector<RouteSample3D> routeAlongX(const double first_x,
                                                     const std::size_t samples) {
  std::vector<RouteSample3D> route;
  for (std::size_t index = 0U; index < samples; ++index) {
    route.push_back(RouteSample3D{
        .position = {first_x + static_cast<double>(index), 1.5, 1.5},
        .tangent = {1.0, 0.0, 0.0},
        .station_m = static_cast<double>(index),
    });
  }
  return route;
}

TEST(ExecutedHorizonClearance3DTest, TheRouteAheadReportsTheFrontierBeyondTheHorizon) {
  // The route runs from x = 0.5 one metre per sample; the vehicle projects at
  // station 2. The segment leaving x = 9.5 (station 9) sweeps into the unknown
  // cells from x = 10: the observed range along the route is seven metres.
  const std::optional<double> range_m = measureRouteObservedRange3D(
      routeAlongX(0.5, 20U), 2.0, 30.0, grid(), esdf(), pointFootprint());
  ASSERT_TRUE(range_m.has_value());
  EXPECT_NEAR(range_m.value_or(-1.0), 7.0, 1.0e-6);
}

TEST(ExecutedHorizonClearance3DTest, TheMemoryAnswersWhereTheFieldsWindowEnds) {
  // The field knows the first ten metres along x and nothing beyond: its
  // window's edge. The memory holds the space observed free to 16 m. Without
  // the memory the seen ends at the window (seven metres of route, nine of
  // horizon); with it, where the memory's own observation ends: the segment
  // that leaves x = 15.5 for 16.5 (r3254: a lidar that had seen 35 m of free
  // air flown as if the seen ended at the window's edge).
  ObservedOccupancyGrid3D memory{GridBounds3D{
      .resolution_m = 0.25, .width_cells = 80, .height_cells = 12, .depth_cells = 12}};
  for (int x = 0; x < 64; ++x) {
    for (int y = 0; y < 12; ++y) {
      for (int z = 0; z < 12; ++z) {
        memory.setState(GridIndex3D{x, y, z}, ObservedVoxelState::kFree);
      }
    }
  }
  const std::optional<double> without = measureRouteObservedRange3D(
      routeAlongX(0.5, 20U), 2.0, 30.0, grid(), esdf(), pointFootprint());
  ASSERT_TRUE(without.has_value());
  EXPECT_NEAR(without.value_or(-1.0), 7.0, 1.0e-6);
  const std::optional<double> with = measureRouteObservedRange3D(
      routeAlongX(0.5, 20U), 2.0, 30.0, grid(), esdf(), pointFootprint(), &memory);
  ASSERT_TRUE(with.has_value());
  EXPECT_NEAR(with.value_or(-1.0), 13.0, 1.0e-6);
  const ExecutedHorizonClearance3D horizon = measureExecutedHorizonClearance3D(
      horizonAlongX(0.5F, 20U), 0U, grid(), esdf(), pointFootprint(), 0.1, &memory);
  ASSERT_TRUE(horizon.available);
  EXPECT_NEAR(horizon.distanceToUnobservedM(), 15.0, 1.0e-6);
  // A memory that has not looked there either changes nothing.
  const ObservedOccupancyGrid3D blank{GridBounds3D{
      .resolution_m = 0.25, .width_cells = 80, .height_cells = 12, .depth_cells = 12}};
  EXPECT_NEAR(measureRouteObservedRange3D(routeAlongX(0.5, 20U), 2.0, 30.0, grid(),
                                          esdf(), pointFootprint(), &blank)
                  .value_or(-1.0),
              7.0, 1.0e-6);
}

TEST(ExecutedHorizonClearance3DTest, TheMemoryIsReadAtTheScaleOfThePromisedObstacle) {
  // Beyond 14 m beams a degree apart leave voxels no beam went through: here
  // every second voxel along every axis from x = 10 m on, as far as 16 m. Read
  // voxel by voxel the seen ends at the first of them; at the scale of an
  // obstacle of half a metre (two voxels) none could hold one unseen, and the
  // seen ends where nothing was observed at all.
  ObservedOccupancyGrid3D memory{GridBounds3D{
      .resolution_m = 0.25, .width_cells = 80, .height_cells = 12, .depth_cells = 12}};
  for (int x = 0; x < 64; ++x) {
    for (int y = 0; y < 12; ++y) {
      for (int z = 0; z < 12; ++z) {
        if (x < 40 || (x % 2 == 0 && y % 2 == 0 && z % 2 == 0)) {
          memory.setState(GridIndex3D{x, y, z}, ObservedVoxelState::kFree);
        }
      }
    }
  }
  EXPECT_NEAR(measureRouteObservedRange3D(routeAlongX(0.5, 20U), 2.0, 30.0, grid(),
                                          esdf(), pointFootprint(), &memory)
                  .value_or(-1.0),
              7.0, 1.0e-6);
  EXPECT_NEAR(measureRouteObservedRange3D(routeAlongX(0.5, 20U), 2.0, 30.0, grid(),
                                          esdf(), pointFootprint(), &memory, 0.5)
                  .value_or(-1.0),
              13.0, 1.0e-6);
}

TEST(ExecutedHorizonClearance3DTest, TheRouteIsProbedNoFartherThanTheLookahead) {
  EXPECT_FALSE(measureRouteObservedRange3D(routeAlongX(0.5, 20U), 2.0, 5.0, grid(),
                                           esdf(), pointFootprint())
                   .has_value());
  EXPECT_TRUE(measureRouteObservedRange3D(routeAlongX(0.5, 20U), 2.0, 8.0, grid(),
                                          esdf(), pointFootprint())
                  .has_value());
}

TEST(ExecutedHorizonClearance3DTest, ARouteThroughObservedSpaceHasNoFrontier) {
  EXPECT_FALSE(measureRouteObservedRange3D(routeAlongX(0.5, 8U), 0.0, 30.0, grid(),
                                           esdf(), pointFootprint())
                   .has_value());
}

[[nodiscard]] std::vector<float> esdfWithTightColumn(const int column,
                                                     const float clearance_m) {
  std::vector<float> field = esdf();
  for (int z = 0; z < 3; ++z) {
    for (int y = 0; y < 3; ++y) {
      field[(static_cast<std::size_t>(z) * 3U + static_cast<std::size_t>(y)) *
                static_cast<std::size_t>(kLength) +
            static_cast<std::size_t>(column)] = clearance_m;
    }
  }
  return field;
}

TEST(ExecutedHorizonClearance3DTest, TheRouteAheadReportsWhereItRunsClose) {
  // The route runs from x = 0.5 one metre per sample and the vehicle projects
  // at station 2. Everything keeps 5 m but the column at x = 6, which keeps 3:
  // the segment that leaves station 5 sweeps through it, three metres ahead of
  // the projection, and the conservative query answers for less than the cell
  // distance because the sweep samples are not on its centre.
  const ExecutedHorizonClearance3D clearance =
      measureRouteClearance3D(routeAlongX(0.5, 20U), 2.0, 30.0, grid(),
                              esdfWithTightColumn(6, 3.0F), pointFootprint(), 2.0);
  ASSERT_TRUE(clearance.available);
  ASSERT_TRUE(clearance.constrained());
  EXPECT_NEAR(clearance.distanceToConstraintM(), 3.0, 1.0e-6);
  EXPECT_GT(clearance.constrainedClearanceM(), 0.0);
  EXPECT_LT(clearance.constrainedClearanceM(), 2.0);
  EXPECT_DOUBLE_EQ(clearance.minimum_clearance_m, clearance.constrainedClearanceM());
  // A point footprint is its own body: the body keeps the same clearance.
  EXPECT_DOUBLE_EQ(clearance.constrained_samples.front().body_clearance_m,
                   clearance.constrainedClearanceM());
}

// A true distance field to a wall plane at x = `wall_x_m` across the known
// part of the lattice, so that a wider footprint keeps less of it.
[[nodiscard]] std::vector<float> esdfToWallPlane(const float wall_x_m) {
  std::vector<float> field = esdf();
  for (int z = 0; z < 3; ++z) {
    for (int y = 0; y < 3; ++y) {
      for (int x = 0; x < kKnownLength; ++x) {
        field[(static_cast<std::size_t>(z) * 3U + static_cast<std::size_t>(y)) *
                  static_cast<std::size_t>(kLength) +
              static_cast<std::size_t>(x)] =
            std::abs(wall_x_m - (static_cast<float>(x) + 0.5F));
      }
    }
  }
  return field;
}

TEST(ExecutedHorizonClearance3DTest, TheBodyClearanceIsMeasuredWithTheBodyFootprint) {
  // The conservative query answers for the whole 3D offset of every sample,
  // so it is not monotone in the radius on a lattice; the property that
  // holds exactly is that a body of the envelope's own size keeps the
  // envelope's clearance, and a smaller body is measured on its own.
  SweptFootprintConfig footprint = pointFootprint();
  footprint.radius_m = 0.4;
  footprint.body_radius_m = 0.4;
  footprint.body_lower_extent_m = 0.0;
  footprint.body_upper_extent_m = 0.0;
  footprint.perimeter_samples = 8U;
  footprint.radial_rings = 1U;
  footprint.axial_samples = 2U;
  const ExecutedHorizonClearance3D same = measureRouteClearance3D(
      routeAlongX(0.5, 10U), 2.0, 7.0, grid(), esdfToWallPlane(9.5F), footprint, 2.0);
  ASSERT_TRUE(same.constrained());
  for (const ConstrainedHorizonSample3D& sample : same.constrained_samples) {
    EXPECT_DOUBLE_EQ(sample.body_clearance_m, sample.clearance_m);
  }

  footprint.body_radius_m = 0.2;
  const ExecutedHorizonClearance3D smaller = measureRouteClearance3D(
      routeAlongX(0.5, 10U), 2.0, 7.0, grid(), esdfToWallPlane(9.5F), footprint, 2.0);
  ASSERT_TRUE(smaller.constrained());
  ASSERT_EQ(smaller.constrained_samples.size(), same.constrained_samples.size());
  bool measured_on_its_own{false};
  for (std::size_t index = 0U; index < smaller.constrained_samples.size(); ++index) {
    const ConstrainedHorizonSample3D& sample = smaller.constrained_samples[index];
    EXPECT_TRUE(std::isfinite(sample.body_clearance_m));
    EXPECT_DOUBLE_EQ(sample.clearance_m, same.constrained_samples[index].clearance_m);
    measured_on_its_own =
        measured_on_its_own || sample.body_clearance_m != sample.clearance_m;
  }
  EXPECT_TRUE(measured_on_its_own);
}

TEST(ExecutedHorizonClearance3DTest, TheBodyClearanceCarriesTheEstimatesVerticalError) {
  // Specification K27: the body's clearance to a floor is measured half a
  // metre lower than the estimate puts the body, and to a ceiling half a
  // metre higher (the camera estimator's height runs 0.3 to 0.6 m from the
  // truth, r1183, r1184). A quarter-metre lattice over a floor at z = 0,
  // the field the height above it: the body keeps half a metre less than
  // the envelope of the same point. On the metre lattice of the other tests
  // the shift is a whole cell, and beside a wall it takes nothing.
  const EsdfGrid3D lattice{.width = 8,
                           .height = 3,
                           .resolution_m = 0.25F,
                           .origin_x_m = 0.0F,
                           .origin_y_m = 0.0F,
                           .depth = 12,
                           .origin_z_m = 0.0F,
                           .outside_is_unknown = true};
  std::vector<float> field(std::size_t{8U} * 3U * 12U, 0.0F);
  for (int z = 0; z < 12; ++z) {
    for (int y = 0; y < 3; ++y) {
      for (int x = 0; x < 8; ++x) {
        field[(static_cast<std::size_t>(z) * 3U + static_cast<std::size_t>(y)) * 8U +
              static_cast<std::size_t>(x)] = 0.25F * (static_cast<float>(z) + 0.5F);
      }
    }
  }
  SweptFootprintConfig footprint = pointFootprint();
  footprint.body_radius_m = 0.0;
  footprint.body_lower_extent_m = 0.0;
  footprint.body_upper_extent_m = 0.0;
  footprint.axial_samples = 2U;
  std::vector<RouteSample3D> route;
  route.reserve(3U);
  for (int index = 0; index < 3; ++index) {
    route.push_back(RouteSample3D{.position = {0.5 + 0.5 * index, 0.375, 1.5},
                                  .tangent = {1.0, 0.0, 0.0},
                                  .station_m = 0.5 * index});
  }
  const ExecutedHorizonClearance3D clearance =
      measureRouteClearance3D(route, 0.0, 1.0, lattice, field, footprint, 2.0);
  ASSERT_TRUE(clearance.constrained());
  for (const ConstrainedHorizonSample3D& sample : clearance.constrained_samples) {
    EXPECT_NEAR(sample.body_clearance_m, sample.clearance_m - 0.5, 0.13);
  }
  // Every one of them is a reading the error bounded: the rule's signature.
  EXPECT_EQ(clearance.height_error_readings, clearance.constrained_samples.size());
  // Against a wall beside the motion the error takes nothing.
  SweptFootprintConfig wall_footprint = pointFootprint();
  wall_footprint.radius_m = 0.4;
  wall_footprint.body_radius_m = 0.4;
  wall_footprint.body_lower_extent_m = 0.0;
  wall_footprint.body_upper_extent_m = 0.0;
  wall_footprint.perimeter_samples = 8U;
  wall_footprint.radial_rings = 1U;
  wall_footprint.axial_samples = 2U;
  const ExecutedHorizonClearance3D wall =
      measureRouteClearance3D(routeAlongX(0.5, 10U), 2.0, 7.0, grid(),
                              esdfToWallPlane(9.5F), wall_footprint, 2.0);
  ASSERT_TRUE(wall.constrained());
  for (const ConstrainedHorizonSample3D& sample : wall.constrained_samples) {
    EXPECT_DOUBLE_EQ(sample.body_clearance_m, sample.clearance_m);
  }
  EXPECT_EQ(wall.height_error_readings, 0U);
}

TEST(ExecutedHorizonClearance3DTest, MemoryAnswersHowFarAMotionWasObserved) {
  // A 20 m cube of 0.25 m voxels, observed free for x below 6 m: the shaft of
  // r500 seen from inside, its far wall never looked at.
  ObservedOccupancyGrid3D occupancy{GridBounds3D{
      .resolution_m = 0.25, .width_cells = 80, .height_cells = 80, .depth_cells = 80}};
  for (int x = 0; x < 24; ++x) {
    for (int y = 0; y < 80; ++y) {
      for (int z = 0; z < 80; ++z) {
        occupancy.setState(GridIndex3D{x, y, z}, ObservedVoxelState::kFree);
      }
    }
  }
  const Point3 vehicle{2.0, 10.0, 10.0};

  // Toward the unobserved space: 4 m of memory, to within a voxel.
  EXPECT_NEAR(
      measureObservedRangeAlong3D(occupancy, vehicle, Vec3{1.0, 0.0, 0.0}, 0.55, 30.0),
      4.0, 0.25);
  // Along it the memory reaches as far as it is probed.
  EXPECT_NEAR(
      measureObservedRangeAlong3D(occupancy, vehicle, Vec3{0.0, 1.0, 0.0}, 0.55, 6.0),
      6.0, 0.25);
  // The body is as wide as it is: beside the unobserved space, a motion along
  // it is not observed across its width.
  EXPECT_NEAR(measureObservedRangeAlong3D(occupancy, Point3{5.7, 10.0, 10.0},
                                          Vec3{0.0, 1.0, 0.0}, 0.55, 6.0),
              0.55, 1.0e-9);
  EXPECT_DOUBLE_EQ(measureObservedRangeAlong3D(occupancy, vehicle, Vec3{}, 0.55, 30.0),
                   0.0);

  // A known wall closes the lines that meet it: beside a wall along x = 4 m
  // the body's width brushes it, and what lies unobserved behind the wall is
  // not what a motion along it enters.
  for (int y = 0; y < 80; ++y) {
    for (int z = 0; z < 80; ++z) {
      occupancy.setState(GridIndex3D{16, y, z}, ObservedVoxelState::kOccupied);
      for (int x = 17; x < 24; ++x) {
        occupancy.setState(GridIndex3D{x, y, z}, ObservedVoxelState::kUnknown);
      }
    }
  }
  EXPECT_NEAR(measureObservedRangeAlong3D(occupancy, Point3{3.4, 10.0, 10.0},
                                          Vec3{0.2, 1.0, 0.0}, 0.55, 6.0),
              6.0, 0.25);
}

TEST(ExecutedHorizonClearance3DTest, AHorizonMayNotCarrySpeedAlongAMotionNothingSees) {
  // The 20 m cube again, observed free for x below 6 m, and the stereo set:
  // 6.4 m inside 60 degrees of the heading, 2.8 m inside 22.5 of the vertical.
  ObservedOccupancyGrid3D occupancy{GridBounds3D{
      .resolution_m = 0.25, .width_cells = 80, .height_cells = 80, .depth_cells = 80}};
  for (int x = 0; x < 24; ++x) {
    for (int y = 0; y < 80; ++y) {
      for (int z = 0; z < 80; ++z) {
        occupancy.setState(GridIndex3D{x, y, z}, ObservedVoxelState::kFree);
      }
    }
  }
  SensorBrakingContract3D contract;
  contract.guaranteed_detection_range_m = 6.4;
  contract.physical_margin_m = 2.0;
  contract.forward_vertical_half_angle_rad = 0.9145;
  contract.forward_horizontal_half_angle_rad = 1.0472;
  contract.vertical_detection_range_m = 2.8;
  contract.vertical_cone_half_angle_rad = 0.3927;
  contract.vertical_physical_margin_m = 1.0;
  const StoppingCapability capability;
  const auto first_unseen = [&](const std::vector<MotionState3D>& horizon) {
    return firstUnseenMotionState3D(horizon, occupancy, contract, capability, 10.0,
                                    0.55, 0.25, 0.27);
  };

  // r518: the horizon turns toward the unobserved space at 2 m/s while its
  // planned heading still faces away. The first such state is named.
  const std::vector<MotionState3D> turning{
      MotionState3D{.x = 3.0F, .y = 10.0F, .z = 10.0F, .vy = 2.0F, .yaw = 1.5708F},
      MotionState3D{
          .x = 3.2F, .y = 10.4F, .z = 10.0F, .vx = 1.4F, .vy = 1.4F, .yaw = 1.5708F},
      MotionState3D{.x = 3.6F, .y = 10.6F, .z = 10.0F, .vx = 2.0F, .yaw = 2.8F},
      MotionState3D{.x = 4.0F, .y = 10.6F, .z = 10.0F, .vx = 2.0F, .yaw = 2.8F},
  };
  EXPECT_EQ(first_unseen(turning), 2U);

  // Faced, the same motion is the forward sensor's to answer for.
  std::vector<MotionState3D> faced = turning;
  faced[2].yaw = 0.2F;
  faced[3].yaw = 0.2F;
  EXPECT_EQ(first_unseen(faced), faced.size());

  // Unfaced through space seen before, at a speed its depth admits, and at
  // rest anywhere.
  const std::vector<MotionState3D> backing{
      MotionState3D{.x = 5.0F, .y = 10.0F, .z = 10.0F, .vx = -1.0F, .yaw = 0.0F},
      MotionState3D{.x = 5.5F, .y = 10.0F, .z = 10.0F, .vx = 0.2F, .yaw = 3.0F},
  };
  EXPECT_EQ(first_unseen(backing), backing.size());

  // A hover correction drifts a few centimetres beside the body and is not
  // refused for it; the same drift kept up is, once it has travelled the
  // envelope's clearance.
  std::vector<MotionState3D> drifting;
  drifting.reserve(30U);
  for (int step = 0; step < 30; ++step) {
    drifting.push_back(MotionState3D{.x = 5.6F + 0.015F * static_cast<float>(step),
                                     .y = 10.0F,
                                     .z = 10.0F,
                                     .vx = 0.3F,
                                     .yaw = 3.0F});
  }
  EXPECT_EQ(
      first_unseen(std::vector<MotionState3D>(drifting.begin(), drifting.begin() + 15)),
      15U);
  EXPECT_EQ(first_unseen(drifting), 19U);

  // A horizon that is slowing down is answering for a speed the vehicle
  // already has, however it got it.
  const std::vector<MotionState3D> braking{
      MotionState3D{.x = 5.0F, .y = 10.0F, .z = 10.0F, .vx = 2.5F, .yaw = 3.0F},
      MotionState3D{.x = 5.12F, .y = 10.0F, .z = 10.0F, .vx = 2.3F, .yaw = 3.0F},
      MotionState3D{.x = 5.23F, .y = 10.0F, .z = 10.0F, .vx = 2.1F, .yaw = 3.0F},
      MotionState3D{.x = 5.33F, .y = 10.0F, .z = 10.0F, .vx = 1.9F, .yaw = 3.0F},
  };
  EXPECT_EQ(first_unseen(braking), braking.size());

  // A lidar that sees all around refuses nothing.
  contract.forward_horizontal_half_angle_rad = std::numbers::pi;
  EXPECT_EQ(first_unseen(turning), turning.size());
}

TEST(ExecutedHorizonClearance3DTest, TheColumnUnderADescentReportsTheFloor) {
  // A 1 m lattice three cells wide and deep and twenty tall, a true distance
  // field to a floor at z = 2. The vehicle at 12.5 m descends: the column under
  // it comes within 2 m of the floor eight metres down, a segment sooner by the
  // conservative query. A climb from there meets nothing, and a vehicle with
  // no vertical motion has no column.
  const EsdfGrid3D tall{.width = 3,
                        .height = 3,
                        .resolution_m = 1.0F,
                        .origin_x_m = 0.0F,
                        .origin_y_m = 0.0F,
                        .depth = 20,
                        .origin_z_m = 0.0F,
                        .outside_is_unknown = true};
  std::vector<float> field(std::size_t{3U} * 3U * 20U, 0.0F);
  for (std::size_t z = 0U; z < 20U; ++z) {
    for (std::size_t cell = 0U; cell < 9U; ++cell) {
      field[z * 9U + cell] = std::max(0.0F, static_cast<float>(z) + 0.5F - 2.0F);
    }
  }
  const Point3 vehicle{1.5, 1.5, 12.5};
  const ExecutedHorizonClearance3D descent = measureVerticalMotionClearance3D(
      vehicle, -2.0, 12.0, tall, field, pointFootprint(), 2.0);
  ASSERT_TRUE(descent.available);
  ASSERT_TRUE(descent.constrained());
  EXPECT_GE(descent.distanceToConstraintM(), 6.0);
  EXPECT_LE(descent.distanceToConstraintM(), 8.0);
  EXPECT_LT(descent.constrainedClearanceM(), 2.0);
  EXPECT_LE(descent.constrained_samples.back().body_clearance_m,
            descent.constrained_samples.front().body_clearance_m);
  const ExecutedHorizonClearance3D climb = measureVerticalMotionClearance3D(
      vehicle, 2.0, 6.0, tall, field, pointFootprint(), 2.0);
  EXPECT_TRUE(climb.available);
  EXPECT_FALSE(climb.constrained());
  EXPECT_FALSE(measureVerticalMotionClearance3D(vehicle, 0.0, 6.0, tall, field,
                                                pointFootprint(), 2.0)
                   .available);
}

TEST(ExecutedHorizonClearance3DTest, TheRouteClearanceStopsAtTheLookahead) {
  const ExecutedHorizonClearance3D near =
      measureRouteClearance3D(routeAlongX(0.5, 20U), 2.0, 2.0, grid(),
                              esdfWithTightColumn(6, 3.0F), pointFootprint(), 2.0);
  ASSERT_TRUE(near.available);
  EXPECT_FALSE(near.constrained());
}

TEST(ExecutedHorizonClearance3DTest, TheRouteClearanceIgnoresUnobservedSpace) {
  // Unknown space stays traversable and carries no clearance, so a route that
  // leaves the observed cells reports no constraint and no frontier here.
  const ExecutedHorizonClearance3D clearance = measureRouteClearance3D(
      routeAlongX(0.5, 20U), 2.0, 30.0, grid(), esdf(), pointFootprint(), 2.0);
  ASSERT_TRUE(clearance.available);
  EXPECT_FALSE(clearance.constrained());
  EXPECT_FALSE(clearance.unobserved());
}

TEST(ExecutedHorizonClearance3DTest,
     TheLatestFramesClearSightReachesPastTheMemorysSeen) {
  // The field knows the first ten metres and the memory nothing: the seen ends
  // seven metres along the route. A frame taken at the vehicle that looked
  // 13 m down the route through a cone of clear sight carries the seen to the
  // last sample whose body fits inside its range: x = 14.5, twelve metres of
  // route.
  const std::vector<RouteSample3D> route = routeAlongX(0.5, 20U);
  const LatestSensorClearSight3D sight{.origin_map = route.at(2U).position,
                                       .axis_map = Vec3{1.0, 0.0, 0.0},
                                       .half_angle_rad = 0.105,
                                       .range_m = 13.0};
  ASSERT_TRUE(latestSensorClearSightValid(sight));
  EXPECT_NEAR(measureRouteObservedRange3D(route, 2.0, 30.0, grid(), esdf(),
                                          pointFootprint(), nullptr, 0.0, &sight)
                  .value_or(-1.0),
              12.0, 1.0e-6);

  // A body's margin about the route has to fit the cone: at 1.3 m it does not
  // nearer than 12.4 m, which is past this frame's range.
  SweptFootprintConfig body = pointFootprint();
  body.body_radius_m = 0.55;
  EXPECT_NEAR(measureRouteObservedRange3D(route, 2.0, 30.0, grid(), esdf(), body,
                                          nullptr, 0.75, &sight)
                  .value_or(-1.0),
              7.0, 1.0e-6);

  // A cone looking the other way, or none, changes nothing.
  const LatestSensorClearSight3D behind{.origin_map = route.at(2U).position,
                                        .axis_map = Vec3{-1.0, 0.0, 0.0},
                                        .half_angle_rad = 0.105,
                                        .range_m = 13.0};
  EXPECT_NEAR(measureRouteObservedRange3D(route, 2.0, 30.0, grid(), esdf(),
                                          pointFootprint(), nullptr, 0.0, &behind)
                  .value_or(-1.0),
              7.0, 1.0e-6);
  EXPECT_FALSE(clearSightCoversSegment(
      LatestSensorClearSight3D{}, route.at(3U).position, route.at(4U).position, 0.0));

  // The executed horizon reads the same cone: its seen, which the field ends
  // nine metres along it, reaches towards the cone's range.
  const ExecutedHorizonClearance3D horizon =
      measureExecutedHorizonClearance3D(horizonAlongX(0.5F, 20U), 0U, grid(), esdf(),
                                        pointFootprint(), 0.1, nullptr, 0.0, &sight);
  ASSERT_TRUE(horizon.available);
  EXPECT_GT(horizon.distanceToUnobservedM(), 9.5);
}

// Specification K130: a quarter-metre lattice ten metres along x, six across
// and three tall, observed free, with a wall one voxel thick whose near face
// stands at x = 7.0; the field is the true distance between voxel centres, as
// the stack builds it.
constexpr int kWallWidth{40};
constexpr int kWallHeight{24};
constexpr int kWallDepth{12};
constexpr int kWallColumn{28};
constexpr double kWallFaceM{7.0};

[[nodiscard]] EsdfGrid3D wallGrid() {
  return EsdfGrid3D{.width = kWallWidth,
                    .height = kWallHeight,
                    .resolution_m = 0.25F,
                    .origin_x_m = 0.0F,
                    .origin_y_m = 0.0F,
                    .depth = kWallDepth,
                    .origin_z_m = 0.0F,
                    .outside_is_unknown = true};
}

[[nodiscard]] std::vector<float> wallField() {
  std::vector<float> field(static_cast<std::size_t>(kWallWidth) * kWallHeight *
                           kWallDepth);
  for (int z = 0; z < kWallDepth; ++z) {
    for (int y = 0; y < kWallHeight; ++y) {
      for (int x = 0; x < kWallWidth; ++x) {
        field[(static_cast<std::size_t>(z) * kWallHeight +
               static_cast<std::size_t>(y)) *
                  kWallWidth +
              static_cast<std::size_t>(x)] =
            0.25F * static_cast<float>(std::abs(kWallColumn - x));
      }
    }
  }
  return field;
}

[[nodiscard]] ObservedOccupancyGrid3D wallOccupancy() {
  ObservedOccupancyGrid3D occupancy{GridBounds3D{.resolution_m = 0.25,
                                                 .width_cells = kWallWidth,
                                                 .height_cells = kWallHeight,
                                                 .depth_cells = kWallDepth}};
  for (int z = 0; z < kWallDepth; ++z) {
    for (int y = 0; y < kWallHeight; ++y) {
      for (int x = 0; x < kWallWidth; ++x) {
        occupancy.setState(GridIndex3D{x, y, z}, x == kWallColumn
                                                     ? ObservedVoxelState::kOccupied
                                                     : ObservedVoxelState::kFree);
      }
    }
  }
  return occupancy;
}

// A route along the wall, a quarter metre a sample, its axis `gap_m` plus the
// envelope's radius before the wall's face.
[[nodiscard]] std::vector<RouteSample3D> routeAlongWall(const double gap_m) {
  std::vector<RouteSample3D> route;
  route.reserve(9U);
  for (int index = 0; index < 9; ++index) {
    route.push_back(RouteSample3D{
        .position = {kWallFaceM - SweptFootprintConfig{}.radius_m - gap_m,
                     2.0 + 0.25 * index, 1.5},
        .tangent = {0.0, 1.0, 0.0},
        .station_m = 0.25 * index,
    });
  }
  return route;
}

TEST(ExecutedHorizonClearance3DTest,
     TheLawsReadTheOccupiedVoxelsUnderTheDepartureTube) {
  // The envelope passes 0.04 m off the wall's face. The field's bound reads a
  // contact there (its samples stand in the voxels beside the wall); with the
  // occupancy the laws read the face where it is, within the sweep's sixteenth
  // of a voxel, and the body, 0.27 m farther in, the departure tube.
  const SweptFootprintConfig footprint;
  const std::vector<float> field = wallField();
  const ObservedOccupancyGrid3D occupancy = wallOccupancy();
  const ExecutedHorizonClearance3D bound = measureRouteClearance3D(
      routeAlongWall(0.04), 0.0, 2.0, wallGrid(), field, footprint, 0.75);
  ASSERT_TRUE(bound.constrained());
  EXPECT_LT(bound.minimum_clearance_m, 0.02);
  const ExecutedHorizonClearance3D read = measureRouteClearance3D(
      routeAlongWall(0.04), 0.0, 2.0, wallGrid(), field, footprint, 0.75, &occupancy);
  ASSERT_TRUE(read.constrained());
  ASSERT_EQ(read.constrained_samples.size(), bound.constrained_samples.size());
  for (const ConstrainedHorizonSample3D& sample : read.constrained_samples) {
    EXPECT_LE(sample.clearance_m, 0.04 + 1.0e-9);
    EXPECT_GE(sample.clearance_m, 0.04 - 0.25 / 16.0 - 1.0e-9);
    EXPECT_NEAR(sample.body_clearance_m, kOccupiedVoxelReadingM, 1.0e-9);
  }

  // The motion under execution and the column of a vertical motion read the
  // same: a horizon along the wall, a climb beside it.
  FiniteMotionHorizon3D horizon;
  horizon.states.reserve(9U);
  for (const RouteSample3D& sample : routeAlongWall(0.04)) {
    MotionState3D state;
    state.x = static_cast<float>(sample.position.x);
    state.y = static_cast<float>(sample.position.y);
    state.z = static_cast<float>(sample.position.z);
    horizon.states.push_back(state);
  }
  const ExecutedHorizonClearance3D executed =
      measureExecutedHorizonClearance3D(horizon, 0U, wallGrid(), field, footprint, 0.75,
                                        nullptr, 0.0, nullptr, &occupancy);
  ASSERT_TRUE(executed.constrained());
  EXPECT_NEAR(executed.minimum_clearance_m, 0.04, 0.25 / 16.0 + 1.0e-4);
  EXPECT_LT(
      measureExecutedHorizonClearance3D(horizon, 0U, wallGrid(), field, footprint, 0.75)
          .minimum_clearance_m,
      0.02);
  const Point3 beside{kWallFaceM - footprint.radius_m - 0.04, 3.0, 1.0};
  const ExecutedHorizonClearance3D column = measureVerticalMotionClearance3D(
      beside, 1.0, 0.5, wallGrid(), field, footprint, 0.75, &occupancy);
  ASSERT_TRUE(column.constrained());
  EXPECT_NEAR(column.minimum_clearance_m, 0.04, 1.0e-6);
  EXPECT_LT(measureVerticalMotionClearance3D(beside, 1.0, 0.5, wallGrid(), field,
                                             footprint, 0.75)
                .minimum_clearance_m,
            0.02);
}

TEST(ExecutedHorizonClearance3DTest, TheVoxelsReadingStopsAtTheDepartureTube) {
  // A tenth of a metre off the face the bound still reads a contact and the
  // voxels' answer is cut at the departure tube; 1.5 m off the bound reads
  // over it and stands as it is; and an occupancy that holds no voxel reads
  // the tube and no more, whatever the field holds.
  const SweptFootprintConfig footprint;
  const std::vector<float> field = wallField();
  const ObservedOccupancyGrid3D occupancy = wallOccupancy();
  const ExecutedHorizonClearance3D near = measureRouteClearance3D(
      routeAlongWall(0.10), 0.0, 2.0, wallGrid(), field, footprint, 0.75, &occupancy);
  ASSERT_TRUE(near.constrained());
  EXPECT_LT(measureRouteClearance3D(routeAlongWall(0.10), 0.0, 2.0, wallGrid(), field,
                                    footprint, 0.75)
                .minimum_clearance_m,
            0.02);
  EXPECT_NEAR(near.minimum_clearance_m, kOccupiedVoxelReadingM, 1.0e-9);
  const ExecutedHorizonClearance3D far_bound = measureRouteClearance3D(
      routeAlongWall(1.5), 0.0, 2.0, wallGrid(), field, footprint, 5.0);
  const ExecutedHorizonClearance3D far_read = measureRouteClearance3D(
      routeAlongWall(1.5), 0.0, 2.0, wallGrid(), field, footprint, 5.0, &occupancy);
  ASSERT_TRUE(far_bound.constrained());
  EXPECT_GT(far_bound.minimum_clearance_m, kOccupiedVoxelReadingM);
  EXPECT_DOUBLE_EQ(far_read.minimum_clearance_m, far_bound.minimum_clearance_m);
  const ObservedOccupancyGrid3D empty{GridBounds3D{.resolution_m = 0.25,
                                                   .width_cells = kWallWidth,
                                                   .height_cells = kWallHeight,
                                                   .depth_cells = kWallDepth}};
  const ExecutedHorizonClearance3D unheld = measureRouteClearance3D(
      routeAlongWall(0.10), 0.0, 2.0, wallGrid(), field, footprint, 0.75, &empty);
  ASSERT_TRUE(unheld.constrained());
  EXPECT_NEAR(unheld.minimum_clearance_m, kOccupiedVoxelReadingM, 1.0e-9);
}

TEST(ExecutedHorizonClearance3DTest, ASurfaceIsNeverReadFartherThanItsVoxel) {
  // Voxels scattered through the lattice, the field the true distance between
  // centres, the envelope standing at scattered places: what the laws read is
  // never under the field's bound, never over the cylinder's distance to the
  // nearest occupied voxel's box, and over the bound only up to the departure
  // tube.
  const SweptFootprintConfig footprint;
  const EsdfGrid3D lattice = wallGrid();
  std::uint32_t seed{20261221U};
  const auto next = [&seed]() {
    seed = seed * 1664525U + 1013904223U;
    return static_cast<double>(seed >> 8U) / 16777216.0;
  };
  int read_over_bound{0};
  for (int trial = 0; trial < 60; ++trial) {
    ObservedOccupancyGrid3D occupancy{GridBounds3D{.resolution_m = 0.25,
                                                   .width_cells = kWallWidth,
                                                   .height_cells = kWallHeight,
                                                   .depth_cells = kWallDepth}};
    for (int z = 0; z < kWallDepth; ++z) {
      for (int y = 0; y < kWallHeight; ++y) {
        for (int x = 0; x < kWallWidth; ++x) {
          occupancy.setState(GridIndex3D{x, y, z}, ObservedVoxelState::kFree);
        }
      }
    }
    const Point3 centre{3.0 + 4.0 * next(), 2.0 + 2.0 * next(), 1.0 + next()};
    std::vector<GridIndex3D> voxels;
    while (voxels.size() < 12U) {
      const GridIndex3D voxel{static_cast<int>(next() * kWallWidth),
                              static_cast<int>(next() * kWallHeight),
                              static_cast<int>(next() * kWallDepth)};
      const double dx =
          std::max({0.25 * voxel.x - centre.x, 0.0, centre.x - 0.25 * (voxel.x + 1)});
      const double dy =
          std::max({0.25 * voxel.y - centre.y, 0.0, centre.y - 0.25 * (voxel.y + 1)});
      // Within half a metre of the envelope's side, never inside the envelope.
      if (std::hypot(dx, dy) < footprint.radius_m + 0.01 ||
          std::hypot(dx, dy) > footprint.radius_m + 0.5) {
        continue;
      }
      voxels.push_back(voxel);
      occupancy.setState(voxel, ObservedVoxelState::kOccupied);
    }
    std::vector<float> field(static_cast<std::size_t>(kWallWidth) * kWallHeight *
                             kWallDepth);
    for (int z = 0; z < kWallDepth; ++z) {
      for (int y = 0; y < kWallHeight; ++y) {
        for (int x = 0; x < kWallWidth; ++x) {
          double nearest = 1.0e9;
          for (const GridIndex3D& voxel : voxels) {
            nearest = std::min(
                nearest,
                0.25 * std::hypot(std::hypot(voxel.x - x, voxel.y - y), voxel.z - z));
          }
          field[(static_cast<std::size_t>(z) * kWallHeight +
                 static_cast<std::size_t>(y)) *
                    kWallWidth +
                static_cast<std::size_t>(x)] = static_cast<float>(nearest);
        }
      }
    }
    double exact_m = 1.0e9;
    for (const GridIndex3D& voxel : voxels) {
      const double dx =
          std::max({0.25 * voxel.x - centre.x, 0.0, centre.x - 0.25 * (voxel.x + 1)});
      const double dy =
          std::max({0.25 * voxel.y - centre.y, 0.0, centre.y - 0.25 * (voxel.y + 1)});
      const double beside = std::max(0.0, std::hypot(dx, dy) - footprint.radius_m);
      const double over =
          std::max({0.25 * voxel.z - (centre.z + footprint.upper_extent_m), 0.0,
                    (centre.z - footprint.lower_extent_m) - 0.25 * (voxel.z + 1)});
      exact_m = std::min(exact_m, std::hypot(beside, over));
    }
    const std::vector<RouteSample3D> standing{
        RouteSample3D{.position = centre, .tangent = {1.0, 0.0, 0.0}, .station_m = 0.0},
        RouteSample3D{.position = {centre.x + 1.0e-3, centre.y, centre.z},
                      .tangent = {1.0, 0.0, 0.0},
                      .station_m = 1.0e-3}};
    const double bound_m =
        measureRouteClearance3D(standing, 0.0, 1.0, lattice, field, footprint, 9.0)
            .minimum_clearance_m;
    const double read_m = measureRouteClearance3D(standing, 0.0, 1.0, lattice, field,
                                                  footprint, 9.0, &occupancy)
                              .minimum_clearance_m;
    EXPECT_GE(read_m, bound_m) << "trial " << trial;
    EXPECT_LE(read_m, exact_m + 1.0e-6) << "trial " << trial;
    EXPECT_LE(read_m, std::max(bound_m, kOccupiedVoxelReadingM) + 1.0e-9)
        << "trial " << trial;
    read_over_bound += read_m > bound_m + 0.02 ? 1 : 0;
  }
  // The reading is not the bound renamed: in many places it stands over it.
  EXPECT_GT(read_over_bound, 10);
}

} // namespace
} // namespace drone_city_nav

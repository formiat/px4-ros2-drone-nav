#include "drone_city_nav/lidar_self_filter.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace drone_city_nav {
namespace {

// The body frame is forward-right-down: up is negative z.
TEST(LidarSelfFilter, RejectsOwnBodyAndRotorReturns) {
  const LidarSelfFilterConfig config{};

  EXPECT_TRUE(isLidarSelfReturn(Point3{0.0, 0.0, 0.0}, config));
  // The farthest return the lidar had off the airframe: a rotor's tip,
  // 0.394 m from the axis and 0.07 m over base_link (r2918).
  EXPECT_TRUE(isLidarSelfReturn(Point3{0.28, 0.277, -0.07}, config));
  // A foot, 0.24 m under base_link, and the ground the vehicle stands on.
  EXPECT_TRUE(isLidarSelfReturn(Point3{0.15, 0.10, 0.24}, config));
  EXPECT_TRUE(isLidarSelfReturn(Point3{0.45, 0.0, 0.30}, config));
  EXPECT_TRUE(isLidarSelfReturn(Point3{0.0, 0.0, -0.15}, config));
}

TEST(LidarSelfFilter, PreservesNearbyExternalReturns) {
  const LidarSelfFilterConfig config{};

  EXPECT_FALSE(isLidarSelfReturn(Point3{0.46, 0.0, 0.0}, config));
  EXPECT_FALSE(isLidarSelfReturn(Point3{0.0, 0.0, 0.31}, config));
  EXPECT_FALSE(isLidarSelfReturn(Point3{0.0, 0.0, -0.16}, config));
  // The camera set's nearest returns: a surface at a ring sensor's minimum
  // range, 0.62 m from the axis, and the floor at the downward sensor's,
  // 0.40 m under base_link. At 0.9 m and 0.5 m both were dropped.
  EXPECT_FALSE(isLidarSelfReturn(Point3{0.62, 0.0, -0.02}, config));
  EXPECT_FALSE(isLidarSelfReturn(Point3{0.0, 0.0, 0.40}, config));
}

TEST(LidarSelfFilter, AMeasuredWallReturnOutsideTheAirframeIsKept) {
  // naipi11's r3200 (their c45777e1): a lidar endpoint 0.898 m from the body's
  // axis that coincides with a wall of the world, and its voxel's centre,
  // 0.901 m from the axis. The cylinder of 0.9 m dropped it from the last scan
  // and from the memory as the vehicle's own. It is the world's.
  const Point3 wall_return{-0.773394, 0.456683, 0.497496};
  const Point3 wall_voxel{-0.75, 0.50, 0.375};
  EXPECT_EQ(classifyLidarSelfHit(wall_return, wall_voxel, LidarSelfFilterConfig{}),
            LidarSelfFilterDisposition::kKeep);
}

TEST(LidarSelfFilter, SeparatesTheVehiclesOwnReturnsFromWhereItsBodyStands) {
  const LidarSelfFilterConfig config{};

  // Inside the first cylinder: the vehicle's own.
  EXPECT_EQ(
      classifyLidarSelfHit(Point3{0.44, 0.0, 0.0}, Point3{0.375, 0.0, 0.0}, config),
      LidarSelfFilterDisposition::kDiscardFromAllObstacleInputs);
  // The world's, with its voxel inside the body's envelope: the scan alone.
  EXPECT_EQ(
      classifyLidarSelfHit(Point3{0.46, 0.0, 0.0}, Point3{0.375, 0.0, 0.0}, config),
      LidarSelfFilterDisposition::kDiscardFromPersistentMemory);
  EXPECT_EQ(
      classifyLidarSelfHit(Point3{0.91, 0.0, 0.0}, Point3{0.875, 0.0, 0.0}, config),
      LidarSelfFilterDisposition::kDiscardFromPersistentMemory);
  EXPECT_EQ(
      classifyLidarSelfHit(Point3{0.0, 0.0, 0.40}, Point3{0.125, 0.125, 0.375}, config),
      LidarSelfFilterDisposition::kDiscardFromPersistentMemory);
  // Beyond the envelope: the scan and the memory.
  EXPECT_EQ(
      classifyLidarSelfHit(Point3{0.91, 0.0, 0.0}, Point3{1.125, 0.0, 0.0}, config),
      LidarSelfFilterDisposition::kKeep);
  EXPECT_EQ(
      classifyLidarSelfHit(Point3{0.0, 0.0, 0.52}, Point3{0.125, 0.125, 0.625}, config),
      LidarSelfFilterDisposition::kKeep);
  EXPECT_EQ(classifyLidarSelfHit(Point3{0.46, 0.0, 0.0}, std::nullopt, config),
            LidarSelfFilterDisposition::kKeep);
}

TEST(LidarSelfFilter, InvalidInputCannotHideAHit) {
  LidarSelfFilterConfig config{};
  config.horizontal_radius_m = -1.0;

  EXPECT_FALSE(lidarSelfFilterConfigIsValid(config));
  EXPECT_FALSE(isLidarSelfReturn(Point3{}, config));
  EXPECT_FALSE(
      isLidarSelfReturn(Point3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0},
                        LidarSelfFilterConfig{}));
}

} // namespace
} // namespace drone_city_nav

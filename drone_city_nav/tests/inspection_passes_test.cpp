#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <optional>
#include <set>
#include <vector>

#include "inspection_passes.hpp"

namespace drone_city_nav {
namespace {

constexpr double kResolution{0.25};
constexpr double kDistance{1.5};

// A 16 x 12 x 8 m box of memory observed whole: free, except where the
// object stands.
[[nodiscard]] ObservedOccupancyGrid3D
field(const std::function<bool(const Point3&)>& occupied) {
  ObservedOccupancyGrid3D grid{GridBounds3D{.origin_x = 0.0,
                                            .origin_y = 0.0,
                                            .origin_z = 0.0,
                                            .resolution_m = kResolution,
                                            .width_cells = 64,
                                            .height_cells = 48,
                                            .depth_cells = 32}};
  for (int z = 0; z < 32; ++z) {
    for (int y = 0; y < 48; ++y) {
      for (int x = 0; x < 64; ++x) {
        const GridIndex3D cell{x, y, z};
        grid.setState(cell, occupied(grid.cellCenter(cell))
                                ? ObservedVoxelState::kOccupied
                                : ObservedVoxelState::kFree);
      }
    }
  }
  return grid;
}

// The surface of an object of axis-aligned faces, as its planes measure it:
// each cell's open face, its normal the open side.
[[nodiscard]] std::vector<InspectionSurfacePoint>
facesOf(const std::vector<InspectionSurfaceCell>& cells) {
  std::vector<InspectionSurfacePoint> surface;
  for (const InspectionSurfaceCell& cell : cells) {
    const Vec3& side = cell.open_side;
    const double length = std::hypot(side.x, side.y, side.z);
    const Vec3 normal{side.x / length, side.y / length, side.z / length};
    surface.push_back(InspectionSurfacePoint{
        .point = Point3{cell.center.x + 0.5 * kResolution * normal.x,
                        cell.center.y + 0.5 * kResolution * normal.y,
                        cell.center.z + 0.5 * kResolution * normal.z},
        .normal = normal});
  }
  return surface;
}

// Every viewpoint at the distance from the field's surfaces within a voxel,
// in nothing occupied, never inside the clearance law; its approach farther
// out along its normal, also outside the law.
void expectClear(const ObservedOccupancyGrid3D& grid, const InspectionPlan& plan,
                 const InspectionPassConfig& config) {
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    const double nearest = occupiedDistance(grid, viewpoint.position, 3.0);
    EXPECT_GE(nearest, kDistance - kResolution);
    EXPECT_LE(nearest, kDistance + kResolution);
    EXPECT_GE(nearest, config.clearance_m);
    const std::optional<GridIndex3D> cell = grid.worldToCell(viewpoint.position);
    EXPECT_TRUE(cell.has_value() && !grid.isOccupied(*cell));
    EXPECT_GE(occupiedDistance(grid, viewpoint.approach, 3.0), config.clearance_m);
    const Vec3 out{viewpoint.approach.x - viewpoint.position.x,
                   viewpoint.approach.y - viewpoint.position.y,
                   viewpoint.approach.z - viewpoint.position.z};
    EXPECT_NEAR(out.x * viewpoint.normal.x + out.y * viewpoint.normal.y +
                    out.z * viewpoint.normal.z,
                config.approach_m, 1.0e-9);
  }
}

const Point3 kVehicle{4.0, 6.0, 4.0};

TEST(InspectionPassesTest, AFlatWallIsCoveredFromViewpointsAtTheDistance) {
  const ObservedOccupancyGrid3D grid =
      field([](const Point3& point) { return point.x > 10.0 && point.x < 10.5; });
  const std::vector<InspectionSurfaceCell> cells =
      inspectionSurfaceCells(grid, Point3{9.5, 3.0, 2.0}, Point3{10.2, 9.0, 6.0});
  // Only the face toward the free side: the wall's far face lies outside the
  // box, and so do the cells whose centres do (y 3 to 9 and z 2 to 6 hold 24
  // and 16 centres).
  ASSERT_EQ(cells.size(), 24U * 16U);
  for (const InspectionSurfaceCell& cell : cells) {
    EXPECT_DOUBLE_EQ(cell.open_side.x, -1.0);
  }
  const std::vector<InspectionSurfacePoint> surface = facesOf(cells);
  const InspectionPassConfig config;
  const InspectionPlan plan = planInspection(grid, surface, {}, {}, kVehicle, config);
  EXPECT_EQ(plan.surface_points, surface.size());
  EXPECT_EQ(plan.uncovered_points, 0U);
  ASSERT_GE(plan.viewpoints.size(), 4U);
  expectClear(grid, plan, config);
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    EXPECT_NEAR(viewpoint.position.x, 10.0 - kDistance, 1.0e-9);
  }
  // The thermal camera's narrower field takes more frames for the same face.
  InspectionPassConfig thermal = config;
  thermal.camera_horizontal_fov_rad = 0.9948;
  thermal.camera_vertical_fov_rad = 0.7731;
  const InspectionPlan narrow =
      planInspection(grid, surface, {}, {}, kVehicle, thermal);
  EXPECT_EQ(narrow.uncovered_points, 0U);
  EXPECT_GT(narrow.viewpoints.size(), plan.viewpoints.size());
  expectClear(grid, narrow, thermal);
}

TEST(InspectionPassesTest, TheNextPlanLeavesOutWhatAFrameSawAndWhatWasFlownForTwice) {
  const ObservedOccupancyGrid3D grid =
      field([](const Point3& point) { return point.x > 10.0 && point.x < 10.5; });
  const std::vector<InspectionSurfacePoint> surface = facesOf(
      inspectionSurfaceCells(grid, Point3{9.5, 3.0, 2.0}, Point3{10.2, 9.0, 6.0}));
  // The lidar set's thermal camera, 0.36 m above the vehicle's position.
  InspectionPassConfig config;
  config.camera_horizontal_fov_rad = 0.9948;
  config.camera_vertical_fov_rad = 0.7731;
  config.camera_height_m = 0.36;
  const InspectionPlan first = planInspection(grid, surface, {}, {}, kVehicle, config);
  ASSERT_FALSE(first.viewpoints.empty());
  expectClear(grid, first, config);
  const InspectionViewpoint& flown = first.viewpoints.front();
  // The viewpoint stands lower by the camera's height.
  EXPECT_NEAR(flown.position.z, flown.surface.z - 0.36, 1.0e-9);
  const auto at = [](const InspectionPlan& plan, const InspectionViewpoint& viewpoint) {
    return std::ranges::any_of(
        plan.viewpoints, [&viewpoint](const InspectionViewpoint& v) {
          return std::hypot(v.position.x - viewpoint.position.x,
                            v.position.y - viewpoint.position.y,
                            v.position.z - viewpoint.position.z) < 0.1;
        });
  };
  // A frame taken there facing the wall (+x): what it saw is left out, its
  // viewpoint is not planned again, and fewer are left.
  const std::vector<InspectionFrame> facing{
      {.position = flown.position, .yaw_rad = 0.0}};
  const std::vector<InspectionViewpoint> once{flown};
  const InspectionPlan next =
      planInspection(grid, surface, facing, once, kVehicle, config);
  EXPECT_GT(next.framed_points, 0U);
  EXPECT_EQ(next.given_up_points, 0U);
  EXPECT_FALSE(at(next, flown));
  EXPECT_LT(next.viewpoints.size(), first.viewpoints.size());
  // Taken with the nose across the wall it saw nothing: the viewpoint is
  // planned again.
  const std::vector<InspectionFrame> across{
      {.position = flown.position, .yaw_rad = 0.5 * std::numbers::pi}};
  const InspectionPlan again =
      planInspection(grid, surface, across, once, kVehicle, config);
  EXPECT_EQ(again.framed_points, 0U);
  EXPECT_TRUE(at(again, flown));
  // Flown for twice without a frame: its footprint is given up.
  const std::vector<InspectionViewpoint> twice{flown, flown};
  const InspectionPlan given =
      planInspection(grid, surface, {}, twice, kVehicle, config);
  EXPECT_GT(given.given_up_points, 0U);
  EXPECT_FALSE(at(given, flown));
}

// r5034 and r5035: the stereo pair's survey of a box 16 m from the pad sent no
// goal, and the inspection went home with no frame.
TEST(InspectionPassesTest, AHeadingsErrorIsItsAngleFromFacingTheSurface) {
  // r5318's frame 30: the surface's normal a little off the wall's, the
  // heading 119.4 degrees.
  const InspectionViewpoint leaning{.normal = Vec3{0.038, -0.998, -0.058}};
  EXPECT_NEAR(inspectionHeadingError(leaning, 119.4 * std::numbers::pi / 180.0),
              27.2 * std::numbers::pi / 180.0, 0.002);
  // Across the turn's seam, and to either side alike.
  const InspectionViewpoint west{.normal = Vec3{1.0, 0.0, 0.0}};
  EXPECT_NEAR(inspectionHeadingError(west, -170.0 * std::numbers::pi / 180.0),
              10.0 * std::numbers::pi / 180.0, 1.0e-9);
  EXPECT_NEAR(inspectionHeadingError(west, 170.0 * std::numbers::pi / 180.0),
              10.0 * std::numbers::pi / 180.0, 1.0e-9);
}

TEST(InspectionPassesTest, AVehicleOutsideTheVolumeEntersItAtItsNearestPoint) {
  const Point3 minimum{0.5, 37.5, 8.5};
  const Point3 maximum{9.5, 42.0, 15.5};
  const std::optional<Point3> found =
      inspectionEntry(minimum, maximum, Point3{0.8, 21.2, 7.7}, 2.0);
  ASSERT_TRUE(found.has_value());
  const Point3 entry = found.value_or(Point3{});
  EXPECT_DOUBLE_EQ(entry.x, 0.8);
  EXPECT_DOUBLE_EQ(entry.y, 37.5);
  EXPECT_DOUBLE_EQ(entry.z, 8.5);
  // Inside the volume, and within the planner's capture radius of it: none.
  EXPECT_FALSE(
      inspectionEntry(minimum, maximum, Point3{3.0, 38.0, 10.0}, 2.0).has_value());
  EXPECT_FALSE(
      inspectionEntry(minimum, maximum, Point3{0.8, 36.0, 8.0}, 2.0).has_value());
}

TEST(InspectionPassesTest, AnInsideCornerKeepsItsViewpointsOffTheOtherWall) {
  const ObservedOccupancyGrid3D grid = field([](const Point3& point) {
    return (point.x > 10.0 && point.x < 10.5) || (point.y > 10.0 && point.y < 10.5);
  });
  const std::vector<InspectionSurfaceCell> cells =
      inspectionSurfaceCells(grid, Point3{5.0, 5.0, 2.0}, Point3{10.2, 10.2, 6.0});
  const std::vector<InspectionSurfacePoint> surface = facesOf(cells);
  const InspectionPassConfig config;
  const InspectionPlan plan = planInspection(grid, surface, {}, {}, kVehicle, config);
  expectClear(grid, plan, config);
  bool east{false};
  bool north{false};
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    east = east || viewpoint.normal.x < -0.99;
    north = north || viewpoint.normal.y < -0.99;
  }
  EXPECT_TRUE(east);
  EXPECT_TRUE(north);
  // Along the corner no viewpoint of its own may stand: the frames beside it
  // cover what they reach of that strip.
  EXPECT_LT(plan.uncovered_points, surface.size() / 4U);
}

TEST(InspectionPassesTest, AColumnIsLookedAtFromEverySide) {
  const Point3 axis{8.0, 6.0, 0.0};
  const ObservedOccupancyGrid3D grid = field([&axis](const Point3& point) {
    return std::hypot(point.x - axis.x, point.y - axis.y) < 1.0;
  });
  const std::vector<InspectionSurfaceCell> cells =
      inspectionSurfaceCells(grid, Point3{6.5, 4.5, 2.0}, Point3{9.5, 7.5, 6.0});
  std::vector<InspectionSurfacePoint> surface;
  for (const InspectionSurfaceCell& cell : cells) {
    const double radial = std::hypot(cell.center.x - axis.x, cell.center.y - axis.y);
    const Vec3 normal{(cell.center.x - axis.x) / radial,
                      (cell.center.y - axis.y) / radial, 0.0};
    surface.push_back(InspectionSurfacePoint{
        .point = Point3{axis.x + normal.x, axis.y + normal.y, cell.center.z},
        .normal = normal});
  }
  const InspectionPassConfig config;
  const InspectionPlan plan = planInspection(grid, surface, {}, {}, kVehicle, config);
  EXPECT_EQ(plan.uncovered_points, 0U);
  expectClear(grid, plan, config);
  std::set<int> quadrants;
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    quadrants.insert((viewpoint.normal.x >= 0.0 ? 1 : 0) +
                     (viewpoint.normal.y >= 0.0 ? 2 : 0));
  }
  EXPECT_EQ(quadrants.size(), 4U);
}

} // namespace
} // namespace drone_city_nav

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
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
  // Only the face toward the free side: the wall's far face lies outside the box.
  ASSERT_EQ(cells.size(), 25U * 17U);
  for (const InspectionSurfaceCell& cell : cells) {
    EXPECT_DOUBLE_EQ(cell.open_side.x, -1.0);
  }
  const std::vector<InspectionSurfacePoint> surface = facesOf(cells);
  const InspectionPassConfig config;
  const InspectionPlan plan = planInspection(grid, surface, kVehicle, config);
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
  const InspectionPlan narrow = planInspection(grid, surface, kVehicle, thermal);
  EXPECT_EQ(narrow.uncovered_points, 0U);
  EXPECT_GT(narrow.viewpoints.size(), plan.viewpoints.size());
  expectClear(grid, narrow, thermal);
}

TEST(InspectionPassesTest, AnInsideCornerKeepsItsViewpointsOffTheOtherWall) {
  const ObservedOccupancyGrid3D grid = field([](const Point3& point) {
    return (point.x > 10.0 && point.x < 10.5) || (point.y > 10.0 && point.y < 10.5);
  });
  const std::vector<InspectionSurfaceCell> cells =
      inspectionSurfaceCells(grid, Point3{5.0, 5.0, 2.0}, Point3{10.2, 10.2, 6.0});
  const std::vector<InspectionSurfacePoint> surface = facesOf(cells);
  const InspectionPassConfig config;
  const InspectionPlan plan = planInspection(grid, surface, kVehicle, config);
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
  const InspectionPlan plan = planInspection(grid, surface, kVehicle, config);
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

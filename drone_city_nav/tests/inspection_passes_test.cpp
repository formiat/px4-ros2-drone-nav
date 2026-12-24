#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <set>
#include <utility>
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
  const InspectionPlan plan =
      planInspection(grid, surface, {}, {}, {}, kVehicle, config);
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
      planInspection(grid, surface, {}, {}, {}, kVehicle, thermal);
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
  const InspectionPlan first =
      planInspection(grid, surface, {}, {}, {}, kVehicle, config);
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
      planInspection(grid, surface, facing, once, {}, kVehicle, config);
  EXPECT_GT(next.framed_points, 0U);
  EXPECT_EQ(next.given_up_points, 0U);
  EXPECT_FALSE(at(next, flown));
  EXPECT_LT(next.viewpoints.size(), first.viewpoints.size());
  // Taken with the nose across the wall it saw nothing: the viewpoint is
  // planned again.
  const std::vector<InspectionFrame> across{
      {.position = flown.position, .yaw_rad = 0.5 * std::numbers::pi}};
  const InspectionPlan again =
      planInspection(grid, surface, across, once, {}, kVehicle, config);
  EXPECT_EQ(again.framed_points, 0U);
  EXPECT_TRUE(at(again, flown));
  // Flown for twice without a frame: its footprint is given up.
  const std::vector<InspectionViewpoint> twice{flown, flown};
  const InspectionPlan given =
      planInspection(grid, surface, {}, twice, {}, kVehicle, config);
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
  const InspectionPlan plan =
      planInspection(grid, surface, {}, {}, {}, kVehicle, config);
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
  const InspectionPlan plan =
      planInspection(grid, surface, {}, {}, {}, kVehicle, config);
  EXPECT_EQ(plan.uncovered_points, 0U);
  expectClear(grid, plan, config);
  std::set<int> quadrants;
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    quadrants.insert((viewpoint.normal.x >= 0.0 ? 1 : 0) +
                     (viewpoint.normal.y >= 0.0 ? 2 : 0));
  }
  EXPECT_EQ(quadrants.size(), 4U);
}

TEST(InspectionPassesTest, AViewpointStandsAsLowOverAFloorAsTheClearanceLawAllows) {
  // A wall on a floor two cells thick (its top at 0.5 m), looked at by the
  // lidar set's thermal camera: 44 degrees high, 0.36 m over the vehicle.
  constexpr double kFloorTop{0.5};
  const ObservedOccupancyGrid3D grid = field([](const Point3& point) {
    return point.z < kFloorTop || (point.x > 10.0 && point.x < 10.5);
  });
  const std::vector<InspectionSurfacePoint> surface = facesOf(inspectionSurfaceCells(
      grid, Point3{9.5, 3.0, kFloorTop}, Point3{10.2, 9.0, 4.5}));
  InspectionPassConfig config;
  config.camera_horizontal_fov_rad = 0.9948;
  config.camera_vertical_fov_rad = 0.7731;
  config.camera_height_m = 0.36;
  const InspectionPlan plan =
      planInspection(grid, surface, {}, {}, {}, kVehicle, config);
  ASSERT_FALSE(plan.viewpoints.empty());
  double lowest = std::numeric_limits<double>::infinity();
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    lowest = std::min(lowest, viewpoint.position.z);
    // Outside the clearance law of every cell, the floor's among them, and
    // the distance from the wall it looks at.
    EXPECT_GE(occupiedDistance(grid, viewpoint.position, 3.0), config.clearance_m);
    EXPECT_NEAR(viewpoint.position.x, 10.0 - kDistance, 1.0e-9);
    EXPECT_GE(occupiedDistance(grid, viewpoint.approach, 3.0), config.clearance_m);
  }
  // The lowest stands within a voxel of the law over the floor's cells (held
  // the distance off the floor too, it stood no lower than 1.25 m over them,
  // r5598), and its camera sees the wall down to under 0.7 m over the floor.
  const double floor_centre = kFloorTop - 0.5 * kResolution;
  EXPECT_GE(lowest, floor_centre + config.clearance_m);
  EXPECT_LT(lowest, floor_centre + config.clearance_m + kResolution);
  const double seen_down_to =
      lowest + config.camera_height_m -
      kDistance * std::tan(0.5 * config.camera_vertical_fov_rad);
  EXPECT_LT(seen_down_to, kFloorTop + 0.7);
}

// The owner's rules of 2026-12-18. A wall two cells thick, both of its faces
// in the box and seen: the hall's side looks along -x, the far side along +x.
[[nodiscard]] ObservedOccupancyGrid3D wallSeenFromBothSides() {
  return field([](const Point3& point) { return point.x > 10.0 && point.x < 10.5; });
}

[[nodiscard]] std::vector<InspectionSurfacePoint>
bothFaces(const ObservedOccupancyGrid3D& grid) {
  return facesOf(
      inspectionSurfaceCells(grid, Point3{9.5, 3.0, 2.0}, Point3{11.0, 9.0, 6.0}));
}

TEST(InspectionPassesTest, AWallWithItsFaceNamedHasNoViewpointOnItsFarSide) {
  const ObservedOccupancyGrid3D grid = wallSeenFromBothSides();
  const std::vector<InspectionSurfacePoint> surface = bothFaces(grid);
  const auto far = static_cast<std::size_t>(
      std::ranges::count_if(surface, [](const InspectionSurfacePoint& point) {
        return point.normal.x > 0.0;
      }));
  ASSERT_EQ(far, 24U * 16U);
  ASSERT_EQ(surface.size(), 2U * far);
  InspectionPassConfig config;
  config.face = Vec3{-1.0, 0.0, 0.0};
  const InspectionPlan plan =
      planInspection(grid, surface, {}, {}, {}, kVehicle, config);
  ASSERT_GE(plan.viewpoints.size(), 4U);
  expectClear(grid, plan, config);
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    EXPECT_LT(viewpoint.normal.x, -0.99);
    EXPECT_NEAR(viewpoint.position.x, 10.0 - kDistance, 1.0e-9);
  }
  EXPECT_EQ(plan.other_face_points, far);
  EXPECT_EQ(plan.uncovered_points, 0U);
  // A face named 45 degrees off the wall's is still its face; one named
  // farther off is none of the wall's.
  config.face =
      Vec3{-std::numbers::sqrt2 / 2.0, std::numbers::sqrt2 / 2.0 - 1.0e-9, 0.0};
  EXPECT_FALSE(
      planInspection(grid, surface, {}, {}, {}, kVehicle, config).viewpoints.empty());
  config.face = Vec3{0.0, 1.0, 0.0};
  EXPECT_TRUE(
      planInspection(grid, surface, {}, {}, {}, kVehicle, config).viewpoints.empty());
}

TEST(InspectionPassesTest,
     AWallWithoutAFaceIsPlannedFromBothSidesUntilTheFarOneIsClosed) {
  const ObservedOccupancyGrid3D grid = wallSeenFromBothSides();
  const std::vector<InspectionSurfacePoint> surface = bothFaces(grid);
  const InspectionPassConfig config;
  const auto sides = [](const InspectionPlan& plan) {
    std::size_t near{0U};
    std::size_t far{0U};
    for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
      (viewpoint.normal.x < 0.0 ? near : far) += 1U;
    }
    return std::pair{near, far};
  };
  const InspectionPlan every =
      planInspection(grid, surface, {}, {}, {}, kVehicle, config);
  expectClear(grid, every, config);
  EXPECT_GE(sides(every).first, 4U);
  EXPECT_EQ(sides(every).first, sides(every).second);
  EXPECT_EQ(every.other_face_points, 0U);
  // The far face's way was over the object's bound: closed, its surface is
  // given up and the near face is planned as before.
  const std::vector<Vec3> closed{Vec3{1.0, 0.0, 0.0}};
  const InspectionPlan near =
      planInspection(grid, surface, {}, {}, closed, kVehicle, config);
  EXPECT_EQ(sides(near).first, sides(every).first);
  EXPECT_EQ(sides(near).second, 0U);
  EXPECT_EQ(near.given_up_points, surface.size() / 2U);
  EXPECT_EQ(near.uncovered_points, 0U);
}

TEST(InspectionPassesTest, ABoxIsLookedAtFromItsFourSidesAndItsTopGetsNoViewpoint) {
  // A box 3 x 3 x 3 m standing on the field's floor, room round it and over it.
  const Point3 low{7.0, 4.5, 0.0};
  const Point3 high{10.0, 7.5, 3.0};
  const ObservedOccupancyGrid3D grid = field([&](const Point3& point) {
    return point.x > low.x && point.x < high.x && point.y > low.y && point.y < high.y &&
           point.z < high.z;
  });
  const std::vector<InspectionSurfacePoint> surface =
      facesOf(inspectionSurfaceCells(grid, Point3{low.x - 0.1, low.y - 0.1, low.z},
                                     Point3{high.x + 0.1, high.y + 0.1, high.z + 0.1}));
  const auto top = static_cast<std::size_t>(
      std::ranges::count_if(surface, [](const InspectionSurfacePoint& point) {
        return point.normal.z > 0.99;
      }));
  ASSERT_EQ(top, 10U * 10U);
  for (const double vertical_fov_rad : {1.8326, 0.7731}) {
    InspectionPassConfig config;
    config.camera_vertical_fov_rad = vertical_fov_rad;
    const InspectionPlan plan =
        planInspection(grid, surface, {}, {}, {}, Point3{3.0, 6.0, 1.5}, config);
    expectClear(grid, plan, config);
    std::set<std::pair<int, int>> sides;
    for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
      // No viewpoint over the top: the camera looks along the heading.
      EXPECT_LT(viewpoint.normal.z, 0.99);
      if (std::abs(viewpoint.normal.z) < 0.01 &&
          std::abs(std::abs(viewpoint.normal.x) - std::abs(viewpoint.normal.y)) >
              0.99) {
        sides.insert({static_cast<int>(std::round(viewpoint.normal.x)),
                      static_cast<int>(std::round(viewpoint.normal.y))});
      }
    }
    EXPECT_EQ(sides, (std::set<std::pair<int, int>>{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}));
    EXPECT_EQ(plan.given_up_points, 0U);
    EXPECT_EQ(plan.other_face_points, 0U);
    // What no viewpoint covers is the top and no more than it.
    EXPECT_GE(plan.uncovered_points, top);
    EXPECT_LT(plan.uncovered_points, top + surface.size() / 10U);
  }
  // No way round the box is over its bound: half the perimeter at the
  // approaches' distance and the box's height.
  const InspectionPassConfig config;
  const InspectionWay way{low, high, config.distance_m};
  EXPECT_DOUBLE_EQ(way.boundM(), 2.0 * (6.0 + 6.0) + 3.0);
  const double reach = config.distance_m + config.approach_m;
  EXPECT_LT((3.0 + 2.0 * reach) + (3.0 + 2.0 * reach) + 3.0, way.boundM());
}

TEST(InspectionPassesTest, NoViewpointStandsOverTheSurface) {
  // A box 3 x 3 x 3 m on the field's floor with a parapet half a metre thick
  // and 1.5 m high along one edge of its top: the parapet's face that looks
  // across the top would be looked at from over the box (r5603: a cell the
  // stereo memory laid over the top's corner, its viewpoint raised over the
  // box, the vehicle at rest a hand over the top).
  const Point3 low{7.0, 4.5, 0.0};
  const Point3 high{10.0, 7.5, 3.0};
  const ObservedOccupancyGrid3D grid = field([&](const Point3& point) {
    const bool box = point.x > low.x && point.x < high.x && point.y > low.y &&
                     point.y < high.y && point.z < high.z;
    const bool parapet = point.x > low.x && point.x < high.x && point.y > low.y &&
                         point.y < low.y + 0.5 && point.z > high.z &&
                         point.z < high.z + 1.5;
    return box || parapet;
  });
  const std::vector<InspectionSurfacePoint> surface =
      facesOf(inspectionSurfaceCells(grid, Point3{low.x - 0.1, low.y - 0.1, low.z},
                                     Point3{high.x + 0.1, high.y + 0.1, high.z + 1.6}));
  const InspectionPassConfig config;
  const InspectionPlan plan =
      planInspection(grid, surface, {}, {}, {}, Point3{3.0, 6.0, 1.5}, config);
  ASSERT_FALSE(plan.viewpoints.empty());
  bool parapet_seen{false};
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    parapet_seen = parapet_seen || viewpoint.surface.z > high.z + 0.5;
    for (const InspectionSurfacePoint& point : surface) {
      EXPECT_GE(std::hypot(point.point.x - viewpoint.position.x,
                           point.point.y - viewpoint.position.y),
                config.clearance_m);
    }
  }
  // The parapet is still looked at from beside the box, where nothing of the
  // surface lies under the vehicle.
  EXPECT_TRUE(parapet_seen);
}

// The range to the object is read on the scan's own returns: to the face the
// vehicle looks at, not to a return or two short of it, and not to what
// stands outside the box.
TEST(InspectionPassesTest, TheRangeIsToTheFaceTheScanReturnsFrom) {
  const Point3 origin{0.0, 0.0, 1.0};
  const Point3 box_minimum{2.0, -1.5, 0.0};
  const Point3 box_maximum{5.0, 1.5, 3.0};
  std::vector<Point3> returns;
  returns.reserve(1024U);
  for (int row = 0; row <= 30; ++row) {
    for (int column = 0; column <= 30; ++column) {
      returns.push_back(Point3{2.0, -1.5 + 0.1 * column, 0.1 * row});
    }
  }
  // Two returns short of the face inside the box's margin, and a wall nearer
  // than the object outside it.
  returns.push_back(Point3{1.8, 0.0, 1.0});
  returns.push_back(Point3{1.85, 0.1, 1.0});
  for (int column = 0; column <= 30; ++column) {
    returns.push_back(Point3{1.0, -3.0 - 0.1 * column, 1.0});
  }
  const double range =
      inspectionRange(returns, origin, box_minimum, box_maximum, 0.25).value_or(0.0);
  EXPECT_GE(range, 2.0);
  EXPECT_LE(range, 2.05);
  EXPECT_FALSE(inspectionRange(returns, origin, Point3{-9.0, -9.0, 0.0},
                               Point3{-6.0, -6.0, 3.0}, 0.25)
                   .has_value());
}

// Specification K132: a viewpoint the vehicle rested at with the scan's range
// off the distance is set where the range says the distance is, whatever the
// memory holds in front of the surface, and never inside the clearance law.
TEST(InspectionPassesTest, AViewpointIsSetAgainWhereTheScansRangeSaysTheDistanceIs) {
  // The memory holds the wall half a metre nearer than it stands (cells in
  // front of its face): the face is at x 8.0, the memory's at 7.5.
  const ObservedOccupancyGrid3D grid =
      field([](const Point3& point) { return point.x >= 7.5; });
  const InspectionPassConfig config;
  const InspectionViewpoint viewpoint{.position = Point3{6.0, 6.0, 4.0},
                                      .approach = Point3{3.5, 6.0, 4.0},
                                      .surface = Point3{7.5, 6.0, 4.0},
                                      .normal = Vec3{-1.0, 0.0, 0.0}};
  // The vehicle rested 0.2 m short of the viewpoint and a little beside it;
  // its scan reads the face 2.2 m off.
  const Point3 vehicle{5.8, 6.1, 4.0};
  const std::optional<InspectionViewpoint> again =
      inspectionViewpointByRange(grid, viewpoint, vehicle, 2.2, config);
  const InspectionViewpoint set = again.value_or(InspectionViewpoint{});
  ASSERT_TRUE(again.has_value());
  EXPECT_NEAR(set.position.x, 8.0 - config.distance_m, 1.0e-9);
  EXPECT_NEAR(set.position.y, viewpoint.position.y, 1.0e-9);
  EXPECT_NEAR(set.position.z, viewpoint.position.z, 1.0e-9);
  EXPECT_NEAR(set.approach.x, set.position.x - config.approach_m, 1.0e-9);
  EXPECT_GE(occupiedDistance(grid, set.position, 3.0), config.clearance_m);
  // A vehicle that rested too near is set farther out.
  EXPECT_NEAR(
      inspectionViewpointByRange(grid, viewpoint, Point3{6.9, 6.0, 4.0}, 1.1, config)
          .value_or(InspectionViewpoint{})
          .position.x,
      8.0 - config.distance_m, 1.0e-9);
  // A range that would set the vehicle inside the clearance law of what the
  // memory holds sets nothing, and neither does a surface that looks up.
  EXPECT_FALSE(
      inspectionViewpointByRange(grid, viewpoint, vehicle, 3.0, config).has_value());
  InspectionViewpoint up = viewpoint;
  up.normal = Vec3{0.0, 0.0, 1.0};
  EXPECT_FALSE(inspectionViewpointByRange(grid, up, vehicle, 2.2, config).has_value());
}

// Specification K132: the range asks for the viewpoint again a quarter metre
// too near, where the vehicle may stand nearer than the range says, and 0.35 m
// too far, where it stands no farther than the range says.
TEST(InspectionPassesTest, TheRangeAsksForTheViewpointAgainSoonerTooNearThanTooFar) {
  const InspectionPassConfig config;
  EXPECT_FALSE(inspectionRangeOffDistance(kDistance, config));
  EXPECT_FALSE(inspectionRangeOffDistance(kDistance - 0.24, config));
  EXPECT_TRUE(inspectionRangeOffDistance(kDistance - 0.26, config));
  // 0.30 m too far was flown again at half the tolerance (r5752: 21 viewpoints
  // of 88, a frame 18.1 s); it is within the frame's tolerance by the truth.
  EXPECT_FALSE(inspectionRangeOffDistance(kDistance + 0.30, config));
  EXPECT_FALSE(inspectionRangeOffDistance(kDistance + 0.34, config));
  EXPECT_TRUE(inspectionRangeOffDistance(kDistance + 0.36, config));
  // The trigger follows the command's distance and the frame's tolerance.
  InspectionPassConfig wide = config;
  wide.distance_m = 2.0;
  wide.range_tolerance_m = 0.8;
  EXPECT_FALSE(inspectionRangeOffDistance(2.0 + 0.64, wide));
  EXPECT_TRUE(inspectionRangeOffDistance(2.0 + 0.66, wide));
  EXPECT_TRUE(inspectionRangeOffDistance(2.0 - 0.41, wide));
}

// A surface cell the mission's planes do not reach yet is held at its centre,
// not at its face on the open side: the surface runs somewhere through an
// occupied cell, and a viewpoint the distance out from the face stood up to a
// voxel too far (r5735, r5737: the scan's range then asked for the viewpoint
// again). The viewpoint set from it stands the distance from the centre and
// outside the clearance law.
TEST(InspectionPassesTest, ASurfaceCellWithNoPlaneIsHeldAtItsCentre) {
  const ObservedOccupancyGrid3D grid =
      field([](const Point3& point) { return point.x > 10.0 && point.x < 10.5; });
  const std::vector<InspectionSurfaceCell> cells =
      inspectionSurfaceCells(grid, Point3{9.5, 3.0, 2.0}, Point3{10.2, 9.0, 6.0});
  std::vector<InspectionSurfacePoint> surface;
  for (const InspectionSurfaceCell& cell : cells) {
    const std::optional<InspectionSurfacePoint> held =
        inspectionSurfacePointWithoutPlane(cell);
    ASSERT_TRUE(held.has_value());
    const InspectionSurfacePoint point = held.value_or(InspectionSurfacePoint{});
    EXPECT_DOUBLE_EQ(point.point.x, cell.center.x);
    EXPECT_DOUBLE_EQ(point.point.y, cell.center.y);
    EXPECT_DOUBLE_EQ(point.point.z, cell.center.z);
    EXPECT_DOUBLE_EQ(point.normal.x, -1.0);
    EXPECT_DOUBLE_EQ(point.normal.y, 0.0);
    EXPECT_DOUBLE_EQ(point.normal.z, 0.0);
    surface.push_back(point);
  }
  ASSERT_FALSE(surface.empty());
  // The wall's first layer of cells: its face at x 10.0, its centres at 10.125.
  EXPECT_DOUBLE_EQ(surface.front().point.x, 10.125);
  const InspectionPassConfig config;
  const InspectionPlan plan =
      planInspection(grid, surface, {}, {}, {}, kVehicle, config);
  EXPECT_EQ(plan.uncovered_points, 0U);
  ASSERT_FALSE(plan.viewpoints.empty());
  expectClear(grid, plan, config);
  for (const InspectionViewpoint& viewpoint : plan.viewpoints) {
    EXPECT_NEAR(viewpoint.position.x, 10.125 - kDistance, 1.0e-9);
  }
  // A cell with no side it is seen from (free on two opposite sides) has no
  // point.
  EXPECT_FALSE(inspectionSurfacePointWithoutPlane(
                   InspectionSurfaceCell{Point3{1.0, 1.0, 1.0}, Vec3{0.0, 0.0, 0.0}})
                   .has_value());
  // A corner's cell, open on two sides: the normal between them.
  const std::optional<InspectionSurfacePoint> corner =
      inspectionSurfacePointWithoutPlane(
          InspectionSurfaceCell{Point3{1.0, 1.0, 1.0}, Vec3{-1.0, -1.0, 0.0}});
  ASSERT_TRUE(corner.has_value());
  EXPECT_NEAR(corner.value_or(InspectionSurfacePoint{}).normal.x, -std::sqrt(0.5),
              1.0e-12);
  EXPECT_NEAR(corner.value_or(InspectionSurfacePoint{}).normal.y, -std::sqrt(0.5),
              1.0e-12);
}

TEST(InspectionPassesTest, AWayLongerThanTheObjectsSizeIsReadOnceAFrameIsTaken) {
  // The wall of r5439 and of the accepted flights, at 1.5 m: 27 m round the
  // box grown by the distance and 4 m of height.
  InspectionWay way{Point3{2.0, 39.0, 10.0}, Point3{8.0, 40.5, 14.0}, kDistance};
  EXPECT_DOUBLE_EQ(way.boundM(), 31.0);
  const Point3 hall{5.0, 37.5, 12.0};
  const Point3 behind{5.0, 44.5, 12.0};
  way.moved(Point3{13.7, 23.0, 12.3});
  way.moved(hall);
  // The entry: before the first frame no way is read, however long the route
  // (r5496: 107.8 m to the first viewpoint).
  EXPECT_FALSE(way.lengthM(behind, 107.8, 2.0).has_value());
  EXPECT_DOUBLE_EQ(way.flownM(), 0.0);
  way.framed(hall);
  // A neighbour of the face: the longest of the accepted flights' was 6.09 m.
  const std::optional<double> neighbour =
      way.lengthM(Point3{6.5, 35.0, 12.0}, 6.09, 2.0);
  ASSERT_TRUE(neighbour.has_value());
  EXPECT_LE(neighbour.value_or(way.boundM() + 1.0), way.boundM());
  // The far face from the hall: 38.72 m by the route (r5439, index 14).
  EXPECT_GT(way.lengthM(behind, 38.72, 2.0).value_or(0.0), way.boundM());
  // What the vehicle flew toward it while the route was read counts with what
  // is left: two metres on, the way is no shorter.
  way.moved(Point3{7.0, 37.5, 12.0});
  EXPECT_DOUBLE_EQ(way.flownM(), 2.0);
  EXPECT_DOUBLE_EQ(way.lengthM(behind, 36.72, 2.0).value_or(0.0), 38.72);
  // A length that is no route to this goal: none yet, or shorter than the
  // straight line (the planner's word on the goal before).
  EXPECT_FALSE(
      way.lengthM(behind, std::numeric_limits<double>::quiet_NaN(), 2.0).has_value());
  EXPECT_FALSE(way.lengthM(behind, 1.2, 2.0).has_value());
  // The next frame starts the measure again.
  way.framed(Point3{7.0, 37.5, 12.0});
  EXPECT_DOUBLE_EQ(way.flownM(), 0.0);
}

} // namespace
} // namespace drone_city_nav

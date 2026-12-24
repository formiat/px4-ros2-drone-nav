#include "inspection_passes.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <numeric>
#include <optional>
#include <tuple>

namespace drone_city_nav {
namespace {

[[nodiscard]] Point3 along(const Point3& point, const Vec3& direction,
                           const double length) {
  return Point3{point.x + length * direction.x, point.y + length * direction.y,
                point.z + length * direction.z};
}

[[nodiscard]] double dot(const Vec3& lhs, const Vec3& rhs) noexcept {
  return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
}

[[nodiscard]] Vec3 between(const Point3& from, const Point3& to) noexcept {
  return Vec3{to.x - from.x, to.y - from.y, to.z - from.z};
}

[[nodiscard]] Vec3 cross(const Vec3& lhs, const Vec3& rhs) noexcept {
  return Vec3{lhs.y * rhs.z - lhs.z * rhs.y, lhs.z * rhs.x - lhs.x * rhs.z,
              lhs.x * rhs.y - lhs.y * rhs.x};
}

[[nodiscard]] int cellAlong(const double value, const double origin,
                            const double resolution) {
  return static_cast<int>(std::floor((value - origin) / resolution));
}

// The first and the last cell along an axis whose centre lies inside
// [minimum, maximum].
[[nodiscard]] int firstCellInside(const double minimum, const double origin,
                                  const double resolution) {
  return static_cast<int>(std::ceil((minimum - origin) / resolution - 0.5));
}

[[nodiscard]] int lastCellInside(const double maximum, const double origin,
                                 const double resolution) {
  return static_cast<int>(std::floor((maximum - origin) / resolution - 0.5));
}

[[nodiscard]] bool occupiedAt(const ObservedOccupancyGrid3D& grid,
                              const Point3& point) {
  const std::optional<GridIndex3D> cell = grid.worldToCell(point);
  return cell.has_value() && grid.isOccupied(*cell);
}

// The distance from a point to the nearest occupied cell's centre within
// `reach_m` of it whose height above the point lies in [low_m, high_m], or
// `reach_m` when there is none.
[[nodiscard]] double occupiedDistanceBetween(const ObservedOccupancyGrid3D& grid,
                                             const Point3& point, const double reach_m,
                                             const double low_m, const double high_m) {
  const GridBounds3D& bounds = grid.bounds();
  const double resolution = bounds.resolution_m;
  const int cx = cellAlong(point.x, bounds.origin_x, resolution);
  const int cy = cellAlong(point.y, bounds.origin_y, resolution);
  const int cz = cellAlong(point.z, bounds.origin_z, resolution);
  const int reach_cells = static_cast<int>(std::ceil(reach_m / resolution));
  double nearest = reach_m;
  for (int z = cz - reach_cells; z <= cz + reach_cells; ++z) {
    for (int y = cy - reach_cells; y <= cy + reach_cells; ++y) {
      for (int x = cx - reach_cells; x <= cx + reach_cells; ++x) {
        const GridIndex3D cell{x, y, z};
        if (grid.contains(cell) && grid.isOccupied(cell)) {
          const Point3 center = grid.cellCenter(cell);
          if (center.z - point.z >= low_m && center.z - point.z <= high_m) {
            nearest = std::min(nearest, distance3D(center, point));
          }
        }
      }
    }
  }
  return nearest;
}

// The viewpoint and its approach stand in the grid, in nothing occupied; the
// viewpoint as far from what stands beside it (the cells at the envelope's
// height) as from the surface it looks at, within a voxel, and outside the
// clearance law of every cell, the floor's and the ceiling's too; every point
// of the approach outside the clearance law.
[[nodiscard]] bool viewpointClear(const ObservedOccupancyGrid3D& grid,
                                  const InspectionViewpoint& viewpoint,
                                  const InspectionPassConfig& config) {
  const double resolution = grid.bounds().resolution_m;
  if (!grid.worldToCell(viewpoint.position).has_value() ||
      !grid.worldToCell(viewpoint.approach).has_value()) {
    return false;
  }
  const double beside = occupiedDistanceBetween(
      grid, viewpoint.position, config.distance_m + 2.0 * resolution,
      -config.envelope_lower_m - 0.5 * resolution,
      config.envelope_upper_m + 0.5 * resolution);
  if (occupiedAt(grid, viewpoint.position) ||
      occupiedDistance(grid, viewpoint.position, config.clearance_m + resolution) <
          config.clearance_m ||
      beside < std::max(config.distance_m - resolution, config.clearance_m) ||
      beside > config.distance_m + resolution) {
    return false;
  }
  const int steps = static_cast<int>(std::ceil(config.approach_m / resolution));
  for (int step = 1; step <= steps; ++step) {
    const Point3 point =
        along(viewpoint.position, viewpoint.normal, config.approach_m * step / steps);
    if (occupiedAt(grid, point) ||
        occupiedDistance(grid, point, config.clearance_m + resolution) <
            config.clearance_m) {
      return false;
    }
  }
  return true;
}

// Within 45 degrees of the normal.
constexpr double kFacing{0.5 * std::numbers::sqrt2};

// The place stands over the surface or under it: a surface point within the
// clearance law of it in plan. The planner's law is horizontal at the
// envelope's height and a vehicle at rest inside a goal's capture radius is
// acknowledged where it stands, so a viewpoint over the object leaves the
// vehicle over a surface with nothing held under it (r5603: a viewpoint
// raised a metre over the box's top from a cell laid over its corner, the
// vehicle at rest 0.65 m under it, its foot 0.12 m over the top by the truth).
[[nodiscard]] bool overSurface(const std::span<const InspectionSurfacePoint> surface,
                               const Point3& place, const double clearance_m) {
  return std::ranges::any_of(surface, [&](const InspectionSurfacePoint& point) {
    return std::hypot(point.point.x - place.x, point.point.y - place.y) < clearance_m;
  });
}

// The camera, level at the viewpoint and facing the surface, has the
// viewpoint's own surface point in its field: the line to it is the normal
// reversed, and its slope is within the field's half height.
[[nodiscard]] bool surfaceInField(const Vec3& normal,
                                  const InspectionPassConfig& config) {
  return std::abs(normal.z) <= std::tan(0.5 * config.camera_vertical_fov_rad) *
                                   std::hypot(normal.x, normal.y);
}

// The frame's footprint on a surface the camera faces from the distance: its
// field, within 45 degrees of the normal and within the range tolerance,
// shrunk to the share a viewpoint is taken to cover.
struct Footprint {
  double half_width{0.0};
  double half_height{0.0};
  double radius{0.0};
};

[[nodiscard]] Footprint footprintOf(const InspectionPassConfig& config) {
  const double distance = config.distance_m;
  const double reach = distance + config.range_tolerance_m;
  return Footprint{
      .half_width = config.footprint_share * distance *
                    std::tan(0.5 * config.camera_horizontal_fov_rad),
      .half_height = config.footprint_share * distance *
                     std::tan(0.5 * config.camera_vertical_fov_rad),
      .radius = config.footprint_share *
                std::min(distance, std::sqrt(reach * reach - distance * distance))};
}

// A viewpoint's footprint, centred on its surface point, holds another.
[[nodiscard]] bool footprintCovers(const Footprint& footprint,
                                   const InspectionViewpoint& viewpoint,
                                   const InspectionSurfacePoint& other,
                                   const InspectionPassConfig& config) {
  if (dot(other.normal, viewpoint.normal) < kFacing) {
    return false;
  }
  // The camera's axes on the surface: horizontal, and up along it.
  Vec3 horizontal = cross(Vec3{0.0, 0.0, 1.0}, viewpoint.normal);
  double length = std::sqrt(dot(horizontal, horizontal));
  if (length < 1.0e-6) {
    horizontal = Vec3{1.0, 0.0, 0.0};
    length = 1.0;
  }
  horizontal =
      Vec3{horizontal.x / length, horizontal.y / length, horizontal.z / length};
  const Vec3 up = cross(viewpoint.normal, horizontal);
  const Vec3 offset = between(viewpoint.surface, other.point);
  const double across = dot(offset, horizontal);
  const double upward = dot(offset, up);
  return std::abs(dot(offset, viewpoint.normal)) <= config.range_tolerance_m &&
         std::abs(across) <= footprint.half_width &&
         std::abs(upward) <= footprint.half_height &&
         std::hypot(across, upward) <= footprint.radius;
}

// A frame saw a surface point: the camera, raised by its height over where the
// frame was taken and level along its heading, within the range tolerance of
// the distance from the point, its line within 45 degrees of the normal, the
// point in the field shrunk to the share (tools/inspection_coverage.py's test
// but the line of sight).
[[nodiscard]] bool framed(const InspectionFrame& frame,
                          const InspectionSurfacePoint& point,
                          const InspectionPassConfig& config) {
  const Vec3 line = between(Point3{frame.position.x, frame.position.y,
                                   frame.position.z + config.camera_height_m},
                            point.point);
  const double distance = std::sqrt(dot(line, line));
  const double ahead =
      line.x * std::cos(frame.yaw_rad) + line.y * std::sin(frame.yaw_rad);
  const double left =
      -line.x * std::sin(frame.yaw_rad) + line.y * std::cos(frame.yaw_rad);
  return ahead > 0.0 &&
         std::abs(distance - config.distance_m) <= config.range_tolerance_m &&
         -dot(line, point.normal) >= kFacing * distance &&
         std::abs(left) <= config.footprint_share *
                               std::tan(0.5 * config.camera_horizontal_fov_rad) *
                               ahead &&
         std::abs(line.z) <= config.footprint_share *
                                 std::tan(0.5 * config.camera_vertical_fov_rad) * ahead;
}

} // namespace

std::optional<InspectionSurfacePoint>
inspectionSurfacePointWithoutPlane(const InspectionSurfaceCell& cell) {
  const Vec3& side = cell.open_side;
  const double length = std::hypot(side.x, side.y, side.z);
  if (!(length > 0.0)) {
    return std::nullopt;
  }
  return InspectionSurfacePoint{
      .point = cell.center,
      .normal = Vec3{side.x / length, side.y / length, side.z / length}};
}

std::vector<InspectionSurfaceCell>
inspectionSurfaceCells(const ObservedOccupancyGrid3D& grid, const Point3& box_minimum,
                       const Point3& box_maximum) {
  const GridBounds3D& bounds = grid.bounds();
  const double resolution = bounds.resolution_m;
  const int x0 =
      std::max(0, firstCellInside(box_minimum.x, bounds.origin_x, resolution));
  const int y0 =
      std::max(0, firstCellInside(box_minimum.y, bounds.origin_y, resolution));
  const int z0 =
      std::max(0, firstCellInside(box_minimum.z, bounds.origin_z, resolution));
  const int x1 = std::min(bounds.width_cells - 1,
                          lastCellInside(box_maximum.x, bounds.origin_x, resolution));
  const int y1 = std::min(bounds.height_cells - 1,
                          lastCellInside(box_maximum.y, bounds.origin_y, resolution));
  const int z1 = std::min(bounds.depth_cells - 1,
                          lastCellInside(box_maximum.z, bounds.origin_z, resolution));
  constexpr std::array<std::array<int, 3>, 6> kFaces{
      {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
  std::vector<InspectionSurfaceCell> cells;
  for (int z = z0; z <= z1; ++z) {
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const GridIndex3D cell{x, y, z};
        if (!grid.isOccupied(cell)) {
          continue;
        }
        Vec3 open_side{};
        bool open{false};
        for (const auto& [dx, dy, dz] : kFaces) {
          const GridIndex3D neighbour{x + dx, y + dy, z + dz};
          if (grid.contains(neighbour) && grid.isKnownFree(neighbour)) {
            open_side = Vec3{open_side.x + dx, open_side.y + dy, open_side.z + dz};
            open = true;
          }
        }
        if (open) {
          cells.push_back(InspectionSurfaceCell{grid.cellCenter(cell), open_side});
        }
      }
    }
  }
  return cells;
}

std::optional<Point3> inspectionEntry(const Point3& volume_minimum,
                                      const Point3& volume_maximum,
                                      const Point3& vehicle, const double capture_m) {
  const Point3 entry{std::clamp(vehicle.x, volume_minimum.x, volume_maximum.x),
                     std::clamp(vehicle.y, volume_minimum.y, volume_maximum.y),
                     std::clamp(vehicle.z, volume_minimum.z, volume_maximum.z)};
  if (distance3D(entry, vehicle) <= capture_m) {
    return std::nullopt;
  }
  return entry;
}

double inspectionHeadingError(const InspectionViewpoint& viewpoint,
                              const double yaw_rad) noexcept {
  return std::abs(
      std::remainder(yaw_rad - std::atan2(-viewpoint.normal.y, -viewpoint.normal.x),
                     2.0 * std::numbers::pi));
}

std::optional<InspectionViewpoint>
inspectionViewpointByRange(const ObservedOccupancyGrid3D& grid,
                           const InspectionViewpoint& viewpoint, const Point3& vehicle,
                           const double range_m, const InspectionPassConfig& config) {
  const double level = std::hypot(viewpoint.normal.x, viewpoint.normal.y);
  if (!(level > 0.0) || !std::isfinite(range_m)) {
    return std::nullopt;
  }
  const Vec3 out{viewpoint.normal.x / level, viewpoint.normal.y / level, 0.0};
  const double rested = dot(between(viewpoint.position, vehicle), out);
  InspectionViewpoint again = viewpoint;
  again.position =
      along(viewpoint.position, out, rested - (range_m - config.distance_m));
  again.approach = along(again.position, viewpoint.normal, config.approach_m);
  const double resolution = grid.bounds().resolution_m;
  const int steps = static_cast<int>(std::ceil(config.approach_m / resolution));
  for (int step = 0; step <= steps; ++step) {
    const Point3 point =
        along(again.position, viewpoint.normal, config.approach_m * step / steps);
    if (!grid.worldToCell(point).has_value() || occupiedAt(grid, point) ||
        occupiedDistance(grid, point, config.clearance_m + resolution) <
            config.clearance_m) {
      return std::nullopt;
    }
  }
  return again;
}

bool inspectionRangeOffDistance(const double range_m,
                                const InspectionPassConfig& config) noexcept {
  // The second rest at a viewpoint stands off the first by this much at the
  // 5th percentile (r5752, r5735, r5737, r5726: -0.13 to -0.16 m).
  constexpr double kArrivalScatterM{0.15};
  const double excess = range_m - config.distance_m;
  return excess > config.range_tolerance_m - kArrivalScatterM ||
         excess < -0.5 * config.range_tolerance_m;
}

std::optional<double> inspectionRange(const std::span<const Point3> returns,
                                      const Point3& origin, const Point3& box_minimum,
                                      const Point3& box_maximum,
                                      const double margin_m) {
  std::vector<double> ranges;
  for (const Point3& point : returns) {
    if (point.x >= box_minimum.x - margin_m && point.x <= box_maximum.x + margin_m &&
        point.y >= box_minimum.y - margin_m && point.y <= box_maximum.y + margin_m &&
        point.z >= box_minimum.z - margin_m && point.z <= box_maximum.z + margin_m) {
      ranges.push_back(
          std::hypot(point.x - origin.x, point.y - origin.y, point.z - origin.z));
    }
  }
  if (ranges.empty()) {
    return std::nullopt;
  }
  const auto twentieth =
      ranges.begin() + static_cast<std::ptrdiff_t>(ranges.size() / 20U);
  std::nth_element(ranges.begin(), twentieth, ranges.end());
  return *twentieth;
}

double occupiedDistance(const ObservedOccupancyGrid3D& grid, const Point3& point,
                        const double reach_m) {
  return occupiedDistanceBetween(grid, point, reach_m, -reach_m, reach_m);
}

InspectionPlan planInspection(const ObservedOccupancyGrid3D& grid,
                              const std::span<const InspectionSurfacePoint> surface,
                              const std::span<const InspectionFrame> frames,
                              const std::span<const InspectionViewpoint> flown,
                              const std::span<const Vec3> closed, const Point3& vehicle,
                              const InspectionPassConfig& config) {
  InspectionPlan plan;
  plan.surface_points = surface.size();
  const double distance = config.distance_m;
  const Footprint footprint = footprintOf(config);
  std::vector<bool> covered(surface.size(), false);
  for (std::size_t index = 0U; index < surface.size(); ++index) {
    const InspectionSurfacePoint& point = surface[index];
    // Left out: not on the named face; seen by a frame taken; given up, on a
    // face closed for its way or in the footprints of two viewpoints flown.
    std::size_t* left_out{nullptr};
    if (config.face.has_value() && dot(point.normal, *config.face) < kFacing) {
      left_out = &plan.other_face_points;
    } else if (std::ranges::any_of(frames, [&](const InspectionFrame& frame) {
                 return framed(frame, point, config);
               })) {
      left_out = &plan.framed_points;
    } else if (std::ranges::any_of(closed,
                                   [&point](const Vec3& face) {
                                     return dot(point.normal, face) >= kFacing;
                                   }) ||
               std::ranges::count_if(flown, [&](const InspectionViewpoint& viewpoint) {
                 return footprintCovers(footprint, viewpoint, point, config);
               }) >= 2) {
      left_out = &plan.given_up_points;
    }
    if (left_out != nullptr) {
      covered[index] = true;
      ++*left_out;
    }
  }
  // The surface row by row from the top, each along x then y: the frames
  // follow one another as a sweep does.
  std::vector<std::size_t> order(surface.size());
  std::iota(order.begin(), order.end(), std::size_t{0U});
  std::ranges::sort(order, [&surface](const std::size_t lhs, const std::size_t rhs) {
    const Point3& a = surface[lhs].point;
    const Point3& b = surface[rhs].point;
    return std::tuple{-a.z, a.x, a.y} < std::tuple{-b.z, b.x, b.y};
  });
  std::vector<InspectionViewpoint> chosen;
  const Vec3 lowered{0.0, 0.0, -config.camera_height_m};
  for (const std::size_t index : order) {
    if (covered[index]) {
      continue;
    }
    const InspectionSurfacePoint& seed = surface[index];
    if (!surfaceInField(seed.normal, config) ||
        overSurface(surface, along(seed.point, seed.normal, distance),
                    config.clearance_m)) {
      continue;
    }
    // The viewpoint level with the seed, or, where that one does not stand
    // clear, the lowest over it that does while the seed stays in its frame's
    // footprint: over a floor the camera looks at the surface's foot from as
    // low as the clearance law lets the vehicle stand.
    std::optional<InspectionViewpoint> clear;
    for (double raise = 0.0; !clear.has_value() && raise <= footprint.half_height;
         raise += grid.bounds().resolution_m) {
      const Point3 looked{seed.point.x, seed.point.y, seed.point.z + raise};
      const InspectionViewpoint viewpoint{
          .position = along(along(looked, seed.normal, distance), lowered, 1.0),
          .approach = along(along(looked, seed.normal, distance + config.approach_m),
                            lowered, 1.0),
          .surface = looked,
          .normal = seed.normal};
      if (viewpointClear(grid, viewpoint, config)) {
        clear = viewpoint;
      }
    }
    if (!clear.has_value()) {
      continue;
    }
    const InspectionViewpoint& viewpoint = *clear;
    chosen.push_back(viewpoint);
    for (std::size_t other = 0U; other < surface.size(); ++other) {
      covered[other] = covered[other] ||
                       footprintCovers(footprint, viewpoint, surface[other], config);
    }
  }
  plan.uncovered_points = static_cast<std::size_t>(std::ranges::count(covered, false));
  Point3 from = vehicle;
  while (!chosen.empty()) {
    const auto next = std::ranges::min_element(
        chosen, {}, [&from](const InspectionViewpoint& viewpoint) {
          return std::hypot(viewpoint.approach.x - from.x,
                            viewpoint.approach.y - from.y,
                            viewpoint.approach.z - from.z);
        });
    from = next->position;
    plan.viewpoints.push_back(*next);
    chosen.erase(next);
  }
  return plan;
}

InspectionWay::InspectionWay(const Point3& box_minimum, const Point3& box_maximum,
                             const double distance_m)
    : bound_m_{2.0 * ((box_maximum.x - box_minimum.x + 2.0 * distance_m) +
                      (box_maximum.y - box_minimum.y + 2.0 * distance_m)) +
               (box_maximum.z - box_minimum.z)} {
}

void InspectionWay::moved(const Point3& position) noexcept {
  if (measured_ && position_known_) {
    flown_m_ += distance3D(position_, position);
  }
  position_ = position;
  position_known_ = true;
}

void InspectionWay::framed(const Point3& position) noexcept {
  measured_ = true;
  flown_m_ = 0.0;
  position_ = position;
  position_known_ = true;
}

std::optional<double> InspectionWay::lengthM(const Point3& goal,
                                             const double route_remaining_m,
                                             const double capture_m) const noexcept {
  if (!measured_ || !position_known_ || !std::isfinite(route_remaining_m) ||
      route_remaining_m < distance3D(position_, goal) - capture_m) {
    return std::nullopt;
  }
  return flown_m_ + route_remaining_m;
}

} // namespace drone_city_nav

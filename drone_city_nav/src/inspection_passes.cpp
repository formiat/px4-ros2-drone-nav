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

[[nodiscard]] bool occupiedAt(const ObservedOccupancyGrid3D& grid,
                              const Point3& point) {
  const std::optional<GridIndex3D> cell = grid.worldToCell(point);
  return cell.has_value() && grid.isOccupied(*cell);
}

// The viewpoint and its approach stand in the grid, in nothing occupied; the
// viewpoint as far from the memory's surfaces as from the one it looks at,
// within a voxel; every point of the approach outside the clearance law.
[[nodiscard]] bool viewpointClear(const ObservedOccupancyGrid3D& grid,
                                  const InspectionViewpoint& viewpoint,
                                  const InspectionPassConfig& config) {
  const double resolution = grid.bounds().resolution_m;
  if (!grid.worldToCell(viewpoint.position).has_value() ||
      !grid.worldToCell(viewpoint.approach).has_value()) {
    return false;
  }
  const double nearest =
      occupiedDistance(grid, viewpoint.position, config.distance_m + 2.0 * resolution);
  if (occupiedAt(grid, viewpoint.position) ||
      nearest < std::max(config.distance_m - resolution, config.clearance_m) ||
      nearest > config.distance_m + resolution) {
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

} // namespace

std::vector<InspectionSurfaceCell>
inspectionSurfaceCells(const ObservedOccupancyGrid3D& grid, const Point3& box_minimum,
                       const Point3& box_maximum) {
  const GridBounds3D& bounds = grid.bounds();
  const double resolution = bounds.resolution_m;
  const int x0 = std::max(0, cellAlong(box_minimum.x, bounds.origin_x, resolution));
  const int y0 = std::max(0, cellAlong(box_minimum.y, bounds.origin_y, resolution));
  const int z0 = std::max(0, cellAlong(box_minimum.z, bounds.origin_z, resolution));
  const int x1 = std::min(bounds.width_cells - 1,
                          cellAlong(box_maximum.x, bounds.origin_x, resolution));
  const int y1 = std::min(bounds.height_cells - 1,
                          cellAlong(box_maximum.y, bounds.origin_y, resolution));
  const int z1 = std::min(bounds.depth_cells - 1,
                          cellAlong(box_maximum.z, bounds.origin_z, resolution));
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

double occupiedDistance(const ObservedOccupancyGrid3D& grid, const Point3& point,
                        const double reach_m) {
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
          nearest = std::min(nearest, std::hypot(center.x - point.x, center.y - point.y,
                                                 center.z - point.z));
        }
      }
    }
  }
  return nearest;
}

InspectionPlan planInspection(const ObservedOccupancyGrid3D& grid,
                              const std::span<const InspectionSurfacePoint> surface,
                              const Point3& vehicle,
                              const InspectionPassConfig& config) {
  InspectionPlan plan;
  plan.surface_points = surface.size();
  const double distance = config.distance_m;
  const double tolerance = config.range_tolerance_m;
  const double share = config.footprint_share;
  // The frame's footprint on a surface the camera faces from the distance:
  // its field, within 45 degrees of the normal and within the range tolerance.
  const double half_width =
      share * distance * std::tan(0.5 * config.camera_horizontal_fov_rad);
  const double half_height =
      share * distance * std::tan(0.5 * config.camera_vertical_fov_rad);
  const double radius =
      share *
      std::min(distance, std::sqrt((distance + tolerance) * (distance + tolerance) -
                                   distance * distance));
  const double facing = std::cos(0.25 * std::numbers::pi);
  // The surface row by row from the top, each along x then y: the frames
  // follow one another as a sweep does.
  std::vector<std::size_t> order(surface.size());
  std::iota(order.begin(), order.end(), std::size_t{0U});
  std::ranges::sort(order, [&surface](const std::size_t lhs, const std::size_t rhs) {
    const Point3& a = surface[lhs].point;
    const Point3& b = surface[rhs].point;
    return std::tuple{-a.z, a.x, a.y} < std::tuple{-b.z, b.x, b.y};
  });
  std::vector<bool> covered(surface.size(), false);
  std::vector<InspectionViewpoint> chosen;
  for (const std::size_t index : order) {
    if (covered[index]) {
      continue;
    }
    const InspectionSurfacePoint& seed = surface[index];
    const InspectionViewpoint viewpoint{
        .position = along(seed.point, seed.normal, distance),
        .approach = along(seed.point, seed.normal, distance + config.approach_m),
        .surface = seed.point,
        .normal = seed.normal};
    if (!viewpointClear(grid, viewpoint, config)) {
      continue;
    }
    chosen.push_back(viewpoint);
    // The camera's axes on the surface: horizontal, and up along it.
    Vec3 horizontal = cross(Vec3{0.0, 0.0, 1.0}, seed.normal);
    double length = std::sqrt(dot(horizontal, horizontal));
    if (length < 1.0e-6) {
      horizontal = Vec3{1.0, 0.0, 0.0};
      length = 1.0;
    }
    horizontal =
        Vec3{horizontal.x / length, horizontal.y / length, horizontal.z / length};
    const Vec3 up = cross(seed.normal, horizontal);
    for (std::size_t other = 0U; other < surface.size(); ++other) {
      if (covered[other] || dot(surface[other].normal, seed.normal) < facing) {
        continue;
      }
      const Vec3 offset = between(seed.point, surface[other].point);
      const double across = dot(offset, horizontal);
      const double upward = dot(offset, up);
      covered[other] = std::abs(dot(offset, seed.normal)) <= tolerance &&
                       std::abs(across) <= half_width &&
                       std::abs(upward) <= half_height &&
                       std::hypot(across, upward) <= radius;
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

} // namespace drone_city_nav

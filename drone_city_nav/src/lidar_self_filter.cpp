#include "drone_city_nav/lidar_self_filter.hpp"

#include <cmath>

namespace drone_city_nav {

namespace {

[[nodiscard]] bool validCylinder(const double radius_m, const double upward_m,
                                 const double downward_m) noexcept {
  return std::isfinite(radius_m) && radius_m > 0.0 && std::isfinite(upward_m) &&
         upward_m >= 0.0 && std::isfinite(downward_m) && downward_m >= 0.0;
}

// The body frame is forward-right-down: up is negative z.
[[nodiscard]] bool insideCylinder(const Point3& point_body_frd, const double radius_m,
                                  const double upward_m,
                                  const double downward_m) noexcept {
  if (!std::isfinite(point_body_frd.x) || !std::isfinite(point_body_frd.y) ||
      !std::isfinite(point_body_frd.z)) {
    return false;
  }
  return point_body_frd.x * point_body_frd.x + point_body_frd.y * point_body_frd.y <=
             radius_m * radius_m &&
         point_body_frd.z >= -upward_m && point_body_frd.z <= downward_m;
}

} // namespace

bool lidarSelfFilterConfigIsValid(const LidarSelfFilterConfig& config) noexcept {
  return validCylinder(config.horizontal_radius_m, config.upward_extent_m,
                       config.downward_extent_m) &&
         validCylinder(config.memory_horizontal_radius_m, config.memory_upward_extent_m,
                       config.memory_downward_extent_m);
}

bool isLidarSelfReturn(const Point3& point_body_frd,
                       const LidarSelfFilterConfig& config) noexcept {
  return lidarSelfFilterConfigIsValid(config) &&
         insideCylinder(point_body_frd, config.horizontal_radius_m,
                        config.upward_extent_m, config.downward_extent_m);
}

LidarSelfFilterDisposition
classifyLidarSelfHit(const Point3& endpoint_body_frd,
                     const std::optional<Point3>& occupancy_voxel_center_body_frd,
                     const LidarSelfFilterConfig& config) noexcept {
  if (isLidarSelfReturn(endpoint_body_frd, config)) {
    return LidarSelfFilterDisposition::kDiscardFromAllObstacleInputs;
  }
  if (lidarSelfFilterConfigIsValid(config) &&
      occupancy_voxel_center_body_frd.has_value() &&
      insideCylinder(*occupancy_voxel_center_body_frd,
                     config.memory_horizontal_radius_m, config.memory_upward_extent_m,
                     config.memory_downward_extent_m)) {
    return LidarSelfFilterDisposition::kDiscardFromPersistentMemory;
  }
  return LidarSelfFilterDisposition::kKeep;
}

} // namespace drone_city_nav

#pragma once

#include "drone_city_nav/types.hpp"

#include <cstdint>
#include <optional>

namespace drone_city_nav {

// The cylinder about the body's axis whose returns are the vehicle's own, in
// the body frame at base_link. Measured, not assumed (specification K97): the
// lidar's farthest return off this airframe lies 0.394 m from the axis (a
// rotor's tip) between its feet, 0.24 m under base_link, and 0.07 m over it;
// the camera set returns nothing of the vehicle. Each bound stands some
// 0.06 m beyond the measured one, twice a real lidar's range noise. Whatever
// else the cylinder holds is the world's and is lost to the memory and to the
// last scan: at 0.9 m and 0.5 m up and down it held every wall within 0.35 m
// of the body's edge. Another airframe states its own
// (`lidar_self_filter_*` in the memory node's parameters).
struct LidarSelfFilterConfig {
  double horizontal_radius_m{0.45};
  double upward_extent_m{0.15};
  double downward_extent_m{0.30};
};

enum class LidarSelfFilterDisposition : std::uint8_t {
  kKeep,
  kDiscardFromAllObstacleInputs,
  kDiscardFromPersistentMemory,
};

[[nodiscard]] bool
lidarSelfFilterConfigIsValid(const LidarSelfFilterConfig& config) noexcept;

[[nodiscard]] bool isLidarSelfReturn(const Point3& point_body_frd,
                                     const LidarSelfFilterConfig& config) noexcept;

[[nodiscard]] LidarSelfFilterDisposition
classifyLidarSelfHit(const Point3& endpoint_body_frd,
                     const std::optional<Point3>& occupancy_voxel_center_body_frd,
                     const LidarSelfFilterConfig& config) noexcept;

} // namespace drone_city_nav

#pragma once

#include "drone_city_nav/types.hpp"

#include <cstdint>
#include <optional>

namespace drone_city_nav {

// Two cylinders about the body's axis, in the body frame at base_link
// (specification K97).
//
// The first holds the vehicle's own returns, which reach neither the last
// scan nor the memory. Measured, not assumed: the lidar's farthest return off
// this airframe lies 0.394 m from the axis (a rotor's tip) between its feet,
// 0.24 m under base_link, and 0.07 m over it; the camera set returns nothing
// of the vehicle. Each bound stands some 0.06 m beyond the measured one, twice
// a real lidar's range noise. Whatever else this cylinder holds is the
// world's and is lost to every law that reads the last scan.
//
// The second is where the planner's model of the body stands (its envelope,
// 0.82 m, 0.23 m down and 0.35 m up, and a voxel's half diagonal): a return
// outside the first cylinder whose voxel's centre lies inside the second stays
// in the last scan and is not laid into the memory. A voxel is a quarter of a
// metre wide and the surface it was returned from may lie at its far side;
// laid into the memory, it stands inside the body's model at the pose that
// observed it, and the planner has no start that clears it (r4374, r4376: the
// observed occupancy inside the body 39 and 23 s of a flight against 17 and 5
// to 7, the no-route holds twice the base's).
//
// Another airframe states its own (`lidar_self_filter_*` in the memory node's
// parameters).
struct LidarSelfFilterConfig {
  double horizontal_radius_m{0.45};
  double upward_extent_m{0.15};
  double downward_extent_m{0.30};
  double memory_horizontal_radius_m{0.9};
  double memory_upward_extent_m{0.5};
  double memory_downward_extent_m{0.5};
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

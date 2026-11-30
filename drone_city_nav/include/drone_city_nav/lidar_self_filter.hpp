#pragma once

#include "drone_city_nav/types.hpp"

#include <cstdint>
#include <optional>

namespace drone_city_nav {

// The cylinder about the body's axis, in the body frame at base_link, inside
// which no return is taken for the world's (specification K97). It is the
// planner's model of the body, not the airframe's reach: the envelope every
// path and every stop is swept with (0.82 m, 0.23 m down and 0.35 m up) and a
// voxel's half diagonal. A return inside it reaches neither the last scan nor
// the memory, and a return outside it whose voxel's centre lies inside is
// kept out of the memory: evidence inside the body's own model leaves the
// planner no start and the execution no stop that clears it.
//
// The vehicle's own returns end far inside it (the lidar's farthest lies
// 0.394 m from the axis, a rotor's tip, between the feet 0.24 m under
// base_link and 0.07 m over it; the camera set returns nothing of the
// vehicle), and what the cylinder holds beyond them is the world's: 74 returns
// of walls in a lidar scan of an Urban flight, a fifth of what the camera set
// returns within 1.5 m of the axis. Lowered to the measured 0.45 m, 0.15 m up
// and 0.30 m down it was flown twice: with the memory's rule lowered too the
// observed occupancy stood inside the body 23 and 39 s of a flight and the
// no-route holds doubled (r4376, r4374); with the last scan's alone the
// stereo set's stops refused for a path that met the latest sensor evidence
// at its first segment rose fourfold (r4380 to r4384). The cylinder can
// shrink only with the body's model (roadmap item 30).
//
// Another airframe states its own (`lidar_self_filter_*` in the memory node's
// parameters).
struct LidarSelfFilterConfig {
  double horizontal_radius_m{0.9};
  double upward_extent_m{0.5};
  double downward_extent_m{0.5};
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

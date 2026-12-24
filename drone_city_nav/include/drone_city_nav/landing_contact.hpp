#pragma once

#include "drone_city_nav/types.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <span>

namespace drone_city_nav {

// One point of a contact as the physics gives it: where it is and the
// normal there.
struct ContactPoint {
  Vec3 position{};
  Vec3 normal{};
};

// Whether a contact is one with the ground or a floor, which alone carries a
// landing (the owner's rule of 2026-09-29: every other contact with a surface
// is a crash). A floor holds the body by normals within 25 degrees of the
// vertical. A normal off the vertical is a wall, a slope or a step, except
// where it stands at the height of the points the floor holds the body by:
// a floor is a mesh, and a skid's corner that crosses the seam of two of its
// triangles by under a millimetre is given a contact on the seam with the
// seam's own level normal, in the floor's plane (r5792: the mission's
// landing on a level floor read as a crash; measured by dropping the model
// there, 2.0 mm over the points of the vertical normals). A wall beside a
// skid is met over the skid's height, 15 mm, and half of that tells them
// apart. A contact with no vertical normal is never a floor.
[[nodiscard]] inline bool
contactOnFloor(const std::span<const ContactPoint> points) noexcept {
  constexpr double kFloorNormalVerticalShare{0.9};
  constexpr double kSeamHeightM{0.0075};
  const auto vertical = [](const Vec3& normal) {
    return std::abs(normal.z) >=
           kFloorNormalVerticalShare *
               std::sqrt(normal.x * normal.x + normal.y * normal.y +
                         normal.z * normal.z);
  };
  bool held = false;
  double lowest_m = std::numeric_limits<double>::infinity();
  double highest_m = -std::numeric_limits<double>::infinity();
  for (const ContactPoint& point : points) {
    if (vertical(point.normal)) {
      held = true;
      lowest_m = std::min(lowest_m, point.position.z);
      highest_m = std::max(highest_m, point.position.z);
    }
  }
  if (!held) {
    return false;
  }
  for (const ContactPoint& point : points) {
    if (!vertical(point.normal) && !(point.position.z >= lowest_m - kSeamHeightM &&
                                     point.position.z <= highest_m + kSeamHeightM)) {
      return false;
    }
  }
  return true;
}

} // namespace drone_city_nav

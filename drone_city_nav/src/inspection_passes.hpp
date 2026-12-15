#pragma once
// The inspection's passes (roadmap item 47): the viewpoints the measured
// surfaces of an object are looked at from. The surface is the memory's own:
// its occupied cells inside the object's box that face observed free space;
// a cell's normal is the plane the depth points through it make (the cell
// planes, measured against the truth before the mission was built:
// log/tools/scm/part5/inspection_plane.md). A viewpoint stands the inspection's
// distance out along the normal, checked against the memory's field: nothing
// occupied nearer than that surface, never inside the clearance law. Its
// approach stands farther out along the same normal, so that the last motion,
// which the gaze follows, faces the surface. Each viewpoint's frame covers the
// surface points in the camera's field within the range tolerance and 45
// degrees of the normal; the next viewpoint starts where the frames, shrunk
// for their overlap, left the surface uncovered. The plan is made again after
// every viewpoint, on the memory and the planes as they then are, leaving out
// what the frames taken saw from where they were taken and what two
// viewpoints flown were to cover and did not (r5030: the planes of the lower
// half of a wall came only from the passes; a frame taken with the nose
// across the wall covered nothing). ROS-free.

#include "drone_city_nav/observed_occupancy_grid_3d.hpp"
#include "drone_city_nav/types.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace drone_city_nav {

// An occupied cell of the memory, its centre inside the object's box, with an observed
// free face-neighbour, and the side it is seen from (the sum of the free
// neighbours' directions).
struct InspectionSurfaceCell {
  Point3 center{};
  Vec3 open_side{};
};

[[nodiscard]] std::vector<InspectionSurfaceCell>
inspectionSurfaceCells(const ObservedOccupancyGrid3D& grid, const Point3& box_minimum,
                       const Point3& box_maximum);

// A point of the measured surface, and its plane's unit normal toward the side
// the surface is seen from.
struct InspectionSurfacePoint {
  Point3 point{};
  Vec3 normal{};
};

struct InspectionPassConfig {
  double distance_m{1.5};
  // Beyond the planner's capture radius (2.0 m), or the planner, resting
  // within it of the viewpoint, would take the viewpoint as reached.
  double approach_m{2.5};
  // The clearance law at rest: the body's envelope (the tracking tube of a
  // vehicle at rest is nothing).
  double clearance_m{0.82};
  double camera_horizontal_fov_rad{2.0944};
  double camera_vertical_fov_rad{1.8326};
  // A frame's cell counts within the distance plus or minus this.
  double range_tolerance_m{0.5};
  // The part of a frame's footprint a viewpoint is taken to cover, the rest
  // being the overlap with its neighbours'.
  double footprint_share{0.8};
  // The camera above the vehicle's position: the viewpoint stands this much
  // lower, so that the camera is level with the surface point it centres.
  double camera_height_m{0.0};
};

// Where a frame was taken: the vehicle's position and its heading, the camera
// level along it.
struct InspectionFrame {
  Point3 position{};
  double yaw_rad{0.0};
};

struct InspectionViewpoint {
  Point3 position{};
  Point3 approach{};
  Point3 surface{};
  Vec3 normal{};
};

struct InspectionPlan {
  // In the order flown: each the nearest to the last, from the vehicle.
  std::vector<InspectionViewpoint> viewpoints;
  std::size_t surface_points{0U};
  // Left out: seen by a frame taken, or given up (in the footprints of two
  // viewpoints flown).
  std::size_t framed_points{0U};
  std::size_t given_up_points{0U};
  // Surface points no viewpoint's frame covers: their own viewpoint or its
  // approach failed the field's check, and no other frame reached them.
  std::size_t uncovered_points{0U};
};

// `flown` holds the viewpoints already flown for, each once for every frame
// taken at it and every time it was given up unreached.
[[nodiscard]] InspectionPlan
planInspection(const ObservedOccupancyGrid3D& grid,
               std::span<const InspectionSurfacePoint> surface,
               std::span<const InspectionFrame> frames,
               std::span<const InspectionViewpoint> flown, const Point3& vehicle,
               const InspectionPassConfig& config);

// Where a survey that found nothing to fly to from outside its volume begins
// again: the volume's point nearest the vehicle. None for a vehicle within
// `capture_m` of the volume, where the planner holds such a goal reached.
[[nodiscard]] std::optional<Point3> inspectionEntry(const Point3& volume_minimum,
                                                    const Point3& volume_maximum,
                                                    const Point3& vehicle,
                                                    double capture_m);

// How far a heading is from facing a viewpoint's surface, along the level
// reverse of its normal: an angle, never negative.
[[nodiscard]] double inspectionHeadingError(const InspectionViewpoint& viewpoint,
                                            double yaw_rad) noexcept;

// The distance from a point to the nearest occupied cell's centre within
// `reach_m` of it, or `reach_m` when there is none.
[[nodiscard]] double occupiedDistance(const ObservedOccupancyGrid3D& grid,
                                      const Point3& point, double reach_m);

} // namespace drone_city_nav

#pragma once
// The inspection's passes (roadmap item 47): the viewpoints the measured
// surfaces of an object are looked at from. The surface is the memory's own:
// its occupied cells inside the object's box that face observed free space;
// a cell's normal is the plane the depth points through it make (the cell
// planes, measured against the truth before the mission was built:
// log/tools/scm/part5/inspection_plane.md). A viewpoint stands the inspection's
// distance out along the normal, checked against the memory's field: nothing
// that stands beside the vehicle nearer than that surface, and nothing, a
// floor under it and a ceiling over it among them, inside the clearance law
// (r5598: held the distance off the floor too, the vehicle stood 1.25 m over
// it and the lidar set's camera, 44 degrees high, saw nothing of a standing
// object's lowest 0.9 m); where the viewpoint level with a surface point does
// not stand clear, the lowest over it that does, while the point stays in its
// frame. Its
// approach stands farther out along the same normal, so that the last motion,
// which the gaze follows, faces the surface. Each viewpoint's frame covers the
// surface points in the camera's field within the range tolerance and 45
// degrees of the normal; the next viewpoint starts where the frames, shrunk
// for their overlap, left the surface uncovered. The plan is made again after
// every viewpoint, on the memory and the planes as they then are, leaving out
// what the frames taken saw from where they were taken and what two
// viewpoints flown were to cover and did not (r5030: the planes of the lower
// half of a wall came only from the passes; a frame taken with the nose
// across the wall covered nothing).
//
// Which faces (the owner's rules of 2026-12-18). With a face named in the
// command, only the surface whose normal is within 45 degrees of the named
// one is planned; without one, every face. A face whose way is longer than
// the object's size is closed (InspectionWay, below): its surface is planned
// no more. And a surface the camera, level at its viewpoint, does not have in
// its field gets no viewpoint: the top of a box under a camera that looks
// along the heading. ROS-free.

#include "drone_city_nav/observed_occupancy_grid_3d.hpp"
#include "drone_city_nav/types.hpp"

#include <cstddef>
#include <limits>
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

// The surface point of a cell no plane of the mission reaches yet: the cell's
// centre, its normal the open side. An occupied cell says a return fell in it;
// the surface runs somewhere through it, and its face on the open side stands
// up to a voxel in front of the surface (a quarter metre in 55 of 63 viewpoints
// flown again for their distance: r5708, r5735, r5737), which sets a viewpoint
// that much too far. No open side: no point.
[[nodiscard]] std::optional<InspectionSurfacePoint>
inspectionSurfacePointWithoutPlane(const InspectionSurfaceCell& cell);

struct InspectionPassConfig {
  double distance_m{1.5};
  // Beyond the planner's capture radius (2.0 m), or the planner, resting
  // within it of the viewpoint, would take the viewpoint as reached.
  double approach_m{2.5};
  // The clearance law at rest: the body's envelope (the tracking tube of a
  // vehicle at rest is nothing), and how far it reaches under and over the
  // vehicle's position.
  double clearance_m{0.82};
  double envelope_lower_m{0.23};
  double envelope_upper_m{0.35};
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
  // The face the operator named, by its unit normal; none: every face.
  std::optional<Vec3> face{};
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
  // viewpoints flown, or on a face closed for its way).
  std::size_t framed_points{0U};
  std::size_t given_up_points{0U};
  // Left out: not on the face the operator named.
  std::size_t other_face_points{0U};
  // Surface points no viewpoint's frame covers: their own viewpoint or its
  // approach failed the field's check, and no other frame reached them.
  std::size_t uncovered_points{0U};
};

// `flown` holds the viewpoints already flown for, each once for every frame
// taken at it and every time it was given up unreached; `closed` the normals
// of the faces closed for their way.
[[nodiscard]] InspectionPlan
planInspection(const ObservedOccupancyGrid3D& grid,
               std::span<const InspectionSurfacePoint> surface,
               std::span<const InspectionFrame> frames,
               std::span<const InspectionViewpoint> flown, std::span<const Vec3> closed,
               const Point3& vehicle, const InspectionPassConfig& config);

// The way to a viewpoint against the object's size (the owner's rule of
// 2026-12-18; the far side of a wall given as the object was flown to round
// the city, r5439). The bound is the perimeter in plan of the box grown by the
// distance, plus the box's height: no way round the object itself is longer.
// The way is what the vehicle has flown since its last frame plus what the
// planner's committed route to the viewpoint has left, so that a vehicle that
// moved toward a far viewpoint while its route was read is not let through by
// that motion. It is measured once a frame is taken: the way to the object is
// the mission's entry and has no bound (r5496: the survey ended on the wall's
// other side, 108 m by the route from the first viewpoint).
class InspectionWay {
public:
  InspectionWay() = default;
  InspectionWay(const Point3& box_minimum, const Point3& box_maximum,
                double distance_m);

  [[nodiscard]] double boundM() const noexcept {
    return bound_m_;
  }

  [[nodiscard]] double flownM() const noexcept {
    return flown_m_;
  }

  // The vehicle's position, as it comes.
  void moved(const Point3& position) noexcept;
  // A frame was taken where the vehicle is: the way is measured from here.
  void framed(const Point3& position) noexcept;
  // The way to `goal` by a committed route with `route_remaining_m` left, or
  // none where it cannot be read: before the first frame, and from a length
  // that is no route to this goal (not finite, or shorter than the straight
  // line to within `capture_m` of it: the planner's word on the goal before).
  [[nodiscard]] std::optional<double> lengthM(const Point3& goal,
                                              double route_remaining_m,
                                              double capture_m) const noexcept;

private:
  double bound_m_{std::numeric_limits<double>::infinity()};
  double flown_m_{0.0};
  Point3 position_{};
  bool position_known_{false};
  bool measured_{false};
};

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

// The range to the object by a scan's own returns, which neither the memory's
// cells nor the estimate's place stand in (r5610: frames taken 2.0 to 2.4 m
// off a surface the vehicle was to stand 1.5 m off, the mission's own distance
// reading 1.7): from the scan's origin to its returns inside the box grown by
// `margin_m`, the nearest twentieth of them at its farthest, so that a few
// returns short of the surface are not the surface. None without a return
// there.
[[nodiscard]] std::optional<double>
inspectionRange(std::span<const Point3> returns, const Point3& origin,
                const Point3& box_minimum, const Point3& box_maximum, double margin_m);

// A viewpoint the vehicle rested at with the scan's range off the distance,
// set where the range says the distance is (specification K132): along the
// viewpoint's level normal the vehicle's place moved by what the range has
// over the distance, the viewpoint's height and its place across the normal
// kept, its approach as far out as it was. The memory's cells have no say in
// where the surface is (the range is the measurement), only in what the
// vehicle may not stand in: none where the viewpoint or a point of its
// approach would stand outside the grid, in a cell or inside the clearance
// law of one, and none for a normal that is not level anywhere.
[[nodiscard]] std::optional<InspectionViewpoint>
inspectionViewpointByRange(const ObservedOccupancyGrid3D& grid,
                           const InspectionViewpoint& viewpoint, const Point3& vehicle,
                           double range_m, const InspectionPassConfig& config);

// Whether a range read at rest asks for the viewpoint again (specification
// K132), by the side. The scan's range reads the surface as far as it is or
// farther (the range less the true distance -0.04 to +0.24 m at the 5th and
// 95th percentile over 807 rests of eight flights). Too near, the vehicle may
// stand a quarter metre nearer than the range says: half the frame's tolerance.
// Too far, it stands no farther than the range says, so the tolerance is met
// up to it, less what one arrival scatters from the next (r5752: of 21
// viewpoints flown again at a quarter metre, 7 stood that far off by the
// truth, and the vehicle rested as far short the second time as the first).
[[nodiscard]] bool
inspectionRangeOffDistance(double range_m, const InspectionPassConfig& config) noexcept;

// The distance from a point to the nearest occupied cell's centre within
// `reach_m` of it, or `reach_m` when there is none.
[[nodiscard]] double occupiedDistance(const ObservedOccupancyGrid3D& grid,
                                      const Point3& point, double reach_m);

} // namespace drone_city_nav

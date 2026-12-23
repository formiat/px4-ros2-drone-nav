#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <vector>

// A map of depth points in cells, each cell with the plane through it and its
// neighbours, and the point-to-plane registration (ICP) of a scan against it:
// the map half of the estimators' SLAM. The lidar-inertial estimator (LIO)
// registers every scan against it, and the visual-inertial estimator (VIO)
// registers its depth against it where it has been before. Every point carries the id
// of whatever inserted it, so an owner can take its own points back out, and every cell
// the moment its first point arrived, so a query can be limited to what was mapped long
// enough ago.

namespace drone_city_nav {

struct PointPlaneMapConfig3D {
  double cell_m{0.4};
  // The first points of a cell stay; later ones are not kept.
  std::size_t maximum_points_per_cell{6U};
};

class PointPlaneMap3D {
public:
  explicit PointPlaneMap3D(const PointPlaneMapConfig3D& config);
  ~PointPlaneMap3D();
  PointPlaneMap3D(const PointPlaneMap3D&) = delete;
  PointPlaneMap3D& operator=(const PointPlaneMap3D&) = delete;

  [[nodiscard]] bool empty() const noexcept;
  [[nodiscard]] std::size_t pointCount() const noexcept;

  void insert(std::span<const Eigen::Vector3d> points_world, std::uint64_t owner,
              std::int64_t stamp_ns);
  // Removes the points `owner` inserted at these positions.
  void remove(std::span<const Eigen::Vector3d> points_world, std::uint64_t owner);

  // The nearest point to `query` within `maximum_distance_m`, with its cell's
  // plane normal, among the cells whose first point arrived no later than
  // `born_by_ns`; false when there is none or its cell has no plane. The
  // search covers `ring_cells` cells around the query's on each axis: one
  // ring reaches 0.4 to 0.8 m at the default cell, two rings 0.8 to 1.2 m, at
  // 27 and 125 cells a point.
  [[nodiscard]] bool nearest(const Eigen::Vector3d& query, double maximum_distance_m,
                             std::int64_t born_by_ns, std::int32_t ring_cells,
                             Eigen::Vector3d& point, Eigen::Vector3d& normal);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

struct PointPlaneRegistrationConfig3D {
  double maximum_correspondence_m{1.0};
  // Rings of cells the correspondence search covers around each point.
  std::int32_t search_ring_cells{1};
  std::size_t maximum_iterations{10U};
  double convergence_translation_m{1.0e-3};
  double convergence_rotation_rad{1.0e-4};
  // Huber width of the point-to-plane residual.
  double robust_width_m{0.2};
  // Only cells born by this moment are matched.
  std::int64_t born_by_ns{std::numeric_limits<std::int64_t>::max()};
  // A prior on the pose's tilt: the body rotation an outside level says (the
  // autopilot's attitude in flight, the truth in a replay), and the share of
  // the points' own information about each horizontal axis it weighs (one:
  // the prior and the points weigh alike); zero is no prior. Only
  // the horizontal components of the rotation's error in the world frame
  // (roll and pitch) are priced; the heading stays the registration's. The
  // map's level is otherwise the map's own: a registration's rotational
  // error enters the next keyframe, every later scan registers level to the
  // tilted map, and the pose's height slides with the travel (22 flights of
  // 2026-10, tilts to 0.46 degrees, heights 0.75 m off over 350 m).
  bool tilt_prior{false};
  Eigen::Quaterniond tilt_prior_rotation{Eigen::Quaterniond::Identity()};
  double tilt_prior_share{0.0};
  // A horizontal direction the prior is priced about alone (the rotation
  // about it; across it the level stays the registration's); zero prices
  // both horizontal axes.
  Eigen::Vector3d tilt_prior_about{Eigen::Vector3d::Zero()};
  // A prior on the pose's height: the z an outside height (the barometer,
  // against the datum of the rest) says, and the share of the points' own
  // information about z it weighs; zero is no prior. Held level, the map
  // still slides in height by the odometry's own random walk (a centimetre a
  // keyframe, 0.2 to 0.4 m over a flight); a small share anchors it slowly,
  // without the barometer's noise in every keyframe.
  bool height_prior{false};
  double height_prior_z_m{0.0};
  double height_prior_share{0.0};
  // A prior on the pose's heading: the heading an outside source says (the
  // magnetometer's field against its direction at rest), the turn of the
  // pose's x about the vertical from the frame's x toward its y, and the
  // share of the points' own information about that turn it weighs; zero is
  // no prior. The points hold the heading against the map, and the map
  // itself turns by the odometry's walk (half a degree to a degree in ten
  // minutes through level changes, a metre and more of place a hundred
  // metres on): a small share anchors it slowly, without the sensor's noise
  // in every keyframe.
  bool heading_prior{false};
  double heading_prior_yaw_rad{0.0};
  double heading_prior_share{0.0};
};

struct PointPlaneRegistration3D {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  // Information of the left perturbation [rotation; translation].
  Eigen::Matrix<double, 6, 6> information{Eigen::Matrix<double, 6, 6>::Zero()};
  double matched_fraction{0.0};
  double residual_rms_m{0.0};
  double information_per_point{0.0};
  std::size_t iterations{0U};
  bool converged{false};
};

// Point-to-plane registration of body-frame points against the map from the
// prior pose: Gauss-Newton over the left perturbation [rotation;
// translation] of the world pose with a Huber weight on each residual.
[[nodiscard]] PointPlaneRegistration3D registerPointsToPlanes(
    PointPlaneMap3D& map, std::span<const Eigen::Vector3d> points_body,
    const Eigen::Vector3d& prior_position, const Eigen::Quaterniond& prior_rotation,
    const PointPlaneRegistrationConfig3D& config);

} // namespace drone_city_nav

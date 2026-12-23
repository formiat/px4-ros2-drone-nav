#pragma once

#include "drone_city_nav/lidar_inertial_odometry.hpp"
#include "drone_city_nav/point_plane_map_3d.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>
#include <vector>

// The lidar-inertial estimator's own map and its scans
// (lidar_inertial_odometry.cpp): the sliding window of keyframes over the
// point-plane map, a scan thinned to one point a cell, and the registration
// of a thinned scan against the window. Inline, for the estimator's source
// alone.

namespace drone_city_nav::lidar_inertial_submap {

struct CellKey {
  std::int32_t x{0};
  std::int32_t y{0};
  std::int32_t z{0};
  [[nodiscard]] bool operator==(const CellKey&) const noexcept = default;
};

struct CellKeyHash {
  [[nodiscard]] std::size_t operator()(const CellKey& key) const noexcept {
    const auto x = static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.x));
    const auto y = static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.y));
    const auto z = static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.z));
    return static_cast<std::size_t>(x * 73856093ULL ^ y * 19349663ULL ^
                                    z * 83492791ULL);
  }
};

[[nodiscard]] inline CellKey cellOf(const Eigen::Vector3d& point,
                                    const double size_m) noexcept {
  return CellKey{static_cast<std::int32_t>(std::floor(point.x() / size_m)),
                 static_cast<std::int32_t>(std::floor(point.y() / size_m)),
                 static_cast<std::int32_t>(std::floor(point.z() / size_m))};
}

// The rotation of a small angle vector.
[[nodiscard]] inline Eigen::Quaterniond
expSmallAngle(const Eigen::Vector3d& theta) noexcept {
  const double angle = theta.norm();
  if (angle < 1.0e-12) {
    return Eigen::Quaterniond{1.0, 0.5 * theta.x(), 0.5 * theta.y(), 0.5 * theta.z()}
        .normalized();
  }
  return Eigen::Quaterniond{Eigen::AngleAxisd{angle, theta / angle}};
}

[[nodiscard]] inline Eigen::Vector3d logRotation(const Eigen::Quaterniond& q) noexcept {
  const Eigen::AngleAxisd axis{q.normalized()};
  double angle = axis.angle();
  if (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  return angle * axis.axis();
}

struct Keyframe {
  std::uint64_t id{0U};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  std::vector<Eigen::Vector3d> points_world;
};

// A sliding window of keyframes over the point-plane map: the oldest
// keyframe leaves first and takes its own points with it.
class Submap {
public:
  explicit Submap(const LidarInertialOdometryConfig& config)
      : config_(config),
        map_(PointPlaneMapConfig3D{.cell_m = config.scan_voxel_m,
                                   .maximum_points_per_cell =
                                       config.maximum_points_per_cell}) {
  }

  [[nodiscard]] bool empty() const noexcept {
    return map_.empty();
  }

  [[nodiscard]] std::size_t pointCount() const noexcept {
    return map_.pointCount();
  }

  [[nodiscard]] std::size_t keyframeCount() const noexcept {
    return keyframes_.size();
  }

  [[nodiscard]] PointPlaneMap3D& map() noexcept {
    return map_;
  }

  void insert(Keyframe keyframe) {
    // The oldest keyframe leaves first, so the cells it frees are refilled by
    // the keyframe arriving now rather than standing empty until the next.
    while (!keyframes_.empty() && keyframes_.size() >= config_.maximum_keyframes) {
      const Keyframe oldest = std::move(keyframes_.front());
      keyframes_.pop_front();
      map_.remove(oldest.points_world, oldest.id);
    }
    keyframe.id = ++last_keyframe_id_;
    map_.insert(keyframe.points_world, keyframe.id, 0);
    keyframes_.push_back(std::move(keyframe));
  }

private:
  const LidarInertialOdometryConfig& config_;
  PointPlaneMap3D map_;
  std::deque<Keyframe> keyframes_;
  std::uint64_t last_keyframe_id_{0U};
};

// One point per cell, the cell's centroid, within the range band, the cells
// in the order the scan first meets them. The cells are found through an
// open-addressed index sized for the scan at once: a node-based map grown
// point by point was a quarter of a registration, its passes repeated as a
// large scan is thinned coarser (part 7 of the technical-debt goal, perf on
// r1212).
[[nodiscard]] inline std::vector<Eigen::Vector3d>
thinScan(const std::vector<Eigen::Vector3d>& points,
         const LidarInertialOdometryConfig& config) {
  struct Accumulator {
    Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
    std::size_t count{0U};
  };

  std::size_t slots = 64U;
  while (slots < 2U * points.size()) {
    slots *= 2U;
  }
  const std::size_t mask = slots - 1U;
  constexpr std::uint32_t kNone{0xFFFFFFFFU};
  std::vector<CellKey> keys(slots);
  std::vector<std::uint32_t> index(slots, kNone);
  std::vector<Accumulator> cells;
  cells.reserve(points.size());
  const double minimum = config.minimum_range_m * config.minimum_range_m;
  const double maximum = config.maximum_range_m * config.maximum_range_m;
  for (const Eigen::Vector3d& point : points) {
    if (!point.allFinite()) {
      continue;
    }
    const double range = point.squaredNorm();
    if (range < minimum || range > maximum) {
      continue;
    }
    const CellKey key = cellOf(point, config.scan_voxel_m);
    std::size_t slot =
        static_cast<std::size_t>(static_cast<std::uint64_t>(CellKeyHash{}(key)) *
                                     0x9E3779B97F4A7C15ULL >>
                                 32U) &
        mask;
    while (index[slot] != kNone && !(keys[slot] == key)) {
      slot = (slot + 1U) & mask;
    }
    if (index[slot] == kNone) {
      index[slot] = static_cast<std::uint32_t>(cells.size());
      keys[slot] = key;
      cells.emplace_back();
    }
    Accumulator& accumulator = cells[index[slot]];
    accumulator.sum += point;
    ++accumulator.count;
  }
  std::vector<Eigen::Vector3d> thinned;
  thinned.reserve(cells.size());
  for (const Accumulator& accumulator : cells) {
    thinned.emplace_back(accumulator.sum / static_cast<double>(accumulator.count));
  }
  return thinned;
}

// The registration of the thinned scan against the submap from the prior
// pose, with the correspondence distance and the search's reach in rings of
// cells the caller names.
[[nodiscard]] inline PointPlaneRegistration3D
registerScan(Submap& submap, const std::vector<Eigen::Vector3d>& points_body,
             const Eigen::Vector3d& prior_position,
             const Eigen::Quaterniond& prior_rotation,
             const LidarInertialOdometryConfig& config, const double correspondence_m,
             const std::int32_t search_ring_cells, const Eigen::Quaterniond* tilt_prior,
             const Eigen::Vector3d& tilt_about, const double* height_prior_z,
             const double* heading_prior_yaw) {
  return registerPointsToPlanes(
      submap.map(), points_body, prior_position, prior_rotation,
      PointPlaneRegistrationConfig3D{
          .maximum_correspondence_m = correspondence_m,
          .search_ring_cells = search_ring_cells,
          .maximum_iterations = config.maximum_iterations,
          .convergence_translation_m = config.convergence_translation_m,
          .convergence_rotation_rad = config.convergence_rotation_rad,
          .robust_width_m = config.robust_width_m,
          .born_by_ns = std::numeric_limits<std::int64_t>::max(),
          .tilt_prior = tilt_prior != nullptr,
          .tilt_prior_rotation =
              tilt_prior != nullptr ? *tilt_prior : Eigen::Quaterniond::Identity(),
          .tilt_prior_share = config.tilt_prior_share,
          .tilt_prior_about = tilt_about,
          .height_prior = height_prior_z != nullptr,
          .height_prior_z_m = height_prior_z != nullptr ? *height_prior_z : 0.0,
          .height_prior_share = config.height_prior_share,
          .heading_prior = heading_prior_yaw != nullptr,
          .heading_prior_yaw_rad =
              heading_prior_yaw != nullptr ? *heading_prior_yaw : 0.0,
          .heading_prior_share = config.heading_prior_share,
      });
}

} // namespace drone_city_nav::lidar_inertial_submap

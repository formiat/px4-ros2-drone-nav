#include "drone_city_nav/lidar_loop_closure.hpp"

#include "drone_city_nav/point_plane_map_3d.hpp"
#include "drone_city_nav/pose_graph_4dof.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <limits>
#include <mutex>
#include <numbers>
#include <utility>

namespace drone_city_nav {

namespace {

[[nodiscard]] double headingOf(const Eigen::Quaterniond& body_to_ned) {
  const Eigen::Matrix3d rotation = body_to_ned.toRotationMatrix();
  return std::atan2(rotation(1, 0), rotation(0, 0));
}

[[nodiscard]] double wrapped(const double angle_rad) {
  return std::remainder(angle_rad, 2.0 * std::numbers::pi);
}

struct Keyframe {
  std::int64_t stamp_ns{0};
  // Thinned, in the body frame; single precision halves what a kilometre's
  // two thousand keyframes hold.
  std::vector<Eigen::Vector3f> points;
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  double yaw_rad{0.0};
  double path_m{0.0};
  double dead_reckoned_s{0.0};
  // The frame the closures had solved when this keyframe was added: the one
  // its scan was laid in the obstacle memory with.
  LidarFrameOffset laid;
};

// A candidate and the allowance its bound took for dead reckoning.
struct Candidate {
  std::size_t index{0U};
  double allowance_m{0.0};
  bool from_its_place{false};
};

// A registration of the read keyframe against one candidate's submap.
struct Registration {
  std::size_t candidate{0U};
  PointPlaneRegistration3D result;
  double innovation_m{0.0};
  double innovation_yaw_rad{0.0};
  double claimed_m{0.0};
  bool passed{false};
};

} // namespace

struct LidarLoopClosure::Impl {
  LidarLoopClosureConfig config;
  LidarInertialOdometryConfig estimator;
  // The keyframes: appended by add() on the scan's thread, read by read() on
  // its own; a keyframe never changes once added.
  mutable std::mutex mutex;
  std::vector<std::shared_ptr<const Keyframe>> keyframes;
  double last_read_path_m{-std::numeric_limits<double>::infinity()};
  // The graph and its closures: read() alone touches them.
  PoseGraph4Dof graph;
  std::uint64_t closures{0U};
  // The offset the published estimate carries and the one it moves to.
  LidarFrameOffset target;
  LidarFrameOffset applied;
  std::int64_t applied_stamp_ns{0};
  bool retargeted{false};

  // The submap around a keyframe as the estimator builds its own: the
  // keyframes before it, newest first, at their filter poses.
  void buildSubmap(const std::vector<std::shared_ptr<const Keyframe>>& frames,
                   const std::size_t around, PointPlaneMap3D& map) const {
    std::size_t count = 0U;
    for (std::size_t k = around + 1U;
         k-- > 0U && count < estimator.maximum_keyframes;) {
      const Keyframe& frame = *frames[k];
      std::vector<Eigen::Vector3d> world;
      world.reserve(frame.points.size());
      const Eigen::Matrix3d rotation = frame.rotation.toRotationMatrix();
      for (const Eigen::Vector3f& point : frame.points) {
        world.emplace_back(rotation * point.cast<double>() + frame.position);
      }
      map.insert(world, count, frame.stamp_ns);
      ++count;
    }
  }

  // The graph holds a node for every keyframe up to `index`, the odometry
  // between neighbours its edges.
  void growGraph(const std::vector<std::shared_ptr<const Keyframe>>& frames,
                 const std::size_t index) {
    while (graph.nodeCount() <= index) {
      const std::size_t node = graph.nodeCount();
      const Keyframe& frame = *frames[node];
      graph.addNode(
          PoseGraphPose{.position = frame.position, .yaw_rad = frame.yaw_rad},
          PoseGraphPose{.position = frame.laid.apply(frame.position),
                        .yaw_rad = wrapped(frame.laid.yaw_rad + frame.yaw_rad)});
      if (node == 0U) {
        continue;
      }
      const Keyframe& previous = *frames[node - 1U];
      const Eigen::Vector3d step = frame.position - previous.position;
      const double carried_s = frame.dead_reckoned_s - previous.dead_reckoned_s;
      graph.addEdge(PoseGraphEdge{
          .from = node - 1U,
          .to = node,
          .shift =
              Eigen::AngleAxisd{-previous.yaw_rad, Eigen::Vector3d::UnitZ()} * step,
          .turn_rad = wrapped(frame.yaw_rad - previous.yaw_rad),
          // An axis the estimator carried on the IMU between them is the
          // odometry's to the dead reckoning's growth, not to a centimetre.
          .shift_sigma_m = config.odometry_base_sigma_m +
                           config.odometry_step_sigma * step.norm() +
                           config.dead_reckoning_mps * carried_s,
          .turn_sigma_rad = config.odometry_turn_sigma_rad,
          .blind = carried_s > 0.0});
    }
  }
};

LidarLoopClosure::LidarLoopClosure(const LidarLoopClosureConfig& config,
                                   const LidarInertialOdometryConfig& estimator)
    : impl_{std::make_unique<Impl>()} {
  impl_->config = config;
  impl_->estimator = estimator;
}

LidarLoopClosure::~LidarLoopClosure() = default;

bool LidarLoopClosure::due(const Eigen::Vector3d& position_ned_m) const {
  const std::scoped_lock lock{impl_->mutex};
  return impl_->keyframes.empty() ||
         (position_ned_m - impl_->keyframes.back()->position).norm() >=
             impl_->config.keyframe_step_m;
}

LidarLoopClosure::Added LidarLoopClosure::add(
    const std::int64_t stamp_ns, const std::vector<Eigen::Vector3d>& points_body,
    const Eigen::Vector3d& position_ned_m, const Eigen::Quaterniond& body_to_ned,
    const double dead_reckoned_s) {
  auto frame = std::make_shared<Keyframe>();
  frame->stamp_ns = stamp_ns;
  frame->points.reserve(points_body.size());
  for (const Eigen::Vector3d& point : points_body) {
    frame->points.emplace_back(point.cast<float>());
  }
  frame->position = position_ned_m;
  frame->rotation = body_to_ned.normalized();
  frame->yaw_rad = headingOf(frame->rotation);
  frame->dead_reckoned_s = dead_reckoned_s;
  const std::scoped_lock lock{impl_->mutex};
  frame->laid = impl_->target;
  if (!impl_->keyframes.empty()) {
    frame->path_m = impl_->keyframes.back()->path_m +
                    (position_ned_m - impl_->keyframes.back()->position).norm();
  }
  Added added{.index = impl_->keyframes.size(), .read = false};
  if (frame->path_m - impl_->last_read_path_m >= impl_->config.reading_step_m) {
    impl_->last_read_path_m = frame->path_m;
    added.read = true;
  }
  impl_->keyframes.push_back(std::move(frame));
  return added;
}

LidarLoopClosureReport LidarLoopClosure::read(const std::size_t index, const bool act) {
  const auto started = std::chrono::steady_clock::now();
  const LidarLoopClosureConfig& config = impl_->config;
  std::vector<std::shared_ptr<const Keyframe>> frames;
  {
    const std::scoped_lock lock{impl_->mutex};
    frames.assign(impl_->keyframes.begin(),
                  impl_->keyframes.begin() + static_cast<std::ptrdiff_t>(std::min(
                                                 index + 1U, impl_->keyframes.size())));
  }
  LidarLoopClosureReport report;
  report.keyframes = frames.size();
  report.closures = impl_->closures;
  if (frames.size() <= index) {
    return report;
  }
  const Keyframe& read = *frames[index];
  report.stamp_ns = read.stamp_ns;
  // The candidates: old, near by the estimate within the drift's bound, the
  // nearest first and spread along their path.
  std::vector<std::pair<double, Candidate>> near;
  for (std::size_t j = 0U; j < index; ++j) {
    const Keyframe& old = *frames[j];
    const double path = read.path_m - old.path_m;
    if (read.stamp_ns - old.stamp_ns < config.candidate_age_ns ||
        path < config.candidate_path_m) {
      continue;
    }
    const double distance = (read.position - old.position).norm();
    const double bound = config.bound_margin_m + config.bound_slope * path;
    const double allowance =
        config.dead_reckoning_mps * (read.dead_reckoned_s - old.dead_reckoned_s);
    if (distance <= bound) {
      near.emplace_back(distance, Candidate{.index = j, .allowance_m = allowance});
    }
    // The estimate may have been carried off on the IMU since: the old
    // keyframe is also a hypothesis of its own, from its place.
    if (allowance > 0.0 && distance <= bound + allowance) {
      near.emplace_back(
          distance,
          Candidate{.index = j, .allowance_m = allowance, .from_its_place = true});
    }
  }
  std::sort(near.begin(), near.end(),
            [](const auto& l, const auto& r) { return l.first < r.first; });
  // Within the bound the nearest few, registered from the estimate; where
  // the estimate was carried on the IMU, more of the old keyframes within the
  // grown bound besides, each from its own place.
  std::vector<Candidate> candidates;
  for (const bool carried : {false, true}) {
    const std::size_t wanted =
        candidates.size() + (carried ? config.carried_candidates : config.candidates);
    const double spread = carried ? config.carried_spread_m : config.candidate_spread_m;
    const std::size_t first = candidates.size();
    for (const auto& [distance, candidate] : near) {
      if (candidates.size() >= wanted) {
        break;
      }
      if (candidate.from_its_place != carried) {
        continue;
      }
      const bool apart =
          std::all_of(candidates.begin() + static_cast<std::ptrdiff_t>(first),
                      candidates.end(), [&](const Candidate& taken) {
                        return std::fabs(frames[taken.index]->path_m -
                                         frames[candidate.index]->path_m) >= spread;
                      });
      if (apart) {
        candidates.push_back(candidate);
      }
    }
  }
  report.candidates = candidates.size();
  if (candidates.empty()) {
    report.reading_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - started)
                            .count();
    return report;
  }
  std::vector<Eigen::Vector3d> points;
  points.reserve(read.points.size());
  for (const Eigen::Vector3f& point : read.points) {
    points.emplace_back(point.cast<double>());
  }
  PointPlaneRegistrationConfig3D registration_config;
  registration_config.maximum_correspondence_m =
      impl_->estimator.maximum_correspondence_m;
  registration_config.maximum_iterations = impl_->estimator.maximum_iterations;
  registration_config.convergence_translation_m =
      impl_->estimator.convergence_translation_m;
  registration_config.convergence_rotation_rad =
      impl_->estimator.convergence_rotation_rad;
  registration_config.robust_width_m = impl_->estimator.robust_width_m;
  std::vector<Registration> registrations;
  for (const Candidate& chosen : candidates) {
    const std::size_t candidate = chosen.index;
    PointPlaneMap3D map{PointPlaneMapConfig3D{
        .cell_m = impl_->estimator.scan_voxel_m,
        .maximum_points_per_cell = impl_->estimator.maximum_points_per_cell}};
    impl_->buildSubmap(frames, candidate, map);
    Registration registration;
    registration.candidate = candidate;
    registration.result = registerPointsToPlanes(
        map, points,
        chosen.from_its_place ? frames[candidate]->position : read.position,
        read.rotation, registration_config);
    const PointPlaneRegistration3D& result = registration.result;
    registration.innovation_m = (result.position - read.position).norm();
    registration.innovation_yaw_rad =
        wrapped(headingOf(result.rotation) - read.yaw_rad);
    registration.claimed_m = (result.position - frames[candidate]->position).norm();
    registration.passed =
        result.converged &&
        result.matched_fraction >= config.minimum_matched_fraction &&
        result.matched_fraction * static_cast<double>(points.size()) >=
            static_cast<double>(config.minimum_matched_points) &&
        result.residual_rms_m <= config.maximum_residual_rms_m &&
        result.information_per_point >= config.minimum_information_per_point &&
        registration.innovation_m <= config.maximum_innovation_m + chosen.allowance_m &&
        std::fabs(registration.innovation_yaw_rad) <= config.maximum_innovation_yaw_rad;
    registrations.push_back(registration);
  }
  // The largest set of passing registrations that put the keyframe in one
  // place; its member nearest its own old keyframe is the closure's pair.
  std::vector<const Registration*> agreeing;
  for (const Registration& first : registrations) {
    if (!first.passed) {
      continue;
    }
    ++report.passing;
    std::vector<const Registration*> together;
    for (const Registration& other : registrations) {
      if (other.passed &&
          (other.result.position - first.result.position).norm() <=
              config.agreement_m &&
          std::fabs(wrapped(headingOf(other.result.rotation) -
                            headingOf(first.result.rotation))) <=
              config.agreement_yaw_rad) {
        together.push_back(&other);
      }
    }
    if (together.size() > agreeing.size()) {
      agreeing = std::move(together);
    }
  }
  report.agreeing = agreeing.size();
  report.outcome = report.passing == 0U ? "unregistered" : "single";
  if (agreeing.size() >= config.agreement && !agreeing.empty()) {
    const Registration& pair =
        **std::min_element(agreeing.begin(), agreeing.end(),
                           [](const Registration* l, const Registration* r) {
                             return l->claimed_m < r->claimed_m;
                           });
    const Keyframe& old = *frames[pair.candidate];
    report.matched_stamp_ns = old.stamp_ns;
    report.matched_fraction = pair.result.matched_fraction;
    report.residual_rms_m = pair.result.residual_rms_m;
    report.information_per_point = pair.result.information_per_point;
    report.innovation_m = pair.innovation_m;
    report.innovation_yaw_rad = pair.innovation_yaw_rad;
    report.claimed_m = pair.claimed_m;
    report.path_between_m = read.path_m - old.path_m;
    report.outcome = pair.claimed_m <= config.maximum_claimed_m ? "accepted" : "far";
    report.accepted = pair.claimed_m <= config.maximum_claimed_m;
    if (report.accepted && act) {
      impl_->growGraph(frames, index);
      impl_->graph.addEdge(PoseGraphEdge{
          .from = pair.candidate,
          .to = index,
          .shift = Eigen::AngleAxisd{-old.yaw_rad, Eigen::Vector3d::UnitZ()} *
                   (pair.result.position - old.position),
          .turn_rad = wrapped(headingOf(pair.result.rotation) - old.yaw_rad),
          .shift_sigma_m = config.closure_sigma_m,
          .turn_sigma_rad = config.closure_turn_sigma_rad});
      impl_->graph.optimise(config.graph_iterations);
      ++impl_->closures;
      // The offset that carries this keyframe's filter pose to where the
      // obstacle memory has its place: beside the first keyframe laid where
      // a closure may pair with this one.
      const PoseGraphPose place =
          impl_->graph.laid(index, pair.candidate, config.maximum_claimed_m);
      report.target.yaw_rad = wrapped(place.yaw_rad - read.yaw_rad);
      report.target.translation =
          place.position - report.target.rotation() * read.position;
    }
  }
  report.closures = impl_->closures;
  report.reading_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - started)
                          .count();
  return report;
}

void LidarLoopClosure::retarget(const LidarFrameOffset& target) {
  const std::scoped_lock lock{impl_->mutex};
  impl_->target = target;
  impl_->retargeted = true;
}

LidarInertialEstimate LidarLoopClosure::apply(const LidarInertialEstimate& estimate) {
  const std::scoped_lock lock{impl_->mutex};
  if (!impl_->retargeted) {
    return estimate;
  }
  LidarFrameOffset& applied = impl_->applied;
  const Eigen::Vector3d position = estimate.position_ned_m;
  if (impl_->applied_stamp_ns > 0 && estimate.stamp_ns > impl_->applied_stamp_ns) {
    const double interval_s =
        1.0e-9 * static_cast<double>(estimate.stamp_ns - impl_->applied_stamp_ns);
    const double yaw_reach = impl_->config.offset_yaw_rate_radps * interval_s;
    const double yaw_change = std::clamp(
        wrapped(impl_->target.yaw_rad - applied.yaw_rad), -yaw_reach, yaw_reach);
    const Eigen::Vector3d published = applied.apply(position);
    Eigen::Vector3d remaining = impl_->target.apply(position) - published;
    const double reach = impl_->config.offset_rate_mps * interval_s;
    if (remaining.norm() > reach) {
      remaining *= reach / remaining.norm();
    }
    applied.yaw_rad += yaw_change;
    applied.translation = published + remaining - applied.rotation() * position;
  }
  impl_->applied_stamp_ns = std::max(impl_->applied_stamp_ns, estimate.stamp_ns);
  LidarInertialEstimate moved = estimate;
  const Eigen::Matrix3d rotation = applied.rotation();
  moved.position_ned_m = applied.apply(position);
  moved.velocity_ned_mps = rotation * estimate.velocity_ned_mps;
  moved.body_to_ned =
      Eigen::Quaterniond{rotation * estimate.body_to_ned.toRotationMatrix()}
          .normalized();
  return moved;
}

LidarFrameOffset LidarLoopClosure::applied() const {
  const std::scoped_lock lock{impl_->mutex};
  return impl_->applied;
}

std::string LidarLoopClosure::summary(const LidarLoopClosureReport& report) {
  std::array<char, 512> line{};
  std::snprintf(line.data(), line.size(),
                "LIDAR_LOOP_CLOSURE stamp_s=%.3f outcome=%s matched_stamp_s=%.3f "
                "keyframes=%zu candidates=%zu passing=%zu agreeing=%zu matched=%.3f "
                "residual_m=%.4f information=%.4f innovation_m=%.3f "
                "innovation_yaw_deg=%.3f claimed_m=%.3f "
                "path_between_m=%.1f target=(%.3f,%.3f,%.3f) target_yaw_deg=%.3f "
                "reading_ms=%.1f closures=%" PRIu64,
                1.0e-9 * static_cast<double>(report.stamp_ns), report.outcome,
                1.0e-9 * static_cast<double>(report.matched_stamp_ns), report.keyframes,
                report.candidates, report.passing, report.agreeing,
                report.matched_fraction, report.residual_rms_m,
                report.information_per_point, report.innovation_m,
                180.0 / std::numbers::pi * report.innovation_yaw_rad, report.claimed_m,
                report.path_between_m, report.target.translation.x(),
                report.target.translation.y(), report.target.translation.z(),
                180.0 / std::numbers::pi * report.target.yaw_rad, report.reading_ms,
                report.closures);
  return std::string{line.data()};
}

} // namespace drone_city_nav

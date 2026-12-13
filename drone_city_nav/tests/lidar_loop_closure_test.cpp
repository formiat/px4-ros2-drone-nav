#include "drone_city_nav/lidar_loop_closure.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

namespace drone_city_nav {
namespace {

// A hall in NED: walls at x and y of +-30 m, the floor at z = 0 and the
// ceiling at z = -8, and eight pillars a metre square placed unevenly, so
// that no two places look alike; sampled every 0.4 m.
[[nodiscard]] std::vector<Eigen::Vector3d> hallPoints() {
  std::vector<Eigen::Vector3d> points;
  constexpr double kStep{0.4};
  for (int i = 0; i <= 150; ++i) {
    const double a = -30.0 + kStep * i;
    for (int k = 0; k <= 20; ++k) {
      const double z = -8.0 + kStep * k;
      points.emplace_back(30.0, a, z);
      points.emplace_back(-30.0, a, z);
      points.emplace_back(a, 30.0, z);
      points.emplace_back(a, -30.0, z);
    }
    for (int j = 0; j <= 150; ++j) {
      const double b = -30.0 + kStep * j;
      points.emplace_back(a, b, 0.0);
      points.emplace_back(a, b, -8.0);
    }
  }
  constexpr std::array<std::array<double, 2>, 8> kPillars{{{-22.0, -5.0},
                                                           {-8.0, -24.0},
                                                           {4.0, -9.0},
                                                           {19.0, -21.0},
                                                           {23.0, 6.0},
                                                           {7.0, 21.0},
                                                           {-11.0, 12.0},
                                                           {-25.0, 25.0}}};
  for (const auto& [x, y] : kPillars) {
    for (int i = 0; i <= 4; ++i) {
      const double s = -0.5 + 0.25 * i;
      for (int k = 0; k <= 20; ++k) {
        const double z = -8.0 + kStep * k;
        points.emplace_back(x + s, y - 0.5, z);
        points.emplace_back(x + s, y + 0.5, z);
        points.emplace_back(x - 0.5, y + s, z);
        points.emplace_back(x + 0.5, y + s, z);
      }
    }
  }
  return points;
}

[[nodiscard]] std::vector<Eigen::Vector3d>
scanFrom(const std::vector<Eigen::Vector3d>& hall, const Eigen::Vector3d& position,
         const Eigen::Quaterniond& body_to_ned) {
  std::vector<Eigen::Vector3d> scan;
  const Eigen::Quaterniond ned_to_body = body_to_ned.conjugate();
  for (const Eigen::Vector3d& point : hall) {
    if ((point - position).norm() <= 35.0) {
      scan.push_back(ned_to_body * (point - position));
    }
  }
  return scan;
}

constexpr std::int64_t kSecond{1'000'000'000LL};

// The true pose a distance `s` along a square of 30 m round the hall's
// middle, 2 m over the floor, facing along it.
struct TruePose {
  Eigen::Vector3d position;
  double yaw_rad;
};

[[nodiscard]] TruePose alongSquare(const double s) {
  const double edge = std::fmod(s, 120.0);
  const int side = static_cast<int>(edge / 30.0);
  const double along = edge - 30.0 * side;
  switch (side) {
    case 0:
      return {{-15.0 + along, -15.0, -2.0}, 0.0};
    case 1:
      return {{15.0, -15.0 + along, -2.0}, 0.5 * std::numbers::pi};
    case 2:
      return {{15.0 - along, 15.0, -2.0}, std::numbers::pi};
    default:
      return {{-15.0, 15.0 - along, -2.0}, -0.5 * std::numbers::pi};
  }
}

[[nodiscard]] Eigen::Quaterniond headingTo(const double yaw_rad) {
  return Eigen::Quaterniond{Eigen::AngleAxisd{yaw_rad, Eigen::Vector3d::UnitZ()}};
}

// The filter's drift: 0.6 m and one degree over the 120 m of the square.
struct Drifted {
  Eigen::Vector3d position;
  Eigen::Quaterniond rotation;
};

[[nodiscard]] Drifted drifted(const double s) {
  const double share = s / 120.0;
  const TruePose pose = alongSquare(s);
  return {pose.position + share * Eigen::Vector3d{0.48, -0.36, 0.0},
          headingTo(pose.yaw_rad + share * std::numbers::pi / 180.0)};
}

// The square flown once and 5 m into its first side again, a keyframe every
// half metre of the truth's path, one a second; the scans are the truth's.
// With `slip` the filter carried a degenerate axis on the IMU for 26 s on
// the last side and stands that much further off from there.
void flySquare(LidarLoopClosure& closure, const std::vector<Eigen::Vector3d>& hall,
               const LidarInertialOdometryConfig& estimator,
               std::vector<LidarLoopClosure::Added>& added, std::vector<double>& along,
               const Eigen::Vector3d& slip = Eigen::Vector3d::Zero()) {
  for (int k = 0; k <= 250; ++k) {
    const double s = 0.5 * k;
    const TruePose truth = alongSquare(s);
    Drifted filter = drifted(s);
    const bool slipped = s >= 100.0;
    if (slipped) {
      filter.position += slip;
    }
    added.push_back(closure.add(
        k * kSecond,
        thinLidarScan(scanFrom(hall, truth.position, headingTo(truth.yaw_rad)),
                      estimator),
        filter.position, filter.rotation, slipped && slip.norm() > 0.0 ? 26.0 : 0.0));
    along.push_back(s);
  }
}

TEST(LidarLoopClosure, AReturnOverSeenGroundTakesTheDriftOff) {
  const std::vector<Eigen::Vector3d> hall = hallPoints();
  const LidarInertialOdometryConfig estimator;
  LidarLoopClosure closure{LidarLoopClosureConfig{}, estimator};
  std::vector<LidarLoopClosure::Added> added;
  std::vector<double> along;
  flySquare(closure, hall, estimator, added, along);
  // The last keyframe read: the second pass over the first side.
  std::size_t index = added.size() - 1U;
  while (!added[index].read) {
    --index;
  }
  const LidarLoopClosureReport report = closure.read(index, true);
  ASSERT_TRUE(report.accepted) << LidarLoopClosure::summary(report);
  EXPECT_GE(report.agreeing, 2U);
  const Drifted filter = drifted(along[index]);
  const Eigen::Vector3d truth = alongSquare(along[index]).position;
  const double before = (filter.position - truth).norm();
  const double after = (report.target.apply(filter.position) - truth).norm();
  EXPECT_GT(before, 0.5);
  EXPECT_LT(after, 0.5 * before) << "before " << before << " after " << after;
}

TEST(LidarLoopClosure, ASlipCarriedOnTheImuIsClosedFromTheOldKeyframesPlace) {
  const std::vector<Eigen::Vector3d> hall = hallPoints();
  const LidarInertialOdometryConfig estimator;
  LidarLoopClosure closure{LidarLoopClosureConfig{}, estimator};
  std::vector<LidarLoopClosure::Added> added;
  std::vector<double> along;
  flySquare(closure, hall, estimator, added, along, Eigen::Vector3d{4.0, 1.5, 0.0});
  std::size_t index = added.size() - 1U;
  while (!added[index].read) {
    --index;
  }
  const LidarLoopClosureReport report = closure.read(index, true);
  ASSERT_TRUE(report.accepted) << LidarLoopClosure::summary(report);
  const Eigen::Vector3d filter =
      drifted(along[index]).position + Eigen::Vector3d{4.0, 1.5, 0.0};
  const Eigen::Vector3d truth = alongSquare(along[index]).position;
  EXPECT_GT((filter - truth).norm(), 4.0);
  EXPECT_LT((report.target.apply(filter) - truth).norm(), 0.5)
      << LidarLoopClosure::summary(report) << " filter " << filter.transpose()
      << " truth " << truth.transpose();
}

// Two rounds of the square as the node runs them: a keyframe a second, its
// reading taken at once, the published frame following each closure; the
// filter drifts a third of what the other tests give it (0.2 m and a third
// of a degree a round: the closure's candidates lie by the filter's poses,
// which no closure corrects). The obstacle memory holds a place where the
// first round's published estimate laid it, drift and all, and the second
// round is to be published there: a frame that followed the graph's nodes,
// which share the loop's error out over the first round, would lay the far
// side a second time beside itself. (The square's keyframes lie half a metre
// apart to the millimetre and the drift shortens the filter's steps on two
// of its sides, four of them to under the candidates' two metres: the
// spread is taken at three steps.)
TEST(LidarLoopClosure, ALaterPassIsPublishedWhereTheFirstPassLaidThePlace) {
  const std::vector<Eigen::Vector3d> hall = hallPoints();
  const LidarInertialOdometryConfig estimator;
  LidarLoopClosureConfig config;
  config.candidate_spread_m = 1.4;
  LidarLoopClosure closure{config, estimator};
  std::vector<Eigen::Vector3d> laid;
  for (int k = 0; k <= 400; ++k) {
    const double s = 0.5 * k;
    const TruePose truth = alongSquare(s);
    const Drifted full = drifted(s);
    const Eigen::Vector3d position =
        truth.position + (full.position - truth.position) / 3.0;
    const Eigen::Quaterniond rotation =
        headingTo(truth.yaw_rad + s / 120.0 * std::numbers::pi / 540.0);
    const LidarLoopClosure::Added added = closure.add(
        k * kSecond,
        thinLidarScan(scanFrom(hall, truth.position, headingTo(truth.yaw_rad)),
                      estimator),
        position, rotation, 0.0);
    if (added.read) {
      const LidarLoopClosureReport report = closure.read(added.index, true);
      if (report.accepted) {
        closure.retarget(report.target);
      }
    }
    LidarInertialEstimate estimate;
    estimate.stamp_ns = k * kSecond;
    estimate.position_ned_m = position;
    estimate.body_to_ned = rotation;
    laid.emplace_back(closure.apply(estimate).position_ned_m - truth.position);
  }
  // The far side of the square, 50 to 70 m into each round: the first round
  // laid it 0.08 to 0.12 m off the truth.
  double first_round_off = 0.0;
  double worst = 0.0;
  for (std::size_t k = 100U; k <= 140U; ++k) {
    first_round_off = std::max(first_round_off, laid[k].norm());
    worst = std::max(worst, (laid[k + 240U] - laid[k]).norm());
  }
  EXPECT_GT(first_round_off, 0.1);
  EXPECT_LT(worst, 0.04) << "the second round lays the far side " << worst
                         << " m from where the first round laid it";
}

TEST(LidarLoopClosure, AnotherPlaceWhereTheEstimateSaysAnOldOneIsRefused) {
  const std::vector<Eigen::Vector3d> hall = hallPoints();
  const LidarInertialOdometryConfig estimator;
  LidarLoopClosure closure{LidarLoopClosureConfig{}, estimator};
  std::vector<LidarLoopClosure::Added> added;
  std::vector<double> along;
  flySquare(closure, hall, estimator, added, along);
  // A scan taken in the far corner of the square, 21 m from the start by the
  // truth, where the filter believes the vehicle stands at the start.
  const TruePose elsewhere = alongSquare(60.0);
  const Drifted believed = drifted(0.0);
  const LidarLoopClosure::Added wrong = closure.add(
      400 * kSecond,
      thinLidarScan(scanFrom(hall, elsewhere.position, headingTo(elsewhere.yaw_rad)),
                    estimator),
      believed.position + Eigen::Vector3d{0.0, 0.1, 0.0}, believed.rotation, 0.0);
  const LidarLoopClosureReport report = closure.read(wrong.index, true);
  EXPECT_GT(report.candidates, 0U);
  EXPECT_FALSE(report.accepted) << LidarLoopClosure::summary(report);
}

TEST(LidarLoopClosure, WithNoClosureTheEstimatePassesUnchanged) {
  LidarLoopClosure closure{LidarLoopClosureConfig{}, LidarInertialOdometryConfig{}};
  LidarInertialEstimate estimate;
  estimate.stamp_ns = 3 * kSecond;
  estimate.position_ned_m = {12.345678901234, -7.6543210987, -2.000000001};
  estimate.velocity_ned_mps = {1.1, 2.2, 0.3};
  estimate.body_to_ned = Eigen::Quaterniond{0.7, 0.1, -0.1, 0.7}.normalized();
  for (int k = 0; k < 3; ++k) {
    estimate.stamp_ns += kSecond / 10;
    const LidarInertialEstimate published = closure.apply(estimate);
    EXPECT_EQ(published.position_ned_m, estimate.position_ned_m);
    EXPECT_EQ(published.velocity_ned_mps, estimate.velocity_ned_mps);
    EXPECT_EQ(published.body_to_ned.coeffs(), estimate.body_to_ned.coeffs());
  }
}

TEST(LidarLoopClosure, ThePublishedFrameFollowsAClosureAtItsRates) {
  LidarLoopClosureConfig config;
  LidarLoopClosure closure{config, LidarInertialOdometryConfig{}};
  LidarInertialEstimate estimate;
  estimate.stamp_ns = kSecond;
  estimate.position_ned_m = {40.0, 0.0, -2.0};
  static_cast<void>(closure.apply(estimate));
  closure.retarget(LidarFrameOffset{.yaw_rad = 0.02, .translation = {1.0, 0.0, 0.0}});
  Eigen::Vector3d last = estimate.position_ned_m;
  for (int k = 0; k < 100; ++k) {
    estimate.stamp_ns += kSecond / 10;
    const LidarInertialEstimate published = closure.apply(estimate);
    // A tenth of a second: no more than 0.02 m of the published position.
    EXPECT_LE((published.position_ned_m - last).norm(),
              0.1 * config.offset_rate_mps + 1e-9);
    last = published.position_ned_m;
  }
  const LidarFrameOffset target{.yaw_rad = 0.02, .translation = {1.0, 0.0, 0.0}};
  EXPECT_NEAR((last - target.apply(estimate.position_ned_m)).norm(), 0.0, 1e-6);
}

} // namespace
} // namespace drone_city_nav

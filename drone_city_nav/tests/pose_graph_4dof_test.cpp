#include "drone_city_nav/pose_graph_4dof.hpp"

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <vector>

namespace drone_city_nav {
namespace {

constexpr double kDegree{std::numbers::pi / 180.0};

[[nodiscard]] Eigen::Matrix3d aboutVertical(const double yaw_rad) {
  return Eigen::AngleAxisd{yaw_rad, Eigen::Vector3d::UnitZ()}.toRotationMatrix();
}

// The node `to` from the node `from`, as an edge reads it.
[[nodiscard]] PoseGraphEdge between(const std::size_t from_index,
                                    const PoseGraphPose& from,
                                    const std::size_t to_index, const PoseGraphPose& to,
                                    const double shift_sigma_m,
                                    const double turn_sigma_rad) {
  return PoseGraphEdge{
      .from = from_index,
      .to = to_index,
      .shift = aboutVertical(-from.yaw_rad) * (to.position - from.position),
      .turn_rad = std::remainder(to.yaw_rad - from.yaw_rad, 2.0 * std::numbers::pi),
      .shift_sigma_m = shift_sigma_m,
      .turn_sigma_rad = turn_sigma_rad};
}

// A square flown once round, a keyframe every metre, back to its start: the
// true poses.
[[nodiscard]] std::vector<PoseGraphPose> square(const int side_m) {
  std::vector<PoseGraphPose> poses;
  PoseGraphPose pose;
  for (int leg = 0; leg < 4; ++leg) {
    for (int step = 0; step < side_m; ++step) {
      poses.push_back(pose);
      pose.position += aboutVertical(pose.yaw_rad) * Eigen::Vector3d{1.0, 0.0, 0.01};
    }
    pose.yaw_rad += 90.0 * kDegree;
  }
  pose.yaw_rad = 0.0;
  poses.push_back(pose);
  return poses;
}

// The graph of a route as an odometry that drifts lays it: each step read
// with noise, a scale error and a heading bias, the nodes put where the
// readings add up to.
struct DriftedRoute {
  PoseGraph4Dof graph;
  std::vector<PoseGraphPose> laid;
};

[[nodiscard]] DriftedRoute drifted(const std::vector<PoseGraphPose>& truth) {
  std::mt19937 generator{7U};
  std::normal_distribution<double> shift_noise{0.0, 0.01};
  std::normal_distribution<double> turn_noise{0.0, 0.05 * kDegree};
  DriftedRoute route;
  PoseGraphPose pose = truth.front();
  route.graph.addNode(pose, pose);
  route.laid.push_back(pose);
  for (std::size_t i = 1U; i < truth.size(); ++i) {
    PoseGraphEdge edge =
        between(i - 1U, truth[i - 1U], i, truth[i], 0.02, 0.1 * kDegree);
    edge.shift = 1.01 * edge.shift + Eigen::Vector3d{shift_noise(generator),
                                                     shift_noise(generator),
                                                     shift_noise(generator)};
    edge.turn_rad += 0.02 * kDegree + turn_noise(generator);
    pose.position += aboutVertical(pose.yaw_rad) * edge.shift;
    pose.yaw_rad += edge.turn_rad;
    route.graph.addNode(pose, pose);
    route.graph.addEdge(edge);
    route.laid.push_back(pose);
  }
  return route;
}

TEST(PoseGraph4DofTest, AnEdgeReadsNothingWhereTheNodesAgreeWithIt) {
  PoseGraph4Dof graph;
  const PoseGraphPose first{{1.0, 2.0, -3.0}, 0.4};
  const PoseGraphPose second{{4.0, -1.0, -2.5}, -2.9};
  graph.addNode(first, first);
  graph.addNode(second, second);
  const PoseGraphEdge edge = between(0U, first, 1U, second, 0.1, 0.01);
  EXPECT_LT(graph.residual(edge).position.norm(), 1.0e-12);
  EXPECT_NEAR(graph.residual(edge).yaw_rad, 0.0, 1.0e-12);
  PoseGraphEdge shifted = edge;
  shifted.shift.x() += 0.5;
  shifted.turn_rad -= 0.2;
  EXPECT_NEAR(graph.residual(shifted).position.x(), -0.5, 1.0e-12);
  EXPECT_NEAR(graph.residual(shifted).yaw_rad, 0.2, 1.0e-12);
}

TEST(PoseGraph4DofTest, ALoopOfNoisyOdometryIsClosedByItsClosure) {
  const std::vector<PoseGraphPose> truth = square(40);
  DriftedRoute route = drifted(truth);
  const std::size_t last = truth.size() - 1U;
  // The odometry alone comes home well off: the loop is worth closing.
  const double drift_m = (route.laid[last].position - truth[last].position).norm();
  ASSERT_GT(drift_m, 1.0);
  // The closure: the last keyframe saw the first one again, where it truly is.
  route.graph.addEdge(between(0U, truth[0U], last, truth[last], 0.1, 0.5 * kDegree));
  const int iterations = route.graph.optimise(10);
  EXPECT_LT(iterations, 10);
  EXPECT_LT((route.graph.node(last).position - truth[last].position).norm(), 0.15);
  EXPECT_NEAR(route.graph.node(last).yaw_rad, truth[last].yaw_rad, 0.5 * kDegree);
  // The anchor stands, and the correction is spread over the loop: no node
  // lies as far from the truth as the odometry had left the last one, and
  // the route as a whole lies nearer (its scale error no closure removes).
  EXPECT_TRUE(route.graph.node(0U).position.isApprox(truth[0U].position));
  double worst_m = 0.0;
  double mean_before_m = 0.0;
  double mean_after_m = 0.0;
  for (std::size_t i = 0U; i < truth.size(); ++i) {
    const double after_m = (route.graph.node(i).position - truth[i].position).norm();
    worst_m = std::max(worst_m, after_m);
    mean_after_m += after_m / static_cast<double>(truth.size());
    mean_before_m += (route.laid[i].position - truth[i].position).norm() /
                     static_cast<double>(truth.size());
  }
  EXPECT_LT(worst_m, drift_m);
  EXPECT_LT(mean_after_m, 0.7 * mean_before_m);
}

TEST(PoseGraph4DofTest, AClosureMovesNothingBeforeTheKeyframeItReturnsTo) {
  const std::vector<PoseGraphPose> truth = square(40);
  DriftedRoute route = drifted(truth);
  const std::size_t returned_to = 30U;
  const std::size_t last = truth.size() - 1U;
  // The last keyframe sees the thirtieth again, as that one was laid: what
  // was laid there stays, and the route after it is brought to agree.
  PoseGraphEdge closure =
      between(returned_to, truth[returned_to], last, truth[last], 0.1, 0.5 * kDegree);
  route.graph.addEdge(closure);
  route.graph.optimise(10);
  for (std::size_t i = 0U; i <= returned_to; ++i) {
    EXPECT_LT((route.graph.node(i).position - route.laid[i].position).norm(), 1.0e-6);
    EXPECT_NEAR(route.graph.node(i).yaw_rad, route.laid[i].yaw_rad, 1.0e-8);
  }
  EXPECT_LT(route.graph.residual(closure).position.norm(), 0.1);
  EXPECT_GT((route.graph.node(last).position - route.laid[last].position).norm(), 0.5);
}

// The square flown a second time, each keyframe closed on the first round's
// keyframe of its place. The obstacle memory holds the first round where
// its odometry laid it; the graph has moved the first round's nodes to share
// the loop's error out, and a frame that followed the nodes would lay the
// second round beside the first. (The square climbs a centimetre a metre:
// the second round flies 1.6 m over the first.)
TEST(PoseGraph4DofTest, ALaterPassIsLaidWhereTheFirstPassLaidThePlace) {
  const std::vector<PoseGraphPose> truth = square(40);
  DriftedRoute route = drifted(truth);
  const std::size_t round = truth.size() - 1U;
  route.graph.addEdge(between(0U, truth[0U], round, truth[round], 0.1, 0.5 * kDegree));
  route.graph.optimise(10);
  PoseGraphPose published = route.graph.laid(round, 0U, 1.5);
  double graph_moved_m = 0.0;
  double worst_m = 0.0;
  const Eigen::Vector3d climbed = truth[round].position - truth[0U].position;
  for (std::size_t i = 1U; i < round; ++i) {
    // The odometry's step, read as the first round's was.
    PoseGraphEdge step = between(round + i - 1U, truth[i - 1U], round + i, truth[i],
                                 0.02, 0.1 * kDegree);
    step.shift *= 1.01;
    step.turn_rad += 0.02 * kDegree;
    const PoseGraphPose& before = route.graph.node(round + i - 1U);
    route.graph.addNode(
        PoseGraphPose{before.position + aboutVertical(before.yaw_rad) * step.shift,
                      before.yaw_rad + step.turn_rad},
        PoseGraphPose{published.position +
                          aboutVertical(published.yaw_rad) * step.shift,
                      published.yaw_rad + step.turn_rad});
    route.graph.addEdge(step);
    const PoseGraphPose over{truth[i].position + climbed, truth[i].yaw_rad};
    route.graph.addEdge(between(i, truth[i], round + i, over, 0.1, 0.5 * kDegree));
    route.graph.optimise(10);
    published = route.graph.laid(round + i, i, 1.5);
    const Eigen::Vector3d first_round = route.laid[i].position + climbed;
    worst_m = std::max(worst_m, (published.position - first_round).norm());
    graph_moved_m = std::max(
        graph_moved_m, (route.graph.node(round + i).position - first_round).norm());
  }
  EXPECT_GT(graph_moved_m, 0.5);
  EXPECT_LT(worst_m, 0.1);
}

// Out along a line and back, the odometry blind over one step and reading a
// metre where the vehicle went four: everything past the step was laid three
// metres short. A closure on a keyframe before the step shows it, and the
// graph takes the three metres off the blind edge. A keyframe that returns
// past the step is not put back where the slipped pass was laid.
TEST(PoseGraph4DofTest, WhatTheGraphTakesOffABlindEdgeIsNoLayingToFollow) {
  PoseGraph4Dof graph;
  const auto truly = [](const std::size_t i) {
    return PoseGraphPose{{static_cast<double>(i) + (i > 10U ? 3.0 : 0.0), 0.0, 0.0},
                         0.0};
  };
  PoseGraphPose laid;
  graph.addNode(laid, laid);
  for (std::size_t i = 1U; i <= 20U; ++i) {
    laid.position.x() += 1.0;
    graph.addNode(laid, laid);
    graph.addEdge(PoseGraphEdge{.from = i - 1U,
                                .to = i,
                                .shift = {1.0, 0.0, 0.0},
                                .turn_rad = 0.0,
                                .shift_sigma_m = i == 11U ? 5.0 : 0.02,
                                .turn_sigma_rad = 0.1 * kDegree,
                                .blind = i == 11U});
  }
  // Back to the fifth keyframe's place, before the step, and seen there.
  laid.position.x() -= 18.0;
  graph.addNode(laid, laid);
  graph.addEdge(between(20U, truly(20U), 21U, truly(5U), 0.02, 0.1 * kDegree));
  graph.addEdge(between(5U, truly(5U), 21U, truly(5U), 0.1, 0.5 * kDegree));
  graph.optimise(10);
  const PoseGraphPose home = graph.laid(21U, 5U, 1.5);
  EXPECT_NEAR(home.position.x(), 5.0, 0.05);
  // On to the fifteenth keyframe's place, past the step, laid at 15 m and
  // truly at 18.
  const PoseGraphPose placed{{home.position.x() + 13.0, 0.0, 0.0}, 0.0};
  graph.addNode(PoseGraphPose{{graph.node(21U).position.x() + 13.0, 0.0, 0.0}, 0.0},
                placed);
  graph.addEdge(between(21U, truly(5U), 22U, truly(15U), 0.02, 0.1 * kDegree));
  graph.addEdge(between(15U, truly(15U), 22U, truly(15U), 0.1, 0.5 * kDegree));
  graph.optimise(10);
  EXPECT_NEAR(graph.laid(22U, 15U, 1.5).position.x(), 18.0, 0.1);
}

TEST(PoseGraph4DofTest, AGraphWithoutAnEdgeIsLeftAsItIs) {
  PoseGraph4Dof graph;
  EXPECT_EQ(graph.optimise(5), 0);
  graph.addNode(PoseGraphPose{{1.0, 0.0, 0.0}, 0.1},
                PoseGraphPose{{1.0, 0.0, 0.0}, 0.1});
  graph.addNode(PoseGraphPose{{2.0, 0.0, 0.0}, 0.2},
                PoseGraphPose{{2.0, 0.0, 0.0}, 0.2});
  EXPECT_EQ(graph.optimise(5), 0);
  EXPECT_EQ(graph.node(1U).position.x(), 2.0);
  EXPECT_EQ(graph.nodeCount(), 2U);
  EXPECT_EQ(graph.edgeCount(), 0U);
}

} // namespace
} // namespace drone_city_nav

#pragma once
// A pose graph over the flight's keyframes (roadmap item 41 stage 2): each
// node is where a keyframe was and which way it faced about the vertical; an
// edge says how one keyframe lay from another, by the odometry between
// neighbours or by a loop closure between a keyframe and one it saw again.
// Four degrees of freedom: roll and pitch are observed by gravity in the
// filter and are not the graph's to move. The first node is the anchor and
// stays where it was put. Solved by Gauss-Newton on a sparse Cholesky
// factorisation; a flight holds a few thousand keyframes at most.
//
// The graph moves an old keyframe to share a loop's error out, and the
// obstacle memory stays as it was laid: every node keeps the pose its
// keyframe was published at, and laid() answers where the memory has a
// node's place, which is where the published frame is to put it.

#include <Eigen/Core>
#include <cstddef>
#include <vector>

namespace drone_city_nav {

struct PoseGraphPose {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  double yaw_rad{0.0};
};

// The node `to` as seen from the node `from`: the shift in `from`'s heading
// frame and the turn, each with the standard deviation the edge is known to.
struct PoseGraphEdge {
  std::size_t from{0U};
  std::size_t to{0U};
  Eigen::Vector3d shift{Eigen::Vector3d::Zero()};
  double turn_rad{0.0};
  double shift_sigma_m{1.0};
  double turn_sigma_rad{1.0};
  // The odometry ran blind over this edge (an axis carried on the IMU, a
  // filter started again): what the graph takes off it is a slip of the
  // estimate, and no drift of it.
  bool blind{false};
};

class PoseGraph4Dof {
public:
  // A node at its first estimate, and the pose its keyframe was published
  // at: where what it saw was laid in the obstacle memory. Its index.
  std::size_t addNode(const PoseGraphPose& pose, const PoseGraphPose& laid);
  void addEdge(const PoseGraphEdge& edge);

  // What the edge would read at the nodes' present poses, less what it says:
  // the shift's difference in `from`'s heading frame and the turn's.
  [[nodiscard]] PoseGraphPose residual(const PoseGraphEdge& edge) const;

  // Gauss-Newton until the largest step is under a millimetre and a
  // thousandth of a degree, `maximum_iterations` at most; the iterations run.
  int optimise(int maximum_iterations);

  // Where the obstacle memory has the place of `node`: the node as the graph
  // has it against the first node within `radius_m` of it among the nodes up
  // to `old` (`old` itself when none is), that one where it was laid. A
  // frame that follows the graph's own nodes lays a later pass beside the
  // first, by what the graph moved the first since (a voxel of the memory in
  // r5157 and r5164). What the graph has taken off a blind edge before that
  // node since it was laid is no laying to follow, and is added.
  [[nodiscard]] PoseGraphPose laid(std::size_t node, std::size_t old,
                                   double radius_m) const;

  [[nodiscard]] const PoseGraphPose& node(const std::size_t index) const {
    return nodes_.at(index);
  }

  [[nodiscard]] std::size_t nodeCount() const noexcept {
    return nodes_.size();
  }

  [[nodiscard]] std::size_t edgeCount() const noexcept {
    return edges_.size();
  }

private:
  // What the graph has taken off the blind edges up to a node.
  [[nodiscard]] Eigen::Vector3d slipUpTo(std::size_t node) const;

  std::vector<PoseGraphPose> nodes_;
  std::vector<PoseGraphEdge> edges_;
  // For every node, the pose it was laid at and what the graph had taken off
  // the blind edges by then.
  std::vector<PoseGraphPose> laid_;
  std::vector<Eigen::Vector3d> slip_when_laid_;
};

} // namespace drone_city_nav

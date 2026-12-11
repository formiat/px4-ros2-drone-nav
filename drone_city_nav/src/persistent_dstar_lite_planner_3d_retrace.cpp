#include <cstddef>
#include <ranges>
#include <span>
#include <vector>

#include "persistent_dstar_lite_planner_3d_internal.hpp"

// The way back along the flown trail: the order the feasibility search takes
// its frontier in for an objective the vehicle has come from.

namespace drone_city_nav::detail {

void FeasiblePathSearch3D::beginObjective(const std::span<const Point3> flown_trail) {
  reset();
  way_back_s_.clear();
  flown_trail_.assign(flown_trail.begin(), flown_trail.end());
}

void FeasiblePathSearch3D::markWayBack(const Endpoints3D& endpoints) {
  // A goal behind a wall the straight line meets is entered from somewhere
  // else, and a frontier ordered by the straight line labels everything
  // nearer than the way round before it finds the entrance: a patrolling
  // vehicle stood 19 to 66 s at an end of its lap while the search labelled
  // 200 to 600 thousand nodes for the other end, 62 m away in a covered
  // storey entered from its far side (r5026, r5027; specification K114). The
  // vehicle had flown from that goal, and where it flew the body passes. So
  // the frontier is taken along the trail first: the nodes beside the trail
  // rank by the time left along it and every other node after them. The
  // route is still the search's own, the least ranked cost among the marked
  // nodes: a chain of the trail points' nearest nodes took any edge the
  // lattice prices, at no clearance beside a column, and the controller
  // certified no horizon along it (r5133 stood 1200 s on such a route). A
  // way the memory has closed leaves the search as it was, one rank later.
  if (flown_trail_.empty()) {
    return;
  }
  std::vector<PersistentPlannerNode3D> nodes;
  bool reaches_goal{false};
  for (const Point3& point : std::views::reverse(flown_trail_)) {
    const PersistentPlannerNode3D node = lattice_->nearestNode(point);
    if (nodes.empty() || !(node == nodes.back())) {
      nodes.push_back(node);
    }
    if (node == goal_ || distance3D(lattice_->pointFor(node), endpoints.mission_goal) <=
                             config_->goal_tolerance_m) {
      reaches_goal = true;
      break;
    }
  }
  flown_trail_.clear();
  if (!reaches_goal) {
    return;
  }
  // From the goal's end, so a node beside two stretches of the trail keeps
  // the lesser time and the search cuts the loop between them.
  double remaining_s{0.0};
  for (std::size_t index = nodes.size(); index-- > 0U;) {
    if (index + 1U < nodes.size()) {
      remaining_s += lattice_->heuristic(nodes[index], nodes[index + 1U]);
    }
    const auto mark = [&](const PersistentPlannerNode3D node) {
      way_back_s_.try_emplace(lattice_->linearIndex(node), remaining_s);
    };
    mark(nodes[index]);
    lattice_->forEachAdjacentNode(nodes[index], mark);
  }
}

double FeasiblePathSearch3D::remainingS(const std::size_t index,
                                        const PersistentPlannerNode3D node) const {
  // Later than any time left along a trail the node keeps (two thousand
  // points), and small enough to keep the order among the unmarked nodes.
  constexpr double kOffTheWayBackS{1.0e6};
  if (way_back_s_.empty()) {
    return lattice_->heuristic(node, goal_);
  }
  const auto marked = way_back_s_.find(index);
  return marked != way_back_s_.end()
             ? marked->second
             : kOffTheWayBackS + lattice_->heuristic(node, goal_);
}

} // namespace drone_city_nav::detail

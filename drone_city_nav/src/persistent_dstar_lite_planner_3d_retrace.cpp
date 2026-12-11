#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <optional>
#include <queue>
#include <ranges>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

#include "persistent_dstar_lite_planner_3d_internal.hpp"

// The way back along the flown trail: the first answer of the feasibility
// search to a new objective the vehicle has come from.

namespace drone_city_nav::detail {

void FeasiblePathSearch3D::beginObjective(const std::span<const Point3> flown_trail,
                                          const std::uint64_t mission_epoch) {
  reset();
  // Once an objective: the searches start over within one whenever its goal
  // anchor moves, and the way back the first of them did not yield is not
  // walked again for each.
  if (mission_epoch != retraced_mission_epoch_) {
    retraced_mission_epoch_ = mission_epoch;
    retrace_trail_.assign(flown_trail.begin(), flown_trail.end());
  }
}

void FeasiblePathSearch3D::retrace(const std::span<const Point3> trail,
                                   const Endpoints3D& endpoints) {
  // A goal behind a wall the straight line meets is entered from somewhere
  // else, and the frontier, ordered by the straight line, labels everything
  // nearer than the way round before it finds the entrance: a patrolling
  // vehicle stood 19 to 66 s at an end of its lap while the search labelled
  // 200 to 600 thousand nodes for the other end, 62 m away in a covered
  // storey entered from its far side (r5026, r5027; specification K114). The
  // vehicle had flown from that goal. Every trail point is a pose its body
  // occupied, so the way back along the trail is a route before any search.
  // It enters as labels, and the candidate it yields is validated, swept and,
  // where the memory now refuses an edge of it, withheld as any other is.
  struct Step {
    PersistentPlannerNode3D node{};
    double cost_s{0.0};
  };

  const auto terminal = [&](const PersistentPlannerNode3D node) {
    return node == goal_ ||
           distance3D(lattice_->pointFor(node), endpoints.mission_goal) <=
               config_->goal_tolerance_m;
  };
  if (terminal(anchor_)) {
    return;
  }
  std::vector<Step> chain{Step{.node = anchor_}};
  const auto in_chain = [&](const PersistentPlannerNode3D node) {
    return std::ranges::find(chain, node, &Step::node);
  };
  const auto append = [&](const PersistentPlannerNode3D node, const double cost_s) {
    if (const auto seen = in_chain(node); seen != chain.end()) {
      // The way back came through this node before; what lies between is a
      // loop it leaves out.
      chain.erase(std::next(seen), chain.end());
      return;
    }
    chain.push_back(Step{.node = node, .cost_s = cost_s});
  };
  const auto edge_cost_s = [&](const PersistentPlannerNode3D from,
                               const PersistentPlannerNode3D to) {
    return rejected_edges_.contains(canonicalEdge(from, to))
               ? std::numeric_limits<double>::infinity()
               : lattice_->rankedEdgeCost(
                     from, to, config_->feasibility_clearance_ranking_distance_m);
  };
  // The lattice path from the chain's end to a trail point's node: one edge
  // where the two are neighbours the lattice joins, and otherwise what a
  // best-first search of a bounded number of expansions finds. The vehicle
  // flew between the nodes, and the node nearest a point beside a wall may be
  // one the lattice reaches only round its neighbour. The walk as a whole is
  // bounded too: it runs inside one update.
  constexpr std::size_t kMaximumHopExpansions{256U};
  constexpr std::size_t kMaximumWalkExpansions{2048U};
  std::size_t walk_expansions{0U};

  struct Reached {
    double cost_s{0.0};
    std::size_t parent{0U};
  };

  const auto extend = [&](const PersistentPlannerNode3D to) {
    const Step from = chain.back();
    bool neighbours{false};
    lattice_->forEachAdjacentNode(from.node, [&](const PersistentPlannerNode3D node) {
      neighbours = neighbours || node == to;
    });
    if (neighbours) {
      if (const double cost_s = from.cost_s + edge_cost_s(from.node, to);
          std::isfinite(cost_s)) {
        append(to, cost_s);
        return true;
      }
    }
    const std::size_t from_index = lattice_->linearIndex(from.node);
    const std::size_t to_index = lattice_->linearIndex(to);
    std::unordered_map<std::size_t, Reached> reached{
        {from_index, Reached{.cost_s = from.cost_s, .parent = from_index}}};
    using Entry = std::pair<double, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
    open.emplace(lattice_->heuristic(from.node, to), from_index);
    for (std::size_t expansions = 0U;
         !open.empty() && open.top().second != to_index &&
         expansions < kMaximumHopExpansions && walk_expansions < kMaximumWalkExpansions;
         ++expansions, ++walk_expansions) {
      const std::size_t current_index = open.top().second;
      open.pop();
      const PersistentPlannerNode3D current = lattice_->nodeAt(current_index);
      const double cost_s = reached.at(current_index).cost_s;
      lattice_->forEachAdjacentNode(current, [&](const PersistentPlannerNode3D next) {
        const double next_cost_s = cost_s + edge_cost_s(current, next);
        if (!std::isfinite(next_cost_s)) {
          return;
        }
        const auto [entry, inserted] = reached.try_emplace(
            lattice_->linearIndex(next),
            Reached{.cost_s = next_cost_s, .parent = current_index});
        if (!inserted) {
          if (entry->second.cost_s <= next_cost_s) {
            return;
          }
          entry->second = Reached{.cost_s = next_cost_s, .parent = current_index};
        }
        open.emplace(next_cost_s + lattice_->heuristic(next, to), entry->first);
      });
    }
    if (open.empty() || open.top().second != to_index) {
      return false;
    }
    std::vector<std::size_t> hop;
    for (std::size_t index = to_index; index != from_index;
         index = reached.at(index).parent) {
      hop.push_back(index);
    }
    for (const std::size_t index : std::views::reverse(hop)) {
      append(lattice_->nodeAt(index), reached.at(index).cost_s);
    }
    return true;
  };
  // Trail points in a row the chain may fail to reach before the way back is
  // given up.
  constexpr std::size_t kMaximumMissedPoints{3U};
  // The sweep is the authority on the way back as on any candidate. An edge
  // of it the lattice priced and the sweep refuses is withheld, as the search
  // withholds it, and the trail is walked again round it.
  constexpr std::size_t kMaximumWalks{4U};
  bool swept{false};
  for (std::size_t walk = 0U; walk < kMaximumWalks && !swept; ++walk) {
    chain.assign(1U, Step{.node = anchor_});
    std::size_t missed{0U};
    bool reached{false};
    for (const Point3& point : std::views::reverse(trail)) {
      const PersistentPlannerNode3D node = lattice_->nearestNode(point);
      if (node == chain.back().node) {
        continue;
      }
      if (in_chain(node) != chain.end()) {
        append(node, 0.0);
        missed = 0U;
        continue;
      }
      if (!extend(node)) {
        if (++missed > kMaximumMissedPoints) {
          return;
        }
        continue;
      }
      missed = 0U;
      if (terminal(node)) {
        reached = true;
        break;
      }
    }
    if (!reached) {
      return;
    }
    std::vector<PersistentPlannerNode3D> nodes;
    nodes.reserve(chain.size());
    std::ranges::transform(chain, std::back_inserter(nodes), &Step::node);
    const std::optional<std::vector<Point3>> path =
        pathFromNodes(endpoints, nodes, /*append_exact_goal=*/false);
    if (!path.has_value()) {
      return;
    }
    const std::optional<std::size_t> invalid_segment =
        lattice_->firstInvalidSegment(*path);
    if (!invalid_segment.has_value()) {
      swept = true;
      break;
    }
    const std::optional<PlannerLattice3D::PathSegmentEdge3D> priced =
        lattice_->pricedEdgeForSegment(*path, *invalid_segment);
    if (!priced.has_value()) {
      return;
    }
    const PersistentPlannerEdge3D edge = canonicalEdge(priced->from, priced->to);
    static_cast<void>(lattice_->rejectEdgeBySweep(edge));
    rejected_edges_.insert(edge);
  }
  if (!swept) {
    return;
  }
  auto parent = static_cast<std::uint32_t>(lattice_->linearIndex(anchor_));
  for (std::size_t position = 1U; position < chain.size(); ++position) {
    const std::size_t index = lattice_->linearIndex(chain[position].node);
    static_cast<void>(label(index, chain[position].cost_s, parent,
                            static_cast<std::uint32_t>(position)));
    push(index, chain[position].node);
    parent = static_cast<std::uint32_t>(index);
  }
  // The chain's last node goes to the head of the queue, and the search ends
  // on it as on any node it expands: by the goal's connector where one clears
  // the body, on the node itself where none does.
  for (const bool goal_connector : {true, false}) {
    ++queue_sequence_;
    open_.push(FeasibilityQueueEntry3D{
        .estimated_total_s = 0.0,
        .cost_from_start_s = chain.back().cost_s,
        .depth = chain.size() - 1U,
        .node = chain.back().node,
        .sequence = queue_sequence_,
        .goal_connector = goal_connector,
    });
  }
}

} // namespace drone_city_nav::detail

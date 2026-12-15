#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <queue>
#include <ranges>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

#include "persistent_dstar_lite_planner_3d_internal.hpp"

namespace drone_city_nav::detail {
namespace {

constexpr double kCostTolerance{1.0e-12};

[[nodiscard]] bool approximatelyEqual(const double first,
                                      const double second) noexcept {
  if (std::isinf(first) || std::isinf(second)) {
    return first == second;
  }
  return std::abs(first - second) <=
         kCostTolerance * std::max({1.0, std::abs(first), std::abs(second)});
}

} // namespace

std::vector<PersistentPlannerNode3D>
DStarLiteSession3D::descent(const PersistentPlannerNode3D from,
                            const std::chrono::steady_clock::time_point deadline) {
  const auto costToGoalOf =
      [this](const PersistentPlannerNode3D node) -> std::optional<double> {
    const auto record = records_.find(node);
    return record != records_.end() && std::isfinite(record->second.g)
               ? std::optional<double>{record->second.g}
               : std::nullopt;
  };
  const std::optional<double> from_cost_to_goal = costToGoalOf(from);
  if (!from_cost_to_goal.has_value()) {
    return {};
  }

  // A forward search from the node with the labels as its estimate of what
  // remains. Over labels that are true it expands the nodes of the cheapest
  // route and no others, the walk down the labels it replaces. Over labels
  // the changes have left stale that walk circled or ended at a wall (every
  // failed descent of a replayed flight was a circle), with the session
  // reporting its search complete; this one goes round, on the edges as they
  // are priced now.
  struct Entry {
    double total{0.0};
    double goal_heuristic{0.0};
    PersistentPlannerNode3D node{};
  };

  const auto later = [](const Entry& first, const Entry& second) {
    if (!approximatelyEqual(first.total, second.total)) {
      return first.total > second.total;
    }
    if (!approximatelyEqual(first.goal_heuristic, second.goal_heuristic)) {
      return first.goal_heuristic > second.goal_heuristic;
    }
    return nodeLess(second.node, first.node);
  };

  struct Reached {
    double cost{0.0};
    PersistentPlannerNode3D parent{};
  };

  std::priority_queue<Entry, std::vector<Entry>, decltype(later)> open{later};
  std::unordered_map<PersistentPlannerNode3D, Reached, PersistentPlannerNode3DHash>
      reached;
  reached.emplace(from, Reached{.cost = 0.0, .parent = from});
  open.push(Entry{.total = *from_cost_to_goal,
                  .goal_heuristic = lattice_->heuristic(from, goal_),
                  .node = from});
  for (std::size_t expanded = 0U;
       !open.empty() && expanded < config_->maximum_extracted_path_nodes &&
       std::chrono::steady_clock::now() < deadline;
       ++expanded) {
    const Entry current = open.top();
    open.pop();
    const double cost = reached.at(current.node).cost;
    const std::optional<double> cost_to_goal = costToGoalOf(current.node);
    if (!cost_to_goal.has_value() ||
        !approximatelyEqual(current.total, cost + *cost_to_goal)) {
      continue;
    }
    if (current.node == goal_) {
      std::vector<PersistentPlannerNode3D> nodes{goal_};
      while (nodes.back() != from) {
        nodes.push_back(reached.at(nodes.back()).parent);
      }
      std::ranges::reverse(nodes);
      return nodes;
    }
    double best = std::numeric_limits<double>::infinity();
    lattice_->forEachAdjacentNode(
        current.node, [&](const PersistentPlannerNode3D successor) {
          const double edge_cost = lattice_->rankedEdgeCost(current.node, successor);
          const std::optional<double> successor_to_goal = costToGoalOf(successor);
          if (!std::isfinite(edge_cost) || !successor_to_goal.has_value()) {
            return;
          }
          best = std::min(best, edge_cost + *successor_to_goal);
          const double successor_cost = cost + edge_cost;
          const auto [found, inserted] = reached.try_emplace(
              successor, Reached{.cost = successor_cost, .parent = current.node});
          if (!inserted) {
            if (found->second.cost < successor_cost ||
                approximatelyEqual(found->second.cost, successor_cost)) {
              return;
            }
            found->second = Reached{.cost = successor_cost, .parent = current.node};
          }
          open.push(Entry{.total = successor_cost + *successor_to_goal,
                          .goal_heuristic = lattice_->heuristic(successor, goal_),
                          .node = successor});
        });
    // A label that is not the best its successors offer is stale: its repair
    // is still queued behind a thousand others. It is repaired here.
    if (!approximatelyEqual(best, *cost_to_goal)) {
      updateVertex(current.node);
    }
  }
  return {};
}

std::vector<Point3>
DStarLiteSession3D::extractPath(const Point3& exact_start, const Point3& exact_goal,
                                const std::span<const Point3> departure_waypoints,
                                std::size_t& adaptive_edges) {
  const std::vector<PersistentPlannerNode3D> nodes =
      descent(start_, std::chrono::steady_clock::time_point::max());
  if (nodes.empty()) {
    return {};
  }
  std::vector<Point3> path;
  path.reserve(nodes.size() + departure_waypoints.size() + 2U);
  path.push_back(exact_start);
  for (const Point3& waypoint : departure_waypoints) {
    if (distance3D(path.back(), waypoint) > 1.0e-9) {
      path.push_back(waypoint);
    }
  }
  for (std::size_t index = 0U; index < nodes.size(); ++index) {
    if (index > 0U) {
      adaptive_edges += lattice_->level(nodes[index - 1U], nodes[index]) > 0U ? 1U : 0U;
      // An edge whose straight segment does not clear the body is traversable
      // through a waypoint; the path has to carry it, or it describes a
      // segment the body cannot fly.
      if (const std::optional<Point3> waypoint =
              lattice_->edgeWaypoint(nodes[index - 1U], nodes[index]);
          waypoint.has_value() && distance3D(path.back(), *waypoint) > 1.0e-9) {
        path.push_back(*waypoint);
      }
    }
    const Point3 point = lattice_->pointFor(nodes[index]);
    if (distance3D(path.back(), point) > 1.0e-9) {
      path.push_back(point);
    }
  }
  if (distance3D(path.back(), exact_goal) > 1.0e-9) {
    path.push_back(exact_goal);
  }
  return path;
}

FlightPathTimeProfile3D
PersistentDStarLitePlanner3DImpl::pathTimeProfile(const std::vector<Point3>& path,
                                                  const Vec3& initial_velocity) const {
  if (path.size() < 2U) {
    return {};
  }
  std::vector<double> speed_limits(
      path.size(), std::min(config_.time_model.maximum_horizontal_speed_mps,
                            config_.time_model.maximum_translational_speed_mps));
  std::vector<std::uint8_t> stop_turn_flags(path.size(), 0U);
  for (std::size_t index = 1U; index + 1U < path.size(); ++index) {
    const Vec3 incoming{path[index].x - path[index - 1U].x,
                        path[index].y - path[index - 1U].y,
                        path[index].z - path[index - 1U].z};
    const Vec3 outgoing{path[index + 1U].x - path[index].x,
                        path[index + 1U].y - path[index].y,
                        path[index + 1U].z - path[index].z};
    stop_turn_flags[index] =
        requiresFlightStopAndTurn3D(incoming, outgoing,
                                    config_.minimum_continuous_turn_alignment)
            ? 1U
            : 0U;
  }
  return parameterizeFlightPathTime3D(path, speed_limits, stop_turn_flags,
                                      initial_velocity, true, config_.time_model);
}

std::vector<Point3> PersistentDStarLitePlanner3DImpl::refinePublishedPath(
    std::vector<Point3> path, const PersistentPlannerRequest3D& request,
    const std::chrono::steady_clock::time_point deadline,
    PlannerTelemetry3D& telemetry) const {
  if (path.size() < 3U) {
    return path;
  }
  // Validated as the path is accepted: a shortcut clear only when swept whole
  // would be refused by the acceptance and the candidate lost with it.
  const auto segment_valid = [this](const Point3& first, const Point3& second,
                                    const bool departure) {
    return departure ? lattice_.departureSegmentValid(first, second)
                     : lattice_.routePiecesValid(first, second);
  };
  // Every published path, anytime or converged, is shortcut-simplified: each
  // shortcut is raw-validated, and a lattice zig-zag left in a route costs a
  // stop-and-turn at every corner during execution.
  path = path_postprocessor_.shortcut(
      path,
      PathPostprocessorContext3D{
          .maximum_shortcut_checks = config_.maximum_shortcut_checks,
          .segment_valid = segment_valid,
          .time_profile =
              [this, &request](const std::vector<Point3>& points) {
                return pathTimeProfile(points, request.velocity);
              },
          .segment_factor =
              [this](const Point3& first, const Point3& second) {
                return lattice_.rankedSegmentFactor(
                    first, second, PlannerLattice3D::SegmentRanking3D::kMean);
              },
          .deadline = deadline,
      },
      telemetry.shortcut_checks, telemetry.shortcuts_applied);
  if (config_.clearance_centering_passes == 0U ||
      config_.maximum_clearance_centering_queries == 0U ||
      !(config_.clearance_ranking_distance_m > 0.0)) {
    return path;
  }
  return path_postprocessor_.centerOnClearance(
      path,
      PathClearanceCenteringContext3D{
          .segment_valid = segment_valid,
          .clearance =
              [this](const Point3& point) { return lattice_.pointClearanceM(point); },
          .observed =
              [this](const Point3& point) { return lattice_.pointObserved(point); },
          .target_clearance_m = config_.clearance_ranking_distance_m,
          .probe_step_m = std::max(0.05, 0.25 * config_.minimum_vertical_step_m),
          .maximum_passes = config_.clearance_centering_passes,
          .maximum_clearance_queries = config_.maximum_clearance_centering_queries,
          .deadline = deadline,
      },
      telemetry.clearance_centering_queries, telemetry.clearance_centering_moves);
}

std::optional<SpatialRouteCandidate3D> PersistentDStarLitePlanner3DImpl::makeCandidate(
    std::vector<Point3> path, const SpatialRouteCandidateSource3D source,
    const Vec3& initial_velocity) const {
  if (path.size() < 2U || !lattice_.pathTraversable(path)) {
    return std::nullopt;
  }
  const FlightPathTimeProfile3D profile = pathTimeProfile(path, initial_velocity);
  if (!profile.valid) {
    return std::nullopt;
  }
  double path_length_m = 0.0;
  for (std::size_t index = 1U; index < path.size(); ++index) {
    path_length_m += distance3D(path[index - 1U], path[index]);
  }
  const double ranked_execution_time_s = lattice_.rankedPathTimeS(
      path, profile, PlannerLattice3D::SegmentRanking3D::kMean);
  return SpatialRouteCandidate3D{
      .points = std::move(path),
      .source = source,
      .path_length_m = path_length_m,
      .estimated_execution_time_s = profile.travel_time_s,
      .estimated_translation_time_s = profile.translation_time_s,
      .estimated_stationary_turn_time_s = profile.stationary_turn_time_s,
      .ranked_execution_time_s = ranked_execution_time_s,
  };
}

} // namespace drone_city_nav::detail

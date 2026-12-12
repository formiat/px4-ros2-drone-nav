#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <unordered_set>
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

std::vector<Point3>
DStarLiteSession3D::extractPath(const Point3& exact_start, const Point3& exact_goal,
                                const std::span<const Point3> departure_waypoints,
                                std::size_t& adaptive_edges) {
  const auto start_record = records_.find(start_);
  if (start_record == records_.end() || !std::isfinite(start_record->second.g)) {
    return {};
  }
  std::vector<Point3> path;
  path.reserve(std::min(config_->maximum_extracted_path_nodes, lattice_->nodeSpan()));
  path.push_back(exact_start);
  for (const Point3& waypoint : departure_waypoints) {
    if (distance3D(path.back(), waypoint) > 1.0e-9) {
      path.push_back(waypoint);
    }
  }
  const Point3 start_anchor = lattice_->pointFor(start_);
  if (distance3D(path.back(), start_anchor) > 1.0e-9) {
    path.push_back(start_anchor);
  }
  PersistentPlannerNode3D node = start_;
  std::unordered_set<PersistentPlannerNode3D, PersistentPlannerNode3DHash> visited;
  visited.insert(node);
  while (node != goal_ && path.size() < config_->maximum_extracted_path_nodes) {
    std::optional<PersistentPlannerNode3D> selected;
    double selected_cost = std::numeric_limits<double>::infinity();
    lattice_->forEachAdjacentNode(node, [&](const PersistentPlannerNode3D successor) {
      const double edge_cost = lattice_->rankedEdgeCost(node, successor);
      const auto successor_record = records_.find(successor);
      if (!std::isfinite(edge_cost) || successor_record == records_.end() ||
          !std::isfinite(successor_record->second.g)) {
        return;
      }
      const double cost = edge_cost + successor_record->second.g;
      if (!selected.has_value() || cost < selected_cost - kCostTolerance ||
          (approximatelyEqual(cost, selected_cost) &&
           (lattice_->heuristic(successor, goal_) <
                lattice_->heuristic(*selected, goal_) ||
            (approximatelyEqual(lattice_->heuristic(successor, goal_),
                                lattice_->heuristic(*selected, goal_)) &&
             nodeLess(successor, *selected))))) {
        selected = successor;
        selected_cost = cost;
      }
    });
    if (!selected.has_value() || visited.contains(*selected)) {
      return {};
    }
    const PersistentPlannerNode3D previous_node = node;
    node = *selected;
    adaptive_edges += lattice_->level(previous_node, node) > 0U ? 1U : 0U;
    visited.insert(node);
    // An edge whose straight segment does not clear the body is traversable
    // through a waypoint; the path has to carry it, or it describes a segment
    // the body cannot fly.
    if (const std::optional<Point3> waypoint =
            lattice_->edgeWaypoint(previous_node, node);
        waypoint.has_value() && distance3D(path.back(), *waypoint) > 1.0e-9) {
      path.push_back(*waypoint);
    }
    const Point3 point = lattice_->pointFor(node);
    if (distance3D(path.back(), point) > 1.0e-9) {
      path.push_back(point);
    }
  }
  if (node != goal_) {
    return {};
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
                return lattice_.rankedSegmentFactor(first, second);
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
  const double ranked_execution_time_s = lattice_.rankedPathTimeS(path, profile);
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
